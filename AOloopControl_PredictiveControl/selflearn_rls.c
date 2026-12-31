// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    selflearn_rls.c
 * @brief   Hot-path 2-level hierarchical factorized RLS updates, closed-loop
 *          stability-ball projection, soft LWPR / 4-bandwidth ladder blending,
 *          and per-frame `sl_engine_step` execution for selflearn.
 *
 * Key closed-loop stability invariants:
 *   1. Zero-DC increment regressor:
 *        phi_{t,m} = [dOL_m(t), dOL_m(t-1), dOL_m(t-2), dOL_m(t-3),
 *                     w_m(t), dOL_0(t)..dOL_{q-1}(t)]
 *      All dOL taps vanish identically at DC, so the closed-loop DC gain is strictly pinned
 *      to `dc_leak < 1.0` (standalone PF) or inherits `in_basePF`'s DC leak (cascaded PF).
 *      No unconstrained intercept can ever integrate into the DM rail.
 *   2. Explicit physical stability bounds on learned weights:
 *      - AR increment filter L2 norm^2 capped at `max_ar_norm2` (prevents Nyquist ringing).
 *      - Physical WFS optical-gain weight `w_phys` bounded to `[-0.35, +max_wfs_gain]`
 *        (prevents loop-gain overshoot even when optical gain varies by 3-5x).
 *   3. 2-level hierarchical GRIC (libgric) + soft LWPR blending + causal OOS Stein gates:
 *      - Level 0 tracks global linear dynamics & optical gain with 100% of frames.
 *      - Level 1 learns only state-dependent deviations per GRIC cluster, shrunk toward 0
 *        and projected by the causal OOS Stein gate `alpha_l1 in [0, 1]`.
 */

#ifdef _OPENMP
#    include <omp.h>
#endif
#include <math.h>
#include <string.h>

#include "selflearn_internal.h"

/* Exact exponentially-weighted ridge normal equations: (G + lam * I) w = b.
 * G stays strictly symmetric positive semi-definite forever (never loses PD or drifts). */
static inline void rls_gram_update_solve(double      *Gm,
                                         double      *bm,
                                         double      *wm,
                                         const float *xm,
                                         double       target_val,
                                         uint32_t     p,
                                         uint32_t     idx_wsh,
                                         double       gamma,
                                         double       lam)
{
    for (uint32_t i = 0; i < p; i++)
    {
        double  xi  = (double) xm[i];
        double *row = Gm + (size_t) i * p;
        bm[i]       = gamma * bm[i] + xi * target_val;
        for (uint32_t j = 0; j <= i; j++)
        {
            double v               = gamma * row[j] + xi * (double) xm[j];
            row[j]                 = v;
            Gm[(size_t) j * p + i] = v;
        }
    }

    double L[SL_MAX_PFEAT * SL_MAX_PFEAT];
    double y[SL_MAX_PFEAT];
    for (uint32_t i = 0; i < p; i++)
    {
        /* Off-diagonal WFS xtalk block has 1/4 prior variance (max_xt2=0.25*g^2 => 4x ridge) */
        double lam_i = (i >= idx_wsh) ? (4.0 * lam) : lam;
        for (uint32_t j = 0; j <= i; j++)
        {
            double s = Gm[(size_t) i * p + j] + ((i == j) ? lam_i : 0.0);
            for (uint32_t k = 0; k < j; k++)
            {
                s -= L[i * p + k] * L[j * p + k];
            }
            if (i == j)
            {
                if (!sl_isfinite_d(s) || s <= 1.0e-18)
                {
                    return;
                }
                L[i * p + i] = sqrt(s);
            }
            else
            {
                L[i * p + j] = s / L[j * p + j];
            }
        }
    }
    for (uint32_t i = 0; i < p; i++)
    {
        double s = bm[i];
        for (uint32_t k = 0; k < i; k++)
        {
            s -= L[i * p + k] * y[k];
        }
        y[i] = s / L[i * p + i];
    }
    for (int32_t i = (int32_t) p - 1; i >= 0; i--)
    {
        double s = y[i];
        for (uint32_t k = (uint32_t) i + 1u; k < p; k++)
        {
            s -= L[k * p + (uint32_t) i] * wm[k];
        }
        double wi = s / L[(uint32_t) i * p + (uint32_t) i];
        wm[i]     = sl_isfinite_d(wi) ? wi : 0.0;
    }
}

/* Project per-mode physical weights onto closed-loop stability ball:
 *   - AR increment weights (indices 0..SL_AR_DIFF_TAPS-1) + shared dOL: L2 norm^2 <= max_ar_norm2
 *   - WFS residual weight (index SL_AR_DIFF_TAPS): physical gain in [-0.35, +max_wfs_gain]
 *     (or symmetric [-max_wfs_gain, +max_wfs_gain] in auxDM mode). */
static inline void project_weights_stable(double  *wm,
                                          uint32_t p,
                                          uint32_t n_nl,
                                          uint32_t q_sh,
                                          uint32_t n_wsh,
                                          double   dol_sd,
                                          double   w_sd,
                                          double   max_ar_norm2,
                                          double   max_wfs_gain,
                                          uint32_t out_mode)
{
    uint32_t idx_w   = SL_AR_DIFF_TAPS;
    uint32_t idx_nl  = idx_w + 1u;
    uint32_t idx_dol = idx_nl + n_nl;
    uint32_t idx_wsh = idx_dol + q_sh;
    double   inv_dol = 1.0 / fmax(dol_sd, 1.0e-6);
    double   ar_n2   = 0.0;
    for (uint32_t i = 0; i < SL_AR_DIFF_TAPS; i++)
    {
        double phys = wm[i] * inv_dol;
        ar_n2      += phys * phys;
    }
    for (uint32_t i = idx_dol; i < idx_dol + q_sh && i < p; i++)
    {
        double phys = wm[i] * inv_dol;
        ar_n2      += phys * phys;
    }
    if (ar_n2 > max_ar_norm2 && ar_n2 > 1.0e-18)
    {
        double sc = sqrt(max_ar_norm2 / ar_n2);
        for (uint32_t i = 0; i < SL_AR_DIFF_TAPS; i++)
        {
            wm[i] *= sc;
        }
        for (uint32_t i = idx_dol; i < idx_dol + q_sh && i < p; i++)
        {
            wm[i] *= sc;
        }
    }

    /* Cap linear WFS residual weight in physical DM/WFS units */
    double w_sd_safe = fmax(w_sd, 1.0e-6);
    double w_phys_lo = (out_mode == 0u) ? -0.35 : -max_wfs_gain;
    double w_phys_hi = max_wfs_gain;
    double w_lim_lo  = w_phys_lo * w_sd_safe;
    double w_lim_hi  = w_phys_hi * w_sd_safe;
    if (wm[idx_w] < w_lim_lo)
    {
        wm[idx_w] = w_lim_lo;
    }
    else if (wm[idx_w] > w_lim_hi)
    {
        wm[idx_w] = w_lim_hi;
    }

    /* Cap nonlinear odd-in-wfs optical-gain/saturation weights inside stability ball */
    if (n_nl > 0u)
    {
        double nl_lo  = -0.60 * max_wfs_gain * w_sd_safe;
        double nl_hi  = 0.80 * max_wfs_gain * w_sd_safe;
        double nl_sum = 0.0;
        for (uint32_t i = idx_nl; i < idx_nl + n_nl && i < p; i++)
        {
            if (wm[i] < nl_lo)
            {
                wm[i] = nl_lo;
            }
            else if (wm[i] > nl_hi)
            {
                wm[i] = nl_hi;
            }
            nl_sum += fabs(wm[i]);
        }
        double w_pos  = (wm[idx_w] > 0.0) ? wm[idx_w] : 0.0;
        double cap_l1 = 1.60 * max_wfs_gain * w_sd_safe;
        if (w_pos + nl_sum > cap_l1 && nl_sum > 1.0e-18)
        {
            double budget = fmax(0.0, cap_l1 - w_pos);
            double sc     = budget / nl_sum;
            for (uint32_t i = idx_nl; i < idx_nl + n_nl && i < p; i++)
            {
                wm[i] *= sc;
            }
        }
    }

    /* Cap shared low-order WFS cross-talk L2 norm */
    if (n_wsh > 0u)
    {
        double inv_w = 1.0 / w_sd_safe;
        double xt_n2 = 0.0;
        for (uint32_t i = idx_wsh; i < idx_wsh + n_wsh && i < p; i++)
        {
            double phys = wm[i] * inv_w;
            xt_n2      += phys * phys;
        }
        double max_xt2 = 0.25 * max_wfs_gain * max_wfs_gain;
        if (xt_n2 > max_xt2 && xt_n2 > 1.0e-18)
        {
            double sc = sqrt(max_xt2 / xt_n2);
            for (uint32_t i = idx_wsh; i < idx_wsh + n_wsh && i < p; i++)
            {
                wm[i] *= sc;
            }
        }
    }
}

/* Strictly causal delayed update for past query frame s = t - (lat_i + 1) */
static void sl_delayed_rls_update(SL_ENGINE   *eng,
                                  const float *wfs,
                                  const float *ol_cur,
                                  const float *base_pf,
                                  int          enable_l0)
{
    uint32_t M     = eng->M;
    uint32_t p     = eng->p_feat;
    size_t   mp    = (size_t) M * p;
    size_t   mpp   = (size_t) M * p * p;
    uint32_t lat_i = (uint32_t) eng->cfg.latency_fr;
    double   lat_f = eng->cfg.latency_fr - (double) lat_i;
    uint32_t lag_s = lat_i + 1u;

    if (eng->ring_count < (uint64_t) lag_s || eng->stat_n < 16u)
    {
        return;
    }

    uint32_t slot_s   = (eng->ring_head + SL_RING_SIZE - lag_s) & (SL_RING_SIZE - 1u);
    uint32_t slot_tm1 = (eng->ring_head + SL_RING_SIZE - 1u) & (SL_RING_SIZE - 1u);
    if (!eng->ring_valid[slot_s] || !eng->ring_valid[slot_tm1])
    {
        return;
    }

    const float *phi_s    = eng->ring_phi + (size_t) slot_s * mp;
    const float *base_s   = eng->ring_base + (size_t) slot_s * M;
    const float *y0_fit_s = eng->ring_y0_fit + (size_t) slot_s * M;
    const float *y0_act_s = eng->ring_y0_act + (size_t) slot_s * M;
    const float *y0_raw_s = eng->ring_y0_raw + (size_t) slot_s * M;
    const float *dy1_s    = eng->ring_dy1_raw + (size_t) slot_s * M;
    const float *dy1_bw_s = eng->ring_dy1_bw + (size_t) slot_s * RV_NB_BW * M;
    const float *z_s      = eng->ring_z + (size_t) slot_s * SL_MAX_KEY_DIM;
    const float *twk_s    = eng->ring_tweak + (size_t) slot_s * M;
    const float *ol_tm1   = eng->ring_ol + (size_t) slot_tm1 * M;
    const float *wfs_tm1  = eng->ring_wfs + (size_t) slot_tm1 * M;
    int32_t      cid_s    = eng->ring_cid[slot_s];
    double       dc_sc    = (base_pf != NULL) ? 1.0 : eng->cfg.dc_leak;
    int          l1_ready = (!enable_l0 || eng->n0_eff >= 40.0);

    double sum_y2     = 0.0;
    double sum_e0_2   = 0.0;
    double sum_e1_2   = 0.0;
    double dot_0_ey   = 0.0;
    double dot_0_yy   = 0.0;
    double dot_1_ey   = 0.0;
    double dot_1_yy   = 0.0;
    double dot_e1_dy1 = 0.0;
    double err2_bw[RV_NB_BW];
    memset(err2_bw, 0, sizeof(err2_bw));
    double max_z_err = 0.0;
    int    finite_ok = 1;

    double a1_cur = (eng->c1_yy > 1.0e-18)
                        ? fmin(1.0, fmax(0.0, eng->c1_ey / (eng->c1_yy + 1.0e-18)))
                        : 0.0;

    for (uint32_t m = 0; m < M; m++)
    {
        double yt;
        if (eng->cfg.out_mode == 0u)
        {
            double o_obs = (1.0 - lat_f) * (double) ol_tm1[m] + lat_f * (double) ol_cur[m];
            yt           = dc_sc * o_obs - (double) base_s[m];
        }
        else
        {
            double w_obs = (1.0 - lat_f) * (double) wfs_tm1[m] + lat_f * (double) wfs[m];
            yt           = eng->cfg.aux_leak * (double) twk_s[m] - eng->cfg.wfs_to_dm * w_obs;
        }
        if (!sl_isfinite_d(yt))
        {
            finite_ok = 0;
            break;
        }
        double ref_sd = (eng->cfg.out_mode == 0u) ? (eng->dol_sd[m] * eng->cfg.latency_fr)
                                                  : eng->w_sd[m];
        double zerr   = fabs(yt) / fmax(ref_sd, 1.0e-4);
        if (zerr > max_z_err)
        {
            max_z_err = zerr;
        }

        double y0r = (double) y0_raw_s[m];
        double y0a = enable_l0 ? (double) y0_act_s[m] : 0.0;
        double e0  = yt - y0a;
        double d1r = l1_ready ? (double) dy1_s[m] : 0.0;
        double e1  = e0 - a1_cur * d1r;

        sum_y2   += yt * yt;
        sum_e0_2 += e0 * e0;
        sum_e1_2 += e1 * e1;
        dot_0_ey += yt * y0r;
        dot_0_yy += y0r * y0r;
        if (l1_ready)
        {
            dot_1_ey   += e0 * d1r;
            dot_1_yy   += d1r * d1r;
            dot_e1_dy1 += e1 * d1r;
            if (eng->cfg.bw_adapt)
            {
                for (uint32_t bi = 0; bi < RV_NB_BW; bi++)
                {
                    double eb    = e0 - a1_cur * (double) dy1_bw_s[(size_t) bi * M + m];
                    err2_bw[bi] += eb * eb;
                }
            }
        }
    }

    if (!finite_ok || max_z_err > eng->cfg.outlier_sig * 8.0)
    {
        eng->diag.outliers_skipped++;
        return;
    }

    double eta = eng->cfg.gate_eta;
    eng->c0_ey = eta * eng->c0_ey + dot_0_ey;
    eng->c0_yy = eta * eng->c0_yy + dot_0_yy;
    if (eng->c0_ey < -0.25 * eng->c0_yy)
    {
        eng->c0_ey = -0.25 * eng->c0_yy;
    }
    if (l1_ready)
    {
        eng->c1_ey = eta * eng->c1_ey + dot_1_ey;
        eng->c1_yy = eta * eng->c1_yy + dot_1_yy;
        if (eng->c1_ey < -0.25 * eng->c1_yy)
        {
            eng->c1_ey = -0.25 * eng->c1_yy;
        }
    }
    eng->oos_e_base2 = eta * eng->oos_e_base2 + sum_y2;
    eng->oos_e_l0_2  = eta * eng->oos_e_l0_2 + sum_e0_2;
    eng->oos_e_l1_2  = eta * eng->oos_e_l1_2 + sum_e1_2;

    double g0   = eng->cfg.gamma0;
    double lam0 = eng->cfg.lam0;
    double g1   = eng->cfg.gamma1;
    double lam1 = eng->cfg.lam1;

    int     do_l1_upd = (l1_ready && cid_s >= 0 && (uint32_t) cid_s < eng->k_used);
    double *G1_ck     = do_l1_upd ? (eng->G1 + (size_t) cid_s * mpp) : NULL;
    double *b1_ck     = do_l1_upd ? (eng->b1 + (size_t) cid_s * mp) : NULL;
    double *w1_ck     = do_l1_upd ? (eng->w1 + (size_t) cid_s * mp) : NULL;

    uint32_t idx_wsh = p - eng->n_wsh;
    uint32_t m;
#ifdef _OPENMP
    int nt_sl = omp_get_max_threads();
    if (nt_sl > 4)
    {
        nt_sl = 4;
    }
    int sl_par = (nt_sl > 1) && (M >= 256u || (M >= 128u && p >= 16u));
#    pragma omp parallel for schedule(static) num_threads(nt_sl) if (sl_par)
#endif
    for (m = 0; m < M; m++)
    {
        double yt;
        if (eng->cfg.out_mode == 0u)
        {
            double o_obs = (1.0 - lat_f) * (double) ol_tm1[m] + lat_f * (double) ol_cur[m];
            yt           = dc_sc * o_obs - (double) base_s[m];
        }
        else
        {
            double w_obs = (1.0 - lat_f) * (double) wfs_tm1[m] + lat_f * (double) wfs[m];
            yt           = eng->cfg.aux_leak * (double) twk_s[m] - eng->cfg.wfs_to_dm * w_obs;
        }
        const float *xm  = phi_s + (size_t) m * p;
        double      *w0m = eng->w0 + (size_t) m * p;

        /* Exact SPD exponentially-weighted ridge normal equations on Level 0 */
        rls_gram_update_solve(eng->G0 + (size_t) m * p * p, eng->b0 + (size_t) m * p, w0m, xm, yt,
                              p, idx_wsh, g0, lam0);

        if (do_l1_upd)
        {
            /* Train Level 1 strictly on the unbiased unconstrained L0 residual so
             * stability clamping or a0/sh0 attenuation never leaks global linear
             * gain into cluster weights. */
            double  e0_train = yt - (enable_l0 ? (double) y0_fit_s[m] : 0.0);
            double *w1m      = w1_ck + (size_t) m * p;
            rls_gram_update_solve(G1_ck + (size_t) m * p * p, b1_ck + (size_t) m * p, w1m, xm,
                                  e0_train, p, idx_wsh, g1, lam1);
        }
    }
    eng->n0_eff = g0 * eng->n0_eff + 1.0;
    if (do_l1_upd)
    {
        eng->n1_eff[cid_s] = g1 * eng->n1_eff[cid_s] + 1.0;
        double e0_pm       = sum_e0_2 / (double) M;
        if (eng->cl_e0_ema[cid_s] <= 0.0)
        {
            eng->cl_e0_ema[cid_s] = e0_pm;
        }
        else
        {
            eng->cl_e0_ema[cid_s] = 0.99 * eng->cl_e0_ema[cid_s] + 0.01 * e0_pm;
        }
        /* Heteroscedasticity-proof score-gradient drift EMA inside cluster cid_s */
        if (sum_e0_2 > 1.0e-18)
        {
            double        u_score  = dot_e1_dy1 / sum_e0_2;
            double        inv_rlim = 1.0 / fmax(eng->cfg.rlim, 0.1);
            uint32_t      d_k      = eng->key_dim;
            const double *ak       = eng->anchors + (size_t) cid_s * d_k;
            double       *sg       = eng->split_grad + (size_t) cid_s * d_k;
            for (uint32_t j = 0; j < d_k; j++)
            {
                double dz = ((double) z_s[j] - ak[j]) * inv_rlim;
                sg[j]     = 0.995 * sg[j] + 0.005 * (u_score * dz);
            }
        }
    }
    if (l1_ready && eng->cfg.bw_adapt && eng->k_used > 1u)
    {
        rv_bw_ladder_update(&eng->bw_lad, err2_bw, 20.0);
    }
    eng->diag.updates++;

    if (eng->k_used >= 2u && (eng->diag.updates - eng->last_xfer_upd >= 256u ||
                              (eng->cfg.merge_on && eng->k_used >= eng->cfg.k_max &&
                               eng->diag.updates - eng->last_xfer_upd >= 64u)))
    {
        sl_periodic_validity_step(eng);
    }
}

/* Assemble Level-1 GRIC cluster weight blend (soft Gaussian LWPR, optional 4-bw ladder) */
static int sl_blend_l1_weights(SL_ENGINE    *eng,
                               const double *z_cur,
                               int32_t       cid,
                               double        dist,
                               double        bw_wt[RV_NB_BW][SL_MAX_CLUSTERS],
                               int          *have_bw_wt_out)
{
    uint32_t M        = eng->M;
    size_t   mp       = (size_t) M * eng->p_feat;
    double   gate_lim = eng->cfg.rlim * eng->cfg.gate_mult;
    int      has_l1   = 0;

    *have_bw_wt_out = 0;
    memset(eng->cur_dy1_bw, 0, sizeof(float) * (size_t) RV_NB_BW * M);

    if (eng->k_used == 0u || dist > gate_lim)
    {
        return 0;
    }

    double nw = (eng->cfg.n_warmup > 0u) ? (double) eng->cfg.n_warmup : 1.0;
    if (eng->cfg.blend_soft && eng->k_used > 1u)
    {
        double   d2_k[SL_MAX_CLUSTERS];
        double   sh_k[SL_MAX_CLUSTERS];
        uint32_t d_k = eng->key_dim;

        for (uint32_t k = 0; k < eng->k_used; k++)
        {
            if (eng->n1_eff[k] < 1.0)
            {
                d2_k[k] = -1.0;
                sh_k[k] = 0.0;
                continue;
            }
            const double *ak = eng->anchors + (size_t) k * d_k;
            double        d2 = 0.0;
            for (uint32_t j = 0; j < d_k; j++)
            {
                double dj = z_cur[j] - ak[j];
                d2       += dj * dj;
            }
            d2_k[k] = d2;
            sh_k[k] = eng->n1_eff[k] / (eng->n1_eff[k] + nw);
        }

        if (eng->cfg.bw_adapt)
        {
            double base_sig = eng->cfg.rlim * eng->cfg.blend_bw;
            double wt_eff[SL_MAX_CLUSTERS];
            memset(wt_eff, 0, sizeof(double) * eng->k_used);
            int any_ok = 0;

            for (uint32_t bi = 0; bi < RV_NB_BW; bi++)
            {
                double mult    = eng->bw_lad.bw_mult[bi];
                double sig_b   = base_sig * mult;
                double inv_2s2 = (mult > 0.0) ? (0.5 / (sig_b * sig_b)) : 0.0;
                double wsum    = 0.0;
                for (uint32_t k = 0; k < eng->k_used; k++)
                {
                    if (d2_k[k] < 0.0)
                    {
                        bw_wt[bi][k] = 0.0;
                    }
                    else
                    {
                        double kw    = (inv_2s2 > 0.0) ? exp(-d2_k[k] * inv_2s2) : 1.0;
                        bw_wt[bi][k] = kw;
                        wsum        += kw;
                    }
                }
                if (wsum > 1.0e-12)
                {
                    double inv_ws = 1.0 / wsum;
                    double wb     = eng->bw_lad.w_cur[bi];
                    for (uint32_t k = 0; k < eng->k_used; k++)
                    {
                        bw_wt[bi][k] = (bw_wt[bi][k] * inv_ws) * sh_k[k];
                        wt_eff[k]   += wb * bw_wt[bi][k];
                    }
                    any_ok = 1;
                }
                else
                {
                    memset(bw_wt[bi], 0, sizeof(double) * eng->k_used);
                }
            }
            if (any_ok)
            {
                memset(eng->blend_w, 0, sizeof(double) * mp);
                for (uint32_t k = 0; k < eng->k_used; k++)
                {
                    if (wt_eff[k] <= 1.0e-12)
                    {
                        continue;
                    }
                    const double *wk = eng->w1 + (size_t) k * mp;
                    for (size_t i = 0; i < mp; i++)
                    {
                        eng->blend_w[i] += wt_eff[k] * wk[i];
                    }
                }
                has_l1          = 1;
                *have_bw_wt_out = 1;
            }
        }
        else
        {
            double kw[SL_MAX_CLUSTERS];
            double wsum    = 0.0;
            double sig     = eng->cfg.rlim * eng->cfg.blend_bw;
            double inv_2s2 = 0.5 / (sig * sig);
            for (uint32_t k = 0; k < eng->k_used; k++)
            {
                if (d2_k[k] < 0.0)
                {
                    kw[k] = 0.0;
                    continue;
                }
                kw[k] = exp(-d2_k[k] * inv_2s2);
                wsum += kw[k];
            }
            if (wsum > 1.0e-12)
            {
                double inv_ws = 1.0 / wsum;
                memset(eng->blend_w, 0, sizeof(double) * mp);
                for (uint32_t k = 0; k < eng->k_used; k++)
                {
                    if (kw[k] <= 1.0e-9)
                    {
                        continue;
                    }
                    double        wt = (kw[k] * inv_ws) * sh_k[k];
                    const double *wk = eng->w1 + (size_t) k * mp;
                    for (size_t i = 0; i < mp; i++)
                    {
                        eng->blend_w[i] += wt * wk[i];
                    }
                }
                has_l1 = 1;
            }
        }
    }
    else if (cid >= 0 && (uint32_t) cid < eng->k_used && eng->n1_eff[cid] >= 1.0)
    {
        double        shk = eng->n1_eff[cid] / (eng->n1_eff[cid] + nw);
        const double *wk  = eng->w1 + (size_t) cid * mp;
        for (size_t i = 0; i < mp; i++)
        {
            eng->blend_w[i] = shk * wk[i];
        }
        has_l1 = 1;
    }

    return has_l1;
}

void sl_engine_predict(SL_ENGINE   *eng,
                       const float *wfs,
                       const float *dm,
                       const float *ol,
                       const float *base_pf,
                       const float *ext_key,
                       int          learn_on,
                       int          shadow_on,
                       int          enable_l0,
                       int          enable_l1,
                       float        apply_gain,
                       float       *out_tweak,
                       float       *out_total,
                       SL_PRED_CTX *ctx_out)
{
    if (ctx_out != NULL)
    {
        memset(ctx_out, 0, sizeof(*ctx_out));
        ctx_out->cid = -1;
    }
    if (eng == NULL || wfs == NULL || out_tweak == NULL || out_total == NULL)
    {
        return;
    }

    uint32_t     M      = eng->M;
    uint32_t     p      = eng->p_feat;
    size_t       mp     = (size_t) M * p;
    const float *ol_cur = (ol != NULL) ? ol : wfs;

    /* Compute single-step PSOL increment dOL[t] = ol[t] - ol[t-1] */
    if (eng->dol_count > 0u)
    {
        for (uint32_t m = 0; m < M; m++)
        {
            float d         = ol_cur[m] - eng->ol_prev[m];
            eng->cur_dol[m] = sl_isfinite_f(d) ? d : 0.0f;
        }
    }
    else
    {
        memset(eng->cur_dol, 0, sizeof(float) * M);
    }

    /* Push cur_dol into 4-tap circular history */
    uint32_t dh = eng->dol_head;
    memcpy(eng->dol_hist + (size_t) dh * M, eng->cur_dol, sizeof(float) * M);

    /* 1. Update causal normalization stats & extract low-D key */
    if (learn_on || eng->stat_n < 16u)
    {
        sl_update_running_stats(eng, wfs, dm, eng->cur_dol);
    }

    double z_cur[SL_MAX_KEY_DIM];
    memset(z_cur, 0, sizeof(z_cur));
    sl_extract_key(eng, wfs, dm, eng->cur_dol, ext_key, z_cur);

    /* 2. Build zero-DC per-mode regressor */
    sl_build_regressor(eng, wfs, dh);

    /* 3. Assign current key to GRIC cluster */
    int     can_spawn = learn_on && (eng->stat_n >= 16u);
    double  dist      = 0.0;
    int32_t cid       = sl_assign_cluster(eng, z_cur, can_spawn, &dist);

    /* 4. Assemble Level-1 GRIC cluster weight blend */
    double a0  = (eng->c0_yy > 1.0e-18)
                     ? fmin(1.0, fmax(0.0, eng->c0_ey / (eng->c0_yy + 1.0e-18)))
                     : 0.0;
    double a1  = (eng->c1_yy > 1.0e-18)
                     ? fmin(1.0, fmax(0.0, eng->c1_ey / (eng->c1_yy + 1.0e-18)))
                     : 0.0;
    double sh0 = eng->n0_eff / (eng->n0_eff + 20.0);
    double bw_wt[RV_NB_BW][SL_MAX_CLUSTERS];
    int    have_bw_wt = 0;
    int    has_l1     = sl_blend_l1_weights(eng, z_cur, cid, dist, bw_wt, &have_bw_wt);

    /* 5. Combined stability-ball projection & bounded command synthesis */
    double gain = (apply_gain < 0.0f) ? 0.0 : ((apply_gain > 1.0f) ? 1.0 : (double) apply_gain);
    if (shadow_on)
    {
        gain = 0.0;
    }
    double max_twk = (eng->cfg.max_tweak > 0.0) ? eng->cfg.max_tweak : 1.0e6;
    double twk_ss  = 0.0;
    double l1_ss   = 0.0;

    for (uint32_t m = 0; m < M; m++)
    {
        const float  *xm  = eng->cur_phi + (size_t) m * p;
        const double *w0m = eng->w0 + (size_t) m * p;
        const double *w1m = has_l1 ? (eng->blend_w + (size_t) m * p) : NULL;

        double w0_raw_m[SL_MAX_PFEAT];
        double w0_act_m[SL_MAX_PFEAT];
        double w_tot_m[SL_MAX_PFEAT];
        double w_eff_m[SL_MAX_PFEAT];

        double y0_fit = 0.0;
        for (uint32_t j = 0; j < p; j++)
        {
            y0_fit      += w0m[j] * (double) xm[j];
            w0_raw_m[j]  = sh0 * w0m[j];
        }
        project_weights_stable(w0_raw_m, p, eng->n_nl, eng->q_sh, eng->n_wsh, eng->dol_sd[m],
                               eng->w_sd[m], eng->cfg.max_ar_norm2, eng->cfg.max_wfs_gain,
                               eng->cfg.out_mode);

        double y0_proj_raw = 0.0;
        for (uint32_t j = 0; j < p; j++)
        {
            y0_proj_raw += w0_raw_m[j] * (double) xm[j];
            w0_act_m[j]  = enable_l0 ? (a0 * w0_raw_m[j]) : 0.0;
        }
        double y0_act = enable_l0 ? (a0 * y0_proj_raw) : 0.0;

        double dy1_raw = 0.0;
        if (w1m != NULL)
        {
            for (uint32_t j = 0; j < p; j++)
            {
                w_tot_m[j] = w0_act_m[j] + w1m[j];
            }
            project_weights_stable(w_tot_m, p, eng->n_nl, eng->q_sh, eng->n_wsh, eng->dol_sd[m],
                                   eng->w_sd[m], eng->cfg.max_ar_norm2, eng->cfg.max_wfs_gain,
                                   eng->cfg.out_mode);
            double y_tot_raw = 0.0;
            for (uint32_t j = 0; j < p; j++)
            {
                y_tot_raw += w_tot_m[j] * (double) xm[j];
            }
            dy1_raw = y_tot_raw - y0_act;
        }

        for (uint32_t j = 0; j < p; j++)
        {
            w_eff_m[j] = w0_act_m[j] + ((enable_l1 && w1m != NULL) ? (a1 * w1m[j]) : 0.0);
        }
        project_weights_stable(w_eff_m, p, eng->n_nl, eng->q_sh, eng->n_wsh, eng->dol_sd[m],
                               eng->w_sd[m], eng->cfg.max_ar_norm2, eng->cfg.max_wfs_gain,
                               eng->cfg.out_mode);
        double y_eff = 0.0;
        for (uint32_t j = 0; j < p; j++)
        {
            y_eff += w_eff_m[j] * (double) xm[j];
        }
        double c1 = y_eff - y0_act;

        eng->cur_y0_fit[m]  = (float) y0_fit;
        eng->cur_y0_raw[m]  = (float) y0_proj_raw;
        eng->cur_y0_act[m]  = (float) y0_act;
        eng->cur_dy1_raw[m] = (float) dy1_raw;

        if (have_bw_wt)
        {
            double y1k[SL_MAX_CLUSTERS];
            for (uint32_t k = 0; k < eng->k_used; k++)
            {
                if (eng->n1_eff[k] < 1.0)
                {
                    y1k[k] = 0.0;
                    continue;
                }
                const double *wkm = eng->w1 + (size_t) k * mp + (size_t) m * p;
                double        s   = 0.0;
                for (uint32_t j = 0; j < p; j++)
                {
                    s += wkm[j] * (double) xm[j];
                }
                y1k[k] = s;
            }
            for (uint32_t bi = 0; bi < RV_NB_BW; bi++)
            {
                double sb = 0.0;
                for (uint32_t k = 0; k < eng->k_used; k++)
                {
                    sb += bw_wt[bi][k] * y1k[k];
                }
                eng->cur_dy1_bw[(size_t) bi * M + m] = (float) sb;
            }
        }

        float bv = 0.0f;
        if (eng->cfg.out_mode == 0u)
        {
            bv = (base_pf != NULL) ? base_pf[m] : (float) (eng->cfg.dc_leak * (double) ol_cur[m]);
            if (!sl_isfinite_f(bv))
            {
                bv = 0.0f;
            }
        }
        eng->cur_base[m] = bv;

        double dt = gain * y_eff;
        if (!sl_isfinite_d(dt))
        {
            dt = 0.0;
        }
        if (!sl_isfinite_d(c1))
        {
            c1 = 0.0;
        }
        if (dt > max_twk)
        {
            dt = max_twk;
        }
        else if (dt < -max_twk)
        {
            dt = -max_twk;
        }

        out_tweak[m] = (float) dt;
        out_total[m] = (eng->cfg.out_mode == 0u) ? (bv + (float) dt) : (float) dt;
        twk_ss      += dt * dt;
        l1_ss       += c1 * c1;
    }

    if (ctx_out != NULL)
    {
        memcpy(ctx_out->z_cur, z_cur, sizeof(z_cur));
        ctx_out->dist        = dist;
        ctx_out->a0          = a0;
        ctx_out->a1          = a1;
        ctx_out->twk_ss      = twk_ss;
        ctx_out->l1_ss       = l1_ss;
        ctx_out->cid         = cid;
        ctx_out->frames_next = eng->diag.frames + 1u;
    }
}

void sl_engine_learn(SL_ENGINE         *eng,
                     const float       *wfs,
                     const float       *ol,
                     const float       *base_pf,
                     const SL_PRED_CTX *ctx,
                     int                learn_on,
                     int                enable_l0,
                     const float       *out_tweak,
                     SL_DIAG           *diag)
{
    if (eng == NULL || wfs == NULL || ctx == NULL || out_tweak == NULL)
    {
        return;
    }

    uint32_t     M      = eng->M;
    uint32_t     p      = eng->p_feat;
    size_t       mp     = (size_t) M * p;
    const float *ol_cur = (ol != NULL) ? ol : wfs;

    /* 6. Strictly causal delayed update for past query frame s = t - (lat_i + 1) */
    eng->pending_cid = ctx->cid;
    if (learn_on)
    {
        sl_delayed_rls_update(eng, wfs, ol_cur, base_pf, enable_l0);
    }

    /* 7. Record frame into strictly causal delayed-update ring buffer */
    uint32_t h = eng->ring_head;
    memcpy(eng->ring_phi + (size_t) h * mp, eng->cur_phi, sizeof(float) * mp);
    memcpy(eng->ring_y0_fit + (size_t) h * M, eng->cur_y0_fit, sizeof(float) * M);
    memcpy(eng->ring_y0_act + (size_t) h * M, eng->cur_y0_act, sizeof(float) * M);
    memcpy(eng->ring_y0_raw + (size_t) h * M, eng->cur_y0_raw, sizeof(float) * M);
    memcpy(eng->ring_dy1_raw + (size_t) h * M, eng->cur_dy1_raw, sizeof(float) * M);
    memcpy(eng->ring_dy1_bw + (size_t) h * RV_NB_BW * M, eng->cur_dy1_bw,
           sizeof(float) * (size_t) RV_NB_BW * M);
    for (uint32_t j = 0; j < SL_MAX_KEY_DIM; j++)
    {
        eng->ring_z[(size_t) h * SL_MAX_KEY_DIM + j] =
            (j < eng->key_dim) ? (float) ctx->z_cur[j] : 0.0f;
    }
    memcpy(eng->ring_base + (size_t) h * M, eng->cur_base, sizeof(float) * M);
    memcpy(eng->ring_ol + (size_t) h * M, ol_cur, sizeof(float) * M);
    memcpy(eng->ring_wfs + (size_t) h * M, wfs, sizeof(float) * M);
    memcpy(eng->ring_tweak + (size_t) h * M, out_tweak, sizeof(float) * M);
    int32_t cid_rec    = (eng->pending_cid >= 0 && (uint32_t) eng->pending_cid < eng->k_used)
                             ? eng->pending_cid
                             : -1;
    eng->pending_cid   = -1;
    eng->ring_cid[h]   = cid_rec;
    eng->ring_valid[h] = 1u;
    eng->ring_head     = (h + 1u) & (SL_RING_SIZE - 1u);
    eng->ring_count++;

    memcpy(eng->ol_prev, ol_cur, sizeof(float) * M);
    eng->dol_head = (eng->dol_head + 1u) % SL_AR_DIFF_TAPS;
    if (eng->dol_count < SL_AR_DIFF_TAPS)
    {
        eng->dol_count++;
    }

    /* 8. Update diagnostics */
    eng->diag.frames++;
    eng->diag.n_clusters = eng->k_used;
    eng->diag.last_cid   = cid_rec;
    eng->diag.last_dist  = (float) ctx->dist;
    eng->diag.alpha_l0   = (float) ctx->a0;
    eng->diag.alpha_l1   = (float) ctx->a1;
    eng->diag.tweak_rms  = (float) sqrt(ctx->twk_ss / (double) M);
    eng->diag.l1_rms     = (float) sqrt(ctx->l1_ss / (double) M);
    eng->diag.eff_bw     = (float) (eng->cfg.rlim * eng->cfg.blend_bw *
                                    (eng->cfg.bw_adapt ? eng->bw_lad.eff_bw_mult : 1.0));
    double max_sp = 0.0;
    for (uint32_t k = 0; k < eng->k_used; k++)
    {
        if (eng->n1_eff[k] < 20.0)
        {
            continue;
        }
        double n2 = 0.0;
        for (uint32_t j = 0; j < eng->key_dim; j++)
        {
            double g = eng->split_grad[(size_t) k * eng->key_dim + j];
            n2      += g * g;
        }
        double nm = sqrt(n2);
        if (nm > max_sp)
        {
            max_sp = nm;
        }
    }
    eng->diag.split_score = (float) max_sp;

    if (eng->oos_e_base2 > 1.0e-18)
    {
        eng->diag.oos_vr_l0_pct  = (float) (100.0 * (1.0 - eng->oos_e_l0_2 / eng->oos_e_base2));
        eng->diag.oos_vr_tot_pct = (float) (100.0 * (1.0 - eng->oos_e_l1_2 / eng->oos_e_base2));
    }
    if (eng->oos_e_l0_2 > 1.0e-18)
    {
        eng->diag.oos_vr_l1_pct = (float) (100.0 * (1.0 - eng->oos_e_l1_2 / eng->oos_e_l0_2));
    }

    if (diag != NULL)
    {
        *diag = eng->diag;
    }
}

void sl_engine_step(SL_ENGINE   *eng,
                    const float *wfs,
                    const float *dm,
                    const float *ol,
                    const float *base_pf,
                    const float *ext_key,
                    int          learn_on,
                    int          shadow_on,
                    int          enable_l0,
                    int          enable_l1,
                    float        apply_gain,
                    float       *out_tweak,
                    float       *out_total,
                    SL_DIAG     *diag)
{
    SL_PRED_CTX ctx;
    sl_engine_predict(eng, wfs, dm, ol, base_pf, ext_key, learn_on, shadow_on, enable_l0,
                      enable_l1, apply_gain, out_tweak, out_total, &ctx);
    sl_engine_learn(eng, wfs, ol, base_pf, &ctx, learn_on, enable_l0, out_tweak, diag);
}
