// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    modalopt_select.c
 * @brief   Stages 8–9 for cacao-fpsexec-modalopt: per-mode optical gain & PF DC gain
 *          extraction, Wiener/Fisher static DC windup & passivity bounds, Stein-shrunk
 *          parallel/convex PF & leaky-integrator target selection, clipping anti-windup,
 *          and asymmetric SNR-adaptive EMA smoothing (compiled with -fno-finite-math-only).
 */

#include <math.h>
#include <stdint.h>
#include <stdlib.h>

#include "AOloopControl/modalopt_internal.h"

/* Populate og_vec, reference noise floor rv_lo_ref, and pf_dc_vec */
static void prepare_selection_inputs(MOPT_STATE     *st,
                                     const MOPT_CFG *cfg,
                                     int             use_rv,
                                     const float    *og_arr,
                                     const float    *mwfs_arr,
                                     const float    *recgain_arr,
                                     int             use_rg,
                                     const float    *pfmat_arr,
                                     uint32_t        pfmat_stride,
                                     int             pfmat_live,
                                     double         *rv_lo_ref_out)
{
    uint32_t NBmode = st->NBmode;
    float    og_fb  = (cfg->og_scalar > 0.10f && cfg->og_scalar < 5.0f) ? cfg->og_scalar : 1.0f;

    for (uint32_t m = 0; m < NBmode; m++)
    {
        float og = og_fb;
        if (og_arr != NULL)
        {
            float v = og_arr[m];
            if (isfinite(v) && v > 0.15f && v < 3.0f)
            {
                og = v;
            }
        }
        else if (mwfs_arr != NULL)
        {
            float f = mwfs_arr[m];
            if (isfinite(f) && f > 0.33f && f < 6.67f)
            {
                og = 1.0f / f;
            }
        }
        if (use_rg && recgain_arr != NULL)
        {
            float rg = recgain_arr[m];
            if (isfinite(rg) && rg > 0.15f && rg < 3.0f)
            {
                og *= rg;
            }
        }
        st->og_vec[m] = og;
    }

    /* Basis-order-invariant reference noise variance (10th percentile of positive wfsRecVar) */
    double rv_lo_ref = 0.0;
    if (use_rv && NBmode >= 16u)
    {
        uint32_t l_cnt = 0u;
        for (uint32_t j = 0; j < NBmode; j++)
        {
            if (st->rv_ol_vec[j] > 0.0f)
            {
                st->med_buf[l_cnt++] = (double) st->rv_ol_vec[j];
            }
        }
        if (l_cnt >= 4u)
        {
            qsort(st->med_buf, l_cnt, sizeof(double), mopt_cmp_f64);
            rv_lo_ref = st->med_buf[l_cnt / 10u];
        }
    }

    /* Populate per-mode EOF self-DC gain from live eofPFmat for parallel-PSOL stability bounds */
    for (uint32_t m = 0; m < NBmode; m++)
    {
        st->pf_dc_vec[m] = 0.985f;
    }
    if (pfmat_arr != NULL && pfmat_live)
    {
        MOPT_PFMAT_LAYOUT lay;
        mopt_parse_pfmat_layout(pfmat_stride, cfg->pf_order, cfg->pf_blocksize, &lay);
        for (uint32_t m = 0; m < NBmode; m++)
        {
            const float *row = &pfmat_arr[(size_t) m * lay.stride];
            uint32_t     jl  = m % lay.b;
            double       dcs = 0.0;
            double       l1  = 0.0;
            for (uint32_t t = 0; t < lay.p_ord; t++)
            {
                double tv = (double) row[(size_t) t * lay.b + jl];
                if (isfinite(tv))
                {
                    dcs += tv;
                    l1  += fabs(tv);
                }
            }
            for (uint32_t t = 0; t < lay.diag_tail; t++)
            {
                double tv = (double) row[lay.pb + t];
                if (isfinite(tv))
                {
                    dcs += tv;
                    l1  += fabs(tv);
                }
            }
            if (l1 > 1.0e-6)
            {
                if (dcs < 0.0)
                {
                    dcs = 0.0;
                }
                if (dcs > 1.05)
                {
                    dcs = 1.05;
                }
                st->pf_dc_vec[m] = (float) dcs;
            }
        }
    }

    *rv_lo_ref_out = rv_lo_ref;
}

/* Stage 8: Pick optimal (g_tgt, a_tgt, mu_tgt) per mode */
static double select_optimal_targets(MOPT_STATE            *st,
                                     const MOPT_CFG        *cfg,
                                     const MOPT_FREQ_GEOM  *fg,
                                     const MOPT_GRID       *grid,
                                     const MOPT_COST_VIEWS *views,
                                     int                    any_pf_active,
                                     int                    use_rv,
                                     double                 rv_lo_ref,
                                     const float           *lim_arr)
{
    uint32_t NBmode   = st->NBmode;
    uint32_t nc       = grid->ncand;
    uint32_t nf_comb  = fg->nf_comb;
    uint32_t k_10hz   = fg->k_10hz;
    uint32_t n_free   = (cfg->n_free < NBmode) ? cfg->n_free : NBmode;
    float    g_min_c  = (cfg->g_min >= 0.0f) ? cfg->g_min : 0.0f;
    float    g_max_c  = (cfg->g_max > g_min_c) ? cfg->g_max : (g_min_c + 0.5f);
    float    mu_max_c = (cfg->pf_mix_max < 0.0f)
                            ? 0.0f
                            : ((cfg->pf_mix_max > 1.0f) ? 1.0f : cfg->pf_mix_max);
    uint32_t k_lf_end = (fg->df_lo > 1.0e-6) ? ((uint32_t) floor(1.0 / fg->df_lo) + 1u) : 1u;
    if (k_lf_end < 1u)
    {
        k_lf_end = 1u;
    }
    if (k_lf_end > fg->k_lo_end)
    {
        k_lf_end = fg->k_lo_end;
    }
    double sum_opt_v = 0.0;

    for (uint32_t m = 0; m < NBmode; m++)
    {
        uint32_t best_c  = 0;
        double   best_mu = 0.0;
        double   snr_dc  = ((double) st->mode_snr[m] > 0.25) ? (double) st->mode_snr[m] : 0.25;
        double   cond_dc = (use_rv && m >= n_free && rv_lo_ref > 1.0e-24 &&
                            (double) st->rv_ol_vec[m] > rv_lo_ref)
                               ? ((double) cfg->lam_dm *
                                  ((double) st->rv_ol_vec[m] / rv_lo_ref - 1.0))
                               : 0.0;
        double   w_dc_scale = 1.0 / snr_dc + cond_dc;
        double   gdc_max_m =
            (use_rv && m >= n_free && rv_lo_ref > 1.0e-24)
                ? mopt_rv_gdc_max((double) cfg->rv_gdc_scale, (double) st->rv_ol_vec[m], rv_lo_ref)
                : 1.0e9;
        st->gdc_cap_vec[m] = (float) ((gdc_max_m > 1.0e8) ? 1.0e8 : gdc_max_m);
        float a_max_m =
            mopt_alpha_max_for_mode(cfg->cur_amin, cfg->cur_amax, cfg->alpha_max_hi, m);

        if (any_pf_active && st->pf_active[m] && mu_max_c > 1.0e-4f)
        {
            /* Exact OLS Stein-shrunk mu*(c,m) + HF PF jitter penalty + Wiener DC cost */
            double lf_pf  = 0.0;
            double tot_pf = 0.0;
            for (uint32_t k = 0; k < nf_comb; k++)
            {
                double po = (double) st->pow_ol_pf_ema[(size_t) k * NBmode + m];
                tot_pf   += po;
                if (k < k_lf_end)
                {
                    lf_pf += po;
                }
            }
            double f_lf_pf     = (tot_pf > 1.0e-24) ? (lf_pf / tot_pf) : 0.0;
            double w_wiener_dc = f_lf_pf * w_dc_scale;

            double mu_cap   = (cfg->pf_mode == 1u)
                                  ? (double) mu_max_c
                                  : ((mu_max_c < 0.90f) ? (double) mu_max_c : 0.90);
            double exc_rv   = (st->rv_anom[m] > 1.5f) ? ((double) st->rv_anom[m] - 1.5) : 0.0;
            double dl_exc   = ((double) st->d_lam_m[m] > 0.08) ? ((double) st->d_lam_m[m] - 0.08)
                                                               : 0.0;
            double mu_cap_m = mu_cap / (1.0 + 0.8 * exc_rv * exc_rv + 2.5 * dl_exc);
            double dc_m     = ((double) st->pf_dc_vec[m] > 0.20) ? (double) st->pf_dc_vec[m] : 0.20;
            if (cfg->pf_mode != 1u && gdc_max_m < 1.0e6)
            {
                double mu_gdc = 1.0 - 1.0 / (1.0 + 0.5 * gdc_max_m);
                if (mu_cap_m > mu_gdc)
                {
                    mu_cap_m = mu_gdc;
                }
            }
            double n_dof     = (st->n_eff_pf[m] > 64.0f) ? ((double) st->n_eff_pf[m] / 8.0) : 8.0;
            double pf_hf_pen = (4.0 * ((double) cfg->lam_dm + (double) st->d_lam_m[m]) +
                                (double) cfg->lam_slew) *
                               (double) st->pf_hf_var[m];
            double w_dc_m = 0.0;
            if (cfg->pf_mode == 1u && st->rv_anom[m] <= 2.5f &&
                (double) views->cost_res_use[m] < 0.95 * (double) views->cost_ol_use[m])
            {
                double mr = (double) m / 100.0;
                w_dc_m    = 0.14 * (double) views->cost_res_use[m] / (1.0 + mr * mr);
            }
            double best_j  = 1.0e30;
            int    found_c = 0;
            for (uint32_t c = 0; c < nc; c++)
            {
                if (grid->alpha[c] > a_max_m + 1.0e-6f)
                {
                    continue;
                }
                double mu_cap_c = mu_cap_m;
                double leak_c   = 1.0 - (double) grid->alpha[c];
                if (leak_c < 1.0e-5)
                {
                    leak_c = 1.0e-5;
                }
                double g_int_c = (double) grid->g_eff[c] / leak_c;
                if (gdc_max_m < 1.0e6)
                {
                    if (g_int_c > gdc_max_m + 1.0e-6)
                    {
                        continue;
                    }
                    if (cfg->pf_mode == 1u)
                    {
                        /* Exact parallel-mode DC gain G_DC = (g_int + mu*dc)/(1 - mu*dc) <= gdc_max_m */
                        double mu_gdc_c = (gdc_max_m - g_int_c) / ((gdc_max_m + 1.0) * dc_m);
                        if (mu_gdc_c < 0.0)
                        {
                            mu_gdc_c = 0.0;
                        }
                        if (mu_cap_c > mu_gdc_c)
                        {
                            mu_cap_c = mu_gdc_c;
                        }
                    }
                }
                if (cfg->pf_mode == 1u)
                {
                    /* Downward plant-attenuation passivity margin: guarantees closed-loop
                     * DC denominator D_CL(gamma) = 1 + gamma*G_int - (1-gamma)*mu*dc >= 1
                     * down to gamma = 1/3 (3x optical-gain / spider / clipping drop). */
                    double mu_pass_c = (0.50 * g_int_c) / dc_m;
                    if (mu_cap_c > mu_pass_c)
                    {
                        mu_cap_c = mu_pass_c;
                    }
                }
                size_t cidx   = (size_t) c * NBmode + m;
                double A      = (double) views->cost_ol_use[cidx];
                double B      = (double) views->cost_res_use[cidx];
                double D      = (double) views->cost_x_use[cidx];
                double denom0 = A + B - 2.0 * D;
                double denom  = denom0 + pf_hf_pen;
                double t0     = g_int_c / (1.0 + g_int_c);
                double t1     = (cfg->pf_mode == 1u) ? (dc_m / (1.0 + g_int_c)) : 0.0;
                double mu_c   = 0.0;
                if (denom0 > 1.0e-12 && denom > 1.0e-12)
                {
                    double ad    = A - D;
                    double b_res = A - (ad * ad) / denom0;
                    if (b_res < 0.0)
                    {
                        b_res = 0.0;
                    }
                    double se_ad     = sqrt(b_res * denom0 / n_dof);
                    double num       = ad - 0.90 * se_ad - w_wiener_dc * t0 * t1;
                    double denom_tot = denom + w_wiener_dc * t1 * t1 + 0.015 * b_res;
                    if (num > 0.0 && denom_tot > 1.0e-12)
                    {
                        mu_c = num / denom_tot;
                        if (mu_c > mu_cap_c)
                        {
                            mu_c = mu_cap_c;
                        }
                    }
                }
                double t_dc = (cfg->pf_mode == 1u)
                                  ? (t0 + t1 * mu_c)
                                  : (((1.0 - mu_c) * g_int_c + mu_c * dc_m) /
                                     (1.0 + (1.0 - mu_c) * g_int_c));
                double jc = A - 2.0 * (A - D) * mu_c + denom * mu_c * mu_c +
                            w_wiener_dc * t_dc * t_dc;
                if (w_dc_m > 1.0e-6)
                {
                    double e0  = (double) grid->etf2[(size_t) c * nf_comb];
                    double e10 = (double) grid->etf2[(size_t) c * nf_comb + k_10hz];
                    jc        += w_dc_m * (0.65 * e0 + 0.35 * e10);
                }
                if (!found_c || jc < best_j)
                {
                    best_j  = jc;
                    best_c  = c;
                    best_mu = mu_c;
                    found_c = 1;
                }
            }
            size_t bidx  = (size_t) best_c * NBmode + m;
            double rA    = (double) st->cost_ol_pf[bidx];
            double rB    = (double) st->cost_res[bidx];
            double rD    = (double) st->cost_x[bidx];
            double rcost = rA - 2.0 * (rA - rD) * best_mu +
                           (rA + rB - 2.0 * rD) * best_mu * best_mu;
            if (isfinite(rcost) && rcost > 0.0 && rcost < 1.0e20)
            {
                sum_opt_v += rcost;
            }
        }
        else
        {
            double lf_ol = 0.0;
            for (uint32_t k = 0; k < k_lf_end; k++)
            {
                lf_ol += (double) st->pow_ema[(size_t) k * NBmode + m];
            }
            double f_lf_ol =
                (st->ol_tot_vec[m] > 1.0e-24f) ? (lf_ol / (double) st->ol_tot_vec[m]) : 0.0;
            double w_wiener_dc = f_lf_ol * w_dc_scale;

            float best_v  = 1.0e30f;
            int   found_c = 0;
            for (uint32_t c = 0; c < nc; c++)
            {
                if (grid->alpha[c] > a_max_m + 1.0e-6f)
                {
                    continue;
                }
                double leak_c = 1.0 - (double) grid->alpha[c];
                if (leak_c < 1.0e-5)
                {
                    leak_c = 1.0e-5;
                }
                double g_int_c = (double) grid->g_eff[c] / leak_c;
                if (gdc_max_m < 1.0e6 && g_int_c > gdc_max_m + 1.0e-6)
                {
                    continue;
                }
                double t0 = g_int_c / (1.0 + g_int_c);
                float  v  = views->cost_use[(size_t) c * NBmode + m] +
                           (float) (w_wiener_dc * t0 * t0);
                if (!found_c || v < best_v)
                {
                    best_v  = v;
                    best_c  = c;
                    found_c = 1;
                }
            }
            float raw_cost = st->cost_mat[(size_t) best_c * NBmode + m];
            if (isfinite(raw_cost) && raw_cost > 0.0f && raw_cost < 1.0e20f)
            {
                sum_opt_v += (double) raw_cost;
            }
        }

        float g_raw = (grid->g_eff[best_c] / st->og_vec[m]) * st->ring_scl[m];
        if (g_raw < g_min_c)
        {
            g_raw = g_min_c;
        }
        if (g_raw > g_max_c)
        {
            g_raw = g_max_c;
        }
        float a_raw  = grid->alpha[best_c];
        float mu_raw = (float) best_mu * st->pf_ring_scl[m];
        if (mu_raw < 0.0f)
        {
            mu_raw = 0.0f;
        }
        if (mu_raw > mu_max_c)
        {
            mu_raw = mu_max_c;
        }

        /* Anti-windup clipping guard: nudge leak stronger when mode clips heavily */
        if (lim_arr != NULL && cfg->clip_thresh > 0.0f)
        {
            float cf = lim_arr[m];
            if (isfinite(cf) && cf > cfg->clip_thresh)
            {
                float a_nudge = a_raw - 0.02f;
                a_raw         = (a_nudge > cfg->cur_amin) ? a_nudge : cfg->cur_amin;
            }
        }

        st->g_tgt[m]  = g_raw;
        st->a_tgt[m]  = a_raw;
        st->mu_tgt[m] = mu_raw;
    }

    return sum_opt_v;
}

/* Stage 9: Asymmetric SNR-adaptive EMA smoothing on published (g_pub, a_pub, mu_pub) */
static void smooth_and_clamp_published(MOPT_STATE     *st,
                                       const MOPT_CFG *cfg,
                                       int             reset_now,
                                       int             reg_switch_now,
                                       uint64_t        n_updates)
{
    uint32_t NBmode    = st->NBmode;
    float    b_up_base = (cfg->ema_up > 0.01f && cfg->ema_up <= 1.0f) ? cfg->ema_up : 0.30f;
    float    b_dn_base = (cfg->ema_down > 0.01f && cfg->ema_down <= 1.0f) ? cfg->ema_down : 0.60f;
    float    mu_max_c  = (cfg->pf_mix_max < 0.0f)
                             ? 0.0f
                             : ((cfg->pf_mix_max > 1.0f) ? 1.0f : cfg->pf_mix_max);

    for (uint32_t m = 0; m < NBmode; m++)
    {
        float sn = st->mode_snr[m];
        float bu;
        float bd;
        float ba;
        if (reset_now || n_updates < 2u)
        {
            bu = 0.80f;
            bd = 0.90f;
            ba = 0.85f;
        }
        else if (reg_switch_now && sn > 2.0f)
        {
            bu = 0.60f;
            bd = 0.75f;
            ba = 0.65f;
        }
        else
        {
            float sn_f = sn / (sn + 1.5f);
            bu         = b_up_base * (0.50f + 1.00f * sn_f);
            bd         = b_dn_base * (0.75f + 0.50f * sn_f);
            if (bu > 0.80f)
            {
                bu = 0.80f;
            }
            if (bd > 0.90f)
            {
                bd = 0.90f;
            }
            /* Fast upward alpha jump if a mode shows strong DC droop on WFS */
            ba = (st->a_tgt[m] > st->a_pub[m] && st->has_wfs &&
                  st->dc_wfs[m] * st->dc_wfs[m] > 0.15f * st->ol_ms_sl[m])
                     ? 0.80f
                     : bu;
        }
        float bg = (st->g_tgt[m] < st->g_pub[m]) ? bd : bu;
        if (!st->ring_flg[m])
        {
            st->g_pub[m] = (1.0f - bg) * st->g_pub[m] + bg * st->g_tgt[m];
        }
        st->a_pub[m]  = (1.0f - ba) * st->a_pub[m] + ba * st->a_tgt[m];
        float a_cap_m = mopt_alpha_max_for_mode(cfg->cur_amin, cfg->cur_amax, cfg->alpha_max_hi, m);
        double gdc_max_m = (double) st->gdc_cap_vec[m];
        double g_eff_cur = (double) st->g_pub[m] * (double) st->og_vec[m];
        if (g_eff_cur > 1.0e-6 && gdc_max_m < 1.0e6)
        {
            double ac = 1.0 - g_eff_cur / gdc_max_m;
            if (ac < (double) cfg->cur_amin)
            {
                ac = (double) cfg->cur_amin;
            }
            if (ac < (double) a_cap_m)
            {
                a_cap_m = (float) ac;
            }
        }
        if (st->a_pub[m] < cfg->cur_amin)
        {
            st->a_pub[m] = cfg->cur_amin;
        }
        if (st->a_pub[m] > a_cap_m)
        {
            st->a_pub[m] = a_cap_m;
        }

        if (!st->pf_active[m])
        {
            st->mu_pub[m] = 0.0f;
        }
        else if (!st->ring_flg[m])
        {
            float bmu     = (st->mu_tgt[m] < st->mu_pub[m]) ? bd : bu;
            st->mu_pub[m] = (1.0f - bmu) * st->mu_pub[m] + bmu * st->mu_tgt[m];
        }
        if (st->mu_pub[m] < 0.0f)
        {
            st->mu_pub[m] = 0.0f;
        }
        float mu_pub_cap = mu_max_c;
        if (cfg->pf_mode == 1u)
        {
            double leak_pub = 1.0 - (double) st->a_pub[m];
            if (leak_pub < 1.0e-5)
            {
                leak_pub = 1.0e-5;
            }
            double g_int_pub = g_eff_cur / leak_pub;
            double dc_m      = ((double) st->pf_dc_vec[m] > 0.20) ? (double) st->pf_dc_vec[m] : 0.20;
            if (gdc_max_m < 1.0e6)
            {
                double mu_gdc = (gdc_max_m - g_int_pub) / ((gdc_max_m + 1.0) * dc_m);
                if (mu_gdc < 0.0)
                {
                    mu_gdc = 0.0;
                }
                if (mu_gdc < (double) mu_pub_cap)
                {
                    mu_pub_cap = (float) mu_gdc;
                }
            }
            double mu_pass = (0.50 * g_int_pub) / dc_m;
            if (mu_pass < (double) mu_pub_cap)
            {
                mu_pub_cap = (float) mu_pass;
            }
        }
        if (st->mu_pub[m] > mu_pub_cap)
        {
            st->mu_pub[m] = mu_pub_cap;
        }
    }
}

double mopt_select_and_smooth(MOPT_STATE            *st,
                              const MOPT_CFG        *cfg,
                              const MOPT_FREQ_GEOM  *fg,
                              const MOPT_GRID       *grid,
                              const MOPT_COST_VIEWS *views,
                              int                    any_pf_active,
                              int                    use_rv,
                              int                    reset_now,
                              int                    reg_switch_now,
                              uint64_t               n_updates,
                              const float           *og_arr,
                              const float           *mwfs_arr,
                              const float           *recgain_arr,
                              int                    use_rg,
                              const float           *lim_arr,
                              const float           *pfmat_arr,
                              uint32_t               pfmat_stride,
                              int                    pfmat_live)
{
    double rv_lo_ref = 0.0;
    prepare_selection_inputs(st, cfg, use_rv, og_arr, mwfs_arr, recgain_arr, use_rg, pfmat_arr,
                             pfmat_stride, pfmat_live, &rv_lo_ref);
    double sum_opt_v = select_optimal_targets(st, cfg, fg, grid, views, any_pf_active, use_rv,
                                              rv_lo_ref, lim_arr);
    smooth_and_clamp_published(st, cfg, reset_now, reg_switch_now, n_updates);
    return sum_opt_v;
}
