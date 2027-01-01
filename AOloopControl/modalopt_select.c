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

    /* Populate per-mode EOF self-DC gain & H_inf peak AC gain from eofPFmat for parallel-PSOL
     * stability bounds (accept preloaded non-zero matrices even if cnt0 == 0). */
    (void) pfmat_live;
    for (uint32_t m = 0; m < NBmode; m++)
    {
        st->pf_dc_vec[m]   = 0.985f;
        st->pf_hinf_vec[m] = 0.0f;
    }
    if (pfmat_arr != NULL)
    {
        MOPT_PFMAT_LAYOUT lay;
        mopt_parse_pfmat_layout(pfmat_stride, cfg->pf_order, cfg->pf_blocksize, cfg->pf_trans,
                                &lay);
        uint32_t p_tot = lay.p_ord + lay.diag_tail;
        if (p_tot > 128u) p_tot = 128u;
        double lat_c = (cfg->cur_lat > 0.0f) ? (double) cfg->cur_lat : 2.0;
        double d_arr[3];
        d_arr[0] = (lat_c > 0.5) ? (lat_c - 0.5) : 0.0;
        d_arr[1] = lat_c;
        d_arr[2] = lat_c + 0.5;
        double cw_tbl[17];
        double sw_tbl[17];
        double cd_tbl[3][17];
        double sd_tbl[3][17];
        for (int k = 0; k <= 16; k++)
        {
            double wk = (double) k * (3.14159265358979323846 / 32.0);
            cw_tbl[k] = cos(wk);
            sw_tbl[k] = sin(wk);
            for (int di = 0; di < 3; di++)
            {
                cd_tbl[di][k] = cos(wk * d_arr[di]);
                sd_tbl[di][k] = sin(wk * d_arr[di]);
            }
        }
        uint32_t row_len = lay.pb + lay.diag_tail;
        if (row_len > lay.stride) row_len = lay.stride;
        double h_taps[128];
        for (uint32_t m = 0; m < NBmode; m++)
        {
            const float *row     = &pfmat_arr[(size_t) m * lay.stride];
            double       dcs     = 0.0;
            double       l1      = 0.0;
            double       self_n2 = 0.0;
            uint32_t     nt      = 0u;
            uint32_t     n_tot   = lay.p_ord + lay.diag_tail;
            for (uint32_t t = 0; t < n_tot; t++)
            {
                double tv = mopt_pfmat_self_tap(row, &lay, m, t);
                if (!isfinite(tv)) tv = 0.0;
                dcs     += tv;
                l1      += fabs(tv);
                self_n2 += tv * tv;
                if (nt < 128u) h_taps[nt++] = tv;
            }
            if (l1 > 1.0e-6)
            {
                if (dcs < 0.0) dcs = 0.0;
                if (dcs > 1.05) dcs = 1.05;
                st->pf_dc_vec[m] = (float) dcs;

                /* Exact Nyquist positive-real passivity peak over control band f <= fs/4
                 * with +/-0.5 fr latency robustness: max Re[F(e^iw) * e^{-i w d}]. */
                double re_max = dcs;
                for (int k = 1; k <= 16; k++)
                {
                    double cw = cw_tbl[k];
                    double sw = sw_tbl[k];
                    double c  = 1.0;
                    double s  = 0.0;
                    double re = 0.0;
                    double im = 0.0;
                    for (uint32_t t = 0; t < nt; t++)
                    {
                        double hv = h_taps[t];
                        re       += hv * c;
                        im       -= hv * s;
                        double cn = c * cw - s * sw;
                        s         = s * cw + c * sw;
                        c         = cn;
                    }
                    for (int di = 0; di < 3; di++)
                    {
                        double r_rot = re * cd_tbl[di][k] + im * sd_tbl[di][k];
                        if (r_rot > re_max) re_max = r_rot;
                    }
                }
                double x_fac = 1.0;
                if (!lay.is_trans)
                {
                    double tot_n2 = 0.0;
                    for (uint32_t j = 0; j < row_len; j++)
                    {
                        double rv = (double) row[j];
                        if (isfinite(rv)) tot_n2 += rv * rv;
                    }
                    if (self_n2 > 1.0e-12 && tot_n2 > self_n2)
                    {
                        x_fac = sqrt(tot_n2 / self_n2);
                        if (x_fac > 1.50) x_fac = 1.50;
                    }
                }
                double h_eff = re_max * x_fac;
                if (h_eff < 0.20) h_eff = 0.20;
                st->pf_hinf_vec[m] = (float) h_eff;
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
                                     const float           *recgain_arr,
                                     int                    use_rg,
                                     const float           *lim_arr)
{
    uint32_t NBmode   = st->NBmode;
    uint32_t nc       = grid->ncand;
    uint32_t nf_comb  = fg->nf_comb;
    uint32_t n_free   = (cfg->n_free < NBmode) ? cfg->n_free : NBmode;
    float    g_min_c  = (cfg->g_min >= 0.0f) ? cfg->g_min : 0.0f;
    float    g_max_c  = (cfg->g_max > g_min_c) ? cfg->g_max : (g_min_c + 0.5f);
    float    mu_max_c = (cfg->pf_mix_max < 0.0f)
                            ? 0.0f
                            : ((cfg->pf_mix_max > 1.0f) ? 1.0f : cfg->pf_mix_max);
    int      dc_cap_on = (cfg->dc_uncorr_max > 0.0f && cfg->dc_uncorr_max < 1.0f);
    double   dc_cap_g  = dc_cap_on ? (double) cfg->dc_uncorr_max : 1.0;
    double   pf_lk     = (cfg->pf_leak > 0.0f) ? (double) cfg->pf_leak : 0.0;
    uint32_t pf_lk0    = cfg->pf_leak_start;
    uint32_t k_lf_end  = (fg->df_lo > 1.0e-6) ? ((uint32_t) floor(1.0 / fg->df_lo) + 1u) : 1u;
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
        double   og_m    = (double) st->og_vec[m];
        double   ge_min  = (double) g_min_c * og_m;
        double   ge_max  = (double) g_max_c * og_m;
        /* Fisher conditioning DC windup weight (zero on well-conditioned modes; avoids
         * broadband-SNR double-counting that forced >40% DC leak and suppressed PF mix). */
        double   cond_dc = (use_rv && m >= n_free && rv_lo_ref > 1.0e-24 &&
                            (double) st->rv_ol_vec[m] > rv_lo_ref)
                               ? ((double) cfg->lam_dm *
                                  ((double) st->rv_ol_vec[m] / rv_lo_ref - 1.0))
                               : 0.0;
        double   w_dc_scale = cond_dc;
        double   gdc_max_m =
            (use_rv && m >= n_free && rv_lo_ref > 1.0e-24)
                ? mopt_rv_gdc_max((double) cfg->rv_gdc_scale, (double) st->rv_ol_vec[m], rv_lo_ref)
                : 1.0e9;
        st->gdc_cap_vec[m] = (float) ((gdc_max_m > 1.0e8) ? 1.0e8 : gdc_max_m);
        float a_max_m =
            mopt_alpha_max_for_mode(cfg->cur_amin, cfg->cur_amax, cfg->alpha_max_hi, m);

        /* Determine if mode m genuinely cannot meet dc_uncorr_max without losing control:
         * active stroke clipping, active lag-d ringing backoff, near-blind reconstructor
         * gain, or Fisher static-windup ceiling below 1/dc_cap - 1. */
        int is_clip = (lim_arr != NULL && cfg->clip_thresh > 0.0f && isfinite(lim_arr[m]) &&
                       lim_arr[m] > cfg->clip_thresh);
        int is_ring = (st->ring_flg[m] != 0u ||
                       (st->ring_scl[m] < 0.50f && st->ring_cln[m] < 4u));
        int is_blind_rg = (use_rg && recgain_arr != NULL && isfinite(recgain_arr[m]) &&
                           recgain_arr[m] < 0.30f);
        int is_div      = (st->has_wfs && st->ol_ms_sl[m] > 1.0e-12f &&
                           st->wfs_ms_sl[m] > 1.50f * st->ol_ms_sl[m]);
        double dc_gdc_floor = (gdc_max_m < 1.0e6) ? (1.0 / (1.0 + gdc_max_m)) : 0.0;
        double dc_lim_m     = 1.0;
        st->dc_excused[m]   = 0u;
        if (dc_cap_on)
        {
            if (is_clip || is_ring || is_blind_rg || is_div)
            {
                dc_lim_m          = 1.0;
                st->dc_excused[m] = 1u;
            }
            else if (dc_gdc_floor > dc_cap_g + 1.0e-6)
            {
                dc_lim_m          = dc_gdc_floor;
                st->dc_excused[m] = 1u;
            }
            else
            {
                dc_lim_m = dc_cap_g;
            }
        }

        if (any_pf_active && st->pf_active[m] && mu_max_c > 1.0e-4f)
        {
            /* Exact OLS with James-Stein quadratic shrinkage + symmetric slew penalty */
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
            if (cfg->pf_mode == 1u && st->pf_hinf_vec[m] > 1.0e-3f)
            {
                /* Nyquist passivity cap: guarantees Re[1 - mu*(1-gamma)*F(e^iw)*z^-d] >= 0.20
                 * across f <= fs/4. Well-conditioned, healthy modes retain a 50% sudden
                 * unmodeled optical-gain collapse margin (g_floor <= 0.50); poorly sensed,
                 * anomalous, or ringing/clipping modes smoothly revert to g_floor = 0
                 * (full total-blindness passivity 0.80 / pf_hinf_vec[m]). */
                double g_floor = 0.0;
                if (!is_ring && !is_clip && !is_blind_rg && !is_div)
                {
                    double og_tr = (og_m < 1.0) ? ((og_m > 0.0) ? og_m : 0.0) : 1.0;
                    double rv_ex =
                        (use_rv && rv_lo_ref > 1.0e-24 && (double) st->rv_ol_vec[m] > rv_lo_ref)
                            ? ((double) st->rv_ol_vec[m] / rv_lo_ref - 1.0)
                            : 0.0;
                    g_floor = 0.50 * og_tr / (1.0 + 0.50 * rv_ex + 2.0 * exc_rv);
                    if (g_floor > 0.50)
                    {
                        g_floor = 0.50;
                    }
                }
                double h_pass = (1.0 - g_floor) * (double) st->pf_hinf_vec[m];
                /* Store effective (1 - g_floor)*H_eff so smooth_and_clamp_published()
                 * enforces the identical conditioning-aware passivity bound. */
                st->pf_hinf_vec[m] = (float) h_pass;
                double mu_sg       = (h_pass > 1.0e-3) ? (0.80 / h_pass) : 1.0;
                if (mu_cap_m > mu_sg)
                {
                    mu_cap_m = mu_sg;
                }
            }
            if (cfg->pf_mode != 1u && gdc_max_m < 1.0e6)
            {
                double mu_gdc = 1.0 - 1.0 / (1.0 + 0.5 * gdc_max_m);
                if (mu_cap_m > mu_gdc)
                {
                    mu_cap_m = mu_gdc;
                }
            }
            double n_dof     = (st->n_eff_pf[m] > 64.0f) ? ((double) st->n_eff_pf[m] / 8.0) : 8.0;
            double pf_hf_pen = ((double) cfg->lam_dm + (double) cfg->lam_slew +
                                4.0 * (double) st->d_lam_m[m]) *
                               (double) st->pf_hf_var[m];

            double   best_j     = 1.0e30;
            int      found_c    = 0;
            uint32_t fb_c       = 0;
            double   fb_mu      = 0.0;
            double   fb_dc      = 1.0e30;
            double   fb_j       = 1.0e30;
            int      found_fb   = 0;
            for (uint32_t c = 0; c < nc; c++)
            {
                if (grid->alpha[c] > a_max_m + 1.0e-6f)
                {
                    continue;
                }
                double ge_c = (double) grid->g_eff[c];
                if (g_min_c > 1.0e-5f && ge_c < 0.5 * ge_min)
                {
                    continue;
                }
                if (ge_c > ge_max + 1.0e-4)
                {
                    continue;
                }
                double mu_cap_c = mu_cap_m;
                double leak_c   = 1.0 - (double) grid->alpha[c];
                if (leak_c < 1.0e-6)
                {
                    leak_c = 1.0e-6;
                }
                double g_int_c = ge_c / leak_c;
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
                    /* DC + finite-bandwidth optical-gain passivity margin:
                     * - At DC (w=0): D_CL(gamma) >= 1 down to gamma = 1/3 -> 0.50*G_int
                     * - At w_ac = 0.055 rad/fr (~9 Hz @ 1 kHz, ~18 Hz @ 2 kHz):
                     *   |C_int(w_ac)| >= mu*dc protects against 2x dynamic optical-gain
                     *   drops and prevents g_eff from starving to g_min under high mu. */
                    double c_ac_c    = ge_c / hypot(leak_c, 0.055);
                    double pass_lim  = (0.50 * g_int_c < c_ac_c) ? (0.50 * g_int_c) : c_ac_c;
                    double mu_pass_c = pass_lim / dc_m;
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
                    double ad = A - D;
                    if (ad > 0.0)
                    {
                        double b_res = A - (ad * ad) / denom0;
                        if (b_res < 0.0)
                        {
                            b_res = 0.0;
                        }
                        /* Exact James-Stein quadratic shrinkage: kills <=1-sigma noise/bad PF
                         * while remaining asymptotically unbiased for significant PF gain. */
                        double var_ad = (b_res * denom0) / n_dof;
                        double js_shr = 1.0 - var_ad / (ad * ad + 1.0e-30);
                        if (js_shr > 0.0)
                        {
                            double num       = js_shr * ad - w_wiener_dc * t0 * t1;
                            double denom_tot = denom + w_wiener_dc * t1 * t1 + 0.005 * b_res;
                            if (num > 0.0 && denom_tot > 1.0e-12)
                            {
                                mu_c = num / denom_tot;
                                if (mu_c > mu_cap_c)
                                {
                                    mu_c = mu_cap_c;
                                }
                            }
                        }
                    }
                }
                double t_dc = (cfg->pf_mode == 1u)
                                  ? (t0 + t1 * mu_c)
                                  : (((1.0 - mu_c) * g_int_c + mu_c * dc_m) /
                                     (1.0 + (1.0 - mu_c) * g_int_c));
                double jc = A - 2.0 * (A - D) * mu_c + denom * mu_c * mu_c +
                            w_wiener_dc * t_dc * t_dc;

                double ge_eval = (ge_c < ge_min) ? ge_min : ((ge_c > ge_max) ? ge_max : ge_c);
                double dc_c    = mopt_dc_uncorr_eval(cfg->pf_mode, ge_eval, (double) grid->alpha[c],
                                                     mu_c, dc_m, pf_lk, pf_lk0, m);

                if (dc_lim_m >= 0.999 || dc_c <= dc_lim_m + 1.0e-6)
                {
                    if (!found_c || jc < best_j)
                    {
                        best_j  = jc;
                        best_c  = c;
                        best_mu = mu_c;
                        found_c = 1;
                    }
                }
                if (!found_fb || dc_c < fb_dc - 1.0e-6 ||
                    (fabs(dc_c - fb_dc) <= 1.0e-6 && jc < fb_j))
                {
                    fb_dc    = dc_c;
                    fb_j     = jc;
                    fb_c     = c;
                    fb_mu    = mu_c;
                    found_fb = 1;
                }
            }
            if (!found_c && found_fb)
            {
                best_c            = fb_c;
                best_mu           = fb_mu;
                st->dc_excused[m] = 1u;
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

            float    best_v   = 1.0e30f;
            int      found_c  = 0;
            uint32_t fb_c     = 0;
            double   fb_dc    = 1.0e30;
            float    fb_v     = 1.0e30f;
            int      found_fb = 0;
            for (uint32_t c = 0; c < nc; c++)
            {
                if (grid->alpha[c] > a_max_m + 1.0e-6f)
                {
                    continue;
                }
                double ge_c = (double) grid->g_eff[c];
                if (g_min_c > 1.0e-5f && ge_c < 0.5 * ge_min)
                {
                    continue;
                }
                if (ge_c > ge_max + 1.0e-4)
                {
                    continue;
                }
                double leak_c = 1.0 - (double) grid->alpha[c];
                if (leak_c < 1.0e-6)
                {
                    leak_c = 1.0e-6;
                }
                double g_int_c = ge_c / leak_c;
                if (gdc_max_m < 1.0e6 && g_int_c > gdc_max_m + 1.0e-6)
                {
                    continue;
                }
                double t0 = g_int_c / (1.0 + g_int_c);
                float  v  = views->cost_use[(size_t) c * NBmode + m] +
                           (float) (w_wiener_dc * t0 * t0);

                double ge_eval = (ge_c < ge_min) ? ge_min : ((ge_c > ge_max) ? ge_max : ge_c);
                double dc_c    = mopt_dc_uncorr_eval(cfg->pf_mode, ge_eval, (double) grid->alpha[c],
                                                     0.0, 0.0, pf_lk, pf_lk0, m);

                if (dc_lim_m >= 0.999 || dc_c <= dc_lim_m + 1.0e-6)
                {
                    if (!found_c || v < best_v)
                    {
                        best_v  = v;
                        best_c  = c;
                        found_c = 1;
                    }
                }
                if (!found_fb || dc_c < fb_dc - 1.0e-6 ||
                    (fabs(dc_c - fb_dc) <= 1.0e-6 && v < fb_v))
                {
                    fb_dc    = dc_c;
                    fb_v     = v;
                    fb_c     = c;
                    found_fb = 1;
                }
            }
            if (!found_c && found_fb)
            {
                best_c            = fb_c;
                st->dc_excused[m] = 1u;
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

        /* Continuous DC-ceiling refinement on target alpha so discrete alpha quantization
         * or og_vec != 1 never violates dc_lim_m on controllable modes. */
        if (dc_lim_m < 0.999 && !st->dc_excused[m])
        {
            double dc_m_use = (any_pf_active && st->pf_active[m])
                                  ? (((double) st->pf_dc_vec[m] > 0.20) ? (double) st->pf_dc_vec[m]
                                                                        : 0.20)
                                  : 0.0;
            double a_floor = mopt_alpha_floor_for_dc(cfg->pf_mode, (double) g_raw * og_m,
                                                     (double) mu_raw, dc_m_use, pf_lk, pf_lk0, m,
                                                     dc_lim_m, (double) cfg->cur_amin,
                                                     (double) a_max_m);
            if ((double) a_raw < a_floor)
            {
                a_raw = (float) a_floor;
            }
        }

        /* Anti-windup guard: strengthen leak & back off PF feedforward on clip/diverge */
        if (is_clip || is_div)
        {
            float clip_f =
                (is_clip && lim_arr != NULL && isfinite(lim_arr[m])) ? lim_arr[m] : 0.0f;
            if (clip_f < 0.0f) clip_f = 0.0f;
            else if (clip_f > 1.0f) clip_f = 1.0f;
            float a_nudge = a_raw - (0.02f + 0.08f * clip_f);
            if (is_clip && clip_f > 0.25f && a_nudge > 0.94f)
            {
                a_nudge = 0.94f;
            }
            a_raw = (a_nudge > cfg->cur_amin) ? a_nudge : cfg->cur_amin;
            if (is_clip)
            {
                float pf_scale = 1.0f - 1.25f * clip_f;
                if (pf_scale < 0.0f) pf_scale = 0.0f;
                mu_raw *= pf_scale;
            }
            else if (is_div)
            {
                mu_raw *= 0.5f;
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
    int      dc_cap_on = (cfg->dc_uncorr_max > 0.0f && cfg->dc_uncorr_max < 1.0f);
    double   dc_cap_g  = dc_cap_on ? (double) cfg->dc_uncorr_max : 1.0;
    double   pf_lk     = (cfg->pf_leak > 0.0f) ? (double) cfg->pf_leak : 0.0;
    uint32_t pf_lk0    = cfg->pf_leak_start;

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
            /* Fast upward alpha jump on strong WFS DC droop; fast downward backoff on excuse */
            if (st->a_tgt[m] < st->a_pub[m] && st->dc_excused[m])
            {
                ba = bd;
            }
            else if (st->a_tgt[m] > st->a_pub[m] && st->has_wfs &&
                     st->dc_wfs[m] * st->dc_wfs[m] > 0.15f * st->ol_ms_sl[m])
            {
                ba = 0.80f;
            }
            else
            {
                ba = bu;
            }
        }
        float bg = (st->g_tgt[m] < st->g_pub[m] ||
                    (st->g_tgt[m] > st->g_pub[m] && st->mu_tgt[m] < st->mu_pub[m] - 0.15f))
                       ? bd
                       : bu;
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
        if (st->mu_pub[m] > mu_max_c)
        {
            st->mu_pub[m] = mu_max_c;
        }

        /* Enforce DC uncorrected ceiling continuously on published alpha before passivity clamp
         * so EMA lag between g_pub, a_pub, and mu_pub neither breaks dc_uncorr_max nor stalls
         * mu_pass on controllable modes. */
        if (dc_cap_on && !st->dc_excused[m] && !st->ring_flg[m])
        {
            double dc_m_use = st->pf_active[m]
                                  ? (((double) st->pf_dc_vec[m] > 0.20) ? (double) st->pf_dc_vec[m]
                                                                        : 0.20)
                                  : 0.0;
            double a_floor = mopt_alpha_floor_for_dc(cfg->pf_mode, g_eff_cur,
                                                     (double) st->mu_pub[m], dc_m_use, pf_lk,
                                                     pf_lk0, m, dc_cap_g, (double) cfg->cur_amin,
                                                     (double) a_cap_m);
            if ((double) st->a_pub[m] < a_floor)
            {
                st->a_pub[m] = (float) a_floor;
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

        float mu_pub_cap = mu_max_c;
        if (cfg->pf_mode == 1u)
        {
            double leak_pub = 1.0 - (double) st->a_pub[m];
            if (leak_pub < 1.0e-6)
            {
                leak_pub = 1.0e-6;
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
            double c_ac_pub = g_eff_cur / hypot(leak_pub, 0.055);
            double pass_pub = (0.50 * g_int_pub < c_ac_pub) ? (0.50 * g_int_pub) : c_ac_pub;
            double mu_pass  = pass_pub / dc_m;
            if (mu_pass < (double) mu_pub_cap)
            {
                mu_pub_cap = (float) mu_pass;
            }
            if (st->pf_hinf_vec[m] > 1.0e-3f)
            {
                double mu_sg = 0.80 / (double) st->pf_hinf_vec[m];
                if (mu_sg < (double) mu_pub_cap)
                {
                    mu_pub_cap = (float) mu_sg;
                }
            }
        }
        if (st->mu_pub[m] > mu_pub_cap)
        {
            st->mu_pub[m] = mu_pub_cap;
            /* Re-enforce DC ceiling with the reduced mu_pub (raising alpha only widens
             * passivity margin, so both constraints hold simultaneously). */
            if (dc_cap_on && !st->dc_excused[m] && !st->ring_flg[m])
            {
                double dc_m_use = st->pf_active[m]
                                      ? (((double) st->pf_dc_vec[m] > 0.20)
                                             ? (double) st->pf_dc_vec[m]
                                             : 0.20)
                                      : 0.0;
                double a_fl2 = mopt_alpha_floor_for_dc(cfg->pf_mode, g_eff_cur,
                                                       (double) st->mu_pub[m], dc_m_use, pf_lk,
                                                       pf_lk0, m, dc_cap_g,
                                                       (double) cfg->cur_amin, (double) a_cap_m);
                if ((double) st->a_pub[m] < a_fl2)
                {
                    st->a_pub[m] = (float) a_fl2;
                }
            }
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
                                              rv_lo_ref, recgain_arr, use_rg, lim_arr);
    smooth_and_clamp_published(st, cfg, reset_now, reg_switch_now, n_updates);
    return sum_opt_v;
}
