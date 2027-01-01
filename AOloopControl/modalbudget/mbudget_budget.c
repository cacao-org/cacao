// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    mbudget_budget.c
 * @brief   Fused SIMD/OpenMP per-mode closed-loop residual variance breakdown
 *          (photon, RON, lag/prediction, DC/leak, narrowband vibrations, probe,
 *          servo overshoot, cross-EOF noise, counterfactual no-PF, and closure)
 *          plus buffered CSV time-trace output.
 */

#ifdef _OPENMP
#    include <omp.h>
#endif
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "AOloopControl/modalbudget/mbudget_internal.h"

/* Fast in-place insertion-sort median for small arrays (n <= 16, L1 stack) */
static inline float small_median_f32(float *arr, uint32_t n)
{
    if (n == 0u) return 0.0f;
    for (uint32_t i = 1u; i < n; i++)
    {
        float    key = arr[i];
        uint32_t j   = i;
        while (j > 0u && arr[j - 1u] > key)
        {
            arr[j] = arr[j - 1u];
            j--;
        }
        arr[j] = key;
    }
    if ((n & 1u) != 0u)
    {
        return arr[n >> 1u];
    }
    return 0.5f * (arr[(n >> 1u) - 1u] + arr[n >> 1u]);
}

/* Bonferroni-guarded harmonic narrowband vibration detector on one mode's L1 spectra */
static inline float detect_vib_mode(const float *MILK_RESTRICT dyn_net,
                                    const float *MILK_RESTRICT res_noi,
                                    const MBUDGET_GEOM        *g,
                                    uint32_t                   dc_end_k,
                                    float                      n_eff_m,
                                    uint32_t                   dec_fill,
                                    float                      thr,
                                    uint32_t                   k_max)
{
    float n_indep_hi = n_eff_m / (float) g->nseg_hi;
    if (n_indep_hi < 1.5f) n_indep_hi = 1.5f;
    float z_hi = 5.5f / sqrtf(n_indep_hi);

    uint32_t dfill_use  = (dec_fill > 0u && dec_fill < g->l_dec) ? dec_fill : g->l_dec;
    float    n_indep_lo = n_eff_m / (float) (g->decim * dfill_use);
    if (n_indep_lo < 1.0f) n_indep_lo = 1.0f;
    float z_lo = 6.0f / sqrtf(n_indep_lo);

    const uint32_t b_start[2] = { 1u, g->k_lo_end + 1u };
    const uint32_t b_end[2]   = { g->k_lo_end, k_max };
    const float    b_z[2]     = { z_lo, z_hi };
    const uint32_t hw         = 6u;
    const uint32_t guard      = 2u;

    float vib_sum = 0.0f;
    float nbr_t[16];
    float nbr_s[16];

    for (int bi = 0; bi < 2; bi++)
    {
        uint32_t ks = b_start[bi];
        uint32_t ke = b_end[bi];
        if (ke <= ks + 4u) continue;
        float z_use = b_z[bi];

        for (uint32_t k = ks; k < ke; k++)
        {
            if (k < dc_end_k) continue;
            float sig_k = (dyn_net[k] > 0.0f) ? dyn_net[k] : 0.0f;
            float noi_k = (res_noi[k] > 0.0f) ? res_noi[k] : 0.0f;
            float tot_k = sig_k + noi_k;
            if (sig_k <= 1.0e-30f) continue;

            uint32_t cnt = 0u;
            uint32_t lo1 = (k > ks + hw) ? (k - hw) : ks;
            uint32_t hi1 = (k > ks + guard) ? (k - guard) : ks;
            for (uint32_t j = lo1; j < hi1 && cnt < 16u; j++)
            {
                float sj     = (dyn_net[j] > 0.0f) ? dyn_net[j] : 0.0f;
                float nj     = (res_noi[j] > 0.0f) ? res_noi[j] : 0.0f;
                nbr_s[cnt]   = sj;
                nbr_t[cnt++] = sj + nj;
            }
            uint32_t lo2 = k + guard + 1u;
            uint32_t hi2 = (k + hw + 1u < ke) ? (k + hw + 1u) : ke;
            for (uint32_t j = lo2; j < hi2 && cnt < 16u; j++)
            {
                float sj     = (dyn_net[j] > 0.0f) ? dyn_net[j] : 0.0f;
                float nj     = (res_noi[j] > 0.0f) ? res_noi[j] : 0.0f;
                nbr_s[cnt]   = sj;
                nbr_t[cnt++] = sj + nj;
            }
            if (cnt == 0u) continue;
            float cont_t = small_median_f32(nbr_t, cnt);
            float cont_s = small_median_f32(nbr_s, cnt);
            float base_t = (cont_t > noi_k) ? cont_t : noi_k;

            if (tot_k > thr * base_t && tot_k > base_t * (1.0f + z_use) &&
                sig_k > thr * ((cont_s > 1.0e-30f) ? cont_s : 1.0e-30f))
            {
                float exc = tot_k - base_t;
                if (exc > 0.0f) vib_sum += exc;
            }
        }
    }
    return vib_sum;
}

MILK_HOT void mbudget_eval_step(MBUDGET_STATE            *st,
                                const MBUDGET_CFG        *cfg,
                                const float *MILK_RESTRICT g_live,
                                const float *MILK_RESTRICT a_live,
                                const float *MILK_RESTRICT u_live,
                                const float *MILK_RESTRICT pfstat_live,
                                const float *MILK_RESTRICT og_vec,
                                const float *MILK_RESTRICT recvar_ol,
                                int                        has_pf,
                                int                        has_probe,
                                float                      eta_phot,
                                MBUDGET_SUMMARY           *sum_out)
{
    const uint32_t           M        = st->nbmode;
    const MBUDGET_GEOM      *g        = &st->geom;
    const MBUDGET_EOF_CACHE *eof      = &st->eof;
    const uint32_t           nf_comb  = g->nf_comb;
    const uint32_t           nf_pad   = g->nf_pad;
    const uint32_t           pf_mode  = cfg->pf_mode;
    const float              pf_leak  = (cfg->pf_leak > 0.0f) ? cfg->pf_leak : 0.0f;
    const uint32_t           pf_l0    = cfg->pf_leak_start;
    const float              eta_p    = (eta_phot < 0.0f) ? 0.0f : ((eta_phot > 1.0f) ? 1.0f : eta_phot);
    const float              eta_r    = 1.0f - eta_p;
    const int                nth      = (cfg->n_threads > 0) ? cfg->n_threads : 1;
    const uint32_t           vib_cap  = (cfg->vib_mode_max == 0u || cfg->vib_mode_max > M)
                                            ? M
                                            : cfg->vib_mode_max;
    const float              vib_thr  = (cfg->vib_ratio_thr > 1.5f) ? cfg->vib_ratio_thr : 4.5f;
    const float              vib_fmax = (float) ((cfg->vib_max_freq_frac > 0.05f &&
                                                  cfg->vib_max_freq_frac <= 0.45f)
                                                     ? cfg->vib_max_freq_frac
                                                     : 0.30f) *
                                        (float) g->fs_hz;

    uint32_t k_vib_max = nf_comb - 2u;
    for (uint32_t k = 0u; k < nf_comb; k++)
    {
        if (g->f_comb[k] > vib_fmax)
        {
            k_vib_max = (k > 2u) ? k : 2u;
            break;
        }
    }

    /* Update sparse cross-mode EOF noise coefficients (Cxx, Cyy, Cxy) once per slice */
    if (has_pf && eof->ready && eof->pf_trans)
    {
        mbudget_eof_update_xnoise_coeffs(eof, st->nvar_ema, st->cxx_m, st->cyy_m, st->cxy_m, nth);
    }

    float *MILK_RESTRICT col_tot   = &st->out_cols[(size_t) MB_COL_TOT_SKY * M];
    float *MILK_RESTRICT col_phot  = &st->out_cols[(size_t) MB_COL_PHOT * M];
    float *MILK_RESTRICT col_ron   = &st->out_cols[(size_t) MB_COL_RON * M];
    float *MILK_RESTRICT col_lag   = &st->out_cols[(size_t) MB_COL_LAG_PRED * M];
    float *MILK_RESTRICT col_dc    = &st->out_cols[(size_t) MB_COL_DC_LEAK * M];
    float *MILK_RESTRICT col_vib   = &st->out_cols[(size_t) MB_COL_VIB * M];
    float *MILK_RESTRICT col_prb   = &st->out_cols[(size_t) MB_COL_PROBE * M];
    float *MILK_RESTRICT col_ovsh  = &st->out_cols[(size_t) MB_COL_OVERSHOOT * M];
    float *MILK_RESTRICT col_xeof  = &st->out_cols[(size_t) MB_COL_NOISE_XEOF * M];
    float *MILK_RESTRICT col_nflg  = &st->out_cols[(size_t) MB_COL_NOPF_LAG * M];
    float *MILK_RESTRICT col_nfno  = &st->out_cols[(size_t) MB_COL_NOPF_NOISE * M];
    float *MILK_RESTRICT col_wfso  = &st->out_cols[(size_t) MB_COL_WFS_OBS * M];
    float *MILK_RESTRICT col_wfsm  = &st->out_cols[(size_t) MB_COL_WFS_MOD * M];
    float *MILK_RESTRICT col_n1fr  = &st->out_cols[(size_t) MB_COL_NOISE_1FR * M];

    const float *MILK_RESTRICT bw_frac = g->bw_frac;
    const float *MILK_RESTRICT z1_re   = g->z1_re;
    const float *MILK_RESTRICT z1_im   = g->z1_im;
    const float                df_lo_h = (float) (0.5 * g->df_lo);
    const float                fs_inv2pi = (float) (g->fs_hz / (2.0 * M_PI));

    /* Fused L1-resident OpenMP loop over all modes */
#pragma omp parallel num_threads(nth) if (parallel : nth > 1)
    {
        MILK_ALIGNED(64) float dyn_net[MBUDGET_MAX_NF];
        MILK_ALIGNED(64) float eff_noi[MBUDGET_MAX_NF];

#pragma omp for schedule(static)
        for (uint32_t m = 0u; m < M; m++)
        {
            float gm = (g_live != NULL && isfinite(g_live[m]) && g_live[m] > 0.0f) ? g_live[m]
                                                                                  : 0.0f;
            float am = (a_live != NULL && isfinite(a_live[m])) ? a_live[m] : 0.99f;
            if (am < 0.0f) am = 0.0f;
            else if (am > 0.999999f) am = 0.999999f;
            float ogm = (og_vec != NULL && isfinite(og_vec[m]) && og_vec[m] > 0.05f) ? og_vec[m]
                                                                                     : 1.0f;
            float ge  = gm * ogm;

            float um_raw = 0.0f;
            if (has_pf && u_live != NULL && isfinite(u_live[m]))
            {
                float pst = (pfstat_live != NULL) ? pfstat_live[m] : 1.0f;
                if (pst < 0.0f) pst = 0.0f;
                else if (pst > 1.0f) pst = 1.0f;
                um_raw = u_live[m] * pst;
                if (um_raw < 0.0f) um_raw = 0.0f;
                else if (um_raw > 1.0f) um_raw = 1.0f;
            }
            float pf_mm = 1.0f;
            if (pf_leak > 0.0f && m >= pf_l0)
            {
                pf_mm = 1.0f - pf_leak * (1.0f - am);
                if (pf_mm < 0.0f) pf_mm = 0.0f;
                else if (pf_mm > 1.0f) pf_mm = 1.0f;
            }
            const float u_eff  = um_raw * pf_mm;
            const int   pf_on  = (u_eff > 1.0e-5f);
            const float nvar_m = (st->nvar_ema[m] > 0.0f) ? st->nvar_ema[m] : 0.0f;
            const float omu_e  = 1.0f - u_eff;
            const float omu_e2 = omu_e * omu_e;
            const float u_e2   = u_eff * u_eff;
            const float two_uo = 2.0f * u_eff * omu_e;
            const float omu_r  = 1.0f - um_raw;

            const float *MILK_RESTRICT hr_p =
                g->plant_per_mode ? &g->h_re[(size_t) m * nf_pad] : g->h_re;
            const float *MILK_RESTRICT hi_p =
                g->plant_per_mode ? &g->h_im[(size_t) m * nf_pad] : g->h_im;
            const float *MILK_RESTRICT eo = &st->pow_ol_ema[(size_t) m * nf_pad];
            const float *MILK_RESTRICT ew = &st->pow_wfs_ema[(size_t) m * nf_pad];
            const float *MILK_RESTRICT er = &st->pow_res_ema[(size_t) m * nf_pad];
            const float *MILK_RESTRICT ex = &st->xre_or_ema[(size_t) m * nf_pad];
            const float *MILK_RESTRICT ep = &st->pow_probe_ema[(size_t) m * nf_pad];

            const float *MILK_RESTRICT fmr = (pf_on && eof->ready)
                                                 ? &eof->f_mm_re[(size_t) m * nf_pad]
                                                 : NULL;
            const float *MILK_RESTRICT fmi = (pf_on && eof->ready)
                                                 ? &eof->f_mm_im[(size_t) m * nf_pad]
                                                 : NULL;
            const float *MILK_RESTRICT gxr = (pf_on && eof->ready && eof->pf_trans)
                                                 ? &eof->w_gx_re[(size_t) m * nf_pad]
                                                 : NULL;
            const float *MILK_RESTRICT gxi = (pf_on && eof->ready && eof->pf_trans)
                                                 ? &eof->w_gx_im[(size_t) m * nf_pad]
                                                 : NULL;
            const float *MILK_RESTRICT gyr = (pf_on && eof->ready && eof->pf_trans)
                                                 ? &eof->w_gy_re[(size_t) m * nf_pad]
                                                 : NULL;
            const float *MILK_RESTRICT gyi = (pf_on && eof->ready && eof->pf_trans)
                                                 ? &eof->w_gy_im[(size_t) m * nf_pad]
                                                 : NULL;

            const float cxx    = (gxr != NULL) ? st->cxx_m[m] : 0.0f;
            const float cyy    = (gyr != NULL) ? st->cyy_m[m] : 0.0f;
            const float cxy2   = (gxr != NULL) ? (2.0f * st->cxy_m[m]) : 0.0f;
            const int   has_lo = (pf_on && eof->ready && eof->pf_trans && eof->f_lo_off2 != NULL &&
                                m < eof->n_lo);
            const int   has_bk = (pf_on && eof->ready && !eof->pf_trans && eof->f_blk_off2 != NULL &&
                                eof->block_size > 1u);

            /* DC / leak corner bin index */
            float f_lk = (1.0f - am) * fs_inv2pi;
            if (f_lk < df_lo_h) f_lk = df_lo_h;
            uint32_t dc_end_k = 1u;
            while (dc_end_k < g->k_lo_end && g->f_comb[dc_end_k] <= f_lk)
            {
                dc_end_k++;
            }

            double acc_n_self = 0.0;
            double acc_n_x    = 0.0;
            double acc_dyn    = 0.0;
            double acc_dc     = 0.0;
            double acc_ovsh   = 0.0;
            double acc_prb    = 0.0;
            double acc_nf_n   = 0.0;
            double acc_nf_l   = 0.0;
            double acc_wfso   = 0.0;
            double acc_wfsm   = 0.0;

            for (uint32_t k = 0u; k < nf_comb; k++)
            {
                float hr  = hr_p[k];
                float hi  = hi_p[k];
                float h2  = hr * hr + hi * hi;
                float z1r = z1_re[k];
                float z1i = z1_im[k];

                /* Integrator sensitivity S_int = D / (D + ge * H) */
                float dr    = 1.0f - am * z1r;
                float di    = -am * z1i;
                float clr   = dr + ge * hr;
                float cli   = di + ge * hi;
                float invcl = 1.0f / (clr * clr + cli * cli + 1.0e-24f);
                float sir   = (dr * clr + di * cli) * invcl;
                float sii   = (di * clr - dr * cli) * invcl;
                float si2   = sir * sir + sii * sii;
                float tir   = 1.0f - sir;
                float tii   = -sii;
                float ti2   = tir * tir + tii * tii;

                /* Combined sensitivity S_comb, T_comb & model WFS power */
                float f_re = pf_on ? (fmr ? fmr[k] : 1.0f) : 0.0f;
                float f_im = pf_on ? (fmi ? fmi[k] : 0.0f) : 0.0f;
                float hfr  = u_eff * (hr * f_re - hi * f_im);
                float hfi  = u_eff * (hr * f_im + hi * f_re);

                float scr, sci, x_g2, wmod_k;
                if (LIKELY(pf_mode == 1u))
                {
                    /* Parallel residual-integrator */
                    float pr = 1.0f - hfr;
                    float pi = -hfi;
                    scr      = sir * pr - sii * pi;
                    sci      = sir * pi + sii * pr;
                    float pe = pf_on ? (omu_e2 * eo[k] + u_e2 * er[k] + two_uo * ex[k]) : eo[k];
                    if (pe < 0.0f) pe = 0.0f;
                    wmod_k = si2 * pe;
                    x_g2   = si2 * u_e2 * h2;
                }
                else
                {
                    /* Legacy convex blend */
                    float dcr  = 1.0f - omu_r * am * z1r;
                    float dci  = -omu_r * am * z1i;
                    float dnr  = dcr + omu_r * ge * hr;
                    float dni  = dci + omu_r * ge * hi;
                    float invd = 1.0f / (dnr * dnr + dni * dni + 1.0e-24f);
                    float nr   = dcr - hfr;
                    float ni   = dci - hfi;
                    scr        = (nr * dnr + ni * dni) * invd;
                    sci        = (ni * dnr - nr * dni) * invd;
                    float scv2 = (dcr * dcr + dci * dci) * invd;
                    float pe   = pf_on ? (omu_e2 * eo[k] + u_e2 * er[k] + two_uo * ex[k]) : eo[k];
                    if (pe < 0.0f) pe = 0.0f;
                    wmod_k = scv2 * pe;
                    x_g2   = u_e2 * h2 * invd;
                }

                float sc2 = scr * scr + sci * sci;
                float tcr = 1.0f - scr;
                float tci = -sci;
                float tc2 = tcr * tcr + tci * tci;

                /* White noise (self) + cross-mode EOF noise */
                float wb      = bw_frac[k] * nvar_m;
                float n_selfk = tc2 * wb;
                float e_selfk = sc2 * wb;

                float x_sum = 0.0f;
                if (gxr != NULL)
                {
                    float xr = gxr[k];
                    float xi = gxi[k];
                    float yr = gyr[k];
                    float yi = gyi[k];
                    x_sum   += (xr * xr + xi * xi) * cxx + (yr * yr + yi * yi) * cyy +
                             (xr * yr + xi * yi) * cxy2;
                }
                if (UNLIKELY(has_lo))
                {
                    const uint32_t nl = eof->n_lo;
                    for (uint32_t j = 0u; j < nl; j++)
                    {
                        x_sum += eof->f_lo_off2[((size_t) m * nl + j) * nf_pad + k] *
                                 st->nvar_ema[j];
                    }
                }
                else if (UNLIKELY(has_bk))
                {
                    const uint32_t b  = eof->block_size;
                    const uint32_t s0 = (m / b) * b;
                    const uint32_t bs = (s0 + b <= M) ? b : (M - s0);
                    for (uint32_t j = 0u; j < bs; j++)
                    {
                        x_sum += eof->f_blk_off2[((size_t) m * b + j) * nf_pad + k] *
                                 st->nvar_ema[s0 + j];
                    }
                }
                if (x_sum < 0.0f) x_sum = 0.0f;
                float n_xk = x_g2 * (x_sum * bw_frac[k]);

                float prb_k = (has_probe || st->has_probe) ? (sc2 * h2 * ep[k]) : 0.0f;
                float en_k  = e_selfk + n_xk;
                float dn_k  = wmod_k - en_k - prb_k;

                eff_noi[k] = en_k;
                dyn_net[k] = dn_k;

                acc_n_self += (double) n_selfk;
                acc_n_x    += (double) n_xk;
                acc_dyn    += (double) dn_k;
                if (k < dc_end_k) acc_dc += (double) dn_k;
                if (sc2 > 1.0f) acc_ovsh += (double) ((1.0f - 1.0f / sc2) * dn_k);
                acc_prb  += (double) prb_k;
                acc_nf_n += (double) (ti2 * wb);
                acc_nf_l += (double) (si2 * eo[k] - si2 * wb - prb_k);
                acc_wfso += (double) ew[k];
                acc_wfsm += (double) wmod_k;
            }

            /* Narrowband vibration peak excess (only on m < vib_cap) */
            double v_vib = 0.0;
            if (m < vib_cap)
            {
                v_vib = (double) detect_vib_mode(dyn_net, eff_noi, g, dc_end_k, st->n_eff_m[m],
                                                 st->dec_fill, vib_thr, k_vib_max);
            }

            double v_dyn_pos = (acc_dyn > 0.0) ? acc_dyn : 0.0;
            double v_dc      = (acc_dc > 0.0) ? acc_dc : 0.0;
            if (v_dc > v_dyn_pos) v_dc = v_dyn_pos;
            double rem_for_vib = v_dyn_pos - v_dc;
            if (v_vib > rem_for_vib) v_vib = rem_for_vib;

            /* Signed unbiased broadband lag for global sums; clamped for per-mode display */
            double v_lag_raw  = acc_dyn - v_dc - v_vib;
            double v_lag_pos  = (v_lag_raw > 0.0) ? v_lag_raw : 0.0;
            double v_n_tot    = acc_n_self + acc_n_x;
            double v_phot     = (double) eta_p * v_n_tot;
            double v_ron      = (double) eta_r * v_n_tot;
            double v_prb      = (acc_prb > 0.0) ? acc_prb : 0.0;
            double v_ovsh_pos = (acc_ovsh > 0.0) ? acc_ovsh : 0.0;
            double v_nfl_pos  = (acc_nf_l > 0.0) ? acc_nf_l : 0.0;
            double v_tot_pos  = v_phot + v_ron + v_lag_pos + v_dc + v_vib + v_prb;

            float s2               = st->scale2[m];
            col_tot[m]             = (float) (v_tot_pos * (double) s2);
            col_phot[m]            = (float) (v_phot * (double) s2);
            col_ron[m]             = (float) (v_ron * (double) s2);
            col_lag[m]             = (float) (v_lag_pos * (double) s2);
            col_dc[m]              = (float) (v_dc * (double) s2);
            col_vib[m]             = (float) (v_vib * (double) s2);
            col_prb[m]             = (float) (v_prb * (double) s2);
            col_ovsh[m]            = (float) (v_ovsh_pos * (double) s2);
            col_xeof[m]            = (float) (acc_n_x * (double) s2);
            col_nflg[m]            = (float) (v_nfl_pos * (double) s2);
            col_nfno[m]            = (float) (acc_nf_n * (double) s2);
            col_wfso[m]            = (float) (acc_wfso * (double) s2);
            col_wfsm[m]            = (float) (acc_wfsm * (double) s2);
            col_n1fr[m]            = (float) ((double) nvar_m * (double) s2);
            st->lag_pred_raw_m[m]  = (float) (v_lag_raw * (double) s2);
            st->ovsh_raw_m[m]      = (float) (acc_ovsh * (double) s2);
            st->nopf_lag_raw_m[m]  = (float) (acc_nf_l * (double) s2);
        }
    }

    /* Reduce global unbiased totals + radial band sums */
    if (sum_out != NULL)
    {
        memset(sum_out, 0, sizeof(*sum_out));
        sum_out->n_updates = st->n_updates;
        sum_out->t_s       = (double) st->total_frames / g->fs_hz;
        double sum_lag_raw = 0.0;
        double sum_ovsh_raw = 0.0;
        double sum_nfl_raw  = 0.0;
        for (uint32_t m = 0u; m < M; m++)
        {
            sum_out->var_tot[MB_COL_PHOT]       += (double) col_phot[m];
            sum_out->var_tot[MB_COL_RON]        += (double) col_ron[m];
            sum_out->var_tot[MB_COL_DC_LEAK]    += (double) col_dc[m];
            sum_out->var_tot[MB_COL_VIB]        += (double) col_vib[m];
            sum_out->var_tot[MB_COL_PROBE]      += (double) col_prb[m];
            sum_out->var_tot[MB_COL_NOISE_XEOF] += (double) col_xeof[m];
            sum_out->var_tot[MB_COL_NOPF_NOISE] += (double) col_nfno[m];
            sum_out->var_tot[MB_COL_WFS_OBS]    += (double) col_wfso[m];
            sum_out->var_tot[MB_COL_WFS_MOD]    += (double) col_wfsm[m];
            sum_out->var_tot[MB_COL_NOISE_1FR]  += (double) col_n1fr[m];
            sum_lag_raw                         += (double) st->lag_pred_raw_m[m];
            sum_ovsh_raw                        += (double) st->ovsh_raw_m[m];
            sum_nfl_raw                         += (double) st->nopf_lag_raw_m[m];
        }
        sum_out->var_tot[MB_COL_LAG_PRED]  = (sum_lag_raw > 0.0) ? sum_lag_raw : 0.0;
        sum_out->var_tot[MB_COL_OVERSHOOT] = (sum_ovsh_raw > 0.0) ? sum_ovsh_raw : 0.0;
        sum_out->var_tot[MB_COL_NOPF_LAG]  = (sum_nfl_raw > 0.0) ? sum_nfl_raw : 0.0;
        sum_out->var_tot[MB_COL_TOT_SKY]   = sum_out->var_tot[MB_COL_PHOT] +
                                           sum_out->var_tot[MB_COL_RON] +
                                           sum_out->var_tot[MB_COL_LAG_PRED] +
                                           sum_out->var_tot[MB_COL_DC_LEAK] +
                                           sum_out->var_tot[MB_COL_VIB] +
                                           sum_out->var_tot[MB_COL_PROBE];

        for (int c = 0; c < MB_N_COLS; c++)
        {
            double v           = sum_out->var_tot[c];
            sum_out->rms_tot[c] = (v > 0.0) ? sqrt(v) : 0.0;
        }
        double nopf_v        = sum_out->var_tot[MB_COL_NOPF_LAG] + sum_out->var_tot[MB_COL_NOPF_NOISE];
        sum_out->nopf_tot_rms = (nopf_v > 0.0) ? sqrt(nopf_v) : 0.0;

        double wmod = sum_out->rms_tot[MB_COL_WFS_MOD];
        sum_out->closure_ratio =
            (wmod > 1.0e-12) ? (sum_out->rms_tot[MB_COL_WFS_OBS] / wmod) : 1.0;
        sum_out->wfs_rho_d_med = (double) mbudget_median_f32(st->rho_d_m, M, st->med_scratch);
        sum_out->eta_phot      = (double) eta_p;
        sum_out->g_med         = (g_live != NULL)
                                     ? (double) mbudget_median_f32(g_live, M, st->med_scratch)
                                     : 0.0;
        sum_out->a_med         = (a_live != NULL)
                                     ? (double) mbudget_median_f32(a_live, M, st->med_scratch)
                                     : 0.0;
        sum_out->mu_med        = (has_pf && u_live != NULL)
                                     ? (double) mbudget_median_f32(u_live, M, st->med_scratch)
                                     : 0.0;

        if (recvar_ol != NULL)
        {
            uint32_t cnt = 0u;
            for (uint32_t m = 0u; m < M; m++)
            {
                float rv = recvar_ol[m];
                if (isfinite(rv) && rv > 1.0e-20f && isfinite(st->nvar_ema[m]))
                {
                    st->med_scratch[cnt++] = (double) st->nvar_ema[m] / (double) rv;
                }
            }
            sum_out->emp_vs_fisher =
                (cnt > 0u) ? (double) mbudget_median_f64(st->med_scratch, cnt) : 0.0;
        }
        else
        {
            sum_out->emp_vs_fisher = 0.0;
        }

        /* Standard 6 radial mode bands */
        static const uint32_t std_cuts[MBUDGET_MAX_BANDS + 1u] = { 0u,   16u,  64u, 256u,
                                                                   600u, 1232u, 1000000u };
        uint32_t nb        = 0u;
        sum_out->band_edges[0] = 0u;
        for (uint32_t b = 0u; b < MBUDGET_MAX_BANDS; b++)
        {
            uint32_t b0 = std_cuts[b];
            if (b0 >= M) break;
            uint32_t b1                 = (std_cuts[b + 1u] < M) ? std_cuts[b + 1u] : M;
            sum_out->band_edges[nb + 1u] = b1;
            double vph = 0.0, vrn = 0.0, vlg = 0.0, vdc = 0.0, vvb = 0.0, vpr = 0.0;
            for (uint32_t m = b0; m < b1; m++)
            {
                vph += (double) col_phot[m];
                vrn += (double) col_ron[m];
                vlg += (double) st->lag_pred_raw_m[m];
                vdc += (double) col_dc[m];
                vvb += (double) col_vib[m];
                vpr += (double) col_prb[m];
            }
            if (vlg < 0.0) vlg = 0.0;
            sum_out->band_phot_var[nb] = vph;
            sum_out->band_ron_var[nb]  = vrn;
            sum_out->band_lag_var[nb]  = vlg;
            sum_out->band_tot_var[nb]  = vph + vrn + vlg + vdc + vvb + vpr;
            nb++;
            if (b1 >= M) break;
        }
        sum_out->n_bands = nb;
    }
}

/* ================================================================
 * CSV TIME-TRACE WRITER (for published simulation reports)
 * ============================================================= */

MILK_COLD void mbudget_csv_write_header(FILE *fp, uint32_t n_bands, const uint32_t *band_edges)
{
    if (fp == NULL) return;
    fprintf(fp,
            "update,t_phys_s,tot_sky_nm,phot_nm,ron_nm,lag_pred_nm,dc_leak_nm,vib_nm,probe_nm,"
            "overshoot_nm,noise_xeof_nm,nopf_tot_nm,nopf_lag_nm,nopf_noise_nm,wfs_obs_nm,"
            "wfs_mod_nm,noise_1fr_nm,tot_sky_var,phot_var,ron_var,lag_pred_var,dc_leak_var,"
            "vib_var,probe_var,nopf_lag_var,nopf_noise_var,closure_ratio,emp_vs_fisher,"
            "wfs_rho_d,eta_phot,g_med,a_med,mu_med,solve_ms");
    for (uint32_t b = 0u; b < n_bands && b < MBUDGET_MAX_BANDS; b++)
    {
        uint32_t b0 = band_edges[b];
        uint32_t b1 = band_edges[b + 1u];
        fprintf(fp, ",b%u_%u_tot_var,b%u_%u_phot_var,b%u_%u_ron_var,b%u_%u_lag_var",
                b0, b1, b0, b1, b0, b1, b0, b1);
    }
    fprintf(fp, "\n");
    fflush(fp);
}

MILK_HOT void mbudget_csv_write_row(FILE *fp, const MBUDGET_SUMMARY *s)
{
    if (fp == NULL || s == NULL) return;
    fprintf(fp,
            "%lu,%.6f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,"
            "%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.5f,%.4f,%.5f,%.4f,%.5f,%.5f,"
            "%.4f,%.3f",
            (unsigned long) s->n_updates, s->t_s, s->rms_tot[MB_COL_TOT_SKY],
            s->rms_tot[MB_COL_PHOT], s->rms_tot[MB_COL_RON], s->rms_tot[MB_COL_LAG_PRED],
            s->rms_tot[MB_COL_DC_LEAK], s->rms_tot[MB_COL_VIB], s->rms_tot[MB_COL_PROBE],
            s->rms_tot[MB_COL_OVERSHOOT], s->rms_tot[MB_COL_NOISE_XEOF], s->nopf_tot_rms,
            s->rms_tot[MB_COL_NOPF_LAG], s->rms_tot[MB_COL_NOPF_NOISE],
            s->rms_tot[MB_COL_WFS_OBS], s->rms_tot[MB_COL_WFS_MOD], s->rms_tot[MB_COL_NOISE_1FR],
            s->var_tot[MB_COL_TOT_SKY], s->var_tot[MB_COL_PHOT], s->var_tot[MB_COL_RON],
            s->var_tot[MB_COL_LAG_PRED], s->var_tot[MB_COL_DC_LEAK], s->var_tot[MB_COL_VIB],
            s->var_tot[MB_COL_PROBE], s->var_tot[MB_COL_NOPF_LAG], s->var_tot[MB_COL_NOPF_NOISE],
            s->closure_ratio, s->emp_vs_fisher, s->wfs_rho_d_med, s->eta_phot, s->g_med, s->a_med,
            s->mu_med, s->solve_ms);
    for (uint32_t b = 0u; b < s->n_bands && b < MBUDGET_MAX_BANDS; b++)
    {
        fprintf(fp, ",%.4f,%.4f,%.4f,%.4f", s->band_tot_var[b], s->band_phot_var[b],
                s->band_ron_var[b], s->band_lag_var[b]);
    }
    fprintf(fp, "\n");
}
