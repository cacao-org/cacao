// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    modalopt_diag_rot.c
 * @brief   Stage 10a combined (integrator + PF) frequency-domain diagnostics (g_eff,
 *          0-dB rejection bandwidth, asymptotic DC uncorrected fraction) and optional
 *          rotated-basis CMODES (.inQ) Parseval solver for cacao-fpsexec-modalopt
 *          (compiled with -fno-finite-math-only).
 */

// MILK_CMAKE_REQUEST_BLAS

#ifdef _OPENMP
#    include <omp.h>
#endif
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#ifdef HAVE_BLAS
#    include "milk_blas_lapacke.h"
#endif

#include "AOloopControl/modalopt_internal.h"

/* Stage 10a: Compute exact combined (integrator + PF) g_eff, 0-dB BW [Hz], & DC leak frac */
void mopt_compute_combined_diag(MOPT_STATE           *st,
                                const MOPT_CFG       *cfg,
                                const MOPT_FREQ_GEOM *fg,
                                const MOPT_KERN      *kern,
                                int                   any_pf_active,
                                const float          *pfmat_arr,
                                uint32_t              pfmat_stride,
                                int                   pfmat_live,
                                const float          *mg_live_arr,
                                const float          *mm_live_arr,
                                const float          *mpf_live_arr)
{
    uint32_t          NBmode = st->NBmode;
    MOPT_PFMAT_LAYOUT lay;
    memset(&lay, 0, sizeof(lay));
    lay.b = 1u;
    if (pfmat_arr != NULL && pfmat_stride > 0u)
    {
        mopt_parse_pfmat_layout(pfmat_stride, cfg->pf_order, cfg->pf_blocksize, &lay);
    }

    double   pf_lk  = (cfg->pf_leak > 0.0f) ? (double) cfg->pf_leak : 0.0;
    uint32_t pf_lk0 = cfg->pf_leak_start;
    uint32_t pf_md  = cfg->pf_mode;

#pragma omp parallel
    {
        double w_taps[MOPT_MAX_PF_TAPS];
        double hm_r[MOPT_DIAG_NF];
        double hm_i[MOPT_DIAG_NF];
        float  ht_loc[MOPT_MAX_TAPS];
#pragma omp for schedule(static)
        for (uint32_t m = 0; m < NBmode; m++)
        {
            double gl = (cfg->apply_gain != 0) ? (double) st->g_pub[m] : (double) mg_live_arr[m];
            double al = (cfg->apply_mult != 0) ? (double) st->a_pub[m] : (double) mm_live_arr[m];
            double ul = 0.0;
            if (any_pf_active && st->pf_active[m])
            {
                ul = (cfg->apply_pfmix != 0)
                         ? (double) st->mu_pub[m]
                         : ((mpf_live_arr != NULL) ? (double) mpf_live_arr[m] : 0.0);
            }
            if (!isfinite(gl) || gl < 0.0)
            {
                gl = 0.0;
            }
            if (!isfinite(al) || al < 0.0)
            {
                al = 0.0;
            }
            else if (al > 0.999999)
            {
                al = 0.999999;
            }
            if (!isfinite(ul) || ul < 0.0)
            {
                ul = 0.0;
            }
            else if (ul > 1.0)
            {
                ul = 1.0;
            }
            double ge    = gl * (double) st->og_vec[m];
            double pf_mm = 1.0;
            if (pf_lk > 0.0 && m >= pf_lk0)
            {
                pf_mm = 1.0 - pf_lk * (1.0 - al);
                if (pf_mm < 0.0)
                {
                    pf_mm = 0.0;
                }
                else if (pf_mm > 1.0)
                {
                    pf_mm = 1.0;
                }
            }
            double mu_eff = ul * pf_mm;

            uint32_t nt_pf = 0u;
            if (mu_eff > 1.0e-6)
            {
                if (pfmat_arr != NULL && lay.p_ord > 0u)
                {
                    const float *row = &pfmat_arr[(size_t) m * lay.stride];
                    uint32_t     jl  = m % lay.b;
                    double       l1  = 0.0;
                    for (uint32_t t = 0; t < lay.p_ord; t++)
                    {
                        double tv = (double) row[(size_t) t * lay.b + jl];
                        w_taps[t] = isfinite(tv) ? tv : 0.0;
                        l1       += fabs(w_taps[t]);
                    }
                    for (uint32_t t = 0; t < lay.diag_tail; t++)
                    {
                        double tv             = (double) row[lay.pb + t];
                        w_taps[lay.p_ord + t] = isfinite(tv) ? tv : 0.0;
                        l1                   += fabs(w_taps[lay.p_ord + t]);
                    }
                    if (pfmat_live || l1 > 1.0e-6)
                    {
                        nt_pf = lay.p_ord + lay.diag_tail;
                    }
                    else
                    {
                        w_taps[0] = 1.0;
                        nt_pf     = 1u;
                    }
                }
                else
                {
                    w_taps[0] = 1.0;
                    nt_pf     = 1u;
                }
            }

            double w0_pos   = (nt_pf > 0u && w_taps[0] > 0.0) ? w_taps[0] : 0.0;
            double geff_m   = (pf_md == 1u) ? (ge + mu_eff * w0_pos)
                                            : ((1.0 - ul) * ge + mu_eff * w0_pos);
            st->geff_out[m] = (float) geff_m;

            const double *hr_use = fg->hd_diag_r;
            const double *hi_use = fg->hd_diag_i;
            if (kern->mode == 2 && m < kern->nmode)
            {
                for (uint32_t l = 0; l < kern->ntaps; l++)
                {
                    ht_loc[l] = kern->h_diag[(size_t) l * kern->nmode + m];
                }
                mopt_eval_plant_resp(ht_loc, kern->ntaps, (double) cfg->cur_lat, fg->w_diag,
                                     MOPT_DIAG_NF, hm_r, hm_i);
                hr_use = hm_r;
                hi_use = hm_i;
            }

            double s_prev   = 1.0;
            double bw_hz    = 0.0;
            int    bw_found = 0;
            double dc_frac  = 1.0;
            for (uint32_t k = 0; k < MOPT_DIAG_NF; k++)
            {
                const double *cp  = &fg->cos_dp[(size_t) k * MOPT_MAX_PF_TAPS];
                const double *sp  = &fg->sin_dp[(size_t) k * MOPT_MAX_PF_TAPS];
                double        c1  = cp[1];
                double        s1  = sp[1];
                double        hr  = hr_use[k];
                double        hi  = hi_use[k];
                double        hfr = 0.0;
                double        hfi = 0.0;
                if (nt_pf > 0u)
                {
                    double fr = 0.0;
                    double fi = 0.0;
                    for (uint32_t t = 0; t < nt_pf; t++)
                    {
                        double wt = w_taps[t];
                        fr       += wt * cp[t];
                        fi       -= wt * sp[t];
                    }
                    hfr = mu_eff * (hr * fr - hi * fi);
                    hfi = mu_eff * (hr * fi + hi * fr);
                }

                double num_r, num_i, den_r, den_i;
                if (pf_md == 1u)
                {
                    double dr = 1.0 - al * c1;
                    double di = al * s1;
                    double pr = 1.0 - hfr;
                    double pi = -hfi;
                    num_r     = dr * pr - di * pi;
                    num_i     = dr * pi + di * pr;
                    den_r     = dr + ge * hr;
                    den_i     = di + ge * hi;
                }
                else
                {
                    double omu = 1.0 - ul;
                    double dr  = 1.0 - omu * al * c1;
                    double di  = omu * al * s1;
                    num_r      = dr - hfr;
                    num_i      = di - hfi;
                    den_r      = dr + omu * ge * hr;
                    den_i      = di + omu * ge * hi;
                }
                double den2 = den_r * den_r + den_i * den_i;
                double smag =
                    (den2 > 1.0e-18) ? sqrt((num_r * num_r + num_i * num_i) / den2) : 1.0;
                if (k == 0u)
                {
                    dc_frac = smag;
                    s_prev  = smag;
                    if (smag >= 1.0)
                    {
                        bw_hz    = 0.0;
                        bw_found = 1;
                        break;
                    }
                }
                else if (smag >= 1.0)
                {
                    double ds = smag - s_prev;
                    double t  = (ds > 1.0e-12) ? ((1.0 - s_prev) / ds) : 0.0;
                    if (t < 0.0)
                    {
                        t = 0.0;
                    }
                    else if (t > 1.0)
                    {
                        t = 1.0;
                    }
                    bw_hz    = fg->f_diag[k - 1u] + t * (fg->f_diag[k] - fg->f_diag[k - 1u]);
                    bw_found = 1;
                    break;
                }
                else
                {
                    s_prev = smag;
                }
            }
            if (!bw_found)
            {
                bw_hz = fg->f_diag[MOPT_DIAG_NF - 1u];
            }
            if (dc_frac < 0.0)
            {
                dc_frac = 0.0;
            }
            else if (dc_frac > 2.0)
            {
                dc_frac = 2.0;
            }
            st->bw_out[m] = (float) bw_hz;
            st->dc_out[m] = (float) dc_frac;
        }
    }
}

/* ---- Optional rotated-basis CMODES (.inQ) Parseval solver ---- */

void mopt_rot_free(MOPT_ROT_STATE *rot)
{
    free(rot->A_in);
    free(rot->A_tmp);
    free(rot->z_ol);
    free(rot->pow_ema);
    free(rot->g_pub);
    free(rot->a_pub);
    memset(rot, 0, sizeof(*rot));
}

int mopt_rot_init(MOPT_ROT_STATE *rot,
                  uint32_t        rot_M,
                  uint32_t        slice_len,
                  uint32_t        nf_hi_all,
                  const float    *g_pub_init,
                  const float    *a_pub_init)
{
    memset(rot, 0, sizeof(*rot));
    rot->rot_M     = rot_M;
    rot->slice_len = slice_len;
    rot->nf_hi_all = nf_hi_all;

    rot->A_in    = (float *) calloc((size_t) rot_M * rot_M, sizeof(float));
    rot->A_tmp   = (float *) calloc((size_t) rot_M * rot_M, sizeof(float));
    rot->z_ol    = (float *) calloc((size_t) slice_len * rot_M, sizeof(float));
    rot->pow_ema = (float *) calloc((size_t) nf_hi_all * rot_M, sizeof(float));
    rot->g_pub   = (float *) calloc(rot_M, sizeof(float));
    rot->a_pub   = (float *) calloc(rot_M, sizeof(float));
    if (!rot->A_in || !rot->A_tmp || !rot->z_ol || !rot->pow_ema || !rot->g_pub || !rot->a_pub)
    {
        mopt_rot_free(rot);
        return 0;
    }

    for (uint32_t j = 0; j < rot_M; j++)
    {
        rot->A_in[(size_t) j * rot_M + j] = 1.0f;
        rot->g_pub[j]                     = g_pub_init[j];
        rot->a_pub[j]                     = a_pub_init[j];
    }
    return 1;
}

void mopt_rot_solve_step(MOPT_ROT_STATE       *rot,
                         const MOPT_CFG       *cfg,
                         const MOPT_FREQ_GEOM *fg,
                         const MOPT_GRID      *grid,
                         const float          *tmp_ol,
                         uint32_t              NBmode,
                         uint32_t              ns_ol)
{
    uint32_t rot_M      = rot->rot_M;
    uint32_t nseg_hi    = fg->nseg_hi;
    uint32_t nf_hi_all  = fg->nf_hi_all;
    uint32_t k_lo_end   = fg->k_lo_end;
    uint32_t k_hi_start = fg->k_hi_start;
    uint32_t n_hi_keep  = fg->n_hi_keep;
    uint32_t nf_comb    = fg->nf_comb;
    uint32_t nc         = grid->ncand;

    uint32_t step_hi = nseg_hi / 2u;
    uint32_t nwin_hi = (ns_ol >= nseg_hi) ? (1u + (ns_ol - nseg_hi) / step_hi) : 1u;
    double   sc_hi   = 1.0 / ((double) nseg_hi * fg->hann_hi_s2 * (double) nwin_hi);
    float    g_min_c = (cfg->g_min >= 0.0f) ? cfg->g_min : 0.0f;
    float    g_max_c = (cfg->g_max > g_min_c) ? cfg->g_max : (g_min_c + 0.5f);

    /* Project tmp_ol[0..ns_ol-1, 0..rot_M-1] -> rot->z_ol = tmp_ol * A_in^T */
#ifdef HAVE_BLAS
    cblas_sgemm(CblasRowMajor, CblasNoTrans, CblasTrans, (int) ns_ol, (int) rot_M, (int) rot_M,
                1.0f, tmp_ol, (int) NBmode, rot->A_in, (int) rot_M, 0.0f, rot->z_ol, (int) rot_M);
#else
    for (uint32_t t = 0; t < ns_ol; t++)
    {
        const float *xo = &tmp_ol[(size_t) t * NBmode];
        float       *zr = &rot->z_ol[(size_t) t * rot_M];
        for (uint32_t j = 0; j < rot_M; j++)
        {
            const float *ar = &rot->A_in[(size_t) j * rot_M];
            float        ac = 0.0f;
            for (uint32_t i = 0; i < rot_M; i++)
            {
                ac += ar[i] * xo[i];
            }
            zr[j] = ac;
        }
    }
#endif

    rot->rot_n_upd++;
    float  r_ema_w = (rot->rot_n_upd <= 4u) ? (1.0f / (float) rot->rot_n_upd) : 0.20f;
    float *r_fft   = (float *) malloc(sizeof(float) * 2u * nseg_hi);
    if (r_fft == NULL)
    {
        return;
    }

    for (uint32_t j = 0; j < rot_M; j++)
    {
        double mu_j = 0.0;
        for (uint32_t t = 0; t < ns_ol; t++)
        {
            mu_j += (double) rot->z_ol[(size_t) t * rot_M + j];
        }
        mu_j /= (double) ns_ol;
        for (uint32_t k = 0; k < nf_hi_all; k++)
        {
            double p_k = (k == 0u) ? (mu_j * mu_j) : 0.0;
            rot->pow_ema[(size_t) k * rot_M + j] =
                (1.0f - r_ema_w) * rot->pow_ema[(size_t) k * rot_M + j] + r_ema_w * (float) p_k;
        }
        for (uint32_t w = 0; w < nwin_hi; w++)
        {
            uint32_t off = w * step_hi;
            for (uint32_t i = 0; i < nseg_hi; i++)
            {
                uint32_t idx       = (off + i < ns_ol) ? (off + i) : (ns_ol - 1u);
                double   v         = (double) rot->z_ol[(size_t) idx * rot_M + j] - mu_j;
                r_fft[2u * i]      = (float) (v * (double) fg->hann_hi[i]);
                r_fft[2u * i + 1u] = 0.0f;
            }
            mopt_fft1d_c2c(r_fft, nseg_hi);
            for (uint32_t k = 1u; k < nf_hi_all; k++)
            {
                double f2  = (k < nf_hi_all - 1u) ? 2.0 : 1.0;
                double re  = (double) r_fft[2u * k];
                double im  = (double) r_fft[2u * k + 1u];
                double p_k = (re * re + im * im) * sc_hi * f2;
                rot->pow_ema[(size_t) k * rot_M + j] += r_ema_w * (float) p_k;
            }
        }

        /* Minimize Parseval cost over stable plant grid using ALL matched frequency bins
         * (DC k=0, low-f 1..k_hi_start-1 mapped onto combined grid, and high-f k_hi_start..). */
        uint32_t best_c = 0u;
        double   best_v = 1.0e38;
        for (uint32_t c = 0; c < nc; c++)
        {
            double cost =
                (double) grid->wt_mat[(size_t) c * nf_comb + 0u] * (double) rot->pow_ema[j];
            for (uint32_t kf = 1u; kf < k_hi_start && kf < nf_hi_all; kf++)
            {
                double   fk = (double) kf * fg->df_hi;
                uint32_t kt = (uint32_t) lround(fk / fg->df_lo);
                if (kt < 1u)
                {
                    kt = 1u;
                }
                if (kt >= k_lo_end)
                {
                    kt = k_lo_end - 1u;
                }
                cost += (double) grid->wt_mat[(size_t) c * nf_comb + kt] *
                        (double) rot->pow_ema[(size_t) kf * rot_M + j];
            }
            for (uint32_t kb = 0; kb < n_hi_keep; kb++)
            {
                uint32_t kf = k_hi_start + kb;
                if (kf < nf_hi_all)
                {
                    cost += (double) grid->wt_mat[(size_t) c * nf_comb + k_lo_end + kb] *
                            (double) rot->pow_ema[(size_t) kf * rot_M + j];
                }
            }
            if (cost < best_v)
            {
                best_v = cost;
                best_c = c;
            }
        }
        float g_r = grid->g_eff[best_c];
        if (g_r < g_min_c)
        {
            g_r = g_min_c;
        }
        if (g_r > g_max_c)
        {
            g_r = g_max_c;
        }
        float a_r = grid->alpha[best_c];
        if (a_r < cfg->cur_amin)
        {
            a_r = cfg->cur_amin;
        }
        if (a_r > cfg->cur_amax)
        {
            a_r = cfg->cur_amax;
        }
        rot->g_pub[j] = 0.70f * rot->g_pub[j] + 0.30f * g_r;
        rot->a_pub[j] = 0.70f * rot->a_pub[j] + 0.30f * a_r;
    }
    free(r_fft);
}
