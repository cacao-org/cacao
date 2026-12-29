// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    modalopt_psd.c
 * @brief   Stages 1–5b for cacao-fpsexec-modalopt: decimated ring ingestion, 2-band
 *          Parseval Multi-Resolution Welch/decimated PSDs (OL & matched 3-spectrum PF),
 *          WFS lag-d ringing guard, Fisher wfsRecVar anomaly detection, triple
 *          regime-change detector, and SNR-adaptive EWMA updates
 *          (compiled with -fno-finite-math-only).
 */

#ifdef _OPENMP
#    include <omp.h>
#endif
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "AOloopControl/modalopt_internal.h"

/* Stage 1: Append decimated block averages to low-rate ring buffers (OL & PFres)
 * and determine per-mode PF active status & valid PF decimated history length. */
int mopt_ingest_dec_rings(MOPT_STATE           *st,
                          const MOPT_FREQ_GEOM *fg,
                          uint32_t              ns_ol,
                          int                   slice_has_pfres,
                          const float          *pfstat_arr,
                          int                   pfstat_live,
                          int                   user_reset,
                          int                   reg_switch_now,
                          uint32_t             *n_dec_add_out)
{
    uint32_t NBmode    = st->NBmode;
    uint32_t decim     = fg->decim;
    uint32_t n_dec_add = ns_ol / decim;

    for (uint32_t b = 0; b < n_dec_add; b++)
    {
        float *dst = &st->dec_ring[(size_t) st->dec_head * NBmode];
        memset(dst, 0, sizeof(float) * NBmode);
        for (uint32_t j = 0; j < decim; j++)
        {
            const float *src = &st->tmp_ol[(size_t) (b * decim + j) * NBmode];
            for (uint32_t m = 0; m < NBmode; m++)
            {
                dst[m] += src[m];
            }
        }
        float inv_d = 1.0f / (float) decim;
        for (uint32_t m = 0; m < NBmode; m++)
        {
            dst[m] *= inv_d;
        }

        if (st->pf_cfg_en)
        {
            float *dst_pf = &st->dec_ring_pf[(size_t) st->dec_head * NBmode];
            if (slice_has_pfres)
            {
                memset(dst_pf, 0, sizeof(float) * NBmode);
                for (uint32_t j = 0; j < decim; j++)
                {
                    const float *src_p = &st->tmp_pfres[(size_t) (b * decim + j) * NBmode];
                    for (uint32_t m = 0; m < NBmode; m++)
                    {
                        dst_pf[m] += src_p[m];
                    }
                }
                for (uint32_t m = 0; m < NBmode; m++)
                {
                    dst_pf[m] *= inv_d;
                }
            }
            else
            {
                memcpy(dst_pf, dst, sizeof(float) * NBmode);
            }
        }

        st->dec_head = (st->dec_head + 1u) % MOPT_L_DEC;
        if (st->dec_fill < MOPT_L_DEC)
        {
            st->dec_fill++;
        }
    }

    int any_pf_active = 0;
    for (uint32_t m = 0; m < NBmode; m++)
    {
        uint8_t act = 0u;
        if (slice_has_pfres)
        {
            if (pfstat_arr != NULL)
            {
                act = (pfstat_live && pfstat_arr[m] > 0.5f) ? 1u : 0u;
            }
            else
            {
                act = 1u;
            }
        }
        st->pf_active[m] = act;
        if (act)
        {
            any_pf_active = 1;
            if (!st->pf_was_act[m] || user_reset)
            {
                st->pf_dec_valid[m] = (n_dec_add < MOPT_L_DEC) ? n_dec_add : MOPT_L_DEC;
            }
            else
            {
                uint32_t nv         = st->pf_dec_valid[m] + n_dec_add;
                st->pf_dec_valid[m] = (nv < MOPT_L_DEC) ? nv : MOPT_L_DEC;
            }
            if (reg_switch_now && st->mode_snr[m] > 2.0f)
            {
                uint32_t dec_cap = (4u * n_dec_add > 32u) ? (4u * n_dec_add) : 32u;
                if (st->pf_dec_valid[m] > dec_cap)
                {
                    st->pf_dec_valid[m] = dec_cap;
                }
            }
        }
        else
        {
            st->pf_dec_valid[m] = 0u;
        }
    }

    if (n_dec_add_out != NULL)
    {
        *n_dec_add_out = n_dec_add;
    }
    return any_pf_active;
}

/* Stage 2: Compute 2-band Parseval slice spectra (OL + matched PFres & Re<OL,PFres*>) */
void mopt_compute_slice_psd(MOPT_STATE           *st,
                            const MOPT_FREQ_GEOM *fg,
                            uint32_t              ns_ol,
                            int                   any_pf_active)
{
    uint32_t NBmode     = st->NBmode;
    uint32_t nseg_hi    = fg->nseg_hi;
    uint32_t nf_hi_all  = fg->nf_hi_all;
    uint32_t k_lo_end   = fg->k_lo_end;
    uint32_t k_hi_start = fg->k_hi_start;
    uint32_t n_hi_keep  = fg->n_hi_keep;
    uint32_t k_nf0      = fg->k_nf0;
    uint32_t k_nf1      = fg->k_nf1;
    double   fs_dec     = fg->fs_dec;
    double   df_lo      = fg->df_lo;
    double   df_hi      = fg->df_hi;
    double   f_lo_cut   = fg->f_lo_cut;
    double   splice_w0  = fg->splice_w0;
    double   nf_bw_frac = fg->nf_bw_frac;

    uint32_t step_hi = nseg_hi / 2u;
    uint32_t nwin_hi = (ns_ol >= nseg_hi) ? (1u + (ns_ol - nseg_hi) / step_hi) : 1u;
    double   sc_hi   = 1.0 / ((double) nseg_hi * fg->hann_hi_s2 * (double) nwin_hi);

    uint32_t n_dec_fft = 1u;
    while ((n_dec_fft << 1u) <= st->dec_fill && n_dec_fft < MOPT_L_DEC)
    {
        n_dec_fft <<= 1u;
    }

#pragma omp parallel
    {
        float  *fft_hi   = (float *) malloc(sizeof(float) * 2u * nseg_hi);
        float  *fft_lo   = (float *) malloc(sizeof(float) * 2u * MOPT_L_DEC);
        double *p_hi_t   = (double *) malloc(sizeof(double) * nf_hi_all);
        float  *fft_hi_r = any_pf_active ? (float *) malloc(sizeof(float) * 2u * nseg_hi) : NULL;
        float  *fft_lo_r = any_pf_active ? (float *) malloc(sizeof(float) * 2u * MOPT_L_DEC) : NULL;
        double *p_hi_r   = any_pf_active ? (double *) malloc(sizeof(double) * nf_hi_all) : NULL;
        double *x_hi_or  = any_pf_active ? (double *) malloc(sizeof(double) * nf_hi_all) : NULL;

        int th_ok = (fft_hi && fft_lo && p_hi_t &&
                     (!any_pf_active || (fft_hi_r && fft_lo_r && p_hi_r && x_hi_or)));
        if (th_ok)
        {
#pragma omp for schedule(static)
            for (uint32_t m = 0; m < NBmode; m++)
            {
                int do_pf = (any_pf_active && st->pf_active[m]);

                /* Slice mean & total mean-square (DC^2 + AC) */
                double mu_sl = 0.0;
                double ms_sl = 0.0;
                double mu_r  = 0.0;
                for (uint32_t t = 0; t < ns_ol; t++)
                {
                    double v = (double) st->tmp_ol[(size_t) t * NBmode + m];
                    mu_sl   += v;
                    ms_sl   += v * v;
                    if (do_pf)
                    {
                        mu_r += (double) st->tmp_pfres[(size_t) t * NBmode + m];
                    }
                }
                mu_sl          /= (double) ns_ol;
                mu_r           /= (double) ns_ol;
                st->ol_ms_sl[m] = (float) (ms_sl / (double) ns_ol);

                /* High-f Hann Welch PSD (& matched PF cross-PSD) on slice */
                memset(p_hi_t, 0, sizeof(double) * nf_hi_all);
                if (do_pf)
                {
                    memset(p_hi_r, 0, sizeof(double) * nf_hi_all);
                    memset(x_hi_or, 0, sizeof(double) * nf_hi_all);
                }
                for (uint32_t w = 0; w < nwin_hi; w++)
                {
                    uint32_t off = w * step_hi;
                    for (uint32_t i = 0; i < nseg_hi; i++)
                    {
                        uint32_t idx        = (off + i < ns_ol) ? (off + i) : (ns_ol - 1u);
                        double   v          = (double) st->tmp_ol[(size_t) idx * NBmode + m] - mu_sl;
                        double   hw         = (double) fg->hann_hi[i];
                        fft_hi[2u * i]      = (float) (v * hw);
                        fft_hi[2u * i + 1u] = 0.0f;
                        if (do_pf)
                        {
                            double vr = (double) st->tmp_pfres[(size_t) idx * NBmode + m] - mu_r;
                            fft_hi_r[2u * i]      = (float) (vr * hw);
                            fft_hi_r[2u * i + 1u] = 0.0f;
                        }
                    }
                    mopt_fft1d_c2c(fft_hi, nseg_hi);
                    if (do_pf)
                    {
                        mopt_fft1d_c2c(fft_hi_r, nseg_hi);
                    }
                    for (uint32_t k = 0; k < nf_hi_all; k++)
                    {
                        double f2  = (k > 0u && k < nf_hi_all - 1u) ? 2.0 : 1.0;
                        double fac = sc_hi * f2;
                        double re  = (double) fft_hi[2u * k];
                        double im  = (double) fft_hi[2u * k + 1u];
                        p_hi_t[k] += (re * re + im * im) * fac;
                        if (do_pf)
                        {
                            double rer  = (double) fft_hi_r[2u * k];
                            double imr  = (double) fft_hi_r[2u * k + 1u];
                            p_hi_r[k]  += (rer * rer + imr * imr) * fac;
                            x_hi_or[k] += (re * rer + im * imr) * fac;
                        }
                    }
                }

                /* Estimate HF [0.30, 0.44] fs noise variance (only for SNR & change det) */
                double hf_sum = 0.0;
                for (uint32_t k = k_nf0; k <= k_nf1; k++)
                {
                    hf_sum += p_hi_t[k];
                }
                st->nvar_sl[m] = (float) (hf_sum / nf_bw_frac);

                /* Store high-f bins (with exact splice weight on first bin) */
                for (uint32_t j = 0; j < n_hi_keep; j++)
                {
                    double sw        = (j == 0u) ? splice_w0 : 1.0;
                    size_t oidx      = (size_t) (k_lo_end + j) * NBmode + m;
                    st->pow_sl[oidx] = (float) (p_hi_t[k_hi_start + j] * sw);
                    if (do_pf)
                    {
                        st->pow_ol_pf_sl[oidx] = (float) (p_hi_t[k_hi_start + j] * sw);
                        st->pow_res_sl[oidx]   = (float) (p_hi_r[k_hi_start + j] * sw);
                        st->xre_or_sl[oidx]    = (float) (x_hi_or[k_hi_start + j] * sw);
                    }
                }

                /* Band 1 (pure OL): Low-frequency spectrum from decimated ring buffer */
                for (uint32_t k = 0; k < k_lo_end; k++)
                {
                    st->pow_sl[(size_t) k * NBmode + m] = 0.0f;
                }
                if (n_dec_fft >= 16u)
                {
                    uint32_t start = (st->dec_head + MOPT_L_DEC - n_dec_fft) % MOPT_L_DEC;
                    double   mu_d  = 0.0;
                    for (uint32_t i = 0; i < n_dec_fft; i++)
                    {
                        uint32_t slot = (start + i) % MOPT_L_DEC;
                        mu_d         += (double) st->dec_ring[(size_t) slot * NBmode + m];
                    }
                    mu_d         /= (double) n_dec_fft;
                    st->pow_sl[m] = (float) (mu_d * mu_d);

                    double w_s2 = 0.0;
                    for (uint32_t i = 0; i < n_dec_fft; i++)
                    {
                        uint32_t slot = (start + i) % MOPT_L_DEC;
                        double   w    = (n_dec_fft == MOPT_L_DEC)
                                            ? (double) fg->hann_dec[i]
                                            : (0.5 * (1.0 - cos(2.0 * M_PI * (double) i /
                                                                (double) n_dec_fft)));
                        w_s2               += w * w;
                        double v            = (double) st->dec_ring[(size_t) slot * NBmode + m] - mu_d;
                        fft_lo[2u * i]      = (float) (v * w);
                        fft_lo[2u * i + 1u] = 0.0f;
                    }
                    mopt_fft1d_c2c(fft_lo, n_dec_fft);
                    double   sc_lo  = 2.0 / ((double) n_dec_fft * w_s2);
                    double   df_cur = fs_dec / (double) n_dec_fft;
                    uint32_t khalf  = n_dec_fft / 2u;
                    for (uint32_t kb = 1; kb < khalf; kb++)
                    {
                        double fk = (double) kb * df_cur;
                        if (fk >= f_lo_cut)
                        {
                            break;
                        }
                        double re = (double) fft_lo[2u * kb];
                        double im = (double) fft_lo[2u * kb + 1u];
                        double inv_s2;
                        if (n_dec_fft == MOPT_L_DEC && kb < k_lo_end)
                        {
                            inv_s2 = fg->sinc2_inv[kb];
                        }
                        else
                        {
                            double x  = M_PI * fk / fs_dec;
                            double sx = (x > 1.0e-8) ? (sin(x) / x) : 1.0;
                            inv_s2    = 1.0 / (sx * sx);
                        }
                        double   pwr = (re * re + im * im) * sc_lo * inv_s2;
                        uint32_t kt =
                            (n_dec_fft == MOPT_L_DEC) ? kb : (uint32_t) lround(fk / df_lo);
                        if (kt < 1u)
                        {
                            kt = 1u;
                        }
                        if (kt >= k_lo_end)
                        {
                            kt = k_lo_end - 1u;
                        }
                        st->pow_sl[(size_t) kt * NBmode + m] += (float) pwr;
                    }
                }
                else
                {
                    st->pow_sl[m] = (float) (mu_sl * mu_sl);
                    for (uint32_t kb = 1; kb < k_hi_start; kb++)
                    {
                        double   fk = (double) kb * df_hi;
                        uint32_t kt = (uint32_t) lround(fk / df_lo);
                        if (kt < 1u)
                        {
                            kt = 1u;
                        }
                        if (kt >= k_lo_end)
                        {
                            kt = k_lo_end - 1u;
                        }
                        st->pow_sl[(size_t) kt * NBmode + m] += (float) p_hi_t[kb];
                    }
                }

                /* Band 1 (matched PF 3-spectrum on valid PF decimated window) */
                if (do_pf)
                {
                    for (uint32_t k = 0; k < k_lo_end; k++)
                    {
                        size_t oidx            = (size_t) k * NBmode + m;
                        st->pow_ol_pf_sl[oidx] = 0.0f;
                        st->pow_res_sl[oidx]   = 0.0f;
                        st->xre_or_sl[oidx]    = 0.0f;
                    }
                    uint32_t n_dec_pf = 1u;
                    uint32_t pv       = st->pf_dec_valid[m];
                    while ((n_dec_pf << 1u) <= pv && n_dec_pf < MOPT_L_DEC)
                    {
                        n_dec_pf <<= 1u;
                    }
                    if (n_dec_pf >= 16u)
                    {
                        uint32_t st_p = (st->dec_head + MOPT_L_DEC - n_dec_pf) % MOPT_L_DEC;
                        double   md_o = 0.0;
                        double   md_r = 0.0;
                        for (uint32_t i = 0; i < n_dec_pf; i++)
                        {
                            uint32_t slot = (st_p + i) % MOPT_L_DEC;
                            md_o         += (double) st->dec_ring[(size_t) slot * NBmode + m];
                            md_r         += (double) st->dec_ring_pf[(size_t) slot * NBmode + m];
                        }
                        md_o               /= (double) n_dec_pf;
                        md_r               /= (double) n_dec_pf;
                        st->pow_ol_pf_sl[m] = (float) (md_o * md_o);
                        st->pow_res_sl[m]   = (float) (md_r * md_r);
                        st->xre_or_sl[m]    = (float) (md_o * md_r);

                        double w_s2 = 0.0;
                        for (uint32_t i = 0; i < n_dec_pf; i++)
                        {
                            uint32_t slot = (st_p + i) % MOPT_L_DEC;
                            double   w    = (n_dec_pf == MOPT_L_DEC)
                                                ? (double) fg->hann_dec[i]
                                                : (0.5 * (1.0 - cos(2.0 * M_PI * (double) i /
                                                                    (double) n_dec_pf)));
                            w_s2 += w * w;
                            double vo             = (double) st->dec_ring[(size_t) slot * NBmode + m] - md_o;
                            double vr             = (double) st->dec_ring_pf[(size_t) slot * NBmode + m] - md_r;
                            fft_lo[2u * i]        = (float) (vo * w);
                            fft_lo[2u * i + 1u]   = 0.0f;
                            fft_lo_r[2u * i]      = (float) (vr * w);
                            fft_lo_r[2u * i + 1u] = 0.0f;
                        }
                        mopt_fft1d_c2c(fft_lo, n_dec_pf);
                        mopt_fft1d_c2c(fft_lo_r, n_dec_pf);
                        double   sc_lo  = 2.0 / ((double) n_dec_pf * w_s2);
                        double   df_cur = fs_dec / (double) n_dec_pf;
                        uint32_t khalf  = n_dec_pf / 2u;
                        for (uint32_t kb = 1; kb < khalf; kb++)
                        {
                            double fk = (double) kb * df_cur;
                            if (fk >= f_lo_cut)
                            {
                                break;
                            }
                            double reo = (double) fft_lo[2u * kb];
                            double imo = (double) fft_lo[2u * kb + 1u];
                            double rer = (double) fft_lo_r[2u * kb];
                            double imr = (double) fft_lo_r[2u * kb + 1u];
                            double inv_s2;
                            if (n_dec_pf == MOPT_L_DEC && kb < k_lo_end)
                            {
                                inv_s2 = fg->sinc2_inv[kb];
                            }
                            else
                            {
                                double x  = M_PI * fk / fs_dec;
                                double sx = (x > 1.0e-8) ? (sin(x) / x) : 1.0;
                                inv_s2    = 1.0 / (sx * sx);
                            }
                            double   fac = sc_lo * inv_s2;
                            uint32_t kt =
                                (n_dec_pf == MOPT_L_DEC) ? kb : (uint32_t) lround(fk / df_lo);
                            if (kt < 1u)
                            {
                                kt = 1u;
                            }
                            if (kt >= k_lo_end)
                            {
                                kt = k_lo_end - 1u;
                            }
                            size_t oidx             = (size_t) kt * NBmode + m;
                            st->pow_ol_pf_sl[oidx] += (float) ((reo * reo + imo * imo) * fac);
                            st->pow_res_sl[oidx]   += (float) ((rer * rer + imr * imr) * fac);
                            st->xre_or_sl[oidx]    += (float) ((reo * rer + imo * imr) * fac);
                        }
                    }
                    else
                    {
                        st->pow_ol_pf_sl[m] = (float) (mu_sl * mu_sl);
                        st->pow_res_sl[m]   = (float) (mu_r * mu_r);
                        st->xre_or_sl[m]    = (float) (mu_sl * mu_r);
                        for (uint32_t kb = 1; kb < k_hi_start; kb++)
                        {
                            double   fk = (double) kb * df_hi;
                            uint32_t kt = (uint32_t) lround(fk / df_lo);
                            if (kt < 1u)
                            {
                                kt = 1u;
                            }
                            if (kt >= k_lo_end)
                            {
                                kt = k_lo_end - 1u;
                            }
                            size_t oidx             = (size_t) kt * NBmode + m;
                            st->pow_ol_pf_sl[oidx] += (float) p_hi_t[kb];
                            st->pow_res_sl[oidx]   += (float) p_hi_r[kb];
                            st->xre_or_sl[oidx]    += (float) x_hi_or[kb];
                        }
                    }
                }
            }
        }
        free(fft_hi);
        free(fft_lo);
        free(p_hi_t);
        free(fft_hi_r);
        free(fft_lo_r);
        free(p_hi_r);
        free(x_hi_or);
    }
}

/* Stage 3: Innovation-aware closed-loop ringing & DC-droop check on incoming WFS slice */
uint32_t mopt_eval_ringing_guard(MOPT_STATE *st, const MOPT_CFG *cfg, uint32_t ns_wfs)
{
    uint32_t NBmode = st->NBmode;
    uint32_t d_lag  = (uint32_t) ceil((double) cfg->cur_lat - 1.0e-4);
    if (d_lag < 1u)
    {
        d_lag = 1u;
    }

    uint32_t ring_now_cnt = 0u;
    memset(st->ring_flg, 0, sizeof(uint8_t) * NBmode);
    memset(st->dc_wfs, 0, sizeof(float) * NBmode);
    memset(st->wfs_ms_sl, 0, sizeof(float) * NBmode);

    if (st->has_wfs && cfg->ring_enable != 0 && ns_wfs > d_lag + 16u)
    {
        double r_cfg   = (cfg->ring_thresh > 0.02f) ? (double) cfg->ring_thresh : 0.12;
        double r_sig   = 2.8 / sqrt((double) ns_wfs);
        double r_thr   = (r_cfg > r_sig) ? r_cfg : r_sig;
        double r_pf    = (r_thr > 0.28) ? r_thr : 0.28;
        float  g_floor = (cfg->g_min >= 0.0f) ? cfg->g_min : 0.0f;
#pragma omp parallel for schedule(static) reduction(+ : ring_now_cnt)
        for (uint32_t m = 0; m < NBmode; m++)
        {
            double mw = 0.0;
            for (uint32_t t = 0; t < ns_wfs; t++)
            {
                mw += (double) st->tmp_wfs[(size_t) t * NBmode + m];
            }
            mw           /= (double) ns_wfs;
            st->dc_wfs[m] = (float) fabs(mw);

            double vw = 0.0;
            double c1 = 0.0;
            double cd = 0.0;
            for (uint32_t t = 0; t < ns_wfs; t++)
            {
                double v0 = (double) st->tmp_wfs[(size_t) t * NBmode + m] - mw;
                vw       += v0 * v0;
                if (t >= 1u)
                {
                    double v1 = (double) st->tmp_wfs[(size_t) (t - 1u) * NBmode + m] - mw;
                    c1       += v0 * v1;
                }
                if (t >= d_lag)
                {
                    double vd = (double) st->tmp_wfs[(size_t) (t - d_lag) * NBmode + m] - mw;
                    cd       += v0 * vd;
                }
            }
            double rho1      = (vw > 1.0e-24) ? (c1 / vw) : 0.0;
            double rhod      = (vw > 1.0e-24) ? (cd / vw) : 0.0;
            double vw_mean   = vw / (double) ns_wfs;
            st->wfs_ms_sl[m] = (float) (vw_mean + mw * mw);
            int eof_dom      = (st->pf_active[m] && st->mu_pub[m] > 0.35f);
            int is_ring      = 0;
            if (eof_dom)
            {
                /* Under active EOF (or Stage-2 post-Stage-1 overshoot), white/blue
                 * innovations naturally have negative rho_d; only trip when closed-loop
                 * variance is genuinely amplified above open-loop. */
                is_ring = ((rhod < -r_pf && vw_mean > 1.25 * (double) st->ol_ms_sl[m]) ||
                           (rhod < -0.55 && vw_mean > 1.05 * (double) st->ol_ms_sl[m]));
            }
            else if (st->g_pub[m] > 0.12f)
            {
                /* At g <= 0.12 integrator gain margin exceeds 5x; negative rho_d is
                 * upstream residual / ZPO coupling, not local integrator ringing.
                 * Also ignore mild upstream overshoot when closed-loop beats open-loop. */
                int neg_ac = (rhod < -r_thr || (rho1 < -(r_thr + 0.10) && rhod < -0.35 * r_thr));
                is_ring    = (neg_ac && (vw_mean > 0.95 * (double) st->ol_ms_sl[m] || rhod < -0.35));
            }

            if (is_ring)
            {
                st->ring_flg[m] = 1u;
                if (eof_dom)
                {
                    st->pf_ring_cln[m]  = 0u;
                    st->pf_ring_scl[m] *= 0.70f;
                    if (st->pf_ring_scl[m] < 0.15f)
                    {
                        st->pf_ring_scl[m] = 0.15f;
                    }
                    st->mu_pub[m] *= 0.70f;
                    if (st->g_pub[m] > 0.12f)
                    {
                        st->ring_cln[m]  = 0u;
                        st->ring_scl[m] *= 0.80f;
                        if (st->ring_scl[m] < 0.20f)
                        {
                            st->ring_scl[m] = 0.20f;
                        }
                        st->g_pub[m] *= 0.80f;
                        if (st->g_pub[m] < g_floor)
                        {
                            st->g_pub[m] = g_floor;
                        }
                    }
                }
                else
                {
                    st->ring_cln[m]  = 0u;
                    st->ring_scl[m] *= 0.65f;
                    if (st->ring_scl[m] < 0.20f)
                    {
                        st->ring_scl[m] = 0.20f;
                    }
                    st->g_pub[m] *= 0.65f;
                    if (st->g_pub[m] < g_floor)
                    {
                        st->g_pub[m] = g_floor;
                    }
                }
                ring_now_cnt++;
            }
            else
            {
                if (rhod > -0.02)
                {
                    if (st->ring_cln[m] < 255u)
                    {
                        st->ring_cln[m]++;
                    }
                    if (st->ring_cln[m] >= 4u && st->ring_scl[m] < 1.0f)
                    {
                        st->ring_scl[m] *= 1.03f;
                        if (st->ring_scl[m] > 1.0f)
                        {
                            st->ring_scl[m] = 1.0f;
                        }
                    }
                }
                if (rhod > -0.18)
                {
                    if (st->pf_ring_cln[m] < 255u)
                    {
                        st->pf_ring_cln[m]++;
                    }
                    if (st->pf_ring_cln[m] >= 4u && st->pf_ring_scl[m] < 1.0f)
                    {
                        st->pf_ring_scl[m] *= 1.03f;
                        if (st->pf_ring_scl[m] > 1.0f)
                        {
                            st->pf_ring_scl[m] = 1.0f;
                        }
                    }
                }
            }
        }
    }
    else if (st->has_wfs && ns_wfs > 0u)
    {
#pragma omp parallel for schedule(static)
        for (uint32_t m = 0; m < NBmode; m++)
        {
            double s2 = 0.0;
            for (uint32_t t = 0; t < ns_wfs; t++)
            {
                double v = (double) st->tmp_wfs[(size_t) t * NBmode + m];
                s2      += v * v;
            }
            st->wfs_ms_sl[m] = (float) (s2 / (double) ns_wfs);
        }
    }

    return ring_now_cnt;
}

/* Read instantaneous reconstructor Fisher noise variance & radial sensitivity anomaly */
int mopt_eval_recvar_anomaly(MOPT_STATE     *st,
                             const MOPT_CFG *cfg,
                             const float    *recvar_arr,
                             int             use_rv,
                             const float    *mwfs_arr)
{
    uint32_t NBmode = st->NBmode;
    for (uint32_t m = 0; m < NBmode; m++)
    {
        float rv = 0.0f;
        if (use_rv && recvar_arr != NULL)
        {
            float v = recvar_arr[m];
            if (isfinite(v) && v > 0.0f)
            {
                float sc = 1.0f;
                if (mwfs_arr != NULL)
                {
                    float f = mwfs_arr[m];
                    if (isfinite(f) && f > 0.1f && f < 10.0f)
                    {
                        sc = f * f;
                    }
                }
                rv = v * sc;
            }
        }
        st->rv_ol_vec[m] = rv;
        st->rv_anom[m]   = 1.0f;
        st->d_lam_m[m]   = 0.0f;
    }

    int any_d_lam = 0;
    if (use_rv && NBmode >= 16u)
    {
        /* Basis-order-invariant well-conditioned reference variance (10th percentile of positive wfsRecVar) */
        double   rv_lo_ref = 0.0;
        uint32_t l_cnt     = 0u;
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

        uint32_t hw = NBmode / 16u;
        if (hw < 4u)
        {
            hw = 4u;
        }
        if (hw > 40u)
        {
            hw = 40u;
        }
        uint32_t m_anom0 = (cfg->n_free < NBmode) ? cfg->n_free : NBmode;
        for (uint32_t m = 0; m < NBmode; m++)
        {
            if (st->rv_ol_vec[m] <= 0.0f)
            {
                continue;
            }
            double dl = 0.0;
            if (m >= m_anom0)
            {
                /* Fisher-scaled Tikhonov DM-effort term: scales total DM regularization
                 * from lam_dm to lam_dm * (rv_m / rv_lo_ref) on ill-conditioned modes. */
                if (rv_lo_ref > 1.0e-24 && (double) st->rv_ol_vec[m] > rv_lo_ref)
                {
                    dl += (double) cfg->lam_dm * ((double) st->rv_ol_vec[m] / rv_lo_ref - 1.0);
                }
                uint32_t w0   = (m > hw) ? (m - hw) : 0u;
                uint32_t w1   = (m + hw + 1u < NBmode) ? (m + hw + 1u) : NBmode;
                double   wbuf[81];
                uint32_t wcnt = 0;
                for (uint32_t j = w0; j < w1; j++)
                {
                    if (st->rv_ol_vec[j] > 0.0f)
                    {
                        wbuf[wcnt++] = (double) st->rv_ol_vec[j];
                    }
                }
                if (wcnt >= 5u)
                {
                    double rv_med = (double) mopt_median_f64(wbuf, wcnt);
                    if (rv_med > 1.0e-24)
                    {
                        double an     = (double) st->rv_ol_vec[m] / rv_med;
                        st->rv_anom[m] = (float) an;
                        if (an > 1.5)
                        {
                            double exc = an - 1.5;
                            dl        += 0.08 * exc * exc;
                        }
                    }
                }
            }
            if (dl > 4.0)
            {
                dl = 4.0;
            }
            if (dl > 1.0e-6)
            {
                st->d_lam_m[m] = (float) dl;
                any_d_lam      = 1;
            }
        }
    }
    return any_d_lam;
}

/* Stage 4: Triple regime-change detector: median mid-low OL power, HF noise, AND wfsRecVar */
int mopt_check_regime_change(MOPT_STATE     *st,
                             const MOPT_CFG *cfg,
                             int             use_rv,
                             uint32_t        ring_now_cnt,
                             uint32_t        n_dec_add)
{
    uint32_t NBmode = st->NBmode;
    uint32_t m_t0   = (NBmode >= 32u) ? 8u : 0u;
    uint32_t m_t1   = (NBmode < 80u) ? NBmode : 80u;
    uint32_t t_cnt  = 0;
    for (uint32_t m = m_t0; m < m_t1; m++)
    {
        st->med_buf[t_cnt++] = (double) st->ol_ms_sl[m];
    }
    double sl_tot = (double) mopt_median_f64(st->med_buf, t_cnt);

    uint32_t m_n0   = (NBmode > 64u) ? 64u : (NBmode / 2u);
    uint32_t n_cnt  = 0;
    uint32_t rv_cnt = 0;
    for (uint32_t m = m_n0; m < NBmode; m++)
    {
        st->med_buf[n_cnt++] = (double) st->nvar_sl[m];
    }
    double sl_noise  = (double) mopt_median_f64(st->med_buf, n_cnt);
    double sl_recvar = 0.0;
    if (use_rv)
    {
        for (uint32_t m = m_n0; m < NBmode; m++)
        {
            if (st->rv_ol_vec[m] > 0.0f)
            {
                st->med_buf[rv_cnt++] = (double) st->rv_ol_vec[m];
            }
        }
        if (rv_cnt > 0u)
        {
            sl_recvar = (double) mopt_median_f64(st->med_buf, rv_cnt);
        }
    }

    int    reset_now = 0;
    double chg_thr   = cfg->chg_ratio;
    if (!st->ref_inited)
    {
        st->ref_tot    = sl_tot;
        st->ref_noise  = sl_noise;
        st->ref_inited = 1;
        if (rv_cnt > 0u)
        {
            st->ref_recvar    = sl_recvar;
            st->ref_rv_inited = 1;
        }
    }
    else if (chg_thr > 1.05 && ring_now_cnt < NBmode / 4u)
    {
        double rt  = (sl_tot > st->ref_tot) ? (sl_tot / (st->ref_tot + 1.0e-24))
                                            : (st->ref_tot / (sl_tot + 1.0e-24));
        double rn  = (sl_noise > st->ref_noise) ? (sl_noise / (st->ref_noise + 1.0e-24))
                                                : (st->ref_noise / (sl_noise + 1.0e-24));
        double rrv = 1.0;
        if (rv_cnt > 0u)
        {
            if (!st->ref_rv_inited)
            {
                st->ref_recvar    = sl_recvar;
                st->ref_rv_inited = 1;
            }
            else
            {
                rrv = (sl_recvar > st->ref_recvar) ? (sl_recvar / (st->ref_recvar + 1.0e-24))
                                                   : (st->ref_recvar / (sl_recvar + 1.0e-24));
            }
        }
        int flux_jump = (rn > chg_thr || rrv > chg_thr);
        int turb_jump = (rt > 1.6 * chg_thr);
        if (turb_jump)
        {
            st->chg_streak++;
        }
        else
        {
            st->chg_streak = 0u;
        }
        if (flux_jump || st->chg_streak >= 2u)
        {
            reset_now      = 1;
            st->chg_streak = 0u;
            /* Flush stale low-f decimated rings, keeping only current slice */
            uint32_t d_keep = (n_dec_add < MOPT_L_DEC) ? n_dec_add : MOPT_L_DEC;
            st->dec_fill    = d_keep;
            for (uint32_t m = 0; m < NBmode; m++)
            {
                if (st->pf_dec_valid[m] > d_keep)
                {
                    st->pf_dec_valid[m] = d_keep;
                }
            }
        }
        double w_r    = reset_now ? 0.50 : 0.15;
        st->ref_tot   = (1.0 - w_r) * st->ref_tot + w_r * sl_tot;
        st->ref_noise = (1.0 - w_r) * st->ref_noise + w_r * sl_noise;
        if (rv_cnt > 0u && st->ref_rv_inited)
        {
            st->ref_recvar = (1.0 - w_r) * st->ref_recvar + w_r * sl_recvar;
        }
    }

    return reset_now;
}

/* Stages 5 & 5b: Update per-mode PSD sufficient statistics with 1/k cold-start & SNR-adaptive memory */
void mopt_update_psd_ema(MOPT_STATE           *st,
                         const MOPT_CFG       *cfg,
                         const MOPT_FREQ_GEOM *fg,
                         uint32_t              ns_ol,
                         int                   reset_now,
                         int                   user_reset,
                         uint32_t              n_dec_add)
{
    uint32_t NBmode   = st->NBmode;
    uint32_t nf_comb  = fg->nf_comb;
    uint32_t k_lo_end = fg->k_lo_end;
    double   fs_cur   = fg->fs_cur;
    double   tf_fast  = cfg->tau_fast;
    double   tf_faint = cfg->tau_faint;
    double   snr_mid  = cfg->snr_mid;

    if (!st->ema_inited || reset_now)
    {
        memcpy(st->pow_ema, st->pow_sl, sizeof(float) * (size_t) nf_comb * NBmode);
        memcpy(st->nvar_ema, st->nvar_sl, sizeof(float) * NBmode);
        for (uint32_t m = 0; m < NBmode; m++)
        {
            st->n_eff_m[m] = (float) ns_ol;
        }
        st->ema_inited = 1;
    }
    else
    {
#pragma omp parallel for schedule(static)
        for (uint32_t m = 0; m < NBmode; m++)
        {
            /* Freeze PSD update on actively ringing modes so corrupted PSOL is skipped */
            if (st->ring_flg[m])
            {
                continue;
            }
            double tot_cur = 0.0;
            for (uint32_t k = 0; k < nf_comb; k++)
            {
                tot_cur += (double) st->pow_ema[(size_t) k * NBmode + m];
            }
            double nv_cur    = (double) st->nvar_ema[m];
            double nv_eff    = (nv_cur > (double) st->rv_ol_vec[m]) ? nv_cur
                                                                    : (double) st->rv_ol_vec[m];
            double snr_c     = (tot_cur > nv_eff) ? ((tot_cur - nv_eff) / (nv_eff + 1.0e-24)) : 0.0;
            double tau_m     = tf_fast + (tf_faint - tf_fast) / (1.0 + snr_c / snr_mid);
            st->tau_mem_m[m] = (float) tau_m;

            double n_cap = tau_m * fs_cur;
            if (n_cap < (double) ns_ol)
            {
                n_cap = (double) ns_ol;
            }
            double ne_new = (double) st->n_eff_m[m] + (double) ns_ol;
            if (ne_new > n_cap)
            {
                ne_new = n_cap;
            }
            double lam_hi = (double) ns_ol / ne_new;
            double lam_lo = lam_hi * 1.5;
            if (lam_lo > 0.80)
            {
                lam_lo = 0.80;
            }
            st->n_eff_m[m]  = (float) ne_new;
            st->nvar_ema[m] = (float) ((1.0 - lam_hi) * nv_cur + lam_hi * (double) st->nvar_sl[m]);
            for (uint32_t k = 0; k < k_lo_end; k++)
            {
                size_t idx       = (size_t) k * NBmode + m;
                st->pow_ema[idx] = (float) ((1.0 - lam_lo) * (double) st->pow_ema[idx] +
                                            lam_lo * (double) st->pow_sl[idx]);
            }
            for (uint32_t k = k_lo_end; k < nf_comb; k++)
            {
                size_t idx       = (size_t) k * NBmode + m;
                st->pow_ema[idx] = (float) ((1.0 - lam_hi) * (double) st->pow_ema[idx] +
                                            lam_hi * (double) st->pow_sl[idx]);
            }
        }
    }

    /* Stage 5b: Matched 3-spectrum EWMA update for PF modes (guarantees A+B-2D >= 0 identically) */
    if (st->pf_cfg_en)
    {
#pragma omp parallel for schedule(static)
        for (uint32_t m = 0; m < NBmode; m++)
        {
            if (!st->pf_active[m])
            {
                st->pf_was_act[m] = 0u;
                st->n_eff_pf[m]   = 0.0f;
                for (uint32_t k = 0; k < nf_comb; k++)
                {
                    size_t idx             = (size_t) k * NBmode + m;
                    float  po              = st->pow_ema[idx];
                    st->pow_ol_pf_ema[idx] = po;
                    st->pow_res_ema[idx]   = po;
                    st->xre_or_ema[idx]    = po;
                }
                continue;
            }
            int pf_degrade = 0;
            if (st->pf_was_act[m] && st->n_eff_pf[m] > 1.5f * (float) ns_ol)
            {
                double r_sl = 0.0;
                double r_em = 0.0;
                double o_sl = 0.0;
                for (uint32_t k = 0; k < nf_comb; k++)
                {
                    size_t idx = (size_t) k * NBmode + m;
                    r_sl      += (double) st->pow_res_sl[idx];
                    r_em      += (double) st->pow_res_ema[idx];
                    o_sl      += (double) st->pow_ol_pf_sl[idx];
                }
                if (r_sl > 2.5 * r_em + 1.0e-24 && r_sl > 0.85 * o_sl)
                {
                    pf_degrade          = 1;
                    st->pf_dec_valid[m] = (n_dec_add < MOPT_L_DEC) ? n_dec_add : MOPT_L_DEC;
                }
            }
            if (!st->pf_was_act[m] || reset_now || user_reset || pf_degrade)
            {
                for (uint32_t k = 0; k < nf_comb; k++)
                {
                    size_t idx             = (size_t) k * NBmode + m;
                    st->pow_ol_pf_ema[idx] = st->pow_ol_pf_sl[idx];
                    st->pow_res_ema[idx]   = st->pow_res_sl[idx];
                    st->xre_or_ema[idx]    = st->xre_or_sl[idx];
                }
                st->n_eff_pf[m]   = (float) ns_ol;
                st->pf_was_act[m] = 1u;
            }
            else if (!st->ring_flg[m])
            {
                double tau_m = (st->tau_mem_m[m] >= 0.25f) ? (double) st->tau_mem_m[m] : tf_fast;
                double n_cap = tau_m * fs_cur;
                if (n_cap < (double) ns_ol)
                {
                    n_cap = (double) ns_ol;
                }
                double ne_new = (double) st->n_eff_pf[m] + (double) ns_ol;
                if (ne_new > n_cap)
                {
                    ne_new = n_cap;
                }
                double lam_hi = (double) ns_ol / ne_new;
                double lam_lo = lam_hi * 1.5;
                if (lam_lo > 0.80)
                {
                    lam_lo = 0.80;
                }
                st->n_eff_pf[m] = (float) ne_new;
                for (uint32_t k = 0; k < k_lo_end; k++)
                {
                    size_t idx             = (size_t) k * NBmode + m;
                    st->pow_ol_pf_ema[idx] = (float) ((1.0 - lam_lo) * (double) st->pow_ol_pf_ema[idx] +
                                                      lam_lo * (double) st->pow_ol_pf_sl[idx]);
                    st->pow_res_ema[idx]   = (float) ((1.0 - lam_lo) * (double) st->pow_res_ema[idx] +
                                                      lam_lo * (double) st->pow_res_sl[idx]);
                    st->xre_or_ema[idx]    = (float) ((1.0 - lam_lo) * (double) st->xre_or_ema[idx] +
                                                      lam_lo * (double) st->xre_or_sl[idx]);
                }
                for (uint32_t k = k_lo_end; k < nf_comb; k++)
                {
                    size_t idx             = (size_t) k * NBmode + m;
                    st->pow_ol_pf_ema[idx] = (float) ((1.0 - lam_hi) * (double) st->pow_ol_pf_ema[idx] +
                                                      lam_hi * (double) st->pow_ol_pf_sl[idx]);
                    st->pow_res_ema[idx]   = (float) ((1.0 - lam_hi) * (double) st->pow_res_ema[idx] +
                                                      lam_hi * (double) st->pow_res_sl[idx]);
                    st->xre_or_ema[idx]    = (float) ((1.0 - lam_hi) * (double) st->xre_or_ema[idx] +
                                                      lam_hi * (double) st->xre_or_sl[idx]);
                }
            }
        }
    }
}
