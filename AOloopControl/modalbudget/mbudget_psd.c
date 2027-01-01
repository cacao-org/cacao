// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    mbudget_psd.c
 * @brief   Engine state lifecycle, single-pass L1-fused 8-mode SIMD transpose + 2-band
 *          Parseval Welch & decimated-ring FFTs, WFS lag-d autocorrelation, and
 *          SNR-adaptive causal EWMA updates (zero hot-path allocations).
 */

#ifdef _OPENMP
#    include <omp.h>
#endif
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "AOloopControl/modalbudget/mbudget_internal.h"

MILK_COLD int mbudget_state_init(MBUDGET_STATE *st, uint32_t nbmode, const MBUDGET_CFG *cfg)
{
    memset(st, 0, sizeof(*st));
    if (nbmode == 0u)
    {
        return -1;
    }
    st->nbmode    = nbmode;
    st->slice_len = (cfg->slice_len >= 16u) ? cfg->slice_len : 256u;

    if (mbudget_geom_init(&st->geom, cfg, nbmode) != 0)
    {
        return -1;
    }

    uint32_t cap = 2u * st->slice_len;
    if (cap < st->geom.nseg_hi)
    {
        cap = st->geom.nseg_hi;
    }
    st->hi_cap = (cap + 15u) & ~15u;

    uint32_t p_cap = (cfg->pf_order > 32u) ? cfg->pf_order : 32u;
    if (p_cap > MBUDGET_MAX_PF_TAPS) p_cap = MBUDGET_MAX_PF_TAPS;
    if (mbudget_eof_init(&st->eof, nbmode, &st->geom, p_cap) != 0)
    {
        mbudget_state_free(st);
        return -1;
    }

    const size_t n_hi   = (size_t) nbmode * st->hi_cap;
    const size_t n_dec  = (size_t) nbmode * st->geom.l_dec;
    const size_t n_spec = (size_t) nbmode * st->geom.nf_pad;

    st->scale_nm       = (float *) mbudget_alloc_aligned(sizeof(float) * nbmode);
    st->scale2         = (float *) mbudget_alloc_aligned(sizeof(float) * nbmode);
    st->hi_ol          = (float *) mbudget_alloc_aligned(sizeof(float) * n_hi);
    st->hi_wfs         = (float *) mbudget_alloc_aligned(sizeof(float) * n_hi);
    st->hi_pfres       = (float *) mbudget_alloc_aligned(sizeof(float) * n_hi);
    st->hi_probe       = (float *) mbudget_alloc_aligned(sizeof(float) * n_hi);
    st->dec_ol         = (float *) mbudget_alloc_aligned(sizeof(float) * n_dec);
    st->dec_wfs        = (float *) mbudget_alloc_aligned(sizeof(float) * n_dec);
    st->dec_pfres      = (float *) mbudget_alloc_aligned(sizeof(float) * n_dec);
    st->pow_ol_ema     = (float *) mbudget_alloc_aligned(sizeof(float) * n_spec);
    st->pow_wfs_ema    = (float *) mbudget_alloc_aligned(sizeof(float) * n_spec);
    st->pow_res_ema    = (float *) mbudget_alloc_aligned(sizeof(float) * n_spec);
    st->xre_or_ema     = (float *) mbudget_alloc_aligned(sizeof(float) * n_spec);
    st->pow_probe_ema  = (float *) mbudget_alloc_aligned(sizeof(float) * n_spec);
    st->nvar_ema       = (float *) mbudget_alloc_aligned(sizeof(float) * nbmode);
    st->n_eff_m        = (float *) mbudget_alloc_aligned(sizeof(float) * nbmode);
    st->rho_d_m        = (float *) mbudget_alloc_aligned(sizeof(float) * nbmode);
    st->cxx_m          = (float *) mbudget_alloc_aligned(sizeof(float) * nbmode);
    st->cyy_m          = (float *) mbudget_alloc_aligned(sizeof(float) * nbmode);
    st->cxy_m          = (float *) mbudget_alloc_aligned(sizeof(float) * nbmode);
    st->lag_pred_raw_m = (float *) mbudget_alloc_aligned(sizeof(float) * nbmode);
    st->ovsh_raw_m     = (float *) mbudget_alloc_aligned(sizeof(float) * nbmode);
    st->nopf_lag_raw_m = (float *) mbudget_alloc_aligned(sizeof(float) * nbmode);
    st->med_scratch    = (double *) mbudget_alloc_aligned(sizeof(double) * nbmode);
    st->out_cols       = (float *) mbudget_alloc_aligned(sizeof(float) * (size_t) MB_N_COLS * nbmode);

    if (!st->scale_nm || !st->scale2 || !st->hi_ol || !st->hi_wfs || !st->hi_pfres ||
        !st->hi_probe || !st->dec_ol || !st->dec_wfs || !st->dec_pfres || !st->pow_ol_ema ||
        !st->pow_wfs_ema || !st->pow_res_ema || !st->xre_or_ema || !st->pow_probe_ema ||
        !st->nvar_ema || !st->n_eff_m || !st->rho_d_m || !st->cxx_m || !st->cyy_m || !st->cxy_m ||
        !st->lag_pred_raw_m || !st->ovsh_raw_m || !st->nopf_lag_raw_m || !st->med_scratch ||
        !st->out_cols)
    {
        mbudget_state_free(st);
        return -1;
    }

    for (uint32_t m = 0u; m < nbmode; m++)
    {
        st->scale_nm[m] = 1.0f;
        st->scale2[m]   = 1.0f;
    }
    return 0;
}

MILK_COLD void mbudget_state_reset(MBUDGET_STATE *st)
{
    if (st == NULL || st->nbmode == 0u)
    {
        return;
    }
    const size_t n_hi   = (size_t) st->nbmode * st->hi_cap;
    const size_t n_dec  = (size_t) st->nbmode * st->geom.l_dec;
    const size_t n_spec = (size_t) st->nbmode * st->geom.nf_pad;
    memset(st->hi_ol, 0, sizeof(float) * n_hi);
    memset(st->hi_wfs, 0, sizeof(float) * n_hi);
    memset(st->hi_pfres, 0, sizeof(float) * n_hi);
    memset(st->hi_probe, 0, sizeof(float) * n_hi);
    memset(st->dec_ol, 0, sizeof(float) * n_dec);
    memset(st->dec_wfs, 0, sizeof(float) * n_dec);
    memset(st->dec_pfres, 0, sizeof(float) * n_dec);
    memset(st->pow_ol_ema, 0, sizeof(float) * n_spec);
    memset(st->pow_wfs_ema, 0, sizeof(float) * n_spec);
    memset(st->pow_res_ema, 0, sizeof(float) * n_spec);
    memset(st->xre_or_ema, 0, sizeof(float) * n_spec);
    memset(st->pow_probe_ema, 0, sizeof(float) * n_spec);
    memset(st->nvar_ema, 0, sizeof(float) * st->nbmode);
    memset(st->n_eff_m, 0, sizeof(float) * st->nbmode);
    st->hi_fill     = 0u;
    st->dec_head    = 0u;
    st->dec_fill    = 0u;
    st->ema_inited  = 0;
    st->prev_has_pf = 0;
}

MILK_COLD void mbudget_state_free(MBUDGET_STATE *st)
{
    if (st == NULL)
    {
        return;
    }
    mbudget_eof_free(&st->eof);
    mbudget_geom_free(&st->geom);
    mbudget_free_aligned(st->scale_nm);
    mbudget_free_aligned(st->scale2);
    mbudget_free_aligned(st->hi_ol);
    mbudget_free_aligned(st->hi_wfs);
    mbudget_free_aligned(st->hi_pfres);
    mbudget_free_aligned(st->hi_probe);
    mbudget_free_aligned(st->dec_ol);
    mbudget_free_aligned(st->dec_wfs);
    mbudget_free_aligned(st->dec_pfres);
    mbudget_free_aligned(st->pow_ol_ema);
    mbudget_free_aligned(st->pow_wfs_ema);
    mbudget_free_aligned(st->pow_res_ema);
    mbudget_free_aligned(st->xre_or_ema);
    mbudget_free_aligned(st->pow_probe_ema);
    mbudget_free_aligned(st->nvar_ema);
    mbudget_free_aligned(st->n_eff_m);
    mbudget_free_aligned(st->rho_d_m);
    mbudget_free_aligned(st->cxx_m);
    mbudget_free_aligned(st->cyy_m);
    mbudget_free_aligned(st->cxy_m);
    mbudget_free_aligned(st->lag_pred_raw_m);
    mbudget_free_aligned(st->ovsh_raw_m);
    mbudget_free_aligned(st->nopf_lag_raw_m);
    mbudget_free_aligned(st->med_scratch);
    mbudget_free_aligned(st->out_cols);
    memset(st, 0, sizeof(*st));
}

/* Shift & append 8 modes (or nm < 8 tail) for one channel directly in L1 cache */
static inline void shift_append_tile8(float *MILK_RESTRICT       dst,
                                      const float *MILK_RESTRICT src,
                                      const float *MILK_RESTRICT scale_m,
                                      uint32_t                   M,
                                      uint32_t                   hi_cap,
                                      uint32_t                   m0,
                                      uint32_t                   nm,
                                      uint32_t                   src_t0,
                                      uint32_t                   use_ns,
                                      uint32_t                   shift)
{
    if (shift > 0u)
    {
        for (uint32_t v = 0u; v < nm; v++)
        {
            float *row = &dst[(size_t) (m0 + v) * hi_cap];
            memmove(row, row + use_ns, sizeof(float) * shift);
        }
    }
    if (scale_m != NULL)
    {
        float sc[8];
        for (uint32_t v = 0u; v < nm; v++) sc[v] = scale_m[m0 + v];
        for (uint32_t t = 0u; t < use_ns; t++)
        {
            const float *srow = &src[(size_t) (src_t0 + t) * M + m0];
            uint32_t     col  = shift + t;
            for (uint32_t v = 0u; v < nm; v++)
            {
                float val                              = srow[v] * sc[v];
                dst[(size_t) (m0 + v) * hi_cap + col] = isfinite(val) ? val : 0.0f;
            }
        }
    }
    else
    {
        for (uint32_t t = 0u; t < use_ns; t++)
        {
            const float *srow = &src[(size_t) (src_t0 + t) * M + m0];
            uint32_t     col  = shift + t;
            for (uint32_t v = 0u; v < nm; v++)
            {
                float val                              = srow[v];
                dst[(size_t) (m0 + v) * hi_cap + col] = isfinite(val) ? val : 0.0f;
            }
        }
    }
}

MILK_HOT void mbudget_ingest_and_update_psd(MBUDGET_STATE            *st,
                                            const MBUDGET_CFG        *cfg,
                                            const float *MILK_RESTRICT ol_slice,
                                            const float *MILK_RESTRICT wfs_slice,
                                            const float *MILK_RESTRICT wfs_scale,
                                            const float *MILK_RESTRICT pfres_slice,
                                            const float *MILK_RESTRICT probe_slice,
                                            uint32_t                   ns)
{
    const uint32_t      M       = st->nbmode;
    const uint32_t      hi_cap  = st->hi_cap;
    const MBUDGET_GEOM *g       = &st->geom;
    const uint32_t      nseg    = g->nseg_hi;
    const uint32_t      nf_hi   = g->nf_hi;
    const uint32_t      k_hs    = g->k_hi_start;
    const uint32_t      k_le    = g->k_lo_end;
    const uint32_t      nf_comb = g->nf_comb;
    const uint32_t      nf_pad  = g->nf_pad;
    const uint32_t      decim   = g->decim;
    const uint32_t      ldec    = g->l_dec;
    const int           has_pf  = (pfres_slice != NULL);
    const int           has_prb = (probe_slice != NULL);
    const int           nth     = (cfg->n_threads > 0) ? cfg->n_threads : 1;

    if (has_prb)
    {
        st->has_probe = 1;
    }

    const int      init_pf_from_ol = (has_pf && !st->prev_has_pf && st->hi_fill > 0u);
    const uint32_t use_ns          = (ns < hi_cap) ? ns : hi_cap;
    const uint32_t src_t0          = ns - use_ns;
    const uint32_t shift           = hi_cap - use_ns;
    const uint32_t new_hi_fill     = (st->hi_fill + ns < hi_cap) ? (st->hi_fill + ns) : hi_cap;
    const uint32_t n_avail         = new_hi_fill;
    const uint32_t hi_off0         = hi_cap - n_avail;
    const uint32_t sl_off0         = hi_cap - use_ns;
    const uint32_t n_dec_add       = use_ns / decim;
    const uint32_t old_dhead       = st->dec_head;
    const uint32_t new_dhead       = (old_dhead + n_dec_add) % ldec;
    const uint32_t new_dfill = (st->dec_fill + n_dec_add < ldec) ? (st->dec_fill + n_dec_add) : ldec;
    const uint32_t d_lag     = (uint32_t) ceil((double) cfg->latency_fr - 1.0e-4);
    const uint32_t d_lag_use = (d_lag >= 1u) ? d_lag : 1u;

    /* Determine power-of-2 decimated FFT plan index (0..5 -> N=16,32,64,128,256,512) */
    uint32_t n_dec_fft = 1u;
    int      dec_pidx  = -1;
    while ((n_dec_fft << 1u) <= new_dfill && n_dec_fft < ldec)
    {
        n_dec_fft <<= 1u;
    }
    if (n_dec_fft >= 16u)
    {
        for (uint32_t pi = 0u; pi < 6u; pi++)
        {
            if ((16u << pi) == n_dec_fft)
            {
                dec_pidx = (int) pi;
                break;
            }
        }
    }

    const uint32_t step_hi = nseg >> 1u;
    const uint32_t nwin_hi = (n_avail >= nseg) ? (1u + (n_avail - nseg) / step_hi) : 1u;
    const float    sc_hi   = (float) (1.0 / ((double) nseg * g->hann_hi_s2 * (double) nwin_hi));
    const float    sc2_hi  = 2.0f * sc_hi;
    const float    inv_dec = 1.0f / (float) decim;
    const float    sw0_f   = (float) g->splice_w0;
    const float    inv_hfb = (float) (1.0 / ((g->hf_bw_frac > 1.0e-6) ? g->hf_bw_frac : 1.0));
    const int      init_ew = !st->ema_inited;
    const double   tf_fast = (cfg->tau_fast_s >= 0.20) ? cfg->tau_fast_s : 1.5;
    const double   tf_fnt  = (cfg->tau_faint_s >= tf_fast) ? cfg->tau_faint_s : tf_fast;
    const double   snr_mid = (cfg->snr_mid > 1.0e-3) ? cfg->snr_mid : 1.0;

    /* Precompute decimated window weights & bin-mapping once if n_dec_fft < ldec */
    float    dec_win_tmp[MBUDGET_MAX_LDEC];
    float    dec_fac_tmp[MBUDGET_MAX_LDEC / 2u];
    uint32_t dec_kt_tmp[MBUDGET_MAX_LDEC / 2u];
    uint32_t dec_kb_end = 0u;
    if (dec_pidx >= 0)
    {
        const uint32_t nd = n_dec_fft;
        double         ws2;
        if (nd == ldec)
        {
            memcpy(dec_win_tmp, g->hann_dec, sizeof(float) * nd);
            ws2 = g->hann_dec_s2;
        }
        else
        {
            ws2 = 0.0;
            for (uint32_t i = 0u; i < nd; i++)
            {
                double wd      = 0.5 * (1.0 - cos(2.0 * M_PI * (double) i / (double) nd));
                dec_win_tmp[i] = (float) wd;
                ws2           += wd * wd;
            }
        }
        const double   sc_lo  = 2.0 / ((double) nd * ws2);
        const double   df_cur = g->fs_dec / (double) nd;
        const double   f_cut  = ((double) k_le - 0.5) * g->df_lo;
        const uint32_t khalf  = nd >> 1u;
        dec_kb_end            = 1u;
        for (uint32_t kb = 1u; kb < khalf; kb++)
        {
            double fk = (double) kb * df_cur;
            if (fk >= f_cut) break;
            double inv_s2;
            if (nd == ldec && kb < k_le)
            {
                inv_s2 = (double) g->sinc2_inv[kb];
            }
            else
            {
                double x  = M_PI * fk / g->fs_dec;
                double sx = (x > 1.0e-8) ? (sin(x) / x) : 1.0;
                inv_s2    = 1.0 / (sx * sx);
            }
            uint32_t kt = (nd == ldec) ? kb : (uint32_t) lround(fk / g->df_lo);
            if (kt < 1u) kt = 1u;
            if (kt >= k_le) kt = k_le - 1u;
            dec_fac_tmp[kb] = (float) (sc_lo * inv_s2);
            dec_kt_tmp[kb]  = kt;
            dec_kb_end      = kb + 1u;
        }
    }

    const uint32_t n_tiles = (M + 7u) >> 3u;

    /* Single fused OpenMP region over 8-mode tiles:
     * L1-resident shift/transpose + decimation + lag-d rho + 8-wide SIMD FFTs + EWMA! */
#pragma omp parallel num_threads(nth) if (parallel : nth > 1)
    {
        MILK_ALIGNED(64) float win_a[MBUDGET_MAX_NSEG * 8u];
        MILK_ALIGNED(64) float win_b[MBUDGET_MAX_NSEG * 8u];
        MILK_ALIGNED(64) float fft_r[MBUDGET_MAX_NSEG * 8u];
        MILK_ALIGNED(64) float fft_i[MBUDGET_MAX_NSEG * 8u];
        MILK_ALIGNED(64) float A_re[(MBUDGET_MAX_NSEG / 2u + 1u) * 8u];
        MILK_ALIGNED(64) float A_im[(MBUDGET_MAX_NSEG / 2u + 1u) * 8u];
        MILK_ALIGNED(64) float B_re[(MBUDGET_MAX_NSEG / 2u + 1u) * 8u];
        MILK_ALIGNED(64) float B_im[(MBUDGET_MAX_NSEG / 2u + 1u) * 8u];
        MILK_ALIGNED(64) float R_re[(MBUDGET_MAX_NSEG / 2u + 1u) * 8u];
        MILK_ALIGNED(64) float R_im[(MBUDGET_MAX_NSEG / 2u + 1u) * 8u];
        MILK_ALIGNED(64) float P_re[(MBUDGET_MAX_NSEG / 2u + 1u) * 8u];
        MILK_ALIGNED(64) float P_im[(MBUDGET_MAX_NSEG / 2u + 1u) * 8u];

        MILK_ALIGNED(64) float p_hi_ol[(MBUDGET_MAX_NSEG / 2u + 1u) * 8u];
        MILK_ALIGNED(64) float p_hi_wf[(MBUDGET_MAX_NSEG / 2u + 1u) * 8u];
        MILK_ALIGNED(64) float p_hi_pf[(MBUDGET_MAX_NSEG / 2u + 1u) * 8u];
        MILK_ALIGNED(64) float x_hi_or[(MBUDGET_MAX_NSEG / 2u + 1u) * 8u];
        MILK_ALIGNED(64) float p_hi_pr[(MBUDGET_MAX_NSEG / 2u + 1u) * 8u];

        MILK_ALIGNED(64) float sl_ol[MBUDGET_MAX_NF];
        MILK_ALIGNED(64) float sl_wf[MBUDGET_MAX_NF];
        MILK_ALIGNED(64) float sl_pf[MBUDGET_MAX_NF];
        MILK_ALIGNED(64) float sl_xr[MBUDGET_MAX_NF];
        MILK_ALIGNED(64) float sl_pr[MBUDGET_MAX_NF];

#pragma omp for schedule(static)
        for (uint32_t tile = 0u; tile < n_tiles; tile++)
        {
            const uint32_t m0 = tile * 8u;
            const uint32_t nm = (m0 + 8u <= M) ? 8u : (M - m0);

            /* 1) L1-fused shift & transpose for this 8-mode tile */
            if (UNLIKELY(init_pf_from_ol))
            {
                for (uint32_t v = 0u; v < nm; v++)
                {
                    memcpy(&st->hi_pfres[(size_t) (m0 + v) * hi_cap],
                           &st->hi_ol[(size_t) (m0 + v) * hi_cap], sizeof(float) * hi_cap);
                }
            }
            shift_append_tile8(st->hi_ol, ol_slice, NULL, M, hi_cap, m0, nm, src_t0, use_ns, shift);
            shift_append_tile8(st->hi_wfs, wfs_slice, wfs_scale, M, hi_cap, m0, nm, src_t0, use_ns,
                               shift);
            if (has_pf)
            {
                shift_append_tile8(st->hi_pfres, pfres_slice, NULL, M, hi_cap, m0, nm, src_t0,
                                   use_ns, shift);
            }
            if (has_prb)
            {
                shift_append_tile8(st->hi_probe, probe_slice, NULL, M, hi_cap, m0, nm, src_t0,
                                   use_ns, shift);
            }

            /* 2) Per-mode decimation, WFS lag-d rho, and high-rate means */
            float fmu_o[8] = { 0 }, fmu_w[8] = { 0 }, fmu_r[8] = { 0 }, fmu_p[8] = { 0 };
            float inv_av   = 1.0f / (float) n_avail;
            for (uint32_t v = 0u; v < nm; v++)
            {
                const uint32_t             m   = m0 + v;
                const float *MILK_RESTRICT rol = &st->hi_ol[(size_t) m * hi_cap];
                const float *MILK_RESTRICT rwf = &st->hi_wfs[(size_t) m * hi_cap];
                const float *MILK_RESTRICT rpf = has_pf ? &st->hi_pfres[(size_t) m * hi_cap] : NULL;
                const float *MILK_RESTRICT rpr = has_prb ? &st->hi_probe[(size_t) m * hi_cap] : NULL;

                /* Decimation */
                float *MILK_RESTRICT dol = &st->dec_ol[(size_t) m * ldec];
                float *MILK_RESTRICT dwf = &st->dec_wfs[(size_t) m * ldec];
                float *MILK_RESTRICT dpf = &st->dec_pfres[(size_t) m * ldec];
                for (uint32_t b = 0u; b < n_dec_add; b++)
                {
                    const uint32_t base = sl_off0 + b * decim;
                    float          so = 0.0f, sw = 0.0f, sr = 0.0f;
#pragma omp simd reduction(+ : so, sw, sr)
                    for (uint32_t j = 0u; j < decim; j++)
                    {
                        so += rol[base + j];
                        sw += rwf[base + j];
                        if (has_pf) sr += rpf[base + j];
                    }
                    uint32_t slot = (old_dhead + b) % ldec;
                    dol[slot]     = so * inv_dec;
                    dwf[slot]     = sw * inv_dec;
                    dpf[slot]     = has_pf ? (sr * inv_dec) : (so * inv_dec);
                }

                /* WFS lag-d autocorrelation */
                if (LIKELY(use_ns > d_lag_use + 8u))
                {
                    float mw_f = 0.0f;
#pragma omp simd reduction(+ : mw_f)
                    for (uint32_t t = 0u; t < use_ns; t++) mw_f += rwf[sl_off0 + t];
                    mw_f /= (float) use_ns;
                    float v0 = 0.0f, vd = 0.0f;
#pragma omp simd reduction(+ : v0)
                    for (uint32_t t = 0u; t < use_ns; t++)
                    {
                        float x0 = rwf[sl_off0 + t] - mw_f;
                        v0      += x0 * x0;
                    }
#pragma omp simd reduction(+ : vd)
                    for (uint32_t t = d_lag_use; t < use_ns; t++)
                    {
                        vd += (rwf[sl_off0 + t] - mw_f) * (rwf[sl_off0 + t - d_lag_use] - mw_f);
                    }
                    st->rho_d_m[m] = (v0 > 1.0e-24f) ? (vd / v0) : 0.0f;
                }
                else
                {
                    st->rho_d_m[m] = 0.0f;
                }

                /* High-rate window means */
                float mo = 0.0f, mw = 0.0f, mr = 0.0f, mp = 0.0f;
#pragma omp simd reduction(+ : mo, mw)
                for (uint32_t t = 0u; t < n_avail; t++)
                {
                    mo += rol[hi_off0 + t];
                    mw += rwf[hi_off0 + t];
                }
                fmu_o[v] = mo * inv_av;
                fmu_w[v] = mw * inv_av;
                if (has_pf)
                {
#pragma omp simd reduction(+ : mr)
                    for (uint32_t t = 0u; t < n_avail; t++) mr += rpf[hi_off0 + t];
                    fmu_r[v] = mr * inv_av;
                }
                if (has_prb)
                {
#pragma omp simd reduction(+ : mp)
                    for (uint32_t t = 0u; t < n_avail; t++) mp += rpr[hi_off0 + t];
                    fmu_p[v] = mp * inv_av;
                }
            }

            /* 3) 8-wide SIMD rolling Hann Welch high-rate FFTs */
            memset(p_hi_ol, 0, sizeof(float) * nf_hi * 8u);
            memset(p_hi_wf, 0, sizeof(float) * nf_hi * 8u);
            if (has_pf)
            {
                memset(p_hi_pf, 0, sizeof(float) * nf_hi * 8u);
                memset(x_hi_or, 0, sizeof(float) * nf_hi * 8u);
            }
            if (has_prb)
            {
                memset(p_hi_pr, 0, sizeof(float) * nf_hi * 8u);
            }

            for (uint32_t w = 0u; w < nwin_hi; w++)
            {
                const uint32_t off   = hi_off0 + w * step_hi;
                const uint32_t ncopy = (n_avail >= nseg) ? nseg : n_avail;
                if (UNLIKELY(ncopy < nseg || nm < 8u))
                {
                    memset(win_a, 0, sizeof(float) * nseg * 8u);
                    memset(win_b, 0, sizeof(float) * nseg * 8u);
                }
                for (uint32_t v = 0u; v < nm; v++)
                {
                    const uint32_t             m   = m0 + v;
                    const float *MILK_RESTRICT rol = &st->hi_ol[(size_t) m * hi_cap + off];
                    const float *MILK_RESTRICT rwf = &st->hi_wfs[(size_t) m * hi_cap + off];
                    const float                mo  = fmu_o[v];
                    const float                mw  = fmu_w[v];
                    for (uint32_t i = 0u; i < ncopy; i++)
                    {
                        float hw          = g->hann_hi[i];
                        win_a[i * 8u + v] = (rol[i] - mo) * hw;
                        win_b[i * 8u + v] = (rwf[i] - mw) * hw;
                    }
                }
                mbudget_fft_pair_real_x8(&g->plan_hi, win_a, win_b, fft_r, fft_i, A_re, A_im, B_re,
                                         B_im);

                if (has_pf || has_prb)
                {
                    if (UNLIKELY(ncopy < nseg || nm < 8u || !has_pf || !has_prb))
                    {
                        memset(win_a, 0, sizeof(float) * nseg * 8u);
                        if (has_prb) memset(win_b, 0, sizeof(float) * nseg * 8u);
                    }
                    for (uint32_t v = 0u; v < nm; v++)
                    {
                        const uint32_t m = m0 + v;
                        if (has_pf)
                        {
                            const float *MILK_RESTRICT rpf =
                                &st->hi_pfres[(size_t) m * hi_cap + off];
                            const float mr = fmu_r[v];
                            for (uint32_t i = 0u; i < ncopy; i++)
                            {
                                win_a[i * 8u + v] = (rpf[i] - mr) * g->hann_hi[i];
                            }
                        }
                        if (has_prb)
                        {
                            const float *MILK_RESTRICT rpr =
                                &st->hi_probe[(size_t) m * hi_cap + off];
                            const float mp = fmu_p[v];
                            for (uint32_t i = 0u; i < ncopy; i++)
                            {
                                win_b[i * 8u + v] = (rpr[i] - mp) * g->hann_hi[i];
                            }
                        }
                    }
                    mbudget_fft_pair_real_x8(&g->plan_hi, win_a, has_prb ? win_b : NULL, fft_r,
                                             fft_i, R_re, R_im, has_prb ? P_re : NULL,
                                             has_prb ? P_im : NULL);
                }

                /* Accumulate one-sided power & cross-power across all 8 lanes */
                const uint32_t kn8 = (nf_hi - 1u) * 8u;
#pragma omp simd
                for (uint32_t v = 0u; v < 8u; v++)
                {
                    p_hi_ol[v]       += A_re[v] * A_re[v] * sc_hi;
                    p_hi_wf[v]       += B_re[v] * B_re[v] * sc_hi;
                    p_hi_ol[kn8 + v] += A_re[kn8 + v] * A_re[kn8 + v] * sc_hi;
                    p_hi_wf[kn8 + v] += B_re[kn8 + v] * B_re[kn8 + v] * sc_hi;
                }
                for (uint32_t k = 1u; k < nf_hi - 1u; k++)
                {
                    uint32_t k8 = k * 8u;
#pragma omp simd
                    for (uint32_t v = 0u; v < 8u; v++)
                    {
                        float ar         = A_re[k8 + v];
                        float ai         = A_im[k8 + v];
                        float br         = B_re[k8 + v];
                        float bi         = B_im[k8 + v];
                        p_hi_ol[k8 + v] += (ar * ar + ai * ai) * sc2_hi;
                        p_hi_wf[k8 + v] += (br * br + bi * bi) * sc2_hi;
                    }
                }
                if (has_pf)
                {
#pragma omp simd
                    for (uint32_t v = 0u; v < 8u; v++)
                    {
                        p_hi_pf[v]       += R_re[v] * R_re[v] * sc_hi;
                        x_hi_or[v]       += A_re[v] * R_re[v] * sc_hi;
                        p_hi_pf[kn8 + v] += R_re[kn8 + v] * R_re[kn8 + v] * sc_hi;
                        x_hi_or[kn8 + v] += A_re[kn8 + v] * R_re[kn8 + v] * sc_hi;
                    }
                    for (uint32_t k = 1u; k < nf_hi - 1u; k++)
                    {
                        uint32_t k8 = k * 8u;
#pragma omp simd
                        for (uint32_t v = 0u; v < 8u; v++)
                        {
                            float rr         = R_re[k8 + v];
                            float ri         = R_im[k8 + v];
                            p_hi_pf[k8 + v] += (rr * rr + ri * ri) * sc2_hi;
                            x_hi_or[k8 + v] += (A_re[k8 + v] * rr + A_im[k8 + v] * ri) * sc2_hi;
                        }
                    }
                }
                if (has_prb)
                {
#pragma omp simd
                    for (uint32_t v = 0u; v < 8u; v++)
                    {
                        p_hi_pr[v]       += P_re[v] * P_re[v] * sc_hi;
                        p_hi_pr[kn8 + v] += P_re[kn8 + v] * P_re[kn8 + v] * sc_hi;
                    }
                    for (uint32_t k = 1u; k < nf_hi - 1u; k++)
                    {
                        uint32_t k8 = k * 8u;
#pragma omp simd
                        for (uint32_t v = 0u; v < 8u; v++)
                        {
                            float pr         = P_re[k8 + v];
                            float pi_        = P_im[k8 + v];
                            p_hi_pr[k8 + v] += (pr * pr + pi_ * pi_) * sc2_hi;
                        }
                    }
                }
            }

            /* 4) 8-wide SIMD decimated low-rate FFTs */
            float fdo[8] = { 0 }, fdw[8] = { 0 }, fdr[8] = { 0 };
            if (dec_pidx >= 0)
            {
                const uint32_t nd     = n_dec_fft;
                const uint32_t start  = (new_dhead + ldec - nd) % ldec;
                const float    inv_nd = 1.0f / (float) nd;
                if (UNLIKELY(nm < 8u))
                {
                    memset(win_a, 0, sizeof(float) * nd * 8u);
                    memset(win_b, 0, sizeof(float) * nd * 8u);
                }
                for (uint32_t v = 0u; v < nm; v++)
                {
                    const uint32_t             m   = m0 + v;
                    const float *MILK_RESTRICT dol = &st->dec_ol[(size_t) m * ldec];
                    const float *MILK_RESTRICT dwf = &st->dec_wfs[(size_t) m * ldec];
                    float                      mo = 0.0f, mw = 0.0f;
                    for (uint32_t i = 0u; i < nd; i++)
                    {
                        uint32_t slot = (start + i) % ldec;
                        mo           += dol[slot];
                        mw           += dwf[slot];
                    }
                    mo     *= inv_nd;
                    mw     *= inv_nd;
                    fdo[v]  = mo;
                    fdw[v]  = mw;
                    for (uint32_t i = 0u; i < nd; i++)
                    {
                        uint32_t slot     = (start + i) % ldec;
                        float    wd       = dec_win_tmp[i];
                        win_a[i * 8u + v] = (dol[slot] - mo) * wd;
                        win_b[i * 8u + v] = (dwf[slot] - mw) * wd;
                    }
                }
                mbudget_fft_pair_real_x8(&g->plan_dec[dec_pidx], win_a, win_b, fft_r, fft_i, A_re,
                                         A_im, B_re, B_im);

                if (has_pf)
                {
                    if (UNLIKELY(nm < 8u)) memset(win_a, 0, sizeof(float) * nd * 8u);
                    for (uint32_t v = 0u; v < nm; v++)
                    {
                        const uint32_t             m   = m0 + v;
                        const float *MILK_RESTRICT dpf = &st->dec_pfres[(size_t) m * ldec];
                        float                      mr  = 0.0f;
                        for (uint32_t i = 0u; i < nd; i++) mr += dpf[(start + i) % ldec];
                        mr    *= inv_nd;
                        fdr[v] = mr;
                        for (uint32_t i = 0u; i < nd; i++)
                        {
                            win_a[i * 8u + v] = (dpf[(start + i) % ldec] - mr) * dec_win_tmp[i];
                        }
                    }
                    mbudget_fft_pair_real_x8(&g->plan_dec[dec_pidx], win_a, NULL, fft_r, fft_i,
                                             R_re, R_im, NULL, NULL);
                }
            }

            /* 5) Assemble combined 2-band Parseval spectra & update causal EWMA per mode */
            for (uint32_t v = 0u; v < nm; v++)
            {
                const uint32_t m = m0 + v;

                float hf_sum = 0.0f;
                for (uint32_t k = g->k_hf0; k <= g->k_hf1; k++)
                {
                    hf_sum += p_hi_ol[k * 8u + v];
                }
                float nvar_sl = hf_sum * inv_hfb;

                memset(sl_ol, 0, sizeof(float) * k_le);
                memset(sl_wf, 0, sizeof(float) * k_le);
                memset(sl_pf, 0, sizeof(float) * k_le);
                memset(sl_xr, 0, sizeof(float) * k_le);
                if (has_prb) memset(sl_pr, 0, sizeof(float) * k_le);

                for (uint32_t j = 0u; j < g->n_hi_keep; j++)
                {
                    uint32_t src_idx = (k_hs + j) * 8u + v;
                    float    sw      = (j == 0u) ? sw0_f : 1.0f;
                    sl_ol[k_le + j]  = p_hi_ol[src_idx] * sw;
                    sl_wf[k_le + j]  = p_hi_wf[src_idx] * sw;
                    sl_pf[k_le + j]  = has_pf ? (p_hi_pf[src_idx] * sw) : sl_ol[k_le + j];
                    sl_xr[k_le + j]  = has_pf ? (x_hi_or[src_idx] * sw) : sl_ol[k_le + j];
                    if (has_prb) sl_pr[k_le + j] = p_hi_pr[src_idx] * sw;
                }

                if (dec_pidx >= 0)
                {
                    sl_ol[0] = fdo[v] * fdo[v];
                    sl_wf[0] = fdw[v] * fdw[v];
                    sl_pf[0] = has_pf ? (fdr[v] * fdr[v]) : sl_ol[0];
                    sl_xr[0] = has_pf ? (fdo[v] * fdr[v]) : sl_ol[0];
                    for (uint32_t kb = 1u; kb < dec_kb_end; kb++)
                    {
                        uint32_t k8  = kb * 8u + v;
                        uint32_t kt  = dec_kt_tmp[kb];
                        float    fac = dec_fac_tmp[kb];
                        float    po  = (A_re[k8] * A_re[k8] + A_im[k8] * A_im[k8]) * fac;
                        float    pw  = (B_re[k8] * B_re[k8] + B_im[k8] * B_im[k8]) * fac;
                        sl_ol[kt]   += po;
                        sl_wf[kt]   += pw;
                        if (has_pf)
                        {
                            sl_pf[kt] += (R_re[k8] * R_re[k8] + R_im[k8] * R_im[k8]) * fac;
                            sl_xr[kt] += (A_re[k8] * R_re[k8] + A_im[k8] * R_im[k8]) * fac;
                        }
                        else
                        {
                            sl_pf[kt] += po;
                            sl_xr[kt] += po;
                        }
                    }
                }
                else
                {
                    sl_ol[0] = fmu_o[v] * fmu_o[v];
                    sl_wf[0] = fmu_w[v] * fmu_w[v];
                    sl_pf[0] = has_pf ? (fmu_r[v] * fmu_r[v]) : sl_ol[0];
                    sl_xr[0] = has_pf ? (fmu_o[v] * fmu_r[v]) : sl_ol[0];
                    for (uint32_t kb = 1u; kb < k_hs; kb++)
                    {
                        double   fk  = (double) kb * g->df_hi;
                        uint32_t kt  = (uint32_t) lround(fk / g->df_lo);
                        if (kt < 1u) kt = 1u;
                        if (kt >= k_le) kt = k_le - 1u;
                        uint32_t k8 = kb * 8u + v;
                        sl_ol[kt]  += p_hi_ol[k8];
                        sl_wf[kt]  += p_hi_wf[k8];
                        sl_pf[kt]  += has_pf ? p_hi_pf[k8] : p_hi_ol[k8];
                        sl_xr[kt]  += has_pf ? x_hi_or[k8] : p_hi_ol[k8];
                    }
                }
                if (has_prb)
                {
                    sl_pr[0] = fmu_p[v] * fmu_p[v];
                    for (uint32_t kb = 1u; kb < k_hs; kb++)
                    {
                        double   fk = (double) kb * g->df_hi;
                        uint32_t kt = (uint32_t) lround(fk / g->df_lo);
                        if (kt < 1u) kt = 1u;
                        if (kt >= k_le) kt = k_le - 1u;
                        sl_pr[kt] += p_hi_pr[kb * 8u + v];
                    }
                }

                float *MILK_RESTRICT eo = &st->pow_ol_ema[(size_t) m * nf_pad];
                float *MILK_RESTRICT ew = &st->pow_wfs_ema[(size_t) m * nf_pad];
                float *MILK_RESTRICT er = &st->pow_res_ema[(size_t) m * nf_pad];
                float *MILK_RESTRICT ex = &st->xre_or_ema[(size_t) m * nf_pad];
                float *MILK_RESTRICT ep = &st->pow_probe_ema[(size_t) m * nf_pad];

                if (UNLIKELY(init_ew))
                {
                    memcpy(eo, sl_ol, sizeof(float) * nf_comb);
                    memcpy(ew, sl_wf, sizeof(float) * nf_comb);
                    memcpy(er, sl_pf, sizeof(float) * nf_comb);
                    memcpy(ex, sl_xr, sizeof(float) * nf_comb);
                    if (has_prb) memcpy(ep, sl_pr, sizeof(float) * nf_comb);
                    st->nvar_ema[m] = nvar_sl;
                    st->n_eff_m[m]  = (float) ns;
                }
                else
                {
                    float tot_cur = 0.0f;
#pragma omp simd reduction(+ : tot_cur)
                    for (uint32_t k = 0u; k < nf_comb; k++) tot_cur += eo[k];
                    double nv_c  = (double) st->nvar_ema[m];
                    double snr_c = ((double) tot_cur > nv_c)
                                       ? (((double) tot_cur - nv_c) / (nv_c + 1.0e-24))
                                       : 0.0;
                    double tau_m = tf_fast + (tf_fnt - tf_fast) / (1.0 + snr_c / snr_mid);
                    double n_cap = tau_m * g->fs_hz;
                    if (n_cap < (double) ns) n_cap = (double) ns;
                    double ne_new = (double) st->n_eff_m[m] + (double) ns;
                    if (ne_new > n_cap) ne_new = n_cap;
                    float lam_hi    = (float) ((double) ns / ne_new);
                    float lam_lo    = (lam_hi * 1.5f > 0.80f) ? 0.80f : (lam_hi * 1.5f);
                    float om_hi     = 1.0f - lam_hi;
                    float om_lo     = 1.0f - lam_lo;
                    st->n_eff_m[m]  = (float) ne_new;
                    st->nvar_ema[m] = om_hi * st->nvar_ema[m] + lam_hi * nvar_sl;

#pragma omp simd
                    for (uint32_t k = 0u; k < k_le; k++)
                    {
                        eo[k] = om_lo * eo[k] + lam_lo * sl_ol[k];
                        ew[k] = om_lo * ew[k] + lam_lo * sl_wf[k];
                        er[k] = om_lo * er[k] + lam_lo * sl_pf[k];
                        ex[k] = om_lo * ex[k] + lam_lo * sl_xr[k];
                        if (st->has_probe)
                            ep[k] = om_lo * ep[k] + lam_lo * (has_prb ? sl_pr[k] : 0.0f);
                    }
#pragma omp simd
                    for (uint32_t k = k_le; k < nf_comb; k++)
                    {
                        eo[k] = om_hi * eo[k] + lam_hi * sl_ol[k];
                        ew[k] = om_hi * ew[k] + lam_hi * sl_wf[k];
                        er[k] = om_hi * er[k] + lam_hi * sl_pf[k];
                        ex[k] = om_hi * ex[k] + lam_hi * sl_xr[k];
                        if (st->has_probe)
                            ep[k] = om_hi * ep[k] + lam_hi * (has_prb ? sl_pr[k] : 0.0f);
                    }
                }
            }
        }
    }

    st->hi_fill       = new_hi_fill;
    st->dec_head      = new_dhead;
    st->dec_fill      = new_dfill;
    st->ema_inited    = 1;
    st->prev_has_pf   = has_pf;
    st->n_updates    += 1u;
    st->total_frames += (uint64_t) ns;
}
