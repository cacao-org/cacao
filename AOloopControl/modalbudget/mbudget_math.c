// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    mbudget_math.c
 * @brief   Aligned memory allocation, precomputed-twiddle radix-2 real-pair FFT,
 *          2-band Parseval frequency geometry, plant response / dynpsol FIR loader,
 *          and exact pupil-weighted DM influence-stencil mode scaling.
 */

// MILK_CMAKE_REQUEST_CFITSIO

#ifdef _OPENMP
#    include <omp.h>
#endif
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef USE_CFITSIO
#    include <fitsio.h>
#endif

#include "AOloopControl/modalbudget/mbudget_internal.h"

/* ================================================================
 * 1.  64-BYTE ALIGNED ALLOCATION HELPERS
 * ============================================================= */

void *mbudget_alloc_aligned(size_t nbytes)
{
    if (nbytes == 0u)
    {
        return NULL;
    }
    size_t sz  = (nbytes + 63u) & ~(size_t) 63u;
    void  *ptr = NULL;
    if (posix_memalign(&ptr, 64u, sz) != 0)
    {
        return NULL;
    }
    memset(ptr, 0, sz);
    return ptr;
}

void mbudget_free_aligned(void *ptr)
{
    free(ptr);
}

/* ================================================================
 * 2.  PRECOMPUTED-TWIDDLE RADIX-2 REAL-PAIR FFT (L1 CACHE RESIDENT)
 * ============================================================= */

MILK_COLD int mbudget_fft_plan_init(MBUDGET_FFT_PLAN *pl, uint32_t n)
{
    memset(pl, 0, sizeof(*pl));
    if (n < 4u || (n & (n - 1u)) != 0u)
    {
        return -1;
    }
    uint32_t log2n = 0u;
    for (uint32_t t = n; t > 1u; t >>= 1u)
    {
        log2n++;
    }
    pl->n      = n;
    pl->log2n  = log2n;
    pl->bitrev = (uint32_t *) mbudget_alloc_aligned(sizeof(uint32_t) * n);
    pl->tw_re  = (float *) mbudget_alloc_aligned(sizeof(float) * n);
    pl->tw_im  = (float *) mbudget_alloc_aligned(sizeof(float) * n);
    if (!pl->bitrev || !pl->tw_re || !pl->tw_im)
    {
        mbudget_fft_plan_free(pl);
        return -1;
    }

    for (uint32_t i = 0u; i < n; i++)
    {
        uint32_t x = i;
        uint32_t r = 0u;
        for (uint32_t b = 0u; b < log2n; b++)
        {
            r = (r << 1u) | (x & 1u);
            x >>= 1u;
        }
        pl->bitrev[i] = r;
    }

    /* Stage-packed twiddles: stage of half-length h occupies [h .. 2*h - 1] */
    for (uint32_t len = 2u; len <= n; len <<= 1u)
    {
        uint32_t h   = len >> 1u;
        double   ang = -2.0 * M_PI / (double) len;
        for (uint32_t k = 0u; k < h; k++)
        {
            double a          = ang * (double) k;
            pl->tw_re[h + k]  = (float) cos(a);
            pl->tw_im[h + k]  = (float) sin(a);
        }
    }
    return 0;
}

MILK_COLD void mbudget_fft_plan_free(MBUDGET_FFT_PLAN *pl)
{
    if (pl == NULL)
    {
        return;
    }
    mbudget_free_aligned(pl->bitrev);
    mbudget_free_aligned(pl->tw_re);
    mbudget_free_aligned(pl->tw_im);
    memset(pl, 0, sizeof(*pl));
}

/**
 * Compute two real N-point FFTs simultaneously via z = a + i*b using precomputed twiddles.
 * Outputs one-sided complex spectra A[0..N/2] and B[0..N/2].
 * If `b == NULL`, sets imaginary input to 0 (B_re/B_im may also be NULL).
 */
MILK_HOT void mbudget_fft_pair_real(const MBUDGET_FFT_PLAN *MILK_RESTRICT pl,
                                    const float *MILK_RESTRICT            a,
                                    const float *MILK_RESTRICT            b,
                                    float *MILK_RESTRICT                  buf_re,
                                    float *MILK_RESTRICT                  buf_im,
                                    float *MILK_RESTRICT                  A_re,
                                    float *MILK_RESTRICT                  A_im,
                                    float *MILK_RESTRICT                  B_re,
                                    float *MILK_RESTRICT                  B_im)
{
    const uint32_t                 n      = pl->n;
    const uint32_t *MILK_RESTRICT  bitrev = pl->bitrev;
    const float *MILK_RESTRICT     tw_re  = pl->tw_re;
    const float *MILK_RESTRICT     tw_im  = pl->tw_im;

    if (LIKELY(b != NULL))
    {
        for (uint32_t i = 0u; i < n; i++)
        {
            uint32_t r = bitrev[i];
            buf_re[i]  = a[r];
            buf_im[i]  = b[r];
        }
    }
    else
    {
        for (uint32_t i = 0u; i < n; i++)
        {
            uint32_t r = bitrev[i];
            buf_re[i]  = a[r];
            buf_im[i]  = 0.0f;
        }
    }

    /* Stage 1 (len = 2, h = 1, tw = 1+0i): pure add/sub */
    for (uint32_t i = 0u; i < n; i += 2u)
    {
        float ur      = buf_re[i];
        float ui      = buf_im[i];
        float vr      = buf_re[i + 1u];
        float vi      = buf_im[i + 1u];
        buf_re[i]     = ur + vr;
        buf_im[i]     = ui + vi;
        buf_re[i + 1u] = ur - vr;
        buf_im[i + 1u] = ui - vi;
    }

    /* Remaining stages len = 4 .. n */
    for (uint32_t len = 4u; len <= n; len <<= 1u)
    {
        const uint32_t             h   = len >> 1u;
        const float *MILK_RESTRICT wrp = &tw_re[h];
        const float *MILK_RESTRICT wip = &tw_im[h];
        for (uint32_t i = 0u; i < n; i += len)
        {
            float *MILK_RESTRICT r0 = &buf_re[i];
            float *MILK_RESTRICT i0 = &buf_im[i];
            float *MILK_RESTRICT r1 = &buf_re[i + h];
            float *MILK_RESTRICT i1 = &buf_im[i + h];
#pragma omp simd
            for (uint32_t k = 0u; k < h; k++)
            {
                float wr = wrp[k];
                float wi = wip[k];
                float ur = r0[k];
                float ui = i0[k];
                float tr = r1[k];
                float ti = i1[k];
                float vr = tr * wr - ti * wi;
                float vi = tr * wi + ti * wr;
                r0[k]    = ur + vr;
                i0[k]    = ui + vi;
                r1[k]    = ur - vr;
                i1[k]    = ui - vi;
            }
        }
    }

    /* Unpack two real one-sided spectra via exact conjugate symmetry */
    const uint32_t nh = n >> 1u;
    A_re[0]           = buf_re[0];
    A_im[0]           = 0.0f;
    A_re[nh]          = buf_re[nh];
    A_im[nh]          = 0.0f;
    if (LIKELY(b != NULL && B_re != NULL && B_im != NULL))
    {
        B_re[0]  = buf_im[0];
        B_im[0]  = 0.0f;
        B_re[nh] = buf_im[nh];
        B_im[nh] = 0.0f;
#pragma omp simd
        for (uint32_t k = 1u; k < nh; k++)
        {
            uint32_t nk = n - k;
            float    zr = buf_re[k];
            float    zi = buf_im[k];
            float    mr = buf_re[nk];
            float    mi = buf_im[nk];
            A_re[k]     = 0.5f * (zr + mr);
            A_im[k]     = 0.5f * (zi - mi);
            B_re[k]     = 0.5f * (zi + mi);
            B_im[k]     = 0.5f * (mr - zr);
        }
    }
    else
    {
#pragma omp simd
        for (uint32_t k = 1u; k < nh; k++)
        {
            A_re[k] = buf_re[k];
            A_im[k] = buf_im[k];
        }
    }
}

MILK_HOT void mbudget_fft_pair_real_x8(const MBUDGET_FFT_PLAN *MILK_RESTRICT pl,
                                       const float *MILK_RESTRICT            a,
                                       const float *MILK_RESTRICT            b,
                                       float *MILK_RESTRICT                  buf_re,
                                       float *MILK_RESTRICT                  buf_im,
                                       float *MILK_RESTRICT                  A_re,
                                       float *MILK_RESTRICT                  A_im,
                                       float *MILK_RESTRICT                  B_re,
                                       float *MILK_RESTRICT                  B_im)
{
    const uint32_t                n      = pl->n;
    const uint32_t *MILK_RESTRICT bitrev = pl->bitrev;
    const float *MILK_RESTRICT    tw_re  = pl->tw_re;
    const float *MILK_RESTRICT    tw_im  = pl->tw_im;

    if (LIKELY(b != NULL))
    {
        for (uint32_t i = 0u; i < n; i++)
        {
            uint32_t     r  = bitrev[i] * 8u;
            uint32_t     o  = i * 8u;
            const float *ar = &a[r];
            const float *br = &b[r];
            float       *dr = &buf_re[o];
            float       *di = &buf_im[o];
#pragma omp simd
            for (uint32_t v = 0u; v < 8u; v++)
            {
                dr[v] = ar[v];
                di[v] = br[v];
            }
        }
    }
    else
    {
        for (uint32_t i = 0u; i < n; i++)
        {
            uint32_t     r  = bitrev[i] * 8u;
            uint32_t     o  = i * 8u;
            const float *ar = &a[r];
            float       *dr = &buf_re[o];
            float       *di = &buf_im[o];
#pragma omp simd
            for (uint32_t v = 0u; v < 8u; v++)
            {
                dr[v] = ar[v];
                di[v] = 0.0f;
            }
        }
    }

    /* Stage 1 (len=2, h=1, tw=1+0i) */
    for (uint32_t i = 0u; i < n; i += 2u)
    {
        float *r0 = &buf_re[i * 8u];
        float *i0 = &buf_im[i * 8u];
        float *r1 = &buf_re[(i + 1u) * 8u];
        float *i1 = &buf_im[(i + 1u) * 8u];
#pragma omp simd
        for (uint32_t v = 0u; v < 8u; v++)
        {
            float ur = r0[v], ui = i0[v];
            float vr = r1[v], vi = i1[v];
            r0[v] = ur + vr;
            i0[v] = ui + vi;
            r1[v] = ur - vr;
            i1[v] = ui - vi;
        }
    }

    /* Remaining stages len = 4 .. n: 100% full 8-wide SIMD on every stage! */
    for (uint32_t len = 4u; len <= n; len <<= 1u)
    {
        const uint32_t             h   = len >> 1u;
        const float *MILK_RESTRICT wrp = &tw_re[h];
        const float *MILK_RESTRICT wip = &tw_im[h];
        for (uint32_t i = 0u; i < n; i += len)
        {
            for (uint32_t k = 0u; k < h; k++)
            {
                float  wr = wrp[k];
                float  wi = wip[k];
                float *r0 = &buf_re[(i + k) * 8u];
                float *i0 = &buf_im[(i + k) * 8u];
                float *r1 = &buf_re[(i + k + h) * 8u];
                float *i1 = &buf_im[(i + k + h) * 8u];
#pragma omp simd
                for (uint32_t v = 0u; v < 8u; v++)
                {
                    float ur = r0[v], ui = i0[v];
                    float tr = r1[v], ti = i1[v];
                    float vr = tr * wr - ti * wi;
                    float vi = tr * wi + ti * wr;
                    r0[v]    = ur + vr;
                    i0[v]    = ui + vi;
                    r1[v]    = ur - vr;
                    i1[v]    = ui - vi;
                }
            }
        }
    }

    /* Unpack two one-sided real spectra across all 8 lanes */
    const uint32_t nh   = n >> 1u;
    const uint32_t nh8  = nh * 8u;
    if (LIKELY(b != NULL && B_re != NULL && B_im != NULL))
    {
#pragma omp simd
        for (uint32_t v = 0u; v < 8u; v++)
        {
            A_re[v]       = buf_re[v];
            A_im[v]       = 0.0f;
            B_re[v]       = buf_im[v];
            B_im[v]       = 0.0f;
            A_re[nh8 + v] = buf_re[nh8 + v];
            A_im[nh8 + v] = 0.0f;
            B_re[nh8 + v] = buf_im[nh8 + v];
            B_im[nh8 + v] = 0.0f;
        }
        for (uint32_t k = 1u; k < nh; k++)
        {
            uint32_t     k8  = k * 8u;
            uint32_t     nk8 = (n - k) * 8u;
            const float *zr  = &buf_re[k8];
            const float *zi  = &buf_im[k8];
            const float *mr  = &buf_re[nk8];
            const float *mi  = &buf_im[nk8];
            float       *ar  = &A_re[k8];
            float       *ai  = &A_im[k8];
            float       *br  = &B_re[k8];
            float       *bi  = &B_im[k8];
#pragma omp simd
            for (uint32_t v = 0u; v < 8u; v++)
            {
                ar[v] = 0.5f * (zr[v] + mr[v]);
                ai[v] = 0.5f * (zi[v] - mi[v]);
                br[v] = 0.5f * (zi[v] + mi[v]);
                bi[v] = 0.5f * (mr[v] - zr[v]);
            }
        }
    }
    else
    {
#pragma omp simd
        for (uint32_t v = 0u; v < 8u; v++)
        {
            A_re[v]       = buf_re[v];
            A_im[v]       = 0.0f;
            A_re[nh8 + v] = buf_re[nh8 + v];
            A_im[nh8 + v] = 0.0f;
        }
        for (uint32_t k = 1u; k < nh; k++)
        {
            uint32_t     k8 = k * 8u;
            const float *zr = &buf_re[k8];
            const float *zi = &buf_im[k8];
            float       *ar = &A_re[k8];
            float       *ai = &A_im[k8];
#pragma omp simd
            for (uint32_t v = 0u; v < 8u; v++)
            {
                ar[v] = zr[v];
                ai[v] = zi[v];
            }
        }
    }
}

/* ================================================================
 * 3.  MEDIAN HELPERS
 * ============================================================= */

static int mbudget_cmp_f64(const void *a, const void *b)
{
    double da = *(const double *) a;
    double db = *(const double *) b;
    return (da > db) - (da < db);
}

float mbudget_median_f64(double *vals, uint32_t n)
{
    if (n == 0u)
    {
        return 0.0f;
    }
    qsort(vals, n, sizeof(double), mbudget_cmp_f64);
    if ((n & 1u) != 0u)
    {
        return (float) vals[n >> 1u];
    }
    return (float) (0.5 * (vals[(n >> 1u) - 1u] + vals[n >> 1u]));
}

float mbudget_median_f32(const float *src, uint32_t n, double *scratch)
{
    uint32_t cnt = 0u;
    for (uint32_t i = 0u; i < n; i++)
    {
        float v = src[i];
        if (isfinite(v))
        {
            scratch[cnt++] = (double) v;
        }
    }
    return mbudget_median_f64(scratch, cnt);
}

/* ================================================================
 * 4.  2-BAND PARSEVAL FREQUENCY GEOMETRY & PLANT RESPONSE
 * ============================================================= */

MILK_COLD int mbudget_geom_init(MBUDGET_GEOM *g, const MBUDGET_CFG *cfg, uint32_t nbmode)
{
    memset(g, 0, sizeof(*g));
    double   fs   = (cfg->fs_hz > 10.0) ? cfg->fs_hz : 1000.0;
    uint32_t nseg = (cfg->nseg_hi >= 32u && cfg->nseg_hi <= MBUDGET_MAX_NSEG) ? cfg->nseg_hi : 256u;
    uint32_t dec  = (cfg->decim >= 2u && cfg->decim <= 64u) ? cfg->decim : 16u;
    uint32_t ldec = (cfg->l_dec >= 16u && cfg->l_dec <= MBUDGET_MAX_LDEC) ? cfg->l_dec : 128u;
    /* Round nseg and ldec to powers of 2 */
    uint32_t p2 = 32u;
    while ((p2 << 1u) <= nseg) p2 <<= 1u;
    nseg = p2;
    p2   = 16u;
    while ((p2 << 1u) <= ldec) p2 <<= 1u;
    ldec = p2;

    g->fs_hz   = fs;
    g->nseg_hi = nseg;
    g->nf_hi   = nseg / 2u + 1u;
    g->df_hi   = fs / (double) nseg;
    g->decim   = dec;
    g->l_dec   = ldec;
    g->fs_dec  = fs / (double) dec;
    g->df_lo   = g->fs_dec / (double) ldec;

    double f_split = 0.35 * g->fs_dec;
    if (f_split > 4.0 * g->df_hi)
    {
        f_split = 4.0 * g->df_hi;
    }
    uint32_t k_hs = (uint32_t) floor(f_split / g->df_hi + 0.5);
    if (k_hs < 2u)
    {
        k_hs = 2u;
    }
    double   f_lo_cut = ((double) k_hs - 0.5) * g->df_hi;
    uint32_t k_le     = (uint32_t) floor(f_lo_cut / g->df_lo) + 1u;
    if (k_le < 2u) k_le = 2u;
    if (k_le > ldec / 2u) k_le = ldec / 2u;

    g->k_hi_start = k_hs;
    g->k_lo_end   = k_le;
    g->n_hi_keep  = g->nf_hi - k_hs;
    g->nf_comb    = k_le + g->n_hi_keep;
    if (g->nf_comb > MBUDGET_MAX_NF)
    {
        return -1;
    }
    g->nf_pad = (g->nf_comb + 15u) & ~15u;

    double f_lo_top = ((double) k_le - 0.5) * g->df_lo;
    double sw0      = (((double) k_hs + 0.5) * g->df_hi - f_lo_top) / g->df_hi;
    if (sw0 < 0.05) sw0 = 0.05;
    g->splice_w0 = sw0;

    g->f_comb    = (float *) mbudget_alloc_aligned(sizeof(float) * g->nf_pad);
    g->w_comb    = (float *) mbudget_alloc_aligned(sizeof(float) * g->nf_pad);
    g->bw_comb   = (float *) mbudget_alloc_aligned(sizeof(float) * g->nf_pad);
    g->bw_frac   = (float *) mbudget_alloc_aligned(sizeof(float) * g->nf_pad);
    g->z1_re     = (float *) mbudget_alloc_aligned(sizeof(float) * g->nf_pad);
    g->z1_im     = (float *) mbudget_alloc_aligned(sizeof(float) * g->nf_pad);
    g->hann_hi   = (float *) mbudget_alloc_aligned(sizeof(float) * nseg);
    g->hann_dec  = (float *) mbudget_alloc_aligned(sizeof(float) * ldec);
    g->sinc2_inv = (float *) mbudget_alloc_aligned(sizeof(float) * k_le);
    g->h_re      = (float *) mbudget_alloc_aligned(sizeof(float) * (size_t) nbmode * g->nf_pad);
    g->h_im      = (float *) mbudget_alloc_aligned(sizeof(float) * (size_t) nbmode * g->nf_pad);
    if (!g->f_comb || !g->w_comb || !g->bw_comb || !g->bw_frac || !g->z1_re || !g->z1_im ||
        !g->hann_hi || !g->hann_dec || !g->sinc2_inv || !g->h_re || !g->h_im)
    {
        mbudget_geom_free(g);
        return -1;
    }

    double bw_sum = 0.0;
    for (uint32_t k = 0u; k < k_le; k++)
    {
        double fk       = (double) k * g->df_lo;
        double wk       = 2.0 * M_PI * fk / fs;
        double bwk      = (k == 0u) ? (0.5 * g->df_lo) : g->df_lo;
        g->f_comb[k]    = (float) fk;
        g->w_comb[k]    = (float) wk;
        g->bw_comb[k]   = (float) bwk;
        g->z1_re[k]     = (float) cos(wk);
        g->z1_im[k]     = (float) (-sin(wk));
        bw_sum         += bwk;
        double x        = M_PI * fk / g->fs_dec;
        double sx       = (x > 1.0e-8) ? (sin(x) / x) : 1.0;
        g->sinc2_inv[k] = (float) (1.0 / (sx * sx));
    }
    for (uint32_t j = 0u; j < g->n_hi_keep; j++)
    {
        uint32_t k    = k_le + j;
        double   fk   = (double) (k_hs + j) * g->df_hi;
        double   wk   = 2.0 * M_PI * fk / fs;
        double   bwk  = g->df_hi;
        if (j == 0u) bwk *= sw0;
        else if (j + 1u == g->n_hi_keep) bwk *= 0.5;
        g->f_comb[k]  = (float) fk;
        g->w_comb[k]  = (float) wk;
        g->bw_comb[k] = (float) bwk;
        g->z1_re[k]   = (float) cos(wk);
        g->z1_im[k]   = (float) (-sin(wk));
        bw_sum       += bwk;
    }
    double inv_bw = (bw_sum > 1.0e-12) ? (1.0 / bw_sum) : 1.0;
    for (uint32_t k = 0u; k < g->nf_comb; k++)
    {
        g->bw_frac[k] = (float) ((double) g->bw_comb[k] * inv_bw);
    }

    double s2 = 0.0;
    for (uint32_t i = 0u; i < nseg; i++)
    {
        double w      = 0.5 * (1.0 - cos(2.0 * M_PI * (double) i / (double) nseg));
        g->hann_hi[i] = (float) w;
        s2           += w * w;
    }
    g->hann_hi_s2 = s2;

    s2 = 0.0;
    for (uint32_t i = 0u; i < ldec; i++)
    {
        double w       = 0.5 * (1.0 - cos(2.0 * M_PI * (double) i / (double) ldec));
        g->hann_dec[i] = (float) w;
        s2            += w * w;
    }
    g->hann_dec_s2 = s2;

    /* HF white-noise floor range [hf_lo_frac, hf_hi_frac] * fs on raw high-f grid */
    double fl = (cfg->hf_lo_frac > 0.10f && cfg->hf_lo_frac < 0.48f) ? (double) cfg->hf_lo_frac
                                                                     : 0.32;
    double fh = (cfg->hf_hi_frac > fl && cfg->hf_hi_frac <= 0.50f) ? (double) cfg->hf_hi_frac
                                                                   : 0.46;
    uint32_t kh0 = (uint32_t) ceil((fl * fs) / g->df_hi);
    uint32_t kh1 = (uint32_t) floor((fh * fs) / g->df_hi);
    if (kh0 < 1u) kh0 = 1u;
    if (kh1 >= g->nf_hi - 1u) kh1 = g->nf_hi - 2u;
    if (kh1 < kh0) kh1 = kh0;
    g->k_hf0      = kh0;
    g->k_hf1      = kh1;
    g->hf_bw_frac = (double) (kh1 - kh0 + 1u) * g->df_hi / (0.5 * fs);

    if (mbudget_fft_plan_init(&g->plan_hi, nseg) != 0)
    {
        mbudget_geom_free(g);
        return -1;
    }
    for (uint32_t pi = 0u; pi < 6u; pi++)
    {
        uint32_t dn = 16u << pi;
        if (dn <= ldec)
        {
            if (mbudget_fft_plan_init(&g->plan_dec[pi], dn) != 0)
            {
                mbudget_geom_free(g);
                return -1;
            }
        }
    }

    g->cached_lat_fr = -1.0f;
    return 0;
}

MILK_COLD void mbudget_geom_free(MBUDGET_GEOM *g)
{
    if (g == NULL)
    {
        return;
    }
    mbudget_free_aligned(g->f_comb);
    mbudget_free_aligned(g->w_comb);
    mbudget_free_aligned(g->bw_comb);
    mbudget_free_aligned(g->bw_frac);
    mbudget_free_aligned(g->z1_re);
    mbudget_free_aligned(g->z1_im);
    mbudget_free_aligned(g->hann_hi);
    mbudget_free_aligned(g->hann_dec);
    mbudget_free_aligned(g->sinc2_inv);
    mbudget_free_aligned(g->h_re);
    mbudget_free_aligned(g->h_im);
    mbudget_fft_plan_free(&g->plan_hi);
    for (uint32_t pi = 0u; pi < 6u; pi++)
    {
        mbudget_fft_plan_free(&g->plan_dec[pi]);
    }
    memset(g, 0, sizeof(*g));
}

static void eval_plant_1d(const float *h_taps,
                          uint32_t     ntaps,
                          double       lat_fr,
                          const float *w_comb,
                          uint32_t     nf,
                          float       *hr,
                          float       *hi)
{
    if (h_taps != NULL && ntaps >= 2u)
    {
        for (uint32_t k = 0u; k < nf; k++)
        {
            double w  = (double) w_comb[k];
            double re = 0.0;
            double im = 0.0;
            for (uint32_t l = 1u; l < ntaps; l++)
            {
                double hl = (double) h_taps[l];
                if (fabs(hl) < 1.0e-12) continue;
                double ang = w * (double) l;
                re        += hl * cos(ang);
                im        -= hl * sin(ang);
            }
            hr[k] = (float) re;
            hi[k] = (float) im;
        }
        return;
    }
    double lat = (lat_fr < 1.0) ? 1.0 : ((lat_fr > 24.0) ? 24.0 : lat_fr);
    int    di  = (int) floor(lat);
    double df  = lat - (double) di;
    double w0  = 1.0 - df;
    for (uint32_t k = 0u; k < nf; k++)
    {
        double w  = (double) w_comb[k];
        double a0 = w * (double) di;
        double a1 = w * (double) (di + 1);
        hr[k]     = (float) (w0 * cos(a0) + df * cos(a1));
        hi[k]     = (float) (-(w0 * sin(a0) + df * sin(a1)));
    }
}

MILK_COLD void mbudget_geom_update_plant(MBUDGET_GEOM *g, const MBUDGET_KERN *kern, float lat_fr)
{
    const uint32_t nf = g->nf_comb;
    if (kern != NULL && kern->mode == 2u && kern->nmode > 0u && kern->h_diag != NULL)
    {
        g->plant_per_mode = 1;
        float ht[MBUDGET_MAX_TAPS];
        for (uint32_t m = 0u; m < kern->nmode; m++)
        {
            for (uint32_t l = 0u; l < kern->ntaps && l < MBUDGET_MAX_TAPS; l++)
            {
                ht[l] = kern->h_diag[(size_t) l * kern->nmode + m];
            }
            eval_plant_1d(ht, kern->ntaps, (double) lat_fr, g->w_comb, nf,
                          &g->h_re[(size_t) m * g->nf_pad], &g->h_im[(size_t) m * g->nf_pad]);
        }
    }
    else
    {
        g->plant_per_mode = 0;
        const float *ht   = (kern != NULL && kern->mode == 1u) ? kern->h_diag : NULL;
        uint32_t     nt   = (kern != NULL && kern->mode == 1u) ? kern->ntaps : 0u;
        eval_plant_1d(ht, nt, (double) lat_fr, g->w_comb, nf, g->h_re, g->h_im);
    }
    g->cached_lat_fr = lat_fr;
}

MILK_COLD void mbudget_kern_free(MBUDGET_KERN *k)
{
    if (k == NULL)
    {
        return;
    }
    free(k->h_diag);
    memset(k, 0, sizeof(*k));
}

MILK_COLD int mbudget_load_kernel_fits(MBUDGET_KERN *k, uint32_t nbmode, const char *raw_path)
{
    mbudget_kern_free(k);
    if (raw_path == NULL || raw_path[0] == '\0' || strcmp(raw_path, "none") == 0)
    {
        return 0;
    }
#ifdef USE_CFITSIO
    const char *path   = (raw_path[0] == '!') ? (raw_path + 1) : raw_path;
    fitsfile   *fptr   = NULL;
    int         status = 0;
    if (fits_open_file(&fptr, path, READONLY, &status) != 0)
    {
        return -1;
    }
    int  naxis    = 0;
    long naxes[3] = { 1, 1, 1 };
    fits_get_img_dim(fptr, &naxis, &status);
    if (status != 0 || (naxis != 2 && naxis != 3))
    {
        fits_close_file(fptr, &status);
        return -1;
    }
    fits_get_img_size(fptr, naxis, naxes, &status);
    if (status != 0)
    {
        fits_close_file(fptr, &status);
        return -1;
    }
    LONGLONG nelem = (LONGLONG) naxes[0] * (LONGLONG) naxes[1] *
                     ((naxis == 3) ? (LONGLONG) naxes[2] : 1LL);
    float *raw = (float *) malloc(sizeof(float) * (size_t) nelem);
    if (raw == NULL)
    {
        fits_close_file(fptr, &status);
        return -1;
    }
    int anynul = 0;
    fits_read_img(fptr, TFLOAT, 1, nelem, NULL, raw, &anynul, &status);
    fits_close_file(fptr, &status);
    if (status != 0)
    {
        free(raw);
        return -1;
    }
    uint32_t f_nin = (uint32_t) naxes[0];
    uint32_t f_L   = (naxis == 2) ? (uint32_t) naxes[1] : (uint32_t) naxes[2];
    if (f_nin == 0u || f_L < 2u || f_L > MBUDGET_MAX_TAPS ||
        (naxis == 3 && (uint32_t) naxes[1] != f_nin))
    {
        free(raw);
        return -1;
    }
    if (f_nin == 1u)
    {
        k->h_diag = (float *) calloc(f_L, sizeof(float));
        if (!k->h_diag)
        {
            free(raw);
            return -1;
        }
        for (uint32_t l = 0u; l < f_L; l++) k->h_diag[l] = raw[l];
        k->mode  = 1u;
        k->ntaps = f_L;
        k->nmode = 1u;
    }
    else
    {
        uint32_t n_dyn = (f_nin < nbmode) ? f_nin : nbmode;
        k->h_diag      = (float *) calloc((size_t) f_L * n_dyn, sizeof(float));
        if (!k->h_diag)
        {
            free(raw);
            return -1;
        }
        for (uint32_t l = 0u; l < f_L; l++)
        {
            for (uint32_t m = 0u; m < n_dyn; m++)
            {
                k->h_diag[(size_t) l * n_dyn + m] =
                    (naxis == 2) ? raw[(size_t) l * f_nin + m]
                                 : raw[((size_t) l * f_nin + m) * f_nin + m];
            }
        }
        k->mode  = 2u;
        k->ntaps = f_L;
        k->nmode = n_dyn;
    }
    free(raw);
    return 0;
#else
    (void) nbmode;
    return -1;
#endif
}

/* ================================================================
 * 5.  EXACT PUPIL-WEIGHTED DM STENCIL PHYSICAL MODE SCALING [nm/unit]
 * ============================================================= */

MILK_COLD void mbudget_compute_dm_scale_nm(const float *cm_modes,
                                           uint32_t     nbmode,
                                           uint32_t     nx,
                                           uint32_t     ny,
                                           const float *pup,
                                           uint32_t     nwf,
                                           float        dm_diam,
                                           float        if_coupling,
                                           float       *scale_nm_out)
{
    const size_t dm_npix = (size_t) nx * (size_t) ny;
    if (cm_modes == NULL || dm_npix == 0u || nbmode == 0u)
    {
        for (uint32_t m = 0u; m < nbmode; m++)
        {
            scale_nm_out[m] = 1.0f;
        }
        return;
    }

    /* Fast path with exact 4x4 Gaussian DM stencil matching cacaosim_dm_engine.c / tlm_loaders.py */
    if (pup != NULL && nwf >= 16u)
    {
        const size_t np_tot = (size_t) nwf * (size_t) nwf;
        uint32_t    *act_px = (uint32_t *) malloc(sizeof(uint32_t) * np_tot);
        double      *w_act  = (double *) malloc(sizeof(double) * np_tot);
        uint32_t     n_act  = 0u;
        double       w_sum  = 0.0;
        if (act_px && w_act)
        {
            for (size_t p = 0u; p < np_tot; p++)
            {
                if (pup[p] > 0.5f)
                {
                    double wp      = (double) pup[p] * (double) pup[p];
                    act_px[n_act]  = (uint32_t) p;
                    w_act[n_act]   = wp;
                    w_sum         += wp;
                    n_act++;
                }
            }
        }
        if (n_act > 0u && w_sum > 1.0e-12)
        {
            for (uint32_t i = 0u; i < n_act; i++)
            {
                w_act[i] /= w_sum;
            }
            double d_diam = (dm_diam > 0.1f && dm_diam <= 2.0f) ? (double) dm_diam : 0.9375;
            double ifc    = (if_coupling > 1.0e-4f && if_coupling < 0.99f) ? (double) if_coupling
                                                                           : 0.15;
            double alpha  = -log(ifc);
            double pitch  = d_diam / (double) ((nx > ny) ? nx : ny);
            double half_x = 0.5 * (double) (nx - 1u);
            double half_y = 0.5 * (double) (ny - 1u);

            uint32_t *st_idx = (uint32_t *) malloc(sizeof(uint32_t) * (size_t) n_act * 16u);
            float    *st_w   = (float *) malloc(sizeof(float) * (size_t) n_act * 16u);
            if (st_idx && st_w)
            {
                for (uint32_t i = 0u; i < n_act; i++)
                {
                    uint32_t px = act_px[i] % nwf;
                    uint32_t py = act_px[i] / nwf;
                    double   ux = ((double) px + 0.5) / (double) nwf - 0.5;
                    double   uy = ((double) py + 0.5) / (double) nwf - 0.5;
                    double   fx = ux / pitch + half_x;
                    double   fy = uy / pitch + half_y;
                    int      ax0 = (int) floor(fx) - 1;
                    int      ay0 = (int) floor(fy) - 1;

                    double lat_sum = 0.0;
                    double tmp_w[16];
                    for (int dy = 0; dy < 4; dy++)
                    {
                        double ry = fy - (double) (ay0 + dy);
                        for (int dx = 0; dx < 4; dx++)
                        {
                            double rx         = fx - (double) (ax0 + dx);
                            double gw         = exp(-alpha * (rx * rx + ry * ry));
                            tmp_w[dy * 4 + dx] = gw;
                            lat_sum           += gw;
                        }
                    }
                    double w_sc = (lat_sum > 1.0e-8) ? (2.0 / lat_sum) : 2.0;
                    for (int dy = 0; dy < 4; dy++)
                    {
                        int ay = ay0 + dy;
                        for (int dx = 0; dx < 4; dx++)
                        {
                            int    ax  = ax0 + dx;
                            size_t off = (size_t) i * 16u + (size_t) (dy * 4 + dx);
                            if (ax >= 0 && ax < (int) nx && ay >= 0 && ay < (int) ny)
                            {
                                st_idx[off] = (uint32_t) ay * nx + (uint32_t) ax;
                                st_w[off]   = (float) (w_sc * tmp_w[dy * 4 + dx]);
                            }
                            else
                            {
                                st_idx[off] = 0u;
                                st_w[off]   = 0.0f;
                            }
                        }
                    }
                }

#pragma omp parallel for schedule(static)
                for (uint32_t m = 0u; m < nbmode; m++)
                {
                    const float *cm_m = &cm_modes[(size_t) m * dm_npix];
                    double       mean = 0.0;
                    double       ms   = 0.0;
                    for (uint32_t i = 0u; i < n_act; i++)
                    {
                        const uint32_t *idx = &st_idx[(size_t) i * 16u];
                        const float    *sw  = &st_w[(size_t) i * 16u];
                        float           v   = 0.0f;
                        for (uint32_t t = 0u; t < 16u; t++)
                        {
                            v += cm_m[idx[t]] * sw[t];
                        }
                        double wi = w_act[i];
                        mean     += wi * (double) v;
                        ms       += wi * (double) v * (double) v;
                    }
                    double var      = ms - mean * mean;
                    scale_nm_out[m] = (var > 1.0e-18) ? (float) (1000.0 * sqrt(var)) : 1000.0f;
                }
                free(st_idx);
                free(st_w);
                free(act_px);
                free(w_act);
                return;
            }
            free(st_idx);
            free(st_w);
        }
        free(act_px);
        free(w_act);
    }

    /* Fallback without pupil mask: active-actuator RMS * 2000 nm/um (reflection factor 2) */
    uint8_t *act   = (uint8_t *) calloc(dm_npix, sizeof(uint8_t));
    uint32_t n_act = 0u;
    if (act != NULL)
    {
        for (uint32_t m = 0u; m < nbmode; m++)
        {
            const float *cm_m = &cm_modes[(size_t) m * dm_npix];
            for (size_t p = 0u; p < dm_npix; p++)
            {
                if (fabsf(cm_m[p]) > 1.0e-6f)
                {
                    act[p] = 1u;
                }
            }
        }
        for (size_t p = 0u; p < dm_npix; p++)
        {
            n_act += act[p];
        }
    }
    double inv_n = (n_act > 0u) ? (1.0 / (double) n_act) : (1.0 / (double) dm_npix);
    for (uint32_t m = 0u; m < nbmode; m++)
    {
        const float *cm_m = &cm_modes[(size_t) m * dm_npix];
        double       s2   = 0.0;
        for (size_t p = 0u; p < dm_npix; p++)
        {
            if (act == NULL || act[p])
            {
                double v = (double) cm_m[p];
                s2      += v * v;
            }
        }
        double rms      = sqrt(s2 * inv_n);
        scale_nm_out[m] = (rms > 1.0e-9) ? (float) (2000.0 * rms) : 2000.0f;
    }
    free(act);
}

MILK_COLD float mbudget_compute_n_det_lit(const float *wfsref, const float *wfsmask, size_t npix)
{
    if (wfsref == NULL || npix == 0u)
    {
        return 1.0f;
    }
    double s1  = 0.0;
    double cnt = 0.0;
    for (size_t i = 0u; i < npix; i++)
    {
        if (wfsmask != NULL && wfsmask[i] <= 0.5f)
        {
            continue;
        }
        double v = (double) wfsref[i];
        if (v > 0.0)
        {
            s1 += v;
        }
        cnt += 1.0;
    }
    if (s1 <= 1.0e-12)
    {
        return (cnt > 1.0) ? (float) cnt : 1.0f;
    }
    double inv_s1 = 1.0 / s1;
    double s2     = 0.0;
    for (size_t i = 0u; i < npix; i++)
    {
        if (wfsmask != NULL && wfsmask[i] <= 0.5f)
        {
            continue;
        }
        double v = (double) wfsref[i];
        if (v > 0.0)
        {
            double vn = v * inv_s1;
            s2       += vn * vn;
        }
    }
    return (s2 > 1.0e-12) ? (float) (1.0 / s2) : ((cnt > 1.0) ? (float) cnt : 1.0f);
}

/* ================================================================
 * 6.  CFITSIO FLOAT32 HELPERS (SHARED BY LIVE FPS & REPLAY CLI)
 * ============================================================= */

MILK_COLD float *mbudget_load_fits_f32(const char *raw_path, int *naxis_out, long naxes_out[4])
{
    if (naxis_out != NULL) *naxis_out = 0;
    if (naxes_out != NULL)
    {
        naxes_out[0] = naxes_out[1] = naxes_out[2] = naxes_out[3] = 1;
    }
    if (raw_path == NULL || raw_path[0] == '\0' || strcmp(raw_path, "none") == 0)
    {
        return NULL;
    }
#ifdef USE_CFITSIO
    const char *path   = (raw_path[0] == '!') ? (raw_path + 1) : raw_path;
    fitsfile   *fptr   = NULL;
    int         status = 0;
    if (fits_open_file(&fptr, path, READONLY, &status) != 0)
    {
        return NULL;
    }
    int  naxis    = 0;
    long naxes[4] = { 1, 1, 1, 1 };
    fits_get_img_dim(fptr, &naxis, &status);
    if (status != 0 || naxis < 1 || naxis > 4)
    {
        fits_close_file(fptr, &status);
        return NULL;
    }
    fits_get_img_size(fptr, naxis, naxes, &status);
    if (status != 0)
    {
        fits_close_file(fptr, &status);
        return NULL;
    }
    LONGLONG nelem = 1;
    for (int d = 0; d < naxis; d++)
    {
        nelem *= (LONGLONG) naxes[d];
    }
    if (nelem <= 0)
    {
        fits_close_file(fptr, &status);
        return NULL;
    }
    float *buf = (float *) malloc(sizeof(float) * (size_t) nelem);
    if (buf == NULL)
    {
        fits_close_file(fptr, &status);
        return NULL;
    }
    int anynul = 0;
    fits_read_img(fptr, TFLOAT, 1, nelem, NULL, buf, &anynul, &status);
    fits_close_file(fptr, &status);
    if (status != 0)
    {
        free(buf);
        return NULL;
    }
    if (naxis_out != NULL) *naxis_out = naxis;
    if (naxes_out != NULL)
    {
        for (int d = 0; d < 4; d++) naxes_out[d] = naxes[d];
    }
    return buf;
#else
    return NULL;
#endif
}

MILK_COLD int mbudget_write_fits_2d_f32(const char *path,
                                        const float *data,
                                        uint32_t    nx,
                                        uint32_t    ny)
{
    if (path == NULL || path[0] == '\0' || data == NULL || nx == 0u || ny == 0u)
    {
        return -1;
    }
#ifdef USE_CFITSIO
    char fullpath[1024];
    if (path[0] == '!')
    {
        snprintf(fullpath, sizeof(fullpath), "%s", path);
    }
    else
    {
        snprintf(fullpath, sizeof(fullpath), "!%s", path);
    }
    fitsfile *fptr   = NULL;
    int       status = 0;
    long      naxes[2] = { (long) nx, (long) ny };
    fits_create_file(&fptr, fullpath, &status);
    fits_create_img(fptr, FLOAT_IMG, 2, naxes, &status);
    fits_write_img(fptr, TFLOAT, 1, (LONGLONG) nx * (LONGLONG) ny, (void *) data, &status);
    fits_close_file(fptr, &status);
    return (status == 0) ? 0 : -1;
#else
    return -1;
#endif
}

MILK_COLD int mbudget_write_fits_3d_f32(const char *path,
                                        const float *data,
                                        uint32_t    nx,
                                        uint32_t    ny,
                                        uint32_t    nz)
{
    if (path == NULL || path[0] == '\0' || data == NULL || nx == 0u || ny == 0u || nz == 0u)
    {
        return -1;
    }
#ifdef USE_CFITSIO
    char fullpath[1024];
    if (path[0] == '!')
    {
        snprintf(fullpath, sizeof(fullpath), "%s", path);
    }
    else
    {
        snprintf(fullpath, sizeof(fullpath), "!%s", path);
    }
    fitsfile *fptr     = NULL;
    int       status   = 0;
    long      naxes[3] = { (long) nx, (long) ny, (long) nz };
    fits_create_file(&fptr, fullpath, &status);
    fits_create_img(fptr, FLOAT_IMG, 3, naxes, &status);
    fits_write_img(fptr, TFLOAT, 1, (LONGLONG) nx * (LONGLONG) ny * (LONGLONG) nz, (void *) data,
                   &status);
    fits_close_file(fptr, &status);
    return (status == 0) ? 0 : -1;
#else
    return -1;
#endif
}
