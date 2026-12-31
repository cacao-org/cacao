// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

#ifndef _GNU_SOURCE
#    define _GNU_SOURCE
#endif

/**
 * @file    pywfs_fft_rnull.c
 * @brief   Null-space spectral regularizer (R_null = B^T B), faint modal floor and R_null GN-CG solver
 */

#include "pywfs_fft_internal.h"

int pywfs_ctx_init_rnull(
    pywfs_fft_ctx_t *ctx,
    const float     *b_raw,       /* [n_null * n_pup] row-major (NULL for Q-factorized R_null) */
    int              n_null,
    const float     *q_raw,       /* [n_mode * n_pup] row-major (required if b_raw == NULL) */
    const float     *rdiag_raw,   /* [n_pup] exact diag(N_perp L N_perp) */
    const float     *mfish_q_raw, /* [n_mode] unit-flux diag(H_Q) (optional) */
    const float     *mnvar_q_raw, /* [n_mode] unit-flux diag(H_Q^-1) (optional) */
    const float     *mnvar_m_raw, /* [n_mode] unit-flux output DM-mode noise var (optional) */
    int              nthreads)
{
    const int have_b = (b_raw != NULL && n_null > 0) ? 1 : 0;
    const int have_q = (q_raw != NULL && ctx != NULL && ctx->n_mode > 0) ? 1 : 0;
    if (ctx == NULL || rdiag_raw == NULL || ctx->fine.n_pup <= 0 || (!have_b && !have_q))
    {
        return -1;
    }
    pywfs_rnull_t *rn = &ctx->rnull;
    memset(rn, 0, sizeof(*rn));

    const int np  = ctx->fine.n_pup;
    const int npp = ctx->fine.n_pup_pad; /* multiple of 32 */
    const int nm  = ctx->n_mode;
    const int nmp = (nm + 31) & ~31;
    const int nk  = have_b ? n_null : 0;
    const int nkp = have_b ? ((nk + 31) & ~31) : 0;

    rn->use_q_rnull = have_b ? 0 : 1;
    rn->n_pup       = np;
    rn->n_pup_pad   = npp;
    rn->n_mode      = nm;
    rn->n_mode_pad  = nmp;
    rn->n_null      = nk;
    rn->n_null_pad  = nkp;

    if (have_b)
    {
        rn->B_f32 = (float *) pywfs_aligned_calloc((size_t) nk * (size_t) npp, sizeof(float));
    }
    rn->rnull_diag = (float *) pywfs_aligned_calloc((size_t) npp, sizeof(float));
    rn->mode_fish_q = (float *) pywfs_aligned_calloc((size_t) (nmp > 0 ? nmp : 32), sizeof(float));
    rn->mode_nvar_q = (float *) pywfs_aligned_calloc((size_t) (nmp > 0 ? nmp : 32), sizeof(float));
    rn->mode_nvar_m = (float *) pywfs_aligned_calloc((size_t) (nmp > 0 ? nmp : 32), sizeof(float));
    if ((have_b && !rn->B_f32) || !rn->rnull_diag || !rn->mode_fish_q || !rn->mode_nvar_q ||
        !rn->mode_nvar_m)
    {
        return -1;
    }

    if (have_b)
    {
        for (int k = 0; k < nk; k++)
        {
            memcpy(rn->B_f32 + (size_t) k * (size_t) npp, b_raw + (size_t) k * (size_t) np,
                   (size_t) np * sizeof(float));
        }
    }
    memcpy(rn->rnull_diag, rdiag_raw, (size_t) np * sizeof(float));

    if (have_q)
    {
        rn->Q_f32 = (float *) pywfs_aligned_calloc((size_t) nm * (size_t) npp, sizeof(float));
        if (rn->Q_f32 != NULL)
        {
            for (int m = 0; m < nm; m++)
            {
                memcpy(rn->Q_f32 + (size_t) m * (size_t) npp, q_raw + (size_t) m * (size_t) np,
                       (size_t) np * sizeof(float));
            }
        }
        else if (rn->use_q_rnull)
        {
            return -1;
        }
    }

    double sum_vq = 0.0;
    for (int m = 0; m < nm; m++)
    {
        float fq = (mfish_q_raw != NULL && mfish_q_raw[m] > 1e-12f) ? mfish_q_raw[m] : 1.0f;
        float vq = (mnvar_q_raw != NULL && mnvar_q_raw[m] > 0.0f) ? mnvar_q_raw[m] : (1.0f / fq);
        float vm = (mnvar_m_raw != NULL && mnvar_m_raw[m] > 0.0f) ? mnvar_m_raw[m] : vq;
        rn->mode_fish_q[m] = fq;
        rn->mode_nvar_q[m] = vq;
        rn->mode_nvar_m[m] = vm;
        sum_vq += (double) vq;
    }
    const double os2_d = (double) (ctx->fine.osamp * ctx->fine.osamp);
    rn->sum_nvar_q     = (float) (sum_vq / (double) (np > 0 ? np : 1));
    rn->n_det_lit      = (float) (4.0 * (double) np / os2_d);
    if (ctx->fine.has_i_inc && ctx->fine.i_inc_col != NULL)
    {
        /* Effective lit camera pixels: 1 / sum_{cam}(i_inc^2) (exact participation ratio!) */
        double s2 = 0.0;
        for (int sx = 0; sx < ctx->fine.n_strips; sx++)
        {
            int x0 = sx * 16;
            for (int y = 0; y < ctx->fine.N; y++)
            {
                const float *row =
                    ctx->fine.i_inc_col + ((size_t) sx * (size_t) ctx->fine.N + (size_t) y) * 16u;
                for (int lx = 0; lx < 16 && x0 + lx < ctx->fine.N; lx++)
                {
                    double v = (double) row[lx];
                    s2 += v * v;
                }
            }
        }
        s2 /= os2_d;
        if (s2 > 1e-9)
        {
            rn->n_det_lit = (float) (1.0 / s2);
        }
    }

#if defined(__AVX512F__)
    /* Single-matrix row-scaled FP16 table for L2/L1-tiled 1P-FP16 kernel (8.1e-4 nullity, ~1e-8 sym) */
    if (have_b)
    {
        rn->B_f16 = (uint16_t *) pywfs_aligned_calloc((size_t) nk * (size_t) npp, sizeof(uint16_t));
        rn->B_f16_sc = (float *) pywfs_aligned_calloc((size_t) nkp, sizeof(float));
        if (rn->B_f16 != NULL && rn->B_f16_sc != NULL)
        {
            for (int k = 0; k < nk; k++)
            {
                const float *src = rn->B_f32 + (size_t) k * (size_t) npp;
                uint16_t    *dst = rn->B_f16 + (size_t) k * (size_t) npp;
                float        mx  = 0.0f;
                for (int p = 0; p < np; p++)
                {
                    float a = fabsf(src[p]);
                    if (a > mx) mx = a;
                }
                float  s        = (mx > 1e-12f) ? (mx * (1.0f / 16384.0f)) : 1.0f;
                __m512 vis      = _mm512_set1_ps(1.0f / s);
                rn->B_f16_sc[k] = s;
                for (int c = 0; c < npp; c += 16)
                {
                    __m256i h = _mm512_cvtps_ph(_mm512_mul_ps(_mm512_load_ps(src + c), vis),
                                                _MM_FROUND_TO_NEAREST_INT | _MM_FROUND_NO_EXC);
                    _mm256_store_si256((__m256i *) (dst + c), h);
                }
            }
        }

        /* Optional 2G-FP16 transpose ONLY when multi-CCD (nth>=12) & mid-size grid (140<=N<=192) */
        if (nthreads >= 12 && ctx->fine.N >= 140 && ctx->fine.N <= 192)
        {
            rn->Bt_f16 =
                (uint16_t *) pywfs_aligned_calloc((size_t) np * (size_t) nkp, sizeof(uint16_t));
            rn->Bt_f16_sc = (float *) pywfs_aligned_calloc((size_t) npp, sizeof(float));
            float *tmp    = (float *) pywfs_aligned_calloc((size_t) nkp, sizeof(float));
            if (rn->Bt_f16 != NULL && rn->Bt_f16_sc != NULL && tmp != NULL)
            {
                for (int p = 0; p < np; p++)
                {
                    float mx = 0.0f;
                    for (int k = 0; k < nk; k++)
                    {
                        float v = rn->B_f32[(size_t) k * (size_t) npp + (size_t) p];
                        tmp[k]  = v;
                        float a = fabsf(v);
                        if (a > mx) mx = a;
                    }
                    for (int k = nk; k < nkp; k++) tmp[k] = 0.0f;
                    float  s         = (mx > 1e-12f) ? (mx * (1.0f / 16384.0f)) : 1.0f;
                    __m512 vis       = _mm512_set1_ps(1.0f / s);
                    rn->Bt_f16_sc[p] = s;
                    uint16_t *dst    = rn->Bt_f16 + (size_t) p * (size_t) nkp;
                    for (int c = 0; c < nkp; c += 16)
                    {
                        __m256i h = _mm512_cvtps_ph(_mm512_mul_ps(_mm512_load_ps(tmp + c), vis),
                                                    _MM_FROUND_TO_NEAREST_INT | _MM_FROUND_NO_EXC);
                        _mm256_store_si256((__m256i *) (dst + c), h);
                    }
                }
            }
            free(tmp);
        }
    }

    if (rn->Q_f32 != NULL && nm > 0)
    {
        rn->Q_f16 = (uint16_t *) pywfs_aligned_calloc((size_t) nm * (size_t) npp, sizeof(uint16_t));
        rn->Q_f16_sc = (float *) pywfs_aligned_calloc((size_t) nmp, sizeof(float));
        if (rn->Q_f16 != NULL && rn->Q_f16_sc != NULL)
        {
            for (int m = 0; m < nm; m++)
            {
                const float *src = rn->Q_f32 + (size_t) m * (size_t) npp;
                uint16_t    *dst = rn->Q_f16 + (size_t) m * (size_t) npp;
                float        mx  = 0.0f;
                for (int p = 0; p < np; p++)
                {
                    float a = fabsf(src[p]);
                    if (a > mx) mx = a;
                }
                float  s        = (mx > 1e-12f) ? (mx * (1.0f / 16384.0f)) : 1.0f;
                __m512 vis      = _mm512_set1_ps(1.0f / s);
                rn->Q_f16_sc[m] = s;
                for (int c = 0; c < npp; c += 16)
                {
                    __m256i h = _mm512_cvtps_ph(_mm512_mul_ps(_mm512_load_ps(src + c), vis),
                                                _MM_FROUND_TO_NEAREST_INT | _MM_FROUND_NO_EXC);
                    _mm256_store_si256((__m256i *) (dst + c), h);
                }
            }
        }
    }
#else
    (void) nthreads;
#endif

    rn->v_comp  = (float *) pywfs_aligned_calloc((size_t) npp, sizeof(float));
    rn->w_comp  = (float *) pywfs_aligned_calloc((size_t) npp, sizeof(float));
    rn->u_comp  = (float *) pywfs_aligned_calloc((size_t) npp, sizeof(float));
    rn->t_comp  = (float *) pywfs_aligned_calloc((size_t) npp, sizeof(float));
    rn->y_null  = have_b ? (float *) pywfs_aligned_calloc((size_t) nkp, sizeof(float)) : NULL;
    rn->c_mode  = (float *) pywfs_aligned_calloc((size_t) (nmp > 0 ? nmp : 32), sizeof(float));
    rn->local_w = (float *) pywfs_aligned_calloc((size_t) PYWFS_FFT_MAX_THREADS * (size_t) npp,
                                                 sizeof(float));
    rn->ws_tmp  = (float *) pywfs_aligned_calloc((size_t) npp, sizeof(float));
    rn->phi_ema = (float *) pywfs_aligned_calloc((size_t) npp, sizeof(float));
    rn->lam_mod = (float *) pywfs_aligned_calloc((size_t) (nmp > 0 ? nmp : 32), sizeof(float));
    rn->recgain = (float *) pywfs_aligned_calloc((size_t) (nmp > 0 ? nmp : 32), sizeof(float));
    rn->recvar  = (float *) pywfs_aligned_calloc((size_t) (nmp > 0 ? nmp : 32), sizeof(float));
    for (int m = 0; m < nm; m++)
    {
        rn->recgain[m] = 1.0f;
        rn->recvar[m]  = 0.0f;
    }

    rn->active = 1;
    return 0;
}

void pywfs_ctx_free_rnull(pywfs_fft_ctx_t *ctx)
{
    if (ctx == NULL) return;
    pywfs_rnull_t *rn = &ctx->rnull;
    free(rn->B_f32);
    free(rn->B_f16);
    free(rn->B_f16_sc);
    free(rn->Bt_f16);
    free(rn->Bt_f16_sc);
    free(rn->Q_f32);
    free(rn->Q_f16);
    free(rn->Q_f16_sc);
    free(rn->rnull_diag);
    free(rn->mode_fish_q);
    free(rn->mode_nvar_q);
    free(rn->mode_nvar_m);
    free(rn->v_comp);
    free(rn->w_comp);
    free(rn->u_comp);
    free(rn->t_comp);
    free(rn->y_null);
    free(rn->c_mode);
    free(rn->local_w);
    free(rn->ws_tmp);
    free(rn->phi_ema);
    free(rn->lam_mod);
    free(rn->recgain);
    free(rn->recvar);
    memset(rn, 0, sizeof(*rn));
}

typedef struct
{
    const pywfs_rnull_t *rn;
    const float         *v_in;  /* input vector [n_pup_pad] */
    const float         *w_row; /* NULL -> uniform 1.0 (B_null/Q), non-NULL -> lam_mod (Q_dm) */
    int                  use_q;
} pywfs_rnull_1p_arg_t;

#if defined(__AVX512F__)
/* Single-pass L2/L1-tiled rank-1 fused B^T (W * (B v)) in FP16 + per-row scale:
 *   - Uses ONE matrix (2x less L3/DRAM traffic than 2G, 4x less than 4G)
 *   - Machine-precision CG symmetry (~1e-8) since identical quantized row is used for dot & axpy
 *   - 4-ZMM column-tiled register accumulation holds 64 floats across B_BLK=32 rows */
static void pywfs_rnull_1p_fp16_tiled_task(int tid, int nth, void *varg)
{
    const pywfs_rnull_1p_arg_t *arg = (const pywfs_rnull_1p_arg_t *) varg;
    const pywfs_rnull_t        *rn  = arg->rn;
    const int                   npp = rn->n_pup_pad;
    const int                   nr  = arg->use_q ? rn->n_mode : rn->n_null;
    const uint16_t             *mat = arg->use_q ? rn->Q_f16 : rn->B_f16;
    const float                *sc  = arg->use_q ? rn->Q_f16_sc : rn->B_f16_sc;
    const float                *wr  = arg->w_row;
    const int                   k0  = (tid * nr) / nth;
    const int                   k1  = ((tid + 1) * nr) / nth;
    float                      *lw  = rn->local_w + (size_t) tid * (size_t) npp;
    memset(lw, 0, (size_t) npp * sizeof(float));
    const float *v = arg->v_in;

    enum { B_BLK = 32 };
    float ys[B_BLK];

    for (int kb = k0; kb < k1; kb += B_BLK)
    {
        int ke = kb + B_BLK;
        if (ke > k1) ke = k1;
        int nb = ke - kb;

        /* Phase A: nb dot products with 4-row unrolling (v stays pinned in L1D) */
        int i = 0;
        for (; i + 3 < nb; i += 4)
        {
            int             k  = kb + i;
            const uint16_t *b0 = mat + (size_t) k * (size_t) npp;
            const uint16_t *b1 = b0 + npp;
            const uint16_t *b2 = b1 + npp;
            const uint16_t *b3 = b2 + npp;
            __m512          d0 = _mm512_setzero_ps(), d1 = _mm512_setzero_ps();
            __m512          d2 = _mm512_setzero_ps(), d3 = _mm512_setzero_ps();
            for (int c = 0; c < npp; c += 16)
            {
                __m512 vc = _mm512_load_ps(v + c);
                d0 = _mm512_fmadd_ps(_mm512_cvtph_ps(_mm256_load_si256((const __m256i *) (b0 + c))),
                                     vc, d0);
                d1 = _mm512_fmadd_ps(_mm512_cvtph_ps(_mm256_load_si256((const __m256i *) (b1 + c))),
                                     vc, d1);
                d2 = _mm512_fmadd_ps(_mm512_cvtph_ps(_mm256_load_si256((const __m256i *) (b2 + c))),
                                     vc, d2);
                d3 = _mm512_fmadd_ps(_mm512_cvtph_ps(_mm256_load_si256((const __m256i *) (b3 + c))),
                                     vc, d3);
            }
            float w0  = wr ? wr[k]     : 1.0f;
            float w1  = wr ? wr[k + 1] : 1.0f;
            float w2  = wr ? wr[k + 2] : 1.0f;
            float w3  = wr ? wr[k + 3] : 1.0f;
            ys[i]     = _mm512_reduce_add_ps(d0) * (sc[k]     * sc[k]     * w0);
            ys[i + 1] = _mm512_reduce_add_ps(d1) * (sc[k + 1] * sc[k + 1] * w1);
            ys[i + 2] = _mm512_reduce_add_ps(d2) * (sc[k + 2] * sc[k + 2] * w2);
            ys[i + 3] = _mm512_reduce_add_ps(d3) * (sc[k + 3] * sc[k + 3] * w3);
        }
        for (; i < nb; i++)
        {
            int             k  = kb + i;
            const uint16_t *b0 = mat + (size_t) k * (size_t) npp;
            __m512          d0 = _mm512_setzero_ps();
            for (int c = 0; c < npp; c += 16)
            {
                d0 = _mm512_fmadd_ps(_mm512_cvtph_ps(_mm256_load_si256((const __m256i *) (b0 + c))),
                                     _mm512_load_ps(v + c), d0);
            }
            float w0 = wr ? wr[k] : 1.0f;
            ys[i]    = _mm512_reduce_add_ps(d0) * (sc[k] * sc[k] * w0);
        }

        /* Phase B: 4-ZMM column-tiled register accumulation across all nb rows */
        int c = 0;
        for (; c + 63 < npp; c += 64)
        {
            __m512          w0 = _mm512_load_ps(lw + c);
            __m512          w1 = _mm512_load_ps(lw + c + 16);
            __m512          w2 = _mm512_load_ps(lw + c + 32);
            __m512          w3 = _mm512_load_ps(lw + c + 48);
            const uint16_t *br = mat + (size_t) kb * (size_t) npp + c;
            for (int r = 0; r < nb; r++, br += npp)
            {
                __m512 yr = _mm512_set1_ps(ys[r]);
                w0 = _mm512_fmadd_ps(yr, _mm512_cvtph_ps(_mm256_load_si256((const __m256i *) (br))),
                                     w0);
                w1 = _mm512_fmadd_ps(
                    yr, _mm512_cvtph_ps(_mm256_load_si256((const __m256i *) (br + 16))), w1);
                w2 = _mm512_fmadd_ps(
                    yr, _mm512_cvtph_ps(_mm256_load_si256((const __m256i *) (br + 32))), w2);
                w3 = _mm512_fmadd_ps(
                    yr, _mm512_cvtph_ps(_mm256_load_si256((const __m256i *) (br + 48))), w3);
            }
            _mm512_store_ps(lw + c, w0);
            _mm512_store_ps(lw + c + 16, w1);
            _mm512_store_ps(lw + c + 32, w2);
            _mm512_store_ps(lw + c + 48, w3);
        }
        for (; c < npp; c += 16)
        {
            __m512          w0 = _mm512_load_ps(lw + c);
            const uint16_t *br = mat + (size_t) kb * (size_t) npp + c;
            for (int r = 0; r < nb; r++, br += npp)
            {
                w0 = _mm512_fmadd_ps(_mm512_set1_ps(ys[r]),
                                     _mm512_cvtph_ps(_mm256_load_si256((const __m256i *) br)), w0);
            }
            _mm512_store_ps(lw + c, w0);
        }
    }
}
#endif /* __AVX512F__ */

/* Portable FP32 single-pass tiled kernel (exact symmetry ~1e-8 on all CPUs / gemv_prec==0) */
static void pywfs_rnull_1p_fp32_task(int tid, int nth, void *varg)
{
    const pywfs_rnull_1p_arg_t *arg = (const pywfs_rnull_1p_arg_t *) varg;
    const pywfs_rnull_t        *rn  = arg->rn;
    const int                   npp = rn->n_pup_pad;
    const int                   nr  = arg->use_q ? rn->n_mode : rn->n_null;
    const float                *mat = arg->use_q ? rn->Q_f32 : rn->B_f32;
    const float                *wr  = arg->w_row;
    const int                   k0  = (tid * nr) / nth;
    const int                   k1  = ((tid + 1) * nr) / nth;
    float                      *lw  = rn->local_w + (size_t) tid * (size_t) npp;
    memset(lw, 0, (size_t) npp * sizeof(float));
    const float *v = arg->v_in;

    for (int k = k0; k < k1; k++)
    {
        const float *br  = mat + (size_t) k * (size_t) npp;
        float        w   = wr ? wr[k] : 1.0f;
        if (w == 0.0f) continue;
        float dot = 0.0f;
#if defined(__AVX512F__)
        __m512 vd = _mm512_setzero_ps();
        for (int c = 0; c < npp; c += 16)
        {
            vd = _mm512_fmadd_ps(_mm512_load_ps(br + c), _mm512_load_ps(v + c), vd);
        }
        dot = _mm512_reduce_add_ps(vd) * w;
        __m512 vy = _mm512_set1_ps(dot);
        for (int c = 0; c < npp; c += 16)
        {
            _mm512_store_ps(lw + c, _mm512_fmadd_ps(vy, _mm512_load_ps(br + c), _mm512_load_ps(lw + c)));
        }
#else
        for (int c = 0; c < rn->n_pup; c++) dot += br[c] * v[c];
        dot *= w;
        for (int c = 0; c < rn->n_pup; c++) lw[c] += dot * br[c];
#endif
    }
}

/* Compute rn->w_comp = lam_null * (R_null v) + lam_l2 * v + (lam_mod ? Q^T (lam_mod * (Q v)) : 0)
 * where R_null = B^T B (dense factorized) or R_null = (I - Q^T Q) L (I - Q^T Q) (Q-factorized). */
static void pywfs_rnull_eval_compact(
    pywfs_fft_pool_t        *pool,
    int                      nth,
    int                      gemv_prec,
    const pywfs_fft_level_t *lv,
    const pywfs_rnull_t     *rn,
    float                    lam_null,
    float                    lam_l2,
    const float             *lam_mod)
{
    const int np  = rn->n_pup;
    const int npp = rn->n_pup_pad;
    if (nth < 1) nth = 1;
    if (nth > PYWFS_FFT_MAX_THREADS) nth = PYWFS_FFT_MAX_THREADS;

    if (lam_null > 0.0f && rn->use_q_rnull)
    {
        /* Exact symmetric PSD Q-factorized R_null v = (I - Q^T Q) L (I - Q^T Q) v */
        const int use_f16 =
#if defined(__AVX512F__)
            (gemv_prec >= 1 && rn->Q_f16 != NULL) ? 1 : 0;
#else
            0;
#endif
        /* Step 1: u = (I - Q^T Q) v */
        pywfs_rnull_1p_arg_t a1 = { rn, rn->v_comp, NULL, 1 };
#if defined(__AVX512F__)
        if (use_f16)
        {
            pywfs_pool_run(pool, nth, pywfs_rnull_1p_fp16_tiled_task, &a1);
            for (int c = 0; c < npp; c += 16)
            {
                __m512 s = _mm512_load_ps(rn->local_w + c);
                for (int t = 1; t < nth; t++)
                {
                    s = _mm512_add_ps(
                        s, _mm512_load_ps(rn->local_w + (size_t) t * (size_t) npp + c));
                }
                _mm512_store_ps(rn->u_comp + c, _mm512_sub_ps(_mm512_load_ps(rn->v_comp + c), s));
            }
        }
        else
#endif
        {
            pywfs_pool_run(pool, nth, pywfs_rnull_1p_fp32_task, &a1);
            for (int c = 0; c < np; c++)
            {
                float s = rn->local_w[c];
                for (int t = 1; t < nth; t++)
                {
                    s += rn->local_w[(size_t) t * (size_t) npp + (size_t) c];
                }
                rn->u_comp[c] = rn->v_comp[c] - s;
            }
        }
        for (int p = np; p < npp; p++) rn->u_comp[p] = 0.0f;

        /* Step 2: t = L u (exact same-island symmetric 4-neighbor graph Laplacian) */
        const uint8_t *nc = lv->nbr_cnt;
        const int32_t *ni = lv->nbr_idx;
        const float   *u  = rn->u_comp;
        for (int p = 0; p < np; p++)
        {
            float          up  = u[p];
            int            cnt = nc[p];
            float          acc = 0.0f;
            const int32_t *nb  = ni + (size_t) p * PYWFS_FFT_MAX_NBR;
            for (int k = 0; k < cnt; k++)
            {
                acc += up - u[nb[k]];
            }
            rn->t_comp[p] = acc;
        }
        for (int p = np; p < npp; p++) rn->t_comp[p] = 0.0f;

        /* Step 3: w = lam_null * (I - Q^T Q) t + lam_l2 * v */
        pywfs_rnull_1p_arg_t a2 = { rn, rn->t_comp, NULL, 1 };
#if defined(__AVX512F__)
        if (use_f16)
        {
            pywfs_pool_run(pool, nth, pywfs_rnull_1p_fp16_tiled_task, &a2);
            const __m512 vln = _mm512_set1_ps(lam_null);
            const __m512 vl2 = _mm512_set1_ps(lam_l2);
            for (int c = 0; c < npp; c += 16)
            {
                __m512 s = _mm512_load_ps(rn->local_w + c);
                for (int t = 1; t < nth; t++)
                {
                    s = _mm512_add_ps(
                        s, _mm512_load_ps(rn->local_w + (size_t) t * (size_t) npp + c));
                }
                __m512 nt = _mm512_sub_ps(_mm512_load_ps(rn->t_comp + c), s);
                _mm512_store_ps(rn->w_comp + c,
                                _mm512_fmadd_ps(vln, nt,
                                                _mm512_mul_ps(vl2, _mm512_load_ps(rn->v_comp + c))));
            }
        }
        else
#endif
        {
            pywfs_pool_run(pool, nth, pywfs_rnull_1p_fp32_task, &a2);
            for (int c = 0; c < np; c++)
            {
                float s = rn->local_w[c];
                for (int t = 1; t < nth; t++)
                {
                    s += rn->local_w[(size_t) t * (size_t) npp + (size_t) c];
                }
                rn->w_comp[c] = lam_null * (rn->t_comp[c] - s) + lam_l2 * rn->v_comp[c];
            }
        }
        for (int p = np; p < npp; p++) rn->w_comp[p] = 0.0f;
    }
    else if (lam_null > 0.0f)
    {
#if defined(__AVX512F__)
        if (gemv_prec >= 1 && nth >= 12 && rn->Bt_f16 != NULL && rn->B_f16 != NULL)
        {
            /* 2G-FP16 fast path across 2 CCDs (160x160 @ 16t -> 37.5 us) */
            pywfs_gemv_f16_arg_t g1 = { rn->B_f16, rn->B_f16_sc, rn->v_comp, rn->y_null,
                                        rn->n_null, npp };
            pywfs_pool_run(pool, nth, pywfs_gemv_f16_task, &g1);
            for (int k = rn->n_null; k < rn->n_null_pad; k++) rn->y_null[k] = 0.0f;
            pywfs_gemv_f16_arg_t g2 = { rn->Bt_f16, rn->Bt_f16_sc, rn->y_null, rn->w_comp,
                                        np, rn->n_null_pad };
            pywfs_pool_run(pool, nth, pywfs_gemv_f16_task, &g2);
        }
        else if (gemv_prec >= 1 && rn->B_f16 != NULL)
        {
            /* Default 1P-FP16-Tiled single-matrix kernel (15.3 us @ 120x120 8t, ~1e-8 symmetry) */
            pywfs_rnull_1p_arg_t a = { rn, rn->v_comp, NULL, 0 };
            pywfs_pool_run(pool, nth, pywfs_rnull_1p_fp16_tiled_task, &a);
            for (int c = 0; c < npp; c += 16)
            {
                __m512 s = _mm512_load_ps(rn->local_w + c);
                for (int t = 1; t < nth; t++)
                {
                    s = _mm512_add_ps(s, _mm512_load_ps(rn->local_w + (size_t) t * (size_t) npp + c));
                }
                _mm512_store_ps(rn->w_comp + c, s);
            }
        }
        else
#endif
        {
            pywfs_rnull_1p_arg_t a = { rn, rn->v_comp, NULL, 0 };
            pywfs_pool_run(pool, nth, pywfs_rnull_1p_fp32_task, &a);
            for (int c = 0; c < np; c++)
            {
                float s = rn->local_w[c];
                for (int t = 1; t < nth; t++)
                {
                    s += rn->local_w[(size_t) t * (size_t) npp + (size_t) c];
                }
                rn->w_comp[c] = s;
            }
        }
        for (int p = 0; p < np; p++)
        {
            rn->w_comp[p] = lam_null * rn->w_comp[p] + lam_l2 * rn->v_comp[p];
        }
    }
    else
    {
        for (int p = 0; p < np; p++)
        {
            rn->w_comp[p] = lam_l2 * rn->v_comp[p];
        }
    }

    /* Optional faint-star modal-aligned safety floor R_mod = Q^T diag(lam_mod) Q */
    if (lam_mod != NULL && rn->n_mode > 0 && (rn->Q_f16 != NULL || rn->Q_f32 != NULL))
    {
#if defined(__AVX512F__)
        if (gemv_prec >= 1 && rn->Q_f16 != NULL)
        {
            pywfs_rnull_1p_arg_t aq = { rn, rn->v_comp, lam_mod, 1 };
            pywfs_pool_run(pool, nth, pywfs_rnull_1p_fp16_tiled_task, &aq);
            for (int c = 0; c < npp; c += 16)
            {
                __m512 s = _mm512_load_ps(rn->w_comp + c);
                for (int t = 0; t < nth; t++)
                {
                    s = _mm512_add_ps(s, _mm512_load_ps(rn->local_w + (size_t) t * (size_t) npp + c));
                }
                _mm512_store_ps(rn->w_comp + c, s);
            }
        }
        else
#endif
        {
            pywfs_rnull_1p_arg_t aq = { rn, rn->v_comp, lam_mod, 1 };
            pywfs_pool_run(pool, nth, pywfs_rnull_1p_fp32_task, &aq);
            for (int c = 0; c < np; c++)
            {
                float s = rn->w_comp[c];
                for (int t = 0; t < nth; t++)
                {
                    s += rn->local_w[(size_t) t * (size_t) npp + (size_t) c];
                }
                rn->w_comp[c] = s;
            }
        }
    }
}

/* Branch-safe warm-start conditioning applied STRICTLY to phi_init (zero bias to objective J!):
 *   1. 2 passes of same-island local +-2*pi unwrap against 4-neighbor island mean
 *   2. n_jacobi gentle island-isolated Jacobi steps: phi <- (I - 0.15 * L_island)^k phi
 * Prevents +-2*pi wrap nucleation in unregularized DM subspace while preserving smooth >pi petals. */
void pywfs_branch_safe_warmstart(
    const pywfs_fft_level_t *lv,
    float                   *phi,
    float                   *tmp,
    int                      n_jacobi)
{
    const int n_pup = lv->n_pup;
    if (n_pup <= 0) return;

    /* Same-island interior-outward BFS +-2*pi unwrap (fallback to local if no order) */
    if (lv->unwrap_ord != NULL)
    {
        pywfs_level_unwrap_compact(lv, phi);
    }
    else
    {
        for (int up = 0; up < 2; up++)
        {
            for (int p = 0; p < n_pup; p++)
            {
                int ncn = lv->nbr_cnt[p];
                if (ncn <= 0) continue;
                const int32_t *nb  = lv->nbr_idx + (size_t) p * PYWFS_FFT_MAX_NBR;
                float          avg = 0.0f;
                for (int k = 0; k < ncn; k++) avg += phi[nb[k]];
                avg /= (float) ncn;
                float d = phi[p] - avg;
                if (d > 3.14159265f || d < -3.14159265f)
                {
                    phi[p] -= 6.2831853f * roundf(d * 0.15915494f);
                }
            }
        }
    }

    /* Gentle simultaneous island-isolated Jacobi smoothing on phi_init ONLY */
    const float tau = (n_jacobi <= 2) ? 0.15f : 0.18f;
    for (int ji = 0; ji < n_jacobi; ji++)
    {
        for (int p = 0; p < n_pup; p++)
        {
            int ncn = lv->nbr_cnt[p];
            if (ncn <= 0)
            {
                tmp[p] = phi[p];
                continue;
            }
            const int32_t *nb  = lv->nbr_idx + (size_t) p * PYWFS_FFT_MAX_NBR;
            float          sum = 0.0f;
            for (int k = 0; k < ncn; k++) sum += phi[nb[k]];
            float lap = (float) ncn * phi[p] - sum;
            tmp[p]    = phi[p] - tau * lap;
        }
        memcpy(phi, tmp, (size_t) n_pup * sizeof(float));
    }
}

/* Compute optional proportional faint-star modal safety floor lam_mod[m], exact per-mode
 * transfer recgain[m] (= 1.0 when floor is inactive), and single-frame noise variance recvar[m].
 * Includes exact detector-floor + RON Fisher weighting eta_det = I_bar / (I_bar + floor + ron^2). */
int pywfs_rnull_compute_modal_floor(
    pywfs_rnull_t *rn,
    float          flux,
    float          coh_s,
    float          ron_e,
    float          lam_l2,
    float          faint_noise_max_rad)
{
    const int   nm       = rn->n_mode;
    const float ron2     = ron_e * ron_e;
    const float floor_ph = 0.25f;
    const float i_bar    = flux / (rn->n_det_lit > 1.0f ? rn->n_det_lit : 1.0f);
    const float eta_sol  = i_bar / (i_bar + floor_ph + ron2 + 1e-6f);
    const float eta_phys = i_bar / (i_bar + ron2 + 1e-6f);
    const float c2       = (coh_s > 0.1f ? coh_s : 0.1f) * (coh_s > 0.1f ? coh_s : 0.1f);
    const float fc2_sol  = flux * c2 * eta_sol;
    const float fc2_phys = flux * c2 * eta_phys;

    double rms_unreg = (fc2_phys > 1e-6f) ? sqrt((double) rn->sum_nvar_q / (double) fc2_phys) : 0.0;
    float  beta      = 0.0f;
    int    floor_on  = 0;
    if (faint_noise_max_rad > 0.0f && rms_unreg > (double) faint_noise_max_rad)
    {
        beta = (float) (rms_unreg / (double) faint_noise_max_rad - 1.0);
        if (beta > 3.0f) beta = 3.0f; /* guarantees recgain >= 0.25 */
        if (beta > 1e-4f) floor_on = 1;
    }

    float inv_fc2 = 1.0f / (fc2_phys > 1e-6f ? fc2_phys : 1e-6f);
    for (int m = 0; m < nm; m++)
    {
        float fm_sol = fc2_sol * rn->mode_fish_q[m];
        float lm     = floor_on ? (beta * fm_sol) : 0.0f;
        rn->lam_mod[m] = lm;
        float denom    = fm_sol + lm + lam_l2;
        float hg       = (denom > 1e-9f) ? (fm_sol / denom) : 1.0f;
        if (!floor_on && hg > 0.995f) hg = 1.0f;
        if (hg < 0.25f) hg = 0.25f;
        if (hg > 1.0f) hg = 1.0f;
        rn->recgain[m] = hg;
        rn->recvar[m]  = rn->mode_nvar_m[m] * inv_fc2 * hg * hg;
    }
    return floor_on;
}

#if defined(__AVX512F__)
static void pywfs_rnull_solve_avx512_2d(
    pywfs_fft_pool_t  *pool,
    int                nth_fft,
    int                nth_rnull,
    int                gemv_prec,
    pywfs_fft_level_t *lv,
    pywfs_rnull_t     *rn,
    float              flux,
    float              ron_e,
    float              lam_null,
    float              lam_l2,
    const float       *lam_mod,
    int                n_gn,
    int                n_cg,
    int                reuse_first_fwd,
    int                use_alpha,
    int                fit_alpha_inner,
    float             *alpha_io,
    float             *chi2_out,
    int                solve_amp,
    int                skip_amp_iter0,
    float              lam_lap_amp,
    float              lam_l2_amp)
{
    const float ron2     = ron_e * ron_e;
    const float floor_ph = 0.25f;
    const int   n_pup    = lv->n_pup;
    const int   npp      = lv->n_pup_pad;
    const int   nc       = lv->n_chunks;
    float       alpha    = (alpha_io != NULL && use_alpha && lv->has_i_inc) ? *alpha_io : 0.0f;

    lv->ep_use_chi = solve_amp ? 1 : 0;

    if (reuse_first_fwd != 2)
    {
        memset(lv->phi_2d, 0, (size_t) lv->wf_size * sizeof(float));
        for (int p = 0; p < n_pup; p++) lv->phi_2d[lv->pup_2d_i[p]] = lv->phi[p];
        if (solve_amp)
        {
            memset(lv->chi_2d, 0, (size_t) lv->wf_size * sizeof(float));
            for (int p = 0; p < n_pup; p++) lv->chi_2d[lv->pup_2d_i[p]] = lv->chi[p];
        }
        if (reuse_first_fwd == 1)
        {
            pywfs_pool_run(pool, nth_fft, pywfs_build_ep_2d_task, lv);
        }
    }

    float lam_mod_avg = 0.0f;
    if (lam_mod != NULL && rn->n_mode > 0)
    {
        double s = 0.0;
        for (int m = 0; m < rn->n_mode; m++) s += (double) lam_mod[m];
        lam_mod_avg = (float) (s / (double) (n_pup > 0 ? n_pup : 1));
    }

    const __m512 z0     = _mm512_setzero_ps();
    const __m512 vhi12  = _mm512_set1_ps(12.0f);
    const __m512 vlo12  = _mm512_set1_ps(-12.0f);
    const __m512 vhi12c = _mm512_set1_ps(1.2f);
    const __m512 vlo12c = _mm512_set1_ps(-1.2f);

    for (int it = 0; it < n_gn; it++)
    {
        int do_amp      = (solve_amp && !(skip_amp_iter0 && it == 0));
        int need_fwd    = (it > 0 || !reuse_first_fwd);
        int need_ialpha = (use_alpha && fit_alpha_inner && lv->has_i_inc);
        int can_fuse_fg = (need_fwd && !need_ialpha);

        if (need_fwd)
        {
            pywfs_pool_run(pool, nth_fft, pywfs_build_ep_2d_task, lv);
        }
        if (can_fuse_fg)
        {
            pywfs_level_run_fused5_2d_amp(pool, nth_fft, lv, 0, flux, alpha, ron2, floor_ph, NULL,
                                          NULL, lv->g_2d, do_amp ? lv->gc_2d : NULL);
        }
        else
        {
            if (need_fwd)
            {
                pywfs_level_run_prop_ex(pool, nth_fft, lv, 0, 1, flux, alpha, ron2, floor_ph, NULL,
                                        NULL);
            }
            if (need_ialpha)
            {
                float amax = (it == 0 && !reuse_first_fwd) ? 0.75f : 0.85f;
                pywfs_level_update_alpha(lv, flux, ron2, floor_ph, amax, &alpha);
            }
            pywfs_level_run_prop_amp(pool, nth_fft, lv, 2, 1, flux, alpha, ron2, floor_ph, NULL,
                                     NULL, lv->g_2d, do_amp ? lv->gc_2d : NULL);
        }

        float coh_s      = 1.0f - alpha;
        float os2_f      = (float) (lv->osamp * lv->osamp);
        float fish_scale = 2.0f * flux * coh_s * coh_s /
                           ((float) (n_pup > 0 ? n_pup : 1) * os2_f);
        float lam_junc   = (lv->has_junc_reg && lv->junc_lam_scale > 0.0f)
                               ? lv->junc_lam_scale
                               : 0.0f;

        /* Add R_null @ phi + lam_l2 * phi + optional R_mod @ phi + L_junc @ phi to g_2d */
        for (int p = 0; p < n_pup; p++) rn->v_comp[p] = lv->phi_2d[lv->pup_2d_i[p]];
        for (int p = n_pup; p < npp; p++) rn->v_comp[p] = 0.0f;
        pywfs_rnull_eval_compact(pool, nth_rnull, gemv_prec, lv, rn, lam_null, lam_l2, lam_mod);
        for (int p = 0; p < n_pup; p++)
        {
            int i2d = lv->pup_2d_i[p];
            lv->g_2d[i2d] += rn->w_comp[p];
            float a2 = solve_amp
                           ? (lv->Ep_re_2d[i2d] * lv->Ep_re_2d[i2d] +
                              lv->Ep_im_2d[i2d] * lv->Ep_im_2d[i2d])
                           : lv->amp2_2d[i2d];
            float jd   = (lam_junc > 0.0f) ? (lam_junc * lv->junc_diag[p]) : 0.0f;
            float diag = fish_scale * a2 + lam_null * rn->rnull_diag[p] + lam_l2 + lam_mod_avg + jd;
            lv->inv_diag_2d[i2d] = 1.0f / (diag > 1e-4f ? diag : 1e-4f);
            if (do_amp)
            {
                float diagc = 2.0f * fish_scale * a2 + lam_lap_amp * lv->lap_deg[p] + lam_l2_amp;
                lv->inv_dchi_2d[i2d] = 1.0f / (diagc > 1e-4f ? diagc : 1e-4f);
            }
        }
        if (lam_junc > 0.0f)
        {
            const int    ws      = lv->wf_stride;
            const int    has_rhs = lv->has_junc_rhs;
            const __m512 vlj     = _mm512_set1_ps(lam_junc);
            for (int ch = 0; ch < nc; ch++)
            {
                __mmask16 ma = (__mmask16) lv->m_act[ch];
                if (!ma) continue;
                int    off = ch * 16;
                __m512 xc  = _mm512_load_ps(lv->phi_2d + off);
                __m512 acc = _mm512_mul_ps(_mm512_load_ps(lv->junc_diag_2d + off), xc);
                acc = _mm512_fnmadd_ps(_mm512_load_ps(lv->junc_wL_2d + off),
                                       _mm512_loadu_ps(lv->phi_2d + off - 1), acc);
                acc = _mm512_fnmadd_ps(_mm512_load_ps(lv->junc_wR_2d + off),
                                       _mm512_loadu_ps(lv->phi_2d + off + 1), acc);
                acc = _mm512_fnmadd_ps(_mm512_load_ps(lv->junc_wU_2d + off),
                                       _mm512_load_ps(lv->phi_2d + off - ws), acc);
                acc = _mm512_fnmadd_ps(_mm512_load_ps(lv->junc_wD_2d + off),
                                       _mm512_load_ps(lv->phi_2d + off + ws), acc);
                if (has_rhs)
                {
                    acc = _mm512_sub_ps(acc, _mm512_load_ps(lv->junc_rhs_2d + off));
                }
                __m512 gv = _mm512_maskz_mov_ps(
                    ma, _mm512_fmadd_ps(vlj, acc, _mm512_load_ps(lv->g_2d + off)));
                _mm512_store_ps(lv->g_2d + off, gv);
            }
        }
        if (do_amp)
        {
            pywfs_reg2d_arg_t rca = { lv, pool, lv->chi_2d, lv->gc_2d, lam_lap_amp, lam_l2_amp };
            pywfs_pool_run(pool, nth_fft, pywfs_reg2d_and_dot_task, &rca);
        }

        /* Initialize CG vectors */
        __m512 vrz = z0;
        for (int ch = 0; ch < nc; ch++)
        {
            __mmask16 ma  = (__mmask16) lv->m_act[ch];
            int       off = ch * 16;
            if (!ma)
            {
                _mm512_store_ps(lv->d_2d + off, z0);
                _mm512_store_ps(lv->p_2d + off, z0);
                if (do_amp)
                {
                    _mm512_store_ps(lv->dc_2d + off, z0);
                    _mm512_store_ps(lv->pc_2d + off, z0);
                }
                continue;
            }
            __m512 rv = _mm512_maskz_sub_ps(ma, z0, _mm512_load_ps(lv->g_2d + off));
            __m512 zv = _mm512_mul_ps(_mm512_load_ps(lv->inv_diag_2d + off), rv);
            _mm512_store_ps(lv->d_2d + off, z0);
            _mm512_store_ps(lv->r_2d + off, rv);
            _mm512_store_ps(lv->z_2d + off, zv);
            _mm512_store_ps(lv->p_2d + off, zv);
            vrz = _mm512_fmadd_ps(rv, zv, vrz);
            if (do_amp)
            {
                __m512 rvc = _mm512_maskz_sub_ps(ma, z0, _mm512_load_ps(lv->gc_2d + off));
                __m512 zvc = _mm512_mul_ps(_mm512_load_ps(lv->inv_dchi_2d + off), rvc);
                _mm512_store_ps(lv->dc_2d + off, z0);
                _mm512_store_ps(lv->rc_2d + off, rvc);
                _mm512_store_ps(lv->zc_2d + off, zvc);
                _mm512_store_ps(lv->pc_2d + off, zvc);
                vrz = _mm512_fmadd_ps(rvc, zvc, vrz);
            }
        }
        double rz_old = (double) _mm512_reduce_add_ps(vrz);

        for (int cg = 0; cg < n_cg; cg++)
        {
            if (rz_old < 1e-20) break;

            pywfs_level_run_fused5_2d_amp(pool, nth_fft, lv, 1, flux, alpha, ron2, floor_ph,
                                          lv->p_2d, do_amp ? lv->pc_2d : NULL, lv->Ap_2d,
                                          do_amp ? lv->Apc_2d : NULL);

            for (int p = 0; p < n_pup; p++) rn->v_comp[p] = lv->p_2d[lv->pup_2d_i[p]];
            for (int p = n_pup; p < npp; p++) rn->v_comp[p] = 0.0f;
            pywfs_rnull_eval_compact(pool, nth_rnull, gemv_prec, lv, rn, lam_null, lam_l2, lam_mod);

            if (lam_junc > 0.0f)
            {
                const int    ws  = lv->wf_stride;
                const __m512 vlj = _mm512_set1_ps(lam_junc);
                for (int ch = 0; ch < nc; ch++)
                {
                    __mmask16 ma = (__mmask16) lv->m_act[ch];
                    if (!ma) continue;
                    int    off = ch * 16;
                    __m512 xc  = _mm512_load_ps(lv->p_2d + off);
                    __m512 acc = _mm512_mul_ps(_mm512_load_ps(lv->junc_diag_2d + off), xc);
                    acc = _mm512_fnmadd_ps(_mm512_load_ps(lv->junc_wL_2d + off),
                                           _mm512_loadu_ps(lv->p_2d + off - 1), acc);
                    acc = _mm512_fnmadd_ps(_mm512_load_ps(lv->junc_wR_2d + off),
                                           _mm512_loadu_ps(lv->p_2d + off + 1), acc);
                    acc = _mm512_fnmadd_ps(_mm512_load_ps(lv->junc_wU_2d + off),
                                           _mm512_load_ps(lv->p_2d + off - ws), acc);
                    acc = _mm512_fnmadd_ps(_mm512_load_ps(lv->junc_wD_2d + off),
                                           _mm512_load_ps(lv->p_2d + off + ws), acc);
                    __m512 av = _mm512_maskz_mov_ps(
                        ma, _mm512_fmadd_ps(vlj, acc, _mm512_load_ps(lv->Ap_2d + off)));
                    _mm512_store_ps(lv->Ap_2d + off, av);
                }
            }

            double pAp = 0.0;
            for (int p = 0; p < n_pup; p++)
            {
                int   i2d      = lv->pup_2d_i[p];
                float ap       = lv->Ap_2d[i2d] + rn->w_comp[p];
                lv->Ap_2d[i2d] = ap;
                pAp += (double) rn->v_comp[p] * (double) ap;
            }
            if (do_amp)
            {
                pywfs_reg2d_arg_t rca = { lv, pool, lv->pc_2d, lv->Apc_2d, lam_lap_amp, lam_l2_amp };
                pywfs_pool_run(pool, nth_fft, pywfs_reg2d_and_dot_task, &rca);
                for (int t = 0; t < nth_fft; t++) pAp += pool->reduce_buf[t][0];
            }
            if (pAp <= 1e-20) break;

            __m512 va   = _mm512_set1_ps((float) (rz_old / pAp));
            __m512 vrz2 = z0;
            for (int ch = 0; ch < nc; ch++)
            {
                __mmask16 ma = (__mmask16) lv->m_act[ch];
                if (!ma) continue;
                int    off = ch * 16;
                __m512 pv  = _mm512_load_ps(lv->p_2d + off);
                _mm512_store_ps(lv->d_2d + off,
                                _mm512_fmadd_ps(va, pv, _mm512_load_ps(lv->d_2d + off)));
                __m512 rv = _mm512_fnmadd_ps(va, _mm512_load_ps(lv->Ap_2d + off),
                                             _mm512_load_ps(lv->r_2d + off));
                __m512 zv = _mm512_mul_ps(_mm512_load_ps(lv->inv_diag_2d + off), rv);
                _mm512_store_ps(lv->r_2d + off, rv);
                _mm512_store_ps(lv->z_2d + off, zv);
                vrz2 = _mm512_fmadd_ps(rv, zv, vrz2);
                if (do_amp)
                {
                    __m512 pvc = _mm512_load_ps(lv->pc_2d + off);
                    _mm512_store_ps(lv->dc_2d + off,
                                    _mm512_fmadd_ps(va, pvc, _mm512_load_ps(lv->dc_2d + off)));
                    __m512 rvc = _mm512_fnmadd_ps(va, _mm512_load_ps(lv->Apc_2d + off),
                                                  _mm512_load_ps(lv->rc_2d + off));
                    __m512 zvc = _mm512_mul_ps(_mm512_load_ps(lv->inv_dchi_2d + off), rvc);
                    _mm512_store_ps(lv->rc_2d + off, rvc);
                    _mm512_store_ps(lv->zc_2d + off, zvc);
                    vrz2 = _mm512_fmadd_ps(rvc, zvc, vrz2);
                }
            }
            double rz_new = (double) _mm512_reduce_add_ps(vrz2);
            if (rz_new < 1e-20) break;
            __m512 vb = _mm512_set1_ps((float) (rz_new / rz_old));
            for (int ch = 0; ch < nc; ch++)
            {
                __mmask16 ma = (__mmask16) lv->m_act[ch];
                if (!ma) continue;
                int off = ch * 16;
                _mm512_store_ps(lv->p_2d + off,
                                _mm512_fmadd_ps(vb, _mm512_load_ps(lv->p_2d + off),
                                                _mm512_load_ps(lv->z_2d + off)));
                if (do_amp)
                {
                    _mm512_store_ps(lv->pc_2d + off,
                                    _mm512_fmadd_ps(vb, _mm512_load_ps(lv->pc_2d + off),
                                                    _mm512_load_ps(lv->zc_2d + off)));
                }
            }
            rz_old = rz_new;
        }

        /* Damped step guard + NaN safety + clamp [-12, 12] + zero-mean piston removal */
        __m512 vn2  = z0;
        __m512 vnc2 = z0;
        for (int ch = 0; ch < nc; ch++)
        {
            __mmask16 ma = (__mmask16) lv->m_act[ch];
            if (!ma) continue;
            int       off = ch * 16;
            __m512    dv  = _mm512_load_ps(lv->d_2d + off);
            __m512    dz  = _mm512_sub_ps(dv, dv);
            __mmask16 ok  = _mm512_cmp_ps_mask(dz, dz, _CMP_EQ_OQ) & ma;
            dv            = _mm512_maskz_mov_ps(ok, dv);
            _mm512_store_ps(lv->d_2d + off, dv);
            vn2 = _mm512_fmadd_ps(dv, dv, vn2);
            if (do_amp)
            {
                __m512    dvc = _mm512_load_ps(lv->dc_2d + off);
                __m512    dzc = _mm512_sub_ps(dvc, dvc);
                __mmask16 okc = _mm512_cmp_ps_mask(dzc, dzc, _CMP_EQ_OQ) & ma;
                dvc           = _mm512_maskz_mov_ps(okc, dvc);
                _mm512_store_ps(lv->dc_2d + off, dvc);
                vnc2 = _mm512_fmadd_ps(dvc, dvc, vnc2);
            }
        }
        float        step_rms = (float) sqrt((double) _mm512_reduce_add_ps(vn2) /
                                             (double) (n_pup > 0 ? n_pup : 1));
        float        damp     = (step_rms > 1.5f) ? (1.5f / step_rms) : 1.0f;
        __m512       vdamp    = _mm512_set1_ps(damp);
        const __m512 vdhi     = _mm512_set1_ps(2.2f);
        const __m512 vdlo     = _mm512_set1_ps(-2.2f);
        __m512       vsum     = z0;
        for (int ch = 0; ch < nc; ch++)
        {
            __mmask16 ma = (__mmask16) lv->m_act[ch];
            if (!ma) continue;
            int    off = ch * 16;
            __m512 sd  = _mm512_mul_ps(vdamp, _mm512_load_ps(lv->d_2d + off));
            sd         = _mm512_min_ps(vdhi, _mm512_max_ps(vdlo, sd));
            __m512 nv  = _mm512_add_ps(sd, _mm512_load_ps(lv->phi_2d + off));
            nv         = _mm512_min_ps(vhi12, _mm512_max_ps(vlo12, nv));
            nv         = _mm512_maskz_mov_ps(ma, nv);
            _mm512_store_ps(lv->phi_2d + off, nv);
            vsum = _mm512_add_ps(vsum, nv);
        }
        __m512 vmp = _mm512_set1_ps(_mm512_reduce_add_ps(vsum) / (float) (n_pup > 0 ? n_pup : 1));
        for (int ch = 0; ch < nc; ch++)
        {
            __mmask16 ma = (__mmask16) lv->m_act[ch];
            if (!ma) continue;
            int off = ch * 16;
            _mm512_store_ps(lv->phi_2d + off,
                            _mm512_maskz_sub_ps(ma, _mm512_load_ps(lv->phi_2d + off), vmp));
        }
        pywfs_level_unwrap_2d(lv, lv->phi_2d);

        if (do_amp)
        {
            float  sc_rms = (float) sqrt((double) _mm512_reduce_add_ps(vnc2) /
                                         (double) (n_pup > 0 ? n_pup : 1));
            float  damp_c = (sc_rms > 0.4f) ? (0.4f / sc_rms) : 1.0f;
            __m512 vdampc = _mm512_set1_ps(damp_c);
            __m512 vtwo   = _mm512_set1_ps(2.0f);
            __m512 ve1    = z0;
            for (int ch = 0; ch < nc; ch++)
            {
                __mmask16 ma = (__mmask16) lv->m_act[ch];
                if (!ma) continue;
                int    off = ch * 16;
                __m512 nc_ = _mm512_fmadd_ps(vdampc, _mm512_load_ps(lv->dc_2d + off),
                                             _mm512_load_ps(lv->chi_2d + off));
                nc_        = _mm512_min_ps(vhi12c, _mm512_max_ps(vlo12c, nc_));
                nc_        = _mm512_maskz_mov_ps(ma, nc_);
                _mm512_store_ps(lv->chi_2d + off, nc_);
                __m512 e2c = pywfs_avx512_exp_ps(_mm512_mul_ps(vtwo, nc_));
                ve1        = _mm512_fmadd_ps(_mm512_maskz_load_ps(ma, lv->amp2_2d + off), e2c, ve1);
            }
            double e1   = (double) _mm512_reduce_add_ps(ve1);
            float  dchi = (e1 > 1e-12) ? (-0.5f * (float) log(e1 / lv->pup_amp2_sum)) : 0.0f;
            __m512 vdc  = _mm512_set1_ps(dchi);
            for (int ch = 0; ch < nc; ch++)
            {
                __mmask16 ma = (__mmask16) lv->m_act[ch];
                if (!ma) continue;
                int    off = ch * 16;
                __m512 nc_ = _mm512_add_ps(_mm512_load_ps(lv->chi_2d + off), vdc);
                nc_        = _mm512_min_ps(vhi12c, _mm512_max_ps(vlo12c, nc_));
                _mm512_store_ps(lv->chi_2d + off, _mm512_maskz_mov_ps(ma, nc_));
            }
        }
    }

    if (chi2_out != NULL)
    {
        pywfs_pool_run(pool, nth_fft, pywfs_build_ep_2d_task, lv);
        pywfs_level_run_prop_ex(pool, nth_fft, lv, 0, 1, flux, alpha, ron2, floor_ph, NULL, NULL);
        if (use_alpha && fit_alpha_inner && lv->has_i_inc)
        {
            pywfs_level_update_alpha(lv, flux, ron2, floor_ph, 0.85f, &alpha);
        }
        *chi2_out = pywfs_level_compute_chi2(lv, ron2, floor_ph);
    }

    for (int p = 0; p < n_pup; p++) lv->phi[p] = lv->phi_2d[lv->pup_2d_i[p]];
    for (int p = n_pup; p < npp; p++) lv->phi[p] = 0.0f;
    if (solve_amp)
    {
        for (int p = 0; p < n_pup; p++) lv->chi[p] = lv->chi_2d[lv->pup_2d_i[p]];
        for (int p = n_pup; p < npp; p++) lv->chi[p] = 0.0f;
    }
    if (alpha_io != NULL) *alpha_io = alpha;
}
#endif /* __AVX512F__ */

void pywfs_rnull_solve_ex(
    pywfs_fft_pool_t  *pool,
    int                nth_fft,
    int                nth_rnull,
    int                gemv_prec,
    pywfs_fft_level_t *lv,
    pywfs_rnull_t     *rn,
    float              flux,
    float              ron_e,
    float              lam_null,
    float              lam_l2,
    const float       *lam_mod,
    int                n_gn,
    int                n_cg,
    int                reuse_first_fwd,
    int                use_alpha,
    int                fit_alpha_inner,
    float             *alpha_io,
    float             *chi2_out,
    int                solve_amp,
    int                skip_amp_iter0,
    float              lam_lap_amp,
    float              lam_l2_amp)
{
#if defined(__AVX512F__)
    if (!lv->use_fftw && lv->lap_is_4nbr)
    {
        pywfs_rnull_solve_avx512_2d(pool, nth_fft, nth_rnull, gemv_prec, lv, rn, flux, ron_e,
                                    lam_null, lam_l2, lam_mod, n_gn, n_cg, reuse_first_fwd,
                                    use_alpha, fit_alpha_inner, alpha_io, chi2_out, solve_amp,
                                    skip_amp_iter0, lam_lap_amp, lam_l2_amp);
        return;
    }
#endif
    /* Portable fallback (FFTW3F / non-AVX-512 CPUs) */
    const float ron2     = ron_e * ron_e;
    const float floor_ph = 0.25f;
    const int   n_pup    = lv->n_pup;
    const int   n_pad    = lv->n_pup_pad;
    float       alpha    = (alpha_io != NULL && use_alpha && lv->has_i_inc) ? *alpha_io : 0.0f;

    lv->ep_use_chi = solve_amp ? 1 : 0;

    float lam_mod_avg = 0.0f;
    if (lam_mod != NULL && rn->n_mode > 0)
    {
        double s = 0.0;
        for (int m = 0; m < rn->n_mode; m++) s += (double) lam_mod[m];
        lam_mod_avg = (float) (s / (double) (n_pup > 0 ? n_pup : 1));
    }

    for (int it = 0; it < n_gn; it++)
    {
        int do_amp = (solve_amp && !(skip_amp_iter0 && it == 0));
        if (it > 0 || !reuse_first_fwd)
        {
            pywfs_level_build_ep(lv);
            pywfs_level_run_prop(pool, nth_fft, lv, 0, flux, alpha, ron2, floor_ph, NULL, NULL);
        }
        if (use_alpha && fit_alpha_inner && lv->has_i_inc)
        {
            float amax = (it == 0 && !reuse_first_fwd) ? 0.75f : 0.85f;
            pywfs_level_update_alpha(lv, flux, ron2, floor_ph, amax, &alpha);
        }

        float coh_s      = 1.0f - alpha;
        float os2_f      = (float) (lv->osamp * lv->osamp);
        float fish_scale = 2.0f * flux * coh_s * coh_s /
                           ((float) (n_pup > 0 ? n_pup : 1) * os2_f);
        float lam_junc   = (lv->has_junc_reg && lv->junc_lam_scale > 0.0f)
                               ? lv->junc_lam_scale
                               : 0.0f;
        for (int p = 0; p < n_pup; p++)
        {
            float a2 = solve_amp ? (lv->Ep_re[p] * lv->Ep_re[p] + lv->Ep_im[p] * lv->Ep_im[p])
                                 : lv->pup_amp2[p];
            float jd   = (lam_junc > 0.0f) ? (lam_junc * lv->junc_diag[p]) : 0.0f;
            float diag = fish_scale * a2 + lam_null * rn->rnull_diag[p] + lam_l2 + lam_mod_avg + jd;
            lv->inv_diag[p] = 1.0f / (diag > 1e-4f ? diag : 1e-4f);
            if (do_amp)
            {
                float diagc = 2.0f * fish_scale * a2 + lam_lap_amp * lv->lap_deg[p] + lam_l2_amp;
                lv->inv_dchi[p] = 1.0f / (diagc > 1e-4f ? diagc : 1e-4f);
            }
        }

        pywfs_level_run_prop_amp(pool, nth_fft, lv, 2, 0, flux, alpha, ron2, floor_ph, NULL, NULL,
                                 lv->g_vec, do_amp ? lv->gc_vec : NULL);
        memcpy(rn->v_comp, lv->phi, (size_t) n_pup * sizeof(float));
        for (int p = n_pup; p < n_pad; p++) rn->v_comp[p] = 0.0f;
        pywfs_rnull_eval_compact(pool, nth_rnull, gemv_prec, lv, rn, lam_null, lam_l2, lam_mod);
        for (int p = 0; p < n_pup; p++) lv->g_vec[p] += rn->w_comp[p];
        if (lam_junc > 0.0f)
        {
            const int has_rhs = lv->has_junc_rhs;
            for (int p = 0; p < n_pup; p++)
            {
                int            ncn = (int) lv->nbr_cnt[p];
                const int32_t *nb  = lv->nbr_idx + (size_t) p * PYWFS_FFT_MAX_NBR;
                float          wp  = lv->junc_w[p];
                float          vp  = lv->phi[p];
                float          acc = 0.0f;
                for (int j = 0; j < ncn; j++)
                {
                    int q = nb[j];
                    acc += 0.5f * (wp + lv->junc_w[q]) * (vp - lv->phi[q]);
                }
                if (has_rhs)
                {
                    acc -= lv->junc_rhs[p];
                }
                lv->g_vec[p] += lam_junc * acc;
            }
        }
        if (do_amp) pywfs_level_add_reg(lv, lv->chi, lv->gc_vec, lam_lap_amp, lam_l2_amp);

        double rz_old = 0.0;
        for (int p = 0; p < n_pup; p++)
        {
            float r      = -lv->g_vec[p];
            float z      = lv->inv_diag[p] * r;
            lv->d_vec[p] = 0.0f;
            lv->r_vec[p] = r;
            lv->z_vec[p] = z;
            lv->p_vec[p] = z;
            rz_old += (double) r * (double) z;
            if (do_amp)
            {
                float rc      = -lv->gc_vec[p];
                float zc      = lv->inv_dchi[p] * rc;
                lv->dc_vec[p] = 0.0f;
                lv->rc_vec[p] = rc;
                lv->zc_vec[p] = zc;
                lv->pc_vec[p] = zc;
                rz_old += (double) rc * (double) zc;
            }
        }
        for (int p = n_pup; p < n_pad; p++)
        {
            lv->d_vec[p] = 0.0f;
            lv->p_vec[p] = 0.0f;
            if (do_amp) { lv->dc_vec[p] = 0.0f; lv->pc_vec[p] = 0.0f; }
        }

        for (int cg = 0; cg < n_cg; cg++)
        {
            if (rz_old < 1e-20) break;
            pywfs_level_run_prop_amp(pool, nth_fft, lv, 1, 0, flux, alpha, ron2, floor_ph,
                                     lv->p_vec, do_amp ? lv->pc_vec : NULL, NULL, NULL);
            pywfs_level_run_prop_amp(pool, nth_fft, lv, 2, 0, flux, alpha, ron2, floor_ph, NULL,
                                     NULL, lv->Ap_vec, do_amp ? lv->Apc_vec : NULL);
            memcpy(rn->v_comp, lv->p_vec, (size_t) n_pup * sizeof(float));
            for (int p = n_pup; p < n_pad; p++) rn->v_comp[p] = 0.0f;
            pywfs_rnull_eval_compact(pool, nth_rnull, gemv_prec, lv, rn, lam_null, lam_l2, lam_mod);
            for (int p = 0; p < n_pup; p++) lv->Ap_vec[p] += rn->w_comp[p];
            if (lam_junc > 0.0f)
            {
                for (int p = 0; p < n_pup; p++)
                {
                    int            ncn = (int) lv->nbr_cnt[p];
                    const int32_t *nb  = lv->nbr_idx + (size_t) p * PYWFS_FFT_MAX_NBR;
                    float          wp  = lv->junc_w[p];
                    float          vp  = lv->p_vec[p];
                    float          acc = 0.0f;
                    for (int j = 0; j < ncn; j++)
                    {
                        int q = nb[j];
                        acc += 0.5f * (wp + lv->junc_w[q]) * (vp - lv->p_vec[q]);
                    }
                    lv->Ap_vec[p] += lam_junc * acc;
                }
            }
            if (do_amp) pywfs_level_add_reg(lv, lv->pc_vec, lv->Apc_vec, lam_lap_amp, lam_l2_amp);

            double pAp = 0.0;
            for (int p = 0; p < n_pup; p++)
            {
                pAp += (double) lv->p_vec[p] * (double) lv->Ap_vec[p];
                if (do_amp) pAp += (double) lv->pc_vec[p] * (double) lv->Apc_vec[p];
            }
            if (pAp <= 1e-20) break;
            float  cg_a   = (float) (rz_old / pAp);
            double rz_new = 0.0;
            for (int p = 0; p < n_pup; p++)
            {
                lv->d_vec[p] += cg_a * lv->p_vec[p];
                float r       = lv->r_vec[p] - cg_a * lv->Ap_vec[p];
                float z       = lv->inv_diag[p] * r;
                lv->r_vec[p]  = r;
                lv->z_vec[p]  = z;
                rz_new += (double) r * (double) z;
                if (do_amp)
                {
                    lv->dc_vec[p] += cg_a * lv->pc_vec[p];
                    float rc       = lv->rc_vec[p] - cg_a * lv->Apc_vec[p];
                    float zc       = lv->inv_dchi[p] * rc;
                    lv->rc_vec[p]  = rc;
                    lv->zc_vec[p]  = zc;
                    rz_new += (double) rc * (double) zc;
                }
            }
            if (rz_new < 1e-20) break;
            float beta = (float) (rz_new / rz_old);
            for (int p = 0; p < n_pup; p++)
            {
                lv->p_vec[p] = lv->z_vec[p] + beta * lv->p_vec[p];
                if (do_amp) lv->pc_vec[p] = lv->zc_vec[p] + beta * lv->pc_vec[p];
            }
            rz_old = rz_new;
        }

        double step_n2 = 0.0, sc_n2 = 0.0;
        for (int p = 0; p < n_pup; p++)
        {
            float dp = lv->d_vec[p];
            if (!isfinite(dp)) dp = 0.0f;
            lv->d_vec[p] = dp;
            step_n2 += (double) dp * (double) dp;
            if (do_amp)
            {
                float dc = lv->dc_vec[p];
                if (!isfinite(dc)) dc = 0.0f;
                lv->dc_vec[p] = dc;
                sc_n2 += (double) dc * (double) dc;
            }
        }
        float  step_rms = (float) sqrt(step_n2 / (double) (n_pup > 0 ? n_pup : 1));
        float  damp     = (step_rms > 1.5f) ? (1.5f / step_rms) : 1.0f;
        double mean_ph  = 0.0;
        for (int p = 0; p < n_pup; p++)
        {
            float sd = damp * lv->d_vec[p];
            if (sd > 2.2f) sd = 2.2f;
            if (sd < -2.2f) sd = -2.2f;
            float v = lv->phi[p] + sd;
            if (v > 12.0f) v = 12.0f;
            if (v < -12.0f) v = -12.0f;
            lv->phi[p] = v;
            mean_ph += (double) v;
        }
        float mp = (float) (mean_ph / (double) (n_pup > 0 ? n_pup : 1));
        for (int p = 0; p < n_pup; p++) lv->phi[p] -= mp;
        pywfs_level_unwrap_compact(lv, lv->phi);
        for (int p = n_pup; p < n_pad; p++) lv->phi[p] = 0.0f;

        if (do_amp)
        {
            float  sc_rms = (float) sqrt(sc_n2 / (double) (n_pup > 0 ? n_pup : 1));
            float  damp_c = (sc_rms > 0.4f) ? (0.4f / sc_rms) : 1.0f;
            double e1     = 0.0;
            for (int p = 0; p < n_pup; p++)
            {
                float c = lv->chi[p] + damp_c * lv->dc_vec[p];
                if (c > 1.2f) c = 1.2f;
                if (c < -1.2f) c = -1.2f;
                lv->chi[p] = c;
                e1 += (double) lv->pup_amp2[p] * exp(2.0 * (double) c);
            }
            float dchi = (e1 > 1e-12) ? (-0.5f * (float) log(e1 / lv->pup_amp2_sum)) : 0.0f;
            for (int p = 0; p < n_pup; p++)
            {
                float c = lv->chi[p] + dchi;
                if (c > 1.2f) c = 1.2f;
                if (c < -1.2f) c = -1.2f;
                lv->chi[p] = c;
            }
            for (int p = n_pup; p < n_pad; p++) lv->chi[p] = 0.0f;
        }
    }

    if (chi2_out != NULL)
    {
        pywfs_level_build_ep(lv);
        pywfs_level_run_prop(pool, nth_fft, lv, 0, flux, alpha, ron2, floor_ph, NULL, NULL);
        if (use_alpha && fit_alpha_inner && lv->has_i_inc)
        {
            pywfs_level_update_alpha(lv, flux, ron2, floor_ph, 0.85f, &alpha);
        }
        *chi2_out = pywfs_level_compute_chi2(lv, ron2, floor_ph);
    }
    if (alpha_io != NULL) *alpha_io = alpha;
}
