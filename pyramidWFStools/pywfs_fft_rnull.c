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

    const int np         = ctx->fine.n_pup;
    const int npp        = ctx->fine.n_pup_pad; /* multiple of 32 */
    /* Stagger 16-bit row stride by +64 B (+32 elems) when row bytes are a multiple of 4096 B
     * (e.g. n_pup_pad=4096 -> 8192 B) to eliminate L1D/L2 set-associativity thrashing generically */
    const int mat_stride = ((((size_t) npp * 2u) & 4095u) == 0u) ? (npp + 32) : npp;
    const int nm         = ctx->n_mode;
    const int nmp        = (nm + 31) & ~31;
    const int nk         = have_b ? n_null : 0;
    const int nkp        = have_b ? ((nk + 31) & ~31) : 0;

    rn->use_q_rnull = have_b ? 0 : 1;
    rn->n_pup       = np;
    rn->n_pup_pad   = npp;
    rn->mat_stride  = mat_stride;
    rn->n_mode      = nm;
    rn->n_mode_pad  = nmp;
    rn->n_null      = nk;
    rn->n_null_pad  = nkp;

    if (have_b)
    {
        rn->B_f32 = (float *) pywfs_aligned_calloc((size_t) nk * (size_t) npp, sizeof(float));
    }
    rn->rnull_diag = (float *) pywfs_aligned_calloc((size_t) npp, sizeof(float));
    rn->rnull_diag_2d =
        (float *) pywfs_aligned_calloc((size_t) ctx->fine.wf_size, sizeof(float));
    rn->r_ones      = (float *) pywfs_aligned_calloc((size_t) npp, sizeof(float));
    rn->mode_fish_q = (float *) pywfs_aligned_calloc((size_t) (nmp > 0 ? nmp : 32), sizeof(float));
    rn->mode_nvar_q = (float *) pywfs_aligned_calloc((size_t) (nmp > 0 ? nmp : 32), sizeof(float));
    rn->mode_nvar_m = (float *) pywfs_aligned_calloc((size_t) (nmp > 0 ? nmp : 32), sizeof(float));
    if ((have_b && !rn->B_f32) || !rn->rnull_diag || !rn->rnull_diag_2d || !rn->r_ones ||
        !rn->mode_fish_q || !rn->mode_nvar_q || !rn->mode_nvar_m)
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
    for (int p = 0; p < np; p++)
    {
        rn->rnull_diag_2d[ctx->fine.pup_2d_i[p]] = rdiag_raw[p];
    }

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

    (void) nthreads;

    /* Precompute exact rn->r_ones = R_null @ 1 once at init for exact GN linearity reuse */
    if (have_b && rn->B_f32 != NULL)
    {
        float *yt = (float *) calloc((size_t) nk, sizeof(float));
        if (yt != NULL)
        {
            for (int k = 0; k < nk; k++)
            {
                const float *row = rn->B_f32 + (size_t) k * (size_t) npp;
                double       s   = 0.0;
                for (int p = 0; p < np; p++) s += (double) row[p];
                yt[k] = (float) s;
            }
            for (int k = 0; k < nk; k++)
            {
                float        yk  = yt[k];
                const float *row = rn->B_f32 + (size_t) k * (size_t) npp;
                for (int p = 0; p < np; p++) rn->r_ones[p] += yk * row[p];
            }
            free(yt);
        }
    }
    else if (rn->use_q_rnull && rn->Q_f32 != NULL)
    {
        float *ct = (float *) calloc((size_t) (nm > 0 ? nm : 1), sizeof(float));
        float *ut = (float *) calloc((size_t) npp, sizeof(float));
        float *tt = (float *) calloc((size_t) npp, sizeof(float));
        if (ct != NULL && ut != NULL && tt != NULL)
        {
            for (int m = 0; m < nm; m++)
            {
                const float *row = rn->Q_f32 + (size_t) m * (size_t) npp;
                double       s   = 0.0;
                for (int p = 0; p < np; p++) s += (double) row[p];
                ct[m] = (float) s;
            }
            for (int p = 0; p < np; p++) ut[p] = 1.0f;
            for (int m = 0; m < nm; m++)
            {
                float        cm  = ct[m];
                const float *row = rn->Q_f32 + (size_t) m * (size_t) npp;
                for (int p = 0; p < np; p++) ut[p] -= cm * row[p];
            }
            const pywfs_fft_level_t *lv = &ctx->fine;
            for (int p = 0; p < np; p++)
            {
                float          up  = ut[p];
                int            cnt = (int) lv->nbr_cnt[p];
                float          acc = 0.0f;
                const int32_t *nb  = lv->nbr_idx + (size_t) p * PYWFS_FFT_MAX_NBR;
                for (int j = 0; j < cnt; j++) acc += up - ut[nb[j]];
                tt[p] = acc;
            }
            for (int m = 0; m < nm; m++)
            {
                const float *row = rn->Q_f32 + (size_t) m * (size_t) npp;
                double       s   = 0.0;
                for (int p = 0; p < np; p++) s += (double) row[p] * (double) tt[p];
                ct[m] = (float) s;
            }
            memcpy(rn->r_ones, tt, (size_t) np * sizeof(float));
            for (int m = 0; m < nm; m++)
            {
                float        cm  = ct[m];
                const float *row = rn->Q_f32 + (size_t) m * (size_t) npp;
                for (int p = 0; p < np; p++) rn->r_ones[p] -= cm * row[p];
            }
        }
        free(ct);
        free(ut);
        free(tt);
    }

#if defined(__AVX512F__)
    /* Single-matrix row-scaled FP16 table for L2/L1-tiled 1P-FP16 kernel (8.1e-4 nullity, ~1e-8 sym).
     * Uses staggered `mat_stride` to eliminate power-of-2 cache-set aliasing at all grid sizes. */
    if (have_b)
    {
        rn->B_f16 =
            (uint16_t *) pywfs_aligned_calloc((size_t) nk * (size_t) mat_stride, sizeof(uint16_t));
        rn->B_f16_sc = (float *) pywfs_aligned_calloc((size_t) nkp, sizeof(float));
        if (rn->B_f16 != NULL && rn->B_f16_sc != NULL)
        {
            for (int k = 0; k < nk; k++)
            {
                const float *src = rn->B_f32 + (size_t) k * (size_t) npp;
                uint16_t    *dst = rn->B_f16 + (size_t) k * (size_t) mat_stride;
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
#if defined(__AVX512BF16__)
        rn->B_bf16 =
            (uint16_t *) pywfs_aligned_calloc((size_t) nk * (size_t) mat_stride, sizeof(uint16_t));
        if (rn->B_bf16 != NULL)
        {
            for (int k = 0; k < nk; k++)
            {
                const float *src = rn->B_f32 + (size_t) k * (size_t) npp;
                uint16_t    *dst = rn->B_bf16 + (size_t) k * (size_t) mat_stride;
                for (int c = 0; c < npp; c += 32)
                {
                    __m512   v0 = _mm512_load_ps(src + c);
                    __m512   v1 = _mm512_load_ps(src + c + 16);
                    __m512bh b  = _mm512_cvtne2ps_pbh(v1, v0);
                    _mm512_store_si512((void *) (dst + c), (__m512i) b);
                }
            }
        }
#endif
    }

    if (rn->Q_f32 != NULL && nm > 0)
    {
        rn->Q_f16 =
            (uint16_t *) pywfs_aligned_calloc((size_t) nm * (size_t) mat_stride, sizeof(uint16_t));
        rn->Q_f16_sc = (float *) pywfs_aligned_calloc((size_t) nmp, sizeof(float));
        if (rn->Q_f16 != NULL && rn->Q_f16_sc != NULL)
        {
            for (int m = 0; m < nm; m++)
            {
                const float *src = rn->Q_f32 + (size_t) m * (size_t) npp;
                uint16_t    *dst = rn->Q_f16 + (size_t) m * (size_t) mat_stride;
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
#if defined(__AVX512BF16__)
        rn->Q_bf16 =
            (uint16_t *) pywfs_aligned_calloc((size_t) nm * (size_t) mat_stride, sizeof(uint16_t));
        if (rn->Q_bf16 != NULL)
        {
            for (int m = 0; m < nm; m++)
            {
                const float *src = rn->Q_f32 + (size_t) m * (size_t) npp;
                uint16_t    *dst = rn->Q_bf16 + (size_t) m * (size_t) mat_stride;
                for (int c = 0; c < npp; c += 32)
                {
                    __m512   v0 = _mm512_load_ps(src + c);
                    __m512   v1 = _mm512_load_ps(src + c + 16);
                    __m512bh b  = _mm512_cvtne2ps_pbh(v1, v0);
                    _mm512_store_si512((void *) (dst + c), (__m512i) b);
                }
            }
        }
#endif
    }
#endif

    rn->v_comp  = (float *) pywfs_aligned_calloc((size_t) npp, sizeof(float));
    rn->w_comp  = (float *) pywfs_aligned_calloc((size_t) npp, sizeof(float));
    rn->u_comp  = (float *) pywfs_aligned_calloc((size_t) npp, sizeof(float));
    rn->t_comp  = (float *) pywfs_aligned_calloc((size_t) npp, sizeof(float));
    rn->r_phi   = (float *) pywfs_aligned_calloc((size_t) npp, sizeof(float));
    rn->r_d     = (float *) pywfs_aligned_calloc((size_t) npp, sizeof(float));
    rn->v_bf16  = (uint16_t *) pywfs_aligned_calloc((size_t) mat_stride, sizeof(uint16_t));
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

void pywfs_ctx_rnull_drop_unused(pywfs_fft_ctx_t *ctx, int gemv_prec)
{
    if (ctx == NULL || !ctx->rnull.active) return;
    pywfs_rnull_t *rn = &ctx->rnull;
#if defined(__AVX512F__)
    int keep = 0;
#if defined(__AVX512BF16__)
    if (gemv_prec == 2 && (rn->B_bf16 != NULL || rn->Q_bf16 != NULL))
    {
        keep = 2;
    }
    else
#endif
    if (gemv_prec >= 1 && (rn->B_f16 != NULL || rn->Q_f16 != NULL))
    {
        keep = 1;
    }
    if (keep != 0)
    {
        free(rn->B_f32); rn->B_f32 = NULL;
        free(rn->Q_f32); rn->Q_f32 = NULL;
    }
    if (keep != 1)
    {
        free(rn->B_f16);    rn->B_f16    = NULL;
        free(rn->B_f16_sc); rn->B_f16_sc = NULL;
        free(rn->Q_f16);    rn->Q_f16    = NULL;
        free(rn->Q_f16_sc); rn->Q_f16_sc = NULL;
    }
    if (keep != 2)
    {
        free(rn->B_bf16); rn->B_bf16 = NULL;
        free(rn->Q_bf16); rn->Q_bf16 = NULL;
    }
#else
    (void) rn;
    (void) gemv_prec;
#endif
}

void pywfs_ctx_free_rnull(pywfs_fft_ctx_t *ctx)
{
    if (ctx == NULL) return;
    pywfs_rnull_t *rn = &ctx->rnull;
    free(rn->B_f32);
    free(rn->B_f16);
    free(rn->B_f16_sc);
    free(rn->B_bf16);
    free(rn->Bt_f16);
    free(rn->Bt_f16_sc);
    free(rn->Q_f32);
    free(rn->Q_f16);
    free(rn->Q_f16_sc);
    free(rn->Q_bf16);
    free(rn->rnull_diag);
    free(rn->rnull_diag_2d);
    free(rn->r_ones);
    free(rn->mode_fish_q);
    free(rn->mode_nvar_q);
    free(rn->mode_nvar_m);
    free(rn->v_comp);
    free(rn->w_comp);
    free(rn->u_comp);
    free(rn->t_comp);
    free(rn->r_phi);
    free(rn->r_d);
    free(rn->v_bf16);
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
 *   - B_BLK=16 + 2-ZMM column tiling + staggered `mat_stride` prevents L1D/L2 set aliasing */
static void pywfs_rnull_1p_fp16_tiled_task(int tid, int nth, void *varg)
{
    const pywfs_rnull_1p_arg_t *arg = (const pywfs_rnull_1p_arg_t *) varg;
    const pywfs_rnull_t        *rn  = arg->rn;
    const int                   npp = rn->n_pup_pad;
    const int                   mst = rn->mat_stride;
    const int                   nr  = arg->use_q ? rn->n_mode : rn->n_null;
    const uint16_t             *mat = arg->use_q ? rn->Q_f16 : rn->B_f16;
    const float                *sc  = arg->use_q ? rn->Q_f16_sc : rn->B_f16_sc;
    const float                *wr  = arg->w_row;
    const int                   k0  = (tid * nr) / nth;
    const int                   k1  = ((tid + 1) * nr) / nth;
    float                      *lw  = rn->local_w + (size_t) tid * (size_t) npp;
    memset(lw, 0, (size_t) npp * sizeof(float));
    const float *v = arg->v_in;

    enum { B_BLK = 16 };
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
            const uint16_t *b0 = mat + (size_t) k * (size_t) mst;
            const uint16_t *b1 = b0 + mst;
            const uint16_t *b2 = b1 + mst;
            const uint16_t *b3 = b2 + mst;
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
            const uint16_t *b0 = mat + (size_t) k * (size_t) mst;
            __m512          d0 = _mm512_setzero_ps();
            for (int c = 0; c < npp; c += 16)
            {
                d0 = _mm512_fmadd_ps(_mm512_cvtph_ps(_mm256_load_si256((const __m256i *) (b0 + c))),
                                     _mm512_load_ps(v + c), d0);
            }
            float w0 = wr ? wr[k] : 1.0f;
            ys[i]    = _mm512_reduce_add_ps(d0) * (sc[k] * sc[k] * w0);
        }

        /* Phase B: 2-ZMM column-tiled register accumulation across nb <= 16 rows */
        int c = 0;
        for (; c + 31 < npp; c += 32)
        {
            __m512          w0 = _mm512_load_ps(lw + c);
            __m512          w1 = _mm512_load_ps(lw + c + 16);
            const uint16_t *br = mat + (size_t) kb * (size_t) mst + c;
            for (int r = 0; r < nb; r++, br += mst)
            {
                __m512 yr = _mm512_set1_ps(ys[r]);
                w0 = _mm512_fmadd_ps(yr, _mm512_cvtph_ps(_mm256_load_si256((const __m256i *) br)),
                                     w0);
                w1 = _mm512_fmadd_ps(
                    yr, _mm512_cvtph_ps(_mm256_load_si256((const __m256i *) (br + 16))), w1);
            }
            _mm512_store_ps(lw + c, w0);
            _mm512_store_ps(lw + c + 16, w1);
        }
        for (; c < npp; c += 16)
        {
            __m512          w0 = _mm512_load_ps(lw + c);
            const uint16_t *br = mat + (size_t) kb * (size_t) mst + c;
            for (int r = 0; r < nb; r++, br += mst)
            {
                w0 = _mm512_fmadd_ps(_mm512_set1_ps(ys[r]),
                                     _mm512_cvtph_ps(_mm256_load_si256((const __m256i *) br)), w0);
            }
            _mm512_store_ps(lw + c, w0);
        }
    }
}

#if defined(__AVX512BF16__)
static inline __m512 pywfs_bf16_16_to_f32(__m256i h)
{
    return _mm512_castsi512_ps(_mm512_slli_epi32(_mm512_cvtepu16_epi32(h), 16));
}

/* Single-pass L2/L1-tiled BF16 kernel (gemv_prec==2): vdpbf16ps Phase A + shift-unpack Phase B */
static void pywfs_rnull_1p_bf16_tiled_task(int tid, int nth, void *varg)
{
    const pywfs_rnull_1p_arg_t *arg = (const pywfs_rnull_1p_arg_t *) varg;
    const pywfs_rnull_t        *rn  = arg->rn;
    const int                   npp = rn->n_pup_pad;
    const int                   mst = rn->mat_stride;
    const int                   nr  = arg->use_q ? rn->n_mode : rn->n_null;
    const uint16_t             *mat = arg->use_q ? rn->Q_bf16 : rn->B_bf16;
    const float                *wr  = arg->w_row;
    const int                   k0  = (tid * nr) / nth;
    const int                   k1  = ((tid + 1) * nr) / nth;
    float                      *lw  = rn->local_w + (size_t) tid * (size_t) npp;
    memset(lw, 0, (size_t) npp * sizeof(float));
    const uint16_t *vb = rn->v_bf16;

    enum { B_BLK = 16 };
    float ys[B_BLK];

    for (int kb = k0; kb < k1; kb += B_BLK)
    {
        int ke = kb + B_BLK;
        if (ke > k1) ke = k1;
        int nb = ke - kb;

        int i = 0;
        for (; i + 3 < nb; i += 4)
        {
            int             k  = kb + i;
            const uint16_t *b0 = mat + (size_t) k * (size_t) mst;
            const uint16_t *b1 = b0 + mst;
            const uint16_t *b2 = b1 + mst;
            const uint16_t *b3 = b2 + mst;
            __m512          d0 = _mm512_setzero_ps(), d1 = _mm512_setzero_ps();
            __m512          d2 = _mm512_setzero_ps(), d3 = _mm512_setzero_ps();
            for (int c = 0; c < npp; c += 32)
            {
                __m512bh x = (__m512bh) _mm512_load_si512((const void *) (vb + c));
                d0 = _mm512_dpbf16_ps(d0, (__m512bh) _mm512_load_si512((const void *) (b0 + c)), x);
                d1 = _mm512_dpbf16_ps(d1, (__m512bh) _mm512_load_si512((const void *) (b1 + c)), x);
                d2 = _mm512_dpbf16_ps(d2, (__m512bh) _mm512_load_si512((const void *) (b2 + c)), x);
                d3 = _mm512_dpbf16_ps(d3, (__m512bh) _mm512_load_si512((const void *) (b3 + c)), x);
            }
            ys[i]     = _mm512_reduce_add_ps(d0) * (wr ? wr[k]     : 1.0f);
            ys[i + 1] = _mm512_reduce_add_ps(d1) * (wr ? wr[k + 1] : 1.0f);
            ys[i + 2] = _mm512_reduce_add_ps(d2) * (wr ? wr[k + 2] : 1.0f);
            ys[i + 3] = _mm512_reduce_add_ps(d3) * (wr ? wr[k + 3] : 1.0f);
        }
        for (; i < nb; i++)
        {
            int             k  = kb + i;
            const uint16_t *b0 = mat + (size_t) k * (size_t) mst;
            __m512          d0 = _mm512_setzero_ps();
            for (int c = 0; c < npp; c += 32)
            {
                __m512bh x = (__m512bh) _mm512_load_si512((const void *) (vb + c));
                d0 = _mm512_dpbf16_ps(d0, (__m512bh) _mm512_load_si512((const void *) (b0 + c)), x);
            }
            ys[i] = _mm512_reduce_add_ps(d0) * (wr ? wr[k] : 1.0f);
        }

        for (int c = 0; c < npp; c += 32)
        {
            __m512          w0 = _mm512_load_ps(lw + c);
            __m512          w1 = _mm512_load_ps(lw + c + 16);
            const uint16_t *br = mat + (size_t) kb * (size_t) mst + c;
            for (int r = 0; r < nb; r++, br += mst)
            {
                __m512 yr = _mm512_set1_ps(ys[r]);
                w0 = _mm512_fmadd_ps(yr, pywfs_bf16_16_to_f32(_mm256_load_si256((const __m256i *) br)),
                                     w0);
                w1 = _mm512_fmadd_ps(
                    yr, pywfs_bf16_16_to_f32(_mm256_load_si256((const __m256i *) (br + 16))), w1);
            }
            _mm512_store_ps(lw + c, w0);
            _mm512_store_ps(lw + c + 16, w1);
        }
    }
}
#endif /* __AVX512BF16__ */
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

/* Parallel reduction of rn->local_w[0..nth_src-1] into dst (eliminates cross-CCD serial pull) */
typedef struct
{
    const float *local_w;
    const float *v_sub;
    const float *v_l2;
    float       *dst;
    float        lam_null;
    float        lam_l2;
    int          npp;
    int          nth_src;
    int          mode; /* 0: v_sub-sum; 1: ln*(v_sub-sum)+l2*v_l2; 2: ln*sum+l2*v_l2; 3: dst+=sum */
} pywfs_rnull_red_arg_t;

static void pywfs_rnull_red_task(int tid, int nth, void *varg)
{
    const pywfs_rnull_red_arg_t *a    = (const pywfs_rnull_red_arg_t *) varg;
    const int                    npp  = a->npp;
    const int                    ns   = a->nth_src;
    const int                    nvec = npp / 16;
    const int                    c0   = ((tid * nvec) / nth) * 16;
    const int                    c1   = (((tid + 1) * nvec) / nth) * 16;
#if defined(__AVX512F__)
    if (a->mode == 0)
    {
        for (int c = c0; c < c1; c += 16)
        {
            __m512 s = _mm512_load_ps(a->local_w + c);
            for (int t = 1; t < ns; t++)
            {
                s = _mm512_add_ps(s, _mm512_load_ps(a->local_w + (size_t) t * (size_t) npp + c));
            }
            _mm512_store_ps(a->dst + c, _mm512_sub_ps(_mm512_load_ps(a->v_sub + c), s));
        }
    }
    else if (a->mode == 1)
    {
        const __m512 vln = _mm512_set1_ps(a->lam_null);
        const __m512 vl2 = _mm512_set1_ps(a->lam_l2);
        for (int c = c0; c < c1; c += 16)
        {
            __m512 s = _mm512_load_ps(a->local_w + c);
            for (int t = 1; t < ns; t++)
            {
                s = _mm512_add_ps(s, _mm512_load_ps(a->local_w + (size_t) t * (size_t) npp + c));
            }
            __m512 nt = _mm512_sub_ps(_mm512_load_ps(a->v_sub + c), s);
            _mm512_store_ps(a->dst + c,
                            _mm512_fmadd_ps(vln, nt,
                                            _mm512_mul_ps(vl2, _mm512_load_ps(a->v_l2 + c))));
        }
    }
    else if (a->mode == 2)
    {
        const __m512 vln = _mm512_set1_ps(a->lam_null);
        const __m512 vl2 = _mm512_set1_ps(a->lam_l2);
        for (int c = c0; c < c1; c += 16)
        {
            __m512 s = _mm512_load_ps(a->local_w + c);
            for (int t = 1; t < ns; t++)
            {
                s = _mm512_add_ps(s, _mm512_load_ps(a->local_w + (size_t) t * (size_t) npp + c));
            }
            _mm512_store_ps(a->dst + c,
                            _mm512_fmadd_ps(vln, s, _mm512_mul_ps(vl2, _mm512_load_ps(a->v_l2 + c))));
        }
    }
    else
    {
        for (int c = c0; c < c1; c += 16)
        {
            __m512 s = _mm512_load_ps(a->dst + c);
            for (int t = 0; t < ns; t++)
            {
                s = _mm512_add_ps(s, _mm512_load_ps(a->local_w + (size_t) t * (size_t) npp + c));
            }
            _mm512_store_ps(a->dst + c, s);
        }
    }
#else
    for (int c = c0; c < c1; c++)
    {
        float s = a->local_w[c];
        for (int t = 1; t < ns; t++)
        {
            s += a->local_w[(size_t) t * (size_t) npp + (size_t) c];
        }
        if (a->mode == 0)
            a->dst[c] = a->v_sub[c] - s;
        else if (a->mode == 1)
            a->dst[c] = a->lam_null * (a->v_sub[c] - s) + a->lam_l2 * a->v_l2[c];
        else if (a->mode == 2)
            a->dst[c] = a->lam_null * s + a->lam_l2 * a->v_l2[c];
        else
            a->dst[c] += s;
    }
#endif
}

/* Parallel same-island symmetric graph Laplacian t = L u on compact active-pixel layout */
typedef struct
{
    const pywfs_fft_level_t *lv;
    const float             *u;
    float                   *t;
} pywfs_rnull_lap_arg_t;

static void pywfs_rnull_lap_compact_task(int tid, int nth, void *varg)
{
    const pywfs_rnull_lap_arg_t *a  = (const pywfs_rnull_lap_arg_t *) varg;
    const pywfs_fft_level_t     *lv = a->lv;
    const int                    p0 = (tid * lv->n_pup) / nth;
    const int                    p1 = ((tid + 1) * lv->n_pup) / nth;
    const uint8_t               *nc = lv->nbr_cnt;
    const int32_t               *ni = lv->nbr_idx;
    const float                 *u  = a->u;
    float                       *t  = a->t;
    for (int p = p0; p < p1; p++)
    {
        float          up  = u[p];
        int            cnt = (int) nc[p];
        float          acc = 0.0f;
        const int32_t *nb  = ni + (size_t) p * PYWFS_FFT_MAX_NBR;
        for (int k = 0; k < cnt; k++)
        {
            acc += up - u[nb[k]];
        }
        t[p] = acc;
    }
}

static inline int pywfs_rnull_pick_prec(int gemv_prec, int has_f32, int has_f16, int has_bf16)
{
#if defined(__AVX512F__) && defined(__AVX512BF16__)
    if (gemv_prec == 2 && has_bf16) return 2;
#else
    (void) has_bf16;
#endif
#if defined(__AVX512F__)
    if (gemv_prec >= 1 && has_f16) return 1;
#else
    (void) has_f16;
#endif
    if (gemv_prec == 0 && has_f32) return 0;
#if defined(__AVX512F__)
    if (has_f16) return 1;
#endif
#if defined(__AVX512F__) && defined(__AVX512BF16__)
    if (has_bf16) return 2;
#endif
    return 0;
}

static inline void pywfs_rnull_run_1p(
    pywfs_fft_pool_t    *pool,
    int                  nth,
    int                  prec,
    const pywfs_rnull_t *rn,
    const float         *v_in,
    const float         *w_row,
    int                  use_q)
{
    pywfs_rnull_1p_arg_t arg = { rn, v_in, w_row, use_q };
#if defined(__AVX512F__) && defined(__AVX512BF16__)
    if (prec == 2)
    {
        const int npp = rn->n_pup_pad;
        for (int c = 0; c < npp; c += 32)
        {
            __m512   v0 = _mm512_load_ps(v_in + c);
            __m512   v1 = _mm512_load_ps(v_in + c + 16);
            __m512bh b  = _mm512_cvtne2ps_pbh(v1, v0);
            _mm512_store_si512((void *) (rn->v_bf16 + c), (__m512i) b);
        }
        pywfs_pool_run(pool, nth, pywfs_rnull_1p_bf16_tiled_task, &arg);
        return;
    }
#endif
#if defined(__AVX512F__)
    if (prec == 1)
    {
        pywfs_pool_run(pool, nth, pywfs_rnull_1p_fp16_tiled_task, &arg);
        return;
    }
#else
    (void) prec;
#endif
    pywfs_pool_run(pool, nth, pywfs_rnull_1p_fp32_task, &arg);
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
        const int prec = pywfs_rnull_pick_prec(gemv_prec, rn->Q_f32 != NULL, rn->Q_f16 != NULL,
                                               rn->Q_bf16 != NULL);

        /* Step 1: u = (I - Q^T Q) v */
        pywfs_rnull_run_1p(pool, nth, prec, rn, rn->v_comp, NULL, 1);
        pywfs_rnull_red_arg_t r1 = { rn->local_w, rn->v_comp, NULL, rn->u_comp, 0.0f, 0.0f, npp,
                                     nth, 0 };
        pywfs_pool_run(pool, nth, pywfs_rnull_red_task, &r1);
        for (int p = np; p < npp; p++) rn->u_comp[p] = 0.0f;

        /* Step 2: t = L u (parallel same-island symmetric graph Laplacian) */
        pywfs_rnull_lap_arg_t la = { lv, rn->u_comp, rn->t_comp };
        pywfs_pool_run(pool, nth, pywfs_rnull_lap_compact_task, &la);
        for (int p = np; p < npp; p++) rn->t_comp[p] = 0.0f;

        /* Step 3: w = lam_null * (I - Q^T Q) t + lam_l2 * v */
        pywfs_rnull_run_1p(pool, nth, prec, rn, rn->t_comp, NULL, 1);
        pywfs_rnull_red_arg_t r2 = { rn->local_w, rn->t_comp, rn->v_comp, rn->w_comp, lam_null,
                                     lam_l2, npp, nth, 1 };
        pywfs_pool_run(pool, nth, pywfs_rnull_red_task, &r2);
        for (int p = np; p < npp; p++) rn->w_comp[p] = 0.0f;
    }
    else if (lam_null > 0.0f)
    {
        const int prec = pywfs_rnull_pick_prec(gemv_prec, rn->B_f32 != NULL, rn->B_f16 != NULL,
                                               rn->B_bf16 != NULL);
        pywfs_rnull_run_1p(pool, nth, prec, rn, rn->v_comp, NULL, 0);
        pywfs_rnull_red_arg_t r = { rn->local_w, NULL, rn->v_comp, rn->w_comp, lam_null, lam_l2,
                                    npp, nth, 2 };
        pywfs_pool_run(pool, nth, pywfs_rnull_red_task, &r);
        for (int p = np; p < npp; p++) rn->w_comp[p] = 0.0f;
    }
    else
    {
        for (int p = 0; p < np; p++)
        {
            rn->w_comp[p] = lam_l2 * rn->v_comp[p];
        }
        for (int p = np; p < npp; p++) rn->w_comp[p] = 0.0f;
    }

    /* Optional faint-star modal-aligned safety floor R_mod = Q^T diag(lam_mod) Q */
    if (lam_mod != NULL && rn->n_mode > 0 &&
        (rn->Q_f16 != NULL || rn->Q_bf16 != NULL || rn->Q_f32 != NULL))
    {
        const int prec = pywfs_rnull_pick_prec(gemv_prec, rn->Q_f32 != NULL, rn->Q_f16 != NULL,
                                               rn->Q_bf16 != NULL);
        pywfs_rnull_run_1p(pool, nth, prec, rn, rn->v_comp, lam_mod, 1);
        pywfs_rnull_red_arg_t rq = { rn->local_w, NULL, NULL, rn->w_comp, 0.0f, 0.0f, npp, nth, 3 };
        pywfs_pool_run(pool, nth, pywfs_rnull_red_task, &rq);
        for (int p = np; p < npp; p++) rn->w_comp[p] = 0.0f;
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

/* Parallel chunk-aligned CG & damped-step tasks for pywfs_rnull_solve_avx512_2d.
 * Every task partitions 2D chunks [c0..c1) and their bijective compact slice [chunk_p0[c0]..chunk_p0[c1]),
 * keeping every thread on its own L1/L2-hot 64B cache lines with zero cross-core ping-pong. */
typedef struct
{
    pywfs_fft_level_t *lv;
    pywfs_rnull_t     *rn;
    pywfs_fft_pool_t  *pool;
    const float       *w_src;
    float              fish_scale;
    float              lam_null;
    float              lam_l2;
    float              lam_mod_avg;
    float              lam_junc;
    float              lam_lap_amp;
    float              lam_l2_amp;
    float              scalar_a;
    float              scalar_b;
    int                solve_amp;
    int                do_amp;
    int                track_rd;
    int                save_rphi;
    int                gather_v;
    int                do_unwrap_chk;
} pywfs_rn_cg_arg_t;

static void pywfs_rn_gather_phi_task(int tid, int nth, void *varg)
{
    const pywfs_rn_cg_arg_t *a  = (const pywfs_rn_cg_arg_t *) varg;
    const pywfs_fft_level_t *lv = a->lv;
    pywfs_rnull_t           *rn = a->rn;
    const int                nc = lv->n_chunks;
    const int                c0 = (tid * nc) / nth;
    const int                c1 = ((tid + 1) * nc) / nth;
    const int                p0 = lv->chunk_p0[c0];
    const int                p1 = lv->chunk_p0[c1];
    for (int p = p0; p < p1; p++)
    {
        rn->v_comp[p] = lv->phi_2d[lv->pup_2d_i[p]];
    }
}

/* Fused: g_2d += w_src, L_junc(phi), inv_diag (AVX-512 rcp_nr), L_amp(chi), CG init, gather p->v_comp */
static void pywfs_rn_grad_cg_init_task(int tid, int nth, void *varg)
{
    const pywfs_rn_cg_arg_t *a       = (const pywfs_rn_cg_arg_t *) varg;
    pywfs_fft_level_t       *lv      = a->lv;
    pywfs_rnull_t           *rn      = a->rn;
    const int                nc      = lv->n_chunks;
    const int                ws      = lv->wf_stride;
    const int                c0      = (tid * nc) / nth;
    const int                c1      = ((tid + 1) * nc) / nth;
    const int                p0      = lv->chunk_p0[c0];
    const int                p1      = lv->chunk_p0[c1];
    const float             *w_src   = a->w_src;
    const int                do_amp  = a->do_amp;
    const int                has_j   = (a->lam_junc > 0.0f) ? 1 : 0;
    const int                has_rhs = lv->has_junc_rhs;

    for (int p = p0; p < p1; p++)
    {
        float wv = w_src[p];
        lv->g_2d[lv->pup_2d_i[p]] += wv;
        if (a->save_rphi) rn->r_phi[p] = wv;
        if (a->track_rd) rn->r_d[p] = 0.0f;
    }

    const __m512 z0     = _mm512_setzero_ps();
    const __m512 vmin4  = _mm512_set1_ps(1e-4f);
    const __m512 vfish  = _mm512_set1_ps(a->fish_scale);
    const __m512 vfish2 = _mm512_set1_ps(2.0f * a->fish_scale);
    const __m512 vln    = _mm512_set1_ps(a->lam_null);
    const __m512 vbase  = _mm512_set1_ps(a->lam_l2 + a->lam_mod_avg);
    const __m512 vlj    = _mm512_set1_ps(a->lam_junc);
    const __m512 vlapc  = _mm512_set1_ps(a->lam_lap_amp);
    const __m512 vl2c   = _mm512_set1_ps(a->lam_l2_amp);
    __m512       vrz    = z0;

    for (int ch = c0; ch < c1; ch++)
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
        __m512 gv = _mm512_load_ps(lv->g_2d + off);
        __m512 jd = z0;
        if (has_j)
        {
            __m512 xc  = _mm512_load_ps(lv->phi_2d + off);
            __m512 jdg = _mm512_load_ps(lv->junc_diag_2d + off);
            jd         = _mm512_mul_ps(vlj, jdg);
            __m512 acc = _mm512_mul_ps(jdg, xc);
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
            gv = _mm512_fmadd_ps(vlj, acc, gv);
        }
        gv = _mm512_maskz_mov_ps(ma, gv);
        _mm512_store_ps(lv->g_2d + off, gv);

        __m512 a2;
        if (a->solve_amp)
        {
            __m512 er = _mm512_load_ps(lv->Ep_re_2d + off);
            __m512 ei = _mm512_load_ps(lv->Ep_im_2d + off);
            a2        = _mm512_fmadd_ps(er, er, _mm512_mul_ps(ei, ei));
        }
        else
        {
            a2 = _mm512_load_ps(lv->amp2_2d + off);
        }
        __m512 diag = _mm512_fmadd_ps(
            vfish, a2,
            _mm512_fmadd_ps(vln, _mm512_load_ps(rn->rnull_diag_2d + off), _mm512_add_ps(vbase, jd)));
        __m512 ivd = _mm512_maskz_mov_ps(ma, pywfs_avx512_rcp_nr_ps(_mm512_max_ps(diag, vmin4)));
        __m512 rv  = _mm512_maskz_sub_ps(ma, z0, gv);
        __m512 zv  = _mm512_mul_ps(ivd, rv);
        _mm512_store_ps(lv->inv_diag_2d + off, ivd);
        _mm512_store_ps(lv->d_2d + off, z0);
        _mm512_store_ps(lv->r_2d + off, rv);
        _mm512_store_ps(lv->z_2d + off, zv);
        _mm512_store_ps(lv->p_2d + off, zv);
        vrz = _mm512_fmadd_ps(rv, zv, vrz);

        if (do_amp)
        {
            __m512 deg  = _mm512_load_ps(lv->deg_2d + off);
            __m512 xc   = _mm512_load_ps(lv->chi_2d + off);
            __m512 accc = _mm512_mul_ps(deg, xc);
            accc = _mm512_mask_sub_ps(accc, (__mmask16) lv->m_L[ch], accc,
                                      _mm512_loadu_ps(lv->chi_2d + off - 1));
            accc = _mm512_mask_sub_ps(accc, (__mmask16) lv->m_R[ch], accc,
                                      _mm512_loadu_ps(lv->chi_2d + off + 1));
            accc = _mm512_mask_sub_ps(accc, (__mmask16) lv->m_U[ch], accc,
                                      _mm512_load_ps(lv->chi_2d + off - ws));
            accc = _mm512_mask_sub_ps(accc, (__mmask16) lv->m_D[ch], accc,
                                      _mm512_load_ps(lv->chi_2d + off + ws));
            __m512 gcv = _mm512_maskz_mov_ps(
                ma, _mm512_fmadd_ps(vlapc, accc,
                                    _mm512_fmadd_ps(vl2c, xc, _mm512_load_ps(lv->gc_2d + off))));
            _mm512_store_ps(lv->gc_2d + off, gcv);

            __m512 diagc = _mm512_fmadd_ps(vfish2, a2, _mm512_fmadd_ps(vlapc, deg, vl2c));
            __m512 ivdc =
                _mm512_maskz_mov_ps(ma, pywfs_avx512_rcp_nr_ps(_mm512_max_ps(diagc, vmin4)));
            __m512 rvc = _mm512_maskz_sub_ps(ma, z0, gcv);
            __m512 zvc = _mm512_mul_ps(ivdc, rvc);
            _mm512_store_ps(lv->inv_dchi_2d + off, ivdc);
            _mm512_store_ps(lv->dc_2d + off, z0);
            _mm512_store_ps(lv->rc_2d + off, rvc);
            _mm512_store_ps(lv->zc_2d + off, zvc);
            _mm512_store_ps(lv->pc_2d + off, zvc);
            vrz = _mm512_fmadd_ps(rvc, zvc, vrz);
        }
    }

    if (a->gather_v)
    {
        for (int p = p0; p < p1; p++)
        {
            rn->v_comp[p] = lv->p_2d[lv->pup_2d_i[p]];
        }
    }
    a->pool->reduce_buf[tid][0] = (double) _mm512_reduce_add_ps(vrz);
}

/* Fused: Ap_2d += w_comp, L_junc(p_2d), optional L_amp(pc_2d), exact double pAp reduction */
static void pywfs_rn_cg_ap_task(int tid, int nth, void *varg)
{
    const pywfs_rn_cg_arg_t *a      = (const pywfs_rn_cg_arg_t *) varg;
    pywfs_fft_level_t       *lv     = a->lv;
    const pywfs_rnull_t     *rn     = a->rn;
    const int                nc     = lv->n_chunks;
    const int                ws     = lv->wf_stride;
    const int                c0     = (tid * nc) / nth;
    const int                c1     = ((tid + 1) * nc) / nth;
    const int                p0     = lv->chunk_p0[c0];
    const int                p1     = lv->chunk_p0[c1];
    const int                has_j  = (a->lam_junc > 0.0f) ? 1 : 0;
    const int                do_amp = a->do_amp;

    for (int p = p0; p < p1; p++)
    {
        lv->Ap_2d[lv->pup_2d_i[p]] += rn->w_comp[p];
    }

    const __m512 vlj   = _mm512_set1_ps(a->lam_junc);
    const __m512 vlapc = _mm512_set1_ps(a->lam_lap_amp);
    const __m512 vl2c  = _mm512_set1_ps(a->lam_l2_amp);
    __m512d      vp0   = _mm512_setzero_pd();
    __m512d      vp1   = _mm512_setzero_pd();

    for (int ch = c0; ch < c1; ch++)
    {
        __mmask16 ma = (__mmask16) lv->m_act[ch];
        if (!ma) continue;
        int    off = ch * 16;
        __m512 pv  = _mm512_load_ps(lv->p_2d + off);
        __m512 av  = _mm512_load_ps(lv->Ap_2d + off);
        if (has_j)
        {
            __m512 acc = _mm512_mul_ps(_mm512_load_ps(lv->junc_diag_2d + off), pv);
            acc = _mm512_fnmadd_ps(_mm512_load_ps(lv->junc_wL_2d + off),
                                   _mm512_loadu_ps(lv->p_2d + off - 1), acc);
            acc = _mm512_fnmadd_ps(_mm512_load_ps(lv->junc_wR_2d + off),
                                   _mm512_loadu_ps(lv->p_2d + off + 1), acc);
            acc = _mm512_fnmadd_ps(_mm512_load_ps(lv->junc_wU_2d + off),
                                   _mm512_load_ps(lv->p_2d + off - ws), acc);
            acc = _mm512_fnmadd_ps(_mm512_load_ps(lv->junc_wD_2d + off),
                                   _mm512_load_ps(lv->p_2d + off + ws), acc);
            av  = _mm512_fmadd_ps(vlj, acc, av);
        }
        av = _mm512_maskz_mov_ps(ma, av);
        _mm512_store_ps(lv->Ap_2d + off, av);
        vp0 = _mm512_fmadd_pd(_mm512_cvtps_pd(_mm512_castps512_ps256(pv)),
                              _mm512_cvtps_pd(_mm512_castps512_ps256(av)), vp0);
        vp1 = _mm512_fmadd_pd(_mm512_cvtps_pd(_mm512_extractf32x8_ps(pv, 1)),
                              _mm512_cvtps_pd(_mm512_extractf32x8_ps(av, 1)), vp1);

        if (do_amp)
        {
            __m512 pc   = _mm512_load_ps(lv->pc_2d + off);
            __m512 accc = _mm512_mul_ps(_mm512_load_ps(lv->deg_2d + off), pc);
            accc = _mm512_mask_sub_ps(accc, (__mmask16) lv->m_L[ch], accc,
                                      _mm512_loadu_ps(lv->pc_2d + off - 1));
            accc = _mm512_mask_sub_ps(accc, (__mmask16) lv->m_R[ch], accc,
                                      _mm512_loadu_ps(lv->pc_2d + off + 1));
            accc = _mm512_mask_sub_ps(accc, (__mmask16) lv->m_U[ch], accc,
                                      _mm512_load_ps(lv->pc_2d + off - ws));
            accc = _mm512_mask_sub_ps(accc, (__mmask16) lv->m_D[ch], accc,
                                      _mm512_load_ps(lv->pc_2d + off + ws));
            __m512 apc = _mm512_maskz_mov_ps(
                ma, _mm512_fmadd_ps(vlapc, accc,
                                    _mm512_fmadd_ps(vl2c, pc, _mm512_load_ps(lv->Apc_2d + off))));
            _mm512_store_ps(lv->Apc_2d + off, apc);
            vp0 = _mm512_fmadd_pd(_mm512_cvtps_pd(_mm512_castps512_ps256(pc)),
                                  _mm512_cvtps_pd(_mm512_castps512_ps256(apc)), vp0);
            vp1 = _mm512_fmadd_pd(_mm512_cvtps_pd(_mm512_extractf32x8_ps(pc, 1)),
                                  _mm512_cvtps_pd(_mm512_extractf32x8_ps(apc, 1)), vp1);
        }
    }
    a->pool->reduce_buf[tid][0] = _mm512_reduce_add_pd(_mm512_add_pd(vp0, vp1));
}

/* Fused: d += a*p, r -= a*Ap, z = inv_diag*r, rz_new dot, optional r_d += a*w_comp */
static void pywfs_rn_cg_upd_task(int tid, int nth, void *varg)
{
    const pywfs_rn_cg_arg_t *a      = (const pywfs_rn_cg_arg_t *) varg;
    pywfs_fft_level_t       *lv     = a->lv;
    pywfs_rnull_t           *rn     = a->rn;
    const int                nc     = lv->n_chunks;
    const int                c0     = (tid * nc) / nth;
    const int                c1     = ((tid + 1) * nc) / nth;
    const int                do_amp = a->do_amp;
    const __m512             va     = _mm512_set1_ps(a->scalar_a);
    __m512                   vrz2   = _mm512_setzero_ps();

    if (a->track_rd)
    {
        const int   p0   = lv->chunk_p0[c0];
        const int   p1   = lv->chunk_p0[c1];
        const float cg_a = a->scalar_a;
        for (int p = p0; p < p1; p++)
        {
            rn->r_d[p] += cg_a * rn->w_comp[p];
        }
    }

    for (int ch = c0; ch < c1; ch++)
    {
        __mmask16 ma = (__mmask16) lv->m_act[ch];
        if (!ma) continue;
        int    off = ch * 16;
        __m512 pv  = _mm512_load_ps(lv->p_2d + off);
        _mm512_store_ps(lv->d_2d + off, _mm512_fmadd_ps(va, pv, _mm512_load_ps(lv->d_2d + off)));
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
    a->pool->reduce_buf[tid][0] = (double) _mm512_reduce_add_ps(vrz2);
}

/* Fused: p = z + b*p (and pc) + gather p_2d -> rn->v_comp for next CG step */
static void pywfs_rn_cg_p_task(int tid, int nth, void *varg)
{
    const pywfs_rn_cg_arg_t *a      = (const pywfs_rn_cg_arg_t *) varg;
    pywfs_fft_level_t       *lv     = a->lv;
    pywfs_rnull_t           *rn     = a->rn;
    const int                nc     = lv->n_chunks;
    const int                c0     = (tid * nc) / nth;
    const int                c1     = ((tid + 1) * nc) / nth;
    const int                do_amp = a->do_amp;
    const __m512             vb     = _mm512_set1_ps(a->scalar_b);

    for (int ch = c0; ch < c1; ch++)
    {
        __mmask16 ma = (__mmask16) lv->m_act[ch];
        if (!ma) continue;
        int off = ch * 16;
        _mm512_store_ps(lv->p_2d + off, _mm512_fmadd_ps(vb, _mm512_load_ps(lv->p_2d + off),
                                                        _mm512_load_ps(lv->z_2d + off)));
        if (do_amp)
        {
            _mm512_store_ps(lv->pc_2d + off, _mm512_fmadd_ps(vb, _mm512_load_ps(lv->pc_2d + off),
                                                             _mm512_load_ps(lv->zc_2d + off)));
        }
    }
    if (a->gather_v)
    {
        const int p0 = lv->chunk_p0[c0];
        const int p1 = lv->chunk_p0[c1];
        for (int p = p0; p < p1; p++)
        {
            rn->v_comp[p] = lv->p_2d[lv->pup_2d_i[p]];
        }
    }
}

/* Parallel damped step phase 1: NaN guard on d_2d (and dc_2d) + norm reductions */
static void pywfs_rn_step_norm_task(int tid, int nth, void *varg)
{
    const pywfs_rn_cg_arg_t *a       = (const pywfs_rn_cg_arg_t *) varg;
    pywfs_fft_level_t       *lv      = a->lv;
    const int                nc      = lv->n_chunks;
    const int                c0      = (tid * nc) / nth;
    const int                c1      = ((tid + 1) * nc) / nth;
    const int                do_amp  = a->do_amp;
    __m512                   vn2     = _mm512_setzero_ps();
    __m512                   vnc2    = _mm512_setzero_ps();
    int                      any_nan = 0;

    for (int ch = c0; ch < c1; ch++)
    {
        __mmask16 ma = (__mmask16) lv->m_act[ch];
        if (!ma) continue;
        int       off = ch * 16;
        __m512    dv  = _mm512_load_ps(lv->d_2d + off);
        __m512    dz  = _mm512_sub_ps(dv, dv);
        __mmask16 ok  = _mm512_cmp_ps_mask(dz, dz, _CMP_EQ_OQ) & ma;
        if (ok != ma) any_nan = 1;
        dv = _mm512_maskz_mov_ps(ok, dv);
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
    a->pool->reduce_buf[tid][0] = (double) _mm512_reduce_add_ps(vn2);
    a->pool->reduce_buf[tid][1] = (double) _mm512_reduce_add_ps(vnc2);
    a->pool->reduce_buf[tid][2] = (double) any_nan;
}

/* Parallel damped step phase 2: write post-clamp uncentered phase into d_2d (read-only for phase 3!) */
static void pywfs_rn_step_apply_task(int tid, int nth, void *varg)
{
    const pywfs_rn_cg_arg_t *a       = (const pywfs_rn_cg_arg_t *) varg;
    pywfs_fft_level_t       *lv      = a->lv;
    const int                nc      = lv->n_chunks;
    const int                c0      = (tid * nc) / nth;
    const int                c1      = ((tid + 1) * nc) / nth;
    const __m512             vdamp   = _mm512_set1_ps(a->scalar_a);
    const __m512             vdhi    = _mm512_set1_ps(2.2f);
    const __m512             vdlo    = _mm512_set1_ps(-2.2f);
    const __m512             vhi12   = _mm512_set1_ps(12.0f);
    const __m512             vlo12   = _mm512_set1_ps(-12.0f);
    __m512                   vsum    = _mm512_setzero_ps();
    int                      clamped = 0;

    for (int ch = c0; ch < c1; ch++)
    {
        __mmask16 ma = (__mmask16) lv->m_act[ch];
        if (!ma) continue;
        int       off = ch * 16;
        __m512    raw = _mm512_mul_ps(vdamp, _mm512_load_ps(lv->d_2d + off));
        __m512    sd  = _mm512_min_ps(vdhi, _mm512_max_ps(vdlo, raw));
        __m512    nv0 = _mm512_add_ps(sd, _mm512_load_ps(lv->phi_2d + off));
        __m512    nv  = _mm512_min_ps(vhi12, _mm512_max_ps(vlo12, nv0));
        __mmask16 cm  = (_mm512_cmp_ps_mask(sd, raw, _CMP_NEQ_OQ) |
                        _mm512_cmp_ps_mask(nv, nv0, _CMP_NEQ_OQ)) &
                       ma;
        if (cm) clamped = 1;
        nv = _mm512_maskz_mov_ps(ma, nv);
        _mm512_store_ps(lv->d_2d + off, nv);
        vsum = _mm512_add_ps(vsum, nv);
    }
    a->pool->reduce_buf[tid][0] = (double) _mm512_reduce_add_ps(vsum);
    a->pool->reduce_buf[tid][1] = (double) clamped;
}

/* Parallel damped step phase 3:
 *   - Reads read-only d_2d (including 4-neighbors -> 100% race-free!)
 *   - Writes centered phi_2d = d_2d - mp
 *   - Exact unwrap pre-check: |L d_2d| > 3.141 * deg_2d -> avoids serial unwrap_2d on >99% frames!
 *   - Optionally updates cached r_phi += damp*r_d - mp*(lam_null*r_ones + lam_l2) in parallel! */
static void pywfs_rn_step_submean_task(int tid, int nth, void *varg)
{
    const pywfs_rn_cg_arg_t *a      = (const pywfs_rn_cg_arg_t *) varg;
    pywfs_fft_level_t       *lv     = a->lv;
    pywfs_rnull_t           *rn     = a->rn;
    const int                nc     = lv->n_chunks;
    const int                ws     = lv->wf_stride;
    const int                c0     = (tid * nc) / nth;
    const int                c1     = ((tid + 1) * nc) / nth;
    const __m512             vmp    = _mm512_set1_ps(a->scalar_b);
    const __m512             vabs   = _mm512_castsi512_ps(_mm512_set1_epi32(0x7fffffff));
    const __m512             vpi    = _mm512_set1_ps(3.141f);
    const int                chk_u  = a->do_unwrap_chk;
    int                      bad_u  = 0;

    for (int ch = c0; ch < c1; ch++)
    {
        __mmask16 ma = (__mmask16) lv->m_act[ch];
        if (!ma) continue;
        int    off = ch * 16;
        __m512 xc  = _mm512_load_ps(lv->d_2d + off);
        _mm512_store_ps(lv->phi_2d + off, _mm512_maskz_sub_ps(ma, xc, vmp));
        if (chk_u && !bad_u)
        {
            __m512 deg = _mm512_load_ps(lv->deg_2d + off);
            __m512 lap = _mm512_mul_ps(deg, xc);
            lap = _mm512_mask_sub_ps(lap, (__mmask16) lv->m_L[ch], lap,
                                     _mm512_loadu_ps(lv->d_2d + off - 1));
            lap = _mm512_mask_sub_ps(lap, (__mmask16) lv->m_R[ch], lap,
                                     _mm512_loadu_ps(lv->d_2d + off + 1));
            lap = _mm512_mask_sub_ps(lap, (__mmask16) lv->m_U[ch], lap,
                                     _mm512_load_ps(lv->d_2d + off - ws));
            lap = _mm512_mask_sub_ps(lap, (__mmask16) lv->m_D[ch], lap,
                                     _mm512_load_ps(lv->d_2d + off + ws));
            __mmask16 bm =
                _mm512_cmp_ps_mask(_mm512_and_ps(lap, vabs), _mm512_mul_ps(vpi, deg), _CMP_GT_OQ) &
                ma;
            if (bm) bad_u = 1;
        }
    }
    if (a->track_rd)
    {
        const int   p0   = lv->chunk_p0[c0];
        const int   p1   = lv->chunk_p0[c1];
        const float damp = a->scalar_a;
        const float mp   = a->scalar_b;
        const float ln   = a->lam_null;
        const float l2   = a->lam_l2;
        for (int p = p0; p < p1; p++)
        {
            rn->r_phi[p] += damp * rn->r_d[p] - mp * (ln * rn->r_ones[p] + l2);
        }
    }
    a->pool->reduce_buf[tid][0] = (double) bad_u;
}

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

    lv->ep_use_chi     = solve_amp ? 1 : 0;
    lv->last_gn_done   = 0;
    lv->last_cg_done   = 0;
    lv->last_step_rms  = 0.0f;
    lv->last_preempted = 0;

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
    const __m512 vhi12c = _mm512_set1_ps(1.2f);
    const __m512 vlo12c = _mm512_set1_ps(-1.2f);

    /* Exact GN linearity reuse of R_null @ phi across GN iterations when lam_mod == NULL */
    const int can_track_rphi =
        (n_gn > 1 && lam_mod == NULL && rn->r_ones != NULL && rn->r_phi != NULL && rn->r_d != NULL)
            ? 1
            : 0;
    int   has_r_phi       = 0;
    int   early_fwd_done  = 0;
    int   have_chi2_final = 0;
    float chi2_cached     = 0.0f;

    for (int it = 0; it < n_gn; it++)
    {
        if (lv->stop_fn != NULL && lv->stop_fn(lv->stop_user))
        {
            lv->last_preempted = 1;
            break;
        }
        int do_amp      = (solve_amp && !(skip_amp_iter0 && it == 0));
        int need_fwd    = early_fwd_done ? 0 : (it > 0 || !reuse_first_fwd);
        early_fwd_done  = 0;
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
        int   track_this = (can_track_rphi && it + 1 < n_gn) ? 1 : 0;

        const float *w_grad_src = rn->r_phi;
        if (!has_r_phi)
        {
            if (it == 0)
            {
                memcpy(rn->v_comp, lv->phi, (size_t) n_pup * sizeof(float));
            }
            else
            {
                pywfs_rn_cg_arg_t ga = { lv, rn, pool, NULL, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                                         0, 0 };
                pywfs_pool_run(pool, nth_fft, pywfs_rn_gather_phi_task, &ga);
            }
            for (int p = n_pup; p < npp; p++) rn->v_comp[p] = 0.0f;
            pywfs_rnull_eval_compact(pool, nth_rnull, gemv_prec, lv, rn, lam_null, lam_l2, lam_mod);
            w_grad_src = rn->w_comp;
        }

        /* Single parallel barrier: g += w, L_junc, inv_diag, L_amp, CG init, gather p -> v_comp */
        pywfs_rn_cg_arg_t ca;
        memset(&ca, 0, sizeof(ca));
        ca.lv          = lv;
        ca.rn          = rn;
        ca.pool        = pool;
        ca.w_src       = w_grad_src;
        ca.fish_scale  = fish_scale;
        ca.lam_null    = lam_null;
        ca.lam_l2      = lam_l2;
        ca.lam_mod_avg = lam_mod_avg;
        ca.lam_junc    = lam_junc;
        ca.lam_lap_amp = lam_lap_amp;
        ca.lam_l2_amp  = lam_l2_amp;
        ca.solve_amp   = solve_amp;
        ca.do_amp      = do_amp;
        ca.track_rd    = track_this;
        ca.save_rphi   = (track_this && !has_r_phi) ? 1 : 0;
        ca.gather_v    = (n_cg > 0) ? 1 : 0;
        pywfs_pool_run(pool, nth_fft, pywfs_rn_grad_cg_init_task, &ca);
        for (int p = n_pup; p < npp; p++) rn->v_comp[p] = 0.0f;
        double rz_old  = 0.0;
        for (int t = 0; t < nth_fft; t++) rz_old += pool->reduce_buf[t][0];
        double rz_init = rz_old;

        for (int cg = 0; cg < n_cg; cg++)
        {
            if (rz_old < 1e-20) break;
            lv->last_cg_done++;

            pywfs_level_run_fused5_2d_amp(pool, nth_fft, lv, 1, flux, alpha, ron2, floor_ph,
                                          lv->p_2d, do_amp ? lv->pc_2d : NULL, lv->Ap_2d,
                                          do_amp ? lv->Apc_2d : NULL);

            /* rn->v_comp was already gathered by grad_cg_init (cg==0) or cg_p_task (cg>0)! */
            pywfs_rnull_eval_compact(pool, nth_rnull, gemv_prec, lv, rn, lam_null, lam_l2, lam_mod);

            /* Single parallel barrier: Ap += w_comp, L_junc(p), L_amp(pc), exact double pAp */
            pywfs_pool_run(pool, nth_fft, pywfs_rn_cg_ap_task, &ca);
            double pAp = 0.0;
            for (int t = 0; t < nth_fft; t++) pAp += pool->reduce_buf[t][0];
            if (pAp <= 1e-20) break;

            ca.scalar_a = (float) (rz_old / pAp);
            pywfs_pool_run(pool, nth_fft, pywfs_rn_cg_upd_task, &ca);
            double rz_new = 0.0;
            for (int t = 0; t < nth_fft; t++) rz_new += pool->reduce_buf[t][0];
            if (rz_new < 1e-20) break;
            if (lv->cg_rel_tol2 > 0.0f && rz_new <= (double) lv->cg_rel_tol2 * rz_init) break;
            if (cg + 1 < n_cg && lv->stop_fn != NULL && lv->stop_fn(lv->stop_user))
            {
                lv->last_preempted = 1;
                break;
            }

            if (cg + 1 < n_cg)
            {
                ca.scalar_b = (float) (rz_new / rz_old);
                ca.gather_v = 1;
                pywfs_pool_run(pool, nth_fft, pywfs_rn_cg_p_task, &ca);
                for (int p = n_pup; p < npp; p++) rn->v_comp[p] = 0.0f;
            }
            rz_old = rz_new;
        }

        /* Parallel damped step guard + NaN safety + clamp [-12, 12] + zero-mean + unwrap pre-check */
        pywfs_pool_run(pool, nth_fft, pywfs_rn_step_norm_task, &ca);
        double sn2 = 0.0, snc2 = 0.0;
        int    any_nan = 0;
        for (int t = 0; t < nth_fft; t++)
        {
            sn2 += pool->reduce_buf[t][0];
            snc2 += pool->reduce_buf[t][1];
            if (pool->reduce_buf[t][2] != 0.0) any_nan = 1;
        }
        float step_rms = (float) sqrt(sn2 / (double) (n_pup > 0 ? n_pup : 1));
        float damp     = (step_rms > 1.5f) ? (1.5f / step_rms) : 1.0f;

        ca.scalar_a = damp;
        pywfs_pool_run(pool, nth_fft, pywfs_rn_step_apply_task, &ca);
        double psum        = 0.0;
        int    any_clamped = 0;
        for (int t = 0; t < nth_fft; t++)
        {
            psum += pool->reduce_buf[t][0];
            if (pool->reduce_buf[t][1] != 0.0) any_clamped = 1;
        }
        float mp           = (float) (psum / (double) (n_pup > 0 ? n_pup : 1));
        int   rphi_valid   = (track_this && !any_nan && !any_clamped) ? 1 : 0;

        ca.scalar_b      = mp;
        ca.track_rd      = rphi_valid;
        ca.do_unwrap_chk = lv->do_unwrap ? 1 : 0;
        pywfs_pool_run(pool, nth_fft, pywfs_rn_step_submean_task, &ca);
        int any_bad_unw = 0;
        for (int t = 0; t < nth_fft; t++)
        {
            if (pool->reduce_buf[t][0] != 0.0) any_bad_unw = 1;
        }
        if (any_bad_unw && lv->do_unwrap)
        {
            pywfs_level_unwrap_2d(lv, lv->phi_2d);
            has_r_phi = 0;
        }
        else
        {
            has_r_phi = rphi_valid;
        }
        lv->last_gn_done  = it + 1;
        lv->last_step_rms = step_rms;

        if (do_amp)
        {
            float  sc_rms = (float) sqrt(snc2 / (double) (n_pup > 0 ? n_pup : 1));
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

        if (lv->last_preempted)
        {
            break;
        }
        if (it + 1 < n_gn && !solve_amp && !any_nan && !any_clamped && !any_bad_unw)
        {
            if (lv->early_chi2_thr <= 0.0f && lv->early_step_tol > 0.0f &&
                step_rms <= lv->early_step_tol)
            {
                break;
            }
            if (lv->early_chi2_thr > 0.0f &&
                (lv->early_step_tol <= 0.0f || step_rms <= lv->early_step_tol))
            {
                pywfs_pool_run(pool, nth_fft, pywfs_build_ep_2d_task, lv);
                pywfs_level_run_prop_ex(pool, nth_fft, lv, 0, 1, flux, alpha, ron2, floor_ph, NULL,
                                        NULL);
                float c2_now = pywfs_level_compute_chi2(lv, ron2, floor_ph);
                if (isfinite(c2_now) && c2_now <= lv->early_chi2_thr)
                {
                    chi2_cached     = c2_now;
                    have_chi2_final = 1;
                    break;
                }
                early_fwd_done = 1;
            }
        }
    }

    if (chi2_out != NULL)
    {
        if (have_chi2_final)
        {
            *chi2_out = chi2_cached;
        }
        else if (!lv->last_preempted)
        {
            pywfs_pool_run(pool, nth_fft, pywfs_build_ep_2d_task, lv);
            pywfs_level_run_prop_ex(pool, nth_fft, lv, 0, 1, flux, alpha, ron2, floor_ph, NULL,
                                    NULL);
            if (use_alpha && fit_alpha_inner && lv->has_i_inc)
            {
                pywfs_level_update_alpha(lv, flux, ron2, floor_ph, 0.85f, &alpha);
            }
            *chi2_out = pywfs_level_compute_chi2(lv, ron2, floor_ph);
        }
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

    lv->ep_use_chi     = solve_amp ? 1 : 0;
    lv->last_gn_done   = 0;
    lv->last_cg_done   = 0;
    lv->last_step_rms  = 0.0f;
    lv->last_preempted = 0;

    float lam_mod_avg = 0.0f;
    if (lam_mod != NULL && rn->n_mode > 0)
    {
        double s = 0.0;
        for (int m = 0; m < rn->n_mode; m++) s += (double) lam_mod[m];
        lam_mod_avg = (float) (s / (double) (n_pup > 0 ? n_pup : 1));
    }

    int   early_fwd_done  = 0;
    int   have_chi2_final = 0;
    float chi2_cached     = 0.0f;

    for (int it = 0; it < n_gn; it++)
    {
        if (lv->stop_fn != NULL && lv->stop_fn(lv->stop_user))
        {
            lv->last_preempted = 1;
            break;
        }
        int do_amp     = (solve_amp && !(skip_amp_iter0 && it == 0));
        int need_fwd   = early_fwd_done ? 0 : (it > 0 || !reuse_first_fwd);
        early_fwd_done = 0;
        if (need_fwd)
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

        double rz_init = rz_old;
        for (int cg = 0; cg < n_cg; cg++)
        {
            if (rz_old < 1e-20) break;
            lv->last_cg_done++;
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
            if (lv->cg_rel_tol2 > 0.0f && rz_new <= (double) lv->cg_rel_tol2 * rz_init) break;
            if (cg + 1 < n_cg && lv->stop_fn != NULL && lv->stop_fn(lv->stop_user))
            {
                lv->last_preempted = 1;
                break;
            }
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
        lv->last_gn_done  = it + 1;
        lv->last_step_rms = step_rms;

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
        if (lv->last_preempted)
        {
            break;
        }
        if (it + 1 < n_gn && !solve_amp && step_rms <= 1.5f)
        {
            if (lv->early_chi2_thr <= 0.0f && lv->early_step_tol > 0.0f &&
                step_rms <= lv->early_step_tol)
            {
                break;
            }
            if (lv->early_chi2_thr > 0.0f &&
                (lv->early_step_tol <= 0.0f || step_rms <= lv->early_step_tol))
            {
                pywfs_level_build_ep(lv);
                pywfs_level_run_prop(pool, nth_fft, lv, 0, flux, alpha, ron2, floor_ph, NULL, NULL);
                float c2_now = pywfs_level_compute_chi2(lv, ron2, floor_ph);
                if (isfinite(c2_now) && c2_now <= lv->early_chi2_thr)
                {
                    chi2_cached     = c2_now;
                    have_chi2_final = 1;
                    break;
                }
                early_fwd_done = 1;
            }
        }
    }

    if (chi2_out != NULL)
    {
        if (have_chi2_final)
        {
            *chi2_out = chi2_cached;
        }
        else if (!lv->last_preempted)
        {
            pywfs_level_build_ep(lv);
            pywfs_level_run_prop(pool, nth_fft, lv, 0, flux, alpha, ron2, floor_ph, NULL, NULL);
            if (use_alpha && fit_alpha_inner && lv->has_i_inc)
            {
                pywfs_level_update_alpha(lv, flux, ron2, floor_ph, 0.85f, &alpha);
            }
            *chi2_out = pywfs_level_compute_chi2(lv, ron2, floor_ph);
        }
    }
    if (alpha_io != NULL) *alpha_io = alpha;
}
