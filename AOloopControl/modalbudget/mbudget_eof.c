// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    mbudget_eof.c
 * @brief   Cached frequency-domain EOF filter responses (Translation [Self,Dx,Dy] +
 *          low-order coupled core, and Block/Diagonal EOF) via BLAS SGEMM + fast
 *          per-slice cross-mode EOF white-noise covariance updates.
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

#include "AOloopControl/modalbudget/mbudget_internal.h"

MILK_COLD int mbudget_eof_init(MBUDGET_EOF_CACHE *eof,
                               uint32_t           nbmode,
                               const MBUDGET_GEOM *g,
                               uint32_t           p_lut_cap)
{
    memset(eof, 0, sizeof(*eof));
    eof->nbmode    = nbmode;
    eof->nf_comb   = g->nf_comb;
    eof->nf_pad    = g->nf_pad;
    eof->p_lut_cap = (p_lut_cap >= 8u && p_lut_cap <= MBUDGET_MAX_PF_TAPS) ? p_lut_cap : 32u;

    const size_t n_spec = (size_t) nbmode * g->nf_pad;
    const size_t n_lut  = (size_t) eof->p_lut_cap * g->nf_pad;
    eof->exps_re        = (float *) mbudget_alloc_aligned(sizeof(float) * n_lut);
    eof->exps_im        = (float *) mbudget_alloc_aligned(sizeof(float) * n_lut);
    eof->f_mm_re        = (float *) mbudget_alloc_aligned(sizeof(float) * n_spec);
    eof->f_mm_im        = (float *) mbudget_alloc_aligned(sizeof(float) * n_spec);
    eof->w_gx_re        = (float *) mbudget_alloc_aligned(sizeof(float) * n_spec);
    eof->w_gx_im        = (float *) mbudget_alloc_aligned(sizeof(float) * n_spec);
    eof->w_gy_re        = (float *) mbudget_alloc_aligned(sizeof(float) * n_spec);
    eof->w_gy_im        = (float *) mbudget_alloc_aligned(sizeof(float) * n_spec);
    if (!eof->exps_re || !eof->exps_im || !eof->f_mm_re || !eof->f_mm_im || !eof->w_gx_re ||
        !eof->w_gx_im || !eof->w_gy_re || !eof->w_gy_im)
    {
        mbudget_eof_free(eof);
        return -1;
    }

    for (uint32_t p = 0u; p < eof->p_lut_cap; p++)
    {
        for (uint32_t k = 0u; k < g->nf_comb; k++)
        {
            double ang                            = (double) g->w_comb[k] * (double) p;
            eof->exps_re[(size_t) p * g->nf_pad + k] = (float) cos(ang);
            eof->exps_im[(size_t) p * g->nf_pad + k] = (float) (-sin(ang));
        }
    }
    return 0;
}

MILK_COLD void mbudget_eof_free(MBUDGET_EOF_CACHE *eof)
{
    if (eof == NULL)
    {
        return;
    }
    mbudget_free_aligned(eof->exps_re);
    mbudget_free_aligned(eof->exps_im);
    mbudget_free_aligned(eof->f_mm_re);
    mbudget_free_aligned(eof->f_mm_im);
    mbudget_free_aligned(eof->w_gx_re);
    mbudget_free_aligned(eof->w_gx_im);
    mbudget_free_aligned(eof->w_gy_re);
    mbudget_free_aligned(eof->w_gy_im);
    mbudget_free_aligned(eof->col_idx);
    mbudget_free_aligned(eof->dx_off);
    mbudget_free_aligned(eof->dy_off);
    mbudget_free_aligned(eof->f_lo_off2);
    mbudget_free_aligned(eof->f_blk_off2);
    memset(eof, 0, sizeof(*eof));
}

/* Compute out[M x nf_pad] = W[M x P] * E[P x nf_pad] using BLAS SGEMM (with SIMD fallback) */
static void sgemm_mode_freq(const float *W,
                            uint32_t     w_ld,
                            const float *E,
                            uint32_t     M,
                            uint32_t     P,
                            uint32_t     nf_comb,
                            uint32_t     nf_pad,
                            float       *out)
{
#ifdef HAVE_BLAS
    cblas_sgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, (int) M, (int) nf_comb, (int) P, 1.0f,
                W, (int) w_ld, E, (int) nf_pad, 0.0f, out, (int) nf_pad);
#else
#    pragma omp parallel for schedule(static)
    for (uint32_t m = 0u; m < M; m++)
    {
        const float *wm = &W[(size_t) m * w_ld];
        float       *om = &out[(size_t) m * nf_pad];
        memset(om, 0, sizeof(float) * nf_comb);
        for (uint32_t p = 0u; p < P; p++)
        {
            float        wp = wm[p];
            const float *ep = &E[(size_t) p * nf_pad];
#    pragma omp simd
            for (uint32_t k = 0u; k < nf_comb; k++)
            {
                om[k] += wp * ep[k];
            }
        }
    }
#endif
}

MILK_COLD int mbudget_eof_update(MBUDGET_EOF_CACHE *eof,
                                 const MBUDGET_GEOM *g,
                                 const float       *pfmat,
                                 uint32_t           pfmat_stride,
                                 int                pf_trans,
                                 uint32_t           p_ord,
                                 uint32_t           block_size,
                                 const float       *pfmat_trans,
                                 uint32_t           trans_k,
                                 const float       *pfmat_lo,
                                 uint32_t           n_lo)
{
    if (pfmat == NULL || pfmat_stride == 0u || p_ord == 0u)
    {
        eof->ready = 0;
        return 0;
    }

    const uint32_t M       = eof->nbmode;
    const uint32_t nf_comb = eof->nf_comb;
    const uint32_t nf_pad  = eof->nf_pad;
    if (p_ord > eof->p_lut_cap)
    {
        /* Grow exp LUT if needed */
        uint32_t new_cap = (p_ord <= MBUDGET_MAX_PF_TAPS) ? p_ord : MBUDGET_MAX_PF_TAPS;
        float   *nr      = (float *) mbudget_alloc_aligned(sizeof(float) * (size_t) new_cap * nf_pad);
        float   *ni      = (float *) mbudget_alloc_aligned(sizeof(float) * (size_t) new_cap * nf_pad);
        if (!nr || !ni)
        {
            mbudget_free_aligned(nr);
            mbudget_free_aligned(ni);
            return -1;
        }
        for (uint32_t p = 0u; p < new_cap; p++)
        {
            for (uint32_t k = 0u; k < nf_comb; k++)
            {
                double ang                = (double) g->w_comb[k] * (double) p;
                nr[(size_t) p * nf_pad + k] = (float) cos(ang);
                ni[(size_t) p * nf_pad + k] = (float) (-sin(ang));
            }
        }
        mbudget_free_aligned(eof->exps_re);
        mbudget_free_aligned(eof->exps_im);
        eof->exps_re   = nr;
        eof->exps_im   = ni;
        eof->p_lut_cap = new_cap;
        if (p_ord > new_cap) p_ord = new_cap;
    }

    eof->pf_trans   = (pf_trans && pfmat_stride >= 3u * p_ord) ? 1 : 0;
    eof->p_ord      = p_ord;
    eof->block_size = (block_size >= 1u) ? block_size : 1u;
    eof->n_lo       = 0u;
    eof->trans_k    = 0u;

    if (eof->pf_trans)
    {
        /* Self [0..P-1], Gx [P..2P-1], Gy [2P..3P-1] directly via 6 fast SGEMM calls! */
        sgemm_mode_freq(pfmat, pfmat_stride, eof->exps_re, M, p_ord, nf_comb, nf_pad, eof->f_mm_re);
        sgemm_mode_freq(pfmat, pfmat_stride, eof->exps_im, M, p_ord, nf_comb, nf_pad, eof->f_mm_im);
        sgemm_mode_freq(pfmat + p_ord, pfmat_stride, eof->exps_re, M, p_ord, nf_comb, nf_pad,
                        eof->w_gx_re);
        sgemm_mode_freq(pfmat + p_ord, pfmat_stride, eof->exps_im, M, p_ord, nf_comb, nf_pad,
                        eof->w_gx_im);
        sgemm_mode_freq(pfmat + 2u * p_ord, pfmat_stride, eof->exps_re, M, p_ord, nf_comb, nf_pad,
                        eof->w_gy_re);
        sgemm_mode_freq(pfmat + 2u * p_ord, pfmat_stride, eof->exps_im, M, p_ord, nf_comb, nf_pad,
                        eof->w_gy_im);

        /* Optional diagonal tail beyond 3*P */
        uint32_t dtail = (pfmat_stride > 3u * p_ord) ? (pfmat_stride - 3u * p_ord) : 0u;
        if (dtail > 0u)
        {
            for (uint32_t m = 0u; m < M; m++)
            {
                const float *tail = &pfmat[(size_t) m * pfmat_stride + 3u * p_ord];
                float       *fr   = &eof->f_mm_re[(size_t) m * nf_pad];
                float       *fi   = &eof->f_mm_im[(size_t) m * nf_pad];
                for (uint32_t t = 0u; t < dtail; t++)
                {
                    float wv = tail[t];
                    if (fabsf(wv) < 1.0e-12f) continue;
                    double lag = (double) (p_ord + t);
                    for (uint32_t k = 0u; k < nf_comb; k++)
                    {
                        double ang = (double) g->w_comb[k] * lag;
                        fr[k]     += wv * (float) cos(ang);
                        fi[k]     -= wv * (float) sin(ang);
                    }
                }
            }
        }

        /* Sparse translation operators [3, M, K]: plane 0 = col_idx, plane 1 = dx_w, plane 2 = dy_w */
        if (pfmat_trans != NULL && trans_k > 0u)
        {
            size_t mk = (size_t) M * trans_k;
            if (trans_k > eof->trans_k_cap || !eof->col_idx || !eof->dx_off || !eof->dy_off)
            {
                mbudget_free_aligned(eof->col_idx);
                mbudget_free_aligned(eof->dx_off);
                mbudget_free_aligned(eof->dy_off);
                eof->col_idx     = (uint32_t *) mbudget_alloc_aligned(sizeof(uint32_t) * mk);
                eof->dx_off      = (float *) mbudget_alloc_aligned(sizeof(float) * mk);
                eof->dy_off      = (float *) mbudget_alloc_aligned(sizeof(float) * mk);
                eof->trans_k_cap = (eof->col_idx && eof->dx_off && eof->dy_off) ? trans_k : 0u;
            }
            if (eof->col_idx && eof->dx_off && eof->dy_off)
            {
                const float *p_col = pfmat_trans;
                const float *p_dx  = pfmat_trans + mk;
                const float *p_dy  = pfmat_trans + 2u * mk;
                for (uint32_t m = 0u; m < M; m++)
                {
                    float dx_s = 0.0f;
                    float dy_s = 0.0f;
                    for (uint32_t q = 0u; q < trans_k; q++)
                    {
                        size_t   idx = (size_t) m * trans_k + q;
                        long     cj  = lroundf(p_col[idx]);
                        uint32_t j   = (cj < 0) ? 0u : ((cj >= (long) M) ? (M - 1u) : (uint32_t) cj);
                        float    dxv = isfinite(p_dx[idx]) ? p_dx[idx] : 0.0f;
                        float    dyv = isfinite(p_dy[idx]) ? p_dy[idx] : 0.0f;
                        eof->col_idx[idx] = j;
                        if (j == m)
                        {
                            dx_s             += dxv;
                            dy_s             += dyv;
                            eof->dx_off[idx]  = 0.0f;
                            eof->dy_off[idx]  = 0.0f;
                        }
                        else
                        {
                            eof->dx_off[idx] = dxv;
                            eof->dy_off[idx] = dyv;
                        }
                    }
                    if (dx_s != 0.0f || dy_s != 0.0f)
                    {
                        float       *fr  = &eof->f_mm_re[(size_t) m * nf_pad];
                        float       *fi  = &eof->f_mm_im[(size_t) m * nf_pad];
                        const float *gxr = &eof->w_gx_re[(size_t) m * nf_pad];
                        const float *gxi = &eof->w_gx_im[(size_t) m * nf_pad];
                        const float *gyr = &eof->w_gy_re[(size_t) m * nf_pad];
                        const float *gyi = &eof->w_gy_im[(size_t) m * nf_pad];
#pragma omp simd
                        for (uint32_t k = 0u; k < nf_comb; k++)
                        {
                            fr[k] += dx_s * gxr[k] + dy_s * gyr[k];
                            fi[k] += dx_s * gxi[k] + dy_s * gyi[k];
                        }
                    }
                }
                eof->trans_k = trans_k;
            }
        }

        /* Optional low-order coupled core pfmat_lo [n_lo, P * n_lo] (layout [m, k*n_lo + j]) */
        if (pfmat_lo != NULL && n_lo >= 2u && n_lo <= MBUDGET_MAX_LO_MODES && n_lo <= M)
        {
            if (n_lo > eof->n_lo_cap || eof->f_lo_off2 == NULL)
            {
                mbudget_free_aligned(eof->f_lo_off2);
                eof->f_lo_off2 = (float *) mbudget_alloc_aligned(
                    sizeof(float) * (size_t) n_lo * n_lo * nf_pad);
                eof->n_lo_cap = (eof->f_lo_off2 != NULL) ? n_lo : 0u;
            }
            if (eof->f_lo_off2 != NULL)
            {
                const uint32_t lo_row_len = n_lo * p_ord;
                for (uint32_t m = 0u; m < n_lo; m++)
                {
                    const float *lrow = &pfmat_lo[(size_t) m * lo_row_len];
                    for (uint32_t j = 0u; j < n_lo; j++)
                    {
                        float *out_mj = &eof->f_lo_off2[((size_t) m * n_lo + j) * nf_pad];
                        for (uint32_t k = 0u; k < nf_comb; k++)
                        {
                            float re = 0.0f;
                            float im = 0.0f;
                            for (uint32_t p = 0u; p < p_ord; p++)
                            {
                                float wv = lrow[(size_t) p * n_lo + j];
                                re      += wv * eof->exps_re[(size_t) p * nf_pad + k];
                                im      += wv * eof->exps_im[(size_t) p * nf_pad + k];
                            }
                            if (j == m)
                            {
                                eof->f_mm_re[(size_t) m * nf_pad + k] += re;
                                eof->f_mm_im[(size_t) m * nf_pad + k] += im;
                                out_mj[k]                              = 0.0f;
                            }
                            else
                            {
                                out_mj[k] = re * re + im * im;
                            }
                        }
                    }
                }
                eof->n_lo = n_lo;
            }
        }
    }
    else
    {
        /* Block-EOF or Diagonal-EOF: pfmat [M x stride], stride >= P*B */
        uint32_t b = (block_size >= 1u && pfmat_stride >= p_ord * block_size) ? block_size : 1u;
        uint32_t pb = p_ord * b;
        uint32_t dtail = (pfmat_stride > pb) ? (pfmat_stride - pb) : 0u;
        eof->block_size = b;

        memset(eof->w_gx_re, 0, sizeof(float) * (size_t) M * nf_pad);
        memset(eof->w_gx_im, 0, sizeof(float) * (size_t) M * nf_pad);
        memset(eof->w_gy_re, 0, sizeof(float) * (size_t) M * nf_pad);
        memset(eof->w_gy_im, 0, sizeof(float) * (size_t) M * nf_pad);

        if (b > 1u)
        {
            if (b > eof->blk_cap || eof->f_blk_off2 == NULL)
            {
                mbudget_free_aligned(eof->f_blk_off2);
                eof->f_blk_off2 =
                    (float *) mbudget_alloc_aligned(sizeof(float) * (size_t) M * b * nf_pad);
                eof->blk_cap = (eof->f_blk_off2 != NULL) ? b : 0u;
            }
        }

#pragma omp parallel for schedule(static)
        for (uint32_t m = 0u; m < M; m++)
        {
            uint32_t     blk     = m / b;
            uint32_t     s0      = blk * b;
            uint32_t     bs      = (s0 + b <= M) ? b : (M - s0);
            uint32_t     local_m = m - s0;
            const float *row     = &pfmat[(size_t) m * pfmat_stride];
            float       *fmr     = &eof->f_mm_re[(size_t) m * nf_pad];
            float       *fmi     = &eof->f_mm_im[(size_t) m * nf_pad];

            for (uint32_t j = 0u; j < bs; j++)
            {
                float *off2 = (eof->f_blk_off2 != NULL)
                                  ? &eof->f_blk_off2[((size_t) m * b + j) * nf_pad]
                                  : NULL;
                for (uint32_t k = 0u; k < nf_comb; k++)
                {
                    float re = 0.0f;
                    float im = 0.0f;
                    for (uint32_t p = 0u; p < p_ord; p++)
                    {
                        float wv = row[(size_t) p * b + j];
                        re      += wv * eof->exps_re[(size_t) p * nf_pad + k];
                        im      += wv * eof->exps_im[(size_t) p * nf_pad + k];
                    }
                    if (j == local_m)
                    {
                        for (uint32_t t = 0u; t < dtail; t++)
                        {
                            float wv = row[pb + t];
                            if (fabsf(wv) < 1.0e-12f) continue;
                            double ang = (double) g->w_comb[k] * (double) (p_ord + t);
                            re        += wv * (float) cos(ang);
                            im        -= wv * (float) sin(ang);
                        }
                        fmr[k] = re;
                        fmi[k] = im;
                        if (off2 != NULL) off2[k] = 0.0f;
                    }
                    else if (off2 != NULL)
                    {
                        off2[k] = re * re + im * im;
                    }
                }
            }
        }
    }

    eof->ready = 1;
    return 0;
}

MILK_HOT void mbudget_eof_update_xnoise_coeffs(const MBUDGET_EOF_CACHE *eof,
                                               const float *MILK_RESTRICT nvar,
                                               float *MILK_RESTRICT       cxx_out,
                                               float *MILK_RESTRICT       cyy_out,
                                               float *MILK_RESTRICT       cxy_out,
                                               int                        n_threads)
{
    const uint32_t M = eof->nbmode;
    if (!eof->ready || !eof->pf_trans || eof->trans_k == 0u || eof->col_idx == NULL)
    {
        memset(cxx_out, 0, sizeof(float) * M);
        memset(cyy_out, 0, sizeof(float) * M);
        memset(cxy_out, 0, sizeof(float) * M);
        return;
    }
    const uint32_t                 K   = eof->trans_k;
    const uint32_t *MILK_RESTRICT  col = eof->col_idx;
    const float *MILK_RESTRICT     dx  = eof->dx_off;
    const float *MILK_RESTRICT     dy  = eof->dy_off;

#pragma omp parallel for schedule(static) num_threads(n_threads) if (parallel : n_threads > 1)
    for (uint32_t m = 0u; m < M; m++)
    {
        const uint32_t *cm  = &col[(size_t) m * K];
        const float    *dxm = &dx[(size_t) m * K];
        const float    *dym = &dy[(size_t) m * K];
        float           cxx = 0.0f;
        float           cyy = 0.0f;
        float           cxy = 0.0f;
#pragma omp simd reduction(+ : cxx, cyy, cxy)
        for (uint32_t q = 0u; q < K; q++)
        {
            float nv = nvar[cm[q]];
            float xv = dxm[q];
            float yv = dym[q];
            cxx     += xv * xv * nv;
            cyy     += yv * yv * nv;
            cxy     += xv * yv * nv;
        }
        cxx_out[m] = cxx;
        cyy_out[m] = cyy;
        cxy_out[m] = cxy;
    }
}
