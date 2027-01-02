// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    pywfs_fft_internal.h
 * @brief   Private cross-module declarations for the Cal-FFT-GN Pyramid WFS solver core
 *
 * Internal header shared across the pywfs_fft_*.c translation units; not installed.
 */

#ifndef PYWFS_FFT_INTERNAL_H
#define PYWFS_FFT_INTERNAL_H

#include "pywfs_fft_core.h"

/* ============================================================================
 * Propagation helpers (pywfs_fft_prop.c)
 * ============================================================================ */

#if defined(__AVX512F__)
void pywfs_level_run_fused5_2d_amp(
    pywfs_fft_pool_t  *pool,
    int                nth,
    pywfs_fft_level_t *lv,
    int                mode, /* 0=fwd+grad, 1=JtWJ */
    float              flux,
    float              alpha,
    float              ron2,
    float              floor_ph,
    const float       *src_phi_2d,
    const float       *src_chi_2d,
    float             *dst_phi_2d,
    float             *dst_chi_2d);

static inline void pywfs_level_run_fused5_2d(
    pywfs_fft_pool_t  *pool,
    int                nth,
    pywfs_fft_level_t *lv,
    int                mode, /* 0=fwd+grad, 1=JtWJ */
    float              flux,
    float              alpha,
    float              ron2,
    float              floor_ph,
    const float       *src_2d,
    float             *dst_2d)
{
    pywfs_level_run_fused5_2d_amp(pool, nth, lv, mode, flux, alpha, ron2, floor_ph, src_2d, NULL,
                                  dst_2d, NULL);
}
#endif /* __AVX512F__ */

void pywfs_level_iv_proj(
    const pywfs_fft_level_t *lv,
    float                    flux,
    float                    ron2,
    double                  *num_out,
    double                  *d1_out,
    double                  *d0_out);

/* Zero-FFT refresh of I_hat, inv_v, wbuf, wc_re, wc_im from pre-staged unit-flux (Ew, I_coh)
 * after a new frame Y_col has been packed (exact parity with forward pass3, osamp=1/2, AVX512/scalar). */
void pywfs_level_refresh_from_icoh(
    pywfs_fft_pool_t  *pool,
    int                nth,
    pywfs_fft_level_t *lv,
    float              flux,
    float              alpha,
    float              ron2,
    float              floor_ph);

/* ============================================================================
 * Unwrap, Laplacian & 2D pupil tasks (pywfs_fft_solve_lap.c)
 * ============================================================================ */

void pywfs_level_unwrap_compact(const pywfs_fft_level_t *lv, float *phi);

static inline void pywfs_level_add_reg(
    const pywfs_fft_level_t *lv,
    const float *__restrict x,
    float *__restrict y,
    float lam_lap,
    float lam_l2)
{
    const int      n_pup = lv->n_pup;
    const uint8_t *nc    = lv->nbr_cnt;
    const int32_t *ni    = lv->nbr_idx;
    for (int p = 0; p < n_pup; p++)
    {
        float          xp  = x[p];
        int            cnt = nc[p];
        float          acc = 0.0f;
        const int32_t *nb  = ni + p * PYWFS_FFT_MAX_NBR;
        for (int k = 0; k < cnt; k++)
        {
            acc += xp - x[nb[k]];
        }
        y[p] += lam_lap * acc + lam_l2 * xp;
    }
}

#if defined(__AVX512F__)
void pywfs_level_unwrap_2d(const pywfs_fft_level_t *lv, float *phi_2d);

void pywfs_build_ep_2d_task(int tid, int nth, void *varg);

/* Parallel AVX-512 masked 4-neighbor same-island Laplacian + fused dot(x, y) */
typedef struct
{
    pywfs_fft_level_t *lv;
    pywfs_fft_pool_t  *pool;
    const float       *x;
    float             *y;
    float              lam_lap;
    float              lam_l2;
} pywfs_reg2d_arg_t;

void pywfs_reg2d_and_dot_task(int tid, int nth, void *varg);
#endif /* __AVX512F__ */

/* ============================================================================
 * Modal GEMV task shared with R_null (pywfs_fft_ctx.c)
 * ============================================================================ */

#if defined(__AVX512F__)
typedef struct
{
    const uint16_t *mat_f16;
    const float    *row_scale;
    const float    *x;
    float          *y;
    int             n_rows;
    int             n_cols_pad;
} pywfs_gemv_f16_arg_t;

void pywfs_gemv_f16_task(int tid, int nth, void *varg);
#endif /* __AVX512F__ */

#if defined(__AVX512F__) && defined(__AVX512BF16__)
typedef struct
{
    const uint16_t *mat_bf16;
    const uint16_t *x_bf16;
    float          *y;
    int             n_rows;
    int             n_cols_pad;
} pywfs_gemv_bf16_arg_t;

void pywfs_gemv_bf16_task(int tid, int nth, void *varg);
#endif /* __AVX512F__ && __AVX512BF16__ */

/* ============================================================================
 * R_null warm-start & modal floor helpers (pywfs_fft_rnull.c)
 * ============================================================================ */

void pywfs_branch_safe_warmstart(
    const pywfs_fft_level_t *lv,
    float                   *phi,
    float                   *tmp,
    int                      n_jacobi);

int pywfs_rnull_compute_modal_floor(
    pywfs_rnull_t *rn,
    float          flux,
    float          coh_s,
    float          ron_e,
    float          lam_l2,
    float          faint_noise_max_rad);

#endif /* PYWFS_FFT_INTERNAL_H */
