// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    regime_validity.h
 * @brief   C-native empirical predictive-filter validity metrics:
 *          K x K Gram transfer-loss matrix, finite-sample merge test,
 *          anisotropic NNLS metric learning, complete-linkage intrinsic K*(eps),
 *          and 4-bandwidth causal OOS ladder.
 *
 * Shared by `eoflin_phys.c` (mkEOFPF) and `selflearn_core.c` (selflearn),
 * and reusable by offline telemetry analyzers in `milk-mltools`.
 */

#ifndef CACAO_AOLOOPCONTROL_PC_REGIME_VALIDITY_H
#define CACAO_AOLOOPCONTROL_PC_REGIME_VALIDITY_H

#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

#define RV_MAX_K   64
#define RV_MAX_DIM 16
#define RV_NB_BW   4 /* Bandwidth ladder multipliers: {0.5, 1.0, 2.0, inf} */

typedef struct
{
    double   bw_mult[RV_NB_BW]; /* Multipliers relative to base bw (<= 0 means inf/uniform) */
    double   mse_ema[RV_NB_BW]; /* Causal OOS EMA MSE per bandwidth */
    double   w_cur[RV_NB_BW];   /* Current normalized softmax/Hedge weights */
    double   n_eff;             /* Effective sample count */
    double   eta;               /* EMA decay factor (e.g. 0.995) */
    double   eff_bw_mult;       /* Effective blended bandwidth multiplier */
    uint32_t best_idx;          /* Index of lowest-MSE ladder entry */
} RV_BW_LADDER;

typedef struct
{
    uint32_t K;
    double   xfer_asym[RV_MAX_K * RV_MAX_K];   /* Delta_L(i -> j) / baseline_j */
    double   d_model[RV_MAX_K * RV_MAX_K];     /* Bias-corrected symmetric model distance */
    double   merge_ratio[RV_MAX_K * RV_MAX_K]; /* merge_bias / var_saved (< 1 => merge) */
    double   null_floor[RV_MAX_K * RV_MAX_K];  /* Expected finite-sample null transfer floor */
    int32_t  best_merge_i;                     /* Most redundant active pair (-1 if none) */
    int32_t  best_merge_j;
    double   best_merge_ratio;
    uint32_t intrinsic_k_2pct;                 /* Complete-linkage K*(eps=2%) */
    uint32_t intrinsic_k_5pct;                 /* Complete-linkage K*(eps=5%) */
} RV_XFER_RESULT;

/**
 * Compute K x K Gram-space transfer-loss matrix and merge ratios for a single
 * coupled multi-output block: W_k is [D x B] (row-major: row d, col b),
 * G_k is symmetric PSD [D x D] (row-major).
 *
 * @param K           Number of clusters (1..RV_MAX_K)
 * @param D           Feature dimension per output
 * @param B           Number of output modes in block
 * @param G_list      Array of K pointers to G_k [D*D] (NULL entry skips cluster)
 * @param W_list      Array of K pointers to solved W_k [D*B]
 * @param n_eff       Per-cluster effective frame count [K]
 * @param zoh2_sum    Per-cluster baseline sum-of-squares over all B modes [K]
 * @param resid_mse   Per-cluster per-frame per-mode residual MSE sigma_e^2 [K]
 * @param df_eff      Per-cluster effective degrees of freedom trace(G(G+lam I)^-1) [K]
 * @param min_n_eff   Minimum n_eff for a cluster to participate in transfer/merge
 * @param tau_corr    Autocorrelation time [frames] (>= 1.0) for effective N = n_eff / tau_corr
 * @param out         Output RV_XFER_RESULT struct
 */
void rv_gram_xfer_block(uint32_t             K,
                        uint32_t             D,
                        uint32_t             B,
                        const double *const *G_list,
                        const double *const *W_list,
                        const double        *n_eff,
                        const double        *zoh2_sum,
                        const double        *resid_mse,
                        const double        *df_eff,
                        double               min_n_eff,
                        double               tau_corr,
                        RV_XFER_RESULT      *out);

/**
 * Compute K x K Gram-space transfer-loss matrix and merge ratios for M independent
 * per-mode models (selflearn layout):
 *   G1 layout: G1[k * M * p * p + m * p * p + i * p + j]
 *   w1 layout: w1[k * M * p + m * p + i]
 */
void rv_gram_xfer_permode(uint32_t        K,
                          uint32_t        M,
                          uint32_t        p,
                          const double   *G1,
                          const double   *w1,
                          const double   *n_eff,
                          const double   *base_mse,
                          double          lam_ridge,
                          double          min_n_eff,
                          double          tau_corr,
                          RV_XFER_RESULT *out);

/**
 * Solve ridge system (G + lam * I) W = R (G is [D x D], R & W are [D x B])
 * via Cholesky, optionally returning exact df_eff = trace(G (G + lam * I)^-1).
 * Returns 0 on success, -1 on failure.
 */
int rv_cholesky_solve_ridge(uint32_t      D,
                            uint32_t      B,
                            const double *G,
                            const double *R,
                            double        lam,
                            double       *W_out,
                            double       *df_eff_out);

/**
 * Compute exact closed-form Gram merge ratio for one pair (i, j) by solving the
 * pooled system (G_i + G_j + lam_p * I) W_p = R_i + R_j.
 * Returns merge_bias / var_saved, or a large value (>1e6) if invalid.
 */
double rv_exact_pair_merge_ratio(uint32_t      D,
                                 uint32_t      B,
                                 const double *Gi,
                                 const double *Ri,
                                 const double *Wi,
                                 double        ni,
                                 double        sig2_i,
                                 double        df_i,
                                 const double *Gj,
                                 const double *Rj,
                                 const double *Wj,
                                 double        nj,
                                 double        sig2_j,
                                 double        df_j,
                                 double        lam_rel,
                                 double        tau_corr);

/**
 * Fit anisotropic non-negative metric weights s_a >= 0 so that:
 *   sum_a s_a^2 * (desc[i,a] - desc[j,a])^2 ~= D_model(i, j)
 * using Lawson-Hanson active-set NNLS with optional axis-group tying and
 * gentle ridge regularization toward prior_scale^2.
 *
 * @param K            Number of clusters/windows (<= RV_MAX_K)
 * @param dim          Descriptor dimensionality (1..RV_MAX_DIM)
 * @param desc         Flat [K * dim] descriptor array
 * @param d_model      Symmetric [K * K] empirical model distance matrix
 * @param pair_w       Optional [K * K] non-negative pair weights (NULL => uniform)
 * @param tie_group    Optional [dim] integer group IDs to tie axes (NULL => independent)
 * @param prior_scale  Optional [dim] prior scale vector (NULL => 1.0)
 * @param prior_ridge  Ridge pull toward prior_scale^2 (>= 0.0)
 * @param min_scale    Lower clamp on output scale[a] (>= 0.0)
 * @param max_scale    Upper clamp on output scale[a]
 * @param scale_out    Output [dim] calibrated scales s_a
 * @param r2_out       Optional output R^2 goodness-of-fit on weighted pairs
 * @return 0 on success, -1 if insufficient valid pairs
 */
int rv_fit_nnls_metric(uint32_t      K,
                       uint32_t      dim,
                       const double *desc,
                       const double *d_model,
                       const double *pair_w,
                       const int    *tie_group,
                       const double *prior_scale,
                       double        prior_ridge,
                       double        min_scale,
                       double        max_scale,
                       double       *scale_out,
                       double       *r2_out);

/**
 * Complete-linkage agglomerative clustering on symmetric K x K distance matrix:
 * returns minimum number of clusters K*(eps) such that every within-cluster pair
 * has d_model(i, j) <= eps.
 */
uint32_t rv_intrinsic_k(uint32_t K, const double *d_model, double eps);

/**
 * Initialize / update 4-bandwidth causal OOS ladder.
 */
void rv_bw_ladder_init(RV_BW_LADDER *lad, double eta);
void rv_bw_ladder_update(RV_BW_LADDER *lad, const double err2[RV_NB_BW], double temp_scale);

#ifdef __cplusplus
}
#endif

#endif /* CACAO_AOLOOPCONTROL_PC_REGIME_VALIDITY_H */
