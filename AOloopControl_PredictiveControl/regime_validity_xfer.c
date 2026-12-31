// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    regime_validity_xfer.c
 * @brief   K x K Gram-space transfer-loss matrices (block and per-mode)
 *          and exact pooled-solve pair merge ratio test.
 */

#ifdef _OPENMP
#    include <omp.h>
#endif
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "AOloopControl_PredictiveControl/regime_validity_internal.h"

static double quad_trace_diff_block(uint32_t      D,
                                    uint32_t      B,
                                    const double *Wi,
                                    const double *Wj,
                                    const double *Gj,
                                    double       *dW_buf,
                                    double       *GdW_buf)
{
    size_t db = (size_t) D * B;
    for (size_t q = 0; q < db; q++)
    {
        dW_buf[q] = Wi[q] - Wj[q];
    }
    /* Compute tr(dW^T G_j dW) = sum_{d,b} dW[d,b] * (G_j dW)[d,b] */
    double tr = 0.0;
    for (uint32_t r = 0; r < D; r++)
    {
        const double *gr  = Gj + (size_t) r * D;
        double       *out = GdW_buf + (size_t) r * B;
        memset(out, 0, sizeof(double) * B);
        for (uint32_t c = 0; c < D; c++)
        {
            double        g_rc = gr[c];
            const double *dwc  = dW_buf + (size_t) c * B;
            for (uint32_t b = 0; b < B; b++)
            {
                out[b] += g_rc * dwc[b];
            }
        }
        const double *dwr = dW_buf + (size_t) r * B;
        for (uint32_t b = 0; b < B; b++)
        {
            tr += dwr[b] * out[b];
        }
    }
    return (rv_isfinite_d(tr) && tr > 0.0) ? tr : 0.0;
}

static void rv_finalize_xfer(uint32_t        K,
                             const uint8_t  *valid,
                             const double   *tr_ij,
                             const double   *n_eff,
                             const double   *zoh2_sum,
                             const double   *resid_mse,
                             const double   *df_eff,
                             uint32_t        B,
                             double          tau_corr,
                             RV_XFER_RESULT *out)
{
    double tau = (tau_corr >= 1.0) ? tau_corr : 1.0;

    out->K                = K;
    out->best_merge_i     = -1;
    out->best_merge_j     = -1;
    out->best_merge_ratio = 1.0e30;

    for (uint32_t i = 0; i < K; i++)
    {
        for (uint32_t j = 0; j < K; j++)
        {
            size_t idx = (size_t) i * K + j;
            if (i == j || !valid[i] || !valid[j])
            {
                out->xfer_asym[idx]   = 0.0;
                out->null_floor[idx]  = 0.0;
                out->d_model[idx]     = 0.0;
                out->merge_ratio[idx] = (i == j) ? 0.0 : 1.0e30;
                continue;
            }
            double denom_j = (zoh2_sum[j] > 1.0e-30) ? zoh2_sum[j] : 1.0e-30;
            double xfer    = tr_ij[idx] / denom_j;
            out->xfer_asym[idx] = rv_isfinite_d(xfer) ? xfer : 0.0;

            /* Finite-sample null expectation for Delta_L(i -> j) */
            double zoh_mse_j = denom_j / (fmax(n_eff[j], 1.0) * (double) B);
            double sig_rat_j = (zoh_mse_j > 1.0e-30) ? (resid_mse[j] / zoh_mse_j) : 0.0;
            double nf        = tau * sig_rat_j * (df_eff[i] / fmax(n_eff[i], 1.0) +
                                                  df_eff[j] / fmax(n_eff[j], 1.0));
            out->null_floor[idx] = (rv_isfinite_d(nf) && nf > 0.0) ? nf : 0.0;
        }
    }

    for (uint32_t i = 0; i < K; i++)
    {
        for (uint32_t j = i + 1u; j < K; j++)
        {
            size_t ij = (size_t) i * K + j;
            size_t ji = (size_t) j * K + i;
            if (!valid[i] || !valid[j])
            {
                out->d_model[ij]     = 0.0;
                out->d_model[ji]     = 0.0;
                out->merge_ratio[ij] = 1.0e30;
                out->merge_ratio[ji] = 1.0e30;
                continue;
            }
            double sym_raw = 0.5 * (out->xfer_asym[ij] + out->xfer_asym[ji]);
            double sym_nf  = 0.5 * (out->null_floor[ij] + out->null_floor[ji]);
            double dm      = sym_raw - sym_nf;
            if (dm < 0.0 || !rv_isfinite_d(dm))
            {
                dm = 0.0;
            }
            out->d_model[ij] = dm;
            out->d_model[ji] = dm;

            /* Variational closed-form merge bias upper bound using W_p = (ni Wi + nj Wj)/(ni+nj):
             *   Q(W_p) = (nj^2 * tr(dW^T Gi dW) + ni^2 * tr(dW^T Gj dW)) / (ni + nj)^2
             * tr_ij[ji]=tr((Wj-Wi)^T Gi (Wj-Wi)), tr_ij[ij]=tr((Wi-Wj)^T Gj (Wi-Wj)). */
            double ni   = fmax(n_eff[i], 1.0);
            double nj   = fmax(n_eff[j], 1.0);
            double nsum = ni + nj;
            double mb   = (nj * nj * tr_ij[ji] + ni * ni * tr_ij[ij]) /
                          (nsum * nsum * nsum * (double) B);
            double sig2 = 0.5 * (resid_mse[i] + resid_mse[j]);
            double df_m = 0.5 * (df_eff[i] + df_eff[j]);
            double vsav = tau * sig2 * df_m / nsum;
            double mrat = (vsav > 1.0e-30) ? (mb / vsav) : 1.0e30;
            if (!rv_isfinite_d(mrat))
            {
                mrat = 1.0e30;
            }
            out->merge_ratio[ij] = mrat;
            out->merge_ratio[ji] = mrat;
            if (mrat < out->best_merge_ratio)
            {
                out->best_merge_ratio = mrat;
                out->best_merge_i     = (int32_t) i;
                out->best_merge_j     = (int32_t) j;
            }
        }
    }

    /* Intrinsic K*(eps) over valid clusters */
    uint32_t n_val = 0u;
    uint32_t vmap[RV_MAX_K];
    for (uint32_t i = 0; i < K; i++)
    {
        if (valid[i])
        {
            vmap[n_val++] = i;
        }
    }
    if (n_val <= 1u)
    {
        out->intrinsic_k_2pct = n_val;
        out->intrinsic_k_5pct = n_val;
    }
    else
    {
        double sub_d[RV_MAX_K * RV_MAX_K];
        for (uint32_t a = 0; a < n_val; a++)
        {
            for (uint32_t b = 0; b < n_val; b++)
            {
                sub_d[(size_t) a * n_val + b] = out->d_model[(size_t) vmap[a] * K + vmap[b]];
            }
        }
        out->intrinsic_k_2pct = rv_intrinsic_k(n_val, sub_d, 0.02);
        out->intrinsic_k_5pct = rv_intrinsic_k(n_val, sub_d, 0.05);
    }
}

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
                        RV_XFER_RESULT      *out)
{
    if (out == NULL)
    {
        return;
    }
    memset(out, 0, sizeof(*out));
    out->best_merge_i     = -1;
    out->best_merge_j     = -1;
    out->best_merge_ratio = 1.0e30;
    if (K == 0u || D == 0u || B == 0u || G_list == NULL || W_list == NULL || n_eff == NULL ||
        zoh2_sum == NULL || resid_mse == NULL || df_eff == NULL)
    {
        return;
    }
    if (K > RV_MAX_K)
    {
        K = RV_MAX_K;
    }

    uint8_t valid[RV_MAX_K];
    for (uint32_t k = 0; k < K; k++)
    {
        valid[k] = (G_list[k] != NULL && W_list[k] != NULL && n_eff[k] >= min_n_eff &&
                    zoh2_sum[k] > 1.0e-30)
                       ? 1u
                       : 0u;
    }

    double  tr_ij[RV_MAX_K * RV_MAX_K];
    memset(tr_ij, 0, sizeof(tr_ij));
    size_t  db      = (size_t) D * B;
    double *dW_buf  = (double *) malloc(sizeof(double) * db);
    double *GdW_buf = (double *) malloc(sizeof(double) * db);
    if (dW_buf != NULL && GdW_buf != NULL)
    {
        for (uint32_t i = 0; i < K; i++)
        {
            if (!valid[i])
            {
                continue;
            }
            for (uint32_t j = 0; j < K; j++)
            {
                if (i == j || !valid[j])
                {
                    continue;
                }
                tr_ij[(size_t) i * K + j] =
                    quad_trace_diff_block(D, B, W_list[i], W_list[j], G_list[j], dW_buf, GdW_buf);
            }
        }
    }
    free(dW_buf);
    free(GdW_buf);

    rv_finalize_xfer(K, valid, tr_ij, n_eff, zoh2_sum, resid_mse, df_eff, B, tau_corr, out);
}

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
                          RV_XFER_RESULT *out)
{
    if (out == NULL)
    {
        return;
    }
    memset(out, 0, sizeof(*out));
    out->best_merge_i     = -1;
    out->best_merge_j     = -1;
    out->best_merge_ratio = 1.0e30;
    if (K == 0u || M == 0u || p == 0u || G1 == NULL || w1 == NULL || n_eff == NULL ||
        base_mse == NULL)
    {
        return;
    }
    if (K > RV_MAX_K)
    {
        K = RV_MAX_K;
    }

    size_t  mp  = (size_t) M * p;
    size_t  mpp = (size_t) M * p * p;
    uint8_t valid[RV_MAX_K];
    double  zoh2_sum[RV_MAX_K];
    double  resid_mse[RV_MAX_K];
    double  df_eff[RV_MAX_K];
    memset(zoh2_sum, 0, sizeof(zoh2_sum));
    memset(resid_mse, 0, sizeof(resid_mse));
    memset(df_eff, 0, sizeof(df_eff));

    double lam = (lam_ridge > 1.0e-12) ? lam_ridge : 1.0e-12;
    for (uint32_t k = 0; k < K; k++)
    {
        valid[k] = (n_eff[k] >= min_n_eff && base_mse[k] > 1.0e-30) ? 1u : 0u;
        if (!valid[k])
        {
            continue;
        }
        zoh2_sum[k]  = n_eff[k] * (double) M * base_mse[k];
        resid_mse[k] = base_mse[k];
        /* Approximate per-mode average ridge df_eff using diagonal trace(G)/(trace(G)+p*lam) * p
         * (fast O(M*p), accurate for standardized selflearn regressors). */
        const double *Gk = G1 + (size_t) k * mpp;
        double        df_sum = 0.0;
        for (uint32_t m = 0; m < M; m++)
        {
            const double *Gkm = Gk + (size_t) m * p * p;
            for (uint32_t d = 0; d < p; d++)
            {
                double gdd = Gkm[(size_t) d * p + d];
                if (gdd > 0.0)
                {
                    df_sum += gdd / (gdd + lam);
                }
            }
        }
        df_eff[k] = df_sum / (double) M;
    }

    double tr_ij[RV_MAX_K * RV_MAX_K];
    memset(tr_ij, 0, sizeof(tr_ij));

    uint32_t n_pairs = K * K;
#ifdef _OPENMP
    int nt_rv = omp_get_max_threads();
    if (nt_rv > 4)
    {
        nt_rv = 4;
    }
#    pragma omp parallel for schedule(dynamic) num_threads(nt_rv) if (nt_rv > 1 && K >= 3u && \
                                                                      M >= 32u)
#endif
    for (uint32_t ij = 0; ij < n_pairs; ij++)
    {
        uint32_t i = ij / K;
        uint32_t j = ij % K;
        if (i == j || !valid[i] || !valid[j])
        {
            continue;
        }
        double  dw_stack[64];
        double *dw_heap = (p > 64u) ? (double *) malloc(sizeof(double) * p) : NULL;
        double *dw_ptr  = (p > 64u) ? dw_heap : dw_stack;
        if (dw_ptr == NULL)
        {
            continue;
        }
        const double *wi = w1 + (size_t) i * mp;
        const double *wj = w1 + (size_t) j * mp;
        const double *Gj = G1 + (size_t) j * mpp;
        double        tr = 0.0;
        for (uint32_t m = 0; m < M; m++)
        {
            const double *wim = wi + (size_t) m * p;
            const double *wjm = wj + (size_t) m * p;
            const double *Gjm = Gj + (size_t) m * p * p;
            for (uint32_t d = 0; d < p; d++)
            {
                dw_ptr[d] = wim[d] - wjm[d];
            }
            for (uint32_t r = 0; r < p; r++)
            {
                const double *gr = Gjm + (size_t) r * p;
                double        s  = 0.0;
                for (uint32_t c = 0; c < p; c++)
                {
                    s += gr[c] * dw_ptr[c];
                }
                tr += dw_ptr[r] * s;
            }
        }
        tr_ij[(size_t) i * K + j] = (rv_isfinite_d(tr) && tr > 0.0) ? tr : 0.0;
        free(dw_heap);
    }

    rv_finalize_xfer(K, valid, tr_ij, n_eff, zoh2_sum, resid_mse, df_eff, M, tau_corr, out);
}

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
                                 double        tau_corr)
{
    if (D == 0u || B == 0u || Gi == NULL || Ri == NULL || Wi == NULL || Gj == NULL || Rj == NULL ||
        Wj == NULL || ni <= 0.0 || nj <= 0.0)
    {
        return 1.0e30;
    }

    size_t  dd      = (size_t) D * D;
    size_t  db      = (size_t) D * B;
    double *Gp      = (double *) malloc(sizeof(double) * dd);
    double *Rp      = (double *) malloc(sizeof(double) * db);
    double *Wp      = (double *) calloc(db, sizeof(double));
    double *dW_buf  = (double *) malloc(sizeof(double) * db);
    double *GdW_buf = (double *) malloc(sizeof(double) * db);
    if (!Gp || !Rp || !Wp || !dW_buf || !GdW_buf)
    {
        free(Gp);
        free(Rp);
        free(Wp);
        free(dW_buf);
        free(GdW_buf);
        return 1.0e30;
    }

    double tr_g = 0.0;
    for (size_t q = 0; q < dd; q++)
    {
        Gp[q] = Gi[q] + Gj[q];
    }
    for (uint32_t d = 0; d < D; d++)
    {
        tr_g += Gp[(size_t) d * D + d];
    }
    for (size_t q = 0; q < db; q++)
    {
        Rp[q] = Ri[q] + Rj[q];
    }

    double lam  = lam_rel * fmax(tr_g / (double) D, 1.0e-12);
    double mrat = 1.0e30;
    if (rv_cholesky_solve_ridge(D, B, Gp, Rp, lam, Wp, NULL) == 0)
    {
        double qi   = quad_trace_diff_block(D, B, Wi, Wp, Gi, dW_buf, GdW_buf);
        double qj   = quad_trace_diff_block(D, B, Wj, Wp, Gj, dW_buf, GdW_buf);
        double nsum = ni + nj;
        double mb   = (qi + qj) / (nsum * (double) B);
        double tau  = (tau_corr >= 1.0) ? tau_corr : 1.0;
        double sig2 = 0.5 * (sig2_i + sig2_j);
        double df_m = 0.5 * (df_i + df_j);
        double vsav = tau * sig2 * df_m / nsum;
        if (vsav > 1.0e-30 && rv_isfinite_d(mb))
        {
            mrat = mb / vsav;
        }
    }

    free(Gp);
    free(Rp);
    free(Wp);
    free(dW_buf);
    free(GdW_buf);
    return mrat;
}
