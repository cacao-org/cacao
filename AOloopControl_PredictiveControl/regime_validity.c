// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    regime_validity.c
 * @brief   C-native empirical predictive-filter validity metrics.
 */

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "AOloopControl_PredictiveControl/regime_validity.h"

static inline int rv_isfinite_d(double x)
{
    uint64_t u;
    memcpy(&u, &x, sizeof(u));
    return ((u >> 52) & 0x7FFULL) != 0x7FFULL;
}

int rv_cholesky_solve_ridge(uint32_t      D,
                            uint32_t      B,
                            const double *G,
                            const double *R,
                            double        lam,
                            double       *W_out,
                            double       *df_eff_out)
{
    if (D == 0u || G == NULL || (B > 0u && (R == NULL || W_out == NULL)))
    {
        return -1;
    }

    size_t  dd = (size_t) D * D;
    double *L  = (double *) calloc(dd, sizeof(double));
    if (L == NULL)
    {
        return -1;
    }

    double lam_eff = (lam > 1.0e-18) ? lam : 1.0e-18;
    for (uint32_t i = 0; i < D; i++)
    {
        for (uint32_t j = 0; j <= i; j++)
        {
            double s = G[(size_t) i * D + j] + ((i == j) ? lam_eff : 0.0);
            for (uint32_t k = 0; k < j; k++)
            {
                s -= L[(size_t) i * D + k] * L[(size_t) j * D + k];
            }
            if (i == j)
            {
                if (!rv_isfinite_d(s) || s <= 1.0e-24)
                {
                    free(L);
                    return -1;
                }
                L[(size_t) i * D + i] = sqrt(s);
            }
            else
            {
                L[(size_t) i * D + j] = s / L[(size_t) j * D + j];
            }
        }
    }

    if (B > 0u)
    {
        double *y = (double *) calloc(D, sizeof(double));
        if (y == NULL)
        {
            free(L);
            return -1;
        }
        for (uint32_t b = 0; b < B; b++)
        {
            for (uint32_t i = 0; i < D; i++)
            {
                double s = R[(size_t) i * B + b];
                for (uint32_t k = 0; k < i; k++)
                {
                    s -= L[(size_t) i * D + k] * y[k];
                }
                y[i] = s / L[(size_t) i * D + i];
            }
            for (int32_t i = (int32_t) D - 1; i >= 0; i--)
            {
                double s = y[i];
                for (uint32_t k = (uint32_t) i + 1u; k < D; k++)
                {
                    s -= L[(size_t) k * D + (uint32_t) i] * W_out[(size_t) k * B + b];
                }
                double wv                    = s / L[(size_t) i * D + (uint32_t) i];
                W_out[(size_t) i * B + b] = rv_isfinite_d(wv) ? wv : 0.0;
            }
        }
        free(y);
    }

    if (df_eff_out != NULL)
    {
        /* Exact df_eff = D - lam * trace((G + lam I)^-1) = D - lam * ||L^-1||_F^2 */
        double *col   = (double *) calloc(D, sizeof(double));
        double  tr_in = 0.0;
        if (col != NULL)
        {
            for (uint32_t j = 0; j < D; j++)
            {
                col[j] = 1.0 / L[(size_t) j * D + j];
                tr_in += col[j] * col[j];
                for (uint32_t i = j + 1u; i < D; i++)
                {
                    double s = 0.0;
                    for (uint32_t k = j; k < i; k++)
                    {
                        s -= L[(size_t) i * D + k] * col[k];
                    }
                    col[i] = s / L[(size_t) i * D + i];
                    tr_in += col[i] * col[i];
                }
            }
            free(col);
        }
        double df = (double) D - lam_eff * tr_in;
        if (df < 0.0)
        {
            df = 0.0;
        }
        if (df > (double) D)
        {
            df = (double) D;
        }
        *df_eff_out = df;
    }

    free(L);
    return 0;
}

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

uint32_t rv_intrinsic_k(uint32_t K, const double *d_model, double eps)
{
    if (K == 0u || d_model == NULL)
    {
        return 0u;
    }
    if (K == 1u)
    {
        return 1u;
    }
    if (K > RV_MAX_K)
    {
        K = RV_MAX_K;
    }

    /* Complete-linkage agglomerative clustering on K x K symmetric matrix */
    double  dist[RV_MAX_K * RV_MAX_K];
    uint8_t active[RV_MAX_K];
    for (uint32_t i = 0; i < K; i++)
    {
        active[i] = 1u;
        for (uint32_t j = 0; j < K; j++)
        {
            double v             = d_model[(size_t) i * K + j];
            dist[i * RV_MAX_K + j] = (rv_isfinite_d(v) && v >= 0.0) ? v : 0.0;
        }
    }

    uint32_t n_act = K;
    while (n_act > 1u)
    {
        double   best_d = 1.0e30;
        int32_t  bi     = -1;
        int32_t  bj     = -1;
        for (uint32_t i = 0; i < K; i++)
        {
            if (!active[i])
            {
                continue;
            }
            for (uint32_t j = i + 1u; j < K; j++)
            {
                if (!active[j])
                {
                    continue;
                }
                double dij = dist[i * RV_MAX_K + j];
                if (dij < best_d)
                {
                    best_d = dij;
                    bi     = (int32_t) i;
                    bj     = (int32_t) j;
                }
            }
        }
        if (bi < 0 || bj < 0 || best_d > eps)
        {
            break;
        }
        /* Merge bj into bi using complete linkage (max distance) */
        active[bj] = 0u;
        n_act--;
        for (uint32_t c = 0; c < K; c++)
        {
            if (!active[c] || (int32_t) c == bi)
            {
                continue;
            }
            double d1 = dist[(uint32_t) bi * RV_MAX_K + c];
            double d2 = dist[(uint32_t) bj * RV_MAX_K + c];
            double dm = (d1 > d2) ? d1 : d2;
            dist[(uint32_t) bi * RV_MAX_K + c] = dm;
            dist[c * RV_MAX_K + (uint32_t) bi] = dm;
        }
    }
    return n_act;
}

static void rv_finalize_xfer(uint32_t       K,
                             const uint8_t *valid,
                             const double  *tr_ij,
                             const double  *n_eff,
                             const double  *zoh2_sum,
                             const double  *resid_mse,
                             const double  *df_eff,
                             uint32_t       B,
                             double         tau_corr,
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
    double dw[64];
    double *dw_heap = (p > 64u) ? (double *) malloc(sizeof(double) * p) : NULL;
    double *dw_ptr  = (p > 64u) ? dw_heap : dw;

    if (dw_ptr != NULL)
    {
        for (uint32_t i = 0; i < K; i++)
        {
            if (!valid[i])
            {
                continue;
            }
            const double *wi = w1 + (size_t) i * mp;
            for (uint32_t j = 0; j < K; j++)
            {
                if (i == j || !valid[j])
                {
                    continue;
                }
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
            }
        }
    }
    free(dw_heap);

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

/* Solve small SPD normal equations A x = b (dim <= RV_MAX_DIM) over passive set mask */
static int solve_small_spd(uint32_t      m,
                           const double *A,
                           const double *b,
                           double       *x_out)
{
    double L[RV_MAX_DIM * RV_MAX_DIM];
    double y[RV_MAX_DIM];
    for (uint32_t i = 0; i < m; i++)
    {
        for (uint32_t j = 0; j <= i; j++)
        {
            double s = A[i * m + j];
            for (uint32_t k = 0; k < j; k++)
            {
                s -= L[i * m + k] * L[j * m + k];
            }
            if (i == j)
            {
                if (!rv_isfinite_d(s) || s <= 1.0e-20)
                {
                    return -1;
                }
                L[i * m + i] = sqrt(s);
            }
            else
            {
                L[i * m + j] = s / L[j * m + j];
            }
        }
    }
    for (uint32_t i = 0; i < m; i++)
    {
        double s = b[i];
        for (uint32_t k = 0; k < i; k++)
        {
            s -= L[i * m + k] * y[k];
        }
        y[i] = s / L[i * m + i];
    }
    for (int32_t i = (int32_t) m - 1; i >= 0; i--)
    {
        double s = y[i];
        for (uint32_t k = (uint32_t) i + 1u; k < m; k++)
        {
            s -= L[k * m + (uint32_t) i] * x_out[k];
        }
        x_out[i] = s / L[(uint32_t) i * m + (uint32_t) i];
    }
    return 0;
}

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
                       double       *r2_out)
{
    if (K < 2u || dim == 0u || dim > RV_MAX_DIM || desc == NULL || d_model == NULL ||
        scale_out == NULL)
    {
        return -1;
    }
    if (K > RV_MAX_K)
    {
        K = RV_MAX_K;
    }

    /* Map axes to unique parameter groups g in [0..G-1] */
    uint32_t g_map[RV_MAX_DIM];
    int      g_id[RV_MAX_DIM];
    uint32_t G = 0u;
    for (uint32_t a = 0; a < dim; a++)
    {
        if (tie_group == NULL)
        {
            g_map[a] = G++;
        }
        else
        {
            int      tid   = tie_group[a];
            uint32_t found = G;
            for (uint32_t g = 0; g < G; g++)
            {
                if (g_id[g] == tid)
                {
                    found = g;
                    break;
                }
            }
            if (found == G)
            {
                g_id[G] = tid;
                G++;
            }
            g_map[a] = found;
        }
    }

    /* Accumulate Gram H = A^T W A and rhs q = A^T W y in group space [G x G] */
    double H[RV_MAX_DIM * RV_MAX_DIM];
    double q[RV_MAX_DIM];
    memset(H, 0, sizeof(H));
    memset(q, 0, sizeof(q));

    double w_sum   = 0.0;
    double y_wsum  = 0.0;
    uint32_t n_prs = 0u;
    for (uint32_t i = 0; i < K; i++)
    {
        for (uint32_t j = i + 1u; j < K; j++)
        {
            double w = (pair_w != NULL) ? pair_w[(size_t) i * K + j] : 1.0;
            if (!rv_isfinite_d(w) || w <= 0.0)
            {
                continue;
            }
            double y = d_model[(size_t) i * K + j];
            if (!rv_isfinite_d(y) || y < 0.0)
            {
                continue;
            }
            double row[RV_MAX_DIM];
            memset(row, 0, sizeof(double) * G);
            for (uint32_t a = 0; a < dim; a++)
            {
                double da = desc[(size_t) i * dim + a] - desc[(size_t) j * dim + a];
                row[g_map[a]] += da * da;
            }
            for (uint32_t r = 0; r < G; r++)
            {
                q[r] += w * row[r] * y;
                for (uint32_t c = 0; c < G; c++)
                {
                    H[r * G + c] += w * row[r] * row[c];
                }
            }
            w_sum  += w;
            y_wsum += w * y;
            n_prs++;
        }
    }
    if (n_prs == 0u || w_sum <= 1.0e-30)
    {
        return -1;
    }

    /* Optional ridge pull toward prior_scale^2 */
    double c_pri[RV_MAX_DIM];
    for (uint32_t g = 0; g < G; g++)
    {
        double ps_sum = 0.0;
        int    ps_cnt = 0;
        for (uint32_t a = 0; a < dim; a++)
        {
            if (g_map[a] == g)
            {
                double ps = (prior_scale != NULL) ? prior_scale[a] : 1.0;
                ps_sum   += ps * ps;
                ps_cnt++;
            }
        }
        c_pri[g] = (ps_cnt > 0) ? (ps_sum / (double) ps_cnt) : 1.0;
    }
    double tr_H = 0.0;
    for (uint32_t g = 0; g < G; g++)
    {
        tr_H += H[g * G + g];
    }
    double lam_r = (prior_ridge > 0.0) ? (prior_ridge * fmax(tr_H / (double) G, 1.0e-12)) : 0.0;
    double H_reg[RV_MAX_DIM * RV_MAX_DIM];
    double q_reg[RV_MAX_DIM];
    memcpy(H_reg, H, sizeof(double) * G * G);
    memcpy(q_reg, q, sizeof(double) * G);
    for (uint32_t g = 0; g < G; g++)
    {
        H_reg[g * G + g] += lam_r + 1.0e-15 * fmax(tr_H / (double) G, 1.0e-18);
        q_reg[g]         += lam_r * c_pri[g];
    }

    /* Lawson-Hanson active-set NNLS: minimize 0.5 c^T H_reg c - q_reg^T c s.t. c >= 0 */
    double  c_sol[RV_MAX_DIM];
    uint8_t passive[RV_MAX_DIM];
    memset(c_sol, 0, sizeof(c_sol));
    memset(passive, 0, sizeof(passive));

    for (uint32_t outer = 0; outer < 10u * G + 8u; outer++)
    {
        /* Gradient w = q_reg - H_reg * c_sol */
        double  best_grad = 1.0e-12;
        int32_t best_g    = -1;
        for (uint32_t g = 0; g < G; g++)
        {
            if (passive[g])
            {
                continue;
            }
            double hc = 0.0;
            for (uint32_t j = 0; j < G; j++)
            {
                hc += H_reg[g * G + j] * c_sol[j];
            }
            double grad = q_reg[g] - hc;
            if (grad > best_grad)
            {
                best_grad = grad;
                best_g    = (int32_t) g;
            }
        }
        if (best_g < 0)
        {
            break; /* KKT optimality reached */
        }
        passive[best_g] = 1u;

        for (uint32_t inner = 0; inner < 10u * G + 8u; inner++)
        {
            uint32_t idx[RV_MAX_DIM];
            uint32_t np = 0u;
            for (uint32_t g = 0; g < G; g++)
            {
                if (passive[g])
                {
                    idx[np++] = g;
                }
            }
            if (np == 0u)
            {
                break;
            }
            double subA[RV_MAX_DIM * RV_MAX_DIM];
            double subb[RV_MAX_DIM];
            double subx[RV_MAX_DIM];
            for (uint32_t r = 0; r < np; r++)
            {
                subb[r] = q_reg[idx[r]];
                for (uint32_t c = 0; c < np; c++)
                {
                    subA[r * np + c] = H_reg[idx[r] * G + idx[c]];
                }
            }
            if (solve_small_spd(np, subA, subb, subx) != 0)
            {
                passive[best_g] = 0u;
                break;
            }

            int all_pos = 1;
            for (uint32_t r = 0; r < np; r++)
            {
                if (subx[r] <= 0.0)
                {
                    all_pos = 0;
                    break;
                }
            }
            if (all_pos)
            {
                memset(c_sol, 0, sizeof(double) * G);
                for (uint32_t r = 0; r < np; r++)
                {
                    c_sol[idx[r]] = subx[r];
                }
                break;
            }

            /* Step toward boundary */
            double alpha = 1.0;
            for (uint32_t r = 0; r < np; r++)
            {
                if (subx[r] <= 0.0)
                {
                    double ci = c_sol[idx[r]];
                    double a  = ci / (ci - subx[r]);
                    if (a < alpha)
                    {
                        alpha = a;
                    }
                }
            }
            for (uint32_t r = 0; r < np; r++)
            {
                uint32_t g = idx[r];
                c_sol[g]  += alpha * (subx[r] - c_sol[g]);
                if (c_sol[g] <= 1.0e-15)
                {
                    c_sol[g]   = 0.0;
                    passive[g] = 0u;
                }
            }
        }
    }

    /* Map back to per-axis scales with safety clamps */
    double lo = (min_scale >= 0.0) ? min_scale : 0.0;
    double hi = (max_scale > lo) ? max_scale : (lo + 100.0);
    for (uint32_t a = 0; a < dim; a++)
    {
        double ca = c_sol[g_map[a]];
        double sa = (rv_isfinite_d(ca) && ca > 0.0) ? sqrt(ca) : 0.0;
        if (sa < lo) sa = lo;
        if (sa > hi) sa = hi;
        scale_out[a] = sa;
    }

    if (r2_out != NULL)
    {
        double y_mean = y_wsum / w_sum;
        double ss_tot = 0.0;
        double ss_res = 0.0;
        for (uint32_t i = 0; i < K; i++)
        {
            for (uint32_t j = i + 1u; j < K; j++)
            {
                double w = (pair_w != NULL) ? pair_w[(size_t) i * K + j] : 1.0;
                if (!rv_isfinite_d(w) || w <= 0.0)
                {
                    continue;
                }
                double y = d_model[(size_t) i * K + j];
                if (!rv_isfinite_d(y) || y < 0.0)
                {
                    continue;
                }
                double pred = 0.0;
                for (uint32_t a = 0; a < dim; a++)
                {
                    double da = desc[(size_t) i * dim + a] - desc[(size_t) j * dim + a];
                    pred     += scale_out[a] * scale_out[a] * da * da;
                }
                double er = y - pred;
                double et = y - y_mean;
                ss_res   += w * er * er;
                ss_tot   += w * et * et;
            }
        }
        *r2_out = (ss_tot > 1.0e-30) ? (1.0 - ss_res / ss_tot) : 0.0;
    }
    return 0;
}

void rv_bw_ladder_init(RV_BW_LADDER *lad, double eta)
{
    if (lad == NULL)
    {
        return;
    }
    memset(lad, 0, sizeof(*lad));
    lad->bw_mult[0]  = 0.5;
    lad->bw_mult[1]  = 1.0;
    lad->bw_mult[2]  = 2.0;
    lad->bw_mult[3]  = 0.0; /* <= 0 => infinite bandwidth (uniform blend across anchors) */
    lad->eta         = (eta > 0.5 && eta < 1.0) ? eta : 0.995;
    lad->eff_bw_mult = 1.0;
    lad->best_idx    = 1u;
    for (uint32_t i = 0; i < RV_NB_BW; i++)
    {
        lad->w_cur[i] = (i == 1u) ? 1.0 : 0.0;
    }
}

void rv_bw_ladder_update(RV_BW_LADDER *lad, const double err2[RV_NB_BW], double temp_scale)
{
    if (lad == NULL || err2 == NULL)
    {
        return;
    }
    double eta = lad->eta;
    lad->n_eff = eta * lad->n_eff + 1.0;

    double   min_e = 1.0e30;
    uint32_t best  = 1u;
    for (uint32_t i = 0; i < RV_NB_BW; i++)
    {
        double e = (rv_isfinite_d(err2[i]) && err2[i] >= 0.0) ? err2[i] : 0.0;
        lad->mse_ema[i] = eta * lad->mse_ema[i] + (1.0 - eta) * e;
        if (lad->mse_ema[i] < min_e)
        {
            min_e = lad->mse_ema[i];
            best  = i;
        }
    }
    lad->best_idx = best;

    /* Smooth Hedge / Boltzmann weighting once warmed up (capped at 40% of EMA window 1/(1-eta)
     * so slower chunk-rate ladders like eta=0.90 still warm up within ~4 chunks). */
    double n_min = 0.40 / fmax(1.0 - eta, 1.0e-4);
    if (n_min > 16.0)
    {
        n_min = 16.0;
    }
    if (n_min < 3.0)
    {
        n_min = 3.0;
    }
    if (lad->n_eff < n_min || min_e <= 1.0e-30)
    {
        for (uint32_t i = 0; i < RV_NB_BW; i++)
        {
            lad->w_cur[i] = (i == 1u) ? 1.0 : 0.0;
        }
        lad->eff_bw_mult = 1.0;
        return;
    }

    double beta = (temp_scale > 0.0) ? temp_scale : 20.0;
    double wsum = 0.0;
    for (uint32_t i = 0; i < RV_NB_BW; i++)
    {
        double rel = (lad->mse_ema[i] - min_e) / min_e;
        double arg = -beta * rel;
        if (arg < -40.0)
        {
            arg = -40.0;
        }
        lad->w_cur[i] = exp(arg);
        wsum         += lad->w_cur[i];
    }
    if (wsum > 1.0e-18)
    {
        double inv_w   = 1.0 / wsum;
        double log_eff = 0.0;
        for (uint32_t i = 0; i < RV_NB_BW; i++)
        {
            lad->w_cur[i] *= inv_w;
            double bw_val  = (lad->bw_mult[i] > 0.0) ? lad->bw_mult[i] : 3.0;
            log_eff       += lad->w_cur[i] * log(bw_val);
        }
        lad->eff_bw_mult = exp(log_eff);
    }
}
