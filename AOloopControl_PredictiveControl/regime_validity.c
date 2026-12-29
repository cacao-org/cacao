// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    regime_validity.c
 * @brief   Core primitives for empirical predictive-filter validity metrics:
 *          ridge Cholesky solver with exact df_eff, complete-linkage intrinsic
 *          cluster count K*(eps), and 4-bandwidth causal OOS Hedge ladder.
 */

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "AOloopControl_PredictiveControl/regime_validity_internal.h"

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
