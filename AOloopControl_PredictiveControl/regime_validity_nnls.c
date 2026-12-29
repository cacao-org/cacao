// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    regime_validity_nnls.c
 * @brief   Anisotropic NNLS metric learning via Lawson-Hanson active-set
 *          optimization with optional axis-group tying and prior ridge pull.
 */

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "AOloopControl_PredictiveControl/regime_validity_internal.h"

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

    double   w_sum  = 0.0;
    double   y_wsum = 0.0;
    uint32_t n_prs  = 0u;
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
