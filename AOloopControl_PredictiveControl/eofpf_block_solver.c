// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    eofpf_block_solver.c
 * @brief   Position-space block-EOF solver (Gram assembly/blend, Ledoit-Wolf shrinkage,
 *          ZOH/EWMA ridge, spectral-norm passivity guard, residual accounting & packing)
 *          and multi-rate zero-DC velocity block solver (EOF/VEL) for cacaopc-mkEOFPF.
 */

// MILK_CMAKE_MANDATE_LAPACKE
// MILK_CMAKE_REQUEST_BLAS

#ifdef _OPENMP
#    include <omp.h>
#endif
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "milk_blas_lapacke.h"

#include "AOloopControl_PredictiveControl/eofpf_internal.h"

/* Compute exact block frequency-domain operator spectral norm peak
 *   rho_blk  = max_{q=0..16} sigma_max( H_blk(exp(i * pi * q / 16)) )
 * and diagonal peak
 *   rho_diag = max_{q=0..16, j} | H_{jj}(exp(i * pi * q / 16)) |
 * for row-major W_blk [(P*b) x b], using 8 complex power iterations per frequency. */
void eofpf_block_spec_norm(const double *W_blk,
                           uint32_t      P,
                           uint32_t      b,
                           double       *rho_blk_out,
                           double       *rho_diag_out)
{
    if (b <= 1u || P == 0u)
    {
        *rho_blk_out  = 0.0;
        *rho_diag_out = 0.0;
        return;
    }

    double  hr_stk[64 * 64];
    double  hi_stk[64 * 64];
    double  ur_stk[64], ui_stk[64], vr_stk[64], vi_stk[64];
    double *Hr = (b <= 64u) ? hr_stk : (double *) malloc(sizeof(double) * (size_t) b * b);
    double *Hi = (b <= 64u) ? hi_stk : (double *) malloc(sizeof(double) * (size_t) b * b);
    double *ur = (b <= 64u) ? ur_stk : (double *) malloc(sizeof(double) * b);
    double *ui = (b <= 64u) ? ui_stk : (double *) malloc(sizeof(double) * b);
    double *vr = (b <= 64u) ? vr_stk : (double *) malloc(sizeof(double) * b);
    double *vi = (b <= 64u) ? vi_stk : (double *) malloc(sizeof(double) * b);
    if (!Hr || !Hi || !ur || !ui || !vr || !vi)
    {
        if (b > 64u)
        {
            free(Hr);
            free(Hi);
            free(ur);
            free(ui);
            free(vr);
            free(vi);
        }
        *rho_blk_out  = 0.0;
        *rho_diag_out = 0.0;
        return;
    }

    double cos_t[EOFPF_MAX_ORDER];
    double sin_t[EOFPF_MAX_ORDER];
    double rho_blk  = 0.0;
    double rho_diag = 0.0;

    for (int q = 0; q <= 16; q++)
    {
        double om = (M_PI * (double) q) / 16.0;
        for (uint32_t k = 0; k < P; k++)
        {
            double ang = om * (double) k;
            cos_t[k]   = cos(ang);
            sin_t[k]   = -sin(ang);
        }
        memset(Hr, 0, sizeof(double) * (size_t) b * b);
        memset(Hi, 0, sizeof(double) * (size_t) b * b);
        for (uint32_t k = 0; k < P; k++)
        {
            double        ck = cos_t[k];
            double        sk = sin_t[k];
            const double *wk = &W_blk[(size_t) k * b * b];
            for (uint32_t i = 0; i < b; i++)
            {
                const double *wrow = &wk[(size_t) i * b];
                for (uint32_t j = 0; j < b; j++)
                {
                    double wv               = wrow[j];
                    Hr[(size_t) j * b + i] += wv * ck;
                    Hi[(size_t) j * b + i] += wv * sk;
                }
            }
        }

        uint32_t best_j   = 0u;
        double   best_rn2 = -1.0;
        for (uint32_t j = 0; j < b; j++)
        {
            double dm = hypot(Hr[(size_t) j * b + j], Hi[(size_t) j * b + j]);
            if (dm > rho_diag)
            {
                rho_diag = dm;
            }
            double rn2 = 0.0;
            for (uint32_t i = 0; i < b; i++)
            {
                double r = Hr[(size_t) j * b + i];
                double m = Hi[(size_t) j * b + i];
                rn2     += r * r + m * m;
            }
            if (rn2 > best_rn2)
            {
                best_rn2 = rn2;
                best_j   = j;
            }
        }
        if (best_rn2 <= 1.0e-24)
        {
            continue;
        }
        double inv_n = 1.0 / sqrt(best_rn2);
        for (uint32_t i = 0; i < b; i++)
        {
            ur[i] = Hr[(size_t) best_j * b + i] * inv_n;
            ui[i] = -Hi[(size_t) best_j * b + i] * inv_n;
        }

        double sig = 0.0;
        for (int it = 0; it < 8; it++)
        {
            double vn2 = 0.0;
            for (uint32_t j = 0; j < b; j++)
            {
                double        sr  = 0.0;
                double        si  = 0.0;
                const double *hjr = &Hr[(size_t) j * b];
                const double *hji = &Hi[(size_t) j * b];
                for (uint32_t i = 0; i < b; i++)
                {
                    sr += hjr[i] * ur[i] - hji[i] * ui[i];
                    si += hjr[i] * ui[i] + hji[i] * ur[i];
                }
                vr[j] = sr;
                vi[j] = si;
                vn2  += sr * sr + si * si;
            }
            if (vn2 <= 1.0e-24)
            {
                sig = 0.0;
                break;
            }
            sig        = sqrt(vn2);
            double ivn = 1.0 / sig;
            for (uint32_t j = 0; j < b; j++)
            {
                vr[j] *= ivn;
                vi[j] *= ivn;
            }
            double un2 = 0.0;
            for (uint32_t i = 0; i < b; i++)
            {
                double sr = 0.0;
                double si = 0.0;
                for (uint32_t j = 0; j < b; j++)
                {
                    double hr = Hr[(size_t) j * b + i];
                    double hi = Hi[(size_t) j * b + i];
                    sr       += hr * vr[j] + hi * vi[j];
                    si       += hr * vi[j] - hi * vr[j];
                }
                ur[i] = sr;
                ui[i] = si;
                un2  += sr * sr + si * si;
            }
            if (un2 <= 1.0e-24)
            {
                break;
            }
            double iun = 1.0 / sqrt(un2);
            for (uint32_t i = 0; i < b; i++)
            {
                ur[i] *= iun;
                ui[i] *= iun;
            }
        }
        if (sig > rho_blk)
        {
            rho_blk = sig;
        }
    }

    if (b > 64u)
    {
        free(Hr);
        free(Hi);
        free(ur);
        free(ui);
        free(vr);
        free(vi);
    }
    *rho_blk_out  = rho_blk;
    *rho_diag_out = rho_diag;
}

void eofpf_assemble_block_gram(const EOFPF_SOLVER_CFG *cfg,
                               EOFPF_WORKSPACE        *ws,
                               const EOFPF_GRAM_STATE *gstate,
                               const RV_BW_LADDER     *bw_lad,
                               const double            desc_now[EOFPF_REG_DIM],
                               const float            *hist_x,
                               uint32_t                blk,
                               uint32_t                s0,
                               uint32_t                b,
                               uint32_t                t0_idx,
                               uint32_t                nrows,
                               double                 *b_y2_out,
                               double                 *b_zoh2_out,
                               double                 *b_sum_y_out,
                               double                 *w_emp_out,
                               EOFPF_SOLVE_STATS      *stats)
{
    uint32_t P      = cfg->P;
    uint32_t D      = P * b;
    uint32_t NBmode = cfg->NBmode;
    int      use_fx = cfg->use_fx;
    uint32_t lat_i  = cfg->lat_i;
    double   lat_a  = cfg->lat_a;

    double b_y2   = 0.0;
    double b_zoh2 = 0.0;
    memset(b_sum_y_out, 0, sizeof(double) * b);
    double w_emp = (double) nrows;

    if (cfg->use_gram)
    {
        double bw_use = cfg->regime_bw * (cfg->regime_bw_adapt ? bw_lad->eff_bw_mult : 1.0);
        eofpf_gram_blend_block(gstate, blk, desc_now, cfg->regime_kappa, bw_use, ws->G_blk,
                               ws->R_blk, &w_emp);
        if (blk == 0u)
        {
            stats->w_eff_b0 = w_emp;
            double w_sum_y2 = 0.0;
            double w_sum_z2 = 0.0;
            double inv2bw   = 0.0;
            if (bw_use > 1.0e-6)
            {
                inv2bw = 0.5 / (bw_use * bw_use);
            }
            for (uint32_t k = 0; k < gstate->k_used; k++)
            {
                double wk = 1.0;
                if (gstate->k_used > 1u && inv2bw > 0.0)
                {
                    double d2 = 0.0;
                    for (int qi = 0; qi < EOFPF_REG_DIM; qi++)
                    {
                        double sc =
                            (gstate->desc_scale[qi] > 0.0) ? gstate->desc_scale[qi] : 1.0;
                        double dq = sc * (desc_now[qi] - gstate->desc[k][qi]);
                        d2       += dq * dq;
                    }
                    wk = cfg->regime_kappa + (1.0 - cfg->regime_kappa) * exp(-d2 * inv2bw);
                }
                w_sum_y2 += wk * gstate->y2_sum[k];
                w_sum_z2 += wk * gstate->zoh2_sum[k];
            }
            if (w_emp > 1.0)
            {
                stats->sum_var_ol  = w_sum_y2 / w_emp;
                stats->sum_var_zoh = w_sum_z2 / w_emp;
            }
        }
        for (uint32_t j = 0; j < b; j++)
        {
            b_y2 += ws->G_blk[(size_t) j * D + j];
        }
    }
    else
    {
        const float *hist_fm = ws->hist_fm;
        double      *X_blk   = ws->X_blk;
        double      *Y_blk   = ws->Y_blk;

        /* Assemble X_blk [nrows x D] and Y_blk [nrows x b] (row-major, parallelized) */
#pragma omp parallel for schedule(static) reduction(+ : b_y2, b_zoh2)
        for (uint32_t r = 0; r < nrows; r++)
        {
            uint32_t     tk   = t0_idx + r;
            const float *h0   = &hist_x[(size_t) tk * NBmode + s0];
            double      *yrow = &Y_blk[(size_t) r * b];
            if (use_fx)
            {
                const float *hy = &hist_fm[(size_t) tk * NBmode + s0];
                for (uint32_t j = 0; j < b; j++)
                {
                    double yv = (double) hy[j];
                    double dz = yv - (double) h0[j];
                    yrow[j]   = yv;
                    b_y2     += yv * yv;
                    b_zoh2   += dz * dz;
                }
            }
            else
            {
                const float *hf0 = &hist_fm[(size_t) (tk + lat_i) * NBmode + s0];
                const float *hf1 = &hist_fm[(size_t) (tk + lat_i + 1u) * NBmode + s0];
                for (uint32_t j = 0; j < b; j++)
                {
                    double yv = (1.0 - lat_a) * (double) hf0[j] + lat_a * (double) hf1[j];
                    double dz = yv - (double) h0[j];
                    yrow[j]   = yv;
                    b_y2     += yv * yv;
                    b_zoh2   += dz * dz;
                }
            }
            double *xrow = &X_blk[(size_t) r * D];
            for (uint32_t k = 0; k < P; k++)
            {
                const float *hk = &hist_x[(size_t) (tk - k) * NBmode + s0];
                double      *xd = &xrow[(size_t) k * b];
                for (uint32_t j = 0; j < b; j++)
                {
                    xd[j] = (double) hk[j];
                }
            }
        }
        for (uint32_t r = 0; r < nrows; r++)
        {
            const double *yrow = &Y_blk[(size_t) r * b];
            for (uint32_t j = 0; j < b; j++)
            {
                b_sum_y_out[j] += yrow[j];
            }
        }

        /* G_blk = X^T X (lower triangle) and R_blk = X^T Y */
        cblas_dsyrk(CblasRowMajor, CblasLower, CblasTrans, (int) D, (int) nrows, 1.0, X_blk,
                    (int) D, 0.0, ws->G_blk, (int) D);
        cblas_dgemm(CblasRowMajor, CblasTrans, CblasNoTrans, (int) D, (int) b, (int) nrows, 1.0,
                    X_blk, (int) D, Y_blk, (int) b, 0.0, ws->R_blk, (int) b);
        for (uint32_t i = 0; i < D; i++)
        {
            for (uint32_t j = 0; j < i; j++)
            {
                ws->G_blk[(size_t) j * D + i] = ws->G_blk[(size_t) i * D + j];
            }
        }
    }

    *b_y2_out   = b_y2;
    *b_zoh2_out = b_zoh2;
    *w_emp_out  = w_emp;
}

int eofpf_solve_pos_block(const EOFPF_SOLVER_CFG *cfg,
                          EOFPF_WORKSPACE        *ws,
                          uint32_t                b,
                          uint32_t                j_start,
                          double                  tr,
                          double                  w_emp,
                          double                  w_prior,
                          double                 *lam_used_out)
{
    uint32_t      P     = cfg->P;
    uint32_t      D     = P * b;
    const double *G_blk = ws->G_blk;
    const double *R_blk = ws->R_blk;
    double       *A_blk = ws->A_blk;
    double       *W_blk = ws->W_blk;

    double lam_rel_used = cfg->reg_init;
    int    solved       = 0;
    double n2_sorted[EOFPF_MAX_BLOCK];

    if (tr > 1.0e-26)
    {
        double diag_floor = 1.0e-3 * tr;
        double lam_rel    = cfg->reg_init;
        double gamma_off  = 1.0;
        double off_ratio  = (cfg->spec_off_ratio > 1.0) ? cfg->spec_off_ratio : 0.0;
        double zoh_w[EOFPF_MAX_ORDER];
        if (cfg->zoh_ridge)
        {
            eofpf_fill_zoh_prior_weights(P, cfg->zoh_decay, zoh_w);
        }

        if (b > 1u && off_ratio > 1.0)
        {
            /* Effective-DOF cross-mode covariance shrinkage:
             * uses scale-invariant per-mode mean lag-1 autocorrelation to estimate
             * independent empirical samples n_indep = w_emp / (1 + 0.25*tau_eff),
             * plus any analytical windlayers physics-Gram prior weight w_prior
             * (which has independent effective DOF and must not be discarded on
             * cold starts or wind switches). */
            double w_pri_pos = (w_prior > 0.0) ? w_prior : 0.0;
            double w_eff     = w_emp + w_pri_pos;
            double g_cold    = 1.0;
            if (w_eff < 6.0 * (double) D)
            {
                g_cold = (w_eff - 1.5 * (double) D) / (4.5 * (double) D);
                if (g_cold < 0.0)
                {
                    g_cold = 0.0;
                }
            }
            double g_dof = 1.0;
            if (P >= 2u)
            {
                double   rho1_sum = 0.0;
                uint32_t rho1_cnt = 0u;
                for (uint32_t j = 0; j < b; j++)
                {
                    double c0 = G_blk[(size_t) j * D + j];
                    double c1 = G_blk[(size_t) j * D + (b + j)];
                    if (c0 > 1.0e-30)
                    {
                        double r = c1 / c0;
                        if (r < 0.0)
                        {
                            r = 0.0;
                        }
                        if (r > 0.999)
                        {
                            r = 0.999;
                        }
                        rho1_sum += r;
                        rho1_cnt++;
                    }
                }
                double rho1    = (rho1_cnt > 0u) ? (rho1_sum / (double) rho1_cnt) : 0.0;
                double tau_eff = (1.0 + rho1) / (1.0 - rho1);
                double n_indep = w_emp / (1.0 + 0.25 * tau_eff) + w_pri_pos;
                g_dof          = n_indep / (n_indep + 0.5 * (double) D);
            }
            gamma_off = (g_cold < g_dof) ? g_cold : g_dof;
            if (gamma_off < 0.05)
            {
                gamma_off = 0.0;
            }
        }

        for (int attempt = 0; attempt < 16; attempt++)
        {
            lapack_int info = 0;
            if (b > 1u && gamma_off == 0.0)
            {
                /* Exact block-diagonal AR(P): solve b independent P x P Choleskys
                 * (~b^2 = 1024x faster than a dense (P*b) x (P*b) factorization). */
                double Ap[EOFPF_MAX_ORDER * EOFPF_MAX_ORDER];
                double wp[EOFPF_MAX_ORDER];
                memset(W_blk, 0, sizeof(double) * (size_t) D * b);
                for (uint32_t j = 0; j < b; j++)
                {
                    for (uint32_t k1 = 0; k1 < P; k1++)
                    {
                        size_t r1 = (size_t) k1 * b + j;
                        for (uint32_t k2 = 0; k2 <= k1; k2++)
                        {
                            size_t c2       = (size_t) k2 * b + j;
                            Ap[k1 * P + k2] = G_blk[r1 * D + c2];
                        }
                        double gj        = G_blk[r1 * D + r1];
                        double dj        = (gj > diag_floor) ? gj : diag_floor;
                        Ap[k1 * P + k1] += lam_rel * dj;
                        wp[k1]           = R_blk[r1 * b + j] +
                                           (cfg->zoh_ridge ? (lam_rel * dj * zoh_w[k1]) : 0.0);
                    }
                    info = LAPACKE_dpotrf(LAPACK_ROW_MAJOR, 'L', (lapack_int) P, Ap,
                                          (lapack_int) P);
                    if (info != 0)
                    {
                        break;
                    }
                    info = LAPACKE_dpotrs(LAPACK_ROW_MAJOR, 'L', (lapack_int) P, 1, Ap,
                                          (lapack_int) P, wp, 1);
                    if (info != 0)
                    {
                        break;
                    }
                    for (uint32_t k = 0; k < P; k++)
                    {
                        W_blk[((size_t) k * b + j) * b + j] = wp[k];
                    }
                }
            }
            else
            {
                if (b == 1u || gamma_off >= 0.999999)
                {
                    memcpy(A_blk, G_blk, sizeof(double) * (size_t) D * D);
                    memcpy(W_blk, R_blk, sizeof(double) * (size_t) D * b);
                }
                else
                {
                    /* Ledoit-Wolf cross-mode covariance shrinkage: SPD convex combination
                     * of exact block-diagonal AR(P) and full cross-mode Gram matrix. */
                    for (uint32_t r = 0; r < D; r++)
                    {
                        uint32_t      mi   = r % b;
                        const double *grow = &G_blk[(size_t) r * D];
                        double       *arow = &A_blk[(size_t) r * D];
                        for (uint32_t c = 0; c <= r; c++)
                        {
                            double v = ((c % b) == mi) ? grow[c] : (gamma_off * grow[c]);
                            arow[c]  = v;
                        }
                        const double *rrow = &R_blk[(size_t) r * b];
                        double       *wrow = &W_blk[(size_t) r * b];
                        for (uint32_t j = 0; j < b; j++)
                        {
                            wrow[j] = (j == mi) ? rrow[j] : (gamma_off * rrow[j]);
                        }
                    }
                }
                for (uint32_t i = 0; i < D; i++)
                {
                    double gi               = G_blk[(size_t) i * D + i];
                    double di               = (gi > diag_floor) ? gi : diag_floor;
                    A_blk[(size_t) i * D + i] += lam_rel * di;
                }
                if (cfg->zoh_ridge)
                {
                    for (uint32_t k = 0; k < P; k++)
                    {
                        double zk = zoh_w[k];
                        if (zk == 0.0)
                        {
                            continue;
                        }
                        for (uint32_t j = 0; j < b; j++)
                        {
                            size_t idx          = (size_t) k * b + j;
                            double gj           = G_blk[idx * D + idx];
                            double dj           = (gj > diag_floor) ? gj : diag_floor;
                            W_blk[idx * b + j] += lam_rel * dj * zk;
                        }
                    }
                }

                info = LAPACKE_dpotrf(LAPACK_ROW_MAJOR, 'L', (lapack_int) D, A_blk, (lapack_int) D);
                if (info == 0)
                {
                    info = LAPACKE_dpotrs(LAPACK_ROW_MAJOR, 'L', (lapack_int) D, (lapack_int) b,
                                          A_blk, (lapack_int) D, W_blk, (lapack_int) b);
                }
            }
            if (info != 0)
            {
                lam_rel *= 4.0;
                continue;
            }

            uint32_t n_chk = 0u;
            for (uint32_t j = 0; j < b; j++)
            {
                double n2 = 0.0;
                for (uint32_t d = 0; d < D; d++)
                {
                    double wv = W_blk[(size_t) d * b + j];
                    n2       += wv * wv;
                }
                if (j >= j_start)
                {
                    n2_sorted[n_chk++] = n2;
                }
            }
            solved       = 1;
            lam_rel_used = lam_rel;
            if (n_chk == 0u)
            {
                break;
            }
            qsort(n2_sorted, n_chk, sizeof(double), eofpf_cmp_double_asc);
            uint32_t idx95 = (n_chk > 1u) ? (uint32_t) (0.95 * (double) (n_chk - 1u)) : 0u;
            double   p95   = n2_sorted[idx95];
            double   mx    = n2_sorted[n_chk - 1u];

            int    norm_ok  = (p95 <= cfg->max_norm2 && mx <= 1.75 * cfg->max_norm2);
            int    off_bad  = 0;
            double rho_blk  = 0.0;
            double rho_diag = 0.0;
            if (b > 1u && off_ratio > 1.0 && gamma_off > 0.0)
            {
                eofpf_block_spec_norm(W_blk, P, b, &rho_blk, &rho_diag);
                double diag_ref = (rho_diag > 1.0) ? rho_diag : 1.0;
                /* Shrink off-diagonal coupling only when MIMO block is non-passive
                 * (rho_blk > 1.0) and off-diagonal terms inflate spectral norm
                 * beyond off_ratio * max(rho_diag, 1.0). */
                if (rho_blk > 1.00 && rho_blk > off_ratio * diag_ref)
                {
                    off_bad = 1;
                }
            }

            if (norm_ok && !off_bad)
            {
                break;
            }
            if (off_bad && norm_ok)
            {
                double diag_ref = (rho_diag > 1.0) ? rho_diag : 1.0;
                double exc      = rho_blk / (off_ratio * diag_ref);
                double step     = 0.45 / (exc * exc);
                if (step > 0.38)
                {
                    step = 0.38;
                }
                if (step < 0.08)
                {
                    step = 0.08;
                }
                gamma_off = (gamma_off * step >= 0.08) ? (gamma_off * step) : 0.0;
            }
            else
            {
                if (off_bad)
                {
                    gamma_off = (gamma_off > 0.12) ? (gamma_off * 0.35) : 0.0;
                }
                if (!norm_ok)
                {
                    lam_rel *= 2.5;
                }
            }
        }
    }

    if (!solved)
    {
        memset(W_blk, 0, sizeof(double) * (size_t) D * b);
    }

    /* Per-mode outlier norm cap + gentle self-DC cap */
    double hard_n2 = 1.75 * cfg->max_norm2;
    for (uint32_t j = 0; j < b; j++)
    {
        double n2 = 0.0;
        for (uint32_t d = 0; d < D; d++)
        {
            double wv = W_blk[(size_t) d * b + j];
            n2       += wv * wv;
        }
        if (n2 > hard_n2)
        {
            double sc = sqrt(hard_n2 / n2);
            for (uint32_t d = 0; d < D; d++)
            {
                W_blk[(size_t) d * b + j] *= sc;
            }
        }
        double dc_self = 0.0;
        for (uint32_t k = 0; k < P; k++)
        {
            dc_self += W_blk[(size_t) (k * b + j) * b + j];
        }
        if (fabs(dc_self) > cfg->max_dc)
        {
            double sc = cfg->max_dc / fabs(dc_self);
            for (uint32_t d = 0; d < D; d++)
            {
                W_blk[(size_t) d * b + j] *= sc;
            }
        }
    }

    if (lam_used_out != NULL)
    {
        *lam_used_out = lam_rel_used;
    }
    return solved;
}

void eofpf_accum_block_residual_and_pack(const EOFPF_SOLVER_CFG *cfg,
                                         EOFPF_WORKSPACE        *ws,
                                         const float            *hist_x,
                                         uint32_t                s0,
                                         uint32_t                b,
                                         uint32_t                j_start,
                                         uint32_t                t0_idx,
                                         uint32_t                nrows,
                                         double                  b_y2,
                                         double                  b_zoh2,
                                         const double           *b_sum_y,
                                         double                  prior_y2,
                                         double                  w_emp,
                                         double                  w_prior,
                                         double                  blk_mse_diff,
                                         const double           *W_tail_blk,
                                         EOFPF_SOLVE_STATS      *stats)
{
    uint32_t      P      = cfg->P;
    uint32_t      B      = cfg->B;
    uint32_t      D      = P * b;
    uint32_t      NBmode = cfg->NBmode;
    uint32_t      stride = cfg->stride;
    const double *G_blk  = ws->G_blk;
    const double *R_blk  = ws->R_blk;
    const double *W_blk  = ws->W_blk;
    double       *GW     = ws->GW;

    /* Exact training-window residual: ||Y||_F^2 - 2 <W, R> + <W, G W> */
    cblas_dsymm(CblasRowMajor, CblasLeft, CblasLower, (int) D, (int) b, 1.0, G_blk, (int) D, W_blk,
                (int) b, 0.0, GW, (int) b);
    double w_den      = cfg->use_gram ? ((w_emp > 1.0) ? w_emp : 1.0) : (double) nrows;
    double inv_n      = 1.0 / w_den;
    double inv_n_post = 1.0 / (w_den + w_prior);

    if (j_start == 0u)
    {
        double wr  = 0.0;
        double wGw = 0.0;
        for (size_t idx = 0; idx < (size_t) D * b; idx++)
        {
            wr  += W_blk[idx] * R_blk[idx];
            wGw += W_blk[idx] * GW[idx];
        }
        double b_pred2 = (b_y2 + prior_y2) - 2.0 * wr + wGw;
        if (b_pred2 < 0.0)
        {
            b_pred2 = 0.0;
        }
        if (!cfg->use_gram)
        {
            double b_mean = 0.0;
            for (uint32_t j = 0; j < b; j++)
            {
                double mj = b_sum_y[j] * inv_n;
                b_mean   += mj * mj;
            }
            double b_vol = b_y2 * inv_n - b_mean;
            if (b_vol < 0.0)
            {
                b_vol = 0.0;
            }
            stats->sum_var_ol  += b_vol;
            stats->sum_var_zoh += b_zoh2 * inv_n;
        }
        stats->sum_var_pred += (blk_mse_diff >= 0.0) ? blk_mse_diff : (b_pred2 * inv_n_post);
    }
    else if (j_start < b && !cfg->use_gram)
    {
        double rem_y2   = 0.0;
        double rem_zoh2 = 0.0;
        for (uint32_t r = 0; r < nrows; r++)
        {
            uint32_t      tk   = t0_idx + r;
            const float  *h0   = &hist_x[(size_t) tk * NBmode + s0];
            const double *yrow = &ws->Y_blk[(size_t) r * b];
            for (uint32_t j = j_start; j < b; j++)
            {
                double yv = yrow[j];
                double dz = yv - (double) h0[j];
                rem_y2   += yv * yv;
                rem_zoh2 += dz * dz;
            }
        }
        double wr_rem  = 0.0;
        double wGw_rem = 0.0;
        for (uint32_t d = 0; d < D; d++)
        {
            for (uint32_t j = j_start; j < b; j++)
            {
                size_t idx = (size_t) d * b + j;
                wr_rem    += W_blk[idx] * R_blk[idx];
                wGw_rem   += W_blk[idx] * GW[idx];
            }
        }
        double rem_pred2 = rem_y2 - 2.0 * wr_rem + wGw_rem;
        if (rem_pred2 < 0.0)
        {
            rem_pred2 = 0.0;
        }
        double rem_mean = 0.0;
        for (uint32_t j = j_start; j < b; j++)
        {
            double mj = b_sum_y[j] * inv_n;
            rem_mean += mj * mj;
        }
        double rem_vol = rem_y2 * inv_n - rem_mean;
        if (rem_vol < 0.0)
        {
            rem_vol = 0.0;
        }
        stats->sum_var_ol   += rem_vol;
        stats->sum_var_zoh  += rem_zoh2 * inv_n;
        stats->sum_var_pred += rem_pred2 * inv_n;
    }
    else if (j_start < b && cfg->use_gram)
    {
        double rem_y2  = 0.0;
        double wr_rem  = 0.0;
        double wGw_rem = 0.0;
        for (uint32_t j = j_start; j < b; j++)
        {
            rem_y2 += G_blk[(size_t) j * D + j];
        }
        for (uint32_t d = 0; d < D; d++)
        {
            for (uint32_t j = j_start; j < b; j++)
            {
                size_t idx = (size_t) d * b + j;
                wr_rem    += W_blk[idx] * R_blk[idx];
                wGw_rem   += W_blk[idx] * GW[idx];
            }
        }
        double rem_pred2 = rem_y2 - 2.0 * wr_rem + wGw_rem;
        if (rem_pred2 < 0.0)
        {
            rem_pred2 = 0.0;
        }
        stats->sum_var_pred += rem_pred2 * inv_n_post;
    }

    /* Pack block matrix into row-major [NBmode x (P*B + diag_tail)] staging array */
    for (uint32_t j = j_start; j < b; j++)
    {
        float *row_out = &ws->w_stage[(size_t) (s0 + j) * stride];
        for (uint32_t k = 0; k < P; k++)
        {
            float *lag_out = &row_out[(size_t) k * B];
            for (uint32_t i = 0; i < b; i++)
            {
                double wv        = W_blk[(size_t) (k * b + i) * b + j];
                lag_out[i]       = (float) wv;
                stats->sum_e_tot += wv * wv;
                if (i != j)
                {
                    stats->sum_e_off += wv * wv;
                }
            }
        }
        if (cfg->use_diff_basis && cfg->diag_tail > 0u && W_tail_blk != NULL)
        {
            float *tail_out = &row_out[(size_t) P * B];
            for (uint32_t u = 0; u < cfg->diag_tail; u++)
            {
                double wv         = W_tail_blk[(size_t) j * cfg->diag_tail + u];
                tail_out[u]       = (float) wv;
                stats->sum_e_tot += wv * wv;
            }
        }
    }
}

/* Multi-rate smooth velocity ramp block solve in exact temporal-difference space
 * (guarantees sum_k W_vel[k, i, j] == 0 so large static/slow modes never produce
 * mean-reversion sawtooth jumps at WFS frame boundaries!). */
void eofpf_solve_vel_block(const EOFPF_SOLVER_CFG *cfg,
                           EOFPF_WORKSPACE        *ws,
                           const float            *hist_x,
                           uint32_t                s0,
                           uint32_t                b,
                           uint32_t                n_valid,
                           uint32_t                t0_idx,
                           uint32_t                nrows_vel,
                           double                  lam_rel_used,
                           double                 *sum_var_vel_io)
{
    uint32_t P = cfg->P;
    if (P < 2u || nrows_vel < 64u)
    {
        return;
    }

    uint32_t      B       = cfg->B;
    uint32_t      NBmode  = cfg->NBmode;
    uint32_t      stride  = cfg->stride;
    int           use_fx  = cfg->use_fx;
    float         lat_fr  = cfg->lat_fr;
    const float  *hist_fm = ws->hist_fm;
    double       *X_blk   = ws->X_blk;
    double       *Y_blk   = ws->Y_blk;
    double       *G_blk   = ws->G_blk;
    double       *A_blk   = ws->A_blk;
    double       *R_blk   = ws->R_blk;
    double       *W_blk   = ws->W_blk;
    double       *GW      = ws->GW;

    uint32_t P_d  = P - 1u;
    uint32_t D_d  = P_d * b;
    double   b_v2 = 0.0;
    double   n2_sorted[EOFPF_MAX_BLOCK];

#pragma omp parallel for schedule(static)
    for (uint32_t r = 0; r < nrows_vel; r++)
    {
        uint32_t tk   = t0_idx + r;
        double  *xrow = &X_blk[(size_t) r * D_d];
        for (uint32_t k = 0; k < P_d; k++)
        {
            const float *hk0 = &hist_x[(size_t) (tk - k) * NBmode + s0];
            const float *hk1 = &hist_x[(size_t) (tk - k - 1u) * NBmode + s0];
            double      *xd  = &xrow[(size_t) k * b];
            for (uint32_t j = 0; j < b; j++)
            {
                xd[j] = (double) hk0[j] - (double) hk1[j];
            }
        }
    }
    cblas_dsyrk(CblasRowMajor, CblasLower, CblasTrans, (int) D_d, (int) nrows_vel, 1.0, X_blk,
                (int) D_d, 0.0, G_blk, (int) D_d);
    for (uint32_t i = 0; i < D_d; i++)
    {
        for (uint32_t j = 0; j < i; j++)
        {
            G_blk[(size_t) j * D_d + i] = G_blk[(size_t) i * D_d + j];
        }
    }
    double tr_d = 0.0;
    for (uint32_t i = 0; i < D_d; i++)
    {
        tr_d += G_blk[(size_t) i * D_d + i];
    }
    tr_d /= (double) D_d;

#pragma omp parallel for schedule(static) reduction(+ : b_v2)
    for (uint32_t r = 0; r < nrows_vel; r++)
    {
        uint32_t tk   = t0_idx + r;
        double   tc   = use_fx ? (double) tk : ((double) tk + (double) lat_fr);
        double  *yrow = &Y_blk[(size_t) r * b];
        for (uint32_t j = 0; j < b; j++)
        {
            double yv =
                eofpf_eval_causal_vel_target(hist_fm, n_valid, NBmode, s0 + j, tk, tc, use_fx);
            yrow[j] = yv;
            b_v2   += yv * yv;
        }
    }
    *sum_var_vel_io += b_v2 / (double) nrows_vel;

    cblas_dgemm(CblasRowMajor, CblasTrans, CblasNoTrans, (int) D_d, (int) b, (int) nrows_vel, 1.0,
                X_blk, (int) D_d, Y_blk, (int) b, 0.0, R_blk, (int) b);

    int    solved_v     = 0;
    double lam_v_rel_ok = 0.0;
    double diag_floor_v = 1.0e-3 * tr_d;
    double vel_rmult    = cfg->vel_reg_mult;
    double vel_n2cap    = cfg->vel_max_norm2;
    if (tr_d > 1.0e-26)
    {
        double lam_v = lam_rel_used * vel_rmult;
        if (lam_v < cfg->reg_init * vel_rmult)
        {
            lam_v = cfg->reg_init * vel_rmult;
        }
        for (int attempt = 0; attempt < 10; attempt++)
        {
            memcpy(A_blk, G_blk, sizeof(double) * (size_t) D_d * D_d);
            for (uint32_t i = 0; i < D_d; i++)
            {
                double gi                   = G_blk[(size_t) i * D_d + i];
                double di                   = (gi > diag_floor_v) ? gi : diag_floor_v;
                A_blk[(size_t) i * D_d + i] += lam_v * di;
            }
            memcpy(W_blk, R_blk, sizeof(double) * (size_t) D_d * b);
            lapack_int info =
                LAPACKE_dpotrf(LAPACK_ROW_MAJOR, 'L', (lapack_int) D_d, A_blk, (lapack_int) D_d);
            if (info != 0)
            {
                lam_v *= 4.0;
                continue;
            }
            info = LAPACKE_dpotrs(LAPACK_ROW_MAJOR, 'L', (lapack_int) D_d, (lapack_int) b, A_blk,
                                  (lapack_int) D_d, W_blk, (lapack_int) b);
            if (info != 0)
            {
                lam_v *= 4.0;
                continue;
            }
            for (uint32_t j = 0; j < b; j++)
            {
                double n2 = 0.0;
                for (uint32_t d = 0; d < D_d; d++)
                {
                    double wv = W_blk[(size_t) d * b + j];
                    n2       += wv * wv;
                }
                n2_sorted[j] = n2;
            }
            qsort(n2_sorted, b, sizeof(double), eofpf_cmp_double_asc);
            uint32_t idx95 = (b > 1) ? (uint32_t) (0.95 * (double) (b - 1)) : 0;
            solved_v       = 1;
            lam_v_rel_ok   = lam_v;
            if (n2_sorted[idx95] <= vel_n2cap && n2_sorted[b - 1] <= 1.75 * vel_n2cap)
            {
                break;
            }
            lam_v *= 2.5;
        }
    }
    if (!solved_v)
    {
        memset(W_blk, 0, sizeof(double) * (size_t) D_d * b);
    }
    else
    {
        /* Exact effective DOF df = D_d - tr(diag(lam_i) (G + diag(lam_i))^-1)
         * for per-mode James-Stein velocity shrinkage (zeroes pure white noise
         * and low-SNR faint-star high-order modes while keeping >98% of wind). */
        double df_eff = (double) D_d;
        if (LAPACKE_dpotri(LAPACK_ROW_MAJOR, 'L', (lapack_int) D_d, A_blk, (lapack_int) D_d) == 0)
        {
            double tr_lam_inv = 0.0;
            for (uint32_t i = 0; i < D_d; i++)
            {
                double gi   = G_blk[(size_t) i * D_d + i];
                double di   = (gi > diag_floor_v) ? gi : diag_floor_v;
                tr_lam_inv += (lam_v_rel_ok * di) * A_blk[(size_t) i * D_d + i];
            }
            df_eff = (double) D_d - tr_lam_inv;
            if (df_eff < 1.0)
            {
                df_eff = 1.0;
            }
            if (df_eff > (double) D_d)
            {
                df_eff = (double) D_d;
            }
        }
        cblas_dsymm(CblasRowMajor, CblasLeft, CblasLower, (int) D_d, (int) b, 1.0, G_blk, (int) D_d,
                    W_blk, (int) b, 0.0, GW, (int) b);
        double dof_den = (double) nrows_vel - df_eff;
        if (dof_den < 1.0)
        {
            dof_den = 1.0;
        }
        for (uint32_t j = 0; j < b; j++)
        {
            double y2_j  = 0.0;
            double wr_j  = 0.0;
            double wGw_j = 0.0;
            for (uint32_t r = 0; r < nrows_vel; r++)
            {
                double yv = Y_blk[(size_t) r * b + j];
                y2_j     += yv * yv;
            }
            for (uint32_t d = 0; d < D_d; d++)
            {
                double wv  = W_blk[(size_t) d * b + j];
                wr_j      += wv * R_blk[(size_t) d * b + j];
                wGw_j     += wv * GW[(size_t) d * b + j];
            }
            double res2_j = y2_j - 2.0 * wr_j + wGw_j;
            if (res2_j < 0.0)
            {
                res2_j = 0.0;
            }
            double sig2_e  = res2_j / dof_den;
            double alpha_s = (wGw_j > 1.0e-30) ? (1.0 - 1.5 * df_eff * sig2_e / wGw_j) : 0.0;
            if (alpha_s < 0.0)
            {
                alpha_s = 0.0;
            }
            if (alpha_s < 1.0)
            {
                for (uint32_t d = 0; d < D_d; d++)
                {
                    W_blk[(size_t) d * b + j] *= alpha_s;
                }
            }
        }
    }

    double hard_vn2 = 1.75 * vel_n2cap;
    for (uint32_t j = 0; j < b; j++)
    {
        double n2 = 0.0;
        for (uint32_t d = 0; d < D_d; d++)
        {
            double wv = W_blk[(size_t) d * b + j];
            n2       += wv * wv;
        }
        if (n2 > hard_vn2)
        {
            double sc = sqrt(hard_vn2 / n2);
            for (uint32_t d = 0; d < D_d; d++)
            {
                W_blk[(size_t) d * b + j] *= sc;
            }
        }
        /* Map difference weights W_diff[0..P_d-1] -> exact zero-DC position-lag
         * weights W_vel[0..P-1]: W[0]=V[0], W[k]=V[k]-V[k-1], W[P-1]=-V[P_d-1]. */
        float *vrow_out = &ws->w_vel_stage[(size_t) (s0 + j) * stride];
        for (uint32_t k = 0; k < P; k++)
        {
            float *lag_out = &vrow_out[(size_t) k * B];
            for (uint32_t i = 0; i < b; i++)
            {
                double vp  = (k < P_d) ? W_blk[(size_t) (k * b + i) * b + j] : 0.0;
                double vm  = (k > 0u) ? W_blk[(size_t) ((k - 1u) * b + i) * b + j] : 0.0;
                lag_out[i] = (float) (vp - vm);
            }
        }
    }
}
