// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    eofpf_diag_solver.c
 * @brief   Per-mode cold-start diagonal AR(P_diag) bootstrap solver (position + velocity)
 *          and legacy temporal-difference low-order solver (.diff_nmode) for cacaopc-mkEOFPF.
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

/**
 * @brief Solve small SPD system A * x = b (size P <= EOFPF_MAX_ORDER) via Cholesky.
 */
static int solve_spd_diag(uint32_t P, const double *A, const double *b, double *x)
{
    double L[EOFPF_MAX_ORDER * EOFPF_MAX_ORDER];
    double y[EOFPF_MAX_ORDER];

    for (uint32_t i = 0; i < P; i++)
    {
        for (uint32_t j = 0; j <= i; j++)
        {
            double s = A[i * P + j];
            for (uint32_t k = 0; k < j; k++)
            {
                s -= L[i * P + k] * L[j * P + k];
            }
            if (i == j)
            {
                if (s <= 1.0e-30)
                {
                    return 0;
                }
                L[i * P + j] = sqrt(s);
            }
            else
            {
                L[i * P + j] = s / L[j * P + j];
            }
        }
    }
    for (uint32_t i = 0; i < P; i++)
    {
        double s = b[i];
        for (uint32_t k = 0; k < i; k++)
        {
            s -= L[i * P + k] * y[k];
        }
        y[i] = s / L[i * P + i];
    }
    for (int i = (int) P - 1; i >= 0; i--)
    {
        double s = y[i];
        for (uint32_t k = (uint32_t) i + 1; k < P; k++)
        {
            s -= L[k * P + (uint32_t) i] * x[k];
        }
        x[i] = s / L[(uint32_t) i * P + (uint32_t) i];
    }
    return 1;
}

/**
 * @brief Progressive cold-start bootstrap: fit per-mode diagonal AR(P_diag) into block-EOF layout.
 *        Taps 0..P_eof-1 are placed on the block diagonal (k*B + local_m); extra taps
 *        P_eof..P_diag-1 are placed in the trailing diag_tail columns at offset P_eof*B.
 *        When w_vel_stage != NULL, also solves zero-centered velocity ramp weights per mode.
 */
void eofpf_solve_diag_bootstrap(const EOFPF_SOLVER_CFG *cfg,
                                const float            *hist_x,
                                const float            *hist_y,
                                uint32_t                m_start,
                                uint32_t                m_end,
                                uint32_t                n_valid,
                                float                  *w_stage,
                                float                  *w_vel_stage,
                                double                 *out_var_ol,
                                double                 *out_var_zoh,
                                double                 *out_var_pred)
{
    uint32_t P              = cfg->P_diag;
    uint32_t P_eof          = cfg->P;
    uint32_t B              = cfg->B;
    uint32_t stride         = cfg->stride;
    uint32_t NBmode         = cfg->NBmode;
    int      use_fx         = cfg->use_fx;
    uint32_t fx_start       = cfg->fx_t0;
    uint32_t lat_i          = cfg->lat_i;
    double   lat_a          = cfg->lat_a;
    int      use_diff_basis = cfg->use_diff_basis;
    uint32_t pb_len         = P_eof * B;
    uint32_t t0_idx         = use_fx ? (fx_start + P - 1u) : (P - 1u);
    uint32_t t1_idx         = use_fx ? n_valid : (n_valid - lat_i - 1u);
    uint32_t nrows          = (t1_idx > t0_idx) ? (t1_idx - t0_idx) : 0;
    if (nrows < 16 || m_end <= m_start)
    {
        return;
    }

    double   reg_rel   = cfg->diag_reg;
    double   max_norm2 = cfg->diag_max_norm2;
    double   max_dc    = 0.985;
    double   vel_rmult = cfg->vel_reg_mult;
    double   vel_n2cap = cfg->vel_max_norm2;
    double   lat_tot   = (double) lat_i + lat_a;
    uint32_t t1_vel    = use_fx ? ((n_valid > 2u) ? (n_valid - 2u) : 0u)
                                : ((n_valid > lat_i + 2u) ? (n_valid - lat_i - 2u) : 0u);
    uint32_t nrows_v   = (t1_vel > t0_idx) ? (t1_vel - t0_idx) : 0u;
    int      do_vel    = (w_vel_stage != NULL && nrows_v >= 16u);

    double zoh_w[EOFPF_MAX_ORDER];
    if (cfg->zoh_ridge)
    {
        eofpf_fill_zoh_prior_weights(P, cfg->zoh_decay, zoh_w);
    }

    double sum_var_ol   = 0.0;
    double sum_var_zoh  = 0.0;
    double sum_var_pred = 0.0;

#pragma omp parallel for schedule(static) reduction(+ : sum_var_ol, sum_var_zoh, sum_var_pred)
    for (uint32_t m = m_start; m < m_end; m++)
    {
        double G[EOFPF_MAX_ORDER * EOFPF_MAX_ORDER];
        double rhs[EOFPF_MAX_ORDER];
        double rhs_v[EOFPF_MAX_ORDER];
        double rhs_r[EOFPF_MAX_ORDER];
        double A[EOFPF_MAX_ORDER * EOFPF_MAX_ORDER];
        double w_sol[EOFPF_MAX_ORDER];
        double w_vel[EOFPF_MAX_ORDER];

        memset(G, 0, sizeof(double) * P * P);
        memset(rhs, 0, sizeof(double) * P);
        memset(rhs_v, 0, sizeof(double) * P);

        double s_y    = 0.0;
        double s_y2   = 0.0;
        double s_zoh2 = 0.0;

        for (uint32_t r = 0; r < nrows; r++)
        {
            uint32_t tk = t0_idx + r;
            double   yk;
            if (use_fx)
            {
                yk = (double) hist_y[(size_t) tk * NBmode + m];
            }
            else
            {
                double y0 = (double) hist_y[(size_t) (tk + lat_i) * NBmode + m];
                double y1 = (double) hist_y[(size_t) (tk + lat_i + 1u) * NBmode + m];
                yk        = (1.0 - lat_a) * y0 + lat_a * y1;
            }
            double yvk = 0.0;
            if (do_vel && r < nrows_v)
            {
                double tc = use_fx ? (double) tk : ((double) tk + lat_tot);
                yvk       = eofpf_eval_cr_vel_target(hist_y, n_valid, NBmode, m, tc);
            }
            double x0  = (double) hist_x[(size_t) tk * NBmode + m];
            double dz  = yk - x0;
            s_y       += yk;
            s_y2      += yk * yk;
            s_zoh2    += dz * dz;

            for (uint32_t i = 0; i < P; i++)
            {
                double xi = (double) hist_x[(size_t) (tk - i) * NBmode + m];
                rhs[i]   += xi * yk;
                if (do_vel && r < nrows_v)
                {
                    rhs_v[i] += xi * yvk;
                }
                for (uint32_t j = 0; j <= i; j++)
                {
                    G[i * P + j] += xi * (double) hist_x[(size_t) (tk - j) * NBmode + m];
                }
            }
        }

        double tr = 0.0;
        for (uint32_t i = 0; i < P; i++)
        {
            tr += G[i * P + i];
            for (uint32_t j = 0; j < i; j++)
            {
                G[j * P + i] = G[i * P + j];
            }
        }
        tr /= (double) P;

        memset(w_sol, 0, sizeof(double) * P);
        memset(w_vel, 0, sizeof(double) * P);
        if (tr > 1.0e-26)
        {
            if (use_diff_basis && P >= 2u)
            {
                (void) eofpf_solve_unified_diff_block(
                    cfg, G, rhs, P, 1u, 0u, NULL, NULL, 0, 0u, 1u, 0u, 0u, 0u, 0u, 0.0,
                    (double) nrows, (double) nrows, reg_rel, max_norm2, cfg->max_dc, w_sol, NULL,
                    NULL, NULL);
            }
            else
            {
                double lam = reg_rel * tr;
                int    ok  = 0;
                for (int attempt = 0; attempt < 12; attempt++)
                {
                    memcpy(A, G, sizeof(double) * P * P);
                    memcpy(rhs_r, rhs, sizeof(double) * P);
                    for (uint32_t i = 0; i < P; i++)
                    {
                        A[i * P + i] += lam;
                    }
                    if (cfg->zoh_ridge)
                    {
                        for (uint32_t k = 0; k < P; k++)
                        {
                            rhs_r[k] += lam * zoh_w[k];
                        }
                    }
                    if (!solve_spd_diag(P, A, rhs_r, w_sol))
                    {
                        lam *= 4.0;
                        continue;
                    }
                    double n2     = 0.0;
                    double dc_sum = 0.0;
                    for (uint32_t k = 0; k < P; k++)
                    {
                        n2     += w_sol[k] * w_sol[k];
                        dc_sum += w_sol[k];
                    }
                    ok = 1;
                    if (n2 <= max_norm2 && fabs(dc_sum) <= 1.01)
                    {
                        break;
                    }
                    lam *= 3.0;
                }
                if (!ok)
                {
                    memset(w_sol, 0, sizeof(double) * P);
                }
            }

            if (do_vel)
            {
                double lam_v = reg_rel * vel_rmult * tr;
                int    ok_v  = 0;
                for (int attempt = 0; attempt < 10; attempt++)
                {
                    memcpy(A, G, sizeof(double) * P * P);
                    for (uint32_t i = 0; i < P; i++)
                    {
                        A[i * P + i] += lam_v;
                    }
                    if (!solve_spd_diag(P, A, rhs_v, w_vel))
                    {
                        lam_v *= 4.0;
                        continue;
                    }
                    double n2 = 0.0;
                    for (uint32_t k = 0; k < P; k++)
                    {
                        n2 += w_vel[k] * w_vel[k];
                    }
                    ok_v = 1;
                    if (n2 <= vel_n2cap)
                    {
                        break;
                    }
                    lam_v *= 3.0;
                }
                if (!ok_v)
                {
                    memset(w_vel, 0, sizeof(double) * P);
                }
                else
                {
                    double dcv = 0.0;
                    for (uint32_t k = 0; k < P; k++)
                    {
                        dcv += w_vel[k];
                    }
                    if (fabs(dcv) > 0.25)
                    {
                        double sc = 0.25 / fabs(dcv);
                        for (uint32_t k = 0; k < P; k++)
                        {
                            w_vel[k] *= sc;
                        }
                    }
                }
            }
        }

        if (!use_diff_basis)
        {
            double dc_sum = 0.0;
            for (uint32_t k = 0; k < P; k++)
            {
                dc_sum += w_sol[k];
            }
            if (fabs(dc_sum) > max_dc)
            {
                double sc = max_dc / fabs(dc_sum);
                for (uint32_t k = 0; k < P; k++)
                {
                    w_sol[k] *= sc;
                }
            }
        }

        double wr  = 0.0;
        double wGw = 0.0;
        for (uint32_t i = 0; i < P; i++)
        {
            wr       += w_sol[i] * rhs[i];
            double gi = 0.0;
            for (uint32_t j = 0; j < P; j++)
            {
                gi += G[i * P + j] * w_sol[j];
            }
            wGw += w_sol[i] * gi;
        }
        double s_pred2 = s_y2 - 2.0 * wr + wGw;
        if (s_pred2 < 0.0)
        {
            s_pred2 = 0.0;
        }
        double inv_n = 1.0 / (double) nrows;
        double my    = s_y * inv_n;
        double v_ol  = s_y2 * inv_n - my * my;
        if (v_ol < 0.0)
        {
            v_ol = 0.0;
        }
        sum_var_ol   += v_ol;
        sum_var_zoh  += s_zoh2 * inv_n;
        sum_var_pred += s_pred2 * inv_n;

        uint32_t local_m   = m % B;
        float   *row_out   = &w_stage[(size_t) m * stride];
        uint32_t p_main    = (P_eof < P) ? P_eof : P;
        uint32_t tail_base = cfg->trans_mode ? (3u * P_eof) : pb_len;
        for (uint32_t k = 0; k < p_main; k++)
        {
            size_t idx   = cfg->trans_mode ? (size_t) k : ((size_t) k * B + local_m);
            row_out[idx] = (float) w_sol[k];
        }
        for (uint32_t k = p_main; k < P; k++)
        {
            row_out[tail_base + (k - p_main)] = (float) w_sol[k];
        }
        if (do_vel)
        {
            /* Enforce exact zero DC gain on velocity filter so static/slow offsets never sawtooth */
            double vmean = 0.0;
            for (uint32_t k = 0; k < P; k++)
            {
                vmean += w_vel[k];
            }
            vmean /= (double) P;
            for (uint32_t k = 0; k < P; k++)
            {
                w_vel[k] -= vmean;
            }
            float *vrow_out = &w_vel_stage[(size_t) m * stride];
            for (uint32_t k = 0; k < p_main; k++)
            {
                size_t idx    = cfg->trans_mode ? (size_t) k : ((size_t) k * B + local_m);
                vrow_out[idx] = (float) w_vel[k];
            }
            for (uint32_t k = p_main; k < P; k++)
            {
                vrow_out[tail_base + (k - p_main)] = (float) w_vel[k];
            }
        }
    }

    *out_var_ol   = sum_var_ol;
    *out_var_zoh  = sum_var_zoh;
    *out_var_pred = sum_var_pred;
}

/**
 * @brief Temporal-difference (increment-space) solver for leading high-SNR low-order modes
 *        (e.g. Tip-Tilt 0..1 or leading Zernikes 0..n_diff-1).
 *
 * Solves:
 *   y_m(t + d) - x_m(t) = sum_{k=0}^{P_diff-2} v_{self,k} dx_m(t - k)
 *                       + sum_{j != m, j < C} sum_{k=0}^{P_eof-2} v_{j,k} dx_j(t - k)
 * and folds algebraically back into the standard position-lag layout of eofPFmat.
 */
void eofpf_solve_diff_loworder(const EOFPF_SOLVER_CFG *cfg,
                               const float            *hist_x,
                               const float            *hist_y,
                               uint32_t                n_diff,
                               uint32_t                n_valid,
                               int                     couple,
                               float                  *w_stage,
                               double                 *out_var_ol,
                               double                 *out_var_zoh,
                               double                 *out_var_pred,
                               double                 *out_e_tot,
                               double                 *out_e_off)
{
    uint32_t P_eof    = cfg->P;
    uint32_t P_diff   = cfg->P_diff_cfg;
    uint32_t B        = cfg->B;
    uint32_t stride   = cfg->stride;
    uint32_t NBmode   = cfg->NBmode;
    int      use_fx   = cfg->use_fx;
    uint32_t fx_start = cfg->fx_t0;
    uint32_t lat_i    = cfg->lat_i;
    double   lat_a    = cfg->lat_a;

    if (n_diff == 0u || P_diff < 2u)
    {
        return;
    }

    uint32_t pb_len = P_eof * B;
    uint32_t t0_idx = (use_fx ? fx_start : 0u) + P_diff - 1u;
    uint32_t t1_idx = use_fx ? n_valid : ((n_valid > lat_i + 1u) ? (n_valid - lat_i - 1u) : 0u);
    uint32_t nrows  = (t1_idx > t0_idx) ? (t1_idx - t0_idx) : 0u;
    if (nrows < 16u)
    {
        return;
    }

    uint32_t pd_self  = P_diff - 1u;
    uint32_t pd_cross = (P_eof > 1u) ? (P_eof - 1u) : 0u;
    uint32_t c_max    = (couple && n_diff >= 2u && pd_cross >= 1u) ? n_diff : 1u;
    if (c_max > B)
    {
        c_max = B;
    }
    if (c_max > 16u)
    {
        c_max = 16u;
    }

    double reg_init = cfg->diff_reg;
    double max_n2   = cfg->diff_max_norm2;
    double alpha_dc = cfg->diff_max_dc;
    double hi_max_n2 =
        (cfg->max_norm2_raw > 1.05 && cfg->max_norm2_raw < max_n2) ? cfg->max_norm2_raw : max_n2;
    double hi_alpha_dc =
        (cfg->max_dc_raw >= 0.90 && cfg->max_dc_raw < alpha_dc) ? cfg->max_dc_raw : alpha_dc;

    double sum_var_ol   = 0.0;
    double sum_var_zoh  = 0.0;
    double sum_var_pred = 0.0;
    double sum_e_tot    = 0.0;
    double sum_e_off    = 0.0;

#pragma omp parallel for schedule(dynamic) \
    reduction(+ : sum_var_ol, sum_var_zoh, sum_var_pred, sum_e_tot, sum_e_off)
    for (uint32_t m = 0; m < n_diff; m++)
    {
        uint32_t c_m        = (m < c_max) ? c_max : 1u;
        double   max_n2_m   = (m < c_max) ? max_n2 : hi_max_n2;
        double   alpha_dc_m = (m < c_max) ? alpha_dc : hi_alpha_dc;
        double   hard_n2_m  = (m < c_max) ? (1.5 * max_n2_m) : (1.25 * max_n2_m);
        uint32_t n_x        = (c_m > 1u) ? (c_m - 1u) : 0u;
        uint32_t D_m        = pd_self + n_x * pd_cross;
        double  *Xm         = (double *) malloc(sizeof(double) * (size_t) nrows * D_m);
        double  *dym        = (double *) malloc(sizeof(double) * (size_t) nrows);
        double  *Gm         = (double *) malloc(sizeof(double) * (size_t) D_m * D_m);
        double  *Am         = (double *) malloc(sizeof(double) * (size_t) D_m * D_m);
        double  *rm         = (double *) malloc(sizeof(double) * (size_t) D_m);
        double  *vm         = (double *) malloc(sizeof(double) * (size_t) D_m);
        if (!Xm || !dym || !Gm || !Am || !rm || !vm)
        {
            free(vm);
            free(rm);
            free(Am);
            free(Gm);
            free(dym);
            free(Xm);
            continue;
        }

        uint32_t x_modes[16];
        uint32_t nx_idx = 0;
        for (uint32_t j = 0; j < c_m; j++)
        {
            if (j != m)
            {
                x_modes[nx_idx++] = j;
            }
        }

        double s_y    = 0.0;
        double s_y2   = 0.0;
        double s_zoh2 = 0.0;

        for (uint32_t r = 0; r < nrows; r++)
        {
            uint32_t tk = t0_idx + r;
            double   yk;
            if (use_fx)
            {
                yk = (double) hist_y[(size_t) tk * NBmode + m];
            }
            else
            {
                double y0 = (double) hist_y[(size_t) (tk + lat_i) * NBmode + m];
                double y1 = (double) hist_y[(size_t) (tk + lat_i + 1u) * NBmode + m];
                yk        = (1.0 - lat_a) * y0 + lat_a * y1;
            }
            double x0 = (double) hist_x[(size_t) tk * NBmode + m];
            double dz = yk - x0;
            dym[r]    = dz;
            s_y      += yk;
            s_y2     += yk * yk;
            s_zoh2   += dz * dz;

            double *xrow = &Xm[(size_t) r * D_m];
            for (uint32_t k = 0; k < pd_self; k++)
            {
                double a = (double) hist_x[(size_t) (tk - k) * NBmode + m];
                double b = (double) hist_x[(size_t) (tk - k - 1u) * NBmode + m];
                xrow[k]  = a - b;
            }
            for (uint32_t c = 0; c < n_x; c++)
            {
                uint32_t mj   = x_modes[c];
                double  *xseg = &xrow[pd_self + c * pd_cross];
                for (uint32_t k = 0; k < pd_cross; k++)
                {
                    double a = (double) hist_x[(size_t) (tk - k) * NBmode + mj];
                    double b = (double) hist_x[(size_t) (tk - k - 1u) * NBmode + mj];
                    xseg[k]  = a - b;
                }
            }
        }

        cblas_dsyrk(CblasRowMajor, CblasLower, CblasTrans, (int) D_m, (int) nrows, 1.0, Xm,
                    (int) D_m, 0.0, Gm, (int) D_m);
        for (uint32_t i = 0; i < D_m; i++)
        {
            for (uint32_t j = 0; j < i; j++)
            {
                Gm[(size_t) j * D_m + i] = Gm[(size_t) i * D_m + j];
            }
        }
        cblas_dgemv(CblasRowMajor, CblasTrans, (int) nrows, (int) D_m, 1.0, Xm, (int) D_m, dym, 1,
                    0.0, rm, 1);

        double tr = 0.0;
        for (uint32_t i = 0; i < D_m; i++)
        {
            tr += Gm[(size_t) i * D_m + i];
        }
        tr /= (double) D_m;

        memset(vm, 0, sizeof(double) * (size_t) D_m);
        int    solved = 0;
        double n2_v   = 0.0;
        double n2_pos = alpha_dc_m * alpha_dc_m;

        if (tr > 1.0e-26)
        {
            double g_self     = Gm[0];
            double diag_floor = (g_self > 0.0) ? (1.0e-2 * g_self) : (1.0e-3 * tr);
            if (diag_floor < 1.0e-4 * tr)
            {
                diag_floor = 1.0e-4 * tr;
            }
            double lam_rel = reg_init;
            for (int attempt = 0; attempt < 12; attempt++)
            {
                memcpy(Am, Gm, sizeof(double) * (size_t) D_m * D_m);
                for (uint32_t i = 0; i < D_m; i++)
                {
                    double gi                 = Gm[(size_t) i * D_m + i];
                    double di                 = (gi > diag_floor) ? gi : diag_floor;
                    Am[(size_t) i * D_m + i] += lam_rel * di;
                }
                memcpy(vm, rm, sizeof(double) * (size_t) D_m);
                if (LAPACKE_dpotrf(LAPACK_ROW_MAJOR, 'L', (lapack_int) D_m, Am, (lapack_int) D_m) !=
                    0)
                {
                    lam_rel *= 4.0;
                    continue;
                }
                if (LAPACKE_dpotrs(LAPACK_ROW_MAJOR, 'L', (lapack_int) D_m, 1, Am, (lapack_int) D_m,
                                   vm, 1) != 0)
                {
                    lam_rel *= 4.0;
                    continue;
                }

                // Evaluate position-space equivalent L2 norm^2 without touching alpha_dc_m
                double v_part = vm[0] * vm[0];
                for (uint32_t k = 1; k < pd_self; k++)
                {
                    double wk = vm[k] - vm[k - 1u];
                    v_part   += wk * wk;
                }
                v_part += vm[pd_self - 1u] * vm[pd_self - 1u];
                for (uint32_t c = 0; c < n_x; c++)
                {
                    const double *vs = &vm[pd_self + c * pd_cross];
                    v_part          += vs[0] * vs[0];
                    for (uint32_t k = 1; k < pd_cross; k++)
                    {
                        double wk = vs[k] - vs[k - 1u];
                        v_part   += wk * wk;
                    }
                    v_part += vs[pd_cross - 1u] * vs[pd_cross - 1u];
                }
                n2_v   = v_part;
                n2_pos = alpha_dc_m * alpha_dc_m + 2.0 * alpha_dc_m * vm[0] + v_part;
                solved = 1;
                if (n2_pos <= max_n2_m)
                {
                    break;
                }
                lam_rel *= 2.0;
            }
        }

        if (!solved)
        {
            memset(vm, 0, sizeof(double) * (size_t) D_m);
        }
        else if (n2_pos > hard_n2_m && n2_v > 1.0e-24)
        {
            // Scale ONLY increment weights v so exact self-DC gain == alpha_dc_m is preserved.
            double b_q  = 2.0 * alpha_dc_m * vm[0];
            double c_q  = alpha_dc_m * alpha_dc_m - hard_n2_m;
            double disc = b_q * b_q - 4.0 * n2_v * c_q;
            double sc   = (disc > 0.0) ? ((-b_q + sqrt(disc)) / (2.0 * n2_v)) : 0.0;
            if (sc < 0.0)
            {
                sc = 0.0;
            }
            if (sc > 1.0)
            {
                sc = 1.0;
            }
            for (uint32_t d = 0; d < D_m; d++)
            {
                vm[d] *= sc;
            }
        }

        // Exact training residual: err = yk - (alpha_dc_m * x0 + Xm * vm)
        double s_pred2 = 0.0;
        for (uint32_t r = 0; r < nrows; r++)
        {
            uint32_t      tk   = t0_idx + r;
            const double *xrow = &Xm[(size_t) r * D_m];
            double        dv   = 0.0;
            for (uint32_t d = 0; d < D_m; d++)
            {
                dv += xrow[d] * vm[d];
            }
            double x0  = (double) hist_x[(size_t) tk * NBmode + m];
            double err = dym[r] + (1.0 - alpha_dc_m) * x0 - dv;
            s_pred2   += err * err;
        }
        double inv_n = 1.0 / (double) nrows;
        double my    = s_y * inv_n;
        double v_ol  = s_y2 * inv_n - my * my;
        if (v_ol < 0.0)
        {
            v_ol = 0.0;
        }
        sum_var_ol   += v_ol;
        sum_var_zoh  += s_zoh2 * inv_n;
        sum_var_pred += s_pred2 * inv_n;

        // Pack folded position-lag weights into standard eofPFmat row [P*B + diag_tail]
        float   *row_out = &w_stage[(size_t) m * stride];
        uint32_t local_m = m % B;
        memset(row_out, 0, sizeof(float) * stride);

        for (uint32_t k = 0; k < P_diff; k++)
        {
            double wk = 0.0;
            if (k == 0u)
            {
                wk = alpha_dc_m + vm[0];
            }
            else if (k < pd_self)
            {
                wk = vm[k] - vm[k - 1u];
            }
            else
            {
                wk = -vm[pd_self - 1u];
            }
            if (k < P_eof)
            {
                row_out[(size_t) k * B + local_m] = (float) wk;
            }
            else
            {
                row_out[pb_len + (k - P_eof)] = (float) wk;
            }
            sum_e_tot += wk * wk;
        }

        for (uint32_t c = 0; c < n_x; c++)
        {
            uint32_t      mj = x_modes[c];
            const double *vs = &vm[pd_self + c * pd_cross];
            for (uint32_t k = 0; k < P_eof; k++)
            {
                double wk = 0.0;
                if (k == 0u)
                {
                    wk = vs[0];
                }
                else if (k < pd_cross)
                {
                    wk = vs[k] - vs[k - 1u];
                }
                else
                {
                    wk = -vs[pd_cross - 1u];
                }
                row_out[(size_t) k * B + mj] = (float) wk;
                sum_e_tot                   += wk * wk;
                sum_e_off                   += wk * wk;
            }
        }

        free(vm);
        free(rm);
        free(Am);
        free(Gm);
        free(dym);
        free(Xm);
    }

    if (out_var_ol != NULL)
    {
        *out_var_ol += sum_var_ol;
    }
    if (out_var_zoh != NULL)
    {
        *out_var_zoh += sum_var_zoh;
    }
    if (out_var_pred != NULL)
    {
        *out_var_pred += sum_var_pred;
    }
    if (out_e_tot != NULL)
    {
        *out_e_tot += sum_e_tot;
    }
    if (out_e_off != NULL)
    {
        *out_e_off += sum_e_off;
    }
}
