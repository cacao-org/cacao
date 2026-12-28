// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    eofpf_diff_solver.c
 * @brief   Unified difference-basis block-EOF solver (.diff_basis) and physics-prior
 *          symmetric PSD congruence taper for cacaopc-mkEOFPF.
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

void eofpf_unfold_diff_cols_to_pos(const double *alpha_vec,
                                   const double *V,
                                   uint32_t      P,
                                   uint32_t      b,
                                   double       *W_pos)
{
    uint32_t pm1 = P - 1u;
    for (uint32_t j = 0; j < b; j++)
    {
        for (uint32_t i = 0; i < b; i++)
        {
            double v0                 = V[(size_t) i * b + j];
            W_pos[(size_t) i * b + j] = (i == j) ? (alpha_vec[j] + v0) : v0;
        }
    }
    for (uint32_t k = 1u; k < pm1; k++)
    {
        for (uint32_t i = 0; i < b; i++)
        {
            size_t row_k   = (size_t) (k * b + i) * b;
            size_t row_km1 = (size_t) ((k - 1u) * b + i) * b;
            for (uint32_t j = 0; j < b; j++)
            {
                W_pos[row_k + j] = V[row_k + j] - V[row_km1 + j];
            }
        }
    }
    for (uint32_t i = 0; i < b; i++)
    {
        size_t row_last = (size_t) (pm1 * b + i) * b;
        size_t row_prev = (size_t) ((pm1 - 1u) * b + i) * b;
        for (uint32_t j = 0; j < b; j++)
        {
            W_pos[row_last + j] = -V[row_prev + j];
        }
    }
}

/* 1. Exact bidiagonal congruence transform: G_diff = T G_blk T^T, R_diff = T R_blk */
static void diff_congruence_transform(const double *G_blk,
                                      const double *R_blk,
                                      uint32_t      P,
                                      uint32_t      b,
                                      double       *G_tmp,
                                      double       *G_diff,
                                      double       *R_diff,
                                      double       *Gdd)
{
    uint32_t D  = P * b;
    uint32_t Dd = (P - 1u) * b;

    for (uint32_t p = 0; p < P; p++)
    {
        for (uint32_t i = 0; i < b; i++)
        {
            size_t r_dst = (size_t) (p * b + i);
            if (p == 0u)
            {
                memcpy(&G_tmp[r_dst * D], &G_blk[r_dst * D], sizeof(double) * D);
                memcpy(&R_diff[r_dst * b], &R_blk[r_dst * b], sizeof(double) * b);
            }
            else
            {
                const double *g_prev = &G_blk[(size_t) ((p - 1u) * b + i) * D];
                const double *g_cur  = &G_blk[r_dst * D];
                double       *g_out  = &G_tmp[r_dst * D];
                for (uint32_t c = 0; c < D; c++)
                {
                    g_out[c] = g_prev[c] - g_cur[c];
                }
                const double *r_prev = &R_blk[(size_t) ((p - 1u) * b + i) * b];
                const double *r_cur  = &R_blk[r_dst * b];
                double       *r_out  = &R_diff[r_dst * b];
                for (uint32_t j = 0; j < b; j++)
                {
                    r_out[j] = r_prev[j] - r_cur[j];
                }
            }
        }
    }
    for (uint32_t r = 0; r < D; r++)
    {
        const double *gt = &G_tmp[(size_t) r * D];
        double       *gd = &G_diff[(size_t) r * D];
        memcpy(gd, gt, sizeof(double) * b);
        for (uint32_t q = 1u; q < P; q++)
        {
            const double *gt_prev = &gt[(size_t) (q - 1u) * b];
            const double *gt_cur  = &gt[(size_t) q * b];
            double       *gd_q    = &gd[(size_t) q * b];
            for (uint32_t j = 0; j < b; j++)
            {
                gd_q[j] = gt_prev[j] - gt_cur[j];
            }
        }
    }

    /* Extract Gdd [Dd x Dd] symmetrically */
    for (uint32_t r = 0; r < Dd; r++)
    {
        memcpy(&Gdd[(size_t) r * Dd], &G_diff[(size_t) (r + b) * D + b], sizeof(double) * Dd);
    }
    for (uint32_t r = 0; r < Dd; r++)
    {
        for (uint32_t c = 0; c < r; c++)
        {
            double v                 = 0.5 * (Gdd[(size_t) r * Dd + c] + Gdd[(size_t) c * Dd + r]);
            Gdd[(size_t) r * Dd + c] = v;
            Gdd[(size_t) c * Dd + r] = v;
        }
    }
}

/* 2. Data-driven smooth SNR schedule from var(x_j)/var(dx_j) (no hardcoded mode cutoff!) */
static void diff_build_snr_schedule(const EOFPF_SOLVER_CFG *cfg,
                                    const double           *G_diff,
                                    const double           *Gdd,
                                    uint32_t                P,
                                    uint32_t                b,
                                    double                  max_norm2,
                                    double                  max_dc,
                                    double                 *alpha_max,
                                    double                 *alpha_vec,
                                    double                 *cap_vec,
                                    double                 *sj_vec,
                                    double                 *wn_mult,
                                    double                 *V_pri_u)
{
    uint32_t D        = P * b;
    uint32_t pm1      = P - 1u;
    uint32_t Dd       = pm1 * b;
    double   alpha_lo = cfg->diff_max_dc;
    double   max_n2_lo = cfg->diff_max_norm2;
    if (alpha_lo < max_dc)
    {
        alpha_lo = max_dc;
    }
    if (max_n2_lo < max_norm2)
    {
        max_n2_lo = max_norm2;
    }
    double a_z_cfg =
        (cfg->zoh_ridge && cfg->zoh_decay > 1.0e-4 && cfg->zoh_decay < 0.95) ? cfg->zoh_decay : 0.0;

    for (uint32_t j = 0; j < b; j++)
    {
        double vx    = G_diff[(size_t) j * D + j];
        double vdx   = Gdd[(size_t) j * Dd + j];
        double ratio = (vdx > 1.0e-30 && vx > vdx) ? (vx / vdx) : 1.0;
        double sj    = (log10(ratio) - 2.0) / 1.5;
        if (sj < 0.0)
        {
            sj = 0.0;
        }
        if (sj > 1.0)
        {
            sj = 1.0;
        }
        sj_vec[j]    = sj;
        alpha_max[j] = max_dc + sj * (alpha_lo - max_dc);
        alpha_vec[j] = 0.0;
        cap_vec[j]   = max_norm2 + sj * (max_n2_lo - max_norm2);
        double dec_j = a_z_cfg * (1.0 - sj);

        /* First-principles increment white-noise fraction from lag-1 diff autocorrelation:
         * white noise has rho_dx1 = -0.5 -> (1 + 2*rho_dx1) = 0; smooth signal has >= 0.
         * Scales diff-space ridge inversely with increment signal fraction (capped at 8x),
         * avoiding both low-order ridge starvation and high-order noise overfit across stages. */
        double wm = 1.0;
        if (pm1 >= 2u && vdx > 1.0e-30)
        {
            double rho1     = Gdd[(size_t) j * Dd + (b + j)] / vdx;
            double sig_frac = 1.0 + 2.0 * rho1;
            if (sig_frac < 0.125)
            {
                sig_frac = 0.125;
            }
            if (sig_frac > 1.0)
            {
                sig_frac = 1.0;
            }
            wm = 1.0 / sig_frac;
        }
        wn_mult[j] = wm;

        /* Unit-DC difference-space EWMA prior V_pri_u[k*b + j, j] = -sum_{r=k+1}^{P-1} p_r */
        if (dec_j > 1.0e-4)
        {
            double pw[EOFPF_MAX_ORDER];
            double wsum = 0.0;
            double pk   = 1.0;
            for (uint32_t k = 0; k < P; k++)
            {
                pw[k]  = pk;
                wsum  += pk;
                pk    *= dec_j;
            }
            double tail_s = 0.0;
            for (uint32_t k = pm1; k > 0u; k--)
            {
                tail_s += pw[k] / wsum;
                V_pri_u[(size_t) ((k - 1u) * b + j) * b + j] = -tail_s;
            }
        }
    }
}

/* 3. Joint Schur-complement solve for optimal self-DC alpha_j and difference block V_sol */
static int diff_schur_solve_head(const double *G_diff,
                                 const double *R_diff,
                                 const double *Gdd,
                                 const double *V_pri_u,
                                 const double *alpha_max,
                                 const double *cap_vec,
                                 const double *sj_vec,
                                 const double *wn_mult,
                                 uint32_t      P,
                                 uint32_t      b,
                                 uint32_t      diag_tail,
                                 double        w_tot,
                                 double        reg_init,
                                 double       *d_sc,
                                 double       *A_dd,
                                 double       *B_mat,
                                 double       *U_r,
                                 double       *U_g,
                                 double       *alpha_vec,
                                 double       *V_sol,
                                 double       *W_pos_out,
                                 double       *lam_rel_used_out)
{
    uint32_t D  = P * b;
    uint32_t Dd = (P - 1u) * b;

    double tr = 0.0;
    for (uint32_t i = 0; i < Dd; i++)
    {
        double gi = Gdd[(size_t) i * Dd + i];
        if (gi > 0.0)
        {
            tr += gi;
        }
    }
    tr /= (double) Dd;

    int    solved       = 0;
    double lam_rel_used = reg_init;
    if (tr > 1.0e-26)
    {
        double g_floor = 1.0e-6 * tr;
        for (uint32_t i = 0; i < Dd; i++)
        {
            double gi = Gdd[(size_t) i * Dd + i];
            if (gi < g_floor)
            {
                gi = g_floor;
            }
            double base_d = (gi >= tr) ? gi : sqrt(gi * tr);
            d_sc[i]       = base_d * wn_mult[i % b];
        }

        double lam_rel = reg_init;
        if (w_tot > 1.0 && w_tot < 6.0 * (double) Dd)
        {
            double dof_sc = (6.0 * (double) Dd) / w_tot;
            if (dof_sc > 12.0)
            {
                dof_sc = 12.0;
            }
            lam_rel *= dof_sc;
        }
        double ratio_sorted[EOFPF_MAX_BLOCK];
        for (int attempt = 0; attempt < 12; attempt++)
        {
            memcpy(A_dd, Gdd, sizeof(double) * (size_t) Dd * Dd);
            for (uint32_t i = 0; i < Dd; i++)
            {
                A_dd[(size_t) i * Dd + i] += lam_rel * d_sc[i];
            }
            if (LAPACKE_dpotrf(LAPACK_ROW_MAJOR, 'L', (lapack_int) Dd, A_dd, (lapack_int) Dd) != 0)
            {
                lam_rel *= 4.0;
                continue;
            }

            /* Exact 1D Schur-complement solve for each mode's optimal self-DC gain alpha_j
             * jointly with V[:, j], keeping cross-mode DC gain identically zero! */
            for (uint32_t r = 0; r < Dd; r++)
            {
                double        ls    = lam_rel * d_sc[r];
                const double *gd0_r = &G_diff[(size_t) (r + b) * D];
                const double *rdy_r = &R_diff[(size_t) (r + b) * b];
                const double *vpu_r = &V_pri_u[(size_t) r * b];
                double       *bm_r  = &B_mat[(size_t) r * b];
                double       *ur_r  = &U_r[(size_t) r * b];
                double       *ug_r  = &U_g[(size_t) r * b];
                for (uint32_t j = 0; j < b; j++)
                {
                    double bv = gd0_r[j] - ls * vpu_r[j];
                    bm_r[j]   = bv;
                    ug_r[j]   = bv;
                    ur_r[j]   = rdy_r[j];
                }
            }
            if (LAPACKE_dpotrs(LAPACK_ROW_MAJOR, 'L', (lapack_int) Dd, (lapack_int) b, A_dd,
                               (lapack_int) Dd, U_r, (lapack_int) b) != 0 ||
                LAPACKE_dpotrs(LAPACK_ROW_MAJOR, 'L', (lapack_int) Dd, (lapack_int) b, A_dd,
                               (lapack_int) Dd, U_g, (lapack_int) b) != 0)
            {
                lam_rel *= 4.0;
                continue;
            }

            for (uint32_t j = 0; j < b; j++)
            {
                double g00    = G_diff[(size_t) j * D + j];
                double r0y    = R_diff[(size_t) j * b + j];
                double bu_r   = 0.0;
                double bu_g   = 0.0;
                double vpLvp  = 0.0;
                double lam_dc = 5.0e-4 + (1.0 - sj_vec[j]) * 0.05 * reg_init;
                for (uint32_t r = 0; r < Dd; r++)
                {
                    size_t idx = (size_t) r * b + j;
                    double bv  = B_mat[idx];
                    bu_r      += bv * U_r[idx];
                    bu_g      += bv * U_g[idx];
                    double vp  = V_pri_u[idx];
                    if (vp != 0.0)
                    {
                        vpLvp += (lam_rel * d_sc[r]) * vp * vp;
                    }
                }
                double num = r0y - bu_r;
                double den = g00 * (1.0 + lam_dc) + vpLvp - bu_g;
                double aj  = (den > 1.0e-30) ? (num / den) : 0.0;
                if (aj < 0.0)
                {
                    aj = 0.0;
                }
                if (aj > alpha_max[j])
                {
                    aj = alpha_max[j];
                }
                alpha_vec[j] = aj;
                for (uint32_t r = 0; r < Dd; r++)
                {
                    size_t idx = (size_t) r * b + j;
                    V_sol[idx] = U_r[idx] - aj * U_g[idx];
                }
            }

            eofpf_unfold_diff_cols_to_pos(alpha_vec, V_sol, P, b, W_pos_out);
            for (uint32_t j = 0; j < b; j++)
            {
                double n2 = 0.0;
                for (uint32_t d = 0; d < D; d++)
                {
                    double wv = W_pos_out[(size_t) d * b + j];
                    n2       += wv * wv;
                }
                ratio_sorted[j] = n2 / cap_vec[j];
            }
            solved       = 1;
            lam_rel_used = lam_rel;
            qsort(ratio_sorted, b, sizeof(double), eofpf_cmp_double_asc);
            uint32_t idx95   = (b > 1u) ? (uint32_t) (0.95 * (double) (b - 1u)) : 0u;
            double   p95_lim = (diag_tail > 0u) ? 1.5 : 1.0;
            if (ratio_sorted[idx95] <= p95_lim)
            {
                break;
            }
            lam_rel *= 2.0;
        }
    }

    *lam_rel_used_out = lam_rel_used;
    return solved;
}

/* 4. Unified all-mode self-diagonal tail extension (lags P..P_diag-1, 2-iter BCD) */
static void diff_bcd_tail_extension(const EOFPF_SOLVER_CFG *cfg,
                                    uint32_t                P,
                                    uint32_t                b,
                                    uint32_t                diag_tail,
                                    const float            *hist_x,
                                    const float            *hist_fm,
                                    int                     use_fx,
                                    uint32_t                fx_t0,
                                    uint32_t                NBmode,
                                    uint32_t                s0,
                                    uint32_t                n_valid,
                                    uint32_t                max_tail_rows,
                                    uint32_t                lat_i,
                                    double                  lat_a,
                                    double                  w_emp,
                                    double                  reg_init,
                                    double                  lam_rel_used,
                                    const double           *alpha_vec,
                                    const double           *d_sc,
                                    const double           *RHS0,
                                    const double           *V_pri,
                                    double                 *A_dd,
                                    double                 *V_sol,
                                    double                 *W_pos_out,
                                    double                **Vt_all_out,
                                    double                **Xt_keep_out,
                                    double                **Yt_keep_out,
                                    double                **Res_keep_out,
                                    uint32_t               *t0_keep_out,
                                    uint32_t               *nr_keep_out)
{
    uint32_t D      = P * b;
    uint32_t pm1    = P - 1u;
    uint32_t Dd     = pm1 * b;
    uint32_t P_diag = P + diag_tail;

    uint32_t t0_t = use_fx ? (fx_t0 + P_diag - 1u) : (P_diag - 1u);
    uint32_t t1_t = use_fx ? n_valid : ((n_valid > lat_i + 1u) ? (n_valid - lat_i - 1u) : 0u);
    uint32_t nr_t = (t1_t > t0_t) ? (t1_t - t0_t) : 0u;
    uint32_t nr_cap = (max_tail_rows > 0u && max_tail_rows < 8192u) ? max_tail_rows : 8192u;
    if (nr_t > nr_cap)
    {
        t0_t = t1_t - nr_cap;
        nr_t = nr_cap;
    }
    if (nr_t < 2048u)
    {
        return;
    }

    double *Xt_pos = (double *) malloc(sizeof(double) * (size_t) nr_t * D);
    double *Zd_t   = (double *) malloc(sizeof(double) * (size_t) nr_t * Dd);
    double *Yt     = (double *) malloc(sizeof(double) * (size_t) nr_t * b);
    double *Res_b  = (double *) malloc(sizeof(double) * (size_t) nr_t * b);
    double *Y_tail = (double *) calloc((size_t) nr_t * b, sizeof(double));
    double *C_adj  = (double *) malloc(sizeof(double) * (size_t) Dd * b);
    double *Vt_all = (double *) calloc((size_t) b * diag_tail, sizeof(double));
    double *Lt_all = (double *) calloc((size_t) b * diag_tail * diag_tail, sizeof(double));
    int    *Lt_ok  = (int *) calloc(b, sizeof(int));

    if (Xt_pos && Zd_t && Yt && Res_b && Y_tail && C_adj && Vt_all && Lt_all && Lt_ok)
    {
        /* Assemble local position/diff history for tail BCD */
#pragma omp parallel for schedule(static)
        for (uint32_t r = 0; r < nr_t; r++)
        {
            uint32_t tk = t0_t + r;
            double  *xp = &Xt_pos[(size_t) r * D];
            double  *zd = &Zd_t[(size_t) r * Dd];
            double  *yr = &Yt[(size_t) r * b];
            for (uint32_t k = 0; k < P; k++)
            {
                const float *hk = &hist_x[(size_t) (tk - k) * NBmode + s0];
                double      *xk = &xp[(size_t) k * b];
                for (uint32_t j = 0; j < b; j++)
                {
                    xk[j] = (double) hk[j];
                }
            }
            for (uint32_t k = 0; k < pm1; k++)
            {
                const double *x0 = &xp[(size_t) k * b];
                const double *x1 = &xp[(size_t) (k + 1u) * b];
                double       *dk = &zd[(size_t) k * b];
                for (uint32_t j = 0; j < b; j++)
                {
                    dk[j] = x0[j] - x1[j];
                }
            }
            if (use_fx)
            {
                const float *hy = &hist_fm[(size_t) tk * NBmode + s0];
                for (uint32_t j = 0; j < b; j++)
                {
                    yr[j] = (double) hy[j];
                }
            }
            else
            {
                const float *hf0 = &hist_fm[(size_t) (tk + lat_i) * NBmode + s0];
                const float *hf1 = &hist_fm[(size_t) (tk + lat_i + 1u) * NBmode + s0];
                for (uint32_t j = 0; j < b; j++)
                {
                    yr[j] = (1.0 - lat_a) * (double) hf0[j] + lat_a * (double) hf1[j];
                }
            }
        }

        /* Pre-factor per-mode tail Cholesky (diag_tail x diag_tail) */
        double reg_tail = (cfg->diff_reg_raw > 1.0e-6) ? cfg->diff_reg_raw : reg_init;
        if (reg_tail < 1.0e-4)
        {
            reg_tail = 1.0e-4;
        }
#pragma omp parallel for schedule(static)
        for (uint32_t j = 0; j < b; j++)
        {
            uint32_t m  = s0 + j;
            double  *Xd = (double *) malloc(sizeof(double) * (size_t) nr_t * diag_tail);
            if (!Xd)
            {
                continue;
            }
            for (uint32_t r = 0; r < nr_t; r++)
            {
                uint32_t tk   = t0_t + r;
                double  *xrow = &Xd[(size_t) r * diag_tail];
                for (uint32_t u = 0; u < diag_tail; u++)
                {
                    uint32_t lag = pm1 + u;
                    xrow[u]      = (double) hist_x[(size_t) (tk - lag) * NBmode + m] -
                                   (double) hist_x[(size_t) (tk - lag - 1u) * NBmode + m];
                }
            }
            double *Lt = &Lt_all[(size_t) j * diag_tail * diag_tail];
            cblas_dsyrk(CblasRowMajor, CblasLower, CblasTrans, (int) diag_tail, (int) nr_t, 1.0, Xd,
                        (int) diag_tail, 0.0, Lt, (int) diag_tail);
            double tr_t = 0.0;
            for (uint32_t u = 0; u < diag_tail; u++)
            {
                tr_t += Lt[(size_t) u * diag_tail + u];
            }
            tr_t /= (double) diag_tail;
            if (tr_t > 1.0e-30)
            {
                for (uint32_t u = 0; u < diag_tail; u++)
                {
                    Lt[(size_t) u * diag_tail + u] += reg_tail * tr_t;
                }
                if (LAPACKE_dpotrf(LAPACK_ROW_MAJOR, 'L', (lapack_int) diag_tail, Lt,
                                   (lapack_int) diag_tail) == 0)
                {
                    Lt_ok[j] = 1;
                }
            }
            free(Xd);
        }

        /* 2-iteration exact Block-Coordinate Descent reusing ALREADY-FACTORED A_dd! */
        double w_scale = (w_emp > 1.0) ? (w_emp / (double) nr_t) : 1.0;
        if (w_scale > 2.0)
        {
            w_scale = 2.0;
        }
        for (int it = 0; it < 2; it++)
        {
            eofpf_unfold_diff_cols_to_pos(alpha_vec, V_sol, P, b, W_pos_out);
            memcpy(Res_b, Yt, sizeof(double) * (size_t) nr_t * b);
            cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, (int) nr_t, (int) b, (int) D,
                        -1.0, Xt_pos, (int) D, W_pos_out, (int) b, 1.0, Res_b, (int) b);

#pragma omp parallel for schedule(static)
            for (uint32_t j = 0; j < b; j++)
            {
                if (!Lt_ok[j])
                {
                    continue;
                }
                uint32_t m  = s0 + j;
                double  *vt = &Vt_all[(size_t) j * diag_tail];
                memset(vt, 0, sizeof(double) * diag_tail);
                for (uint32_t r = 0; r < nr_t; r++)
                {
                    uint32_t tk = t0_t + r;
                    double   rv = Res_b[(size_t) r * b + j];
                    for (uint32_t u = 0; u < diag_tail; u++)
                    {
                        uint32_t lag = pm1 + u;
                        double   dv  = (double) hist_x[(size_t) (tk - lag) * NBmode + m] -
                                       (double) hist_x[(size_t) (tk - lag - 1u) * NBmode + m];
                        vt[u]       += dv * rv;
                    }
                }
                double *Lt = &Lt_all[(size_t) j * diag_tail * diag_tail];
                if (LAPACKE_dpotrs(LAPACK_ROW_MAJOR, 'L', (lapack_int) diag_tail, 1, Lt,
                                   (lapack_int) diag_tail, vt, 1) != 0)
                {
                    memset(vt, 0, sizeof(double) * diag_tail);
                    continue;
                }
                if (it == 0)
                {
                    for (uint32_t r = 0; r < nr_t; r++)
                    {
                        uint32_t tk  = t0_t + r;
                        double   acc = 0.0;
                        for (uint32_t u = 0; u < diag_tail; u++)
                        {
                            uint32_t lag = pm1 + u;
                            double   dv  = (double) hist_x[(size_t) (tk - lag) * NBmode + m] -
                                           (double) hist_x[(size_t) (tk - lag - 1u) * NBmode + m];
                            acc += dv * vt[u];
                        }
                        Y_tail[(size_t) r * b + j] = acc;
                    }
                }
            }

            if (it == 0)
            {
                cblas_dgemm(CblasRowMajor, CblasTrans, CblasNoTrans, (int) Dd, (int) b, (int) nr_t,
                            w_scale, Zd_t, (int) Dd, Y_tail, (int) b, 0.0, C_adj, (int) b);
                for (uint32_t r = 0; r < Dd; r++)
                {
                    double        ls   = lam_rel_used * d_sc[r];
                    const double *rh_r = &RHS0[(size_t) r * b];
                    const double *vp_r = &V_pri[(size_t) r * b];
                    const double *ca_r = &C_adj[(size_t) r * b];
                    double       *vs_r = &V_sol[(size_t) r * b];
                    for (uint32_t j = 0; j < b; j++)
                    {
                        vs_r[j] = rh_r[j] - ca_r[j] + ls * vp_r[j];
                    }
                }
                (void) LAPACKE_dpotrs(LAPACK_ROW_MAJOR, 'L', (lapack_int) Dd, (lapack_int) b, A_dd,
                                      (lapack_int) Dd, V_sol, (lapack_int) b);
            }
        }
        *Vt_all_out   = Vt_all;
        *Xt_keep_out  = Xt_pos;
        *Yt_keep_out  = Yt;
        *Res_keep_out = Res_b;
        *t0_keep_out  = t0_t;
        *nr_keep_out  = nr_t;
        Vt_all        = NULL;
        Xt_pos        = NULL;
        Yt            = NULL;
        Res_b         = NULL;
    }

    free(Lt_ok);
    free(Lt_all);
    free(Vt_all);
    free(C_adj);
    free(Y_tail);
    free(Res_b);
    free(Yt);
    free(Zd_t);
    free(Xt_pos);
}

/* 5. Unfold final (V_sol, Vt_all) with exact DC-preserving norm clamp & head+tail MSE */
static void diff_clamp_and_eval_mse(uint32_t      P,
                                    uint32_t      b,
                                    uint32_t      diag_tail,
                                    const float  *hist_x,
                                    uint32_t      NBmode,
                                    uint32_t      s0,
                                    const double *alpha_vec,
                                    const double *cap_vec,
                                    const double *V_pri,
                                    double       *V_sol,
                                    const double *Vt_all,
                                    double       *W_pos_out,
                                    double       *W_tail_out,
                                    const double *Xt_keep,
                                    const double *Yt_keep,
                                    double       *Res_keep,
                                    uint32_t      t0_keep,
                                    uint32_t      nr_keep,
                                    double       *blk_mse_out)
{
    uint32_t D   = P * b;
    uint32_t pm1 = P - 1u;
    uint32_t Dd  = pm1 * b;

    eofpf_unfold_diff_cols_to_pos(alpha_vec, V_sol, P, b, W_pos_out);
    for (uint32_t j = 0; j < b; j++)
    {
        if (Vt_all != NULL && diag_tail > 0u)
        {
            const double *vt = &Vt_all[(size_t) j * diag_tail];
            double       *wt = &W_tail_out[(size_t) j * diag_tail];
            W_pos_out[(size_t) (pm1 * b + j) * b + j] += vt[0];
            if (diag_tail == 1u)
            {
                wt[0] = -vt[0];
            }
            else
            {
                for (uint32_t u = 0; u + 1u < diag_tail; u++)
                {
                    wt[u] = vt[u + 1u] - vt[u];
                }
                wt[diag_tail - 1u] = -vt[diag_tail - 1u];
            }
        }

        double hard_n2 = 1.5 * cap_vec[j];
        double n2_j    = 0.0;
        for (uint32_t d = 0; d < D; d++)
        {
            double wv = W_pos_out[(size_t) d * b + j];
            n2_j     += wv * wv;
        }
        if (W_tail_out != NULL && diag_tail > 0u)
        {
            for (uint32_t u = 0; u < diag_tail; u++)
            {
                double wv = W_tail_out[(size_t) j * diag_tail + u];
                n2_j     += wv * wv;
            }
        }
        if (n2_j > hard_n2)
        {
            /* Binary-search blend toward (V_pri[:, j], 0): preserves exact self-DC & 0 cross-DC */
            double lo = 0.0;
            double hi = 1.0;
            for (int bs = 0; bs < 18; bs++)
            {
                double mid = 0.5 * (lo + hi);
                double n2m = 0.0;
                for (uint32_t i = 0; i < b; i++)
                {
                    double v_prev = 0.0;
                    for (uint32_t k = 0; k < pm1; k++)
                    {
                        size_t idx = (size_t) (k * b + i) * b + j;
                        double vk  = V_pri[idx] + mid * (V_sol[idx] - V_pri[idx]);
                        double wk  = (k == 0u) ? ((i == j) ? (alpha_vec[j] + vk) : vk)
                                               : (vk - v_prev);
                        n2m       += wk * wk;
                        v_prev     = vk;
                    }
                    double w_last = -v_prev;
                    if (i == j && Vt_all != NULL && diag_tail > 0u)
                    {
                        w_last += mid * Vt_all[(size_t) j * diag_tail];
                    }
                    n2m += w_last * w_last;
                }
                if (Vt_all != NULL && diag_tail > 0u)
                {
                    const double *vt = &Vt_all[(size_t) j * diag_tail];
                    if (diag_tail == 1u)
                    {
                        double w0 = -mid * vt[0];
                        n2m      += w0 * w0;
                    }
                    else
                    {
                        for (uint32_t u = 0; u + 1u < diag_tail; u++)
                        {
                            double wu = mid * (vt[u + 1u] - vt[u]);
                            n2m      += wu * wu;
                        }
                        double wl = -mid * vt[diag_tail - 1u];
                        n2m      += wl * wl;
                    }
                }
                if (n2m <= hard_n2)
                {
                    lo = mid;
                }
                else
                {
                    hi = mid;
                }
            }
            for (uint32_t r = 0; r < Dd; r++)
            {
                size_t idx = (size_t) r * b + j;
                V_sol[idx] = V_pri[idx] + lo * (V_sol[idx] - V_pri[idx]);
            }
            /* Re-unfold column j only */
            for (uint32_t i = 0; i < b; i++)
            {
                double v_prev = 0.0;
                for (uint32_t k = 0; k < pm1; k++)
                {
                    size_t idx     = (size_t) (k * b + i) * b + j;
                    double vk      = V_sol[idx];
                    W_pos_out[idx] = (k == 0u) ? ((i == j) ? (alpha_vec[j] + vk) : vk)
                                               : (vk - v_prev);
                    v_prev         = vk;
                }
                W_pos_out[(size_t) (pm1 * b + i) * b + j] = -v_prev;
            }
            if (Vt_all != NULL && diag_tail > 0u)
            {
                const double *vt = &Vt_all[(size_t) j * diag_tail];
                double       *wt = &W_tail_out[(size_t) j * diag_tail];
                W_pos_out[(size_t) (pm1 * b + j) * b + j] += lo * vt[0];
                if (diag_tail == 1u)
                {
                    wt[0] = -lo * vt[0];
                }
                else
                {
                    for (uint32_t u = 0; u + 1u < diag_tail; u++)
                    {
                        wt[u] = lo * (vt[u + 1u] - vt[u]);
                    }
                    wt[diag_tail - 1u] = -lo * vt[diag_tail - 1u];
                }
            }
        }
    }

    /* Exact full-filter (head + tail) block training MSE when tail is active */
    if (blk_mse_out != NULL && Xt_keep != NULL && Yt_keep != NULL && Res_keep != NULL &&
        nr_keep > 0u)
    {
        memcpy(Res_keep, Yt_keep, sizeof(double) * (size_t) nr_keep * b);
        cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, (int) nr_keep, (int) b, (int) D,
                    -1.0, Xt_keep, (int) D, W_pos_out, (int) b, 1.0, Res_keep, (int) b);
        double mse_acc = 0.0;
#pragma omp parallel for schedule(static) reduction(+ : mse_acc)
        for (uint32_t r = 0; r < nr_keep; r++)
        {
            uint32_t      tk    = t0_keep + r;
            const double *res_r = &Res_keep[(size_t) r * b];
            for (uint32_t j = 0; j < b; j++)
            {
                double        e  = res_r[j];
                uint32_t      m  = s0 + j;
                const double *wt = &W_tail_out[(size_t) j * diag_tail];
                for (uint32_t u = 0; u < diag_tail; u++)
                {
                    e -= wt[u] * (double) hist_x[(size_t) (tk - (P + u)) * NBmode + m];
                }
                mse_acc += e * e;
            }
        }
        *blk_mse_out = mse_acc / (double) nr_keep;
    }
}

/**
 * Unified Difference-Basis Block-EOF solver operating directly on any block's (G_blk, R_blk).
 *
 * Applies the exact bidiagonal congruence transform T = L (x) I_b (1 level + P-1 differences)
 * to (G_blk, R_blk) so every block inherits exact self-DC gain, identically zero cross-mode DC
 * leakage, dynamic-increment sqrt-trace ridge conditioning, SNR-adaptive EWMA prior / norm cap,
 * and optional 2-iteration exact BCD self-diagonal tail extension (lags P..P_diag-1) for ALL
 * modes — compatible with exponential chunk-Gram (gram_halflife), regime_kmax, and windlayers.
 */
int eofpf_solve_unified_diff_block(const EOFPF_SOLVER_CFG *cfg,
                                   const double           *G_blk,
                                   const double           *R_blk,
                                   uint32_t                P,
                                   uint32_t                b,
                                   uint32_t                diag_tail,
                                   const float            *hist_x,
                                   const float            *hist_fm,
                                   int                     use_fx,
                                   uint32_t                fx_t0,
                                   uint32_t                NBmode,
                                   uint32_t                s0,
                                   uint32_t                n_valid,
                                   uint32_t                max_tail_rows,
                                   uint32_t                lat_i,
                                   double                  lat_a,
                                   double                  w_emp,
                                   double                  w_tot,
                                   double                  reg_init,
                                   double                  max_norm2,
                                   double                  max_dc,
                                   double                 *W_pos_out,
                                   double                 *W_tail_out,
                                   double                 *lam_used_out,
                                   double                 *blk_mse_out)
{
    uint32_t D = P * b;
    if (blk_mse_out != NULL)
    {
        *blk_mse_out = -1.0;
    }
    if (P < 2u || b == 0u)
    {
        memset(W_pos_out, 0, sizeof(double) * (size_t) D * b);
        if (W_tail_out != NULL && diag_tail > 0u)
        {
            memset(W_tail_out, 0, sizeof(double) * (size_t) b * diag_tail);
        }
        return 0;
    }

    uint32_t Dd = (P - 1u) * b;

    double *G_tmp   = (double *) malloc(sizeof(double) * (size_t) D * D);
    double *G_diff  = (double *) malloc(sizeof(double) * (size_t) D * D);
    double *R_diff  = (double *) malloc(sizeof(double) * (size_t) D * b);
    double *Gdd     = (double *) malloc(sizeof(double) * (size_t) Dd * Dd);
    double *A_dd    = (double *) malloc(sizeof(double) * (size_t) Dd * Dd);
    double *RHS0    = (double *) malloc(sizeof(double) * (size_t) Dd * b);
    double *V_pri_u = (double *) calloc((size_t) Dd * b, sizeof(double));
    double *V_pri   = (double *) calloc((size_t) Dd * b, sizeof(double));
    double *V_sol   = (double *) calloc((size_t) Dd * b, sizeof(double));
    double *B_mat   = (double *) malloc(sizeof(double) * (size_t) Dd * b);
    double *U_r     = (double *) malloc(sizeof(double) * (size_t) Dd * b);
    double *U_g     = (double *) malloc(sizeof(double) * (size_t) Dd * b);
    double *d_sc    = (double *) malloc(sizeof(double) * (size_t) Dd);
    if (!G_tmp || !G_diff || !R_diff || !Gdd || !A_dd || !RHS0 || !V_pri_u || !V_pri || !V_sol ||
        !B_mat || !U_r || !U_g || !d_sc)
    {
        free(d_sc);
        free(U_g);
        free(U_r);
        free(B_mat);
        free(V_sol);
        free(V_pri);
        free(V_pri_u);
        free(RHS0);
        free(A_dd);
        free(Gdd);
        free(R_diff);
        free(G_diff);
        free(G_tmp);
        return 0;
    }

    diff_congruence_transform(G_blk, R_blk, P, b, G_tmp, G_diff, R_diff, Gdd);

    double alpha_max[EOFPF_MAX_BLOCK];
    double alpha_vec[EOFPF_MAX_BLOCK];
    double cap_vec[EOFPF_MAX_BLOCK];
    double sj_vec[EOFPF_MAX_BLOCK];
    double wn_mult[EOFPF_MAX_BLOCK];
    diff_build_snr_schedule(cfg, G_diff, Gdd, P, b, max_norm2, max_dc, alpha_max, alpha_vec,
                            cap_vec, sj_vec, wn_mult, V_pri_u);

    double lam_rel_used = reg_init;
    int    solved = diff_schur_solve_head(G_diff, R_diff, Gdd, V_pri_u, alpha_max, cap_vec, sj_vec,
                                          wn_mult, P, b, diag_tail, w_tot, reg_init, d_sc, A_dd,
                                          B_mat, U_r, U_g, alpha_vec, V_sol, W_pos_out,
                                          &lam_rel_used);
    if (!solved)
    {
        memset(W_pos_out, 0, sizeof(double) * (size_t) D * b);
        if (W_tail_out != NULL && diag_tail > 0u)
        {
            memset(W_tail_out, 0, sizeof(double) * (size_t) b * diag_tail);
        }
        if (lam_used_out != NULL)
        {
            *lam_used_out = lam_rel_used;
        }
        free(d_sc);
        free(U_g);
        free(U_r);
        free(B_mat);
        free(V_sol);
        free(V_pri);
        free(V_pri_u);
        free(RHS0);
        free(A_dd);
        free(Gdd);
        free(R_diff);
        free(G_diff);
        free(G_tmp);
        return 0;
    }

    /* Populate V_pri and RHS0 at optimal alpha_vec for tail BCD & DC-preserving norm clamp */
    for (uint32_t r = 0; r < Dd; r++)
    {
        const double *gd0_r = &G_diff[(size_t) (r + b) * D];
        const double *rdy_r = &R_diff[(size_t) (r + b) * b];
        const double *vpu_r = &V_pri_u[(size_t) r * b];
        double       *vp_r  = &V_pri[(size_t) r * b];
        double       *rh_r  = &RHS0[(size_t) r * b];
        for (uint32_t j = 0; j < b; j++)
        {
            vp_r[j] = alpha_vec[j] * vpu_r[j];
            rh_r[j] = rdy_r[j] - gd0_r[j] * alpha_vec[j];
        }
    }

    double  *Vt_all   = NULL;
    double  *Xt_keep  = NULL;
    double  *Yt_keep  = NULL;
    double  *Res_keep = NULL;
    uint32_t t0_keep  = 0u;
    uint32_t nr_keep  = 0u;
    if (diag_tail > 0u && W_tail_out != NULL)
    {
        memset(W_tail_out, 0, sizeof(double) * (size_t) b * diag_tail);
        diff_bcd_tail_extension(cfg, P, b, diag_tail, hist_x, hist_fm, use_fx, fx_t0, NBmode, s0,
                                n_valid, max_tail_rows, lat_i, lat_a, w_emp, reg_init, lam_rel_used,
                                alpha_vec, d_sc, RHS0, V_pri, A_dd, V_sol, W_pos_out, &Vt_all,
                                &Xt_keep, &Yt_keep, &Res_keep, &t0_keep, &nr_keep);
    }

    diff_clamp_and_eval_mse(P, b, diag_tail, hist_x, NBmode, s0, alpha_vec, cap_vec, V_pri, V_sol,
                            Vt_all, W_pos_out, W_tail_out, Xt_keep, Yt_keep, Res_keep, t0_keep,
                            nr_keep, blk_mse_out);

    if (lam_used_out != NULL)
    {
        *lam_used_out = lam_rel_used;
    }
    free(Res_keep);
    free(Yt_keep);
    free(Xt_keep);
    free(Vt_all);
    free(d_sc);
    free(U_g);
    free(U_r);
    free(B_mat);
    free(V_sol);
    free(V_pri);
    free(V_pri_u);
    free(RHS0);
    free(A_dd);
    free(Gdd);
    free(R_diff);
    free(G_diff);
    free(G_tmp);
    return 1;
}

void eofpf_diff_blend_phys_prior(const EOFPF_PHYS_PRIOR *phys,
                                 uint32_t                blk,
                                 uint32_t                P,
                                 uint32_t                b,
                                 double                  w_emp,
                                 double                  n_prior,
                                 double                 *G_blk,
                                 double                 *R_blk,
                                 double                 *A_scratch,
                                 double                 *W_scratch,
                                 double                 *prior_y2_out,
                                 double                 *w_prior_out)
{
    /* High-persistence / vibration-rich modes (var(x)/var(dx) >> 100)
     * suffer 1e-3*var(x) phantom white-noise inflation in eoflin_phys
     * when transformed into difference space, and carry non-frozen-flow
     * telescope vibrations. Smoothly taper the wind-only prior via
     * symmetric PSD congruence g_w[j] = sqrt(1 - sj * emp_ramp) once
     * empirical data is available (keeping 100% prior on cold start). */
    uint32_t D = P * b;
    memcpy(A_scratch, G_blk, sizeof(double) * (size_t) D * D);
    memcpy(W_scratch, R_blk, sizeof(double) * (size_t) D * b);

    double emp_ramp = (w_emp - 512.0) / 1024.0;
    if (emp_ramp < 0.0)
    {
        emp_ramp = 0.0;
    }
    if (emp_ramp > 1.0)
    {
        emp_ramp = 1.0;
    }

    double g_w[EOFPF_MAX_BLOCK];
    double sum_gw2 = 0.0;
    for (uint32_t j = 0; j < b; j++)
    {
        double c0  = A_scratch[(size_t) j * D + j];
        double c1  = A_scratch[(size_t) (b + j) * D + (b + j)];
        double c01 = A_scratch[(size_t) j * D + (b + j)];
        double vdx = c0 + c1 - 2.0 * c01;
        double rat = (vdx > 1.0e-30 && c0 > vdx) ? (c0 / vdx) : 1.0;
        double sj  = (log10(rat) - 2.0) / 1.5;
        if (sj < 0.0)
        {
            sj = 0.0;
        }
        if (sj > 1.0)
        {
            sj = 1.0;
        }
        double gw2 = 1.0 - sj * emp_ramp;
        if (gw2 < 0.0)
        {
            gw2 = 0.0;
        }
        g_w[j]   = sqrt(gw2);
        sum_gw2 += gw2;
    }

    double tmp_py2 = 0.0;
    eofpf_phys_blend_block(phys, blk, G_blk, R_blk, w_emp, n_prior, G_blk, R_blk, &tmp_py2);
    for (uint32_t k1 = 0; k1 < P; k1++)
    {
        for (uint32_t i = 0; i < b; i++)
        {
            size_t r_idx = (size_t) k1 * b + i;
            double gwi   = g_w[i];
            for (uint32_t k2 = 0; k2 < P; k2++)
            {
                for (uint32_t j = 0; j < b; j++)
                {
                    size_t c_idx = (size_t) k2 * b + j;
                    size_t off   = r_idx * D + c_idx;
                    G_blk[off]   = A_scratch[off] + (gwi * g_w[j]) * (G_blk[off] - A_scratch[off]);
                }
            }
            for (uint32_t j = 0; j < b; j++)
            {
                size_t roff = r_idx * b + j;
                R_blk[roff] = W_scratch[roff] + (gwi * g_w[j]) * (R_blk[roff] - W_scratch[roff]);
            }
        }
    }

    double mean_gw2 = sum_gw2 / (double) b;
    double prior_y2 = 0.0;
    for (uint32_t j = 0; j < b; j++)
    {
        double dy2 = G_blk[(size_t) j * D + j] - A_scratch[(size_t) j * D + j];
        if (dy2 > 0.0)
        {
            prior_y2 += dy2;
        }
    }
    *prior_y2_out = prior_y2;
    *w_prior_out  = n_prior * mean_gw2;
}
