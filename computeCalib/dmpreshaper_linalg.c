// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    dmpreshaper_linalg.c
 * @brief   SVD pseudo-inverse, target step builder and two-sided Toeplitz exposure deconvolution
 */

// MILK_CMAKE_MANDATE_LAPACKE
// MILK_CMAKE_REQUEST_BLAS

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef _OPENMP
#    include <omp.h>
#endif

#include "milk_blas_lapacke.h"

#include "dmpreshaper_internal.h"

/**
 * Compute row-major Moore-Penrose pseudo-inverse helper:
 * Given M [rows x cols] (row-major), compute P [rows x cols] such that:
 *   - if rows <= cols: P @ M^T = I_rows  (left inverse of M^T)
 *   - if rows >  cols: M^T @ P = I_cols
 * Equivalently, P = (M^+) ^ T = U * diag(1/s) * V^T.
 */
int ps_svd_pinv_transpose(const double *mat_in,
                          size_t        rows,
                          size_t        cols,
                          double        svdlim,
                          double       *pinv_t_out)
{
    const size_t k = (rows < cols) ? rows : cols;
    double      *a = (double *) malloc(sizeof(double) * rows * cols);
    double      *s = (double *) malloc(sizeof(double) * k);
    double      *u = (double *) malloc(sizeof(double) * rows * k);
    double     *vt = (double *) malloc(sizeof(double) * k * cols);
    if (!a || !s || !u || !vt)
    {
        free(vt);
        free(u);
        free(s);
        free(a);
        return -1;
    }
    memcpy(a, mat_in, sizeof(double) * rows * cols);

    lapack_int info = LAPACKE_dgesdd(LAPACK_ROW_MAJOR, 'S', (lapack_int) rows, (lapack_int) cols, a,
                                     (lapack_int) cols, s, u, (lapack_int) k, vt,
                                     (lapack_int) cols);
    if (info != 0)
    {
        fprintf(stderr, "compdmpreshaper: LAPACKE_dgesdd failed (info=%d)\n", (int) info);
        free(vt);
        free(u);
        free(s);
        free(a);
        return -1;
    }

    const double s_cut = (s[0] > 0.0) ? (svdlim * s[0]) : 0.0;
    for (size_t j = 0; j < k; j++)
    {
        const double inv_s = (s[j] > s_cut) ? (1.0 / s[j]) : 0.0;
        for (size_t i = 0; i < rows; i++)
        {
            u[i * k + j] *= inv_s;
        }
    }

    /* pinv_t_out [rows x cols] = (U * S^-1) [rows x k] @ VT [k x cols] */
#if defined(HAVE_MKL) || defined(HAVE_OPENBLAS)
    cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, (int) rows, (int) cols, (int) k, 1.0, u,
                (int) k, vt, (int) cols, 0.0, pinv_t_out, (int) cols);
#else
#    ifdef _OPENMP
#        pragma omp parallel for schedule(static)
#    endif
    for (size_t i = 0; i < rows; i++)
    {
        for (size_t c = 0; c < cols; c++)
        {
            double sum = 0.0;
            for (size_t j = 0; j < k; j++)
            {
                sum += u[i * k + j] * vt[j * cols + c];
            }
            pinv_t_out[i * cols + c] = sum;
        }
    }
#endif

    free(vt);
    free(u);
    free(s);
    free(a);
    return 0;
}

double ps_crossing_time(const double *y, size_t len, double dt_sec, double thr)
{
    for (size_t n = 0; n < len; n++)
    {
        if (y[n] >= thr)
        {
            if (n == 0)
            {
                return 0.5 * dt_sec;
            }
            double dy = y[n] - y[n - 1];
            double f  = (dy > 1.0e-12) ? ((thr - y[n - 1]) / dy) : 0.0;
            return ((double) (n - 1) + f + 0.5) * dt_sec;
        }
    }
    return (double) len * dt_sec;
}

void ps_build_target_step(double *s_tar,
                          size_t  len,
                          double  dt_sec,
                          double  delay_sec,
                          double  tau_tar_sec,
                          double  texp_sec)
{
    const size_t sub    = 16;
    const size_t n_fine = len * sub;
    const double dt_f   = dt_sec / (double) sub;

    double *cs = (double *) malloc(sizeof(double) * (n_fine + 1));
    if (cs == NULL)
    {
        for (size_t n = 0; n < len; n++)
        {
            double t = ((double) n + 0.5) * dt_sec;
            s_tar[n] = (t >= delay_sec) ? 1.0 : 0.0;
        }
        return;
    }

    cs[0] = 0.0;
    for (size_t i = 0; i < n_fine; i++)
    {
        double t   = ((double) i + 0.5) * dt_f;
        double val = 0.0;
        if (t >= delay_sec)
        {
            if (tau_tar_sec <= 1.0e-7)
            {
                val = 1.0;
            }
            else
            {
                double x = (t - delay_sec) / tau_tar_sec;
                val      = 1.0 - exp(-x);
            }
        }
        cs[i + 1] = cs[i] + val;
    }

    size_t n_box = (texp_sec > 0.5 * dt_f) ? (size_t) llround(texp_sec / dt_f) : 1;
    if (n_box < 1)
    {
        n_box = 1;
    }

    for (size_t n = 0; n < len; n++)
    {
        size_t idx = n * sub + (sub / 2);
        size_t j0  = (idx + 1 > n_box) ? (idx + 1 - n_box) : 0;
        s_tar[n]   = (cs[idx + 1] - cs[j0]) / (double) n_box;
    }

    free(cs);
}

double ps_estimate_auto_delay(const double *s_work,
                              size_t        len,
                              size_t        n_in,
                              double        dt_sec,
                              double        tau_tar_sec,
                              double        texp_tar_sec)
{
    double  delay_sec = 0.0;
    double *diag_mean = (double *) malloc(sizeof(double) * len);
    double *s_zero    = (double *) malloc(sizeof(double) * len);
    if (diag_mean != NULL && s_zero != NULL)
    {
        for (size_t n = 0; n < len; n++)
        {
            double tr = 0.0;
            for (size_t i = 0; i < n_in; i++)
            {
                tr += s_work[(n * n_in + i) * n_in + i];
            }
            diag_mean[n] = tr / (double) n_in;
        }
        size_t idx_on = 0;
        for (size_t n = 0; n < len; n++)
        {
            if (diag_mean[n] >= 0.02)
            {
                idx_on = n;
                break;
            }
        }
        double d_floor = (idx_on > 0) ? (((double) idx_on - 0.5) * dt_sec) : 0.0;
        ps_build_target_step(s_zero, len, dt_sec, 0.0, tau_tar_sec, texp_tar_sec);
        double t50_raw = ps_crossing_time(diag_mean, len, dt_sec, 0.50);
        double t50_tar = ps_crossing_time(s_zero, len, dt_sec, 0.50);
        double d50     = (t50_raw > t50_tar) ? (t50_raw - t50_tar) : 0.0;
        delay_sec      = (d50 > d_floor) ? d50 : d_floor;
    }
    free(s_zero);
    free(diag_mean);
    return delay_sec;
}

/**
 * Two-sided finite-support Toeplitz exposure deconvolution for a [len, n_in, n_in] step cube.
 *
 * Uses both physical boundary conditions (s_phys[n] = 0 for n < n_on and s_phys[n] = I for
 * n >= n_end) so the tall rectangular boxcar operator B [len x l_act] has full column rank
 * with zero null space even at the periodic camera sinc nulls f = k / T_exp.
 *
 * Return: 0 on success, -1 if deconvolution cannot be applied (caller falls back to raw s_obs).
 */
int ps_deconv_twosided_toeplitz(const double *s_obs,
                                size_t        len,
                                size_t        n_in,
                                size_t        n_box,
                                double        dt_sec,
                                double        lam_dec,
                                double        tmax_ms,
                                double       *s_phys_out,
                                size_t       *out_n_on)
{
    if (n_box < 2 || len <= 2 * n_box + 4)
    {
        return -1;
    }

    size_t n_on = 0;
    for (size_t n = 0; n < len; n++)
    {
        double tr = 0.0;
        for (size_t i = 0; i < n_in; i++)
        {
            tr += s_obs[(n * n_in + i) * n_in + i];
        }
        if (tr / (double) n_in >= 0.015)
        {
            n_on = n;
            break;
        }
    }

    const size_t max_end = len - (n_box - 1);
    const size_t min_end = n_on + 2 * n_box;
    if (min_end >= max_end)
    {
        return -1;
    }

    size_t n_end = (tmax_ms > 0.0) ? (size_t) llround((tmax_ms * 1.0e-3) / dt_sec)
                                   : (size_t) llround(0.018 / dt_sec);
    if (n_end > max_end)
    {
        n_end = max_end;
    }
    if (n_end < min_end)
    {
        n_end = min_end;
    }
    const size_t l_act = n_end - n_on;
    const size_t n_col = n_in * n_in;

    double *b_mat  = (double *) calloc(len * l_act, sizeof(double));
    double *c_tail = (double *) calloc(len, sizeof(double));
    double *w_env  = (double *) malloc(sizeof(double) * l_act);
    double *a_dec  = (double *) calloc(l_act * l_act, sizeof(double));
    double *y_rhs  = (double *) malloc(sizeof(double) * len * n_col);
    double *b_rhs  = (double *) calloc(l_act * n_col, sizeof(double));
    if (!b_mat || !c_tail || !w_env || !a_dec || !y_rhs || !b_rhs)
    {
        free(b_rhs);
        free(y_rhs);
        free(a_dec);
        free(w_env);
        free(c_tail);
        free(b_mat);
        return -1;
    }

    const double inv_box = 1.0 / (double) n_box;
    for (size_t n = 0; n < len; n++)
    {
        for (size_t j = 0; j < n_box; j++)
        {
            if (n < j)
            {
                continue;
            }
            size_t idx = n - j;
            if (idx >= n_on && idx < n_end)
            {
                b_mat[n * l_act + (idx - n_on)] += inv_box;
            }
            else if (idx >= n_end)
            {
                c_tail[n] += inv_box;
            }
        }
    }

    for (size_t k = 0; k < l_act; k++)
    {
        double ex = 1.5 * (((double) k + 0.5) * dt_sec / 0.008);
        if (ex > 4.0)
        {
            ex = 4.0;
        }
        w_env[k] = exp(ex);
    }

    for (size_t n = 0; n < len; n++)
    {
        const double *s_sl = &s_obs[n * n_col];
        double       *y_sl = &y_rhs[n * n_col];
        const double  ct   = c_tail[n];
        for (size_t r = 0; r < n_in; r++)
        {
            for (size_t c = 0; c < n_in; c++)
            {
                size_t m = r * n_in + c;
                y_sl[m]  = s_sl[m] - ((r == c) ? ct : 0.0);
            }
        }
    }

#if defined(HAVE_MKL) || defined(HAVE_OPENBLAS)
    cblas_dsyrk(CblasRowMajor, CblasUpper, CblasTrans, (int) l_act, (int) len, 1.0, b_mat,
                (int) l_act, 0.0, a_dec, (int) l_act);
    cblas_dgemm(CblasRowMajor, CblasTrans, CblasNoTrans, (int) l_act, (int) n_col, (int) len, 1.0,
                b_mat, (int) l_act, y_rhs, (int) n_col, 0.0, b_rhs, (int) n_col);
#else
    for (size_t i = 0; i < l_act; i++)
    {
        for (size_t j = i; j < l_act; j++)
        {
            double sum = 0.0;
            for (size_t n = 0; n < len; n++)
            {
                sum += b_mat[n * l_act + i] * b_mat[n * l_act + j];
            }
            a_dec[i * l_act + j] = sum;
        }
        for (size_t m = 0; m < n_col; m++)
        {
            double sum = 0.0;
            for (size_t n = 0; n < len; n++)
            {
                sum += b_mat[n * l_act + i] * y_rhs[n * n_col + m];
            }
            b_rhs[i * n_col + m] = sum;
        }
    }
#endif

    /* Scale dimensionless lambda_deconv by diag(B^T B) = 1/n_box for NBsubfr invariance */
    const double lam_eff = lam_dec * inv_box;
    const double lam_env = 0.15 * lam_eff;
    const double lam_sm  = 0.85 * lam_eff;
    for (size_t i = 0; i < l_act; i++)
    {
        for (size_t j = i + 1; j < l_act; j++)
        {
            a_dec[j * l_act + i] = a_dec[i * l_act + j];
        }
        a_dec[i * l_act + i] += lam_env * w_env[i] + 2.0 * lam_sm;
        if (i + 1 < l_act)
        {
            a_dec[i * l_act + (i + 1)] -= lam_sm;
            a_dec[(i + 1) * l_act + i] -= lam_sm;
        }
    }

    for (size_t k = 0; k < l_act; k++)
    {
        const double add_env = lam_env * w_env[k];
        for (size_t i = 0; i < n_in; i++)
        {
            b_rhs[k * n_col + i * n_in + i] += add_env;
        }
    }
    for (size_t i = 0; i < n_in; i++)
    {
        b_rhs[(l_act - 1) * n_col + i * n_in + i] += lam_sm;
    }

    lapack_int info =
        LAPACKE_dpotrf(LAPACK_ROW_MAJOR, 'U', (lapack_int) l_act, a_dec, (lapack_int) l_act);
    if (info == 0)
    {
        info = LAPACKE_dpotrs(LAPACK_ROW_MAJOR, 'U', (lapack_int) l_act, (lapack_int) n_col, a_dec,
                              (lapack_int) l_act, b_rhs, (lapack_int) n_col);
    }

    if (info == 0)
    {
        memset(s_phys_out, 0, sizeof(double) * len * n_col);
        for (size_t k = 0; k < l_act; k++)
        {
            memcpy(&s_phys_out[(n_on + k) * n_col], &b_rhs[k * n_col], sizeof(double) * n_col);
        }
        for (size_t n = n_end; n < len; n++)
        {
            double *sl = &s_phys_out[n * n_col];
            for (size_t i = 0; i < n_in; i++)
            {
                sl[i * n_in + i] = 1.0;
            }
        }
        if (out_n_on != NULL)
        {
            *out_n_on = n_on;
        }
    }

    free(b_rhs);
    free(y_rhs);
    free(a_dec);
    free(w_env);
    free(c_tail);
    free(b_mat);
    return (info == 0) ? 0 : -1;
}
