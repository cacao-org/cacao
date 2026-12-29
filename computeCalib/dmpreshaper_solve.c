// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    dmpreshaper_solve.c
 * @brief   Constrained Cholesky normal-equation solvers, gain capping & diagnostics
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

int ps_build_act_map(const double *inm_raw,
                     size_t        dmx,
                     size_t        dmy,
                     size_t        n_in,
                     PS_ACT_MAP   *amap)
{
    memset(amap, 0, sizeof(*amap));
    const size_t n_dm = dmx * dmy;

    amap->mode_ax  = (int *) calloc(n_in, sizeof(int));
    amap->mode_ay  = (int *) calloc(n_in, sizeof(int));
    amap->mode_amp = (double *) calloc(n_in, sizeof(double));
    amap->act2mode = (int *) malloc(sizeof(int) * n_dm);
    if (!amap->mode_ax || !amap->mode_ay || !amap->mode_amp || !amap->act2mode)
    {
        ps_free_act_map(amap);
        return -1;
    }

    amap->dmx  = dmx;
    amap->dmy  = dmy;
    amap->n_in = n_in;

    for (size_t i = 0; i < n_dm; i++)
    {
        amap->act2mode[i] = -1;
    }
    for (size_t m = 0; m < n_in; m++)
    {
        const double *mp   = &inm_raw[m * n_dm];
        size_t        best = 0;
        double        babs = fabs(mp[0]);
        for (size_t i = 1; i < n_dm; i++)
        {
            double a = fabs(mp[i]);
            if (a > babs)
            {
                babs = a;
                best = i;
            }
        }
        amap->mode_ax[m]  = (int) (best % dmx);
        amap->mode_ay[m]  = (int) (best / dmx);
        amap->mode_amp[m] = (babs > 1.0e-12) ? mp[best] : 1.0;
        if (amap->act2mode[best] >= 0)
        {
            fprintf(stderr,
                    "compdmpreshaper: warning: duplicate actuator (%d,%d) for modes %d & %zu\n",
                    amap->mode_ax[m], amap->mode_ay[m], amap->act2mode[best], m);
        }
        amap->act2mode[best] = (int) m;
    }
    return 0;
}

void ps_free_act_map(PS_ACT_MAP *amap)
{
    if (amap == NULL)
    {
        return;
    }
    free(amap->act2mode);
    free(amap->mode_amp);
    free(amap->mode_ay);
    free(amap->mode_ax);
    memset(amap, 0, sizeof(*amap));
}

int ps_solve_mimo_modal(const double *s_work,
                        const double *h_raw,
                        const double *s_tar,
                        const double *w_out,
                        const double *w_act,
                        size_t        len,
                        size_t        n_in,
                        size_t        m_buf,
                        double        lam_ctrl,
                        double        lam_diff,
                        double       *c_kern)
{
    /* Full MIMO coupled spatiotemporal synthesis: A [n_sys x n_sys], B [n_sys x n_in] */
    const size_t n_sys = m_buf * n_in;
    double      *h_mat = (double *) calloc(len * n_in * n_sys, sizeof(double));
    double      *rhs   = (double *) calloc(len * n_in * n_in, sizeof(double));
    double      *a_sys = (double *) calloc(n_sys * n_sys, sizeof(double));
    double      *b_sys = (double *) calloc(n_sys * n_in, sizeof(double));
    if (!h_mat || !rhs || !a_sys || !b_sys)
    {
        free(b_sys);
        free(a_sys);
        free(rhs);
        free(h_mat);
        return -1;
    }

    for (size_t n = 0; n < len; n++)
    {
        for (size_t k = 0; k < m_buf; k++)
        {
            if (n < k)
            {
                continue;
            }
            const double *h_bl = &h_raw[(n - k) * n_in * n_in];
            for (size_t r = 0; r < n_in; r++)
            {
                const double  wr  = w_out[r];
                const double *src = &h_bl[r * n_in];
                double       *dst = &h_mat[(n * n_in + r) * n_sys + k * n_in];
                for (size_t c = 0; c < n_in; c++)
                {
                    dst[c] = wr * src[c];
                }
            }
        }
        const double *s_bl = &s_work[n * n_in * n_in];
        for (size_t r = 0; r < n_in; r++)
        {
            const double wr    = w_out[r];
            double      *r_row = &rhs[(n * n_in + r) * n_in];
            for (size_t c = 0; c < n_in; c++)
            {
                double target = (r == c) ? s_tar[n] : 0.0;
                r_row[c]      = wr * (target - s_bl[r * n_in + c]);
            }
        }
    }

    const size_t n_rows = len * n_in;
#if defined(HAVE_MKL) || defined(HAVE_OPENBLAS)
    cblas_dsyrk(CblasRowMajor, CblasUpper, CblasTrans, (int) n_sys, (int) n_rows, 1.0, h_mat,
                (int) n_sys, 0.0, a_sys, (int) n_sys);
    cblas_dgemm(CblasRowMajor, CblasTrans, CblasNoTrans, (int) n_sys, (int) n_in, (int) n_rows,
                1.0, h_mat, (int) n_sys, rhs, (int) n_in, 0.0, b_sys, (int) n_in);
#else
#    ifdef _OPENMP
#        pragma omp parallel for schedule(static)
#    endif
    for (size_t i = 0; i < n_sys; i++)
    {
        for (size_t j = i; j < n_sys; j++)
        {
            double sum = 0.0;
            for (size_t r = 0; r < n_rows; r++)
            {
                sum += h_mat[r * n_sys + i] * h_mat[r * n_sys + j];
            }
            a_sys[i * n_sys + j] = sum;
        }
        for (size_t c = 0; c < n_in; c++)
        {
            double sum = 0.0;
            for (size_t r = 0; r < n_rows; r++)
            {
                sum += h_mat[r * n_sys + i] * rhs[r * n_in + c];
            }
            b_sys[i * n_in + c] = sum;
        }
    }
#endif
    /* Symmetrize and add physical-energy-weighted Tikhonov + smoothness (C[-1]=0, C[m_buf]=0) */
    for (size_t i = 0; i < n_sys; i++)
    {
        for (size_t j = i + 1; j < n_sys; j++)
        {
            a_sys[j * n_sys + i] = a_sys[i * n_sys + j];
        }
        const size_t m   = i % n_in;
        const double wa2 = w_act[m] * w_act[m];
        a_sys[i * n_sys + i] += (lam_ctrl + 2.0 * lam_diff) * wa2;
    }
    if (lam_diff > 0.0)
    {
        for (size_t k = 0; k + 1 < m_buf; k++)
        {
            for (size_t m = 0; m < n_in; m++)
            {
                const double wa2        = w_act[m] * w_act[m];
                size_t       i1         = k * n_in + m;
                size_t       i2         = (k + 1) * n_in + m;
                a_sys[i1 * n_sys + i2] -= lam_diff * wa2;
                a_sys[i2 * n_sys + i1] -= lam_diff * wa2;
            }
        }
    }

    lapack_int info = LAPACKE_dpotrf(LAPACK_ROW_MAJOR, 'U', (lapack_int) n_sys, a_sys,
                                     (lapack_int) n_sys);
    if (info == 0)
    {
        info = LAPACKE_dpotrs(LAPACK_ROW_MAJOR, 'U', (lapack_int) n_sys, (lapack_int) n_in, a_sys,
                              (lapack_int) n_sys, b_sys, (lapack_int) n_in);
    }
    if (info != 0)
    {
        fprintf(stderr, "compdmpreshaper: Cholesky solve failed (info=%d)\n", (int) info);
        free(b_sys);
        free(a_sys);
        free(rhs);
        free(h_mat);
        return -1;
    }

    memcpy(c_kern, b_sys, sizeof(double) * n_sys * n_in);
    free(b_sys);
    free(a_sys);
    free(rhs);
    free(h_mat);
    return 0;
}

int ps_solve_mimo_stencil(const double     *s_work,
                          const double     *h_raw,
                          const double     *s_tar,
                          const double     *w_out,
                          const double     *w_act,
                          const PS_ACT_MAP *amap,
                          size_t            len,
                          size_t            m_buf,
                          uint32_t          st_rad,
                          uint32_t          st_nb,
                          double            lam_ctrl,
                          double            lam_diff,
                          double           *c_kern)
{
    /* Per-actuator spatially-varying local-stencil MIMO:
     * For each calibrated input actuator m at (ax_m, ay_m), solve an independent
     * local (2R+1)x(2R+1) MIMO Cholesky system driving only calibrated actuators
     * q in N(m) to match target s_tar on m and suppress cross-actuator waves across
     * the observation patch O(m). */
    const size_t dmx      = amap->dmx;
    const size_t dmy      = amap->dmy;
    const size_t n_in     = amap->n_in;
    const int    rad_i    = (int) st_rad;
    const int    obs_r    = rad_i + 3;
    size_t      *loc_q    = (size_t *) malloc(sizeof(size_t) * st_nb);
    size_t      *obs_id   = (size_t *) malloc(sizeof(size_t) * n_in);
    const size_t max_sys  = m_buf * st_nb;
    const size_t max_obs  = (n_in <= 256u) ? n_in : (size_t) ((2 * obs_r + 1) * (2 * obs_r + 1));
    const size_t max_rows = len * ((max_obs < n_in) ? max_obs : n_in);
    double      *h_loc    = (double *) malloc(sizeof(double) * max_rows * max_sys);
    double      *r_loc    = (double *) malloc(sizeof(double) * max_rows);
    double      *a_loc    = (double *) malloc(sizeof(double) * max_sys * max_sys);
    double      *b_loc    = (double *) malloc(sizeof(double) * max_sys);
    if (!loc_q || !obs_id || !h_loc || !r_loc || !a_loc || !b_loc)
    {
        free(b_loc);
        free(a_loc);
        free(r_loc);
        free(h_loc);
        free(obs_id);
        free(loc_q);
        return -1;
    }

    int solve_ok = 1;
    for (size_t m = 0; m < n_in; m++)
    {
        const int ax_m = amap->mode_ax[m];
        const int ay_m = amap->mode_ay[m];

        /* Gather calibrated control neighbors q in (2R+1)x(2R+1) stencil around (ax_m, ay_m) */
        size_t n_loc = 0;
        for (int dy = -rad_i; dy <= rad_i; dy++)
        {
            int qy = ay_m + dy;
            if (qy < 0 || qy >= (int) dmy)
            {
                continue;
            }
            for (int dx = -rad_i; dx <= rad_i; dx++)
            {
                int qx = ax_m + dx;
                if (qx < 0 || qx >= (int) dmx)
                {
                    continue;
                }
                int qm = amap->act2mode[(size_t) qy * dmx + (size_t) qx];
                if (qm >= 0)
                {
                    loc_q[n_loc++] = (size_t) qm;
                }
            }
        }
        if (n_loc == 0)
        {
            loc_q[n_loc++] = m;
        }

        /* Gather observation actuators r in O(m) (all calibrated actuators when n_in <= 256) */
        size_t n_obs = 0;
        if (n_in <= 256u)
        {
            for (size_t r = 0; r < n_in; r++)
            {
                obs_id[n_obs++] = r;
            }
        }
        else
        {
            for (int dy = -obs_r; dy <= obs_r; dy++)
            {
                int ry = ay_m + dy;
                if (ry < 0 || ry >= (int) dmy)
                {
                    continue;
                }
                for (int dx = -obs_r; dx <= obs_r; dx++)
                {
                    int rx = ax_m + dx;
                    if (rx < 0 || rx >= (int) dmx)
                    {
                        continue;
                    }
                    int rm = amap->act2mode[(size_t) ry * dmx + (size_t) rx];
                    if (rm >= 0)
                    {
                        obs_id[n_obs++] = (size_t) rm;
                    }
                }
            }
        }

        const size_t n_sys_loc = m_buf * n_loc;
        const size_t n_rows    = len * n_obs;
        memset(h_loc, 0, sizeof(double) * n_rows * n_sys_loc);

        for (size_t n = 0; n < len; n++)
        {
            for (size_t ir = 0; ir < n_obs; ir++)
            {
                const size_t r   = obs_id[ir];
                const double wr  = w_out[r];
                const size_t row = n * n_obs + ir;
                const double tar = (r == m) ? s_tar[n] : 0.0;
                r_loc[row]       = wr * (tar - s_work[(n * n_in + r) * n_in + m]);

                const size_t k_lim = (n + 1 < m_buf) ? (n + 1) : m_buf;
                for (size_t k = 0; k < k_lim; k++)
                {
                    const double *h_row = &h_raw[((n - k) * n_in + r) * n_in];
                    double       *dst   = &h_loc[row * n_sys_loc + k * n_loc];
                    for (size_t iq = 0; iq < n_loc; iq++)
                    {
                        dst[iq] = wr * h_row[loc_q[iq]];
                    }
                }
            }
        }

#if defined(HAVE_MKL) || defined(HAVE_OPENBLAS)
        cblas_dsyrk(CblasRowMajor, CblasUpper, CblasTrans, (int) n_sys_loc, (int) n_rows, 1.0,
                    h_loc, (int) n_sys_loc, 0.0, a_loc, (int) n_sys_loc);
        cblas_dgemv(CblasRowMajor, CblasTrans, (int) n_rows, (int) n_sys_loc, 1.0, h_loc,
                    (int) n_sys_loc, r_loc, 1, 0.0, b_loc, 1);
#else
        for (size_t i = 0; i < n_sys_loc; i++)
        {
            for (size_t j = i; j < n_sys_loc; j++)
            {
                double sum = 0.0;
                for (size_t row = 0; row < n_rows; row++)
                {
                    sum += h_loc[row * n_sys_loc + i] * h_loc[row * n_sys_loc + j];
                }
                a_loc[i * n_sys_loc + j] = sum;
            }
            double bsum = 0.0;
            for (size_t row = 0; row < n_rows; row++)
            {
                bsum += h_loc[row * n_sys_loc + i] * r_loc[row];
            }
            b_loc[i] = bsum;
        }
#endif
        for (size_t i = 0; i < n_sys_loc; i++)
        {
            for (size_t j = i + 1; j < n_sys_loc; j++)
            {
                a_loc[j * n_sys_loc + i] = a_loc[i * n_sys_loc + j];
            }
            const size_t q   = loc_q[i % n_loc];
            const double wa2 = w_act[q] * w_act[q];
            a_loc[i * n_sys_loc + i] += (lam_ctrl + 2.0 * lam_diff) * wa2;
        }
        if (lam_diff > 0.0)
        {
            for (size_t k = 0; k + 1 < m_buf; k++)
            {
                for (size_t iq = 0; iq < n_loc; iq++)
                {
                    const size_t q   = loc_q[iq];
                    const double wa2 = w_act[q] * w_act[q];
                    const size_t i1  = k * n_loc + iq;
                    const size_t i2  = (k + 1) * n_loc + iq;
                    a_loc[i1 * n_sys_loc + i2] -= lam_diff * wa2;
                    a_loc[i2 * n_sys_loc + i1] -= lam_diff * wa2;
                }
            }
        }

        lapack_int info = LAPACKE_dpotrf(LAPACK_ROW_MAJOR, 'U', (lapack_int) n_sys_loc, a_loc,
                                         (lapack_int) n_sys_loc);
        if (info == 0)
        {
            info = LAPACKE_dpotrs(LAPACK_ROW_MAJOR, 'U', (lapack_int) n_sys_loc, 1, a_loc,
                                  (lapack_int) n_sys_loc, b_loc, 1);
        }
        if (info != 0)
        {
            fprintf(stderr,
                    "compdmpreshaper: KMODE=4 local Cholesky failed (act m=%zu, info=%d)\n", m,
                    (int) info);
            solve_ok = 0;
            break;
        }

        for (size_t k = 0; k < m_buf; k++)
        {
            for (size_t iq = 0; iq < n_loc; iq++)
            {
                const size_t q = loc_q[iq];
                c_kern[(k * n_in + q) * n_in + m] = b_loc[k * n_loc + iq];
            }
        }
    }

    free(b_loc);
    free(a_loc);
    free(r_loc);
    free(h_loc);
    free(obs_id);
    free(loc_q);
    return solve_ok ? 0 : -1;
}

int ps_solve_siso(const double *s_work,
                  const double *s_tar,
                  uint32_t      kmode,
                  size_t        len,
                  size_t        n_in,
                  size_t        m_buf,
                  double        lam_ctrl,
                  double        lam_diff,
                  double       *c_kern)
{
    /* Mode 1 (per-mode decoupled SISO), Mode 2 (uniform SISO), or Mode 3 (per-actuator SISO) */
    const size_t n_solves = (kmode == 2u) ? 1u : n_in;
    double      *a_siso   = (double *) malloc(sizeof(double) * m_buf * m_buf);
    double      *b_siso   = (double *) malloc(sizeof(double) * m_buf);
    double      *s_1d     = (double *) malloc(sizeof(double) * len);
    double      *h_1d     = (double *) malloc(sizeof(double) * len);
    if (!a_siso || !b_siso || !s_1d || !h_1d)
    {
        free(h_1d);
        free(s_1d);
        free(b_siso);
        free(a_siso);
        return -1;
    }

    for (size_t m = 0; m < n_solves; m++)
    {
        for (size_t n = 0; n < len; n++)
        {
            if (kmode == 1u || kmode == 3u)
            {
                s_1d[n] = s_work[(n * n_in + m) * n_in + m];
            }
            else
            {
                double tr = 0.0;
                for (size_t i = 0; i < n_in; i++)
                {
                    tr += s_work[(n * n_in + i) * n_in + i];
                }
                s_1d[n] = tr / (double) n_in;
            }
            h_1d[n] = s_1d[n] - ((n > 0) ? s_1d[n - 1] : 0.0);
        }

        memset(a_siso, 0, sizeof(double) * m_buf * m_buf);
        memset(b_siso, 0, sizeof(double) * m_buf);
        for (size_t i = 0; i < m_buf; i++)
        {
            for (size_t j = i; j < m_buf; j++)
            {
                double sum = 0.0;
                for (size_t n = j; n < len; n++)
                {
                    sum += h_1d[n - i] * h_1d[n - j];
                }
                a_siso[i * m_buf + j] = sum;
                a_siso[j * m_buf + i] = sum;
            }
            a_siso[i * m_buf + i] += lam_ctrl + 2.0 * lam_diff;
            if (i + 1 < m_buf)
            {
                a_siso[i * m_buf + (i + 1)] -= lam_diff;
                a_siso[(i + 1) * m_buf + i] -= lam_diff;
            }
            double bsum = 0.0;
            for (size_t n = i; n < len; n++)
            {
                bsum += h_1d[n - i] * (s_tar[n] - s_1d[n]);
            }
            b_siso[i] = bsum;
        }

        lapack_int info =
            LAPACKE_dpotrf(LAPACK_ROW_MAJOR, 'U', (lapack_int) m_buf, a_siso, (lapack_int) m_buf);
        if (info == 0)
        {
            info = LAPACKE_dpotrs(LAPACK_ROW_MAJOR, 'U', (lapack_int) m_buf, 1, a_siso,
                                  (lapack_int) m_buf, b_siso, 1);
        }
        if (info != 0)
        {
            fprintf(stderr, "compdmpreshaper: SISO Cholesky failed (m=%zu, info=%d)\n", m,
                    (int) info);
            free(h_1d);
            free(s_1d);
            free(b_siso);
            free(a_siso);
            return -1;
        }

        if (kmode == 1u || kmode == 3u)
        {
            for (size_t k = 0; k < m_buf; k++)
            {
                c_kern[(k * n_in + m) * n_in + m] = b_siso[k];
            }
        }
        else
        {
            for (size_t k = 0; k < m_buf; k++)
            {
                for (size_t i = 0; i < n_in; i++)
                {
                    c_kern[(k * n_in + i) * n_in + i] = b_siso[k];
                }
            }
        }
    }

    free(h_1d);
    free(s_1d);
    free(b_siso);
    free(a_siso);
    return 0;
}

double ps_apply_gain_cap(double *c_kern, size_t m_buf, size_t n_in, float max_gain_cfg)
{
    double max_step_gain = 1.0;
    for (size_t k = 0; k < m_buf; k++)
    {
        for (size_t r = 0; r < n_in; r++)
        {
            for (size_t c = 0; c < n_in; c++)
            {
                double val = ((r == c) ? 1.0 : 0.0) + c_kern[(k * n_in + r) * n_in + c];
                if (fabs(val) > max_step_gain)
                {
                    max_step_gain = fabs(val);
                }
            }
        }
    }
    if (max_gain_cfg > 1.01f && max_step_gain > (double) max_gain_cfg)
    {
        double scale = ((double) max_gain_cfg - 1.0) / (max_step_gain - 1.0);
        for (size_t i = 0; i < m_buf * n_in * n_in; i++)
        {
            c_kern[i] *= scale;
        }
        max_step_gain = (double) max_gain_cfg;
    }
    return max_step_gain;
}

int ps_eval_shaped_diagnostics(const double  *s_work,
                               const double  *h_raw,
                               const double  *c_kern,
                               const double  *s_tar,
                               size_t         len,
                               size_t         n_in,
                               size_t         m_buf,
                               double       **s_shaped_out,
                               PS_DIAG_STATS *stats)
{
    double *s_shaped = (double *) malloc(sizeof(double) * len * n_in * n_in);
    if (s_shaped == NULL)
    {
        return -1;
    }
    memcpy(s_shaped, s_work, sizeof(double) * len * n_in * n_in);

    for (size_t n = 0; n < len; n++)
    {
        double *dst   = &s_shaped[n * n_in * n_in];
        size_t  k_max = (n + 1 < m_buf) ? (n + 1) : m_buf;
        for (size_t k = 0; k < k_max; k++)
        {
            const double *h_bl = &h_raw[(n - k) * n_in * n_in];
            const double *c_bl = &c_kern[k * n_in * n_in];
#if defined(HAVE_MKL) || defined(HAVE_OPENBLAS)
            cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, (int) n_in, (int) n_in,
                        (int) n_in, 1.0, h_bl, (int) n_in, c_bl, (int) n_in, 1.0, dst, (int) n_in);
#else
            for (size_t r = 0; r < n_in; r++)
            {
                for (size_t c = 0; c < n_in; c++)
                {
                    double sum = 0.0;
                    for (size_t q = 0; q < n_in; q++)
                    {
                        sum += h_bl[r * n_in + q] * c_bl[q * n_in + c];
                    }
                    dst[r * n_in + c] += sum;
                }
            }
#endif
        }
    }

    double err_pre_sq  = 0.0;
    double err_post_sq = 0.0;
    double off_pre_pk  = 0.0;
    double off_post_pk = 0.0;
    for (size_t n = 0; n < len; n++)
    {
        double off_b = 0.0;
        double off_a = 0.0;
        for (size_t r = 0; r < n_in; r++)
        {
            for (size_t c = 0; c < n_in; c++)
            {
                double tar = (r == c) ? s_tar[n] : 0.0;
                double vb  = s_work[(n * n_in + r) * n_in + c];
                double va  = s_shaped[(n * n_in + r) * n_in + c];
                err_pre_sq  += (vb - tar) * (vb - tar);
                err_post_sq += (va - tar) * (va - tar);
                if (r != c)
                {
                    off_b += vb * vb;
                    off_a += va * va;
                }
            }
        }
        if (sqrt(off_b) > off_pre_pk)
        {
            off_pre_pk = sqrt(off_b);
        }
        if (sqrt(off_a) > off_post_pk)
        {
            off_post_pk = sqrt(off_a);
        }
    }

    double ov_pre_sum  = 0.0;
    double ov_post_sum = 0.0;
    for (size_t i = 0; i < n_in; i++)
    {
        double pk_b = 0.0;
        double pk_a = 0.0;
        for (size_t n = 0; n < len; n++)
        {
            double vb = s_work[(n * n_in + i) * n_in + i];
            double va = s_shaped[(n * n_in + i) * n_in + i];
            if (vb > pk_b)
            {
                pk_b = vb;
            }
            if (va > pk_a)
            {
                pk_a = va;
            }
        }
        ov_pre_sum  += (pk_b - 1.0) * 100.0;
        ov_post_sum += (pk_a - 1.0) * 100.0;
    }

    const double err_pre  = sqrt(err_pre_sq);
    const double err_post = sqrt(err_post_sq);

    stats->err_before    = err_pre;
    stats->err_after     = err_post;
    stats->err_red_x     = err_pre / ((err_post > 1.0e-12) ? err_post : 1.0e-12);
    stats->ov_before_pct = ov_pre_sum / (double) n_in;
    stats->ov_after_pct  = ov_post_sum / (double) n_in;
    stats->off_red_x     = (off_pre_pk > 1.0e-9)
                               ? (off_pre_pk / ((off_post_pk > 1.0e-12) ? off_post_pk : 1.0e-12))
                               : 1.0;

    *s_shaped_out = s_shaped;
    return 0;
}
