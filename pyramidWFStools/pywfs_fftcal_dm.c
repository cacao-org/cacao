// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

// MILK_CMAKE_MANDATE_LAPACKE
// MILK_CMAKE_REQUEST_BLAS
// MILK_CMAKE_REQUEST_CFITSIO

#ifndef _GNU_SOURCE
#    define _GNU_SOURCE
#endif

/**
 * @file    pywfs_fftcal_dm.c
 * @brief   DM plate compliance, actuator stencil, m2p/p2m projector, gain calibration & dm2m
 */

#include <fftw3.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "milk_blas_lapacke.h"
#include "milk_runnable.h"

#include "pywfs_fftcal_internal.h"

/* Solve optional continuous-facesheet static plate compliance:
 *   (I - k2*L + k4*L^2) U_eff = U_dm
 * using exact symmetric positive-definite banded Cholesky (`LAPACKE_dpbsv`), half-bandwidth 2*dmx. */
int pywfs_cal_apply_plate_compliance(double *U_col_major,
                                     int     dmx,
                                     int     dmy,
                                     int     n_mode,
                                     double  k2,
                                     double  k4)
{
    int      n_act = dmx * dmy;
    int      kd    = 2 * dmx;
    int      ldab  = kd + 1;
    uint8_t *pm    = (uint8_t *) calloc((size_t) n_act, sizeof(uint8_t));
    double   cx    = 0.5 * (double) (dmx - 1);
    double   cy    = 0.5 * (double) (dmy - 1);
    double   rx    = 0.5 * (double) dmx + 0.5;
    double   ry    = 0.5 * (double) dmy + 0.5;
    for (int y = 0; y < dmy; y++)
    {
        for (int x = 0; x < dmx; x++)
        {
            double dx = ((double) x - cx) / rx;
            double dy = ((double) y - cy) / ry;
            if (dx * dx + dy * dy <= 1.0)
            {
                pm[y * dmx + x] = 1u;
            }
        }
    }

    /* Build sparse Laplacian L (up to 5 nonzeros per row) */
    int      *L_cnt  = (int *) calloc((size_t) n_act, sizeof(int));
    int      *L_col  = (int *) calloc((size_t) n_act * 5u, sizeof(int));
    double   *L_val  = (double *) calloc((size_t) n_act * 5u, sizeof(double));
    const int dy4[4] = { -1, 1, 0, 0 };
    const int dx4[4] = { 0, 0, -1, 1 };

    for (int y = 0; y < dmy; y++)
    {
        for (int x = 0; x < dmx; x++)
        {
            int idx = y * dmx + x;
            if (!pm[idx]) continue;
            int cnt = 0;
            int deg = 0;
            for (int d = 0; d < 4; d++)
            {
                int ny = y + dy4[d];
                int nx = x + dx4[d];
                if (ny >= 0 && ny < dmy && nx >= 0 && nx < dmx && pm[ny * dmx + nx])
                {
                    L_col[idx * 5 + cnt] = ny * dmx + nx;
                    L_val[idx * 5 + cnt] = 1.0;
                    cnt++;
                    deg++;
                }
            }
            L_col[idx * 5 + cnt] = idx;
            L_val[idx * 5 + cnt] = -(double) deg;
            L_cnt[idx]           = cnt + 1;
        }
    }

    /* Assemble upper banded SPD matrix AB in LAPACK column-major upper band format:
     * AB[kd + i - j + j * ldab] = A(i, j) for j - kd <= i <= j */
    double *AB = (double *) calloc((size_t) ldab * (size_t) n_act, sizeof(double));
    for (int i = 0; i < n_act; i++)
    {
        /* +I */
        AB[(size_t) i * (size_t) ldab + (size_t) kd] += 1.0;
        /* -k2 * L */
        for (int a = 0; a < L_cnt[i]; a++)
        {
            int j = L_col[i * 5 + a];
            if (j >= i && j - i <= kd)
            {
                AB[(size_t) j * (size_t) ldab + (size_t) (kd + i - j)] -= k2 * L_val[i * 5 + a];
            }
        }
        /* +k4 * (L^2): L is symmetric, so (L^2)_{i,j} = sum_m L_{i,m} L_{m,j} */
        if (k4 > 0.0)
        {
            for (int a = 0; a < L_cnt[i]; a++)
            {
                int    m   = L_col[i * 5 + a];
                double lim = L_val[i * 5 + a];
                for (int b = 0; b < L_cnt[m]; b++)
                {
                    int j = L_col[m * 5 + b];
                    if (j >= i && j - i <= kd)
                    {
                        AB[(size_t) j * (size_t) ldab + (size_t) (kd + i - j)] +=
                            k4 * lim * L_val[m * 5 + b];
                    }
                }
            }
        }
    }
    free(pm);
    free(L_cnt);
    free(L_col);
    free(L_val);

    lapack_int info = LAPACKE_dpbsv(LAPACK_COL_MAJOR, 'U', (lapack_int) n_act, (lapack_int) kd,
                                    (lapack_int) n_mode, AB, (lapack_int) ldab, U_col_major,
                                    (lapack_int) n_act);
    free(AB);
    return (info == 0) ? 0 : -1;
}

/* Precompute 4x4 DM-to-pupil stencil (Catmull-Rom if if_coupling <= 0, else Gaussian) */
void pywfs_cal_build_dm_stencil(const int *act_yx,
                                int        n_pup_f,
                                int        n_wf_f,
                                int        dmx,
                                int        dmy,
                                double     dm_diam,
                                double     if_coupling,
                                int       *st_idx,
                                double    *st_w,
                                int       *st_cnt)
{
    double span_x  = dm_diam * (double) n_wf_f;
    double span_y  = dm_diam * (double) n_wf_f;
    double ctr     = 0.5 * (double) (n_wf_f - 1);
    double px_x    = span_x / (double) (dmx - 1);
    double px_y    = span_y / (double) (dmy - 1);
    double x0      = ctr - 0.5 * span_x;
    double y0      = ctr - 0.5 * span_y;
    int    bicubic = (if_coupling <= 0.0) ? 1 : 0;
    double ifc     = if_coupling;
    if (ifc < 0.005) ifc = 0.005;
    if (ifc > 0.45) ifc = 0.45;
    double g_alpha = -log(ifc);

    for (int p = 0; p < n_pup_f; p++)
    {
        int    jy  = act_yx[p] / n_wf_f;
        int    ix  = act_yx[p] % n_wf_f;
        double fy  = ((double) jy - y0) / px_y;
        double fx  = ((double) ix - x0) / px_x;
        int    ay0 = (int) floor(fy) - 1;
        int    ax0 = (int) floor(fx) - 1;
        if (bicubic)
        {
            double wy[4];
            double wx[4];
            for (int d = 0; d < 4; d++)
            {
                double ty = fabs(fy - (double) (ay0 + d));
                double tx = fabs(fx - (double) (ax0 + d));
                wy[d]     = (ty < 1.0)
                                ? (((1.5 * ty - 2.5) * ty) * ty + 1.0)
                                : ((ty < 2.0) ? ((((-0.5 * ty + 2.5) * ty) - 4.0) * ty + 2.0)
                                              : 0.0);
                wx[d]     = (tx < 1.0)
                                ? (((1.5 * tx - 2.5) * tx) * tx + 1.0)
                                : ((tx < 2.0) ? ((((-0.5 * tx + 2.5) * tx) - 4.0) * tx + 2.0)
                                              : 0.0);
            }
            int cnt = 0;
            for (int dy = 0; dy < 4; dy++)
            {
                int ay = ay0 + dy;
                if (ay < 0 || ay >= dmy) continue;
                for (int dx = 0; dx < 4; dx++)
                {
                    int ax = ax0 + dx;
                    if (ax < 0 || ax >= dmx) continue;
                    st_idx[p * 16 + cnt] = ay * dmx + ax;
                    st_w[p * 16 + cnt]   = wy[dy] * wx[dx];
                    cnt++;
                }
            }
            st_cnt[p] = cnt;
            continue;
        }
        double lsum = 0.0;
        for (int dy = 0; dy < 4; dy++)
        {
            double ry = fy - (double) (ay0 + dy);
            for (int dx = 0; dx < 4; dx++)
            {
                double rx = fx - (double) (ax0 + dx);
                lsum     += exp(-g_alpha * (rx * rx + ry * ry));
            }
        }
        double inv_s = 1.0 / (lsum > 1e-18 ? lsum : 1.0);
        int    cnt   = 0;
        for (int dy = 0; dy < 4; dy++)
        {
            int ay = ay0 + dy;
            if (ay < 0 || ay >= dmy) continue;
            double ry = fy - (double) ay;
            for (int dx = 0; dx < 4; dx++)
            {
                int ax = ax0 + dx;
                if (ax < 0 || ax >= dmx) continue;
                double rx            = fx - (double) ax;
                st_idx[p * 16 + cnt] = ay * dmx + ax;
                st_w[p * 16 + cnt]   = inv_s * exp(-g_alpha * (rx * rx + ry * ry));
                cnt++;
            }
        }
        st_cnt[p] = cnt;
    }
}

int pywfs_cal_build_modal_basis_and_projector(const double  *cm_dm,
                                              int            dmx,
                                              int            dmy,
                                              int            n_mode,
                                              const int     *act_yx,
                                              const double  *w_p,
                                              const uint8_t *mask_f,
                                              int            n_pup_f,
                                              const int     *st_idx,
                                              const double  *st_w,
                                              const int     *st_cnt,
                                              double         dm_scale,
                                              double         proj_ridge,
                                              int            null_islands,
                                              int            seg_islands,
                                              int            n_isl_f,
                                              double       **B_row_out,
                                              double       **P_row_out)
{
    const int n_act = dmx * dmy;

    /* Evaluate m2p = B_row [n_mode x n_pup_f] and remove weighted piston per mode */
    double *B_row = (double *) calloc((size_t) n_mode * (size_t) n_pup_f, sizeof(double));
    if (B_row == NULL)
    {
        return -1;
    }
    for (int m = 0; m < n_mode; m++)
    {
        const double *um   = cm_dm + (size_t) m * (size_t) n_act;
        double       *bm   = B_row + (size_t) m * (size_t) n_pup_f;
        double        mean = 0.0;
        for (int p = 0; p < n_pup_f; p++)
        {
            double acc = 0.0;
            int    cnt = st_cnt[p];
            for (int k = 0; k < cnt; k++)
            {
                acc += st_w[p * 16 + k] * um[st_idx[p * 16 + k]];
            }
            double val = dm_scale * acc;
            bm[p]      = val;
            mean      += w_p[p] * val;
        }
        for (int p = 0; p < n_pup_f; p++)
        {
            bm[p] -= mean;
        }
    }

    /* Solve weighted Tikhonov ridge projector P [n_mode x n_pup_f] (optional island nulling) */
    double *Bw = (double *) calloc((size_t) n_mode * (size_t) n_pup_f, sizeof(double));
    double *ws = (double *) malloc((size_t) n_pup_f * sizeof(double));
    if (Bw == NULL || ws == NULL)
    {
        free(ws);
        free(Bw);
        free(B_row);
        return -1;
    }
    for (int p = 0; p < n_pup_f; p++) ws[p] = sqrt(w_p[p]);
    for (int m = 0; m < n_mode; m++)
    {
        for (int p = 0; p < n_pup_f; p++)
        {
            Bw[(size_t) m * (size_t) n_pup_f + (size_t) p] =
                B_row[(size_t) m * (size_t) n_pup_f + (size_t) p] * ws[p];
        }
    }

    if (null_islands && seg_islands && n_isl_f > 1)
    {
        /* Orthonormalize weighted island indicators Q [n_isl_f x n_pup_f] via Gram-Schmidt */
        double *Q = (double *) calloc((size_t) n_isl_f * (size_t) n_pup_f, sizeof(double));
        for (int q = 0; q < n_isl_f; q++)
        {
            double *qq = Q + (size_t) q * (size_t) n_pup_f;
            double  n2 = 0.0;
            for (int p = 0; p < n_pup_f; p++)
            {
                int qi = (int) ((mask_f[act_yx[p]] >> 2) & 7u);
                if (qi == q + 1)
                {
                    qq[p] = ws[p];
                    n2   += ws[p] * ws[p];
                }
            }
            if (n2 > 1e-18)
            {
                double inv = 1.0 / sqrt(n2);
                for (int p = 0; p < n_pup_f; p++) qq[p] *= inv;
            }
        }
        /* Bw <- Bw - (Bw Q^T) Q */
        double *proj = (double *) calloc((size_t) n_mode * (size_t) n_isl_f, sizeof(double));
        cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasTrans, n_mode, n_isl_f, n_pup_f, 1.0, Bw,
                    n_pup_f, Q, n_pup_f, 0.0, proj, n_isl_f);
        cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, n_mode, n_pup_f, n_isl_f, -1.0,
                    proj, n_isl_f, Q, n_pup_f, 1.0, Bw, n_pup_f);
        free(Q);
        free(proj);
    }

    /* Gram = Bw @ Bw^T  [n_mode x n_mode] (row-major) */
    double *Gram = (double *) calloc((size_t) n_mode * (size_t) n_mode, sizeof(double));
    cblas_dsyrk(CblasRowMajor, CblasUpper, CblasNoTrans, n_mode, n_pup_f, 1.0, Bw, n_pup_f, 0.0,
                Gram, n_mode);
    double tr = 0.0;
    for (int m = 0; m < n_mode; m++)
    {
        tr += Gram[(size_t) m * (size_t) n_mode + (size_t) m];
    }
    double reg = proj_ridge * (tr / (double) n_mode);
    if (reg < 1e-14) reg = 1e-14;
    for (int m = 0; m < n_mode; m++)
    {
        Gram[(size_t) m * (size_t) n_mode + (size_t) m] += reg;
    }

    /* Solve Gram @ P_w = Bw via Cholesky (in-place in P_row) */
    double *P_row = (double *) malloc((size_t) n_mode * (size_t) n_pup_f * sizeof(double));
    if (P_row == NULL)
    {
        free(Gram);
        free(Bw);
        free(ws);
        free(B_row);
        return -1;
    }
    memcpy(P_row, Bw, (size_t) n_mode * (size_t) n_pup_f * sizeof(double));
    lapack_int info = LAPACKE_dposv(LAPACK_ROW_MAJOR, 'U', (lapack_int) n_mode,
                                    (lapack_int) n_pup_f, Gram, (lapack_int) n_mode, P_row,
                                    (lapack_int) n_pup_f);
    free(Gram);
    free(Bw);
    if (info != 0)
    {
        fprintf(stderr, "[pyWFSfftcal] ERROR: Cholesky solve for p2m failed (info=%d)\n",
                (int) info);
        free(P_row);
        free(ws);
        free(B_row);
        return -1;
    }

    for (int m = 0; m < n_mode; m++)
    {
        double *pm   = P_row + (size_t) m * (size_t) n_pup_f;
        double  mean = 0.0;
        for (int p = 0; p < n_pup_f; p++)
        {
            pm[p] *= ws[p];
            mean  += pm[p];
        }
        if (!(null_islands && seg_islands && n_isl_f > 1))
        {
            mean /= (double) n_pup_f;
            for (int p = 0; p < n_pup_f; p++) pm[p] -= mean;
        }
    }
    free(ws);

    *B_row_out = B_row;
    *P_row_out = P_row;
    return 0;
}

void pywfs_cal_empirical_gain_cal(pywfs_cal_fft_t *fws,
                                  const char      *incmwfs,
                                  const char      *inwfsmask,
                                  int              gain_cal_enable,
                                  int              n_mode,
                                  int              n_pup_f,
                                  const int       *act_yx,
                                  const double    *pup_f,
                                  double          *B_row,
                                  double          *P_row,
                                  double          *g_min_out,
                                  double          *g_med_out,
                                  double          *g_max_out)
{
    const int    n_f     = fws->n_f;
    const int    n_cam   = fws->n_cam;
    const int    osamp   = fws->osamp;
    const int    n_wf_f  = fws->n_wf_f;
    const int    pad_f   = fws->pad_f;
    const size_t n_f2    = fws->n_f2;
    const size_t n_cam2  = fws->n_cam2;
    const double inv_n2f = fws->inv_n2f;

    double *gain_cal = (double *) malloc((size_t) n_mode * sizeof(double));
    for (int m = 0; m < n_mode; m++) gain_cal[m] = 1.0;

    if (gain_cal_enable && incmwfs != NULL && incmwfs[0] != '\0')
    {
        int     cx = 0, cy = 0, cz = 0;
        double *cm_wfs = pywfs_cal_load_array_f64(incmwfs, &cx, &cy, &cz);
        int     wx = 0, wy = 0, wz = 0;
        double *wm = (inwfsmask != NULL && inwfsmask[0] != '\0')
                         ? pywfs_cal_load_array_f64(inwfsmask, &wx, &wy, &wz)
                         : NULL;
        if (cm_wfs != NULL && cx == n_cam && cy == n_cam && cz >= n_mode)
        {
            double norm_wm = 0.0;
            for (size_t i = 0; i < n_cam2; i++)
            {
                double mval = (wm != NULL && wx == n_cam && wy == n_cam) ? wm[i] : 1.0;
                norm_wm    += fws->I0_f_cal[i] * mval;
            }
            if (norm_wm < 1e-18) norm_wm = 1.0;

            int *sidx = (int *) malloc((size_t) n_mode * sizeof(int));
            int  ns   = 0;
            for (int m = 0; m < n_mode; m++)
            {
                if ((m < 64 && (m % 2 == 0)) || (m >= 64 && m < 256 && (m % 8 == 0)) ||
                    (m >= 256 && (m % 32 == 0)) || m == n_mode - 1)
                {
                    sidx[ns++] = m;
                }
            }
            double *gx = (double *) malloc((size_t) ns * sizeof(double));
            double *gr = (double *) malloc((size_t) ns * sizeof(double));
            int     ng = 0;

            for (int k = 0; k < ns; k++)
            {
                int           m  = sidx[k];
                const double *bm = B_row + (size_t) m * (size_t) n_pup_f;
                memset(fws->fb_in, 0, n_f2 * sizeof(fftw_complex));
                for (int p = 0; p < n_pup_f; p++)
                {
                    int    y   = act_yx[p] / n_wf_f;
                    int    x   = act_yx[p] % n_wf_f;
                    size_t dst = (size_t) (pad_f + y) * (size_t) n_f + (size_t) (pad_f + x);
                    fws->fb_in[dst][1] = pup_f[act_yx[p]] * bm[p]; /* i * pup * phi */
                }
                fftw_execute(fws->pf_fwd);
                for (size_t i = 0; i < n_f2; i++)
                {
                    double ar         = fws->fb_out[i][0];
                    double ai         = fws->fb_out[i][1];
                    double mr         = fws->mfoc_re_f[i] * inv_n2f;
                    double mi         = fws->mfoc_im_f[i] * inv_n2f;
                    fws->fb_out[i][0] = ar * mr - ai * mi;
                    fws->fb_out[i][1] = ar * mi + ai * mr;
                }
                fftw_execute(fws->pf_inv2);

                pywfs_cal_dew_to_dicamera(fws->Ew0_f, fws->Ew_tmp, fws->pg_f, n_f, osamp,
                                          fws->I0_f_raw);
                double sum_di = 0.0;
                for (size_t i = 0; i < n_cam2; i++)
                {
                    double mval      = (wm != NULL && wx == n_cam && wy == n_cam) ? wm[i] : 1.0;
                    double dI        = fws->I0_f_raw[i] / norm_wm;
                    fws->I0_f_raw[i] = dI;
                    sum_di          += dI * mval;
                }
                const double *cm_m = cm_wfs + (size_t) m * n_cam2;
                double        dot = 0.0, na2 = 0.0, nb2 = 0.0;
                for (size_t i = 0; i < n_cam2; i++)
                {
                    double mval = (wm != NULL && wx == n_cam && wy == n_cam) ? wm[i] : 1.0;
                    double a    = (fws->I0_f_raw[i] - sum_di * (fws->I0_f_cal[i] / norm_wm)) * mval;
                    double b    = cm_m[i] * mval;
                    dot        += a * b;
                    na2        += a * a;
                    nb2        += b * b;
                }
                if (na2 > 1e-20 && nb2 > 1e-20)
                {
                    double corr = dot / sqrt(na2 * nb2);
                    double rm   = dot / nb2;
                    if (corr >= 0.80)
                    {
                        if (rm < 0.80) rm = 0.80;
                        if (rm > 1.35) rm = 1.35;
                        gx[ng] = (double) m;
                        gr[ng] = rm;
                        ng++;
                    }
                }
            }
            if (ng >= 4)
            {
                /* 5-point edge-clamped moving average then piecewise-linear interpolation */
                double *gsm = (double *) malloc((size_t) ng * sizeof(double));
                for (int k = 0; k < ng; k++)
                {
                    double s = 0.0;
                    for (int d = -2; d <= 2; d++)
                    {
                        int j = k + d;
                        if (j < 0) j = 0;
                        if (j >= ng) j = ng - 1;
                        s += gr[j];
                    }
                    gsm[k] = s * 0.2;
                }
                int seg = 0;
                for (int m = 0; m < n_mode; m++)
                {
                    double dm = (double) m;
                    double g  = 1.0;
                    if (dm <= gx[0])
                    {
                        g = gsm[0];
                    }
                    else if (dm >= gx[ng - 1])
                    {
                        g = gsm[ng - 1];
                    }
                    else
                    {
                        while (seg + 1 < ng && gx[seg + 1] < dm) seg++;
                        double t = (dm - gx[seg]) / (gx[seg + 1] - gx[seg]);
                        g        = (1.0 - t) * gsm[seg] + t * gsm[seg + 1];
                    }
                    if (g < 0.85) g = 0.85;
                    if (g > 1.25) g = 1.25;
                    gain_cal[m] = g;
                    for (int p = 0; p < n_pup_f; p++)
                    {
                        P_row[(size_t) m * (size_t) n_pup_f + (size_t) p] *= g;
                        B_row[(size_t) m * (size_t) n_pup_f + (size_t) p] /= g;
                    }
                }
                free(gsm);
            }
            free(sidx);
            free(gx);
            free(gr);
        }
        free(cm_wfs);
        free(wm);
    }

    double *gsort = (double *) malloc((size_t) n_mode * sizeof(double));
    memcpy(gsort, gain_cal, (size_t) n_mode * sizeof(double));
    qsort(gsort, (size_t) n_mode, sizeof(double), pywfs_cal_cmp_double);
    *g_min_out = gsort[0];
    *g_med_out = gsort[n_mode / 2];
    *g_max_out = gsort[n_mode - 1];
    free(gsort);
    free(gain_cal);
}

int pywfs_cal_write_dm2m(const char   *outcaldir,
                         const double *P_row,
                         int           n_mode,
                         int           n_pup_f,
                         int           dmx,
                         int           dmy,
                         const int    *st_idx,
                         const double *st_w,
                         const int    *st_cnt,
                         double        dm_scale)
{
    /* Direct DM-to-mode ZPO projection cube dm2m [dmx x dmy x n_mode]:
     * dm2m[m, a] = sum_p P_row[m, p] * (dm_scale * st_w[p, a]), matching pyWFSfft exact response
     * to any DM ZPO channel (e.g. Stage-3 LLOWFS dm02disp04 -> aol2_dmzpo -> aol2_mzpo). */
    const int n_act = dmx * dmy;
    double   *D_row = (double *) calloc((size_t) n_mode * (size_t) n_act, sizeof(double));
    if (D_row == NULL)
    {
        return 0;
    }
    for (int m = 0; m < n_mode; m++)
    {
        const double *pm = P_row + (size_t) m * (size_t) n_pup_f;
        double       *dm = D_row + (size_t) m * (size_t) n_act;
        for (int p = 0; p < n_pup_f; p++)
        {
            double w_mp = pm[p] * dm_scale;
            int    cnt  = st_cnt[p];
            for (int k = 0; k < cnt; k++)
            {
                dm[st_idx[p * 16 + k]] += w_mp * st_w[p * 16 + k];
            }
        }
    }
    char path[FUNCTION_PARAMETER_STRMAXLEN + 64];
    snprintf(path, sizeof(path), "%s/dm2m.fits", outcaldir);
    int rc = pywfs_cal_save_fits_f32_3d(path, D_row, dmx, dmy, n_mode);
    free(D_row);
    return rc;
}
