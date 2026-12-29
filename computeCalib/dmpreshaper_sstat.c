// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    dmpreshaper_sstat.c
 * @brief   Static OPD-to-force zonal stencil builders (S_STAT & A_FWD) for compute_dm_preshaper
 */

// MILK_CMAKE_MANDATE_LAPACKE
// MILK_CMAKE_REQUEST_BLAS

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "milk_blas_lapacke.h"

#include "dmpreshaper_internal.h"

static int ps_build_plate_stencil_grid(size_t  dmx,
                                       size_t  dmy,
                                       double  k2,
                                       double  k4,
                                       int     rim_bc,
                                       float **out_f32)
{
    const size_t n_dm = dmx * dmy;
    const size_t n_nb = 25u; /* exact 5x5 biharmonic stencil (R = 2) */
    uint8_t     *mask = (uint8_t *) calloc(n_dm, sizeof(uint8_t));
    double      *lc   = (double *) calloc(n_dm, sizeof(double));
    double      *ln   = (double *) calloc(n_dm * 4u, sizeof(double));
    float       *st   = (float *) calloc(n_dm * n_nb, sizeof(float));
    if (!mask || !lc || !ln || !st)
    {
        free(st);
        free(ln);
        free(lc);
        free(mask);
        return -1;
    }

    const double cx    = 0.5 * (double) (dmx - 1u);
    const double cy    = 0.5 * (double) (dmy - 1u);
    const double r_rim = 0.5 * (double) ((dmx < dmy) ? dmx : dmy) + 0.5;
    const double r2max = r_rim * r_rim;
    for (size_t ay = 0; ay < dmy; ay++)
    {
        const double dy = (double) ay - cy;
        for (size_t ax = 0; ax < dmx; ax++)
        {
            const double dx = (double) ax - cx;
            if (dx * dx + dy * dy <= r2max)
            {
                mask[ay * dmx + ax] = 1u;
            }
        }
    }

    static const int ddx[4] = { -1, 1, 0, 0 };
    static const int ddy[4] = { 0, 0, -1, 1 };
    for (size_t ay = 0; ay < dmy; ay++)
    {
        for (size_t ax = 0; ax < dmx; ax++)
        {
            const size_t id = ay * dmx + ax;
            if (!mask[id])
            {
                continue;
            }
            int deg = 0;
            for (int d = 0; d < 4; d++)
            {
                int nx = (int) ax + ddx[d];
                int ny = (int) ay + ddy[d];
                if (nx >= 0 && nx < (int) dmx && ny >= 0 && ny < (int) dmy &&
                    mask[(size_t) ny * dmx + (size_t) nx])
                {
                    ln[id * 4u + (size_t) d] = 1.0;
                    deg++;
                }
            }
            lc[id] = (rim_bc == 1) ? -(double) deg : -4.0;
        }
    }

    for (size_t ay = 0; ay < dmy; ay++)
    {
        for (size_t ax = 0; ax < dmx; ax++)
        {
            const size_t id = ay * dmx + ax;
            if (!mask[id])
            {
                continue;
            }
            double s5[25];
            memset(s5, 0, sizeof(s5));
            const double lc0 = lc[id];
            s5[12]          += 1.0 - k2 * lc0 + k4 * lc0 * lc0;

            for (int d1 = 0; d1 < 4; d1++)
            {
                const double w1 = ln[id * 4u + (size_t) d1];
                if (w1 == 0.0)
                {
                    continue;
                }
                const int    mx = (int) ax + ddx[d1];
                const int    my = (int) ay + ddy[d1];
                const size_t md = (size_t) my * dmx + (size_t) mx;
                const size_t p1 = (size_t) ((ddy[d1] + 2) * 5 + (ddx[d1] + 2));
                s5[p1]         += (-k2 + k4 * (lc0 + lc[md])) * w1;

                for (int d2 = 0; d2 < 4; d2++)
                {
                    const double w2 = ln[md * 4u + (size_t) d2];
                    if (w2 == 0.0)
                    {
                        continue;
                    }
                    const int    ox = ddx[d1] + ddx[d2];
                    const int    oy = ddy[d1] + ddy[d2];
                    const size_t p2 = (size_t) ((oy + 2) * 5 + (ox + 2));
                    s5[p2]         += k4 * w1 * w2;
                }
            }
            float *dst = &st[id * n_nb];
            for (size_t p = 0; p < n_nb; p++)
            {
                dst[p] = (float) s5[p];
            }
        }
    }

    free(ln);
    free(lc);
    free(mask);
    *out_f32 = st;
    return 0;
}

int ps_build_plate_sstat(size_t  dmx,
                         size_t  dmy,
                         double  f0_hz,
                         double  pitch_mm,
                         double  wave_c,
                         double  bend_beta,
                         int     rim_bc,
                         double  reg,
                         float **sstat_out,
                         float **afwd_out)
{
    const double p_m  = ((pitch_mm > 1.0e-4) ? pitch_mm : 1.5) * 1.0e-3;
    const double f0   = (f0_hz > 1.0) ? f0_hz : 1355.0;
    const double w0   = 2.0 * 3.14159265358979323846 * f0;
    const double cm_p = ((wave_c >= 0.0) ? wave_c : 7.9) / p_m;
    const double b_p  = ((bend_beta >= 0.0) ? bend_beta : 0.0132) / (p_m * p_m);
    const double k2   = (cm_p / w0) * (cm_p / w0);
    const double k4   = (b_p / w0) * (b_p / w0);

    if (ps_build_plate_stencil_grid(dmx, dmy, k2, k4, rim_bc, afwd_out) != 0)
    {
        return -1;
    }
    if (reg <= 1.0e-12)
    {
        const size_t n = dmx * dmy * 25u;
        *sstat_out     = (float *) malloc(sizeof(float) * n);
        if (*sstat_out == NULL)
        {
            free(*afwd_out);
            *afwd_out = NULL;
            return -1;
        }
        memcpy(*sstat_out, *afwd_out, sizeof(float) * n);
        return 0;
    }
    const double k2_s = k2 / (1.0 + reg * 8.0 * k2);
    const double k4_s = k4 / (1.0 + reg * 64.0 * k4);
    if (ps_build_plate_stencil_grid(dmx, dmy, k2_s, k4_s, rim_bc, sstat_out) != 0)
    {
        free(*afwd_out);
        *afwd_out = NULL;
        return -1;
    }
    return 0;
}

int ps_build_blind_sstat(const char   *opdrm_path,
                         size_t        dmx,
                         size_t        dmy,
                         const int    *mode_ax,
                         const int    *mode_ay,
                         const double *mode_amp,
                         const int    *act2mode,
                         size_t        n_in,
                         uint32_t      rad,
                         double        reg,
                         int           fill_uncal,
                         float       **sstat_out)
{
    double *opd_raw  = NULL;
    int     naxis    = 0;
    long    naxes[3] = { 1, 1, 1 };
    if (ps_load_fits_f64(opdrm_path, &opd_raw, &naxis, naxes, NULL) != 0)
    {
        fprintf(stderr, "compdmpreshaper: failed to load .sstat.opdrm '%s'\n", opdrm_path);
        return -1;
    }
    const size_t n_dm = dmx * dmy;
    size_t       n_m  = 0;
    if (naxis == 3 && (size_t) naxes[0] == dmx && (size_t) naxes[1] == dmy)
    {
        n_m = (size_t) naxes[2];
    }
    else if (naxis == 2 && (size_t) naxes[0] == n_dm)
    {
        n_m = (size_t) naxes[1];
    }
    if (n_m != n_in)
    {
        fprintf(stderr, "compdmpreshaper: .sstat.opdrm shape mismatch (n_m=%zu vs n_in=%zu)\n",
                n_m, n_in);
        free(opd_raw);
        return -1;
    }

    const int    rad_i = (int) ((rad >= 1u && rad <= 5u) ? rad : 2u);
    const int    side  = 2 * rad_i + 1;
    const size_t n_nb  = (size_t) (side * side);
    const int    obs_r = rad_i + 3;
    const double lam_s = (reg > 1.0e-9) ? reg : 1.0e-5;

    float *st = (float *) calloc(n_dm * n_nb, sizeof(float));
    if (st == NULL)
    {
        free(opd_raw);
        return -1;
    }

    size_t *loc_q  = (size_t *) malloc(sizeof(size_t) * n_nb);
    size_t *obs_id = (size_t *) malloc(sizeof(size_t) * n_dm);
    double *a_mat  = (double *) malloc(sizeof(double) * n_nb * n_nb);
    double *rhs0   = (double *) malloc(sizeof(double) * n_nb);
    double *ones   = (double *) malloc(sizeof(double) * n_nb);
    if (!loc_q || !obs_id || !a_mat || !rhs0 || !ones)
    {
        free(ones);
        free(rhs0);
        free(a_mat);
        free(obs_id);
        free(loc_q);
        free(st);
        free(opd_raw);
        return -1;
    }

    int ok = 1;
    for (size_t m = 0; m < n_in; m++)
    {
        const int    jx = mode_ax[m];
        const int    jy = mode_ay[m];
        const size_t jm = (size_t) jy * dmx + (size_t) jx;

        size_t n_loc = 0;
        for (int dy = -rad_i; dy <= rad_i; dy++)
        {
            int qy = jy + dy;
            if (qy < 0 || qy >= (int) dmy)
            {
                continue;
            }
            for (int dx = -rad_i; dx <= rad_i; dx++)
            {
                int qx = jx + dx;
                if (qx < 0 || qx >= (int) dmx)
                {
                    continue;
                }
                int qm = act2mode[(size_t) qy * dmx + (size_t) qx];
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

        size_t n_obs = 0;
        for (int dy = -obs_r; dy <= obs_r; dy++)
        {
            int ry = jy + dy;
            if (ry < 0 || ry >= (int) dmy)
            {
                continue;
            }
            for (int dx = -obs_r; dx <= obs_r; dx++)
            {
                int rx = jx + dx;
                if (rx < 0 || rx >= (int) dmx)
                {
                    continue;
                }
                size_t rd = (size_t) ry * dmx + (size_t) rx;
                if (act2mode[rd] >= 0)
                {
                    obs_id[n_obs++] = rd;
                }
            }
        }

        memset(a_mat, 0, sizeof(double) * n_loc * n_loc);
        memset(rhs0, 0, sizeof(double) * n_loc);
        for (size_t iq = 0; iq < n_loc; iq++)
        {
            const size_t  qm = loc_q[iq];
            const double  aq = (fabs(mode_amp[qm]) > 1.0e-12) ? mode_amp[qm] : 1.0;
            const double *gq = &opd_raw[qm * n_dm];
            ones[iq]         = 1.0;
            rhs0[iq]         = gq[jm] / aq;
            for (size_t jq = iq; jq < n_loc; jq++)
            {
                const size_t  q2  = loc_q[jq];
                const double  aq2 = (fabs(mode_amp[q2]) > 1.0e-12) ? mode_amp[q2] : 1.0;
                const double *g2  = &opd_raw[q2 * n_dm];
                double        s   = 0.0;
                for (size_t ir = 0; ir < n_obs; ir++)
                {
                    size_t rd = obs_id[ir];
                    s        += (gq[rd] / aq) * (g2[rd] / aq2);
                }
                a_mat[iq * n_loc + jq] = s;
                a_mat[jq * n_loc + iq] = s;
            }
            a_mat[iq * n_loc + iq] += lam_s;
        }

        lapack_int info = LAPACKE_dpotrf(LAPACK_ROW_MAJOR, 'U', (lapack_int) n_loc, a_mat,
                                         (lapack_int) n_loc);
        if (info == 0)
        {
            info = LAPACKE_dpotrs(LAPACK_ROW_MAJOR, 'U', (lapack_int) n_loc, 1, a_mat,
                                  (lapack_int) n_loc, rhs0, 1);
        }
        if (info == 0)
        {
            info = LAPACKE_dpotrs(LAPACK_ROW_MAJOR, 'U', (lapack_int) n_loc, 1, a_mat,
                                  (lapack_int) n_loc, ones, 1);
        }
        if (info != 0)
        {
            ok = 0;
            break;
        }

        /* Enforce exact unity piston preservation: sum_q s_q = 1 */
        double sum_s = 0.0;
        double sum_1 = 0.0;
        for (size_t iq = 0; iq < n_loc; iq++)
        {
            sum_s += rhs0[iq];
            sum_1 += ones[iq];
        }
        const double lag = (fabs(sum_1) > 1.0e-12) ? ((1.0 - sum_s) / sum_1) : 0.0;
        for (size_t iq = 0; iq < n_loc; iq++)
        {
            const size_t qm   = loc_q[iq];
            const int    ix   = mode_ax[qm];
            const int    iy   = mode_ay[qm];
            const int    dx   = jx - ix;
            const int    dy   = jy - iy;
            const size_t i_dm = (size_t) iy * dmx + (size_t) ix;
            const size_t p_id = (size_t) ((dy + rad_i) * side + (dx + rad_i));
            st[i_dm * n_nb + p_id] = (float) (rhs0[iq] + lag * ones[iq]);
        }
    }

    if (ok && fill_uncal != 0 && n_in > 0)
    {
        for (int iy = 0; iy < (int) dmy; iy++)
        {
            for (int ix = 0; ix < (int) dmx; ix++)
            {
                const size_t i_dm = (size_t) iy * dmx + (size_t) ix;
                if (act2mode[i_dm] >= 0)
                {
                    continue;
                }
                size_t best_m = 0;
                double best_d = 1.0e30;
                for (size_t m = 0; m < n_in; m++)
                {
                    double ddx = (double) ix - (double) mode_ax[m];
                    double ddy = (double) iy - (double) mode_ay[m];
                    double d2  = ddx * ddx + ddy * ddy;
                    if (d2 < best_d)
                    {
                        best_d = d2;
                        best_m = m;
                    }
                }
                const size_t src_dm = (size_t) mode_ay[best_m] * dmx + (size_t) mode_ax[best_m];
                memcpy(&st[i_dm * n_nb], &st[src_dm * n_nb], sizeof(float) * n_nb);
            }
        }
    }

    free(ones);
    free(rhs0);
    free(a_mat);
    free(obs_id);
    free(loc_q);
    free(opd_raw);
    if (!ok)
    {
        free(st);
        return -1;
    }
    *sstat_out = st;
    return 0;
}
