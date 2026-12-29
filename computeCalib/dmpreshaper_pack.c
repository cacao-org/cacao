// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    dmpreshaper_pack.c
 * @brief   Kernel layout packing, uncalibrated actuator interpolation and MEF dispatch
 */

// MILK_CMAKE_MANDATE_LAPACKE
// MILK_CMAKE_REQUEST_BLAS

#include <math.h>
#include <stdlib.h>

#include "dmpreshaper_internal.h"

static int ps_pack_write_kmode2(const char        *outkernel_path,
                                const double      *c_kern,
                                size_t             n_in,
                                size_t             m_buf,
                                const long         p_naxes[3],
                                const float       *sstat_f32,
                                const float       *afwd_f32,
                                const PS_OUT_META *meta)
{
    float *c_out_f32 = (float *) malloc(sizeof(float) * m_buf);
    if (!c_out_f32)
    {
        return -1;
    }
    for (size_t k = 0; k < m_buf; k++)
    {
        c_out_f32[k] = (float) c_kern[(k * n_in + 0) * n_in + 0];
    }
    long c_naxes[3] = { 1, 1, (long) m_buf };
    int  rc = ps_write_mef_kernel(outkernel_path, c_out_f32, c_naxes, NULL, NULL, p_naxes,
                                  sstat_f32, afwd_f32, meta);
    free(c_out_f32);
    return rc;
}

static int ps_pack_write_kmode3(const char        *outkernel_path,
                                const double      *c_kern,
                                const PS_ACT_MAP  *amap,
                                size_t             m_buf,
                                int                fill_uncal,
                                const long         p_naxes[3],
                                const float       *sstat_f32,
                                const float       *afwd_f32,
                                const PS_OUT_META *meta)
{
    /* Per-actuator SISO: Primary HDU [dmx, dmy, M_buf], no P_FWD/P_PINV */
    const size_t dmx  = amap->dmx;
    const size_t dmy  = amap->dmy;
    const size_t n_in = amap->n_in;
    const size_t n_dm = dmx * dmy;

    float *c_out_f32 = (float *) calloc(m_buf * n_dm, sizeof(float));
    if (!c_out_f32)
    {
        return -1;
    }
    for (size_t m = 0; m < n_in; m++)
    {
        const size_t i_dm = (size_t) amap->mode_ay[m] * dmx + (size_t) amap->mode_ax[m];
        for (size_t k = 0; k < m_buf; k++)
        {
            c_out_f32[k * n_dm + i_dm] = (float) c_kern[(k * n_in + m) * n_in + m];
        }
    }
    if (fill_uncal != 0 && n_in > 0)
    {
        for (size_t iy = 0; iy < dmy; iy++)
        {
            for (size_t ix = 0; ix < dmx; ix++)
            {
                const size_t i_dm = iy * dmx + ix;
                if (amap->act2mode[i_dm] >= 0)
                {
                    continue;
                }
                double wsum = 0.0;
                for (size_t m = 0; m < n_in; m++)
                {
                    double dx = (double) ix - (double) amap->mode_ax[m];
                    double dy = (double) iy - (double) amap->mode_ay[m];
                    double w  = 1.0 / (dx * dx + dy * dy + 0.5);
                    wsum     += w;
                    for (size_t k = 0; k < m_buf; k++)
                    {
                        c_out_f32[k * n_dm + i_dm] +=
                            (float) (w * c_kern[(k * n_in + m) * n_in + m]);
                    }
                }
                if (wsum > 1.0e-12)
                {
                    const float inv_w = (float) (1.0 / wsum);
                    for (size_t k = 0; k < m_buf; k++)
                    {
                        c_out_f32[k * n_dm + i_dm] *= inv_w;
                    }
                }
            }
        }
    }
    long c_naxes[3] = { (long) dmx, (long) dmy, (long) m_buf };
    int  rc = ps_write_mef_kernel(outkernel_path, c_out_f32, c_naxes, NULL, NULL, p_naxes,
                                  sstat_f32, afwd_f32, meta);
    free(c_out_f32);
    return rc;
}

static int ps_pack_write_kmode4(const char        *outkernel_path,
                                const double      *c_kern,
                                const PS_ACT_MAP  *amap,
                                size_t             m_buf,
                                uint32_t           st_rad,
                                uint32_t           st_side,
                                uint32_t           st_nb,
                                int                fill_uncal,
                                int                fill_radial,
                                const long         p_naxes[3],
                                const float       *sstat_f32,
                                const float       *afwd_f32,
                                const PS_OUT_META *meta)
{
    /* Per-actuator spatially-varying local-stencil MIMO (gather layout):
     * C_gather[k, i_out, (dy + R)*S + (dx + R)] = (a_q / a_m) * c_kern[k, q=i_out, m=j_in]
     * where dx = ax_in - ax_out, dy = ay_in - ay_out in [-R, +R].
     * Primary HDU [N_nb, dmx*dmy, M_buf], no P_FWD/P_PINV. */
    const size_t dmx   = amap->dmx;
    const size_t dmy   = amap->dmy;
    const size_t n_in  = amap->n_in;
    const size_t n_dm  = dmx * dmy;
    const int    rad_i = (int) st_rad;
    const int    side  = (int) st_side;

    float *c_out_f32 = (float *) calloc(m_buf * n_dm * st_nb, sizeof(float));
    if (!c_out_f32)
    {
        return -1;
    }
    for (size_t m = 0; m < n_in; m++)
    {
        const int    jx = amap->mode_ax[m];
        const int    jy = amap->mode_ay[m];
        const double am = (fabs(amap->mode_amp[m]) > 1.0e-12) ? amap->mode_amp[m] : 1.0;
        for (int oy = -rad_i; oy <= rad_i; oy++)
        {
            const int iy = jy + oy;
            if (iy < 0 || iy >= (int) dmy)
            {
                continue;
            }
            for (int ox = -rad_i; ox <= rad_i; ox++)
            {
                const int ix = jx + ox;
                if (ix < 0 || ix >= (int) dmx)
                {
                    continue;
                }
                const size_t i_dm = (size_t) iy * dmx + (size_t) ix;
                const int    qm   = amap->act2mode[i_dm];
                if (qm < 0)
                {
                    continue;
                }
                const int    dx    = jx - ix; /* = -ox in [-R, +R] */
                const int    dy    = jy - iy; /* = -oy in [-R, +R] */
                const size_t p_idx = (size_t) ((dy + rad_i) * side + (dx + rad_i));
                const double scale = amap->mode_amp[qm] / am;
                for (size_t k = 0; k < m_buf; k++)
                {
                    c_out_f32[(k * n_dm + i_dm) * st_nb + p_idx] =
                        (float) (scale * c_kern[(k * n_in + (size_t) qm) * n_in + m]);
                }
            }
        }
    }
    if (fill_uncal != 0 && n_in > 0)
    {
        /* Fill uncalibrated actuators: when fill_radial=ON, match radial distance to DM
         * center and azimuthally rotate the calibrated stencil so a radial strip/wedge
         * accurately populates the full 360-degree asymmetric circular free rim. */
        const double cx = 0.5 * (double) (dmx - 1u);
        const double cy = 0.5 * (double) (dmy - 1u);
        for (int iy = 0; iy < (int) dmy; iy++)
        {
            for (int ix = 0; ix < (int) dmx; ix++)
            {
                const size_t i_dm = (size_t) iy * dmx + (size_t) ix;
                if (amap->act2mode[i_dm] >= 0)
                {
                    continue;
                }
                const double r_dst  = hypot((double) ix - cx, (double) iy - cy);
                const double th_dst = atan2((double) iy - cy, (double) ix - cx);
                size_t       best_m = 0;
                double       best_c = 1.0e30;
                for (size_t m = 0; m < n_in; m++)
                {
                    double cost = 0.0;
                    if (fill_radial != 0)
                    {
                        double r_src =
                            hypot((double) amap->mode_ax[m] - cx, (double) amap->mode_ay[m] - cy);
                        double dr  = fabs(r_dst - r_src);
                        double ddx = (double) ix - (double) amap->mode_ax[m];
                        double ddy = (double) iy - (double) amap->mode_ay[m];
                        cost       = dr + 1.0e-3 * hypot(ddx, ddy);
                    }
                    else
                    {
                        double ddx = (double) ix - (double) amap->mode_ax[m];
                        double ddy = (double) iy - (double) amap->mode_ay[m];
                        cost       = ddx * ddx + ddy * ddy;
                    }
                    if (cost < best_c)
                    {
                        best_c = cost;
                        best_m = m;
                    }
                }
                const size_t src_dm =
                    (size_t) amap->mode_ay[best_m] * dmx + (size_t) amap->mode_ax[best_m];
                const double th_src =
                    atan2((double) amap->mode_ay[best_m] - cy, (double) amap->mode_ax[best_m] - cx);
                const double dth =
                    (fill_radial != 0 && r_dst > 1.0) ? (th_dst - th_src) : 0.0;
                const double cd = cos(dth);
                const double sd = sin(dth);

                for (size_t k = 0; k < m_buf; k++)
                {
                    const float *src = &c_out_f32[(k * n_dm + src_dm) * st_nb];
                    float       *dst = &c_out_f32[(k * n_dm + i_dm) * st_nb];
                    for (int dy = -rad_i; dy <= rad_i; dy++)
                    {
                        int jy = iy + dy;
                        for (int dx = -rad_i; dx <= rad_i; dx++)
                        {
                            int jx = ix + dx;
                            if (jx < 0 || jx >= (int) dmx || jy < 0 || jy >= (int) dmy)
                            {
                                continue;
                            }
                            size_t p = (size_t) ((dy + rad_i) * side + (dx + rad_i));
                            if (fabs(dth) < 1.0e-6)
                            {
                                dst[p] = src[p];
                            }
                            else
                            {
                                /* Rotate (dx, dy) back by -dth into source stencil frame */
                                double sx =
                                    (cd * (double) dx + sd * (double) dy) + (double) rad_i;
                                double sy =
                                    (-sd * (double) dx + cd * (double) dy) + (double) rad_i;
                                int    x0 = (int) floor(sx);
                                int    y0 = (int) floor(sy);
                                double fx = sx - (double) x0;
                                double fy = sy - (double) y0;
                                double v  = 0.0;
                                for (int oy = 0; oy <= 1; oy++)
                                {
                                    int yy = y0 + oy;
                                    if (yy < 0 || yy >= side)
                                    {
                                        continue;
                                    }
                                    double wy = (oy == 0) ? (1.0 - fy) : fy;
                                    for (int ox = 0; ox <= 1; ox++)
                                    {
                                        int xx = x0 + ox;
                                        if (xx < 0 || xx >= side)
                                        {
                                            continue;
                                        }
                                        double wx = (ox == 0) ? (1.0 - fx) : fx;
                                        v += wx * wy * (double) src[(size_t) (yy * side + xx)];
                                    }
                                }
                                dst[p] = (float) v;
                            }
                        }
                    }
                }
            }
        }
    }
    long c_naxes[3] = { (long) st_nb, (long) n_dm, (long) m_buf };
    int  rc = ps_write_mef_kernel(outkernel_path, c_out_f32, c_naxes, NULL, NULL, p_naxes,
                                  sstat_f32, afwd_f32, meta);
    free(c_out_f32);
    return rc;
}

static int ps_pack_write_modal(const char        *outkernel_path,
                               const double      *c_kern,
                               const double      *inm_raw,
                               const double      *p_pinv_d,
                               size_t             n_dm,
                               size_t             n_in,
                               size_t             m_buf,
                               const long         p_naxes[3],
                               const float       *sstat_f32,
                               const float       *afwd_f32,
                               const PS_OUT_META *meta)
{
    float *c_out_f32 = (float *) malloc(sizeof(float) * m_buf * n_in * n_in);
    float *pf_f32    = (float *) malloc(sizeof(float) * n_in * n_dm);
    float *pp_f32    = (float *) malloc(sizeof(float) * n_in * n_dm);
    if (!c_out_f32 || !pf_f32 || !pp_f32)
    {
        free(pp_f32);
        free(pf_f32);
        free(c_out_f32);
        return -1;
    }
    for (size_t i = 0; i < m_buf * n_in * n_in; i++)
    {
        c_out_f32[i] = (float) c_kern[i];
    }
    for (size_t i = 0; i < n_in * n_dm; i++)
    {
        pf_f32[i] = (float) inm_raw[i];
        pp_f32[i] = (float) p_pinv_d[i];
    }
    long c_naxes[3] = { (long) n_in, (long) n_in, (long) m_buf };
    int  rc = ps_write_mef_kernel(outkernel_path, c_out_f32, c_naxes, pf_f32, pp_f32, p_naxes,
                                  sstat_f32, afwd_f32, meta);
    free(pp_f32);
    free(pf_f32);
    free(c_out_f32);
    return rc;
}

int ps_pack_and_write_kernel(const char        *outkernel_path,
                             uint32_t           kmode,
                             const double      *c_kern,
                             const double      *inm_raw,
                             const double      *p_pinv_d,
                             const PS_ACT_MAP  *amap,
                             size_t             dmx,
                             size_t             dmy,
                             size_t             n_in,
                             size_t             m_buf,
                             uint32_t           st_rad,
                             uint32_t           st_side,
                             uint32_t           st_nb,
                             int                fill_uncal,
                             int                fill_radial,
                             const float       *sstat_f32,
                             const float       *afwd_f32,
                             const PS_OUT_META *meta)
{
    long p_naxes[3] = { (long) dmx, (long) dmy, (long) n_in };
    if (kmode == 2u)
    {
        return ps_pack_write_kmode2(outkernel_path, c_kern, n_in, m_buf, p_naxes, sstat_f32,
                                    afwd_f32, meta);
    }
    if (kmode == 3u)
    {
        return ps_pack_write_kmode3(outkernel_path, c_kern, amap, m_buf, fill_uncal, p_naxes,
                                    sstat_f32, afwd_f32, meta);
    }
    if (kmode == 4u)
    {
        return ps_pack_write_kmode4(outkernel_path, c_kern, amap, m_buf, st_rad, st_side, st_nb,
                                    fill_uncal, fill_radial, p_naxes, sstat_f32, afwd_f32, meta);
    }
    return ps_pack_write_modal(outkernel_path, c_kern, inm_raw, p_pinv_d, dmx * dmy, n_in, m_buf,
                               p_naxes, sstat_f32, afwd_f32, meta);
}
