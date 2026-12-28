// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    pyrwfs_pupreg.c
 * @brief   Packed zone map builder, soft-Sobel 6-DOF pupil registration, and 4-pupil gather
 */

#include "pyrwfs_tlm_internal.h"

void pyrwfs_build_default_zones(uint32_t                nx,
                                uint32_t                ny,
                                const pyrwfs_pupgeom_t *g,
                                float                   spider_angle_deg,
                                float                   spider_halfwidth,
                                uint8_t                *zones)
{
    double cx   = 0.25 * (g->xc[0] + g->xc[1] + g->xc[2] + g->xc[3]);
    double cy   = 0.25 * (g->yc[0] + g->yc[1] + g->yc[2] + g->yc[3]);
    double sx   = 0.25 * ((g->xc[2] + g->xc[3]) - (g->xc[0] + g->xc[1]));
    double sy   = 0.25 * ((g->yc[1] + g->yc[3]) - (g->yc[0] + g->yc[2]));
    double ravg = 0.25 * (g->rout[0] + g->rout[1] + g->rout[2] + g->rout[3]);

    double ang = (double) spider_angle_deg * (3.1415926535897932 / 180.0);
    double ca  = cos(ang);
    double sa  = sin(ang);
    double shw = (double) spider_halfwidth;

    /* Compact far-corner box for background monitoring (strictly outside outer halo) */
    double bg_margin = 0.05 * (double) ((nx < ny) ? nx : ny);
    if (bg_margin < 3.0)
    {
        bg_margin = 3.0;
    }
    if (bg_margin > 8.0)
    {
        bg_margin = 8.0;
    }

    for (uint32_t y = 0; y < ny; y++)
    {
        for (uint32_t x = 0; x < nx; x++)
        {
            uint8_t z      = PYRWFS_ZONE_NONE;
            int     in_pup = -1;
            int     in_obs = 0;

            for (int q = 0; q < PYRWFS_NPUP; q++)
            {
                double dx = (double) x - (double) g->xc[q];
                double dy = (double) y - (double) g->yc[q];
                double r  = hypot(dx, dy);
                if (r <= (double) g->rout[q])
                {
                    if (g->rin[q] > 0.5f && r < (double) g->rin[q])
                    {
                        in_obs = 1;
                    }
                    else
                    {
                        in_pup = q;
                        z      = (uint8_t) (PYRWFS_ZONE_PUP0 + (uint32_t) q);
                        /* Eroded interior flag */
                        double erode = (g->rout[q] > 8.0f) ? 1.5 : 1.0;
                        if (r <= (double) g->rout[q] - erode &&
                            (g->rin[q] <= 0.5f || r >= (double) g->rin[q] + erode))
                        {
                            z |= PYRWFS_FLAG_INNER_PUP;
                        }
                        /* Inner rim flag (quadrant facing center (cx, cy)) */
                        double sgnx = (g->xc[q] >= (float) cx) ? 1.0 : -1.0;
                        double sgny = (g->yc[q] >= (float) cy) ? 1.0 : -1.0;
                        if (dx * sgnx < 0.0 && dy * sgny < 0.0 && r > 0.72 * (double) g->rout[q])
                        {
                            z |= PYRWFS_FLAG_INNER_RIM;
                        }
                        /* Optional spider-flanking bands (two orthogonal arms at spider_angle) */
                        if (shw > 0.0)
                        {
                            double xr = fabs(dx * ca + dy * sa);
                            double yr = fabs(-dx * sa + dy * ca);
                            if (xr <= shw || yr <= shw)
                            {
                                z |= PYRWFS_FLAG_SPIDER;
                            }
                        }
                    }
                    break;
                }
            }

            if (in_pup < 0)
            {
                double ax = fabs((double) x - cx);
                double ay = fabs((double) y - cy);

                if (in_obs)
                {
                    z = PYRWFS_ZONE_OUTER;
                }
                else if (ax < sx && ay < sy)
                {
                    /* Between the 4 pupil centers: split into central diamond vs H/V bridges */
                    double gap_x = sx - 0.55 * ravg;
                    double gap_y = sy - 0.55 * ravg;
                    if (gap_x < 2.0)
                    {
                        gap_x = 2.0;
                    }
                    if (gap_y < 2.0)
                    {
                        gap_y = 2.0;
                    }
                    if (ax <= gap_x && ay <= gap_y)
                    {
                        z = PYRWFS_ZONE_DIAMOND;
                    }
                    else if (ax > ay)
                    {
                        /* Near horizontal midline (between top & bottom pupils) */
                        z = PYRWFS_ZONE_BRIDGE_H;
                    }
                    else
                    {
                        /* Near vertical midline (between left & right pupils) */
                        z = PYRWFS_ZONE_BRIDGE_V;
                    }
                }
                else
                {
                    /* Check outer diffraction halo around any pupil vs far corners */
                    double dmin = 1e9;
                    for (int q = 0; q < PYRWFS_NPUP; q++)
                    {
                        double d = hypot((double) x - (double) g->xc[q],
                                         (double) y - (double) g->yc[q]) -
                                   (double) g->rout[q];
                        if (d < dmin)
                        {
                            dmin = d;
                        }
                    }
                    int is_corner =
                        ((double) x < bg_margin || (double) x >= (double) nx - bg_margin) &&
                        ((double) y < bg_margin || (double) y >= (double) ny - bg_margin);
                    if (is_corner && dmin > 2.0)
                    {
                        z = PYRWFS_ZONE_BG;
                    }
                    else
                    {
                        z = PYRWFS_ZONE_OUTER;
                    }
                }
            }

            zones[(size_t) y * nx + x] = z;
        }
    }
}

/* =========================================================================
 * Edge-based Sub-Pixel 4-Pupil Registration (wavefront-gradient immune)
 * ========================================================================= */
void pyrwfs_compute_soft_sobel(const float *im, uint32_t nx, uint32_t ny, float *edge_out)
{
    size_t npix = (size_t) nx * ny;
    memset(edge_out, 0, npix * sizeof(float));

    double gsum = 0.0;
    size_t gcnt = 0;

    for (uint32_t y = 1u; y + 1u < ny; y++)
    {
        const float *rm = im + (size_t) (y - 1u) * nx;
        const float *r0 = im + (size_t) y * nx;
        const float *rp = im + (size_t) (y + 1u) * nx;
        float       *eo = edge_out + (size_t) y * nx;

        for (uint32_t x = 1u; x + 1u < nx; x++)
        {
            float gx = (rm[x + 1u] + 2.0f * r0[x + 1u] + rp[x + 1u]) -
                       (rm[x - 1u] + 2.0f * r0[x - 1u] + rp[x - 1u]);
            float gy = (rp[x - 1u] + 2.0f * rp[x] + rp[x + 1u]) -
                       (rm[x - 1u] + 2.0f * rm[x] + rm[x + 1u]);
            float g  = hypotf(gx, gy);
            eo[x]    = g;
            if (g > 0.0f)
            {
                gsum += (double) g;
                gcnt++;
            }
        }
    }

    /* Soft-clip G / (G + scale) so intense flat-WF apex diffraction spikes do not
     * dominate over the geometric outer rim, central obscuration, and spiders. */
    float scale = (gcnt > 0u) ? (float) (gsum / (double) gcnt) : 1.0f;
    if (scale < 1e-12f)
    {
        scale = 1.0f;
    }
    for (size_t i = 0; i < npix; i++)
    {
        float g     = edge_out[i];
        edge_out[i] = g / (g + scale);
    }
}

int pyrwfs_pupreg_init(pyrwfs_pupreg_state_t  *st,
                       uint32_t                nx,
                       uint32_t                ny,
                       const float            *ref_im,
                       const pyrwfs_pupgeom_t *nom,
                       int                     edge_mode)
{
    memset(st, 0, sizeof(*st));
    st->nx        = nx;
    st->ny        = ny;
    st->edge_mode = edge_mode;
    st->nom       = *nom;

    size_t npix  = (size_t) nx * ny;
    st->ref_edge = (float *) calloc(npix, sizeof(float));
    st->cur_edge = (float *) calloc(npix, sizeof(float));
    st->wgt_map  = (float *) calloc(npix, sizeof(float));
    if (st->ref_edge == NULL || st->cur_edge == NULL || st->wgt_map == NULL)
    {
        free(st->ref_edge);
        free(st->cur_edge);
        free(st->wgt_map);
        memset(st, 0, sizeof(*st));
        return -1;
    }

    pyrwfs_compute_soft_sobel(ref_im, nx, ny, st->ref_edge);

    double cx = 0.25 * (nom->xc[0] + nom->xc[1] + nom->xc[2] + nom->xc[3]);
    double cy = 0.25 * (nom->yc[0] + nom->yc[1] + nom->yc[2] + nom->yc[3]);

    for (size_t i = 0; i < npix; i++)
    {
        st->wgt_map[i] = 1.0f;
    }

    if (edge_mode == 1)
    {
        /* Downweight the Strehl-sensitive inner diffraction quadrant facing (cx, cy) */
        for (int q = 0; q < PYRWFS_NPUP; q++)
        {
            double sgnx = (nom->xc[q] >= (float) cx) ? 1.0 : -1.0;
            double sgny = (nom->yc[q] >= (float) cy) ? 1.0 : -1.0;
            int    rad  = (int) ceilf(nom->rout[q] + 4.0f);
            int    x0   = (int) floorf(nom->xc[q]) - rad;
            int    x1   = (int) ceilf(nom->xc[q]) + rad;
            int    y0   = (int) floorf(nom->yc[q]) - rad;
            int    y1   = (int) ceilf(nom->yc[q]) + rad;
            if (x0 < 0)
            {
                x0 = 0;
            }
            if (y0 < 0)
            {
                y0 = 0;
            }
            if (x1 >= (int) nx)
            {
                x1 = (int) nx - 1;
            }
            if (y1 >= (int) ny)
            {
                y1 = (int) ny - 1;
            }
            for (int y = y0; y <= y1; y++)
            {
                double dy = (double) y - (double) nom->yc[q];
                for (int x = x0; x <= x1; x++)
                {
                    double dx = (double) x - (double) nom->xc[q];
                    double r  = hypot(dx, dy);
                    if (dx * sgnx < 0.0 && dy * sgny < 0.0 && r > 0.65 * (double) nom->rout[q])
                    {
                        st->wgt_map[(size_t) y * nx + (size_t) x] = 0.15f;
                    }
                }
            }
        }
    }

    st->ready = 1;
    return 0;
}

void pyrwfs_pupreg_free(pyrwfs_pupreg_state_t *st)
{
    if (st == NULL)
    {
        return;
    }
    free(st->ref_edge);
    free(st->cur_edge);
    free(st->wgt_map);
    memset(st, 0, sizeof(*st));
}

/* Measure 4-pupil shifts & decompose into 6 global DOFs + residual */
int pyrwfs_pupreg_run(pyrwfs_pupreg_state_t *st,
                      const float           *im,
                      int                    maxshift,
                      pyrwfs_pupgeom_t      *geom_out,
                      pyrwfs_pupdof_t       *dof_out)
{
    if (st == NULL || !st->ready || im == NULL || geom_out == NULL || dof_out == NULL)
    {
        return -1;
    }
    if (maxshift < 1)
    {
        maxshift = 1;
    }
    if (maxshift > 16)
    {
        maxshift = 16;
    }

    const uint32_t nx = st->nx;
    const uint32_t ny = st->ny;
    pyrwfs_compute_soft_sobel(im, nx, ny, st->cur_edge);

    double dxq[PYRWFS_NPUP];
    double dyq[PYRWFS_NPUP];
    double cpk[PYRWFS_NPUP];

    const int ngrid = 2 * maxshift + 1;

    for (int q = 0; q < PYRWFS_NPUP; q++)
    {
        int rad = (int) ceilf(st->nom.rout[q] + 3.0f);
        int x0  = (int) lroundf(st->nom.xc[q]) - rad;
        int x1  = (int) lroundf(st->nom.xc[q]) + rad;
        int y0  = (int) lroundf(st->nom.yc[q]) - rad;
        int y1  = (int) lroundf(st->nom.yc[q]) + rad;

        /* Clamp window so shifted reads stay in bounds */
        if (x0 < maxshift + 1)
        {
            x0 = maxshift + 1;
        }
        if (y0 < maxshift + 1)
        {
            y0 = maxshift + 1;
        }
        if (x1 > (int) nx - maxshift - 2)
        {
            x1 = (int) nx - maxshift - 2;
        }
        if (y1 > (int) ny - maxshift - 2)
        {
            y1 = (int) ny - maxshift - 2;
        }

        if (x1 <= x0 || y1 <= y0)
        {
            dxq[q] = 0.0;
            dyq[q] = 0.0;
            cpk[q] = 0.0;
            continue;
        }

        /* Weighted reference mean and variance in window */
        double wsum = 0.0;
        double rsum = 0.0;
        for (int y = y0; y <= y1; y++)
        {
            const float *re = st->ref_edge + (size_t) y * nx;
            const float *wm = st->wgt_map + (size_t) y * nx;
            for (int x = x0; x <= x1; x++)
            {
                double w = (double) wm[x];
                wsum += w;
                rsum += w * (double) re[x];
            }
        }
        double rmean = (wsum > 0.0) ? (rsum / wsum) : 0.0;
        double rvar  = 0.0;
        for (int y = y0; y <= y1; y++)
        {
            const float *re = st->ref_edge + (size_t) y * nx;
            const float *wm = st->wgt_map + (size_t) y * nx;
            for (int x = x0; x <= x1; x++)
            {
                double dr = (double) re[x] - rmean;
                rvar += (double) wm[x] * dr * dr;
            }
        }
        if (rvar <= 1e-18)
        {
            dxq[q] = 0.0;
            dyq[q] = 0.0;
            cpk[q] = 0.0;
            continue;
        }

        /* Evaluate ZNCC grid over [-maxshift, +maxshift]^2 */
        double cmap[33 * 33]; /* ngrid <= 33 since maxshift <= 16 */
        int    best_ix = maxshift;
        int    best_iy = maxshift;
        double best_c  = -2.0;

        for (int iy = 0; iy < ngrid; iy++)
        {
            int sy = iy - maxshift;
            for (int ix = 0; ix < ngrid; ix++)
            {
                int    sx   = ix - maxshift;
                double csum = 0.0;
                double c2   = 0.0;
                double rc   = 0.0;

                for (int y = y0; y <= y1; y++)
                {
                    const float *re = st->ref_edge + (size_t) y * nx;
                    const float *wm = st->wgt_map + (size_t) y * nx;
                    const float *ce = st->cur_edge + (size_t) (y + sy) * nx;
                    for (int x = x0; x <= x1; x++)
                    {
                        double w  = (double) wm[x];
                        double cv = (double) ce[x + sx];
                        double dr = (double) re[x] - rmean;
                        csum += w * cv;
                        c2 += w * cv * cv;
                        rc += w * dr * cv;
                    }
                }
                double cvar           = c2 - (csum * csum) / wsum;
                double denom          = sqrt(rvar * ((cvar > 1e-18) ? cvar : 1e-18));
                double corr           = rc / denom;
                cmap[iy * ngrid + ix] = corr;
                if (corr > best_c)
                {
                    best_c  = corr;
                    best_ix = ix;
                    best_iy = iy;
                }
            }
        }

        /* 1D parabolic sub-pixel refinement in x and y around interior peak */
        double sub_x = 0.0;
        double sub_y = 0.0;
        if (best_ix > 0 && best_ix + 1 < ngrid)
        {
            double cm    = cmap[best_iy * ngrid + (best_ix - 1)];
            double c0    = cmap[best_iy * ngrid + best_ix];
            double cp    = cmap[best_iy * ngrid + (best_ix + 1)];
            double denom = cm - 2.0 * c0 + cp;
            if (denom < -1e-12)
            {
                sub_x = 0.5 * (cm - cp) / denom;
                if (sub_x > 0.6)
                {
                    sub_x = 0.6;
                }
                else if (sub_x < -0.6)
                {
                    sub_x = -0.6;
                }
            }
        }
        if (best_iy > 0 && best_iy + 1 < ngrid)
        {
            double cm    = cmap[(best_iy - 1) * ngrid + best_ix];
            double c0    = cmap[best_iy * ngrid + best_ix];
            double cp    = cmap[(best_iy + 1) * ngrid + best_ix];
            double denom = cm - 2.0 * c0 + cp;
            if (denom < -1e-12)
            {
                sub_y = 0.5 * (cm - cp) / denom;
                if (sub_y > 0.6)
                {
                    sub_y = 0.6;
                }
                else if (sub_y < -0.6)
                {
                    sub_y = -0.6;
                }
            }
        }

        dxq[q] = (double) (best_ix - maxshift) + sub_x;
        dyq[q] = (double) (best_iy - maxshift) + sub_y;
        cpk[q] = best_c;
    }

    /* Populate updated geometry */
    for (int q = 0; q < PYRWFS_NPUP; q++)
    {
        geom_out->xc[q]   = st->nom.xc[q] + (float) dxq[q];
        geom_out->yc[q]   = st->nom.yc[q] + (float) dyq[q];
        geom_out->rout[q] = st->nom.rout[q];
        geom_out->rin[q]  = st->nom.rin[q];
        geom_out->corr[q] = (float) cpk[q];
    }

    /* 6-DOF geometric decomposition of the 4 pupil shifts */
    double cx0 = 0.25 * (st->nom.xc[0] + st->nom.xc[1] + st->nom.xc[2] + st->nom.xc[3]);
    double cy0 = 0.25 * (st->nom.yc[0] + st->nom.yc[1] + st->nom.yc[2] + st->nom.yc[3]);
    double sx0 = 0.25 * ((st->nom.xc[2] + st->nom.xc[3]) - (st->nom.xc[0] + st->nom.xc[1]));
    double sy0 = 0.25 * ((st->nom.yc[1] + st->nom.yc[3]) - (st->nom.yc[0] + st->nom.yc[2]));

    double dx  = 0.25 * (dxq[0] + dxq[1] + dxq[2] + dxq[3]);
    double dy  = 0.25 * (dyq[0] + dyq[1] + dyq[2] + dyq[3]);
    double dsx = 0.25 * ((dxq[2] + dxq[3]) - (dxq[0] + dxq[1]));
    double dsy = 0.25 * ((dyq[1] + dyq[3]) - (dyq[0] + dyq[2]));

    double r2sum  = 0.0;
    double rotsum = 0.0;
    double skwsum = 0.0;
    for (int q = 0; q < PYRWFS_NPUP; q++)
    {
        double u  = (double) st->nom.xc[q] - cx0;
        double v  = (double) st->nom.yc[q] - cy0;
        double rx = dxq[q] - dx;
        double ry = dyq[q] - dy;
        r2sum += u * u + v * v;
        rotsum += u * ry - v * rx;
        skwsum += u * ry + v * rx;
    }
    double rot   = (r2sum > 1e-12) ? (rotsum / r2sum) : 0.0;
    double skew  = (r2sum > 1e-12) ? (skwsum / r2sum) : 0.0;
    double scale = 0.5 * (((fabs(sx0) > 1e-6) ? (dsx / sx0) : 0.0) +
                          ((fabs(sy0) > 1e-6) ? (dsy / sy0) : 0.0));

    /* Non-rigid residual across the 4 pupils after subtracting affine 6-DOF model */
    double res2 = 0.0;
    for (int q = 0; q < PYRWFS_NPUP; q++)
    {
        double u     = (double) st->nom.xc[q] - cx0;
        double v     = (double) st->nom.yc[q] - cy0;
        double sgn_x = (q == 0 || q == 1) ? -1.0 : 1.0;
        double sgn_y = (q == 0 || q == 2) ? -1.0 : 1.0;
        double mx    = dx + sgn_x * dsx - rot * v + 0.5 * skew * v;
        double my    = dy + sgn_y * dsy + rot * u + 0.5 * skew * u;
        double ex    = dxq[q] - mx;
        double ey    = dyq[q] - my;
        res2 += ex * ex + ey * ey;
    }

    dof_out->dx    = (float) dx;
    dof_out->dy    = (float) dy;
    dof_out->dsx   = (float) dsx;
    dof_out->dsy   = (float) dsy;
    dof_out->rot   = (float) rot;
    dof_out->scale = (float) scale;
    dof_out->skew  = (float) skew;
    dof_out->resid = (float) sqrt(res2 / (double) PYRWFS_NPUP);

    return 0;
}

/* =========================================================================
 * Sub-Pixel 4-Pupil Cutout & Registration Gather -> Isum, Sx, Sy
 * ========================================================================= */
void pyrwfs_extract4_run_bg(const float            *im,
                            uint32_t                nx,
                            uint32_t                ny,
                            const pyrwfs_pupgeom_t *geom,
                            uint32_t                npix,
                            int                     norm_mode,
                            float                   bg_sub,
                            float                  *isum_out,
                            float                  *sx_out,
                            float                  *sy_out)
{
    const float half    = 0.5f * (float) (npix - 1u);
    double      sum_all = 0.0;
    size_t      cnt_pos = 0;

    for (uint32_t j = 0; j < npix; j++)
    {
        float v = (float) j - half;
        for (uint32_t i = 0; i < npix; i++)
        {
            float  u   = (float) i - half;
            size_t idx = (size_t) j * npix + i;

            float i0 =
                pyrwfs_sample_bilinear(im, nx, ny, geom->xc[0] + u, geom->yc[0] + v) - bg_sub;
            float i1 =
                pyrwfs_sample_bilinear(im, nx, ny, geom->xc[1] + u, geom->yc[1] + v) - bg_sub;
            float i2 =
                pyrwfs_sample_bilinear(im, nx, ny, geom->xc[2] + u, geom->yc[2] + v) - bg_sub;
            float i3 =
                pyrwfs_sample_bilinear(im, nx, ny, geom->xc[3] + u, geom->yc[3] + v) - bg_sub;

            float isum    = i0 + i1 + i2 + i3;
            isum_out[idx] = isum;
            sx_out[idx]   = (i2 + i3) - (i0 + i1);
            sy_out[idx]   = (i1 + i3) - (i0 + i2);
            if (isum > 0.0f)
            {
                sum_all += (double) isum;
                cnt_pos++;
            }
        }
    }

    float gnorm   = (cnt_pos > 0u) ? (float) (sum_all / (double) cnt_pos) : 1.0f;
    float floor_v = 1e-6f * ((gnorm > 1.0f) ? gnorm : 1.0f);

    if (norm_mode == 1)
    {
        /* Local per-pixel Ragazzoni normalization */
        for (size_t idx = 0; idx < (size_t) npix * npix; idx++)
        {
            float isum = isum_out[idx];
            if (isum > floor_v)
            {
                float inv = 1.0f / isum;
                sx_out[idx] *= inv;
                sy_out[idx] *= inv;
            }
            else
            {
                sx_out[idx] = 0.0f;
                sy_out[idx] = 0.0f;
            }
        }
    }
    else
    {
        /* Global mean-flux normalization */
        float inv = 1.0f / ((gnorm > floor_v) ? gnorm : floor_v);
        for (size_t idx = 0; idx < (size_t) npix * npix; idx++)
        {
            sx_out[idx] *= inv;
            sy_out[idx] *= inv;
        }
    }
}

void pyrwfs_extract4_run(const float            *im,
                         uint32_t                nx,
                         uint32_t                ny,
                         const pyrwfs_pupgeom_t *geom,
                         uint32_t                npix,
                         int                     norm_mode,
                         float                  *isum_out,
                         float                  *sx_out,
                         float                  *sy_out)
{
    pyrwfs_extract4_run_bg(im, nx, ny, geom, npix, norm_mode, 0.0f, isum_out, sx_out, sy_out);
}
