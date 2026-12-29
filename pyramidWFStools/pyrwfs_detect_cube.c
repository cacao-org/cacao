// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    pyrwfs_detect_cube.c
 * @brief   Temporal-variance 4-pupil geometry detector for 3D WFS cubes
 *          (Stage 0 preprocessing, Stage 2 coarse center, Stage 4 validation,
 *          and public `pyrwfs_detect_pupils_cube` orchestrator).
 *
 * Principle: In a 4-sided pyramid WFS (modulated or unmodulated, any aperture
 * shape), wavefront phase fluctuations redistribute local flux among the 4
 * sub-pupils at conjugate pupil coordinates, so the sum of the 4 properly
 * aligned pupil images has minimal temporal variance:
 *   Var_t[ sum_q I_q(c_q + u) ] = sum_q Var_t[I_q] + 2 * sum_{p<q} Cov_t[I_p, I_q]
 * Dropping the diagonal self-variance terms eliminates photon/readout noise
 * bias and bilinear noise-smoothing artifacts while strictly avoiding the
 * trivial dark-background solution.
 */

#include "pyrwfs_tlm_internal.h"

/* ---- Stage 0: Corner BG, dark-frame rejection, decimation, block detrend ---- */

/* Returns 0 on success (all output arrays allocated), 1 on static cube (*mean_im_out allocated
 * for single-frame fallback, all other outputs NULL), or -1 on error / <4 valid frames. */
static int cube_preprocess_and_detrend(const float *cube,
                                       uint32_t     nx,
                                       uint32_t     ny,
                                       uint32_t     nframes,
                                       uint32_t     cb,
                                       double      *bg_corner_out,
                                       float      **mean_im_out,
                                       float      **mean_net_out,
                                       float      **dX_out,
                                       uint32_t   **keep_t_out,
                                       uint32_t    *T_use_out)
{
    *bg_corner_out = 0.0;
    *mean_im_out   = NULL;
    *mean_net_out  = NULL;
    *dX_out        = NULL;
    *keep_t_out    = NULL;
    *T_use_out     = 0u;

    const size_t nimg = (size_t) nx * (size_t) ny;

    double   *bg_fr    = (double *) malloc((size_t) nframes * sizeof(double));
    double   *fflux    = (double *) malloc((size_t) nframes * sizeof(double));
    uint32_t *good_idx = (uint32_t *) malloc((size_t) nframes * sizeof(uint32_t));
    if (!bg_fr || !fflux || !good_idx)
    {
        free(bg_fr);
        free(fflux);
        free(good_idx);
        return -1;
    }

    for (uint32_t t = 0u; t < nframes; t++)
    {
        const float *fr = cube + (size_t) t * nimg;
        double       bs = 0.0;
        size_t       bc = 0u;
        for (uint32_t y = 0u; y < cb; y++)
        {
            for (uint32_t x = 0u; x < cb; x++)
            {
                bs += (double) fr[(size_t) y * nx + x];
                bs += (double) fr[(size_t) y * nx + (nx - 1u - x)];
                bs += (double) fr[(size_t) (ny - 1u - y) * nx + x];
                bs += (double) fr[(size_t) (ny - 1u - y) * nx + (nx - 1u - x)];
                bc += 4u;
            }
        }
        bg_fr[t] = (bc > 0u) ? (bs / (double) bc) : 0.0;
    }
    double bg_corner = pyrwfs_percentile_double(bg_fr, nframes, 0.50);

    for (uint32_t t = 0u; t < nframes; t++)
    {
        const float *fr = cube + (size_t) t * nimg;
        double       fs = 0.0;
        for (size_t i = 0; i < nimg; i++)
        {
            fs += (double) fr[i] - bg_corner;
        }
        fflux[t] = fs;
    }
    double   fmed  = pyrwfs_percentile_double(fflux, nframes, 0.50);
    uint32_t ngood = 0u;
    for (uint32_t t = 0u; t < nframes; t++)
    {
        if (fmed <= 0.0 || fflux[t] > 0.25 * fmed)
        {
            good_idx[ngood++] = t;
        }
    }
    free(bg_fr);
    free(fflux);
    if (ngood < 4u)
    {
        free(good_idx);
        return -1;
    }

    /* Cap at 128 evenly spaced valid frames for bounded runtime */
    uint32_t  T        = (ngood > 128u) ? 128u : ngood;
    float    *mean_im  = (float *) calloc(nimg, sizeof(float));
    float    *mean_net = (float *) calloc(nimg, sizeof(float));
    float    *dX       = (float *) malloc((size_t) T * nimg * sizeof(float));
    double   *e_fr     = (double *) malloc((size_t) T * sizeof(double));
    uint32_t *keep_t   = (uint32_t *) malloc((size_t) T * sizeof(uint32_t));
    if (!mean_im || !mean_net || !dX || !e_fr || !keep_t)
    {
        free(good_idx);
        free(mean_im);
        free(mean_net);
        free(dX);
        free(e_fr);
        free(keep_t);
        return -1;
    }

    for (uint32_t k = 0u; k < T; k++)
    {
        uint32_t     src_t = good_idx[(uint32_t) (((uint64_t) k * ngood) / T)];
        const float *fr    = cube + (size_t) src_t * nimg;
        float       *dst   = dX + (size_t) k * nimg;
        memcpy(dst, fr, nimg * sizeof(float));
        for (size_t i = 0; i < nimg; i++)
        {
            mean_im[i] += fr[i];
        }
    }
    free(good_idx);

    float  invT    = 1.0f / (float) T;
    double mean_s  = 0.0;
    double mean_s2 = 0.0;
    for (size_t i = 0; i < nimg; i++)
    {
        mean_im[i] *= invT;
        double v    = (double) mean_im[i] - bg_corner;
        mean_net[i] = (v > 0.0) ? (float) v : 0.0f;
        mean_s += v;
        mean_s2 += v * v;
    }
    double mean_var = mean_s2 / (double) nimg - (mean_s / (double) nimg) * (mean_s / (double) nimg);
    if (mean_var < 0.0)
    {
        mean_var = 0.0;
    }

    /* Block-detrended fluctuations (blocks of ~16 frames) reject slow pupil jumps / Strehl steps */
    uint32_t nblk = (T >= 24u) ? (T / 16u) : 1u;
    if (nblk < 1u)
    {
        nblk = 1u;
    }
    float *blk_mean = (float *) calloc(nimg, sizeof(float));
    if (blk_mean == NULL)
    {
        free(mean_im);
        free(mean_net);
        free(dX);
        free(e_fr);
        free(keep_t);
        return -1;
    }
    for (uint32_t b = 0u; b < nblk; b++)
    {
        uint32_t t0 = (uint32_t) (((uint64_t) b * T) / nblk);
        uint32_t t1 = (uint32_t) (((uint64_t) (b + 1u) * T) / nblk);
        uint32_t nb = t1 - t0;
        memset(blk_mean, 0, nimg * sizeof(float));
        for (uint32_t k = t0; k < t1; k++)
        {
            const float *fr = dX + (size_t) k * nimg;
            for (size_t i = 0; i < nimg; i++)
            {
                blk_mean[i] += fr[i];
            }
        }
        float invb = 1.0f / (float) nb;
        for (size_t i = 0; i < nimg; i++)
        {
            blk_mean[i] *= invb;
        }
        for (uint32_t k = t0; k < t1; k++)
        {
            float *fr = dX + (size_t) k * nimg;
            double e  = 0.0;
            for (size_t i = 0; i < nimg; i++)
            {
                float dv = fr[i] - blk_mean[i];
                fr[i]    = dv;
                e += (double) dv * (double) dv;
            }
            e_fr[k] = e / (double) nimg;
        }
    }
    free(blk_mean);

    double emed = pyrwfs_percentile_double(e_fr, T, 0.50);
    if (emed <= 1e-10 * (mean_var + 1e-12))
    {
        /* Static cube (no wavefront variation): hand mean_im back for single-frame fallback */
        free(mean_net);
        free(dX);
        free(e_fr);
        free(keep_t);
        *bg_corner_out = bg_corner;
        *mean_im_out   = mean_im;
        return 1;
    }

    /* Drop outlier step-transition frames (> 3.5x median L2 energy) */
    uint32_t T_use = 0u;
    for (uint32_t k = 0u; k < T; k++)
    {
        if (e_fr[k] <= 3.5 * emed)
        {
            keep_t[T_use++] = k;
        }
    }
    if (T_use < 4u)
    {
        T_use = T;
        for (uint32_t k = 0u; k < T; k++)
        {
            keep_t[k] = k;
        }
    }
    free(e_fr);

    *bg_corner_out = bg_corner;
    *mean_im_out   = mean_im;
    *mean_net_out  = mean_net;
    *dX_out        = dX;
    *keep_t_out    = keep_t;
    *T_use_out     = T_use;
    return 0;
}

/* ---- Stage 2: Coarse global center (cx0, cy0) from aligned cancellation map ---- */

static void cube_find_coarse_center(const float    *dX,
                                    const uint32_t *keep_t,
                                    uint32_t        T_use,
                                    uint32_t        nx,
                                    uint32_t        ny,
                                    const double    p0[6],
                                    const double    del0_x[4],
                                    const double    del0_y[4],
                                    double         *cx0_out,
                                    double         *cy0_out)
{
    const size_t nimg   = (size_t) nx * (size_t) ny;
    const double inv_tu = 1.0 / (double) T_use;

    double min_dx = del0_x[0], max_dx = del0_x[0];
    double min_dy = del0_y[0], max_dy = del0_y[0];
    for (int q = 1; q < 4; q++)
    {
        if (del0_x[q] < min_dx)
        {
            min_dx = del0_x[q];
        }
        if (del0_x[q] > max_dx)
        {
            max_dx = del0_x[q];
        }
        if (del0_y[q] < min_dy)
        {
            min_dy = del0_y[q];
        }
        if (del0_y[q] > max_dy)
        {
            max_dy = del0_y[q];
        }
    }
    int xmin = (int) ceil(-min_dx);
    int xmax = (int) floor((double) (nx - 1u) - max_dx);
    int ymin = (int) ceil(-min_dy);
    int ymax = (int) floor((double) (ny - 1u) - max_dy);
    if (xmin < 1)
    {
        xmin = 1;
    }
    if (ymin < 1)
    {
        ymin = 1;
    }
    if (xmax > (int) nx - 2)
    {
        xmax = (int) nx - 2;
    }
    if (ymax > (int) ny - 2)
    {
        ymax = (int) ny - 2;
    }

    double cx0 = 0.5 * (double) (nx - 1u);
    double cy0 = 0.5 * (double) (ny - 1u);
    if (xmax > xmin + 4 && ymax > ymin + 4)
    {
        int     bw_w = xmax - xmin + 1;
        int     bw_h = ymax - ymin + 1;
        size_t  nb   = (size_t) bw_w * (size_t) bw_h;
        double *cmap = (double *) calloc(nb, sizeof(double));
        if (cmap != NULL)
        {
            int idx_dx[4], idx_dy[4];
            for (int q = 0; q < 4; q++)
            {
                idx_dx[q] = (int) lround(del0_x[q]);
                idx_dy[q] = (int) lround(del0_y[q]);
            }
            for (int y = ymin; y <= ymax; y++)
            {
                for (int x = xmin; x <= xmax; x++)
                {
                    int qx[4], qy[4];
                    int ok_all = 1;
                    for (int q = 0; q < 4; q++)
                    {
                        qx[q] = x + idx_dx[q];
                        qy[q] = y + idx_dy[q];
                        if (qx[q] < 0 || qx[q] >= (int) nx || qy[q] < 0 || qy[q] >= (int) ny)
                        {
                            ok_all = 0;
                            break;
                        }
                    }
                    if (!ok_all)
                    {
                        continue;
                    }
                    size_t off0 = (size_t) qy[0] * nx + (size_t) qx[0];
                    size_t off1 = (size_t) qy[1] * nx + (size_t) qx[1];
                    size_t off2 = (size_t) qy[2] * nx + (size_t) qx[2];
                    size_t off3 = (size_t) qy[3] * nx + (size_t) qx[3];
                    double vind = 0.0;
                    double vsum = 0.0;
                    for (uint32_t kk = 0u; kk < T_use; kk++)
                    {
                        const float *fr = dX + (size_t) keep_t[kk] * nimg;
                        double       v0 = (double) fr[off0];
                        double       v1 = (double) fr[off1];
                        double       v2 = (double) fr[off2];
                        double       v3 = (double) fr[off3];
                        double       s  = v0 + v1 + v2 + v3;
                        vind += v0 * v0 + v1 * v1 + v2 * v2 + v3 * v3;
                        vsum += s * s;
                    }
                    double cval = (vind - vsum) * inv_tu;
                    cmap[(size_t) (y - ymin) * (size_t) bw_w + (size_t) (x - xmin)] =
                        (cval > 0.0) ? cval : 0.0;
                }
            }
            double sep_a0   = hypot(2.0 * p0[0], 2.0 * p0[1]);
            double sep_b0   = hypot(2.0 * p0[2], 2.0 * p0[3]);
            double sep_min0 = (sep_a0 < sep_b0) ? sep_a0 : sep_b0;

            /* Locate the true 4-pupil overlap peak via 2D box-smoothed integral image of cmap
             * (4-pupil overlap has ~4-6x higher integrated cancellation than any 2-pupil ghost),
             * then take the local centroid strictly within radius 0.48*sep_min0 of that peak. */
            double *ii_buf =
                (double *) calloc((size_t) (bw_h + 1) * (size_t) (bw_w + 1), sizeof(double));
            int pk_x = xmin + bw_w / 2;
            int pk_y = ymin + bw_h / 2;
            if (ii_buf != NULL)
            {
                int iw = bw_w + 1;
                for (int j = 0; j < bw_h; j++)
                {
                    double rsum = 0.0;
                    for (int i = 0; i < bw_w; i++)
                    {
                        rsum += cmap[(size_t) j * (size_t) bw_w + (size_t) i];
                        ii_buf[(size_t) (j + 1) * (size_t) iw + (size_t) (i + 1)] =
                            ii_buf[(size_t) j * (size_t) iw + (size_t) (i + 1)] + rsum;
                    }
                }
                int br = (int) lround(0.48 * sep_min0);
                if (br < 4)
                {
                    br = 4;
                }
                double best_box = -1.0;
                for (int j = 0; j < bw_h; j++)
                {
                    int j0 = (j - br > 0) ? (j - br) : 0;
                    int j1 = (j + br + 1 < bw_h) ? (j + br + 1) : bw_h;
                    for (int i = 0; i < bw_w; i++)
                    {
                        int    i0 = (i - br > 0) ? (i - br) : 0;
                        int    i1 = (i + br + 1 < bw_w) ? (i + br + 1) : bw_w;
                        double bs = ii_buf[(size_t) j1 * (size_t) iw + (size_t) i1] -
                                    ii_buf[(size_t) j0 * (size_t) iw + (size_t) i1] -
                                    ii_buf[(size_t) j1 * (size_t) iw + (size_t) i0] +
                                    ii_buf[(size_t) j0 * (size_t) iw + (size_t) i0];
                        if (bs > best_box)
                        {
                            best_box = bs;
                            pk_x     = xmin + i;
                            pk_y     = ymin + j;
                        }
                    }
                }
                free(ii_buf);
            }

            double  loc_r  = 0.48 * sep_min0;
            double  loc_r2 = loc_r * loc_r;
            double *loc_v  = (double *) malloc(nb * sizeof(double));
            size_t  nloc   = 0u;
            if (loc_v != NULL)
            {
                for (int y = ymin; y <= ymax; y++)
                {
                    double dy = (double) (y - pk_y);
                    for (int x = xmin; x <= xmax; x++)
                    {
                        double dx = (double) (x - pk_x);
                        if (dx * dx + dy * dy <= loc_r2)
                        {
                            loc_v[nloc++] =
                                cmap[(size_t) (y - ymin) * (size_t) bw_w + (size_t) (x - xmin)];
                        }
                    }
                }
            }
            double c95 = (nloc > 0u) ? pyrwfs_percentile_double(loc_v, nloc, 0.95) : 0.0;
            free(loc_v);
            if (c95 > 0.0)
            {
                double sx_c  = 0.0;
                double sy_c  = 0.0;
                size_t cnt_c = 0u;
                double thr_c = 0.15 * c95;
                for (int y = ymin; y <= ymax; y++)
                {
                    double dy = (double) (y - pk_y);
                    for (int x = xmin; x <= xmax; x++)
                    {
                        double dx = (double) (x - pk_x);
                        if (dx * dx + dy * dy <= loc_r2 &&
                            cmap[(size_t) (y - ymin) * (size_t) bw_w + (size_t) (x - xmin)] > thr_c)
                        {
                            sx_c += (double) x;
                            sy_c += (double) y;
                            cnt_c++;
                        }
                    }
                }
                if (cnt_c >= 16u)
                {
                    cx0 = sx_c / (double) cnt_c;
                    cy0 = sy_c / (double) cnt_c;
                }
            }
            free(cmap);
        }
    }

    *cx0_out = cx0;
    *cy0_out = cy0;
}

/* ---- Stage 4: Global center, radii, optional ref anchoring, and sanity guard ---- */

static int cube_fit_center_and_validate(const float      *mean_net,
                                        const float      *mean_im,
                                        const float      *ref_im,
                                        uint32_t          nx,
                                        uint32_t          ny,
                                        uint32_t          cb,
                                        double            bg_corner,
                                        double            cx0,
                                        double            cy0,
                                        const double      p[6],
                                        pyrwfs_pupgeom_t *out)
{
    const size_t nimg = (size_t) nx * (size_t) ny;

    double del_x[4], del_y[4];
    pyrwfs_p_to_delta(p, del_x, del_y);
    double sep_a   = hypot(2.0 * p[0], 2.0 * p[1]);
    double sep_b   = hypot(2.0 * p[2], 2.0 * p[3]);
    double sep_min = (sep_a < sep_b) ? sep_a : sep_b;

    double cx = cx0, cy = cy0, rout = 0.40 * sep_min, rin = 0.0;
    if (pyrwfs_fit_aligned_sum_circle(mean_net, nx, ny, cx0, cy0, del_x, del_y, sep_min, &cx, &cy,
                                      &rout, &rin) != 0)
    {
        return pyrwfs_detect_pupils((ref_im != NULL) ? ref_im : mean_im, nx, ny, 0.25f, out);
    }

    if (ref_im != NULL)
    {
        /* Anchor global center (cx, cy) to ref_im while keeping clean turbulent radii (rout, rin) */
        double bg_r_sum = 0.0;
        size_t bg_r_cnt = 0u;
        for (uint32_t y = 0u; y < cb; y++)
        {
            for (uint32_t x = 0u; x < cb; x++)
            {
                bg_r_sum += (double) ref_im[(size_t) y * nx + x];
                bg_r_sum += (double) ref_im[(size_t) y * nx + (nx - 1u - x)];
                bg_r_sum += (double) ref_im[(size_t) (ny - 1u - y) * nx + x];
                bg_r_sum += (double) ref_im[(size_t) (ny - 1u - y) * nx + (nx - 1u - x)];
                bg_r_cnt += 4u;
            }
        }
        double bg_r    = (bg_r_cnt > 0u) ? (bg_r_sum / (double) bg_r_cnt) : bg_corner;
        float *ref_net = (float *) malloc(nimg * sizeof(float));
        if (ref_net != NULL)
        {
            for (size_t i = 0; i < nimg; i++)
            {
                double v   = (double) ref_im[i] - bg_r;
                ref_net[i] = (v > 0.0) ? (float) v : 0.0f;
            }
            double cx_r = cx, cy_r = cy, rout_r = rout, rin_r = rin;
            if (pyrwfs_fit_aligned_sum_circle(ref_net, nx, ny, cx, cy, del_x, del_y, sep_min, &cx_r,
                                              &cy_r, &rout_r, &rin_r) == 0 &&
                rout_r >= 0.80 * rout && rout_r <= 1.25 * rout &&
                hypot(cx_r - cx, cy_r - cy) <= 0.25 * sep_min)
            {
                cx = cx_r;
                cy = cy_r;
            }
            free(ref_net);
        }
    }

    /* Final geometric sanity guard: reject degenerate radius/separation collapse or off-frame disks */
    int geom_ok = (rout >= 3.0 && rout <= 0.52 * sep_min);
    for (int q = 0; q < PYRWFS_NPUP && geom_ok; q++)
    {
        double xq = cx + del_x[q];
        double yq = cy + del_y[q];
        if (xq - 0.85 * rout < -1.0 || xq + 0.85 * rout > (double) nx ||
            yq - 0.85 * rout < -1.0 || yq + 0.85 * rout > (double) ny)
        {
            geom_ok = 0;
        }
    }
    if (geom_ok && ref_im != NULL)
    {
        pyrwfs_pupgeom_t g_ref;
        if (pyrwfs_detect_pupils(ref_im, nx, ny, 0.25f, &g_ref) == 0)
        {
            double r_ref = 0.25 * ((double) g_ref.rout[0] + (double) g_ref.rout[1] +
                                   (double) g_ref.rout[2] + (double) g_ref.rout[3]);
            double sh_r  = hypot(
                0.5 * ((double) (g_ref.xc[2] + g_ref.xc[3]) - (double) (g_ref.xc[0] + g_ref.xc[1])),
                0.5 * ((double) (g_ref.yc[2] + g_ref.yc[3]) - (double) (g_ref.yc[0] + g_ref.yc[1])));
            double sv_r = hypot(
                0.5 * ((double) (g_ref.xc[1] + g_ref.xc[3]) - (double) (g_ref.xc[0] + g_ref.xc[2])),
                0.5 * ((double) (g_ref.yc[1] + g_ref.yc[3]) - (double) (g_ref.yc[0] + g_ref.yc[2])));
            if (r_ref >= 4.0 &&
                (rout < 0.72 * r_ref || rout > 1.30 * r_ref ||
                 (sh_r >= 8.0 && (sep_a < 0.72 * sh_r || sep_a > 1.30 * sh_r)) ||
                 (sv_r >= 8.0 && (sep_b < 0.72 * sv_r || sep_b > 1.30 * sv_r))))
            {
                *out = g_ref;
                return 0;
            }
        }
    }
    if (!geom_ok)
    {
        return pyrwfs_detect_pupils((ref_im != NULL) ? ref_im : mean_im, nx, ny, 0.25f, out);
    }

    for (int q = 0; q < PYRWFS_NPUP; q++)
    {
        out->xc[q]   = (float) (cx + del_x[q]);
        out->yc[q]   = (float) (cy + del_y[q]);
        out->rout[q] = (float) rout;
        out->rin[q]  = (float) rin;
        out->corr[q] = 1.0f;
    }
    return 0;
}

/* ---- Public Entry Point ---- */

/* Auto-detect 4 pupil centers and radii from a 3D WFS cube (nframes x ny x nx)
 * by minimizing the noise-unbiased 4-pupil sum temporal variance.
 * Optional `ref_im` (may be NULL) anchors the global center (cx, cy) to `ref_im`
 * while retaining sub-0.05-pix relative pupil alignment and clean turbulent radii.
 * Falls back gracefully to single-frame `pyrwfs_detect_pupils` if temporal signal is absent. */
int pyrwfs_detect_pupils_cube(const float      *cube,
                              uint32_t          nx,
                              uint32_t          ny,
                              uint32_t          nframes,
                              const float      *ref_im,
                              pyrwfs_pupgeom_t *out)
{
    if (cube == NULL || out == NULL || nx < 16u || ny < 16u)
    {
        return -1;
    }
    if (nframes < 4u)
    {
        return pyrwfs_detect_pupils((ref_im != NULL) ? ref_im : cube, nx, ny, 0.25f, out);
    }

    uint32_t cb = ((nx < ny) ? nx : ny) / 12u;
    if (cb < 2u)
    {
        cb = 2u;
    }
    if (cb > 8u)
    {
        cb = 8u;
    }

    /* Stage 0: Corner BG, dark-frame rejection, decimation, and block detrending */
    double    bg_corner = 0.0;
    float    *mean_im   = NULL;
    float    *mean_net  = NULL;
    float    *dX        = NULL;
    uint32_t *keep_t    = NULL;
    uint32_t  T_use     = 0u;
    int       rc_pre    = cube_preprocess_and_detrend(cube, nx, ny, nframes, cb, &bg_corner,
                                                      &mean_im, &mean_net, &dX, &keep_t, &T_use);
    if (rc_pre != 0)
    {
        int rc_fb = pyrwfs_detect_pupils(
            (ref_im != NULL) ? ref_im : ((mean_im != NULL) ? mean_im : cube), nx, ny, 0.25f, out);
        free(mean_im);
        return rc_fb;
    }

    /* Stage 1a: Global temporal-fluctuation autocovariance A(dx, dy) + edge autocorr R_edge */
    int      bin2    = (nx > 256u || ny > 256u) ? 1 : 0;
    uint32_t nxb     = bin2 ? (nx / 2u) : nx;
    uint32_t nyb     = bin2 ? (ny / 2u) : ny;
    double   scale_b = bin2 ? 2.0 : 1.0;
    uint32_t px      = pyrwfs_next_pow2(2u * nxb);
    uint32_t py      = pyrwfs_next_pow2(2u * nyb);

    double *re_a = pyrwfs_cube_compute_temporal_autocov(dX, keep_t, T_use, nx, ny, bin2, px, py);
    if (re_a == NULL)
    {
        int rc_fb = pyrwfs_detect_pupils((ref_im != NULL) ? ref_im : mean_im, nx, ny, 0.25f, out);
        free(mean_im);
        free(mean_net);
        free(dX);
        free(keep_t);
        return rc_fb;
    }

    double *r_edge = (double *) malloc((size_t) px * (size_t) py * sizeof(double));
    if (r_edge != NULL && pyrwfs_edge_autocorr(mean_net, nx, ny, bin2, px, py, r_edge) != 0)
    {
        free(r_edge);
        r_edge = NULL;
    }

    /* Stage 1b: 4-pupil basis lattice search & independent diagonal polish -> p0[6] */
    double p0[6];
    int    rc_lat = pyrwfs_cube_find_coarse_lattice(re_a, r_edge, px, py, nxb, nyb, scale_b, p0);
    free(r_edge);
    free(re_a);
    if (rc_lat != 0)
    {
        int rc_fb = pyrwfs_detect_pupils((ref_im != NULL) ? ref_im : mean_im, nx, ny, 0.25f, out);
        free(mean_im);
        free(mean_net);
        free(dX);
        free(keep_t);
        return rc_fb;
    }

    /* Stage 2: Coarse global center (cx0, cy0) from 4-pupil cancellation map */
    double del0_x[4], del0_y[4];
    pyrwfs_p_to_delta(p0, del0_x, del0_y);
    double cx0 = 0.0, cy0 = 0.0;
    cube_find_coarse_center(dX, keep_t, T_use, nx, ny, p0, del0_x, del0_y, &cx0, &cy0);

    int c0x[4], c0y[4];
    for (int q = 0; q < 4; q++)
    {
        c0x[q] = (int) lround(cx0 + del0_x[q]);
        c0y[q] = (int) lround(cy0 + del0_y[q]);
    }
    double sep_a   = hypot(2.0 * p0[0], 2.0 * p0[1]);
    double sep_b   = hypot(2.0 * p0[2], 2.0 * p0[3]);
    double sep_min = (sep_a < sep_b) ? sep_a : sep_b;
    if (sep_min < 8.0)
    {
        int rc_fb = pyrwfs_detect_pupils((ref_im != NULL) ? ref_im : mean_im, nx, ny, 0.25f, out);
        free(mean_im);
        free(mean_net);
        free(dX);
        free(keep_t);
        return rc_fb;
    }

    /* Stage 3a: Disjoint Voronoi 6-pair cross-covariance half-pixel tables K_pq */
    pyrwfs_xcov_obj_t xobj;
    int               M = 0;
    int               rc_tab =
        pyrwfs_cube_build_voronoi_xcov(dX, keep_t, T_use, nx, ny, c0x, c0y, sep_min, &xobj, &M);
    free(dX);
    free(keep_t);
    if (rc_tab != 0)
    {
        int rc_fb = pyrwfs_detect_pupils((ref_im != NULL) ? ref_im : mean_im, nx, ny, 0.25f, out);
        free(mean_im);
        free(mean_net);
        return rc_fb;
    }

    /* Stage 3b: Sub-pixel opposite-diagonal, Mode-C, and quadrupole debias refinement */
    double p[6];
    pyrwfs_cube_refine_subpix_geometry(mean_net, nx, ny, cx0, cy0, p0, sep_min, M, &xobj, p);
    for (int k = 0; k < 6; k++)
    {
        free(xobj.K_tabs[k]);
    }

    /* Stage 4: Global center, radii, optional ref anchoring, and geometric sanity guard */
    int rc = cube_fit_center_and_validate(mean_net, mean_im, ref_im, nx, ny, cb, bg_corner, cx0,
                                          cy0, p, out);
    free(mean_im);
    free(mean_net);
    return rc;
}
