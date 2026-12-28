// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    pyrwfs_detect_single.c
 * @brief   Single-frame 4-pupil geometry detector (outer-rim radial-cliff IRLS Kasa fit)
 */

#include "pyrwfs_tlm_internal.h"

/* Auto-detect 4 pupil centers and radii from a 2D intensity image.
 * Uses robust histogram median thresholding + 270-deg outer-rim radial-cliff
 * Kasa circle fit so intense non-modulated inner-rim / apex-diamond spikes
 * do NOT pull the detected pupil centers inward. */
int pyrwfs_detect_pupils(const float      *im,
                         uint32_t          nx,
                         uint32_t          ny,
                         float             thr_frac,
                         pyrwfs_pupgeom_t *out)
{
    if (im == NULL || out == NULL || nx < 8u || ny < 8u)
    {
        return -1;
    }
    if (thr_frac <= 0.0f || thr_frac >= 1.0f)
    {
        thr_frac = 0.25f;
    }

    uint32_t hx = nx / 2u;
    uint32_t hy = ny / 2u;

    /* Corner background estimate (4 corner boxes of size ~nx/10) */
    uint32_t cb = nx / 10u;
    if (cb < 2u)
    {
        cb = 2u;
    }
    if (cb > ny / 4u)
    {
        cb = ny / 4u;
    }
    double bg_sum = 0.0;
    size_t bg_cnt = 0;
    for (uint32_t y = 0; y < cb; y++)
    {
        for (uint32_t x = 0; x < cb; x++)
        {
            bg_sum += (double) im[y * nx + x];
            bg_sum += (double) im[y * nx + (nx - 1u - x)];
            bg_sum += (double) im[(ny - 1u - y) * nx + x];
            bg_sum += (double) im[(ny - 1u - y) * nx + (nx - 1u - x)];
            bg_cnt += 4u;
        }
    }
    double bg = (bg_cnt > 0u) ? (bg_sum / (double) bg_cnt) : 0.0;

    for (int q = 0; q < PYRWFS_NPUP; q++)
    {
        uint32_t x0 = (q == 0 || q == 1) ? 0u : hx;
        uint32_t x1 = (q == 0 || q == 1) ? hx : nx;
        uint32_t y0 = (q == 0 || q == 2) ? 0u : hy;
        uint32_t y1 = (q == 0 || q == 2) ? hy : ny;

        double vmax = 0.0;
        for (uint32_t y = y0; y < y1; y++)
        {
            const float *row = im + (size_t) y * nx;
            for (uint32_t x = x0; x < x1; x++)
            {
                double v = (double) row[x] - bg;
                if (v > vmax)
                {
                    vmax = v;
                }
            }
        }
        if (vmax <= 0.0)
        {
            return -1;
        }

        /* Robust median of active pixels (> 2% of vmax) via 256-bin histogram so
         * intense flat-WF apex diffraction spikes cannot inflate the threshold. */
        size_t hist[256];
        memset(hist, 0, sizeof(hist));
        size_t nact = 0;
        double vmin = 0.02 * vmax;
        for (uint32_t y = y0; y < y1; y++)
        {
            const float *row = im + (size_t) y * nx;
            for (uint32_t x = x0; x < x1; x++)
            {
                double v = (double) row[x] - bg;
                if (v > vmin)
                {
                    int bin = (int) (255.0 * (v - vmin) / (vmax - vmin + 1e-12));
                    if (bin < 0)
                    {
                        bin = 0;
                    }
                    else if (bin > 255)
                    {
                        bin = 255;
                    }
                    hist[bin]++;
                    nact++;
                }
            }
        }
        double vmed = 0.25 * vmax;
        if (nact > 0u)
        {
            size_t acc = 0;
            for (int b = 0; b < 256; b++)
            {
                acc += hist[b];
                if (acc * 2u >= nact)
                {
                    vmed = vmin + ((double) b + 0.5) / 256.0 * (vmax - vmin);
                    break;
                }
            }
        }

        double thr = (double) thr_frac * vmed;
        if (thr < 0.75 * vmed)
        {
            /* Keep initial rough footprint above inter-pupil bridge halo */
            thr = 0.75 * vmed;
        }
        double sx = 0.0;
        double sy = 0.0;
        size_t np = 0;
        for (uint32_t y = y0; y < y1; y++)
        {
            const float *row = im + (size_t) y * nx;
            for (uint32_t x = x0; x < x1; x++)
            {
                if ((double) row[x] - bg > thr)
                {
                    sx += (double) x;
                    sy += (double) y;
                    np++;
                }
            }
        }
        if (np < 9u)
        {
            /* Fallback to caller threshold if 0.75*vmed was too high */
            thr = (double) thr_frac * vmed;
            sx  = 0.0;
            sy  = 0.0;
            np  = 0;
            for (uint32_t y = y0; y < y1; y++)
            {
                const float *row = im + (size_t) y * nx;
                for (uint32_t x = x0; x < x1; x++)
                {
                    if ((double) row[x] - bg > thr)
                    {
                        sx += (double) x;
                        sy += (double) y;
                        np++;
                    }
                }
            }
            if (np < 9u)
            {
                return -1;
            }
        }
        double xc   = sx / (double) np;
        double yc   = sy / (double) np;
        double rout = sqrt((double) np / 3.1415926535897932);
        if (rout < 3.0)
        {
            rout = 3.0;
        }

        /* Refine (xc, yc, rout) via 3-pass outer-rim radial-cliff Kasa circle fit,
         * walking INWARD from the outside to grab the outermost rim (never central
         * obscuration or inner apex diffraction cusp). On iter==0 start near the
         * quadrant geometric center with wide rhi so faint non-modulated pupils
         * whose inner cusp is much brighter than the interior still hit the true rim. */
        double in_x = (q == 0 || q == 1) ? 1.0 : -1.0;
        double in_y = (q == 0 || q == 2) ? 1.0 : -1.0;
        double qcx  = 0.5 * (double) (x0 + x1);
        double qcy  = 0.5 * (double) (y0 + y1);
        double qmin = (double) ((x1 - x0 < y1 - y0) ? (x1 - x0) : (y1 - y0));

        /* If initial intensity centroid got pulled inward toward the central apex
         * or shrank (characteristic of non-modulated flat-WF diffraction), seed at (qcx, qcy). */
        if ((xc - qcx) * in_x > 0.04 * qmin || (yc - qcy) * in_y > 0.04 * qmin ||
            rout < 0.32 * qmin)
        {
            xc   = qcx;
            yc   = qcy;
            rout = 0.40 * qmin;
        }

        for (int iter = 0; iter < 3; iter++)
        {
            double px[96], py[96], pw[96];
            int    npts = 0;
            double rlo  = (iter == 0) ? (0.22 * qmin) : (0.72 * rout);
            double rhi  = (iter == 0) ? (0.50 * qmin) : (1.35 * rout);

            for (int k = 0; k < 72; k++)
            {
                double th = (2.0 * 3.1415926535897932 * (double) k) / 72.0;
                double ct = cos(th);
                double st = sin(th);
                /* Skip the inner quadrant pointing toward the central diamond / bridges */
                if (ct * in_x > 0.0 && st * in_y > 0.0)
                {
                    continue;
                }

                /* Clamp r_max strictly inside own quadrant so rays never cross into a neighbor */
                double r_max = rhi;
                if (ct > 1e-6)
                {
                    double lim = ((double) x1 - 2.0 - xc) / ct;
                    if (lim < r_max)
                    {
                        r_max = lim;
                    }
                }
                else if (ct < -1e-6)
                {
                    double lim = ((double) x0 + 1.0 - xc) / ct;
                    if (lim < r_max)
                    {
                        r_max = lim;
                    }
                }
                if (st > 1e-6)
                {
                    double lim = ((double) y1 - 2.0 - yc) / st;
                    if (lim < r_max)
                    {
                        r_max = lim;
                    }
                }
                else if (st < -1e-6)
                {
                    double lim = ((double) y0 + 1.0 - yc) / st;
                    if (lim < r_max)
                    {
                        r_max = lim;
                    }
                }
                if (r_max <= rlo + 2.0)
                {
                    continue;
                }

                double step  = 0.5;
                int    nstep = (int) floor((r_max - rlo) / step);
                if (nstep < 4)
                {
                    continue;
                }
                double drops[160];
                if (nstep > 159)
                {
                    nstep = 159;
                }
                double max_drop = 0.0;
                for (int s = 0; s <= nstep; s++)
                {
                    double r  = rlo + (double) s * step;
                    float  vi = pyrwfs_sample_bilinear(im, nx, ny, (float) (xc + (r - 0.5) * ct),
                                                       (float) (yc + (r - 0.5) * st));
                    float  vo = pyrwfs_sample_bilinear(im, nx, ny, (float) (xc + (r + 1.0) * ct),
                                                       (float) (yc + (r + 1.0) * st));
                    /* Positive drop = bright inside, dark outside */
                    double drop = (double) (vi - vo);
                    drops[s]    = drop;
                    if (drop > max_drop)
                    {
                        max_drop = drop;
                    }
                }
                if (max_drop <= 0.12 * vmed)
                {
                    continue;
                }

                /* Walk INWARD from rhi and pick the OUTERMOST local peak.
                 * Use 0.22 on coarse iter 0 (captures faint outer rim vs bright inner cusp),
                 * then 0.40 on refinement passes (rejects weak outer Airy sidelobes). */
                double frac_thr  = (iter == 0) ? 0.22 : 0.40;
                int    best_s    = -1;
                double best_drop = 0.0;
                for (int s = nstep - 1; s >= 1; s--)
                {
                    if (drops[s] >= frac_thr * max_drop && drops[s] >= drops[s - 1] &&
                        drops[s] >= drops[s + 1])
                    {
                        best_s    = s;
                        best_drop = drops[s];
                        break;
                    }
                }
                if (best_s < 0)
                {
                    continue;
                }

                double best_r = rlo + (double) best_s * step;
                /* Parabolic refinement along r */
                {
                    double dm  = drops[best_s - 1];
                    double d0  = drops[best_s];
                    double dp  = drops[best_s + 1];
                    double den = dm - 2.0 * d0 + dp;
                    if (den < -1e-12)
                    {
                        double off = 0.5 * (dm - dp) / den;
                        if (off > 0.5)
                        {
                            off = 0.5;
                        }
                        else if (off < -0.5)
                        {
                            off = -0.5;
                        }
                        best_r += off * step;
                    }
                }
                px[npts] = xc + best_r * ct;
                py[npts] = yc + best_r * st;
                pw[npts] = (best_drop < vmed) ? best_drop : vmed;
                npts++;
            }

            if (npts >= 8)
            {
                /* 2-step IRLS Kasa circle fit: x^2 + y^2 = 2*xc*x + 2*yc*y + c */
                double fx = xc;
                double fy = yc;
                double fr = rout;
                for (int rf = 0; rf < 2; rf++)
                {
                    double A[3][3] = { { 0 } };
                    double b[3]    = { 0 };
                    int    nkeep   = 0;
                    for (int i = 0; i < npts; i++)
                    {
                        if (rf == 1 && fabs(hypot(px[i] - fx, py[i] - fy) - fr) > 1.5)
                        {
                            continue;
                        }
                        double w      = pw[i];
                        double rhs    = px[i] * px[i] + py[i] * py[i];
                        double row[3] = { 2.0 * px[i], 2.0 * py[i], 1.0 };
                        for (int a = 0; a < 3; a++)
                        {
                            b[a] += w * row[a] * rhs;
                            for (int c = 0; c < 3; c++)
                            {
                                A[a][c] += w * row[a] * row[c];
                            }
                        }
                        nkeep++;
                    }
                    double sol[3];
                    if (nkeep >= 6 && pyrwfs_solve_3x3(A, b, sol) == 0)
                    {
                        double r2 = sol[2] + sol[0] * sol[0] + sol[1] * sol[1];
                        if (r2 > 4.0)
                        {
                            fx = sol[0];
                            fy = sol[1];
                            fr = sqrt(r2);
                        }
                    }
                }
                xc   = fx;
                yc   = fy;
                rout = fr;
            }
        }

        /* Estimate central obscuration Rin inside < 0.55*rout around refined (xc, yc) */
        double int_sum = 0.0;
        size_t int_cnt = 0;
        for (uint32_t y = y0; y < y1; y++)
        {
            const float *row = im + (size_t) y * nx;
            for (uint32_t x = x0; x < x1; x++)
            {
                double r = hypot((double) x - xc, (double) y - yc);
                if (r > 0.55 * rout && r < 0.85 * rout)
                {
                    int_sum += (double) row[x] - bg;
                    int_cnt++;
                }
            }
        }
        double ring_lvl = (int_cnt > 0u) ? (int_sum / (double) int_cnt) : vmed;
        size_t hole_cnt = 0;
        for (uint32_t y = y0; y < y1; y++)
        {
            const float *row = im + (size_t) y * nx;
            for (uint32_t x = x0; x < x1; x++)
            {
                double r = hypot((double) x - xc, (double) y - yc);
                if (r < 0.55 * rout && ((double) row[x] - bg) < 0.35 * ring_lvl)
                {
                    hole_cnt++;
                }
            }
        }
        double rin = (hole_cnt >= 4u) ? sqrt((double) hole_cnt / 3.1415926535897932) : 0.0;

        out->xc[q]   = (float) xc;
        out->yc[q]   = (float) yc;
        out->rout[q] = (float) rout;
        out->rin[q]  = (float) rin;
        out->corr[q] = 1.0f;
    }

    /* 4-pupil symmetry consensus guard: all 4 pyramid pupils share the same aperture radius.
     * If a single quadrant locked onto an inner diffraction cusp instead of the outer rim,
     * replace it with the mirror-symmetric estimate from the 3 consistent quadrants. */
    float rs[PYRWFS_NPUP];
    for (int q = 0; q < PYRWFS_NPUP; q++)
    {
        rs[q] = out->rout[q];
    }
    for (int a = 0; a < PYRWFS_NPUP; a++)
    {
        for (int b = a + 1; b < PYRWFS_NPUP; b++)
        {
            if (rs[b] < rs[a])
            {
                float t = rs[a];
                rs[a]   = rs[b];
                rs[b]   = t;
            }
        }
    }
    /* Upper-median radius favors the true outer rim over a shrunken inner-cusp outlier */
    float r_ref = 0.5f * (rs[1] + rs[2]);
    if (rs[3] - rs[1] < 0.08f * rs[3] && rs[1] - rs[0] > 0.12f * rs[3])
    {
        r_ref = rs[2];
    }
    for (int q = 0; q < PYRWFS_NPUP; q++)
    {
        if (fabsf(out->rout[q] - r_ref) > 0.12f * r_ref)
        {
            /* Opposite in X: (0<->2, 1<->3); opposite in Y: (0<->1, 2<->3) */
            int q_same_x = q ^ 1;
            int q_same_y = q ^ 2;
            if (fabsf(out->rout[q_same_x] - r_ref) <= 0.12f * r_ref &&
                fabsf(out->rout[q_same_y] - r_ref) <= 0.12f * r_ref)
            {
                out->xc[q]   = out->xc[q_same_x];
                out->yc[q]   = out->yc[q_same_y];
                out->rout[q] = r_ref;
                out->rin[q]  = 0.5f * (out->rin[q_same_x] + out->rin[q_same_y]);
            }
        }
    }

    return 0;
}
