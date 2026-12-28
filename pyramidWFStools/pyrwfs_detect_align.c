// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    pyrwfs_detect_align.c
 * @brief   Spatial soft-Sobel ZNCC pupil-pair alignment and 4-pupil aligned-sum circle fit
 */

#include "pyrwfs_tlm_internal.h"

/* Measure Mode C offset (dx, dy) = 0.25*((c0+c3) - (c1+c2)) via soft-Sobel ZNCC
 * between the two tip-tilt-free, centrosymmetric diagonal-pair sums S03 and S12.
 * When `log_balance != 0` (off-axis / strongly imbalanced pupils), each pupil patch is
 * independently log1p-equalized before summing so a 20:1 brightness ratio cannot break
 * centrosymmetry between opposing pupils. */
int pyrwfs_align_diag_pair_sums_ex(const float  *img_net,
                                   uint32_t      nx,
                                   uint32_t      ny,
                                   double        cx0,
                                   double        cy0,
                                   const double  del_x[4],
                                   const double  del_y[4],
                                   double        sep_min,
                                   int           log_balance,
                                   double       *dx_out,
                                   double       *dy_out)
{
    *dx_out = 0.0;
    *dy_out = 0.0;
    int r_c = (int) ceil(0.49 * sep_min) + 2;
    if (r_c < 4)
    {
        return -1;
    }
    int      W   = 2 * r_c + 1;
    size_t   nw2 = (size_t) W * (size_t) W;
    uint32_t P   = pyrwfs_next_pow2((uint32_t) (2 * W));
    size_t   np2 = (size_t) P * (size_t) P;

    float  *s03  = (float *) calloc(nw2, sizeof(float));
    float  *s12  = (float *) calloc(nw2, sizeof(float));
    float  *e03  = (float *) calloc(nw2, sizeof(float));
    float  *e12  = (float *) calloc(nw2, sizeof(float));
    float  *pq   = log_balance ? (float *) calloc(nw2, sizeof(float)) : NULL;
    double *posv = log_balance ? (double *) malloc(nw2 * sizeof(double)) : NULL;
    double *ar   = (double *) calloc(np2, sizeof(double));
    double *ai   = (double *) calloc(np2, sizeof(double));
    double *br   = (double *) calloc(np2, sizeof(double));
    double *bi   = (double *) calloc(np2, sizeof(double));
    double *tr   = (double *) malloc((size_t) P * sizeof(double));
    double *ti   = (double *) malloc((size_t) P * sizeof(double));

    if (!s03 || !s12 || !e03 || !e12 || !ar || !ai || !br || !bi || !tr || !ti ||
        (log_balance && (!pq || !posv)))
    {
        free(s03);
        free(s12);
        free(e03);
        free(e12);
        free(pq);
        free(posv);
        free(ar);
        free(ai);
        free(br);
        free(bi);
        free(tr);
        free(ti);
        return -1;
    }

    if (log_balance)
    {
        for (int q = 0; q < PYRWFS_NPUP; q++)
        {
            memset(pq, 0, nw2 * sizeof(float));
            size_t npos = 0u;
            for (int j = 0; j < W; j++)
            {
                double v = (double) (j - r_c);
                for (int i = 0; i < W; i++)
                {
                    double u  = (double) (i - r_c);
                    double xq = cx0 + del_x[q] + u;
                    double yq = cy0 + del_y[q] + v;
                    if (xq < 0.0 || xq > (double) (nx - 1u) || yq < 0.0 ||
                        yq > (double) (ny - 1u))
                    {
                        continue;
                    }
                    int vor_ok = 1;
                    for (int r = 0; r < PYRWFS_NPUP; r++)
                    {
                        if (r == q)
                        {
                            continue;
                        }
                        double drx = del_x[r] - del_x[q];
                        double dry = del_y[r] - del_y[q];
                        if (u * drx + v * dry > 0.5 * (drx * drx + dry * dry) - 0.5)
                        {
                            vor_ok = 0;
                            break;
                        }
                    }
                    if (!vor_ok)
                    {
                        continue;
                    }
                    float val = pyrwfs_sample_bilinear(img_net, nx, ny, (float) xq, (float) yq);
                    if (val > 0.0f)
                    {
                        pq[(size_t) j * (size_t) W + (size_t) i] = val;
                        posv[npos++]                             = (double) val;
                    }
                }
            }
            double p50 = (npos > 0u) ? pyrwfs_percentile_double(posv, npos, 0.50) : 1.0;
            double slg = 0.25 * p50;
            if (slg < 1e-6)
            {
                slg = 1e-6;
            }
            double inv_slg = 1.0 / slg;
            float *dst     = (q == 0 || q == 3) ? s03 : s12;
            for (size_t idx = 0; idx < nw2; idx++)
            {
                if (pq[idx] > 0.0f)
                {
                    dst[idx] += (float) log1p((double) pq[idx] * inv_slg);
                }
            }
        }
        free(pq);
        free(posv);
        pq   = NULL;
        posv = NULL;
    }
    else
    {
        for (int j = 0; j < W; j++)
        {
            double v = (double) (j - r_c);
            for (int i = 0; i < W; i++)
            {
                double u   = (double) (i - r_c);
                size_t idx = (size_t) j * (size_t) W + (size_t) i;
                for (int q = 0; q < PYRWFS_NPUP; q++)
                {
                    double xq = cx0 + del_x[q] + u;
                    double yq = cy0 + del_y[q] + v;
                    if (xq < 0.0 || xq > (double) (nx - 1u) || yq < 0.0 ||
                        yq > (double) (ny - 1u))
                    {
                        continue;
                    }
                    int vor_ok = 1;
                    for (int r = 0; r < PYRWFS_NPUP; r++)
                    {
                        if (r == q)
                        {
                            continue;
                        }
                        double drx = del_x[r] - del_x[q];
                        double dry = del_y[r] - del_y[q];
                        if (u * drx + v * dry > 0.5 * (drx * drx + dry * dry) - 0.5)
                        {
                            vor_ok = 0;
                            break;
                        }
                    }
                    if (!vor_ok)
                    {
                        continue;
                    }
                    float val = pyrwfs_sample_bilinear(img_net, nx, ny, (float) xq, (float) yq);
                    if (q == 0 || q == 3)
                    {
                        s03[idx] += val;
                    }
                    else
                    {
                        s12[idx] += val;
                    }
                }
            }
        }
    }

    /* Soft-Sobel edge magnitude of each symmetric diagonal sum */
    double gsum0 = 0.0, gsum1 = 0.0;
    size_t gcnt0 = 0u, gcnt1 = 0u;
    for (int j = 1; j < W - 1; j++)
    {
        for (int i = 1; i < W - 1; i++)
        {
            size_t idx = (size_t) j * (size_t) W + (size_t) i;
            float  gx0 = (s03[idx - (size_t) W + 1u] + 2.0f * s03[idx + 1u] +
                          s03[idx + (size_t) W + 1u]) -
                         (s03[idx - (size_t) W - 1u] + 2.0f * s03[idx - 1u] +
                          s03[idx + (size_t) W - 1u]);
            float  gy0 = (s03[idx + (size_t) W - 1u] + 2.0f * s03[idx + (size_t) W] +
                          s03[idx + (size_t) W + 1u]) -
                         (s03[idx - (size_t) W - 1u] + 2.0f * s03[idx - (size_t) W] +
                          s03[idx - (size_t) W + 1u]);
            float  g0  = hypotf(gx0, gy0);
            e03[idx]   = g0;
            if (g0 > 0.0f)
            {
                gsum0 += (double) g0;
                gcnt0++;
            }

            float gx1 = (s12[idx - (size_t) W + 1u] + 2.0f * s12[idx + 1u] +
                         s12[idx + (size_t) W + 1u]) -
                        (s12[idx - (size_t) W - 1u] + 2.0f * s12[idx - 1u] +
                         s12[idx + (size_t) W - 1u]);
            float gy1 = (s12[idx + (size_t) W - 1u] + 2.0f * s12[idx + (size_t) W] +
                         s12[idx + (size_t) W + 1u]) -
                        (s12[idx - (size_t) W - 1u] + 2.0f * s12[idx - (size_t) W] +
                         s12[idx - (size_t) W + 1u]);
            float g1  = hypotf(gx1, gy1);
            e12[idx]  = g1;
            if (g1 > 0.0f)
            {
                gsum1 += (double) g1;
                gcnt1++;
            }
        }
    }
    float sc0 = (gcnt0 > 0u) ? (float) (gsum0 / (double) gcnt0) : 1.0f;
    float sc1 = (gcnt1 > 0u) ? (float) (gsum1 / (double) gcnt1) : 1.0f;
    if (sc0 < 1e-12f)
    {
        sc0 = 1.0f;
    }
    if (sc1 < 1e-12f)
    {
        sc1 = 1.0f;
    }

    double rlim2 = (0.48 * sep_min) * (0.48 * sep_min);
    double m0 = 0.0, m1 = 0.0;
    size_t mc = 0u;
    for (int j = 0; j < W; j++)
    {
        double v = (double) (j - r_c);
        for (int i = 0; i < W; i++)
        {
            double u   = (double) (i - r_c);
            size_t idx = (size_t) j * (size_t) W + (size_t) i;
            e03[idx]   = e03[idx] / (e03[idx] + sc0);
            e12[idx]   = e12[idx] / (e12[idx] + sc1);
            if (u * u + v * v <= rlim2)
            {
                m0 += (double) e03[idx];
                m1 += (double) e12[idx];
                mc++;
            }
        }
    }
    if (mc < 16u)
    {
        free(s03);
        free(s12);
        free(e03);
        free(e12);
        free(ar);
        free(ai);
        free(br);
        free(bi);
        free(tr);
        free(ti);
        return -1;
    }
    m0 /= (double) mc;
    m1 /= (double) mc;

    double e0_n2 = 0.0, e1_n2 = 0.0;
    for (int j = 0; j < W; j++)
    {
        double v = (double) (j - r_c);
        for (int i = 0; i < W; i++)
        {
            double u = (double) (i - r_c);
            if (u * u + v * v <= rlim2)
            {
                size_t src = (size_t) j * (size_t) W + (size_t) i;
                size_t dst = (size_t) j * (size_t) P + (size_t) i;
                double a   = (double) e03[src] - m0;
                double b   = (double) e12[src] - m1;
                ar[dst]    = a;
                br[dst]    = b;
                e0_n2 += a * a;
                e1_n2 += b * b;
            }
        }
    }
    double norm_den = sqrt(e0_n2 * e1_n2);
    if (norm_den < 1e-12)
    {
        free(s03);
        free(s12);
        free(e03);
        free(e12);
        free(ar);
        free(ai);
        free(br);
        free(bi);
        free(tr);
        free(ti);
        return -1;
    }

    pyrwfs_fft2d(ar, ai, P, P, 0, tr, ti);
    pyrwfs_fft2d(br, bi, P, P, 0, tr, ti);
    for (size_t i = 0; i < np2; i++)
    {
        /* conj(A) * B */
        double re = ar[i] * br[i] + ai[i] * bi[i];
        double im = ar[i] * bi[i] - ai[i] * br[i];
        ar[i]     = re;
        ai[i]     = im;
    }
    pyrwfs_fft2d(ar, ai, P, P, 1, tr, ti);

    int mlim = 8;
    if (mlim > (int) (P / 2u) - 2)
    {
        mlim = (int) (P / 2u) - 2;
    }
    int    best_dx = 0;
    int    best_dy = 0;
    double best_v  = -1e30;
    for (int dy = -mlim; dy <= mlim; dy++)
    {
        uint32_t ky = (dy >= 0) ? (uint32_t) dy : (P + (uint32_t) dy);
        for (int dx = -mlim; dx <= mlim; dx++)
        {
            uint32_t kx = (dx >= 0) ? (uint32_t) dx : (P + (uint32_t) dx);
            double   v  = ar[(size_t) ky * P + kx];
            if (v > best_v)
            {
                best_v  = v;
                best_dx = dx;
                best_dy = dy;
            }
        }
    }

    double sub_x = 0.0;
    double sub_y = 0.0;
    if (best_dx > -mlim && best_dx < mlim)
    {
        uint32_t ky  = (best_dy >= 0) ? (uint32_t) best_dy : (P + (uint32_t) best_dy);
        uint32_t kxm =
            (best_dx - 1 >= 0) ? (uint32_t) (best_dx - 1) : (P + (uint32_t) (best_dx - 1));
        uint32_t kx0 = (best_dx >= 0) ? (uint32_t) best_dx : (P + (uint32_t) best_dx);
        uint32_t kxp =
            (best_dx + 1 >= 0) ? (uint32_t) (best_dx + 1) : (P + (uint32_t) (best_dx + 1));
        double   cm  = ar[(size_t) ky * P + kxm];
        double   c0  = ar[(size_t) ky * P + kx0];
        double   cp  = ar[(size_t) ky * P + kxp];
        double   den = cm - 2.0 * c0 + cp;
        if (den < -1e-12)
        {
            sub_x = 0.5 * (cm - cp) / den;
            if (sub_x > 0.5)
            {
                sub_x = 0.5;
            }
            else if (sub_x < -0.5)
            {
                sub_x = -0.5;
            }
        }
    }
    if (best_dy > -mlim && best_dy < mlim)
    {
        uint32_t kx  = (best_dx >= 0) ? (uint32_t) best_dx : (P + (uint32_t) best_dx);
        uint32_t kym =
            (best_dy - 1 >= 0) ? (uint32_t) (best_dy - 1) : (P + (uint32_t) (best_dy - 1));
        uint32_t ky0 = (best_dy >= 0) ? (uint32_t) best_dy : (P + (uint32_t) best_dy);
        uint32_t kyp =
            (best_dy + 1 >= 0) ? (uint32_t) (best_dy + 1) : (P + (uint32_t) (best_dy + 1));
        double   cm  = ar[(size_t) kym * P + kx];
        double   c0  = ar[(size_t) ky0 * P + kx];
        double   cp  = ar[(size_t) kyp * P + kx];
        double   den = cm - 2.0 * c0 + cp;
        if (den < -1e-12)
        {
            sub_y = 0.5 * (cm - cp) / den;
            if (sub_y > 0.5)
            {
                sub_y = 0.5;
            }
            else if (sub_y < -0.5)
            {
                sub_y = -0.5;
            }
        }
    }

    double zncc = best_v / norm_den;
    int    ok   = (zncc > 0.20) ? 0 : -1;
    if (ok == 0)
    {
        double dx_e = -0.5 * ((double) best_dx + sub_x);
        double dy_e = -0.5 * ((double) best_dy + sub_y);
        if (dx_e > 5.0)
        {
            dx_e = 5.0;
        }
        else if (dx_e < -5.0)
        {
            dx_e = -5.0;
        }
        if (dy_e > 5.0)
        {
            dy_e = 5.0;
        }
        else if (dy_e < -5.0)
        {
            dy_e = -5.0;
        }
        *dx_out = dx_e;
        *dy_out = dy_e;
    }

    free(s03);
    free(s12);
    free(e03);
    free(e12);
    free(ar);
    free(ai);
    free(br);
    free(bi);
    free(tr);
    free(ti);
    return ok;
}

/* Measure relative shift (du, dv) of pupil qB with respect to pupil qA directly from
 * a background-subtracted mean image via log-compressed soft-Sobel ZNCC over Voronoi-clean
 * patches. Log compression equalizes rim/obscuration/spider contrast across large flux
 * imbalances (e.g. an open-loop / off-axis PyWFS where 1-2 pupils carry most of the flux). */
int pyrwfs_align_pupil_pair_zncc(const float *img_net,
                                 uint32_t     nx,
                                 uint32_t     ny,
                                 const int    c0x[4],
                                 const int    c0y[4],
                                 int          qA,
                                 int          qB,
                                 double       sep_min,
                                 double      *du_out,
                                 double      *dv_out)
{
    *du_out = 0.0;
    *dv_out = 0.0;
    int r_c = (int) ceil(0.49 * sep_min) + 2;
    if (r_c < 4)
    {
        return -1;
    }
    int      W   = 2 * r_c + 1;
    size_t   nw2 = (size_t) W * (size_t) W;
    uint32_t P   = pyrwfs_next_pow2((uint32_t) (2 * W));
    size_t   np2 = (size_t) P * (size_t) P;

    float  *pA   = (float *) calloc(nw2, sizeof(float));
    float  *pB   = (float *) calloc(nw2, sizeof(float));
    float  *eA   = (float *) calloc(nw2, sizeof(float));
    float  *eB   = (float *) calloc(nw2, sizeof(float));
    double *posv = (double *) malloc(nw2 * sizeof(double));
    double *ar   = (double *) calloc(np2, sizeof(double));
    double *ai   = (double *) calloc(np2, sizeof(double));
    double *br   = (double *) calloc(np2, sizeof(double));
    double *bi   = (double *) calloc(np2, sizeof(double));
    double *tr   = (double *) malloc((size_t) P * sizeof(double));
    double *ti   = (double *) malloc((size_t) P * sizeof(double));

    if (!pA || !pB || !eA || !eB || !posv || !ar || !ai || !br || !bi || !tr || !ti)
    {
        free(pA);
        free(pB);
        free(eA);
        free(eB);
        free(posv);
        free(ar);
        free(ai);
        free(br);
        free(bi);
        free(tr);
        free(ti);
        return -1;
    }

    int    qs[2]  = { qA, qB };
    float *pbs[2] = { pA, pB };
    float *ebs[2] = { eA, eB };

    for (int side = 0; side < 2; side++)
    {
        int    q    = qs[side];
        float *pb   = pbs[side];
        float *eb   = ebs[side];
        size_t npos = 0u;
        for (int j = 0; j < W; j++)
        {
            double v = (double) (j - r_c);
            for (int i = 0; i < W; i++)
            {
                double u  = (double) (i - r_c);
                double xq = (double) c0x[q] + u;
                double yq = (double) c0y[q] + v;
                if (xq < 0.0 || xq > (double) (nx - 1u) || yq < 0.0 || yq > (double) (ny - 1u))
                {
                    continue;
                }
                int vor_ok = 1;
                for (int r = 0; r < PYRWFS_NPUP; r++)
                {
                    if (r == q)
                    {
                        continue;
                    }
                    double drx = (double) (c0x[r] - c0x[q]);
                    double dry = (double) (c0y[r] - c0y[q]);
                    if (u * drx + v * dry > 0.5 * (drx * drx + dry * dry) - 0.5)
                    {
                        vor_ok = 0;
                        break;
                    }
                }
                if (!vor_ok)
                {
                    continue;
                }
                float val = pyrwfs_sample_bilinear(img_net, nx, ny, (float) xq, (float) yq);
                if (val > 0.0f)
                {
                    pb[(size_t) j * (size_t) W + (size_t) i] = val;
                    posv[npos++]                             = (double) val;
                }
            }
        }
        double p50 = (npos > 0u) ? pyrwfs_percentile_double(posv, npos, 0.50) : 1.0;
        double slg = 0.25 * p50;
        if (slg < 1e-6)
        {
            slg = 1e-6;
        }
        double inv_slg = 1.0 / slg;
        for (size_t idx = 0; idx < nw2; idx++)
        {
            pb[idx] = (pb[idx] > 0.0f) ? (float) log1p((double) pb[idx] * inv_slg) : 0.0f;
        }
        double gsum = 0.0;
        size_t gcnt = 0u;
        for (int j = 1; j < W - 1; j++)
        {
            for (int i = 1; i < W - 1; i++)
            {
                size_t idx = (size_t) j * (size_t) W + (size_t) i;
                float  gx  = (pb[idx - (size_t) W + 1u] + 2.0f * pb[idx + 1u] +
                              pb[idx + (size_t) W + 1u]) -
                             (pb[idx - (size_t) W - 1u] + 2.0f * pb[idx - 1u] +
                              pb[idx + (size_t) W - 1u]);
                float  gy  = (pb[idx + (size_t) W - 1u] + 2.0f * pb[idx + (size_t) W] +
                              pb[idx + (size_t) W + 1u]) -
                             (pb[idx - (size_t) W - 1u] + 2.0f * pb[idx - (size_t) W] +
                              pb[idx - (size_t) W + 1u]);
                float  g   = hypotf(gx, gy);
                eb[idx]    = g;
                if (g > 0.0f)
                {
                    gsum += (double) g;
                    gcnt++;
                }
            }
        }
        float sc = (gcnt > 0u) ? (float) (gsum / (double) gcnt) : 1.0f;
        if (sc < 1e-12f)
        {
            sc = 1.0f;
        }
        for (size_t idx = 0; idx < nw2; idx++)
        {
            eb[idx] = eb[idx] / (eb[idx] + sc);
        }
    }

    double rlim2 = (0.48 * sep_min) * (0.48 * sep_min);
    double m0 = 0.0, m1 = 0.0;
    size_t mc = 0u;
    for (int j = 0; j < W; j++)
    {
        double v = (double) (j - r_c);
        for (int i = 0; i < W; i++)
        {
            double u = (double) (i - r_c);
            if (u * u + v * v <= rlim2)
            {
                size_t idx = (size_t) j * (size_t) W + (size_t) i;
                m0 += (double) eA[idx];
                m1 += (double) eB[idx];
                mc++;
            }
        }
    }
    if (mc < 16u)
    {
        free(pA);
        free(pB);
        free(eA);
        free(eB);
        free(posv);
        free(ar);
        free(ai);
        free(br);
        free(bi);
        free(tr);
        free(ti);
        return -1;
    }
    m0 /= (double) mc;
    m1 /= (double) mc;

    double e0_n2 = 0.0, e1_n2 = 0.0;
    for (int j = 0; j < W; j++)
    {
        double v = (double) (j - r_c);
        for (int i = 0; i < W; i++)
        {
            double u = (double) (i - r_c);
            if (u * u + v * v <= rlim2)
            {
                size_t src = (size_t) j * (size_t) W + (size_t) i;
                size_t dst = (size_t) j * (size_t) P + (size_t) i;
                double a   = (double) eA[src] - m0;
                double b   = (double) eB[src] - m1;
                ar[dst]    = a;
                br[dst]    = b;
                e0_n2 += a * a;
                e1_n2 += b * b;
            }
        }
    }
    double norm_den = sqrt(e0_n2 * e1_n2);
    if (norm_den < 1e-12)
    {
        free(pA);
        free(pB);
        free(eA);
        free(eB);
        free(posv);
        free(ar);
        free(ai);
        free(br);
        free(bi);
        free(tr);
        free(ti);
        return -1;
    }

    pyrwfs_fft2d(ar, ai, P, P, 0, tr, ti);
    pyrwfs_fft2d(br, bi, P, P, 0, tr, ti);
    for (size_t i = 0; i < np2; i++)
    {
        double re = ar[i] * br[i] + ai[i] * bi[i];
        double im = ar[i] * bi[i] - ai[i] * br[i];
        ar[i]     = re;
        ai[i]     = im;
    }
    pyrwfs_fft2d(ar, ai, P, P, 1, tr, ti);

    int mlim = 8;
    if (mlim > (int) (P / 2u) - 2)
    {
        mlim = (int) (P / 2u) - 2;
    }
    int    best_dx = 0;
    int    best_dy = 0;
    double best_v  = -1e30;
    for (int dy = -mlim; dy <= mlim; dy++)
    {
        uint32_t ky = (dy >= 0) ? (uint32_t) dy : (P + (uint32_t) dy);
        for (int dx = -mlim; dx <= mlim; dx++)
        {
            uint32_t kx = (dx >= 0) ? (uint32_t) dx : (P + (uint32_t) dx);
            double   v  = ar[(size_t) ky * P + kx];
            if (v > best_v)
            {
                best_v  = v;
                best_dx = dx;
                best_dy = dy;
            }
        }
    }

    double sub_x = 0.0;
    double sub_y = 0.0;
    if (best_dx > -mlim && best_dx < mlim)
    {
        uint32_t ky  = (best_dy >= 0) ? (uint32_t) best_dy : (P + (uint32_t) best_dy);
        uint32_t kxm =
            (best_dx - 1 >= 0) ? (uint32_t) (best_dx - 1) : (P + (uint32_t) (best_dx - 1));
        uint32_t kx0 = (best_dx >= 0) ? (uint32_t) best_dx : (P + (uint32_t) best_dx);
        uint32_t kxp =
            (best_dx + 1 >= 0) ? (uint32_t) (best_dx + 1) : (P + (uint32_t) (best_dx + 1));
        double   cm  = ar[(size_t) ky * P + kxm];
        double   c0  = ar[(size_t) ky * P + kx0];
        double   cp  = ar[(size_t) ky * P + kxp];
        double   den = cm - 2.0 * c0 + cp;
        if (den < -1e-12)
        {
            sub_x = 0.5 * (cm - cp) / den;
            if (sub_x > 0.5)
            {
                sub_x = 0.5;
            }
            else if (sub_x < -0.5)
            {
                sub_x = -0.5;
            }
        }
    }
    if (best_dy > -mlim && best_dy < mlim)
    {
        uint32_t kx  = (best_dx >= 0) ? (uint32_t) best_dx : (P + (uint32_t) best_dx);
        uint32_t kym =
            (best_dy - 1 >= 0) ? (uint32_t) (best_dy - 1) : (P + (uint32_t) (best_dy - 1));
        uint32_t ky0 = (best_dy >= 0) ? (uint32_t) best_dy : (P + (uint32_t) best_dy);
        uint32_t kyp =
            (best_dy + 1 >= 0) ? (uint32_t) (best_dy + 1) : (P + (uint32_t) (best_dy + 1));
        double   cm  = ar[(size_t) kym * P + kx];
        double   c0  = ar[(size_t) ky0 * P + kx];
        double   cp  = ar[(size_t) kyp * P + kx];
        double   den = cm - 2.0 * c0 + cp;
        if (den < -1e-12)
        {
            sub_y = 0.5 * (cm - cp) / den;
            if (sub_y > 0.5)
            {
                sub_y = 0.5;
            }
            else if (sub_y < -0.5)
            {
                sub_y = -0.5;
            }
        }
    }

    double zncc = best_v / norm_den;
    int    ok   = (zncc > 0.20) ? 0 : -1;
    if (ok == 0)
    {
        double du_e = (double) best_dx + sub_x;
        double dv_e = (double) best_dy + sub_y;
        if (du_e > 6.0)
        {
            du_e = 6.0;
        }
        else if (du_e < -6.0)
        {
            du_e = -6.0;
        }
        if (dv_e > 6.0)
        {
            dv_e = 6.0;
        }
        else if (dv_e < -6.0)
        {
            dv_e = -6.0;
        }
        *du_out = du_e;
        *dv_out = dv_e;
    }

    free(pA);
    free(pB);
    free(eA);
    free(eB);
    free(posv);
    free(ar);
    free(ai);
    free(br);
    free(bi);
    free(tr);
    free(ti);
    return ok;
}

/* Fit global center (cx, cy) and outer/inner radii (rout, rin) on the Voronoi-clean
 * 4-pupil aligned sum of a background-subtracted image (4-fold symmetric, TT-invariant). */
int pyrwfs_fit_aligned_sum_circle(const float  *img_net,
                                  uint32_t      nx,
                                  uint32_t      ny,
                                  double        cx0,
                                  double        cy0,
                                  const double  del_x[4],
                                  const double  del_y[4],
                                  double        sep_min,
                                  double       *cx_out,
                                  double       *cy_out,
                                  double       *rout_out,
                                  double       *rin_out)
{
    int r_canv = (int) ceil(0.58 * sep_min) + 6;
    if (r_canv < 6)
    {
        return -1;
    }
    int      W       = 2 * r_canv + 1;
    size_t   nw2     = (size_t) W * (size_t) W;
    float   *sm      = (float *) calloc(nw2, sizeof(float));
    uint8_t *sm_cnt  = (uint8_t *) calloc(nw2, sizeof(uint8_t));
    double  *pos_buf = (double *) malloc(nw2 * sizeof(double));
    if (sm == NULL || sm_cnt == NULL || pos_buf == NULL)
    {
        free(sm);
        free(sm_cnt);
        free(pos_buf);
        return -1;
    }

    double cur_cx = cx0;
    double cur_cy = cy0;
    double uc     = 0.0;
    double vc     = 0.0;
    double rc     = 0.40 * sep_min;
    double med_s  = 1.0;

    /* 2 outer passes: rebuild the Voronoi-masked 4-pupil sum around the refined center
     * so tight-margin pupils (R ~ 0.48*sep) have symmetric full-4-pupil clearance on all sides. */
    for (int outer = 0; outer < 2; outer++)
    {
        memset(sm, 0, nw2 * sizeof(float));
        memset(sm_cnt, 0, nw2);

        double  r_disk  = 0.49 * sep_min;
        size_t  npos    = 0u;
        uint8_t cnt_max = 0u;
        for (int j = 0; j < W; j++)
        {
            double v = (double) (j - r_canv);
            for (int i = 0; i < W; i++)
            {
                double u   = (double) (i - r_canv);
                double acc = 0.0;
                int    cnt = 0;
                for (int q = 0; q < PYRWFS_NPUP; q++)
                {
                    double xq = cur_cx + del_x[q] + u;
                    double yq = cur_cy + del_y[q] + v;
                    if (xq < 0.0 || xq > (double) (nx - 1u) || yq < 0.0 ||
                        yq > (double) (ny - 1u))
                    {
                        continue;
                    }
                    int vor_ok = 1;
                    for (int r = 0; r < PYRWFS_NPUP; r++)
                    {
                        if (r == q)
                        {
                            continue;
                        }
                        double drx = del_x[r] - del_x[q];
                        double dry = del_y[r] - del_y[q];
                        if (u * drx + v * dry > 0.5 * (drx * drx + dry * dry) - 0.5)
                        {
                            vor_ok = 0;
                            break;
                        }
                    }
                    if (!vor_ok)
                    {
                        continue;
                    }
                    acc += (double) pyrwfs_sample_bilinear(img_net, nx, ny, (float) xq, (float) yq);
                    cnt++;
                }
                size_t idx  = (size_t) j * (size_t) W + (size_t) i;
                sm_cnt[idx] = (uint8_t) cnt;
                if ((uint8_t) cnt > cnt_max)
                {
                    cnt_max = (uint8_t) cnt;
                }
                float sval = (cnt > 0) ? (float) (acc * (4.0 / (double) cnt)) : 0.0f;
                sm[idx]    = sval;
                if (cnt == PYRWFS_NPUP && u * u + v * v <= r_disk * r_disk && sval > 0.0f)
                {
                    pos_buf[npos++] = (double) sval;
                }
            }
        }
        if (cnt_max == 0u)
        {
            free(sm);
            free(sm_cnt);
            free(pos_buf);
            return -1;
        }
        if (npos == 0u)
        {
            for (int j = 0; j < W; j++)
            {
                double v = (double) (j - r_canv);
                for (int i = 0; i < W; i++)
                {
                    double u   = (double) (i - r_canv);
                    size_t idx = (size_t) j * (size_t) W + (size_t) i;
                    if (sm_cnt[idx] > 0u && u * u + v * v <= r_disk * r_disk && sm[idx] > 0.0f)
                    {
                        pos_buf[npos++] = (double) sm[idx];
                    }
                }
            }
        }

        med_s = 1.0;
        if (npos > 0u)
        {
            double p30 = pyrwfs_percentile_double(pos_buf, npos, 0.30);
            size_t n2  = 0u;
            for (size_t k = 0; k < npos; k++)
            {
                if (pos_buf[k] > p30)
                {
                    pos_buf[n2++] = pos_buf[k];
                }
            }
            med_s = (n2 > 0u) ? pyrwfs_percentile_double(pos_buf, n2, 0.50)
                              : pyrwfs_percentile_double(pos_buf, npos, 0.50);
            if (med_s < 1e-9)
            {
                med_s = 1.0;
            }
        }

        if (outer == 0)
        {
            /* Coarse center and radius from binary footprint inside r <= 0.49*sep_min */
            double su  = 0.0;
            double sv  = 0.0;
            size_t nbw = 0u;
            for (int j = 0; j < W; j++)
            {
                double v = (double) (j - r_canv);
                for (int i = 0; i < W; i++)
                {
                    double u   = (double) (i - r_canv);
                    size_t idx = (size_t) j * (size_t) W + (size_t) i;
                    if (sm_cnt[idx] > 0u && u * u + v * v <= r_disk * r_disk &&
                        (double) sm[idx] > 0.35 * med_s)
                    {
                        su += u;
                        sv += v;
                        nbw++;
                    }
                }
            }
            uc = (nbw > 0u) ? (su / (double) nbw) : 0.0;
            vc = (nbw > 0u) ? (sv / (double) nbw) : 0.0;
            rc = (nbw >= 9u) ? (sqrt((double) nbw / 3.1415926535897932) * 1.05) : (0.35 * sep_min);
            if (rc < 3.0)
            {
                rc = 3.0;
            }
        }
        else
        {
            uc = 0.0;
            vc = 0.0;
        }

        /* 4-pass 360-deg radial-cliff 2-step IRLS Kasa circle fit.
         * Stay strictly inside the uniform sm_cnt == cnt_max domain so Voronoi/sensor
         * zero-cliffs cannot forge false rims when unmodulated outer diffraction halos
         * reach the pupil boundary. Allow r_max_lim up to 0.58*sep_min (still bounded
         * per-ray by sm_cnt == cnt_max) so tight-margin diagonal rays cleanly cross
         * the outer rim slope. */
        double r_max_lim = 0.58 * sep_min;
        for (int iter = 0; iter < 4; iter++)
        {
            double rlo = (iter == 0) ? (0.50 * rc) : (0.80 * rc);
            double rhi = (iter == 0) ? r_max_lim : (1.18 * rc);
            if (rlo < 3.0)
            {
                rlo = 3.0;
            }
            if (rhi > r_max_lim)
            {
                rhi = r_max_lim;
            }
            double px[72], py[72], pw[72];
            int    npts = 0;
            double rm_c = (double) r_canv - 2.0 - hypot(uc, vc);
            double rm   = (rhi < rm_c) ? rhi : rm_c;
            if (rm > rlo + 1.5)
            {
                double step  = 0.5;
                int    nstep = (int) floor((rm - rlo) / step);
                if (nstep > 255)
                {
                    nstep = 255;
                }
                if (nstep >= 4)
                {
                    for (int k = 0; k < 72; k++)
                    {
                        double th = (2.0 * 3.1415926535897932 * (double) k) / 72.0;
                        double ct = cos(th);
                        double st = sin(th);
                        double drops[256];
                        double vals_i[256];
                        int    nval = 0;
                        double md   = 0.0;
                        for (int s = 0; s <= nstep; s++)
                        {
                            double r  = rlo + (double) s * step;
                            double xi = uc + (r - 0.50) * ct + (double) r_canv;
                            double yi = vc + (r - 0.50) * st + (double) r_canv;
                            double xo = uc + (r + 0.50) * ct + (double) r_canv;
                            double yo = vc + (r + 0.50) * st + (double) r_canv;
                            int    i0 = (int) floor(xi);
                            int    j0 = (int) floor(yi);
                            int    o0 = (int) floor(xo);
                            int    p0 = (int) floor(yo);
                            if (i0 < 0 || i0 + 1 >= W || j0 < 0 || j0 + 1 >= W || o0 < 0 ||
                                o0 + 1 >= W || p0 < 0 || p0 + 1 >= W)
                            {
                                break;
                            }
                            if (sm_cnt[(size_t) j0 * (size_t) W + (size_t) i0] != cnt_max ||
                                sm_cnt[(size_t) j0 * (size_t) W + (size_t) (i0 + 1)] != cnt_max ||
                                sm_cnt[(size_t) (j0 + 1) * (size_t) W + (size_t) i0] != cnt_max ||
                                sm_cnt[(size_t) (j0 + 1) * (size_t) W + (size_t) (i0 + 1)] !=
                                    cnt_max ||
                                sm_cnt[(size_t) p0 * (size_t) W + (size_t) o0] != cnt_max ||
                                sm_cnt[(size_t) p0 * (size_t) W + (size_t) (o0 + 1)] != cnt_max ||
                                sm_cnt[(size_t) (p0 + 1) * (size_t) W + (size_t) o0] != cnt_max ||
                                sm_cnt[(size_t) (p0 + 1) * (size_t) W + (size_t) (o0 + 1)] !=
                                    cnt_max)
                            {
                                break;
                            }
                            float  vi = pyrwfs_sample_bilinear(sm, (uint32_t) W, (uint32_t) W,
                                                               (float) xi, (float) yi);
                            float  vo = pyrwfs_sample_bilinear(sm, (uint32_t) W, (uint32_t) W,
                                                               (float) xo, (float) yo);
                            double d  = (double) (vi - vo);
                            drops[s]  = d;
                            vals_i[s] = (double) vi;
                            nval      = s + 1;
                            if (d > md)
                            {
                                md = d;
                            }
                        }
                        if (nval < 3 || md <= 0.05 * med_s)
                        {
                            continue;
                        }
                        int best_s = -1;
                        for (int s = nval - 2; s >= 1; s--)
                        {
                            if (drops[s] >= 0.45 * md && drops[s] >= drops[s - 1] &&
                                drops[s] >= drops[s + 1])
                            {
                                best_s = s;
                                break;
                            }
                        }
                        if (best_s < 0)
                        {
                            continue;
                        }
                        /* Reject rays that truncated inside the pupil before reaching a brighter
                         * outer diffraction rim (intensity rises higher outside best_s). */
                        double v_outer_max = 0.0;
                        for (int s = best_s + 1; s < nval; s++)
                        {
                            if (vals_i[s] > v_outer_max)
                            {
                                v_outer_max = vals_i[s];
                            }
                        }
                        if (v_outer_max > 1.15 * vals_i[best_s])
                        {
                            continue;
                        }
                        double best_r = rlo + (double) best_s * step;
                        double dm     = drops[best_s - 1];
                        double d0     = drops[best_s];
                        double dp     = drops[best_s + 1];
                        double den    = dm - 2.0 * d0 + dp;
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
                        px[npts] = uc + best_r * ct;
                        py[npts] = vc + best_r * st;
                        pw[npts] = (drops[best_s] < med_s) ? drops[best_s] : med_s;
                        npts++;
                    }
                }
            }
            if (npts >= 8)
            {
                double fx = uc, fy = vc, fr = rc;
                for (int rf = 0; rf < 2; rf++)
                {
                    double A[3][3] = { { 0 } };
                    double b[3]    = { 0 };
                    int    nkeep   = 0;
                    for (int i = 0; i < npts; i++)
                    {
                        if (rf == 1 && fabs(hypot(px[i] - fx, py[i] - fy) - fr) > 1.2)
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
                uc = fx;
                vc = fy;
                rc = fr;
            }
        }

        cur_cx += uc;
        cur_cy += vc;
        if (hypot(uc, vc) < 0.25)
        {
            break;
        }
    }

    /* Central obscuration Rin inside r < 0.52*rc */
    size_t nring = 0u;
    for (int j = 0; j < W; j++)
    {
        double v = (double) (j - r_canv) - vc;
        for (int i = 0; i < W; i++)
        {
            double u   = (double) (i - r_canv) - uc;
            size_t idx = (size_t) j * (size_t) W + (size_t) i;
            double r   = hypot(u, v);
            if (sm_cnt[idx] > 0u && r > 0.55 * rc && r < 0.85 * rc)
            {
                pos_buf[nring++] = (double) sm[idx];
            }
        }
    }
    double ring_lvl = (nring > 0u) ? pyrwfs_percentile_double(pos_buf, nring, 0.50) : med_s;
    size_t nhole    = 0u;
    for (int j = 0; j < W; j++)
    {
        double v = (double) (j - r_canv) - vc;
        for (int i = 0; i < W; i++)
        {
            double u   = (double) (i - r_canv) - uc;
            size_t idx = (size_t) j * (size_t) W + (size_t) i;
            if (sm_cnt[idx] > 0u && hypot(u, v) < 0.52 * rc &&
                (double) sm[idx] < 0.42 * ring_lvl)
            {
                nhole++;
            }
        }
    }
    double rin = (nhole >= 4u) ? sqrt((double) nhole / 3.1415926535897932) : 0.0;

    *cx_out   = cur_cx;
    *cy_out   = cur_cy;
    *rout_out = rc;
    *rin_out  = rin;

    free(sm);
    free(sm_cnt);
    free(pos_buf);
    return 0;
}
