// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    pyrwfs_detect_cube_coarse.c
 * @brief   Coarse 4-pupil basis lattice discovery for 3D pyramid WFS cubes:
 *          Stage 1a temporal-fluctuation autocovariance A(dx, dy) and
 *          Stage 1b multi-generator lattice search & diagonal polish.
 */

#include "pyrwfs_tlm_internal.h"

#ifdef _OPENMP
#    include <omp.h>
#endif

/* ---- Stage 1a: Global temporal-fluctuation autocovariance A(dx, dy) ---- */

double *pyrwfs_cube_compute_temporal_autocov(const float    *dX,
                                             const uint32_t *keep_t,
                                             uint32_t        T_use,
                                             uint32_t        nx,
                                             uint32_t        ny,
                                             int             bin2,
                                             uint32_t        px,
                                             uint32_t        py)
{
    const size_t   nimg   = (size_t) nx * (size_t) ny;
    const uint32_t nxb    = bin2 ? (nx / 2u) : nx;
    const uint32_t nyb    = bin2 ? (ny / 2u) : ny;
    const size_t   np_a   = (size_t) px * (size_t) py;
    const size_t   nt_a   = (size_t) ((px > py) ? px : py);
    const uint32_t npairs = (T_use + 1u) / 2u;

    double *P_acc = (double *) calloc(np_a, sizeof(double));
    double *re_a  = (double *) malloc(np_a * sizeof(double));
    double *im_a  = (double *) malloc(np_a * sizeof(double));
    double *tr_a  = (double *) malloc(nt_a * sizeof(double));
    double *ti_a  = (double *) malloc(nt_a * sizeof(double));
    if (!P_acc || !re_a || !im_a || !tr_a || !ti_a)
    {
        free(P_acc);
        free(re_a);
        free(im_a);
        free(tr_a);
        free(ti_a);
        return NULL;
    }

#ifdef _OPENMP
#    pragma omp parallel
    {
        double *l_re  = (double *) malloc(np_a * sizeof(double));
        double *l_im  = (double *) malloc(np_a * sizeof(double));
        double *l_tr  = (double *) malloc(nt_a * sizeof(double));
        double *l_ti  = (double *) malloc(nt_a * sizeof(double));
        double *l_acc = (double *) calloc(np_a, sizeof(double));
        if (l_re && l_im && l_tr && l_ti && l_acc)
        {
#    pragma omp for schedule(static)
            for (uint32_t pp = 0u; pp < npairs; pp++)
            {
                uint32_t     k0  = 2u * pp;
                uint32_t     k1  = k0 + 1u;
                const float *fr0 = dX + (size_t) keep_t[k0] * nimg;
                const float *fr1 = (k1 < T_use) ? (dX + (size_t) keep_t[k1] * nimg) : NULL;
                memset(l_re, 0, np_a * sizeof(double));
                memset(l_im, 0, np_a * sizeof(double));
                if (bin2)
                {
                    for (uint32_t y = 0u; y < nyb; y++)
                    {
                        const float *r0 = fr0 + (size_t) (2u * y) * nx;
                        const float *r1 = fr0 + (size_t) (2u * y + 1u) * nx;
                        double      *dr = l_re + (size_t) y * px;
                        for (uint32_t x = 0u; x < nxb; x++)
                        {
                            dr[x] = 0.25 * ((double) r0[2u * x] + (double) r0[2u * x + 1u] +
                                            (double) r1[2u * x] + (double) r1[2u * x + 1u]);
                        }
                        if (fr1 != NULL)
                        {
                            const float *q0 = fr1 + (size_t) (2u * y) * nx;
                            const float *q1 = fr1 + (size_t) (2u * y + 1u) * nx;
                            double      *di = l_im + (size_t) y * px;
                            for (uint32_t x = 0u; x < nxb; x++)
                            {
                                di[x] = 0.25 * ((double) q0[2u * x] + (double) q0[2u * x + 1u] +
                                                (double) q1[2u * x] + (double) q1[2u * x + 1u]);
                            }
                        }
                    }
                }
                else
                {
                    for (uint32_t y = 0u; y < nyb; y++)
                    {
                        const float *r0 = fr0 + (size_t) y * nx;
                        double      *dr = l_re + (size_t) y * px;
                        for (uint32_t x = 0u; x < nxb; x++)
                        {
                            dr[x] = (double) r0[x];
                        }
                        if (fr1 != NULL)
                        {
                            const float *q0 = fr1 + (size_t) y * nx;
                            double      *di = l_im + (size_t) y * px;
                            for (uint32_t x = 0u; x < nxb; x++)
                            {
                                di[x] = (double) q0[x];
                            }
                        }
                    }
                }
                pyrwfs_fft2d(l_re, l_im, px, py, 0, l_tr, l_ti);
                for (size_t i = 0; i < np_a; i++)
                {
                    l_acc[i] += l_re[i] * l_re[i] + l_im[i] * l_im[i];
                }
            }
#    pragma omp critical
            {
                for (size_t i = 0; i < np_a; i++)
                {
                    P_acc[i] += l_acc[i];
                }
            }
        }
        free(l_re);
        free(l_im);
        free(l_tr);
        free(l_ti);
        free(l_acc);
    }
#else
    for (uint32_t pp = 0u; pp < npairs; pp++)
    {
        uint32_t     k0  = 2u * pp;
        uint32_t     k1  = k0 + 1u;
        const float *fr0 = dX + (size_t) keep_t[k0] * nimg;
        const float *fr1 = (k1 < T_use) ? (dX + (size_t) keep_t[k1] * nimg) : NULL;
        memset(re_a, 0, np_a * sizeof(double));
        memset(im_a, 0, np_a * sizeof(double));
        if (bin2)
        {
            for (uint32_t y = 0u; y < nyb; y++)
            {
                const float *r0 = fr0 + (size_t) (2u * y) * nx;
                const float *r1 = fr0 + (size_t) (2u * y + 1u) * nx;
                double      *dr = re_a + (size_t) y * px;
                for (uint32_t x = 0u; x < nxb; x++)
                {
                    dr[x] = 0.25 * ((double) r0[2u * x] + (double) r0[2u * x + 1u] +
                                    (double) r1[2u * x] + (double) r1[2u * x + 1u]);
                }
                if (fr1 != NULL)
                {
                    const float *q0 = fr1 + (size_t) (2u * y) * nx;
                    const float *q1 = fr1 + (size_t) (2u * y + 1u) * nx;
                    double      *di = im_a + (size_t) y * px;
                    for (uint32_t x = 0u; x < nxb; x++)
                    {
                        di[x] = 0.25 * ((double) q0[2u * x] + (double) q0[2u * x + 1u] +
                                        (double) q1[2u * x] + (double) q1[2u * x + 1u]);
                    }
                }
            }
        }
        else
        {
            for (uint32_t y = 0u; y < nyb; y++)
            {
                const float *r0 = fr0 + (size_t) y * nx;
                double      *dr = re_a + (size_t) y * px;
                for (uint32_t x = 0u; x < nxb; x++)
                {
                    dr[x] = (double) r0[x];
                }
                if (fr1 != NULL)
                {
                    const float *q0 = fr1 + (size_t) y * nx;
                    double      *di = im_a + (size_t) y * px;
                    for (uint32_t x = 0u; x < nxb; x++)
                    {
                        di[x] = (double) q0[x];
                    }
                }
            }
        }
        pyrwfs_fft2d(re_a, im_a, px, py, 0, tr_a, ti_a);
        for (size_t i = 0; i < np_a; i++)
        {
            P_acc[i] += re_a[i] * re_a[i] + im_a[i] * im_a[i];
        }
    }
#endif

    double inv_tu = 1.0 / (double) T_use;
    for (size_t i = 0; i < np_a; i++)
    {
        re_a[i] = P_acc[i] * inv_tu;
        im_a[i] = 0.0;
    }
    pyrwfs_fft2d(re_a, im_a, px, py, 1, tr_a, ti_a);
    free(P_acc);
    free(im_a);
    free(tr_a);
    free(ti_a);
    return re_a;
}

/* ---- Stage 1b: Multi-generator 4-pupil basis lattice search & diagonal polish ---- */

static void cube_insert_top_min(int    *cx_arr,
                                int    *cy_arr,
                                double *cv_arr,
                                int    *nc,
                                int     cap,
                                int     dx,
                                int     dy,
                                double  v)
{
    int pos = *nc;
    if (pos < cap)
    {
        (*nc)++;
    }
    else if (v >= cv_arr[cap - 1])
    {
        return;
    }
    else
    {
        pos = cap - 1;
    }
    while (pos > 0 && v < cv_arr[pos - 1])
    {
        cx_arr[pos] = cx_arr[pos - 1];
        cy_arr[pos] = cy_arr[pos - 1];
        cv_arr[pos] = cv_arr[pos - 1];
        pos--;
    }
    cx_arr[pos] = dx;
    cy_arr[pos] = dy;
    cv_arr[pos] = v;
}

static void cube_insert_top_max(int    *cx_arr,
                                int    *cy_arr,
                                double *cv_arr,
                                int    *nc,
                                int     cap,
                                int     dx,
                                int     dy,
                                double  v)
{
    int pos = *nc;
    if (pos < cap)
    {
        (*nc)++;
    }
    else if (v <= cv_arr[cap - 1])
    {
        return;
    }
    else
    {
        pos = cap - 1;
    }
    while (pos > 0 && v > cv_arr[pos - 1])
    {
        cx_arr[pos] = cx_arr[pos - 1];
        cy_arr[pos] = cy_arr[pos - 1];
        cv_arr[pos] = cv_arr[pos - 1];
        pos--;
    }
    cx_arr[pos] = dx;
    cy_arr[pos] = dy;
    cv_arr[pos] = v;
}

int pyrwfs_cube_find_coarse_lattice(const double *re_a,
                                    const double *r_edge,
                                    uint32_t      px,
                                    uint32_t      py,
                                    uint32_t      nxb,
                                    uint32_t      nyb,
                                    double        scale_b,
                                    double        p0_out[6])
{
    const int has_re = (r_edge != NULL);

    /* Collect top local negative minima of A in Q1 (d03), Q4 (d12), H (dH), V (dV),
     * plus top local positive maxima of R_edge in H and V. */
    int dx_lo = (int) ceil(0.20 * (double) nxb);
    int dx_hi = (int) floor(0.85 * (double) nxb);
    int dy_lo = (int) ceil(0.20 * (double) nyb);
    int dy_hi = (int) floor(0.85 * (double) nyb);
    int hx_hi = (int) floor(0.75 * (double) nxb);
    int hy_hi = (int) floor(0.75 * (double) nyb);
    if (dx_hi > (int) (px / 2u) - 2)
    {
        dx_hi = (int) (px / 2u) - 2;
    }
    if (dy_hi > (int) (py / 2u) - 2)
    {
        dy_hi = (int) (py / 2u) - 2;
    }
    if (hx_hi > (int) (px / 2u) - 2)
    {
        hx_hi = (int) (px / 2u) - 2;
    }
    if (hy_hi > (int) (py / 2u) - 2)
    {
        hy_hi = (int) (py / 2u) - 2;
    }

    int    c03_x[16], c03_y[16], c12_x[16], c12_y[16];
    double c03_v[16], c12_v[16];
    int    n03 = 0, n12 = 0;
    int    cH_x[12], cH_y[12], cV_x[12], cV_y[12];
    double cH_v[12], cV_v[12];
    int    nH = 0, nV = 0;
    int    eH_x[10], eH_y[10], eV_x[10], eV_y[10];
    double eH_v[10], eV_v[10];
    int    neH   = 0;
    int    neV   = 0;
    double a_s2  = 0.0;
    size_t a_cnt = 0u;

    for (int quad = 0; quad < 2; quad++)
    {
        int y_start = (quad == 0) ? dy_lo : -dy_hi;
        int y_end   = (quad == 0) ? dy_hi : -dy_lo;
        for (int dy = y_start; dy <= y_end; dy++)
        {
            uint32_t ky0 = (dy >= 0) ? (uint32_t) dy : (py + (uint32_t) dy);
            uint32_t kym = (dy - 1 >= 0) ? (uint32_t) (dy - 1) : (py + (uint32_t) (dy - 1));
            uint32_t kyp = (dy + 1 >= 0) ? (uint32_t) (dy + 1) : (py + (uint32_t) (dy + 1));
            for (int dx = dx_lo; dx <= dx_hi; dx++)
            {
                uint32_t kx0 = (uint32_t) dx;
                uint32_t kxm = (uint32_t) (dx - 1);
                uint32_t kxp = (uint32_t) (dx + 1);
                double   v   = re_a[(size_t) ky0 * px + kx0];
                a_s2 += v * v;
                a_cnt++;
                if (v >= 0.0)
                {
                    continue;
                }
                if (v < re_a[(size_t) kym * px + kx0] && v < re_a[(size_t) kyp * px + kx0] &&
                    v < re_a[(size_t) ky0 * px + kxm] && v < re_a[(size_t) ky0 * px + kxp] &&
                    v <= re_a[(size_t) kym * px + kxm] && v <= re_a[(size_t) kym * px + kxp] &&
                    v <= re_a[(size_t) kyp * px + kxm] && v <= re_a[(size_t) kyp * px + kxp])
                {
                    if (quad == 0)
                    {
                        cube_insert_top_min(c03_x, c03_y, c03_v, &n03, 16, dx, dy, v);
                    }
                    else
                    {
                        cube_insert_top_min(c12_x, c12_y, c12_v, &n12, 16, dx, dy, v);
                    }
                }
            }
        }
    }

    /* Cardinal H sector (dx in [dx_lo..hx_hi], |dy| <= 0.45*dx) */
    for (int dx = dx_lo; dx <= hx_hi; dx++)
    {
        int limy = (int) floor(0.45 * (double) dx);
        if (limy > (int) (py / 2u) - 2)
        {
            limy = (int) (py / 2u) - 2;
        }
        uint32_t kx0 = (uint32_t) dx;
        uint32_t kxm = (uint32_t) (dx - 1);
        uint32_t kxp = (uint32_t) (dx + 1);
        for (int dy = -limy; dy <= limy; dy++)
        {
            uint32_t ky0 = (dy >= 0) ? (uint32_t) dy : (py + (uint32_t) dy);
            uint32_t kym = (dy - 1 >= 0) ? (uint32_t) (dy - 1) : (py + (uint32_t) (dy - 1));
            uint32_t kyp = (dy + 1 >= 0) ? (uint32_t) (dy + 1) : (py + (uint32_t) (dy + 1));
            double   va  = re_a[(size_t) ky0 * px + kx0];
            if (va < 0.0 && va < re_a[(size_t) kym * px + kx0] &&
                va < re_a[(size_t) kyp * px + kx0] && va < re_a[(size_t) ky0 * px + kxm] &&
                va < re_a[(size_t) ky0 * px + kxp] && va <= re_a[(size_t) kym * px + kxm] &&
                va <= re_a[(size_t) kym * px + kxp] && va <= re_a[(size_t) kyp * px + kxm] &&
                va <= re_a[(size_t) kyp * px + kxp])
            {
                cube_insert_top_min(cH_x, cH_y, cH_v, &nH, 12, dx, dy, va);
            }
            if (has_re)
            {
                double ve = r_edge[(size_t) ky0 * px + kx0];
                if (ve > 0.0 && ve > r_edge[(size_t) kym * px + kx0] &&
                    ve > r_edge[(size_t) kyp * px + kx0] && ve > r_edge[(size_t) ky0 * px + kxm] &&
                    ve > r_edge[(size_t) ky0 * px + kxp] && ve >= r_edge[(size_t) kym * px + kxm] &&
                    ve >= r_edge[(size_t) kym * px + kxp] && ve >= r_edge[(size_t) kyp * px + kxm] &&
                    ve >= r_edge[(size_t) kyp * px + kxp])
                {
                    cube_insert_top_max(eH_x, eH_y, eH_v, &neH, 10, dx, dy, ve);
                }
            }
        }
    }

    /* Cardinal V sector (dy in [dy_lo..hy_hi], |dx| <= 0.45*dy) */
    for (int dy = dy_lo; dy <= hy_hi; dy++)
    {
        int limx = (int) floor(0.45 * (double) dy);
        if (limx > (int) (px / 2u) - 2)
        {
            limx = (int) (px / 2u) - 2;
        }
        uint32_t ky0 = (uint32_t) dy;
        uint32_t kym = (uint32_t) (dy - 1);
        uint32_t kyp = (uint32_t) (dy + 1);
        for (int dx = -limx; dx <= limx; dx++)
        {
            uint32_t kx0 = (dx >= 0) ? (uint32_t) dx : (px + (uint32_t) dx);
            uint32_t kxm = (dx - 1 >= 0) ? (uint32_t) (dx - 1) : (px + (uint32_t) (dx - 1));
            uint32_t kxp = (dx + 1 >= 0) ? (uint32_t) (dx + 1) : (px + (uint32_t) (dx + 1));
            double   va  = re_a[(size_t) ky0 * px + kx0];
            if (va < 0.0 && va < re_a[(size_t) kym * px + kx0] &&
                va < re_a[(size_t) kyp * px + kx0] && va < re_a[(size_t) ky0 * px + kxm] &&
                va < re_a[(size_t) ky0 * px + kxp] && va <= re_a[(size_t) kym * px + kxm] &&
                va <= re_a[(size_t) kym * px + kxp] && va <= re_a[(size_t) kyp * px + kxm] &&
                va <= re_a[(size_t) kyp * px + kxp])
            {
                cube_insert_top_min(cV_x, cV_y, cV_v, &nV, 12, dx, dy, va);
            }
            if (has_re)
            {
                double ve = r_edge[(size_t) ky0 * px + kx0];
                if (ve > 0.0 && ve > r_edge[(size_t) kym * px + kx0] &&
                    ve > r_edge[(size_t) kyp * px + kx0] && ve > r_edge[(size_t) ky0 * px + kxm] &&
                    ve > r_edge[(size_t) ky0 * px + kxp] && ve >= r_edge[(size_t) kym * px + kxm] &&
                    ve >= r_edge[(size_t) kym * px + kxp] && ve >= r_edge[(size_t) kyp * px + kxm] &&
                    ve >= r_edge[(size_t) kyp * px + kxp])
                {
                    cube_insert_top_max(eV_x, eV_y, eV_v, &neV, 10, dx, dy, ve);
                }
            }
        }
    }

    double a_rms  = (a_cnt > 0u) ? sqrt(a_s2 / (double) a_cnt) : 0.0;
    double e_peak = 0.0;
    if (neH > 0 && eH_v[0] > e_peak)
    {
        e_peak = eH_v[0];
    }
    if (neV > 0 && eV_v[0] > e_peak)
    {
        e_peak = eV_v[0];
    }

    /* Evaluate candidate 4-pupil basis lattices (dH, dV) from temporal diagonals,
     * temporal cardinals, spatial edge cardinals, and mixed diagonal+cardinal pairs. */
    int    best_hx = 0, best_hy = 0, best_vx = 0, best_vy = 0;
    int    found_lat = 0;
    double best_sc   = 1e30;

    /* Gen A: temporal diagonal pairs (d03, d12) */
    for (int i = 0; i < n03; i++)
    {
        for (int j = 0; j < n12; j++)
        {
            int    hx = (int) lround(0.5 * (double) (c03_x[i] + c12_x[j]));
            int    hy = (int) lround(0.5 * (double) (c03_y[i] + c12_y[j]));
            int    vx = (int) lround(0.5 * (double) (c03_x[i] - c12_x[j]));
            int    vy = (int) lround(0.5 * (double) (c03_y[i] - c12_y[j]));
            double sc = pyrwfs_lattice_polish(re_a, r_edge, px, py, nxb, nyb, a_rms, e_peak, &hx,
                                              &hy, &vx, &vy);
            if (sc < best_sc)
            {
                best_sc   = sc;
                best_hx   = hx;
                best_hy   = hy;
                best_vx   = vx;
                best_vy   = vy;
                found_lat = 1;
            }
        }
    }
    /* Gen B: temporal cardinal pairs (dH, dV) */
    for (int i = 0; i < nH; i++)
    {
        for (int j = 0; j < nV; j++)
        {
            int    hx = cH_x[i], hy = cH_y[i], vx = cV_x[j], vy = cV_y[j];
            double sc = pyrwfs_lattice_polish(re_a, r_edge, px, py, nxb, nyb, a_rms, e_peak, &hx,
                                              &hy, &vx, &vy);
            if (sc < best_sc)
            {
                best_sc   = sc;
                best_hx   = hx;
                best_hy   = hy;
                best_vx   = vx;
                best_vy   = vy;
                found_lat = 1;
            }
        }
    }
    /* Gen C: spatial edge cardinal pairs (eH, eV) */
    int neH_use = (neH < 8) ? neH : 8;
    int neV_use = (neV < 8) ? neV : 8;
    for (int i = 0; i < neH_use; i++)
    {
        for (int j = 0; j < neV_use; j++)
        {
            int    hx = eH_x[i], hy = eH_y[i], vx = eV_x[j], vy = eV_y[j];
            double sc = pyrwfs_lattice_polish(re_a, r_edge, px, py, nxb, nyb, a_rms, e_peak, &hx,
                                              &hy, &vx, &vy);
            if (sc < best_sc)
            {
                best_sc   = sc;
                best_hx   = hx;
                best_hy   = hy;
                best_vx   = vx;
                best_vy   = vy;
                found_lat = 1;
            }
        }
    }
    /* Gen D: mixed temporal diagonal + cardinal pairs */
    int n03_m = (n03 < 6) ? n03 : 6;
    int n12_m = (n12 < 6) ? n12 : 6;
    int nH_m  = (nH < 6) ? nH : 6;
    int nV_m  = (nV < 6) ? nV : 6;
    for (int i = 0; i < n03_m; i++)
    {
        for (int j = 0; j < nH_m; j++)
        {
            int    hx = cH_x[j], hy = cH_y[j];
            int    vx = c03_x[i] - hx, vy = c03_y[i] - hy;
            double sc = pyrwfs_lattice_polish(re_a, r_edge, px, py, nxb, nyb, a_rms, e_peak, &hx,
                                              &hy, &vx, &vy);
            if (sc < best_sc)
            {
                best_sc   = sc;
                best_hx   = hx;
                best_hy   = hy;
                best_vx   = vx;
                best_vy   = vy;
                found_lat = 1;
            }
        }
        for (int j = 0; j < nV_m; j++)
        {
            int    vx = cV_x[j], vy = cV_y[j];
            int    hx = c03_x[i] - vx, hy = c03_y[i] - vy;
            double sc = pyrwfs_lattice_polish(re_a, r_edge, px, py, nxb, nyb, a_rms, e_peak, &hx,
                                              &hy, &vx, &vy);
            if (sc < best_sc)
            {
                best_sc   = sc;
                best_hx   = hx;
                best_hy   = hy;
                best_vx   = vx;
                best_vy   = vy;
                found_lat = 1;
            }
        }
    }
    for (int i = 0; i < n12_m; i++)
    {
        for (int j = 0; j < nH_m; j++)
        {
            int    hx = cH_x[j], hy = cH_y[j];
            int    vx = hx - c12_x[i], vy = hy - c12_y[i];
            double sc = pyrwfs_lattice_polish(re_a, r_edge, px, py, nxb, nyb, a_rms, e_peak, &hx,
                                              &hy, &vx, &vy);
            if (sc < best_sc)
            {
                best_sc   = sc;
                best_hx   = hx;
                best_hy   = hy;
                best_vx   = vx;
                best_vy   = vy;
                found_lat = 1;
            }
        }
        for (int j = 0; j < nV_m; j++)
        {
            int    vx = cV_x[j], vy = cV_y[j];
            int    hx = c12_x[i] + vx, hy = c12_y[i] + vy;
            double sc = pyrwfs_lattice_polish(re_a, r_edge, px, py, nxb, nyb, a_rms, e_peak, &hx,
                                              &hy, &vx, &vy);
            if (sc < best_sc)
            {
                best_sc   = sc;
                best_hx   = hx;
                best_hy   = hy;
                best_vx   = vx;
                best_vy   = vy;
                found_lat = 1;
            }
        }
    }

    /* Check significance of best lattice (either genuine cross-pupil anti-correlation or strong
     * 4-pupil geometric edge lattice) so pure noise falls back cleanly. */
    double min_lat_a = 0.0;
    if (found_lat)
    {
        int ls_x[4] = { best_hx, best_vx, best_hx + best_vx, best_hx - best_vx };
        int ls_y[4] = { best_hy, best_vy, best_hy + best_vy, best_hy - best_vy };
        for (int k = 0; k < 4; k++)
        {
            uint32_t kx = (ls_x[k] >= 0) ? (uint32_t) ls_x[k] : (px + (uint32_t) ls_x[k]);
            uint32_t ky = (ls_y[k] >= 0) ? (uint32_t) ls_y[k] : (py + (uint32_t) ls_y[k]);
            double   v  = re_a[(size_t) ky * px + kx];
            if (v < min_lat_a)
            {
                min_lat_a = v;
            }
        }
    }

    if (!found_lat || ((-min_lat_a) < 2.2 * a_rms && e_peak < 0.08))
    {
        return -1;
    }

    /* Independently refine each diagonal vector (d03, d12) on re_a within +-2 px of the
     * lattice prediction when a strong local negative minimum exists (preserves non-rigid
     * wedge shifts and sub-pixel precision while keeping the lattice vector if a diagonal
     * turned positive off-axis). */
    double d_diag[2][2] = {
        { (double) (best_hx + best_vx) * scale_b, (double) (best_hy + best_vy) * scale_b },
        { (double) (best_hx - best_vx) * scale_b, (double) (best_hy - best_vy) * scale_b }
    };
    int lat_dx[2] = { best_hx + best_vx, best_hx - best_vx };
    int lat_dy[2] = { best_hy + best_vy, best_hy - best_vy };
    for (int k = 0; k < 2; k++)
    {
        int    bx = lat_dx[k], by = lat_dy[k];
        double bv    = 0.0;
        int    has_m = 0;
        for (int oy = -2; oy <= 2; oy++)
        {
            int iy = lat_dy[k] + oy;
            if (iy < -((int) (py / 2u) - 2) || iy > (int) (py / 2u) - 2)
            {
                continue;
            }
            uint32_t ky0 = (iy >= 0) ? (uint32_t) iy : (py + (uint32_t) iy);
            uint32_t kym = (iy - 1 >= 0) ? (uint32_t) (iy - 1) : (py + (uint32_t) (iy - 1));
            uint32_t kyp = (iy + 1 >= 0) ? (uint32_t) (iy + 1) : (py + (uint32_t) (iy + 1));
            for (int ox = -2; ox <= 2; ox++)
            {
                int ix = lat_dx[k] + ox;
                if (ix < 2 || ix > (int) (px / 2u) - 2)
                {
                    continue;
                }
                uint32_t kx0 = (uint32_t) ix;
                uint32_t kxm = (uint32_t) (ix - 1);
                uint32_t kxp = (uint32_t) (ix + 1);
                double   v   = re_a[(size_t) ky0 * px + kx0];
                if (v < bv && v < re_a[(size_t) kym * px + kx0] &&
                    v < re_a[(size_t) kyp * px + kx0] && v < re_a[(size_t) ky0 * px + kxm] &&
                    v < re_a[(size_t) ky0 * px + kxp] && v <= re_a[(size_t) kym * px + kxm] &&
                    v <= re_a[(size_t) kym * px + kxp] && v <= re_a[(size_t) kyp * px + kxm] &&
                    v <= re_a[(size_t) kyp * px + kxp])
                {
                    bv    = v;
                    bx    = ix;
                    by    = iy;
                    has_m = 1;
                }
            }
        }
        if (has_m && (-bv) >= 2.2 * a_rms)
        {
            uint32_t ky0 = (by >= 0) ? (uint32_t) by : (py + (uint32_t) by);
            uint32_t kym = (by - 1 >= 0) ? (uint32_t) (by - 1) : (py + (uint32_t) (by - 1));
            uint32_t kyp = (by + 1 >= 0) ? (uint32_t) (by + 1) : (py + (uint32_t) (by + 1));
            uint32_t kx0 = (uint32_t) bx;
            uint32_t kxm = (uint32_t) (bx - 1);
            uint32_t kxp = (uint32_t) (bx + 1);
            double   c0  = re_a[(size_t) ky0 * px + kx0];
            double   sx  = 0.0;
            double   sy  = 0.0;
            double   denx =
                re_a[(size_t) ky0 * px + kxm] - 2.0 * c0 + re_a[(size_t) ky0 * px + kxp];
            double deny =
                re_a[(size_t) kym * px + kx0] - 2.0 * c0 + re_a[(size_t) kyp * px + kx0];
            if (denx > 1e-12)
            {
                sx = 0.5 * (re_a[(size_t) ky0 * px + kxm] - re_a[(size_t) ky0 * px + kxp]) / denx;
                if (sx > 0.5)
                {
                    sx = 0.5;
                }
                else if (sx < -0.5)
                {
                    sx = -0.5;
                }
            }
            if (deny > 1e-12)
            {
                sy = 0.5 * (re_a[(size_t) kym * px + kx0] - re_a[(size_t) kyp * px + kx0]) / deny;
                if (sy > 0.5)
                {
                    sy = 0.5;
                }
                else if (sy < -0.5)
                {
                    sy = -0.5;
                }
            }
            d_diag[k][0] = ((double) bx + sx) * scale_b;
            d_diag[k][1] = ((double) by + sy) * scale_b;
        }
    }

    p0_out[0] = 0.25 * (d_diag[0][0] + d_diag[1][0]);
    p0_out[1] = 0.25 * (d_diag[0][1] + d_diag[1][1]);
    p0_out[2] = 0.25 * (d_diag[0][0] - d_diag[1][0]);
    p0_out[3] = 0.25 * (d_diag[0][1] - d_diag[1][1]);
    p0_out[4] = 0.0;
    p0_out[5] = 0.0;
    return 0;
}
