// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    pyrwfs_detect_cube.c
 * @brief   Temporal-variance 4-pupil geometry detector for 3D WFS cubes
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

#ifdef _OPENMP
#    include <omp.h>
#endif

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

/* ---- Stage 1a: Global temporal-fluctuation autocovariance A(dx, dy) ---- */

static double *cube_compute_temporal_autocov(const float    *dX,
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

static int cube_find_coarse_lattice(const double *re_a,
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

/* ---- Stage 3a: Voronoi-masked 6-pair cross-covariance half-pixel tables K_pq ---- */

static int cube_build_voronoi_xcov(const float       *dX,
                                   const uint32_t    *keep_t,
                                   uint32_t           T_use,
                                   uint32_t           nx,
                                   uint32_t           ny,
                                   const int          c0x[4],
                                   const int          c0y[4],
                                   double             sep_min,
                                   pyrwfs_xcov_obj_t *xobj,
                                   int               *M_out)
{
    const size_t nimg   = (size_t) nx * (size_t) ny;
    const double inv_tu = 1.0 / (double) T_use;

    int      hw    = (int) ceil(0.55 * sep_min) + 2;
    int      W     = 2 * hw + 1;
    int      M     = 12;
    uint32_t P_fft = pyrwfs_next_pow2((uint32_t) (W + M + 2));
    if (M > (int) (P_fft / 4u))
    {
        M = (int) (P_fft / 4u);
    }
    size_t npf   = (size_t) P_fft * (size_t) P_fft;
    int    M2    = 2 * M;
    int    tab_w = 2 * M2 + 1;
    size_t ntab  = (size_t) tab_w * (size_t) tab_w;

    uint8_t *vor_id = (uint8_t *) malloc(nimg);
    double  *spq_re = (double *) calloc(6u * npf, sizeof(double));
    double  *spq_im = (double *) calloc(6u * npf, sizeof(double));
    double  *tr_f   = (double *) malloc((size_t) P_fft * sizeof(double));
    double  *ti_f   = (double *) malloc((size_t) P_fft * sizeof(double));

    memset(xobj, 0, sizeof(*xobj));
    xobj->M     = M2;
    xobj->tab_w = tab_w;
    for (int q = 0; q < 4; q++)
    {
        xobj->c0x[q] = c0x[q];
        xobj->c0y[q] = c0y[q];
    }
    int tab_ok = 1;
    for (int k = 0; k < 6; k++)
    {
        xobj->K_tabs[k] = (double *) malloc(ntab * sizeof(double));
        if (xobj->K_tabs[k] == NULL)
        {
            tab_ok = 0;
        }
    }

    if (!vor_id || !spq_re || !spq_im || !tr_f || !ti_f || !tab_ok)
    {
        free(vor_id);
        free(spq_re);
        free(spq_im);
        free(tr_f);
        free(ti_f);
        for (int k = 0; k < 6; k++)
        {
            free(xobj->K_tabs[k]);
            xobj->K_tabs[k] = NULL;
        }
        return -1;
    }

    /* Precompute strictly disjoint Voronoi cells */
    for (uint32_t y = 0u; y < ny; y++)
    {
        for (uint32_t x = 0u; x < nx; x++)
        {
            double  best_d2 = 1e30;
            uint8_t best_q  = 0u;
            for (int q = 0; q < 4; q++)
            {
                double dx = (double) x - (double) c0x[q];
                double dy = (double) y - (double) c0y[q];
                double d2 = dx * dx + dy * dy;
                if (d2 < best_d2)
                {
                    best_d2 = d2;
                    best_q  = (uint8_t) q;
                }
            }
            vor_id[(size_t) y * nx + x] = best_q;
        }
    }

    static const int pairs[6][2] = { { 0, 1 }, { 0, 2 }, { 0, 3 }, { 1, 2 }, { 1, 3 }, { 2, 3 } };
    const double     rmask2      = (0.56 * sep_min) * (0.56 * sep_min);

#ifdef _OPENMP
#    pragma omp parallel
    {
        double *l_fqr = (double *) malloc(4u * npf * sizeof(double));
        double *l_fqi = (double *) malloc(4u * npf * sizeof(double));
        double *l_sr  = (double *) calloc(6u * npf, sizeof(double));
        double *l_si  = (double *) calloc(6u * npf, sizeof(double));
        double *l_tr  = (double *) malloc((size_t) P_fft * sizeof(double));
        double *l_ti  = (double *) malloc((size_t) P_fft * sizeof(double));
        if (l_fqr && l_fqi && l_sr && l_si && l_tr && l_ti)
        {
#    pragma omp for schedule(static)
            for (uint32_t kk = 0u; kk < T_use; kk++)
            {
                const float *fr = dX + (size_t) keep_t[kk] * nimg;
                for (int q = 0; q < 4; q++)
                {
                    double *qr = l_fqr + (size_t) q * npf;
                    double *qi = l_fqi + (size_t) q * npf;
                    memset(qr, 0, npf * sizeof(double));
                    memset(qi, 0, npf * sizeof(double));
                    int ox = c0x[q] - hw;
                    int oy = c0y[q] - hw;
                    int x0 = (ox > 0) ? ox : 0;
                    int x1 = (ox + W < (int) nx) ? (ox + W) : (int) nx;
                    int y0 = (oy > 0) ? oy : 0;
                    int y1 = (oy + W < (int) ny) ? (oy + W) : (int) ny;
                    for (int y = y0; y < y1; y++)
                    {
                        double         ry  = (double) (y - c0y[q]);
                        const float   *src = fr + (size_t) y * nx;
                        const uint8_t *vid = vor_id + (size_t) y * nx;
                        double        *dst = qr + (size_t) (y - oy) * P_fft;
                        for (int x = x0; x < x1; x++)
                        {
                            double rx = (double) (x - c0x[q]);
                            if (vid[x] == (uint8_t) q && rx * rx + ry * ry <= rmask2)
                            {
                                dst[x - ox] = (double) src[x];
                            }
                        }
                    }
                    pyrwfs_fft2d(qr, qi, P_fft, P_fft, 0, l_tr, l_ti);
                }
                for (int k = 0; k < 6; k++)
                {
                    const double *pr = l_fqr + (size_t) pairs[k][0] * npf;
                    const double *pi = l_fqi + (size_t) pairs[k][0] * npf;
                    const double *qr = l_fqr + (size_t) pairs[k][1] * npf;
                    const double *qi = l_fqi + (size_t) pairs[k][1] * npf;
                    double       *sr = l_sr + (size_t) k * npf;
                    double       *si = l_si + (size_t) k * npf;
                    for (size_t i = 0; i < npf; i++)
                    {
                        sr[i] += pr[i] * qr[i] + pi[i] * qi[i];
                        si[i] += pr[i] * qi[i] - pi[i] * qr[i];
                    }
                }
            }
#    pragma omp critical
            {
                for (size_t i = 0; i < 6u * npf; i++)
                {
                    spq_re[i] += l_sr[i];
                    spq_im[i] += l_si[i];
                }
            }
        }
        free(l_fqr);
        free(l_fqi);
        free(l_sr);
        free(l_si);
        free(l_tr);
        free(l_ti);
    }
#else
    double *fq_re = (double *) malloc(4u * npf * sizeof(double));
    double *fq_im = (double *) malloc(4u * npf * sizeof(double));
    if (fq_re && fq_im)
    {
        for (uint32_t kk = 0u; kk < T_use; kk++)
        {
            const float *fr = dX + (size_t) keep_t[kk] * nimg;
            for (int q = 0; q < 4; q++)
            {
                double *qr = fq_re + (size_t) q * npf;
                double *qi = fq_im + (size_t) q * npf;
                memset(qr, 0, npf * sizeof(double));
                memset(qi, 0, npf * sizeof(double));
                int ox = c0x[q] - hw;
                int oy = c0y[q] - hw;
                int x0 = (ox > 0) ? ox : 0;
                int x1 = (ox + W < (int) nx) ? (ox + W) : (int) nx;
                int y0 = (oy > 0) ? oy : 0;
                int y1 = (oy + W < (int) ny) ? (oy + W) : (int) ny;
                for (int y = y0; y < y1; y++)
                {
                    double         ry  = (double) (y - c0y[q]);
                    const float   *src = fr + (size_t) y * nx;
                    const uint8_t *vid = vor_id + (size_t) y * nx;
                    double        *dst = qr + (size_t) (y - oy) * P_fft;
                    for (int x = x0; x < x1; x++)
                    {
                        double rx = (double) (x - c0x[q]);
                        if (vid[x] == (uint8_t) q && rx * rx + ry * ry <= rmask2)
                        {
                            dst[x - ox] = (double) src[x];
                        }
                    }
                }
                pyrwfs_fft2d(qr, qi, P_fft, P_fft, 0, tr_f, ti_f);
            }
            for (int k = 0; k < 6; k++)
            {
                const double *pr = fq_re + (size_t) pairs[k][0] * npf;
                const double *pi = fq_im + (size_t) pairs[k][0] * npf;
                const double *qr = fq_re + (size_t) pairs[k][1] * npf;
                const double *qi = fq_im + (size_t) pairs[k][1] * npf;
                double       *sr = spq_re + (size_t) k * npf;
                double       *si = spq_im + (size_t) k * npf;
                for (size_t i = 0; i < npf; i++)
                {
                    sr[i] += pr[i] * qr[i] + pi[i] * qi[i];
                    si[i] += pr[i] * qi[i] - pi[i] * qr[i];
                }
            }
        }
    }
    free(fq_re);
    free(fq_im);
#endif

    free(vor_id);

    /* 2x Fourier zero-padded IFFT of each of the 6 cross-spectra -> half-pixel (4*M+1)^2 tables
     * (eliminates Catmull-Rom half-integer locking bias on 45-deg narrow diagonal peaks) */
    uint32_t P2   = 2u * P_fft;
    uint32_t half = P_fft / 2u;
    size_t   np2  = (size_t) P2 * (size_t) P2;
    double  *z_re = (double *) malloc(np2 * sizeof(double));
    double  *z_im = (double *) malloc(np2 * sizeof(double));
    double  *tr2  = (double *) malloc((size_t) P2 * sizeof(double));
    double  *ti2  = (double *) malloc((size_t) P2 * sizeof(double));
    if (!z_re || !z_im || !tr2 || !ti2)
    {
        free(z_re);
        free(z_im);
        free(tr2);
        free(ti2);
        free(spq_re);
        free(spq_im);
        free(tr_f);
        free(ti_f);
        for (int k = 0; k < 6; k++)
        {
            free(xobj->K_tabs[k]);
            xobj->K_tabs[k] = NULL;
        }
        return -1;
    }

    const double sc_pad = 4.0 * inv_tu;
    for (int k = 0; k < 6; k++)
    {
        const double *sr = spq_re + (size_t) k * npf;
        const double *si = spq_im + (size_t) k * npf;
        memset(z_re, 0, np2 * sizeof(double));
        memset(z_im, 0, np2 * sizeof(double));
        for (uint32_t ky = 0u; ky < P_fft; ky++)
        {
            uint32_t ty0 = (ky < half) ? ky : ((ky == half) ? half : (P2 - P_fft + ky));
            int      sy2 = (ky == half);
            double   wy  = sy2 ? 0.5 : 1.0;
            for (uint32_t kx = 0u; kx < P_fft; kx++)
            {
                uint32_t tx0 = (kx < half) ? kx : ((kx == half) ? half : (P2 - P_fft + kx));
                int      sx2 = (kx == half);
                double   w   = wy * (sx2 ? 0.5 : 1.0) * sc_pad;
                double   vr  = sr[(size_t) ky * P_fft + kx] * w;
                double   vi  = si[(size_t) ky * P_fft + kx] * w;
                z_re[(size_t) ty0 * P2 + tx0] += vr;
                z_im[(size_t) ty0 * P2 + tx0] += vi;
                if (sx2)
                {
                    uint32_t tx1 = P2 - half;
                    z_re[(size_t) ty0 * P2 + tx1] += vr;
                    z_im[(size_t) ty0 * P2 + tx1] += vi;
                }
                if (sy2)
                {
                    uint32_t ty1 = P2 - half;
                    z_re[(size_t) ty1 * P2 + tx0] += vr;
                    z_im[(size_t) ty1 * P2 + tx0] += vi;
                    if (sx2)
                    {
                        uint32_t tx1 = P2 - half;
                        z_re[(size_t) ty1 * P2 + tx1] += vr;
                        z_im[(size_t) ty1 * P2 + tx1] += vi;
                    }
                }
            }
        }
        pyrwfs_fft2d(z_re, z_im, P2, P2, 1, tr2, ti2);
        double *tab = xobj->K_tabs[k];
        for (int dv = -M2; dv <= M2; dv++)
        {
            uint32_t ky = (dv >= 0) ? (uint32_t) dv : (P2 + (uint32_t) dv);
            for (int du = -M2; du <= M2; du++)
            {
                uint32_t kx = (du >= 0) ? (uint32_t) du : (P2 + (uint32_t) du);
                tab[(size_t) (dv + M2) * (size_t) tab_w + (size_t) (du + M2)] =
                    z_re[(size_t) ky * P2 + kx];
            }
        }
    }

    free(z_re);
    free(z_im);
    free(tr2);
    free(ti2);
    free(spq_re);
    free(spq_im);
    free(tr_f);
    free(ti_f);
    *M_out = M;
    return 0;
}

/* ---- Stage 3b: Sub-pixel opposite-diagonal, Mode-C, and quadrupole refinement ---- */

static void cube_refine_subpix_geometry(const float       *mean_net,
                                        uint32_t           nx,
                                        uint32_t           ny,
                                        double             cx0,
                                        double             cy0,
                                        const double       p0[6],
                                        double             sep_min,
                                        int                M,
                                        pyrwfs_xcov_obj_t *xobj,
                                        double             p_out[6])
{
    const int M2    = xobj->M;
    const int tab_w = xobj->tab_w;

    /* Step 3a: Globally-seeded decoupled opposite-diagonal refinement (K_03 and K_12).
     * Both W_x and W_y anti-correlate identically in opposite pairs (0,3) and (1,2),
     * uniquely fixing p[0..3] without adjacent-pair anisotropy or Mode-C scintillation
     * double-well bias. When the beam sits off-axis (e.g. open Stage-2 loop / no TTM),
     * the perpendicular opposite diagonal can turn positive or weak; detect that cleanly
     * and measure the missing diagonal directly via log-compressed soft-Sobel ZNCC. */
    double u03 = 0.0, v03 = 0.0, u12 = 0.0, v12 = 0.0;
    pyrwfs_min2d_bicubic(xobj->K_tabs[2], M2, &u03, &v03);
    pyrwfs_min2d_bicubic(xobj->K_tabs[3], M2, &u12, &v12);

    double f03 = 0.0, f12 = 0.0, g_tmp0 = 0.0, g_tmp1 = 0.0;
    pyrwfs_bicubic_eval(xobj->K_tabs[2], tab_w, tab_w, 2.0 * u03 + (double) M2,
                        2.0 * v03 + (double) M2, &f03, &g_tmp0, &g_tmp1);
    pyrwfs_bicubic_eval(xobj->K_tabs[3], tab_w, tab_w, 2.0 * u12 + (double) M2,
                        2.0 * v12 + (double) M2, &f12, &g_tmp0, &g_tmp1);

    /* Outer-border RMS of K_03 and K_12 plus strongest negative trough across all 6 pairs */
    double brms03 = 0.0, brms12 = 0.0;
    {
        double s03_b = 0.0, s12_b = 0.0;
        size_t nb_b = 0u;
        int    ring = (tab_w > 12) ? 4 : 2;
        for (int j = 0; j < tab_w; j++)
        {
            for (int i = 0; i < tab_w; i++)
            {
                if (j < ring || j >= tab_w - ring || i < ring || i >= tab_w - ring)
                {
                    double v2 = xobj->K_tabs[2][(size_t) j * (size_t) tab_w + (size_t) i];
                    double v3 = xobj->K_tabs[3][(size_t) j * (size_t) tab_w + (size_t) i];
                    s03_b += v2 * v2;
                    s12_b += v3 * v3;
                    nb_b++;
                }
            }
        }
        brms03 = (nb_b > 0u) ? sqrt(s03_b / (double) nb_b) : 0.0;
        brms12 = (nb_b > 0u) ? sqrt(s12_b / (double) nb_b) : 0.0;
    }
    double strong_all = 1e-12;
    {
        int lim_s = (M2 > 2) ? (M2 - 2) : 1;
        for (int k = 0; k < 6; k++)
        {
            const double *tk = xobj->K_tabs[k];
            for (int dv = -lim_s; dv <= lim_s; dv++)
            {
                const double *row = tk + (size_t) (dv + M2) * (size_t) tab_w;
                for (int du = -lim_s; du <= lim_s; du++)
                {
                    double neg = -row[du + M2];
                    if (neg > strong_all)
                    {
                        strong_all = neg;
                    }
                }
            }
        }
    }

    int ok03 = (f03 < 0.0) && ((-f03) >= 2.2 * brms03) && ((-f03) >= 0.22 * strong_all) &&
               (hypot(u03, v03) < 4.5);
    int ok12 = (f12 < 0.0) && ((-f12) >= 2.2 * brms12) && ((-f12) >= 0.22 * strong_all) &&
               (hypot(u12, v12) < 4.5);
    int both_diag = (ok03 && ok12);

    /* When either opposite diagonal collapses (off-axis / open-loop beam breaking 4-fold
     * symmetry), the surviving diagonal can also experience an off-axis diffraction shift
     * under extreme (>10:1) opposite-pupil flux imbalance. Measure both diagonals via
     * log-compressed soft-Sobel ZNCC (falling back to any healthy temporal diagonal if
     * edge contrast is absent). */
    if (!both_diag)
    {
        double du_e = 0.0, dv_e = 0.0;
        if (pyrwfs_align_pupil_pair_zncc(mean_net, nx, ny, xobj->c0x, xobj->c0y, 0, 3, sep_min,
                                         &du_e, &dv_e) == 0)
        {
            u03 = du_e;
            v03 = dv_e;
        }
        else if (!ok03)
        {
            u03 = 0.0;
            v03 = 0.0;
        }
        if (pyrwfs_align_pupil_pair_zncc(mean_net, nx, ny, xobj->c0x, xobj->c0y, 1, 2, sep_min,
                                         &du_e, &dv_e) == 0)
        {
            u12 = du_e;
            v12 = dv_e;
        }
        else if (!ok12)
        {
            u12 = 0.0;
            v12 = 0.0;
        }
    }

    double d03_x = (double) (xobj->c0x[3] - xobj->c0x[0]) + u03;
    double d03_y = (double) (xobj->c0y[3] - xobj->c0y[0]) + v03;
    double d12_x = (double) (xobj->c0x[2] - xobj->c0x[1]) + u12;
    double d12_y = (double) (xobj->c0y[2] - xobj->c0y[1]) + v12;

    double p[6] = {
        0.25 * (d03_x + d12_x),
        0.25 * (d03_y + d12_y),
        0.25 * (d03_x - d12_x),
        0.25 * (d03_y - d12_y),
        0.0,
        0.0
    };

    /* Step 3b: Mode C (p[4], p[5]) from centrosymmetric diagonal-pair sums S03 <-> S12
     * evaluated at the sub-pixel refined diagonal vectors p[0..3]. Use per-pupil log
     * equalization when !both_diag so large off-axis flux imbalances stay centrosymmetric. */
    double del_d_x[4], del_d_y[4];
    pyrwfs_p_to_delta(p, del_d_x, del_d_y);
    double sep_ad   = hypot(2.0 * p[0], 2.0 * p[1]);
    double sep_bd   = hypot(2.0 * p[2], 2.0 * p[3]);
    double sep_mind = (sep_ad < sep_bd) ? sep_ad : sep_bd;
    double dx_e = 0.0, dy_e = 0.0;
    int    rc_mc = pyrwfs_align_diag_pair_sums_ex(mean_net, nx, ny, cx0, cy0, del_d_x, del_d_y,
                                                  (sep_mind >= 8.0) ? sep_mind : sep_min,
                                                  both_diag ? 0 : 1, &dx_e, &dy_e);
    xobj->dx_e   = dx_e;
    xobj->dy_e   = dy_e;
    xobj->lam_c  = 0.0;
    if (rc_mc == 0)
    {
        p[4] = dx_e;
        p[5] = dy_e;
    }
    else
    {
        /* Fallback for edge-less images: only refine Mode C on f_S where strictly convex */
        double g0[6];
        double f0 = pyrwfs_xcov_eval(xobj, p, g0);
        for (int k = 4; k < 6; k++)
        {
            double pt[6];
            memcpy(pt, p, sizeof(pt));
            pt[k]     = 0.5;
            double fp = pyrwfs_xcov_eval(xobj, pt, NULL);
            pt[k]     = -0.5;
            double fm = pyrwfs_xcov_eval(xobj, pt, NULL);
            double ck = (fp + fm - 2.0 * f0) / 0.25;
            if (ck > 1e-12)
            {
                double step = -g0[k] / ck;
                if (step > 1.5)
                {
                    step = 1.5;
                }
                else if (step < -1.5)
                {
                    step = -1.5;
                }
                pt[k] = step;
                if (pyrwfs_xcov_eval(xobj, pt, NULL) < f0)
                {
                    p[k] = step;
                }
            }
        }
    }

    /* Step 3c: Remove isotropic scintillation radial bias via quadrupole f_Q
     * (only valid when both opposite diagonals have genuine negative temporal peaks). */
    if (ok03 && ok12)
    {
        pyrwfs_debias_radial_quadrupole(xobj, p);
    }

    /* Safety clamp against wild step outside table */
    double max_dev = 0.5 * (double) (M - 2);
    if (max_dev < 1.0)
    {
        max_dev = 1.0;
    }
    for (int k = 0; k < 6; k++)
    {
        double base = (k < 4) ? p0[k] : ((k == 4) ? dx_e : dy_e);
        if (p[k] > base + max_dev)
        {
            p[k] = base + max_dev;
        }
        else if (p[k] < base - max_dev)
        {
            p[k] = base - max_dev;
        }
        p_out[k] = p[k];
    }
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

    double *re_a = cube_compute_temporal_autocov(dX, keep_t, T_use, nx, ny, bin2, px, py);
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
    int    rc_lat = cube_find_coarse_lattice(re_a, r_edge, px, py, nxb, nyb, scale_b, p0);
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
    int               M      = 0;
    int               rc_tab =
        cube_build_voronoi_xcov(dX, keep_t, T_use, nx, ny, c0x, c0y, sep_min, &xobj, &M);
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
    cube_refine_subpix_geometry(mean_net, nx, ny, cx0, cy0, p0, sep_min, M, &xobj, p);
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
