// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    pyrwfs_detect_cube_refine.c
 * @brief   Fine sub-pixel 4-pupil geometry refinement for 3D pyramid WFS cubes:
 *          Stage 3a disjoint Voronoi 6-pair cross-covariance half-pixel tables
 *          and Stage 3b opposite-diagonal, Mode-C, and quadrupole debiasing.
 */

#include "pyrwfs_tlm_internal.h"

#ifdef _OPENMP
#    include <omp.h>
#endif

/* ---- Stage 3a: Voronoi-masked 6-pair cross-covariance half-pixel tables K_pq ---- */

int pyrwfs_cube_build_voronoi_xcov(const float       *dX,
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

void pyrwfs_cube_refine_subpix_geometry(const float       *mean_net,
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
