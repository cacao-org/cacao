// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    pyrwfs_detect_xcov.c
 * @brief   Spatial edge autocorrelation, 4-pupil lattice scoring, and 6-pair cross-covariance refinement
 */

#include "pyrwfs_tlm_internal.h"

/* Normalized 2D spatial autocorrelation of log-compressed soft-Sobel edges on (nxb, nyb)
 * padded to (px, py). Produces strong positive peaks at all 4 inter-pupil lattice lags
 * (dH, dV, dH+dV, dH-dV) even under extreme off-axis illumination imbalance while staying
 * near zero/negative at intra-pupil lags. */
int pyrwfs_edge_autocorr(const float *mean_net,
                         uint32_t     nx,
                         uint32_t     ny,
                         int          bin2,
                         uint32_t     px,
                         uint32_t     py,
                         double      *r_edge_out)
{
    uint32_t nxb = bin2 ? (nx / 2u) : nx;
    uint32_t nyb = bin2 ? (ny / 2u) : ny;
    size_t   nb  = (size_t) nxb * (size_t) nyb;
    size_t   np  = (size_t) px * (size_t) py;
    size_t   nt  = (size_t) ((px > py) ? px : py);

    float  *src  = (float *) calloc(nb, sizeof(float));
    float  *edg  = (float *) calloc(nb, sizeof(float));
    double *posv = (double *) malloc(nb * sizeof(double));
    double *im   = (double *) calloc(np, sizeof(double));
    double *tr   = (double *) malloc(nt * sizeof(double));
    double *ti   = (double *) malloc(nt * sizeof(double));
    if (!src || !edg || !posv || !im || !tr || !ti)
    {
        free(src);
        free(edg);
        free(posv);
        free(im);
        free(tr);
        free(ti);
        return -1;
    }

    size_t npos = 0u;
    for (uint32_t y = 0u; y < nyb; y++)
    {
        for (uint32_t x = 0u; x < nxb; x++)
        {
            float v;
            if (bin2)
            {
                const float *r0 = mean_net + (size_t) (2u * y) * nx;
                const float *r1 = mean_net + (size_t) (2u * y + 1u) * nx;
                v = 0.25f * (r0[2u * x] + r0[2u * x + 1u] + r1[2u * x] + r1[2u * x + 1u]);
            }
            else
            {
                v = mean_net[(size_t) y * nx + x];
            }
            if (v > 0.0f)
            {
                src[(size_t) y * nxb + x] = v;
                posv[npos++]              = (double) v;
            }
        }
    }
    if (npos < 16u)
    {
        free(src);
        free(edg);
        free(posv);
        free(im);
        free(tr);
        free(ti);
        return -1;
    }

    double p50 = pyrwfs_percentile_double(posv, npos, 0.50);
    double slg = 0.25 * p50;
    if (slg < 1e-6)
    {
        slg = 1e-6;
    }
    double inv_slg = 1.0 / slg;
    for (size_t i = 0; i < nb; i++)
    {
        src[i] = (src[i] > 0.0f) ? (float) log1p((double) src[i] * inv_slg) : 0.0f;
    }
    free(posv);

    double gsum = 0.0;
    size_t gcnt = 0u;
    for (uint32_t y = 1u; y + 1u < nyb; y++)
    {
        const float *rm = src + (size_t) (y - 1u) * nxb;
        const float *r0 = src + (size_t) y * nxb;
        const float *rp = src + (size_t) (y + 1u) * nxb;
        float       *eo = edg + (size_t) y * nxb;
        for (uint32_t x = 1u; x + 1u < nxb; x++)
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
    float sc = (gcnt > 0u) ? (float) (gsum / (double) gcnt) : 1.0f;
    if (sc < 1e-12f)
    {
        sc = 1.0f;
    }
    double emean = 0.0;
    for (size_t i = 0; i < nb; i++)
    {
        edg[i] = edg[i] / (edg[i] + sc);
        emean += (double) edg[i];
    }
    emean /= (double) nb;

    memset(r_edge_out, 0, np * sizeof(double));
    for (uint32_t y = 0u; y < nyb; y++)
    {
        const float *er = edg + (size_t) y * nxb;
        double      *dr = r_edge_out + (size_t) y * px;
        for (uint32_t x = 0u; x < nxb; x++)
        {
            dr[x] = (double) er[x] - emean;
        }
    }
    pyrwfs_fft2d(r_edge_out, im, px, py, 0, tr, ti);
    for (size_t i = 0; i < np; i++)
    {
        r_edge_out[i] = r_edge_out[i] * r_edge_out[i] + im[i] * im[i];
        im[i]         = 0.0;
    }
    pyrwfs_fft2d(r_edge_out, im, px, py, 1, tr, ti);

    double r0 = r_edge_out[0];
    if (r0 > 1e-12)
    {
        double inv_r0 = 1.0 / r0;
        for (size_t i = 0; i < np; i++)
        {
            r_edge_out[i] *= inv_r0;
        }
    }

    free(src);
    free(edg);
    free(im);
    free(tr);
    free(ti);
    return (r0 > 1e-12) ? 0 : -1;
}

static int pyrwfs_lattice_valid_hv(int hx, int hy, int vx, int vy, uint32_t nxb, uint32_t nyb)
{
    double rh = hypot((double) hx, (double) hy);
    double rv = hypot((double) vx, (double) vy);
    if (rh < 0.22 * (double) nxb || rv < 0.22 * (double) nyb || rh > 0.80 * (double) nxb ||
        rv > 0.80 * (double) nyb)
    {
        return 0;
    }
    double rmin = (rh < rv) ? rh : rv;
    double rmax = (rh > rv) ? rh : rv;
    if (rmin < 0.55 * rmax)
    {
        return 0;
    }
    double cos_t = fabs((double) hx * (double) vx + (double) hy * (double) vy) / (rh * rv);
    if (cos_t > 0.35)
    {
        return 0;
    }
    int d03x = hx + vx;
    int d03y = hy + vy;
    int d12x = hx - vx;
    int d12y = hy - vy;
    if (d03x <= 0 || (double) d03x > 0.90 * (double) nxb || d03y <= 0 ||
        (double) d03y > 0.90 * (double) nyb || d12x <= 0 || (double) d12x > 0.90 * (double) nxb ||
        d12y >= 0 || (double) (-d12y) > 0.90 * (double) nyb)
    {
        return 0;
    }
    return 1;
}

static double pyrwfs_edge_locmax2(const double *r_edge, uint32_t px, uint32_t py, int cx, int cy)
{
    double best = -1e9;
    for (int oy = -2; oy <= 2; oy++)
    {
        int      yy = cy + oy;
        uint32_t ky = (yy >= 0) ? ((uint32_t) yy % py) : (py - ((uint32_t) (-yy) % py)) % py;
        for (int ox = -2; ox <= 2; ox++)
        {
            int      xx = cx + ox;
            uint32_t kx = (xx >= 0) ? ((uint32_t) xx % px) : (px - ((uint32_t) (-xx) % px)) % px;
            double   v  = r_edge[(size_t) ky * px + kx];
            if (v > best)
            {
                best = v;
            }
        }
    }
    return (best > 0.0) ? best : 0.0;
}

static double pyrwfs_lattice_score(const double *re_a,
                                   const double *r_edge,
                                   uint32_t      px,
                                   uint32_t      py,
                                   double        a_rms,
                                   double        e_peak,
                                   int           hx,
                                   int           hy,
                                   int           vx,
                                   int           vy)
{
    uint32_t khx  = (hx >= 0) ? (uint32_t) hx : (px + (uint32_t) hx);
    uint32_t khy  = (hy >= 0) ? (uint32_t) hy : (py + (uint32_t) hy);
    uint32_t kvx  = (vx >= 0) ? (uint32_t) vx : (px + (uint32_t) vx);
    uint32_t kvy  = (vy >= 0) ? (uint32_t) vy : (py + (uint32_t) vy);
    int      d03x = hx + vx;
    int      d03y = hy + vy;
    int      d12x = hx - vx;
    int      d12y = hy - vy;
    uint32_t k03x = (d03x >= 0) ? (uint32_t) d03x : (px + (uint32_t) d03x);
    uint32_t k03y = (d03y >= 0) ? (uint32_t) d03y : (py + (uint32_t) d03y);
    uint32_t k12x = (d12x >= 0) ? (uint32_t) d12x : (px + (uint32_t) d12x);
    uint32_t k12y = (d12y >= 0) ? (uint32_t) d12y : (py + (uint32_t) d12y);

    double vH  = re_a[(size_t) khy * px + khx];
    double vV  = re_a[(size_t) kvy * px + kvx];
    double v03 = re_a[(size_t) k03y * px + k03x];
    double v12 = re_a[(size_t) k12y * px + k12x];
    double s_t = ((vH < 0.0 ? vH : 0.0) + (vV < 0.0 ? vV : 0.0) + (v03 < 0.0 ? v03 : 0.0) +
                  (v12 < 0.0 ? v12 : 0.0)) /
                 (a_rms + 1e-12);

    if (r_edge != NULL && e_peak >= 0.06)
    {
        double rH   = pyrwfs_edge_locmax2(r_edge, px, py, hx, hy);
        double rV   = pyrwfs_edge_locmax2(r_edge, px, py, vx, vy);
        double r03  = pyrwfs_edge_locmax2(r_edge, px, py, d03x, d03y);
        double r12  = pyrwfs_edge_locmax2(r_edge, px, py, d12x, d12y);
        double rlat = rH + rV + r03 + r12;
        double gate = (rH > 0.04 && rV > 0.04) ? 1.0 : 0.15;
        return s_t * (0.05 + rlat) * gate - 25.0 * rlat * gate;
    }
    return s_t;
}

double pyrwfs_lattice_polish(const double *re_a,
                             const double *r_edge,
                             uint32_t      px,
                             uint32_t      py,
                             uint32_t      nxb,
                             uint32_t      nyb,
                             double        a_rms,
                             double        e_peak,
                             int          *hx_io,
                             int          *hy_io,
                             int          *vx_io,
                             int          *vy_io)
{
    int hx = *hx_io, hy = *hy_io, vx = *vx_io, vy = *vy_io;
    if (!pyrwfs_lattice_valid_hv(hx, hy, vx, vy, nxb, nyb))
    {
        return 1e30;
    }
    double best_s = pyrwfs_lattice_score(re_a, r_edge, px, py, a_rms, e_peak, hx, hy, vx, vy);
    for (int pass = 0; pass < 2; pass++)
    {
        int bhx = hx, bhy = hy;
        for (int oy = -2; oy <= 2; oy++)
        {
            for (int ox = -2; ox <= 2; ox++)
            {
                if (pyrwfs_lattice_valid_hv(hx + ox, hy + oy, vx, vy, nxb, nyb))
                {
                    double sc = pyrwfs_lattice_score(re_a, r_edge, px, py, a_rms, e_peak, hx + ox,
                                                     hy + oy, vx, vy);
                    if (sc < best_s)
                    {
                        best_s = sc;
                        bhx    = hx + ox;
                        bhy    = hy + oy;
                    }
                }
            }
        }
        hx = bhx;
        hy = bhy;
        int bvx = vx, bvy = vy;
        for (int oy = -2; oy <= 2; oy++)
        {
            for (int ox = -2; ox <= 2; ox++)
            {
                if (pyrwfs_lattice_valid_hv(hx, hy, vx + ox, vy + oy, nxb, nyb))
                {
                    double sc = pyrwfs_lattice_score(re_a, r_edge, px, py, a_rms, e_peak, hx, hy,
                                                     vx + ox, vy + oy);
                    if (sc < best_s)
                    {
                        best_s = sc;
                        bvx    = vx + ox;
                        bvy    = vy + oy;
                    }
                }
            }
        }
        vx = bvx;
        vy = bvy;
    }
    *hx_io = hx;
    *hy_io = hy;
    *vx_io = vx;
    *vy_io = vy;
    return best_s;
}

double pyrwfs_xcov_eval(const pyrwfs_xcov_obj_t *ctx, const double p[6], double grad[6])
{
    static const int    pairs[6][2] = { { 0, 1 }, { 0, 2 }, { 0, 3 }, { 1, 2 }, { 1, 3 }, { 2, 3 } };
    static const double sx_m[4][3]  = {
        { -1.0, -1.0, +1.0 },
        { -1.0, +1.0, -1.0 },
        { +1.0, -1.0, -1.0 },
        { +1.0, +1.0, +1.0 }
    };
    double del_x[4], del_y[4];
    pyrwfs_p_to_delta(p, del_x, del_y);

    double val    = 0.0;
    double gqx[4] = { 0.0, 0.0, 0.0, 0.0 };
    double gqy[4] = { 0.0, 0.0, 0.0, 0.0 };
    for (int k = 0; k < 6; k++)
    {
        int    pi = pairs[k][0];
        int    qi = pairs[k][1];
        double du = (del_x[qi] - del_x[pi]) - (double) (ctx->c0x[qi] - ctx->c0x[pi]);
        double dv = (del_y[qi] - del_y[pi]) - (double) (ctx->c0y[qi] - ctx->c0y[pi]);
        double v, gx, gy;
        pyrwfs_bicubic_eval(ctx->K_tabs[k], ctx->tab_w, ctx->tab_w, 2.0 * du + (double) ctx->M,
                            2.0 * dv + (double) ctx->M, &v, &gx, &gy);
        gx *= 2.0;
        gy *= 2.0;
        val += v;
        gqx[qi] += gx;
        gqy[qi] += gy;
        gqx[pi] -= gx;
        gqy[pi] -= gy;
    }

    if (grad != NULL)
    {
        for (int m = 0; m < 3; m++)
        {
            double g0 = 0.0, g1 = 0.0;
            for (int q = 0; q < 4; q++)
            {
                g0 += sx_m[q][m] * gqx[q];
                g1 += sx_m[q][m] * gqy[q];
            }
            grad[2 * m]     = g0;
            grad[2 * m + 1] = g1;
        }
    }

    if (ctx->lam_c > 0.0)
    {
        double ex = p[4] - ctx->dx_e;
        double ey = p[5] - ctx->dy_e;
        val += 0.5 * ctx->lam_c * (ex * ex + ey * ey);
        if (grad != NULL)
        {
            grad[4] += ctx->lam_c * ex;
            grad[5] += ctx->lam_c * ey;
        }
    }
    return val;
}

/*
 * Quadrupole objective f_Q(p) = Var((I_0 + I_3) - (I_1 + I_2)) - sum_q Var(I_q)
 * = 2 * (K_03 + K_12 - K_01 - K_02 - K_13 - K_23).
 *
 * Scintillation s = -z * laplacian(W) cancels identically in Q = (I_0 + I_3) - (I_1 + I_2),
 * whereas an isotropic radial-separation error ds produces Q = 8 * ds * G * W_xy.
 * Refining the single isotropic radial-scaling mode ds via f_Q removes the +z_eff / G
 * scintillation bias present in Var(I_0 + I_1 + I_2 + I_3) while preserving all other 5 DOFs.
 */
static double pyrwfs_xcov_eval_q(const pyrwfs_xcov_obj_t *ctx, const double p[6], double grad[6])
{
    static const int    pairs[6][2] = { { 0, 1 }, { 0, 2 }, { 0, 3 }, { 1, 2 }, { 1, 3 }, { 2, 3 } };
    static const double qw[6]       = { -1.0, -1.0, +1.0, +1.0, -1.0, -1.0 };
    static const double sx_m[4][3]  = {
        { -1.0, -1.0, +1.0 },
        { -1.0, +1.0, -1.0 },
        { +1.0, -1.0, -1.0 },
        { +1.0, +1.0, +1.0 }
    };
    double del_x[4], del_y[4];
    pyrwfs_p_to_delta(p, del_x, del_y);

    double val    = 0.0;
    double gqx[4] = { 0.0, 0.0, 0.0, 0.0 };
    double gqy[4] = { 0.0, 0.0, 0.0, 0.0 };
    for (int k = 0; k < 6; k++)
    {
        int    pi = pairs[k][0];
        int    qi = pairs[k][1];
        double du = (del_x[qi] - del_x[pi]) - (double) (ctx->c0x[qi] - ctx->c0x[pi]);
        double dv = (del_y[qi] - del_y[pi]) - (double) (ctx->c0y[qi] - ctx->c0y[pi]);
        double v, gx, gy;
        pyrwfs_bicubic_eval(ctx->K_tabs[k], ctx->tab_w, ctx->tab_w, 2.0 * du + (double) ctx->M,
                            2.0 * dv + (double) ctx->M, &v, &gx, &gy);
        gx *= 2.0;
        gy *= 2.0;
        double w = qw[k];
        val += w * v;
        gqx[qi] += w * gx;
        gqy[qi] += w * gy;
        gqx[pi] -= w * gx;
        gqy[pi] -= w * gy;
    }
    if (grad != NULL)
    {
        for (int m = 0; m < 3; m++)
        {
            double g0 = 0.0, g1 = 0.0;
            for (int q = 0; q < 4; q++)
            {
                g0 += sx_m[q][m] * gqx[q];
                g1 += sx_m[q][m] * gqy[q];
            }
            grad[2 * m]     = g0;
            grad[2 * m + 1] = g1;
        }
    }
    return val;
}

void pyrwfs_debias_radial_quadrupole(const pyrwfs_xcov_obj_t *ctx, double p[6])
{
    double sa    = hypot(p[0], p[1]);
    double sb    = hypot(p[2], p[3]);
    double smean = 0.5 * (sa + sb);
    if (smean < 4.0)
    {
        return;
    }
    double       u[4] = { p[0] / smean, p[1] / smean, p[2] / smean, p[3] / smean };
    const double h    = 0.25;
    double       pp[6], pm[6];
    memcpy(pp, p, sizeof(pp));
    memcpy(pm, p, sizeof(pm));
    for (int i = 0; i < 4; i++)
    {
        pp[i] += h * u[i];
        pm[i] -= h * u[i];
    }
    double f0_q   = pyrwfs_xcov_eval_q(ctx, p, NULL);
    double fp_q   = pyrwfs_xcov_eval_q(ctx, pp, NULL);
    double fm_q   = pyrwfs_xcov_eval_q(ctx, pm, NULL);
    double curv_q = (fp_q + fm_q - 2.0 * f0_q) / (h * h);

    double f0_s   = pyrwfs_xcov_eval(ctx, p, NULL);
    double fp_s   = pyrwfs_xcov_eval(ctx, pp, NULL);
    double fm_s   = pyrwfs_xcov_eval(ctx, pm, NULL);
    double curv_s = (fp_s + fm_s - 2.0 * f0_s) / (h * h);

    if (f0_q >= 0.0 || curv_q <= 1e-12 || (curv_s > 1e-12 && curv_q < 0.20 * curv_s))
    {
        return;
    }

    double ds    = 0.0;
    double cur_f = f0_q;
    double pt[6];
    memcpy(pt, p, sizeof(pt));
    for (int it = 0; it < 16; it++)
    {
        double g[6];
        for (int i = 0; i < 4; i++)
        {
            pt[i] = p[i] + ds * u[i];
        }
        cur_f     = pyrwfs_xcov_eval_q(ctx, pt, g);
        double df = g[0] * u[0] + g[1] * u[1] + g[2] * u[2] + g[3] * u[3];
        if (fabs(df) < 1e-12)
        {
            break;
        }
        const double dh = 0.05;
        double       gp[6], gm[6];
        for (int i = 0; i < 4; i++)
        {
            pp[i] = p[i] + (ds + dh) * u[i];
        }
        for (int i = 0; i < 4; i++)
        {
            pm[i] = p[i] + (ds - dh) * u[i];
        }
        (void) pyrwfs_xcov_eval_q(ctx, pp, gp);
        (void) pyrwfs_xcov_eval_q(ctx, pm, gm);
        double dfp = gp[0] * u[0] + gp[1] * u[1] + gp[2] * u[2] + gp[3] * u[3];
        double dfm = gm[0] * u[0] + gm[1] * u[1] + gm[2] * u[2] + gm[3] * u[3];
        double d2f = (dfp - dfm) / (2.0 * dh);
        if (d2f < 0.25 * curv_q)
        {
            d2f = curv_q;
        }
        double step = -df / d2f;
        if (step > 0.25)
        {
            step = 0.25;
        }
        else if (step < -0.25)
        {
            step = -0.25;
        }
        if (fabs(step) < 1e-6)
        {
            break;
        }
        double alpha    = 1.0;
        int    accepted = 0;
        for (int ls = 0; ls < 10; ls++)
        {
            double ds_new = ds + alpha * step;
            if (ds_new > 0.5)
            {
                ds_new = 0.5;
            }
            else if (ds_new < -0.5)
            {
                ds_new = -0.5;
            }
            for (int i = 0; i < 4; i++)
            {
                pt[i] = p[i] + ds_new * u[i];
            }
            double fn = pyrwfs_xcov_eval_q(ctx, pt, NULL);
            if (fn < cur_f)
            {
                ds       = ds_new;
                cur_f    = fn;
                accepted = 1;
                break;
            }
            alpha *= 0.5;
        }
        if (!accepted)
        {
            break;
        }
    }
    for (int i = 0; i < 4; i++)
    {
        p[i] += ds * u[i];
    }
}

/* Global integer-basin scan + sub-pixel 2D bicubic minimizer on a (2*M+1)^2 covariance table */
void pyrwfs_min2d_bicubic(const double *tab, int M, double *u_out, double *v_out)
{
    const int tab_w = 2 * M + 1;
    const int lim   = (M > 2) ? (M - 2) : 1;

    int    best_du = 0;
    int    best_dv = 0;
    double best_v  = tab[(size_t) M * (size_t) tab_w + (size_t) M];
    for (int dv = -lim; dv <= lim; dv++)
    {
        const double *row = tab + (size_t) (dv + M) * (size_t) tab_w;
        for (int du = -lim; du <= lim; du++)
        {
            double v = row[du + M];
            if (v < best_v)
            {
                best_v  = v;
                best_du = du;
                best_dv = dv;
            }
        }
    }

    double u = (double) best_du;
    double v = (double) best_dv;
    double f = 0.0, gx = 0.0, gy = 0.0;
    pyrwfs_bicubic_eval(tab, tab_w, tab_w, u + (double) M, v + (double) M, &f, &gx, &gy);

    double B00 = 1.0, B01 = 0.0, B11 = 1.0;
    {
        const double h = 0.5;
        double       fp, fm, d1, d2;
        double       hdiag = 0.0;
        pyrwfs_bicubic_eval(tab, tab_w, tab_w, u + h + (double) M, v + (double) M, &fp, &d1, &d2);
        pyrwfs_bicubic_eval(tab, tab_w, tab_w, u - h + (double) M, v + (double) M, &fm, &d1, &d2);
        double cx = (fp + fm - 2.0 * f) / (h * h);
        pyrwfs_bicubic_eval(tab, tab_w, tab_w, u + (double) M, v + h + (double) M, &fp, &d1, &d2);
        pyrwfs_bicubic_eval(tab, tab_w, tab_w, u + (double) M, v - h + (double) M, &fm, &d1, &d2);
        double cy = (fp + fm - 2.0 * f) / (h * h);
        if (cx > 0.0)
        {
            hdiag += cx;
        }
        if (cy > 0.0)
        {
            hdiag += cy;
        }
        if (hdiag > 1e-12)
        {
            B00 = 2.0 / hdiag;
            B11 = 2.0 / hdiag;
        }
    }

    for (int it = 0; it < 28; it++)
    {
        if (gx * gx + gy * gy < 1e-20)
        {
            break;
        }
        double dx = -(B00 * gx + B01 * gy);
        double dy = -(B01 * gx + B11 * gy);
        double dg = dx * gx + dy * gy;
        if (dg >= 0.0)
        {
            double sc = 0.5 * (B00 + B11);
            if (sc <= 0.0)
            {
                sc = 1.0;
            }
            B00 = sc;
            B01 = 0.0;
            B11 = sc;
            dx  = -sc * gx;
            dy  = -sc * gy;
            dg  = dx * gx + dy * gy;
        }
        double dmax = (fabs(dx) > fabs(dy)) ? fabs(dx) : fabs(dy);
        if (dmax > 0.75)
        {
            double sc = 0.75 / dmax;
            dx *= sc;
            dy *= sc;
            dg *= sc;
        }
        if (dmax < 1e-6)
        {
            break;
        }

        double alpha    = 1.0;
        double un = u, vn = v, fn = f;
        int    accepted = 0;
        for (int ls = 0; ls < 12; ls++)
        {
            double ut = u + alpha * dx;
            double vt = v + alpha * dy;
            if (ut > (double) lim)
            {
                ut = (double) lim;
            }
            else if (ut < -(double) lim)
            {
                ut = -(double) lim;
            }
            if (vt > (double) lim)
            {
                vt = (double) lim;
            }
            else if (vt < -(double) lim)
            {
                vt = -(double) lim;
            }
            double d1, d2;
            pyrwfs_bicubic_eval(tab, tab_w, tab_w, ut + (double) M, vt + (double) M, &fn, &d1, &d2);
            if (fn <= f + 1e-4 * alpha * dg)
            {
                un       = ut;
                vn       = vt;
                accepted = 1;
                break;
            }
            alpha *= 0.5;
        }
        if (!accepted)
        {
            break;
        }
        double gxn = 0.0, gyn = 0.0;
        pyrwfs_bicubic_eval(tab, tab_w, tab_w, un + (double) M, vn + (double) M, &fn, &gxn, &gyn);
        double sx    = un - u;
        double sy_s  = vn - v;
        double yx    = gxn - gx;
        double yy_s  = gyn - gy;
        double sdoty = sx * yx + sy_s * yy_s;
        u            = un;
        v            = vn;
        f            = fn;
        gx           = gxn;
        gy           = gyn;
        if (sdoty > 1e-18)
        {
            double rho = 1.0 / sdoty;
            double By0 = B00 * yx + B01 * yy_s;
            double By1 = B01 * yx + B11 * yy_s;
            double yBy = yx * By0 + yy_s * By1;
            double fac = (1.0 + rho * yBy) * rho;
            B00 += fac * sx * sx - 2.0 * rho * By0 * sx;
            B01 += fac * sx * sy_s - rho * (By0 * sy_s + sx * By1);
            B11 += fac * sy_s * sy_s - 2.0 * rho * By1 * sy_s;
        }
    }

    *u_out = 0.5 * u;
    *v_out = 0.5 * v;
}
