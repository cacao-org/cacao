// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    dmpsf_physics.h
 * @brief   Pure-C DM influence function models, 6x6 gather stencil, and analytical gradients
 *
 * Implements four partition-of-unity-normalized (unit 2D integral) influence function models:
 *   0: DMPSF_IF_ANISO_GAUSS — rotated anisotropic 2D Gaussian
 *   1: DMPSF_IF_SUPER_GAUSS — rotated anisotropic super-Gaussian (exact Gamma normalization)
 *   2: DMPSF_IF_BIHARMONIC  — continuous-facesheet biharmonic plate via Hankel quadrature LUT
 *   3: DMPSF_IF_NONPARAM    — 25x25 cubic B-spline empirical 2D kernel (C^2 smooth, unit integral)
 *
 * Zero MILK/SHM dependencies so it can be compiled and unit-tested standalone.
 */

#ifndef DMPSF_PHYSICS_H
#define DMPSF_PHYSICS_H

#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "dmpsf_types.h"

#ifndef M_PI
#    define M_PI 3.14159265358979323846
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* ================================================================
 * 1.  Special math helpers (digamma, cubic B-spline, Gauss-Legendre)
 * ============================================================= */

/**
 * @brief Digamma function psi(x) = d/dx ln Gamma(x) for x > 0 (accurate to ~1e-15).
 */
static inline double dmpsf_digamma(double x)
{
    double res = 0.0;
    while (x < 8.0)
    {
        res -= 1.0 / x;
        x += 1.0;
    }
    const double inv  = 1.0 / x;
    const double inv2 = inv * inv;
    res += log(x) - 0.5 * inv -
           inv2 * ((1.0 / 12.0) -
                   inv2 * ((1.0 / 120.0) -
                           inv2 * ((1.0 / 252.0) - inv2 * (1.0 / 240.0))));
    return res;
}

/**
 * @brief Uniform cubic B-spline basis B3(t) and derivative B3'(t) supported on (-2, 2).
 */
static inline void dmpsf_bspline3(double t, double *val, double *dval)
{
    const double at  = fabs(t);
    const double sgn = (t >= 0.0) ? 1.0 : -1.0;
    if (at < 1.0)
    {
        *val  = (2.0 / 3.0) - at * at + 0.5 * at * at * at;
        *dval = sgn * (-2.0 * at + 1.5 * at * at);
    }
    else if (at < 2.0)
    {
        const double u = 2.0 - at;
        *val           = (1.0 / 6.0) * u * u * u;
        *dval          = -0.5 * sgn * u * u;
    }
    else
    {
        *val  = 0.0;
        *dval = 0.0;
    }
}

/* 16-point Gauss-Legendre nodes and weights on [-1, 1] */
static const double dmpsf_gl16_x[8] = {
    0.09501250983763744019, 0.28160355077925891323,
    0.45801677765722738634, 0.61787624440264374845,
    0.75540440835500303390, 0.86563120238783174388,
    0.94457502307323257608, 0.98940093499164993260
};
static const double dmpsf_gl16_w[8] = {
    0.18945061045506849629, 0.18260341504492358887,
    0.16915651939500253819, 0.14959598881657673208,
    0.12462897125553387205, 0.09515851168249278481,
    0.06225352393864789286, 0.02715245941175409485
};

/* ================================================================
 * 2.  Influence function initialization & LUT management
 * ============================================================= */

/**
 * @brief Convert Gaussian nearest-neighbor coupling c in (0, 1) to sigma [pitches].
 */
static inline double dmpsf_coupling_to_sigma(double coupling)
{
    if (coupling < 1.0e-4)
    {
        coupling = 1.0e-4;
    }
    if (coupling > 0.85)
    {
        coupling = 0.85;
    }
    return 1.0 / sqrt(2.0 * log(1.0 / coupling));
}

/**
 * @brief Convert Gaussian sigma [pitches] to nearest-neighbor coupling c = exp(-1 / (2 sig^2)).
 */
static inline double dmpsf_sigma_to_coupling(double sigma)
{
    if (sigma <= 1.0e-6)
    {
        return 0.0;
    }
    return exp(-0.5 / (sigma * sigma));
}

/**
 * @brief Initialize influence function parameters to a clean isotropic Gaussian default.
 */
static inline void dmpsf_if_init_default(dmpsf_if_params_t *ifp, int32_t model, double coupling)
{
    memset(ifp, 0, sizeof(*ifp));
    const double sig = dmpsf_coupling_to_sigma(coupling);
    ifp->model       = model;
    ifp->sig_x       = sig;
    ifp->sig_y       = sig;
    ifp->theta       = 0.0;
    ifp->beta        = 2.0;
    ifp->k2          = 0.04;
    ifp->k4          = 0.002;
    ifp->sig_g       = sig;
    ifp->biharm_valid = 0;

    /* Initialize non-parametric B-spline weights from the Gaussian profile */
    double sum = 0.0;
    for (int iy = 0; iy < DMPSF_NP_GRID; iy++)
    {
        const double dy = (double) (iy - DMPSF_NP_HALF) * DMPSF_NP_DELTA;
        for (int ix = 0; ix < DMPSF_NP_GRID; ix++)
        {
            const double dx = (double) (ix - DMPSF_NP_HALF) * DMPSF_NP_DELTA;
            const double w  = exp(-0.5 * (dx * dx + dy * dy) / (sig * sig));
            ifp->np_c[iy * DMPSF_NP_GRID + ix] = w;
            sum += w;
        }
    }
    ifp->np_sum = sum;
}

/**
 * @brief Refresh cached sum of non-parametric B-spline weights.
 */
static inline void dmpsf_if_update_np_sum(dmpsf_if_params_t *ifp)
{
    double s = 0.0;
    for (int i = 0; i < DMPSF_NP_NWEIGHTS; i++)
    {
        s += ifp->np_c[i];
    }
    ifp->np_sum = s;
}

/**
 * @brief Build (or refresh) the radial Hankel quadrature LUT for DMPSF_IF_BIHARMONIC.
 *
 * h(r) = (1 / 2pi) int_0^inf [exp(-0.5 sig_g^2 q^2) / (1 + k2 q^2 + k4 q^4)] J0(q r) q dq.
 * Uses 8 panels x 16-pt Gauss-Legendre quadrature (128 nodes) on [0, qmax], exact to ~1e-12.
 */
static inline void dmpsf_if_update_biharm_lut(dmpsf_if_params_t *ifp)
{
    const double k2 = (ifp->k2 > 0.0) ? ifp->k2 : 0.0;
    const double k4 = (ifp->k4 > 0.0) ? ifp->k4 : 0.0;
    const double sg = (ifp->sig_g > 0.05) ? ifp->sig_g : 0.05;

    if (ifp->biharm_valid &&
        ifp->biharm_k2_cached == k2 &&
        ifp->biharm_k4_cached == k4 &&
        ifp->biharm_sg_cached == sg)
    {
        return;
    }

    const int    n_panels = 8;
    const int    n_nodes  = n_panels * 16;
    const double qmax     = fmax(40.0, 12.0 / sg);
    const double dp       = qmax / (double) n_panels;

    double q_node[128];
    double w_h[128];
    double w_r[128];
    double w_k2[128];
    double w_k4[128];
    double w_sg[128];

    int idx = 0;
    for (int p = 0; p < n_panels; p++)
    {
        const double a    = (double) p * dp;
        const double mid  = a + 0.5 * dp;
        const double half = 0.5 * dp;
        for (int s = 0; s < 2; s++)
        {
            const double sign = (s == 0) ? -1.0 : 1.0;
            for (int j = 0; j < 8; j++)
            {
                const double q   = mid + sign * half * dmpsf_gl16_x[j];
                const double wt  = half * dmpsf_gl16_w[j] / (2.0 * M_PI);
                const double q2  = q * q;
                const double q4  = q2 * q2;
                const double den = 1.0 + k2 * q2 + k4 * q4;
                const double inv = 1.0 / den;
                const double hq  = exp(-0.5 * sg * sg * q2) * inv;
                q_node[idx]      = q;
                w_h[idx]         = wt * hq * q;
                w_r[idx]         = -wt * hq * q2;
                w_k2[idx]        = -wt * hq * inv * q2 * q;
                w_k4[idx]        = -wt * hq * inv * q4 * q;
                w_sg[idx]        = -wt * hq * sg * q2 * q;
                idx++;
            }
        }
    }

    const double dr = DMPSF_BIHARM_RMAX / (double) (DMPSF_BIHARM_NLUT - 1);
    for (int i = 0; i < DMPSF_BIHARM_NLUT; i++)
    {
        const double r = (double) i * dr;
        double       sh = 0.0, sr = 0.0, sk2 = 0.0, sk4 = 0.0, ssg = 0.0;
        for (int n = 0; n < n_nodes; n++)
        {
            const double qr = q_node[n] * r;
            const double b0 = j0(qr);
            const double b1 = j1(qr);
            sh  += w_h[n] * b0;
            sr  += w_r[n] * b1;
            sk2 += w_k2[n] * b0;
            sk4 += w_k4[n] * b0;
            ssg += w_sg[n] * b0;
        }
        ifp->lut_h[i]      = sh;
        ifp->lut_dh_dr[i]  = sr;
        ifp->lut_dh_dk2[i] = sk2;
        ifp->lut_dh_dk4[i] = sk4;
        ifp->lut_dh_dsg[i] = ssg;
    }

    ifp->biharm_k2_cached = k2;
    ifp->biharm_k4_cached = k4;
    ifp->biharm_sg_cached = sg;
    ifp->biharm_valid     = 1;
}

/**
 * @brief Ensure any derived caches in dmpsf_if_params_t are up to date.
 */
static inline void dmpsf_if_prepare(dmpsf_if_params_t *ifp)
{
    if (ifp->model == DMPSF_IF_BIHARMONIC)
    {
        dmpsf_if_update_biharm_lut(ifp);
    }
    else if (ifp->model == DMPSF_IF_NONPARAM)
    {
        dmpsf_if_update_np_sum(ifp);
    }
}

/* ================================================================
 * 3.  Influence function value & derivatives at offset (dx, dy)
 * ============================================================= */

/**
 * @brief Evaluate h_IF(dx, dy) and spatial derivatives (dh/dx, dh/dy).
 *
 * Precondition: dmpsf_if_prepare(ifp) was called after any change to ifp.
 */
static inline void dmpsf_if_eval(
    const dmpsf_if_params_t *ifp,
    double                   dx,
    double                   dy,
    double                  *val,
    double                  *dh_dx,
    double                  *dh_dy)
{
    if (ifp->model == DMPSF_IF_ANISO_GAUSS)
    {
        const double ct   = cos(ifp->theta);
        const double st   = sin(ifp->theta);
        const double u    = ct * dx + st * dy;
        const double v    = -st * dx + ct * dy;
        const double invx = 1.0 / ifp->sig_x;
        const double invy = 1.0 / ifp->sig_y;
        const double ut   = u * invx;
        const double vt   = v * invy;
        const double h    = exp(-0.5 * (ut * ut + vt * vt)) * (invx * invy / (2.0 * M_PI));
        const double du   = -h * ut * invx;
        const double dv   = -h * vt * invy;
        *val              = h;
        *dh_dx            = du * ct - dv * st;
        *dh_dy            = du * st + dv * ct;
    }
    else if (ifp->model == DMPSF_IF_SUPER_GAUSS)
    {
        const double ct   = cos(ifp->theta);
        const double st   = sin(ifp->theta);
        const double u    = ct * dx + st * dy;
        const double v    = -st * dx + ct * dy;
        const double invx = 1.0 / ifp->sig_x;
        const double invy = 1.0 / ifp->sig_y;
        const double ut   = u * invx;
        const double vt   = v * invy;
        const double beta = ifp->beta;
        const double eps2 = 1.0e-12;
        const double s    = ut * ut + vt * vt + eps2;
        const double p    = 0.5 * beta;
        const double sp   = pow(s, p);
        const double Z    = 2.0 * M_PI * ifp->sig_x * ifp->sig_y *
                            (pow(2.0, 2.0 / beta) / beta) * tgamma(2.0 / beta);
        const double h    = exp(-0.5 * sp) / Z;
        const double fac  = -h * p * (sp / s); /* -h * (beta/2) * s^(beta/2 - 1) */
        const double du   = fac * ut * invx;
        const double dv   = fac * vt * invy;
        *val              = h;
        *dh_dx            = du * ct - dv * st;
        *dh_dy            = du * st + dv * ct;
    }
    else if (ifp->model == DMPSF_IF_BIHARMONIC)
    {
        const double r = hypot(dx, dy);
        if (r >= DMPSF_BIHARM_RMAX)
        {
            *val   = 0.0;
            *dh_dx = 0.0;
            *dh_dy = 0.0;
            return;
        }
        const double dr  = DMPSF_BIHARM_RMAX / (double) (DMPSF_BIHARM_NLUT - 1);
        const double pos = r / dr;
        int          i0  = (int) floor(pos);
        if (i0 < 0)
        {
            i0 = 0;
        }
        if (i0 >= DMPSF_BIHARM_NLUT - 1)
        {
            i0 = DMPSF_BIHARM_NLUT - 2;
        }
        const double t   = pos - (double) i0;
        const double t2  = t * t;
        const double t3  = t2 * t;
        const double y0  = ifp->lut_h[i0];
        const double y1  = ifp->lut_h[i0 + 1];
        const double m0  = ifp->lut_dh_dr[i0] * dr;
        const double m1  = ifp->lut_dh_dr[i0 + 1] * dr;

        /* Cubic Hermite value and exact derivative */
        const double h   = (2.0 * t3 - 3.0 * t2 + 1.0) * y0 +
                           (t3 - 2.0 * t2 + t) * m0 +
                           (-2.0 * t3 + 3.0 * t2) * y1 +
                           (t3 - t2) * m1;
        const double dhr = ((6.0 * t2 - 6.0 * t) * y0 +
                            (3.0 * t2 - 4.0 * t + 1.0) * m0 +
                            (-6.0 * t2 + 6.0 * t) * y1 +
                            (3.0 * t2 - 2.0 * t) * m1) / dr;
        *val = h;
        if (r > 1.0e-12)
        {
            *dh_dx = dhr * (dx / r);
            *dh_dy = dhr * (dy / r);
        }
        else
        {
            *dh_dx = 0.0;
            *dh_dy = 0.0;
        }
    }
    else /* DMPSF_IF_NONPARAM */
    {
        const double inv_d = 1.0 / DMPSF_NP_DELTA;
        const double tx    = dx * inv_d + (double) DMPSF_NP_HALF;
        const double ty    = dy * inv_d + (double) DMPSF_NP_HALF;
        const int    ix0   = (int) floor(tx) - 1;
        const int    iy0   = (int) floor(ty) - 1;

        double bx[4], dbx[4], by[4], dby[4];
        for (int a = 0; a < 4; a++)
        {
            dmpsf_bspline3(tx - (double) (ix0 + a), &bx[a], &dbx[a]);
            dmpsf_bspline3(ty - (double) (iy0 + a), &by[a], &dby[a]);
        }

        double f = 0.0, dfx = 0.0, dfy = 0.0;
        for (int ay = 0; ay < 4; ay++)
        {
            const int jy = iy0 + ay;
            if (jy < 0 || jy >= DMPSF_NP_GRID)
            {
                continue;
            }
            const double *row = ifp->np_c + jy * DMPSF_NP_GRID;
            for (int ax = 0; ax < 4; ax++)
            {
                const int jx = ix0 + ax;
                if (jx < 0 || jx >= DMPSF_NP_GRID)
                {
                    continue;
                }
                const double c = row[jx];
                f   += c * bx[ax] * by[ay];
                dfx += c * dbx[ax] * by[ay];
                dfy += c * bx[ax] * dby[ay];
            }
        }
        const double inv_S = 1.0 / (DMPSF_NP_DELTA * DMPSF_NP_DELTA * ifp->np_sum);
        *val               = f * inv_S;
        *dh_dx             = dfx * inv_d * inv_S;
        *dh_dy             = dfy * inv_d * inv_S;
    }
}

/**
 * @brief Accumulate gradient contributions into IF parameters from a single tap weight `adj`.
 *
 * `adj` equals (dL / dh_IF) evaluated at offset (dx, dy).
 */
static inline void dmpsf_if_accum_param_grad(
    const dmpsf_if_params_t *ifp,
    double                   dx,
    double                   dy,
    double                   adj,
    dmpsf_grad_t            *grad)
{
    if (adj == 0.0)
    {
        return;
    }

    if (ifp->model == DMPSF_IF_ANISO_GAUSS)
    {
        const double ct   = cos(ifp->theta);
        const double st   = sin(ifp->theta);
        const double u    = ct * dx + st * dy;
        const double v    = -st * dx + ct * dy;
        const double invx = 1.0 / ifp->sig_x;
        const double invy = 1.0 / ifp->sig_y;
        const double ut   = u * invx;
        const double vt   = v * invy;
        const double h    = exp(-0.5 * (ut * ut + vt * vt)) * (invx * invy / (2.0 * M_PI));
        /* du/dtheta = v, dv/dtheta = -u */
        const double d_sx = h * (ut * ut - 1.0) * invx;
        const double d_sy = h * (vt * vt - 1.0) * invy;
        const double d_th = h * (-ut * invx * v + vt * invy * u);
        grad->d_sig_x    += adj * d_sx;
        grad->d_sig_y    += adj * d_sy;
        grad->d_theta    += adj * d_th;
    }
    else if (ifp->model == DMPSF_IF_SUPER_GAUSS)
    {
        const double ct   = cos(ifp->theta);
        const double st   = sin(ifp->theta);
        const double u    = ct * dx + st * dy;
        const double v    = -st * dx + ct * dy;
        const double invx = 1.0 / ifp->sig_x;
        const double invy = 1.0 / ifp->sig_y;
        const double ut   = u * invx;
        const double vt   = v * invy;
        const double beta = ifp->beta;
        const double eps2 = 1.0e-12;
        const double s    = ut * ut + vt * vt + eps2;
        const double p    = 0.5 * beta;
        const double sp   = pow(s, p);
        const double Z    = 2.0 * M_PI * ifp->sig_x * ifp->sig_y *
                            (pow(2.0, 2.0 / beta) / beta) * tgamma(2.0 / beta);
        const double h    = exp(-0.5 * sp) / Z;
        const double spm1 = sp / s;

        const double d_sx     = h * (p * spm1 * ut * ut - 1.0) * invx;
        const double d_sy     = h * (p * spm1 * vt * vt - 1.0) * invy;
        const double d_th     = h * (-p * spm1 * (ut * invx * v - vt * invy * u));
        const double dlnZ_db  = -(2.0 * log(2.0) + 2.0 * dmpsf_digamma(2.0 / beta)) /
                                    (beta * beta) -
                                (1.0 / beta);
        const double d_beta   = h * (-0.25 * sp * log(s) - dlnZ_db);

        grad->d_sig_x += adj * d_sx;
        grad->d_sig_y += adj * d_sy;
        grad->d_theta += adj * d_th;
        grad->d_beta  += adj * d_beta;
    }
    else if (ifp->model == DMPSF_IF_BIHARMONIC)
    {
        const double r = hypot(dx, dy);
        if (r >= DMPSF_BIHARM_RMAX)
        {
            return;
        }
        const double dr  = DMPSF_BIHARM_RMAX / (double) (DMPSF_BIHARM_NLUT - 1);
        const double pos = r / dr;
        int          i0  = (int) floor(pos);
        if (i0 < 0)
        {
            i0 = 0;
        }
        if (i0 >= DMPSF_BIHARM_NLUT - 1)
        {
            i0 = DMPSF_BIHARM_NLUT - 2;
        }
        const double t  = pos - (double) i0;
        const double u0 = 1.0 - t;
        grad->d_k2    += adj * (u0 * ifp->lut_dh_dk2[i0] + t * ifp->lut_dh_dk2[i0 + 1]);
        grad->d_k4    += adj * (u0 * ifp->lut_dh_dk4[i0] + t * ifp->lut_dh_dk4[i0 + 1]);
        grad->d_sig_g += adj * (u0 * ifp->lut_dh_dsg[i0] + t * ifp->lut_dh_dsg[i0 + 1]);
    }
    else /* DMPSF_IF_NONPARAM */
    {
        const double inv_d = 1.0 / DMPSF_NP_DELTA;
        const double tx    = dx * inv_d + (double) DMPSF_NP_HALF;
        const double ty    = dy * inv_d + (double) DMPSF_NP_HALF;
        const int    ix0   = (int) floor(tx) - 1;
        const int    iy0   = (int) floor(ty) - 1;

        double bx[4], dbx[4], by[4], dby[4];
        for (int a = 0; a < 4; a++)
        {
            dmpsf_bspline3(tx - (double) (ix0 + a), &bx[a], &dbx[a]);
            dmpsf_bspline3(ty - (double) (iy0 + a), &by[a], &dby[a]);
        }

        const double inv_S = 1.0 / (DMPSF_NP_DELTA * DMPSF_NP_DELTA * ifp->np_sum);
        const double aS    = adj * inv_S;
        for (int ay = 0; ay < 4; ay++)
        {
            const int jy = iy0 + ay;
            if (jy < 0 || jy >= DMPSF_NP_GRID)
            {
                continue;
            }
            double *grow = grad->d_np_c + jy * DMPSF_NP_GRID;
            for (int ax = 0; ax < 4; ax++)
            {
                const int jx = ix0 + ax;
                if (jx < 0 || jx >= DMPSF_NP_GRID)
                {
                    continue;
                }
                grow[jx] += aS * bx[ax] * by[ay];
            }
        }
        /* Note: normalization quotient term -(Delta^2 / S) * sum(adj * h) is subtracted once
         * after all frames/pixels in dmpsf_if_finalize_np_grad() for O(1) cost. */
    }
}

/**
 * @brief Apply the uniform normalization quotient term for DMPSF_IF_NONPARAM gradients.
 *
 * `dot_adj_h` must equal sum_{frames, pixels} g_opd[p] * dm_opd[p].
 */
static inline void dmpsf_if_finalize_np_grad(
    const dmpsf_if_params_t *ifp,
    double                   dot_adj_h,
    dmpsf_grad_t            *grad)
{
    if (ifp->model != DMPSF_IF_NONPARAM || ifp->np_sum <= 0.0)
    {
        return;
    }
    const double shift = dot_adj_h / ifp->np_sum;
    for (int i = 0; i < DMPSF_NP_NWEIGHTS; i++)
    {
        grad->d_np_c[i] -= shift;
    }
}

/* ================================================================
 * 4.  6x6 Gather Stencil Allocation & Build
 * ============================================================= */

static inline int dmpsf_stencil_alloc(dmpsf_stencil_t *st, uint32_t np)
{
    memset(st, 0, sizeof(*st));
    const size_t npix = (size_t) np * (size_t) np;
    const size_t ntot = npix * (size_t) DMPSF_STENCIL_TAPS;
    st->np            = np;
    st->npix_p        = (uint32_t) npix;

    st->idx    = (int32_t *) calloc(ntot, sizeof(int32_t));
    st->w      = (double *) calloc(ntot, sizeof(double));
    st->dw_dx  = (double *) calloc(ntot, sizeof(double));
    st->dw_dy  = (double *) calloc(ntot, sizeof(double));
    st->dx_tap = (double *) calloc(ntot, sizeof(double));
    st->dy_tap = (double *) calloc(ntot, sizeof(double));
    if (!st->idx || !st->w || !st->dw_dx || !st->dw_dy || !st->dx_tap || !st->dy_tap)
    {
        free(st->idx);
        free(st->w);
        free(st->dw_dx);
        free(st->dw_dy);
        free(st->dx_tap);
        free(st->dy_tap);
        memset(st, 0, sizeof(*st));
        return -1;
    }
    return 0;
}

static inline void dmpsf_stencil_free(dmpsf_stencil_t *st)
{
    if (!st)
    {
        return;
    }
    free(st->idx);
    free(st->w);
    free(st->dw_dx);
    free(st->dw_dy);
    free(st->dx_tap);
    free(st->dy_tap);
    memset(st, 0, sizeof(*st));
}

/**
 * @brief Rebuild the 6x6 nearest-actuator gather stencil on the oversampled pupil grid.
 *
 * Maps pupil grid coordinate q = (ix_p - cp, iy_p - cp) to DM actuator coordinates via:
 *   r_dm(q) = rc + eta0 * M^T * q
 * so that DM plane wave exp(+i 2pi f^T r_dm) peaks at focal pixel s = s0 + M * f.
 */
static inline void dmpsf_stencil_build(dmpsf_stencil_t *st, dmpsf_model_t *m)
{
    dmpsf_if_prepare(&m->ifp);

    const uint32_t np   = m->np;
    const uint32_t dmx  = m->dmx;
    const uint32_t dmy  = m->dmy;
    const double   cp   = 0.5 * (double) (np - 1u);
    const double   cx_a = 0.5 * (double) (dmx - 1u);
    const double   cy_a = 0.5 * (double) (dmy - 1u);
    const double   eta0 = m->eta0;
    const double   m00  = m->M[0];
    const double   m01  = m->M[1];
    const double   m10  = m->M[2];
    const double   m11  = m->M[3];
    const double   rcx  = m->rc_x;
    const double   rcy  = m->rc_y;

#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
    for (uint32_t iyp = 0; iyp < np; iyp++)
    {
        const double qy = (double) iyp - cp;
        for (uint32_t ixp = 0; ixp < np; ixp++)
        {
            const double qx   = (double) ixp - cp;
            /* r_dm = rc + eta0 * M^T * q (in centered actuator coordinates) */
            const double x_dm = rcx + eta0 * (m00 * qx + m10 * qy);
            const double y_dm = rcy + eta0 * (m01 * qx + m11 * qy);

            /* Convert centered actuator coordinate to 0-based actuator index space */
            const double ax_f = x_dm + cx_a;
            const double ay_f = y_dm + cy_a;
            const int    ax0  = (int) floor(ax_f) - (DMPSF_STENCIL_RAD - 1);
            const int    ay0  = (int) floor(ay_f) - (DMPSF_STENCIL_RAD - 1);

            const size_t base = ((size_t) iyp * np + ixp) * (size_t) DMPSF_STENCIL_TAPS;
            int          tap  = 0;
            for (int jy = 0; jy < DMPSF_STENCIL_SIDE; jy++)
            {
                const int ay = ay0 + jy;
                for (int jx = 0; jx < DMPSF_STENCIL_SIDE; jx++)
                {
                    const int ax = ax0 + jx;
                    if (ax >= 0 && ax < (int) dmx && ay >= 0 && ay < (int) dmy)
                    {
                        const double dx = ax_f - (double) ax;
                        const double dy = ay_f - (double) ay;
                        double       h = 0.0, dhx = 0.0, dhy = 0.0;
                        dmpsf_if_eval(&m->ifp, dx, dy, &h, &dhx, &dhy);
                        st->idx[base + tap]    = (int32_t) ((uint32_t) ay * dmx + (uint32_t) ax);
                        st->w[base + tap]      = h;
                        st->dw_dx[base + tap]  = dhx;
                        st->dw_dy[base + tap]  = dhy;
                        st->dx_tap[base + tap] = dx;
                        st->dy_tap[base + tap] = dy;
                    }
                    else
                    {
                        st->idx[base + tap]    = -1;
                        st->w[base + tap]      = 0.0;
                        st->dw_dx[base + tap]  = 0.0;
                        st->dw_dy[base + tap]  = 0.0;
                        st->dx_tap[base + tap] = 0.0;
                        st->dy_tap[base + tap] = 0.0;
                    }
                    tap++;
                }
            }
        }
    }
}

#ifdef __cplusplus
}
#endif

#endif /* DMPSF_PHYSICS_H */
