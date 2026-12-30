// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

// MILK_CMAKE_REQUEST_BLAS
// MILK_CMAKE_MANDATE_LAPACKE
// MILK_CMAKE_REQUEST_CFITSIO

/**
 * @file    dmpsf_strob_fit.c
 * @brief   Exposure-aware frequency-domain & step-response damped oscillator fitters
 *          and exact nonnegative thin-plate dispersion identification
 */

#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "milk_blas_lapacke.h"
#include "internal/dmpsf_strob.h"

/* ================================================================
 * 1.  Exposure-Aware Frequency-Domain Oscillator Fitter
 * ============================================================= */

/**
 * @brief Evaluate exposure-convolved 2nd-order complex transfer function H_obs(f).
 *
 * H_obs(f) = g0 * exp(-i*2*pi*f*tau) * sinc(f*texp) / (1 - (f/f0)^2 + i*2*zeta*(f/f0))
 */
static void dmpsf_eval_osc_freq(
    double  f_hz,
    double  texp_s,
    double  g0,
    double  f0_hz,
    double  zeta,
    double  tau_s,
    double *out_re,
    double *out_im)
{
    const double u   = f_hz / fmax(f0_hz, 1.0e-3);
    const double dr  = 1.0 - u * u;
    const double di  = 2.0 * zeta * u;
    const double d2  = fmax(dr * dr + di * di, 1.0e-18);
    const double sc  = g0 * dmpsf_sinc_pi(f_hz * texp_s) / d2;
    const double ang = -2.0 * M_PI * f_hz * tau_s;
    const double co  = cos(ang);
    const double si  = sin(ang);
    /* (co + i*si) * (dr - i*di) */
    *out_re = sc * (co * dr + si * di);
    *out_im = sc * (si * dr - co * di);
}

int dmpsf_fit_osc_freq(
    const dmpsf_freq_pt_t *pts,
    int                    npts,
    dmpsf_vib_mode_fit_t  *out)
{
    memset(out, 0, sizeof(*out));
    if (npts < 3)
    {
        return -1;
    }

    int    n_coh = 0, n_inc = 0;
    double f_min = 1.0e30, f_max = 0.0;
    double f_pk = 1000.0, mag_pk = -1.0;
    for (int i = 0; i < npts; i++)
    {
        if (pts[i].freq_hz < f_min) f_min = pts[i].freq_hz;
        if (pts[i].freq_hz > f_max) f_max = pts[i].freq_hz;
        double mval = 0.0;
        if (pts[i].use_coherent)
        {
            n_coh++;
            const double sc = fmax(fabs(dmpsf_sinc_pi(pts[i].freq_hz * pts[i].texp_s)), 0.25);
            mval            = hypot(pts[i].h_re, pts[i].h_im) / sc;
        }
        else
        {
            n_inc++;
            mval = pts[i].h_inc;
        }
        if (mval > mag_pk)
        {
            mag_pk = mval;
            f_pk   = pts[i].freq_hz;
        }
    }

    /* 1. Global coarse grid search over (f0, zeta, tau) with exact closed-form optimal g0 */
    const int    n_f0    = 60;
    const int    n_zeta  = 12;
    const int    n_tau   = (n_coh > 0) ? 11 : 1;
    const double lf_lo   = log(fmax(0.75 * f_min, 10.0));
    const double lf_hi   = log(fmax(1.30 * f_max, 20.0));
    const double lz_lo   = log(0.008);
    const double lz_hi   = log(0.85);
    /* Max reasonable transport delay for grid: 3 ms */
    const double tau_max = (n_coh > 0) ? fmin(3.0e-3, 0.5 / fmax(f_min, 50.0)) : 0.0;

    double best_sse = 1.0e300;
    double best_g0  = 1.0;
    double best_f0  = f_pk;
    double best_z   = 0.08;
    double best_tau = 0.0;

    for (int jf = 0; jf <= n_f0; jf++)
    {
        const double f0 = (jf == n_f0)
                              ? f_pk
                              : exp(lf_lo + (lf_hi - lf_lo) * (double) jf / (double) (n_f0 - 1));
        for (int jz = 0; jz < n_zeta; jz++)
        {
            const double z = exp(lz_lo + (lz_hi - lz_lo) * (double) jz / (double) (n_zeta - 1));
            for (int jt = 0; jt < n_tau; jt++)
            {
                const double tau = (n_tau > 1)
                                       ? (tau_max * (double) jt / (double) (n_tau - 1))
                                       : 0.0;
                double num = 0.0, den = 0.0;
                for (int i = 0; i < npts; i++)
                {
                    const double w = pts[i].weight;
                    if (pts[i].use_coherent)
                    {
                        double hr, hi;
                        dmpsf_eval_osc_freq(pts[i].freq_hz, pts[i].texp_s, 1.0, f0, z, tau, &hr, &hi);
                        num += w * (hr * pts[i].h_re + hi * pts[i].h_im);
                        den += w * (hr * hr + hi * hi);
                    }
                    else
                    {
                        const double u   = pts[i].freq_hz / f0;
                        const double mag = 1.0 / sqrt((1.0 - u * u) * (1.0 - u * u) +
                                                      4.0 * z * z * u * u);
                        num += w * mag * pts[i].h_inc;
                        den += w * mag * mag;
                    }
                }
                const double g0  = (den > 1.0e-24 && num > 0.0) ? (num / den) : 1.0;
                double       sse = 0.0;
                for (int i = 0; i < npts; i++)
                {
                    const double w = pts[i].weight;
                    if (pts[i].use_coherent)
                    {
                        double hr, hi;
                        dmpsf_eval_osc_freq(pts[i].freq_hz, pts[i].texp_s, g0, f0, z, tau, &hr, &hi);
                        const double er = hr - pts[i].h_re;
                        const double ei = hi - pts[i].h_im;
                        sse += w * (er * er + ei * ei);
                    }
                    else
                    {
                        const double u   = pts[i].freq_hz / f0;
                        const double mag = g0 / sqrt((1.0 - u * u) * (1.0 - u * u) +
                                                     4.0 * z * z * u * u);
                        const double em  = mag - pts[i].h_inc;
                        sse += w * em * em;
                    }
                }
                if (sse < best_sse)
                {
                    best_sse = sse;
                    best_g0  = g0;
                    best_f0  = f0;
                    best_z   = z;
                    best_tau = tau;
                }
            }
        }
    }

    /* 2. Levenberg-Marquardt polish in well-conditioned coords: [g0, log(f0), log(zeta), tau*1e3] */
    const int npar    = (n_coh > 0) ? 4 : 3;
    double    p[4]    = { best_g0, log(fmax(best_f0, 1.0)), log(fmax(best_z, 1.0e-4)), best_tau * 1.0e3 };
    double    lambda  = 1.0e-3;
    double    cur_sse = best_sse;

    for (int it = 0; it < 60; it++)
    {
        double H[16], gvec[4], dp[4];
        memset(H, 0, sizeof(H));
        memset(gvec, 0, sizeof(gvec));

        const double g0     = p[0];
        const double f0     = exp(p[1]);
        const double z      = exp(p[2]);
        const double tau    = (npar == 4) ? (p[3] * 1.0e-3) : 0.0;
        const double eps_fd = 1.0e-6;

        for (int i = 0; i < npts; i++)
        {
            const double w = pts[i].weight;
            if (pts[i].use_coherent)
            {
                double hr0, hi0;
                dmpsf_eval_osc_freq(pts[i].freq_hz, pts[i].texp_s, g0, f0, z, tau, &hr0, &hi0);
                const double er = hr0 - pts[i].h_re;
                const double ei = hi0 - pts[i].h_im;
                double       jr[4], ji[4];
                for (int c = 0; c < npar; c++)
                {
                    double pt[4];
                    memcpy(pt, p, sizeof(pt));
                    pt[c] += eps_fd;
                    double hr1, hi1;
                    dmpsf_eval_osc_freq(pts[i].freq_hz, pts[i].texp_s, pt[0], exp(pt[1]),
                                        exp(pt[2]), (npar == 4) ? (pt[3] * 1.0e-3) : 0.0,
                                        &hr1, &hi1);
                    jr[c] = (hr1 - hr0) / eps_fd;
                    ji[c] = (hi1 - hi0) / eps_fd;
                }
                for (int r = 0; r < npar; r++)
                {
                    gvec[r] += w * (jr[r] * er + ji[r] * ei);
                    for (int c = 0; c < npar; c++)
                    {
                        H[r * npar + c] += w * (jr[r] * jr[c] + ji[r] * ji[c]);
                    }
                }
            }
            else
            {
                const double u0    = pts[i].freq_hz / f0;
                const double mag0  = g0 / sqrt((1.0 - u0 * u0) * (1.0 - u0 * u0) +
                                               4.0 * z * z * u0 * u0);
                const double em    = mag0 - pts[i].h_inc;
                double       jm[4] = { 0.0, 0.0, 0.0, 0.0 };
                for (int c = 0; c < 3; c++)
                {
                    double pt[4];
                    memcpy(pt, p, sizeof(pt));
                    pt[c] += eps_fd;
                    const double f1 = exp(pt[1]);
                    const double z1 = exp(pt[2]);
                    const double u1 = pts[i].freq_hz / f1;
                    const double m1 = pt[0] / sqrt((1.0 - u1 * u1) * (1.0 - u1 * u1) +
                                                   4.0 * z1 * z1 * u1 * u1);
                    jm[c]           = (m1 - mag0) / eps_fd;
                }
                for (int r = 0; r < npar; r++)
                {
                    gvec[r] += w * jm[r] * em;
                    for (int c = 0; c < npar; c++)
                    {
                        H[r * npar + c] += w * jm[r] * jm[c];
                    }
                }
            }
        }

        double A[16], rhs[4];
        for (int r = 0; r < npar; r++)
        {
            rhs[r] = -gvec[r];
            for (int c = 0; c < npar; c++)
            {
                A[r * npar + c] = H[r * npar + c];
            }
            A[r * npar + r] += lambda * fmax(H[r * npar + r], 1.0e-6);
        }
        if (dmpsf_solve_nxn(npar, A, rhs, dp) != 0)
        {
            lambda *= 10.0;
            continue;
        }

        double p_try[4];
        for (int c = 0; c < npar; c++) p_try[c] = p[c] + dp[c];
        if (p_try[0] < 1.0e-4) p_try[0] = 1.0e-4;
        if (p_try[1] < log(5.0)) p_try[1] = log(5.0);
        if (p_try[1] > log(1.0e5)) p_try[1] = log(1.0e5);
        if (p_try[2] < log(1.0e-3)) p_try[2] = log(1.0e-3);
        if (p_try[2] > log(5.0)) p_try[2] = log(5.0);
        if (npar == 4)
        {
            if (p_try[3] < -2.0) p_try[3] = -2.0;
            if (p_try[3] > 20.0) p_try[3] = 20.0;
        }

        const double g1   = p_try[0];
        const double f1   = exp(p_try[1]);
        const double z1   = exp(p_try[2]);
        const double tau1 = (npar == 4) ? (p_try[3] * 1.0e-3) : 0.0;
        double       sse1 = 0.0;
        for (int i = 0; i < npts; i++)
        {
            const double w = pts[i].weight;
            if (pts[i].use_coherent)
            {
                double hr, hi;
                dmpsf_eval_osc_freq(pts[i].freq_hz, pts[i].texp_s, g1, f1, z1, tau1, &hr, &hi);
                const double er = hr - pts[i].h_re;
                const double ei = hi - pts[i].h_im;
                sse1 += w * (er * er + ei * ei);
            }
            else
            {
                const double u  = pts[i].freq_hz / f1;
                const double m1 = g1 / sqrt((1.0 - u * u) * (1.0 - u * u) + 4.0 * z1 * z1 * u * u);
                const double em = m1 - pts[i].h_inc;
                sse1 += w * em * em;
            }
        }
        if (sse1 < cur_sse)
        {
            const double imp = (cur_sse - sse1) / fmax(cur_sse, 1.0e-18);
            memcpy(p, p_try, sizeof(p));
            cur_sse = sse1;
            lambda  = fmax(lambda * 0.3, 1.0e-9);
            if (imp < 1.0e-10)
            {
                break;
            }
        }
        else
        {
            lambda *= 5.0;
            if (lambda > 1.0e9)
            {
                break;
            }
        }
    }

    /* Compute weighted R^2 */
    double sst = 0.0;
    for (int i = 0; i < npts; i++)
    {
        const double w = pts[i].weight;
        if (pts[i].use_coherent)
        {
            sst += w * (pts[i].h_re * pts[i].h_re + pts[i].h_im * pts[i].h_im);
        }
        else
        {
            sst += w * pts[i].h_inc * pts[i].h_inc;
        }
    }

    const double f0_f = exp(p[1]);
    const double z_f  = exp(p[2]);
    out->f0_hz    = f0_f;
    out->zeta     = z_f;
    out->q_factor = 0.5 / fmax(z_f, 1.0e-6);
    if (z_f < 0.70710678)
    {
        const double peak = 1.0 / (2.0 * z_f * sqrt(1.0 - z_f * z_f));
        out->peak_db      = 20.0 * log10(fmax(peak, 1.0));
    }
    else
    {
        out->peak_db = 0.0;
    }
    out->dc_gain         = p[0];
    out->tau_us          = (npar == 4) ? (p[3] * 1.0e3) : 0.0;
    out->r2              = 1.0 - cur_sse / fmax(sst, 1.0e-18);
    out->n_pts           = npts;
    out->used_incoherent = (n_inc > 0) ? 1 : 0;
    out->valid           = 1;
    return 0;
}

/* ================================================================
 * 2.  Exact Exposure-Convolved Time-Domain Step Response & Fitter
 * ============================================================= */

double dmpsf_osc_step_phys(double t, double f0_hz, double zeta)
{
    if (t <= 0.0)
    {
        return 0.0;
    }
    const double w0 = 2.0 * M_PI * fmax(f0_hz, 1.0e-3);
    if (zeta < 0.9999)
    {
        const double sr = sqrt(1.0 - zeta * zeta);
        const double wd = w0 * sr;
        const double ex = exp(-zeta * w0 * t);
        return 1.0 - ex * (cos(wd * t) + (zeta / sr) * sin(wd * t));
    }
    else if (zeta <= 1.0001)
    {
        const double x = w0 * t;
        return 1.0 - exp(-x) * (1.0 + x);
    }
    else
    {
        const double sr = sqrt(zeta * zeta - 1.0);
        const double r1 = w0 * (zeta - sr);
        const double r2 = w0 * (zeta + sr);
        return 1.0 - (r2 * exp(-r1 * t) - r1 * exp(-r2 * t)) / (r2 - r1);
    }
}

/**
 * @brief Exact antiderivative S_int(t) = int_0^t s_phys(u) du for analytical boxcar exposure.
 */
static double dmpsf_osc_step_antideriv(double t, double f0_hz, double zeta)
{
    if (t <= 0.0)
    {
        return 0.0;
    }
    const double w0 = 2.0 * M_PI * fmax(f0_hz, 1.0e-3);
    const double s  = zeta * w0;
    if (zeta < 0.9999)
    {
        const double sr = sqrt(1.0 - zeta * zeta);
        const double wd = w0 * sr;
        const double ex = exp(-s * t);
        return t + (ex / (w0 * w0)) *
                       (2.0 * s * cos(wd * t) + ((s * s - wd * wd) / wd) * sin(wd * t)) -
               (2.0 * s) / (w0 * w0);
    }
    else if (zeta <= 1.0001)
    {
        const double x = w0 * t;
        return t + (exp(-x) * (2.0 + x) - 2.0) / w0;
    }
    else
    {
        const double sr = sqrt(zeta * zeta - 1.0);
        const double r1 = w0 * (zeta - sr);
        const double r2 = w0 * (zeta + sr);
        return t + (r2 * (exp(-r1 * t) - 1.0) / r1 - r1 * (exp(-r2 * t) - 1.0) / r2) / (r2 - r1);
    }
}

/**
 * @brief Exposure-averaged 2nd-order step response over [t - texp_s, t] with causal delay tau_s.
 */
static double dmpsf_osc_step_obs(
    double t,
    double texp_s,
    double g0,
    double f0_hz,
    double zeta,
    double tau_s)
{
    if (texp_s <= 1.0e-9)
    {
        return g0 * dmpsf_osc_step_phys(t - tau_s, f0_hz, zeta);
    }
    const double a = dmpsf_osc_step_antideriv(t - tau_s, f0_hz, zeta);
    const double b = dmpsf_osc_step_antideriv(t - texp_s - tau_s, f0_hz, zeta);
    return g0 * (a - b) / texp_s;
}

int dmpsf_fit_osc_step(
    const double         *t_sec,
    const double         *s_obs,
    int                   nt,
    double                texp_s,
    dmpsf_vib_mode_fit_t *out)
{
    memset(out, 0, sizeof(*out));
    if (nt < 6)
    {
        return -1;
    }
    const double t_span = t_sec[nt - 1] - t_sec[0];
    const double dt     = (nt > 1) ? ((t_sec[nt - 1] - t_sec[0]) / (double) (nt - 1)) : 1.0e-4;
    const double f_lo   = fmax(1.0 / fmax(t_span, 1.0e-3), 30.0);
    const double f_hi   = fmin(0.45 / fmax(dt, 1.0e-6), 8000.0);

    /* Coarse grid over (f0, zeta, tau) with exact linear g0 */
    const int    n_f0 = 36, n_z = 10, n_tau = 9;
    const double lf0 = log(f_lo), lf1 = log(fmax(f_hi, f_lo * 2.0));
    const double lz0 = log(0.01), lz1 = log(1.2);
    const double tau_hi = fmin(0.25 * t_span, 2.5e-3);

    double best_sse = 1.0e300;
    double best_g0 = 1.0, best_f0 = 500.0, best_z = 0.1, best_tau = 0.0;
    for (int jf = 0; jf < n_f0; jf++)
    {
        const double f0 = exp(lf0 + (lf1 - lf0) * (double) jf / (double) (n_f0 - 1));
        for (int jz = 0; jz < n_z; jz++)
        {
            const double z = exp(lz0 + (lz1 - lz0) * (double) jz / (double) (n_z - 1));
            for (int jt = 0; jt < n_tau; jt++)
            {
                const double tau = tau_hi * (double) jt / (double) (n_tau - 1);
                double       num = 0.0, den = 0.0;
                for (int k = 0; k < nt; k++)
                {
                    const double y = dmpsf_osc_step_obs(t_sec[k], texp_s, 1.0, f0, z, tau);
                    num += y * s_obs[k];
                    den += y * y;
                }
                const double g0  = (den > 1.0e-18) ? (num / den) : 1.0;
                double       sse = 0.0;
                for (int k = 0; k < nt; k++)
                {
                    const double e = dmpsf_osc_step_obs(t_sec[k], texp_s, g0, f0, z, tau) - s_obs[k];
                    sse += e * e;
                }
                if (sse < best_sse)
                {
                    best_sse = sse;
                    best_g0  = g0;
                    best_f0  = f0;
                    best_z   = z;
                    best_tau = tau;
                }
            }
        }
    }

    /* Levenberg-Marquardt polish on [g0, log(f0), log(zeta), tau*1e3] */
    double       p[4]    = { best_g0, log(best_f0), log(best_z), best_tau * 1.0e3 };
    double       cur_sse = best_sse;
    double       lambda  = 1.0e-3;
    const double eps     = 1.0e-6;

    for (int it = 0; it < 60; it++)
    {
        double H[16], gvec[4], dp[4];
        memset(H, 0, sizeof(H));
        memset(gvec, 0, sizeof(gvec));
        const double g0  = p[0];
        const double f0  = exp(p[1]);
        const double z   = exp(p[2]);
        const double tau = p[3] * 1.0e-3;

        for (int k = 0; k < nt; k++)
        {
            const double y0 = dmpsf_osc_step_obs(t_sec[k], texp_s, g0, f0, z, tau);
            const double e  = y0 - s_obs[k];
            double       j[4];
            for (int c = 0; c < 4; c++)
            {
                double pt[4];
                memcpy(pt, p, sizeof(pt));
                pt[c] += eps;
                const double y1 = dmpsf_osc_step_obs(t_sec[k], texp_s, pt[0], exp(pt[1]),
                                                     exp(pt[2]), pt[3] * 1.0e-3);
                j[c] = (y1 - y0) / eps;
            }
            for (int r = 0; r < 4; r++)
            {
                gvec[r] += j[r] * e;
                for (int c = 0; c < 4; c++) H[r * 4 + c] += j[r] * j[c];
            }
        }

        double A[16], rhs[4];
        for (int r = 0; r < 4; r++)
        {
            rhs[r] = -gvec[r];
            for (int c = 0; c < 4; c++) A[r * 4 + c] = H[r * 4 + c];
            A[r * 4 + r] += lambda * fmax(H[r * 4 + r], 1.0e-6);
        }
        if (dmpsf_solve_nxn(4, A, rhs, dp) != 0)
        {
            lambda *= 10.0;
            continue;
        }
        double pt[4];
        for (int c = 0; c < 4; c++) pt[c] = p[c] + dp[c];
        if (pt[1] < log(5.0)) pt[1] = log(5.0);
        if (pt[1] > log(5.0e4)) pt[1] = log(5.0e4);
        if (pt[2] < log(1.0e-3)) pt[2] = log(1.0e-3);
        if (pt[2] > log(5.0)) pt[2] = log(5.0);
        if (pt[3] < -1.0) pt[3] = -1.0;
        if (pt[3] > 20.0) pt[3] = 20.0;

        double sse1 = 0.0;
        for (int k = 0; k < nt; k++)
        {
            const double e = dmpsf_osc_step_obs(t_sec[k], texp_s, pt[0], exp(pt[1]),
                                                exp(pt[2]), pt[3] * 1.0e-3) - s_obs[k];
            sse1 += e * e;
        }
        if (sse1 < cur_sse)
        {
            const double imp = (cur_sse - sse1) / fmax(cur_sse, 1.0e-18);
            memcpy(p, pt, sizeof(p));
            cur_sse = sse1;
            lambda  = fmax(lambda * 0.3, 1.0e-9);
            if (imp < 1.0e-10) break;
        }
        else
        {
            lambda *= 5.0;
            if (lambda > 1.0e9) break;
        }
    }

    double sst = 0.0, smean = 0.0;
    for (int k = 0; k < nt; k++) smean += s_obs[k];
    smean /= (double) nt;
    for (int k = 0; k < nt; k++) sst += (s_obs[k] - smean) * (s_obs[k] - smean);

    const double f0_f = exp(p[1]);
    const double z_f  = exp(p[2]);
    out->f0_hz    = f0_f;
    out->zeta     = z_f;
    out->q_factor = 0.5 / fmax(z_f, 1.0e-6);
    out->peak_db  = (z_f < 0.70710678)
                        ? (20.0 * log10(fmax(1.0 / (2.0 * z_f * sqrt(1.0 - z_f * z_f)), 1.0)))
                        : 0.0;
    out->dc_gain  = p[0];
    out->tau_us   = p[3] * 1.0e3;
    out->r2       = 1.0 - cur_sse / fmax(sst, 1.0e-18);
    out->n_pts    = nt;
    out->valid    = 1;
    return 0;
}

/* ================================================================
 * 3.  Exact Nonnegative Thin-Plate Dispersion Fitter
 * ============================================================= */

int dmpsf_fit_plate_dispersion(
    const dmpsf_vib_mode_fit_t *fits,
    int                         nfits,
    double                      act_pitch_mm,
    dmpsf_plate_disp_t         *out)
{
    memset(out, 0, sizeof(*out));
    out->act_pitch_mm = (act_pitch_mm > 1.0e-4) ? act_pitch_mm : 1.5;

    double lam[DMPSF_VIB_MAX_MODES];
    double y_w2[DMPSF_VIB_MAX_MODES];
    double y_dm[DMPSF_VIB_MAX_MODES];
    double wt[DMPSF_VIB_MAX_MODES];
    int    n = 0;

    for (int i = 0; i < nfits && n < DMPSF_VIB_MAX_MODES; i++)
    {
        if (!fits[i].valid || fits[i].f0_hz <= 1.0 || fits[i].r2 < 0.25)
        {
            continue;
        }
        /* Require spatial-frequency tagged mode (or DC piston with fx=fy=0 explicitly) */
        const double l_val = fits[i].k_lap;
        if (l_val < 0.0)
        {
            continue;
        }
        const double w0 = 2.0 * M_PI * fits[i].f0_hz;
        lam[n]  = l_val;
        y_w2[n] = w0 * w0;
        y_dm[n] = fits[i].zeta * w0;
        wt[n]   = fmax(fits[i].r2, 0.1);
        n++;
    }
    if (n < 3)
    {
        return -1;
    }

    /* Check distinct lambda spread */
    double lmin = lam[0], lmax = lam[0];
    for (int i = 1; i < n; i++)
    {
        if (lam[i] < lmin) lmin = lam[i];
        if (lam[i] > lmax) lmax = lam[i];
    }
    if (lmax - lmin < 0.15)
    {
        return -2;
    }

    /* Exact 3-variable active-set NNLS for y_w2 = a0 + a1*lam + a2*lam^2, a_j >= 0 */
    double best_a[3]   = { 0.0, 0.0, 0.0 };
    double best_sse_w2 = 1.0e300;
    for (int mask = 1; mask < 8; mask++)
    {
        int idx[3], k = 0;
        for (int j = 0; j < 3; j++)
        {
            if (mask & (1 << j)) idx[k++] = j;
        }
        double A[9], b[3], x[3];
        memset(A, 0, sizeof(A));
        memset(b, 0, sizeof(b));
        for (int i = 0; i < n; i++)
        {
            const double phi[3] = { 1.0, lam[i], lam[i] * lam[i] };
            for (int r = 0; r < k; r++)
            {
                b[r] += wt[i] * phi[idx[r]] * y_w2[i];
                for (int c = 0; c < k; c++)
                {
                    A[r * k + c] += wt[i] * phi[idx[r]] * phi[idx[c]];
                }
            }
        }
        if (dmpsf_solve_nxn(k, A, b, x) != 0)
        {
            continue;
        }
        int    ok   = 1;
        double a[3] = { 0.0, 0.0, 0.0 };
        for (int r = 0; r < k; r++)
        {
            if (x[r] < 0.0) ok = 0;
            a[idx[r]] = x[r];
        }
        if (!ok) continue;
        double sse = 0.0;
        for (int i = 0; i < n; i++)
        {
            const double pred = a[0] + a[1] * lam[i] + a[2] * lam[i] * lam[i];
            const double e    = pred - y_w2[i];
            sse += wt[i] * e * e;
        }
        if (sse < best_sse_w2)
        {
            best_sse_w2 = sse;
            memcpy(best_a, a, sizeof(best_a));
        }
    }

    /* Exact 2-variable NNLS for y_dm = g0 + g2*lam, g_j >= 0 */
    double best_g[2]   = { 0.0, 0.0 };
    double best_sse_dm = 1.0e300;
    for (int mask = 1; mask < 4; mask++)
    {
        int idx[2], k = 0;
        for (int j = 0; j < 2; j++)
        {
            if (mask & (1 << j)) idx[k++] = j;
        }
        double A[4], b[2], x[2];
        memset(A, 0, sizeof(A));
        memset(b, 0, sizeof(b));
        for (int i = 0; i < n; i++)
        {
            const double phi[2] = { 1.0, lam[i] };
            for (int r = 0; r < k; r++)
            {
                b[r] += wt[i] * phi[idx[r]] * y_dm[i];
                for (int c = 0; c < k; c++)
                {
                    A[r * k + c] += wt[i] * phi[idx[r]] * phi[idx[c]];
                }
            }
        }
        if (dmpsf_solve_nxn(k, A, b, x) != 0) continue;
        int    ok   = 1;
        double g[2] = { 0.0, 0.0 };
        for (int r = 0; r < k; r++)
        {
            if (x[r] < 0.0) ok = 0;
            g[idx[r]] = x[r];
        }
        if (!ok) continue;
        double sse = 0.0;
        for (int i = 0; i < n; i++)
        {
            const double e = (g[0] + g[1] * lam[i]) - y_dm[i];
            sse += wt[i] * e * e;
        }
        if (sse < best_sse_dm)
        {
            best_sse_dm = sse;
            memcpy(best_g, g, sizeof(best_g));
        }
    }

    /* R^2 metrics */
    double sw = 0.0, mw = 0.0, md = 0.0;
    for (int i = 0; i < n; i++)
    {
        sw += wt[i];
        mw += wt[i] * y_w2[i];
        md += wt[i] * y_dm[i];
    }
    mw /= fmax(sw, 1.0e-18);
    md /= fmax(sw, 1.0e-18);
    double sst_w = 0.0, sst_d = 0.0;
    for (int i = 0; i < n; i++)
    {
        sst_w += wt[i] * (y_w2[i] - mw) * (y_w2[i] - mw);
        sst_d += wt[i] * (y_dm[i] - md) * (y_dm[i] - md);
    }

    const double p_m   = out->act_pitch_mm * 1.0e-3;
    out->f0_hz         = sqrt(fmax(best_a[0], 0.0)) / (2.0 * M_PI);
    out->wave_c_ms     = p_m * sqrt(fmax(best_a[1], 0.0));
    out->bend_beta_m2s = (p_m * p_m) * sqrt(fmax(best_a[2], 0.0));
    out->damp_g0       = best_g[0];
    out->damp_g2       = best_g[1];
    out->r2_w2         = 1.0 - best_sse_w2 / fmax(sst_w, 1.0e-18);
    out->r2_damp       = 1.0 - best_sse_dm / fmax(sst_d, 1.0e-18);
    out->n_modes_used  = n;
    out->valid         = 1;
    return 0;
}
