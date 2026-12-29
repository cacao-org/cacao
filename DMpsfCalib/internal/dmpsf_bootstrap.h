// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    dmpsf_bootstrap.h
 * @brief   Stages 0-2 analytic bootstrap: frame QA/classification, speckle geometry M, and MTF IF fit
 *
 * Operates cleanly on both structured telemetry from dmpsfacq (with frame_meta.fits) and
 * generic untagged synchronized (dm_cube.fits, psf_cube.fits) datasets:
 *   - Stage 0: Auto-classifies untagged DM probes (ref, tip-tilt, sine, defocus, sparse),
 *              builds reference PSF, locates optical axis s0 and PSF core FWHM.
 *   - Stage 1: Isolates 4-phase / 2-phase / single-phase conjugate speckle pairs using the
 *              centrosymmetric minimum map, resolves inter-frequency sign ambiguity across
 *              arbitrary rotation/parity/anamorphism, fits affine M via Huber IRLS, and
 *              breaks global sign + estimates photometry-independent gamma_TT from tip-tilt.
 *   - Stage 2: Aperture-integrated speckle photometry (chromatic-smearing immune) + exact
 *              Bessel J1(alpha) Newton inversion -> empirical 2D MTF -> anisotropic Gaussian
 *              (sig_x, sig_y, theta) and global DC gain gamma_MTF.
 */

#ifndef DMPSF_BOOTSTRAP_H
#define DMPSF_BOOTSTRAP_H

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "dmpsf_types.h"
#include "dmpsf_physics.h"
#include "dmpsf_io.h"

#ifndef M_PI
#    define M_PI 3.14159265358979323846
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    double s0_x;
    double s0_y;
    double M[4];
    double rc_x;
    double rc_y;
    double core_fwhm_px;
    double est_pup_diam_act;
    double gamma_tt;
    double gamma_mtf;
    double gamma_init;
    double sig_x;
    double sig_y;
    double theta;
    double speckle_rms_px;
    int    n_sine_groups;
    int    n_tt_frames;
    int    ok;
} dmpsf_bootstrap_res_t;

/* ================================================================
 * 1.  Small Linear Algebra & Centroiding Helpers
 * ============================================================= */

static inline int dmpsf_solve_nxn(int n, double *A, double *b, double *x)
{
    double M[8][9];
    if (n <= 0 || n > 8)
    {
        return -1;
    }
    for (int i = 0; i < n; i++)
    {
        for (int j = 0; j < n; j++)
        {
            M[i][j] = A[i * n + j];
        }
        M[i][n] = b[i];
    }
    for (int col = 0; col < n; col++)
    {
        int    piv = col;
        double am  = fabs(M[col][col]);
        for (int r = col + 1; r < n; r++)
        {
            double v = fabs(M[r][col]);
            if (v > am)
            {
                am  = v;
                piv = r;
            }
        }
        if (am < 1.0e-15)
        {
            return -2;
        }
        if (piv != col)
        {
            for (int j = col; j <= n; j++)
            {
                double tmp  = M[col][j];
                M[col][j]   = M[piv][j];
                M[piv][j]   = tmp;
            }
        }
        const double invp = 1.0 / M[col][col];
        for (int r = col + 1; r < n; r++)
        {
            const double f = M[r][col] * invp;
            for (int j = col; j <= n; j++)
            {
                M[r][j] -= f * M[col][j];
            }
        }
    }
    for (int i = n - 1; i >= 0; i--)
    {
        double s = M[i][n];
        for (int j = i + 1; j < n; j++)
        {
            s -= M[i][j] * x[j];
        }
        x[i] = s / M[i][i];
    }
    return 0;
}

/**
 * @brief Iterative Gaussian-weighted sub-pixel centroid & aperture flux around (cx_est, cy_est).
 */
static inline double dmpsf_gauss_centroid(
    const double *img,
    uint32_t      nx,
    uint32_t      ny,
    double        cx_est,
    double        cy_est,
    int           rad,
    double        sig_w,
    double       *out_cx,
    double       *out_cy)
{
    double cx  = cx_est;
    double cy  = cy_est;
    int    ix0 = (int) llround(cx);
    int    iy0 = (int) llround(cy);

    int x0 = ix0 - rad;
    int x1 = ix0 + rad;
    int y0 = iy0 - rad;
    int y1 = iy0 + rad;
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

    double tot_pos = 0.0;
    for (int y = y0; y <= y1; y++)
    {
        for (int x = x0; x <= x1; x++)
        {
            double v = img[(size_t) y * nx + (size_t) x];
            if (v > 0.0)
            {
                tot_pos += v;
            }
        }
    }

    const double inv2s2 = 0.5 / (sig_w * sig_w);
    for (int it = 0; it < 10; it++)
    {
        double sw = 0.0, sx = 0.0, sy = 0.0;
        for (int y = y0; y <= y1; y++)
        {
            const double dy = (double) y - cy;
            for (int x = x0; x <= x1; x++)
            {
                const double v = img[(size_t) y * nx + (size_t) x];
                if (v <= 0.0)
                {
                    continue;
                }
                const double dx = (double) x - cx;
                const double g  = exp(-(dx * dx + dy * dy) * inv2s2);
                const double w  = v * g;
                sw += w;
                sx += w * (double) x;
                sy += w * (double) y;
            }
        }
        if (sw <= 1.0e-18)
        {
            break;
        }
        cx = sx / sw;
        cy = sy / sw;
    }

    *out_cx = cx;
    *out_cy = cy;
    return tot_pos;
}

/**
 * @brief Invert J1(alpha) = y for alpha in [0, 1.84] via damped Newton iterations.
 */
static inline double dmpsf_inv_j1(double y)
{
    if (y <= 0.0)
    {
        return 0.0;
    }
    if (y >= 0.5818)
    {
        return 1.841;
    }
    double a = 2.0 * y;
    if (a > 1.7)
    {
        a = 1.7;
    }
    for (int it = 0; it < 12; it++)
    {
        const double f  = j1(a) - y;
        const double df = j0(a) - ((a > 1.0e-8) ? (j1(a) / a) : 0.5);
        if (fabs(df) < 1.0e-10)
        {
            break;
        }
        double da = -f / df;
        a += da;
        if (a < 0.0)
        {
            a = 0.0;
        }
        if (a > 1.84)
        {
            a = 1.84;
        }
        if (fabs(da) < 1.0e-11)
        {
            break;
        }
    }
    return a;
}

/* ================================================================
 * 2.  Stage 0: Auto-Classify Untagged DM Frames
 * ============================================================= */

static inline void dmpsf_auto_classify_frames(dmpsf_tlm_t *t)
{
    const uint32_t dmx  = t->dmx;
    const uint32_t dmy  = t->dmy;
    const uint32_t nact = dmx * dmy;
    const double   cx   = 0.5 * (double) (dmx - 1u);
    const double   cy   = 0.5 * (double) (dmy - 1u);

    double max_rms = 0.0;
    for (uint32_t k = 0; k < t->nframes; k++)
    {
        const float *u  = t->dm_cube + (size_t) k * nact;
        double       s2 = 0.0;
        for (uint32_t i = 0; i < nact; i++)
        {
            s2 += (double) u[i] * (double) u[i];
        }
        double rms = sqrt(s2 / (double) nact);
        if (rms > max_rms)
        {
            max_rms = rms;
        }
    }

    /* Precompute basis norms for plane + quadratic fit on DM grid */
    double sx2 = 0.0, sy2 = 0.0, sr4 = 0.0, sr2 = 0.0;
    for (uint32_t iy = 0; iy < dmy; iy++)
    {
        const double y = (double) iy - cy;
        for (uint32_t ix = 0; ix < dmx; ix++)
        {
            const double x = (double) ix - cx;
            const double r2 = x * x + y * y;
            sx2 += x * x;
            sy2 += y * y;
            sr2 += r2;
            sr4 += r2 * r2;
        }
    }
    const double r2_mean = sr2 / (double) nact;
    const double r2_var  = sr4 - (double) nact * r2_mean * r2_mean;

    for (uint32_t k = 0; k < t->nframes; k++)
    {
        if (t->has_meta_file && t->meta[k].probe_type != DMPSF_PROBE_UNKNOWN)
        {
            continue;
        }
        const float *u = t->dm_cube + (size_t) k * nact;
        double mean = 0.0, energy = 0.0;
        for (uint32_t i = 0; i < nact; i++)
        {
            mean += (double) u[i];
        }
        mean /= (double) nact;
        double dot_x = 0.0, dot_y = 0.0, dot_r2 = 0.0;
        for (uint32_t iy = 0; iy < dmy; iy++)
        {
            const double y = (double) iy - cy;
            for (uint32_t ix = 0; ix < dmx; ix++)
            {
                const double x  = (double) ix - cx;
                const double du = (double) u[iy * dmx + ix] - mean;
                energy += du * du;
                dot_x  += du * x;
                dot_y  += du * y;
                dot_r2 += du * ((x * x + y * y) - r2_mean);
            }
        }
        const double rms = sqrt(energy / (double) nact);
        if (rms < 1.0e-5 * fmax(max_rms, 1.0e-6))
        {
            t->meta[k].probe_type = DMPSF_PROBE_REF;
            t->meta[k].amp        = 0.0;
            continue;
        }

        const double gx     = dot_x / sx2;
        const double gy     = dot_y / sy2;
        const double e_lin  = gx * gx * sx2 + gy * gy * sy2;
        if (e_lin > 0.96 * energy)
        {
            t->meta[k].probe_type = DMPSF_PROBE_TIPTILT;
            t->meta[k].fx         = gx;
            t->meta[k].fy         = gy;
            t->meta[k].amp        = hypot(gx, gy);
            continue;
        }

        const double c_def = (r2_var > 1.0e-12) ? (dot_r2 / r2_var) : 0.0;
        const double e_def = c_def * c_def * r2_var;
        if (e_def > 0.90 * energy)
        {
            t->meta[k].probe_type = DMPSF_PROBE_DEFOCUS;
            t->meta[k].amp        = c_def;
            continue;
        }

        /* 2D DFT search on half-plane fy >= 0 to detect pure sinusoidal probes */
        const int    nf       = 33; /* step 0.03 cyc/act, refined locally */
        double       best_p   = 0.0;
        double       best_fx  = 0.0, best_fy = 0.0, best_re = 0.0, best_im = 0.0;
        for (int jfy = 0; jfy <= nf / 2; jfy++)
        {
            const double fy = 0.49 * (double) jfy / (double) (nf / 2);
            for (int jfx = -(nf / 2); jfx <= (nf / 2); jfx++)
            {
                if (jfy == 0 && jfx <= 0)
                {
                    continue;
                }
                const double fx = 0.49 * (double) jfx / (double) (nf / 2);
                if (hypot(fx, fy) < 0.07)
                {
                    continue;
                }
                double sr = 0.0, si = 0.0;
                for (uint32_t iy = 0; iy < dmy; iy++)
                {
                    const double y = (double) iy - cy;
                    for (uint32_t ix = 0; ix < dmx; ix++)
                    {
                        const double x   = (double) ix - cx;
                        const double du  = (double) u[iy * dmx + ix] - mean;
                        const double ang = 2.0 * M_PI * (fx * x + fy * y);
                        sr += du * cos(ang);
                        si -= du * sin(ang);
                    }
                }
                const double pwr = sr * sr + si * si;
                if (pwr > best_p)
                {
                    best_p  = pwr;
                    best_fx = fx;
                    best_fy = fy;
                    best_re = sr;
                    best_im = si;
                }
            }
        }
        /* Local coordinate refinement around best_fx, best_fy */
        double step = 0.015;
        for (int it = 0; it < 6; it++)
        {
            for (int dyi = -1; dyi <= 1; dyi++)
            {
                for (int dxi = -1; dxi <= 1; dxi++)
                {
                    const double fx = best_fx + dxi * step;
                    const double fy = best_fy + dyi * step;
                    double       sr = 0.0, si = 0.0;
                    for (uint32_t iy = 0; iy < dmy; iy++)
                    {
                        const double y = (double) iy - cy;
                        for (uint32_t ix = 0; ix < dmx; ix++)
                        {
                            const double x   = (double) ix - cx;
                            const double du  = (double) u[iy * dmx + ix] - mean;
                            const double ang = 2.0 * M_PI * (fx * x + fy * y);
                            sr += du * cos(ang);
                            si -= du * sin(ang);
                        }
                    }
                    const double pwr = sr * sr + si * si;
                    if (pwr > best_p)
                    {
                        best_p  = pwr;
                        best_fx = fx;
                        best_fy = fy;
                        best_re = sr;
                        best_im = si;
                    }
                }
            }
            step *= 0.5;
        }
        const double amp_est = 2.0 * sqrt(best_p) / (double) nact;
        const double e_sine  = 0.5 * amp_est * amp_est * (double) nact;
        if (e_sine > 0.72 * energy)
        {
            t->meta[k].probe_type = DMPSF_PROBE_SINE;
            t->meta[k].fx         = best_fx;
            t->meta[k].fy         = best_fy;
            t->meta[k].phase_rad  = atan2(-best_im, best_re);
            t->meta[k].amp        = amp_est;
        }
        else
        {
            t->meta[k].probe_type = DMPSF_PROBE_SPARSE;
            t->meta[k].amp        = rms;
        }
    }
}

/* ================================================================
 * 3.  Stages 1-2: Analytic Geometry, Tip-Tilt Sign & MTF IF Fit
 * ============================================================= */

typedef struct
{
    double fx;
    double fy;
    double amp;
    double ds_x;
    double ds_y;
    double mid_x;
    double mid_y;
    double spk_ratio;
    double j0_sq;
    double snr_w;
    int    sign;
    int    n_phases;
    int    valid;
} dmpsf_sine_grp_t;

static inline int dmpsf_cmp_double_asc(const void *a, const void *b)
{
    const double da = *(const double *) a;
    const double db = *(const double *) b;
    return (da < db) ? -1 : ((da > db) ? 1 : 0);
}

/**
 * @brief Robustly estimate a constant camera bias / sky pedestal from the 2-pixel outer rim.
 *
 * Returns 0.0 for dark-subtracted frames (zero-mean readout noise or faint Airy wings) and
 * recovers positive camera pedestals (e.g., bias_adu = 100) without clipping real PSF flux.
 */
static inline double dmpsf_estimate_frame_bg(const float *fr, uint32_t camx, uint32_t camy)
{
    if (camx < 8u || camy < 8u)
    {
        return 0.0;
    }
    const size_t max_b = 4u * ((size_t) camx + (size_t) camy);
    double      *vals  = (double *) malloc(max_b * sizeof(double));
    double      *devs  = (double *) malloc(max_b * sizeof(double));
    if (!vals || !devs)
    {
        free(vals);
        free(devs);
        return 0.0;
    }
    size_t n    = 0;
    double peak = -1.0e30;
    for (uint32_t y = 0; y < camy; y++)
    {
        const int by = (y < 2u || y + 2u >= camy) ? 1 : 0;
        for (uint32_t x = 0; x < camx; x++)
        {
            const double v = (double) fr[(size_t) y * camx + x];
            if (v > peak)
            {
                peak = v;
            }
            if (by || x < 2u || x + 2u >= camx)
            {
                vals[n++] = v;
            }
        }
    }
    double bg = 0.0;
    if (n >= 16u)
    {
        qsort(vals, n, sizeof(double), dmpsf_cmp_double_asc);
        const double med = vals[n / 2u];
        for (size_t i = 0; i < n; i++)
        {
            devs[i] = fabs(vals[i] - med);
        }
        qsort(devs, n, sizeof(double), dmpsf_cmp_double_asc);
        const double mad = devs[n / 2u];
        if (med > 0.0 && med < 0.85 * peak && med > 3.0 * mad)
        {
            bg = med;
        }
    }
    free(vals);
    free(devs);
    return bg;
}

static inline int dmpsf_run_bootstrap(
    dmpsf_tlm_t           *t,
    double                 lambda_um,
    double                 bw_frac,
    double                 dm_sign,
    dmpsf_bootstrap_res_t *res)
{
    memset(res, 0, sizeof(*res));
    dmpsf_auto_classify_frames(t);

    const uint32_t camx   = t->camx;
    const uint32_t camy   = t->camy;
    const size_t   npix_c = (size_t) camx * (size_t) camy;

    /* 1. Compute background-subtracted, flux-normalized reference PSF */
    double *psf_ref  = (double *) calloc(npix_c, sizeof(double));
    double *frame_f  = (double *) calloc(t->nframes, sizeof(double));
    double *frame_bg = (double *) calloc(t->nframes, sizeof(double));
    if (!psf_ref || !frame_f || !frame_bg)
    {
        free(psf_ref);
        free(frame_f);
        free(frame_bg);
        return -1;
    }

    int n_ref = 0;
    for (uint32_t k = 0; k < t->nframes; k++)
    {
        const float *fr  = t->psf_cube + (size_t) k * npix_c;
        const double bgk = dmpsf_estimate_frame_bg(fr, camx, camy);
        frame_bg[k]      = bgk;
        double s         = 0.0;
        for (size_t i = 0; i < npix_c; i++)
        {
            const double v = (double) fr[i] - bgk;
            if (v > 0.0)
            {
                s += v;
            }
        }
        frame_f[k] = (s > 1.0e-12) ? s : 1.0;
        if (t->meta[k].probe_type == DMPSF_PROBE_REF)
        {
            const double inv = 1.0 / frame_f[k];
            for (size_t i = 0; i < npix_c; i++)
            {
                psf_ref[i] += ((double) fr[i] - bgk) * inv;
            }
            n_ref++;
        }
    }
    if (n_ref == 0)
    {
        /* Fallback: average all frames to locate core */
        for (uint32_t k = 0; k < t->nframes; k++)
        {
            const float *fr  = t->psf_cube + (size_t) k * npix_c;
            const double bgk = frame_bg[k];
            const double inv = 1.0 / frame_f[k];
            for (size_t i = 0; i < npix_c; i++)
            {
                psf_ref[i] += ((double) fr[i] - bgk) * inv;
            }
        }
        n_ref = (int) t->nframes;
    }
    for (size_t i = 0; i < npix_c; i++)
    {
        psf_ref[i] /= (double) n_ref;
    }

    /* Locate initial optical axis s0 from peak of psf_ref */
    size_t pmax = 0;
    double vmax = -1.0;
    for (size_t i = 0; i < npix_c; i++)
    {
        if (psf_ref[i] > vmax)
        {
            vmax = psf_ref[i];
            pmax = i;
        }
    }
    double s0x_init = (double) (pmax % camx);
    double s0y_init = (double) (pmax / camx);

    /* Estimate PSF core FWHM from area above half-maximum around peak */
    int n_hm = 0;
    for (int dy = -12; dy <= 12; dy++)
    {
        int yy = (int) s0y_init + dy;
        if (yy < 0 || yy >= (int) camy)
        {
            continue;
        }
        for (int dx = -12; dx <= 12; dx++)
        {
            int xx = (int) s0x_init + dx;
            if (xx < 0 || xx >= (int) camx)
            {
                continue;
            }
            if (psf_ref[(size_t) yy * camx + (size_t) xx] >= 0.5 * vmax)
            {
                n_hm++;
            }
        }
    }
    const double fwhm = fmax(1.8, 2.0 * sqrt((double) n_hm / M_PI));
    const int    rad_c = (int) ceil(fmax(4.0, 1.8 * fwhm));
    const double sig_c = fmax(1.2, 0.65 * fwhm);
    double       s0x   = s0x_init;
    double       s0y   = s0y_init;
    const double f_ref_core = dmpsf_gauss_centroid(psf_ref, camx, camy, s0x_init, s0y_init, rad_c, sig_c, &s0x, &s0y);
    res->s0_x         = s0x;
    res->s0_y         = s0y;
    res->core_fwhm_px = fwhm;

    /* 2. Group SINE probes by (fx, fy, amp) and detect conjugate speckle pairs */
    dmpsf_sine_grp_t *grps  = (dmpsf_sine_grp_t *) calloc(t->nframes, sizeof(dmpsf_sine_grp_t));
    int              *used  = (int *) calloc(t->nframes, sizeof(int));
    double           *avg_i = (double *) calloc(npix_c, sizeof(double));
    double           *diff  = (double *) calloc(npix_c, sizeof(double));
    if (!grps || !used || !avg_i || !diff)
    {
        free(psf_ref);
        free(frame_f);
        free(frame_bg);
        free(grps);
        free(used);
        free(avg_i);
        free(diff);
        return -2;
    }

    int ngrp = 0;
    for (uint32_t k = 0; k < t->nframes; k++)
    {
        if (used[k] || t->meta[k].probe_type != DMPSF_PROBE_SINE)
        {
            continue;
        }
        const double fx0 = t->meta[k].fx;
        const double fy0 = t->meta[k].fy;
        const double a0  = t->meta[k].amp;
        if (hypot(fx0, fy0) < 0.05 || a0 <= 1.0e-7)
        {
            used[k] = 1;
            continue;
        }

        memset(avg_i, 0, npix_c * sizeof(double));
        int cnt = 0;
        for (uint32_t j = k; j < t->nframes; j++)
        {
            if (used[j] || t->meta[j].probe_type != DMPSF_PROBE_SINE)
            {
                continue;
            }
            const int same_pos = (fabs(t->meta[j].fx - fx0) < 2.0e-3 &&
                                  fabs(t->meta[j].fy - fy0) < 2.0e-3);
            const int same_neg = (fabs(t->meta[j].fx + fx0) < 2.0e-3 &&
                                  fabs(t->meta[j].fy + fy0) < 2.0e-3);
            if ((same_pos || same_neg) && fabs(t->meta[j].amp - a0) <= 0.05 * a0)
            {
                const float *fr  = t->psf_cube + (size_t) j * npix_c;
                const double bgj = frame_bg[j];
                const double inv = 1.0 / frame_f[j];
                for (size_t i = 0; i < npix_c; i++)
                {
                    avg_i[i] += ((double) fr[i] - bgj) * inv;
                }
                used[j] = 1;
                cnt++;
            }
        }
        for (size_t i = 0; i < npix_c; i++)
        {
            avg_i[i] /= (double) cnt;
        }

        /* Estimate core attenuation J0^2 and isolate speckles */
        double ctmp_x = s0x, ctmp_y = s0y;
        const double f_att = dmpsf_gauss_centroid(avg_i, camx, camy, s0x, s0y, rad_c, sig_c, &ctmp_x, &ctmp_y);
        double j0_sq = (f_ref_core > 1.0e-15) ? (f_att / f_ref_core) : 1.0;
        if (j0_sq > 1.0)
        {
            j0_sq = 1.0;
        }
        if (j0_sq < 0.05)
        {
            j0_sq = 0.05;
        }
        for (size_t i = 0; i < npix_c; i++)
        {
            diff[i] = avg_i[i] - j0_sq * psf_ref[i];
        }

        /* Centrosymmetric conjugate-pair search: maximize min(D(s0+ds), D(s0-ds)) */
        const double r_excl = fmax(4.5, 2.2 * fwhm);
        const int    margin = 3;
        double       best_s = 0.0;
        int          bx = -1, by = -1;
        for (int y = margin; y < (int) camy - margin; y++)
        {
            const double dy = (double) y - s0y;
            const int    ym = (int) llround(s0y - dy);
            if (ym < margin || ym >= (int) camy - margin)
            {
                continue;
            }
            for (int x = margin; x < (int) camx - margin; x++)
            {
                const double dx = (double) x - s0x;
                /* Half-plane filter to avoid visiting both sides redundantly */
                if (dy < 0.0 || (dy == 0.0 && dx <= 0.0))
                {
                    continue;
                }
                if (hypot(dx, dy) < r_excl)
                {
                    continue;
                }
                const int xm = (int) llround(s0x - dx);
                if (xm < margin || xm >= (int) camx - margin)
                {
                    continue;
                }
                /* 3x3 smoothed symmetric score to suppress single-pixel noise */
                double vp = 0.0, vm = 0.0;
                for (int ky = -1; ky <= 1; ky++)
                {
                    for (int kx = -1; kx <= 1; kx++)
                    {
                        vp += diff[(size_t) (y + ky) * camx + (size_t) (x + kx)];
                        vm += diff[(size_t) (ym + ky) * camx + (size_t) (xm + kx)];
                    }
                }
                const double sc = fmin(vp, vm);
                if (sc > best_s)
                {
                    best_s = sc;
                    bx     = x;
                    by     = y;
                }
            }
        }

        if (bx < 0 || best_s <= 1.0e-7)
        {
            continue;
        }

        const double xm_est = 2.0 * s0x - (double) bx;
        const double ym_est = 2.0 * s0y - (double) by;
        const double dist   = hypot((double) bx - s0x, (double) by - s0y);
        const int    rad_s  = (int) ceil(fmax((double) rad_c, 0.6 * bw_frac * dist + 1.5 * fwhm));
        const double sig_s  = fmax(1.0, 0.48 * fwhm);
        double       spx = (double) bx, spy = (double) by;
        double       smx = xm_est, smy = ym_est;
        const double fp = dmpsf_gauss_centroid(diff, camx, camy, spx, spy, rad_s, sig_s, &spx, &spy);
        const double fm = dmpsf_gauss_centroid(diff, camx, camy, smx, smy, rad_s, sig_s, &smx, &smy);

        dmpsf_sine_grp_t *g = &grps[ngrp];
        g->fx        = fx0;
        g->fy        = fy0;
        g->amp       = a0;
        g->ds_x      = 0.5 * (spx - smx);
        g->ds_y      = 0.5 * (spy - smy);
        g->mid_x     = 0.5 * (spx + smx);
        g->mid_y     = 0.5 * (spy + smy);
        g->spk_ratio = (f_ref_core > 1.0e-15) ? (0.5 * (fp + fm) / f_ref_core) : 0.0;
        g->j0_sq     = j0_sq;
        g->snr_w     = best_s * (double) cnt;
        g->sign      = 1;
        g->n_phases  = cnt;
        g->valid     = (fp > 0.0 && fm > 0.0 && g->spk_ratio > 1.0e-5) ? 1 : 0;
        if (g->valid)
        {
            ngrp++;
        }
    }

    res->n_sine_groups = ngrp;
    if (ngrp < 2)
    {
        free(psf_ref);
        free(frame_f);
        free(frame_bg);
        free(grps);
        free(used);
        free(avg_i);
        free(diff);
        return -3;
    }

    /* 3. Resolve relative signs across frequencies using best non-collinear basis pair */
    int    b1 = 0, b2 = 1;
    double best_basis = -1.0;
    for (int i = 0; i < ngrp; i++)
    {
        for (int j = i + 1; j < ngrp; j++)
        {
            const double cross = fabs(grps[i].fx * grps[j].fy - grps[i].fy * grps[j].fx);
            const double sc    = cross * sqrt(grps[i].snr_w * grps[j].snr_w);
            if (sc > best_basis)
            {
                best_basis = sc;
                b1         = i;
                b2         = j;
            }
        }
    }
    if (best_basis < 1.0e-12)
    {
        free(psf_ref);
        free(frame_f);
        free(frame_bg);
        free(grps);
        free(used);
        free(avg_i);
        free(diff);
        return -4;
    }

    /* Evaluate the two sign hypotheses for basis pair: (b1 -> +, b2 -> +) vs (b1 -> +, b2 -> -) */
    double M_cand[2][4];
    double err_cand[2] = { 0.0, 0.0 };
    const double f1x = grps[b1].fx, f1y = grps[b1].fy;
    const double f2x = grps[b2].fx, f2y = grps[b2].fy;
    const double inv_det_f = 1.0 / (f1x * f2y - f1y * f2x);
    for (int h = 0; h < 2; h++)
    {
        const double s2  = (h == 0) ? 1.0 : -1.0;
        const double d1x = grps[b1].ds_x, d1y = grps[b1].ds_y;
        const double d2x = s2 * grps[b2].ds_x, d2y = s2 * grps[b2].ds_y;
        /* M * [f1, f2] = [d1, d2] => M = [d1, d2] * [f1, f2]^-1 */
        M_cand[h][0] = (d1x * f2y - d2x * f1y) * inv_det_f;
        M_cand[h][1] = (-d1x * f2x + d2x * f1x) * inv_det_f;
        M_cand[h][2] = (d1y * f2y - d2y * f1y) * inv_det_f;
        M_cand[h][3] = (-d1y * f2x + d2y * f1x) * inv_det_f;

        double tot_e = 0.0;
        for (int k = 0; k < ngrp; k++)
        {
            const double px = M_cand[h][0] * grps[k].fx + M_cand[h][1] * grps[k].fy;
            const double py = M_cand[h][2] * grps[k].fx + M_cand[h][3] * grps[k].fy;
            const double ep = hypot(px - grps[k].ds_x, py - grps[k].ds_y);
            const double em = hypot(px + grps[k].ds_x, py + grps[k].ds_y);
            const double emn = fmin(ep, em);
            tot_e += fmin(emn, 5.0); /* clipped robust score */
        }
        err_cand[h] = tot_e;
    }

    const int best_h = (err_cand[0] <= err_cand[1]) ? 0 : 1;
    double    M[4];
    memcpy(M, M_cand[best_h], sizeof(M));

    /* 4. Huber IRLS affine fit for M across all speckle groups */
    for (int it = 0; it < 5; it++)
    {
        double AtA[4] = { 0.0, 0.0, 0.0, 0.0 };
        double Atbx[2] = { 0.0, 0.0 };
        double Atby[2] = { 0.0, 0.0 };
        for (int k = 0; k < ngrp; k++)
        {
            const double px = M[0] * grps[k].fx + M[1] * grps[k].fy;
            const double py = M[2] * grps[k].fx + M[3] * grps[k].fy;
            const double ep = hypot(px - grps[k].ds_x, py - grps[k].ds_y);
            const double em = hypot(px + grps[k].ds_x, py + grps[k].ds_y);
            grps[k].sign    = (ep <= em) ? 1 : -1;
            const double e  = fmin(ep, em);
            const double hw = (e > 0.5) ? (0.5 / e) : 1.0;
            const double w  = grps[k].snr_w * hw;
            const double fx = grps[k].fx, fy = grps[k].fy;
            const double dx = (double) grps[k].sign * grps[k].ds_x;
            const double dy = (double) grps[k].sign * grps[k].ds_y;
            AtA[0]  += w * fx * fx;
            AtA[1]  += w * fx * fy;
            AtA[2]  += w * fx * fy;
            AtA[3]  += w * fy * fy;
            Atbx[0] += w * fx * dx;
            Atbx[1] += w * fy * dx;
            Atby[0] += w * fx * dy;
            Atby[1] += w * fy * dy;
        }
        double detA = AtA[0] * AtA[3] - AtA[1] * AtA[2];
        if (fabs(detA) > 1.0e-18)
        {
            const double inv = 1.0 / detA;
            M[0]             = (AtA[3] * Atbx[0] - AtA[1] * Atbx[1]) * inv;
            M[1]             = (-AtA[2] * Atbx[0] + AtA[0] * Atbx[1]) * inv;
            M[2]             = (AtA[3] * Atby[0] - AtA[1] * Atby[1]) * inv;
            M[3]             = (-AtA[2] * Atby[0] + AtA[0] * Atby[1]) * inv;
        }
    }

    /* Compute speckle astrometry RMS and refine s0 from speckle midpoints */
    double err2 = 0.0, wsum = 0.0, mx = 0.0, my = 0.0;
    for (int k = 0; k < ngrp; k++)
    {
        const double px = M[0] * grps[k].fx + M[1] * grps[k].fy;
        const double py = M[2] * grps[k].fx + M[3] * grps[k].fy;
        const double ex = px - (double) grps[k].sign * grps[k].ds_x;
        const double ey = py - (double) grps[k].sign * grps[k].ds_y;
        const double e  = hypot(ex, ey);
        if (e < 2.0)
        {
            err2 += grps[k].snr_w * (ex * ex + ey * ey);
            mx   += grps[k].snr_w * grps[k].mid_x;
            my   += grps[k].snr_w * grps[k].mid_y;
            wsum += grps[k].snr_w;
        }
    }
    if (wsum > 0.0)
    {
        res->speckle_rms_px = sqrt(err2 / wsum);
        /* Blend reference core centroid and speckle midpoint average */
        res->s0_x           = 0.5 * (s0x + mx / wsum);
        res->s0_y           = 0.5 * (s0y + my / wsum);
    }

    /* 5. Break global sign of M and measure gamma_TT from tip-tilt probes */
    double tt_num = 0.0, tt_den = 0.0;
    int    n_tt = 0;
    for (uint32_t k = 0; k < t->nframes; k++)
    {
        if (t->meta[k].probe_type != DMPSF_PROBE_TIPTILT)
        {
            continue;
        }
        const float *fr  = t->psf_cube + (size_t) k * npix_c;
        const double bgk = frame_bg[k];
        /* Copy to avg_i (double) and locate shifted PSF peak */
        size_t pk = 0;
        double vm = -1.0e30;
        for (size_t i = 0; i < npix_c; i++)
        {
            avg_i[i] = (double) fr[i] - bgk;
            if (avg_i[i] > vm)
            {
                vm = avg_i[i];
                pk = i;
            }
        }
        double tx = (double) (pk % camx), ty = (double) (pk / camx);
        dmpsf_gauss_centroid(avg_i, camx, camy, tx, ty, rad_c, sig_c, &tx, &ty);
        const double dsx = tx - res->s0_x;
        const double dsy = ty - res->s0_y;
        const double gx  = t->meta[k].fx;
        const double gy  = t->meta[k].fy;
        const double vx  = (dm_sign / lambda_um) * (M[0] * gx + M[1] * gy);
        const double vy  = (dm_sign / lambda_um) * (M[2] * gx + M[3] * gy);
        tt_num += vx * dsx + vy * dsy;
        tt_den += vx * vx + vy * vy;
        n_tt++;
    }
    res->n_tt_frames = n_tt;
    if (n_tt > 0 && tt_den > 1.0e-12)
    {
        const double g_signed = tt_num / tt_den;
        if (g_signed < 0.0)
        {
            for (int i = 0; i < 4; i++)
            {
                M[i] = -M[i];
            }
        }
        res->gamma_tt = fabs(g_signed);
    }
    memcpy(res->M, M, sizeof(M));

    /* Estimate pupil diameter in actuators from plate scale / PSF FWHM */
    const double s_M = sqrt(fabs(M[0] * M[3] - M[1] * M[2]));
    double       d_est = 1.028 * s_M / fmax(fwhm, 1.5);
    const double d_min = (double) ((t->dmx < t->dmy) ? t->dmx : t->dmy);
    if (d_est < 0.35 * d_min)
    {
        d_est = 0.75 * d_min;
    }
    if (d_est > 1.05 * d_min)
    {
        d_est = 0.90 * d_min;
    }
    res->est_pup_diam_act = d_est;

    /* 5b. Analytic DM-to-pupil shift rc from defocus centroid shifts:
     *   For u(r) = c * |r|^2, local tilt at pupil center r_c is 2*c*r_c, shifting the defocused
     *   PSF centroid by Delta s = dm_sign * (2 * gamma * c / lambda) * M * r_c. */
    {
        const uint32_t dmx  = t->dmx;
        const uint32_t dmy  = t->dmy;
        const uint32_t nact = dmx * dmy;
        const double   cx_a = 0.5 * (double) (dmx - 1u);
        const double   cy_a = 0.5 * (double) (dmy - 1u);
        double         sr2  = 0.0, sr4 = 0.0;
        for (uint32_t iy = 0; iy < dmy; iy++)
        {
            const double y = (double) iy - cy_a;
            for (uint32_t ix = 0; ix < dmx; ix++)
            {
                const double x  = (double) ix - cx_a;
                const double r2 = x * x + y * y;
                sr2 += r2;
                sr4 += r2 * r2;
            }
        }
        const double r2_m = sr2 / (double) nact;
        const double r2_v = sr4 - (double) nact * r2_m * r2_m;

        double num_x = 0.0, num_y = 0.0, den_c = 0.0;
        for (uint32_t k = 0; k < t->nframes; k++)
        {
            if (t->meta[k].probe_type != DMPSF_PROBE_DEFOCUS)
            {
                continue;
            }
            const float *u = t->dm_cube + (size_t) k * nact;
            double       mu = 0.0, dot = 0.0;
            for (uint32_t i = 0; i < nact; i++) mu += (double) u[i];
            mu /= (double) nact;
            for (uint32_t iy = 0; iy < dmy; iy++)
            {
                const double y = (double) iy - cy_a;
                for (uint32_t ix = 0; ix < dmx; ix++)
                {
                    const double x = (double) ix - cx_a;
                    dot += ((double) u[iy * dmx + ix] - mu) * ((x * x + y * y) - r2_m);
                }
            }
            const double c_def = (r2_v > 1.0e-12) ? (dot / r2_v) : 0.0;
            if (fabs(c_def) < 1.0e-6)
            {
                continue;
            }
            /* Compute full-frame positive centroid of defocused PSF (unbiased by ring shape) */
            const float *fr  = t->psf_cube + (size_t) k * npix_c;
            const double bgk = frame_bg[k];
            double       pk  = 0.0;
            for (size_t i = 0; i < npix_c; i++)
            {
                const double v = (double) fr[i] - bgk;
                if (v > pk) pk = v;
            }
            const double thr = 0.05 * pk;
            double       sw = 0.0, sx = 0.0, sy = 0.0;
            for (uint32_t y = 0; y < camy; y++)
            {
                for (uint32_t x = 0; x < camx; x++)
                {
                    const double v = (double) fr[(size_t) y * camx + x] - bgk;
                    if (v > thr)
                    {
                        sw += v;
                        sx += v * (double) x;
                        sy += v * (double) y;
                    }
                }
            }
            if (sw > 1.0e-12)
            {
                const double dsx = sx / sw - res->s0_x;
                const double dsy = sy / sw - res->s0_y;
                num_x += c_def * dsx;
                num_y += c_def * dsy;
                den_c += c_def * c_def;
            }
        }
        const double g_est = (res->gamma_tt > 1.0e-5) ? res->gamma_tt : 1.0;
        const double detM  = M[0] * M[3] - M[1] * M[2];
        if (den_c > 1.0e-12 && fabs(detM) > 1.0e-9)
        {
            const double slope_x = (num_x / den_c) * (lambda_um / (2.0 * dm_sign * g_est));
            const double slope_y = (num_y / den_c) * (lambda_um / (2.0 * dm_sign * g_est));
            const double inv_det = 1.0 / detM;
            double       rcx     = ( M[3] * slope_x - M[1] * slope_y) * inv_det;
            double       rcy     = (-M[2] * slope_x + M[0] * slope_y) * inv_det;
            if (fabs(rcx) < 0.35 * (double) dmx && fabs(rcy) < 0.35 * (double) dmy)
            {
                res->rc_x = rcx;
                res->rc_y = rcy;
            }
        }
    }

    /* 6. Stage 2: Analytic 2D MTF fit (anisotropic Gaussian IF + gamma_MTF) */
    double A4[16], b4[4], sol4[4];
    memset(A4, 0, sizeof(A4));
    memset(b4, 0, sizeof(b4));
    int n_mtf = 0;
    for (int k = 0; k < ngrp; k++)
    {
        if (grps[k].spk_ratio <= 1.0e-5 || grps[k].spk_ratio >= 0.32)
        {
            continue;
        }
        const double alpha = dmpsf_inv_j1(sqrt(grps[k].spk_ratio));
        const double y_val = (alpha * lambda_um) / (2.0 * M_PI * grps[k].amp);
        if (y_val <= 1.0e-6)
        {
            continue;
        }
        const double ly   = log(y_val);
        const double fx   = grps[k].fx;
        const double fy   = grps[k].fy;
        const double c2pi = -2.0 * M_PI * M_PI;
        const double row[4] = { 1.0, c2pi * fx * fx, 2.0 * c2pi * fx * fy, c2pi * fy * fy };
        const double w = grps[k].snr_w;
        for (int r = 0; r < 4; r++)
        {
            b4[r] += w * row[r] * ly;
            for (int c = 0; c < 4; c++)
            {
                A4[r * 4 + c] += w * row[r] * row[c];
            }
        }
        n_mtf++;
    }

    /* Gentle ridge in case frequencies lack full azimuthal coverage */
    A4[5]  += 1.0e-8;
    A4[10] += 1.0e-6;
    A4[15] += 1.0e-8;

    res->sig_x = dmpsf_coupling_to_sigma(0.15);
    res->sig_y = res->sig_x;
    res->theta = 0.0;
    if (n_mtf >= 4 && dmpsf_solve_nxn(4, A4, b4, sol4) == 0)
    {
        res->gamma_mtf = exp(sol4[0]);
        /* Eigendecompose 2x2 symmetric Q = [[qxx, qxy], [qxy, qyy]] */
        const double qxx = sol4[1];
        const double qxy = sol4[2];
        const double qyy = sol4[3];
        const double tr  = qxx + qyy;
        const double df  = qxx - qyy;
        const double rad = hypot(df, 2.0 * qxy);
        double       l1  = 0.5 * (tr + rad);
        double       l2  = 0.5 * (tr - rad);
        if (l1 < 0.06)
        {
            l1 = 0.06;
        }
        if (l2 < 0.06)
        {
            l2 = 0.06;
        }
        if (l1 > 2.25)
        {
            l1 = 2.25;
        }
        if (l2 > 2.25)
        {
            l2 = 2.25;
        }
        res->sig_x = sqrt(l1);
        res->sig_y = sqrt(l2);
        res->theta = 0.5 * atan2(2.0 * qxy, df);
    }
    else if (n_mtf >= 1)
    {
        /* Fallback isotropic gain from median MTF assuming c=0.15 */
        const double sig_def = dmpsf_coupling_to_sigma(0.15);
        double       gs = 0.0, ws = 0.0;
        for (int k = 0; k < ngrp; k++)
        {
            if (grps[k].spk_ratio <= 1.0e-5)
            {
                continue;
            }
            const double alpha = dmpsf_inv_j1(sqrt(grps[k].spk_ratio));
            const double mtf   = exp(-2.0 * M_PI * M_PI * sig_def * sig_def *
                                     (grps[k].fx * grps[k].fx + grps[k].fy * grps[k].fy));
            gs += grps[k].snr_w * (alpha * lambda_um) / (2.0 * M_PI * grps[k].amp * fmax(mtf, 0.05));
            ws += grps[k].snr_w;
        }
        if (ws > 0.0)
        {
            res->gamma_mtf = gs / ws;
        }
    }

    if (res->gamma_tt > 1.0e-6 && res->gamma_mtf > 1.0e-6)
    {
        res->gamma_init = 0.5 * (res->gamma_tt + res->gamma_mtf);
    }
    else if (res->gamma_tt > 1.0e-6)
    {
        res->gamma_init = res->gamma_tt;
    }
    else if (res->gamma_mtf > 1.0e-6)
    {
        res->gamma_init = res->gamma_mtf;
    }
    else
    {
        res->gamma_init = 1.0;
    }

    res->ok = 1;
    free(psf_ref);
    free(frame_f);
    free(frame_bg);
    free(grps);
    free(used);
    free(avg_i);
    free(diff);
    return 0;
}

#ifdef __cplusplus
}
#endif

#endif /* DMPSF_BOOTSTRAP_H */
