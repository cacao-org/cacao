// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

// MILK_CMAKE_MANDATE_LAPACKE
// MILK_CMAKE_REQUEST_BLAS
// MILK_CMAKE_REQUEST_CFITSIO

#ifndef _GNU_SOURCE
#    define _GNU_SOURCE
#endif

/**
 * @file    pywfs_fftcal_optics.c
 * @brief   Pyramid focal masks, GS pupil recovery, BFS island segmentation & fine/coarse operators
 */

#include <fftw3.h>
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "milk_blas_lapacke.h"

#include "pywfs_fftcal_internal.h"

void pywfs_cal_bin_2d_exact(const double *src, int n_in, double *dst, int n_out)
{
    if (n_in == n_out)
    {
        memcpy(dst, src, (size_t) n_in * (size_t) n_in * sizeof(double));
        return;
    }
    double  scale = (double) n_in / (double) n_out;
    double *W     = (double *) calloc((size_t) n_out * (size_t) n_in, sizeof(double));
    double *tmp   = (double *) calloc((size_t) n_out * (size_t) n_in, sizeof(double));
    for (int c = 0; c < n_out; c++)
    {
        double f0 = (double) c * scale;
        double f1 = (double) (c + 1) * scale;
        int    i0 = (int) floor(f0);
        int    i1 = (int) ceil(f1);
        if (i0 < 0) i0 = 0;
        if (i1 > n_in) i1 = n_in;
        for (int i = i0; i < i1; i++)
        {
            double lo = (f0 > (double) i) ? f0 : (double) i;
            double hi = (f1 < (double) (i + 1)) ? f1 : (double) (i + 1);
            if (hi > lo)
            {
                W[(size_t) c * (size_t) n_in + (size_t) i] = (hi - lo) / scale;
            }
        }
    }
    /* tmp = W * src, dst = tmp * W^T */
    cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, n_out, n_in, n_in, 1.0, W, n_in, src,
                n_in, 0.0, tmp, n_in);
    cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasTrans, n_out, n_out, n_in, 1.0, tmp, n_in, W,
                n_in, 0.0, dst, n_out);
    free(W);
    free(tmp);
}

static void pyr_1d_edge_scalar(double u, double alpha, double *re_out, double *im_out)
{
    double au = fabs(u);
    if (au >= 0.5)
    {
        double sh = sin(0.5 * alpha) / (0.5 * alpha);
        *re_out   = sh * cos(alpha * au);
        *im_out   = -sh * sin(alpha * au);
    }
    else
    {
        double cu = cos(alpha * au);
        *re_out   = (2.0 * cu * sin(0.5 * alpha)) / alpha;
        *im_out   = -(2.0 * (1.0 - cu * cos(0.5 * alpha))) / alpha;
    }
}

void pywfs_cal_build_pyramid_mask_2d(int     n_fft,
                                     double  sep_x,
                                     double  sep_y,
                                     double  fstop_frac,
                                     double *re_out,
                                     double *im_out)
{
    int     half    = n_fft / 2;
    double  alpha_x = M_PI * sep_x;
    double  alpha_y = M_PI * sep_y;
    double  fstop   = fstop_frac * (double) n_fft;
    double *tx_re   = (double *) calloc((size_t) n_fft, sizeof(double));
    double *tx_im   = (double *) calloc((size_t) n_fft, sizeof(double));
    double *ty_re   = (double *) calloc((size_t) n_fft, sizeof(double));
    double *ty_im   = (double *) calloc((size_t) n_fft, sizeof(double));

    for (int k = 0; k < n_fft; k++)
    {
        int    ik = (k < half) ? k : (k - n_fft);
        double u  = (double) ik;
        if (fabs(u) <= fstop && ik != -half)
        {
            pyr_1d_edge_scalar(u, alpha_x, &tx_re[k], &tx_im[k]);
            pyr_1d_edge_scalar(u, alpha_y, &ty_re[k], &ty_im[k]);
        }
    }
    for (int ky = 0; ky < n_fft; ky++)
    {
        double yr = ty_re[ky];
        double yi = ty_im[ky];
        for (int kx = 0; kx < n_fft; kx++)
        {
            double xr   = tx_re[kx];
            double xi   = tx_im[kx];
            size_t idx  = (size_t) ky * (size_t) n_fft + (size_t) kx;
            re_out[idx] = yr * xr - yi * xi;
            im_out[idx] = yr * xi + yi * xr;
        }
    }
    free(tx_re);
    free(tx_im);
    free(ty_re);
    free(ty_im);
}

double pywfs_cal_pearson_corr(const double *a, const double *b, size_t n)
{
    double ma = 0.0, mb = 0.0;
    for (size_t i = 0; i < n; i++)
    {
        ma += a[i];
        mb += b[i];
    }
    ma /= (double) n;
    mb /= (double) n;
    double num = 0.0, da = 0.0, db = 0.0;
    for (size_t i = 0; i < n; i++)
    {
        double va = a[i] - ma;
        double vb = b[i] - mb;
        num += va * vb;
        da += va * va;
        db += vb * vb;
    }
    double den = sqrt(da * db);
    return (den > 1e-20) ? (num / den) : 0.0;
}

static uint64_t rng_next(uint64_t *s)
{
    uint64_t x = *s;
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    *s = x;
    return x * 2685821657736338717ULL;
}

static double rng_uniform_pm_pi(uint64_t *s)
{
    double u = (double) (rng_next(s) >> 11) * (1.0 / 9007199254740992.0);
    return (2.0 * u - 1.0) * M_PI;
}

void pywfs_cal_ew_to_icamera(const fftw_complex *ew, int n_f, int osamp, double *i_cam)
{
    if (osamp == 2)
    {
        const int n_cam = n_f / 2;
        for (int yc = 0; yc < n_cam; yc++)
        {
            for (int xc = 0; xc < n_cam; xc++)
            {
                size_t i00 = (size_t) (2 * yc) * (size_t) n_f + (size_t) (2 * xc);
                size_t i01 = i00 + 1u;
                size_t i10 = i00 + (size_t) n_f;
                size_t i11 = i10 + 1u;
                i_cam[(size_t) yc * (size_t) n_cam + (size_t) xc] =
                    (ew[i00][0] * ew[i00][0] + ew[i00][1] * ew[i00][1]) +
                    (ew[i01][0] * ew[i01][0] + ew[i01][1] * ew[i01][1]) +
                    (ew[i10][0] * ew[i10][0] + ew[i10][1] * ew[i10][1]) +
                    (ew[i11][0] * ew[i11][0] + ew[i11][1] * ew[i11][1]);
            }
        }
    }
    else
    {
        const size_t n2 = (size_t) n_f * (size_t) n_f;
        for (size_t i = 0; i < n2; i++)
        {
            i_cam[i] = ew[i][0] * ew[i][0] + ew[i][1] * ew[i][1];
        }
    }
}

void pywfs_cal_dew_to_dicamera(const fftw_complex *ew0,
                               const fftw_complex *dew,
                               const double       *pg_f,
                               int                 n_f,
                               int                 osamp,
                               double             *di_cam)
{
    if (osamp == 2)
    {
        const int n_cam = n_f / 2;
        for (int yc = 0; yc < n_cam; yc++)
        {
            for (int xc = 0; xc < n_cam; xc++)
            {
                size_t c   = (size_t) yc * (size_t) n_cam + (size_t) xc;
                size_t i00 = (size_t) (2 * yc) * (size_t) n_f + (size_t) (2 * xc);
                size_t i01 = i00 + 1u;
                size_t i10 = i00 + (size_t) n_f;
                size_t i11 = i10 + 1u;
                double s =
                    (ew0[i00][0] * dew[i00][0] + ew0[i00][1] * dew[i00][1]) +
                    (ew0[i01][0] * dew[i01][0] + ew0[i01][1] * dew[i01][1]) +
                    (ew0[i10][0] * dew[i10][0] + ew0[i10][1] * dew[i10][1]) +
                    (ew0[i11][0] * dew[i11][0] + ew0[i11][1] * dew[i11][1]);
                di_cam[c] = 2.0 * pg_f[c] * s;
            }
        }
    }
    else
    {
        const size_t n2 = (size_t) n_f * (size_t) n_f;
        for (size_t i = 0; i < n2; i++)
        {
            di_cam[i] = 2.0 * pg_f[i] * (ew0[i][0] * dew[i][0] + ew0[i][1] * dew[i][1]);
        }
    }
}

/* Evaluate uncalibrated flat-WF intensity Pearson correlation against wfsref for (sep_x, sep_y) */
static double eval_flat_sep_corr(pywfs_cal_fft_t *fws,
                                 const double    *pup_f,
                                 double           sep_x,
                                 double           sep_y,
                                 double           fstop_frac,
                                 const double    *wr_full)
{
    const int    n_f     = fws->n_f;
    const int    n_wf_f  = fws->n_wf_f;
    const int    pad_f   = fws->pad_f;
    const size_t n_f2    = fws->n_f2;
    const double inv_n2f = fws->inv_n2f;

    pywfs_cal_build_pyramid_mask_2d(n_f, sep_x, sep_y, fstop_frac, fws->mfoc_re_f, fws->mfoc_im_f);
    memset(fws->fb_in, 0, n_f2 * sizeof(fftw_complex));
    for (int y = 0; y < n_wf_f; y++)
    {
        for (int x = 0; x < n_wf_f; x++)
        {
            fws->fb_in[(size_t) (pad_f + y) * (size_t) n_f + (size_t) (pad_f + x)][0] =
                pup_f[(size_t) y * (size_t) n_wf_f + (size_t) x];
        }
    }
    fftw_execute(fws->pf_fwd);
    for (size_t i = 0; i < n_f2; i++)
    {
        double ar         = fws->fb_out[i][0];
        double ai         = fws->fb_out[i][1];
        double mr         = fws->mfoc_re_f[i] * inv_n2f;
        double mi         = fws->mfoc_im_f[i] * inv_n2f;
        fws->fb_out[i][0] = ar * mr - ai * mi;
        fws->fb_out[i][1] = ar * mi + ai * mr;
    }
    fftw_execute(fws->pf_inv);
    pywfs_cal_ew_to_icamera(fws->Ew0_f, n_f, fws->osamp, fws->I0_f_raw);
    return pywfs_cal_pearson_corr(fws->I0_f_raw, wr_full, fws->n_cam2);
}

/* Flat-WF Gerchberg-Saxton empirical entrance-pupil amplitude recovery directly from wfsref.
 * Deconvolves unmodulated/modulated pyramid diffraction rims, central obscuration shifts, and
 * spider shadows using only the exact 2D-FFT pyramid forward/adjoint operator (zero pupil camera
 * and zero pupil shape assumptions). Returns uncalibrated flat-WF Pearson correlation. */
static double gs_reconstruct_pupil_from_wfsref(pywfs_cal_fft_t *fws,
                                               const double    *wr_full,
                                               double           sep_x,
                                               double           sep_y,
                                               double           fstop_frac,
                                               int              n_iter,
                                               double           amp_thr,
                                               double          *pup_out)
{
    const int    n_f     = fws->n_f;
    const int    n_cam   = fws->n_cam;
    const int    osamp   = fws->osamp;
    const int    n_wf_f  = fws->n_wf_f;
    const int    pad_f   = fws->pad_f;
    const size_t n_f2    = fws->n_f2;
    const size_t n_cam2  = fws->n_cam2;
    const int    n_wf2   = n_wf_f * n_wf_f;
    const double inv_n2f = fws->inv_n2f;
    double      *amp_obs = (double *) malloc(n_cam2 * sizeof(double));
    for (size_t i = 0; i < n_cam2; i++)
    {
        amp_obs[i] = sqrt(wr_full[i] > 0.0 ? wr_full[i] : 0.0);
    }

    pywfs_cal_build_pyramid_mask_2d(n_f, sep_x, sep_y, fstop_frac, fws->mfoc_re_f, fws->mfoc_im_f);
    for (int i = 0; i < n_wf2; i++)
    {
        pup_out[i] = 1.0;
    }

    for (int it = 0; it < n_iter; it++)
    {
        /* Forward: Ew0_f = IFFT(M_foc * FFT(pad(pup_out))) */
        memset(fws->fb_in, 0, n_f2 * sizeof(fftw_complex));
        for (int y = 0; y < n_wf_f; y++)
        {
            for (int x = 0; x < n_wf_f; x++)
            {
                fws->fb_in[(size_t) (pad_f + y) * (size_t) n_f + (size_t) (pad_f + x)][0] =
                    pup_out[(size_t) y * (size_t) n_wf_f + (size_t) x];
            }
        }
        fftw_execute(fws->pf_fwd);
        for (size_t i = 0; i < n_f2; i++)
        {
            double ar         = fws->fb_out[i][0];
            double ai         = fws->fb_out[i][1];
            double mr         = fws->mfoc_re_f[i] * inv_n2f;
            double mi         = fws->mfoc_im_f[i] * inv_n2f;
            fws->fb_out[i][0] = ar * mr - ai * mi;
            fws->fb_out[i][1] = ar * mi + ai * mr;
        }
        fftw_execute(fws->pf_inv);

        /* Modulus projection in WFS plane -> Adjoint back to entrance pupil */
        if (osamp == 2)
        {
            for (int yc = 0; yc < n_cam; yc++)
            {
                for (int xc = 0; xc < n_cam; xc++)
                {
                    size_t c   = (size_t) yc * (size_t) n_cam + (size_t) xc;
                    size_t idx[4] = {
                        (size_t) (2 * yc) * (size_t) n_f + (size_t) (2 * xc),
                        (size_t) (2 * yc) * (size_t) n_f + (size_t) (2 * xc + 1),
                        (size_t) (2 * yc + 1) * (size_t) n_f + (size_t) (2 * xc),
                        (size_t) (2 * yc + 1) * (size_t) n_f + (size_t) (2 * xc + 1),
                    };
                    double e2 = 0.0;
                    for (int k = 0; k < 4; k++)
                    {
                        double er = fws->Ew0_f[idx[k]][0];
                        double ei = fws->Ew0_f[idx[k]][1];
                        e2 += er * er + ei * ei;
                    }
                    double mag = sqrt(e2);
                    double sc  = (mag > 1e-12) ? (amp_obs[c] / mag) : 0.0;
                    for (int k = 0; k < 4; k++)
                    {
                        fws->fb_in[idx[k]][0] = fws->Ew0_f[idx[k]][0] * sc;
                        fws->fb_in[idx[k]][1] = fws->Ew0_f[idx[k]][1] * sc;
                    }
                }
            }
        }
        else
        {
            for (size_t i = 0; i < n_f2; i++)
            {
                double er  = fws->Ew0_f[i][0];
                double ei  = fws->Ew0_f[i][1];
                double mag = hypot(er, ei);
                if (mag > 1e-12)
                {
                    double sc        = amp_obs[i] / mag;
                    fws->fb_in[i][0] = er * sc;
                    fws->fb_in[i][1] = ei * sc;
                }
                else
                {
                    fws->fb_in[i][0] = 0.0;
                    fws->fb_in[i][1] = 0.0;
                }
            }
        }
        fftw_execute(fws->pf_fwd);
        for (size_t i = 0; i < n_f2; i++)
        {
            double ar         = fws->fb_out[i][0];
            double ai         = fws->fb_out[i][1];
            double mr         = fws->mfoc_re_f[i] * inv_n2f;
            double mi         = -fws->mfoc_im_f[i] * inv_n2f;
            fws->fb_out[i][0] = ar * mr - ai * mi;
            fws->fb_out[i][1] = ar * mi + ai * mr;
        }
        fftw_execute(fws->pf_inv);

        /* Real non-negative pupil projection */
        for (int y = 0; y < n_wf_f; y++)
        {
            for (int x = 0; x < n_wf_f; x++)
            {
                double v =
                    fws->Ew0_f[(size_t) (pad_f + y) * (size_t) n_f + (size_t) (pad_f + x)][0];
                pup_out[(size_t) y * (size_t) n_wf_f + (size_t) x] = (v > 0.0) ? v : 0.0;
            }
        }
    }
    free(amp_obs);

    /* Normalize by bright interior median (>0.5*max), clip to [0, 1], suppress exterior ringing */
    double pmax = 0.0;
    for (int i = 0; i < n_wf2; i++)
    {
        if (pup_out[i] > pmax) pmax = pup_out[i];
    }
    if (pmax > 1e-18)
    {
        double *bright = (double *) malloc((size_t) n_wf2 * sizeof(double));
        int     nb     = 0;
        for (int i = 0; i < n_wf2; i++)
        {
            if (pup_out[i] > 0.5 * pmax) bright[nb++] = pup_out[i];
        }
        double norm = pmax;
        if (nb > 0)
        {
            qsort(bright, (size_t) nb, sizeof(double), pywfs_cal_cmp_double);
            norm = bright[nb / 2];
        }
        free(bright);
        double inv = 1.0 / (norm > 1e-18 ? norm : pmax);
        for (int i = 0; i < n_wf2; i++)
        {
            double a = pup_out[i] * inv;
            if (a > 1.0) a = 1.0;
            pup_out[i] = (a >= amp_thr) ? a : 0.0;
        }
    }

    return eval_flat_sep_corr(fws, pup_out, sep_x, sep_y, fstop_frac, wr_full);
}

void pywfs_cal_refine_sep_and_pupil(pywfs_cal_fft_t *fws,
                                    const double    *wr_full,
                                    int              has_inpup,
                                    int              has_coarse,
                                    double           pup_sep_cfg,
                                    double           fstop_frac,
                                    double          *sep_x_io,
                                    double          *sep_y_io,
                                    double          *pup_f,
                                    double          *pup_c,
                                    int              n_wf_c)
{
    double sep_x = *sep_x_io;
    double sep_y = *sep_y_io;

    /* When pup_sep <= 0, refine (sep_x, sep_y) to <0.05 px against wfsref via coarse-to-fine
     * coordinate search on the exact forward model (using flat-WF Gerchberg-Saxton pupil recovery
     * inside the objective whenever no external pupil camera image inpup is supplied). */
    if (pup_sep_cfg <= 0.0)
    {
        double best_c =
            has_inpup
                ? eval_flat_sep_corr(fws, pup_f, sep_x, sep_y, fstop_frac, wr_full)
                : gs_reconstruct_pupil_from_wfsref(fws, wr_full, sep_x, sep_y, fstop_frac, 8, 0.30,
                                                   pup_f);
        const double steps[4] = { 0.015, 0.005, 0.0015, 0.0005 };
        for (int st = 0; st < 4; st++)
        {
            double ds = steps[st];
            for (int iter = 0; iter < 4; iter++)
            {
                int improved = 0;
                for (int dir = -1; dir <= 1; dir += 2)
                {
                    double sx = sep_x + (double) dir * ds;
                    if (sx >= 0.25 && sx <= 0.75)
                    {
                        double c =
                            has_inpup
                                ? eval_flat_sep_corr(fws, pup_f, sx, sep_y, fstop_frac, wr_full)
                                : gs_reconstruct_pupil_from_wfsref(fws, wr_full, sx, sep_y,
                                                                   fstop_frac, 8, 0.30, pup_f);
                        if (c > best_c + 1e-6)
                        {
                            best_c   = c;
                            sep_x    = sx;
                            improved = 1;
                        }
                    }
                    double sy = sep_y + (double) dir * ds;
                    if (sy >= 0.25 && sy <= 0.75)
                    {
                        double c =
                            has_inpup
                                ? eval_flat_sep_corr(fws, pup_f, sep_x, sy, fstop_frac, wr_full)
                                : gs_reconstruct_pupil_from_wfsref(fws, wr_full, sep_x, sy,
                                                                   fstop_frac, 8, 0.30, pup_f);
                        if (c > best_c + 1e-6)
                        {
                            best_c   = c;
                            sep_y    = sy;
                            improved = 1;
                        }
                    }
                }
                if (!improved) break;
            }
        }
    }

    if (!has_inpup)
    {
        (void) gs_reconstruct_pupil_from_wfsref(fws, wr_full, sep_x, sep_y, fstop_frac, 20, 0.32,
                                                pup_f);
        if (has_coarse)
        {
            pywfs_cal_bin_2d_exact(pup_f, fws->n_wf_f, pup_c, n_wf_c);
        }
    }

    *sep_x_io = sep_x;
    *sep_y_io = sep_y;
}

/* Generic 4-neighbor BFS connected-components pupil island segmentation (up to 64 islands).
 * Populates both legacy pup_mask bitfield (bits 2..4 = id & 7 for backward compat) and optional
 * full uint8 island_id_out (0=inactive, 1..K sorted by area, supporting K > 7). */
int pywfs_cal_build_pup_mask_ex(const double *pup_amp,
                                int           n_wf,
                                int           seg_islands,
                                int           max_islands,
                                uint8_t      *mask_out,
                                uint8_t      *island_id_out,
                                int          *n_pup_out)
{
    if (max_islands < 1) max_islands = 7;
    if (max_islands > 64) max_islands = 64;
    int      n2    = n_wf * n_wf;
    int      n_pup = 0;
    uint8_t *qid   = (uint8_t *) calloc((size_t) n2, sizeof(uint8_t));
    int     *comp  = (int *) malloc((size_t) n2 * sizeof(int));
    int     *queue = (int *) malloc((size_t) n2 * sizeof(int));
    int      n_isl = 0;

    for (int i = 0; i < n2; i++)
    {
        comp[i] = -1;
        if (pup_amp[i] > 0.05)
        {
            n_pup++;
        }
    }

    if (seg_islands && n_pup > 0)
    {
        /* 1. Label all 4-connected interior components (pup_amp > 0.55 so thin 1-px spiders
         * remain strictly disconnected; fallback to 0.40 if no pixel exceeds 0.55) */
        double seed_thr = 0.55;
        int    n_seed   = 0;
        for (int i = 0; i < n2; i++)
        {
            if (pup_amp[i] > seed_thr) n_seed++;
        }
        if (n_seed < 8)
        {
            seed_thr = 0.40;
        }
        int       max_comp = 64;
        int      *c_size   = (int *) calloc((size_t) max_comp, sizeof(int));
        int       n_comp   = 0;
        const int dy4[4]   = { -1, 1, 0, 0 };
        const int dx4[4]   = { 0, 0, -1, 1 };

        for (int s = 0; s < n2; s++)
        {
            if (pup_amp[s] <= seed_thr || comp[s] >= 0)
            {
                continue;
            }
            if (n_comp >= max_comp)
            {
                max_comp *= 2;
                c_size    = (int *) realloc(c_size, (size_t) max_comp * sizeof(int));
            }
            int cid       = n_comp++;
            int head      = 0;
            int tail      = 0;
            comp[s]       = cid;
            queue[tail++] = s;
            while (head < tail)
            {
                int cur = queue[head++];
                int cy  = cur / n_wf;
                int cx  = cur % n_wf;
                for (int d = 0; d < 4; d++)
                {
                    int ny = cy + dy4[d];
                    int nx = cx + dx4[d];
                    if (ny >= 0 && ny < n_wf && nx >= 0 && nx < n_wf)
                    {
                        int ni = ny * n_wf + nx;
                        if (pup_amp[ni] > seed_thr && comp[ni] < 0)
                        {
                            comp[ni]      = cid;
                            queue[tail++] = ni;
                        }
                    }
                }
            }
            c_size[cid] = tail;
        }

        /* 2. Keep up to max_islands significant islands (>= 0.5% for K>7, >= 2% for K<=7), sorted by size */
        int min_sz = (max_islands > 7) ? (n_pup / 200) : (n_pup / 50);
        if (min_sz < 4)
        {
            min_sz = 4;
        }
        int kept[64];
        for (int k = 0; k < max_islands; k++)
        {
            int best    = -1;
            int best_sz = min_sz - 1;
            for (int c = 0; c < n_comp; c++)
            {
                if (c_size[c] > best_sz)
                {
                    best_sz = c_size[c];
                    best    = c;
                }
            }
            if (best < 0)
            {
                break;
            }
            kept[n_isl++] = best;
            c_size[best]  = -1;
        }

        int *cid_to_isl = (int *) calloc((size_t) (n_comp > 0 ? n_comp : 1), sizeof(int));
        for (int k = 0; k < n_isl; k++)
        {
            cid_to_isl[kept[k]] = k + 1;
        }

        int head = 0;
        int tail = 0;
        for (int i = 0; i < n2; i++)
        {
            if (comp[i] >= 0 && cid_to_isl[comp[i]] > 0)
            {
                qid[i]        = (uint8_t) cid_to_isl[comp[i]];
                queue[tail++] = i;
            }
        }

        /* 3. Dilate island labels onto edge active pixels (0.05 < pup_amp <= 0.40) via BFS */
        while (head < tail)
        {
            int cur = queue[head++];
            int cy  = cur / n_wf;
            int cx  = cur % n_wf;
            for (int d = 0; d < 4; d++)
            {
                int ny = cy + dy4[d];
                int nx = cx + dx4[d];
                if (ny >= 0 && ny < n_wf && nx >= 0 && nx < n_wf)
                {
                    int ni = ny * n_wf + nx;
                    if (pup_amp[ni] > 0.05 && qid[ni] == 0u)
                    {
                        qid[ni]       = qid[cur];
                        queue[tail++] = ni;
                    }
                }
            }
        }
        /* Any remaining tiny isolated active pixel gets island 1 */
        if (n_isl == 0 && n_pup > 0)
        {
            n_isl = 1;
        }
        for (int i = 0; i < n2; i++)
        {
            if (pup_amp[i] > 0.05 && qid[i] == 0u)
            {
                qid[i] = 1u;
            }
        }
        free(c_size);
        free(cid_to_isl);
    }

    for (int i = 0; i < n2; i++)
    {
        uint8_t m = 0u;
        if (pup_amp[i] > 0.05) m |= 1u;
        if (pup_amp[i] > 0.40) m |= 2u;
        if (seg_islands && n_isl > 1)
        {
            uint8_t q7 = (qid[i] <= 7u) ? qid[i] : (uint8_t) (1u + ((qid[i] - 1u) % 7u));
            m |= (uint8_t) ((q7 & 7u) << 2);
        }
        if (mask_out != NULL)
        {
            mask_out[i] = m;
        }
        if (island_id_out != NULL)
        {
            island_id_out[i] = (pup_amp[i] > 0.05) ? ((seg_islands && n_isl > 1) ? qid[i] : 1u) : 0u;
        }
    }

    free(qid);
    free(comp);
    free(queue);
    if (n_pup_out)
    {
        *n_pup_out = n_pup;
    }
    return (n_isl > 0) ? n_isl : 1;
}

int pywfs_cal_build_pup_mask_generic(const double *pup_amp,
                                     int           n_wf,
                                     int           seg_islands,
                                     uint8_t      *mask_out,
                                     int          *n_pup_out)
{
    return pywfs_cal_build_pup_mask_ex(pup_amp, n_wf, seg_islands, 7, mask_out, NULL, n_pup_out);
}

/* Derive coarse mask [n_wf_c x n_wf_c] inheriting 2x2 majority island IDs from fine mask_f /
 * island_id_f so coarse/fine island labels match 1:1 even when thin spiders alias at N/4. */
void pywfs_cal_derive_coarse_mask_ex(const double  *pup_c,
                                     int            n_wf_c,
                                     const uint8_t *mask_f,
                                     const uint8_t *island_id_f,
                                     int            n_wf_f,
                                     int            n_isl_f,
                                     uint8_t       *mask_c_out,
                                     uint8_t       *island_id_c_out,
                                     int           *n_pup_c_out)
{
    int max_q   = (n_isl_f > 64) ? 64 : ((n_isl_f < 1) ? 1 : n_isl_f);
    int n_pup_c = 0;
    for (int yc = 0; yc < n_wf_c; yc++)
    {
        for (int xc = 0; xc < n_wf_c; xc++)
        {
            int     ic = yc * n_wf_c + xc;
            uint8_t m  = 0u;
            uint8_t q_out = 0u;
            if (pup_c[ic] > 0.05)
            {
                m |= 1u;
                n_pup_c++;
            }
            if (pup_c[ic] > 0.40)
            {
                m |= 2u;
            }
            if ((m & 1u) && n_isl_f > 1)
            {
                int votes[65];
                memset(votes, 0, sizeof(votes));
                for (int dy = 0; dy < 2; dy++)
                {
                    int yf = 2 * yc + dy;
                    if (yf >= n_wf_f) continue;
                    for (int dx = 0; dx < 2; dx++)
                    {
                        int xf = 2 * xc + dx;
                        if (xf >= n_wf_f) continue;
                        int     ifine = yf * n_wf_f + xf;
                        uint8_t mf    = mask_f[ifine];
                        if (mf & 1u)
                        {
                            int q = (island_id_f != NULL) ? (int) island_id_f[ifine]
                                                          : (int) ((mf >> 2) & 7u);
                            if (q >= 1 && q <= max_q) votes[q]++;
                        }
                    }
                }
                int best_q = 1;
                int best_v = -1;
                for (int q = 1; q <= max_q; q++)
                {
                    if (votes[q] > best_v)
                    {
                        best_v = votes[q];
                        best_q = q;
                    }
                }
                q_out = (uint8_t) best_q;
                uint8_t q7 = (q_out <= 7u) ? q_out : (uint8_t) (1u + ((q_out - 1u) % 7u));
                m |= (uint8_t) ((q7 & 7u) << 2);
            }
            else if (m & 1u)
            {
                q_out = 1u;
            }
            if (mask_c_out != NULL) mask_c_out[ic] = m;
            if (island_id_c_out != NULL) island_id_c_out[ic] = q_out;
        }
    }
    if (n_pup_c_out)
    {
        *n_pup_c_out = n_pup_c;
    }
}

void pywfs_cal_derive_coarse_mask_from_fine(const double  *pup_c,
                                            int            n_wf_c,
                                            const uint8_t *mask_f,
                                            int            n_wf_f,
                                            int            n_isl_f,
                                            uint8_t       *mask_c_out,
                                            int           *n_pup_c_out)
{
    pywfs_cal_derive_coarse_mask_ex(pup_c, n_wf_c, mask_f, NULL, n_wf_f, n_isl_f, mask_c_out, NULL,
                                    n_pup_c_out);
}

double pywfs_cal_build_fine_and_coarse_ops(pywfs_cal_fft_t    *fws,
                                           pywfs_cal_coarse_t *cws,
                                           const double       *wr_full,
                                           const double       *pup_f,
                                           const double       *pup_c,
                                           double              sep_x,
                                           double              sep_y,
                                           double              fstop_frac,
                                           uint32_t            n_inc_samples)
{
    const int    n_f     = fws->n_f;
    const int    n_cam   = fws->n_cam;
    const int    osamp   = fws->osamp;
    const int    n_wf_f  = fws->n_wf_f;
    const int    pad_f   = fws->pad_f;
    const size_t n_f2    = fws->n_f2;
    const size_t n_cam2  = fws->n_cam2;
    const double inv_n2f = fws->inv_n2f;

    /* Fine subpixel pyramid focal mask, flat-field pg_f, and incoherent halo i_inc_f */
    pywfs_cal_build_pyramid_mask_2d(n_f, sep_x, sep_y, fstop_frac, fws->mfoc_re_f, fws->mfoc_im_f);

    memset(fws->fb_in, 0, n_f2 * sizeof(fftw_complex));
    for (int y = 0; y < n_wf_f; y++)
    {
        for (int x = 0; x < n_wf_f; x++)
        {
            fws->fb_in[(size_t) (pad_f + y) * (size_t) n_f + (size_t) (pad_f + x)][0] =
                pup_f[(size_t) y * (size_t) n_wf_f + (size_t) x];
        }
    }
    fftw_execute(fws->pf_fwd);
    for (size_t i = 0; i < n_f2; i++)
    {
        double ar         = fws->fb_out[i][0];
        double ai         = fws->fb_out[i][1];
        double mr         = fws->mfoc_re_f[i] * inv_n2f;
        double mi         = fws->mfoc_im_f[i] * inv_n2f;
        fws->fb_out[i][0] = ar * mr - ai * mi;
        fws->fb_out[i][1] = ar * mi + ai * mr;
    }
    fftw_execute(fws->pf_inv);

    pywfs_cal_ew_to_icamera(fws->Ew0_f, n_f, osamp, fws->I0_f_raw);
    double sum_i0f = 0.0;
    for (size_t i = 0; i < n_cam2; i++)
    {
        sum_i0f += fws->I0_f_raw[i];
    }
    int n_pup_f_cnt = 0;
    for (int i = 0; i < n_wf_f * n_wf_f; i++)
    {
        if (pup_f[i] > 0.05) n_pup_f_cnt++;
    }
    const double n_pup_cam_cnt = (double) n_pup_f_cnt / (double) (osamp * osamp);
    const double i0_typ_f      = 1.0 / (4.0 * (n_pup_cam_cnt > 1.0 ? n_pup_cam_cnt : 1.0));
    const double reg_f         = 0.5 * i0_typ_f;
    const double inv_si0f      = 1.0 / (sum_i0f > 1e-18 ? sum_i0f : 1e-18);
    for (size_t i = 0; i < n_cam2; i++)
    {
        double i0u = fws->I0_f_raw[i] * inv_si0f;
        double r   = (wr_full[i] + reg_f) / (i0u + reg_f);
        if (r < 0.5) r = 0.5;
        if (r > 1.5) r = 1.5;
        fws->pg_f[i]     = r * inv_si0f;
        fws->I0_f_cal[i] = fws->pg_f[i] * fws->I0_f_raw[i];
        fws->i_bg_f[i]   = wr_full[i] - fws->I0_f_cal[i];
    }
    double corr_flat_f = pywfs_cal_pearson_corr(fws->I0_f_cal, wr_full, n_cam2);
    for (size_t i = 0; i < n_cam2; i++)
    {
        fws->I0_f_cal[i] += fws->i_bg_f[i];
    }

    /* Monte Carlo 4-fold symmetrized incoherent super-Nyquist halo template I_inc_f */
    uint64_t rng_st = 0x9E3779B97F4A7C15ULL ^ (uint64_t) n_f;
    uint32_t n_inc  = (n_inc_samples > 0u) ? n_inc_samples : 64u;
    double  *i_tmp  = (double *) calloc(n_cam2, sizeof(double));
    for (uint32_t s = 0; s < n_inc; s++)
    {
        memset(fws->fb_in, 0, n_f2 * sizeof(fftw_complex));
        for (int y = 0; y < n_wf_f; y++)
        {
            for (int x = 0; x < n_wf_f; x++)
            {
                double a = pup_f[(size_t) y * (size_t) n_wf_f + (size_t) x];
                if (a > 0.0)
                {
                    double ph            = rng_uniform_pm_pi(&rng_st);
                    size_t dst_i         = (size_t) (pad_f + y) * (size_t) n_f +
                                           (size_t) (pad_f + x);
                    fws->fb_in[dst_i][0] = a * cos(ph);
                    fws->fb_in[dst_i][1] = a * sin(ph);
                }
            }
        }
        fftw_execute(fws->pf_fwd);
        for (size_t i = 0; i < n_f2; i++)
        {
            double ar         = fws->fb_out[i][0];
            double ai         = fws->fb_out[i][1];
            double mr         = fws->mfoc_re_f[i] * inv_n2f;
            double mi         = fws->mfoc_im_f[i] * inv_n2f;
            fws->fb_out[i][0] = ar * mr - ai * mi;
            fws->fb_out[i][1] = ar * mi + ai * mr;
        }
        fftw_execute(fws->pf_inv2);
        pywfs_cal_ew_to_icamera(fws->Ew_tmp, n_f, osamp, i_tmp);
        for (size_t i = 0; i < n_cam2; i++)
        {
            fws->i_inc_f[i] += fws->pg_f[i] * i_tmp[i];
        }
    }
    free(i_tmp);
    double *i_inc_sym = (double *) calloc(n_cam2, sizeof(double));
    double  sum_inc   = 0.0;
    for (int y = 0; y < n_cam; y++)
    {
        int yr = n_cam - 1 - y;
        for (int x = 0; x < n_cam; x++)
        {
            int    xr = n_cam - 1 - x;
            double v  = 0.25 * (fws->i_inc_f[(size_t) y * (size_t) n_cam + (size_t) x] +
                                fws->i_inc_f[(size_t) yr * (size_t) n_cam + (size_t) x] +
                                fws->i_inc_f[(size_t) y * (size_t) n_cam + (size_t) xr] +
                                fws->i_inc_f[(size_t) yr * (size_t) n_cam + (size_t) xr]);
            i_inc_sym[(size_t) y * (size_t) n_cam + (size_t) x] = v;
            sum_inc += v;
        }
    }
    for (size_t i = 0; i < n_cam2; i++)
    {
        fws->i_inc_f[i] = i_inc_sym[i] / (sum_inc > 1e-18 ? sum_inc : 1e-18);
    }
    free(i_inc_sym);

    /* Coarse operator: when osamp == 2, n_c == n_cam (1:1 camera match, no 2x2 binning);
     * when osamp == 1, n_c == n_cam / 2 (2x2 binned camera). */
    cws->corr_flat_c = 0.0;
    if (cws->has_coarse)
    {
        const int    n_c    = cws->n_c;
        const int    n_wf_c = cws->n_wf_c;
        const int    pad_c  = cws->pad_c;
        const size_t n_c2   = (size_t) n_c * (size_t) n_c;

        cws->mfoc_re_c = (double *) calloc(n_c2, sizeof(double));
        cws->mfoc_im_c = (double *) calloc(n_c2, sizeof(double));
        cws->pg_c      = (double *) calloc(n_c2, sizeof(double));
        cws->i_bg_c    = (double *) calloc(n_c2, sizeof(double));
        cws->i_inc_c   = (double *) calloc(n_c2, sizeof(double));
        double *wr_c   = (double *) calloc(n_c2, sizeof(double));

        pywfs_cal_build_pyramid_mask_2d(n_c, sep_x, sep_y, fstop_frac, cws->mfoc_re_c,
                                        cws->mfoc_im_c);
        double sum_wrc = 0.0, sum_incc = 0.0;
        if (n_c == n_cam)
        {
            for (size_t i = 0; i < n_c2; i++)
            {
                wr_c[i]         = wr_full[i];
                cws->i_inc_c[i] = fws->i_inc_f[i];
                sum_wrc        += wr_c[i];
                sum_incc       += cws->i_inc_c[i];
            }
        }
        else
        {
            for (int y = 0; y < n_c; y++)
            {
                for (int x = 0; x < n_c; x++)
                {
                    size_t i00 = (size_t) (2 * y) * (size_t) n_cam + (size_t) (2 * x);
                    size_t i01 = i00 + 1u;
                    size_t i10 = i00 + (size_t) n_cam;
                    size_t i11 = i10 + 1u;
                    double vw  = wr_full[i00] + wr_full[i01] + wr_full[i10] + wr_full[i11];
                    double vi  = fws->i_inc_f[i00] + fws->i_inc_f[i01] + fws->i_inc_f[i10] +
                                 fws->i_inc_f[i11];
                    wr_c[(size_t) y * (size_t) n_c + (size_t) x]         = vw;
                    cws->i_inc_c[(size_t) y * (size_t) n_c + (size_t) x] = vi;
                    sum_wrc                                             += vw;
                    sum_incc                                            += vi;
                }
            }
        }
        for (size_t i = 0; i < n_c2; i++)
        {
            wr_c[i]         /= (sum_wrc > 1e-18 ? sum_wrc : 1e-18);
            cws->i_inc_c[i] /= (sum_incc > 1e-18 ? sum_incc : 1e-18);
        }

        fftw_complex *cb_in  = (fftw_complex *) fftw_malloc(n_c2 * sizeof(fftw_complex));
        fftw_complex *cb_out = (fftw_complex *) fftw_malloc(n_c2 * sizeof(fftw_complex));
        fftw_plan     pc_fwd = fftw_plan_dft_2d(n_c, n_c, cb_in, cb_out, FFTW_FORWARD, FFTW_ESTIMATE);
        fftw_plan     pc_inv = fftw_plan_dft_2d(n_c, n_c, cb_out, cb_in, FFTW_BACKWARD, FFTW_ESTIMATE);
        memset(cb_in, 0, n_c2 * sizeof(fftw_complex));
        for (int y = 0; y < n_wf_c; y++)
        {
            for (int x = 0; x < n_wf_c; x++)
            {
                cb_in[(size_t) (pad_c + y) * (size_t) n_c + (size_t) (pad_c + x)][0] =
                    pup_c[(size_t) y * (size_t) n_wf_c + (size_t) x];
            }
        }
        fftw_execute(pc_fwd);
        double inv_n2c = 1.0 / (double) n_c2;
        for (size_t i = 0; i < n_c2; i++)
        {
            double ar    = cb_out[i][0];
            double ai    = cb_out[i][1];
            double mr    = cws->mfoc_re_c[i] * inv_n2c;
            double mi    = cws->mfoc_im_c[i] * inv_n2c;
            cb_out[i][0] = ar * mr - ai * mi;
            cb_out[i][1] = ar * mi + ai * mr;
        }
        fftw_execute(pc_inv);
        double *I0_c_raw = (double *) calloc(n_c2, sizeof(double));
        double *I0_c_cal = (double *) calloc(n_c2, sizeof(double));
        double  sum_i0c = 0.0;
        for (size_t i = 0; i < n_c2; i++)
        {
            I0_c_raw[i] = cb_in[i][0] * cb_in[i][0] + cb_in[i][1] * cb_in[i][1];
            sum_i0c    += I0_c_raw[i];
        }
        int n_pup_c_cnt = 0;
        for (int i = 0; i < n_wf_c * n_wf_c; i++)
        {
            if (pup_c[i] > 0.05) n_pup_c_cnt++;
        }
        const double i0_typ_c = 1.0 / (4.0 * (double) (n_pup_c_cnt > 1 ? n_pup_c_cnt : 1));
        const double reg_c    = 0.5 * i0_typ_c;
        const double inv_si0c = 1.0 / (sum_i0c > 1e-18 ? sum_i0c : 1e-18);
        for (size_t i = 0; i < n_c2; i++)
        {
            double i0u = I0_c_raw[i] * inv_si0c;
            double r   = (wr_c[i] + reg_c) / (i0u + reg_c);
            if (r < 0.5) r = 0.5;
            if (r > 1.5) r = 1.5;
            cws->pg_c[i]   = r * inv_si0c;
            I0_c_cal[i]    = cws->pg_c[i] * I0_c_raw[i];
            cws->i_bg_c[i] = wr_c[i] - I0_c_cal[i];
        }
        cws->corr_flat_c = pywfs_cal_pearson_corr(I0_c_cal, wr_c, n_c2);
        fftw_destroy_plan(pc_fwd);
        fftw_destroy_plan(pc_inv);
        fftw_free(cb_in);
        fftw_free(cb_out);
        free(I0_c_raw);
        free(I0_c_cal);
        free(wr_c);
    }

    return corr_flat_f;
}
