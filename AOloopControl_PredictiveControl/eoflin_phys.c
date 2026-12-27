// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    eoflin_phys.c
 * @brief   Pass-2 Filtered-X DM kernel, windlayers physics-Gram Bayesian prior, and
 *          extended-memory / regime-weighted Gram accumulators for mkEOFPF.
 */

// MILK_CMAKE_MANDATE_LAPACKE
// MILK_CMAKE_REQUEST_BLAS
// MILK_CMAKE_REQUEST_CFITSIO

#ifdef _OPENMP
#    include <omp.h>
#endif
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef USE_CFITSIO
#    include <fitsio.h>
#endif

#include "milk_blas_lapacke.h"
#include "eoflin_phys.h"

#define EP_PI 3.14159265358979323846

/* ---------------------------------------------------------------------------
 * Minimal self-contained radix-2 2D FFT (double precision, zero FFTW dep)
 * --------------------------------------------------------------------------- */

static uint32_t next_pow2_u32(uint32_t v)
{
    uint32_t p = 2;
    while (p < v && p < 512u)
    {
        p <<= 1;
    }
    return p;
}

static void fft1d_f64(double *re, double *im, uint32_t n)
{
    for (uint32_t i = 1, j = 0; i < n; i++)
    {
        uint32_t bit = n >> 1;
        for (; (j & bit) != 0u; bit >>= 1)
        {
            j ^= bit;
        }
        j ^= bit;
        if (i < j)
        {
            double tr = re[i];
            double ti = im[i];
            re[i]     = re[j];
            im[i]     = im[j];
            re[j]     = tr;
            im[j]     = ti;
        }
    }
    for (uint32_t len = 2; len <= n; len <<= 1)
    {
        double   ang = -2.0 * EP_PI / (double) len;
        double   wlr = cos(ang);
        double   wli = sin(ang);
        uint32_t h   = len >> 1;
        for (uint32_t i = 0; i < n; i += len)
        {
            double wr = 1.0;
            double wi = 0.0;
            for (uint32_t j = 0; j < h; j++)
            {
                uint32_t u  = i + j;
                uint32_t v  = u + h;
                double   vr = re[v] * wr - im[v] * wi;
                double   vi = re[v] * wi + im[v] * wr;
                re[v]       = re[u] - vr;
                im[v]       = im[u] - vi;
                re[u]      += vr;
                im[u]      += vi;
                double nwr  = wr * wlr - wi * wli;
                wi          = wr * wli + wi * wlr;
                wr          = nwr;
            }
        }
    }
}

static void fft2d_f64(double *re, double *im, uint32_t n)
{
    double col_r[512];
    double col_i[512];
    for (uint32_t y = 0; y < n; y++)
    {
        fft1d_f64(re + (size_t) y * n, im + (size_t) y * n, n);
    }
    for (uint32_t x = 0; x < n; x++)
    {
        for (uint32_t y = 0; y < n; y++)
        {
            col_r[y] = re[(size_t) y * n + x];
            col_i[y] = im[(size_t) y * n + x];
        }
        fft1d_f64(col_r, col_i, n);
        for (uint32_t y = 0; y < n; y++)
        {
            re[(size_t) y * n + x] = col_r[y];
            im[(size_t) y * n + x] = col_i[y];
        }
    }
}

/* ---------------------------------------------------------------------------
 * 1. Pass-2 Filtered-X DM impulse kernel (`H_diag.fits` / `H_mimo.fits`)
 * --------------------------------------------------------------------------- */

void eofpf_dm_kern_free(EOFPF_DM_KERN *k)
{
    if (k != NULL)
    {
        free(k->h_diag);
        free(k->h_mimo);
        memset(k, 0, sizeof(*k));
    }
}

int eofpf_dm_kern_load(const char *raw_path, uint32_t nbmode, EOFPF_DM_KERN *k)
{
    eofpf_dm_kern_free(k);
    if (raw_path == NULL || raw_path[0] == '\0' || strcmp(raw_path, "none") == 0)
    {
        return 0;
    }

#ifdef USE_CFITSIO
    const char *path   = (raw_path[0] == '!') ? (raw_path + 1) : raw_path;
    fitsfile   *fptr   = NULL;
    int         status = 0;
    if (fits_open_file(&fptr, path, READONLY, &status) != 0)
    {
        fprintf(stderr, "mkEOFPF: cannot open dm_kernel '%s'\n", path);
        return -1;
    }
    int  naxis    = 0;
    long naxes[3] = { 1, 1, 1 };
    fits_get_img_dim(fptr, &naxis, &status);
    if (status != 0 || naxis < 1 || naxis > 3)
    {
        fits_close_file(fptr, &status);
        return -1;
    }
    fits_get_img_size(fptr, naxis, naxes, &status);
    if (status != 0)
    {
        fits_close_file(fptr, &status);
        return -1;
    }

    size_t nelem = (size_t) naxes[0] * (size_t) ((naxis >= 2) ? naxes[1] : 1) *
                   (size_t) ((naxis == 3) ? naxes[2] : 1);
    float *raw = (float *) malloc(nelem * sizeof(float));
    if (raw == NULL)
    {
        fits_close_file(fptr, &status);
        return -1;
    }
    int anynul = 0;
    fits_read_img(fptr, TFLOAT, 1, (LONGLONG) nelem, NULL, raw, &anynul, &status);
    fits_close_file(fptr, &status);
    if (status != 0)
    {
        free(raw);
        return -1;
    }

    if (naxis == 1)
    {
        uint32_t L = (uint32_t) naxes[0];
        if (L < 2 || L > EOFPF_MAX_DM_TAPS)
        {
            free(raw);
            return -1;
        }
        k->h_diag = (float *) calloc((size_t) L * nbmode, sizeof(float));
        if (k->h_diag == NULL)
        {
            free(raw);
            return -1;
        }
        for (uint32_t l = 0; l < L; l++)
        {
            for (uint32_t m = 0; m < nbmode; m++)
            {
                k->h_diag[(size_t) l * nbmode + m] = isfinite(raw[l]) ? raw[l] : 0.0f;
            }
        }
        k->mode   = 1;
        k->n_dyn  = nbmode;
        k->n_taps = L;
    }
    else if (naxis == 2)
    {
        uint32_t f_nin = (uint32_t) naxes[0];
        uint32_t L     = (uint32_t) naxes[1];
        if (f_nin == 0 || L < 2 || L > EOFPF_MAX_DM_TAPS)
        {
            free(raw);
            return -1;
        }
        uint32_t n_dyn = (f_nin == 1) ? nbmode : ((f_nin < nbmode) ? f_nin : nbmode);
        k->h_diag      = (float *) calloc((size_t) L * n_dyn, sizeof(float));
        if (k->h_diag == NULL)
        {
            free(raw);
            return -1;
        }
        for (uint32_t l = 0; l < L; l++)
        {
            for (uint32_t m = 0; m < n_dyn; m++)
            {
                float v = (f_nin == 1) ? raw[l] : raw[(size_t) l * f_nin + m];
                k->h_diag[(size_t) l * n_dyn + m] = isfinite(v) ? v : 0.0f;
            }
        }
        k->mode   = (f_nin == 1) ? 1 : 2;
        k->n_dyn  = n_dyn;
        k->n_taps = L;
    }
    else
    {
        uint32_t f_nin = (uint32_t) naxes[0];
        uint32_t f_ns  = (uint32_t) naxes[1];
        uint32_t L     = (uint32_t) naxes[2];
        if (f_nin == 0 || f_nin != f_ns || L < 2 || L > EOFPF_MAX_DM_TAPS)
        {
            free(raw);
            return -1;
        }
        uint32_t n_dyn = (f_nin < nbmode) ? f_nin : nbmode;
        k->h_mimo      = (float *) calloc((size_t) L * n_dyn * n_dyn, sizeof(float));
        if (k->h_mimo == NULL)
        {
            free(raw);
            return -1;
        }
        for (uint32_t l = 0; l < L; l++)
        {
            for (uint32_t r = 0; r < n_dyn; r++)
            {
                for (uint32_t c = 0; c < n_dyn; c++)
                {
                    float v = raw[(size_t) l * f_nin * f_nin + (size_t) r * f_nin + c];
                    k->h_mimo[(size_t) l * n_dyn * n_dyn + (size_t) r * n_dyn + c] =
                        isfinite(v) ? v : 0.0f;
                }
            }
        }
        k->mode   = 3;
        k->n_dyn  = n_dyn;
        k->n_taps = L;
    }
    free(raw);

    double num = 0.0;
    double den = 0.0;
    for (uint32_t l = 0; l < k->n_taps; l++)
    {
        double hm = 0.0;
        if (k->mode == 3)
        {
            for (uint32_t m = 0; m < k->n_dyn; m++)
            {
                hm += (double) k->h_mimo[(size_t) l * k->n_dyn * k->n_dyn +
                                         (size_t) m * k->n_dyn + m];
            }
        }
        else
        {
            for (uint32_t m = 0; m < k->n_dyn; m++)
            {
                hm += (double) k->h_diag[(size_t) l * k->n_dyn + m];
            }
        }
        hm  /= (double) k->n_dyn;
        num += (double) l * hm;
        den += hm;
    }
    k->centroid = (fabs(den) > 1e-6) ? (float) (num / den) : 2.0f;
    return 1;
#else
    (void) nbmode;
    return -1;
#endif
}

void eofpf_dm_kern_convolve(const EOFPF_DM_KERN *k,
                            const float         *in_fm,
                            uint32_t             n_frames,
                            uint32_t             nbmode,
                            uint32_t             t_start,
                            uint32_t             t_end,
                            float                lat_fb,
                            float               *out_fm)
{
    if (k == NULL || k->mode == 0 || t_end <= t_start || t_end > n_frames)
    {
        return;
    }
    uint32_t L      = k->n_taps;
    uint32_t n_dyn  = (k->n_dyn < nbmode) ? k->n_dyn : nbmode;
    float    lfb    = (lat_fb > 0.0f) ? lat_fb : k->centroid;
    uint32_t fb_i   = (uint32_t) lfb;
    float    fb_a   = lfb - (float) fb_i;
    float    fb_om  = 1.0f - fb_a;
    uint32_t t;

#pragma omp parallel for schedule(static) if ((t_end - t_start) * nbmode > 8192)
    for (t = t_start; t < t_end; t++)
    {
        float *dst = out_fm + (size_t) t * nbmode;
        memset(dst, 0, sizeof(float) * nbmode);

        if (k->mode == 3)
        {
            for (uint32_t l = 0; l < L; l++)
            {
                if (t < l)
                {
                    break;
                }
                const float *src = in_fm + (size_t) (t - l) * nbmode;
                const float *Hl  = k->h_mimo + (size_t) l * k->n_dyn * k->n_dyn;
                for (uint32_t r = 0; r < n_dyn; r++)
                {
                    const float *row = Hl + (size_t) r * k->n_dyn;
                    float        acc = 0.0f;
                    for (uint32_t c = 0; c < n_dyn; c++)
                    {
                        acc += row[c] * src[c];
                    }
                    dst[r] += acc;
                }
            }
        }
        else
        {
            for (uint32_t l = 0; l < L; l++)
            {
                if (t < l)
                {
                    break;
                }
                const float *src = in_fm + (size_t) (t - l) * nbmode;
                const float *hl  = k->h_diag + (size_t) l * k->n_dyn;
                for (uint32_t m = 0; m < n_dyn; m++)
                {
                    dst[m] += hl[m] * src[m];
                }
            }
        }

        if (n_dyn < nbmode && t >= fb_i + 1)
        {
            const float *s0 = in_fm + (size_t) (t - fb_i) * nbmode;
            const float *s1 = in_fm + (size_t) (t - fb_i - 1) * nbmode;
            for (uint32_t m = n_dyn; m < nbmode; m++)
            {
                dst[m] = fb_om * s0[m] + fb_a * s1[m];
            }
        }
    }
}

/* ---------------------------------------------------------------------------
 * 2. windlayers Physics-Gram Bayesian Prior (`eof_wind_study.py` C port)
 * --------------------------------------------------------------------------- */

void eofpf_phys_free(EOFPF_PHYS_PRIOR *pp)
{
    if (pp == NULL)
    {
        return;
    }
    if (pp->sxx_unit != NULL)
    {
        for (uint32_t b = 0; b < pp->nblocks; b++)
        {
            free(pp->sxx_unit[b]);
        }
        free(pp->sxx_unit);
    }
    if (pp->syx_unit != NULL)
    {
        for (uint32_t b = 0; b < pp->nblocks; b++)
        {
            free(pp->syx_unit[b]);
        }
        free(pp->syx_unit);
    }
    free(pp->fx);
    free(pp->fy);
    free(pp->psd);
    free(pp->wf_re);
    free(pp->wf_im);
    free(pp->c0_unit);
    free(pp->r1_unit);
    memset(pp, 0, sizeof(*pp));
}

int eofpf_phys_init(EOFPF_PHYS_PRIOR *pp,
                    const char       *dmmodes_path,
                    uint32_t          eff_modes,
                    uint32_t          B,
                    uint32_t          P,
                    float             pup_diam,
                    float             dm_dx,
                    float             l0_m)
{
    eofpf_phys_free(pp);
    if (dmmodes_path == NULL || dmmodes_path[0] == '\0' || strcmp(dmmodes_path, "none") == 0)
    {
        return 0;
    }

#ifdef USE_CFITSIO
    const char *path   = (dmmodes_path[0] == '!') ? (dmmodes_path + 1) : dmmodes_path;
    fitsfile   *fptr   = NULL;
    int         status = 0;
    if (fits_open_file(&fptr, path, READONLY, &status) != 0)
    {
        fprintf(stderr, "mkEOFPF: cannot open dmmodes '%s'\n", path);
        return -1;
    }
    int  naxis    = 0;
    long naxes[3] = { 1, 1, 1 };
    fits_get_img_dim(fptr, &naxis, &status);
    if (status != 0 || naxis != 3)
    {
        fits_close_file(fptr, &status);
        fprintf(stderr, "mkEOFPF: dmmodes '%s' must be 3D [nx,ny,nmodes]\n", path);
        return -1;
    }
    fits_get_img_size(fptr, 3, naxes, &status);
    if (status != 0)
    {
        fits_close_file(fptr, &status);
        return -1;
    }

    uint32_t nx     = (uint32_t) naxes[0];
    uint32_t ny     = (uint32_t) naxes[1];
    uint32_t n_file = (uint32_t) naxes[2];
    uint32_t npix   = nx * ny;
    uint32_t n_m    = (n_file < eff_modes) ? n_file : eff_modes;
    if (nx == 0 || ny == 0 || n_m == 0)
    {
        fits_close_file(fptr, &status);
        return -1;
    }

    size_t nelem = (size_t) npix * n_m;
    float *raw   = (float *) malloc(nelem * sizeof(float));
    if (raw == NULL)
    {
        fits_close_file(fptr, &status);
        return -1;
    }
    int anynul = 0;
    fits_read_img(fptr, TFLOAT, 1, (LONGLONG) nelem, NULL, raw, &anynul, &status);
    fits_close_file(fptr, &status);
    if (status != 0)
    {
        free(raw);
        return -1;
    }

    /* Build dual basis W = (M M^T + 1e-6 * tr/nm * I)^{-1} M (n_m x npix). */
    double *M = (double *) malloc((size_t) n_m * npix * sizeof(double));
    double *G = (double *) malloc((size_t) n_m * n_m * sizeof(double));
    if (!M || !G)
    {
        free(raw);
        free(M);
        free(G);
        return -1;
    }
    for (size_t i = 0; i < nelem; i++)
    {
        M[i] = isfinite(raw[i]) ? (double) raw[i] : 0.0;
    }
    free(raw);

    cblas_dsyrk(CblasRowMajor, CblasUpper, CblasNoTrans, (int) n_m, (int) npix, 1.0, M, (int) npix,
                0.0, G, (int) n_m);
    double tr = 0.0;
    for (uint32_t i = 0; i < n_m; i++)
    {
        tr += G[(size_t) i * n_m + i];
    }
    double reg = 1.0e-6 * ((tr > 1.0e-30) ? (tr / (double) n_m) : 1.0);
    for (uint32_t i = 0; i < n_m; i++)
    {
        G[(size_t) i * n_m + i] += reg;
    }
    lapack_int info = LAPACKE_dposv(LAPACK_ROW_MAJOR, 'U', (lapack_int) n_m, (lapack_int) npix, G,
                                    (lapack_int) n_m, M, (lapack_int) npix);
    free(G);
    if (info != 0)
    {
        fprintf(stderr, "mkEOFPF: dmmodes dual basis Cholesky failed (info=%d)\n", (int) info);
        free(M);
        return -1;
    }

    /* Prepare half-plane 2D frequency grid and von Karman PSD. */
    uint32_t max_side = (nx > ny) ? nx : ny;
    uint32_t npad     = next_pow2_u32(2u * max_side);
    if (npad < 32u)
    {
        npad = 32u;
    }
    if (npad > 128u)
    {
        npad = 128u;
    }
    uint32_t nh = npad / 2u + 1u;
    uint32_t nf = npad * nh;

    double dx = (dm_dx > 1.0e-6f) ? (double) dm_dx
                                  : (((pup_diam > 0.1f) ? (double) pup_diam : 8.0) / (double) nx);
    double l0 = (l0_m > 0.5f) ? (double) l0_m : 25.0;

    pp->n_modes  = n_m;
    pp->B        = B;
    pp->P        = P;
    pp->nblocks  = (n_m + B - 1u) / B;
    pp->npad     = npad;
    pp->nf       = nf;
    pp->dx       = dx;
    pp->l0_m     = l0;
    pp->fx       = (double *) malloc(nf * sizeof(double));
    pp->fy       = (double *) malloc(nf * sizeof(double));
    pp->psd      = (double *) malloc(nf * sizeof(double));
    pp->wf_re    = (float *) malloc((size_t) n_m * nf * sizeof(float));
    pp->wf_im    = (float *) malloc((size_t) n_m * nf * sizeof(float));
    pp->c0_unit  = (double *) calloc(n_m, sizeof(double));
    pp->r1_unit  = (double *) calloc(n_m, sizeof(double));
    pp->sxx_unit = (double **) calloc(pp->nblocks, sizeof(double *));
    pp->syx_unit = (double **) calloc(pp->nblocks, sizeof(double *));

    if (!pp->fx || !pp->fy || !pp->psd || !pp->wf_re || !pp->wf_im || !pp->c0_unit ||
        !pp->r1_unit || !pp->sxx_unit || !pp->syx_unit)
    {
        free(M);
        eofpf_phys_free(pp);
        return -1;
    }

    double df    = 1.0 / ((double) npad * dx);
    double invl2 = 1.0 / (l0 * l0);
    for (uint32_t ky = 0; ky < npad; ky++)
    {
        int    iy = (ky <= npad / 2u) ? (int) ky : ((int) ky - (int) npad);
        double fy = (double) iy * df;
        for (uint32_t kx = 0; kx < nh; kx++)
        {
            double   fx   = (double) kx * df;
            uint32_t fidx = ky * nh + kx;
            double   fr2  = fx * fx + fy * fy;
            double   wsym = (kx == 0u || kx == npad / 2u) ? 1.0 : 2.0;
            pp->fx[fidx]  = fx;
            pp->fy[fidx]  = fy;
            pp->psd[fidx] = (ky == 0u && kx == 0u) ? 0.0 : (wsym * pow(fr2 + invl2, -11.0 / 6.0));
        }
    }

    for (uint32_t blk = 0; blk < pp->nblocks; blk++)
    {
        uint32_t s0       = blk * B;
        uint32_t b        = (s0 + B <= n_m) ? B : (n_m - s0);
        uint32_t D        = P * b;
        pp->sxx_unit[blk] = (double *) calloc((size_t) D * D, sizeof(double));
        pp->syx_unit[blk] = (double *) calloc((size_t) b * D, sizeof(double));
        if (!pp->sxx_unit[blk] || !pp->syx_unit[blk])
        {
            free(M);
            eofpf_phys_free(pp);
            return -1;
        }
    }

    /* 2D FFT each dual mode W[m] into half-plane Fourier tables (parallel across modes). */
    uint32_t m;
#pragma omp parallel for schedule(static)
    for (m = 0; m < n_m; m++)
    {
        double *re = (double *) calloc((size_t) npad * npad, sizeof(double));
        double *im = (double *) calloc((size_t) npad * npad, sizeof(double));
        if (re && im)
        {
            const double *wm = M + (size_t) m * npix;
            uint32_t      cy = (ny < npad) ? ny : npad;
            uint32_t      cx = (nx < npad) ? nx : npad;
            for (uint32_t y = 0; y < cy; y++)
            {
                memcpy(re + (size_t) y * npad, wm + (size_t) y * nx, cx * sizeof(double));
            }
            fft2d_f64(re, im, npad);
            float *dr = pp->wf_re + (size_t) m * nf;
            float *di = pp->wf_im + (size_t) m * nf;
            for (uint32_t ky = 0; ky < npad; ky++)
            {
                for (uint32_t kx = 0; kx < nh; kx++)
                {
                    uint32_t fidx = ky * nh + kx;
                    dr[fidx]      = (float) re[(size_t) ky * npad + kx];
                    di[fidx]      = (float) im[(size_t) ky * npad + kx];
                }
            }
        }
        free(re);
        free(im);
    }

    free(M);
    pp->ready = 1;
    return 1;
#else
    (void) eff_modes;
    (void) B;
    (void) P;
    (void) pup_diam;
    (void) dm_dx;
    (void) l0_m;
    return -1;
#endif
}

int eofpf_phys_parse_wind_summary(EOFPF_PHYS_PRIOR *pp,
                                  const float      *wl_tbl,
                                  uint32_t          ncol,
                                  uint32_t          nrow,
                                  int              *wind_switched_out)
{
    if (wind_switched_out != NULL)
    {
        *wind_switched_out = 0;
    }
    if (pp == NULL || wl_tbl == NULL || ncol < 16 || nrow == 0)
    {
        return 0;
    }

    double   vx[EOFPF_MAX_WL_LAYER];
    double   vy[EOFPF_MAX_WL_LAYER];
    double   wt[EOFPF_MAX_WL_LAYER];
    int      nl     = 0;
    double   w_sum  = 0.0;
    double   w_stat = 0.0;
    uint32_t nr     = (nrow < EOFPF_MAX_WL_LAYER) ? nrow : EOFPF_MAX_WL_LAYER;

    for (uint32_t r = 0; r < nr; r++)
    {
        const float *row = wl_tbl + (size_t) r * ncol;
        if (row[15] < 0.5f)
        {
            continue;
        }
        double lx = (double) row[0];
        double ly = (double) row[1];
        double lw = (double) row[8]; /* frac_k */
        if (!isfinite(lw) || lw <= 0.005)
        {
            lw = (double) row[5]; /* pk_k fallback */
        }
        if (!isfinite(lx) || !isfinite(ly) || !isfinite(lw) || lw <= 0.005)
        {
            continue;
        }
        if (hypot(lx, ly) < 0.15)
        {
            w_stat += lw; /* track quasi-static / petal layer weight */
            continue;
        }
        vx[nl] = lx;
        vy[nl] = ly;
        wt[nl] = lw;
        w_sum += lw;
        nl++;
    }
    if (nl == 0 || w_sum <= 1.0e-12)
    {
        return 0;
    }

    double vbx = 0.0;
    double vby = 0.0;
    for (int l = 0; l < nl; l++)
    {
        wt[l] /= w_sum;
        vbx   += wt[l] * vx[l];
        vby   += wt[l] * vy[l];
    }
    double vvar = 0.0;
    for (int l = 0; l < nl; l++)
    {
        double dxv = vx[l] - vbx;
        double dyv = vy[l] - vby;
        vvar += wt[l] * (dxv * dxv + dyv * dyv);
    }

    if ((pp->has_wind_summary || pp->has_layers) && wind_switched_out != NULL)
    {
        double dv   = hypot(vbx - pp->vbar_x, vby - pp->vbar_y);
        double vref = hypot(pp->vbar_x, pp->vbar_y);
        double thr  = (3.0 > 0.25 * vref) ? 3.0 : (0.25 * vref);
        if (dv > thr)
        {
            *wind_switched_out = 1;
        }
    }
    double sfrac = (w_sum + w_stat > 1.0e-12) ? (w_stat / (w_sum + w_stat)) : 0.0;
    if (sfrac > 0.95)
    {
        sfrac = 0.95;
    }
    pp->vbar_x           = vbx;
    pp->vbar_y           = vby;
    pp->v_std            = sqrt(vvar);
    pp->static_frac      = sfrac;
    pp->n_layers         = nl;
    pp->has_wind_summary = 1;
    return 1;
}

int eofpf_phys_update_layers(EOFPF_PHYS_PRIOR *pp,
                             const float      *wl_tbl,
                             uint32_t          ncol,
                             uint32_t          nrow,
                             float             lat_fr,
                             float             frate_hz,
                             int              *wind_switched_out)
{
    if (wind_switched_out != NULL)
    {
        *wind_switched_out = 0;
    }
    if (pp == NULL || !pp->ready || wl_tbl == NULL || ncol < 16 || nrow == 0)
    {
        return 0;
    }

    double vx[EOFPF_MAX_WL_LAYER];
    double vy[EOFPF_MAX_WL_LAYER];
    double wt[EOFPF_MAX_WL_LAYER];
    int    nl     = 0;
    double w_sum  = 0.0;
    double w_stat = 0.0;
    uint32_t nr   = (nrow < EOFPF_MAX_WL_LAYER) ? nrow : EOFPF_MAX_WL_LAYER;

    for (uint32_t r = 0; r < nr; r++)
    {
        const float *row = wl_tbl + (size_t) r * ncol;
        if (row[15] < 0.5f)
        {
            continue;
        }
        double lx = (double) row[0];
        double ly = (double) row[1];
        double lw = (double) row[8]; /* frac_k */
        if (!isfinite(lw) || lw <= 0.005)
        {
            lw = (double) row[5]; /* pk_k fallback */
        }
        if (!isfinite(lx) || !isfinite(ly) || !isfinite(lw) || lw <= 0.005)
        {
            continue;
        }
        if (hypot(lx, ly) < 0.15)
        {
            w_stat += lw; /* track quasi-static / petal layer weight */
            continue;
        }
        vx[nl] = lx;
        vy[nl] = ly;
        wt[nl] = lw;
        w_sum += lw;
        nl++;
    }
    if (nl == 0 || w_sum <= 1.0e-12)
    {
        return 0;
    }

    double vbx = 0.0;
    double vby = 0.0;
    for (int l = 0; l < nl; l++)
    {
        wt[l] /= w_sum;
        vbx   += wt[l] * vx[l];
        vby   += wt[l] * vy[l];
    }
    double vvar = 0.0;
    for (int l = 0; l < nl; l++)
    {
        double dxv = vx[l] - vbx;
        double dyv = vy[l] - vby;
        vvar += wt[l] * (dxv * dxv + dyv * dyv);
    }

    if ((pp->has_wind_summary || pp->has_layers) && wind_switched_out != NULL)
    {
        double dv   = hypot(vbx - pp->vbar_x, vby - pp->vbar_y);
        double vref = hypot(pp->vbar_x, pp->vbar_y);
        double thr  = (3.0 > 0.25 * vref) ? 3.0 : (0.25 * vref);
        if (dv > thr)
        {
            *wind_switched_out = 1;
        }
    }
    double sfrac = (w_sum + w_stat > 1.0e-12) ? (w_stat / (w_sum + w_stat)) : 0.0;
    if (sfrac > 0.95)
    {
        sfrac = 0.95;
    }
    pp->vbar_x           = vbx;
    pp->vbar_y           = vby;
    pp->v_std            = sqrt(vvar);
    pp->static_frac      = sfrac;
    pp->n_layers         = nl;
    pp->has_wind_summary = 1;

    uint32_t P       = pp->P;
    uint32_t li      = (uint32_t) ((lat_fr >= 0.0f) ? lat_fr : 2.0f);
    double   la      = (double) lat_fr - (double) li;
    uint32_t max_lag = li + P;
    if (max_lag > 96u)
    {
        max_lag = 96u;
    }
    uint8_t need[98];
    memset(need, 0, sizeof(need));
    for (uint32_t m = 0; m < P; m++)
    {
        need[m] = 1;
    }
    for (uint32_t m = li; m <= li + P && m <= max_lag; m++)
    {
        need[m] = 1;
    }
    need[0] = 1;
    if (1u <= max_lag)
    {
        need[1] = 1;
    }

    double   dt   = (frate_hz > 1.0f) ? (1.0 / (double) frate_hz) : 0.001;
    uint32_t nf   = pp->nf;
    uint32_t B    = pp->B;
    double  *ph_r = (double *) malloc(nf * sizeof(double));
    double  *ph_i = (double *) malloc(nf * sizeof(double));
    double  *A_b  = (double *) malloc((size_t) B * nf * sizeof(double));
    double  *B_b  = (double *) malloc((size_t) B * nf * sizeof(double));
    double  *T1   = (double *) malloc((size_t) B * nf * sizeof(double));
    double  *T2   = (double *) malloc((size_t) B * nf * sizeof(double));
    double  *Rlag = (double *) malloc((size_t) (max_lag + 1u) * B * B * sizeof(double));
    if (!ph_r || !ph_i || !A_b || !B_b || !T1 || !T2 || !Rlag)
    {
        free(ph_r);
        free(ph_i);
        free(A_b);
        free(B_b);
        free(T1);
        free(T2);
        free(Rlag);
        return -1;
    }

    for (uint32_t blk = 0; blk < pp->nblocks; blk++)
    {
        uint32_t s0 = blk * B;
        uint32_t b  = (s0 + B <= pp->n_modes) ? B : (pp->n_modes - s0);
        uint32_t D  = P * b;

        for (uint32_t j = 0; j < b; j++)
        {
            const float *sr = pp->wf_re + (size_t) (s0 + j) * nf;
            const float *si = pp->wf_im + (size_t) (s0 + j) * nf;
            double      *dr = A_b + (size_t) j * nf;
            double      *di = B_b + (size_t) j * nf;
            for (uint32_t f = 0; f < nf; f++)
            {
                dr[f] = (double) sr[f];
                di[f] = (double) si[f];
            }
        }

        for (uint32_t lag = 0; lag <= max_lag; lag++)
        {
            if (!need[lag])
            {
                continue;
            }
            double tau = (double) lag * dt;
            for (uint32_t f = 0; f < nf; f++)
            {
                double cr = 0.0;
                double ci = 0.0;
                for (int l = 0; l < nl; l++)
                {
                    double arg = 2.0 * EP_PI * (pp->fx[f] * vx[l] + pp->fy[f] * vy[l]) * tau;
                    cr        += wt[l] * cos(arg);
                    ci        += wt[l] * sin(arg);
                }
                ph_r[f] = pp->psd[f] * cr;
                ph_i[f] = pp->psd[f] * ci;
            }

            uint32_t j;
#pragma omp parallel for schedule(static)
            for (j = 0; j < b; j++)
            {
                const double *ar  = A_b + (size_t) j * nf;
                const double *br  = B_b + (size_t) j * nf;
                double       *t1r = T1 + (size_t) j * nf;
                double       *t2r = T2 + (size_t) j * nf;
                for (uint32_t f = 0; f < nf; f++)
                {
                    t1r[f] = ar[f] * ph_r[f] - br[f] * ph_i[f];
                    t2r[f] = ar[f] * ph_i[f] + br[f] * ph_r[f];
                }
            }

            double *Rl = Rlag + (size_t) lag * b * b;
            cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasTrans, (int) b, (int) b, (int) nf, 1.0,
                        T1, (int) nf, A_b, (int) nf, 0.0, Rl, (int) b);
            cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasTrans, (int) b, (int) b, (int) nf, 1.0,
                        T2, (int) nf, B_b, (int) nf, 1.0, Rl, (int) b);
        }

        /* Cache per-mode unit lag-0 and lag-1 diagonals for scale/noise calibration. */
        const double *R0 = Rlag;
        const double *R1 = (max_lag >= 1u) ? (Rlag + (size_t) b * b) : R0;
        for (uint32_t j = 0; j < b; j++)
        {
            pp->c0_unit[s0 + j] = R0[(size_t) j * b + j];
            pp->r1_unit[s0 + j] = R1[(size_t) j * b + j];
        }

        /* Assemble block-Toeplitz Sxx_unit [D x D] and Syx_unit [b x D]. */
        double *sxx = pp->sxx_unit[blk];
        double *syx = pp->syx_unit[blk];
        for (uint32_t k1 = 0; k1 < P; k1++)
        {
            for (uint32_t k2 = 0; k2 < P; k2++)
            {
                if (k2 >= k1)
                {
                    const double *Rb = Rlag + (size_t) (k2 - k1) * b * b;
                    for (uint32_t r = 0; r < b; r++)
                    {
                        memcpy(sxx + (size_t) (k1 * b + r) * D + k2 * b, Rb + (size_t) r * b,
                               b * sizeof(double));
                    }
                }
                else
                {
                    const double *Rb = Rlag + (size_t) (k1 - k2) * b * b;
                    for (uint32_t r = 0; r < b; r++)
                    {
                        for (uint32_t c = 0; c < b; c++)
                        {
                            sxx[(size_t) (k1 * b + r) * D + k2 * b + c] = Rb[(size_t) c * b + r];
                        }
                    }
                }
            }
        }
        for (uint32_t k = 0; k < P; k++)
        {
            uint32_t      l0  = (li + k <= max_lag) ? (li + k) : max_lag;
            uint32_t      l1  = (li + k + 1u <= max_lag) ? (li + k + 1u) : max_lag;
            const double *Ra  = Rlag + (size_t) l0 * b * b;
            const double *Rb  = Rlag + (size_t) l1 * b * b;
            double        om  = 1.0 - la;
            for (uint32_t r = 0; r < b; r++)
            {
                double *dst = syx + (size_t) r * D + k * b;
                for (uint32_t c = 0; c < b; c++)
                {
                    dst[c] = om * Ra[(size_t) r * b + c] + la * Rb[(size_t) r * b + c];
                }
            }
        }
    }

    free(ph_r);
    free(ph_i);
    free(A_b);
    free(B_b);
    free(T1);
    free(T2);
    free(Rlag);
    pp->has_layers = 1;
    return 1;
}

void eofpf_phys_blend_block(const EOFPF_PHYS_PRIOR *pp,
                            uint32_t                blk,
                            const double           *G_emp,
                            const double           *R_emp,
                            double                  w_emp,
                            double                  n_prior,
                            double                 *G_out,
                            double                 *R_out,
                            double                 *prior_y2_out)
{
    if (prior_y2_out != NULL)
    {
        *prior_y2_out = 0.0;
    }
    if (pp == NULL || !pp->has_layers || blk >= pp->nblocks || n_prior <= 0.0 || w_emp <= 1.0)
    {
        return;
    }
    uint32_t s0   = blk * pp->B;
    uint32_t b    = (s0 + pp->B <= pp->n_modes) ? pp->B : (pp->n_modes - s0);
    uint32_t P    = pp->P;
    uint32_t D    = P * b;
    double   invw = 1.0 / w_emp;

    const double *sxx = pp->sxx_unit[blk];
    const double *syx = pp->syx_unit[blk];

    /* Separate moving frozen-flow variance (alpha * c0_u) from quasi-static / petal / LWE
     * persistent variance (st[j], constant across all lags k >= 1) and white WFS noise (nv[j]):
     *   c0_e   = alpha * c0_u   + st + nv
     *   r1_e   = alpha * r1_u   + st
     *   rfar_e = alpha * rfar_u + st   (mean over k in [max(2, P/2) .. P-1])
     * Subtracting r1 and rfar isolates alpha without misattributing static/petal offsets to
     * fast frozen-flow advection or cross-mode coupling. */
    double sc[512];
    double st[512];
    double nv[512];
    double py2 = 0.0;
    uint32_t k0 = (P >= 4u) ? (P / 2u) : ((P >= 3u) ? (P - 1u) : 0u);
    for (uint32_t j = 0; j < b; j++)
    {
        double c0_e  = G_emp[(size_t) j * D + j] * invw;
        double r1_e  = (P >= 2u) ? (G_emp[(size_t) j * D + (b + j)] * invw) : (0.95 * c0_e);
        double c0_u  = pp->c0_unit[s0 + j];
        double r1_u  = pp->r1_unit[s0 + j];
        double a_max = (c0_u > 1.0e-30) ? (c0_e / c0_u) : 0.0;
        double a_ff  = (r1_u > 1.0e-30) ? (r1_e / r1_u) : a_max;
        if (a_ff < 0.0)
        {
            a_ff = 0.0;
        }
        if (a_ff > a_max)
        {
            a_ff = a_max;
        }
        double alpha  = a_ff;
        double s_stat = 0.0;
        int    sep_ok = 0;

        if (k0 >= 2u && c0_u > 1.0e-30 && r1_e > 0.0)
        {
            double   rfar_e = 0.0;
            double   rfar_u = 0.0;
            uint32_t nfar   = P - k0;
            for (uint32_t k = k0; k < P; k++)
            {
                rfar_e += G_emp[(size_t) j * D + (size_t) k * b + j] * invw;
                rfar_u += sxx[(size_t) j * D + (size_t) k * b + j];
            }
            rfar_e /= (double) nfar;
            rfar_u /= (double) nfar;

            double dr_u = r1_u - rfar_u;
            if (dr_u > 0.05 * c0_u)
            {
                sep_ok = 1;
                double a_sep = (r1_e - rfar_e) / dr_u;
                if (a_sep < 0.0)
                {
                    a_sep = 0.0;
                }
                if (a_sep < a_ff)
                {
                    alpha  = a_sep;
                    s_stat = r1_e - alpha * r1_u;
                    if (s_stat < 0.0)
                    {
                        s_stat = 0.0;
                    }
                }
            }
        }
        if (!sep_ok && pp->static_frac > 0.0 && r1_e > 0.0)
        {
            s_stat = pp->static_frac * r1_e;
            alpha  = (1.0 - pp->static_frac) * a_ff;
        }
        if (alpha * c0_u + s_stat > c0_e)
        {
            s_stat = c0_e - alpha * c0_u;
            if (s_stat < 0.0)
            {
                s_stat = 0.0;
                alpha  = a_max;
            }
        }
        double sig = alpha * c0_u + s_stat;
        double n_j = c0_e - sig;
        if (n_j < 1.0e-3 * c0_e)
        {
            n_j = 1.0e-3 * c0_e;
        }
        sc[j] = sqrt((alpha > 1.0e-12) ? alpha : 1.0e-12);
        st[j] = s_stat;
        nv[j] = n_j;
        py2  += n_prior * (sc[j] * sc[j] * c0_u + s_stat + n_j);
    }
    if (prior_y2_out != NULL)
    {
        *prior_y2_out = py2;
    }

    for (uint32_t k1 = 0; k1 < P; k1++)
    {
        for (uint32_t i = 0; i < b; i++)
        {
            uint32_t row_d = k1 * b + i;
            double   sci   = n_prior * sc[i];
            for (uint32_t k2 = 0; k2 < P; k2++)
            {
                for (uint32_t j = 0; j < b; j++)
                {
                    uint32_t col_d = k2 * b + j;
                    G_out[(size_t) row_d * D + col_d] +=
                        sci * sc[j] * sxx[(size_t) row_d * D + col_d];
                }
            }
            if (st[i] > 0.0)
            {
                double ns = n_prior * st[i];
                for (uint32_t k2 = 0; k2 < P; k2++)
                {
                    G_out[(size_t) row_d * D + (size_t) k2 * b + i] += ns;
                }
                R_out[(size_t) row_d * b + i] += ns;
            }
            G_out[(size_t) row_d * D + row_d] += n_prior * nv[i];
            for (uint32_t j = 0; j < b; j++)
            {
                /* R_out is [D x b] = X^T Y = Syx^T. */
                R_out[(size_t) row_d * b + j] +=
                    sci * sc[j] * syx[(size_t) j * D + row_d];
            }
        }
    }
    (void) R_emp;
}

/* ---------------------------------------------------------------------------
 * 3. Extended-Memory & Regime-Weighted Gram Library (`algo/eoflin`)
 * --------------------------------------------------------------------------- */

void eofpf_gram_free(EOFPF_GRAM_STATE *gs)
{
    if (gs == NULL)
    {
        return;
    }
    for (uint32_t k = 0; k < EOFPF_REG_MAX_K; k++)
    {
        free(gs->G[k]);
        free(gs->R[k]);
    }
    free(gs->g_off);
    free(gs->r_off);
    memset(gs, 0, sizeof(*gs));
}

int eofpf_gram_init(EOFPF_GRAM_STATE *gs,
                    uint32_t          eff_modes,
                    uint32_t          B,
                    uint32_t          P,
                    uint32_t          k_max)
{
    eofpf_gram_free(gs);
    if (k_max < 1u)
    {
        k_max = 1u;
    }
    if (k_max > EOFPF_REG_MAX_K)
    {
        k_max = EOFPF_REG_MAX_K;
    }
    uint32_t nblocks = (eff_modes + B - 1u) / B;
    gs->nblocks      = nblocks;
    gs->B            = B;
    gs->P            = P;
    gs->eff_modes    = eff_modes;
    gs->k_max        = k_max;
    gs->g_off        = (size_t *) calloc(nblocks, sizeof(size_t));
    gs->r_off        = (size_t *) calloc(nblocks, sizeof(size_t));
    if (!gs->g_off || !gs->r_off)
    {
        eofpf_gram_free(gs);
        return -1;
    }
    size_t go = 0;
    size_t ro = 0;
    for (uint32_t blk = 0; blk < nblocks; blk++)
    {
        uint32_t s0    = blk * B;
        uint32_t b     = (s0 + B <= eff_modes) ? B : (eff_modes - s0);
        uint32_t D     = P * b;
        gs->g_off[blk] = go;
        gs->r_off[blk] = ro;
        go            += (size_t) D * D;
        ro            += (size_t) D * b;
    }
    gs->g_tot = go;
    gs->r_tot = ro;
    for (int i = 0; i < EOFPF_REG_DIM; i++)
    {
        gs->desc_scale[i] = 1.0;
    }
    gs->last_xfer.best_merge_i     = -1;
    gs->last_xfer.best_merge_j     = -1;
    gs->last_xfer.best_merge_ratio = 1.0e30;
    for (uint32_t k = 0; k < k_max; k++)
    {
        gs->G[k] = (double *) calloc(go, sizeof(double));
        gs->R[k] = (double *) calloc(ro, sizeof(double));
        if (!gs->G[k] || !gs->R[k])
        {
            eofpf_gram_free(gs);
            return -1;
        }
    }
    return 0;
}

void eofpf_gram_discount_all(EOFPF_GRAM_STATE *gs, double factor)
{
    if (gs == NULL || factor >= 0.999999)
    {
        return;
    }
    for (uint32_t k = 0; k < gs->k_used; k++)
    {
        gs->w_eff[k]        *= factor;
        gs->y2_sum[k]       *= factor;
        gs->zoh2_sum[k]     *= factor;
        gs->sub_y2_sum[k]   *= factor;
        gs->sub_zoh2_sum[k] *= factor;
        double *gk       = gs->G[k];
        double *rk       = gs->R[k];
        size_t  gt       = gs->g_tot;
        size_t  rt       = gs->r_tot;
#pragma omp parallel for schedule(static) if (gt > 65536)
        for (size_t i = 0; i < gt; i++)
        {
            gk[i] *= factor;
        }
#pragma omp parallel for schedule(static) if (rt > 65536)
        for (size_t i = 0; i < rt; i++)
        {
            rk[i] *= factor;
        }
    }
}

static double desc_dist2_scaled(const EOFPF_GRAM_STATE *gs,
                                const double            a[EOFPF_REG_DIM],
                                const double            b[EOFPF_REG_DIM])
{
    double s = 0.0;
    for (int i = 0; i < EOFPF_REG_DIM; i++)
    {
        double sc = (gs != NULL && gs->desc_scale[i] > 0.0) ? gs->desc_scale[i] : 1.0;
        double d  = sc * (a[i] - b[i]);
        s        += d * d;
    }
    return s;
}

uint32_t eofpf_gram_select_anchor(EOFPF_GRAM_STATE *gs,
                                  const double      desc_now[EOFPF_REG_DIM],
                                  double            rlim)
{
    if (gs->k_max <= 1u)
    {
        if (gs->k_used == 0u)
        {
            gs->k_used = 1u;
            memcpy(gs->desc[0], desc_now, sizeof(double) * EOFPF_REG_DIM);
        }
        gs->cur_k         = 0u;
        gs->last_visit[0] = ++gs->visit_seq;
        return 0u;
    }
    if (gs->k_used == 0u)
    {
        gs->k_used = 1u;
        memcpy(gs->desc[0], desc_now, sizeof(double) * EOFPF_REG_DIM);
        gs->cur_k         = 0u;
        gs->last_visit[0] = ++gs->visit_seq;
        return 0u;
    }
    return eofpf_gram_select_anchor_mode(gs, desc_now, rlim, gs->desc_mode[0]);
}

static void eofpf_gram_compact_drop(EOFPF_GRAM_STATE *gs, uint32_t drop_k);

uint32_t eofpf_gram_select_anchor_mode(EOFPF_GRAM_STATE *gs,
                                       const double      desc_now[EOFPF_REG_DIM],
                                       double            rlim,
                                       uint8_t           cur_mode)
{
    if (gs->k_max <= 1u)
    {
        if (gs->k_used == 0u || gs->desc_mode[0] != cur_mode)
        {
            gs->k_used       = 1u;
            gs->desc_mode[0] = cur_mode;
            memcpy(gs->desc[0], desc_now, sizeof(double) * EOFPF_REG_DIM);
        }
        gs->cur_k         = 0u;
        gs->last_visit[0] = ++gs->visit_seq;
        return 0u;
    }
    if (gs->k_used == 0u)
    {
        gs->k_used       = 1u;
        gs->desc_mode[0] = cur_mode;
        memcpy(gs->desc[0], desc_now, sizeof(double) * EOFPF_REG_DIM);
        gs->cur_k         = 0u;
        gs->last_visit[0] = ++gs->visit_seq;
        return 0u;
    }

    /* Search ONLY anchors sharing cur_mode so modal-bootstrap (mode 0) and wind/external
     * descriptors (mode >= 1) never mix in incompatible coordinate spaces. */
    int32_t best_k  = -1;
    double  best_d2 = 1.0e30;
    for (uint32_t k = 0u; k < gs->k_used; k++)
    {
        if (gs->desc_mode[k] != cur_mode)
        {
            continue;
        }
        double d2 = desc_dist2_scaled(gs, desc_now, gs->desc[k]);
        if (d2 < best_d2)
        {
            best_d2 = d2;
            best_k  = (int32_t) k;
        }
    }

    if (best_k < 0 || best_d2 > rlim * rlim)
    {
        /* If library is full and a stale mode-0 bootstrap orphan exists, evict it to make room. */
        if (gs->k_used >= gs->k_max && cur_mode >= 1u)
        {
            for (uint32_t k = 0u; k < gs->k_used; k++)
            {
                if (gs->desc_mode[k] == 0u)
                {
                    eofpf_gram_compact_drop(gs, k);
                    gs->n_merges++;
                    break;
                }
            }
        }
        if (gs->k_used < gs->k_max)
        {
            uint32_t nk        = gs->k_used++;
            gs->desc_mode[nk]  = cur_mode;
            memcpy(gs->desc[nk], desc_now, sizeof(double) * EOFPF_REG_DIM);
            gs->cur_k          = nk;
            gs->last_visit[nk] = ++gs->visit_seq;
            return nk;
        }
        if (best_k < 0)
        {
            /* Fallback: overwrite slot 0 cleanly if no matching-mode anchor existed */
            best_k            = 0;
            gs->desc_mode[0]  = cur_mode;
            memcpy(gs->desc[0], desc_now, sizeof(double) * EOFPF_REG_DIM);
            gs->cur_k         = 0u;
            gs->last_visit[0] = ++gs->visit_seq;
            return 0u;
        }
    }

    uint32_t bk = (uint32_t) best_k;
    for (int i = 0; i < EOFPF_REG_DIM; i++)
    {
        gs->desc[bk][i] = 0.90 * gs->desc[bk][i] + 0.10 * desc_now[i];
    }
    gs->cur_k          = bk;
    gs->last_visit[bk] = ++gs->visit_seq;
    return bk;
}

void eofpf_gram_accum_block(EOFPF_GRAM_STATE *gs,
                            uint32_t          anchor,
                            uint32_t          blk,
                            const double     *dG,
                            const double     *dR,
                            double            decay)
{
    uint32_t s0   = blk * gs->B;
    uint32_t b    = (s0 + gs->B <= gs->eff_modes) ? gs->B : (gs->eff_modes - s0);
    uint32_t D    = gs->P * b;
    size_t   ng   = (size_t) D * D;
    size_t   nr   = (size_t) D * b;
    double  *gptr = gs->G[anchor] + gs->g_off[blk];
    double  *rptr = gs->R[anchor] + gs->r_off[blk];

    if (decay < 0.999999)
    {
#pragma omp parallel for schedule(static) if (ng > 65536)
        for (size_t i = 0; i < ng; i++)
        {
            gptr[i] = decay * gptr[i] + dG[i];
        }
        for (size_t i = 0; i < nr; i++)
        {
            rptr[i] = decay * rptr[i] + dR[i];
        }
    }
    else
    {
#pragma omp parallel for schedule(static) if (ng > 65536)
        for (size_t i = 0; i < ng; i++)
        {
            gptr[i] += dG[i];
        }
        for (size_t i = 0; i < nr; i++)
        {
            rptr[i] += dR[i];
        }
    }
}

void eofpf_gram_blend_block(const EOFPF_GRAM_STATE *gs,
                            uint32_t                blk,
                            const double            desc_now[EOFPF_REG_DIM],
                            double                  kappa,
                            double                  bw,
                            double                 *G_out,
                            double                 *R_out,
                            double                 *w_out)
{
    uint32_t s0 = blk * gs->B;
    uint32_t b  = (s0 + gs->B <= gs->eff_modes) ? gs->B : (gs->eff_modes - s0);
    uint32_t D  = gs->P * b;
    size_t   ng = (size_t) D * D;
    size_t   nr = (size_t) D * b;

    memset(G_out, 0, ng * sizeof(double));
    memset(R_out, 0, nr * sizeof(double));
    double w_tot = 0.0;

    if (kappa < 0.0)
    {
        kappa = 0.0;
    }
    if (kappa > 1.0)
    {
        kappa = 1.0;
    }
    double inv_2bw2 = (bw > 1.0e-6) ? (0.5 / (bw * bw)) : 0.0;
    double wk_arr[EOFPF_REG_MAX_K];
    double w_raw     = 0.0;
    double w_sum_all = 0.0;
    for (uint32_t k = 0; k < gs->k_used; k++)
    {
        double we = (gs->w_eff[k] > 0.0) ? gs->w_eff[k] : 0.0;
        double wk = 1.0;
        if (gs->k_used > 1u && inv_2bw2 > 0.0)
        {
            double d2 = desc_dist2_scaled(gs, desc_now, gs->desc[k]);
            wk        = kappa + (1.0 - kappa) * exp(-d2 * inv_2bw2);
        }
        wk_arr[k]  = wk;
        w_raw     += wk * we;
        w_sum_all += we;
    }

    /* Sample-sufficiency floor: prevent transient gusts or newly spawned anchors from starving
     * a D-parameter block-EOF solve below min(0.25 * w_sum_all, 4 * D) effective frames. */
    double w_floor = fmin(0.25 * w_sum_all, 4.0 * (double) D);
    if (gs->k_used > 1u && w_raw < w_floor && w_sum_all > w_raw + 1.0e-9)
    {
        double alpha = (w_floor - w_raw) / (w_sum_all - w_raw);
        if (alpha > 1.0) alpha = 1.0;
        if (alpha > 0.0)
        {
            for (uint32_t k = 0; k < gs->k_used; k++)
            {
                wk_arr[k] = (1.0 - alpha) * wk_arr[k] + alpha;
            }
        }
    }

    for (uint32_t k = 0; k < gs->k_used; k++)
    {
        if (gs->w_eff[k] <= 0.0)
        {
            continue;
        }
        double        wk = wk_arr[k];
        const double *gk = gs->G[k] + gs->g_off[blk];
        const double *rk = gs->R[k] + gs->r_off[blk];
#pragma omp parallel for schedule(static) if (ng > 65536)
        for (size_t i = 0; i < ng; i++)
        {
            G_out[i] += wk * gk[i];
        }
        for (size_t i = 0; i < nr; i++)
        {
            R_out[i] += wk * rk[i];
        }
        w_tot += wk * gs->w_eff[k];
    }
    if (w_out != NULL)
    {
        *w_out = w_tot;
    }
}

void eofpf_gram_compute_weights(const EOFPF_GRAM_STATE *gs,
                                const double            desc_now[EOFPF_REG_DIM],
                                double                  kappa,
                                double                  bw,
                                double                  wk_out[EOFPF_REG_MAX_K],
                                double                  share_out[EOFPF_REG_MAX_K],
                                double                 *w_emp_out,
                                double                 *w_tot_out)
{
    for (uint32_t k = 0; k < EOFPF_REG_MAX_K; k++)
    {
        if (wk_out != NULL)
        {
            wk_out[k] = 0.0;
        }
        if (share_out != NULL)
        {
            share_out[k] = 0.0;
        }
    }
    double w_emp = 0.0;
    double w_tot = 0.0;
    if (gs == NULL || gs->k_used == 0u)
    {
        if (w_emp_out != NULL)
        {
            *w_emp_out = 0.0;
        }
        if (w_tot_out != NULL)
        {
            *w_tot_out = 0.0;
        }
        return;
    }
    if (kappa < 0.0)
    {
        kappa = 0.0;
    }
    if (kappa > 1.0)
    {
        kappa = 1.0;
    }
    double inv_2bw2 = (bw > 1.0e-6) ? (0.5 / (bw * bw)) : 0.0;
    double contrib[EOFPF_REG_MAX_K];
    for (uint32_t k = 0; k < gs->k_used; k++)
    {
        double wk = 1.0;
        if (gs->k_used > 1u && inv_2bw2 > 0.0)
        {
            double d2 = desc_dist2_scaled(gs, desc_now, gs->desc[k]);
            wk        = kappa + (1.0 - kappa) * exp(-d2 * inv_2bw2);
        }
        if (wk_out != NULL)
        {
            wk_out[k] = wk;
        }
        double we  = (gs->w_eff[k] > 0.0) ? gs->w_eff[k] : 0.0;
        contrib[k] = wk * we;
        w_emp     += contrib[k];
        w_tot     += we;
    }
    if (share_out != NULL && w_emp > 1.0e-12)
    {
        for (uint32_t k = 0; k < gs->k_used; k++)
        {
            share_out[k] = contrib[k] / w_emp;
        }
    }
    if (w_emp_out != NULL)
    {
        *w_emp_out = w_emp;
    }
    if (w_tot_out != NULL)
    {
        *w_tot_out = w_tot;
    }
}

void eofpf_gram_set_scales(EOFPF_GRAM_STATE *gs, const double scales[EOFPF_REG_DIM])
{
    if (gs == NULL || scales == NULL)
    {
        return;
    }
    for (int i = 0; i < EOFPF_REG_DIM; i++)
    {
        gs->desc_scale[i] = (isfinite(scales[i]) && scales[i] > 0.0) ? scales[i] : 1.0;
    }
}

void eofpf_gram_set_anchor_mode(EOFPF_GRAM_STATE *gs, uint32_t anchor, uint8_t mode)
{
    if (gs == NULL || anchor >= EOFPF_REG_MAX_K)
    {
        return;
    }
    gs->desc_mode[anchor] = mode;
}

/* Extract compact block-0 sub-Gram (b_sub <= 16, P_sub <= 8 => D_sub <= 128) for fast O(0.1 ms)
 * transfer-loss, exact merge verification, and causal OOS bandwidth scoring. */
static void extract_sub_gram(const EOFPF_GRAM_STATE *gs,
                             uint32_t                k,
                             uint32_t               *b_sub_out,
                             uint32_t               *p_sub_out,
                             uint32_t               *m_off_out,
                             double                 *G_sub,
                             double                 *R_sub)
{
    uint32_t b_full = (gs->B <= gs->eff_modes) ? gs->B : gs->eff_modes;
    uint32_t P_full = gs->P;
    uint32_t b_sub  = (b_full < 16u) ? b_full : 16u;
    uint32_t m_off  = (b_full >= 32u) ? 16u : 0u;
    uint32_t P_sub  = (P_full < 8u) ? P_full : 8u;
    uint32_t D_full = P_full * b_full;
    uint32_t D_sub  = P_sub * b_sub;
    const double *G0 = gs->G[k];
    const double *R0 = gs->R[k];

    *b_sub_out = b_sub;
    *p_sub_out = P_sub;
    if (m_off_out != NULL)
    {
        *m_off_out = m_off;
    }

    for (uint32_t r_p = 0; r_p < P_sub; r_p++)
    {
        for (uint32_t r_m = 0; r_m < b_sub; r_m++)
        {
            uint32_t rf = r_p * b_full + (m_off + r_m);
            uint32_t rs = r_p * b_sub + r_m;
            for (uint32_t c_p = 0; c_p < P_sub; c_p++)
            {
                for (uint32_t c_m = 0; c_m < b_sub; c_m++)
                {
                    uint32_t cf = c_p * b_full + (m_off + c_m);
                    uint32_t cs = c_p * b_sub + c_m;
                    G_sub[(size_t) rs * D_sub + cs] = G0[(size_t) rf * D_full + cf];
                }
            }
            for (uint32_t jm = 0; jm < b_sub; jm++)
            {
                R_sub[(size_t) rs * b_sub + jm] = R0[(size_t) rf * b_full + (m_off + jm)];
            }
        }
    }
}

/* ZOH-centered ridge solve: solve (G + lam I) dW = (R - G * W_ZOH), then W = W_ZOH + dW.
 * Prevents DC-shrinkage bias on high-persistence Stage-1 modes when reg_rel ~ 0.04. */
static int solve_sub_zoh_ridge(uint32_t      D_sub,
                               uint32_t      b_sub,
                               const double *G_sub,
                               const double *R_sub,
                               double        lam,
                               double       *W_out,
                               double       *df_out)
{
    size_t  db    = (size_t) D_sub * b_sub;
    double *R_inc = (double *) malloc(sizeof(double) * db);
    if (R_inc == NULL)
    {
        return -1;
    }
    for (uint32_t d = 0; d < D_sub; d++)
    {
        for (uint32_t j = 0; j < b_sub; j++)
        {
            /* Column j of W_ZOH is e_j (lag-0 self mode j), so (G * W_ZOH)[d, j] = G[d, j] */
            R_inc[(size_t) d * b_sub + j] =
                R_sub[(size_t) d * b_sub + j] - G_sub[(size_t) d * D_sub + j];
        }
    }
    int rc = rv_cholesky_solve_ridge(D_sub, b_sub, G_sub, R_inc, lam, W_out, df_out);
    free(R_inc);
    if (rc == 0)
    {
        for (uint32_t j = 0; j < b_sub; j++)
        {
            W_out[(size_t) j * b_sub + j] += 1.0;
        }
    }
    return rc;
}

/* Exact sub-block ZOH squared error and residual SSE using exact tracked sub_y2/sub_zoh2 */
static void sub_gram_energies(uint32_t      D_sub,
                              uint32_t      b_sub,
                              const double *G_sub,
                              const double *R_sub,
                              const double *W_sub,
                              double        y2_exact,
                              double        z2_exact,
                              double        z2_fallback,
                              double       *z2_out,
                              double       *sse_out)
{
    double tr_g0 = 0.0;
    for (uint32_t m = 0; m < b_sub; m++)
    {
        tr_g0 += G_sub[(size_t) m * D_sub + m];
    }
    double y2 = (isfinite(y2_exact) && y2_exact > 1.0e-30) ? y2_exact : tr_g0;
    double z2 = (isfinite(z2_exact) && z2_exact > 1.0e-30) ? z2_exact : z2_fallback;
    *z2_out   = z2;

    if (sse_out != NULL && W_sub != NULL)
    {
        double tr_wr  = 0.0;
        double tr_wgw = 0.0;
        for (uint32_t d = 0; d < D_sub; d++)
        {
            for (uint32_t j = 0; j < b_sub; j++)
            {
                double wdj = W_sub[(size_t) d * b_sub + j];
                tr_wr     += wdj * R_sub[(size_t) d * b_sub + j];
            }
        }
        for (uint32_t i = 0; i < D_sub; i++)
        {
            const double *gi = G_sub + (size_t) i * D_sub;
            for (uint32_t j = 0; j < b_sub; j++)
            {
                double gw_ij = 0.0;
                for (uint32_t c = 0; c < D_sub; c++)
                {
                    gw_ij += gi[c] * W_sub[(size_t) c * b_sub + j];
                }
                tr_wgw += W_sub[(size_t) i * b_sub + j] * gw_ij;
            }
        }
        double sse = y2 - 2.0 * tr_wr + tr_wgw;
        double flr = 0.05 * z2;
        if (!isfinite(sse) || sse < flr)
        {
            sse = flr;
        }
        *sse_out = sse;
    }
}

void eofpf_gram_compute_xfer(EOFPF_GRAM_STATE *gs,
                             double            reg_rel,
                             double            min_w_eff,
                             double            tau_corr)
{
    if (gs == NULL || gs->k_used < 2u || gs->nblocks == 0u)
    {
        if (gs != NULL)
        {
            gs->last_xfer.K                = gs->k_used;
            gs->last_xfer.best_merge_i     = -1;
            gs->last_xfer.best_merge_j     = -1;
            gs->last_xfer.best_merge_ratio = 1.0e30;
            gs->last_xfer.intrinsic_k_2pct = gs->k_used;
            gs->last_xfer.intrinsic_k_5pct = gs->k_used;
        }
        return;
    }

    uint32_t K      = gs->k_used;
    uint32_t b_full = (gs->B <= gs->eff_modes) ? gs->B : gs->eff_modes;
    uint32_t b_sub  = (b_full < 16u) ? b_full : 16u;
    uint32_t P_sub  = (gs->P < 8u) ? gs->P : 8u;
    uint32_t D_sub  = P_sub * b_sub;
    size_t   dd     = (size_t) D_sub * D_sub;
    size_t   db     = (size_t) D_sub * b_sub;

    double *G_all = (double *) calloc((size_t) K * dd, sizeof(double));
    double *R_all = (double *) calloc((size_t) K * db, sizeof(double));
    double *W_all = (double *) calloc((size_t) K * db, sizeof(double));
    if (!G_all || !R_all || !W_all)
    {
        free(G_all);
        free(R_all);
        free(W_all);
        return;
    }

    const double *G_ptrs[EOFPF_REG_MAX_K];
    const double *W_ptrs[EOFPF_REG_MAX_K];
    double        n_arr[EOFPF_REG_MAX_K];
    double        z2_arr[EOFPF_REG_MAX_K];
    double        ms_arr[EOFPF_REG_MAX_K];
    double        df_arr[EOFPF_REG_MAX_K];

    double frac_sub = (double) b_sub / (double) (gs->eff_modes > 0u ? gs->eff_modes : 1u);
    for (uint32_t k = 0; k < K; k++)
    {
        G_ptrs[k] = NULL;
        W_ptrs[k] = NULL;
        n_arr[k]  = gs->w_eff[k];
        z2_arr[k] = gs->zoh2_sum[k] * frac_sub;
        ms_arr[k] = 0.0;
        df_arr[k] = 0.0;

        if (gs->w_eff[k] < min_w_eff || gs->zoh2_sum[k] <= 1.0e-30)
        {
            continue;
        }
        double *Gk = G_all + (size_t) k * dd;
        double *Rk = R_all + (size_t) k * db;
        double *Wk = W_all + (size_t) k * db;
        uint32_t bs_chk = 0, ps_chk = 0;
        extract_sub_gram(gs, k, &bs_chk, &ps_chk, NULL, Gk, Rk);

        double tr = 0.0;
        for (uint32_t d = 0; d < D_sub; d++)
        {
            tr += Gk[(size_t) d * D_sub + d];
        }
        double lam = fmax(reg_rel, 1.0e-4) * fmax(tr / (double) D_sub, 1.0e-12);
        double df  = 0.0;
        if (solve_sub_zoh_ridge(D_sub, b_sub, Gk, Rk, lam, Wk, &df) == 0)
        {
            double z2_sub = 0.0, res_ss = 0.0;
            sub_gram_energies(D_sub, b_sub, Gk, Rk, Wk, gs->sub_y2_sum[k], gs->sub_zoh2_sum[k],
                              gs->zoh2_sum[k] * frac_sub, &z2_sub, &res_ss);
            z2_arr[k] = z2_sub;
            G_ptrs[k] = Gk;
            W_ptrs[k] = Wk;
            ms_arr[k] = res_ss / (fmax(gs->w_eff[k], 1.0) * (double) b_sub);
            df_arr[k] = df;
        }
    }

    rv_gram_xfer_block(K, D_sub, b_sub, G_ptrs, W_ptrs, n_arr, z2_arr, ms_arr, df_arr, min_w_eff,
                       tau_corr, &gs->last_xfer);

    free(G_all);
    free(R_all);
    free(W_all);
}

static void eofpf_gram_compact_drop(EOFPF_GRAM_STATE *gs, uint32_t drop_k)
{
    if (drop_k >= gs->k_used || gs->k_used <= 1u)
    {
        return;
    }
    double *g_freed = gs->G[drop_k];
    double *r_freed = gs->R[drop_k];
    for (uint32_t k = drop_k; k + 1u < gs->k_used; k++)
    {
        memcpy(gs->desc[k], gs->desc[k + 1u], sizeof(double) * EOFPF_REG_DIM);
        gs->w_eff[k]        = gs->w_eff[k + 1u];
        gs->y2_sum[k]       = gs->y2_sum[k + 1u];
        gs->zoh2_sum[k]     = gs->zoh2_sum[k + 1u];
        gs->sub_y2_sum[k]   = gs->sub_y2_sum[k + 1u];
        gs->sub_zoh2_sum[k] = gs->sub_zoh2_sum[k + 1u];
        gs->cum_frames[k]  = gs->cum_frames[k + 1u];
        gs->n_assigns[k]   = gs->n_assigns[k + 1u];
        gs->first_frame[k] = gs->first_frame[k + 1u];
        gs->last_visit[k]  = gs->last_visit[k + 1u];
        gs->desc_mode[k]   = gs->desc_mode[k + 1u];
        gs->G[k]           = gs->G[k + 1u];
        gs->R[k]           = gs->R[k + 1u];
    }
    uint32_t last         = gs->k_used - 1u;
    gs->G[last]           = g_freed;
    gs->R[last]           = r_freed;
    memset(gs->G[last], 0, sizeof(double) * gs->g_tot);
    memset(gs->R[last], 0, sizeof(double) * gs->r_tot);
    memset(gs->desc[last], 0, sizeof(double) * EOFPF_REG_DIM);
    gs->w_eff[last]        = 0.0;
    gs->y2_sum[last]       = 0.0;
    gs->zoh2_sum[last]     = 0.0;
    gs->sub_y2_sum[last]   = 0.0;
    gs->sub_zoh2_sum[last] = 0.0;
    gs->cum_frames[last]  = 0;
    gs->n_assigns[last]   = 0;
    gs->first_frame[last] = 0;
    gs->last_visit[last]  = 0;
    gs->desc_mode[last]   = 0;
    gs->k_used--;
    if (gs->cur_k == drop_k)
    {
        gs->cur_k = 0u;
    }
    else if (gs->cur_k > drop_k)
    {
        gs->cur_k--;
    }
}

static void eofpf_gram_merge_into(EOFPF_GRAM_STATE *gs, uint32_t ui, uint32_t uj)
{
    double ni   = fmax(gs->w_eff[ui], 1.0);
    double nj   = fmax(gs->w_eff[uj], 1.0);
    double nsum = ni + nj;
    for (int d = 0; d < EOFPF_REG_DIM; d++)
    {
        gs->desc[ui][d] = (ni * gs->desc[ui][d] + nj * gs->desc[uj][d]) / nsum;
    }
    gs->w_eff[ui]        += gs->w_eff[uj];
    gs->y2_sum[ui]       += gs->y2_sum[uj];
    gs->zoh2_sum[ui]     += gs->zoh2_sum[uj];
    gs->sub_y2_sum[ui]   += gs->sub_y2_sum[uj];
    gs->sub_zoh2_sum[ui] += gs->sub_zoh2_sum[uj];
    gs->cum_frames[ui]   += gs->cum_frames[uj];
    gs->n_assigns[ui]    += gs->n_assigns[uj];
    if (gs->first_frame[uj] > 0 &&
        (gs->first_frame[ui] == 0 || gs->first_frame[uj] < gs->first_frame[ui]))
    {
        gs->first_frame[ui] = gs->first_frame[uj];
    }
    if (gs->last_visit[uj] > gs->last_visit[ui])
    {
        gs->last_visit[ui] = gs->last_visit[uj];
    }
    for (size_t q = 0; q < gs->g_tot; q++)
    {
        gs->G[ui][q] += gs->G[uj][q];
    }
    for (size_t q = 0; q < gs->r_tot; q++)
    {
        gs->R[ui][q] += gs->R[uj][q];
    }
    if (gs->cur_k == uj)
    {
        gs->cur_k = ui;
    }
    eofpf_gram_compact_drop(gs, uj);
    gs->n_merges++;
}

int eofpf_gram_try_merge(EOFPF_GRAM_STATE *gs,
                         double            reg_rel,
                         double            merge_thresh,
                         double            tau_corr)
{
    if (gs == NULL || gs->k_used < 2u)
    {
        return 0;
    }

    /* 1. Evict stale modal-bootstrap orphan (desc_mode == 0) once wind anchors (mode >= 1) mature */
    int has_mature_wind = 0;
    for (uint32_t k = 0; k < gs->k_used; k++)
    {
        if (gs->desc_mode[k] >= 1u && gs->w_eff[k] >= 1000.0)
        {
            has_mature_wind = 1;
            break;
        }
    }
    if (has_mature_wind)
    {
        for (uint32_t k = 0; k < gs->k_used; k++)
        {
            if (gs->desc_mode[k] == 0u)
            {
                eofpf_gram_compact_drop(gs, k);
                gs->n_merges++;
                return 1;
            }
        }
    }

    /* 1b. Absorb stale immature orphan (w_eff < 1024, unvisited for >= 12 chunks, not active)
     * into its nearest same-mode mature cluster so transient warmup glitches cannot occupy
     * permanent slots or leave empty rows in the K x K transfer-loss matrix. */
    for (uint32_t k = 0; k < gs->k_used; k++)
    {
        if (k == gs->cur_k || gs->w_eff[k] >= 1024.0)
        {
            continue;
        }
        if (gs->visit_seq < gs->last_visit[k] + 12u)
        {
            continue;
        }
        int32_t best_j  = -1;
        double  best_d2 = 1.0e30;
        for (uint32_t j = 0; j < gs->k_used; j++)
        {
            if (j == k || gs->desc_mode[j] != gs->desc_mode[k] || gs->w_eff[j] < 1024.0)
            {
                continue;
            }
            double d2 = desc_dist2_scaled(gs, gs->desc[k], gs->desc[j]);
            if (d2 < best_d2)
            {
                best_d2 = d2;
                best_j  = (int32_t) j;
            }
        }
        if (best_j >= 0)
        {
            eofpf_gram_merge_into(gs, (uint32_t) best_j, k);
            return 1;
        }
    }

    /* 2. Find best redundant MATURE pair from K x K Gram transfer-loss matrix */
    uint32_t b_full      = (gs->B <= gs->eff_modes) ? gs->B : gs->eff_modes;
    uint32_t b_sub       = (b_full < 16u) ? b_full : 16u;
    uint32_t P_sub       = (gs->P < 8u) ? gs->P : 8u;
    uint32_t D_sub       = P_sub * b_sub;
    double   min_merge_w = fmax(1024.0, 16.0 * (double) D_sub);

    uint32_t K   = gs->k_used;
    int32_t  bi  = -1;
    int32_t  bj  = -1;
    double   bmr = merge_thresh;
    if (gs->last_xfer.K == K)
    {
        for (uint32_t i = 0; i < K; i++)
        {
            if (gs->w_eff[i] < min_merge_w)
            {
                continue;
            }
            for (uint32_t j = i + 1u; j < K; j++)
            {
                if (gs->w_eff[j] < min_merge_w || gs->desc_mode[i] != gs->desc_mode[j])
                {
                    continue;
                }
                double mr = gs->last_xfer.merge_ratio[(size_t) i * K + j];
                if (isfinite(mr) && mr > 0.0 && mr < bmr)
                {
                    bmr = mr;
                    bi  = (int32_t) i;
                    bj  = (int32_t) j;
                }
            }
        }
    }
    if (bi < 0 || bj < 0)
    {
        return 0;
    }
    uint32_t ui = (uint32_t) bi;
    uint32_t uj = (uint32_t) bj;

    /* Exact sub-block Cholesky merge verification before committing */
    size_t   dd     = (size_t) D_sub * D_sub;
    size_t   db     = (size_t) D_sub * b_sub;
    double  *Gi     = (double *) calloc(dd, sizeof(double));
    double  *Ri     = (double *) calloc(db, sizeof(double));
    double  *Wi     = (double *) calloc(db, sizeof(double));
    double  *Gj     = (double *) calloc(dd, sizeof(double));
    double  *Rj     = (double *) calloc(db, sizeof(double));
    double  *Wj     = (double *) calloc(db, sizeof(double));
    int      do_m   = 0;
    if (Gi && Ri && Wi && Gj && Rj && Wj)
    {
        uint32_t b0, p0;
        extract_sub_gram(gs, ui, &b0, &p0, NULL, Gi, Ri);
        extract_sub_gram(gs, uj, &b0, &p0, NULL, Gj, Rj);
        double tri = 0.0, trj = 0.0;
        for (uint32_t d = 0; d < D_sub; d++)
        {
            tri += Gi[(size_t) d * D_sub + d];
            trj += Gj[(size_t) d * D_sub + d];
        }
        double lami = fmax(reg_rel, 1.0e-4) * fmax(tri / (double) D_sub, 1.0e-12);
        double lamj = fmax(reg_rel, 1.0e-4) * fmax(trj / (double) D_sub, 1.0e-12);
        double dfi = 0.0, dfj = 0.0;
        if (solve_sub_zoh_ridge(D_sub, b_sub, Gi, Ri, lami, Wi, &dfi) == 0 &&
            solve_sub_zoh_ridge(D_sub, b_sub, Gj, Rj, lamj, Wj, &dfj) == 0)
        {
            double fsub = (double) b_sub / (double) (gs->eff_modes > 0u ? gs->eff_modes : 1u);
            double z2i = 0.0, ssei = 0.0, z2j = 0.0, ssej = 0.0;
            sub_gram_energies(D_sub, b_sub, Gi, Ri, Wi, gs->sub_y2_sum[ui], gs->sub_zoh2_sum[ui],
                              gs->zoh2_sum[ui] * fsub, &z2i, &ssei);
            sub_gram_energies(D_sub, b_sub, Gj, Rj, Wj, gs->sub_y2_sum[uj], gs->sub_zoh2_sum[uj],
                              gs->zoh2_sum[uj] * fsub, &z2j, &ssej);
            double sig2i = ssei / (fmax(gs->w_eff[ui], 1.0) * (double) b_sub);
            double sig2j = ssej / (fmax(gs->w_eff[uj], 1.0) * (double) b_sub);
            /* Shift Ri, Rj, Wi, Wj to ZOH increments so rv_exact_pair_merge_ratio's pooled solve
             * is also ZOH-centered (exact match for W_pool - W_i = dW_pool - dW_i). */
            for (uint32_t d = 0; d < D_sub; d++)
            {
                for (uint32_t j = 0; j < b_sub; j++)
                {
                    Ri[(size_t) d * b_sub + j] -= Gi[(size_t) d * D_sub + j];
                    Rj[(size_t) d * b_sub + j] -= Gj[(size_t) d * D_sub + j];
                }
            }
            for (uint32_t j = 0; j < b_sub; j++)
            {
                Wi[(size_t) j * b_sub + j] -= 1.0;
                Wj[(size_t) j * b_sub + j] -= 1.0;
            }
            double mr = rv_exact_pair_merge_ratio(D_sub, b_sub, Gi, Ri, Wi, gs->w_eff[ui], sig2i,
                                                  dfi, Gj, Rj, Wj, gs->w_eff[uj], sig2j, dfj,
                                                  fmax(reg_rel, 1.0e-4), tau_corr);
            if (mr < merge_thresh)
            {
                do_m = 1;
            }
        }
    }
    free(Gi);
    free(Ri);
    free(Wi);
    free(Gj);
    free(Rj);
    free(Wj);
    if (!do_m)
    {
        return 0;
    }

    /* Commit full-Gram merge of uj into ui */
    eofpf_gram_merge_into(gs, ui, uj);
    return 1;
}

int eofpf_gram_update_metric(EOFPF_GRAM_STATE *gs, int tie_wind_xy, double prior_ridge)
{
    if (gs == NULL || gs->k_used < 4u)
    {
        return -1;
    }
    uint32_t K = gs->k_used;
    double   desc_flat[EOFPF_REG_MAX_K * EOFPF_REG_DIM];
    double   pw[EOFPF_REG_MAX_K * EOFPF_REG_MAX_K];
    memset(pw, 0, sizeof(pw));
    for (uint32_t i = 0; i < K; i++)
    {
        for (int d = 0; d < EOFPF_REG_DIM; d++)
        {
            desc_flat[(size_t) i * EOFPF_REG_DIM + d] = gs->desc[i][d];
        }
        for (uint32_t j = 0; j < K; j++)
        {
            if (i != j && gs->desc_mode[i] == gs->desc_mode[j] && gs->w_eff[i] >= 500.0 &&
                gs->w_eff[j] >= 500.0)
            {
                pw[(size_t) i * K + j] = sqrt(gs->w_eff[i] * gs->w_eff[j]);
            }
        }
    }
    int    tie_xy[EOFPF_REG_DIM] = { 0, 0, 1, 2 };
    double new_sc[EOFPF_REG_DIM];
    double r2 = 0.0;
    if (rv_fit_nnls_metric(K, EOFPF_REG_DIM, desc_flat, gs->last_xfer.d_model, pw,
                           tie_wind_xy ? tie_xy : NULL, gs->desc_scale, prior_ridge, 0.05, 50.0,
                           new_sc, &r2) != 0)
    {
        return -1;
    }
    gs->last_metric_r2 = r2;
    /* Normalize so RMS scale across dims stays bounded, then EMA-blend gently when R^2 is informative */
    double s2 = 0.0;
    for (int d = 0; d < EOFPF_REG_DIM; d++)
    {
        s2 += new_sc[d] * new_sc[d];
    }
    if (r2 > 0.25 && s2 > 1.0e-12)
    {
        double nf = sqrt((double) EOFPF_REG_DIM / s2);
        for (int d = 0; d < EOFPF_REG_DIM; d++)
        {
            double tgt = new_sc[d] * nf;
            double hi  = (d == 3) ? 1.5 : 2.0;
            if (tgt < 0.5) tgt = 0.5;
            if (tgt > hi) tgt = hi;
            gs->desc_scale[d] = 0.85 * gs->desc_scale[d] + 0.15 * tgt;
        }
    }
    return 0;
}

int eofpf_gram_score_bw_ladder(const EOFPF_GRAM_STATE *gs,
                               const double            desc_now[EOFPF_REG_DIM],
                               double                  kappa,
                               double                  base_bw,
                               double                  reg_rel,
                               const double           *X_blk0,
                               const double           *Y_blk0,
                               uint32_t                n_chunk,
                               RV_BW_LADDER           *lad)
{
    if (gs == NULL || lad == NULL || gs->k_used < 2u || X_blk0 == NULL || Y_blk0 == NULL ||
        n_chunk < 8u)
    {
        return -1;
    }
    uint32_t b_full = (gs->B <= gs->eff_modes) ? gs->B : gs->eff_modes;
    uint32_t P_full = gs->P;
    uint32_t b_sub  = (b_full < 16u) ? b_full : 16u;
    uint32_t P_sub  = (P_full < 8u) ? P_full : 8u;
    uint32_t D_full = P_full * b_full;
    uint32_t D_sub  = P_sub * b_sub;
    size_t   dd     = (size_t) D_sub * D_sub;
    size_t   db     = (size_t) D_sub * b_sub;

    double *G_sub  = (double *) calloc((size_t) gs->k_used * dd, sizeof(double));
    double *R_sub  = (double *) calloc((size_t) gs->k_used * db, sizeof(double));
    double *G_mix  = (double *) calloc(dd, sizeof(double));
    double *R_mix  = (double *) calloc(db, sizeof(double));
    double *W_mix  = (double *) calloc(db, sizeof(double));
    if (!G_sub || !R_sub || !G_mix || !R_mix || !W_mix)
    {
        free(G_sub);
        free(R_sub);
        free(G_mix);
        free(R_mix);
        free(W_mix);
        return -1;
    }

    uint32_t m_off = 0u;
    for (uint32_t k = 0; k < gs->k_used; k++)
    {
        uint32_t b0, p0;
        extract_sub_gram(gs, k, &b0, &p0, &m_off, G_sub + (size_t) k * dd, R_sub + (size_t) k * db);
    }

    double err2[RV_NB_BW];
    for (uint32_t bi = 0; bi < RV_NB_BW; bi++)
    {
        double mult    = lad->bw_mult[bi];
        double bw_cur  = (mult > 0.0) ? (base_bw * mult) : 0.0;
        double inv2bw2 = (bw_cur > 1.0e-6) ? (0.5 / (bw_cur * bw_cur)) : 0.0;
        memset(G_mix, 0, sizeof(double) * dd);
        memset(R_mix, 0, sizeof(double) * db);
        double w_tot = 0.0;
        for (uint32_t k = 0; k < gs->k_used; k++)
        {
            if (gs->w_eff[k] <= 0.0)
            {
                continue;
            }
            double wk = 1.0;
            if (inv2bw2 > 0.0)
            {
                double d2 = desc_dist2_scaled(gs, desc_now, gs->desc[k]);
                wk        = kappa + (1.0 - kappa) * exp(-d2 * inv2bw2);
            }
            const double *gk = G_sub + (size_t) k * dd;
            const double *rk = R_sub + (size_t) k * db;
            for (size_t q = 0; q < dd; q++)
            {
                G_mix[q] += wk * gk[q];
            }
            for (size_t q = 0; q < db; q++)
            {
                R_mix[q] += wk * rk[q];
            }
            w_tot += wk * gs->w_eff[k];
        }
        double tr = 0.0;
        for (uint32_t d = 0; d < D_sub; d++)
        {
            tr += G_mix[(size_t) d * D_sub + d];
        }
        double lam = fmax(reg_rel, 1.0e-4) * fmax(tr / (double) D_sub, 1.0e-12);
        double mse = 0.0;
        if (w_tot > 16.0 && solve_sub_zoh_ridge(D_sub, b_sub, G_mix, R_mix, lam, W_mix, NULL) == 0)
        {
            for (uint32_t r = 0; r < n_chunk; r++)
            {
                const double *xrow = X_blk0 + (size_t) r * D_full;
                const double *yrow = Y_blk0 + (size_t) r * b_full;
                for (uint32_t jm = 0; jm < b_sub; jm++)
                {
                    double pred = 0.0;
                    for (uint32_t kp = 0; kp < P_sub; kp++)
                    {
                        for (uint32_t im = 0; im < b_sub; im++)
                        {
                            pred += xrow[(size_t) kp * b_full + (m_off + im)] *
                                    W_mix[(size_t) (kp * b_sub + im) * b_sub + jm];
                        }
                    }
                    double e = yrow[m_off + jm] - pred;
                    mse     += e * e;
                }
            }
            mse /= ((double) n_chunk * (double) b_sub);
        }
        err2[bi] = mse;
    }

    rv_bw_ladder_update(lad, err2, 15.0);

    free(G_sub);
    free(R_sub);
    free(G_mix);
    free(R_mix);
    free(W_mix);
    return 0;
}
