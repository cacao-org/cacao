// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    eoflin_dm_kern.c
 * @brief   Pass-2 Filtered-X DM impulse kernel loader and causal convolver
 *          (`H_diag.fits` / `H_mimo.fits`) for mkEOFPF.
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

#include "eoflin_phys.h"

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
