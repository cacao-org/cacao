// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    mfilt_dynpsol.c
 * @brief   Dynamic FIR PSOL (2D diag / 3D MIMO impulse kernel) Layer-1 add-on for mfilt
 */

// MILK_CMAKE_REQUEST_BLAS
// MILK_CMAKE_REQUEST_CFITSIO

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if defined(HAVE_BLAS)
#    include "milk_blas_lapacke.h"
#endif

#include "COREMOD_iofits/COREMOD_iofits.h"
#include "mfilt_internal.h"

void mfilt_dynpsol_free(MFILT_DYNPSOL_STATE *dyn)
{
    if (dyn == NULL)
    {
        return;
    }
    free(dyn->H_diag);
    free(dyn->H_mimo);
    dyn->H_diag = NULL;
    dyn->H_mimo = NULL;
    dyn->ready  = 0;
    dyn->mode   = 0;
    dyn->ntaps  = 0;
    dyn->nmode  = 0;
}

int mfilt_dynpsol_load_kernel(PROCESSINFO         *processinfo,
                              MFILT_DYNPSOL_STATE *dyn,
                              uint32_t             NBmode,
                              const char          *raw_path)
{
    free(dyn->H_diag);
    free(dyn->H_mimo);
    dyn->H_diag = NULL;
    dyn->H_mimo = NULL;
    dyn->ready  = 0;
    dyn->mode   = 0;
    dyn->ntaps  = 0;
    dyn->nmode  = 0;
    memset(dyn->tap_nz, 0, sizeof(dyn->tap_nz));
    snprintf(dyn->loaded_path, sizeof(dyn->loaded_path), "%s",
             (raw_path != NULL) ? raw_path : "");

    if (raw_path == NULL || raw_path[0] == '\0' || strcmp(raw_path, "none") == 0)
    {
        return -1;
    }

#ifdef USE_CFITSIO
    const char *path   = (raw_path[0] == '!') ? (raw_path + 1) : raw_path;
    fitsfile   *fptr   = NULL;
    int         status = 0;
    if (fits_open_file(&fptr, path, READONLY, &status) != 0)
    {
        processinfo_WriteMessage_fmt(processinfo, "dynpsol: cannot open %s", path);
        return -1;
    }
    int  naxis    = 0;
    long naxes[3] = { 1, 1, 1 };
    fits_get_img_dim(fptr, &naxis, &status);
    if (status != 0 || (naxis != 2 && naxis != 3))
    {
        fits_close_file(fptr, &status);
        processinfo_WriteMessage_fmt(processinfo, "dynpsol: bad naxis=%d", naxis);
        return -1;
    }
    fits_get_img_size(fptr, naxis, naxes, &status);
    if (status != 0)
    {
        fits_close_file(fptr, &status);
        return -1;
    }

    LONGLONG nelem = (LONGLONG) naxes[0] * (LONGLONG) naxes[1] *
                     ((naxis == 3) ? (LONGLONG) naxes[2] : 1LL);
    float *raw = (float *) malloc(sizeof(float) * (size_t) nelem);
    if (raw == NULL)
    {
        fits_close_file(fptr, &status);
        return -1;
    }
    int anynul = 0;
    fits_read_img(fptr, TFLOAT, 1, nelem, NULL, raw, &anynul, &status);
    fits_close_file(fptr, &status);
    if (status != 0)
    {
        free(raw);
        return -1;
    }

    if (naxis == 2)
    {
        uint32_t f_nin = (uint32_t) naxes[0];
        uint32_t f_L   = (uint32_t) naxes[1];
        if (f_nin == 0 || f_L < 2 || f_L >= MFILT_NBDMTSTEP)
        {
            free(raw);
            processinfo_WriteMessage_fmt(processinfo, "dynpsol: bad 2D dims %ux%u", f_nin, f_L);
            return -1;
        }
        uint32_t n_dyn = (f_nin == 1) ? NBmode : ((f_nin < NBmode) ? f_nin : NBmode);
        float   *hd    = (float *) calloc((size_t) f_L * n_dyn, sizeof(float));
        if (hd == NULL)
        {
            free(raw);
            return -1;
        }
        for (uint32_t l = 0; l < f_L; l++)
        {
            float maxv = 0.0f;
            for (uint32_t m = 0; m < n_dyn; m++)
            {
                float v                    = (f_nin == 1) ? raw[l] : raw[(size_t) l * f_nin + m];
                hd[(size_t) l * n_dyn + m] = v;
                float av                   = fabsf(v);
                if (av > maxv)
                {
                    maxv = av;
                }
            }
            dyn->tap_nz[l] = (maxv > 1.0e-7f) ? 1u : 0u;
        }
        free(raw);
        dyn->H_diag = hd;
        dyn->mode   = 1;
        dyn->ntaps  = f_L;
        dyn->nmode  = n_dyn;
        dyn->ready  = 1;
        processinfo_WriteMessage_fmt(processinfo, "dynpsol: DIAG N=%u L=%u", n_dyn, f_L);
        return 0;
    }

    /* 3D MIMO kernel [N_in, N_in, L] */
    uint32_t f_nin = (uint32_t) naxes[0];
    uint32_t f_ns  = (uint32_t) naxes[1];
    uint32_t f_L   = (uint32_t) naxes[2];
    if (f_nin == 0 || f_nin != f_ns || f_L < 2 || f_L >= MFILT_NBDMTSTEP)
    {
        free(raw);
        processinfo_WriteMessage_fmt(processinfo, "dynpsol: bad 3D %ux%ux%u", f_nin, f_ns, f_L);
        return -1;
    }
    if (f_nin == 1)
    {
        float *hd = (float *) calloc((size_t) f_L * NBmode, sizeof(float));
        if (hd == NULL)
        {
            free(raw);
            return -1;
        }
        for (uint32_t l = 0; l < f_L; l++)
        {
            float v = raw[l];
            for (uint32_t m = 0; m < NBmode; m++)
            {
                hd[(size_t) l * NBmode + m] = v;
            }
            dyn->tap_nz[l] = (fabsf(v) > 1.0e-7f) ? 1u : 0u;
        }
        free(raw);
        dyn->H_diag = hd;
        dyn->mode   = 1;
        dyn->ntaps  = f_L;
        dyn->nmode  = NBmode;
        dyn->ready  = 1;
        processinfo_WriteMessage_fmt(processinfo, "dynpsol: DIAG(bcast) N=%u L=%u", NBmode, f_L);
        return 0;
    }

    uint32_t n_dyn = (f_nin < NBmode) ? f_nin : NBmode;
    float   *hm    = (float *) calloc((size_t) f_L * n_dyn * n_dyn, sizeof(float));
    if (hm == NULL)
    {
        free(raw);
        return -1;
    }
    for (uint32_t l = 0; l < f_L; l++)
    {
        float maxv = 0.0f;
        for (uint32_t s = 0; s < n_dyn; s++)
        {
            const float *src = &raw[((size_t) l * f_nin + s) * f_nin];
            float       *dst = &hm[((size_t) l * n_dyn + s) * n_dyn];
            for (uint32_t q = 0; q < n_dyn; q++)
            {
                float v  = src[q];
                dst[q]   = v;
                float av = fabsf(v);
                if (av > maxv)
                {
                    maxv = av;
                }
            }
        }
        dyn->tap_nz[l] = (maxv > 1.0e-7f) ? 1u : 0u;
    }
    free(raw);
    dyn->H_mimo = hm;
    dyn->mode   = 2;
    dyn->ntaps  = f_L;
    dyn->nmode  = n_dyn;
    dyn->ready  = 1;
    processinfo_WriteMessage_fmt(processinfo, "dynpsol: MIMO N=%u L=%u", n_dyn, f_L);
    return 0;
#else
    (void) processinfo;
    (void) NBmode;
    return -1;
#endif
}

void mfilt_dynpsol_sync(PROCESSINFO         *processinfo,
                        MFILT_DYNPSOL_STATE *dyn,
                        uint32_t             NBmode,
                        int                  enable,
                        const char          *kernel_path,
                        int64_t             *reload_io,
                        uint32_t            *mode_out,
                        uint32_t            *ntaps_out,
                        uint32_t            *nmode_out)
{
    if (enable)
    {
        int need_load = (*reload_io == 1) || (strcmp(kernel_path, dyn->loaded_path) != 0) ||
                        (!dyn->ready && dyn->prev_enable == 0);
        if (need_load)
        {
            (void) mfilt_dynpsol_load_kernel(processinfo, dyn, NBmode, kernel_path);
            *reload_io = 0;
        }
        *mode_out  = dyn->ready ? dyn->mode : 0u;
        *ntaps_out = dyn->ready ? dyn->ntaps : 0u;
        *nmode_out = dyn->ready ? dyn->nmode : 0u;
    }
    else if (dyn->prev_enable != 0)
    {
        *mode_out  = 0u;
        *ntaps_out = 0u;
        *nmode_out = 0u;
    }
    dyn->prev_enable = (enable != 0);
}

void mfilt_dynpsol_eval(const MFILT_DYNPSOL_STATE *dyn,
                        const float               *mvalDMbuff,
                        int                        DMtstep,
                        uint32_t                   NBmode,
                        float                     *mvalDMOL)
{
    const uint32_t n_dyn = dyn->nmode;
    const uint32_t L     = dyn->ntaps;
    memset(mvalDMOL, 0, sizeof(float) * n_dyn);

    if (dyn->mode == 1u)
    {
        for (uint32_t l = 1u; l < L; l++)
        {
            if (!dyn->tap_nz[l])
            {
                continue;
            }
            uint32_t              slot = (uint32_t) (DMtstep - (int) l) & (MFILT_NBDMTSTEP - 1);
            const float *restrict u_l  = &mvalDMbuff[(size_t) slot * NBmode];
            const float *restrict h_l  = &dyn->H_diag[(size_t) l * n_dyn];
            for (uint32_t mi = 0; mi < n_dyn; mi++)
            {
                mvalDMOL[mi] += h_l[mi] * u_l[mi];
            }
        }
    }
    else if (dyn->mode == 2u)
    {
        for (uint32_t l = 1u; l < L; l++)
        {
            if (!dyn->tap_nz[l])
            {
                continue;
            }
            uint32_t              slot = (uint32_t) (DMtstep - (int) l) & (MFILT_NBDMTSTEP - 1);
            const float *restrict u_l  = &mvalDMbuff[(size_t) slot * NBmode];
            const float *restrict h_l  = &dyn->H_mimo[(size_t) l * n_dyn * n_dyn];
#ifdef HAVE_BLAS
            cblas_sgemv(CblasRowMajor, CblasNoTrans, (int) n_dyn, (int) n_dyn, 1.0f, h_l,
                        (int) n_dyn, u_l, 1, 1.0f, mvalDMOL, 1);
#else
            for (uint32_t s = 0; s < n_dyn; s++)
            {
                const float *restrict h_row = &h_l[(size_t) s * n_dyn];
                float                 acc   = 0.0f;
                for (uint32_t q = 0; q < n_dyn; q++)
                {
                    acc += h_row[q] * u_l[q];
                }
                mvalDMOL[s] += acc;
            }
#endif
        }
    }
}
