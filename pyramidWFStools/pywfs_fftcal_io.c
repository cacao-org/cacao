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
 * @file    pywfs_fftcal_io.c
 * @brief   FITS and MILK shared-memory I/O helpers for pyWFSfftcal
 */

#include <errno.h>
#include <fitsio.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include "milk_runnable.h"
#include "COREMOD_memory/COREMOD_memory.h"

#include "pywfs_fftcal_internal.h"

int pywfs_cal_cmp_double(const void *a, const void *b)
{
    double da = *(const double *) a;
    double db = *(const double *) b;
    return (da < db) ? -1 : ((da > db) ? 1 : 0);
}

int pywfs_cal_mkdir_p(const char *path)
{
    char   tmp[FUNCTION_PARAMETER_STRMAXLEN + 64];
    size_t len = strlen(path);
    if (len == 0u || len >= sizeof(tmp))
    {
        return -1;
    }
    memcpy(tmp, path, len + 1u);
    if (len > 1u && tmp[len - 1u] == '/')
    {
        tmp[len - 1u] = '\0';
    }
    for (char *p = tmp + 1; *p != '\0'; p++)
    {
        if (*p == '/')
        {
            *p = '\0';
            if (mkdir(tmp, 0775) != 0 && errno != EEXIST)
            {
                return -1;
            }
            *p = '/';
        }
    }
    if (mkdir(tmp, 0775) != 0 && errno != EEXIST)
    {
        return -1;
    }
    return 0;
}

double *pywfs_cal_load_array_f64(const char *spec, int *nx_out, int *ny_out, int *nz_out)
{
    if (spec == NULL || spec[0] == '\0')
    {
        return NULL;
    }

    /* 1. Try existing FITS file on disk first */
    if (access(spec, R_OK) == 0)
    {
        fitsfile *fptr   = NULL;
        int       status = 0;
        if (fits_open_file(&fptr, spec, READONLY, &status) == 0)
        {
            int  naxis    = 0;
            long naxes[4] = { 1, 1, 1, 1 };
            fits_get_img_dim(fptr, &naxis, &status);
            fits_get_img_size(fptr, 4, naxes, &status);
            if (status == 0 && naxis >= 1)
            {
                int     nx    = (int) naxes[0];
                int     ny    = (naxis >= 2) ? (int) naxes[1] : 1;
                int     nz    = (naxis >= 3) ? (int) naxes[2] : 1;
                size_t  nelem = (size_t) nx * (size_t) ny * (size_t) nz;
                double *buf   = (double *) calloc(nelem > 0u ? nelem : 1u, sizeof(double));
                if (buf != NULL)
                {
                    int anynul = 0;
                    fits_read_img(fptr, TDOUBLE, 1, (LONGLONG) nelem, NULL, buf, &anynul, &status);
                    fits_close_file(fptr, &status);
                    if (status == 0)
                    {
                        if (nx_out) *nx_out = nx;
                        if (ny_out) *ny_out = ny;
                        if (nz_out) *nz_out = nz;
                        return buf;
                    }
                    free(buf);
                }
            }
            fits_close_file(fptr, &status);
            return NULL;
        }
    }

    /* 2. Fallback: resolve MILK shared-memory stream */
    IMGID img = imgid_make_from_name(spec);
    resolveIMGID(&img, ERRMODE_NULL, dcimg, dcnimg);
    if (img.ID == -1)
    {
        return NULL;
    }
    int     nx    = (int) img.md->size[0];
    int     ny    = (img.md->naxis >= 2) ? (int) img.md->size[1] : 1;
    int     nz    = (img.md->naxis >= 3) ? (int) img.md->size[2] : 1;
    size_t  nelem = (size_t) nx * (size_t) ny * (size_t) nz;
    double *buf   = (double *) calloc(nelem > 0u ? nelem : 1u, sizeof(double));
    if (buf == NULL)
    {
        return NULL;
    }
    if (img.md->datatype == _DATATYPE_FLOAT)
    {
        for (size_t i = 0; i < nelem; i++) buf[i] = (double) img.im->array.F[i];
    }
    else if (img.md->datatype == _DATATYPE_DOUBLE)
    {
        memcpy(buf, img.im->array.D, nelem * sizeof(double));
    }
    else if (img.md->datatype == _DATATYPE_UINT16)
    {
        for (size_t i = 0; i < nelem; i++) buf[i] = (double) img.im->array.UI16[i];
    }
    else if (img.md->datatype == _DATATYPE_UINT8)
    {
        for (size_t i = 0; i < nelem; i++) buf[i] = (double) img.im->array.UI8[i];
    }
    else
    {
        free(buf);
        return NULL;
    }
    if (nx_out) *nx_out = nx;
    if (ny_out) *ny_out = ny;
    if (nz_out) *nz_out = nz;
    return buf;
}

int pywfs_cal_save_fits_f32(const char *path, const double *src, int nx, int ny)
{
    size_t n   = (size_t) nx * (size_t) ny;
    float *tmp = (float *) malloc(n * sizeof(float));
    if (tmp == NULL)
    {
        return -1;
    }
    for (size_t i = 0; i < n; i++)
    {
        tmp[i] = (float) src[i];
    }
    remove(path);
    fitsfile *fptr     = NULL;
    int       status   = 0;
    long      naxes[2] = { (long) nx, (long) ny };
    fits_create_file(&fptr, path, &status);
    fits_create_img(fptr, FLOAT_IMG, 2, naxes, &status);
    fits_write_img(fptr, TFLOAT, 1, (LONGLONG) n, tmp, &status);
    fits_close_file(fptr, &status);
    free(tmp);
    return (status == 0) ? 0 : -1;
}

int pywfs_cal_save_fits_f32_3d(const char *path, const double *src, int nx, int ny, int nz)
{
    size_t n   = (size_t) nx * (size_t) ny * (size_t) nz;
    float *tmp = (float *) malloc(n * sizeof(float));
    if (tmp == NULL)
    {
        return -1;
    }
    for (size_t i = 0; i < n; i++)
    {
        tmp[i] = (float) src[i];
    }
    remove(path);
    fitsfile *fptr     = NULL;
    int       status   = 0;
    long      naxes[3] = { (long) nx, (long) ny, (long) nz };
    fits_create_file(&fptr, path, &status);
    fits_create_img(fptr, FLOAT_IMG, 3, naxes, &status);
    fits_write_img(fptr, TFLOAT, 1, (LONGLONG) n, tmp, &status);
    fits_close_file(fptr, &status);
    free(tmp);
    return (status == 0) ? 0 : -1;
}

int pywfs_cal_save_fits_u8(const char *path, const uint8_t *src, int nx, int ny)
{
    size_t n = (size_t) nx * (size_t) ny;
    remove(path);
    fitsfile *fptr     = NULL;
    int       status   = 0;
    long      naxes[2] = { (long) nx, (long) ny };
    fits_create_file(&fptr, path, &status);
    fits_create_img(fptr, BYTE_IMG, 2, naxes, &status);
    fits_write_img(fptr, TBYTE, 1, (LONGLONG) n, (void *) src, &status);
    fits_close_file(fptr, &status);
    return (status == 0) ? 0 : -1;
}
