// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

// MILK_CMAKE_REQUEST_BLAS
// MILK_CMAKE_MANDATE_LAPACKE
// MILK_CMAKE_REQUEST_CFITSIO

/**
 * @file    dmpsf_strob_io.c
 * @brief   CACAO-compatible 3D step response FITS (resp3D.fits) reader and writer
 */

#include <fitsio.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "internal/dmpsf_strob.h"

int dmpsf_read_resp3d_fits(
    const char         *path,
    float             **out_data,
    dmpsf_resp3d_hdr_t *hdr)
{
    memset(hdr, 0, sizeof(*hdr));
    fitsfile *fptr     = NULL;
    int       status   = 0;
    int       naxis    = 0;
    long      naxes[3] = { 1, 1, 1 };

    if (fits_open_file(&fptr, path, READONLY, &status) != 0)
    {
        return -1;
    }
    if (fits_get_img_dim(fptr, &naxis, &status) != 0 || naxis != 3)
    {
        fits_close_file(fptr, &status);
        return -2;
    }
    if (fits_get_img_size(fptr, 3, naxes, &status) != 0)
    {
        fits_close_file(fptr, &status);
        return -3;
    }

    int  kst   = 0;
    long lv    = 0;
    hdr->n_out = (uint32_t) naxes[0];
    hdr->n_in  = (uint32_t) naxes[1];
    hdr->n_t   = (uint32_t) naxes[2];

    kst = 0; (void) fits_read_key(fptr, TDOUBLE, "WFSFREQ", &hdr->wfsfreq, NULL, &kst);
    kst = 0; (void) fits_read_key(fptr, TDOUBLE, "WFSDT", &hdr->wfsdt, NULL, &kst);
    kst = 0; if (fits_read_key(fptr, TLONG, "NBSUBFR", &lv, NULL, &kst) == 0) hdr->nbsubfr = (uint32_t) lv;
    kst = 0; (void) fits_read_key(fptr, TDOUBLE, "DT_SEC", &hdr->dt_sec, NULL, &kst);
    kst = 0; if (fits_read_key(fptr, TLONG, "Q0_BIN", &lv, NULL, &kst) == 0) hdr->q0_bin = (uint32_t) lv;
    kst = 0; if (fits_read_key(fptr, TLONG, "NBRESPFR", &lv, NULL, &kst) == 0) hdr->nbrespfr = (uint32_t) lv;
    kst = 0; if (fits_read_key(fptr, TLONG, "NBPREFR", &lv, NULL, &kst) == 0) hdr->nbprefr = (uint32_t) lv;
    kst = 0; (void) fits_read_key(fptr, TDOUBLE, "AMPL", &hdr->ampl, NULL, &kst);
    kst = 0; if (fits_read_key(fptr, TLONG, "DMSIZEX", &lv, NULL, &kst) == 0) hdr->dmx = (uint32_t) lv;
    kst = 0; if (fits_read_key(fptr, TLONG, "DMSIZEY", &lv, NULL, &kst) == 0) hdr->dmy = (uint32_t) lv;
    kst = 0; if (fits_read_key(fptr, TLONG, "WFSSIZEX", &lv, NULL, &kst) == 0) hdr->wfsx = (uint32_t) lv;
    kst = 0; if (fits_read_key(fptr, TLONG, "WFSSIZEY", &lv, NULL, &kst) == 0) hdr->wfsy = (uint32_t) lv;

    if (hdr->dt_sec <= 0.0 && hdr->wfsdt > 0.0 && hdr->nbsubfr >= 1u)
    {
        hdr->dt_sec = hdr->wfsdt / (double) hdr->nbsubfr;
    }

    const size_t nelem = (size_t) naxes[0] * (size_t) naxes[1] * (size_t) naxes[2];
    float       *buf   = (float *) malloc(nelem * sizeof(float));
    if (!buf)
    {
        fits_close_file(fptr, &status);
        return -4;
    }
    int anynul = 0;
    fits_read_img(fptr, TFLOAT, 1, (LONGLONG) nelem, NULL, buf, &anynul, &status);
    fits_close_file(fptr, &status);
    if (status != 0)
    {
        free(buf);
        return -5;
    }
    *out_data = buf;
    return 0;
}

int dmpsf_write_resp3d_fits(
    const char               *path,
    const float              *data,
    const dmpsf_resp3d_hdr_t *hdr)
{
    char tmp_path[DMPSF_PATH_MAX];
    char bang_path[DMPSF_PATH_MAX + 2];
    snprintf(tmp_path, sizeof(tmp_path), "%s.%d.tmp", path, (int) getpid());
    snprintf(bang_path, sizeof(bang_path), "!%s", tmp_path);

    fitsfile *fptr   = NULL;
    int       status = 0;
    long      ax[3]  = { (long) hdr->n_out, (long) hdr->n_in, (long) hdr->n_t };
    LONGLONG  nelem  = (LONGLONG) ax[0] * (LONGLONG) ax[1] * (LONGLONG) ax[2];

    if (fits_create_file(&fptr, bang_path, &status) != 0)
    {
        return -1;
    }
    fits_create_img(fptr, FLOAT_IMG, 3, ax, &status);

    double dval;
    long   lval;
    dval = hdr->wfsfreq;
    fits_update_key(fptr, TDOUBLE, "WFSFREQ", &dval, "Effective sensor/synthesis rate [Hz]", &status);
    dval = hdr->wfsdt;
    fits_update_key(fptr, TDOUBLE, "WFSDT", &dval, "Exposure window width [s] (0 = deconvolved)", &status);
    lval = (long) ((hdr->nbsubfr >= 1u) ? hdr->nbsubfr : 1u);
    fits_update_key(fptr, TLONG, "NBSUBFR", &lval, "Sub-frame phase bins per frame", &status);
    dval = hdr->dt_sec;
    fits_update_key(fptr, TDOUBLE, "DT_SEC", &dval, "Time-bin width [s]", &status);
    lval = (long) hdr->q0_bin;
    fits_update_key(fptr, TLONG, "Q0_BIN", &lval, "Zero-lag step bin index", &status);
    lval = (long) hdr->nbrespfr;
    fits_update_key(fptr, TLONG, "NBRESPFR", &lval, "Post-poke response frames", &status);
    lval = (long) hdr->nbprefr;
    fits_update_key(fptr, TLONG, "NBPREFR", &lval, "Pre-poke baseline frames", &status);
    dval = (hdr->ampl > 0.0) ? hdr->ampl : 1.0;
    fits_update_key(fptr, TDOUBLE, "AMPL", &dval, "Nominal poke amplitude", &status);
    lval = (long) hdr->n_out;
    fits_update_key(fptr, TLONG, "NBOUT", &lval, "Output axis size (DM actuators)", &status);
    lval = (long) hdr->n_in;
    fits_update_key(fptr, TLONG, "NBIN", &lval, "Input axis size (poked modes)", &status);
    lval = (long) hdr->n_t;
    fits_update_key(fptr, TLONG, "NBT", &lval, "Time axis size (bins)", &status);
    lval = (long) hdr->dmx;
    fits_update_key(fptr, TLONG, "DMSIZEX", &lval, "DM X size", &status);
    lval = (long) hdr->dmy;
    fits_update_key(fptr, TLONG, "DMSIZEY", &lval, "DM Y size", &status);
    lval = (long) hdr->wfsx;
    fits_update_key(fptr, TLONG, "WFSSIZEX", &lval, "Original camera X size", &status);
    lval = (long) hdr->wfsy;
    fits_update_key(fptr, TLONG, "WFSSIZEY", &lval, "Original camera Y size", &status);

    fits_write_img(fptr, TFLOAT, 1, nelem, (void *) data, &status);
    fits_close_file(fptr, &status);
    if (status != 0)
    {
        remove(tmp_path);
        return -2;
    }
    if (rename(tmp_path, path) != 0)
    {
        remove(tmp_path);
        return -3;
    }
    return 0;
}
