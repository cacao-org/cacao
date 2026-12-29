// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    factor_dyn_resp_io.c
 * @brief   FITS input/output helpers and output-product serialization for
 *          cacaoac-factordynrm (MIMO/diag kernels, static RM, step cube, and
 *          mode/WFS-pixel/DM-actuator latency maps).
 */

// MILK_CMAKE_MANDATE_LAPACKE
// MILK_CMAKE_REQUEST_BLAS

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

#ifdef USE_CFITSIO
#    include <fitsio.h>
#endif

#include "factor_dyn_resp_internal.h"

void fdr_mkdir_parent(const char *path)
{
    char buf[1024];
    snprintf(buf, sizeof(buf), "%s", path);
    char *slash = strrchr(buf, '/');
    if (slash == NULL || slash == buf)
    {
        return;
    }
    *slash = '\0';
    for (char *p = buf + 1; *p != '\0'; p++)
    {
        if (*p == '/')
        {
            *p = '\0';
            (void) mkdir(buf, 0775);
            *p = '/';
        }
    }
    (void) mkdir(buf, 0775);
}

int fdr_sibling_fits(const char *raw_path, const char *suffix, char *out, size_t out_sz)
{
    const char *rp = (raw_path[0] == '!') ? (raw_path + 1) : raw_path;
    size_t      rl = strlen(rp);
    size_t      sl = strlen(suffix);
    if (rl <= 5 || strcmp(rp + rl - 5, ".fits") != 0 || rl - 5 + sl + 1 > out_sz)
    {
        return -1;
    }
    memcpy(out, rp, rl - 5);
    memcpy(out + rl - 5, suffix, sl + 1);
    return 0;
}

int fdr_load_fits_f64(const char *raw_path,
                      double    **out_data,
                      int        *out_naxis,
                      long        out_naxes[3],
                      FDR_HDR    *hdr_opt)
{
    if (raw_path == NULL || raw_path[0] == '\0')
    {
        return -1;
    }
    const char *path = (raw_path[0] == '!') ? (raw_path + 1) : raw_path;

#ifdef USE_CFITSIO
    fitsfile *fptr   = NULL;
    int       status = 0;
    if (fits_open_file(&fptr, path, READONLY, &status) != 0)
    {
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
    if (hdr_opt != NULL)
    {
        memset(hdr_opt, 0, sizeof(*hdr_opt));
        int kst = 0;
        if (fits_read_key(fptr, TDOUBLE, "DT_SEC", &hdr_opt->dt_sec, NULL, &kst) == 0)
        {
            hdr_opt->has_dt = 1;
        }
        kst = 0;
        if (fits_read_key(fptr, TDOUBLE, "WFSFREQ", &hdr_opt->wfsfreq, NULL, &kst) == 0)
        {
            hdr_opt->has_wfsfreq = 1;
        }
        kst = 0;
        if (fits_read_key(fptr, TLONG, "Q0_BIN", &hdr_opt->q0_bin, NULL, &kst) == 0)
        {
            hdr_opt->has_q0 = 1;
        }
        kst = 0;
        if (fits_read_key(fptr, TLONG, "NBSUBFR", &hdr_opt->nbsubfr, NULL, &kst) == 0)
        {
            hdr_opt->has_nsub = 1;
        }
        kst = 0;
        if (fits_read_key(fptr, TLONG, "NBRESPFR", &hdr_opt->nbrespfr, NULL, &kst) == 0)
        {
            hdr_opt->has_nresp = 1;
        }
        long wx = 0, wy = 0;
        int  kx = 0, ky = 0;
        if (fits_read_key(fptr, TLONG, "WFSSIZEX", &wx, NULL, &kx) == 0 &&
            fits_read_key(fptr, TLONG, "WFSSIZEY", &wy, NULL, &ky) == 0 && wx > 0 && wy > 0)
        {
            hdr_opt->wfsx        = wx;
            hdr_opt->wfsy        = wy;
            hdr_opt->has_wfssize = 1;
        }
        long dx = 0, dy = 0;
        kx = 0;
        ky = 0;
        if (fits_read_key(fptr, TLONG, "DMSIZEX", &dx, NULL, &kx) == 0 &&
            fits_read_key(fptr, TLONG, "DMSIZEY", &dy, NULL, &ky) == 0 && dx > 0 && dy > 0)
        {
            hdr_opt->dmx        = dx;
            hdr_opt->dmy        = dy;
            hdr_opt->has_dmsize = 1;
        }
    }

    LONGLONG nelem = 1;
    for (int i = 0; i < naxis; i++)
    {
        out_naxes[i] = naxes[i];
        nelem       *= (LONGLONG) naxes[i];
    }
    for (int i = naxis; i < 3; i++)
    {
        out_naxes[i] = 1;
    }
    *out_naxis = naxis;

    double *buf = (double *) malloc(sizeof(double) * (size_t) nelem);
    if (buf == NULL)
    {
        fits_close_file(fptr, &status);
        return -1;
    }
    int anynul = 0;
    fits_read_img(fptr, TDOUBLE, 1, nelem, NULL, buf, &anynul, &status);
    fits_close_file(fptr, &status);
    if (status != 0)
    {
        free(buf);
        return -1;
    }
    *out_data = buf;
    return 0;
#else
    (void) out_data;
    (void) out_naxis;
    (void) out_naxes;
    (void) hdr_opt;
    fprintf(stderr, "factordynrm: built without CFITSIO support\n");
    return -1;
#endif
}

int fdr_write_fits_f32(const char  *raw_path,
                       const float *data,
                       int          naxis,
                       const long   naxes[3],
                       int          hmode,
                       long         n_mode,
                       long         n_taps,
                       double       phase_fr,
                       double       lat_cent,
                       double       wfsfreq,
                       double       dt_sec,
                       long         nbsubfr,
                       double       oversht,
                       double       offdiag,
                       double       tailerr,
                       double       p2tap,
                       double       pdiag,
                       double       pmimo)
{
    if (raw_path == NULL || raw_path[0] == '\0')
    {
        return 0;
    }
    const char *path = (raw_path[0] == '!') ? (raw_path + 1) : raw_path;
    fdr_mkdir_parent(path);

#ifdef USE_CFITSIO
    char bang[1040];
    snprintf(bang, sizeof(bang), "!%s", path);
    fitsfile *fptr   = NULL;
    int       status = 0;
    if (fits_create_file(&fptr, bang, &status) != 0)
    {
        return -1;
    }
    long ax[3] = { naxes[0], naxes[1], naxes[2] };
    if (fits_create_img(fptr, FLOAT_IMG, naxis, ax, &status) != 0)
    {
        fits_close_file(fptr, &status);
        return -1;
    }
    LONGLONG nelem = 1;
    for (int i = 0; i < naxis; i++)
    {
        nelem *= (LONGLONG) ax[i];
    }
    fits_write_img(fptr, TFLOAT, 1, nelem, (void *) data, &status);

    long hm = (long) hmode;
    fits_update_key(fptr, TLONG, "HMODE", &hm, "0=MIMO 1=DIAG 2=STATIC 3=STEP", &status);
    fits_update_key(fptr, TLONG, "NMODE", &n_mode, "Input/modal dimension N_in", &status);
    fits_update_key(fptr, TLONG, "NTAPS", &n_taps, "WFS-rate causal impulse taps L", &status);
    fits_update_key(fptr, TDOUBLE, "PHASEFR", &phase_fr, "Sampling phase offset [WFS fr]", &status);
    fits_update_key(fptr, TDOUBLE, "LATCENT", &lat_cent, "Mean impulse centroid [WFS fr]", &status);
    fits_update_key(fptr, TDOUBLE, "WFSFREQ", &wfsfreq, "WFS frame rate [Hz]", &status);
    fits_update_key(fptr, TDOUBLE, "DT_SEC", &dt_sec, "Sub-frame bin width [s]", &status);
    fits_update_key(fptr, TLONG, "NBSUBFR", &nbsubfr, "Sub-frame bins per WFS frame", &status);
    fits_update_key(fptr, TDOUBLE, "OVERSHT", &oversht, "Mean peak step overshoot [%]", &status);
    fits_update_key(fptr, TDOUBLE, "OFFDIAG", &offdiag, "Peak transient off-diag [%]", &status);
    fits_update_key(fptr, TDOUBLE, "TAILERR", &tailerr, "Pre-closure tail err [%]", &status);
    fits_update_key(fptr, TDOUBLE, "P2TAP", &p2tap, "Bench PSOL 2-tap RMS [%]", &status);
    fits_update_key(fptr, TDOUBLE, "PDIAG", &pdiag, "Bench PSOL diag FIR RMS [%]", &status);
    fits_update_key(fptr, TDOUBLE, "PMIMO", &pmimo, "Bench PSOL MIMO FIR RMS [%]", &status);

    fits_close_file(fptr, &status);
    return (status == 0) ? 0 : -1;
#else
    (void) data;
    (void) naxis;
    (void) naxes;
    (void) hmode;
    (void) n_mode;
    (void) n_taps;
    (void) phase_fr;
    (void) lat_cent;
    (void) wfsfreq;
    (void) dt_sec;
    (void) nbsubfr;
    (void) oversht;
    (void) offdiag;
    (void) tailerr;
    (void) p2tap;
    (void) pdiag;
    (void) pmimo;
    return -1;
#endif
}

int fdr_write_lat_fits_f32(const char  *raw_path,
                           const float *data,
                           int          naxis,
                           const long   naxes[3],
                           int          hmode,
                           long         n_mode,
                           double       wfsfreq,
                           double       dt_sec,
                           long         nbsubfr,
                           double       lat_cent,
                           double       lat_mmin,
                           double       lat_mmax,
                           double       lat_mstd,
                           long         lat_pval,
                           double       lat_pmed,
                           double       lat_pstd,
                           double       lat_pspn,
                           double       lat_pgrx,
                           double       lat_pgry)
{
    if (raw_path == NULL || raw_path[0] == '\0')
    {
        return 0;
    }
    const char *path = (raw_path[0] == '!') ? (raw_path + 1) : raw_path;
    fdr_mkdir_parent(path);

#ifdef USE_CFITSIO
    char bang[1040];
    snprintf(bang, sizeof(bang), "!%s", path);
    fitsfile *fptr   = NULL;
    int       status = 0;
    if (fits_create_file(&fptr, bang, &status) != 0)
    {
        return -1;
    }
    long ax[3] = { naxes[0], naxes[1], naxes[2] };
    if (fits_create_img(fptr, FLOAT_IMG, naxis, ax, &status) != 0)
    {
        fits_close_file(fptr, &status);
        return -1;
    }
    LONGLONG nelem = 1;
    for (int i = 0; i < naxis; i++)
    {
        nelem *= (LONGLONG) ax[i];
    }
    fits_write_img(fptr, TFLOAT, 1, nelem, (void *) data, &status);

    long hm = (long) hmode;
    fits_update_key(fptr, TLONG, "HMODE", &hm, "4=LATMODE 5=LATPIX 6=LATDM", &status);
    fits_update_key(fptr, TLONG, "NMODE", &n_mode, "Input/modal dimension N_in", &status);
    fits_update_key(fptr, TDOUBLE, "WFSFREQ", &wfsfreq, "WFS frame rate [Hz]", &status);
    fits_update_key(fptr, TDOUBLE, "DT_SEC", &dt_sec, "Sub-frame bin width [s]", &status);
    fits_update_key(fptr, TLONG, "NBSUBFR", &nbsubfr, "Sub-frame bins per WFS frame", &status);
    fits_update_key(fptr, TDOUBLE, "LATCENT", &lat_cent, "Mean impulse centroid [WFS fr]", &status);
    fits_update_key(fptr, TDOUBLE, "LATMMIN", &lat_mmin, "Min per-mode latency [WFS fr]", &status);
    fits_update_key(fptr, TDOUBLE, "LATMMAX", &lat_mmax, "Max per-mode latency [WFS fr]", &status);
    fits_update_key(fptr, TDOUBLE, "LATMSTD", &lat_mstd, "Std per-mode latency [WFS fr]", &status);
    fits_update_key(fptr, TLONG, "LATPVAL", &lat_pval, "Valid WFS pixels in latency map", &status);
    fits_update_key(fptr, TDOUBLE, "LATPMED", &lat_pmed, "Median WFS pixel latency [fr]", &status);
    fits_update_key(fptr, TDOUBLE, "LATPSTD", &lat_pstd, "Std WFS pixel latency [fr]", &status);
    fits_update_key(fptr, TDOUBLE, "LATPSPN", &lat_pspn, "P90-P10 WFS pixel span [fr]", &status);
    fits_update_key(fptr, TDOUBLE, "LATPGRX", &lat_pgrx, "WFS X latency gradient [fr/W]", &status);
    fits_update_key(fptr, TDOUBLE, "LATPGRY", &lat_pgry, "WFS Y latency gradient [fr/H]", &status);

    fits_close_file(fptr, &status);
    return (status == 0) ? 0 : -1;
#else
    (void) data;
    (void) naxis;
    (void) naxes;
    (void) hmode;
    (void) n_mode;
    (void) wfsfreq;
    (void) dt_sec;
    (void) nbsubfr;
    (void) lat_cent;
    (void) lat_mmin;
    (void) lat_mmax;
    (void) lat_mstd;
    (void) lat_pval;
    (void) lat_pmed;
    (void) lat_pstd;
    (void) lat_pspn;
    (void) lat_pgrx;
    (void) lat_pgry;
    return -1;
#endif
}

int fdr_write_all_outputs(const FDR_OUT_PATHS *paths,
                          const FDR_HDR       *hdr,
                          uint32_t             n_in,
                          uint32_t             n_out,
                          uint32_t             n_t,
                          uint32_t             q0_bin,
                          uint32_t             nbsubfr,
                          double               wfsfreq,
                          double               dt_sec,
                          double               mean_ov,
                          double               peak_off,
                          const double        *m_stat,
                          const double        *s_sub,
                          const FDR_KERN_RES  *kr,
                          const FDR_LAT_RES   *lr)
{
    size_t nn    = (size_t) n_in * n_in;
    int    wr_rc = 0;

    float *f32_buf = (float *) malloc(sizeof(float) * ((size_t) kr->L_kern * nn));
    if (f32_buf == NULL)
    {
        wr_rc = -1;
    }
    else
    {
        for (size_t idx = 0; idx < (size_t) kr->L_kern * nn; idx++)
        {
            f32_buf[idx] = (float) kr->H_mimo[idx];
        }
        long ax_mimo[3] = { (long) n_in, (long) n_in, (long) kr->L_kern };
        if (fdr_write_fits_f32(paths->outmimo, f32_buf, 3, ax_mimo, 0, (long) n_in,
                               (long) kr->L_kern, kr->phase_fr, kr->lat_cent, wfsfreq, dt_sec,
                               (long) nbsubfr, mean_ov, peak_off, kr->tail_err_pct, kr->p2tap,
                               kr->pdiag, kr->pmimo) != 0)
        {
            wr_rc = -1;
        }
        free(f32_buf);
    }

    if (wr_rc == 0 && paths->outdiag[0] != '\0')
    {
        float *fd = (float *) malloc(sizeof(float) * (size_t) kr->L_kern * n_in);
        if (fd != NULL)
        {
            for (size_t idx = 0; idx < (size_t) kr->L_kern * n_in; idx++)
            {
                fd[idx] = (float) kr->H_diag[idx];
            }
            long ax_d[3] = { (long) n_in, (long) kr->L_kern, 1 };
            if (fdr_write_fits_f32(paths->outdiag, fd, 2, ax_d, 1, (long) n_in, (long) kr->L_kern,
                                   kr->phase_fr, kr->lat_cent, wfsfreq, dt_sec, (long) nbsubfr,
                                   mean_ov, peak_off, kr->tail_err_pct, kr->p2tap, kr->pdiag,
                                   kr->pmimo) != 0)
            {
                wr_rc = -1;
            }
            free(fd);
        }
        else
        {
            wr_rc = -1;
        }
    }

    if (wr_rc == 0 && paths->outstatic[0] != '\0')
    {
        float *fs = (float *) malloc(sizeof(float) * (size_t) n_in * n_out);
        if (fs != NULL)
        {
            for (size_t idx = 0; idx < (size_t) n_in * n_out; idx++)
            {
                fs[idx] = (float) m_stat[idx];
            }
            long ax_s[3] = { (long) n_out, (long) n_in, 1 };
            if (fdr_write_fits_f32(paths->outstatic, fs, 2, ax_s, 2, (long) n_in, (long) kr->L_kern,
                                   kr->phase_fr, kr->lat_cent, wfsfreq, dt_sec, (long) nbsubfr,
                                   mean_ov, peak_off, kr->tail_err_pct, kr->p2tap, kr->pdiag,
                                   kr->pmimo) != 0)
            {
                wr_rc = -1;
            }
            free(fs);
        }
        else
        {
            wr_rc = -1;
        }
    }

    if (wr_rc == 0 && paths->outstep[0] != '\0')
    {
        uint32_t n_post = n_t - q0_bin;
        float   *fst    = (float *) malloc(sizeof(float) * (size_t) n_post * nn);
        if (fst != NULL)
        {
            for (size_t idx = 0; idx < (size_t) n_post * nn; idx++)
            {
                fst[idx] = (float) s_sub[(size_t) q0_bin * nn + idx];
            }
            long ax_st[3] = { (long) n_in, (long) n_in, (long) n_post };
            if (fdr_write_fits_f32(paths->outstep, fst, 3, ax_st, 3, (long) n_in, (long) kr->L_kern,
                                   kr->phase_fr, kr->lat_cent, wfsfreq, dt_sec, (long) nbsubfr,
                                   mean_ov, peak_off, kr->tail_err_pct, kr->p2tap, kr->pdiag,
                                   kr->pmimo) != 0)
            {
                wr_rc = -1;
            }
            free(fst);
        }
        else
        {
            wr_rc = -1;
        }
    }

    if (wr_rc == 0 && paths->outlatmode[0] != '\0')
    {
        float *flm = (float *) malloc(sizeof(float) * (size_t) n_in);
        if (flm != NULL)
        {
            for (uint32_t m = 0; m < n_in; m++)
            {
                flm[m] = (float) lr->lat_mode[m];
            }
            long ax_lm[3] = { (long) n_in, 1, 1 };
            if (fdr_write_lat_fits_f32(paths->outlatmode, flm, 1, ax_lm, 4, (long) n_in, wfsfreq,
                                       dt_sec, (long) nbsubfr, kr->lat_cent, lr->lat_mode_min,
                                       lr->lat_mode_max, lr->lat_mode_std, (long) lr->lat_p_valid,
                                       lr->lat_p_med, lr->lat_p_std, lr->lat_p_span,
                                       lr->lat_p_gradx, lr->lat_p_grady) != 0)
            {
                wr_rc = -1;
            }
            free(flm);
        }
        else
        {
            wr_rc = -1;
        }
    }

    if (wr_rc == 0 && paths->outlatpix[0] != '\0')
    {
        if (lr->have_wfs_2d && lr->lat_pix_2d != NULL)
        {
            long ax_lp2[3] = { (long) lr->wfsx, (long) lr->wfsy, 1 };
            if (fdr_write_lat_fits_f32(paths->outlatpix, lr->lat_pix_2d, 2, ax_lp2, 5, (long) n_in,
                                       wfsfreq, dt_sec, (long) nbsubfr, kr->lat_cent,
                                       lr->lat_mode_min, lr->lat_mode_max, lr->lat_mode_std,
                                       (long) lr->lat_p_valid, lr->lat_p_med, lr->lat_p_std,
                                       lr->lat_p_span, lr->lat_p_gradx, lr->lat_p_grady) != 0)
            {
                wr_rc = -1;
            }
        }
        else
        {
            float *flp1 = (float *) malloc(sizeof(float) * (size_t) n_out);
            if (flp1 != NULL)
            {
                for (uint32_t p = 0; p < n_out; p++)
                {
                    flp1[p] = lr->pix_ok[p] ? (float) lr->lat_pix_1d[p] : 0.0f;
                }
                long ax_lp1[3] = { (long) n_out, 1, 1 };
                if (fdr_write_lat_fits_f32(paths->outlatpix, flp1, 1, ax_lp1, 5, (long) n_in,
                                           wfsfreq, dt_sec, (long) nbsubfr, kr->lat_cent,
                                           lr->lat_mode_min, lr->lat_mode_max, lr->lat_mode_std,
                                           (long) lr->lat_p_valid, lr->lat_p_med, lr->lat_p_std,
                                           lr->lat_p_span, lr->lat_p_gradx, lr->lat_p_grady) != 0)
                {
                    wr_rc = -1;
                }
                free(flp1);
            }
            else
            {
                wr_rc = -1;
            }
        }
    }

    if (wr_rc == 0 && paths->outlatdm[0] != '\0')
    {
        double  *inmod_data = NULL;
        float   *lat_dm_2d  = NULL;
        uint32_t dmx = 0, dmy = 0;

        if (paths->inmodes[0] != '\0' && strcmp(paths->inmodes, "none") != 0 &&
            strcmp(paths->inmodes, "null") != 0)
        {
            int  na_i    = 0;
            long ax_i[3] = { 1, 1, 1 };
            if (fdr_load_fits_f64(paths->inmodes, &inmod_data, &na_i, ax_i, NULL) != 0 ||
                na_i != 3 || ax_i[0] <= 0 || ax_i[1] <= 0 || (uint32_t) ax_i[2] != n_in)
            {
                fprintf(stderr, "factordynrm: invalid 3D inmodes '%s' (expected [dmx, dmy, %u])\n",
                        paths->inmodes, n_in);
                wr_rc = -1;
            }
            else
            {
                dmx            = (uint32_t) ax_i[0];
                dmy            = (uint32_t) ax_i[1];
                uint64_t n_act = (uint64_t) dmx * (uint64_t) dmy;
                lat_dm_2d      = (float *) calloc((size_t) n_act, sizeof(float));
                double *w_act  = (double *) calloc((size_t) n_act, sizeof(double));
                if (!lat_dm_2d || !w_act)
                {
                    free(w_act);
                    wr_rc = -1;
                }
                else
                {
                    double w_max = 0.0;
                    for (uint64_t a = 0; a < n_act; a++)
                    {
                        double w = 0.0;
                        for (uint32_t m = 0; m < n_in; m++)
                        {
                            double b = inmod_data[(size_t) m * n_act + a];
                            w       += b * b;
                        }
                        w_act[a] = w;
                        if (w > w_max)
                        {
                            w_max = w;
                        }
                    }
                    if (w_max > 0.0)
                    {
                        for (uint64_t a = 0; a < n_act; a++)
                        {
                            if (w_act[a] > 1.0e-6 * w_max)
                            {
                                double num = 0.0;
                                for (uint32_t m = 0; m < n_in; m++)
                                {
                                    double b = inmod_data[(size_t) m * n_act + a];
                                    num     += (b * b) * lr->lat_mode[m];
                                }
                                lat_dm_2d[a] = (float) (num / w_act[a]);
                            }
                        }
                    }
                    free(w_act);
                }
            }
        }
        else if (hdr->has_dmsize && hdr->dmx > 0 && hdr->dmy > 0 &&
                 (uint64_t) hdr->dmx * (uint64_t) hdr->dmy == (uint64_t) n_in)
        {
            dmx       = (uint32_t) hdr->dmx;
            dmy       = (uint32_t) hdr->dmy;
            lat_dm_2d = (float *) malloc(sizeof(float) * (size_t) n_in);
            if (lat_dm_2d == NULL)
            {
                wr_rc = -1;
            }
            else
            {
                for (uint32_t a = 0; a < n_in; a++)
                {
                    lat_dm_2d[a] = (float) lr->lat_mode[a];
                }
            }
        }
        else
        {
            fprintf(
                stderr,
                "factordynrm: outlatdm requires .inmodes [dmx,dmy,N_in] or zonal DMSIZEX*DMSIZEY==N_in\n");
            wr_rc = -1;
        }

        if (wr_rc == 0 && lat_dm_2d != NULL)
        {
            long ax_dm[3] = { (long) dmx, (long) dmy, 1 };
            if (fdr_write_lat_fits_f32(paths->outlatdm, lat_dm_2d, 2, ax_dm, 6, (long) n_in,
                                       wfsfreq, dt_sec, (long) nbsubfr, kr->lat_cent,
                                       lr->lat_mode_min, lr->lat_mode_max, lr->lat_mode_std,
                                       (long) lr->lat_p_valid, lr->lat_p_med, lr->lat_p_std,
                                       lr->lat_p_span, lr->lat_p_gradx, lr->lat_p_grady) != 0)
            {
                wr_rc = -1;
            }
        }

        free(inmod_data);
        free(lat_dm_2d);
    }

    return wr_rc;
}
