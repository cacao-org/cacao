// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    dmpreshaper_io.c
 * @brief   FITS I/O and multi-extension (MEF) kernel writer for compute_dm_preshaper
 */

// MILK_CMAKE_MANDATE_LAPACKE
// MILK_CMAKE_REQUEST_BLAS

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include "COREMOD_iofits/COREMOD_iofits.h"
#include "COREMOD_memory/COREMOD_memory.h"

#include "dmpreshaper_internal.h"

static void ps_ensure_parent_dir(const char *path)
{
    const char *slash = strrchr(path, '/');
    if (slash == NULL || slash == path)
    {
        return;
    }
    char   buf[STRINGMAXLEN_FULLFILENAME];
    size_t len = (size_t) (slash - path);
    if (len >= sizeof(buf))
    {
        len = sizeof(buf) - 1;
    }
    memcpy(buf, path, len);
    buf[len] = '\0';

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

int ps_load_fits_f64(const char  *raw_path,
                     double     **out_data,
                     int         *out_naxis,
                     long         out_naxes[3],
                     PS_RESP_HDR *hdr_opt)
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
        (void) fits_read_key(fptr, TDOUBLE, "WFSDT", &hdr_opt->wfsdt_sec, NULL, &kst);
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
    fprintf(stderr, "compdmpreshaper: built without CFITSIO support\n");
    return -1;
#endif
}

int ps_write_mef_kernel(const char        *raw_path,
                        const float       *c_data,
                        const long         c_naxes[3],
                        const float       *p_fwd,
                        const float       *p_pinv,
                        const long         p_naxes[3],
                        const float       *s_stat,
                        const float       *a_fwd,
                        const PS_OUT_META *meta)
{
    const char *path = (raw_path[0] == '!') ? (raw_path + 1) : raw_path;
    ps_ensure_parent_dir(path);

#ifdef USE_CFITSIO
    char tmp_path[STRINGMAXLEN_FULLFILENAME];
    char cfits_path[STRINGMAXLEN_FULLFILENAME];
    snprintf(tmp_path, sizeof(tmp_path), "%s.%d.tmp", path, (int) getpid());
    snprintf(cfits_path, sizeof(cfits_path), "!%s", tmp_path);

    fitsfile *fptr   = NULL;
    int       status = 0;
    if (fits_create_file(&fptr, cfits_path, &status) != 0)
    {
        fprintf(stderr, "compdmpreshaper: fits_create_file '%s' failed (%d)\n", tmp_path, status);
        return -1;
    }

    long     ax_c[3] = { c_naxes[0], c_naxes[1], c_naxes[2] };
    LONGLONG n_c     = (LONGLONG) ax_c[0] * ax_c[1] * ax_c[2];
    fits_create_img(fptr, FLOAT_IMG, 3, ax_c, &status);

    long   lval;
    double dval;

    lval = (long) meta->kmode;
    fits_update_key(fptr, TLONG, "KMODE", &lval,
                    "0=MIMO, 1=SISO_MOD, 2=SISO_UNI, 3=SISO_ACT, 4=MIMO_ACT", &status);
    dval = meta->dt_sec;
    fits_update_key(fptr, TDOUBLE, "DT_SEC", &dval, "Kernel tick period [s]", &status);
    lval = (long) meta->dmx;
    fits_update_key(fptr, TLONG, "DMX", &lval, "DM X size", &status);
    lval = (long) meta->dmy;
    fits_update_key(fptr, TLONG, "DMY", &lval, "DM Y size", &status);
    lval = (long) meta->n_in;
    fits_update_key(fptr, TLONG, "NBIN", &lval, "Number of calibrated DM modes/actuators", &status);
    lval = (long) meta->m_buf;
    fits_update_key(fptr, TLONG, "MBUF", &lval, "Number of look-ahead buffer slots (M - 1)",
                    &status);
    if (meta->kmode == 4u)
    {
        lval = (long) meta->stencil_rad;
        fits_update_key(fptr, TLONG, "STNCLRAD", &lval,
                        "Per-actuator local MIMO stencil radius R ((2R+1)x(2R+1))", &status);
        lval = (long) meta->stencil_nb;
        fits_update_key(fptr, TLONG, "STNCLNB", &lval,
                        "Number of neighbors per actuator stencil ((2R+1)^2)", &status);
    }
    dval = meta->tau_tar_us;
    fits_update_key(fptr, TDOUBLE, "TAUTARUS", &dval, "Target physical rise constant [us]",
                    &status);
    dval = meta->delay_us;
    fits_update_key(fptr, TDOUBLE, "DELAYUS", &dval, "Target causal transport delay [us]", &status);
    dval = meta->texp_us;
    fits_update_key(fptr, TDOUBLE, "TEXPUS", &dval, "WFS exposure boxcar width [us]", &status);
    dval = meta->lam_ctrl;
    fits_update_key(fptr, TDOUBLE, "LAMCTRL", &dval, "Control-effort regularization lambda",
                    &status);
    dval = meta->lam_diff;
    fits_update_key(fptr, TDOUBLE, "LAMDIFF", &dval, "Smoothness regularization lambda", &status);
    lval = (long) meta->deconv_exp;
    fits_update_key(fptr, TLONG, "DECONV", &lval, "1=two-sided Toeplitz exposure deconv", &status);
    dval = meta->lam_deconv;
    fits_update_key(fptr, TDOUBLE, "LAMDEC", &dval, "Exposure deconvolution regularization",
                    &status);
    lval = (long) meta->energy_weight;
    fits_update_key(fptr, TLONG, "ENRGWGT", &lval, "1=physical WFS/actuator energy weighting",
                    &status);
    dval = meta->max_gain;
    fits_update_key(fptr, TDOUBLE, "MAXGAIN", &dval, "Peak shaped step command gain", &status);
    dval = meta->err_before;
    fits_update_key(fptr, TDOUBLE, "ERRPRE", &dval, "Unshaped RMS tracking error", &status);
    dval = meta->err_after;
    fits_update_key(fptr, TDOUBLE, "ERRPOST", &dval, "Predicted pre-shaped tracking error",
                    &status);
    dval = meta->ov_before_pct;
    fits_update_key(fptr, TDOUBLE, "OVPRE", &dval, "Mean unshaped overshoot [%]", &status);
    dval = meta->ov_after_pct;
    fits_update_key(fptr, TDOUBLE, "OVPOST", &dval, "Mean predicted pre-shaped overshoot [%]",
                    &status);
    dval = meta->off_red_x;
    fits_update_key(fptr, TDOUBLE, "OFFREDX", &dval, "Peak off-diagonal reduction factor", &status);
    if (meta->has_s_stat && s_stat != NULL)
    {
        lval = 1;
        fits_update_key(fptr, TLONG, "SSTATON", &lval,
                        "1=static OPD->force zonal stencil S_STAT present", &status);
        lval = (long) meta->sstat_rad;
        fits_update_key(fptr, TLONG, "SSTATRAD", &lval, "Static S_STAT stencil radius R_s",
                        &status);
        lval = (long) meta->sstat_nb;
        fits_update_key(fptr, TLONG, "SSTATNB", &lval, "Static S_STAT neighbors ((2*R_s+1)^2)",
                        &status);
        lval = 1;
        fits_update_key(fptr, TLONG, "SSTATPRE", &lval,
                        "1=cascade f_eq=S_STAT*w_des feeds C_dyn", &status);
    }
    if (meta->has_a_fwd && a_fwd != NULL)
    {
        lval = 1;
        fits_update_key(fptr, TLONG, "AFWDON", &lval,
                        "1=exact static forward operator A_FWD present", &status);
        lval = (long) meta->afwd_rad;
        fits_update_key(fptr, TLONG, "AFWDRAD", &lval, "Forward A_FWD stencil radius R_f",
                        &status);
        lval = (long) meta->afwd_nb;
        fits_update_key(fptr, TLONG, "AFWDNB", &lval, "Forward A_FWD neighbors ((2*R_f+1)^2)",
                        &status);
    }

    fits_write_img(fptr, TFLOAT, 1, n_c, (void *) c_data, &status);

    /* Append forward and dual projection bases as named image extensions for modal/MIMO modes */
    if (p_fwd != NULL && p_pinv != NULL)
    {
        long     ax_p[3] = { p_naxes[0], p_naxes[1], p_naxes[2] };
        LONGLONG n_p     = (LONGLONG) ax_p[0] * ax_p[1] * ax_p[2];

        fits_create_img(fptr, FLOAT_IMG, 3, ax_p, &status);
        fits_update_key(fptr, TSTRING, "EXTNAME", (void *) "P_FWD", "Forward DM mode basis",
                        &status);
        fits_write_img(fptr, TFLOAT, 1, n_p, (void *) p_fwd, &status);

        fits_create_img(fptr, FLOAT_IMG, 3, ax_p, &status);
        fits_update_key(fptr, TSTRING, "EXTNAME", (void *) "P_PINV",
                        "Dual projection basis (P_PINV^T P_FWD = I)", &status);
        fits_write_img(fptr, TFLOAT, 1, n_p, (void *) p_pinv, &status);
    }

    /* Optional static OPD->force zonal stencil S_STAT [sstat_nb, dmx*dmy] */
    if (meta->has_s_stat && s_stat != NULL)
    {
        long     ax_s[2] = { (long) meta->sstat_nb, (long) ((size_t) meta->dmx * meta->dmy) };
        LONGLONG n_s     = (LONGLONG) ax_s[0] * ax_s[1];
        fits_create_img(fptr, FLOAT_IMG, 2, ax_s, &status);
        fits_update_key(fptr, TSTRING, "EXTNAME", (void *) "S_STAT",
                        "Per-actuator static OPD->force gather stencil", &status);
        lval = (long) meta->sstat_rad;
        fits_update_key(fptr, TLONG, "SSTATRAD", &lval, "Static stencil radius R_s", &status);
        lval = (long) meta->sstat_nb;
        fits_update_key(fptr, TLONG, "SSTATNB", &lval, "Static stencil neighbors", &status);
        fits_write_img(fptr, TFLOAT, 1, n_s, (void *) s_stat, &status);
    }

    /* Optional exact SPD static forward operator A_FWD [afwd_nb, dmx*dmy] for dm01actual */
    if (meta->has_a_fwd && a_fwd != NULL)
    {
        long     ax_f[2] = { (long) meta->afwd_nb, (long) ((size_t) meta->dmx * meta->dmy) };
        LONGLONG n_f     = (LONGLONG) ax_f[0] * ax_f[1];
        fits_create_img(fptr, FLOAT_IMG, 2, ax_f, &status);
        fits_update_key(fptr, TSTRING, "EXTNAME", (void *) "A_FWD",
                        "Per-actuator exact static forward equilibrium operator", &status);
        lval = (long) meta->afwd_rad;
        fits_update_key(fptr, TLONG, "AFWDRAD", &lval, "Forward stencil radius R_f", &status);
        lval = (long) meta->afwd_nb;
        fits_update_key(fptr, TLONG, "AFWDNB", &lval, "Forward stencil neighbors", &status);
        fits_write_img(fptr, TFLOAT, 1, n_f, (void *) a_fwd, &status);
    }

    fits_close_file(fptr, &status);
    if (status != 0)
    {
        remove(tmp_path);
        fprintf(stderr, "compdmpreshaper: FITS write failed for '%s' (%d)\n", path, status);
        return -1;
    }
    if (rename(tmp_path, path) != 0)
    {
        remove(tmp_path);
        fprintf(stderr, "compdmpreshaper: rename '%s' -> '%s' failed: %s\n", tmp_path, path,
                strerror(errno));
        return -1;
    }
    return 0;
#else
    (void) c_data;
    (void) c_naxes;
    (void) p_fwd;
    (void) p_pinv;
    (void) p_naxes;
    (void) s_stat;
    (void) a_fwd;
    (void) meta;
    return -1;
#endif
}

int ps_write_simple_fits_f32(const char  *raw_path,
                             const float *data,
                             const long   naxes[3],
                             double       dt_sec)
{
    const char *path = (raw_path[0] == '!') ? (raw_path + 1) : raw_path;
    ps_ensure_parent_dir(path);

#ifdef USE_CFITSIO
    char tmp_path[STRINGMAXLEN_FULLFILENAME];
    char cfits_path[STRINGMAXLEN_FULLFILENAME];
    snprintf(tmp_path, sizeof(tmp_path), "%s.%d.tmp", path, (int) getpid());
    snprintf(cfits_path, sizeof(cfits_path), "!%s", tmp_path);

    fitsfile *fptr   = NULL;
    int       status = 0;
    if (fits_create_file(&fptr, cfits_path, &status) != 0)
    {
        return -1;
    }
    long     ax[3] = { naxes[0], naxes[1], naxes[2] };
    LONGLONG n_el  = (LONGLONG) ax[0] * ax[1] * ax[2];
    fits_create_img(fptr, FLOAT_IMG, 3, ax, &status);
    fits_update_key(fptr, TDOUBLE, "DT_SEC", &dt_sec, "Time-bin width [s]", &status);
    fits_write_img(fptr, TFLOAT, 1, n_el, (void *) data, &status);
    fits_close_file(fptr, &status);
    if (status != 0)
    {
        remove(tmp_path);
        return -1;
    }
    if (rename(tmp_path, path) != 0)
    {
        remove(tmp_path);
        return -1;
    }
    return 0;
#else
    (void) data;
    (void) naxes;
    (void) dt_sec;
    return -1;
#endif
}
