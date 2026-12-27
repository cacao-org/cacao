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
 * @file    pyWFSfftcal.c
 * @brief   Generic Cal-FFT-GN Pyramid WFS calibration compute unit (`cacao-fpsexec-pywfsfftcal`)
 *
 * Instrument-independent MILK/CACAO FPS compute unit that processes standard CACAO WFS/DM
 * calibration products (flat-WF reference `wfsref`, DM control modes `CMmodesDM`, optional pupil
 * amplitude, `pyWFSgridmatch` 4-pupil geometry `nomgeom`, `wfsmask`, and modal response
 * `CMmodesWFS`) into the complete FITS calibration directory consumed by `cacao-fpsexec-pywfsfft`.
 *
 * Supports arbitrary even WFS grid sizes `N`, unsegmented or arbitrary multi-island spider pupils
 * (via generic BFS connected-components segmentation), empirical pupil recovery directly from
 * `wfsref` when no separate pupil camera image is supplied, MEMS or continuous-facesheet
 * biharmonic plate DMs, optional oblique island-piston nulling, and empirical small-signal
 * Jacobian modal gain calibration.
 */

#include <errno.h>
#include <fftw3.h>
#include <fitsio.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "milk_blas_lapacke.h"
#include "milk_runnable.h"
#include "COREMOD_memory/COREMOD_memory.h"
#include "fps_cli_sync.h"
#include "processinfo.h"

#include "pyramidWFStools.h"
#include "pyrwfs_tlm_core.h"

#ifndef M_PI
#    define M_PI 3.14159265358979323846
#endif

/* ================================================================
 * 1.  FPS PARAMETERS
 * ============================================================= */

static char     p_inwfsref[FUNCTION_PARAMETER_STRMAXLEN]  = "wfsref.fits";
static char     p_indmmodes[FUNCTION_PARAMETER_STRMAXLEN] = "CMmodesDM.fits";
static char     p_inwfsmask[FUNCTION_PARAMETER_STRMAXLEN] = "";
static char     p_incmwfs[FUNCTION_PARAMETER_STRMAXLEN]   = "";
static char     p_inpup[FUNCTION_PARAMETER_STRMAXLEN]     = "";
static char     p_innomgeom[FUNCTION_PARAMETER_STRMAXLEN] = "";
static char     p_outcaldir[FUNCTION_PARAMETER_STRMAXLEN] = "./pywfsfft_cal";

static double   p_lambda_um     = 1.00;
static double   p_pup_sep       = 0.0; /* <=0: auto-detect from nomgeom or wfsref */
static double   p_fstop_frac    = 0.45;
static double   p_dm_diam       = 0.95;
static double   p_if_coupling   = 0.15;
static double   p_plate_k2      = 0.0;
static double   p_plate_k4      = 0.0;
static double   p_dm_sign       = -1.0; /* -1 reflective (-4pi/lam), +1 inverted */
static double   p_proj_ridge    = 1e-4;
static int64_t  p_seg_islands   = 1;
static int64_t  p_gain_cal      = 1;
static int64_t  p_null_islands   = 0;
static uint32_t p_n_inc_samples  = 64;
static uint32_t p_fish_blk_nmode = 128;

/* Live FPS calibration telemetry outputs */
static uint32_t o_n_fft_f     = 0;
static uint32_t o_n_pup_f     = 0;
static uint32_t o_n_pup_c     = 0;
static uint32_t o_n_mode      = 0;
static uint32_t o_n_islands   = 0;
static float    o_pup_sep_x   = 0.0f;
static float    o_pup_sep_y   = 0.0f;
static float    o_flat_corr_f = 0.0f;
static float    o_flat_corr_c = 0.0f;
static float    o_gain_min    = 1.0f;
static float    o_gain_med    = 1.0f;
static float    o_gain_max    = 1.0f;
static float    o_cal_sec     = 0.0f;

#define FPS_PARAMS_PYWFSFFTCAL(X)                                                                \
    X(".inwfsref", p_inwfsref, FPTYPE_FILENAME, 1,                                               \
      FPFLAG_DEFAULT_INPUT | FPFLAG_PRIMARY_CLI_INPUT,                                           \
      "dark-sub flat-WF WFS reference (FITS path or SHM stream)")                                \
    X(".indmmodes", p_indmmodes, FPTYPE_FILENAME, 1,                                             \
      FPFLAG_DEFAULT_INPUT | FPFLAG_PRIMARY_CLI_INPUT,                                           \
      "DM control mode cube CMmodesDM (FITS path or SHM stream)")                                \
    X(".outcaldir", p_outcaldir, FPTYPE_DIRNAME, 1,                                              \
      FPFLAG_DEFAULT_INPUT | FPFLAG_PRIMARY_CLI_INPUT,                                           \
      "output Cal-FFT-GN calibration directory")                                                 \
    X(".inwfsmask", p_inwfsmask, FPTYPE_FILENAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,    \
      "optional active WFS pixel mask (FITS or SHM)")                                            \
    X(".incmwfs", p_incmwfs, FPTYPE_FILENAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,        \
      "optional empirical modal WFS RM cube CMmodesWFS for gain cal")                            \
    X(".inpup", p_inpup, FPTYPE_FILENAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,            \
      "optional entrance-pupil amplitude (empty = auto from 4-pupil sum of wfsref)")             \
    X(".innomgeom", p_innomgeom, FPTYPE_FILENAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,    \
      "optional [4x4] 4-pupil geometry from pyWFSgridmatch (FITS or SHM)")                       \
    X(".lambda_um", &p_lambda_um, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,    \
      "WFS effective wavelength [um]")                                                           \
    X(".pup_sep", &p_pup_sep, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,        \
      "4-pupil center separation fraction of N (<=0: auto from nomgeom/wfsref)")                 \
    X(".fstop_frac", &p_fstop_frac, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,  \
      "focal-plane field stop radius fraction of N")                                             \
    X(".dm_diam", &p_dm_diam, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,        \
      "DM active grid span across the N/2 pupil box")                                            \
    X(".if_coupling", &p_if_coupling, FPTYPE_FLOAT64, 0,                                         \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT, "DM Gaussian actuator influence coupling")        \
    X(".plate_k2", &p_plate_k2, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,      \
      "optional continuous-facesheet membrane stiffness k2 (0=MEMS/Gaussian)")                   \
    X(".plate_k4", &p_plate_k4, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,      \
      "optional continuous-facesheet biharmonic bending stiffness k4 (0=MEMS)")                  \
    X(".dm_sign", &p_dm_sign, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,        \
      "optical OPD sign of +1 um DM surface (-1 reflective, +1 inverted)")                       \
    X(".proj_ridge", &p_proj_ridge, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,  \
      "Tikhonov ridge fraction for phase-to-mode projector p2m")                                 \
    X(".seg_islands", &p_seg_islands, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,  \
      "BFS-segment disconnected spider islands in pup_mask bits 2..4 (up to 7 islands)")         \
    X(".gain_cal", &p_gain_cal, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,        \
      "empirical small-signal Jacobian gain calibration against incmwfs")                        \
    X(".null_islands", &p_null_islands, FPTYPE_ONOFF, 0,                                         \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                   \
      "oblique island-piston nulling in p2m (only when DM modes do not null petals)")            \
    X(".n_inc_samples", &p_n_inc_samples, FPTYPE_UINT32, 0,                                      \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                   \
      "Monte Carlo random-phase samples for incoherent halo template i_inc")                     \
    X(".fish_blk_nmode", &p_fish_blk_nmode, FPTYPE_UINT32, 0,                                    \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                   \
      "leading DM modes saved in flat-WF output Fisher block mode_fish_blk.fits (0=off)")        \
    X(".out.n_fft_f", &o_n_fft_f, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                       \
      "calibrated fine FFT grid size N")                                                         \
    X(".out.n_pup_f", &o_n_pup_f, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                       \
      "active fine pupil phase pixels")                                                          \
    X(".out.n_pup_c", &o_n_pup_c, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                       \
      "active coarse pupil phase pixels")                                                        \
    X(".out.n_mode", &o_n_mode, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                         \
      "calibrated DM control modes")                                                             \
    X(".out.n_islands", &o_n_islands, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                   \
      "detected pupil islands (1=unsegmented, 2..7=spider-segmented)")                           \
    X(".out.pup_sep_x", &o_pup_sep_x, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                  \
      "calibrated horizontal 4-pupil separation fraction")                                       \
    X(".out.pup_sep_y", &o_pup_sep_y, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                  \
      "calibrated vertical 4-pupil separation fraction")                                         \
    X(".out.flat_corr_f", &o_flat_corr_f, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,              \
      "fine calibrated flat-WF intensity Pearson correlation")                                   \
    X(".out.flat_corr_c", &o_flat_corr_c, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,              \
      "coarse calibrated flat-WF intensity Pearson correlation")                                 \
    X(".out.gain_min", &o_gain_min, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                    \
      "minimum empirical modal gain calibration factor")                                         \
    X(".out.gain_med", &o_gain_med, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                    \
      "median empirical modal gain calibration factor")                                          \
    X(".out.gain_max", &o_gain_max, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                    \
      "maximum empirical modal gain calibration factor")                                         \
    X(".out.cal_sec", &o_cal_sec, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                      \
      "calibration wall compute time [s]")

MILK_PARAMS_DEFINE(pyWFSfftcal, FPS_PARAMS_PYWFSFFTCAL);

/* ================================================================
 * 2.  GENERIC FITS + MILK SHM I/O HELPERS
 * ============================================================= */

static int mkdir_p(const char *path)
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

static double *load_array_f64(
    const char *spec,
    int        *nx_out,
    int        *ny_out,
    int        *nz_out)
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
                int    nx    = (int) naxes[0];
                int    ny    = (naxis >= 2) ? (int) naxes[1] : 1;
                int    nz    = (naxis >= 3) ? (int) naxes[2] : 1;
                size_t nelem = (size_t) nx * (size_t) ny * (size_t) nz;
                double *buf  = (double *) calloc(nelem > 0u ? nelem : 1u, sizeof(double));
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
    int    nx    = (int) img.md->size[0];
    int    ny    = (img.md->naxis >= 2) ? (int) img.md->size[1] : 1;
    int    nz    = (img.md->naxis >= 3) ? (int) img.md->size[2] : 1;
    size_t nelem = (size_t) nx * (size_t) ny * (size_t) nz;
    double *buf  = (double *) calloc(nelem > 0u ? nelem : 1u, sizeof(double));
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

static int save_fits_f32(const char *path, const double *src, int nx, int ny)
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
    fitsfile *fptr   = NULL;
    int       status = 0;
    long      naxes[2] = { (long) nx, (long) ny };
    fits_create_file(&fptr, path, &status);
    fits_create_img(fptr, FLOAT_IMG, 2, naxes, &status);
    fits_write_img(fptr, TFLOAT, 1, (LONGLONG) n, tmp, &status);
    fits_close_file(fptr, &status);
    free(tmp);
    return (status == 0) ? 0 : -1;
}

static int save_fits_f32_3d(const char *path, const double *src, int nx, int ny, int nz)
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

static int save_fits_u8(const char *path, const uint8_t *src, int nx, int ny)
{
    size_t n = (size_t) nx * (size_t) ny;
    remove(path);
    fitsfile *fptr   = NULL;
    int       status = 0;
    long      naxes[2] = { (long) nx, (long) ny };
    fits_create_file(&fptr, path, &status);
    fits_create_img(fptr, BYTE_IMG, 2, naxes, &status);
    fits_write_img(fptr, TBYTE, 1, (LONGLONG) n, (void *) src, &status);
    fits_close_file(fptr, &status);
    return (status == 0) ? 0 : -1;
}

/* ================================================================
 * 3.  GENERIC OPTICS, PUPIL, BFS ISLANDS, AND DM PLATE HELPERS
 * ============================================================= */

static void bin_2d_exact(const double *src, int n_in, double *dst, int n_out)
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

static int cmp_double(const void *a, const void *b);
static void build_pyramid_mask_2d(
    int     n_fft,
    double  sep_x,
    double  sep_y,
    double  fstop_frac,
    double *re_out,
    double *im_out);
static double pearson_corr(const double *a, const double *b, size_t n);

/* Evaluate uncalibrated flat-WF intensity Pearson correlation against wfsref for (sep_x, sep_y) */
static double eval_flat_sep_corr(
    const double *pup_f,
    int           n_wf_f,
    int           n_f,
    int           pad_f,
    double        sep_x,
    double        sep_y,
    double        fstop_frac,
    const double *wr_full,
    double       *mfoc_re,
    double       *mfoc_im,
    fftw_complex *fb_in,
    fftw_complex *fb_out,
    fftw_complex *Ew0_f,
    fftw_plan     pf_fwd,
    fftw_plan     pf_inv,
    double       *I0_raw)
{
    size_t n_f2    = (size_t) n_f * (size_t) n_f;
    double inv_n2f = 1.0 / (double) n_f2;
    build_pyramid_mask_2d(n_f, sep_x, sep_y, fstop_frac, mfoc_re, mfoc_im);
    memset(fb_in, 0, n_f2 * sizeof(fftw_complex));
    for (int y = 0; y < n_wf_f; y++)
    {
        for (int x = 0; x < n_wf_f; x++)
        {
            fb_in[(size_t) (pad_f + y) * (size_t) n_f + (size_t) (pad_f + x)][0] =
                pup_f[(size_t) y * (size_t) n_wf_f + (size_t) x];
        }
    }
    fftw_execute(pf_fwd);
    for (size_t i = 0; i < n_f2; i++)
    {
        double ar    = fb_out[i][0];
        double ai    = fb_out[i][1];
        double mr    = mfoc_re[i] * inv_n2f;
        double mi    = mfoc_im[i] * inv_n2f;
        fb_out[i][0] = ar * mr - ai * mi;
        fb_out[i][1] = ar * mi + ai * mr;
    }
    fftw_execute(pf_inv);
    for (size_t i = 0; i < n_f2; i++)
    {
        I0_raw[i] = Ew0_f[i][0] * Ew0_f[i][0] + Ew0_f[i][1] * Ew0_f[i][1];
    }
    return pearson_corr(I0_raw, wr_full, n_f2);
}

/* Flat-WF Gerchberg-Saxton empirical entrance-pupil amplitude recovery directly from wfsref.
 * Deconvolves unmodulated/modulated pyramid diffraction rims, central obscuration shifts, and
 * spider shadows using only the exact 2D-FFT pyramid forward/adjoint operator (zero pupil camera
 * and zero pupil shape assumptions). Returns uncalibrated flat-WF Pearson correlation. */
static double gs_reconstruct_pupil_from_wfsref(
    const double *wr_full,
    int           n_f,
    int           n_wf_f,
    int           pad_f,
    double        sep_x,
    double        sep_y,
    double        fstop_frac,
    int           n_iter,
    double        amp_thr,
    double       *pup_out,
    double       *mfoc_re,
    double       *mfoc_im,
    fftw_complex *fb_in,
    fftw_complex *fb_out,
    fftw_complex *Ew0_f,
    fftw_plan     pf_fwd,
    fftw_plan     pf_inv,
    double       *I0_raw)
{
    size_t  n_f2    = (size_t) n_f * (size_t) n_f;
    int     n_wf2   = n_wf_f * n_wf_f;
    double  inv_n2f = 1.0 / (double) n_f2;
    double *amp_obs = (double *) malloc(n_f2 * sizeof(double));
    for (size_t i = 0; i < n_f2; i++)
    {
        amp_obs[i] = sqrt(wr_full[i] > 0.0 ? wr_full[i] : 0.0);
    }

    build_pyramid_mask_2d(n_f, sep_x, sep_y, fstop_frac, mfoc_re, mfoc_im);
    for (int i = 0; i < n_wf2; i++)
    {
        pup_out[i] = 1.0;
    }

    for (int it = 0; it < n_iter; it++)
    {
        /* Forward: Ew0_f = IFFT(M_foc * FFT(pad(pup_out))) */
        memset(fb_in, 0, n_f2 * sizeof(fftw_complex));
        for (int y = 0; y < n_wf_f; y++)
        {
            for (int x = 0; x < n_wf_f; x++)
            {
                fb_in[(size_t) (pad_f + y) * (size_t) n_f + (size_t) (pad_f + x)][0] =
                    pup_out[(size_t) y * (size_t) n_wf_f + (size_t) x];
            }
        }
        fftw_execute(pf_fwd);
        for (size_t i = 0; i < n_f2; i++)
        {
            double ar    = fb_out[i][0];
            double ai    = fb_out[i][1];
            double mr    = mfoc_re[i] * inv_n2f;
            double mi    = mfoc_im[i] * inv_n2f;
            fb_out[i][0] = ar * mr - ai * mi;
            fb_out[i][1] = ar * mi + ai * mr;
        }
        fftw_execute(pf_inv);

        /* Modulus projection in WFS plane -> Adjoint back to entrance pupil */
        for (size_t i = 0; i < n_f2; i++)
        {
            double er  = Ew0_f[i][0];
            double ei  = Ew0_f[i][1];
            double mag = hypot(er, ei);
            if (mag > 1e-12)
            {
                double sc   = amp_obs[i] / mag;
                fb_in[i][0] = er * sc;
                fb_in[i][1] = ei * sc;
            }
            else
            {
                fb_in[i][0] = 0.0;
                fb_in[i][1] = 0.0;
            }
        }
        fftw_execute(pf_fwd);
        for (size_t i = 0; i < n_f2; i++)
        {
            double ar    = fb_out[i][0];
            double ai    = fb_out[i][1];
            double mr    = mfoc_re[i] * inv_n2f;
            double mi    = -mfoc_im[i] * inv_n2f;
            fb_out[i][0] = ar * mr - ai * mi;
            fb_out[i][1] = ar * mi + ai * mr;
        }
        fftw_execute(pf_inv);

        /* Real non-negative pupil projection */
        for (int y = 0; y < n_wf_f; y++)
        {
            for (int x = 0; x < n_wf_f; x++)
            {
                double v = Ew0_f[(size_t) (pad_f + y) * (size_t) n_f + (size_t) (pad_f + x)][0];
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
            qsort(bright, (size_t) nb, sizeof(double), cmp_double);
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

    return eval_flat_sep_corr(pup_out, n_wf_f, n_f, pad_f, sep_x, sep_y, fstop_frac, wr_full,
                              mfoc_re, mfoc_im, fb_in, fb_out, Ew0_f, pf_fwd, pf_inv, I0_raw);
}

/* Generic 4-neighbor BFS connected-components pupil island segmentation (1..7 islands) */
static int build_pup_mask_generic(
    const double *pup_amp,
    int           n_wf,
    int           seg_islands,
    uint8_t      *mask_out,
    int          *n_pup_out)
{
    int     n2      = n_wf * n_wf;
    int     n_pup   = 0;
    uint8_t *qid    = (uint8_t *) calloc((size_t) n2, sizeof(uint8_t));
    int     *comp   = (int *) malloc((size_t) n2 * sizeof(int));
    int     *queue  = (int *) malloc((size_t) n2 * sizeof(int));
    int      n_isl  = 0;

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
                c_size = (int *) realloc(c_size, (size_t) max_comp * sizeof(int));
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

        /* 2. Keep up to 7 significant islands (>= 2% of active pupil area), sorted by size */
        int min_sz = n_pup / 50;
        if (min_sz < 4)
        {
            min_sz = 4;
        }
        int kept[8];
        for (int k = 0; k < 7; k++)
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
            m |= (uint8_t) ((qid[i] & 7u) << 2);
        }
        mask_out[i] = m;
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

/* Derive coarse mask [n_wf_c x n_wf_c] inheriting 2x2 majority island IDs from fine mask_f
 * so coarse/fine island labels match 1:1 even when thin spiders alias at N/4 resolution. */
static void derive_coarse_mask_from_fine(
    const double  *pup_c,
    int            n_wf_c,
    const uint8_t *mask_f,
    int            n_wf_f,
    int            n_isl_f,
    uint8_t       *mask_c_out,
    int           *n_pup_c_out)
{
    int n_pup_c = 0;
    for (int yc = 0; yc < n_wf_c; yc++)
    {
        for (int xc = 0; xc < n_wf_c; xc++)
        {
            int     ic = yc * n_wf_c + xc;
            uint8_t m  = 0u;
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
                int votes[8] = { 0, 0, 0, 0, 0, 0, 0, 0 };
                for (int dy = 0; dy < 2; dy++)
                {
                    int yf = 2 * yc + dy;
                    if (yf >= n_wf_f) continue;
                    for (int dx = 0; dx < 2; dx++)
                    {
                        int xf = 2 * xc + dx;
                        if (xf >= n_wf_f) continue;
                        uint8_t mf = mask_f[yf * n_wf_f + xf];
                        if (mf & 1u)
                        {
                            int q = (int) ((mf >> 2) & 7u);
                            if (q >= 1 && q <= 7) votes[q]++;
                        }
                    }
                }
                int best_q = 1;
                int best_v = -1;
                for (int q = 1; q <= 7; q++)
                {
                    if (votes[q] > best_v)
                    {
                        best_v = votes[q];
                        best_q = q;
                    }
                }
                m |= (uint8_t) ((best_q & 7u) << 2);
            }
            mask_c_out[ic] = m;
        }
    }
    if (n_pup_c_out)
    {
        *n_pup_c_out = n_pup_c;
    }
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

static void build_pyramid_mask_2d(
    int     n_fft,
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
            double xr    = tx_re[kx];
            double xi    = tx_im[kx];
            size_t idx   = (size_t) ky * (size_t) n_fft + (size_t) kx;
            re_out[idx]  = yr * xr - yi * xi;
            im_out[idx]  = yr * xi + yi * xr;
        }
    }
    free(tx_re);
    free(tx_im);
    free(ty_re);
    free(ty_im);
}

static double pearson_corr(const double *a, const double *b, size_t n)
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

/* Solve optional continuous-facesheet static plate compliance:
 *   (I - k2*L + k4*L^2) U_eff = U_dm
 * using exact symmetric positive-definite banded Cholesky (`LAPACKE_dpbsv`), half-bandwidth 2*dmx. */
static int apply_plate_compliance_in_place(
    double *U_col_major, /* [n_act x n_mode] column-major (mode columns) */
    int     dmx,
    int     dmy,
    int     n_mode,
    double  k2,
    double  k4)
{
    int     n_act = dmx * dmy;
    int     kd    = 2 * dmx;
    int     ldab  = kd + 1;
    uint8_t *pm   = (uint8_t *) calloc((size_t) n_act, sizeof(uint8_t));
    double   cx   = 0.5 * (double) (dmx - 1);
    double   cy   = 0.5 * (double) (dmy - 1);
    double   rx   = 0.5 * (double) dmx + 0.5;
    double   ry   = 0.5 * (double) dmy + 0.5;
    for (int y = 0; y < dmy; y++)
    {
        for (int x = 0; x < dmx; x++)
        {
            double dx = ((double) x - cx) / rx;
            double dy = ((double) y - cy) / ry;
            if (dx * dx + dy * dy <= 1.0)
            {
                pm[y * dmx + x] = 1u;
            }
        }
    }

    /* Build sparse Laplacian L (up to 5 nonzeros per row) */
    int    *L_cnt = (int *) calloc((size_t) n_act, sizeof(int));
    int    *L_col = (int *) calloc((size_t) n_act * 5u, sizeof(int));
    double *L_val = (double *) calloc((size_t) n_act * 5u, sizeof(double));
    const int dy4[4] = { -1, 1, 0, 0 };
    const int dx4[4] = { 0, 0, -1, 1 };

    for (int y = 0; y < dmy; y++)
    {
        for (int x = 0; x < dmx; x++)
        {
            int idx = y * dmx + x;
            if (!pm[idx]) continue;
            int cnt = 0;
            int deg = 0;
            for (int d = 0; d < 4; d++)
            {
                int ny = y + dy4[d];
                int nx = x + dx4[d];
                if (ny >= 0 && ny < dmy && nx >= 0 && nx < dmx && pm[ny * dmx + nx])
                {
                    L_col[idx * 5 + cnt] = ny * dmx + nx;
                    L_val[idx * 5 + cnt] = 1.0;
                    cnt++;
                    deg++;
                }
            }
            L_col[idx * 5 + cnt] = idx;
            L_val[idx * 5 + cnt] = -(double) deg;
            L_cnt[idx]           = cnt + 1;
        }
    }

    /* Assemble upper banded SPD matrix AB in LAPACK column-major upper band format:
     * AB[kd + i - j + j * ldab] = A(i, j) for j - kd <= i <= j */
    double *AB = (double *) calloc((size_t) ldab * (size_t) n_act, sizeof(double));
    for (int i = 0; i < n_act; i++)
    {
        /* +I */
        AB[(size_t) i * (size_t) ldab + (size_t) kd] += 1.0;
        /* -k2 * L */
        for (int a = 0; a < L_cnt[i]; a++)
        {
            int j = L_col[i * 5 + a];
            if (j >= i && j - i <= kd)
            {
                AB[(size_t) j * (size_t) ldab + (size_t) (kd + i - j)] -= k2 * L_val[i * 5 + a];
            }
        }
        /* +k4 * (L^2): L is symmetric, so (L^2)_{i,j} = sum_m L_{i,m} L_{m,j} */
        if (k4 > 0.0)
        {
            for (int a = 0; a < L_cnt[i]; a++)
            {
                int    m   = L_col[i * 5 + a];
                double lim = L_val[i * 5 + a];
                for (int b = 0; b < L_cnt[m]; b++)
                {
                    int j = L_col[m * 5 + b];
                    if (j >= i && j - i <= kd)
                    {
                        AB[(size_t) j * (size_t) ldab + (size_t) (kd + i - j)] +=
                            k4 * lim * L_val[m * 5 + b];
                    }
                }
            }
        }
    }
    free(pm);
    free(L_cnt);
    free(L_col);
    free(L_val);

    lapack_int info = LAPACKE_dpbsv(LAPACK_COL_MAJOR, 'U', (lapack_int) n_act, (lapack_int) kd,
                                    (lapack_int) n_mode, AB, (lapack_int) ldab, U_col_major,
                                    (lapack_int) n_act);
    free(AB);
    return (info == 0) ? 0 : -1;
}

/* ================================================================
 * 4.  MAIN FPS COMPUTE FUNCTION
 * ============================================================= */

static int cmp_double(const void *a, const void *b)
{
    double da = *(const double *) a;
    double db = *(const double *) b;
    return (da < db) ? -1 : ((da > db) ? 1 : 0);
}

static MILK_HOT errno_t pyWFSfftcal_compute(const MILK_RUNNABLE *self)
{
    DEBUG_TRACE_FSTART();
    (void) self;

    struct timespec ts0, ts1;
    clock_gettime(CLOCK_MONOTONIC, &ts0);

    /* 1. Load required flat-WF reference wfsref [N x N] and DM control modes [dmx x dmy x M] */
    int     n_f = 0, ny_f = 0, nz_f = 0;
    double *wr_full = load_array_f64(p_inwfsref, &n_f, &ny_f, &nz_f);
    if (wr_full == NULL || n_f < 16 || n_f != ny_f || (n_f % 2) != 0)
    {
        fprintf(stderr, "[pyWFSfftcal] ERROR: invalid inwfsref '%s' (%dx%d; need even square N>=16)\n",
                p_inwfsref, n_f, ny_f);
        free(wr_full);
        DEBUG_TRACE_FEXIT();
        return RETURN_FAILURE;
    }
    int has_coarse = ((n_f % 4) == 0 && n_f >= 32) ? 1 : 0;

    int     dmx = 0, dmy = 0, n_mode = 0;
    double *cm_dm = load_array_f64(p_indmmodes, &dmx, &dmy, &n_mode);
    if (cm_dm == NULL || dmx < 2 || dmy < 2 || n_mode < 1)
    {
        fprintf(stderr, "[pyWFSfftcal] ERROR: invalid indmmodes '%s' (%dx%dx%d)\n", p_indmmodes,
                dmx, dmy, n_mode);
        free(wr_full);
        free(cm_dm);
        DEBUG_TRACE_FEXIT();
        return RETURN_FAILURE;
    }

    size_t n_f2  = (size_t) n_f * (size_t) n_f;
    double wr_sm = 0.0;
    for (size_t i = 0; i < n_f2; i++)
    {
        if (wr_full[i] < 0.0) wr_full[i] = 0.0;
        wr_sm += wr_full[i];
    }
    if (wr_sm <= 1e-18)
    {
        fprintf(stderr, "[pyWFSfftcal] ERROR: inwfsref has zero positive flux\n");
        free(wr_full);
        free(cm_dm);
        DEBUG_TRACE_FEXIT();
        return RETURN_FAILURE;
    }
    for (size_t i = 0; i < n_f2; i++) wr_full[i] /= wr_sm;

    /* 2. Resolve 4-pupil geometry & separation (explicit, from nomgeom, or auto-detected) */
    pyrwfs_pupgeom_t geom;
    memset(&geom, 0, sizeof(geom));
    int has_geom = 0;
    if (p_innomgeom[0] != '\0')
    {
        int     gx = 0, gy = 0, gz = 0;
        double *gm = load_array_f64(p_innomgeom, &gx, &gy, &gz);
        if (gm != NULL && gx == 4 && gy == 4)
        {
            for (int q = 0; q < 4; q++)
            {
                geom.xc[q]   = (float) gm[q * 4 + 0];
                geom.yc[q]   = (float) gm[q * 4 + 1];
                geom.rout[q] = (float) gm[q * 4 + 2];
                geom.rin[q]  = (float) gm[q * 4 + 3];
            }
            has_geom = 1;
        }
        free(gm);
    }
    if (!has_geom && (p_pup_sep <= 0.0 || p_inpup[0] == '\0'))
    {
        float *wr_f32 = (float *) malloc(n_f2 * sizeof(float));
        for (size_t i = 0; i < n_f2; i++) wr_f32[i] = (float) wr_full[i];
        if (pyrwfs_detect_pupils(wr_f32, (uint32_t) n_f, (uint32_t) n_f, 0.25f, &geom) == 0)
        {
            has_geom = 1;
        }
        free(wr_f32);
    }

    double sep_x = p_pup_sep;
    double sep_y = p_pup_sep;
    if (p_pup_sep <= 0.0)
    {
        if (has_geom)
        {
            sep_x = 0.5 * (((double) geom.xc[2] + (double) geom.xc[3]) -
                           ((double) geom.xc[0] + (double) geom.xc[1])) /
                    (double) n_f;
            sep_y = 0.5 * (((double) geom.yc[1] + (double) geom.yc[3]) -
                           ((double) geom.yc[0] + (double) geom.yc[2])) /
                    (double) n_f;
            if (sep_x < 0.25 || sep_x > 0.75) sep_x = 0.50;
            if (sep_y < 0.25 || sep_y > 0.75) sep_y = 0.50;
        }
        else
        {
            sep_x = 0.50;
            sep_y = 0.50;
        }
    }

    /* 3. Allocate fine (n_wf_f = N/2) and coarse (n_wf_c = N/4) pupils, FFT plans & masks */
    int     n_wf_f    = n_f / 2;
    int     pad_f     = (n_f - n_wf_f) / 2;
    int     n_c       = n_f / 2;
    int     n_wf_c    = n_c / 2;
    int     pad_c     = (n_c - n_wf_c) / 2;
    size_t  n_c2      = (size_t) n_c * (size_t) n_c;
    double *pup_f     = (double *) calloc((size_t) n_wf_f * (size_t) n_wf_f, sizeof(double));
    double *pup_c     = (double *) calloc((size_t) n_wf_c * (size_t) n_wf_c, sizeof(double));
    double *mfoc_re_f = (double *) calloc(n_f2, sizeof(double));
    double *mfoc_im_f = (double *) calloc(n_f2, sizeof(double));
    double *pg_f      = (double *) calloc(n_f2, sizeof(double));
    double *i_inc_f   = (double *) calloc(n_f2, sizeof(double));
    double *I0_f_raw  = (double *) calloc(n_f2, sizeof(double));

    fftw_complex *fb_in  = (fftw_complex *) fftw_malloc(n_f2 * sizeof(fftw_complex));
    fftw_complex *fb_out = (fftw_complex *) fftw_malloc(n_f2 * sizeof(fftw_complex));
    fftw_complex *Ew0_f  = (fftw_complex *) fftw_malloc(n_f2 * sizeof(fftw_complex));
    fftw_plan     pf_fwd = fftw_plan_dft_2d(n_f, n_f, fb_in, fb_out, FFTW_FORWARD, FFTW_ESTIMATE);
    fftw_plan     pf_inv = fftw_plan_dft_2d(n_f, n_f, fb_out, Ew0_f, FFTW_BACKWARD, FFTW_ESTIMATE);

    int     pup_nx    = 0, pup_ny = 0, pup_nz = 0;
    double *pup_in    = load_array_f64(p_inpup, &pup_nx, &pup_ny, &pup_nz);
    int     has_inpup = (pup_in != NULL && pup_nx == pup_ny && pup_nx >= 8) ? 1 : 0;
    if (has_inpup)
    {
        bin_2d_exact(pup_in, pup_nx, pup_f, n_wf_f);
        if (has_coarse) bin_2d_exact(pup_in, pup_nx, pup_c, n_wf_c);
    }
    free(pup_in);

    /* When pup_sep <= 0, refine (sep_x, sep_y) to <0.05 px against wfsref via coarse-to-fine
     * coordinate search on the exact forward model (using flat-WF Gerchberg-Saxton pupil recovery
     * inside the objective whenever no external pupil camera image inpup is supplied). */
    if (p_pup_sep <= 0.0)
    {
        double best_c =
            has_inpup
                ? eval_flat_sep_corr(pup_f, n_wf_f, n_f, pad_f, sep_x, sep_y, p_fstop_frac, wr_full,
                                     mfoc_re_f, mfoc_im_f, fb_in, fb_out, Ew0_f, pf_fwd, pf_inv,
                                     I0_f_raw)
                : gs_reconstruct_pupil_from_wfsref(wr_full, n_f, n_wf_f, pad_f, sep_x, sep_y,
                                                   p_fstop_frac, 8, 0.30, pup_f, mfoc_re_f,
                                                   mfoc_im_f, fb_in, fb_out, Ew0_f, pf_fwd, pf_inv,
                                                   I0_f_raw);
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
                                ? eval_flat_sep_corr(pup_f, n_wf_f, n_f, pad_f, sx, sep_y,
                                                     p_fstop_frac, wr_full, mfoc_re_f, mfoc_im_f,
                                                     fb_in, fb_out, Ew0_f, pf_fwd, pf_inv, I0_f_raw)
                                : gs_reconstruct_pupil_from_wfsref(
                                      wr_full, n_f, n_wf_f, pad_f, sx, sep_y, p_fstop_frac, 8, 0.30,
                                      pup_f, mfoc_re_f, mfoc_im_f, fb_in, fb_out, Ew0_f, pf_fwd,
                                      pf_inv, I0_f_raw);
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
                                ? eval_flat_sep_corr(pup_f, n_wf_f, n_f, pad_f, sep_x, sy,
                                                     p_fstop_frac, wr_full, mfoc_re_f, mfoc_im_f,
                                                     fb_in, fb_out, Ew0_f, pf_fwd, pf_inv, I0_f_raw)
                                : gs_reconstruct_pupil_from_wfsref(
                                      wr_full, n_f, n_wf_f, pad_f, sep_x, sy, p_fstop_frac, 8, 0.30,
                                      pup_f, mfoc_re_f, mfoc_im_f, fb_in, fb_out, Ew0_f, pf_fwd,
                                      pf_inv, I0_f_raw);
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
        (void) gs_reconstruct_pupil_from_wfsref(wr_full, n_f, n_wf_f, pad_f, sep_x, sep_y,
                                                p_fstop_frac, 20, 0.32, pup_f, mfoc_re_f, mfoc_im_f,
                                                fb_in, fb_out, Ew0_f, pf_fwd, pf_inv, I0_f_raw);
        if (has_coarse)
        {
            bin_2d_exact(pup_f, n_wf_f, pup_c, n_wf_c);
        }
    }

    uint8_t *mask_f  = (uint8_t *) calloc((size_t) n_wf_f * (size_t) n_wf_f, sizeof(uint8_t));
    uint8_t *mask_c  = (uint8_t *) calloc((size_t) n_wf_c * (size_t) n_wf_c, sizeof(uint8_t));
    int      n_pup_f = 0;
    int      n_pup_c = 0;
    int      n_isl_f = build_pup_mask_generic(pup_f, n_wf_f, p_seg_islands, mask_f, &n_pup_f);
    if (has_coarse)
    {
        derive_coarse_mask_from_fine(pup_c, n_wf_c, mask_f, n_wf_f, p_seg_islands ? n_isl_f : 1,
                                     mask_c, &n_pup_c);
    }

    if (n_pup_f < 16)
    {
        fprintf(stderr, "[pyWFSfftcal] ERROR: too few active fine pupil pixels (%d)\n", n_pup_f);
        fftw_destroy_plan(pf_fwd); fftw_destroy_plan(pf_inv);
        fftw_free(fb_in); fftw_free(fb_out); fftw_free(Ew0_f);
        free(I0_f_raw); free(mfoc_re_f); free(mfoc_im_f); free(pg_f); free(i_inc_f);
        free(wr_full); free(cm_dm); free(pup_f); free(pup_c); free(mask_f); free(mask_c);
        DEBUG_TRACE_FEXIT();
        return RETURN_FAILURE;
    }

    /* 4. Fine & coarse subpixel pyramid focal masks, flat-field pg, and incoherent halo i_inc */
    build_pyramid_mask_2d(n_f, sep_x, sep_y, p_fstop_frac, mfoc_re_f, mfoc_im_f);

    memset(fb_in, 0, n_f2 * sizeof(fftw_complex));
    for (int y = 0; y < n_wf_f; y++)
    {
        for (int x = 0; x < n_wf_f; x++)
        {
            fb_in[(size_t) (pad_f + y) * (size_t) n_f + (size_t) (pad_f + x)][0] =
                pup_f[(size_t) y * (size_t) n_wf_f + (size_t) x];
        }
    }
    fftw_execute(pf_fwd);
    double inv_n2f = 1.0 / (double) n_f2;
    for (size_t i = 0; i < n_f2; i++)
    {
        double ar    = fb_out[i][0];
        double ai    = fb_out[i][1];
        double mr    = mfoc_re_f[i] * inv_n2f;
        double mi    = mfoc_im_f[i] * inv_n2f;
        fb_out[i][0] = ar * mr - ai * mi;
        fb_out[i][1] = ar * mi + ai * mr;
    }
    fftw_execute(pf_inv);

    double  sum_i0f  = 0.0;
    for (size_t i = 0; i < n_f2; i++)
    {
        I0_f_raw[i] = Ew0_f[i][0] * Ew0_f[i][0] + Ew0_f[i][1] * Ew0_f[i][1];
        sum_i0f += I0_f_raw[i];
    }
    double sum_pgf = 0.0;
    for (size_t i = 0; i < n_f2; i++)
    {
        double i0u = I0_f_raw[i] / (sum_i0f > 1e-18 ? sum_i0f : 1e-18);
        double r   = wr_full[i] / (i0u > 1e-7 ? i0u : 1e-7);
        if (r < 0.5) r = 0.5;
        if (r > 2.0) r = 2.0;
        pg_f[i] = r / (sum_i0f > 1e-18 ? sum_i0f : 1e-18);
        sum_pgf += pg_f[i] * I0_f_raw[i];
    }
    double *I0_f_cal = (double *) calloc(n_f2, sizeof(double));
    for (size_t i = 0; i < n_f2; i++)
    {
        pg_f[i] /= (sum_pgf > 1e-18 ? sum_pgf : 1e-18);
        I0_f_cal[i] = pg_f[i] * I0_f_raw[i];
    }
    double corr_flat_f = pearson_corr(I0_f_cal, wr_full, n_f2);

    /* Monte Carlo 4-fold symmetrized incoherent super-Nyquist halo template I_inc_f */
    uint64_t      rng_st  = 0x9E3779B97F4A7C15ULL ^ (uint64_t) n_f;
    uint32_t      n_inc   = (p_n_inc_samples > 0u) ? p_n_inc_samples : 64u;
    fftw_complex *Ew_tmp  = (fftw_complex *) fftw_malloc(n_f2 * sizeof(fftw_complex));
    fftw_plan     pf_inv2 = fftw_plan_dft_2d(n_f, n_f, fb_out, Ew_tmp, FFTW_BACKWARD, FFTW_ESTIMATE);
    for (uint32_t s = 0; s < n_inc; s++)
    {
        memset(fb_in, 0, n_f2 * sizeof(fftw_complex));
        for (int y = 0; y < n_wf_f; y++)
        {
            for (int x = 0; x < n_wf_f; x++)
            {
                double a = pup_f[(size_t) y * (size_t) n_wf_f + (size_t) x];
                if (a > 0.0)
                {
                    double ph    = rng_uniform_pm_pi(&rng_st);
                    size_t dst_i = (size_t) (pad_f + y) * (size_t) n_f + (size_t) (pad_f + x);
                    fb_in[dst_i][0] = a * cos(ph);
                    fb_in[dst_i][1] = a * sin(ph);
                }
            }
        }
        fftw_execute(pf_fwd);
        for (size_t i = 0; i < n_f2; i++)
        {
            double ar    = fb_out[i][0];
            double ai    = fb_out[i][1];
            double mr    = mfoc_re_f[i] * inv_n2f;
            double mi    = mfoc_im_f[i] * inv_n2f;
            fb_out[i][0] = ar * mr - ai * mi;
            fb_out[i][1] = ar * mi + ai * mr;
        }
        fftw_execute(pf_inv2);
        for (size_t i = 0; i < n_f2; i++)
        {
            i_inc_f[i] += pg_f[i] * (Ew_tmp[i][0] * Ew_tmp[i][0] + Ew_tmp[i][1] * Ew_tmp[i][1]);
        }
    }
    double *i_inc_sym = (double *) calloc(n_f2, sizeof(double));
    double  sum_inc   = 0.0;
    for (int y = 0; y < n_f; y++)
    {
        int yr = n_f - 1 - y;
        for (int x = 0; x < n_f; x++)
        {
            int    xr = n_f - 1 - x;
            double v  = 0.25 * (i_inc_f[(size_t) y * (size_t) n_f + (size_t) x] +
                                i_inc_f[(size_t) yr * (size_t) n_f + (size_t) x] +
                                i_inc_f[(size_t) y * (size_t) n_f + (size_t) xr] +
                                i_inc_f[(size_t) yr * (size_t) n_f + (size_t) xr]);
            i_inc_sym[(size_t) y * (size_t) n_f + (size_t) x] = v;
            sum_inc += v;
        }
    }
    for (size_t i = 0; i < n_f2; i++) i_inc_f[i] = i_inc_sym[i] / (sum_inc > 1e-18 ? sum_inc : 1e-18);
    free(i_inc_sym);

    /* Coarse 2x2 binned operator (when N % 4 == 0) */
    double *mfoc_re_c   = NULL;
    double *mfoc_im_c   = NULL;
    double *pg_c        = NULL;
    double *i_inc_c     = NULL;
    double  corr_flat_c = 0.0;
    if (has_coarse)
    {
        mfoc_re_c = (double *) calloc(n_c2, sizeof(double));
        mfoc_im_c = (double *) calloc(n_c2, sizeof(double));
        pg_c      = (double *) calloc(n_c2, sizeof(double));
        i_inc_c   = (double *) calloc(n_c2, sizeof(double));
        double *wr_c = (double *) calloc(n_c2, sizeof(double));
        build_pyramid_mask_2d(n_c, sep_x, sep_y, p_fstop_frac, mfoc_re_c, mfoc_im_c);
        double sum_wrc = 0.0, sum_incc = 0.0;
        for (int y = 0; y < n_c; y++)
        {
            for (int x = 0; x < n_c; x++)
            {
                size_t i00 = (size_t) (2 * y) * (size_t) n_f + (size_t) (2 * x);
                size_t i01 = i00 + 1u;
                size_t i10 = i00 + (size_t) n_f;
                size_t i11 = i10 + 1u;
                double vw  = wr_full[i00] + wr_full[i01] + wr_full[i10] + wr_full[i11];
                double vi  = i_inc_f[i00] + i_inc_f[i01] + i_inc_f[i10] + i_inc_f[i11];
                wr_c[(size_t) y * (size_t) n_c + (size_t) x]    = vw;
                i_inc_c[(size_t) y * (size_t) n_c + (size_t) x] = vi;
                sum_wrc += vw;
                sum_incc += vi;
            }
        }
        for (size_t i = 0; i < n_c2; i++)
        {
            wr_c[i] /= (sum_wrc > 1e-18 ? sum_wrc : 1e-18);
            i_inc_c[i] /= (sum_incc > 1e-18 ? sum_incc : 1e-18);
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
            double mr    = mfoc_re_c[i] * inv_n2c;
            double mi    = mfoc_im_c[i] * inv_n2c;
            cb_out[i][0] = ar * mr - ai * mi;
            cb_out[i][1] = ar * mi + ai * mr;
        }
        fftw_execute(pc_inv);
        double *I0_c_raw = (double *) calloc(n_c2, sizeof(double));
        double *I0_c_cal = (double *) calloc(n_c2, sizeof(double));
        double  sum_i0c  = 0.0, sum_pgc = 0.0;
        for (size_t i = 0; i < n_c2; i++)
        {
            I0_c_raw[i] = cb_in[i][0] * cb_in[i][0] + cb_in[i][1] * cb_in[i][1];
            sum_i0c += I0_c_raw[i];
        }
        for (size_t i = 0; i < n_c2; i++)
        {
            double i0u = I0_c_raw[i] / (sum_i0c > 1e-18 ? sum_i0c : 1e-18);
            double r   = wr_c[i] / (i0u > 1e-7 ? i0u : 1e-7);
            if (r < 0.5) r = 0.5;
            if (r > 2.0) r = 2.0;
            pg_c[i] = r / (sum_i0c > 1e-18 ? sum_i0c : 1e-18);
            sum_pgc += pg_c[i] * I0_c_raw[i];
        }
        for (size_t i = 0; i < n_c2; i++)
        {
            pg_c[i] /= (sum_pgc > 1e-18 ? sum_pgc : 1e-18);
            I0_c_cal[i] = pg_c[i] * I0_c_raw[i];
        }
        corr_flat_c = pearson_corr(I0_c_cal, wr_c, n_c2);
        fftw_destroy_plan(pc_fwd);
        fftw_destroy_plan(pc_inv);
        fftw_free(cb_in);
        fftw_free(cb_out);
        free(I0_c_raw);
        free(I0_c_cal);
        free(wr_c);
    }

    /* 5. Build DM-to-pupil phase basis B [n_mode x n_pup_f] (row-major: row m = mode m) */
    int n_act = dmx * dmy;
    if (p_plate_k2 > 0.0 || p_plate_k4 > 0.0)
    {
        /* cm_dm is already stored with n_act contiguous per mode -> column-major [n_act x n_mode] */
        if (apply_plate_compliance_in_place(cm_dm, dmx, dmy, n_mode, p_plate_k2, p_plate_k4) != 0)
        {
            fprintf(stderr, "[pyWFSfftcal] WARNING: plate compliance solve failed; using raw DM\n");
        }
    }

    int    *act_yx = (int *) malloc((size_t) n_pup_f * sizeof(int));
    double *w_p    = (double *) malloc((size_t) n_pup_f * sizeof(double));
    double  w_sum  = 0.0;
    int     ap     = 0;
    for (int i = 0; i < n_wf_f * n_wf_f; i++)
    {
        if (mask_f[i] & 1u)
        {
            act_yx[ap] = i;
            w_p[ap]    = pup_f[i] * pup_f[i];
            w_sum += w_p[ap];
            ap++;
        }
    }
    for (int i = 0; i < n_pup_f; i++) w_p[i] /= (w_sum > 1e-18 ? w_sum : 1e-18);

    /* Precompute 4x4 DM-to-pupil stencil (Catmull-Rom if p_if_coupling <= 0, else Gaussian) */
    int    *st_idx  = (int *) calloc((size_t) n_pup_f * 16u, sizeof(int));
    double *st_w    = (double *) calloc((size_t) n_pup_f * 16u, sizeof(double));
    int    *st_cnt  = (int *) calloc((size_t) n_pup_f, sizeof(int));
    double  span_x  = p_dm_diam * (double) n_wf_f;
    double  span_y  = p_dm_diam * (double) n_wf_f;
    double  ctr     = 0.5 * (double) (n_wf_f - 1);
    double  px_x    = span_x / (double) (dmx - 1);
    double  px_y    = span_y / (double) (dmy - 1);
    double  x0      = ctr - 0.5 * span_x;
    double  y0      = ctr - 0.5 * span_y;
    int     bicubic = (p_if_coupling <= 0.0) ? 1 : 0;
    double  ifc     = p_if_coupling;
    if (ifc < 0.005) ifc = 0.005;
    if (ifc > 0.45) ifc = 0.45;
    double g_alpha = -log(ifc);

    for (int p = 0; p < n_pup_f; p++)
    {
        int    jy  = act_yx[p] / n_wf_f;
        int    ix  = act_yx[p] % n_wf_f;
        double fy  = ((double) jy - y0) / px_y;
        double fx  = ((double) ix - x0) / px_x;
        int    ay0 = (int) floor(fy) - 1;
        int    ax0 = (int) floor(fx) - 1;
        if (bicubic)
        {
            double wy[4];
            double wx[4];
            for (int d = 0; d < 4; d++)
            {
                double ty = fabs(fy - (double) (ay0 + d));
                double tx = fabs(fx - (double) (ax0 + d));
                wy[d]     = (ty < 1.0)
                                ? (((1.5 * ty - 2.5) * ty) * ty + 1.0)
                                : ((ty < 2.0) ? ((((-0.5 * ty + 2.5) * ty) - 4.0) * ty + 2.0)
                                              : 0.0);
                wx[d]     = (tx < 1.0)
                                ? (((1.5 * tx - 2.5) * tx) * tx + 1.0)
                                : ((tx < 2.0) ? ((((-0.5 * tx + 2.5) * tx) - 4.0) * tx + 2.0)
                                              : 0.0);
            }
            int cnt = 0;
            for (int dy = 0; dy < 4; dy++)
            {
                int ay = ay0 + dy;
                if (ay < 0 || ay >= dmy) continue;
                for (int dx = 0; dx < 4; dx++)
                {
                    int ax = ax0 + dx;
                    if (ax < 0 || ax >= dmx) continue;
                    st_idx[p * 16 + cnt] = ay * dmx + ax;
                    st_w[p * 16 + cnt]   = wy[dy] * wx[dx];
                    cnt++;
                }
            }
            st_cnt[p] = cnt;
            continue;
        }
        double lsum = 0.0;
        for (int dy = 0; dy < 4; dy++)
        {
            double ry = fy - (double) (ay0 + dy);
            for (int dx = 0; dx < 4; dx++)
            {
                double rx = fx - (double) (ax0 + dx);
                lsum += exp(-g_alpha * (rx * rx + ry * ry));
            }
        }
        double inv_s = 1.0 / (lsum > 1e-18 ? lsum : 1.0);
        int    cnt   = 0;
        for (int dy = 0; dy < 4; dy++)
        {
            int ay = ay0 + dy;
            if (ay < 0 || ay >= dmy) continue;
            double ry = fy - (double) ay;
            for (int dx = 0; dx < 4; dx++)
            {
                int ax = ax0 + dx;
                if (ax < 0 || ax >= dmx) continue;
                double rx             = fx - (double) ax;
                st_idx[p * 16 + cnt]  = ay * dmx + ax;
                st_w[p * 16 + cnt]    = inv_s * exp(-g_alpha * (rx * rx + ry * ry));
                cnt++;
            }
        }
        st_cnt[p] = cnt;
    }

    /* Evaluate m2p = B_row [n_mode x n_pup_f] and remove weighted piston per mode */
    double  dm_scale = p_dm_sign * (4.0 * M_PI / (p_lambda_um > 1e-6 ? p_lambda_um : 1.0));
    double *B_row    = (double *) calloc((size_t) n_mode * (size_t) n_pup_f, sizeof(double));
    for (int m = 0; m < n_mode; m++)
    {
        const double *um   = cm_dm + (size_t) m * (size_t) n_act;
        double       *bm   = B_row + (size_t) m * (size_t) n_pup_f;
        double        mean = 0.0;
        for (int p = 0; p < n_pup_f; p++)
        {
            double acc = 0.0;
            int    cnt = st_cnt[p];
            for (int k = 0; k < cnt; k++)
            {
                acc += st_w[p * 16 + k] * um[st_idx[p * 16 + k]];
            }
            double val = dm_scale * acc;
            bm[p]      = val;
            mean += w_p[p] * val;
        }
        for (int p = 0; p < n_pup_f; p++)
        {
            bm[p] -= mean;
        }
    }

    /* 6. Solve weighted Tikhonov ridge projector P [n_mode x n_pup_f] (optional island nulling) */
    double *Bw = (double *) calloc((size_t) n_mode * (size_t) n_pup_f, sizeof(double));
    double *ws = (double *) malloc((size_t) n_pup_f * sizeof(double));
    for (int p = 0; p < n_pup_f; p++) ws[p] = sqrt(w_p[p]);
    for (int m = 0; m < n_mode; m++)
    {
        for (int p = 0; p < n_pup_f; p++)
        {
            Bw[(size_t) m * (size_t) n_pup_f + (size_t) p] =
                B_row[(size_t) m * (size_t) n_pup_f + (size_t) p] * ws[p];
        }
    }

    if (p_null_islands && p_seg_islands && n_isl_f > 1)
    {
        /* Orthonormalize weighted island indicators Q [n_isl_f x n_pup_f] via Gram-Schmidt */
        double *Q = (double *) calloc((size_t) n_isl_f * (size_t) n_pup_f, sizeof(double));
        for (int q = 0; q < n_isl_f; q++)
        {
            double *qq = Q + (size_t) q * (size_t) n_pup_f;
            double  n2 = 0.0;
            for (int p = 0; p < n_pup_f; p++)
            {
                int qi = (int) ((mask_f[act_yx[p]] >> 2) & 7u);
                if (qi == q + 1)
                {
                    qq[p] = ws[p];
                    n2 += ws[p] * ws[p];
                }
            }
            if (n2 > 1e-18)
            {
                double inv = 1.0 / sqrt(n2);
                for (int p = 0; p < n_pup_f; p++) qq[p] *= inv;
            }
        }
        /* Bw <- Bw - (Bw Q^T) Q */
        double *proj = (double *) calloc((size_t) n_mode * (size_t) n_isl_f, sizeof(double));
        cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasTrans, n_mode, n_isl_f, n_pup_f, 1.0, Bw,
                    n_pup_f, Q, n_pup_f, 0.0, proj, n_isl_f);
        cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, n_mode, n_pup_f, n_isl_f, -1.0,
                    proj, n_isl_f, Q, n_pup_f, 1.0, Bw, n_pup_f);
        free(Q);
        free(proj);
    }

    /* Gram = Bw @ Bw^T  [n_mode x n_mode] (row-major) */
    double *Gram = (double *) calloc((size_t) n_mode * (size_t) n_mode, sizeof(double));
    cblas_dsyrk(CblasRowMajor, CblasUpper, CblasNoTrans, n_mode, n_pup_f, 1.0, Bw, n_pup_f, 0.0,
                Gram, n_mode);
    double tr = 0.0;
    for (int m = 0; m < n_mode; m++)
    {
        tr += Gram[(size_t) m * (size_t) n_mode + (size_t) m];
    }
    double reg = p_proj_ridge * (tr / (double) n_mode);
    if (reg < 1e-14) reg = 1e-14;
    for (int m = 0; m < n_mode; m++)
    {
        Gram[(size_t) m * (size_t) n_mode + (size_t) m] += reg;
    }

    /* Solve Gram @ P_w = Bw via Cholesky (in-place in P_row) */
    double *P_row = (double *) malloc((size_t) n_mode * (size_t) n_pup_f * sizeof(double));
    memcpy(P_row, Bw, (size_t) n_mode * (size_t) n_pup_f * sizeof(double));
    lapack_int info = LAPACKE_dposv(LAPACK_ROW_MAJOR, 'U', (lapack_int) n_mode,
                                    (lapack_int) n_pup_f, Gram, (lapack_int) n_mode, P_row,
                                    (lapack_int) n_pup_f);
    free(Gram);
    free(Bw);
    if (info != 0)
    {
        fprintf(stderr, "[pyWFSfftcal] ERROR: Cholesky solve for p2m failed (info=%d)\n",
                (int) info);
        free(P_row); free(B_row); free(ws); free(w_p); free(act_yx);
        free(st_idx); free(st_w); free(st_cnt);
        free(wr_full); free(cm_dm); free(pup_f); free(pup_c); free(mask_f); free(mask_c);
        DEBUG_TRACE_FEXIT();
        return RETURN_FAILURE;
    }

    for (int m = 0; m < n_mode; m++)
    {
        double *pm   = P_row + (size_t) m * (size_t) n_pup_f;
        double  mean = 0.0;
        for (int p = 0; p < n_pup_f; p++)
        {
            pm[p] *= ws[p];
            mean += pm[p];
        }
        if (!(p_null_islands && p_seg_islands && n_isl_f > 1))
        {
            mean /= (double) n_pup_f;
            for (int p = 0; p < n_pup_f; p++) pm[p] -= mean;
        }
    }
    free(ws);
    free(w_p);

    /* 7. Optional empirical small-signal Jacobian gain calibration against incmwfs */
    double *gain_cal = (double *) malloc((size_t) n_mode * sizeof(double));
    for (int m = 0; m < n_mode; m++) gain_cal[m] = 1.0;

    if (p_gain_cal && p_incmwfs[0] != '\0')
    {
        int     cx = 0, cy = 0, cz = 0;
        double *cm_wfs = load_array_f64(p_incmwfs, &cx, &cy, &cz);
        int     wx = 0, wy = 0, wz = 0;
        double *wm = (p_inwfsmask[0] != '\0') ? load_array_f64(p_inwfsmask, &wx, &wy, &wz) : NULL;
        if (cm_wfs != NULL && cx == n_f && cy == n_f && cz >= n_mode)
        {
            double norm_wm = 0.0;
            for (size_t i = 0; i < n_f2; i++)
            {
                double mval = (wm != NULL && wx == n_f && wy == n_f) ? wm[i] : 1.0;
                norm_wm += I0_f_cal[i] * mval;
            }
            if (norm_wm < 1e-18) norm_wm = 1.0;

            int *sidx = (int *) malloc((size_t) n_mode * sizeof(int));
            int  ns   = 0;
            for (int m = 0; m < n_mode; m++)
            {
                if ((m < 64 && (m % 2 == 0)) || (m >= 64 && m < 256 && (m % 8 == 0)) ||
                    (m >= 256 && (m % 32 == 0)) || m == n_mode - 1)
                {
                    sidx[ns++] = m;
                }
            }
            double *gx = (double *) malloc((size_t) ns * sizeof(double));
            double *gr = (double *) malloc((size_t) ns * sizeof(double));
            int     ng = 0;

            for (int k = 0; k < ns; k++)
            {
                int           m  = sidx[k];
                const double *bm = B_row + (size_t) m * (size_t) n_pup_f;
                memset(fb_in, 0, n_f2 * sizeof(fftw_complex));
                for (int p = 0; p < n_pup_f; p++)
                {
                    int    y   = act_yx[p] / n_wf_f;
                    int    x   = act_yx[p] % n_wf_f;
                    size_t dst = (size_t) (pad_f + y) * (size_t) n_f + (size_t) (pad_f + x);
                    fb_in[dst][1] = pup_f[act_yx[p]] * bm[p]; /* i * pup * phi */
                }
                fftw_execute(pf_fwd);
                for (size_t i = 0; i < n_f2; i++)
                {
                    double ar    = fb_out[i][0];
                    double ai    = fb_out[i][1];
                    double mr    = mfoc_re_f[i] * inv_n2f;
                    double mi    = mfoc_im_f[i] * inv_n2f;
                    fb_out[i][0] = ar * mr - ai * mi;
                    fb_out[i][1] = ar * mi + ai * mr;
                }
                fftw_execute(pf_inv2);

                double sum_di = 0.0;
                for (size_t i = 0; i < n_f2; i++)
                {
                    double mval = (wm != NULL && wx == n_f && wy == n_f) ? wm[i] : 1.0;
                    double dI   = 2.0 * pg_f[i] *
                                (Ew0_f[i][0] * Ew_tmp[i][0] + Ew0_f[i][1] * Ew_tmp[i][1]) /
                                norm_wm;
                    I0_f_raw[i] = dI;
                    sum_di += dI * mval;
                }
                const double *cm_m = cm_wfs + (size_t) m * n_f2;
                double        dot = 0.0, na2 = 0.0, nb2 = 0.0;
                for (size_t i = 0; i < n_f2; i++)
                {
                    double mval = (wm != NULL && wx == n_f && wy == n_f) ? wm[i] : 1.0;
                    double a    = (I0_f_raw[i] - sum_di * (I0_f_cal[i] / norm_wm)) * mval;
                    double b    = cm_m[i] * mval;
                    dot += a * b;
                    na2 += a * a;
                    nb2 += b * b;
                }
                if (na2 > 1e-20 && nb2 > 1e-20)
                {
                    double corr = dot / sqrt(na2 * nb2);
                    double rm   = dot / nb2;
                    if (corr >= 0.80)
                    {
                        if (rm < 0.80) rm = 0.80;
                        if (rm > 1.35) rm = 1.35;
                        gx[ng] = (double) m;
                        gr[ng] = rm;
                        ng++;
                    }
                }
            }
            if (ng >= 4)
            {
                /* 5-point edge-clamped moving average then piecewise-linear interpolation */
                double *gsm = (double *) malloc((size_t) ng * sizeof(double));
                for (int k = 0; k < ng; k++)
                {
                    double s = 0.0;
                    for (int d = -2; d <= 2; d++)
                    {
                        int j = k + d;
                        if (j < 0) j = 0;
                        if (j >= ng) j = ng - 1;
                        s += gr[j];
                    }
                    gsm[k] = s * 0.2;
                }
                int seg = 0;
                for (int m = 0; m < n_mode; m++)
                {
                    double dm = (double) m;
                    double g  = 1.0;
                    if (dm <= gx[0])
                    {
                        g = gsm[0];
                    }
                    else if (dm >= gx[ng - 1])
                    {
                        g = gsm[ng - 1];
                    }
                    else
                    {
                        while (seg + 1 < ng && gx[seg + 1] < dm) seg++;
                        double t = (dm - gx[seg]) / (gx[seg + 1] - gx[seg]);
                        g        = (1.0 - t) * gsm[seg] + t * gsm[seg + 1];
                    }
                    if (g < 0.85) g = 0.85;
                    if (g > 1.25) g = 1.25;
                    gain_cal[m] = g;
                    for (int p = 0; p < n_pup_f; p++)
                    {
                        P_row[(size_t) m * (size_t) n_pup_f + (size_t) p] *= g;
                        B_row[(size_t) m * (size_t) n_pup_f + (size_t) p] /= g;
                    }
                }
                free(gsm);
            }
            free(sidx);
            free(gx);
            free(gr);
        }
        free(cm_wfs);
        free(wm);
    }

    double *gsort = (double *) malloc((size_t) n_mode * sizeof(double));
    memcpy(gsort, gain_cal, (size_t) n_mode * sizeof(double));
    qsort(gsort, (size_t) n_mode, sizeof(double), cmp_double);
    double g_min = gsort[0];
    double g_med = gsort[n_mode / 2];
    double g_max = gsort[n_mode - 1];
    free(gsort);
    free(gain_cal);

    /* 7b. Exact Null-Space Regularizer Calibration (R_null = N_perp L N_perp = B_null^T B_null)
     *     and unit-flux flat-reference Fisher sensitivity / exact modal noise covariance. */
    int     has_rnull     = 0;
    int     n_null        = 0;
    double  cond_h_dm     = 0.0;
    double  min_h_dm      = 0.0;
    double  rnull_err     = 0.0;
    double  rnull_nullity = 0.0;
    double *Q_dm          = NULL; /* [n_mode  x n_pup_f] orthonormal rows */
    double *B_null        = NULL; /* [n_null  x n_pup_f] exact PSD factor: B_null^T B_null = R_null */
    double *rnull_diag    = NULL; /* [n_pup_f] exact diag(R_null) */
    double *mode_fish_tbl = NULL; /* [2 x n_mode]: row0=diag(H_Q), row1=diag(H_Q^-1) */
    double *mode_nvar_m   = NULL; /* [n_mode]: exact unit-flux noise var of output DM modes */
    double *mode_fish_m       = NULL; /* [n_mode]: exact unit-flux Fisher diag in output DM basis */
    double *mode_fish_blk     = NULL; /* [n_fish_blk x n_fish_blk]: leading output-DM Fisher block */
    double *mode_cov_marg_blk = NULL; /* [n_fish_blk x n_fish_blk]: exact marginal (F^-1)_lo,lo */
    int     n_fish_blk        = 0;

    if (n_mode > 0 && n_mode < n_pup_f)
    {
        Q_dm = (double *) malloc((size_t) n_mode * (size_t) n_pup_f * sizeof(double));
        double *tau_lq = (double *) calloc((size_t) n_mode, sizeof(double));
        if (Q_dm != NULL && tau_lq != NULL)
        {
            memcpy(Q_dm, B_row, (size_t) n_mode * (size_t) n_pup_f * sizeof(double));
            lapack_int info_lq = LAPACKE_dgelqf(LAPACK_ROW_MAJOR, (lapack_int) n_mode,
                                                (lapack_int) n_pup_f, Q_dm, (lapack_int) n_pup_f,
                                                tau_lq);
            if (info_lq == 0)
            {
                info_lq = LAPACKE_dorglq(LAPACK_ROW_MAJOR, (lapack_int) n_mode,
                                         (lapack_int) n_pup_f, (lapack_int) n_mode, Q_dm,
                                         (lapack_int) n_pup_f, tau_lq);
            }
            free(tau_lq);

            if (info_lq == 0)
            {
                /* Build N_perp = I - Q_dm^T Q_dm [n_pup_f x n_pup_f] */
                size_t  np2_sz = (size_t) n_pup_f * (size_t) n_pup_f;
                double *Nperp  = (double *) calloc(np2_sz, sizeof(double));
                double *LNperp = (double *) calloc(np2_sz, sizeof(double));
                double *Rnull  = (double *) calloc(np2_sz, sizeof(double));
                int    *wf2p   = (int *) malloc((size_t) n_wf_f * (size_t) n_wf_f * sizeof(int));
                if (Nperp && LNperp && Rnull && wf2p)
                {
                    for (int i = 0; i < n_wf_f * n_wf_f; i++) wf2p[i] = -1;
                    for (int p = 0; p < n_pup_f; p++) wf2p[act_yx[p]] = p;

                    for (int p = 0; p < n_pup_f; p++)
                    {
                        Nperp[(size_t) p * (size_t) n_pup_f + (size_t) p] = 1.0;
                    }
                    cblas_dsyrk(CblasRowMajor, CblasUpper, CblasTrans, n_pup_f, n_mode, -1.0, Q_dm,
                                n_pup_f, 1.0, Nperp, n_pup_f);
                    for (int r = 0; r < n_pup_f; r++)
                    {
                        for (int c = 0; c < r; c++)
                        {
                            Nperp[(size_t) r * (size_t) n_pup_f + (size_t) c] =
                                Nperp[(size_t) c * (size_t) n_pup_f + (size_t) r];
                        }
                    }

                    /* Apply exact spider-island 4-neighbor graph Laplacian L to columns of N_perp:
                     * island ID is encoded identically to pywfs_fft_core.h as (mask_f >> 2) & 7 */
                    const int dy4[4] = { -1, 1, 0, 0 };
                    const int dx4[4] = { 0, 0, -1, 1 };
                    for (int p = 0; p < n_pup_f; p++)
                    {
                        int     yx = act_yx[p];
                        int     py = yx / n_wf_f;
                        int     px = yx % n_wf_f;
                        uint8_t qp = (uint8_t) ((mask_f[yx] >> 2) & 7u);
                        int     nb[4];
                        int     deg = 0;
                        for (int d = 0; d < 4; d++)
                        {
                            int ny = py + dy4[d];
                            int nx = px + dx4[d];
                            if (ny < 0 || ny >= n_wf_f || nx < 0 || nx >= n_wf_f) continue;
                            int nyx = ny * n_wf_f + nx;
                            int q   = wf2p[nyx];
                            if (q < 0) continue;
                            uint8_t qq = (uint8_t) ((mask_f[nyx] >> 2) & 7u);
                            if (qp == 0u || qq == 0u || qp == qq)
                            {
                                nb[deg++] = q;
                            }
                        }
                        double       *dst = LNperp + (size_t) p * (size_t) n_pup_f;
                        const double *src = Nperp + (size_t) p * (size_t) n_pup_f;
                        double        df  = (double) deg;
                        for (int c = 0; c < n_pup_f; c++)
                        {
                            double acc = df * src[c];
                            for (int k = 0; k < deg; k++)
                            {
                                acc -= Nperp[(size_t) nb[k] * (size_t) n_pup_f + (size_t) c];
                            }
                            dst[c] = acc;
                        }
                    }

                    /* R_null = N_perp * (L N_perp), exact symmetrization */
                    cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, n_pup_f, n_pup_f,
                                n_pup_f, 1.0, Nperp, n_pup_f, LNperp, n_pup_f, 0.0, Rnull, n_pup_f);
                    rnull_diag = (double *) calloc((size_t) n_pup_f, sizeof(double));
                    for (int r = 0; r < n_pup_f; r++)
                    {
                        rnull_diag[r] = Rnull[(size_t) r * (size_t) n_pup_f + (size_t) r];
                        if (rnull_diag[r] < 0.0) rnull_diag[r] = 0.0;
                        for (int c = r + 1; c < n_pup_f; c++)
                        {
                            double avg =
                                0.5 * (Rnull[(size_t) r * (size_t) n_pup_f + (size_t) c] +
                                       Rnull[(size_t) c * (size_t) n_pup_f + (size_t) r]);
                            Rnull[(size_t) r * (size_t) n_pup_f + (size_t) c] = avg;
                            Rnull[(size_t) c * (size_t) n_pup_f + (size_t) r] = avg;
                        }
                    }

                    /* Eigendecompose symmetric PSD R_null -> exact factor B_null = Sigma^{1/2} U^T */
                    double    *evals   = (double *) calloc((size_t) n_pup_f, sizeof(double));
                    lapack_int info_ev = LAPACKE_dsyevd(LAPACK_ROW_MAJOR, 'V', 'U',
                                                        (lapack_int) n_pup_f, Rnull,
                                                        (lapack_int) n_pup_f, evals);
                    if (info_ev == 0 && evals[n_pup_f - 1] > 1e-12)
                    {
                        double ev_thr = 1e-5 * evals[n_pup_f - 1];
                        int    k_cnt  = 0;
                        for (int i = n_pup_f - 1; i >= 0; i--)
                        {
                            if (evals[i] > ev_thr) k_cnt++;
                            else break;
                        }
                        if (k_cnt > 0)
                        {
                            B_null = (double *) calloc((size_t) k_cnt * (size_t) n_pup_f,
                                                       sizeof(double));
                            if (B_null != NULL)
                            {
                                /* Columns of Rnull are eigenvectors in ascending order; store
                                 * rows of B_null in descending eigenvalue order. */
                                for (int k = 0; k < k_cnt; k++)
                                {
                                    int     col = n_pup_f - 1 - k;
                                    double  sv  = sqrt(evals[col]);
                                    double *row = B_null + (size_t) k * (size_t) n_pup_f;
                                    for (int p = 0; p < n_pup_f; p++)
                                    {
                                        row[p] = sv * Rnull[(size_t) p * (size_t) n_pup_f + (size_t) col];
                                    }
                                }
                                /* Verify exact diagonal reconstruction and DM nullity ||B Q^T|| / ||B|| */
                                double max_derr = 0.0;
                                double b_frob2  = 0.0;
                                for (int p = 0; p < n_pup_f; p++)
                                {
                                    double acc = 0.0;
                                    for (int k = 0; k < k_cnt; k++)
                                    {
                                        double v = B_null[(size_t) k * (size_t) n_pup_f + (size_t) p];
                                        acc += v * v;
                                    }
                                    b_frob2 += acc;
                                    double d = fabs(acc - rnull_diag[p]);
                                    if (d > max_derr) max_derr = d;
                                }
                                double *BQt = (double *) calloc((size_t) k_cnt * (size_t) n_mode,
                                                                sizeof(double));
                                if (BQt != NULL)
                                {
                                    cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasTrans, k_cnt,
                                                n_mode, n_pup_f, 1.0, B_null, n_pup_f, Q_dm,
                                                n_pup_f, 0.0, BQt, n_mode);
                                    double bq2 = 0.0;
                                    for (size_t i = 0; i < (size_t) k_cnt * (size_t) n_mode; i++)
                                    {
                                        bq2 += BQt[i] * BQt[i];
                                    }
                                    rnull_nullity = sqrt(bq2 / (b_frob2 > 1e-18 ? b_frob2 : 1.0));
                                    free(BQt);
                                }
                                rnull_err = max_derr;
                                n_null    = k_cnt;
                                has_rnull = 1;
                            }
                        }
                    }
                    free(evals);
                }
                free(wf2p);
                free(Rnull);
                free(LNperp);
                free(Nperp);

                /* Exact unit-flux flat-reference Fisher matrix H_Q = J_Q J_Q^T in Q_dm basis */
                if (has_rnull)
                {
                    float *J_q = (float *) calloc((size_t) n_mode * n_f2, sizeof(float));
                    double *inv_sqI = (double *) malloc(n_f2 * sizeof(double));
                    if (J_q != NULL && inv_sqI != NULL)
                    {
                        for (size_t i = 0; i < n_f2; i++)
                        {
                            inv_sqI[i] = (I0_f_cal[i] > 1e-10) ? (1.0 / sqrt(I0_f_cal[i])) : 0.0;
                        }
                        for (int m = 0; m < n_mode; m++)
                        {
                            const double *qm = Q_dm + (size_t) m * (size_t) n_pup_f;
                            memset(fb_in, 0, n_f2 * sizeof(fftw_complex));
                            for (int p = 0; p < n_pup_f; p++)
                            {
                                int    y   = act_yx[p] / n_wf_f;
                                int    x   = act_yx[p] % n_wf_f;
                                size_t dst = (size_t) (pad_f + y) * (size_t) n_f + (size_t) (pad_f + x);
                                fb_in[dst][1] = pup_f[act_yx[p]] * qm[p]; /* i * A * q_m */
                            }
                            fftw_execute(pf_fwd);
                            for (size_t i = 0; i < n_f2; i++)
                            {
                                double ar    = fb_out[i][0];
                                double ai    = fb_out[i][1];
                                double mr    = mfoc_re_f[i] * inv_n2f;
                                double mi    = mfoc_im_f[i] * inv_n2f;
                                fb_out[i][0] = ar * mr - ai * mi;
                                fb_out[i][1] = ar * mi + ai * mr;
                            }
                            fftw_execute(pf_inv2);
                            float *jm = J_q + (size_t) m * n_f2;
                            for (size_t i = 0; i < n_f2; i++)
                            {
                                double dI = 2.0 * pg_f[i] *
                                            (Ew0_f[i][0] * Ew_tmp[i][0] +
                                             Ew0_f[i][1] * Ew_tmp[i][1]);
                                jm[i] = (float) (dI * inv_sqI[i]);
                            }
                        }
                        free(inv_sqI);

                        float *H_f32 = (float *) calloc((size_t) n_mode * (size_t) n_mode,
                                                        sizeof(float));
                        double *H_q  = (double *) calloc((size_t) n_mode * (size_t) n_mode,
                                                         sizeof(double));
                        mode_fish_tbl = (double *) calloc((size_t) 2 * (size_t) n_mode,
                                                          sizeof(double));
                        mode_nvar_m   = (double *) calloc((size_t) n_mode, sizeof(double));
                        if (H_f32 && H_q && mode_fish_tbl && mode_nvar_m)
                        {
                            cblas_ssyrk(CblasRowMajor, CblasUpper, CblasNoTrans, n_mode, (int) n_f2,
                                        1.0f, J_q, (int) n_f2, 0.0f, H_f32, n_mode);
                            double tr_h = 0.0;
                            double hmin_d = 1e30, hmax_d = 0.0;
                            for (int r = 0; r < n_mode; r++)
                            {
                                double diag = (double) H_f32[(size_t) r * (size_t) n_mode + (size_t) r];
                                mode_fish_tbl[r] = diag;
                                tr_h += diag;
                                if (diag < hmin_d) hmin_d = diag;
                                if (diag > hmax_d) hmax_d = diag;
                                for (int c = r; c < n_mode; c++)
                                {
                                    double v = (double) H_f32[(size_t) r * (size_t) n_mode + (size_t) c];
                                    H_q[(size_t) r * (size_t) n_mode + (size_t) c] = v;
                                    H_q[(size_t) c * (size_t) n_mode + (size_t) r] = v;
                                }
                            }
                            double h_reg = 1e-6 * (tr_h / (double) n_mode);
                            if (h_reg < 1e-12) h_reg = 1e-12;
                            for (int r = 0; r < n_mode; r++)
                            {
                                H_q[(size_t) r * (size_t) n_mode + (size_t) r] += h_reg;
                            }
                            free(H_f32);
                            H_f32 = NULL;

                            /* Cholesky factor H_q = U^T U -> exact diag(H_q^-1) and diag(A H_q^-1 A^T) */
                            lapack_int info_c = LAPACKE_dpotrf(LAPACK_ROW_MAJOR, 'U',
                                                               (lapack_int) n_mode, H_q,
                                                               (lapack_int) n_mode);
                            if (info_c == 0)
                            {
                                /* A = P_row @ Q_dm^T [n_mode x n_mode] -> solve X U = A (so X = A U^-1) */
                                double *A_pq = (double *) calloc((size_t) n_mode * (size_t) n_mode,
                                                                 sizeof(double));
                                if (A_pq != NULL)
                                {
                                    cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasTrans, n_mode,
                                                n_mode, n_pup_f, 1.0, P_row, n_pup_f, Q_dm,
                                                n_pup_f, 0.0, A_pq, n_mode);
                                    cblas_dtrsm(CblasRowMajor, CblasRight, CblasUpper, CblasNoTrans,
                                                CblasNonUnit, n_mode, n_mode, 1.0, H_q, n_mode,
                                                A_pq, n_mode);
                                    for (int m = 0; m < n_mode; m++)
                                    {
                                        const double *xr = A_pq + (size_t) m * (size_t) n_mode;
                                        double        s2 = 0.0;
                                        for (int k = 0; k < n_mode; k++) s2 += xr[k] * xr[k];
                                        mode_nvar_m[m] = s2;
                                    }
                                    /* Exact marginal covariance block (F_full^-1)_lo,lo = X_lo X_lo^T */
                                    if (p_fish_blk_nmode > 0u)
                                    {
                                        int nb = ((int) p_fish_blk_nmode < n_mode)
                                                     ? (int) p_fish_blk_nmode
                                                     : n_mode;
                                        mode_cov_marg_blk = (double *) calloc(
                                            (size_t) nb * (size_t) nb, sizeof(double));
                                        if (mode_cov_marg_blk != NULL)
                                        {
                                            cblas_dsyrk(CblasRowMajor, CblasUpper, CblasNoTrans, nb,
                                                        n_mode, 1.0, A_pq, n_mode, 0.0,
                                                        mode_cov_marg_blk, nb);
                                            for (int r = 0; r < nb; r++)
                                            {
                                                for (int c = r + 1; c < nb; c++)
                                                {
                                                    size_t i_rc = (size_t) r * (size_t) nb +
                                                                  (size_t) c;
                                                    size_t i_cr = (size_t) c * (size_t) nb +
                                                                  (size_t) r;
                                                    mode_cov_marg_blk[i_cr] =
                                                        mode_cov_marg_blk[i_rc];
                                                }
                                            }
                                            n_fish_blk = nb;
                                        }
                                    }
                                    free(A_pq);
                                }
                                /* Exact output-DM-mode Fisher F_c = L H_q L^T = (L U^T)(L U^T)^T
                                 * where L = B_row @ Q_dm^T [n_mode x n_mode] and H_q = U^T U. */
                                double *L_bq = (double *) calloc((size_t) n_mode * (size_t) n_mode,
                                                                 sizeof(double));
                                mode_fish_m  = (double *) calloc((size_t) n_mode, sizeof(double));
                                if (L_bq != NULL && mode_fish_m != NULL)
                                {
                                    cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasTrans, n_mode,
                                                n_mode, n_pup_f, 1.0, B_row, n_pup_f, Q_dm,
                                                n_pup_f, 0.0, L_bq, n_mode);
                                    cblas_dtrmm(CblasRowMajor, CblasRight, CblasUpper, CblasTrans,
                                                CblasNonUnit, n_mode, n_mode, 1.0, H_q, n_mode,
                                                L_bq, n_mode);
                                    for (int m = 0; m < n_mode; m++)
                                    {
                                        const double *zr = L_bq + (size_t) m * (size_t) n_mode;
                                        double        s2 = 0.0;
                                        for (int k = 0; k < n_mode; k++) s2 += zr[k] * zr[k];
                                        mode_fish_m[m] = s2;
                                    }
                                    if (p_fish_blk_nmode > 0u)
                                    {
                                        int nb = ((int) p_fish_blk_nmode < n_mode)
                                                     ? (int) p_fish_blk_nmode
                                                     : n_mode;
                                        mode_fish_blk = (double *) calloc((size_t) nb * (size_t) nb,
                                                                          sizeof(double));
                                        if (mode_fish_blk != NULL)
                                        {
                                            cblas_dsyrk(CblasRowMajor, CblasUpper, CblasNoTrans, nb,
                                                        n_mode, 1.0, L_bq, n_mode, 0.0,
                                                        mode_fish_blk, nb);
                                            for (int r = 0; r < nb; r++)
                                            {
                                                for (int c = r + 1; c < nb; c++)
                                                {
                                                    size_t i_rc = (size_t) r * (size_t) nb +
                                                                  (size_t) c;
                                                    size_t i_cr = (size_t) c * (size_t) nb +
                                                                  (size_t) r;
                                                    mode_fish_blk[i_cr] = mode_fish_blk[i_rc];
                                                }
                                            }
                                            n_fish_blk = nb;
                                        }
                                    }
                                }
                                free(L_bq);
                                /* Invert H_q in-place for exact diag(H_q^-1) -> mode_fish_tbl[n_mode..] */
                                if (LAPACKE_dpotri(LAPACK_ROW_MAJOR, 'U', (lapack_int) n_mode,
                                                   H_q, (lapack_int) n_mode) == 0)
                                {
                                    double vmax_inv = 0.0;
                                    for (int m = 0; m < n_mode; m++)
                                    {
                                        double vi = H_q[(size_t) m * (size_t) n_mode + (size_t) m];
                                        if (vi < 0.0) vi = 0.0;
                                        mode_fish_tbl[n_mode + m] = vi;
                                        if (vi > vmax_inv) vmax_inv = vi;
                                    }
                                    min_h_dm  = (vmax_inv > 1e-18) ? (1.0 / vmax_inv) : hmin_d;
                                    cond_h_dm = (min_h_dm > 1e-18) ? (hmax_d / min_h_dm) : 0.0;
                                }
                                else
                                {
                                    for (int m = 0; m < n_mode; m++)
                                    {
                                        double d = mode_fish_tbl[m];
                                        mode_fish_tbl[n_mode + m] = (d > 1e-12) ? (1.0 / d) : 0.0;
                                    }
                                    min_h_dm  = hmin_d;
                                    cond_h_dm = (hmin_d > 1e-18) ? (hmax_d / hmin_d) : 0.0;
                                }
                            }
                            else
                            {
                                for (int m = 0; m < n_mode; m++)
                                {
                                    double d = mode_fish_tbl[m];
                                    mode_fish_tbl[n_mode + m] = (d > 1e-12) ? (1.0 / d) : 0.0;
                                    mode_nvar_m[m]            = mode_fish_tbl[n_mode + m];
                                }
                                min_h_dm  = hmin_d;
                                cond_h_dm = (hmin_d > 1e-18) ? (hmax_d / hmin_d) : 0.0;
                            }
                        }
                        free(H_f32);
                        free(H_q);
                    }
                    else
                    {
                        free(inv_sqI);
                    }
                    free(J_q);
                }
            }
        }
        else
        {
            free(tau_lq);
        }
    }

    /* 8. Write generic FITS calibration bundle + cal_meta.json to p_outcaldir */
    if (mkdir_p(p_outcaldir) != 0)
    {
        fprintf(stderr, "[pyWFSfftcal] ERROR: cannot create outcaldir '%s'\n", p_outcaldir);
        DEBUG_TRACE_FEXIT();
        return RETURN_FAILURE;
    }

    char path[FUNCTION_PARAMETER_STRMAXLEN + 64];
    int  err = 0;
    snprintf(path, sizeof(path), "%s/pup_amp_f.fits", p_outcaldir);
    err |= save_fits_f32(path, pup_f, n_wf_f, n_wf_f);
    snprintf(path, sizeof(path), "%s/pup_mask_f.fits", p_outcaldir);
    err |= save_fits_u8(path, mask_f, n_wf_f, n_wf_f);
    snprintf(path, sizeof(path), "%s/mfoc_re_f.fits", p_outcaldir);
    err |= save_fits_f32(path, mfoc_re_f, n_f, n_f);
    snprintf(path, sizeof(path), "%s/mfoc_im_f.fits", p_outcaldir);
    err |= save_fits_f32(path, mfoc_im_f, n_f, n_f);
    snprintf(path, sizeof(path), "%s/pg_f.fits", p_outcaldir);
    err |= save_fits_f32(path, pg_f, n_f, n_f);
    snprintf(path, sizeof(path), "%s/i_inc_f.fits", p_outcaldir);
    err |= save_fits_f32(path, i_inc_f, n_f, n_f);

    if (has_coarse)
    {
        snprintf(path, sizeof(path), "%s/pup_amp_c.fits", p_outcaldir);
        err |= save_fits_f32(path, pup_c, n_wf_c, n_wf_c);
        snprintf(path, sizeof(path), "%s/pup_mask_c.fits", p_outcaldir);
        err |= save_fits_u8(path, mask_c, n_wf_c, n_wf_c);
        snprintf(path, sizeof(path), "%s/mfoc_re_c.fits", p_outcaldir);
        err |= save_fits_f32(path, mfoc_re_c, n_c, n_c);
        snprintf(path, sizeof(path), "%s/mfoc_im_c.fits", p_outcaldir);
        err |= save_fits_f32(path, mfoc_im_c, n_c, n_c);
        snprintf(path, sizeof(path), "%s/pg_c.fits", p_outcaldir);
        err |= save_fits_f32(path, pg_c, n_c, n_c);
        snprintf(path, sizeof(path), "%s/i_inc_c.fits", p_outcaldir);
        err |= save_fits_f32(path, i_inc_c, n_c, n_c);
    }

    snprintf(path, sizeof(path), "%s/p2m.fits", p_outcaldir);
    err |= save_fits_f32(path, P_row, n_pup_f, n_mode);
    snprintf(path, sizeof(path), "%s/m2p.fits", p_outcaldir);
    err |= save_fits_f32(path, B_row, n_pup_f, n_mode);

    if (has_rnull && B_null != NULL && Q_dm != NULL && rnull_diag != NULL)
    {
        snprintf(path, sizeof(path), "%s/b_null.fits", p_outcaldir);
        err |= save_fits_f32(path, B_null, n_pup_f, n_null);
        snprintf(path, sizeof(path), "%s/q_dm.fits", p_outcaldir);
        err |= save_fits_f32(path, Q_dm, n_pup_f, n_mode);
        snprintf(path, sizeof(path), "%s/rnull_diag.fits", p_outcaldir);
        err |= save_fits_f32(path, rnull_diag, n_pup_f, 1);
        if (mode_fish_tbl != NULL)
        {
            snprintf(path, sizeof(path), "%s/mode_fish.fits", p_outcaldir);
            err |= save_fits_f32(path, mode_fish_tbl, n_mode, 2);
        }
        if (mode_nvar_m != NULL)
        {
            snprintf(path, sizeof(path), "%s/mode_nvar.fits", p_outcaldir);
            err |= save_fits_f32(path, mode_nvar_m, n_mode, 1);
        }
        if (mode_fish_m != NULL)
        {
            snprintf(path, sizeof(path), "%s/mode_fish_m.fits", p_outcaldir);
            err |= save_fits_f32(path, mode_fish_m, n_mode, 1);
        }
        if (mode_fish_blk != NULL && n_fish_blk > 0)
        {
            snprintf(path, sizeof(path), "%s/mode_fish_blk.fits", p_outcaldir);
            err |= save_fits_f32(path, mode_fish_blk, n_fish_blk, n_fish_blk);
        }
        if (mode_cov_marg_blk != NULL && n_fish_blk > 0)
        {
            snprintf(path, sizeof(path), "%s/mode_cov_marg_blk.fits", p_outcaldir);
            err |= save_fits_f32(path, mode_cov_marg_blk, n_fish_blk, n_fish_blk);
        }
    }
    free(Q_dm);
    free(B_null);
    free(rnull_diag);
    free(mode_fish_tbl);
    free(mode_nvar_m);
    free(mode_fish_m);
    free(mode_fish_blk);
    free(mode_cov_marg_blk);

    /* Direct DM-to-mode ZPO projection cube dm2m [dmx x dmy x n_mode]:
     * dm2m[m, a] = sum_p P_row[m, p] * (dm_scale * st_w[p, a]), matching pyWFSfft exact response
     * to any DM ZPO channel (e.g. Stage-3 LLOWFS dm02disp04 -> aol2_dmzpo -> aol2_mzpo). */
    double *D_row = (double *) calloc((size_t) n_mode * (size_t) n_act, sizeof(double));
    if (D_row != NULL)
    {
        for (int m = 0; m < n_mode; m++)
        {
            const double *pm = P_row + (size_t) m * (size_t) n_pup_f;
            double       *dm = D_row + (size_t) m * (size_t) n_act;
            for (int p = 0; p < n_pup_f; p++)
            {
                double w_mp = pm[p] * dm_scale;
                int    cnt  = st_cnt[p];
                for (int k = 0; k < cnt; k++)
                {
                    dm[st_idx[p * 16 + k]] += w_mp * st_w[p * 16 + k];
                }
            }
        }
        snprintf(path, sizeof(path), "%s/dm2m.fits", p_outcaldir);
        err |= save_fits_f32_3d(path, D_row, dmx, dmy, n_mode);
        free(D_row);
    }
    free(st_idx);
    free(st_w);
    free(st_cnt);

    clock_gettime(CLOCK_MONOTONIC, &ts1);
    double dt_s = (double) (ts1.tv_sec - ts0.tv_sec) + 1e-9 * (double) (ts1.tv_nsec - ts0.tv_nsec);

    snprintf(path, sizeof(path), "%s/cal_meta.json", p_outcaldir);
    FILE *fp = fopen(path, "w");
    if (fp != NULL)
    {
        fprintf(fp,
                "{\n"
                "  \"unit\": \"cacao-fpsexec-pywfsfftcal\",\n"
                "  \"n_fft_f\": %d,\n"
                "  \"n_wf_f\": %d,\n"
                "  \"n_pup_f\": %d,\n"
                "  \"n_fft_c\": %d,\n"
                "  \"n_wf_c\": %d,\n"
                "  \"n_pup_c\": %d,\n"
                "  \"n_mode\": %d,\n"
                "  \"n_islands\": %d,\n"
                "  \"lambda_um\": %.6f,\n"
                "  \"dmx\": %d,\n"
                "  \"dmy\": %d,\n"
                "  \"dm_diam\": %.7f,\n"
                "  \"if_coupling\": %.5f,\n"
                "  \"plate_k2\": %.6f,\n"
                "  \"plate_k4\": %.6f,\n"
                "  \"pup_sep_x\": %.6f,\n"
                "  \"pup_sep_y\": %.6f,\n"
                "  \"fstop_frac\": %.5f,\n"
                "  \"corr_flat_f\": %.6f,\n"
                "  \"corr_flat_c\": %.6f,\n"
                "  \"gain_cal_min\": %.4f,\n"
                "  \"gain_cal_med\": %.4f,\n"
                "  \"gain_cal_max\": %.4f,\n"
                "  \"null_islands\": %d,\n"
                "  \"has_rnull\": %d,\n"
                "  \"n_null\": %d,\n"
                "  \"rnull_err\": %.3e,\n"
                "  \"rnull_nullity\": %.3e,\n"
                "  \"cond_h_dm\": %.3e,\n"
                "  \"min_h_dm\": %.3e,\n"
                "  \"n_fish_blk\": %d,\n"
                "  \"calib_sec\": %.3f\n"
                "}\n",
                n_f, n_wf_f, n_pup_f, n_c, n_wf_c, n_pup_c, n_mode, n_isl_f, p_lambda_um, dmx, dmy,
                p_dm_diam, p_if_coupling, p_plate_k2, p_plate_k4, sep_x, sep_y, p_fstop_frac,
                corr_flat_f, corr_flat_c, g_min, g_med, g_max, p_null_islands ? n_isl_f : 0,
                has_rnull, n_null, rnull_err, rnull_nullity, cond_h_dm, min_h_dm, n_fish_blk, dt_s);
        fclose(fp);
    }

    o_n_fft_f     = (uint32_t) n_f;
    o_n_pup_f     = (uint32_t) n_pup_f;
    o_n_pup_c     = (uint32_t) n_pup_c;
    o_n_mode      = (uint32_t) n_mode;
    o_n_islands   = (uint32_t) n_isl_f;
    o_pup_sep_x   = (float) sep_x;
    o_pup_sep_y   = (float) sep_y;
    o_flat_corr_f = (float) corr_flat_f;
    o_flat_corr_c = (float) corr_flat_c;
    o_gain_min    = (float) g_min;
    o_gain_med    = (float) g_med;
    o_gain_max    = (float) g_max;
    o_cal_sec     = (float) dt_s;

    if (dcfpsptr != NULL)
    {
        fpsresync_modvar_to_fps(dcfpsptr, dcfpsbindings, dcfpsnbindings);
    }

    printf("[pyWFSfftcal] Calibrated in %.2fs: N=%d/%d, n_pup=%d, islands=%d, M=%d, "
           "rnull=%d(K=%d,derr=%.1e,null=%.1e), sep=(%.4f,%.4f), flat_corr=%.5f, "
           "g_cal=%.3f..%.3f -> %s\n",
           dt_s, n_f, n_c, n_pup_f, n_isl_f, n_mode, has_rnull, n_null, rnull_err, rnull_nullity,
           sep_x, sep_y, corr_flat_f, g_min, g_max, p_outcaldir);

    fftw_destroy_plan(pf_fwd);
    fftw_destroy_plan(pf_inv);
    fftw_destroy_plan(pf_inv2);
    fftw_free(fb_in);
    fftw_free(fb_out);
    fftw_free(Ew0_f);
    fftw_free(Ew_tmp);
    free(I0_f_raw);
    free(I0_f_cal);
    free(mfoc_re_f);
    free(mfoc_im_f);
    free(pg_f);
    free(i_inc_f);
    free(mfoc_re_c);
    free(mfoc_im_c);
    free(pg_c);
    free(i_inc_c);
    free(P_row);
    free(B_row);
    free(act_yx);
    free(wr_full);
    free(cm_dm);
    free(pup_f);
    free(pup_c);
    free(mask_f);
    free(mask_c);

    DEBUG_TRACE_FEXIT();
    return (err == 0) ? RETURN_SUCCESS : RETURN_FAILURE;
}

const MILK_RUNNABLE runnable_pyramidWFStools_pyWFSfftcal = {
    .kind = MILK_RUNNABLE_FPS,
    .app  = { .fps_name         = "pyWFSfftcal",
              .cmdkey           = "pyWFSfftcal",
              .description      = "Generic Cal-FFT-GN Pyramid WFS calibration processor",
              .description_long = "Instrument-independent C11/LAPACKE/FFTW3 calibration compute "
                                  "unit for Cal-FFT-GN (`cacao-fpsexec-pywfsfft`). Builds fine and "
                                  "coarse subpixel pyramid masks, flat-field pixel gains, "
                                  "super-Nyquist incoherent halo templates, BFS-segmented pupil "
                                  "island masks, and exact phase-to-mode projectors (`p2m`/`m2p`) "
                                  "from standard CACAO WFS/DM calibration files or SHM streams." },
    .srcfile = __FILE__,
    MILK_PARAMS_REF(pyWFSfftcal),
    .compute = pyWFSfftcal_compute,
};
EXPORT_FPSEXEC(cacao, "pywfsfftcal", runnable_pyramidWFStools_pyWFSfftcal);
