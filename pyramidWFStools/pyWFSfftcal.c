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
 * Modular implementation files:
 *   - pywfs_fftcal_io.c     : FITS & MILK SHM array loaders and FITS output writers
 *   - pywfs_fftcal_optics.c : pyramid masks, GS pupil recovery, BFS islands & fine/coarse ops
 *   - pywfs_fftcal_dm.c     : plate compliance, DM stencil, m2p/p2m projector, gain cal & dm2m
 *   - pywfs_fftcal_rnull.c  : null-space spectral regularizer (R_null) & flat-WF Fisher matrix
 */

#include <fftw3.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "milk_runnable.h"
#include "COREMOD_memory/COREMOD_memory.h"
#include "fps_cli_sync.h"
#include "processinfo.h"

#include "pyramidWFStools.h"
#include "pyrwfs_tlm_core.h"
#include "pywfs_fftcal_internal.h"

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

static double   p_lambda_um      = 1.00;
static double   p_pup_sep        = 0.0; /* <=0: auto-detect from nomgeom or wfsref */
static double   p_fstop_frac     = 0.50; /* full detector Nyquist unless physical stop is tighter */
static double   p_dm_diam        = 0.95;
static double   p_if_coupling    = 0.15;
static double   p_plate_k2       = 0.0;
static double   p_plate_k4       = 0.0;
static double   p_dm_sign        = -1.0; /* -1 reflective (-4pi/lam), +1 inverted */
static double   p_proj_ridge     = 1e-4;
static int64_t  p_seg_islands    = 1;
static int64_t  p_gain_cal       = 1;
static int64_t  p_null_islands   = 0;
static int64_t  p_osamp          = 0; /* 0=auto (2 if inpup>=n_cam & n_cam<=128 else 1), 1, 2 */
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
      "regularization damping fraction for phase-to-mode projector p2m")                         \
    X(".seg_islands", &p_seg_islands, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,  \
      "segment disconnected spider islands in pup_mask bits 2..4 (up to 7 islands)")             \
    X(".gain_cal", &p_gain_cal, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,        \
      "empirical small-signal Jacobian gain calibration against incmwfs")                        \
    X(".null_islands", &p_null_islands, FPTYPE_ONOFF, 0,                                         \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                   \
      "oblique island-piston nulling in p2m (only when DM modes do not null petals)")            \
    X(".osamp", &p_osamp, FPTYPE_INT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,              \
      "optical grid oversampling: 0=auto (2 if inpup>=n_cam & n_cam<=128 else 1), 1=1x, 2=2x")   \
    X(".n_inc_samples", &p_n_inc_samples, FPTYPE_UINT32, 0,                                      \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                   \
      "Monte Carlo random-phase samples for incoherent halo template i_inc")                     \
    X(".sens_blk_nmode", &p_fish_blk_nmode, FPTYPE_UINT32, 0,                                    \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                   \
      "leading DM modes saved in flat-WF modal sensitivity block mode_fish_blk.fits (0=off)")    \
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
 * 2.  WORKSPACE & BUNDLE I/O HELPERS
 * ============================================================= */

static void fft_ws_init(pywfs_cal_fft_t *fws, int n_cam, int osamp)
{
    memset(fws, 0, sizeof(*fws));
    int n_f        = osamp * n_cam;
    fws->n_f       = n_f;
    fws->n_cam     = n_cam;
    fws->osamp     = osamp;
    fws->n_wf_f    = n_f / 2;
    fws->pad_f     = (n_f - fws->n_wf_f) / 2;
    fws->n_f2      = (size_t) n_f * (size_t) n_f;
    fws->n_cam2    = (size_t) n_cam * (size_t) n_cam;
    fws->inv_n2f   = 1.0 / (double) fws->n_f2;
    fws->mfoc_re_f = (double *) calloc(fws->n_f2, sizeof(double));
    fws->mfoc_im_f = (double *) calloc(fws->n_f2, sizeof(double));
    fws->pg_f      = (double *) calloc(fws->n_cam2, sizeof(double));
    fws->i_bg_f    = (double *) calloc(fws->n_cam2, sizeof(double));
    fws->i_inc_f   = (double *) calloc(fws->n_cam2, sizeof(double));
    fws->I0_f_raw  = (double *) calloc(fws->n_cam2, sizeof(double));
    fws->I0_f_cal  = (double *) calloc(fws->n_cam2, sizeof(double));
    fws->fb_in     = (fftw_complex *) fftw_malloc(fws->n_f2 * sizeof(fftw_complex));
    fws->fb_out    = (fftw_complex *) fftw_malloc(fws->n_f2 * sizeof(fftw_complex));
    fws->Ew0_f     = (fftw_complex *) fftw_malloc(fws->n_f2 * sizeof(fftw_complex));
    fws->Ew_tmp    = (fftw_complex *) fftw_malloc(fws->n_f2 * sizeof(fftw_complex));
    fws->pf_fwd    = fftw_plan_dft_2d(n_f, n_f, fws->fb_in, fws->fb_out, FFTW_FORWARD, FFTW_ESTIMATE);
    fws->pf_inv    = fftw_plan_dft_2d(n_f, n_f, fws->fb_out, fws->Ew0_f, FFTW_BACKWARD, FFTW_ESTIMATE);
    fws->pf_inv2   = fftw_plan_dft_2d(n_f, n_f, fws->fb_out, fws->Ew_tmp, FFTW_BACKWARD, FFTW_ESTIMATE);
}

static void fft_ws_free(pywfs_cal_fft_t *fws)
{
    if (fws->pf_fwd) fftw_destroy_plan(fws->pf_fwd);
    if (fws->pf_inv) fftw_destroy_plan(fws->pf_inv);
    if (fws->pf_inv2) fftw_destroy_plan(fws->pf_inv2);
    fftw_free(fws->fb_in);
    fftw_free(fws->fb_out);
    fftw_free(fws->Ew0_f);
    fftw_free(fws->Ew_tmp);
    free(fws->I0_f_raw);
    free(fws->I0_f_cal);
    free(fws->mfoc_re_f);
    free(fws->mfoc_im_f);
    free(fws->pg_f);
    free(fws->i_bg_f);
    free(fws->i_inc_f);
    memset(fws, 0, sizeof(*fws));
}

static void coarse_ws_free(pywfs_cal_coarse_t *cws)
{
    free(cws->mfoc_re_c);
    free(cws->mfoc_im_c);
    free(cws->pg_c);
    free(cws->i_bg_c);
    free(cws->i_inc_c);
    memset(cws, 0, sizeof(*cws));
}

static void resolve_initial_sep(const double *wr_full,
                                int           n_f,
                                size_t        n_f2,
                                double       *sep_x_out,
                                double       *sep_y_out)
{
    pyrwfs_pupgeom_t geom;
    memset(&geom, 0, sizeof(geom));
    int has_geom = 0;

    if (p_innomgeom[0] != '\0')
    {
        int     gx = 0, gy = 0, gz = 0;
        double *gm = pywfs_cal_load_array_f64(p_innomgeom, &gx, &gy, &gz);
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
    *sep_x_out = sep_x;
    *sep_y_out = sep_y;
}

static int write_cal_fits_bundle(const char                  *outcaldir,
                                 const pywfs_cal_fft_t       *fws,
                                 const pywfs_cal_coarse_t    *cws,
                                 const double                *pup_f,
                                 const uint8_t               *mask_f,
                                 const double                *pup_c,
                                 const uint8_t               *mask_c,
                                 const double                *P_row,
                                 const double                *B_row,
                                 int                          n_pup_f,
                                 int                          n_mode,
                                 const pywfs_cal_rnull_out_t *rn)
{
    char path[FUNCTION_PARAMETER_STRMAXLEN + 64];
    int  err = 0;

    snprintf(path, sizeof(path), "%s/pup_amp_f.fits", outcaldir);
    err |= pywfs_cal_save_fits_f32(path, pup_f, fws->n_wf_f, fws->n_wf_f);
    snprintf(path, sizeof(path), "%s/pup_mask_f.fits", outcaldir);
    err |= pywfs_cal_save_fits_u8(path, mask_f, fws->n_wf_f, fws->n_wf_f);
    snprintf(path, sizeof(path), "%s/mfoc_re_f.fits", outcaldir);
    err |= pywfs_cal_save_fits_f32(path, fws->mfoc_re_f, fws->n_f, fws->n_f);
    snprintf(path, sizeof(path), "%s/mfoc_im_f.fits", outcaldir);
    err |= pywfs_cal_save_fits_f32(path, fws->mfoc_im_f, fws->n_f, fws->n_f);
    snprintf(path, sizeof(path), "%s/pg_f.fits", outcaldir);
    err |= pywfs_cal_save_fits_f32(path, fws->pg_f, fws->n_cam, fws->n_cam);
    snprintf(path, sizeof(path), "%s/i_bg_f.fits", outcaldir);
    err |= pywfs_cal_save_fits_f32(path, fws->i_bg_f, fws->n_cam, fws->n_cam);
    snprintf(path, sizeof(path), "%s/i_inc_f.fits", outcaldir);
    err |= pywfs_cal_save_fits_f32(path, fws->i_inc_f, fws->n_cam, fws->n_cam);

    if (cws->has_coarse)
    {
        snprintf(path, sizeof(path), "%s/pup_amp_c.fits", outcaldir);
        err |= pywfs_cal_save_fits_f32(path, pup_c, cws->n_wf_c, cws->n_wf_c);
        snprintf(path, sizeof(path), "%s/pup_mask_c.fits", outcaldir);
        err |= pywfs_cal_save_fits_u8(path, mask_c, cws->n_wf_c, cws->n_wf_c);
        snprintf(path, sizeof(path), "%s/mfoc_re_c.fits", outcaldir);
        err |= pywfs_cal_save_fits_f32(path, cws->mfoc_re_c, cws->n_c, cws->n_c);
        snprintf(path, sizeof(path), "%s/mfoc_im_c.fits", outcaldir);
        err |= pywfs_cal_save_fits_f32(path, cws->mfoc_im_c, cws->n_c, cws->n_c);
        snprintf(path, sizeof(path), "%s/pg_c.fits", outcaldir);
        err |= pywfs_cal_save_fits_f32(path, cws->pg_c, cws->n_c, cws->n_c);
        snprintf(path, sizeof(path), "%s/i_bg_c.fits", outcaldir);
        err |= pywfs_cal_save_fits_f32(path, cws->i_bg_c, cws->n_c, cws->n_c);
        snprintf(path, sizeof(path), "%s/i_inc_c.fits", outcaldir);
        err |= pywfs_cal_save_fits_f32(path, cws->i_inc_c, cws->n_c, cws->n_c);
    }

    snprintf(path, sizeof(path), "%s/p2m.fits", outcaldir);
    err |= pywfs_cal_save_fits_f32(path, P_row, n_pup_f, n_mode);
    snprintf(path, sizeof(path), "%s/m2p.fits", outcaldir);
    err |= pywfs_cal_save_fits_f32(path, B_row, n_pup_f, n_mode);

    if (rn->has_rnull && rn->Q_dm != NULL && rn->rnull_diag != NULL)
    {
        snprintf(path, sizeof(path), "%s/b_null.fits", outcaldir);
        if (rn->B_null != NULL && rn->n_null > 0)
        {
            err |= pywfs_cal_save_fits_f32(path, rn->B_null, n_pup_f, rn->n_null);
        }
        else
        {
            (void) unlink(path); /* remove any stale b_null.fits when using Q-factorized R_null */
        }
        snprintf(path, sizeof(path), "%s/q_dm.fits", outcaldir);
        err |= pywfs_cal_save_fits_f32(path, rn->Q_dm, n_pup_f, n_mode);
        snprintf(path, sizeof(path), "%s/rnull_diag.fits", outcaldir);
        err |= pywfs_cal_save_fits_f32(path, rn->rnull_diag, n_pup_f, 1);
        if (rn->mode_fish_tbl != NULL)
        {
            snprintf(path, sizeof(path), "%s/mode_fish.fits", outcaldir);
            err |= pywfs_cal_save_fits_f32(path, rn->mode_fish_tbl, n_mode, 2);
        }
        if (rn->mode_nvar_m != NULL)
        {
            snprintf(path, sizeof(path), "%s/mode_nvar.fits", outcaldir);
            err |= pywfs_cal_save_fits_f32(path, rn->mode_nvar_m, n_mode, 1);
        }
        if (rn->mode_fish_m != NULL)
        {
            snprintf(path, sizeof(path), "%s/mode_fish_m.fits", outcaldir);
            err |= pywfs_cal_save_fits_f32(path, rn->mode_fish_m, n_mode, 1);
        }
        if (rn->mode_fish_blk != NULL && rn->n_fish_blk > 0)
        {
            snprintf(path, sizeof(path), "%s/mode_fish_blk.fits", outcaldir);
            err |= pywfs_cal_save_fits_f32(path, rn->mode_fish_blk, rn->n_fish_blk, rn->n_fish_blk);
        }
        if (rn->mode_cov_marg_blk != NULL && rn->n_fish_blk > 0)
        {
            snprintf(path, sizeof(path), "%s/mode_cov_marg_blk.fits", outcaldir);
            err |= pywfs_cal_save_fits_f32(path, rn->mode_cov_marg_blk, rn->n_fish_blk,
                                           rn->n_fish_blk);
        }
    }
    return err;
}

/* ================================================================
 * 3.  MAIN FPS COMPUTE FUNCTION
 * ============================================================= */

static MILK_HOT errno_t pyWFSfftcal_compute(const MILK_RUNNABLE *self)
{
    DEBUG_TRACE_FSTART();
    (void) self;

    struct timespec ts0, ts1;
    clock_gettime(CLOCK_MONOTONIC, &ts0);

    /* 1. Load required flat-WF reference wfsref [N_cam x N_cam] and DM modes [dmx x dmy x M] */
    int     n_cam = 0, ny_f = 0, nz_f = 0;
    double *wr_full = pywfs_cal_load_array_f64(p_inwfsref, &n_cam, &ny_f, &nz_f);
    if (wr_full == NULL || n_cam < 16 || n_cam != ny_f || (n_cam % 2) != 0)
    {
        fprintf(stderr, "[pyWFSfftcal] ERROR: invalid inwfsref '%s' (%dx%d; need even square N>=16)\n",
                p_inwfsref, n_cam, ny_f);
        free(wr_full);
        DEBUG_TRACE_FEXIT();
        return RETURN_FAILURE;
    }

    int     dmx = 0, dmy = 0, n_mode = 0;
    double *cm_dm = pywfs_cal_load_array_f64(p_indmmodes, &dmx, &dmy, &n_mode);
    if (cm_dm == NULL || dmx < 2 || dmy < 2 || n_mode < 1)
    {
        fprintf(stderr, "[pyWFSfftcal] ERROR: invalid indmmodes '%s' (%dx%dx%d)\n", p_indmmodes,
                dmx, dmy, n_mode);
        free(wr_full);
        free(cm_dm);
        DEBUG_TRACE_FEXIT();
        return RETURN_FAILURE;
    }

    size_t n_cam2 = (size_t) n_cam * (size_t) n_cam;
    double wr_sm  = 0.0;
    for (size_t i = 0; i < n_cam2; i++)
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
    for (size_t i = 0; i < n_cam2; i++) wr_full[i] /= wr_sm;

    /* Load optional entrance pupil before choosing optical oversampling factor osamp */
    int     pup_nx    = 0, pup_ny = 0, pup_nz = 0;
    double *pup_in    = pywfs_cal_load_array_f64(p_inpup, &pup_nx, &pup_ny, &pup_nz);
    int     has_inpup = (pup_in != NULL && pup_nx == pup_ny && pup_nx >= 8) ? 1 : 0;
    int     osamp     = (p_osamp == 2)
                            ? 2
                            : ((p_osamp == 1)
                                   ? 1
                                   : ((has_inpup && pup_nx >= n_cam && n_cam <= 128) ? 2 : 1));
    int     n_f       = osamp * n_cam;
    int     has_coarse = (osamp == 2) ? 1 : (((n_cam % 4) == 0 && n_cam >= 32) ? 1 : 0);

    /* 2. Resolve 4-pupil geometry & separation (explicit, from nomgeom, or auto-detected) */
    double sep_x = 0.0, sep_y = 0.0;
    resolve_initial_sep(wr_full, n_cam, n_cam2, &sep_x, &sep_y);

    /* 3. Allocate fine (n_wf_f = n_f/2) and coarse (n_wf_c = n_f/4) pupils, FFT plans & masks */
    pywfs_cal_fft_t fws;
    fft_ws_init(&fws, n_cam, osamp);

    pywfs_cal_coarse_t cws;
    memset(&cws, 0, sizeof(cws));
    cws.has_coarse = has_coarse;
    cws.n_c        = n_f / 2;
    cws.n_wf_c     = cws.n_c / 2;
    cws.pad_c      = (cws.n_c - cws.n_wf_c) / 2;

    const int n_wf_f = fws.n_wf_f;
    const int n_wf_c = cws.n_wf_c;
    double   *pup_f  = (double *) calloc((size_t) n_wf_f * (size_t) n_wf_f, sizeof(double));
    double   *pup_c  = (double *) calloc((size_t) n_wf_c * (size_t) n_wf_c, sizeof(double));

    if (has_inpup)
    {
        pywfs_cal_bin_2d_exact(pup_in, pup_nx, pup_f, n_wf_f);
        if (has_coarse) pywfs_cal_bin_2d_exact(pup_in, pup_nx, pup_c, n_wf_c);
    }
    free(pup_in);

    pywfs_cal_refine_sep_and_pupil(&fws, wr_full, has_inpup, has_coarse, p_pup_sep, p_fstop_frac,
                                   &sep_x, &sep_y, pup_f, pup_c, n_wf_c);

    uint8_t *mask_f      = (uint8_t *) calloc((size_t) n_wf_f * (size_t) n_wf_f, sizeof(uint8_t));
    uint8_t *mask_c      = (uint8_t *) calloc((size_t) n_wf_c * (size_t) n_wf_c, sizeof(uint8_t));
    uint8_t *island_id_f = (uint8_t *) calloc((size_t) n_wf_f * (size_t) n_wf_f, sizeof(uint8_t));
    uint8_t *island_id_c = (uint8_t *) calloc((size_t) n_wf_c * (size_t) n_wf_c, sizeof(uint8_t));
    int      n_pup_f     = 0;
    int      n_pup_c     = 0;
    int      n_isl_f = pywfs_cal_build_pup_mask_ex(pup_f, n_wf_f, (int) p_seg_islands, 64, mask_f,
                                                   island_id_f, &n_pup_f);
    if (has_coarse)
    {
        pywfs_cal_derive_coarse_mask_ex(pup_c, n_wf_c, mask_f, island_id_f, n_wf_f,
                                        p_seg_islands ? n_isl_f : 1, mask_c, island_id_c, &n_pup_c);
    }

    if (n_pup_f < 16)
    {
        fprintf(stderr, "[pyWFSfftcal] ERROR: too few active fine pupil pixels (%d)\n", n_pup_f);
        fft_ws_free(&fws);
        free(wr_full);
        free(cm_dm);
        free(pup_f);
        free(pup_c);
        free(mask_f);
        free(mask_c);
        free(island_id_f);
        free(island_id_c);
        DEBUG_TRACE_FEXIT();
        return RETURN_FAILURE;
    }

    /* 4. Fine & coarse subpixel pyramid focal masks, flat-field pg, and incoherent halo i_inc */
    double corr_flat_f = pywfs_cal_build_fine_and_coarse_ops(
        &fws, &cws, wr_full, pup_f, pup_c, sep_x, sep_y, p_fstop_frac, p_n_inc_samples);

    /* 5-6. DM plate compliance, 4x4 stencil, m2p basis & weighted ridge p2m projector */
    if (p_plate_k2 > 0.0 || p_plate_k4 > 0.0)
    {
        /* cm_dm is already stored with n_act contiguous per mode -> column-major [n_act x n_mode] */
        if (pywfs_cal_apply_plate_compliance(cm_dm, dmx, dmy, n_mode, p_plate_k2, p_plate_k4) != 0)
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
            w_sum     += w_p[ap];
            ap++;
        }
    }
    for (int i = 0; i < n_pup_f; i++) w_p[i] /= (w_sum > 1e-18 ? w_sum : 1e-18);

    int    *st_idx = (int *) calloc((size_t) n_pup_f * 16u, sizeof(int));
    double *st_w   = (double *) calloc((size_t) n_pup_f * 16u, sizeof(double));
    int    *st_cnt = (int *) calloc((size_t) n_pup_f, sizeof(int));
    pywfs_cal_build_dm_stencil(act_yx, n_pup_f, n_wf_f, dmx, dmy, p_dm_diam, p_if_coupling, st_idx,
                               st_w, st_cnt);

    double  dm_scale = p_dm_sign * (4.0 * M_PI / (p_lambda_um > 1e-6 ? p_lambda_um : 1.0));
    double *B_row    = NULL;
    double *P_row    = NULL;
    if (pywfs_cal_build_modal_basis_and_projector(
            cm_dm, dmx, dmy, n_mode, act_yx, w_p, mask_f, n_pup_f, st_idx, st_w, st_cnt, dm_scale,
            p_proj_ridge, (int) p_null_islands, (int) p_seg_islands, n_isl_f, &B_row, &P_row) != 0)
    {
        free(w_p);
        free(act_yx);
        free(st_idx);
        free(st_w);
        free(st_cnt);
        coarse_ws_free(&cws);
        fft_ws_free(&fws);
        free(wr_full);
        free(cm_dm);
        free(pup_f);
        free(pup_c);
        free(mask_f);
        free(mask_c);
        free(island_id_f);
        free(island_id_c);
        DEBUG_TRACE_FEXIT();
        return RETURN_FAILURE;
    }
    free(w_p);

    /* 7. Optional empirical small-signal Jacobian gain calibration against incmwfs */
    double g_min = 1.0, g_med = 1.0, g_max = 1.0;
    pywfs_cal_empirical_gain_cal(&fws, p_incmwfs, p_inwfsmask, (int) p_gain_cal, n_mode, n_pup_f,
                                 act_yx, pup_f, B_row, P_row, &g_min, &g_med, &g_max);

    /* 7b. Exact Null-Space Regularizer Calibration (R_null) & flat-WF Fisher covariance */
    pywfs_cal_rnull_out_t rn;
    pywfs_cal_build_rnull_and_fisher(&fws, B_row, P_row, pup_f, mask_f, act_yx, n_mode, n_pup_f,
                                     p_fish_blk_nmode, &rn);

    /* 8. Write generic FITS calibration bundle + dm2m + cal_meta.json to p_outcaldir */
    if (pywfs_cal_mkdir_p(p_outcaldir) != 0)
    {
        fprintf(stderr, "[pyWFSfftcal] ERROR: cannot create outcaldir '%s'\n", p_outcaldir);
        pywfs_cal_rnull_free(&rn);
        free(st_idx);
        free(st_w);
        free(st_cnt);
        coarse_ws_free(&cws);
        fft_ws_free(&fws);
        free(P_row);
        free(B_row);
        free(act_yx);
        free(wr_full);
        free(cm_dm);
        free(pup_f);
        free(pup_c);
        free(mask_f);
        free(mask_c);
        free(island_id_f);
        free(island_id_c);
        DEBUG_TRACE_FEXIT();
        return RETURN_FAILURE;
    }

    int err = write_cal_fits_bundle(p_outcaldir, &fws, &cws, pup_f, mask_f, pup_c, mask_c, P_row,
                                    B_row, n_pup_f, n_mode, &rn);
    {
        char isl_path[FUNCTION_PARAMETER_STRMAXLEN + 64];
        snprintf(isl_path, sizeof(isl_path), "%s/island_id_f.fits", p_outcaldir);
        err |= pywfs_cal_save_fits_u8(isl_path, island_id_f, n_wf_f, n_wf_f);
        if (has_coarse)
        {
            snprintf(isl_path, sizeof(isl_path), "%s/island_id_c.fits", p_outcaldir);
            err |= pywfs_cal_save_fits_u8(isl_path, island_id_c, n_wf_c, n_wf_c);
        }
    }
    err |= pywfs_cal_write_dm2m(p_outcaldir, P_row, n_mode, n_pup_f, dmx, dmy, st_idx, st_w, st_cnt,
                                dm_scale);
    free(st_idx);
    free(st_w);
    free(st_cnt);

    clock_gettime(CLOCK_MONOTONIC, &ts1);
    double dt_s = (double) (ts1.tv_sec - ts0.tv_sec) + 1e-9 * (double) (ts1.tv_nsec - ts0.tv_nsec);

    char meta_path[FUNCTION_PARAMETER_STRMAXLEN + 64];
    snprintf(meta_path, sizeof(meta_path), "%s/cal_meta.json", p_outcaldir);
    FILE *fp = fopen(meta_path, "w");
    if (fp != NULL)
    {
        fprintf(fp,
                "{\n"
                "  \"unit\": \"cacao-fpsexec-pywfsfftcal\",\n"
                "  \"n_cam\": %d,\n"
                "  \"osamp\": %d,\n"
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
                n_cam, osamp, n_f, n_wf_f, n_pup_f, cws.n_c, n_wf_c, n_pup_c, n_mode, n_isl_f,
                p_lambda_um, dmx, dmy, p_dm_diam, p_if_coupling, p_plate_k2, p_plate_k4, sep_x,
                sep_y, p_fstop_frac, corr_flat_f, cws.corr_flat_c, g_min, g_med, g_max,
                p_null_islands ? n_isl_f : 0, rn.has_rnull, rn.n_null, rn.rnull_err,
                rn.rnull_nullity, rn.cond_h_dm, rn.min_h_dm, rn.n_fish_blk, dt_s);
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
    o_flat_corr_c = (float) cws.corr_flat_c;
    o_gain_min    = (float) g_min;
    o_gain_med    = (float) g_med;
    o_gain_max    = (float) g_max;
    o_cal_sec     = (float) dt_s;

    if (dcfpsptr != NULL)
    {
        fpsresync_modvar_to_fps(dcfpsptr, dcfpsbindings, dcfpsnbindings);
    }

    printf("[pyWFSfftcal] Calibrated in %.2fs: N=%d/%d (cam=%d,osamp=%d), n_pup=%d, islands=%d, "
           "M=%d, rnull=%d(K=%d,derr=%.1e,null=%.1e), sep=(%.4f,%.4f), flat_corr=%.5f, "
           "g_cal=%.3f..%.3f -> %s\n",
           dt_s, n_f, cws.n_c, n_cam, osamp, n_pup_f, n_isl_f, n_mode, rn.has_rnull, rn.n_null,
           rn.rnull_err, rn.rnull_nullity, sep_x, sep_y, corr_flat_f, g_min, g_max, p_outcaldir);

    pywfs_cal_rnull_free(&rn);
    coarse_ws_free(&cws);
    fft_ws_free(&fws);
    free(P_row);
    free(B_row);
    free(act_yx);
    free(wr_full);
    free(cm_dm);
    free(pup_f);
    free(pup_c);
    free(mask_f);
    free(mask_c);
    free(island_id_f);
    free(island_id_c);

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
