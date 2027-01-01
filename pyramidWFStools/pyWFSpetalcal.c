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
 * @file    pyWFSpetalcal.c
 * @brief   Generic K-island polychromatic spider-fringe petal calibrator
 *          (`cacao-fpsexec-pywfspetalcal`)
 *
 * Pupil-agnostic, Python-free C17/FFTW3f/LAPACKE calibrator for passive broadband
 * integer-wave petal unwrapping (`cacao-fpsexec-pywfspetal`). Automatically discovers any
 * K-island spider topology (2 <= K <= 32: 2-split, 3-spider, 4-spider Subaru/Keck/VLT,
 * 6-spider ELT, segmented pupils) from a `pyWFSfftcal` caldir, builds DM Voronoi petal modes,
 * orthogonalizes Even & Odd chromatic matched filters against spider-corner/bridge/Zernike/
 * dispersion/scintillation/AO-mode nuisances, and exports the complete FITS bundle.
 */

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "milk_blas_lapacke.h"
#include "milk_runnable.h"
#include "fps_cli_sync.h"
#include "processinfo.h"

#include "pyramidWFStools.h"
#include "pywfs_fftcal_internal.h"
#include "pywfs_petal_internal.h"

/* ================================================================
 * 1.  FPS PARAMETERS
 * ============================================================= */

static char     p_caldir[FUNCTION_PARAMETER_STRMAXLEN]    = "";
static char     p_inpup[FUNCTION_PARAMETER_STRMAXLEN]     = "";
static char     p_inwfsref[FUNCTION_PARAMETER_STRMAXLEN]  = "wfsref.fits";
static char     p_inwfsmask[FUNCTION_PARAMETER_STRMAXLEN] = "wfsmask.fits";
static char     p_indmmodes[FUNCTION_PARAMETER_STRMAXLEN] = "CMmodesDM.fits";
static char     p_incmwfs[FUNCTION_PARAMETER_STRMAXLEN]   = "";
static char     p_indm2[FUNCTION_PARAMETER_STRMAXLEN]     = "";
static char     p_outdir[FUNCTION_PARAMETER_STRMAXLEN]    = "./pywfspetal_cal";

static double   p_lambda_um     = 0.0; /* <=0: read from caldir/cal_meta.json or 1.22 */
static double   p_pup_sep       = 0.0; /* <=0: read from caldir/cal_meta.json or 0.50 */
static double   p_fstop_frac    = 0.0; /* <=0: read from caldir/cal_meta.json or 0.45 */
static int64_t  p_osamp         = 0;   /* <=0: 1 (2 = 2x optical oversampling with .inpup) */
static double   p_bw_frac       = 0.20;
static int64_t  p_n_lam         = 5;
static double   p_teff_k        = 9600.0;
static double   p_chrom_sep     = 0.0;   /* 0=achromatic, -0.031=Subaru fused-silica NIR */
static double   p_mod_rad       = 0.0;   /* modulation radius [l/D] */
static double   p_gopt          = 1.0;   /* on-sky optical-gain scale */
static double   p_dm_diam       = 0.0;   /* <=0: from cal_meta.json */
static double   p_if_coupling   = -1.0;  /* <0: from cal_meta.json */
static double   p_plate_k2      = -1.0;  /* <0: from cal_meta.json */
static double   p_plate_k4      = -1.0;  /* <0: from cal_meta.json */
static int64_t  p_opd_preshaped = 0;
static double   p_dm2_diam      = 0.9986;
static double   p_dm2_if        = 0.15;
static double   p_lam_v2_um     = 0.75;
static double   p_refl_scale    = 2.0;

static uint32_t o_n_islands = 0u;
static uint32_t o_n_edges   = 0u;
static uint32_t o_k_ev      = 0u;
static uint32_t o_use_sign  = 0u;
static float    o_p_eq_um   = 0.0f;
static float    o_wref_corr = 0.0f;
static float    o_cal_sec   = 0.0f;

#define FPS_PARAMS_PYWFSPETALCAL(X)                                                              \
    X(".caldir", p_caldir, FPTYPE_DIRNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,           \
      "optional pyWFSfftcal caldir (provides pup_amp_f, pg_f, cal_meta.json)")                   \
    X(".inpup", p_inpup, FPTYPE_FILENAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,            \
      "optional entrance-pupil amplitude FITS/SHM (for caldir-free MVM calibration)")            \
    X(".inwfsref", p_inwfsref, FPTYPE_FILENAME, 1,                                               \
      FPFLAG_DEFAULT_INPUT | FPFLAG_PRIMARY_CLI_INPUT, "WFS flat reference (FITS or SHM)")       \
    X(".inwfsmask", p_inwfsmask, FPTYPE_FILENAME, 1,                                             \
      FPFLAG_DEFAULT_INPUT | FPFLAG_PRIMARY_CLI_INPUT, "active WFS pixel mask (FITS or SHM)")    \
    X(".outdir", p_outdir, FPTYPE_DIRNAME, 1, FPFLAG_DEFAULT_INPUT | FPFLAG_PRIMARY_CLI_INPUT,   \
      "output generic petal calibration directory")                                              \
    X(".indmmodes", p_indmmodes, FPTYPE_FILENAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,    \
      "DM1 control modes cube CMmodesDM (FITS or SHM)")                                          \
    X(".incmwfs", p_incmwfs, FPTYPE_FILENAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,        \
      "optional WFS modal RM cube CMmodesWFS for odd-filter orthogonalization")                  \
    X(".indm2", p_indm2, FPTYPE_FILENAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,            \
      "optional secondary DM mode/shape FITS for K-island Vernier DM2 projector")                \
    X(".lambda_um", &p_lambda_um, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,    \
      "WFS central wavelength [um] (<=0: from cal_meta.json)")                                   \
    X(".pup_sep", &p_pup_sep, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,        \
      "4-pupil separation fraction of N_fft (<=0: from cal_meta.json or 0.50)")                  \
    X(".fstop_frac", &p_fstop_frac, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,  \
      "focal-plane field stop radius fraction (<=0: from cal_meta.json or 0.45)")                \
    X(".osamp", &p_osamp, FPTYPE_INT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,              \
      "optical grid oversampling with .inpup (0/1=native, 2=2x)")                                \
    X(".bw_frac", &p_bw_frac, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,        \
      "fractional spectral bandwidth dlam/lam (default 0.20)")                                   \
    X(".n_lam", &p_n_lam, FPTYPE_INT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,              \
      "spectral quadrature channels (default 5)")                                                \
    X(".teff_k", &p_teff_k, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,          \
      "stellar effective temperature [K] for Planck weighting (0=flat)")                         \
    X(".chrom_sep", &p_chrom_sep, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,    \
      "transmissive prism chromatic pupil separation slope d(sep)/d(ln lam)")                    \
    X(".mod_rad", &p_mod_rad, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,        \
      "PyWFS circular modulation radius [l/D] (0=unmodulated)")                                  \
    X(".gopt", &p_gopt, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,              \
      "on-sky optical-gain normalization scale (rows divided by gopt)")                          \
    X(".dm_diam", &p_dm_diam, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,        \
      "DM1 active span fraction across pupil box (<=0: from cal_meta.json)")                     \
    X(".if_coupling", &p_if_coupling, FPTYPE_FLOAT64, 0,                                         \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT, "DM1 Gaussian influence coupling (<0: cal_meta)") \
    X(".plate_k2", &p_plate_k2, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,      \
      "DM1 plate membrane stiffness k2 (<0: from cal_meta.json)")                                \
    X(".plate_k4", &p_plate_k4, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,      \
      "DM1 plate bending stiffness k4 (<0: from cal_meta.json)")                                 \
    X(".opd_preshaped", &p_opd_preshaped, FPTYPE_ONOFF, 0,                                       \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT, "ON if DM1 uses a static-plate OPD pre-shaper")   \
    X(".dm2_diam", &p_dm2_diam, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,      \
      "optional secondary DM span fraction for Vernier projector")                               \
    X(".dm2_if", &p_dm2_if, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,          \
      "optional secondary DM influence coupling")                                                \
    X(".lam_v2_um", &p_lam_v2_um, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,    \
      "secondary Vernier WFS wavelength [um] (<=0: unwrapped p_eq_um)")                          \
    X(".refl_scale", &p_refl_scale, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,  \
      "OPD per unit DM surface displacement (2.0 for reflective mirror)")                        \
    X(".out.n_islands", &o_n_islands, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                   \
      "discovered pupil islands K")                                                              \
    X(".out.n_edges", &o_n_edges, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                       \
      "discovered Voronoi spider adjacency edges M")                                             \
    X(".out.k_ev", &o_k_ev, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                             \
      "calibrated even matched-filter row rank K_ev")                                            \
    X(".out.use_sign", &o_use_sign, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                     \
      "recommended chromatic sign mode (1=direct sign, 0=achromatic trial)")                     \
    X(".out.p_eq_um", &o_p_eq_um, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                      \
      "calibrated chromatic equilibrium lock step [um OPD]")                                     \
    X(".out.wref_corr", &o_wref_corr, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                  \
      "polychromatic flat-WF model correlation against inwfsref")                                \
    X(".out.cal_sec", &o_cal_sec, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                      \
      "calibration wall time [s]")

MILK_PARAMS_DEFINE(pyWFSpetalcal, FPS_PARAMS_PYWFSPETALCAL);

/* ================================================================
 * 2.  ROW-BUFFER HELPER + PROJECTION UTILITIES
 * ============================================================= */

typedef struct
{
    double *data;
    int     n_rows;
    int     cap_rows;
    size_t  n_cols;
} row_bank_t;

static void rb_init(row_bank_t *rb, size_t n_cols, int init_cap)
{
    rb->n_rows   = 0;
    rb->cap_rows = (init_cap > 8) ? init_cap : 32;
    rb->n_cols   = n_cols;
    rb->data     = (double *) malloc((size_t) rb->cap_rows * n_cols * sizeof(double));
}

static void rb_push(row_bank_t *rb, const double *row)
{
    if (rb->n_rows >= rb->cap_rows)
    {
        rb->cap_rows *= 2;
        rb->data = (double *) realloc(rb->data, (size_t) rb->cap_rows * rb->n_cols * sizeof(double));
    }
    memcpy(rb->data + (size_t) rb->n_rows * rb->n_cols, row, rb->n_cols * sizeof(double));
    rb->n_rows++;
}

static void rb_push_block(row_bank_t *rb, const double *rows, int count)
{
    for (int i = 0; i < count; i++) rb_push(rb, rows + (size_t) i * rb->n_cols);
}

static void rb_free(row_bank_t *rb)
{
    free(rb->data);
    memset(rb, 0, sizeof(*rb));
}

/* Modified Gram-Schmidt projection of v [n_cols] against Q [q_rows x n_cols] (2 passes) */
static void proj_out_orth(double *v, size_t n_cols, const double *Q, int q_rows)
{
    if (Q == NULL || q_rows <= 0) return;
    double *c = (double *) malloc((size_t) q_rows * sizeof(double));
    for (int pass = 0; pass < 2; pass++)
    {
        cblas_dgemv(CblasRowMajor, CblasNoTrans, q_rows, (int) n_cols, 1.0, Q, (int) n_cols, v, 1,
                    0.0, c, 1);
        cblas_dgemv(CblasRowMajor, CblasTrans, q_rows, (int) n_cols, -1.0, Q, (int) n_cols, c, 1,
                    1.0, v, 1);
    }
    free(c);
}

/* Extend existing orthonormal rows Q_base [r0 x n_cols] with extra rows [n_ex x n_cols] */
static int extend_orth_rows(const double *Q_base,
                            int           r0,
                            const double *extra,
                            int           n_ex,
                            size_t        n_cols,
                            double        rtol,
                            double      **Q_out)
{
    if (n_ex <= 0)
    {
        if (r0 <= 0)
        {
            *Q_out = NULL;
            return 0;
        }
        *Q_out = (double *) malloc((size_t) r0 * n_cols * sizeof(double));
        memcpy(*Q_out, Q_base, (size_t) r0 * n_cols * sizeof(double));
        return r0;
    }

    double *ex_c = (double *) malloc((size_t) n_ex * n_cols * sizeof(double));
    memcpy(ex_c, extra, (size_t) n_ex * n_cols * sizeof(double));
    if (Q_base != NULL && r0 > 0)
    {
        double *C = (double *) malloc((size_t) n_ex * (size_t) r0 * sizeof(double));
        for (int pass = 0; pass < 2; pass++)
        {
            cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasTrans, n_ex, r0, (int) n_cols, 1.0, ex_c,
                        (int) n_cols, Q_base, (int) n_cols, 0.0, C, r0);
            cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, n_ex, (int) n_cols, r0, -1.0, C,
                        r0, Q_base, (int) n_cols, 1.0, ex_c, (int) n_cols);
        }
        free(C);
    }
    double *Q_add = NULL;
    int     r_add = pywfs_petal_orth_cols(ex_c, n_ex, n_cols, 0, rtol, &Q_add);
    free(ex_c);

    int     r_tot = r0 + r_add;
    double *Q     = (double *) malloc((size_t) (r_tot > 0 ? r_tot : 1) * n_cols * sizeof(double));
    if (r0 > 0 && Q_base != NULL) memcpy(Q, Q_base, (size_t) r0 * n_cols * sizeof(double));
    if (r_add > 0 && Q_add != NULL)
    {
        memcpy(Q + (size_t) r0 * n_cols, Q_add, (size_t) r_add * n_cols * sizeof(double));
    }
    free(Q_add);
    *Q_out = Q;
    return r_tot;
}

static void poly_dsig(pywfs_poly_model_t *poly,
                      const double       *opd_um,
                      int                 is_3d,
                      const double       *pup_amp_opt,
                      const double       *msk,
                      const double       *ref_n,
                      double              beta,
                      double             *tmp_raw,
                      double             *out_dsig)
{
    const size_t npix = (size_t) poly->n_cam * (size_t) poly->n_cam;
    pywfs_poly_forward_unit(poly, opd_um, is_3d, pup_amp_opt, tmp_raw);
    double s = 0.0;
    for (size_t i = 0; i < npix; i++)
    {
        double v    = (tmp_raw[i] + beta) * msk[i];
        out_dsig[i] = v;
        s += v;
    }
    double inv = (s > 1e-30) ? (1.0 / s) : 0.0;
    for (size_t i = 0; i < npix; i++)
    {
        out_dsig[i] = (out_dsig[i] * inv - ref_n[i]) * msk[i];
    }
}

/* ================================================================
 * 3.  MAIN FPS COMPUTE FUNCTION
 * ============================================================= */

static MILK_HOT errno_t pyWFSpetalcal_compute(const MILK_RUNNABLE *self)
{
    DEBUG_TRACE_FSTART();
    (void) self;

    struct timespec ts0, ts1;
    clock_gettime(CLOCK_MONOTONIC, &ts0);

    char path[FUNCTION_PARAMETER_STRMAXLEN + 128];
    char meta_in[FUNCTION_PARAMETER_STRMAXLEN + 64];
    meta_in[0] = '\0';
    if (p_caldir[0] != '\0')
    {
        snprintf(meta_in, sizeof(meta_in), "%s/cal_meta.json", p_caldir);
    }

    /* Load required wfsref & wfsmask first so n_cam is always known */
    int     n_wf = 0, n_wfy = 0, n_wfz = 0;
    int     n_cam = 0, n_camy = 0, n_camz = 0;
    int     wrx = 0, wry = 0, wrz = 0;
    int     mkx = 0, mky = 0, mkz = 0;

    double *wfsref = pywfs_cal_load_array_f64(p_inwfsref, &wrx, &wry, &wrz);
    double *msk    = pywfs_cal_load_array_f64(p_inwfsmask, &mkx, &mky, &mkz);
    if (!wfsref || !msk || wrx < 16 || wrx != wry || mkx != wrx || mky != wry)
    {
        fprintf(stderr,
                "[pyWFSpetalcal] ERROR: invalid or mismatched wfsref/wfsmask (ref=%dx%d, msk=%dx%d)\n",
                wrx, wry, mkx, mky);
        free(wfsref);
        free(msk);
        DEBUG_TRACE_FEXIT();
        return RETURN_FAILURE;
    }
    n_cam = wrx;

    /* Load pupil amplitude & pixel gain from caldir, or directly from .inpup (MVM mode) */
    double *pup_amp    = NULL;
    double *pg_f       = NULL;
    int     has_caldir = 0;

    if (p_caldir[0] != '\0')
    {
        snprintf(path, sizeof(path), "%s/pup_amp_f.fits", p_caldir);
        pup_amp = pywfs_cal_load_array_f64(path, &n_wf, &n_wfy, &n_wfz);
        if (pup_amp != NULL && n_wf >= 8 && n_wf == n_wfy)
        {
            has_caldir = 1;
            snprintf(path, sizeof(path), "%s/pg_f.fits", p_caldir);
            pg_f = pywfs_cal_load_array_f64(path, &n_cam, &n_camy, &n_camz);
            if (!pg_f || n_cam != wrx || n_camy != wry)
            {
                free(pg_f);
                pg_f  = NULL;
                n_cam = wrx;
            }
        }
        else
        {
            free(pup_amp);
            pup_amp = NULL;
            n_wf    = 0;
        }
    }

    if (pup_amp == NULL && p_inpup[0] != '\0')
    {
        int     px = 0, py = 0, pz = 0;
        double *raw_pup = pywfs_cal_load_array_f64(p_inpup, &px, &py, &pz);
        if (raw_pup != NULL && px >= 16 && px == py)
        {
            int osamp = (p_osamp == 2) ? 2 : 1;
            n_wf      = (n_cam * osamp) / 2;
            n_wfy     = n_wf;
            pup_amp   = (double *) calloc((size_t) n_wf * (size_t) n_wf, sizeof(double));
            pywfs_cal_bin_2d_exact(raw_pup, px, pup_amp, n_wf);
            double pmax = 0.0;
            for (size_t i = 0; i < (size_t) n_wf * (size_t) n_wf; i++)
            {
                if (pup_amp[i] > pmax) pmax = pup_amp[i];
            }
            if (pmax > 1e-12 && fabs(pmax - 1.0) > 1e-6)
            {
                double inv_pm = 1.0 / pmax;
                for (size_t i = 0; i < (size_t) n_wf * (size_t) n_wf; i++) pup_amp[i] *= inv_pm;
            }
        }
        free(raw_pup);
    }

    if (!pup_amp || n_wf < 8 || n_wf != n_wfy)
    {
        fprintf(stderr,
                "[pyWFSpetalcal] ERROR: need valid .caldir (with pup_amp_f.fits) or .inpup FITS "
                "(caldir='%s', inpup='%s')\n",
                p_caldir, p_inpup);
        free(pup_amp);
        free(pg_f);
        free(wfsref);
        free(msk);
        DEBUG_TRACE_FEXIT();
        return RETURN_FAILURE;
    }

    if (pg_f == NULL)
    {
        pg_f = (double *) malloc((size_t) n_cam * (size_t) n_cam * sizeof(double));
        for (size_t i = 0; i < (size_t) n_cam * (size_t) n_cam; i++) pg_f[i] = 1.0;
    }

    const int    n_f   = 2 * n_wf;
    const size_t nwf2  = (size_t) n_wf * (size_t) n_wf;
    const size_t npix  = (size_t) n_cam * (size_t) n_cam;

    /* Read geometry defaults from explicit params, else cal_meta.json, else generic defaults */
    double lam0 = (p_lambda_um > 0.0)
                      ? p_lambda_um
                      : (has_caldir ? pywfs_petal_json_get_double(meta_in, "lambda_um", 1.22) : 1.22);
    double sep_x = (p_pup_sep > 0.0)
                       ? p_pup_sep
                       : (has_caldir ? pywfs_petal_json_get_double(meta_in, "pup_sep_x", 0.50) : 0.50);
    double sep_y = (p_pup_sep > 0.0)
                       ? p_pup_sep
                       : (has_caldir ? pywfs_petal_json_get_double(meta_in, "pup_sep_y", 0.50) : 0.50);
    double fstop_frac =
        (p_fstop_frac > 0.0)
            ? p_fstop_frac
            : (has_caldir ? pywfs_petal_json_get_double(meta_in, "fstop_frac", 0.45) : 0.45);
    double dm_diam = (p_dm_diam > 0.0)
                         ? p_dm_diam
                         : (has_caldir ? pywfs_petal_json_get_double(meta_in, "dm_diam", 0.95) : 0.95);
    double if_coup =
        (p_if_coupling >= 0.0)
            ? p_if_coupling
            : (has_caldir ? pywfs_petal_json_get_double(meta_in, "if_coupling", 0.15) : 0.15);
    double plate_k2 = (p_plate_k2 >= 0.0)
                          ? p_plate_k2
                          : (has_caldir ? pywfs_petal_json_get_double(meta_in, "plate_k2", 0.0) : 0.0);
    double plate_k4 = (p_plate_k4 >= 0.0)
                          ? p_plate_k4
                          : (has_caldir ? pywfs_petal_json_get_double(meta_in, "plate_k4", 0.0) : 0.0);

    /* Optional pre-segmented island_id_f.fits (only when using caldir) */
    uint8_t *isl_opt = NULL;
    if (has_caldir)
    {
        snprintf(path, sizeof(path), "%s/island_id_f.fits", p_caldir);
        int     ix = 0, iy = 0, iz = 0;
        double *id_d = pywfs_cal_load_array_f64(path, &ix, &iy, &iz);
        if (id_d != NULL && ix == n_wf && iy == n_wf)
        {
            isl_opt = (uint8_t *) calloc(nwf2, sizeof(uint8_t));
            for (size_t i = 0; i < nwf2; i++) isl_opt[i] = (uint8_t) lrint(id_d[i]);
        }
        free(id_d);
    }

    /* 1. Automatic K-island Voronoi graph discovery (any pupil shape!) */
    pywfs_island_graph_t g;
    if (pywfs_island_graph_build(pup_amp, n_wf, isl_opt, &g) != 0)
    {
        fprintf(stderr, "[pyWFSpetalcal] ERROR: pupil has < 2 disconnected islands; petal unwrap N/A\n");
        free(isl_opt);
        free(pup_amp);
        free(pg_f);
        free(wfsref);
        free(msk);
        DEBUG_TRACE_FEXIT();
        return RETURN_FAILURE;
    }
    free(isl_opt);
    const int K = g.n_isl;

    /* 2. Polychromatic PyWFS forward model + beta fit + p_eq bisection */
    pywfs_poly_model_t poly;
    pywfs_poly_init(&poly, n_f, n_cam, pup_amp, pg_f, sep_x, sep_y, fstop_frac, lam0, p_bw_frac,
                    (int) p_n_lam, p_teff_k, p_chrom_sep, p_mod_rad);

    double *zero_opd = (double *) calloc(nwf2, sizeof(double));
    double *raw_tmp  = (double *) calloc(npix, sizeof(double));
    double *ref_unit = (double *) calloc(npix, sizeof(double));
    double *ref_n    = (double *) calloc(npix, sizeof(double));
    pywfs_poly_forward_unit(&poly, zero_opd, 0, NULL, ref_unit);

    double wref_corr = 0.0;
    double beta      = pywfs_petal_fit_beta(ref_unit, wfsref, msk, npix, &wref_corr);
    {
        double s = 0.0;
        for (size_t i = 0; i < npix; i++)
        {
            ref_n[i] = (ref_unit[i] + beta) * msk[i];
            s += ref_n[i];
        }
        double inv = (s > 1e-30) ? (1.0 / s) : 0.0;
        for (size_t i = 0; i < npix; i++) ref_n[i] *= inv;
    }

    double p_eq_um = pywfs_petal_find_eq_lock(&poly, &g, msk, beta);

    /* 3. Optional DM1 modes (CMmodesDM) -> generic K-island DM modes, stencil & offload projector */
    int     dmx = 0, dmy = 0, dm_nmode = 0;
    double *cm_dm = NULL;
    if (p_indmmodes[0] != '\0')
    {
        cm_dm = pywfs_cal_load_array_f64(p_indmmodes, &dmx, &dmy, &dm_nmode);
    }
    if (cm_dm == NULL || dmx < 4 || dmy < 4)
    {
        dmx      = (int) lrint(pywfs_petal_json_get_double(meta_in, "dmx", 16.0));
        dmy      = (int) lrint(pywfs_petal_json_get_double(meta_in, "dmy", 16.0));
        dm_nmode = 0;
        free(cm_dm);
        cm_dm = NULL;
    }
    const int n_act    = dmx * dmy;
    double   *dm_modes = (double *) calloc((size_t) K * (size_t) n_act, sizeof(double));
    double   *off_proj = (double *) calloc((size_t) K * (size_t) n_act, sizeof(double));
    pywfs_petal_build_dm_modes(&g, dmx, dmy, dm_diam, if_coup, plate_k2, plate_k4,
                               (int) p_opd_preshaped, p_eq_um, p_refl_scale, dm_modes);
    (void) pywfs_petal_build_dm_projector(&g, pup_amp, dmx, dmy, dm_diam, if_coup, plate_k2,
                                          plate_k4, (int) p_opd_preshaped, p_eq_um, p_refl_scale, 1,
                                          0, off_proj);

    /* Build DM1 pupil stencil for continuous-facesheet spider-bridge nuisance modes */
    int *act_yx = (int *) malloc(nwf2 * sizeof(int));
    int  n_pup  = 0;
    for (int i = 0; i < (int) nwf2; i++)
    {
        if (pup_amp[i] > 0.05) act_yx[n_pup++] = i;
    }
    int    *st_idx = (int *) calloc((size_t) n_pup * 16u, sizeof(int));
    double *st_w   = (double *) calloc((size_t) n_pup * 16u, sizeof(double));
    int    *st_cnt = (int *) calloc((size_t) n_pup, sizeof(int));
    pywfs_cal_build_dm_stencil(act_yx, n_pup, n_wf, dmx, dmy, dm_diam, if_coup, st_idx, st_w,
                               st_cnt);

    /* 4. Sharp-step +p_eq / -p_eq Even, Odd & small-signal linear templates for all K islands */
    double *ev_p  = (double *) calloc((size_t) K * npix, sizeof(double));
    double *od_p  = (double *) calloc((size_t) K * npix, sizeof(double));
    double *lin_p = (double *) calloc((size_t) K * npix, sizeof(double));
    double *opd   = (double *) calloc(nwf2, sizeof(double));
    double *ip    = (double *) calloc(npix, sizeof(double));
    double *im    = (double *) calloc(npix, sizeof(double));
    double *tmp_v = (double *) calloc(npix, sizeof(double));

    for (int p = 0; p < K; p++)
    {
        for (size_t i = 0; i < nwf2; i++) opd[i] = (g.vor_map[i] == (uint8_t) (p + 1)) ? +p_eq_um : 0.0;
        poly_dsig(&poly, opd, 0, NULL, msk, ref_n, beta, raw_tmp, ip);
        for (size_t i = 0; i < nwf2; i++) opd[i] = (g.vor_map[i] == (uint8_t) (p + 1)) ? -p_eq_um : 0.0;
        poly_dsig(&poly, opd, 0, NULL, msk, ref_n, beta, raw_tmp, im);
        double *ep = ev_p + (size_t) p * npix;
        double *op = od_p + (size_t) p * npix;
        for (size_t i = 0; i < npix; i++)
        {
            ep[i] = 0.5 * (ip[i] + im[i]);
            op[i] = 0.5 * (ip[i] - im[i]);
        }

        for (size_t i = 0; i < nwf2; i++) opd[i] = (g.vor_map[i] == (uint8_t) (p + 1)) ? +0.02 : 0.0;
        poly_dsig(&poly, opd, 0, NULL, msk, ref_n, beta, raw_tmp, ip);
        for (size_t i = 0; i < nwf2; i++) opd[i] = (g.vor_map[i] == (uint8_t) (p + 1)) ? -0.02 : 0.0;
        poly_dsig(&poly, opd, 0, NULL, msk, ref_n, beta, raw_tmp, im);
        double *lp = lin_p + (size_t) p * npix;
        for (size_t i = 0; i < npix; i++) lp[i] = ip[i] - im[i];
    }

    /* 5. Generic nuisance subspaces (all indexed over 0..K-1, zero Subaru hardcoding!) */
    row_bank_t cn_ev, cn_od, br_ev, br_od, ch_ev, ch_od, amp_rb;
    rb_init(&cn_ev, npix, K * 8);
    rb_init(&cn_od, npix, K * 8);
    rb_init(&br_ev, npix, K * 6);
    rb_init(&br_od, npix, K * 6);
    rb_init(&ch_ev, npix, 20);
    rb_init(&ch_od, npix, 20);
    rb_init(&amp_rb, npix, K + 16);

    double c_wf       = 0.5 * (double) (n_wf - 1);
    double r_in_cut   = g.r_in + 0.30 * (g.r_out - g.r_in);
    double r_out_cut  = g.r_out - 0.22 * (g.r_out - g.r_in);
    double sp_reach   = (n_wf >= 64) ? 8.0 : 4.0;
    double sp_decay   = 0.5 * sp_reach;
    double *patch     = (double *) calloc(nwf2, sizeof(double));

    /* 5a. Localized spider-corner & spider-strip windup modes per island */
    for (int p = 0; p < K; p++)
    {
        for (int zone = 0; zone < 3; zone++)
        {
            double pmax = 0.0;
            for (int y = 0; y < n_wf; y++)
            {
                for (int x = 0; x < n_wf; x++)
                {
                    size_t i = (size_t) y * (size_t) n_wf + (size_t) x;
                    double v = 0.0;
                    if (pup_amp[i] > 0.05 && g.vor_map[i] == (uint8_t) (p + 1) &&
                        g.dist_sp[i] <= sp_reach)
                    {
                        double r  = hypot((double) x - c_wf, (double) y - c_wf);
                        int    ok = (zone == 0) ? (r < r_in_cut)
                                  : (zone == 1) ? (r > r_out_cut)
                                                : (r >= r_in_cut && r <= r_out_cut);
                        if (ok) v = exp(-g.dist_sp[i] / sp_decay);
                    }
                    patch[i] = v;
                    if (v > pmax) pmax = v;
                }
            }
            if (pmax <= 1e-6) continue;
            for (size_t i = 0; i < nwf2; i++) patch[i] /= pmax;
            const double amps[2] = { 0.20, 0.70 };
            for (int ai = 0; ai < 2; ai++)
            {
                for (size_t i = 0; i < nwf2; i++) opd[i] = +amps[ai] * patch[i];
                poly_dsig(&poly, opd, 0, NULL, msk, ref_n, beta, raw_tmp, ip);
                for (size_t i = 0; i < nwf2; i++) opd[i] = -amps[ai] * patch[i];
                poly_dsig(&poly, opd, 0, NULL, msk, ref_n, beta, raw_tmp, im);
                for (size_t i = 0; i < npix; i++) tmp_v[i] = 0.5 * (ip[i] + im[i]);
                rb_push(&cn_ev, tmp_v);
                for (size_t i = 0; i < npix; i++) tmp_v[i] = 0.5 * (ip[i] - im[i]);
                rb_push(&cn_od, tmp_v);
            }
        }
    }
    free(patch);

    /* 5b. Continuous-facesheet DM spider-bridge residual modes per island */
    double *dm_opd   = (double *) calloc(nwf2, sizeof(double));
    double *dm_s_tmp = (double *) calloc((size_t) n_act, sizeof(double));
    for (int p = 0; p < K; p++)
    {
        memcpy(dm_s_tmp, dm_modes + (size_t) p * (size_t) n_act, (size_t) n_act * sizeof(double));
        if ((plate_k2 > 0.0 || plate_k4 > 0.0) && !p_opd_preshaped)
        {
            (void) pywfs_cal_apply_plate_compliance(dm_s_tmp, dmx, dmy, 1, plate_k2, plate_k4);
        }
        pywfs_petal_render_dm_opd(dm_s_tmp, n_pup, n_wf, act_yx, st_idx, st_w, st_cnt, p_refl_scale,
                                  dm_opd);
        double hi_sh = (1.0 - 1.0 / (double) K) * p_eq_um;
        double lo_sh = -(1.0 / (double) K) * p_eq_um;
        for (size_t i = 0; i < nwf2; i++)
        {
            double sh = (g.vor_map[i] == (uint8_t) (p + 1)) ? hi_sh : lo_sh;
            dm_opd[i] = (pup_amp[i] > 0.05) ? (dm_opd[i] - sh) : 0.0;
        }
        const double scs[3] = { 0.35, 1.0, 1.8 };
        for (int si = 0; si < 3; si++)
        {
            for (size_t i = 0; i < nwf2; i++) opd[i] = +scs[si] * dm_opd[i];
            poly_dsig(&poly, opd, 0, NULL, msk, ref_n, beta, raw_tmp, ip);
            for (size_t i = 0; i < nwf2; i++) opd[i] = -scs[si] * dm_opd[i];
            poly_dsig(&poly, opd, 0, NULL, msk, ref_n, beta, raw_tmp, im);
            for (size_t i = 0; i < npix; i++) tmp_v[i] = 0.5 * (ip[i] + im[i]);
            rb_push(&br_ev, tmp_v);
            for (size_t i = 0; i < npix; i++) tmp_v[i] = 0.5 * (ip[i] - im[i]);
            rb_push(&br_od, tmp_v);
        }
    }
    free(dm_s_tmp);
    free(dm_opd);

    /* 5c. Chromatic dispersion streaks + low-order Zernikes (Z4, Z5, Z6, Z11) */
    double *opd_3d = (double *) calloc((size_t) poly.n_lam * nwf2, sizeof(double));
    double  inv_ro = 1.0 / ((g.r_out > 1.0) ? g.r_out : 1.0);
    for (int ax = 0; ax < 2; ax++)
    {
        const double camps[2] = { 0.06, 0.22 };
        for (int ai = 0; ai < 2; ai++)
        {
            for (int li = 0; li < poly.n_lam; li++)
            {
                double dl = (poly.lams[li] - poly.lam0) / poly.lam0;
                double *o = opd_3d + (size_t) li * nwf2;
                for (int y = 0; y < n_wf; y++)
                {
                    double yn = ((double) y - c_wf) * inv_ro;
                    for (int x = 0; x < n_wf; x++)
                    {
                        double xn = ((double) x - c_wf) * inv_ro;
                        size_t i  = (size_t) y * (size_t) n_wf + (size_t) x;
                        o[i] = (pup_amp[i] > 0.05) ? (camps[ai] * dl * ((ax == 0) ? yn : xn)) : 0.0;
                    }
                }
            }
            poly_dsig(&poly, opd_3d, 1, NULL, msk, ref_n, beta, raw_tmp, ip);
            for (size_t i = 0; i < (size_t) poly.n_lam * nwf2; i++) opd_3d[i] = -opd_3d[i];
            poly_dsig(&poly, opd_3d, 1, NULL, msk, ref_n, beta, raw_tmp, im);
            for (size_t i = 0; i < npix; i++) tmp_v[i] = 0.5 * (ip[i] + im[i]);
            rb_push(&ch_ev, tmp_v);
            for (size_t i = 0; i < npix; i++) tmp_v[i] = 0.5 * (ip[i] - im[i]);
            rb_push(&ch_od, tmp_v);
        }
    }
    free(opd_3d);

    for (int zi = 0; zi < 4; zi++)
    {
        double m_z = 0.0, s_z = 0.0;
        int    cnt = 0;
        for (int y = 0; y < n_wf; y++)
        {
            double yn = ((double) y - c_wf) * inv_ro;
            for (int x = 0; x < n_wf; x++)
            {
                double xn = ((double) x - c_wf) * inv_ro;
                double r2 = xn * xn + yn * yn;
                size_t i  = (size_t) y * (size_t) n_wf + (size_t) x;
                double v  = 0.0;
                if (zi == 0) v = 2.0 * r2 - 1.0;
                else if (zi == 1) v = xn * xn - yn * yn;
                else if (zi == 2) v = 2.0 * xn * yn;
                else v = 6.0 * r2 * r2 - 6.0 * r2 + 1.0;
                opd[i] = (pup_amp[i] > 0.05) ? v : 0.0;
                if (pup_amp[i] > 0.5)
                {
                    m_z += v;
                    cnt++;
                }
            }
        }
        m_z /= (double) (cnt > 0 ? cnt : 1);
        for (size_t i = 0; i < nwf2; i++)
        {
            if (pup_amp[i] > 0.5) s_z += (opd[i] - m_z) * (opd[i] - m_z);
        }
        double sd = sqrt(s_z / (double) (cnt > 0 ? cnt : 1));
        if (sd <= 1e-12) continue;
        for (size_t i = 0; i < nwf2; i++)
        {
            opd[i] = (pup_amp[i] > 0.05) ? (0.045 * opd[i] / sd) : 0.0;
        }
        poly_dsig(&poly, opd, 0, NULL, msk, ref_n, beta, raw_tmp, ip);
        for (size_t i = 0; i < nwf2; i++) opd[i] = -opd[i];
        poly_dsig(&poly, opd, 0, NULL, msk, ref_n, beta, raw_tmp, im);
        for (size_t i = 0; i < npix; i++) tmp_v[i] = 0.5 * (ip[i] + im[i]);
        rb_push(&ch_ev, tmp_v);
        for (size_t i = 0; i < npix; i++) tmp_v[i] = 0.5 * (ip[i] - im[i]);
        rb_push(&ch_od, tmp_v);
    }

    /* 5d. Atmospheric Fresnel scintillation pupil-amplitude modes (K islands + low-order polys) */
    double *amp_p = (double *) calloc(nwf2, sizeof(double));
    double *amp_m = (double *) calloc(nwf2, sizeof(double));
    double  aeps  = 0.02;
    for (int p = 0; p < K; p++)
    {
        for (size_t i = 0; i < nwf2; i++)
        {
            double a = (g.vor_map[i] == (uint8_t) (p + 1)) ? 1.0 : 0.0;
            amp_p[i] = pup_amp[i] * (1.0 + aeps * a);
            amp_m[i] = pup_amp[i] * (1.0 - aeps * a);
        }
        poly_dsig(&poly, zero_opd, 0, amp_p, msk, ref_n, beta, raw_tmp, ip);
        poly_dsig(&poly, zero_opd, 0, amp_m, msk, ref_n, beta, raw_tmp, im);
        for (size_t i = 0; i < npix; i++) tmp_v[i] = 0.5 * (ip[i] - im[i]) / aeps;
        rb_push(&amp_rb, tmp_v);
    }
    for (int deg = 1; deg <= 3; deg++)
    {
        for (int j = 0; j <= deg; j++)
        {
            for (int y = 0; y < n_wf; y++)
            {
                double yn = ((double) y - c_wf) * inv_ro;
                for (int x = 0; x < n_wf; x++)
                {
                    double xn = ((double) x - c_wf) * inv_ro;
                    size_t i  = (size_t) y * (size_t) n_wf + (size_t) x;
                    double a  = pow(xn, deg - j) * pow(yn, j);
                    amp_p[i]  = pup_amp[i] * (1.0 + aeps * a);
                    amp_m[i]  = pup_amp[i] * (1.0 - aeps * a);
                }
            }
            poly_dsig(&poly, zero_opd, 0, amp_p, msk, ref_n, beta, raw_tmp, ip);
            poly_dsig(&poly, zero_opd, 0, amp_m, msk, ref_n, beta, raw_tmp, im);
            for (size_t i = 0; i < npix; i++) tmp_v[i] = 0.5 * (ip[i] - im[i]) / aeps;
            rb_push(&amp_rb, tmp_v);
        }
    }
    free(amp_p);
    free(amp_m);

    /* Compress each nuisance block via fast Gram eigendecomposition */
    double *Q_cne = NULL, *Q_cno = NULL, *Q_bre = NULL, *Q_bro = NULL;
    double *Q_che = NULL, *Q_cho = NULL, *Q_amp = NULL, *Q_cm  = NULL;
    int     r_cne = pywfs_petal_orth_cols(cn_ev.data, cn_ev.n_rows, npix, K * 4, 1e-4, &Q_cne);
    int     r_cno = pywfs_petal_orth_cols(cn_od.data, cn_od.n_rows, npix, K * 4, 1e-4, &Q_cno);
    int     r_bre = pywfs_petal_orth_cols(br_ev.data, br_ev.n_rows, npix, K * 3, 1e-4, &Q_bre);
    int     r_bro = pywfs_petal_orth_cols(br_od.data, br_od.n_rows, npix, K * 3, 1e-4, &Q_bro);
    int     r_che = pywfs_petal_orth_cols(ch_ev.data, ch_ev.n_rows, npix, 8, 1e-4, &Q_che);
    int     r_cho = pywfs_petal_orth_cols(ch_od.data, ch_od.n_rows, npix, 8, 1e-4, &Q_cho);
    int     r_amp = pywfs_petal_orth_cols(amp_rb.data, amp_rb.n_rows, npix, K + 10, 1e-3, &Q_amp);
    int     r_cm  = 0;

    rb_free(&cn_ev);
    rb_free(&cn_od);
    rb_free(&br_ev);
    rb_free(&br_od);
    rb_free(&ch_ev);
    rb_free(&ch_od);
    rb_free(&amp_rb);

    /* Optional Stage-1 linear AO mode subspace CMmodesWFS[:k_cm] */
    if (p_incmwfs[0] != '\0')
    {
        int     cx = 0, cy = 0, cz = 0;
        double *cm_wfs = pywfs_cal_load_array_f64(p_incmwfs, &cx, &cy, &cz);
        if (cm_wfs != NULL && cx == n_cam && cy == n_cam && cz > 0)
        {
            int k_cm = (int) (0.60 * (double) cz);
            if (k_cm < 64) k_cm = 64;
            if (k_cm > 1024) k_cm = 1024;
            if (k_cm > cz) k_cm = cz;
            for (int m = 0; m < k_cm; m++)
            {
                double *rm = cm_wfs + (size_t) m * npix;
                for (size_t i = 0; i < npix; i++) rm[i] *= msk[i];
            }
            r_cm = pywfs_petal_orth_cols(cm_wfs, k_cm, npix, k_cm, 1e-5, &Q_cm);
        }
        free(cm_wfs);
    }

    /* 6. Build generic Even matched-filter bank W_ev [K_ev x npix] + exact response R_ev [K_ev x K] */
    row_bank_t nev_rb;
    rb_init(&nev_rb, npix, 64);
    /* Project out centrosymmetric all-spider halo (sum_p ev_p) and any antipodal pair sums
     * (ev_p[u] + ev_p[v] where |Delta_ang - pi| < 23 deg) when K >= 3, eliminating radial
     * defocus AND astigmatic/elliptical seeing halos generically on any even-K pupil. */
    if (K >= 3)
    {
        memset(tmp_v, 0, npix * sizeof(double));
        for (int p = 0; p < K; p++)
            for (size_t i = 0; i < npix; i++) tmp_v[i] += ev_p[(size_t) p * npix + i];
        rb_push(&nev_rb, tmp_v);

        for (int u = 0; u < K; u++)
        {
            for (int v = u + 1; v < K; v++)
            {
                if (fabs(cos(g.ang[u] - g.ang[v]) + 1.0) < 0.08)
                {
                    for (size_t i = 0; i < npix; i++)
                        tmp_v[i] = ev_p[(size_t) u * npix + i] + ev_p[(size_t) v * npix + i];
                    rb_push(&nev_rb, tmp_v);
                }
            }
        }
    }
    rb_push_block(&nev_rb, lin_p, K);
    rb_push_block(&nev_rb, od_p, K);
    rb_push_block(&nev_rb, Q_cne, r_cne);
    rb_push_block(&nev_rb, Q_cno, r_cno);
    rb_push_block(&nev_rb, Q_bre, r_bre);
    rb_push_block(&nev_rb, Q_bro, r_bro);
    rb_push_block(&nev_rb, Q_che, r_che);
    rb_push_block(&nev_rb, Q_cho, r_cho);
    rb_push_block(&nev_rb, Q_amp, r_amp);
    rb_push(&nev_rb, msk);
    for (size_t i = 0; i < npix; i++) tmp_v[i] = wfsref[i] * msk[i];
    rb_push(&nev_rb, tmp_v);

    double *Q_nev = NULL;
    int     r_nev = pywfs_petal_orth_cols(nev_rb.data, nev_rb.n_rows, npix, 0, 1e-8, &Q_nev);
    rb_free(&nev_rb);

    double *ev_clean = (double *) malloc((size_t) K * npix * sizeof(double));
    memcpy(ev_clean, ev_p, (size_t) K * npix * sizeof(double));
    for (int p = 0; p < K; p++) proj_out_orth(ev_clean + (size_t) p * npix, npix, Q_nev, r_nev);

    /* SVD / Gram eigen-basis of cleaned K even templates -> rank K_ev (1..K) */
    double *G_ev = (double *) calloc((size_t) K * (size_t) K, sizeof(double));
    double *s_ev = (double *) calloc((size_t) K, sizeof(double));
    cblas_dsyrk(CblasRowMajor, CblasUpper, CblasNoTrans, K, (int) npix, 1.0, ev_clean, (int) npix,
                0.0, G_ev, K);
    (void) LAPACKE_dsyevd(LAPACK_ROW_MAJOR, 'V', 'U', (lapack_int) K, G_ev, (lapack_int) K, s_ev);

    double smax_ev = (s_ev[K - 1] > 0.0) ? s_ev[K - 1] : 0.0;
    int    K_ev    = 0;
    for (int i = K - 1; i >= 0; i--)
    {
        if (s_ev[i] > 0.02 * smax_ev) K_ev++; /* singular value > 0.14 * s_max */
    }
    if (K_ev < 1) K_ev = 1;

    /* W_ev [K_ev x npix]: row r = (1 / s_r) * sum_p U[p, col_r] * ev_clean[p, :]
     * Notice: W_ev @ ev_p^T has exact response matrix R_ev [K_ev x K] = U_top^T!
     * Normalize each row so max_p |R_ev[r, p]| == 1.0 (before / g_opt_eff). */
    double  g_opt_eff = (p_gopt < 0.25) ? 0.25 : ((p_gopt > 2.0) ? 2.0 : p_gopt);
    double *W_ev      = (double *) calloc((size_t) K_ev * npix, sizeof(double));
    double *R_ev      = (double *) calloc((size_t) K_ev * (size_t) K, sizeof(double));

    for (int r = 0; r < K_ev; r++)
    {
        int     col = K - 1 - r;
        double  evl = (s_ev[col] > 1e-30) ? s_ev[col] : 1.0;
        double *wr  = W_ev + (size_t) r * npix;
        for (int p = 0; p < K; p++)
        {
            double u = G_ev[(size_t) p * (size_t) K + (size_t) col] / evl;
            cblas_daxpy((int) npix, u, ev_clean + (size_t) p * npix, 1, wr, 1);
        }
        /* Compute raw response against sharp +1w ev_p[0..K-1] & normalize peak magnitude to 1.0 */
        double rmax = 0.0;
        for (int p = 0; p < K; p++)
        {
            double resp = cblas_ddot((int) npix, wr, 1, ev_p + (size_t) p * npix, 1);
            R_ev[(size_t) r * (size_t) K + (size_t) p] = resp;
            if (fabs(resp) > rmax) rmax = fabs(resp);
        }
        if (rmax > 1e-18)
        {
            for (size_t i = 0; i < npix; i++) wr[i] /= rmax;
            for (int p = 0; p < K; p++) R_ev[(size_t) r * (size_t) K + (size_t) p] /= rmax;
        }
        /* Apply 1 / g_opt_eff scaling to W_ev (R_ev stays in unit-wave calibrated coordinates!) */
        for (size_t i = 0; i < npix; i++) wr[i] /= g_opt_eff;
    }
    free(G_ev);
    free(s_ev);
    free(ev_clean);
    free(Q_nev);

    /* 7. Build generic AO-orthogonal Odd chromatic-sign bank W_od [K x npix] + R_od [K x K] */
    row_bank_t nod_rb;
    rb_init(&nod_rb, npix, 64);
    rb_push_block(&nod_rb, ev_p, K);
    rb_push_block(&nod_rb, lin_p, K);
    rb_push_block(&nod_rb, Q_bre, r_bre);
    rb_push_block(&nod_rb, Q_bro, r_bro);
    rb_push_block(&nod_rb, Q_cne, r_cne);
    rb_push_block(&nod_rb, Q_cno, r_cno);
    rb_push_block(&nod_rb, Q_che, r_che);
    rb_push_block(&nod_rb, Q_cho, r_cho);
    rb_push_block(&nod_rb, Q_amp, r_amp);
    rb_push(&nod_rb, msk);
    for (size_t i = 0; i < npix; i++) tmp_v[i] = wfsref[i] * msk[i];
    rb_push(&nod_rb, tmp_v);

    double *Q_nod = NULL;
    int     r_nod = extend_orth_rows(Q_cm, r_cm, nod_rb.data, nod_rb.n_rows, npix, 1e-8, &Q_nod);
    rb_free(&nod_rb);

    double *W_od     = (double *) calloc((size_t) K * npix, sizeof(double));
    double *R_od     = (double *) calloc((size_t) K * (size_t) K, sizeof(double));
    double  min_onrm = 1e9;
    for (int p = 0; p < K; p++)
    {
        double *wp = W_od + (size_t) p * npix;
        memcpy(wp, od_p + (size_t) p * npix, npix * sizeof(double));
        proj_out_orth(wp, npix, Q_nod, r_nod);
        double nrm = cblas_dnrm2((int) npix, wp, 1);
        if (nrm < min_onrm) min_onrm = nrm;
        if (nrm > 1e-12)
        {
            double inv = 1.0 / (nrm * nrm * g_opt_eff);
            for (size_t i = 0; i < npix; i++) wp[i] *= inv;
        }
        else
        {
            memset(wp, 0, npix * sizeof(double));
        }
    }
    for (int q = 0; q < K; q++)
    {
        for (int p = 0; p < K; p++)
        {
            R_od[(size_t) q * (size_t) K + (size_t) p] =
                g_opt_eff *
                cblas_ddot((int) npix, W_od + (size_t) q * npix, 1, od_p + (size_t) p * npix, 1);
        }
    }
    free(Q_nod);

    /* Stack W_all [(K_ev + K) x npix] */
    const int n_rows_M = K_ev + K;
    double   *W_all    = (double *) malloc((size_t) n_rows_M * npix * sizeof(double));
    memcpy(W_all, W_ev, (size_t) K_ev * npix * sizeof(double));
    memcpy(W_all + (size_t) K_ev * npix, W_od, (size_t) K * npix * sizeof(double));

    /* Optional secondary DM2 Vernier projector [K x (dmx2*dmy2)] */
    int     dmx2 = 0, dmy2 = 0, dm2_z = 0;
    double *v2_proj = NULL;
    if (p_indm2[0] != '\0')
    {
        double *dm2_in = pywfs_cal_load_array_f64(p_indm2, &dmx2, &dmy2, &dm2_z);
        free(dm2_in);
        if (dmx2 >= 4 && dmy2 >= 4)
        {
            double v2_step_opd = p_eq_um;
            if (p_lam_v2_um > 1e-6)
            {
                v2_step_opd = p_eq_um - round(p_eq_um / p_lam_v2_um) * p_lam_v2_um;
            }
            v2_proj = (double *) calloc((size_t) K * (size_t) (dmx2 * dmy2), sizeof(double));
            if (pywfs_petal_build_dm_projector(&g, pup_amp, dmx2, dmy2, p_dm2_diam, p_dm2_if, 0.0,
                                               0.0, 1, v2_step_opd, p_refl_scale, 1, 1, v2_proj) != 0)
            {
                free(v2_proj);
                v2_proj = NULL;
            }
        }
    }

    int use_sign_rec = (fabs(p_chrom_sep) > 1e-4 && min_onrm > 1e-5) ? 1 : 0;

    /* 8. Write generic FITS bundle + petal_meta.json */
    int err = pywfs_cal_mkdir_p(p_outdir);
    if (err == 0)
    {
        snprintf(path, sizeof(path), "%s/petal_wfs_M.fits", p_outdir);
        err |= pywfs_cal_save_fits_f32(path, W_all, (int) npix, n_rows_M);
        snprintf(path, sizeof(path), "%s/petal_resp_ev.fits", p_outdir);
        err |= pywfs_cal_save_fits_f32(path, R_ev, K, K_ev);
        snprintf(path, sizeof(path), "%s/petal_resp_od.fits", p_outdir);
        err |= pywfs_cal_save_fits_f32(path, R_od, K, K);
        snprintf(path, sizeof(path), "%s/petal_dm_modes.fits", p_outdir);
        err |= pywfs_cal_save_fits_f32_3d(path, dm_modes, dmx, dmy, K);
        snprintf(path, sizeof(path), "%s/petal_off_M.fits", p_outdir);
        err |= pywfs_cal_save_fits_f32(path, off_proj, n_act, K);
        if (v2_proj != NULL)
        {
            snprintf(path, sizeof(path), "%s/petal_v2_M.fits", p_outdir);
            err |= pywfs_cal_save_fits_f32(path, v2_proj, dmx2 * dmy2, K);
        }
        snprintf(path, sizeof(path), "%s/petal_islands.fits", p_outdir);
        err |= pywfs_cal_save_fits_u8(path, g.isl_map, n_wf, n_wf);
        snprintf(path, sizeof(path), "%s/petal_voronoi.fits", p_outdir);
        err |= pywfs_cal_save_fits_u8(path, g.vor_map, n_wf, n_wf);

        /* Save discovered spider edge list [2 x n_edges] as f32 pairs (u, v) */
        if (g.n_edges > 0)
        {
            double *ebuf = (double *) malloc((size_t) g.n_edges * 2u * sizeof(double));
            for (int e = 0; e < g.n_edges; e++)
            {
                ebuf[2 * e + 0] = (double) g.edge_u[e];
                ebuf[2 * e + 1] = (double) g.edge_v[e];
            }
            snprintf(path, sizeof(path), "%s/petal_edges.fits", p_outdir);
            err |= pywfs_cal_save_fits_f32(path, ebuf, 2, g.n_edges);
            free(ebuf);
        }
    }

    clock_gettime(CLOCK_MONOTONIC, &ts1);
    double dt_s = (double) (ts1.tv_sec - ts0.tv_sec) + 1e-9 * (double) (ts1.tv_nsec - ts0.tv_nsec);

    snprintf(path, sizeof(path), "%s/petal_meta.json", p_outdir);
    FILE *mfp = fopen(path, "w");
    if (mfp != NULL)
    {
        fprintf(mfp,
                "{\n"
                "  \"unit\": \"cacao-fpsexec-pywfspetalcal\",\n"
                "  \"n_islands\": %d,\n"
                "  \"n_edges\": %d,\n"
                "  \"k_ev\": %d,\n"
                "  \"n_cam\": %d,\n"
                "  \"dmx\": %d,\n"
                "  \"dmy\": %d,\n"
                "  \"has_v2\": %d,\n"
                "  \"lambda_um\": %.6f,\n"
                "  \"bw_frac\": %.4f,\n"
                "  \"n_lam\": %d,\n"
                "  \"chrom_sep\": %.6f,\n"
                "  \"mod_rad_ld\": %.3f,\n"
                "  \"p_eq_um\": %.6f,\n"
                "  \"g_opt_scale\": %.4f,\n"
                "  \"wfsref_corr\": %.6f,\n"
                "  \"min_od_clean_norm\": %.4e,\n"
                "  \"use_sign_recommended\": %d,\n"
                "  \"nuis_ranks\": {\"cn_ev\": %d, \"cn_od\": %d, \"br_ev\": %d, \"br_od\": %d, "
                "\"ch_ev\": %d, \"ch_od\": %d, \"amp\": %d, \"cm_wfs\": %d},\n"
                "  \"calib_sec\": %.3f\n"
                "}\n",
                K, g.n_edges, K_ev, n_cam, dmx, dmy, (v2_proj != NULL) ? 1 : 0, poly.lam0,
                p_bw_frac, poly.n_lam, p_chrom_sep, p_mod_rad, p_eq_um, g_opt_eff, wref_corr,
                min_onrm, use_sign_rec, r_cne, r_cno, r_bre, r_bro, r_che, r_cho, r_amp, r_cm,
                dt_s);
        fclose(mfp);
    }

    o_n_islands = (uint32_t) K;
    o_n_edges   = (uint32_t) g.n_edges;
    o_k_ev      = (uint32_t) K_ev;
    o_use_sign  = (uint32_t) use_sign_rec;
    o_p_eq_um   = (float) p_eq_um;
    o_wref_corr = (float) wref_corr;
    o_cal_sec   = (float) dt_s;
    if (dcfpsptr != NULL)
    {
        fpsresync_modvar_to_fps(dcfpsptr, dcfpsbindings, dcfpsnbindings);
    }

    printf("[pyWFSpetalcal] Calibrated in %.2fs | K=%d islands, M=%d spider edges, K_ev=%d | "
           "p_eq=%.2f nm | wref_corr=%.6f | g_opt=%.3f | use_sign_rec=%d (min_od=%.2e) -> %s\n",
           dt_s, K, g.n_edges, K_ev, 1000.0 * p_eq_um, wref_corr, g_opt_eff, use_sign_rec, min_onrm,
           p_outdir);

    free(v2_proj);
    free(W_all);
    free(W_ev);
    free(R_ev);
    free(W_od);
    free(R_od);
    free(Q_cne);
    free(Q_cno);
    free(Q_bre);
    free(Q_bro);
    free(Q_che);
    free(Q_cho);
    free(Q_amp);
    free(Q_cm);
    free(ev_p);
    free(od_p);
    free(lin_p);
    free(opd);
    free(ip);
    free(im);
    free(tmp_v);
    free(st_idx);
    free(st_w);
    free(st_cnt);
    free(act_yx);
    free(dm_modes);
    free(off_proj);
    free(cm_dm);
    free(zero_opd);
    free(raw_tmp);
    free(ref_unit);
    free(ref_n);
    pywfs_poly_free(&poly);
    pywfs_island_graph_free(&g);
    free(pup_amp);
    free(pg_f);
    free(wfsref);
    free(msk);

    DEBUG_TRACE_FEXIT();
    return (err == 0) ? RETURN_SUCCESS : RETURN_FAILURE;
}

const MILK_RUNNABLE runnable_pyramidWFStools_pyWFSpetalcal = {
    .kind = MILK_RUNNABLE_FPS,
    .app  = { .fps_name         = "pyWFSpetalcal",
              .cmdkey           = "pyWFSpetalcal",
              .description      = "Generic K-island polychromatic PyWFS petal-unwrap calibrator",
              .description_long = "Pupil-agnostic C17/FFTW3f/LAPACKE calibrator for broadband "
                                  "integer-wave petal unwrapping (`cacao-fpsexec-pywfspetal`). "
                                  "Auto-discovers any K-island Voronoi spider graph (2..32), builds "
                                  "DM petal modes and nuisance-orthogonal Even/Odd matched filters." },
    .srcfile = __FILE__,
    MILK_PARAMS_REF(pyWFSpetalcal),
    .compute = pyWFSpetalcal_compute,
};
EXPORT_FPSEXEC(cacao, "pywfspetalcal", runnable_pyramidWFStools_pyWFSpetalcal);
