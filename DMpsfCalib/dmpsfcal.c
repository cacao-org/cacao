// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

// MILK_CMAKE_REQUEST_BLAS
// MILK_CMAKE_MANDATE_LAPACKE
// MILK_CMAKE_REQUEST_CFITSIO

/**
 * @file    dmpsfcal.c
 * @brief   Joint DM calibration solver from synchronized DM and focal-plane PSF telemetry
 *
 * Calibrates DM-to-focal-plane affine geometry M, PSF center s0, DM-to-pupil offset rc,
 * oversampled entrance pupil amplitude A(r), static NCPA OPD0(r), DM influence function h_IF,
 * and global + 2D per-actuator gain map g_ij (with Cramér-Rao uncertainties & dead-actuator flags)
 * anchored to user-specified camera effective wavelength lambda_um.
 *
 * Supports iterative multi-pass refinement via .incaldir (with atomic in-place .outcaldir == .incaldir
 * updates, cumulative multi-session fusion or Fisher-prior warm-start, and pass history archival).
 */

#ifndef _GNU_SOURCE
#    define _GNU_SOURCE
#endif

#include <limits.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "milk_runnable.h"
#include "milk_blas_lapacke.h"
#include "COREMOD_memory/COREMOD_memory.h"
#include "fps_cli_sync.h"
#include "processinfo.h"

#include "DMpsfCalib.h"
#include "internal/dmpsf_types.h"
#include "internal/dmpsf_physics.h"
#include "internal/dmpsf_mft.h"
#include "internal/dmpsf_io.h"
#include "internal/dmpsf_bootstrap.h"
#include "internal/dmpsf_solver.h"

/* ================================================================
 * 1.  FPS PARAMETERS
 * ============================================================= */

static char     p_tlmdir[FUNCTION_PARAMETER_STRMAXLEN]    = "";
static char     p_incaldir[FUNCTION_PARAMETER_STRMAXLEN]  = "";
static char     p_outcaldir[FUNCTION_PARAMETER_STRMAXLEN] = "./dmpsf_cal";
static double   p_lambda_um                               = 1.65;
static double   p_bw_frac                                 = 0.0;
static double   p_refl_factor                             = 2.0;
static double   p_dm_sign                                 = -1.0;
static uint32_t p_os_per_act                              = 0;
static uint32_t p_n_wf                                    = 0;
static uint32_t p_if_model                                = 0;
static uint32_t p_refine_mode                             = 0;
static double   p_prior_weight                            = 1.0;
static int64_t  p_fit_nonlin                              = 0;
static int64_t  p_fit_per_act                             = 1;
static uint32_t p_nthreads                                = 0;
static uint32_t p_maxiter                                 = 60;
static int64_t  p_verbose                                 = 1;

static float    o_nrmse       = 0.0f;
static float    o_gain_dc     = 0.0f;
static float    o_gain_peak   = 0.0f;
static float    o_if_cx       = 0.0f;
static float    o_if_cy       = 0.0f;
static float    o_med_gerr    = 0.0f;
static uint32_t o_pass_id     = 0;
static uint32_t o_n_illum     = 0;
static uint32_t o_n_dead      = 0;

#define FPS_PARAMS_DMPSFCAL(X)                                                                   \
    X(".tlmdir", p_tlmdir, FPTYPE_STRING, 1, FPFLAG_DEFAULT_INPUT | FPFLAG_PRIMARY_CLI_INPUT,    \
      "input synchronized telemetry dir (or comma-separated multi-session dirs)")                \
    X(".outcaldir", p_outcaldir, FPTYPE_DIRNAME, 1,                                              \
      FPFLAG_DEFAULT_INPUT | FPFLAG_PRIMARY_CLI_INPUT,                                           \
      "output calibration bundle dir (may equal .incaldir for in-place refinement)")             \
    X(".incaldir", p_incaldir, FPTYPE_DIRNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,       \
      "optional prior calibration bundle for warm-start/iterative refinement")                   \
    X(".lambda_um", &p_lambda_um, FPTYPE_FLOAT64, 1, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,    \
      "camera effective wavelength [um]")                                                        \
    X(".bw_frac", &p_bw_frac, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,        \
      "fractional camera bandpass dlambda/lambda (0 = monochromatic)")                           \
    X(".refl_factor", &p_refl_factor, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,\
      "OPD-to-mechanical stroke ratio (2.0 = normal incidence reflective DM)")                     \
    X(".dm_sign", &p_dm_sign, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,        \
      "DM phase sign (-1.0 reflective default, +1.0 inverted)")                                  \
    X(".os_per_act", &p_os_per_act, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,   \
      "oversampled WF pixels per DM actuator pitch (0 = auto >= 4)")                             \
    X(".n_wf", &p_n_wf, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,               \
      "optional fixed internal WF grid size N_p (0 = auto)")                                     \
    X(".if_model", &p_if_model, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,       \
      "IF model: 0=aniso-Gauss 1=super-Gauss 2=biharmonic 3=non-param 2D")                       \
    X(".refine_mode", &p_refine_mode, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT, \
      "refinement mode: 0=cumulative multi-session 1=Fisher-prior warm-start")                   \
    X(".prior_weight", &p_prior_weight, FPTYPE_FLOAT64, 0,                                       \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT, "prior precision weight for refine_mode=1")       \
    X(".fit_nonlin", &p_fit_nonlin, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,    \
      "ON: fit electrostrictive quadratic nonlinearity k_nl")                                    \
    X(".fit_per_act", &p_fit_per_act, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,  \
      "ON: solve 2D per-actuator gain map & Cramér-Rao errors")                                  \
    X(".nthreads", &p_nthreads, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,       \
      "OpenMP solver threads (0 = auto)")                                                        \
    X(".maxiter", &p_maxiter, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,         \
      "L-BFGS max iterations per stage")                                                         \
    X(".verbose", &p_verbose, FPTYPE_INT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,          \
      "diagnostic verbosity (0=quiet, 1=summary, 2=per-iter)")                                   \
    X(".out.nrmse", &o_nrmse, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                          \
      "final normalized PSF fit RMSE")                                                           \
    X(".out.gain_dc", &o_gain_dc, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                      \
      "calibrated DC/piston optical gain [um OPD / cmd]")                                        \
    X(".out.gain_peak", &o_gain_peak, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                  \
      "calibrated single-actuator peak optical gain [um OPD / cmd]")                             \
    X(".out.if_cx", &o_if_cx, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                          \
      "fitted influence function X nearest-neighbor coupling")                                   \
    X(".out.if_cy", &o_if_cy, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                          \
      "fitted influence function Y nearest-neighbor coupling")                                   \
    X(".out.med_gerr", &o_med_gerr, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                    \
      "median illuminated actuator Cramér-Rao 1-sigma gain error [um/cmd]")                      \
    X(".out.pass_id", &o_pass_id, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                       \
      "refinement pass number")                                                                  \
    X(".out.n_illum", &o_n_illum, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                       \
      "number of illuminated actuators")                                                         \
    X(".out.n_dead", &o_n_dead, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                         \
      "number of detected dead/stuck actuators")

MILK_PARAMS_DEFINE(dmpsfcal, FPS_PARAMS_DMPSFCAL);

/* ================================================================
 * 2.  Multi-Session Directory Manifest Helper
 * ============================================================= */

static void dmpsf_add_unique_dir(
    char        list[][DMPSF_PATH_MAX],
    uint32_t   *count,
    const char *raw_dir)
{
    if (!raw_dir || raw_dir[0] == '\0' || *count >= DMPSF_MAX_SESS)
    {
        return;
    }
    char        resolved[PATH_MAX];
    const char *cand = (realpath(raw_dir, resolved) != NULL) ? resolved : raw_dir;
    for (uint32_t i = 0; i < *count; i++)
    {
        if (strcmp(list[i], cand) == 0)
        {
            return;
        }
    }
    snprintf(list[*count], DMPSF_PATH_MAX, "%s", cand);
    (*count)++;
}

/* ================================================================
 * 3.  COMPUTE ENTRY POINT
 * ============================================================= */

static errno_t dmpsfcal_compute(const MILK_RUNNABLE *self)
{
    DEBUG_TRACE_FSTART();
    errno_t ret = RETURN_SUCCESS;

    MILK_PROCINFO_INIT(self)
    MILK_PROCINFO_LOOPSTART(self)
    {
        char     dir_list[DMPSF_MAX_SESS][DMPSF_PATH_MAX];
        uint32_t n_dirs = 0;

        /* In cumulative refinement mode (0), prepend accessible prior telemetry dirs from .incaldir */
        if (p_incaldir[0] != '\0' && p_refine_mode == 0u)
        {
            char p_meta[DMPSF_PATH_MAX];
            snprintf(p_meta, sizeof(p_meta), "%s/cal_meta.json", p_incaldir);
            char *txt = dmpsf_read_text_file(p_meta);
            if (txt)
            {
                char     prev_dirs[DMPSF_MAX_SESS][DMPSF_PATH_MAX];
                uint32_t n_prev = 0;
                dmpsf_json_find_str_array(txt, "tlm_dirs", prev_dirs, DMPSF_MAX_SESS, &n_prev);
                for (uint32_t i = 0; i < n_prev; i++)
                {
                    char p_chk[DMPSF_PATH_MAX];
                    snprintf(p_chk, sizeof(p_chk), "%s/dm_cube.fits", prev_dirs[i]);
                    if (dmpsf_file_exists(p_chk))
                    {
                        dmpsf_add_unique_dir(dir_list, &n_dirs, prev_dirs[i]);
                    }
                }
                free(txt);
            }
        }

        /* Parse comma-separated .tlmdir entries */
        char tlm_copy[FUNCTION_PARAMETER_STRMAXLEN];
        snprintf(tlm_copy, sizeof(tlm_copy), "%s", p_tlmdir);
        char *tok = strtok(tlm_copy, ",");
        while (tok != NULL)
        {
            while (*tok == ' ' || *tok == '\t') tok++;
            dmpsf_add_unique_dir(dir_list, &n_dirs, tok);
            tok = strtok(NULL, ",");
        }

        if (n_dirs == 0u)
        {
            fprintf(stderr, "[dmpsfcal] ERROR: no telemetry directories specified in .tlmdir\n");
            ret           = RETURN_FAILURE;
            processloopOK = 0;
            break;
        }

        dmpsf_tlm_t *sessions = (dmpsf_tlm_t *) calloc(n_dirs, sizeof(dmpsf_tlm_t));
        uint32_t     n_loaded = 0;
        for (uint32_t i = 0; i < n_dirs; i++)
        {
            if (dmpsf_tlm_load_dir(dir_list[i], &sessions[n_loaded]) == 0)
            {
                n_loaded++;
            }
        }
        if (n_loaded == 0u)
        {
            fprintf(stderr, "[dmpsfcal] ERROR: failed to load any telemetry session\n");
            free(sessions);
            ret           = RETURN_FAILURE;
            processloopOK = 0;
            break;
        }

        dmpsf_solve_cfg_t cfg;
        memset(&cfg, 0, sizeof(cfg));
        cfg.lambda_um    = p_lambda_um;
        cfg.bw_frac      = p_bw_frac;
        cfg.refl_factor  = p_refl_factor;
        cfg.dm_sign      = p_dm_sign;
        cfg.os_per_act   = p_os_per_act;
        cfg.n_wf         = p_n_wf;
        cfg.if_model     = (int32_t) p_if_model;
        cfg.refine_mode  = (int32_t) p_refine_mode;
        cfg.prior_weight = p_prior_weight;
        cfg.fit_nonlin   = (p_fit_nonlin != 0) ? 1 : 0;
        cfg.fit_per_act  = (p_fit_per_act != 0) ? 1 : 0;
        cfg.nthreads     = (int32_t) p_nthreads;
        cfg.max_iter_3a  = (int32_t) p_maxiter;
        cfg.max_iter_3b  = (int32_t) p_maxiter;
        cfg.max_iter_4   = (int32_t) ((p_maxiter * 4u) / 3u);
        cfg.verbose      = (int32_t) p_verbose;

        dmpsf_model_t     model;
        dmpsf_cal_stats_t stats;
        dmpsf_cal_stats_t prev_stats;
        int               had_prev = 0;

        int rc = dmpsf_solve_phase1(sessions, n_loaded, &cfg, p_incaldir,
                                    &model, &stats, &prev_stats, &had_prev);
        if (rc != 0)
        {
            fprintf(stderr, "[dmpsfcal] ERROR: solver failed (rc=%d)\n", rc);
            for (uint32_t i = 0; i < n_loaded; i++) dmpsf_tlm_free(&sessions[i]);
            free(sessions);
            ret           = RETURN_FAILURE;
            processloopOK = 0;
            break;
        }

        if (dmpsf_cal_save_atomic(p_outcaldir, &model, &stats, had_prev ? &prev_stats : NULL) != 0)
        {
            fprintf(stderr, "[dmpsfcal] ERROR: failed to save calibration bundle to '%s'\n",
                    p_outcaldir);
            dmpsf_model_free(&model);
            for (uint32_t i = 0; i < n_loaded; i++) dmpsf_tlm_free(&sessions[i]);
            free(sessions);
            ret           = RETURN_FAILURE;
            processloopOK = 0;
            break;
        }

        o_nrmse     = (float) stats.nrmse;
        o_gain_dc   = (float) stats.gamma_dc;
        o_gain_peak = (float) stats.gamma_peak;
        o_if_cx     = (float) stats.if_cx;
        o_if_cy     = (float) stats.if_cy;
        o_med_gerr  = (float) stats.med_gain_err;
        o_pass_id   = stats.pass_id;
        o_n_illum   = stats.n_illum;
        o_n_dead    = stats.n_dead;

        if (p_verbose > 0)
        {
            printf("[dmpsfcal] PASS %u saved to '%s': NRMSE=%.5f M=[%.3f,%.3f;%.3f,%.3f] "
                   "s0=(%.3f,%.3f) rc=(%.3f,%.3f) IF_c=(%.4f,%.4f) "
                   "g_DC=%.4f um/cmd (peak=%.4f, med_err=%.4f) illum=%u dead=%u\n",
                   stats.pass_id, p_outcaldir, stats.nrmse,
                   model.M[0], model.M[1], model.M[2], model.M[3],
                   model.s0_x, model.s0_y, model.rc_x, model.rc_y,
                   stats.if_cx, stats.if_cy, stats.gamma_dc, stats.gamma_peak,
                   stats.med_gain_err, stats.n_illum, stats.n_dead);
        }

        dmpsf_model_free(&model);
        for (uint32_t i = 0; i < n_loaded; i++) dmpsf_tlm_free(&sessions[i]);
        free(sessions);
        processloopOK = 0;
    }
    MILK_PROCINFO_END(self)

    if (dcfpsptr != NULL)
    {
        fpsresync_modvar_to_fps(dcfpsptr, dcfpsbindings, dcfpsnbindings);
    }

    DEBUG_TRACE_FEXIT();
    return ret;
}

const MILK_RUNNABLE runnable_DMpsfCalib_dmpsfcal = {
    .kind    = MILK_RUNNABLE_FPS,
    .app     = { .fps_name         = "dmpsfcal",
                 .cmdkey           = "dmpsfcal",
                 .description      = "Joint DM calibration solver from synchronized DM+PSF telemetry",
                 .description_long = "Calibrates DM-to-focal-plane affine geometry, pupil amplitude, "
                                     "static NCPA, influence function, and global/per-actuator gain "
                                     "from synchronized DM and linear PSF telemetry with multi-pass "
                                     "refinement." },
    .srcfile = __FILE__,
    MILK_PARAMS_REF(dmpsfcal),
    .compute = dmpsfcal_compute,
};
EXPORT_FPSEXEC(cacao, "dmpsfcal", runnable_DMpsfCalib_dmpsfcal);
