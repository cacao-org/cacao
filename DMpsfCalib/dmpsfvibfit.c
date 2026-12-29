// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

// MILK_CMAKE_REQUEST_CFITSIO
// MILK_CMAKE_MANDATE_LAPACKE
// MILK_CMAKE_REQUEST_BLAS

/**
 * @file    dmpsfvibfit.c
 * @brief   Unified Phase-2 stroboscopic DM vibration & thin-plate dispersion identification engine
 *
 * Uses the Phase-1 calibrated optical model (.caldir) to invert focal-plane PSF responses into
 * DM mechanical actuator/modal displacement space for BOTH Phase-2 acquisition paths:
 *   - Mode 2A (.inresp3d_psf from cacao-fpsexec-cacaoac-measdynresp):
 *       Applies exact optical tangent pseudoinverse J_dm^+ at the applied diversity bias to every
 *       time slice of resp3D_psf.fits -> 2D DM surface step-response movie resp3D.fits
 *       [dmx*dmy, N_in, N_t], fits exact exposure-convolved damped oscillators (f0, zeta, tau),
 *       and exports CACAO-compatible resp3D.fits directly for cacao-fpsexec-cacaocc-compdmpreshaper.
 *   - Mode 2B (.sweptdir from dmpsfstrobharm, comma-separated or merged with .invibdir):
 *       Inverts coherent lock-in (Z_re, Z_im) via J_dm^+ and automatically falls back to
 *       nonlinear phase-averaged incoherent speckle-excess inversion when T_exp * f >= 0.45,
 *       fits exposure-aware damped oscillators and thin-plate PDE dispersion (f0, c_m, beta,
 *       gamma_0, gamma_2), extracts 2D spatial eigenmodes vib_modes.fits, and synthesizes a
 *       clean exposure-deconvolved CACAO-compatible resp3D.fits + inmodes.fits.
 *
 * Supports atomic in-place coarse-to-fine refinement (.invibdir == .outvibdir).
 */

#ifndef _GNU_SOURCE
#    define _GNU_SOURCE
#endif

#include <errno.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "milk_runnable.h"
#include "milk_blas_lapacke.h"
#include "COREMOD_memory/COREMOD_memory.h"
#include "fps_cli_sync.h"
#include "processinfo.h"
#include "milk_compiler.h"

#include "DMpsfCalib.h"
#include "internal/dmpsf_types.h"
#include "internal/dmpsf_physics.h"
#include "internal/dmpsf_mft.h"
#include "internal/dmpsf_io.h"
#include "internal/dmpsf_bootstrap.h"
#include "internal/dmpsf_strob.h"

#ifndef M_PI
#    define M_PI 3.14159265358979323846
#endif

/* ================================================================
 * 1.  FPS PARAMETERS
 * ============================================================= */

static char     p_caldir[FUNCTION_PARAMETER_STRMAXLEN]       = "";
static char     p_sweptdir[FUNCTION_PARAMETER_STRMAXLEN]     = "";
static char     p_inresp3d_psf[FUNCTION_PARAMETER_STRMAXLEN] = "";
static char     p_inmodes[FUNCTION_PARAMETER_STRMAXLEN]      = "";
static char     p_biasfits[FUNCTION_PARAMETER_STRMAXLEN]     = "";
static char     p_refpsf[FUNCTION_PARAMETER_STRMAXLEN]       = "";
static char     p_invibdir[FUNCTION_PARAMETER_STRMAXLEN]     = "";
static char     p_outvibdir[FUNCTION_PARAMETER_STRMAXLEN]    = "./dmpsf_vib";

static double   p_texp_us      = -1.0;   /* <0 -> read from sweep / resp3D header */
static double   p_dm_hz        = 4000.0; /* synthesis rate [Hz] for Mode-2B resp3D.fits */
static uint32_t p_resp_nt      = 128;    /* time samples in synthesized Mode-2B resp3D.fits */
static double   p_act_pitch_mm = 1.5;    /* physical actuator pitch [mm] for plate dispersion */
static double   p_bias_defoc   = 0.025;  /* defocus coeff [cmd/act^2] if .biasfits empty in Mode 2A */
static double   p_svdlim       = 1.0e-2; /* Tikhonov SVD cutoff for J_dm^+ */
static int64_t  p_verbose      = 1;

static uint32_t o_nmodes_fit = 0;
static float    o_f0_hz      = 0.0f;
static float    o_zeta       = 0.0f;
static float    o_r2         = 0.0f;
static uint32_t o_pass_id    = 0;

#define FPS_PARAMS_DMPSFVIBFIT(X)                                                                  \
    X(".caldir", p_caldir, FPTYPE_DIRNAME, 1, FPFLAG_DEFAULT_INPUT | FPFLAG_PRIMARY_CLI_INPUT,     \
      "Phase-1 DMpsfCalib bundle directory")                                                       \
    X(".outvibdir", p_outvibdir, FPTYPE_DIRNAME, 1,                                                \
      FPFLAG_DEFAULT_INPUT | FPFLAG_PRIMARY_CLI_INPUT, "output Phase-2 vibration bundle directory") \
    X(".sweptdir", p_sweptdir, FPTYPE_DIRNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,         \
      "Mode-2B dmpsfstrobharm sweep directory (or comma-separated list)")                          \
    X(".inresp3d_psf", p_inresp3d_psf, FPTYPE_FITSFILENAME, 0,                                     \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                     \
      "Mode-2A raw PSF resp3D.fits from cacao-fpsexec-cacaoac-measdynresp")                        \
    X(".inmodes", p_inmodes, FPTYPE_FITSFILENAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,      \
      "input DM poke modes 3D FITS [dmx, dmy, N_in] for Mode 2A")                                  \
    X(".biasfits", p_biasfits, FPTYPE_FITSFILENAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,    \
      "optional 2D static bias map [dmx, dmy] applied during Mode 2A")                             \
    X(".refpsf", p_refpsf, FPTYPE_FITSFILENAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,        \
      "optional 2D static reference PSF [camx, camy] at bias for Mode 2A flux scaling")            \
    X(".invibdir", p_invibdir, FPTYPE_DIRNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,         \
      "optional prior vibration bundle to merge prior sweeps with new zoomed sweep")               \
    X(".texp_us", &p_texp_us, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,          \
      "camera exposure time override [us] (<0 = read from telemetry/FITS)")                        \
    X(".dm_hz", &p_dm_hz, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,              \
      "step-response synthesis rate [Hz] for Mode-2B resp3D.fits export")                          \
    X(".resp_nt", &p_resp_nt, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,           \
      "number of time bins in synthesized Mode-2B resp3D.fits")                                    \
    X(".act_pitch_mm", &p_act_pitch_mm, FPTYPE_FLOAT64, 0,                                         \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                     \
      "physical DM actuator pitch [mm] for thin-plate dispersion units")                           \
    X(".bias_defoc", &p_bias_defoc, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,    \
      "fallback defocus diversity coefficient [cmd/act^2] for Mode 2A when .biasfits empty")       \
    X(".svdlim", &p_svdlim, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,            \
      "Tikhonov SVD cutoff for optical PSF-to-DM Jacobian inversion")                              \
    X(".verbose", &p_verbose, FPTYPE_INT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,            \
      "diagnostic verbosity (0=quiet, 1=summary)")                                                 \
    X(".out.nmodes_fit", &o_nmodes_fit, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                   \
      "number of modes with valid resonance fits")                                                 \
    X(".out.f0_hz", &o_f0_hz, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                            \
      "primary detected resonance frequency [Hz]")                                                 \
    X(".out.zeta", &o_zeta, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                              \
      "primary detected damping ratio")                                                            \
    X(".out.r2", &o_r2, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                                  \
      "mean goodness-of-fit R^2")                                                                  \
    X(".out.pass_id", &o_pass_id, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                         \
      "vibration calibration pass index")

MILK_PARAMS_DEFINE(dmpsfvibfit, FPS_PARAMS_DMPSFVIBFIT);

/* ================================================================
 * 2.  Helper: Parse Prior Linked Sweep Dirs & Pass ID from invibdir
 * ============================================================= */

static int vf_read_prior_vib(
    const char *invibdir,
    uint32_t   *pass_id_out,
    char        dirs_out[DMPSF_MAX_SESS][DMPSF_PATH_MAX],
    int         max_dirs)
{
    *pass_id_out = 0;
    if (invibdir == NULL || invibdir[0] == '\0')
    {
        return 0;
    }
    char path[DMPSF_PATH_MAX];
    snprintf(path, sizeof(path), "%s/vib_summary.json", invibdir);
    char *txt = dmpsf_read_text_file(path);
    if (!txt)
    {
        return 0;
    }
    double pid = 0.0;
    if (dmpsf_json_find_double(txt, "pass_id", &pid) == 0 && pid >= 1.0)
    {
        *pass_id_out = (uint32_t) llround(pid);
    }
    int         nd = 0;
    const char *k  = strstr(txt, "\"sweep_dirs\"");
    if (k)
    {
        const char *lb = strchr(k, '[');
        const char *rb = lb ? strchr(lb, ']') : NULL;
        if (lb && rb)
        {
            const char *p = lb + 1;
            while (p < rb && nd < max_dirs)
            {
                const char *q1 = strchr(p, '"');
                if (!q1 || q1 >= rb) break;
                const char *q2 = strchr(q1 + 1, '"');
                if (!q2 || q2 >= rb) break;
                size_t len = (size_t) (q2 - (q1 + 1));
                if (len > 0 && len < DMPSF_PATH_MAX)
                {
                    memcpy(dirs_out[nd], q1 + 1, len);
                    dirs_out[nd][len] = '\0';
                    nd++;
                }
                p = q2 + 1;
            }
        }
    }
    free(txt);
    return nd;
}

static int vf_split_csv_dirs(
    const char *csv,
    char        dirs[DMPSF_MAX_SESS][DMPSF_PATH_MAX],
    int         cur_n,
    int         max_dirs)
{
    if (csv == NULL || csv[0] == '\0')
    {
        return cur_n;
    }
    const char *p = csv;
    while (*p != '\0' && cur_n < max_dirs)
    {
        while (*p == ' ' || *p == ',') p++;
        if (*p == '\0') break;
        const char *e = p;
        while (*e != '\0' && *e != ',') e++;
        size_t len = (size_t) (e - p);
        while (len > 0 && p[len - 1] == ' ') len--;
        if (len > 0 && len < DMPSF_PATH_MAX)
        {
            char cand[DMPSF_PATH_MAX];
            memcpy(cand, p, len);
            cand[len] = '\0';
            /* Resolve symlinks so stored sweep_dirs stay valid after temp links vanish */
            char *resolved = realpath(cand, NULL);
            if (resolved != NULL)
            {
                snprintf(cand, sizeof(cand), "%s", resolved);
                free(resolved);
            }
            /* Deduplicate */
            int dup = 0;
            for (int i = 0; i < cur_n; i++)
            {
                if (strcmp(dirs[i], cand) == 0)
                {
                    dup = 1;
                    break;
                }
            }
            if (!dup)
            {
                snprintf(dirs[cur_n], DMPSF_PATH_MAX, "%s", cand);
                cur_n++;
            }
        }
        p = (*e == ',') ? (e + 1) : e;
    }
    return cur_n;
}

/* ================================================================
 * 3.  Write Atomic Phase-2 Vibration Bundle
 * ============================================================= */

static int vf_write_summary_json(
    const char                 *path,
    uint32_t                    pass_id,
    const char                 *source_mode,
    const dmpsf_vib_mode_fit_t *fits,
    uint32_t                    nmodes,
    const dmpsf_plate_disp_t   *disp,
    char                        sweep_dirs[DMPSF_MAX_SESS][DMPSF_PATH_MAX],
    int                         n_sweep_dirs)
{
    FILE *fp = fopen(path, "w");
    if (!fp)
    {
        return -1;
    }
    fprintf(fp, "{\n");
    fprintf(fp, "  \"pass_id\": %u,\n", pass_id);
    fprintf(fp, "  \"source_mode\": \"%s\",\n", source_mode);
    fprintf(fp, "  \"nmodes\": %u,\n", nmodes);
    fprintf(fp, "  \"modes\": [\n");
    for (uint32_t m = 0; m < nmodes; m++)
    {
        fprintf(fp,
                "    {\"mode\": %d, \"valid\": %d, \"f0_hz\": %.4f, \"zeta\": %.6f, "
                "\"q_factor\": %.4f, \"peak_db\": %.3f, \"dc_gain\": %.5f, \"tau_us\": %.3f, "
                "\"fx\": %.5f, \"fy\": %.5f, \"k_lap\": %.6f, \"r2\": %.6f, "
                "\"n_pts\": %d, \"used_incoherent\": %d}%s\n",
                fits[m].mode_idx, fits[m].valid, fits[m].f0_hz, fits[m].zeta,
                fits[m].q_factor, fits[m].peak_db, fits[m].dc_gain, fits[m].tau_us,
                fits[m].fx, fits[m].fy, fits[m].k_lap, fits[m].r2,
                fits[m].n_pts, fits[m].used_incoherent,
                (m + 1u < nmodes) ? "," : "");
    }
    fprintf(fp, "  ],\n");
    fprintf(fp,
            "  \"plate_dispersion\": {\n"
            "    \"valid\": %d,\n"
            "    \"n_modes_used\": %d,\n"
            "    \"act_pitch_mm\": %.4f,\n"
            "    \"f0_hz\": %.4f,\n"
            "    \"wave_c_ms\": %.5f,\n"
            "    \"bend_beta_m2s\": %.7f,\n"
            "    \"damp_g0\": %.4f,\n"
            "    \"damp_g2\": %.5f,\n"
            "    \"r2_w2\": %.6f,\n"
            "    \"r2_damp\": %.6f\n"
            "  },\n",
            disp->valid, disp->n_modes_used, disp->act_pitch_mm,
            disp->f0_hz, disp->wave_c_ms, disp->bend_beta_m2s,
            disp->damp_g0, disp->damp_g2, disp->r2_w2, disp->r2_damp);
    fprintf(fp, "  \"sweep_dirs\": [");
    for (int i = 0; i < n_sweep_dirs; i++)
    {
        fprintf(fp, "%s\"%s\"", (i > 0) ? ", " : "", sweep_dirs[i]);
    }
    fprintf(fp, "]\n}\n");
    fclose(fp);
    return 0;
}

/* ================================================================
 * 4.  Main Vibration Identification Runnable
 * ============================================================= */

static MILK_HOT errno_t dmpsfvibfit_compute(const MILK_RUNNABLE *self)
{
    if (p_caldir[0] == '\0' || p_outvibdir[0] == '\0')
    {
        fprintf(stderr, "[dmpsfvibfit] ERROR: .caldir and .outvibdir are required\n");
        return RETURN_FAILURE;
    }

    const int has_step = (p_inresp3d_psf[0] != '\0' && strcmp(p_inresp3d_psf, "none") != 0) ? 1 : 0;
    const int has_harm = (p_sweptdir[0] != '\0' && strcmp(p_sweptdir, "none") != 0) ? 1 : 0;
    if (!has_step && !has_harm)
    {
        fprintf(stderr, "[dmpsfvibfit] ERROR: specify either .sweptdir (Mode 2B) or .inresp3d_psf (Mode 2A)\n");
        return RETURN_FAILURE;
    }

    MILK_PROCINFO_INIT(self);

    dmpsf_model_t     model;
    dmpsf_cal_stats_t cstats;
    dmpsf_stencil_t   st;
    dmpsf_mft_ws_t    ws;
    memset(&model, 0, sizeof(model));
    memset(&cstats, 0, sizeof(cstats));
    memset(&st, 0, sizeof(st));
    memset(&ws, 0, sizeof(ws));
    int model_ok = 0, st_ok = 0, ws_ok = 0;

    errno_t ret = RETURN_FAILURE;

    MILK_PROCINFO_LOOPSTART(self);
    {
        /* 1. Peek dimensions from Phase-1 cal_meta.json, allocate model, and load Phase-1 bundle */
        {
            char p_meta[DMPSF_PATH_MAX];
            snprintf(p_meta, sizeof(p_meta), "%s/cal_meta.json", p_caldir);
            char *mtxt = dmpsf_read_text_file(p_meta);
            if (!mtxt)
            {
                fprintf(stderr, "[dmpsfvibfit] ERROR: cannot read '%s'\n", p_meta);
                goto cleanup;
            }
            double vdmx = 0, vdmy = 0, vnp = 0, vos = 4, vcx = 0, vcy = 0;
            double vlam = 1.65, vbw = 0.0, vnlam = 1, veta = 0.0, vds = -1.0, vrf = 2.0, vifm = 0;
            (void) dmpsf_json_find_double(mtxt, "dmx", &vdmx);
            (void) dmpsf_json_find_double(mtxt, "dmy", &vdmy);
            (void) dmpsf_json_find_double(mtxt, "np", &vnp);
            (void) dmpsf_json_find_double(mtxt, "os_per_act", &vos);
            (void) dmpsf_json_find_double(mtxt, "camx", &vcx);
            (void) dmpsf_json_find_double(mtxt, "camy", &vcy);
            (void) dmpsf_json_find_double(mtxt, "lambda_um", &vlam);
            (void) dmpsf_json_find_double(mtxt, "bw_frac", &vbw);
            (void) dmpsf_json_find_double(mtxt, "nlambda", &vnlam);
            (void) dmpsf_json_find_double(mtxt, "eta0", &veta);
            (void) dmpsf_json_find_double(mtxt, "dm_sign", &vds);
            (void) dmpsf_json_find_double(mtxt, "refl_factor", &vrf);
            (void) dmpsf_json_find_double(mtxt, "if_model", &vifm);
            free(mtxt);

            if (vdmx < 2 || vdmy < 2 || vnp < 8 || vcx < 8 || vcy < 8)
            {
                fprintf(stderr, "[dmpsfvibfit] ERROR: invalid dimensions in '%s'\n", p_meta);
                goto cleanup;
            }
            if (dmpsf_model_alloc(&model, (uint32_t) llround(vdmx), (uint32_t) llround(vdmy),
                                  (uint32_t) llround(vnp), (uint32_t) llround(fmax(vos, 1.0)),
                                  (uint32_t) llround(vcx), (uint32_t) llround(vcy),
                                  vlam, vbw, (uint32_t) llround(fmax(vnlam, 1.0))) != 0)
            {
                fprintf(stderr, "[dmpsfvibfit] ERROR: model allocation failed\n");
                goto cleanup;
            }
            model_ok          = 1;
            model.eta0        = veta;
            model.dm_sign     = vds;
            model.refl_factor = vrf;
            model.ifp.model   = (int32_t) llround(vifm);

            if (dmpsf_cal_load(p_caldir, &model, &cstats) != 0)
            {
                fprintf(stderr, "[dmpsfvibfit] ERROR: cannot load Phase-1 calibration from '%s'\n", p_caldir);
                goto cleanup;
            }
            if (veta > 0.0) model.eta0 = veta;
            model.dm_sign     = vds;
            model.refl_factor = vrf;
            model.ifp.model   = (int32_t) llround(vifm);
            dmpsf_if_prepare(&model.ifp);
        }
        if (dmpsf_stencil_alloc(&st, model.np) != 0 ||
            dmpsf_mft_ws_alloc(&ws, model.np, model.camx, model.camy, model.nlambda, model.nact) != 0)
        {
            goto cleanup;
        }
        st_ok = 1;
        ws_ok = 1;
        dmpsf_stencil_build(&st, &model);

        const uint32_t dmx    = model.dmx;
        const uint32_t dmy    = model.dmy;
        const uint32_t nact   = model.nact;
        const uint32_t camx   = model.camx;
        const uint32_t camy   = model.camy;
        const size_t   npix_c = (size_t) camx * (size_t) camy;

        /* Prior pass metadata & linked sweep dirs */
        uint32_t prev_pass = 0;
        char     sweep_dirs[DMPSF_MAX_SESS][DMPSF_PATH_MAX];
        int      n_sweep_dirs = vf_read_prior_vib(p_invibdir, &prev_pass, sweep_dirs, DMPSF_MAX_SESS);
        const uint32_t pass_id = prev_pass + 1u;

        if (dmpsf_mkdir_p(p_outvibdir) != 0)
        {
            fprintf(stderr, "[dmpsfvibfit] ERROR: cannot create '%s'\n", p_outvibdir);
            goto cleanup;
        }

        /* Archive previous vib_summary.json when refining in-place */
        if (prev_pass > 0u && p_invibdir[0] != '\0')
        {
            char old_sum[DMPSF_PATH_MAX], hist_dir[DMPSF_PATH_MAX], hist_sum[DMPSF_PATH_MAX];
            snprintf(old_sum, sizeof(old_sum), "%s/vib_summary.json", p_invibdir);
            snprintf(hist_dir, sizeof(hist_dir), "%s/history/pass_%04u", p_outvibdir, prev_pass);
            snprintf(hist_sum, sizeof(hist_sum), "%s/vib_summary.json", hist_dir);
            if (dmpsf_file_exists(old_sum) && dmpsf_mkdir_p(hist_dir) == 0)
            {
                char *old_txt = dmpsf_read_text_file(old_sum);
                if (old_txt)
                {
                    FILE *hf = fopen(hist_sum, "w");
                    if (hf)
                    {
                        fputs(old_txt, hf);
                        fclose(hf);
                    }
                    free(old_txt);
                }
            }
        }

        dmpsf_vib_mode_fit_t fits[DMPSF_VIB_MAX_MODES];
        memset(fits, 0, sizeof(fits));
        dmpsf_plate_disp_t disp;
        memset(&disp, 0, sizeof(disp));

        /* ============================================================
         * PATH A: Mode 2A — Invert raw PSF resp3D_psf.fits from cacaoac-measdynresp
         * ========================================================= */
        if (has_step && !has_harm)
        {
            float             *r3_psf = NULL;
            dmpsf_resp3d_hdr_t hdr;
            if (dmpsf_read_resp3d_fits(p_inresp3d_psf, &r3_psf, &hdr) != 0)
            {
                fprintf(stderr, "[dmpsfvibfit] ERROR: failed to read '%s'\n", p_inresp3d_psf);
                goto cleanup;
            }
            if (hdr.n_out != (uint32_t) npix_c)
            {
                fprintf(stderr, "[dmpsfvibfit] ERROR: resp3D_psf N_out=%u != cam pixels %zu\n",
                        hdr.n_out, npix_c);
                free(r3_psf);
                goto cleanup;
            }
            const uint32_t n_in = hdr.n_in;
            const uint32_t n_t  = hdr.n_t;
            const uint32_t q0   = (hdr.q0_bin < n_t) ? hdr.q0_bin : 0u;
            const double   dt   = (hdr.dt_sec > 0.0) ? hdr.dt_sec : 2.5e-4;
            const double   texp = (p_texp_us >= 0.0)
                                      ? (p_texp_us * 1.0e-6)
                                      : ((hdr.wfsdt > 0.0) ? hdr.wfsdt : 0.0);

            float *inmodes = NULL;
            if (p_inmodes[0] != '\0' && strcmp(p_inmodes, "none") != 0)
            {
                int  na = 0;
                long ax[3] = { 1, 1, 1 };
                if (dmpsf_fits_read_f32(p_inmodes, &inmodes, &na, ax) != 0 ||
                    (uint32_t) ax[0] != dmx || (uint32_t) ax[1] != dmy || (uint32_t) ax[2] != n_in)
                {
                    fprintf(stderr, "[dmpsfvibfit] ERROR: .inmodes mismatch for Mode 2A\n");
                    free(r3_psf);
                    free(inmodes);
                    goto cleanup;
                }
            }
            else
            {
                fprintf(stderr, "[dmpsfvibfit] ERROR: .inmodes is required for Mode 2A (.inresp3d_psf)\n");
                free(r3_psf);
                goto cleanup;
            }

            float *u_bias = (float *) calloc(nact, sizeof(float));
            if (p_biasfits[0] != '\0' && strcmp(p_biasfits, "none") != 0)
            {
                float *bf = NULL;
                int    na = 0;
                long   ax[3] = { 1, 1, 1 };
                if (dmpsf_fits_read_f32(p_biasfits, &bf, &na, ax) == 0 &&
                    (size_t) ax[0] * (size_t) ax[1] == (size_t) nact)
                {
                    memcpy(u_bias, bf, nact * sizeof(float));
                }
                free(bf);
            }
            else if (fabs(p_bias_defoc) > 1.0e-9)
            {
                const double cx = 0.5 * (double) (dmx - 1u);
                const double cy = 0.5 * (double) (dmy - 1u);
                double       r2m = 0.0;
                for (uint32_t iy = 0; iy < dmy; iy++)
                    for (uint32_t ix = 0; ix < dmx; ix++)
                        r2m += ((double) ix - cx) * ((double) ix - cx) +
                               ((double) iy - cy) * ((double) iy - cy);
                r2m /= (double) nact;
                for (uint32_t iy = 0; iy < dmy; iy++)
                    for (uint32_t ix = 0; ix < dmx; ix++)
                        u_bias[iy * dmx + ix] =
                            (float) (p_bias_defoc * ((((double) ix - cx) * ((double) ix - cx) +
                                                      ((double) iy - cy) * ((double) iy - cy)) - r2m));
            }

            float *ref_psf = NULL;
            if (p_refpsf[0] != '\0' && strcmp(p_refpsf, "none") != 0)
            {
                int  na = 0;
                long ax[3] = { 1, 1, 1 };
                if (dmpsf_fits_read_f32(p_refpsf, &ref_psf, &na, ax) != 0 ||
                    (size_t) ax[0] * (size_t) ax[1] != npix_c)
                {
                    free(ref_psf);
                    ref_psf = NULL;
                }
            }

            dmpsf_strob_jac_t jac;
            if (dmpsf_strob_build_jacobian(&model, &st, &ws, u_bias, ref_psf, inmodes, n_in,
                                           p_svdlim, 1, &jac) != 0)
            {
                free(r3_psf); free(inmodes); free(u_bias); free(ref_psf);
                goto cleanup;
            }

            /* Invert every time slice t of resp3D_psf -> DM surface resp3D [nact, n_in, n_t] */
            float  *r3_dm    = (float *) calloc((size_t) nact * n_in * n_t, sizeof(float));
            double *s_modal  = (double *) calloc((size_t) n_in * n_t, sizeof(double));
            double *t_arr    = (double *) calloc(n_t, sizeof(double));
            double *di_buf   = (double *) calloc(npix_c, sizeof(double));
            double *c_mod    = (double *) calloc(n_in, sizeof(double));
            double *act_tmp  = (double *) calloc(nact, sizeof(double));
            if (!r3_dm || !s_modal || !t_arr || !di_buf || !c_mod || !act_tmp)
            {
                free(r3_dm); free(s_modal); free(t_arr); free(di_buf); free(c_mod); free(act_tmp);
                dmpsf_strob_jac_free(&jac);
                free(r3_psf); free(inmodes); free(u_bias); free(ref_psf);
                goto cleanup;
            }

            for (uint32_t t = 0; t < n_t; t++)
            {
                t_arr[t] = ((double) t - (double) q0) * dt;
                for (uint32_t m = 0; m < n_in; m++)
                {
                    const float *sl = r3_psf + ((size_t) t * n_in + m) * npix_c;
                    for (size_t i = 0; i < npix_c; i++) di_buf[i] = (double) sl[i];

                    /* Modal step amplitude c_mod = J_mod_pinv * sl */
                    cblas_dgemv(CblasRowMajor, CblasNoTrans, (int) n_in, (int) npix_c,
                                1.0, jac.J_mod_pinv, (int) npix_c, di_buf, 1, 0.0, c_mod, 1);
                    s_modal[(size_t) m * n_t + t] = c_mod[m];

                    /* Full 2D DM surface reconstruction (2D actuator pinv if available, else modal sum) */
                    float *dst = r3_dm + ((size_t) t * n_in + m) * nact;
                    if (jac.J_act_pinv != NULL && jac.n_illum > 0u)
                    {
                        cblas_dgemv(CblasRowMajor, CblasNoTrans, (int) jac.n_illum, (int) npix_c,
                                    1.0, jac.J_act_pinv, (int) npix_c, di_buf, 1, 0.0, act_tmp, 1);
                        for (uint32_t k = 0; k < jac.n_illum; k++)
                        {
                            dst[jac.illum_idx[k]] = (float) act_tmp[k];
                        }
                    }
                    else
                    {
                        for (uint32_t k = 0; k < n_in; k++)
                        {
                            const float *vk = inmodes + (size_t) k * nact;
                            for (uint32_t a = 0; a < nact; a++) dst[a] += (float) (c_mod[k] * (double) vk[a]);
                        }
                    }
                }
            }

            /* Fit exposure-convolved 2nd-order step response for each mode */
            const uint32_t nfit_m = (n_in <= DMPSF_VIB_MAX_MODES) ? n_in : DMPSF_VIB_MAX_MODES;
            uint32_t       n_ok   = 0;
            double         r2_sum = 0.0;
            for (uint32_t m = 0; m < nfit_m; m++)
            {
                if (dmpsf_fit_osc_step(t_arr, s_modal + (size_t) m * n_t, (int) n_t, texp, &fits[m]) == 0)
                {
                    fits[m].mode_idx = (int32_t) m;
                    fits[m].k_lap    = -1.0;
                    n_ok++;
                    r2_sum += fits[m].r2;
                }
            }

            /* Export CACAO-compatible DM-space resp3D.fits + inmodes.fits + vib_summary.json */
            dmpsf_resp3d_hdr_t out_hdr = hdr;
            out_hdr.n_out              = nact;
            out_hdr.dmx                = dmx;
            out_hdr.dmy                = dmy;
            out_hdr.wfsx               = camx;
            out_hdr.wfsy               = camy;

            char fpath[DMPSF_PATH_MAX];
            snprintf(fpath, sizeof(fpath), "%s/resp3D.fits", p_outvibdir);
            (void) dmpsf_write_resp3d_fits(fpath, r3_dm, &out_hdr);

            long ax_inm[3] = { (long) dmx, (long) dmy, (long) n_in };
            snprintf(fpath, sizeof(fpath), "%s/inmodes.fits", p_outvibdir);
            (void) dmpsf_fits_write_f32(fpath, inmodes, 3, ax_inm);

            snprintf(fpath, sizeof(fpath), "%s/vib_summary.json", p_outvibdir);
            (void) vf_write_summary_json(fpath, pass_id, "step_2A", fits, nfit_m, &disp,
                                         sweep_dirs, n_sweep_dirs);

            o_nmodes_fit = n_ok;
            o_f0_hz      = (n_ok > 0u) ? (float) fits[0].f0_hz : 0.0f;
            o_zeta       = (n_ok > 0u) ? (float) fits[0].zeta : 0.0f;
            o_r2         = (n_ok > 0u) ? (float) (r2_sum / (double) n_ok) : 0.0f;
            o_pass_id    = pass_id;

            if (p_verbose > 0)
            {
                printf("[dmpsfvibfit] Mode 2A done (%u/%u modes): primary f0=%.2f Hz, zeta=%.4f, "
                       "tau=%.1f us, R^2=%.4f -> '%s/resp3D.fits'\n",
                       n_ok, nfit_m, o_f0_hz, o_zeta,
                       (n_ok > 0u) ? fits[0].tau_us : 0.0, o_r2, p_outvibdir);
            }

            free(r3_dm); free(s_modal); free(t_arr); free(di_buf); free(c_mod); free(act_tmp);
            dmpsf_strob_jac_free(&jac);
            free(r3_psf); free(inmodes); free(u_bias); free(ref_psf);
            ret = RETURN_SUCCESS;
            goto cleanup;
        }

        /* ============================================================
         * PATH B: Mode 2B — Harmonic Beat-Frequency Sweeps (Single or Multi-Pass Merged)
         * ========================================================= */
        n_sweep_dirs = vf_split_csv_dirs(p_sweptdir, sweep_dirs, n_sweep_dirs, DMPSF_MAX_SESS);
        if (n_sweep_dirs <= 0)
        {
            fprintf(stderr, "[dmpsfvibfit] ERROR: no valid sweep directories in .sweptdir\n");
            goto cleanup;
        }

        /* Load mode basis from first sweep directory */
        char   fpath[DMPSF_PATH_MAX];
        float *base_modes = NULL;
        int    na_m       = 0;
        long   ax_m[3]    = { 1, 1, 1 };
        snprintf(fpath, sizeof(fpath), "%s/sweep_inmodes.fits", sweep_dirs[0]);
        if (dmpsf_fits_read_f32(fpath, &base_modes, &na_m, ax_m) != 0 ||
            (uint32_t) ax_m[0] != dmx || (uint32_t) ax_m[1] != dmy)
        {
            fprintf(stderr, "[dmpsfvibfit] ERROR: cannot read '%s'\n", fpath);
            free(base_modes);
            goto cleanup;
        }
        const uint32_t nmodes = (na_m >= 3) ? (uint32_t) ax_m[2] : 1u;
        const uint32_t ncap_m = (nmodes <= DMPSF_VIB_MAX_MODES) ? nmodes : DMPSF_VIB_MAX_MODES;

        /* Collect frequency-domain points per mode across all merged sweeps */
        dmpsf_freq_pt_t **mode_pts  = (dmpsf_freq_pt_t **) calloc(ncap_m, sizeof(dmpsf_freq_pt_t *));
        int              *mode_npts = (int *) calloc(ncap_m, sizeof(int));
        int              *mode_cap  = (int *) calloc(ncap_m, sizeof(int));
        double           *mode_fx   = (double *) calloc(ncap_m, sizeof(double));
        double           *mode_fy   = (double *) calloc(ncap_m, sizeof(double));
        int              *mode_hasf = (int *) calloc(ncap_m, sizeof(int));

        /* Collect all unique frequencies and 2D complex transfer slices for vib_H_re/im.fits */
        uint32_t tot_pts = 0;
        float   *H2d_re  = NULL;
        float   *H2d_im  = NULL;
        double  *H_table = NULL;
        uint32_t H_cap   = 256u;
        H2d_re           = (float *) calloc((size_t) H_cap * nact, sizeof(float));
        H2d_im           = (float *) calloc((size_t) H_cap * nact, sizeof(float));
        H_table          = (double *) calloc((size_t) H_cap * 6u, sizeof(double));
        if (!mode_pts || !mode_npts || !mode_cap || !mode_fx || !mode_fy || !mode_hasf ||
            !H2d_re || !H2d_im || !H_table)
        {
            free(base_modes); free(mode_pts); free(mode_npts); free(mode_cap);
            free(mode_fx); free(mode_fy); free(mode_hasf);
            free(H2d_re); free(H2d_im); free(H_table);
            goto cleanup;
        }

        double dm_hz_eff = p_dm_hz;

        for (int sd = 0; sd < n_sweep_dirs; sd++)
        {
            float  *zre = NULL, *zim = NULL, *dinc = NULL, *refs = NULL, *smodes = NULL, *sbiases = NULL;
            double *smeta = NULL;
            int     na    = 0;
            long    ax[3] = { 1, 1, 1 };

            snprintf(fpath, sizeof(fpath), "%s/sweep_Z_re.fits", sweep_dirs[sd]);
            if (dmpsf_fits_read_f32(fpath, &zre, &na, ax) != 0 ||
                (uint32_t) ax[0] != camx || (uint32_t) ax[1] != camy)
            {
                fprintf(stderr, "[dmpsfvibfit] WARNING: skipping invalid sweep dir '%s'\n", sweep_dirs[sd]);
                free(zre);
                continue;
            }
            const uint32_t nsamp = (na >= 3) ? (uint32_t) ax[2] : 1u;

            snprintf(fpath, sizeof(fpath), "%s/sweep_Z_im.fits", sweep_dirs[sd]);
            (void) dmpsf_fits_read_f32(fpath, &zim, &na, ax);
            snprintf(fpath, sizeof(fpath), "%s/sweep_dI_inc.fits", sweep_dirs[sd]);
            (void) dmpsf_fits_read_f32(fpath, &dinc, &na, ax);
            snprintf(fpath, sizeof(fpath), "%s/sweep_ref_psf.fits", sweep_dirs[sd]);
            (void) dmpsf_fits_read_f32(fpath, &refs, &na, ax);
            snprintf(fpath, sizeof(fpath), "%s/sweep_inmodes.fits", sweep_dirs[sd]);
            (void) dmpsf_fits_read_f32(fpath, &smodes, &na, ax);
            const uint32_t sm_cnt = (na >= 3) ? (uint32_t) ax[2] : 1u;
            snprintf(fpath, sizeof(fpath), "%s/sweep_bias.fits", sweep_dirs[sd]);
            (void) dmpsf_fits_read_f32(fpath, &sbiases, &na, ax);
            snprintf(fpath, sizeof(fpath), "%s/sweep_meta.fits", sweep_dirs[sd]);
            (void) dmpsf_fits_read_f64(fpath, &smeta, &na, ax);

            if (!zim || !dinc || !refs || !smodes || !sbiases || !smeta)
            {
                free(zre); free(zim); free(dinc); free(refs); free(smodes); free(sbiases); free(smeta);
                continue;
            }

            /* Build one calibrated optical Jacobian per mode (at that mode's exact static bias & ref PSF) */
            dmpsf_strob_jac_t *mjacs = (dmpsf_strob_jac_t *) calloc(sm_cnt, sizeof(dmpsf_strob_jac_t));
            if (!mjacs)
            {
                free(zre); free(zim); free(dinc); free(refs); free(smodes); free(sbiases); free(smeta);
                continue;
            }
            for (uint32_t m = 0; m < sm_cnt; m++)
            {
                (void) dmpsf_strob_build_jacobian(
                    &model, &st, &ws,
                    sbiases + (size_t) m * nact,
                    refs + (size_t) m * npix_c,
                    smodes + (size_t) m * nact,
                    1u,
                    p_svdlim,
                    0,
                    &mjacs[m]);
            }

            for (uint32_t s = 0; s < nsamp; s++)
            {
                const double *row  = smeta + (size_t) s * DMPSF_SWEEP_META_COLS;
                const uint32_t m   = (uint32_t) llround(row[0]);
                if (m >= ncap_m || m >= sm_cnt) continue;

                const double f_hz   = row[1];
                const double amp    = row[3];
                const double fx     = row[4];
                const double fy     = row[5];
                const double texp_s = (p_texp_us >= 0.0) ? (p_texp_us * 1.0e-6) : (row[6] * 1.0e-6);
                if (row[8] > 100.0 && dm_hz_eff <= 0.0) dm_hz_eff = row[8];
                const int coh_flag  = (row[9] > 0.5 && (texp_s * f_hz) < 0.45 && mjacs[m].j_norm2[0] > 1.0e-18) ? 1 : 0;

                if (fabs(fx) > 1.0e-6 || fabs(fy) > 1.0e-6)
                {
                    mode_fx[m]   = fx;
                    mode_fy[m]   = fy;
                    mode_hasf[m] = 1;
                }

                const float *z_r = zre + (size_t) s * npix_c;
                const float *z_i = zim + (size_t) s * npix_c;
                const float *d_i = dinc + (size_t) s * npix_c;

                double h_re = 0.0, h_im = 0.0, h_inc = 0.0;
                if (coh_flag && amp > 1.0e-12)
                {
                    /* Exact weighted scalar projection onto calibrated optical tangent j_m */
                    const double *jm  = mjacs[m].J_mod;
                    const double *pw  = mjacs[m].pix_w;
                    const double  inv = 1.0 / (amp * fmax(mjacs[m].j_norm2[0], 1.0e-30));
                    double        nr  = 0.0, ni = 0.0;
                    for (size_t i = 0; i < npix_c; i++)
                    {
                        const double wj = pw[i] * jm[i];
                        nr += wj * (double) z_r[i];
                        ni += wj * (double) z_i[i];
                    }
                    h_re = nr * inv;
                    h_im = ni * inv;
                }
                else
                {
                    /* Automatic long-exposure incoherent speckle-excess inversion */
                    h_inc = dmpsf_strob_invert_incoherent(
                        &model, &st, &ws, &mjacs[m],
                        sbiases + (size_t) m * nact,
                        smodes + (size_t) m * nact,
                        0u, amp, d_i);
                }

                if (mode_npts[m] >= mode_cap[m])
                {
                    const int nc = mode_cap[m] * 2 + 32;
                    dmpsf_freq_pt_t *np_arr = (dmpsf_freq_pt_t *) realloc(
                        mode_pts[m], (size_t) nc * sizeof(dmpsf_freq_pt_t));
                    if (!np_arr) continue;
                    mode_pts[m] = np_arr;
                    mode_cap[m] = nc;
                }
                dmpsf_freq_pt_t *pt = &mode_pts[m][mode_npts[m]++];
                pt->freq_hz         = f_hz;
                pt->h_re            = h_re;
                pt->h_im            = h_im;
                pt->h_inc           = h_inc;
                pt->texp_s          = texp_s;
                pt->weight          = 1.0;
                pt->use_coherent    = coh_flag;

                /* Append to global H_table and 2D spatial transfer map vib_H_re/im */
                if (tot_pts >= H_cap)
                {
                    const uint32_t nc = H_cap * 2u;
                    float  *nr2 = (float *) realloc(H2d_re, (size_t) nc * nact * sizeof(float));
                    float  *ni2 = (float *) realloc(H2d_im, (size_t) nc * nact * sizeof(float));
                    double *nt2 = (double *) realloc(H_table, (size_t) nc * 6u * sizeof(double));
                    if (nr2 && ni2 && nt2)
                    {
                        H2d_re = nr2; H2d_im = ni2; H_table = nt2; H_cap = nc;
                    }
                }
                if (tot_pts < H_cap)
                {
                    const float *vm  = smodes + (size_t) m * nact;
                    float       *r2d = H2d_re + (size_t) tot_pts * nact;
                    float       *i2d = H2d_im + (size_t) tot_pts * nact;
                    const double rv  = coh_flag ? h_re : h_inc;
                    const double iv  = coh_flag ? h_im : 0.0;
                    for (uint32_t a = 0; a < nact; a++)
                    {
                        r2d[a] = (float) (rv * (double) vm[a]);
                        i2d[a] = (float) (iv * (double) vm[a]);
                    }
                    double *ht = H_table + (size_t) tot_pts * 6u;
                    ht[0]      = (double) m;
                    ht[1]      = f_hz;
                    ht[2]      = h_re;
                    ht[3]      = h_im;
                    ht[4]      = coh_flag ? hypot(h_re, h_im) : h_inc;
                    ht[5]      = coh_flag ? 0.0 : 1.0;
                    tot_pts++;
                }
            }

            for (uint32_t m = 0; m < sm_cnt; m++) dmpsf_strob_jac_free(&mjacs[m]);
            free(mjacs);
            free(zre); free(zim); free(dinc); free(refs); free(smodes); free(sbiases); free(smeta);
        }

        /* Fit exposure-aware damped harmonic oscillator per mode */
        uint32_t n_ok   = 0;
        double   r2_sum = 0.0;
        for (uint32_t m = 0; m < ncap_m; m++)
        {
            if (mode_npts[m] < 3) continue;
            if (dmpsf_fit_osc_freq(mode_pts[m], mode_npts[m], &fits[m]) == 0)
            {
                fits[m].mode_idx = (int32_t) m;
                fits[m].fx       = mode_fx[m];
                fits[m].fy       = mode_fy[m];
                if (mode_hasf[m])
                {
                    const double sx = sin(M_PI * mode_fx[m]);
                    const double sy = sin(M_PI * mode_fy[m]);
                    fits[m].k_lap   = 4.0 * (sx * sx + sy * sy);
                }
                else
                {
                    fits[m].k_lap = -1.0;
                }
                n_ok++;
                r2_sum += fits[m].r2;
            }
        }

        /* Fit thin-plate continuous-facesheet dispersion if >=3 spatial-frequency modes valid */
        (void) dmpsf_fit_plate_dispersion(fits, (int) ncap_m, p_act_pitch_mm, &disp);

        /* Extract 2D spatial eigenmodes vib_modes.fits [dmx, dmy, n_res] */
        const uint32_t n_res = (n_ok > 0u) ? n_ok : 1u;
        float         *vmodes = (float *) calloc((size_t) n_res * nact, sizeof(float));
        if (vmodes)
        {
            uint32_t ridx = 0;
            for (uint32_t m = 0; m < ncap_m && ridx < n_res; m++)
            {
                if (!fits[m].valid) continue;
                const float *vm  = base_modes + (size_t) m * nact;
                float       *dst = vmodes + (size_t) ridx * nact;
                double       nrm = 0.0;
                for (uint32_t a = 0; a < nact; a++) nrm += (double) vm[a] * (double) vm[a];
                nrm = sqrt(fmax(nrm, 1.0e-18));
                for (uint32_t a = 0; a < nact; a++) dst[a] = (float) ((double) vm[a] / nrm);
                ridx++;
            }
        }

        /* Synthesize exposure-deconvolved CACAO-compatible resp3D.fits [nact, nmodes, n_t] */
        const uint32_t nt_syn = (p_resp_nt >= 16u) ? p_resp_nt : 128u;
        const double   dt_syn = 1.0 / fmax(dm_hz_eff, 100.0);
        float         *r3_syn = (float *) calloc((size_t) nact * ncap_m * nt_syn, sizeof(float));
        if (r3_syn)
        {
            for (uint32_t t = 0; t < nt_syn; t++)
            {
                const double t_s = (double) t * dt_syn;
                for (uint32_t m = 0; m < ncap_m; m++)
                {
                    const double f0  = fits[m].valid ? fits[m].f0_hz : 1000.0;
                    const double z   = fits[m].valid ? fits[m].zeta : 0.707;
                    const double g0  = fits[m].valid ? fits[m].dc_gain : 1.0;
                    const double tau = (fits[m].valid && fits[m].tau_us > 0.0) ? (fits[m].tau_us * 1.0e-6) : 0.0;
                    const double stp = g0 * dmpsf_osc_step_phys(t_s - tau, f0, z);
                    const float *vm  = base_modes + (size_t) m * nact;
                    float       *dst = r3_syn + ((size_t) t * ncap_m + m) * nact;
                    for (uint32_t a = 0; a < nact; a++)
                    {
                        dst[a] = (float) (stp * (double) vm[a]);
                    }
                }
            }
        }

        /* Export complete Phase-2 vibration bundle */
        long ax_h[3]   = { (long) dmx, (long) dmy, (long) ((tot_pts > 0u) ? tot_pts : 1u) };
        long ax_tab[2] = { 6, (long) ((tot_pts > 0u) ? tot_pts : 1u) };
        long ax_vm[3]  = { (long) dmx, (long) dmy, (long) n_res };
        long ax_inm[3] = { (long) dmx, (long) dmy, (long) ncap_m };

        snprintf(fpath, sizeof(fpath), "%s/vib_H_re.fits", p_outvibdir);
        (void) dmpsf_fits_write_f32(fpath, H2d_re, 3, ax_h);
        snprintf(fpath, sizeof(fpath), "%s/vib_H_im.fits", p_outvibdir);
        (void) dmpsf_fits_write_f32(fpath, H2d_im, 3, ax_h);
        snprintf(fpath, sizeof(fpath), "%s/vib_H_modal.fits", p_outvibdir);
        (void) dmpsf_fits_write_f64(fpath, H_table, 2, ax_tab);
        if (vmodes)
        {
            snprintf(fpath, sizeof(fpath), "%s/vib_modes.fits", p_outvibdir);
            (void) dmpsf_fits_write_f32(fpath, vmodes, 3, ax_vm);
        }
        snprintf(fpath, sizeof(fpath), "%s/inmodes.fits", p_outvibdir);
        (void) dmpsf_fits_write_f32(fpath, base_modes, 3, ax_inm);

        if (r3_syn)
        {
            dmpsf_resp3d_hdr_t rhdr;
            memset(&rhdr, 0, sizeof(rhdr));
            rhdr.wfsfreq  = dm_hz_eff;
            rhdr.wfsdt    = 0.0; /* Already exposure-deconvolved */
            rhdr.nbsubfr  = 1u;
            rhdr.dt_sec   = dt_syn;
            rhdr.q0_bin   = 0u;
            rhdr.nbrespfr = nt_syn;
            rhdr.nbprefr  = 0u;
            rhdr.ampl     = 1.0;
            rhdr.n_out    = nact;
            rhdr.n_in     = ncap_m;
            rhdr.n_t      = nt_syn;
            rhdr.dmx      = dmx;
            rhdr.dmy      = dmy;
            rhdr.wfsx     = camx;
            rhdr.wfsy     = camy;
            snprintf(fpath, sizeof(fpath), "%s/resp3D.fits", p_outvibdir);
            (void) dmpsf_write_resp3d_fits(fpath, r3_syn, &rhdr);
        }

        snprintf(fpath, sizeof(fpath), "%s/vib_summary.json", p_outvibdir);
        (void) vf_write_summary_json(fpath, pass_id, "harmonic_2B", fits, ncap_m, &disp,
                                     sweep_dirs, n_sweep_dirs);

        o_nmodes_fit = n_ok;
        o_f0_hz      = (n_ok > 0u) ? (float) fits[0].f0_hz : 0.0f;
        o_zeta       = (n_ok > 0u) ? (float) fits[0].zeta : 0.0f;
        o_r2         = (n_ok > 0u) ? (float) (r2_sum / (double) n_ok) : 0.0f;
        o_pass_id    = pass_id;

        if (p_verbose > 0)
        {
            printf("[dmpsfvibfit] Pass %u (%d sweep(s), %u/%u modes): primary f0=%.2f Hz, "
                   "zeta=%.4f, Q=%.2f, R^2=%.4f",
                   pass_id, n_sweep_dirs, n_ok, ncap_m,
                   o_f0_hz, o_zeta, (o_zeta > 1.0e-5f) ? (0.5f / o_zeta) : 0.0f, o_r2);
            if (disp.valid)
            {
                printf(" | plate: f0=%.1f Hz c=%.2f m/s beta=%.5f g0=%.1f g2=%.3f",
                       disp.f0_hz, disp.wave_c_ms, disp.bend_beta_m2s, disp.damp_g0, disp.damp_g2);
            }
            printf("\n");
        }

        for (uint32_t m = 0; m < ncap_m; m++) free(mode_pts[m]);
        free(mode_pts); free(mode_npts); free(mode_cap);
        free(mode_fx); free(mode_fy); free(mode_hasf);
        free(H2d_re); free(H2d_im); free(H_table);
        free(vmodes); free(r3_syn); free(base_modes);
        ret           = RETURN_SUCCESS;
        processloopOK = 0;
    }

cleanup:
    processloopOK = 0;
    MILK_PROCINFO_END(self);

    if (ws_ok) dmpsf_mft_ws_free(&ws);
    if (st_ok) dmpsf_stencil_free(&st);
    if (model_ok) dmpsf_model_free(&model);

    if (dcfpsptr != NULL)
    {
        fpsresync_modvar_to_fps(dcfpsptr, dcfpsbindings, dcfpsnbindings);
    }
    return ret;
}

const MILK_RUNNABLE runnable_DMpsfCalib_dmpsfvibfit = {
    .kind    = MILK_RUNNABLE_FPS,
    .app     = { .fps_name         = "dmpsfvibfit",
                 .cmdkey           = "dmpsfvibfit",
                 .description      = "Phase-2 stroboscopic DM vibration & thin-plate dispersion fitter",
                 .description_long = "Inverts stroboscopic PSF harmonic sweeps (dmpsfstrobharm) or sub-frame "
                                     "step cubes (cacaoac-measdynresp) via the Phase-1 optical model, fits "
                                     "damped oscillators & thin-plate dispersion, and exports resp3D.fits." },
    .srcfile = __FILE__,
    MILK_PARAMS_REF(dmpsfvibfit),
    .compute = dmpsfvibfit_compute,
};

EXPORT_FPSEXEC(cacao, "dmpsfvibfit", runnable_DMpsfCalib_dmpsfvibfit);
