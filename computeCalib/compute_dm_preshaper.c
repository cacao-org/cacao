// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    compute_dm_preshaper.c
 * @brief   Synthesize high-rate look-ahead DM command pre-shaper kernel from raw 3D RM
 *
 * Consumes a raw exposure-integrated 3D response matrix resp3D.fits [N_out, N_in, N_t]
 * acquired by cacaoac-measdynresp together with its input mode cube inmodes.fits
 * [dmx, dmy, N_in], projects the dynamics into the N_in-dimensional DM input subspace,
 * and solves a direct constrained time-domain Tikhonov least-squares model-matching
 * problem for the look-ahead buffer kernel C[0..M_buf-1]:
 *
 *   u_shaped[n] = u_raw[n] + sum_{k=0}^{M_buf-1} C[k] * (u_raw[n - k] - u_raw[n - k - 1])
 *
 * Parameterizing directly by C[0..M_buf-1] with C[M_buf] = 0 enforces exact unity DC
 * gain (sum K[m] = I) by construction and avoids dividing by WFS camera exposure sinc
 * nulls by matching S_raw * K directly against (b_Texp * S_target_phys).
 *
 * Outputs a single self-contained multi-extension FITS (MEF) file:
 *   - Primary HDU (HDU 0): C look-ahead kernel (float32)
 *       KMODE = 0 (MIMO modal/subspace):      [N_in, N_in, M_buf]
 *       KMODE = 1 (SISO decoupled modal):     [N_in, N_in, M_buf] (diagonal slices)
 *       KMODE = 2 (SISO uniform broadcast):   [1, 1, M_buf]
 *       KMODE = 3 (SISO per-actuator):        [dmx, dmy, M_buf]
 *       KMODE = 4 (MIMO per-actuator stencil):[N_nb, dmx*dmy, M_buf] (gather weights)
 *   - Extension P_FWD  (KMODE 0, 1): forward DM mode basis [dmx, dmy, N_in] (float32)
 *   - Extension P_PINV (KMODE 0, 1): dual projection basis [dmx, dmy, N_in] (float32)
 *
 * Modular implementation files:
 *   - dmpreshaper_io.c     : FITS loading & MEF kernel writing
 *   - dmpreshaper_linalg.c : SVD pseudo-inverse, target step & Toeplitz exposure deconvolution
 *   - dmpreshaper_sstat.c  : plate PDE & blind OPD-RM static zonal stencils (S_STAT, A_FWD)
 *   - dmpreshaper_solve.c  : MIMO/stencil/SISO Cholesky solvers, gain cap & diagnostics
 *   - dmpreshaper_pack.c   : kernel layout packing & uncalibrated actuator interpolation
 */

// MILK_CMAKE_MANDATE_LAPACKE
// MILK_CMAKE_REQUEST_BLAS

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef _OPENMP
#    include <omp.h>
#endif

#include "milk_runnable.h"
#include "COREMOD_memory/COREMOD_memory.h"
#include "processinfo.h"
#include "milk_blas_lapacke.h"

#include "computeCalib.h"
#include "dmpreshaper_internal.h"

/* ================================================================
 * 1.  LOCAL PARAMETER VARIABLES
 * ============================================================= */

static char     p_resp3d[FUNCTION_PARAMETER_STRMAXLEN]    = "resp3D.fits";
static char     p_inmodes[FUNCTION_PARAMETER_STRMAXLEN]   = "inmodes.fits";
static char     p_staticrm[FUNCTION_PARAMETER_STRMAXLEN]  = "";
static char     p_outkernel[FUNCTION_PARAMETER_STRMAXLEN] = "dm_preshaper.fits";
static char     p_outpred[FUNCTION_PARAMETER_STRMAXLEN]   = "";
static uint32_t p_mode                                    = 0;
static float    p_svdlim                                  = 1.0e-3f;
static uint32_t p_ntaps                                   = 24;
static float    p_tau_target_us                           = 100.0f;
static float    p_delay_us                                = -1.0f;
static float    p_texp_us                                 = -1.0f;
static float    p_dt_us                                   = 0.0f;
static float    p_lambda_ctrl                             = 0.02f;
static float    p_lambda_diff                             = 0.02f;
static float    p_max_gain                                = 2.5f;
static int64_t  p_deconv_exp                              = 1;
static float    p_lambda_deconv                           = 2.8e-2f;
static float    p_deconv_tmax_ms                          = 0.0f;
static int64_t  p_energy_weight                           = 1;
static uint32_t p_stencil_rad                             = 2;
static int64_t  p_fill_uncal                              = 0;
static int64_t  p_fill_radial                             = 1;
static uint32_t p_sstat_mode                              = 0;
static int64_t  p_sstat_only                              = 0;
static uint32_t p_sstat_dmx                               = 64;
static uint32_t p_sstat_dmy                               = 64;
static char     p_sstat_opdrm[FUNCTION_PARAMETER_STRMAXLEN] = "";
static float    p_sstat_f0_hz                             = 1355.0f;
static float    p_sstat_pitch_mm                          = 1.5f;
static float    p_sstat_wave_c                            = 7.9f;
static float    p_sstat_bend_beta                         = 0.0132f;
static uint32_t p_sstat_rim_bc                            = 1;
static uint32_t p_sstat_rad                               = 2;
static float    p_sstat_reg                               = 0.0f;

static float o_err_before      = 0.0f;
static float o_err_after       = 0.0f;
static float o_err_reduction_x = 0.0f;
static float o_ov_before_pct   = 0.0f;
static float o_ov_after_pct    = 0.0f;
static float o_off_reduction_x = 0.0f;
static float o_max_step_gain   = 0.0f;

#define FPS_PARAMS_COMPDMPRESHAPER(X)                                                              \
    X(".resp3d", p_resp3d, FPTYPE_FITSFILENAME, 1, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,        \
      "input raw 3D response cube [N_out, N_in, N_t]")                                             \
    X(".inmodes", p_inmodes, FPTYPE_FITSFILENAME, 1, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,      \
      "input DM poke modes 3D FITS [dmx, dmy, N_in]")                                              \
    X(".staticrm", p_staticrm, FPTYPE_FITSFILENAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,    \
      "optional static 2D RM [N_out, N_in] (empty = auto)")                                        \
    X(".outkernel", p_outkernel, FPTYPE_FITSFILENAME, 1, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,  \
      "output self-contained MEF pre-shaper kernel FITS")                                          \
    X(".outpred", p_outpred, FPTYPE_FITSFILENAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,      \
      "optional predicted shaped modal step cube [N_in, N_in, L]")                                 \
    X(".mode", &p_mode, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                 \
      "0: MIMO modal | 1: SISO modal | 2: SISO uniform | 3: SISO per-act | 4: MIMO per-act stencil") \
    X(".svdlim", &p_svdlim, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,            \
      "relative SVD threshold for static & mode pseudo-inverses")                                  \
    X(".n_taps", &p_ntaps, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,              \
      "total FIR taps M (M_buf = M - 1 look-ahead slots; 0 = auto)")                               \
    X(".tau_target_us", &p_tau_target_us, FPTYPE_FLOAT32, 0,                                       \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                     \
      "target critically-damped physical rise time constant [us]")                                 \
    X(".delay_us", &p_delay_us, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,        \
      "target causal transport delay [us] (< 0 = auto-detect)")                                    \
    X(".texp_us", &p_texp_us, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,          \
      "WFS exposure boxcar width [us] (< 0 = auto from FITS, 0 = instant)")                        \
    X(".dt_us", &p_dt_us, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,              \
      "override 3D RM time-bin width [us] (<= 0 = read DT_SEC)")                                   \
    X(".lambda_ctrl", &p_lambda_ctrl, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,  \
      "Tikhonov control-effort penalty on ||C||^2")                                                \
    X(".lambda_diff", &p_lambda_diff, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,  \
      "temporal smoothness & zero-tail penalty on ||dC||^2")                                       \
    X(".max_gain", &p_max_gain, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,        \
      "safety cap on max|I + C[k]| step gain (<= 0 = uncapped)")                                   \
    X(".deconv_exp", &p_deconv_exp, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,      \
      "two-sided finite-support Toeplitz WFS-exposure deconvolution before inversion")             \
    X(".lambda_deconv", &p_lambda_deconv, FPTYPE_FLOAT32, 0,                                       \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                     \
      "dimensionless Toeplitz exposure deconvolution weight (scaled by diag(B^T B) = 1/n_box)")    \
    X(".deconv_tmax_ms", &p_deconv_tmax_ms, FPTYPE_FLOAT32, 0,                                     \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                     \
      "settling horizon [ms] for two-sided deconvolution (<= 0 = auto)")                           \
    X(".energy_weight", &p_energy_weight, FPTYPE_ONOFF, 0,                                         \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                     \
      "weight MIMO residuals & penalties by physical static WFS & actuator L2 energy")             \
    X(".stencil_rad", &p_stencil_rad, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,   \
      "local neighborhood half-width R for KMODE=4 ((2R+1)x(2R+1) per-actuator stencil, 1..5)")    \
    X(".fill_uncal", &p_fill_uncal, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,      \
      "KMODE=3/4: smoothly interpolate uncalibrated actuators from calibrated neighbors")          \
    X(".fill_radial", &p_fill_radial, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,    \
      "KMODE=4 fill_uncal: match radius & rotate stencil azimuthally around circular rim")         \
    X(".sstat.mode", &p_sstat_mode, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,     \
      "static OPD->force zonal stencil: 0=off | 1=plate PDE 5x5 | 2=blind OPD-RM local pinv")      \
    X(".sstat.only", &p_sstat_only, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,      \
      "synthesize static-only KMODE=4 kernel (C_dyn=0) without requiring a 3D RM")                 \
    X(".sstat.dmx", &p_sstat_dmx, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,       \
      "DM X size for .sstat.only=ON (default 64)")                                                 \
    X(".sstat.dmy", &p_sstat_dmy, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,       \
      "DM Y size for .sstat.only=ON (default 64)")                                                 \
    X(".sstat.opdrm", p_sstat_opdrm, FPTYPE_FITSFILENAME, 0,                                       \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                     \
      "measured static actuator-to-OPD cube [dmx, dmy, N_in] for .sstat.mode=2")                   \
    X(".sstat.f0_hz", &p_sstat_f0_hz, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,  \
      "plate PDE fundamental frequency f0 [Hz] for .sstat.mode=1")                                 \
    X(".sstat.pitch_mm", &p_sstat_pitch_mm, FPTYPE_FLOAT32, 0,                                     \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT, "actuator pitch [mm] for .sstat.mode=1")            \
    X(".sstat.wave_c", &p_sstat_wave_c, FPTYPE_FLOAT32, 0,                                         \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT, "membrane wave speed c_m [m/s] for .sstat.mode=1")  \
    X(".sstat.bend_beta", &p_sstat_bend_beta, FPTYPE_FLOAT32, 0,                                   \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT, "flexural dispersion beta [m^2/s] (.sstat.mode=1)") \
    X(".sstat.rim_bc", &p_sstat_rim_bc, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT, \
      "plate PDE rim BC for .sstat.mode=1: 1=free Neumann | 0=clamped Dirichlet")                  \
    X(".sstat.rad", &p_sstat_rad, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,       \
      "static zonal stencil radius R_s (1..5, default 2 -> 5x5)")                                  \
    X(".sstat.reg", &p_sstat_reg, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,      \
      "optional high-k Tikhonov regularization on S_STAT (0 = exact plate inverse)")               \
    X(".out.err_before", &o_err_before, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                  \
      "unshaped tracking error norm vs ideal target")                                              \
    X(".out.err_after", &o_err_after, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                    \
      "predicted pre-shaped tracking error norm vs ideal target")                                  \
    X(".out.err_reduction_x", &o_err_reduction_x, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,        \
      "tracking error reduction factor")                                                           \
    X(".out.ov_before_pct", &o_ov_before_pct, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,            \
      "mean unshaped diagonal overshoot [%]")                                                      \
    X(".out.ov_after_pct", &o_ov_after_pct, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,              \
      "mean predicted pre-shaped diagonal overshoot [%]")                                          \
    X(".out.off_reduction_x", &o_off_reduction_x, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,        \
      "peak off-diagonal cross-talk reduction factor")                                             \
    X(".out.max_step_gain", &o_max_step_gain, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,            \
      "peak shaped step command gain max|I + C[k]|")

MILK_PARAMS_DEFINE(cacaocc_compdmpreshaper, FPS_PARAMS_COMPDMPRESHAPER);

/* ================================================================
 * 2.  STATIC RM LOADING & SUBSPACE PROJECTION HELPERS
 * ============================================================= */

static int ps_load_or_estimate_static_rm(const double *r3_raw,
                                         size_t        n_out,
                                         size_t        n_in,
                                         size_t        n_t,
                                         size_t        len,
                                         size_t        nbsubfr,
                                         double      **stat_raw_out)
{
    double *stat_raw   = NULL;
    int     st_naxis   = 0;
    long    st_naxes[3] = { 1, 1, 1 };
    int     have_stat  = 0;

    if (p_staticrm[0] != '\0' && strcmp(p_staticrm, "none") != 0)
    {
        if (ps_load_fits_f64(p_staticrm, &stat_raw, &st_naxis, st_naxes, NULL) == 0 &&
            (size_t) st_naxes[0] == n_out && (size_t) st_naxes[1] == n_in)
        {
            have_stat = 1;
        }
        else
        {
            free(stat_raw);
            stat_raw = NULL;
        }
    }
    if (!have_stat)
    {
        char        auto_stat[STRINGMAXLEN_FULLFILENAME];
        const char *rp = (p_resp3d[0] == '!') ? (p_resp3d + 1) : p_resp3d;
        size_t      rl = strlen(rp);
        if (rl > 5 && strcmp(rp + rl - 5, ".fits") == 0 && rl + 8 < sizeof(auto_stat))
        {
            memcpy(auto_stat, rp, rl - 5);
            strcpy(auto_stat + rl - 5, "_static.fits");
            if (ps_load_fits_f64(auto_stat, &stat_raw, &st_naxis, st_naxes, NULL) == 0 &&
                (size_t) st_naxes[0] == n_out && (size_t) st_naxes[1] == n_in)
            {
                have_stat = 1;
            }
            else
            {
                free(stat_raw);
                stat_raw = NULL;
            }
        }
    }
    if (!have_stat)
    {
        stat_raw = (double *) calloc(n_in * n_out, sizeof(double));
        if (stat_raw == NULL)
        {
            return -1;
        }
        size_t n_tail = 2 * nbsubfr;
        if (n_tail > len / 2)
        {
            n_tail = (len / 2 > 0) ? (len / 2) : 1;
        }
        const double inv_nt = 1.0 / (double) n_tail;
        for (size_t t = n_t - n_tail; t < n_t; t++)
        {
            const double *sl = &r3_raw[t * n_in * n_out];
            for (size_t i = 0; i < n_in * n_out; i++)
            {
                stat_raw[i] += sl[i] * inv_nt;
            }
        }
    }

    *stat_raw_out = stat_raw;
    return 0;
}

static void ps_compute_energy_weights(const double *stat_raw,
                                      const double *inm_raw,
                                      size_t        n_in,
                                      size_t        n_out,
                                      size_t        n_dm,
                                      int           enable_weight,
                                      double       *w_out,
                                      double       *w_act)
{
    if (enable_weight == 0)
    {
        for (size_t m = 0; m < n_in; m++)
        {
            w_out[m] = 1.0;
            w_act[m] = 1.0;
        }
        return;
    }

    double mean_wo = 0.0;
    double mean_wa = 0.0;
    for (size_t m = 0; m < n_in; m++)
    {
        double s2 = 0.0;
        for (size_t p = 0; p < n_out; p++)
        {
            double v = stat_raw[m * n_out + p];
            s2      += v * v;
        }
        w_out[m] = sqrt(s2);
        mean_wo += w_out[m];

        double a2 = 0.0;
        for (size_t d = 0; d < n_dm; d++)
        {
            double v = inm_raw[m * n_dm + d];
            a2      += v * v;
        }
        w_act[m] = sqrt(a2);
        mean_wa += w_act[m];
    }
    mean_wo = (mean_wo > 1.0e-18) ? (mean_wo / (double) n_in) : 1.0;
    mean_wa = (mean_wa > 1.0e-18) ? (mean_wa / (double) n_in) : 1.0;
    for (size_t m = 0; m < n_in; m++)
    {
        w_out[m] /= mean_wo;
        w_act[m] /= mean_wa;
        if (w_out[m] < 1.0e-3)
        {
            w_out[m] = 1.0e-3;
        }
        if (w_act[m] < 1.0e-3)
        {
            w_act[m] = 1.0e-3;
        }
    }
}

static errno_t ps_run_sstat_only(const MILK_RUNNABLE *self)
{
    if (p_sstat_mode != 1u)
    {
        fprintf(stderr, "compdmpreshaper: .sstat.only=ON requires .sstat.mode=1\n");
        return RETURN_FAILURE;
    }
    MILK_PROCINFO_INIT(self);
    errno_t sret = RETURN_FAILURE;
    MILK_PROCINFO_LOOPSTART(self);
    {
        const size_t dmx   = (p_sstat_dmx > 0u) ? p_sstat_dmx : 64u;
        const size_t dmy   = (p_sstat_dmy > 0u) ? p_sstat_dmy : 64u;
        const size_t n_dm  = dmx * dmy;
        const double dt_s  = (p_dt_us > 0.0f) ? ((double) p_dt_us * 1.0e-6) : 5.0e-4;
        float       *sstat = NULL;
        float       *afwd  = NULL;
        float       *czero = (float *) calloc(n_dm * 25u, sizeof(float));
        if (czero != NULL &&
            ps_build_plate_sstat(dmx, dmy, (double) p_sstat_f0_hz, (double) p_sstat_pitch_mm,
                                 (double) p_sstat_wave_c, (double) p_sstat_bend_beta,
                                 (int) p_sstat_rim_bc, (double) p_sstat_reg, &sstat, &afwd) == 0)
        {
            PS_OUT_META smeta;
            memset(&smeta, 0, sizeof(smeta));
            smeta.kmode       = 4u;
            smeta.dt_sec      = dt_s;
            smeta.dmx         = (uint32_t) dmx;
            smeta.dmy         = (uint32_t) dmy;
            smeta.n_in        = (uint32_t) n_dm;
            smeta.m_buf       = 1u;
            smeta.stencil_rad = 2u;
            smeta.stencil_nb  = 25u;
            smeta.max_gain    = 1.0;
            smeta.has_s_stat  = 1;
            smeta.sstat_rad   = 2u;
            smeta.sstat_nb    = 25u;
            smeta.has_a_fwd   = 1;
            smeta.afwd_rad    = 2u;
            smeta.afwd_nb     = 25u;
            long c_ax[3]      = { 25L, (long) n_dm, 1L };
            long p_ax[3]      = { (long) dmx, (long) dmy, (long) n_dm };
            if (ps_write_mef_kernel(p_outkernel, czero, c_ax, NULL, NULL, p_ax, sstat, afwd,
                                    &smeta) == 0)
            {
                sret = RETURN_SUCCESS;
            }
        }
        free(czero);
        free(afwd);
        free(sstat);
        break;
    }
    MILK_PROCINFO_END(self);
    return sret;
}

/* ================================================================
 * 3.  RUNNABLE ENTRY POINT
 * ============================================================= */

static MILK_HOT errno_t compdmpreshaper_compute(const MILK_RUNNABLE *self)
{
    DEBUG_TRACE_FSTART();

    if (dcfpsptr != NULL)
    {
        fpsresync_fps_to_modvar(dcfpsptr, dcfpsbindings, dcfpsnbindings, 1);
    }

    if (p_outkernel[0] == '\0')
    {
        fprintf(stderr, "compdmpreshaper: .outkernel is required\n");
        return RETURN_FAILURE;
    }

    /* Fast path: static-only zonal MIMO kernel (.sstat.only=ON, C_dyn=0) */
    if (p_sstat_only != 0)
    {
        errno_t sret = ps_run_sstat_only(self);
        DEBUG_TRACE_FEXIT();
        return sret;
    }

    if (p_resp3d[0] == '\0' || p_inmodes[0] == '\0')
    {
        fprintf(stderr, "compdmpreshaper: .resp3d, .inmodes, and .outkernel are required\n");
        return RETURN_FAILURE;
    }

    MILK_PROCINFO_INIT(self);

    double    *r3_raw    = NULL;
    double    *inm_raw   = NULL;
    double    *stat_raw  = NULL;
    double    *c_static  = NULL;
    double    *p_pinv_d  = NULL;
    double    *s_post    = NULL;
    double    *s_work    = NULL;
    double    *h_raw     = NULL;
    double    *s_tar     = NULL;
    double    *w_out     = NULL;
    double    *w_act     = NULL;
    double    *c_kern    = NULL;
    double    *s_shaped  = NULL;
    float     *sstat_f32 = NULL;
    float     *afwd_f32  = NULL;
    PS_ACT_MAP amap;
    memset(&amap, 0, sizeof(amap));
    errno_t ret = RETURN_FAILURE;

    MILK_PROCINFO_LOOPSTART(self);
    {
        /* 1. Load 3D RM [N_out, N_in, N_t] and input DM modes [dmx, dmy, N_in] */
        int         r3_naxis    = 0;
        long        r3_naxes[3] = { 1, 1, 1 };
        PS_RESP_HDR rhdr;
        if (ps_load_fits_f64(p_resp3d, &r3_raw, &r3_naxis, r3_naxes, &rhdr) != 0 || r3_naxis != 3)
        {
            fprintf(stderr, "compdmpreshaper: failed to load 3D resp3d '%s'\n", p_resp3d);
            goto cleanup;
        }
        const size_t n_out = (size_t) r3_naxes[0];
        const size_t n_in  = (size_t) r3_naxes[1];
        const size_t n_t   = (size_t) r3_naxes[2];

        int  inm_naxis    = 0;
        long inm_naxes[3] = { 1, 1, 1 };
        if (ps_load_fits_f64(p_inmodes, &inm_raw, &inm_naxis, inm_naxes, NULL) != 0)
        {
            fprintf(stderr, "compdmpreshaper: failed to load inmodes '%s'\n", p_inmodes);
            goto cleanup;
        }
        const size_t dmx    = (size_t) inm_naxes[0];
        const size_t dmy    = (inm_naxis >= 2) ? (size_t) inm_naxes[1] : 1;
        const size_t n_in_m = (inm_naxis >= 3) ? (size_t) inm_naxes[2] : 1;
        const size_t n_dm   = dmx * dmy;
        if (n_in_m != n_in)
        {
            fprintf(stderr, "compdmpreshaper: mode count mismatch resp3d=%zu vs inmodes=%zu\n",
                    n_in, n_in_m);
            goto cleanup;
        }

        const size_t q0_bin  = (rhdr.has_q0 && rhdr.q0_bin >= 0 && (size_t) rhdr.q0_bin < n_t)
                                   ? (size_t) rhdr.q0_bin
                                   : 0;
        const size_t nbsubfr = (rhdr.has_nsub && rhdr.nbsubfr >= 1) ? (size_t) rhdr.nbsubfr : 1;
        const double dt_sec  = (p_dt_us > 0.0f) ? ((double) p_dt_us * 1.0e-6)
                                                : ((rhdr.has_dt && rhdr.dt_sec > 0.0) ? rhdr.dt_sec
                                                                                      : 2.5e-4);
        const size_t len     = n_t - q0_bin;
        if (len < 4)
        {
            fprintf(stderr, "compdmpreshaper: insufficient post-poke samples (L=%zu)\n", len);
            goto cleanup;
        }

        /* 2. Load static RM [N_out, N_in] (explicit, auto <resp3d>_static.fits, or settled tail) */
        if (ps_load_or_estimate_static_rm(r3_raw, n_out, n_in, n_t, len, nbsubfr, &stat_raw) != 0)
        {
            goto cleanup;
        }

        /* 3. Compute static pseudo-inverse C_static [n_in x n_out] and dual P_pinv [n_in x n_dm] */
        c_static = (double *) malloc(sizeof(double) * n_in * n_out);
        p_pinv_d = (double *) malloc(sizeof(double) * n_in * n_dm);
        if (!c_static || !p_pinv_d)
        {
            goto cleanup;
        }

        const double svdlim = (p_svdlim > 0.0f) ? (double) p_svdlim : 1.0e-3;
        if (p_mode == 2u || p_mode == 3u)
        {
            /* Matched-filter WFS projection avoids oblique facesheet bias for 1D SISO modes */
            for (size_t m = 0; m < n_in; m++)
            {
                const double *row = &stat_raw[m * n_out];
                double       *dst = &c_static[m * n_out];
                double        n2  = 0.0;
                for (size_t p = 0; p < n_out; p++)
                {
                    n2 += row[p] * row[p];
                }
                const double inv = (n2 > 1.0e-24) ? (1.0 / n2) : 0.0;
                for (size_t p = 0; p < n_out; p++)
                {
                    dst[p] = row[p] * inv;
                }
            }
        }
        else if (ps_svd_pinv_transpose(stat_raw, n_in, n_out, svdlim, c_static) != 0)
        {
            goto cleanup;
        }
        if (p_mode <= 1u && ps_svd_pinv_transpose(inm_raw, n_in, n_dm, svdlim, p_pinv_d) != 0)
        {
            goto cleanup;
        }

        /* 4. Project post-poke slices: S_post[n, s, q] = sum_p c_static[s, p] * r3[q0+n, q, p] */
        s_post = (double *) calloc(len * n_in * n_in, sizeof(double));
        s_work = (double *) calloc(len * n_in * n_in, sizeof(double));
        h_raw  = (double *) calloc(len * n_in * n_in, sizeof(double));
        s_tar  = (double *) calloc(len, sizeof(double));
        w_out  = (double *) malloc(sizeof(double) * n_in);
        w_act  = (double *) malloc(sizeof(double) * n_in);
        if (!s_post || !s_work || !h_raw || !s_tar || !w_out || !w_act)
        {
            goto cleanup;
        }

        for (size_t n = 0; n < len; n++)
        {
            const double *r_sl = &r3_raw[(q0_bin + n) * n_in * n_out];
            double       *s_sl = &s_post[n * n_in * n_in];
#if defined(HAVE_MKL) || defined(HAVE_OPENBLAS)
            cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasTrans, (int) n_in, (int) n_in,
                        (int) n_out, 1.0, c_static, (int) n_out, r_sl, (int) n_out, 0.0, s_sl,
                        (int) n_in);
#else
#    ifdef _OPENMP
#        pragma omp parallel for schedule(static)
#    endif
            for (size_t s = 0; s < n_in; s++)
            {
                for (size_t q = 0; q < n_in; q++)
                {
                    double sum = 0.0;
                    for (size_t p = 0; p < n_out; p++)
                    {
                        sum += c_static[s * n_out + p] * r_sl[q * n_out + p];
                    }
                    s_sl[s * n_in + q] = sum;
                }
            }
#endif
        }

        ps_compute_energy_weights(stat_raw, inm_raw, n_in, n_out, n_dm, (int) p_energy_weight,
                                  w_out, w_act);

        /* 5. Optional two-sided Toeplitz exposure deconvolution & target step construction */
        const double texp_sec =
            (p_texp_us < 0.0f) ? ((double) nbsubfr * dt_sec) : ((double) p_texp_us * 1.0e-6);
        const double tau_tar_sec =
            (p_tau_target_us > 0.0f) ? ((double) p_tau_target_us * 1.0e-6) : 0.0;
        const double lam_dec = (p_lambda_deconv > 1.0e-9f) ? (double) p_lambda_deconv : 1.0e-9;

        int    used_deconv = 0;
        size_t n_on_deconv = 0;
        size_t n_box_dec   = (texp_sec > 0.5 * dt_sec) ? (size_t) llround(texp_sec / dt_sec) : 1;
        if (p_deconv_exp != 0 && n_box_dec >= 2 &&
            ps_deconv_twosided_toeplitz(s_post, len, n_in, n_box_dec, dt_sec, lam_dec,
                                        (double) p_deconv_tmax_ms, s_work, &n_on_deconv) == 0)
        {
            used_deconv = 1;
        }
        if (!used_deconv)
        {
            memcpy(s_work, s_post, sizeof(double) * len * n_in * n_in);
        }

        for (size_t n = 0; n < len; n++)
        {
            const double *cur  = &s_work[n * n_in * n_in];
            const double *prev = (n > 0) ? &s_work[(n - 1) * n_in * n_in] : NULL;
            double       *dst  = &h_raw[n * n_in * n_in];
            for (size_t i = 0; i < n_in * n_in; i++)
            {
                dst[i] = cur[i] - ((prev != NULL) ? prev[i] : 0.0);
            }
        }

        const double texp_tar_sec = used_deconv ? 0.0 : texp_sec;
        double       delay_sec    = (double) p_delay_us * 1.0e-6;
        if (p_delay_us < 0.0f)
        {
            delay_sec = used_deconv ? ((double) n_on_deconv * dt_sec)
                                    : ps_estimate_auto_delay(s_work, len, n_in, dt_sec,
                                                             tau_tar_sec, texp_tar_sec);
        }
        ps_build_target_step(s_tar, len, dt_sec, delay_sec, tau_tar_sec, texp_tar_sec);

        /* 6. Solve constrained normal equations directly for look-ahead kernel C[0..m_buf-1] */
        size_t n_taps = p_ntaps;
        if (n_taps == 0)
        {
            n_taps = (len / 2 < 32) ? (len / 2) : 32;
        }
        if (n_taps < 3)
        {
            n_taps = 3;
        }
        if (n_taps >= len)
        {
            n_taps = len - 1;
        }
        const size_t   m_buf    = n_taps - 1;
        const uint32_t kmode    = (p_mode <= 4u) ? p_mode : 0u;
        const double   lam_ctrl = (p_lambda_ctrl > 1.0e-9f) ? (double) p_lambda_ctrl : 1.0e-9;
        const double   lam_diff = (p_lambda_diff >= 0.0f) ? (double) p_lambda_diff : 0.0;
        const uint32_t st_rad   = (kmode == 4u)
                                      ? ((p_stencil_rad >= 1u && p_stencil_rad <= 5u)
                                             ? p_stencil_rad
                                             : 2u)
                                      : 0u;
        const uint32_t st_side  = (kmode == 4u) ? (2u * st_rad + 1u) : 0u;
        const uint32_t st_nb    = (kmode == 4u) ? (st_side * st_side) : 0u;

        if ((kmode == 3u || kmode == 4u) && ps_build_act_map(inm_raw, dmx, dmy, n_in, &amap) != 0)
        {
            goto cleanup;
        }

        c_kern = (double *) calloc(m_buf * n_in * n_in, sizeof(double));
        if (c_kern == NULL)
        {
            goto cleanup;
        }

        int solve_rc = 0;
        if (kmode == 0u)
        {
            solve_rc = ps_solve_mimo_modal(s_work, h_raw, s_tar, w_out, w_act, len, n_in, m_buf,
                                           lam_ctrl, lam_diff, c_kern);
        }
        else if (kmode == 4u)
        {
            solve_rc = ps_solve_mimo_stencil(s_work, h_raw, s_tar, w_out, w_act, &amap, len, m_buf,
                                             st_rad, st_nb, lam_ctrl, lam_diff, c_kern);
        }
        else
        {
            solve_rc = ps_solve_siso(s_work, s_tar, kmode, len, n_in, m_buf, lam_ctrl, lam_diff,
                                     c_kern);
        }
        if (solve_rc != 0)
        {
            goto cleanup;
        }

        /* 7-8. Safety gain cap and predicted shaped-response diagnostics */
        PS_DIAG_STATS diag;
        memset(&diag, 0, sizeof(diag));
        diag.max_step_gain = ps_apply_gain_cap(c_kern, m_buf, n_in, p_max_gain);
        if (ps_eval_shaped_diagnostics(s_work, h_raw, c_kern, s_tar, len, n_in, m_buf, &s_shaped,
                                       &diag) != 0)
        {
            goto cleanup;
        }

        /* 9. Optional static OPD->force zonal stencil S_STAT & forward A_FWD + MEF write */
        PS_OUT_META meta;
        memset(&meta, 0, sizeof(meta));
        meta.kmode         = kmode;
        meta.dt_sec        = dt_sec;
        meta.dmx           = (uint32_t) dmx;
        meta.dmy           = (uint32_t) dmy;
        meta.n_in          = (uint32_t) n_in;
        meta.m_buf         = (uint32_t) m_buf;
        meta.stencil_rad   = st_rad;
        meta.stencil_nb    = st_nb;
        meta.tau_tar_us    = tau_tar_sec * 1.0e6;
        meta.delay_us      = delay_sec * 1.0e6;
        meta.texp_us       = texp_sec * 1.0e6;
        meta.lam_ctrl      = lam_ctrl;
        meta.lam_diff      = lam_diff;
        meta.lam_deconv    = lam_dec;
        meta.deconv_exp    = used_deconv;
        meta.energy_weight = (p_energy_weight != 0) ? 1 : 0;
        meta.max_gain      = diag.max_step_gain;
        meta.err_before    = diag.err_before;
        meta.err_after     = diag.err_after;
        meta.ov_before_pct = diag.ov_before_pct;
        meta.ov_after_pct  = diag.ov_after_pct;
        meta.off_red_x     = diag.off_red_x;

        if (p_sstat_mode == 1u)
        {
            if (ps_build_plate_sstat(dmx, dmy, (double) p_sstat_f0_hz, (double) p_sstat_pitch_mm,
                                     (double) p_sstat_wave_c, (double) p_sstat_bend_beta,
                                     (int) p_sstat_rim_bc, (double) p_sstat_reg, &sstat_f32,
                                     &afwd_f32) != 0)
            {
                goto cleanup;
            }
            meta.has_s_stat = 1;
            meta.sstat_rad  = 2u;
            meta.sstat_nb   = 25u;
            meta.has_a_fwd  = 1;
            meta.afwd_rad   = 2u;
            meta.afwd_nb    = 25u;
        }
        else if (p_sstat_mode == 2u)
        {
            if (p_sstat_opdrm[0] == '\0' || !amap.mode_ax || !amap.mode_ay || !amap.mode_amp ||
                !amap.act2mode)
            {
                fprintf(stderr,
                        "compdmpreshaper: .sstat.mode=2 requires KMODE=3/4 and .sstat.opdrm\n");
                goto cleanup;
            }
            const uint32_t sr = (p_sstat_rad >= 1u && p_sstat_rad <= 5u) ? p_sstat_rad : 2u;
            if (ps_build_blind_sstat(p_sstat_opdrm, dmx, dmy, amap.mode_ax, amap.mode_ay,
                                     amap.mode_amp, amap.act2mode, n_in, sr, (double) p_sstat_reg,
                                     (int) p_fill_uncal, &sstat_f32) != 0)
            {
                goto cleanup;
            }
            meta.has_s_stat = 1;
            meta.sstat_rad  = sr;
            meta.sstat_nb   = (2u * sr + 1u) * (2u * sr + 1u);
        }

        if (ps_pack_and_write_kernel(p_outkernel, kmode, c_kern, inm_raw, p_pinv_d, &amap, dmx,
                                     dmy, n_in, m_buf, st_rad, st_side, st_nb, (int) p_fill_uncal,
                                     (int) p_fill_radial, sstat_f32, afwd_f32, &meta) != 0)
        {
            goto cleanup;
        }

        if (p_outpred[0] != '\0' && strcmp(p_outpred, "none") != 0)
        {
            float *pred_f32 = (float *) malloc(sizeof(float) * len * n_in * n_in);
            if (pred_f32 != NULL)
            {
                for (size_t i = 0; i < len * n_in * n_in; i++)
                {
                    pred_f32[i] = (float) s_shaped[i];
                }
                long pred_ax[3] = { (long) n_in, (long) n_in, (long) len };
                (void) ps_write_simple_fits_f32(p_outpred, pred_f32, pred_ax, dt_sec);
                free(pred_f32);
            }
        }

        o_err_before      = (float) diag.err_before;
        o_err_after       = (float) diag.err_after;
        o_err_reduction_x = (float) diag.err_red_x;
        o_ov_before_pct   = (float) diag.ov_before_pct;
        o_ov_after_pct    = (float) diag.ov_after_pct;
        o_off_reduction_x = (float) diag.off_red_x;
        o_max_step_gain   = (float) diag.max_step_gain;

        if (dcfpsptr != NULL)
        {
            fpsresync_modvar_to_fps(dcfpsptr, dcfpsbindings, dcfpsnbindings);
        }

        if (processinfo != NULL)
        {
            processinfo_WriteMessage_fmt(processinfo,
                                         "KMODE=%u M_buf=%zu dt=%.1fus err=%.2fx ov=%.1f->%.1f%% "
                                         "off=%.2fx gain=%.2fx",
                                         kmode, m_buf, dt_sec * 1.0e6, diag.err_red_x,
                                         diag.ov_before_pct, diag.ov_after_pct, diag.off_red_x,
                                         diag.max_step_gain);
        }

        ret = RETURN_SUCCESS;

    cleanup:
        free(afwd_f32);
        free(sstat_f32);
        ps_free_act_map(&amap);
        free(s_shaped);
        free(c_kern);
        free(w_act);
        free(w_out);
        free(s_tar);
        free(h_raw);
        free(s_work);
        free(s_post);
        free(p_pinv_d);
        free(c_static);
        free(stat_raw);
        free(inm_raw);
        free(r3_raw);
        break;
    }
    MILK_PROCINFO_END(self);
    DEBUG_TRACE_FEXIT();
    return ret;
}

const MILK_RUNNABLE runnable_computeCalib_compute_dm_preshaper = {
    .kind = MILK_RUNNABLE_FPS,
    .app = {
        .fps_name         = "cacaocc-compdmpreshaper",
        .cmdkey           = "compdmpreshaper",
        .description      = "Synthesize high-rate look-ahead DM pre-shaper kernel from 3D RM",
        .description_long = "Computes a causal, unity-DC-gain look-ahead DM command pre-shaper "
                            "kernel from a raw 3D response matrix (cacaoac-measdynresp) using "
                            "regularized time-domain model matching without WFS sinc-null "
                            "inversion instability.",
    },
    .srcfile = __FILE__,
    MILK_PARAMS_REF(cacaocc_compdmpreshaper),
    .compute = compdmpreshaper_compute,
};

EXPORT_FPSEXEC(cacao, "cacaocc-compdmpreshaper", runnable_computeCalib_compute_dm_preshaper);
