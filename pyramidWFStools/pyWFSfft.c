// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

#ifndef _GNU_SOURCE
#    define _GNU_SOURCE
#endif

/**
 * @file    pyWFSfft.c
 * @brief   Real-time 2D-FFT Gauss-Newton Pyramid WFS reconstructor (`cacao-fpsexec-pywfsfft`)
 *
 * Drop-in nonlinear Fourier-optics replacement for `wfs2cmodeval-<N>` (linear MVM). Reads dark-
 * subtracted positive intensity frames (`aol<N>_imWFS0`, triggered on `aol<N>_imWFS2`), solves the
 * calibrated Poisson-RON 2D-FFT Gauss-Newton phase retrieval problem with multi-grid Cold TURBO +
 * PSOL/EOF-guided Hot-Start RTI and reduced-chi2 shock fallback, and projects the full-pupil phase
 * onto the CACAO DM control modal basis (`aol<N>_modevalWFS`).
 */

#include <fitsio.h>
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
#include "pywfs_fft_core.h"
#include "pywfs_fft_dict.h"
#include "pywfs_fft_fisher.h"

/* ================================================================
 * 1.  LOCAL PARAMETER VARIABLES
 * ============================================================= */

static uint32_t p_loopindex                                = 1;
static char     p_inwfs[FUNCTION_PARAMETER_STRMAXLEN]      = "aol1_imWFS0";
static char     p_outcoeff[FUNCTION_PARAMETER_STRMAXLEN]   = "aol1_modevalWFS";
static char     p_outrecgain[FUNCTION_PARAMETER_STRMAXLEN] = "";
static char     p_outrecvar[FUNCTION_PARAMETER_STRMAXLEN]  = "";
static char     p_outfishdiag[FUNCTION_PARAMETER_STRMAXLEN] = "";
static char     p_outfishblk[FUNCTION_PARAMETER_STRMAXLEN]  = "";
static char     p_outphi[FUNCTION_PARAMETER_STRMAXLEN]     = "";
static char     p_outamp[FUNCTION_PARAMETER_STRMAXLEN]     = "";
static char     p_outres[FUNCTION_PARAMETER_STRMAXLEN]     = "";
static char     p_inresmask[FUNCTION_PARAMETER_STRMAXLEN]  = "";
static char     p_indm[FUNCTION_PARAMETER_STRMAXLEN]       = "";
static char     p_inpf[FUNCTION_PARAMETER_STRMAXLEN]       = "";
static char     p_inpfstat[FUNCTION_PARAMETER_STRMAXLEN]   = "";
static char     p_inmzpo[FUNCTION_PARAMETER_STRMAXLEN]     = "";
static char     p_caldir[FUNCTION_PARAMETER_STRMAXLEN]     = "../conf/pywfsfft";
static char     p_dictdir[FUNCTION_PARAMETER_STRMAXLEN]    = "";
static float    p_mzpo_gain                                = 1.0f;

static uint32_t p_nthreads      = 4;
static int32_t  p_base_cpu      = -1; /* >=0 pins threads to [base_cpu..base_cpu+nth-1] */
static int32_t  p_hotstart_mode     = 1; /* 0=cold TURBO, 1=PSOL DM, 2=EOF-guided, 3=temporal */
static int32_t  p_reg_mode          = 1; /* 0=legacy pixel Lap, 1=null-space R_null (auto fallback) */
static uint32_t p_n_gn_c            = 2;
static uint32_t p_n_cg_c            = 3;
static uint32_t p_n_gn_f_cold       = 2;
static uint32_t p_n_cg_f_cold       = 2;
static uint32_t p_n_gn_rti          = 1;
static uint32_t p_n_cg_rti          = 2;
static int64_t  p_rti_coarse        = 1;
static uint32_t p_n_gn_c_warm       = 1;
static uint32_t p_n_gn_f_warm       = 1;
static uint32_t p_dict_k            = 5;
static float    p_dict_max_dist     = 0.0f;
static uint32_t p_n_mode_hot        = 512;
static float    p_lam_lap           = 0.50f;
static float    p_lam_null          = 0.35f;
static float    p_lam_l2            = 0.01f;
static float    p_faint_noise_max   = 0.0f;
static uint32_t p_ws_jacobi         = 2;
static float    p_ws_ema            = 0.0f;
static float    p_lam_lap_amp       = 30.0f;
static float    p_lam_l2_amp        = 8.0f;
static float    p_ron_e             = 0.50f;
static float    p_gamma             = 0.96f;
static float    p_gamma_amp         = 0.95f;
static float    p_lat_fr            = 2.50f;
static float    p_eof_beta          = 0.50f;
static float    p_chi2_cold_thr     = 2.5f;
static float    p_early_chi2        = 0.0f;
static float    p_early_step        = 0.0f;
static float    p_coarse_step_tol   = 0.0f;
static float    p_cg_rel_tol        = 0.0f;
static uint32_t p_refine_max_gn     = 3;
static uint32_t p_refine_ncg        = 2;
static int64_t  p_refine_coarse     = 1;
static float    p_refine_step_tol   = 0.025f;
static float    p_refine_chi2_tol   = 1.05f;
static int32_t  p_fast_mode         = 1; /* 0=standard, 1=Tier 1 pre-stage (default), 2=Tier 2 zero-CG */
static int64_t  p_pub_phi           = 0;
static int64_t  p_solve_amp         = 0;
static int64_t  p_pub_amp           = 0;
static int64_t  p_pub_res           = 0;
static int64_t  p_res_fresh_fwd     = 0;
static int64_t  p_use_alpha         = 1;
static int64_t  p_flux_conserve     = 1;
static float    p_alpha_ema         = 0.04f;
static uint32_t p_gemv_prec         = 1;
static uint32_t p_spin_us           = 2000;
static int32_t  p_fish_mode         = 0; /* 0=static, 1=async live coarse, 2=async live fine */
static int64_t  p_fish_marginal     = 1; /* 1=Schur marginal (B_perp + S_cal), 0=conditional m2p */
static uint32_t p_fish_nmode        = 64;
static uint32_t p_fish_nthreads     = 4;
static int32_t  p_fish_base_cpu     = -1;
static uint32_t p_fish_nprobe       = 16;
static uint32_t p_fish_stride       = 1;
static int64_t  p_reset             = 0;

/* Live FPS output telemetry */
static uint64_t o_nframes      = 0;
static uint64_t o_n_cold       = 0;
static uint64_t o_n_dict_hit   = 0;
static uint64_t o_n_dict_miss  = 0;
static uint64_t o_n_dict_skip  = 0;
static float    o_dict_dt_us   = 0.0f;
static float    o_dict_dist1   = 0.0f;
static float    o_chi2_pred    = 0.0f;
static float    o_chi2         = 0.0f;
static float    o_rms_rad      = 0.0f;
static float    o_scint_rms    = 0.0f;
static float    o_flux_ph      = 0.0f;
static float    o_coh_sr       = 1.0f;
static float    o_recgain_med  = 1.0f;
static float    o_dt_us          = 0.0f;
static float    o_gn_c_avg       = 0.0f;
static float    o_gn_f_avg       = 0.0f;
static float    o_cg_f_avg       = 0.0f;
static float    o_refine_gn_avg  = 0.0f;
static float    o_refine_dt_us   = 0.0f;
static uint64_t o_refine_preempt = 0;
static uint64_t o_fast_hits      = 0;
static float    o_t2_og_med      = 1.0f;
static uint64_t o_fish_updates   = 0;
static float    o_fish_dt_us   = 0.0f;
static float    o_fish_og_med  = 1.0f;

#define FPS_PARAMS_PYWFSFFT(X)                                                                   \
    X(".AOloopindex", &p_loopindex, FPTYPE_UINT32, 0,                                            \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT, "AO loop index")                                  \
    X(".inwfs", p_inwfs, FPTYPE_STREAMNAME, 1,                                                   \
      FPFLAG_DEFAULT_INPUT | FPFLAG_PRIMARY_CLI_INPUT, "input dark-sub WFS intensity stream")    \
    X(".outcoeff", p_outcoeff, FPTYPE_STREAMNAME, 1,                                             \
      FPFLAG_DEFAULT_INPUT | FPFLAG_PRIMARY_CLI_INPUT, "output modal WFS coefficients")          \
    X(".outrecgain", p_outrecgain, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,\
      "optional live reconstructor modal transfer stream (e.g. aolN_wfsRecGain)")                \
    X(".outrecvar", p_outrecvar, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,  \
      "optional live single-frame modal noise variance stream (e.g. aolN_wfsRecVar)")            \
    X(".outsensdiag", p_outfishdiag, FPTYPE_STREAMNAME, 0,                                       \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                   \
      "optional unregularized live modal sensitivity diagonal stream (e.g. aolN_wfsSensDiag)")   \
    X(".outsensblk", p_outfishblk, FPTYPE_STREAMNAME, 0,                                         \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                   \
      "optional unregularized modal sensitivity block stream [sens_nmode^2] (aolN_wfsSensBlk)")  \
    X(".outphi", p_outphi, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,        \
      "optional 2D reconstructed pupil phase stream [rad]")                                      \
    X(".outamp", p_outamp, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,        \
      "optional 2D reconstructed pupil beam amplitude stream (A0*exp(chi))")                     \
    X(".outres", p_outres, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,        \
      "optional 2D signed normalized monochromatic WFS residual stream (Y_norm - I_hat_norm)")   \
    X(".inresmask", p_inresmask, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,  \
      "optional WFS detector mask stream (e.g. aol1_wfsmask) for outres normalization")          \
    X(".indm", p_indm, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,            \
      "optional DM modal stream (aolN_modevalDM) for PSOL hot-start")                            \
    X(".inpf", p_inpf, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,            \
      "optional EOF prediction stream (aolN_modevalPF) for EOF hot-start")                       \
    X(".inpfstat", p_inpfstat, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,    \
      "optional EOF active status stream (aolN_outPFstat)")                                      \
    X(".inmzpo", p_inmzpo, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,        \
      "optional modal zero-point offset stream (e.g. aol2_mzpo) subtracted from outcoeff")       \
    X(".mzpo_gain", &p_mzpo_gain, FPTYPE_FLOAT32, 0,                                             \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "optical-gain scale applied to inmzpo subtraction")                                        \
    X(".caldir", p_caldir, FPTYPE_DIRNAME, 1,                                                    \
      FPFLAG_DEFAULT_INPUT | FPFLAG_PRIMARY_CLI_INPUT,                                           \
      "calibration directory (from cacao-fpsexec-pywfsfftcal)")                                  \
    X(".dictdir", p_dictdir, FPTYPE_DIRNAME, 0,                                                  \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                   \
      "optional libgric warm-start dictionary directory (empty=disabled)")                       \
    X(".nthreads", &p_nthreads, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,       \
      "worker threads for 2D FFT & modal projection")                                            \
    X(".base_cpu", &p_base_cpu, FPTYPE_INT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,        \
      "base CPU for same-CCD pinning (-1=auto per loopindex, -2=none)")                          \
    X(".hotstart_mode", &p_hotstart_mode, FPTYPE_INT32, 0,                                       \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "0=cold TURBO, 1=PSOL DM, 2=EOF-guided, 3=temporal warm-start")                            \
    X(".reg_mode", &p_reg_mode, FPTYPE_INT32, 0,                                                 \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "0=legacy pixel Lap, 1=null-space R_null (auto fallback to 0 if uncalibrated)")            \
    X(".n_gn_c", &p_n_gn_c, FPTYPE_UINT32, 0,                                                    \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "coarse GN iters (cold TURBO)") \
    X(".n_cg_c", &p_n_cg_c, FPTYPE_UINT32, 0,                                                    \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "coarse CG iters (cold TURBO)") \
    X(".n_gn_f_cold", &p_n_gn_f_cold, FPTYPE_UINT32, 0,                                          \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "fine GN iters (cold TURBO)")   \
    X(".n_cg_f_cold", &p_n_cg_f_cold, FPTYPE_UINT32, 0,                                          \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "fine CG iters (cold TURBO)")   \
    X(".n_gn_rti", &p_n_gn_rti, FPTYPE_UINT32, 0,                                                \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "fine GN iters (hot-start RTI)")\
    X(".n_cg_rti", &p_n_cg_rti, FPTYPE_UINT32, 0,                                                \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "fine CG iters (hot-start RTI)")\
    X(".rti_coarse", &p_rti_coarse, FPTYPE_ONOFF, 0,                                             \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "run 1 coarse-delta V-cycle before fine RTI (eliminates low-order lag at 0 extra fine FFTs)")\
    X(".n_gn_c_warm", &p_n_gn_c_warm, FPTYPE_UINT32, 0,                                          \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "coarse GN iters for libgric WarmMG (default 1)")                                          \
    X(".n_gn_f_warm", &p_n_gn_f_warm, FPTYPE_UINT32, 0,                                          \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "fine GN iters for libgric WarmMG (default 1)")                                            \
    X(".dict_k", &p_dict_k, FPTYPE_UINT32, 0,                                                    \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "libgric k-NN neighbors for CircIDW warm-start (default 5)")                               \
    X(".dict_max_dist", &p_dict_max_dist, FPTYPE_FLOAT32, 0,                                     \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "optional 1-NN distance OOD cap for libgric warm-start (0=coarse chi2 gate only)")         \
    X(".n_mode_hot", &p_n_mode_hot, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,   \
      "leading modes used for DM/EOF hot-start synthesis")                                       \
    X(".lam_lap", &p_lam_lap, FPTYPE_FLOAT32, 0,                                                 \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "spider-aware Laplacian weight")\
    X(".lam_null", &p_lam_null, FPTYPE_FLOAT32, 0,                                               \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "null-space Laplacian weight R_null (reg_mode=1, default 0.35)")                           \
    X(".lam_l2", &p_lam_l2, FPTYPE_FLOAT32, 0,                                                   \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "weak L2 phase damping weight") \
    X(".faint_noise_max_rad", &p_faint_noise_max, FPTYPE_FLOAT32, 0,                             \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "optional faint-star proportional modal safety floor [rad RMS] (0=off)")                   \
    X(".ws_jacobi", &p_ws_jacobi, FPTYPE_UINT32, 0,                                              \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "branch-safe warm-start Jacobi steps on phi_init (reg_mode=1, default 2)")                 \
    X(".ws_ema", &p_ws_ema, FPTYPE_FLOAT32, 0,                                                   \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "optional faint-star warm-start EMA blend weight on phi_init (0=off, 0.5=faint)")          \
    X(".lam_lap_amp", &p_lam_lap_amp, FPTYPE_FLOAT32, 0,                                         \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "MAP Laplacian smoothness weight on log-amplitude scintillation chi")                      \
    X(".lam_l2_amp", &p_lam_l2_amp, FPTYPE_FLOAT32, 0,                                           \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "MAP L2 prior weight on log-amplitude scintillation chi")                                  \
    X(".ron_e", &p_ron_e, FPTYPE_FLOAT32, 0,                                                     \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "WFS readout noise [e- RMS]")   \
    X(".gamma", &p_gamma, FPTYPE_FLOAT32, 0,                                                     \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "hot-start phase decay gamma")  \
    X(".gamma_amp", &p_gamma_amp, FPTYPE_FLOAT32, 0,                                             \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "hot-start log-amplitude decay gamma_amp")                                                 \
    X(".lat_fr", &p_lat_fr, FPTYPE_FLOAT32, 0,                                                   \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "DM/EOF ring lag [frames]")     \
    X(".eof_beta", &p_eof_beta, FPTYPE_FLOAT32, 0,                                               \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "EOF hot-start step weight")    \
    X(".chi2_cold_thr", &p_chi2_cold_thr, FPTYPE_FLOAT32, 0,                                     \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "reduced-chi2 threshold triggering Cold TURBO rescue (0=off)")                             \
    X(".early_chi2", &p_early_chi2, FPTYPE_FLOAT32, 0,                                           \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "dynamic fine GN early-stop reduced-chi2 threshold (0=off, e.g. 1.15)")                    \
    X(".early_step", &p_early_step, FPTYPE_FLOAT32, 0,                                           \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "dynamic fine GN early-stop max step_rms [rad] (0=off, e.g. 0.35)")                        \
    X(".coarse_step_tol", &p_coarse_step_tol, FPTYPE_FLOAT32, 0,                                 \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "dynamic coarse GN early-stop max step_rms [rad] (0=off, e.g. 0.15)")                      \
    X(".cg_rel_tol", &p_cg_rel_tol, FPTYPE_FLOAT32, 0,                                           \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "dynamic inner CG relative preconditioned residual tol (0=off, e.g. 0.08)")                \
    X(".refine_max_gn", &p_refine_max_gn, FPTYPE_UINT32, 0,                                      \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "max inter-frame Phase-B refinement fine GN iters after handoff (0=off)")                  \
    X(".refine_ncg", &p_refine_ncg, FPTYPE_UINT32, 0,                                            \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "inner CG iters per Phase-B refinement GN step (default 2)")                               \
    X(".refine_coarse", &p_refine_coarse, FPTYPE_ONOFF, 0,                                       \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "run coarse-delta V-cycle first in Phase-B refinement when Phase A skipped coarse")        \
    X(".refine_step_tol", &p_refine_step_tol, FPTYPE_FLOAT32, 0,                                 \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "Phase-B refinement converged stop threshold on step_rms [rad] (default 0.025)")           \
    X(".refine_chi2_tol", &p_refine_chi2_tol, FPTYPE_FLOAT32, 0,                                 \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "Phase-B refinement converged stop threshold on reduced chi2 (0=off, default 1.05)")       \
    X(".fast_mode", &p_fast_mode, FPTYPE_INT32, 0,                                               \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "0=standard, 1=Tier 1 Phase-B pre-stage, 2=Tier 2 zero-CG local-derivative Phase A")       \
    X(".pub_phi", &p_pub_phi, FPTYPE_ONOFF, 0,                                                   \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "publish 2D outphi stream")     \
    X(".solve_amp", &p_solve_amp, FPTYPE_ONOFF, 0,                                               \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "jointly solve pupil beam amplitude/scintillation chi alongside phase")                    \
    X(".pub_amp", &p_pub_amp, FPTYPE_ONOFF, 0,                                                   \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "publish 2D outamp stream")     \
    X(".pub_res", &p_pub_res, FPTYPE_ONOFF, 0,                                                   \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "publish 2D signed monochromatic residual outres stream (after modevalWFS)")               \
    X(".res_fresh_fwd", &p_res_fresh_fwd, FPTYPE_ONOFF, 0,                                       \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "recompute exact post-solve forward FFT for outres (OFF=0 extra FFTs in RTI mode)")        \
    X(".use_alpha", &p_use_alpha, FPTYPE_ONOFF, 0,                                               \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "jointly fit incoherent super-Nyquist halo alpha (restores HF OG & eliminates bias)")      \
    X(".flux_conserve", &p_flux_conserve, FPTYPE_ONOFF, 0,                                       \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "conserve detector flux across finite focal-mask spill (~4% aberrated energy loss)")       \
    X(".alpha_ema", &p_alpha_ema, FPTYPE_FLOAT32, 0,                                             \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "causal EMA smoothing rate for halo alpha (0.04=smooth, 1.0=instant per-frame)")           \
    X(".gemv_prec", &p_gemv_prec, FPTYPE_UINT32, 0,                                              \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "p2m modal GEMV precision: 0=FP32, 1=FP16+scale (default), 2=BF16")                        \
    X(".spin_us", &p_spin_us, FPTYPE_UINT32, 0,                                                  \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "worker pool inter-frame spin window [us] before sleep (0=immediate sleep)")               \
    X(".sens_mode", &p_fish_mode, FPTYPE_INT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,      \
      "modal sensitivity matrix mode: 0=static flat-WF scaled, 1=async live coarse, 2=async live fine") \
    X(".sens_marginal", &p_fish_marginal, FPTYPE_ONOFF, 0,                                       \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                   \
      "marginal modal sensitivity accounting for unmodeled modes (ON=exact marginal, OFF=cond)") \
    X(".sens_nmode", &p_fish_nmode, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,   \
      "coupled leading modes M_lo for sensitivity block stream (default 64, max 256)")           \
    X(".sens_nthreads", &p_fish_nthreads, FPTYPE_UINT32, 0,                                      \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                   \
      "background worker threads for async live sensitivity (sens_mode=1 or 2)")                 \
    X(".sens_base_cpu", &p_fish_base_cpu, FPTYPE_INT32, 0,                                       \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                   \
      "base CPU for sensitivity worker pinning (-1=auto offset from RTI, -2=none)")              \
    X(".sens_nprobe", &p_fish_nprobe, FPTYPE_UINT32, 0,                                          \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                   \
      "fine-grid radial optical-gain probe modes for m >= sens_nmode (0=off)")                   \
    X(".sens_stride", &p_fish_stride, FPTYPE_UINT32, 0,                                          \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "min frame stride between async sensitivity snapshot submissions")                         \
    X(".reset", &p_reset, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,               \
      "reset hot-start phase memory")                                                            \
    X(".out.nframes", &o_nframes, FPTYPE_UINT64, 0, FPFLAG_DEFAULT_OUTPUT | FPFLAG_WRITERUN,     \
      "frames solved")                                                                           \
    X(".out.n_cold", &o_n_cold, FPTYPE_UINT64, 0, FPFLAG_DEFAULT_OUTPUT | FPFLAG_WRITERUN,       \
      "cold TURBO frames")                                                                       \
    X(".out.n_dict_hit", &o_n_dict_hit, FPTYPE_UINT64, 0,                                        \
      FPFLAG_DEFAULT_OUTPUT | FPFLAG_WRITERUN, "libgric dictionary WarmMG hits")                 \
    X(".out.n_dict_miss", &o_n_dict_miss, FPTYPE_UINT64, 0,                                      \
      FPFLAG_DEFAULT_OUTPUT | FPFLAG_WRITERUN, "libgric dictionary OOD/chi2 rejections")         \
    X(".out.n_dict_skip", &o_n_dict_skip, FPTYPE_UINT64, 0,                                      \
      FPFLAG_DEFAULT_OUTPUT | FPFLAG_WRITERUN, "cold frames bypassing dict via chi2(0) gate")    \
    X(".out.dict_dt_us", &o_dict_dt_us, FPTYPE_FLOAT32, 0,                                       \
      FPFLAG_DEFAULT_OUTPUT | FPFLAG_WRITERUN, "last libgric lookup+CircIDW wall time [us]")     \
    X(".out.dict_dist1", &o_dict_dist1, FPTYPE_FLOAT32, 0,                                       \
      FPFLAG_DEFAULT_OUTPUT | FPFLAG_WRITERUN, "last libgric 1-NN feature distance")             \
    X(".out.chi2_pred", &o_chi2_pred, FPTYPE_FLOAT32, 0,                                         \
      FPFLAG_DEFAULT_OUTPUT | FPFLAG_WRITERUN, "pre-RTI predicted reduced-chi2")                 \
    X(".out.chi2", &o_chi2, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT | FPFLAG_WRITERUN,          \
      "post-solve reduced-chi2")                                                                 \
    X(".out.rms_rad", &o_rms_rad, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT | FPFLAG_WRITERUN,    \
      "reconstructed pupil phase RMS [rad]")                                                     \
    X(".out.scint_rms", &o_scint_rms, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT | FPFLAG_WRITERUN,\
      "reconstructed log-amplitude chi RMS (~0.5 * intensity scint RMS)")                        \
    X(".out.flux_ph", &o_flux_ph, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT | FPFLAG_WRITERUN,    \
      "frame positive total flux [ph/ADU]")                                                      \
    X(".out.coh_sr", &o_coh_sr, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT | FPFLAG_WRITERUN,      \
      "jointly estimated high-freq coherent Strehl (1 - alpha)")                                 \
    X(".out.recgain_med", &o_recgain_med, FPTYPE_FLOAT32, 0,                                     \
      FPFLAG_DEFAULT_OUTPUT | FPFLAG_WRITERUN,                                                   \
      "median live reconstructor modal transfer H_reg (1.0 when R_mod=0)")                       \
    X(".out.dt_us", &o_dt_us, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT | FPFLAG_WRITERUN,        \
      "EMA per-frame solve wall time [us]")                                                      \
    X(".out.gn_c_avg", &o_gn_c_avg, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT | FPFLAG_WRITERUN,  \
      "EMA actual coarse GN iterations executed per frame")                                      \
    X(".out.gn_f_avg", &o_gn_f_avg, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT | FPFLAG_WRITERUN,  \
      "EMA actual fine GN iterations executed per frame")                                        \
    X(".out.cg_f_avg", &o_cg_f_avg, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT | FPFLAG_WRITERUN,  \
      "EMA actual fine CG iterations executed per frame")                                        \
    X(".out.refine_gn_avg", &o_refine_gn_avg, FPTYPE_FLOAT32, 0,                                 \
      FPFLAG_DEFAULT_OUTPUT | FPFLAG_WRITERUN,                                                   \
      "EMA Phase-B inter-frame refinement GN iters completed per frame")                         \
    X(".out.refine_dt_us", &o_refine_dt_us, FPTYPE_FLOAT32, 0,                                   \
      FPFLAG_DEFAULT_OUTPUT | FPFLAG_WRITERUN,                                                   \
      "EMA Phase-B inter-frame refinement wall time [us]")                                       \
    X(".out.refine_preempt", &o_refine_preempt, FPTYPE_UINT64, 0,                                \
      FPFLAG_DEFAULT_OUTPUT | FPFLAG_WRITERUN,                                                   \
      "count of Phase-B refinements preempted by new WFS frame arrival")                         \
    X(".out.fast_hits", &o_fast_hits, FPTYPE_UINT64, 0,                                          \
      FPFLAG_DEFAULT_OUTPUT | FPFLAG_WRITERUN,                                                   \
      "frames served by Tier 1/2 pre-staged fast path")                                          \
    X(".out.t2_og_med", &o_t2_og_med, FPTYPE_FLOAT32, 0,                                         \
      FPFLAG_DEFAULT_OUTPUT | FPFLAG_WRITERUN,                                                   \
      "median Tier-2 self-calibrated radial optical-gain factor s_b")                            \
    X(".out.sens_updates", &o_fish_updates, FPTYPE_UINT64, 0,                                    \
      FPFLAG_DEFAULT_OUTPUT | FPFLAG_WRITERUN, "completed async live sensitivity updates")       \
    X(".out.sens_dt_us", &o_fish_dt_us, FPTYPE_FLOAT32, 0,                                       \
      FPFLAG_DEFAULT_OUTPUT | FPFLAG_WRITERUN, "EMA async live sensitivity wall time [us]")      \
    X(".out.sens_og_med", &o_fish_og_med, FPTYPE_FLOAT32, 0,                                     \
      FPFLAG_DEFAULT_OUTPUT | FPFLAG_WRITERUN, "median live sensitivity optical gain vs flat-WF")

MILK_PARAMS_DEFINE(pyWFSfft, FPS_PARAMS_PYWFSFFT);

/* ================================================================
 * 2.  FITS CALIBRATION LOADER HELPERS
 * ============================================================= */

static float *pywfs_load_fits_f32(const char *path, long *naxis1_out, long *naxis2_out)
{
    fitsfile *fptr   = NULL;
    int       status = 0;
    if (fits_open_file(&fptr, path, READONLY, &status) != 0)
    {
        fprintf(stderr, "[pyWFSfft] ERROR: failed to open FITS '%s' (cfitsio=%d)\n", path, status);
        return NULL;
    }
    int  naxis = 0;
    long naxes[4] = { 1, 1, 1, 1 };
    fits_get_img_dim(fptr, &naxis, &status);
    fits_get_img_size(fptr, 4, naxes, &status);
    if (status != 0 || naxis < 1)
    {
        fits_close_file(fptr, &status);
        return NULL;
    }
    size_t nelem = (size_t) naxes[0] * (size_t) (naxis >= 2 ? naxes[1] : 1);
    float *buf   = (float *) pywfs_aligned_calloc(nelem, sizeof(float));
    if (buf == NULL)
    {
        fits_close_file(fptr, &status);
        return NULL;
    }
    int anynul = 0;
    fits_read_img(fptr, TFLOAT, 1, (LONGLONG) nelem, NULL, buf, &anynul, &status);
    fits_close_file(fptr, &status);
    if (status != 0)
    {
        free(buf);
        fprintf(stderr, "[pyWFSfft] ERROR: failed reading FITS '%s' (cfitsio=%d)\n", path, status);
        return NULL;
    }
    if (naxis1_out != NULL) *naxis1_out = naxes[0];
    if (naxis2_out != NULL) *naxis2_out = (naxis >= 2) ? naxes[1] : 1;
    return buf;
}

static uint8_t *pywfs_load_fits_u8(const char *path, long *naxis1_out, long *naxis2_out)
{
    fitsfile *fptr   = NULL;
    int       status = 0;
    if (fits_open_file(&fptr, path, READONLY, &status) != 0)
    {
        fprintf(stderr, "[pyWFSfft] ERROR: failed to open FITS '%s' (cfitsio=%d)\n", path, status);
        return NULL;
    }
    int  naxis = 0;
    long naxes[4] = { 1, 1, 1, 1 };
    fits_get_img_dim(fptr, &naxis, &status);
    fits_get_img_size(fptr, 4, naxes, &status);
    if (status != 0 || naxis < 1)
    {
        fits_close_file(fptr, &status);
        return NULL;
    }
    size_t   nelem = (size_t) naxes[0] * (size_t) (naxis >= 2 ? naxes[1] : 1);
    uint8_t *buf   = (uint8_t *) calloc(nelem > 0u ? nelem : 1u, sizeof(uint8_t));
    if (buf == NULL)
    {
        fits_close_file(fptr, &status);
        return NULL;
    }
    int anynul = 0;
    fits_read_img(fptr, TBYTE, 1, (LONGLONG) nelem, NULL, buf, &anynul, &status);
    fits_close_file(fptr, &status);
    if (status != 0)
    {
        free(buf);
        return NULL;
    }
    if (naxis1_out != NULL) *naxis1_out = naxes[0];
    if (naxis2_out != NULL) *naxis2_out = (naxis >= 2) ? naxes[1] : 1;
    return buf;
}

static int pywfs_detect_l3_cores(void)
{
    FILE *fp = fopen("/sys/devices/system/cpu/cpu0/cache/index3/shared_cpu_list", "r");
    if (fp != NULL)
    {
        int a = 0, b = 0;
        int n = fscanf(fp, "%d-%d", &a, &b);
        fclose(fp);
        if (n == 2 && b >= a)
        {
            int c = b - a + 1;
            if (c >= 4 && c <= 64)
            {
                return c;
            }
        }
    }
    return 8;
}

static int pywfs_ctx_load_caldir(
    pywfs_fft_ctx_t *ctx,
    const char      *caldir,
    int              nthreads,
    int              base_cpu,
    int              n_mode_hot_req)
{
    memset(ctx, 0, sizeof(*ctx));
    char path[FUNCTION_PARAMETER_STRMAXLEN + 64];

    long nwf_x = 0, nwf_y = 0, nf_x = 0, nf_y = 0, pg_x = 0, pg_y = 0;
    snprintf(path, sizeof(path), "%s/pup_amp_f.fits", caldir);
    float *pup_f = pywfs_load_fits_f32(path, &nwf_x, &nwf_y);
    snprintf(path, sizeof(path), "%s/pup_mask_f.fits", caldir);
    uint8_t *mask_f = pywfs_load_fits_u8(path, NULL, NULL);
    snprintf(path, sizeof(path), "%s/mfoc_re_f.fits", caldir);
    float *mre_f = pywfs_load_fits_f32(path, &nf_x, &nf_y);
    snprintf(path, sizeof(path), "%s/mfoc_im_f.fits", caldir);
    float *mim_f = pywfs_load_fits_f32(path, NULL, NULL);
    snprintf(path, sizeof(path), "%s/pg_f.fits", caldir);
    float *pg_f = pywfs_load_fits_f32(path, &pg_x, &pg_y);
    snprintf(path, sizeof(path), "%s/i_inc_f.fits", caldir);
    float *iinc_f = pywfs_load_fits_f32(path, NULL, NULL);

    if (!pup_f || !mask_f || !mre_f || !mim_f || !pg_f || nf_x != nf_y || pg_x != pg_y ||
        (nf_x != pg_x && nf_x != 2 * pg_x) || nwf_x != nf_x / 2)
    {
        fprintf(stderr, "[pyWFSfft] ERROR: invalid fine calibration files in '%s'\n", caldir);
        free(pup_f); free(mask_f); free(mre_f); free(mim_f); free(pg_f); free(iinc_f);
        return -1;
    }
    int rc = pywfs_level_init_ex(&ctx->fine, (int) nf_x, (int) pg_x, pup_f, mask_f, mre_f, mim_f,
                                 pg_f, iinc_f);
    free(pup_f); free(mask_f); free(mre_f); free(mim_f); free(pg_f); free(iinc_f);
    if (rc != 0)
    {
        fprintf(stderr, "[pyWFSfft] ERROR: unsupported fine grid N=%ld (cam=%ld)\n", nf_x, pg_x);
        return -1;
    }
    snprintf(path, sizeof(path), "%s/i_bg_f.fits", caldir);
    if (access(path, R_OK) == 0)
    {
        long   bgx = 0, bgy = 0;
        float *ibg_f = pywfs_load_fits_f32(path, &bgx, &bgy);
        if (ibg_f != NULL && bgx == pg_x && bgy == pg_y)
        {
            pywfs_level_set_ibg(&ctx->fine, ibg_f);
        }
        free(ibg_f);
    }

    /* Load optional coarse 2x2 binned level */
    long nc_x = 0, nc_y = 0;
    snprintf(path, sizeof(path), "%s/pup_amp_c.fits", caldir);
    float *pup_c = pywfs_load_fits_f32(path, NULL, NULL);
    snprintf(path, sizeof(path), "%s/pup_mask_c.fits", caldir);
    uint8_t *mask_c = pywfs_load_fits_u8(path, NULL, NULL);
    snprintf(path, sizeof(path), "%s/mfoc_re_c.fits", caldir);
    float *mre_c = pywfs_load_fits_f32(path, &nc_x, &nc_y);
    snprintf(path, sizeof(path), "%s/mfoc_im_c.fits", caldir);
    float *mim_c = pywfs_load_fits_f32(path, NULL, NULL);
    snprintf(path, sizeof(path), "%s/pg_c.fits", caldir);
    float *pg_c = pywfs_load_fits_f32(path, NULL, NULL);
    snprintf(path, sizeof(path), "%s/i_inc_c.fits", caldir);
    float *iinc_c = pywfs_load_fits_f32(path, NULL, NULL);
    if (pup_c && mask_c && mre_c && mim_c && pg_c && nc_x == nc_y && nc_x == nf_x / 2)
    {
        if (pywfs_level_init(&ctx->coarse, (int) nc_x, pup_c, mask_c, mre_c, mim_c, pg_c, iinc_c) ==
            0)
        {
            snprintf(path, sizeof(path), "%s/i_bg_c.fits", caldir);
            if (access(path, R_OK) == 0)
            {
                long   bgx = 0, bgy = 0;
                float *ibg_c = pywfs_load_fits_f32(path, &bgx, &bgy);
                if (ibg_c != NULL && bgx == nc_x && bgy == nc_y)
                {
                    pywfs_level_set_ibg(&ctx->coarse, ibg_c);
                }
                free(ibg_c);
            }
            ctx->has_coarse = 1;
            pywfs_ctx_init_prolong_table(ctx);
        }
    }
    free(pup_c); free(mask_c); free(mre_c); free(mim_c); free(pg_c); free(iinc_c);

    /* Load p2m.fits [n_mode, n_pup_f] and m2p.fits [n_mode, n_pup_f] */
    long p2m_cols = 0, p2m_rows = 0;
    snprintf(path, sizeof(path), "%s/p2m.fits", caldir);
    float *p2m_raw = pywfs_load_fits_f32(path, &p2m_cols, &p2m_rows);
    snprintf(path, sizeof(path), "%s/m2p.fits", caldir);
    float *m2p_raw = pywfs_load_fits_f32(path, NULL, NULL);
    if (!p2m_raw || !m2p_raw || p2m_cols != ctx->fine.n_pup || p2m_rows < 1)
    {
        fprintf(stderr, "[pyWFSfft] ERROR: p2m/m2p mismatch (%ldx%ld vs n_pup=%d)\n",
                p2m_rows, p2m_cols, ctx->fine.n_pup);
        free(p2m_raw);
        free(m2p_raw);
        free(ctx->prol_i);
        free(ctx->prol_w);
        pywfs_level_free(&ctx->fine);
        if (ctx->has_coarse) pywfs_level_free(&ctx->coarse);
        return -1;
    }

    int nm          = (int) p2m_rows;
    int np          = ctx->fine.n_pup;
    int np_pad      = ctx->fine.n_pup_pad;
    ctx->n_mode     = nm;
    ctx->n_mode_hot = (n_mode_hot_req > 0 && n_mode_hot_req < nm) ? n_mode_hot_req : nm;

    ctx->p2m = (float *) pywfs_aligned_calloc((size_t) nm * (size_t) np_pad, sizeof(float));
    ctx->m2p = (float *) pywfs_aligned_calloc((size_t) ctx->n_mode_hot * (size_t) np_pad,
                                              sizeof(float));
    for (int r = 0; r < nm; r++)
    {
        memcpy(ctx->p2m + (size_t) r * (size_t) np_pad,
               p2m_raw + (size_t) r * (size_t) np,
               (size_t) np * sizeof(float));
    }
    for (int r = 0; r < ctx->n_mode_hot; r++)
    {
        memcpy(ctx->m2p + (size_t) r * (size_t) np_pad,
               m2p_raw + (size_t) r * (size_t) np,
               (size_t) np * sizeof(float));
    }
    pywfs_ctx_init_junc_dm(ctx, m2p_raw);
    free(p2m_raw);
    pywfs_ctx_init_lowprec_ex(ctx, (int) p_gemv_prec);

    /* Optionally initialize Tier-2 zero-CG local-derivative modal tables (only when fast_mode==2) */
    if (p_fast_mode == 2)
    {
        float *t2_cm   = NULL;
        float *t2_nv   = NULL;
        float *t2_fm   = NULL;
        long   cmx = 0, cmy = 0, nvx = 0, nvy = 0, fmx = 0, fmy = 0;
        int    cm_dim = 0;
        snprintf(path, sizeof(path), "%s/mode_cov_marg_blk.fits", caldir);
        if (access(path, R_OK) == 0)
        {
            t2_cm = pywfs_load_fits_f32(path, &cmx, &cmy);
            if (t2_cm != NULL && cmx == cmy && cmx > 0) cm_dim = (int) cmx;
            else { free(t2_cm); t2_cm = NULL; }
        }
        snprintf(path, sizeof(path), "%s/mode_nvar.fits", caldir);
        if (access(path, R_OK) == 0)
        {
            t2_nv = pywfs_load_fits_f32(path, &nvx, &nvy);
            if (t2_nv != NULL && nvx * nvy < nm) { free(t2_nv); t2_nv = NULL; }
        }
        snprintf(path, sizeof(path), "%s/mode_fish_m.fits", caldir);
        if (access(path, R_OK) == 0)
        {
            t2_fm = pywfs_load_fits_f32(path, &fmx, &fmy);
            if (t2_fm != NULL && fmx * fmy < nm) { free(t2_fm); t2_fm = NULL; }
        }
        if (pywfs_ctx_init_tier2(ctx, m2p_raw, t2_cm, cm_dim, t2_nv, t2_fm, (int) p_gemv_prec) != 0)
        {
            fprintf(stderr,
                    "[pyWFSfft] WARNING: Tier-2 init failed (missing Fisher tables); falling back to Tier 1\n");
        }
        free(t2_cm);
        free(t2_nv);
        free(t2_fm);
    }
    free(m2p_raw);

    /* Optionally load null-space regularizer R_null (B_null or Q-factorized) & Fisher tables */
    char bpath[FUNCTION_PARAMETER_STRMAXLEN + 64];
    char qpath[FUNCTION_PARAMETER_STRMAXLEN + 64];
    char dpath[FUNCTION_PARAMETER_STRMAXLEN + 64];
    snprintf(bpath, sizeof(bpath), "%s/b_null.fits", caldir);
    snprintf(qpath, sizeof(qpath), "%s/q_dm.fits", caldir);
    snprintf(dpath, sizeof(dpath), "%s/rnull_diag.fits", caldir);
    if (access(dpath, R_OK) == 0 && (access(bpath, R_OK) == 0 || access(qpath, R_OK) == 0))
    {
        long   bn_x = 0, bn_y = 0, rd_x = 0, rd_y = 0, qx = 0, qy = 0;
        float *b_raw = (access(bpath, R_OK) == 0) ? pywfs_load_fits_f32(bpath, &bn_x, &bn_y) : NULL;
        if (b_raw != NULL && (bn_x != np || bn_y <= 0))
        {
            free(b_raw);
            b_raw = NULL;
            bn_y  = 0;
        }
        /* Skip unused q_dm.fits (~50 MB) when dense b_null.fits is loaded & faint modal floor is off */
        const int need_q = (b_raw == NULL || p_faint_noise_max > 0.0f) ? 1 : 0;
        float    *q_raw  = (need_q && access(qpath, R_OK) == 0)
                               ? pywfs_load_fits_f32(qpath, &qx, &qy)
                               : NULL;
        float    *rdiag  = pywfs_load_fits_f32(dpath, &rd_x, &rd_y);
        if (q_raw != NULL && (qx != np || qy != nm))
        {
            free(q_raw);
            q_raw = NULL;
        }
        if (rdiag != NULL && rd_x * rd_y >= np && (b_raw != NULL || q_raw != NULL))
        {
            float *mfish_t = NULL;
            float *mnvar_m = NULL;
            long   fx = 0, fy = 0, vx = 0, vy = 0;
            snprintf(path, sizeof(path), "%s/mode_fish.fits", caldir);
            if (access(path, R_OK) == 0)
            {
                mfish_t = pywfs_load_fits_f32(path, &fx, &fy);
                if (mfish_t != NULL && fx != nm) { free(mfish_t); mfish_t = NULL; }
            }
            snprintf(path, sizeof(path), "%s/mode_nvar.fits", caldir);
            if (access(path, R_OK) == 0)
            {
                mnvar_m = pywfs_load_fits_f32(path, &vx, &vy);
                if (mnvar_m != NULL && vx * vy < nm) { free(mnvar_m); mnvar_m = NULL; }
            }
            const float *mfish_q = (mfish_t != NULL) ? mfish_t : NULL;
            const float *mnvar_q = (mfish_t != NULL && fy >= 2) ? (mfish_t + nm) : NULL;
            pywfs_ctx_init_rnull(ctx, b_raw, (int) bn_y, q_raw, rdiag, mfish_q, mnvar_q, mnvar_m,
                                 nthreads);
            pywfs_ctx_rnull_drop_unused(ctx, (int) p_gemv_prec);
            free(mfish_t);
            free(mnvar_m);
        }
        free(b_raw);
        free(q_raw);
        free(rdiag);
    }

    ctx->flux_trans_ema = 1.0f;
    ctx->phi_prev       = (float *) pywfs_aligned_calloc((size_t) np_pad, sizeof(float));
    ctx->chi_prev    = (float *) pywfs_aligned_calloc((size_t) np_pad, sizeof(float));
    ctx->dm_ring     = (float *) pywfs_aligned_calloc((size_t) PYWFS_FFT_RING_LEN * (size_t) nm,
                                                      sizeof(float));
    ctx->pf_ring     = (float *) pywfs_aligned_calloc((size_t) PYWFS_FFT_RING_LEN * (size_t) nm,
                                                      sizeof(float));
    ctx->dm_del_prev = (float *) pywfs_aligned_calloc((size_t) nm, sizeof(float));
    ctx->pf_del_prev = (float *) pywfs_aligned_calloc((size_t) nm, sizeof(float));
    ctx->dm_del_cur  = (float *) pywfs_aligned_calloc((size_t) nm, sizeof(float));
    ctx->pf_del_cur  = (float *) pywfs_aligned_calloc((size_t) nm, sizeof(float));
    ctx->delta_c     = (float *) pywfs_aligned_calloc((size_t) nm, sizeof(float));

    int eff_base_cpu = base_cpu;
    if (eff_base_cpu == -1 && nthreads > 1)
    {
        /* Pin threads to whole L3 cache domains (e.g. 8-core EPYC CCDs) on large multi-CCD
         * servers so all 2D FFT / CG threads [0..min(nth,8)-1] stay inside one L3 domain (zero
         * cross-CCD transpose traffic) while extra R_null threads spill into the adjacent L3 on
         * the same NUMA node with zero inter-stage overlap. */
        long ncpus    = sysconf(_SC_NPROCESSORS_ONLN);
        int  l3_cores = pywfs_detect_l3_cores();
        int  stride   = ((nthreads + l3_cores - 1) / l3_cores) * l3_cores;
        int  base_off = ((32 + l3_cores - 1) / l3_cores) * l3_cores;
        int  cand     = base_off +
                        (int) ((p_loopindex > 0u ? (p_loopindex - 1u) : 0u) * (uint32_t) stride);
        int  numa_lim = (ncpus >= 128L) ? 128 : (int) ncpus;
        eff_base_cpu  = (ncpus >= 64L && cand + nthreads <= numa_lim) ? cand : -2;
    }
    pywfs_pool_init(&ctx->pool, nthreads, eff_base_cpu);
    return 0;
}

static void pywfs_ctx_free(pywfs_fft_ctx_t *ctx)
{
    pywfs_pool_free(&ctx->pool);
    pywfs_level_free(&ctx->fine);
    if (ctx->has_coarse)
    {
        pywfs_level_free(&ctx->coarse);
    }
    pywfs_ctx_free_rnull(ctx);
    pywfs_ctx_free_fast(ctx);
    free(ctx->prol_i);
    free(ctx->prol_w);
    free(ctx->p2m);
    free(ctx->p2m_f16);
    free(ctx->p2m_f16_scale);
    free(ctx->p2m_bf16);
    free(ctx->phi_bf16);
    free(ctx->m2p);
    free(ctx->junc_eval_idx);
    free(ctx->junc_eval_out);
    free(ctx->junc_act_idx);
    free(ctx->junc_int_p);
    free(ctx->junc_int_q);
    free(ctx->m2p_T);
    free(ctx->m2p_T_f16);
    free(ctx->m2p_T_f16_sc);
    free(ctx->m2p_T_bf16);
    free(ctx->dm_del_pad);
    free(ctx->dm_del_bf16);
    free(ctx->phi_prev);
    free(ctx->chi_prev);
    free(ctx->dm_ring);
    free(ctx->pf_ring);
    free(ctx->dm_del_prev);
    free(ctx->pf_del_prev);
    free(ctx->dm_del_cur);
    free(ctx->pf_del_cur);
    free(ctx->delta_c);
    memset(ctx, 0, sizeof(*ctx));
}

/* ================================================================
 * 3.  MAIN FPS COMPUTE LOOP
 * ============================================================= */

static int pywfs_try_attach_shm(const char *sname, IMGID *out, IMAGE *imgarr, long nimg)
{
    if (sname == NULL || sname[0] == '\0')
    {
        return 0;
    }
    const char *shmdir = getenv("MILK_SHM_DIR");
    if (shmdir == NULL || shmdir[0] == '\0')
    {
        shmdir = "/milk/shm";
    }
    char shmpath[512];
    snprintf(shmpath, sizeof(shmpath), "%s/%s.im.shm", shmdir, sname);
    if (access(shmpath, R_OK) != 0)
    {
        return 0;
    }
    (void) read_sharedmem_image(sname, imgarr, nimg);
    *out = imgid_make_from_name(sname);
    resolveIMGID(out, ERRMODE_NULL, imgarr, nimg);
    return (out->ID != -1) ? 1 : 0;
}

typedef struct
{
    const IMAGE       *wfs;
    uint64_t           wfs_cnt0;
    const IMAGE       *trig;
    uint64_t           trig_cnt0;
    const PROCESSINFO *pi;
} pywfs_preempt_ctx_t;

static int pywfs_check_new_data_arrived(void *vuser)
{
    const pywfs_preempt_ctx_t *pc = (const pywfs_preempt_ctx_t *) vuser;
    if (pc->pi != NULL && processinfo_exit_requested((PROCESSINFO *) pc->pi))
    {
        return 1;
    }
    if (pc->wfs != NULL && pc->wfs->md != NULL &&
        __atomic_load_n(&pc->wfs->md->cnt0, __ATOMIC_ACQUIRE) != pc->wfs_cnt0)
    {
        return 1;
    }
    if (pc->trig != NULL && pc->trig->md != NULL &&
        __atomic_load_n(&pc->trig->md->cnt0, __ATOMIC_ACQUIRE) != pc->trig_cnt0)
    {
        return 1;
    }
    return 0;
}

static MILK_HOT errno_t pyWFSfft_compute(const MILK_RUNNABLE *self)
{
    DEBUG_TRACE_FSTART();
    errno_t ret = RETURN_SUCCESS;

    pywfs_fft_ctx_t ctx;
    if (pywfs_ctx_load_caldir(&ctx, p_caldir, (int) p_nthreads, (int) p_base_cpu,
                              (int) p_n_mode_hot) != 0)
    {
        DEBUG_TRACE_FEXIT();
        return RETURN_FAILURE;
    }
    pywfs_pool_set_spin_us(&ctx.pool, p_spin_us);
    uint32_t last_spin_us = p_spin_us;

    IMGID img_wfs = imgid_make_from_name(p_inwfs);
    resolveIMGID(&img_wfs, ERRMODE_WARN, dcimg, dcnimg);
    if (img_wfs.ID == -1)
    {
        fprintf(stderr, "[pyWFSfft] ERROR: input WFS stream '%s' not found\n", p_inwfs);
        pywfs_ctx_free(&ctx);
        DEBUG_TRACE_FEXIT();
        return RETURN_FAILURE;
    }

    uint32_t wx = img_wfs.md->size[0];
    uint32_t wy = (img_wfs.md->naxis >= 2) ? img_wfs.md->size[1] : 1u;
    if ((int) wx != ctx.fine.N_cam || (int) wy != ctx.fine.N_cam)
    {
        fprintf(stderr, "[pyWFSfft] ERROR: input stream '%s' (%ux%u) != cal N_cam=%d (N=%d)\n",
                p_inwfs, wx, wy, ctx.fine.N_cam, ctx.fine.N);
        pywfs_ctx_free(&ctx);
        DEBUG_TRACE_FEXIT();
        return RETURN_FAILURE;
    }

    /* Output modal stream aol<N>_modevalWFS [n_mode x 1] */
    IMGID img_out = stream_connect_create_2Df32(p_outcoeff, (uint32_t) ctx.n_mode, 1u);

    /* Optional full uint8 coarse island ID map (supports K > 7 islands in CircIDW) */
    if (ctx.has_coarse && ctx.coarse.wf_quad != NULL)
    {
        char f_islc[FUNCTION_PARAMETER_STRMAXLEN + 64];
        snprintf(f_islc, sizeof(f_islc), "%s/island_id_c.fits", p_caldir);
        long     ix = 0, iy = 0;
        uint8_t *islc = pywfs_load_fits_u8(f_islc, &ix, &iy);
        if (islc != NULL && ix == ctx.coarse.n_wf && iy == ctx.coarse.n_wf)
        {
            memcpy(ctx.coarse.wf_quad, islc,
                   (size_t) ctx.coarse.n_wf * (size_t) ctx.coarse.n_wf * sizeof(uint8_t));
        }
        free(islc);
    }

    /* Optional in-process libgric shock / petal-ambiguity warm-start dictionary */
    pywfs_dict_t dict;
    memset(&dict, 0, sizeof(dict));
    if (p_dictdir[0] != '\0')
    {
        if (pywfs_dict_load(&dict, &ctx, p_dictdir) == 0)
        {
            ctx.dict = &dict;
        }
        else
        {
            fprintf(stderr,
                    "[pyWFSfft] WARNING: dictionary load failed; continuing without dict\n");
        }
    }

    /* Optional live reconstructor modal gain & Fisher noise variance streams */
    IMGID img_recgain  = { .ID = -1 };
    IMGID img_recvar   = { .ID = -1 };
    IMGID img_fishdiag = { .ID = -1 };
    IMGID img_fishblk  = { .ID = -1 };
    if (p_outrecgain[0] != '\0')
    {
        img_recgain = stream_connect_create_2Df32(p_outrecgain, (uint32_t) ctx.n_mode, 1u);
        for (int mi = 0; mi < ctx.n_mode; mi++) img_recgain.im->array.F[mi] = 1.0f;
        ImageStreamIO_UpdateIm(img_recgain.im);
    }
    if (p_outrecvar[0] != '\0')
    {
        img_recvar = stream_connect_create_2Df32(p_outrecvar, (uint32_t) ctx.n_mode, 1u);
    }

    const int want_fisher = (p_outfishdiag[0] != '\0' || p_outfishblk[0] != '\0');
    int       fish_blk_dim = (p_fish_nmode > 0u) ? (int) p_fish_nmode : 64;
    if (fish_blk_dim > ctx.n_mode) fish_blk_dim = ctx.n_mode;
    if (fish_blk_dim > PYWFS_FISH_MAX_BLK) fish_blk_dim = PYWFS_FISH_MAX_BLK;

    if (p_outfishdiag[0] != '\0')
    {
        img_fishdiag = stream_connect_create_2Df32(p_outfishdiag, (uint32_t) ctx.n_mode, 1u);
    }
    if (p_outfishblk[0] != '\0')
    {
        img_fishblk = stream_connect_create_2Df32(p_outfishblk, (uint32_t) fish_blk_dim,
                                                  (uint32_t) fish_blk_dim);
    }

    pywfs_fisher_t fisher;
    memset(&fisher, 0, sizeof(fisher));
    if (want_fisher)
    {
        char   fpath[FUNCTION_PARAMETER_STRMAXLEN + 64];
        float *cal_fm  = NULL;
        float *cal_fb  = NULL;
        float *cal_cm  = NULL;
        float *m2p_all = NULL;
        long   fmx = 0, fmy = 0, fbx = 0, fby = 0, cmx = 0, cmy = 0, m2x = 0, m2y = 0;
        int    has_fm = 0, fb_dim = 0, cm_dim = 0;

        snprintf(fpath, sizeof(fpath), "%s/mode_fish_m.fits", p_caldir);
        if (access(fpath, R_OK) == 0)
        {
            cal_fm = pywfs_load_fits_f32(fpath, &fmx, &fmy);
            if (cal_fm != NULL && fmx * fmy >= ctx.n_mode) has_fm = 1;
            else { free(cal_fm); cal_fm = NULL; }
        }
        snprintf(fpath, sizeof(fpath), "%s/mode_fish_blk.fits", p_caldir);
        if (access(fpath, R_OK) == 0)
        {
            cal_fb = pywfs_load_fits_f32(fpath, &fbx, &fby);
            if (cal_fb != NULL && fbx == fby && fbx > 0) fb_dim = (int) fbx;
            else { free(cal_fb); cal_fb = NULL; }
        }
        if (p_fish_marginal)
        {
            snprintf(fpath, sizeof(fpath), "%s/mode_cov_marg_blk.fits", p_caldir);
            if (access(fpath, R_OK) == 0)
            {
                cal_cm = pywfs_load_fits_f32(fpath, &cmx, &cmy);
                if (cal_cm != NULL && cmx == cmy && cmx > 0) cm_dim = (int) cmx;
                else { free(cal_cm); cal_cm = NULL; }
            }
        }
        if (p_fish_mode >= 1)
        {
            snprintf(fpath, sizeof(fpath), "%s/m2p.fits", p_caldir);
            if (access(fpath, R_OK) == 0)
            {
                m2p_all = pywfs_load_fits_f32(fpath, &m2x, &m2y);
                if (m2p_all != NULL && (m2x != ctx.fine.n_pup || m2y != ctx.n_mode))
                {
                    free(m2p_all);
                    m2p_all = NULL;
                }
            }
        }

        int eff_fish_cpu = p_fish_base_cpu;
        if (eff_fish_cpu == -1 && p_fish_nthreads > 1u)
        {
            long ncpus = sysconf(_SC_NPROCESSORS_ONLN);
            int  cand  = 64 + (int) ((p_loopindex > 0u ? (p_loopindex - 1u) : 0u) * 16u);
            if (ncpus >= 96L && cand + (int) p_fish_nthreads <= (int) ncpus)
            {
                eff_fish_cpu = cand;
            }
            else
            {
                eff_fish_cpu = -2;
            }
        }
        if (pywfs_fisher_init(&fisher, &ctx, p_fish_mode, (int) p_fish_marginal, fish_blk_dim,
                              (int) p_fish_nprobe, (int) p_fish_nthreads, eff_fish_cpu, cal_fm,
                              has_fm, cal_fb, fb_dim, cal_cm, cm_dim, m2p_all,
                              (img_fishblk.ID != -1) ? img_fishblk.im : NULL) != 0)
        {
            fprintf(stderr, "[pyWFSfft] WARNING: Fisher engine init failed; disabling Fisher\n");
        }
        free(cal_fm);
        free(cal_fb);
        free(cal_cm);
        free(m2p_all);
    }

    /* Release FP32 p2m shadow once Fisher init is done when running low-precision GEMV (~34-43 MB) */
    if (p_gemv_prec >= 1u && (ctx.has_f16 || ctx.has_bf16) && ctx.p2m != NULL)
    {
        free(ctx.p2m);
        ctx.p2m = NULL;
    }

    /* Optional 2D phase, beam amplitude, and monochromatic residual streams */
    IMGID img_phi     = { .ID = -1 };
    IMGID img_amp     = { .ID = -1 };
    IMGID img_res     = { .ID = -1 };
    IMGID img_resmask = { .ID = -1 };
    if (p_outphi[0] != '\0')
    {
        img_phi = stream_connect_create_2Df32(p_outphi, (uint32_t) ctx.fine.n_wf,
                                              (uint32_t) ctx.fine.n_wf);
    }
    if (p_outamp[0] != '\0')
    {
        img_amp = stream_connect_create_2Df32(p_outamp, (uint32_t) ctx.fine.n_wf,
                                              (uint32_t) ctx.fine.n_wf);
    }
    if (p_outres[0] != '\0')
    {
        img_res = stream_connect_create_2Df32(p_outres, (uint32_t) ctx.fine.N_cam,
                                              (uint32_t) ctx.fine.N_cam);
    }
    (void) pywfs_try_attach_shm(p_inresmask, &img_resmask, dcimg, dcnimg);

    /* Optional DM / EOF / modal-ZPO streams (attach via SHM if already present) */
    IMGID img_dm     = { .ID = -1 };
    IMGID img_pf     = { .ID = -1 };
    IMGID img_pfstat = { .ID = -1 };
    IMGID img_mzpo   = { .ID = -1 };
    (void) pywfs_try_attach_shm(p_indm, &img_dm, dcimg, dcnimg);
    (void) pywfs_try_attach_shm(p_inpf, &img_pf, dcimg, dcnimg);
    (void) pywfs_try_attach_shm(p_inpfstat, &img_pfstat, dcimg, dcnimg);
    (void) pywfs_try_attach_shm(p_inmzpo, &img_mzpo, dcimg, dcnimg);

    float *wfs_copy =
        (float *) pywfs_aligned_calloc((size_t) ctx.fine.N_cam * (size_t) ctx.fine.N_cam,
                                       sizeof(float));
    float *out_buf     = (float *) pywfs_aligned_calloc((size_t) ctx.n_mode, sizeof(float));
    float *recgain_buf  = (float *) pywfs_aligned_calloc((size_t) ctx.n_mode, sizeof(float));
    float *recvar_buf   = (float *) pywfs_aligned_calloc((size_t) ctx.n_mode, sizeof(float));
    float *fishdiag_buf = (img_fishdiag.ID != -1)
                              ? (float *) pywfs_aligned_calloc((size_t) ctx.n_mode, sizeof(float))
                              : NULL;
    float *fishblk_buf  = (img_fishblk.ID != -1 && fisher.active && fisher.mode == 0)
                              ? (float *) pywfs_aligned_calloc(
                                    (size_t) fisher.n_blk * (size_t) fisher.n_blk, sizeof(float))
                              : NULL;
    float *phi_2d      = (float *) pywfs_aligned_calloc((size_t) ctx.fine.n_wf * (size_t) ctx.fine.n_wf,
                                                        sizeof(float));
    float *amp_2d   = (float *) pywfs_aligned_calloc((size_t) ctx.fine.n_wf * (size_t) ctx.fine.n_wf,
                                                     sizeof(float));
    float *res_2d   = (img_res.ID != -1)
                          ? (float *) pywfs_aligned_calloc(
                                (size_t) ctx.fine.N_cam * (size_t) ctx.fine.N_cam, sizeof(float))
                          : NULL;

    o_nframes     = 0u;
    o_n_cold      = 0u;
    o_n_dict_hit  = 0u;
    o_n_dict_miss = 0u;
    o_n_dict_skip = 0u;
    o_dict_dt_us  = 0.0f;
    o_dict_dist1  = 0.0f;
    o_chi2_pred   = 0.0f;
    o_chi2      = 0.0f;
    o_rms_rad   = 0.0f;
    o_scint_rms = 0.0f;
    o_flux_ph      = 0.0f;
    o_recgain_med  = 1.0f;
    o_dt_us          = 0.0f;
    o_gn_c_avg       = 0.0f;
    o_gn_f_avg       = 0.0f;
    o_cg_f_avg       = 0.0f;
    o_refine_gn_avg  = 0.0f;
    o_refine_dt_us   = 0.0f;
    o_refine_preempt = 0u;
    o_fast_hits      = 0u;
    o_t2_og_med      = 1.0f;
    o_fish_updates   = 0u;
    o_fish_dt_us     = 0.0f;
    o_fish_og_med    = 1.0f;

    struct timespec ts_prev_end         = { 0, 0 };
    struct timespec ts_prev_start       = { 0, 0 };
    int             has_prev_end        = 0;
    int             has_prev_start      = 0;
    float           idle_ema_us         = 0.0f;
    float           frame_period_ema_us = 0.0f;
    float           prestage_ema_us     = 0.0f;
    float           outres_ema_us       = 0.0f;
    int             slow_per_streak     = 0;
    int             spin_throttled      = 0;

    IMGID img_trig = { .ID = -1 };
    MILK_PROCINFO_INIT(self)
    if (processinfo != NULL && processinfo->triggerstreamname[0] != '\0' &&
        strcmp(processinfo->triggerstreamname, p_inwfs) != 0)
    {
        (void) pywfs_try_attach_shm(processinfo->triggerstreamname, &img_trig, dcimg, dcnimg);
    }
    MILK_PROCINFO_LOOPSTART(self)
    {
        uint64_t wfs_cnt0  = __atomic_load_n(&img_wfs.md->cnt0, __ATOMIC_ACQUIRE);
        uint64_t trig_cnt0 = (img_trig.ID != -1)
                                 ? __atomic_load_n(&img_trig.md->cnt0, __ATOMIC_ACQUIRE)
                                 : 0u;
        if (p_reset)
        {
            ctx.has_prev       = 0;
            ctx.ref_valid      = 0;
            ctx.alpha_ema      = 0.0f;
            ctx.flux_trans_ema = 1.0f;
            ctx.ring_cnt       = 0u;
            pywfs_ctx_reset_fast(&ctx);
            frame_period_ema_us = 0.0f;
            prestage_ema_us     = 0.0f;
            outres_ema_us       = 0.0f;
            slow_per_streak     = 0;
            memset(ctx.fine.chi, 0, (size_t) ctx.fine.n_pup_pad * sizeof(float));
            if (ctx.chi_prev != NULL)
            {
                memset(ctx.chi_prev, 0, (size_t) ctx.fine.n_pup_pad * sizeof(float));
            }
            if (ctx.rnull.phi_ema != NULL)
            {
                memset(ctx.rnull.phi_ema, 0, (size_t) ctx.fine.n_pup_pad * sizeof(float));
            }
            p_reset = 0;
        }
        if (p_spin_us != last_spin_us)
        {
            pywfs_pool_set_spin_us(&ctx.pool, p_spin_us);
            last_spin_us   = p_spin_us;
            spin_throttled = 0;
        }

        /* Lazy-attach optional DM/PF/ZPO streams if created after startup (rate-limited) */
        if ((o_nframes % 100u) == 0u)
        {
            if (img_dm.ID == -1 && p_indm[0] != '\0')
            {
                (void) pywfs_try_attach_shm(p_indm, &img_dm, dcimg, dcnimg);
            }
            if (img_pf.ID == -1 && p_inpf[0] != '\0')
            {
                (void) pywfs_try_attach_shm(p_inpf, &img_pf, dcimg, dcnimg);
            }
            if (img_pfstat.ID == -1 && p_inpfstat[0] != '\0')
            {
                (void) pywfs_try_attach_shm(p_inpfstat, &img_pfstat, dcimg, dcnimg);
            }
            if (img_mzpo.ID == -1 && p_inmzpo[0] != '\0')
            {
                (void) pywfs_try_attach_shm(p_inmzpo, &img_mzpo, dcimg, dcnimg);
            }
            if (img_resmask.ID == -1 && p_inresmask[0] != '\0')
            {
                (void) pywfs_try_attach_shm(p_inresmask, &img_resmask, dcimg, dcnimg);
            }
        }

        /* Snapshot input WFS intensity frame */
        const size_t npix = (size_t) ctx.fine.N_cam * (size_t) ctx.fine.N_cam;
        if (img_wfs.md->datatype == _DATATYPE_FLOAT)
        {
            memcpy(wfs_copy, img_wfs.im->array.F, npix * sizeof(float));
        }
        else if (img_wfs.md->datatype == _DATATYPE_UINT16)
        {
            for (size_t i = 0; i < npix; i++)
            {
                wfs_copy[i] = (float) img_wfs.im->array.UI16[i];
            }
        }
        else
        {
            for (size_t i = 0; i < npix; i++)
            {
                wfs_copy[i] = (float) img_wfs.im->array.D[i];
            }
        }

        const float *dm_ptr = NULL;
        const float *pf_ptr = NULL;
        const float *ps_ptr = NULL;
        if (img_dm.ID != -1 && img_dm.md->datatype == _DATATYPE_FLOAT &&
            (int) img_dm.md->nelement >= ctx.n_mode)
        {
            dm_ptr = img_dm.im->array.F;
        }
        if (img_pf.ID != -1 && img_pf.md->datatype == _DATATYPE_FLOAT &&
            (int) img_pf.md->nelement >= ctx.n_mode)
        {
            pf_ptr = img_pf.im->array.F;
        }
        if (img_pfstat.ID != -1 && img_pfstat.md->datatype == _DATATYPE_FLOAT &&
            (int) img_pfstat.md->nelement >= ctx.n_mode)
        {
            ps_ptr = img_pfstat.im->array.F;
        }

        pywfs_solve_cfg_t scfg;
        scfg.hotstart_mode       = p_hotstart_mode;
        scfg.reg_mode            = p_reg_mode;
        scfg.use_alpha           = (int) p_use_alpha;
        scfg.flux_conserve       = (int) p_flux_conserve;
        scfg.gemv_prec           = (int) p_gemv_prec;
        scfg.solve_amp           = (int) p_solve_amp;
        scfg.alpha_ema_rate      = p_alpha_ema;
        scfg.n_gn_c              = (int) p_n_gn_c;
        scfg.n_cg_c              = (int) p_n_cg_c;
        scfg.n_gn_f_cold         = (int) p_n_gn_f_cold;
        scfg.n_cg_f_cold         = (int) p_n_cg_f_cold;
        scfg.n_gn_rti            = (int) p_n_gn_rti;
        scfg.n_cg_rti            = (int) p_n_cg_rti;
        scfg.rti_coarse          = (int) p_rti_coarse;
        scfg.lam_lap             = p_lam_lap;
        scfg.lam_null            = p_lam_null;
        scfg.lam_l2              = p_lam_l2;
        scfg.faint_noise_max_rad = p_faint_noise_max;
        scfg.ws_jacobi           = (int) p_ws_jacobi;
        scfg.ws_ema              = p_ws_ema;
        scfg.lam_lap_amp         = p_lam_lap_amp;
        scfg.lam_l2_amp          = p_lam_l2_amp;
        scfg.ron_e               = p_ron_e;
        scfg.gamma               = p_gamma;
        scfg.gamma_amp           = p_gamma_amp;
        scfg.lat_fr              = p_lat_fr;
        scfg.eof_beta            = p_eof_beta;
        scfg.chi2_cold_thr       = p_chi2_cold_thr;
        scfg.use_dict            = dict.active ? 1 : 0;
        scfg.dict_k              = (int) p_dict_k;
        scfg.n_gn_c_warm         = (int) p_n_gn_c_warm;
        scfg.n_gn_f_warm         = (int) p_n_gn_f_warm;
        scfg.dict_max_dist       = p_dict_max_dist;
        scfg.early_chi2_thr      = p_early_chi2;
        scfg.early_step_tol      = p_early_step;
        scfg.coarse_step_tol     = p_coarse_step_tol;
        scfg.cg_rel_tol          = p_cg_rel_tol;
        scfg.fast_mode           = (int) p_fast_mode;

        struct timespec ts0, ts1;
        clock_gettime(CLOCK_MONOTONIC, &ts0);
        if (has_prev_start)
        {
            float per_us = (float) (((double) (ts0.tv_sec - ts_prev_start.tv_sec) * 1e6) +
                                    ((double) (ts0.tv_nsec - ts_prev_start.tv_nsec) * 1e-3));
            if (per_us >= 100.0f && per_us <= 200000.0f)
            {
                if (frame_period_ema_us <= 1.0f)
                {
                    frame_period_ema_us = per_us;
                    slow_per_streak     = 0;
                }
                else if (per_us < 1.5f * frame_period_ema_us)
                {
                    float a = (per_us < frame_period_ema_us) ? 0.20f : 0.08f;
                    frame_period_ema_us += a * (per_us - frame_period_ema_us);
                    slow_per_streak = 0;
                }
                else
                {
                    slow_per_streak++;
                    if (slow_per_streak >= 4)
                    {
                        frame_period_ema_us = per_us;
                        slow_per_streak     = 0;
                    }
                }
            }
        }
        ts_prev_start  = ts0;
        has_prev_start = 1;
        if (has_prev_end)
        {
            float idle_us = (float) (((double) (ts0.tv_sec - ts_prev_end.tv_sec) * 1e6) +
                                     ((double) (ts0.tv_nsec - ts_prev_end.tv_nsec) * 1e-3));
            if (idle_us < 0.0f) idle_us = 0.0f;
            idle_ema_us = (o_nframes <= 1u) ? idle_us : (0.85f * idle_ema_us + 0.15f * idle_us);
            if (p_spin_us > 30u && o_nframes >= 8u)
            {
                if (!spin_throttled && idle_ema_us > 1.25f * (float) p_spin_us)
                {
                    pywfs_pool_set_inter_spin_us(&ctx.pool, 30u);
                    spin_throttled = 1;
                }
                else if (spin_throttled && idle_ema_us < 0.85f * (float) p_spin_us)
                {
                    pywfs_pool_set_inter_spin_us(&ctx.pool, p_spin_us);
                    spin_throttled = 0;
                }
            }
        }
        pywfs_solve_stats_t stats;
        pywfs_fft_solve_frame_ex(&ctx, wfs_copy, dm_ptr, pf_ptr, ps_ptr, &scfg, out_buf,
                                 (img_recgain.ID != -1) ? recgain_buf : NULL,
                                 (img_recvar.ID != -1) ? recvar_buf : NULL, &stats);
        clock_gettime(CLOCK_MONOTONIC, &ts1);
        ts_prev_end  = ts1;
        has_prev_end = 1;
        float dt_us = (float) (((double) (ts1.tv_sec - ts0.tv_sec) * 1e6) +
                               ((double) (ts1.tv_nsec - ts0.tv_nsec) * 1e-3));

        /* Publish live wfsRecGain BEFORE modevalWFS so mfilt reads synchronized gain on trigger */
        if (img_recgain.ID != -1)
        {
            img_recgain.md->write = 1;
            memcpy(img_recgain.im->array.F, recgain_buf, (size_t) ctx.n_mode * sizeof(float));
            processinfo_update_output_stream(processinfo, img_recgain.im, img_wfs.im);
        }
        if (img_recvar.ID != -1)
        {
            img_recvar.md->write = 1;
            memcpy(img_recvar.im->array.F, recvar_buf, (size_t) ctx.n_mode * sizeof(float));
            processinfo_update_output_stream(processinfo, img_recvar.im, img_wfs.im);
        }
        if (fisher.active && (fishdiag_buf != NULL || fishblk_buf != NULL))
        {
            pywfs_fisher_eval_rt(&fisher, stats.flux_ph, stats.coh_sr, p_ron_e, fishdiag_buf,
                                 fishblk_buf);
            if (fishdiag_buf != NULL)
            {
                img_fishdiag.md->write = 1;
                memcpy(img_fishdiag.im->array.F, fishdiag_buf,
                       (size_t) ctx.n_mode * sizeof(float));
                processinfo_update_output_stream(processinfo, img_fishdiag.im, img_wfs.im);
            }
            if (fishblk_buf != NULL)
            {
                img_fishblk.md->write = 1;
                memcpy(img_fishblk.im->array.F, fishblk_buf,
                       (size_t) fisher.n_blk * (size_t) fisher.n_blk * sizeof(float));
                processinfo_update_output_stream(processinfo, img_fishblk.im, img_wfs.im);
            }
        }

        /* Apply optional modal zero-point offset (exact analogue of acquWFS.WFSzpogain * wfszpo) */
        if (img_mzpo.ID != -1 && img_mzpo.md->datatype == _DATATYPE_FLOAT &&
            (int) img_mzpo.md->nelement >= ctx.n_mode)
        {
            const float zg = isfinite(p_mzpo_gain) ? p_mzpo_gain : 1.0f;
            if (zg != 0.0f)
            {
                const float *zpo = img_mzpo.im->array.F;
                for (int mi = 0; mi < ctx.n_mode; mi++)
                {
                    out_buf[mi] -= zg * zpo[mi];
                }
            }
        }

        /* Publish modal output to aol<N>_modevalWFS */
        img_out.md->write = 1;
        memcpy(img_out.im->array.F, out_buf, (size_t) ctx.n_mode * sizeof(float));
        processinfo_update_output_stream(processinfo, img_out.im, img_wfs.im);

        /* Non-blocking snapshot handoff for async live Fisher worker (AFTER modevalWFS!) */
        if (fisher.active && fisher.mode >= 1)
        {
            uint32_t fstr = (p_fish_stride > 0u) ? p_fish_stride : 1u;
            if ((o_nframes % (uint64_t) fstr) == 0u)
            {
                float alpha_snap = (1.0f - stats.coh_sr > 0.0f) ? (1.0f - stats.coh_sr) : 0.0f;
                pywfs_fisher_submit_snapshot(&fisher, ctx.fine.phi, ctx.fine.chi,
                                             (int) p_solve_amp, stats.flux_ph, alpha_snap, p_ron_e,
                                             o_nframes);
            }
            o_fish_updates = __atomic_load_n(&fisher.n_updates, __ATOMIC_RELAXED);
            o_fish_dt_us   = pywfs_fish_load_f32(&fisher.dt_us_ema_bits);
            o_fish_og_med  = pywfs_fish_load_f32(&fisher.og_med_bits);
        }

        /* Optional 2D phase output */
        if (p_pub_phi && img_phi.ID != -1)
        {
            memset(phi_2d, 0, (size_t) ctx.fine.n_wf * (size_t) ctx.fine.n_wf * sizeof(float));
            for (int p = 0; p < ctx.fine.n_pup; p++)
            {
                phi_2d[ctx.fine.pup_yx[p]] = ctx.fine.phi[p];
            }
            img_phi.md->write = 1;
            memcpy(img_phi.im->array.F, phi_2d,
                   (size_t) ctx.fine.n_wf * (size_t) ctx.fine.n_wf * sizeof(float));
            processinfo_update_output_stream(processinfo, img_phi.im, img_wfs.im);
        }

        /* Optional 2D beam amplitude (scintillation) output: A(y,x) = A0(y,x) * exp(chi) */
        if (p_pub_amp && img_amp.ID != -1)
        {
            pywfs_level_fill_amp_2d(&ctx.fine, amp_2d);
            img_amp.md->write = 1;
            memcpy(img_amp.im->array.F, amp_2d,
                   (size_t) ctx.fine.n_wf * (size_t) ctx.fine.n_wf * sizeof(float));
            processinfo_update_output_stream(processinfo, img_amp.im, img_wfs.im);
        }

        /* Phase B: continuous inter-frame refinement AFTER control handoff until convergence or
         * new WFS data arrives (strengthens hot-start phi_prev, updates Tier-2 radial optical gain,
         * and converges post-solve residual at zero added control latency). */
        pywfs_preempt_ctx_t pctx;
        pctx.wfs       = img_wfs.im;
        pctx.wfs_cnt0  = wfs_cnt0;
        pctx.trig      = (img_trig.ID != -1) ? img_trig.im : NULL;
        pctx.trig_cnt0 = trig_cnt0;
        pctx.pi        = processinfo;

        float rdt_us_tot   = 0.0f;
        int   r_gn_done    = 0;
        int   r_preempted  = 0;
        float r_chi2_after = 0.0f;
        int   do_refine_pb = (p_refine_max_gn > 0u || (p_fast_mode == 2 && ctx.has_tier2)) ? 1 : 0;
        if (do_refine_pb)
        {
            pywfs_refine_cfg_t rcfg;
            rcfg.max_gn    = (p_refine_max_gn > 0u) ? (int) p_refine_max_gn : 2;
            rcfg.n_cg      = (int) p_refine_ncg;
            rcfg.do_coarse = (p_refine_max_gn > 0u) ? (int) p_refine_coarse : 1;
            rcfg.n_cg_c    = (int) p_refine_ncg;
            rcfg.step_tol        = p_refine_step_tol;
            rcfg.chi2_tol        = p_refine_chi2_tol;
            rcfg.prestage        = 0; /* pre-staging runs right after optional outres below */
            rcfg.need_fresh_ihat = (p_pub_res && img_res.ID != -1 && res_2d != NULL) ? 1 : 0;
            rcfg.max_refine_us   = 0.0f;
            if (p_fast_mode >= 1 && frame_period_ema_us > 100.0f && prestage_ema_us > 10.0f)
            {
                float reserve_us   = 1.10f * prestage_ema_us + outres_ema_us + 80.0f;
                float bud_us       = 0.90f * frame_period_ema_us - dt_us - reserve_us;
                rcfg.max_refine_us = (bud_us > 100.0f) ? bud_us : 100.0f;
            }
            rcfg.stop_fn         = pywfs_check_new_data_arrived;
            rcfg.stop_user = &pctx;

            struct timespec tr0, tr1;
            clock_gettime(CLOCK_MONOTONIC, &tr0);
            pywfs_refine_stats_t rstats;
            pywfs_fft_refine_frame(&ctx, wfs_copy, &scfg, &rcfg, &rstats);
            clock_gettime(CLOCK_MONOTONIC, &tr1);
            ts_prev_end = tr1;
            rdt_us_tot += (float) (((double) (tr1.tv_sec - tr0.tv_sec) * 1e6) +
                                   ((double) (tr1.tv_nsec - tr0.tv_nsec) * 1e-3));
            r_gn_done    = rstats.gn_done;
            r_preempted  = rstats.preempted;
            r_chi2_after = rstats.chi2_after;
        }

        /* Optional 2D signed normalized monochromatic WFS residual (runs AFTER Phase-B convergence
         * and BEFORE next-frame pre-staging so I_hat reflects frame t's converged solution!) */
        if (p_pub_res && img_res.ID != -1 && res_2d != NULL)
        {
            struct timespec to0, to1;
            clock_gettime(CLOCK_MONOTONIC, &to0);
            const float *rmask =
                (img_resmask.ID != -1 && img_resmask.md->datatype == _DATATYPE_FLOAT &&
                 (size_t) img_resmask.md->nelement >= npix)
                    ? img_resmask.im->array.F
                    : NULL;
            pywfs_fft_compute_residual_2d(&ctx, wfs_copy, rmask, (int) p_res_fresh_fwd,
                                          (int) p_use_alpha, (int) p_solve_amp, p_ron_e, res_2d);
            img_res.md->write = 1;
            memcpy(img_res.im->array.F, res_2d, npix * sizeof(float));
            processinfo_update_output_stream(processinfo, img_res.im, img_wfs.im);
            clock_gettime(CLOCK_MONOTONIC, &to1);
            float ores_us = (float) (((double) (to1.tv_sec - to0.tv_sec) * 1e6) +
                                     ((double) (to1.tv_nsec - to0.tv_nsec) * 1e-3));
            outres_ema_us =
                (outres_ema_us <= 1.0f) ? ores_us : (0.90f * outres_ema_us + 0.10f * ores_us);
        }

        /* Phase B pre-staging of frame t+1 operating point (Tier 1 & Tier 2) */
        if (p_fast_mode >= 1 && !r_preempted)
        {
            struct timespec tp0, tp1;
            clock_gettime(CLOCK_MONOTONIC, &tp0);
            int staged =
                pywfs_fft_prestage_next(&ctx, &scfg, pywfs_check_new_data_arrived, &pctx);
            clock_gettime(CLOCK_MONOTONIC, &tp1);
            ts_prev_end = tp1;
            float pre_us = (float) (((double) (tp1.tv_sec - tp0.tv_sec) * 1e6) +
                                    ((double) (tp1.tv_nsec - tp0.tv_nsec) * 1e-3));
            rdt_us_tot += pre_us;
            if (staged)
            {
                if (prestage_ema_us <= 1.0f)
                {
                    /* Seed EMA once steady-state (skip first-frame cpet calibration spike if >3ms) */
                    if (pre_us < 3000.0f) prestage_ema_us = pre_us;
                }
                else if (pre_us < 2.5f * prestage_ema_us)
                {
                    prestage_ema_us = 0.85f * prestage_ema_us + 0.15f * pre_us;
                }
            }
            if (!staged && pywfs_check_new_data_arrived(&pctx))
            {
                r_preempted = 1;
            }
        }

        if (do_refine_pb || p_fast_mode >= 1)
        {
            o_refine_gn_avg = (o_nframes == 0u)
                                  ? (float) r_gn_done
                                  : (0.95f * o_refine_gn_avg + 0.05f * (float) r_gn_done);
            o_refine_dt_us  = (o_nframes == 0u)
                                  ? rdt_us_tot
                                  : (0.95f * o_refine_dt_us + 0.05f * rdt_us_tot);
            if (r_preempted)
            {
                o_refine_preempt++;
            }
        }

        o_nframes++;
        if (stats.used_fast_tier > 0)
        {
            o_fast_hits++;
        }
        if (ctx.has_tier2)
        {
            o_t2_og_med = stats.t2_og_med;
        }
        if (stats.used_cold)
        {
            o_n_cold++;
            if (dict.active)
            {
                if (stats.used_dict)
                {
                    o_n_dict_hit++;
                }
                else if (stats.dict_queried)
                {
                    o_n_dict_miss++;
                }
                else
                {
                    o_n_dict_skip++;
                }
                if (stats.dict_dt_us > 0.0f)
                {
                    o_dict_dt_us = stats.dict_dt_us;
                    o_dict_dist1 = stats.dict_dist1;
                }
            }
        }
        if (stats.chi2_pred > 0.0f)
        {
            o_chi2_pred = (o_chi2_pred <= 0.0f) ? stats.chi2_pred
                                                : (0.98f * o_chi2_pred + 0.02f * stats.chi2_pred);
        }
        if (stats.used_fast_tier == 2)
        {
            if (r_chi2_after > 0.0f && isfinite(r_chi2_after))
            {
                o_chi2 = (o_nframes == 1u || o_chi2 <= 0.0f)
                             ? r_chi2_after
                             : (0.98f * o_chi2 + 0.02f * r_chi2_after);
            }
        }
        else
        {
            o_chi2 = (o_nframes == 1u) ? stats.chi2_final
                                       : (0.98f * o_chi2 + 0.02f * stats.chi2_final);
        }
        o_rms_rad   = (o_nframes == 1u) ? stats.rms_rad
                                        : (0.95f * o_rms_rad + 0.05f * stats.rms_rad);
        o_scint_rms = (o_nframes == 1u) ? stats.scint_rms
                                        : (0.95f * o_scint_rms + 0.05f * stats.scint_rms);
        o_flux_ph   = (o_nframes == 1u) ? stats.flux_ph
                                        : (0.95f * o_flux_ph + 0.05f * stats.flux_ph);
        o_coh_sr      = (o_nframes == 1u) ? stats.coh_sr
                                          : (0.95f * o_coh_sr + 0.05f * stats.coh_sr);
        o_recgain_med = stats.recgain_med;
        o_dt_us       = (o_nframes == 1u) ? dt_us : (0.95f * o_dt_us + 0.05f * dt_us);
        o_gn_c_avg    = (o_nframes == 1u) ? (float) stats.gn_c_done
                                          : (0.95f * o_gn_c_avg + 0.05f * (float) stats.gn_c_done);
        o_gn_f_avg    = (o_nframes == 1u) ? (float) stats.gn_f_done
                                          : (0.95f * o_gn_f_avg + 0.05f * (float) stats.gn_f_done);
        o_cg_f_avg    = (o_nframes == 1u) ? (float) stats.cg_f_done
                                          : (0.95f * o_cg_f_avg + 0.05f * (float) stats.cg_f_done);

        if (processinfo != NULL && (o_nframes % 50u) == 1u)
        {
            const char *backend =
                ctx.fine.use_fftw
                    ? "fftw3f"
                    : ((p_gemv_prec == 2u && ctx.has_bf16)
                           ? "avx512+bf16"
                           : ((p_gemv_prec >= 1u && ctx.has_f16) ? "avx512+fp16" : "avx512"));
            const char *rtag = (p_reg_mode == 1 && ctx.rnull.active)
                                   ? (ctx.rnull.use_q_rnull ? "+rnullQ" : "+rnull")
                                   : "";
            processinfo_WriteMessage_fmt(
                processinfo,
                "N=%d(c%d,%s%s%s) M=%d chi2=%.2f rms=%.2frad chi=%.2f cohSR=%.2f rg=%.2f cold=%lu dt=%.0fus",
                ctx.fine.N, ctx.fine.N_cam, backend, rtag, p_solve_amp ? "+amp" : "", ctx.n_mode,
                o_chi2, o_rms_rad, o_scint_rms, o_coh_sr, o_recgain_med, (unsigned long) o_n_cold,
                o_dt_us);
        }
    }
    MILK_PROCINFO_END(self)

    /* Drain in-flight async Fisher snapshot before syncing final FPS outputs */
    if (fisher.active)
    {
        pywfs_fisher_drain(&fisher, &o_fish_updates, &o_fish_dt_us, &o_fish_og_med);
        pywfs_fisher_free(&fisher);
    }

    if (dcfpsptr != NULL)
    {
        fpsresync_modvar_to_fps(dcfpsptr, dcfpsbindings, dcfpsnbindings);
    }

    free(wfs_copy);
    free(out_buf);
    free(recgain_buf);
    free(recvar_buf);
    free(fishdiag_buf);
    free(fishblk_buf);
    free(phi_2d);
    free(amp_2d);
    free(res_2d);
    pywfs_dict_free(&dict);
    ctx.dict = NULL;
    pywfs_ctx_free(&ctx);

    DEBUG_TRACE_FEXIT();
    return ret;
}

const MILK_RUNNABLE runnable_pyramidWFStools_pyWFSfft = {
    .kind = MILK_RUNNABLE_FPS,
    .app  = { .fps_name         = "pyWFSfft",
              .cmdkey           = "pyWFSfft",
              .description      = "Nonlinear 2D-FFT Gauss-Newton Pyramid WFS reconstructor",
              .description_long = "Drop-in nonlinear Fourier-optics Pyramid WFS reconstructor "
                                  "(Cal-FFT-GN) using 16-lane AVX-512 2D FFTs (with automatic "
                                  "portable FFTW3F fallback for arbitrary even N or non-AVX-512 "
                                  "CPUs), spider-aware Laplacian regularization, exact Poisson-RON "
                                  "Fisher weighting, Cold TURBO multi-grid warm-start, PSOL/EOF-"
                                  "guided Hot-Start RTI, and reduced-chi2 shock fallback." },
    .srcfile = __FILE__,
    MILK_PARAMS_REF(pyWFSfft),
    .compute = pyWFSfft_compute,
};
EXPORT_FPSEXEC(cacao, "pywfsfft", runnable_pyramidWFStools_pyWFSfft);
