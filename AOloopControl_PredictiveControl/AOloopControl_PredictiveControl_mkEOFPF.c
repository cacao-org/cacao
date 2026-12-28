// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    AOloopControl_PredictiveControl_mkEOFPF.c
 * @brief   Online block cross-mode EOF (VAR(P)) predictive filter builder from PSOL telemetry
 *
 * Implements the Guyon & Males (2017) Empirical Orthogonal Functions (EOF) multi-mode transition
 * matrix predictor grouped into contiguous mode blocks of size B, with automatic diagonal AR(P)
 * progressive bootstrapping during cold-start accumulation to prevent petal slips on segmented
 * or V-spider pupils before sufficient samples (N >= minsamples) are buffered.
 */

// MILK_CMAKE_MANDATE_LAPACKE
// MILK_CMAKE_REQUEST_BLAS

#ifdef _OPENMP
#    include <omp.h>
#endif
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "milk_blas_lapacke.h"
#include "milk_runnable.h"
#include "COREMOD_memory/COREMOD_memory.h"
#include "processinfo.h"

#include "AOloopControl_PredictiveControl/AOloopControl_PredictiveControl.h"
#include "eoflin_phys.h"

#define EOFPF_MAX_ORDER 64
#define EOFPF_MAX_BLOCK 512

static uint64_t p_loopindex                                = 0;
static char     p_inbuff[FUNCTION_PARAMETER_STRMAXLEN]     = "aol0_modevalOL_buff";
static char     p_outPF[FUNCTION_PARAMETER_STRMAXLEN]      = "aol0_eofPFmat";
static char     p_outPFvel[FUNCTION_PARAMETER_STRMAXLEN]   = "aol0_eofPFmat_vel";
static uint32_t p_pforder                                  = 8;
static uint32_t p_diagorder                                = 16;
static uint32_t p_blocksize                                = 128;
static float    p_pflatency                                = 2.4f;
static uint32_t p_nbtrain                                  = 16384;
static uint32_t p_minsamples                               = 12000;
static uint32_t p_diagminsamples                           = 256;
static uint32_t p_updateperiod                             = 4;
static uint32_t p_nbmodemax                                = 4096;
static float    p_reglambda                                = 1.0e-4f;
static float    p_diagreglambda                            = 5.0e-3f;
static float    p_maxnorm2                                 = 2.0f;
static float    p_diagmaxnorm2                             = 1.35f;
static float    p_maxdcgain                                = 0.995f;
static float    p_spec_off_ratio                           = 1.15f;
static float    p_loopgain                                 = 0.50f;
static int64_t  p_zoh_ridge                                = 1;
static float    p_zoh_decay                                = 0.60f;
static float    p_gram_halflife                            = 0.0f;
static char     p_dm_kernel[FUNCTION_PARAMETER_STRMAXLEN]  = "";
static char     p_wl_layers[FUNCTION_PARAMETER_STRMAXLEN]  = "";
static char     p_dmmodes[FUNCTION_PARAMETER_STRMAXLEN]    = "";
static float    p_pup_diam                                 = 8.0f;
static float    p_dm_dx                                    = 0.0f;
static float    p_frate_hz                                 = 1000.0f;
static float    p_l0_m                                     = 25.0f;
static float    p_n_prior                                  = 1024.0f;
static float    p_wl_switch_decay                          = 0.25f;
static uint32_t p_regime_kmax                              = 0;
static float    p_regime_kappa                             = 0.10f;
static float    p_regime_bw                                = 3.0f;
static float    p_regime_rlim                              = 3.0f;
static char     p_regime_in[FUNCTION_PARAMETER_STRMAXLEN]  = "";
static int64_t  p_regime_act_scale                         = 0;
static int64_t  p_regime_merge                             = 0;
static int64_t  p_regime_metric_adapt                      = 0;
static int64_t  p_regime_bw_adapt                          = 0;
static float    p_regime_merge_thresh                      = 1.25f;
static float    p_regime_merge_tau                         = 2.5f;
static float    p_regime_s0                                = 1.0f;
static float    p_regime_s1                                = 1.0f;
static float    p_regime_s2                                = 1.0f;
static float    p_regime_s3                                = 1.0f;
static int64_t  p_mr_enable                                = 0;
static float    p_mr_vel_reg_mult                          = 3.5f;
static float    p_mr_vel_maxnorm2                          = 1.0f;
static uint32_t p_diff_nmode                               = 0;
static uint32_t p_diff_order                               = 0;
static float    p_diff_reg                                 = 0.05f;
static float    p_diff_maxnorm2                            = 4.0f;
static float    p_diff_maxdcgain                           = 0.9995f;
static int64_t  p_oos_guard                                = 1;
static int64_t  p_diff_basis                               = 0;

static uint64_t o_n_updates     = 0;
static uint64_t o_n_eof_updates = 0;
static uint32_t o_eof_active    = 0;
static uint32_t o_n_samples     = 0;
static float    o_eff_samples   = 0.0f;
static uint32_t o_phys_active   = 0;
static uint32_t o_fx_active     = 0;
static uint32_t o_regime_k       = 0;
static int32_t  o_regime_cur_k   = -1;
static uint32_t o_regime_merges  = 0;
static float    o_regime_eff_bw  = 0.0f;
static float    o_regime_best_mr = 0.0f;
static uint32_t o_regime_k5      = 0;
static uint64_t o_wl_switches   = 0;
static float    o_rms_ol        = 0.0f;
static float    o_rms_zoh       = 0.0f;
static float    o_rms_pred      = 0.0f;
static float    o_var_red_pct   = 0.0f;
static float    o_offdiag_frac  = 0.0f;
static float    o_last_lam      = 0.0f;
static float    o_rms_zoh_oos   = 0.0f;
static float    o_rms_pred_oos  = 0.0f;
static float    o_var_red_oos   = 0.0f;
static float    o_overfit_ratio = 0.0f;
static float    o_oos_rho_d_b0  = 0.0f;
static float    o_mr_vel_rms    = 0.0f;
static uint64_t o_oos_rejects   = 0;
static uint64_t o_total_frames  = 0;
static uint32_t o_reghist_rows  = 0;

#define FPS_PARAMS_MKEOFPF(X)                                                                     \
    X(".AOloopindex", &p_loopindex, FPTYPE_UINT64, 1,                                             \
      FPFLAG_DEFAULT_INPUT | FPFLAG_PRIMARY_CLI_INPUT, "AO loop index")                           \
    X(".inbuff", p_inbuff, FPTYPE_STREAMNAME, 1,                                                  \
      FPFLAG_DEFAULT_TRIGGER_STREAM | FPFLAG_PRIMARY_CLI_INPUT, "input PSOL telemetry buffer")    \
    X(".outPF", p_outPF, FPTYPE_STREAMNAME, 1, FPFLAG_DEFAULT_INPUT | FPFLAG_PRIMARY_CLI_INPUT,   \
      "output block-EOF matrix [(PForder*B) x NBmode]")                                           \
    X(".outPFvel", p_outPFvel, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,     \
      "optional multi-rate velocity block-EOF matrix")                                            \
    X(".PForder", &p_pforder, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,          \
      "EOF lookback tap order (1..64)")                                                           \
    X(".diagorder", &p_diagorder, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,      \
      "bootstrap diag AR order (1..64)")                                                          \
    X(".blocksize", &p_blocksize, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,      \
      "coupled mode block size B (1..512)")                                                       \
    X(".PFlatency", &p_pflatency, FPTYPE_FLOAT32, 0,                                              \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "prediction horizon [frames]")   \
    X(".NBtrain", &p_nbtrain, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,          \
      "sliding PSOL training window [frames]")                                                    \
    X(".minsamples", &p_minsamples, FPTYPE_UINT32, 0,                                             \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "min frames for cross-mode EOF") \
    X(".diagminsamples", &p_diagminsamples, FPTYPE_UINT32, 0,                                     \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "min frames for diag bootstrap") \
    X(".updateperiod", &p_updateperiod, FPTYPE_UINT32, 0,                                         \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "EOF solve stride [buffers]")    \
    X(".NBmodeMax", &p_nbmodemax, FPTYPE_UINT32, 0,                                               \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "max modes predicted")           \
    X(".reglambda", &p_reglambda, FPTYPE_FLOAT32, 0,                                              \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "EOF relative Tikhonov lambda")  \
    X(".diagreglambda", &p_diagreglambda, FPTYPE_FLOAT32, 0,                                      \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "bootstrap diag AR lambda")      \
    X(".maxnorm2", &p_maxnorm2, FPTYPE_FLOAT32, 0,                                                \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "EOF p95 row ||F_m||_2^2 cap")   \
    X(".diagmaxnorm2", &p_diagmaxnorm2, FPTYPE_FLOAT32, 0,                                        \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "bootstrap diag ||w||_2^2 cap")  \
    X(".maxdcgain", &p_maxdcgain, FPTYPE_FLOAT32, 0,                                              \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "max self-DC gain (<1)")         \
    X(".spec_off_ratio", &p_spec_off_ratio, FPTYPE_FLOAT32, 0,                                    \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "max off-diag spectral inflation ||W_blk||_2 / ||W_diag||_inf before LW shrinkage (<=0=off)") \
    X(".loopgain", &p_loopgain, FPTYPE_FLOAT32, 0,                                                \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "filter EMA update gain")        \
    X(".zoh_ridge", &p_zoh_ridge, FPTYPE_ONOFF, 0,                                                \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "center ridge toward unity-DC ZOH/EWMA prior (vs zero)")                                    \
    X(".zoh_decay", &p_zoh_decay, FPTYPE_FLOAT32, 0,                                              \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "exponential decay a in [0..0.95) for unity-DC low-pass ridge prior (0=1-tap ZOH)")         \
    X(".gram_halflife", &p_gram_halflife, FPTYPE_FLOAT32, 0,                                      \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "extended-memory Gram half-life [frames] (0=sliding NBtrain)")                              \
    X(".dm_kernel", p_dm_kernel, FPTYPE_FITSFILENAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT, \
      "optional Pass-2 H_diag/H_mimo FITS for Filtered-X EOF")                                    \
    X(".wl_layers", p_wl_layers, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,   \
      "optional mlt-windlayers wl_layers SHM stream for physics prior")                           \
    X(".dmmodes", p_dmmodes, FPTYPE_FITSFILENAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,     \
      "optional 3D DM modes FITS cube [nx,ny,NBmode] for physics prior")                          \
    X(".pup_diam", &p_pup_diam, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,       \
      "pupil diameter across DM aperture [m]")                                                    \
    X(".dm_dx", &p_dm_dx, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,             \
      "DM actuator pitch on pupil [m] (0=pup_diam/nx)")                                           \
    X(".frate_hz", &p_frate_hz, FPTYPE_FLOAT32, 0,                                                \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "physical loop frame rate [Hz]") \
    X(".l0_m", &p_l0_m, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,               \
      "von Karman outer scale L0 [m]")                                                            \
    X(".n_prior", &p_n_prior, FPTYPE_FLOAT32, 0,                                                  \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "windlayers physics-Gram prior sample weight (0=off)")                                      \
    X(".wl_switch_decay", &p_wl_switch_decay, FPTYPE_FLOAT32, 0,                                  \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "empirical Gram discount on wind switch (0..1)")                                            \
    X(".regime_kmax", &p_regime_kmax, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,  \
      "max regime Gram library anchors (0=off, 2..16=on)")                                        \
    X(".regime_kappa", &p_regime_kappa, FPTYPE_FLOAT32, 0,                                        \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "regime weight floor kappa for dissimilar anchors")                                         \
    X(".regime_bw", &p_regime_bw, FPTYPE_FLOAT32, 0,                                              \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "regime Gaussian kernel bandwidth h")                                                       \
    X(".regime_rlim", &p_regime_rlim, FPTYPE_FLOAT32, 0,                                          \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "regime anchor spawn radius")                                                               \
    X(".regime_in", p_regime_in, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,   \
      "optional 1D external regime descriptor SHM stream")                                        \
    X(".regime_act_scale", &p_regime_act_scale, FPTYPE_ONOFF, 0,                                  \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                    \
      "scale wind descriptor by actuator-crossing shift v*tau_lat/d_act (dimensionless)")         \
    X(".regime_merge", &p_regime_merge, FPTYPE_ONOFF, 0,                                          \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                    \
      "enable closed-form Gram merge & modal-bootstrap orphan eviction")                          \
    X(".regime_metric_adapt", &p_regime_metric_adapt, FPTYPE_ONOFF, 0,                            \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                    \
      "enable online NNLS descriptor metric refinement from KxK transfer-loss")                   \
    X(".regime_bw_adapt", &p_regime_bw_adapt, FPTYPE_ONOFF, 0,                                    \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                    \
      "enable 4-bandwidth causal OOS ladder for regime Gram blending")                            \
    X(".regime_merge_thresh", &p_regime_merge_thresh, FPTYPE_FLOAT32, 0,                          \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                    \
      "Gram merge ratio threshold (<thresh => merge redundant anchors)")                          \
    X(".regime_merge_tau", &p_regime_merge_tau, FPTYPE_FLOAT32, 0,                                \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                    \
      "autocorrelation time [frames] for Gram merge variance test")                               \
    X(".regime_s0", &p_regime_s0, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,     \
      "loss-calibrated metric scale on descriptor axis 0")                                        \
    X(".regime_s1", &p_regime_s1, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,     \
      "loss-calibrated metric scale on descriptor axis 1")                                        \
    X(".regime_s2", &p_regime_s2, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,     \
      "loss-calibrated metric scale on descriptor axis 2")                                        \
    X(".regime_s3", &p_regime_s3, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,     \
      "loss-calibrated metric scale on descriptor axis 3")                                        \
    X(".mr_enable", &p_mr_enable, FPTYPE_ONOFF, 0,                                                \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "enable multi-rate position+velocity matrix solve")                                         \
    X(".mr_vel_reg_mult", &p_mr_vel_reg_mult, FPTYPE_FLOAT32, 0,                                  \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "extra ridge multiplier on multi-rate velocity channel")                                    \
    X(".mr_vel_maxnorm2", &p_mr_vel_maxnorm2, FPTYPE_FLOAT32, 0,                                  \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "row ||F_vel||_2^2 cap on multi-rate velocity channel")                                     \
    X(".diff_nmode", &p_diff_nmode, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,    \
      "leading modes solved in temporal-difference space (0=off)")                                \
    X(".diff_order", &p_diff_order, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,    \
      "difference-space lookback tap order (0=diagorder, 2..64)")                                 \
    X(".diff_reg", &p_diff_reg, FPTYPE_FLOAT32, 0,                                                \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "difference-space relative Tikhonov lambda")                                                \
    X(".diff_maxnorm2", &p_diff_maxnorm2, FPTYPE_FLOAT32, 0,                                      \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "difference-space position-equivalent ||W_m||_2^2 cap")                                     \
    X(".diff_maxdcgain", &p_diff_maxdcgain, FPTYPE_FLOAT32, 0,                                    \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "difference-space exact self-DC gain (0.9..0.99995)")                                       \
    X(".oos_guard", &p_oos_guard, FPTYPE_ONOFF, 0,                                                \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "guard imgoutPF publish against NaN/degraded OOS fits & false switches")                    \
    X(".diff_basis", &p_diff_basis, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,     \
      "unified difference-basis block-EOF for all modes (replaces diff_nmode split)")             \
    X(".out.n_updates", &o_n_updates, FPTYPE_UINT64, 0, FPFLAG_DEFAULT_OUTPUT,                    \
      "total published filter updates")                                                           \
    X(".out.n_eof_updates", &o_n_eof_updates, FPTYPE_UINT64, 0, FPFLAG_DEFAULT_OUTPUT,            \
      "completed cross-mode EOF updates")                                                         \
    X(".out.eof_active", &o_eof_active, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                  \
      "state: 0=init, 1=diag-bootstrap, 2=EOF")                                                   \
    X(".out.n_samples", &o_n_samples, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                    \
      "active PSOL training samples in ring")                                                     \
    X(".out.eff_samples", &o_eff_samples, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,               \
      "effective Gram sample weight")                                                             \
    X(".out.phys_active", &o_phys_active, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                \
      "1 when windlayers physics-Gram prior is active")                                           \
    X(".out.fx_active", &o_fx_active, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                    \
      "1 when Filtered-X Pass-2 dm_kernel is active")                                             \
    X(".out.regime_k", &o_regime_k, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                      \
      "active regime Gram anchors")                                                               \
    X(".out.regime_cur_k", &o_regime_cur_k, FPTYPE_INT32, 0, FPFLAG_DEFAULT_OUTPUT,               \
      "active regime anchor index (-1=off)")                                                      \
    X(".out.regime_merges", &o_regime_merges, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,            \
      "cumulative redundant/orphan regime anchors merged")                                        \
    X(".out.regime_eff_bw", &o_regime_eff_bw, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,           \
      "effective regime Gram blending bandwidth")                                                 \
    X(".out.regime_best_mr", &o_regime_best_mr, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,         \
      "smallest off-diag Gram merge ratio across active anchors")                                 \
    X(".out.regime_k5", &o_regime_k5, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                    \
      "complete-linkage intrinsic K*(5%) from KxK Gram transfer-loss")                            \
    X(".out.wl_switches", &o_wl_switches, FPTYPE_UINT64, 0, FPFLAG_DEFAULT_OUTPUT,                \
      "detected wind-layer switch events")                                                        \
    X(".out.rms_ol", &o_rms_ol, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                         \
      "quadrature open-loop modal RMS")                                                           \
    X(".out.rms_zoh", &o_rms_zoh, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                       \
      "quadrature pure-lag modal RMS")                                                            \
    X(".out.rms_pred", &o_rms_pred, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                     \
      "quadrature EOF predicted modal RMS")                                                       \
    X(".out.var_red_pct", &o_var_red_pct, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,               \
      "in-window variance reduction vs ZOH [%]")                                                  \
    X(".out.offdiag_frac", &o_offdiag_frac, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,             \
      "off-diagonal cross-mode L2 energy fraction")                                               \
    X(".out.last_lam", &o_last_lam, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                     \
      "effective relative lambda on block 0")                                                     \
    X(".out.rms_zoh_oos", &o_rms_zoh_oos, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,               \
      "out-of-sample pure-lag ZOH modal RMS")                                                     \
    X(".out.rms_pred_oos", &o_rms_pred_oos, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,             \
      "out-of-sample published filter modal RMS")                                                 \
    X(".out.var_red_oos_pct", &o_var_red_oos, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,           \
      "out-of-sample variance reduction vs ZOH [%]")                                              \
    X(".out.overfit_ratio", &o_overfit_ratio, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,           \
      "OOS/in-sample predicted RMS ratio")                                                        \
    X(".out.oos_rho_d_b0", &o_oos_rho_d_b0, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,             \
      "Block-0 lag-d autocorr of OOS pred residual")                                              \
    X(".out.mr_vel_rms", &o_mr_vel_rms, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                 \
      "RMS velocity target amplitude for multi-rate ramp")                                        \
    X(".out.oos_rejects", &o_oos_rejects, FPTYPE_UINT64, 0, FPFLAG_DEFAULT_OUTPUT,                \
      "candidate EOF updates rejected by OOS/finiteness publish guard")                           \
    X(".out.total_frames", &o_total_frames, FPTYPE_UINT64, 0, FPFLAG_DEFAULT_OUTPUT,              \
      "cumulative PSOL input frames ingested")                                                    \
    X(".out.reghist_rows", &o_reghist_rows, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,              \
      "valid rows written to <outPF>_reghist")

MILK_PARAMS_DEFINE(cacaopc_mkEOFPF, FPS_PARAMS_MKEOFPF);

static int cmp_double_asc(const void *a, const void *b)
{
    double da = *(const double *) a;
    double db = *(const double *) b;
    return (da > db) - (da < db);
}

/**
 * @brief Solve small SPD system A * x = b (size P <= EOFPF_MAX_ORDER) via Cholesky.
 */
static int solve_spd_diag(uint32_t P, const double *A, const double *b, double *x)
{
    double L[EOFPF_MAX_ORDER * EOFPF_MAX_ORDER];
    double y[EOFPF_MAX_ORDER];

    for (uint32_t i = 0; i < P; i++)
    {
        for (uint32_t j = 0; j <= i; j++)
        {
            double s = A[i * P + j];
            for (uint32_t k = 0; k < j; k++)
            {
                s -= L[i * P + k] * L[j * P + k];
            }
            if (i == j)
            {
                if (s <= 1.0e-30)
                {
                    return 0;
                }
                L[i * P + j] = sqrt(s);
            }
            else
            {
                L[i * P + j] = s / L[j * P + j];
            }
        }
    }
    for (uint32_t i = 0; i < P; i++)
    {
        double s = b[i];
        for (uint32_t k = 0; k < i; k++)
        {
            s -= L[i * P + k] * y[k];
        }
        y[i] = s / L[i * P + i];
    }
    for (int i = (int) P - 1; i >= 0; i--)
    {
        double s = y[i];
        for (uint32_t k = (uint32_t) i + 1; k < P; k++)
        {
            s -= L[k * P + (uint32_t) i] * x[k];
        }
        x[i] = s / L[(uint32_t) i * P + (uint32_t) i];
    }
    return 1;
}

/* 4-point Catmull-Rom cubic interpolation of PSOL history at continuous frame coordinate t_f. */
static inline double eval_cr_sample(const float *hist_fm,
                                    uint32_t     n_valid,
                                    uint32_t     NBmode,
                                    uint32_t     m,
                                    double       t_f)
{
    int64_t n  = (int64_t) n_valid;
    int64_t i1 = (int64_t) floor(t_f);
    double  u  = t_f - (double) i1;
    if (i1 < 0)
    {
        i1 = 0;
        u  = 0.0;
    }
    if (i1 >= n)
    {
        i1 = n - 1;
        u  = 0.0;
    }
    int64_t i0 = (i1 > 0) ? (i1 - 1) : 0;
    int64_t i2 = (i1 + 1 < n) ? (i1 + 1) : (n - 1);
    int64_t i3 = (i1 + 2 < n) ? (i1 + 2) : (n - 1);

    double p0 = (double) hist_fm[(size_t) i0 * NBmode + m];
    double p1 = (double) hist_fm[(size_t) i1 * NBmode + m];
    double p2 = (double) hist_fm[(size_t) i2 * NBmode + m];
    double p3 = (double) hist_fm[(size_t) i3 * NBmode + m];
    double u2 = u * u;
    double u3 = u2 * u;
    return 0.5 * ((2.0 * p1) + (-p0 + p2) * u + (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * u2 +
                  (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * u3);
}

static inline double eval_cr_vel_target(const float *hist_fm,
                                        uint32_t     n_valid,
                                        uint32_t     NBmode,
                                        uint32_t     m,
                                        double       t_center)
{
    return eval_cr_sample(hist_fm, n_valid, NBmode, m, t_center + 0.5) -
           eval_cr_sample(hist_fm, n_valid, NBmode, m, t_center - 0.5);
}

static int solve_unified_diff_block(const double *G_blk,
                                    const double *R_blk,
                                    uint32_t      P,
                                    uint32_t      b,
                                    uint32_t      diag_tail,
                                    const float  *hist_x,
                                    const float  *hist_fm,
                                    int           use_fx,
                                    uint32_t      fx_t0,
                                    uint32_t      NBmode,
                                    uint32_t      s0,
                                    uint32_t      n_valid,
                                    uint32_t      max_tail_rows,
                                    uint32_t      lat_i,
                                    double        lat_a,
                                    double        w_emp,
                                    double        w_tot,
                                    double        reg_init,
                                    double        max_norm2,
                                    double        max_dc,
                                    double       *W_pos_out,
                                    double       *W_tail_out,
                                    double       *lam_used_out,
                                    double       *blk_mse_out);

/* Compute exact block frequency-domain operator spectral norm peak
 *   rho_blk  = max_{q=0..16} sigma_max( H_blk(exp(i * pi * q / 16)) )
 * and diagonal peak
 *   rho_diag = max_{q=0..16, j} | H_{jj}(exp(i * pi * q / 16)) |
 * for row-major W_blk [(P*b) x b], using 8 complex power iterations per frequency. */
static void eofpf_block_spec_norm(const double *W_blk,
                                  uint32_t      P,
                                  uint32_t      b,
                                  double       *rho_blk_out,
                                  double       *rho_diag_out)
{
    if (b <= 1u || P == 0u)
    {
        *rho_blk_out  = 0.0;
        *rho_diag_out = 0.0;
        return;
    }

    double  hr_stk[64 * 64];
    double  hi_stk[64 * 64];
    double  ur_stk[64], ui_stk[64], vr_stk[64], vi_stk[64];
    double *Hr = (b <= 64u) ? hr_stk : (double *) malloc(sizeof(double) * (size_t) b * b);
    double *Hi = (b <= 64u) ? hi_stk : (double *) malloc(sizeof(double) * (size_t) b * b);
    double *ur = (b <= 64u) ? ur_stk : (double *) malloc(sizeof(double) * b);
    double *ui = (b <= 64u) ? ui_stk : (double *) malloc(sizeof(double) * b);
    double *vr = (b <= 64u) ? vr_stk : (double *) malloc(sizeof(double) * b);
    double *vi = (b <= 64u) ? vi_stk : (double *) malloc(sizeof(double) * b);
    if (!Hr || !Hi || !ur || !ui || !vr || !vi)
    {
        if (b > 64u)
        {
            free(Hr);
            free(Hi);
            free(ur);
            free(ui);
            free(vr);
            free(vi);
        }
        *rho_blk_out  = 0.0;
        *rho_diag_out = 0.0;
        return;
    }

    double cos_t[EOFPF_MAX_ORDER];
    double sin_t[EOFPF_MAX_ORDER];
    double rho_blk  = 0.0;
    double rho_diag = 0.0;

    for (int q = 0; q <= 16; q++)
    {
        double om = (M_PI * (double) q) / 16.0;
        for (uint32_t k = 0; k < P; k++)
        {
            double ang = om * (double) k;
            cos_t[k]   = cos(ang);
            sin_t[k]   = -sin(ang);
        }
        memset(Hr, 0, sizeof(double) * (size_t) b * b);
        memset(Hi, 0, sizeof(double) * (size_t) b * b);
        for (uint32_t k = 0; k < P; k++)
        {
            double        ck = cos_t[k];
            double        sk = sin_t[k];
            const double *wk = &W_blk[(size_t) k * b * b];
            for (uint32_t i = 0; i < b; i++)
            {
                const double *wrow = &wk[(size_t) i * b];
                for (uint32_t j = 0; j < b; j++)
                {
                    double wv            = wrow[j];
                    Hr[(size_t) j * b + i] += wv * ck;
                    Hi[(size_t) j * b + i] += wv * sk;
                }
            }
        }

        uint32_t best_j   = 0u;
        double   best_rn2 = -1.0;
        for (uint32_t j = 0; j < b; j++)
        {
            double dm = hypot(Hr[(size_t) j * b + j], Hi[(size_t) j * b + j]);
            if (dm > rho_diag)
            {
                rho_diag = dm;
            }
            double rn2 = 0.0;
            for (uint32_t i = 0; i < b; i++)
            {
                double r = Hr[(size_t) j * b + i];
                double m = Hi[(size_t) j * b + i];
                rn2     += r * r + m * m;
            }
            if (rn2 > best_rn2)
            {
                best_rn2 = rn2;
                best_j   = j;
            }
        }
        if (best_rn2 <= 1.0e-24)
        {
            continue;
        }
        double inv_n = 1.0 / sqrt(best_rn2);
        for (uint32_t i = 0; i < b; i++)
        {
            ur[i] = Hr[(size_t) best_j * b + i] * inv_n;
            ui[i] = -Hi[(size_t) best_j * b + i] * inv_n;
        }

        double sig = 0.0;
        for (int it = 0; it < 8; it++)
        {
            double vn2 = 0.0;
            for (uint32_t j = 0; j < b; j++)
            {
                double        sr  = 0.0;
                double        si  = 0.0;
                const double *hjr = &Hr[(size_t) j * b];
                const double *hji = &Hi[(size_t) j * b];
                for (uint32_t i = 0; i < b; i++)
                {
                    sr += hjr[i] * ur[i] - hji[i] * ui[i];
                    si += hjr[i] * ui[i] + hji[i] * ur[i];
                }
                vr[j] = sr;
                vi[j] = si;
                vn2  += sr * sr + si * si;
            }
            if (vn2 <= 1.0e-24)
            {
                sig = 0.0;
                break;
            }
            sig        = sqrt(vn2);
            double ivn = 1.0 / sig;
            for (uint32_t j = 0; j < b; j++)
            {
                vr[j] *= ivn;
                vi[j] *= ivn;
            }
            double un2 = 0.0;
            for (uint32_t i = 0; i < b; i++)
            {
                double sr = 0.0;
                double si = 0.0;
                for (uint32_t j = 0; j < b; j++)
                {
                    double hr = Hr[(size_t) j * b + i];
                    double hi = Hi[(size_t) j * b + i];
                    sr       += hr * vr[j] + hi * vi[j];
                    si       += hr * vi[j] - hi * vr[j];
                }
                ur[i] = sr;
                ui[i] = si;
                un2  += sr * sr + si * si;
            }
            if (un2 <= 1.0e-24)
            {
                break;
            }
            double iun = 1.0 / sqrt(un2);
            for (uint32_t i = 0; i < b; i++)
            {
                ur[i] *= iun;
                ui[i] *= iun;
            }
        }
        if (sig > rho_blk)
        {
            rho_blk = sig;
        }
    }

    if (b > 64u)
    {
        free(Hr);
        free(Hi);
        free(ur);
        free(ui);
        free(vr);
        free(vi);
    }
    *rho_blk_out  = rho_blk;
    *rho_diag_out = rho_diag;
}

/**
 * @brief Progressive cold-start bootstrap: fit per-mode diagonal AR(P_diag) into block-EOF layout.
 *        Taps 0..P_eof-1 are placed on the block diagonal (k*B + local_m); extra taps
 *        P_eof..P_diag-1 are placed in the trailing diag_tail columns at offset P_eof*B.
 *        When w_vel_stage != NULL, also solves zero-centered velocity ramp weights per mode.
 */
static void solve_diag_bootstrap(const float *hist_x,
                                 const float *hist_y,
                                 int          use_fx,
                                 uint32_t     fx_start,
                                 uint32_t     NBmode,
                                 uint32_t     m_start,
                                 uint32_t     m_end,
                                 uint32_t     n_valid,
                                 uint32_t     P_eof,
                                 uint32_t     P_diag,
                                 uint32_t     B,
                                 uint32_t     stride,
                                 uint32_t     lat_i,
                                 double       lat_a,
                                 int          use_diff_basis,
                                 float       *w_stage,
                                 float       *w_vel_stage,
                                 double      *out_var_ol,
                                 double      *out_var_zoh,
                                 double      *out_var_pred)
{
    uint32_t P      = P_diag;
    uint32_t pb_len = P_eof * B;
    uint32_t t0_idx = use_fx ? (fx_start + P - 1u) : (P - 1u);
    uint32_t t1_idx = use_fx ? n_valid : (n_valid - lat_i - 1u);
    uint32_t nrows  = (t1_idx > t0_idx) ? (t1_idx - t0_idx) : 0;
    if (nrows < 16 || m_end <= m_start)
    {
        return;
    }

    double reg_rel    = (p_diagreglambda > 1.0e-8f) ? (double) p_diagreglambda : 5.0e-3;
    double max_norm2  = (p_diagmaxnorm2 > 0.1f) ? (double) p_diagmaxnorm2 : 1.35;
    double max_dc     = 0.985;
    double vel_rmult  = (p_mr_vel_reg_mult > 0.25f) ? (double) p_mr_vel_reg_mult : 3.5;
    double vel_n2cap  = (p_mr_vel_maxnorm2 > 0.05f) ? (double) p_mr_vel_maxnorm2 : 1.0;
    double lat_tot    = (double) lat_i + lat_a;
    uint32_t t1_vel   = use_fx ? ((n_valid > 2u) ? (n_valid - 2u) : 0u)
                               : ((n_valid > lat_i + 2u) ? (n_valid - lat_i - 2u) : 0u);
    uint32_t nrows_v  = (t1_vel > t0_idx) ? (t1_vel - t0_idx) : 0u;
    int      do_vel   = (w_vel_stage != NULL && nrows_v >= 16u);

    double sum_var_ol   = 0.0;
    double sum_var_zoh  = 0.0;
    double sum_var_pred = 0.0;

#pragma omp parallel for schedule(static) reduction(+ : sum_var_ol, sum_var_zoh, sum_var_pred)
    for (uint32_t m = m_start; m < m_end; m++)
    {
        double G[EOFPF_MAX_ORDER * EOFPF_MAX_ORDER];
        double rhs[EOFPF_MAX_ORDER];
        double rhs_v[EOFPF_MAX_ORDER];
        double rhs_r[EOFPF_MAX_ORDER];
        double A[EOFPF_MAX_ORDER * EOFPF_MAX_ORDER];
        double w_sol[EOFPF_MAX_ORDER];
        double w_vel[EOFPF_MAX_ORDER];

        memset(G, 0, sizeof(double) * P * P);
        memset(rhs, 0, sizeof(double) * P);
        memset(rhs_v, 0, sizeof(double) * P);

        double s_y    = 0.0;
        double s_y2   = 0.0;
        double s_zoh2 = 0.0;

        for (uint32_t r = 0; r < nrows; r++)
        {
            uint32_t tk = t0_idx + r;
            double   yk;
            if (use_fx)
            {
                yk = (double) hist_y[(size_t) tk * NBmode + m];
            }
            else
            {
                double y0 = (double) hist_y[(size_t) (tk + lat_i) * NBmode + m];
                double y1 = (double) hist_y[(size_t) (tk + lat_i + 1u) * NBmode + m];
                yk        = (1.0 - lat_a) * y0 + lat_a * y1;
            }
            double yvk = 0.0;
            if (do_vel && r < nrows_v)
            {
                double tc = use_fx ? (double) tk : ((double) tk + lat_tot);
                yvk       = eval_cr_vel_target(hist_y, n_valid, NBmode, m, tc);
            }
            double x0   = (double) hist_x[(size_t) tk * NBmode + m];
            double dz   = yk - x0;
            s_y    += yk;
            s_y2   += yk * yk;
            s_zoh2 += dz * dz;

            for (uint32_t i = 0; i < P; i++)
            {
                double xi = (double) hist_x[(size_t) (tk - i) * NBmode + m];
                rhs[i] += xi * yk;
                if (do_vel && r < nrows_v)
                {
                    rhs_v[i] += xi * yvk;
                }
                for (uint32_t j = 0; j <= i; j++)
                {
                    G[i * P + j] += xi * (double) hist_x[(size_t) (tk - j) * NBmode + m];
                }
            }
        }

        double tr = 0.0;
        for (uint32_t i = 0; i < P; i++)
        {
            tr += G[i * P + i];
            for (uint32_t j = 0; j < i; j++)
            {
                G[j * P + i] = G[i * P + j];
            }
        }
        tr /= (double) P;

        memset(w_sol, 0, sizeof(double) * P);
        memset(w_vel, 0, sizeof(double) * P);
        if (tr > 1.0e-26)
        {
            if (use_diff_basis && P >= 2u)
            {
                double dc_u = (p_maxdcgain > 0.1f && p_maxdcgain <= 0.99995f)
                                  ? (double) p_maxdcgain
                                  : 0.995;
                (void) solve_unified_diff_block(G, rhs, P, 1u, 0u, NULL, NULL, 0, 0u, 1u, 0u, 0u,
                                                0u, 0u, 0.0, (double) nrows, (double) nrows,
                                                reg_rel, max_norm2, dc_u, w_sol, NULL, NULL, NULL);
            }
            else
            {
                double lam = reg_rel * tr;
                int    ok  = 0;
                for (int attempt = 0; attempt < 12; attempt++)
                {
                    memcpy(A, G, sizeof(double) * P * P);
                    memcpy(rhs_r, rhs, sizeof(double) * P);
                    for (uint32_t i = 0; i < P; i++)
                    {
                        A[i * P + i] += lam;
                    }
                    if (p_zoh_ridge)
                    {
                        double a_z = (double) p_zoh_decay;
                        if (a_z > 1.0e-4 && a_z < 0.95 && P > 1u)
                        {
                            double w_sum = 0.0;
                            double pw    = 1.0;
                            for (uint32_t k = 0; k < P; k++)
                            {
                                w_sum += pw;
                                pw    *= a_z;
                            }
                            pw = 1.0 / w_sum;
                            for (uint32_t k = 0; k < P; k++)
                            {
                                rhs_r[k] += lam * pw;
                                pw       *= a_z;
                            }
                        }
                        else
                        {
                            rhs_r[0] += lam;
                        }
                    }
                    if (!solve_spd_diag(P, A, rhs_r, w_sol))
                    {
                        lam *= 4.0;
                        continue;
                    }
                    double n2     = 0.0;
                    double dc_sum = 0.0;
                    for (uint32_t k = 0; k < P; k++)
                    {
                        n2     += w_sol[k] * w_sol[k];
                        dc_sum += w_sol[k];
                    }
                    ok = 1;
                    if (n2 <= max_norm2 && fabs(dc_sum) <= 1.01)
                    {
                        break;
                    }
                    lam *= 3.0;
                }
                if (!ok)
                {
                    memset(w_sol, 0, sizeof(double) * P);
                }
            }

            if (do_vel)
            {
                double lam_v = reg_rel * vel_rmult * tr;
                int    ok_v  = 0;
                for (int attempt = 0; attempt < 10; attempt++)
                {
                    memcpy(A, G, sizeof(double) * P * P);
                    for (uint32_t i = 0; i < P; i++)
                    {
                        A[i * P + i] += lam_v;
                    }
                    if (!solve_spd_diag(P, A, rhs_v, w_vel))
                    {
                        lam_v *= 4.0;
                        continue;
                    }
                    double n2 = 0.0;
                    for (uint32_t k = 0; k < P; k++)
                    {
                        n2 += w_vel[k] * w_vel[k];
                    }
                    ok_v = 1;
                    if (n2 <= vel_n2cap)
                    {
                        break;
                    }
                    lam_v *= 3.0;
                }
                if (!ok_v)
                {
                    memset(w_vel, 0, sizeof(double) * P);
                }
                else
                {
                    double dcv = 0.0;
                    for (uint32_t k = 0; k < P; k++)
                    {
                        dcv += w_vel[k];
                    }
                    if (fabs(dcv) > 0.25)
                    {
                        double sc = 0.25 / fabs(dcv);
                        for (uint32_t k = 0; k < P; k++)
                        {
                            w_vel[k] *= sc;
                        }
                    }
                }
            }
        }

        if (!use_diff_basis)
        {
            double dc_sum = 0.0;
            for (uint32_t k = 0; k < P; k++)
            {
                dc_sum += w_sol[k];
            }
            if (fabs(dc_sum) > max_dc)
            {
                double sc = max_dc / fabs(dc_sum);
                for (uint32_t k = 0; k < P; k++)
                {
                    w_sol[k] *= sc;
                }
            }
        }

        double wr  = 0.0;
        double wGw = 0.0;
        for (uint32_t i = 0; i < P; i++)
        {
            wr += w_sol[i] * rhs[i];
            double gi = 0.0;
            for (uint32_t j = 0; j < P; j++)
            {
                gi += G[i * P + j] * w_sol[j];
            }
            wGw += w_sol[i] * gi;
        }
        double s_pred2 = s_y2 - 2.0 * wr + wGw;
        if (s_pred2 < 0.0)
        {
            s_pred2 = 0.0;
        }
        double inv_n = 1.0 / (double) nrows;
        double my    = s_y * inv_n;
        double v_ol  = s_y2 * inv_n - my * my;
        if (v_ol < 0.0)
        {
            v_ol = 0.0;
        }
        sum_var_ol   += v_ol;
        sum_var_zoh  += s_zoh2 * inv_n;
        sum_var_pred += s_pred2 * inv_n;

        uint32_t local_m = m % B;
        float   *row_out = &w_stage[(size_t) m * stride];
        uint32_t p_main  = (P_eof < P) ? P_eof : P;
        for (uint32_t k = 0; k < p_main; k++)
        {
            row_out[k * B + local_m] = (float) w_sol[k];
        }
        for (uint32_t k = p_main; k < P; k++)
        {
            row_out[pb_len + (k - p_main)] = (float) w_sol[k];
        }
        if (do_vel)
        {
            /* Enforce exact zero DC gain on velocity filter so static/slow offsets never sawtooth */
            double vmean = 0.0;
            for (uint32_t k = 0; k < P; k++)
            {
                vmean += w_vel[k];
            }
            vmean /= (double) P;
            for (uint32_t k = 0; k < P; k++)
            {
                w_vel[k] -= vmean;
            }
            float *vrow_out = &w_vel_stage[(size_t) m * stride];
            for (uint32_t k = 0; k < p_main; k++)
            {
                vrow_out[k * B + local_m] = (float) w_vel[k];
            }
            for (uint32_t k = p_main; k < P; k++)
            {
                vrow_out[pb_len + (k - p_main)] = (float) w_vel[k];
            }
        }
    }

    *out_var_ol   = sum_var_ol;
    *out_var_zoh  = sum_var_zoh;
    *out_var_pred = sum_var_pred;
}

/**
 * @brief Temporal-difference (increment-space) solver for leading high-SNR low-order modes
 *        (e.g. Tip-Tilt 0..1 or leading Zernikes 0..n_diff-1).
 *
 * Solves:
 *   y_m(t + d) - x_m(t) = sum_{k=0}^{P_diff-2} v_{self,k} dx_m(t - k)
 *                       + sum_{j != m, j < C} sum_{k=0}^{P_eof-2} v_{j,k} dx_j(t - k)
 * and folds algebraically back into the standard position-lag layout of eofPFmat:
 *   w_self[0] = alpha_dc + v_self[0], w_self[k] = v_self[k] - v_self[k-1], w_self[last] = -v_self[last]
 *   w_j[0]    = v_j[0],               w_j[k]    = v_j[k] - v_j[k-1],       w_j[last]    = -v_j[last]
 *
 * Guarantees identically:
 *   1. Self DC gain == alpha_dc (eliminates 0-5 Hz droop without post-hoc row rescaling).
 *   2. Every off-diagonal mode coupling sums to 0.0 at DC (zero cross-mode DC/petal leakage).
 *   3. Ridge lambda scales with dynamic increment variance rather than huge 0-5 Hz DC variance,
 *      preventing ridge starvation of 49/100/138 Hz vibration eigenvectors.
 */
static void solve_diff_loworder(const float *hist_x,
                                const float *hist_y,
                                int          use_fx,
                                uint32_t     fx_start,
                                uint32_t     NBmode,
                                uint32_t     n_diff,
                                uint32_t     n_valid,
                                uint32_t     P_eof,
                                uint32_t     P_diff,
                                uint32_t     B,
                                uint32_t     stride,
                                uint32_t     lat_i,
                                double       lat_a,
                                int          couple,
                                float       *w_stage,
                                double      *out_var_ol,
                                double      *out_var_zoh,
                                double      *out_var_pred,
                                double      *out_e_tot,
                                double      *out_e_off)
{
    if (n_diff == 0u || P_diff < 2u)
    {
        return;
    }

    uint32_t pb_len = P_eof * B;
    uint32_t t0_idx = (use_fx ? fx_start : 0u) + P_diff - 1u;
    uint32_t t1_idx = use_fx ? n_valid : ((n_valid > lat_i + 1u) ? (n_valid - lat_i - 1u) : 0u);
    uint32_t nrows  = (t1_idx > t0_idx) ? (t1_idx - t0_idx) : 0u;
    if (nrows < 16u)
    {
        return;
    }

    uint32_t pd_self  = P_diff - 1u;
    uint32_t pd_cross = (P_eof > 1u) ? (P_eof - 1u) : 0u;
    uint32_t c_max    = (couple && n_diff >= 2u && pd_cross >= 1u) ? n_diff : 1u;
    if (c_max > B)
    {
        c_max = B;
    }
    if (c_max > 16u)
    {
        c_max = 16u;
    }

    double reg_init = (p_diff_reg > 1.0e-8f) ? (double) p_diff_reg : 0.05;
    double max_n2   = (p_diff_maxnorm2 > 1.05f) ? (double) p_diff_maxnorm2 : 4.0;
    double alpha_dc =
        (p_diff_maxdcgain >= 0.90f && p_diff_maxdcgain <= 0.99995f) ? (double) p_diff_maxdcgain
                                                                    : 0.9995;
    double hi_max_n2 =
        (p_maxnorm2 > 1.05f && (double) p_maxnorm2 < max_n2) ? (double) p_maxnorm2 : max_n2;
    double hi_alpha_dc =
        (p_maxdcgain >= 0.90f && (double) p_maxdcgain < alpha_dc) ? (double) p_maxdcgain
                                                                  : alpha_dc;

    double sum_var_ol   = 0.0;
    double sum_var_zoh  = 0.0;
    double sum_var_pred = 0.0;
    double sum_e_tot    = 0.0;
    double sum_e_off    = 0.0;

#pragma omp parallel for schedule(dynamic) \
    reduction(+ : sum_var_ol, sum_var_zoh, sum_var_pred, sum_e_tot, sum_e_off)
    for (uint32_t m = 0; m < n_diff; m++)
    {
        uint32_t c_m        = (m < c_max) ? c_max : 1u;
        double   max_n2_m   = (m < c_max) ? max_n2 : hi_max_n2;
        double   alpha_dc_m = (m < c_max) ? alpha_dc : hi_alpha_dc;
        double   hard_n2_m  = (m < c_max) ? (1.5 * max_n2_m) : (1.25 * max_n2_m);
        uint32_t n_x        = (c_m > 1u) ? (c_m - 1u) : 0u;
        uint32_t D_m = pd_self + n_x * pd_cross;
        double  *Xm  = (double *) malloc(sizeof(double) * (size_t) nrows * D_m);
        double  *dym = (double *) malloc(sizeof(double) * (size_t) nrows);
        double  *Gm  = (double *) malloc(sizeof(double) * (size_t) D_m * D_m);
        double  *Am  = (double *) malloc(sizeof(double) * (size_t) D_m * D_m);
        double  *rm  = (double *) malloc(sizeof(double) * (size_t) D_m);
        double  *vm  = (double *) malloc(sizeof(double) * (size_t) D_m);
        if (!Xm || !dym || !Gm || !Am || !rm || !vm)
        {
            free(vm);
            free(rm);
            free(Am);
            free(Gm);
            free(dym);
            free(Xm);
            continue;
        }

        uint32_t x_modes[16];
        uint32_t nx_idx = 0;
        for (uint32_t j = 0; j < c_m; j++)
        {
            if (j != m)
            {
                x_modes[nx_idx++] = j;
            }
        }

        double s_y    = 0.0;
        double s_y2   = 0.0;
        double s_zoh2 = 0.0;

        for (uint32_t r = 0; r < nrows; r++)
        {
            uint32_t tk = t0_idx + r;
            double   yk;
            if (use_fx)
            {
                yk = (double) hist_y[(size_t) tk * NBmode + m];
            }
            else
            {
                double y0 = (double) hist_y[(size_t) (tk + lat_i) * NBmode + m];
                double y1 = (double) hist_y[(size_t) (tk + lat_i + 1u) * NBmode + m];
                yk        = (1.0 - lat_a) * y0 + lat_a * y1;
            }
            double x0 = (double) hist_x[(size_t) tk * NBmode + m];
            double dz = yk - x0;
            dym[r]    = dz;
            s_y      += yk;
            s_y2     += yk * yk;
            s_zoh2   += dz * dz;

            double *xrow = &Xm[(size_t) r * D_m];
            for (uint32_t k = 0; k < pd_self; k++)
            {
                double a = (double) hist_x[(size_t) (tk - k) * NBmode + m];
                double b = (double) hist_x[(size_t) (tk - k - 1u) * NBmode + m];
                xrow[k]  = a - b;
            }
            for (uint32_t c = 0; c < n_x; c++)
            {
                uint32_t mj   = x_modes[c];
                double  *xseg = &xrow[pd_self + c * pd_cross];
                for (uint32_t k = 0; k < pd_cross; k++)
                {
                    double a = (double) hist_x[(size_t) (tk - k) * NBmode + mj];
                    double b = (double) hist_x[(size_t) (tk - k - 1u) * NBmode + mj];
                    xseg[k]  = a - b;
                }
            }
        }

        cblas_dsyrk(CblasRowMajor, CblasLower, CblasTrans, (int) D_m, (int) nrows, 1.0, Xm,
                    (int) D_m, 0.0, Gm, (int) D_m);
        for (uint32_t i = 0; i < D_m; i++)
        {
            for (uint32_t j = 0; j < i; j++)
            {
                Gm[(size_t) j * D_m + i] = Gm[(size_t) i * D_m + j];
            }
        }
        cblas_dgemv(CblasRowMajor, CblasTrans, (int) nrows, (int) D_m, 1.0, Xm, (int) D_m, dym, 1,
                    0.0, rm, 1);

        double tr = 0.0;
        for (uint32_t i = 0; i < D_m; i++)
        {
            tr += Gm[(size_t) i * D_m + i];
        }
        tr /= (double) D_m;

        memset(vm, 0, sizeof(double) * (size_t) D_m);
        int    solved = 0;
        double n2_v   = 0.0;
        double n2_pos = alpha_dc_m * alpha_dc_m;

        if (tr > 1.0e-26)
        {
            double g_self     = Gm[0];
            double diag_floor = (g_self > 0.0) ? (1.0e-2 * g_self) : (1.0e-3 * tr);
            if (diag_floor < 1.0e-4 * tr)
            {
                diag_floor = 1.0e-4 * tr;
            }
            double lam_rel = reg_init;
            for (int attempt = 0; attempt < 12; attempt++)
            {
                memcpy(Am, Gm, sizeof(double) * (size_t) D_m * D_m);
                for (uint32_t i = 0; i < D_m; i++)
                {
                    double gi = Gm[(size_t) i * D_m + i];
                    double di = (gi > diag_floor) ? gi : diag_floor;
                    Am[(size_t) i * D_m + i] += lam_rel * di;
                }
                memcpy(vm, rm, sizeof(double) * (size_t) D_m);
                if (LAPACKE_dpotrf(LAPACK_ROW_MAJOR, 'L', (lapack_int) D_m, Am, (lapack_int) D_m) !=
                    0)
                {
                    lam_rel *= 4.0;
                    continue;
                }
                if (LAPACKE_dpotrs(LAPACK_ROW_MAJOR, 'L', (lapack_int) D_m, 1, Am, (lapack_int) D_m,
                                   vm, 1) != 0)
                {
                    lam_rel *= 4.0;
                    continue;
                }

                // Evaluate position-space equivalent L2 norm^2 without touching alpha_dc_m
                double v_part = vm[0] * vm[0];
                for (uint32_t k = 1; k < pd_self; k++)
                {
                    double wk = vm[k] - vm[k - 1u];
                    v_part   += wk * wk;
                }
                v_part += vm[pd_self - 1u] * vm[pd_self - 1u];
                for (uint32_t c = 0; c < n_x; c++)
                {
                    const double *vs = &vm[pd_self + c * pd_cross];
                    v_part          += vs[0] * vs[0];
                    for (uint32_t k = 1; k < pd_cross; k++)
                    {
                        double wk = vs[k] - vs[k - 1u];
                        v_part   += wk * wk;
                    }
                    v_part += vs[pd_cross - 1u] * vs[pd_cross - 1u];
                }
                n2_v   = v_part;
                n2_pos = alpha_dc_m * alpha_dc_m + 2.0 * alpha_dc_m * vm[0] + v_part;
                solved = 1;
                if (n2_pos <= max_n2_m)
                {
                    break;
                }
                lam_rel *= 2.0;
            }
        }

        if (!solved)
        {
            memset(vm, 0, sizeof(double) * (size_t) D_m);
        }
        else if (n2_pos > hard_n2_m && n2_v > 1.0e-24)
        {
            // Scale ONLY increment weights v so exact self-DC gain == alpha_dc_m is preserved.
            double b_q  = 2.0 * alpha_dc_m * vm[0];
            double c_q  = alpha_dc_m * alpha_dc_m - hard_n2_m;
            double disc = b_q * b_q - 4.0 * n2_v * c_q;
            double sc   = (disc > 0.0) ? ((-b_q + sqrt(disc)) / (2.0 * n2_v)) : 0.0;
            if (sc < 0.0)
            {
                sc = 0.0;
            }
            if (sc > 1.0)
            {
                sc = 1.0;
            }
            for (uint32_t d = 0; d < D_m; d++)
            {
                vm[d] *= sc;
            }
        }

        // Exact training residual: err = yk - (alpha_dc_m * x0 + Xm * vm)
        double s_pred2 = 0.0;
        for (uint32_t r = 0; r < nrows; r++)
        {
            uint32_t      tk   = t0_idx + r;
            const double *xrow = &Xm[(size_t) r * D_m];
            double        dv   = 0.0;
            for (uint32_t d = 0; d < D_m; d++)
            {
                dv += xrow[d] * vm[d];
            }
            double x0  = (double) hist_x[(size_t) tk * NBmode + m];
            double err = dym[r] + (1.0 - alpha_dc_m) * x0 - dv;
            s_pred2   += err * err;
        }
        double inv_n = 1.0 / (double) nrows;
        double my    = s_y * inv_n;
        double v_ol  = s_y2 * inv_n - my * my;
        if (v_ol < 0.0)
        {
            v_ol = 0.0;
        }
        sum_var_ol   += v_ol;
        sum_var_zoh  += s_zoh2 * inv_n;
        sum_var_pred += s_pred2 * inv_n;

        // Pack folded position-lag weights into standard eofPFmat row [P*B + diag_tail]
        float   *row_out = &w_stage[(size_t) m * stride];
        uint32_t local_m = m % B;
        memset(row_out, 0, sizeof(float) * stride);

        for (uint32_t k = 0; k < P_diff; k++)
        {
            double wk = 0.0;
            if (k == 0u)
            {
                wk = alpha_dc_m + vm[0];
            }
            else if (k < pd_self)
            {
                wk = vm[k] - vm[k - 1u];
            }
            else
            {
                wk = -vm[pd_self - 1u];
            }
            if (k < P_eof)
            {
                row_out[(size_t) k * B + local_m] = (float) wk;
            }
            else
            {
                row_out[pb_len + (k - P_eof)] = (float) wk;
            }
            sum_e_tot += wk * wk;
        }

        for (uint32_t c = 0; c < n_x; c++)
        {
            uint32_t      mj = x_modes[c];
            const double *vs = &vm[pd_self + c * pd_cross];
            for (uint32_t k = 0; k < P_eof; k++)
            {
                double wk = 0.0;
                if (k == 0u)
                {
                    wk = vs[0];
                }
                else if (k < pd_cross)
                {
                    wk = vs[k] - vs[k - 1u];
                }
                else
                {
                    wk = -vs[pd_cross - 1u];
                }
                row_out[(size_t) k * B + mj] = (float) wk;
                sum_e_tot                   += wk * wk;
                sum_e_off                   += wk * wk;
            }
        }

        free(vm);
        free(rm);
        free(Am);
        free(Gm);
        free(dym);
        free(Xm);
    }

    if (out_var_ol != NULL)
    {
        *out_var_ol += sum_var_ol;
    }
    if (out_var_zoh != NULL)
    {
        *out_var_zoh += sum_var_zoh;
    }
    if (out_var_pred != NULL)
    {
        *out_var_pred += sum_var_pred;
    }
    if (out_e_tot != NULL)
    {
        *out_e_tot += sum_e_tot;
    }
    if (out_e_off != NULL)
    {
        *out_e_off += sum_e_off;
    }
}

static void unfold_diff_cols_to_pos(const double *alpha_vec,
                                    const double *V,
                                    uint32_t      P,
                                    uint32_t      b,
                                    double       *W_pos)
{
    uint32_t pm1 = P - 1u;
    for (uint32_t j = 0; j < b; j++)
    {
        for (uint32_t i = 0; i < b; i++)
        {
            double v0 = V[(size_t) i * b + j];
            W_pos[(size_t) i * b + j] = (i == j) ? (alpha_vec[j] + v0) : v0;
        }
    }
    for (uint32_t k = 1u; k < pm1; k++)
    {
        for (uint32_t i = 0; i < b; i++)
        {
            size_t row_k   = (size_t) (k * b + i) * b;
            size_t row_km1 = (size_t) ((k - 1u) * b + i) * b;
            for (uint32_t j = 0; j < b; j++)
            {
                W_pos[row_k + j] = V[row_k + j] - V[row_km1 + j];
            }
        }
    }
    for (uint32_t i = 0; i < b; i++)
    {
        size_t row_last = (size_t) (pm1 * b + i) * b;
        size_t row_prev = (size_t) ((pm1 - 1u) * b + i) * b;
        for (uint32_t j = 0; j < b; j++)
        {
            W_pos[row_last + j] = -V[row_prev + j];
        }
    }
}

/**
 * Unified Difference-Basis Block-EOF solver operating directly on any block's (G_blk, R_blk).
 *
 * Applies the exact bidiagonal congruence transform T = L (x) I_b (1 level + P-1 differences)
 * to (G_blk, R_blk) so every block inherits exact self-DC gain, identically zero cross-mode DC
 * leakage, dynamic-increment sqrt-trace ridge conditioning, SNR-adaptive EWMA prior / norm cap,
 * and optional 2-iteration exact BCD self-diagonal tail extension (lags P..P_diag-1) for ALL
 * modes — compatible with exponential chunk-Gram (gram_halflife), regime_kmax, and windlayers.
 */
static int solve_unified_diff_block(const double *G_blk,
                                    const double *R_blk,
                                    uint32_t      P,
                                    uint32_t      b,
                                    uint32_t      diag_tail,
                                    const float  *hist_x,
                                    const float  *hist_fm,
                                    int           use_fx,
                                    uint32_t      fx_t0,
                                    uint32_t      NBmode,
                                    uint32_t      s0,
                                    uint32_t      n_valid,
                                    uint32_t      max_tail_rows,
                                    uint32_t      lat_i,
                                    double        lat_a,
                                    double        w_emp,
                                    double        w_tot,
                                    double        reg_init,
                                    double        max_norm2,
                                    double        max_dc,
                                    double       *W_pos_out,
                                    double       *W_tail_out,
                                    double       *lam_used_out,
                                    double       *blk_mse_out)
{
    uint32_t D = P * b;
    if (blk_mse_out != NULL)
    {
        *blk_mse_out = -1.0;
    }
    if (P < 2u || b == 0u)
    {
        memset(W_pos_out, 0, sizeof(double) * (size_t) D * b);
        if (W_tail_out != NULL && diag_tail > 0u)
        {
            memset(W_tail_out, 0, sizeof(double) * (size_t) b * diag_tail);
        }
        return 0;
    }

    uint32_t pm1    = P - 1u;
    uint32_t Dd     = pm1 * b;
    uint32_t P_diag = P + diag_tail;

    double *G_tmp   = (double *) malloc(sizeof(double) * (size_t) D * D);
    double *G_diff  = (double *) malloc(sizeof(double) * (size_t) D * D);
    double *R_diff  = (double *) malloc(sizeof(double) * (size_t) D * b);
    double *Gdd     = (double *) malloc(sizeof(double) * (size_t) Dd * Dd);
    double *A_dd    = (double *) malloc(sizeof(double) * (size_t) Dd * Dd);
    double *RHS0    = (double *) malloc(sizeof(double) * (size_t) Dd * b);
    double *V_pri_u = (double *) calloc((size_t) Dd * b, sizeof(double));
    double *V_pri   = (double *) calloc((size_t) Dd * b, sizeof(double));
    double *V_sol   = (double *) calloc((size_t) Dd * b, sizeof(double));
    double *B_mat   = (double *) malloc(sizeof(double) * (size_t) Dd * b);
    double *U_r     = (double *) malloc(sizeof(double) * (size_t) Dd * b);
    double *U_g     = (double *) malloc(sizeof(double) * (size_t) Dd * b);
    double *d_sc    = (double *) malloc(sizeof(double) * (size_t) Dd);
    if (!G_tmp || !G_diff || !R_diff || !Gdd || !A_dd || !RHS0 || !V_pri_u || !V_pri || !V_sol ||
        !B_mat || !U_r || !U_g || !d_sc)
    {
        free(d_sc);
        free(U_g);
        free(U_r);
        free(B_mat);
        free(V_sol);
        free(V_pri);
        free(V_pri_u);
        free(RHS0);
        free(A_dd);
        free(Gdd);
        free(R_diff);
        free(G_diff);
        free(G_tmp);
        return 0;
    }

    /* 1. Exact congruence transform: G_diff = T G_blk T^T, R_diff = T R_blk */
    for (uint32_t p = 0; p < P; p++)
    {
        for (uint32_t i = 0; i < b; i++)
        {
            size_t r_dst = (size_t) (p * b + i);
            if (p == 0u)
            {
                memcpy(&G_tmp[r_dst * D], &G_blk[r_dst * D], sizeof(double) * D);
                memcpy(&R_diff[r_dst * b], &R_blk[r_dst * b], sizeof(double) * b);
            }
            else
            {
                const double *g_prev = &G_blk[(size_t) ((p - 1u) * b + i) * D];
                const double *g_cur  = &G_blk[r_dst * D];
                double       *g_out  = &G_tmp[r_dst * D];
                for (uint32_t c = 0; c < D; c++)
                {
                    g_out[c] = g_prev[c] - g_cur[c];
                }
                const double *r_prev = &R_blk[(size_t) ((p - 1u) * b + i) * b];
                const double *r_cur  = &R_blk[r_dst * b];
                double       *r_out  = &R_diff[r_dst * b];
                for (uint32_t j = 0; j < b; j++)
                {
                    r_out[j] = r_prev[j] - r_cur[j];
                }
            }
        }
    }
    for (uint32_t r = 0; r < D; r++)
    {
        const double *gt = &G_tmp[(size_t) r * D];
        double       *gd = &G_diff[(size_t) r * D];
        memcpy(gd, gt, sizeof(double) * b);
        for (uint32_t q = 1u; q < P; q++)
        {
            const double *gt_prev = &gt[(size_t) (q - 1u) * b];
            const double *gt_cur  = &gt[(size_t) q * b];
            double       *gd_q    = &gd[(size_t) q * b];
            for (uint32_t j = 0; j < b; j++)
            {
                gd_q[j] = gt_prev[j] - gt_cur[j];
            }
        }
    }

    /* Extract Gdd [Dd x Dd] symmetrically */
    for (uint32_t r = 0; r < Dd; r++)
    {
        memcpy(&Gdd[(size_t) r * Dd], &G_diff[(size_t) (r + b) * D + b], sizeof(double) * Dd);
    }
    for (uint32_t r = 0; r < Dd; r++)
    {
        for (uint32_t c = 0; c < r; c++)
        {
            double v             = 0.5 * (Gdd[(size_t) r * Dd + c] + Gdd[(size_t) c * Dd + r]);
            Gdd[(size_t) r * Dd + c] = v;
            Gdd[(size_t) c * Dd + r] = v;
        }
    }

    /* 2. Data-driven smooth SNR schedule from var(x_j)/var(dx_j) (no hardcoded mode cutoff!) */
    double alpha_lo  = (p_diff_maxdcgain >= 0.90f && p_diff_maxdcgain <= 0.99995f)
                           ? (double) p_diff_maxdcgain
                           : 0.9995;
    double max_n2_lo = (p_diff_maxnorm2 > 1.05f) ? (double) p_diff_maxnorm2 : 4.0;
    if (alpha_lo < max_dc)
    {
        alpha_lo = max_dc;
    }
    if (max_n2_lo < max_norm2)
    {
        max_n2_lo = max_norm2;
    }
    double a_z_cfg = (p_zoh_ridge && p_zoh_decay > 1.0e-4f && p_zoh_decay < 0.95f)
                         ? (double) p_zoh_decay
                         : 0.0;

    double alpha_max[EOFPF_MAX_BLOCK];
    double alpha_vec[EOFPF_MAX_BLOCK];
    double cap_vec[EOFPF_MAX_BLOCK];
    double decay_vec[EOFPF_MAX_BLOCK];
    double sj_vec[EOFPF_MAX_BLOCK];
    double wn_mult[EOFPF_MAX_BLOCK];
    for (uint32_t j = 0; j < b; j++)
    {
        double vx    = G_diff[(size_t) j * D + j];
        double vdx   = Gdd[(size_t) j * Dd + j];
        double ratio = (vdx > 1.0e-30 && vx > vdx) ? (vx / vdx) : 1.0;
        double sj    = (log10(ratio) - 2.0) / 1.5;
        if (sj < 0.0)
        {
            sj = 0.0;
        }
        if (sj > 1.0)
        {
            sj = 1.0;
        }
        sj_vec[j]    = sj;
        alpha_max[j] = max_dc + sj * (alpha_lo - max_dc);
        alpha_vec[j] = 0.0;
        cap_vec[j]   = max_norm2 + sj * (max_n2_lo - max_norm2);
        decay_vec[j] = a_z_cfg * (1.0 - sj);

        /* First-principles increment white-noise fraction from lag-1 diff autocorrelation:
         * white noise has rho_dx1 = -0.5 -> (1 + 2*rho_dx1) = 0; smooth signal has >= 0.
         * Scales diff-space ridge inversely with increment signal fraction (capped at 8x),
         * avoiding both low-order ridge starvation and high-order noise overfit across stages. */
        double wm = 1.0;
        if (pm1 >= 2u && vdx > 1.0e-30)
        {
            double rho1     = Gdd[(size_t) j * Dd + (b + j)] / vdx;
            double sig_frac = 1.0 + 2.0 * rho1;
            if (sig_frac < 0.125)
            {
                sig_frac = 0.125;
            }
            if (sig_frac > 1.0)
            {
                sig_frac = 1.0;
            }
            wm = 1.0 / sig_frac;
        }
        wn_mult[j] = wm;

        /* Unit-DC difference-space EWMA prior V_pri_u[k*b + j, j] = -sum_{r=k+1}^{P-1} p_r */
        if (decay_vec[j] > 1.0e-4)
        {
            double pw[EOFPF_MAX_ORDER];
            double wsum = 0.0;
            double pk   = 1.0;
            for (uint32_t k = 0; k < P; k++)
            {
                pw[k]  = pk;
                wsum  += pk;
                pk    *= decay_vec[j];
            }
            double tail_s = 0.0;
            for (uint32_t k = pm1; k > 0u; k--)
            {
                tail_s += pw[k] / wsum;
                V_pri_u[(size_t) ((k - 1u) * b + j) * b + j] = -tail_s;
            }
        }
    }

    /* Upper-bounded geometric-mean ridge scaling weighted by increment noise-to-signal */
    double tr = 0.0;
    for (uint32_t i = 0; i < Dd; i++)
    {
        double gi = Gdd[(size_t) i * Dd + i];
        if (gi > 0.0)
        {
            tr += gi;
        }
    }
    tr /= (double) Dd;

    int    solved       = 0;
    double lam_rel_used = reg_init;
    if (tr > 1.0e-26)
    {
        double g_floor = 1.0e-6 * tr;
        for (uint32_t i = 0; i < Dd; i++)
        {
            double gi = Gdd[(size_t) i * Dd + i];
            if (gi < g_floor)
            {
                gi = g_floor;
            }
            double base_d = (gi >= tr) ? gi : sqrt(gi * tr);
            d_sc[i]       = base_d * wn_mult[i % b];
        }

        double lam_rel = reg_init;
        if (w_tot > 1.0 && w_tot < 6.0 * (double) Dd)
        {
            double dof_sc = (6.0 * (double) Dd) / w_tot;
            if (dof_sc > 12.0)
            {
                dof_sc = 12.0;
            }
            lam_rel *= dof_sc;
        }
        double ratio_sorted[EOFPF_MAX_BLOCK];
        for (int attempt = 0; attempt < 12; attempt++)
        {
            memcpy(A_dd, Gdd, sizeof(double) * (size_t) Dd * Dd);
            for (uint32_t i = 0; i < Dd; i++)
            {
                A_dd[(size_t) i * Dd + i] += lam_rel * d_sc[i];
            }
            if (LAPACKE_dpotrf(LAPACK_ROW_MAJOR, 'L', (lapack_int) Dd, A_dd, (lapack_int) Dd) != 0)
            {
                lam_rel *= 4.0;
                continue;
            }

            /* Exact 1D Schur-complement solve for each mode's optimal self-DC gain alpha_j
             * jointly with V[:, j], keeping cross-mode DC gain identically zero! */
            for (uint32_t r = 0; r < Dd; r++)
            {
                double        ls    = lam_rel * d_sc[r];
                const double *gd0_r = &G_diff[(size_t) (r + b) * D];
                const double *rdy_r = &R_diff[(size_t) (r + b) * b];
                const double *vpu_r = &V_pri_u[(size_t) r * b];
                double       *bm_r  = &B_mat[(size_t) r * b];
                double       *ur_r  = &U_r[(size_t) r * b];
                double       *ug_r  = &U_g[(size_t) r * b];
                for (uint32_t j = 0; j < b; j++)
                {
                    double bv = gd0_r[j] - ls * vpu_r[j];
                    bm_r[j]   = bv;
                    ug_r[j]   = bv;
                    ur_r[j]   = rdy_r[j];
                }
            }
            if (LAPACKE_dpotrs(LAPACK_ROW_MAJOR, 'L', (lapack_int) Dd, (lapack_int) b, A_dd,
                               (lapack_int) Dd, U_r, (lapack_int) b) != 0 ||
                LAPACKE_dpotrs(LAPACK_ROW_MAJOR, 'L', (lapack_int) Dd, (lapack_int) b, A_dd,
                               (lapack_int) Dd, U_g, (lapack_int) b) != 0)
            {
                lam_rel *= 4.0;
                continue;
            }

            for (uint32_t j = 0; j < b; j++)
            {
                double g00    = G_diff[(size_t) j * D + j];
                double r0y    = R_diff[(size_t) j * b + j];
                double bu_r   = 0.0;
                double bu_g   = 0.0;
                double vpLvp  = 0.0;
                double lam_dc = 5.0e-4 + (1.0 - sj_vec[j]) * 0.05 * reg_init;
                for (uint32_t r = 0; r < Dd; r++)
                {
                    size_t idx = (size_t) r * b + j;
                    double bv  = B_mat[idx];
                    bu_r      += bv * U_r[idx];
                    bu_g      += bv * U_g[idx];
                    double vp  = V_pri_u[idx];
                    if (vp != 0.0)
                    {
                        vpLvp += (lam_rel * d_sc[r]) * vp * vp;
                    }
                }
                double num = r0y - bu_r;
                double den = g00 * (1.0 + lam_dc) + vpLvp - bu_g;
                double aj  = (den > 1.0e-30) ? (num / den) : 0.0;
                if (aj < 0.0)
                {
                    aj = 0.0;
                }
                if (aj > alpha_max[j])
                {
                    aj = alpha_max[j];
                }
                alpha_vec[j] = aj;
                for (uint32_t r = 0; r < Dd; r++)
                {
                    size_t idx = (size_t) r * b + j;
                    V_sol[idx] = U_r[idx] - aj * U_g[idx];
                }
            }

            unfold_diff_cols_to_pos(alpha_vec, V_sol, P, b, W_pos_out);
            for (uint32_t j = 0; j < b; j++)
            {
                double n2 = 0.0;
                for (uint32_t d = 0; d < D; d++)
                {
                    double wv = W_pos_out[(size_t) d * b + j];
                    n2       += wv * wv;
                }
                ratio_sorted[j] = n2 / cap_vec[j];
            }
            solved       = 1;
            lam_rel_used = lam_rel;
            qsort(ratio_sorted, b, sizeof(double), cmp_double_asc);
            uint32_t idx95   = (b > 1u) ? (uint32_t) (0.95 * (double) (b - 1u)) : 0u;
            double   p95_lim = (diag_tail > 0u) ? 1.5 : 1.0;
            if (ratio_sorted[idx95] <= p95_lim)
            {
                break;
            }
            lam_rel *= 2.0;
        }
    }

    if (!solved)
    {
        memset(W_pos_out, 0, sizeof(double) * (size_t) D * b);
        if (W_tail_out != NULL && diag_tail > 0u)
        {
            memset(W_tail_out, 0, sizeof(double) * (size_t) b * diag_tail);
        }
        if (lam_used_out != NULL)
        {
            *lam_used_out = lam_rel_used;
        }
        free(d_sc);
        free(U_g);
        free(U_r);
        free(B_mat);
        free(V_sol);
        free(V_pri);
        free(V_pri_u);
        free(RHS0);
        free(A_dd);
        free(Gdd);
        free(R_diff);
        free(G_diff);
        free(G_tmp);
        return 0;
    }

    /* Populate V_pri and RHS0 at optimal alpha_vec for tail BCD & DC-preserving norm clamp */
    for (uint32_t r = 0; r < Dd; r++)
    {
        const double *gd0_r = &G_diff[(size_t) (r + b) * D];
        const double *rdy_r = &R_diff[(size_t) (r + b) * b];
        const double *vpu_r = &V_pri_u[(size_t) r * b];
        double       *vp_r  = &V_pri[(size_t) r * b];
        double       *rh_r  = &RHS0[(size_t) r * b];
        for (uint32_t j = 0; j < b; j++)
        {
            vp_r[j] = alpha_vec[j] * vpu_r[j];
            rh_r[j] = rdy_r[j] - gd0_r[j] * alpha_vec[j];
        }
    }

    /* 3. Unified all-mode self-diagonal tail extension (lags P..P_diag-1, 2-iter BCD) */
    double  *Vt_all   = NULL;
    double  *Xt_keep  = NULL;
    double  *Yt_keep  = NULL;
    double  *Res_keep = NULL;
    uint32_t t0_keep  = 0u;
    uint32_t nr_keep  = 0u;
    if (diag_tail > 0u && W_tail_out != NULL)
    {
        memset(W_tail_out, 0, sizeof(double) * (size_t) b * diag_tail);
        uint32_t t0_t = use_fx ? (fx_t0 + P_diag - 1u) : (P_diag - 1u);
        uint32_t t1_t = use_fx ? n_valid : ((n_valid > lat_i + 1u) ? (n_valid - lat_i - 1u) : 0u);
        uint32_t nr_t = (t1_t > t0_t) ? (t1_t - t0_t) : 0u;
        uint32_t nr_cap = (max_tail_rows > 0u && max_tail_rows < 8192u) ? max_tail_rows : 8192u;
        if (nr_t > nr_cap)
        {
            t0_t = t1_t - nr_cap;
            nr_t = nr_cap;
        }
        if (nr_t >= 2048u)
        {
            double *Xt_pos = (double *) malloc(sizeof(double) * (size_t) nr_t * D);
            double *Zd_t   = (double *) malloc(sizeof(double) * (size_t) nr_t * Dd);
            double *Yt     = (double *) malloc(sizeof(double) * (size_t) nr_t * b);
            double *Res_b  = (double *) malloc(sizeof(double) * (size_t) nr_t * b);
            double *Y_tail = (double *) calloc((size_t) nr_t * b, sizeof(double));
            double *C_adj  = (double *) malloc(sizeof(double) * (size_t) Dd * b);
            Vt_all         = (double *) calloc((size_t) b * diag_tail, sizeof(double));
            double *Lt_all = (double *) calloc((size_t) b * diag_tail * diag_tail, sizeof(double));
            int    *Lt_ok  = (int *) calloc(b, sizeof(int));

            if (Xt_pos && Zd_t && Yt && Res_b && Y_tail && C_adj && Vt_all && Lt_all && Lt_ok)
            {
                /* Assemble local position/diff history for tail BCD */
#pragma omp parallel for schedule(static)
                for (uint32_t r = 0; r < nr_t; r++)
                {
                    uint32_t tk  = t0_t + r;
                    double  *xp  = &Xt_pos[(size_t) r * D];
                    double  *zd  = &Zd_t[(size_t) r * Dd];
                    double  *yr  = &Yt[(size_t) r * b];
                    for (uint32_t k = 0; k < P; k++)
                    {
                        const float *hk = &hist_x[(size_t) (tk - k) * NBmode + s0];
                        double      *xk = &xp[(size_t) k * b];
                        for (uint32_t j = 0; j < b; j++)
                        {
                            xk[j] = (double) hk[j];
                        }
                    }
                    for (uint32_t k = 0; k < pm1; k++)
                    {
                        const double *x0 = &xp[(size_t) k * b];
                        const double *x1 = &xp[(size_t) (k + 1u) * b];
                        double       *dk = &zd[(size_t) k * b];
                        for (uint32_t j = 0; j < b; j++)
                        {
                            dk[j] = x0[j] - x1[j];
                        }
                    }
                    if (use_fx)
                    {
                        const float *hy = &hist_fm[(size_t) tk * NBmode + s0];
                        for (uint32_t j = 0; j < b; j++)
                        {
                            yr[j] = (double) hy[j];
                        }
                    }
                    else
                    {
                        const float *hf0 = &hist_fm[(size_t) (tk + lat_i) * NBmode + s0];
                        const float *hf1 = &hist_fm[(size_t) (tk + lat_i + 1u) * NBmode + s0];
                        for (uint32_t j = 0; j < b; j++)
                        {
                            yr[j] = (1.0 - lat_a) * (double) hf0[j] + lat_a * (double) hf1[j];
                        }
                    }
                }

                /* Pre-factor per-mode tail Cholesky (diag_tail x diag_tail) */
                double reg_tail = (p_diff_reg > 1.0e-6f) ? (double) p_diff_reg : reg_init;
                if (reg_tail < 1.0e-4)
                {
                    reg_tail = 1.0e-4;
                }
#pragma omp parallel for schedule(static)
                for (uint32_t j = 0; j < b; j++)
                {
                    uint32_t m  = s0 + j;
                    double  *Xd = (double *) malloc(sizeof(double) * (size_t) nr_t * diag_tail);
                    if (!Xd)
                    {
                        continue;
                    }
                    for (uint32_t r = 0; r < nr_t; r++)
                    {
                        uint32_t tk   = t0_t + r;
                        double  *xrow = &Xd[(size_t) r * diag_tail];
                        for (uint32_t u = 0; u < diag_tail; u++)
                        {
                            uint32_t lag = pm1 + u;
                            xrow[u]      = (double) hist_x[(size_t) (tk - lag) * NBmode + m] -
                                           (double) hist_x[(size_t) (tk - lag - 1u) * NBmode + m];
                        }
                    }
                    double *Lt = &Lt_all[(size_t) j * diag_tail * diag_tail];
                    cblas_dsyrk(CblasRowMajor, CblasLower, CblasTrans, (int) diag_tail, (int) nr_t,
                                1.0, Xd, (int) diag_tail, 0.0, Lt, (int) diag_tail);
                    double tr_t = 0.0;
                    for (uint32_t u = 0; u < diag_tail; u++)
                    {
                        tr_t += Lt[(size_t) u * diag_tail + u];
                    }
                    tr_t /= (double) diag_tail;
                    if (tr_t > 1.0e-30)
                    {
                        for (uint32_t u = 0; u < diag_tail; u++)
                        {
                            Lt[(size_t) u * diag_tail + u] += reg_tail * tr_t;
                        }
                        if (LAPACKE_dpotrf(LAPACK_ROW_MAJOR, 'L', (lapack_int) diag_tail, Lt,
                                           (lapack_int) diag_tail) == 0)
                        {
                            Lt_ok[j] = 1;
                        }
                    }
                    free(Xd);
                }

                /* 2-iteration exact Block-Coordinate Descent reusing ALREADY-FACTORED A_dd! */
                double w_scale = (w_emp > 1.0) ? (w_emp / (double) nr_t) : 1.0;
                if (w_scale > 2.0)
                {
                    w_scale = 2.0;
                }
                for (int it = 0; it < 2; it++)
                {
                    unfold_diff_cols_to_pos(alpha_vec, V_sol, P, b, W_pos_out);
                    memcpy(Res_b, Yt, sizeof(double) * (size_t) nr_t * b);
                    cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, (int) nr_t, (int) b,
                                (int) D, -1.0, Xt_pos, (int) D, W_pos_out, (int) b, 1.0, Res_b,
                                (int) b);

#pragma omp parallel for schedule(static)
                    for (uint32_t j = 0; j < b; j++)
                    {
                        if (!Lt_ok[j])
                        {
                            continue;
                        }
                        uint32_t m  = s0 + j;
                        double  *vt = &Vt_all[(size_t) j * diag_tail];
                        memset(vt, 0, sizeof(double) * diag_tail);
                        for (uint32_t r = 0; r < nr_t; r++)
                        {
                            uint32_t tk = t0_t + r;
                            double   rv = Res_b[(size_t) r * b + j];
                            for (uint32_t u = 0; u < diag_tail; u++)
                            {
                                uint32_t lag = pm1 + u;
                                double dv =
                                    (double) hist_x[(size_t) (tk - lag) * NBmode + m] -
                                    (double) hist_x[(size_t) (tk - lag - 1u) * NBmode + m];
                                vt[u]       += dv * rv;
                            }
                        }
                        double *Lt = &Lt_all[(size_t) j * diag_tail * diag_tail];
                        if (LAPACKE_dpotrs(LAPACK_ROW_MAJOR, 'L', (lapack_int) diag_tail, 1, Lt,
                                           (lapack_int) diag_tail, vt, 1) != 0)
                        {
                            memset(vt, 0, sizeof(double) * diag_tail);
                            continue;
                        }
                        if (it == 0)
                        {
                            for (uint32_t r = 0; r < nr_t; r++)
                            {
                                uint32_t tk  = t0_t + r;
                                double   acc = 0.0;
                                for (uint32_t u = 0; u < diag_tail; u++)
                                {
                                    uint32_t lag = pm1 + u;
                                    double   dv  =
                                        (double) hist_x[(size_t) (tk - lag) * NBmode + m] -
                                        (double) hist_x[(size_t) (tk - lag - 1u) * NBmode + m];
                                    acc += dv * vt[u];
                                }
                                Y_tail[(size_t) r * b + j] = acc;
                            }
                        }
                    }

                    if (it == 0)
                    {
                        cblas_dgemm(CblasRowMajor, CblasTrans, CblasNoTrans, (int) Dd, (int) b,
                                    (int) nr_t, w_scale, Zd_t, (int) Dd, Y_tail, (int) b, 0.0,
                                    C_adj, (int) b);
                        for (uint32_t r = 0; r < Dd; r++)
                        {
                            double        ls   = lam_rel_used * d_sc[r];
                            const double *rh_r = &RHS0[(size_t) r * b];
                            const double *vp_r = &V_pri[(size_t) r * b];
                            const double *ca_r = &C_adj[(size_t) r * b];
                            double       *vs_r = &V_sol[(size_t) r * b];
                            for (uint32_t j = 0; j < b; j++)
                            {
                                vs_r[j] = rh_r[j] - ca_r[j] + ls * vp_r[j];
                            }
                        }
                        (void) LAPACKE_dpotrs(LAPACK_ROW_MAJOR, 'L', (lapack_int) Dd,
                                              (lapack_int) b, A_dd, (lapack_int) Dd, V_sol,
                                              (lapack_int) b);
                    }
                }
                Xt_keep  = Xt_pos;
                Yt_keep  = Yt;
                Res_keep = Res_b;
                t0_keep  = t0_t;
                nr_keep  = nr_t;
                Xt_pos   = NULL;
                Yt       = NULL;
                Res_b    = NULL;
            }
            free(Lt_ok);
            free(Lt_all);
            free(C_adj);
            free(Y_tail);
            free(Res_b);
            free(Yt);
            free(Zd_t);
            free(Xt_pos);
        }
    }

    /* 4. Unfold final (V_sol, Vt_all) with exact DC-preserving outlier norm clamp */
    unfold_diff_cols_to_pos(alpha_vec, V_sol, P, b, W_pos_out);
    for (uint32_t j = 0; j < b; j++)
    {
        if (Vt_all != NULL && diag_tail > 0u)
        {
            const double *vt = &Vt_all[(size_t) j * diag_tail];
            double       *wt = &W_tail_out[(size_t) j * diag_tail];
            W_pos_out[(size_t) (pm1 * b + j) * b + j] += vt[0];
            if (diag_tail == 1u)
            {
                wt[0] = -vt[0];
            }
            else
            {
                for (uint32_t u = 0; u + 1u < diag_tail; u++)
                {
                    wt[u] = vt[u + 1u] - vt[u];
                }
                wt[diag_tail - 1u] = -vt[diag_tail - 1u];
            }
        }

        double hard_n2 = 1.5 * cap_vec[j];
        double n2_j    = 0.0;
        for (uint32_t d = 0; d < D; d++)
        {
            double wv = W_pos_out[(size_t) d * b + j];
            n2_j     += wv * wv;
        }
        if (W_tail_out != NULL && diag_tail > 0u)
        {
            for (uint32_t u = 0; u < diag_tail; u++)
            {
                double wv = W_tail_out[(size_t) j * diag_tail + u];
                n2_j     += wv * wv;
            }
        }
        if (n2_j > hard_n2)
        {
            /* Binary-search blend toward (V_pri[:, j], 0): preserves exact self-DC & 0 cross-DC */
            double lo = 0.0;
            double hi = 1.0;
            for (int bs = 0; bs < 18; bs++)
            {
                double mid = 0.5 * (lo + hi);
                double n2m = 0.0;
                for (uint32_t i = 0; i < b; i++)
                {
                    double v_prev = 0.0;
                    for (uint32_t k = 0; k < pm1; k++)
                    {
                        size_t idx = (size_t) (k * b + i) * b + j;
                        double vk  = V_pri[idx] + mid * (V_sol[idx] - V_pri[idx]);
                        double wk  = (k == 0u) ? ((i == j) ? (alpha_vec[j] + vk) : vk)
                                               : (vk - v_prev);
                        n2m       += wk * wk;
                        v_prev     = vk;
                    }
                    double w_last = -v_prev;
                    if (i == j && Vt_all != NULL && diag_tail > 0u)
                    {
                        w_last += mid * Vt_all[(size_t) j * diag_tail];
                    }
                    n2m += w_last * w_last;
                }
                if (Vt_all != NULL && diag_tail > 0u)
                {
                    const double *vt = &Vt_all[(size_t) j * diag_tail];
                    if (diag_tail == 1u)
                    {
                        double w0 = -mid * vt[0];
                        n2m      += w0 * w0;
                    }
                    else
                    {
                        for (uint32_t u = 0; u + 1u < diag_tail; u++)
                        {
                            double wu = mid * (vt[u + 1u] - vt[u]);
                            n2m      += wu * wu;
                        }
                        double wl = -mid * vt[diag_tail - 1u];
                        n2m      += wl * wl;
                    }
                }
                if (n2m <= hard_n2)
                {
                    lo = mid;
                }
                else
                {
                    hi = mid;
                }
            }
            for (uint32_t r = 0; r < Dd; r++)
            {
                size_t idx = (size_t) r * b + j;
                V_sol[idx] = V_pri[idx] + lo * (V_sol[idx] - V_pri[idx]);
            }
            /* Re-unfold column j only */
            for (uint32_t i = 0; i < b; i++)
            {
                double v_prev = 0.0;
                for (uint32_t k = 0; k < pm1; k++)
                {
                    size_t idx     = (size_t) (k * b + i) * b + j;
                    double vk      = V_sol[idx];
                    W_pos_out[idx] = (k == 0u) ? ((i == j) ? (alpha_vec[j] + vk) : vk)
                                               : (vk - v_prev);
                    v_prev         = vk;
                }
                W_pos_out[(size_t) (pm1 * b + i) * b + j] = -v_prev;
            }
            if (Vt_all != NULL && diag_tail > 0u)
            {
                const double *vt = &Vt_all[(size_t) j * diag_tail];
                double       *wt = &W_tail_out[(size_t) j * diag_tail];
                W_pos_out[(size_t) (pm1 * b + j) * b + j] += lo * vt[0];
                if (diag_tail == 1u)
                {
                    wt[0] = -lo * vt[0];
                }
                else
                {
                    for (uint32_t u = 0; u + 1u < diag_tail; u++)
                    {
                        wt[u] = lo * (vt[u + 1u] - vt[u]);
                    }
                    wt[diag_tail - 1u] = -lo * vt[diag_tail - 1u];
                }
            }
        }
    }

    /* 5. Exact full-filter (head + tail) block training MSE when tail is active */
    if (blk_mse_out != NULL && Xt_keep != NULL && Yt_keep != NULL && Res_keep != NULL &&
        nr_keep > 0u)
    {
        memcpy(Res_keep, Yt_keep, sizeof(double) * (size_t) nr_keep * b);
        cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, (int) nr_keep, (int) b, (int) D,
                    -1.0, Xt_keep, (int) D, W_pos_out, (int) b, 1.0, Res_keep, (int) b);
        double mse_acc = 0.0;
#pragma omp parallel for schedule(static) reduction(+ : mse_acc)
        for (uint32_t r = 0; r < nr_keep; r++)
        {
            uint32_t      tk    = t0_keep + r;
            const double *res_r = &Res_keep[(size_t) r * b];
            for (uint32_t j = 0; j < b; j++)
            {
                double        e  = res_r[j];
                uint32_t      m  = s0 + j;
                const double *wt = &W_tail_out[(size_t) j * diag_tail];
                for (uint32_t u = 0; u < diag_tail; u++)
                {
                    e -= wt[u] * (double) hist_x[(size_t) (tk - (P + u)) * NBmode + m];
                }
                mse_acc += e * e;
            }
        }
        *blk_mse_out = mse_acc / (double) nr_keep;
    }

    if (lam_used_out != NULL)
    {
        *lam_used_out = lam_rel_used;
    }
    free(Res_keep);
    free(Yt_keep);
    free(Xt_keep);
    free(Vt_all);
    free(d_sc);
    free(U_g);
    free(U_r);
    free(B_mat);
    free(V_sol);
    free(V_pri);
    free(V_pri_u);
    free(RHS0);
    free(A_dd);
    free(Gdd);
    free(R_diff);
    free(G_diff);
    free(G_tmp);
    return 1;
}

static void compute_chunk_descriptor(const float            *hist_fm,
                                     uint32_t                NBmode,
                                     uint32_t                eff_modes,
                                     uint32_t                n_valid,
                                     uint32_t                n_added,
                                     const EOFPF_PHYS_PRIOR *phys,
                                     const IMGID            *img_reg,
                                     double                  act_shift_fac,
                                     double                  desc_out[EOFPF_REG_DIM])
{
    memset(desc_out, 0, sizeof(double) * EOFPF_REG_DIM);
    if (img_reg != NULL && img_reg->ID != -1 && img_reg->im != NULL)
    {
        uint32_t n = img_reg->md[0].size[0];
        if (n > EOFPF_REG_DIM)
        {
            n = EOFPF_REG_DIM;
        }
        for (uint32_t i = 0; i < n; i++)
        {
            double v    = (double) img_reg->im->array.F[i];
            desc_out[i] = isfinite(v) ? v : 0.0;
        }
        return;
    }

    uint32_t start = (n_valid > n_added) ? (n_valid - n_added) : 0u;
    uint32_t n     = (n_valid > start) ? (n_valid - start) : 0u;
    if (n < 2u || eff_modes == 0u)
    {
        return;
    }
    uint32_t m_b0  = (eff_modes < 32u) ? eff_modes : 32u;
    double   e_lo  = 0.0;
    double   e_mid = 0.0;
    double   e_hi  = 0.0;
    double   c0    = 0.0;
    double   c1    = 0.0;
    uint32_t m1    = eff_modes / 3u;
    uint32_t m2    = (2u * eff_modes) / 3u;
    if (m1 < 1u)
    {
        m1 = 1u;
    }
    if (m2 <= m1)
    {
        m2 = eff_modes;
    }
    for (uint32_t t = start; t < n_valid; t++)
    {
        const float *row = &hist_fm[(size_t) t * NBmode];
        for (uint32_t m = 0; m < eff_modes; m++)
        {
            double v2 = (double) row[m] * (double) row[m];
            if (m < m1)
            {
                e_lo += v2;
            }
            else if (m < m2)
            {
                e_mid += v2;
            }
            else
            {
                e_hi += v2;
            }
        }
        if (t > start)
        {
            const float *prv = &hist_fm[(size_t) (t - 1u) * NBmode];
            for (uint32_t m = 0; m < m_b0; m++)
            {
                c0 += (double) row[m] * (double) row[m];
                c1 += (double) row[m] * (double) prv[m];
            }
        }
    }
    double l_lo  = log(sqrt(e_lo / (double) (n * m1)) + 1.0e-6);
    double l_mid = (m2 > m1) ? log(sqrt(e_mid / (double) (n * (m2 - m1))) + 1.0e-6) : l_lo;

    if (phys != NULL && (phys->has_layers || phys->has_wind_summary))
    {
        if (act_shift_fac > 0.0)
        {
            /* Dimensionless actuator-crossing shift: v * tau_lat / d_act [actuators] + 0.1*ln(RMS_mid)
             * (0.10 factor keeps wind shift primary and prevents gust/petal spikes from collapsing memory) */
            desc_out[0] = phys->vbar_x * act_shift_fac;
            desc_out[1] = phys->vbar_y * act_shift_fac;
            desc_out[2] = phys->v_std * act_shift_fac;
            desc_out[3] = 0.10 * l_mid;
        }
        else
        {
            desc_out[0] = phys->vbar_x;
            desc_out[1] = phys->vbar_y;
            desc_out[2] = phys->v_std;
            /* Use mid-order band log-RMS (immune to low-order TT/vib/LWE petaling, low chunk
             * variance) scaled by 1.5x so seeing/SNR shifts refine wind [m/s] without false splits. */
            desc_out[3] = 1.5 * l_mid;
        }
        return;
    }

    double ac1  = (c0 > 1.0e-24) ? (c1 / c0) : 0.0;
    double l_hi = (eff_modes > m2) ? log(sqrt(e_hi / (double) (n * (eff_modes - m2))) + 1.0e-6)
                                   : l_mid;
    desc_out[0]  = 10.0 * ac1;
    desc_out[1]  = l_lo;
    desc_out[2]  = l_mid;
    desc_out[3]  = l_hi;
}

static int eval_pf_candidate_vr(const float         *cand_pf,
                                const float         *hist_fm,
                                const float         *hist_fx,
                                const EOFPF_DM_KERN *dm_kern,
                                int                  use_fx,
                                uint32_t             fx_t0,
                                uint32_t             max_slice_frames,
                                uint32_t             NBmode,
                                uint32_t             eff_modes,
                                uint32_t             P,
                                uint32_t             P_need,
                                uint32_t             diag_tail,
                                uint32_t             B,
                                uint32_t             stride,
                                uint32_t             lat_i,
                                double               lat_a,
                                float                lat_fr,
                                uint32_t             t_start,
                                uint32_t             t_end,
                                double              *X_blk,
                                double              *W_blk,
                                double              *Y_blk,
                                float               *u_oos_buf,
                                float               *y_oos_buf,
                                double              *vr_out)
{
    uint32_t n_oos = (t_end > t_start) ? (t_end - t_start) : 0u;
    if (n_oos < 8u || cand_pf == NULL || vr_out == NULL)
    {
        return 0;
    }

    uint32_t pb_len  = P * B;
    uint32_t nblocks = (eff_modes + B - 1u) / B;
    double   zoh2    = 0.0;
    double   prd2    = 0.0;

    if (use_fx && dm_kern != NULL && u_oos_buf != NULL && y_oos_buf != NULL)
    {
        uint32_t u_t0 = (t_start >= fx_t0) ? (t_start - fx_t0) : 0u;
        if (u_t0 < P_need - 1u)
        {
            u_t0 = P_need - 1u;
        }
        uint32_t n_u   = (t_end > u_t0) ? (t_end - u_t0) : 0u;
        uint32_t max_u = max_slice_frames + EOFPF_MAX_DM_TAPS + 4u;
        if (n_u > max_u)
        {
            u_t0 += (n_u - max_u);
            n_u   = max_u;
        }
        if (n_u <= fx_t0 + 8u)
        {
            return 0;
        }
        memset(u_oos_buf, 0, sizeof(float) * (size_t) n_u * NBmode);
        for (uint32_t blk = 0; blk < nblocks; blk++)
        {
            uint32_t s0 = blk * B;
            uint32_t b  = (s0 + B <= eff_modes) ? B : (eff_modes - s0);
            uint32_t D  = P * b;
            for (uint32_t r = 0; r < n_u; r++)
            {
                uint32_t tk   = u_t0 + r;
                double  *xrow = &X_blk[(size_t) r * D];
                for (uint32_t k = 0; k < P; k++)
                {
                    const float *hk = &hist_fm[(size_t) (tk - k) * NBmode + s0];
                    double      *xd = &xrow[(size_t) k * b];
                    for (uint32_t i = 0; i < b; i++)
                    {
                        xd[i] = (double) hk[i];
                    }
                }
            }
            for (uint32_t j = 0; j < b; j++)
            {
                const float *row_pf = &cand_pf[(size_t) (s0 + j) * stride];
                for (uint32_t k = 0; k < P; k++)
                {
                    const float *lag_pf = &row_pf[(size_t) k * B];
                    for (uint32_t i = 0; i < b; i++)
                    {
                        W_blk[(size_t) (k * b + i) * b + j] = (double) lag_pf[i];
                    }
                }
            }
            cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, (int) n_u, (int) b, (int) D, 1.0,
                        X_blk, (int) D, W_blk, (int) b, 0.0, Y_blk, (int) b);
            for (uint32_t r = 0; r < n_u; r++)
            {
                uint32_t tk = u_t0 + r;
                for (uint32_t j = 0; j < b; j++)
                {
                    double up = Y_blk[(size_t) r * b + j];
                    if (diag_tail > 0u)
                    {
                        const float *tail = &cand_pf[(size_t) (s0 + j) * stride + pb_len];
                        for (uint32_t kt = 0; kt < diag_tail; kt++)
                        {
                            up += (double) tail[kt] *
                                  (double) hist_fm[(size_t) (tk - (P + kt)) * NBmode + (s0 + j)];
                        }
                    }
                    u_oos_buf[(size_t) r * NBmode + (s0 + j)] = (float) up;
                }
            }
        }
        eofpf_dm_kern_convolve(dm_kern, u_oos_buf, n_u, NBmode, fx_t0, n_u, lat_fr, y_oos_buf);
        for (uint32_t r = fx_t0; r < n_u; r++)
        {
            uint32_t     tk  = u_t0 + r;
            const float *phi = &hist_fm[(size_t) tk * NBmode];
            const float *zoh = &hist_fx[(size_t) tk * NBmode];
            const float *del = &y_oos_buf[(size_t) r * NBmode];
            for (uint32_t m = 0; m < eff_modes; m++)
            {
                double dz  = (double) phi[m] - (double) zoh[m];
                double err = (double) phi[m] - (double) del[m];
                zoh2      += dz * dz;
                prd2      += err * err;
            }
        }
    }
    else
    {
        for (uint32_t blk = 0; blk < nblocks; blk++)
        {
            uint32_t s0 = blk * B;
            uint32_t b  = (s0 + B <= eff_modes) ? B : (eff_modes - s0);
            uint32_t D  = P * b;
            for (uint32_t r = 0; r < n_oos; r++)
            {
                uint32_t tk   = t_start + r;
                double  *xrow = &X_blk[(size_t) r * D];
                for (uint32_t k = 0; k < P; k++)
                {
                    const float *hk = &hist_fm[(size_t) (tk - k) * NBmode + s0];
                    double      *xd = &xrow[(size_t) k * b];
                    for (uint32_t i = 0; i < b; i++)
                    {
                        xd[i] = (double) hk[i];
                    }
                }
            }
            for (uint32_t j = 0; j < b; j++)
            {
                const float *row_pf = &cand_pf[(size_t) (s0 + j) * stride];
                for (uint32_t k = 0; k < P; k++)
                {
                    const float *lag_pf = &row_pf[(size_t) k * B];
                    for (uint32_t i = 0; i < b; i++)
                    {
                        W_blk[(size_t) (k * b + i) * b + j] = (double) lag_pf[i];
                    }
                }
            }
            cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, (int) n_oos, (int) b, (int) D,
                        1.0, X_blk, (int) D, W_blk, (int) b, 0.0, Y_blk, (int) b);
            for (uint32_t r = 0; r < n_oos; r++)
            {
                uint32_t     tk  = t_start + r;
                const float *h0  = &hist_fm[(size_t) tk * NBmode + s0];
                const float *hf0 = &hist_fm[(size_t) (tk + lat_i) * NBmode + s0];
                const float *hf1 = &hist_fm[(size_t) (tk + lat_i + 1u) * NBmode + s0];
                for (uint32_t j = 0; j < b; j++)
                {
                    double yv   = (1.0 - lat_a) * (double) hf0[j] + lat_a * (double) hf1[j];
                    double pred = Y_blk[(size_t) r * b + j];
                    if (diag_tail > 0u)
                    {
                        const float *tail = &cand_pf[(size_t) (s0 + j) * stride + pb_len];
                        for (uint32_t kt = 0; kt < diag_tail; kt++)
                        {
                            pred += (double) tail[kt] *
                                    (double) hist_fm[(size_t) (tk - (P + kt)) * NBmode + (s0 + j)];
                        }
                    }
                    double dz  = yv - (double) h0[j];
                    double err = yv - pred;
                    zoh2      += dz * dz;
                    prd2      += err * err;
                }
            }
        }
    }

    if (zoh2 <= 1.0e-24 || !isfinite(prd2))
    {
        return 0;
    }
    *vr_out = (1.0 - prd2 / zoh2) * 100.0;
    return 1;
}

static MILK_HOT errno_t mkEOFPF_compute(const MILK_RUNNABLE *self)
{
    if (dcfpsptr != NULL)
    {
        fpsresync_fps_to_modvar(dcfpsptr, dcfpsbindings, dcfpsnbindings, 1);
    }

    IMGID imgin = imgid_make_from_fpskey(p_inbuff, dcfpsname, ".inbuff");
    resolveIMGID(&imgin, ERRMODE_WARN, dcimg, dcnimg);
    if (imgin.ID == -1)
    {
        return RETURN_FAILURE;
    }

    uint32_t NBmode = imgin.md[0].size[0];
    if (NBmode == 0)
    {
        return RETURN_FAILURE;
    }

    uint32_t P = p_pforder;
    if (P < 1)
    {
        P = 1;
    }
    if (P > EOFPF_MAX_ORDER)
    {
        P = EOFPF_MAX_ORDER;
    }

    int use_diff_basis = (p_diff_basis != 0);
    if (!use_diff_basis)
    {
        const char *env_db = getenv("CACAO_PF_DIFF_BASIS");
        if (env_db != NULL &&
            (strcmp(env_db, "1") == 0 || strcmp(env_db, "ON") == 0 || strcmp(env_db, "on") == 0))
        {
            use_diff_basis = 1;
        }
    }

    uint32_t P_diff_cfg = 0;
    if (p_diff_nmode > 0u || use_diff_basis)
    {
        P_diff_cfg = (p_diff_order >= 2u) ? p_diff_order : p_diagorder;
        if (P_diff_cfg < 2u)
        {
            P_diff_cfg = 2u;
        }
        if (P_diff_cfg > EOFPF_MAX_ORDER)
        {
            P_diff_cfg = EOFPF_MAX_ORDER;
        }
    }

    uint32_t P_diag = p_diagorder;
    if (P_diff_cfg > P_diag)
    {
        P_diag = P_diff_cfg;
    }
    if (P_diag < P)
    {
        P_diag = P;
    }
    if (P_diag > EOFPF_MAX_ORDER)
    {
        P_diag = EOFPF_MAX_ORDER;
    }
    uint32_t diag_tail = P_diag - P;

    uint32_t B = p_blocksize;
    if (B < 1)
    {
        B = 1;
    }
    if (B > EOFPF_MAX_BLOCK)
    {
        B = EOFPF_MAX_BLOCK;
    }
    if (B > NBmode)
    {
        B = NBmode;
    }

    uint32_t cap_train = (p_nbtrain >= 128) ? p_nbtrain : 16384;
    if (cap_train > 65536)
    {
        cap_train = 65536;
    }

    uint32_t eff_modes_init = (p_nbmodemax < NBmode) ? p_nbmodemax : NBmode;
    uint32_t stride         = P * B + diag_tail;
    IMGID    imgoutPF       = stream_connect_create_2Df32(p_outPF, stride, NBmode);

    char out_vel_name[FUNCTION_PARAMETER_STRMAXLEN + 16];
    if (p_outPFvel[0] != '\0' && strcmp(p_outPFvel, "aol0_eofPFmat_vel") != 0)
    {
        snprintf(out_vel_name, sizeof(out_vel_name), "%s", p_outPFvel);
    }
    else
    {
        snprintf(out_vel_name, sizeof(out_vel_name), "%s_vel", p_outPF);
    }
    IMGID imgoutPFvel = stream_connect_create_2Df32(out_vel_name, stride, NBmode);

    char regtbl_name[FUNCTION_PARAMETER_STRMAXLEN + 16];
    char reghist_name[FUNCTION_PARAMETER_STRMAXLEN + 16];
    char xfer_name[FUNCTION_PARAMETER_STRMAXLEN + 16];
    snprintf(regtbl_name, sizeof(regtbl_name), "%s_regtbl", p_outPF);
    snprintf(reghist_name, sizeof(reghist_name), "%s_reghist", p_outPF);
    snprintf(xfer_name, sizeof(xfer_name), "%s_xfer", p_outPF);
    IMGID imgregtbl  = stream_connect_create_2Df32(regtbl_name, EOFPF_REGTBL_COLS, EOFPF_REG_MAX_K);
    IMGID imgreghist = stream_connect_create_2Df32(reghist_name, EOFPF_REGHIST_COLS, EOFPF_REGHIST_MAX);
    IMGID imgxfer    = stream_connect_create_2Df32(xfer_name, EOFPF_REG_MAX_K, EOFPF_REG_MAX_K);
    if (imgxfer.ID != -1 && imgxfer.im != NULL)
    {
        memset(imgxfer.im->array.F, 0,
               sizeof(float) * (size_t) EOFPF_REG_MAX_K * EOFPF_REG_MAX_K);
    }
    if (imgregtbl.ID != -1 && imgregtbl.im != NULL)
    {
        memset(imgregtbl.im->array.F, 0,
               sizeof(float) * (size_t) EOFPF_REGTBL_COLS * EOFPF_REG_MAX_K);
    }
    if (imgreghist.ID != -1 && imgreghist.im != NULL)
    {
        memset(imgreghist.im->array.F, 0,
               sizeof(float) * (size_t) EOFPF_REGHIST_COLS * EOFPF_REGHIST_MAX);
    }

    uint32_t max_slice_frames = 1;
    if (imgin.md[0].naxis == 3 && imgin.md[0].size[2] == 2 && imgin.md[0].size[1] > 1)
    {
        max_slice_frames = imgin.md[0].size[1];
    }
    else if (imgin.md[0].naxis == 3)
    {
        max_slice_frames = imgin.md[0].size[2];
    }
    else if (imgin.md[0].naxis == 2)
    {
        max_slice_frames = imgin.md[0].size[1];
    }

    /* Optional Phase-5 modules: Pass-2 DM kernel, windlayers prior, and Gram library. */
    EOFPF_DM_KERN dm_kern;
    memset(&dm_kern, 0, sizeof(dm_kern));
    if (p_dm_kernel[0] != '\0')
    {
        (void) eofpf_dm_kern_load(p_dm_kernel, NBmode, &dm_kern);
    }

    EOFPF_PHYS_PRIOR phys;
    memset(&phys, 0, sizeof(phys));
    if (p_dmmodes[0] != '\0' && p_wl_layers[0] != '\0')
    {
        (void) eofpf_phys_init(&phys, p_dmmodes, eff_modes_init, B, P, p_pup_diam, p_dm_dx, p_l0_m);
    }

    IMGID img_wl = { .ID = -1 };
    if (p_wl_layers[0] != '\0')
    {
        img_wl = imgid_make_from_name(p_wl_layers);
        resolveIMGID(&img_wl, ERRMODE_NULL, dcimg, dcnimg);
        if (img_wl.ID == -1)
        {
            read_sharedmem_image(img_wl.name, dcimg, dcnimg);
            resolveIMGID(&img_wl, ERRMODE_NULL, dcimg, dcnimg);
        }
    }
    IMGID img_reg = { .ID = -1 };
    if (p_regime_in[0] != '\0')
    {
        img_reg = imgid_make_from_name(p_regime_in);
        resolveIMGID(&img_reg, ERRMODE_NULL, dcimg, dcnimg);
        if (img_reg.ID == -1)
        {
            read_sharedmem_image(img_reg.name, dcimg, dcnimg);
            resolveIMGID(&img_reg, ERRMODE_NULL, dcimg, dcnimg);
        }
    }

    int              use_gram = (p_gram_halflife > 0.0f) || (p_regime_kmax > 0u);
    EOFPF_GRAM_STATE gstate;
    RV_BW_LADDER     reg_bw_lad;
    memset(&gstate, 0, sizeof(gstate));
    rv_bw_ladder_init(&reg_bw_lad, 0.90);
    if (use_gram)
    {
        uint32_t kmax = (p_regime_kmax > 1u) ? p_regime_kmax : 1u;
        if (eofpf_gram_init(&gstate, eff_modes_init, B, P, kmax) != 0)
        {
            use_gram = 0;
        }
        else
        {
            double init_sc[EOFPF_REG_DIM] = { (double) p_regime_s0, (double) p_regime_s1,
                                              (double) p_regime_s2, (double) p_regime_s3 };
            eofpf_gram_set_scales(&gstate, init_sc);
        }
    }

    // Frame-major history [cap_train x NBmode] + output staging buffer [NBmode x (P*B)]
    float *hist_fm   = (float *) calloc((size_t) cap_train * NBmode, sizeof(float));
    float *hist_fx   = (dm_kern.mode > 0)
                           ? (float *) calloc((size_t) cap_train * NBmode, sizeof(float))
                           : NULL;
    float *u_oos_buf = (dm_kern.mode > 0)
                           ? (float *) calloc((size_t) (max_slice_frames + EOFPF_MAX_DM_TAPS + 4u) *
                                                  NBmode,
                                              sizeof(float))
                           : NULL;
    float *y_oos_buf = (dm_kern.mode > 0)
                           ? (float *) calloc((size_t) (max_slice_frames + EOFPF_MAX_DM_TAPS + 4u) *
                                                  NBmode,
                                              sizeof(float))
                           : NULL;
    float *w_stage     = (float *) calloc((size_t) NBmode * stride, sizeof(float));
    float *w_vel_stage = (float *) calloc((size_t) NBmode * stride, sizeof(float));
    float *tmp_in      = (float *) calloc((size_t) max_slice_frames * NBmode, sizeof(float));

    // Reusable double-precision BLAS/LAPACKE workspace for one block (max size D = P * B)
    size_t  D_max = (size_t) P * B;
    double *X_blk = (double *) malloc(sizeof(double) * (size_t) cap_train * D_max);
    double *Y_blk = (double *) malloc(sizeof(double) * (size_t) cap_train * B);
    double *G_blk = (double *) malloc(sizeof(double) * D_max * D_max);
    double *A_blk = (double *) malloc(sizeof(double) * D_max * D_max);
    double *R_blk = (double *) malloc(sizeof(double) * D_max * B);
    double *W_blk = (double *) malloc(sizeof(double) * D_max * B);
    double *GW    = (double *) malloc(sizeof(double) * D_max * B);

    if (!hist_fm || !w_stage || !w_vel_stage || !tmp_in || !X_blk || !Y_blk || !G_blk || !A_blk ||
        !R_blk || !W_blk || !GW || (dm_kern.mode > 0 && (!hist_fx || !u_oos_buf || !y_oos_buf)))
    {
        eofpf_gram_free(&gstate);
        eofpf_phys_free(&phys);
        eofpf_dm_kern_free(&dm_kern);
        free(hist_fm);
        free(hist_fx);
        free(u_oos_buf);
        free(y_oos_buf);
        free(w_vel_stage);
        free(w_stage);
        free(tmp_in);
        free(X_blk);
        free(Y_blk);
        free(G_blk);
        free(A_blk);
        free(R_blk);
        free(W_blk);
        free(GW);
        return RETURN_FAILURE;
    }

    uint32_t n_valid         = 0;
    uint32_t bufs_since_ef   = 0;
    uint64_t total_g_rows    = 0;
    uint32_t frames_in_reg   = 0;
    int32_t  prev_reg_k      = -1;
    uint64_t total_in_frames = 0;
    uint32_t reghist_cnt     = 0;
    uint64_t prev_wl_cnt     = 0;
    int      wl_synced       = 0;
    o_n_updates              = 0;
    o_n_eof_updates          = 0;
    o_eof_active             = 0;
    o_n_samples              = 0;
    o_eff_samples            = 0.0f;
    o_phys_active            = 0;
    o_fx_active              = (dm_kern.mode > 0) ? 1u : 0u;
    o_regime_k               = 0;
    o_regime_cur_k           = -1;
    o_regime_merges          = 0;
    o_regime_eff_bw          = p_regime_bw;
    o_regime_best_mr         = 1.0e30f;
    o_regime_k5              = 0;
    o_wl_switches            = 0;
    o_rms_ol                 = 0.0f;
    o_rms_zoh                = 0.0f;
    o_rms_pred               = 0.0f;
    o_var_red_pct            = 0.0f;
    o_offdiag_frac           = 0.0f;
    o_last_lam               = 0.0f;
    o_rms_zoh_oos            = 0.0f;
    o_rms_pred_oos           = 0.0f;
    o_var_red_oos            = 0.0f;
    o_overfit_ratio          = 0.0f;
    o_oos_rho_d_b0           = 0.0f;
    o_oos_rejects            = 0;
    o_total_frames           = 0;
    o_reghist_rows           = 0;

    MILK_PROCINFO_INIT(self)
    MILK_PROCINFO_LOOPSTART(self)
    {
        o_fx_active = (dm_kern.mode > 0) ? 1u : 0u;

        // 1. Snapshot incoming double-buffered PSOL telemetry slice
        uint32_t     nslice  = 1;
        const float *src_ptr = imgin.im->array.F;
        if (imgin.md[0].naxis == 3 && imgin.md[0].size[2] == 2 && imgin.md[0].size[1] > 1)
        {
            nslice      = imgin.md[0].size[1];
            uint32_t sl = (uint32_t) (imgin.md[0].cnt1 & 1ULL);
            src_ptr     = &imgin.im->array.F[(size_t) sl * nslice * NBmode];
        }
        else if (imgin.md[0].naxis == 3)
        {
            nslice = imgin.md[0].size[2];
        }
        else if (imgin.md[0].naxis == 2)
        {
            nslice = imgin.md[0].size[1];
        }
        if (nslice > max_slice_frames)
        {
            nslice = max_slice_frames;
        }
        memcpy(tmp_in, src_ptr, sizeof(float) * (size_t) NBmode * nslice);

        // Skip leading dead/zero frames before loop closure
        uint32_t first_nz = nslice;
        for (uint32_t t = 0; t < nslice; t++)
        {
            const float *row = &tmp_in[(size_t) t * NBmode];
            float        e2  = 0.0f;
            uint32_t     chk = (NBmode < 16) ? NBmode : 16;
            for (uint32_t m = 0; m < chk; m++)
            {
                e2 += row[m] * row[m];
            }
            if (e2 > 1.0e-24f)
            {
                first_nz = t;
                break;
            }
        }

        uint32_t n_added   = 0;
        uint32_t fx_t0     = (dm_kern.mode > 0 && dm_kern.n_taps > 1u) ? (dm_kern.n_taps - 1u) : 0u;
        if (first_nz < nslice)
        {
            uint32_t n_add = nslice - first_nz;
            if (n_add >= cap_train)
            {
                first_nz += (n_add - cap_train);
                n_add     = cap_train;
                n_valid   = 0;
            }
            else if (n_valid + n_add > cap_train)
            {
                uint32_t drop = (n_valid + n_add) - cap_train;
                uint32_t keep = n_valid - drop;
                memmove(hist_fm, &hist_fm[(size_t) drop * NBmode],
                        sizeof(float) * (size_t) keep * NBmode);
                if (hist_fx != NULL)
                {
                    memmove(hist_fx, &hist_fx[(size_t) drop * NBmode],
                            sizeof(float) * (size_t) keep * NBmode);
                }
                n_valid = keep;
            }
            uint32_t old_valid = n_valid;
            memcpy(&hist_fm[(size_t) n_valid * NBmode], &tmp_in[(size_t) first_nz * NBmode],
                   sizeof(float) * (size_t) n_add * NBmode);
            n_valid         += n_add;
            n_added          = n_add;
            total_in_frames += n_add;
            o_n_samples      = n_valid;
            o_total_frames   = total_in_frames;
            if (hist_fx != NULL)
            {
                uint32_t c_start = (old_valid > fx_t0) ? old_valid : fx_t0;
                if (n_valid > c_start)
                {
                    eofpf_dm_kern_convolve(&dm_kern, hist_fm, n_valid, NBmode, c_start, n_valid,
                                           p_pflatency, hist_fx);
                }
            }
        }

        float    lat_fr    = (p_pflatency >= 0.05f && p_pflatency <= 24.0f) ? p_pflatency : 2.4f;
        uint32_t lat_i     = (uint32_t) lat_fr;
        double   lat_a     = (double) lat_fr - (double) lat_i;
        uint32_t eff_modes = (p_nbmodemax < NBmode) ? p_nbmodemax : NBmode;
        if (use_gram && eff_modes > gstate.eff_modes)
        {
            eff_modes = gstate.eff_modes;
        }
        uint32_t upd_per = (p_updateperiod >= 1) ? p_updateperiod : 1;

        /* 1b. Poll live wl_layers SHM for windlayers physics-Gram prior & wind switches. */
        if (img_wl.ID == -1 && p_wl_layers[0] != '\0')
        {
            img_wl = imgid_make_from_name(p_wl_layers);
            resolveIMGID(&img_wl, ERRMODE_NULL, dcimg, dcnimg);
            if (img_wl.ID == -1)
            {
                read_sharedmem_image(img_wl.name, dcimg, dcnimg);
                resolveIMGID(&img_wl, ERRMODE_NULL, dcimg, dcnimg);
            }
        }
        int wind_switched_now = 0;
        if (img_wl.ID != -1 && img_wl.im != NULL)
        {
            uint64_t wl_c = img_wl.md[0].cnt0;
            if (!wl_synced || wl_c != prev_wl_cnt)
            {
                int      switched = 0;
                uint32_t w_nc     = img_wl.md[0].size[0];
                uint32_t w_nr     = (img_wl.md[0].naxis >= 2) ? img_wl.md[0].size[1] : 1u;
                float    lat_use  = (dm_kern.mode > 0) ? dm_kern.centroid : lat_fr;
                if (phys.ready)
                {
                    (void) eofpf_phys_update_layers(&phys, img_wl.im->array.F, w_nc, w_nr, lat_use,
                                                    p_frate_hz, &switched);
                }
                else
                {
                    (void) eofpf_phys_parse_wind_summary(&phys, img_wl.im->array.F, w_nc, w_nr,
                                                         &switched);
                }
                wl_synced   = 1;
                prev_wl_cnt = wl_c;
                if (switched)
                {
                    wind_switched_now = 1;
                    o_wl_switches++;
                    double disc = (double) p_wl_switch_decay;
                    if (disc > 0.0 && disc < 1.0)
                    {
                        if (use_gram)
                        {
                            /* Preserve multi-anchor EOF/REG library across wind switches;
                             * only discount when running single-anchor extended memory. */
                            if (gstate.k_max <= 1u)
                            {
                                eofpf_gram_discount_all(&gstate, disc);
                            }
                        }
                        else if (n_valid > P + lat_i + fx_t0 + 64u)
                        {
                            uint32_t keep = P + lat_i + fx_t0 + 64u;
                            uint32_t drop = n_valid - keep;
                            memmove(hist_fm, &hist_fm[(size_t) drop * NBmode],
                                    sizeof(float) * (size_t) keep * NBmode);
                            if (hist_fx != NULL)
                            {
                                memmove(hist_fx, &hist_fx[(size_t) drop * NBmode],
                                        sizeof(float) * (size_t) keep * NBmode);
                            }
                            n_valid     = keep;
                            o_n_samples = n_valid;
                        }
                    }
                }
            }
        }
        o_phys_active = (phys.has_layers && p_n_prior > 0.0f) ? 1u : 0u;

        double act_shift_fac = 0.0;
        if (p_regime_act_scale != 0)
        {
            double tau_s = ((double) lat_i + lat_a) / fmax((double) p_frate_hz, 1.0);
            double d_act = (phys.dx > 1.0e-4)
                               ? phys.dx
                               : ((p_dm_dx > 1.0e-4f)
                                      ? (double) p_dm_dx
                                      : ((double) p_pup_diam /
                                         fmax(sqrt(4.0 * (double) eff_modes / 3.14159265), 8.0)));
            act_shift_fac = tau_s / fmax(d_act, 1.0e-4);
        }
        double desc_now[EOFPF_REG_DIM];
        compute_chunk_descriptor(hist_fm, NBmode, eff_modes, n_valid, n_added, &phys, &img_reg,
                                 act_shift_fac, desc_now);
        uint8_t cur_desc_mode = (img_reg.ID != -1 && img_reg.im != NULL)
                                    ? 2u
                                    : ((phys.has_layers || phys.has_wind_summary) ? 1u : 0u);

        uint32_t diag_req = (p_diagminsamples >= P_diag + lat_i + fx_t0 + 16u)
                                ? p_diagminsamples
                                : (P_diag + lat_i + fx_t0 + 16u);
        uint32_t eof_req  = (p_minsamples >= P + lat_i + fx_t0 + 64u)
                                ? p_minsamples
                                : (P + lat_i + fx_t0 + 64u);

        const float *hist_x = (dm_kern.mode > 0) ? hist_fx : hist_fm;
        int          use_fx = (dm_kern.mode > 0) ? 1 : 0;

        // Strictly out-of-sample evaluation of the EXISTING published filter on newly arrived
        // frames (runs on every fresh slice before any refit or updateperiod skip).
        uint32_t oos_t_start = 0;
        uint32_t oos_t_end   = 0;
        uint32_t oos_P_need  = P;
        int      oos_valid   = 0;
        if (o_n_updates > 0 && n_added > 1 && n_valid > P_diag + lat_i + fx_t0 + 1u)
        {
            uint32_t new_start = n_valid - n_added;
            uint32_t P_need    = (o_eof_active == 1 || diag_tail > 0) ? P_diag : P;
            uint32_t t_start   = 0;
            uint32_t t_end     = 0;
            if (use_fx)
            {
                t_start = (new_start > fx_t0) ? new_start : fx_t0;
                if (t_start < P_need - 1u + fx_t0)
                {
                    t_start = P_need - 1u + fx_t0;
                }
                t_end = n_valid;
            }
            else
            {
                t_start = (new_start > lat_i) ? (new_start - lat_i) : 0u;
                if (t_start < P_need - 1u)
                {
                    t_start = P_need - 1u;
                }
                t_end = n_valid - lat_i - 1u;
            }
            oos_t_start = t_start;
            oos_t_end   = t_end;
            oos_P_need  = P_need;
            uint32_t n_oos = (t_end > t_start) ? (t_end - t_start) : 0u;
            if (n_oos >= 8u && use_fx)
            {
                /* Exact delivered OOS evaluation under Pass-2 dm_kernel:
                 *   u_pred[t]  = W * [phi[t], ..., phi[t-P+1]]
                 *   y_deliv[t] = (H_eff * u_pred)[t]
                 *   err[t]     = phi[t] - y_deliv[t]  vs  ZOH err = phi[t] - (H_eff * phi)[t] */
                uint32_t u_t0 = (t_start >= fx_t0) ? (t_start - fx_t0) : 0u;
                if (u_t0 < P_need - 1u)
                {
                    u_t0 = P_need - 1u;
                }
                uint32_t n_u = (t_end > u_t0) ? (t_end - u_t0) : 0u;
                uint32_t max_u = max_slice_frames + EOFPF_MAX_DM_TAPS + 4u;
                if (n_u > max_u)
                {
                    u_t0 += (n_u - max_u);
                    n_u   = max_u;
                }
                if (n_u > fx_t0 + 8u)
                {
                    const float *cur_pf  = imgoutPF.im->array.F;
                    uint32_t     pb_len  = P * B;
                    uint32_t     nblocks = (eff_modes + B - 1u) / B;
                    memset(u_oos_buf, 0, sizeof(float) * (size_t) n_u * NBmode);
                    for (uint32_t blk = 0; blk < nblocks; blk++)
                    {
                        uint32_t s0 = blk * B;
                        uint32_t b  = (s0 + B <= eff_modes) ? B : (eff_modes - s0);
                        uint32_t D  = P * b;
                        for (uint32_t r = 0; r < n_u; r++)
                        {
                            uint32_t tk   = u_t0 + r;
                            double  *xrow = &X_blk[(size_t) r * D];
                            for (uint32_t k = 0; k < P; k++)
                            {
                                const float *hk = &hist_fm[(size_t) (tk - k) * NBmode + s0];
                                double      *xd = &xrow[(size_t) k * b];
                                for (uint32_t i = 0; i < b; i++)
                                {
                                    xd[i] = (double) hk[i];
                                }
                            }
                        }
                        for (uint32_t j = 0; j < b; j++)
                        {
                            const float *row_pf = &cur_pf[(size_t) (s0 + j) * stride];
                            for (uint32_t k = 0; k < P; k++)
                            {
                                const float *lag_pf = &row_pf[(size_t) k * B];
                                for (uint32_t i = 0; i < b; i++)
                                {
                                    W_blk[(size_t) (k * b + i) * b + j] = (double) lag_pf[i];
                                }
                            }
                        }
                        cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, (int) n_u, (int) b,
                                    (int) D, 1.0, X_blk, (int) D, W_blk, (int) b, 0.0, Y_blk,
                                    (int) b);
                        for (uint32_t r = 0; r < n_u; r++)
                        {
                            uint32_t tk = u_t0 + r;
                            for (uint32_t j = 0; j < b; j++)
                            {
                                double up = Y_blk[(size_t) r * b + j];
                                if (diag_tail > 0u)
                                {
                                    const float *tail =
                                        &cur_pf[(size_t) (s0 + j) * stride + pb_len];
                                    for (uint32_t kt = 0; kt < diag_tail; kt++)
                                    {
                                        up += (double) tail[kt] *
                                              (double) hist_fm[(size_t) (tk - (P + kt)) * NBmode +
                                                               (s0 + j)];
                                    }
                                }
                                u_oos_buf[(size_t) r * NBmode + (s0 + j)] = (float) up;
                            }
                        }
                    }
                    eofpf_dm_kern_convolve(&dm_kern, u_oos_buf, n_u, NBmode, fx_t0, n_u, lat_fr,
                                           y_oos_buf);
                    uint32_t ev_n     = n_u - fx_t0;
                    double   oos_zoh2 = 0.0;
                    double   oos_prd2 = 0.0;
                    for (uint32_t r = fx_t0; r < n_u; r++)
                    {
                        uint32_t     tk  = u_t0 + r;
                        const float *phi = &hist_fm[(size_t) tk * NBmode];
                        const float *zoh = &hist_fx[(size_t) tk * NBmode];
                        const float *del = &y_oos_buf[(size_t) r * NBmode];
                        for (uint32_t m = 0; m < eff_modes; m++)
                        {
                            double dz  = (double) phi[m] - (double) zoh[m];
                            double err = (double) phi[m] - (double) del[m];
                            oos_zoh2  += dz * dz;
                            oos_prd2  += err * err;
                        }
                    }
                    double inv_ev   = 1.0 / (double) ev_n;
                    double vz       = oos_zoh2 * inv_ev;
                    double vp       = oos_prd2 * inv_ev;
                    o_rms_zoh_oos   = (float) sqrt(vz);
                    o_rms_pred_oos  = (float) sqrt(vp);
                    o_var_red_oos   = (vz > 1.0e-24) ? (float) ((1.0 - vp / vz) * 100.0) : 0.0f;
                    o_overfit_ratio = (o_rms_pred > 1.0e-12f) ? (o_rms_pred_oos / o_rms_pred)
                                                              : 1.0f;
                    oos_valid       = 1;
                }
            }
            else if (n_oos >= 8u)
            {
                const float *cur_pf   = imgoutPF.im->array.F;
                uint32_t     pb_len   = P * B;
                double       oos_zoh2 = 0.0;
                double       oos_prd2 = 0.0;
                uint32_t     d_ceil   = (uint32_t) ceil((double) lat_fr - 1.0e-4);
                if (d_ceil < 1)
                {
                    d_ceil = 1;
                }
                double b0_rho_num = 0.0;
                double b0_rho_den = 0.0;

                if (o_eof_active == 2)
                {
                    uint32_t nblocks = (eff_modes + B - 1) / B;
                    for (uint32_t blk = 0; blk < nblocks; blk++)
                    {
                        uint32_t s0 = blk * B;
                        uint32_t b  = (s0 + B <= eff_modes) ? B : (eff_modes - s0);
                        uint32_t D  = P * b;

                        // Assemble X_blk [n_oos x D] and unpack published W_blk [D x b]
#pragma omp parallel for schedule(static)
                        for (uint32_t r = 0; r < n_oos; r++)
                        {
                            uint32_t tk   = t_start + r;
                            double  *xrow = &X_blk[(size_t) r * D];
                            for (uint32_t k = 0; k < P; k++)
                            {
                                const float *hk = &hist_fm[(size_t) (tk - k) * NBmode + s0];
                                double      *xd = &xrow[(size_t) k * b];
                                for (uint32_t i = 0; i < b; i++)
                                {
                                    xd[i] = (double) hk[i];
                                }
                            }
                        }
                        for (uint32_t j = 0; j < b; j++)
                        {
                            const float *row_pf = &cur_pf[(size_t) (s0 + j) * stride];
                            for (uint32_t k = 0; k < P; k++)
                            {
                                const float *lag_pf = &row_pf[(size_t) k * B];
                                for (uint32_t i = 0; i < b; i++)
                                {
                                    W_blk[(size_t) (k * b + i) * b + j] = (double) lag_pf[i];
                                }
                            }
                        }
                        cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, (int) n_oos,
                                    (int) b, (int) D, 1.0, X_blk, (int) D, W_blk, (int) b, 0.0,
                                    Y_blk, (int) b);

                        double blk_zoh = 0.0;
                        double blk_prd = 0.0;
#pragma omp parallel for schedule(static) reduction(+ : blk_zoh, blk_prd)
                        for (uint32_t r = 0; r < n_oos; r++)
                        {
                            uint32_t     tk  = t_start + r;
                            const float *h0  = &hist_fm[(size_t) tk * NBmode + s0];
                            const float *hf0 = &hist_fm[(size_t) (tk + lat_i) * NBmode + s0];
                            const float *hf1 = &hist_fm[(size_t) (tk + lat_i + 1) * NBmode + s0];
                            double      *pr  = &Y_blk[(size_t) r * b];
                            for (uint32_t j = 0; j < b; j++)
                            {
                                double pred = pr[j];
                                if (diag_tail > 0)
                                {
                                    const float *tail =
                                        &cur_pf[(size_t) (s0 + j) * stride + pb_len];
                                    for (uint32_t kt = 0; kt < diag_tail; kt++)
                                    {
                                        pred += (double) tail[kt] *
                                                (double) hist_fm[(size_t) (tk - (P + kt)) * NBmode +
                                                                 (s0 + j)];
                                    }
                                }
                                double yv  = (1.0 - lat_a) * (double) hf0[j] +
                                             lat_a * (double) hf1[j];
                                double dz  = yv - (double) h0[j];
                                double err = yv - pred;
                                pr[j]      = err;
                                blk_zoh   += dz * dz;
                                blk_prd   += err * err;
                            }
                        }
                        oos_zoh2 += blk_zoh;
                        oos_prd2 += blk_prd;

                        if (blk == 0 && n_oos > d_ceil + 4)
                        {
                            for (uint32_t j = 0; j < b; j++)
                            {
                                double mu = 0.0;
                                for (uint32_t r = 0; r < n_oos; r++)
                                {
                                    mu += Y_blk[(size_t) r * b + j];
                                }
                                mu /= (double) n_oos;
                                double v0 = 0.0;
                                double vd = 0.0;
                                for (uint32_t r = 0; r < n_oos; r++)
                                {
                                    double er = Y_blk[(size_t) r * b + j] - mu;
                                    v0       += er * er;
                                    if (r >= d_ceil)
                                    {
                                        double ep = Y_blk[(size_t) (r - d_ceil) * b + j] - mu;
                                        vd       += er * ep;
                                    }
                                }
                                b0_rho_num += vd;
                                b0_rho_den += v0;
                            }
                        }
                    }
                }
                else
                {
                    uint32_t b0_lim = (B < eff_modes) ? B : eff_modes;
#pragma omp parallel for schedule(static) reduction(+ : oos_zoh2, oos_prd2, b0_rho_num, b0_rho_den)
                    for (uint32_t m = 0; m < eff_modes; m++)
                    {
                        uint32_t     local_m = m % B;
                        const float *row_pf  = &cur_pf[(size_t) m * stride];
                        double       w_loc[EOFPF_MAX_ORDER];
                        for (uint32_t k = 0; k < P; k++)
                        {
                            w_loc[k] = (double) row_pf[(size_t) k * B + local_m];
                        }
                        for (uint32_t k = P; k < P_diag; k++)
                        {
                            w_loc[k] = (double) row_pf[pb_len + (k - P)];
                        }

                        double mu = 0.0;
                        double e_prev[32];
                        uint32_t ring_sz = (d_ceil < 32) ? 32 : 0;
                        double   v0      = 0.0;
                        double   vd      = 0.0;
                        for (uint32_t r = 0; r < n_oos; r++)
                        {
                            uint32_t tk = t_start + r;
                            double y0 = (double) hist_fm[(size_t) (tk + lat_i) * NBmode + m];
                            double y1 = (double) hist_fm[(size_t) (tk + lat_i + 1) * NBmode + m];
                            double yv = (1.0 - lat_a) * y0 + lat_a * y1;
                            double h0   = (double) hist_fm[(size_t) tk * NBmode + m];
                            double pred = 0.0;
                            for (uint32_t k = 0; k < P_diag; k++)
                            {
                                pred += w_loc[k] * (double) hist_fm[(size_t) (tk - k) * NBmode + m];
                            }
                            double dz  = yv - h0;
                            double err = yv - pred;
                            oos_zoh2  += dz * dz;
                            oos_prd2  += err * err;
                            if (m < b0_lim && ring_sz > 0)
                            {
                                mu                       += err;
                                v0                       += err * err;
                                e_prev[r & 31u]           = err;
                                if (r >= d_ceil)
                                {
                                    vd += err * e_prev[(r - d_ceil) & 31u];
                                }
                            }
                        }
                        if (m < b0_lim && ring_sz > 0 && n_oos > d_ceil + 4)
                        {
                            double mean_e = mu / (double) n_oos;
                            double c0     = v0 - (double) n_oos * mean_e * mean_e;
                            double cd     = vd - (double) (n_oos - d_ceil) * mean_e * mean_e;
                            if (c0 > 0.0)
                            {
                                b0_rho_num += cd;
                                b0_rho_den += c0;
                            }
                        }
                    }
                }

                double inv_noos  = 1.0 / (double) n_oos;
                double v_zoh_oos = oos_zoh2 * inv_noos;
                double v_prd_oos = oos_prd2 * inv_noos;
                o_rms_zoh_oos    = (float) sqrt(v_zoh_oos);
                o_rms_pred_oos   = (float) sqrt(v_prd_oos);
                o_var_red_oos    = (v_zoh_oos > 1.0e-24)
                                       ? (float) ((1.0 - v_prd_oos / v_zoh_oos) * 100.0)
                                       : 0.0f;
                o_overfit_ratio  = (o_rms_pred > 1.0e-12f) ? (o_rms_pred_oos / o_rms_pred) : 1.0f;
                o_oos_rho_d_b0   = (b0_rho_den > 1.0e-24) ? (float) (b0_rho_num / b0_rho_den)
                                                          : 0.0f;
                oos_valid        = 1;
            }
        }

        /* 2. Incremental extended-memory / regime-weighted chunk-Gram accumulation. */
        if (use_gram && n_added > 0u)
        {
            uint32_t new_start = n_valid - n_added;
            uint32_t c_t0      = use_fx ? (fx_t0 + P - 1u) : (P - 1u);
            uint32_t c_t1      = use_fx ? n_valid : ((n_valid > lat_i + 1u) ? (n_valid - lat_i - 1u)
                                                                            : 0u);
            uint32_t inc_t0 = new_start;
            if (!use_fx)
            {
                inc_t0 = (new_start > lat_i + 1u) ? (new_start - lat_i - 1u) : 0u;
            }
            if (inc_t0 < c_t0)
            {
                inc_t0 = c_t0;
            }
            uint32_t n_chunk = (c_t1 > inc_t0) ? (c_t1 - inc_t0) : 0u;
            if (n_chunk >= 4u)
            {
                uint32_t anc = eofpf_gram_select_anchor_mode(&gstate, desc_now,
                                                             (double) p_regime_rlim, cur_desc_mode);
                double   dec = (p_gram_halflife > 1.0f)
                                   ? pow(0.5, (double) n_chunk / (double) p_gram_halflife)
                                   : 1.0;
                if (gstate.k_used > 1u && dec < 0.999999)
                {
                    eofpf_gram_discount_all(&gstate, dec);
                }
                double   anc_dec     = (gstate.k_used > 1u) ? 1.0 : dec;
                double   ch_y2       = 0.0;
                double   ch_zoh2     = 0.0;
                double   ch_sub_y2   = 0.0;
                double   ch_sub_zoh2 = 0.0;
                uint32_t nblocks     = (eff_modes + B - 1u) / B;

                for (uint32_t blk = 0; blk < nblocks; blk++)
                {
                    uint32_t s0   = blk * B;
                    uint32_t b    = (s0 + B <= eff_modes) ? B : (eff_modes - s0);
                    uint32_t D    = P * b;
                    double   by2  = 0.0;
                    double   bz2  = 0.0;
#pragma omp parallel for schedule(static) reduction(+ : by2, bz2)
                    for (uint32_t r = 0; r < n_chunk; r++)
                    {
                        uint32_t     tk   = inc_t0 + r;
                        const float *h0   = &hist_x[(size_t) tk * NBmode + s0];
                        double      *yrow = &Y_blk[(size_t) r * b];
                        if (use_fx)
                        {
                            const float *hy = &hist_fm[(size_t) tk * NBmode + s0];
                            for (uint32_t j = 0; j < b; j++)
                            {
                                double yv = (double) hy[j];
                                double dz = yv - (double) h0[j];
                                yrow[j]   = yv;
                                by2      += yv * yv;
                                bz2      += dz * dz;
                            }
                        }
                        else
                        {
                            const float *hf0 = &hist_fm[(size_t) (tk + lat_i) * NBmode + s0];
                            const float *hf1 = &hist_fm[(size_t) (tk + lat_i + 1u) * NBmode + s0];
                            for (uint32_t j = 0; j < b; j++)
                            {
                                double yv = (1.0 - lat_a) * (double) hf0[j] +
                                            lat_a * (double) hf1[j];
                                double dz = yv - (double) h0[j];
                                yrow[j]   = yv;
                                by2      += yv * yv;
                                bz2      += dz * dz;
                            }
                        }
                        double *xrow = &X_blk[(size_t) r * D];
                        for (uint32_t k = 0; k < P; k++)
                        {
                            const float *hk = &hist_x[(size_t) (tk - k) * NBmode + s0];
                            double      *xd = &xrow[(size_t) k * b];
                            for (uint32_t j = 0; j < b; j++)
                            {
                                xd[j] = (double) hk[j];
                            }
                        }
                    }
                    if (blk == 0u)
                    {
                        uint32_t b_sub = (b < 16u) ? b : 16u;
                        uint32_t m_off = (b >= 32u) ? 16u : 0u;
                        double   sy2 = 0.0, sz2 = 0.0;
                        for (uint32_t r = 0; r < n_chunk; r++)
                        {
                            const double *yr = &Y_blk[(size_t) r * b + m_off];
                            const double *xr = &X_blk[(size_t) r * D + m_off];
                            for (uint32_t j = 0; j < b_sub; j++)
                            {
                                double yv = yr[j];
                                double dz = yv - xr[j];
                                sy2      += yv * yv;
                                sz2      += dz * dz;
                            }
                        }
                        ch_sub_y2   = sy2;
                        ch_sub_zoh2 = sz2;
                        if (p_regime_bw_adapt != 0 && gstate.k_used >= 2u)
                        {
                            (void) eofpf_gram_score_bw_ladder(&gstate, desc_now,
                                                              (double) p_regime_kappa,
                                                              (double) p_regime_bw,
                                                              (double) p_reglambda, X_blk, Y_blk,
                                                              n_chunk, &reg_bw_lad);
                        }
                    }
                    ch_y2   += by2;
                    ch_zoh2 += bz2;

                    cblas_dsyrk(CblasRowMajor, CblasLower, CblasTrans, (int) D, (int) n_chunk, 1.0,
                                X_blk, (int) D, 0.0, G_blk, (int) D);
                    for (uint32_t i = 0; i < D; i++)
                    {
                        for (uint32_t j = 0; j < i; j++)
                        {
                            G_blk[(size_t) j * D + i] = G_blk[(size_t) i * D + j];
                        }
                    }
                    cblas_dgemm(CblasRowMajor, CblasTrans, CblasNoTrans, (int) D, (int) b,
                                (int) n_chunk, 1.0, X_blk, (int) D, Y_blk, (int) b, 0.0, R_blk,
                                (int) b);
                    eofpf_gram_accum_block(&gstate, anc, blk, G_blk, R_blk, anc_dec);
                }

                gstate.w_eff[anc]        = anc_dec * gstate.w_eff[anc] + (double) n_chunk;
                gstate.y2_sum[anc]       = anc_dec * gstate.y2_sum[anc] + ch_y2;
                gstate.zoh2_sum[anc]     = anc_dec * gstate.zoh2_sum[anc] + ch_zoh2;
                gstate.sub_y2_sum[anc]   = anc_dec * gstate.sub_y2_sum[anc] + ch_sub_y2;
                gstate.sub_zoh2_sum[anc] = anc_dec * gstate.sub_zoh2_sum[anc] + ch_sub_zoh2;
                gstate.cum_frames[anc]  += n_chunk;
                gstate.n_assigns[anc]++;
                if (gstate.n_assigns[anc] == 1u)
                {
                    gstate.first_frame[anc] = total_in_frames;
                }
                total_g_rows += n_chunk;

                int32_t pre_merge_k = (int32_t) gstate.cur_k;
                if (gstate.k_used >= 2u)
                {
                    double min_w_xf = 1024.0;
                    eofpf_gram_compute_xfer(&gstate, (double) p_reglambda, min_w_xf,
                                            (double) p_regime_merge_tau);
                    if (p_regime_metric_adapt != 0 && gstate.k_used >= 4u)
                    {
                        (void) eofpf_gram_update_metric(&gstate, 1, 0.30);
                    }
                    if (p_regime_merge != 0)
                    {
                        if (eofpf_gram_try_merge(&gstate, (double) p_reglambda,
                                                 (double) p_regime_merge_thresh,
                                                 (double) p_regime_merge_tau) > 0)
                        {
                            eofpf_gram_compute_xfer(&gstate, (double) p_reglambda, min_w_xf,
                                                    (double) p_regime_merge_tau);
                        }
                    }
                }
                else
                {
                    gstate.last_xfer.K                = gstate.k_used;
                    gstate.last_xfer.best_merge_ratio = 1.0e30;
                    gstate.last_xfer.intrinsic_k_5pct = gstate.k_used;
                }

                if (imgxfer.ID != -1 && imgxfer.im != NULL)
                {
                    imgxfer.md[0].write = 1;
                    float *xf           = imgxfer.im->array.F;
                    memset(xf, 0, sizeof(float) * (size_t) EOFPF_REG_MAX_K * EOFPF_REG_MAX_K);
                    uint32_t kx = (gstate.last_xfer.K <= EOFPF_REG_MAX_K) ? gstate.last_xfer.K
                                                                          : EOFPF_REG_MAX_K;
                    for (uint32_t i = 0; i < kx; i++)
                    {
                        for (uint32_t j = 0; j < kx; j++)
                        {
                            xf[(size_t) i * EOFPF_REG_MAX_K + j] =
                                (float) gstate.last_xfer.xfer_asym[(size_t) i * kx + j];
                        }
                    }
                    processinfo_update_output_stream(processinfo, imgxfer.im, NULL);
                }

                o_regime_k       = gstate.k_used;
                o_regime_cur_k   = (int32_t) gstate.cur_k;
                o_regime_merges  = gstate.n_merges;
                o_regime_eff_bw  = (float) ((double) p_regime_bw *
                                            (p_regime_bw_adapt ? reg_bw_lad.eff_bw_mult : 1.0));
                o_regime_best_mr = (gstate.last_xfer.best_merge_ratio < 1.0e12)
                                       ? (float) gstate.last_xfer.best_merge_ratio
                                       : -1.0f;
                o_regime_k5      = gstate.last_xfer.intrinsic_k_5pct;
                if (wind_switched_now || prev_reg_k != pre_merge_k)
                {
                    frames_in_reg = n_chunk;
                }
                else
                {
                    frames_in_reg += n_chunk;
                }
                prev_reg_k = o_regime_cur_k;
            }
        }

        /* 2b. Publish live EOF/MEM + EOF/REG anchor table & append chunk-resolution history row. */
        int32_t cur_hist_row = -1;
        if (n_added > 0u)
        {
            double wk_now[EOFPF_REG_MAX_K];
            double sh_now[EOFPF_REG_MAX_K];
            double w_emp_now = (double) n_valid;
            double w_tot_now = (double) n_valid;
            double bw_active = (double) p_regime_bw *
                               (p_regime_bw_adapt ? reg_bw_lad.eff_bw_mult : 1.0);
            if (use_gram)
            {
                eofpf_gram_compute_weights(&gstate, desc_now, (double) p_regime_kappa,
                                           bw_active, wk_now, sh_now, &w_emp_now,
                                           &w_tot_now);
            }
            else
            {
                memset(wk_now, 0, sizeof(wk_now));
                memset(sh_now, 0, sizeof(sh_now));
            }
            float desc_mode = (img_reg.ID != -1 && img_reg.im != NULL)
                                  ? 2.0f
                                  : ((phys.has_layers || phys.has_wind_summary) ? 1.0f : 0.0f);
            float w_pri_now = o_phys_active ? p_n_prior : 0.0f;

            if (imgregtbl.ID != -1 && imgregtbl.im != NULL)
            {
                imgregtbl.md[0].write = 1;
                float *tbl            = imgregtbl.im->array.F;
                memset(tbl, 0, sizeof(float) * (size_t) EOFPF_REGTBL_COLS * EOFPF_REG_MAX_K);
                if (use_gram)
                {
                    for (uint32_t k = 0; k < gstate.k_used && k < EOFPF_REG_MAX_K; k++)
                    {
                        float *row = &tbl[(size_t) k * EOFPF_REGTBL_COLS];
                        double we  = gstate.w_eff[k];
                        row[0]     = 1.0f;
                        row[1]     = (float) gstate.desc[k][0];
                        row[2]     = (float) gstate.desc[k][1];
                        row[3]     = (float) gstate.desc[k][2];
                        row[4]     = (float) gstate.desc[k][3];
                        row[5]     = (float) we;
                        row[6]     = (float) gstate.cum_frames[k];
                        row[7]     = (float) wk_now[k];
                        row[8]     = (float) sh_now[k];
                        row[9]     = (we > 1.0e-9 && gstate.y2_sum[k] > 0.0)
                                         ? (float) sqrt(gstate.y2_sum[k] / we)
                                         : 0.0f;
                        row[10]    = (we > 1.0e-9 && gstate.zoh2_sum[k] > 0.0)
                                         ? (float) sqrt(gstate.zoh2_sum[k] / we)
                                         : 0.0f;
                        row[11]    = (float) gstate.n_assigns[k];
                        row[12]    = (float) gstate.first_frame[k];
                    }
                }
                imgregtbl.md[0].cnt0++;
                imgregtbl.md[0].write = 0;
            }

            if (imgreghist.ID != -1 && imgreghist.im != NULL)
            {
                imgreghist.md[0].write = 1;
                float *hbuf            = imgreghist.im->array.F;
                if (reghist_cnt >= EOFPF_REGHIST_MAX)
                {
                    memmove(hbuf, &hbuf[EOFPF_REGHIST_COLS],
                            sizeof(float) * (size_t) (EOFPF_REGHIST_MAX - 1u) * EOFPF_REGHIST_COLS);
                    cur_hist_row = (int32_t) (EOFPF_REGHIST_MAX - 1u);
                }
                else
                {
                    cur_hist_row = (int32_t) reghist_cnt;
                    reghist_cnt++;
                }
                float *hrow = &hbuf[(size_t) cur_hist_row * EOFPF_REGHIST_COLS];
                memset(hrow, 0, sizeof(float) * EOFPF_REGHIST_COLS);
                hrow[0]  = (float) total_in_frames;
                hrow[1]  = (float) o_eof_active;
                hrow[2]  = (float) (use_gram ? gstate.k_used : 0u);
                hrow[3]  = (float) (use_gram ? (int32_t) gstate.cur_k : -1);
                hrow[4]  = (float) desc_now[0];
                hrow[5]  = (float) desc_now[1];
                hrow[6]  = (float) desc_now[2];
                hrow[7]  = (float) desc_now[3];
                hrow[8]  = desc_mode;
                hrow[9]  = (float) w_emp_now;
                hrow[10] = w_pri_now;
                hrow[11] = (float) w_tot_now;
                hrow[12] = o_var_red_pct;
                hrow[13] = o_var_red_oos;
                hrow[14] = o_overfit_ratio;
                hrow[15] = (float) o_wl_switches;
                if (use_gram)
                {
                    for (uint32_t k = 0; k < gstate.k_used && k < EOFPF_REG_MAX_K; k++)
                    {
                        hrow[16u + k] = (float) sh_now[k];
                        hrow[32u + k] = (float) gstate.w_eff[k];
                    }
                }
                imgreghist.md[0].cnt0  = reghist_cnt;
                imgreghist.md[0].write = 0;
                o_reghist_rows         = reghist_cnt;
            }
        }

        uint32_t n_diff_eff    = (!use_diff_basis && p_diff_nmode > 0u && P_diff_cfg >= 2u)
                                     ? ((p_diff_nmode < eff_modes) ? p_diff_nmode : eff_modes)
                                     : 0u;
        uint32_t P_eof_need    = ((n_diff_eff > 0u || use_diff_basis) && P_diff_cfg > P)
                                     ? P_diff_cfg
                                     : P;
        uint64_t avail_samples = use_gram ? total_g_rows : (uint64_t) n_valid;
        uint32_t phys_min_req  = P_eof_need + lat_i + fx_t0 + 64u;
        uint32_t eof_need      = o_phys_active ? phys_min_req : eof_req;
        int      do_eof        = (avail_samples >= (uint64_t) eof_need) &&
                                 (n_valid > P_eof_need + lat_i + fx_t0 + 16u) && (B > 1u);
        int      do_diag       = (!do_eof) && (n_valid >= diag_req) &&
                                 (n_valid > P_diag + lat_i + fx_t0 + 4u);

        if (do_eof)
        {
            uint32_t eff_upd = (o_n_eof_updates < 3 && upd_per > 2) ? 2 : upd_per;
            bufs_since_ef++;
            if (!wind_switched_now && o_n_eof_updates > 0 && bufs_since_ef < eff_upd)
            {
                continue;
            }
            bufs_since_ef = 0;

            uint32_t t0_idx = use_fx ? (fx_t0 + P - 1u) : (P - 1u);
            uint32_t t1_idx = use_fx ? n_valid : (n_valid - lat_i - 1u);
            uint32_t nrows  = (t1_idx > t0_idx) ? (t1_idx - t0_idx) : 0u;
            if (!use_gram && nrows < 32u)
            {
                continue;
            }

            double reg_init  = (p_reglambda > 1.0e-9f) ? (double) p_reglambda : 1.0e-4;
            double max_norm2 = (p_maxnorm2 > 0.1f) ? (double) p_maxnorm2 : 2.0;
            double max_dc    = (p_maxdcgain > 0.1f && p_maxdcgain <= 0.99995f)
                                   ? (double) p_maxdcgain
                                   : 0.995;

            double sum_var_ol   = 0.0;
            double sum_var_zoh  = 0.0;
            double sum_var_pred = 0.0;
            double sum_var_vel  = 0.0;
            double sum_e_tot    = 0.0;
            double sum_e_off    = 0.0;
            double w_eff_b0     = (double) nrows;
            int    mr_on        = (p_mr_enable == 1);
            double vel_rmult    = (p_mr_vel_reg_mult > 0.25f) ? (double) p_mr_vel_reg_mult : 3.5;
            double vel_n2cap    = (p_mr_vel_maxnorm2 > 0.05f) ? (double) p_mr_vel_maxnorm2 : 1.0;
            uint32_t t1_vel     = use_fx ? ((n_valid > 2u) ? (n_valid - 2u) : 0u)
                                         : ((n_valid > lat_i + 2u) ? (n_valid - lat_i - 2u) : 0u);
            uint32_t nrows_vel  = (t1_vel > t0_idx) ? (t1_vel - t0_idx) : 0u;

            memset(w_stage, 0, sizeof(float) * (size_t) NBmode * stride);
            if (mr_on)
            {
                memset(w_vel_stage, 0, sizeof(float) * (size_t) NBmode * stride);
            }

            uint32_t nblocks = (eff_modes + B - 1u) / B;
            for (uint32_t blk = 0; blk < nblocks; blk++)
            {
                uint32_t s0 = blk * B;
                uint32_t b  = (s0 + B <= eff_modes) ? B : (eff_modes - s0);
                uint32_t D  = P * b;

                // Skip redundant position-space block Cholesky when solve_diff_loworder()
                // will completely overwrite this block and multi-rate velocity is not needed.
                if (s0 + b <= n_diff_eff && !mr_on)
                {
                    if (blk == 0u)
                    {
                        o_last_lam = (p_diff_reg > 1.0e-8f) ? p_diff_reg : 0.05f;
                    }
                    continue;
                }

                // Unpriored high-order blocks stay on safe diagonal AR until empirical
                // sample count reaches eof_req, preventing underdetermined N < D overfitting.
                if (o_phys_active && blk >= phys.nblocks && avail_samples < (uint64_t) eof_req)
                {
                    double dv_ol   = 0.0;
                    double dv_zoh  = 0.0;
                    double dv_pred = 0.0;
                    solve_diag_bootstrap(hist_x, hist_fm, use_fx, fx_t0, NBmode, s0, s0 + b,
                                         n_valid, P, P_diag, B, stride, lat_i, lat_a,
                                         use_diff_basis, w_stage, mr_on ? w_vel_stage : NULL,
                                         &dv_ol, &dv_zoh, &dv_pred);
                    if (!use_gram)
                    {
                        sum_var_ol  += dv_ol;
                        sum_var_zoh += dv_zoh;
                    }
                    sum_var_pred += dv_pred;
                    continue;
                }

                double b_y2   = 0.0;
                double b_zoh2 = 0.0;
                double b_sum_y[EOFPF_MAX_BLOCK];
                memset(b_sum_y, 0, sizeof(double) * b);
                double w_emp = (double) nrows;

                if (use_gram)
                {
                    double bw_use = (double) p_regime_bw *
                                    (p_regime_bw_adapt ? reg_bw_lad.eff_bw_mult : 1.0);
                    eofpf_gram_blend_block(&gstate, blk, desc_now, (double) p_regime_kappa,
                                           bw_use, G_blk, R_blk, &w_emp);
                    if (blk == 0u)
                    {
                        w_eff_b0 = w_emp;
                        double w_sum_y2 = 0.0;
                        double w_sum_z2 = 0.0;
                        double inv2bw = 0.0;
                        if (bw_use > 1.0e-6)
                        {
                            inv2bw = 0.5 / (bw_use * bw_use);
                        }
                        for (uint32_t k = 0; k < gstate.k_used; k++)
                        {
                            double wk = 1.0;
                            if (gstate.k_used > 1u && inv2bw > 0.0)
                            {
                                double d2 = 0.0;
                                for (int qi = 0; qi < EOFPF_REG_DIM; qi++)
                                {
                                    double sc = (gstate.desc_scale[qi] > 0.0)
                                                    ? gstate.desc_scale[qi]
                                                    : 1.0;
                                    double dq = sc * (desc_now[qi] - gstate.desc[k][qi]);
                                    d2       += dq * dq;
                                }
                                wk = (double) p_regime_kappa +
                                     (1.0 - (double) p_regime_kappa) * exp(-d2 * inv2bw);
                            }
                            w_sum_y2 += wk * gstate.y2_sum[k];
                            w_sum_z2 += wk * gstate.zoh2_sum[k];
                        }
                        if (w_emp > 1.0)
                        {
                            sum_var_ol  = w_sum_y2 / w_emp;
                            sum_var_zoh = w_sum_z2 / w_emp;
                        }
                    }
                    for (uint32_t j = 0; j < b; j++)
                    {
                        b_y2 += G_blk[(size_t) j * D + j];
                    }
                }
                else
                {
                    // Assemble X_blk [nrows x D] and Y_blk [nrows x b] (row-major, parallelized)
#pragma omp parallel for schedule(static) reduction(+ : b_y2, b_zoh2)
                    for (uint32_t r = 0; r < nrows; r++)
                    {
                        uint32_t     tk   = t0_idx + r;
                        const float *h0   = &hist_x[(size_t) tk * NBmode + s0];
                        double      *yrow = &Y_blk[(size_t) r * b];
                        if (use_fx)
                        {
                            const float *hy = &hist_fm[(size_t) tk * NBmode + s0];
                            for (uint32_t j = 0; j < b; j++)
                            {
                                double yv = (double) hy[j];
                                double dz = yv - (double) h0[j];
                                yrow[j]   = yv;
                                b_y2     += yv * yv;
                                b_zoh2   += dz * dz;
                            }
                        }
                        else
                        {
                            const float *hf0 = &hist_fm[(size_t) (tk + lat_i) * NBmode + s0];
                            const float *hf1 = &hist_fm[(size_t) (tk + lat_i + 1u) * NBmode + s0];
                            for (uint32_t j = 0; j < b; j++)
                            {
                                double yv = (1.0 - lat_a) * (double) hf0[j] +
                                            lat_a * (double) hf1[j];
                                double dz = yv - (double) h0[j];
                                yrow[j]   = yv;
                                b_y2     += yv * yv;
                                b_zoh2   += dz * dz;
                            }
                        }
                        double *xrow = &X_blk[(size_t) r * D];
                        for (uint32_t k = 0; k < P; k++)
                        {
                            const float *hk = &hist_x[(size_t) (tk - k) * NBmode + s0];
                            double      *xd = &xrow[(size_t) k * b];
                            for (uint32_t j = 0; j < b; j++)
                            {
                                xd[j] = (double) hk[j];
                            }
                        }
                    }
                    for (uint32_t r = 0; r < nrows; r++)
                    {
                        const double *yrow = &Y_blk[(size_t) r * b];
                        for (uint32_t j = 0; j < b; j++)
                        {
                            b_sum_y[j] += yrow[j];
                        }
                    }

                    // G_blk = X^T X (lower triangle) and R_blk = X^T Y
                    cblas_dsyrk(CblasRowMajor, CblasLower, CblasTrans, (int) D, (int) nrows, 1.0,
                                X_blk, (int) D, 0.0, G_blk, (int) D);
                    cblas_dgemm(CblasRowMajor, CblasTrans, CblasNoTrans, (int) D, (int) b,
                                (int) nrows, 1.0, X_blk, (int) D, Y_blk, (int) b, 0.0, R_blk,
                                (int) b);
                    for (uint32_t i = 0; i < D; i++)
                    {
                        for (uint32_t j = 0; j < i; j++)
                        {
                            G_blk[(size_t) j * D + i] = G_blk[(size_t) i * D + j];
                        }
                    }
                }

                /* Blend windlayers Bayesian physics-Gram prior when active. */
                double prior_y2 = 0.0;
                double w_prior  = 0.0;
                if (o_phys_active && blk < phys.nblocks)
                {
                    if (use_diff_basis && P >= 2u)
                    {
                        /* High-persistence / vibration-rich modes (var(x)/var(dx) >> 100)
                         * suffer 1e-3*var(x) phantom white-noise inflation in eoflin_phys
                         * when transformed into difference space, and carry non-frozen-flow
                         * telescope vibrations. Smoothly taper the wind-only prior via
                         * symmetric PSD congruence g_w[j] = sqrt(1 - sj * emp_ramp) once
                         * empirical data is available (keeping 100% prior on cold start). */
                        memcpy(A_blk, G_blk, sizeof(double) * (size_t) D * D);
                        memcpy(W_blk, R_blk, sizeof(double) * (size_t) D * b);
                        double emp_ramp = (w_emp - 512.0) / 1024.0;
                        if (emp_ramp < 0.0)
                        {
                            emp_ramp = 0.0;
                        }
                        if (emp_ramp > 1.0)
                        {
                            emp_ramp = 1.0;
                        }
                        double g_w[EOFPF_MAX_BLOCK];
                        double sum_gw2 = 0.0;
                        for (uint32_t j = 0; j < b; j++)
                        {
                            double c0  = A_blk[(size_t) j * D + j];
                            double c1  = A_blk[(size_t) (b + j) * D + (b + j)];
                            double c01 = A_blk[(size_t) j * D + (b + j)];
                            double vdx = c0 + c1 - 2.0 * c01;
                            double rat = (vdx > 1.0e-30 && c0 > vdx) ? (c0 / vdx) : 1.0;
                            double sj  = (log10(rat) - 2.0) / 1.5;
                            if (sj < 0.0)
                            {
                                sj = 0.0;
                            }
                            if (sj > 1.0)
                            {
                                sj = 1.0;
                            }
                            double gw2 = 1.0 - sj * emp_ramp;
                            if (gw2 < 0.0)
                            {
                                gw2 = 0.0;
                            }
                            g_w[j]   = sqrt(gw2);
                            sum_gw2 += gw2;
                        }
                        eofpf_phys_blend_block(&phys, blk, G_blk, R_blk, w_emp, (double) p_n_prior,
                                               G_blk, R_blk, &prior_y2);
                        for (uint32_t k1 = 0; k1 < P; k1++)
                        {
                            for (uint32_t i = 0; i < b; i++)
                            {
                                size_t r_idx = (size_t) k1 * b + i;
                                double gwi   = g_w[i];
                                for (uint32_t k2 = 0; k2 < P; k2++)
                                {
                                    for (uint32_t j = 0; j < b; j++)
                                    {
                                        size_t c_idx = (size_t) k2 * b + j;
                                        size_t off   = r_idx * D + c_idx;
                                        G_blk[off]   = A_blk[off] +
                                                       (gwi * g_w[j]) * (G_blk[off] - A_blk[off]);
                                    }
                                }
                                for (uint32_t j = 0; j < b; j++)
                                {
                                    size_t roff = r_idx * b + j;
                                    R_blk[roff] = W_blk[roff] +
                                                  (gwi * g_w[j]) * (R_blk[roff] - W_blk[roff]);
                                }
                            }
                        }
                        double mean_gw2 = sum_gw2 / (double) b;
                        prior_y2        = 0.0;
                        for (uint32_t j = 0; j < b; j++)
                        {
                            double dy2 = G_blk[(size_t) j * D + j] - A_blk[(size_t) j * D + j];
                            if (dy2 > 0.0)
                            {
                                prior_y2 += dy2;
                            }
                        }
                        w_prior = (double) p_n_prior * mean_gw2;
                    }
                    else
                    {
                        eofpf_phys_blend_block(&phys, blk, G_blk, R_blk, w_emp, (double) p_n_prior,
                                               G_blk, R_blk, &prior_y2);
                        w_prior = (double) p_n_prior;
                    }
                    if (blk == 0u)
                    {
                        w_eff_b0 = w_emp + w_prior;
                    }
                }

                // Compute mean diagonal trace of final (possibly blended) G_blk
                double tr = 0.0;
                for (uint32_t i = 0; i < D; i++)
                {
                    tr += G_blk[(size_t) i * D + i];
                }
                tr /= (double) D;

                uint32_t j_start = 0u;
                if (s0 < n_diff_eff)
                {
                    j_start = ((n_diff_eff - s0) < b) ? (n_diff_eff - s0) : b;
                }

                double lam_rel_used = reg_init;
                int    solved       = 0;
                double n2_col[EOFPF_MAX_BLOCK];
                double n2_sorted[EOFPF_MAX_BLOCK];
                double W_tail_blk[EOFPF_MAX_BLOCK * EOFPF_MAX_ORDER];
                if (use_diff_basis && diag_tail > 0u)
                {
                    memset(W_tail_blk, 0, sizeof(double) * (size_t) b * diag_tail);
                }

                double blk_mse_diff = -1.0;
                if (use_diff_basis)
                {
                    uint32_t max_trows =
                        (use_gram && gstate.k_used > 1u) ? frames_in_reg : 8192u;
                    uint32_t tail_eff =
                        (diag_tail > 0u && max_trows >= 2048u) ? diag_tail : 0u;
                    solved = solve_unified_diff_block(
                        G_blk, R_blk, P, b, tail_eff, hist_x, hist_fm, use_fx, fx_t0, NBmode, s0,
                        n_valid, max_trows, lat_i, lat_a, w_emp, w_emp + w_prior, reg_init,
                        max_norm2, max_dc, W_blk, (tail_eff > 0u) ? W_tail_blk : NULL,
                        &lam_rel_used, &blk_mse_diff);
                }
                else if (tr > 1.0e-26)
                {
                    double diag_floor = 1.0e-3 * tr;
                    double lam_rel    = reg_init;
                    double gamma_off  = 1.0;
                    double off_ratio  = (p_spec_off_ratio > 1.0f) ? (double) p_spec_off_ratio : 0.0;
                    if (b > 1u && off_ratio > 1.0)
                    {
                        /* Effective-DOF Ledoit-Wolf cross-mode covariance shrinkage:
                         * uses scale-invariant per-mode mean lag-1 autocorrelation to estimate
                         * independent temporal samples n_indep = w_emp / (1 + 0.25*tau_eff),
                         * shrinking spurious cross-mode couplings under cold starts or slow wind
                         * while preserving full B-mode MIMO coupling under nominal wind. */
                        double g_cold = 1.0;
                        if (w_emp < 6.0 * (double) D)
                        {
                            g_cold = (w_emp - 1.5 * (double) D) / (4.5 * (double) D);
                            if (g_cold < 0.0) g_cold = 0.0;
                        }
                        double g_dof = 1.0;
                        if (P >= 2u)
                        {
                            double   rho1_sum = 0.0;
                            uint32_t rho1_cnt = 0u;
                            for (uint32_t j = 0; j < b; j++)
                            {
                                double c0 = G_blk[(size_t) j * D + j];
                                double c1 = G_blk[(size_t) j * D + (b + j)];
                                if (c0 > 1.0e-30)
                                {
                                    double r = c1 / c0;
                                    if (r < 0.0) r = 0.0;
                                    if (r > 0.999) r = 0.999;
                                    rho1_sum += r;
                                    rho1_cnt++;
                                }
                            }
                            double rho1    = (rho1_cnt > 0u) ? (rho1_sum / (double) rho1_cnt) : 0.0;
                            double tau_eff = (1.0 + rho1) / (1.0 - rho1);
                            double n_indep = w_emp / (1.0 + 0.25 * tau_eff);
                            g_dof          = n_indep / (n_indep + 0.5 * (double) D);
                        }
                        gamma_off = (g_cold < g_dof) ? g_cold : g_dof;
                        if (gamma_off < 0.05)
                        {
                            gamma_off = 0.0;
                        }
                    }
                    for (int attempt = 0; attempt < 16; attempt++)
                    {
                        lapack_int info = 0;
                        if (b > 1u && gamma_off == 0.0)
                        {
                            /* Exact block-diagonal AR(P): solve b independent P x P Choleskys
                             * (~b^2 = 1024x faster than a dense (P*b) x (P*b) factorization). */
                            double Ap[EOFPF_MAX_ORDER * EOFPF_MAX_ORDER];
                            double wp[EOFPF_MAX_ORDER];
                            double zoh_w[EOFPF_MAX_ORDER];
                            if (p_zoh_ridge)
                            {
                                double a_z = (double) p_zoh_decay;
                                if (a_z > 1.0e-4 && a_z < 0.95 && P > 1u)
                                {
                                    double w_sum = 0.0;
                                    double pw    = 1.0;
                                    for (uint32_t k = 0; k < P; k++)
                                    {
                                        w_sum += pw;
                                        pw    *= a_z;
                                    }
                                    pw = 1.0 / w_sum;
                                    for (uint32_t k = 0; k < P; k++)
                                    {
                                        zoh_w[k] = pw;
                                        pw      *= a_z;
                                    }
                                }
                                else
                                {
                                    for (uint32_t k = 0; k < P; k++)
                                    {
                                        zoh_w[k] = (k == 0u) ? 1.0 : 0.0;
                                    }
                                }
                            }
                            memset(W_blk, 0, sizeof(double) * (size_t) D * b);
                            for (uint32_t j = 0; j < b; j++)
                            {
                                for (uint32_t k1 = 0; k1 < P; k1++)
                                {
                                    size_t r1 = (size_t) k1 * b + j;
                                    for (uint32_t k2 = 0; k2 <= k1; k2++)
                                    {
                                        size_t c2       = (size_t) k2 * b + j;
                                        Ap[k1 * P + k2] = G_blk[r1 * D + c2];
                                    }
                                    double gj  = G_blk[r1 * D + r1];
                                    double dj  = (gj > diag_floor) ? gj : diag_floor;
                                    Ap[k1 * P + k1] += lam_rel * dj;
                                    wp[k1]     = R_blk[r1 * b + j] +
                                                 (p_zoh_ridge ? (lam_rel * dj * zoh_w[k1]) : 0.0);
                                }
                                info = LAPACKE_dpotrf(LAPACK_ROW_MAJOR, 'L', (lapack_int) P, Ap,
                                                      (lapack_int) P);
                                if (info != 0)
                                {
                                    break;
                                }
                                info = LAPACKE_dpotrs(LAPACK_ROW_MAJOR, 'L', (lapack_int) P, 1, Ap,
                                                      (lapack_int) P, wp, 1);
                                if (info != 0)
                                {
                                    break;
                                }
                                for (uint32_t k = 0; k < P; k++)
                                {
                                    W_blk[((size_t) k * b + j) * b + j] = wp[k];
                                }
                            }
                        }
                        else
                        {
                            if (b == 1u || gamma_off >= 0.999999)
                            {
                                memcpy(A_blk, G_blk, sizeof(double) * (size_t) D * D);
                                memcpy(W_blk, R_blk, sizeof(double) * (size_t) D * b);
                            }
                            else
                            {
                                /* Ledoit-Wolf cross-mode covariance shrinkage: SPD convex combination
                                 * of exact block-diagonal AR(P) and full cross-mode Gram matrix. */
                                for (uint32_t r = 0; r < D; r++)
                                {
                                    uint32_t      mi   = r % b;
                                    const double *grow = &G_blk[(size_t) r * D];
                                    double       *arow = &A_blk[(size_t) r * D];
                                    for (uint32_t c = 0; c <= r; c++)
                                    {
                                        double v = ((c % b) == mi) ? grow[c] : (gamma_off * grow[c]);
                                        arow[c]  = v;
                                    }
                                    const double *rrow = &R_blk[(size_t) r * b];
                                    double       *wrow = &W_blk[(size_t) r * b];
                                    for (uint32_t j = 0; j < b; j++)
                                    {
                                        wrow[j] = (j == mi) ? rrow[j] : (gamma_off * rrow[j]);
                                    }
                                }
                            }
                            for (uint32_t i = 0; i < D; i++)
                            {
                                double gi = G_blk[(size_t) i * D + i];
                                double di = (gi > diag_floor) ? gi : diag_floor;
                                A_blk[(size_t) i * D + i] += lam_rel * di;
                            }
                            if (p_zoh_ridge)
                            {
                                double a_z = (double) p_zoh_decay;
                                if (a_z > 1.0e-4 && a_z < 0.95 && P > 1u)
                                {
                                    double w_sum = 0.0;
                                    double pw    = 1.0;
                                    for (uint32_t k = 0; k < P; k++)
                                    {
                                        w_sum += pw;
                                        pw    *= a_z;
                                    }
                                    pw = 1.0 / w_sum;
                                    for (uint32_t k = 0; k < P; k++)
                                    {
                                        for (uint32_t j = 0; j < b; j++)
                                        {
                                            size_t idx = (size_t) k * b + j;
                                            double gj  = G_blk[idx * D + idx];
                                            double dj  = (gj > diag_floor) ? gj : diag_floor;
                                            W_blk[idx * b + j] += lam_rel * dj * pw;
                                        }
                                        pw *= a_z;
                                    }
                                }
                                else
                                {
                                    for (uint32_t j = 0; j < b; j++)
                                    {
                                        double gj = G_blk[(size_t) j * D + j];
                                        double dj = (gj > diag_floor) ? gj : diag_floor;
                                        W_blk[(size_t) j * b + j] += lam_rel * dj;
                                    }
                                }
                            }

                            info = LAPACKE_dpotrf(LAPACK_ROW_MAJOR, 'L', (lapack_int) D, A_blk,
                                                  (lapack_int) D);
                            if (info == 0)
                            {
                                info = LAPACKE_dpotrs(LAPACK_ROW_MAJOR, 'L', (lapack_int) D,
                                                      (lapack_int) b, A_blk, (lapack_int) D, W_blk,
                                                      (lapack_int) b);
                            }
                        }
                        if (info != 0)
                        {
                            lam_rel *= 4.0;
                            continue;
                        }

                        uint32_t n_chk = 0u;
                        for (uint32_t j = 0; j < b; j++)
                        {
                            double n2 = 0.0;
                            for (uint32_t d = 0; d < D; d++)
                            {
                                double wv = W_blk[(size_t) d * b + j];
                                n2 += wv * wv;
                            }
                            n2_col[j] = n2;
                            if (j >= j_start)
                            {
                                n2_sorted[n_chk++] = n2;
                            }
                        }
                        solved       = 1;
                        lam_rel_used = lam_rel;
                        if (n_chk == 0u)
                        {
                            break;
                        }
                        qsort(n2_sorted, n_chk, sizeof(double), cmp_double_asc);
                        uint32_t idx95 = (n_chk > 1u) ? (uint32_t) (0.95 * (double) (n_chk - 1u)) : 0u;
                        double   p95   = n2_sorted[idx95];
                        double   mx    = n2_sorted[n_chk - 1u];

                        int    norm_ok  = (p95 <= max_norm2 && mx <= 1.75 * max_norm2);
                        int    off_bad  = 0;
                        double rho_blk  = 0.0;
                        double rho_diag = 0.0;
                        if (b > 1u && off_ratio > 1.0 && gamma_off > 0.0)
                        {
                            eofpf_block_spec_norm(W_blk, P, b, &rho_blk, &rho_diag);
                            double diag_ref = (rho_diag > 1.0) ? rho_diag : 1.0;
                            /* Shrink off-diagonal coupling only when MIMO block is non-passive
                             * (rho_blk > 1.0) and off-diagonal terms inflate spectral norm
                             * beyond off_ratio * max(rho_diag, 1.0). */
                            if (rho_blk > 1.00 && rho_blk > off_ratio * diag_ref)
                            {
                                off_bad = 1;
                            }
                        }

                        if (norm_ok && !off_bad)
                        {
                            break;
                        }
                        if (off_bad && norm_ok)
                        {
                            double diag_ref = (rho_diag > 1.0) ? rho_diag : 1.0;
                            double exc      = rho_blk / (off_ratio * diag_ref);
                            double step     = 0.45 / (exc * exc);
                            if (step > 0.38) step = 0.38;
                            if (step < 0.08) step = 0.08;
                            gamma_off = (gamma_off * step >= 0.08) ? (gamma_off * step) : 0.0;
                        }
                        else
                        {
                            if (off_bad)
                            {
                                gamma_off = (gamma_off > 0.12) ? (gamma_off * 0.35) : 0.0;
                            }
                            if (!norm_ok)
                            {
                                lam_rel *= 2.5;
                            }
                        }
                    }
                }
                if (blk == 0)
                {
                    o_last_lam = (float) lam_rel_used;
                }
                if (!solved)
                {
                    memset(W_blk, 0, sizeof(double) * (size_t) D * b);
                }

                // Per-mode outlier norm cap + gentle self-DC cap (position-space path only;
                // unified diff-basis enforces exact DC-preserving norm cap internally).
                if (!use_diff_basis)
                {
                    double hard_n2 = 1.75 * max_norm2;
                    for (uint32_t j = 0; j < b; j++)
                    {
                        double n2 = 0.0;
                        for (uint32_t d = 0; d < D; d++)
                        {
                            double wv = W_blk[(size_t) d * b + j];
                            n2       += wv * wv;
                        }
                        if (n2 > hard_n2)
                        {
                            double sc = sqrt(hard_n2 / n2);
                            for (uint32_t d = 0; d < D; d++)
                            {
                                W_blk[(size_t) d * b + j] *= sc;
                            }
                        }
                        double dc_self = 0.0;
                        for (uint32_t k = 0; k < P; k++)
                        {
                            dc_self += W_blk[(size_t) (k * b + j) * b + j];
                        }
                        if (fabs(dc_self) > max_dc)
                        {
                            double sc = max_dc / fabs(dc_self);
                            for (uint32_t d = 0; d < D; d++)
                            {
                                W_blk[(size_t) d * b + j] *= sc;
                            }
                        }
                    }
                }

                // Exact training-window residual: ||Y||_F^2 - 2 <W, R> + <W, G W>
                cblas_dsymm(CblasRowMajor, CblasLeft, CblasLower, (int) D, (int) b, 1.0, G_blk,
                            (int) D, W_blk, (int) b, 0.0, GW, (int) b);
                double w_den      = use_gram ? ((w_emp > 1.0) ? w_emp : 1.0) : (double) nrows;
                double inv_n      = 1.0 / w_den;
                double inv_n_post = 1.0 / (w_den + w_prior);
                if (j_start == 0u)
                {
                    double wr  = 0.0;
                    double wGw = 0.0;
                    for (size_t idx = 0; idx < (size_t) D * b; idx++)
                    {
                        wr  += W_blk[idx] * R_blk[idx];
                        wGw += W_blk[idx] * GW[idx];
                    }
                    double b_pred2 = (b_y2 + prior_y2) - 2.0 * wr + wGw;
                    if (b_pred2 < 0.0)
                    {
                        b_pred2 = 0.0;
                    }
                    if (!use_gram)
                    {
                        double b_mean = 0.0;
                        for (uint32_t j = 0; j < b; j++)
                        {
                            double mj = b_sum_y[j] * inv_n;
                            b_mean   += mj * mj;
                        }
                        double b_vol = b_y2 * inv_n - b_mean;
                        if (b_vol < 0.0)
                        {
                            b_vol = 0.0;
                        }
                        sum_var_ol  += b_vol;
                        sum_var_zoh += b_zoh2 * inv_n;
                    }
                    sum_var_pred += (blk_mse_diff >= 0.0) ? blk_mse_diff : (b_pred2 * inv_n_post);
                }
                else if (j_start < b && !use_gram)
                {
                    double rem_y2   = 0.0;
                    double rem_zoh2 = 0.0;
                    for (uint32_t r = 0; r < nrows; r++)
                    {
                        uint32_t      tk   = t0_idx + r;
                        const float  *h0   = &hist_x[(size_t) tk * NBmode + s0];
                        const double *yrow = &Y_blk[(size_t) r * b];
                        for (uint32_t j = j_start; j < b; j++)
                        {
                            double yv = yrow[j];
                            double dz = yv - (double) h0[j];
                            rem_y2   += yv * yv;
                            rem_zoh2 += dz * dz;
                        }
                    }
                    double wr_rem  = 0.0;
                    double wGw_rem = 0.0;
                    for (uint32_t d = 0; d < D; d++)
                    {
                        for (uint32_t j = j_start; j < b; j++)
                        {
                            size_t idx = (size_t) d * b + j;
                            wr_rem    += W_blk[idx] * R_blk[idx];
                            wGw_rem   += W_blk[idx] * GW[idx];
                        }
                    }
                    double rem_pred2 = rem_y2 - 2.0 * wr_rem + wGw_rem;
                    if (rem_pred2 < 0.0)
                    {
                        rem_pred2 = 0.0;
                    }
                    double rem_mean = 0.0;
                    for (uint32_t j = j_start; j < b; j++)
                    {
                        double mj = b_sum_y[j] * inv_n;
                        rem_mean += mj * mj;
                    }
                    double rem_vol = rem_y2 * inv_n - rem_mean;
                    if (rem_vol < 0.0)
                    {
                        rem_vol = 0.0;
                    }
                    sum_var_ol   += rem_vol;
                    sum_var_zoh  += rem_zoh2 * inv_n;
                    sum_var_pred += rem_pred2 * inv_n;
                }
                else if (j_start < b && use_gram)
                {
                    double rem_y2  = 0.0;
                    double wr_rem  = 0.0;
                    double wGw_rem = 0.0;
                    for (uint32_t j = j_start; j < b; j++)
                    {
                        rem_y2 += G_blk[(size_t) j * D + j];
                    }
                    for (uint32_t d = 0; d < D; d++)
                    {
                        for (uint32_t j = j_start; j < b; j++)
                        {
                            size_t idx = (size_t) d * b + j;
                            wr_rem    += W_blk[idx] * R_blk[idx];
                            wGw_rem   += W_blk[idx] * GW[idx];
                        }
                    }
                    double rem_pred2 = rem_y2 - 2.0 * wr_rem + wGw_rem;
                    if (rem_pred2 < 0.0)
                    {
                        rem_pred2 = 0.0;
                    }
                    sum_var_pred += rem_pred2 * inv_n_post;
                }

                // Pack block matrix into row-major [NBmode x (P*B)] staging array
                for (uint32_t j = j_start; j < b; j++)
                {
                    float *row_out = &w_stage[(size_t) (s0 + j) * stride];
                    for (uint32_t k = 0; k < P; k++)
                    {
                        float *lag_out = &row_out[(size_t) k * B];
                        for (uint32_t i = 0; i < b; i++)
                        {
                            double wv  = W_blk[(size_t) (k * b + i) * b + j];
                            lag_out[i] = (float) wv;
                            sum_e_tot += wv * wv;
                            if (i != j)
                            {
                                sum_e_off += wv * wv;
                            }
                        }
                    }
                    if (use_diff_basis && diag_tail > 0u)
                    {
                        float *tail_out = &row_out[(size_t) P * B];
                        for (uint32_t u = 0; u < diag_tail; u++)
                        {
                            double wv   = W_tail_blk[(size_t) j * diag_tail + u];
                            tail_out[u] = (float) wv;
                            sum_e_tot  += wv * wv;
                        }
                    }
                }

                // Multi-rate smooth velocity ramp block solve in exact temporal-difference space
                // (guarantees sum_k W_vel[k, i, j] == 0 so large static/slow modes never produce
                // mean-reversion sawtooth jumps at WFS frame boundaries!).
                if (mr_on && P >= 2u && nrows_vel >= 64u)
                {
                    uint32_t P_d  = P - 1u;
                    uint32_t D_d  = P_d * b;
                    double   b_v2 = 0.0;
#pragma omp parallel for schedule(static)
                    for (uint32_t r = 0; r < nrows_vel; r++)
                    {
                        uint32_t tk   = t0_idx + r;
                        double  *xrow = &X_blk[(size_t) r * D_d];
                        for (uint32_t k = 0; k < P_d; k++)
                        {
                            const float *hk0 = &hist_x[(size_t) (tk - k) * NBmode + s0];
                            const float *hk1 = &hist_x[(size_t) (tk - k - 1u) * NBmode + s0];
                            double      *xd  = &xrow[(size_t) k * b];
                            for (uint32_t j = 0; j < b; j++)
                            {
                                xd[j] = (double) hk0[j] - (double) hk1[j];
                            }
                        }
                    }
                    cblas_dsyrk(CblasRowMajor, CblasLower, CblasTrans, (int) D_d, (int) nrows_vel,
                                1.0, X_blk, (int) D_d, 0.0, G_blk, (int) D_d);
                    for (uint32_t i = 0; i < D_d; i++)
                    {
                        for (uint32_t j = 0; j < i; j++)
                        {
                            G_blk[(size_t) j * D_d + i] = G_blk[(size_t) i * D_d + j];
                        }
                    }
                    double tr_d = 0.0;
                    for (uint32_t i = 0; i < D_d; i++)
                    {
                        tr_d += G_blk[(size_t) i * D_d + i];
                    }
                    tr_d /= (double) D_d;

#pragma omp parallel for schedule(static) reduction(+ : b_v2)
                    for (uint32_t r = 0; r < nrows_vel; r++)
                    {
                        uint32_t tk   = t0_idx + r;
                        double   tc   = use_fx ? (double) tk : ((double) tk + (double) lat_fr);
                        double  *yrow = &Y_blk[(size_t) r * b];
                        for (uint32_t j = 0; j < b; j++)
                        {
                            double yv = eval_cr_vel_target(hist_fm, n_valid, NBmode, s0 + j, tc);
                            yrow[j]   = yv;
                            b_v2     += yv * yv;
                        }
                    }
                    sum_var_vel += b_v2 / (double) nrows_vel;

                    cblas_dgemm(CblasRowMajor, CblasTrans, CblasNoTrans, (int) D_d, (int) b,
                                (int) nrows_vel, 1.0, X_blk, (int) D_d, Y_blk, (int) b, 0.0, R_blk,
                                (int) b);

                    int    solved_v       = 0;
                    double lam_v_rel_ok   = 0.0;
                    double diag_floor_v   = 1.0e-3 * tr_d;
                    if (tr_d > 1.0e-26)
                    {
                        double lam_v = lam_rel_used * vel_rmult;
                        if (lam_v < reg_init * vel_rmult)
                        {
                            lam_v = reg_init * vel_rmult;
                        }
                        for (int attempt = 0; attempt < 10; attempt++)
                        {
                            memcpy(A_blk, G_blk, sizeof(double) * (size_t) D_d * D_d);
                            for (uint32_t i = 0; i < D_d; i++)
                            {
                                double gi = G_blk[(size_t) i * D_d + i];
                                double di = (gi > diag_floor_v) ? gi : diag_floor_v;
                                A_blk[(size_t) i * D_d + i] += lam_v * di;
                            }
                            memcpy(W_blk, R_blk, sizeof(double) * (size_t) D_d * b);
                            lapack_int info = LAPACKE_dpotrf(LAPACK_ROW_MAJOR, 'L', (lapack_int) D_d,
                                                             A_blk, (lapack_int) D_d);
                            if (info != 0)
                            {
                                lam_v *= 4.0;
                                continue;
                            }
                            info = LAPACKE_dpotrs(LAPACK_ROW_MAJOR, 'L', (lapack_int) D_d,
                                                  (lapack_int) b, A_blk, (lapack_int) D_d, W_blk,
                                                  (lapack_int) b);
                            if (info != 0)
                            {
                                lam_v *= 4.0;
                                continue;
                            }
                            for (uint32_t j = 0; j < b; j++)
                            {
                                double n2 = 0.0;
                                for (uint32_t d = 0; d < D_d; d++)
                                {
                                    double wv = W_blk[(size_t) d * b + j];
                                    n2 += wv * wv;
                                }
                                n2_sorted[j] = n2;
                            }
                            qsort(n2_sorted, b, sizeof(double), cmp_double_asc);
                            uint32_t idx95 = (b > 1) ? (uint32_t) (0.95 * (double) (b - 1)) : 0;
                            solved_v       = 1;
                            lam_v_rel_ok   = lam_v;
                            if (n2_sorted[idx95] <= vel_n2cap &&
                                n2_sorted[b - 1] <= 1.75 * vel_n2cap)
                            {
                                break;
                            }
                            lam_v *= 2.5;
                        }
                    }
                    if (!solved_v)
                    {
                        memset(W_blk, 0, sizeof(double) * (size_t) D_d * b);
                    }
                    else
                    {
                        /* Exact effective DOF df = D_d - tr(diag(lam_i) (G + diag(lam_i))^-1)
                         * for per-mode James-Stein velocity shrinkage (zeroes pure white noise
                         * and low-SNR faint-star high-order modes while keeping >98% of wind). */
                        double df_eff = (double) D_d;
                        if (LAPACKE_dpotri(LAPACK_ROW_MAJOR, 'L', (lapack_int) D_d, A_blk,
                                           (lapack_int) D_d) == 0)
                        {
                            double tr_lam_inv = 0.0;
                            for (uint32_t i = 0; i < D_d; i++)
                            {
                                double gi = G_blk[(size_t) i * D_d + i];
                                double di = (gi > diag_floor_v) ? gi : diag_floor_v;
                                tr_lam_inv += (lam_v_rel_ok * di) * A_blk[(size_t) i * D_d + i];
                            }
                            df_eff = (double) D_d - tr_lam_inv;
                            if (df_eff < 1.0)
                            {
                                df_eff = 1.0;
                            }
                            if (df_eff > (double) D_d)
                            {
                                df_eff = (double) D_d;
                            }
                        }
                        cblas_dsymm(CblasRowMajor, CblasLeft, CblasLower, (int) D_d, (int) b, 1.0,
                                    G_blk, (int) D_d, W_blk, (int) b, 0.0, GW, (int) b);
                        double dof_den = (double) nrows_vel - df_eff;
                        if (dof_den < 1.0)
                        {
                            dof_den = 1.0;
                        }
                        for (uint32_t j = 0; j < b; j++)
                        {
                            double y2_j  = 0.0;
                            double wr_j  = 0.0;
                            double wGw_j = 0.0;
                            for (uint32_t r = 0; r < nrows_vel; r++)
                            {
                                double yv = Y_blk[(size_t) r * b + j];
                                y2_j += yv * yv;
                            }
                            for (uint32_t d = 0; d < D_d; d++)
                            {
                                double wv  = W_blk[(size_t) d * b + j];
                                wr_j      += wv * R_blk[(size_t) d * b + j];
                                wGw_j     += wv * GW[(size_t) d * b + j];
                            }
                            double res2_j = y2_j - 2.0 * wr_j + wGw_j;
                            if (res2_j < 0.0)
                            {
                                res2_j = 0.0;
                            }
                            double sig2_e = res2_j / dof_den;
                            double alpha_s =
                                (wGw_j > 1.0e-30) ? (1.0 - 1.5 * df_eff * sig2_e / wGw_j) : 0.0;
                            if (alpha_s < 0.0)
                            {
                                alpha_s = 0.0;
                            }
                            if (alpha_s < 1.0)
                            {
                                for (uint32_t d = 0; d < D_d; d++)
                                {
                                    W_blk[(size_t) d * b + j] *= alpha_s;
                                }
                            }
                        }
                    }
                    double hard_vn2 = 1.75 * vel_n2cap;
                    for (uint32_t j = 0; j < b; j++)
                    {
                        double n2 = 0.0;
                        for (uint32_t d = 0; d < D_d; d++)
                        {
                            double wv = W_blk[(size_t) d * b + j];
                            n2 += wv * wv;
                        }
                        if (n2 > hard_vn2)
                        {
                            double sc = sqrt(hard_vn2 / n2);
                            for (uint32_t d = 0; d < D_d; d++)
                            {
                                W_blk[(size_t) d * b + j] *= sc;
                            }
                        }
                        /* Map difference weights W_diff[0..P_d-1] -> exact zero-DC position-lag
                         * weights W_vel[0..P-1]: W[0]=V[0], W[k]=V[k]-V[k-1], W[P-1]=-V[P_d-1]. */
                        float *vrow_out = &w_vel_stage[(size_t) (s0 + j) * stride];
                        for (uint32_t k = 0; k < P; k++)
                        {
                            float *lag_out = &vrow_out[(size_t) k * B];
                            for (uint32_t i = 0; i < b; i++)
                            {
                                double vp = (k < P_d) ? W_blk[(size_t) (k * b + i) * b + j] : 0.0;
                                double vm =
                                    (k > 0u) ? W_blk[(size_t) ((k - 1u) * b + i) * b + j] : 0.0;
                                lag_out[i] = (float) (vp - vm);
                            }
                        }
                    }
                }
            }

            if (n_diff_eff > 0u)
            {
                solve_diff_loworder(hist_x, hist_fm, use_fx, fx_t0, NBmode, n_diff_eff, n_valid, P,
                                    P_diff_cfg, B, stride, lat_i, lat_a, 1, w_stage,
                                    use_gram ? NULL : &sum_var_ol, use_gram ? NULL : &sum_var_zoh,
                                    &sum_var_pred, &sum_e_tot, &sum_e_off);
            }

            // Guard candidate w_stage against NaN/Inf, catastrophic OOS degradation, or
            // spurious wind-switch hard cutovers before publishing to imgoutPF.
            size_t n_elem       = (size_t) NBmode * stride;
            int    skip_publish = 0;
            int    cand_finite  = 1;
            for (size_t idx = 0; idx < n_elem; idx++)
            {
                if (!isfinite(w_stage[idx]))
                {
                    cand_finite = 0;
                    break;
                }
            }
            if (cand_finite && mr_on)
            {
                for (size_t idx = 0; idx < n_elem; idx++)
                {
                    if (!isfinite(w_vel_stage[idx]))
                    {
                        cand_finite = 0;
                        break;
                    }
                }
            }
            if (!cand_finite)
            {
                skip_publish = 1;
                o_oos_rejects++;
            }

            // Smooth cross-fade from diag AR(P_diag) bootstrap into cross-mode EOF
            // (immediate full publish on first update or validated wind switch).
            float alpha = (o_n_updates == 0 || wind_switched_now) ? 1.0f : p_loopgain;
            if (alpha <= 0.0f || alpha > 1.0f)
            {
                alpha = 0.5f;
            }

            if (!skip_publish && p_oos_guard && o_n_updates > 0 && oos_valid)
            {
                double vr_cand = 0.0;
                if (eval_pf_candidate_vr(w_stage, hist_fm, hist_fx, &dm_kern, use_fx, fx_t0,
                                         max_slice_frames, NBmode, eff_modes, P, oos_P_need,
                                         diag_tail, B, stride, lat_i, lat_a, lat_fr, oos_t_start,
                                         oos_t_end, X_blk, W_blk, Y_blk, u_oos_buf, y_oos_buf,
                                         &vr_cand))
                {
                    double vr_cur = (double) o_var_red_oos;
                    if ((vr_cand < -15.0 && vr_cand < vr_cur - 5.0) ||
                        (wind_switched_now && vr_cur > 15.0 && vr_cand < vr_cur - 20.0))
                    {
                        skip_publish = 1;
                        o_oos_rejects++;
                    }
                    else if (wind_switched_now && vr_cur > 5.0 && vr_cand < vr_cur - 5.0)
                    {
                        float damp = (vr_cand < 0.0) ? 0.20f : p_loopgain;
                        if (damp <= 0.0f || damp > 0.50f)
                        {
                            damp = 0.50f;
                        }
                        alpha = damp;
                    }
                }
            }

            if (!skip_publish)
            {
                float beta = 1.0f - alpha;

                if (mr_on)
                {
                    imgoutPFvel.md[0].write = 1;
                    float *vdst             = imgoutPFvel.im->array.F;
                    if (alpha >= 0.9999f || imgoutPFvel.md[0].cnt0 == 0)
                    {
                        memcpy(vdst, w_vel_stage, sizeof(float) * n_elem);
                    }
                    else
                    {
#pragma omp parallel for schedule(static)
                        for (size_t idx = 0; idx < n_elem; idx++)
                        {
                            vdst[idx] = beta * vdst[idx] + alpha * w_vel_stage[idx];
                        }
                    }
                    processinfo_update_output_stream(processinfo, imgoutPFvel.im, NULL);
                    o_mr_vel_rms = (float) sqrt(sum_var_vel);
                }

                imgoutPF.md[0].write = 1;
                float *dst           = imgoutPF.im->array.F;
                if (alpha >= 0.9999f)
                {
                    memcpy(dst, w_stage, sizeof(float) * n_elem);
                }
                else
                {
#pragma omp parallel for schedule(static)
                    for (size_t idx = 0; idx < n_elem; idx++)
                    {
                        dst[idx] = beta * dst[idx] + alpha * w_stage[idx];
                    }
                }
                processinfo_update_output_stream(processinfo, imgoutPF.im, NULL);

                o_n_updates++;
                o_n_eof_updates++;
                o_eof_active   = 2;
                o_eff_samples  = (float) w_eff_b0;
                o_rms_ol       = (float) sqrt(sum_var_ol);
                o_rms_zoh      = (float) sqrt(sum_var_zoh);
                o_rms_pred     = (float) sqrt(sum_var_pred);
                o_var_red_pct  = (sum_var_zoh > 1.0e-24)
                                     ? (float) ((1.0 - sum_var_pred / sum_var_zoh) * 100.0)
                                     : 0.0f;
                o_offdiag_frac = (sum_e_tot > 1.0e-24) ? (float) (sum_e_off / sum_e_tot) : 0.0f;
                if (cur_hist_row >= 0 && imgreghist.ID != -1 && imgreghist.im != NULL)
                {
                    size_t h_off = (size_t) cur_hist_row * EOFPF_REGHIST_COLS;
                    float *hrow  = &imgreghist.im->array.F[h_off];
                    hrow[1]     = (float) o_eof_active;
                    hrow[12]    = o_var_red_pct;
                }
            }
        }
        else if (do_diag)
        {
            double sum_var_ol   = 0.0;
            double sum_var_zoh  = 0.0;
            double sum_var_pred = 0.0;
            int    mr_on        = (p_mr_enable == 1);
            memset(w_stage, 0, sizeof(float) * (size_t) NBmode * stride);
            if (mr_on)
            {
                memset(w_vel_stage, 0, sizeof(float) * (size_t) NBmode * stride);
            }
            if (n_diff_eff < eff_modes)
            {
                solve_diag_bootstrap(hist_x, hist_fm, use_fx, fx_t0, NBmode, n_diff_eff, eff_modes,
                                     n_valid, P, P_diag, B, stride, lat_i, lat_a, use_diff_basis,
                                     w_stage, mr_on ? w_vel_stage : NULL, &sum_var_ol,
                                     &sum_var_zoh, &sum_var_pred);
            }
            if (n_diff_eff > 0u)
            {
                solve_diff_loworder(hist_x, hist_fm, use_fx, fx_t0, NBmode, n_diff_eff, n_valid, P,
                                    P_diff_cfg, B, stride, lat_i, lat_a, 0, w_stage, &sum_var_ol,
                                    &sum_var_zoh, &sum_var_pred, NULL, NULL);
            }

            float  alpha  = (o_n_updates == 0) ? 1.0f : 0.30f;
            float  beta   = 1.0f - alpha;
            size_t n_elem = (size_t) NBmode * stride;

            if (mr_on)
            {
                imgoutPFvel.md[0].write = 1;
                float *vdst             = imgoutPFvel.im->array.F;
                if (alpha >= 0.9999f || imgoutPFvel.md[0].cnt0 == 0)
                {
                    memcpy(vdst, w_vel_stage, sizeof(float) * n_elem);
                }
                else
                {
#pragma omp parallel for schedule(static)
                    for (size_t idx = 0; idx < n_elem; idx++)
                    {
                        vdst[idx] = beta * vdst[idx] + alpha * w_vel_stage[idx];
                    }
                }
                processinfo_update_output_stream(processinfo, imgoutPFvel.im, NULL);
            }

            imgoutPF.md[0].write = 1;
            float *dst           = imgoutPF.im->array.F;
            if (alpha >= 0.9999f)
            {
                memcpy(dst, w_stage, sizeof(float) * n_elem);
            }
            else
            {
#pragma omp parallel for schedule(static)
                for (size_t idx = 0; idx < n_elem; idx++)
                {
                    dst[idx] = beta * dst[idx] + alpha * w_stage[idx];
                }
            }
            processinfo_update_output_stream(processinfo, imgoutPF.im, NULL);

            o_n_updates++;
            o_eof_active   = 1;
            o_eff_samples  = (float) n_valid;
            o_rms_ol       = (float) sqrt(sum_var_ol);
            o_rms_zoh      = (float) sqrt(sum_var_zoh);
            o_rms_pred     = (float) sqrt(sum_var_pred);
            o_var_red_pct  = (sum_var_zoh > 1.0e-24)
                                 ? (float) ((1.0 - sum_var_pred / sum_var_zoh) * 100.0)
                                 : 0.0f;
            o_offdiag_frac = 0.0f;
            if (cur_hist_row >= 0 && imgreghist.ID != -1 && imgreghist.im != NULL)
            {
                float *hrow = &imgreghist.im->array.F[(size_t) cur_hist_row * EOFPF_REGHIST_COLS];
                hrow[1]     = (float) o_eof_active;
                hrow[12]    = o_var_red_pct;
            }
        }
    }
    MILK_PROCINFO_END(self)

    if (img_wl.ID != -1)
    {
        imgid_free(&img_wl);
    }
    if (img_reg.ID != -1)
    {
        imgid_free(&img_reg);
    }
    eofpf_gram_free(&gstate);
    eofpf_phys_free(&phys);
    eofpf_dm_kern_free(&dm_kern);
    free(GW);
    free(W_blk);
    free(R_blk);
    free(A_blk);
    free(G_blk);
    free(Y_blk);
    free(X_blk);
    free(tmp_in);
    free(w_vel_stage);
    free(w_stage);
    free(y_oos_buf);
    free(u_oos_buf);
    free(hist_fx);
    free(hist_fm);
    return RETURN_SUCCESS;
}

const MILK_RUNNABLE runnable_AOloopControl_PredictiveControl_mkEOFPF = {
    .kind    = MILK_RUNNABLE_FPS,
    .app     = { .fps_name    = "mkEOFPF",
                 .cmdkey      = "mkEOFPF",
                 .description = "build online block cross-mode EOF predictive filter",
                 .description_long =
                     "Accumulate pseudo-open-loop (PSOL) modal telemetry and solve regularized "
                     "block cross-mode Empirical Orthogonal Functions (VAR(P)) transition "
                     "matrices with progressive diagonal AR cold-start bootstrapping." },
    .srcfile = __FILE__,
    MILK_PARAMS_REF(cacaopc_mkEOFPF),
    .compute = mkEOFPF_compute,
};
EXPORT_FPSEXEC(cacao, "cacaopc-mkEOFPF", runnable_AOloopControl_PredictiveControl_mkEOFPF);
