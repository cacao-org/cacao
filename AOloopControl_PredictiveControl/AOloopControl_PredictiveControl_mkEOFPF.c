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
 *
 * Numerical solvers, OOS evaluation, and regime Gram telemetry live in sibling units:
 *   - eofpf_block_solver.c : position-space block-EOF + spectral passivity + EOF/VEL velocity
 *   - eofpf_diff_solver.c  : unified difference-basis block-EOF (.diff_basis) + prior taper
 *   - eofpf_diag_solver.c  : diagonal AR(P_diag) cold-start bootstrap + legacy .diff_nmode
 *   - eofpf_oos.c          : unified OOS evaluation + finiteness/OOS publish guard
 *   - eofpf_regime_tlm.c   : 4D chunk descriptor + chunk-Gram merge/BW-ladder + SHM tables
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

#include "milk_runnable.h"
#include "COREMOD_memory/COREMOD_memory.h"
#include "processinfo.h"

#include "AOloopControl_PredictiveControl/AOloopControl_PredictiveControl.h"
#include "AOloopControl_PredictiveControl/eofpf_internal.h"
#include "AOloopControl_PredictiveControl/eofpf_trans.h"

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
static int64_t  p_trans_mode                               = 0;
static uint32_t p_trans_k                                  = 64;
static uint32_t p_trans_nlo                                = 16;
static float    p_trans_lo_perp                            = 15.0f;
static char     p_trans_dmmask[FUNCTION_PARAMETER_STRMAXLEN] = "";
static char     p_trans_ops[FUNCTION_PARAMETER_STRMAXLEN]    = "";
static float    p_up_bw_hz                                   = 0.0f;
static float    p_up_lat_ms                                  = 2.5f;
static char     p_up_bw_stream[FUNCTION_PARAMETER_STRMAXLEN] = "";

static uint64_t o_n_updates      = 0;
static uint64_t o_n_eof_updates  = 0;
static uint32_t o_eof_active     = 0;
static uint32_t o_trans_active   = 0;
static uint32_t o_n_samples      = 0;
static float    o_eff_samples    = 0.0f;
static uint32_t o_phys_active    = 0;
static float    o_n_prior_eff    = 0.0f;
static uint32_t o_fx_active      = 0;
static uint32_t o_regime_k       = 0;
static int32_t  o_regime_cur_k   = -1;
static uint32_t o_regime_merges  = 0;
static float    o_regime_eff_bw  = 0.0f;
static float    o_regime_best_mr = 0.0f;
static uint32_t o_regime_k5      = 0;
static uint64_t o_wl_switches    = 0;
static float    o_rms_ol         = 0.0f;
static float    o_rms_zoh        = 0.0f;
static float    o_rms_pred       = 0.0f;
static float    o_var_red_pct    = 0.0f;
static float    o_offdiag_frac   = 0.0f;
static float    o_last_lam       = 0.0f;
static float    o_rms_zoh_oos    = 0.0f;
static float    o_rms_pred_oos   = 0.0f;
static float    o_var_red_oos    = 0.0f;
static float    o_overfit_ratio  = 0.0f;
static float    o_oos_rho_d_b0   = 0.0f;
static float    o_mr_vel_rms     = 0.0f;
static uint64_t o_oos_rejects    = 0;
static uint64_t o_total_frames   = 0;
static uint32_t o_reghist_rows   = 0;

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
    X(".reg_damping", &p_reglambda, FPTYPE_FLOAT32, 0,                                            \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "EOF relative regularization damping")                                                      \
    X(".diagreglambda", &p_diagreglambda, FPTYPE_FLOAT32, 0,                                      \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "bootstrap diag AR damping")     \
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
    X(".zoh_prior", &p_zoh_ridge, FPTYPE_ONOFF, 0,                                                \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "regularize deviations toward unity-DC zero-order-hold prior (vs zero)")                    \
    X(".zoh_decay", &p_zoh_decay, FPTYPE_FLOAT32, 0,                                              \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "exponential decay a in [0..0.95) for unity-DC low-pass prior (0=1-tap ZOH)")               \
    X(".cov_halflife", &p_gram_halflife, FPTYPE_FLOAT32, 0,                                       \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "exponential covariance-memory half-life [frames] (0=sliding NBtrain)")                     \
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
      "empirical covariance discount on wind switch (0..1)")                                      \
    X(".regime_kmax", &p_regime_kmax, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,  \
      "max regime covariance-library anchors (0=off, 2..16=on)")                                  \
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
      "enable covariance-memory merge & modal-bootstrap orphan eviction")                         \
    X(".regime_metric_adapt", &p_regime_metric_adapt, FPTYPE_ONOFF, 0,                            \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                    \
      "enable online non-negative distance-weight calibration from transfer-loss")                \
    X(".regime_bw_adapt", &p_regime_bw_adapt, FPTYPE_ONOFF, 0,                                    \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                    \
      "enable adaptive 4-bandwidth blending across regime covariance anchors")                    \
    X(".regime_merge_thresh", &p_regime_merge_thresh, FPTYPE_FLOAT32, 0,                          \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                    \
      "covariance merge ratio threshold (<thresh => merge redundant anchors)")                    \
    X(".regime_merge_tau", &p_regime_merge_tau, FPTYPE_FLOAT32, 0,                                \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                    \
      "autocorrelation time [frames] for covariance merge variance test")                         \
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
      "difference-space relative regularization damping")                                         \
    X(".diff_maxnorm2", &p_diff_maxnorm2, FPTYPE_FLOAT32, 0,                                      \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "difference-space position-equivalent ||W_m||_2^2 cap")                                     \
    X(".diff_maxdcgain", &p_diff_maxdcgain, FPTYPE_FLOAT32, 0,                                    \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "difference-space exact self-DC gain (0.9..0.99995)")                                       \
    X(".heldout_guard", &p_oos_guard, FPTYPE_ONOFF, 0,                                            \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "guard imgoutPF publish against NaN/degraded held-out fits & false switches")               \
    X(".diff_basis", &p_diff_basis, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,     \
      "unified difference-basis block-EOF for all modes (replaces diff_nmode split)")             \
    X(".trans_mode", &p_trans_mode, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,     \
      "block-free [Self,Dx,Dy] analytically continued translation-basis EOF")                     \
    X(".trans_k", &p_trans_k, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,          \
      "sparse top-K nonzeros per row in (Dx,Dy) operators (4..256)")                              \
    X(".trans_nlo", &p_trans_nlo, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,      \
      "optional coupled low-order core size in translation mode (0..32)")                         \
    X(".trans_lo_perp", &p_trans_lo_perp, FPTYPE_FLOAT32, 0,                                      \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "anisotropic damping multiplier on non-translational low-order cross-modes")                \
    X(".trans_dmmask", p_trans_dmmask, FPTYPE_FITSFILENAME, 0,                                    \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                    \
      "optional 2D DM illuminated mask FITS for smooth pupil-edge continuation")                  \
    X(".trans_ops", p_trans_ops, FPTYPE_FITSFILENAME, 0,                                          \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                    \
      "optional cached sparse [K,M,3] (Dx,Dy) operators FITS file")                               \
    X(".up_bw_hz", &p_up_bw_hz, FPTYPE_FLOAT32, 0,                                                \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "upstream Stage-1 closed-loop 0 dB bandwidth [Hz] for Stage-2 residual-PSD prior (0=off)")  \
    X(".up_lat_ms", &p_up_lat_ms, FPTYPE_FLOAT32, 0,                                              \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "upstream Stage-1 loop latency [ms] for Stage-2 residual-PSD prior")                        \
    X(".up_bw_stream", p_up_bw_stream, FPTYPE_STREAMNAME, 0,                                      \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                    \
      "optional live upstream modalopt bandwidth SHM stream (e.g. aol1_mopt_bw)")                 \
    X(".out.n_updates", &o_n_updates, FPTYPE_UINT64, 0, FPFLAG_DEFAULT_OUTPUT,                    \
      "total published filter updates")                                                           \
    X(".out.n_eof_updates", &o_n_eof_updates, FPTYPE_UINT64, 0, FPFLAG_DEFAULT_OUTPUT,            \
      "completed cross-mode EOF updates")                                                         \
    X(".out.eof_active", &o_eof_active, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                  \
      "state: 0=init, 1=diag-bootstrap, 2=EOF")                                                   \
    X(".out.trans_active", &o_trans_active, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,              \
      "1 when block-free [Self,Dx,Dy] translation-basis EOF is active")                           \
    X(".out.n_samples", &o_n_samples, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                    \
      "active PSOL training samples in ring")                                                     \
    X(".out.eff_samples", &o_eff_samples, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,               \
      "effective Gram sample weight")                                                             \
    X(".out.phys_active", &o_phys_active, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                \
      "1 when windlayers physics-Gram prior is active")                                           \
    X(".out.n_prior_eff", &o_n_prior_eff, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,               \
      "OOS-selected wind-anchored physics-Gram sample weight")                                    \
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

/* ---- Workspace allocation / teardown ---- */

static void workspace_free(EOFPF_WORKSPACE *ws)
{
    free(ws->GW);
    free(ws->W_blk);
    free(ws->R_blk);
    free(ws->A_blk);
    free(ws->G_blk);
    free(ws->Y_blk);
    free(ws->X_blk);
    free(ws->tmp_in);
    free(ws->w_vel_stage);
    free(ws->w_stage);
    free(ws->y_oos_buf);
    free(ws->u_oos_buf);
    free(ws->hist_fx);
    free(ws->hist_fm);
    memset(ws, 0, sizeof(*ws));
}

static int workspace_alloc(EOFPF_WORKSPACE *ws,
                           uint32_t         cap_train,
                           uint32_t         max_slice_frames,
                           uint32_t         NBmode,
                           uint32_t         stride,
                           uint32_t         P,
                           uint32_t         B,
                           int              has_fx)
{
    memset(ws, 0, sizeof(*ws));
    ws->cap_train        = cap_train;
    ws->max_slice_frames = max_slice_frames;
    ws->NBmode           = NBmode;
    ws->stride           = stride;
    ws->D_max            = (size_t) P * B;
    ws->has_fx           = has_fx;

    size_t oos_fx_n = (size_t) (max_slice_frames + EOFPF_MAX_DM_TAPS + 4u) * NBmode;
    ws->hist_fm     = (float *) calloc((size_t) cap_train * NBmode, sizeof(float));
    ws->hist_fx     = has_fx ? (float *) calloc((size_t) cap_train * NBmode, sizeof(float)) : NULL;
    ws->u_oos_buf   = has_fx ? (float *) calloc(oos_fx_n, sizeof(float)) : NULL;
    ws->y_oos_buf   = has_fx ? (float *) calloc(oos_fx_n, sizeof(float)) : NULL;
    ws->w_stage     = (float *) calloc((size_t) NBmode * stride, sizeof(float));
    ws->w_vel_stage = (float *) calloc((size_t) NBmode * stride, sizeof(float));
    ws->tmp_in      = (float *) calloc((size_t) max_slice_frames * NBmode, sizeof(float));

    ws->X_blk = (double *) malloc(sizeof(double) * (size_t) cap_train * ws->D_max);
    ws->Y_blk = (double *) malloc(sizeof(double) * (size_t) cap_train * B);
    ws->G_blk = (double *) malloc(sizeof(double) * ws->D_max * ws->D_max);
    ws->A_blk = (double *) malloc(sizeof(double) * ws->D_max * ws->D_max);
    ws->R_blk = (double *) malloc(sizeof(double) * ws->D_max * B);
    ws->W_blk = (double *) malloc(sizeof(double) * ws->D_max * B);
    ws->GW    = (double *) malloc(sizeof(double) * ws->D_max * B);

    if (!ws->hist_fm || !ws->w_stage || !ws->w_vel_stage || !ws->tmp_in || !ws->X_blk ||
        !ws->Y_blk || !ws->G_blk || !ws->A_blk || !ws->R_blk || !ws->W_blk || !ws->GW ||
        (has_fx && (!ws->hist_fx || !ws->u_oos_buf || !ws->y_oos_buf)))
    {
        workspace_free(ws);
        return 0;
    }
    return 1;
}

/* ---- Per-iteration FPS parameter snapshot ---- */

static void snapshot_solver_cfg(EOFPF_SOLVER_CFG       *cfg,
                                uint32_t                NBmode,
                                uint32_t                P,
                                uint32_t                P_diag,
                                uint32_t                P_diff_cfg,
                                uint32_t                diag_tail,
                                uint32_t                B,
                                uint32_t                stride,
                                int                     trans_active,
                                int                     use_diff_basis,
                                int                     use_gram,
                                const EOFPF_GRAM_STATE *gstate,
                                const EOFPF_TRANS_GRAM *tgram,
                                const EOFPF_DM_KERN    *dm_kern,
                                int                     phys_active)
{
    memset(cfg, 0, sizeof(*cfg));
    float    lat_fr    = (p_pflatency >= 0.05f && p_pflatency <= 24.0f) ? p_pflatency : 2.4f;
    uint32_t lat_i     = (uint32_t) lat_fr;
    double   lat_a     = (double) lat_fr - (double) lat_i;
    uint32_t eff_modes = (p_nbmodemax < NBmode) ? p_nbmodemax : NBmode;
    if (use_gram && !trans_active && gstate != NULL && eff_modes > gstate->eff_modes)
    {
        eff_modes = gstate->eff_modes;
    }
    if (use_gram && trans_active && tgram != NULL && eff_modes > tgram->eff_modes)
    {
        eff_modes = tgram->eff_modes;
    }

    cfg->NBmode         = NBmode;
    cfg->eff_modes      = eff_modes;
    cfg->P              = P;
    cfg->P_diag         = P_diag;
    cfg->P_diff_cfg     = P_diff_cfg;
    cfg->diag_tail      = diag_tail;
    cfg->B              = B;
    cfg->stride         = stride;
    cfg->lat_fr         = lat_fr;
    cfg->lat_i          = lat_i;
    cfg->lat_a          = lat_a;
    cfg->trans_mode     = trans_active;
    cfg->use_fx         = (dm_kern->mode > 0) ? 1 : 0;
    cfg->fx_t0          = (dm_kern->mode > 0 && dm_kern->n_taps > 1u) ? (dm_kern->n_taps - 1u) : 0u;
    cfg->use_diff_basis = trans_active ? 1 : use_diff_basis;
    int use_diff_lo = (!trans_active && !use_diff_basis && p_diff_nmode > 0u && P_diff_cfg >= 2u);
    cfg->n_diff_eff = use_diff_lo ? ((p_diff_nmode < eff_modes) ? p_diff_nmode : eff_modes) : 0u;
    cfg->mr_on          = (p_mr_enable == 1);
    cfg->zoh_ridge      = (p_zoh_ridge != 0);
    cfg->zoh_decay      = (double) p_zoh_decay;
    cfg->oos_guard      = (p_oos_guard != 0);

    cfg->reg_raw        = (double) p_reglambda;
    cfg->reg_init       = (p_reglambda > 1.0e-9f) ? (double) p_reglambda : 1.0e-4;
    cfg->diag_reg       = (p_diagreglambda > 1.0e-8f) ? (double) p_diagreglambda : 5.0e-3;
    cfg->max_norm2      = (p_maxnorm2 > 0.1f) ? (double) p_maxnorm2 : 2.0;
    cfg->max_norm2_raw  = (double) p_maxnorm2;
    cfg->diag_max_norm2 = (p_diagmaxnorm2 > 0.1f) ? (double) p_diagmaxnorm2 : 1.35;
    cfg->max_dc         = (p_maxdcgain > 0.1f && p_maxdcgain <= 0.99995f) ? (double) p_maxdcgain
                                                                          : 0.995;
    cfg->max_dc_raw     = (double) p_maxdcgain;
    cfg->spec_off_ratio = (p_spec_off_ratio > 1.0f) ? (double) p_spec_off_ratio : 0.0;
    cfg->diff_reg       = (p_diff_reg > 1.0e-8f) ? (double) p_diff_reg : 0.05;
    cfg->diff_reg_raw   = (double) p_diff_reg;
    cfg->diff_max_norm2 = (p_diff_maxnorm2 > 1.05f) ? (double) p_diff_maxnorm2 : 4.0;
    cfg->diff_max_dc    = (p_diff_maxdcgain >= 0.90f && p_diff_maxdcgain <= 0.99995f)
                              ? (double) p_diff_maxdcgain
                              : 0.9995;
    cfg->vel_reg_mult   = (p_mr_vel_reg_mult > 0.25f) ? (double) p_mr_vel_reg_mult : 3.5;
    cfg->vel_max_norm2  = (p_mr_vel_maxnorm2 > 0.05f) ? (double) p_mr_vel_maxnorm2 : 1.0;

    cfg->phys_active         = phys_active;
    cfg->n_prior             = (double) p_n_prior;
    cfg->use_gram            = use_gram;
    cfg->gram_halflife       = (double) p_gram_halflife;
    cfg->regime_kappa        = (double) p_regime_kappa;
    cfg->regime_bw           = (double) p_regime_bw;
    cfg->regime_rlim         = (double) p_regime_rlim;
    cfg->regime_merge        = (p_regime_merge != 0);
    cfg->regime_metric_adapt = (p_regime_metric_adapt != 0);
    cfg->regime_bw_adapt     = (p_regime_bw_adapt != 0);
    cfg->regime_merge_thresh = (double) p_regime_merge_thresh;
    cfg->regime_merge_tau    = (double) p_regime_merge_tau;
    cfg->loopgain            = p_loopgain;
    cfg->frate_hz            = p_frate_hz;
}

/* ---- SHM stream ingestion, windlayers polling, and EMA publication ---- */

static IMGID try_connect_optional_stream(const char *name)
{
    IMGID img = { .ID = -1 };
    if (name[0] != '\0')
    {
        img = imgid_make_from_name(name);
        resolveIMGID(&img, ERRMODE_NULL, dcimg, dcnimg);
        if (img.ID == -1)
        {
            read_sharedmem_image(img.name, dcimg, dcnimg);
            resolveIMGID(&img, ERRMODE_NULL, dcimg, dcnimg);
        }
    }
    return img;
}

static uint32_t ingest_psol_slice(const IMGID           *imgin,
                                  EOFPF_WORKSPACE       *ws,
                                  const EOFPF_DM_KERN   *dm_kern,
                                  const EOFPF_TRANS_OPS *tops,
                                  EOFPF_TRANS_WS        *tws,
                                  uint32_t              *n_valid_io,
                                  uint64_t              *total_in_frames_io)
{
    uint32_t     NBmode  = ws->NBmode;
    uint32_t     nslice  = 1u;
    const float *src_ptr = imgin->im->array.F;
    if (imgin->md[0].naxis == 3 && imgin->md[0].size[2] == 2 && imgin->md[0].size[1] > 1)
    {
        nslice      = imgin->md[0].size[1];
        uint32_t sl = (uint32_t) (imgin->md[0].cnt1 & 1ULL);
        src_ptr     = &imgin->im->array.F[(size_t) sl * nslice * NBmode];
    }
    else if (imgin->md[0].naxis == 3)
    {
        nslice = imgin->md[0].size[2];
    }
    else if (imgin->md[0].naxis == 2)
    {
        nslice = imgin->md[0].size[1];
    }
    if (nslice > ws->max_slice_frames)
    {
        nslice = ws->max_slice_frames;
    }
    memcpy(ws->tmp_in, src_ptr, sizeof(float) * (size_t) NBmode * nslice);

    /* Skip leading dead/zero frames before loop closure */
    uint32_t first_nz = nslice;
    for (uint32_t t = 0; t < nslice; t++)
    {
        const float *row = &ws->tmp_in[(size_t) t * NBmode];
        float        e2  = 0.0f;
        uint32_t     chk = (NBmode < 16u) ? NBmode : 16u;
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

    uint32_t n_valid = *n_valid_io;
    uint32_t n_added = 0u;
    uint32_t fx_t0   = (dm_kern->mode > 0 && dm_kern->n_taps > 1u) ? (dm_kern->n_taps - 1u) : 0u;
    if (first_nz < nslice)
    {
        uint32_t n_add = nslice - first_nz;
        if (n_add >= ws->cap_train)
        {
            first_nz += (n_add - ws->cap_train);
            n_add     = ws->cap_train;
            n_valid   = 0u;
        }
        else if (n_valid + n_add > ws->cap_train)
        {
            uint32_t drop = (n_valid + n_add) - ws->cap_train;
            uint32_t keep = n_valid - drop;
            memmove(ws->hist_fm, &ws->hist_fm[(size_t) drop * NBmode],
                    sizeof(float) * (size_t) keep * NBmode);
            if (ws->hist_fx != NULL)
            {
                memmove(ws->hist_fx, &ws->hist_fx[(size_t) drop * NBmode],
                        sizeof(float) * (size_t) keep * NBmode);
            }
            if (tws != NULL && tws->hist_gx != NULL && tws->hist_gy != NULL)
            {
                memmove(tws->hist_gx, &tws->hist_gx[(size_t) drop * NBmode],
                        sizeof(float) * (size_t) keep * NBmode);
                memmove(tws->hist_gy, &tws->hist_gy[(size_t) drop * NBmode],
                        sizeof(float) * (size_t) keep * NBmode);
            }
            n_valid = keep;
        }
        uint32_t old_valid = n_valid;
        memcpy(&ws->hist_fm[(size_t) n_valid * NBmode], &ws->tmp_in[(size_t) first_nz * NBmode],
               sizeof(float) * (size_t) n_add * NBmode);
        n_valid             += n_add;
        n_added              = n_add;
        *total_in_frames_io += n_add;
        o_n_samples          = n_valid;
        o_total_frames       = *total_in_frames_io;
        if (ws->hist_fx != NULL)
        {
            uint32_t c_start = (old_valid > fx_t0) ? old_valid : fx_t0;
            if (n_valid > c_start)
            {
                eofpf_dm_kern_convolve(dm_kern, ws->hist_fm, n_valid, NBmode, c_start, n_valid,
                                       p_pflatency, ws->hist_fx);
                if (tops != NULL && tops->ready && tws != NULL && tws->hist_gx != NULL)
                {
                    eofpf_trans_apply_batch(tops, &ws->hist_fx[(size_t) c_start * NBmode],
                                            n_valid - c_start, NBmode,
                                            &tws->hist_gx[(size_t) c_start * NBmode],
                                            &tws->hist_gy[(size_t) c_start * NBmode]);
                }
            }
        }
        else if (tops != NULL && tops->ready && tws != NULL && tws->hist_gx != NULL)
        {
            eofpf_trans_apply_batch(tops, &ws->hist_fm[(size_t) old_valid * NBmode], n_add, NBmode,
                                    &tws->hist_gx[(size_t) old_valid * NBmode],
                                    &tws->hist_gy[(size_t) old_valid * NBmode]);
        }
    }
    *n_valid_io = n_valid;
    return n_added;
}

/* Read live median upstream bandwidth [Hz] from optional modalopt bw SHM stream */
static double resolve_upstream_bw_hz(IMGID *img_up_bw)
{
    double bw = (double) p_up_bw_hz;
    if (p_up_bw_stream[0] != '\0')
    {
        if (img_up_bw->ID == -1)
        {
            *img_up_bw = try_connect_optional_stream(p_up_bw_stream);
        }
        if (img_up_bw->ID != -1 && img_up_bw->im != NULL)
        {
            size_t n = (size_t) img_up_bw->md[0].nelement;
            if (n > 0u)
            {
                const float *arr = img_up_bw->im->array.F;
                double       buf[256];
                size_t       cnt  = 0u;
                size_t       step = (n > 256u) ? (n / 256u) : 1u;
                for (size_t i = 0u; i < n && cnt < 256u; i += step)
                {
                    float v = arr[i];
                    if (isfinite(v) && v >= 2.0f && v <= 500.0f)
                    {
                        buf[cnt++] = (double) v;
                    }
                }
                if (cnt >= 4u)
                {
                    qsort(buf, cnt, sizeof(double), eofpf_cmp_double_asc);
                    bw = buf[cnt / 2u];
                }
            }
        }
    }
    return bw;
}

static int poll_windlayers(IMGID               *img_wl,
                           IMGID               *img_up_bw,
                           EOFPF_PHYS_PRIOR    *phys,
                           EOFPF_TRANS_PHYS    *tphys,
                           EOFPF_GRAM_STATE    *gstate,
                           EOFPF_TRANS_GRAM    *tgram,
                           EOFPF_WORKSPACE     *ws,
                           EOFPF_TRANS_WS      *tws,
                           const EOFPF_DM_KERN *dm_kern,
                           int                  trans_active,
                           int                  use_gram,
                           uint32_t             P,
                           float                lat_fr,
                           uint32_t             lat_i,
                           uint32_t             fx_t0,
                           uint32_t            *n_valid_io,
                           uint64_t            *prev_wl_cnt_io,
                           int                 *wl_synced_io)
{
    if (img_wl->ID == -1 && p_wl_layers[0] != '\0')
    {
        *img_wl = try_connect_optional_stream(p_wl_layers);
    }
    int wind_switched_now = 0;
    if (img_wl->ID != -1 && img_wl->im != NULL)
    {
        uint64_t wl_c = img_wl->md[0].cnt0;
        if (!(*wl_synced_io) || wl_c != *prev_wl_cnt_io)
        {
            int      switched = 0;
            uint32_t w_nc     = img_wl->md[0].size[0];
            uint32_t w_nr     = (img_wl->md[0].naxis >= 2) ? img_wl->md[0].size[1] : 1u;
            float    lat_use  = (dm_kern->mode > 0) ? dm_kern->centroid : lat_fr;
            if (trans_active && tphys != NULL && tphys->ready)
            {
                double up_bw = resolve_upstream_bw_hz(img_up_bw);
                eofpf_trans_phys_set_upstream(tphys, up_bw, 1.0e-3 * (double) p_up_lat_ms);
                if (eofpf_trans_phys_update_layers(tphys, img_wl->im->array.F, w_nc, w_nr, lat_use,
                                                   p_frate_hz, &switched))
                {
                    /* Mirror wind summary onto phys so regime descriptors stay live */
                    phys->vbar_x           = tphys->vbar_x;
                    phys->vbar_y           = tphys->vbar_y;
                    phys->v_std            = tphys->v_std;
                    phys->static_frac      = tphys->static_frac;
                    phys->n_layers         = tphys->n_layers;
                    phys->has_wind_summary = 1;
                }
            }
            else if (phys->ready)
            {
                (void) eofpf_phys_update_layers(phys, img_wl->im->array.F, w_nc, w_nr, lat_use,
                                                p_frate_hz, &switched);
            }
            else
            {
                (void) eofpf_phys_parse_wind_summary(phys, img_wl->im->array.F, w_nc, w_nr,
                                                     &switched);
            }
            *wl_synced_io  = 1;
            *prev_wl_cnt_io = wl_c;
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
                        if (trans_active && tgram != NULL)
                        {
                            if (tgram->k_max <= 1u)
                            {
                                eofpf_trans_gram_discount_all(tgram, disc);
                            }
                        }
                        else if (gstate->k_max <= 1u)
                        {
                            eofpf_gram_discount_all(gstate, disc);
                        }
                    }
                    else if (*n_valid_io > P + lat_i + fx_t0 + 64u)
                    {
                        uint32_t keep = P + lat_i + fx_t0 + 64u;
                        uint32_t drop = *n_valid_io - keep;
                        memmove(ws->hist_fm, &ws->hist_fm[(size_t) drop * ws->NBmode],
                                sizeof(float) * (size_t) keep * ws->NBmode);
                        if (ws->hist_fx != NULL)
                        {
                            memmove(ws->hist_fx, &ws->hist_fx[(size_t) drop * ws->NBmode],
                                    sizeof(float) * (size_t) keep * ws->NBmode);
                        }
                        if (tws != NULL && tws->hist_gx != NULL && tws->hist_gy != NULL)
                        {
                            memmove(tws->hist_gx, &tws->hist_gx[(size_t) drop * ws->NBmode],
                                    sizeof(float) * (size_t) keep * ws->NBmode);
                            memmove(tws->hist_gy, &tws->hist_gy[(size_t) drop * ws->NBmode],
                                    sizeof(float) * (size_t) keep * ws->NBmode);
                        }
                        *n_valid_io = keep;
                        o_n_samples = keep;
                    }
                }
            }
        }
    }
    return wind_switched_now;
}

static void publish_filter_stream(PROCESSINFO *procinfo,
                                  IMGID       *img,
                                  const float *stage,
                                  size_t       n_elem,
                                  float        alpha,
                                  int          force_first_cnt0)
{
    float  beta       = 1.0f - alpha;
    float *dst        = img->im->array.F;
    img->md[0].write  = 1;
    if (alpha >= 0.9999f || (force_first_cnt0 && img->md[0].cnt0 == 0))
    {
        memcpy(dst, stage, sizeof(float) * n_elem);
    }
    else
    {
#pragma omp parallel for schedule(static)
        for (size_t idx = 0; idx < n_elem; idx++)
        {
            dst[idx] = beta * dst[idx] + alpha * stage[idx];
        }
    }
    processinfo_update_output_stream(procinfo, img->im, NULL);
}

/* ---- Block-EOF and Diagonal-Bootstrap Update Drivers ---- */

static void run_eof_update(PROCESSINFO             *procinfo,
                           const EOFPF_SOLVER_CFG  *cfg,
                           EOFPF_WORKSPACE         *ws,
                           const EOFPF_DM_KERN     *dm_kern,
                           const EOFPF_PHYS_PRIOR  *phys,
                           const EOFPF_GRAM_STATE  *gstate,
                           const RV_BW_LADDER      *bw_lad,
                           const EOFPF_REG_TRACKER *reg_trk,
                           const EOFPF_OOS_METRICS *live_oos,
                           const double             desc_now[EOFPF_REG_DIM],
                           const float             *hist_x,
                           uint32_t                 n_valid,
                           uint64_t                 avail_samples,
                           uint32_t                 eof_req,
                           int                      wind_switched_now,
                           int32_t                  cur_hist_row,
                           IMGID                   *imgoutPF,
                           IMGID                   *imgoutPFvel,
                           IMGID                   *imgreghist)
{
    uint32_t P      = cfg->P;
    uint32_t B      = cfg->B;
    uint32_t NBmode = cfg->NBmode;
    uint32_t stride = cfg->stride;
    uint32_t t0_idx = cfg->use_fx ? (cfg->fx_t0 + P - 1u) : (P - 1u);
    uint32_t t1_idx = cfg->use_fx ? n_valid : (n_valid - cfg->lat_i - 1u);
    uint32_t nrows  = (t1_idx > t0_idx) ? (t1_idx - t0_idx) : 0u;
    if (!cfg->use_gram && nrows < 32u)
    {
        return;
    }

    EOFPF_SOLVE_STATS stats;
    memset(&stats, 0, sizeof(stats));
    stats.w_eff_b0 = (double) nrows;

    uint32_t lat_vpad  = (cfg->lat_i + 2u > 3u) ? (cfg->lat_i + 2u) : 3u;
    uint32_t t1_vel    = cfg->use_fx ? ((n_valid > 2u) ? (n_valid - 2u) : 0u)
                                     : ((n_valid > lat_vpad) ? (n_valid - lat_vpad) : 0u);
    uint32_t nrows_vel = (t1_vel > t0_idx) ? (t1_vel - t0_idx) : 0u;

    memset(ws->w_stage, 0, sizeof(float) * (size_t) NBmode * stride);
    if (cfg->mr_on)
    {
        memset(ws->w_vel_stage, 0, sizeof(float) * (size_t) NBmode * stride);
    }

    uint32_t nblocks = (cfg->eff_modes + B - 1u) / B;
    for (uint32_t blk = 0; blk < nblocks; blk++)
    {
        uint32_t s0 = blk * B;
        uint32_t b  = (s0 + B <= cfg->eff_modes) ? B : (cfg->eff_modes - s0);
        uint32_t D  = P * b;

        /* Skip redundant position-space block Cholesky when solve_diff_loworder()
         * will completely overwrite this block and multi-rate velocity is not needed. */
        if (s0 + b <= cfg->n_diff_eff && !cfg->mr_on)
        {
            if (blk == 0u)
            {
                o_last_lam = (float) cfg->diff_reg;
            }
            continue;
        }

        /* Unpriored high-order blocks stay on safe diagonal AR until empirical
         * sample count reaches eof_req, preventing underdetermined N < D overfitting. */
        if (cfg->phys_active && blk >= phys->nblocks && avail_samples < (uint64_t) eof_req)
        {
            double dv_ol   = 0.0;
            double dv_zoh  = 0.0;
            double dv_pred = 0.0;
            eofpf_solve_diag_bootstrap(cfg, hist_x, ws->hist_fm, s0, s0 + b, n_valid, ws->w_stage,
                                       cfg->mr_on ? ws->w_vel_stage : NULL, &dv_ol, &dv_zoh,
                                       &dv_pred);
            if (!cfg->use_gram)
            {
                stats.sum_var_ol  += dv_ol;
                stats.sum_var_zoh += dv_zoh;
            }
            stats.sum_var_pred += dv_pred;
            continue;
        }

        double b_y2   = 0.0;
        double b_zoh2 = 0.0;
        double b_sum_y[EOFPF_MAX_BLOCK];
        double w_emp = (double) nrows;
        eofpf_assemble_block_gram(cfg, ws, gstate, bw_lad, desc_now, hist_x, blk, s0, b, t0_idx,
                                  nrows, &b_y2, &b_zoh2, b_sum_y, &w_emp, &stats);

        /* Blend windlayers Bayesian physics-Gram prior when active. */
        double prior_y2 = 0.0;
        double w_prior  = 0.0;
        if (cfg->phys_active && blk < phys->nblocks)
        {
            if (cfg->use_diff_basis && P >= 2u)
            {
                eofpf_diff_blend_phys_prior(phys, blk, P, b, w_emp, cfg->n_prior, ws->G_blk,
                                            ws->R_blk, ws->A_blk, ws->W_blk, &prior_y2, &w_prior);
            }
            else
            {
                eofpf_phys_blend_block(phys, blk, ws->G_blk, ws->R_blk, w_emp, cfg->n_prior,
                                       ws->G_blk, ws->R_blk, &prior_y2);
                w_prior = cfg->n_prior;
            }
            if (blk == 0u)
            {
                stats.w_eff_b0 = w_emp + w_prior;
            }
        }

        double tr = 0.0;
        for (uint32_t i = 0; i < D; i++)
        {
            tr += ws->G_blk[(size_t) i * D + i];
        }
        tr /= (double) D;

        uint32_t j_start = 0u;
        if (s0 < cfg->n_diff_eff)
        {
            j_start = ((cfg->n_diff_eff - s0) < b) ? (cfg->n_diff_eff - s0) : b;
        }

        double lam_rel_used = cfg->reg_init;
        double blk_mse_diff = -1.0;
        double W_tail_blk[EOFPF_MAX_BLOCK * EOFPF_MAX_ORDER];
        if (cfg->use_diff_basis && cfg->diag_tail > 0u)
        {
            memset(W_tail_blk, 0, sizeof(double) * (size_t) b * cfg->diag_tail);
        }

        if (cfg->use_diff_basis)
        {
            uint32_t max_trows =
                (cfg->use_gram && gstate->k_used > 1u) ? reg_trk->frames_in_reg : 8192u;
            uint32_t tail_eff =
                (cfg->diag_tail > 0u && max_trows >= 2048u) ? cfg->diag_tail : 0u;
            int solved = eofpf_solve_unified_diff_block(
                cfg, ws->G_blk, ws->R_blk, P, b, tail_eff, hist_x, ws->hist_fm, cfg->use_fx,
                cfg->fx_t0, NBmode, s0, n_valid, max_trows, cfg->lat_i, cfg->lat_a, w_emp,
                w_emp + w_prior, cfg->reg_init, cfg->max_norm2, cfg->max_dc, ws->W_blk,
                (tail_eff > 0u) ? W_tail_blk : NULL, &lam_rel_used, &blk_mse_diff);
            if (!solved)
            {
                memset(ws->W_blk, 0, sizeof(double) * (size_t) D * b);
            }
        }
        else
        {
            (void) eofpf_solve_pos_block(cfg, ws, b, j_start, tr, w_emp, w_prior, &lam_rel_used);
        }
        if (blk == 0u)
        {
            o_last_lam = (float) lam_rel_used;
        }

        eofpf_accum_block_residual_and_pack(cfg, ws, hist_x, s0, b, j_start, t0_idx, nrows, b_y2,
                                            b_zoh2, b_sum_y, prior_y2, w_emp, w_prior, blk_mse_diff,
                                            (cfg->use_diff_basis && cfg->diag_tail > 0u)
                                                ? W_tail_blk
                                                : NULL,
                                            &stats);

        if (cfg->mr_on)
        {
            eofpf_solve_vel_block(cfg, ws, hist_x, s0, b, n_valid, t0_idx, nrows_vel, lam_rel_used,
                                  &stats.sum_var_vel);
        }
    }

    if (cfg->n_diff_eff > 0u)
    {
        eofpf_solve_diff_loworder(cfg, hist_x, ws->hist_fm, cfg->n_diff_eff, n_valid, 1,
                                  ws->w_stage, cfg->use_gram ? NULL : &stats.sum_var_ol,
                                  cfg->use_gram ? NULL : &stats.sum_var_zoh, &stats.sum_var_pred,
                                  &stats.sum_e_tot, &stats.sum_e_off);
    }

    float alpha        = 1.0f;
    int   skip_publish = eofpf_check_publish_guard(cfg, ws, dm_kern, live_oos, o_n_updates,
                                                   wind_switched_now, &alpha, &o_oos_rejects);
    if (!skip_publish)
    {
        size_t n_elem = (size_t) NBmode * stride;
        if (cfg->mr_on)
        {
            publish_filter_stream(procinfo, imgoutPFvel, ws->w_vel_stage, n_elem, alpha, 1);
            o_mr_vel_rms = (float) sqrt(stats.sum_var_vel);
        }
        publish_filter_stream(procinfo, imgoutPF, ws->w_stage, n_elem, alpha, 0);

        o_n_updates++;
        o_n_eof_updates++;
        o_eof_active   = 2u;
        o_eff_samples  = (float) stats.w_eff_b0;
        o_rms_ol       = (float) sqrt(stats.sum_var_ol);
        o_rms_zoh      = (float) sqrt(stats.sum_var_zoh);
        o_rms_pred     = (float) sqrt(stats.sum_var_pred);
        o_var_red_pct  = (stats.sum_var_zoh > 1.0e-24)
                             ? (float) ((1.0 - stats.sum_var_pred / stats.sum_var_zoh) * 100.0)
                             : 0.0f;
        o_offdiag_frac = (stats.sum_e_tot > 1.0e-24)
                             ? (float) (stats.sum_e_off / stats.sum_e_tot)
                             : 0.0f;
        if (cur_hist_row >= 0 && imgreghist->ID != -1 && imgreghist->im != NULL)
        {
            size_t h_off = (size_t) cur_hist_row * EOFPF_REGHIST_COLS;
            float *hrow  = &imgreghist->im->array.F[h_off];
            hrow[1]      = (float) o_eof_active;
            hrow[10]     = o_n_prior_eff;
            hrow[12]     = o_var_red_pct;
        }
    }
}

static void run_trans_eof_update(PROCESSINFO             *procinfo,
                                 const EOFPF_SOLVER_CFG  *cfg,
                                 EOFPF_WORKSPACE         *ws,
                                 const EOFPF_TRANS_OPS   *tops,
                                 EOFPF_TRANS_WS          *tws,
                                 const EOFPF_TRANS_GRAM  *tgram,
                                 EOFPF_TRANS_PHYS        *tphys,
                                 const EOFPF_DM_KERN     *dm_kern,
                                 const EOFPF_OOS_METRICS *live_oos,
                                 const double             desc_now[EOFPF_REG_DIM],
                                 const float             *hist_x,
                                 uint32_t                 n_valid,
                                 uint32_t                 n_added,
                                 int                      wind_switched_now,
                                 int32_t                  cur_hist_row,
                                 IMGID                   *imgoutPF,
                                 IMGID                   *imgoutPFlo,
                                 IMGID                   *imgoutPFvel,
                                 IMGID                   *imgreghist)
{
    EOFPF_SOLVE_STATS stats;
    memset(&stats, 0, sizeof(stats));

    uint32_t n_lo_eff  = (imgoutPFlo != NULL && imgoutPFlo->ID != -1 && tws->n_lo >= 2u) ? tws->n_lo
                                                                                         : 0u;
    double   lo_perp   = (p_trans_lo_perp >= 1.0f) ? (double) p_trans_lo_perp : 1.0;
    float   *w_vel_dst = (cfg->mr_on && imgoutPFvel != NULL && imgoutPFvel->ID != -1)
                             ? ws->w_vel_stage
                             : NULL;

    if (!eofpf_trans_solve_all(cfg, ws, tops, tws, tgram, tphys, desc_now, hist_x, n_valid, n_added,
                               lo_perp, ws->w_stage, (n_lo_eff >= 2u) ? tws->w_lo_stage : NULL,
                               w_vel_dst, &stats))
    {
        return;
    }
    o_last_lam    = stats.last_lam;
    o_n_prior_eff = (float) stats.n_prior_eff;
    if (tphys != NULL && tphys->has_layers && p_n_prior > 0.0f)
    {
        o_phys_active = 1u;
    }

    float alpha        = 1.0f;
    int   skip_publish = eofpf_trans_check_publish_guard(cfg, ws, tops, tws, dm_kern, live_oos,
                                                         n_lo_eff, o_n_updates, wind_switched_now,
                                                         &alpha, &o_oos_rejects);
    if (!skip_publish)
    {
        size_t n_elem = (size_t) cfg->NBmode * cfg->stride;
        if (w_vel_dst != NULL)
        {
            publish_filter_stream(procinfo, imgoutPFvel, ws->w_vel_stage, n_elem, alpha, 1);
            o_mr_vel_rms = (float) sqrt(stats.sum_var_vel);
        }
        if (n_lo_eff >= 2u && imgoutPFlo != NULL && imgoutPFlo->ID != -1)
        {
            size_t n_lo_elem = (size_t) n_lo_eff * n_lo_eff * cfg->P;
            publish_filter_stream(procinfo, imgoutPFlo, tws->w_lo_stage, n_lo_elem, alpha, 0);
        }
        publish_filter_stream(procinfo, imgoutPF, ws->w_stage, n_elem, alpha, 0);

        o_n_updates++;
        o_n_eof_updates++;
        o_eof_active   = 2u;
        o_eff_samples  = (float) stats.w_eff_b0;
        o_rms_ol       = (float) sqrt(stats.sum_var_ol);
        o_rms_zoh      = (float) sqrt(stats.sum_var_zoh);
        o_rms_pred     = (float) sqrt(stats.sum_var_pred);
        o_var_red_pct  = (stats.sum_var_zoh > 1.0e-24)
                             ? (float) ((1.0 - stats.sum_var_pred / stats.sum_var_zoh) * 100.0)
                             : 0.0f;
        o_offdiag_frac = (stats.sum_e_tot > 1.0e-24)
                             ? (float) (stats.sum_e_off / stats.sum_e_tot)
                             : 0.0f;
        if (cur_hist_row >= 0 && imgreghist->ID != -1 && imgreghist->im != NULL)
        {
            size_t h_off = (size_t) cur_hist_row * EOFPF_REGHIST_COLS;
            float *hrow  = &imgreghist->im->array.F[h_off];
            hrow[1]      = (float) o_eof_active;
            hrow[10]     = o_n_prior_eff;
            hrow[12]     = o_var_red_pct;
        }
    }
}

static void run_diag_update(PROCESSINFO            *procinfo,
                            const EOFPF_SOLVER_CFG *cfg,
                            EOFPF_WORKSPACE        *ws,
                            const float            *hist_x,
                            uint32_t                n_valid,
                            int32_t                 cur_hist_row,
                            IMGID                  *imgoutPF,
                            IMGID                  *imgoutPFvel,
                            IMGID                  *imgreghist)
{
    double sum_var_ol   = 0.0;
    double sum_var_zoh  = 0.0;
    double sum_var_pred = 0.0;
    size_t n_elem       = (size_t) cfg->NBmode * cfg->stride;

    memset(ws->w_stage, 0, sizeof(float) * n_elem);
    if (cfg->mr_on)
    {
        memset(ws->w_vel_stage, 0, sizeof(float) * n_elem);
    }
    if (cfg->n_diff_eff < cfg->eff_modes)
    {
        eofpf_solve_diag_bootstrap(cfg, hist_x, ws->hist_fm, cfg->n_diff_eff, cfg->eff_modes,
                                   n_valid, ws->w_stage, cfg->mr_on ? ws->w_vel_stage : NULL,
                                   &sum_var_ol, &sum_var_zoh, &sum_var_pred);
    }
    if (cfg->n_diff_eff > 0u)
    {
        eofpf_solve_diff_loworder(cfg, hist_x, ws->hist_fm, cfg->n_diff_eff, n_valid, 0,
                                  ws->w_stage, &sum_var_ol, &sum_var_zoh, &sum_var_pred, NULL,
                                  NULL);
    }

    float alpha = (o_n_updates == 0u) ? 1.0f : 0.30f;
    if (cfg->mr_on)
    {
        publish_filter_stream(procinfo, imgoutPFvel, ws->w_vel_stage, n_elem, alpha, 1);
    }
    publish_filter_stream(procinfo, imgoutPF, ws->w_stage, n_elem, alpha, 0);

    o_n_updates++;
    o_eof_active   = 1u;
    o_eff_samples  = (float) n_valid;
    o_rms_ol       = (float) sqrt(sum_var_ol);
    o_rms_zoh      = (float) sqrt(sum_var_zoh);
    o_rms_pred     = (float) sqrt(sum_var_pred);
    o_var_red_pct  = (sum_var_zoh > 1.0e-24)
                         ? (float) ((1.0 - sum_var_pred / sum_var_zoh) * 100.0)
                         : 0.0f;
    o_offdiag_frac = 0.0f;
    if (cur_hist_row >= 0 && imgreghist->ID != -1 && imgreghist->im != NULL)
    {
        float *hrow = &imgreghist->im->array.F[(size_t) cur_hist_row * EOFPF_REGHIST_COLS];
        hrow[1]     = (float) o_eof_active;
        hrow[12]    = o_var_red_pct;
    }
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
    if (NBmode == 0u)
    {
        return RETURN_FAILURE;
    }

    uint32_t P = p_pforder;
    if (P < 1u)
    {
        P = 1u;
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

    uint32_t P_diff_cfg = 0u;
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
    if (B < 1u)
    {
        B = 1u;
    }
    if (B > EOFPF_MAX_BLOCK)
    {
        B = EOFPF_MAX_BLOCK;
    }
    if (B > NBmode)
    {
        B = NBmode;
    }

    uint32_t cap_train = (p_nbtrain >= 128u) ? p_nbtrain : 16384u;
    if (cap_train > 65536u)
    {
        cap_train = 65536u;
    }

    uint32_t eff_modes_init = (p_nbmodemax < NBmode) ? p_nbmodemax : NBmode;

    /* Optional block-free [Self, Dx, Dy] analytically continued translation mode */
    int trans_req = (p_trans_mode != 0);
    if (!trans_req)
    {
        const char *env_tr = getenv("CACAO_PF_TRANS");
        if (env_tr != NULL &&
            (strcmp(env_tr, "1") == 0 || strcmp(env_tr, "ON") == 0 || strcmp(env_tr, "on") == 0))
        {
            trans_req = 1;
        }
    }
    EOFPF_TRANS_OPS tops;
    memset(&tops, 0, sizeof(tops));
    int trans_active = 0;
    if (trans_req)
    {
        int loaded = 0;
        if (p_trans_ops[0] != '\0')
        {
            loaded = (eofpf_trans_load_fits(&tops, p_trans_ops, NBmode) > 0);
        }
        if (!loaded && p_dmmodes[0] != '\0')
        {
            if (eofpf_trans_build_from_dmmodes(&tops, p_dmmodes, p_trans_dmmask, NBmode, p_trans_k,
                                               p_pup_diam, p_dm_dx, p_l0_m) > 0)
            {
                loaded = 1;
                if (p_trans_ops[0] != '\0')
                {
                    (void) eofpf_trans_save_fits(&tops, p_trans_ops);
                }
            }
        }
        if (loaded && tops.ready)
        {
            trans_active = 1;
            /* Legacy diff_nmode/diff_order split does not apply in translation mode */
            P_diff_cfg = 0u;
            P_diag     = (p_diagorder >= P) ? p_diagorder : P;
            if (P_diag > EOFPF_MAX_ORDER)
            {
                P_diag = EOFPF_MAX_ORDER;
            }
            diag_tail = P_diag - P;
        }
        else
        {
            fprintf(stderr,
                    "[mkEOFPF] WARNING: .trans_mode=ON requested but neither .trans_ops nor "
                    ".dmmodes could build (Dx,Dy); falling back to block-EOF\n");
        }
    }

    uint32_t n_lo_eff = 0u;
    if (trans_active && p_trans_nlo >= 2u)
    {
        n_lo_eff = p_trans_nlo;
        if (n_lo_eff > EOFPF_TRANS_MAX_NLO)
        {
            n_lo_eff = EOFPF_TRANS_MAX_NLO;
        }
        if (n_lo_eff > eff_modes_init)
        {
            n_lo_eff = eff_modes_init;
        }
        if (n_lo_eff < 2u)
        {
            n_lo_eff = 0u;
        }
    }

    uint32_t stride   = trans_active ? (3u * P + diag_tail) : (P * B + diag_tail);
    IMGID    imgoutPF = stream_connect_create_2Df32(p_outPF, stride, NBmode);

    IMGID imgoutPFtrans = { .ID = -1 };
    IMGID imgoutPFlo    = { .ID = -1 };
    if (trans_active)
    {
        char trans_name[FUNCTION_PARAMETER_STRMAXLEN + 16];
        snprintf(trans_name, sizeof(trans_name), "%s_trans", p_outPF);
        imgoutPFtrans = stream_connect_create_3Df32(trans_name, tops.K, tops.n_modes, 3u);
        if (imgoutPFtrans.ID != -1 && imgoutPFtrans.im != NULL)
        {
            imgoutPFtrans.md[0].write = 1;
            eofpf_trans_to_shm_array(&tops, imgoutPFtrans.im->array.F);
            ImageStreamIO_UpdateIm(imgoutPFtrans.im);
        }
        if (n_lo_eff >= 2u)
        {
            char lo_name[FUNCTION_PARAMETER_STRMAXLEN + 16];
            snprintf(lo_name, sizeof(lo_name), "%s_lo", p_outPF);
            imgoutPFlo = stream_connect_create_2Df32(lo_name, n_lo_eff * P, n_lo_eff);
            if (imgoutPFlo.ID != -1 && imgoutPFlo.im != NULL)
            {
                memset(imgoutPFlo.im->array.F, 0,
                       sizeof(float) * (size_t) n_lo_eff * n_lo_eff * P);
            }
        }
    }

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
        memset(imgxfer.im->array.F, 0, sizeof(float) * (size_t) EOFPF_REG_MAX_K * EOFPF_REG_MAX_K);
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

    uint32_t max_slice_frames = 1u;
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
    EOFPF_TRANS_PHYS tphys;
    memset(&tphys, 0, sizeof(tphys));
    if (trans_active && p_dmmodes[0] != '\0' && p_n_prior > 0.0f)
    {
        if (eofpf_trans_phys_init(&tphys, p_dmmodes, p_trans_dmmask, eff_modes_init, P, p_pup_diam,
                                  p_dm_dx, p_l0_m) > 0)
        {
            eofpf_trans_phys_set_upstream(&tphys, (double) p_up_bw_hz,
                                          1.0e-3 * (double) p_up_lat_ms);
        }
    }
    else if (!trans_active && p_dmmodes[0] != '\0' && p_wl_layers[0] != '\0')
    {
        (void) eofpf_phys_init(&phys, p_dmmodes, eff_modes_init, B, P, p_pup_diam, p_dm_dx, p_l0_m);
    }

    IMGID img_wl    = try_connect_optional_stream(p_wl_layers);
    IMGID img_reg   = try_connect_optional_stream(p_regime_in);
    IMGID img_up_bw = try_connect_optional_stream(p_up_bw_stream);

    int              use_gram = (p_gram_halflife > 0.0f) || (p_regime_kmax > 0u);
    EOFPF_GRAM_STATE gstate;
    EOFPF_TRANS_GRAM tgram;
    RV_BW_LADDER     reg_bw_lad;
    memset(&gstate, 0, sizeof(gstate));
    memset(&tgram, 0, sizeof(tgram));
    rv_bw_ladder_init(&reg_bw_lad, 0.90);
    if (use_gram)
    {
        uint32_t kmax                  = (p_regime_kmax > 1u) ? p_regime_kmax : 1u;
        double   init_sc[EOFPF_REG_DIM] = { (double) p_regime_s0, (double) p_regime_s1,
                                            (double) p_regime_s2, (double) p_regime_s3 };
        if (trans_active)
        {
            if (eofpf_trans_gram_init(&tgram, eff_modes_init, P, n_lo_eff, kmax) != 0)
            {
                use_gram = 0;
            }
            else
            {
                eofpf_trans_gram_set_scales(&tgram, init_sc);
            }
        }
        else if (eofpf_gram_init(&gstate, eff_modes_init, B, P, kmax) != 0)
        {
            use_gram = 0;
        }
        else
        {
            eofpf_gram_set_scales(&gstate, init_sc);
        }
    }

    EOFPF_TRANS_WS tws;
    memset(&tws, 0, sizeof(tws));
    if (trans_active)
    {
        if (eofpf_trans_ws_alloc(&tws, cap_train, NBmode, eff_modes_init, P, n_lo_eff) != 0)
        {
            if (img_wl.ID != -1)
            {
                imgid_free(&img_wl);
            }
            if (img_reg.ID != -1)
            {
                imgid_free(&img_reg);
            }
            if (img_up_bw.ID != -1)
            {
                imgid_free(&img_up_bw);
            }
            eofpf_trans_gram_free(&tgram);
            eofpf_trans_phys_free(&tphys);
            eofpf_trans_free(&tops);
            eofpf_dm_kern_free(&dm_kern);
            return RETURN_FAILURE;
        }
    }

    EOFPF_WORKSPACE ws;
    if (!workspace_alloc(&ws, cap_train, max_slice_frames, NBmode, stride, P,
                         trans_active ? 1u : B, (dm_kern.mode > 0)))
    {
        if (img_wl.ID != -1)
        {
            imgid_free(&img_wl);
        }
        if (img_reg.ID != -1)
        {
            imgid_free(&img_reg);
        }
        eofpf_trans_ws_free(&tws);
        eofpf_trans_gram_free(&tgram);
        eofpf_trans_phys_free(&tphys);
        eofpf_trans_free(&tops);
        eofpf_gram_free(&gstate);
        eofpf_phys_free(&phys);
        eofpf_dm_kern_free(&dm_kern);
        return RETURN_FAILURE;
    }

    uint32_t          n_valid         = 0u;
    uint32_t          bufs_since_ef   = 0u;
    uint64_t          total_in_frames = 0u;
    uint32_t          reghist_cnt     = 0u;
    uint64_t          prev_wl_cnt     = 0u;
    int               wl_synced       = 0;
    EOFPF_REG_TRACKER reg_trk;
    memset(&reg_trk, 0, sizeof(reg_trk));
    reg_trk.regime_cur_k   = -1;
    reg_trk.prev_reg_k     = -1;
    reg_trk.regime_eff_bw  = p_regime_bw;
    reg_trk.regime_best_mr = -1.0f;

    MILK_PROCINFO_INIT(self)

    /* Initialize run-scoped FPS outputs after MILK_PROCINFO_INIT(), which
     * resyncs all FPS entries (including outputs) back into module variables. */
    o_n_updates      = 0;
    o_n_eof_updates  = 0;
    o_eof_active     = 0;
    o_trans_active   = trans_active ? 1u : 0u;
    o_n_samples      = 0;
    o_eff_samples    = 0.0f;
    o_phys_active    = 0;
    o_n_prior_eff    = 0.0f;
    o_fx_active      = (dm_kern.mode > 0) ? 1u : 0u;
    o_regime_k       = 0;
    o_regime_cur_k   = -1;
    o_regime_merges  = 0;
    o_regime_eff_bw  = use_gram ? p_regime_bw : 0.0f;
    o_regime_best_mr = use_gram ? -1.0f : 0.0f;
    o_regime_k5      = 0;
    o_wl_switches    = 0;
    o_rms_ol         = 0.0f;
    o_rms_zoh        = 0.0f;
    o_rms_pred       = 0.0f;
    o_var_red_pct    = 0.0f;
    o_offdiag_frac   = 0.0f;
    o_last_lam       = 0.0f;
    o_rms_zoh_oos    = 0.0f;
    o_rms_pred_oos   = 0.0f;
    o_var_red_oos    = 0.0f;
    o_overfit_ratio  = 0.0f;
    o_oos_rho_d_b0   = 0.0f;
    o_mr_vel_rms     = 0.0f;
    o_oos_rejects    = 0;
    o_total_frames   = 0;
    o_reghist_rows   = 0;
    if (dcfpsptr != NULL)
    {
        fpsresync_modvar_to_fps(dcfpsptr, dcfpsbindings, dcfpsnbindings);
    }

    MILK_PROCINFO_LOOPSTART(self)
    {
        /* 1. Snapshot incoming double-buffered PSOL telemetry slice */
        uint32_t n_added = ingest_psol_slice(&imgin, &ws, &dm_kern,
                                             trans_active ? &tops : NULL,
                                             trans_active ? &tws : NULL, &n_valid,
                                             &total_in_frames);

        /* 1b. Poll live wl_layers SHM for windlayers physics-Gram prior & wind switches */
        float    lat_fr_now = (p_pflatency >= 0.05f && p_pflatency <= 24.0f) ? p_pflatency : 2.4f;
        uint32_t lat_i_now  = (uint32_t) lat_fr_now;
        uint32_t fx_t0_now  = (dm_kern.mode > 0 && dm_kern.n_taps > 1u) ? (dm_kern.n_taps - 1u)
                                                                        : 0u;
        int wind_switched_now = poll_windlayers(&img_wl, &img_up_bw, &phys,
                                                trans_active ? &tphys : NULL, &gstate,
                                                trans_active ? &tgram : NULL, &ws,
                                                trans_active ? &tws : NULL, &dm_kern, trans_active,
                                                use_gram, P, lat_fr_now, lat_i_now, fx_t0_now,
                                                &n_valid, &prev_wl_cnt, &wl_synced);
        if (trans_active && tphys.ready && !tphys.has_wl_layers)
        {
            double up_bw = resolve_upstream_bw_hz(&img_up_bw);
            eofpf_trans_phys_set_upstream(&tphys, up_bw, 1.0e-3 * (double) p_up_lat_ms);
        }
        o_phys_active = ((trans_active ? tphys.has_layers : phys.has_layers) && p_n_prior > 0.0f)
                            ? 1u
                            : 0u;

        EOFPF_SOLVER_CFG cfg;
        snapshot_solver_cfg(&cfg, NBmode, P, P_diag, P_diff_cfg, diag_tail, B, stride,
                            trans_active, use_diff_basis, use_gram, &gstate, &tgram, &dm_kern,
                            (int) o_phys_active);
        uint32_t upd_per = (p_updateperiod >= 1u) ? p_updateperiod : 1u;

        double act_shift_fac = 0.0;
        if (p_regime_act_scale != 0)
        {
            double tau_s = ((double) cfg.lat_i + cfg.lat_a) / fmax((double) p_frate_hz, 1.0);
            double d_act = (phys.dx > 1.0e-4)
                               ? phys.dx
                               : ((p_dm_dx > 1.0e-4f)
                                      ? (double) p_dm_dx
                                      : ((double) p_pup_diam /
                                         fmax(sqrt(4.0 * (double) cfg.eff_modes / 3.14159265),
                                              8.0)));
            act_shift_fac = tau_s / fmax(d_act, 1.0e-4);
        }

        double       desc_now[EOFPF_REG_DIM];
        const float *ext_reg_arr =
            (img_reg.ID != -1 && img_reg.im != NULL) ? img_reg.im->array.F : NULL;
        uint32_t ext_reg_len =
            (img_reg.ID != -1 && img_reg.im != NULL) ? img_reg.md[0].size[0] : 0u;
        eofpf_compute_chunk_descriptor(ws.hist_fm, NBmode, cfg.eff_modes, n_valid, n_added, &phys,
                                       ext_reg_arr, ext_reg_len, act_shift_fac, desc_now);
        uint8_t cur_desc_mode = (ext_reg_arr != NULL)
                                    ? 2u
                                    : ((phys.has_layers || phys.has_wind_summary) ? 1u : 0u);

        uint32_t diag_req = (p_diagminsamples >= P_diag + cfg.lat_i + cfg.fx_t0 + 16u)
                                ? p_diagminsamples
                                : (P_diag + cfg.lat_i + cfg.fx_t0 + 16u);
        uint32_t eof_req  = (p_minsamples >= P + cfg.lat_i + cfg.fx_t0 + 64u)
                                ? p_minsamples
                                : (P + cfg.lat_i + cfg.fx_t0 + 64u);

        const float *hist_x = cfg.use_fx ? ws.hist_fx : ws.hist_fm;

        /* 1c. Strictly out-of-sample evaluation of existing published filter */
        EOFPF_OOS_METRICS live_oos;
        memset(&live_oos, 0, sizeof(live_oos));
        if (o_n_updates > 0u)
        {
            int oos_ok = 0;
            if (trans_active)
            {
                const float *cur_lo =
                    (imgoutPFlo.ID != -1 && imgoutPFlo.im != NULL && imgoutPFlo.md[0].cnt0 > 0)
                        ? imgoutPFlo.im->array.F
                        : NULL;
                oos_ok = eofpf_trans_eval_live_oos(&cfg, &ws, &tops, &tws, &dm_kern,
                                                   imgoutPF.im->array.F, cur_lo, n_lo_eff,
                                                   o_eof_active, n_valid, n_added, o_rms_pred,
                                                   &live_oos);
            }
            else
            {
                oos_ok = eofpf_eval_live_oos(&cfg, &ws, &dm_kern, imgoutPF.im->array.F,
                                             o_eof_active, n_valid, n_added, o_rms_pred, &live_oos);
            }
            if (oos_ok)
            {
                o_rms_zoh_oos   = live_oos.rms_zoh;
                o_rms_pred_oos  = live_oos.rms_pred;
                o_var_red_oos   = live_oos.var_red_pct;
                o_overfit_ratio = live_oos.overfit_ratio;
                if (!cfg.use_fx)
                {
                    o_oos_rho_d_b0 = live_oos.rho_d_b0;
                }
            }
        }

        /* 2. Incremental extended-memory / regime-weighted chunk-Gram accumulation */
        if (cfg.use_gram && n_added > 0u)
        {
            if (trans_active)
            {
                eofpf_trans_ingest_chunk(&cfg, &ws, &tws, &tgram, hist_x, n_valid, n_added,
                                         desc_now, cur_desc_mode, total_in_frames, &reg_trk);
                o_regime_k       = reg_trk.regime_k;
                o_regime_cur_k   = reg_trk.regime_cur_k;
                o_regime_merges  = reg_trk.regime_merges;
                o_regime_eff_bw  = reg_trk.regime_eff_bw;
                o_regime_best_mr = reg_trk.regime_best_mr;
                o_regime_k5      = reg_trk.regime_k5;
            }
            else
            {
                float xfer_tmp[EOFPF_REG_MAX_K * EOFPF_REG_MAX_K];
                int   xfer_updated = 0;
                eofpf_ingest_chunk_gram(&cfg, &ws, &gstate, &reg_bw_lad, hist_x, n_valid, n_added,
                                        desc_now, cur_desc_mode, total_in_frames,
                                        wind_switched_now,
                                        (imgxfer.ID != -1 && imgxfer.im != NULL) ? xfer_tmp : NULL,
                                        &xfer_updated, &reg_trk);
                if (xfer_updated && imgxfer.ID != -1 && imgxfer.im != NULL)
                {
                    imgxfer.md[0].write = 1;
                    memcpy(imgxfer.im->array.F, xfer_tmp, sizeof(xfer_tmp));
                    processinfo_update_output_stream(processinfo, imgxfer.im, NULL);
                }
                o_regime_k       = reg_trk.regime_k;
                o_regime_cur_k   = reg_trk.regime_cur_k;
                o_regime_merges  = reg_trk.regime_merges;
                o_regime_eff_bw  = reg_trk.regime_eff_bw;
                o_regime_best_mr = reg_trk.regime_best_mr;
                o_regime_k5      = reg_trk.regime_k5;
            }
        }

        /* 2b. Publish live EOF/MEM + EOF/REG anchor table & append chunk-resolution history row */
        int32_t cur_hist_row = -1;
        if (n_added > 0u)
        {
            float *regtbl_arr  = (imgregtbl.ID != -1 && imgregtbl.im != NULL)
                                     ? imgregtbl.im->array.F
                                     : NULL;
            float *reghist_arr = (imgreghist.ID != -1 && imgreghist.im != NULL)
                                     ? imgreghist.im->array.F
                                     : NULL;
            if (regtbl_arr != NULL)
            {
                imgregtbl.md[0].write = 1;
            }
            if (reghist_arr != NULL)
            {
                imgreghist.md[0].write = 1;
            }
            if (trans_active)
            {
                cur_hist_row = eofpf_trans_update_regime_tables(
                    &cfg, &tgram, desc_now, cur_desc_mode, n_valid, total_in_frames, o_eof_active,
                    o_n_prior_eff, o_var_red_pct, o_var_red_oos, o_overfit_ratio, o_wl_switches,
                    regtbl_arr, reghist_arr, &reghist_cnt);
            }
            else
            {
                cur_hist_row = eofpf_update_regime_tables(
                    &cfg, &gstate, &reg_bw_lad, desc_now, cur_desc_mode, n_valid, total_in_frames,
                    o_eof_active, o_var_red_pct, o_var_red_oos, o_overfit_ratio, o_wl_switches,
                    regtbl_arr, reghist_arr, &reghist_cnt);
            }
            if (regtbl_arr != NULL)
            {
                imgregtbl.md[0].cnt0++;
                imgregtbl.md[0].write = 0;
            }
            if (reghist_arr != NULL)
            {
                imgreghist.md[0].cnt0  = reghist_cnt;
                imgreghist.md[0].write = 0;
                o_reghist_rows         = reghist_cnt;
            }
        }

        /* 3. Dispatch cross-mode EOF update or cold-start diagonal AR bootstrap */
        uint32_t P_eof_need =
            (!trans_active && (cfg.n_diff_eff > 0u || use_diff_basis) && P_diff_cfg > P)
                ? P_diff_cfg
                : P;
        uint64_t avail_samples = cfg.use_gram ? reg_trk.total_g_rows : (uint64_t) n_valid;
        uint32_t phys_min_req  = P_eof_need + cfg.lat_i + cfg.fx_t0 + 64u;
        uint32_t trans_min_req = 12u * (3u * P);
        if (trans_min_req < phys_min_req)
        {
            trans_min_req = phys_min_req;
        }
        if (trans_min_req < diag_req)
        {
            trans_min_req = diag_req;
        }
        if (trans_min_req > eof_req)
        {
            trans_min_req = eof_req;
        }
        uint32_t eof_need =
            cfg.phys_active ? phys_min_req : (trans_active ? trans_min_req : eof_req);
        int do_eof = (avail_samples >= (uint64_t) eof_need) &&
                                 (n_valid > P_eof_need + cfg.lat_i + cfg.fx_t0 + 16u) &&
                                 (trans_active || B > 1u);
        int      do_diag       = (!do_eof) && (n_valid >= diag_req) &&
                                 (n_valid > P_diag + cfg.lat_i + cfg.fx_t0 + 4u);

        if (do_eof)
        {
            uint32_t eff_upd = (o_n_eof_updates < 3u && upd_per > 2u) ? 2u : upd_per;
            bufs_since_ef++;
            if (!wind_switched_now && o_n_eof_updates > 0u && bufs_since_ef < eff_upd)
            {
                continue;
            }
            bufs_since_ef = 0u;

            if (trans_active)
            {
                run_trans_eof_update(processinfo, &cfg, &ws, &tops, &tws, &tgram,
                                     tphys.ready ? &tphys : NULL, &dm_kern, &live_oos, desc_now,
                                     hist_x, n_valid, n_added, wind_switched_now, cur_hist_row,
                                     &imgoutPF, &imgoutPFlo, &imgoutPFvel, &imgreghist);
            }
            else
            {
                run_eof_update(processinfo, &cfg, &ws, &dm_kern, &phys, &gstate, &reg_bw_lad,
                               &reg_trk, &live_oos, desc_now, hist_x, n_valid, avail_samples,
                               eof_req, wind_switched_now, cur_hist_row, &imgoutPF, &imgoutPFvel,
                               &imgreghist);
            }
        }
        else if (do_diag)
        {
            run_diag_update(processinfo, &cfg, &ws, hist_x, n_valid, cur_hist_row, &imgoutPF,
                            &imgoutPFvel, &imgreghist);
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
    if (img_up_bw.ID != -1)
    {
        imgid_free(&img_up_bw);
    }
    eofpf_trans_ws_free(&tws);
    eofpf_trans_gram_free(&tgram);
    eofpf_trans_phys_free(&tphys);
    eofpf_trans_free(&tops);
    eofpf_gram_free(&gstate);
    eofpf_phys_free(&phys);
    eofpf_dm_kern_free(&dm_kern);
    workspace_free(&ws);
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
