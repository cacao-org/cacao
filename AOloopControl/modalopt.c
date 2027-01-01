// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    modalopt.c
 * @brief   Online per-mode leaky-integrator (gain, leak) autotuner via Parseval Multi-Res PSD
 *
 * Subscribes asynchronously to double-buffered pseudo-open-loop telemetry produced by
 * cacao-fpsexec-mfilt (aol<N>_modevalOL_buff) and optional closed-loop WFS residuals
 * (aol<N>_modevalWFS_buff), optical gain (aol<N>_og_smooth / aol<N>_mWFSfact), and clipping
 * telemetry (aol<N>_mlimitcntfrac).
 *
 * Numerical stages live in sibling units (all SHM-free pure C):
 *   - modalopt_plant.c    : FFT/median, CFITSIO FIR kernel, Nyquist grid, freq geom, state alloc
 *   - modalopt_psd.c      : Stages 1–5b (decimated rings, 2-band Welch PSD, ringing, change det)
 *   - modalopt_cost.c     : Stages 6–7 (SGEMM costs, FIR refinement, PF prior, 48-bin radial EB)
 *   - modalopt_select.c   : Stages 8–9 (Wiener/Fisher DC bounds, target selection, EMA smoothing)
 *   - modalopt_diag_rot.c : Stage 10a combined diagnostics + rotated-basis CMODES (.inQ) solver
 */

// MILK_CMAKE_REQUEST_BLAS
// MILK_CMAKE_REQUEST_CFITSIO

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "milk_runnable.h"
#include "libmilkcommon/milk_shm_seqlock.h"
#include "COREMOD_memory/COREMOD_memory.h"
#include "processinfo.h"

#include "AOloopControl.h"
#include "AOloopControl/modalopt_internal.h"

/* ================================================================
 * 1.  LOCAL PARAMETER VARIABLES
 * ============================================================= */

static uint64_t p_loopindex                               = 0;
static char     p_inol[FUNCTION_PARAMETER_STRMAXLEN]      = "aol0_modevalOL_buff";
static char     p_inwfs[FUNCTION_PARAMETER_STRMAXLEN]     = "aol0_modevalWFS_buff";
static char     p_inog[FUNCTION_PARAMETER_STRMAXLEN]      = "";
static char     p_inmwfs[FUNCTION_PARAMETER_STRMAXLEN]    = "";
static char     p_inlim[FUNCTION_PARAMETER_STRMAXLEN]     = "";
static char     p_inpfres[FUNCTION_PARAMETER_STRMAXLEN]   = "";
static char     p_inpfstat[FUNCTION_PARAMETER_STRMAXLEN]  = "";
static char     p_inpfmat[FUNCTION_PARAMETER_STRMAXLEN]   = "";
static char     p_inreghist[FUNCTION_PARAMETER_STRMAXLEN] = "";
static char     p_inrecgain[FUNCTION_PARAMETER_STRMAXLEN] = "";
static char     p_inrecvar[FUNCTION_PARAMETER_STRMAXLEN]  = "";
static char     p_inq[FUNCTION_PARAMETER_STRMAXLEN]       = "";
static char     p_kernel[FUNCTION_PARAMETER_STRMAXLEN]    = "";
static float    p_fs_hz                                   = 1000.0f;
static float    p_latency_fr                              = 2.5f;
static float    p_og_scalar                               = 1.0f;
static int64_t  p_use_recgain_comp                        = 0;
static float    p_g_min                                   = 0.005f;
static float    p_g_max                                   = 0.80f;
static float    p_alpha_min                               = 0.90f;
static float    p_alpha_max                               = 0.9995f;
static float    p_alpha_max_hi                            = 0.0f;
static float    p_ms_max                                  = 2.25f;
static float    p_lam_dm                                  = 1.0e-4f;
static float    p_lam_slew                                = 0.0f;
static float    p_rv_gdc_scale                            = 60.0f;
static float    p_dc_uncorr_max                           = 0.0f;
static uint32_t p_pf_mode                                 = 1;
static float    p_pf_mix_max                              = 0.98f;
static float    p_pf_prior_w                              = 0.0f;
static uint32_t p_pf_order                                = 24;
static uint32_t p_pf_blocksize                            = 32;
static int64_t  p_pf_trans                                = 0;
static float    p_pf_leak                                 = 0.0f;
static uint32_t p_pf_leak_start                           = 64;
static float    p_tau_fast                                = 3.0f;
static float    p_tau_faint                               = 15.0f;
static float    p_snr_mid                                 = 0.8f;
static int64_t  p_eb_enable                               = 1;
static float    p_eb_bw                                   = 1.6f;
static uint32_t p_n_free                                  = 8;
static float    p_chg_ratio                               = 2.2f;
static int64_t  p_ring_enable                             = 1;
static float    p_ring_thresh                             = 0.12f;
static float    p_clip_thresh                             = 0.05f;
static float    p_ema_up                                  = 0.30f;
static float    p_ema_down                                = 0.60f;
static int64_t  p_reset_stats                             = 0;
static int64_t  p_apply_gain                              = 0;
static int64_t  p_apply_mult                              = 0;
static int64_t  p_apply_pfmix                             = 0;
static float    p_loopgain_ref                            = 0.0f;
static float    p_loopmult_ref                            = 0.0f;
static float    p_pfmix_ref                               = 0.0f;

/* Output telemetry scalars */
static uint64_t o_n_updates     = 0;
static uint64_t o_applied_cnt   = 0;
static uint64_t o_chg_cnt       = 0;
static uint64_t o_reg_sw_cnt    = 0;
static uint64_t o_ring_cnt      = 0;
static uint32_t o_n_modes       = 0;
static uint32_t o_n_cand        = 0;
static uint32_t o_kern_mode     = 0;
static float    o_g_med         = 0.0f;
static float    o_g_lo_med      = 0.0f;
static float    o_g_hi_med      = 0.0f;
static float    o_a_med         = 0.98f;
static float    o_a_lo_med      = 0.98f;
static float    o_a_hi_med      = 0.98f;
static float    o_mu_med        = 0.0f;
static float    o_mu_lo_med     = 0.0f;
static float    o_mu_hi_med     = 0.0f;
static float    o_geff_med      = 0.0f;
static float    o_bw_med_hz     = 0.0f;
static float    o_dc_uncorr_med = 0.0f;
static uint32_t o_dc_viol_cnt   = 0;
static float    o_snr_med       = 0.0f;
static float    o_tau_med_s     = 0.0f;
static float    o_ol_rms        = 0.0f;
static float    o_pred_rms      = 0.0f;
static float    o_var_red_pct   = 0.0f;
static float    o_solve_ms      = 0.0f;
static uint32_t o_cmodes_rot_m  = 0;

#define FPS_PARAMS_MODALOPT(X)                                                                    \
    X(".AOloopindex", &p_loopindex, FPTYPE_UINT64, 1,                                             \
      FPFLAG_DEFAULT_INPUT | FPFLAG_PRIMARY_CLI_INPUT, "AO loop index")                           \
    X(".inol", p_inol, FPTYPE_STREAMNAME, 1,                                                      \
      FPFLAG_DEFAULT_TRIGGER_STREAM | FPFLAG_PRIMARY_CLI_INPUT, "input PSOL double buffer")       \
    X(".inwfs", p_inwfs, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,           \
      "optional WFS double buffer (ringing guard)")                                               \
    X(".inog", p_inog, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,             \
      "optional modalog smoothed OG stream")                                                      \
    X(".inmwfs", p_inmwfs, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,         \
      "optional mWFSfact stream (fallback OG=1/f)")                                               \
    X(".inlimfrac", p_inlim, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,       \
      "optional mlimitcntfrac clipping stream")                                                   \
    X(".inpfres", p_inpfres, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,       \
      "optional PF delayed residual double buffer (aolX_modevalPFres_buff)")                      \
    X(".inpfstat", p_inpfstat, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,     \
      "optional PF active status stream (aolX_outPFstat)")                                        \
    X(".inpfmat", p_inpfmat, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,       \
      "optional learned EOF matrix (aolX_eofPFmat) for faint IIR prior")                          \
    X(".inreghist", p_inreghist, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,   \
      "optional EOF regime history stream (aolX_eofPFmat_reghist)")                               \
    X(".inrecgain", p_inrecgain, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,   \
      "optional reconstructor modal transfer stream (aolX_wfsRecGain)")                           \
    X(".inrecvar", p_inrecvar, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,     \
      "optional reconstructor Fisher noise variance stream (aolX_wfsRecVar)")                     \
    X(".inQ", p_inq, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,               \
      "optional ping-pong inner CMODES rotation stream (aolX_cmodes_Q)")                          \
    X(".kernel", p_kernel, FPTYPE_FITSFILENAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,       \
      "optional dynpsol H_diag/H_mimo FITS kernel")                                               \
    X(".fs_hz", &p_fs_hz, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,             \
      "loop frame rate [Hz]")                                                                     \
    X(".latency_fr", &p_latency_fr, FPTYPE_FLOAT32, 0,                                            \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "total loop latency [frames]")   \
    X(".og_scalar", &p_og_scalar, FPTYPE_FLOAT32, 0,                                              \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "fallback scalar optical gain")  \
    X(".use_recgain_comp", &p_use_recgain_comp, FPTYPE_ONOFF, 0,                                  \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "ON if mfilt integrator already divides by wfsRecGain")                                     \
    X(".g_min", &p_g_min, FPTYPE_FLOAT32, 0,                                                      \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "min modal gain floor")          \
    X(".g_max", &p_g_max, FPTYPE_FLOAT32, 0,                                                      \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "max raw modal gain clamp")      \
    X(".alpha_min", &p_alpha_min, FPTYPE_FLOAT32, 0,                                              \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "min leak multiplier bound")     \
    X(".alpha_max", &p_alpha_max, FPTYPE_FLOAT32, 0,                                              \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "max leak multiplier (<1)")      \
    X(".alpha_max_hi", &p_alpha_max_hi, FPTYPE_FLOAT32, 0,                                        \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "high-order (m>=100) leak multiplier cap (<=0 = disabled)")                                 \
    X(".ms_max", &p_ms_max, FPTYPE_FLOAT32, 0,                                                    \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "max |ETF| modulus margin cap")  \
    X(".lam_dm", &p_lam_dm, FPTYPE_FLOAT32, 0,                                                    \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "DM-effort regularizer")         \
    X(".lam_slew", &p_lam_slew, FPTYPE_FLOAT32, 0,                                                \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "DM frame-to-frame slew / preshaper regularizer")                                           \
    X(".rv_gdc_scale", &p_rv_gdc_scale, FPTYPE_FLOAT32, 0,                                        \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "Fisher DC windup ceiling G0/kappa_m (<=0 = disabled)")                                     \
    X(".dc_uncorr_max", &p_dc_uncorr_max, FPTYPE_FLOAT32, 0,                                      \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "max asymptotic DC uncorrected frac (<=0 = disabled)")                                      \
    X(".pf_mode", &p_pf_mode, FPTYPE_UINT32, 0,                                                   \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "coordinated PF law (0=safe convex, 1=parallel residual-integrator)")                       \
    X(".pf_mix_max", &p_pf_mix_max, FPTYPE_FLOAT32, 0,                                            \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "max predictive mix [0..1]")     \
    X(".pf_prior_w", &p_pf_prior_w, FPTYPE_FLOAT32, 0,                                            \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "faint-mode eofPFmat->IIR prior weight (0=off)")                                            \
    X(".pf_order", &p_pf_order, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,        \
      "EOF lookback order P for inpfmat self-tap extraction")                                     \
    X(".pf_blocksize", &p_pf_blocksize, FPTYPE_UINT32, 0,                                         \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT, "EOF block size B for inpfmat extraction")         \
    X(".pf_trans", &p_pf_trans, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,         \
      "inpfmat uses block-free [Self,Dx,Dy] translation layout [3*P + diag_tail]")                \
    X(".pf_leak", &p_pf_leak, FPTYPE_FLOAT32, 0,                                                  \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "PF leak factor matching mfilt .PF.leak")                                                   \
    X(".pf_leak_start", &p_pf_leak_start, FPTYPE_UINT32, 0,                                       \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "first mode receiving pf_leak matching mfilt")                                              \
    X(".tau_fast", &p_tau_fast, FPTYPE_FLOAT32, 0,                                                \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "high-SNR memory time [s]")      \
    X(".tau_faint", &p_tau_faint, FPTYPE_FLOAT32, 0,                                              \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "faint low-SNR memory time [s]") \
    X(".snr_mid", &p_snr_mid, FPTYPE_FLOAT32, 0,                                                  \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "SNR midpoint for memory scale") \
    X(".radial_pool_on", &p_eb_enable, FPTYPE_ONOFF, 0,                                           \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "radial spatial-frequency shrinkage pooling")                                               \
    X(".radial_pool_bw", &p_eb_bw, FPTYPE_FLOAT32, 0,                                             \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "radial pooling bandwidth sqrt(m+1)")                                                       \
    X(".n_free", &p_n_free, FPTYPE_UINT32, 0,                                                     \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "leading unpooled modes")        \
    X(".chg_ratio", &p_chg_ratio, FPTYPE_FLOAT32, 0,                                              \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "dual change-det jump ratio")    \
    X(".ring_enable", &p_ring_enable, FPTYPE_ONOFF, 0,                                            \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "fast WFS lag-d ringing guard")  \
    X(".ring_thresh", &p_ring_thresh, FPTYPE_FLOAT32, 0,                                          \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "ringing -rho(d) threshold")     \
    X(".clip_thresh", &p_clip_thresh, FPTYPE_FLOAT32, 0,                                          \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "clipping frac leak trigger")    \
    X(".ema_up", &p_ema_up, FPTYPE_FLOAT32, 0,                                                    \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "EMA gain ramp-up weight")       \
    X(".ema_down", &p_ema_down, FPTYPE_FLOAT32, 0,                                                \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "EMA gain backoff weight")       \
    X(".reset_stats", &p_reset_stats, FPTYPE_ONOFF, 0,                                            \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "one-shot reset PSD statistics") \
    X(".apply_gain", &p_apply_gain, FPTYPE_ONOFF, 0,                                              \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "write live aolX_mgainfact")     \
    X(".apply_mult", &p_apply_mult, FPTYPE_ONOFF, 0,                                              \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "write live aolX_mmultfact")     \
    X(".apply_pfmix", &p_apply_pfmix, FPTYPE_ONOFF, 0,                                            \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "write live aolX_mPFmixfact")    \
    X(".loopgain_ref", &p_loopgain_ref, FPTYPE_FLOAT32, 0,                                        \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "mfilt loopgain (0=auto)")       \
    X(".loopmult_ref", &p_loopmult_ref, FPTYPE_FLOAT32, 0,                                        \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "mfilt loopmult (0=auto)")       \
    X(".pfmix_ref", &p_pfmix_ref, FPTYPE_FLOAT32, 0,                                              \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "mfilt PF.mixcoeff (0=auto)")    \
    X(".out.n_updates", &o_n_updates, FPTYPE_UINT64, 0, FPFLAG_DEFAULT_OUTPUT,                    \
      "buffer updates processed")                                                                 \
    X(".out.applied_cnt", &o_applied_cnt, FPTYPE_UINT64, 0, FPFLAG_DEFAULT_OUTPUT,                \
      "live mgainfact/mmultfact/mPFmixfact writes")                                               \
    X(".out.chg_cnt", &o_chg_cnt, FPTYPE_UINT64, 0, FPFLAG_DEFAULT_OUTPUT,                        \
      "regime-change flush triggers")                                                             \
    X(".out.reg_sw_cnt", &o_reg_sw_cnt, FPTYPE_UINT64, 0, FPFLAG_DEFAULT_OUTPUT,                  \
      "EOF regime-switch fast-adapt triggers")                                                    \
    X(".out.ring_cnt", &o_ring_cnt, FPTYPE_UINT64, 0, FPFLAG_DEFAULT_OUTPUT,                      \
      "cumulative mode ringing triggers")                                                         \
    X(".out.n_modes", &o_n_modes, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                        \
      "number of modes optimized")                                                                \
    X(".out.n_cand", &o_n_cand, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                          \
      "valid stable (g,alpha) grid points")                                                       \
    X(".out.kern_mode", &o_kern_mode, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                    \
      "0=2-tap 1=uniform FIR 2=per-mode FIR")                                                     \
    X(".out.g_med", &o_g_med, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                           \
      "median raw modal gain (all)")                                                              \
    X(".out.g_lo_med", &o_g_lo_med, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                     \
      "median raw modal gain (modes 0..19)")                                                      \
    X(".out.g_hi_med", &o_g_hi_med, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                     \
      "median raw modal gain (modes 20+)")                                                        \
    X(".out.a_med", &o_a_med, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                           \
      "median modal leak mult (all)")                                                             \
    X(".out.a_lo_med", &o_a_lo_med, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                     \
      "median modal leak mult (modes 0..19)")                                                     \
    X(".out.a_hi_med", &o_a_hi_med, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                     \
      "median modal leak mult (modes 20+)")                                                       \
    X(".out.mu_med", &o_mu_med, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                         \
      "median predictive mix mu (all)")                                                           \
    X(".out.mu_lo_med", &o_mu_lo_med, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                   \
      "median predictive mix mu (modes 0..19)")                                                   \
    X(".out.mu_hi_med", &o_mu_hi_med, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                   \
      "median predictive mix mu (modes 20+)")                                                     \
    X(".out.geff_med", &o_geff_med, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                     \
      "median effective combined gain (int+PF)")                                                  \
    X(".out.bw_med_hz", &o_bw_med_hz, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                   \
      "median combined 0-dB rejection BW [Hz]")                                                   \
    X(".out.dc_uncorr_med", &o_dc_uncorr_med, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,           \
      "median asymptotic uncorrected DC frac")                                                    \
    X(".out.dc_viol_cnt", &o_dc_viol_cnt, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                \
      "modes exceeding dc_uncorr_max (uncontrollable/excused)")                                   \
    X(".out.snr_med", &o_snr_med, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                       \
      "median broadband modal SNR")                                                               \
    X(".out.tau_med_s", &o_tau_med_s, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                   \
      "median adaptive memory time [s]")                                                          \
    X(".out.ol_rms", &o_ol_rms, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                         \
      "quadrature PSOL RMS [mode units]")                                                         \
    X(".out.pred_rms", &o_pred_rms, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                     \
      "predicted optimal residual RMS")                                                           \
    X(".out.var_red_pct", &o_var_red_pct, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,               \
      "predicted variance reduction vs OL [%]")                                                   \
    X(".out.solve_ms", &o_solve_ms, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                     \
      "last update wall-clock compute [ms]")                                                      \
    X(".out.cmodes_rot_m", &o_cmodes_rot_m, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,              \
      "active rotated CMODES subspace size (0 = inactive)")

MILK_PARAMS_DEFINE(cacao_modalopt, FPS_PARAMS_MODALOPT);

/* ================================================================
 * 2.  SHM STREAM & FPS HELPERS
 * ============================================================= */

static uint32_t mopt_slice_frames(const IMAGE *im)
{
    if (im->md[0].naxis == 3 && im->md[0].size[2] == 2 && im->md[0].size[1] > 1)
    {
        return im->md[0].size[1];
    }
    if (im->md[0].naxis == 3)
    {
        return im->md[0].size[2];
    }
    if (im->md[0].naxis == 2)
    {
        return im->md[0].size[1];
    }
    return 1u;
}

static const float *mopt_slice_ptr(const IMAGE *im, uint32_t nbmode, uint32_t *out_nslice)
{
    if (im->md[0].naxis == 3 && im->md[0].size[2] == 2 && im->md[0].size[1] > 1)
    {
        uint32_t ns = im->md[0].size[1];
        uint32_t sl = (uint32_t) (im->md[0].cnt1 & 1ULL);
        *out_nslice = ns;
        return &im->array.F[(size_t) sl * ns * nbmode];
    }
    *out_nslice = mopt_slice_frames(im);
    return im->array.F;
}

static int mopt_try_attach_shm(const char *sname, IMGID *out, IMAGE *imgarr, int nimg)
{
    if (!sname || sname[0] == '\0' || strcmp(sname, "none") == 0)
    {
        return 0;
    }
    const char *shmdir = getenv("MILK_SHM_DIR");
    if (!shmdir || shmdir[0] == '\0')
    {
        shmdir = "/milk/shm";
    }
    char sm_path[512];
    snprintf(sm_path, sizeof(sm_path), "%s/%s.im.shm", shmdir, sname);
    if (access(sm_path, R_OK) != 0)
    {
        return 0;
    }
    if (read_sharedmem_image(sname, imgarr, nimg) == -1)
    {
        return 0;
    }
    *out = imgid_make_from_name(sname);
    resolveIMGID(out, ERRMODE_NULL, imgarr, nimg);
    return (out->ID != -1) ? 1 : 0;
}

/* Auto-detect scalar loopgain/loopmult from mfilt's live ratio mgain/mgainfact */
static float mopt_detect_scalar_ref(const IMAGE *im_eff,
                                    const IMAGE *im_fact,
                                    uint32_t     nbmode,
                                    double      *scratch)
{
    if (im_eff == NULL || im_fact == NULL || im_eff->md[0].cnt0 == 0)
    {
        return 1.0f;
    }
    uint32_t cnt = 0;
    for (uint32_t m = 0; m < nbmode; m++)
    {
        float f = im_fact->array.F[m];
        float e = im_eff->array.F[m];
        if (isfinite(f) && isfinite(e) && f > 1.0e-3f && e > 1.0e-5f)
        {
            double r = (double) e / (double) f;
            if (r > 1.0e-4 && r < 10.0)
            {
                scratch[cnt++] = r;
            }
        }
    }
    if (cnt == 0)
    {
        return 1.0f;
    }
    return mopt_median_f64(scratch, cnt);
}

static void snapshot_mopt_cfg(MOPT_CFG *cfg, double fs_cur)
{
    memset(cfg, 0, sizeof(*cfg));
    cfg->fs_hz            = fs_cur;
    cfg->cur_lat          = (p_latency_fr >= 1.0f && p_latency_fr <= 24.0f) ? p_latency_fr : 2.5f;
    cfg->cur_amin         = (p_alpha_min >= 0.50f && p_alpha_min <= 0.9999f) ? p_alpha_min : 0.90f;
    cfg->cur_amax         = (p_alpha_max >= cfg->cur_amin && p_alpha_max <= 0.99998f) ? p_alpha_max
                                                                                      : 0.9995f;
    cfg->cur_msmax        = (p_ms_max >= 1.30f && p_ms_max <= 6.0f) ? p_ms_max : 2.25f;
    cfg->lam_dm           = (p_lam_dm >= 0.0f) ? p_lam_dm : 0.0f;
    cfg->lam_slew         = (p_lam_slew >= 0.0f) ? p_lam_slew : 0.0f;
    cfg->og_scalar        = p_og_scalar;
    cfg->use_recgain_comp = (p_use_recgain_comp != 0);
    cfg->g_min            = p_g_min;
    cfg->g_max            = p_g_max;
    cfg->alpha_max_hi     = p_alpha_max_hi;
    cfg->rv_gdc_scale     = p_rv_gdc_scale;
    cfg->dc_uncorr_max    = (p_dc_uncorr_max > 0.0f && p_dc_uncorr_max < 1.0f) ? p_dc_uncorr_max
                                                                               : 0.0f;
    cfg->pf_mode          = p_pf_mode;
    cfg->pf_mix_max       = p_pf_mix_max;
    cfg->pf_prior_w       = p_pf_prior_w;
    cfg->pf_order         = p_pf_order;
    cfg->pf_blocksize     = p_pf_blocksize;
    cfg->pf_trans         = (p_pf_trans != 0);
    cfg->pf_leak          = p_pf_leak;
    cfg->pf_leak_start    = p_pf_leak_start;
    cfg->tau_fast         = (p_tau_fast >= 0.25f) ? (double) p_tau_fast : 3.0;
    cfg->tau_faint        = (p_tau_faint >= cfg->tau_fast) ? (double) p_tau_faint : cfg->tau_fast;
    cfg->snr_mid          = (p_snr_mid > 1.0e-3f) ? (double) p_snr_mid : 0.8;
    cfg->eb_enable        = (p_eb_enable != 0);
    cfg->eb_bw            = p_eb_bw;
    cfg->n_free           = p_n_free;
    cfg->chg_ratio        = (double) p_chg_ratio;
    cfg->ring_enable      = (p_ring_enable != 0);
    cfg->ring_thresh      = p_ring_thresh;
    cfg->clip_thresh      = p_clip_thresh;
    cfg->ema_up           = p_ema_up;
    cfg->ema_down         = p_ema_down;
    cfg->apply_gain       = (p_apply_gain != 0);
    cfg->apply_mult       = (p_apply_mult != 0);
    cfg->apply_pfmix      = (p_apply_pfmix != 0);
}

/* Stage 0: EOF regime-switch fast-adapt trigger from mkEOFPF reghist */
static int check_eof_reghist_switch(const IMGID *imgreghist,
                                    int          has_reghist,
                                    MOPT_STATE  *st,
                                    uint32_t     ns_ol,
                                    int         *reg_inited_io,
                                    int32_t     *prev_reg_k_io,
                                    int32_t     *prev_wl_sw_io,
                                    uint64_t    *last_reg_sw_upd_io)
{
    int reg_switch_now = 0;
    if (!has_reghist || imgreghist->md[0].cnt0 == 0)
    {
        return 0;
    }
    uint64_t     rcnt     = imgreghist->md[0].cnt0;
    uint32_t     max_rows = imgreghist->md[0].size[1];
    uint32_t     ncols    = imgreghist->md[0].size[0];
    uint32_t     last_row = (rcnt >= max_rows) ? (max_rows - 1u) : (uint32_t) (rcnt - 1u);
    const float *hrow     = &imgreghist->im->array.F[(size_t) last_row * ncols];
    int32_t      cur_k    = (int32_t) lroundf(hrow[3]);
    int32_t      cur_wl   = (int32_t) lroundf(hrow[15]);
    if (!(*reg_inited_io))
    {
        *prev_reg_k_io = cur_k;
        *prev_wl_sw_io = cur_wl;
        *reg_inited_io = 1;
        return 0;
    }

    int wl_changed = (cur_wl > *prev_wl_sw_io);
    int k_changed  = (cur_k >= 0 && *prev_reg_k_io >= 0 && cur_k != *prev_reg_k_io);
    if (wl_changed || (k_changed && o_n_updates >= *last_reg_sw_upd_io + 8u))
    {
        reg_switch_now      = 1;
        *last_reg_sw_upd_io = o_n_updates;
        o_reg_sw_cnt++;
        float min_ne = 6.0f * (float) ns_ol;
        for (uint32_t m = 0; m < st->NBmode; m++)
        {
            if (st->mode_snr[m] <= 2.0f)
            {
                continue;
            }
            float cap_m = 0.40f * st->n_eff_m[m];
            if (cap_m < min_ne)
            {
                cap_m = min_ne;
            }
            if (st->n_eff_m[m] > cap_m)
            {
                st->n_eff_m[m] = cap_m;
            }
            float cap_pf = 0.40f * st->n_eff_pf[m];
            if (cap_pf < min_ne)
            {
                cap_pf = min_ne;
            }
            if (st->n_eff_pf[m] > cap_pf)
            {
                st->n_eff_pf[m] = cap_pf;
            }
        }
    }
    if (wl_changed || k_changed)
    {
        *prev_reg_k_io = cur_k;
        *prev_wl_sw_io = cur_wl;
    }
    return reg_switch_now;
}

static void publish_outputs_and_live_mfilt(PROCESSINFO *procinfo,
                                           MOPT_STATE  *st,
                                           IMGID       *img_out_geff,
                                           IMGID       *img_out_bw,
                                           IMGID       *img_out_dc,
                                           IMGID       *img_out_a,
                                           IMGID       *img_out_mu,
                                           IMGID       *img_out_snr,
                                           IMGID       *img_out_tau,
                                           IMGID       *img_out_rng,
                                           IMGID       *img_out_g,
                                           IMGID       *img_mgain,
                                           IMGID       *img_mgainf,
                                           IMGID       *img_mmult,
                                           IMGID       *img_mmultf,
                                           IMGID       *img_mpfmix,
                                           IMGID       *img_mpfmixf)
{
    uint32_t NBmode = st->NBmode;

    /* 10a outputs: combined g_eff, 0-dB BW, DC leak */
    img_out_geff->md[0].write = 1;
    img_out_bw->md[0].write   = 1;
    img_out_dc->md[0].write   = 1;
    memcpy(img_out_geff->im->array.F, st->geff_out, sizeof(float) * NBmode);
    memcpy(img_out_bw->im->array.F, st->bw_out, sizeof(float) * NBmode);
    memcpy(img_out_dc->im->array.F, st->dc_out, sizeof(float) * NBmode);
    processinfo_update_output_stream(procinfo, img_out_geff->im, NULL);
    processinfo_update_output_stream(procinfo, img_out_bw->im, NULL);
    processinfo_update_output_stream(procinfo, img_out_dc->im, NULL);

    /* 10b. Publish shadow diagnostic SHM streams (img_out_g posted last as sync barrier) */
    img_out_a->md[0].write   = 1;
    img_out_mu->md[0].write  = 1;
    img_out_snr->md[0].write = 1;
    img_out_tau->md[0].write = 1;
    img_out_rng->md[0].write = 1;
    img_out_g->md[0].write   = 1;
    for (uint32_t m = 0; m < NBmode; m++)
    {
        img_out_a->im->array.F[m]   = st->a_pub[m];
        img_out_mu->im->array.F[m]  = st->mu_pub[m];
        img_out_snr->im->array.F[m] = st->mode_snr[m];
        img_out_tau->im->array.F[m] = st->tau_mem_m[m];
        img_out_rng->im->array.F[m] = st->ring_scl[m];
        img_out_g->im->array.F[m]   = st->g_pub[m];
    }
    processinfo_update_output_stream(procinfo, img_out_a->im, NULL);
    processinfo_update_output_stream(procinfo, img_out_mu->im, NULL);
    processinfo_update_output_stream(procinfo, img_out_snr->im, NULL);
    processinfo_update_output_stream(procinfo, img_out_tau->im, NULL);
    processinfo_update_output_stream(procinfo, img_out_rng->im, NULL);
    processinfo_update_output_stream(procinfo, img_out_g->im, NULL);

    /* 11. Optionally apply live to mfilt's mgainfact / mmultfact / mPFmixfact */
    int did_apply = 0;
    if (p_apply_gain != 0)
    {
        float lg = (p_loopgain_ref > 1.0e-5f)
                       ? p_loopgain_ref
                       : mopt_detect_scalar_ref(img_mgain->im, img_mgainf->im, NBmode, st->med_buf);
        if (lg < 1.0e-5f)
        {
            lg = 1.0f;
        }
        img_mgainf->md[0].write = 1;
        for (uint32_t m = 0; m < NBmode; m++)
        {
            img_mgainf->im->array.F[m] = st->g_pub[m] / lg;
        }
        processinfo_update_output_stream(procinfo, img_mgainf->im, NULL);
        did_apply = 1;
    }
    if (p_apply_mult != 0)
    {
        float lm = (p_loopmult_ref > 1.0e-5f)
                       ? p_loopmult_ref
                       : mopt_detect_scalar_ref(img_mmult->im, img_mmultf->im, NBmode, st->med_buf);
        if (lm < 1.0e-5f)
        {
            lm = 1.0f;
        }
        float max_f             = 0.99998f / lm;
        img_mmultf->md[0].write = 1;
        for (uint32_t m = 0; m < NBmode; m++)
        {
            float fv = st->a_pub[m] / lm;
            if (fv > max_f)
            {
                fv = max_f;
            }
            if (fv < 0.0f)
            {
                fv = 0.0f;
            }
            img_mmultf->im->array.F[m] = fv;
        }
        processinfo_update_output_stream(procinfo, img_mmultf->im, NULL);
        did_apply = 1;
    }
    if (p_apply_pfmix != 0)
    {
        float lpf = (p_pfmix_ref > 1.0e-5f)
                        ? p_pfmix_ref
                        : mopt_detect_scalar_ref(img_mpfmix->im, img_mpfmixf->im, NBmode,
                                                 st->med_buf);
        if (lpf < 1.0e-5f)
        {
            lpf = 1.0f;
        }
        float max_f              = 1.0f / lpf;
        img_mpfmixf->md[0].write = 1;
        for (uint32_t m = 0; m < NBmode; m++)
        {
            float fv = st->mu_pub[m] / lpf;
            if (fv > max_f)
            {
                fv = max_f;
            }
            if (fv < 0.0f)
            {
                fv = 0.0f;
            }
            img_mpfmixf->im->array.F[m] = fv;
        }
        processinfo_update_output_stream(procinfo, img_mpfmixf->im, NULL);
        did_apply = 1;
    }
    if (did_apply)
    {
        o_applied_cnt++;
    }
}

static void update_dashboard_scalars(MOPT_STATE     *st,
                                     const MOPT_CFG *cfg,
                                     double          sum_ol_v,
                                     double          sum_opt_v)
{
    uint32_t NBmode = st->NBmode;
    uint32_t lo_n   = (NBmode < 20u) ? NBmode : 20u;
    double  *mb     = st->med_buf;

    o_n_updates++;
    o_g_med    = mopt_median_f32(st->g_pub, 0u, NBmode, mb);
    o_g_lo_med = mopt_median_f32(st->g_pub, 0u, lo_n, mb);
    o_g_hi_med = (NBmode > 20u) ? mopt_median_f32(st->g_pub, 20u, NBmode - 20u, mb) : o_g_lo_med;

    o_a_med    = mopt_median_f32(st->a_pub, 0u, NBmode, mb);
    o_a_lo_med = mopt_median_f32(st->a_pub, 0u, lo_n, mb);
    o_a_hi_med = (NBmode > 20u) ? mopt_median_f32(st->a_pub, 20u, NBmode - 20u, mb) : o_a_lo_med;

    o_mu_med    = mopt_median_f32(st->mu_pub, 0u, NBmode, mb);
    o_mu_lo_med = mopt_median_f32(st->mu_pub, 0u, lo_n, mb);
    o_mu_hi_med = (NBmode > 20u) ? mopt_median_f32(st->mu_pub, 20u, NBmode - 20u, mb) : o_mu_lo_med;

    o_geff_med      = mopt_median_f32(st->geff_out, 0u, NBmode, mb);
    o_bw_med_hz     = mopt_median_f32(st->bw_out, 0u, NBmode, mb);
    o_dc_uncorr_med = mopt_median_f32(st->dc_out, 0u, NBmode, mb);
    o_dc_viol_cnt   = 0u;
    if (cfg->dc_uncorr_max > 0.0f && cfg->dc_uncorr_max < 1.0f)
    {
        float thr = cfg->dc_uncorr_max + 0.002f;
        for (uint32_t m = 0; m < NBmode; m++)
        {
            if (st->dc_out[m] > thr)
            {
                o_dc_viol_cnt++;
            }
        }
    }
    o_snr_med       = mopt_median_f32(st->mode_snr, 0u, NBmode, mb);
    o_tau_med_s     = mopt_median_f32(st->tau_mem_m, 0u, NBmode, mb);

    o_ol_rms      = (float) sqrt(sum_ol_v);
    o_pred_rms    = (float) sqrt(sum_opt_v);
    o_var_red_pct = (sum_ol_v > 1.0e-24) ? (float) (100.0 * (sum_ol_v - sum_opt_v) / sum_ol_v)
                                         : 0.0f;
}

static void poll_and_step_cmodes_rot(PROCESSINFO          *procinfo,
                                     const IMGID          *imgq,
                                     IMGID                *img_rot_ga,
                                     MOPT_ROT_STATE       *rot,
                                     const MOPT_CFG       *cfg,
                                     const MOPT_FREQ_GEOM *fg,
                                     const MOPT_GRID      *grid,
                                     const float          *tmp_ol,
                                     uint32_t              NBmode,
                                     uint32_t              ns_ol)
{
    uint32_t q_sl    = 0u;
    uint64_t prev_q0 = rot->rot_q_cnt0;
    if (milk_shm_pingpong_try_acquire(imgq->im, &rot->rot_q_cnt0, &q_sl))
    {
        size_t       mm  = (size_t) rot->rot_M * rot->rot_M;
        const float *src = &imgq->im->array.F[milk_shm_pingpong_slice_offset(2u * mm, q_sl)];
        memcpy(rot->A_tmp, src, sizeof(float) * mm);
        if (!milk_shm_pingpong_verify_read(imgq->im, rot->rot_q_cnt0))
        {
            rot->rot_q_cnt0 = prev_q0;
        }
        else
        {
            int fin_ok = 1;
            for (size_t k = 0; k < mm; k++)
            {
                if (!isfinite(rot->A_tmp[k]))
                {
                    fin_ok = 0;
                    break;
                }
            }
            if (fin_ok)
            {
                memcpy(rot->A_in, rot->A_tmp, sizeof(float) * mm);
                memset(rot->pow_ema, 0, sizeof(float) * (size_t) rot->nf_hi_all * rot->rot_M);
                rot->rot_n_upd = 0u;
            }
        }
    }

    mopt_rot_solve_step(rot, cfg, fg, grid, tmp_ol, NBmode, ns_ol);

    img_rot_ga->md[0].write = 1;
    memcpy(img_rot_ga->im->array.F, rot->g_pub, sizeof(float) * rot->rot_M);
    memcpy(&img_rot_ga->im->array.F[rot->rot_M], rot->a_pub, sizeof(float) * rot->rot_M);
    processinfo_update_output_stream(procinfo, img_rot_ga->im, NULL);
}

/* ================================================================
 * 3.  MAIN COMPUTE UNIT
 * ============================================================= */

static MILK_HOT errno_t modalopt_compute(const MILK_RUNNABLE *self)
{
    if (dcfpsptr != NULL)
    {
        fpsresync_fps_to_modvar(dcfpsptr, dcfpsbindings, dcfpsnbindings, 1);
    }

    IMGID imgol = imgid_make_from_fpskey(p_inol, dcfpsname, ".inol");
    resolveIMGID(&imgol, ERRMODE_WARN, dcimg, dcnimg);
    if (imgol.ID == -1)
    {
        return RETURN_FAILURE;
    }

    uint32_t NBmode    = imgol.md[0].size[0];
    uint32_t slice_len = mopt_slice_frames(imgol.im);
    if (NBmode == 0 || slice_len < 16u)
    {
        return RETURN_FAILURE;
    }

    /* Optional companion streams (lazy-attachable if created after modalopt startup) */
    int   has_wfs = 0;
    IMGID imgwfs  = imgid_make_from_fpskey(p_inwfs, dcfpsname, ".inwfs");
    if (p_inwfs[0] != '\0' && strcmp(p_inwfs, "none") != 0)
    {
        resolveIMGID(&imgwfs, ERRMODE_NULL, dcimg, dcnimg);
        if (imgwfs.ID != -1 && imgwfs.md[0].size[0] == NBmode)
        {
            has_wfs = 1;
        }
    }

    int   has_og = 0;
    IMGID imgog  = imgid_make_from_fpskey(p_inog, dcfpsname, ".inog");
    if (p_inog[0] != '\0' && strcmp(p_inog, "none") != 0)
    {
        resolveIMGID(&imgog, ERRMODE_NULL, dcimg, dcnimg);
        if (imgog.ID != -1 && imgog.md[0].size[0] == NBmode)
        {
            has_og = 1;
        }
    }

    int   has_mwfs = 0;
    IMGID imgmwfs  = imgid_make_from_fpskey(p_inmwfs, dcfpsname, ".inmwfs");
    if (p_inmwfs[0] != '\0' && strcmp(p_inmwfs, "none") != 0)
    {
        resolveIMGID(&imgmwfs, ERRMODE_NULL, dcimg, dcnimg);
        if (imgmwfs.ID != -1 && imgmwfs.md[0].size[0] == NBmode)
        {
            has_mwfs = 1;
        }
    }

    int   has_lim = 0;
    IMGID imglim  = imgid_make_from_fpskey(p_inlim, dcfpsname, ".inlimfrac");
    if (p_inlim[0] != '\0' && strcmp(p_inlim, "none") != 0)
    {
        resolveIMGID(&imglim, ERRMODE_NULL, dcimg, dcnimg);
        if (imglim.ID != -1 && imglim.md[0].size[0] == NBmode)
        {
            has_lim = 1;
        }
    }

    int   pf_cfg_en = (p_inpfres[0] != '\0' && strcmp(p_inpfres, "none") != 0);
    int   has_pfres = 0;
    IMGID imgpfres  = { .ID = -1 };
    if (pf_cfg_en && mopt_try_attach_shm(p_inpfres, &imgpfres, dcimg, dcnimg) &&
        imgpfres.im != NULL && imgpfres.md[0].size[0] == NBmode &&
        mopt_slice_frames(imgpfres.im) >= 16u)
    {
        has_pfres = 1;
    }

    int   has_pfstat = 0;
    IMGID imgpfstat  = { .ID = -1 };
    if (mopt_try_attach_shm(p_inpfstat, &imgpfstat, dcimg, dcnimg) && imgpfstat.im != NULL &&
        imgpfstat.md[0].size[0] >= NBmode)
    {
        has_pfstat = 1;
    }

    int   has_pfmat = 0;
    IMGID imgpfmat  = { .ID = -1 };
    if (mopt_try_attach_shm(p_inpfmat, &imgpfmat, dcimg, dcnimg) && imgpfmat.im != NULL &&
        imgpfmat.md[0].naxis >= 2 && imgpfmat.md[0].size[1] >= NBmode)
    {
        has_pfmat = 1;
    }

    int   has_reghist = 0;
    IMGID imgreghist  = { .ID = -1 };
    if (mopt_try_attach_shm(p_inreghist, &imgreghist, dcimg, dcnimg) && imgreghist.im != NULL &&
        imgreghist.md[0].naxis >= 2 && imgreghist.md[0].size[0] >= 16u &&
        imgreghist.md[0].size[1] >= 1u)
    {
        has_reghist = 1;
    }

    int   has_recgain = 0;
    IMGID imgrecgain  = { .ID = -1 };
    if (mopt_try_attach_shm(p_inrecgain, &imgrecgain, dcimg, dcnimg) && imgrecgain.im != NULL &&
        imgrecgain.md[0].size[0] >= NBmode)
    {
        has_recgain = 1;
    }

    int   has_recvar = 0;
    IMGID imgrecvar  = { .ID = -1 };
    if (mopt_try_attach_shm(p_inrecvar, &imgrecvar, dcimg, dcnimg) && imgrecvar.im != NULL &&
        imgrecvar.md[0].size[0] >= NBmode)
    {
        has_recvar = 1;
    }

    int            q_cfg_en   = (p_inq[0] != '\0' && strcmp(p_inq, "none") != 0);
    int            has_inq    = 0;
    IMGID          imgq       = { .ID = -1 };
    IMGID          img_rot_ga = { .ID = -1 };
    MOPT_ROT_STATE rot;
    memset(&rot, 0, sizeof(rot));

    /* Optional dynpsol FIR kernel */
    MOPT_KERN kern;
    memset(&kern, 0, sizeof(kern));
    if (p_kernel[0] != '\0' && strcmp(p_kernel, "none") != 0)
    {
        if (mopt_load_kernel(&kern, NBmode, p_kernel) != 0)
        {
            fprintf(stderr, "modalopt: failed loading kernel '%s', using 2-tap delay\n", p_kernel);
            mopt_kern_free(&kern);
        }
    }

    /* Connect diagnostic output streams + mfilt gain/mult/PFmix streams */
    char sname[STRINGMAXLEN_STREAMNAME];
    WRITE_IMAGENAME(sname, "aol%lu_mopt_gain", p_loopindex);
    IMGID img_out_g = stream_connect_create_2Df32(sname, NBmode, 1);
    WRITE_IMAGENAME(sname, "aol%lu_mopt_mult", p_loopindex);
    IMGID img_out_a = stream_connect_create_2Df32(sname, NBmode, 1);
    WRITE_IMAGENAME(sname, "aol%lu_mopt_pfmix", p_loopindex);
    IMGID img_out_mu = stream_connect_create_2Df32(sname, NBmode, 1);
    WRITE_IMAGENAME(sname, "aol%lu_mopt_snr", p_loopindex);
    IMGID img_out_snr = stream_connect_create_2Df32(sname, NBmode, 1);
    WRITE_IMAGENAME(sname, "aol%lu_mopt_taumem", p_loopindex);
    IMGID img_out_tau = stream_connect_create_2Df32(sname, NBmode, 1);
    WRITE_IMAGENAME(sname, "aol%lu_mopt_ring", p_loopindex);
    IMGID img_out_rng = stream_connect_create_2Df32(sname, NBmode, 1);
    WRITE_IMAGENAME(sname, "aol%lu_mopt_geff", p_loopindex);
    IMGID img_out_geff = stream_connect_create_2Df32(sname, NBmode, 1);
    WRITE_IMAGENAME(sname, "aol%lu_mopt_bw", p_loopindex);
    IMGID img_out_bw = stream_connect_create_2Df32(sname, NBmode, 1);
    WRITE_IMAGENAME(sname, "aol%lu_mopt_dcuncorr", p_loopindex);
    IMGID img_out_dc = stream_connect_create_2Df32(sname, NBmode, 1);

    WRITE_IMAGENAME(sname, "aol%lu_mgain", p_loopindex);
    IMGID img_mgain = stream_connect_create_2Df32(sname, NBmode, 1);
    WRITE_IMAGENAME(sname, "aol%lu_mgainfact", p_loopindex);
    IMGID img_mgainf = stream_connect_create_2Df32(sname, NBmode, 1);
    WRITE_IMAGENAME(sname, "aol%lu_mmult", p_loopindex);
    IMGID img_mmult = stream_connect_create_2Df32(sname, NBmode, 1);
    WRITE_IMAGENAME(sname, "aol%lu_mmultfact", p_loopindex);
    IMGID img_mmultf = stream_connect_create_2Df32(sname, NBmode, 1);
    WRITE_IMAGENAME(sname, "aol%lu_mPFmix", p_loopindex);
    IMGID img_mpfmix = stream_connect_create_2Df32(sname, NBmode, 1);
    WRITE_IMAGENAME(sname, "aol%lu_mPFmixfact", p_loopindex);
    IMGID img_mpfmixf = stream_connect_create_2Df32(sname, NBmode, 1);

    /* Configure 2-band Parseval frequency grid geometry, plant grid, and workspaces */
    double         fs_cur = (p_fs_hz > 10.0f) ? (double) p_fs_hz : 1000.0;
    MOPT_FREQ_GEOM fg;
    MOPT_GRID      grid;
    MOPT_STATE     st;
    memset(&fg, 0, sizeof(fg));
    memset(&grid, 0, sizeof(grid));
    memset(&st, 0, sizeof(st));

    if (!mopt_freq_geom_init(&fg, fs_cur, slice_len) || !mopt_grid_alloc(&grid, fg.nf_comb) ||
        !mopt_state_alloc(&st, NBmode, slice_len, fg.nf_comb, has_wfs, pf_cfg_en))
    {
        mopt_state_free(&st);
        mopt_grid_free(&grid);
        mopt_freq_geom_free(&fg);
        mopt_kern_free(&kern);
        return RETURN_FAILURE;
    }

    /* Initialize per-mode state from live mfilt streams */
    for (uint32_t m = 0; m < NBmode; m++)
    {
        float g0          = img_mgain.im->array.F[m];
        float a0          = img_mmult.im->array.F[m];
        float u0          = (img_mpfmix.im->md[0].cnt0 > 0) ? img_mpfmix.im->array.F[m] : 0.0f;
        st.g_pub[m]       = (isfinite(g0) && g0 > 1.0e-4f && g0 < 1.5f) ? g0 : 0.20f;
        st.a_pub[m]       = (isfinite(a0) && a0 >= 0.5f && a0 < 1.0f) ? a0 : 0.98f;
        st.mu_pub[m]      = (isfinite(u0) && u0 >= 0.0f && u0 <= 1.0f) ? u0 : 0.0f;
        st.ring_scl[m]    = 1.0f;
        st.pf_ring_scl[m] = 1.0f;
        st.r_coord[m]     = sqrtf((float) (m + 1u));
        st.tau_mem_m[m]   = p_tau_fast;
    }

    /* Cache parameters that trigger plant-grid rebuild */
    float    prev_lat        = -1.0f;
    float    prev_amin       = -1.0f;
    float    prev_amax       = -1.0f;
    float    prev_msmax      = -1.0f;
    float    prev_lam_dm     = -1.0f;
    float    prev_lam_slew   = -1.0f;
    int      reg_inited      = 0;
    int32_t  prev_reg_k      = -1;
    int32_t  prev_wl_sw      = 0;
    uint64_t last_reg_sw_upd = 0;

    MILK_PROCINFO_INIT(self)

    /* Initialize run-scoped FPS outputs after MILK_PROCINFO_INIT(), which
     * resyncs all FPS entries (including outputs) back into module variables. */
    o_n_updates    = 0;
    o_applied_cnt  = 0;
    o_chg_cnt      = 0;
    o_reg_sw_cnt   = 0;
    o_ring_cnt     = 0;
    o_n_modes      = NBmode;
    o_n_cand       = 0;
    o_kern_mode    = kern.mode;
    o_dc_viol_cnt  = 0;
    o_cmodes_rot_m = 0;
    if (dcfpsptr != NULL)
    {
        fpsresync_modvar_to_fps(dcfpsptr, dcfpsbindings, dcfpsnbindings);
    }

    MILK_PROCINFO_LOOPSTART(self)
    {
        struct timespec ts0, ts1;
        clock_gettime(CLOCK_MONOTONIC, &ts0);

        /* Lazy-attach optional companion streams created after modalopt startup */
        if (!has_og && mopt_try_attach_shm(p_inog, &imgog, dcimg, dcnimg) && imgog.im != NULL &&
            imgog.md[0].size[0] == NBmode)
        {
            has_og = 1;
        }
        if (!has_mwfs && mopt_try_attach_shm(p_inmwfs, &imgmwfs, dcimg, dcnimg) &&
            imgmwfs.im != NULL && imgmwfs.md[0].size[0] == NBmode)
        {
            has_mwfs = 1;
        }
        if (!has_lim && mopt_try_attach_shm(p_inlim, &imglim, dcimg, dcnimg) && imglim.im != NULL &&
            imglim.md[0].size[0] == NBmode)
        {
            has_lim = 1;
        }
        if (pf_cfg_en && !has_pfres && mopt_try_attach_shm(p_inpfres, &imgpfres, dcimg, dcnimg) &&
            imgpfres.im != NULL && imgpfres.md[0].size[0] == NBmode &&
            mopt_slice_frames(imgpfres.im) >= 16u)
        {
            has_pfres = 1;
        }
        if (!has_pfstat && mopt_try_attach_shm(p_inpfstat, &imgpfstat, dcimg, dcnimg) &&
            imgpfstat.im != NULL && imgpfstat.md[0].size[0] >= NBmode)
        {
            has_pfstat = 1;
        }
        if (!has_pfmat && mopt_try_attach_shm(p_inpfmat, &imgpfmat, dcimg, dcnimg) &&
            imgpfmat.im != NULL && imgpfmat.md[0].naxis >= 2 && imgpfmat.md[0].size[1] >= NBmode)
        {
            has_pfmat = 1;
        }
        if (!has_reghist && mopt_try_attach_shm(p_inreghist, &imgreghist, dcimg, dcnimg) &&
            imgreghist.im != NULL && imgreghist.md[0].naxis >= 2 &&
            imgreghist.md[0].size[0] >= 16u && imgreghist.md[0].size[1] >= 1u)
        {
            has_reghist = 1;
        }
        if (!has_recgain && mopt_try_attach_shm(p_inrecgain, &imgrecgain, dcimg, dcnimg) &&
            imgrecgain.im != NULL && imgrecgain.md[0].size[0] >= NBmode)
        {
            has_recgain = 1;
        }
        if (!has_recvar && mopt_try_attach_shm(p_inrecvar, &imgrecvar, dcimg, dcnimg) &&
            imgrecvar.im != NULL && imgrecvar.md[0].size[0] >= NBmode)
        {
            has_recvar = 1;
        }
        if (q_cfg_en && !has_inq && mopt_try_attach_shm(p_inq, &imgq, dcimg, dcnimg) &&
            imgq.im != NULL && imgq.md[0].datatype == _DATATYPE_FLOAT && imgq.md[0].naxis == 3 &&
            imgq.md[0].size[0] > 0u && imgq.md[0].size[0] <= NBmode && imgq.md[0].size[0] <= 256u &&
            imgq.md[0].size[1] == 2u * imgq.md[0].size[0] && imgq.md[0].size[2] == 2u)
        {
            uint32_t rm = imgq.md[0].size[0];
            if (mopt_rot_init(&rot, rm, slice_len, fg.nf_hi_all, st.g_pub, st.a_pub))
            {
                char rga_name[STRINGMAXLEN_STREAMNAME];
                WRITE_IMAGENAME(rga_name, "aol%lu_cmodes_mopt_ga", p_loopindex);
                img_rot_ga     = stream_connect_create_2Df32(rga_name, rm, 2);
                has_inq        = 1;
                o_cmodes_rot_m = rm;
            }
        }

        /* Copy newly completed slice from double buffer (matching slot ID for PFres) */
        uint64_t     ol_slice_id = imgol.md[0].cnt1;
        uint32_t     ns_ol       = slice_len;
        const float *src_ol      = mopt_slice_ptr(imgol.im, NBmode, &ns_ol);
        if (ns_ol > slice_len)
        {
            ns_ol = slice_len;
        }
        memcpy(st.tmp_ol, src_ol, sizeof(float) * (size_t) ns_ol * NBmode);

        uint32_t ns_wfs = 0u;
        if (has_wfs)
        {
            const float *src_wfs = mopt_slice_ptr(imgwfs.im, NBmode, &ns_wfs);
            if (ns_wfs > slice_len)
            {
                ns_wfs = slice_len;
            }
            memcpy(st.tmp_wfs, src_wfs, sizeof(float) * (size_t) ns_wfs * NBmode);
        }

        int slice_has_pfres = 0;
        if (pf_cfg_en && has_pfres && imgpfres.md[0].cnt0 > 0)
        {
            const float *src_pf   = NULL;
            uint32_t     ns_pfres = 0u;
            if (imgol.md[0].naxis == 3 && imgol.md[0].size[2] == 2 && imgpfres.md[0].naxis == 3 &&
                imgpfres.md[0].size[2] == 2 && imgpfres.md[0].size[1] == ns_ol)
            {
                uint64_t slot = ol_slice_id % 2u;
                src_pf        = &imgpfres.im->array.F[(size_t) slot * ns_ol * NBmode];
                ns_pfres      = ns_ol;
            }
            else
            {
                src_pf = mopt_slice_ptr(imgpfres.im, NBmode, &ns_pfres);
            }
            if (src_pf != NULL && ns_pfres == ns_ol)
            {
                memcpy(st.tmp_pfres, src_pf, sizeof(float) * (size_t) ns_ol * NBmode);
                slice_has_pfres = 1;
            }
        }

        /* One-shot stats reset if requested via FPS */
        int user_reset = 0;
        if (p_reset_stats != 0)
        {
            user_reset = 1;
            mopt_state_reset_stats(&st);
            p_reset_stats = 0;
        }

        /* Snapshot FPS parameters & rebuild plant stability/transfer grid when needed */
        MOPT_CFG cfg;
        snapshot_mopt_cfg(&cfg, fs_cur);

        int rebuilt = 0;
        if (cfg.cur_lat != prev_lat || cfg.cur_amin != prev_amin || cfg.cur_amax != prev_amax ||
            cfg.cur_msmax != prev_msmax || grid.ncand == 0)
        {
            const float *h_uni = (kern.mode == 1) ? kern.h_diag : NULL;
            uint32_t     nt_u  = (kern.mode == 1) ? kern.ntaps : 0u;
            o_n_cand           = mopt_build_grid(&grid, h_uni, nt_u, (double) cfg.cur_lat,
                                                 (double) cfg.cur_amin, (double) cfg.cur_amax,
                                                 (double) cfg.cur_msmax, fg.w_comb, fg.nf_comb,
                                                 fg.w_dense, fg.cos_wd, fg.sin_wd);
            mopt_eval_plant_resp(h_uni, nt_u, (double) cfg.cur_lat, fg.w_diag, MOPT_DIAG_NF,
                                 fg.hd_diag_r, fg.hd_diag_i);
            prev_lat   = cfg.cur_lat;
            prev_amin  = cfg.cur_amin;
            prev_amax  = cfg.cur_amax;
            prev_msmax = cfg.cur_msmax;
            rebuilt    = 1;
        }
        if (grid.ncand == 0)
        {
            continue;
        }
        if (rebuilt || cfg.lam_dm != prev_lam_dm || cfg.lam_slew != prev_lam_slew)
        {
            mopt_update_grid_weights(&grid, &fg, cfg.lam_dm, cfg.lam_slew);
            prev_lam_dm   = cfg.lam_dm;
            prev_lam_slew = cfg.lam_slew;
        }

        /* Stage 0: EOF regime-switch fast-adapt trigger from mkEOFPF reghist */
        int reg_switch_now = check_eof_reghist_switch(&imgreghist, has_reghist, &st, ns_ol,
                                                      &reg_inited, &prev_reg_k, &prev_wl_sw,
                                                      &last_reg_sw_upd);

        /* Stages 1–2: Decimated ring ingestion & 2-band Parseval slice spectra */
        uint32_t n_dec_add     = 0u;
        int      any_pf_active = mopt_ingest_dec_rings(
            &st, &fg, ns_ol, slice_has_pfres, has_pfstat ? imgpfstat.im->array.F : NULL,
            (has_pfstat && imgpfstat.md[0].cnt0 > 0), user_reset, reg_switch_now, &n_dec_add);
        mopt_compute_slice_psd(&st, &fg, ns_ol, any_pf_active);

        /* Stage 3: Closed-loop WFS ringing guard */
        uint32_t ring_now_cnt = mopt_eval_ringing_guard(&st, &cfg, ns_wfs);
        o_ring_cnt           += ring_now_cnt;

        /* Stage 3b: Instantaneous reconstructor Fisher variance & radial sensitivity anomaly */
        int use_rv    = (has_recvar && imgrecvar.md[0].cnt0 > 0);
        int any_d_lam = mopt_eval_recvar_anomaly(&st, &cfg, use_rv ? imgrecvar.im->array.F : NULL,
                                                 use_rv, has_mwfs ? imgmwfs.im->array.F : NULL);

        /* Stage 4: Triple regime-change detector */
        int reset_now = mopt_check_regime_change(&st, &cfg, use_rv, ring_now_cnt, n_dec_add);
        if (reset_now)
        {
            o_chg_cnt++;
        }

        /* Stages 5–5b: SNR-adaptive EWMA PSD updates (OL + matched 3-spectrum PF) */
        mopt_update_psd_ema(&st, &cfg, &fg, ns_ol, reset_now, user_reset, n_dec_add);

        /* Stages 6–7: Parseval cost matrices, FIR refinement, PF prior & 48-bin radial EB */
        const float *pfmat_arr    = has_pfmat ? imgpfmat.im->array.F : NULL;
        uint32_t     pfmat_stride = has_pfmat ? imgpfmat.md[0].size[0] : 0u;
        int          pfmat_live   = (has_pfmat && imgpfmat.md[0].cnt0 > 0);

        MOPT_COST_VIEWS views;
        mopt_compute_costs_and_eb(&st, &cfg, &fg, &grid, &kern, any_pf_active, any_d_lam,
                                  pfmat_arr, pfmat_stride, pfmat_live, &views);

        /* Stages 8–9: Optimal (g, alpha, mu) selection & asymmetric SNR-adaptive EMA smoothing */
        int    use_rg    = (has_recgain && imgrecgain.md[0].cnt0 > 0 && !cfg.use_recgain_comp);
        double sum_opt_v = mopt_select_and_smooth(
            &st, &cfg, &fg, &grid, &views, any_pf_active, use_rv, reset_now, reg_switch_now,
            o_n_updates, has_og ? imgog.im->array.F : NULL, has_mwfs ? imgmwfs.im->array.F : NULL,
            has_recgain ? imgrecgain.im->array.F : NULL, use_rg,
            has_lim ? imglim.im->array.F : NULL, pfmat_arr, pfmat_stride, pfmat_live);

        /* Stage 10a: Combined (integrator + PF) g_eff, 0-dB BW & DC leak diagnostics */
        const float *mpf_live_arr =
            (img_mpfmix.im->md[0].cnt0 > 0) ? img_mpfmix.im->array.F : NULL;
        mopt_compute_combined_diag(&st, &cfg, &fg, &kern, any_pf_active, pfmat_arr, pfmat_stride,
                                   pfmat_live, img_mgain.im->array.F, img_mmult.im->array.F,
                                   mpf_live_arr);

        /* Stages 10b–12: Publish shadow/live SHM streams & update FPS dashboard medians */
        publish_outputs_and_live_mfilt(processinfo, &st, &img_out_geff, &img_out_bw, &img_out_dc,
                                       &img_out_a, &img_out_mu, &img_out_snr, &img_out_tau,
                                       &img_out_rng, &img_out_g, &img_mgain, &img_mgainf,
                                       &img_mmult, &img_mmultf, &img_mpfmix, &img_mpfmixf);
        update_dashboard_scalars(&st, &cfg, views.sum_ol_v, sum_opt_v);

        /* Optional rotated-basis (g_rot, a_rot) Parseval solve when .inQ is active */
        if (has_inq && rot.rot_M > 0u && img_rot_ga.im != NULL)
        {
            poll_and_step_cmodes_rot(processinfo, &imgq, &img_rot_ga, &rot, &cfg, &fg, &grid,
                                     st.tmp_ol, NBmode, ns_ol);
        }

        clock_gettime(CLOCK_MONOTONIC, &ts1);
        o_solve_ms = (float) (((double) (ts1.tv_sec - ts0.tv_sec) * 1.0e3) +
                              ((double) (ts1.tv_nsec - ts0.tv_nsec) * 1.0e-6));

        if (dcfpsptr != NULL)
        {
            fpsresync_modvar_to_fps(dcfpsptr, dcfpsbindings, dcfpsnbindings);
        }
        if (processinfo != NULL)
        {
            processinfo_WriteMessage_fmt(
                processinfo, "g=%.3f(%.2f/%.2f) a=%.4f mu=%.2f(%.2f/%.2f) red=%.1f%% %.1fms",
                o_g_med, o_g_lo_med, o_g_hi_med, o_a_med, o_mu_med, o_mu_lo_med, o_mu_hi_med,
                o_var_red_pct, o_solve_ms);
        }
    }
    MILK_PROCINFO_END(self)

    mopt_rot_free(&rot);
    mopt_state_free(&st);
    mopt_grid_free(&grid);
    mopt_freq_geom_free(&fg);
    mopt_kern_free(&kern);
    return RETURN_SUCCESS;
}

const MILK_RUNNABLE runnable_AOloopControl_modalopt = {
    .kind    = MILK_RUNNABLE_FPS,
    .app     = { .fps_name    = "modalopt",
                 .cmdkey      = "modalopt",
                 .description = "Online per-mode leaky-integrator gain and leak autotuner",
                 .description_long =
                     "Asynchronously optimizes per-mode leaky-integrator gains and leaks from "
                     "mfilt PSOL double buffers using Parseval-exact unclamped 2-band "
                     "multi-resolution PSDs, exact discrete plant stability margins, SNR-adaptive "
                     "faint-star memory, dual change detection, radial shrinkage pooling, "
                     "and closed-loop lag-d ringing protection." },
    .srcfile = __FILE__,
    MILK_PARAMS_REF(cacao_modalopt),
    .compute = modalopt_compute,
};
EXPORT_FPSEXEC(cacao, "modalopt", runnable_AOloopControl_modalopt);
