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
 * Algorithm:
 *   1. Parseval-exact unclamped 2-band Multi-Resolution PSD:
 *        - Band 1 (sub-Hz & DC): decimated ring buffer (L_dec=256) + explicit DC line mu^2
 *          with exact sinc^2 boxcar decimation inversion so white noise is flat across splice.
 *        - Band 2 (high-f): Hann-windowed Welch PSD on incoming buffer slices.
 *      Because int(|ETF|^2 - |NTF|^2) df = fs/2 = const for any stable causal controller with
 *      delay >= 1, minimizing J_m(g,a) = sum_k P_OL(f_k) * (|ETF|^2 + lam_dm * |CTF|^2) is
 *      algebraically equivalent to exact time-domain causal replay with zero noise-floor
 *      subtraction and zero max(S-Sn,0) rectification bias on faint stars.
 *   2. Exact discrete plant H(z) (2-tap fractional delay or loaded dynpsol H_diag/H_mimo FIR)
 *      with Argument-Principle Nyquist stability and modulus-margin (max|ETF| <= ms_max) bounds.
 *   3. Decoupled update rate & faint-star adaptive memory:
 *        - Fast wake-up cadence on every mfilt buffer flip (~0.25-0.5 s).
 *        - Cumulative 1/k warmup -> per-mode SNR-adaptive EWMA memory [tau_fast..tau_faint].
 *        - Dual regime-change detector (low-order total OL power AND HF [0.30,0.44]fs noise floor).
 *        - Optional variance-aware James-Stein radial Empirical-Bayes cost pooling along sqrt(m+1).
 *   4. Closed-loop safety guards:
 *        - Lag-d & lag-1 ringing detector on WFS slice: immediate multiplicative gain backoff,
 *          freezing PSD accumulation on ringing slices to prevent corrupting sufficient statistics.
 *        - Optional clipping-fraction anti-windup leak nudge and asymmetric EMA publishing.
 */

// MILK_CMAKE_REQUEST_BLAS
// MILK_CMAKE_REQUEST_CFITSIO

#ifdef _OPENMP
#    include <omp.h>
#endif
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#ifdef HAVE_BLAS
#    include "milk_blas_lapacke.h"
#endif

#include "milk_runnable.h"
#include "libmilkcommon/milk_shm_seqlock.h"
#include "COREMOD_iofits/COREMOD_iofits.h"
#include "COREMOD_memory/COREMOD_memory.h"
#include "processinfo.h"

#include "AOloopControl.h"

#ifndef M_PI
#    define M_PI 3.14159265358979323846
#endif

#define MOPT_MAX_TAPS    32
#define MOPT_L_DEC       256
#define MOPT_NSEG_HI     256
#define MOPT_N_G_GRID    18
#define MOPT_N_A_GRID    10
#define MOPT_MAX_CAND    (MOPT_N_G_GRID * MOPT_N_A_GRID)
#define MOPT_DENSE_NF    257
#define MOPT_DIAG_NF     129
#define MOPT_MAX_PF_TAPS 128
#define MOPT_EB_NBINS    48

/* ================================================================
 * 1.  LOCAL PARAMETER VARIABLES
 * ============================================================= */

static uint64_t p_loopindex                             = 0;
static char     p_inol[FUNCTION_PARAMETER_STRMAXLEN]    = "aol0_modevalOL_buff";
static char     p_inwfs[FUNCTION_PARAMETER_STRMAXLEN]   = "aol0_modevalWFS_buff";
static char     p_inog[FUNCTION_PARAMETER_STRMAXLEN]    = "";
static char     p_inmwfs[FUNCTION_PARAMETER_STRMAXLEN]  = "";
static char     p_inlim[FUNCTION_PARAMETER_STRMAXLEN]   = "";
static char     p_inpfres[FUNCTION_PARAMETER_STRMAXLEN] = "";
static char     p_inpfstat[FUNCTION_PARAMETER_STRMAXLEN] = "";
static char     p_inpfmat[FUNCTION_PARAMETER_STRMAXLEN] = "";
static char     p_inreghist[FUNCTION_PARAMETER_STRMAXLEN] = "";
static char     p_inrecgain[FUNCTION_PARAMETER_STRMAXLEN] = "";
static char     p_inrecvar[FUNCTION_PARAMETER_STRMAXLEN] = "";
static char     p_inq[FUNCTION_PARAMETER_STRMAXLEN]      = "";
static char     p_kernel[FUNCTION_PARAMETER_STRMAXLEN]   = "";
static float    p_fs_hz                                 = 1000.0f;
static float    p_latency_fr                            = 2.5f;
static float    p_og_scalar                             = 1.0f;
static int64_t  p_use_recgain_comp                      = 0;
static float    p_g_min                                 = 0.005f;
static float    p_g_max                                 = 0.80f;
static float    p_alpha_min                             = 0.90f;
static float    p_alpha_max                             = 0.9995f;
static float    p_alpha_max_hi                          = 0.0f;
static float    p_ms_max                                = 2.25f;
static float    p_lam_dm                                = 1.0e-4f;
static float    p_lam_slew                              = 0.0f;
static float    p_rv_gdc_scale                          = 60.0f;
static float    p_gdc_base                              = 3.0f;
static uint32_t p_pf_mode                               = 1;
static float    p_pf_mix_max                            = 0.98f;
static float    p_pf_prior_w                            = 0.0f;
static uint32_t p_pf_order                              = 24;
static uint32_t p_pf_blocksize                          = 32;
static float    p_pf_leak                               = 0.0f;
static uint32_t p_pf_leak_start                         = 64;
static float    p_tau_fast                              = 3.0f;
static float    p_tau_faint                             = 15.0f;
static float    p_snr_mid                               = 0.8f;
static int64_t  p_eb_enable                             = 1;
static float    p_eb_bw                                 = 1.6f;
static uint32_t p_n_free                                = 8;
static float    p_chg_ratio                             = 2.2f;
static int64_t  p_ring_enable                           = 1;
static float    p_ring_thresh                           = 0.12f;
static float    p_clip_thresh                           = 0.05f;
static float    p_ema_up                                = 0.30f;
static float    p_ema_down                              = 0.60f;
static int64_t  p_reset_stats                           = 0;
static int64_t  p_apply_gain                            = 0;
static int64_t  p_apply_mult                            = 0;
static int64_t  p_apply_pfmix                           = 0;
static float    p_loopgain_ref                          = 0.0f;
static float    p_loopmult_ref                          = 0.0f;
static float    p_pfmix_ref                             = 0.0f;

/* Output telemetry scalars */
static uint64_t o_n_updates   = 0;
static uint64_t o_applied_cnt = 0;
static uint64_t o_chg_cnt     = 0;
static uint64_t o_reg_sw_cnt  = 0;
static uint64_t o_ring_cnt    = 0;
static uint32_t o_n_modes     = 0;
static uint32_t o_n_cand      = 0;
static uint32_t o_kern_mode   = 0;
static float    o_g_med       = 0.0f;
static float    o_g_lo_med    = 0.0f;
static float    o_g_hi_med    = 0.0f;
static float    o_a_med       = 0.98f;
static float    o_a_lo_med    = 0.98f;
static float    o_a_hi_med    = 0.98f;
static float    o_mu_med      = 0.0f;
static float    o_mu_lo_med   = 0.0f;
static float    o_mu_hi_med   = 0.0f;
static float    o_geff_med    = 0.0f;
static float    o_bw_med_hz   = 0.0f;
static float    o_dc_uncorr_med = 0.0f;
static float    o_snr_med     = 0.0f;
static float    o_tau_med_s   = 0.0f;
static float    o_ol_rms      = 0.0f;
static float    o_pred_rms    = 0.0f;
static float    o_var_red_pct = 0.0f;
static float    o_solve_ms    = 0.0f;
static uint32_t o_cmodes_rot_m = 0;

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
    X(".gdc_base", &p_gdc_base, FPTYPE_FLOAT32, 0,                                                \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "baseline Wiener static DC windup budget G0/kappa + sig^2/(3*bar_opt*kappa)^2 (<=0=off)")   \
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
    X(".eb_enable", &p_eb_enable, FPTYPE_ONOFF, 0,                                                \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "James-Stein radial EB pooling") \
    X(".eb_bw", &p_eb_bw, FPTYPE_FLOAT32, 0,                                                      \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "radial EB bandwidth sqrt(m+1)") \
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
 * 2.  HELPERS (FFT, MEDIAN, KERNEL LOADER, PLANT STABILITY GRID)
 * ============================================================= */

static void mopt_fft1d_c2c(float *re_im, uint32_t n)
{
    /* In-place radix-2 Cooley-Tukey forward FFT (n power of 2 >= 2) */
    uint32_t j = 0;
    for (uint32_t i = 1; i < n; i++)
    {
        uint32_t bit = n >> 1;
        for (; j & bit; bit >>= 1)
        {
            j ^= bit;
        }
        j ^= bit;
        if (i < j)
        {
            float tr          = re_im[2u * i];
            float ti          = re_im[2u * i + 1u];
            re_im[2u * i]      = re_im[2u * j];
            re_im[2u * i + 1u] = re_im[2u * j + 1u];
            re_im[2u * j]      = tr;
            re_im[2u * j + 1u] = ti;
        }
    }
    for (uint32_t len = 2; len <= n; len <<= 1)
    {
        double ang  = -2.0 * M_PI / (double) len;
        float  wlr  = (float) cos(ang);
        float  wli  = (float) sin(ang);
        uint32_t h  = len >> 1;
        for (uint32_t i = 0; i < n; i += len)
        {
            float wr = 1.0f;
            float wi = 0.0f;
            for (uint32_t k = 0; k < h; k++)
            {
                uint32_t i0 = 2u * (i + k);
                uint32_t i1 = 2u * (i + k + h);
                float    ur = re_im[i0];
                float    ui = re_im[i0 + 1u];
                float    vr = re_im[i1] * wr - re_im[i1 + 1u] * wi;
                float    vi = re_im[i1] * wi + re_im[i1 + 1u] * wr;
                re_im[i0]      = ur + vr;
                re_im[i0 + 1u] = ui + vi;
                re_im[i1]      = ur - vr;
                re_im[i1 + 1u] = ui - vi;
                float nwr      = wr * wlr - wi * wli;
                wi             = wr * wli + wi * wlr;
                wr             = nwr;
            }
        }
    }
}

static int mopt_cmp_f64(const void *a, const void *b)
{
    double da = *(const double *) a;
    double db = *(const double *) b;
    return (da > db) - (da < db);
}

static float mopt_median_f64(double *vals, uint32_t n)
{
    if (n == 0)
    {
        return 0.0f;
    }
    qsort(vals, n, sizeof(double), mopt_cmp_f64);
    if ((n & 1u) != 0u)
    {
        return (float) vals[n / 2u];
    }
    return (float) (0.5 * (vals[n / 2u - 1u] + vals[n / 2u]));
}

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

typedef struct
{
    uint32_t mode;  /* 0=2tap, 1=uniform FIR, 2=per-mode diag FIR */
    uint32_t ntaps;
    uint32_t nmode;
    float   *h_diag; /* [ntaps * nmode] (when mode==1, nmode==1) */
} MOPT_KERN;

static void mopt_kern_free(MOPT_KERN *k)
{
    free(k->h_diag);
    memset(k, 0, sizeof(*k));
}

static int mopt_load_kernel(MOPT_KERN *k, uint32_t nbmode, const char *raw_path)
{
    mopt_kern_free(k);
    if (raw_path == NULL || raw_path[0] == '\0' || strcmp(raw_path, "none") == 0)
    {
        return 0;
    }

#ifdef USE_CFITSIO
    const char *path   = (raw_path[0] == '!') ? (raw_path + 1) : raw_path;
    fitsfile   *fptr   = NULL;
    int         status = 0;
    if (fits_open_file(&fptr, path, READONLY, &status) != 0)
    {
        fprintf(stderr, "modalopt: cannot open kernel '%s'\n", path);
        return -1;
    }
    int  naxis    = 0;
    long naxes[3] = { 1, 1, 1 };
    fits_get_img_dim(fptr, &naxis, &status);
    if (status != 0 || (naxis != 2 && naxis != 3))
    {
        fits_close_file(fptr, &status);
        return -1;
    }
    fits_get_img_size(fptr, naxis, naxes, &status);
    if (status != 0)
    {
        fits_close_file(fptr, &status);
        return -1;
    }

    LONGLONG nelem = (LONGLONG) naxes[0] * (LONGLONG) naxes[1] *
                     ((naxis == 3) ? (LONGLONG) naxes[2] : 1LL);
    float *raw = (float *) malloc(sizeof(float) * (size_t) nelem);
    if (raw == NULL)
    {
        fits_close_file(fptr, &status);
        return -1;
    }
    int anynul = 0;
    fits_read_img(fptr, TFLOAT, 1, nelem, NULL, raw, &anynul, &status);
    fits_close_file(fptr, &status);
    if (status != 0)
    {
        free(raw);
        return -1;
    }

    if (naxis == 2)
    {
        uint32_t f_nin = (uint32_t) naxes[0];
        uint32_t f_L   = (uint32_t) naxes[1];
        if (f_nin == 0 || f_L < 2 || f_L > MOPT_MAX_TAPS)
        {
            free(raw);
            return -1;
        }
        if (f_nin == 1)
        {
            float *hd = (float *) calloc(f_L, sizeof(float));
            if (hd == NULL)
            {
                free(raw);
                return -1;
            }
            for (uint32_t l = 0; l < f_L; l++)
            {
                hd[l] = raw[l];
            }
            free(raw);
            k->mode   = 1;
            k->ntaps  = f_L;
            k->nmode  = 1;
            k->h_diag = hd;
            return 0;
        }
        uint32_t n_dyn = (f_nin < nbmode) ? f_nin : nbmode;
        float   *hd    = (float *) calloc((size_t) f_L * n_dyn, sizeof(float));
        if (hd == NULL)
        {
            free(raw);
            return -1;
        }
        for (uint32_t l = 0; l < f_L; l++)
        {
            for (uint32_t m = 0; m < n_dyn; m++)
            {
                hd[(size_t) l * n_dyn + m] = raw[(size_t) l * f_nin + m];
            }
        }
        free(raw);
        k->mode   = 2;
        k->ntaps  = f_L;
        k->nmode  = n_dyn;
        k->h_diag = hd;
        return 0;
    }

    /* 3D MIMO kernel [N_in, N_in, L]: extract per-mode diagonal impulse h_{m,m}[l] */
    uint32_t f_nin = (uint32_t) naxes[0];
    uint32_t f_ns  = (uint32_t) naxes[1];
    uint32_t f_L   = (uint32_t) naxes[2];
    if (f_nin == 0 || f_nin != f_ns || f_L < 2 || f_L > MOPT_MAX_TAPS)
    {
        free(raw);
        return -1;
    }
    if (f_nin == 1)
    {
        float *hd = (float *) calloc(f_L, sizeof(float));
        if (hd == NULL)
        {
            free(raw);
            return -1;
        }
        for (uint32_t l = 0; l < f_L; l++)
        {
            hd[l] = raw[l];
        }
        free(raw);
        k->mode   = 1;
        k->ntaps  = f_L;
        k->nmode  = 1;
        k->h_diag = hd;
        return 0;
    }

    uint32_t n_dyn = (f_nin < nbmode) ? f_nin : nbmode;
    float   *hd    = (float *) calloc((size_t) f_L * n_dyn, sizeof(float));
    if (hd == NULL)
    {
        free(raw);
        return -1;
    }
    for (uint32_t l = 0; l < f_L; l++)
    {
        for (uint32_t m = 0; m < n_dyn; m++)
        {
            hd[(size_t) l * n_dyn + m] = raw[((size_t) l * f_nin + m) * f_nin + m];
        }
    }
    free(raw);
    k->mode   = 2;
    k->ntaps  = f_L;
    k->nmode  = n_dyn;
    k->h_diag = hd;
    return 0;
#else
    (void) nbmode;
    return -1;
#endif
}

/* Evaluate plant H(e^{iw}) for either a causal FIR vector h[1..L-1] or 2-tap fractional delay */
static void mopt_eval_plant_resp(const float *h_taps,
                                 uint32_t     ntaps,
                                 double       lat_fr,
                                 const double *w_rad,
                                 uint32_t     nf,
                                 double      *hr_out,
                                 double      *hi_out)
{
    if (h_taps != NULL && ntaps >= 2)
    {
        for (uint32_t k = 0; k < nf; k++)
        {
            double w  = w_rad[k];
            double re = 0.0;
            double im = 0.0;
            for (uint32_t l = 1; l < ntaps; l++)
            {
                double hl = (double) h_taps[l];
                if (fabs(hl) < 1.0e-12)
                {
                    continue;
                }
                double ang = w * (double) l;
                re        += hl * cos(ang);
                im        -= hl * sin(ang);
            }
            hr_out[k] = re;
            hi_out[k] = im;
        }
        return;
    }

    double lat = (lat_fr < 1.0) ? 1.0 : ((lat_fr > 24.0) ? 24.0 : lat_fr);
    int    di  = (int) floor(lat);
    double df  = lat - (double) di;
    double w0  = 1.0 - df;
    for (uint32_t k = 0; k < nf; k++)
    {
        double w  = w_rad[k];
        double a0 = w * (double) di;
        double a1 = w * (double) (di + 1);
        hr_out[k] = w0 * cos(a0) + df * cos(a1);
        hi_out[k] = -(w0 * sin(a0) + df * sin(a1));
    }
}

/* Exact Nyquist Argument-Principle stability & modulus-margin check on dense [0..pi] grid */
static int mopt_is_stable_pair(double        g_eff,
                               double        alpha,
                               double        ms_max,
                               const double *hd_r,
                               const double *hd_i,
                               const double *cos_wd,
                               const double *sin_wd)
{
    if (alpha < 0.0 || alpha >= 0.99995 || g_eff < 0.0)
    {
        return 0;
    }
    if (g_eff == 0.0)
    {
        return 1;
    }

    double prev_ang = 0.0;
    double wind     = 0.0;
    for (uint32_t k = 0; k < MOPT_DENSE_NF; k++)
    {
        double dr = 1.0 - alpha * cos_wd[k];
        double di = alpha * sin_wd[k];
        double d2 = dr * dr + di * di;
        if (d2 < 1.0e-18)
        {
            return 0;
        }
        double nr  = g_eff * hd_r[k];
        double ni  = g_eff * hd_i[k];
        /* 1 + L = (D + N) / D */
        double clr = dr + nr;
        double cli = di + ni;
        double cl2 = clr * clr + cli * cli;
        if (cl2 < 1.0e-16)
        {
            return 0;
        }
        double etf_mag = sqrt(d2 / cl2);
        if (etf_mag > ms_max)
        {
            return 0;
        }
        /* Complex ratio 1 + L = (clr + i*cli) / (dr + i*di) */
        double rr  = (clr * dr + cli * di) / d2;
        double ri  = (cli * dr - clr * di) / d2;
        double ang = atan2(ri, rr);
        if (k == 0)
        {
            if (rr <= 0.0)
            {
                return 0;
            }
            prev_ang = ang;
        }
        else
        {
            double da = ang - prev_ang;
            if (da > M_PI)
            {
                da -= 2.0 * M_PI;
            }
            else if (da < -M_PI)
            {
                da += 2.0 * M_PI;
            }
            wind    += da;
            prev_ang = ang;
        }
    }
    /* Zero unstable closed-loop poles iff net upper-half winding of (1 + L) is 0 */
    if (fabs(wind) > 0.35 * M_PI)
    {
        return 0;
    }
    return 1;
}

/* Fisher-conditioned static DC integrator windup ceiling G_DC = g_eff / (1 - alpha) <= G0 / kappa_m
 * where kappa_m = sqrt(wfsRecVar[m] / wfsRecVar_lo) is the modal WFS condition number.
 * Prevents uncorrectable spider/edge Gibbs residuals from winding up mid/high-order modes on
 * bright, slow targets while preserving full low-order DC rejection (|S(0)| < 1%). */
static inline double mopt_rv_gdc_max(double rv_m, double rv_lo_ref)
{
    if (p_rv_gdc_scale <= 0.0f || rv_lo_ref <= 1.0e-24 || rv_m <= 2.0 * rv_lo_ref)
    {
        return 1.0e9;
    }
    double kappa = sqrt(rv_m / rv_lo_ref);
    double gdc   = (double) p_rv_gdc_scale / kappa;
    if (gdc < 2.0)
    {
        gdc = 2.0;
    }
    return gdc;
}

typedef struct
{
    uint32_t ncand;
    uint32_t nf;
    float    g_eff[MOPT_MAX_CAND];
    float    alpha[MOPT_MAX_CAND];
    float   *etf2;   /* [ncand * nf] row-major */
    float   *ctf2;   /* [ncand * nf] row-major */
    float   *cslew;  /* [ncand * nf] = ctf2 * (1 + 16 sin^2(w/2)) */
    float   *wt_mat; /* [ncand * nf] = etf2 + lam_dm * ctf2 */
    float   *cint_r;   /* [ncand * nf] Re(C_int(z)) for optional eofPFmat prior */
    float   *cint_i;   /* [ncand * nf] Im(C_int(z)) for optional eofPFmat prior */
    float   *h2_plant; /* [nf] |H_plant(w)|^2 clamped to [0.06, 1.0] for PF slew deconv */
} MOPT_GRID;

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

static const double MOPT_G_BASE[MOPT_N_G_GRID] = {
    0.0,  0.015, 0.03, 0.05, 0.08, 0.12, 0.16, 0.21, 0.26,
    0.32, 0.38,  0.44, 0.50, 0.56, 0.62, 0.68, 0.74, 0.82
};
static const double MOPT_A_BASE[MOPT_N_A_GRID] = {
    0.75, 0.82, 0.88, 0.92, 0.95, 0.97, 0.985, 0.992, 0.9965, 0.9995
};

static uint32_t mopt_build_grid(MOPT_GRID    *gr,
                                const float  *h_taps,
                                uint32_t      ntaps,
                                double        lat_fr,
                                double        alpha_min,
                                double        alpha_max,
                                double        ms_max,
                                const double *w_comb,
                                uint32_t      nf,
                                const double *w_dense,
                                const double *cos_wd,
                                const double *sin_wd)
{
    double hd_r[MOPT_DENSE_NF];
    double hd_i[MOPT_DENSE_NF];
    mopt_eval_plant_resp(h_taps, ntaps, lat_fr, w_dense, MOPT_DENSE_NF, hd_r, hd_i);

    double *hc_r  = (double *) malloc(sizeof(double) * nf);
    double *hc_i  = (double *) malloc(sizeof(double) * nf);
    double *cos_c = (double *) malloc(sizeof(double) * nf);
    double *sin_c = (double *) malloc(sizeof(double) * nf);
    if (!hc_r || !hc_i || !cos_c || !sin_c)
    {
        free(hc_r);
        free(hc_i);
        free(cos_c);
        free(sin_c);
        gr->ncand = 0;
        return 0;
    }
    mopt_eval_plant_resp(h_taps, ntaps, lat_fr, w_comb, nf, hc_r, hc_i);
    for (uint32_t k = 0; k < nf; k++)
    {
        cos_c[k] = cos(w_comb[k]);
        sin_c[k] = sin(w_comb[k]);
        if (gr->h2_plant != NULL)
        {
            double h2 = hc_r[k] * hc_r[k] + hc_i[k] * hc_i[k];
            if (h2 < 0.06)
            {
                h2 = 0.06;
            }
            if (h2 > 1.0)
            {
                h2 = 1.0;
            }
            gr->h2_plant[k] = (float) h2;
        }
    }

    /* Build clamped unique alpha candidates spanning [alpha_min, alpha_max] */
    double   a_list[MOPT_N_A_GRID + 2];
    uint32_t na   = 0;
    double   amin = (alpha_min < 0.50) ? 0.50 : ((alpha_min > 0.999) ? 0.999 : alpha_min);
    double   amax = (alpha_max < amin) ? amin : ((alpha_max > 0.9999) ? 0.9999 : alpha_max);
    a_list[na++]  = amin;
    for (uint32_t ia = 0; ia < MOPT_N_A_GRID; ia++)
    {
        double av = MOPT_A_BASE[ia];
        if (av > amin + 1.0e-4 && av < amax - 1.0e-4)
        {
            a_list[na++] = av;
        }
    }
    if (amax > amin + 1.0e-4)
    {
        a_list[na++] = amax;
    }

    uint32_t nc = 0;
    for (uint32_t ia = 0; ia < na; ia++)
    {
        double av = a_list[ia];
        for (uint32_t ig = 0; ig < MOPT_N_G_GRID; ig++)
        {
            double gv = MOPT_G_BASE[ig];
            if (nc >= MOPT_MAX_CAND)
            {
                break;
            }
            if (!mopt_is_stable_pair(gv, av, ms_max, hd_r, hd_i, cos_wd, sin_wd))
            {
                continue;
            }
            gr->g_eff[nc] = (float) gv;
            gr->alpha[nc] = (float) av;
            float *erow   = &gr->etf2[(size_t) nc * nf];
            float *crow   = &gr->ctf2[(size_t) nc * nf];
            float *srow   = &gr->cslew[(size_t) nc * nf];
            float *cr_row = &gr->cint_r[(size_t) nc * nf];
            float *ci_row = &gr->cint_i[(size_t) nc * nf];
            for (uint32_t k = 0; k < nf; k++)
            {
                double dr    = 1.0 - av * cos_c[k];
                double di    = av * sin_c[k];
                double d2    = dr * dr + di * di;
                double clr   = dr + gv * hc_r[k];
                double cli   = di + gv * hc_i[k];
                double cl2   = clr * clr + cli * cli;
                double sw    = sin(0.5 * w_comb[k]);
                double slew4 = 16.0 * sw * sw;
                erow[k]      = (float) ((cl2 > 1.0e-15) ? (d2 / cl2) : 1.0);
                crow[k]      = (float) ((cl2 > 1.0e-15) ? ((gv * gv) / cl2) : 0.0);
                srow[k]      = crow[k] * (float) (1.0 + slew4);
                cr_row[k]    = (float) ((cl2 > 1.0e-15) ? ((gv * clr) / cl2) : 0.0);
                ci_row[k]    = (float) ((cl2 > 1.0e-15) ? ((-gv * cli) / cl2) : 0.0);
            }
            nc++;
        }
    }

    gr->ncand = nc;
    gr->nf    = nf;
    free(hc_r);
    free(hc_i);
    free(cos_c);
    free(sin_c);
    return nc;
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

/* ================================================================
 * 3.  MAIN COMPUTE UNIT
 * ============================================================= */

static MILK_HOT errno_t modalopt_compute(const MILK_RUNNABLE *self)
{
    if (dcfpsptr != NULL)
    {
        fpsresync_fps_to_modvar(dcfpsptr, dcfpsbindings, dcfpsnbindings, 1);
    }

    o_n_updates   = 0;
    o_applied_cnt = 0;
    o_chg_cnt     = 0;
    o_reg_sw_cnt  = 0;
    o_ring_cnt    = 0;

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
    o_n_modes = NBmode;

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

    int   pf_cfg_en   = (p_inpfres[0] != '\0' && strcmp(p_inpfres, "none") != 0);
    int   has_pfres   = 0;
    IMGID imgpfres    = { .ID = -1 };
    if (pf_cfg_en && mopt_try_attach_shm(p_inpfres, &imgpfres, dcimg, dcnimg) &&
        imgpfres.im != NULL && imgpfres.md[0].size[0] == NBmode &&
        mopt_slice_frames(imgpfres.im) >= 16u)
    {
        has_pfres = 1;
    }

    int   has_pfstat = 0;
    IMGID imgpfstat  = { .ID = -1 };
    if (mopt_try_attach_shm(p_inpfstat, &imgpfstat, dcimg, dcnimg) &&
        imgpfstat.im != NULL && imgpfstat.md[0].size[0] >= NBmode)
    {
        has_pfstat = 1;
    }

    int   has_pfmat = 0;
    IMGID imgpfmat  = { .ID = -1 };
    if (mopt_try_attach_shm(p_inpfmat, &imgpfmat, dcimg, dcnimg) &&
        imgpfmat.im != NULL && imgpfmat.md[0].naxis >= 2 && imgpfmat.md[0].size[1] >= NBmode)
    {
        has_pfmat = 1;
    }

    int   has_reghist = 0;
    IMGID imgreghist  = { .ID = -1 };
    if (mopt_try_attach_shm(p_inreghist, &imgreghist, dcimg, dcnimg) &&
        imgreghist.im != NULL && imgreghist.md[0].naxis >= 2 &&
        imgreghist.md[0].size[0] >= 16u && imgreghist.md[0].size[1] >= 1u)
    {
        has_reghist = 1;
    }

    int   has_recgain = 0;
    IMGID imgrecgain  = { .ID = -1 };
    if (mopt_try_attach_shm(p_inrecgain, &imgrecgain, dcimg, dcnimg) &&
        imgrecgain.im != NULL && imgrecgain.md[0].size[0] >= NBmode)
    {
        has_recgain = 1;
    }

    int   has_recvar = 0;
    IMGID imgrecvar  = { .ID = -1 };
    if (mopt_try_attach_shm(p_inrecvar, &imgrecvar, dcimg, dcnimg) &&
        imgrecvar.im != NULL && imgrecvar.md[0].size[0] >= NBmode)
    {
        has_recvar = 1;
    }

    int      q_cfg_en    = (p_inq[0] != '\0' && strcmp(p_inq, "none") != 0);
    int      has_inq     = 0;
    IMGID    imgq        = { .ID = -1 };
    IMGID    img_rot_ga  = { .ID = -1 };
    uint32_t rot_M       = 0;
    uint64_t rot_q_cnt0  = 0;
    uint32_t rot_n_upd   = 0;
    float   *rot_A_in    = NULL;
    float   *rot_A_tmp   = NULL;
    float   *rot_z_ol    = NULL;
    float   *rot_pow_ema = NULL;
    float   *rot_g_pub   = NULL;
    float   *rot_a_pub   = NULL;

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
    o_kern_mode = kern.mode;

    /* Connect diagnostic output streams + mfilt gain/mult/PFmix streams */
    char  sname[STRINGMAXLEN_STREAMNAME];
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

    /* Configure 2-band Parseval frequency grid geometry */
    double fs_cur = (p_fs_hz > 10.0f) ? (double) p_fs_hz : 1000.0;
    /* Choose power-of-2 decimation so fs_dec ~ 50..125 Hz and divides slice_len cleanly */
    uint32_t decim = 16u;
    if (fs_cur < 200.0)
    {
        decim = 2u;
    }
    else if (fs_cur < 450.0)
    {
        decim = 4u;
    }
    else if (fs_cur < 900.0)
    {
        decim = 8u;
    }
    while (decim > 1u && slice_len < decim * 4u)
    {
        decim >>= 1u;
    }
    uint32_t nseg_hi = MOPT_NSEG_HI;
    while (nseg_hi > slice_len && nseg_hi > 32u)
    {
        nseg_hi >>= 1u;
    }
    uint32_t nf_hi_all = nseg_hi / 2u + 1u;
    double   fs_dec    = fs_cur / (double) decim;
    double   df_lo     = fs_dec / (double) MOPT_L_DEC;
    double   df_hi     = fs_cur / (double) nseg_hi;
    double   f_split   = (3.0 * df_hi > 12.0) ? (3.0 * df_hi) : 12.0;
    if (f_split > 0.35 * fs_dec)
    {
        f_split = 0.35 * fs_dec;
    }
    uint32_t k_lo_end = (uint32_t) ceil(f_split / df_lo);
    if (k_lo_end < 2u)
    {
        k_lo_end = 2u;
    }
    if (k_lo_end > MOPT_L_DEC / 2u - 1u)
    {
        k_lo_end = MOPT_L_DEC / 2u - 1u;
    }
    double   f_lo_cut   = ((double) k_lo_end - 0.5) * df_lo;
    uint32_t k_hi_start = (uint32_t) floor(f_lo_cut / df_hi + 0.5);
    if (k_hi_start < 1u)
    {
        k_hi_start = 1u;
    }
    if (k_hi_start >= nf_hi_all - 2u)
    {
        k_hi_start = nf_hi_all - 2u;
    }
    double splice_w0 = (((double) k_hi_start + 0.5) * df_hi - f_lo_cut) / df_hi;
    if (splice_w0 < 0.15)
    {
        splice_w0 = 0.15;
    }
    else if (splice_w0 > 1.5)
    {
        splice_w0 = 1.5;
    }

    uint32_t n_hi_keep = nf_hi_all - k_hi_start;
    uint32_t nf_comb   = k_lo_end + n_hi_keep; /* bin 0 = DC, 1..k_lo_end-1 = lo, rest = hi */

    double *w_comb       = (double *) malloc(sizeof(double) * nf_comb);
    double *slew_w       = (double *) malloc(sizeof(double) * nf_comb);
    double *sinc2_inv    = (double *) malloc(sizeof(double) * k_lo_end);
    double *w_dense      = (double *) malloc(sizeof(double) * MOPT_DENSE_NF);
    double *cos_wd       = (double *) malloc(sizeof(double) * MOPT_DENSE_NF);
    double *sin_wd       = (double *) malloc(sizeof(double) * MOPT_DENSE_NF);
    double *w_diag       = (double *) malloc(sizeof(double) * MOPT_DIAG_NF);
    double *f_diag       = (double *) malloc(sizeof(double) * MOPT_DIAG_NF);
    double *hd_diag_r    = (double *) malloc(sizeof(double) * MOPT_DIAG_NF);
    double *hd_diag_i    = (double *) malloc(sizeof(double) * MOPT_DIAG_NF);
    double *cos_dp       = (double *) malloc(sizeof(double) * MOPT_DIAG_NF * MOPT_MAX_PF_TAPS);
    double *sin_dp       = (double *) malloc(sizeof(double) * MOPT_DIAG_NF * MOPT_MAX_PF_TAPS);
    float  *geff_out     = (float *) calloc(NBmode, sizeof(float));
    float  *bw_out       = (float *) calloc(NBmode, sizeof(float));
    float  *dc_out       = (float *) calloc(NBmode, sizeof(float));
    float  *hann_hi      = (float *) malloc(sizeof(float) * nseg_hi);
    float  *hann_dec     = (float *) malloc(sizeof(float) * MOPT_L_DEC);

    MOPT_GRID grid;
    memset(&grid, 0, sizeof(grid));
    grid.etf2   = (float *) calloc((size_t) MOPT_MAX_CAND * nf_comb, sizeof(float));
    grid.ctf2   = (float *) calloc((size_t) MOPT_MAX_CAND * nf_comb, sizeof(float));
    grid.cslew  = (float *) calloc((size_t) MOPT_MAX_CAND * nf_comb, sizeof(float));
    grid.wt_mat = (float *) calloc((size_t) MOPT_MAX_CAND * nf_comb, sizeof(float));
    grid.cint_r   = (float *) calloc((size_t) MOPT_MAX_CAND * nf_comb, sizeof(float));
    grid.cint_i   = (float *) calloc((size_t) MOPT_MAX_CAND * nf_comb, sizeof(float));
    grid.h2_plant = (float *) calloc(nf_comb, sizeof(float));

    /* Per-mode workspaces & persistent sufficient statistics */
    float *tmp_ol = (float *) calloc((size_t) slice_len * NBmode, sizeof(float));
    float *tmp_wfs =
        has_wfs ? (float *) calloc((size_t) slice_len * NBmode, sizeof(float)) : NULL;
    float *tmp_pfres =
        pf_cfg_en ? (float *) calloc((size_t) slice_len * NBmode, sizeof(float)) : NULL;
    float *dec_ring = (float *) calloc((size_t) MOPT_L_DEC * NBmode, sizeof(float));
    float *dec_ring_pf =
        pf_cfg_en ? (float *) calloc((size_t) MOPT_L_DEC * NBmode, sizeof(float)) : NULL;
    float *pow_sl  = (float *) calloc((size_t) nf_comb * NBmode, sizeof(float));
    float *pow_ema = (float *) calloc((size_t) nf_comb * NBmode, sizeof(float));
    float *pow_ol_pf_sl =
        pf_cfg_en ? (float *) calloc((size_t) nf_comb * NBmode, sizeof(float)) : NULL;
    float *pow_ol_pf_ema =
        pf_cfg_en ? (float *) calloc((size_t) nf_comb * NBmode, sizeof(float)) : NULL;
    float *pow_res_sl =
        pf_cfg_en ? (float *) calloc((size_t) nf_comb * NBmode, sizeof(float)) : NULL;
    float *pow_res_ema =
        pf_cfg_en ? (float *) calloc((size_t) nf_comb * NBmode, sizeof(float)) : NULL;
    float *xre_or_sl =
        pf_cfg_en ? (float *) calloc((size_t) nf_comb * NBmode, sizeof(float)) : NULL;
    float *xre_or_ema =
        pf_cfg_en ? (float *) calloc((size_t) nf_comb * NBmode, sizeof(float)) : NULL;
    float *cost_mat = (float *) calloc((size_t) MOPT_MAX_CAND * NBmode, sizeof(float));
    float *cost_ctf = (float *) calloc((size_t) MOPT_MAX_CAND * NBmode, sizeof(float));
    float *cost_eb  = (float *) calloc((size_t) MOPT_MAX_CAND * NBmode, sizeof(float));
    float *cost_ol_pf =
        pf_cfg_en ? (float *) calloc((size_t) MOPT_MAX_CAND * NBmode, sizeof(float)) : NULL;
    float *cost_res =
        pf_cfg_en ? (float *) calloc((size_t) MOPT_MAX_CAND * NBmode, sizeof(float)) : NULL;
    float *cost_x =
        pf_cfg_en ? (float *) calloc((size_t) MOPT_MAX_CAND * NBmode, sizeof(float)) : NULL;
    float *cost_ol_eb =
        pf_cfg_en ? (float *) calloc((size_t) MOPT_MAX_CAND * NBmode, sizeof(float)) : NULL;
    float *cost_res_eb =
        pf_cfg_en ? (float *) calloc((size_t) MOPT_MAX_CAND * NBmode, sizeof(float)) : NULL;
    float *cost_x_eb =
        pf_cfg_en ? (float *) calloc((size_t) MOPT_MAX_CAND * NBmode, sizeof(float)) : NULL;
    float *cost_ol_pool =
        pf_cfg_en ? (float *) calloc((size_t) MOPT_MAX_CAND * NBmode, sizeof(float)) : NULL;
    float *cost_res_pool =
        pf_cfg_en ? (float *) calloc((size_t) MOPT_MAX_CAND * NBmode, sizeof(float)) : NULL;
    float *cost_x_pool =
        pf_cfg_en ? (float *) calloc((size_t) MOPT_MAX_CAND * NBmode, sizeof(float)) : NULL;
    float    *nvar_sl      = (float *) calloc(NBmode, sizeof(float));
    float    *nvar_ema     = (float *) calloc(NBmode, sizeof(float));
    float    *rv_ol_vec    = (float *) calloc(NBmode, sizeof(float));
    float    *rv_anom      = (float *) calloc(NBmode, sizeof(float));
    float    *d_lam_m      = (float *) calloc(NBmode, sizeof(float));
    float    *pf_hf_var    = (float *) calloc(NBmode, sizeof(float));
    float    *ol_ms_sl     = (float *) calloc(NBmode, sizeof(float));
    float    *ol_tot_vec   = (float *) calloc(NBmode, sizeof(float));
    float    *wfs_ms_sl    = (float *) calloc(NBmode, sizeof(float));
    float    *wfs_var_ema  = (float *) calloc(NBmode, sizeof(float));
    float    *gdc_cap_vec  = (float *) calloc(NBmode, sizeof(float));
    float    *n_eff_m      = (float *) calloc(NBmode, sizeof(float));
    float    *n_eff_pf     = (float *) calloc(NBmode, sizeof(float));
    uint32_t *pf_dec_valid = (uint32_t *) calloc(NBmode, sizeof(uint32_t));
    uint8_t  *pf_active    = (uint8_t *) calloc(NBmode, sizeof(uint8_t));
    uint8_t  *pf_was_act   = (uint8_t *) calloc(NBmode, sizeof(uint8_t));
    float    *mode_snr     = (float *) calloc(NBmode, sizeof(float));
    float    *tau_mem_m    = (float *) calloc(NBmode, sizeof(float));
    float    *g_pub        = (float *) calloc(NBmode, sizeof(float));
    float    *a_pub        = (float *) calloc(NBmode, sizeof(float));
    float    *mu_pub       = (float *) calloc(NBmode, sizeof(float));
    float    *g_tgt        = (float *) calloc(NBmode, sizeof(float));
    float    *a_tgt        = (float *) calloc(NBmode, sizeof(float));
    float    *mu_tgt       = (float *) calloc(NBmode, sizeof(float));
    float    *og_vec       = (float *) calloc(NBmode, sizeof(float));
    float    *pf_dc_vec    = (float *) calloc(NBmode, sizeof(float));
    float    *ring_scl     = (float *) calloc(NBmode, sizeof(float));
    float    *pf_ring_scl  = (float *) calloc(NBmode, sizeof(float));
    uint8_t  *ring_flg     = (uint8_t *) calloc(NBmode, sizeof(uint8_t));
    uint8_t  *ring_cln     = (uint8_t *) calloc(NBmode, sizeof(uint8_t));
    uint8_t  *pf_ring_cln  = (uint8_t *) calloc(NBmode, sizeof(uint8_t));
    double   *med_buf      = (double *) calloc(NBmode, sizeof(double));
    float    *dc_wfs       = (float *) calloc(NBmode, sizeof(float));
    float    *r_coord      = (float *) calloc(NBmode, sizeof(float));
    uint32_t *eb_bof       = (uint32_t *) calloc(NBmode, sizeof(uint32_t));
    double   *eb_bin_y     = (double *) calloc((size_t) MOPT_EB_NBINS * MOPT_MAX_CAND,
                                               sizeof(double));
    double   *eb_sm_y      = (double *) calloc((size_t) MOPT_EB_NBINS * MOPT_MAX_CAND,
                                               sizeof(double));
    double   *eb_bin_a =
        pf_cfg_en ? (double *) calloc((size_t) MOPT_EB_NBINS * MOPT_MAX_CAND, sizeof(double))
                  : NULL;
    double *eb_bin_b =
        pf_cfg_en ? (double *) calloc((size_t) MOPT_EB_NBINS * MOPT_MAX_CAND, sizeof(double))
                  : NULL;
    double *eb_bin_d =
        pf_cfg_en ? (double *) calloc((size_t) MOPT_EB_NBINS * MOPT_MAX_CAND, sizeof(double))
                  : NULL;
    double *eb_sm_a =
        pf_cfg_en ? (double *) calloc((size_t) MOPT_EB_NBINS * MOPT_MAX_CAND, sizeof(double))
                  : NULL;
    double *eb_sm_b =
        pf_cfg_en ? (double *) calloc((size_t) MOPT_EB_NBINS * MOPT_MAX_CAND, sizeof(double))
                  : NULL;
    double *eb_sm_d =
        pf_cfg_en ? (double *) calloc((size_t) MOPT_EB_NBINS * MOPT_MAX_CAND, sizeof(double))
                  : NULL;

    int pf_alloc_ok = !pf_cfg_en ||
                      (tmp_pfres && dec_ring_pf && pow_ol_pf_sl && pow_ol_pf_ema && pow_res_sl &&
                       pow_res_ema && xre_or_sl && xre_or_ema && cost_ol_pf && cost_res &&
                       cost_x && cost_ol_eb && cost_res_eb && cost_x_eb && cost_ol_pool &&
                       cost_res_pool && cost_x_pool && eb_bin_a && eb_bin_b && eb_bin_d &&
                       eb_sm_a && eb_sm_b && eb_sm_d);

    if (!w_comb || !slew_w || !sinc2_inv || !w_dense || !cos_wd || !sin_wd || !w_diag ||
        !f_diag || !hd_diag_r || !hd_diag_i || !cos_dp || !sin_dp || !geff_out || !bw_out ||
        !dc_out || !hann_hi ||
        !hann_dec || !grid.etf2 || !grid.ctf2 || !grid.cslew || !grid.wt_mat || !grid.cint_r ||
        !grid.cint_i || !grid.h2_plant || !tmp_ol ||
        (has_wfs && !tmp_wfs) || !dec_ring || !pow_sl || !pow_ema || !cost_mat || !cost_ctf ||
        !cost_eb || !nvar_sl || !nvar_ema || !rv_ol_vec || !rv_anom || !d_lam_m || !pf_hf_var ||
        !ol_ms_sl || !ol_tot_vec || !wfs_ms_sl || !wfs_var_ema || !gdc_cap_vec || !n_eff_m ||
        !n_eff_pf || !pf_dec_valid || !pf_active || !pf_was_act ||
        !mode_snr || !tau_mem_m || !g_pub || !a_pub || !mu_pub || !g_tgt || !a_tgt || !mu_tgt ||
        !og_vec || !pf_dc_vec || !ring_scl || !pf_ring_scl || !ring_flg || !ring_cln || !pf_ring_cln ||
        !med_buf || !dc_wfs || !r_coord || !eb_bof || !eb_bin_y || !eb_sm_y || !pf_alloc_ok)
    {
        mopt_kern_free(&kern);
        free(w_comb);
        free(slew_w);
        free(sinc2_inv);
        free(w_dense);
        free(cos_wd);
        free(sin_wd);
        free(w_diag);
        free(f_diag);
        free(hd_diag_r);
        free(hd_diag_i);
        free(cos_dp);
        free(sin_dp);
        free(geff_out);
        free(bw_out);
        free(dc_out);
        free(hann_hi);
        free(hann_dec);
        free(grid.etf2);
        free(grid.ctf2);
        free(grid.cslew);
        free(grid.wt_mat);
        free(grid.cint_r);
        free(grid.cint_i);
        free(grid.h2_plant);
        free(tmp_ol);
        free(tmp_wfs);
        free(tmp_pfres);
        free(dec_ring);
        free(dec_ring_pf);
        free(pow_sl);
        free(pow_ema);
        free(pow_ol_pf_sl);
        free(pow_ol_pf_ema);
        free(pow_res_sl);
        free(pow_res_ema);
        free(xre_or_sl);
        free(xre_or_ema);
        free(cost_mat);
        free(cost_ctf);
        free(cost_eb);
        free(cost_ol_pf);
        free(cost_res);
        free(cost_x);
        free(cost_ol_eb);
        free(cost_res_eb);
        free(cost_x_eb);
        free(cost_ol_pool);
        free(cost_res_pool);
        free(cost_x_pool);
        free(nvar_sl);
        free(nvar_ema);
        free(rv_ol_vec);
        free(rv_anom);
        free(d_lam_m);
        free(pf_hf_var);
        free(ol_ms_sl);
        free(ol_tot_vec);
        free(wfs_ms_sl);
        free(wfs_var_ema);
        free(gdc_cap_vec);
        free(n_eff_m);
        free(n_eff_pf);
        free(pf_dec_valid);
        free(pf_active);
        free(pf_was_act);
        free(mode_snr);
        free(tau_mem_m);
        free(g_pub);
        free(a_pub);
        free(mu_pub);
        free(g_tgt);
        free(a_tgt);
        free(mu_tgt);
        free(og_vec);
        free(pf_dc_vec);
        free(ring_scl);
        free(pf_ring_scl);
        free(ring_flg);
        free(ring_cln);
        free(pf_ring_cln);
        free(med_buf);
        free(dc_wfs);
        free(r_coord);
        free(eb_bof);
        free(eb_bin_y);
        free(eb_sm_y);
        free(eb_bin_a);
        free(eb_bin_b);
        free(eb_bin_d);
        free(eb_sm_a);
        free(eb_sm_b);
        free(eb_sm_d);
        return RETURN_FAILURE;
    }

    /* Precompute frequency grids, Hann windows, and boxcar-decimation sinc^2 inversion */
    w_comb[0]    = 0.0;
    sinc2_inv[0] = 1.0;
    for (uint32_t k = 1; k < k_lo_end; k++)
    {
        double f_k   = (double) k * df_lo;
        w_comb[k]    = 2.0 * M_PI * f_k / fs_cur;
        double x     = M_PI * f_k / fs_dec;
        double s     = (x > 1.0e-8) ? (sin(x) / x) : 1.0;
        sinc2_inv[k] = 1.0 / (s * s);
    }
    for (uint32_t j = 0; j < n_hi_keep; j++)
    {
        double f_k          = (double) (k_hi_start + j) * df_hi;
        w_comb[k_lo_end + j] = 2.0 * M_PI * f_k / fs_cur;
    }
    uint32_t k_10hz = 1u;
    double   w_10hz = 2.0 * M_PI * 10.0 / fs_cur;
    double   d_10hz = 1.0e30;
    for (uint32_t k = 0; k < nf_comb; k++)
    {
        double sw = sin(0.5 * w_comb[k]);
        slew_w[k] = 4.0 * sw * sw;
        if (k >= 1u)
        {
            double diff = fabs(w_comb[k] - w_10hz);
            if (diff < d_10hz)
            {
                d_10hz = diff;
                k_10hz = k;
            }
        }
    }
    for (uint32_t k = 0; k < MOPT_DENSE_NF; k++)
    {
        double w  = M_PI * (double) k / (double) (MOPT_DENSE_NF - 1u);
        w_dense[k] = w;
        cos_wd[k]  = cos(w);
        sin_wd[k]  = sin(w);
    }
    /* Log+linear diagnostic frequency grid [0 .. fs/2] for combined (int+PF) BW & DC leak */
    f_diag[0] = 0.0;
    w_diag[0] = 0.0;
    {
        double f_min = 0.0005 * fs_cur;
        double f_max = 0.5 * fs_cur;
        double lr    = log(f_max / f_min);
        for (uint32_t k = 1; k < MOPT_DIAG_NF; k++)
        {
            double u  = (double) (k - 1u) / (double) (MOPT_DIAG_NF - 2u);
            double fk = f_min * exp(lr * u);
            if (k == MOPT_DIAG_NF - 1u)
            {
                fk = f_max;
            }
            f_diag[k] = fk;
            w_diag[k] = 2.0 * M_PI * fk / fs_cur;
        }
        for (uint32_t k = 0; k < MOPT_DIAG_NF; k++)
        {
            double wk = w_diag[k];
            for (uint32_t p = 0; p < MOPT_MAX_PF_TAPS; p++)
            {
                double ang                      = wk * (double) p;
                cos_dp[(size_t) k * MOPT_MAX_PF_TAPS + p] = cos(ang);
                sin_dp[(size_t) k * MOPT_MAX_PF_TAPS + p] = sin(ang);
            }
        }
    }
    double hann_hi_s2 = 0.0;
    for (uint32_t i = 0; i < nseg_hi; i++)
    {
        double w    = 0.5 * (1.0 - cos(2.0 * M_PI * (double) i / (double) nseg_hi));
        hann_hi[i]  = (float) w;
        hann_hi_s2 += w * w;
    }
    double hann_dec_s2 = 0.0;
    for (uint32_t i = 0; i < MOPT_L_DEC; i++)
    {
        double w     = 0.5 * (1.0 - cos(2.0 * M_PI * (double) i / (double) MOPT_L_DEC));
        hann_dec[i]  = (float) w;
        hann_dec_s2 += w * w;
    }

    /* High-frequency white-noise reference band [0.30, 0.44] fs_hz */
    uint32_t k_nf0 = (uint32_t) ceil(0.30 * (double) nseg_hi);
    uint32_t k_nf1 = (uint32_t) floor(0.44 * (double) nseg_hi);
    if (k_nf0 < 1u)
    {
        k_nf0 = 1u;
    }
    if (k_nf1 >= nf_hi_all - 1u)
    {
        k_nf1 = nf_hi_all - 2u;
    }
    if (k_nf1 <= k_nf0)
    {
        k_nf0 = nf_hi_all / 2u;
        k_nf1 = nf_hi_all - 1u;
    }
    double nf_bw_frac = (double) (k_nf1 - k_nf0 + 1u) / (double) (nseg_hi / 2u);

    /* Initialize per-mode state */
    for (uint32_t m = 0; m < NBmode; m++)
    {
        float g0 = img_mgain.im->array.F[m];
        float a0 = img_mmult.im->array.F[m];
        float u0 = (img_mpfmix.im->md[0].cnt0 > 0) ? img_mpfmix.im->array.F[m] : 0.0f;
        g_pub[m]       = (isfinite(g0) && g0 > 1.0e-4f && g0 < 1.5f) ? g0 : 0.20f;
        a_pub[m]       = (isfinite(a0) && a0 >= 0.5f && a0 < 1.0f) ? a0 : 0.98f;
        mu_pub[m]      = (isfinite(u0) && u0 >= 0.0f && u0 <= 1.0f) ? u0 : 0.0f;
        ring_scl[m]    = 1.0f;
        pf_ring_scl[m] = 1.0f;
        r_coord[m]     = sqrtf((float) (m + 1u));
        tau_mem_m[m]   = p_tau_fast;
    }

    /* Cache parameters that trigger plant-grid rebuild */
    float    prev_lat      = -1.0f;
    float    prev_amin     = -1.0f;
    float    prev_amax     = -1.0f;
    float    prev_msmax    = -1.0f;
    float    prev_lam_dm   = -1.0f;
    float    prev_lam_slew = -1.0f;
    uint32_t dec_head      = 0;
    uint32_t dec_fill      = 0;
    int      ema_inited    = 0;
    double   ref_tot       = 0.0;
    double   ref_noise     = 0.0;
    double   ref_recvar    = 0.0;
    double   prev_opt_v    = 0.0;
    int      ref_inited    = 0;
    int      ref_rv_inited = 0;
    int      reg_inited      = 0;
    int32_t  prev_reg_k      = -1;
    int32_t  prev_wl_sw      = 0;
    uint64_t last_reg_sw_upd = 0;
    uint32_t chg_streak      = 0;

    MILK_PROCINFO_INIT(self)
    MILK_PROCINFO_LOOPSTART(self)
    {
        struct timespec ts0, ts1;
        clock_gettime(CLOCK_MONOTONIC, &ts0);

        /* Lazy-attach optional companion streams created after modalopt startup */
        if (!has_og && mopt_try_attach_shm(p_inog, &imgog, dcimg, dcnimg) &&
            imgog.im != NULL && imgog.md[0].size[0] == NBmode)
        {
            has_og = 1;
        }
        if (!has_mwfs && mopt_try_attach_shm(p_inmwfs, &imgmwfs, dcimg, dcnimg) &&
            imgmwfs.im != NULL && imgmwfs.md[0].size[0] == NBmode)
        {
            has_mwfs = 1;
        }
        if (!has_lim && mopt_try_attach_shm(p_inlim, &imglim, dcimg, dcnimg) &&
            imglim.im != NULL && imglim.md[0].size[0] == NBmode)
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
            imgq.im != NULL && imgq.md[0].datatype == _DATATYPE_FLOAT &&
            imgq.md[0].naxis == 3 && imgq.md[0].size[0] > 0u &&
            imgq.md[0].size[0] <= NBmode && imgq.md[0].size[0] <= 256u &&
            imgq.md[0].size[1] == 2u * imgq.md[0].size[0] && imgq.md[0].size[2] == 2u)
        {
            rot_M       = imgq.md[0].size[0];
            rot_A_in    = (float *) calloc((size_t) rot_M * rot_M, sizeof(float));
            rot_A_tmp   = (float *) calloc((size_t) rot_M * rot_M, sizeof(float));
            rot_z_ol    = (float *) calloc((size_t) slice_len * rot_M, sizeof(float));
            rot_pow_ema = (float *) calloc((size_t) nf_hi_all * rot_M, sizeof(float));
            rot_g_pub   = (float *) calloc(rot_M, sizeof(float));
            rot_a_pub   = (float *) calloc(rot_M, sizeof(float));
            if (rot_A_in && rot_A_tmp && rot_z_ol && rot_pow_ema && rot_g_pub && rot_a_pub)
            {
                for (uint32_t j = 0; j < rot_M; j++)
                {
                    rot_A_in[(size_t) j * rot_M + j] = 1.0f;
                    rot_g_pub[j]                     = g_pub[j];
                    rot_a_pub[j]                     = a_pub[j];
                }
                char rga_name[STRINGMAXLEN_STREAMNAME];
                WRITE_IMAGENAME(rga_name, "aol%lu_cmodes_mopt_ga", p_loopindex);
                img_rot_ga     = stream_connect_create_2Df32(rga_name, rot_M, 2);
                has_inq        = 1;
                o_cmodes_rot_m = rot_M;
            }
            else
            {
                free(rot_A_in);
                free(rot_A_tmp);
                free(rot_z_ol);
                free(rot_pow_ema);
                free(rot_g_pub);
                free(rot_a_pub);
                rot_A_in = rot_A_tmp = rot_z_ol = rot_pow_ema = rot_g_pub = rot_a_pub = NULL;
                rot_M = 0;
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
        memcpy(tmp_ol, src_ol, sizeof(float) * (size_t) ns_ol * NBmode);

        uint32_t ns_wfs = 0;
        if (has_wfs)
        {
            const float *src_wfs = mopt_slice_ptr(imgwfs.im, NBmode, &ns_wfs);
            if (ns_wfs > slice_len)
            {
                ns_wfs = slice_len;
            }
            memcpy(tmp_wfs, src_wfs, sizeof(float) * (size_t) ns_wfs * NBmode);
        }

        int slice_has_pfres = 0;
        if (pf_cfg_en && has_pfres && imgpfres.md[0].cnt0 > 0)
        {
            const float *src_pf   = NULL;
            uint32_t     ns_pfres = 0;
            if (imgol.md[0].naxis == 3 && imgol.md[0].size[2] == 2 &&
                imgpfres.md[0].naxis == 3 && imgpfres.md[0].size[2] == 2 &&
                imgpfres.md[0].size[1] == ns_ol)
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
                memcpy(tmp_pfres, src_pf, sizeof(float) * (size_t) ns_ol * NBmode);
                slice_has_pfres = 1;
            }
        }

        /* One-shot stats reset if requested via FPS */
        int user_reset = 0;
        if (p_reset_stats != 0)
        {
            user_reset    = 1;
            ema_inited    = 0;
            ref_inited    = 0;
            ref_rv_inited = 0;
            chg_streak    = 0;
            dec_fill      = 0;
            dec_head      = 0;
            memset(n_eff_m, 0, sizeof(float) * NBmode);
            memset(n_eff_pf, 0, sizeof(float) * NBmode);
            memset(pf_dec_valid, 0, sizeof(uint32_t) * NBmode);
            memset(pf_was_act, 0, sizeof(uint8_t) * NBmode);
            for (uint32_t m = 0; m < NBmode; m++)
            {
                ring_scl[m]    = 1.0f;
                pf_ring_scl[m] = 1.0f;
                ring_cln[m]    = 0u;
                pf_ring_cln[m] = 0u;
            }
            p_reset_stats = 0;
        }

        /* Rebuild plant stability/transfer grid when latency/bounds change */
        float cur_lat   = (p_latency_fr >= 1.0f && p_latency_fr <= 24.0f) ? p_latency_fr : 2.5f;
        float cur_amin  = (p_alpha_min >= 0.50f && p_alpha_min <= 0.999f) ? p_alpha_min : 0.90f;
        float cur_amax  = (p_alpha_max >= cur_amin && p_alpha_max <= 0.9999f)
                              ? p_alpha_max
                              : 0.9995f;
        float cur_msmax = (p_ms_max >= 1.30f && p_ms_max <= 6.0f) ? p_ms_max : 2.25f;
        float lam_dm    = (p_lam_dm >= 0.0f) ? p_lam_dm : 0.0f;
        float lam_slew  = (p_lam_slew >= 0.0f) ? p_lam_slew : 0.0f;
        int   rebuilt   = 0;
        if (cur_lat != prev_lat || cur_amin != prev_amin || cur_amax != prev_amax ||
            cur_msmax != prev_msmax || grid.ncand == 0)
        {
            const float *h_uni = (kern.mode == 1) ? kern.h_diag : NULL;
            uint32_t     nt_u  = (kern.mode == 1) ? kern.ntaps : 0u;
            o_n_cand           = mopt_build_grid(&grid, h_uni, nt_u, (double) cur_lat,
                                                 (double) cur_amin, (double) cur_amax,
                                                 (double) cur_msmax, w_comb, nf_comb,
                                                 w_dense, cos_wd, sin_wd);
            mopt_eval_plant_resp(h_uni, nt_u, (double) cur_lat, w_diag, MOPT_DIAG_NF,
                                 hd_diag_r, hd_diag_i);
            prev_lat           = cur_lat;
            prev_amin          = cur_amin;
            prev_amax          = cur_amax;
            prev_msmax         = cur_msmax;
            rebuilt            = 1;
        }
        if (grid.ncand == 0)
        {
            continue;
        }
        uint32_t nc = grid.ncand;
        if (rebuilt || lam_dm != prev_lam_dm || lam_slew != prev_lam_slew)
        {
            for (uint32_t c = 0; c < nc; c++)
            {
                size_t row = (size_t) c * nf_comb;
                for (uint32_t k = 0; k < nf_comb; k++)
                {
                    /* Dynamic DM-effort regularization applies to AC bins (k >= 1);
                     * keeping DC (k = 0) unpenalized preserves static shape accuracy
                     * and prevents parallel-PF from gaining an unphysical DC discount
                     * over the integrator while static windup is bounded via G_DC. */
                    float lm             = (k == 0u) ? 0.0f : (lam_dm + lam_slew * (float) slew_w[k]);
                    grid.wt_mat[row + k] = grid.etf2[row + k] + lm * grid.ctf2[row + k];
                }
            }
            prev_lam_dm   = lam_dm;
            prev_lam_slew = lam_slew;
        }

        /* 0. EOF regime-switch fast-adapt trigger from mkEOFPF reghist */
        int reg_switch_now = 0;
        if (has_reghist && imgreghist.md[0].cnt0 > 0)
        {
            uint64_t     rcnt     = imgreghist.md[0].cnt0;
            uint32_t     max_rows = imgreghist.md[0].size[1];
            uint32_t     ncols    = imgreghist.md[0].size[0];
            uint32_t     last_row = (rcnt >= max_rows) ? (max_rows - 1u) : (uint32_t) (rcnt - 1u);
            const float *hrow     = &imgreghist.im->array.F[(size_t) last_row * ncols];
            int32_t      cur_k    = (int32_t) lroundf(hrow[3]);
            int32_t      cur_wl   = (int32_t) lroundf(hrow[15]);
            if (!reg_inited)
            {
                prev_reg_k = cur_k;
                prev_wl_sw = cur_wl;
                reg_inited = 1;
            }
            else
            {
                int wl_changed = (cur_wl > prev_wl_sw);
                int k_changed  = (cur_k >= 0 && prev_reg_k >= 0 && cur_k != prev_reg_k);
                if (wl_changed || (k_changed && o_n_updates >= last_reg_sw_upd + 8u))
                {
                    reg_switch_now  = 1;
                    last_reg_sw_upd = o_n_updates;
                    o_reg_sw_cnt++;
                    float min_ne = 6.0f * (float) ns_ol;
                    for (uint32_t m = 0; m < NBmode; m++)
                    {
                        if (mode_snr[m] <= 2.0f)
                        {
                            continue;
                        }
                        float cap_m = 0.40f * n_eff_m[m];
                        if (cap_m < min_ne)
                        {
                            cap_m = min_ne;
                        }
                        if (n_eff_m[m] > cap_m)
                        {
                            n_eff_m[m] = cap_m;
                        }
                        float cap_pf = 0.40f * n_eff_pf[m];
                        if (cap_pf < min_ne)
                        {
                            cap_pf = min_ne;
                        }
                        if (n_eff_pf[m] > cap_pf)
                        {
                            n_eff_pf[m] = cap_pf;
                        }
                    }
                }
                if (wl_changed || k_changed)
                {
                    prev_reg_k = cur_k;
                    prev_wl_sw = cur_wl;
                }
            }
        }

        /* 1. Append decimated block averages to low-rate ring buffers (OL & PFres) */
        uint32_t n_dec_add = ns_ol / decim;
        for (uint32_t b = 0; b < n_dec_add; b++)
        {
            float *dst = &dec_ring[(size_t) dec_head * NBmode];
            memset(dst, 0, sizeof(float) * NBmode);
            for (uint32_t j = 0; j < decim; j++)
            {
                const float *src = &tmp_ol[(size_t) (b * decim + j) * NBmode];
                for (uint32_t m = 0; m < NBmode; m++)
                {
                    dst[m] += src[m];
                }
            }
            float inv_d = 1.0f / (float) decim;
            for (uint32_t m = 0; m < NBmode; m++)
            {
                dst[m] *= inv_d;
            }

            if (pf_cfg_en)
            {
                float *dst_pf = &dec_ring_pf[(size_t) dec_head * NBmode];
                if (slice_has_pfres)
                {
                    memset(dst_pf, 0, sizeof(float) * NBmode);
                    for (uint32_t j = 0; j < decim; j++)
                    {
                        const float *src_p = &tmp_pfres[(size_t) (b * decim + j) * NBmode];
                        for (uint32_t m = 0; m < NBmode; m++)
                        {
                            dst_pf[m] += src_p[m];
                        }
                    }
                    for (uint32_t m = 0; m < NBmode; m++)
                    {
                        dst_pf[m] *= inv_d;
                    }
                }
                else
                {
                    memcpy(dst_pf, dst, sizeof(float) * NBmode);
                }
            }

            dec_head = (dec_head + 1u) % MOPT_L_DEC;
            if (dec_fill < MOPT_L_DEC)
            {
                dec_fill++;
            }
        }

        /* Determine per-mode PF active status and valid PF decimated history length */
        int any_pf_active = 0;
        for (uint32_t m = 0; m < NBmode; m++)
        {
            uint8_t act = 0u;
            if (slice_has_pfres)
            {
                if (has_pfstat)
                {
                    act = (imgpfstat.md[0].cnt0 > 0 && imgpfstat.im->array.F[m] > 0.5f) ? 1u : 0u;
                }
                else
                {
                    act = 1u;
                }
            }
            pf_active[m] = act;
            if (act)
            {
                any_pf_active = 1;
                if (!pf_was_act[m] || user_reset)
                {
                    pf_dec_valid[m] = (n_dec_add < MOPT_L_DEC) ? n_dec_add : MOPT_L_DEC;
                }
                else
                {
                    uint32_t nv = pf_dec_valid[m] + n_dec_add;
                    pf_dec_valid[m] = (nv < MOPT_L_DEC) ? nv : MOPT_L_DEC;
                }
                if (reg_switch_now && mode_snr[m] > 2.0f)
                {
                    uint32_t dec_cap = (4u * n_dec_add > 32u) ? (4u * n_dec_add) : 32u;
                    if (pf_dec_valid[m] > dec_cap)
                    {
                        pf_dec_valid[m] = dec_cap;
                    }
                }
            }
            else
            {
                pf_dec_valid[m] = 0u;
            }
        }

        /* 2. Compute 2-band Parseval slice spectra (OL + matched PFres & Re<OL,PFres*>) */
        uint32_t step_hi = nseg_hi / 2u;
        uint32_t nwin_hi = (ns_ol >= nseg_hi) ? (1u + (ns_ol - nseg_hi) / step_hi) : 1u;
        double   sc_hi   = 1.0 / ((double) nseg_hi * hann_hi_s2 * (double) nwin_hi);

        uint32_t n_dec_fft = 1u;
        while ((n_dec_fft << 1u) <= dec_fill && n_dec_fft < MOPT_L_DEC)
        {
            n_dec_fft <<= 1u;
        }

#pragma omp parallel
        {
            float  *fft_hi   = (float *) malloc(sizeof(float) * 2u * nseg_hi);
            float  *fft_lo   = (float *) malloc(sizeof(float) * 2u * MOPT_L_DEC);
            double *p_hi_t   = (double *) malloc(sizeof(double) * nf_hi_all);
            float  *fft_hi_r = any_pf_active ? (float *) malloc(sizeof(float) * 2u * nseg_hi)
                                             : NULL;
            float  *fft_lo_r = any_pf_active ? (float *) malloc(sizeof(float) * 2u * MOPT_L_DEC)
                                             : NULL;
            double *p_hi_r   = any_pf_active ? (double *) malloc(sizeof(double) * nf_hi_all)
                                             : NULL;
            double *x_hi_or  = any_pf_active ? (double *) malloc(sizeof(double) * nf_hi_all)
                                             : NULL;

            int th_ok = (fft_hi && fft_lo && p_hi_t &&
                         (!any_pf_active || (fft_hi_r && fft_lo_r && p_hi_r && x_hi_or)));
            if (th_ok)
            {
#pragma omp for schedule(static)
                for (uint32_t m = 0; m < NBmode; m++)
                {
                    int do_pf = (any_pf_active && pf_active[m]);

                    /* Slice mean & total mean-square (DC^2 + AC) */
                    double mu_sl = 0.0;
                    double ms_sl = 0.0;
                    double mu_r  = 0.0;
                    for (uint32_t t = 0; t < ns_ol; t++)
                    {
                        double v = (double) tmp_ol[(size_t) t * NBmode + m];
                        mu_sl   += v;
                        ms_sl   += v * v;
                        if (do_pf)
                        {
                            mu_r += (double) tmp_pfres[(size_t) t * NBmode + m];
                        }
                    }
                    mu_sl /= (double) ns_ol;
                    mu_r  /= (double) ns_ol;
                    ol_ms_sl[m] = (float) (ms_sl / (double) ns_ol);

                    /* High-f Hann Welch PSD (& matched PF cross-PSD) on slice */
                    memset(p_hi_t, 0, sizeof(double) * nf_hi_all);
                    if (do_pf)
                    {
                        memset(p_hi_r, 0, sizeof(double) * nf_hi_all);
                        memset(x_hi_or, 0, sizeof(double) * nf_hi_all);
                    }
                    for (uint32_t w = 0; w < nwin_hi; w++)
                    {
                        uint32_t off = w * step_hi;
                        for (uint32_t i = 0; i < nseg_hi; i++)
                        {
                            uint32_t idx = (off + i < ns_ol) ? (off + i) : (ns_ol - 1u);
                            double   v   = (double) tmp_ol[(size_t) idx * NBmode + m] - mu_sl;
                            double   hw  = (double) hann_hi[i];
                            fft_hi[2u * i]      = (float) (v * hw);
                            fft_hi[2u * i + 1u] = 0.0f;
                            if (do_pf)
                            {
                                double vr = (double) tmp_pfres[(size_t) idx * NBmode + m] - mu_r;
                                fft_hi_r[2u * i]      = (float) (vr * hw);
                                fft_hi_r[2u * i + 1u] = 0.0f;
                            }
                        }
                        mopt_fft1d_c2c(fft_hi, nseg_hi);
                        if (do_pf)
                        {
                            mopt_fft1d_c2c(fft_hi_r, nseg_hi);
                        }
                        for (uint32_t k = 0; k < nf_hi_all; k++)
                        {
                            double f2  = (k > 0u && k < nf_hi_all - 1u) ? 2.0 : 1.0;
                            double fac = sc_hi * f2;
                            double re  = (double) fft_hi[2u * k];
                            double im  = (double) fft_hi[2u * k + 1u];
                            p_hi_t[k] += (re * re + im * im) * fac;
                            if (do_pf)
                            {
                                double rer  = (double) fft_hi_r[2u * k];
                                double imr  = (double) fft_hi_r[2u * k + 1u];
                                p_hi_r[k]  += (rer * rer + imr * imr) * fac;
                                x_hi_or[k] += (re * rer + im * imr) * fac;
                            }
                        }
                    }

                    /* Estimate HF [0.30, 0.44] fs noise variance (only for SNR & change det) */
                    double hf_sum = 0.0;
                    for (uint32_t k = k_nf0; k <= k_nf1; k++)
                    {
                        hf_sum += p_hi_t[k];
                    }
                    nvar_sl[m] = (float) (hf_sum / nf_bw_frac);

                    /* Store high-f bins (with exact splice weight on first bin) */
                    for (uint32_t j = 0; j < n_hi_keep; j++)
                    {
                        double sw   = (j == 0u) ? splice_w0 : 1.0;
                        size_t oidx = (size_t) (k_lo_end + j) * NBmode + m;
                        pow_sl[oidx] = (float) (p_hi_t[k_hi_start + j] * sw);
                        if (do_pf)
                        {
                            pow_ol_pf_sl[oidx] = (float) (p_hi_t[k_hi_start + j] * sw);
                            pow_res_sl[oidx]   = (float) (p_hi_r[k_hi_start + j] * sw);
                            xre_or_sl[oidx]    = (float) (x_hi_or[k_hi_start + j] * sw);
                        }
                    }

                    /* Band 1 (pure OL): Low-frequency spectrum from decimated ring buffer */
                    for (uint32_t k = 0; k < k_lo_end; k++)
                    {
                        pow_sl[(size_t) k * NBmode + m] = 0.0f;
                    }
                    if (n_dec_fft >= 16u)
                    {
                        uint32_t start = (dec_head + MOPT_L_DEC - n_dec_fft) % MOPT_L_DEC;
                        double   mu_d  = 0.0;
                        for (uint32_t i = 0; i < n_dec_fft; i++)
                        {
                            uint32_t slot = (start + i) % MOPT_L_DEC;
                            mu_d         += (double) dec_ring[(size_t) slot * NBmode + m];
                        }
                        mu_d /= (double) n_dec_fft;
                        pow_sl[m] = (float) (mu_d * mu_d);

                        double w_s2 = 0.0;
                        for (uint32_t i = 0; i < n_dec_fft; i++)
                        {
                            uint32_t slot = (start + i) % MOPT_L_DEC;
                            double   w    = (n_dec_fft == MOPT_L_DEC)
                                                ? (double) hann_dec[i]
                                                : (0.5 * (1.0 - cos(2.0 * M_PI * (double) i /
                                                                    (double) n_dec_fft)));
                            w_s2 += w * w;
                            double v = (double) dec_ring[(size_t) slot * NBmode + m] - mu_d;
                            fft_lo[2u * i]      = (float) (v * w);
                            fft_lo[2u * i + 1u] = 0.0f;
                        }
                        mopt_fft1d_c2c(fft_lo, n_dec_fft);
                        double   sc_lo  = 2.0 / ((double) n_dec_fft * w_s2);
                        double   df_cur = fs_dec / (double) n_dec_fft;
                        uint32_t khalf  = n_dec_fft / 2u;
                        for (uint32_t kb = 1; kb < khalf; kb++)
                        {
                            double fk = (double) kb * df_cur;
                            if (fk >= f_lo_cut)
                            {
                                break;
                            }
                            double re = (double) fft_lo[2u * kb];
                            double im = (double) fft_lo[2u * kb + 1u];
                            double inv_s2;
                            if (n_dec_fft == MOPT_L_DEC && kb < k_lo_end)
                            {
                                inv_s2 = sinc2_inv[kb];
                            }
                            else
                            {
                                double x  = M_PI * fk / fs_dec;
                                double sx = (x > 1.0e-8) ? (sin(x) / x) : 1.0;
                                inv_s2    = 1.0 / (sx * sx);
                            }
                            double   pwr = (re * re + im * im) * sc_lo * inv_s2;
                            uint32_t kt = (n_dec_fft == MOPT_L_DEC)
                                              ? kb
                                              : (uint32_t) lround(fk / df_lo);
                            if (kt < 1u)
                            {
                                kt = 1u;
                            }
                            if (kt >= k_lo_end)
                            {
                                kt = k_lo_end - 1u;
                            }
                            pow_sl[(size_t) kt * NBmode + m] += (float) pwr;
                        }
                    }
                    else
                    {
                        pow_sl[m] = (float) (mu_sl * mu_sl);
                        for (uint32_t kb = 1; kb < k_hi_start; kb++)
                        {
                            double   fk = (double) kb * df_hi;
                            uint32_t kt = (uint32_t) lround(fk / df_lo);
                            if (kt < 1u)
                            {
                                kt = 1u;
                            }
                            if (kt >= k_lo_end)
                            {
                                kt = k_lo_end - 1u;
                            }
                            pow_sl[(size_t) kt * NBmode + m] += (float) p_hi_t[kb];
                        }
                    }

                    /* Band 1 (matched PF 3-spectrum on valid PF decimated window) */
                    if (do_pf)
                    {
                        for (uint32_t k = 0; k < k_lo_end; k++)
                        {
                            size_t oidx        = (size_t) k * NBmode + m;
                            pow_ol_pf_sl[oidx] = 0.0f;
                            pow_res_sl[oidx]   = 0.0f;
                            xre_or_sl[oidx]    = 0.0f;
                        }
                        uint32_t n_dec_pf = 1u;
                        uint32_t pv       = pf_dec_valid[m];
                        while ((n_dec_pf << 1u) <= pv && n_dec_pf < MOPT_L_DEC)
                        {
                            n_dec_pf <<= 1u;
                        }
                        if (n_dec_pf >= 16u)
                        {
                            uint32_t st_p = (dec_head + MOPT_L_DEC - n_dec_pf) % MOPT_L_DEC;
                            double   md_o = 0.0;
                            double   md_r = 0.0;
                            for (uint32_t i = 0; i < n_dec_pf; i++)
                            {
                                uint32_t slot = (st_p + i) % MOPT_L_DEC;
                                md_o         += (double) dec_ring[(size_t) slot * NBmode + m];
                                md_r         += (double) dec_ring_pf[(size_t) slot * NBmode + m];
                            }
                            md_o            /= (double) n_dec_pf;
                            md_r            /= (double) n_dec_pf;
                            pow_ol_pf_sl[m]  = (float) (md_o * md_o);
                            pow_res_sl[m]    = (float) (md_r * md_r);
                            xre_or_sl[m]     = (float) (md_o * md_r);

                            double w_s2 = 0.0;
                            for (uint32_t i = 0; i < n_dec_pf; i++)
                            {
                                uint32_t slot = (st_p + i) % MOPT_L_DEC;
                                double   w    = (n_dec_pf == MOPT_L_DEC)
                                                    ? (double) hann_dec[i]
                                                    : (0.5 * (1.0 - cos(2.0 * M_PI * (double) i /
                                                                        (double) n_dec_pf)));
                                w_s2 += w * w;
                                double vo = (double) dec_ring[(size_t) slot * NBmode + m] - md_o;
                                double vr = (double) dec_ring_pf[(size_t) slot * NBmode + m] - md_r;
                                fft_lo[2u * i]        = (float) (vo * w);
                                fft_lo[2u * i + 1u]   = 0.0f;
                                fft_lo_r[2u * i]      = (float) (vr * w);
                                fft_lo_r[2u * i + 1u] = 0.0f;
                            }
                            mopt_fft1d_c2c(fft_lo, n_dec_pf);
                            mopt_fft1d_c2c(fft_lo_r, n_dec_pf);
                            double   sc_lo  = 2.0 / ((double) n_dec_pf * w_s2);
                            double   df_cur = fs_dec / (double) n_dec_pf;
                            uint32_t khalf  = n_dec_pf / 2u;
                            for (uint32_t kb = 1; kb < khalf; kb++)
                            {
                                double fk = (double) kb * df_cur;
                                if (fk >= f_lo_cut)
                                {
                                    break;
                                }
                                double reo = (double) fft_lo[2u * kb];
                                double imo = (double) fft_lo[2u * kb + 1u];
                                double rer = (double) fft_lo_r[2u * kb];
                                double imr = (double) fft_lo_r[2u * kb + 1u];
                                double inv_s2;
                                if (n_dec_pf == MOPT_L_DEC && kb < k_lo_end)
                                {
                                    inv_s2 = sinc2_inv[kb];
                                }
                                else
                                {
                                    double x  = M_PI * fk / fs_dec;
                                    double sx = (x > 1.0e-8) ? (sin(x) / x) : 1.0;
                                    inv_s2    = 1.0 / (sx * sx);
                                }
                                double   fac = sc_lo * inv_s2;
                                uint32_t kt  = (n_dec_pf == MOPT_L_DEC)
                                                   ? kb
                                                   : (uint32_t) lround(fk / df_lo);
                                if (kt < 1u)
                                {
                                    kt = 1u;
                                }
                                if (kt >= k_lo_end)
                                {
                                    kt = k_lo_end - 1u;
                                }
                                size_t oidx         = (size_t) kt * NBmode + m;
                                pow_ol_pf_sl[oidx] += (float) ((reo * reo + imo * imo) * fac);
                                pow_res_sl[oidx]   += (float) ((rer * rer + imr * imr) * fac);
                                xre_or_sl[oidx]    += (float) ((reo * rer + imo * imr) * fac);
                            }
                        }
                        else
                        {
                            pow_ol_pf_sl[m] = (float) (mu_sl * mu_sl);
                            pow_res_sl[m]   = (float) (mu_r * mu_r);
                            xre_or_sl[m]    = (float) (mu_sl * mu_r);
                            for (uint32_t kb = 1; kb < k_hi_start; kb++)
                            {
                                double   fk = (double) kb * df_hi;
                                uint32_t kt = (uint32_t) lround(fk / df_lo);
                                if (kt < 1u)
                                {
                                    kt = 1u;
                                }
                                if (kt >= k_lo_end)
                                {
                                    kt = k_lo_end - 1u;
                                }
                                size_t oidx         = (size_t) kt * NBmode + m;
                                pow_ol_pf_sl[oidx] += (float) p_hi_t[kb];
                                pow_res_sl[oidx]   += (float) p_hi_r[kb];
                                xre_or_sl[oidx]    += (float) x_hi_or[kb];
                            }
                        }
                    }
                }
            }
            free(fft_hi);
            free(fft_lo);
            free(p_hi_t);
            free(fft_hi_r);
            free(fft_lo_r);
            free(p_hi_r);
            free(x_hi_or);
        }

        /* 3. Innovation-aware closed-loop ringing & DC-droop check on incoming WFS slice */
        uint32_t d_lag = (uint32_t) ceil((double) cur_lat - 1.0e-4);
        if (d_lag < 1u)
        {
            d_lag = 1u;
        }
        uint32_t ring_now_cnt = 0;
        memset(ring_flg, 0, sizeof(uint8_t) * NBmode);
        memset(dc_wfs, 0, sizeof(float) * NBmode);
        memset(wfs_ms_sl, 0, sizeof(float) * NBmode);

        if (has_wfs && p_ring_enable != 0 && ns_wfs > d_lag + 16u)
        {
            double r_cfg   = (p_ring_thresh > 0.02f) ? (double) p_ring_thresh : 0.12;
            double r_sig   = 2.8 / sqrt((double) ns_wfs);
            double r_thr   = (r_cfg > r_sig) ? r_cfg : r_sig;
            double r_pf    = (r_thr > 0.28) ? r_thr : 0.28;
            float  g_floor = (p_g_min >= 0.0f) ? p_g_min : 0.0f;
#pragma omp parallel for schedule(static) reduction(+ : ring_now_cnt)
            for (uint32_t m = 0; m < NBmode; m++)
            {
                double mw = 0.0;
                for (uint32_t t = 0; t < ns_wfs; t++)
                {
                    mw += (double) tmp_wfs[(size_t) t * NBmode + m];
                }
                mw /= (double) ns_wfs;
                dc_wfs[m] = (float) fabs(mw);

                double vw = 0.0;
                double c1 = 0.0;
                double cd = 0.0;
                for (uint32_t t = 0; t < ns_wfs; t++)
                {
                    double v0 = (double) tmp_wfs[(size_t) t * NBmode + m] - mw;
                    vw       += v0 * v0;
                    if (t >= 1u)
                    {
                        double v1 = (double) tmp_wfs[(size_t) (t - 1u) * NBmode + m] - mw;
                        c1       += v0 * v1;
                    }
                    if (t >= d_lag)
                    {
                        double vd = (double) tmp_wfs[(size_t) (t - d_lag) * NBmode + m] - mw;
                        cd       += v0 * vd;
                    }
                }
                double rho1    = (vw > 1.0e-24) ? (c1 / vw) : 0.0;
                double rhod    = (vw > 1.0e-24) ? (cd / vw) : 0.0;
                double vw_mean = vw / (double) ns_wfs;
                wfs_ms_sl[m]   = (float) (vw_mean + mw * mw);
                int    eof_dom = (pf_active[m] && mu_pub[m] > 0.35f);
                int    is_ring = 0;
                if (eof_dom)
                {
                    /* Under active EOF (or Stage-2 post-Stage-1 overshoot), white/blue
                     * innovations naturally have negative rho_d; only trip when closed-loop
                     * variance is genuinely amplified above open-loop. */
                    is_ring = ((rhod < -r_pf && vw_mean > 1.25 * (double) ol_ms_sl[m]) ||
                               (rhod < -0.55 && vw_mean > 1.05 * (double) ol_ms_sl[m]));
                }
                else if (g_pub[m] > 0.12f)
                {
                    /* At g <= 0.12 integrator gain margin exceeds 5x; negative rho_d is
                     * upstream residual / ZPO coupling, not local integrator ringing.
                     * Also ignore mild upstream overshoot when closed-loop beats open-loop. */
                    int neg_ac = (rhod < -r_thr ||
                                  (rho1 < -(r_thr + 0.10) && rhod < -0.35 * r_thr));
                    is_ring = (neg_ac &&
                               (vw_mean > 0.95 * (double) ol_ms_sl[m] || rhod < -0.35));
                }

                if (is_ring)
                {
                    ring_flg[m] = 1u;
                    if (eof_dom)
                    {
                        pf_ring_cln[m] = 0u;
                        pf_ring_scl[m] *= 0.70f;
                        if (pf_ring_scl[m] < 0.15f)
                        {
                            pf_ring_scl[m] = 0.15f;
                        }
                        mu_pub[m] *= 0.70f;
                        if (g_pub[m] > 0.12f)
                        {
                            ring_cln[m] = 0u;
                            ring_scl[m] *= 0.80f;
                            if (ring_scl[m] < 0.20f)
                            {
                                ring_scl[m] = 0.20f;
                            }
                            g_pub[m] *= 0.80f;
                            if (g_pub[m] < g_floor)
                            {
                                g_pub[m] = g_floor;
                            }
                        }
                    }
                    else
                    {
                        ring_cln[m] = 0u;
                        ring_scl[m] *= 0.65f;
                        if (ring_scl[m] < 0.20f)
                        {
                            ring_scl[m] = 0.20f;
                        }
                        g_pub[m] *= 0.65f;
                        if (g_pub[m] < g_floor)
                        {
                            g_pub[m] = g_floor;
                        }
                    }
                    ring_now_cnt++;
                }
                else
                {
                    if (rhod > -0.02)
                    {
                        if (ring_cln[m] < 255u)
                        {
                            ring_cln[m]++;
                        }
                        if (ring_cln[m] >= 4u && ring_scl[m] < 1.0f)
                        {
                            ring_scl[m] *= 1.03f;
                            if (ring_scl[m] > 1.0f)
                            {
                                ring_scl[m] = 1.0f;
                            }
                        }
                    }
                    if (rhod > -0.18)
                    {
                        if (pf_ring_cln[m] < 255u)
                        {
                            pf_ring_cln[m]++;
                        }
                        if (pf_ring_cln[m] >= 4u && pf_ring_scl[m] < 1.0f)
                        {
                            pf_ring_scl[m] *= 1.03f;
                            if (pf_ring_scl[m] > 1.0f)
                            {
                                pf_ring_scl[m] = 1.0f;
                            }
                        }
                    }
                }
            }
            o_ring_cnt += ring_now_cnt;
        }
        else if (has_wfs && ns_wfs > 0u)
        {
#pragma omp parallel for schedule(static)
            for (uint32_t m = 0; m < NBmode; m++)
            {
                double s2 = 0.0;
                for (uint32_t t = 0; t < ns_wfs; t++)
                {
                    double v = (double) tmp_wfs[(size_t) t * NBmode + m];
                    s2      += v * v;
                }
                wfs_ms_sl[m] = (float) (s2 / (double) ns_wfs);
            }
        }

        /* Read instantaneous reconstructor Fisher noise variance & radial sensitivity anomaly */
        int use_rv = (has_recvar && imgrecvar.md[0].cnt0 > 0);
        for (uint32_t m = 0; m < NBmode; m++)
        {
            float rv = 0.0f;
            if (use_rv)
            {
                float v = imgrecvar.im->array.F[m];
                if (isfinite(v) && v > 0.0f)
                {
                    float sc = 1.0f;
                    if (has_mwfs)
                    {
                        float f = imgmwfs.im->array.F[m];
                        if (isfinite(f) && f > 0.1f && f < 10.0f)
                        {
                            sc = f * f;
                        }
                    }
                    rv = v * sc;
                }
            }
            rv_ol_vec[m] = rv;
            rv_anom[m]   = 1.0f;
            d_lam_m[m]   = 0.0f;
        }
        int any_d_lam = 0;
        if (use_rv && NBmode >= 16u)
        {
            uint32_t hw = NBmode / 16u;
            if (hw < 4u)
            {
                hw = 4u;
            }
            if (hw > 40u)
            {
                hw = 40u;
            }
            uint32_t m_anom0 = (p_n_free < NBmode) ? p_n_free : NBmode;
            for (uint32_t m = 0; m < NBmode; m++)
            {
                if (rv_ol_vec[m] <= 0.0f)
                {
                    continue;
                }
                double dl = 0.0;
                if (m >= m_anom0)
                {
                    uint32_t w0   = (m > hw) ? (m - hw) : 0u;
                    uint32_t w1   = (m + hw + 1u < NBmode) ? (m + hw + 1u) : NBmode;
                    double   wbuf[81];
                    uint32_t wcnt = 0;
                    for (uint32_t j = w0; j < w1; j++)
                    {
                        if (rv_ol_vec[j] > 0.0f)
                        {
                            wbuf[wcnt++] = (double) rv_ol_vec[j];
                        }
                    }
                    if (wcnt >= 5u)
                    {
                        double rv_med = (double) mopt_median_f64(wbuf, wcnt);
                        if (rv_med > 1.0e-24)
                        {
                            double an  = (double) rv_ol_vec[m] / rv_med;
                            rv_anom[m] = (float) an;
                            if (an > 1.5)
                            {
                                double exc = an - 1.5;
                                dl        += 0.08 * exc * exc;
                            }
                        }
                    }
                }
                if (dl > 4.0)
                {
                    dl = 4.0;
                }
                if (dl > 1.0e-6)
                {
                    d_lam_m[m] = (float) dl;
                    any_d_lam  = 1;
                }
            }
        }

        /* 4. Triple regime-change detector: median mid-low OL power, HF noise, AND wfsRecVar */
        uint32_t m_t0  = (NBmode >= 32u) ? 8u : 0u;
        uint32_t m_t1  = (NBmode < 80u) ? NBmode : 80u;
        uint32_t t_cnt = 0;
        for (uint32_t m = m_t0; m < m_t1; m++)
        {
            med_buf[t_cnt++] = (double) ol_ms_sl[m];
        }
        double sl_tot = (double) mopt_median_f64(med_buf, t_cnt);

        uint32_t m_n0   = (NBmode > 64u) ? 64u : (NBmode / 2u);
        uint32_t n_cnt  = 0;
        uint32_t rv_cnt = 0;
        for (uint32_t m = m_n0; m < NBmode; m++)
        {
            med_buf[n_cnt++] = (double) nvar_sl[m];
        }
        double sl_noise  = (double) mopt_median_f64(med_buf, n_cnt);
        double sl_recvar = 0.0;
        if (use_rv)
        {
            for (uint32_t m = m_n0; m < NBmode; m++)
            {
                if (rv_ol_vec[m] > 0.0f)
                {
                    med_buf[rv_cnt++] = (double) rv_ol_vec[m];
                }
            }
            if (rv_cnt > 0u)
            {
                sl_recvar = (double) mopt_median_f64(med_buf, rv_cnt);
            }
        }

        int    reset_now = 0;
        double chg_thr   = (double) p_chg_ratio;
        if (!ref_inited)
        {
            ref_tot    = sl_tot;
            ref_noise  = sl_noise;
            ref_inited = 1;
            if (rv_cnt > 0u)
            {
                ref_recvar    = sl_recvar;
                ref_rv_inited = 1;
            }
        }
        else if (chg_thr > 1.05 && ring_now_cnt < NBmode / 4u)
        {
            double rt  = (sl_tot > ref_tot) ? (sl_tot / (ref_tot + 1.0e-24))
                                            : (ref_tot / (sl_tot + 1.0e-24));
            double rn  = (sl_noise > ref_noise) ? (sl_noise / (ref_noise + 1.0e-24))
                                                : (ref_noise / (sl_noise + 1.0e-24));
            double rrv = 1.0;
            if (rv_cnt > 0u)
            {
                if (!ref_rv_inited)
                {
                    ref_recvar    = sl_recvar;
                    ref_rv_inited = 1;
                }
                else
                {
                    rrv = (sl_recvar > ref_recvar) ? (sl_recvar / (ref_recvar + 1.0e-24))
                                                   : (ref_recvar / (sl_recvar + 1.0e-24));
                }
            }
            int flux_jump = (rn > chg_thr || rrv > chg_thr);
            int turb_jump = (rt > 1.6 * chg_thr);
            if (turb_jump)
            {
                chg_streak++;
            }
            else
            {
                chg_streak = 0u;
            }
            if (flux_jump || chg_streak >= 2u)
            {
                reset_now  = 1;
                chg_streak = 0u;
                o_chg_cnt++;
                /* Flush stale low-f decimated rings, keeping only current slice */
                uint32_t d_keep = (n_dec_add < MOPT_L_DEC) ? n_dec_add : MOPT_L_DEC;
                dec_fill        = d_keep;
                for (uint32_t m = 0; m < NBmode; m++)
                {
                    if (pf_dec_valid[m] > d_keep)
                    {
                        pf_dec_valid[m] = d_keep;
                    }
                }
            }
            double w_r = reset_now ? 0.50 : 0.15;
            ref_tot    = (1.0 - w_r) * ref_tot + w_r * sl_tot;
            ref_noise  = (1.0 - w_r) * ref_noise + w_r * sl_noise;
            if (rv_cnt > 0u && ref_rv_inited)
            {
                ref_recvar = (1.0 - w_r) * ref_recvar + w_r * sl_recvar;
            }
        }

        /* 5. Update per-mode PSD sufficient statistics with 1/k cold-start & SNR-adaptive memory */
        double tf_fast  = (p_tau_fast >= 0.25f) ? (double) p_tau_fast : 3.0;
        double tf_faint = (p_tau_faint >= tf_fast) ? (double) p_tau_faint : tf_fast;
        double snr_mid  = (p_snr_mid > 1.0e-3f) ? (double) p_snr_mid : 0.8;

        if (!ema_inited || reset_now)
        {
            memcpy(pow_ema, pow_sl, sizeof(float) * (size_t) nf_comb * NBmode);
            memcpy(nvar_ema, nvar_sl, sizeof(float) * NBmode);
            memcpy(wfs_var_ema, wfs_ms_sl, sizeof(float) * NBmode);
            for (uint32_t m = 0; m < NBmode; m++)
            {
                n_eff_m[m] = (float) ns_ol;
            }
            ema_inited = 1;
        }
        else
        {
#pragma omp parallel for schedule(static)
            for (uint32_t m = 0; m < NBmode; m++)
            {
                /* Freeze PSD update on actively ringing modes so corrupted PSOL is skipped */
                if (ring_flg[m])
                {
                    continue;
                }
                double tot_cur = 0.0;
                for (uint32_t k = 0; k < nf_comb; k++)
                {
                    tot_cur += (double) pow_ema[(size_t) k * NBmode + m];
                }
                double nv_cur = (double) nvar_ema[m];
                double nv_eff = (nv_cur > (double) rv_ol_vec[m]) ? nv_cur : (double) rv_ol_vec[m];
                double snr_c  = (tot_cur > nv_eff)
                                    ? ((tot_cur - nv_eff) / (nv_eff + 1.0e-24))
                                    : 0.0;
                double tau_m  = tf_fast + (tf_faint - tf_fast) / (1.0 + snr_c / snr_mid);
                tau_mem_m[m]  = (float) tau_m;

                double n_cap = tau_m * fs_cur;
                if (n_cap < (double) ns_ol)
                {
                    n_cap = (double) ns_ol;
                }
                double ne_new = (double) n_eff_m[m] + (double) ns_ol;
                if (ne_new > n_cap)
                {
                    ne_new = n_cap;
                }
                double lam_hi = (double) ns_ol / ne_new;
                double lam_lo = lam_hi * 1.5;
                if (lam_lo > 0.80)
                {
                    lam_lo = 0.80;
                }
                n_eff_m[m]     = (float) ne_new;
                nvar_ema[m]    = (float) ((1.0 - lam_hi) * nv_cur + lam_hi * (double) nvar_sl[m]);
                wfs_var_ema[m] = (float) ((1.0 - lam_hi) * (double) wfs_var_ema[m] +
                                          lam_hi * (double) wfs_ms_sl[m]);
                for (uint32_t k = 0; k < k_lo_end; k++)
                {
                    size_t idx   = (size_t) k * NBmode + m;
                    pow_ema[idx] = (float) ((1.0 - lam_lo) * (double) pow_ema[idx] +
                                            lam_lo * (double) pow_sl[idx]);
                }
                for (uint32_t k = k_lo_end; k < nf_comb; k++)
                {
                    size_t idx   = (size_t) k * NBmode + m;
                    pow_ema[idx] = (float) ((1.0 - lam_hi) * (double) pow_ema[idx] +
                                            lam_hi * (double) pow_sl[idx]);
                }
            }
        }

        /* 5b. Matched 3-spectrum EWMA update for PF modes (guarantees A+B-2D >= 0 identically) */
        if (pf_cfg_en)
        {
#pragma omp parallel for schedule(static)
            for (uint32_t m = 0; m < NBmode; m++)
            {
                if (!pf_active[m])
                {
                    pf_was_act[m] = 0u;
                    n_eff_pf[m]   = 0.0f;
                    for (uint32_t k = 0; k < nf_comb; k++)
                    {
                        size_t idx         = (size_t) k * NBmode + m;
                        float  po          = pow_ema[idx];
                        pow_ol_pf_ema[idx] = po;
                        pow_res_ema[idx]   = po;
                        xre_or_ema[idx]    = po;
                    }
                    continue;
                }
                int pf_degrade = 0;
                if (pf_was_act[m] && n_eff_pf[m] > 1.5f * (float) ns_ol)
                {
                    double r_sl = 0.0;
                    double r_em = 0.0;
                    double o_sl = 0.0;
                    for (uint32_t k = 0; k < nf_comb; k++)
                    {
                        size_t idx = (size_t) k * NBmode + m;
                        r_sl      += (double) pow_res_sl[idx];
                        r_em      += (double) pow_res_ema[idx];
                        o_sl      += (double) pow_ol_pf_sl[idx];
                    }
                    if (r_sl > 2.5 * r_em + 1.0e-24 && r_sl > 0.85 * o_sl)
                    {
                        pf_degrade      = 1;
                        pf_dec_valid[m] = (n_dec_add < MOPT_L_DEC) ? n_dec_add : MOPT_L_DEC;
                    }
                }
                if (!pf_was_act[m] || reset_now || user_reset || pf_degrade)
                {
                    for (uint32_t k = 0; k < nf_comb; k++)
                    {
                        size_t idx         = (size_t) k * NBmode + m;
                        pow_ol_pf_ema[idx] = pow_ol_pf_sl[idx];
                        pow_res_ema[idx]   = pow_res_sl[idx];
                        xre_or_ema[idx]    = xre_or_sl[idx];
                    }
                    n_eff_pf[m]   = (float) ns_ol;
                    pf_was_act[m] = 1u;
                }
                else if (!ring_flg[m])
                {
                    double tau_m = (tau_mem_m[m] >= 0.25f) ? (double) tau_mem_m[m] : tf_fast;
                    double n_cap = tau_m * fs_cur;
                    if (n_cap < (double) ns_ol)
                    {
                        n_cap = (double) ns_ol;
                    }
                    double ne_new = (double) n_eff_pf[m] + (double) ns_ol;
                    if (ne_new > n_cap)
                    {
                        ne_new = n_cap;
                    }
                    double lam_hi = (double) ns_ol / ne_new;
                    double lam_lo = lam_hi * 1.5;
                    if (lam_lo > 0.80)
                    {
                        lam_lo = 0.80;
                    }
                    n_eff_pf[m] = (float) ne_new;
                    for (uint32_t k = 0; k < k_lo_end; k++)
                    {
                        size_t idx         = (size_t) k * NBmode + m;
                        pow_ol_pf_ema[idx] = (float) ((1.0 - lam_lo) * (double) pow_ol_pf_ema[idx] +
                                                      lam_lo * (double) pow_ol_pf_sl[idx]);
                        pow_res_ema[idx]   = (float) ((1.0 - lam_lo) * (double) pow_res_ema[idx] +
                                                      lam_lo * (double) pow_res_sl[idx]);
                        xre_or_ema[idx]    = (float) ((1.0 - lam_lo) * (double) xre_or_ema[idx] +
                                                      lam_lo * (double) xre_or_sl[idx]);
                    }
                    for (uint32_t k = k_lo_end; k < nf_comb; k++)
                    {
                        size_t idx         = (size_t) k * NBmode + m;
                        pow_ol_pf_ema[idx] = (float) ((1.0 - lam_hi) * (double) pow_ol_pf_ema[idx] +
                                                      lam_hi * (double) pow_ol_pf_sl[idx]);
                        pow_res_ema[idx]   = (float) ((1.0 - lam_hi) * (double) pow_res_ema[idx] +
                                                      lam_hi * (double) pow_res_sl[idx]);
                        xre_or_ema[idx]    = (float) ((1.0 - lam_hi) * (double) xre_or_ema[idx] +
                                                      lam_hi * (double) xre_or_sl[idx]);
                    }
                }
            }
        }

        /* 6. Parseval-exact unclamped cost matrices via BLAS SGEMM (1 for OL + 3 for PF) */
#ifdef HAVE_BLAS
        cblas_sgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, (int) nc, (int) NBmode,
                    (int) nf_comb, 1.0f, grid.wt_mat, (int) nf_comb, pow_ema, (int) NBmode, 0.0f,
                    cost_mat, (int) NBmode);
        if (any_pf_active)
        {
            cblas_sgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, (int) nc, (int) NBmode,
                        (int) nf_comb, 1.0f, grid.wt_mat, (int) nf_comb, pow_ol_pf_ema,
                        (int) NBmode, 0.0f, cost_ol_pf, (int) NBmode);
            cblas_sgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, (int) nc, (int) NBmode,
                        (int) nf_comb, 1.0f, grid.wt_mat, (int) nf_comb, pow_res_ema, (int) NBmode,
                        0.0f, cost_res, (int) NBmode);
            cblas_sgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, (int) nc, (int) NBmode,
                        (int) nf_comb, 1.0f, grid.wt_mat, (int) nf_comb, xre_or_ema, (int) NBmode,
                        0.0f, cost_x, (int) NBmode);
        }
#else
#    pragma omp parallel for schedule(static)
        for (uint32_t c = 0; c < nc; c++)
        {
            const float *wrow = &grid.wt_mat[(size_t) c * nf_comb];
            float       *out  = &cost_mat[(size_t) c * NBmode];
            memset(out, 0, sizeof(float) * NBmode);
            if (any_pf_active)
            {
                memset(&cost_ol_pf[(size_t) c * NBmode], 0, sizeof(float) * NBmode);
                memset(&cost_res[(size_t) c * NBmode], 0, sizeof(float) * NBmode);
                memset(&cost_x[(size_t) c * NBmode], 0, sizeof(float) * NBmode);
            }
            for (uint32_t k = 0; k < nf_comb; k++)
            {
                float        wt = wrow[k];
                const float *pk = &pow_ema[(size_t) k * NBmode];
                for (uint32_t m = 0; m < NBmode; m++)
                {
                    out[m] += wt * pk[m];
                }
                if (any_pf_active)
                {
                    const float *po  = &pow_ol_pf_ema[(size_t) k * NBmode];
                    const float *pr  = &pow_res_ema[(size_t) k * NBmode];
                    const float *px  = &xre_or_ema[(size_t) k * NBmode];
                    float       *oo  = &cost_ol_pf[(size_t) c * NBmode];
                    float       *or_ = &cost_res[(size_t) c * NBmode];
                    float       *ox  = &cost_x[(size_t) c * NBmode];
                    for (uint32_t m = 0; m < NBmode; m++)
                    {
                        oo[m]  += wt * po[m];
                        or_[m] += wt * pr[m];
                        ox[m]  += wt * px[m];
                    }
                }
            }
        }
#endif

        /* Add condition-number & spider slew-aware DM-effort penalty via BLAS */
        if (any_d_lam)
        {
#ifdef HAVE_BLAS
            cblas_sgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, (int) nc, (int) NBmode,
                        (int) nf_comb, 1.0f, grid.cslew, (int) nf_comb, pow_ema, (int) NBmode,
                        0.0f, cost_ctf, (int) NBmode);
            for (uint32_t c = 0; c < nc; c++)
            {
                float       *dst = &cost_mat[(size_t) c * NBmode];
                const float *src = &cost_ctf[(size_t) c * NBmode];
                for (uint32_t m = 0; m < NBmode; m++)
                {
                    dst[m] += d_lam_m[m] * src[m];
                }
            }
            if (any_pf_active)
            {
                cblas_sgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, (int) nc, (int) NBmode,
                            (int) nf_comb, 1.0f, grid.cslew, (int) nf_comb, pow_ol_pf_ema,
                            (int) NBmode, 0.0f, cost_ctf, (int) NBmode);
                for (uint32_t c = 0; c < nc; c++)
                {
                    float       *dst = &cost_ol_pf[(size_t) c * NBmode];
                    const float *src = &cost_ctf[(size_t) c * NBmode];
                    for (uint32_t m = 0; m < NBmode; m++)
                    {
                        dst[m] += d_lam_m[m] * src[m];
                    }
                }
                cblas_sgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, (int) nc, (int) NBmode,
                            (int) nf_comb, 1.0f, grid.cslew, (int) nf_comb, pow_res_ema,
                            (int) NBmode, 0.0f, cost_ctf, (int) NBmode);
                for (uint32_t c = 0; c < nc; c++)
                {
                    float       *dst = &cost_res[(size_t) c * NBmode];
                    const float *src = &cost_ctf[(size_t) c * NBmode];
                    for (uint32_t m = 0; m < NBmode; m++)
                    {
                        dst[m] += d_lam_m[m] * src[m];
                    }
                }
                cblas_sgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, (int) nc, (int) NBmode,
                            (int) nf_comb, 1.0f, grid.cslew, (int) nf_comb, xre_or_ema,
                            (int) NBmode, 0.0f, cost_ctf, (int) NBmode);
                for (uint32_t c = 0; c < nc; c++)
                {
                    float       *dst = &cost_x[(size_t) c * NBmode];
                    const float *src = &cost_ctf[(size_t) c * NBmode];
                    for (uint32_t m = 0; m < NBmode; m++)
                    {
                        dst[m] += d_lam_m[m] * src[m];
                    }
                }
            }
#else
            uint32_t m_dyn_end = (kern.mode == 2 && kern.nmode > 0) ? kern.nmode : 0u;
#    pragma omp parallel for schedule(dynamic, 4)
            for (uint32_t m = m_dyn_end; m < NBmode; m++)
            {
                float dl = d_lam_m[m];
                if (dl <= 1.0e-6f)
                {
                    continue;
                }
                int do_pf = (any_pf_active && pf_active[m]);
                for (uint32_t c = 0; c < nc; c++)
                {
                    const float *crow  = &grid.cslew[(size_t) c * nf_comb];
                    double       c_ol  = 0.0;
                    double       c_po  = 0.0;
                    double       c_pr  = 0.0;
                    double       c_px  = 0.0;
                    for (uint32_t k = 0; k < nf_comb; k++)
                    {
                        double cw   = (double) crow[k];
                        size_t kidx = (size_t) k * NBmode + m;
                        c_ol       += cw * (double) pow_ema[kidx];
                        if (do_pf)
                        {
                            c_po += cw * (double) pow_ol_pf_ema[kidx];
                            c_pr += cw * (double) pow_res_ema[kidx];
                            c_px += cw * (double) xre_or_ema[kidx];
                        }
                    }
                    size_t cidx     = (size_t) c * NBmode + m;
                    cost_mat[cidx] += (float) ((double) dl * c_ol);
                    if (do_pf)
                    {
                        cost_ol_pf[cidx] += (float) ((double) dl * c_po);
                        cost_res[cidx]   += (float) ((double) dl * c_pr);
                        cost_x[cidx]     += (float) ((double) dl * c_px);
                    }
                }
            }
#endif
        }

        /* If per-mode dynpsol FIR kernel is loaded (mode==2), refine costs on m < kern.nmode */
        if (kern.mode == 2 && kern.nmode > 0)
        {
            uint32_t n_dyn = kern.nmode;
#pragma omp parallel
            {
                float  *ht    = (float *) malloc(sizeof(float) * kern.ntaps);
                double *hcr   = (double *) malloc(sizeof(double) * nf_comb);
                double *hci   = (double *) malloc(sizeof(double) * nf_comb);
                double *hdr   = (double *) malloc(sizeof(double) * MOPT_DENSE_NF);
                double *hdi   = (double *) malloc(sizeof(double) * MOPT_DENSE_NF);
                double *cos_c = (double *) malloc(sizeof(double) * nf_comb);
                double *sin_c = (double *) malloc(sizeof(double) * nf_comb);
                if (ht && hcr && hci && hdr && hdi && cos_c && sin_c)
                {
                    for (uint32_t k = 0; k < nf_comb; k++)
                    {
                        cos_c[k] = cos(w_comb[k]);
                        sin_c[k] = sin(w_comb[k]);
                    }
#pragma omp for schedule(static)
                    for (uint32_t m = 0; m < n_dyn; m++)
                    {
                        int do_pf = (any_pf_active && pf_active[m]);
                        for (uint32_t l = 0; l < kern.ntaps; l++)
                        {
                            ht[l] = kern.h_diag[(size_t) l * n_dyn + m];
                        }
                        mopt_eval_plant_resp(ht, kern.ntaps, cur_lat, w_dense, MOPT_DENSE_NF, hdr,
                                             hdi);
                        mopt_eval_plant_resp(ht, kern.ntaps, cur_lat, w_comb, nf_comb, hcr, hci);
                        for (uint32_t c = 0; c < nc; c++)
                        {
                            size_t cidx = (size_t) c * NBmode + m;
                            double gv   = (double) grid.g_eff[c];
                            double av   = (double) grid.alpha[c];
                            if (!mopt_is_stable_pair(gv, av, (double) cur_msmax, hdr, hdi, cos_wd,
                                                     sin_wd))
                            {
                                cost_mat[cidx] = 1.0e30f;
                                if (do_pf)
                                {
                                    cost_ol_pf[cidx] = 1.0e30f;
                                    cost_res[cidx]   = 1.0e30f;
                                    cost_x[cidx]     = 1.0e30f;
                                }
                                continue;
                            }
                            double acc   = 0.0;
                            double acc_o = 0.0;
                            double acc_r = 0.0;
                            double acc_x = 0.0;
                            double dlm = (double) d_lam_m[m];
                            for (uint32_t k = 0; k < nf_comb; k++)
                            {
                                double dr    = 1.0 - av * cos_c[k];
                                double di    = av * sin_c[k];
                                double d2    = dr * dr + di * di;
                                double clr   = dr + gv * hcr[k];
                                double cli   = di + gv * hci[k];
                                double cl2   = clr * clr + cli * cli;
                                double lam_k = (k == 0u)
                                                   ? dlm
                                                   : ((double) lam_dm + (double) lam_slew * slew_w[k] +
                                                      dlm * (1.0 + 4.0 * slew_w[k]));
                                double wt    = (cl2 > 1.0e-15)
                                                   ? ((d2 + lam_k * gv * gv) / cl2)
                                                   : 1.0;
                                size_t kidx = (size_t) k * NBmode + m;
                                acc        += wt * (double) pow_ema[kidx];
                                if (do_pf)
                                {
                                    acc_o += wt * (double) pow_ol_pf_ema[kidx];
                                    acc_r += wt * (double) pow_res_ema[kidx];
                                    acc_x += wt * (double) xre_or_ema[kidx];
                                }
                            }
                            cost_mat[cidx] = (float) acc;
                            if (do_pf)
                            {
                                cost_ol_pf[cidx] = (float) acc_o;
                                cost_res[cidx]   = (float) acc_r;
                                cost_x[cidx]     = (float) acc_x;
                            }
                        }
                    }
                }
                free(ht);
                free(hcr);
                free(hci);
                free(hdr);
                free(hdi);
                free(cos_c);
                free(sin_c);
            }
        }

        /* Normalize cost matrices by open-loop mean-square & compute modal SNR */
        double sum_ol_v = 0.0;
        for (uint32_t m = 0; m < NBmode; m++)
        {
            double tot_m = 0.0;
            for (uint32_t k = 0; k < nf_comb; k++)
            {
                tot_m += (double) pow_ema[(size_t) k * NBmode + m];
            }
            sum_ol_v    += tot_m;
            ol_tot_vec[m] = (float) tot_m;
            double nv    = (double) nvar_ema[m];
            double nveff = (nv > (double) rv_ol_vec[m]) ? nv : (double) rv_ol_vec[m];
            double sn    = (tot_m > nveff) ? ((tot_m - nveff) / (nveff + 1.0e-24)) : 0.0;
            mode_snr[m]  = (float) sn;
            double inv_m = (tot_m > 1.0e-24) ? (1.0 / tot_m) : 0.0;
            for (uint32_t c = 0; c < nc; c++)
            {
                cost_eb[(size_t) c * NBmode + m] =
                    (float) ((double) cost_mat[(size_t) c * NBmode + m] * inv_m);
            }
            pf_hf_var[m] = 0.0f;
            if (any_pf_active && pf_active[m])
            {
                double tot_pf  = 0.0;
                double slew_pf = 0.0;
                for (uint32_t k = 0; k < nf_comb; k++)
                {
                    size_t kidx = (size_t) k * NBmode + m;
                    double po   = (double) pow_ol_pf_ema[kidx];
                    tot_pf     += po;
                    double spf = po + (double) pow_res_ema[kidx] -
                                 2.0 * (double) xre_or_ema[kidx];
                    if (spf > 0.0)
                    {
                        /* Deconvolve fractional-delay |H_plant(w)|^2 WFS attenuation so
                         * high-frequency cmd_pf slew on the physical DM is measured accurately. */
                        double h2 = (double) grid.h2_plant[k];
                        slew_pf  += slew_w[k] * (spf / h2);
                    }
                }
                double inv_pf = (tot_pf > 1.0e-24) ? (1.0 / tot_pf) : 0.0;
                pf_hf_var[m]  = (float) (slew_pf * inv_pf);
                for (uint32_t c = 0; c < nc; c++)
                {
                    size_t cidx       = (size_t) c * NBmode + m;
                    cost_ol_eb[cidx]  = (float) ((double) cost_ol_pf[cidx] * inv_pf);
                    cost_res_eb[cidx] = (float) ((double) cost_res[cidx] * inv_pf);
                    cost_x_eb[cidx]   = (float) ((double) cost_x[cidx] * inv_pf);
                }
            }
        }

        /* Optional faint-mode eofPFmat -> IIR transfer prior on non-PF modes */
        if (p_pf_prior_w > 1.0e-5f && has_pfmat && imgpfmat.md[0].cnt0 > 0)
        {
            uint32_t stride = imgpfmat.md[0].size[0];
            uint32_t p_eff  = 0;
            uint32_t b_eff  = 1;
            if (p_pf_blocksize > 0u && (stride % p_pf_blocksize) == 0u)
            {
                b_eff = p_pf_blocksize;
                p_eff = stride / b_eff;
            }
            else if (p_pf_order > 0u && (stride % p_pf_order) == 0u)
            {
                p_eff = p_pf_order;
                b_eff = stride / p_eff;
            }
            if (p_eff >= 1u && p_eff <= 64u)
            {
                const float *pfm = imgpfmat.im->array.F;
#pragma omp parallel
                {
                    double *fr = (double *) malloc(sizeof(double) * nf_comb);
                    double *fi = (double *) malloc(sizeof(double) * nf_comb);
                    if (fr && fi)
                    {
#pragma omp for schedule(static)
                        for (uint32_t m = 0; m < NBmode; m++)
                        {
                            if (pf_active[m])
                            {
                                continue;
                            }
                            double sn      = (double) mode_snr[m];
                            double sn_gate = 1.0 / (1.0 + (sn / 0.8) * (sn / 0.8));
                            if (sn_gate < 0.05)
                            {
                                continue;
                            }
                            double tot_m = 0.0;
                            for (uint32_t k = 0; k < nf_comb; k++)
                            {
                                tot_m += (double) pow_ema[(size_t) k * NBmode + m];
                            }
                            if (tot_m <= 1.0e-24)
                            {
                                continue;
                            }
                            const float *row_pf = &pfm[(size_t) m * stride];
                            uint32_t     jloc   = m % b_eff;
                            for (uint32_t k = 0; k < nf_comb; k++)
                            {
                                double wr = 0.0;
                                double wi = 0.0;
                                double wk = w_comb[k];
                                for (uint32_t tap = 0; tap < p_eff; tap++)
                                {
                                    double fv  = (double) row_pf[(size_t) tap * b_eff + jloc];
                                    double ang = wk * (double) tap;
                                    wr        += fv * cos(ang);
                                    wi        -= fv * sin(ang);
                                }
                                fr[k] = wr;
                                fi[k] = wi;
                            }
                            double w_pr = (double) p_pf_prior_w * sn_gate / tot_m;
                            for (uint32_t c = 0; c < nc; c++)
                            {
                                const float *cr = &grid.cint_r[(size_t) c * nf_comb];
                                const float *ci = &grid.cint_i[(size_t) c * nf_comb];
                                double       d2 = 0.0;
                                for (uint32_t k = 0; k < nf_comb; k++)
                                {
                                    double dr = (double) cr[k] - fr[k];
                                    double di = (double) ci[k] - fi[k];
                                    d2       += (double) pow_ema[(size_t) k * NBmode + m] *
                                                (dr * dr + di * di);
                                }
                                cost_eb[(size_t) c * NBmode + m] += (float) (w_pr * d2);
                            }
                        }
                    }
                    free(fr);
                    free(fi);
                }
            }
        }

        /* 7. Fast 48-bin James-Stein radial EB pooling (OL & matched PF triplet) */
        const float *cost_use     = cost_eb;
        const float *cost_ol_use  = cost_ol_eb;
        const float *cost_res_use = cost_res_eb;
        const float *cost_x_use   = cost_x_eb;
        uint32_t     n_free       = (p_n_free < NBmode) ? p_n_free : NBmode;
        if (p_eb_enable != 0 && p_eb_bw > 1.0e-3f && NBmode > n_free + 4u)
        {
            memcpy(cost_ctf, cost_eb, sizeof(float) * (size_t) nc * NBmode);
            if (any_pf_active)
            {
                memcpy(cost_ol_pool, cost_ol_eb, sizeof(float) * (size_t) nc * NBmode);
                memcpy(cost_res_pool, cost_res_eb, sizeof(float) * (size_t) nc * NBmode);
                memcpy(cost_x_pool, cost_x_eb, sizeof(float) * (size_t) nc * NBmode);
            }
            double   inv2bw2 = 0.5 / ((double) p_eb_bw * (double) p_eb_bw);
            uint32_t nb_eff  = NBmode - n_free;
            if (nb_eff > MOPT_EB_NBINS)
            {
                nb_eff = MOPT_EB_NBINS;
            }
            double r_min  = (double) r_coord[n_free];
            double r_max  = (double) r_coord[NBmode - 1u];
            double r_span = (r_max - r_min > 1.0e-6) ? (r_max - r_min) : 1.0;
            double rc[MOPT_EB_NBINS];
            double bin_cnt[MOPT_EB_NBINS];
            double bin_pcnt[MOPT_EB_NBINS];
            double sm_w[MOPT_EB_NBINS];
            double sm_pw[MOPT_EB_NBINS];
            for (uint32_t b = 0; b < nb_eff; b++)
            {
                rc[b]       = r_min + r_span * (double) b / (double) (nb_eff - 1u);
                bin_cnt[b]  = 0.0;
                bin_pcnt[b] = 0.0;
                sm_w[b]     = 0.0;
                sm_pw[b]    = 0.0;
            }
            size_t n_bmat = (size_t) nb_eff * nc;
            memset(eb_bin_y, 0, sizeof(double) * n_bmat);
            memset(eb_sm_y, 0, sizeof(double) * n_bmat);
            if (any_pf_active)
            {
                memset(eb_bin_a, 0, sizeof(double) * n_bmat);
                memset(eb_bin_b, 0, sizeof(double) * n_bmat);
                memset(eb_bin_d, 0, sizeof(double) * n_bmat);
                memset(eb_sm_a, 0, sizeof(double) * n_bmat);
                memset(eb_sm_b, 0, sizeof(double) * n_bmat);
                memset(eb_sm_d, 0, sizeof(double) * n_bmat);
            }

            /* Step A: Deposit non-anomalous modes into radial histogram bins */
            for (uint32_t m = n_free; m < NBmode; m++)
            {
                double   f = ((double) r_coord[m] - r_min) / r_span * (double) (nb_eff - 1u);
                uint32_t b = (uint32_t) lround(f);
                if (b >= nb_eff)
                {
                    b = nb_eff - 1u;
                }
                eb_bof[m] = b;
                if (rv_anom[m] > 2.5f)
                {
                    continue;
                }
                bin_cnt[b]    += 1.0;
                double *by_row = &eb_bin_y[(size_t) b * nc];
                for (uint32_t c = 0; c < nc; c++)
                {
                    by_row[c] += (double) cost_eb[(size_t) c * NBmode + m];
                }
                if (any_pf_active && pf_active[m])
                {
                    bin_pcnt[b]   += 1.0;
                    double *ba_row = &eb_bin_a[(size_t) b * nc];
                    double *bb_row = &eb_bin_b[(size_t) b * nc];
                    double *bd_row = &eb_bin_d[(size_t) b * nc];
                    for (uint32_t c = 0; c < nc; c++)
                    {
                        size_t cidx = (size_t) c * NBmode + m;
                        ba_row[c]  += (double) cost_ol_eb[cidx];
                        bb_row[c]  += (double) cost_res_eb[cidx];
                        bd_row[c]  += (double) cost_x_eb[cidx];
                    }
                }
            }

            /* Step B: Gaussian-convolve across radial bins (O(nb_eff^2 * nc)) */
            for (uint32_t b = 0; b < nb_eff; b++)
            {
                double *sy_row = &eb_sm_y[(size_t) b * nc];
                double *sa_row = any_pf_active ? &eb_sm_a[(size_t) b * nc] : NULL;
                double *sb_row = any_pf_active ? &eb_sm_b[(size_t) b * nc] : NULL;
                double *sd_row = any_pf_active ? &eb_sm_d[(size_t) b * nc] : NULL;
                for (uint32_t b2 = 0; b2 < nb_eff; b2++)
                {
                    double dr = rc[b2] - rc[b];
                    double kw = exp(-dr * dr * inv2bw2);
                    if (kw < 1.0e-6)
                    {
                        continue;
                    }
                    if (bin_cnt[b2] > 0.0)
                    {
                        sm_w[b]             += kw * bin_cnt[b2];
                        const double *by_row = &eb_bin_y[(size_t) b2 * nc];
                        for (uint32_t c = 0; c < nc; c++)
                        {
                            sy_row[c] += kw * by_row[c];
                        }
                    }
                    if (any_pf_active && bin_pcnt[b2] > 0.0)
                    {
                        sm_pw[b]            += kw * bin_pcnt[b2];
                        const double *ba_row = &eb_bin_a[(size_t) b2 * nc];
                        const double *bb_row = &eb_bin_b[(size_t) b2 * nc];
                        const double *bd_row = &eb_bin_d[(size_t) b2 * nc];
                        for (uint32_t c = 0; c < nc; c++)
                        {
                            sa_row[c] += kw * ba_row[c];
                            sb_row[c] += kw * bb_row[c];
                            sd_row[c] += kw * bd_row[c];
                        }
                    }
                }
            }

            /* Step C: Exact LOO James-Stein shrinkage per mode (O(NBmode * nc)) */
#pragma omp parallel for schedule(static)
            for (uint32_t m = n_free; m < NBmode; m++)
            {
                if (rv_anom[m] > 2.5f)
                {
                    continue;
                }
                double sn      = (double) mode_snr[m];
                double sn_gate = 1.0 / (1.0 + (sn / 3.0) * (sn / 3.0));
                if (sn_gate < 0.03)
                {
                    continue;
                }
                uint32_t b      = eb_bof[m];
                double   w_full = sm_w[b];
                double   w_loo  = w_full - 1.0;
                if (w_full > 1.0e-9 && w_loo > 1.0e-6)
                {
                    const double *sy_row = &eb_sm_y[(size_t) b * nc];
                    double        diff2  = 0.0;
                    for (uint32_t c = 0; c < nc; c++)
                    {
                        double ym  = (double) cost_eb[(size_t) c * NBmode + m];
                        double ylo = (sy_row[c] - ym) / w_loo;
                        double d   = ym - ylo;
                        diff2     += d * d;
                    }
                    diff2 /= (double) nc;
                    double ne     = (n_eff_m[m] > 64.0f) ? (double) n_eff_m[m] : 64.0;
                    double v_samp = (2.5 / ne) * (1.0 / (1.0 + 2.0 * sn));
                    double w_js   = (diff2 > v_samp) ? (v_samp / diff2) : 1.0;
                    w_js         *= sn_gate;
                    if (w_js > 0.92)
                    {
                        w_js = 0.92;
                    }
                    for (uint32_t c = 0; c < nc; c++)
                    {
                        double ym  = (double) cost_eb[(size_t) c * NBmode + m];
                        double ypr = sy_row[c] / w_full;
                        cost_ctf[(size_t) c * NBmode + m] =
                            (float) ((1.0 - w_js) * ym + w_js * ypr);
                    }
                }

                if (any_pf_active && pf_active[m])
                {
                    double wp_full = sm_pw[b];
                    double wp_loo  = wp_full - 1.0;
                    if (wp_full > 1.0e-9 && wp_loo > 1.0e-6)
                    {
                        const double *sa_row = &eb_sm_a[(size_t) b * nc];
                        const double *sb_row = &eb_sm_b[(size_t) b * nc];
                        const double *sd_row = &eb_sm_d[(size_t) b * nc];
                        double        diff2  = 0.0;
                        for (uint32_t c = 0; c < nc; c++)
                        {
                            double vb  = (double) cost_res_eb[(size_t) c * NBmode + m];
                            double blo = (sb_row[c] - vb) / wp_loo;
                            double d   = vb - blo;
                            diff2     += d * d;
                        }
                        diff2 /= (double) nc;
                        double nep    = (n_eff_pf[m] > 64.0f) ? (double) n_eff_pf[m] : 64.0;
                        double v_samp = (2.5 / nep) * (1.0 / (1.0 + 2.0 * sn));
                        double w_js   = (diff2 > v_samp) ? (v_samp / diff2) : 1.0;
                        w_js         *= sn_gate;
                        if (w_js > 0.92)
                        {
                            w_js = 0.92;
                        }
                        for (uint32_t c = 0; c < nc; c++)
                        {
                            size_t cidx = (size_t) c * NBmode + m;
                            double va   = (double) cost_ol_eb[cidx];
                            double vb   = (double) cost_res_eb[cidx];
                            double vd   = (double) cost_x_eb[cidx];
                            cost_ol_pool[cidx] =
                                (float) ((1.0 - w_js) * va + w_js * (sa_row[c] / wp_full));
                            cost_res_pool[cidx] =
                                (float) ((1.0 - w_js) * vb + w_js * (sb_row[c] / wp_full));
                            cost_x_pool[cidx] =
                                (float) ((1.0 - w_js) * vd + w_js * (sd_row[c] / wp_full));
                        }
                    }
                }
            }
            cost_use = cost_ctf;
            if (any_pf_active)
            {
                cost_ol_use  = cost_ol_pool;
                cost_res_use = cost_res_pool;
                cost_x_use   = cost_x_pool;
            }
        }

        /* 8. Read per-mode optical gain & pick optimal (g_tgt, a_tgt, mu_tgt) */
        float og_fb  = (p_og_scalar > 0.10f && p_og_scalar < 5.0f) ? p_og_scalar : 1.0f;
        int   use_rg = (has_recgain && imgrecgain.md[0].cnt0 > 0 && p_use_recgain_comp == 0);
        for (uint32_t m = 0; m < NBmode; m++)
        {
            float og = og_fb;
            if (has_og)
            {
                float v = imgog.im->array.F[m];
                if (isfinite(v) && v > 0.15f && v < 3.0f)
                {
                    og = v;
                }
            }
            else if (has_mwfs)
            {
                float f = imgmwfs.im->array.F[m];
                if (isfinite(f) && f > 0.33f && f < 6.67f)
                {
                    og = 1.0f / f;
                }
            }
            if (use_rg)
            {
                float rg = imgrecgain.im->array.F[m];
                if (isfinite(rg) && rg > 0.15f && rg < 3.0f)
                {
                    og *= rg;
                }
            }
            og_vec[m] = og;
        }

        float  g_min_c   = (p_g_min >= 0.0f) ? p_g_min : 0.0f;
        float  g_max_c   = (p_g_max > g_min_c) ? p_g_max : (g_min_c + 0.5f);
        float  mu_max_c  = (p_pf_mix_max < 0.0f) ? 0.0f
                                                 : ((p_pf_mix_max > 1.0f) ? 1.0f : p_pf_mix_max);
        /* Basis-order-invariant reference noise variance (10th percentile of positive wfsRecVar) */
        double rv_lo_ref = 0.0;
        if (use_rv && NBmode >= 16u)
        {
            uint32_t l_cnt = 0u;
            for (uint32_t j = 0; j < NBmode; j++)
            {
                if (rv_ol_vec[j] > 0.0f)
                {
                    med_buf[l_cnt++] = (double) rv_ol_vec[j];
                }
            }
            if (l_cnt >= 4u)
            {
                qsort(med_buf, l_cnt, sizeof(double), mopt_cmp_f64);
                rv_lo_ref = med_buf[l_cnt / 10u];
            }
        }
        /* Robust median per-mode non-photon optical residual variance (basis- & stage-agnostic).
         * Subtracts only analytic Fisher photon+RON variance rv_ol_vec (never empirical HF
         * turbulence nvar_ema) so faint-star photon noise does not inflate the optical floor. */
        double bar_opt2 = 0.0;
        if (p_gdc_base > 0.0f)
        {
            if (has_wfs)
            {
                for (uint32_t m = 0; m < NBmode; m++)
                {
                    double w2  = (double) wfs_var_ema[m];
                    double rv  = use_rv ? (double) rv_ol_vec[m] : 0.0;
                    double ex2 = w2 - rv;
                    double fl2 = 0.25 * w2;
                    med_buf[m] = (ex2 > fl2) ? ex2 : fl2;
                }
                bar_opt2 = (double) mopt_median_f64(med_buf, NBmode);
            }
            else if (prev_opt_v > 0.0)
            {
                bar_opt2 = prev_opt_v / (double) NBmode;
            }
        }
        /* Populate per-mode EOF self-DC gain from live eofPFmat for parallel-PSOL stability bounds */
        for (uint32_t m = 0; m < NBmode; m++)
        {
            pf_dc_vec[m] = 0.985f;
        }
        if (has_pfmat && imgpfmat.md[0].size[1] >= NBmode && imgpfmat.md[0].cnt0 > 0)
        {
            const float *pfm_p = imgpfmat.im->array.F;
            uint32_t     p_str = imgpfmat.md[0].size[0];
            uint32_t     p_b   = (p_pf_blocksize > 0u) ? p_pf_blocksize : 1u;
            uint32_t     p_ord = (p_pf_order > 0u) ? p_pf_order : 1u;
            uint32_t     p_pb  = p_ord * p_b;
            uint32_t     p_dt  = 0u;
            if (p_str >= p_pb && p_pb > 0u)
            {
                p_dt = p_str - p_pb;
            }
            else if (p_b > 1u && (p_str % p_b) == 0u)
            {
                p_ord = p_str / p_b;
                p_pb  = p_str;
            }
            else
            {
                p_b   = 1u;
                p_ord = p_str;
                p_pb  = p_str;
            }
            if (p_ord > MOPT_MAX_PF_TAPS)
            {
                p_ord = MOPT_MAX_PF_TAPS;
                p_dt  = 0u;
            }
            else if (p_ord + p_dt > MOPT_MAX_PF_TAPS)
            {
                p_dt = MOPT_MAX_PF_TAPS - p_ord;
            }
            for (uint32_t m = 0; m < NBmode; m++)
            {
                const float *row = &pfm_p[(size_t) m * p_str];
                uint32_t     jl  = m % p_b;
                double       dcs = 0.0;
                double       l1  = 0.0;
                for (uint32_t t = 0; t < p_ord; t++)
                {
                    double tv = (double) row[(size_t) t * p_b + jl];
                    if (isfinite(tv))
                    {
                        dcs += tv;
                        l1  += fabs(tv);
                    }
                }
                for (uint32_t t = 0; t < p_dt; t++)
                {
                    double tv = (double) row[p_pb + t];
                    if (isfinite(tv))
                    {
                        dcs += tv;
                        l1  += fabs(tv);
                    }
                }
                if (l1 > 1.0e-6)
                {
                    if (dcs < 0.0) dcs = 0.0;
                    if (dcs > 1.05) dcs = 1.05;
                    pf_dc_vec[m] = (float) dcs;
                }
            }
        }

        double sum_opt_v = 0.0;

        for (uint32_t m = 0; m < NBmode; m++)
        {
            uint32_t best_c    = 0;
            double   best_mu   = 0.0;
            double   kappa2_m  = (use_rv && rv_lo_ref > 1.0e-24 && (double) rv_ol_vec[m] > rv_lo_ref)
                                     ? ((double) rv_ol_vec[m] / rv_lo_ref)
                                     : 1.0;
            double   kappa_m   = sqrt(kappa2_m);
            double   gdc_max_m = (m >= n_free && rv_lo_ref > 1.0e-24)
                                     ? mopt_rv_gdc_max((double) rv_ol_vec[m], rv_lo_ref)
                                     : 1.0e9;
            /* Universal Wiener minimum-MSE static windup bound (basis- & stage-agnostic):
             * Minimizing sig^2/(1+G)^2 + (G/(1+G))^2 * bias^2 with 3-sigma non-photon optical
             * systematic bias^2 = (3 * bar_opt * kappa_m)^2 gives G* = sig^2 / bias^2,
             * plus baseline budget G0 / kappa_m for small well-sensed modes. */
            if (p_gdc_base > 0.0f && bar_opt2 > 1.0e-24)
            {
                double nv     = (double) nvar_ema[m];
                double nveff  = (nv > (double) rv_ol_vec[m]) ? nv : (double) rv_ol_vec[m];
                double sig_v  = ((double) ol_tot_vec[m] > nveff)
                                    ? ((double) ol_tot_vec[m] - nveff)
                                    : 0.0;
                double bias2  = 9.0 * bar_opt2 * kappa2_m;
                double g_phys = ((double) p_gdc_base / kappa_m) + (sig_v / bias2);
                if (g_phys < 2.0)
                {
                    g_phys = 2.0;
                }
                if (g_phys < gdc_max_m)
                {
                    gdc_max_m = g_phys;
                }
            }
            gdc_cap_vec[m] = (float) ((gdc_max_m > 1.0e8) ? 1.0e8 : gdc_max_m);
            float    a_max_m   = cur_amax;
            if (p_alpha_max_hi >= cur_amin && p_alpha_max_hi < cur_amax && m >= 20u)
            {
                float t = (float) (m - 20u) / 80.0f;
                if (t > 1.0f)
                {
                    t = 1.0f;
                }
                a_max_m = cur_amax + t * (p_alpha_max_hi - cur_amax);
            }

            if (any_pf_active && pf_active[m] && mu_max_c > 1.0e-4f)
            {
                /* Exact OLS Stein-shrunk mu*(c,m) + HF PF jitter penalty + parallel DC prior */
                double mu_cap = (p_pf_mode == 1u) ? (double) mu_max_c
                                                  : ((mu_max_c < 0.90f) ? (double) mu_max_c : 0.90);
                double exc_rv = (rv_anom[m] > 1.5f) ? ((double) rv_anom[m] - 1.5) : 0.0;
                double dl_exc = ((double) d_lam_m[m] > 0.08)
                                    ? ((double) d_lam_m[m] - 0.08)
                                    : 0.0;
                double mu_cap_m = mu_cap / (1.0 + 0.8 * exc_rv * exc_rv + 2.5 * dl_exc);
                double dc_m     = ((double) pf_dc_vec[m] > 0.20) ? (double) pf_dc_vec[m] : 0.20;
                if (p_pf_mode != 1u && gdc_max_m < 1.0e6)
                {
                    double mu_gdc = 1.0 - 1.0 / (1.0 + 0.5 * gdc_max_m);
                    if (mu_cap_m > mu_gdc)
                    {
                        mu_cap_m = mu_gdc;
                    }
                }
                double n_dof     = (n_eff_pf[m] > 64.0f) ? ((double) n_eff_pf[m] / 8.0) : 8.0;
                double pf_hf_pen = (4.0 * ((double) lam_dm + (double) d_lam_m[m]) +
                                    (double) lam_slew) * (double) pf_hf_var[m];
                double w_dc_m = 0.0;
                if (p_pf_mode == 1u && rv_anom[m] <= 2.5f &&
                    (double) cost_res_use[m] < 0.95 * (double) cost_ol_use[m])
                {
                    double mr = (double) m / 100.0;
                    w_dc_m    = 0.14 * (double) cost_res_use[m] / (1.0 + mr * mr);
                }
                double best_j  = 1.0e30;
                int    found_c = 0;
                for (uint32_t c = 0; c < nc; c++)
                {
                    if (grid.alpha[c] > a_max_m + 1.0e-6f)
                    {
                        continue;
                    }
                    double mu_cap_c = mu_cap_m;
                    if (gdc_max_m < 1.0e6)
                    {
                        double leak_c = 1.0 - (double) grid.alpha[c];
                        if (leak_c < 1.0e-5)
                        {
                            leak_c = 1.0e-5;
                        }
                        double g_int_c = (double) grid.g_eff[c] / leak_c;
                        if (g_int_c > gdc_max_m + 1.0e-6)
                        {
                            continue;
                        }
                        if (p_pf_mode == 1u)
                        {
                            /* Exact parallel-mode DC gain G_DC = (g_int + mu*dc)/(1 - mu*dc) <= gdc_max_m */
                            double mu_gdc_c =
                                (gdc_max_m - g_int_c) / ((gdc_max_m + 1.0) * dc_m);
                            if (mu_gdc_c < 0.0)
                            {
                                mu_gdc_c = 0.0;
                            }
                            if (mu_cap_c > mu_gdc_c)
                            {
                                mu_cap_c = mu_gdc_c;
                            }
                            /* Downward plant-attenuation passivity margin: guarantees closed-loop
                             * DC denominator D_CL(gamma) = 1 + gamma*G_int - (1-gamma)*mu*dc >= 1
                             * down to gamma = 1/3 (3x optical-gain / spider / clipping drop). */
                            double mu_pass_c = (0.50 * g_int_c) / dc_m;
                            if (mu_cap_c > mu_pass_c)
                            {
                                mu_cap_c = mu_pass_c;
                            }
                        }
                    }
                    size_t cidx   = (size_t) c * NBmode + m;
                    double A      = (double) cost_ol_use[cidx];
                    double B      = (double) cost_res_use[cidx];
                    double D      = (double) cost_x_use[cidx];
                    double denom0 = A + B - 2.0 * D;
                    double denom  = denom0 + pf_hf_pen;
                    double mu_c   = 0.0;
                    if (denom0 > 1.0e-12 && denom > 1.0e-12)
                    {
                        double ad    = A - D;
                        double b_res = A - (ad * ad) / denom0;
                        if (b_res < 0.0)
                        {
                            b_res = 0.0;
                        }
                        double se_ad = sqrt(b_res * denom0 / n_dof);
                        double num   = ad - 0.90 * se_ad;
                        if (num > 0.0)
                        {
                            mu_c = num / (denom + 0.015 * b_res);
                            if (mu_c > mu_cap_c)
                            {
                                mu_c = mu_cap_c;
                            }
                        }
                    }
                    double jc = A - 2.0 * (A - D) * mu_c + denom * mu_c * mu_c;
                    if (w_dc_m > 1.0e-6)
                    {
                        double e0  = (double) grid.etf2[(size_t) c * nf_comb];
                        double e10 = (double) grid.etf2[(size_t) c * nf_comb + k_10hz];
                        jc        += w_dc_m * (0.65 * e0 + 0.35 * e10);
                    }
                    if (!found_c || jc < best_j)
                    {
                        best_j  = jc;
                        best_c  = c;
                        best_mu = mu_c;
                        found_c = 1;
                    }
                }
                size_t bidx  = (size_t) best_c * NBmode + m;
                double rA    = (double) cost_ol_pf[bidx];
                double rB    = (double) cost_res[bidx];
                double rD    = (double) cost_x[bidx];
                double rcost = rA - 2.0 * (rA - rD) * best_mu +
                               (rA + rB - 2.0 * rD) * best_mu * best_mu;
                if (isfinite(rcost) && rcost > 0.0 && rcost < 1.0e20)
                {
                    sum_opt_v += rcost;
                }
            }
            else
            {
                float best_v  = 1.0e30f;
                int   found_c = 0;
                for (uint32_t c = 0; c < nc; c++)
                {
                    if (grid.alpha[c] > a_max_m + 1.0e-6f)
                    {
                        continue;
                    }
                    if (gdc_max_m < 1.0e6)
                    {
                        double leak_c = 1.0 - (double) grid.alpha[c];
                        if (leak_c < 1.0e-5)
                        {
                            leak_c = 1.0e-5;
                        }
                        if ((double) grid.g_eff[c] > gdc_max_m * leak_c + 1.0e-6)
                        {
                            continue;
                        }
                    }
                    float v = cost_use[(size_t) c * NBmode + m];
                    if (!found_c || v < best_v)
                    {
                        best_v  = v;
                        best_c  = c;
                        found_c = 1;
                    }
                }
                float raw_cost = cost_mat[(size_t) best_c * NBmode + m];
                if (isfinite(raw_cost) && raw_cost > 0.0f && raw_cost < 1.0e20f)
                {
                    sum_opt_v += (double) raw_cost;
                }
            }

            float g_raw = (grid.g_eff[best_c] / og_vec[m]) * ring_scl[m];
            if (g_raw < g_min_c)
            {
                g_raw = g_min_c;
            }
            if (g_raw > g_max_c)
            {
                g_raw = g_max_c;
            }
            float a_raw  = grid.alpha[best_c];
            float mu_raw = (float) best_mu * pf_ring_scl[m];
            if (mu_raw < 0.0f)
            {
                mu_raw = 0.0f;
            }
            if (mu_raw > mu_max_c)
            {
                mu_raw = mu_max_c;
            }

            /* Anti-windup clipping guard: nudge leak stronger when mode clips heavily */
            if (has_lim && p_clip_thresh > 0.0f)
            {
                float cf = imglim.im->array.F[m];
                if (isfinite(cf) && cf > p_clip_thresh)
                {
                    float a_nudge = a_raw - 0.02f;
                    a_raw         = (a_nudge > cur_amin) ? a_nudge : cur_amin;
                }
            }

            g_tgt[m]  = g_raw;
            a_tgt[m]  = a_raw;
            mu_tgt[m] = mu_raw;
        }
        prev_opt_v = sum_opt_v;

        /* 9. Asymmetric SNR-adaptive EMA smoothing on published (g_pub, a_pub, mu_pub) */
        float b_up_base = (p_ema_up > 0.01f && p_ema_up <= 1.0f) ? p_ema_up : 0.30f;
        float b_dn_base = (p_ema_down > 0.01f && p_ema_down <= 1.0f) ? p_ema_down : 0.60f;
        for (uint32_t m = 0; m < NBmode; m++)
        {
            float sn = mode_snr[m];
            float bu;
            float bd;
            float ba;
            if (reset_now || o_n_updates < 2u)
            {
                bu = 0.80f;
                bd = 0.90f;
                ba = 0.85f;
            }
            else if (reg_switch_now && sn > 2.0f)
            {
                bu = 0.60f;
                bd = 0.75f;
                ba = 0.65f;
            }
            else
            {
                float sn_f = sn / (sn + 1.5f);
                bu         = b_up_base * (0.50f + 1.00f * sn_f);
                bd         = b_dn_base * (0.75f + 0.50f * sn_f);
                if (bu > 0.80f)
                {
                    bu = 0.80f;
                }
                if (bd > 0.90f)
                {
                    bd = 0.90f;
                }
                /* Fast upward alpha jump if a mode shows strong DC droop on WFS */
                ba = (a_tgt[m] > a_pub[m] && has_wfs &&
                      dc_wfs[m] * dc_wfs[m] > 0.15f * ol_ms_sl[m])
                         ? 0.80f
                         : bu;
            }
            float bg = (g_tgt[m] < g_pub[m]) ? bd : bu;
            if (!ring_flg[m])
            {
                g_pub[m] = (1.0f - bg) * g_pub[m] + bg * g_tgt[m];
            }
            a_pub[m] = (1.0f - ba) * a_pub[m] + ba * a_tgt[m];
            float a_cap_m = cur_amax;
            if (p_alpha_max_hi >= cur_amin && p_alpha_max_hi < cur_amax && m >= 20u)
            {
                float t = (float) (m - 20u) / 80.0f;
                if (t > 1.0f)
                {
                    t = 1.0f;
                }
                float am = cur_amax + t * (p_alpha_max_hi - cur_amax);
                if (am < a_cap_m)
                {
                    a_cap_m = am;
                }
            }
            double gdc_max_m = (double) gdc_cap_vec[m];
            double g_eff_cur = (double) g_pub[m] * (double) og_vec[m];
            if (g_eff_cur > 1.0e-6 && gdc_max_m < 1.0e6)
            {
                double ac = 1.0 - g_eff_cur / gdc_max_m;
                if (ac < (double) cur_amin)
                {
                    ac = (double) cur_amin;
                }
                if (ac < (double) a_cap_m)
                {
                    a_cap_m = (float) ac;
                }
            }
            if (a_pub[m] < cur_amin)
            {
                a_pub[m] = cur_amin;
            }
            if (a_pub[m] > a_cap_m)
            {
                a_pub[m] = a_cap_m;
            }

            if (!pf_active[m])
            {
                mu_pub[m] = 0.0f;
            }
            else if (!ring_flg[m])
            {
                float bmu = (mu_tgt[m] < mu_pub[m]) ? bd : bu;
                mu_pub[m] = (1.0f - bmu) * mu_pub[m] + bmu * mu_tgt[m];
            }
            if (mu_pub[m] < 0.0f)
            {
                mu_pub[m] = 0.0f;
            }
            float mu_pub_cap = mu_max_c;
            if (p_pf_mode == 1u)
            {
                double leak_pub = 1.0 - (double) a_pub[m];
                if (leak_pub < 1.0e-5)
                {
                    leak_pub = 1.0e-5;
                }
                double g_int_pub = g_eff_cur / leak_pub;
                double dc_m      = ((double) pf_dc_vec[m] > 0.20) ? (double) pf_dc_vec[m] : 0.20;
                if (gdc_max_m < 1.0e6)
                {
                    double mu_gdc = (gdc_max_m - g_int_pub) / ((gdc_max_m + 1.0) * dc_m);
                    if (mu_gdc < 0.0)
                    {
                        mu_gdc = 0.0;
                    }
                    if (mu_gdc < (double) mu_pub_cap)
                    {
                        mu_pub_cap = (float) mu_gdc;
                    }
                }
                double mu_pass = (0.50 * g_int_pub) / dc_m;
                if (mu_pass < (double) mu_pub_cap)
                {
                    mu_pub_cap = (float) mu_pass;
                }
            }
            if (mu_pub[m] > mu_pub_cap)
            {
                mu_pub[m] = mu_pub_cap;
            }
        }

        /* 10a. Compute exact combined (integrator + PF) g_eff, 0-dB BW [Hz], & DC leak frac */
        {
            const float *pfm_ptr   = NULL;
            uint32_t     pf_stride = 0u;
            uint32_t     pf_b      = 1u;
            uint32_t     pf_p      = 0u;
            uint32_t     pf_pb     = 0u;
            uint32_t     pf_dtail  = 0u;
            int pfmat_live = (has_pfmat && imgpfmat.md[0].cnt0 > 0);
            if (has_pfmat && imgpfmat.md[0].size[1] >= NBmode)
            {
                pf_stride = imgpfmat.md[0].size[0];
                pf_b      = (p_pf_blocksize > 0u) ? p_pf_blocksize : 1u;
                pf_p      = (p_pf_order > 0u) ? p_pf_order : 1u;
                pf_pb     = pf_p * pf_b;
                if (pf_stride >= pf_pb && pf_pb > 0u)
                {
                    pf_dtail = pf_stride - pf_pb;
                }
                else if (pf_b > 1u && (pf_stride % pf_b) == 0u)
                {
                    pf_p     = pf_stride / pf_b;
                    pf_pb    = pf_stride;
                    pf_dtail = 0u;
                }
                else
                {
                    pf_b     = 1u;
                    pf_p     = pf_stride;
                    pf_pb    = pf_stride;
                    pf_dtail = 0u;
                }
                if (pf_p > MOPT_MAX_PF_TAPS)
                {
                    pf_p     = MOPT_MAX_PF_TAPS;
                    pf_dtail = 0u;
                }
                else if (pf_p + pf_dtail > MOPT_MAX_PF_TAPS)
                {
                    pf_dtail = MOPT_MAX_PF_TAPS - pf_p;
                }
                pfm_ptr = imgpfmat.im->array.F;
            }
            const float *mg_live_arr  = img_mgain.im->array.F;
            const float *mm_live_arr  = img_mmult.im->array.F;
            const float *mpf_live_arr = (img_mpfmix.im->md[0].cnt0 > 0)
                                            ? img_mpfmix.im->array.F
                                            : NULL;
            double       pf_lk        = (p_pf_leak > 0.0f) ? (double) p_pf_leak : 0.0;
            uint32_t     pf_lk0       = p_pf_leak_start;
            uint32_t     pf_md        = p_pf_mode;

#pragma omp parallel
            {
                double w_taps[MOPT_MAX_PF_TAPS];
                double hm_r[MOPT_DIAG_NF];
                double hm_i[MOPT_DIAG_NF];
                float  ht_loc[MOPT_MAX_TAPS];
#pragma omp for schedule(static)
                for (uint32_t m = 0; m < NBmode; m++)
                {
                    double gl = (p_apply_gain != 0) ? (double) g_pub[m] : (double) mg_live_arr[m];
                    double al = (p_apply_mult != 0) ? (double) a_pub[m] : (double) mm_live_arr[m];
                    double ul = 0.0;
                    if (any_pf_active && pf_active[m])
                    {
                        ul = (p_apply_pfmix != 0)
                                 ? (double) mu_pub[m]
                                 : ((mpf_live_arr != NULL) ? (double) mpf_live_arr[m] : 0.0);
                    }
                    if (!isfinite(gl) || gl < 0.0)
                    {
                        gl = 0.0;
                    }
                    if (!isfinite(al) || al < 0.0)
                    {
                        al = 0.0;
                    }
                    else if (al > 0.999999)
                    {
                        al = 0.999999;
                    }
                    if (!isfinite(ul) || ul < 0.0)
                    {
                        ul = 0.0;
                    }
                    else if (ul > 1.0)
                    {
                        ul = 1.0;
                    }
                    double ge    = gl * (double) og_vec[m];
                    double pf_mm = 1.0;
                    if (pf_lk > 0.0 && m >= pf_lk0)
                    {
                        pf_mm = 1.0 - pf_lk * (1.0 - al);
                        if (pf_mm < 0.0)
                        {
                            pf_mm = 0.0;
                        }
                        else if (pf_mm > 1.0)
                        {
                            pf_mm = 1.0;
                        }
                    }
                    double mu_eff = ul * pf_mm;

                    uint32_t nt_pf = 0u;
                    if (mu_eff > 1.0e-6)
                    {
                        if (pfm_ptr != NULL && pf_p > 0u)
                        {
                            const float *row = &pfm_ptr[(size_t) m * pf_stride];
                            uint32_t     jl  = m % pf_b;
                            double       l1  = 0.0;
                            for (uint32_t t = 0; t < pf_p; t++)
                            {
                                double tv = (double) row[(size_t) t * pf_b + jl];
                                w_taps[t] = isfinite(tv) ? tv : 0.0;
                                l1       += fabs(w_taps[t]);
                            }
                            for (uint32_t t = 0; t < pf_dtail; t++)
                            {
                                double tv        = (double) row[pf_pb + t];
                                w_taps[pf_p + t] = isfinite(tv) ? tv : 0.0;
                                l1              += fabs(w_taps[pf_p + t]);
                            }
                            if (pfmat_live || l1 > 1.0e-6)
                            {
                                nt_pf = pf_p + pf_dtail;
                            }
                            else
                            {
                                w_taps[0] = 1.0;
                                nt_pf     = 1u;
                            }
                        }
                        else
                        {
                            w_taps[0] = 1.0;
                            nt_pf     = 1u;
                        }
                    }

                    double w0_pos = (nt_pf > 0u && w_taps[0] > 0.0) ? w_taps[0] : 0.0;
                    double geff_m = (pf_md == 1u) ? (ge + mu_eff * w0_pos)
                                                  : ((1.0 - ul) * ge + mu_eff * w0_pos);
                    geff_out[m]   = (float) geff_m;

                    const double *hr_use = hd_diag_r;
                    const double *hi_use = hd_diag_i;
                    if (kern.mode == 2 && m < kern.nmode)
                    {
                        for (uint32_t l = 0; l < kern.ntaps; l++)
                        {
                            ht_loc[l] = kern.h_diag[(size_t) l * kern.nmode + m];
                        }
                        mopt_eval_plant_resp(ht_loc, kern.ntaps, (double) cur_lat, w_diag,
                                             MOPT_DIAG_NF, hm_r, hm_i);
                        hr_use = hm_r;
                        hi_use = hm_i;
                    }

                    double s_prev   = 1.0;
                    double bw_hz    = 0.0;
                    int    bw_found = 0;
                    double dc_frac  = 1.0;
                    for (uint32_t k = 0; k < MOPT_DIAG_NF; k++)
                    {
                        const double *cp = &cos_dp[(size_t) k * MOPT_MAX_PF_TAPS];
                        const double *sp = &sin_dp[(size_t) k * MOPT_MAX_PF_TAPS];
                        double        c1 = cp[1];
                        double        s1 = sp[1];
                        double        hr = hr_use[k];
                        double        hi = hi_use[k];
                        double        hfr = 0.0;
                        double        hfi = 0.0;
                        if (nt_pf > 0u)
                        {
                            double fr = 0.0;
                            double fi = 0.0;
                            for (uint32_t t = 0; t < nt_pf; t++)
                            {
                                double wt = w_taps[t];
                                fr       += wt * cp[t];
                                fi       -= wt * sp[t];
                            }
                            hfr = mu_eff * (hr * fr - hi * fi);
                            hfi = mu_eff * (hr * fi + hi * fr);
                        }

                        double num_r, num_i, den_r, den_i;
                        if (pf_md == 1u)
                        {
                            double dr = 1.0 - al * c1;
                            double di = al * s1;
                            double pr = 1.0 - hfr;
                            double pi = -hfi;
                            num_r     = dr * pr - di * pi;
                            num_i     = dr * pi + di * pr;
                            den_r     = dr + ge * hr;
                            den_i     = di + ge * hi;
                        }
                        else
                        {
                            double omu = 1.0 - ul;
                            double dr  = 1.0 - omu * al * c1;
                            double di  = omu * al * s1;
                            num_r      = dr - hfr;
                            num_i      = di - hfi;
                            den_r      = dr + omu * ge * hr;
                            den_i      = di + omu * ge * hi;
                        }
                        double den2 = den_r * den_r + den_i * den_i;
                        double smag = (den2 > 1.0e-18)
                                          ? sqrt((num_r * num_r + num_i * num_i) / den2)
                                          : 1.0;
                        if (k == 0u)
                        {
                            dc_frac = smag;
                            s_prev  = smag;
                            if (smag >= 1.0)
                            {
                                bw_hz    = 0.0;
                                bw_found = 1;
                                break;
                            }
                        }
                        else if (smag >= 1.0)
                        {
                            double ds = smag - s_prev;
                            double t  = (ds > 1.0e-12) ? ((1.0 - s_prev) / ds) : 0.0;
                            if (t < 0.0)
                            {
                                t = 0.0;
                            }
                            else if (t > 1.0)
                            {
                                t = 1.0;
                            }
                            bw_hz    = f_diag[k - 1u] + t * (f_diag[k] - f_diag[k - 1u]);
                            bw_found = 1;
                            break;
                        }
                        else
                        {
                            s_prev = smag;
                        }
                    }
                    if (!bw_found)
                    {
                        bw_hz = f_diag[MOPT_DIAG_NF - 1u];
                    }
                    if (dc_frac < 0.0)
                    {
                        dc_frac = 0.0;
                    }
                    else if (dc_frac > 2.0)
                    {
                        dc_frac = 2.0;
                    }
                    bw_out[m] = (float) bw_hz;
                    dc_out[m] = (float) dc_frac;
                }
            }

            img_out_geff.md[0].write = 1;
            img_out_bw.md[0].write   = 1;
            img_out_dc.md[0].write   = 1;
            memcpy(img_out_geff.im->array.F, geff_out, sizeof(float) * NBmode);
            memcpy(img_out_bw.im->array.F, bw_out, sizeof(float) * NBmode);
            memcpy(img_out_dc.im->array.F, dc_out, sizeof(float) * NBmode);
            processinfo_update_output_stream(processinfo, img_out_geff.im, NULL);
            processinfo_update_output_stream(processinfo, img_out_bw.im, NULL);
            processinfo_update_output_stream(processinfo, img_out_dc.im, NULL);
        }

        /* 10b. Publish shadow diagnostic SHM streams (img_out_g posted last as sync barrier) */
        img_out_a.md[0].write   = 1;
        img_out_mu.md[0].write  = 1;
        img_out_snr.md[0].write = 1;
        img_out_tau.md[0].write = 1;
        img_out_rng.md[0].write = 1;
        img_out_g.md[0].write   = 1;
        for (uint32_t m = 0; m < NBmode; m++)
        {
            img_out_a.im->array.F[m]   = a_pub[m];
            img_out_mu.im->array.F[m]  = mu_pub[m];
            img_out_snr.im->array.F[m] = mode_snr[m];
            img_out_tau.im->array.F[m] = tau_mem_m[m];
            img_out_rng.im->array.F[m] = ring_scl[m];
            img_out_g.im->array.F[m]   = g_pub[m];
        }
        processinfo_update_output_stream(processinfo, img_out_a.im, NULL);
        processinfo_update_output_stream(processinfo, img_out_mu.im, NULL);
        processinfo_update_output_stream(processinfo, img_out_snr.im, NULL);
        processinfo_update_output_stream(processinfo, img_out_tau.im, NULL);
        processinfo_update_output_stream(processinfo, img_out_rng.im, NULL);
        processinfo_update_output_stream(processinfo, img_out_g.im, NULL);

        /* 11. Optionally apply live to mfilt's mgainfact / mmultfact / mPFmixfact */
        int did_apply = 0;
        if (p_apply_gain != 0)
        {
            float lg = (p_loopgain_ref > 1.0e-5f)
                           ? p_loopgain_ref
                           : mopt_detect_scalar_ref(img_mgain.im, img_mgainf.im, NBmode, med_buf);
            if (lg < 1.0e-5f)
            {
                lg = 1.0f;
            }
            img_mgainf.md[0].write = 1;
            for (uint32_t m = 0; m < NBmode; m++)
            {
                img_mgainf.im->array.F[m] = g_pub[m] / lg;
            }
            processinfo_update_output_stream(processinfo, img_mgainf.im, NULL);
            did_apply = 1;
        }
        if (p_apply_mult != 0)
        {
            float lm = (p_loopmult_ref > 1.0e-5f)
                           ? p_loopmult_ref
                           : mopt_detect_scalar_ref(img_mmult.im, img_mmultf.im, NBmode, med_buf);
            if (lm < 1.0e-5f)
            {
                lm = 1.0f;
            }
            float max_f = 0.9999f / lm;
            img_mmultf.md[0].write = 1;
            for (uint32_t m = 0; m < NBmode; m++)
            {
                float fv = a_pub[m] / lm;
                if (fv > max_f)
                {
                    fv = max_f;
                }
                if (fv < 0.0f)
                {
                    fv = 0.0f;
                }
                img_mmultf.im->array.F[m] = fv;
            }
            processinfo_update_output_stream(processinfo, img_mmultf.im, NULL);
            did_apply = 1;
        }
        if (p_apply_pfmix != 0)
        {
            float lpf = (p_pfmix_ref > 1.0e-5f)
                            ? p_pfmix_ref
                            : mopt_detect_scalar_ref(img_mpfmix.im, img_mpfmixf.im, NBmode,
                                                     med_buf);
            if (lpf < 1.0e-5f)
            {
                lpf = 1.0f;
            }
            float max_f = 1.0f / lpf;
            img_mpfmixf.md[0].write = 1;
            for (uint32_t m = 0; m < NBmode; m++)
            {
                float fv = mu_pub[m] / lpf;
                if (fv > max_f)
                {
                    fv = max_f;
                }
                if (fv < 0.0f)
                {
                    fv = 0.0f;
                }
                img_mpfmixf.im->array.F[m] = fv;
            }
            processinfo_update_output_stream(processinfo, img_mpfmixf.im, NULL);
            did_apply = 1;
        }
        if (did_apply)
        {
            o_applied_cnt++;
        }

        /* 12. Update FPS dashboard scalars */
        o_n_updates++;
        for (uint32_t m = 0; m < NBmode; m++)
        {
            med_buf[m] = (double) g_pub[m];
        }
        o_g_med       = mopt_median_f64(med_buf, NBmode);
        uint32_t lo_n = (NBmode < 20u) ? NBmode : 20u;
        for (uint32_t m = 0; m < lo_n; m++)
        {
            med_buf[m] = (double) g_pub[m];
        }
        o_g_lo_med = mopt_median_f64(med_buf, lo_n);
        if (NBmode > 20u)
        {
            for (uint32_t m = 20u; m < NBmode; m++)
            {
                med_buf[m - 20u] = (double) g_pub[m];
            }
            o_g_hi_med = mopt_median_f64(med_buf, NBmode - 20u);
        }
        else
        {
            o_g_hi_med = o_g_lo_med;
        }

        for (uint32_t m = 0; m < NBmode; m++)
        {
            med_buf[m] = (double) a_pub[m];
        }
        o_a_med = mopt_median_f64(med_buf, NBmode);
        for (uint32_t m = 0; m < lo_n; m++)
        {
            med_buf[m] = (double) a_pub[m];
        }
        o_a_lo_med = mopt_median_f64(med_buf, lo_n);
        if (NBmode > 20u)
        {
            for (uint32_t m = 20u; m < NBmode; m++)
            {
                med_buf[m - 20u] = (double) a_pub[m];
            }
            o_a_hi_med = mopt_median_f64(med_buf, NBmode - 20u);
        }
        else
        {
            o_a_hi_med = o_a_lo_med;
        }

        for (uint32_t m = 0; m < NBmode; m++)
        {
            med_buf[m] = (double) mu_pub[m];
        }
        o_mu_med = mopt_median_f64(med_buf, NBmode);
        for (uint32_t m = 0; m < lo_n; m++)
        {
            med_buf[m] = (double) mu_pub[m];
        }
        o_mu_lo_med = mopt_median_f64(med_buf, lo_n);
        if (NBmode > 20u)
        {
            for (uint32_t m = 20u; m < NBmode; m++)
            {
                med_buf[m - 20u] = (double) mu_pub[m];
            }
            o_mu_hi_med = mopt_median_f64(med_buf, NBmode - 20u);
        }
        else
        {
            o_mu_hi_med = o_mu_lo_med;
        }

        for (uint32_t m = 0; m < NBmode; m++)
        {
            med_buf[m] = (double) geff_out[m];
        }
        o_geff_med = mopt_median_f64(med_buf, NBmode);
        for (uint32_t m = 0; m < NBmode; m++)
        {
            med_buf[m] = (double) bw_out[m];
        }
        o_bw_med_hz = mopt_median_f64(med_buf, NBmode);
        for (uint32_t m = 0; m < NBmode; m++)
        {
            med_buf[m] = (double) dc_out[m];
        }
        o_dc_uncorr_med = mopt_median_f64(med_buf, NBmode);

        for (uint32_t m = 0; m < NBmode; m++)
        {
            med_buf[m] = (double) mode_snr[m];
        }
        o_snr_med = mopt_median_f64(med_buf, NBmode);
        for (uint32_t m = 0; m < NBmode; m++)
        {
            med_buf[m] = (double) tau_mem_m[m];
        }
        o_tau_med_s   = mopt_median_f64(med_buf, NBmode);
        o_ol_rms      = (float) sqrt(sum_ol_v);
        o_pred_rms    = (float) sqrt(sum_opt_v);
        o_var_red_pct = (sum_ol_v > 1.0e-24)
                            ? (float) (100.0 * (sum_ol_v - sum_opt_v) / sum_ol_v)
                            : 0.0f;

        /* 10b. Optional rotated-basis (g_rot, a_rot) Parseval solve when .inQ is active */
        if (has_inq && rot_M > 0u && img_rot_ga.im != NULL)
        {
            uint32_t q_sl    = 0u;
            uint64_t prev_q0 = rot_q_cnt0;
            if (milk_shm_pingpong_try_acquire(imgq.im, &rot_q_cnt0, &q_sl))
            {
                size_t       mm  = (size_t) rot_M * rot_M;
                const float *src = &imgq.im->array.F[milk_shm_pingpong_slice_offset(2u * mm, q_sl)];
                memcpy(rot_A_tmp, src, sizeof(float) * mm);
                if (!milk_shm_pingpong_verify_read(imgq.im, rot_q_cnt0))
                {
                    rot_q_cnt0 = prev_q0;
                }
                else
                {
                    int fin_ok = 1;
                    for (size_t k = 0; k < mm; k++)
                    {
                        if (!isfinite(rot_A_tmp[k]))
                        {
                            fin_ok = 0;
                            break;
                        }
                    }
                    if (fin_ok)
                    {
                        memcpy(rot_A_in, rot_A_tmp, sizeof(float) * mm);
                        memset(rot_pow_ema, 0, sizeof(float) * (size_t) nf_hi_all * rot_M);
                        rot_n_upd = 0u;
                    }
                }
            }

            /* Project tmp_ol[0..ns_ol-1, 0..rot_M-1] -> rot_z_ol = tmp_ol * A_in^T */
#ifdef HAVE_BLAS
            cblas_sgemm(CblasRowMajor, CblasNoTrans, CblasTrans, (int) ns_ol, (int) rot_M,
                        (int) rot_M, 1.0f, tmp_ol, (int) NBmode, rot_A_in, (int) rot_M, 0.0f,
                        rot_z_ol, (int) rot_M);
#else
            for (uint32_t t = 0; t < ns_ol; t++)
            {
                const float *xo = &tmp_ol[(size_t) t * NBmode];
                float       *zr = &rot_z_ol[(size_t) t * rot_M];
                for (uint32_t j = 0; j < rot_M; j++)
                {
                    const float *ar = &rot_A_in[(size_t) j * rot_M];
                    float        ac = 0.0f;
                    for (uint32_t i = 0; i < rot_M; i++)
                    {
                        ac += ar[i] * xo[i];
                    }
                    zr[j] = ac;
                }
            }
#endif
            rot_n_upd++;
            float r_ema_w = (rot_n_upd <= 4u) ? (1.0f / (float) rot_n_upd) : 0.20f;
            float *r_fft  = (float *) malloc(sizeof(float) * 2u * nseg_hi);
            if (r_fft != NULL)
            {
                for (uint32_t j = 0; j < rot_M; j++)
                {
                    double mu_j = 0.0;
                    for (uint32_t t = 0; t < ns_ol; t++)
                    {
                        mu_j += (double) rot_z_ol[(size_t) t * rot_M + j];
                    }
                    mu_j /= (double) ns_ol;
                    for (uint32_t k = 0; k < nf_hi_all; k++)
                    {
                        double p_k = 0.0;
                        if (k == 0u)
                        {
                            p_k = mu_j * mu_j;
                        }
                        rot_pow_ema[(size_t) k * rot_M + j] =
                            (1.0f - r_ema_w) * rot_pow_ema[(size_t) k * rot_M + j] +
                            r_ema_w * (float) p_k;
                    }
                    for (uint32_t w = 0; w < nwin_hi; w++)
                    {
                        uint32_t off = w * step_hi;
                        for (uint32_t i = 0; i < nseg_hi; i++)
                        {
                            uint32_t idx = (off + i < ns_ol) ? (off + i) : (ns_ol - 1u);
                            double   v   = (double) rot_z_ol[(size_t) idx * rot_M + j] - mu_j;
                            r_fft[2u * i]      = (float) (v * (double) hann_hi[i]);
                            r_fft[2u * i + 1u] = 0.0f;
                        }
                        mopt_fft1d_c2c(r_fft, nseg_hi);
                        for (uint32_t k = 1u; k < nf_hi_all; k++)
                        {
                            double f2  = (k < nf_hi_all - 1u) ? 2.0 : 1.0;
                            double re  = (double) r_fft[2u * k];
                            double im  = (double) r_fft[2u * k + 1u];
                            double p_k = (re * re + im * im) * sc_hi * f2;
                            rot_pow_ema[(size_t) k * rot_M + j] += r_ema_w * (float) p_k;
                        }
                    }

                    /* Minimize Parseval cost over stable plant grid using matched frequency bins */
                    uint32_t best_c = 0u;
                    double   best_v = 1.0e38;
                    for (uint32_t c = 0; c < nc; c++)
                    {
                        double cost = (double) grid.wt_mat[(size_t) c * nf_comb + 0u] *
                                      (double) rot_pow_ema[j];
                        for (uint32_t kb = 0; kb < n_hi_keep; kb++)
                        {
                            uint32_t kf = k_hi_start + kb;
                            if (kf < nf_hi_all)
                            {
                                cost += (double) grid.wt_mat[(size_t) c * nf_comb + k_lo_end + kb] *
                                        (double) rot_pow_ema[(size_t) kf * rot_M + j];
                            }
                        }
                        if (cost < best_v)
                        {
                            best_v = cost;
                            best_c = c;
                        }
                    }
                    float g_r = grid.g_eff[best_c];
                    if (g_r < g_min_c) g_r = g_min_c;
                    if (g_r > g_max_c) g_r = g_max_c;
                    float a_r = grid.alpha[best_c];
                    if (a_r < cur_amin) a_r = cur_amin;
                    if (a_r > cur_amax) a_r = cur_amax;
                    rot_g_pub[j] = 0.70f * rot_g_pub[j] + 0.30f * g_r;
                    rot_a_pub[j] = 0.70f * rot_a_pub[j] + 0.30f * a_r;
                }
                free(r_fft);

                img_rot_ga.md[0].write = 1;
                memcpy(img_rot_ga.im->array.F, rot_g_pub, sizeof(float) * rot_M);
                memcpy(&img_rot_ga.im->array.F[rot_M], rot_a_pub, sizeof(float) * rot_M);
                processinfo_update_output_stream(processinfo, img_rot_ga.im, NULL);
            }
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
                processinfo,
                "g=%.3f(%.2f/%.2f) a=%.4f mu=%.2f(%.2f/%.2f) red=%.1f%% %.1fms",
                o_g_med, o_g_lo_med, o_g_hi_med, o_a_med, o_mu_med, o_mu_lo_med, o_mu_hi_med,
                o_var_red_pct, o_solve_ms);
        }
    }
    MILK_PROCINFO_END(self)

    mopt_kern_free(&kern);
    free(w_comb);
    free(slew_w);
    free(sinc2_inv);
    free(w_dense);
    free(cos_wd);
    free(sin_wd);
    free(w_diag);
    free(f_diag);
    free(hd_diag_r);
    free(hd_diag_i);
    free(cos_dp);
    free(sin_dp);
    free(geff_out);
    free(bw_out);
    free(dc_out);
    free(hann_hi);
    free(hann_dec);
    free(grid.etf2);
    free(grid.ctf2);
    free(grid.cslew);
    free(grid.wt_mat);
    free(grid.cint_r);
    free(grid.cint_i);
    free(grid.h2_plant);
    free(tmp_ol);
    free(tmp_wfs);
    free(tmp_pfres);
    free(dec_ring);
    free(dec_ring_pf);
    free(pow_sl);
    free(pow_ema);
    free(pow_ol_pf_sl);
    free(pow_ol_pf_ema);
    free(pow_res_sl);
    free(pow_res_ema);
    free(xre_or_sl);
    free(xre_or_ema);
    free(cost_mat);
    free(cost_ctf);
    free(cost_eb);
    free(cost_ol_pf);
    free(cost_res);
    free(cost_x);
    free(cost_ol_eb);
    free(cost_res_eb);
    free(cost_x_eb);
    free(cost_ol_pool);
    free(cost_res_pool);
    free(cost_x_pool);
    free(nvar_sl);
    free(nvar_ema);
    free(rv_ol_vec);
    free(rv_anom);
    free(d_lam_m);
    free(pf_hf_var);
    free(ol_ms_sl);
    free(ol_tot_vec);
    free(wfs_ms_sl);
    free(wfs_var_ema);
    free(gdc_cap_vec);
    free(n_eff_m);
    free(n_eff_pf);
    free(pf_dec_valid);
    free(pf_active);
    free(pf_was_act);
    free(mode_snr);
    free(tau_mem_m);
    free(g_pub);
    free(a_pub);
    free(mu_pub);
    free(g_tgt);
    free(a_tgt);
    free(mu_tgt);
    free(og_vec);
    free(pf_dc_vec);
    free(ring_scl);
    free(pf_ring_scl);
    free(ring_flg);
    free(ring_cln);
    free(pf_ring_cln);
    free(med_buf);
    free(dc_wfs);
    free(r_coord);
    free(eb_bof);
    free(eb_bin_y);
    free(eb_sm_y);
    free(eb_bin_a);
    free(eb_bin_b);
    free(eb_bin_d);
    free(eb_sm_a);
    free(eb_sm_b);
    free(eb_sm_d);
    free(rot_A_in);
    free(rot_A_tmp);
    free(rot_z_ol);
    free(rot_pow_ema);
    free(rot_g_pub);
    free(rot_a_pub);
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
                     "faint-star memory, dual change detection, James-Stein radial EB pooling, "
                     "and closed-loop lag-d ringing protection." },
    .srcfile = __FILE__,
    MILK_PARAMS_REF(cacao_modalopt),
    .compute = modalopt_compute,
};
EXPORT_FPSEXEC(cacao, "modalopt", runnable_AOloopControl_modalopt);
