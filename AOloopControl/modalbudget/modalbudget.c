// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    modalbudget.c
 * @brief   Live asynchronous per-mode AO residual variance breakdown monitor
 *          (`cacao-fpsexec-modalbudget`)
 *
 * Subscribes asynchronously to double-buffered pseudo-open-loop telemetry produced by
 * `cacao-fpsexec-mfilt` (`aol<N>_modevalOL_buff`) plus companion closed-loop WFS, PF
 * residual, controller gain/leak/PFmix, EOF matrices, optical-gain, and reconstructor
 * Fisher-variance streams.
 *
 * Publishes every slice (~4–8 Hz):
 *   1. Live 2D SHM table `aol<N>_modal_varbudget` `[NBmode x 14]` float32 in physical nm^2 OPD
 *      (columns defined by `MBUDGET_COL`: tot_sky, phot, ron, lag_pred, dc_leak, vib, probe,
 *       overshoot, noise_xeof, nopf_lag, nopf_noise, wfs_obs, wfs_mod, noise_1fr).
 *   2. Real-time FPS dashboard scalar totals (`.out.*`), closure ratio, Emp/Fisher, lag-d rho.
 *   3. Optional live-appended CSV time trace (`.outcsv`) for published simulation plots.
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

#include "milk_runnable.h"
#include "COREMOD_memory/COREMOD_memory.h"
#include "processinfo.h"

#include "AOloopControl.h"
#include "AOloopControl/modalbudget/mbudget_internal.h"

/* ================================================================
 * 1.  LOCAL FPS PARAMETER & OUTPUT VARIABLES
 * ============================================================= */

static uint64_t p_loopindex                                = 0;
static char     p_inol[FUNCTION_PARAMETER_STRMAXLEN]       = "aol0_modevalOL_buff";
static char     p_inwfs[FUNCTION_PARAMETER_STRMAXLEN]      = "";
static char     p_inpfres[FUNCTION_PARAMETER_STRMAXLEN]    = "";
static char     p_inprobe[FUNCTION_PARAMETER_STRMAXLEN]    = "none";
static char     p_ingain[FUNCTION_PARAMETER_STRMAXLEN]     = "";
static char     p_inmult[FUNCTION_PARAMETER_STRMAXLEN]     = "";
static char     p_inpfmix[FUNCTION_PARAMETER_STRMAXLEN]    = "";
static char     p_inpfstat[FUNCTION_PARAMETER_STRMAXLEN]   = "";
static char     p_inpfmat[FUNCTION_PARAMETER_STRMAXLEN]    = "";
static char     p_inpftrans[FUNCTION_PARAMETER_STRMAXLEN]  = "";
static char     p_inpflo[FUNCTION_PARAMETER_STRMAXLEN]     = "";
static char     p_inog[FUNCTION_PARAMETER_STRMAXLEN]       = "";
static char     p_inmwfs[FUNCTION_PARAMETER_STRMAXLEN]     = "";
static char     p_inrecgain[FUNCTION_PARAMETER_STRMAXLEN]  = "";
static char     p_inrecvar[FUNCTION_PARAMETER_STRMAXLEN]   = "";
static char     p_incmmodes[FUNCTION_PARAMETER_STRMAXLEN]  = "";
static char     p_inscale[FUNCTION_PARAMETER_STRMAXLEN]    = "none";
static char     p_inwfsflux[FUNCTION_PARAMETER_STRMAXLEN]  = "none";
static char     p_kernel[FUNCTION_PARAMETER_STRMAXLEN]     = "";
static char     p_inpup[FUNCTION_PARAMETER_STRMAXLEN]      = "";
static char     p_inwfsref[FUNCTION_PARAMETER_STRMAXLEN]   = "";
static char     p_inwfsmask[FUNCTION_PARAMETER_STRMAXLEN]  = "";
static char     p_outcsv[FUNCTION_PARAMETER_STRMAXLEN]     = "";

static float    p_fs_hz           = 1000.0f;
static float    p_latency_fr      = 2.5f;
static float    p_wfsfact         = 1.0f;
static float    p_og_scalar       = 1.0f;
static float    p_rg_floor        = 0.25f;
static int64_t  p_use_recgain_cmp = 0;
static float    p_dm_diam         = 0.9375f;
static float    p_if_coupling     = 0.15f;
static float    p_scale_unit_nm   = 1.0f;
static uint32_t p_pf_mode         = 1u;
static uint32_t p_pf_order        = 24u;
static uint32_t p_pf_blocksize    = 32u;
static int64_t  p_pf_trans        = 1;
static float    p_pf_leak         = 0.0f;
static uint32_t p_pf_leak_start   = 64u;
static float    p_tau_fast        = 1.5f;
static float    p_tau_faint       = 3.0f;
static float    p_snr_mid         = 1.0f;
static float    p_vib_ratio_thr   = 4.5f;
static uint32_t p_vib_mode_max    = 64u;
static float    p_eta_phot        = -1.0f;
static float    p_flux_ph         = 0.0f;
static float    p_ron_e           = 0.0f;
static float    p_n_det_lit       = 1.0f;
static uint32_t p_n_threads       = 0u;
static int64_t  p_reset_stats     = 0;

/* Live FPS output scalars */
static uint64_t o_n_updates     = 0;
static uint32_t o_n_modes       = 0;
static float    o_tot_sky_nm    = 0.0f;
static float    o_phot_nm       = 0.0f;
static float    o_ron_nm        = 0.0f;
static float    o_lag_pred_nm   = 0.0f;
static float    o_dc_leak_nm    = 0.0f;
static float    o_vib_nm        = 0.0f;
static float    o_probe_nm      = 0.0f;
static float    o_overshoot_nm  = 0.0f;
static float    o_noise_xeof_nm = 0.0f;
static float    o_nopf_tot_nm   = 0.0f;
static float    o_nopf_lag_nm   = 0.0f;
static float    o_wfs_obs_nm    = 0.0f;
static float    o_wfs_mod_nm    = 0.0f;
static float    o_closure_ratio = 1.0f;
static float    o_emp_vs_fisher = 0.0f;
static float    o_wfs_rho_d     = 0.0f;
static float    o_eta_phot      = 1.0f;
static float    o_solve_ms      = 0.0f;

#define FPS_PARAMS_MODALBUDGET(X)                                                                 \
    X(".AOloopindex", &p_loopindex, FPTYPE_UINT64, 1,                                             \
      FPFLAG_DEFAULT_INPUT | FPFLAG_PRIMARY_CLI_INPUT, "AO loop index")                           \
    X(".inol", p_inol, FPTYPE_STREAMNAME, 1,                                                      \
      FPFLAG_DEFAULT_TRIGGER_STREAM | FPFLAG_PRIMARY_CLI_INPUT, "input PSOL double buffer")       \
    X(".inwfs", p_inwfs, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,           \
      "closed-loop WFS double buffer (empty=auto aolN_modevalWFS_buff)")                          \
    X(".inpfres", p_inpfres, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,       \
      "PF delayed residual double buffer (empty=auto aolN_modevalPFres_buff)")                    \
    X(".inprobe", p_inprobe, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,       \
      "optional exogenous probe double buffer (none=disabled)")                                   \
    X(".ingain", p_ingain, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,         \
      "live effective gain stream (empty=auto aolN_mgain)")                                       \
    X(".inmult", p_inmult, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,         \
      "live effective leak mult stream (empty=auto aolN_mmult)")                                  \
    X(".inpfmix", p_inpfmix, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,       \
      "live effective PF mix stream (empty=auto aolN_mPFmix)")                                    \
    X(".inpfstat", p_inpfstat, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,     \
      "live PF status mask stream (empty=auto aolN_outPFstat)")                                   \
    X(".inpfmat", p_inpfmat, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,       \
      "EOF matrix stream (empty=auto aolN_eofPFmat)")                                             \
    X(".inpftrans", p_inpftrans, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,   \
      "translation EOF sparse [3,M,K] stream (empty=auto aolN_eofPFmat_trans)")                   \
    X(".inpflo", p_inpflo, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,         \
      "translation EOF low-order core stream (empty=auto aolN_eofPFmat_lo)")                      \
    X(".inog", p_inog, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,             \
      "optional modalog smoothed optical-gain stream")                                            \
    X(".inmwfs", p_inmwfs, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,         \
      "mWFSfact stream (empty=auto aolN_mWFSfact)")                                               \
    X(".inrecgain", p_inrecgain, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,   \
      "reconstructor modal transfer stream (empty=auto aolN_wfsRecGain)")                         \
    X(".inrecvar", p_inrecvar, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,     \
      "reconstructor Fisher noise variance stream (empty=auto aolN_wfsRecVar)")                   \
    X(".incmmodes", p_incmmodes, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,   \
      "DM control modes cube for nm OPD scaling (empty=auto aolN_CMmodesDM)")                     \
    X(".inscale", p_inscale, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,       \
      "optional 1D [NBmode] explicit nm/unit scale SHM override (none=disabled)")                 \
    X(".inwfsflux", p_inwfsflux, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,   \
      "optional live WFS total flux [e-/fr] SHM scalar (none=disabled)")                          \
    X(".kernel", p_kernel, FPTYPE_FITSFILENAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,       \
      "optional dynpsol H_diag/H_mimo FIR plant kernel FITS")                                     \
    X(".inpup", p_inpup, FPTYPE_FITSFILENAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,         \
      "optional pupil mask FITS for exact 4x4 Gaussian DM stencil nm scaling")                    \
    X(".inwfsref", p_inwfsref, FPTYPE_FITSFILENAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,   \
      "optional WFS reference FITS to auto-compute n_det_lit")                                    \
    X(".inwfsmask", p_inwfsmask, FPTYPE_FITSFILENAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT, \
      "optional WFS pixel mask FITS for n_det_lit")                                               \
    X(".outcsv", p_outcsv, FPTYPE_FILENAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,           \
      "optional live CSV time-trace output file path")                                            \
    X(".fs_hz", &p_fs_hz, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,             \
      "loop frame rate [Hz]")                                                                     \
    X(".latency_fr", &p_latency_fr, FPTYPE_FLOAT32, 0,                                            \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "total loop latency [frames]")   \
    X(".wfsfact", &p_wfsfact, FPTYPE_FLOAT32, 0,                                                  \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "mfilt WFS-to-OL scalar factor") \
    X(".og_scalar", &p_og_scalar, FPTYPE_FLOAT32, 0,                                              \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "fallback scalar optical gain")  \
    X(".rg_floor", &p_rg_floor, FPTYPE_FLOAT32, 0,                                                \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "wfsRecGain denominator floor")  \
    X(".use_recgain_comp", &p_use_recgain_cmp, FPTYPE_ONOFF, 0,                                   \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "ON if mfilt integrator already divides by wfsRecGain")                                     \
    X(".dm_diam", &p_dm_diam, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,         \
      "DM active diameter in pupil units (for Gaussian stencil scaling)")                         \
    X(".if_coupling", &p_if_coupling, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT, \
      "DM Gaussian IF coupling (for stencil scaling)")                                            \
    X(".scale_unit_nm", &p_scale_unit_nm, FPTYPE_FLOAT32, 0,                                      \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT, "fallback nm OPD per mode unit (when no CMmodes)") \
    X(".pf_mode", &p_pf_mode, FPTYPE_UINT32, 0,                                                   \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "PF law (1=parallel residual-integrator, 0=legacy convex)")                                 \
    X(".pf_order", &p_pf_order, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,        \
      "EOF lookback order P")                                                                     \
    X(".pf_blocksize", &p_pf_blocksize, FPTYPE_UINT32, 0,                                         \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT, "EOF block size B (when pf_trans=OFF)")            \
    X(".pf_trans", &p_pf_trans, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,         \
      "ON for translation [Self,Dx,Dy] EOF layout")                                               \
    X(".pf_leak", &p_pf_leak, FPTYPE_FLOAT32, 0,                                                  \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "PF leak factor matching mfilt") \
    X(".pf_leak_start", &p_pf_leak_start, FPTYPE_UINT32, 0,                                       \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "first mode receiving pf_leak")  \
    X(".tau_fast", &p_tau_fast, FPTYPE_FLOAT32, 0,                                                \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "high-SNR EWMA memory [s]")      \
    X(".tau_faint", &p_tau_faint, FPTYPE_FLOAT32, 0,                                              \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "low-SNR EWMA memory [s]")       \
    X(".snr_mid", &p_snr_mid, FPTYPE_FLOAT32, 0,                                                  \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "SNR midpoint for memory blend") \
    X(".vib_ratio_thr", &p_vib_ratio_thr, FPTYPE_FLOAT32, 0,                                      \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "narrowband vibration peak ratio threshold")                                                \
    X(".vib_mode_max", &p_vib_mode_max, FPTYPE_UINT32, 0,                                         \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "max mode index scanned for vibrations (0=all)")                                            \
    X(".eta_phot", &p_eta_phot, FPTYPE_FLOAT32, 0,                                                \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "direct photon noise frac [0..1] (<=0: auto from flux/ron/n_det_lit)")                      \
    X(".flux_ph", &p_flux_ph, FPTYPE_FLOAT32, 0,                                                  \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "WFS total flux [e-/frame] for photon/RON split")                                           \
    X(".ron_e", &p_ron_e, FPTYPE_FLOAT32, 0,                                                      \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "WFS detector readout noise [e- RMS]")                                                      \
    X(".n_det_lit", &p_n_det_lit, FPTYPE_FLOAT32, 0,                                              \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "effective lit detector pixels (auto-overridden by inwfsref)")                              \
    X(".n_threads", &p_n_threads, FPTYPE_UINT32, 0,                                               \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "OpenMP threads (0=auto, capped at 4)")                                                     \
    X(".reset_stats", &p_reset_stats, FPTYPE_ONOFF, 0,                                            \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "one-shot reset PSD statistics") \
    X(".out.n_updates", &o_n_updates, FPTYPE_UINT64, 0, FPFLAG_DEFAULT_OUTPUT,                    \
      "buffer updates processed")                                                                 \
    X(".out.n_modes", &o_n_modes, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                        \
      "number of modes analyzed")                                                                 \
    X(".out.tot_sky_nm", &o_tot_sky_nm, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                 \
      "total estimated on-sky in-basis RMS [nm OPD]")                                             \
    X(".out.phot_nm", &o_phot_nm, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                       \
      "photon noise contribution RMS [nm OPD]")                                                   \
    X(".out.ron_nm", &o_ron_nm, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                         \
      "readout noise contribution RMS [nm OPD]")                                                  \
    X(".out.lag_pred_nm", &o_lag_pred_nm, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,               \
      "temporal lag / prediction error RMS [nm OPD]")                                             \
    X(".out.dc_leak_nm", &o_dc_leak_nm, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                 \
      "DC / integrator leak residual RMS [nm OPD]")                                               \
    X(".out.vib_nm", &o_vib_nm, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                         \
      "narrowband vibration excess RMS [nm OPD]")                                                 \
    X(".out.probe_nm", &o_probe_nm, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                     \
      "exogenous probe injection RMS [nm OPD]")                                                   \
    X(".out.overshoot_nm", &o_overshoot_nm, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,             \
      "servo waterbed overshoot diagnostic RMS [nm OPD]")                                         \
    X(".out.noise_xeof_nm", &o_noise_xeof_nm, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,           \
      "cross-mode EOF injected noise RMS [nm OPD]")                                               \
    X(".out.nopf_tot_nm", &o_nopf_tot_nm, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,               \
      "counterfactual integrator-only total RMS [nm OPD]")                                        \
    X(".out.nopf_lag_nm", &o_nopf_lag_nm, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,               \
      "counterfactual integrator-only lag RMS [nm OPD]")                                          \
    X(".out.wfs_obs_nm", &o_wfs_obs_nm, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                 \
      "observed closed-loop WFS RMS [nm OPD]")                                                    \
    X(".out.wfs_mod_nm", &o_wfs_mod_nm, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                 \
      "transfer-function model WFS RMS [nm OPD]")                                                 \
    X(".out.closure_ratio", &o_closure_ratio, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,           \
      "spectral closure ratio wfs_obs / wfs_mod")                                                 \
    X(".out.emp_vs_fisher", &o_emp_vs_fisher, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,           \
      "median empirical HF noise / Fisher wfsRecVar")                                             \
    X(".out.wfs_rho_d", &o_wfs_rho_d, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                   \
      "median closed-loop WFS lag-d autocorrelation")                                             \
    X(".out.eta_phot", &o_eta_phot, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                     \
      "active photon-noise variance fraction [0..1]")                                             \
    X(".out.solve_ms", &o_solve_ms, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                     \
      "last update wall-clock compute [ms]")

MILK_PARAMS_DEFINE(cacao_modalbudget, FPS_PARAMS_MODALBUDGET);

/* ================================================================
 * 2.  SHM HELPER FUNCTIONS
 * ============================================================= */

static uint32_t mb_slice_frames(const IMAGE *im)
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

static const float *mb_slice_ptr(const IMAGE *im, uint32_t nbmode, uint32_t *out_nslice)
{
    if (im->md[0].naxis == 3 && im->md[0].size[2] == 2 && im->md[0].size[1] > 1)
    {
        uint32_t ns = im->md[0].size[1];
        uint32_t sl = (uint32_t) (im->md[0].cnt1 & 1ULL);
        *out_nslice = ns;
        return &im->array.F[(size_t) sl * ns * nbmode];
    }
    *out_nslice = mb_slice_frames(im);
    return im->array.F;
}

static void mb_resolve_name(char       *dst,
                            size_t      dst_sz,
                            const char *param,
                            uint64_t    loopidx,
                            const char *default_suffix)
{
    if (param != NULL && param[0] != '\0')
    {
        if (strcmp(param, "none") == 0)
        {
            dst[0] = '\0';
        }
        else
        {
            snprintf(dst, dst_sz, "%s", param);
        }
    }
    else if (default_suffix != NULL && default_suffix[0] != '\0')
    {
        snprintf(dst, dst_sz, "aol%lu_%s", (unsigned long) loopidx, default_suffix);
    }
    else
    {
        dst[0] = '\0';
    }
}

static int mb_try_attach_shm(const char *sname, IMGID *out, IMAGE *imgarr, int nimg)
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

static void snapshot_mbudget_cfg(MBUDGET_CFG *cfg, double fs_cur, uint32_t slice_len)
{
    memset(cfg, 0, sizeof(*cfg));
    cfg->fs_hz             = fs_cur;
    cfg->latency_fr        = (p_latency_fr >= 0.5f && p_latency_fr <= 24.0f) ? p_latency_fr : 2.5f;
    cfg->slice_len         = slice_len;
    cfg->nseg_hi           = 256u;
    cfg->decim             = 16u;
    cfg->l_dec             = 128u;
    cfg->pf_mode           = p_pf_mode;
    cfg->pf_order          = (p_pf_order >= 1u && p_pf_order <= MBUDGET_MAX_PF_TAPS) ? p_pf_order : 24u;
    cfg->pf_blocksize      = (p_pf_blocksize >= 1u) ? p_pf_blocksize : 32u;
    cfg->pf_trans          = (p_pf_trans != 0);
    cfg->pf_leak           = (p_pf_leak >= 0.0f) ? p_pf_leak : 0.0f;
    cfg->pf_leak_start     = p_pf_leak_start;
    cfg->tau_fast_s        = (p_tau_fast >= 0.20f) ? (double) p_tau_fast : 1.5;
    cfg->tau_faint_s       = (p_tau_faint >= (float) cfg->tau_fast_s) ? (double) p_tau_faint
                                                                      : cfg->tau_fast_s;
    cfg->snr_mid           = (p_snr_mid > 1.0e-3f) ? (double) p_snr_mid : 1.0;
    cfg->hf_lo_frac        = 0.32f;
    cfg->hf_hi_frac        = 0.46f;
    cfg->vib_ratio_thr     = (p_vib_ratio_thr > 1.5f) ? p_vib_ratio_thr : 4.5f;
    cfg->vib_max_freq_frac = 0.30f;
    cfg->vib_mode_max      = p_vib_mode_max;
    cfg->wfsfact           = (p_wfsfact > 1.0e-4f) ? p_wfsfact : 1.0f;
    cfg->og_scalar         = (p_og_scalar > 0.05f && p_og_scalar < 20.0f) ? p_og_scalar : 1.0f;
    cfg->rg_floor          = (p_rg_floor > 1.0e-3f) ? p_rg_floor : 0.25f;
    cfg->use_recgain_comp  = (p_use_recgain_cmp != 0);
    cfg->eta_phot_override = p_eta_phot;
    cfg->flux_ph           = p_flux_ph;
    cfg->ron_e             = (p_ron_e >= 0.0f) ? p_ron_e : 0.0f;
    cfg->n_det_lit         = (p_n_det_lit >= 1.0f) ? p_n_det_lit : 1.0f;
    if (p_n_threads > 0u)
    {
        cfg->n_threads = (int) p_n_threads;
    }
    else
    {
#ifdef _OPENMP
        int nt         = omp_get_max_threads();
        cfg->n_threads = (nt > 4) ? 4 : ((nt < 1) ? 1 : nt);
#else
        cfg->n_threads = 1;
#endif
    }
}

/* ================================================================
 * 3.  MAIN COMPUTE UNIT
 * ============================================================= */

static MILK_HOT errno_t modalbudget_compute(const MILK_RUNNABLE *self)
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
    uint32_t slice_len = mb_slice_frames(imgol.im);
    if (NBmode == 0u || slice_len < 16u)
    {
        return RETURN_FAILURE;
    }

    /* Resolve default loop-prefixed stream names when FPS params are empty */
    char s_wfs[128], s_pfres[128], s_probe[128], s_gain[128], s_mult[128], s_pfmix[128];
    char s_pfstat[128], s_pfmat[128], s_pftrans[128], s_pflo[128], s_og[128], s_mwfs[128];
    char s_rg[128], s_rv[128], s_cm[128], s_scale[128], s_flux[128];

    mb_resolve_name(s_wfs, sizeof(s_wfs), p_inwfs, p_loopindex, "modevalWFS_buff");
    mb_resolve_name(s_pfres, sizeof(s_pfres), p_inpfres, p_loopindex, "modevalPFres_buff");
    mb_resolve_name(s_probe, sizeof(s_probe), p_inprobe, p_loopindex, NULL);
    mb_resolve_name(s_gain, sizeof(s_gain), p_ingain, p_loopindex, "mgain");
    mb_resolve_name(s_mult, sizeof(s_mult), p_inmult, p_loopindex, "mmult");
    mb_resolve_name(s_pfmix, sizeof(s_pfmix), p_inpfmix, p_loopindex, "mPFmix");
    mb_resolve_name(s_pfstat, sizeof(s_pfstat), p_inpfstat, p_loopindex, "outPFstat");
    mb_resolve_name(s_pfmat, sizeof(s_pfmat), p_inpfmat, p_loopindex, "eofPFmat");
    mb_resolve_name(s_pftrans, sizeof(s_pftrans), p_inpftrans, p_loopindex, "eofPFmat_trans");
    mb_resolve_name(s_pflo, sizeof(s_pflo), p_inpflo, p_loopindex, "eofPFmat_lo");
    mb_resolve_name(s_og, sizeof(s_og), p_inog, p_loopindex, NULL);
    mb_resolve_name(s_mwfs, sizeof(s_mwfs), p_inmwfs, p_loopindex, "mWFSfact");
    mb_resolve_name(s_rg, sizeof(s_rg), p_inrecgain, p_loopindex, "wfsRecGain");
    mb_resolve_name(s_rv, sizeof(s_rv), p_inrecvar, p_loopindex, "wfsRecVar");
    mb_resolve_name(s_cm, sizeof(s_cm), p_incmmodes, p_loopindex, "CMmodesDM");
    mb_resolve_name(s_scale, sizeof(s_scale), p_inscale, p_loopindex, NULL);
    mb_resolve_name(s_flux, sizeof(s_flux), p_inwfsflux, p_loopindex, NULL);

    /* Optional companion SHM handles (all lazy-attachable) */
    int   has_wfs = 0, has_pfres = 0, has_probe = 0, has_gain = 0, has_mult = 0, has_pfmix = 0;
    int   has_pfstat = 0, has_pfmat = 0, has_pftrans = 0, has_pflo = 0, has_og = 0, has_mwfs = 0;
    int   has_rg = 0, has_rv = 0, has_cm = 0, has_scale = 0, has_flux = 0;
    IMGID imgwfs = { .ID = -1 }, imgpfres = { .ID = -1 }, imgprobe = { .ID = -1 };
    IMGID imggain = { .ID = -1 }, imgmult = { .ID = -1 }, imgpfmix = { .ID = -1 };
    IMGID imgpfstat = { .ID = -1 }, imgpfmat = { .ID = -1 }, imgpftrans = { .ID = -1 };
    IMGID imgpflo = { .ID = -1 }, imgog = { .ID = -1 }, imgmwfs = { .ID = -1 };
    IMGID imgrg = { .ID = -1 }, imgrv = { .ID = -1 }, imgcm = { .ID = -1 };
    IMGID imgscale = { .ID = -1 }, imgflux = { .ID = -1 };

    /* Optional dynpsol FIR kernel */
    MBUDGET_KERN kern;
    memset(&kern, 0, sizeof(kern));
    if (p_kernel[0] != '\0' && strcmp(p_kernel, "none") != 0)
    {
        if (mbudget_load_kernel_fits(&kern, NBmode, p_kernel) != 0)
        {
            fprintf(stderr, "modalbudget: failed loading kernel '%s', using 2-tap delay\n",
                    p_kernel);
            mbudget_kern_free(&kern);
        }
    }

    /* Optional static pupil FITS for exact DM stencil scaling */
    float   *pup_arr = NULL;
    uint32_t pup_nwf = 0u;
    if (p_inpup[0] != '\0' && strcmp(p_inpup, "none") != 0)
    {
        int  pna = 0;
        long pax[4];
        pup_arr = mbudget_load_fits_f32(p_inpup, &pna, pax);
        if (pup_arr && pna >= 2 && pax[0] == pax[1] && pax[0] >= 16)
        {
            pup_nwf = (uint32_t) pax[0];
        }
        else
        {
            free(pup_arr);
            pup_arr = NULL;
        }
    }

    /* Optional wfsref + wfsmask FITS -> auto-compute exact participation ratio n_det_lit */
    float auto_n_det_lit = -1.0f;
    if (p_inwfsref[0] != '\0' && strcmp(p_inwfsref, "none") != 0)
    {
        int  rna = 0;
        long rax[4];
        float *wref = mbudget_load_fits_f32(p_inwfsref, &rna, rax);
        if (wref && rna >= 2)
        {
            size_t npix = (size_t) rax[0] * (size_t) rax[1];
            float *wmsk = NULL;
            if (p_inwfsmask[0] != '\0' && strcmp(p_inwfsmask, "none") != 0)
            {
                int  mna = 0;
                long max_[4];
                float *tmp = mbudget_load_fits_f32(p_inwfsmask, &mna, max_);
                if (tmp && mna >= 2 && (size_t) max_[0] * (size_t) max_[1] == npix)
                {
                    wmsk = tmp;
                }
                else
                {
                    free(tmp);
                }
            }
            auto_n_det_lit = mbudget_compute_n_det_lit(wref, wmsk, npix);
            free(wmsk);
        }
        free(wref);
    }

    /* Connect/create output 2D SHM table aol<N>_modal_varbudget [size0=NBmode, size1=14] */
    char out_sname[STRINGMAXLEN_STREAMNAME];
    WRITE_IMAGENAME(out_sname, "aol%lu_modal_varbudget", p_loopindex);
    IMGID img_out = stream_connect_create_2Df32(out_sname, NBmode, MB_N_COLS);
    if (img_out.ID == -1 || img_out.im == NULL)
    {
        free(pup_arr);
        mbudget_kern_free(&kern);
        return RETURN_FAILURE;
    }

    /* Initialize streaming math state + zero-malloc hot-path scratch buffers */
    double      fs_cur = (p_fs_hz > 10.0f) ? (double) p_fs_hz : 1000.0;
    MBUDGET_CFG cfg0;
    snapshot_mbudget_cfg(&cfg0, fs_cur, slice_len);

    MBUDGET_STATE st;
    if (mbudget_state_init(&st, NBmode, &cfg0) != 0)
    {
        free(pup_arr);
        mbudget_kern_free(&kern);
        return RETURN_FAILURE;
    }
    mbudget_geom_update_plant(&st.geom, &kern, cfg0.latency_fr);

    float unit_sc = (p_scale_unit_nm > 1.0e-6f) ? p_scale_unit_nm : 1.0f;
    for (uint32_t m = 0u; m < NBmode; m++)
    {
        st.scale_nm[m] = unit_sc;
        st.scale2[m]   = unit_sc * unit_sc;
    }

    const size_t sl_elems = (size_t) slice_len * NBmode;
    float *tmp_ol        = (float *) mbudget_alloc_aligned(sizeof(float) * sl_elems);
    float *tmp_wfs       = (float *) mbudget_alloc_aligned(sizeof(float) * sl_elems);
    float *tmp_pfres     = (float *) mbudget_alloc_aligned(sizeof(float) * sl_elems);
    float *tmp_probe     = (float *) mbudget_alloc_aligned(sizeof(float) * sl_elems);
    float *wfs_scale_buf = (float *) mbudget_alloc_aligned(sizeof(float) * NBmode);
    float *og_buf        = (float *) mbudget_alloc_aligned(sizeof(float) * NBmode);
    float *rv_ol_buf     = (float *) mbudget_alloc_aligned(sizeof(float) * NBmode);
    float *g_buf         = (float *) mbudget_alloc_aligned(sizeof(float) * NBmode);
    float *a_buf         = (float *) mbudget_alloc_aligned(sizeof(float) * NBmode);
    float *u_buf         = (float *) mbudget_alloc_aligned(sizeof(float) * NBmode);
    float *pfstat_buf    = (float *) mbudget_alloc_aligned(sizeof(float) * NBmode);
    if (!tmp_ol || !tmp_wfs || !tmp_pfres || !tmp_probe || !wfs_scale_buf || !og_buf ||
        !rv_ol_buf || !g_buf || !a_buf || !u_buf || !pfstat_buf)
    {
        mbudget_free_aligned(tmp_ol);
        mbudget_free_aligned(tmp_wfs);
        mbudget_free_aligned(tmp_pfres);
        mbudget_free_aligned(tmp_probe);
        mbudget_free_aligned(wfs_scale_buf);
        mbudget_free_aligned(og_buf);
        mbudget_free_aligned(rv_ol_buf);
        mbudget_free_aligned(g_buf);
        mbudget_free_aligned(a_buf);
        mbudget_free_aligned(u_buf);
        mbudget_free_aligned(pfstat_buf);
        mbudget_state_free(&st);
        free(pup_arr);
        mbudget_kern_free(&kern);
        return RETURN_FAILURE;
    }

    /* Optional live CSV output file */
    FILE *csv_fp      = NULL;
    int   csv_hdr_out = 0;
    if (p_outcsv[0] != '\0' && strcmp(p_outcsv, "none") != 0)
    {
        csv_fp = fopen(p_outcsv, "w");
        if (!csv_fp)
        {
            fprintf(stderr, "modalbudget: warning - could not open outcsv '%s'\n", p_outcsv);
        }
    }

    int      scale_from_cm  = 0;
    uint64_t prev_cm_cnt0   = UINT64_MAX;
    int      eof_loaded     = 0;
    uint64_t prev_pfm_cnt0  = UINT64_MAX;
    uint64_t prev_pft_cnt0  = UINT64_MAX;
    uint64_t prev_pflo_cnt0 = UINT64_MAX;

    MILK_PROCINFO_INIT(self)

    o_n_updates     = 0;
    o_n_modes       = NBmode;
    o_tot_sky_nm    = 0.0f;
    o_phot_nm       = 0.0f;
    o_ron_nm        = 0.0f;
    o_lag_pred_nm   = 0.0f;
    o_dc_leak_nm    = 0.0f;
    o_vib_nm        = 0.0f;
    o_probe_nm      = 0.0f;
    o_overshoot_nm  = 0.0f;
    o_noise_xeof_nm = 0.0f;
    o_nopf_tot_nm   = 0.0f;
    o_nopf_lag_nm   = 0.0f;
    o_wfs_obs_nm    = 0.0f;
    o_wfs_mod_nm    = 0.0f;
    o_closure_ratio = 1.0f;
    o_emp_vs_fisher = 0.0f;
    o_wfs_rho_d     = 0.0f;
    o_eta_phot      = 1.0f;
    o_solve_ms      = 0.0f;
    if (dcfpsptr != NULL)
    {
        fpsresync_modvar_to_fps(dcfpsptr, dcfpsbindings, dcfpsnbindings);
    }

    MILK_PROCINFO_LOOPSTART(self)
    {
        struct timespec ts0, ts1;
        clock_gettime(CLOCK_MONOTONIC, &ts0);

        /* 1) Lazy-attach companion SHM streams */
        if (!has_wfs && mb_try_attach_shm(s_wfs, &imgwfs, dcimg, dcnimg) && imgwfs.im &&
            imgwfs.md[0].size[0] == NBmode && mb_slice_frames(imgwfs.im) >= 16u)
        {
            has_wfs = 1;
        }
        if (!has_pfres && mb_try_attach_shm(s_pfres, &imgpfres, dcimg, dcnimg) && imgpfres.im &&
            imgpfres.md[0].size[0] == NBmode && mb_slice_frames(imgpfres.im) >= 16u)
        {
            has_pfres = 1;
        }
        if (!has_probe && mb_try_attach_shm(s_probe, &imgprobe, dcimg, dcnimg) && imgprobe.im &&
            imgprobe.md[0].size[0] == NBmode && mb_slice_frames(imgprobe.im) >= 16u)
        {
            has_probe = 1;
        }
        if (!has_gain && mb_try_attach_shm(s_gain, &imggain, dcimg, dcnimg) && imggain.im &&
            imggain.md[0].size[0] >= NBmode)
        {
            has_gain = 1;
        }
        if (!has_mult && mb_try_attach_shm(s_mult, &imgmult, dcimg, dcnimg) && imgmult.im &&
            imgmult.md[0].size[0] >= NBmode)
        {
            has_mult = 1;
        }
        if (!has_pfmix && mb_try_attach_shm(s_pfmix, &imgpfmix, dcimg, dcnimg) && imgpfmix.im &&
            imgpfmix.md[0].size[0] >= NBmode)
        {
            has_pfmix = 1;
        }
        if (!has_pfstat && mb_try_attach_shm(s_pfstat, &imgpfstat, dcimg, dcnimg) &&
            imgpfstat.im && imgpfstat.md[0].size[0] >= NBmode)
        {
            has_pfstat = 1;
        }
        if (!has_pfmat && mb_try_attach_shm(s_pfmat, &imgpfmat, dcimg, dcnimg) && imgpfmat.im &&
            imgpfmat.md[0].naxis >= 2 && imgpfmat.md[0].size[1] >= NBmode)
        {
            has_pfmat = 1;
        }
        if (!has_pftrans && mb_try_attach_shm(s_pftrans, &imgpftrans, dcimg, dcnimg) &&
            imgpftrans.im && imgpftrans.md[0].naxis == 3 && imgpftrans.md[0].size[1] >= NBmode &&
            imgpftrans.md[0].size[2] == 3u)
        {
            has_pftrans = 1;
        }
        if (!has_pflo && mb_try_attach_shm(s_pflo, &imgpflo, dcimg, dcnimg) && imgpflo.im &&
            imgpflo.md[0].naxis == 2 && imgpflo.md[0].size[1] >= 2u)
        {
            has_pflo = 1;
        }
        if (!has_og && mb_try_attach_shm(s_og, &imgog, dcimg, dcnimg) && imgog.im &&
            imgog.md[0].size[0] >= NBmode)
        {
            has_og = 1;
        }
        if (!has_mwfs && mb_try_attach_shm(s_mwfs, &imgmwfs, dcimg, dcnimg) && imgmwfs.im &&
            imgmwfs.md[0].size[0] >= NBmode)
        {
            has_mwfs = 1;
        }
        if (!has_rg && mb_try_attach_shm(s_rg, &imgrg, dcimg, dcnimg) && imgrg.im &&
            imgrg.md[0].size[0] >= NBmode)
        {
            has_rg = 1;
        }
        if (!has_rv && mb_try_attach_shm(s_rv, &imgrv, dcimg, dcnimg) && imgrv.im &&
            imgrv.md[0].size[0] >= NBmode)
        {
            has_rv = 1;
        }
        if (!has_scale && mb_try_attach_shm(s_scale, &imgscale, dcimg, dcnimg) && imgscale.im &&
            imgscale.md[0].size[0] >= NBmode)
        {
            has_scale = 1;
        }
        if (!has_cm && !has_scale && mb_try_attach_shm(s_cm, &imgcm, dcimg, dcnimg) && imgcm.im &&
            imgcm.md[0].naxis == 3 && imgcm.md[0].size[2] >= NBmode)
        {
            has_cm = 1;
        }
        if (!has_flux && mb_try_attach_shm(s_flux, &imgflux, dcimg, dcnimg) && imgflux.im &&
            imgflux.md[0].nelement >= 1u)
        {
            has_flux = 1;
        }

        /* 2) Update physical mode scale_nm if explicit scale or CMmodesDM updated */
        if (has_scale)
        {
            for (uint32_t m = 0u; m < NBmode; m++)
            {
                float s        = imgscale.im->array.F[m];
                st.scale_nm[m] = (isfinite(s) && s > 1.0e-6f) ? s : unit_sc;
                st.scale2[m]   = st.scale_nm[m] * st.scale_nm[m];
            }
        }
        else if (has_cm && (!scale_from_cm || imgcm.md[0].cnt0 != prev_cm_cnt0))
        {
            mbudget_compute_dm_scale_nm(imgcm.im->array.F, NBmode, imgcm.md[0].size[0],
                                        imgcm.md[0].size[1], pup_arr, pup_nwf, p_dm_diam,
                                        p_if_coupling, st.scale_nm);
            for (uint32_t m = 0u; m < NBmode; m++)
            {
                st.scale2[m] = st.scale_nm[m] * st.scale_nm[m];
            }
            scale_from_cm = 1;
            prev_cm_cnt0  = imgcm.md[0].cnt0;
        }

        /* 3) Snapshot runtime FPS config & update plant response if latency changed */
        MBUDGET_CFG cfg;
        snapshot_mbudget_cfg(&cfg, fs_cur, slice_len);
        if (auto_n_det_lit > 1.0f && p_n_det_lit <= 1.01f)
        {
            cfg.n_det_lit = auto_n_det_lit;
        }
        if (fabsf(cfg.latency_fr - st.geom.cached_lat_fr) > 1.0e-4f)
        {
            mbudget_geom_update_plant(&st.geom, &kern, cfg.latency_fr);
        }

        if (p_reset_stats != 0)
        {
            mbudget_state_reset(&st);
            p_reset_stats = 0;
        }

        /* 4) Refresh EOF frequency-domain cache ONLY when eofPFmat/trans/lo updated */
        if (has_pfmat)
        {
            uint64_t c_m = imgpfmat.md[0].cnt0;
            uint64_t c_t = has_pftrans ? imgpftrans.md[0].cnt0 : 0u;
            uint64_t c_l = has_pflo ? imgpflo.md[0].cnt0 : 0u;
            if (!eof_loaded || c_m != prev_pfm_cnt0 || c_t != prev_pft_cnt0 ||
                c_l != prev_pflo_cnt0)
            {
                uint32_t tk = has_pftrans ? imgpftrans.md[0].size[0] : 0u;
                uint32_t nl = 0u;
                if (has_pflo && imgpflo.md[0].size[0] == imgpflo.md[0].size[1] * cfg.pf_order)
                {
                    nl = imgpflo.md[0].size[1];
                }
                mbudget_eof_update(&st.eof, &st.geom, imgpfmat.im->array.F,
                                   imgpfmat.md[0].size[0], cfg.pf_trans, cfg.pf_order,
                                   cfg.pf_blocksize, has_pftrans ? imgpftrans.im->array.F : NULL,
                                   tk, (nl >= 2u) ? imgpflo.im->array.F : NULL, nl);
                eof_loaded     = 1;
                prev_pfm_cnt0  = c_m;
                prev_pft_cnt0  = c_t;
                prev_pflo_cnt0 = c_l;
            }
        }

        /* 5) Copy newly completed double-buffer slices (matching OL slot ID for PFres/probe) */
        uint64_t     ol_slice_id = imgol.md[0].cnt1;
        uint32_t     ns_ol       = slice_len;
        const float *src_ol      = mb_slice_ptr(imgol.im, NBmode, &ns_ol);
        if (ns_ol > slice_len) ns_ol = slice_len;
        memcpy(tmp_ol, src_ol, sizeof(float) * (size_t) ns_ol * NBmode);

        if (has_wfs)
        {
            const float *src_wfs = NULL;
            uint32_t     ns_wfs  = 0u;
            if (imgol.md[0].naxis == 3 && imgol.md[0].size[2] == 2 && imgwfs.md[0].naxis == 3 &&
                imgwfs.md[0].size[2] == 2 && imgwfs.md[0].size[1] == ns_ol)
            {
                src_wfs = &imgwfs.im->array.F[(size_t) (ol_slice_id & 1ULL) * ns_ol * NBmode];
                ns_wfs  = ns_ol;
            }
            else
            {
                src_wfs = mb_slice_ptr(imgwfs.im, NBmode, &ns_wfs);
            }
            if (src_wfs && ns_wfs == ns_ol)
            {
                memcpy(tmp_wfs, src_wfs, sizeof(float) * (size_t) ns_ol * NBmode);
            }
            else
            {
                memcpy(tmp_wfs, tmp_ol, sizeof(float) * (size_t) ns_ol * NBmode);
            }
        }
        else
        {
            memcpy(tmp_wfs, tmp_ol, sizeof(float) * (size_t) ns_ol * NBmode);
        }

        int slice_has_pfres = 0;
        if (has_pfres && imgpfres.md[0].cnt0 > 0u)
        {
            const float *src_pf = NULL;
            uint32_t     ns_pf  = 0u;
            if (imgol.md[0].naxis == 3 && imgol.md[0].size[2] == 2 && imgpfres.md[0].naxis == 3 &&
                imgpfres.md[0].size[2] == 2 && imgpfres.md[0].size[1] == ns_ol)
            {
                src_pf = &imgpfres.im->array.F[(size_t) (ol_slice_id & 1ULL) * ns_ol * NBmode];
                ns_pf  = ns_ol;
            }
            else
            {
                src_pf = mb_slice_ptr(imgpfres.im, NBmode, &ns_pf);
            }
            if (src_pf && ns_pf == ns_ol)
            {
                memcpy(tmp_pfres, src_pf, sizeof(float) * (size_t) ns_ol * NBmode);
                slice_has_pfres = 1;
            }
        }

        int slice_has_probe = 0;
        if (has_probe && imgprobe.md[0].cnt0 > 0u)
        {
            const float *src_pr = NULL;
            uint32_t     ns_pr  = 0u;
            if (imgol.md[0].naxis == 3 && imgol.md[0].size[2] == 2 && imgprobe.md[0].naxis == 3 &&
                imgprobe.md[0].size[2] == 2 && imgprobe.md[0].size[1] == ns_ol)
            {
                src_pr = &imgprobe.im->array.F[(size_t) (ol_slice_id & 1ULL) * ns_ol * NBmode];
                ns_pr  = ns_ol;
            }
            else
            {
                src_pr = mb_slice_ptr(imgprobe.im, NBmode, &ns_pr);
            }
            if (src_pr && ns_pr == ns_ol)
            {
                memcpy(tmp_probe, src_pr, sizeof(float) * (size_t) ns_ol * NBmode);
                slice_has_probe = 1;
            }
        }

        /* 6) Build live per-mode calibration & controller vectors (zero mallocs, NaN-safe) */
        const float *mw_p  = has_mwfs ? imgmwfs.im->array.F : NULL;
        const float *rg_p  = has_rg ? imgrg.im->array.F : NULL;
        const float *rv_p  = has_rv ? imgrv.im->array.F : NULL;
        const float *og_p  = (has_og && imgog.md[0].cnt0 > 0u) ? imgog.im->array.F : NULL;
        const float *g_p   = has_gain ? imggain.im->array.F : NULL;
        const float *a_p   = has_mult ? imgmult.im->array.F : NULL;
        const float *u_p   = has_pfmix ? imgpfmix.im->array.F : NULL;
        const float *pst_p = (has_pfstat && imgpfstat.md[0].cnt0 > 0u) ? imgpfstat.im->array.F : NULL;

        int any_pf_live = 0;
        for (uint32_t m = 0u; m < NBmode; m++)
        {
            float mwm = (mw_p && isfinite(mw_p[m]) && mw_p[m] > 1.0e-4f) ? mw_p[m] : 1.0f;
            float rgm = 1.0f;
            if (rg_p && isfinite(rg_p[m]))
            {
                rgm = (rg_p[m] > cfg.rg_floor) ? rg_p[m] : cfg.rg_floor;
            }
            float wsc        = cfg.wfsfact * mwm / rgm;
            wfs_scale_buf[m] = wsc;

            if (og_p && isfinite(og_p[m]) && og_p[m] > 0.05f && og_p[m] < 20.0f)
            {
                og_buf[m] = og_p[m];
            }
            else if (mw_p != NULL)
            {
                float mwc = (mwm < 0.2f) ? 0.2f : ((mwm > 5.0f) ? 5.0f : mwm);
                og_buf[m] = 1.0f / mwc;
            }
            else
            {
                og_buf[m] = cfg.og_scalar;
            }
            if (!cfg.use_recgain_comp && rg_p != NULL)
            {
                /* Note: mfilt OL/WFS already scale by 1/recgain when calibrated; og_buf matches
                 * physical optical gain ratio */
            }

            if (rv_p != NULL)
            {
                float rv     = (isfinite(rv_p[m]) && rv_p[m] > 0.0f) ? rv_p[m] : 0.0f;
                rv_ol_buf[m] = rv * wsc * wsc;
            }

            float gm      = (g_p && isfinite(g_p[m]) && g_p[m] >= 0.0f) ? g_p[m] : 0.20f;
            float am      = (a_p && isfinite(a_p[m]) && a_p[m] >= 0.0f) ? a_p[m] : 0.99f;
            float um      = (u_p && isfinite(u_p[m]) && u_p[m] >= 0.0f) ? u_p[m] : 0.0f;
            float pst     = (pst_p && isfinite(pst_p[m])) ? pst_p[m] : 1.0f;
            g_buf[m]      = gm;
            a_buf[m]      = am;
            u_buf[m]      = um;
            pfstat_buf[m] = pst;
            if (slice_has_pfres && um * pst > 1.0e-5f) any_pf_live = 1;
        }

        /* 7) Photon vs RON noise fraction eta_phot */
        float eta_p = 1.0f;
        if (cfg.eta_phot_override >= 0.0f)
        {
            eta_p = (cfg.eta_phot_override > 1.0f) ? 1.0f : cfg.eta_phot_override;
        }
        else
        {
            float flux = cfg.flux_ph;
            if (has_flux && imgflux.md[0].cnt0 > 0u)
            {
                float fsh = imgflux.im->array.F[0];
                if (isfinite(fsh) && fsh > 0.0f) flux = fsh;
            }
            if (flux > 0.0f && cfg.ron_e > 0.0f)
            {
                double ibar = (double) flux / ((cfg.n_det_lit > 1.0f) ? (double) cfg.n_det_lit : 1.0);
                eta_p       = (float) (ibar / (ibar + (double) cfg.ron_e * (double) cfg.ron_e + 1.0e-9));
            }
        }

        /* 8) Core streaming PSD + variance breakdown evaluation */
        mbudget_ingest_and_update_psd(&st, &cfg, tmp_ol, tmp_wfs, has_wfs ? wfs_scale_buf : NULL,
                                      slice_has_pfres ? tmp_pfres : NULL,
                                      slice_has_probe ? tmp_probe : NULL, ns_ol);

        MBUDGET_SUMMARY sum;
        mbudget_eval_step(&st, &cfg, g_buf, a_buf, u_buf, pfstat_buf, og_buf,
                          has_rv ? rv_ol_buf : NULL, any_pf_live, slice_has_probe, eta_p, &sum);

        clock_gettime(CLOCK_MONOTONIC, &ts1);
        double solve_ms = ((double) (ts1.tv_sec - ts0.tv_sec) * 1.0e3) +
                          ((double) (ts1.tv_nsec - ts0.tv_nsec) * 1.0e-6);
        sum.solve_ms = solve_ms;

        /* 9) Publish 2D SHM table aol<N>_modal_varbudget [NBmode x 14] */
        img_out.md[0].write = 1;
        memcpy(img_out.im->array.F, st.out_cols, sizeof(float) * (size_t) MB_N_COLS * NBmode);
        processinfo_update_output_stream(processinfo, img_out.im, NULL);

        /* 10) Append live CSV row if enabled */
        if (csv_fp != NULL)
        {
            if (!csv_hdr_out)
            {
                mbudget_csv_write_header(csv_fp, sum.n_bands, sum.band_edges);
                csv_hdr_out = 1;
            }
            mbudget_csv_write_row(csv_fp, &sum);
            fflush(csv_fp);
        }

        /* 11) Update FPS dashboard scalars */
        o_n_updates     = sum.n_updates;
        o_tot_sky_nm    = (float) sum.rms_tot[MB_COL_TOT_SKY];
        o_phot_nm       = (float) sum.rms_tot[MB_COL_PHOT];
        o_ron_nm        = (float) sum.rms_tot[MB_COL_RON];
        o_lag_pred_nm   = (float) sum.rms_tot[MB_COL_LAG_PRED];
        o_dc_leak_nm    = (float) sum.rms_tot[MB_COL_DC_LEAK];
        o_vib_nm        = (float) sum.rms_tot[MB_COL_VIB];
        o_probe_nm      = (float) sum.rms_tot[MB_COL_PROBE];
        o_overshoot_nm  = (float) sum.rms_tot[MB_COL_OVERSHOOT];
        o_noise_xeof_nm = (float) sum.rms_tot[MB_COL_NOISE_XEOF];
        o_nopf_tot_nm   = (float) sum.nopf_tot_rms;
        o_nopf_lag_nm   = (float) sum.rms_tot[MB_COL_NOPF_LAG];
        o_wfs_obs_nm    = (float) sum.rms_tot[MB_COL_WFS_OBS];
        o_wfs_mod_nm    = (float) sum.rms_tot[MB_COL_WFS_MOD];
        o_closure_ratio = (float) sum.closure_ratio;
        o_emp_vs_fisher = (float) sum.emp_vs_fisher;
        o_wfs_rho_d     = (float) sum.wfs_rho_d_med;
        o_eta_phot      = (float) sum.eta_phot;
        o_solve_ms      = (float) solve_ms;

        if (dcfpsptr != NULL)
        {
            fpsresync_modvar_to_fps(dcfpsptr, dcfpsbindings, dcfpsnbindings);
        }
        if (processinfo != NULL)
        {
            processinfo_WriteMessage_fmt(
                processinfo,
                "Tot=%.1fnm [Ph=%.1f RON=%.1f Lag=%.1f DC=%.1f Vib=%.1f] Clos=%.3f %.2fms",
                o_tot_sky_nm, o_phot_nm, o_ron_nm, o_lag_pred_nm, o_dc_leak_nm, o_vib_nm,
                o_closure_ratio, o_solve_ms);
        }
    }
    MILK_PROCINFO_END(self)

    if (csv_fp != NULL)
    {
        fflush(csv_fp);
        fclose(csv_fp);
    }
    mbudget_free_aligned(tmp_ol);
    mbudget_free_aligned(tmp_wfs);
    mbudget_free_aligned(tmp_pfres);
    mbudget_free_aligned(tmp_probe);
    mbudget_free_aligned(wfs_scale_buf);
    mbudget_free_aligned(og_buf);
    mbudget_free_aligned(rv_ol_buf);
    mbudget_free_aligned(g_buf);
    mbudget_free_aligned(a_buf);
    mbudget_free_aligned(u_buf);
    mbudget_free_aligned(pfstat_buf);
    mbudget_state_free(&st);
    free(pup_arr);
    mbudget_kern_free(&kern);
    return RETURN_SUCCESS;
}

const MILK_RUNNABLE runnable_AOloopControl_modalbudget = {
    .kind    = MILK_RUNNABLE_FPS,
    .app     = { .fps_name    = "modalbudget",
                 .cmdkey      = "modalbudget",
                 .description = "Real-time per-mode AO residual variance breakdown monitor",
                 .description_long =
                     "Asynchronously decomposes per-mode closed-loop residual variance in real "
                     "time into photon noise, readout noise, temporal lag/prediction error, "
                     "DC/integrator leak, narrowband vibrations, exogenous probe injection, "
                     "servo overshoot, cross-mode EOF noise, and counterfactual no-PF error, "
                     "publishing aol<N>_modal_varbudget [NBmode x 14] and optional CSV traces." },
    .srcfile = __FILE__,
    MILK_PARAMS_REF(cacao_modalbudget),
    .compute = modalbudget_compute,
};
EXPORT_FPSEXEC(cacao, "modalbudget", runnable_AOloopControl_modalbudget);
