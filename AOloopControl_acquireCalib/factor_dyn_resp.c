// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    factor_dyn_resp.c
 * @brief   Factor raw 3D dynamic response matrix into static RM M_cal and WFS-rate kernel H_eff[l]
 *
 * Consumes a raw exposure-integrated 3D step response resp3D.fits [N_out, N_in, N_t] produced by
 * cacaoac-measdynresp, factors out the static spatial response M_cal via regularized SVD
 * pseudoinverse, and extracts the normalized WFS-frame-rate causal impulse kernel H_eff[l]:
 *
 *   H_eff[0]   = S_wfs[0]
 *   H_eff[l]   = S_wfs[l] - S_wfs[l - 1]   (l = 1 .. L - 2)
 *   H_eff[L-1] = I - S_wfs[L - 2]          (enforces exact unity DC gain: sum_l H_eff[l] = I)
 *
 * Outputs (FITS float32 with timing/diagnostic keywords):
 *   - outmimo   : [N_in (poked), N_in (sensed), L]  MIMO/block-MIMO WFS-rate impulse kernel
 *   - outdiag   : [N_in, L]                         per-mode normalized diagonal impulse kernel
 *   - outstatic : [N_out, N_in]                     static spatial response matrix M_cal
 *   - outstep   : [N_in, N_in, N_t_post]            sub-frame normalized modal step response
 */

// MILK_CMAKE_MANDATE_LAPACKE
// MILK_CMAKE_REQUEST_BLAS

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "milk_runnable.h"
#include "COREMOD_iofits/COREMOD_iofits.h"
#include "COREMOD_memory/COREMOD_memory.h"
#include "processinfo.h"

#include "AOloopControl_acquireCalib.h"
#include "factor_dyn_resp_internal.h"

/* ================================================================
 * 1.  LOCAL PARAMETER VARIABLES
 * ============================================================= */

static char     p_resp3d[FUNCTION_PARAMETER_STRMAXLEN]    = "resp3D.fits";
static char     p_staticrm[FUNCTION_PARAMETER_STRMAXLEN]  = "";
static char     p_outmimo[FUNCTION_PARAMETER_STRMAXLEN]   = "H_mimo.fits";
static char     p_outdiag[FUNCTION_PARAMETER_STRMAXLEN]   = "H_diag.fits";
static char     p_outstatic[FUNCTION_PARAMETER_STRMAXLEN] = "";
static char     p_outstep[FUNCTION_PARAMETER_STRMAXLEN]   = "";
static char     p_outmask[FUNCTION_PARAMETER_STRMAXLEN]   = "";
static char     p_inmodes[FUNCTION_PARAMETER_STRMAXLEN]   = "";
static char     p_outlatmode[FUNCTION_PARAMETER_STRMAXLEN] = "";
static char     p_outlatpix[FUNCTION_PARAMETER_STRMAXLEN]  = "";
static char     p_outlatdm[FUNCTION_PARAMETER_STRMAXLEN]   = "";
static float    p_svdlim                                  = 1.0e-4f;
static uint32_t p_ntaps                                   = 12;
static float    p_phase_fr                                = -1.0f;
static uint32_t p_tail_fr                                 = 2;
static uint32_t p_blocksize                               = 0;
static float    p_offdiag_thr                             = 0.0f;

static uint32_t o_n_in               = 0;
static uint32_t o_n_out              = 0;
static uint32_t o_n_taps             = 0;
static uint32_t o_nbsubfr            = 0;
static uint32_t o_n_repaired         = 0;
static float    o_dt_us              = 0.0f;
static float    o_wfsfreq_hz         = 0.0f;
static float    o_lat_centroid_fr    = 0.0f;
static float    o_lat_mode_min_fr    = 0.0f;
static float    o_lat_mode_max_fr    = 0.0f;
static float    o_lat_mode_std_fr    = 0.0f;
static uint32_t o_lat_pix_valid      = 0;
static float    o_lat_pix_med_fr     = 0.0f;
static float    o_lat_pix_std_fr     = 0.0f;
static float    o_lat_pix_span_fr    = 0.0f;
static float    o_lat_pix_gradx_fr   = 0.0f;
static float    o_lat_pix_grady_fr   = 0.0f;
static float    o_peak_overshoot_pct = 0.0f;
static float    o_peak_offdiag_pct   = 0.0f;
static float    o_tail_err_pct       = 0.0f;
static float    o_dc_err_max         = 0.0f;
static float    o_psol_2tap_pct      = 0.0f;
static float    o_psol_diag_pct      = 0.0f;
static float    o_psol_mimo_pct      = 0.0f;

#define FPS_PARAMS_FACTORDYNRM(X)                                                                 \
    X(".resp3d", p_resp3d, FPTYPE_FITSFILENAME, 1, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,       \
      "input raw 3D response cube [N_out, N_in, N_t]")                                            \
    X(".outmimo", p_outmimo, FPTYPE_FITSFILENAME, 1, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,     \
      "output 3D WFS-rate MIMO kernel [N_in, N_in, L]")                                           \
    X(".outdiag", p_outdiag, FPTYPE_FITSFILENAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,     \
      "optional 2D diagonal kernel [N_in, L]")                                                    \
    X(".staticrm", p_staticrm, FPTYPE_FITSFILENAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,   \
      "optional 2D static RM [N_out, N_in] (empty = auto)")                                       \
    X(".outstatic", p_outstatic, FPTYPE_FITSFILENAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT, \
      "optional output 2D static RM M_cal [N_out, N_in]")                                         \
    X(".outstep", p_outstep, FPTYPE_FITSFILENAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,     \
      "optional output sub-frame modal step cube")                                                \
    X(".outmask", p_outmask, FPTYPE_FITSFILENAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,     \
      "optional 2D FITS WFS mask for 2D pixel latency map")                                       \
    X(".inmodes", p_inmodes, FPTYPE_FITSFILENAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,     \
      "optional 3D FITS DM poke modes [dmx, dmy, N_in] for DM latency map")                      \
    X(".outlatmode", p_outlatmode, FPTYPE_FITSFILENAME, 0,                                        \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                    \
      "optional output 1D per-mode sub-frame latency [N_in] [fr]")                                \
    X(".outlatpix", p_outlatpix, FPTYPE_FITSFILENAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT, \
      "optional output WFS pixel latency map [wfsx,wfsy] or [N_out] [fr]")                        \
    X(".outlatdm", p_outlatdm, FPTYPE_FITSFILENAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,   \
      "optional output 2D DM actuator latency map [dmx,dmy] [fr]")                                \
    X(".svdlim", &p_svdlim, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,           \
      "relative SVD truncation threshold for M_cal+")                                             \
    X(".n_taps", &p_ntaps, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,             \
      "WFS-rate impulse kernel length L (2..32)")                                                 \
    X(".phase_fr", &p_phase_fr, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,       \
      "compute/publish delay offset [WFS fr, <0 = auto 0.5/NBsubfr]")                             \
    X(".tail_fr", &p_tail_fr, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,          \
      "settled tail frames averaged when staticrm absent")                                        \
    X(".blocksize", &p_blocksize, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,      \
      "optional block-diagonal truncation B (0 = full)")                                          \
    X(".offdiag_thr", &p_offdiag_thr, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT, \
      "optional off-diagonal magnitude prune threshold")                                          \
    X(".out.n_in", &o_n_in, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT, "number of input modes")     \
    X(".out.n_out", &o_n_out, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT, "number of WFS outputs")   \
    X(".out.n_taps", &o_n_taps, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT, "effective WFS taps L")  \
    X(".out.nbsubfr", &o_nbsubfr, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT, "sub-frames/frame")    \
    X(".out.n_repaired", &o_n_repaired, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                  \
      "dropped (t, mode) bins temporally interpolated")                                           \
    X(".out.dt_us", &o_dt_us, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT, "sub-frame bin dt [us]")  \
    X(".out.wfsfreq_hz", &o_wfsfreq_hz, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                 \
      "WFS frame rate [Hz]")                                                                      \
    X(".out.lat_centroid_fr", &o_lat_centroid_fr, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,       \
      "mean impulse centroid latency [WFS frames]")                                               \
    X(".out.lat_mode_min_fr", &o_lat_mode_min_fr, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,       \
      "min per-mode sub-frame latency [WFS frames]")                                              \
    X(".out.lat_mode_max_fr", &o_lat_mode_max_fr, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,       \
      "max per-mode sub-frame latency [WFS frames]")                                              \
    X(".out.lat_mode_std_fr", &o_lat_mode_std_fr, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,       \
      "std dev of per-mode sub-frame latency [WFS frames]")                                       \
    X(".out.lat_pix_valid", &o_lat_pix_valid, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,            \
      "valid WFS pixels in spatial latency map")                                                  \
    X(".out.lat_pix_med_fr", &o_lat_pix_med_fr, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,         \
      "median WFS pixel latency [WFS frames]")                                                    \
    X(".out.lat_pix_std_fr", &o_lat_pix_std_fr, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,         \
      "std dev of WFS pixel latency [WFS frames]")                                                \
    X(".out.lat_pix_span_fr", &o_lat_pix_span_fr, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,       \
      "P90-P10 WFS pixel latency span [WFS frames]")                                              \
    X(".out.lat_pix_gradx_fr", &o_lat_pix_gradx_fr, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,     \
      "linear X WFS pixel latency gradient [fr/width]")                                           \
    X(".out.lat_pix_grady_fr", &o_lat_pix_grady_fr, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,     \
      "linear Y WFS pixel latency gradient [fr/height]")                                          \
    X(".out.peak_overshoot_pct", &o_peak_overshoot_pct, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT, \
      "mean peak diagonal step overshoot [%]")                                                    \
    X(".out.peak_offdiag_pct", &o_peak_offdiag_pct, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,     \
      "peak transient off-diagonal coupling [%]")                                                 \
    X(".out.tail_err_pct", &o_tail_err_pct, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,             \
      "pre-closure tail distance ||S[L-2]-I||_F [%]")                                             \
    X(".out.dc_err_max", &o_dc_err_max, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                 \
      "max |sum_l H_eff[l] - I|")                                                                 \
    X(".out.psol_2tap_pct", &o_psol_2tap_pct, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,           \
      "benchmark PSOL RMS: 2-tap scalar delay [%]")                                               \
    X(".out.psol_diag_pct", &o_psol_diag_pct, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,           \
      "benchmark PSOL RMS: diagonal L-tap FIR [%]")                                               \
    X(".out.psol_mimo_pct", &o_psol_mimo_pct, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,           \
      "benchmark PSOL RMS: MIMO L-tap FIR [%]")

MILK_PARAMS_DEFINE(cacaoac_factordynrm, FPS_PARAMS_FACTORDYNRM);

/* ================================================================
 * 2.  MAIN COMPUTE UNIT
 * ============================================================= */

static errno_t factordynrm_compute(const MILK_RUNNABLE *self)
{
    if (dcfpsptr != NULL)
    {
        fpsresync_fps_to_modvar(dcfpsptr, dcfpsbindings, dcfpsnbindings, 1);
    }

    MILK_PROCINFO_INIT(self);

    double      *r3_raw = NULL;
    double      *m_stat = NULL;
    double      *s_sub  = NULL;
    FDR_KERN_RES kr;
    FDR_LAT_RES  lr;
    memset(&kr, 0, sizeof(kr));
    memset(&lr, 0, sizeof(lr));
    errno_t ret = RETURN_FAILURE;

    MILK_PROCINFO_LOOPSTART(self);
    {
        int     naxis_r3    = 0;
        long    naxes_r3[3] = { 1, 1, 1 };
        FDR_HDR hdr;
        memset(&hdr, 0, sizeof(hdr));

        if (fdr_load_fits_f64(p_resp3d, &r3_raw, &naxis_r3, naxes_r3, &hdr) != 0 || naxis_r3 != 3)
        {
            fprintf(stderr, "factordynrm: failed to read 3D resp3d '%s'\n", p_resp3d);
            goto cleanup;
        }

        uint32_t n_out   = (uint32_t) naxes_r3[0];
        uint32_t n_in    = (uint32_t) naxes_r3[1];
        uint32_t n_t     = (uint32_t) naxes_r3[2];
        uint32_t nbsubfr = (hdr.has_nsub && hdr.nbsubfr >= 1) ? (uint32_t) hdr.nbsubfr : 1;
        uint32_t q0_bin  = (hdr.has_q0 && hdr.q0_bin >= 0 && hdr.q0_bin < (long) n_t)
                               ? (uint32_t) hdr.q0_bin
                               : 0;
        double   dt_sec  = (hdr.has_dt && hdr.dt_sec > 0.0) ? hdr.dt_sec : 1.0e-3;
        double   wfsfreq = (hdr.has_wfsfreq && hdr.wfsfreq > 0.0)
                               ? hdr.wfsfreq
                               : (1.0 / (dt_sec * (double) nbsubfr));

        uint32_t n_repaired =
            fdr_repair_dropped_bins(r3_raw, n_out, n_in, n_t, q0_bin, nbsubfr, p_resp3d);

        if (fdr_load_or_build_static_rm(p_resp3d, p_staticrm, p_tail_fr, r3_raw, n_out, n_in, n_t,
                                        q0_bin, nbsubfr, &m_stat) != 0)
        {
            goto cleanup;
        }

        double mean_ov  = 0.0;
        double peak_off = 0.0;
        if (fdr_svd_project_step(r3_raw, m_stat, n_out, n_in, n_t, q0_bin, nbsubfr, p_svdlim,
                                 &s_sub, &mean_ov, &peak_off) != 0)
        {
            goto cleanup;
        }

        if (fdr_extract_wfs_kernels(s_sub, n_in, n_t, q0_bin, nbsubfr, p_phase_fr, p_ntaps,
                                    p_blocksize, p_offdiag_thr, &kr) != 0)
        {
            goto cleanup;
        }

        if (fdr_compute_latencies(r3_raw, m_stat, s_sub, &hdr, p_outmask, n_out, n_in, n_t, q0_bin,
                                  nbsubfr, p_tail_fr, &lr) != 0)
        {
            goto cleanup;
        }

        // Populate FPS outputs and sync back to FPS SHM
        o_n_in               = n_in;
        o_n_out              = n_out;
        o_n_taps             = kr.L_kern;
        o_nbsubfr            = nbsubfr;
        o_n_repaired         = n_repaired;
        o_dt_us              = (float) (dt_sec * 1.0e6);
        o_wfsfreq_hz         = (float) wfsfreq;
        o_lat_centroid_fr    = (float) kr.lat_cent;
        o_lat_mode_min_fr    = (float) lr.lat_mode_min;
        o_lat_mode_max_fr    = (float) lr.lat_mode_max;
        o_lat_mode_std_fr    = (float) lr.lat_mode_std;
        o_lat_pix_valid      = lr.lat_p_valid;
        o_lat_pix_med_fr     = (float) lr.lat_p_med;
        o_lat_pix_std_fr     = (float) lr.lat_p_std;
        o_lat_pix_span_fr    = (float) lr.lat_p_span;
        o_lat_pix_gradx_fr   = (float) lr.lat_p_gradx;
        o_lat_pix_grady_fr   = (float) lr.lat_p_grady;
        o_peak_overshoot_pct = (float) mean_ov;
        o_peak_offdiag_pct   = (float) peak_off;
        o_tail_err_pct       = (float) kr.tail_err_pct;
        o_dc_err_max         = (float) kr.dc_err_max;
        o_psol_2tap_pct      = kr.p2tap;
        o_psol_diag_pct      = kr.pdiag;
        o_psol_mimo_pct      = kr.pmimo;

        if (dcfpsptr != NULL)
        {
            fpsresync_modvar_to_fps(dcfpsptr, dcfpsbindings, dcfpsnbindings);
        }

        FDR_OUT_PATHS paths = {
            .outmimo    = p_outmimo,
            .outdiag    = p_outdiag,
            .outstatic  = p_outstatic,
            .outstep    = p_outstep,
            .inmodes    = p_inmodes,
            .outlatmode = p_outlatmode,
            .outlatpix  = p_outlatpix,
            .outlatdm   = p_outlatdm,
        };
        int wr_rc = fdr_write_all_outputs(&paths, &hdr, n_in, n_out, n_t, q0_bin, nbsubfr, wfsfreq,
                                          dt_sec, mean_ov, peak_off, m_stat, s_sub, &kr, &lr);

        if (processinfo != NULL)
        {
            processinfo_WriteMessage_fmt(
                processinfo,
                "N=%u L=%u rep=%u lat=%.2ffr ov=%.1f%% off=%.1f%% psol=%.2f/%.2f/%.2f%%", n_in,
                kr.L_kern, n_repaired, kr.lat_cent, mean_ov, peak_off, kr.p2tap, kr.pdiag,
                kr.pmimo);
        }

        if (wr_rc == 0)
        {
            ret = RETURN_SUCCESS;
        }

    cleanup:
        free(r3_raw);
        free(m_stat);
        free(s_sub);
        fdr_free_kern_res(&kr);
        fdr_free_lat_res(&lr);
        break;
    }
    MILK_PROCINFO_END(self);
    return ret;
}

const MILK_RUNNABLE runnable_AOloopControl_acquireCalib_factordynrm = {
    .kind    = MILK_RUNNABLE_FPS,
    .app     = { .fps_name    = "cacaoac-factordynrm",
                 .cmdkey      = "factordynrm",
                 .description = "factor raw 3D RM into static M_cal and WFS-rate H_eff[l]",
                 .description_long =
                     "Factor a raw exposure-integrated 3D response cube from cacaoac-measdynresp "
                     "into static spatial response M_cal and normalized WFS-rate MIMO/diagonal "
                     "causal impulse kernels H_eff[l] for Dynamic PSOL, online OG, and 2WFS1DM." },
    .srcfile = __FILE__,
    MILK_PARAMS_REF(cacaoac_factordynrm),
    .compute = factordynrm_compute,
};
EXPORT_FPSEXEC(cacao, "cacaoac-factordynrm", runnable_AOloopControl_acquireCalib_factordynrm);
