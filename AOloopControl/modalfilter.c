// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    modalfilter.c
 * @brief   Core real-time modal leaky integrator (`cacao-fpsexec-mfilt`) & layered add-on host
 *
 * Layer 0 (this file): FPS parameter interface, core leaky integrator, gain/mult/limit
 *   management, and critical-path DM output emission.
 * Layer 1 (modalfilter/): optional RT control add-ons — PSOL (`mfilt_psol.c`), Dynamic FIR PSOL
 *   (`mfilt_dynpsol.c`), Predictive Filter mixing (`mfilt_pf.c`), DM stroke/realized-OPD
 *   anti-windup (`mfilt_dmclip.c`), Decoupled Inner CMODES (`mfilt_cmodes.c`), and live Fisher
 *   information gate (`mfilt_fgate*.c`).
 * Layer 2 (modalfilter/): off-critical-path calibration/probes (`mfilt_calib.c`) and telemetry /
 *   offload / stats (`mfilt_tlm.c`).
 */

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "milk_runnable.h"
#include "ImageStreamIO/ImageStruct.h"
#include "fps.h"
#include "fps_globals.h"
#include "COREMOD_memory/COREMOD_memory.h"
#include "processinfo.h"

#include "AOloopControl.h"
#include "modalfilter/mfilt_internal.h"

#ifndef M_PI
#    define M_PI 3.14159265358979323846
#endif

/* ================================================================
 * 1.  LOCAL PARAMETER VARIABLES
 * ============================================================= */

static char     inmval[FUNCTION_PARAMETER_STRMAXLEN]           = "aol0_modevalWFS";
static char     outmval[FUNCTION_PARAMETER_STRMAXLEN]          = "aol0_modevalDM";
static float    loopgain                                       = 0.01f;
static float    loopmult                                       = 0.95f;
static float    looplimit                                      = 1.0f;
static int64_t  loopZERO                                       = 0;
static uint64_t AOloopindex                                    = 0;
static int64_t  loopON                                         = 0;
static int64_t  loopNBstep                                     = -1;
static int64_t  compOL                                         = 0;
static float    psol_WFSfact                                   = 1.0f;
static int64_t  use_recgain                                    = 1;
static char     inrecgain[FUNCTION_PARAMETER_STRMAXLEN]        = "";
static float    recgain_min                                    = 0.25f;
static int64_t  integrator_use_recgain                         = 0;
static int64_t  fgate_enable                                   = 0;
static uint32_t fgate_mode                                     = 2;
static int64_t  fgate_blk_enable                               = 1;
static int64_t  fgate_psol                                     = 1;
static uint32_t fgate_sig_source                               = 0;
static float    fgate_gamma                                    = 1.0f;
static float    fgate_noise_max                                = 0.0f;
static float    fgate_leak_blind                               = 0.02f;
static float    fgate_ema_alpha                                = 0.01f;
static float    fgate_ref_alpha                                = 0.0002f;
static float    fgate_w_min                                    = 0.0f;
static uint32_t fgate_min_period                               = 8;
static char     fgate_infishdiag[FUNCTION_PARAMETER_STRMAXLEN] = "";
static char     fgate_infishblk[FUNCTION_PARAMETER_STRMAXLEN]  = "";
static float    fgate_out_w_min                                = 1.0f;
static float    fgate_out_w_lo_med                             = 1.0f;
static float    fgate_out_w_hi_med                             = 1.0f;
static float    fgate_out_dt_us                                = 0.0f;
static uint64_t fgate_out_updates                              = 0;
static float    latencyhardwfr                                 = 1.7f;
static float    latencysoftwfr                                 = 1.5f;
static int64_t  dynpsol_enable                                 = 0;
static char     dynpsol_kernel[FUNCTION_PARAMETER_STRMAXLEN]   = "";
static int64_t  dynpsol_reload                                 = 0;
static uint32_t dynpsol_mode                                   = 0;
static uint32_t dynpsol_ntaps                                  = 0;
static uint32_t dynpsol_nmode                                  = 0;
static int64_t  ogprobe_enable                                 = 0;
static float    ogprobe_ampl                                   = 0.002f;
static uint32_t ogprobe_start                                  = 0;
static uint32_t ogprobe_nbmode                                 = 64;
static uint32_t ogprobe_stride                                 = 1;
static uint32_t ogprobe_hold                                   = 3;
static uint64_t ogprobe_seed                                   = 0x506F6B654F47ULL;
static int64_t  dmclip_enable                                  = 0;
static float    dmclip_maxstroke                               = 8.0f;
static float    dmclip_gain                                    = 0.38f;
static float    dmclip_psol_gain                               = 1.0f;
static uint32_t dmclip_start                                   = 0;
static char     dmclip_dmstream[FUNCTION_PARAMETER_STRMAXLEN]  = "";
static char     dmclip_actstream[FUNCTION_PARAMETER_STRMAXLEN] = "";
static char     dmclip_defstream[FUNCTION_PARAMETER_STRMAXLEN] = "";
static char     dmclip_cmstream[FUNCTION_PARAMETER_STRMAXLEN]  = "";
static uint64_t dmclip_clip_frames                             = 0;
static float    dmclip_peak_um                                 = 0.0f;
static float    dmclip_peak_deficit_um                         = 0.0f;
static int64_t  comptbuff                                      = 0;
static int64_t  autolim                                        = 0;
static float    autolimprobegain                               = 0.1f;
static float    autolimsigmafact                               = 2.0f;
static uint32_t tbuffsize                                      = 512;
static int64_t  auxDMmvalenable                                = 0;
static float    auxDMmvalmixfact                               = 1.0f;
static int64_t  auxDMmvalmodulate                              = 0;
static float    auxDMmvalmodperiod                             = 20.0f;
static int64_t  enablePF                                       = 0;
static uint32_t PF_mode                                        = 0;
static uint32_t PF_NBblock                                     = 0;
static uint32_t PF_maxwaitus                                   = 500;
static float    PFmixcoeff                                     = 1.0f;
static float    PFleak                                         = 0.0f;
static uint32_t PFleak_start                                   = 64;
static uint64_t PF_timeout_cnt                                 = 0;
static int64_t  PF_mr_enable                                   = 0;
static float    PF_mr_velgain                                  = 1.0f;
static uint32_t PF_mr_substeps                                 = 1;
static int64_t  PF_mr_pacer_out                                = 0;
static int64_t  autoloopenable                                 = 0;
static float    autoloopsleep                                  = 0.001f;
static int64_t  selfRMenable                                   = 0;
static uint32_t selfRMnbmode                                   = 32;
static float    selfRMpokeampl                                 = 0.01f;
static uint32_t selfRMzsize                                    = 20;
static uint32_t selfRMnbiter                                   = 8;
static uint32_t selfRMnbsettlestep                             = 1;
static int64_t  selfRMsaveFITS                                 = 1;
static int64_t  testOL                                         = 0;
static int64_t  testOLloop                                     = 0;
static float    testOLupdategain                               = 0.5f;
static uint32_t testOLmode                                     = 0;
static float    testOLampl                                     = 0.01f;
static uint32_t testOLnbsample                                 = 400;
static uint32_t testOLcnt                                      = 0;
static int64_t  offload                                        = 0;
static float    offloadloopgain                                = 0.01f;
static float    offloadloopmult                                = 0.95f;
static float    offloadlooplimit                               = 1.0f;
static int64_t  recburst                                       = 0;
static uint32_t recburst_mode                                  = 5;
static uint32_t recburst_nbsample                              = 1000;
static int64_t  cmodes_enable                                  = 0;
static int64_t  cmodes_rot_int                                 = 1;
static int64_t  cmodes_notch_enable                            = 0;
static uint32_t cmodes_nbmode                                  = 128;
static uint32_t cmodes_nbnotch                                 = 16;
static uint32_t cmodes_notch_order                             = 48;
static float    cmodes_max_notch                               = 0.15f;
static uint64_t cmodes_swaps                                   = 0;
static uint64_t cmodes_rejects                                 = 0;
static float    cmodes_orth_err                                = 0.0f;
static float    cmodes_notch_rms                               = 0.0f;

static uint64_t processinfo_change_cnt_local = 0;

/* ================================================================
 * 2.  CORE LEAKY INTEGRATOR & ZERO HANDLER
 * ============================================================= */

static void modal_filter_zero_fps(PROCESSINFO *processinfo, IMAGE *imgout, MFILT_STATE *state)
{
    mfilt_core_zero(processinfo, imgout, state);
    dmclip_clip_frames     = 0;
    dmclip_peak_um         = 0.0f;
    dmclip_peak_deficit_um = 0.0f;
    cmodes_notch_rms       = 0.0f;
    fgate_out_w_min        = 1.0f;
    fgate_out_w_lo_med     = 1.0f;
    fgate_out_w_hi_med     = 1.0f;
    fgate_out_dt_us        = 0.0f;
    fgate_out_updates      = 0;
    loopZERO               = 0;
}

/* Core Layer-0 modal leaky integrator on [mi_start .. NBmode - 1] */
static void mfilt_core_integrator_step(MFILT_STATE *state,
                                       uint32_t     mi_start,
                                       uint32_t     NBmode,
                                       const float *wfs_in,
                                       const float *recg,
                                       float        rg_floor,
                                       int          use_fgate,
                                       float        fg_leak_blind,
                                       float        auxDMfact)
{
    const float *restrict zpo   = state->imgmzeropoint.im->array.F;
    const float *restrict mg    = state->imgmgain.im->array.F;
    const float *restrict mm    = state->imgmmult.im->array.F;
    const float *restrict ml    = state->imgmlimit.im->array.F;
    const float *restrict aux   = state->imgauxmDM.im->array.F;
    const float *restrict srm_p = state->calib.selfRMpokecmd;
    const float *restrict og_p  = state->calib.ogprobecmd;

    for (uint32_t mi = mi_start; mi < NBmode; mi++)
    {
        float eff_mg = mg[mi];
        if (integrator_use_recgain == 1 && recg != NULL)
        {
            eff_mg /= mfilt_clamp_recgain(recg, mi, rg_floor);
            if (eff_mg > 0.95f) eff_mg = 0.95f;
        }
        float err_m = use_fgate ? state->fgate.e_gated[mi] : (zpo[mi] - wfs_in[mi]);
        float dmc   = err_m * eff_mg + state->mvalDMc[mi] * mm[mi];
        if (use_fgate && fg_leak_blind > 0.0f)
        {
            dmc -= fg_leak_blind * state->fgate.u_blind[mi];
        }
        float limit = ml[mi];
        if (dmc > limit)
        {
            dmc = limit;
            state->mlimitcntarray[mi]++;
        }
        else if (dmc < -limit)
        {
            dmc = -limit;
            state->mlimitcntarray[mi]++;
        }
        state->mvalDMc[mi]      = dmc;
        state->mvalout[mi]      = (auxDMmvalenable == 1) ? (dmc + auxDMfact * aux[mi]) : dmc;
        state->mvaloutapply[mi] = state->mvalout[mi] + srm_p[mi] + og_p[mi];
    }
}

/* ================================================================
 * 4.  FRAME-STEP ORCHESTRATOR (CORE + LAYER-1 + LAYER-2 HOOKS)
 * ============================================================= */

static MILK_HOT void modal_filter_step(PROCESSINFO *processinfo,
                                       FPS         *fps,
                                       IMAGE       *imginWFS,
                                       IMAGE       *imgout,
                                       MFILT_STATE *state)
{
    if (fps && fps->md->processinfo_change_cnt != processinfo_change_cnt_local)
    {
        fps_to_processinfo(fps, processinfo);
        processinfo_change_cnt_local = fps->md->processinfo_change_cnt;
    }
    if (!imginWFS || !imgout || !state)
    {
        return;
    }

    const uint32_t NBmode = imginWFS->md[0].size[0];
    const float   *wfs_in = imginWFS->array.F;

    if (loopZERO)
    {
        modal_filter_zero_fps(processinfo, imgout, state);
    }

    const MFILT_CALIB_CFG cal_cfg = {
        .og_enable         = (int) ogprobe_enable,
        .og_ampl           = ogprobe_ampl,
        .og_start          = ogprobe_start,
        .og_nbmode         = ogprobe_nbmode,
        .og_stride         = ogprobe_stride,
        .og_hold           = ogprobe_hold,
        .comp_ol           = (int) compOL,
        .testol_enable_io  = &testOL,
        .testol_loop       = (int) testOLloop,
        .testol_updategain = testOLupdategain,
        .testol_mode       = testOLmode,
        .testol_ampl       = testOLampl,
        .testol_nbsample   = testOLnbsample,
        .testol_cnt_io     = &testOLcnt,
        .latencyhardwfr    = latencyhardwfr,
        .latencysoftwfr_io = &latencysoftwfr,
        .psol_wfsfact_io   = &psol_WFSfact,
        .selfrm_enable_io  = &selfRMenable,
        .selfrm_nbmode     = selfRMnbmode,
        .selfrm_pokeampl   = selfRMpokeampl,
        .selfrm_zsize      = selfRMzsize,
        .selfrm_nbiter     = selfRMnbiter,
        .selfrm_nbsettle   = selfRMnbsettlestep,
        .selfrm_savefits   = (int) selfRMsaveFITS,
    };

    if (loopON == 1)
    {
        if (loopNBstep > 0) loopNBstep--;
        if (loopNBstep == 0)
        {
            loopON     = 0;
            loopNBstep = 1;
        }

        /* Core prologue: auxDM modulation, external DMf sync, gain/mult/limit refresh */
        float auxDMfact = auxDMmvalmixfact;
        if (auxDMmvalmodulate == 1 && auxDMmvalmodperiod > 0.1f)
        {
            state->modpha += 1.0 / (double) auxDMmvalmodperiod;
            if (state->modpha > 1.0) state->modpha -= 1.0;
            auxDMfact *= sinf(2.0f * (float) M_PI * (float) state->modpha);
        }

        uint64_t dmf_cnt0 = state->imgmodevalDMf.md[0].cnt0;
        if (dmf_cnt0 != state->imgmodevalDMfcnt0old)
        {
            state->imgmodevalDMfcnt0old = dmf_cnt0;
            memcpy(state->mvalDMc, state->imgmodevalDMf.im->array.F, sizeof(float) * NBmode);
            if (state->cmodes.was_on)
            {
                mfilt_cmodes_sync_external_dm(&state->cmodes, state->mvalDMc);
            }
        }
        mfilt_refresh_gml(state, NBmode, loopgain, loopmult, looplimit);

        /* Layer-2 pre-step hook: exogenous OG / testOL probes */
        if (testOL == 1 || ogprobe_enable == 1 || state->calib.ogprobe_was_on)
        {
            mfilt_calib_prepare_probes(&state->calib, &cal_cfg, NBmode);
        }

        /* Layer-1 hook: actuator-stroke / realized-OPD anti-windup (dmclip) */
        int dmclip_active = 0;
        if (dmclip_enable == 1 && testOL == 0 && selfRMenable == 0)
        {
            const MFILT_DMCLIP_CFG dc_cfg = {
                .enable             = 1,
                .maxstroke          = dmclip_maxstroke,
                .gain               = dmclip_gain,
                .psol_gain          = dmclip_psol_gain,
                .start              = dmclip_start,
                .dmstream           = dmclip_dmstream,
                .actstream          = dmclip_actstream,
                .defstream          = dmclip_defstream,
                .cmstream           = dmclip_cmstream,
                .clip_frames_io     = &dmclip_clip_frames,
                .peak_um_io         = &dmclip_peak_um,
                .peak_deficit_um_io = &dmclip_peak_deficit_um,
            };
            dmclip_active = mfilt_dmclip_step(&state->dmclip, &dc_cfg, NBmode, (int) compOL,
                                              mfilt_psol_prev_dm_slot(&state->psol, NBmode),
                                              state->mvalDMc, state->mvalout,
                                              state->mlimitcntarray, dcimg, dcnimg);
        }

        /* Optional live reconstructor modal gain stream (aolN_wfsRecGain) */
        if (use_recgain == 1 && state->imgrecgain.ID == -1 &&
            (state->recgain_probe_cnt++ % 200u) == 0u)
        {
            (void) mfilt_try_attach_shm(state->recgain_name, &state->imgrecgain, dcimg, dcnimg);
        }
        const float *recg =
            (use_recgain == 1 && state->imgrecgain.ID != -1 &&
             state->imgrecgain.md[0].datatype == _DATATYPE_FLOAT &&
             state->imgrecgain.md[0].nelement >= NBmode)
                ? state->imgrecgain.im->array.F
                : NULL;
        const float rg_floor = (recgain_min > 0.05f && recgain_min <= 1.0f) ? recgain_min : 0.25f;

        const int use_pf      = (enablePF == 1) && (compOL == 1);
        const int pf_parallel = (PF_mode == 1u);

        /* Layer-1 hook: live Fisher-information gate matrix W_k */
        const MFILT_FGATE_CFG fg_cfg = {
            .enable      = (fgate_enable == 1 && testOL == 0 && selfRMenable == 0),
            .mode        = fgate_mode,
            .blk_enable  = (fgate_blk_enable == 1),
            .psol_enable = (fgate_psol == 1),
            .sig_source  = fgate_sig_source,
            .gamma       = fgate_gamma,
            .noise_max   = fgate_noise_max,
            .leak_blind  = (fgate_leak_blind >= 0.0f && fgate_leak_blind <= 0.5f)
                               ? fgate_leak_blind
                               : 0.0f,
            .ema_alpha   = fgate_ema_alpha,
            .ref_alpha   = fgate_ref_alpha,
            .w_min       = fgate_w_min,
            .min_period  = fgate_min_period,
        };
        int use_fgate = 0;
        if (fg_cfg.enable)
        {
            const float *pfs_cur =
                (state->pf.imgoutPFstat.im != NULL) ? state->pf.imgoutPFstat.im->array.F : NULL;
            mfilt_fgate_step_update(&state->fgate, &fg_cfg, pfs_cur, use_pf, (compOL == 1),
                                    state->imgmgainfact.md[0].cnt0, dcimg, dcnimg,
                                    mfilt_try_attach_shm);
            use_fgate          = state->fgate.has_valid_w;
            fgate_out_w_min    = state->fgate.out_w_min;
            fgate_out_w_lo_med = state->fgate.out_w_lo_med;
            fgate_out_w_hi_med = state->fgate.out_w_hi_med;
            fgate_out_dt_us    = state->fgate.out_dt_us;
            fgate_out_updates  = state->fgate.n_updates;
        }

        /* Layer-1 hook: bumplessly absorb prior parallel PF offset if PF turned off/switched */
        if (!use_pf || !pf_parallel)
        {
            mfilt_pf_bumpless_disengage(&state->pf, NBmode, state->imgmlimit.im->array.F,
                                        state->mvalDMc);
        }

        if (use_fgate)
        {
            const float *zpo = state->imgmzeropoint.im->array.F;
            for (uint32_t mi = 0; mi < NBmode; mi++)
            {
                float e = zpo[mi] - wfs_in[mi];
                if (recg != NULL && integrator_use_recgain == 0)
                {
                    float ib = state->fgate.inc_blend[mi];
                    if (ib < 0.999f)
                    {
                        float rg     = mfilt_clamp_recgain(recg, mi, rg_floor);
                        float rg_eff = 1.0f + (rg - 1.0f) * (1.0f - ib);
                        e /= rg_eff;
                    }
                }
                state->fgate.e_raw[mi] = e;
            }
            mfilt_fgate_apply_ctrl(&state->fgate, &fg_cfg, state->mvalDMc);
        }

        /* Layer-1 hook: Decoupled Inner CMODES rotated integrator on [0 .. cm_M - 1] */
        const MFILT_CMODES_CFG cm_cfg = {
            .enable       = (cmodes_enable == 1),
            .rot_int      = (cmodes_rot_int == 1),
            .notch_enable = (cmodes_notch_enable == 1),
            .nbnotch      = cmodes_nbnotch,
            .notch_order  = cmodes_notch_order,
            .max_notch    = cmodes_max_notch,
            .swaps_io     = &cmodes_swaps,
            .rejects_io   = &cmodes_rejects,
            .orth_err_io  = &cmodes_orth_err,
            .notch_rms_io = &cmodes_notch_rms,
        };
        const int cm_active     = (cmodes_enable == 1 && state->cmodes.ready && state->cmodes.M > 0u);
        const int cm_rot_int_on = (cm_active && cmodes_rot_int == 1);
        if (cm_active)
        {
            mfilt_cmodes_integrator_step(
                processinfo, &state->cmodes, &cm_cfg, dmclip_active, state->dmclip.aw,
                (int) integrator_use_recgain, recg, rg_floor, use_fgate, state->fgate.e_gated,
                state->fgate.u_blind, fg_cfg.leak_blind, state->imgmzeropoint.im->array.F, wfs_in,
                state->imgmgain.im->array.F, state->imgmmult.im->array.F,
                state->imgmlimit.im->array.F, state->imgauxmDM.im->array.F, (int) auxDMmvalenable,
                auxDMfact, state->calib.selfRMpokecmd, state->calib.ogprobecmd, state->mvalDMc,
                state->mvalout, state->mvaloutapply, state->mlimitcntarray, dcimg, dcnimg);
        }
        else if (state->cmodes.was_on)
        {
            state->cmodes.was_on = 0;
            cmodes_notch_rms     = 0.0f;
        }

        /* Layer-0 Core: standard leaky integrator on remaining modes */
        uint32_t mi_int_start = cm_rot_int_on ? state->cmodes.M : 0u;
        mfilt_core_integrator_step(state, mi_int_start, NBmode, wfs_in, recg, rg_floor, use_fgate,
                                   fg_cfg.leak_blind, auxDMfact);
        if (testOL == 1 && compOL == 1)
        {
            state->mvaloutapply[state->calib.testOL_active_mode] += state->calib.testOL_pokecmd;
        }
        state->modal_limit_counter++;

        const int defer_int_emit =
            (!use_pf && cm_active && cmodes_notch_enable == 1 && compOL == 1 &&
             state->cmodes.has_params);

        /* Fast zero-latency critical-path emit when PF & deferred notch are inactive */
        if (!use_pf && !defer_int_emit)
        {
            if (fg_cfg.enable && compOL == 0)
            {
                mfilt_fgate_update_stats_from_prev(&state->fgate, NULL,
                                                   use_fgate ? state->fgate.e_raw : NULL, &fg_cfg);
            }
            mfilt_emit_dm_output(processinfo, state, imgout, (int) PF_mr_enable,
                                 (int) PF_mr_pacer_out, 0);
        }

        /* Layer-1 pipeline: PSOL reconstruction, CMODES notch, & Predictive Filter mixing */
        if (compOL == 1)
        {
            uint64_t pf_cnt_before =
                use_pf ? mfilt_pf_drain_sem(&state->pf) : state->pf.imgmvalPF.md[0].cnt0;

            const MFILT_PSOL_CFG psol_cfg = {
                .latencyhardwfr  = latencyhardwfr,
                .latencysoftwfr  = latencysoftwfr,
                .psol_WFSfact    = psol_WFSfact,
                .rg_floor        = rg_floor,
                .pf_mr_enable    = (int) PF_mr_enable,
                .pf_mr_substeps  = PF_mr_substeps,
                .dyn_enable      = (int) dynpsol_enable,
                .dyn_kernel_path = dynpsol_kernel,
                .dyn_reload_io   = &dynpsol_reload,
                .dyn_mode_out    = &dynpsol_mode,
                .dyn_ntaps_out   = &dynpsol_ntaps,
                .dyn_nmode_out   = &dynpsol_nmode,
            };
            MFILT_PSOL_FRAME pfr;
            mfilt_psol_reconstruct(processinfo, &state->psol, &state->dynpsol, &psol_cfg, NBmode,
                                   wfs_in, recg, &pfr);

            float *ol_out = state->psol.imgOLmval.im->array.F;
            if (fg_cfg.enable)
            {
                mfilt_fgate_update_stats_from_prev(&state->fgate, ol_out,
                                                   use_fgate ? state->fgate.e_raw : NULL, &fg_cfg);
                if (use_fgate && fg_cfg.psol_enable && use_pf &&
                    state->pf.imgmvalPF.md[0].cnt0 > 0 && state->pf.imgoutPFstat.im != NULL)
                {
                    const float *p_b0 = NULL;
                    const float *p_b1 = NULL;
                    mfilt_pf_get_delayed_ptrs(&state->pf, NBmode, pfr.latint, &p_b0, &p_b1);
                    mfilt_fgate_apply_psol(&state->fgate, &fg_cfg, p_b0, p_b1,
                                           state->pf.imgoutPFstat.im->array.F, pfr.latfrac,
                                           pfr.latint, ol_out);
                }
            }
            processinfo_update_output_stream(processinfo, state->psol.imgOLmval.im, NULL);

            int cm_notch_on =
                cm_active ? mfilt_cmodes_notch_step(&state->cmodes, &cm_cfg, ol_out) : 0;

            if (defer_int_emit)
            {
                if (cm_notch_on)
                {
                    mfilt_cmodes_apply_deferred_notch(&state->cmodes, state->imgmlimit.im->array.F,
                                                      state->calib.selfRMpokecmd,
                                                      state->calib.ogprobecmd, state->mvalout,
                                                      state->mvaloutapply);
                    if (testOL == 1)
                    {
                        state->mvaloutapply[state->calib.testOL_active_mode] +=
                            state->calib.testOL_pokecmd;
                    }
                }
                mfilt_emit_dm_output(processinfo, state, imgout, (int) PF_mr_enable,
                                     (int) PF_mr_pacer_out, 0);
            }

            if (use_pf)
            {
                if (cm_rot_int_on)
                {
                    mfilt_cmodes_save_pre_pf(&state->cmodes, state->mvalDMc);
                }
                const MFILT_PF_CFG pf_cfg = {
                    .pf_parallel    = pf_parallel,
                    .nbblock        = PF_NBblock,
                    .maxwaitus      = PF_maxwaitus,
                    .mixcoeff       = PFmixcoeff,
                    .leak           = PFleak,
                    .leak_start     = PFleak_start,
                    .mr_enable      = (int) PF_mr_enable,
                    .mr_velgain     = PF_mr_velgain,
                    .mr_substeps    = PF_mr_substeps,
                    .psol_WFSfact   = psol_WFSfact,
                    .rg_floor       = rg_floor,
                    .aux_enable     = (int) auxDMmvalenable,
                    .aux_fact       = auxDMfact,
                    .timeout_cnt_io = &PF_timeout_cnt,
                };
                mfilt_pf_mix(&state->pf, &pf_cfg, pf_cnt_before, NBmode,
                             state->imgmzeropoint.im->array.F, state->imgmmult.im->array.F,
                             state->imgmlimit.im->array.F, state->imgauxmDM.im->array.F,
                             state->psol.imgmWFSfact.im->array.F, recg, state->calib.selfRMpokecmd,
                             state->calib.ogprobecmd, dmclip_active, state->dmclip.aw, cm_notch_on,
                             state->cmodes.M, state->cmodes.dm_notch, state->mvalDMc,
                             state->mvalout, state->mvaloutapply, state->mvalvelapply,
                             state->mlimitcntarray);
                if (cm_rot_int_on)
                {
                    mfilt_cmodes_sync_after_pf(&state->cmodes, state->mvalDMc);
                }
                if (testOL == 1)
                {
                    state->mvaloutapply[state->calib.testOL_active_mode] +=
                        state->calib.testOL_pokecmd;
                }
                mfilt_emit_dm_output(processinfo, state, imgout, (int) PF_mr_enable,
                                     (int) PF_mr_pacer_out, 1);
            }

            mfilt_pf_update_residual(&state->pf, &pfr, NBmode, use_pf, PFmixcoeff, ol_out);
            mfilt_psol_push_dm(&state->psol, NBmode, state->mvaloutapply, state->mvalvelapply,
                               pfr.next_tstep);

            if (testOL == 1)
            {
                mfilt_calib_testol_record(processinfo, fps, &state->calib, &cal_cfg, wfs_in,
                                          state->mvalout);
            }
        }

        /* Layer-2 post-emit hooks (off critical path) */
        if (offload == 1)
        {
            mfilt_tlm_offload_step(processinfo, &state->tlm, NBmode, offloadloopgain,
                                   offloadloopmult, offloadlooplimit, imgout->array.F);
        }
        if (comptbuff == 1)
        {
            mfilt_tlm_buff_and_stats_step(processinfo, state, wfs_in, (int) auxDMmvalenable,
                                          auxDMfact, (int) autolim, autolimprobegain,
                                          autolimsigmafact, looplimit);
        }
    }

    /* Layer-2 post-loop hooks: selfRM (runs in closed or open loop) & burst logger */
    if (selfRMenable == 1)
    {
        mfilt_calib_selfrm_step(processinfo, &state->calib, &cal_cfg, NBmode, (int) loopON,
                                (int) enablePF, wfs_in, state->mvalout, state->mvaloutapply,
                                imgout);
    }
    if (recburst == 1 || state->tlm.recburstsample != 0u)
    {
        mfilt_tlm_recburst_step(&state->tlm, NBmode, &recburst, recburst_mode, recburst_nbsample,
                                wfs_in, imgout->array.F, state->psol.imgOLmval.im->array.F,
                                state->pf.imgmvalPF.im->array.F);
    }
}

/* ================================================================
 * 5.  UNIFIED PARAMETER TABLE (X-Macro)
 * ============================================================= */

#define FPS_PARAMS(X)                                                                              \
    X(".inmval", inmval, FPTYPE_STREAMNAME, 1, FPFLAG_DEFAULT_TRIGGER_STREAM,                      \
      "input mode values from WFS")                                                                \
    X(".outmval", outmval, FPTYPE_STREAMNAME, 1, FPFLAG_DEFAULT_INPUT,                             \
      "output mode values to DM")                                                                  \
    X(".loopgain", &loopgain, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,           \
      "loop gain")                                                                                 \
    X(".loopmult", &loopmult, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,           \
      "loop mult")                                                                                 \
    X(".looplimit", &looplimit, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,         \
      "loop limit")                                                                                \
    X(".loopZERO", &loopZERO, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,             \
      "loop zero")                                                                                 \
    X(".AOloopindex", &AOloopindex, FPTYPE_UINT64, 1, FPFLAG_DEFAULT_INPUT, "AO loop index")       \
    X(".loopON", &loopON, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,                 \
      "loop on/off (off=freeze)")                                                                  \
    X(".loopNBstep", &loopNBstep, FPTYPE_INT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,         \
      "loop nb steps (-1 = inf)")                                                                  \
    X(".comp.OLmodes", &compOL, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,           \
      "compute open loop modes")                                                                   \
    X(".comp.WFSfact", &psol_WFSfact, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,   \
      "ampl correction factor WFS")                                                                \
    X(".comp.use_recgain", &use_recgain, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,  \
      "divide WFS PSOL/ZPO by live reconstructor gain aolN_wfsRecGain")                            \
    X(".comp.inrecgain", inrecgain, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT,                    \
      "optional reconstructor gain stream (empty = auto aolN_wfsRecGain)")                         \
    X(".comp.recgain_min", &recgain_min, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,\
      "minimum safety clamp on wfsRecGain (default 0.25)")                                         \
    X(".comp.integrator_use_recgain", &integrator_use_recgain, FPTYPE_ONOFF, 0,                    \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,                                                      \
      "also apply 1/wfsRecGain inside leaky integrator (capped at 0.95)")                          \
    X(".comp.fgate.enable", &fgate_enable, FPTYPE_ONOFF, 0,                                        \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,                                                      \
      "enable live Fisher-information dynamical gate matrix W_k")                                  \
    X(".comp.fgate.mode", &fgate_mode, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,   \
      "gate mode: 0=incremental vs F_ref, 1=absolute (F+Lam0)^-1 F, 2=auto handoff")               \
    X(".comp.fgate.blk_enable", &fgate_blk_enable, FPTYPE_ONOFF, 0,                                \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,                                                      \
      "use coupled wfsFishBlk matrix (OFF=diagonal-only wfsFishDiag)")                             \
    X(".comp.fgate.psol", &fgate_psol, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,    \
      "shield EOF PSOL innovation with W_k using delayed mvalPF predictions")                      \
    X(".comp.fgate.sig_source", &fgate_sig_source, FPTYPE_UINT32, 0,                               \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,                                                      \
      "signal variance source: 0=OL debiased, 1=WFS debiased, 2=fixed noise_max")                  \
    X(".comp.fgate.gamma", &fgate_gamma, FPTYPE_FLOAT32, 0,                                        \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "prior precision multiplier gamma (>0)")             \
    X(".comp.fgate.noise_max", &fgate_noise_max, FPTYPE_FLOAT32, 0,                                \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "optional hard noise RMS cap [mode units] (0=off)")  \
    X(".comp.fgate.leak_blind", &fgate_leak_blind, FPTYPE_FLOAT32, 0,                              \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,                                                      \
      "extra anti-windup leak rate on persistently blind subspace [0..0.5]")                       \
    X(".comp.fgate.ema_alpha", &fgate_ema_alpha, FPTYPE_FLOAT32, 0,                                \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "EMA rate for signal variance and slow W_bar")       \
    X(".comp.fgate.ref_alpha", &fgate_ref_alpha, FPTYPE_FLOAT32, 0,                                \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,                                                      \
      "slow EMA rate for F_ref in incremental mode (default 0.0002)")                              \
    X(".comp.fgate.w_min", &fgate_w_min, FPTYPE_FLOAT32, 0,                                        \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "minimum eigenvalue floor on W_k [0..0.95]")         \
    X(".comp.fgate.min_period", &fgate_min_period, FPTYPE_UINT32, 0,                               \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "min frames between full block W_k solves")          \
    X(".comp.fgate.infishdiag", fgate_infishdiag, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT,      \
      "optional Fisher diagonal stream (empty = auto aolN_wfsFishDiag)")                           \
    X(".comp.fgate.infishblk", fgate_infishblk, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT,        \
      "optional Fisher block stream (empty = auto aolN_wfsFishBlk)")                               \
    X(".comp.fgate.w_min_out", &fgate_out_w_min, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,         \
      "minimum live Fisher gate weight across modes")                                              \
    X(".comp.fgate.w_lo_med", &fgate_out_w_lo_med, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,       \
      "median live Fisher gate weight on low-order block")                                         \
    X(".comp.fgate.w_hi_med", &fgate_out_w_hi_med, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,       \
      "median live Fisher gate weight on high-order modes")                                        \
    X(".comp.fgate.dt_us", &fgate_out_dt_us, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,             \
      "EMA per-frame Fisher gate compute time [us]")                                               \
    X(".comp.fgate.updates", &fgate_out_updates, FPTYPE_UINT64, 0, FPFLAG_DEFAULT_OUTPUT,          \
      "completed coupled Fisher block matrix solves")                                              \
    X(".comp.latencyhardwfr", &latencyhardwfr, FPTYPE_FLOAT32, 0,                                  \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "hw DM-to-WFS latency [fr]")                         \
    X(".comp.latencysoftwfr", &latencysoftwfr, FPTYPE_FLOAT32, 0,                                  \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "sw latency [frame]")                                \
    X(".comp.dynpsol.enable", &dynpsol_enable, FPTYPE_ONOFF, 0,                                    \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "enable 3D FIR dynamic PSOL")                        \
    X(".comp.dynpsol.kernel", dynpsol_kernel, FPTYPE_FITSFILENAME, 0,                              \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "H_diag/H_mimo FITS kernel")                         \
    X(".comp.dynpsol.reload", &dynpsol_reload, FPTYPE_ONOFF, 0,                                    \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "reload dynamic PSOL kernel")                        \
    X(".comp.dynpsol.mode", &dynpsol_mode, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                \
      "active PSOL mode (0=2tap 1=diag 2=MIMO)")                                                   \
    X(".comp.dynpsol.ntaps", &dynpsol_ntaps, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,              \
      "active dynamic PSOL tap length L")                                                          \
    X(".comp.dynpsol.nmode", &dynpsol_nmode, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,              \
      "active dynamic PSOL modal span")                                                            \
    X(".comp.ogprobe.enable", &ogprobe_enable, FPTYPE_ONOFF, 0,                                    \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "enable online OG DM probe")                         \
    X(".comp.ogprobe.ampl", &ogprobe_ampl, FPTYPE_FLOAT32, 0,                                      \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "online OG probe amplitude")                         \
    X(".comp.ogprobe.start", &ogprobe_start, FPTYPE_UINT32, 0,                                     \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "first mode index probed")                           \
    X(".comp.ogprobe.nbmode", &ogprobe_nbmode, FPTYPE_UINT32, 0,                                   \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "leading modes probed (0=all)")                      \
    X(".comp.ogprobe.stride", &ogprobe_stride, FPTYPE_UINT32, 0,                                   \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "mode stride for sparse probes")                     \
    X(".comp.ogprobe.hold", &ogprobe_hold, FPTYPE_UINT32, 0,                                       \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "frames per probe chip (>=1)")                       \
    X(".comp.ogprobe.seed", &ogprobe_seed, FPTYPE_UINT64, 0, FPFLAG_DEFAULT_INPUT,                 \
      "PRNG seed for Rademacher OG probe")                                                         \
    X(".comp.dmclip.enable", &dmclip_enable, FPTYPE_ONOFF, 0,                                      \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,                                                      \
      "enable DM actuator-stroke anti-windup & clipped-DM PSOL")                                   \
    X(".comp.dmclip.maxstroke", &dmclip_maxstroke, FPTYPE_FLOAT32, 0,                              \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "symmetric DM actuator stroke rail [+/- um]")        \
    X(".comp.dmclip.gain", &dmclip_gain, FPTYPE_FLOAT32, 0,                                        \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "modal anti-windup pullback gain [0..0.85]")         \
    X(".comp.dmclip.psol_gain", &dmclip_psol_gain, FPTYPE_FLOAT32, 0,                              \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,                                                      \
      "PSOL realized-OPD feedback weight when actstream is connected [0..1]")                      \
    X(".comp.dmclip.start", &dmclip_start, FPTYPE_UINT32, 0,                                       \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,                                                      \
      "first mode index pulled back by dmclip (protects low-order/petal modes)")                   \
    X(".comp.dmclip.dmstream", dmclip_dmstream, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT,        \
      "total DM disp stream to monitor (requested OPD)")                                           \
    X(".comp.dmclip.actstream", dmclip_actstream, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT,      \
      "optional realized-OPD stream from dmpreshaper (e.g. dm01actual)")                           \
    X(".comp.dmclip.defstream", dmclip_defstream, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT,      \
      "optional atomic OPD deficit stream from dmpreshaper (e.g. dm01deficit)")                    \
    X(".comp.dmclip.cmstream", dmclip_cmstream, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT,        \
      "DM modal basis cube (def: aolN_CMmodesDM)")                                                 \
    X(".comp.dmclip.clip_frames", &dmclip_clip_frames, FPTYPE_UINT64, 0, FPFLAG_DEFAULT_OUTPUT,    \
      "cumulative frames with >= 1 clipped/deficit DM actuator")                                   \
    X(".comp.dmclip.peak_um", &dmclip_peak_um, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,           \
      "peak |dmstream| actuator command seen [um]")                                                \
    X(".comp.dmclip.peak_deficit_um", &dmclip_peak_deficit_um, FPTYPE_FLOAT32, 0,                  \
      FPFLAG_DEFAULT_OUTPUT, "peak |actstream - dmstream| OPD deficit seen [um]")                  \
    X(".comp.tbuff", &comptbuff, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,          \
      "compute telemetry buffers")                                                                 \
    X(".comp.autolim", &autolim, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,          \
      "automatic modal limits")                                                                    \
    X(".comp.autolimprobegain", &autolimprobegain, FPTYPE_FLOAT32, 0,                              \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "sigma measurement gain")                            \
    X(".comp.autolimsigmafact", &autolimsigmafact, FPTYPE_FLOAT32, 0,                              \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "autolimit sigma clip factor")                       \
    X(".comp.tbuffsize", &tbuffsize, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT, "buffer time size")   \
    X(".auxDMmval.enable", &auxDMmvalenable, FPTYPE_ONOFF, 0,                                      \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "mixing aux DM mode vals")                           \
    X(".auxDMmval.mixfact", &auxDMmvalmixfact, FPTYPE_FLOAT32, 0,                                  \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "mixing mult factor")                                \
    X(".auxDMmval.modulate", &auxDMmvalmodulate, FPTYPE_ONOFF, 0,                                  \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "modulate auxDM temporally")                         \
    X(".auxDMmval.modperiod", &auxDMmvalmodperiod, FPTYPE_FLOAT32, 0,                              \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "auxDM mod period [frame]")                          \
    X(".PF.enable", &enablePF, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,            \
      "enable predictive filter")                                                                  \
    X(".PF.mode", &PF_mode, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,              \
      "PF blend law (0=convex legacy, 1=parallel residual-integrator)")                            \
    X(".PF.NBblock", &PF_NBblock, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,        \
      "nb blocks to wait from")                                                                    \
    X(".PF.maxwaitus", &PF_maxwaitus, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,    \
      "max wait time blks [us]")                                                                   \
    X(".PF.mixcoeff", &PFmixcoeff, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,      \
      "mixing coeff")                                                                              \
    X(".PF.leak", &PFleak, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,              \
      "PF modal leak scale on (1 - mmult) (0=off, 1=match integrator)")                            \
    X(".PF.leak_start", &PFleak_start, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,   \
      "first mode index where PF.leak applies")                                                    \
    X(".PF.mr_enable", &PF_mr_enable, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,     \
      "enable multi-rate trajectory output and exposure-averaged PSOL")                            \
    X(".PF.mr_velgain", &PF_mr_velgain, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, \
      "multi-rate velocity ramp gain multiplier")                                                  \
    X(".PF.mr_substeps", &PF_mr_substeps, FPTYPE_UINT32, 0,                                        \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,                                                      \
      "DM sub-steps per WFS frame (1=ZOH, >1=multi-rate)")                                         \
    X(".PF.mr_pacer_out", &PF_mr_pacer_out, FPTYPE_ONOFF, 0,                                       \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,                                                      \
      "suppress direct outmval write when mvalpacer owns modevalDM")                               \
    X(".PF.timeout_cnt", &PF_timeout_cnt, FPTYPE_UINT64, 0, FPFLAG_DEFAULT_OUTPUT,                 \
      "PF wait timeouts")                                                                          \
    X(".autoloop.enable", &autoloopenable, FPTYPE_ONOFF, 0,                                        \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "autoloop self-test")                                \
    X(".autoloop.sleep", &autoloopsleep, FPTYPE_FLOAT32, 0,                                        \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "loop sleep time")                                   \
    X(".selfRM.enable", &selfRMenable, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,    \
      "start self RM measurement")                                                                 \
    X(".selfRM.NBmode", &selfRMnbmode, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,   \
      "number of mode poked")                                                                      \
    X(".selfRM.pokeampl", &selfRMpokeampl, FPTYPE_FLOAT32, 0,                                      \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "poke amplitude")                                    \
    X(".selfRM.zsize", &selfRMzsize, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,     \
      "nb time steps recorded")                                                                    \
    X(".selfRM.nbiter", &selfRMnbiter, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,   \
      "nb iterations averaged")                                                                    \
    X(".selfRM.nbsettle", &selfRMnbsettlestep, FPTYPE_UINT32, 0,                                   \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "nb loop iter to settle")                            \
    X(".selfRM.saveFITS", &selfRMsaveFITS, FPTYPE_ONOFF, 0,                                        \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "save !selfRM.fits on done")                         \
    X(".testOL.enable", &testOL, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,          \
      "OL reconstruction test")                                                                    \
    X(".testOL.loop", &testOLloop, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,        \
      "run inloop")                                                                                \
    X(".testOL.updategain", &testOLupdategain, FPTYPE_FLOAT32, 0,                                  \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "update gain")                                       \
    X(".testOL.mode", &testOLmode, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,       \
      "mode index")                                                                                \
    X(".testOL.ampl", &testOLampl, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,      \
      "amplitude")                                                                                 \
    X(".testOL.nbsample", &testOLnbsample, FPTYPE_UINT32, 0,                                       \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "number of samples")                                 \
    X(".testOL.cnt", &testOLcnt, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT, "samples count")         \
    X(".offload.enable", &offload, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,        \
      "offload output ON/OFF")                                                                     \
    X(".offload.loopgain", &offloadloopgain, FPTYPE_FLOAT32, 0,                                    \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "offload loop gain")                                 \
    X(".offload.loopmult", &offloadloopmult, FPTYPE_FLOAT32, 0,                                    \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "offload loop mult")                                 \
    X(".offload.looplimit", &offloadlooplimit, FPTYPE_FLOAT32, 0,                                  \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "offload loop limit")                                \
    X(".rec.enable", &recburst, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,           \
      "telemetry burst write")                                                                     \
    X(".rec.mode", &recburst_mode, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,       \
      "mode index")                                                                                \
    X(".rec.nbstep", &recburst_nbsample, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, \
      "number of steps recorded")                                                                  \
    X(".cmodes.enable", &cmodes_enable, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,   \
      "enable decoupled inner CMODES rotation on leading modes (outer streams fixed)")             \
    X(".cmodes.rot_int", &cmodes_rot_int, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, \
      "rotate leaky integrator through Q (OFF = keep outer modalopt integrator, run AR notch)")    \
    X(".cmodes.notch_enable", &cmodes_notch_enable, FPTYPE_ONOFF, 0,                               \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,                                                      \
      "enable selective inner AR(P) narrowband vibration notch with history re-projection")        \
    X(".cmodes.nbmode", &cmodes_nbmode, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT,                    \
      "leading rotated subspace size M_rot (max 256)")                                             \
    X(".cmodes.nbnotch", &cmodes_nbnotch, FPTYPE_UINT32, 0,                                        \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "leading rotated channels eligible for AR notch")    \
    X(".cmodes.notch_order", &cmodes_notch_order, FPTYPE_UINT32, 0,                                \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "AR(P) notch tap depth P (1..128)")                  \
    X(".cmodes.max_notch", &cmodes_max_notch, FPTYPE_FLOAT32, 0,                                   \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "per-mode notch delta safety clamp [um DM]")         \
    X(".cmodes.swaps", &cmodes_swaps, FPTYPE_UINT64, 0, FPFLAG_DEFAULT_OUTPUT,                     \
      "accepted atomic Q-rotation swaps")                                                          \
    X(".cmodes.rejects", &cmodes_rejects, FPTYPE_UINT64, 0, FPFLAG_DEFAULT_OUTPUT,                 \
      "rejected invalid/non-invertible Q or params updates")                                       \
    X(".cmodes.orth_err", &cmodes_orth_err, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,              \
      "last accepted ||A_in A_out - I||_F / sqrt(M)")                                              \
    X(".cmodes.notch_rms", &cmodes_notch_rms, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,            \
      "instantaneous RMS of active rotated AR(P) notch correction [um DM]")

/* ================================================================
 * 6.  COMPUTE WRAPPER
 * ============================================================= */

MILK_PARAMS_DEFINE(modalfilter, FPS_PARAMS);

static MILK_HOT errno_t modalfilter_compute(const MILK_RUNNABLE *self)
{
    IMGID imginWFS = imgid_make_from_fpskey(inmval, dcfpsname, ".inmval");
    resolveIMGID(&imginWFS, ERRMODE_WARN, dcimg, dcnimg);
    if (imginWFS.ID == -1)
    {
        return RETURN_FAILURE;
    }

    uint32_t             NBmode = imginWFS.md[0].size[0];
    IMGID                imgout = stream_connect_create_2Df32(outmval, NBmode, 1);
    const MFILT_INIT_CFG icfg   = {
        .loop_idx         = AOloopindex,
        .use_recgain      = (int) use_recgain,
        .inrecgain        = inrecgain,
        .cmodes_nbmode    = cmodes_nbmode,
        .fgate_infishdiag = fgate_infishdiag,
        .fgate_infishblk  = fgate_infishblk,
        .dmclip_dmstream  = dmclip_dmstream,
        .dmclip_actstream = dmclip_actstream,
        .dmclip_defstream = dmclip_defstream,
        .dmclip_cmstream  = dmclip_cmstream,
        .ogprobe_seed     = ogprobe_seed,
        .selfrm_zsize     = selfRMzsize,
        .tbuffsize        = tbuffsize,
    };
    MFILT_STATE *state = mfilt_core_init(NBmode, &icfg, dcfpsname, dcimg, dcnimg);

    MILK_PROCINFO_INIT(self)
    MILK_PROCINFO_LOOPSTART(self)
    modal_filter_step(processinfo, milk_data.fpsptr, imginWFS.im, imgout.im, state);
    MILK_PROCINFO_END(self)

    mfilt_core_cleanup(state);
    return RETURN_SUCCESS;
}

const MILK_RUNNABLE runnable_AOloopControl_modalfilter = {
    .kind    = MILK_RUNNABLE_FPS,
    .app     = { .fps_name    = "mfilt",
                 .cmdkey      = "modalfilter",
                 .description = "Modal Filtering AO processing",
                 .description_long =
                     "Apply modal filtering, pseudo-open-loop (PSOL) reconstruction, and "
                     "predictive control mixing in a real-time AO control loop." },
    .srcfile = __FILE__,
    MILK_PARAMS_REF(modalfilter),
    .compute = modalfilter_compute,
};
EXPORT_FPSEXEC(cacao, "mfilt", runnable_AOloopControl_modalfilter);
