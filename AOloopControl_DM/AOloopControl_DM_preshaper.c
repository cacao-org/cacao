// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    AOloopControl_DM_preshaper.c
 * @brief   High-rate asynchronous look-ahead DM command pre-shaper
 *
 * Transparent real-time layer inserted immediately before DM hardware (or simulation):
 *   upstream DM command stream (.streamin)  --->  [ dmpreshaper ]  --->  DM output (.streamout)
 *
 * Runs asynchronously at the DM hardware frame rate (.rate_hz or .trigstream) using a
 * look-ahead ring buffer holding future scheduled counter-dynamics corrections generated
 * from each upstream command increment du = u_new - u_prev:
 *
 *   ring[(head + k) % M_ring] += gain * C[k] * du   (k = 0 .. M_hw - 1)
 *   u_out = clip(u_base + ring[head])               (slot M_hw drains cleanly to 0)
 *
 * Supports all five kernel layouts produced by cacao-fpsexec-cacaocc-compdmpreshaper:
 *   - KMODE 0: MIMO modal/subspace (ring stored in modal space [M_ring x N_in])
 *   - KMODE 1: Decoupled SISO modal (diagonal C in modal space [M_ring x N_in])
 *   - KMODE 2: Uniform broadcast SISO (ring stored directly in actuator space [M_ring x N_dm])
 *   - KMODE 3: Per-actuator diagonal SISO ([dmx, dmy, M_buf], actuator-space ring [M_ring x N_dm])
 *   - KMODE 4: Per-actuator spatially-varying local-stencil MIMO ([N_nb, N_dm, M_buf], actuator-space ring)
 *
 * Modular implementation files:
 *   - dm_preshaper_timing.c : CLOCK_MONOTONIC pacing and dual-semaphore watcher threads
 *   - dm_preshaper_kernel.c : MEF kernel loader and continuous-time rate resampler
 *   - dm_preshaper_static.c : S_STAT stencil, differential-stroke/slew limiters & PCG observer
 *   - dm_preshaper_engine.c : look-ahead ring ingest, modal/stencil synthesis & SHM publish
 */

#include <math.h>
#include <pthread.h>
#include <semaphore.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef __linux__
#    include <sys/prctl.h>
#endif

#include "milk_runnable.h"
#include "COREMOD_memory/COREMOD_memory.h"
#include "ImageStreamIO/ImageStruct.h"
#include "processinfo.h"
#include "milk_compiler.h"

#include "AOloopControl_DM/AOloopControl_DM.h"
#include "dm_preshaper_internal.h"

/* ================================================================
 * 1.  LOCAL PARAMETER VARIABLES
 * ============================================================= */

static char     p_streamin[FUNCTION_PARAMETER_STRMAXLEN]       = "dm01cmd";
static char     p_streamout[FUNCTION_PARAMETER_STRMAXLEN]      = "dm01disp";
static char     p_streamactual[FUNCTION_PARAMETER_STRMAXLEN]   = "";
static char     p_streamdeficit[FUNCTION_PARAMETER_STRMAXLEN]  = "";
static char     p_clip_diff_mask[FUNCTION_PARAMETER_STRMAXLEN] = "";
static char     p_kernelfile[FUNCTION_PARAMETER_STRMAXLEN]     = "dm_preshaper.fits";
static char     p_trigstream[FUNCTION_PARAMETER_STRMAXLEN]     = "";
static float    p_rate_hz                                      = 0.0f;
static int64_t  p_trig_sync                                    = 0;
static int64_t  p_freerun                                      = 0;
static uint32_t p_spinus                                       = 60;
static int64_t  p_enable                                       = 1;
static int64_t  p_static_enable                                = 1;
static float    p_gain                                         = 1.0f;
static int64_t  p_clip_enable                                  = 0;
static int64_t  p_clip_prio_dyn                                = 1;
static float    p_clip_min                                     = -10.0f;
static float    p_clip_max                                     = 10.0f;
static float    p_clip_diff_max                                = 0.0f;
static float    p_clip_diff_gap                                = 0.0f;
static float    p_clip_slew_max                                = 0.0f;
static uint32_t p_obs_maxiter                                  = 24;
static float    p_obs_tol                                      = 1.0e-4f;

static float    o_rate_hz          = 0.0f;
static uint64_t o_in_cnt           = 0;
static uint64_t o_out_cnt          = 0;
static float    o_peak_corr        = 0.0f;
static uint64_t o_clip_cnt         = 0;
static uint64_t o_sat_act_cnt      = 0;
static uint64_t o_sat_frames       = 0;
static uint64_t o_diff_clip_frames = 0;
static float    o_peak_deficit_um  = 0.0f;
static uint32_t o_obs_iters        = 0;

#define FPS_PARAMS_DMPRESHAPER(X)                                                                  \
    X(".streamin", p_streamin, FPTYPE_STREAMNAME, 1, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,      \
      "input unshaped DM command stream (float32, optical surface um)")                            \
    X(".streamout", p_streamout, FPTYPE_STREAMNAME, 1, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,    \
      "output high-rate shaped DM command stream (float32, hardware force/DAC units)")             \
    X(".streamactual", p_streamactual, FPTYPE_STREAMNAME, 0,                                       \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                     \
      "optional realized-OPD feedback stream (dm01actual, float32, empty = disabled)")             \
    X(".streamdeficit", p_streamdeficit, FPTYPE_STREAMNAME, 0,                                     \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                     \
      "optional atomic OPD deficit stream (dm01actual - streamin, float32, empty = disabled)")     \
    X(".kernelfile", p_kernelfile, FPTYPE_FITSFILENAME, 1,                                         \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT, "pre-shaper MEF kernel FITS file")                  \
    X(".trigstream", p_trigstream, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,  \
      "optional hardware clock stream for lockstep ticking")                                       \
    X(".trig_sync", &p_trig_sync, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,         \
      "ON: latch streamin strictly on trigstream clock edges (full tap-0 hold under oversample)")  \
    X(".rate_hz", &p_rate_hz, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,          \
      "DM output rate [Hz] (<= 0 = inherit 1/DT_SEC from kernel)")                                 \
    X(".freerun", &p_freerun, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,            \
      "OFF: zero-latency idle-wake + high-rate drain | ON: strict free-running clock")             \
    X(".spinus", &p_spinus, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,             \
      "final busy-wait threshold [us] after clock_nanosleep")                                      \
    X(".enable", &p_enable, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,               \
      "live master enable (OFF = zero-overhead pass-through bypass)")                              \
    X(".static_enable", &p_static_enable, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, \
      "live static OPD->force stencil S_STAT enable (when S_STAT extension is present)")           \
    X(".gain", &p_gain, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,                 \
      "live dynamic pre-shaping strength blend (0.0 = static-only/bypass, 1.0 = full)")            \
    X(".clip_enable", &p_clip_enable, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,     \
      "enable hardware DAC stroke clamping on streamout")                                          \
    X(".clip_prio_dyn", &p_clip_prio_dyn, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, \
      "two-stage rail limiter: throttle dynamic pulse before sacrificing static figure")           \
    X(".clip_min", &p_clip_min, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,         \
      "minimum allowed output actuator command")                                                   \
    X(".clip_max", &p_clip_max, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,         \
      "maximum allowed output actuator command")                                                   \
    X(".clip_diff_max", &p_clip_diff_max, FPTYPE_FLOAT32, 0,                                       \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,                                                      \
      "max inter-actuator surface step [um] between active 4-neighbors (0 = disabled)")            \
    X(".clip_diff_gap", &p_clip_diff_gap, FPTYPE_FLOAT32, 0,                                       \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,                                                      \
      "max inter-actuator step [um] across spider/rim gap outside clip_diff_mask (0 = 2*max)")     \
    X(".clip_diff_mask", p_clip_diff_mask, FPTYPE_STREAMNAME, 0,                                   \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                     \
      "optional 2D float32 mask stream (>0.5 = petal interior) for clip_diff_max")                 \
    X(".clip_slew_max", &p_clip_slew_max, FPTYPE_FLOAT32, 0,                                       \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,                                                      \
      "max per-tick actuator OPD step [um] before S_STAT+C_dyn (0 = disabled)")                    \
    X(".obs_maxiter", &p_obs_maxiter, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,    \
      "max warm-started Jacobi-PCG iterations for dm01actual observer (0 = bypass)")               \
    X(".obs_tol", &p_obs_tol, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,           \
      "relative residual tolerance for dm01actual Jacobi-PCG observer")                            \
    X(".out.rate_hz", &o_rate_hz, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                        \
      "effective high-rate DM pre-shaper tick rate [Hz]")                                          \
    X(".out.in_cnt", &o_in_cnt, FPTYPE_UINT64, 0, FPFLAG_DEFAULT_OUTPUT,                           \
      "upstream command updates ingested")                                                         \
    X(".out.out_cnt", &o_out_cnt, FPTYPE_UINT64, 0, FPFLAG_DEFAULT_OUTPUT,                         \
      "high-rate shaped DM frames published")                                                      \
    X(".out.peak_corr", &o_peak_corr, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                    \
      "peak |u_shaped - f_eq| dynamic correction seen")                                            \
    X(".out.clip_cnt", &o_clip_cnt, FPTYPE_UINT64, 0, FPFLAG_DEFAULT_OUTPUT,                       \
      "cumulative clipped actuator samples")                                                       \
    X(".out.sat_act_cnt", &o_sat_act_cnt, FPTYPE_UINT64, 0, FPFLAG_DEFAULT_OUTPUT,                 \
      "static-saturated actuator count on latest tick")                                            \
    X(".out.sat_frames", &o_sat_frames, FPTYPE_UINT64, 0, FPFLAG_DEFAULT_OUTPUT,                   \
      "cumulative ticks with static rail saturation")                                              \
    X(".out.diff_clip_frames", &o_diff_clip_frames, FPTYPE_UINT64, 0, FPFLAG_DEFAULT_OUTPUT,       \
      "cumulative ticks with inter-actuator stroke limiting")                                      \
    X(".out.peak_deficit_um", &o_peak_deficit_um, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,        \
      "peak |dm01actual - streamin| OPD deficit seen [um surface]")                                \
    X(".out.obs_iters", &o_obs_iters, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                     \
      "Jacobi-PCG observer iterations taken on latest tick")

MILK_PARAMS_DEFINE(dmpreshaper, FPS_PARAMS_DMPRESHAPER);

/* ================================================================
 * 2.  CONTEXT LIFECYCLE & FPS SYNC HELPERS
 * ============================================================= */

static void dmps_sync_cfg(DMPS_CTX *ctx)
{
    ctx->cfg.enable        = (p_enable != 0);
    ctx->cfg.static_enable = (p_static_enable != 0);
    ctx->cfg.gain          = p_gain;
    ctx->cfg.clip_enable   = (p_clip_enable != 0);
    ctx->cfg.clip_prio_dyn = (p_clip_prio_dyn != 0);
    ctx->cfg.clip_min      = p_clip_min;
    ctx->cfg.clip_max      = p_clip_max;
    ctx->cfg.clip_diff_max = p_clip_diff_max;
    ctx->cfg.clip_diff_gap = p_clip_diff_gap;
    ctx->cfg.clip_slew_max = p_clip_slew_max;
    ctx->cfg.obs_maxiter   = p_obs_maxiter;
    ctx->cfg.obs_tol       = p_obs_tol;
    strncpy(ctx->cfg.clip_diff_mask, p_clip_diff_mask, sizeof(ctx->cfg.clip_diff_mask) - 1u);
    ctx->cfg.clip_diff_mask[sizeof(ctx->cfg.clip_diff_mask) - 1u] = '\0';
}

static void dmps_push_telemetry(const DMPS_CTX *ctx, float eff_rate_hz)
{
    o_rate_hz          = eff_rate_hz;
    o_in_cnt           = ctx->in_cnt;
    o_out_cnt          = ctx->out_cnt;
    o_peak_corr        = ctx->peak_corr;
    o_clip_cnt         = ctx->clip_cnt;
    o_sat_act_cnt      = ctx->sat_act_cnt;
    o_sat_frames       = ctx->sat_frames;
    o_diff_clip_frames = ctx->diff_clip_frames;
    o_peak_deficit_um  = ctx->peak_deficit_um;
    o_obs_iters        = ctx->obs_iters;
    fpsresync_modvar_to_fps(dcfpsptr, dcfpsbindings, dcfpsnbindings);
}

static int dmps_connect_out_stream(const char *name,
                                   const char *label,
                                   uint32_t    dmx,
                                   uint32_t    dmy,
                                   uint64_t    n_dm,
                                   IMGID      *out_img)
{
    *out_img = imgid_make_from_name(name);
    resolveIMGID(out_img, ERRMODE_NULL, dcimg, dcnimg);
    if (out_img->ID == -1)
    {
        uint32_t sz[2] = { dmx, dmy };
        create_image_ID(name, 2, sz, _DATATYPE_FLOAT, 1, 10, 0, NULL);
        *out_img = imgid_make_from_name(name);
        resolveIMGID(out_img, ERRMODE_WARN, dcimg, dcnimg);
        if (out_img->ID == -1)
        {
            fprintf(stderr, "dmpreshaper: failed to create %s '%s'\n", label, name);
            return -1;
        }
    }
    if (out_img->md->datatype != _DATATYPE_FLOAT ||
        (uint64_t) out_img->md->size[0] *
                ((out_img->md->naxis >= 2) ? out_img->md->size[1] : 1u) !=
            n_dm)
    {
        fprintf(stderr, "dmpreshaper: %s '%s' shape/type mismatch\n", label, name);
        return -1;
    }
    return 0;
}

static void dmps_free_ctx_buffers(DMPS_CTX *ctx)
{
    free(ctx->diff_mask);
    free(ctx->row_nz);
    free(ctx->r_cur);
    free(ctx->ring);
    free(ctx->dc);
    free(ctx->obs_ap);
    free(ctx->obs_p);
    free(ctx->obs_z);
    free(ctx->obs_r);
    free(ctx->w_actual);
    free(ctx->f_eq_act);
    free(ctx->u_out);
    free(ctx->du);
    free(ctx->u_prev);
    free(ctx->u_base);
    free(ctx->w_slew);
    free(ctx->w_feas);
    free(ctx->w_stat_feas);
    free(ctx->w_des);
    free(ctx->c_hw);
    dmps_kernel_free(&ctx->kern);
}

static int dmps_alloc_ctx_buffers(DMPS_CTX *ctx)
{
    const size_t slot_len = (ctx->kern.kmode >= 2u) ? (size_t) ctx->n_dm : (size_t) ctx->kern.n_in;
    ctx->w_des            = (float *) calloc(ctx->n_dm, sizeof(float));
    ctx->w_stat_feas      = (float *) calloc(ctx->n_dm, sizeof(float));
    ctx->w_feas           = (float *) calloc(ctx->n_dm, sizeof(float));
    ctx->w_slew           = (float *) calloc(ctx->n_dm, sizeof(float));
    ctx->u_base           = (float *) calloc(ctx->n_dm, sizeof(float));
    ctx->u_prev           = (float *) calloc(ctx->n_dm, sizeof(float));
    ctx->du               = (float *) calloc(ctx->n_dm, sizeof(float));
    ctx->u_out            = (float *) calloc(ctx->n_dm, sizeof(float));
    ctx->f_eq_act         = (float *) calloc(ctx->n_dm, sizeof(float));
    ctx->w_actual         = (float *) calloc(ctx->n_dm, sizeof(float));
    ctx->obs_r            = (float *) calloc(ctx->n_dm, sizeof(float));
    ctx->obs_z            = (float *) calloc(ctx->n_dm, sizeof(float));
    ctx->obs_p            = (float *) calloc(ctx->n_dm, sizeof(float));
    ctx->obs_ap           = (float *) calloc(ctx->n_dm, sizeof(float));
    ctx->dc               = (float *) calloc(ctx->kern.n_in, sizeof(float));
    ctx->ring             = (float *) calloc((size_t) ctx->m_ring * slot_len, sizeof(float));
    ctx->r_cur            = (float *) calloc(slot_len, sizeof(float));
    ctx->row_nz           = (uint8_t *) calloc(ctx->dmy, sizeof(uint8_t));
    ctx->diff_mask        = (uint8_t *) calloc(ctx->n_dm, sizeof(uint8_t));

    if (!ctx->w_des || !ctx->w_stat_feas || !ctx->w_feas || !ctx->w_slew || !ctx->u_base ||
        !ctx->u_prev || !ctx->du || !ctx->u_out || !ctx->f_eq_act || !ctx->w_actual ||
        !ctx->obs_r || !ctx->obs_z || !ctx->obs_p || !ctx->obs_ap || !ctx->dc || !ctx->ring ||
        !ctx->r_cur || !ctx->row_nz || !ctx->diff_mask)
    {
        dmps_free_ctx_buffers(ctx);
        return -1;
    }
    return 0;
}

/* ================================================================
 * 3.  RUNNABLE ENTRY POINT
 * ============================================================= */

static MILK_HOT errno_t dmpreshaper_compute(const MILK_RUNNABLE *self)
{
    DEBUG_TRACE_FSTART();

    if (dcfpsptr != NULL)
    {
        fpsresync_fps_to_modvar(dcfpsptr, dcfpsbindings, dcfpsnbindings, 1);
    }

#if defined(__linux__) && defined(PR_SET_TIMERSLACK)
    (void) prctl(PR_SET_TIMERSLACK, 1000UL, 0, 0, 0);
#endif

    if (p_streamin[0] == '\0' || p_streamout[0] == '\0' || p_kernelfile[0] == '\0')
    {
        fprintf(stderr, "dmpreshaper: .streamin, .streamout, and .kernelfile are required\n");
        return RETURN_FAILURE;
    }

    DMPS_CTX ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.img_in.ID      = -1;
    ctx.img_out.ID     = -1;
    ctx.img_actual.ID  = -1;
    ctx.img_deficit.ID = -1;
    ctx.img_trig.ID    = -1;
    ctx.img_dmask.ID   = -1;
    ctx.sem_in         = -1;
    ctx.sem_trig       = -1;
    dmps_sync_cfg(&ctx);
    ctx.prev_enable = ctx.cfg.enable;

    /* 1. Load pre-shaper kernel MEF */
    if (dmps_load_kernel(p_kernelfile, &ctx.kern) != 0)
    {
        return RETURN_FAILURE;
    }
    ctx.prev_static_enable = (ctx.cfg.enable && ctx.cfg.static_enable && ctx.kern.has_s_stat);

    /* 2. Connect to streamin */
    ctx.img_in = imgid_make_from_name(p_streamin);
    resolveIMGID(&ctx.img_in, ERRMODE_WARN, dcimg, dcnimg);
    if (ctx.img_in.ID == -1)
    {
        fprintf(stderr, "dmpreshaper: cannot resolve streamin '%s'\n", p_streamin);
        dmps_kernel_free(&ctx.kern);
        return RETURN_FAILURE;
    }
    if (ctx.img_in.md->datatype != _DATATYPE_FLOAT)
    {
        fprintf(stderr, "dmpreshaper: streamin '%s' must be float32\n", p_streamin);
        dmps_kernel_free(&ctx.kern);
        return RETURN_FAILURE;
    }

    ctx.dmx  = ctx.img_in.md->size[0];
    ctx.dmy  = (ctx.img_in.md->naxis >= 2) ? ctx.img_in.md->size[1] : 1u;
    ctx.n_dm = (uint64_t) ctx.dmx * ctx.dmy;

    if (ctx.kern.kmode != 2u && (ctx.dmx != ctx.kern.dmx || ctx.dmy != ctx.kern.dmy))
    {
        fprintf(stderr, "dmpreshaper: streamin (%ux%u) does not match kernel DM (%ux%u)\n", ctx.dmx,
                ctx.dmy, ctx.kern.dmx, ctx.kern.dmy);
        dmps_kernel_free(&ctx.kern);
        return RETURN_FAILURE;
    }

    /* 3. Connect to (or create) streamout and optional streamactual / streamdeficit */
    if (dmps_connect_out_stream(p_streamout, "streamout", ctx.dmx, ctx.dmy, ctx.n_dm,
                                &ctx.img_out) != 0)
    {
        dmps_kernel_free(&ctx.kern);
        return RETURN_FAILURE;
    }
    if (p_streamactual[0] != '\0' && strcmp(p_streamactual, "none") != 0 &&
        strcmp(p_streamactual, "null") != 0)
    {
        if (dmps_connect_out_stream(p_streamactual, "streamactual", ctx.dmx, ctx.dmy, ctx.n_dm,
                                    &ctx.img_actual) != 0)
        {
            dmps_kernel_free(&ctx.kern);
            return RETURN_FAILURE;
        }
        ctx.use_actual = 1;
    }
    if (p_streamdeficit[0] != '\0' && strcmp(p_streamdeficit, "none") != 0 &&
        strcmp(p_streamdeficit, "null") != 0)
    {
        if (dmps_connect_out_stream(p_streamdeficit, "streamdeficit", ctx.dmx, ctx.dmy, ctx.n_dm,
                                    &ctx.img_deficit) != 0)
        {
            dmps_kernel_free(&ctx.kern);
            return RETURN_FAILURE;
        }
        ctx.use_deficit = 1;
    }

    /* 4. Optional hardware trigger stream */
    if (p_trigstream[0] != '\0' && strcmp(p_trigstream, "none") != 0 &&
        strcmp(p_trigstream, "null") != 0)
    {
        ctx.img_trig = imgid_make_from_name(p_trigstream);
        resolveIMGID(&ctx.img_trig, ERRMODE_WARN, dcimg, dcnimg);
        if (ctx.img_trig.ID == -1)
        {
            fprintf(stderr, "dmpreshaper: cannot resolve trigstream '%s'\n", p_trigstream);
            dmps_kernel_free(&ctx.kern);
            return RETURN_FAILURE;
        }
        ctx.use_trig = 1;
    }

    /* 5. Determine DM hardware tick rate and resample kernel if needed */
    const double   dt_hw_s  = (p_rate_hz > 0.1f) ? (1.0 / (double) p_rate_hz) : ctx.kern.dt_kern_s;
    const uint64_t dt_hw_ns = (uint64_t) llround(dt_hw_s * 1.0e9);
    if (dmps_resample_kernel(&ctx.kern, dt_hw_s, &ctx.c_hw, &ctx.m_hw) != 0)
    {
        dmps_kernel_free(&ctx.kern);
        return RETURN_FAILURE;
    }
    ctx.m_ring = ctx.m_hw + 1u;

    /* 6. Allocate real-time working buffers & look-ahead ring */
    if (dmps_alloc_ctx_buffers(&ctx) != 0)
    {
        return RETURN_FAILURE;
    }

    /* Sync initial state cleanly to current streamin without firing a startup transient */
    memcpy(ctx.w_des, ctx.img_in.im->array.F, sizeof(float) * ctx.n_dm);
    dmps_refresh_static_base(&ctx, ctx.prev_static_enable, 0);
    memcpy(ctx.u_prev, ctx.u_base, sizeof(float) * ctx.n_dm);
    ctx.last_in_cnt0 = ctx.img_in.md->cnt0;

    ctx.sem_in = ImageStreamIO_getsemwaitindex(ctx.img_in.im, -1);
    if (ctx.sem_in < 0)
    {
        ctx.sem_in = 0;
    }
    ImageStreamIO_semflush(ctx.img_in.im, ctx.sem_in);

    if (ctx.use_trig)
    {
        ctx.sem_trig = ImageStreamIO_getsemwaitindex(ctx.img_trig.im, -1);
        if (ctx.sem_trig < 0)
        {
            ctx.sem_trig = 0;
        }
        ImageStreamIO_semflush(ctx.img_trig.im, ctx.sem_trig);
    }

    const float eff_rate_hz = (float) (1.0 / dt_hw_s);
    o_rate_hz               = eff_rate_hz;
    if (dcfpsptr != NULL)
    {
        fpsresync_modvar_to_fps(dcfpsptr, dcfpsbindings, dcfpsnbindings);
    }

    MILK_PROCINFO_INIT(self);
    if (processinfo != NULL)
    {
        processinfo_WriteMessage_fmt(processinfo,
                                     "KMODE=%u SSTAT=%d rate=%.0fHz M_hw=%u (%s -> %s%s%s)",
                                     ctx.kern.kmode, ctx.kern.has_s_stat, 1.0 / dt_hw_s, ctx.m_hw,
                                     p_streamin, p_streamout, ctx.use_actual ? " | " : "",
                                     ctx.use_actual ? p_streamactual : "");
    }

    /* Emit initial settled state so downstream consumers see streamout/actual alive immediately */
    dmps_publish_out(&ctx, ctx.u_base, NULL, ctx.cfg.clip_enable, ctx.prev_static_enable, 1);

    /* Dual-wake semaphore watchers for lockstep trigstream mode so mid-tick streamin updates
     * refresh streamout immediately (tap 0 into r_cur, taps 1..M-1 into ring) with zero extra
     * frame latency while preserving strictly 1 trigstream-paced cnt0 tick per hardware step. */
    sem_t            wake_sem;
    volatile int     watch_stop   = 0;
    volatile int     trig_pending = 0;
    volatile int     in_pending   = 0;
    pthread_t        th_trig;
    pthread_t        th_in;
    int              watchers_on = 0;
    DMPS_SEM_WATCHER w_trig;
    DMPS_SEM_WATCHER w_in;

    if (ctx.use_trig && sem_init(&wake_sem, 0, 0) == 0)
    {
        w_trig.im         = ctx.img_trig.im;
        w_trig.sem_idx    = ctx.sem_trig;
        w_trig.is_counter = 1;
        w_trig.stop_flag  = &watch_stop;
        w_trig.pending    = &trig_pending;
        w_trig.wake_sem   = &wake_sem;
        w_trig.pinfo      = processinfo;

        w_in.im         = ctx.img_in.im;
        w_in.sem_idx    = ctx.sem_in;
        w_in.is_counter = 0;
        w_in.stop_flag  = &watch_stop;
        w_in.pending    = &in_pending;
        w_in.wake_sem   = &wake_sem;
        w_in.pinfo      = processinfo;

        if (pthread_create(&th_trig, NULL, dmps_sem_watcher_fn, &w_trig) == 0)
        {
            if (pthread_create(&th_in, NULL, dmps_sem_watcher_fn, &w_in) == 0)
            {
                watchers_on = 1;
            }
            else
            {
                __atomic_store_n(&watch_stop, 1, __ATOMIC_RELEASE);
                pthread_join(th_trig, NULL);
                sem_destroy(&wake_sem);
            }
        }
        else
        {
            sem_destroy(&wake_sem);
        }
    }

    uint64_t next_tick_ns  = dmps_now_ns() + dt_hw_ns;
    uint64_t resync_ticker = 0;

    MILK_PROCINFO_LOOPSTART(self);
    {
        /* Resync live WRITERUN params (.enable, .static_enable, .gain, .clip_*) & telemetry */
        if (((resync_ticker++ & 15ULL) == 0ULL || ctx.active_rem == 0u) && dcfpsptr != NULL)
        {
            fpsresync_fps_to_modvar(dcfpsptr, dcfpsbindings, dcfpsnbindings, 1);
            dmps_sync_cfg(&ctx);
            dmps_push_telemetry(&ctx, eff_rate_hz);
        }

        if (ctx.use_trig)
        {
            if (watchers_on)
            {
                if (__atomic_load_n(&trig_pending, __ATOMIC_ACQUIRE) == 0 &&
                    __atomic_load_n(&in_pending, __ATOMIC_ACQUIRE) == 0)
                {
                    int wrc = dmps_wake_wait_ms(&wake_sem, 100ULL, processinfo);
                    if (wrc == -2 || dmps_exit_requested(processinfo))
                    {
                        break;
                    }
                }
                int n_trig = __atomic_exchange_n(&trig_pending, 0, __ATOMIC_ACQ_REL);
                if (n_trig > 0)
                {
                    for (int t = 0; t < n_trig; t++)
                    {
                        (void) dmps_ingest_input(&ctx, 0);
                        dmps_emit_tick(&ctx);
                    }
                }
                else if (__atomic_exchange_n(&in_pending, 0, __ATOMIC_ACQ_REL))
                {
                    if (!p_trig_sync && dmps_ingest_input(&ctx, 1))
                    {
                        dmps_render_rcur(&ctx, 0);
                    }
                }
            }
            else
            {
                int wrc = dmps_semwait_ms(ctx.img_trig.im, ctx.sem_trig, 100ULL, processinfo);
                if (wrc == -2 || dmps_exit_requested(processinfo))
                {
                    break;
                }
                if (wrc == 0)
                {
                    (void) dmps_ingest_input(&ctx, 0);
                    dmps_emit_tick(&ctx);
                }
            }
        }
        else if (ctx.active_rem == 0u && !ctx.slew_pending && !p_freerun)
        {
            /* Idle: zero-latency semaphore wake on streamin */
            int got = dmps_ingest_input(&ctx, 0);
            if (!got)
            {
                int wrc = dmps_semwait_ms(ctx.img_in.im, ctx.sem_in, 50ULL, processinfo);
                if (wrc == -2 || dmps_exit_requested(processinfo))
                {
                    break;
                }
                got = dmps_ingest_input(&ctx, 0);
            }
            if (got)
            {
                ImageStreamIO_semflush(ctx.img_in.im, ctx.sem_in);
                uint64_t t0  = dmps_now_ns();
                dmps_emit_tick(&ctx);
                next_tick_ns = t0 + dt_hw_ns;
            }
        }
        else
        {
            /* Active look-ahead draining (or freerun): strict high-rate wall-clock pacing */
            dmps_sleep_until_ns(next_tick_ns, p_spinus, processinfo);
            if (dmps_exit_requested(processinfo))
            {
                break;
            }
            if (dmps_ingest_input(&ctx, 0))
            {
                ImageStreamIO_semflush(ctx.img_in.im, ctx.sem_in);
            }
            dmps_emit_tick(&ctx);

            next_tick_ns += dt_hw_ns;
            uint64_t now  = dmps_now_ns();
            if (next_tick_ns + dt_hw_ns < now)
            {
                next_tick_ns = now + dt_hw_ns;
            }
        }
    }
    MILK_PROCINFO_END(self);

    if (watchers_on)
    {
        __atomic_store_n(&watch_stop, 1, __ATOMIC_RELEASE);
        pthread_join(th_trig, NULL);
        pthread_join(th_in, NULL);
        sem_destroy(&wake_sem);
    }

    /* Safe shutdown: flush look-ahead spikes and leave DM on exact settled u_base */
    dmps_clear_ring(&ctx);
    dmps_publish_out(&ctx, ctx.u_base, NULL, ctx.cfg.clip_enable,
                     (ctx.cfg.enable && ctx.cfg.static_enable && ctx.kern.has_s_stat), 1);

    if (dcfpsptr != NULL)
    {
        dmps_push_telemetry(&ctx, eff_rate_hz);
    }

    dmps_free_ctx_buffers(&ctx);

    DEBUG_TRACE_FEXIT();
    return RETURN_SUCCESS;
}

const MILK_RUNNABLE runnable_AOloopControl_DM_preshaper = {
    .kind = MILK_RUNNABLE_FPS,
    .app = {
        .fps_name         = "dmpreshaper",
        .cmdkey           = "dmpreshaper",
        .description      = "High-rate asynchronous look-ahead DM command pre-shaper",
        .description_long = "Transparent real-time look-ahead pre-shaper layer placed before DM "
                            "hardware. Runs asynchronously at DM hardware rate using a calibrated "
                            "3D RM kernel (cacaocc-compdmpreshaper) to shorten rise time and "
                            "suppress overshoot and mechanical plate waves.",
    },
    .srcfile = __FILE__,
    MILK_PARAMS_REF(dmpreshaper),
    .compute = dmpreshaper_compute,
};

EXPORT_FPSEXEC(cacao, "dmpreshaper", runnable_AOloopControl_DM_preshaper);
