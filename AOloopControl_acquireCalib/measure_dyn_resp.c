// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    measure_dyn_resp.c
 * @brief   Acquire raw 3D spatiotemporal linear response matrix (mode_out x mode_in x time)
 *
 * Acquires the exposure-integrated dynamic step response between an input perturbation stream
 * (e.g. DM command channel) and an output sensor stream (e.g. WFS pixels or modal stream) at
 * fixed camera frame rate and exposure time by varying the sub-frame time offset between DM
 * pokes and WFS acquisition (stroboscopic sampling, generalizing mlat to arbitrary mode cubes).
 *
 * Output layout follows CACAO's 3D selfRM convention:
 *   FITS axes: [NAXIS1 = N_out, NAXIS2 = N_in, NAXIS3 = N_t] (float32)
 *   C memory:  acc[((size_t) t * N_in + m_in) * N_out + m_out]
 */

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef __linux__
#    include <sys/prctl.h>
#endif

#include "measure_dyn_resp_internal.h"
#include "AOloopControl_acquireCalib.h"

/* ================================================================
 * 1.  LOCAL PARAMETER VARIABLES
 * ============================================================= */

static char     p_streamin[FUNCTION_PARAMETER_STRMAXLEN]   = "";
static char     p_streamout[FUNCTION_PARAMETER_STRMAXLEN]  = "";
static char     p_inmodes[FUNCTION_PARAMETER_STRMAXLEN]    = "";
static char     p_outmask[FUNCTION_PARAMETER_STRMAXLEN]    = "";
static char     p_trigstream[FUNCTION_PARAMETER_STRMAXLEN] = "";
static char     p_outcube[FUNCTION_PARAMETER_STRMAXLEN]    = "resp3D.fits";
static char     p_outdir[FUNCTION_PARAMETER_STRMAXLEN]     = "";
static float    p_ampl                                     = 0.01f;
static int64_t  p_normalize                                = 0;
static float    p_wfsfrequ                                 = 0.0f;
static float    p_frameratewait                            = 1.0f;
static uint32_t p_nbsubfr                                  = 8;
static uint32_t p_nbrespfr                                 = 16;
static uint32_t p_nbprefr                                  = 2;
static uint32_t p_nbsettlefr                               = 2;
static uint32_t p_nbcycle                                  = 1;
static uint32_t p_spinus                                   = 60;
static uint32_t p_pokemode                                 = 0;
static uint32_t p_phaseorder                               = 0;
static int64_t  p_saveall                                  = 0;

static float    o_framerateHz    = 0.0f;
static float    o_dt_us          = 0.0f;
static float    o_jitter_us      = 0.0f;
static uint64_t o_dropped_frames = 0;
static float    o_progress_pct   = 0.0f;

#define FPS_PARAMS_MEASDYNRESP(X)                                                                  \
    X(".streamin", p_streamin, FPTYPE_STREAMNAME, 1, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,      \
      "input (DM/perturbation) stream")                                                            \
    X(".streamout", p_streamout, FPTYPE_STREAMNAME, 1, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,    \
      "output (WFS/sensed) stream")                                                                \
    X(".inmodes", p_inmodes, FPTYPE_FITSFILENAME, 1, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,      \
      "input poke modes 3D FITS [dmx, dmy, N_in]")                                                 \
    X(".outcube", p_outcube, FPTYPE_FITSFILENAME, 1, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,      \
      "output 3D response FITS [N_out, N_in, N_t]")                                                \
    X(".outmask", p_outmask, FPTYPE_FITSFILENAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,      \
      "optional 2D FITS mask for streamout pixels")                                                \
    X(".trigstream", p_trigstream, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,  \
      "optional fast clock stream for lockstep sub-frame stepping")                                \
    X(".outdir", p_outdir, FPTYPE_DIRNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,             \
      "optional output dir for aux files (empty = beside outcube)")                                \
    X(".ampl", &p_ampl, FPTYPE_FLOAT32, 1, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                \
      "poke amplitude [streamin units]")                                                           \
    X(".normalize", &p_normalize, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,        \
      "normalize each streamout frame by its sum")                                                 \
    X(".timing.WFSfrequ", &p_wfsfrequ, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT, \
      "known WFS frame rate [Hz] (0 = auto-measure)")                                              \
    X(".timing.frameratewait", &p_frameratewait, FPTYPE_FLOAT32, 0,                                \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT, "startup frame-rate measurement duration [s]")      \
    X(".timing.NBsubfr", &p_nbsubfr, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,    \
      "sub-frame phase offsets per WFS frame")                                                     \
    X(".timing.NBrespfr", &p_nbrespfr, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,  \
      "post-poke response window [WFS frames]")                                                    \
    X(".timing.NBprefr", &p_nbprefr, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,    \
      "pre-poke baseline frames averaged")                                                         \
    X(".timing.NBsettlefr", &p_nbsettlefr, FPTYPE_UINT32, 0,                                       \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT, "extra settle frames per segment")                  \
    X(".timing.NBcycle", &p_nbcycle, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,    \
      "outer averaging cycles per run")                                                            \
    X(".timing.spinus", &p_spinus, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,      \
      "final busy-wait threshold [us] after clock_nanosleep")                                      \
    X(".pokemode", &p_pokemode, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,         \
      "0: 0->+a->0->-a->0 | 1: +a<->-a | 2: 0->+a->0")                                             \
    X(".phaseorder", &p_phaseorder, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,     \
      "0: bit-reversed | 1: sequential | 2: random")                                               \
    X(".saveALL", &p_saveall, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,            \
      "save asymmetry cube and detailed metadata")                                                 \
    X(".out.framerateHz", &o_framerateHz, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                \
      "measured/effective WFS frame rate [Hz]")                                                    \
    X(".out.dt_us", &o_dt_us, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                            \
      "effective time-bin resolution [us]")                                                        \
    X(".out.jitter_us", &o_jitter_us, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                    \
      "measured poke timing RMS jitter [us]")                                                      \
    X(".out.dropped_frames", &o_dropped_frames, FPTYPE_UINT64, 0, FPFLAG_DEFAULT_OUTPUT,           \
      "detected dropped WFS frames")                                                               \
    X(".out.progress_pct", &o_progress_pct, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,              \
      "acquisition progress [%]")

MILK_PARAMS_DEFINE(cacaoac_measdynresp, FPS_PARAMS_MEASDYNRESP);

/* ================================================================
 * 2.  RUNNABLE ENTRY POINT
 * ============================================================= */

static MILK_HOT errno_t measdynresp_compute(const MILK_RUNNABLE *self)
{
    DEBUG_TRACE_FSTART();

    if (dcfpsptr != NULL)
    {
        fpsresync_fps_to_modvar(dcfpsptr, dcfpsbindings, dcfpsnbindings, 1);
    }

#if defined(__linux__) && defined(PR_SET_TIMERSLACK)
    /* Tighten kernel hrtimer slack to 1 us for accurate sub-frame poke scheduling */
    (void) prctl(PR_SET_TIMERSLACK, 1000UL, 0, 0, 0);
#endif

    if (p_streamin[0] == '\0' || p_streamout[0] == '\0' || p_inmodes[0] == '\0')
    {
        fprintf(stderr, "measdynresp: .streamin, .streamout, and .inmodes are required\n");
        return RETURN_FAILURE;
    }

    MDR_CTX ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.imgin.ID   = -1;
    ctx.imgout.ID  = -1;
    ctx.imgtrig.ID = -1;
    ctx.sem_out    = -1;
    ctx.sem_trig   = -1;
    ctx.rng_state  = 0x243F6A8885A308D3ULL;

    /* 1. Connect to streamin (DM) and streamout (WFS) */
    ctx.imgin = imgid_make_from_name(p_streamin);
    resolveIMGID(&ctx.imgin, ERRMODE_WARN, dcimg, dcnimg);
    if (ctx.imgin.ID == -1)
    {
        fprintf(stderr, "measdynresp: cannot resolve streamin '%s'\n", p_streamin);
        return RETURN_FAILURE;
    }
    if (ctx.imgin.md->datatype != _DATATYPE_FLOAT)
    {
        fprintf(stderr, "measdynresp: streamin '%s' must be float32\n", p_streamin);
        return RETURN_FAILURE;
    }

    ctx.imgout = imgid_make_from_name(p_streamout);
    resolveIMGID(&ctx.imgout, ERRMODE_WARN, dcimg, dcnimg);
    if (ctx.imgout.ID == -1)
    {
        fprintf(stderr, "measdynresp: cannot resolve streamout '%s'\n", p_streamout);
        return RETURN_FAILURE;
    }

    if (p_trigstream[0] != '\0' && strcmp(p_trigstream, "none") != 0 &&
        strcmp(p_trigstream, "null") != 0)
    {
        ctx.imgtrig = imgid_make_from_name(p_trigstream);
        resolveIMGID(&ctx.imgtrig, ERRMODE_WARN, dcimg, dcnimg);
        if (ctx.imgtrig.ID == -1)
        {
            fprintf(stderr, "measdynresp: cannot resolve trigstream '%s'\n", p_trigstream);
            return RETURN_FAILURE;
        }
        ctx.use_lockstep = 1;
    }

    ctx.dmx  = ctx.imgin.md->size[0];
    ctx.dmy  = (ctx.imgin.md->naxis >= 2) ? ctx.imgin.md->size[1] : 1u;
    ctx.n_dm = (uint64_t) ctx.dmx * ctx.dmy;

    ctx.wfsx             = ctx.imgout.md->size[0];
    ctx.wfsy             = (ctx.imgout.md->naxis >= 2) ? ctx.imgout.md->size[1] : 1u;
    uint64_t wfs_raw_pix = (uint64_t) ctx.wfsx * ctx.wfsy;

    /* 2. Load input poke cube [dmx, dmy, N_in] (or 2D [dmx, dmy] => N_in=1) */
    int  in_naxis    = 0;
    long in_naxes[3] = { 1, 1, 1 };
    if (mdr_load_fits_f32(p_inmodes, &ctx.inmodes, &in_naxis, in_naxes) != 0)
    {
        return RETURN_FAILURE;
    }
    if ((uint32_t) in_naxes[0] != ctx.dmx || (in_naxis >= 2 && (uint32_t) in_naxes[1] != ctx.dmy))
    {
        fprintf(stderr, "measdynresp: inmodes (%ldx%ld) does not match streamin (%ux%u)\n",
                in_naxes[0], in_naxes[1], ctx.dmx, ctx.dmy);
        free(ctx.inmodes);
        return RETURN_FAILURE;
    }
    ctx.n_in = (in_naxis >= 3) ? (uint32_t) in_naxes[2] : 1u;
    if (ctx.n_in == 0)
    {
        free(ctx.inmodes);
        return RETURN_FAILURE;
    }

    /* 3. Build output pixel index map (full streamout or masked subset) */
    ctx.out_idx = (uint64_t *) malloc(sizeof(uint64_t) * wfs_raw_pix);
    if (ctx.out_idx == NULL)
    {
        free(ctx.inmodes);
        return RETURN_FAILURE;
    }
    if (p_outmask[0] != '\0' && strcmp(p_outmask, "none") != 0 && strcmp(p_outmask, "null") != 0)
    {
        float *mask_buf   = NULL;
        int    m_naxis    = 0;
        long   m_naxes[3] = { 1, 1, 1 };
        if (mdr_load_fits_f32(p_outmask, &mask_buf, &m_naxis, m_naxes) != 0)
        {
            free(ctx.out_idx);
            free(ctx.inmodes);
            return RETURN_FAILURE;
        }
        if ((uint64_t) m_naxes[0] * (uint64_t) m_naxes[1] != wfs_raw_pix)
        {
            fprintf(stderr, "measdynresp: outmask (%ldx%ld) does not match streamout (%ux%u)\n",
                    m_naxes[0], m_naxes[1], ctx.wfsx, ctx.wfsy);
            free(mask_buf);
            free(ctx.out_idx);
            free(ctx.inmodes);
            return RETURN_FAILURE;
        }
        uint64_t cnt_m = 0;
        for (uint64_t i = 0; i < wfs_raw_pix; i++)
        {
            if (mask_buf[i] > 0.5f)
            {
                ctx.out_idx[cnt_m++] = i;
            }
        }
        free(mask_buf);
        if (cnt_m == 0)
        {
            fprintf(stderr, "measdynresp: outmask has 0 active pixels\n");
            free(ctx.out_idx);
            free(ctx.inmodes);
            return RETURN_FAILURE;
        }
        ctx.n_out = cnt_m;
    }
    else
    {
        for (uint64_t i = 0; i < wfs_raw_pix; i++)
        {
            ctx.out_idx[i] = i;
        }
        ctx.n_out = wfs_raw_pix;
    }

    /* 4. Sanitize timing and excitation parameters */
    ctx.ampl       = (fabsf(p_ampl) > 1.0e-12f) ? p_ampl : 0.01f;
    ctx.normalize  = (p_normalize != 0) ? 1 : 0;
    ctx.n_subfr    = (p_nbsubfr >= 1u) ? p_nbsubfr : 1u;
    ctx.n_respfr   = (p_nbrespfr >= 1u) ? p_nbrespfr : 16u;
    ctx.n_prefr    = (p_nbprefr >= 1u) ? p_nbprefr : 2u;
    ctx.n_settlefr = p_nbsettlefr;
    ctx.n_hold     = ((ctx.n_respfr > ctx.n_prefr) ? ctx.n_respfr : ctx.n_prefr) + ctx.n_settlefr;
    ctx.q0_bin     = ctx.n_subfr;
    ctx.n_t        = ctx.q0_bin + ctx.n_respfr * ctx.n_subfr;
    ctx.spinus     = p_spinus;
    ctx.pokemode   = (p_pokemode <= 2u) ? p_pokemode : 0u;
    ctx.phaseorder = (p_phaseorder <= 2u) ? p_phaseorder : 0u;
    ctx.saveall    = (p_saveall != 0) ? 1 : 0;

    uint32_t eff_nbcycle = (p_nbcycle >= 1u) ? p_nbcycle : 1u;

    /* 5. Allocate working buffers and 3D accumulators */
    size_t n_bins  = (size_t) ctx.n_t * ctx.n_in;
    size_t n_elems = n_bins * ctx.n_out;

    ctx.pre_ring = (float *) calloc((size_t) ctx.n_prefr * ctx.n_out, sizeof(float));
    ctx.base_vec = (float *) calloc(ctx.n_out, sizeof(float));
    ctx.k0_vec   = (float *) calloc(ctx.n_out, sizeof(float));
    ctx.cur_vec  = (float *) calloc(ctx.n_out, sizeof(float));
    ctx.acc      = (float *) calloc(n_elems, sizeof(float));
    ctx.wsum     = (double *) calloc(n_bins, sizeof(double));
    ctx.tsum     = (double *) calloc(n_bins, sizeof(double));
    ctx.cnt      = (uint32_t *) calloc(n_bins, sizeof(uint32_t));
    if (ctx.saveall)
    {
        ctx.asym_acc  = (float *) calloc(n_elems, sizeof(float));
        ctx.asym_wsum = (double *) calloc(n_bins, sizeof(double));
    }

    uint32_t *phase_seq = (uint32_t *) malloc(sizeof(uint32_t) * ctx.n_subfr);
    uint32_t *mode_seq  = (uint32_t *) malloc(sizeof(uint32_t) * ctx.n_in);

    if (!ctx.pre_ring || !ctx.base_vec || !ctx.k0_vec || !ctx.cur_vec || !ctx.acc || !ctx.wsum ||
        !ctx.tsum || !ctx.cnt || (ctx.saveall && (!ctx.asym_acc || !ctx.asym_wsum)) || !phase_seq ||
        !mode_seq)
    {
        fprintf(stderr, "measdynresp: out of memory allocating 3D cube (%lu x %u x %u)\n",
                (unsigned long) ctx.n_out, ctx.n_in, ctx.n_t);
        free(mode_seq);
        free(phase_seq);
        free(ctx.asym_wsum);
        free(ctx.asym_acc);
        free(ctx.cnt);
        free(ctx.tsum);
        free(ctx.wsum);
        free(ctx.acc);
        free(ctx.cur_vec);
        free(ctx.k0_vec);
        free(ctx.base_vec);
        free(ctx.pre_ring);
        free(ctx.out_idx);
        free(ctx.inmodes);
        return RETURN_FAILURE;
    }

    mdr_build_phase_order(phase_seq, ctx.n_subfr, ctx.phaseorder);

    ctx.sem_out = ImageStreamIO_getsemwaitindex(ctx.imgout.im, -1);
    if (ctx.sem_out < 0)
    {
        ctx.sem_out = 0;
    }
    if (ctx.use_lockstep)
    {
        ctx.sem_trig = ImageStreamIO_getsemwaitindex(ctx.imgtrig.im, -1);
        if (ctx.sem_trig < 0)
        {
            ctx.sem_trig = 0;
        }
    }

    if (p_outdir[0] != '\0')
    {
        mdr_mkdir_p(p_outdir);
    }

    MDR_OUT_PATHS paths = {
        .streamin   = p_streamin,
        .streamout  = p_streamout,
        .inmodes    = p_inmodes,
        .outmask    = p_outmask,
        .trigstream = p_trigstream,
        .outcube    = p_outcube,
        .outdir     = p_outdir,
    };

    uint32_t completed_cycles = 0;
    int      rate_ready       = 0;
    int      aborted          = 0;
    errno_t  ret_status       = RETURN_SUCCESS;

    MILK_PROCINFO_INIT(self);
    ctx.processinfo = processinfo;

    MILK_PROCINFO_LOOPSTART(self);
    {
        /* Measure or lock WFS frame rate once on first iteration */
        if (!rate_ready)
        {
            double dt_meas = 0.0;
            if (p_wfsfrequ > 0.1f)
            {
                ctx.t_grid_s = 1.0 / (double) p_wfsfrequ;
                if (!ctx.use_lockstep && p_frameratewait > 0.05f)
                {
                    if (mdr_measure_wfs_rate(&ctx, (double) p_frameratewait, &dt_meas) == 0 &&
                        dt_meas > 1.0e-7)
                    {
                        ctx.t_live_ns = dt_meas * 1.0e9;
                    }
                    else
                    {
                        ctx.t_live_ns = ctx.t_grid_s * 1.0e9;
                    }
                }
                else
                {
                    ctx.t_live_ns = ctx.t_grid_s * 1.0e9;
                }
            }
            else
            {
                if (processinfo != NULL)
                {
                    processinfo_WriteMessage_fmt(processinfo, "measuring WFS rate (%.2fs)",
                                                 p_frameratewait);
                }
                int rrc = mdr_measure_wfs_rate(&ctx, (double) p_frameratewait, &dt_meas);
                if (rrc != 0 || dt_meas <= 1.0e-7)
                {
                    fprintf(stderr, "measdynresp: failed to measure WFS frame rate\n");
                    aborted    = 1;
                    ret_status = RETURN_FAILURE;
                    break;
                }
                ctx.t_grid_s  = dt_meas;
                ctx.t_live_ns = dt_meas * 1.0e9;
            }

            ctx.dt_bin_s  = ctx.t_grid_s / (double) ctx.n_subfr;
            o_framerateHz = (float) (1.0 / ctx.t_grid_s);
            o_dt_us       = (float) (ctx.dt_bin_s * 1.0e6);
            rate_ready    = 1;
        }

        uint64_t total_steps = (uint64_t) eff_nbcycle * ctx.n_subfr * ctx.n_in;
        uint64_t done_steps  = 0;

        for (uint32_t cyc = 0; cyc < eff_nbcycle && !aborted; cyc++)
        {
            mdr_shuffle_modes(mode_seq, ctx.n_in, completed_cycles);

            for (uint32_t pi = 0; pi < ctx.n_subfr && !aborted; pi++)
            {
                uint32_t phase_idx = phase_seq[pi];

                /* Re-anchor DM to settled zero at start of each sub-frame phase sweep */
                ImageStreamIO_semflush(ctx.imgout.im, ctx.sem_out);
                ctx.last_wfs_t_ns = 0;
                int src           = mdr_settle_state(&ctx, NULL, 0.0f, ctx.n_hold, 0);
                if (src != 0)
                {
                    aborted = 1;
                    if (src == -1)
                    {
                        ret_status = RETURN_FAILURE;
                    }
                    break;
                }

                for (uint32_t mi = 0; mi < ctx.n_in && !aborted; mi++)
                {
                    if (mdr_exit_requested(processinfo))
                    {
                        aborted = 1;
                        break;
                    }

                    uint32_t     mode_idx = mode_seq[mi];
                    const float *pat      = &ctx.inmodes[(size_t) mode_idx * ctx.n_dm];
                    int          trc      = 0;

                    if (processinfo != NULL && (mi == 0 || (mi % 8u) == 0))
                    {
                        processinfo_WriteMessage_fmt(processinfo, "cyc %u/%u ph %u/%u mode %u/%u",
                                                     cyc + 1u, eff_nbcycle, pi + 1u, ctx.n_subfr,
                                                     mi + 1u, ctx.n_in);
                    }

                    if (ctx.pokemode == 0)
                    {
                        /* 4-segment drift-canceling push/release: 0 -> +a -> 0 -> -a -> 0 */
                        trc = mdr_run_transition(&ctx, mode_idx, phase_idx, pat, +ctx.ampl,
                                                 +ctx.ampl, +1.0f, (uint64_t) mode_idx * 4ULL + 1);
                        if (trc == 0)
                        {
                            trc = mdr_run_transition(&ctx, mode_idx, phase_idx, NULL, 0.0f,
                                                     -ctx.ampl, +1.0f,
                                                     (uint64_t) mode_idx * 4ULL + 2);
                        }
                        if (trc == 0)
                        {
                            trc = mdr_run_transition(&ctx, mode_idx, phase_idx, pat, -ctx.ampl,
                                                     -ctx.ampl, -1.0f,
                                                     (uint64_t) mode_idx * 4ULL + 3);
                        }
                        if (trc == 0)
                        {
                            trc = mdr_run_transition(&ctx, mode_idx, phase_idx, NULL, 0.0f,
                                                     +ctx.ampl, -1.0f,
                                                     (uint64_t) mode_idx * 4ULL + 4);
                        }
                    }
                    else if (ctx.pokemode == 1)
                    {
                        /* 2-segment push-pull: settle at -a, then -a -> +a and +a -> -a */
                        trc = mdr_settle_state(&ctx, pat, -ctx.ampl, ctx.n_hold,
                                               (uint64_t) mode_idx * 4ULL + 1);
                        if (trc == 0)
                        {
                            trc = mdr_run_transition(&ctx, mode_idx, phase_idx, pat, +ctx.ampl,
                                                     +2.0f * ctx.ampl, +1.0f,
                                                     (uint64_t) mode_idx * 4ULL + 2);
                        }
                        if (trc == 0)
                        {
                            trc = mdr_run_transition(&ctx, mode_idx, phase_idx, pat, -ctx.ampl,
                                                     -2.0f * ctx.ampl, -1.0f,
                                                     (uint64_t) mode_idx * 4ULL + 3);
                        }
                    }
                    else
                    {
                        /* Single-polarity: 0 -> +a -> 0 */
                        trc = mdr_run_transition(&ctx, mode_idx, phase_idx, pat, +ctx.ampl,
                                                 +ctx.ampl, +1.0f, (uint64_t) mode_idx * 2ULL + 1);
                        if (trc == 0)
                        {
                            trc = mdr_run_transition(&ctx, mode_idx, phase_idx, NULL, 0.0f,
                                                     -ctx.ampl, -1.0f,
                                                     (uint64_t) mode_idx * 2ULL + 2);
                        }
                    }

                    if (trc != 0)
                    {
                        aborted = 1;
                        if (trc == -1)
                        {
                            ret_status = RETURN_FAILURE;
                        }
                        break;
                    }

                    done_steps++;
                    o_progress_pct =
                        (total_steps > 0) ? (100.0f * (float) done_steps / (float) total_steps)
                                          : 100.0f;
                }

                /* Update live FPS telemetry and write intermediate checkpoint after each phase */
                o_dropped_frames = ctx.dropped_frames;
                o_jitter_us      = (ctx.jitter_cnt > 0)
                                       ? (float) (sqrt(ctx.jitter_sq_sum_ns2 /
                                                       (double) ctx.jitter_cnt) *
                                                  1.0e-3)
                                       : 0.0f;
                if (dcfpsptr != NULL)
                {
                    fpsresync_modvar_to_fps(dcfpsptr, dcfpsbindings, dcfpsnbindings);
                }
                if (!aborted && (pi + 1u) < ctx.n_subfr)
                {
                    mdr_save_outputs(&ctx, &paths, completed_cycles, 0);
                }
            }

            if (!aborted)
            {
                completed_cycles++;
            }
        }

        /* Always zero DM stream immediately upon finishing or aborting */
        mdr_publish_dm(processinfo, &ctx.imgin, NULL, 0.0f, ctx.n_dm, 0);

        /* Write final normalized 3D cube + auxiliary diagnostics */
        if (mdr_save_outputs(&ctx, &paths, completed_cycles, 1) != 0)
        {
            ret_status = RETURN_FAILURE;
        }

        if (aborted)
        {
            processloopOK = 0;
        }
    }
    MILK_PROCINFO_END(self);

    /* Ensure DM stream is zeroed even if exited prior to loop body */
    mdr_publish_dm(NULL, &ctx.imgin, NULL, 0.0f, ctx.n_dm, 0);

    free(mode_seq);
    free(phase_seq);
    free(ctx.asym_wsum);
    free(ctx.asym_acc);
    free(ctx.cnt);
    free(ctx.tsum);
    free(ctx.wsum);
    free(ctx.acc);
    free(ctx.cur_vec);
    free(ctx.k0_vec);
    free(ctx.base_vec);
    free(ctx.pre_ring);
    free(ctx.out_idx);
    free(ctx.inmodes);

    DEBUG_TRACE_FEXIT();
    return ret_status;
}

const MILK_RUNNABLE runnable_AOloopControl_acquireCalib_measdynresp = {
    .kind    = MILK_RUNNABLE_FPS,
    .app     = { .fps_name    = "measdynresp",
                 .cmdkey      = "measdynresp",
                 .description = "acquire raw 3D spatiotemporal response matrix",
                 .description_long =
                     "Acquire a raw exposure-integrated 3D linear response matrix "
                     "[N_out x N_in x N_t] between a DM/perturbation stream and a fixed-rate "
                     "WFS stream by stepping sub-frame poke offsets." },
    .srcfile = __FILE__,
    MILK_PARAMS_REF(cacaoac_measdynresp),
    .compute = measdynresp_compute,
};
EXPORT_FPSEXEC(cacao, "cacaoac-measdynresp", runnable_AOloopControl_acquireCalib_measdynresp);
