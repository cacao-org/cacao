// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

// MILK_CMAKE_REQUEST_CFITSIO

/**
 * @file    dmpsfacq.c
 * @brief   Phase-1 slow settled synchronized DM + focal-plane PSF calibration acquirer
 *
 * Drives a configurable sequence of DM calibration probes (references, tip-tilt ramps, 4-phase
 * sinusoidal speckle grids, phase-diversity defocus, and defocused sparse/Hadamard actuator grids)
 * into a DM SHM stream, waits a user-selectable settling duration (.wait_ms), discards transition
 * frames, averages settled PSF camera frames with online Welford variance + convergence delta,
 * and saves a self-contained synchronized telemetry directory (dm_cube.fits, psf_cube.fits,
 * psf_var.fits, frame_meta.fits, acq_meta.json).
 *
 * When .incaldir is provided (iterative refinement pass), automatically adapts probe amplitudes
 * (MTF-equalized to .alpha_target_rad), ensures spatial frequencies fall inside the calibrated
 * detector FOV, optionally pre-flattens static NCPA (.flatten_ncpa=ON), and optionally focuses
 * extra probes on high-uncertainty illuminated actuators (.target_err=ON).
 */

#ifndef _GNU_SOURCE
#    define _GNU_SOURCE
#endif

#include <errno.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "milk_runnable.h"
#include "milk_blas_lapacke.h"
#include "COREMOD_memory/COREMOD_memory.h"
#include "ImageStreamIO/ImageStreamIO.h"
#include "fps_cli_sync.h"
#include "processinfo.h"
#include "milk_compiler.h"

#include "DMpsfCalib.h"
#include "internal/dmpsf_types.h"
#include "internal/dmpsf_physics.h"
#include "internal/dmpsf_io.h"

#ifndef M_PI
#    define M_PI 3.14159265358979323846
#endif

/* ================================================================
 * 1.  FPS PARAMETERS
 * ============================================================= */

static char     p_streamdm[FUNCTION_PARAMETER_STRMAXLEN]     = "dm00disp";
static char     p_streamdm_tot[FUNCTION_PARAMETER_STRMAXLEN] = "";
static char     p_streampsf[FUNCTION_PARAMETER_STRMAXLEN]    = "csim_fpcam";
static char     p_darkfits[FUNCTION_PARAMETER_STRMAXLEN]     = "";
static char     p_incaldir[FUNCTION_PARAMETER_STRMAXLEN]     = "";
static char     p_outdir[FUNCTION_PARAMETER_STRMAXLEN]       = "./dmpsf_tlm";

static double   p_lambda_um        = 1.65;
static double   p_wait_ms          = 50.0;
static uint32_t p_n_discard        = 2;
static uint32_t p_n_avg            = 4;
static double   p_timeout_s        = 5.0;
static double   p_amp_sine         = 0.06;
static double   p_amp_tt           = 0.05;
static double   p_amp_defoc        = 0.03;
static double   p_amp_act          = 0.15;
static double   p_alpha_target_rad = 0.28;
static uint32_t p_n_freq           = 10;
static uint32_t p_actprobe_mode    = 0; /* 0=sparse 4x4, 1=Hadamard-like, 2=skip */
static int64_t  p_flatten_ncpa     = 0;
static int64_t  p_target_err       = 0;
static double   p_sat_thresh       = 0.0; /* <=0 disabled */
static int64_t  p_verbose          = 1;

static uint32_t o_nframes    = 0;
static uint32_t o_sat_frames = 0;
static float    o_max_settle = 0.0f;
static float    o_progress   = 0.0f;

#define FPS_PARAMS_DMPSFACQ(X)                                                                   \
    X(".streamdm", p_streamdm, FPTYPE_STREAMNAME, 1,                                             \
      FPFLAG_DEFAULT_INPUT | FPFLAG_PRIMARY_CLI_INPUT, "target DM command SHM stream (float32)") \
    X(".streampsf", p_streampsf, FPTYPE_STREAMNAME, 1,                                           \
      FPFLAG_DEFAULT_INPUT | FPFLAG_PRIMARY_CLI_INPUT, "focal-plane PSF camera SHM stream")      \
    X(".outdir", p_outdir, FPTYPE_DIRNAME, 1, FPFLAG_DEFAULT_INPUT | FPFLAG_PRIMARY_CLI_INPUT,   \
      "output synchronized telemetry directory")                                                 \
    X(".streamdm_tot", p_streamdm_tot, FPTYPE_STREAMNAME, 0,                                     \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                   \
      "optional combined DM readback stream (empty = log commanded pattern)")                    \
    X(".darkfits", p_darkfits, FPTYPE_FITSFILENAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,  \
      "optional 2D camera dark FITS subtracted from PSF frames")                                 \
    X(".incaldir", p_incaldir, FPTYPE_DIRNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,       \
      "optional prior caldir for adaptive MTF-equalized refinement acquisition")                 \
    X(".lambda_um", &p_lambda_um, FPTYPE_FLOAT64, 1, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,    \
      "camera effective wavelength [um]")                                                        \
    X(".wait_ms", &p_wait_ms, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,        \
      "user-selectable DM settling wait time after each command [ms]")                           \
    X(".n_discard", &p_n_discard, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,     \
      "camera frames discarded after wait_ms before averaging")                                  \
    X(".n_avg", &p_n_avg, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,             \
      "settled camera frames averaged per DM probe")                                             \
    X(".timeout_s", &p_timeout_s, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,    \
      "per-frame camera semaphore timeout [s]")                                                  \
    X(".amp_sine", &p_amp_sine, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,      \
      "base sinusoidal speckle probe amplitude [DM cmd units]")                                  \
    X(".amp_tt", &p_amp_tt, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,          \
      "tip-tilt ramp slope amplitude [DM cmd units / actuator]")                                 \
    X(".amp_defoc", &p_amp_defoc, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,    \
      "defocus quadratic coefficient [DM cmd units / actuator^2]")                               \
    X(".amp_act", &p_amp_act, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,        \
      "per-actuator defocused sparse/Hadamard poke amplitude [DM cmd units]")                    \
    X(".alpha_target_rad", &p_alpha_target_rad, FPTYPE_FLOAT64, 0,                               \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                   \
      "target optical phase amplitude [rad] for MTF-equalized refinement (.incaldir)")           \
    X(".n_freq", &p_n_freq, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,           \
      "number of 2D spatial frequencies in 4-phase speckle grid")                                \
    X(".actprobe_mode", &p_actprobe_mode, FPTYPE_UINT32, 0,                                      \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                   \
      "per-actuator probes: 0=defocused 4x4 sparse grids (32 fr), 1=Hadamard, 2=skip")           \
    X(".flatten_ncpa", &p_flatten_ncpa, FPTYPE_ONOFF, 0,                                         \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                   \
      "ON (opt-in): apply prior -ncpa_opd offset during refinement (.incaldir)")                 \
    X(".target_err", &p_target_err, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,    \
      "ON: add extra probes targeting highest-uncertainty actuators (.incaldir)")                \
    X(".sat_thresh", &p_sat_thresh, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,  \
      "saturation warning threshold in raw camera units (0 = disabled)")                         \
    X(".verbose", &p_verbose, FPTYPE_INT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,          \
      "diagnostic verbosity (0=quiet, 1=summary)")                                               \
    X(".out.nframes", &o_nframes, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                       \
      "total synchronized DM+PSF frames acquired")                                               \
    X(".out.sat_frames", &o_sat_frames, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                 \
      "frames with pixels exceeding .sat_thresh")                                                \
    X(".out.max_settle", &o_max_settle, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                \
      "worst relative first-vs-second-half settling drift RMS across probes")                    \
    X(".out.progress", &o_progress, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                    \
      "acquisition progress [0..100 pct]")

MILK_PARAMS_DEFINE(dmpsfacq, FPS_PARAMS_DMPSFACQ);

/* ================================================================
 * 2.  Timing, Stream Read/Write & Responsive Sleep Helpers
 * ============================================================= */

static double dmpsfacq_now_s(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double) ts.tv_sec + 1.0e-9 * (double) ts.tv_nsec;
}

static int dmpsfacq_stop_requested(PROCESSINFO *pi)
{
    if (processinfo_stop_signal())
    {
        return 1;
    }
    return (pi != NULL && pi->CTRLval == 3) ? 1 : 0;
}

static int dmpsfacq_sleep_ms(double ms, PROCESSINFO *pi)
{
    if (ms <= 0.0)
    {
        return 0;
    }
    const double t_end = dmpsfacq_now_s() + 1.0e-3 * ms;
    for (;;)
    {
        if (dmpsfacq_stop_requested(pi))
        {
            return -1;
        }
        const double rem = t_end - dmpsfacq_now_s();
        if (rem <= 0.0)
        {
            return 0;
        }
        const double    chunk = (rem > 0.020) ? 0.020 : rem;
        struct timespec req;
        req.tv_sec  = (time_t) floor(chunk);
        req.tv_nsec = (long) ((chunk - (double) req.tv_sec) * 1.0e9);
        nanosleep(&req, NULL);
    }
}

static int dmpsfacq_semwait_timeout(IMAGE *im, int semidx, double timeout_s, PROCESSINFO *pi)
{
    const double deadline = dmpsfacq_now_s() + timeout_s;
    for (;;)
    {
        if (dmpsfacq_stop_requested(pi))
        {
            return -2;
        }
        const double rem = deadline - dmpsfacq_now_s();
        if (rem <= 0.0)
        {
            return -1;
        }
        const double    step = (rem > 0.1) ? 0.1 : rem;
        struct timespec ts;
        clock_gettime(CLOCK_REALTIME, &ts);
        uint64_t add_ns = (uint64_t) (step * 1.0e9);
        uint64_t nsec   = (uint64_t) ts.tv_nsec + add_ns;
        ts.tv_sec      += (time_t) (nsec / 1000000000ULL);
        ts.tv_nsec      = (long) (nsec % 1000000000ULL);

        int rc = ImageStreamIO_semtimedwait(im, semidx, &ts);
        if (rc == 0)
        {
            return 0;
        }
        if (errno == EINTR || errno == ETIMEDOUT)
        {
            continue;
        }
        return -1;
    }
}

static void dmpsfacq_write_dm_stream(IMAGE *dm_im, const float *cmd, size_t nact)
{
    dm_im->md->write = 1;
    const uint8_t dt = dm_im->md->datatype;
    if (dt == _DATATYPE_FLOAT)
    {
        memcpy(dm_im->array.F, cmd, nact * sizeof(float));
    }
    else if (dt == _DATATYPE_DOUBLE)
    {
        double *dst = dm_im->array.D;
        for (size_t i = 0; i < nact; i++) dst[i] = (double) cmd[i];
    }
    dm_im->md->cnt0++;
    clock_gettime(CLOCK_REALTIME, &dm_im->md->writetime);
    dm_im->md->write = 0;
    ImageStreamIO_sempost(dm_im, -1);
}

static void dmpsfacq_read_stream_f32(const IMAGE *im, float *MILK_RESTRICT dst, size_t n)
{
    const uint8_t dt = im->md->datatype;
    if (dt == _DATATYPE_FLOAT)
    {
        memcpy(dst, im->array.F, n * sizeof(float));
    }
    else if (dt == _DATATYPE_UINT16)
    {
        const uint16_t *MILK_RESTRICT s = im->array.UI16;
        for (size_t i = 0; i < n; i++) dst[i] = (float) s[i];
    }
    else if (dt == _DATATYPE_INT16)
    {
        const int16_t *MILK_RESTRICT s = im->array.SI16;
        for (size_t i = 0; i < n; i++) dst[i] = (float) s[i];
    }
    else if (dt == _DATATYPE_UINT32)
    {
        const uint32_t *MILK_RESTRICT s = im->array.UI32;
        for (size_t i = 0; i < n; i++) dst[i] = (float) s[i];
    }
    else if (dt == _DATATYPE_INT32)
    {
        const int32_t *MILK_RESTRICT s = im->array.SI32;
        for (size_t i = 0; i < n; i++) dst[i] = (float) s[i];
    }
    else if (dt == _DATATYPE_DOUBLE)
    {
        const double *MILK_RESTRICT s = im->array.D;
        for (size_t i = 0; i < n; i++) dst[i] = (float) s[i];
    }
    else
    {
        memset(dst, 0, n * sizeof(float));
    }
}

/* ================================================================
 * 3.  Adaptive Probe Plan Builder (Cold Start or Prior-Guided)
 * ============================================================= */

typedef struct
{
    float             *dm_cmds;   /* [cap * nact] */
    dmpsf_frame_meta_t *meta;     /* [cap] */
    uint32_t           count;
    uint32_t           cap;
    uint32_t           dmx;
    uint32_t           dmy;
    uint32_t           nact;
    float             *base_off;  /* [nact] optional NCPA pre-flatten offset */
} dmpsfacq_plan_t;

static int dmpsfacq_plan_init(dmpsfacq_plan_t *pl, uint32_t dmx, uint32_t dmy, uint32_t cap)
{
    memset(pl, 0, sizeof(*pl));
    pl->dmx      = dmx;
    pl->dmy      = dmy;
    pl->nact     = dmx * dmy;
    pl->cap      = cap;
    pl->dm_cmds  = (float *) calloc((size_t) cap * pl->nact, sizeof(float));
    pl->meta     = (dmpsf_frame_meta_t *) calloc(cap, sizeof(dmpsf_frame_meta_t));
    pl->base_off = (float *) calloc(pl->nact, sizeof(float));
    if (!pl->dm_cmds || !pl->meta || !pl->base_off)
    {
        free(pl->dm_cmds);
        free(pl->meta);
        free(pl->base_off);
        memset(pl, 0, sizeof(*pl));
        return -1;
    }
    return 0;
}

static void dmpsfacq_plan_free(dmpsfacq_plan_t *pl)
{
    free(pl->dm_cmds);
    free(pl->meta);
    free(pl->base_off);
    memset(pl, 0, sizeof(*pl));
}

static int dmpsfacq_plan_push(
    dmpsfacq_plan_t *pl,
    const float     *probe_u,
    int32_t          ptype,
    double           fx,
    double           fy,
    double           phase,
    double           amp)
{
    if (pl->count >= pl->cap)
    {
        const uint32_t new_cap = pl->cap * 2u + 32u;
        float         *nc      = (float *) realloc(pl->dm_cmds, (size_t) new_cap * pl->nact * sizeof(float));
        dmpsf_frame_meta_t *nm = (dmpsf_frame_meta_t *) realloc(pl->meta, (size_t) new_cap * sizeof(dmpsf_frame_meta_t));
        if (!nc || !nm)
        {
            if (nc) pl->dm_cmds = nc;
            if (nm) pl->meta    = nm;
            return -1;
        }
        pl->dm_cmds = nc;
        pl->meta    = nm;
        pl->cap     = new_cap;
    }
    float *dst = pl->dm_cmds + (size_t) pl->count * pl->nact;
    for (uint32_t i = 0; i < pl->nact; i++)
    {
        dst[i] = pl->base_off[i] + ((probe_u != NULL) ? probe_u[i] : 0.0f);
    }
    dmpsf_frame_meta_t *mt = &pl->meta[pl->count];
    memset(mt, 0, sizeof(*mt));
    mt->probe_type = ptype;
    mt->fx         = fx;
    mt->fy         = fy;
    mt->phase_rad  = phase;
    mt->amp        = amp;
    pl->count++;
    return 0;
}

/**
 * @brief Build structured Phase-1 probe plan; adapts automatically when `incaldir` is provided.
 */
static int dmpsfacq_build_plan(
    dmpsfacq_plan_t *pl,
    uint32_t         dmx,
    uint32_t         dmy,
    uint32_t         camx,
    uint32_t         camy,
    const char      *incaldir)
{
    if (dmpsfacq_plan_init(pl, dmx, dmy, 128u) != 0)
    {
        return -1;
    }

    const uint32_t nact = dmx * dmy;
    const double   cx   = 0.5 * (double) (dmx - 1u);
    const double   cy   = 0.5 * (double) (dmy - 1u);

    /* Optional prior calibration for adaptive refinement */
    int     has_prior = 0;
    double  p_M[4]    = { 32.0, 0.0, 0.0, 32.0 };
    double  p_s0[2]   = { 0.5 * (double) (camx - 1u), 0.5 * (double) (camy - 1u) };
    double  p_rc[2]   = { 0.0, 0.0 };
    double  p_eta0    = 0.0;
    double  p_gdc     = 1.0;
    double  p_sigx    = 0.51, p_sigy = 0.51, p_theta = 0.0;
    uint8_t *p_mask   = NULL;
    float   *p_gerr   = NULL;

    if (incaldir != NULL && incaldir[0] != '\0')
    {
        char p_meta[DMPSF_PATH_MAX];
        snprintf(p_meta, sizeof(p_meta), "%s/cal_meta.json", incaldir);
        char *txt = dmpsf_read_text_file(p_meta);
        if (txt)
        {
            double v = 0.0;
            dmpsf_json_find_array_d(txt, "M", p_M, 4);
            if (dmpsf_json_find_double(txt, "s0_x", &v) == 0) p_s0[0] = v;
            if (dmpsf_json_find_double(txt, "s0_y", &v) == 0) p_s0[1] = v;
            if (dmpsf_json_find_double(txt, "rc_x", &v) == 0) p_rc[0] = v;
            if (dmpsf_json_find_double(txt, "rc_y", &v) == 0) p_rc[1] = v;
            if (dmpsf_json_find_double(txt, "eta0", &v) == 0) p_eta0  = v;
            if (dmpsf_json_find_double(txt, "gamma_dc", &v) == 0 && v > 1.0e-5) p_gdc = v;
            if (dmpsf_json_find_double(txt, "if_sig_x", &v) == 0 && v > 0.1) p_sigx = v;
            if (dmpsf_json_find_double(txt, "if_sig_y", &v) == 0 && v > 0.1) p_sigy = v;
            if (dmpsf_json_find_double(txt, "if_theta", &v) == 0) p_theta = v;
            free(txt);
            has_prior = 1;

            char p_f[DMPSF_PATH_MAX];
            int  na = 0;
            long ax[3] = { 1, 1, 1 };
            snprintf(p_f, sizeof(p_f), "%s/act_mask.fits", incaldir);
            if (dmpsf_file_exists(p_f))
            {
                if (dmpsf_fits_read_u8(p_f, &p_mask, &na, ax) != 0 ||
                    ax[0] != (long) dmx || ax[1] != (long) dmy)
                {
                    free(p_mask);
                    p_mask = NULL;
                }
            }
            snprintf(p_f, sizeof(p_f), "%s/act_gain_err.fits", incaldir);
            if (dmpsf_file_exists(p_f))
            {
                if (dmpsf_fits_read_f32(p_f, &p_gerr, &na, ax) != 0 ||
                    ax[0] != (long) dmx || ax[1] != (long) dmy)
                {
                    free(p_gerr);
                    p_gerr = NULL;
                }
            }

            /* Optional opt-in static NCPA pre-flattening projected onto DM actuators */
            if (p_flatten_ncpa != 0 && p_eta0 > 1.0e-8)
            {
                snprintf(p_f, sizeof(p_f), "%s/ncpa_opd.fits", incaldir);
                float *opd_f = NULL;
                if (dmpsf_file_exists(p_f) &&
                    dmpsf_fits_read_f32(p_f, &opd_f, &na, ax) == 0 &&
                    ax[0] == ax[1] && ax[0] >= 16)
                {
                    const uint32_t np_p = (uint32_t) ax[0];
                    const double   cp   = 0.5 * (double) (np_p - 1u);
                    const double   det  = p_M[0] * p_M[3] - p_M[1] * p_M[2];
                    if (fabs(det) > 1.0e-8)
                    {
                        /* Invert r_dm = rc + eta0 * M^T * q -> q = (1/eta0) * (M^T)^-1 * (r_dm - rc) */
                        const double inv_ed = 1.0 / (p_eta0 * det);
                        for (uint32_t iy = 0; iy < dmy; iy++)
                        {
                            const double yd = (double) iy - cy - p_rc[1];
                            for (uint32_t ix = 0; ix < dmx; ix++)
                            {
                                const uint32_t a = iy * dmx + ix;
                                if (p_mask && ((p_mask[a] & DMPSF_ACT_DEAD) || !(p_mask[a] & DMPSF_ACT_ILLUM)))
                                {
                                    continue;
                                }
                                const double xd = (double) ix - cx - p_rc[0];
                                const double qx = ( p_M[3] * xd - p_M[2] * yd) * inv_ed;
                                const double qy = (-p_M[1] * xd + p_M[0] * yd) * inv_ed;
                                const int    px = (int) llround(qx + cp);
                                const int    py = (int) llround(qy + cp);
                                if (px >= 0 && px < (int) np_p && py >= 0 && py < (int) np_p)
                                {
                                    pl->base_off[a] = (float) (-opd_f[(size_t) py * np_p + (size_t) px] / p_gdc);
                                }
                            }
                        }
                    }
                    free(opd_f);
                }
            }
        }
    }

    float *u = (float *) calloc(nact, sizeof(float));
    if (!u)
    {
        free(p_mask);
        free(p_gerr);
        dmpsfacq_plan_free(pl);
        return -2;
    }

    /* Precompute centered r^2 for defocus probes */
    double r2_mean = 0.0;
    for (uint32_t iy = 0; iy < dmy; iy++)
    {
        const double y = (double) iy - cy;
        for (uint32_t ix = 0; ix < dmx; ix++)
        {
            const double x = (double) ix - cx;
            r2_mean += x * x + y * y;
        }
    }
    r2_mean /= (double) nact;

    /* 1. Opening reference */
    dmpsfacq_plan_push(pl, NULL, DMPSF_PROBE_REF, 0.0, 0.0, 0.0, 0.0);

    /* 2. Tip-tilt ramps (+-x, +-y) */
    double tt_a = p_amp_tt;
    if (has_prior)
    {
        const double s_M  = sqrt(fabs(p_M[0] * p_M[3] - p_M[1] * p_M[2]));
        const double tgt  = fmin(0.14 * (double) ((camx < camy) ? camx : camy), 6.0);
        if (s_M > 1.0 && p_gdc > 1.0e-5)
        {
            tt_a = (tgt * p_lambda_um) / (s_M * p_gdc);
        }
    }
    const double tt_dirs[4][2] = { { 1.0, 0.0 }, { -1.0, 0.0 }, { 0.0, 1.0 }, { 0.0, -1.0 } };
    for (int d = 0; d < 4; d++)
    {
        const double gx = tt_a * tt_dirs[d][0];
        const double gy = tt_a * tt_dirs[d][1];
        for (uint32_t iy = 0; iy < dmy; iy++)
        {
            const double y = (double) iy - cy;
            for (uint32_t ix = 0; ix < dmx; ix++)
            {
                const double x = (double) ix - cx;
                u[iy * dmx + ix] = (float) (gx * x + gy * y);
            }
        }
        dmpsfacq_plan_push(pl, u, DMPSF_PROBE_TIPTILT, gx, gy, 0.0, hypot(gx, gy));
    }

    /* 3. 4-phase sinusoidal speckle grid (FOV-aware & MTF-equalized when has_prior) */
    const double base_freqs[][2] = {
        { 0.18, 0.00 }, { 0.00, 0.18 }, { 0.14, 0.14 }, { -0.14, 0.14 },
        { 0.30, 0.00 }, { 0.00, 0.30 }, { 0.23, 0.23 }, { -0.23, 0.23 },
        { 0.42, 0.05 }, { -0.05, 0.42 }, { 0.36, 0.18 }, { -0.18, 0.36 },
        { 0.45, -0.12 }, { 0.12, 0.45 }, { 0.25, -0.10 }, { 0.10, 0.25 }
    };
    const uint32_t max_f = (uint32_t) (sizeof(base_freqs) / sizeof(base_freqs[0]));
    const uint32_t nf    = (p_n_freq > 0u && p_n_freq <= max_f) ? p_n_freq : ((p_n_freq > max_f) ? max_f : 10u);

    const double ct = cos(p_theta), st_s = sin(p_theta);
    for (uint32_t fi = 0; fi < nf; fi++)
    {
        double fx = base_freqs[fi][0];
        double fy = base_freqs[fi][1];
        double a  = p_amp_sine;

        if (has_prior)
        {
            /* FOV guard: scale (fx, fy) down if s0 +- M*f lands within 6 px of ROI edge */
            const double dsx   = p_M[0] * fx + p_M[1] * fy;
            const double dsy   = p_M[2] * fx + p_M[3] * fy;
            const double max_x = fmax(4.0, fmin(p_s0[0], (double) (camx - 1u) - p_s0[0]) - 6.0);
            const double max_y = fmax(4.0, fmin(p_s0[1], (double) (camy - 1u) - p_s0[1]) - 6.0);
            double       sc    = 1.0;
            if (fabs(dsx) > max_x) sc = fmin(sc, max_x / fabs(dsx));
            if (fabs(dsy) > max_y) sc = fmin(sc, max_y / fabs(dsy));
            fx *= sc;
            fy *= sc;

            /* MTF-equalized amplitude targeting alpha_target_rad */
            const double fu  = ct * fx + st_s * fy;
            const double fv  = -st_s * fx + ct * fy;
            const double mtf = exp(-2.0 * M_PI * M_PI * (p_sigx * p_sigx * fu * fu + p_sigy * p_sigy * fv * fv));
            const double a0  = (p_alpha_target_rad * p_lambda_um) / (2.0 * M_PI * p_gdc);
            a                = a0 / fmax(mtf, 0.20);
            if (a > 3.5 * a0) a = 3.5 * a0;
        }

        for (int ph = 0; ph < 4; ph++)
        {
            const double psi = 0.5 * M_PI * (double) ph;
            for (uint32_t iy = 0; iy < dmy; iy++)
            {
                const double y = (double) iy - cy;
                for (uint32_t ix = 0; ix < dmx; ix++)
                {
                    const double x = (double) ix - cx;
                    u[iy * dmx + ix] = (float) (a * cos(2.0 * M_PI * (fx * x + fy * y) + psi));
                }
            }
            dmpsfacq_plan_push(pl, u, DMPSF_PROBE_SINE, fx, fy, psi, a);
        }
        /* Periodic reference every 5 frequencies */
        if ((fi + 1u) % 5u == 0u)
        {
            dmpsfacq_plan_push(pl, NULL, DMPSF_PROBE_REF, 0.0, 0.0, 0.0, 0.0);
        }
    }

    /* 4. Phase-diversity defocus probes (+-d, +-1.7d) */
    const double d_mults[4] = { 1.0, -1.0, 1.7, -1.7 };
    for (int di = 0; di < 4; di++)
    {
        const double c_def = p_amp_defoc * d_mults[di];
        for (uint32_t iy = 0; iy < dmy; iy++)
        {
            const double y = (double) iy - cy;
            for (uint32_t ix = 0; ix < dmx; ix++)
            {
                const double x = (double) ix - cx;
                u[iy * dmx + ix] = (float) (c_def * ((x * x + y * y) - r2_mean));
            }
        }
        dmpsfacq_plan_push(pl, u, DMPSF_PROBE_DEFOCUS, 0.0, 0.0, 0.0, c_def);
    }

    /* 5. Defocused per-actuator gain probes */
    const double c_bias = 1.4 * p_amp_defoc;
    const double act_a  = has_prior ? ((p_alpha_target_rad * 2.2 * p_lambda_um) / (2.0 * M_PI * p_gdc))
                                    : p_amp_act;
    if (p_actprobe_mode == 0u)
    {
        /* 4x4 sparse disjoint grids (+-act_a on defocus bias -> 32 frames, any DM size!) */
        for (uint32_t sy = 0; sy < 4u; sy++)
        {
            for (uint32_t sx = 0; sx < 4u; sx++)
            {
                for (int sgn = 0; sgn < 2; sgn++)
                {
                    const double sa = (sgn == 0) ? act_a : -act_a;
                    for (uint32_t iy = 0; iy < dmy; iy++)
                    {
                        const double y = (double) iy - cy;
                        for (uint32_t ix = 0; ix < dmx; ix++)
                        {
                            const double   x   = (double) ix - cx;
                            const uint32_t idx = iy * dmx + ix;
                            double         val = c_bias * ((x * x + y * y) - r2_mean);
                            if ((iy % 4u) == sy && (ix % 4u) == sx)
                            {
                                if (!p_mask || (p_mask[idx] & DMPSF_ACT_ILLUM))
                                {
                                    val += sa;
                                }
                            }
                            u[idx] = (float) val;
                        }
                    }
                    dmpsfacq_plan_push(pl, u, DMPSF_PROBE_SPARSE, (double) sx, (double) sy, 0.0, sa);
                }
            }
        }
    }
    else if (p_actprobe_mode == 1u)
    {
        /* Multiplexed Walsh-Hadamard-like signed patterns on defocused DM (32 bipolar pairs) */
        const uint32_t n_had = 32u;
        for (uint32_t m = 0; m < n_had; m++)
        {
            const double scale = act_a * 0.35;
            for (int sgn = 0; sgn < 2; sgn++)
            {
                const double sa = (sgn == 0) ? scale : -scale;
                for (uint32_t iy = 0; iy < dmy; iy++)
                {
                    const double y = (double) iy - cy;
                    for (uint32_t ix = 0; ix < dmx; ix++)
                    {
                        const double   x    = (double) ix - cx;
                        const uint32_t idx  = iy * dmx + ix;
                        const uint32_t bits = (idx & (m + 1u)) ^ ((iy * 7u + ix * 13u) & (m + 1u));
                        const int      par  = __builtin_parity(bits);
                        double         val  = c_bias * ((x * x + y * y) - r2_mean) + (par ? sa : -sa);
                        u[idx]              = (float) val;
                    }
                }
                dmpsfacq_plan_push(pl, u, DMPSF_PROBE_HADAMARD, (double) m, 0.0, 0.0, sa);
            }
        }
    }

    /* Optional targeted extra probes for top high-uncertainty illuminated actuators */
    if (has_prior && p_target_err != 0 && p_gerr != NULL && p_mask != NULL)
    {
        /* Pick up to 8 illuminated non-dead actuators with largest prior gain uncertainty */
        uint32_t top_idx[8];
        int      ntop = 0;
        for (int k = 0; k < 8; k++)
        {
            double   best_e = -1.0;
            uint32_t best_a = 0;
            int      found  = 0;
            for (uint32_t a = 0; a < nact; a++)
            {
                if (!(p_mask[a] & DMPSF_ACT_ILLUM) || (p_mask[a] & DMPSF_ACT_DEAD))
                {
                    continue;
                }
                int dup = 0;
                for (int j = 0; j < ntop; j++)
                {
                    if (top_idx[j] == a) { dup = 1; break; }
                }
                if (!dup && (double) p_gerr[a] > best_e)
                {
                    best_e = (double) p_gerr[a];
                    best_a = a;
                    found  = 1;
                }
            }
            if (!found) break;
            top_idx[ntop++] = best_a;
        }
        for (int k = 0; k < ntop; k++)
        {
            for (int sgn = 0; sgn < 2; sgn++)
            {
                const double sa = (sgn == 0) ? (1.25 * act_a) : (-1.25 * act_a);
                for (uint32_t iy = 0; iy < dmy; iy++)
                {
                    const double y = (double) iy - cy;
                    for (uint32_t ix = 0; ix < dmx; ix++)
                    {
                        const double   x   = (double) ix - cx;
                        const uint32_t idx = iy * dmx + ix;
                        u[idx] = (float) (c_bias * ((x * x + y * y) - r2_mean) +
                                          ((idx == top_idx[k]) ? sa : 0.0));
                    }
                }
                dmpsfacq_plan_push(pl, u, DMPSF_PROBE_SPARSE, (double) (top_idx[k] % dmx),
                                   (double) (top_idx[k] / dmx), 0.0, sa);
            }
        }
    }

    /* Closing reference */
    dmpsfacq_plan_push(pl, NULL, DMPSF_PROBE_REF, 0.0, 0.0, 0.0, 0.0);

    free(u);
    free(p_mask);
    free(p_gerr);
    return 0;
}

/* ================================================================
 * 4.  COMPUTE ENTRY POINT
 * ============================================================= */

static errno_t dmpsfacq_compute(const MILK_RUNNABLE *self)
{
    DEBUG_TRACE_FSTART();

    IMGID dm_img  = imgid_make_from_name(p_streamdm);
    IMGID psf_img = imgid_make_from_name(p_streampsf);
    resolveIMGID(&dm_img, ERRMODE_WARN, dcimg, dcnimg);
    resolveIMGID(&psf_img, ERRMODE_WARN, dcimg, dcnimg);
    if (dm_img.ID == -1 || psf_img.ID == -1)
    {
        fprintf(stderr, "[dmpsfacq] ERROR: cannot connect to streams dm='%s' psf='%s'\n",
                p_streamdm, p_streampsf);
        return RETURN_FAILURE;
    }

    IMGID dmtot_img = imgid_make_from_name(p_streamdm_tot);
    int   use_dmtot = 0;
    if (p_streamdm_tot[0] != '\0')
    {
        resolveIMGID(&dmtot_img, ERRMODE_WARN, dcimg, dcnimg);
        if (dmtot_img.ID != -1)
        {
            use_dmtot = 1;
        }
    }

    const uint32_t dmx    = dm_img.md->size[0];
    const uint32_t dmy    = (dm_img.md->naxis >= 2) ? dm_img.md->size[1] : 1u;
    const uint32_t camx   = psf_img.md->size[0];
    const uint32_t camy   = (psf_img.md->naxis >= 2) ? psf_img.md->size[1] : 1u;
    const size_t   nact   = (size_t) dmx * (size_t) dmy;
    const size_t   npix_c = (size_t) camx * (size_t) camy;

    /* Optional dark frame */
    float *dark = NULL;
    if (p_darkfits[0] != '\0' && dmpsf_file_exists(p_darkfits))
    {
        int  nd = 0;
        long dax[3] = { 1, 1, 1 };
        if (dmpsf_fits_read_f32(p_darkfits, &dark, &nd, dax) != 0 ||
            dax[0] != (long) camx || dax[1] != (long) camy)
        {
            fprintf(stderr, "[dmpsfacq] WARNING: ignoring incompatible darkfits '%s'\n", p_darkfits);
            free(dark);
            dark = NULL;
        }
    }

    errno_t ret = RETURN_SUCCESS;

    MILK_PROCINFO_INIT(self)
    MILK_PROCINFO_LOOPSTART(self)
    {
        dmpsfacq_plan_t plan;
        if (dmpsfacq_build_plan(&plan, dmx, dmy, camx, camy, p_incaldir) != 0)
        {
            fprintf(stderr, "[dmpsfacq] ERROR: failed to build probe plan\n");
            ret           = RETURN_FAILURE;
            processloopOK = 0;
            break;
        }

        const uint32_t nfr  = plan.count;
        const uint32_t navg = (p_n_avg >= 1u) ? p_n_avg : 1u;
        const uint32_t ndis = (p_n_discard >= 1u) ? p_n_discard : 1u;

        float  *dm_saved  = (float *) calloc(nact, sizeof(float));
        float  *dm_out    = (float *) calloc((size_t) nfr * nact, sizeof(float));
        float  *psf_out   = (float *) calloc((size_t) nfr * npix_c, sizeof(float));
        float  *var_out   = (float *) calloc((size_t) nfr * npix_c, sizeof(float));
        float  *fr_tmp    = (float *) calloc(npix_c, sizeof(float));
        double *mean_buf  = (double *) calloc(npix_c, sizeof(double));
        double *m2_buf    = (double *) calloc(npix_c, sizeof(double));
        double *half1_buf = (double *) calloc(npix_c, sizeof(double));
        double *meta_tbl  = (double *) calloc((size_t) nfr * DMPSF_META_COLS, sizeof(double));

        if (!dm_saved || !dm_out || !psf_out || !var_out || !fr_tmp ||
            !mean_buf || !m2_buf || !half1_buf || !meta_tbl)
        {
            free(dm_saved); free(dm_out); free(psf_out); free(var_out);
            free(fr_tmp); free(mean_buf); free(m2_buf); free(half1_buf); free(meta_tbl);
            dmpsfacq_plan_free(&plan);
            ret           = RETURN_FAILURE;
            processloopOK = 0;
            break;
        }

        /* Save pre-acquisition DM channel state so we always restore cleanly */
        dmpsfacq_read_stream_f32(dm_img.im, dm_saved, nact);

        /* Acquire dedicated camera semaphore slot */
        int semidx = ImageStreamIO_getsemwaitindex(psf_img.im, 0);
        if (semidx < 0) semidx = 0;

        uint32_t acquired   = 0;
        uint32_t sat_cnt    = 0;
        double   max_settle = 0.0;
        int      aborted    = 0;

        if (p_verbose > 0)
        {
            printf("[dmpsfacq] Starting %u probes on DM '%s' (%ux%u) -> PSF '%s' (%ux%u) "
                   "wait=%.1f ms discard=%u avg=%u lam=%.3f um\n",
                   nfr, p_streamdm, dmx, dmy, p_streampsf, camx, camy,
                   p_wait_ms, ndis, navg, p_lambda_um);
        }

        for (uint32_t k = 0; k < nfr; k++)
        {
            if (dmpsfacq_stop_requested(processinfo))
            {
                aborted = 1;
                break;
            }

            /* 1. Write DM probe command (additive to saved channel baseline) */
            float *cmd_k = plan.dm_cmds + (size_t) k * nact;
            for (size_t i = 0; i < nact; i++)
            {
                dm_out[(size_t) k * nact + i] = dm_saved[i] + cmd_k[i];
            }
            const double t_dm = dmpsfacq_now_s();
            dmpsfacq_write_dm_stream(dm_img.im, dm_out + (size_t) k * nact, nact);

            /* 2. Wait user-selectable DM settling duration */
            if (dmpsfacq_sleep_ms(p_wait_ms, processinfo) != 0)
            {
                aborted = 1;
                break;
            }

            /* 3. Flush queued semaphore count & discard transition frames */
            ImageStreamIO_semflush(psf_img.im, semidx);
            for (uint32_t d = 0; d < ndis; d++)
            {
                if (dmpsfacq_semwait_timeout(psf_img.im, semidx, p_timeout_s, processinfo) != 0)
                {
                    fprintf(stderr, "[dmpsfacq] ERROR: camera timeout waiting for discard frame %u/%u on probe %u\n",
                            d + 1u, ndis, k);
                    aborted = 1;
                    break;
                }
            }
            if (aborted) break;

            /* Record exact DM command applied (or total combined DM stream if configured) */
            if (use_dmtot)
            {
                dmpsfacq_read_stream_f32(dmtot_img.im, dm_out + (size_t) k * nact, nact);
            }
            else
            {
                memcpy(dm_out + (size_t) k * nact, cmd_k, nact * sizeof(float));
            }

            /* 4. Average settled frames with Welford online mean/variance & settling check */
            memset(mean_buf, 0, npix_c * sizeof(double));
            memset(m2_buf, 0, npix_c * sizeof(double));
            memset(half1_buf, 0, npix_c * sizeof(double));
            const uint32_t h1 = (navg >= 2u) ? (navg / 2u) : 1u;
            int            sat_this = 0;
            double         t_psf    = dmpsfacq_now_s();

            for (uint32_t a = 0; a < navg; a++)
            {
                if (dmpsfacq_semwait_timeout(psf_img.im, semidx, p_timeout_s, processinfo) != 0)
                {
                    fprintf(stderr, "[dmpsfacq] ERROR: camera timeout on probe %u avg %u/%u\n",
                            k, a + 1u, navg);
                    aborted = 1;
                    break;
                }
                if (a == 0u) t_psf = dmpsfacq_now_s();
                dmpsfacq_read_stream_f32(psf_img.im, fr_tmp, npix_c);

                const double inv_n = 1.0 / (double) (a + 1u);
                for (size_t i = 0; i < npix_c; i++)
                {
                    if (p_sat_thresh > 0.0 && (double) fr_tmp[i] >= p_sat_thresh)
                    {
                        sat_this = 1;
                    }
                    const double v = (double) fr_tmp[i] - ((dark != NULL) ? (double) dark[i] : 0.0);
                    const double d = v - mean_buf[i];
                    mean_buf[i]   += d * inv_n;
                    m2_buf[i]     += d * (v - mean_buf[i]);
                    if (a < h1)
                    {
                        half1_buf[i] += v;
                    }
                }
            }
            if (aborted) break;

            /* Compute settling drift metric (first half vs second half of averaged frames) */
            double settle_num = 0.0, settle_den = 0.0, flux_sum = 0.0;
            float *p_dst = psf_out + (size_t) k * npix_c;
            float *v_dst = var_out + (size_t) k * npix_c;
            const double inv_var_d = (navg > 1u) ? (1.0 / (double) (navg - 1u)) : 0.0;
            const uint32_t h2      = navg - h1;

            for (size_t i = 0; i < npix_c; i++)
            {
                p_dst[i]  = (float) mean_buf[i];
                v_dst[i]  = (float) (m2_buf[i] * inv_var_d);
                if (mean_buf[i] > 0.0) flux_sum += mean_buf[i];
                if (navg >= 2u && h2 > 0u)
                {
                    const double m1 = half1_buf[i] / (double) h1;
                    const double m2 = (mean_buf[i] * (double) navg - half1_buf[i]) / (double) h2;
                    const double df = m2 - m1;
                    settle_num     += df * df;
                    settle_den     += mean_buf[i] * mean_buf[i];
                }
            }
            const double settle_rms = (settle_den > 1.0e-12) ? sqrt(settle_num / settle_den) : 0.0;
            if (settle_rms > max_settle) max_settle = settle_rms;
            if (sat_this) sat_cnt++;

            double *mrow = meta_tbl + (size_t) k * DMPSF_META_COLS;
            mrow[0]      = (double) plan.meta[k].probe_type;
            mrow[1]      = plan.meta[k].fx;
            mrow[2]      = plan.meta[k].fy;
            mrow[3]      = plan.meta[k].phase_rad;
            mrow[4]      = plan.meta[k].amp;
            mrow[5]      = t_dm;
            mrow[6]      = t_psf;
            mrow[7]      = flux_sum;
            mrow[8]      = settle_rms;
            mrow[9]      = (double) sat_this;

            acquired++;
            o_progress = (float) (100.0 * (double) acquired / (double) nfr);
        }

        /* Always restore DM channel to pre-acquisition state */
        dmpsfacq_write_dm_stream(dm_img.im, dm_saved, nact);

        if (aborted || acquired < 2u)
        {
            fprintf(stderr, "[dmpsfacq] Aborted after %u/%u probes (DM restored)\n", acquired, nfr);
            ret = RETURN_FAILURE;
        }
        else if (dmpsf_mkdir_p(p_outdir) != 0)
        {
            fprintf(stderr, "[dmpsfacq] ERROR: cannot create outdir '%s'\n", p_outdir);
            ret = RETURN_FAILURE;
        }
        else
        {
            char path[DMPSF_PATH_MAX];
            long dm_ax[3]   = { (long) dmx, (long) dmy, (long) acquired };
            long psf_ax[3]  = { (long) camx, (long) camy, (long) acquired };
            long meta_ax[2] = { DMPSF_META_COLS, (long) acquired };

            snprintf(path, sizeof(path), "%s/dm_cube.fits", p_outdir);
            int wrc = dmpsf_fits_write_f32(path, dm_out, 3, dm_ax);
            snprintf(path, sizeof(path), "%s/psf_cube.fits", p_outdir);
            wrc |= dmpsf_fits_write_f32(path, psf_out, 3, psf_ax);
            if (navg >= 2u)
            {
                snprintf(path, sizeof(path), "%s/psf_var.fits", p_outdir);
                wrc |= dmpsf_fits_write_f32(path, var_out, 3, psf_ax);
            }
            snprintf(path, sizeof(path), "%s/frame_meta.fits", p_outdir);
            wrc |= dmpsf_fits_write_f64(path, meta_tbl, 2, meta_ax);

            snprintf(path, sizeof(path), "%s/acq_meta.json", p_outdir);
            FILE *fp = fopen(path, "wb");
            if (fp)
            {
                fprintf(fp,
                        "{\n"
                        "  \"streamdm\": \"%s\",\n  \"streampsf\": \"%s\",\n"
                        "  \"dmx\": %u,\n  \"dmy\": %u,\n  \"camx\": %u,\n  \"camy\": %u,\n"
                        "  \"nframes\": %u,\n  \"lambda_um\": %.8f,\n  \"wait_ms\": %.3f,\n"
                        "  \"n_discard\": %u,\n  \"n_avg\": %u,\n"
                        "  \"sat_frames\": %u,\n  \"max_settle_rms\": %.6e,\n"
                        "  \"incaldir\": \"%s\",\n  \"flatten_ncpa\": %d\n}\n",
                        p_streamdm, p_streampsf, dmx, dmy, camx, camy, acquired, p_lambda_um,
                        p_wait_ms, ndis, navg, sat_cnt, max_settle, p_incaldir,
                        (p_flatten_ncpa != 0) ? 1 : 0);
                fclose(fp);
            }

            if (wrc != 0)
            {
                fprintf(stderr, "[dmpsfacq] ERROR: failed writing telemetry FITS into '%s'\n", p_outdir);
                ret = RETURN_FAILURE;
            }
            else
            {
                o_nframes    = acquired;
                o_sat_frames = sat_cnt;
                o_max_settle = (float) max_settle;
                if (p_verbose > 0)
                {
                    printf("[dmpsfacq] Saved %u synchronized DM+PSF probes to '%s' "
                           "(sat_frames=%u, max_settle_rms=%.4e)\n",
                           acquired, p_outdir, sat_cnt, max_settle);
                }
            }
        }

        free(dm_saved); free(dm_out); free(psf_out); free(var_out);
        free(fr_tmp); free(mean_buf); free(m2_buf); free(half1_buf); free(meta_tbl);
        dmpsfacq_plan_free(&plan);
        processloopOK = 0;
    }
    MILK_PROCINFO_END(self)

    free(dark);

    if (dcfpsptr != NULL)
    {
        fpsresync_modvar_to_fps(dcfpsptr, dcfpsbindings, dcfpsnbindings);
    }

    DEBUG_TRACE_FEXIT();
    return ret;
}

const MILK_RUNNABLE runnable_DMpsfCalib_dmpsfacq = {
    .kind    = MILK_RUNNABLE_FPS,
    .app     = { .fps_name         = "dmpsfacq",
                 .cmdkey           = "dmpsfacq",
                 .description      = "Acquire settled synchronized DM and focal-plane PSF telemetry",
                 .description_long = "Drives DM calibration probes with user-selectable settling "
                                     "wait time (.wait_ms), averages settled linear PSF camera "
                                     "frames, and saves synchronized telemetry cubes for dmpsfcal "
                                     "(with optional adaptive refinement via .incaldir)." },
    .srcfile = __FILE__,
    MILK_PARAMS_REF(dmpsfacq),
    .compute = dmpsfacq_compute,
};
EXPORT_FPSEXEC(cacao, "dmpsfacq", runnable_DMpsfCalib_dmpsfacq);
