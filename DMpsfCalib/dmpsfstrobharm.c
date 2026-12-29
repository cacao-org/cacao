// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

// MILK_CMAKE_REQUEST_CFITSIO
// MILK_CMAKE_MANDATE_LAPACKE
// MILK_CMAKE_REQUEST_BLAS

/**
 * @file    dmpsfstrobharm.c
 * @brief   Phase-2B frequency-domain stroboscopic harmonic lock-in DM vibration sweeper
 *
 * Drives continuous sinusoidal DM excitation at frequencies f_drive far above camera Nyquist
 * (f_drive >> f_cam / 2), auto-snapping each frequency so the stroboscopic beat alias lands
 * cleanly away from DC and f_cam / 2, and performs streaming 3x3 exact least-squares complex
 * lock-in demodulation alongside static-subtracted mean excess (incoherent speckle-excess
 * fallback when T_exp * f_drive >= 0.45).
 *
 * Supports two synchronization modes:
 *   1. Deterministic lockstep (.trigstream set): advances DM command phase on every trigger tick
 *      (ideal for hardware clocks and cacaosim master ticks).
 *   2. Wall-clock pacing (.trigstream empty): spawns a high-rate monotonic DM pacer thread
 *      (CLOCK_MONOTONIC TIMER_ABSTIME + final spinus wait) while capturing timestamped PSF frames.
 *
 * When .invibdir is provided, automatically reads previously detected resonances (f0, zeta) from
 * vib_summary.json and executes a dense coarse-to-fine resonance-zoom sweep around each peak.
 */

#ifndef _GNU_SOURCE
#    define _GNU_SOURCE
#endif

#include <errno.h>
#include <math.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#ifdef __linux__
#    include <sys/prctl.h>
#endif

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
#include "internal/dmpsf_mft.h"
#include "internal/dmpsf_io.h"
#include "internal/dmpsf_bootstrap.h"
#include "internal/dmpsf_strob.h"

#if defined(__x86_64__) || defined(__i386__)
#    include <immintrin.h>
#    define DMPSF_CPU_PAUSE() _mm_pause()
#else
#    define DMPSF_CPU_PAUSE() ((void) 0)
#endif

#ifndef M_PI
#    define M_PI 3.14159265358979323846
#endif

/* ================================================================
 * 1.  FPS PARAMETERS
 * ============================================================= */

static char     p_caldir[FUNCTION_PARAMETER_STRMAXLEN]     = "";
static char     p_invibdir[FUNCTION_PARAMETER_STRMAXLEN]   = "";
static char     p_streamdm[FUNCTION_PARAMETER_STRMAXLEN]   = "dm00disp";
static char     p_streampsf[FUNCTION_PARAMETER_STRMAXLEN]  = "csim_fpcam";
static char     p_trigstream[FUNCTION_PARAMETER_STRMAXLEN] = "";
static char     p_modecube[FUNCTION_PARAMETER_STRMAXLEN]   = "";
static char     p_darkfits[FUNCTION_PARAMETER_STRMAXLEN]   = "";
static char     p_outdir[FUNCTION_PARAMETER_STRMAXLEN]     = "./dmpsf_vib_tlm";

static double   p_cam_hz      = 0.0;    /* <=0 -> auto-measure */
static double   p_dm_hz       = 4000.0; /* DM update / trigger clock rate [Hz] */
static double   p_texp_us     = 0.0;    /* <=0 -> 1e6 / cam_hz */
static double   p_fmin_hz     = 100.0;
static double   p_fmax_hz     = 2000.0;
static uint32_t p_nfreq       = 24;
static double   p_zoom_bw_sig = 3.5;    /* resonance zoom half-width in units of zeta*f0 */
static uint32_t p_nwin_fr        = 32;     /* camera frames demodulated per point (0=auto) */
static uint32_t p_settle_fr      = 1;      /* min camera frames discarded after freq change */
static double   p_settle_ms      = 25.0;   /* physical DM ringdown settle time [ms] */
static uint32_t p_cam_sub        = 1;      /* optional camera decimation stride (>=1) */
static uint32_t p_spinus         = 50;     /* wall-clock busy-wait threshold [us] */
static int64_t  p_use_atime      = 1;      /* ON: prefer hardware md->atime when valid */
static double   p_max_jitter_rad = 0.5;    /* auto-fallback to incoherent if 2*pi*f*jitter > this */
static double   p_amp            = 0.05;   /* sinusoidal excitation amplitude [DM cmd units] */
static double   p_bias_defoc     = 0.025;  /* static defocus diversity bias [cmd/act^2] */
static uint32_t p_bias_mode      = 0;      /* 0=auto(heterodyne for sine,defoc else), 1=defoc, 2=zero */
static uint32_t p_n_automodes    = 4;      /* auto Fourier modes when .modecube empty */
static double   p_timeout_s      = 5.0;
static int64_t  p_verbose        = 1;

static uint32_t o_nsamples   = 0;
static float    o_cam_hz     = 0.0f;
static float    o_jitter_us  = 0.0f;
static uint32_t o_used_atime = 0;
static float    o_progress   = 0.0f;

#define FPS_PARAMS_DMPSFSTROBHARM(X)                                                               \
    X(".caldir", p_caldir, FPTYPE_DIRNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,             \
      "Phase-1 DMpsfCalib bundle directory (optional, used for FOV/gain scaling)")                 \
    X(".invibdir", p_invibdir, FPTYPE_DIRNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,         \
      "optional prior Phase-2 vibration bundle for coarse-to-fine resonance zoom")                 \
    X(".streamdm", p_streamdm, FPTYPE_STREAMNAME, 1,                                               \
      FPFLAG_DEFAULT_INPUT | FPFLAG_PRIMARY_CLI_INPUT, "target DM command SHM stream")             \
    X(".streampsf", p_streampsf, FPTYPE_STREAMNAME, 1,                                             \
      FPFLAG_DEFAULT_INPUT | FPFLAG_PRIMARY_CLI_INPUT, "focal-plane PSF camera SHM stream")        \
    X(".outdir", p_outdir, FPTYPE_DIRNAME, 1, FPFLAG_DEFAULT_INPUT | FPFLAG_PRIMARY_CLI_INPUT,     \
      "output stroboscopic sweep telemetry directory")                                             \
    X(".trigstream", p_trigstream, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,  \
      "optional fast clock SHM stream for deterministic lockstep DM stepping")                     \
    X(".modecube", p_modecube, FPTYPE_FITSFILENAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,    \
      "optional DM excitation modes 3D FITS [dmx, dmy, N_m] (empty = auto Fourier basis)")         \
    X(".darkfits", p_darkfits, FPTYPE_FITSFILENAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,    \
      "optional 2D camera dark FITS subtracted from PSF frames")                                   \
    X(".cam_hz", &p_cam_hz, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,            \
      "known camera frame rate [Hz] (0 = auto-measure)")                                           \
    X(".dm_hz", &p_dm_hz, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,              \
      "DM update / trigger clock rate [Hz] (default 4000)")                                        \
    X(".texp_us", &p_texp_us, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,          \
      "camera exposure integration width [us] (0 = 1e6 / cam_hz)")                                 \
    X(".fmin_hz", &p_fmin_hz, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,          \
      "minimum harmonic sweep frequency [Hz]")                                                     \
    X(".fmax_hz", &p_fmax_hz, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,          \
      "maximum harmonic sweep frequency [Hz]")                                                     \
    X(".nfreq", &p_nfreq, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,               \
      "number of frequencies per mode")                                                            \
    X(".zoom_bw_sig", &p_zoom_bw_sig, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,  \
      "resonance zoom half-width in units of zeta*f0 when .invibdir is set")                       \
    X(".nwin_fr", &p_nwin_fr, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,           \
      "camera frames demodulated per (mode, freq) point (0 = auto ~0.25s in 12..64)")              \
    X(".settle_fr", &p_settle_fr, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,       \
      "minimum camera frames discarded after each frequency step")                                 \
    X(".settle_ms", &p_settle_ms, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,      \
      "physical DM ringdown settle time [ms] (scales frame count with cam_hz; 0 = settle_fr only)") \
    X(".cam_sub", &p_cam_sub, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,           \
      "camera frame decimation stride (>=1, e.g. 40 emulates 100 Hz short-exposure shutter)")       \
    X(".spinus", &p_spinus, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,             \
      "wall-clock busy-wait threshold [us]")                                                       \
    X(".use_atime", &p_use_atime, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,        \
      "ON: prefer ImageStreamIO md->atime acquisition timestamps when active & lower jitter")      \
    X(".max_jitter_rad", &p_max_jitter_rad, FPTYPE_FLOAT64, 0,                                     \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                     \
      "phase-jitter threshold [rad] above which frequency auto-falls back to incoherent (0=off)")  \
    X(".amp", &p_amp, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                  \
      "sinusoidal DM excitation amplitude [cmd units]")                                            \
    X(".bias_defoc", &p_bias_defoc, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,    \
      "static defocus diversity bias coefficient [cmd / act^2]")                                   \
    X(".bias_mode", &p_bias_mode, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,       \
      "0=auto (heterodyne sine / defocus), 1=defocus, 2=zero (incoherent)")                        \
    X(".n_automodes", &p_n_automodes, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,   \
      "auto Fourier spatial-frequency modes when .modecube is empty (1..8)")                       \
    X(".timeout_s", &p_timeout_s, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,      \
      "semaphore timeout [s]")                                                                     \
    X(".verbose", &p_verbose, FPTYPE_INT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,            \
      "diagnostic verbosity (0=quiet, 1=summary)")                                                 \
    X(".out.nsamples", &o_nsamples, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                       \
      "total (mode, freq) points acquired")                                                        \
    X(".out.cam_hz", &o_cam_hz, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                          \
      "effective camera sampling rate [Hz]")                                                       \
    X(".out.jitter_us", &o_jitter_us, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                    \
      "measured camera arrival timestamp RMS jitter [us]")                                         \
    X(".out.used_atime", &o_used_atime, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                   \
      "timestamp source: 0=monotonic wakeup, 1=md->atime(REALTIME), 2=md->atime(MONOTONIC)")       \
    X(".out.progress", &o_progress, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                      \
      "sweep progress [0..100 pct]")

MILK_PARAMS_DEFINE(dmpsfstrobharm, FPS_PARAMS_DMPSFSTROBHARM);

/* ================================================================
 * 2.  Timing, SHM Read/Write & Wall-Clock DM Pacer Thread
 * ============================================================= */

static inline uint64_t sh_now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t) ts.tv_sec * 1000000000ULL + (uint64_t) ts.tv_nsec;
}

static inline uint64_t sh_now_realtime_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    return (uint64_t) ts.tv_sec * 1000000000ULL + (uint64_t) ts.tv_nsec;
}

static inline uint64_t sh_ts_to_ns(struct timespec ts)
{
    if (ts.tv_sec <= 0 && ts.tv_nsec <= 0)
    {
        return 0ULL;
    }
    return (uint64_t) ts.tv_sec * 1000000000ULL + (uint64_t) ts.tv_nsec;
}

static inline int sh_stop_requested(PROCESSINFO *pi)
{
    if (processinfo_stop_signal())
    {
        return 1;
    }
    return (pi != NULL && pi->CTRLval == 3) ? 1 : 0;
}

static void sh_sleep_until_ns(uint64_t target_ns, uint32_t spin_us, PROCESSINFO *pi)
{
    uint64_t now = sh_now_ns();
    if (now >= target_ns)
    {
        return;
    }
    const uint64_t spin_ns = (uint64_t) spin_us * 1000ULL;
    if (target_ns - now > spin_ns)
    {
        const uint64_t  wake = target_ns - spin_ns;
        struct timespec ts;
        ts.tv_sec  = (time_t) (wake / 1000000000ULL);
        ts.tv_nsec = (long) (wake % 1000000000ULL);
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL);
    }
    while (sh_now_ns() < target_ns)
    {
        if (sh_stop_requested(pi))
        {
            return;
        }
        DMPSF_CPU_PAUSE();
    }
}

static int sh_semwait_timeout(IMAGE *im, int semidx, double timeout_s, PROCESSINFO *pi)
{
    const uint64_t deadline = sh_now_ns() + (uint64_t) (timeout_s * 1.0e9);
    for (;;)
    {
        if (sh_stop_requested(pi))
        {
            return -2;
        }
        const uint64_t now = sh_now_ns();
        if (now >= deadline)
        {
            return -1;
        }
        const uint64_t rem_ns  = deadline - now;
        const uint64_t step_ns = (rem_ns > 100000000ULL) ? 100000000ULL : rem_ns;
        struct timespec ts;
        clock_gettime(CLOCK_REALTIME, &ts);
        uint64_t nsec = (uint64_t) ts.tv_nsec + step_ns;
        ts.tv_sec    += (time_t) (nsec / 1000000000ULL);
        ts.tv_nsec    = (long) (nsec % 1000000000ULL);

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

static void sh_write_dm(IMAGE *dm_im, const float *cmd, size_t nact)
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

static void sh_read_f32(const IMAGE *im, float *MILK_RESTRICT dst, size_t n)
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

/* Wall-clock pacer thread state */
typedef struct
{
    IMAGE           *dm_im;
    uint32_t         nact;
    double           dm_hz;
    uint32_t         spin_us;
    PROCESSINFO     *pi;
    const float     *orig_dm;
    const float     *cur_bias;
    const float     *cur_mode;
    double           cur_amp;
    double           cur_freq_hz;
    uint64_t         t0_ns;
    volatile int     active;
    volatile int     quit;
    pthread_mutex_t  mtx;
    float           *cmd_buf;
} sh_pacer_t;

static void *sh_pacer_thread_fn(void *arg)
{
    sh_pacer_t *pc = (sh_pacer_t *) arg;
#ifdef __linux__
    (void) prctl(PR_SET_TIMERSLACK, 1000UL, 0, 0, 0);
#endif
    const uint64_t dt_ns = (uint64_t) llround(1.0e9 / fmax(pc->dm_hz, 10.0));
    uint64_t       next  = sh_now_ns();

    while (!pc->quit)
    {
        int          act = 0;
        const float *bias = NULL, *mode = NULL;
        double       amp = 0.0, freq = 0.0;
        uint64_t     t0 = 0;

        pthread_mutex_lock(&pc->mtx);
        act  = pc->active;
        bias = pc->cur_bias;
        mode = pc->cur_mode;
        amp  = pc->cur_amp;
        freq = pc->cur_freq_hz;
        t0   = pc->t0_ns;
        pthread_mutex_unlock(&pc->mtx);

        if (!act)
        {
            struct timespec req = { 0, 500000L }; /* 0.5 ms idle */
            nanosleep(&req, NULL);
            next = sh_now_ns();
            continue;
        }

        const uint64_t now = sh_now_ns();
        const double   t_s = (now >= t0) ? ((double) (now - t0) * 1.0e-9) : 0.0;
        const float    cs  = (float) (amp * cos(2.0 * M_PI * freq * t_s));
        for (uint32_t a = 0; a < pc->nact; a++)
        {
            pc->cmd_buf[a] = pc->orig_dm[a] + bias[a] + cs * mode[a];
        }
        sh_write_dm(pc->dm_im, pc->cmd_buf, pc->nact);

        next += dt_ns;
        if (next < now)
        {
            next = now + dt_ns;
        }
        sh_sleep_until_ns(next, pc->spin_us, pc->pi);
    }
    return NULL;
}

/* ================================================================
 * 3.  Resonance-Zoom Schedule Reader (.invibdir)
 * ============================================================= */

static int sh_load_prior_resonances(
    const char *invibdir,
    double     *f0_out,
    double     *zeta_out,
    int         max_r)
{
    if (invibdir == NULL || invibdir[0] == '\0')
    {
        return 0;
    }
    char path[DMPSF_PATH_MAX];
    snprintf(path, sizeof(path), "%s/vib_summary.json", invibdir);
    char *txt = dmpsf_read_text_file(path);
    if (!txt)
    {
        return 0;
    }
    int         cnt = 0;
    const char *p   = txt;
    while (cnt < max_r)
    {
        const char *kf = strstr(p, "\"f0_hz\"");
        if (!kf) break;
        const char *cf = strchr(kf, ':');
        if (!cf) break;
        double f0 = strtod(cf + 1, NULL);
        const char *kz = strstr(cf, "\"zeta\"");
        double z = 0.08;
        if (kz && (kz - cf) < 160)
        {
            const char *cz = strchr(kz, ':');
            if (cz) z = strtod(cz + 1, NULL);
        }
        if (f0 > 10.0 && f0 < 5.0e4 && z > 1.0e-3 && z < 2.0)
        {
            f0_out[cnt]   = f0;
            zeta_out[cnt] = z;
            cnt++;
        }
        p = cf + 1;
    }
    free(txt);
    return cnt;
}

static void sh_build_freq_grid(
    double   f_lo_lim,
    double   f_hi_lim,
    uint32_t nfreq,
    double   cam_hz,
    uint32_t nwin_fr,
    int      has_zoom,
    double   zoom_f0,
    double   zoom_zeta,
    double   zoom_bw_sig,
    double  *f_out,
    double  *fbeat_out)
{
    double lo = fmax(f_lo_lim, 5.0);
    double hi = fmax(f_hi_lim, lo + 10.0);
    int    log_scale = 1;
    if (has_zoom && zoom_f0 > 10.0)
    {
        const double bw = fmax(zoom_bw_sig * fmax(zoom_zeta, 0.025) * zoom_f0, 0.06 * zoom_f0);
        lo        = fmax(f_lo_lim, zoom_f0 - bw);
        hi        = fmin(f_hi_lim, zoom_f0 + bw);
        if (hi <= lo + 20.0)
        {
            lo = fmax(f_lo_lim, zoom_f0 * 0.85);
            hi = fmin(f_hi_lim, zoom_f0 * 1.15);
        }
        log_scale = 0; /* linear dense grid across resonance peak */
    }
    for (uint32_t j = 0; j < nfreq; j++)
    {
        const double frac = (nfreq > 1u) ? ((double) j / (double) (nfreq - 1u)) : 0.5;
        const double fraw = log_scale
                                ? exp(log(lo) + (log(hi) - log(lo)) * frac)
                                : (lo + (hi - lo) * frac);
        f_out[j] = dmpsf_snap_beat_freq(fraw, cam_hz, nwin_fr, &fbeat_out[j]);
    }
}

/* ================================================================
 * 4.  Main Stroboscopic Harmonic Sweeper Runnable
 * ============================================================= */

static MILK_HOT errno_t dmpsfstrobharm_compute(const MILK_RUNNABLE *self)
{
    if (p_streamdm[0] == '\0' || p_streampsf[0] == '\0' || p_outdir[0] == '\0')
    {
        fprintf(stderr, "[dmpsfstrobharm] ERROR: .streamdm, .streampsf, and .outdir are required\n");
        return RETURN_FAILURE;
    }

    MILK_PROCINFO_INIT(self);
    PROCESSINFO *pi = processinfo;

    IMAGE dm_im, psf_im, trig_im;
    memset(&dm_im, 0, sizeof(dm_im));
    memset(&psf_im, 0, sizeof(psf_im));
    memset(&trig_im, 0, sizeof(trig_im));

    int dm_open = 0, psf_open = 0, trig_open = 0;
    int psf_sem = -1, trig_sem = -1;

    float  *orig_dm  = NULL;
    float  *dark_buf = NULL;
    float  *modes    = NULL;
    float  *biases   = NULL;
    double *mode_fx  = NULL;
    double *mode_fy  = NULL;
    float  *ref_psfs = NULL;
    float  *Z_re_all = NULL;
    float  *Z_im_all = NULL;
    float  *dI_all   = NULL;
    double *meta_all = NULL;
    float  *frame_f  = NULL;
    float  *cmd_tmp  = NULL;
    double *s0_acc   = NULL;
    double *sc_acc   = NULL;
    double *ss_acc   = NULL;
    double *f_grid   = NULL;
    double *fb_grid  = NULL;

    sh_pacer_t pacer;
    memset(&pacer, 0, sizeof(pacer));
    pthread_t pacer_tid     = 0;
    int       pacer_started = 0;

    errno_t ret = RETURN_FAILURE;

    MILK_PROCINFO_LOOPSTART(self);
    {
        if (ImageStreamIO_openIm(&dm_im, p_streamdm) != IMAGESTREAMIO_SUCCESS)
        {
            fprintf(stderr, "[dmpsfstrobharm] ERROR: cannot open DM stream '%s'\n", p_streamdm);
            goto cleanup;
        }
        dm_open = 1;
        if (ImageStreamIO_openIm(&psf_im, p_streampsf) != IMAGESTREAMIO_SUCCESS)
        {
            fprintf(stderr, "[dmpsfstrobharm] ERROR: cannot open PSF stream '%s'\n", p_streampsf);
            goto cleanup;
        }
        psf_open = 1;

        const int use_lockstep = (p_trigstream[0] != '\0' && strcmp(p_trigstream, "none") != 0) ? 1 : 0;
        if (use_lockstep)
        {
            if (ImageStreamIO_openIm(&trig_im, p_trigstream) != IMAGESTREAMIO_SUCCESS)
            {
                fprintf(stderr, "[dmpsfstrobharm] ERROR: cannot open trig stream '%s'\n", p_trigstream);
                goto cleanup;
            }
            trig_open = 1;
            trig_sem  = ImageStreamIO_getsemwaitindex(&trig_im, 0);
            if (trig_sem < 0) trig_sem = 0;
        }

        psf_sem = ImageStreamIO_getsemwaitindex(&psf_im, 0);
        if (psf_sem < 0) psf_sem = 0;

        const uint32_t dmx    = (uint32_t) dm_im.md->size[0];
        const uint32_t dmy    = (dm_im.md->naxis >= 2) ? (uint32_t) dm_im.md->size[1] : 1u;
        const uint32_t nact   = dmx * dmy;
        const uint32_t camx   = (uint32_t) psf_im.md->size[0];
        const uint32_t camy   = (psf_im.md->naxis >= 2) ? (uint32_t) psf_im.md->size[1] : 1u;
        const size_t   npix_c = (size_t) camx * (size_t) camy;

        orig_dm = (float *) calloc(nact, sizeof(float));
        cmd_tmp = (float *) calloc(nact, sizeof(float));
        frame_f = (float *) calloc(npix_c, sizeof(float));
        s0_acc  = (double *) calloc(npix_c, sizeof(double));
        sc_acc  = (double *) calloc(npix_c, sizeof(double));
        ss_acc  = (double *) calloc(npix_c, sizeof(double));
        if (!orig_dm || !cmd_tmp || !frame_f || !s0_acc || !sc_acc || !ss_acc)
        {
            goto cleanup;
        }
        sh_read_f32(&dm_im, orig_dm, nact);

        /* Optional dark FITS */
        if (p_darkfits[0] != '\0' && strcmp(p_darkfits, "none") != 0)
        {
            int  na = 0;
            long ax[3] = { 1, 1, 1 };
            if (dmpsf_fits_read_f32(p_darkfits, &dark_buf, &na, ax) != 0 ||
                (size_t) ax[0] * (size_t) ax[1] != npix_c)
            {
                fprintf(stderr, "[dmpsfstrobharm] WARNING: ignoring mismatched dark '%s'\n", p_darkfits);
                free(dark_buf);
                dark_buf = NULL;
            }
        }

        /* 1. Determine effective camera frame rate, arrival jitter, md->atime domain & exposure */
        const uint32_t cam_sub    = (p_cam_sub >= 1u) ? p_cam_sub : 1u;
        const double   dm_hz      = (p_dm_hz > 10.0) ? p_dm_hz : 4000.0;
        const double   dt_dm      = 1.0 / dm_hz;
        double         cam_hz     = p_cam_hz;
        double         jitter_s   = 0.0;
        int            atime_mode = 0; /* 0=monotonic wakeup, 1=atime(REALTIME), 2=atime(MONOTONIC) */

        if (use_lockstep)
        {
            if (cam_hz <= 1.0e-3)
            {
                /* Measure exact ticks per PSF frame in lockstep simulation time */
                ImageStreamIO_semflush(&trig_im, trig_sem);
                uint64_t prev_p = psf_im.md->cnt0;
                uint64_t t_first = 0, t_last = 0;
                int      seen = 0;
                for (int guard = 0; guard < 20000 && seen < 6; guard++)
                {
                    if (sh_semwait_timeout(&trig_im, trig_sem, p_timeout_s, pi) != 0) break;
                    if (psf_im.md->cnt0 != prev_p)
                    {
                        prev_p = psf_im.md->cnt0;
                        if (seen == 0) t_first = trig_im.md->cnt0;
                        t_last = trig_im.md->cnt0;
                        seen++;
                    }
                }
                if (seen >= 2 && t_last > t_first)
                {
                    const double ticks_per_fr = (double) (t_last - t_first) / (double) (seen - 1);
                    cam_hz                    = dm_hz / (ticks_per_fr * (double) cam_sub);
                }
                else
                {
                    cam_hz = dm_hz / (double) cam_sub;
                }
            }
        }
        else
        {
            /* Wall-clock startup probe: measure framerate, arrival jitter, and md->atime domain */
            enum { SH_PROBE_MAX = 64 };
            uint64_t pr_cnt[SH_PROBE_MAX];
            double   pr_wake_s[SH_PROBE_MAX];
            double   pr_atime_s[SH_PROBE_MAX];
            int      n_pr       = 0;
            int      n_at_inc   = 0;
            int      n_at_real  = 0;
            int      n_at_mono  = 0;
            uint64_t prev_at_ns = 0;
            uint64_t t_probe0   = 0;

            ImageStreamIO_semflush(&psf_im, psf_sem);
            if (sh_semwait_timeout(&psf_im, psf_sem, p_timeout_s, pi) != 0)
            {
                fprintf(stderr, "[dmpsfstrobharm] ERROR: timeout waiting for PSF stream\n");
                goto cleanup;
            }
            t_probe0 = sh_now_ns();
            while (n_pr < SH_PROBE_MAX)
            {
                const uint64_t w_ns = sh_now_ns();
                const uint64_t r_ns = sh_now_realtime_ns();
                const uint64_t a_ns = sh_ts_to_ns(psf_im.md->atime);
                pr_cnt[n_pr]        = psf_im.md->cnt0;
                pr_wake_s[n_pr]     = (double) (w_ns - t_probe0) * 1.0e-9;
                pr_atime_s[n_pr]    = (double) a_ns * 1.0e-9;

                if (a_ns > 0ULL)
                {
                    const uint64_t d_real = (a_ns > r_ns) ? (a_ns - r_ns) : (r_ns - a_ns);
                    const uint64_t d_mono = (a_ns > w_ns) ? (a_ns - w_ns) : (w_ns - a_ns);
                    if (d_real < 10000000000ULL)
                    {
                        n_at_real++;
                    }
                    else if (d_mono < 10000000000ULL)
                    {
                        n_at_mono++;
                    }
                    if (n_pr > 0 && a_ns > prev_at_ns)
                    {
                        n_at_inc++;
                    }
                }
                prev_at_ns = a_ns;
                n_pr++;

                const uint64_t el_ns = w_ns - t_probe0;
                if ((el_ns >= 350000000ULL && n_pr >= 12) || (el_ns >= 1000000000ULL && n_pr >= 6))
                {
                    break;
                }
                if (sh_semwait_timeout(&psf_im, psf_sem, p_timeout_s, pi) != 0)
                {
                    break;
                }
            }

            double hz_wake = 100.0, jit_wake = 0.0;
            const int wake_ok =
                (dmpsf_estimate_ts_rate_jitter(pr_cnt, pr_wake_s, n_pr, &hz_wake, &jit_wake) == 0);
            jitter_s = wake_ok ? jit_wake : 0.0;

            /* Prefer hardware md->atime when enabled, actively advancing, and not noisier than wakeup */
            if (p_use_atime != 0 && n_pr >= 4 && n_at_inc >= (3 * (n_pr - 1)) / 4)
            {
                int cand_mode = 0;
                if (n_at_real >= (3 * n_pr) / 4)
                {
                    cand_mode = 1;
                }
                else if (n_at_mono >= (3 * n_pr) / 4)
                {
                    cand_mode = 2;
                }
                if (cand_mode != 0)
                {
                    double hz_at = 0.0, jit_at = 0.0;
                    if (dmpsf_estimate_ts_rate_jitter(pr_cnt, pr_atime_s, n_pr, &hz_at, &jit_at) == 0 &&
                        (!wake_ok || jit_at <= 1.25 * jit_wake + 2.0e-5))
                    {
                        atime_mode = cand_mode;
                        jitter_s   = jit_at;
                        hz_wake    = hz_at;
                    }
                }
            }

            if (cam_hz <= 1.0e-3)
            {
                cam_hz = (wake_ok && hz_wake > 0.1) ? (hz_wake / (double) cam_sub) : 100.0;
            }
        }

        const double   texp_s        = (p_texp_us > 1.0e-3) ? (p_texp_us * 1.0e-6)
                                                            : (1.0 / (cam_hz * (double) cam_sub));
        const uint32_t eff_settle_fr = dmpsf_compute_settle_frames(cam_hz, p_settle_fr, p_settle_ms);
        o_cam_hz                     = (float) cam_hz;
        o_jitter_us                  = (float) (jitter_s * 1.0e6);
        o_used_atime                 = (uint32_t) atime_mode;

        /* 2. Build excitation mode basis & per-mode static diversity bias */
        uint32_t nmodes = 0;
        if (p_modecube[0] != '\0' && strcmp(p_modecube, "none") != 0)
        {
            int  na = 0;
            long ax[3] = { 1, 1, 1 };
            if (dmpsf_fits_read_f32(p_modecube, &modes, &na, ax) != 0 ||
                (uint32_t) ax[0] != dmx || (uint32_t) ax[1] != dmy)
            {
                fprintf(stderr, "[dmpsfstrobharm] ERROR: invalid .modecube '%s'\n", p_modecube);
                goto cleanup;
            }
            nmodes  = (na >= 3) ? (uint32_t) ax[2] : 1u;
            mode_fx = (double *) calloc(nmodes, sizeof(double));
            mode_fy = (double *) calloc(nmodes, sizeof(double));
            biases  = (float *) calloc((size_t) nmodes * nact, sizeof(float));
            if (!mode_fx || !mode_fy || !biases) goto cleanup;

            /* Auto-classify each mode's spatial frequency (0 if non-Fourier) */
            const double cx = 0.5 * (double) (dmx - 1u);
            const double cy = 0.5 * (double) (dmy - 1u);
            for (uint32_t m = 0; m < nmodes; m++)
            {
                if (p_bias_mode != 2u)
                {
                    /* Defocus diversity bias */
                    double r2m = 0.0;
                    for (uint32_t iy = 0; iy < dmy; iy++)
                        for (uint32_t ix = 0; ix < dmx; ix++)
                            r2m += ((double) ix - cx) * ((double) ix - cx) +
                                   ((double) iy - cy) * ((double) iy - cy);
                    r2m /= (double) nact;
                    float *bm = biases + (size_t) m * nact;
                    for (uint32_t iy = 0; iy < dmy; iy++)
                    {
                        const double dy = (double) iy - cy;
                        for (uint32_t ix = 0; ix < dmx; ix++)
                        {
                            const double dx = (double) ix - cx;
                            bm[iy * dmx + ix] = (float) (p_bias_defoc * ((dx * dx + dy * dy) - r2m));
                        }
                    }
                }
            }
        }
        else
        {
            /* Auto-generate clean Fourier spatial-frequency modes spanning thin-plate dispersion */
            nmodes = (p_n_automodes >= 1u && p_n_automodes <= 8u) ? p_n_automodes : 4u;
            /* Check calibrated FOV limit from Phase-1 caldir if provided */
            double f_fov_min = 0.12;
            double f_fov_max = 0.30;
            int    has_cal_mtf = 0;
            int    c_ifm = 0;
            double c_sx = 0.52, c_sy = 0.52, c_th = 0.0, c_k2 = 0.0, c_k4 = 0.0, c_sg = 0.45;
            if (p_caldir[0] != '\0')
            {
                char mp[DMPSF_PATH_MAX];
                snprintf(mp, sizeof(mp), "%s/cal_meta.json", p_caldir);
                char *txt = dmpsf_read_text_file(mp);
                if (txt)
                {
                    double s_M = 0.0, v = 0.0;
                    if (dmpsf_json_find_double(txt, "plate_scale_px_per_cyc", &s_M) == 0 && s_M > 2.0)
                    {
                        const double min_half = 0.5 * (double) ((camx < camy) ? camx : camy) - 5.0;
                        f_fov_min             = fmin(0.14, fmax(0.08, 3.8 / s_M));
                        f_fov_max             = fmin(0.30, fmax(0.18, min_half / s_M));
                    }
                    if (dmpsf_json_find_double(txt, "if_model", &v) == 0) c_ifm = (int) llround(v);
                    if (dmpsf_json_find_double(txt, "if_sig_x", &v) == 0 && v > 0.05) { c_sx = v; has_cal_mtf = 1; }
                    if (dmpsf_json_find_double(txt, "if_sig_y", &v) == 0 && v > 0.05) c_sy = v;
                    if (dmpsf_json_find_double(txt, "if_theta", &v) == 0) c_th = v;
                    if (dmpsf_json_find_double(txt, "if_k2", &v) == 0) c_k2 = v;
                    if (dmpsf_json_find_double(txt, "if_k4", &v) == 0) c_k4 = v;
                    if (dmpsf_json_find_double(txt, "if_sig_g", &v) == 0 && v > 0.02) c_sg = v;
                    free(txt);
                }
            }
            modes   = (float *) calloc((size_t) nmodes * nact, sizeof(float));
            biases  = (float *) calloc((size_t) nmodes * nact, sizeof(float));
            mode_fx = (double *) calloc(nmodes, sizeof(double));
            mode_fy = (double *) calloc(nmodes, sizeof(double));
            if (!modes || !biases || !mode_fx || !mode_fy) goto cleanup;

            const double cx = 0.5 * (double) (dmx - 1u);
            const double cy = 0.5 * (double) (dmy - 1u);
            double       r2m = 0.0;
            for (uint32_t iy = 0; iy < dmy; iy++)
                for (uint32_t ix = 0; ix < dmx; ix++)
                    r2m += ((double) ix - cx) * ((double) ix - cx) +
                           ((double) iy - cy) * ((double) iy - cy);
            r2m /= (double) nact;

            for (uint32_t m = 0; m < nmodes; m++)
            {
                const double frac = (nmodes > 1u) ? ((double) m / (double) (nmodes - 1u)) : 0.0;
                const double frad = f_fov_min + (f_fov_max - f_fov_min) * frac;
                const double ang  = (double) (m % 3u) * (M_PI / 6.0);
                mode_fx[m]        = frad * cos(ang);
                mode_fy[m]        = frad * sin(ang);

                /* Calibrated MTF amplitude equalization boosts high-f speckle SNR cleanly */
                double mtf_scale = 1.0;
                if (has_cal_mtf)
                {
                    double mtf = 1.0;
                    if (c_ifm == DMPSF_IF_BIHARMONIC)
                    {
                        const double q2 = (2.0 * M_PI * frad) * (2.0 * M_PI * frad);
                        mtf             = exp(-0.5 * c_sg * c_sg * q2) /
                                          fmax(1.0 + c_k2 * q2 + c_k4 * q2 * q2, 1.0);
                    }
                    else
                    {
                        const double fu = cos(c_th) * mode_fx[m] + sin(c_th) * mode_fy[m];
                        const double fv = -sin(c_th) * mode_fx[m] + cos(c_th) * mode_fy[m];
                        mtf             = exp(-2.0 * M_PI * M_PI *
                                              (c_sx * c_sx * fu * fu + c_sy * c_sy * fv * fv));
                    }
                    mtf_scale = fmin(3.5, 1.0 / fmax(mtf, 0.25));
                }

                float *vm         = modes + (size_t) m * nact;
                float *bm         = biases + (size_t) m * nact;
                for (uint32_t iy = 0; iy < dmy; iy++)
                {
                    const double dy = (double) iy - cy;
                    for (uint32_t ix = 0; ix < dmx; ix++)
                    {
                        const double dx = (double) ix - cx;
                        const double cv = cos(2.0 * M_PI * (mode_fx[m] * dx + mode_fy[m] * dy));
                        /* Scale mode pattern by mtf_scale so effective amp = p_amp * mtf_scale */
                        vm[iy * dmx + ix] = (float) (mtf_scale * cv);
                        if (p_bias_mode == 0u)
                        {
                            /* Static same-frequency heterodyne speckle bias (MTF-equalized) */
                            const double b_amp = fmax(3.0 * p_amp, 0.035) * mtf_scale;
                            bm[iy * dmx + ix]  = (float) (b_amp * cv);
                        }
                        else if (p_bias_mode == 1u)
                        {
                            bm[iy * dmx + ix] = (float) (p_bias_defoc * ((dx * dx + dy * dy) - r2m));
                        }
                    }
                }
            }
        }

        /* 3. Optional prior resonance zoom targets from .invibdir */
        double prior_f0[DMPSF_VIB_MAX_MODES], prior_z[DMPSF_VIB_MAX_MODES];
        const int n_prior = sh_load_prior_resonances(p_invibdir, prior_f0, prior_z, DMPSF_VIB_MAX_MODES);

        const uint32_t nfreq  = (p_nfreq >= 2u) ? p_nfreq : 16u;
        const uint32_t nwin   = dmpsf_compute_nwin_frames(cam_hz, p_nwin_fr);
        const uint32_t ntot   = nmodes * nfreq;

        ref_psfs = (float *) calloc((size_t) nmodes * npix_c, sizeof(float));
        Z_re_all = (float *) calloc((size_t) ntot * npix_c, sizeof(float));
        Z_im_all = (float *) calloc((size_t) ntot * npix_c, sizeof(float));
        dI_all   = (float *) calloc((size_t) ntot * npix_c, sizeof(float));
        meta_all = (double *) calloc((size_t) ntot * DMPSF_SWEEP_META_COLS, sizeof(double));
        f_grid   = (double *) calloc(nfreq, sizeof(double));
        fb_grid  = (double *) calloc(nfreq, sizeof(double));
        if (!ref_psfs || !Z_re_all || !Z_im_all || !dI_all || !meta_all || !f_grid || !fb_grid)
        {
            goto cleanup;
        }

        if (p_verbose > 0)
        {
            printf("[dmpsfstrobharm] Sweep: %u modes x %u freqs (cam=%.1f Hz, dm=%.1f Hz, "
                   "texp=%.1f us, settle=%u fr, nwin=%u fr, jitter=%.1f us, atime=%d, %s, zoom=%d)\n",
                   nmodes, nfreq, cam_hz, dm_hz, texp_s * 1.0e6, eff_settle_fr, nwin,
                   jitter_s * 1.0e6, atime_mode, use_lockstep ? "lockstep" : "wallclock", n_prior > 0);
        }

        /* Start wall-clock pacer thread if not in lockstep mode */
        if (!use_lockstep)
        {
            pacer.dm_im   = &dm_im;
            pacer.nact    = nact;
            pacer.dm_hz   = dm_hz;
            pacer.spin_us = p_spinus;
            pacer.pi      = pi;
            pacer.orig_dm = orig_dm;
            pacer.cmd_buf = (float *) calloc(nact, sizeof(float));
            if (!pacer.cmd_buf) goto cleanup;
            pthread_mutex_init(&pacer.mtx, NULL);
            if (pthread_create(&pacer_tid, NULL, sh_pacer_thread_fn, &pacer) != 0)
            {
                fprintf(stderr, "[dmpsfstrobharm] ERROR: failed to spawn DM pacer thread\n");
                goto cleanup;
            }
            pacer_started = 1;
        }

        /* 4. Execute stroboscopic sweep mode by mode */
        uint32_t sample_idx = 0;
        for (uint32_t m = 0; m < nmodes; m++)
        {
            if (sh_stop_requested(pi)) break;

            const float *vm   = modes + (size_t) m * nact;
            const float *bm   = biases + (size_t) m * nact;
            float       *refp = ref_psfs + (size_t) m * npix_c;

            /* 4a. Acquire static baseline reference PSF at u = orig_dm + bm */
            if (!use_lockstep)
            {
                pthread_mutex_lock(&pacer.mtx);
                pacer.active = 0;
                pthread_mutex_unlock(&pacer.mtx);
            }
            for (uint32_t a = 0; a < nact; a++) cmd_tmp[a] = orig_dm[a] + bm[a];
            sh_write_dm(&dm_im, cmd_tmp, nact);

            const uint32_t n_ref_set = (eff_settle_fr >= 2u) ? eff_settle_fr : 2u;
            const uint32_t n_ref_avg = 16u;
            memset(s0_acc, 0, npix_c * sizeof(double));
            if (use_lockstep)
            {
                ImageStreamIO_semflush(&trig_im, trig_sem);
                uint64_t prev_p = psf_im.md->cnt0;
                uint32_t raw_fr = 0, got_set = 0, got_avg = 0;
                while (got_avg < n_ref_avg && !sh_stop_requested(pi))
                {
                    if (sh_semwait_timeout(&trig_im, trig_sem, p_timeout_s, pi) != 0) goto cleanup;
                    if (psf_im.md->cnt0 != prev_p)
                    {
                        prev_p = psf_im.md->cnt0;
                        raw_fr++;
                        if ((raw_fr % cam_sub) != 0u) continue;
                        if (got_set < n_ref_set)
                        {
                            got_set++;
                            continue;
                        }
                        sh_read_f32(&psf_im, frame_f, npix_c);
                        for (size_t i = 0; i < npix_c; i++)
                        {
                            double v = (double) frame_f[i] - ((dark_buf != NULL) ? (double) dark_buf[i] : 0.0);
                            s0_acc[i] += v;
                        }
                        got_avg++;
                    }
                }
            }
            else
            {
                ImageStreamIO_semflush(&psf_im, psf_sem);
                for (uint32_t k = 0; k < (n_ref_set + n_ref_avg) * cam_sub; k++)
                {
                    if (sh_semwait_timeout(&psf_im, psf_sem, p_timeout_s, pi) != 0) goto cleanup;
                    if (((k + 1u) % cam_sub) != 0u) continue;
                    const uint32_t eff = (k + 1u) / cam_sub - 1u;
                    if (eff < n_ref_set) continue;
                    sh_read_f32(&psf_im, frame_f, npix_c);
                    for (size_t i = 0; i < npix_c; i++)
                    {
                        double v = (double) frame_f[i] - ((dark_buf != NULL) ? (double) dark_buf[i] : 0.0);
                        s0_acc[i] += v;
                    }
                }
            }
            for (size_t i = 0; i < npix_c; i++) refp[i] = (float) (s0_acc[i] / (double) n_ref_avg);

            /* 4b. Build frequency schedule for this mode (coarse or resonance-zoomed) */
            const int has_z = (n_prior > 0) ? 1 : 0;
            const double zf = (m < (uint32_t) n_prior) ? prior_f0[m] : ((n_prior > 0) ? prior_f0[0] : 0.0);
            const double zz = (m < (uint32_t) n_prior) ? prior_z[m]  : ((n_prior > 0) ? prior_z[0]  : 0.08);
            sh_build_freq_grid(p_fmin_hz, p_fmax_hz, nfreq, cam_hz, nwin,
                               has_z, zf, zz, p_zoom_bw_sig, f_grid, fb_grid);

            /* 4c. Sweep frequencies */
            for (uint32_t jf = 0; jf < nfreq; jf++)
            {
                if (sh_stop_requested(pi)) break;

                const double f_drv  = f_grid[jf];
                const double f_beat = fb_grid[jf];
                const double w_drv  = 2.0 * M_PI * f_drv;

                memset(s0_acc, 0, npix_c * sizeof(double));
                memset(sc_acc, 0, npix_c * sizeof(double));
                memset(ss_acc, 0, npix_c * sizeof(double));
                double G3[9] = { 0.0 };

                if (use_lockstep)
                {
                    ImageStreamIO_semflush(&trig_im, trig_sem);
                    const uint64_t tick0  = trig_im.md->cnt0;
                    uint64_t       prev_p = psf_im.md->cnt0;
                    uint32_t       raw_fr = 0, got_set = 0, got_win = 0;

                    while (got_win < nwin && !sh_stop_requested(pi))
                    {
                        if (sh_semwait_timeout(&trig_im, trig_sem, p_timeout_s, pi) != 0) goto cleanup;
                        const uint64_t tcur = trig_im.md->cnt0;
                        const double   t_s  = (double) (tcur - tick0) * dt_dm;
                        const float    cs   = (float) (p_amp * cos(w_drv * t_s));
                        for (uint32_t a = 0; a < nact; a++)
                        {
                            cmd_tmp[a] = orig_dm[a] + bm[a] + cs * vm[a];
                        }
                        sh_write_dm(&dm_im, cmd_tmp, nact);

                        if (psf_im.md->cnt0 != prev_p)
                        {
                            prev_p = psf_im.md->cnt0;
                            raw_fr++;
                            if ((raw_fr % cam_sub) != 0u) continue;
                            if (got_set < eff_settle_fr)
                            {
                                got_set++;
                                continue;
                            }
                            /* Mid-exposure timestamp of the just-completed PSF integration */
                            const double t_mid = t_s - 0.5 * texp_s;
                            const double cval  = cos(w_drv * t_mid);
                            const double sval  = sin(w_drv * t_mid);
                            G3[0] += 1.0;        G3[1] += cval;        G3[2] += sval;
                            G3[3] += cval;       G3[4] += cval * cval; G3[5] += cval * sval;
                            G3[6] += sval;       G3[7] += cval * sval; G3[8] += sval * sval;

                            sh_read_f32(&psf_im, frame_f, npix_c);
                            for (size_t i = 0; i < npix_c; i++)
                            {
                                const double v = (double) frame_f[i] -
                                                 ((dark_buf != NULL) ? (double) dark_buf[i] : 0.0);
                                s0_acc[i] += v;
                                sc_acc[i] += cval * v;
                                ss_acc[i] += sval * v;
                            }
                            got_win++;
                        }
                    }
                }
                else
                {
                    const uint64_t t0_ns  = sh_now_ns();
                    const uint64_t rt0_ns = sh_now_realtime_ns();
                    pthread_mutex_lock(&pacer.mtx);
                    pacer.cur_bias    = bm;
                    pacer.cur_mode    = vm;
                    pacer.cur_amp     = p_amp;
                    pacer.cur_freq_hz = f_drv;
                    pacer.t0_ns       = t0_ns;
                    pacer.active      = 1;
                    pthread_mutex_unlock(&pacer.mtx);

                    ImageStreamIO_semflush(&psf_im, psf_sem);
                    uint32_t raw_fr = 0, got_set = 0, got_win = 0;
                    while (got_win < nwin && !sh_stop_requested(pi))
                    {
                        if (sh_semwait_timeout(&psf_im, psf_sem, p_timeout_s, pi) != 0) goto cleanup;
                        raw_fr++;
                        if ((raw_fr % cam_sub) != 0u) continue;
                        if (got_set < eff_settle_fr)
                        {
                            got_set++;
                            continue;
                        }
                        const uint64_t now_ns   = sh_now_ns();
                        const double   t_wake_s = (double) ((int64_t) now_ns - (int64_t) t0_ns) * 1.0e-9;
                        double         t_end_s  = t_wake_s;
                        if (atime_mode != 0)
                        {
                            const uint64_t a_ns = sh_ts_to_ns(psf_im.md->atime);
                            if (a_ns > 0ULL)
                            {
                                const uint64_t ref_ns = (atime_mode == 1) ? rt0_ns : t0_ns;
                                const double   t_at   = (double) ((int64_t) a_ns - (int64_t) ref_ns) * 1.0e-9;
                                if (fabs(t_at - t_wake_s) < 0.5)
                                {
                                    t_end_s = t_at;
                                }
                            }
                        }
                        const double   t_mid = t_end_s - 0.5 * texp_s;
                        const double   cval  = cos(w_drv * t_mid);
                        const double   sval  = sin(w_drv * t_mid);
                        G3[0] += 1.0;        G3[1] += cval;        G3[2] += sval;
                        G3[3] += cval;       G3[4] += cval * cval; G3[5] += cval * sval;
                        G3[6] += sval;       G3[7] += cval * sval; G3[8] += sval * sval;

                        sh_read_f32(&psf_im, frame_f, npix_c);
                        for (size_t i = 0; i < npix_c; i++)
                        {
                            const double v = (double) frame_f[i] -
                                             ((dark_buf != NULL) ? (double) dark_buf[i] : 0.0);
                            s0_acc[i] += v;
                            sc_acc[i] += cval * v;
                            ss_acc[i] += sval * v;
                        }
                        got_win++;
                    }
                }

                /* Invert 3x3 normal matrix G3 once for exact jitter-immune lock-in demodulation */
                double Ginv[9];
                memset(Ginv, 0, sizeof(Ginv));
                for (int col = 0; col < 3; col++)
                {
                    double e[3] = { 0.0, 0.0, 0.0 };
                    double x[3] = { 0.0, 0.0, 0.0 };
                    double A3[9];
                    memcpy(A3, G3, sizeof(A3));
                    A3[0] += 1.0e-9; A3[4] += 1.0e-9; A3[8] += 1.0e-9;
                    e[col] = 1.0;
                    if (dmpsf_solve_nxn(3, A3, e, x) == 0)
                    {
                        Ginv[0 * 3 + col] = x[0];
                        Ginv[1 * 3 + col] = x[1];
                        Ginv[2 * 3 + col] = x[2];
                    }
                }

                float *zr = Z_re_all + (size_t) sample_idx * npix_c;
                float *zi = Z_im_all + (size_t) sample_idx * npix_c;
                float *di = dI_all + (size_t) sample_idx * npix_c;
                double z_energy = 0.0, inc_energy = 0.0;
                for (size_t i = 0; i < npix_c; i++)
                {
                    const double b0 = s0_acc[i], bc = sc_acc[i], bs = ss_acc[i];
                    const double a0 = Ginv[0] * b0 + Ginv[1] * bc + Ginv[2] * bs;
                    const double ac = Ginv[3] * b0 + Ginv[4] * bc + Ginv[5] * bs;
                    const double as = Ginv[6] * b0 + Ginv[7] * bc + Ginv[8] * bs;
                    /* Convention: Re(H * exp(+iwt)) = H_re*cos - H_im*sin -> Z_re=ac, Z_im=-as */
                    zr[i] = (float) ac;
                    zi[i] = (float) (-as);
                    di[i] = (float) (a0 - (double) refp[i]);
                    z_energy   += ac * ac + as * as;
                    inc_energy += (double) di[i] * (double) di[i];
                }

                const double jitter_rad = 2.0 * M_PI * f_drv * jitter_s;
                const int    jitter_ok  = (use_lockstep || p_max_jitter_rad <= 0.0 ||
                                           jitter_rad <= p_max_jitter_rad)
                                              ? 1
                                              : 0;
                const int    coh_ok     = (texp_s * f_drv < 0.45 && p_bias_mode != 2u && jitter_ok) ? 1 : 0;
                double      *row    = meta_all + (size_t) sample_idx * DMPSF_SWEEP_META_COLS;
                row[0]  = (double) m;
                row[1]  = f_drv;
                row[2]  = f_beat;
                row[3]  = p_amp;
                row[4]  = mode_fx[m];
                row[5]  = mode_fy[m];
                row[6]  = texp_s * 1.0e6;
                row[7]  = cam_hz;
                row[8]  = dm_hz;
                row[9]  = (double) coh_ok;
                row[10] = (double) nwin;
                row[11] = sqrt(coh_ok ? z_energy : inc_energy);

                sample_idx++;
                o_nsamples = sample_idx;
                o_progress = 100.0f * (float) sample_idx / (float) ntot;
            }
        }

        /* Stop wall-clock pacer and restore original DM immediately */
        if (pacer_started)
        {
            pthread_mutex_lock(&pacer.mtx);
            pacer.active = 0;
            pacer.quit   = 1;
            pthread_mutex_unlock(&pacer.mtx);
            pthread_join(pacer_tid, NULL);
            pthread_mutex_destroy(&pacer.mtx);
            pacer_started = 0;
        }
        sh_write_dm(&dm_im, orig_dm, nact);

        if (sample_idx == 0u)
        {
            fprintf(stderr, "[dmpsfstrobharm] ERROR: no sweep points acquired\n");
            goto cleanup;
        }

        /* 5. Write self-contained sweep directory */
        if (dmpsf_mkdir_p(p_outdir) != 0)
        {
            fprintf(stderr, "[dmpsfstrobharm] ERROR: cannot create '%s'\n", p_outdir);
            goto cleanup;
        }
        char fpath[DMPSF_PATH_MAX];
        long ax_z[3]   = { (long) camx, (long) camy, (long) sample_idx };
        long ax_ref[3] = { (long) camx, (long) camy, (long) nmodes };
        long ax_m[3]   = { (long) dmx, (long) dmy, (long) nmodes };
        long ax_mt[2]  = { DMPSF_SWEEP_META_COLS, (long) sample_idx };

        snprintf(fpath, sizeof(fpath), "%s/sweep_Z_re.fits", p_outdir);
        if (dmpsf_fits_write_f32(fpath, Z_re_all, 3, ax_z) != 0) goto cleanup;
        snprintf(fpath, sizeof(fpath), "%s/sweep_Z_im.fits", p_outdir);
        if (dmpsf_fits_write_f32(fpath, Z_im_all, 3, ax_z) != 0) goto cleanup;
        snprintf(fpath, sizeof(fpath), "%s/sweep_dI_inc.fits", p_outdir);
        if (dmpsf_fits_write_f32(fpath, dI_all, 3, ax_z) != 0) goto cleanup;
        snprintf(fpath, sizeof(fpath), "%s/sweep_ref_psf.fits", p_outdir);
        if (dmpsf_fits_write_f32(fpath, ref_psfs, 3, ax_ref) != 0) goto cleanup;
        snprintf(fpath, sizeof(fpath), "%s/sweep_inmodes.fits", p_outdir);
        if (dmpsf_fits_write_f32(fpath, modes, 3, ax_m) != 0) goto cleanup;
        snprintf(fpath, sizeof(fpath), "%s/sweep_bias.fits", p_outdir);
        if (dmpsf_fits_write_f32(fpath, biases, 3, ax_m) != 0) goto cleanup;
        snprintf(fpath, sizeof(fpath), "%s/sweep_meta.fits", p_outdir);
        if (dmpsf_fits_write_f64(fpath, meta_all, 2, ax_mt) != 0) goto cleanup;

        snprintf(fpath, sizeof(fpath), "%s/sweep_info.json", p_outdir);
        FILE *fp = fopen(fpath, "w");
        if (fp)
        {
            fprintf(fp,
                    "{\n"
                    "  \"streamdm\": \"%s\",\n"
                    "  \"streampsf\": \"%s\",\n"
                    "  \"dmx\": %u,\n"
                    "  \"dmy\": %u,\n"
                    "  \"camx\": %u,\n"
                    "  \"camy\": %u,\n"
                    "  \"nmodes\": %u,\n"
                    "  \"nsamples\": %u,\n"
                    "  \"cam_hz\": %.6f,\n"
                    "  \"dm_hz\": %.6f,\n"
                    "  \"texp_us\": %.4f,\n"
                    "  \"settle_fr\": %u,\n"
                    "  \"nwin_fr\": %u,\n"
                    "  \"jitter_us\": %.3f,\n"
                    "  \"atime_mode\": %d,\n"
                    "  \"lockstep\": %d,\n"
                    "  \"zoomed\": %d\n"
                    "}\n",
                    p_streamdm, p_streampsf, dmx, dmy, camx, camy, nmodes, sample_idx,
                    cam_hz, dm_hz, texp_s * 1.0e6, eff_settle_fr, nwin,
                    jitter_s * 1.0e6, atime_mode, use_lockstep, n_prior > 0);
            fclose(fp);
        }

        if (p_verbose > 0)
        {
            printf("[dmpsfstrobharm] Saved %u stroboscopic sweep points to '%s'\n", sample_idx, p_outdir);
        }
        ret           = RETURN_SUCCESS;
        processloopOK = 0;
    }

cleanup:
    processloopOK = 0;
    MILK_PROCINFO_END(self);

    if (pacer_started)
    {
        pthread_mutex_lock(&pacer.mtx);
        pacer.active = 0;
        pacer.quit   = 1;
        pthread_mutex_unlock(&pacer.mtx);
        pthread_join(pacer_tid, NULL);
        pthread_mutex_destroy(&pacer.mtx);
    }
    if (dm_open && orig_dm != NULL)
    {
        sh_write_dm(&dm_im, orig_dm, (size_t) dm_im.md->size[0] *
                                         ((dm_im.md->naxis >= 2) ? (size_t) dm_im.md->size[1] : 1u));
    }
    if (trig_open) ImageStreamIO_closeIm(&trig_im);
    if (psf_open) ImageStreamIO_closeIm(&psf_im);
    if (dm_open) ImageStreamIO_closeIm(&dm_im);

    free(pacer.cmd_buf);
    free(orig_dm);
    free(dark_buf);
    free(modes);
    free(biases);
    free(mode_fx);
    free(mode_fy);
    free(ref_psfs);
    free(Z_re_all);
    free(Z_im_all);
    free(dI_all);
    free(meta_all);
    free(frame_f);
    free(cmd_tmp);
    free(s0_acc);
    free(sc_acc);
    free(ss_acc);
    free(f_grid);
    free(fb_grid);

    if (dcfpsptr != NULL)
    {
        fpsresync_modvar_to_fps(dcfpsptr, dcfpsbindings, dcfpsnbindings);
    }
    return ret;
}

const MILK_RUNNABLE runnable_DMpsfCalib_dmpsfstrobharm = {
    .kind    = MILK_RUNNABLE_FPS,
    .app     = { .fps_name         = "dmpsfstrobharm",
                 .cmdkey           = "dmpsfstrobharm",
                 .description      = "Phase-2B stroboscopic harmonic beat-frequency DM vibration sweeper",
                 .description_long = "Drives high-rate sinusoidal DM sweeps above camera Nyquist with "
                                     "coherent lock-in demodulation, long-exposure speckle-excess fallback, "
                                     "and coarse-to-fine resonance zoom." },
    .srcfile = __FILE__,
    MILK_PARAMS_REF(dmpsfstrobharm),
    .compute = dmpsfstrobharm_compute,
};

EXPORT_FPSEXEC(cacao, "dmpsfstrobharm", runnable_DMpsfCalib_dmpsfstrobharm);
