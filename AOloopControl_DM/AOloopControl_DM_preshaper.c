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
 * When idle (look-ahead buffer drained and .freerun=OFF), waits directly on .streamin's
 * semaphore for < 5 us reaction latency; while draining scheduled taps, paces strictly on
 * CLOCK_MONOTONIC TIMER_ABSTIME with tightened kernel timer slack + final spin-wait.
 */

#include <errno.h>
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
#include <time.h>
#include <unistd.h>
#ifdef _OPENMP
#    include <omp.h>
#endif

#include "milk_runnable.h"
#include "COREMOD_iofits/COREMOD_iofits.h"
#include "COREMOD_memory/COREMOD_memory.h"
#include "ImageStreamIO/ImageStruct.h"
#include "processinfo.h"
#include "milk_compiler.h"

#include "AOloopControl_DM/AOloopControl_DM.h"

#if defined(__x86_64__) || defined(__i386__)
#    include <immintrin.h>
#    define DMPS_CPU_PAUSE() _mm_pause()
#else
#    define DMPS_CPU_PAUSE() ((void) 0)
#endif

/* ================================================================
 * 1.  LOCAL PARAMETER VARIABLES
 * ============================================================= */

static char     p_streamin[FUNCTION_PARAMETER_STRMAXLEN]     = "dm01cmd";
static char     p_streamout[FUNCTION_PARAMETER_STRMAXLEN]    = "dm01disp";
static char     p_streamactual[FUNCTION_PARAMETER_STRMAXLEN] = "";
static char     p_streamdeficit[FUNCTION_PARAMETER_STRMAXLEN] = "";
static char     p_clip_diff_mask[FUNCTION_PARAMETER_STRMAXLEN] = "";
static char     p_kernelfile[FUNCTION_PARAMETER_STRMAXLEN]    = "dm_preshaper.fits";
static char     p_trigstream[FUNCTION_PARAMETER_STRMAXLEN]  = "";
static float    p_rate_hz                                   = 0.0f;
static int64_t  p_trig_sync                                 = 0;
static int64_t  p_freerun                                   = 0;
static uint32_t p_spinus                                    = 60;
static int64_t  p_enable                                    = 1;
static int64_t  p_static_enable                             = 1;
static float    p_gain                                      = 1.0f;
static int64_t  p_clip_enable                               = 0;
static int64_t  p_clip_prio_dyn                             = 1;
static float    p_clip_min                                  = -10.0f;
static float    p_clip_max                                  = 10.0f;
static float    p_clip_diff_max                                = 0.0f;
static float    p_clip_diff_gap                                = 0.0f;
static float    p_clip_slew_max                                = 0.0f;
static uint32_t p_obs_maxiter                                  = 24;
static float    p_obs_tol                                   = 1.0e-4f;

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
 * 2.  TIMING & SEMAPHORE HELPERS
 * ============================================================= */

static inline uint64_t dmps_now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t) ts.tv_sec * 1000000000ULL + (uint64_t) ts.tv_nsec;
}

static inline int dmps_exit_requested(PROCESSINFO *processinfo)
{
    return (processinfo != NULL && processinfo_exit_requested(processinfo)) ? 1 : 0;
}

static void dmps_sleep_until_ns(uint64_t target_ns, uint32_t spin_us, PROCESSINFO *processinfo)
{
    uint64_t now = dmps_now_ns();
    if (now >= target_ns)
    {
        return;
    }

    uint64_t spin_ns = (uint64_t) spin_us * 1000ULL;
    if (target_ns - now > spin_ns)
    {
        uint64_t        wake_ns = target_ns - spin_ns;
        struct timespec ts_wake;
        ts_wake.tv_sec  = (time_t) (wake_ns / 1000000000ULL);
        ts_wake.tv_nsec = (long) (wake_ns % 1000000000ULL);

        while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts_wake, NULL) == EINTR)
        {
            if (dmps_exit_requested(processinfo))
            {
                return;
            }
        }
    }

    while (dmps_now_ns() < target_ns)
    {
        if (dmps_exit_requested(processinfo))
        {
            return;
        }
        DMPS_CPU_PAUSE();
    }
}

static int dmps_semwait_ms(IMAGE *im, int semidx, uint64_t timeout_ms, PROCESSINFO *processinfo)
{
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    uint64_t add_ns = timeout_ms * 1000000ULL;
    uint64_t nsec   = (uint64_t) ts.tv_nsec + add_ns;
    ts.tv_sec      += (time_t) (nsec / 1000000000ULL);
    ts.tv_nsec      = (long) (nsec % 1000000000ULL);

    int rc = ImageStreamIO_semtimedwait(im, semidx, &ts);
    if (rc == 0)
    {
        return 0;
    }
    if (errno == EINTR && dmps_exit_requested(processinfo))
    {
        return -2;
    }
    return 1; /* timeout or interrupted */
}

typedef struct
{
    IMAGE        *im;
    int           sem_idx;
    int           is_counter; /* 1: increment counter (trig), 0: set flag (streamin) */
    volatile int *stop_flag;
    volatile int *pending;
    sem_t        *wake_sem;
    PROCESSINFO  *pinfo;
} DMPS_SEM_WATCHER;

static void *dmps_sem_watcher_fn(void *arg)
{
    DMPS_SEM_WATCHER *w = (DMPS_SEM_WATCHER *) arg;
    while (!__atomic_load_n(w->stop_flag, __ATOMIC_ACQUIRE) && !dmps_exit_requested(w->pinfo))
    {
        int wrc = dmps_semwait_ms(w->im, w->sem_idx, 20ULL, w->pinfo);
        if (wrc == -2 || __atomic_load_n(w->stop_flag, __ATOMIC_ACQUIRE) ||
            dmps_exit_requested(w->pinfo))
        {
            sem_post(w->wake_sem);
            break;
        }
        if (wrc == 0)
        {
            if (w->is_counter)
            {
                __atomic_add_fetch(w->pending, 1, __ATOMIC_RELEASE);
            }
            else
            {
                __atomic_store_n(w->pending, 1, __ATOMIC_RELEASE);
            }
            sem_post(w->wake_sem);
        }
    }
    return NULL;
}

static int dmps_wake_wait_ms(sem_t *wake_sem, uint64_t timeout_ms, PROCESSINFO *processinfo)
{
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    uint64_t add_ns = timeout_ms * 1000000ULL;
    uint64_t nsec   = (uint64_t) ts.tv_nsec + add_ns;
    ts.tv_sec      += (time_t) (nsec / 1000000000ULL);
    ts.tv_nsec      = (long) (nsec % 1000000000ULL);

    if (sem_timedwait(wake_sem, &ts) == 0)
    {
        return 0;
    }
    if (errno == EINTR && dmps_exit_requested(processinfo))
    {
        return -2;
    }
    return 1;
}

/* ================================================================
 * 3.  MEF KERNEL LOADER & RATE RESAMPLER
 * ============================================================= */

typedef struct
{
    uint32_t kmode;
    double   dt_kern_s;
    uint32_t dmx;
    uint32_t dmy;
    uint32_t n_in;
    uint32_t m_buf;
    uint32_t stencil_rad;
    uint32_t stencil_nb;
    float   *c_kern; /* KMODE 0,1: [m_buf, n_in, n_in]; 2: [m_buf]; 3: [m_buf, n_dm]; 4: [m_buf, n_dm, n_nb] */
    float   *p_fwd;  /* [n_in, n_dm] (NULL for KMODE 2, 3, 4) */
    float   *p_pinv; /* [n_in, n_dm] (NULL for KMODE 2, 3, 4) */
    int      has_s_stat;
    uint32_t sstat_rad;
    uint32_t sstat_nb;
    float   *s_stat; /* [n_dm, sstat_nb] gather stencil for f_eq = S_stat * w_des */
    int      has_a_fwd;
    int      sstat_differs; /* 1 if S_stat != A_fwd (e.g., regularized S_stat) */
    uint32_t afwd_rad;
    uint32_t afwd_nb;
    float   *a_fwd;         /* [n_dm, afwd_nb] exact SPD static forward operator (A_fwd*w=f) */
    float   *afwd_inv_diag; /* [n_dm] Jacobi preconditioner 1 / diag(A_fwd) */
    uint8_t *afwd_active;   /* [n_dm] 1 if actuator is active in A_fwd */
} DMPS_KERNEL;

static void dmps_kernel_free(DMPS_KERNEL *k)
{
    free(k->c_kern);
    free(k->p_fwd);
    free(k->p_pinv);
    free(k->s_stat);
    free(k->a_fwd);
    free(k->afwd_inv_diag);
    free(k->afwd_active);
    memset(k, 0, sizeof(*k));
}

static int dmps_load_kernel(const char *raw_path, DMPS_KERNEL *out)
{
    memset(out, 0, sizeof(*out));
    if (raw_path == NULL || raw_path[0] == '\0')
    {
        return -1;
    }
    const char *path = (raw_path[0] == '!') ? (raw_path + 1) : raw_path;

#ifdef USE_CFITSIO
    fitsfile *fptr   = NULL;
    int       status = 0;
    if (fits_open_file(&fptr, path, READONLY, &status) != 0)
    {
        fprintf(stderr, "dmpreshaper: cannot open kernel '%s' (status=%d)\n", path, status);
        return -1;
    }

    long   lval = 0;
    double dval = 0.0;
    int    kst  = 0;

    if (fits_read_key(fptr, TLONG, "KMODE", &lval, NULL, &kst) == 0)
    {
        out->kmode = (uint32_t) lval;
    }
    kst = 0;
    if (fits_read_key(fptr, TDOUBLE, "DT_SEC", &dval, NULL, &kst) == 0 && dval > 0.0)
    {
        out->dt_kern_s = dval;
    }
    else
    {
        out->dt_kern_s = 2.5e-4;
    }
    kst = 0;
    if (fits_read_key(fptr, TLONG, "DMX", &lval, NULL, &kst) == 0)
    {
        out->dmx = (uint32_t) lval;
    }
    kst = 0;
    if (fits_read_key(fptr, TLONG, "DMY", &lval, NULL, &kst) == 0)
    {
        out->dmy = (uint32_t) lval;
    }

    int  naxis    = 0;
    long naxes[3] = { 1, 1, 1 };
    fits_get_img_dim(fptr, &naxis, &status);
    fits_get_img_size(fptr, (naxis <= 3) ? naxis : 3, naxes, &status);
    if (status != 0 || naxis < 1 || naxis > 3)
    {
        fits_close_file(fptr, &status);
        return -1;
    }

    if (out->kmode > 4u)
    {
        fprintf(stderr, "dmpreshaper: unsupported KMODE=%u in '%s'\n", out->kmode, path);
        fits_close_file(fptr, &status);
        return -1;
    }

    if (out->kmode == 2u)
    {
        out->n_in  = 1u;
        out->m_buf = (naxis == 3) ? (uint32_t) naxes[2] : (uint32_t) naxes[0];
    }
    else if (out->kmode == 3u)
    {
        if (naxis != 3)
        {
            fprintf(stderr, "dmpreshaper: expected 3D [dmx, dmy, M_buf] kernel for KMODE=3\n");
            fits_close_file(fptr, &status);
            return -1;
        }
        out->dmx   = (uint32_t) naxes[0];
        out->dmy   = (uint32_t) naxes[1];
        out->n_in  = 1u;
        out->m_buf = (uint32_t) naxes[2];
    }
    else if (out->kmode == 4u)
    {
        if (naxis != 3)
        {
            fprintf(stderr, "dmpreshaper: expected 3D [N_nb, N_dm, M_buf] kernel for KMODE=4\n");
            fits_close_file(fptr, &status);
            return -1;
        }
        kst = 0;
        if (fits_read_key(fptr, TLONG, "STNCLRAD", &lval, NULL, &kst) != 0 || lval < 1 || lval > 5)
        {
            fprintf(stderr, "dmpreshaper: missing/invalid STNCLRAD header for KMODE=4\n");
            fits_close_file(fptr, &status);
            return -1;
        }
        out->stencil_rad = (uint32_t) lval;
        uint32_t s_side  = 2u * out->stencil_rad + 1u;
        out->stencil_nb  = s_side * s_side;
        if ((uint32_t) naxes[0] != out->stencil_nb ||
            (uint64_t) naxes[1] != (uint64_t) out->dmx * out->dmy)
        {
            fprintf(stderr,
                    "dmpreshaper: KMODE=4 shape mismatch [%ld,%ld,%ld] vs nb=%u dmx=%u dmy=%u\n",
                    naxes[0], naxes[1], naxes[2], out->stencil_nb, out->dmx, out->dmy);
            fits_close_file(fptr, &status);
            return -1;
        }
        out->n_in  = 1u;
        out->m_buf = (uint32_t) naxes[2];
    }
    else
    {
        if (naxis != 3 || naxes[0] != naxes[1])
        {
            fprintf(stderr, "dmpreshaper: expected square 3D kernel for KMODE=%u\n", out->kmode);
            fits_close_file(fptr, &status);
            return -1;
        }
        out->n_in  = (uint32_t) naxes[0];
        out->m_buf = (uint32_t) naxes[2];
    }

    LONGLONG n_c = (LONGLONG) naxes[0] * naxes[1] * ((naxis == 3) ? naxes[2] : 1);
    out->c_kern  = (float *) malloc(sizeof(float) * (size_t) n_c);
    if (out->c_kern == NULL)
    {
        fits_close_file(fptr, &status);
        return -1;
    }
    int anynul = 0;
    fits_read_img(fptr, TFLOAT, 1, n_c, NULL, out->c_kern, &anynul, &status);
    if (status != 0)
    {
        fits_close_file(fptr, &status);
        dmps_kernel_free(out);
        return -1;
    }

    if (out->kmode <= 1u)
    {
        int  hdutype = 0;
        long pax[3]  = { 1, 1, 1 };
        int  pnax    = 0;

        /* Extension P_FWD */
        if (fits_movnam_hdu(fptr, IMAGE_HDU, (char *) "P_FWD", 0, &status) != 0)
        {
            fprintf(stderr, "dmpreshaper: missing P_FWD extension in '%s'\n", path);
            fits_close_file(fptr, &status);
            dmps_kernel_free(out);
            return -1;
        }
        fits_get_img_dim(fptr, &pnax, &status);
        fits_get_img_size(fptr, 3, pax, &status);
        out->dmx     = (uint32_t) pax[0];
        out->dmy     = (uint32_t) pax[1];
        LONGLONG n_p = (LONGLONG) pax[0] * pax[1] * ((pnax >= 3) ? pax[2] : 1);
        out->p_fwd   = (float *) malloc(sizeof(float) * (size_t) n_p);
        if (out->p_fwd == NULL)
        {
            fits_close_file(fptr, &status);
            dmps_kernel_free(out);
            return -1;
        }
        fits_read_img(fptr, TFLOAT, 1, n_p, NULL, out->p_fwd, &anynul, &status);

        /* Extension P_PINV */
        if (fits_movnam_hdu(fptr, IMAGE_HDU, (char *) "P_PINV", 0, &status) != 0)
        {
            fprintf(stderr, "dmpreshaper: missing P_PINV extension in '%s'\n", path);
            fits_close_file(fptr, &status);
            dmps_kernel_free(out);
            return -1;
        }
        (void) hdutype;
        out->p_pinv = (float *) malloc(sizeof(float) * (size_t) n_p);
        if (out->p_pinv == NULL)
        {
            fits_close_file(fptr, &status);
            dmps_kernel_free(out);
            return -1;
        }
        fits_read_img(fptr, TFLOAT, 1, n_p, NULL, out->p_pinv, &anynul, &status);
        if (status != 0)
        {
            fits_close_file(fptr, &status);
            dmps_kernel_free(out);
            return -1;
        }
    }

    /* Optional static OPD->force zonal stencil extension S_STAT [sstat_nb, n_dm] */
    {
        int sst_st = 0;
        if (fits_movnam_hdu(fptr, IMAGE_HDU, (char *) "S_STAT", 0, &sst_st) == 0)
        {
            int  snax    = 0;
            long sax[3]  = { 1, 1, 1 };
            long srad_l  = 2;
            fits_get_img_dim(fptr, &snax, &sst_st);
            fits_get_img_size(fptr, (snax <= 3) ? snax : 3, sax, &sst_st);
            int k2 = 0;
            (void) fits_read_key(fptr, TLONG, "SSTATRAD", &srad_l, NULL, &k2);
            const uint32_t srad = (srad_l >= 1 && srad_l <= 5) ? (uint32_t) srad_l : 2u;
            const uint32_t snb  = (2u * srad + 1u) * (2u * srad + 1u);
            const uint64_t ndm  = (uint64_t) out->dmx * out->dmy;
            if (sst_st == 0 && snax == 2 && (uint32_t) sax[0] == snb && (uint64_t) sax[1] == ndm)
            {
                const size_t n_el = (size_t) snb * (size_t) ndm;
                out->s_stat       = (float *) malloc(sizeof(float) * n_el);
                if (out->s_stat != NULL)
                {
                    int any2 = 0;
                    fits_read_img(fptr, TFLOAT, 1, (LONGLONG) n_el, NULL, out->s_stat, &any2,
                                  &sst_st);
                    if (sst_st == 0)
                    {
                        out->has_s_stat = 1;
                        out->sstat_rad  = srad;
                        out->sstat_nb   = snb;
                    }
                    else
                    {
                        free(out->s_stat);
                        out->s_stat = NULL;
                    }
                }
            }
        }
    }

    /* Optional exact SPD static forward operator A_FWD [afwd_nb, n_dm] for dm01actual */
    {
        int af_st = 0;
        if (fits_movnam_hdu(fptr, IMAGE_HDU, (char *) "A_FWD", 0, &af_st) == 0)
        {
            int  fnax   = 0;
            long fax[3] = { 1, 1, 1 };
            long frad_l = 2;
            fits_get_img_dim(fptr, &fnax, &af_st);
            fits_get_img_size(fptr, (fnax <= 3) ? fnax : 3, fax, &af_st);
            int k2 = 0;
            (void) fits_read_key(fptr, TLONG, "AFWDRAD", &frad_l, NULL, &k2);
            const uint32_t frad = (frad_l >= 1 && frad_l <= 5) ? (uint32_t) frad_l : 2u;
            const uint32_t fnb  = (2u * frad + 1u) * (2u * frad + 1u);
            const uint64_t ndm  = (uint64_t) out->dmx * out->dmy;
            if (af_st == 0 && fnax == 2 && (uint32_t) fax[0] == fnb && (uint64_t) fax[1] == ndm)
            {
                const size_t n_el = (size_t) fnb * (size_t) ndm;
                out->a_fwd        = (float *) malloc(sizeof(float) * n_el);
                if (out->a_fwd != NULL)
                {
                    int any2 = 0;
                    fits_read_img(fptr, TFLOAT, 1, (LONGLONG) n_el, NULL, out->a_fwd, &any2,
                                  &af_st);
                    if (af_st == 0)
                    {
                        out->has_a_fwd = 1;
                        out->afwd_rad  = frad;
                        out->afwd_nb   = fnb;
                    }
                    else
                    {
                        free(out->a_fwd);
                        out->a_fwd = NULL;
                    }
                }
            }
        }
    }

    /* Precompute Jacobi preconditioner and check whether S_STAT differs from A_FWD */
    if (out->has_s_stat || out->has_a_fwd)
    {
        const float   *af    = out->has_a_fwd ? out->a_fwd : out->s_stat;
        const uint32_t frad  = out->has_a_fwd ? out->afwd_rad : out->sstat_rad;
        const uint32_t fnb   = out->has_a_fwd ? out->afwd_nb : out->sstat_nb;
        const uint32_t fside = 2u * frad + 1u;
        const size_t   ctr_p = (size_t) (frad * fside + frad);
        const size_t   n_dm  = (size_t) out->dmx * out->dmy;
        out->afwd_inv_diag   = (float *) calloc(n_dm, sizeof(float));
        out->afwd_active     = (uint8_t *) calloc(n_dm, sizeof(uint8_t));
        if (out->afwd_inv_diag != NULL && out->afwd_active != NULL)
        {
            for (size_t i = 0; i < n_dm; i++)
            {
                float d = af[i * fnb + ctr_p];
                if (d > 1.0e-6f)
                {
                    out->afwd_inv_diag[i] = 1.0f / d;
                    out->afwd_active[i]   = 1u;
                }
            }
        }
        out->sstat_differs = 0;
        if (out->has_s_stat && out->has_a_fwd)
        {
            if (out->sstat_rad != out->afwd_rad)
            {
                out->sstat_differs = 1;
            }
            else
            {
                const size_t n_el = n_dm * fnb;
                for (size_t i = 0; i < n_el; i++)
                {
                    if (fabsf(out->s_stat[i] - out->a_fwd[i]) > 1.0e-5f)
                    {
                        out->sstat_differs = 1;
                        break;
                    }
                }
            }
        }
    }

    fits_close_file(fptr, &status);
    return 0;
#else
    (void) path;
    fprintf(stderr, "dmpreshaper: built without CFITSIO support\n");
    return -1;
#endif
}

/**
 * Resample look-ahead kernel C(t) from dt_kern_s onto target hardware period dt_hw_s.
 * C(t) = 0 for t >= m_buf * dt_kern_s so unity DC gain is strictly preserved at any rate.
 */
static int dmps_resample_kernel(const DMPS_KERNEL *k,
                                double             dt_hw_s,
                                float            **c_hw_out,
                                uint32_t          *m_hw_out)
{
    size_t block_sz = 1u;
    if (k->kmode <= 1u)
    {
        block_sz = (size_t) k->n_in * k->n_in;
    }
    else if (k->kmode == 3u)
    {
        block_sz = (size_t) k->dmx * k->dmy;
    }
    else if (k->kmode == 4u)
    {
        block_sz = (size_t) k->dmx * k->dmy * k->stencil_nb;
    }
    const double rel_diff = fabs(dt_hw_s - k->dt_kern_s) / k->dt_kern_s;

    if (rel_diff < 1.0e-4)
    {
        float *copy = (float *) malloc(sizeof(float) * k->m_buf * block_sz);
        if (copy == NULL)
        {
            return -1;
        }
        memcpy(copy, k->c_kern, sizeof(float) * k->m_buf * block_sz);
        *c_hw_out = copy;
        *m_hw_out = k->m_buf;
        return 0;
    }

    const double dur_s = (double) k->m_buf * k->dt_kern_s;
    uint32_t     m_hw  = (uint32_t) ceil(dur_s / dt_hw_s);
    if (m_hw < 1u)
    {
        m_hw = 1u;
    }

    float *dst = (float *) calloc((size_t) m_hw * block_sz, sizeof(float));
    if (dst == NULL)
    {
        return -1;
    }

    for (uint32_t j = 0; j < m_hw; j++)
    {
        double u   = ((double) j * dt_hw_s) / k->dt_kern_s;
        size_t i0  = (size_t) floor(u);
        double f   = u - (double) i0;
        float *row = &dst[(size_t) j * block_sz];

        if (i0 >= k->m_buf)
        {
            continue; /* 0 */
        }
        const float *s0 = &k->c_kern[i0 * block_sz];
        const float *s1 = (i0 + 1 < k->m_buf) ? &k->c_kern[(i0 + 1) * block_sz] : NULL;
        const float  w0 = (float) (1.0 - f);
        const float  w1 = (float) f;
        for (size_t q = 0; q < block_sz; q++)
        {
            row[q] = w0 * s0[q] + ((s1 != NULL) ? (w1 * s1[q]) : 0.0f);
        }
    }

    *c_hw_out = dst;
    *m_hw_out = m_hw;
    return 0;
}

/* ================================================================
 * 4.  LOOK-AHEAD RING BUFFER ENGINE
 * ============================================================= */

typedef struct
{
    DMPS_KERNEL kern;
    float      *c_hw;
    uint32_t    m_hw;
    uint32_t    m_ring; /* m_hw + 1: final slot holds 0 so DM settles to exact u_base */
    uint32_t    head;
    uint32_t    active_rem;

    uint32_t dmx;
    uint32_t dmy;
    uint64_t n_dm;

    float   *w_des;
    float   *w_stat_feas;
    float   *w_feas;
    float   *w_slew;
    float   *u_base;
    float   *u_prev;
    float   *du;
    float   *u_out;
    float   *f_eq_act;
    float   *w_actual;
    float   *obs_r;
    float   *obs_z;
    float   *obs_p;
    float   *obs_ap;
    float   *dc;
    float   *ring;   /* KMODE 0,1: [m_ring, n_in]; KMODE 2,3,4: [m_ring, n_dm] */
    float   *r_cur;  /* Active current-tick dynamic correction slot [slot_len] */
    int      r_cur_nz;
    uint8_t *row_nz; /* [dmy] non-zero input row mask for fast KMODE 4 gather */

    IMGID img_in;
    IMGID img_out;
    IMGID img_actual;
    IMGID img_deficit;
    IMGID    img_trig;
    IMGID    img_dmask;
    uint8_t *diff_mask;
    int      has_diff_mask;
    uint64_t last_dmask_cnt0;
    uint64_t dmask_probe_cnt;
    int      sem_in;
    int   sem_trig;
    int   use_trig;
    int   use_actual;
    int   use_deficit;
    int   obs_warm;

    uint64_t last_in_cnt0;
    uint64_t in_cnt;
    uint64_t out_cnt;
    uint64_t clip_cnt;
    uint64_t sat_act_cnt;
    uint64_t sat_frames;
    uint64_t diff_clip_frames;
    int      w_diff_clipped;
    int      w_feas_clipped;
    int      slew_pending;
    uint32_t obs_iters;
    float    peak_corr;
    float    peak_deficit_um;
    int      prev_enable;
    int      prev_static_enable;
} DMPS_CTX;

static void dmps_apply_stencil(const float *__restrict st,
                               uint32_t                rad,
                               uint32_t                nb,
                               uint32_t                dmx,
                               uint32_t                dmy,
                               const float *__restrict in,
                               float *__restrict       out)
{
    const int dmx_i = (int) dmx;
    const int dmy_i = (int) dmy;
    const int rad_i = (int) rad;
    const int side  = 2 * rad_i + 1;

    for (int iy = 0; iy < dmy_i; iy++)
    {
        const int dy0 = (iy - rad_i < 0) ? -iy : -rad_i;
        const int dy1 = (iy + rad_i >= dmy_i) ? (dmy_i - 1 - iy) : rad_i;
        for (int ix = 0; ix < dmx_i; ix++)
        {
            const size_t i_dm = (size_t) iy * (size_t) dmx_i + (size_t) ix;
            const float *w    = &st[i_dm * nb];
            const int    dx0  = (ix - rad_i < 0) ? -ix : -rad_i;
            const int    dx1  = (ix + rad_i >= dmx_i) ? (dmx_i - 1 - ix) : rad_i;
            float        acc  = 0.0f;
            for (int dy = dy0; dy <= dy1; dy++)
            {
                const float *wrow = &w[(size_t) (dy + rad_i) * (size_t) side + (size_t) rad_i];
                const float *irow = &in[(size_t) (iy + dy) * (size_t) dmx_i + (size_t) ix];
                for (int dx = dx0; dx <= dx1; dx++)
                {
                    acc += wrow[dx] * irow[dx];
                }
            }
            out[i_dm] = acc;
        }
    }
}

static int dmps_project_diff_limit(float *__restrict         w,
                                   uint32_t                  dmx,
                                   uint32_t                  dmy,
                                   const uint8_t *__restrict act,
                                   const uint8_t *__restrict dmask,
                                   float                     dmax,
                                   float                     dmax_gap,
                                   uint32_t                  max_sweeps)
{
    if (dmax <= 0.0f || dmx < 2u || dmy < 2u)
    {
        return 0;
    }
    const int dmx_i = (int) dmx;
    const int dmy_i = (int) dmy;

    /* Fast scan: zero modification when all active 4-neighbor pairs satisfy their limit. */
    int need = 0;
    for (int y = 0; y < dmy_i && !need; y++)
    {
        const size_t row = (size_t) y * (size_t) dmx_i;
        for (int x = 0; x + 1 < dmx_i; x++)
        {
            const size_t i = row + (size_t) x;
            const size_t j = i + 1u;
            if (act != NULL && (!act[i] || !act[j]))
            {
                continue;
            }
            const float lim = (dmask == NULL || (dmask[i] && dmask[j])) ? dmax : dmax_gap;
            if (lim > 0.0f && fabsf(w[i] - w[j]) > lim)
            {
                need = 1;
                break;
            }
        }
    }
    for (int y = 0; y + 1 < dmy_i && !need; y++)
    {
        const size_t r0 = (size_t) y * (size_t) dmx_i;
        const size_t r1 = r0 + (size_t) dmx_i;
        for (int x = 0; x < dmx_i; x++)
        {
            const size_t i = r0 + (size_t) x;
            const size_t j = r1 + (size_t) x;
            if (act != NULL && (!act[i] || !act[j]))
            {
                continue;
            }
            const float lim = (dmask == NULL || (dmask[i] && dmask[j])) ? dmax : dmax_gap;
            if (lim > 0.0f && fabsf(w[i] - w[j]) > lim)
            {
                need = 1;
                break;
            }
        }
    }
    if (!need)
    {
        return 0;
    }

    /* Alternating 4-matching exact Euclidean edge projections (piston-conserving). */
    const float tol = 1.0e-4f * dmax;
    for (uint32_t sw = 0; sw < max_sweeps; sw++)
    {
        float max_ex = 0.0f;
        for (int par = 0; par < 2; par++)
        {
            for (int y = 0; y < dmy_i; y++)
            {
                const size_t row = (size_t) y * (size_t) dmx_i;
                for (int x = par; x + 1 < dmx_i; x += 2)
                {
                    const size_t i = row + (size_t) x;
                    const size_t j = i + 1u;
                    if (act != NULL && (!act[i] || !act[j]))
                    {
                        continue;
                    }
                    const float lim =
                        (dmask == NULL || (dmask[i] && dmask[j])) ? dmax : dmax_gap;
                    if (lim <= 0.0f)
                    {
                        continue;
                    }
                    float diff = w[i] - w[j];
                    if (diff > lim)
                    {
                        float ex = diff - lim;
                        if (ex > max_ex) max_ex = ex;
                        float h = 0.5f * ex;
                        w[i] -= h;
                        w[j] += h;
                    }
                    else if (diff < -lim)
                    {
                        float ex = -diff - lim;
                        if (ex > max_ex) max_ex = ex;
                        float h = 0.5f * ex;
                        w[i] += h;
                        w[j] -= h;
                    }
                }
            }
        }
        for (int par = 0; par < 2; par++)
        {
            for (int y = par; y + 1 < dmy_i; y += 2)
            {
                const size_t r0 = (size_t) y * (size_t) dmx_i;
                const size_t r1 = r0 + (size_t) dmx_i;
                for (int x = 0; x < dmx_i; x++)
                {
                    const size_t i = r0 + (size_t) x;
                    const size_t j = r1 + (size_t) x;
                    if (act != NULL && (!act[i] || !act[j]))
                    {
                        continue;
                    }
                    const float lim =
                        (dmask == NULL || (dmask[i] && dmask[j])) ? dmax : dmax_gap;
                    if (lim <= 0.0f)
                    {
                        continue;
                    }
                    float diff = w[i] - w[j];
                    if (diff > lim)
                    {
                        float ex = diff - lim;
                        if (ex > max_ex) max_ex = ex;
                        float h = 0.5f * ex;
                        w[i] -= h;
                        w[j] += h;
                    }
                    else if (diff < -lim)
                    {
                        float ex = -diff - lim;
                        if (ex > max_ex) max_ex = ex;
                        float h = 0.5f * ex;
                        w[i] += h;
                        w[j] -= h;
                    }
                }
            }
        }
        if (max_ex <= tol)
        {
            break;
        }
    }
    return 1;
}

static void dmps_poll_diff_mask(DMPS_CTX *ctx)
{
    if (p_clip_diff_mask[0] == '\0' || strcmp(p_clip_diff_mask, "none") == 0 ||
        strcmp(p_clip_diff_mask, "null") == 0)
    {
        return;
    }
    if (ctx->img_dmask.ID == -1)
    {
        if ((ctx->dmask_probe_cnt++ & 63ULL) != 0ULL)
        {
            return;
        }
        const char *shmdir = getenv("MILK_SHM_DIR");
        if (shmdir == NULL || shmdir[0] == '\0')
        {
            shmdir = "/milk/shm";
        }
        char sm_path[512];
        snprintf(sm_path, sizeof(sm_path), "%s/%s.im.shm", shmdir, p_clip_diff_mask);
        if (access(sm_path, R_OK) != 0)
        {
            return;
        }
        if (read_sharedmem_image(p_clip_diff_mask, dcimg, dcnimg) == -1)
        {
            return;
        }
        ctx->img_dmask = imgid_make_from_name(p_clip_diff_mask);
        resolveIMGID(&ctx->img_dmask, ERRMODE_NULL, dcimg, dcnimg);
        if (ctx->img_dmask.ID == -1)
        {
            return;
        }
        ctx->last_dmask_cnt0 = UINT64_MAX;
    }
    IMAGE *im = ctx->img_dmask.im;
    if (im == NULL || im->md->datatype != _DATATYPE_FLOAT ||
        (uint64_t) im->md->nelement != ctx->n_dm)
    {
        return;
    }
    if (ctx->has_diff_mask && im->md->cnt0 == ctx->last_dmask_cnt0)
    {
        return;
    }
    const uint8_t *act = ctx->kern.afwd_active;
    for (uint64_t i = 0; i < ctx->n_dm; i++)
    {
        uint8_t on        = (im->array.F[i] > 0.5f) ? 1u : 0u;
        ctx->diff_mask[i] = (act != NULL) ? (uint8_t) (on & act[i]) : on;
    }
    ctx->last_dmask_cnt0 = im->md->cnt0;
    ctx->has_diff_mask   = 1;
}

static void dmps_refresh_static_base(DMPS_CTX *ctx, int use_static, int apply_slew)
{
    memcpy(ctx->w_feas, ctx->w_des, sizeof(float) * ctx->n_dm);
    int diff_hit = 0;
    int slew_hit = 0;
    if (use_static && ctx->kern.has_s_stat && ctx->kern.s_stat != NULL)
    {
        if (p_clip_enable != 0 && p_clip_diff_max > 0.0f)
        {
            dmps_poll_diff_mask(ctx);
            const int want_mask = (p_clip_diff_mask[0] != '\0' &&
                                   strcmp(p_clip_diff_mask, "none") != 0 &&
                                   strcmp(p_clip_diff_mask, "null") != 0);
            const float dgap =
                (p_clip_diff_gap > 0.0f) ? p_clip_diff_gap : (2.0f * p_clip_diff_max);
            if (!want_mask)
            {
                diff_hit = dmps_project_diff_limit(
                    ctx->w_feas, ctx->dmx, ctx->dmy, ctx->kern.afwd_active, NULL,
                    p_clip_diff_max, p_clip_diff_max, 24u);
            }
            else if (ctx->has_diff_mask)
            {
                diff_hit = dmps_project_diff_limit(
                    ctx->w_feas, ctx->dmx, ctx->dmy, ctx->kern.afwd_active, ctx->diff_mask,
                    p_clip_diff_max, dgap, 24u);
            }
        }
        memcpy(ctx->w_stat_feas, ctx->w_feas, sizeof(float) * ctx->n_dm);
        if (apply_slew && p_clip_enable != 0 && p_clip_slew_max > 0.0f && ctx->w_slew != NULL)
        {
            const float    smax = p_clip_slew_max;
            const uint8_t *act  = ctx->kern.afwd_active;
            for (uint64_t i = 0; i < ctx->n_dm; i++)
            {
                if (act != NULL && !act[i])
                {
                    ctx->w_slew[i] = ctx->w_feas[i];
                    continue;
                }
                float dw = ctx->w_feas[i] - ctx->w_slew[i];
                if (dw > smax)
                {
                    ctx->w_feas[i] = ctx->w_slew[i] + smax;
                    slew_hit       = 1;
                }
                else if (dw < -smax)
                {
                    ctx->w_feas[i] = ctx->w_slew[i] - smax;
                    slew_hit       = 1;
                }
                ctx->w_slew[i] = ctx->w_feas[i];
            }
        }
        else if (ctx->w_slew != NULL)
        {
            memcpy(ctx->w_slew, ctx->w_feas, sizeof(float) * ctx->n_dm);
        }
        ctx->w_diff_clipped = diff_hit;
        ctx->w_feas_clipped = (diff_hit || slew_hit) ? 1 : 0;
        ctx->slew_pending   = slew_hit;
        dmps_apply_stencil(ctx->kern.s_stat, ctx->kern.sstat_rad, ctx->kern.sstat_nb, ctx->dmx,
                           ctx->dmy, ctx->w_feas, ctx->u_base);
    }
    else
    {
        memcpy(ctx->w_stat_feas, ctx->w_des, sizeof(float) * ctx->n_dm);
        if (ctx->w_slew != NULL)
        {
            memcpy(ctx->w_slew, ctx->w_des, sizeof(float) * ctx->n_dm);
        }
        ctx->w_diff_clipped = 0;
        ctx->w_feas_clipped = 0;
        ctx->slew_pending   = 0;
        memcpy(ctx->u_base, ctx->w_des, sizeof(float) * ctx->n_dm);
    }
}

static void dmps_solve_actual_opd(DMPS_CTX *ctx, int any_stat_clip, int use_static)
{
    const uint64_t n_dm = ctx->n_dm;
    float         *w    = ctx->w_actual;
    const float   *b    = ctx->f_eq_act;
    const float   *wf   = ctx->w_feas;

    if (!use_static || (!ctx->kern.has_s_stat && !ctx->kern.has_a_fwd))
    {
        memcpy(w, b, sizeof(float) * n_dm);
        ctx->obs_iters = 0u;
        ctx->obs_warm  = 1;
        return;
    }

    const uint8_t *act = ctx->kern.afwd_active;
    if ((!any_stat_clip && !ctx->kern.sstat_differs) || p_obs_maxiter == 0u)
    {
        for (uint64_t i = 0; i < n_dm; i++)
        {
            w[i] = (act != NULL && !act[i]) ? 0.0f : wf[i];
        }
        ctx->obs_iters = 0u;
        ctx->obs_warm  = 1;
        return;
    }

    /* Warm-started Jacobi-preconditioned CG solving A_FWD * w = f_eq_act */
    const float   *af    = ctx->kern.has_a_fwd ? ctx->kern.a_fwd : ctx->kern.s_stat;
    const uint32_t frad  = ctx->kern.has_a_fwd ? ctx->kern.afwd_rad : ctx->kern.sstat_rad;
    const uint32_t fnb   = ctx->kern.has_a_fwd ? ctx->kern.afwd_nb : ctx->kern.sstat_nb;
    const float   *invd  = ctx->kern.afwd_inv_diag;
    float         *r     = ctx->obs_r;
    float         *z     = ctx->obs_z;
    float         *p     = ctx->obs_p;
    float         *ap    = ctx->obs_ap;

    if (!ctx->obs_warm)
    {
        for (uint64_t i = 0; i < n_dm; i++)
        {
            w[i] = (act != NULL && !act[i]) ? 0.0f : wf[i];
        }
        ctx->obs_warm = 1;
    }

    dmps_apply_stencil(af, frad, fnb, ctx->dmx, ctx->dmy, w, ap);
    double bn2 = 0.0;
    double rr  = 0.0;
    double rz  = 0.0;
    for (uint64_t i = 0; i < n_dm; i++)
    {
        const float bi = (act != NULL && !act[i]) ? 0.0f : b[i];
        const float ri = bi - ap[i];
        const float zi = (invd != NULL) ? (invd[i] * ri) : ri;
        r[i]           = ri;
        z[i]           = zi;
        p[i]           = zi;
        bn2           += (double) bi * (double) bi;
        rr            += (double) ri * (double) ri;
        rz            += (double) ri * (double) zi;
    }

    uint32_t it_done = 0u;
    if (bn2 > 1.0e-24)
    {
        const double tol  = (p_obs_tol > 1.0e-7f) ? (double) p_obs_tol : 1.0e-7;
        const double tol2 = tol * tol * bn2;
        for (uint32_t it = 0; it < p_obs_maxiter && rr > tol2; it++)
        {
            dmps_apply_stencil(af, frad, fnb, ctx->dmx, ctx->dmy, p, ap);
            double pap = 0.0;
            for (uint64_t i = 0; i < n_dm; i++)
            {
                pap += (double) p[i] * (double) ap[i];
            }
            if (pap <= 1.0e-30)
            {
                break;
            }
            const float alpha  = (float) (rz / pap);
            double      rr_new = 0.0;
            double      rz_new = 0.0;
            for (uint64_t i = 0; i < n_dm; i++)
            {
                w[i]      += alpha * p[i];
                const float ri = r[i] - alpha * ap[i];
                const float zi = (invd != NULL) ? (invd[i] * ri) : ri;
                r[i]       = ri;
                z[i]       = zi;
                rr_new    += (double) ri * (double) ri;
                rz_new    += (double) ri * (double) zi;
            }
            it_done++;
            if (rr_new <= tol2 || fabs(rz) <= 1.0e-30)
            {
                rr = rr_new;
                break;
            }
            const float beta = (float) (rz_new / rz);
            for (uint64_t i = 0; i < n_dm; i++)
            {
                p[i] = z[i] + beta * p[i];
            }
            rr = rr_new;
            rz = rz_new;
        }
    }
    else
    {
        memset(w, 0, sizeof(float) * n_dm);
    }

    if (act != NULL)
    {
        for (uint64_t i = 0; i < n_dm; i++)
        {
            if (!act[i])
            {
                w[i] = 0.0f;
            }
        }
    }
    ctx->obs_iters = it_done;
}

static void dmps_clear_ring(DMPS_CTX *ctx)
{
    const size_t slot_len = (ctx->kern.kmode >= 2u) ? (size_t) ctx->n_dm : (size_t) ctx->kern.n_in;
    memset(ctx->ring, 0, sizeof(float) * ctx->m_ring * slot_len);
    memset(ctx->r_cur, 0, sizeof(float) * slot_len);
    ctx->r_cur_nz   = 0;
    ctx->head       = 0;
    ctx->active_rem = 0;
}

static void dmps_publish_out(DMPS_CTX    *ctx,
                             const float *f_eq,
                             const float *f_dyn,
                             int          apply_clip,
                             int          use_static,
                             int          post_sem)
{
    IMAGE   *im      = ctx->img_out.im;
    uint64_t n_dm    = ctx->n_dm;
    float   *feq_act = ctx->f_eq_act;
    uint64_t sat_cnt = 0;

    im->md->write = 1;
    if (apply_clip)
    {
        const float vmin     = p_clip_min;
        const float vmax     = p_clip_max;
        const int   prio_dyn = (p_clip_prio_dyn != 0);
        uint64_t    clips    = 0;
        for (uint64_t i = 0; i < n_dm; i++)
        {
            float fe      = f_eq[i];
            float fa      = fe;
            int   clipped = 0;
            if (fa < vmin)
            {
                fa = vmin;
                sat_cnt++;
                clipped = 1;
            }
            else if (fa > vmax)
            {
                fa = vmax;
                sat_cnt++;
                clipped = 1;
            }
            feq_act[i] = fa;

            float fd = (f_dyn != NULL) ? f_dyn[i] : 0.0f;
            float v  = prio_dyn ? (fa + fd) : (fe + fd);
            if (v < vmin)
            {
                v       = vmin;
                clipped = 1;
            }
            else if (v > vmax)
            {
                v       = vmax;
                clipped = 1;
            }
            if (clipped)
            {
                clips++;
            }
            im->array.F[i] = v;
        }
        if (post_sem)
        {
            ctx->clip_cnt += clips;
        }
    }
    else
    {
        memcpy(feq_act, f_eq, sizeof(float) * n_dm);
        if (f_dyn != NULL)
        {
            for (uint64_t i = 0; i < n_dm; i++)
            {
                im->array.F[i] = f_eq[i] + f_dyn[i];
            }
        }
        else
        {
            memcpy(im->array.F, f_eq, sizeof(float) * n_dm);
        }
    }

    clock_gettime(CLOCK_REALTIME, &im->md->writetime);
    im->md->atime = im->md->writetime;
    if (post_sem)
    {
        im->md->cnt0++;
    }
    im->md->write = 0;
    if (post_sem)
    {
        ImageStreamIO_sempost(im, -1);
        ctx->out_cnt++;
    }

    ctx->sat_act_cnt = sat_cnt;
    if (post_sem && sat_cnt > 0u)
    {
        ctx->sat_frames++;
    }
    if (post_sem && ctx->w_diff_clipped)
    {
        ctx->diff_clip_frames++;
    }

    /* Off DM hardware critical path: compute & publish realized-OPD feedback & atomic deficit */
    if (ctx->use_actual || ctx->use_deficit)
    {
        dmps_solve_actual_opd(ctx, (sat_cnt > 0u) ? 1 : 0, use_static);

        const uint8_t *act = ctx->kern.afwd_active;
        float          pkd = 0.0f;
        for (uint64_t i = 0; i < n_dm; i++)
        {
            if (use_static && act != NULL && !act[i])
            {
                continue;
            }
            /* Static infeasibility (rail + clip_diff), excluding transient slew-ramp lag */
            float d = fabsf((ctx->w_actual[i] - ctx->w_feas[i]) +
                            (ctx->w_stat_feas[i] - ctx->w_des[i]));
            if (d > pkd)
            {
                pkd = d;
            }
        }
        if (pkd > ctx->peak_deficit_um)
        {
            ctx->peak_deficit_um = pkd;
        }

        struct timespec ts_fb;
        clock_gettime(CLOCK_REALTIME, &ts_fb);

        if (ctx->use_actual)
        {
            IMAGE *ima     = ctx->img_actual.im;
            ima->md->write = 1;
            memcpy(ima->array.F, ctx->w_actual, sizeof(float) * n_dm);
            ima->md->writetime = ts_fb;
            ima->md->atime     = ts_fb;
            if (post_sem)
            {
                ima->md->cnt0++;
            }
            ima->md->write = 0;
            if (post_sem)
            {
                ImageStreamIO_sempost(ima, -1);
            }
        }

        if (ctx->use_deficit)
        {
            IMAGE *imd     = ctx->img_deficit.im;
            imd->md->write = 1;
            if (ctx->obs_iters == 0u && sat_cnt == 0u && !ctx->w_diff_clipped)
            {
                memset(imd->array.F, 0, sizeof(float) * n_dm);
            }
            else
            {
                for (uint64_t i = 0; i < n_dm; i++)
                {
                    if (use_static && act != NULL && !act[i])
                    {
                        imd->array.F[i] = 0.0f;
                    }
                    else
                    {
                        imd->array.F[i] = (ctx->w_actual[i] - ctx->w_feas[i]) +
                                          (ctx->w_stat_feas[i] - ctx->w_des[i]);
                    }
                }
            }
            imd->md->writetime = ts_fb;
            imd->md->atime     = ts_fb;
            if (post_sem)
            {
                imd->md->cnt0++;
            }
            imd->md->write = 0;
            if (post_sem)
            {
                ImageStreamIO_sempost(imd, -1);
            }
        }
    }
}

static int dmps_ingest_input(DMPS_CTX *ctx, int mid_tick)
{
    const IMAGE *imin   = ctx->img_in.im;
    const int    new_in = (imin->md->cnt0 != ctx->last_in_cnt0);
    if (!new_in && !ctx->slew_pending)
    {
        return 0;
    }
    const uint64_t n_dm = ctx->n_dm;
    if (new_in)
    {
        ctx->last_in_cnt0 = imin->md->cnt0;
        ctx->in_cnt++;
        memcpy(ctx->w_des, imin->array.F, sizeof(float) * n_dm);
    }

    const int use_static = (p_enable != 0 && p_static_enable != 0 && ctx->kern.has_s_stat);
    dmps_refresh_static_base(ctx, use_static, 1);

    const float *base   = ctx->u_base;
    float       *prev   = ctx->u_prev;
    float       *du     = ctx->du;
    float        max_du = 0.0f;
    for (uint64_t i = 0; i < n_dm; i++)
    {
        float v = base[i];
        float d = v - prev[i];
        prev[i] = v;
        du[i]   = d;
        float a = fabsf(d);
        if (a > max_du)
        {
            max_du = a;
        }
    }

    if (!p_enable || fabsf(p_gain) < 1.0e-7f || max_du < 1.0e-12f)
    {
        return 1;
    }

    const float    gain   = p_gain;
    const uint32_t m_hw   = ctx->m_hw;
    const uint32_t m_ring = ctx->m_ring;
    const uint32_t head   = ctx->head;

    if (ctx->kern.kmode == 2u)
    {
        /* Uniform broadcast SISO: ring [m_ring x n_dm] */
        for (uint32_t k = 0; k < m_hw; k++)
        {
            const float w = gain * ctx->c_hw[k];
            if (fabsf(w) < 1.0e-12f)
            {
                continue;
            }
            float *dst = (mid_tick && k == 0u)
                             ? ctx->r_cur
                             : &ctx->ring[(size_t) ((head + (mid_tick ? (k - 1u) : k)) % m_ring) *
                                          n_dm];
#pragma omp simd
            for (uint64_t i = 0; i < n_dm; i++)
            {
                dst[i] += w * du[i];
            }
        }
    }
    else if (ctx->kern.kmode == 3u)
    {
        /* Per-actuator diagonal SISO: c_hw [m_hw x n_dm], ring [m_ring x n_dm] */
        for (uint32_t k = 0; k < m_hw; k++)
        {
            float       *dst = (mid_tick && k == 0u)
                                   ? ctx->r_cur
                                   : &ctx->ring[(size_t) ((head + (mid_tick ? (k - 1u) : k)) %
                                                          m_ring) *
                                                n_dm];
            const float *ck  = &ctx->c_hw[(size_t) k * n_dm];
#pragma omp simd
            for (uint64_t i = 0; i < n_dm; i++)
            {
                dst[i] += gain * ck[i] * du[i];
            }
        }
    }
    else if (ctx->kern.kmode == 4u)
    {
        /* Per-actuator spatially-varying local-stencil MIMO gather:
         * c_hw [m_hw, n_dm, n_nb], ring [m_ring, n_dm].
         * Build row non-zero mask so sparse pokes skip empty rows cleanly. */
        const int      dmx_i = (int) ctx->dmx;
        const int      dmy_i = (int) ctx->dmy;
        const int      rad_i = (int) ctx->kern.stencil_rad;
        const int      side  = 2 * rad_i + 1;
        const uint32_t n_nb  = ctx->kern.stencil_nb;
        uint8_t       *rnz   = ctx->row_nz;
        for (int jy = 0; jy < dmy_i; jy++)
        {
            uint8_t      nz   = 0;
            const float *drow = &du[(size_t) jy * (size_t) dmx_i];
            for (int jx = 0; jx < dmx_i; jx++)
            {
                if (fabsf(drow[jx]) > 1.0e-12f)
                {
                    nz = 1;
                    break;
                }
            }
            rnz[jy] = nz;
        }

#ifdef _OPENMP
#    pragma omp parallel for schedule(static) if ((size_t) m_hw * (size_t) n_dm * n_nb > 32768u)
#endif
        for (uint32_t k = 0; k < m_hw; k++)
        {
            float       *dst = (mid_tick && k == 0u)
                                   ? ctx->r_cur
                                   : &ctx->ring[(size_t) ((head + (mid_tick ? (k - 1u) : k)) %
                                                          m_ring) *
                                                n_dm];
            const float *ck  = &ctx->c_hw[(size_t) k * n_dm * n_nb];

            for (int iy = 0; iy < dmy_i; iy++)
            {
                const int dy0 = (iy - rad_i < 0) ? -iy : -rad_i;
                const int dy1 = (iy + rad_i >= dmy_i) ? (dmy_i - 1 - iy) : rad_i;
                int       any = 0;
                for (int dy = dy0; dy <= dy1; dy++)
                {
                    if (rnz[iy + dy])
                    {
                        any = 1;
                        break;
                    }
                }
                if (!any)
                {
                    continue;
                }
                for (int ix = 0; ix < dmx_i; ix++)
                {
                    const size_t i_dm = (size_t) iy * (size_t) dmx_i + (size_t) ix;
                    const float *w    = &ck[i_dm * n_nb];
                    const int    dx0  = (ix - rad_i < 0) ? -ix : -rad_i;
                    const int    dx1  = (ix + rad_i >= dmx_i) ? (dmx_i - 1 - ix) : rad_i;
                    float        acc  = 0.0f;
                    for (int dy = dy0; dy <= dy1; dy++)
                    {
                        const int jy = iy + dy;
                        if (!rnz[jy])
                        {
                            continue;
                        }
                        const float *wrow = &w[(size_t) (dy + rad_i) * (size_t) side + (size_t) rad_i];
                        const float *drow = &du[(size_t) jy * (size_t) dmx_i + (size_t) ix];
                        for (int dx = dx0; dx <= dx1; dx++)
                        {
                            acc += wrow[dx] * drow[dx];
                        }
                    }
                    dst[i_dm] += gain * acc;
                }
            }
        }
    }
    else
    {
        /* Modal / Subspace MIMO (kmode=0) or Decoupled Modal SISO (kmode=1) */
        const uint32_t n_in   = ctx->kern.n_in;
        const float   *p_pinv = ctx->kern.p_pinv;
        float         *dc     = ctx->dc;

        for (uint32_t m = 0; m < n_in; m++)
        {
            const float *prow = &p_pinv[(size_t) m * n_dm];
            float        sum  = 0.0f;
#pragma omp simd reduction(+ : sum)
            for (uint64_t i = 0; i < n_dm; i++)
            {
                sum += prow[i] * du[i];
            }
            dc[m] = sum;
        }

        if (ctx->kern.kmode == 0u)
        {
            for (uint32_t k = 0; k < m_hw; k++)
            {
                float       *dst  = (mid_tick && k == 0u)
                                        ? ctx->r_cur
                                        : &ctx->ring[(size_t) ((head + (mid_tick ? (k - 1u) : k)) %
                                                               m_ring) *
                                                     n_in];
                const float *c_bl = &ctx->c_hw[(size_t) k * n_in * n_in];
                for (uint32_t r = 0; r < n_in; r++)
                {
                    const float *crow = &c_bl[(size_t) r * n_in];
                    float        acc  = 0.0f;
#pragma omp simd reduction(+ : acc)
                    for (uint32_t c = 0; c < n_in; c++)
                    {
                        acc += crow[c] * dc[c];
                    }
                    dst[r] += gain * acc;
                }
            }
        }
        else
        {
            for (uint32_t k = 0; k < m_hw; k++)
            {
                float       *dst  = (mid_tick && k == 0u)
                                        ? ctx->r_cur
                                        : &ctx->ring[(size_t) ((head + (mid_tick ? (k - 1u) : k)) %
                                                               m_ring) *
                                                     n_in];
                const float *c_bl = &ctx->c_hw[(size_t) k * n_in * n_in];
                for (uint32_t r = 0; r < n_in; r++)
                {
                    dst[r] += gain * c_bl[(size_t) r * n_in + r] * dc[r];
                }
            }
        }
    }

    if (mid_tick)
    {
        ctx->r_cur_nz = 1;
        /* Tap 0 is in r_cur; schedule m_hw - 1 future taps + 1 trailing zero slot. */
        if (ctx->active_rem < m_hw)
        {
            ctx->active_rem = m_hw;
        }
    }
    else
    {
        /* Schedule m_hw correction ticks + 1 trailing zero-slot tick to settle cleanly to u_base */
        ctx->active_rem = m_ring;
    }
    return 1;
}

static void dmps_render_rcur(DMPS_CTX *ctx, int post_sem)
{
    const uint64_t n_dm = ctx->n_dm;

    if (!p_enable)
    {
        if (ctx->prev_enable)
        {
            dmps_clear_ring(ctx);
            dmps_refresh_static_base(ctx, 0, 0);
            memcpy(ctx->u_prev, ctx->u_base, sizeof(float) * n_dm);
            ctx->prev_enable        = 0;
            ctx->prev_static_enable = 0;
        }
        dmps_publish_out(ctx, ctx->u_base, NULL, p_clip_enable, 0, post_sem);
        return;
    }

    const int use_static = (p_static_enable != 0 && ctx->kern.has_s_stat);
    if (!ctx->prev_enable || ctx->prev_static_enable != use_static)
    {
        dmps_clear_ring(ctx);
        dmps_refresh_static_base(ctx, use_static, 0);
        memcpy(ctx->u_prev, ctx->u_base, sizeof(float) * n_dm);
        ctx->prev_enable        = 1;
        ctx->prev_static_enable = use_static;
    }

    if (!ctx->r_cur_nz)
    {
        dmps_publish_out(ctx, ctx->u_base, NULL, p_clip_enable, use_static, post_sem);
        return;
    }

    float *f_dyn = ctx->u_out;
    float  pk    = 0.0f;
    if (ctx->kern.kmode >= 2u)
    {
        const float *rslot = ctx->r_cur;
        for (uint64_t i = 0; i < n_dm; i++)
        {
            float c  = rslot[i];
            f_dyn[i] = c;
            float a  = fabsf(c);
            if (a > pk)
            {
                pk = a;
            }
        }
    }
    else
    {
        const uint32_t n_in  = ctx->kern.n_in;
        const float   *p_fwd = ctx->kern.p_fwd;
        const float   *rslot = ctx->r_cur;
        memset(f_dyn, 0, sizeof(float) * n_dm);

        for (uint32_t m = 0; m < n_in; m++)
        {
            const float coeff = rslot[m];
            if (fabsf(coeff) < 1.0e-12f)
            {
                continue;
            }
            const float *prow = &p_fwd[(size_t) m * n_dm];
#pragma omp simd
            for (uint64_t i = 0; i < n_dm; i++)
            {
                f_dyn[i] += coeff * prow[i];
            }
        }
        for (uint64_t i = 0; i < n_dm; i++)
        {
            float a = fabsf(f_dyn[i]);
            if (a > pk)
            {
                pk = a;
            }
        }
    }

    if (pk > ctx->peak_corr)
    {
        ctx->peak_corr = pk;
    }
    dmps_publish_out(ctx, ctx->u_base, f_dyn, p_clip_enable, use_static, post_sem);
}

static void dmps_emit_tick(DMPS_CTX *ctx)
{
    const uint64_t n_dm       = ctx->n_dm;
    const size_t   slot_len   = (ctx->kern.kmode >= 2u) ? (size_t) n_dm : (size_t) ctx->kern.n_in;
    const int      use_static = (p_enable != 0 && p_static_enable != 0 && ctx->kern.has_s_stat);

    if (p_enable && ctx->prev_enable && ctx->prev_static_enable == use_static)
    {
        if (ctx->active_rem > 0u)
        {
            const uint32_t slot  = ctx->head;
            ctx->head            = (ctx->head + 1u) % ctx->m_ring;
            ctx->active_rem--;
            float *rslot = &ctx->ring[(size_t) slot * slot_len];
            memcpy(ctx->r_cur, rslot, sizeof(float) * slot_len);
            memset(rslot, 0, sizeof(float) * slot_len);
            ctx->r_cur_nz = 1;
        }
        else if (ctx->r_cur_nz)
        {
            memset(ctx->r_cur, 0, sizeof(float) * slot_len);
            ctx->r_cur_nz = 0;
        }
    }

    dmps_render_rcur(ctx, 1);
}

/* ================================================================
 * 5.  RUNNABLE ENTRY POINT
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
    ctx.img_in.ID     = -1;
    ctx.img_out.ID    = -1;
    ctx.img_actual.ID  = -1;
    ctx.img_deficit.ID = -1;
    ctx.img_trig.ID    = -1;
    ctx.img_dmask.ID   = -1;
    ctx.sem_in        = -1;
    ctx.sem_trig      = -1;
    ctx.prev_enable   = (p_enable != 0);

    /* 1. Load pre-shaper kernel MEF */
    if (dmps_load_kernel(p_kernelfile, &ctx.kern) != 0)
    {
        return RETURN_FAILURE;
    }
    ctx.prev_static_enable = (p_enable != 0 && p_static_enable != 0 && ctx.kern.has_s_stat);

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

    /* 3. Connect to (or create) streamout in SHM */
    ctx.img_out = imgid_make_from_name(p_streamout);
    resolveIMGID(&ctx.img_out, ERRMODE_NULL, dcimg, dcnimg);
    if (ctx.img_out.ID == -1)
    {
        uint32_t out_size[2] = { ctx.dmx, ctx.dmy };
        create_image_ID(p_streamout, 2, out_size, _DATATYPE_FLOAT, 1, 10, 0, NULL);
        ctx.img_out = imgid_make_from_name(p_streamout);
        resolveIMGID(&ctx.img_out, ERRMODE_WARN, dcimg, dcnimg);
        if (ctx.img_out.ID == -1)
        {
            fprintf(stderr, "dmpreshaper: failed to create streamout '%s'\n", p_streamout);
            dmps_kernel_free(&ctx.kern);
            return RETURN_FAILURE;
        }
    }
    if (ctx.img_out.md->datatype != _DATATYPE_FLOAT ||
        (uint64_t) ctx.img_out.md->size[0] *
                ((ctx.img_out.md->naxis >= 2) ? ctx.img_out.md->size[1] : 1u) !=
            ctx.n_dm)
    {
        fprintf(stderr, "dmpreshaper: streamout '%s' shape/type mismatch\n", p_streamout);
        dmps_kernel_free(&ctx.kern);
        return RETURN_FAILURE;
    }

    /* 3b. Optional realized-OPD feedback stream (.streamactual, e.g. dm01actual) */
    if (p_streamactual[0] != '\0' && strcmp(p_streamactual, "none") != 0 &&
        strcmp(p_streamactual, "null") != 0)
    {
        ctx.img_actual = imgid_make_from_name(p_streamactual);
        resolveIMGID(&ctx.img_actual, ERRMODE_NULL, dcimg, dcnimg);
        if (ctx.img_actual.ID == -1)
        {
            uint32_t act_size[2] = { ctx.dmx, ctx.dmy };
            create_image_ID(p_streamactual, 2, act_size, _DATATYPE_FLOAT, 1, 10, 0, NULL);
            ctx.img_actual = imgid_make_from_name(p_streamactual);
            resolveIMGID(&ctx.img_actual, ERRMODE_WARN, dcimg, dcnimg);
            if (ctx.img_actual.ID == -1)
            {
                fprintf(stderr, "dmpreshaper: failed to create streamactual '%s'\n",
                        p_streamactual);
                dmps_kernel_free(&ctx.kern);
                return RETURN_FAILURE;
            }
        }
        if (ctx.img_actual.md->datatype != _DATATYPE_FLOAT ||
            (uint64_t) ctx.img_actual.md->size[0] *
                    ((ctx.img_actual.md->naxis >= 2) ? ctx.img_actual.md->size[1] : 1u) !=
                ctx.n_dm)
        {
            fprintf(stderr, "dmpreshaper: streamactual '%s' shape/type mismatch\n",
                    p_streamactual);
            dmps_kernel_free(&ctx.kern);
            return RETURN_FAILURE;
        }
        ctx.use_actual = 1;
    }

    /* 3c. Optional atomic realized-vs-requested OPD deficit stream (.streamdeficit) */
    if (p_streamdeficit[0] != '\0' && strcmp(p_streamdeficit, "none") != 0 &&
        strcmp(p_streamdeficit, "null") != 0)
    {
        ctx.img_deficit = imgid_make_from_name(p_streamdeficit);
        resolveIMGID(&ctx.img_deficit, ERRMODE_NULL, dcimg, dcnimg);
        if (ctx.img_deficit.ID == -1)
        {
            uint32_t def_size[2] = { ctx.dmx, ctx.dmy };
            create_image_ID(p_streamdeficit, 2, def_size, _DATATYPE_FLOAT, 1, 10, 0, NULL);
            ctx.img_deficit = imgid_make_from_name(p_streamdeficit);
            resolveIMGID(&ctx.img_deficit, ERRMODE_WARN, dcimg, dcnimg);
            if (ctx.img_deficit.ID == -1)
            {
                fprintf(stderr, "dmpreshaper: failed to create streamdeficit '%s'\n",
                        p_streamdeficit);
                dmps_kernel_free(&ctx.kern);
                return RETURN_FAILURE;
            }
        }
        if (ctx.img_deficit.md->datatype != _DATATYPE_FLOAT ||
            (uint64_t) ctx.img_deficit.md->size[0] *
                    ((ctx.img_deficit.md->naxis >= 2) ? ctx.img_deficit.md->size[1] : 1u) !=
                ctx.n_dm)
        {
            fprintf(stderr, "dmpreshaper: streamdeficit '%s' shape/type mismatch\n",
                    p_streamdeficit);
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
    const double dt_hw_s =
        (p_rate_hz > 0.1f) ? (1.0 / (double) p_rate_hz) : ctx.kern.dt_kern_s;
    const uint64_t dt_hw_ns = (uint64_t) llround(dt_hw_s * 1.0e9);
    if (dmps_resample_kernel(&ctx.kern, dt_hw_s, &ctx.c_hw, &ctx.m_hw) != 0)
    {
        dmps_kernel_free(&ctx.kern);
        return RETURN_FAILURE;
    }
    ctx.m_ring = ctx.m_hw + 1u;

    /* 6. Allocate real-time working buffers & look-ahead ring */
    const size_t slot_len = (ctx.kern.kmode >= 2u) ? (size_t) ctx.n_dm : (size_t) ctx.kern.n_in;
    ctx.w_des             = (float *) calloc(ctx.n_dm, sizeof(float));
    ctx.w_stat_feas       = (float *) calloc(ctx.n_dm, sizeof(float));
    ctx.w_feas            = (float *) calloc(ctx.n_dm, sizeof(float));
    ctx.w_slew            = (float *) calloc(ctx.n_dm, sizeof(float));
    ctx.u_base            = (float *) calloc(ctx.n_dm, sizeof(float));
    ctx.u_prev            = (float *) calloc(ctx.n_dm, sizeof(float));
    ctx.du                = (float *) calloc(ctx.n_dm, sizeof(float));
    ctx.u_out             = (float *) calloc(ctx.n_dm, sizeof(float));
    ctx.f_eq_act          = (float *) calloc(ctx.n_dm, sizeof(float));
    ctx.w_actual          = (float *) calloc(ctx.n_dm, sizeof(float));
    ctx.obs_r             = (float *) calloc(ctx.n_dm, sizeof(float));
    ctx.obs_z             = (float *) calloc(ctx.n_dm, sizeof(float));
    ctx.obs_p             = (float *) calloc(ctx.n_dm, sizeof(float));
    ctx.obs_ap            = (float *) calloc(ctx.n_dm, sizeof(float));
    ctx.dc                = (float *) calloc(ctx.kern.n_in, sizeof(float));
    ctx.ring              = (float *) calloc((size_t) ctx.m_ring * slot_len, sizeof(float));
    ctx.r_cur             = (float *) calloc(slot_len, sizeof(float));
    ctx.row_nz            = (uint8_t *) calloc(ctx.dmy, sizeof(uint8_t));
    ctx.diff_mask         = (uint8_t *) calloc(ctx.n_dm, sizeof(uint8_t));

    if (!ctx.w_des || !ctx.w_stat_feas || !ctx.w_feas || !ctx.w_slew || !ctx.u_base ||
        !ctx.u_prev || !ctx.du || !ctx.u_out || !ctx.f_eq_act || !ctx.w_actual || !ctx.obs_r ||
        !ctx.obs_z || !ctx.obs_p || !ctx.obs_ap || !ctx.dc || !ctx.ring || !ctx.r_cur ||
        !ctx.row_nz || !ctx.diff_mask)
    {
        free(ctx.diff_mask);
        free(ctx.row_nz);
        free(ctx.r_cur);
        free(ctx.ring);
        free(ctx.dc);
        free(ctx.obs_ap);
        free(ctx.obs_p);
        free(ctx.obs_z);
        free(ctx.obs_r);
        free(ctx.w_actual);
        free(ctx.f_eq_act);
        free(ctx.u_out);
        free(ctx.du);
        free(ctx.u_prev);
        free(ctx.u_base);
        free(ctx.w_slew);
        free(ctx.w_feas);
        free(ctx.w_stat_feas);
        free(ctx.w_des);
        free(ctx.c_hw);
        dmps_kernel_free(&ctx.kern);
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
    dmps_publish_out(&ctx, ctx.u_base, NULL, p_clip_enable, ctx.prev_static_enable, 1);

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

    if (ctx.use_trig)
    {
        if (sem_init(&wake_sem, 0, 0) == 0)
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
    }

    uint64_t next_tick_ns  = dmps_now_ns() + dt_hw_ns;
    uint64_t resync_ticker = 0;

    MILK_PROCINFO_LOOPSTART(self);
    {
        /* Resync live WRITERUN params (.enable, .static_enable, .gain, .clip_*) & telemetry */
        if (((resync_ticker++ & 15ULL) == 0ULL || ctx.active_rem == 0u) && dcfpsptr != NULL)
        {
            fpsresync_fps_to_modvar(dcfpsptr, dcfpsbindings, dcfpsnbindings, 1);
            o_rate_hz         = eff_rate_hz;
            o_in_cnt          = ctx.in_cnt;
            o_out_cnt         = ctx.out_cnt;
            o_peak_corr       = ctx.peak_corr;
            o_clip_cnt         = ctx.clip_cnt;
            o_sat_act_cnt      = ctx.sat_act_cnt;
            o_sat_frames       = ctx.sat_frames;
            o_diff_clip_frames = ctx.diff_clip_frames;
            o_peak_deficit_um  = ctx.peak_deficit_um;
            o_obs_iters        = ctx.obs_iters;
            fpsresync_modvar_to_fps(dcfpsptr, dcfpsbindings, dcfpsnbindings);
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
    dmps_publish_out(&ctx, ctx.u_base, NULL, p_clip_enable,
                     (p_enable != 0 && p_static_enable != 0 && ctx.kern.has_s_stat), 1);

    if (dcfpsptr != NULL)
    {
        o_rate_hz         = eff_rate_hz;
        o_in_cnt          = ctx.in_cnt;
        o_out_cnt         = ctx.out_cnt;
        o_peak_corr       = ctx.peak_corr;
        o_clip_cnt         = ctx.clip_cnt;
        o_sat_act_cnt      = ctx.sat_act_cnt;
        o_sat_frames       = ctx.sat_frames;
        o_diff_clip_frames = ctx.diff_clip_frames;
        o_peak_deficit_um  = ctx.peak_deficit_um;
        o_obs_iters        = ctx.obs_iters;
        fpsresync_modvar_to_fps(dcfpsptr, dcfpsbindings, dcfpsnbindings);
    }

    free(ctx.diff_mask);
    free(ctx.row_nz);
    free(ctx.r_cur);
    free(ctx.ring);
    free(ctx.dc);
    free(ctx.obs_ap);
    free(ctx.obs_p);
    free(ctx.obs_z);
    free(ctx.obs_r);
    free(ctx.w_actual);
    free(ctx.f_eq_act);
    free(ctx.u_out);
    free(ctx.du);
    free(ctx.u_prev);
    free(ctx.u_base);
    free(ctx.w_slew);
    free(ctx.w_feas);
    free(ctx.w_stat_feas);
    free(ctx.w_des);
    free(ctx.c_hw);
    dmps_kernel_free(&ctx.kern);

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
