// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    dm_preshaper_internal.h
 * @brief   Private cross-module declarations for AOloopControl_DM_preshaper
 *
 * Internal header shared across dm_preshaper_*.c and AOloopControl_DM_preshaper.c; not installed.
 */

#ifndef DM_PRESHAPER_INTERNAL_H
#define DM_PRESHAPER_INTERNAL_H

#include <pthread.h>
#include <semaphore.h>
#include <stdint.h>
#include <time.h>

#include "milk_runnable.h"
#include "COREMOD_memory/COREMOD_memory.h"
#include "ImageStreamIO/ImageStruct.h"
#include "processinfo.h"

#if defined(__x86_64__) || defined(__i386__)
#    include <immintrin.h>
#    define DMPS_CPU_PAUSE() _mm_pause()
#else
#    define DMPS_CPU_PAUSE() ((void) 0)
#endif

typedef struct
{
    int      enable;
    int      static_enable;
    float    gain;
    int      clip_enable;
    int      clip_prio_dyn;
    float    clip_min;
    float    clip_max;
    float    clip_diff_max;
    float    clip_diff_gap;
    float    clip_slew_max;
    uint32_t obs_maxiter;
    float    obs_tol;
    char     clip_diff_mask[FUNCTION_PARAMETER_STRMAXLEN];
} DMPS_CFG;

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

typedef struct
{
    DMPS_CFG    cfg;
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

    IMGID    img_in;
    IMGID    img_out;
    IMGID    img_actual;
    IMGID    img_deficit;
    IMGID    img_trig;
    IMGID    img_dmask;
    uint8_t *diff_mask;
    int      has_diff_mask;
    uint64_t last_dmask_cnt0;
    uint64_t dmask_probe_cnt;
    int      sem_in;
    int      sem_trig;
    int      use_trig;
    int      use_actual;
    int      use_deficit;
    int      obs_warm;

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

/* ================================================================
 * Inline timing / exit helpers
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

/* ================================================================
 * dm_preshaper_timing.c — Pacing & semaphore watcher helpers
 * ============================================================= */

void  dmps_sleep_until_ns(uint64_t target_ns, uint32_t spin_us, PROCESSINFO *processinfo);
int   dmps_semwait_ms(IMAGE *im, int semidx, uint64_t timeout_ms, PROCESSINFO *processinfo);
void *dmps_sem_watcher_fn(void *arg);
int   dmps_wake_wait_ms(sem_t *wake_sem, uint64_t timeout_ms, PROCESSINFO *processinfo);

/* ================================================================
 * dm_preshaper_kernel.c — MEF kernel loader & rate resampler
 * ============================================================= */

void dmps_kernel_free(DMPS_KERNEL *k);
int  dmps_load_kernel(const char *raw_path, DMPS_KERNEL *out);
int  dmps_resample_kernel(const DMPS_KERNEL *k,
                          double             dt_hw_s,
                          float            **c_hw_out,
                          uint32_t          *m_hw_out);

/* ================================================================
 * dm_preshaper_static.c — Stencil, diff-limit, slew & PCG observer
 * ============================================================= */

void dmps_apply_stencil(const float *__restrict st,
                        uint32_t                rad,
                        uint32_t                nb,
                        uint32_t                dmx,
                        uint32_t                dmy,
                        const float *__restrict in,
                        float *__restrict       out);

void dmps_refresh_static_base(DMPS_CTX *ctx, int use_static, int apply_slew);
void dmps_solve_actual_opd(DMPS_CTX *ctx, int any_stat_clip, int use_static);

/* ================================================================
 * dm_preshaper_engine.c — Ring buffer, ingest, render & publish
 * ============================================================= */

void dmps_clear_ring(DMPS_CTX *ctx);
void dmps_publish_out(DMPS_CTX    *ctx,
                      const float *f_eq,
                      const float *f_dyn,
                      int          apply_clip,
                      int          use_static,
                      int          post_sem);
int  dmps_ingest_input(DMPS_CTX *ctx, int mid_tick);
void dmps_render_rcur(DMPS_CTX *ctx, int post_sem);
void dmps_emit_tick(DMPS_CTX *ctx);

#endif /* DM_PRESHAPER_INTERNAL_H */
