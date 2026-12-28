// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    pywfs_fft_core.h
 * @brief   Multi-threaded C11 + AVX-512 / BF16 / FFTW3F Cal-FFT-GN Pyramid WFS solver core
 *
 * Allocation-free real-time 2D-FFT Gauss-Newton Pyramid WFS wavefront reconstructor featuring:
 *   - 3-stage and 4-stage 16-lane vertical AVX-512 Stockham 2D FFTs
 *     (48, 60, 64, 80, 96, 120, 128, 160, 192, 240, 256) with automatic portable FFTW3F
 *     fallback for arbitrary even grid sizes N or non-AVX-512 CPUs
 *   - Fused 5-pass J^T W J and Forward+Gradient operators (eliminates intermediate wbuf
 *     memory traffic and cuts thread barriers by 17%)
 *   - Cache-line-isolated per-worker spin pool with hybrid spin-before-sleep (zero false
 *     sharing and zero OS futex wake jitter during active kHz AO loops)
 *   - Contiguous 2D-padded pupil buffers with branchless AVX-512 masked 4-neighbor spider-aware
 *     Laplacian + fused CG dot reductions and precomputed 4-tap prolongation stencil
 *   - Native AVX-512 BF16 (`vdpbf16ps`) modal projection `p2m @ phi` (with automatic FP32
 *     fallback on CPUs without `avx512bf16`)
 *   - Exact Poisson + readout-noise Fisher weighting, causal chi2-gated incoherent halo tracking,
 *     multi-grid Cold TURBO + PSOL/EOF-guided Hot-Start RTI + reduced-chi2 shock safeguard
 */

#ifndef PYWFS_FFT_CORE_H
#define PYWFS_FFT_CORE_H

#include <fftw3.h>
#include <math.h>
#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "pywfs_fft_avx512.h"

#define PYWFS_FFT_MAX_THREADS 16
#define PYWFS_FFT_MAX_NBR     8
#define PYWFS_FFT_RING_LEN    32

static inline void *pywfs_aligned_calloc(size_t nmemb, size_t size)
{
    size_t total = nmemb * size;
    if (total == 0u)
    {
        total = 64u;
    }
    size_t padded = (total + 63u) & ~(size_t) 63u;
    void  *ptr    = aligned_alloc(64u, padded);
    if (ptr != NULL)
    {
        memset(ptr, 0, padded);
    }
    return ptr;
}

/* ============================================================================
 * 1. Cache-Line-Isolated Persistent Thread Pool (Hybrid Spin-Before-Sleep)
 *    - Each worker has dedicated 64B cache lines for go[t], done[t], w_sleep[t], reduce[t]
 *    - Zero atomic RMW contention, zero cross-core false sharing
 *    - Spins for `spin_us` microseconds between frames (~0.1 us wake at kHz AO rates), then
 *      sleeps cleanly on pthread_cond_wait at 0% CPU when idle (Dekker seq_cst race-free).
 * ============================================================================ */

typedef struct pywfs_fft_pool pywfs_fft_pool_t;
typedef void (*pywfs_task_fn_t)(int tid, int nth, void *arg);

struct pywfs_fft_pool
{
    int             nthreads;
    int             shutdown;
    uint64_t        spin_iters;
    pthread_t       threads[PYWFS_FFT_MAX_THREADS];
    int             tids[PYWFS_FFT_MAX_THREADS];
    void           *wargs[PYWFS_FFT_MAX_THREADS][2];
    pthread_mutex_t mtx;
    pthread_cond_t  cv_go;

    /* Read-mostly dispatch descriptors on isolated cache line */
    _Alignas(64) pywfs_task_fn_t cur_fn;
    void    *cur_arg;
    int      cur_nth;
    uint64_t wseq[PYWFS_FFT_MAX_THREADS];

    /* Per-worker isolated 64-byte cache lines */
    _Alignas(64) _Atomic uint64_t go[PYWFS_FFT_MAX_THREADS][8];
    _Alignas(64) _Atomic uint64_t done[PYWFS_FFT_MAX_THREADS][8];
    _Alignas(64) _Atomic int      w_sleep[PYWFS_FFT_MAX_THREADS][16];
    _Alignas(64) double           reduce_buf[PYWFS_FFT_MAX_THREADS][8];
};

static void *pywfs_pool_worker(void *varg)
{
    pywfs_fft_pool_t *pool = (pywfs_fft_pool_t *) ((void **) varg)[0];
    int               tid  = *(int *) ((void **) varg)[1];
    uint64_t          seen = 0u;

    for (;;)
    {
        uint64_t       g     = 0u;
        uint64_t       spins = 0u;
        const uint64_t limit = pool->spin_iters;

        while ((g = atomic_load_explicit(&pool->go[tid][0], memory_order_acquire)) == seen)
        {
            if (spins >= limit)
            {
                pthread_mutex_lock(&pool->mtx);
                atomic_store_explicit(&pool->w_sleep[tid][0], 1, memory_order_seq_cst);
                g = atomic_load_explicit(&pool->go[tid][0], memory_order_seq_cst);
                if (g == seen && !pool->shutdown)
                {
                    pthread_cond_wait(&pool->cv_go, &pool->mtx);
                    g = atomic_load_explicit(&pool->go[tid][0], memory_order_acquire);
                }
                atomic_store_explicit(&pool->w_sleep[tid][0], 0, memory_order_release);
                pthread_mutex_unlock(&pool->mtx);
                if (g != seen || pool->shutdown)
                {
                    break;
                }
                spins = 0u;
            }
            else
            {
#if defined(__x86_64__) || defined(_M_X64)
                __builtin_ia32_pause();
#endif
                spins++;
            }
        }
        if (pool->shutdown)
        {
            break;
        }
        seen = g;
        pool->cur_fn(tid, pool->cur_nth, pool->cur_arg);
        atomic_store_explicit(&pool->done[tid][0], seen, memory_order_release);
    }
    return NULL;
}

static void pywfs_pool_set_spin_us(pywfs_fft_pool_t *pool, uint32_t spin_us)
{
    /* ~60 pause instructions ~= 1 us on modern x86-64 (AMD Zen 4/5, Intel SPR/EMR) */
    pool->spin_iters = (uint64_t) spin_us * 60ULL;
}

static int pywfs_pool_init(pywfs_fft_pool_t *pool, int nthreads, int base_cpu)
{
    memset(pool, 0, sizeof(*pool));
    if (nthreads < 1)
    {
        nthreads = 1;
    }
    if (nthreads > PYWFS_FFT_MAX_THREADS)
    {
        nthreads = PYWFS_FFT_MAX_THREADS;
    }
    pool->nthreads = nthreads;
    pywfs_pool_set_spin_us(pool, 2000u); /* 2 ms default: zero wake jitter at >=500 Hz */
    pthread_mutex_init(&pool->mtx, NULL);
    pthread_cond_init(&pool->cv_go, NULL);

    for (int t = 0; t < PYWFS_FFT_MAX_THREADS; t++)
    {
        atomic_init(&pool->go[t][0], 0u);
        atomic_init(&pool->done[t][0], 0u);
        atomic_init(&pool->w_sleep[t][0], 0);
    }

#ifdef CPU_ZERO
    if (base_cpu >= 0 && nthreads > 1)
    {
        cpu_set_t cs;
        CPU_ZERO(&cs);
        CPU_SET(base_cpu, &cs);
        pthread_setaffinity_np(pthread_self(), sizeof(cs), &cs);
    }
#else
    (void) base_cpu;
#endif

    for (int t = 1; t < nthreads; t++)
    {
        pool->tids[t]     = t;
        pool->wargs[t][0] = pool;
        pool->wargs[t][1] = &pool->tids[t];
        if (pthread_create(&pool->threads[t], NULL, pywfs_pool_worker, pool->wargs[t]) != 0)
        {
            pool->nthreads = t;
            break;
        }
#ifdef CPU_ZERO
        if (base_cpu >= 0)
        {
            cpu_set_t cs;
            CPU_ZERO(&cs);
            CPU_SET(base_cpu + t, &cs);
            pthread_setaffinity_np(pool->threads[t], sizeof(cs), &cs);
        }
#endif
    }
    return 0;
}

static inline void pywfs_pool_begin_frame(pywfs_fft_pool_t *pool)
{
    (void) pool;
}

static inline void pywfs_pool_end_frame(pywfs_fft_pool_t *pool)
{
    (void) pool;
}

static inline void pywfs_pool_run(pywfs_fft_pool_t *pool, int nth, pywfs_task_fn_t fn, void *arg)
{
    if (nth > pool->nthreads)
    {
        nth = pool->nthreads;
    }
    if (nth <= 1 || pool->nthreads <= 1)
    {
        fn(0, 1, arg);
        return;
    }
    pool->cur_fn  = fn;
    pool->cur_arg = arg;
    pool->cur_nth = nth;

    for (int t = 1; t < nth; t++)
    {
        uint64_t next = ++pool->wseq[t];
        atomic_store_explicit(&pool->go[t][0], next, memory_order_release);
    }
    /* Single Dekker fence guarantees we observe w_sleep==1 if any worker is entering cond_wait */
    atomic_thread_fence(memory_order_seq_cst);
    int any_sleep = 0;
    for (int t = 1; t < nth; t++)
    {
        if (atomic_load_explicit(&pool->w_sleep[t][0], memory_order_relaxed) != 0)
        {
            any_sleep = 1;
            break;
        }
    }
    if (any_sleep)
    {
        pthread_mutex_lock(&pool->mtx);
        pthread_cond_broadcast(&pool->cv_go);
        pthread_mutex_unlock(&pool->mtx);
    }

    fn(0, nth, arg);

    for (int t = 1; t < nth; t++)
    {
        uint64_t target = pool->wseq[t];
        while (atomic_load_explicit(&pool->done[t][0], memory_order_acquire) < target)
        {
#if defined(__x86_64__) || defined(_M_X64)
            __builtin_ia32_pause();
#endif
        }
    }
}

static void pywfs_pool_free(pywfs_fft_pool_t *pool)
{
    if (pool->nthreads > 1)
    {
        pthread_mutex_lock(&pool->mtx);
        pool->shutdown = 1;
        for (int t = 1; t < pool->nthreads; t++)
        {
            atomic_store_explicit(&pool->go[t][0], ++pool->wseq[t], memory_order_seq_cst);
        }
        pthread_cond_broadcast(&pool->cv_go);
        pthread_mutex_unlock(&pool->mtx);
        for (int t = 1; t < pool->nthreads; t++)
        {
            pthread_join(pool->threads[t], NULL);
        }
    }
    pthread_mutex_destroy(&pool->mtx);
    pthread_cond_destroy(&pool->cv_go);
    pool->nthreads = 0;
}

/* ============================================================================
 * 2. Single-Grid Cal-FFT-GN Level (Fine or Coarse 2x2 Binned)
 * ============================================================================ */

typedef struct
{
    int N;        /* FFT grid dimension (e.g. 160, 120, 80, 60, 256) */
    int n_wf;     /* Pupil box width (N / 2) */
    int pad;      /* Pupil offset ((N - n_wf) / 2) */
    int n_strips; /* (N + 15) / 16 */
    int N_pad;    /* 16 * n_strips */
    int pup_s0;   /* First column strip overlapping pupil */
    int pup_s1;   /* One-past-last column strip overlapping pupil */

    int      n_pup;     /* Number of active phase pixels */
    int      n_pup_pad; /* Padded to multiple of 32 (for AVX-512 FP32 & BF16 GEMV) */
    int32_t *pup_yx;    /* [n_pup] y * n_wf + x inside n_wf x n_wf */
    int32_t *pup_2d_i;  /* [n_pup] y * wf_stride + x inside 2D-padded pupil buffers */
    int32_t *pup_col_o; /* [n_pup] offset into col-strip SoA array */
    int32_t *wf_to_p;   /* [n_wf * n_wf] -1 or active index [0..n_pup) */
    uint8_t *wf_quad;   /* [n_wf * n_wf] optional island ID (1..7; 0=unsegmented) */
    float   *pup_amp;      /* [n_pup_pad] pupil amplitude at active pixels */
    float   *pup_amp2;     /* [n_pup_pad] pup_amp^2 */
    double   pup_amp2_sum; /* sum(pup_amp^2) for exact beam-power conservation of exp(chi) */
    int      ep_use_chi;   /* 1: multiply pup_amp by exp(chi) when building Ep */

    /* General spider-aware symmetric Laplacian adjacency list (used by portable / legacy path) */
    uint8_t *nbr_cnt;  /* [n_pup] degree <= PYWFS_FFT_MAX_NBR */
    int32_t *nbr_idx;  /* [n_pup * PYWFS_FFT_MAX_NBR] */
    float   *lap_deg;  /* [n_pup_pad] float degree */

    /* Interior-outward same-island BFS unwrap table (prevents +-2pi spider-edge branch traps) */
    int      do_unwrap;
    int32_t *unwrap_ord;  /* [n_pup] active pixel order (deepest interior -> spider/rim) */
    int32_t *unwrap_2d_i; /* [n_pup] matching 2D-padded offset pup_2d_i[unwrap_ord[k]] */
    uint8_t *unwrap_ncnt; /* [n_pup] count of already-visited same-island neighbors */
    int32_t *unwrap_nidx; /* [n_pup * PYWFS_FFT_MAX_NBR] visited neighbor compact indices */
    int32_t *unwrap_n2d;  /* [n_pup * PYWFS_FFT_MAX_NBR] visited neighbor 2D-padded offsets */

    /* Contiguous 2D-padded pupil buffers for branchless AVX-512 direct load & 4-nbr stencil */
    int      wf_stride;   /* (n_wf + 15) & ~15 */
    int      wf_size;     /* n_wf * wf_stride */
    int      n_chunks;    /* wf_size / 16 */
    int      lap_is_4nbr; /* 1 if every Laplacian edge is strict step=1 4-neighbor */
    uint8_t *act_2d;      /* [wf_size] */
    float   *amp_2d;      /* [wf_size] */
    float   *amp2_2d;     /* [wf_size] */
    float   *deg_2d;      /* [wf_size] */
    uint16_t *m_act;      /* [n_chunks] 16-lane active pixel bitmask */
    uint16_t *m_L;        /* [n_chunks] 16-lane same-island left neighbor bitmask */
    uint16_t *m_R;        /* [n_chunks] 16-lane same-island right neighbor bitmask */
    uint16_t *m_U;        /* [n_chunks] 16-lane same-island up neighbor bitmask */
    uint16_t *m_D;        /* [n_chunks] 16-lane same-island down neighbor bitmask */

    /* 2D padded work vectors with 1 guard row above and below (allocated as *_raw) */
    float *phi_2d_raw, *Ep_re_2d_raw, *Ep_im_2d_raw;
    float *g_2d_raw, *d_2d_raw, *r_2d_raw, *z_2d_raw, *p_2d_raw, *Ap_2d_raw, *inv_diag_2d_raw;
    float *chi_2d_raw, *gc_2d_raw, *dc_2d_raw, *rc_2d_raw, *zc_2d_raw;
    float *pc_2d_raw, *Apc_2d_raw, *inv_dchi_2d_raw;
    float *phi_2d, *Ep_re_2d, *Ep_im_2d;
    float *g_2d, *d_2d, *r_2d, *z_2d, *p_2d, *Ap_2d, *inv_diag_2d;
    float *chi_2d, *gc_2d, *dc_2d, *rc_2d, *zc_2d, *pc_2d, *Apc_2d, *inv_dchi_2d;

    /* Pre-packed focal-plane mask in row-strip SoA layout [S * N * 16] (scaled by 1/N^2) */
    float *M_row_re;
    float *M_row_im;

    /* Pre-packed pixel gain pg_unit and optional incoherent halo template I_inc [S * N * 16] */
    float *pg_col;
    float *i_inc_col;
    int    has_i_inc;

    /* Backend selector: 0 = 16-lane AVX-512 Stockham, 1 = portable single-precision FFTW3F */
    int            use_fftw;
    float         *M_2d_re;     /* [N * N] scaled by 1/N^2 (FFTW3F fallback path) */
    float         *M_2d_im;     /* [N * N] scaled by 1/N^2 (FFTW3F fallback path) */
    fftwf_plan     plan_fwd;
    fftwf_plan     plan_inv;
    fftwf_complex *fftw_buf;    /* [N * N] scratch buffer (FFTW3F fallback path) */
    float         *prolong_c2d; /* [n_wf * n_wf] coarse->fine scratch (arbitrary N safe) */

#if defined(__AVX512F__)
    pywfs_avx512_plan_t plan;
#endif

    /* Working buffers (all 64B aligned) */
    float *tmp_row_re;
    float *tmp_row_im;
    float *tmp_col_re;
    float *tmp_col_im;
    float *Ep_re;  /* [n_pup_pad] pup_amp * cos(phi) */
    float *Ep_im;  /* [n_pup_pad] pup_amp * sin(phi) */
    float *Ew_re;  /* [S * N * 16] col-strip SoA */
    float *Ew_im;  /* [S * N * 16] col-strip SoA */
    float *I_coh;  /* [S * N * 16] unit-flux pg * |Ew|^2 */
    float *I_hat;  /* [S * N * 16] col-strip SoA (in photons) */
    float *Y_col;  /* [S * N * 16] col-strip SoA (observed photons) */
    float *inv_v;  /* [S * N * 16] col-strip SoA (1 / (max(I_hat, floor) + ron2)) */
    float *wc_re;  /* [S * N * 16] 2 * pg * Ew_re */
    float *wc_im;  /* [S * N * 16] 2 * pg * Ew_im */
    float *wbuf;   /* [S * N * 16] real WFS-plane work vector (res*inv_v or Jp*inv_v) */

    /* Active-pixel compact CG vectors [n_pup_pad] */
    float *phi;
    float *g_vec;
    float *d_vec;
    float *r_vec;
    float *z_vec;
    float *p_vec;
    float *Ap_vec;
    float *inv_diag;
    float *chi;
    float *gc_vec;
    float *dc_vec;
    float *rc_vec;
    float *zc_vec;
    float *pc_vec;
    float *Apc_vec;
    float *inv_dchi;
} pywfs_fft_level_t;

static int pywfs_level_init(
    pywfs_fft_level_t *lv,
    int                N,
    const float       *pup_amp_2d,
    const uint8_t     *pup_mask_2d,
    const float       *mfoc_re_2d,
    const float       *mfoc_im_2d,
    const float       *pg_2d,
    const float       *i_inc_2d)
{
    memset(lv, 0, sizeof(*lv));
    if (N < 16 || (N % 2) != 0)
    {
        return -1;
    }
#if defined(__AVX512F__)
    if (pywfs_avx512_size_supported(N))
    {
        lv->use_fftw = 0;
        pywfs_avx512_plan_init(&lv->plan, N);
    }
    else
    {
        lv->use_fftw = 1;
    }
#else
    lv->use_fftw = 1;
#endif
    lv->N        = N;
    lv->n_wf     = N / 2;
    lv->pad      = (N - lv->n_wf) / 2;
    lv->n_strips = (N + 15) / 16;
    lv->N_pad    = lv->n_strips * 16;
    lv->pup_s0   = lv->pad / 16;
    lv->pup_s1   = (lv->pad + lv->n_wf + 15) / 16;
    if (lv->pup_s1 > lv->n_strips)
    {
        lv->pup_s1 = lv->n_strips;
    }

    lv->wf_stride = (lv->n_wf + 15) & ~15;
    lv->wf_size   = lv->n_wf * lv->wf_stride;
    lv->n_chunks  = lv->wf_size / 16;

    int n_wf2   = lv->n_wf * lv->n_wf;
    lv->wf_to_p = (int32_t *) malloc((size_t) n_wf2 * sizeof(int32_t));
    lv->wf_quad = (uint8_t *) malloc((size_t) n_wf2 * sizeof(uint8_t));
    if (lv->wf_to_p == NULL || lv->wf_quad == NULL)
    {
        free(lv->wf_to_p);
        free(lv->wf_quad);
        lv->wf_to_p = NULL;
        lv->wf_quad = NULL;
        return -1;
    }
    int n_pup = 0;
    for (int i = 0; i < n_wf2; i++)
    {
        lv->wf_quad[i] = (uint8_t) ((pup_mask_2d[i] >> 2) & 7u);
        if (pup_mask_2d[i] & 1u)
        {
            lv->wf_to_p[i] = n_pup++;
        }
        else
        {
            lv->wf_to_p[i] = -1;
        }
    }
    lv->n_pup     = n_pup;
    lv->n_pup_pad = (n_pup + 31) & ~31; /* multiple of 32 for FP32 & BF16 SIMD */

    lv->pup_yx    = (int32_t *) pywfs_aligned_calloc((size_t) lv->n_pup_pad, sizeof(int32_t));
    lv->pup_2d_i  = (int32_t *) pywfs_aligned_calloc((size_t) lv->n_pup_pad, sizeof(int32_t));
    lv->pup_col_o = (int32_t *) pywfs_aligned_calloc((size_t) lv->n_pup_pad, sizeof(int32_t));
    lv->pup_amp   = (float *) pywfs_aligned_calloc((size_t) lv->n_pup_pad, sizeof(float));
    lv->pup_amp2  = (float *) pywfs_aligned_calloc((size_t) lv->n_pup_pad, sizeof(float));
    lv->nbr_cnt   = (uint8_t *) pywfs_aligned_calloc((size_t) lv->n_pup_pad, sizeof(uint8_t));
    lv->nbr_idx =
        (int32_t *) pywfs_aligned_calloc((size_t) lv->n_pup_pad * PYWFS_FFT_MAX_NBR, sizeof(int32_t));
    lv->lap_deg = (float *) pywfs_aligned_calloc((size_t) lv->n_pup_pad, sizeof(float));

    lv->act_2d  = (uint8_t *) pywfs_aligned_calloc((size_t) lv->wf_size, sizeof(uint8_t));
    lv->amp_2d  = (float *) pywfs_aligned_calloc((size_t) lv->wf_size, sizeof(float));
    lv->amp2_2d = (float *) pywfs_aligned_calloc((size_t) lv->wf_size, sizeof(float));
    lv->deg_2d  = (float *) pywfs_aligned_calloc((size_t) lv->wf_size, sizeof(float));
    lv->m_act   = (uint16_t *) pywfs_aligned_calloc((size_t) lv->n_chunks, sizeof(uint16_t));
    lv->m_L     = (uint16_t *) pywfs_aligned_calloc((size_t) lv->n_chunks, sizeof(uint16_t));
    lv->m_R     = (uint16_t *) pywfs_aligned_calloc((size_t) lv->n_chunks, sizeof(uint16_t));
    lv->m_U     = (uint16_t *) pywfs_aligned_calloc((size_t) lv->n_chunks, sizeof(uint16_t));
    lv->m_D     = (uint16_t *) pywfs_aligned_calloc((size_t) lv->n_chunks, sizeof(uint16_t));

    uint8_t *nbr4_bits = (uint8_t *) calloc((size_t) lv->wf_size, sizeof(uint8_t));

    for (int y = 0; y < lv->n_wf; y++)
    {
        for (int x = 0; x < lv->n_wf; x++)
        {
            int idx = y * lv->n_wf + x;
            int p   = lv->wf_to_p[idx];
            if (p >= 0)
            {
                int gx             = lv->pad + x;
                int gy             = lv->pad + y;
                int s              = gx / 16;
                int lane           = gx & 15;
                int i2d            = y * lv->wf_stride + x;
                lv->pup_yx[p]      = idx;
                lv->pup_2d_i[p]    = i2d;
                lv->pup_col_o[p]   = (s * N + gy) * 16 + lane;
                lv->pup_amp[p]     = pup_amp_2d[idx];
                lv->pup_amp2[p]    = pup_amp_2d[idx] * pup_amp_2d[idx];
                lv->act_2d[i2d]    = 1u;
                lv->amp_2d[i2d]    = pup_amp_2d[idx];
                lv->amp2_2d[i2d]   = pup_amp_2d[idx] * pup_amp_2d[idx];
            }
        }
    }

    /* Build spider-aware symmetric 2D Laplacian graph (L = L^T >= 0).
     * When every connected edge is strictly step=1 (always true for BFS-segmented islands
     * and clean unsegmented pupils), `lap_is_4nbr = 1` enables the branchless AVX-512 stencil. */
    const int dy4[4]   = { -1, 1, 0, 0 }; /* 0=U, 1=D, 2=L, 3=R */
    const int dx4[4]   = { 0, 0, -1, 1 };
    const uint8_t b4[4] = { 4u, 8u, 1u, 2u }; /* bit0=L, bit1=R, bit2=U, bit3=D */
    lv->lap_is_4nbr    = 1;

    for (int y = 0; y < lv->n_wf; y++)
    {
        for (int x = 0; x < lv->n_wf; x++)
        {
            int idx = y * lv->n_wf + x;
            int p   = lv->wf_to_p[idx];
            if (p < 0)
            {
                continue;
            }
            int     i2d      = y * lv->wf_stride + x;
            uint8_t qp       = lv->wf_quad[idx];
            int     max_step = (qp > 0u) ? 1 : 3;
            for (int d = 0; d < 4; d++)
            {
                for (int step = 1; step <= max_step; step++)
                {
                    int ny = y + step * dy4[d];
                    int nx = x + step * dx4[d];
                    if (ny < 0 || ny >= lv->n_wf || nx < 0 || nx >= lv->n_wf)
                    {
                        break;
                    }
                    int nidx = ny * lv->n_wf + nx;
                    int q    = lv->wf_to_p[nidx];
                    if (q >= 0)
                    {
                        if (qp > 0u && lv->wf_quad[nidx] != qp)
                        {
                            break;
                        }
                        if (lv->nbr_cnt[p] < PYWFS_FFT_MAX_NBR)
                        {
                            lv->nbr_idx[p * PYWFS_FFT_MAX_NBR + lv->nbr_cnt[p]++] = q;
                        }
                        if (step == 1)
                        {
                            nbr4_bits[i2d] |= b4[d];
                        }
                        else
                        {
                            lv->lap_is_4nbr = 0;
                        }
                        break;
                    }
                }
            }
            lv->deg_2d[i2d] = (float) lv->nbr_cnt[p];
        }
    }
    for (int p = 0; p < n_pup; p++)
    {
        lv->lap_deg[p] = (float) lv->nbr_cnt[p];
        lv->pup_amp2_sum += (double) lv->pup_amp2[p];
    }
    if (lv->pup_amp2_sum < 1e-12)
    {
        lv->pup_amp2_sum = 1.0;
    }

    for (int ch = 0; ch < lv->n_chunks; ch++)
    {
        uint16_t ma = 0u, ml = 0u, mr = 0u, mu = 0u, md = 0u;
        for (int l = 0; l < 16; l++)
        {
            int     i2d = ch * 16 + l;
            uint8_t nb  = nbr4_bits[i2d];
            if (lv->act_2d[i2d]) ma |= (uint16_t) (1u << l);
            if (nb & 1u) ml |= (uint16_t) (1u << l);
            if (nb & 2u) mr |= (uint16_t) (1u << l);
            if (nb & 4u) mu |= (uint16_t) (1u << l);
            if (nb & 8u) md |= (uint16_t) (1u << l);
        }
        lv->m_act[ch] = ma;
        lv->m_L[ch]   = ml;
        lv->m_R[ch]   = mr;
        lv->m_U[ch]   = mu;
        lv->m_D[ch]   = md;
    }
    free(nbr4_bits);

    /* Build interior-outward (descending boundary distance) same-island BFS unwrap order.
     * Visiting deepest interior pixels first ensures narrow spider-root wedges always unwrap
     * smoothly from the island interior without ever crossing inter-island spider boundaries. */
    lv->do_unwrap = 0;
    if (n_pup > 0)
    {
        lv->unwrap_ord  = (int32_t *) calloc((size_t) n_pup, sizeof(int32_t));
        lv->unwrap_2d_i = (int32_t *) calloc((size_t) n_pup, sizeof(int32_t));
        lv->unwrap_ncnt = (uint8_t *) calloc((size_t) n_pup, sizeof(uint8_t));
        lv->unwrap_nidx =
            (int32_t *) calloc((size_t) n_pup * PYWFS_FFT_MAX_NBR, sizeof(int32_t));
        lv->unwrap_n2d =
            (int32_t *) calloc((size_t) n_pup * PYWFS_FFT_MAX_NBR, sizeof(int32_t));
        int     *bdist = (int *) malloc((size_t) n_pup * sizeof(int));
        int     *qbuf  = (int *) malloc((size_t) n_pup * sizeof(int));
        uint8_t *enq   = (uint8_t *) calloc((size_t) n_pup, sizeof(uint8_t));
        uint8_t *done  = (uint8_t *) calloc((size_t) n_pup, sizeof(uint8_t));
        int     *bnext = (int *) malloc((size_t) n_pup * sizeof(int));
        if (lv->unwrap_ord && lv->unwrap_2d_i && lv->unwrap_ncnt && lv->unwrap_nidx &&
            lv->unwrap_n2d && bdist && qbuf && enq && done && bnext)
        {
            for (int p = 0; p < n_pup; p++) bdist[p] = -1;
            int qh = 0, qt = 0;
            for (int p = 0; p < n_pup; p++)
            {
                if (lv->nbr_cnt[p] < 4u)
                {
                    bdist[p]   = 0;
                    qbuf[qt++] = p;
                }
            }
            if (qt == 0)
            {
                bdist[0]   = 0;
                qbuf[qt++] = 0;
            }
            int max_d = 0;
            while (qh < qt)
            {
                int p = qbuf[qh++];
                for (int j = 0; j < (int) lv->nbr_cnt[p]; j++)
                {
                    int q = lv->nbr_idx[p * PYWFS_FFT_MAX_NBR + j];
                    if (bdist[q] < 0)
                    {
                        int nd   = bdist[p] + 1;
                        bdist[q] = nd;
                        if (nd > max_d) max_d = nd;
                        qbuf[qt++] = q;
                    }
                }
            }
            for (int p = 0; p < n_pup; p++)
            {
                if (bdist[p] < 0) bdist[p] = 0;
            }
            int *bhead = (int *) malloc((size_t) (max_d + 1) * sizeof(int));
            if (bhead != NULL)
            {
                int out_k = 0;
                while (out_k < n_pup)
                {
                    int seed   = -1;
                    int best_d = -1;
                    for (int p = 0; p < n_pup; p++)
                    {
                        if (!done[p] && bdist[p] > best_d)
                        {
                            best_d = bdist[p];
                            seed   = p;
                        }
                    }
                    if (seed < 0) break;
                    for (int d = 0; d <= max_d; d++) bhead[d] = -1;
                    bnext[seed]   = -1;
                    bhead[best_d] = seed;
                    enq[seed]     = 1u;
                    int top_d     = best_d;
                    while (top_d >= 0)
                    {
                        while (top_d >= 0 && bhead[top_d] < 0) top_d--;
                        if (top_d < 0) break;
                        int p        = bhead[top_d];
                        bhead[top_d] = bnext[p];
                        int k              = out_k++;
                        lv->unwrap_ord[k]  = p;
                        lv->unwrap_2d_i[k] = lv->pup_2d_i[p];
                        uint8_t nall       = lv->nbr_cnt[p];
                        lv->unwrap_ncnt[k] = nall;
                        for (int j = 0; j < (int) nall; j++)
                        {
                            int q = lv->nbr_idx[p * PYWFS_FFT_MAX_NBR + j];
                            lv->unwrap_nidx[k * PYWFS_FFT_MAX_NBR + j] = q;
                            lv->unwrap_n2d[k * PYWFS_FFT_MAX_NBR + j]  = lv->pup_2d_i[q];
                            if (!done[q] && !enq[q])
                            {
                                int dq    = bdist[q];
                                bnext[q]  = bhead[dq];
                                bhead[dq] = q;
                                enq[q]    = 1u;
                                if (dq > top_d) top_d = dq;
                            }
                        }
                        done[p] = 1u;
                    }
                }
                free(bhead);
            }
        }
        free(bdist);
        free(qbuf);
        free(enq);
        free(done);
        free(bnext);
    }

    /* Allocate 2D-padded work vectors with 1 guard row above and below (branchless U/D loads) */
    size_t gsz          = (size_t) (lv->n_wf + 2) * (size_t) lv->wf_stride + 32u;
    int    goff         = lv->wf_stride;
    lv->phi_2d_raw      = (float *) pywfs_aligned_calloc(gsz, sizeof(float));
    lv->Ep_re_2d_raw    = (float *) pywfs_aligned_calloc(gsz, sizeof(float));
    lv->Ep_im_2d_raw    = (float *) pywfs_aligned_calloc(gsz, sizeof(float));
    lv->g_2d_raw        = (float *) pywfs_aligned_calloc(gsz, sizeof(float));
    lv->d_2d_raw        = (float *) pywfs_aligned_calloc(gsz, sizeof(float));
    lv->r_2d_raw        = (float *) pywfs_aligned_calloc(gsz, sizeof(float));
    lv->z_2d_raw        = (float *) pywfs_aligned_calloc(gsz, sizeof(float));
    lv->p_2d_raw        = (float *) pywfs_aligned_calloc(gsz, sizeof(float));
    lv->Ap_2d_raw       = (float *) pywfs_aligned_calloc(gsz, sizeof(float));
    lv->inv_diag_2d_raw = (float *) pywfs_aligned_calloc(gsz, sizeof(float));
    lv->chi_2d_raw      = (float *) pywfs_aligned_calloc(gsz, sizeof(float));
    lv->gc_2d_raw       = (float *) pywfs_aligned_calloc(gsz, sizeof(float));
    lv->dc_2d_raw       = (float *) pywfs_aligned_calloc(gsz, sizeof(float));
    lv->rc_2d_raw       = (float *) pywfs_aligned_calloc(gsz, sizeof(float));
    lv->zc_2d_raw       = (float *) pywfs_aligned_calloc(gsz, sizeof(float));
    lv->pc_2d_raw       = (float *) pywfs_aligned_calloc(gsz, sizeof(float));
    lv->Apc_2d_raw      = (float *) pywfs_aligned_calloc(gsz, sizeof(float));
    lv->inv_dchi_2d_raw = (float *) pywfs_aligned_calloc(gsz, sizeof(float));
    lv->phi_2d          = lv->phi_2d_raw + goff;
    lv->Ep_re_2d        = lv->Ep_re_2d_raw + goff;
    lv->Ep_im_2d        = lv->Ep_im_2d_raw + goff;
    lv->g_2d            = lv->g_2d_raw + goff;
    lv->d_2d            = lv->d_2d_raw + goff;
    lv->r_2d            = lv->r_2d_raw + goff;
    lv->z_2d            = lv->z_2d_raw + goff;
    lv->p_2d            = lv->p_2d_raw + goff;
    lv->Ap_2d           = lv->Ap_2d_raw + goff;
    lv->inv_diag_2d     = lv->inv_diag_2d_raw + goff;
    lv->chi_2d          = lv->chi_2d_raw + goff;
    lv->gc_2d           = lv->gc_2d_raw + goff;
    lv->dc_2d           = lv->dc_2d_raw + goff;
    lv->rc_2d           = lv->rc_2d_raw + goff;
    lv->zc_2d           = lv->zc_2d_raw + goff;
    lv->pc_2d           = lv->pc_2d_raw + goff;
    lv->Apc_2d          = lv->Apc_2d_raw + goff;
    lv->inv_dchi_2d     = lv->inv_dchi_2d_raw + goff;

    size_t sz_soa  = (size_t) lv->n_strips * (size_t) N * 16u + 128u;
    lv->M_row_re   = (float *) pywfs_aligned_calloc(sz_soa, sizeof(float));
    lv->M_row_im   = (float *) pywfs_aligned_calloc(sz_soa, sizeof(float));
    lv->pg_col     = (float *) pywfs_aligned_calloc(sz_soa, sizeof(float));
    lv->i_inc_col  = (float *) pywfs_aligned_calloc(sz_soa, sizeof(float));
    lv->tmp_row_re = (float *) pywfs_aligned_calloc(sz_soa, sizeof(float));
    lv->tmp_row_im = (float *) pywfs_aligned_calloc(sz_soa, sizeof(float));
    lv->tmp_col_re = (float *) pywfs_aligned_calloc(sz_soa, sizeof(float));
    lv->tmp_col_im = (float *) pywfs_aligned_calloc(sz_soa, sizeof(float));
    lv->Ew_re      = (float *) pywfs_aligned_calloc(sz_soa, sizeof(float));
    lv->Ew_im      = (float *) pywfs_aligned_calloc(sz_soa, sizeof(float));
    lv->I_coh      = (float *) pywfs_aligned_calloc(sz_soa, sizeof(float));
    lv->I_hat      = (float *) pywfs_aligned_calloc(sz_soa, sizeof(float));
    lv->Y_col      = (float *) pywfs_aligned_calloc(sz_soa, sizeof(float));
    lv->inv_v      = (float *) pywfs_aligned_calloc(sz_soa, sizeof(float));
    lv->wc_re      = (float *) pywfs_aligned_calloc(sz_soa, sizeof(float));
    lv->wc_im      = (float *) pywfs_aligned_calloc(sz_soa, sizeof(float));
    lv->wbuf       = (float *) pywfs_aligned_calloc(sz_soa, sizeof(float));

    lv->Ep_re       = (float *) pywfs_aligned_calloc((size_t) lv->n_pup_pad, sizeof(float));
    lv->Ep_im       = (float *) pywfs_aligned_calloc((size_t) lv->n_pup_pad, sizeof(float));
    lv->phi         = (float *) pywfs_aligned_calloc((size_t) lv->n_pup_pad, sizeof(float));
    lv->g_vec       = (float *) pywfs_aligned_calloc((size_t) lv->n_pup_pad, sizeof(float));
    lv->d_vec       = (float *) pywfs_aligned_calloc((size_t) lv->n_pup_pad, sizeof(float));
    lv->r_vec       = (float *) pywfs_aligned_calloc((size_t) lv->n_pup_pad, sizeof(float));
    lv->z_vec       = (float *) pywfs_aligned_calloc((size_t) lv->n_pup_pad, sizeof(float));
    lv->p_vec       = (float *) pywfs_aligned_calloc((size_t) lv->n_pup_pad, sizeof(float));
    lv->Ap_vec      = (float *) pywfs_aligned_calloc((size_t) lv->n_pup_pad, sizeof(float));
    lv->inv_diag    = (float *) pywfs_aligned_calloc((size_t) lv->n_pup_pad, sizeof(float));
    lv->chi         = (float *) pywfs_aligned_calloc((size_t) lv->n_pup_pad, sizeof(float));
    lv->gc_vec      = (float *) pywfs_aligned_calloc((size_t) lv->n_pup_pad, sizeof(float));
    lv->dc_vec      = (float *) pywfs_aligned_calloc((size_t) lv->n_pup_pad, sizeof(float));
    lv->rc_vec      = (float *) pywfs_aligned_calloc((size_t) lv->n_pup_pad, sizeof(float));
    lv->zc_vec      = (float *) pywfs_aligned_calloc((size_t) lv->n_pup_pad, sizeof(float));
    lv->pc_vec      = (float *) pywfs_aligned_calloc((size_t) lv->n_pup_pad, sizeof(float));
    lv->Apc_vec     = (float *) pywfs_aligned_calloc((size_t) lv->n_pup_pad, sizeof(float));
    lv->inv_dchi    = (float *) pywfs_aligned_calloc((size_t) lv->n_pup_pad, sizeof(float));
    lv->prolong_c2d = (float *) pywfs_aligned_calloc((size_t) n_wf2, sizeof(float));

    /* Pack M_foc / N^2 into row-strip SoA: [sy * N * 16 + kx * 16 + ly] */
    const float inv_n2 = 1.0f / ((float) N * (float) N);
    if (lv->use_fftw)
    {
        size_t n2   = (size_t) N * (size_t) N;
        lv->M_2d_re = (float *) pywfs_aligned_calloc(n2, sizeof(float));
        lv->M_2d_im = (float *) pywfs_aligned_calloc(n2, sizeof(float));
        for (size_t i = 0; i < n2; i++)
        {
            lv->M_2d_re[i] = mfoc_re_2d[i] * inv_n2;
            lv->M_2d_im[i] = mfoc_im_2d[i] * inv_n2;
        }
        lv->fftw_buf = (fftwf_complex *) fftwf_malloc(n2 * sizeof(fftwf_complex));
        lv->plan_fwd = fftwf_plan_dft_2d(N, N, lv->fftw_buf, lv->fftw_buf, FFTW_FORWARD,
                                         FFTW_ESTIMATE);
        lv->plan_inv = fftwf_plan_dft_2d(N, N, lv->fftw_buf, lv->fftw_buf, FFTW_BACKWARD,
                                         FFTW_ESTIMATE);
    }
    for (int sy = 0; sy < lv->n_strips; sy++)
    {
        for (int kx = 0; kx < N; kx++)
        {
            float *dr = &lv->M_row_re[(sy * N + kx) * 16];
            float *di = &lv->M_row_im[(sy * N + kx) * 16];
            for (int ly = 0; ly < 16; ly++)
            {
                int ky = sy * 16 + ly;
                if (ky < N)
                {
                    dr[ly] = mfoc_re_2d[ky * N + kx] * inv_n2;
                    di[ly] = mfoc_im_2d[ky * N + kx] * inv_n2;
                }
            }
        }
    }

    /* Pack pg_unit (and optional i_inc_2d) into col-strip SoA: [sx * N * 16 + y * 16 + lx] */
    lv->has_i_inc = (i_inc_2d != NULL) ? 1 : 0;
    for (int sx = 0; sx < lv->n_strips; sx++)
    {
        for (int y = 0; y < N; y++)
        {
            float *dp = &lv->pg_col[(sx * N + y) * 16];
            float *di = &lv->i_inc_col[(sx * N + y) * 16];
            for (int lx = 0; lx < 16; lx++)
            {
                int x = sx * 16 + lx;
                if (x < N)
                {
                    dp[lx] = pg_2d[y * N + x];
                    di[lx] = (i_inc_2d != NULL) ? i_inc_2d[y * N + x] : 0.0f;
                }
            }
        }
    }
    return 0;
}

static void pywfs_level_free(pywfs_fft_level_t *lv)
{
    if (lv->use_fftw)
    {
        if (lv->plan_fwd != NULL) fftwf_destroy_plan(lv->plan_fwd);
        if (lv->plan_inv != NULL) fftwf_destroy_plan(lv->plan_inv);
        if (lv->fftw_buf != NULL) fftwf_free(lv->fftw_buf);
        free(lv->M_2d_re);
        free(lv->M_2d_im);
    }
    free(lv->prolong_c2d);
    free(lv->wf_to_p);
    free(lv->wf_quad);
    free(lv->pup_yx);
    free(lv->pup_2d_i);
    free(lv->pup_col_o);
    free(lv->pup_amp);
    free(lv->pup_amp2);
    free(lv->nbr_cnt);
    free(lv->nbr_idx);
    free(lv->lap_deg);
    free(lv->unwrap_ord);
    free(lv->unwrap_2d_i);
    free(lv->unwrap_ncnt);
    free(lv->unwrap_nidx);
    free(lv->unwrap_n2d);
    free(lv->act_2d);
    free(lv->amp_2d);
    free(lv->amp2_2d);
    free(lv->deg_2d);
    free(lv->m_act);
    free(lv->m_L);
    free(lv->m_R);
    free(lv->m_U);
    free(lv->m_D);
    free(lv->phi_2d_raw);
    free(lv->Ep_re_2d_raw);
    free(lv->Ep_im_2d_raw);
    free(lv->g_2d_raw);
    free(lv->d_2d_raw);
    free(lv->r_2d_raw);
    free(lv->z_2d_raw);
    free(lv->p_2d_raw);
    free(lv->Ap_2d_raw);
    free(lv->inv_diag_2d_raw);
    free(lv->chi_2d_raw);
    free(lv->gc_2d_raw);
    free(lv->dc_2d_raw);
    free(lv->rc_2d_raw);
    free(lv->zc_2d_raw);
    free(lv->pc_2d_raw);
    free(lv->Apc_2d_raw);
    free(lv->inv_dchi_2d_raw);
    free(lv->M_row_re);
    free(lv->M_row_im);
    free(lv->pg_col);
    free(lv->i_inc_col);
    free(lv->tmp_row_re);
    free(lv->tmp_row_im);
    free(lv->tmp_col_re);
    free(lv->tmp_col_im);
    free(lv->Ep_re);
    free(lv->Ep_im);
    free(lv->Ew_re);
    free(lv->Ew_im);
    free(lv->I_coh);
    free(lv->I_hat);
    free(lv->Y_col);
    free(lv->inv_v);
    free(lv->wc_re);
    free(lv->wc_im);
    free(lv->wbuf);
    free(lv->phi);
    free(lv->g_vec);
    free(lv->d_vec);
    free(lv->r_vec);
    free(lv->z_vec);
    free(lv->p_vec);
    free(lv->Ap_vec);
    free(lv->inv_diag);
    free(lv->chi);
    free(lv->gc_vec);
    free(lv->dc_vec);
    free(lv->rc_vec);
    free(lv->zc_vec);
    free(lv->pc_vec);
    free(lv->Apc_vec);
    free(lv->inv_dchi);
    memset(lv, 0, sizeof(*lv));
}

/* ============================================================================
 * 3. Parallel AVX-512 2D Optical Propagation Kernels (Standard 3-Pass & Fused 5-Pass)
 * ============================================================================ */

typedef struct
{
    pywfs_fft_level_t *lv;
    int                mode; /* 0=fwd(Ep), 1=J(p_phi[,p_chi]), 2=JT(wbuf) */
    int                use_2d; /* 1: read/write direct 2D-padded pupil buffers */
    float              flux;
    float              alpha;
    float              ron2;
    float              floor_ph;
    float             *dst_pup;
    float             *dst_chi; /* optional log-amplitude adjoint output (NULL=phase-only) */
    const float       *src_pup;
    const float       *src_chi; /* optional log-amplitude perturbation (NULL=phase-only) */
} pywfs_prop_arg_t;

#if defined(__AVX512F__)

static void pywfs_pass1_col_fwd(int tid, int nth, void *varg)
{
    pywfs_prop_arg_t  *pa = (pywfs_prop_arg_t *) varg;
    pywfs_fft_level_t *lv = pa->lv;
    const int          N  = lv->N;
    const int          S  = lv->n_strips;
    const int          ws = lv->wf_stride;
    const int          s0 = (tid * S) / nth;
    const int          s1 = ((tid + 1) * S) / nth;

    __m512 ar[PYWFS_FFT_MAX_N];
    __m512 ai[PYWFS_FFT_MAX_N];
    __m512 br[PYWFS_FFT_MAX_N];
    __m512 bi[PYWFS_FFT_MAX_N];

    for (int sx = s0; sx < s1; sx++)
    {
        int is_pup_mode = (pa->mode == 0 || pa->mode == 1);
        if (is_pup_mode && (sx < lv->pup_s0 || sx >= lv->pup_s1))
        {
            int xbase = sx * 16;
            int xend  = (xbase + 16 < N) ? (xbase + 16) : N;
            for (int sy = 0; sy < S; sy++)
            {
                memset(&lv->tmp_row_re[(sy * N + xbase) * 16], 0,
                       (size_t) (xend - xbase) * 16u * sizeof(float));
                memset(&lv->tmp_row_im[(sy * N + xbase) * 16], 0,
                       (size_t) (xend - xbase) * 16u * sizeof(float));
            }
            continue;
        }

        __m512 *or_;
        __m512 *oi_;
        if (is_pup_mode && pa->use_2d)
        {
            for (int y = 0; y < lv->pad; y++)
            {
                ar[y] = _mm512_setzero_ps();
                ai[y] = _mm512_setzero_ps();
            }
            for (int y = lv->pad + lv->n_wf; y < N; y++)
            {
                ar[y] = _mm512_setzero_ps();
                ai[y] = _mm512_setzero_ps();
            }
            int       x0    = sx * 16 - lv->pad;
            __mmask16 xmask = 0u;
            for (int l = 0; l < 16; l++)
            {
                if (x0 + l >= 0 && x0 + l < lv->n_wf)
                {
                    xmask |= (__mmask16) (1u << l);
                }
            }
            if (x0 >= 0 && x0 + 16 <= ws)
            {
                if (pa->mode == 0)
                {
                    for (int y = 0; y < lv->n_wf; y++)
                    {
                        int off         = y * ws + x0;
                        ar[lv->pad + y] = _mm512_maskz_loadu_ps(xmask, lv->Ep_re_2d + off);
                        ai[lv->pad + y] = _mm512_maskz_loadu_ps(xmask, lv->Ep_im_2d + off);
                    }
                }
                else if (pa->src_chi == NULL)
                {
                    const float *pv = pa->src_pup;
                    const __m512 z0 = _mm512_setzero_ps();
                    for (int y = 0; y < lv->n_wf; y++)
                    {
                        int    off      = y * ws + x0;
                        __m512 er       = _mm512_maskz_loadu_ps(xmask, lv->Ep_re_2d + off);
                        __m512 ei       = _mm512_maskz_loadu_ps(xmask, lv->Ep_im_2d + off);
                        __m512 pp       = _mm512_maskz_loadu_ps(xmask, pv + off);
                        ar[lv->pad + y] = _mm512_fnmadd_ps(ei, pp, z0);
                        ai[lv->pad + y] = _mm512_mul_ps(er, pp);
                    }
                }
                else
                {
                    /* Joint dEp = Ep * (p_chi + i * p_phi) in the same single complex 2D FFT */
                    const float *pv = pa->src_pup;
                    const float *cv = pa->src_chi;
                    for (int y = 0; y < lv->n_wf; y++)
                    {
                        int    off      = y * ws + x0;
                        __m512 er       = _mm512_maskz_loadu_ps(xmask, lv->Ep_re_2d + off);
                        __m512 ei       = _mm512_maskz_loadu_ps(xmask, lv->Ep_im_2d + off);
                        __m512 pp       = _mm512_maskz_loadu_ps(xmask, pv + off);
                        __m512 pc       = _mm512_maskz_loadu_ps(xmask, cv + off);
                        ar[lv->pad + y] = _mm512_fmsub_ps(er, pc, _mm512_mul_ps(ei, pp));
                        ai[lv->pad + y] = _mm512_fmadd_ps(ei, pc, _mm512_mul_ps(er, pp));
                    }
                }
            }
            else
            {
                float tmp_r[16];
                float tmp_i[16];
                for (int y = 0; y < lv->n_wf; y++)
                {
                    for (int l = 0; l < 16; l++)
                    {
                        int x = x0 + l;
                        if (x >= 0 && x < lv->n_wf)
                        {
                            int off = y * ws + x;
                            if (pa->mode == 0)
                            {
                                tmp_r[l] = lv->Ep_re_2d[off];
                                tmp_i[l] = lv->Ep_im_2d[off];
                            }
                            else
                            {
                                float pp = pa->src_pup[off];
                                float pc = (pa->src_chi != NULL) ? pa->src_chi[off] : 0.0f;
                                tmp_r[l] = lv->Ep_re_2d[off] * pc - lv->Ep_im_2d[off] * pp;
                                tmp_i[l] = lv->Ep_im_2d[off] * pc + lv->Ep_re_2d[off] * pp;
                            }
                        }
                        else
                        {
                            tmp_r[l] = 0.0f;
                            tmp_i[l] = 0.0f;
                        }
                    }
                    ar[lv->pad + y] = _mm512_loadu_ps(tmp_r);
                    ai[lv->pad + y] = _mm512_loadu_ps(tmp_i);
                }
            }
            pywfs_fft1d_v16(&lv->plan, ar, ai, br, bi, 0, 1, &or_, &oi_);
        }
        else if (pa->mode == 0)
        {
            for (int y = 0; y < N; y++)
            {
                ar[y] = _mm512_setzero_ps();
                ai[y] = _mm512_setzero_ps();
            }
            float tmp_r[16];
            float tmp_i[16];
            for (int y = 0; y < lv->n_wf; y++)
            {
                int gy  = lv->pad + y;
                int any = 0;
                for (int lx = 0; lx < 16; lx++)
                {
                    int x = sx * 16 + lx - lv->pad;
                    if (x >= 0 && x < lv->n_wf)
                    {
                        int p = lv->wf_to_p[y * lv->n_wf + x];
                        if (p >= 0)
                        {
                            tmp_r[lx] = lv->Ep_re[p];
                            tmp_i[lx] = lv->Ep_im[p];
                            any       = 1;
                            continue;
                        }
                    }
                    tmp_r[lx] = 0.0f;
                    tmp_i[lx] = 0.0f;
                }
                if (any)
                {
                    ar[gy] = _mm512_loadu_ps(tmp_r);
                    ai[gy] = _mm512_loadu_ps(tmp_i);
                }
            }
            pywfs_fft1d_v16(&lv->plan, ar, ai, br, bi, 0, 1, &or_, &oi_);
        }
        else if (pa->mode == 1)
        {
            const float *pv = pa->src_pup;
            const float *cv = pa->src_chi;
            for (int y = 0; y < N; y++)
            {
                ar[y] = _mm512_setzero_ps();
                ai[y] = _mm512_setzero_ps();
            }
            float tmp_r[16];
            float tmp_i[16];
            for (int y = 0; y < lv->n_wf; y++)
            {
                int gy  = lv->pad + y;
                int any = 0;
                for (int lx = 0; lx < 16; lx++)
                {
                    int x = sx * 16 + lx - lv->pad;
                    if (x >= 0 && x < lv->n_wf)
                    {
                        int p = lv->wf_to_p[y * lv->n_wf + x];
                        if (p >= 0)
                        {
                            float pp  = pv[p];
                            float pc  = (cv != NULL) ? cv[p] : 0.0f;
                            tmp_r[lx] = lv->Ep_re[p] * pc - lv->Ep_im[p] * pp;
                            tmp_i[lx] = lv->Ep_im[p] * pc + lv->Ep_re[p] * pp;
                            any       = 1;
                            continue;
                        }
                    }
                    tmp_r[lx] = 0.0f;
                    tmp_i[lx] = 0.0f;
                }
                if (any)
                {
                    ar[gy] = _mm512_loadu_ps(tmp_r);
                    ai[gy] = _mm512_loadu_ps(tmp_i);
                }
            }
            pywfs_fft1d_v16(&lv->plan, ar, ai, br, bi, 0, 1, &or_, &oi_);
        }
        else
        {
            const float *wb = &lv->wbuf[sx * N * 16];
            const float *wr = &lv->wc_re[sx * N * 16];
            const float *wi = &lv->wc_im[sx * N * 16];
            for (int y = 0; y < N; y++)
            {
                __m512 v = _mm512_load_ps(wb + y * 16);
                ar[y]    = _mm512_mul_ps(v, _mm512_load_ps(wr + y * 16));
                ai[y]    = _mm512_mul_ps(v, _mm512_load_ps(wi + y * 16));
            }
            pywfs_fft1d_v16(&lv->plan, ar, ai, br, bi, 0, 0, &or_, &oi_);
        }

        int xbase = sx * 16;
        int nval  = (xbase + 16 <= N) ? 16 : (N - xbase);
        for (int sy = 0; sy < S; sy++)
        {
            __m512 tr[16];
            __m512 ti[16];
            for (int ly = 0; ly < 16; ly++)
            {
                int y = sy * 16 + ly;
                if (y < N)
                {
                    tr[ly] = or_[y];
                    ti[ly] = oi_[y];
                }
                else
                {
                    tr[ly] = _mm512_setzero_ps();
                    ti[ly] = _mm512_setzero_ps();
                }
            }
            pywfs_transpose16x16_ps(tr);
            pywfs_transpose16x16_ps(ti);
            float *dr = &lv->tmp_row_re[(sy * N + xbase) * 16];
            float *di = &lv->tmp_row_im[(sy * N + xbase) * 16];
            for (int lx = 0; lx < nval; lx++)
            {
                _mm512_store_ps(dr + lx * 16, tr[lx]);
                _mm512_store_ps(di + lx * 16, ti[lx]);
            }
        }
    }
}

static void pywfs_pass2_row_mask_inv(int tid, int nth, void *varg)
{
    pywfs_prop_arg_t  *pa   = (pywfs_prop_arg_t *) varg;
    pywfs_fft_level_t *lv   = pa->lv;
    const int          N    = lv->N;
    const int          S    = lv->n_strips;
    const int          sy0  = (tid * S) / nth;
    const int          sy1  = ((tid + 1) * S) / nth;
    const int          conj = (pa->mode == 2) ? 1 : 0;

    __m512 ar[PYWFS_FFT_MAX_N];
    __m512 ai[PYWFS_FFT_MAX_N];
    __m512 br[PYWFS_FFT_MAX_N];
    __m512 bi[PYWFS_FFT_MAX_N];

    for (int sy = sy0; sy < sy1; sy++)
    {
        const float *sr = &lv->tmp_row_re[sy * N * 16];
        const float *si = &lv->tmp_row_im[sy * N * 16];
        for (int x = 0; x < N; x++)
        {
            ar[x] = _mm512_load_ps(sr + x * 16);
            ai[x] = _mm512_load_ps(si + x * 16);
        }
        __m512 *fr;
        __m512 *fi;
        pywfs_fft1d_v16(&lv->plan, ar, ai, br, bi, 0, 0, &fr, &fi);

        const float *mr = &lv->M_row_re[sy * N * 16];
        const float *mi = &lv->M_row_im[sy * N * 16];
        if (!conj)
        {
            for (int kx = 0; kx < N; kx++)
            {
                __m512 wr = _mm512_load_ps(mr + kx * 16);
                __m512 wi = _mm512_load_ps(mi + kx * 16);
                pywfs_cmul_v(fr[kx], fi[kx], wr, wi, &ar[kx], &ai[kx]);
            }
        }
        else
        {
            const __m512 zero = _mm512_setzero_ps();
            for (int kx = 0; kx < N; kx++)
            {
                __m512 wr = _mm512_load_ps(mr + kx * 16);
                __m512 wi = _mm512_sub_ps(zero, _mm512_load_ps(mi + kx * 16));
                pywfs_cmul_v(fr[kx], fi[kx], wr, wi, &ar[kx], &ai[kx]);
            }
        }
        __m512 *or_;
        __m512 *oi_;
        pywfs_fft1d_v16(&lv->plan, ar, ai, br, bi, 1, 0, &or_, &oi_);

        int ybase = sy * 16;
        int nval  = (ybase + 16 <= N) ? 16 : (N - ybase);
        int sx_lo = (pa->mode == 2) ? lv->pup_s0 : 0;
        int sx_hi = (pa->mode == 2) ? lv->pup_s1 : S;
        for (int sx = sx_lo; sx < sx_hi; sx++)
        {
            __m512 tr[16];
            __m512 ti[16];
            for (int lx = 0; lx < 16; lx++)
            {
                int x = sx * 16 + lx;
                if (x < N)
                {
                    tr[lx] = or_[x];
                    ti[lx] = oi_[x];
                }
                else
                {
                    tr[lx] = _mm512_setzero_ps();
                    ti[lx] = _mm512_setzero_ps();
                }
            }
            pywfs_transpose16x16_ps(tr);
            pywfs_transpose16x16_ps(ti);
            float *dr = &lv->tmp_col_re[(sx * N + ybase) * 16];
            float *di = &lv->tmp_col_im[(sx * N + ybase) * 16];
            for (int ly = 0; ly < nval; ly++)
            {
                _mm512_store_ps(dr + ly * 16, tr[ly]);
                _mm512_store_ps(di + ly * 16, ti[ly]);
            }
        }
    }
}

static void pywfs_pass3_col_inv(int tid, int nth, void *varg)
{
    pywfs_prop_arg_t  *pa    = (pywfs_prop_arg_t *) varg;
    pywfs_fft_level_t *lv    = pa->lv;
    const int          N     = lv->N;
    const int          S     = lv->n_strips;
    const int          ws    = lv->wf_stride;
    const int          sx_lo = (pa->mode == 2) ? lv->pup_s0 : 0;
    const int          sx_hi = (pa->mode == 2) ? lv->pup_s1 : S;
    const int          ns    = sx_hi - sx_lo;
    const int          s0    = sx_lo + (tid * ns) / nth;
    const int          s1    = sx_lo + ((tid + 1) * ns) / nth;

    __m512 ar[PYWFS_FFT_MAX_N];
    __m512 ai[PYWFS_FFT_MAX_N];
    __m512 br[PYWFS_FFT_MAX_N];
    __m512 bi[PYWFS_FFT_MAX_N];

    for (int sx = s0; sx < s1; sx++)
    {
        const float *sr = &lv->tmp_col_re[sx * N * 16];
        const float *si = &lv->tmp_col_im[sx * N * 16];
        for (int y = 0; y < N; y++)
        {
            ar[y] = _mm512_load_ps(sr + y * 16);
            ai[y] = _mm512_load_ps(si + y * 16);
        }
        __m512 *or_;
        __m512 *oi_;
        pywfs_fft1d_v16(&lv->plan, ar, ai, br, bi, 1, 0, &or_, &oi_);

        if (pa->mode == 0)
        {
            const float  a_inc  = (lv->has_i_inc && pa->alpha > 0.0f) ? pa->alpha : 0.0f;
            const __m512 vfc    = _mm512_set1_ps(pa->flux * (1.0f - a_inc));
            const __m512 vfi    = _mm512_set1_ps(pa->flux * a_inc);
            const __m512 vtwo   = _mm512_set1_ps(2.0f);
            const __m512 vfloor = _mm512_set1_ps(pa->floor_ph);
            const __m512 vron2  = _mm512_set1_ps(pa->ron2);
            const int    base   = sx * N * 16;
            const int    nval   = (sx * 16 + 16 <= N) ? 16 : (N - sx * 16);
            __mmask16    lmask  = (nval == 16) ? (__mmask16) 0xFFFFu
                                               : (__mmask16) ((1u << nval) - 1u);

            for (int y = 0; y < N; y++)
            {
                int    off = base + y * 16;
                __m512 er  = _mm512_maskz_mov_ps(lmask, or_[y]);
                __m512 ei  = _mm512_maskz_mov_ps(lmask, oi_[y]);
                __m512 pg0 = _mm512_load_ps(lv->pg_col + off);
                __m512 i2  = _mm512_fmadd_ps(er, er, _mm512_mul_ps(ei, ei));
                __m512 ic  = _mm512_mul_ps(pg0, i2);
                __m512 ih  = _mm512_fmadd_ps(vfc, ic,
                                             _mm512_mul_ps(vfi, _mm512_load_ps(lv->i_inc_col + off)));
                __m512 p2  = _mm512_mul_ps(vtwo, _mm512_mul_ps(vfc, pg0));
                __m512 iv  = _mm512_maskz_mov_ps(
                    lmask, pywfs_avx512_rcp_nr_ps(_mm512_add_ps(_mm512_max_ps(ih, vfloor), vron2)));
                __m512 res = _mm512_sub_ps(ih, _mm512_load_ps(lv->Y_col + off));
                _mm512_store_ps(lv->Ew_re + off, er);
                _mm512_store_ps(lv->Ew_im + off, ei);
                _mm512_store_ps(lv->I_coh + off, ic);
                _mm512_store_ps(lv->I_hat + off, ih);
                _mm512_store_ps(lv->wc_re + off, _mm512_mul_ps(p2, er));
                _mm512_store_ps(lv->wc_im + off, _mm512_mul_ps(p2, ei));
                _mm512_store_ps(lv->inv_v + off, iv);
                _mm512_store_ps(lv->wbuf + off, _mm512_mul_ps(iv, res));
            }
        }
        else if (pa->mode == 1)
        {
            const int base = sx * N * 16;
            for (int y = 0; y < N; y++)
            {
                int    off = base + y * 16;
                __m512 jp  = _mm512_fmadd_ps(_mm512_load_ps(lv->wc_re + off), or_[y],
                                             _mm512_mul_ps(_mm512_load_ps(lv->wc_im + off), oi_[y]));
                _mm512_store_ps(lv->wbuf + off, _mm512_mul_ps(_mm512_load_ps(lv->inv_v + off), jp));
            }
        }
        else if (pa->use_2d)
        {
            int       x0    = sx * 16 - lv->pad;
            __mmask16 xmask = 0u;
            for (int l = 0; l < 16; l++)
            {
                if (x0 + l >= 0 && x0 + l < lv->n_wf)
                {
                    xmask |= (__mmask16) (1u << l);
                }
            }
            if (x0 >= 0 && x0 + 16 <= ws)
            {
                if (pa->dst_chi == NULL)
                {
                    for (int y = 0; y < lv->n_wf; y++)
                    {
                        int    off  = y * ws + x0;
                        __m512 er   = _mm512_maskz_loadu_ps(xmask, lv->Ep_re_2d + off);
                        __m512 ei   = _mm512_maskz_loadu_ps(xmask, lv->Ep_im_2d + off);
                        __m512 vout = _mm512_fmsub_ps(er, oi_[lv->pad + y],
                                                      _mm512_mul_ps(ei, or_[lv->pad + y]));
                        _mm512_mask_storeu_ps(pa->dst_pup + off, xmask, vout);
                    }
                }
                else
                {
                    /* Extract both Im(Ep* w) [phase] and Re(Ep* w) [log-amp] from same FFT */
                    for (int y = 0; y < lv->n_wf; y++)
                    {
                        int    off  = y * ws + x0;
                        __m512 er   = _mm512_maskz_loadu_ps(xmask, lv->Ep_re_2d + off);
                        __m512 ei   = _mm512_maskz_loadu_ps(xmask, lv->Ep_im_2d + off);
                        __m512 wr   = or_[lv->pad + y];
                        __m512 wi   = oi_[lv->pad + y];
                        __m512 vphi = _mm512_fmsub_ps(er, wi, _mm512_mul_ps(ei, wr));
                        __m512 vchi = _mm512_fmadd_ps(er, wr, _mm512_mul_ps(ei, wi));
                        _mm512_mask_storeu_ps(pa->dst_pup + off, xmask, vphi);
                        _mm512_mask_storeu_ps(pa->dst_chi + off, xmask, vchi);
                    }
                }
            }
            else
            {
                float tr[16];
                float ti[16];
                for (int y = 0; y < lv->n_wf; y++)
                {
                    _mm512_storeu_ps(tr, or_[lv->pad + y]);
                    _mm512_storeu_ps(ti, oi_[lv->pad + y]);
                    for (int l = 0; l < 16; l++)
                    {
                        int x = x0 + l;
                        if (x >= 0 && x < lv->n_wf)
                        {
                            int off          = y * ws + x;
                            pa->dst_pup[off] = lv->Ep_re_2d[off] * ti[l] - lv->Ep_im_2d[off] * tr[l];
                            if (pa->dst_chi != NULL)
                            {
                                pa->dst_chi[off] =
                                    lv->Ep_re_2d[off] * tr[l] + lv->Ep_im_2d[off] * ti[l];
                            }
                        }
                    }
                }
            }
        }
        else
        {
            float *dst  = pa->dst_pup;
            float *dstc = pa->dst_chi;
            float  tr[16];
            float  ti[16];
            for (int y = 0; y < lv->n_wf; y++)
            {
                int gy = lv->pad + y;
                _mm512_storeu_ps(tr, or_[gy]);
                _mm512_storeu_ps(ti, oi_[gy]);
                for (int lx = 0; lx < 16; lx++)
                {
                    int x = sx * 16 + lx - lv->pad;
                    if (x >= 0 && x < lv->n_wf)
                    {
                        int p = lv->wf_to_p[y * lv->n_wf + x];
                        if (p >= 0)
                        {
                            dst[p] = lv->Ep_re[p] * ti[lx] - lv->Ep_im[p] * tr[lx];
                            if (dstc != NULL)
                            {
                                dstc[p] = lv->Ep_re[p] * tr[lx] + lv->Ep_im[p] * ti[lx];
                            }
                        }
                    }
                }
            }
        }
    }
}

/* FUSED Pass 3 (col inv) + Adjoint Pass 1 (col fwd) IN-REGISTER!
 * Eliminates 1 full thread barrier and the entire wbuf store/reload round-trip for BOTH
 * forward+gradient (mode=0) and J^T W J (mode=1). */
static void pywfs_pass3_fused_col_inv_adj_fwd(int tid, int nth, void *varg)
{
    pywfs_prop_arg_t  *pa = (pywfs_prop_arg_t *) varg;
    pywfs_fft_level_t *lv = pa->lv;
    const int          N  = lv->N;
    const int          S  = lv->n_strips;
    const int          s0 = (tid * S) / nth;
    const int          s1 = ((tid + 1) * S) / nth;

    __m512 ar[PYWFS_FFT_MAX_N];
    __m512 ai[PYWFS_FFT_MAX_N];
    __m512 br[PYWFS_FFT_MAX_N];
    __m512 bi[PYWFS_FFT_MAX_N];

    for (int sx = s0; sx < s1; sx++)
    {
        const float *sr = &lv->tmp_col_re[sx * N * 16];
        const float *si = &lv->tmp_col_im[sx * N * 16];
        for (int y = 0; y < N; y++)
        {
            ar[y] = _mm512_load_ps(sr + y * 16);
            ai[y] = _mm512_load_ps(si + y * 16);
        }
        __m512 *or_;
        __m512 *oi_;
        pywfs_fft1d_v16(&lv->plan, ar, ai, br, bi, 1, 0, &or_, &oi_);

        const int base  = sx * N * 16;
        const int nval  = (sx * 16 + 16 <= N) ? 16 : (N - sx * 16);
        __mmask16 lmask = (nval == 16) ? (__mmask16) 0xFFFFu : (__mmask16) ((1u << nval) - 1u);

        if (pa->mode == 0)
        {
            const float  a_inc  = (lv->has_i_inc && pa->alpha > 0.0f) ? pa->alpha : 0.0f;
            const __m512 vfc    = _mm512_set1_ps(pa->flux * (1.0f - a_inc));
            const __m512 vfi    = _mm512_set1_ps(pa->flux * a_inc);
            const __m512 vtwo   = _mm512_set1_ps(2.0f);
            const __m512 vfloor = _mm512_set1_ps(pa->floor_ph);
            const __m512 vron2  = _mm512_set1_ps(pa->ron2);
            for (int y = 0; y < N; y++)
            {
                int    off = base + y * 16;
                __m512 er  = _mm512_maskz_mov_ps(lmask, or_[y]);
                __m512 ei  = _mm512_maskz_mov_ps(lmask, oi_[y]);
                __m512 pg0 = _mm512_load_ps(lv->pg_col + off);
                __m512 i2  = _mm512_fmadd_ps(er, er, _mm512_mul_ps(ei, ei));
                __m512 ic  = _mm512_mul_ps(pg0, i2);
                __m512 ih  = _mm512_fmadd_ps(vfc, ic,
                                             _mm512_mul_ps(vfi, _mm512_load_ps(lv->i_inc_col + off)));
                __m512 p2  = _mm512_mul_ps(vtwo, _mm512_mul_ps(vfc, pg0));
                __m512 wr  = _mm512_mul_ps(p2, er);
                __m512 wi  = _mm512_mul_ps(p2, ei);
                __m512 iv  = _mm512_maskz_mov_ps(
                    lmask, pywfs_avx512_rcp_nr_ps(_mm512_add_ps(_mm512_max_ps(ih, vfloor), vron2)));
                __m512 wb = _mm512_mul_ps(iv, _mm512_sub_ps(ih, _mm512_load_ps(lv->Y_col + off)));
                _mm512_store_ps(lv->Ew_re + off, er);
                _mm512_store_ps(lv->Ew_im + off, ei);
                _mm512_store_ps(lv->I_coh + off, ic);
                _mm512_store_ps(lv->I_hat + off, ih);
                _mm512_store_ps(lv->wc_re + off, wr);
                _mm512_store_ps(lv->wc_im + off, wi);
                _mm512_store_ps(lv->inv_v + off, iv);
                ar[y] = _mm512_mul_ps(wb, wr);
                ai[y] = _mm512_mul_ps(wb, wi);
            }
        }
        else
        {
            for (int y = 0; y < N; y++)
            {
                int    off = base + y * 16;
                __m512 wr  = _mm512_load_ps(lv->wc_re + off);
                __m512 wi  = _mm512_load_ps(lv->wc_im + off);
                __m512 jp  = _mm512_fmadd_ps(wr, or_[y], _mm512_mul_ps(wi, oi_[y]));
                __m512 wb  = _mm512_mul_ps(_mm512_load_ps(lv->inv_v + off), jp);
                ar[y]      = _mm512_mul_ps(wb, wr);
                ai[y]      = _mm512_mul_ps(wb, wi);
            }
        }

        /* Immediately run Adjoint Pass 1 (col fwd) while ar/ai are live in ZMM registers */
        pywfs_fft1d_v16(&lv->plan, ar, ai, br, bi, 0, 0, &or_, &oi_);

        int xbase = sx * 16;
        for (int sy = 0; sy < S; sy++)
        {
            __m512 tr[16];
            __m512 ti[16];
            for (int ly = 0; ly < 16; ly++)
            {
                int y = sy * 16 + ly;
                if (y < N)
                {
                    tr[ly] = or_[y];
                    ti[ly] = oi_[y];
                }
                else
                {
                    tr[ly] = _mm512_setzero_ps();
                    ti[ly] = _mm512_setzero_ps();
                }
            }
            pywfs_transpose16x16_ps(tr);
            pywfs_transpose16x16_ps(ti);
            float *dr = &lv->tmp_row_re[(sy * N + xbase) * 16];
            float *di = &lv->tmp_row_im[(sy * N + xbase) * 16];
            for (int lx = 0; lx < nval; lx++)
            {
                _mm512_store_ps(dr + lx * 16, tr[lx]);
                _mm512_store_ps(di + lx * 16, ti[lx]);
            }
        }
    }
}

static inline void pywfs_level_run_fused5_2d_amp(
    pywfs_fft_pool_t  *pool,
    int                nth,
    pywfs_fft_level_t *lv,
    int                mode, /* 0=fwd+grad, 1=JtWJ */
    float              flux,
    float              alpha,
    float              ron2,
    float              floor_ph,
    const float       *src_phi_2d,
    const float       *src_chi_2d,
    float             *dst_phi_2d,
    float             *dst_chi_2d)
{
    pywfs_prop_arg_t pa;
    pa.lv       = lv;
    pa.mode     = mode;
    pa.use_2d   = 1;
    pa.flux     = flux;
    pa.alpha    = alpha;
    pa.ron2     = ron2;
    pa.floor_ph = floor_ph;
    pa.src_pup  = src_phi_2d;
    pa.src_chi  = src_chi_2d;
    pa.dst_pup  = dst_phi_2d;
    pa.dst_chi  = dst_chi_2d;
    pywfs_pool_run(pool, nth, pywfs_pass1_col_fwd, &pa);
    pywfs_pool_run(pool, nth, pywfs_pass2_row_mask_inv, &pa);
    pywfs_pool_run(pool, nth, pywfs_pass3_fused_col_inv_adj_fwd, &pa);
    pa.mode = 2;
    pywfs_pool_run(pool, nth, pywfs_pass2_row_mask_inv, &pa);
    pywfs_pool_run(pool, nth, pywfs_pass3_col_inv, &pa);
}

static inline void pywfs_level_run_fused5_2d(
    pywfs_fft_pool_t  *pool,
    int                nth,
    pywfs_fft_level_t *lv,
    int                mode, /* 0=fwd+grad, 1=JtWJ */
    float              flux,
    float              alpha,
    float              ron2,
    float              floor_ph,
    const float       *src_2d,
    float             *dst_2d)
{
    pywfs_level_run_fused5_2d_amp(pool, nth, lv, mode, flux, alpha, ron2, floor_ph, src_2d, NULL,
                                  dst_2d, NULL);
}

#endif /* __AVX512F__ */

/* Portable single-precision FFTW3F optical propagator (arbitrary even N or non-AVX-512 CPUs).
 * Operates on the identical col-strip SoA state arrays as the AVX-512 kernel for exact parity. */
static void pywfs_level_run_prop_fftw(
    pywfs_fft_level_t *lv,
    int                mode,
    float              flux,
    float              alpha,
    float              ron2,
    float              floor_ph,
    const float       *src_pup,
    const float       *src_chi,
    float             *dst_pup,
    float             *dst_chi)
{
    const int      N   = lv->N;
    const size_t   n2  = (size_t) N * (size_t) N;
    fftwf_complex *buf = lv->fftw_buf;

    if (mode == 0 || mode == 1)
    {
        memset(buf, 0, n2 * sizeof(fftwf_complex));
        for (int p = 0; p < lv->n_pup; p++)
        {
            int    yx  = lv->pup_yx[p];
            int    gy  = lv->pad + (yx / lv->n_wf);
            int    gx  = lv->pad + (yx % lv->n_wf);
            size_t idx = (size_t) gy * (size_t) N + (size_t) gx;
            if (mode == 0)
            {
                buf[idx][0] = lv->Ep_re[p];
                buf[idx][1] = lv->Ep_im[p];
            }
            else
            {
                float pp    = src_pup[p];
                float pc    = (src_chi != NULL) ? src_chi[p] : 0.0f;
                buf[idx][0] = lv->Ep_re[p] * pc - lv->Ep_im[p] * pp;
                buf[idx][1] = lv->Ep_im[p] * pc + lv->Ep_re[p] * pp;
            }
        }
    }
    else
    {
        for (int y = 0; y < N; y++)
        {
            for (int x = 0; x < N; x++)
            {
                int    off  = ((x >> 4) * N + y) * 16 + (x & 15);
                size_t idx  = (size_t) y * (size_t) N + (size_t) x;
                float  v    = lv->wbuf[off];
                buf[idx][0] = v * lv->wc_re[off];
                buf[idx][1] = v * lv->wc_im[off];
            }
        }
    }

    fftwf_execute(lv->plan_fwd);

    if (mode != 2)
    {
        for (size_t i = 0; i < n2; i++)
        {
            float ar  = buf[i][0];
            float ai  = buf[i][1];
            float mr  = lv->M_2d_re[i];
            float mi  = lv->M_2d_im[i];
            buf[i][0] = ar * mr - ai * mi;
            buf[i][1] = ar * mi + ai * mr;
        }
    }
    else
    {
        for (size_t i = 0; i < n2; i++)
        {
            float ar  = buf[i][0];
            float ai  = buf[i][1];
            float mr  = lv->M_2d_re[i];
            float mi  = -lv->M_2d_im[i];
            buf[i][0] = ar * mr - ai * mi;
            buf[i][1] = ar * mi + ai * mr;
        }
    }

    fftwf_execute(lv->plan_inv);

    if (mode == 0)
    {
        const float a_inc = (lv->has_i_inc && alpha > 0.0f) ? alpha : 0.0f;
        const float fc    = flux * (1.0f - a_inc);
        const float fi    = flux * a_inc;
        for (int y = 0; y < N; y++)
        {
            for (int x = 0; x < N; x++)
            {
                int    off     = ((x >> 4) * N + y) * 16 + (x & 15);
                size_t idx     = (size_t) y * (size_t) N + (size_t) x;
                float  er      = buf[idx][0];
                float  ei      = buf[idx][1];
                float  pg0     = lv->pg_col[off];
                float  ic      = pg0 * (er * er + ei * ei);
                float  ih      = fc * ic + fi * lv->i_inc_col[off];
                float  p2      = 2.0f * fc * pg0;
                float  iv      = 1.0f / (((ih > floor_ph) ? ih : floor_ph) + ron2);
                float  res     = ih - lv->Y_col[off];
                lv->Ew_re[off] = er;
                lv->Ew_im[off] = ei;
                lv->I_coh[off] = ic;
                lv->I_hat[off] = ih;
                lv->wc_re[off] = p2 * er;
                lv->wc_im[off] = p2 * ei;
                lv->inv_v[off] = iv;
                lv->wbuf[off]  = iv * res;
            }
        }
    }
    else if (mode == 1)
    {
        for (int y = 0; y < N; y++)
        {
            for (int x = 0; x < N; x++)
            {
                int    off    = ((x >> 4) * N + y) * 16 + (x & 15);
                size_t idx    = (size_t) y * (size_t) N + (size_t) x;
                float  jp     = lv->wc_re[off] * buf[idx][0] + lv->wc_im[off] * buf[idx][1];
                lv->wbuf[off] = lv->inv_v[off] * jp;
            }
        }
    }
    else
    {
        for (int p = 0; p < lv->n_pup; p++)
        {
            int    yx  = lv->pup_yx[p];
            int    gy  = lv->pad + (yx / lv->n_wf);
            int    gx  = lv->pad + (yx % lv->n_wf);
            size_t idx = (size_t) gy * (size_t) N + (size_t) gx;
            float  wr  = buf[idx][0];
            float  wi  = buf[idx][1];
            dst_pup[p] = lv->Ep_re[p] * wi - lv->Ep_im[p] * wr;
            if (dst_chi != NULL)
            {
                dst_chi[p] = lv->Ep_re[p] * wr + lv->Ep_im[p] * wi;
            }
        }
    }
}

static inline void pywfs_level_run_prop_amp(
    pywfs_fft_pool_t  *pool,
    int                nth,
    pywfs_fft_level_t *lv,
    int                mode,
    int                use_2d,
    float              flux,
    float              alpha,
    float              ron2,
    float              floor_ph,
    const float       *src_pup,
    const float       *src_chi,
    float             *dst_pup,
    float             *dst_chi)
{
#if defined(__AVX512F__)
    if (!lv->use_fftw)
    {
        pywfs_prop_arg_t pa;
        pa.lv       = lv;
        pa.mode     = mode;
        pa.use_2d   = use_2d;
        pa.flux     = flux;
        pa.alpha    = alpha;
        pa.ron2     = ron2;
        pa.floor_ph = floor_ph;
        pa.src_pup  = src_pup;
        pa.src_chi  = src_chi;
        pa.dst_pup  = dst_pup;
        pa.dst_chi  = dst_chi;
        pywfs_pool_run(pool, nth, pywfs_pass1_col_fwd, &pa);
        pywfs_pool_run(pool, nth, pywfs_pass2_row_mask_inv, &pa);
        pywfs_pool_run(pool, nth, pywfs_pass3_col_inv, &pa);
        return;
    }
#else
    (void) pool;
    (void) nth;
    (void) use_2d;
#endif
    pywfs_level_run_prop_fftw(lv, mode, flux, alpha, ron2, floor_ph, src_pup, src_chi, dst_pup,
                              dst_chi);
}

static inline void pywfs_level_run_prop_ex(
    pywfs_fft_pool_t  *pool,
    int                nth,
    pywfs_fft_level_t *lv,
    int                mode,
    int                use_2d,
    float              flux,
    float              alpha,
    float              ron2,
    float              floor_ph,
    const float       *src_pup,
    float             *dst_pup)
{
    pywfs_level_run_prop_amp(pool, nth, lv, mode, use_2d, flux, alpha, ron2, floor_ph, src_pup,
                             NULL, dst_pup, NULL);
}

static inline void pywfs_level_run_prop(
    pywfs_fft_pool_t  *pool,
    int                nth,
    pywfs_fft_level_t *lv,
    int                mode,
    float              flux,
    float              alpha,
    float              ron2,
    float              floor_ph,
    const float       *src_pup,
    float             *dst_pup)
{
    pywfs_level_run_prop_ex(pool, nth, lv, mode, 0, flux, alpha, ron2, floor_ph, src_pup, dst_pup);
}

/* Closed-form 1D WLS estimate of incoherent super-Nyquist halo fraction alpha in [0, alpha_max]. */
static float pywfs_level_est_alpha(const pywfs_fft_level_t *lv, float flux, float alpha_max)
{
    if (!lv->has_i_inc)
    {
        return 0.0f;
    }
    const int N   = lv->N;
    const int S   = lv->n_strips;
    double    num = 0.0;
    double    den = 0.0;
#if defined(__AVX512F__)
    const __m512 vflux = _mm512_set1_ps(flux);
    for (int sx = 0; sx < S; sx++)
    {
        int       nval  = (sx * 16 + 16 <= N) ? 16 : (N - sx * 16);
        __mmask16 lmask = (nval == 16) ? (__mmask16) 0xFFFFu : (__mmask16) ((1u << nval) - 1u);
        __m512    vnum  = _mm512_setzero_ps();
        __m512    vden  = _mm512_setzero_ps();
        const int base  = sx * N * 16;
        for (int y = 0; y < N; y++)
        {
            int    off = base + y * 16;
            __m512 ic  = _mm512_load_ps(lv->I_coh + off);
            __m512 ii  = _mm512_load_ps(lv->i_inc_col + off);
            __m512 iv  = _mm512_load_ps(lv->inv_v + off);
            __m512 yv  = _mm512_load_ps(lv->Y_col + off);
            __m512 d   = _mm512_mul_ps(vflux, _mm512_sub_ps(ii, ic));
            __m512 r   = _mm512_fnmadd_ps(vflux, ic, yv);
            __m512 wd  = _mm512_mul_ps(iv, d);
            vnum       = _mm512_mask_add_ps(vnum, lmask, vnum, _mm512_mul_ps(wd, r));
            vden       = _mm512_mask_add_ps(vden, lmask, vden, _mm512_mul_ps(wd, d));
        }
        num += (double) _mm512_reduce_add_ps(vnum);
        den += (double) _mm512_reduce_add_ps(vden);
    }
#else
    for (int sx = 0; sx < S; sx++)
    {
        int       nval = (sx * 16 + 16 <= N) ? 16 : (N - sx * 16);
        const int base = sx * N * 16;
        for (int y = 0; y < N; y++)
        {
            int off = base + y * 16;
            for (int l = 0; l < nval; l++)
            {
                float ic = lv->I_coh[off + l];
                float ii = lv->i_inc_col[off + l];
                float iv = lv->inv_v[off + l];
                float yv = lv->Y_col[off + l];
                float d  = flux * (ii - ic);
                float r  = yv - flux * ic;
                float wd = iv * d;
                num += (double) (wd * r);
                den += (double) (wd * d);
            }
        }
    }
#endif
    float a = (den > 1e-12) ? (float) (num / den) : 0.0f;
    if (!isfinite(a) || a < 0.0f) a = 0.0f;
    if (a > alpha_max) a = alpha_max;
    return a;
}

static void pywfs_level_update_alpha(
    pywfs_fft_level_t *lv,
    float              flux,
    float              ron2,
    float              floor_ph,
    float              alpha_max,
    float             *alpha_io)
{
    if (!lv->has_i_inc)
    {
        *alpha_io = 0.0f;
        return;
    }
    const int N = lv->N;
    const int S = lv->n_strips;
    float     a = pywfs_level_est_alpha(lv, flux, alpha_max);
    *alpha_io   = a;

#if defined(__AVX512F__)
    const __m512 vfc    = _mm512_set1_ps(flux * (1.0f - a));
    const __m512 vfi    = _mm512_set1_ps(flux * a);
    const __m512 vtwo   = _mm512_set1_ps(2.0f);
    const __m512 vfloor = _mm512_set1_ps(floor_ph);
    const __m512 vron2  = _mm512_set1_ps(ron2);
    for (int sx = 0; sx < S; sx++)
    {
        int       nval  = (sx * 16 + 16 <= N) ? 16 : (N - sx * 16);
        __mmask16 lmask = (nval == 16) ? (__mmask16) 0xFFFFu : (__mmask16) ((1u << nval) - 1u);
        const int base  = sx * N * 16;
        for (int y = 0; y < N; y++)
        {
            int    off = base + y * 16;
            __m512 ic  = _mm512_load_ps(lv->I_coh + off);
            __m512 ii  = _mm512_load_ps(lv->i_inc_col + off);
            __m512 pg0 = _mm512_load_ps(lv->pg_col + off);
            __m512 ih  = _mm512_fmadd_ps(vfc, ic, _mm512_mul_ps(vfi, ii));
            __m512 p2  = _mm512_mul_ps(vtwo, _mm512_mul_ps(vfc, pg0));
            __m512 iv  = _mm512_maskz_mov_ps(
                lmask, pywfs_avx512_rcp_nr_ps(_mm512_add_ps(_mm512_max_ps(ih, vfloor), vron2)));
            __m512 res = _mm512_sub_ps(ih, _mm512_load_ps(lv->Y_col + off));
            _mm512_store_ps(lv->I_hat + off, ih);
            _mm512_store_ps(lv->wc_re + off, _mm512_mul_ps(p2, _mm512_load_ps(lv->Ew_re + off)));
            _mm512_store_ps(lv->wc_im + off, _mm512_mul_ps(p2, _mm512_load_ps(lv->Ew_im + off)));
            _mm512_store_ps(lv->inv_v + off, iv);
            _mm512_store_ps(lv->wbuf + off, _mm512_mul_ps(iv, res));
        }
    }
#else
    const float fc = flux * (1.0f - a);
    const float fi = flux * a;
    for (int sx = 0; sx < S; sx++)
    {
        int       nval = (sx * 16 + 16 <= N) ? 16 : (N - sx * 16);
        const int base = sx * N * 16;
        for (int y = 0; y < N; y++)
        {
            int off = base + y * 16;
            for (int l = 0; l < nval; l++)
            {
                float ic           = lv->I_coh[off + l];
                float ii           = lv->i_inc_col[off + l];
                float pg0          = lv->pg_col[off + l];
                float ih           = fc * ic + fi * ii;
                float p2           = 2.0f * fc * pg0;
                float iv           = 1.0f / (((ih > floor_ph) ? ih : floor_ph) + ron2);
                float res          = ih - lv->Y_col[off + l];
                lv->I_hat[off + l] = ih;
                lv->wc_re[off + l] = p2 * lv->Ew_re[off + l];
                lv->wc_im[off + l] = p2 * lv->Ew_im[off + l];
                lv->inv_v[off + l] = iv;
                lv->wbuf[off + l]  = iv * res;
            }
        }
    }
#endif
}

static void pywfs_level_build_ep(pywfs_fft_level_t *lv)
{
#if defined(__AVX512F__)
    int n_pad = lv->n_pup_pad;
    if (!lv->ep_use_chi)
    {
        for (int i = 0; i < n_pad; i += 16)
        {
            __m512 ph = _mm512_load_ps(lv->phi + i);
            __m512 am = _mm512_load_ps(lv->pup_amp + i);
            __m512 sn;
            __m512 cs;
            pywfs_avx512_sincos_ps(ph, &sn, &cs);
            _mm512_store_ps(lv->Ep_re + i, _mm512_mul_ps(am, cs));
            _mm512_store_ps(lv->Ep_im + i, _mm512_mul_ps(am, sn));
        }
    }
    else
    {
        for (int i = 0; i < n_pad; i += 16)
        {
            __m512 ph = _mm512_load_ps(lv->phi + i);
            __m512 am = _mm512_mul_ps(_mm512_load_ps(lv->pup_amp + i),
                                      pywfs_avx512_exp_ps(_mm512_load_ps(lv->chi + i)));
            __m512 sn;
            __m512 cs;
            pywfs_avx512_sincos_ps(ph, &sn, &cs);
            _mm512_store_ps(lv->Ep_re + i, _mm512_mul_ps(am, cs));
            _mm512_store_ps(lv->Ep_im + i, _mm512_mul_ps(am, sn));
        }
    }
#else
    if (!lv->ep_use_chi)
    {
        for (int i = 0; i < lv->n_pup; i++)
        {
            float ph     = lv->phi[i];
            float am     = lv->pup_amp[i];
            lv->Ep_re[i] = am * cosf(ph);
            lv->Ep_im[i] = am * sinf(ph);
        }
    }
    else
    {
        for (int i = 0; i < lv->n_pup; i++)
        {
            float ph     = lv->phi[i];
            float am     = lv->pup_amp[i] * expf(lv->chi[i]);
            lv->Ep_re[i] = am * cosf(ph);
            lv->Ep_im[i] = am * sinf(ph);
        }
    }
#endif
}

/* Fill an n_wf x n_wf float32 beam amplitude map A(y,x) = A0(y,x) * exp(chi(y,x)) */
static inline void pywfs_level_fill_amp_2d(const pywfs_fft_level_t *lv, float *amp_out_2d)
{
    memset(amp_out_2d, 0, (size_t) lv->n_wf * (size_t) lv->n_wf * sizeof(float));
    if (!lv->ep_use_chi)
    {
        for (int p = 0; p < lv->n_pup; p++)
        {
            amp_out_2d[lv->pup_yx[p]] = lv->pup_amp[p];
        }
    }
    else
    {
#if defined(__AVX512F__)
        const int n_pup = lv->n_pup;
        int       p     = 0;
        for (; p + 16 <= n_pup; p += 16)
        {
            __m512 am = _mm512_mul_ps(_mm512_load_ps(lv->pup_amp + p),
                                      pywfs_avx512_exp_ps(_mm512_load_ps(lv->chi + p)));
            float  tmp[16];
            _mm512_storeu_ps(tmp, am);
            for (int l = 0; l < 16; l++)
            {
                amp_out_2d[lv->pup_yx[p + l]] = tmp[l];
            }
        }
        for (; p < n_pup; p++)
        {
            amp_out_2d[lv->pup_yx[p]] = lv->pup_amp[p] * expf(lv->chi[p]);
        }
#else
        for (int p = 0; p < lv->n_pup; p++)
        {
            amp_out_2d[lv->pup_yx[p]] = lv->pup_amp[p] * expf(lv->chi[p]);
        }
#endif
    }
}

/* Parallel strip-pack of Y into col-strip SoA (cuts pack_y 4-5x!) */
typedef struct
{
    pywfs_fft_level_t *lv;
    pywfs_fft_pool_t  *pool;
    const float       *Y_2d;
    int                N_src;
    int                bin2;
} pywfs_packy_arg_t;

static void pywfs_packy_task(int tid, int nth, void *varg)
{
    pywfs_packy_arg_t *pa   = (pywfs_packy_arg_t *) varg;
    pywfs_fft_level_t *lv   = pa->lv;
    const int          N    = lv->N;
    const int          S    = lv->n_strips;
    const int          s0   = (tid * S) / nth;
    const int          s1   = ((tid + 1) * S) / nth;
    double             fsum = 0.0;

    if (!pa->bin2)
    {
        for (int sx = s0; sx < s1; sx++)
        {
            const int x0   = sx * 16;
            const int nval = (x0 + 16 <= N) ? 16 : (N - x0);
#if defined(__AVX512F__)
            __mmask16 lmask = (nval == 16) ? (__mmask16) 0xFFFFu : (__mmask16) ((1u << nval) - 1u);
            __m512    vacc  = _mm512_setzero_ps();
            for (int y = 0; y < N; y++)
            {
                __m512    v  = _mm512_maskz_loadu_ps(lmask, pa->Y_2d + y * N + x0);
                /* Replace NaN/Inf with 0: (v - v) is NaN iff v is NaN or +/-Inf */
                __m512    vz = _mm512_sub_ps(v, v);
                __mmask16 ok = _mm512_cmp_ps_mask(vz, vz, _CMP_EQ_OQ) & lmask;
                v            = _mm512_maskz_mov_ps(ok, v);
                _mm512_store_ps(&lv->Y_col[(sx * N + y) * 16], v);
                vacc = _mm512_add_ps(vacc, v);
            }
            fsum += (double) _mm512_reduce_add_ps(vacc);
#else
            for (int y = 0; y < N; y++)
            {
                float *dy = &lv->Y_col[(sx * N + y) * 16];
                for (int lx = 0; lx < 16; lx++)
                {
                    if (lx < nval)
                    {
                        float v = pa->Y_2d[y * N + x0 + lx];
                        if (!isfinite(v)) v = 0.0f;
                        dy[lx] = v;
                        fsum += (double) v;
                    }
                    else
                    {
                        dy[lx] = 0.0f;
                    }
                }
            }
#endif
        }
    }
    else
    {
        const int Nf = pa->N_src;
        for (int sx = s0; sx < s1; sx++)
        {
            for (int y = 0; y < N; y++)
            {
                float       *dy   = &lv->Y_col[(sx * N + y) * 16];
                const float *row0 = &pa->Y_2d[(2 * y + 0) * Nf];
                const float *row1 = &pa->Y_2d[(2 * y + 1) * Nf];
                for (int lx = 0; lx < 16; lx++)
                {
                    int x = sx * 16 + lx;
                    if (x < N)
                    {
                        float v = row0[2 * x] + row0[2 * x + 1] + row1[2 * x] + row1[2 * x + 1];
                        if (!isfinite(v)) v = 0.0f;
                        dy[lx] = v;
                        fsum += (double) v;
                    }
                    else
                    {
                        dy[lx] = 0.0f;
                    }
                }
            }
        }
    }
    pa->pool->reduce_buf[tid][0] = fsum;
}

static void pywfs_level_pack_y_mt(
    pywfs_fft_pool_t  *pool,
    int                nth,
    pywfs_fft_level_t *lv,
    const float       *Y_2d,
    float             *flux_out)
{
    int u_nth = (nth > lv->n_strips) ? lv->n_strips : nth;
    if (u_nth < 1) u_nth = 1;
    pywfs_packy_arg_t pa = { lv, pool, Y_2d, lv->N, 0 };
    pywfs_pool_run(pool, u_nth, pywfs_packy_task, &pa);
    double fsum = 0.0;
    for (int t = 0; t < u_nth; t++)
    {
        fsum += pool->reduce_buf[t][0];
    }
    *flux_out = (fsum > 10.0) ? (float) fsum : 10.0f;
}

static void pywfs_level_pack_y_bin2_mt(
    pywfs_fft_pool_t  *pool,
    int                nth,
    pywfs_fft_level_t *lv_c,
    const float       *Y_fine_2d,
    int                N_fine,
    float             *flux_out)
{
    int u_nth = (nth > lv_c->n_strips) ? lv_c->n_strips : nth;
    if (u_nth < 1) u_nth = 1;
    pywfs_packy_arg_t pa = { lv_c, pool, Y_fine_2d, N_fine, 1 };
    pywfs_pool_run(pool, u_nth, pywfs_packy_task, &pa);
    double fsum = 0.0;
    for (int t = 0; t < u_nth; t++)
    {
        fsum += pool->reduce_buf[t][0];
    }
    *flux_out = (fsum > 10.0) ? (float) fsum : 10.0f;
}

static inline void pywfs_level_pack_y(pywfs_fft_level_t *lv, const float *Y_2d, float *flux_out)
{
    const int N    = lv->N;
    const int S    = lv->n_strips;
    double    fsum = 0.0;
    for (int sx = 0; sx < S; sx++)
    {
        for (int y = 0; y < N; y++)
        {
            float *dy = &lv->Y_col[(sx * N + y) * 16];
            for (int lx = 0; lx < 16; lx++)
            {
                int x = sx * 16 + lx;
                if (x < N)
                {
                    float v = Y_2d[y * N + x];
                    if (!isfinite(v)) v = 0.0f;
                    dy[lx] = v;
                    fsum += (double) v;
                }
                else
                {
                    dy[lx] = 0.0f;
                }
            }
        }
    }
    *flux_out = (fsum > 10.0) ? (float) fsum : 10.0f;
}

/* 4x4-binned active-pixel reduced chi2 (~1.5 us with AVX-512) */
static float pywfs_level_compute_chi2(const pywfs_fft_level_t *lv, float ron2, float floor_ph)
{
    const int   N      = lv->N;
    const int   nb     = N / 4;
    const float ii_thr = 0.25f / (float) (nb * nb > 0 ? nb * nb : 1);
    double      acc    = 0.0;
    int         n_act  = 0;

#if defined(__AVX512F__)
    const int    S      = lv->n_strips;
    const __m512 vfloor = _mm512_set1_ps(floor_ph);
    const __m512 vron2  = _mm512_set1_ps(ron2);
    for (int sx = 0; sx < S; sx++)
    {
        int x0    = sx * 16;
        int nblk  = (x0 + 16 <= nb * 4) ? 4 : ((nb * 4 - x0) / 4);
        if (nblk <= 0)
        {
            break;
        }
        int          sb      = sx * N * 16;
        const float *ii_base = lv->has_i_inc ? lv->i_inc_col : lv->I_coh;
        for (int by = 0; by < nb; by++)
        {
            int    y0  = by * 4;
            __m512 sy  = _mm512_setzero_ps();
            __m512 sih = _mm512_setzero_ps();
            __m512 sii = _mm512_setzero_ps();
            __m512 sv  = _mm512_setzero_ps();
            for (int dy = 0; dy < 4; dy++)
            {
                int    off = sb + (y0 + dy) * 16;
                __m512 ih  = _mm512_load_ps(lv->I_hat + off);
                sy         = _mm512_add_ps(sy, _mm512_load_ps(lv->Y_col + off));
                sih        = _mm512_add_ps(sih, ih);
                sii        = _mm512_add_ps(sii, _mm512_load_ps(ii_base + off));
                sv         = _mm512_add_ps(sv, _mm512_add_ps(_mm512_max_ps(ih, vfloor), vron2));
            }
            /* Reduce each 4-lane group [0..3], [4..7], [8..11], [12..15] horizontally */
            sy  = _mm512_add_ps(sy, _mm512_permute_ps(sy, 0xB1));
            sy  = _mm512_add_ps(sy, _mm512_permute_ps(sy, 0x4E));
            sih = _mm512_add_ps(sih, _mm512_permute_ps(sih, 0xB1));
            sih = _mm512_add_ps(sih, _mm512_permute_ps(sih, 0x4E));
            sii = _mm512_add_ps(sii, _mm512_permute_ps(sii, 0xB1));
            sii = _mm512_add_ps(sii, _mm512_permute_ps(sii, 0x4E));
            sv  = _mm512_add_ps(sv, _mm512_permute_ps(sv, 0xB1));
            sv  = _mm512_add_ps(sv, _mm512_permute_ps(sv, 0x4E));

            float ty[16], tih[16], tii[16], tv[16];
            _mm512_storeu_ps(ty, sy);
            _mm512_storeu_ps(tih, sih);
            _mm512_storeu_ps(tii, sii);
            _mm512_storeu_ps(tv, sv);
            for (int b = 0; b < nblk; b++)
            {
                int   l    = b * 4;
                float ih_b = tih[l];
                if (tii[l] > ii_thr || ih_b > 1.0f)
                {
                    float d   = ih_b - ty[l];
                    float v_b = tv[l];
                    acc += (double) (d * d) / (double) (v_b > 1e-6f ? v_b : 1e-6f);
                    n_act++;
                }
            }
        }
    }
#else
    for (int bx = 0; bx < nb; bx++)
    {
        int x0 = bx * 4;
        int sx = x0 / 16;
        int lx = x0 & 15;
        int sb = sx * N * 16;
        for (int by = 0; by < nb; by++)
        {
            int   y0   = by * 4;
            float y_b  = 0.0f;
            float ih_b = 0.0f;
            float ii_b = 0.0f;
            float v_b  = 0.0f;
            for (int dy = 0; dy < 4; dy++)
            {
                int          off = sb + (y0 + dy) * 16 + lx;
                const float *py  = lv->Y_col + off;
                const float *pih = lv->I_hat + off;
                const float *pii = lv->has_i_inc ? (lv->i_inc_col + off) : (lv->I_coh + off);
                for (int dx = 0; dx < 4; dx++)
                {
                    float ih = pih[dx];
                    y_b += py[dx];
                    ih_b += ih;
                    ii_b += pii[dx];
                    v_b += ((ih > floor_ph) ? ih : floor_ph) + ron2;
                }
            }
            if (ii_b > ii_thr || ih_b > 1.0f)
            {
                float d = ih_b - y_b;
                acc += (double) (d * d) / (double) (v_b > 1e-6f ? v_b : 1e-6f);
                n_act++;
            }
        }
    }
#endif
    return (n_act > 0) ? (float) (acc / (double) n_act) : 1.0f;
}

/* Exact coordinate descent on same-island Dirichlet roughness E(phi) = sum_{(p,q)} (phi_p - phi_q)^2
 * over integer 2*pi shifts using ALL same-island neighbors (never BFS parents only).
 * Every accepted flip strictly lowers E(phi), making single-pixel +-2*pi avalanches impossible
 * while pulling local wrap outliers back to the smooth sheet and preserving smooth >pi ramps. */
static void pywfs_level_unwrap_compact(const pywfs_fft_level_t *lv, float *phi)
{
    if (!lv->do_unwrap || lv->unwrap_ord == NULL || lv->n_pup <= 1)
    {
        return;
    }
    const int      n_pup = lv->n_pup;
    const int32_t *ord   = lv->unwrap_ord;
    const uint8_t *ncnt  = lv->unwrap_ncnt;
    const int32_t *nidx  = lv->unwrap_nidx;
    int            n_unw = 0;
    for (int pass = 0; pass < 4; pass++)
    {
        int n_flips = 0;
        for (int k = 0; k < n_pup; k++)
        {
            int nc = (int) ncnt[k];
            if (nc <= 0)
            {
                continue;
            }
            int            p   = ord[k];
            const int32_t *nb  = nidx + (size_t) k * PYWFS_FFT_MAX_NBR;
            float          ref = 0.0f;
            for (int j = 0; j < nc; j++)
            {
                ref += phi[nb[j]];
            }
            ref /= (float) nc;
            float d = phi[p] - ref;
            if (d > 3.14159265f || d < -3.14159265f)
            {
                float v = phi[p] - 6.283185307f * roundf(d * 0.159154943f);
                if (v > 12.0f) v = 12.0f;
                if (v < -12.0f) v = -12.0f;
                phi[p] = v;
                n_flips++;
                n_unw++;
            }
        }
        if (n_flips == 0)
        {
            break;
        }
    }
    if (n_unw > 0)
    {
        double msum = 0.0;
        for (int p = 0; p < n_pup; p++)
        {
            msum += (double) phi[p];
        }
        float mp = (float) (msum / (double) n_pup);
        for (int p = 0; p < n_pup; p++)
        {
            phi[p] -= mp;
        }
    }
}

#if defined(__AVX512F__)
static void pywfs_level_unwrap_2d(const pywfs_fft_level_t *lv, float *phi_2d)
{
    if (!lv->do_unwrap || lv->unwrap_2d_i == NULL || lv->n_pup <= 1)
    {
        return;
    }
    const int      n_pup = lv->n_pup;
    const int32_t *ord2d = lv->unwrap_2d_i;
    const uint8_t *ncnt  = lv->unwrap_ncnt;
    const int32_t *n2d   = lv->unwrap_n2d;
    int            n_unw = 0;
    for (int pass = 0; pass < 4; pass++)
    {
        int n_flips = 0;
        for (int k = 0; k < n_pup; k++)
        {
            int nc = (int) ncnt[k];
            if (nc <= 0)
            {
                continue;
            }
            int            i2d = ord2d[k];
            const int32_t *nb  = n2d + (size_t) k * PYWFS_FFT_MAX_NBR;
            float          ref = 0.0f;
            for (int j = 0; j < nc; j++)
            {
                ref += phi_2d[nb[j]];
            }
            ref /= (float) nc;
            float d = phi_2d[i2d] - ref;
            if (d > 3.14159265f || d < -3.14159265f)
            {
                float v = phi_2d[i2d] - 6.283185307f * roundf(d * 0.159154943f);
                if (v > 12.0f) v = 12.0f;
                if (v < -12.0f) v = -12.0f;
                phi_2d[i2d] = v;
                n_flips++;
                n_unw++;
            }
        }
        if (n_flips == 0)
        {
            break;
        }
    }
    if (n_unw > 0)
    {
        double msum = 0.0;
        for (int p = 0; p < n_pup; p++)
        {
            msum += (double) phi_2d[lv->pup_2d_i[p]];
        }
        float mp = (float) (msum / (double) n_pup);
        for (int p = 0; p < n_pup; p++)
        {
            phi_2d[lv->pup_2d_i[p]] -= mp;
        }
    }
}
#endif /* __AVX512F__ */

static inline void pywfs_level_add_reg(
    const pywfs_fft_level_t *lv,
    const float *__restrict x,
    float *__restrict y,
    float lam_lap,
    float lam_l2)
{
    const int      n_pup = lv->n_pup;
    const uint8_t *nc    = lv->nbr_cnt;
    const int32_t *ni    = lv->nbr_idx;
    for (int p = 0; p < n_pup; p++)
    {
        float          xp  = x[p];
        int            cnt = nc[p];
        float          acc = 0.0f;
        const int32_t *nb  = ni + p * PYWFS_FFT_MAX_NBR;
        for (int k = 0; k < cnt; k++)
        {
            acc += xp - x[nb[k]];
        }
        y[p] += lam_lap * acc + lam_l2 * xp;
    }
}

#if defined(__AVX512F__)
/* Parallel AVX-512 2D-padded Ep builder (supports optional exp(chi) beam amplitude) */
static void pywfs_build_ep_2d_task(int tid, int nth, void *varg)
{
    pywfs_fft_level_t *lv      = (pywfs_fft_level_t *) varg;
    const int          nc      = lv->n_chunks;
    const int          c0      = (tid * nc) / nth;
    const int          c1      = ((tid + 1) * nc) / nth;
    const int          use_chi = lv->ep_use_chi;
    for (int ch = c0; ch < c1; ch++)
    {
        __mmask16 ma  = (__mmask16) lv->m_act[ch];
        int       off = ch * 16;
        if (!ma)
        {
            _mm512_store_ps(lv->Ep_re_2d + off, _mm512_setzero_ps());
            _mm512_store_ps(lv->Ep_im_2d + off, _mm512_setzero_ps());
            continue;
        }
        __m512 ph = _mm512_load_ps(lv->phi_2d + off);
        __m512 am = _mm512_load_ps(lv->amp_2d + off);
        if (use_chi)
        {
            am = _mm512_mul_ps(am, pywfs_avx512_exp_ps(_mm512_load_ps(lv->chi_2d + off)));
        }
        __m512 sn, cs;
        pywfs_avx512_sincos_ps(ph, &sn, &cs);
        _mm512_store_ps(lv->Ep_re_2d + off, _mm512_maskz_mov_ps(ma, _mm512_mul_ps(am, cs)));
        _mm512_store_ps(lv->Ep_im_2d + off, _mm512_maskz_mov_ps(ma, _mm512_mul_ps(am, sn)));
    }
}

/* Parallel AVX-512 masked 4-neighbor same-island Laplacian + fused dot(x, y) */
typedef struct
{
    pywfs_fft_level_t *lv;
    pywfs_fft_pool_t  *pool;
    const float       *x;
    float             *y;
    float              lam_lap;
    float              lam_l2;
} pywfs_reg2d_arg_t;

typedef struct
{
    pywfs_fft_level_t *lv;
    pywfs_fft_pool_t  *pool;
    const float       *xp;
    float             *yp;
    const float       *xc;
    float             *yc;
    float              lam_lap_p;
    float              lam_l2_p;
    float              lam_lap_c;
    float              lam_l2_c;
} pywfs_reg2d_joint_arg_t;

static void pywfs_reg2d_and_dot_task(int tid, int nth, void *varg)
{
    pywfs_reg2d_arg_t *ra   = (pywfs_reg2d_arg_t *) varg;
    pywfs_fft_level_t *lv   = ra->lv;
    const int          nc   = lv->n_chunks;
    const int          ws   = lv->wf_stride;
    const int          c0   = (tid * nc) / nth;
    const int          c1   = ((tid + 1) * nc) / nth;
    const __m512       vl   = _mm512_set1_ps(ra->lam_lap);
    const __m512       v2   = _mm512_set1_ps(ra->lam_l2);
    __m512             vdot = _mm512_setzero_ps();

    for (int ch = c0; ch < c1; ch++)
    {
        __mmask16 ma = (__mmask16) lv->m_act[ch];
        if (!ma)
        {
            continue;
        }
        int    off = ch * 16;
        __m512 xc  = _mm512_load_ps(ra->x + off);
        __m512 acc = _mm512_mul_ps(_mm512_load_ps(lv->deg_2d + off), xc);
        acc = _mm512_mask_sub_ps(acc, (__mmask16) lv->m_L[ch], acc, _mm512_loadu_ps(ra->x + off - 1));
        acc = _mm512_mask_sub_ps(acc, (__mmask16) lv->m_R[ch], acc, _mm512_loadu_ps(ra->x + off + 1));
        acc = _mm512_mask_sub_ps(acc, (__mmask16) lv->m_U[ch], acc, _mm512_load_ps(ra->x + off - ws));
        acc = _mm512_mask_sub_ps(acc, (__mmask16) lv->m_D[ch], acc, _mm512_load_ps(ra->x + off + ws));
        __m512 yv = _mm512_load_ps(ra->y + off);
        yv        = _mm512_fmadd_ps(vl, acc, _mm512_fmadd_ps(v2, xc, yv));
        yv        = _mm512_maskz_mov_ps(ma, yv);
        _mm512_store_ps(ra->y + off, yv);
        vdot = _mm512_fmadd_ps(xc, yv, vdot);
    }
    ra->pool->reduce_buf[tid][0] = (double) _mm512_reduce_add_ps(vdot);
}

/* Single-barrier joint phase + log-amplitude Laplacian + fused total dot(xp,yp)+dot(xc,yc) */
static void pywfs_reg2d_joint_and_dot_task(int tid, int nth, void *varg)
{
    pywfs_reg2d_joint_arg_t *ra   = (pywfs_reg2d_joint_arg_t *) varg;
    pywfs_fft_level_t       *lv   = ra->lv;
    const int                nc   = lv->n_chunks;
    const int                ws   = lv->wf_stride;
    const int                c0   = (tid * nc) / nth;
    const int                c1   = ((tid + 1) * nc) / nth;
    const __m512             vlp  = _mm512_set1_ps(ra->lam_lap_p);
    const __m512             v2p  = _mm512_set1_ps(ra->lam_l2_p);
    const __m512             vlc  = _mm512_set1_ps(ra->lam_lap_c);
    const __m512             v2c  = _mm512_set1_ps(ra->lam_l2_c);
    __m512                   vdot = _mm512_setzero_ps();

    for (int ch = c0; ch < c1; ch++)
    {
        __mmask16 ma = (__mmask16) lv->m_act[ch];
        if (!ma)
        {
            continue;
        }
        __mmask16 ml  = (__mmask16) lv->m_L[ch];
        __mmask16 mr  = (__mmask16) lv->m_R[ch];
        __mmask16 mu  = (__mmask16) lv->m_U[ch];
        __mmask16 md  = (__mmask16) lv->m_D[ch];
        int       off = ch * 16;
        __m512    deg = _mm512_load_ps(lv->deg_2d + off);

        __m512 xp   = _mm512_load_ps(ra->xp + off);
        __m512 accp = _mm512_mul_ps(deg, xp);
        accp        = _mm512_mask_sub_ps(accp, ml, accp, _mm512_loadu_ps(ra->xp + off - 1));
        accp        = _mm512_mask_sub_ps(accp, mr, accp, _mm512_loadu_ps(ra->xp + off + 1));
        accp        = _mm512_mask_sub_ps(accp, mu, accp, _mm512_load_ps(ra->xp + off - ws));
        accp        = _mm512_mask_sub_ps(accp, md, accp, _mm512_load_ps(ra->xp + off + ws));
        __m512 yp   = _mm512_load_ps(ra->yp + off);
        yp          = _mm512_maskz_mov_ps(ma, _mm512_fmadd_ps(vlp, accp, _mm512_fmadd_ps(v2p, xp, yp)));
        _mm512_store_ps(ra->yp + off, yp);
        vdot = _mm512_fmadd_ps(xp, yp, vdot);

        __m512 xc   = _mm512_load_ps(ra->xc + off);
        __m512 accc = _mm512_mul_ps(deg, xc);
        accc        = _mm512_mask_sub_ps(accc, ml, accc, _mm512_loadu_ps(ra->xc + off - 1));
        accc        = _mm512_mask_sub_ps(accc, mr, accc, _mm512_loadu_ps(ra->xc + off + 1));
        accc        = _mm512_mask_sub_ps(accc, mu, accc, _mm512_load_ps(ra->xc + off - ws));
        accc        = _mm512_mask_sub_ps(accc, md, accc, _mm512_load_ps(ra->xc + off + ws));
        __m512 yc   = _mm512_load_ps(ra->yc + off);
        yc          = _mm512_maskz_mov_ps(ma, _mm512_fmadd_ps(vlc, accc, _mm512_fmadd_ps(v2c, xc, yc)));
        _mm512_store_ps(ra->yc + off, yc);
        vdot = _mm512_fmadd_ps(xc, yc, vdot);
    }
    ra->pool->reduce_buf[tid][0] = (double) _mm512_reduce_add_ps(vdot);
}

/* Fast AVX-512 2D-padded fused-5-pass solver (exact parity with compact path; supports optional
 * joint log-amplitude scintillation chi at zero extra 2D FFTs) */
static void pywfs_level_solve_avx512_2d(
    pywfs_fft_pool_t  *pool,
    int                nth,
    pywfs_fft_level_t *lv,
    float              flux,
    float              ron_e,
    float              lam_lap,
    float              lam_l2,
    int                n_gn,
    int                n_cg,
    int                reuse_first_fwd,
    int                use_alpha,
    int                fit_alpha_inner,
    float             *alpha_io,
    float             *chi2_out,
    int                solve_amp,
    int                skip_amp_iter0,
    float              lam_lap_amp,
    float              lam_l2_amp)
{
    const float ron2     = ron_e * ron_e;
    const float floor_ph = 0.25f;
    const int   n_pup    = lv->n_pup;
    const int   nc       = lv->n_chunks;
    float       alpha    = (alpha_io != NULL && use_alpha && lv->has_i_inc) ? *alpha_io : 0.0f;

    lv->ep_use_chi = solve_amp ? 1 : 0;

    /* reuse_first_fwd==2 means caller already populated phi_2d[, chi_2d] & Ep_2d and ran fwd */
    if (reuse_first_fwd != 2)
    {
        /* Scatter compact lv->phi [and lv->chi] -> 2D-padded buffers */
        memset(lv->phi_2d, 0, (size_t) lv->wf_size * sizeof(float));
        for (int p = 0; p < n_pup; p++)
        {
            lv->phi_2d[lv->pup_2d_i[p]] = lv->phi[p];
        }
        if (solve_amp)
        {
            memset(lv->chi_2d, 0, (size_t) lv->wf_size * sizeof(float));
            for (int p = 0; p < n_pup; p++)
            {
                lv->chi_2d[lv->pup_2d_i[p]] = lv->chi[p];
            }
        }
        /* If reusing first forward pass (RTI), sync Ep_re/im_2d from phi_2d[, chi_2d] */
        if (reuse_first_fwd == 1)
        {
            pywfs_pool_run(pool, nth, pywfs_build_ep_2d_task, lv);
        }
    }

    const __m512 z0     = _mm512_setzero_ps();
    const __m512 vmin4  = _mm512_set1_ps(1e-4f);
    const __m512 vhi12  = _mm512_set1_ps(12.0f);
    const __m512 vlo12  = _mm512_set1_ps(-12.0f);
    const __m512 vhi12c = _mm512_set1_ps(1.2f);
    const __m512 vlo12c = _mm512_set1_ps(-1.2f);

    for (int it = 0; it < n_gn; it++)
    {
        int do_amp      = (solve_amp && !(skip_amp_iter0 && it == 0));
        int need_fwd    = (it > 0 || !reuse_first_fwd);
        int need_ialpha = (use_alpha && fit_alpha_inner && lv->has_i_inc);
        int can_fuse_fg = (need_fwd && !need_ialpha);

        if (need_fwd)
        {
            pywfs_pool_run(pool, nth, pywfs_build_ep_2d_task, lv);
        }

        if (can_fuse_fg)
        {
            /* Fused 5-pass forward + gradient (g_2d[, gc_2d]) = J^T(W(I_hat - Y)) */
            pywfs_level_run_fused5_2d_amp(pool, nth, lv, 0, flux, alpha, ron2, floor_ph, NULL, NULL,
                                          lv->g_2d, do_amp ? lv->gc_2d : NULL);
        }
        else
        {
            if (need_fwd)
            {
                pywfs_level_run_prop_ex(pool, nth, lv, 0, 1, flux, alpha, ron2, floor_ph, NULL,
                                        NULL);
            }
            if (need_ialpha)
            {
                float amax = (it == 0 && !reuse_first_fwd) ? 0.75f : 0.85f;
                pywfs_level_update_alpha(lv, flux, ron2, floor_ph, amax, &alpha);
            }
            pywfs_level_run_prop_amp(pool, nth, lv, 2, 1, flux, alpha, ron2, floor_ph, NULL, NULL,
                                     lv->g_2d, do_amp ? lv->gc_2d : NULL);
        }

        float coh_s       = 1.0f - alpha;
        float reg_scale   = (coh_s > 0.25f) ? coh_s : 0.25f;
        float lam_lap_eff = lam_lap * reg_scale;
        float lam_l2_eff  = lam_l2 * reg_scale;
        float fish_scale  = 2.0f * flux * coh_s * coh_s / (float) (n_pup > 0 ? n_pup : 1);

        /* Add Laplacian + L2 to gradient(s) in parallel */
        if (!do_amp)
        {
            pywfs_reg2d_arg_t rga = { lv, pool, lv->phi_2d, lv->g_2d, lam_lap_eff, lam_l2_eff };
            pywfs_pool_run(pool, nth, pywfs_reg2d_and_dot_task, &rga);
        }
        else
        {
            pywfs_reg2d_joint_arg_t rja = { lv,         pool,       lv->phi_2d, lv->g_2d,
                                            lv->chi_2d, lv->gc_2d,  lam_lap_eff, lam_l2_eff,
                                            lam_lap_amp, lam_l2_amp };
            pywfs_pool_run(pool, nth, pywfs_reg2d_joint_and_dot_task, &rja);
        }

        /* Build Jacobi preconditioner & initialize CG (vectorized AVX-512) */
        const __m512 vfish  = _mm512_set1_ps(fish_scale);
        const __m512 vfish2 = _mm512_set1_ps(2.0f * fish_scale);
        const __m512 vlap   = _mm512_set1_ps(lam_lap_eff);
        const __m512 vl2    = _mm512_set1_ps(lam_l2_eff);
        const __m512 vlapc  = _mm512_set1_ps(lam_lap_amp);
        const __m512 vl2c   = _mm512_set1_ps(lam_l2_amp);
        __m512       vrz    = z0;
        for (int ch = 0; ch < nc; ch++)
        {
            __mmask16 ma  = (__mmask16) lv->m_act[ch];
            int       off = ch * 16;
            if (!ma)
            {
                _mm512_store_ps(lv->d_2d + off, z0);
                _mm512_store_ps(lv->p_2d + off, z0);
                if (do_amp)
                {
                    _mm512_store_ps(lv->dc_2d + off, z0);
                    _mm512_store_ps(lv->pc_2d + off, z0);
                }
                continue;
            }
            __m512 deg = _mm512_load_ps(lv->deg_2d + off);
            __m512 a2;
            if (solve_amp)
            {
                __m512 er = _mm512_load_ps(lv->Ep_re_2d + off);
                __m512 ei = _mm512_load_ps(lv->Ep_im_2d + off);
                a2        = _mm512_fmadd_ps(er, er, _mm512_mul_ps(ei, ei));
            }
            else
            {
                a2 = _mm512_load_ps(lv->amp2_2d + off);
            }
            __m512 diag = _mm512_fmadd_ps(vfish, a2, _mm512_fmadd_ps(vlap, deg, vl2));
            __m512 ivd = _mm512_maskz_mov_ps(ma, pywfs_avx512_rcp_nr_ps(_mm512_max_ps(diag, vmin4)));
            __m512 rv  = _mm512_maskz_sub_ps(ma, z0, _mm512_load_ps(lv->g_2d + off));
            __m512 zv  = _mm512_mul_ps(ivd, rv);
            _mm512_store_ps(lv->inv_diag_2d + off, ivd);
            _mm512_store_ps(lv->d_2d + off, z0);
            _mm512_store_ps(lv->r_2d + off, rv);
            _mm512_store_ps(lv->z_2d + off, zv);
            _mm512_store_ps(lv->p_2d + off, zv);
            vrz = _mm512_fmadd_ps(rv, zv, vrz);

            if (do_amp)
            {
                __m512 diagc = _mm512_fmadd_ps(vfish2, a2, _mm512_fmadd_ps(vlapc, deg, vl2c));
                __m512 ivdc  = _mm512_maskz_mov_ps(
                    ma, pywfs_avx512_rcp_nr_ps(_mm512_max_ps(diagc, vmin4)));
                __m512 rvc = _mm512_maskz_sub_ps(ma, z0, _mm512_load_ps(lv->gc_2d + off));
                __m512 zvc = _mm512_mul_ps(ivdc, rvc);
                _mm512_store_ps(lv->inv_dchi_2d + off, ivdc);
                _mm512_store_ps(lv->dc_2d + off, z0);
                _mm512_store_ps(lv->rc_2d + off, rvc);
                _mm512_store_ps(lv->zc_2d + off, zvc);
                _mm512_store_ps(lv->pc_2d + off, zvc);
                vrz = _mm512_fmadd_ps(rvc, zvc, vrz);
            }
        }
        double rz_old = (double) _mm512_reduce_add_ps(vrz);

        for (int cg = 0; cg < n_cg; cg++)
        {
            if (rz_old < 1e-20)
            {
                break;
            }
            /* Fused 5-pass J^T W J p -> Ap_2d[, Apc_2d] + single-barrier Laplacian & pAp dot */
            pywfs_level_run_fused5_2d_amp(pool, nth, lv, 1, flux, alpha, ron2, floor_ph, lv->p_2d,
                                          do_amp ? lv->pc_2d : NULL, lv->Ap_2d,
                                          do_amp ? lv->Apc_2d : NULL);
            if (!do_amp)
            {
                pywfs_reg2d_arg_t rca = { lv, pool, lv->p_2d, lv->Ap_2d, lam_lap_eff, lam_l2_eff };
                pywfs_pool_run(pool, nth, pywfs_reg2d_and_dot_task, &rca);
            }
            else
            {
                pywfs_reg2d_joint_arg_t rjc = { lv,         pool,       lv->p_2d, lv->Ap_2d,
                                                lv->pc_2d,  lv->Apc_2d, lam_lap_eff, lam_l2_eff,
                                                lam_lap_amp, lam_l2_amp };
                pywfs_pool_run(pool, nth, pywfs_reg2d_joint_and_dot_task, &rjc);
            }
            double pAp = 0.0;
            for (int t = 0; t < nth; t++)
            {
                pAp += pool->reduce_buf[t][0];
            }
            if (pAp <= 1e-20)
            {
                break;
            }
            __m512 va   = _mm512_set1_ps((float) (rz_old / pAp));
            __m512 vrz2 = z0;
            for (int ch = 0; ch < nc; ch++)
            {
                __mmask16 ma = (__mmask16) lv->m_act[ch];
                if (!ma) continue;
                int    off = ch * 16;
                __m512 pv  = _mm512_load_ps(lv->p_2d + off);
                _mm512_store_ps(lv->d_2d + off,
                                _mm512_fmadd_ps(va, pv, _mm512_load_ps(lv->d_2d + off)));
                __m512 rv = _mm512_fnmadd_ps(va, _mm512_load_ps(lv->Ap_2d + off),
                                             _mm512_load_ps(lv->r_2d + off));
                __m512 zv = _mm512_mul_ps(_mm512_load_ps(lv->inv_diag_2d + off), rv);
                _mm512_store_ps(lv->r_2d + off, rv);
                _mm512_store_ps(lv->z_2d + off, zv);
                vrz2 = _mm512_fmadd_ps(rv, zv, vrz2);
                if (do_amp)
                {
                    __m512 pvc = _mm512_load_ps(lv->pc_2d + off);
                    _mm512_store_ps(lv->dc_2d + off,
                                    _mm512_fmadd_ps(va, pvc, _mm512_load_ps(lv->dc_2d + off)));
                    __m512 rvc = _mm512_fnmadd_ps(va, _mm512_load_ps(lv->Apc_2d + off),
                                                  _mm512_load_ps(lv->rc_2d + off));
                    __m512 zvc = _mm512_mul_ps(_mm512_load_ps(lv->inv_dchi_2d + off), rvc);
                    _mm512_store_ps(lv->rc_2d + off, rvc);
                    _mm512_store_ps(lv->zc_2d + off, zvc);
                    vrz2 = _mm512_fmadd_ps(rvc, zvc, vrz2);
                }
            }
            double rz_new = (double) _mm512_reduce_add_ps(vrz2);
            if (rz_new < 1e-20)
            {
                break;
            }
            __m512 vb = _mm512_set1_ps((float) (rz_new / rz_old));
            for (int ch = 0; ch < nc; ch++)
            {
                __mmask16 ma = (__mmask16) lv->m_act[ch];
                if (!ma) continue;
                int off = ch * 16;
                _mm512_store_ps(lv->p_2d + off,
                                _mm512_fmadd_ps(vb, _mm512_load_ps(lv->p_2d + off),
                                                _mm512_load_ps(lv->z_2d + off)));
                if (do_amp)
                {
                    _mm512_store_ps(lv->pc_2d + off,
                                    _mm512_fmadd_ps(vb, _mm512_load_ps(lv->pc_2d + off),
                                                    _mm512_load_ps(lv->zc_2d + off)));
                }
            }
            rz_old = rz_new;
        }

        /* Damped step guard + NaN safety + clamp [-12, 12] + zero-mean piston removal */
        __m512 vn2  = z0;
        __m512 vnc2 = z0;
        for (int ch = 0; ch < nc; ch++)
        {
            __mmask16 ma = (__mmask16) lv->m_act[ch];
            if (!ma) continue;
            int       off = ch * 16;
            __m512    dv  = _mm512_load_ps(lv->d_2d + off);
            __m512    dz  = _mm512_sub_ps(dv, dv);
            __mmask16 ok  = _mm512_cmp_ps_mask(dz, dz, _CMP_EQ_OQ) & ma;
            dv            = _mm512_maskz_mov_ps(ok, dv);
            _mm512_store_ps(lv->d_2d + off, dv);
            vn2 = _mm512_fmadd_ps(dv, dv, vn2);
            if (do_amp)
            {
                __m512    dvc = _mm512_load_ps(lv->dc_2d + off);
                __m512    dzc = _mm512_sub_ps(dvc, dvc);
                __mmask16 okc = _mm512_cmp_ps_mask(dzc, dzc, _CMP_EQ_OQ) & ma;
                dvc           = _mm512_maskz_mov_ps(okc, dvc);
                _mm512_store_ps(lv->dc_2d + off, dvc);
                vnc2 = _mm512_fmadd_ps(dvc, dvc, vnc2);
            }
        }
        float        step_rms = (float) sqrt((double) _mm512_reduce_add_ps(vn2) /
                                             (double) (n_pup > 0 ? n_pup : 1));
        float        damp     = (step_rms > 1.5f) ? (1.5f / step_rms) : 1.0f;
        __m512       vdamp    = _mm512_set1_ps(damp);
        const __m512 vdhi     = _mm512_set1_ps(2.2f);
        const __m512 vdlo     = _mm512_set1_ps(-2.2f);
        __m512       vsum     = z0;
        for (int ch = 0; ch < nc; ch++)
        {
            __mmask16 ma = (__mmask16) lv->m_act[ch];
            if (!ma) continue;
            int    off = ch * 16;
            __m512 sd  = _mm512_mul_ps(vdamp, _mm512_load_ps(lv->d_2d + off));
            sd         = _mm512_min_ps(vdhi, _mm512_max_ps(vdlo, sd));
            __m512 nv  = _mm512_add_ps(sd, _mm512_load_ps(lv->phi_2d + off));
            nv         = _mm512_min_ps(vhi12, _mm512_max_ps(vlo12, nv));
            nv         = _mm512_maskz_mov_ps(ma, nv);
            _mm512_store_ps(lv->phi_2d + off, nv);
            vsum = _mm512_add_ps(vsum, nv);
        }
        __m512 vmp = _mm512_set1_ps(_mm512_reduce_add_ps(vsum) / (float) (n_pup > 0 ? n_pup : 1));
        for (int ch = 0; ch < nc; ch++)
        {
            __mmask16 ma = (__mmask16) lv->m_act[ch];
            if (!ma) continue;
            int off = ch * 16;
            _mm512_store_ps(lv->phi_2d + off,
                            _mm512_maskz_sub_ps(ma, _mm512_load_ps(lv->phi_2d + off), vmp));
        }
        pywfs_level_unwrap_2d(lv, lv->phi_2d);

        if (do_amp)
        {
            float  sc_rms = (float) sqrt((double) _mm512_reduce_add_ps(vnc2) /
                                         (double) (n_pup > 0 ? n_pup : 1));
            float  damp_c = (sc_rms > 0.4f) ? (0.4f / sc_rms) : 1.0f;
            __m512 vdampc = _mm512_set1_ps(damp_c);
            __m512 vtwo   = _mm512_set1_ps(2.0f);
            __m512 ve1    = z0;
            for (int ch = 0; ch < nc; ch++)
            {
                __mmask16 ma = (__mmask16) lv->m_act[ch];
                if (!ma) continue;
                int    off = ch * 16;
                __m512 nc_ = _mm512_fmadd_ps(vdampc, _mm512_load_ps(lv->dc_2d + off),
                                             _mm512_load_ps(lv->chi_2d + off));
                nc_        = _mm512_min_ps(vhi12c, _mm512_max_ps(vlo12c, nc_));
                nc_        = _mm512_maskz_mov_ps(ma, nc_);
                _mm512_store_ps(lv->chi_2d + off, nc_);
                __m512 e2c = pywfs_avx512_exp_ps(_mm512_mul_ps(vtwo, nc_));
                ve1        = _mm512_fmadd_ps(_mm512_maskz_load_ps(ma, lv->amp2_2d + off), e2c, ve1);
            }
            double e1   = (double) _mm512_reduce_add_ps(ve1);
            float  dchi = (e1 > 1e-12) ? (-0.5f * (float) log(e1 / lv->pup_amp2_sum)) : 0.0f;
            __m512 vdc  = _mm512_set1_ps(dchi);
            for (int ch = 0; ch < nc; ch++)
            {
                __mmask16 ma = (__mmask16) lv->m_act[ch];
                if (!ma) continue;
                int    off = ch * 16;
                __m512 nc_ = _mm512_add_ps(_mm512_load_ps(lv->chi_2d + off), vdc);
                nc_        = _mm512_min_ps(vhi12c, _mm512_max_ps(vlo12c, nc_));
                _mm512_store_ps(lv->chi_2d + off, _mm512_maskz_mov_ps(ma, nc_));
            }
        }
    }

    if (chi2_out != NULL)
    {
        pywfs_pool_run(pool, nth, pywfs_build_ep_2d_task, lv);
        pywfs_level_run_prop_ex(pool, nth, lv, 0, 1, flux, alpha, ron2, floor_ph, NULL, NULL);
        if (use_alpha && fit_alpha_inner && lv->has_i_inc)
        {
            pywfs_level_update_alpha(lv, flux, ron2, floor_ph, 0.85f, &alpha);
        }
        *chi2_out = pywfs_level_compute_chi2(lv, ron2, floor_ph);
    }

    /* Gather 2D-padded lv->phi_2d [and lv->chi_2d] -> compact vectors */
    for (int p = 0; p < n_pup; p++)
    {
        lv->phi[p] = lv->phi_2d[lv->pup_2d_i[p]];
    }
    for (int p = n_pup; p < lv->n_pup_pad; p++)
    {
        lv->phi[p] = 0.0f;
    }
    if (solve_amp)
    {
        for (int p = 0; p < n_pup; p++)
        {
            lv->chi[p] = lv->chi_2d[lv->pup_2d_i[p]];
        }
        for (int p = n_pup; p < lv->n_pup_pad; p++)
        {
            lv->chi[p] = 0.0f;
        }
    }
    if (alpha_io != NULL)
    {
        *alpha_io = alpha;
    }
}
#endif /* __AVX512F__ */

static void pywfs_level_solve_ex(
    pywfs_fft_pool_t  *pool,
    int                nth,
    pywfs_fft_level_t *lv,
    float              flux,
    float              ron_e,
    float              lam_lap,
    float              lam_l2,
    int                n_gn,
    int                n_cg,
    int                reuse_first_fwd,
    int                use_alpha,
    int                fit_alpha_inner,
    float             *alpha_io,
    float             *chi2_out,
    int                solve_amp,
    int                skip_amp_iter0,
    float              lam_lap_amp,
    float              lam_l2_amp)
{
#if defined(__AVX512F__)
    if (!lv->use_fftw && lv->lap_is_4nbr)
    {
        pywfs_level_solve_avx512_2d(pool, nth, lv, flux, ron_e, lam_lap, lam_l2, n_gn, n_cg,
                                    reuse_first_fwd, use_alpha, fit_alpha_inner, alpha_io, chi2_out,
                                    solve_amp, skip_amp_iter0, lam_lap_amp, lam_l2_amp);
        return;
    }
#endif
    const float ron2     = ron_e * ron_e;
    const float floor_ph = 0.25f;
    const int   n_pup    = lv->n_pup;
    const int   n_pad    = lv->n_pup_pad;
    float       alpha    = (alpha_io != NULL && use_alpha && lv->has_i_inc) ? *alpha_io : 0.0f;

    lv->ep_use_chi = solve_amp ? 1 : 0;

    for (int it = 0; it < n_gn; it++)
    {
        int do_amp = (solve_amp && !(skip_amp_iter0 && it == 0));
        if (it > 0 || !reuse_first_fwd)
        {
            pywfs_level_build_ep(lv);
            pywfs_level_run_prop(pool, nth, lv, 0, flux, alpha, ron2, floor_ph, NULL, NULL);
        }
        if (use_alpha && fit_alpha_inner && lv->has_i_inc)
        {
            float amax = (it == 0 && !reuse_first_fwd) ? 0.75f : 0.85f;
            pywfs_level_update_alpha(lv, flux, ron2, floor_ph, amax, &alpha);
        }

        float coh_s       = 1.0f - alpha;
        float reg_scale   = (coh_s > 0.25f) ? coh_s : 0.25f;
        float lam_lap_eff = lam_lap * reg_scale;
        float lam_l2_eff  = lam_l2 * reg_scale;
        float fish_scale  = 2.0f * flux * coh_s * coh_s / (float) (n_pup > 0 ? n_pup : 1);
        for (int p = 0; p < n_pup; p++)
        {
            float a2 = solve_amp ? (lv->Ep_re[p] * lv->Ep_re[p] + lv->Ep_im[p] * lv->Ep_im[p])
                                 : lv->pup_amp2[p];
            float diag = fish_scale * a2 + lam_lap_eff * lv->lap_deg[p] + lam_l2_eff;
            lv->inv_diag[p] = 1.0f / (diag > 1e-4f ? diag : 1e-4f);
            if (do_amp)
            {
                float diagc = 2.0f * fish_scale * a2 + lam_lap_amp * lv->lap_deg[p] + lam_l2_amp;
                lv->inv_dchi[p] = 1.0f / (diagc > 1e-4f ? diagc : 1e-4f);
            }
        }

        pywfs_level_run_prop_amp(pool, nth, lv, 2, 0, flux, alpha, ron2, floor_ph, NULL, NULL,
                                 lv->g_vec, do_amp ? lv->gc_vec : NULL);
        pywfs_level_add_reg(lv, lv->phi, lv->g_vec, lam_lap_eff, lam_l2_eff);
        if (do_amp)
        {
            pywfs_level_add_reg(lv, lv->chi, lv->gc_vec, lam_lap_amp, lam_l2_amp);
        }

        double rz_old = 0.0;
        for (int p = 0; p < n_pup; p++)
        {
            float r      = -lv->g_vec[p];
            float z      = lv->inv_diag[p] * r;
            lv->d_vec[p] = 0.0f;
            lv->r_vec[p] = r;
            lv->z_vec[p] = z;
            lv->p_vec[p] = z;
            rz_old += (double) r * (double) z;
            if (do_amp)
            {
                float rc      = -lv->gc_vec[p];
                float zc      = lv->inv_dchi[p] * rc;
                lv->dc_vec[p] = 0.0f;
                lv->rc_vec[p] = rc;
                lv->zc_vec[p] = zc;
                lv->pc_vec[p] = zc;
                rz_old += (double) rc * (double) zc;
            }
        }
        for (int p = n_pup; p < n_pad; p++)
        {
            lv->d_vec[p] = 0.0f;
            lv->p_vec[p] = 0.0f;
            if (do_amp)
            {
                lv->dc_vec[p] = 0.0f;
                lv->pc_vec[p] = 0.0f;
            }
        }

        for (int cg = 0; cg < n_cg; cg++)
        {
            if (rz_old < 1e-20)
            {
                break;
            }
            pywfs_level_run_prop_amp(pool, nth, lv, 1, 0, flux, alpha, ron2, floor_ph, lv->p_vec,
                                     do_amp ? lv->pc_vec : NULL, NULL, NULL);
            pywfs_level_run_prop_amp(pool, nth, lv, 2, 0, flux, alpha, ron2, floor_ph, NULL, NULL,
                                     lv->Ap_vec, do_amp ? lv->Apc_vec : NULL);
            pywfs_level_add_reg(lv, lv->p_vec, lv->Ap_vec, lam_lap_eff, lam_l2_eff);
            if (do_amp)
            {
                pywfs_level_add_reg(lv, lv->pc_vec, lv->Apc_vec, lam_lap_amp, lam_l2_amp);
            }

            double pAp = 0.0;
            for (int p = 0; p < n_pup; p++)
            {
                pAp += (double) lv->p_vec[p] * (double) lv->Ap_vec[p];
                if (do_amp)
                {
                    pAp += (double) lv->pc_vec[p] * (double) lv->Apc_vec[p];
                }
            }
            if (pAp <= 1e-20)
            {
                break;
            }
            float  cg_a   = (float) (rz_old / pAp);
            double rz_new = 0.0;
            for (int p = 0; p < n_pup; p++)
            {
                lv->d_vec[p] += cg_a * lv->p_vec[p];
                float r       = lv->r_vec[p] - cg_a * lv->Ap_vec[p];
                float z       = lv->inv_diag[p] * r;
                lv->r_vec[p]  = r;
                lv->z_vec[p]  = z;
                rz_new += (double) r * (double) z;
                if (do_amp)
                {
                    lv->dc_vec[p] += cg_a * lv->pc_vec[p];
                    float rc       = lv->rc_vec[p] - cg_a * lv->Apc_vec[p];
                    float zc       = lv->inv_dchi[p] * rc;
                    lv->rc_vec[p]  = rc;
                    lv->zc_vec[p]  = zc;
                    rz_new += (double) rc * (double) zc;
                }
            }
            if (rz_new < 1e-20)
            {
                break;
            }
            float beta = (float) (rz_new / rz_old);
            for (int p = 0; p < n_pup; p++)
            {
                lv->p_vec[p] = lv->z_vec[p] + beta * lv->p_vec[p];
                if (do_amp)
                {
                    lv->pc_vec[p] = lv->zc_vec[p] + beta * lv->pc_vec[p];
                }
            }
            rz_old = rz_new;
        }

        double step_n2 = 0.0;
        double sc_n2   = 0.0;
        for (int p = 0; p < n_pup; p++)
        {
            float dp = lv->d_vec[p];
            if (!isfinite(dp)) dp = 0.0f;
            lv->d_vec[p] = dp;
            step_n2 += (double) dp * (double) dp;
            if (do_amp)
            {
                float dc = lv->dc_vec[p];
                if (!isfinite(dc)) dc = 0.0f;
                lv->dc_vec[p] = dc;
                sc_n2 += (double) dc * (double) dc;
            }
        }
        float  step_rms = (float) sqrt(step_n2 / (double) (n_pup > 0 ? n_pup : 1));
        float  damp     = (step_rms > 1.5f) ? (1.5f / step_rms) : 1.0f;
        double mean_ph  = 0.0;
        for (int p = 0; p < n_pup; p++)
        {
            float sd = damp * lv->d_vec[p];
            if (sd > 2.2f) sd = 2.2f;
            if (sd < -2.2f) sd = -2.2f;
            float v = lv->phi[p] + sd;
            if (v > 12.0f) v = 12.0f;
            if (v < -12.0f) v = -12.0f;
            lv->phi[p] = v;
            mean_ph += (double) v;
        }
        float mp = (float) (mean_ph / (double) (n_pup > 0 ? n_pup : 1));
        for (int p = 0; p < n_pup; p++)
        {
            lv->phi[p] -= mp;
        }
        pywfs_level_unwrap_compact(lv, lv->phi);
        for (int p = n_pup; p < n_pad; p++)
        {
            lv->phi[p] = 0.0f;
        }
        if (do_amp)
        {
            float  sc_rms = (float) sqrt(sc_n2 / (double) (n_pup > 0 ? n_pup : 1));
            float  damp_c = (sc_rms > 0.4f) ? (0.4f / sc_rms) : 1.0f;
            double e1     = 0.0;
            for (int p = 0; p < n_pup; p++)
            {
                float c = lv->chi[p] + damp_c * lv->dc_vec[p];
                if (c > 1.2f) c = 1.2f;
                if (c < -1.2f) c = -1.2f;
                lv->chi[p] = c;
                e1 += (double) lv->pup_amp2[p] * exp(2.0 * (double) c);
            }
            float dchi = (e1 > 1e-12) ? (-0.5f * (float) log(e1 / lv->pup_amp2_sum)) : 0.0f;
            for (int p = 0; p < n_pup; p++)
            {
                float c = lv->chi[p] + dchi;
                if (c > 1.2f) c = 1.2f;
                if (c < -1.2f) c = -1.2f;
                lv->chi[p] = c;
            }
            for (int p = n_pup; p < n_pad; p++)
            {
                lv->chi[p] = 0.0f;
            }
        }
    }

    if (chi2_out != NULL)
    {
        pywfs_level_build_ep(lv);
        pywfs_level_run_prop(pool, nth, lv, 0, flux, alpha, ron2, floor_ph, NULL, NULL);
        if (use_alpha && fit_alpha_inner && lv->has_i_inc)
        {
            pywfs_level_update_alpha(lv, flux, ron2, floor_ph, 0.85f, &alpha);
        }
        *chi2_out = pywfs_level_compute_chi2(lv, ron2, floor_ph);
    }
    if (alpha_io != NULL)
    {
        *alpha_io = alpha;
    }
}

static inline void pywfs_level_solve(
    pywfs_fft_pool_t  *pool,
    int                nth,
    pywfs_fft_level_t *lv,
    float              flux,
    float              ron_e,
    float              lam_lap,
    float              lam_l2,
    int                n_gn,
    int                n_cg,
    int                reuse_first_fwd,
    int                use_alpha,
    int                fit_alpha_inner,
    float             *alpha_io,
    float             *chi2_out)
{
    pywfs_level_solve_ex(pool, nth, lv, flux, ron_e, lam_lap, lam_l2, n_gn, n_cg, reuse_first_fwd,
                         use_alpha, fit_alpha_inner, alpha_io, chi2_out, 0, 0, 30.0f, 8.0f);
}

/* ============================================================================
 * 4. Full Two-Level Solver Context + R_null Spectral Regularizer + GEMV
 * ============================================================================ */

typedef struct
{
    int       active;
    int       n_pup;
    int       n_pup_pad;
    int       n_mode;
    int       n_mode_pad;
    int       n_null;
    int       n_null_pad;
    float    *B_f32;       /* [n_null * n_pup_pad] exact PSD factor B: B^T B = N_perp L N_perp */
    uint16_t *B_f16;       /* [n_null * n_pup_pad] row-scaled FP16 for 1P-FP16-Tiled */
    float    *B_f16_sc;    /* [n_null_pad] per-row FP16 scale */
    uint16_t *Bt_f16;      /* [n_pup * n_null_pad] optional transpose for 2G-FP16 (16t N~160) */
    float    *Bt_f16_sc;   /* [n_pup_pad] */
    float    *Q_f32;       /* [n_mode * n_pup_pad] orthonormal DM basis (optional faint R_mod) */
    uint16_t *Q_f16;       /* [n_mode * n_pup_pad] row-scaled FP16 Q_dm */
    float    *Q_f16_sc;    /* [n_mode_pad] */
    float    *rnull_diag;  /* [n_pup_pad] exact diag(N_perp L N_perp) for Jacobi precond */
    float    *mode_fish_q; /* [n_mode] unit-flux diag(H_Q) in Q_dm basis */
    float    *mode_nvar_q; /* [n_mode] exact unit-flux diag(H_Q^-1) in Q_dm basis */
    float    *mode_nvar_m; /* [n_mode] exact unit-flux noise var of output DM modes */
    float     sum_nvar_q;  /* sum_m(mode_nvar_q[m]) / n_pup */
    float     n_det_lit;   /* effective lit detector pixels for floor+RON Fisher weighting */

    /* Pre-allocated scratch buffers (zero heap allocations on real-time path) */
    float *v_comp;   /* [n_pup_pad] */
    float *w_comp;   /* [n_pup_pad] */
    float *y_null;   /* [n_null_pad] */
    float *c_mode;   /* [n_mode_pad] */
    float *local_w;  /* [PYWFS_FFT_MAX_THREADS * n_pup_pad] */
    float *ws_tmp;   /* [n_pup_pad] branch-safe unwrap scratch */
    float *phi_ema;  /* [n_pup_pad] optional faint-star warm-start EMA */
    float *lam_mod;  /* [n_mode_pad] live optional faint-star modal floor */
    float *recgain;  /* [n_mode_pad] live per-mode transfer H_reg[m] */
    float *recvar;   /* [n_mode_pad] live per-mode single-frame noise variance */
} pywfs_rnull_t;

typedef struct
{
    pywfs_fft_pool_t  pool;
    pywfs_fft_level_t fine;
    pywfs_fft_level_t coarse;
    int               has_coarse;

    /* Precomputed 4-tap island-isolated coarse->fine prolongation stencil (16x faster!) */
    int      has_prol_tbl;
    int32_t *prol_i; /* [n_pup_f * 4] indices into coarse.phi (or 0 if weight==0) */
    float   *prol_w; /* [n_pup_f * 4] normalized bilinear weights */

    int       n_mode;
    int       n_mode_hot;    /* Modes used for DM/EOF hot-start synthesis */
    float    *p2m;           /* [n_mode * n_pup_pad] float32 row-major */
    uint16_t *p2m_f16;       /* [n_mode * n_pup_pad] IEEE FP16 row-major (2x smaller, 10b mant.) */
    float    *p2m_f16_scale; /* [n_mode] per-row FP32 rescaling factor for p2m_f16 */
    int       has_f16;       /* 1 if p2m_f16 built and CPU supports AVX-512F vcvtph2ps */
    uint16_t *p2m_bf16;      /* [n_mode * n_pup_pad] optional BF16 row-major */
    uint16_t *phi_bf16;      /* [n_pup_pad] scratch BF16 phase vector */
    int       has_bf16;      /* 1 if p2m_bf16 built and CPU supports AVX-512 BF16 */
    float    *m2p;           /* [n_mode_hot * n_pup_pad] float32 row-major */

    /* Optional null-space regularizer & Fisher noise telemetry */
    pywfs_rnull_t rnull;

    /* Temporal hot-start, causal halo-alpha EMA & detector-flux transmission EMA */
    int      has_prev;
    float    alpha_ema;
    float    flux_trans_ema;
    float   *phi_prev;
    float   *chi_prev; /* [n_pup_pad] previous log-amplitude for joint RTI hot-start */
    float   *dm_ring;
    float   *pf_ring;
    float   *dm_del_prev;
    float   *pf_del_prev;
    float   *dm_del_cur;
    float   *pf_del_cur;
    float   *delta_c;
    uint64_t ring_cnt;
} pywfs_fft_ctx_t;

static void pywfs_ctx_init_prolong_table(pywfs_fft_ctx_t *ctx)
{
    if (!ctx->has_coarse || ctx->fine.n_pup <= 0 || ctx->coarse.n_pup <= 0)
    {
        return;
    }
    const pywfs_fft_level_t *lc  = &ctx->coarse;
    const pywfs_fft_level_t *lf  = &ctx->fine;
    const int                n_c = lc->n_wf;
    const int                n_f = lf->n_wf;
    ctx->prol_i = (int32_t *) pywfs_aligned_calloc((size_t) lf->n_pup * 4u, sizeof(int32_t));
    ctx->prol_w = (float *) pywfs_aligned_calloc((size_t) lf->n_pup * 4u, sizeof(float));

    for (int p = 0; p < lf->n_pup; p++)
    {
        int   yx  = lf->pup_yx[p];
        int   yf  = yx / n_f;
        int   xf  = yx % n_f;
        float yc  = 0.5f * ((float) yf + 0.5f) - 0.5f;
        float xc  = 0.5f * ((float) xf + 0.5f) - 0.5f;
        int   y0  = (int) floorf(yc);
        int   x0  = (int) floorf(xc);
        float fy  = yc - (float) y0;
        float fx  = xc - (float) x0;
        if (y0 < 0) { y0 = 0; fy = 0.0f; }
        if (x0 < 0) { x0 = 0; fx = 0.0f; }
        int   y1   = (y0 + 1 < n_c) ? (y0 + 1) : (n_c - 1);
        int   x1   = (x0 + 1 < n_c) ? (x0 + 1) : (n_c - 1);
        float w[4] = { (1.0f - fy) * (1.0f - fx), (1.0f - fy) * fx, fy * (1.0f - fx), fy * fx };
        int   c[4] = { y0 * n_c + x0, y0 * n_c + x1, y1 * n_c + x0, y1 * n_c + x1 };
        uint8_t qf = lf->wf_quad[yx];
        float   den = 0.0f;
        float   wt[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
        int32_t id[4] = { 0, 0, 0, 0 };

        for (int k = 0; k < 4; k++)
        {
            int cp = lc->wf_to_p[c[k]];
            if (cp >= 0 && (qf == 0u || lc->wf_quad[c[k]] == qf))
            {
                id[k] = cp;
                wt[k] = w[k];
                den += w[k];
            }
        }
        if (den <= 1e-6f && qf > 0u)
        {
            for (int k = 0; k < 4; k++)
            {
                int cp = lc->wf_to_p[c[k]];
                if (cp >= 0)
                {
                    id[k] = cp;
                    wt[k] = w[k];
                    den += w[k];
                }
            }
        }
        float inv_d = (den > 1e-6f) ? (1.0f / den) : 0.0f;
        for (int k = 0; k < 4; k++)
        {
            ctx->prol_i[p * 4 + k] = id[k];
            ctx->prol_w[p * 4 + k] = wt[k] * inv_d;
        }
    }
    ctx->has_prol_tbl = 1;
}

static void pywfs_prolong_c2f(const pywfs_fft_ctx_t *ctx, pywfs_fft_level_t *lf)
{
    const pywfs_fft_level_t *lc = &ctx->coarse;
    if (ctx->has_prol_tbl)
    {
        const float   *cphi = lc->phi;
        const int32_t *pi   = ctx->prol_i;
        const float   *pw   = ctx->prol_w;
        double         msum = 0.0;
        for (int p = 0; p < lf->n_pup; p++)
        {
            int   k  = p * 4;
            float v  = pw[k] * cphi[pi[k]] + pw[k + 1] * cphi[pi[k + 1]] +
                       pw[k + 2] * cphi[pi[k + 2]] + pw[k + 3] * cphi[pi[k + 3]];
            lf->phi[p] = v;
            msum += (double) v;
        }
        float mp = (float) (msum / (double) (lf->n_pup > 0 ? lf->n_pup : 1));
        for (int p = 0; p < lf->n_pup; p++)
        {
            lf->phi[p] -= mp;
        }
        return;
    }

    const int n_c = lc->n_wf;
    const int n_f = lf->n_wf;
    float    *c2d = lc->prolong_c2d;
    memset(c2d, 0, (size_t) (n_c * n_c) * sizeof(float));
    for (int p = 0; p < lc->n_pup; p++)
    {
        c2d[lc->pup_yx[p]] = lc->phi[p];
    }
    double msum = 0.0;
    for (int p = 0; p < lf->n_pup; p++)
    {
        int   yx  = lf->pup_yx[p];
        int   yf  = yx / n_f;
        int   xf  = yx % n_f;
        float yc  = 0.5f * ((float) yf + 0.5f) - 0.5f;
        float xc  = 0.5f * ((float) xf + 0.5f) - 0.5f;
        int   y0  = (int) floorf(yc);
        int   x0  = (int) floorf(xc);
        float fy  = yc - (float) y0;
        float fx  = xc - (float) x0;
        if (y0 < 0) { y0 = 0; fy = 0.0f; }
        if (x0 < 0) { x0 = 0; fx = 0.0f; }
        int     y1  = (y0 + 1 < n_c) ? (y0 + 1) : (n_c - 1);
        int     x1  = (x0 + 1 < n_c) ? (x0 + 1) : (n_c - 1);
        float   w00 = (1.0f - fy) * (1.0f - fx);
        float   w01 = (1.0f - fy) * fx;
        float   w10 = fy * (1.0f - fx);
        float   w11 = fy * fx;
        uint8_t qf  = lf->wf_quad[yx];
        float   num = 0.0f, den = 0.0f;
        int     i00 = y0 * n_c + x0, i01 = y0 * n_c + x1;
        int     i10 = y1 * n_c + x0, i11 = y1 * n_c + x1;
        if (lc->wf_to_p[i00] >= 0 && (qf == 0u || lc->wf_quad[i00] == qf)) { num += w00 * c2d[i00]; den += w00; }
        if (lc->wf_to_p[i01] >= 0 && (qf == 0u || lc->wf_quad[i01] == qf)) { num += w01 * c2d[i01]; den += w01; }
        if (lc->wf_to_p[i10] >= 0 && (qf == 0u || lc->wf_quad[i10] == qf)) { num += w10 * c2d[i10]; den += w10; }
        if (lc->wf_to_p[i11] >= 0 && (qf == 0u || lc->wf_quad[i11] == qf)) { num += w11 * c2d[i11]; den += w11; }
        if (den <= 1e-6f && qf > 0u)
        {
            if (lc->wf_to_p[i00] >= 0) { num += w00 * c2d[i00]; den += w00; }
            if (lc->wf_to_p[i01] >= 0) { num += w01 * c2d[i01]; den += w01; }
            if (lc->wf_to_p[i10] >= 0) { num += w10 * c2d[i10]; den += w10; }
            if (lc->wf_to_p[i11] >= 0) { num += w11 * c2d[i11]; den += w11; }
        }
        float v    = (den > 1e-6f) ? (num / den) : 0.0f;
        lf->phi[p] = v;
        msum += (double) v;
    }
    float mp = (float) (msum / (double) (lf->n_pup > 0 ? lf->n_pup : 1));
    for (int p = 0; p < lf->n_pup; p++)
    {
        lf->phi[p] -= mp;
    }
}

static void pywfs_ctx_init_lowprec(pywfs_fft_ctx_t *ctx)
{
#if defined(__AVX512F__)
    if (ctx->p2m == NULL || ctx->n_mode <= 0 || ctx->fine.n_pup_pad <= 0)
    {
        return;
    }
    const int nm     = ctx->n_mode;
    const int np     = ctx->fine.n_pup;
    const int np_pad = ctx->fine.n_pup_pad; /* multiple of 32 */

    /* Build row-scaled IEEE FP16 p2m table (10-bit mantissa, 2x smaller L3/DRAM footprint,
     * works on every AVX-512F CPU via vcvtph2ps + FP32 FMA with ~0.02% wavefront error) */
    ctx->p2m_f16 = (uint16_t *) pywfs_aligned_calloc((size_t) nm * (size_t) np_pad,
                                                     sizeof(uint16_t));
    ctx->p2m_f16_scale = (float *) pywfs_aligned_calloc((size_t) nm, sizeof(float));
    if (ctx->p2m_f16 != NULL && ctx->p2m_f16_scale != NULL)
    {
        for (int r = 0; r < nm; r++)
        {
            const float *src  = ctx->p2m + (size_t) r * (size_t) np_pad;
            uint16_t    *dst  = ctx->p2m_f16 + (size_t) r * (size_t) np_pad;
            float        amax = 0.0f;
            for (int c = 0; c < np; c++)
            {
                float a = fabsf(src[c]);
                if (a > amax) amax = a;
            }
            /* Scale row so max abs maps to 1024 (well inside normal FP16 range [6e-5..65504]) */
            float  s   = (amax > 1e-30f) ? (amax * (1.0f / 1024.0f)) : 1.0f;
            __m512 vis = _mm512_set1_ps(1.0f / s);
            ctx->p2m_f16_scale[r] = s;
            for (int c = 0; c < np_pad; c += 16)
            {
                __m512  v = _mm512_mul_ps(_mm512_load_ps(src + c), vis);
                __m256i h = _mm512_cvtps_ph(v, _MM_FROUND_TO_NEAREST_INT | _MM_FROUND_NO_EXC);
                _mm256_store_si256((__m256i *) (dst + c), h);
            }
        }
        ctx->has_f16 = 1;
    }
    else
    {
        free(ctx->p2m_f16);
        free(ctx->p2m_f16_scale);
        ctx->p2m_f16       = NULL;
        ctx->p2m_f16_scale = NULL;
    }

#if defined(__AVX512BF16__)
    /* Optional native BF16 table (vdpbf16ps, slightly faster on Zen 4/5 & SPR+) */
    ctx->p2m_bf16 = (uint16_t *) pywfs_aligned_calloc((size_t) nm * (size_t) np_pad,
                                                      sizeof(uint16_t));
    ctx->phi_bf16 = (uint16_t *) pywfs_aligned_calloc((size_t) np_pad, sizeof(uint16_t));
    if (ctx->p2m_bf16 != NULL && ctx->phi_bf16 != NULL)
    {
        for (int r = 0; r < nm; r++)
        {
            const float *src = ctx->p2m + (size_t) r * (size_t) np_pad;
            uint16_t    *dst = ctx->p2m_bf16 + (size_t) r * (size_t) np_pad;
            for (int c = 0; c < np_pad; c += 32)
            {
                __m512   v0 = _mm512_load_ps(src + c);
                __m512   v1 = _mm512_load_ps(src + c + 16);
                __m512bh b  = _mm512_cvtne2ps_pbh(v1, v0);
                _mm512_store_si512((void *) (dst + c), (__m512i) b);
            }
        }
        ctx->has_bf16 = 1;
    }
    else
    {
        free(ctx->p2m_bf16);
        free(ctx->phi_bf16);
        ctx->p2m_bf16 = NULL;
        ctx->phi_bf16 = NULL;
    }
#endif /* __AVX512BF16__ */
#else
    (void) ctx;
#endif /* __AVX512F__ */
}

static inline void pywfs_ctx_init_bf16(pywfs_fft_ctx_t *ctx)
{
    pywfs_ctx_init_lowprec(ctx);
}

typedef struct
{
    const float *mat;
    const float *x;
    float       *y;
    int          n_rows;
    int          n_cols_pad;
} pywfs_gemv_arg_t;

static void pywfs_gemv_task(int tid, int nth, void *varg)
{
    pywfs_gemv_arg_t *ga = (pywfs_gemv_arg_t *) varg;
    const int         r0 = (tid * ga->n_rows) / nth;
    const int         r1 = ((tid + 1) * ga->n_rows) / nth;
    const int         nc = ga->n_cols_pad;
    const float      *xv = ga->x;
#if defined(__AVX512F__)
    int r = r0;
    for (; r + 4 <= r1; r += 4)
    {
        const float *m0 = ga->mat + (size_t) (r + 0) * (size_t) nc;
        const float *m1 = ga->mat + (size_t) (r + 1) * (size_t) nc;
        const float *m2 = ga->mat + (size_t) (r + 2) * (size_t) nc;
        const float *m3 = ga->mat + (size_t) (r + 3) * (size_t) nc;
        __m512       s0 = _mm512_setzero_ps();
        __m512       s1 = _mm512_setzero_ps();
        __m512       s2 = _mm512_setzero_ps();
        __m512       s3 = _mm512_setzero_ps();
        for (int c = 0; c < nc; c += 16)
        {
            __m512 x0 = _mm512_load_ps(xv + c);
            s0        = _mm512_fmadd_ps(_mm512_load_ps(m0 + c), x0, s0);
            s1        = _mm512_fmadd_ps(_mm512_load_ps(m1 + c), x0, s1);
            s2        = _mm512_fmadd_ps(_mm512_load_ps(m2 + c), x0, s2);
            s3        = _mm512_fmadd_ps(_mm512_load_ps(m3 + c), x0, s3);
        }
        ga->y[r + 0] = _mm512_reduce_add_ps(s0);
        ga->y[r + 1] = _mm512_reduce_add_ps(s1);
        ga->y[r + 2] = _mm512_reduce_add_ps(s2);
        ga->y[r + 3] = _mm512_reduce_add_ps(s3);
    }
    for (; r < r1; r++)
    {
        const float *row = ga->mat + (size_t) r * (size_t) nc;
        __m512       s0  = _mm512_setzero_ps();
        for (int c = 0; c < nc; c += 16)
        {
            s0 = _mm512_fmadd_ps(_mm512_load_ps(row + c), _mm512_load_ps(xv + c), s0);
        }
        ga->y[r] = _mm512_reduce_add_ps(s0);
    }
#else
    for (int r = r0; r < r1; r++)
    {
        const float *row = ga->mat + (size_t) r * (size_t) nc;
        float        acc = 0.0f;
        for (int c = 0; c < nc; c++)
        {
            acc += row[c] * xv[c];
        }
        ga->y[r] = acc;
    }
#endif
}

#if defined(__AVX512F__)
typedef struct
{
    const uint16_t *mat_f16;
    const float    *row_scale;
    const float    *x;
    float          *y;
    int             n_rows;
    int             n_cols_pad;
} pywfs_gemv_f16_arg_t;

static void pywfs_gemv_f16_task(int tid, int nth, void *varg)
{
    pywfs_gemv_f16_arg_t *ga = (pywfs_gemv_f16_arg_t *) varg;
    const int             r0 = (tid * ga->n_rows) / nth;
    const int             r1 = ((tid + 1) * ga->n_rows) / nth;
    const int             nc = ga->n_cols_pad;
    const float          *xv = ga->x;
    int                   r  = r0;
    for (; r + 4 <= r1; r += 4)
    {
        const uint16_t *m0 = ga->mat_f16 + (size_t) (r + 0) * (size_t) nc;
        const uint16_t *m1 = ga->mat_f16 + (size_t) (r + 1) * (size_t) nc;
        const uint16_t *m2 = ga->mat_f16 + (size_t) (r + 2) * (size_t) nc;
        const uint16_t *m3 = ga->mat_f16 + (size_t) (r + 3) * (size_t) nc;
        __m512          s0 = _mm512_setzero_ps();
        __m512          s1 = _mm512_setzero_ps();
        __m512          s2 = _mm512_setzero_ps();
        __m512          s3 = _mm512_setzero_ps();
        for (int c = 0; c < nc; c += 16)
        {
            __m512 x0 = _mm512_load_ps(xv + c);
            s0 = _mm512_fmadd_ps(_mm512_cvtph_ps(_mm256_load_si256((const __m256i *) (m0 + c))),
                                 x0, s0);
            s1 = _mm512_fmadd_ps(_mm512_cvtph_ps(_mm256_load_si256((const __m256i *) (m1 + c))),
                                 x0, s1);
            s2 = _mm512_fmadd_ps(_mm512_cvtph_ps(_mm256_load_si256((const __m256i *) (m2 + c))),
                                 x0, s2);
            s3 = _mm512_fmadd_ps(_mm512_cvtph_ps(_mm256_load_si256((const __m256i *) (m3 + c))),
                                 x0, s3);
        }
        ga->y[r + 0] = ga->row_scale[r + 0] * _mm512_reduce_add_ps(s0);
        ga->y[r + 1] = ga->row_scale[r + 1] * _mm512_reduce_add_ps(s1);
        ga->y[r + 2] = ga->row_scale[r + 2] * _mm512_reduce_add_ps(s2);
        ga->y[r + 3] = ga->row_scale[r + 3] * _mm512_reduce_add_ps(s3);
    }
    for (; r < r1; r++)
    {
        const uint16_t *row = ga->mat_f16 + (size_t) r * (size_t) nc;
        __m512          s0  = _mm512_setzero_ps();
        for (int c = 0; c < nc; c += 16)
        {
            s0 = _mm512_fmadd_ps(_mm512_cvtph_ps(_mm256_load_si256((const __m256i *) (row + c))),
                                 _mm512_load_ps(xv + c), s0);
        }
        ga->y[r] = ga->row_scale[r] * _mm512_reduce_add_ps(s0);
    }
}
#endif /* __AVX512F__ */

#if defined(__AVX512F__) && defined(__AVX512BF16__)
typedef struct
{
    const uint16_t *mat_bf16;
    const uint16_t *x_bf16;
    float          *y;
    int             n_rows;
    int             n_cols_pad;
} pywfs_gemv_bf16_arg_t;

static void pywfs_gemv_bf16_task(int tid, int nth, void *varg)
{
    pywfs_gemv_bf16_arg_t *ga = (pywfs_gemv_bf16_arg_t *) varg;
    const int              r0 = (tid * ga->n_rows) / nth;
    const int              r1 = ((tid + 1) * ga->n_rows) / nth;
    const int              nc = ga->n_cols_pad;
    const uint16_t        *xv = ga->x_bf16;
    int                    r  = r0;
    for (; r + 4 <= r1; r += 4)
    {
        const uint16_t *m0 = ga->mat_bf16 + (size_t) (r + 0) * (size_t) nc;
        const uint16_t *m1 = ga->mat_bf16 + (size_t) (r + 1) * (size_t) nc;
        const uint16_t *m2 = ga->mat_bf16 + (size_t) (r + 2) * (size_t) nc;
        const uint16_t *m3 = ga->mat_bf16 + (size_t) (r + 3) * (size_t) nc;
        __m512          s0 = _mm512_setzero_ps();
        __m512          s1 = _mm512_setzero_ps();
        __m512          s2 = _mm512_setzero_ps();
        __m512          s3 = _mm512_setzero_ps();
        for (int c = 0; c < nc; c += 32)
        {
            __m512bh x0 = (__m512bh) _mm512_load_si512((const void *) (xv + c));
            s0 = _mm512_dpbf16_ps(s0, (__m512bh) _mm512_load_si512((const void *) (m0 + c)), x0);
            s1 = _mm512_dpbf16_ps(s1, (__m512bh) _mm512_load_si512((const void *) (m1 + c)), x0);
            s2 = _mm512_dpbf16_ps(s2, (__m512bh) _mm512_load_si512((const void *) (m2 + c)), x0);
            s3 = _mm512_dpbf16_ps(s3, (__m512bh) _mm512_load_si512((const void *) (m3 + c)), x0);
        }
        ga->y[r + 0] = _mm512_reduce_add_ps(s0);
        ga->y[r + 1] = _mm512_reduce_add_ps(s1);
        ga->y[r + 2] = _mm512_reduce_add_ps(s2);
        ga->y[r + 3] = _mm512_reduce_add_ps(s3);
    }
    for (; r < r1; r++)
    {
        const uint16_t *row = ga->mat_bf16 + (size_t) r * (size_t) nc;
        __m512          s0  = _mm512_setzero_ps();
        for (int c = 0; c < nc; c += 32)
        {
            __m512bh a0 = (__m512bh) _mm512_load_si512((const void *) (row + c));
            __m512bh x0 = (__m512bh) _mm512_load_si512((const void *) (xv + c));
            s0          = _mm512_dpbf16_ps(s0, a0, x0);
        }
        ga->y[r] = _mm512_reduce_add_ps(s0);
    }
}
#endif /* __AVX512F__ && __AVX512BF16__ */

typedef struct
{
    const float *m2p;
    const float *dc;
    const float *phi_prev;
    float       *phi_out;
    float        gamma;
    int          n_modes;
    int          n_pup;
    int          n_pup_pad;
} pywfs_hot_arg_t;

static void pywfs_hot_synth_task(int tid, int nth, void *varg)
{
    pywfs_hot_arg_t *ha    = (pywfs_hot_arg_t *) varg;
    const int        n_vec = ha->n_pup_pad / 16;
    const int        v0    = (tid * n_vec) / nth;
    const int        v1    = ((tid + 1) * n_vec) / nth;
    const int        c0    = v0 * 16;
    const int        c1    = v1 * 16;
    if (c0 >= c1)
    {
        return;
    }
#if defined(__AVX512F__)
    /* Register-tiled 64-float blocks: load phi_prev once, accumulate all active modes in ZMM,
     * store phi_out once (eliminates repeated phi_out load/store round-trips). */
    const __m512 vg = _mm512_set1_ps(ha->gamma);
    int          c  = c0;
    for (; c + 64 <= c1; c += 64)
    {
        __m512 a0 = _mm512_mul_ps(vg, _mm512_load_ps(ha->phi_prev + c + 0));
        __m512 a1 = _mm512_mul_ps(vg, _mm512_load_ps(ha->phi_prev + c + 16));
        __m512 a2 = _mm512_mul_ps(vg, _mm512_load_ps(ha->phi_prev + c + 32));
        __m512 a3 = _mm512_mul_ps(vg, _mm512_load_ps(ha->phi_prev + c + 48));
        for (int m = 0; m < ha->n_modes; m++)
        {
            float dcm = ha->dc[m];
            if (fabsf(dcm) < 1e-7f)
            {
                continue;
            }
            const __m512 vc  = _mm512_set1_ps(dcm);
            const float *row = ha->m2p + (size_t) m * (size_t) ha->n_pup_pad + c;
            a0               = _mm512_fmadd_ps(vc, _mm512_load_ps(row + 0), a0);
            a1               = _mm512_fmadd_ps(vc, _mm512_load_ps(row + 16), a1);
            a2               = _mm512_fmadd_ps(vc, _mm512_load_ps(row + 32), a2);
            a3               = _mm512_fmadd_ps(vc, _mm512_load_ps(row + 48), a3);
        }
        _mm512_store_ps(ha->phi_out + c + 0, a0);
        _mm512_store_ps(ha->phi_out + c + 16, a1);
        _mm512_store_ps(ha->phi_out + c + 32, a2);
        _mm512_store_ps(ha->phi_out + c + 48, a3);
    }
    for (; c < c1; c += 16)
    {
        __m512 a0 = _mm512_mul_ps(vg, _mm512_load_ps(ha->phi_prev + c));
        for (int m = 0; m < ha->n_modes; m++)
        {
            float dcm = ha->dc[m];
            if (fabsf(dcm) < 1e-7f)
            {
                continue;
            }
            const float *row = ha->m2p + (size_t) m * (size_t) ha->n_pup_pad + c;
            a0               = _mm512_fmadd_ps(_mm512_set1_ps(dcm), _mm512_load_ps(row), a0);
        }
        _mm512_store_ps(ha->phi_out + c, a0);
    }
#else
    for (int c = c0; c < c1; c++)
    {
        ha->phi_out[c] = ha->gamma * ha->phi_prev[c];
    }
    for (int m = 0; m < ha->n_modes; m++)
    {
        float dcm = ha->dc[m];
        if (fabsf(dcm) < 1e-7f)
        {
            continue;
        }
        const float *row = ha->m2p + (size_t) m * (size_t) ha->n_pup_pad;
        for (int c = c0; c < c1; c++)
        {
            ha->phi_out[c] += dcm * row[c];
        }
    }
#endif
}

static inline void pywfs_ring_interp(
    const float *ring,
    uint64_t     cnt,
    int          n_mode,
    float        lat_fr,
    float       *out)
{
    if (cnt == 0u)
    {
        memset(out, 0, (size_t) n_mode * sizeof(float));
        return;
    }
    float d = lat_fr;
    if (d < 0.0f) d = 0.0f;
    if (d > (float) (PYWFS_FFT_RING_LEN - 2)) d = (float) (PYWFS_FFT_RING_LEN - 2);
    int          d0    = (int) floorf(d);
    float        frac  = d - (float) d0;
    int          max_d = (cnt > (uint64_t) PYWFS_FFT_RING_LEN) ? (PYWFS_FFT_RING_LEN - 1)
                                                               : (int) (cnt - 1u);
    int          i0    = (d0 <= max_d) ? d0 : max_d;
    int          i1    = (d0 + 1 <= max_d) ? (d0 + 1) : max_d;
    int          s0    = (int) ((cnt - 1u - (uint64_t) i0) % PYWFS_FFT_RING_LEN);
    int          s1    = (int) ((cnt - 1u - (uint64_t) i1) % PYWFS_FFT_RING_LEN);
    const float *r0    = ring + (size_t) s0 * (size_t) n_mode;
    const float *r1    = ring + (size_t) s1 * (size_t) n_mode;
    float        w0    = 1.0f - frac;
    for (int m = 0; m < n_mode; m++)
    {
        out[m] = w0 * r0[m] + frac * r1[m];
    }
}

/* ============================================================================
 * 4b. Null-Space Spectral Regularizer (R_null = B^T B) & Optional Faint R_mod
 * ============================================================================ */

static int pywfs_ctx_init_rnull(
    pywfs_fft_ctx_t *ctx,
    const float     *b_raw,       /* [n_null * n_pup] row-major */
    int              n_null,
    const float     *q_raw,       /* [n_mode * n_pup] row-major (optional, for faint R_mod) */
    const float     *rdiag_raw,   /* [n_pup] exact diag(N_perp L N_perp) */
    const float     *mfish_q_raw, /* [n_mode] unit-flux diag(H_Q) (optional) */
    const float     *mnvar_q_raw, /* [n_mode] unit-flux diag(H_Q^-1) (optional) */
    const float     *mnvar_m_raw, /* [n_mode] unit-flux output DM-mode noise var (optional) */
    int              nthreads)
{
    if (ctx == NULL || b_raw == NULL || rdiag_raw == NULL || n_null <= 0 || ctx->fine.n_pup <= 0)
    {
        return -1;
    }
    pywfs_rnull_t *rn  = &ctx->rnull;
    memset(rn, 0, sizeof(*rn));

    const int np  = ctx->fine.n_pup;
    const int npp = ctx->fine.n_pup_pad; /* multiple of 32 */
    const int nm  = ctx->n_mode;
    const int nmp = (nm + 31) & ~31;
    const int nk  = n_null;
    const int nkp = (nk + 31) & ~31;

    rn->n_pup      = np;
    rn->n_pup_pad  = npp;
    rn->n_mode     = nm;
    rn->n_mode_pad = nmp;
    rn->n_null     = nk;
    rn->n_null_pad = nkp;

    rn->B_f32      = (float *) pywfs_aligned_calloc((size_t) nk * (size_t) npp, sizeof(float));
    rn->rnull_diag = (float *) pywfs_aligned_calloc((size_t) npp, sizeof(float));
    rn->mode_fish_q = (float *) pywfs_aligned_calloc((size_t) (nmp > 0 ? nmp : 32), sizeof(float));
    rn->mode_nvar_q = (float *) pywfs_aligned_calloc((size_t) (nmp > 0 ? nmp : 32), sizeof(float));
    rn->mode_nvar_m = (float *) pywfs_aligned_calloc((size_t) (nmp > 0 ? nmp : 32), sizeof(float));
    if (!rn->B_f32 || !rn->rnull_diag || !rn->mode_fish_q || !rn->mode_nvar_q || !rn->mode_nvar_m)
    {
        return -1;
    }

    for (int k = 0; k < nk; k++)
    {
        memcpy(rn->B_f32 + (size_t) k * (size_t) npp, b_raw + (size_t) k * (size_t) np,
               (size_t) np * sizeof(float));
    }
    memcpy(rn->rnull_diag, rdiag_raw, (size_t) np * sizeof(float));

    if (q_raw != NULL && nm > 0)
    {
        rn->Q_f32 = (float *) pywfs_aligned_calloc((size_t) nm * (size_t) npp, sizeof(float));
        if (rn->Q_f32 != NULL)
        {
            for (int m = 0; m < nm; m++)
            {
                memcpy(rn->Q_f32 + (size_t) m * (size_t) npp, q_raw + (size_t) m * (size_t) np,
                       (size_t) np * sizeof(float));
            }
        }
    }

    double sum_vq = 0.0;
    for (int m = 0; m < nm; m++)
    {
        float fq = (mfish_q_raw != NULL && mfish_q_raw[m] > 1e-12f) ? mfish_q_raw[m] : 1.0f;
        float vq = (mnvar_q_raw != NULL && mnvar_q_raw[m] > 0.0f) ? mnvar_q_raw[m] : (1.0f / fq);
        float vm = (mnvar_m_raw != NULL && mnvar_m_raw[m] > 0.0f) ? mnvar_m_raw[m] : vq;
        rn->mode_fish_q[m] = fq;
        rn->mode_nvar_q[m] = vq;
        rn->mode_nvar_m[m] = vm;
        sum_vq += (double) vq;
    }
    rn->sum_nvar_q = (float) (sum_vq / (double) (np > 0 ? np : 1));
    rn->n_det_lit  = 4.0f * (float) np;
    if (ctx->fine.has_i_inc && ctx->fine.i_inc_col != NULL)
    {
        /* Effective lit detector pixels: 1 / sum(i_inc^2) (exact participation ratio!) */
        double s2 = 0.0;
        for (int sx = 0; sx < ctx->fine.n_strips; sx++)
        {
            int x0 = sx * 16;
            for (int y = 0; y < ctx->fine.N; y++)
            {
                const float *row = ctx->fine.i_inc_col + ((size_t) sx * (size_t) ctx->fine.N + (size_t) y) * 16u;
                for (int lx = 0; lx < 16 && x0 + lx < ctx->fine.N; lx++)
                {
                    double v = (double) row[lx];
                    s2 += v * v;
                }
            }
        }
        if (s2 > 1e-9)
        {
            rn->n_det_lit = (float) (1.0 / s2);
        }
    }

#if defined(__AVX512F__)
    /* Single-matrix row-scaled FP16 table for L2/L1-tiled 1P-FP16 kernel (8.1e-4 nullity, ~1e-8 sym) */
    rn->B_f16    = (uint16_t *) pywfs_aligned_calloc((size_t) nk * (size_t) npp, sizeof(uint16_t));
    rn->B_f16_sc = (float *) pywfs_aligned_calloc((size_t) nkp, sizeof(float));
    if (rn->B_f16 != NULL && rn->B_f16_sc != NULL)
    {
        for (int k = 0; k < nk; k++)
        {
            const float *src = rn->B_f32 + (size_t) k * (size_t) npp;
            uint16_t    *dst = rn->B_f16 + (size_t) k * (size_t) npp;
            float        mx  = 0.0f;
            for (int p = 0; p < np; p++)
            {
                float a = fabsf(src[p]);
                if (a > mx) mx = a;
            }
            float  s   = (mx > 1e-12f) ? (mx * (1.0f / 16384.0f)) : 1.0f;
            __m512 vis = _mm512_set1_ps(1.0f / s);
            rn->B_f16_sc[k] = s;
            for (int c = 0; c < npp; c += 16)
            {
                __m256i h = _mm512_cvtps_ph(_mm512_mul_ps(_mm512_load_ps(src + c), vis),
                                            _MM_FROUND_TO_NEAREST_INT | _MM_FROUND_NO_EXC);
                _mm256_store_si256((__m256i *) (dst + c), h);
            }
        }
    }

    /* Optional 2G-FP16 transpose ONLY when multi-CCD (nth>=12) & mid-size grid (140<=N<=192) */
    if (nthreads >= 12 && ctx->fine.N >= 140 && ctx->fine.N <= 192)
    {
        rn->Bt_f16    = (uint16_t *) pywfs_aligned_calloc((size_t) np * (size_t) nkp, sizeof(uint16_t));
        rn->Bt_f16_sc = (float *) pywfs_aligned_calloc((size_t) npp, sizeof(float));
        float *tmp    = (float *) pywfs_aligned_calloc((size_t) nkp, sizeof(float));
        if (rn->Bt_f16 != NULL && rn->Bt_f16_sc != NULL && tmp != NULL)
        {
            for (int p = 0; p < np; p++)
            {
                float mx = 0.0f;
                for (int k = 0; k < nk; k++)
                {
                    float v = rn->B_f32[(size_t) k * (size_t) npp + (size_t) p];
                    tmp[k]  = v;
                    float a = fabsf(v);
                    if (a > mx) mx = a;
                }
                for (int k = nk; k < nkp; k++) tmp[k] = 0.0f;
                float  s   = (mx > 1e-12f) ? (mx * (1.0f / 16384.0f)) : 1.0f;
                __m512 vis = _mm512_set1_ps(1.0f / s);
                rn->Bt_f16_sc[p] = s;
                uint16_t *dst    = rn->Bt_f16 + (size_t) p * (size_t) nkp;
                for (int c = 0; c < nkp; c += 16)
                {
                    __m256i h = _mm512_cvtps_ph(_mm512_mul_ps(_mm512_load_ps(tmp + c), vis),
                                                _MM_FROUND_TO_NEAREST_INT | _MM_FROUND_NO_EXC);
                    _mm256_store_si256((__m256i *) (dst + c), h);
                }
            }
        }
        free(tmp);
    }

    if (rn->Q_f32 != NULL && nm > 0)
    {
        rn->Q_f16    = (uint16_t *) pywfs_aligned_calloc((size_t) nm * (size_t) npp, sizeof(uint16_t));
        rn->Q_f16_sc = (float *) pywfs_aligned_calloc((size_t) nmp, sizeof(float));
        if (rn->Q_f16 != NULL && rn->Q_f16_sc != NULL)
        {
            for (int m = 0; m < nm; m++)
            {
                const float *src = rn->Q_f32 + (size_t) m * (size_t) npp;
                uint16_t    *dst = rn->Q_f16 + (size_t) m * (size_t) npp;
                float        mx  = 0.0f;
                for (int p = 0; p < np; p++)
                {
                    float a = fabsf(src[p]);
                    if (a > mx) mx = a;
                }
                float  s   = (mx > 1e-12f) ? (mx * (1.0f / 16384.0f)) : 1.0f;
                __m512 vis = _mm512_set1_ps(1.0f / s);
                rn->Q_f16_sc[m] = s;
                for (int c = 0; c < npp; c += 16)
                {
                    __m256i h = _mm512_cvtps_ph(_mm512_mul_ps(_mm512_load_ps(src + c), vis),
                                                _MM_FROUND_TO_NEAREST_INT | _MM_FROUND_NO_EXC);
                    _mm256_store_si256((__m256i *) (dst + c), h);
                }
            }
        }
    }
#else
    (void) nthreads;
#endif

    rn->v_comp  = (float *) pywfs_aligned_calloc((size_t) npp, sizeof(float));
    rn->w_comp  = (float *) pywfs_aligned_calloc((size_t) npp, sizeof(float));
    rn->y_null  = (float *) pywfs_aligned_calloc((size_t) nkp, sizeof(float));
    rn->c_mode  = (float *) pywfs_aligned_calloc((size_t) (nmp > 0 ? nmp : 32), sizeof(float));
    rn->local_w = (float *) pywfs_aligned_calloc((size_t) PYWFS_FFT_MAX_THREADS * (size_t) npp,
                                                 sizeof(float));
    rn->ws_tmp  = (float *) pywfs_aligned_calloc((size_t) npp, sizeof(float));
    rn->phi_ema = (float *) pywfs_aligned_calloc((size_t) npp, sizeof(float));
    rn->lam_mod = (float *) pywfs_aligned_calloc((size_t) (nmp > 0 ? nmp : 32), sizeof(float));
    rn->recgain = (float *) pywfs_aligned_calloc((size_t) (nmp > 0 ? nmp : 32), sizeof(float));
    rn->recvar  = (float *) pywfs_aligned_calloc((size_t) (nmp > 0 ? nmp : 32), sizeof(float));
    for (int m = 0; m < nm; m++)
    {
        rn->recgain[m] = 1.0f;
        rn->recvar[m]  = 0.0f;
    }

    rn->active = 1;
    return 0;
}

static void pywfs_ctx_free_rnull(pywfs_fft_ctx_t *ctx)
{
    if (ctx == NULL) return;
    pywfs_rnull_t *rn = &ctx->rnull;
    free(rn->B_f32);
    free(rn->B_f16);
    free(rn->B_f16_sc);
    free(rn->Bt_f16);
    free(rn->Bt_f16_sc);
    free(rn->Q_f32);
    free(rn->Q_f16);
    free(rn->Q_f16_sc);
    free(rn->rnull_diag);
    free(rn->mode_fish_q);
    free(rn->mode_nvar_q);
    free(rn->mode_nvar_m);
    free(rn->v_comp);
    free(rn->w_comp);
    free(rn->y_null);
    free(rn->c_mode);
    free(rn->local_w);
    free(rn->ws_tmp);
    free(rn->phi_ema);
    free(rn->lam_mod);
    free(rn->recgain);
    free(rn->recvar);
    memset(rn, 0, sizeof(*rn));
}

typedef struct
{
    const pywfs_rnull_t *rn;
    const float         *w_row; /* NULL -> uniform 1.0 (B_null), non-NULL -> lam_mod (Q_dm) */
    int                  use_q;
} pywfs_rnull_1p_arg_t;

#if defined(__AVX512F__)
/* Single-pass L2/L1-tiled rank-1 fused B^T (W * (B v)) in FP16 + per-row scale:
 *   - Uses ONE matrix (2x less L3/DRAM traffic than 2G, 4x less than 4G)
 *   - Machine-precision CG symmetry (~1e-8) since identical quantized row is used for dot & axpy
 *   - 4-ZMM column-tiled register accumulation holds 64 floats across B_BLK=32 rows */
static void pywfs_rnull_1p_fp16_tiled_task(int tid, int nth, void *varg)
{
    const pywfs_rnull_1p_arg_t *arg = (const pywfs_rnull_1p_arg_t *) varg;
    const pywfs_rnull_t        *rn  = arg->rn;
    const int                   npp = rn->n_pup_pad;
    const int                   nr  = arg->use_q ? rn->n_mode : rn->n_null;
    const uint16_t             *mat = arg->use_q ? rn->Q_f16 : rn->B_f16;
    const float                *sc  = arg->use_q ? rn->Q_f16_sc : rn->B_f16_sc;
    const float                *wr  = arg->w_row;
    const int                   k0  = (tid * nr) / nth;
    const int                   k1  = ((tid + 1) * nr) / nth;
    float                      *lw  = rn->local_w + (size_t) tid * (size_t) npp;
    memset(lw, 0, (size_t) npp * sizeof(float));
    const float *v = rn->v_comp;

    enum { B_BLK = 32 };
    float ys[B_BLK];

    for (int kb = k0; kb < k1; kb += B_BLK)
    {
        int ke = kb + B_BLK;
        if (ke > k1) ke = k1;
        int nb = ke - kb;

        /* Phase A: nb dot products with 4-row unrolling (v stays pinned in L1D) */
        int i = 0;
        for (; i + 3 < nb; i += 4)
        {
            int             k  = kb + i;
            const uint16_t *b0 = mat + (size_t) k * (size_t) npp;
            const uint16_t *b1 = b0 + npp;
            const uint16_t *b2 = b1 + npp;
            const uint16_t *b3 = b2 + npp;
            __m512          d0 = _mm512_setzero_ps(), d1 = _mm512_setzero_ps();
            __m512          d2 = _mm512_setzero_ps(), d3 = _mm512_setzero_ps();
            for (int c = 0; c < npp; c += 16)
            {
                __m512 vc = _mm512_load_ps(v + c);
                d0 = _mm512_fmadd_ps(_mm512_cvtph_ps(_mm256_load_si256((const __m256i *) (b0 + c))),
                                     vc, d0);
                d1 = _mm512_fmadd_ps(_mm512_cvtph_ps(_mm256_load_si256((const __m256i *) (b1 + c))),
                                     vc, d1);
                d2 = _mm512_fmadd_ps(_mm512_cvtph_ps(_mm256_load_si256((const __m256i *) (b2 + c))),
                                     vc, d2);
                d3 = _mm512_fmadd_ps(_mm512_cvtph_ps(_mm256_load_si256((const __m256i *) (b3 + c))),
                                     vc, d3);
            }
            float w0  = wr ? wr[k]     : 1.0f;
            float w1  = wr ? wr[k + 1] : 1.0f;
            float w2  = wr ? wr[k + 2] : 1.0f;
            float w3  = wr ? wr[k + 3] : 1.0f;
            ys[i]     = _mm512_reduce_add_ps(d0) * (sc[k]     * sc[k]     * w0);
            ys[i + 1] = _mm512_reduce_add_ps(d1) * (sc[k + 1] * sc[k + 1] * w1);
            ys[i + 2] = _mm512_reduce_add_ps(d2) * (sc[k + 2] * sc[k + 2] * w2);
            ys[i + 3] = _mm512_reduce_add_ps(d3) * (sc[k + 3] * sc[k + 3] * w3);
        }
        for (; i < nb; i++)
        {
            int             k  = kb + i;
            const uint16_t *b0 = mat + (size_t) k * (size_t) npp;
            __m512          d0 = _mm512_setzero_ps();
            for (int c = 0; c < npp; c += 16)
            {
                d0 = _mm512_fmadd_ps(_mm512_cvtph_ps(_mm256_load_si256((const __m256i *) (b0 + c))),
                                     _mm512_load_ps(v + c), d0);
            }
            float w0 = wr ? wr[k] : 1.0f;
            ys[i]    = _mm512_reduce_add_ps(d0) * (sc[k] * sc[k] * w0);
        }

        /* Phase B: 4-ZMM column-tiled register accumulation across all nb rows */
        int c = 0;
        for (; c + 63 < npp; c += 64)
        {
            __m512          w0 = _mm512_load_ps(lw + c);
            __m512          w1 = _mm512_load_ps(lw + c + 16);
            __m512          w2 = _mm512_load_ps(lw + c + 32);
            __m512          w3 = _mm512_load_ps(lw + c + 48);
            const uint16_t *br = mat + (size_t) kb * (size_t) npp + c;
            for (int r = 0; r < nb; r++, br += npp)
            {
                __m512 yr = _mm512_set1_ps(ys[r]);
                w0 = _mm512_fmadd_ps(yr, _mm512_cvtph_ps(_mm256_load_si256((const __m256i *) (br))),
                                     w0);
                w1 = _mm512_fmadd_ps(
                    yr, _mm512_cvtph_ps(_mm256_load_si256((const __m256i *) (br + 16))), w1);
                w2 = _mm512_fmadd_ps(
                    yr, _mm512_cvtph_ps(_mm256_load_si256((const __m256i *) (br + 32))), w2);
                w3 = _mm512_fmadd_ps(
                    yr, _mm512_cvtph_ps(_mm256_load_si256((const __m256i *) (br + 48))), w3);
            }
            _mm512_store_ps(lw + c, w0);
            _mm512_store_ps(lw + c + 16, w1);
            _mm512_store_ps(lw + c + 32, w2);
            _mm512_store_ps(lw + c + 48, w3);
        }
        for (; c < npp; c += 16)
        {
            __m512          w0 = _mm512_load_ps(lw + c);
            const uint16_t *br = mat + (size_t) kb * (size_t) npp + c;
            for (int r = 0; r < nb; r++, br += npp)
            {
                w0 = _mm512_fmadd_ps(_mm512_set1_ps(ys[r]),
                                     _mm512_cvtph_ps(_mm256_load_si256((const __m256i *) br)), w0);
            }
            _mm512_store_ps(lw + c, w0);
        }
    }
}
#endif /* __AVX512F__ */

/* Portable FP32 single-pass tiled kernel (exact symmetry ~1e-8 on all CPUs / gemv_prec==0) */
static void pywfs_rnull_1p_fp32_task(int tid, int nth, void *varg)
{
    const pywfs_rnull_1p_arg_t *arg = (const pywfs_rnull_1p_arg_t *) varg;
    const pywfs_rnull_t        *rn  = arg->rn;
    const int                   npp = rn->n_pup_pad;
    const int                   nr  = arg->use_q ? rn->n_mode : rn->n_null;
    const float                *mat = arg->use_q ? rn->Q_f32 : rn->B_f32;
    const float                *wr  = arg->w_row;
    const int                   k0  = (tid * nr) / nth;
    const int                   k1  = ((tid + 1) * nr) / nth;
    float                      *lw  = rn->local_w + (size_t) tid * (size_t) npp;
    memset(lw, 0, (size_t) npp * sizeof(float));
    const float *v = rn->v_comp;

    for (int k = k0; k < k1; k++)
    {
        const float *br  = mat + (size_t) k * (size_t) npp;
        float        w   = wr ? wr[k] : 1.0f;
        if (w == 0.0f) continue;
        float dot = 0.0f;
#if defined(__AVX512F__)
        __m512 vd = _mm512_setzero_ps();
        for (int c = 0; c < npp; c += 16)
        {
            vd = _mm512_fmadd_ps(_mm512_load_ps(br + c), _mm512_load_ps(v + c), vd);
        }
        dot = _mm512_reduce_add_ps(vd) * w;
        __m512 vy = _mm512_set1_ps(dot);
        for (int c = 0; c < npp; c += 16)
        {
            _mm512_store_ps(lw + c, _mm512_fmadd_ps(vy, _mm512_load_ps(br + c), _mm512_load_ps(lw + c)));
        }
#else
        for (int c = 0; c < rn->n_pup; c++) dot += br[c] * v[c];
        dot *= w;
        for (int c = 0; c < rn->n_pup; c++) lw[c] += dot * br[c];
#endif
    }
}

/* Compute rn->w_comp = lam_null * (B^T B v) + lam_l2 * v + (lam_mod ? Q^T (lam_mod * (Q v)) : 0) */
static void pywfs_rnull_eval_compact(
    pywfs_fft_pool_t    *pool,
    int                  nth,
    int                  gemv_prec,
    const pywfs_rnull_t *rn,
    float                lam_null,
    float                lam_l2,
    const float         *lam_mod)
{
    const int np  = rn->n_pup;
    const int npp = rn->n_pup_pad;
    if (nth < 1) nth = 1;
    if (nth > PYWFS_FFT_MAX_THREADS) nth = PYWFS_FFT_MAX_THREADS;

    if (lam_null > 0.0f)
    {
#if defined(__AVX512F__)
        if (gemv_prec >= 1 && nth >= 12 && rn->Bt_f16 != NULL && rn->B_f16 != NULL)
        {
            /* 2G-FP16 fast path across 2 CCDs (160x160 @ 16t -> 37.5 us) */
            pywfs_gemv_f16_arg_t g1 = { rn->B_f16, rn->B_f16_sc, rn->v_comp, rn->y_null,
                                        rn->n_null, npp };
            pywfs_pool_run(pool, nth, pywfs_gemv_f16_task, &g1);
            for (int k = rn->n_null; k < rn->n_null_pad; k++) rn->y_null[k] = 0.0f;
            pywfs_gemv_f16_arg_t g2 = { rn->Bt_f16, rn->Bt_f16_sc, rn->y_null, rn->w_comp,
                                        np, rn->n_null_pad };
            pywfs_pool_run(pool, nth, pywfs_gemv_f16_task, &g2);
        }
        else if (gemv_prec >= 1 && rn->B_f16 != NULL)
        {
            /* Default 1P-FP16-Tiled single-matrix kernel (15.3 us @ 120x120 8t, ~1e-8 symmetry) */
            pywfs_rnull_1p_arg_t a = { rn, NULL, 0 };
            pywfs_pool_run(pool, nth, pywfs_rnull_1p_fp16_tiled_task, &a);
            for (int c = 0; c < npp; c += 16)
            {
                __m512 s = _mm512_load_ps(rn->local_w + c);
                for (int t = 1; t < nth; t++)
                {
                    s = _mm512_add_ps(s, _mm512_load_ps(rn->local_w + (size_t) t * (size_t) npp + c));
                }
                _mm512_store_ps(rn->w_comp + c, s);
            }
        }
        else
#endif
        {
            pywfs_rnull_1p_arg_t a = { rn, NULL, 0 };
            pywfs_pool_run(pool, nth, pywfs_rnull_1p_fp32_task, &a);
            for (int c = 0; c < np; c++)
            {
                float s = rn->local_w[c];
                for (int t = 1; t < nth; t++)
                {
                    s += rn->local_w[(size_t) t * (size_t) npp + (size_t) c];
                }
                rn->w_comp[c] = s;
            }
        }
        for (int p = 0; p < np; p++)
        {
            rn->w_comp[p] = lam_null * rn->w_comp[p] + lam_l2 * rn->v_comp[p];
        }
    }
    else
    {
        for (int p = 0; p < np; p++)
        {
            rn->w_comp[p] = lam_l2 * rn->v_comp[p];
        }
    }

    /* Optional faint-star modal-aligned safety floor R_mod = Q^T diag(lam_mod) Q */
    if (lam_mod != NULL && rn->n_mode > 0 && (rn->Q_f16 != NULL || rn->Q_f32 != NULL))
    {
#if defined(__AVX512F__)
        if (gemv_prec >= 1 && rn->Q_f16 != NULL)
        {
            pywfs_rnull_1p_arg_t aq = { rn, lam_mod, 1 };
            pywfs_pool_run(pool, nth, pywfs_rnull_1p_fp16_tiled_task, &aq);
            for (int c = 0; c < npp; c += 16)
            {
                __m512 s = _mm512_load_ps(rn->w_comp + c);
                for (int t = 0; t < nth; t++)
                {
                    s = _mm512_add_ps(s, _mm512_load_ps(rn->local_w + (size_t) t * (size_t) npp + c));
                }
                _mm512_store_ps(rn->w_comp + c, s);
            }
        }
        else
#endif
        {
            pywfs_rnull_1p_arg_t aq = { rn, lam_mod, 1 };
            pywfs_pool_run(pool, nth, pywfs_rnull_1p_fp32_task, &aq);
            for (int c = 0; c < np; c++)
            {
                float s = rn->w_comp[c];
                for (int t = 0; t < nth; t++)
                {
                    s += rn->local_w[(size_t) t * (size_t) npp + (size_t) c];
                }
                rn->w_comp[c] = s;
            }
        }
    }
}

/* Sum total predicted detector intensity sum(I_hat) over valid N x N pixels (<1.5 us in AVX-512) */
static float pywfs_level_ihat_sum(const pywfs_fft_level_t *lv)
{
    const int N = lv->N;
    const int S = lv->n_strips;
    double    acc = 0.0;
#if defined(__AVX512F__)
    __m512 vs = _mm512_setzero_ps();
    for (int sx = 0; sx < S; sx++)
    {
        int          x0   = sx * 16;
        int          rem  = N - x0;
        __mmask16    msk  = (rem >= 16) ? (__mmask16) 0xFFFFu : (__mmask16) ((1u << rem) - 1u);
        const float *base = lv->I_hat + (size_t) sx * (size_t) N * 16u;
        for (int y = 0; y < N; y++)
        {
            vs = _mm512_add_ps(vs, _mm512_maskz_load_ps(msk, base + (size_t) y * 16u));
        }
    }
    acc = (double) _mm512_reduce_add_ps(vs);
#else
    for (int sx = 0; sx < S; sx++)
    {
        int x0 = sx * 16;
        for (int y = 0; y < N; y++)
        {
            const float *row = lv->I_hat + ((size_t) sx * (size_t) N + (size_t) y) * 16u;
            for (int lx = 0; lx < 16 && x0 + lx < N; lx++) acc += (double) row[lx];
        }
    }
#endif
    return (float) acc;
}

/* Branch-safe warm-start conditioning applied STRICTLY to phi_init (zero bias to objective J!):
 *   1. 2 passes of same-island local +-2*pi unwrap against 4-neighbor island mean
 *   2. n_jacobi gentle island-isolated Jacobi steps: phi <- (I - 0.15 * L_island)^k phi
 * Prevents +-2*pi wrap nucleation in unregularized DM subspace while preserving smooth >pi petals. */
static void pywfs_branch_safe_warmstart(
    const pywfs_fft_level_t *lv,
    float                   *phi,
    float                   *tmp,
    int                      n_jacobi)
{
    const int n_pup = lv->n_pup;
    if (n_pup <= 0) return;

    /* Same-island interior-outward BFS +-2*pi unwrap (fallback to local if no order) */
    if (lv->unwrap_ord != NULL)
    {
        pywfs_level_unwrap_compact(lv, phi);
    }
    else
    {
        for (int up = 0; up < 2; up++)
        {
            for (int p = 0; p < n_pup; p++)
            {
                int ncn = lv->nbr_cnt[p];
                if (ncn <= 0) continue;
                const int32_t *nb  = lv->nbr_idx + (size_t) p * PYWFS_FFT_MAX_NBR;
                float          avg = 0.0f;
                for (int k = 0; k < ncn; k++) avg += phi[nb[k]];
                avg /= (float) ncn;
                float d = phi[p] - avg;
                if (d > 3.14159265f || d < -3.14159265f)
                {
                    phi[p] -= 6.2831853f * roundf(d * 0.15915494f);
                }
            }
        }
    }

    /* Gentle simultaneous island-isolated Jacobi smoothing on phi_init ONLY */
    const float tau = (n_jacobi <= 2) ? 0.15f : 0.18f;
    for (int ji = 0; ji < n_jacobi; ji++)
    {
        for (int p = 0; p < n_pup; p++)
        {
            int ncn = lv->nbr_cnt[p];
            if (ncn <= 0)
            {
                tmp[p] = phi[p];
                continue;
            }
            const int32_t *nb  = lv->nbr_idx + (size_t) p * PYWFS_FFT_MAX_NBR;
            float          sum = 0.0f;
            for (int k = 0; k < ncn; k++) sum += phi[nb[k]];
            float lap = (float) ncn * phi[p] - sum;
            tmp[p]    = phi[p] - tau * lap;
        }
        memcpy(phi, tmp, (size_t) n_pup * sizeof(float));
    }
}

/* Compute optional proportional faint-star modal safety floor lam_mod[m], exact per-mode
 * transfer recgain[m] (= 1.0 when floor is inactive), and single-frame noise variance recvar[m].
 * Includes exact detector-floor + RON Fisher weighting eta_det = I_bar / (I_bar + floor + ron^2). */
static int pywfs_rnull_compute_modal_floor(
    pywfs_rnull_t *rn,
    float          flux,
    float          coh_s,
    float          ron_e,
    float          lam_l2,
    float          faint_noise_max_rad)
{
    const int   nm       = rn->n_mode;
    const float ron2     = ron_e * ron_e;
    const float floor_ph = 0.25f;
    const float i_bar    = flux / (rn->n_det_lit > 1.0f ? rn->n_det_lit : 1.0f);
    const float eta_sol  = i_bar / (i_bar + floor_ph + ron2 + 1e-6f);
    const float eta_phys = i_bar / (i_bar + ron2 + 1e-6f);
    const float c2       = (coh_s > 0.1f ? coh_s : 0.1f) * (coh_s > 0.1f ? coh_s : 0.1f);
    const float fc2_sol  = flux * c2 * eta_sol;
    const float fc2_phys = flux * c2 * eta_phys;

    double rms_unreg = (fc2_phys > 1e-6f) ? sqrt((double) rn->sum_nvar_q / (double) fc2_phys) : 0.0;
    float  beta      = 0.0f;
    int    floor_on  = 0;
    if (faint_noise_max_rad > 0.0f && rms_unreg > (double) faint_noise_max_rad)
    {
        beta = (float) (rms_unreg / (double) faint_noise_max_rad - 1.0);
        if (beta > 3.0f) beta = 3.0f; /* guarantees recgain >= 0.25 */
        if (beta > 1e-4f) floor_on = 1;
    }

    float inv_fc2 = 1.0f / (fc2_phys > 1e-6f ? fc2_phys : 1e-6f);
    for (int m = 0; m < nm; m++)
    {
        float fm_sol = fc2_sol * rn->mode_fish_q[m];
        float lm     = floor_on ? (beta * fm_sol) : 0.0f;
        rn->lam_mod[m] = lm;
        float denom    = fm_sol + lm + lam_l2;
        float hg       = (denom > 1e-9f) ? (fm_sol / denom) : 1.0f;
        if (!floor_on && hg > 0.995f) hg = 1.0f;
        if (hg < 0.25f) hg = 0.25f;
        if (hg > 1.0f) hg = 1.0f;
        rn->recgain[m] = hg;
        rn->recvar[m]  = rn->mode_nvar_m[m] * inv_fc2 * hg * hg;
    }
    return floor_on;
}

#if defined(__AVX512F__)
static void pywfs_rnull_solve_avx512_2d(
    pywfs_fft_pool_t  *pool,
    int                nth_fft,
    int                nth_rnull,
    int                gemv_prec,
    pywfs_fft_level_t *lv,
    pywfs_rnull_t     *rn,
    float              flux,
    float              ron_e,
    float              lam_null,
    float              lam_l2,
    const float       *lam_mod,
    int                n_gn,
    int                n_cg,
    int                reuse_first_fwd,
    int                use_alpha,
    int                fit_alpha_inner,
    float             *alpha_io,
    float             *chi2_out,
    int                solve_amp,
    int                skip_amp_iter0,
    float              lam_lap_amp,
    float              lam_l2_amp)
{
    const float ron2     = ron_e * ron_e;
    const float floor_ph = 0.25f;
    const int   n_pup    = lv->n_pup;
    const int   npp      = lv->n_pup_pad;
    const int   nc       = lv->n_chunks;
    float       alpha    = (alpha_io != NULL && use_alpha && lv->has_i_inc) ? *alpha_io : 0.0f;

    lv->ep_use_chi = solve_amp ? 1 : 0;

    if (reuse_first_fwd != 2)
    {
        memset(lv->phi_2d, 0, (size_t) lv->wf_size * sizeof(float));
        for (int p = 0; p < n_pup; p++) lv->phi_2d[lv->pup_2d_i[p]] = lv->phi[p];
        if (solve_amp)
        {
            memset(lv->chi_2d, 0, (size_t) lv->wf_size * sizeof(float));
            for (int p = 0; p < n_pup; p++) lv->chi_2d[lv->pup_2d_i[p]] = lv->chi[p];
        }
        if (reuse_first_fwd == 1)
        {
            pywfs_pool_run(pool, nth_fft, pywfs_build_ep_2d_task, lv);
        }
    }

    float lam_mod_avg = 0.0f;
    if (lam_mod != NULL && rn->n_mode > 0)
    {
        double s = 0.0;
        for (int m = 0; m < rn->n_mode; m++) s += (double) lam_mod[m];
        lam_mod_avg = (float) (s / (double) (n_pup > 0 ? n_pup : 1));
    }

    const __m512 z0     = _mm512_setzero_ps();
    const __m512 vhi12  = _mm512_set1_ps(12.0f);
    const __m512 vlo12  = _mm512_set1_ps(-12.0f);
    const __m512 vhi12c = _mm512_set1_ps(1.2f);
    const __m512 vlo12c = _mm512_set1_ps(-1.2f);

    for (int it = 0; it < n_gn; it++)
    {
        int do_amp      = (solve_amp && !(skip_amp_iter0 && it == 0));
        int need_fwd    = (it > 0 || !reuse_first_fwd);
        int need_ialpha = (use_alpha && fit_alpha_inner && lv->has_i_inc);
        int can_fuse_fg = (need_fwd && !need_ialpha);

        if (need_fwd)
        {
            pywfs_pool_run(pool, nth_fft, pywfs_build_ep_2d_task, lv);
        }
        if (can_fuse_fg)
        {
            pywfs_level_run_fused5_2d_amp(pool, nth_fft, lv, 0, flux, alpha, ron2, floor_ph, NULL,
                                          NULL, lv->g_2d, do_amp ? lv->gc_2d : NULL);
        }
        else
        {
            if (need_fwd)
            {
                pywfs_level_run_prop_ex(pool, nth_fft, lv, 0, 1, flux, alpha, ron2, floor_ph, NULL,
                                        NULL);
            }
            if (need_ialpha)
            {
                float amax = (it == 0 && !reuse_first_fwd) ? 0.75f : 0.85f;
                pywfs_level_update_alpha(lv, flux, ron2, floor_ph, amax, &alpha);
            }
            pywfs_level_run_prop_amp(pool, nth_fft, lv, 2, 1, flux, alpha, ron2, floor_ph, NULL,
                                     NULL, lv->g_2d, do_amp ? lv->gc_2d : NULL);
        }

        float coh_s      = 1.0f - alpha;
        float fish_scale = 2.0f * flux * coh_s * coh_s / (float) (n_pup > 0 ? n_pup : 1);

        /* Add R_null @ phi + lam_l2 * phi + optional R_mod @ phi to g_2d */
        for (int p = 0; p < n_pup; p++) rn->v_comp[p] = lv->phi_2d[lv->pup_2d_i[p]];
        for (int p = n_pup; p < npp; p++) rn->v_comp[p] = 0.0f;
        pywfs_rnull_eval_compact(pool, nth_rnull, gemv_prec, rn, lam_null, lam_l2, lam_mod);
        for (int p = 0; p < n_pup; p++)
        {
            int i2d = lv->pup_2d_i[p];
            lv->g_2d[i2d] += rn->w_comp[p];
            float a2 = solve_amp
                           ? (lv->Ep_re_2d[i2d] * lv->Ep_re_2d[i2d] +
                              lv->Ep_im_2d[i2d] * lv->Ep_im_2d[i2d])
                           : lv->amp2_2d[i2d];
            float diag = fish_scale * a2 + lam_null * rn->rnull_diag[p] + lam_l2 + lam_mod_avg;
            lv->inv_diag_2d[i2d] = 1.0f / (diag > 1e-4f ? diag : 1e-4f);
            if (do_amp)
            {
                float diagc = 2.0f * fish_scale * a2 + lam_lap_amp * lv->lap_deg[p] + lam_l2_amp;
                lv->inv_dchi_2d[i2d] = 1.0f / (diagc > 1e-4f ? diagc : 1e-4f);
            }
        }
        if (do_amp)
        {
            pywfs_reg2d_arg_t rca = { lv, pool, lv->chi_2d, lv->gc_2d, lam_lap_amp, lam_l2_amp };
            pywfs_pool_run(pool, nth_fft, pywfs_reg2d_and_dot_task, &rca);
        }

        /* Initialize CG vectors */
        __m512 vrz = z0;
        for (int ch = 0; ch < nc; ch++)
        {
            __mmask16 ma  = (__mmask16) lv->m_act[ch];
            int       off = ch * 16;
            if (!ma)
            {
                _mm512_store_ps(lv->d_2d + off, z0);
                _mm512_store_ps(lv->p_2d + off, z0);
                if (do_amp)
                {
                    _mm512_store_ps(lv->dc_2d + off, z0);
                    _mm512_store_ps(lv->pc_2d + off, z0);
                }
                continue;
            }
            __m512 rv = _mm512_maskz_sub_ps(ma, z0, _mm512_load_ps(lv->g_2d + off));
            __m512 zv = _mm512_mul_ps(_mm512_load_ps(lv->inv_diag_2d + off), rv);
            _mm512_store_ps(lv->d_2d + off, z0);
            _mm512_store_ps(lv->r_2d + off, rv);
            _mm512_store_ps(lv->z_2d + off, zv);
            _mm512_store_ps(lv->p_2d + off, zv);
            vrz = _mm512_fmadd_ps(rv, zv, vrz);
            if (do_amp)
            {
                __m512 rvc = _mm512_maskz_sub_ps(ma, z0, _mm512_load_ps(lv->gc_2d + off));
                __m512 zvc = _mm512_mul_ps(_mm512_load_ps(lv->inv_dchi_2d + off), rvc);
                _mm512_store_ps(lv->dc_2d + off, z0);
                _mm512_store_ps(lv->rc_2d + off, rvc);
                _mm512_store_ps(lv->zc_2d + off, zvc);
                _mm512_store_ps(lv->pc_2d + off, zvc);
                vrz = _mm512_fmadd_ps(rvc, zvc, vrz);
            }
        }
        double rz_old = (double) _mm512_reduce_add_ps(vrz);

        for (int cg = 0; cg < n_cg; cg++)
        {
            if (rz_old < 1e-20) break;

            pywfs_level_run_fused5_2d_amp(pool, nth_fft, lv, 1, flux, alpha, ron2, floor_ph,
                                          lv->p_2d, do_amp ? lv->pc_2d : NULL, lv->Ap_2d,
                                          do_amp ? lv->Apc_2d : NULL);

            for (int p = 0; p < n_pup; p++) rn->v_comp[p] = lv->p_2d[lv->pup_2d_i[p]];
            for (int p = n_pup; p < npp; p++) rn->v_comp[p] = 0.0f;
            pywfs_rnull_eval_compact(pool, nth_rnull, gemv_prec, rn, lam_null, lam_l2, lam_mod);

            double pAp = 0.0;
            for (int p = 0; p < n_pup; p++)
            {
                int   i2d      = lv->pup_2d_i[p];
                float ap       = lv->Ap_2d[i2d] + rn->w_comp[p];
                lv->Ap_2d[i2d] = ap;
                pAp += (double) rn->v_comp[p] * (double) ap;
            }
            if (do_amp)
            {
                pywfs_reg2d_arg_t rca = { lv, pool, lv->pc_2d, lv->Apc_2d, lam_lap_amp, lam_l2_amp };
                pywfs_pool_run(pool, nth_fft, pywfs_reg2d_and_dot_task, &rca);
                for (int t = 0; t < nth_fft; t++) pAp += pool->reduce_buf[t][0];
            }
            if (pAp <= 1e-20) break;

            __m512 va   = _mm512_set1_ps((float) (rz_old / pAp));
            __m512 vrz2 = z0;
            for (int ch = 0; ch < nc; ch++)
            {
                __mmask16 ma = (__mmask16) lv->m_act[ch];
                if (!ma) continue;
                int    off = ch * 16;
                __m512 pv  = _mm512_load_ps(lv->p_2d + off);
                _mm512_store_ps(lv->d_2d + off,
                                _mm512_fmadd_ps(va, pv, _mm512_load_ps(lv->d_2d + off)));
                __m512 rv = _mm512_fnmadd_ps(va, _mm512_load_ps(lv->Ap_2d + off),
                                             _mm512_load_ps(lv->r_2d + off));
                __m512 zv = _mm512_mul_ps(_mm512_load_ps(lv->inv_diag_2d + off), rv);
                _mm512_store_ps(lv->r_2d + off, rv);
                _mm512_store_ps(lv->z_2d + off, zv);
                vrz2 = _mm512_fmadd_ps(rv, zv, vrz2);
                if (do_amp)
                {
                    __m512 pvc = _mm512_load_ps(lv->pc_2d + off);
                    _mm512_store_ps(lv->dc_2d + off,
                                    _mm512_fmadd_ps(va, pvc, _mm512_load_ps(lv->dc_2d + off)));
                    __m512 rvc = _mm512_fnmadd_ps(va, _mm512_load_ps(lv->Apc_2d + off),
                                                  _mm512_load_ps(lv->rc_2d + off));
                    __m512 zvc = _mm512_mul_ps(_mm512_load_ps(lv->inv_dchi_2d + off), rvc);
                    _mm512_store_ps(lv->rc_2d + off, rvc);
                    _mm512_store_ps(lv->zc_2d + off, zvc);
                    vrz2 = _mm512_fmadd_ps(rvc, zvc, vrz2);
                }
            }
            double rz_new = (double) _mm512_reduce_add_ps(vrz2);
            if (rz_new < 1e-20) break;
            __m512 vb = _mm512_set1_ps((float) (rz_new / rz_old));
            for (int ch = 0; ch < nc; ch++)
            {
                __mmask16 ma = (__mmask16) lv->m_act[ch];
                if (!ma) continue;
                int off = ch * 16;
                _mm512_store_ps(lv->p_2d + off,
                                _mm512_fmadd_ps(vb, _mm512_load_ps(lv->p_2d + off),
                                                _mm512_load_ps(lv->z_2d + off)));
                if (do_amp)
                {
                    _mm512_store_ps(lv->pc_2d + off,
                                    _mm512_fmadd_ps(vb, _mm512_load_ps(lv->pc_2d + off),
                                                    _mm512_load_ps(lv->zc_2d + off)));
                }
            }
            rz_old = rz_new;
        }

        /* Damped step guard + NaN safety + clamp [-12, 12] + zero-mean piston removal */
        __m512 vn2  = z0;
        __m512 vnc2 = z0;
        for (int ch = 0; ch < nc; ch++)
        {
            __mmask16 ma = (__mmask16) lv->m_act[ch];
            if (!ma) continue;
            int       off = ch * 16;
            __m512    dv  = _mm512_load_ps(lv->d_2d + off);
            __m512    dz  = _mm512_sub_ps(dv, dv);
            __mmask16 ok  = _mm512_cmp_ps_mask(dz, dz, _CMP_EQ_OQ) & ma;
            dv            = _mm512_maskz_mov_ps(ok, dv);
            _mm512_store_ps(lv->d_2d + off, dv);
            vn2 = _mm512_fmadd_ps(dv, dv, vn2);
            if (do_amp)
            {
                __m512    dvc = _mm512_load_ps(lv->dc_2d + off);
                __m512    dzc = _mm512_sub_ps(dvc, dvc);
                __mmask16 okc = _mm512_cmp_ps_mask(dzc, dzc, _CMP_EQ_OQ) & ma;
                dvc           = _mm512_maskz_mov_ps(okc, dvc);
                _mm512_store_ps(lv->dc_2d + off, dvc);
                vnc2 = _mm512_fmadd_ps(dvc, dvc, vnc2);
            }
        }
        float        step_rms = (float) sqrt((double) _mm512_reduce_add_ps(vn2) /
                                             (double) (n_pup > 0 ? n_pup : 1));
        float        damp     = (step_rms > 1.5f) ? (1.5f / step_rms) : 1.0f;
        __m512       vdamp    = _mm512_set1_ps(damp);
        const __m512 vdhi     = _mm512_set1_ps(2.2f);
        const __m512 vdlo     = _mm512_set1_ps(-2.2f);
        __m512       vsum     = z0;
        for (int ch = 0; ch < nc; ch++)
        {
            __mmask16 ma = (__mmask16) lv->m_act[ch];
            if (!ma) continue;
            int    off = ch * 16;
            __m512 sd  = _mm512_mul_ps(vdamp, _mm512_load_ps(lv->d_2d + off));
            sd         = _mm512_min_ps(vdhi, _mm512_max_ps(vdlo, sd));
            __m512 nv  = _mm512_add_ps(sd, _mm512_load_ps(lv->phi_2d + off));
            nv         = _mm512_min_ps(vhi12, _mm512_max_ps(vlo12, nv));
            nv         = _mm512_maskz_mov_ps(ma, nv);
            _mm512_store_ps(lv->phi_2d + off, nv);
            vsum = _mm512_add_ps(vsum, nv);
        }
        __m512 vmp = _mm512_set1_ps(_mm512_reduce_add_ps(vsum) / (float) (n_pup > 0 ? n_pup : 1));
        for (int ch = 0; ch < nc; ch++)
        {
            __mmask16 ma = (__mmask16) lv->m_act[ch];
            if (!ma) continue;
            int off = ch * 16;
            _mm512_store_ps(lv->phi_2d + off,
                            _mm512_maskz_sub_ps(ma, _mm512_load_ps(lv->phi_2d + off), vmp));
        }
        pywfs_level_unwrap_2d(lv, lv->phi_2d);

        if (do_amp)
        {
            float  sc_rms = (float) sqrt((double) _mm512_reduce_add_ps(vnc2) /
                                         (double) (n_pup > 0 ? n_pup : 1));
            float  damp_c = (sc_rms > 0.4f) ? (0.4f / sc_rms) : 1.0f;
            __m512 vdampc = _mm512_set1_ps(damp_c);
            __m512 vtwo   = _mm512_set1_ps(2.0f);
            __m512 ve1    = z0;
            for (int ch = 0; ch < nc; ch++)
            {
                __mmask16 ma = (__mmask16) lv->m_act[ch];
                if (!ma) continue;
                int    off = ch * 16;
                __m512 nc_ = _mm512_fmadd_ps(vdampc, _mm512_load_ps(lv->dc_2d + off),
                                             _mm512_load_ps(lv->chi_2d + off));
                nc_        = _mm512_min_ps(vhi12c, _mm512_max_ps(vlo12c, nc_));
                nc_        = _mm512_maskz_mov_ps(ma, nc_);
                _mm512_store_ps(lv->chi_2d + off, nc_);
                __m512 e2c = pywfs_avx512_exp_ps(_mm512_mul_ps(vtwo, nc_));
                ve1        = _mm512_fmadd_ps(_mm512_maskz_load_ps(ma, lv->amp2_2d + off), e2c, ve1);
            }
            double e1   = (double) _mm512_reduce_add_ps(ve1);
            float  dchi = (e1 > 1e-12) ? (-0.5f * (float) log(e1 / lv->pup_amp2_sum)) : 0.0f;
            __m512 vdc  = _mm512_set1_ps(dchi);
            for (int ch = 0; ch < nc; ch++)
            {
                __mmask16 ma = (__mmask16) lv->m_act[ch];
                if (!ma) continue;
                int    off = ch * 16;
                __m512 nc_ = _mm512_add_ps(_mm512_load_ps(lv->chi_2d + off), vdc);
                nc_        = _mm512_min_ps(vhi12c, _mm512_max_ps(vlo12c, nc_));
                _mm512_store_ps(lv->chi_2d + off, _mm512_maskz_mov_ps(ma, nc_));
            }
        }
    }

    if (chi2_out != NULL)
    {
        pywfs_pool_run(pool, nth_fft, pywfs_build_ep_2d_task, lv);
        pywfs_level_run_prop_ex(pool, nth_fft, lv, 0, 1, flux, alpha, ron2, floor_ph, NULL, NULL);
        if (use_alpha && fit_alpha_inner && lv->has_i_inc)
        {
            pywfs_level_update_alpha(lv, flux, ron2, floor_ph, 0.85f, &alpha);
        }
        *chi2_out = pywfs_level_compute_chi2(lv, ron2, floor_ph);
    }

    for (int p = 0; p < n_pup; p++) lv->phi[p] = lv->phi_2d[lv->pup_2d_i[p]];
    for (int p = n_pup; p < npp; p++) lv->phi[p] = 0.0f;
    if (solve_amp)
    {
        for (int p = 0; p < n_pup; p++) lv->chi[p] = lv->chi_2d[lv->pup_2d_i[p]];
        for (int p = n_pup; p < npp; p++) lv->chi[p] = 0.0f;
    }
    if (alpha_io != NULL) *alpha_io = alpha;
}
#endif /* __AVX512F__ */

static void pywfs_rnull_solve_ex(
    pywfs_fft_pool_t  *pool,
    int                nth_fft,
    int                nth_rnull,
    int                gemv_prec,
    pywfs_fft_level_t *lv,
    pywfs_rnull_t     *rn,
    float              flux,
    float              ron_e,
    float              lam_null,
    float              lam_l2,
    const float       *lam_mod,
    int                n_gn,
    int                n_cg,
    int                reuse_first_fwd,
    int                use_alpha,
    int                fit_alpha_inner,
    float             *alpha_io,
    float             *chi2_out,
    int                solve_amp,
    int                skip_amp_iter0,
    float              lam_lap_amp,
    float              lam_l2_amp)
{
#if defined(__AVX512F__)
    if (!lv->use_fftw && lv->lap_is_4nbr)
    {
        pywfs_rnull_solve_avx512_2d(pool, nth_fft, nth_rnull, gemv_prec, lv, rn, flux, ron_e,
                                    lam_null, lam_l2, lam_mod, n_gn, n_cg, reuse_first_fwd,
                                    use_alpha, fit_alpha_inner, alpha_io, chi2_out, solve_amp,
                                    skip_amp_iter0, lam_lap_amp, lam_l2_amp);
        return;
    }
#endif
    /* Portable fallback (FFTW3F / non-AVX-512 CPUs) */
    const float ron2     = ron_e * ron_e;
    const float floor_ph = 0.25f;
    const int   n_pup    = lv->n_pup;
    const int   n_pad    = lv->n_pup_pad;
    float       alpha    = (alpha_io != NULL && use_alpha && lv->has_i_inc) ? *alpha_io : 0.0f;

    lv->ep_use_chi = solve_amp ? 1 : 0;

    float lam_mod_avg = 0.0f;
    if (lam_mod != NULL && rn->n_mode > 0)
    {
        double s = 0.0;
        for (int m = 0; m < rn->n_mode; m++) s += (double) lam_mod[m];
        lam_mod_avg = (float) (s / (double) (n_pup > 0 ? n_pup : 1));
    }

    for (int it = 0; it < n_gn; it++)
    {
        int do_amp = (solve_amp && !(skip_amp_iter0 && it == 0));
        if (it > 0 || !reuse_first_fwd)
        {
            pywfs_level_build_ep(lv);
            pywfs_level_run_prop(pool, nth_fft, lv, 0, flux, alpha, ron2, floor_ph, NULL, NULL);
        }
        if (use_alpha && fit_alpha_inner && lv->has_i_inc)
        {
            float amax = (it == 0 && !reuse_first_fwd) ? 0.75f : 0.85f;
            pywfs_level_update_alpha(lv, flux, ron2, floor_ph, amax, &alpha);
        }

        float coh_s      = 1.0f - alpha;
        float fish_scale = 2.0f * flux * coh_s * coh_s / (float) (n_pup > 0 ? n_pup : 1);
        for (int p = 0; p < n_pup; p++)
        {
            float a2 = solve_amp ? (lv->Ep_re[p] * lv->Ep_re[p] + lv->Ep_im[p] * lv->Ep_im[p])
                                 : lv->pup_amp2[p];
            float diag = fish_scale * a2 + lam_null * rn->rnull_diag[p] + lam_l2 + lam_mod_avg;
            lv->inv_diag[p] = 1.0f / (diag > 1e-4f ? diag : 1e-4f);
            if (do_amp)
            {
                float diagc = 2.0f * fish_scale * a2 + lam_lap_amp * lv->lap_deg[p] + lam_l2_amp;
                lv->inv_dchi[p] = 1.0f / (diagc > 1e-4f ? diagc : 1e-4f);
            }
        }

        pywfs_level_run_prop_amp(pool, nth_fft, lv, 2, 0, flux, alpha, ron2, floor_ph, NULL, NULL,
                                 lv->g_vec, do_amp ? lv->gc_vec : NULL);
        memcpy(rn->v_comp, lv->phi, (size_t) n_pup * sizeof(float));
        for (int p = n_pup; p < n_pad; p++) rn->v_comp[p] = 0.0f;
        pywfs_rnull_eval_compact(pool, nth_rnull, gemv_prec, rn, lam_null, lam_l2, lam_mod);
        for (int p = 0; p < n_pup; p++) lv->g_vec[p] += rn->w_comp[p];
        if (do_amp) pywfs_level_add_reg(lv, lv->chi, lv->gc_vec, lam_lap_amp, lam_l2_amp);

        double rz_old = 0.0;
        for (int p = 0; p < n_pup; p++)
        {
            float r      = -lv->g_vec[p];
            float z      = lv->inv_diag[p] * r;
            lv->d_vec[p] = 0.0f;
            lv->r_vec[p] = r;
            lv->z_vec[p] = z;
            lv->p_vec[p] = z;
            rz_old += (double) r * (double) z;
            if (do_amp)
            {
                float rc      = -lv->gc_vec[p];
                float zc      = lv->inv_dchi[p] * rc;
                lv->dc_vec[p] = 0.0f;
                lv->rc_vec[p] = rc;
                lv->zc_vec[p] = zc;
                lv->pc_vec[p] = zc;
                rz_old += (double) rc * (double) zc;
            }
        }
        for (int p = n_pup; p < n_pad; p++)
        {
            lv->d_vec[p] = 0.0f;
            lv->p_vec[p] = 0.0f;
            if (do_amp) { lv->dc_vec[p] = 0.0f; lv->pc_vec[p] = 0.0f; }
        }

        for (int cg = 0; cg < n_cg; cg++)
        {
            if (rz_old < 1e-20) break;
            pywfs_level_run_prop_amp(pool, nth_fft, lv, 1, 0, flux, alpha, ron2, floor_ph,
                                     lv->p_vec, do_amp ? lv->pc_vec : NULL, NULL, NULL);
            pywfs_level_run_prop_amp(pool, nth_fft, lv, 2, 0, flux, alpha, ron2, floor_ph, NULL,
                                     NULL, lv->Ap_vec, do_amp ? lv->Apc_vec : NULL);
            memcpy(rn->v_comp, lv->p_vec, (size_t) n_pup * sizeof(float));
            for (int p = n_pup; p < n_pad; p++) rn->v_comp[p] = 0.0f;
            pywfs_rnull_eval_compact(pool, nth_rnull, gemv_prec, rn, lam_null, lam_l2, lam_mod);
            for (int p = 0; p < n_pup; p++) lv->Ap_vec[p] += rn->w_comp[p];
            if (do_amp) pywfs_level_add_reg(lv, lv->pc_vec, lv->Apc_vec, lam_lap_amp, lam_l2_amp);

            double pAp = 0.0;
            for (int p = 0; p < n_pup; p++)
            {
                pAp += (double) lv->p_vec[p] * (double) lv->Ap_vec[p];
                if (do_amp) pAp += (double) lv->pc_vec[p] * (double) lv->Apc_vec[p];
            }
            if (pAp <= 1e-20) break;
            float  cg_a   = (float) (rz_old / pAp);
            double rz_new = 0.0;
            for (int p = 0; p < n_pup; p++)
            {
                lv->d_vec[p] += cg_a * lv->p_vec[p];
                float r       = lv->r_vec[p] - cg_a * lv->Ap_vec[p];
                float z       = lv->inv_diag[p] * r;
                lv->r_vec[p]  = r;
                lv->z_vec[p]  = z;
                rz_new += (double) r * (double) z;
                if (do_amp)
                {
                    lv->dc_vec[p] += cg_a * lv->pc_vec[p];
                    float rc       = lv->rc_vec[p] - cg_a * lv->Apc_vec[p];
                    float zc       = lv->inv_dchi[p] * rc;
                    lv->rc_vec[p]  = rc;
                    lv->zc_vec[p]  = zc;
                    rz_new += (double) rc * (double) zc;
                }
            }
            if (rz_new < 1e-20) break;
            float beta = (float) (rz_new / rz_old);
            for (int p = 0; p < n_pup; p++)
            {
                lv->p_vec[p] = lv->z_vec[p] + beta * lv->p_vec[p];
                if (do_amp) lv->pc_vec[p] = lv->zc_vec[p] + beta * lv->pc_vec[p];
            }
            rz_old = rz_new;
        }

        double step_n2 = 0.0, sc_n2 = 0.0;
        for (int p = 0; p < n_pup; p++)
        {
            float dp = lv->d_vec[p];
            if (!isfinite(dp)) dp = 0.0f;
            lv->d_vec[p] = dp;
            step_n2 += (double) dp * (double) dp;
            if (do_amp)
            {
                float dc = lv->dc_vec[p];
                if (!isfinite(dc)) dc = 0.0f;
                lv->dc_vec[p] = dc;
                sc_n2 += (double) dc * (double) dc;
            }
        }
        float  step_rms = (float) sqrt(step_n2 / (double) (n_pup > 0 ? n_pup : 1));
        float  damp     = (step_rms > 1.5f) ? (1.5f / step_rms) : 1.0f;
        double mean_ph  = 0.0;
        for (int p = 0; p < n_pup; p++)
        {
            float sd = damp * lv->d_vec[p];
            if (sd > 2.2f) sd = 2.2f;
            if (sd < -2.2f) sd = -2.2f;
            float v = lv->phi[p] + sd;
            if (v > 12.0f) v = 12.0f;
            if (v < -12.0f) v = -12.0f;
            lv->phi[p] = v;
            mean_ph += (double) v;
        }
        float mp = (float) (mean_ph / (double) (n_pup > 0 ? n_pup : 1));
        for (int p = 0; p < n_pup; p++) lv->phi[p] -= mp;
        pywfs_level_unwrap_compact(lv, lv->phi);
        for (int p = n_pup; p < n_pad; p++) lv->phi[p] = 0.0f;

        if (do_amp)
        {
            float  sc_rms = (float) sqrt(sc_n2 / (double) (n_pup > 0 ? n_pup : 1));
            float  damp_c = (sc_rms > 0.4f) ? (0.4f / sc_rms) : 1.0f;
            double e1     = 0.0;
            for (int p = 0; p < n_pup; p++)
            {
                float c = lv->chi[p] + damp_c * lv->dc_vec[p];
                if (c > 1.2f) c = 1.2f;
                if (c < -1.2f) c = -1.2f;
                lv->chi[p] = c;
                e1 += (double) lv->pup_amp2[p] * exp(2.0 * (double) c);
            }
            float dchi = (e1 > 1e-12) ? (-0.5f * (float) log(e1 / lv->pup_amp2_sum)) : 0.0f;
            for (int p = 0; p < n_pup; p++)
            {
                float c = lv->chi[p] + dchi;
                if (c > 1.2f) c = 1.2f;
                if (c < -1.2f) c = -1.2f;
                lv->chi[p] = c;
            }
            for (int p = n_pup; p < n_pad; p++) lv->chi[p] = 0.0f;
        }
    }

    if (chi2_out != NULL)
    {
        pywfs_level_build_ep(lv);
        pywfs_level_run_prop(pool, nth_fft, lv, 0, flux, alpha, ron2, floor_ph, NULL, NULL);
        if (use_alpha && fit_alpha_inner && lv->has_i_inc)
        {
            pywfs_level_update_alpha(lv, flux, ron2, floor_ph, 0.85f, &alpha);
        }
        *chi2_out = pywfs_level_compute_chi2(lv, ron2, floor_ph);
    }
    if (alpha_io != NULL) *alpha_io = alpha;
}

typedef struct
{
    int   hotstart_mode;  /* 0=cold TURBO, 1=PSOL DM, 2=EOF-guided, 3=pure temporal warm-start */
    int   reg_mode;       /* 0=legacy pixel Lap, 1=null-space R_null + optional R_mod */
    int   use_alpha;      /* 1=jointly estimate incoherent super-Nyquist halo alpha */
    int   flux_conserve;  /* 1=compensate focal-mask speckle spill to conserve detector flux */
    int   gemv_prec;      /* 0=FP32, 1=FP16+row-scale (default), 2=BF16 (AVX-512 BF16) */
    int   solve_amp;      /* 1=jointly solve log-amplitude scintillation chi with phase */
    float alpha_ema_rate; /* Causal EMA rate for alpha (1.0=instant per-frame, 0.04=smooth) */
    int   n_gn_c;
    int   n_cg_c;
    int   n_gn_f_cold;
    int   n_cg_f_cold;
    int   n_gn_rti;
    int   n_cg_rti;
    float lam_lap;
    float lam_null;            /* Null-space Laplacian weight (reg_mode=1, default 0.35) */
    float lam_l2;
    float faint_noise_max_rad; /* Optional faint-star modal floor threshold (0=off) */
    int   ws_jacobi;           /* Branch-safe warm-start Jacobi steps on phi_init (default 2) */
    float ws_ema;              /* Optional faint-star EMA blend weight on phi_init (0=off) */
    float lam_lap_amp;         /* MAP Laplacian smoothness prior on log-amplitude chi (default 30) */
    float lam_l2_amp;          /* MAP L2 prior on log-amplitude chi (default 8) */
    float ron_e;
    float gamma;          /* Temporal decay on phi_prev (e.g. 0.99) */
    float gamma_amp;      /* Temporal decay on chi_prev (e.g. 0.95) */
    float lat_fr;         /* Hardware+software latency [frames] for DM/PF ring */
    float eof_beta;       /* EOF open-loop step weight (mode 2) */
    float chi2_cold_thr;  /* Reduced-chi2 threshold to trigger Cold TURBO fallback */
} pywfs_solve_cfg_t;

typedef struct
{
    int   used_cold;
    float chi2_pred;
    float chi2_final;
    float rms_rad;
    float scint_rms;   /* RMS of log-amplitude chi (~0.5 * intensity scintillation RMS) */
    float flux_ph;
    float coh_sr;      /* 1 - alpha: estimated high-freq coherent Strehl / halo OG */
    float recgain_med; /* Median live modal transfer H_reg[m] (1.0 when R_mod=0) */
} pywfs_solve_stats_t;

static void pywfs_fft_solve_frame_ex(
    pywfs_fft_ctx_t         *ctx,
    const float             *Y_fine_2d,
    const float             *dm_modes_cur, /* NULL or [n_mode] */
    const float             *pf_modes_cur, /* NULL or [n_mode] */
    const float             *pf_stat_cur,  /* NULL or [n_mode] */
    const pywfs_solve_cfg_t *cfg,
    float                   *out_mval_wfs, /* [n_mode] */
    float                   *out_recgain,  /* NULL or [n_mode] */
    float                   *out_recvar,   /* NULL or [n_mode] */
    pywfs_solve_stats_t     *stats_out)
{
    const int nth     = ctx->pool.nthreads;
    /* Keep 2D FFT transposes within a single 8-core CCD (avoids cross-CCD coherence traffic on
     * 16-thread ELT grids while letting GEMV/R_null span all `nth` threads across 2 CCDs' L3). */
    const int nth_fft = (nth > 8) ? 8 : nth;
    const int nm      = ctx->n_mode;
    const int use_rnull = (cfg->reg_mode == 1 && ctx->rnull.active) ? 1 : 0;
    float     flux_f;
    pywfs_level_pack_y_mt(&ctx->pool, nth_fft, &ctx->fine, Y_fine_2d, &flux_f);

    /* Causal detector-flux conservation (compensates ~3-4% aberrated spill outside M_foc) */
    if (!ctx->has_prev || ctx->flux_trans_ema < 0.80f || ctx->flux_trans_ema > 1.10f)
    {
        ctx->flux_trans_ema = 1.0f;
    }
    float flux_eff = (cfg->flux_conserve != 0) ? (flux_f / ctx->flux_trans_ema) : flux_f;

    /* Record DM & EOF snapshots in circular history ring */
    int slot = (int) (ctx->ring_cnt % PYWFS_FFT_RING_LEN);
    if (dm_modes_cur != NULL)
    {
        memcpy(ctx->dm_ring + (size_t) slot * (size_t) nm, dm_modes_cur, (size_t) nm * sizeof(float));
    }
    else
    {
        memset(ctx->dm_ring + (size_t) slot * (size_t) nm, 0, (size_t) nm * sizeof(float));
    }
    if (pf_modes_cur != NULL)
    {
        memcpy(ctx->pf_ring + (size_t) slot * (size_t) nm, pf_modes_cur, (size_t) nm * sizeof(float));
    }
    else
    {
        memset(ctx->pf_ring + (size_t) slot * (size_t) nm, 0, (size_t) nm * sizeof(float));
    }
    ctx->ring_cnt++;

    float ring_lag = cfg->lat_fr - 1.0f;
    if (ring_lag < 0.0f)
    {
        ring_lag = 0.0f;
    }
    pywfs_ring_interp(ctx->dm_ring, ctx->ring_cnt, nm, ring_lag, ctx->dm_del_cur);
    pywfs_ring_interp(ctx->pf_ring, ctx->ring_cnt, nm, ring_lag, ctx->pf_del_cur);
    const float *dm_del = ctx->dm_del_cur;
    const float *pf_del = ctx->pf_del_cur;

    pywfs_pool_begin_frame(&ctx->pool);
    ctx->fine.do_unwrap = 1;
    if (ctx->has_coarse)
    {
        ctx->coarse.do_unwrap = 1;
    }

    float n_lit_w         = (ctx->rnull.active && ctx->rnull.n_det_lit > 1.0f)
                                ? ctx->rnull.n_det_lit
                                : (4.0f * (float) (ctx->fine.n_pup > 0 ? ctx->fine.n_pup : 1));
    float i_bar_w         = flux_f / n_lit_w;
    int   do_cold         = (cfg->hotstart_mode == 0 || !ctx->has_prev || i_bar_w < 0.5f);
    int   instant_alpha   = (!ctx->has_prev || cfg->alpha_ema_rate >= 0.999f);
    int   solve_amp       = (cfg->solve_amp != 0) ? 1 : 0;
    float lam_lap_amp     = (cfg->lam_lap_amp > 0.0f) ? cfg->lam_lap_amp : 30.0f;
    float lam_l2_amp      = (cfg->lam_l2_amp > 0.0f) ? cfg->lam_l2_amp : 8.0f;
    float gamma_amp       = (cfg->gamma_amp > 0.0f) ? cfg->gamma_amp : 0.95f;
    float ph_per_pup_f    = flux_eff / (float) (ctx->fine.n_pup > 0 ? ctx->fine.n_pup : 1);
    float ron2_phys       = cfg->ron_e * cfg->ron_e;
    /* Exact bright-star flux normalization for GN solver conditioning:
     * The PyWFS forward model is strictly homogeneous of degree 1 in flux. Once the mean
     * illuminated pixel flux exceeds 2 * max(1, ron^2 + 0.25) (fully photon-noise-dominated
     * on any detector), rescaling the packed detector frames (fine.Y_col, coarse.Y_col) and
     * solver flux down to that dimensionless ceiling preserves full realized photon SNR while
     * keeping pixel weighting, coarse/fine regularization, halo alpha estimation, and phase
     * unwrapping strictly flux-scale-invariant across arbitrary bright magnitudes.
     * True physical flux_f and cfg->ron_e remain untouched for wfsRecVar / wfsRecGain. */
    float i_bar_cap       = 2.0f * ((ron2_phys + 0.25f > 1.0f) ? (ron2_phys + 0.25f) : 1.0f);
    float bright_sc       = (i_bar_w > i_bar_cap) ? (i_bar_cap / i_bar_w) : 1.0f;
    float flux_sol        = flux_eff * bright_sc;
    float ph_per_pup_sol  = ph_per_pup_f * bright_sc;
    float i_bar_sol       = i_bar_w * bright_sc;
    if (bright_sc < 1.0f)
    {
        const int n_y_fine = ctx->fine.n_strips * ctx->fine.N * 16;
        for (int p = 0; p < n_y_fine; p++)
        {
            ctx->fine.Y_col[p] *= bright_sc;
        }
    }
    float fscale_f        = (ph_per_pup_sol > 6.0f) ? sqrtf(ph_per_pup_sol / 6.0f) : 1.0f;
    float lam_null        = ((cfg->lam_null >= 0.0f) ? cfg->lam_null : 0.35f) * fscale_f;
    float lam_l2_base     = (cfg->lam_l2 > 0.0f && cfg->lam_l2 < 0.005f) ? cfg->lam_l2 : 0.002f;
    float lam_l2_rnull    = lam_l2_base * fscale_f;
    float chi2_pred       = 0.0f;
    float chi2_final      = 0.0f;
    float alpha_cur       = (cfg->use_alpha && ctx->has_prev) ? ctx->alpha_ema : 0.0f;
    int   alpha_est_valid = 0;

    /* Compute optional faint-star modal safety floor + live wfsRecGain / wfsRecVar */
    const float *lam_mod_ptr = NULL;
    if (use_rnull)
    {
        int floor_on = pywfs_rnull_compute_modal_floor(&ctx->rnull, flux_f, 1.0f - alpha_cur,
                                                       cfg->ron_e, lam_l2_rnull / bright_sc,
                                                       cfg->faint_noise_max_rad);
        if (floor_on) lam_mod_ptr = ctx->rnull.lam_mod;
    }

    if (!solve_amp)
    {
        if (ctx->fine.ep_use_chi)
        {
            memset(ctx->fine.chi, 0, (size_t) ctx->fine.n_pup_pad * sizeof(float));
            if (ctx->chi_prev != NULL)
            {
                memset(ctx->chi_prev, 0, (size_t) ctx->fine.n_pup_pad * sizeof(float));
            }
            ctx->fine.ep_use_chi = 0;
        }
    }

    if (!do_cold)
    {
        int n_hot = (ctx->n_mode_hot < nm) ? ctx->n_mode_hot : nm;
        int use_modal_delta = 0;
        if (cfg->hotstart_mode == 1 && dm_modes_cur != NULL)
        {
            for (int m = 0; m < n_hot; m++)
            {
                ctx->delta_c[m] = dm_del[m] - ctx->dm_del_prev[m];
            }
            use_modal_delta = 1;
        }
        else if (cfg->hotstart_mode == 2 && dm_modes_cur != NULL && pf_modes_cur != NULL &&
                 cfg->eof_beta > 0.0f)
        {
            /* Only apply DM + EOF step on modes where EOF is active (st > 0); otherwise fall
             * back cleanly to pure temporal warm-start (avoids naked uncancelled d_dm shock). */
            for (int m = 0; m < n_hot; m++)
            {
                float st = (pf_stat_cur != NULL) ? pf_stat_cur[m] : 1.0f;
                if (st < 0.0f) st = 0.0f;
                if (st > 1.0f) st = 1.0f;
                float d_dm = dm_del[m] - ctx->dm_del_prev[m];
                float d_pf = cfg->eof_beta * (pf_del[m] - ctx->pf_del_prev[m]);
                ctx->delta_c[m] = st * (d_dm + d_pf);
            }
            use_modal_delta = 1;
        }
        const float *ws_src = ctx->phi_prev;
        if (use_rnull && cfg->ws_ema > 0.0f && ctx->rnull.phi_ema != NULL)
        {
            float a = cfg->ws_ema;
            if (a > 1.0f) a = 1.0f;
            for (int p = 0; p < ctx->fine.n_pup; p++)
            {
                ctx->rnull.ws_tmp[p] = (1.0f - a) * ctx->phi_prev[p] + a * ctx->rnull.phi_ema[p];
            }
            for (int p = ctx->fine.n_pup; p < ctx->fine.n_pup_pad; p++) ctx->rnull.ws_tmp[p] = 0.0f;
            ws_src = ctx->rnull.ws_tmp;
        }
        if (use_modal_delta)
        {
            pywfs_hot_arg_t ha;
            ha.m2p       = ctx->m2p;
            ha.dc        = ctx->delta_c;
            ha.phi_prev  = ws_src;
            ha.phi_out   = ctx->fine.phi;
            ha.gamma     = cfg->gamma;
            ha.n_modes   = n_hot;
            ha.n_pup     = ctx->fine.n_pup;
            ha.n_pup_pad = ctx->fine.n_pup_pad;
            pywfs_pool_run(&ctx->pool, nth_fft, pywfs_hot_synth_task, &ha);
        }
        else
        {
            for (int p = 0; p < ctx->fine.n_pup; p++)
            {
                ctx->fine.phi[p] = cfg->gamma * ws_src[p];
            }
            for (int p = ctx->fine.n_pup; p < ctx->fine.n_pup_pad; p++)
            {
                ctx->fine.phi[p] = 0.0f;
            }
        }

        /* Branch-safe warm-start conditioning on phi_init ONLY (eliminates +-2pi wrap ratchet) */
        if (use_rnull && ctx->rnull.ws_tmp != NULL)
        {
            int n_jac = (cfg->ws_jacobi >= 0) ? cfg->ws_jacobi : 2;
            pywfs_branch_safe_warmstart(&ctx->fine, ctx->fine.phi, ctx->rnull.ws_tmp, n_jac);
        }

        double msum = 0.0;
        for (int p = 0; p < ctx->fine.n_pup; p++)
        {
            msum += (double) ctx->fine.phi[p];
        }
        float mp = (float) (msum / (double) (ctx->fine.n_pup > 0 ? ctx->fine.n_pup : 1));
        for (int p = 0; p < ctx->fine.n_pup; p++)
        {
            float v = ctx->fine.phi[p] - mp;
            if (v > 12.0f) v = 12.0f;
            if (v < -12.0f) v = -12.0f;
            ctx->fine.phi[p] = v;
        }

        /* Temporal hot-start of log-amplitude chi (gentle decay + beam-power conservation) */
        ctx->fine.ep_use_chi = solve_amp;
        if (solve_amp)
        {
            if (ctx->chi_prev != NULL)
            {
                const int n_pup = ctx->fine.n_pup;
                double    e1    = 0.0;
#if defined(__AVX512F__)
                const __m512 vga  = _mm512_set1_ps(gamma_amp);
                const __m512 vhi  = _mm512_set1_ps(1.2f);
                const __m512 vlo  = _mm512_set1_ps(-1.2f);
                const __m512 vtwo = _mm512_set1_ps(2.0f);
                __m512       ve1  = _mm512_setzero_ps();
                for (int p = 0; p < ctx->fine.n_pup_pad; p += 16)
                {
                    __m512 cv = _mm512_min_ps(
                        vhi, _mm512_max_ps(vlo, _mm512_mul_ps(vga, _mm512_load_ps(ctx->chi_prev + p))));
                    _mm512_store_ps(ctx->fine.chi + p, cv);
                    ve1 = _mm512_fmadd_ps(_mm512_load_ps(ctx->fine.pup_amp2 + p),
                                          pywfs_avx512_exp_ps(_mm512_mul_ps(vtwo, cv)), ve1);
                }
                e1 = (double) _mm512_reduce_add_ps(ve1);
                float  dchi = (e1 > 1e-12) ? (-0.5f * (float) log(e1 / ctx->fine.pup_amp2_sum)) : 0.0f;
                __m512 vdc  = _mm512_set1_ps(dchi);
                for (int p = 0; p < ctx->fine.n_pup_pad; p += 16)
                {
                    __m512 cv = _mm512_min_ps(
                        vhi, _mm512_max_ps(vlo, _mm512_add_ps(_mm512_load_ps(ctx->fine.chi + p), vdc)));
                    _mm512_store_ps(ctx->fine.chi + p, cv);
                }
                for (int p = n_pup; p < ctx->fine.n_pup_pad; p++)
                {
                    ctx->fine.chi[p] = 0.0f;
                }
#else
                for (int p = 0; p < n_pup; p++)
                {
                    float c = gamma_amp * ctx->chi_prev[p];
                    if (c > 1.2f) c = 1.2f;
                    if (c < -1.2f) c = -1.2f;
                    ctx->fine.chi[p] = c;
                    e1 += (double) ctx->fine.pup_amp2[p] * exp(2.0 * (double) c);
                }
                float dchi =
                    (e1 > 1e-12) ? (-0.5f * (float) log(e1 / ctx->fine.pup_amp2_sum)) : 0.0f;
                for (int p = 0; p < n_pup; p++)
                {
                    float c = ctx->fine.chi[p] + dchi;
                    if (c > 1.2f) c = 1.2f;
                    if (c < -1.2f) c = -1.2f;
                    ctx->fine.chi[p] = c;
                }
#endif
            }
            else
            {
                memset(ctx->fine.chi, 0, (size_t) ctx->fine.n_pup_pad * sizeof(float));
            }
        }

        int reuse_tag = 1;
#if defined(__AVX512F__)
        if (!ctx->fine.use_fftw && ctx->fine.lap_is_4nbr)
        {
            memset(ctx->fine.phi_2d, 0, (size_t) ctx->fine.wf_size * sizeof(float));
            for (int p = 0; p < ctx->fine.n_pup; p++)
            {
                ctx->fine.phi_2d[ctx->fine.pup_2d_i[p]] = ctx->fine.phi[p];
            }
            if (solve_amp)
            {
                memset(ctx->fine.chi_2d, 0, (size_t) ctx->fine.wf_size * sizeof(float));
                for (int p = 0; p < ctx->fine.n_pup; p++)
                {
                    ctx->fine.chi_2d[ctx->fine.pup_2d_i[p]] = ctx->fine.chi[p];
                }
            }
            pywfs_pool_run(&ctx->pool, nth_fft, pywfs_build_ep_2d_task, &ctx->fine);
            pywfs_level_run_prop_ex(&ctx->pool, nth_fft, &ctx->fine, 0, 1, flux_sol, alpha_cur,
                                    ron2_phys, 0.25f, NULL, NULL);
            reuse_tag = 2;
        }
        else
#endif
        {
            pywfs_level_build_ep(&ctx->fine);
            pywfs_level_run_prop(&ctx->pool, nth_fft, &ctx->fine, 0, flux_sol, alpha_cur,
                                 ron2_phys, 0.25f, NULL, NULL);
        }
        if (cfg->use_alpha && instant_alpha && ctx->fine.has_i_inc)
        {
            pywfs_level_update_alpha(&ctx->fine, flux_sol, ron2_phys, 0.25f, 0.85f,
                                     &alpha_cur);
        }
        chi2_pred = pywfs_level_compute_chi2(&ctx->fine, ron2_phys, 0.25f);

        float n_lit_c = (ctx->rnull.active && ctx->rnull.n_det_lit > 1.0f)
                            ? ctx->rnull.n_det_lit
                            : (4.0f * (float) (ctx->fine.n_pup > 0 ? ctx->fine.n_pup : 1));
        float i_bar_c     = (flux_f * bright_sc) / n_lit_c;
        float c2_cold_eff = (cfg->chi2_cold_thr > 1.0f)
                                ? (1.0f + (cfg->chi2_cold_thr - 1.0f) * (1.0f + 0.55f * i_bar_c))
                                : cfg->chi2_cold_thr;

        if (cfg->chi2_cold_thr > 0.0f && chi2_pred > c2_cold_eff)
        {
            do_cold = 1;
        }
        else
        {
            int check_post = (cfg->chi2_cold_thr > 0.0f && chi2_pred > 0.7f * c2_cold_eff);
            if (use_rnull)
            {
                pywfs_rnull_solve_ex(&ctx->pool, nth_fft, nth, cfg->gemv_prec, &ctx->fine,
                                     &ctx->rnull, flux_sol, cfg->ron_e, lam_null, lam_l2_rnull,
                                     lam_mod_ptr, cfg->n_gn_rti, cfg->n_cg_rti, reuse_tag,
                                     cfg->use_alpha, instant_alpha, &alpha_cur,
                                     check_post ? &chi2_final : NULL, solve_amp, 0, lam_lap_amp,
                                     lam_l2_amp);
            }
            else
            {
                pywfs_level_solve_ex(&ctx->pool, nth_fft, &ctx->fine, flux_sol, cfg->ron_e,
                                     cfg->lam_lap, cfg->lam_l2, cfg->n_gn_rti, cfg->n_cg_rti,
                                     reuse_tag, cfg->use_alpha, instant_alpha, &alpha_cur,
                                     check_post ? &chi2_final : NULL, solve_amp, 0, lam_lap_amp,
                                     lam_l2_amp);
            }
            if (!check_post)
            {
                chi2_final = chi2_pred;
            }
            alpha_est_valid       = (chi2_final < 1.0f + 1.5f * (1.0f + 0.35f * i_bar_c));
            float post_rescue_thr = 0.85f * c2_cold_eff;
            if (post_rescue_thr < 2.2f) post_rescue_thr = 2.2f;
            if (check_post && chi2_final > post_rescue_thr)
            {
                do_cold = 1;
            }
        }
    }

    if (do_cold)
    {
        if (instant_alpha)
        {
            alpha_cur = 0.0f;
        }
        if (ctx->has_coarse && cfg->n_gn_c > 0)
        {
            int nth_c = (nth_fft > ctx->coarse.n_strips) ? ctx->coarse.n_strips : nth_fft;
            if (ctx->coarse.N <= 80 && nth_c > 4)
            {
                nth_c = 4;
            }
            if (nth_c < 1) nth_c = 1;

            float flux_c;
            float alpha_c = (cfg->use_alpha && ctx->coarse.has_i_inc) ? alpha_cur : 0.0f;
            pywfs_level_pack_y_bin2_mt(&ctx->pool, nth_c, &ctx->coarse, Y_fine_2d, ctx->fine.N,
                                       &flux_c);
            if (bright_sc < 1.0f)
            {
                const int n_y_c = ctx->coarse.n_strips * ctx->coarse.N * 16;
                for (int p = 0; p < n_y_c; p++)
                {
                    ctx->coarse.Y_col[p] *= bright_sc;
                }
                flux_c *= bright_sc;
            }
            float ph_per_pup_c =
                flux_c / (float) (ctx->coarse.n_pup > 0 ? ctx->coarse.n_pup : 1);
            float fscale_c = (ph_per_pup_c > 22.0f) ? (ph_per_pup_c / 22.0f) : 1.0f;
            float lam_c    = (use_rnull ? 1.5f : (cfg->lam_lap * 1.5f)) * fscale_c;
            memset(ctx->coarse.phi, 0, (size_t) ctx->coarse.n_pup_pad * sizeof(float));
            pywfs_level_solve_ex(&ctx->pool, nth_c, &ctx->coarse, flux_c, 2.0f * cfg->ron_e,
                                 lam_c, cfg->lam_l2 * fscale_c, cfg->n_gn_c, cfg->n_cg_c, 0,
                                 cfg->use_alpha, instant_alpha, &alpha_c, NULL, 0, 0, lam_lap_amp,
                                 lam_l2_amp);
            pywfs_prolong_c2f(ctx, &ctx->fine);
            pywfs_level_unwrap_compact(&ctx->fine, ctx->fine.phi);
        }
        else
        {
            memset(ctx->fine.phi, 0, (size_t) ctx->fine.n_pup_pad * sizeof(float));
        }
        memset(ctx->fine.chi, 0, (size_t) ctx->fine.n_pup_pad * sizeof(float));
        int skip_amp0 = (solve_amp && cfg->n_gn_f_cold >= 2) ? 1 : 0;
        if (use_rnull)
        {
            pywfs_rnull_solve_ex(&ctx->pool, nth_fft, nth, cfg->gemv_prec, &ctx->fine, &ctx->rnull,
                                 flux_sol, cfg->ron_e, lam_null, lam_l2_rnull, lam_mod_ptr,
                                 cfg->n_gn_f_cold, cfg->n_cg_f_cold, 0, cfg->use_alpha,
                                 instant_alpha, &alpha_cur, &chi2_final, solve_amp, skip_amp0,
                                 lam_lap_amp, lam_l2_amp);
        }
        else
        {
            pywfs_level_solve_ex(&ctx->pool, nth_fft, &ctx->fine, flux_sol, cfg->ron_e,
                                 cfg->lam_lap, cfg->lam_l2, cfg->n_gn_f_cold, cfg->n_cg_f_cold, 0,
                                 cfg->use_alpha, instant_alpha, &alpha_cur, &chi2_final, solve_amp,
                                 skip_amp0, lam_lap_amp, lam_l2_amp);
        }
        alpha_est_valid = (chi2_final < 1.0f + 1.5f * (1.0f + 0.35f * i_bar_sol));
    }

    /* Update causal detector-flux transmission EMA (zero extra FFTs!) */
    if (cfg->flux_conserve != 0 && flux_sol > 10.0f)
    {
        float ih_sum = pywfs_level_ihat_sum(&ctx->fine);
        float t_inst = ih_sum / flux_sol;
        if (isfinite(t_inst) && t_inst >= 0.85f && t_inst <= 1.05f)
        {
            ctx->flux_trans_ema =
                (!ctx->has_prev || do_cold) ? t_inst : (0.90f * ctx->flux_trans_ema + 0.10f * t_inst);
        }
    }
    else
    {
        ctx->flux_trans_ema = 1.0f;
    }

    /* Causal temporal EMA update of incoherent super-Nyquist halo alpha */
    if (cfg->use_alpha && ctx->fine.has_i_inc)
    {
        if (instant_alpha)
        {
            float c2_inst_max = 1.0f + 1.5f * (1.0f + 0.35f * i_bar_sol);
            ctx->alpha_ema    = (chi2_final < c2_inst_max) ? alpha_cur : 0.0f;
        }
        else if (alpha_est_valid && cfg->alpha_ema_rate > 0.0f)
        {
            float a_inst = pywfs_level_est_alpha(&ctx->fine, flux_sol, 0.80f);
            ctx->alpha_ema += cfg->alpha_ema_rate * (a_inst - ctx->alpha_ema);
            alpha_cur = ctx->alpha_ema;
        }
    }
    else
    {
        ctx->alpha_ema = 0.0f;
        alpha_cur      = 0.0f;
    }

    /* Project fine pupil phase -> DM control modes: out_mval_wfs = p2m @ phi */
#if defined(__AVX512F__) && defined(__AVX512BF16__)
    if (cfg->gemv_prec == 2 && ctx->has_bf16)
    {
        const int np_pad = ctx->fine.n_pup_pad;
        for (int p = 0; p < np_pad; p += 32)
        {
            __m512   v0 = _mm512_load_ps(ctx->fine.phi + p);
            __m512   v1 = _mm512_load_ps(ctx->fine.phi + p + 16);
            __m512bh b  = _mm512_cvtne2ps_pbh(v1, v0);
            _mm512_store_si512((void *) (ctx->phi_bf16 + p), (__m512i) b);
        }
        pywfs_gemv_bf16_arg_t gba = { ctx->p2m_bf16, ctx->phi_bf16, out_mval_wfs, nm, np_pad };
        pywfs_pool_run(&ctx->pool, nth, pywfs_gemv_bf16_task, &gba);
    }
    else
#endif
#if defined(__AVX512F__)
    if (cfg->gemv_prec >= 1 && ctx->has_f16)
    {
        pywfs_gemv_f16_arg_t gfa = { ctx->p2m_f16, ctx->p2m_f16_scale, ctx->fine.phi, out_mval_wfs,
                                     nm, ctx->fine.n_pup_pad };
        pywfs_pool_run(&ctx->pool, nth, pywfs_gemv_f16_task, &gfa);
    }
    else
#endif
    {
        pywfs_gemv_arg_t ga = { ctx->p2m, ctx->fine.phi, out_mval_wfs, nm, ctx->fine.n_pup_pad };
        pywfs_pool_run(&ctx->pool, nth, pywfs_gemv_task, &ga);
    }

    pywfs_pool_end_frame(&ctx->pool);

    /* Publish optional live wfsRecGain & wfsRecVar telemetry vectors */
    float rg_med = 1.0f;
    if (use_rnull)
    {
        if (out_recgain != NULL)
        {
            memcpy(out_recgain, ctx->rnull.recgain, (size_t) nm * sizeof(float));
        }
        if (out_recvar != NULL)
        {
            memcpy(out_recvar, ctx->rnull.recvar, (size_t) nm * sizeof(float));
        }
        rg_med = ctx->rnull.recgain[nm / 2];
    }
    else
    {
        if (out_recgain != NULL)
        {
            for (int m = 0; m < nm; m++) out_recgain[m] = 1.0f;
        }
        if (out_recvar != NULL)
        {
            memset(out_recvar, 0, (size_t) nm * sizeof(float));
        }
    }

    /* Open-loop / severe-shock acquisition guard (flux- and RMS-gated so bright stars
     * never silently blind high-order PSOL/EOF feedback during closed-loop gusts). */
    if (do_cold && chi2_final > 6.0f)
    {
        double s2_g = 0.0;
        for (int p = 0; p < ctx->fine.n_pup; p++)
        {
            double v = (double) ctx->fine.phi[p];
            s2_g += v * v;
        }
        float phi_rms_g =
            (ctx->fine.n_pup > 0) ? (float) sqrt(s2_g / (double) ctx->fine.n_pup) : 0.0f;
        float n_lit_g = (ctx->rnull.active && ctx->rnull.n_det_lit > 1.0f)
                            ? ctx->rnull.n_det_lit
                            : (4.0f * (float) (ctx->fine.n_pup > 0 ? ctx->fine.n_pup : 1));
        float i_bar_g = flux_f / n_lit_g;
        float c2_thr  = 1.0f + 5.0f * (1.0f + 0.35f * i_bar_g);
        if (chi2_final > c2_thr && phi_rms_g > 1.5f)
        {
            float severity = (chi2_final - c2_thr) * 0.20f;
            if (severity > 0.70f)
            {
                severity = 0.70f;
            }
            for (int m = 0; m < nm; m++)
            {
                float rm = (float) m * (1.0f / 64.0f);
                float lp = 1.0f / (1.0f + rm * rm);
                out_mval_wfs[m] *= (1.0f - severity) + severity * lp;
            }
        }
    }

    /* Update temporal state */
    memcpy(ctx->phi_prev, ctx->fine.phi, (size_t) ctx->fine.n_pup_pad * sizeof(float));
    if (use_rnull && ctx->rnull.phi_ema != NULL)
    {
        if (!ctx->has_prev || do_cold)
        {
            memcpy(ctx->rnull.phi_ema, ctx->fine.phi, (size_t) ctx->fine.n_pup_pad * sizeof(float));
        }
        else
        {
            for (int p = 0; p < ctx->fine.n_pup; p++)
            {
                ctx->rnull.phi_ema[p] = 0.5f * ctx->rnull.phi_ema[p] + 0.5f * ctx->fine.phi[p];
            }
        }
    }
    if (ctx->chi_prev != NULL)
    {
        if (solve_amp)
        {
            memcpy(ctx->chi_prev, ctx->fine.chi, (size_t) ctx->fine.n_pup_pad * sizeof(float));
        }
        else
        {
            memset(ctx->chi_prev, 0, (size_t) ctx->fine.n_pup_pad * sizeof(float));
        }
    }
    memcpy(ctx->dm_del_prev, dm_del, (size_t) nm * sizeof(float));
    memcpy(ctx->pf_del_prev, pf_del, (size_t) nm * sizeof(float));
    ctx->has_prev = 1;

    if (stats_out != NULL)
    {
        double s2 = 0.0;
        double c2 = 0.0;
        for (int p = 0; p < ctx->fine.n_pup; p++)
        {
            double v = (double) ctx->fine.phi[p];
            s2 += v * v;
            if (solve_amp)
            {
                double c = (double) ctx->fine.chi[p];
                c2 += c * c;
            }
        }
        double inv_n           = 1.0 / (double) (ctx->fine.n_pup > 0 ? ctx->fine.n_pup : 1);
        stats_out->used_cold   = do_cold;
        stats_out->chi2_pred   = chi2_pred;
        stats_out->chi2_final  = chi2_final;
        stats_out->rms_rad     = (float) sqrt(s2 * inv_n);
        stats_out->scint_rms   = solve_amp ? (float) sqrt(c2 * inv_n) : 0.0f;
        stats_out->flux_ph     = flux_f;
        stats_out->coh_sr      = 1.0f - alpha_cur;
        stats_out->recgain_med = rg_med;
    }
}

static inline void pywfs_fft_solve_frame(
    pywfs_fft_ctx_t         *ctx,
    const float             *Y_fine_2d,
    const float             *dm_modes_cur,
    const float             *pf_modes_cur,
    const float             *pf_stat_cur,
    const pywfs_solve_cfg_t *cfg,
    float                   *out_mval_wfs,
    pywfs_solve_stats_t     *stats_out)
{
    pywfs_fft_solve_frame_ex(ctx, Y_fine_2d, dm_modes_cur, pf_modes_cur, pf_stat_cur, cfg,
                             out_mval_wfs, NULL, NULL, stats_out);
}

#endif /* PYWFS_FFT_CORE_H */
