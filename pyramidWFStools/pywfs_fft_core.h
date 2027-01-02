// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    pywfs_fft_core.h
 * @brief   Multi-threaded C11 + AVX-512 / BF16 / FFTW3F Cal-FFT-GN Pyramid WFS solver core API
 *
 * Public types, hot inline dispatch helpers, and external declarations for the allocation-free
 * real-time 2D-FFT Gauss-Newton Pyramid WFS wavefront reconstructor. Implementations live in:
 *   - pywfs_fft_pool_level.c : cache-line-isolated thread pool & level init/free
 *   - pywfs_fft_prop.c       : AVX-512 3-/5-pass & FFTW3F propagation, halo alpha, Y-pack, chi2
 *   - pywfs_fft_solve_lap.c  : spider-aware unwrap, 2D Laplacian tasks & legacy Laplacian solver
 *   - pywfs_fft_rnull.c      : null-space spectral regularizer (R_null), modal floor & solver
 *   - pywfs_fft_ctx.c        : prolongation, low-precision GEMV & per-frame Cold/RTI driver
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
    uint64_t        inter_spin_iters;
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
    _Alignas(64) _Atomic int in_frame;

    /* Per-worker isolated 64-byte cache lines */
    _Alignas(64) _Atomic uint64_t go[PYWFS_FFT_MAX_THREADS][8];
    _Alignas(64) _Atomic uint64_t done[PYWFS_FFT_MAX_THREADS][8];
    _Alignas(64) _Atomic int      w_sleep[PYWFS_FFT_MAX_THREADS][16];
    _Alignas(64) double           reduce_buf[PYWFS_FFT_MAX_THREADS][8];
};

void pywfs_pool_set_spin_us(pywfs_fft_pool_t *pool, uint32_t spin_us);
void pywfs_pool_set_inter_spin_us(pywfs_fft_pool_t *pool, uint32_t spin_us);
int  pywfs_pool_init(pywfs_fft_pool_t *pool, int nthreads, int base_cpu);
void pywfs_pool_free(pywfs_fft_pool_t *pool);

static inline void pywfs_pool_begin_frame(pywfs_fft_pool_t *pool)
{
    atomic_store_explicit(&pool->in_frame, 1, memory_order_release);
}

static inline void pywfs_pool_end_frame(pywfs_fft_pool_t *pool)
{
    atomic_store_explicit(&pool->in_frame, 0, memory_order_release);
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

/* ============================================================================
 * 2. Single-Grid Cal-FFT-GN Level (Fine or Coarse 2x2 Binned)
 * ============================================================================ */

typedef struct
{
    int N;        /* Optical FFT grid dimension (e.g. 160, 120, 240, 320, 256) */
    int N_cam;    /* Detector camera dimension (N / osamp; equals N when osamp == 1) */
    int osamp;    /* Optical oversampling factor (1 or 2; 2 bins 2x2 intensity to N_cam) */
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
    int32_t  *chunk_p0;   /* [n_chunks + 1] compact pixel start index for each 2D chunk */

    /* Generic multi-island spider-boundary junction SPD Laplacian (exact no-op on 1-island) */
    int    has_junc_reg;
    float  junc_lam_scale; /* per-frame Fisher-scaled weight (0 = inactive) */
    float *junc_w;         /* [n_pup_pad] per-pixel junction corner weight in [0, 1] */
    float *junc_diag;      /* [n_pup_pad] compact symmetric weighted degree */
    float *junc_wL_2d;     /* [wf_size] symmetric 2D edge weight to left same-island neighbor */
    float *junc_wR_2d;     /* [wf_size] symmetric 2D edge weight to right same-island neighbor */
    float *junc_wU_2d;     /* [wf_size] symmetric 2D edge weight to up same-island neighbor */
    float *junc_wD_2d;     /* [wf_size] symmetric 2D edge weight to down same-island neighbor */
    float *junc_diag_2d;   /* [wf_size] wL + wR + wU + wD */
    int    has_junc_rhs;   /* 1 when phi_dm & junc_rhs = L_junc @ phi_dm are valid this frame */
    float *phi_dm;         /* [n_pup_pad] delayed DM phase on pupil [rad] (NULL if 1-island) */
    float *junc_rhs;       /* [n_pup_pad] L_junc @ phi_dm compact RHS (NULL if 1-island) */
    float *phi_dm_2d_raw;  /* [(n_wf+2)*wf_stride+32] 2D-padded phi_dm with guard rows */
    float *junc_rhs_2d_raw;/* [(n_wf+2)*wf_stride+32] 2D-padded junc_rhs with guard rows */
    float *phi_dm_2d;      /* phi_dm_2d_raw + wf_stride */
    float *junc_rhs_2d;    /* junc_rhs_2d_raw + wf_stride */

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

    /* Pre-packed pixel gain pg, additive flat-WF diffraction floor i_bg, halo I_inc & I_coh(0) */
    float *pg_col;
    float *i_bg_col;
    float *i_inc_col;
    float *I_coh0_col;
    int    has_i_bg;
    int    has_i_inc;
    int    has_i_coh0;
    float  var_floor;  /* symmetric bright-star variance floor (<=0 uses floor_ph) */
    float  var_wscale; /* bright-pixel Hessian weight normalization (default 1.0) */

    /* Dynamic convergence early-stopping, proximal V-cycle & non-blocking preemption controls */
    int    proximal_reg;   /* 1: omit -lam*(L*phi+l2*phi) from RHS (proximal defect-correction) */
    float  early_chi2_thr; /* >0: stop outer GN early when post-step reduced chi2 <= thr */
    float  early_step_tol; /* >0: max step_rms [rad] allowed for outer GN early stop */
    float  cg_rel_tol2;    /* >0: stop inner CG early when rz_new <= cg_rel_tol2 * rz_init */
    int  (*stop_fn)(void *user); /* optional non-blocking preemption predicate (!=0 aborts) */
    void  *stop_user;
    int    last_gn_done;   /* outer GN iterations actually executed in last solve */
    int    last_cg_done;   /* inner CG iterations actually executed in last solve */
    float  last_step_rms;  /* final outer GN step RMS [rad] from last solve */
    int    last_preempted; /* 1 if stop_fn triggered before completing n_gn */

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

int pywfs_level_init_ex(
    pywfs_fft_level_t *lv,
    int                N,
    int                N_cam,
    const float       *pup_amp_2d,
    const uint8_t     *pup_mask_2d,
    const float       *mfoc_re_2d,
    const float       *mfoc_im_2d,
    const float       *pg_2d,
    const float       *i_inc_2d);

int pywfs_level_init(
    pywfs_fft_level_t *lv,
    int                N,
    const float       *pup_amp_2d,
    const uint8_t     *pup_mask_2d,
    const float       *mfoc_re_2d,
    const float       *mfoc_im_2d,
    const float       *pg_2d,
    const float       *i_inc_2d);

void pywfs_level_set_ibg(pywfs_fft_level_t *lv, const float *i_bg_2d);

void pywfs_level_free(pywfs_fft_level_t *lv);

/* ============================================================================
 * 3. Optical Propagation, Halo Alpha, Y-Packing, Chi2 & Legacy Laplacian Solver
 * ============================================================================ */

void pywfs_level_run_prop_amp(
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
    float             *dst_chi);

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

float pywfs_level_est_alpha(const pywfs_fft_level_t *lv, float flux, float alpha_max);

void pywfs_level_update_alpha(
    pywfs_fft_level_t *lv,
    float              flux,
    float              ron2,
    float              floor_ph,
    float              alpha_max,
    float             *alpha_io);

void pywfs_level_build_ep(pywfs_fft_level_t *lv);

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

void pywfs_level_pack_y_mt(
    pywfs_fft_pool_t  *pool,
    int                nth,
    pywfs_fft_level_t *lv,
    const float       *Y_2d,
    float             *flux_out);

void pywfs_level_pack_y_bin2_mt(
    pywfs_fft_pool_t  *pool,
    int                nth,
    pywfs_fft_level_t *lv_c,
    const float       *Y_fine_2d,
    int                N_fine,
    float             *flux_out);

static inline void pywfs_level_pack_y(pywfs_fft_level_t *lv, const float *Y_2d, float *flux_out)
{
    const int N    = lv->N;
    const int Nc   = lv->N_cam;
    const int S    = lv->n_strips;
    double    fsum = 0.0;
    if (lv->osamp == 2)
    {
        for (int sx = 0; sx < S; sx++)
        {
            const int x0 = sx * 16;
            for (int yc = 0; yc < Nc; yc++)
            {
                float       *dy0 = &lv->Y_col[(sx * N + 2 * yc + 0) * 16];
                float       *dy1 = &lv->Y_col[(sx * N + 2 * yc + 1) * 16];
                const float *row = Y_2d + (size_t) yc * (size_t) Nc;
                for (int lx = 0; lx < 16; lx += 2)
                {
                    int   xc = (x0 + lx) >> 1;
                    float v  = 0.0f;
                    if (xc < Nc)
                    {
                        v = row[xc];
                        if (!isfinite(v)) v = 0.0f;
                        fsum += (double) v;
                    }
                    dy0[lx]     = v;
                    dy0[lx + 1] = v;
                    dy1[lx]     = v;
                    dy1[lx + 1] = v;
                }
            }
        }
    }
    else
    {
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
    }
    *flux_out = (fsum > 10.0) ? (float) fsum : 10.0f;
}

float pywfs_level_compute_chi2(const pywfs_fft_level_t *lv, float ron2, float floor_ph);
float pywfs_level_ihat_sum(const pywfs_fft_level_t *lv);
void  pywfs_level_unpack_ihat_2d(const pywfs_fft_level_t *lv, float *out_2d);

void pywfs_level_solve_ex(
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
    float              lam_l2_amp);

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
 * 4. Full Two-Level Solver Context + R_null Spectral Regularizer + Frame Driver
 * ============================================================================ */

typedef struct
{
    int       active;
    int       use_q_rnull; /* 1: factorized R_null = (I - Q^T Q) L (I - Q^T Q), no dense B_null */
    int       n_pup;
    int       n_pup_pad;
    int       mat_stride;  /* Row stride for 16-bit B/Q tables (cache-set stagger when pow2) */
    int       n_mode;
    int       n_mode_pad;
    int       n_null;
    int       n_null_pad;
    float    *B_f32;       /* [n_null * n_pup_pad] exact PSD factor B: B^T B = N_perp L N_perp */
    uint16_t *B_f16;       /* [n_null * mat_stride] row-scaled FP16 for 1P-FP16-Tiled */
    float    *B_f16_sc;    /* [n_null_pad] per-row FP16 scale */
    uint16_t *B_bf16;      /* [n_null * mat_stride] optional BF16 for 1P-BF16-Tiled (gemv_prec=2) */
    uint16_t *Bt_f16;      /* Legacy unused field (kept NULL for struct compatibility) */
    float    *Bt_f16_sc;   /* Legacy unused field */
    float    *Q_f32;       /* [n_mode * n_pup_pad] orthonormal DM basis (Q-factorized or faint R_mod) */
    uint16_t *Q_f16;       /* [n_mode * mat_stride] row-scaled FP16 Q_dm */
    float    *Q_f16_sc;    /* [n_mode_pad] */
    uint16_t *Q_bf16;      /* [n_mode * mat_stride] optional BF16 Q_dm (gemv_prec=2) */
    float    *rnull_diag;  /* [n_pup_pad] exact diag(N_perp L N_perp) for Jacobi precond */
    float    *rnull_diag_2d; /* [wf_size] 2D-padded exact diag(N_perp L N_perp) */
    float    *r_ones;      /* [n_pup_pad] precomputed exact R_null @ 1 for GN linearity reuse */
    float    *mode_fish_q; /* [n_mode] unit-flux diag(H_Q) in Q_dm basis */
    float    *mode_nvar_q; /* [n_mode] exact unit-flux diag(H_Q^-1) in Q_dm basis */
    float    *mode_nvar_m; /* [n_mode] exact unit-flux noise var of output DM modes */
    float     sum_nvar_q;  /* sum_m(mode_nvar_q[m]) / n_pup */
    float     n_det_lit;   /* effective lit detector pixels for floor+RON Fisher weighting */

    /* Pre-allocated scratch buffers (zero heap allocations on real-time path) */
    float    *v_comp;   /* [n_pup_pad] */
    float    *w_comp;   /* [n_pup_pad] */
    float    *u_comp;   /* [n_pup_pad] Q-factorized R_null scratch u = (I - Q^T Q) v */
    float    *t_comp;   /* [n_pup_pad] Q-factorized R_null scratch t = L u */
    float    *r_phi;    /* [n_pup_pad] cached R_op @ phi across GN iters */
    float    *r_d;      /* [n_pup_pad] accumulated R_op @ d during CG */
    uint16_t *v_bf16;   /* [mat_stride] BF16 scratch input vector */
    float    *y_null;   /* [n_null_pad] */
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
    int       nm_pad;        /* (n_mode + 31) & ~31 for sparse junction m2p_T GEMV */
    int       has_m2p_T;     /* 1 if sparse junction transpose m2p_T is initialized (multi-island) */
    int       n_junc_eval;   /* Number of pupil pixels evaluated by sparse m2p_T */
    int       n_junc_act;    /* Number of pixels with junc_diag > 0 */
    int       n_junc_int_e;  /* Number of strided interior edges for sig_g2_cam */
    int32_t  *junc_eval_idx; /* [n_junc_eval] compact pupil indices evaluated by m2p_T */
    float    *junc_eval_out; /* [n_junc_eval] scratch output of sparse m2p_T GEMV */
    int32_t  *junc_act_idx;  /* [n_junc_act] compact pupil indices with junc_diag > 0 */
    int32_t  *junc_int_p;    /* [n_junc_int_e] interior edge endpoint p */
    int32_t  *junc_int_q;    /* [n_junc_int_e] interior edge endpoint q */
    float    *m2p_T;         /* [n_junc_eval * nm_pad] FP32 transpose fallback */
    uint16_t *m2p_T_f16;     /* [n_junc_eval * nm_pad] row-scaled IEEE FP16 sparse transpose */
    float    *m2p_T_f16_sc;  /* [n_junc_eval] per-row FP32 scale for m2p_T_f16 */
    uint16_t *m2p_T_bf16;    /* [n_junc_eval * nm_pad] optional BF16 sparse transpose */
    float    *dm_del_pad;    /* [nm_pad] zero-padded delayed DM modal vector */
    uint16_t *dm_del_bf16;   /* [nm_pad] BF16 scratch delayed DM modal vector */

    /* Optional null-space regularizer & Fisher noise telemetry */
    pywfs_rnull_t rnull;

    /* Optional in-process libgric shock / petal-ambiguity warm-start dictionary (pywfs_dict_t*) */
    void *dict;

    /* Temporal hot-start, causal halo-alpha EMA & detector-flux transmission EMA */
    int      has_prev;
    float    alpha_ema;
    float    flux_trans_ema;
    double   alpha_num_ema; /* Dimensionless Richardson IV EMA: <w0*d0, F*i_inc - Y> / D0 */
    double   alpha_d1_ema;  /* Dimensionless Richardson IV EMA: <w0*d0, F*(i_inc - I_coh(phi_t))> / D0 */
    double   alpha_da_ema;  /* Dimensionless Richardson IV EMA: <w0*d0, F*(i_inc - I_coh(phi_avg))> / D0 */
    uint64_t alpha_cnt;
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

    /* Saved state from last Phase-A solve for continuous inter-frame Phase-B refinement */
    int    ref_valid;
    int    ref_use_rnull;
    int    ref_used_cold;
    int    ref_did_coarse;
    int    ref_coarse_packed;
    int    ref_has_fresh_fwd;
    int    ref_has_lam_mod;
    int    ref_solve_amp;
    int    ref_used_tier2;
    int    ref_t2_has_coarse_stage;
    int    ref_t2_has_junc_stage;
    int    ref_had_dm;
    int    ref_had_pf;
    int    ref_had_pfstat;
    int    ref_want_iv;
    float  ref_flux_sol;
    float  ref_flux_c;
    float  ref_bright_sc;
    float  ref_i_bar_sol;
    float  ref_alpha_cur;
    float  ref_lam_null;
    float  ref_lam_l2_rnull;
    float  ref_lam_l2_lap;
    float  ref_lam_c;
    float  ref_ron_c;
    float  ref_fscale_c;
    float  ref_lam_lap_amp;
    float  ref_lam_l2_amp;
    float  ref_chi2_final;
    float  ref_last_step_rms; /* Last converged GN step RMS [rad] for diagnostics */
    float  pb_gn_dt_us;       /* Causal EMA wall time [us] of 1 Phase-B fine GN step */
    float *ref_phi_prev_old;  /* [fine.n_pup_pad] phi_{t-1} for deferred Phase-B Richardson IV */

    /* Tier-1 Phase-B operating-point pre-staging state (allocated lazily on fast_mode >= 1) */
    int    stage_alloc;
    int    stage_valid;
    int    stage_has_fine;
    int    stage_has_coarse;
    int    stage_has_junc; /* 0=not staged, 1=junc_eval_out ready, 2=dm_del zero */
    int    stage_hotstart_mode;
    int    stage_use_rnull;
    int    stage_solve_amp;
    int    stage_had_dm;
    int    stage_had_pf;
    int    stage_had_pfstat;
    int    stage_ws_jacobi;
    float  stage_gamma;
    float  stage_gamma_amp;
    float  stage_ws_ema;
    float  stage_eof_beta;
    float  stage_phi_rms;    /* RMS [rad] of stage_phi_pred (0 ns Phase-A linearity gate) */
    float *stage_dm_del;     /* [n_mode] */
    float *stage_pf_del;     /* [n_mode] */
    float *stage_pf_stat;    /* [n_mode] */
    float *stage_phi_pred;   /* [fine.n_pup_pad] */
    float *stage_chi_pred;   /* [fine.n_pup_pad] */
    float *stage_phi_c_pred; /* [coarse.n_pup_pad] */
    float *stage_c_pred;     /* [n_mode] */

    /* Tier-2 zero-CG exact local-derivative modal inverse state (fast_mode == 2) */
    int       has_tier2;
    int       t2_mat_stride; /* Staggered row stride (multiple of 32, avoids pow2 set aliasing) */
    int       t2_nblk;       /* Coupled marginal H_0^-1 block dim (e.g. 64 or 128) */
    float    *t2_m2p_f32;    /* [n_mode * t2_mat_stride] FP32 fallback */
    uint16_t *t2_m2p_f16;    /* [n_mode * t2_mat_stride] row-scaled IEEE FP16 M_m2p */
    float    *t2_m2p_f16_sc; /* [n_mode] */
    uint16_t *t2_m2p_bf16;   /* [n_mode * t2_mat_stride] optional BF16 M_m2p */
    uint16_t *t2_g_bf16;     /* [t2_mat_stride] BF16 scratch gradient */
    float    *t2_cov_blk;    /* [t2_nblk * t2_nblk] unit-flux marginal H_0^-1 block */
    float    *t2_nvar;       /* [n_mode] unit-flux marginal diag(H_0^-1) */
    float    *t2_g_comp;     /* [t2_mat_stride] compact negative gradient -J^T W (I_hat - Y) */
    float    *t2_g_mod;      /* [n_mode] M_m2p @ (-g_pix) */
    float    *t2_u_mod;      /* [n_mode] unscaled modal Newton step H_0^-1 @ g_mod */
    float    *t2_c_tmp;      /* [n_mode] Phase-B converged modal coefficients for s_b update */
    uint8_t  *t2_mode_bin;   /* [n_mode] radial spatial-frequency bin index in [0..15] */
    double    t2_bin_num[16];
    double    t2_bin_den[16];
    float     t2_bin_s[16];
    uint64_t  t2_og_cnt;
} pywfs_fft_ctx_t;

void pywfs_ctx_init_prolong_table(pywfs_fft_ctx_t *ctx);
void pywfs_ctx_init_lowprec_ex(pywfs_fft_ctx_t *ctx, int gemv_prec);
void pywfs_ctx_init_lowprec(pywfs_fft_ctx_t *ctx);
void pywfs_ctx_init_junc_dm(pywfs_fft_ctx_t *ctx, const float *m2p_all_raw);
void pywfs_ctx_rnull_drop_unused(pywfs_fft_ctx_t *ctx, int gemv_prec);
int  pywfs_ctx_init_tier2(
    pywfs_fft_ctx_t *ctx,
    const float     *m2p_raw,
    const float     *cmarg_blk,
    int              nblk,
    const float     *mnvar_m,
    const float     *mfish_m,
    int              gemv_prec);
void pywfs_ctx_reset_fast(pywfs_fft_ctx_t *ctx);
void pywfs_ctx_free_fast(pywfs_fft_ctx_t *ctx);

static inline void pywfs_ctx_init_bf16(pywfs_fft_ctx_t *ctx)
{
    pywfs_ctx_init_lowprec(ctx);
}

int pywfs_ctx_init_rnull(
    pywfs_fft_ctx_t *ctx,
    const float     *b_raw,       /* [n_null * n_pup] row-major */
    int              n_null,
    const float     *q_raw,       /* [n_mode * n_pup] row-major (optional, for faint R_mod) */
    const float     *rdiag_raw,   /* [n_pup] exact diag(N_perp L N_perp) */
    const float     *mfish_q_raw, /* [n_mode] unit-flux diag(H_Q) (optional) */
    const float     *mnvar_q_raw, /* [n_mode] unit-flux diag(H_Q^-1) (optional) */
    const float     *mnvar_m_raw, /* [n_mode] unit-flux output DM-mode noise var (optional) */
    int              nthreads);

void pywfs_ctx_free_rnull(pywfs_fft_ctx_t *ctx);

void pywfs_rnull_solve_ex(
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
    float              lam_l2_amp);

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
    int   rti_coarse;     /* 1=run 1 coarse-delta V-cycle before fine RTI (eliminates low-order lag) */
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
    int   use_dict;       /* 1=query ctx->dict (libgric) before Cold TURBO */
    int   dict_k;         /* Top-k neighbors for CircIDW reconstruction (default 5) */
    int   n_gn_c_warm;     /* Coarse GN iters for WarmMG from dict (default 1) */
    int   n_gn_f_warm;     /* Fine GN iters for WarmMG from dict (default 1) */
    float dict_max_dist;   /* Optional 1-NN distance OOD rejection cap (0=chi2 gate only) */
    /* Dynamic convergence early-stopping thresholds (0 = fixed iteration counts) */
    float early_chi2_thr;  /* Fine outer GN early-stop reduced-chi2 ceiling (0=off, e.g. 1.15) */
    float early_step_tol;  /* Fine outer GN early-stop max step_rms [rad] (0=off, e.g. 0.35) */
    float coarse_step_tol; /* Coarse outer GN early-stop max step_rms [rad] (0=off, e.g. 0.15) */
    float cg_rel_tol;      /* Inner CG relative preconditioned residual tol (0=off, e.g. 0.08) */
    int   fast_mode;       /* 0=off, 1=Tier 1 Phase-B pre-stage, 2=Tier 2 zero-CG local-deriv */
} pywfs_solve_cfg_t;

typedef struct
{
    int   used_cold;
    int   used_dict;      /* 1 if libgric dictionary warm-start won coarse-chi2 gate */
    int   dict_queried;   /* 1 if libgric query was actually executed (0 if bypassed by entry gate) */
    float dict_dist1;     /* 1-NN distance from libgric query (0 if not queried) */
    float dict_dt_us;     /* Wall time of feature extraction + libgric query + CircIDW [us] */
    float chi2_pred;
    float chi2_final;
    float rms_rad;
    float scint_rms;      /* RMS of log-amplitude chi (~0.5 * intensity scintillation RMS) */
    float flux_ph;
    float coh_sr;         /* 1 - alpha: estimated high-freq coherent Strehl / halo OG */
    float recgain_med;    /* Median live modal transfer H_reg[m] (1.0 when R_mod=0) */
    int   gn_c_done;      /* Actual coarse outer GN iterations executed */
    int   gn_f_done;      /* Actual fine outer GN iterations executed */
    int   cg_f_done;      /* Actual fine inner CG iterations executed */
    int   used_fast_tier; /* 0=standard/cold, 1=Tier 1 pre-stage hit, 2=Tier 2 zero-CG hit */
    float t2_og_med;      /* Median Tier-2 self-calibrated radial optical-gain factor s_b */
} pywfs_solve_stats_t;

typedef struct
{
    int   max_gn;       /* Max extra fine GN polish iterations in Phase B (0=disabled) */
    int   n_cg;         /* Inner CG iters per Phase-B fine GN step (<=0: default 2) */
    int   do_coarse;    /* 1=run 1 coarse-delta V-cycle first when Phase A skipped coarse */
    int   n_cg_c;       /* Inner CG iters for coarse-delta V-cycle (<=0: default 2) */
    float step_tol;     /* Converged stop threshold on fine step_rms [rad] (<=0: 0.02) */
    float chi2_tol;       /* Optional converged stop threshold on reduced chi2 (0=off) */
    int   prestage;       /* 1=pre-stage frame t+1 operating point at end of Phase B (fast_mode>=1) */
    int   need_fresh_ihat;/* 1=ensure post-GN I_hat(phi*) is fresh every frame (e.g. outres active) */
    float max_refine_us;  /* Optional soft wall budget [us] before prestage (0=unlimited) */
    int (*stop_fn)(void *user); /* Non-blocking new-data / exit preemption check */
    void *stop_user;
} pywfs_refine_cfg_t;

typedef struct
{
    int   gn_done;      /* Extra fine GN iterations completed in Phase B */
    int   coarse_done;  /* 1 if coarse-delta V-cycle completed */
    int   preempted;    /* 1 if interrupted by new data arrival */
    int   prestaged;    /* 1 if frame t+1 operating point was pre-staged for Tier 1/2 */
    float chi2_after;   /* Final reduced chi2 after refinement (0 if not evaluated) */
    float last_step_rms;/* Final fine GN step RMS [rad] in Phase B */
} pywfs_refine_stats_t;

void pywfs_fft_solve_frame_ex(
    pywfs_fft_ctx_t         *ctx,
    const float             *Y_fine_2d,
    const float             *dm_modes_cur, /* NULL or [n_mode] */
    const float             *pf_modes_cur, /* NULL or [n_mode] */
    const float             *pf_stat_cur,  /* NULL or [n_mode] */
    const pywfs_solve_cfg_t *cfg,
    float                   *out_mval_wfs, /* [n_mode] */
    float                   *out_recgain,  /* NULL or [n_mode] */
    float                   *out_recvar,   /* NULL or [n_mode] */
    pywfs_solve_stats_t     *stats_out);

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

void pywfs_fft_refine_frame(
    pywfs_fft_ctx_t          *ctx,
    const float              *Y_fine_2d,
    const pywfs_solve_cfg_t  *scfg,
    const pywfs_refine_cfg_t *rcfg,
    pywfs_refine_stats_t     *rstats_out);

/* Pre-stage frame t+1 operating point (phi_pred, c_pred, junc_eval_out, unit-flux forward fields)
 * after frame t convergence & optional residual publication. Returns 1 if staged, 0 if skipped or
 * preempted via stop_fn. */
int pywfs_fft_prestage_next(
    pywfs_fft_ctx_t         *ctx,
    const pywfs_solve_cfg_t *scfg,
    int (*stop_fn)(void *user),
    void *stop_user);

void pywfs_fft_compute_residual_2d(
    pywfs_fft_ctx_t *ctx,
    const float     *Y_fine_2d,
    const float     *mask_2d,   /* NULL (all 1s) or [N_cam * N_cam] detector mask (e.g. wfsmask) */
    int              fresh_fwd, /* 0=reuse existing ctx->fine.I_hat (0 FFTs), 1=fresh post-solve fwd */
    int              use_alpha,
    int              solve_amp,
    float            ron_e,
    float           *out_res_2d); /* [N_cam * N_cam] signed normalized monochromatic residual */

#endif /* PYWFS_FFT_CORE_H */
