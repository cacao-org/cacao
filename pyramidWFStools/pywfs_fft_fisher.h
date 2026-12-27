// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    pywfs_fft_fisher.h
 * @brief   Unregularized modal Fisher diagonal & async live nonlinear Fisher block engine
 *
 * Self-contained companion to `pywfs_fft_core.h` (requires zero edits to the core solver).
 * Provides three operating modes for publishing unregularized likelihood Fisher information
 * matrices in the CACAO DM control modal basis (`modevalWFS` coordinates):
 *
 *   - fish_mode == 0 (static flat-WF scaled, ~1-2 us RT):
 *       Scales calibrated `mode_fish_m.fits` and `mode_fish_blk.fits` by live
 *       `flux * (1 - alpha)^2 * eta_phys` with zero background threads.
 *   - fish_mode == 1 (async live nonlinear coarse block + fine radial OG probes):
 *       Snapshots solved `(phi, chi, flux, alpha, ron_e)` (~16 KB, <5 us RT overhead) after
 *       publishing `modevalWFS`, downsamples onto `ctx->coarse`, runs embarrassingly parallel
 *       single-core-per-mode AVX-512 (or FFTW3F) JVP (`mode=1`) passes on `m2p[0..M_lo-1]`,
 *       forms `F_blk = J_lo J_lo^T` via tiled MT SYRK (zero OpenBLAS thread contention),
 *       and probes `n_probe` fine-grid radial modes for m >= M_lo to track true spatial-
 *       frequency-dependent nonlinear PyWFS optical gain.
 *   - fish_mode == 2 (async live nonlinear fine block + fine radial OG probes):
 *       Same architecture running the exact fine grid `ctx->fine` for `F_blk`.
 */

#ifndef PYWFS_FFT_FISHER_H
#define PYWFS_FFT_FISHER_H

#include <math.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "ImageStreamIO/ImageStreamIO.h"
#include "pywfs_fft_core.h"

#define PYWFS_FISH_MAX_BLK    256
#define PYWFS_FISH_MAX_PROBES 64

/* Per-worker-thread L2-resident scratch buffers (zero cross-thread sharing during JVP) */
typedef struct
{
    int            max_n;
    int            max_s;
    int            max_wf_size;
    float         *tmp_row_re; /* [max_s * max_n * 16] */
    float         *tmp_row_im; /* [max_s * max_n * 16] */
    float         *tmp_col_re; /* [max_s * max_n * 16] */
    float         *tmp_col_im; /* [max_s * max_n * 16] */
    float         *mode_2d;    /* [max_wf_size] */
    fftwf_complex *fftw_buf;   /* [max_n * max_n] when any level uses FFTW3F */
} pywfs_fish_ws_t;

/* Fine->coarse intensity-weighted, island-isolated 2x2 restriction table */
typedef struct
{
    int      n_pup_c;
    int32_t *idx; /* [n_pup_c * 4] indices into fine.phi */
    float   *w;   /* [n_pup_c * 4] normalized weights */
} pywfs_fish_restrict_t;

/* Operating-point forward-pass state on a level (read-only during parallel JVP fan-out) */
typedef struct
{
    const pywfs_fft_level_t *lv;
    int                      use_avx;
    int                      det_stride; /* S*N*16 (AVX-512) or N*N (FFTW3F) */
    float                    ron_scale2; /* 1.0 (fine) or 4.0 (coarse 2x2 binned) */
    float                   *Ep_re;      /* [n_pup_pad] */
    float                   *Ep_im;      /* [n_pup_pad] */
    float                   *Ep_re_2d;   /* [wf_size] for fast AVX-512 load */
    float                   *Ep_im_2d;   /* [wf_size] */
    float                   *wsqrt_re;   /* [det_stride] 2*fc*pg*Ew_re / sqrt(var) */
    float                   *wsqrt_im;   /* [det_stride] 2*fc*pg*Ew_im / sqrt(var) */
} pywfs_fish_lvlstate_t;

typedef struct
{
    int active;
    int mode;       /* 0=static, 1=async live coarse, 2=async live fine */
    int marginal;   /* 1=Schur-complement marginal Fisher (B_perp + S_cal), 0=conditional m2p */
    int eff_coarse; /* 1 if live block runs on ctx->coarse, 0 if on ctx->fine */
    int n_mode;
    int n_blk;      /* M_lo: coupled Fisher block dimension */
    int n_probe;    /* number of fine-grid radial optical-gain probes for m >= n_blk */
    int n_threads;
    int base_cpu;
    int has_cal_m;       /* 1 if unit-flux output diagonal cal_fish_m loaded */
    int has_cal_probe_m; /* 1 if unit-flux conditional m2p diagonal for radial probes loaded */
    int has_cal_blk;     /* 1 if unit-flux static Fisher block loaded */
    int has_scal;        /* 1 if lower-triangular marginal congruence S_cal is active */
    int cal_blk_dim;

    const pywfs_fft_ctx_t *ctx;
    IMAGE                 *img_blk; /* optional async target SHM for aolN_wfsFishBlk */

    /* Static unit-flux flat-WF calibration tables (output DM modal basis) */
    float *cal_fish_m;       /* [n_mode] output-basis diag (marginal 1/nvar if marginal=1) */
    float *cal_fish_probe_m; /* [n_mode] conditional m2p diag for normalizing radial OG probes */
    float *cal_fish_blk;     /* [n_blk * n_blk] */
    float *S_cal;            /* [n_blk * n_blk] lower-tri congruence L_marg L_flat^-1 */
    float *F_tmp;            /* [n_blk * n_blk] scratch for S_cal @ F_blk @ S_cal^T */
    double *work_d1;         /* [n_blk * n_blk] FP64 scratch for marginal diag 1/(F_blk^-1)_mm */
    double *work_d2;         /* [n_blk * n_blk] */
    double *work_d3;         /* [n_blk * n_blk] */
    float  n_det_lit;

    /* Modal synthesis rows for live JVP */
    float *m2p_blk;   /* [n_blk * blk_lv->n_pup_pad] */
    int   *probe_idx; /* [n_probe] mode indices in [n_blk .. n_mode-1] */
    float *probe_r;   /* [n_probe] sqrt(m + 1) */
    float *m2p_probe; /* [n_probe * fine.n_pup_pad] */

    pywfs_fish_restrict_t restr;
    pywfs_fish_lvlstate_t st_blk;
    pywfs_fish_lvlstate_t st_fine; /* shares buffers with st_blk when !eff_coarse */

    /* Worker pool + per-thread scratch + Jacobian & Fisher work buffers */
    pywfs_fft_pool_t pool;
    pywfs_fish_ws_t *ws;     /* [n_threads] */
    float           *J_blk;  /* [n_blk * st_blk.det_stride] */
    float           *F_blk;  /* [n_blk * n_blk] */
    float           *pr_val; /* [n_probe] raw live probe Fisher values */
    float           *pr_rho; /* [n_probe] smoothed ratio vs flat-WF */

    /* Double-buffered live diagonal/OG-curve published atomically to RT thread */
    float *live_blk_diag[2]; /* [n_blk] */
    float *live_og2[2];      /* [n_mode] ratio F_live / (flux * eta_phys * F0) */
    float  live_fscale[2];   /* flux * eta_phys at snapshot */
    int    live_slot;        /* atomic: -1 = none yet, else 0 or 1 */

    /* Telemetry counters (updated atomically by coord thread, read by RT thread) */
    uint64_t n_updates;
    uint32_t dt_us_ema_bits;
    uint32_t og_med_bits;

    /* Snapshot handoff to async coordinator thread */
    pthread_t       coord_thr;
    int             coord_started;
    pthread_mutex_t snap_mu;
    pthread_cond_t  snap_cv;
    int             snap_ready;
    int             snap_busy;
    int             stop;

    float   *snap_phi; /* [fine.n_pup] */
    float   *snap_chi; /* [fine.n_pup] */
    float   *work_phi_c;
    float   *work_chi_c;
    int      snap_solve_amp;
    float    snap_flux;
    float    snap_alpha;
    float    snap_ron_e;
    uint64_t snap_frame_id;
} pywfs_fisher_t;

/* ----------------------------------------------------------------------------
 * Level-state allocation & single-thread 2D propagation (AVX-512 + FFTW3F)
 * ---------------------------------------------------------------------------- */

static int pywfs_fish_lvlstate_init(pywfs_fish_lvlstate_t *st, const pywfs_fft_level_t *lv,
                                    float ron_scale2)
{
    memset(st, 0, sizeof(*st));
    st->lv         = lv;
    st->ron_scale2 = ron_scale2;
#if defined(__AVX512F__)
    st->use_avx    = (!lv->use_fftw) ? 1 : 0;
#else
    st->use_avx    = 0;
#endif
    st->det_stride = st->use_avx ? (lv->n_strips * lv->N * 16) : (lv->N * lv->N);
    st->Ep_re      = (float *) pywfs_aligned_calloc((size_t) lv->n_pup_pad, sizeof(float));
    st->Ep_im      = (float *) pywfs_aligned_calloc((size_t) lv->n_pup_pad, sizeof(float));
    st->Ep_re_2d   = (float *) pywfs_aligned_calloc((size_t) lv->wf_size, sizeof(float));
    st->Ep_im_2d   = (float *) pywfs_aligned_calloc((size_t) lv->wf_size, sizeof(float));
    st->wsqrt_re   = (float *) pywfs_aligned_calloc((size_t) st->det_stride, sizeof(float));
    st->wsqrt_im   = (float *) pywfs_aligned_calloc((size_t) st->det_stride, sizeof(float));
    if (!st->Ep_re || !st->Ep_im || !st->Ep_re_2d || !st->Ep_im_2d || !st->wsqrt_re ||
        !st->wsqrt_im)
    {
        return -1;
    }
    return 0;
}

static void pywfs_fish_lvlstate_free(pywfs_fish_lvlstate_t *st)
{
    free(st->Ep_re);
    free(st->Ep_im);
    free(st->Ep_re_2d);
    free(st->Ep_im_2d);
    free(st->wsqrt_re);
    free(st->wsqrt_im);
    memset(st, 0, sizeof(*st));
}

static int pywfs_fish_ws_init(pywfs_fish_ws_t *ws, int max_n, int max_s, int max_wf_size,
                              int need_fftw)
{
    memset(ws, 0, sizeof(*ws));
    ws->max_n       = max_n;
    ws->max_s       = max_s;
    ws->max_wf_size = max_wf_size;
    size_t sz       = (size_t) max_s * (size_t) max_n * 16u;
    ws->tmp_row_re  = (float *) pywfs_aligned_calloc(sz, sizeof(float));
    ws->tmp_row_im  = (float *) pywfs_aligned_calloc(sz, sizeof(float));
    ws->tmp_col_re  = (float *) pywfs_aligned_calloc(sz, sizeof(float));
    ws->tmp_col_im  = (float *) pywfs_aligned_calloc(sz, sizeof(float));
    ws->mode_2d     = (float *) pywfs_aligned_calloc((size_t) max_wf_size, sizeof(float));
    if (!ws->tmp_row_re || !ws->tmp_row_im || !ws->tmp_col_re || !ws->tmp_col_im || !ws->mode_2d)
    {
        return -1;
    }
    if (need_fftw)
    {
        ws->fftw_buf =
            (fftwf_complex *) fftwf_malloc((size_t) max_n * (size_t) max_n * sizeof(fftwf_complex));
        if (ws->fftw_buf == NULL)
        {
            return -1;
        }
    }
    return 0;
}

static void pywfs_fish_ws_free(pywfs_fish_ws_t *ws)
{
    free(ws->tmp_row_re);
    free(ws->tmp_row_im);
    free(ws->tmp_col_re);
    free(ws->tmp_col_im);
    free(ws->mode_2d);
    if (ws->fftw_buf != NULL)
    {
        fftwf_free(ws->fftw_buf);
    }
    memset(ws, 0, sizeof(*ws));
}

/* Build Ep_re/im (both compact and 2D-padded) from (phi, chi) on a level */
static void pywfs_fish_build_ep(pywfs_fish_lvlstate_t *st, const float *phi, const float *chi)
{
    const pywfs_fft_level_t *lv = st->lv;
    memset(st->Ep_re_2d, 0, (size_t) lv->wf_size * sizeof(float));
    memset(st->Ep_im_2d, 0, (size_t) lv->wf_size * sizeof(float));
    for (int p = 0; p < lv->n_pup; p++)
    {
        float a  = (chi != NULL) ? (lv->pup_amp[p] * expf(chi[p])) : lv->pup_amp[p];
        float er = a * cosf(phi[p]);
        float ei = a * sinf(phi[p]);
        st->Ep_re[p]                 = er;
        st->Ep_im[p]                 = ei;
        st->Ep_re_2d[lv->pup_2d_i[p]] = er;
        st->Ep_im_2d[lv->pup_2d_i[p]] = ei;
    }
}

/* Single-thread 2D optical propagator:
 *   mode == 0: forward propagate st->Ep -> write st->wsqrt_re, st->wsqrt_im
 *   mode == 1: forward propagate i*Ep*mode_m -> write whitened J row to j_out (if non-NULL)
 *              and/or return ||j_m||_2^2 in *norm2_out (if non-NULL). */
static void pywfs_fish_prop_1t(pywfs_fish_lvlstate_t *st, pywfs_fish_ws_t *ws, int mode,
                               float flux, float alpha, float ron2, const float *mode_m,
                               float *j_out, float *norm2_out)
{
    const pywfs_fft_level_t *lv       = st->lv;
    const int                N        = lv->N;
    const int                S        = lv->n_strips;
    const float              ron2_lv  = ron2 * st->ron_scale2;
    const float              floor_lv = 0.25f * st->ron_scale2;

#if defined(__AVX512F__)
    if (st->use_avx)
    {
        const int ws_str = lv->wf_stride;
        __m512    ar[PYWFS_FFT_MAX_N];
        __m512    ai[PYWFS_FFT_MAX_N];
        __m512    br[PYWFS_FFT_MAX_N];
        __m512    bi[PYWFS_FFT_MAX_N];

        if (mode == 1)
        {
            memset(ws->mode_2d, 0, (size_t) lv->wf_size * sizeof(float));
            for (int p = 0; p < lv->n_pup; p++)
            {
                ws->mode_2d[lv->pup_2d_i[p]] = mode_m[p];
            }
        }

        /* Pass 1: column forward FFT with zero-input Stage-1 pruning */
        for (int sx = 0; sx < S; sx++)
        {
            if (sx < lv->pup_s0 || sx >= lv->pup_s1)
            {
                int xbase = sx * 16;
                int xend  = (xbase + 16 < N) ? (xbase + 16) : N;
                for (int sy = 0; sy < S; sy++)
                {
                    memset(&ws->tmp_row_re[(sy * N + xbase) * 16], 0,
                           (size_t) (xend - xbase) * 16u * sizeof(float));
                    memset(&ws->tmp_row_im[(sy * N + xbase) * 16], 0,
                           (size_t) (xend - xbase) * 16u * sizeof(float));
                }
                continue;
            }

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
            if (x0 >= 0 && x0 + 16 <= ws_str)
            {
                if (mode == 0)
                {
                    for (int y = 0; y < lv->n_wf; y++)
                    {
                        int off         = y * ws_str + x0;
                        ar[lv->pad + y] = _mm512_maskz_loadu_ps(xmask, st->Ep_re_2d + off);
                        ai[lv->pad + y] = _mm512_maskz_loadu_ps(xmask, st->Ep_im_2d + off);
                    }
                }
                else
                {
                    const __m512 z0 = _mm512_setzero_ps();
                    for (int y = 0; y < lv->n_wf; y++)
                    {
                        int    off      = y * ws_str + x0;
                        __m512 er       = _mm512_maskz_loadu_ps(xmask, st->Ep_re_2d + off);
                        __m512 ei       = _mm512_maskz_loadu_ps(xmask, st->Ep_im_2d + off);
                        __m512 pp       = _mm512_maskz_loadu_ps(xmask, ws->mode_2d + off);
                        ar[lv->pad + y] = _mm512_fnmadd_ps(ei, pp, z0);
                        ai[lv->pad + y] = _mm512_mul_ps(er, pp);
                    }
                }
            }
            else
            {
                float tr0[16];
                float ti0[16];
                for (int y = 0; y < lv->n_wf; y++)
                {
                    for (int l = 0; l < 16; l++)
                    {
                        int x = x0 + l;
                        if (x >= 0 && x < lv->n_wf)
                        {
                            int off = y * ws_str + x;
                            if (mode == 0)
                            {
                                tr0[l] = st->Ep_re_2d[off];
                                ti0[l] = st->Ep_im_2d[off];
                            }
                            else
                            {
                                float pp = ws->mode_2d[off];
                                tr0[l]   = -st->Ep_im_2d[off] * pp;
                                ti0[l]   = st->Ep_re_2d[off] * pp;
                            }
                        }
                        else
                        {
                            tr0[l] = 0.0f;
                            ti0[l] = 0.0f;
                        }
                    }
                    ar[lv->pad + y] = _mm512_loadu_ps(tr0);
                    ai[lv->pad + y] = _mm512_loadu_ps(ti0);
                }
            }

            __m512 *or_;
            __m512 *oi_;
            pywfs_fft1d_v16(&lv->plan, ar, ai, br, bi, 0, 1, &or_, &oi_);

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
                float *dr = &ws->tmp_row_re[(sy * N + xbase) * 16];
                float *di = &ws->tmp_row_im[(sy * N + xbase) * 16];
                for (int lx = 0; lx < nval; lx++)
                {
                    _mm512_store_ps(dr + lx * 16, tr[lx]);
                    _mm512_store_ps(di + lx * 16, ti[lx]);
                }
            }
        }

        /* Pass 2: row forward FFT -> focal mask -> row inverse FFT */
        for (int sy = 0; sy < S; sy++)
        {
            const float *sr = &ws->tmp_row_re[sy * N * 16];
            const float *si = &ws->tmp_row_im[sy * N * 16];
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
            for (int kx = 0; kx < N; kx++)
            {
                __m512 wr = _mm512_load_ps(mr + kx * 16);
                __m512 wi = _mm512_load_ps(mi + kx * 16);
                pywfs_cmul_v(fr[kx], fi[kx], wr, wi, &ar[kx], &ai[kx]);
            }
            __m512 *or_;
            __m512 *oi_;
            pywfs_fft1d_v16(&lv->plan, ar, ai, br, bi, 1, 0, &or_, &oi_);

            int ybase = sy * 16;
            int nval  = (ybase + 16 <= N) ? 16 : (N - ybase);
            for (int sx = 0; sx < S; sx++)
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
                float *dr = &ws->tmp_col_re[(sx * N + ybase) * 16];
                float *di = &ws->tmp_col_im[(sx * N + ybase) * 16];
                for (int ly = 0; ly < nval; ly++)
                {
                    _mm512_store_ps(dr + ly * 16, tr[ly]);
                    _mm512_store_ps(di + ly * 16, ti[ly]);
                }
            }
        }

        /* Pass 3: column inverse FFT -> wsqrt (mode=0) or whitened J row / norm2 (mode=1) */
        __m512 vsum = _mm512_setzero_ps();
        const float a_inc = (lv->has_i_inc && alpha > 0.0f) ? alpha : 0.0f;
        const __m512 vfc  = _mm512_set1_ps(flux * (1.0f - a_inc));
        const __m512 vfi  = _mm512_set1_ps(flux * a_inc);
        const __m512 v2fc = _mm512_set1_ps(2.0f * flux * (1.0f - a_inc));
        const __m512 vfl  = _mm512_set1_ps(floor_lv);
        const __m512 vron = _mm512_set1_ps(ron2_lv);

        for (int sx = 0; sx < S; sx++)
        {
            const float *sr = &ws->tmp_col_re[sx * N * 16];
            const float *si = &ws->tmp_col_im[sx * N * 16];
            for (int y = 0; y < N; y++)
            {
                ar[y] = _mm512_load_ps(sr + y * 16);
                ai[y] = _mm512_load_ps(si + y * 16);
            }
            __m512 *or_;
            __m512 *oi_;
            pywfs_fft1d_v16(&lv->plan, ar, ai, br, bi, 1, 0, &or_, &oi_);

            int       rem   = N - sx * 16;
            __mmask16 xmask = (rem >= 16) ? (__mmask16) 0xFFFFu : (__mmask16) ((1u << rem) - 1u);

            if (mode == 0)
            {
                for (int y = 0; y < N; y++)
                {
                    int    off = (sx * N + y) * 16;
                    __m512 er  = or_[y];
                    __m512 ei  = oi_[y];
                    __m512 pg0 = _mm512_load_ps(lv->pg_col + off);
                    __m512 ic  = _mm512_mul_ps(pg0, _mm512_fmadd_ps(er, er, _mm512_mul_ps(ei, ei)));
                    __m512 iinc = _mm512_mul_ps(vfi, _mm512_load_ps(lv->i_inc_col + off));
                    __m512 ih   = _mm512_fmadd_ps(vfc, ic, iinc);
                    __m512 var = _mm512_add_ps(_mm512_max_ps(ih, vfl), vron);
                    __m512 sc  = _mm512_div_ps(_mm512_mul_ps(v2fc, pg0), _mm512_sqrt_ps(var));
                    sc         = _mm512_maskz_mov_ps(xmask, sc);
                    _mm512_store_ps(st->wsqrt_re + off, _mm512_mul_ps(sc, er));
                    _mm512_store_ps(st->wsqrt_im + off, _mm512_mul_ps(sc, ei));
                }
            }
            else
            {
                for (int y = 0; y < N; y++)
                {
                    int    off = (sx * N + y) * 16;
                    __m512 wr  = _mm512_load_ps(st->wsqrt_re + off);
                    __m512 wi  = _mm512_load_ps(st->wsqrt_im + off);
                    __m512 jp  = _mm512_fmadd_ps(wr, or_[y], _mm512_mul_ps(wi, oi_[y]));
                    if (j_out != NULL)
                    {
                        _mm512_store_ps(j_out + off, jp);
                    }
                    if (norm2_out != NULL)
                    {
                        vsum = _mm512_fmadd_ps(jp, jp, vsum);
                    }
                }
            }
        }
        if (mode == 1 && norm2_out != NULL)
        {
            *norm2_out = _mm512_reduce_add_ps(vsum);
        }
        return;
    }
#endif

    /* Portable FFTW3F fallback (thread-safe via thread-private ws->fftw_buf) */
    const size_t   n2  = (size_t) N * (size_t) N;
    fftwf_complex *buf = ws->fftw_buf;
    memset(buf, 0, n2 * sizeof(fftwf_complex));
    for (int p = 0; p < lv->n_pup; p++)
    {
        int    yx  = lv->pup_yx[p];
        int    gy  = lv->pad + (yx / lv->n_wf);
        int    gx  = lv->pad + (yx % lv->n_wf);
        size_t idx = (size_t) gy * (size_t) N + (size_t) gx;
        if (mode == 0)
        {
            buf[idx][0] = st->Ep_re[p];
            buf[idx][1] = st->Ep_im[p];
        }
        else
        {
            float pp    = mode_m[p];
            buf[idx][0] = -st->Ep_im[p] * pp;
            buf[idx][1] = st->Ep_re[p] * pp;
        }
    }
    fftwf_execute_dft(lv->plan_fwd, buf, buf);
    for (size_t i = 0; i < n2; i++)
    {
        float ar  = buf[i][0];
        float ai  = buf[i][1];
        float mr  = lv->M_2d_re[i];
        float mi  = lv->M_2d_im[i];
        buf[i][0] = ar * mr - ai * mi;
        buf[i][1] = ar * mi + ai * mr;
    }
    fftwf_execute_dft(lv->plan_inv, buf, buf);

    if (mode == 0)
    {
        const float a_inc = (lv->has_i_inc && alpha > 0.0f) ? alpha : 0.0f;
        const float fc    = flux * (1.0f - a_inc);
        const float fi    = flux * a_inc;
        for (int y = 0; y < N; y++)
        {
            for (int x = 0; x < N; x++)
            {
                int    off = ((x >> 4) * N + y) * 16 + (x & 15);
                size_t idx = (size_t) y * (size_t) N + (size_t) x;
                float  er  = buf[idx][0];
                float  ei  = buf[idx][1];
                float  pg0 = lv->pg_col[off];
                float  ic  = pg0 * (er * er + ei * ei);
                float  ih  = fc * ic + fi * lv->i_inc_col[off];
                float  var = ((ih > floor_lv) ? ih : floor_lv) + ron2_lv;
                float  sc  = (2.0f * fc * pg0) / sqrtf(var);
                st->wsqrt_re[idx] = sc * er;
                st->wsqrt_im[idx] = sc * ei;
            }
        }
    }
    else
    {
        double s2 = 0.0;
        for (size_t i = 0; i < n2; i++)
        {
            float jp = st->wsqrt_re[i] * buf[i][0] + st->wsqrt_im[i] * buf[i][1];
            if (j_out != NULL) j_out[i] = jp;
            if (norm2_out != NULL) s2 += (double) jp * (double) jp;
        }
        if (norm2_out != NULL) *norm2_out = (float) s2;
    }
}

/* ----------------------------------------------------------------------------
 * Parallel JVP, Tiled SYRK, and Radial Probe Pool Tasks
 * ---------------------------------------------------------------------------- */

static void pywfs_fish_jvp_blk_task(int tid, int nth, void *varg)
{
    pywfs_fisher_t *f   = (pywfs_fisher_t *) varg;
    const int       nb  = f->n_blk;
    const int       m0  = (tid * nb) / nth;
    const int       m1  = ((tid + 1) * nb) / nth;
    const int       npp = f->st_blk.lv->n_pup_pad;
    const size_t    ds  = (size_t) f->st_blk.det_stride;
    pywfs_fish_ws_t *ws = &f->ws[tid];
    for (int m = m0; m < m1; m++)
    {
        pywfs_fish_prop_1t(&f->st_blk, ws, 1, 0.0f, 0.0f, 0.0f,
                           f->m2p_blk + (size_t) m * (size_t) npp, f->J_blk + (size_t) m * ds,
                           NULL);
    }
}

/* 4x4 register-blocked symmetric Gram F_blk = J_blk @ J_blk^T (upper triangle) */
static void pywfs_fish_syrk_task(int tid, int nth, void *varg)
{
    pywfs_fisher_t *f    = (pywfs_fisher_t *) varg;
    const int       nb   = f->n_blk;
    const int       ds   = f->st_blk.det_stride;
    const float    *J    = f->J_blk;
    float          *F    = f->F_blk;
    const int       nt   = (nb + 3) / 4;
    const int       ntot = (nt * (nt + 1)) / 2;
    int             tidx = 0;

    for (int bi = 0; bi < nt; bi++)
    {
        int i0 = bi * 4;
        int ni = (i0 + 4 <= nb) ? 4 : (nb - i0);
        for (int bj = bi; bj < nt; bj++, tidx++)
        {
            if ((tidx % nth) != tid) continue;
            int j0 = bj * 4;
            int nj = (j0 + 4 <= nb) ? 4 : (nb - j0);

#if defined(__AVX512F__)
            if (ni == 4 && nj == 4 && (ds & 15) == 0)
            {
                const float *r0 = J + (size_t) (i0 + 0) * (size_t) ds;
                const float *r1 = J + (size_t) (i0 + 1) * (size_t) ds;
                const float *r2 = J + (size_t) (i0 + 2) * (size_t) ds;
                const float *r3 = J + (size_t) (i0 + 3) * (size_t) ds;
                const float *c0 = J + (size_t) (j0 + 0) * (size_t) ds;
                const float *c1 = J + (size_t) (j0 + 1) * (size_t) ds;
                const float *c2 = J + (size_t) (j0 + 2) * (size_t) ds;
                const float *c3 = J + (size_t) (j0 + 3) * (size_t) ds;

                __m512 a00 = _mm512_setzero_ps(), a01 = _mm512_setzero_ps();
                __m512 a02 = _mm512_setzero_ps(), a03 = _mm512_setzero_ps();
                __m512 a10 = _mm512_setzero_ps(), a11 = _mm512_setzero_ps();
                __m512 a12 = _mm512_setzero_ps(), a13 = _mm512_setzero_ps();
                __m512 a20 = _mm512_setzero_ps(), a21 = _mm512_setzero_ps();
                __m512 a22 = _mm512_setzero_ps(), a23 = _mm512_setzero_ps();
                __m512 a30 = _mm512_setzero_ps(), a31 = _mm512_setzero_ps();
                __m512 a32 = _mm512_setzero_ps(), a33 = _mm512_setzero_ps();

                for (int k = 0; k < ds; k += 16)
                {
                    __m512 vc0 = _mm512_load_ps(c0 + k);
                    __m512 vc1 = _mm512_load_ps(c1 + k);
                    __m512 vc2 = _mm512_load_ps(c2 + k);
                    __m512 vc3 = _mm512_load_ps(c3 + k);

                    __m512 vr = _mm512_load_ps(r0 + k);
                    a00 = _mm512_fmadd_ps(vr, vc0, a00);
                    a01 = _mm512_fmadd_ps(vr, vc1, a01);
                    a02 = _mm512_fmadd_ps(vr, vc2, a02);
                    a03 = _mm512_fmadd_ps(vr, vc3, a03);

                    vr  = _mm512_load_ps(r1 + k);
                    a10 = _mm512_fmadd_ps(vr, vc0, a10);
                    a11 = _mm512_fmadd_ps(vr, vc1, a11);
                    a12 = _mm512_fmadd_ps(vr, vc2, a12);
                    a13 = _mm512_fmadd_ps(vr, vc3, a13);

                    vr  = _mm512_load_ps(r2 + k);
                    a20 = _mm512_fmadd_ps(vr, vc0, a20);
                    a21 = _mm512_fmadd_ps(vr, vc1, a21);
                    a22 = _mm512_fmadd_ps(vr, vc2, a22);
                    a23 = _mm512_fmadd_ps(vr, vc3, a23);

                    vr  = _mm512_load_ps(r3 + k);
                    a30 = _mm512_fmadd_ps(vr, vc0, a30);
                    a31 = _mm512_fmadd_ps(vr, vc1, a31);
                    a32 = _mm512_fmadd_ps(vr, vc2, a32);
                    a33 = _mm512_fmadd_ps(vr, vc3, a33);
                }

                float v[4][4] = {
                    { _mm512_reduce_add_ps(a00), _mm512_reduce_add_ps(a01),
                      _mm512_reduce_add_ps(a02), _mm512_reduce_add_ps(a03) },
                    { _mm512_reduce_add_ps(a10), _mm512_reduce_add_ps(a11),
                      _mm512_reduce_add_ps(a12), _mm512_reduce_add_ps(a13) },
                    { _mm512_reduce_add_ps(a20), _mm512_reduce_add_ps(a21),
                      _mm512_reduce_add_ps(a22), _mm512_reduce_add_ps(a23) },
                    { _mm512_reduce_add_ps(a30), _mm512_reduce_add_ps(a31),
                      _mm512_reduce_add_ps(a32), _mm512_reduce_add_ps(a33) },
                };
                for (int ii = 0; ii < 4; ii++)
                {
                    int jj0 = (bi == bj) ? ii : 0;
                    for (int jj = jj0; jj < 4; jj++)
                    {
                        F[(size_t) (i0 + ii) * (size_t) nb + (size_t) (j0 + jj)] = v[ii][jj];
                    }
                }
                continue;
            }
#endif
            for (int ii = 0; ii < ni; ii++)
            {
                const float *ri  = J + (size_t) (i0 + ii) * (size_t) ds;
                int          jj0 = (bi == bj) ? ii : 0;
                for (int jj = jj0; jj < nj; jj++)
                {
                    const float *rj = J + (size_t) (j0 + jj) * (size_t) ds;
                    double       s  = 0.0;
                    for (int k = 0; k < ds; k++) s += (double) ri[k] * (double) rj[k];
                    F[(size_t) (i0 + ii) * (size_t) nb + (size_t) (j0 + jj)] = (float) s;
                }
            }
        }
    }
    (void) ntot;
}

static void pywfs_fish_probe_task(int tid, int nth, void *varg)
{
    pywfs_fisher_t       *f   = (pywfs_fisher_t *) varg;
    const int             np  = f->n_probe;
    const int             p0  = (tid * np) / nth;
    const int             p1  = ((tid + 1) * np) / nth;
    const int             npp = f->ctx->fine.n_pup_pad;
    pywfs_fish_lvlstate_t *st = f->eff_coarse ? &f->st_fine : &f->st_blk;
    pywfs_fish_ws_t       *ws = &f->ws[tid];
    for (int k = p0; k < p1; k++)
    {
        float n2 = 0.0f;
        pywfs_fish_prop_1t(st, ws, 1, 0.0f, 0.0f, 0.0f,
                           f->m2p_probe + (size_t) k * (size_t) npp, NULL, &n2);
        f->pr_val[k] = n2;
    }
}

/* ----------------------------------------------------------------------------
 * Fine -> Coarse Intensity-Weighted Island-Isolated Restriction
 * ---------------------------------------------------------------------------- */

static int pywfs_fish_build_restrict(pywfs_fish_restrict_t *r, const pywfs_fft_level_t *lf,
                                     const pywfs_fft_level_t *lc)
{
    memset(r, 0, sizeof(*r));
    r->n_pup_c = lc->n_pup;
    r->idx     = (int32_t *) pywfs_aligned_calloc((size_t) lc->n_pup * 4u, sizeof(int32_t));
    r->w       = (float *) pywfs_aligned_calloc((size_t) lc->n_pup * 4u, sizeof(float));
    if (!r->idx || !r->w) return -1;

    const int n_c = lc->n_wf;
    const int n_f = lf->n_wf;
    for (int cp = 0; cp < lc->n_pup; cp++)
    {
        int     cyx = lc->pup_yx[cp];
        int     yc  = cyx / n_c;
        int     xc  = cyx % n_c;
        uint8_t qc  = lc->wf_quad[cyx];
        float   wt[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
        int32_t id[4] = { 0, 0, 0, 0 };
        float   den   = 0.0f;
        int     k     = 0;

        for (int dy = 0; dy < 2; dy++)
        {
            for (int dx = 0; dx < 2; dx++, k++)
            {
                int yf = 2 * yc + dy;
                int xf = 2 * xc + dx;
                if (yf < n_f && xf < n_f)
                {
                    int fyx = yf * n_f + xf;
                    int fp  = lf->wf_to_p[fyx];
                    if (fp >= 0 && (qc == 0u || lf->wf_quad[fyx] == qc))
                    {
                        float w = lf->pup_amp2[fp];
                        if (w < 1e-8f) w = 1e-8f;
                        id[k] = fp;
                        wt[k] = w;
                        den += w;
                    }
                }
            }
        }
        if (den <= 1e-12f)
        {
            k = 0;
            for (int dy = 0; dy < 2; dy++)
            {
                for (int dx = 0; dx < 2; dx++, k++)
                {
                    int yf = 2 * yc + dy;
                    int xf = 2 * xc + dx;
                    if (yf < n_f && xf < n_f)
                    {
                        int fp = lf->wf_to_p[yf * n_f + xf];
                        if (fp >= 0)
                        {
                            float w = lf->pup_amp2[fp];
                            if (w < 1e-8f) w = 1e-8f;
                            id[k] = fp;
                            wt[k] = w;
                            den += w;
                        }
                    }
                }
            }
        }
        float inv_d = (den > 1e-12f) ? (1.0f / den) : 0.0f;
        for (int j = 0; j < 4; j++)
        {
            r->idx[cp * 4 + j] = id[j];
            r->w[cp * 4 + j]   = wt[j] * inv_d;
        }
    }
    return 0;
}

static inline void pywfs_fish_apply_restrict(const pywfs_fish_restrict_t *r, const float *src_f,
                                             float *dst_c)
{
    const int32_t *idx = r->idx;
    const float   *w   = r->w;
    for (int cp = 0; cp < r->n_pup_c; cp++)
    {
        int k     = cp * 4;
        dst_c[cp] = w[k] * src_f[idx[k]] + w[k + 1] * src_f[idx[k + 1]] +
                    w[k + 2] * src_f[idx[k + 2]] + w[k + 3] * src_f[idx[k + 3]];
    }
}

/* ----------------------------------------------------------------------------
 * Background Coordinator Thread (Async Live Nonlinear Fisher Solve)
 * ---------------------------------------------------------------------------- */

static inline void pywfs_fish_store_f32(uint32_t *dst_bits, float v)
{
    uint32_t b;
    memcpy(&b, &v, sizeof(b));
    __atomic_store_n(dst_bits, b, __ATOMIC_RELAXED);
}

static inline float pywfs_fish_load_f32(const uint32_t *src_bits)
{
    uint32_t b = __atomic_load_n(src_bits, __ATOMIC_RELAXED);
    float    v;
    memcpy(&v, &b, sizeof(v));
    return v;
}

static int pywfs_fish_cmp_f32(const void *a, const void *b)
{
    float fa = *(const float *) a;
    float fb = *(const float *) b;
    return (fa > fb) - (fa < fb);
}

/* Self-contained double-precision Cholesky helpers (nb <= 256, zero external LAPACK dep) */
static int pywfs_fish_chol_f64(const double *A, double *L, int n)
{
    memset(L, 0, (size_t) n * (size_t) n * sizeof(double));
    for (int i = 0; i < n; i++)
    {
        for (int j = 0; j <= i; j++)
        {
            double s = A[(size_t) i * (size_t) n + (size_t) j];
            for (int k = 0; k < j; k++)
            {
                s -= L[(size_t) i * (size_t) n + (size_t) k] *
                     L[(size_t) j * (size_t) n + (size_t) k];
            }
            if (i == j)
            {
                if (!(s > 0.0) || !isfinite(s)) return -1;
                L[(size_t) i * (size_t) n + (size_t) i] = sqrt(s);
            }
            else
            {
                L[(size_t) i * (size_t) n + (size_t) j] =
                    s / L[(size_t) j * (size_t) n + (size_t) j];
            }
        }
    }
    return 0;
}

static void pywfs_fish_tril_inv_f64(const double *L, double *Linv, int n)
{
    memset(Linv, 0, (size_t) n * (size_t) n * sizeof(double));
    for (int j = 0; j < n; j++)
    {
        double d = L[(size_t) j * (size_t) n + (size_t) j];
        Linv[(size_t) j * (size_t) n + (size_t) j] = (d > 1e-30) ? (1.0 / d) : 0.0;
        for (int i = j + 1; i < n; i++)
        {
            double s = 0.0;
            for (int k = j; k < i; k++)
            {
                s += L[(size_t) i * (size_t) n + (size_t) k] *
                     Linv[(size_t) k * (size_t) n + (size_t) j];
            }
            double di = L[(size_t) i * (size_t) n + (size_t) i];
            Linv[(size_t) i * (size_t) n + (size_t) j] = (di > 1e-30) ? (-s / di) : 0.0;
        }
    }
}

static int pywfs_fish_spd_inv_f64(const double *A, double *Ainv, int n)
{
    double *L    = (double *) calloc((size_t) n * (size_t) n, sizeof(double));
    double *Linv = (double *) calloc((size_t) n * (size_t) n, sizeof(double));
    if (!L || !Linv)
    {
        free(L);
        free(Linv);
        return -1;
    }
    int rc = pywfs_fish_chol_f64(A, L, n);
    if (rc == 0)
    {
        pywfs_fish_tril_inv_f64(L, Linv, n);
        /* A^-1 = Linv^T @ Linv */
        for (int i = 0; i < n; i++)
        {
            for (int j = i; j < n; j++)
            {
                double s = 0.0;
                for (int k = j; k < n; k++)
                {
                    s += Linv[(size_t) k * (size_t) n + (size_t) i] *
                         Linv[(size_t) k * (size_t) n + (size_t) j];
                }
                Ainv[(size_t) i * (size_t) n + (size_t) j] = s;
                Ainv[(size_t) j * (size_t) n + (size_t) i] = s;
            }
        }
    }
    free(L);
    free(Linv);
    return rc;
}

/* Apply lower-triangular congruence F <- S @ F @ S^T in-place using scratch T [n x n] */
static void pywfs_fish_apply_congruence(const float *S, float *F, float *T, int n)
{
    for (int i = 0; i < n; i++)
    {
        const float *sr = S + (size_t) i * (size_t) n;
        float       *tr = T + (size_t) i * (size_t) n;
        for (int j = 0; j < n; j++)
        {
            float acc = 0.0f;
            for (int k = 0; k <= i; k++)
            {
                acc += sr[k] * F[(size_t) k * (size_t) n + (size_t) j];
            }
            tr[j] = acc;
        }
    }
    for (int i = 0; i < n; i++)
    {
        const float *ti = T + (size_t) i * (size_t) n;
        for (int j = i; j < n; j++)
        {
            const float *sj  = S + (size_t) j * (size_t) n;
            float        acc = 0.0f;
            for (int k = 0; k <= j; k++)
            {
                acc += ti[k] * sj[k];
            }
            F[(size_t) i * (size_t) n + (size_t) j] = acc;
            F[(size_t) j * (size_t) n + (size_t) i] = acc;
        }
    }
}

static void pywfs_fish_run_snapshot(pywfs_fisher_t *f)
{
    struct timespec ts0, ts1;
    clock_gettime(CLOCK_MONOTONIC, &ts0);

    const float flux  = f->snap_flux;
    const float alpha = f->snap_alpha;
    const float ron2  = f->snap_ron_e * f->snap_ron_e;
    const int   samp  = f->snap_solve_amp;

    /* 1. Forward pass on block level (coarse or fine) */
    if (f->eff_coarse)
    {
        pywfs_fish_apply_restrict(&f->restr, f->snap_phi, f->work_phi_c);
        if (samp) pywfs_fish_apply_restrict(&f->restr, f->snap_chi, f->work_chi_c);
        pywfs_fish_build_ep(&f->st_blk, f->work_phi_c, samp ? f->work_chi_c : NULL);
    }
    else
    {
        pywfs_fish_build_ep(&f->st_blk, f->snap_phi, samp ? f->snap_chi : NULL);
    }
    pywfs_fish_prop_1t(&f->st_blk, &f->ws[0], 0, flux, alpha, ron2, NULL, NULL, NULL);

    /* 2. Parallel JVP + tiled SYRK -> symmetric live F_blk [n_blk x n_blk] */
    pywfs_pool_begin_frame(&f->pool);
    pywfs_pool_run(&f->pool, f->n_threads, pywfs_fish_jvp_blk_task, f);
    pywfs_pool_run(&f->pool, f->n_threads, pywfs_fish_syrk_task, f);

    const int nb = f->n_blk;
    for (int r = 0; r < nb; r++)
    {
        for (int c = r + 1; c < nb; c++)
        {
            f->F_blk[(size_t) c * (size_t) nb + (size_t) r] =
                f->F_blk[(size_t) r * (size_t) nb + (size_t) c];
        }
    }
    if (f->has_scal && f->S_cal != NULL && f->F_tmp != NULL)
    {
        pywfs_fish_apply_congruence(f->S_cal, f->F_blk, f->F_tmp, nb);
    }

    /* 3. Optional fine-grid radial optical-gain probes for m >= n_blk */
    if (f->n_probe > 0)
    {
        if (f->eff_coarse)
        {
            pywfs_fish_build_ep(&f->st_fine, f->snap_phi, samp ? f->snap_chi : NULL);
            pywfs_fish_prop_1t(&f->st_fine, &f->ws[0], 0, flux, alpha, ron2, NULL, NULL, NULL);
        }
        pywfs_pool_run(&f->pool, f->n_threads, pywfs_fish_probe_task, f);
    }
    pywfs_pool_end_frame(&f->pool);

    /* 4. Publish live F_blk to SHM stream (exclusive writer in live modes) */
    if (f->img_blk != NULL)
    {
        f->img_blk->md[0].write = 1;
        memcpy(f->img_blk->array.F, f->F_blk, (size_t) nb * (size_t) nb * sizeof(float));
        ImageStreamIO_UpdateIm(f->img_blk);
    }

    /* 5. Update double-buffered diagonal & interpolated radial OG^2 curve for fast RT loop */
    const float i_bar    = flux / (f->n_det_lit > 1.0f ? f->n_det_lit : 1.0f);
    const float eta_phys = i_bar / (i_bar + ron2 + 1e-6f);
    const float fscale   = (flux * eta_phys > 1e-6f) ? (flux * eta_phys) : 1e-6f;
    const float coh_s    = (1.0f - alpha > 0.1f) ? (1.0f - alpha) : 0.1f;
    const float def_og2  = coh_s * coh_s;

    int cur_slot  = __atomic_load_n(&f->live_slot, __ATOMIC_RELAXED);
    int next_slot = (cur_slot == 0) ? 1 : 0;

    float *dst_bd = f->live_blk_diag[next_slot];
    int    marg_diag_ok = 0;
    if (f->marginal && f->work_d1 != NULL && f->work_d2 != NULL && f->work_d3 != NULL)
    {
        double tr = 0.0;
        for (int r = 0; r < nb; r++)
        {
            for (int c = 0; c < nb; c++)
            {
                f->work_d1[(size_t) r * (size_t) nb + (size_t) c] =
                    (double) f->F_blk[(size_t) r * (size_t) nb + (size_t) c];
            }
            tr += f->work_d1[(size_t) r * (size_t) nb + (size_t) r];
        }
        if (tr > 0.0)
        {
            double jit = 1e-10 * (tr / (double) nb);
            if (jit < 1e-18) jit = 1e-18;
            for (int r = 0; r < nb; r++) f->work_d1[(size_t) r * (size_t) nb + (size_t) r] += jit;
            if (pywfs_fish_chol_f64(f->work_d1, f->work_d2, nb) == 0)
            {
                pywfs_fish_tril_inv_f64(f->work_d2, f->work_d3, nb);
                /* (F_blk^-1)_mm = sum_{k=m}^{nb-1} (L^-1)_{k,m}^2 -> marginal precision 1/C_mm */
                for (int m = 0; m < nb; m++)
                {
                    double v = 0.0;
                    for (int k = m; k < nb; k++)
                    {
                        double e = f->work_d3[(size_t) k * (size_t) nb + (size_t) m];
                        v += e * e;
                    }
                    dst_bd[m] = (isfinite(v) && v > 1e-18) ? (float) (1.0 / v) : 0.0f;
                }
                marg_diag_ok = 1;
            }
        }
    }
    if (!marg_diag_ok)
    {
        for (int m = 0; m < nb; m++)
        {
            float d   = f->F_blk[(size_t) m * (size_t) nb + (size_t) m];
            dst_bd[m] = (isfinite(d) && d > 0.0f) ? d : 0.0f;
        }
    }

    float *dst_og2 = f->live_og2[next_slot];
    float  og_med  = coh_s;
    if (f->n_probe > 0 && f->has_cal_probe_m)
    {
        float raw[PYWFS_FISH_MAX_PROBES];
        float srt[PYWFS_FISH_MAX_PROBES];
        int   nvalid = 0;
        for (int k = 0; k < f->n_probe; k++)
        {
            int   m   = f->probe_idx[k];
            float f0  = f->cal_fish_probe_m[m] * fscale;
            float rho = (f0 > 1e-18f && isfinite(f->pr_val[k])) ? (f->pr_val[k] / f0) : def_og2;
            if (rho < 0.01f) rho = 0.01f;
            if (rho > 4.0f) rho = 4.0f;
            raw[k] = rho;
            srt[nvalid++] = sqrtf(rho);
        }
        /* 3-point edge-clamped moving average along radial order sqrt(m + 1) */
        for (int k = 0; k < f->n_probe; k++)
        {
            int km       = (k > 0) ? (k - 1) : 0;
            int kp       = (k + 1 < f->n_probe) ? (k + 1) : (f->n_probe - 1);
            f->pr_rho[k] = (raw[km] + raw[k] + raw[kp]) * (1.0f / 3.0f);
        }
        if (nvalid > 0)
        {
            qsort(srt, (size_t) nvalid, sizeof(float), pywfs_fish_cmp_f32);
            og_med = srt[nvalid / 2];
        }
        int seg = 0;
        for (int m = 0; m < f->n_mode; m++)
        {
            if (m < nb)
            {
                float f0_base = f->marginal
                                    ? f->cal_fish_m[m]
                                    : f->cal_fish_blk[(size_t) m * (size_t) nb + (size_t) m];
                float f0  = f0_base * fscale;
                float rho = (f0 > 1e-18f) ? (dst_bd[m] / f0) : def_og2;
                if (rho < 0.01f) rho = 0.01f;
                if (rho > 4.0f) rho = 4.0f;
                dst_og2[m] = rho;
            }
            else
            {
                float rm = sqrtf((float) (m + 1));
                float rv = f->pr_rho[0];
                if (rm <= f->probe_r[0])
                {
                    rv = f->pr_rho[0];
                }
                else if (rm >= f->probe_r[f->n_probe - 1])
                {
                    rv = f->pr_rho[f->n_probe - 1];
                }
                else
                {
                    while (seg + 1 < f->n_probe && f->probe_r[seg + 1] < rm) seg++;
                    float dr = f->probe_r[seg + 1] - f->probe_r[seg];
                    float t  = (dr > 1e-9f) ? ((rm - f->probe_r[seg]) / dr) : 0.0f;
                    rv       = (1.0f - t) * f->pr_rho[seg] + t * f->pr_rho[seg + 1];
                }
                dst_og2[m] = rv;
            }
        }
    }
    else
    {
        for (int m = 0; m < f->n_mode; m++) dst_og2[m] = def_og2;
        if (f->has_cal_m && nb > 0)
        {
            float srt[PYWFS_FISH_MAX_BLK];
            for (int m = 0; m < nb; m++)
            {
                float f0  = f->cal_fish_m[m] * fscale;
                float rho = (f0 > 1e-18f) ? (dst_bd[m] / f0) : def_og2;
                if (rho < 0.01f) rho = 0.01f;
                if (rho > 4.0f) rho = 4.0f;
                srt[m] = sqrtf(rho);
            }
            qsort(srt, (size_t) nb, sizeof(float), pywfs_fish_cmp_f32);
            og_med = srt[nb / 2];
        }
    }

    f->live_fscale[next_slot] = fscale;
    __atomic_store_n(&f->live_slot, next_slot, __ATOMIC_RELEASE);

    clock_gettime(CLOCK_MONOTONIC, &ts1);
    float dt_us = (float) (((double) (ts1.tv_sec - ts0.tv_sec) * 1e6) +
                           ((double) (ts1.tv_nsec - ts0.tv_nsec) * 1e-3));
    uint64_t nu = __atomic_add_fetch(&f->n_updates, 1u, __ATOMIC_RELAXED);
    float    prev_em = pywfs_fish_load_f32(&f->dt_us_ema_bits);
    float    em      = (nu == 1u) ? dt_us : (0.90f * prev_em + 0.10f * dt_us);
    pywfs_fish_store_f32(&f->dt_us_ema_bits, em);
    pywfs_fish_store_f32(&f->og_med_bits, og_med);
}

static void *pywfs_fish_coord_main(void *varg)
{
    pywfs_fisher_t *f = (pywfs_fisher_t *) varg;
    /* Initialize Fisher worker pool INSIDE coord thread so pthread_setaffinity_np pins
     * coord (worker 0) to f->base_cpu without altering the main RTI thread's CPU affinity! */
    pywfs_pool_init(&f->pool, f->n_threads, f->base_cpu);
    pywfs_pool_set_spin_us(&f->pool, 0u); /* sleep immediately between async snapshots */

    for (;;)
    {
        pthread_mutex_lock(&f->snap_mu);
        while (!f->snap_ready && !f->stop)
        {
            pthread_cond_wait(&f->snap_cv, &f->snap_mu);
        }
        if (!f->snap_ready && f->stop)
        {
            pthread_mutex_unlock(&f->snap_mu);
            break;
        }
        f->snap_ready = 0;
        f->snap_busy  = 1;
        pthread_mutex_unlock(&f->snap_mu);

        pywfs_fish_run_snapshot(f);

        pthread_mutex_lock(&f->snap_mu);
        f->snap_busy = 0;
        int done     = (f->stop && !f->snap_ready);
        pthread_mutex_unlock(&f->snap_mu);
        if (done) break;
    }

    pywfs_pool_free(&f->pool);
    return NULL;
}

/* ----------------------------------------------------------------------------
 * Public Lifecycle & Fast RT Helpers
 * ---------------------------------------------------------------------------- */

static void pywfs_fisher_drain(pywfs_fisher_t *f, uint64_t *updates_out, float *dt_us_out,
                               float *og_med_out)
{
    if (f == NULL || !f->active) return;
    if (f->coord_started)
    {
        pthread_mutex_lock(&f->snap_mu);
        f->stop = 1;
        pthread_cond_signal(&f->snap_cv);
        pthread_mutex_unlock(&f->snap_mu);
        pthread_join(f->coord_thr, NULL);
        pthread_mutex_destroy(&f->snap_mu);
        pthread_cond_destroy(&f->snap_cv);
        f->coord_started = 0;
    }
    if (updates_out != NULL) *updates_out = __atomic_load_n(&f->n_updates, __ATOMIC_RELAXED);
    if (dt_us_out != NULL) *dt_us_out = pywfs_fish_load_f32(&f->dt_us_ema_bits);
    if (og_med_out != NULL) *og_med_out = pywfs_fish_load_f32(&f->og_med_bits);
}

static void pywfs_fisher_free(pywfs_fisher_t *f)
{
    if (f == NULL || !f->active) return;
    pywfs_fisher_drain(f, NULL, NULL, NULL);
    if (f->mode >= 1)
    {
        if (f->ws != NULL)
        {
            for (int t = 0; t < f->n_threads; t++) pywfs_fish_ws_free(&f->ws[t]);
            free(f->ws);
        }
        pywfs_fish_lvlstate_free(&f->st_blk);
        if (f->eff_coarse && f->n_probe > 0)
        {
            pywfs_fish_lvlstate_free(&f->st_fine);
        }
        free(f->restr.idx);
        free(f->restr.w);
    }
    free(f->cal_fish_m);
    free(f->cal_fish_probe_m);
    free(f->cal_fish_blk);
    free(f->S_cal);
    free(f->F_tmp);
    free(f->work_d1);
    free(f->work_d2);
    free(f->work_d3);
    free(f->m2p_blk);
    free(f->probe_idx);
    free(f->probe_r);
    free(f->m2p_probe);
    free(f->J_blk);
    free(f->F_blk);
    free(f->pr_val);
    free(f->pr_rho);
    free(f->live_blk_diag[0]);
    free(f->live_blk_diag[1]);
    free(f->live_og2[0]);
    free(f->live_og2[1]);
    free(f->snap_phi);
    free(f->snap_chi);
    free(f->work_phi_c);
    free(f->work_chi_c);
    memset(f, 0, sizeof(*f));
}

static int pywfs_fisher_init(pywfs_fisher_t *f, const pywfs_fft_ctx_t *ctx, int mode,
                             int marginal, int n_blk_req, int n_probe_req, int n_threads_req,
                             int base_cpu, const float *cal_fish_m_raw, int has_cal_m,
                             const float *cal_fish_blk_raw, int cal_blk_dim,
                             const float *cal_cov_marg_raw, int cal_cov_dim,
                             const float *m2p_all_raw, IMAGE *img_blk)
{
    memset(f, 0, sizeof(*f));
    if (ctx == NULL || ctx->n_mode <= 0) return -1;

    const int nm = ctx->n_mode;
    int       nb = (n_blk_req > 0) ? n_blk_req : 64;
    if (nb > nm) nb = nm;
    if (nb > PYWFS_FISH_MAX_BLK) nb = PYWFS_FISH_MAX_BLK;

    f->ctx        = ctx;
    f->mode       = (mode >= 0 && mode <= 2) ? mode : 0;
    f->marginal   = (marginal != 0) ? 1 : 0;
    f->n_mode     = nm;
    f->n_blk      = nb;
    f->img_blk    = img_blk;
    f->live_slot  = -1;
    pywfs_fish_store_f32(&f->og_med_bits, 1.0f);
    f->eff_coarse = (f->mode == 1 && ctx->has_coarse) ? 1 : 0;

    /* Compute effective lit detector pixels (matches pywfs_ctx_init_rnull) */
    f->n_det_lit = (ctx->rnull.active && ctx->rnull.n_det_lit > 1.0f)
                       ? ctx->rnull.n_det_lit
                       : (4.0f * (float) ctx->fine.n_pup);

    /* Load/fallback unit-flux conditional m2p diagonal (exact denominator for radial OG probes)
     * and output diagonal (exact marginal 1/mode_nvar_m when marginal=1, else mode_fish_m). */
    f->cal_fish_m       = (float *) pywfs_aligned_calloc((size_t) nm, sizeof(float));
    f->cal_fish_probe_m = (float *) pywfs_aligned_calloc((size_t) nm, sizeof(float));
    if (!f->cal_fish_m || !f->cal_fish_probe_m)
    {
        f->active = 1;
        pywfs_fisher_free(f);
        return -1;
    }
    if (has_cal_m && cal_fish_m_raw != NULL)
    {
        memcpy(f->cal_fish_probe_m, cal_fish_m_raw, (size_t) nm * sizeof(float));
        f->has_cal_probe_m = 1;
    }
    else
    {
        for (int m = 0; m < nm; m++) f->cal_fish_probe_m[m] = 1.0f;
        f->has_cal_probe_m = 0;
    }

    if (f->marginal && ctx->rnull.active && ctx->rnull.mode_nvar_m != NULL)
    {
        for (int m = 0; m < nm; m++)
        {
            float v          = ctx->rnull.mode_nvar_m[m];
            f->cal_fish_m[m] = (v > 1e-18f) ? (1.0f / v) : 0.0f;
        }
        f->has_cal_m = 1;
    }
    else if (has_cal_m && cal_fish_m_raw != NULL)
    {
        memcpy(f->cal_fish_m, cal_fish_m_raw, (size_t) nm * sizeof(float));
        f->has_cal_m = 1;
    }
    else if (ctx->rnull.active && ctx->rnull.mode_nvar_m != NULL)
    {
        for (int m = 0; m < nm; m++)
        {
            float v          = ctx->rnull.mode_nvar_m[m];
            f->cal_fish_m[m] = (v > 1e-18f) ? (1.0f / v) : 0.0f;
        }
        f->has_cal_m = 1;
    }
    else
    {
        for (int m = 0; m < nm; m++) f->cal_fish_m[m] = 1.0f;
        f->has_cal_m = 0;
    }

    /* Load/compute static unit-flux Fisher block (exact Schur marginal if marginal=1 & cal_cov_marg) */
    f->cal_fish_blk = (float *) pywfs_aligned_calloc((size_t) nb * (size_t) nb, sizeof(float));
    if (f->cal_fish_blk == NULL)
    {
        f->active = 1;
        pywfs_fisher_free(f);
        return -1;
    }
    int have_exact_marg_blk = 0;
    double *L_marg_f64      = NULL;
    if (f->marginal && cal_cov_marg_raw != NULL && cal_cov_dim >= nb)
    {
        double *C_m = (double *) calloc((size_t) nb * (size_t) nb, sizeof(double));
        double *F_m = (double *) calloc((size_t) nb * (size_t) nb, sizeof(double));
        L_marg_f64  = (double *) calloc((size_t) nb * (size_t) nb, sizeof(double));
        if (C_m && F_m && L_marg_f64)
        {
            double tr = 0.0;
            for (int r = 0; r < nb; r++)
            {
                for (int c = 0; c < nb; c++)
                {
                    double v = 0.5 * ((double) cal_cov_marg_raw[(size_t) r * (size_t) cal_cov_dim +
                                                                (size_t) c] +
                                      (double) cal_cov_marg_raw[(size_t) c * (size_t) cal_cov_dim +
                                                                (size_t) r]);
                    C_m[(size_t) r * (size_t) nb + (size_t) c] = v;
                }
                tr += C_m[(size_t) r * (size_t) nb + (size_t) r];
            }
            double jit = 1e-10 * (tr / (double) nb);
            if (jit < 1e-18) jit = 1e-18;
            for (int r = 0; r < nb; r++) C_m[(size_t) r * (size_t) nb + (size_t) r] += jit;

            if (pywfs_fish_spd_inv_f64(C_m, F_m, nb) == 0 &&
                pywfs_fish_chol_f64(F_m, L_marg_f64, nb) == 0)
            {
                for (int i = 0; i < nb * nb; i++) f->cal_fish_blk[i] = (float) F_m[i];
                f->has_cal_blk      = 1;
                f->cal_blk_dim      = nb;
                have_exact_marg_blk = 1;
            }
        }
        free(C_m);
        free(F_m);
        if (!have_exact_marg_blk)
        {
            free(L_marg_f64);
            L_marg_f64 = NULL;
        }
    }
    if (!have_exact_marg_blk)
    {
        if (cal_fish_blk_raw != NULL && cal_blk_dim > 0)
        {
            int copy_d = (cal_blk_dim < nb) ? cal_blk_dim : nb;
            for (int r = 0; r < copy_d; r++)
            {
                memcpy(f->cal_fish_blk + (size_t) r * (size_t) nb,
                       cal_fish_blk_raw + (size_t) r * (size_t) cal_blk_dim,
                       (size_t) copy_d * sizeof(float));
            }
            for (int m = copy_d; m < nb; m++)
            {
                f->cal_fish_blk[(size_t) m * (size_t) nb + (size_t) m] = f->cal_fish_m[m];
            }
            f->has_cal_blk = 1;
            f->cal_blk_dim = copy_d;
        }
        else
        {
            for (int m = 0; m < nb; m++)
            {
                f->cal_fish_blk[(size_t) m * (size_t) nb + (size_t) m] = f->cal_fish_m[m];
            }
            f->has_cal_blk = 0;
            f->cal_blk_dim = 0;
        }
    }

    /* Mode 0 (static flat-WF scaled): done, zero background threads */
    if (f->mode == 0)
    {
        free(L_marg_f64);
        f->active = 1;
        return 0;
    }

    /* Live modes (1=coarse, 2=fine): build biorthogonal B_perp = (P_lo P_lo^T)^-1 P_lo if
     * marginal=1 (orthogonal to all m >= nb), else use raw m2p[0..nb-1]. */
    const pywfs_fft_level_t *blk_lv = f->eff_coarse ? &ctx->coarse : &ctx->fine;
    const pywfs_fft_level_t *fin_lv = &ctx->fine;

    float *blk_src_f = NULL;
    int    own_src_f = 0;
    if (f->marginal && ctx->p2m != NULL)
    {
        const int npf  = fin_lv->n_pup;
        const int nppf = fin_lv->n_pup_pad;
        double   *Gpp  = (double *) calloc((size_t) nb * (size_t) nb, sizeof(double));
        double   *Ginv = (double *) calloc((size_t) nb * (size_t) nb, sizeof(double));
        blk_src_f      = (float *) pywfs_aligned_calloc((size_t) nb * (size_t) npf, sizeof(float));
        if (Gpp && Ginv && blk_src_f)
        {
            double tr = 0.0;
            for (int i = 0; i < nb; i++)
            {
                const float *pi = ctx->p2m + (size_t) i * (size_t) nppf;
                for (int j = i; j < nb; j++)
                {
                    const float *pj = ctx->p2m + (size_t) j * (size_t) nppf;
                    double       s  = 0.0;
                    for (int p = 0; p < npf; p++) s += (double) pi[p] * (double) pj[p];
                    Gpp[(size_t) i * (size_t) nb + (size_t) j] = s;
                    Gpp[(size_t) j * (size_t) nb + (size_t) i] = s;
                }
                tr += Gpp[(size_t) i * (size_t) nb + (size_t) i];
            }
            double jit = 1e-10 * (tr / (double) nb);
            if (jit < 1e-18) jit = 1e-18;
            for (int i = 0; i < nb; i++) Gpp[(size_t) i * (size_t) nb + (size_t) i] += jit;

            if (pywfs_fish_spd_inv_f64(Gpp, Ginv, nb) == 0)
            {
                for (int i = 0; i < nb; i++)
                {
                    float *dst = blk_src_f + (size_t) i * (size_t) npf;
                    for (int p = 0; p < npf; p++)
                    {
                        double acc = 0.0;
                        for (int j = 0; j < nb; j++)
                        {
                            acc += Ginv[(size_t) i * (size_t) nb + (size_t) j] *
                                   (double) ctx->p2m[(size_t) j * (size_t) nppf + (size_t) p];
                        }
                        dst[p] = (float) acc;
                    }
                }
                own_src_f = 1;
            }
            else
            {
                free(blk_src_f);
                blk_src_f = NULL;
            }
        }
        else
        {
            free(blk_src_f);
            blk_src_f = NULL;
        }
        free(Gpp);
        free(Ginv);
    }

    const float *blk_rows_f = own_src_f ? blk_src_f : m2p_all_raw;
    if (blk_rows_f == NULL)
    {
        fprintf(stderr,
                "[pyWFSfft] WARNING: basis unavailable for live Fisher; falling back to mode=0\n");
        free(L_marg_f64);
        f->mode   = 0;
        f->active = 1;
        return 0;
    }

    int nth = (n_threads_req > 0) ? n_threads_req : 4;
    if (nth > PYWFS_FFT_MAX_THREADS) nth = PYWFS_FFT_MAX_THREADS;
    f->n_threads = nth;
    f->base_cpu  = base_cpu;

    if (pywfs_fish_lvlstate_init(&f->st_blk, blk_lv, f->eff_coarse ? 4.0f : 1.0f) != 0)
    {
        if (own_src_f) free(blk_src_f);
        free(L_marg_f64);
        f->active = 1;
        pywfs_fisher_free(f);
        return -1;
    }

    /* Prepare probe basis rows on blk_lv */
    f->m2p_blk =
        (float *) pywfs_aligned_calloc((size_t) nb * (size_t) blk_lv->n_pup_pad, sizeof(float));
    if (f->m2p_blk == NULL)
    {
        if (own_src_f) free(blk_src_f);
        free(L_marg_f64);
        f->active = 1;
        pywfs_fisher_free(f);
        return -1;
    }
    if (f->eff_coarse)
    {
        if (pywfs_fish_build_restrict(&f->restr, fin_lv, blk_lv) != 0)
        {
            if (own_src_f) free(blk_src_f);
            free(L_marg_f64);
            f->active = 1;
            pywfs_fisher_free(f);
            return -1;
        }
        f->work_phi_c = (float *) pywfs_aligned_calloc((size_t) blk_lv->n_pup_pad, sizeof(float));
        f->work_chi_c = (float *) pywfs_aligned_calloc((size_t) blk_lv->n_pup_pad, sizeof(float));
        if (!f->work_phi_c || !f->work_chi_c)
        {
            if (own_src_f) free(blk_src_f);
            free(L_marg_f64);
            f->active = 1;
            pywfs_fisher_free(f);
            return -1;
        }
        for (int m = 0; m < nb; m++)
        {
            pywfs_fish_apply_restrict(&f->restr,
                                      blk_rows_f + (size_t) m * (size_t) fin_lv->n_pup,
                                      f->m2p_blk + (size_t) m * (size_t) blk_lv->n_pup_pad);
        }
    }
    else
    {
        for (int m = 0; m < nb; m++)
        {
            memcpy(f->m2p_blk + (size_t) m * (size_t) fin_lv->n_pup_pad,
                   blk_rows_f + (size_t) m * (size_t) fin_lv->n_pup,
                   (size_t) fin_lv->n_pup * sizeof(float));
        }
    }
    if (own_src_f) free(blk_src_f);

    /* Optional fine-grid radial optical-gain probes spanning [n_blk .. n_mode-1] (need m2p_all_raw) */
    int rem_m = (m2p_all_raw != NULL) ? (nm - nb) : 0;
    int np    = (n_probe_req > 0 && rem_m > 0) ? n_probe_req : 0;
    if (np > rem_m) np = rem_m;
    if (np > PYWFS_FISH_MAX_PROBES) np = PYWFS_FISH_MAX_PROBES;
    f->n_probe = np;
    if (np > 0)
    {
        if (f->eff_coarse)
        {
            if (pywfs_fish_lvlstate_init(&f->st_fine, fin_lv, 1.0f) != 0)
            {
                free(L_marg_f64);
                f->active = 1;
                pywfs_fisher_free(f);
                return -1;
            }
        }
        f->probe_idx = (int *) calloc((size_t) np, sizeof(int));
        f->probe_r   = (float *) calloc((size_t) np, sizeof(float));
        f->pr_val    = (float *) calloc((size_t) np, sizeof(float));
        f->pr_rho    = (float *) calloc((size_t) np, sizeof(float));
        f->m2p_probe =
            (float *) pywfs_aligned_calloc((size_t) np * (size_t) fin_lv->n_pup_pad, sizeof(float));
        if (!f->probe_idx || !f->probe_r || !f->pr_val || !f->pr_rho || !f->m2p_probe)
        {
            free(L_marg_f64);
            f->active = 1;
            pywfs_fisher_free(f);
            return -1;
        }
        float r0 = sqrtf((float) (nb + 1));
        float r1 = sqrtf((float) nm);
        int   prev_m = nb - 1;
        for (int k = 0; k < np; k++)
        {
            int m;
            if (np == 1)
            {
                m = nb + rem_m / 2;
            }
            else if (k == 0)
            {
                m = nb;
            }
            else if (k == np - 1)
            {
                m = nm - 1;
            }
            else
            {
                float rk = r0 + (r1 - r0) * ((float) k / (float) (np - 1));
                m        = (int) lroundf(rk * rk) - 1;
            }
            if (m <= prev_m) m = prev_m + 1;
            int max_m = nm - (np - k);
            if (m > max_m) m = max_m;
            f->probe_idx[k] = m;
            f->probe_r[k]   = sqrtf((float) (m + 1));
            prev_m          = m;
            memcpy(f->m2p_probe + (size_t) k * (size_t) fin_lv->n_pup_pad,
                   m2p_all_raw + (size_t) m * (size_t) fin_lv->n_pup,
                   (size_t) fin_lv->n_pup * sizeof(float));
        }
    }

    /* Allocate Jacobian, Fisher, double-buffered RT vectors, snapshot buffers */
    f->J_blk = (float *) pywfs_aligned_calloc((size_t) nb * (size_t) f->st_blk.det_stride,
                                              sizeof(float));
    f->F_blk = (float *) pywfs_aligned_calloc((size_t) nb * (size_t) nb, sizeof(float));
    if (f->marginal)
    {
        f->work_d1 = (double *) calloc((size_t) nb * (size_t) nb, sizeof(double));
        f->work_d2 = (double *) calloc((size_t) nb * (size_t) nb, sizeof(double));
        f->work_d3 = (double *) calloc((size_t) nb * (size_t) nb, sizeof(double));
    }
    f->live_blk_diag[0] = (float *) pywfs_aligned_calloc((size_t) nb, sizeof(float));
    f->live_blk_diag[1] = (float *) pywfs_aligned_calloc((size_t) nb, sizeof(float));
    f->live_og2[0]      = (float *) pywfs_aligned_calloc((size_t) nm, sizeof(float));
    f->live_og2[1]      = (float *) pywfs_aligned_calloc((size_t) nm, sizeof(float));
    f->snap_phi         = (float *) pywfs_aligned_calloc((size_t) fin_lv->n_pup, sizeof(float));
    f->snap_chi         = (float *) pywfs_aligned_calloc((size_t) fin_lv->n_pup, sizeof(float));

    int max_n       = (fin_lv->N > blk_lv->N) ? fin_lv->N : blk_lv->N;
    int max_s       = (fin_lv->n_strips > blk_lv->n_strips) ? fin_lv->n_strips : blk_lv->n_strips;
    int max_wf_size = (fin_lv->wf_size > blk_lv->wf_size) ? fin_lv->wf_size : blk_lv->wf_size;
    int need_fftw   = (!f->st_blk.use_avx) || (np > 0 && f->eff_coarse && !f->st_fine.use_avx);

    f->ws = (pywfs_fish_ws_t *) calloc((size_t) nth, sizeof(pywfs_fish_ws_t));
    if (!f->J_blk || !f->F_blk || !f->live_blk_diag[0] || !f->live_blk_diag[1] ||
        !f->live_og2[0] || !f->live_og2[1] || !f->snap_phi || !f->snap_chi || !f->ws)
    {
        free(L_marg_f64);
        f->active = 1;
        pywfs_fisher_free(f);
        return -1;
    }
    for (int t = 0; t < nth; t++)
    {
        if (pywfs_fish_ws_init(&f->ws[t], max_n, max_s, max_wf_size, need_fftw) != 0)
        {
            free(L_marg_f64);
            f->active = 1;
            pywfs_fisher_free(f);
            return -1;
        }
    }

    /* One-time flat-WF calibration congruence S_cal = L_marg @ L_flat^-1 (exact flat-WF
     * Schur marginalization on both fine and coarse grids while preserving live nonlinearity) */
    if (have_exact_marg_blk && L_marg_f64 != NULL)
    {
        float *zphi = (float *) calloc((size_t) blk_lv->n_pup_pad, sizeof(float));
        if (zphi != NULL)
        {
            const float f_ref = 1.0e8f;
            pywfs_fish_build_ep(&f->st_blk, zphi, NULL);
            pywfs_fish_prop_1t(&f->st_blk, &f->ws[0], 0, f_ref, 0.0f, 0.0f, NULL, NULL, NULL);
            const int    npp = blk_lv->n_pup_pad;
            const size_t ds  = (size_t) f->st_blk.det_stride;
            for (int m = 0; m < nb; m++)
            {
                pywfs_fish_prop_1t(&f->st_blk, &f->ws[0], 1, 0.0f, 0.0f, 0.0f,
                                   f->m2p_blk + (size_t) m * (size_t) npp,
                                   f->J_blk + (size_t) m * ds, NULL);
            }
            double *F0_flat = (double *) calloc((size_t) nb * (size_t) nb, sizeof(double));
            double *L_flat  = (double *) calloc((size_t) nb * (size_t) nb, sizeof(double));
            double *Lf_inv  = (double *) calloc((size_t) nb * (size_t) nb, sizeof(double));
            f->S_cal        = (float *) pywfs_aligned_calloc((size_t) nb * (size_t) nb, sizeof(float));
            f->F_tmp        = (float *) pywfs_aligned_calloc((size_t) nb * (size_t) nb, sizeof(float));
            if (F0_flat && L_flat && Lf_inv && f->S_cal && f->F_tmp)
            {
                double inv_f = 1.0 / (double) f_ref;
                double tr    = 0.0;
                for (int i = 0; i < nb; i++)
                {
                    const float *ri = f->J_blk + (size_t) i * ds;
                    for (int j = i; j < nb; j++)
                    {
                        const float *rj = f->J_blk + (size_t) j * ds;
                        double       s  = 0.0;
                        for (size_t k = 0; k < ds; k++) s += (double) ri[k] * (double) rj[k];
                        s *= inv_f;
                        F0_flat[(size_t) i * (size_t) nb + (size_t) j] = s;
                        F0_flat[(size_t) j * (size_t) nb + (size_t) i] = s;
                    }
                    tr += F0_flat[(size_t) i * (size_t) nb + (size_t) i];
                }
                double jit = 1e-8 * (tr / (double) nb);
                if (jit < 1e-18) jit = 1e-18;
                for (int i = 0; i < nb; i++) F0_flat[(size_t) i * (size_t) nb + (size_t) i] += jit;

                if (pywfs_fish_chol_f64(F0_flat, L_flat, nb) == 0)
                {
                    pywfs_fish_tril_inv_f64(L_flat, Lf_inv, nb);
                    /* S_cal = L_marg @ L_flat^-1 (both lower triangular) */
                    for (int i = 0; i < nb; i++)
                    {
                        for (int j = 0; j <= i; j++)
                        {
                            double acc = 0.0;
                            for (int k = j; k <= i; k++)
                            {
                                acc += L_marg_f64[(size_t) i * (size_t) nb + (size_t) k] *
                                       Lf_inv[(size_t) k * (size_t) nb + (size_t) j];
                            }
                            f->S_cal[(size_t) i * (size_t) nb + (size_t) j] = (float) acc;
                        }
                    }
                    f->has_scal = 1;
                }
            }
            free(F0_flat);
            free(L_flat);
            free(Lf_inv);
            free(zphi);
        }
    }
    free(L_marg_f64);

    pthread_mutex_init(&f->snap_mu, NULL);
    pthread_cond_init(&f->snap_cv, NULL);
    f->active = 1;
    if (pthread_create(&f->coord_thr, NULL, pywfs_fish_coord_main, f) != 0)
    {
        pthread_mutex_destroy(&f->snap_mu);
        pthread_cond_destroy(&f->snap_cv);
        pywfs_fisher_free(f);
        return -1;
    }
    f->coord_started = 1;
    return 0;
}

/* Fast synchronous RT evaluation (~1-2 us):
 *   - Writes unregularized live Fisher diagonal [n_mode] into out_diag (if non-NULL)
 *   - In mode==0 (static), writes scaled Fisher block [n_blk x n_blk] into out_blk_static */
static inline void pywfs_fisher_eval_rt(const pywfs_fisher_t *f, float flux, float coh_s,
                                        float ron_e, float *out_diag, float *out_blk_static)
{
    if (!f->active) return;

    const float ron2     = ron_e * ron_e;
    const float i_bar    = flux / (f->n_det_lit > 1.0f ? f->n_det_lit : 1.0f);
    const float eta_phys = i_bar / (i_bar + ron2 + 1e-6f);
    const float cs       = (coh_s > 0.1f) ? coh_s : 0.1f;
    const float fscale   = (flux * eta_phys > 0.0f) ? (flux * eta_phys) : 0.0f;
    const float fc2      = fscale * cs * cs;

    if (out_diag != NULL)
    {
        int slot = __atomic_load_n(&f->live_slot, __ATOMIC_ACQUIRE);
        if (f->mode >= 1 && slot >= 0)
        {
            const float *bd   = f->live_blk_diag[slot];
            const float *og2  = f->live_og2[slot];
            float        sref = f->live_fscale[slot];
            float        frat = (sref > 1e-6f) ? (fscale / sref) : 1.0f;
            if (frat < 0.05f) frat = 0.05f;
            if (frat > 20.0f) frat = 20.0f;
            for (int m = 0; m < f->n_blk; m++)
            {
                out_diag[m] = bd[m] * frat;
            }
            for (int m = f->n_blk; m < f->n_mode; m++)
            {
                out_diag[m] = f->cal_fish_m[m] * fscale * og2[m];
            }
        }
        else
        {
            for (int m = 0; m < f->n_mode; m++)
            {
                if (!f->marginal && m < f->n_blk && f->has_cal_blk)
                {
                    out_diag[m] =
                        f->cal_fish_blk[(size_t) m * (size_t) f->n_blk + (size_t) m] * fc2;
                }
                else
                {
                    out_diag[m] = f->cal_fish_m[m] * fc2;
                }
            }
        }
    }

    if (f->mode == 0 && out_blk_static != NULL)
    {
        const size_t n2 = (size_t) f->n_blk * (size_t) f->n_blk;
        for (size_t i = 0; i < n2; i++)
        {
            out_blk_static[i] = f->cal_fish_blk[i] * fc2;
        }
    }
}

/* Non-blocking snapshot submit called AFTER publishing modevalWFS (<5 us on critical path) */
static inline void pywfs_fisher_submit_snapshot(pywfs_fisher_t *f, const float *phi_f,
                                                const float *chi_f, int solve_amp, float flux,
                                                float alpha, float ron_e, uint64_t frame_id)
{
    if (!f->active || f->mode < 1 || !f->coord_started) return;
    if (pthread_mutex_trylock(&f->snap_mu) != 0) return;
    if (!f->snap_busy)
    {
        const size_t np = (size_t) f->ctx->fine.n_pup;
        memcpy(f->snap_phi, phi_f, np * sizeof(float));
        if (solve_amp && chi_f != NULL)
        {
            memcpy(f->snap_chi, chi_f, np * sizeof(float));
        }
        f->snap_solve_amp = solve_amp;
        f->snap_flux      = flux;
        f->snap_alpha     = alpha;
        f->snap_ron_e     = ron_e;
        f->snap_frame_id  = frame_id;
        f->snap_ready     = 1;
        pthread_cond_signal(&f->snap_cv);
    }
    pthread_mutex_unlock(&f->snap_mu);
}

#endif /* PYWFS_FFT_FISHER_H */
