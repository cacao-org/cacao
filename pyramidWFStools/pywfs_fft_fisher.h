// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    pywfs_fft_fisher.h
 * @brief   Unregularized modal Fisher diagonal & async live nonlinear Fisher block engine
 *
 * Thin public API companion to `pywfs_fft_core.h` backed by `pywfs_fft_fisher_prop.c` and
 * `pywfs_fft_fisher.c` (with fast critical-path RT helpers kept inline).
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

#include <pthread.h>
#include <stdint.h>
#include <string.h>

#include "ImageStreamIO/ImageStreamIO.h"
#include "pywfs_fft_core.h"

#ifdef __cplusplus
extern "C"
{
#endif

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
    float  *cal_fish_m;       /* [n_mode] output-basis diag (marginal 1/nvar if marginal=1) */
    float  *cal_fish_probe_m; /* [n_mode] conditional m2p diag for normalizing radial OG probes */
    float  *cal_fish_blk;     /* [n_blk * n_blk] */
    float  *S_cal;            /* [n_blk * n_blk] lower-tri congruence L_marg L_flat^-1 */
    float  *F_tmp;            /* [n_blk * n_blk] scratch for S_cal @ F_blk @ S_cal^T */
    double *work_d1;          /* [n_blk * n_blk] FP64 scratch for marginal diag 1/(F_blk^-1)_mm */
    double *work_d2;          /* [n_blk * n_blk] */
    double *work_d3;          /* [n_blk * n_blk] */
    float   n_det_lit;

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
 * Public Lifecycle API (implemented in pywfs_fft_fisher.c)
 * ---------------------------------------------------------------------------- */

int  pywfs_fisher_init(pywfs_fisher_t        *f,
                       const pywfs_fft_ctx_t *ctx,
                       int                    mode,
                       int                    marginal,
                       int                    n_blk_req,
                       int                    n_probe_req,
                       int                    n_threads_req,
                       int                    base_cpu,
                       const float           *cal_fish_m_raw,
                       int                    has_cal_m,
                       const float           *cal_fish_blk_raw,
                       int                    cal_blk_dim,
                       const float           *cal_cov_marg_raw,
                       int                    cal_cov_dim,
                       const float           *m2p_all_raw,
                       IMAGE                 *img_blk);
void pywfs_fisher_drain(pywfs_fisher_t *f,
                        uint64_t       *updates_out,
                        float          *dt_us_out,
                        float          *og_med_out);
void pywfs_fisher_free(pywfs_fisher_t *f);

/* ----------------------------------------------------------------------------
 * Fast Lock-Free Telemetry & RT Critical-Path Inline Helpers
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

/* Fast synchronous RT evaluation (~1-2 us):
 *   - Writes unregularized live Fisher diagonal [n_mode] into out_diag (if non-NULL)
 *   - In mode==0 (static), writes scaled Fisher block [n_blk x n_blk] into out_blk_static */
static inline void pywfs_fisher_eval_rt(const pywfs_fisher_t *f,
                                        float                 flux,
                                        float                 coh_s,
                                        float                 ron_e,
                                        float                *out_diag,
                                        float                *out_blk_static)
{
    if (!f->active)
    {
        return;
    }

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
            if (frat < 0.05f)
            {
                frat = 0.05f;
            }
            if (frat > 20.0f)
            {
                frat = 20.0f;
            }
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
static inline void pywfs_fisher_submit_snapshot(pywfs_fisher_t *f,
                                                const float    *phi_f,
                                                const float    *chi_f,
                                                int             solve_amp,
                                                float           flux,
                                                float           alpha,
                                                float           ron_e,
                                                uint64_t        frame_id)
{
    if (!f->active || f->mode < 1 || !f->coord_started)
    {
        return;
    }
    if (pthread_mutex_trylock(&f->snap_mu) != 0)
    {
        return;
    }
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

#ifdef __cplusplus
}
#endif

#endif /* PYWFS_FFT_FISHER_H */
