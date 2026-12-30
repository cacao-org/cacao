// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    mfilt_fgate.h
 * @brief   Live Fisher-information dynamical information-gate matrix W_k for mfilt (Layer-1 add-on)
 *
 * Consumes optional unregularized live Fisher information streams from pyWFSfft:
 *   - aol<N>_wfsFishDiag  [NBmode x 1]   (1D marginal Fisher precision 1/sigma_m^2)
 *   - aol<N>_wfsFishBlk   [M_lo x M_lo]  (Schur-complement coupled Fisher block F_lo)
 *
 * Computes per-frame symmetric PSD Bayesian gate operators W_k^abs and W_k^inc via
 * eigen-subspace gating (unconditionally ||W_k||_2 <= 1), optional blind-subspace
 * anti-windup leak -leak_blind * (I - W_bar_k) * u_{k-1}, and gated PSOL innovation
 * shielding for applyEOFPF.
 */

#ifndef AOL_MFILT_FGATE_H
#define AOL_MFILT_FGATE_H

#include <stdint.h>

#include "milk_runnable.h"
#include "ImageStreamIO/ImageStruct.h"
#include "COREMOD_memory/COREMOD_memory.h"

#ifdef __cplusplus
extern "C"
{
#endif

#define MFILT_FGATE_MAX_BLK 256u

typedef struct
{
    int      enable;      /* 0/1 master switch */
    uint32_t mode;        /* 0=incremental, 1=absolute, 2=auto (abs->inc handoff) */
    int      blk_enable;  /* 1=use coupled wfsFishBlk matrix, 0=diagonal-only */
    int      psol_enable; /* 1=gate PSOL innovation using delayed EOF prediction */
    uint32_t sig_source;  /* 0=OL debiased var, 1=WFS debiased var, 2=fixed noise_max floor */
    float    gamma;       /* prior precision scale (>0, default 1.0) */
    float    noise_max;   /* optional hard noise cap [mode units] (0=off) */
    float    leak_blind;  /* extra leak on persistently blind subspace [0..0.5] */
    float    ema_alpha;   /* EMA rate for signal var & slow W_bar [1e-4..0.5] */
    float    ref_alpha;   /* slow EMA rate for F_ref in incremental mode [1e-6..0.1] */
    float    w_min;       /* minimum eigenvalue floor on W_k [0..0.95] */
    uint32_t min_period;  /* min frames between full block matrix solves (>=1) */
} MFILT_FGATE_CFG;

typedef struct
{
    uint32_t NBmode;
    uint32_t nb; /* active coupled block dimension (<= MFILT_FGATE_MAX_BLK, <= NBmode) */

    /* Input SHM streams (lazy-attached) */
    IMGID    imgfishdiag;
    IMGID    imgfishblk;
    char     fishdiag_name[STRINGMAXLEN_STREAMNAME];
    char     fishblk_name[STRINGMAXLEN_STREAMNAME];
    uint64_t diag_probe_cnt;
    uint64_t blk_probe_cnt;

    /* Output monitoring stream: aol<N>_mfgate [NBmode x 1] */
    IMGID imgmfgate;

    /* Change / warmup tracking */
    uint64_t frame_cnt;
    uint64_t last_blk_cnt0;
    uint64_t last_rebuild_frame;
    uint64_t last_mgf_cnt0;
    uint64_t mgf_updates;
    uint64_t n_updates;
    uint32_t pf_active_streak;
    int      has_ref_diag;
    int      has_ref_blk;
    int      has_w_blk;
    int      has_w_inc_blk;
    int      has_valid_w;
    float    opt_blend; /* smooth [0..1] blend when external modalopt detected */

    /* Per-mode EMA vectors [NBmode] */
    double *ema_ol_var;  /* EMA of raw (un-gated) OL^2 */
    double *ema_wfs_var; /* EMA of raw WFS error^2 */
    double *ema_nvar;    /* EMA of 1 / F_diag */
    double *fref_diag;   /* slow EMA reference Fisher diagonal */
    float  *w_diag;      /* current effective gate w_k[m] in [0, 1] */
    float  *w_inc_diag;  /* current incremental gate w_k^inc[m] in [0, 1] */
    float  *w_bar_diag;  /* slow EMA gate for blind-subspace leak */
    float  *inc_blend;   /* per-mode abs->inc blend [0..1] */
    float  *lam0;        /* current prior precision Lambda_0[m] */

    /* Coupled block buffers [nb x nb] (allocated dynamically when fishblk attaches) */
    double *fref_blk;  /* slow EMA reference Fisher block */
    float  *W_blk;     /* active controller gate matrix W_k_lo (row-major) */
    float  *W_inc_blk; /* incremental gate matrix W_k_lo^inc (for PSOL innovation) */
    float  *W_bar_blk; /* slow EMA gate matrix for blind-subspace leak */

    /* Reusable FP64 linear-algebra scratch [nb x nb] (zero heap alloc on hot path) */
    double *d_F;
    double *d_A;
    double *d_Wk;
    double *d_tmp;
    double *d_eval;  /* [nb] */
    double *d_inv_s; /* [nb] incremental eigenvalues */
    double *d_s;     /* [nb] effective controller eigenvalues */

    /* Per-frame scratch vectors [NBmode] */
    float *e_raw;
    float *e_gated;
    float *u_blind;
    float *nu_raw;
    float *nu_gated;

    /* Live output telemetry */
    float out_w_min;
    float out_w_lo_med;
    float out_w_hi_med;
    float out_dt_us;
} MFILT_FGATE_STATE;

void mfilt_fgate_init(MFILT_FGATE_STATE *fg,
                      uint32_t           NBmode,
                      uint64_t           loop_idx,
                      const char        *infishdiag_param,
                      const char        *infishblk_param);

void mfilt_fgate_reset(MFILT_FGATE_STATE *fg);

void mfilt_fgate_free(MFILT_FGATE_STATE *fg);

int mfilt_fgate_solve_block(MFILT_FGATE_STATE     *fg,
                            const float           *fblk_raw,
                            const MFILT_FGATE_CFG *cfg,
                            float                  blk_inc_blend,
                            double                 eff_ref_alpha,
                            float                 *min_eig_out);

void mfilt_fgate_update_stats_from_prev(MFILT_FGATE_STATE     *fg,
                                        const float           *ol_raw,
                                        const float           *wfs_err_raw,
                                        const MFILT_FGATE_CFG *cfg);

void mfilt_fgate_step_update(MFILT_FGATE_STATE     *fg,
                             const MFILT_FGATE_CFG *cfg,
                             const float           *pf_stat,
                             int                    use_pf,
                             int                    comp_ol,
                             uint64_t               mgf_cnt0,
                             IMAGE                 *imgarr,
                             long                   nimg,
                             int (*attach_fn)(const char *, IMGID *, IMAGE *, long));

void mfilt_fgate_apply_ctrl(MFILT_FGATE_STATE     *fg,
                            const MFILT_FGATE_CFG *cfg,
                            const float           *u_prev);

void mfilt_fgate_apply_psol(MFILT_FGATE_STATE     *fg,
                            const MFILT_FGATE_CFG *cfg,
                            const float           *pf_b0,
                            const float           *pf_b1,
                            const float           *pf_stat,
                            float                  latfrac,
                            int                    latint,
                            float                 *ol_out);

#ifdef __cplusplus
}
#endif

#endif /* AOL_MFILT_FGATE_H */
