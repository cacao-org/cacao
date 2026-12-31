// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    pywfs_fft_dict.h
 * @brief   In-process libgric k-NN shock / petal-ambiguity warm-start dictionary for pyWFSfft
 *
 * Loads a calibrated GRIC k-NN feature dictionary (`clusterdat/` + `features.bin` or `dict_feat.fits`)
 * paired with PCA compression matrices (`dict_pca_mean.fits`, `dict_pca_mat.fits`) and coarse pupil
 * phase targets (`dict_phi_c.fits`). On shock / cold-start frames (`do_cold == 1`), maps the dark-
 * subtracted WFS frame to a flux-normalized Anscombe/Hellinger PCA descriptor, queries GRIC in-
 * process across `ctx->pool` (zero OpenMP contention, zero IPC), and reconstructs a coarse-grid
 * warm-start phase using circular/phasor island-piston IDW (`CircIDW`) + linear intra-island IDW.
 */

#ifndef PYWFS_FFT_DICT_H
#define PYWFS_FFT_DICT_H

#include "pywfs_fft_core.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PYWFS_DICT_MAX_K       32
#define PYWFS_DICT_MAX_ISLANDS 64

typedef struct pywfs_dict
{
    int active;
    int is_exact_fast; /* 1 if libgric exact SIMD fast-path is active, 0 if clustered IVF/graph */

    int N_cam;     /* Expected camera grid dimension */
    int bin_fac;   /* Spatial binning factor (e.g. 4 for 120->30 or 160->40) */
    int n_bin;     /* N_cam / bin_fac */
    int d_in;      /* n_bin * n_bin */
    int d_in_pad;  /* (d_in + 15) & ~15 */
    int d_pca;     /* PCA descriptor dimensionality (e.g. 32 or 64) */
    int n_dict;    /* Number of dictionary entries */
    int n_pup_c;   /* Coarse active pupil pixel count (must match ctx->coarse.n_pup) */

    void  *knn_handle; /* Opaque gric_knn_t* handle (NULL if built without PYWFS_HAVE_GRIC) */
    float *pca_mean;   /* [d_in_pad] mean of flux-normalized sqrt(I_bin/F) features */
    float *pca_mat;    /* [d_pca * d_in_pad] row-major padded PCA projection matrix */
    float *phi_c_bank; /* [n_dict * n_pup_c] coarse phase targets [rad] */

    /* Coarse pupil island mapping for circular/phasor petal averaging (CircIDW) */
    int     n_isl;
    uint8_t *isl_of_p;                  /* [n_pup_c] compact island index in [0..n_isl-1] */
    float    isl_inv_cnt[PYWFS_DICT_MAX_ISLANDS];

    /* Pre-allocated per-shock RT scratch buffers (zero heap allocations in compute loop) */
    float   *bin_buf;  /* [d_in_pad] */
    float   *feat_in;  /* [d_in_pad] */
    float   *q_pca;    /* [(d_pca + 15) & ~15] */
    int32_t  shard_ids[PYWFS_FFT_MAX_THREADS][PYWFS_DICT_MAX_K];
    float    shard_dists[PYWFS_FFT_MAX_THREADS][PYWFS_DICT_MAX_K];
    int      shard_counts[PYWFS_FFT_MAX_THREADS];
    int32_t  top_ids[PYWFS_DICT_MAX_K];
    float    top_dists[PYWFS_DICT_MAX_K];
} pywfs_dict_t;

/**
 * pywfs_dict_load() - Load a GRIC warm-start dictionary directory into @dict.
 * @dict:    Destination struct (zero-initialized internally).
 * @ctx:     Initialized pywfs_fft_ctx_t (must have `has_coarse == 1`).
 * @dictdir: Path to dictionary directory (containing dict_pca_mean.fits, dict_pca_mat.fits,
 *           dict_phi_c.fits, and either clusterdat/+features.bin or dict_feat.fits).
 *
 * Return: 0 on success, -1 on error (leaves dict->active == 0).
 */
int pywfs_dict_load(pywfs_dict_t *dict, const pywfs_fft_ctx_t *ctx, const char *dictdir);

/**
 * pywfs_dict_query_warmstart() - Query dictionary for a coarse-grid warm-start phase candidate.
 * @dict:        Loaded pywfs_dict_t.
 * @ctx:         Solver context providing persistent thread pool `ctx->pool`.
 * @Y_fine_2d:   Dark-subtracted fine WFS camera image [N_cam * N_cam].
 * @nth:         Maximum worker threads to use from `ctx->pool`.
 * @k_req:       Number of nearest neighbors for CircIDW reconstruction (clamped to [1..32]).
 * @max_dist:    Optional 1-NN distance OOD rejection cap (<= 0 disables distance gate).
 * @out_phi_c:   Output coarse pupil phase buffer [ctx->coarse.n_pup_pad].
 * @dist1_out:   Optional output receiving 1-NN feature distance.
 * @dt_us_out:   Optional output receiving total lookup+CircIDW wall time [us].
 *
 * Return: 1 if an in-distribution candidate was written to @out_phi_c, 0 if rejected/OOD/inactive.
 */
int pywfs_dict_query_warmstart(
    pywfs_dict_t    *dict,
    pywfs_fft_ctx_t *ctx,
    const float     *Y_fine_2d,
    int              nth,
    int              k_req,
    float            max_dist,
    float           *out_phi_c,
    float           *dist1_out,
    float           *dt_us_out);

/**
 * pywfs_dict_free() - Release all GRIC handles and resident buffers in @dict.
 */
void pywfs_dict_free(pywfs_dict_t *dict);

#ifdef __cplusplus
}
#endif

#endif /* PYWFS_FFT_DICT_H */
