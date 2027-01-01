// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

#ifndef _GNU_SOURCE
#    define _GNU_SOURCE
#endif

/**
 * @file    pywfs_fft_dict.c
 * @brief   In-process libgric k-NN shock / petal-ambiguity warm-start dictionary engine
 */

#include "pywfs_fft_dict.h"

#include <fitsio.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#ifdef PYWFS_HAVE_GRIC
#    include <gric/gric_knn.h>
#endif

static float *pywfs_dict_load_fits_f32(const char *path, long *nx_out, long *ny_out)
{
    fitsfile *fptr   = NULL;
    int       status = 0;
    if (fits_open_file(&fptr, path, READONLY, &status) != 0)
    {
        fprintf(stderr, "[pyWFSfft/dict] ERROR: cannot open FITS '%s' (cfitsio=%d)\n", path, status);
        return NULL;
    }
    int  naxis    = 0;
    long naxes[4] = { 1, 1, 1, 1 };
    fits_get_img_dim(fptr, &naxis, &status);
    fits_get_img_size(fptr, 4, naxes, &status);
    if (status != 0 || naxis < 1)
    {
        fits_close_file(fptr, &status);
        return NULL;
    }
    long   nx    = naxes[0];
    long   ny    = (naxis >= 2) ? naxes[1] : 1;
    size_t nelem = (size_t) nx * (size_t) ny;
    float *buf   = (float *) pywfs_aligned_calloc(nelem, sizeof(float));
    if (buf == NULL)
    {
        fits_close_file(fptr, &status);
        return NULL;
    }
    long fpixel[4] = { 1, 1, 1, 1 };
    int  anynul    = 0;
    fits_read_pix(fptr, TFLOAT, fpixel, (LONGLONG) nelem, NULL, buf, &anynul, &status);
    fits_close_file(fptr, &status);
    if (status != 0)
    {
        free(buf);
        return NULL;
    }
    if (nx_out != NULL) *nx_out = nx;
    if (ny_out != NULL) *ny_out = ny;
    return buf;
}

static int pywfs_dict_is_dir(const char *path)
{
    struct stat st;
    return (stat(path, &st) == 0 && S_ISDIR(st.st_mode)) ? 1 : 0;
}

int pywfs_dict_load(pywfs_dict_t *dict, const pywfs_fft_ctx_t *ctx, const char *dictdir)
{
    if (dict == NULL || ctx == NULL || dictdir == NULL || dictdir[0] == '\0')
    {
        return -1;
    }
    memset(dict, 0, sizeof(*dict));

#ifndef PYWFS_HAVE_GRIC
    fprintf(stderr,
            "[pyWFSfft/dict] WARNING: built without libgric (PYWFS_HAVE_GRIC=0); "
            "ignoring dictdir='%s'\n",
            dictdir);
    return -1;
#else
    if (!ctx->has_coarse || ctx->coarse.n_pup <= 0)
    {
        fprintf(stderr, "[pyWFSfft/dict] ERROR: coarse grid required for dictionary warm-start\n");
        return -1;
    }

    char f_mean[512], f_mat[512], f_phic[512], f_cldir[512], f_bin[512], f_feat[512];
    snprintf(f_mean, sizeof(f_mean), "%s/dict_pca_mean.fits", dictdir);
    snprintf(f_mat, sizeof(f_mat), "%s/dict_pca_mat.fits", dictdir);
    snprintf(f_phic, sizeof(f_phic), "%s/dict_phi_c.fits", dictdir);
    snprintf(f_cldir, sizeof(f_cldir), "%s/clusterdat", dictdir);
    snprintf(f_bin, sizeof(f_bin), "%s/features.bin", dictdir);
    snprintf(f_feat, sizeof(f_feat), "%s/dict_feat.fits", dictdir);

    long   mx = 0, my = 0, px = 0, py = 0, cx = 0, cy = 0;
    float *mean_raw = pywfs_dict_load_fits_f32(f_mean, &mx, &my);
    float *mat_raw  = pywfs_dict_load_fits_f32(f_mat, &px, &py);
    float *phic_raw = pywfs_dict_load_fits_f32(f_phic, &cx, &cy);
    if (mean_raw == NULL || mat_raw == NULL || phic_raw == NULL)
    {
        free(mean_raw);
        free(mat_raw);
        free(phic_raw);
        return -1;
    }

    long d_in  = mx * my;
    int  n_bin = (int) lrint(sqrt((double) d_in));
    if (n_bin <= 0 || (long) n_bin * (long) n_bin != d_in ||
        ctx->fine.N_cam % n_bin != 0 || px != d_in || py <= 0 ||
        cx != (long) ctx->coarse.n_pup || cy <= 0)
    {
        fprintf(stderr,
                "[pyWFSfft/dict] ERROR: shape mismatch in '%s': mean=%ldx%ld, mat=%ldx%ld, "
                "phi_c=%ldx%ld (expected N_cam=%d divisible by n_bin, n_pup_c=%d)\n",
                dictdir, mx, my, px, py, cx, cy, ctx->fine.N_cam, ctx->coarse.n_pup);
        free(mean_raw);
        free(mat_raw);
        free(phic_raw);
        return -1;
    }

    dict->N_cam    = ctx->fine.N_cam;
    dict->n_bin    = n_bin;
    dict->bin_fac  = ctx->fine.N_cam / n_bin;
    dict->d_in     = (int) d_in;
    dict->d_in_pad = (dict->d_in + 15) & ~15;
    dict->d_pca    = (int) py;
    dict->n_dict   = (int) cy;
    dict->n_pup_c  = ctx->coarse.n_pup;

    /* Open GRIC k-NN index: prefer native Pass-1 clusterdat/ + features.bin, fallback to dict_feat.fits */
    gric_knn_config_t kcfg;
    gric_knn_config_default(&kcfg);
    kcfg.ncpu = 1; /* Parallelism is driven deterministically via ctx->pool shards */

    gric_knn_t *knn = NULL;
    if (pywfs_dict_is_dir(f_cldir) && access(f_bin, R_OK) == 0)
    {
        knn = gric_knn_open(f_cldir, f_bin, &kcfg);
        if (knn == NULL)
        {
            fprintf(stderr, "[pyWFSfft/dict] WARNING: gric_knn_open('%s','%s') failed; checking dict_feat.fits\n",
                    f_cldir, f_bin);
        }
    }
    if (knn == NULL && access(f_feat, R_OK) == 0)
    {
        long   fx = 0, fy = 0;
        float *feat_raw = pywfs_dict_load_fits_f32(f_feat, &fx, &fy);
        if (feat_raw != NULL)
        {
            if (fx == (long) dict->d_pca && fy == (long) dict->n_dict)
            {
                knn = gric_knn_open_memory_f32(feat_raw, (size_t) fy, (size_t) fx, &kcfg);
            }
            free(feat_raw);
        }
    }
    if (knn == NULL || gric_knn_get_num_frames(knn) != (int64_t) dict->n_dict ||
        gric_knn_get_ndim(knn) != (int64_t) dict->d_pca)
    {
        fprintf(stderr, "[pyWFSfft/dict] ERROR: failed to open matching libgric k-NN index in '%s'\n",
                dictdir);
        if (knn != NULL)
        {
            gric_knn_close(knn);
        }
        free(mean_raw);
        free(mat_raw);
        free(phic_raw);
        return -1;
    }

    dict->knn_handle    = (void *) knn;
    dict->is_exact_fast = gric_knn_is_exact_fast(knn);

    /* Pack 64-byte aligned PCA mean & matrix with zero-padded columns for AVX-512 GEMV */
    dict->pca_mean = (float *) pywfs_aligned_calloc((size_t) dict->d_in_pad, sizeof(float));
    dict->pca_mat =
        (float *) pywfs_aligned_calloc((size_t) dict->d_pca * (size_t) dict->d_in_pad, sizeof(float));
    dict->bin_buf  = (float *) pywfs_aligned_calloc((size_t) dict->d_in_pad, sizeof(float));
    dict->feat_in  = (float *) pywfs_aligned_calloc((size_t) dict->d_in_pad, sizeof(float));
    int d_pca_pad  = (dict->d_pca + 15) & ~15;
    dict->q_pca    = (float *) pywfs_aligned_calloc((size_t) d_pca_pad, sizeof(float));
    dict->isl_of_p = (uint8_t *) calloc((size_t) dict->n_pup_c, sizeof(uint8_t));
    if (!dict->pca_mean || !dict->pca_mat || !dict->bin_buf || !dict->feat_in || !dict->q_pca ||
        !dict->isl_of_p)
    {
        free(mean_raw);
        free(mat_raw);
        free(phic_raw);
        pywfs_dict_free(dict);
        return -1;
    }

    memcpy(dict->pca_mean, mean_raw, (size_t) dict->d_in * sizeof(float));
    for (int r = 0; r < dict->d_pca; r++)
    {
        memcpy(dict->pca_mat + (size_t) r * (size_t) dict->d_in_pad,
               mat_raw + (size_t) r * (size_t) dict->d_in, (size_t) dict->d_in * sizeof(float));
    }
    dict->phi_c_bank = phic_raw;
    free(mean_raw);
    free(mat_raw);

    /* Build compact coarse-pupil island mapping for Circular/Phasor Island IDW (CircIDW) */
    int q_map[256];
    int q_cnt[PYWFS_DICT_MAX_ISLANDS];
    for (int i = 0; i < 256; i++) q_map[i] = -1;
    for (int i = 0; i < PYWFS_DICT_MAX_ISLANDS; i++) q_cnt[i] = 0;
    int n_isl = 0;

    for (int p = 0; p < dict->n_pup_c; p++)
    {
        uint8_t raw_q = (ctx->coarse.wf_quad != NULL) ? ctx->coarse.wf_quad[ctx->coarse.pup_yx[p]] : 0u;
        int     idx   = q_map[raw_q];
        if (idx < 0)
        {
            if (n_isl < PYWFS_DICT_MAX_ISLANDS)
            {
                idx          = n_isl++;
                q_map[raw_q] = idx;
            }
            else
            {
                idx = 0;
            }
        }
        dict->isl_of_p[p] = (uint8_t) idx;
        q_cnt[idx]++;
    }
    dict->n_isl = (n_isl > 0) ? n_isl : 1;
    for (int q = 0; q < dict->n_isl; q++)
    {
        dict->isl_inv_cnt[q] = (q_cnt[q] > 0) ? (1.0f / (float) q_cnt[q]) : 0.0f;
    }

    dict->active = 1;
    fprintf(stderr,
            "[pyWFSfft/dict] Loaded GRIC dictionary '%s': N=%d, bin=%d (%dx%d->PCA-%d), "
            "n_pup_c=%d, islands=%d, backend=%s\n",
            dictdir, dict->n_dict, dict->bin_fac, dict->n_bin, dict->n_bin, dict->d_pca,
            dict->n_pup_c, dict->n_isl, dict->is_exact_fast ? "libgric-exact-SIMD" : "libgric-clustered");
    return 0;
#endif
}

#ifdef PYWFS_HAVE_GRIC
typedef struct
{
    pywfs_dict_t *dict;
    int           k;
} pywfs_dict_shard_arg_t;

static void pywfs_dict_knn_shard_task(int tid, int nth, void *varg)
{
    pywfs_dict_shard_arg_t *a    = (pywfs_dict_shard_arg_t *) varg;
    pywfs_dict_t           *dict = a->dict;
    int                     cnt  = 0;
    (void) gric_knn_query_shard_f32((gric_knn_t *) dict->knn_handle, dict->q_pca, a->k, tid, nth,
                                    dict->shard_ids[tid], dict->shard_dists[tid], &cnt);
    dict->shard_counts[tid] = cnt;
}
#endif

static void pywfs_dict_extract_pca_feat(pywfs_dict_t *dict, const float *Y_fine_2d)
{
    const int N    = dict->N_cam;
    const int bf   = dict->bin_fac;
    const int nb   = dict->n_bin;
    const int d_in = dict->d_in;

    /* Sum signed camera pixels inside each bin_fac x bin_fac block FIRST and clamp only after
     * binning so zero-mean readout noise on dark pixels averages down rather than rectifying
     * into a positive Hellinger pedestal against the noiseless simulated dictionary. */
    double fsum = 0.0;
    if (bf == 4)
    {
        for (int by = 0; by < nb; by++)
        {
            const float *r0  = Y_fine_2d + (size_t) (by * 4 + 0) * (size_t) N;
            const float *r1  = Y_fine_2d + (size_t) (by * 4 + 1) * (size_t) N;
            const float *r2  = Y_fine_2d + (size_t) (by * 4 + 2) * (size_t) N;
            const float *r3  = Y_fine_2d + (size_t) (by * 4 + 3) * (size_t) N;
            float       *dst = dict->bin_buf + (size_t) by * (size_t) nb;
            for (int bx = 0; bx < nb; bx++)
            {
                int   x0 = bx * 4;
                float s  = (r0[x0 + 0] + r0[x0 + 1] + r0[x0 + 2] + r0[x0 + 3]) +
                           (r1[x0 + 0] + r1[x0 + 1] + r1[x0 + 2] + r1[x0 + 3]) +
                           (r2[x0 + 0] + r2[x0 + 1] + r2[x0 + 2] + r2[x0 + 3]) +
                           (r3[x0 + 0] + r3[x0 + 1] + r3[x0 + 2] + r3[x0 + 3]);
                if (s < 0.0f) s = 0.0f;
                dst[bx] = s;
                fsum += (double) s;
            }
        }
    }
    else
    {
        for (int by = 0; by < nb; by++)
        {
            float *dst = dict->bin_buf + (size_t) by * (size_t) nb;
            for (int bx = 0; bx < nb; bx++)
            {
                float s = 0.0f;
                for (int dy = 0; dy < bf; dy++)
                {
                    const float *row = Y_fine_2d + (size_t) (by * bf + dy) * (size_t) N + bx * bf;
                    for (int dx = 0; dx < bf; dx++)
                    {
                        s += row[dx];
                    }
                }
                if (s < 0.0f) s = 0.0f;
                dst[bx] = s;
                fsum += (double) s;
            }
        }
    }

    const float inv_f = (fsum > 1e-12) ? (float) (1.0 / fsum) : 0.0f;
#if defined(__AVX512F__)
    {
        const __m512 vinv = _mm512_set1_ps(inv_f);
        const __m512 vz   = _mm512_setzero_ps();
        int          i    = 0;
        for (; i + 15 < d_in; i += 16)
        {
            __m512 v = _mm512_max_ps(_mm512_mul_ps(_mm512_load_ps(dict->bin_buf + i), vinv), vz);
            _mm512_store_ps(dict->feat_in + i,
                            _mm512_sub_ps(_mm512_sqrt_ps(v), _mm512_load_ps(dict->pca_mean + i)));
        }
        for (; i < d_in; i++)
        {
            float v = dict->bin_buf[i] * inv_f;
            dict->feat_in[i] = ((v > 0.0f) ? sqrtf(v) : 0.0f) - dict->pca_mean[i];
        }
    }
#else
    for (int i = 0; i < d_in; i++)
    {
        float v = dict->bin_buf[i] * inv_f;
        dict->feat_in[i] = ((v > 0.0f) ? sqrtf(v) : 0.0f) - dict->pca_mean[i];
    }
#endif
    for (int i = d_in; i < dict->d_in_pad; i++)
    {
        dict->feat_in[i] = 0.0f;
    }

    /* Project centered Hellinger feature onto PCA basis [d_pca x d_in_pad] (4-row unrolled AVX-512) */
    const int d_pad = dict->d_in_pad;
#if defined(__AVX512F__)
    int r = 0;
    for (; r + 4 <= dict->d_pca; r += 4)
    {
        const float *m0 = dict->pca_mat + (size_t) (r + 0) * (size_t) d_pad;
        const float *m1 = m0 + d_pad;
        const float *m2 = m1 + d_pad;
        const float *m3 = m2 + d_pad;
        __m512       s0 = _mm512_setzero_ps();
        __m512       s1 = _mm512_setzero_ps();
        __m512       s2 = _mm512_setzero_ps();
        __m512       s3 = _mm512_setzero_ps();
        for (int c = 0; c < d_pad; c += 16)
        {
            __m512 fx = _mm512_load_ps(dict->feat_in + c);
            s0        = _mm512_fmadd_ps(_mm512_load_ps(m0 + c), fx, s0);
            s1        = _mm512_fmadd_ps(_mm512_load_ps(m1 + c), fx, s1);
            s2        = _mm512_fmadd_ps(_mm512_load_ps(m2 + c), fx, s2);
            s3        = _mm512_fmadd_ps(_mm512_load_ps(m3 + c), fx, s3);
        }
        dict->q_pca[r + 0] = _mm512_reduce_add_ps(s0);
        dict->q_pca[r + 1] = _mm512_reduce_add_ps(s1);
        dict->q_pca[r + 2] = _mm512_reduce_add_ps(s2);
        dict->q_pca[r + 3] = _mm512_reduce_add_ps(s3);
    }
    for (; r < dict->d_pca; r++)
    {
        const float *row  = dict->pca_mat + (size_t) r * (size_t) d_pad;
        __m512       acc0 = _mm512_setzero_ps();
        for (int c = 0; c < d_pad; c += 16)
        {
            acc0 = _mm512_fmadd_ps(_mm512_load_ps(row + c), _mm512_load_ps(dict->feat_in + c), acc0);
        }
        dict->q_pca[r] = _mm512_reduce_add_ps(acc0);
    }
#else
    for (int r = 0; r < dict->d_pca; r++)
    {
        const float *row = dict->pca_mat + (size_t) r * (size_t) d_pad;
        float        acc = 0.0f;
        for (int c = 0; c < d_in; c++)
        {
            acc += row[c] * dict->feat_in[c];
        }
        dict->q_pca[r] = acc;
    }
#endif
}

int pywfs_dict_query_warmstart(
    pywfs_dict_t    *dict,
    pywfs_fft_ctx_t *ctx,
    const float     *Y_fine_2d,
    int              nth,
    int              k_req,
    float            max_dist,
    float           *out_phi_c,
    float           *dist1_out,
    float           *dt_us_out)
{
    if (dict == NULL || !dict->active || ctx == NULL || Y_fine_2d == NULL || out_phi_c == NULL)
    {
        return 0;
    }

#ifndef PYWFS_HAVE_GRIC
    (void) nth;
    (void) k_req;
    (void) max_dist;
    (void) dist1_out;
    (void) dt_us_out;
    return 0;
#else
    struct timespec ts0, ts1;
    clock_gettime(CLOCK_MONOTONIC, &ts0);

    int k = (k_req > 0) ? k_req : 5;
    if (k > PYWFS_DICT_MAX_K) k = PYWFS_DICT_MAX_K;
    if (k > dict->n_dict) k = dict->n_dict;

    /* 1. Extract flux-normalized Hellinger + PCA descriptor */
    pywfs_dict_extract_pca_feat(dict, Y_fine_2d);

    /* 2. Query libgric k-NN (sharded across ctx->pool on exact SIMD fast-path; zero OpenMP) */
    int n_found = 0;
    int nth_knn = nth;
    if (nth_knn < 1) nth_knn = 1;
    if (nth_knn > ctx->pool.nthreads) nth_knn = ctx->pool.nthreads;
    if (nth_knn > 8) nth_knn = 8;
    if (!dict->is_exact_fast || dict->n_dict <= 16384)
    {
        /* Single-thread AVX-512/AVX2 exact scan takes ~10-20 us for N<=16k and avoids
         * multi-process worker-pool wakeup/futex contention under full AO load. */
        nth_knn = 1;
    }

    if (nth_knn <= 1)
    {
        if (gric_knn_query_f32((gric_knn_t *) dict->knn_handle, dict->q_pca, k, dict->top_ids,
                               dict->top_dists, &n_found) != GRIC_SUCCESS)
        {
            return 0;
        }
    }
    else
    {
        pywfs_dict_shard_arg_t sarg = { dict, k };
        pywfs_pool_run(&ctx->pool, nth_knn, pywfs_dict_knn_shard_task, &sarg);

        const int32_t *id_ptrs[PYWFS_FFT_MAX_THREADS];
        const float   *ds_ptrs[PYWFS_FFT_MAX_THREADS];
        for (int t = 0; t < nth_knn; t++)
        {
            id_ptrs[t] = dict->shard_ids[t];
            ds_ptrs[t] = dict->shard_dists[t];
        }
        if (gric_knn_merge_topk_f32(nth_knn, id_ptrs, ds_ptrs, dict->shard_counts, k,
                                    dict->top_ids, dict->top_dists, &n_found) != GRIC_SUCCESS)
        {
            return 0;
        }
    }

    if (n_found <= 0)
    {
        return 0;
    }

    float d1 = dict->top_dists[0];
    if (dist1_out != NULL) *dist1_out = d1;

    if (max_dist > 0.0f && d1 > max_dist)
    {
        clock_gettime(CLOCK_MONOTONIC, &ts1);
        if (dt_us_out != NULL)
        {
            *dt_us_out = (float) (((double) (ts1.tv_sec - ts0.tv_sec) * 1e6) +
                                  ((double) (ts1.tv_nsec - ts0.tv_nsec) * 1e-3));
        }
        return 0;
    }

    /* 3. Circular/Phasor Island-Piston IDW (CircIDW, alpha=2) + linear intra-island IDW */
    double w[PYWFS_DICT_MAX_K];
    double wsum = 0.0;
    if (d1 < 1e-6f || n_found == 1)
    {
        w[0] = 1.0;
        for (int j = 1; j < n_found; j++) w[j] = 0.0;
        wsum = 1.0;
    }
    else
    {
        const double eps2 = 1e-8;
        for (int j = 0; j < n_found; j++)
        {
            double dj = (double) dict->top_dists[j];
            w[j]      = 1.0 / (dj * dj + eps2);
            wsum += w[j];
        }
    }
    const double inv_w = 1.0 / ((wsum > 1e-30) ? wsum : 1.0);
    for (int j = 0; j < n_found; j++) w[j] *= inv_w;

    const int      np    = dict->n_pup_c;
    const int      n_isl = dict->n_isl;
    const uint8_t *iq    = dict->isl_of_p;

    double cos_s[PYWFS_DICT_MAX_ISLANDS] = { 0.0 };
    double sin_s[PYWFS_DICT_MAX_ISLANDS] = { 0.0 };
    float  p0_isl[PYWFS_DICT_MAX_ISLANDS] = { 0.0f };
    memset(out_phi_c, 0, (size_t) ctx->coarse.n_pup_pad * sizeof(float));

    for (int j = 0; j < n_found; j++)
    {
        if (w[j] <= 0.0) continue;
        int32_t id = dict->top_ids[j];
        if (id < 0 || id >= dict->n_dict) continue;
        const float *phi_j = dict->phi_c_bank + (size_t) id * (size_t) np;

        float mean_q[PYWFS_DICT_MAX_ISLANDS] = { 0.0f };
        for (int p = 0; p < np; p++)
        {
            mean_q[iq[p]] += phi_j[p];
        }
        for (int q = 0; q < n_isl; q++)
        {
            mean_q[q] *= dict->isl_inv_cnt[q];
            if (j == 0) p0_isl[q] = mean_q[q];
            cos_s[q] += w[j] * cos((double) mean_q[q]);
            sin_s[q] += w[j] * sin((double) mean_q[q]);
        }

        const float wj = (float) w[j];
        for (int p = 0; p < np; p++)
        {
            out_phi_c[p] += wj * (phi_j[p] - mean_q[iq[p]]);
        }
    }

    float p_hat[PYWFS_DICT_MAX_ISLANDS];
    for (int q = 0; q < n_isl; q++)
    {
        double mag2 = cos_s[q] * cos_s[q] + sin_s[q] * sin_s[q];
        p_hat[q]    = (mag2 > 1e-10) ? (float) atan2(sin_s[q], cos_s[q]) : p0_isl[q];
    }
    for (int p = 0; p < np; p++)
    {
        out_phi_c[p] += p_hat[iq[p]];
    }
    for (int p = np; p < ctx->coarse.n_pup_pad; p++)
    {
        out_phi_c[p] = 0.0f;
    }

    clock_gettime(CLOCK_MONOTONIC, &ts1);
    if (dt_us_out != NULL)
    {
        *dt_us_out = (float) (((double) (ts1.tv_sec - ts0.tv_sec) * 1e6) +
                              ((double) (ts1.tv_nsec - ts0.tv_nsec) * 1e-3));
    }
    return 1;
#endif
}

void pywfs_dict_free(pywfs_dict_t *dict)
{
    if (dict == NULL)
    {
        return;
    }
#ifdef PYWFS_HAVE_GRIC
    if (dict->knn_handle != NULL)
    {
        gric_knn_close((gric_knn_t *) dict->knn_handle);
        dict->knn_handle = NULL;
    }
#endif
    free(dict->pca_mean);
    free(dict->pca_mat);
    free(dict->phi_c_bank);
    free(dict->isl_of_p);
    free(dict->bin_buf);
    free(dict->feat_in);
    free(dict->q_pca);
    memset(dict, 0, sizeof(*dict));
}
