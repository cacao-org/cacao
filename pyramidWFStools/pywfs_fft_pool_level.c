// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

#ifndef _GNU_SOURCE
#    define _GNU_SOURCE
#endif

/**
 * @file    pywfs_fft_pool_level.c
 * @brief   Cache-line-isolated thread pool and single-grid Cal-FFT-GN level lifecycle
 */

#include "pywfs_fft_internal.h"

static void *pywfs_pool_worker(void *varg)
{
    pywfs_fft_pool_t *pool = (pywfs_fft_pool_t *) ((void **) varg)[0];
    int               tid  = *(int *) ((void **) varg)[1];
    uint64_t          seen = 0u;

    for (;;)
    {
        uint64_t       g     = 0u;
        uint64_t       spins = 0u;
        while ((g = atomic_load_explicit(&pool->go[tid][0], memory_order_acquire)) == seen)
        {
            const uint64_t limit =
                atomic_load_explicit(&pool->in_frame, memory_order_acquire)
                    ? pool->spin_iters
                    : pool->inter_spin_iters;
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

void pywfs_pool_set_spin_us(pywfs_fft_pool_t *pool, uint32_t spin_us)
{
    /* ~60 pause instructions ~= 1 us on modern x86-64 (AMD Zen 4/5, Intel SPR/EMR) */
    uint64_t iters         = (uint64_t) spin_us * 60ULL;
    pool->spin_iters       = iters;
    pool->inter_spin_iters = iters;
}

void pywfs_pool_set_inter_spin_us(pywfs_fft_pool_t *pool, uint32_t spin_us)
{
    pool->inter_spin_iters = (uint64_t) spin_us * 60ULL;
}

int pywfs_pool_init(pywfs_fft_pool_t *pool, int nthreads, int base_cpu)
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
    atomic_init(&pool->in_frame, 0);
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

void pywfs_pool_free(pywfs_fft_pool_t *pool)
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

int pywfs_level_init_ex(
    pywfs_fft_level_t *lv,
    int                N,
    int                N_cam,
    const float       *pup_amp_2d,
    const uint8_t     *pup_mask_2d,
    const float       *mfoc_re_2d,
    const float       *mfoc_im_2d,
    const float       *pg_2d,
    const float       *i_inc_2d)
{
    memset(lv, 0, sizeof(*lv));
    if (N < 16 || (N % 2) != 0 || N_cam < 8 || (N_cam % 2) != 0 ||
        (N != N_cam && N != 2 * N_cam))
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
    lv->N_cam    = N_cam;
    lv->osamp    = N / N_cam;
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
    lv->m_U      = (uint16_t *) pywfs_aligned_calloc((size_t) lv->n_chunks, sizeof(uint16_t));
    lv->m_D      = (uint16_t *) pywfs_aligned_calloc((size_t) lv->n_chunks, sizeof(uint16_t));
    lv->chunk_p0 = (int32_t *) pywfs_aligned_calloc((size_t) (lv->n_chunks + 1), sizeof(int32_t));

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

    {
        int p_cur = 0;
        for (int ch = 0; ch < lv->n_chunks; ch++)
        {
            const int off = ch * 16;
            while (p_cur < n_pup && lv->pup_2d_i[p_cur] < off)
            {
                p_cur++;
            }
            lv->chunk_p0[ch] = p_cur;
            uint16_t ma = 0u, ml = 0u, mr = 0u, mu = 0u, md = 0u;
            for (int l = 0; l < 16; l++)
            {
                int     i2d = off + l;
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
        lv->chunk_p0[lv->n_chunks] = n_pup;
    }

    /* Build generic multi-island spider-boundary junction SPD Laplacian weights.
     * Detects pixels pinched near BOTH an inter-island gap (spider) AND another opaque edge
     * (CO or outer rim) purely from `wf_quad` and local same-island fill fraction, scaled
     * by effective pupil diameter D_pup. Exact zero-op on any 1-island unobstructed pupil. */
    lv->has_junc_reg   = 0;
    lv->junc_lam_scale = 0.0f;
    if (n_pup > 0)
    {
        int isl_seen[8] = { 0 };
        int n_isl       = 0;
        for (int p = 0; p < n_pup; p++)
        {
            uint8_t isl = lv->wf_quad[lv->pup_yx[p]];
            if (isl > 0u && isl < 8u && !isl_seen[isl])
            {
                isl_seen[isl] = 1;
                n_isl++;
            }
        }
        if (n_isl >= 2)
        {
            const float d_pup  = sqrtf(4.0f * (float) n_pup / 3.14159265f);
            const float r_sp   = 0.09f * d_pup;
            const float r_fill = 0.075f * d_pup;
            const int   rad_s  = (int) ceilf(r_sp + 0.08f * d_pup);
            const int   rad_f  = (int) ceilf(r_fill);
            const int   rf2    = rad_f * rad_f;
            int         dcnt   = 0;
            for (int dy = -rad_f; dy <= rad_f; dy++)
            {
                for (int dx = -rad_f; dx <= rad_f; dx++)
                {
                    if (dx * dx + dy * dy <= rf2) dcnt++;
                }
            }
            if (dcnt < 1) dcnt = 1;

            float *d_other = (float *) malloc((size_t) n_pup * sizeof(float));
            lv->junc_w     = (float *) pywfs_aligned_calloc((size_t) lv->n_pup_pad, sizeof(float));
            lv->junc_diag  = (float *) pywfs_aligned_calloc((size_t) lv->n_pup_pad, sizeof(float));
            lv->junc_wL_2d = (float *) pywfs_aligned_calloc((size_t) lv->wf_size, sizeof(float));
            lv->junc_wR_2d = (float *) pywfs_aligned_calloc((size_t) lv->wf_size, sizeof(float));
            lv->junc_wU_2d = (float *) pywfs_aligned_calloc((size_t) lv->wf_size, sizeof(float));
            lv->junc_wD_2d = (float *) pywfs_aligned_calloc((size_t) lv->wf_size, sizeof(float));
            lv->junc_diag_2d =
                (float *) pywfs_aligned_calloc((size_t) lv->wf_size, sizeof(float));
            if (d_other && lv->junc_w && lv->junc_diag && lv->junc_wL_2d && lv->junc_wR_2d &&
                lv->junc_wU_2d && lv->junc_wD_2d && lv->junc_diag_2d)
            {
                float g_sp = 1e9f;
                for (int p = 0; p < n_pup; p++)
                {
                    int     y0  = lv->pup_yx[p] / lv->n_wf;
                    int     x0  = lv->pup_yx[p] % lv->n_wf;
                    uint8_t isl = lv->wf_quad[lv->pup_yx[p]];
                    float   d2m = 1e9f;
                    int     y_a = (y0 - rad_s > 0) ? (y0 - rad_s) : 0;
                    int     y_b = (y0 + rad_s < lv->n_wf - 1) ? (y0 + rad_s) : (lv->n_wf - 1);
                    int     x_a = (x0 - rad_s > 0) ? (x0 - rad_s) : 0;
                    int     x_b = (x0 + rad_s < lv->n_wf - 1) ? (x0 + rad_s) : (lv->n_wf - 1);
                    for (int y = y_a; y <= y_b; y++)
                    {
                        float dy2 = (float) ((y - y0) * (y - y0));
                        if (dy2 >= d2m) continue;
                        const int32_t *wrow = lv->wf_to_p + y * lv->n_wf;
                        const uint8_t *qrow = lv->wf_quad + y * lv->n_wf;
                        for (int x = x_a; x <= x_b; x++)
                        {
                            if (wrow[x] >= 0 && qrow[x] != isl)
                            {
                                float d2 = dy2 + (float) ((x - x0) * (x - x0));
                                if (d2 < d2m) d2m = d2;
                            }
                        }
                    }
                    float d    = sqrtf(d2m);
                    d_other[p] = d;
                    if (d < g_sp) g_sp = d;
                }
                int n_nz = 0;
                for (int p = 0; p < n_pup; p++)
                {
                    float ds = d_other[p] - g_sp;
                    if (ds < 0.0f) ds = 0.0f;
                    float w_sp = (r_sp > 1e-6f && ds < r_sp) ? (1.0f - ds / r_sp) : 0.0f;
                    if (w_sp <= 0.0f) continue;
                    int     y0  = lv->pup_yx[p] / lv->n_wf;
                    int     x0  = lv->pup_yx[p] % lv->n_wf;
                    uint8_t isl = lv->wf_quad[lv->pup_yx[p]];
                    int     hit = 0;
                    int     y_a = (y0 - rad_f > 0) ? (y0 - rad_f) : 0;
                    int     y_b = (y0 + rad_f < lv->n_wf - 1) ? (y0 + rad_f) : (lv->n_wf - 1);
                    int     x_a = (x0 - rad_f > 0) ? (x0 - rad_f) : 0;
                    int     x_b = (x0 + rad_f < lv->n_wf - 1) ? (x0 + rad_f) : (lv->n_wf - 1);
                    for (int y = y_a; y <= y_b; y++)
                    {
                        int            dy2  = (y - y0) * (y - y0);
                        const int32_t *wrow = lv->wf_to_p + y * lv->n_wf;
                        const uint8_t *qrow = lv->wf_quad + y * lv->n_wf;
                        for (int x = x_a; x <= x_b; x++)
                        {
                            if (dy2 + (x - x0) * (x - x0) <= rf2 && wrow[x] >= 0 && qrow[x] == isl)
                            {
                                hit++;
                            }
                        }
                    }
                    float fill = (float) hit / (float) dcnt;
                    float w_f  = (fill < 0.78f) ? ((0.78f - fill) / 0.35f) : 0.0f;
                    if (w_f > 1.0f) w_f = 1.0f;
                    float w = w_sp * w_f;
                    if (w > 1e-4f)
                    {
                        lv->junc_w[p] = w;
                        n_nz++;
                    }
                }
                if (n_nz > 0)
                {
                    for (int p = 0; p < n_pup; p++)
                    {
                        float          wp  = lv->junc_w[p];
                        float          acc = 0.0f;
                        const int32_t *nb  = lv->nbr_idx + (size_t) p * PYWFS_FFT_MAX_NBR;
                        for (int j = 0; j < (int) lv->nbr_cnt[p]; j++)
                        {
                            acc += 0.5f * (wp + lv->junc_w[nb[j]]);
                        }
                        lv->junc_diag[p] = acc;
                    }
                    for (int y = 0; y < lv->n_wf; y++)
                    {
                        for (int x = 0; x < lv->n_wf; x++)
                        {
                            int p = lv->wf_to_p[y * lv->n_wf + x];
                            if (p < 0) continue;
                            int     i2d = y * lv->wf_stride + x;
                            uint8_t nb  = nbr4_bits[i2d];
                            float   wp  = lv->junc_w[p];
                            float   wl  = 0.0f, wr = 0.0f, wu = 0.0f, wd = 0.0f;
                            if (nb & 1u)
                            {
                                int q = lv->wf_to_p[y * lv->n_wf + (x - 1)];
                                wl    = 0.5f * (wp + lv->junc_w[q]);
                            }
                            if (nb & 2u)
                            {
                                int q = lv->wf_to_p[y * lv->n_wf + (x + 1)];
                                wr    = 0.5f * (wp + lv->junc_w[q]);
                            }
                            if (nb & 4u)
                            {
                                int q = lv->wf_to_p[(y - 1) * lv->n_wf + x];
                                wu    = 0.5f * (wp + lv->junc_w[q]);
                            }
                            if (nb & 8u)
                            {
                                int q = lv->wf_to_p[(y + 1) * lv->n_wf + x];
                                wd    = 0.5f * (wp + lv->junc_w[q]);
                            }
                            lv->junc_wL_2d[i2d]   = wl;
                            lv->junc_wR_2d[i2d]   = wr;
                            lv->junc_wU_2d[i2d]   = wu;
                            lv->junc_wD_2d[i2d]   = wd;
                            lv->junc_diag_2d[i2d] = wl + wr + wu + wd;
                        }
                    }
                    lv->has_junc_reg = 1;
                    size_t jgsz      = (size_t) (lv->n_wf + 2) * (size_t) lv->wf_stride + 32u;
                    lv->phi_dm =
                        (float *) pywfs_aligned_calloc((size_t) lv->n_pup_pad, sizeof(float));
                    lv->junc_rhs =
                        (float *) pywfs_aligned_calloc((size_t) lv->n_pup_pad, sizeof(float));
                    lv->phi_dm_2d_raw   = (float *) pywfs_aligned_calloc(jgsz, sizeof(float));
                    lv->junc_rhs_2d_raw = (float *) pywfs_aligned_calloc(jgsz, sizeof(float));
                    if (lv->phi_dm_2d_raw != NULL)
                    {
                        lv->phi_dm_2d = lv->phi_dm_2d_raw + lv->wf_stride;
                    }
                    if (lv->junc_rhs_2d_raw != NULL)
                    {
                        lv->junc_rhs_2d = lv->junc_rhs_2d_raw + lv->wf_stride;
                    }
                }
            }
            free(d_other);
        }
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
    lv->i_bg_col   = (float *) pywfs_aligned_calloc(sz_soa, sizeof(float));
    lv->i_inc_col  = (float *) pywfs_aligned_calloc(sz_soa, sizeof(float));
    lv->I_coh0_col = (float *) pywfs_aligned_calloc(sz_soa, sizeof(float));
    lv->var_floor  = 0.0f;
    lv->var_wscale = 1.0f;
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

    /* Pack pg_unit (and optional i_inc_2d) [N_cam x N_cam] into col-strip SoA (replicated
     * osamp x osamp per camera pixel): [sx * N * 16 + y * 16 + lx] */
    lv->has_i_inc = (i_inc_2d != NULL) ? 1 : 0;
    const int osh = (lv->osamp == 2) ? 1 : 0;
    for (int sx = 0; sx < lv->n_strips; sx++)
    {
        for (int y = 0; y < N; y++)
        {
            int    yc = y >> osh;
            float *dp = &lv->pg_col[(sx * N + y) * 16];
            float *di = &lv->i_inc_col[(sx * N + y) * 16];
            for (int lx = 0; lx < 16; lx++)
            {
                int x = sx * 16 + lx;
                if (x < N)
                {
                    int xc = x >> osh;
                    int ci = yc * N_cam + xc;
                    dp[lx] = pg_2d[ci];
                    di[lx] = (i_inc_2d != NULL) ? i_inc_2d[ci] : 0.0f;
                }
            }
        }
    }

    /* Precompute exact flat-WF coherent intensity I_coh(phi=0) for IV halo debiasing */
    if (lv->has_i_inc && lv->n_pup > 0 && lv->I_coh0_col != NULL)
    {
        memset(lv->phi, 0, (size_t) lv->n_pup_pad * sizeof(float));
        lv->ep_use_chi = 0;
        pywfs_level_build_ep(lv);
        pywfs_fft_pool_t p1;
        memset(&p1, 0, sizeof(p1));
        p1.nthreads = 1;
        pywfs_level_run_prop(&p1, 1, lv, 0, 1.0f, 0.0f, 1.0f, 0.25f, NULL, NULL);
        memcpy(lv->I_coh0_col, lv->I_coh, sz_soa * sizeof(float));
        lv->has_i_coh0 = 1;
    }
    return 0;
}

int pywfs_level_init(
    pywfs_fft_level_t *lv,
    int                N,
    const float       *pup_amp_2d,
    const uint8_t     *pup_mask_2d,
    const float       *mfoc_re_2d,
    const float       *mfoc_im_2d,
    const float       *pg_2d,
    const float       *i_inc_2d)
{
    return pywfs_level_init_ex(lv, N, N, pup_amp_2d, pup_mask_2d, mfoc_re_2d, mfoc_im_2d, pg_2d,
                               i_inc_2d);
}

void pywfs_level_set_ibg(pywfs_fft_level_t *lv, const float *i_bg_2d)
{
    if (lv == NULL || lv->i_bg_col == NULL || i_bg_2d == NULL)
    {
        return;
    }
    const int    N      = lv->N;
    const int    Nc     = lv->N_cam;
    const int    osh    = (lv->osamp == 2) ? 1 : 0;
    const size_t sz_soa = (size_t) lv->n_strips * (size_t) N * 16u + 128u;
    for (int sx = 0; sx < lv->n_strips; sx++)
    {
        for (int y = 0; y < N; y++)
        {
            int    yc = y >> osh;
            float *db = &lv->i_bg_col[(sx * N + y) * 16];
            for (int lx = 0; lx < 16; lx++)
            {
                int x  = sx * 16 + lx;
                db[lx] = (x < N) ? i_bg_2d[yc * Nc + (x >> osh)] : 0.0f;
            }
        }
    }
    lv->has_i_bg = 1;
    if (lv->has_i_inc && lv->n_pup > 0 && lv->I_coh0_col != NULL)
    {
        memset(lv->phi, 0, (size_t) lv->n_pup_pad * sizeof(float));
        lv->ep_use_chi = 0;
        pywfs_level_build_ep(lv);
        pywfs_fft_pool_t p1;
        memset(&p1, 0, sizeof(p1));
        p1.nthreads = 1;
        pywfs_level_run_prop(&p1, 1, lv, 0, 1.0f, 0.0f, 1.0f, 0.25f, NULL, NULL);
        memcpy(lv->I_coh0_col, lv->I_coh, sz_soa * sizeof(float));
        lv->has_i_coh0 = 1;
    }
}

void pywfs_level_free(pywfs_fft_level_t *lv)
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
    free(lv->chunk_p0);
    free(lv->junc_w);
    free(lv->junc_diag);
    free(lv->junc_wL_2d);
    free(lv->junc_wR_2d);
    free(lv->junc_wU_2d);
    free(lv->junc_wD_2d);
    free(lv->junc_diag_2d);
    free(lv->phi_dm);
    free(lv->junc_rhs);
    free(lv->phi_dm_2d_raw);
    free(lv->junc_rhs_2d_raw);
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
    free(lv->i_bg_col);
    free(lv->i_inc_col);
    free(lv->I_coh0_col);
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
