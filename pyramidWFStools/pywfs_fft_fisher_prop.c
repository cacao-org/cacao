// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    pywfs_fft_fisher_prop.c
 * @brief   Level-state & workspace lifecycle, single-thread AVX-512/FFTW3F 2D
 *          propagator, and parallel JVP / tiled SYRK / radial probe pool tasks
 *          for the live nonlinear Fisher engine.
 */

#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "pywfs_fft_fisher_internal.h"

/* ----------------------------------------------------------------------------
 * Level-state & per-thread workspace allocation
 * ---------------------------------------------------------------------------- */

int pywfs_fish_lvlstate_init(pywfs_fish_lvlstate_t   *st,
                             const pywfs_fft_level_t *lv,
                             float                    ron_scale2)
{
    memset(st, 0, sizeof(*st));
    st->lv         = lv;
    st->ron_scale2 = ron_scale2;
#if defined(__AVX512F__)
    st->use_avx = (!lv->use_fftw) ? 1 : 0;
#else
    st->use_avx = 0;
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

void pywfs_fish_lvlstate_free(pywfs_fish_lvlstate_t *st)
{
    free(st->Ep_re);
    free(st->Ep_im);
    free(st->Ep_re_2d);
    free(st->Ep_im_2d);
    free(st->wsqrt_re);
    free(st->wsqrt_im);
    memset(st, 0, sizeof(*st));
}

int pywfs_fish_ws_init(pywfs_fish_ws_t *ws,
                       int              max_n,
                       int              max_s,
                       int              max_wf_size,
                       int              need_fftw)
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

void pywfs_fish_ws_free(pywfs_fish_ws_t *ws)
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
void pywfs_fish_build_ep(pywfs_fish_lvlstate_t *st, const float *phi, const float *chi)
{
    const pywfs_fft_level_t *lv = st->lv;
    memset(st->Ep_re_2d, 0, (size_t) lv->wf_size * sizeof(float));
    memset(st->Ep_im_2d, 0, (size_t) lv->wf_size * sizeof(float));
    for (int p = 0; p < lv->n_pup; p++)
    {
        float a                       = (chi != NULL) ? (lv->pup_amp[p] * expf(chi[p])) : lv->pup_amp[p];
        float er                      = a * cosf(phi[p]);
        float ei                      = a * sinf(phi[p]);
        st->Ep_re[p]                  = er;
        st->Ep_im[p]                  = ei;
        st->Ep_re_2d[lv->pup_2d_i[p]] = er;
        st->Ep_im_2d[lv->pup_2d_i[p]] = ei;
    }
}

/* Single-thread 2D optical propagator:
 *   mode == 0: forward propagate st->Ep -> write st->wsqrt_re, st->wsqrt_im
 *   mode == 1: forward propagate i*Ep*mode_m -> write whitened J row to j_out (if non-NULL)
 *              and/or return ||j_m||_2^2 in *norm2_out (if non-NULL). */
void pywfs_fish_prop_1t(pywfs_fish_lvlstate_t *st,
                        pywfs_fish_ws_t       *ws,
                        int                    mode,
                        float                  flux,
                        float                  alpha,
                        float                  ron2,
                        const float           *mode_m,
                        float                 *j_out,
                        float                 *norm2_out)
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
        __m512       vsum  = _mm512_setzero_ps();
        const float  a_inc = (lv->has_i_inc && alpha > 0.0f) ? alpha : 0.0f;
        const __m512 vfc   = _mm512_set1_ps(flux * (1.0f - a_inc));
        const __m512 vfi   = _mm512_set1_ps(flux * a_inc);
        const __m512 v2fc  = _mm512_set1_ps(2.0f * flux * (1.0f - a_inc));
        const __m512 vfl   = _mm512_set1_ps(floor_lv);
        const __m512 vron  = _mm512_set1_ps(ron2_lv);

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
                const __m512 vzero = _mm512_setzero_ps();
                if (lv->osamp == 2)
                {
                    for (int y = 0; y < N; y += 2)
                    {
                        int    off0 = (sx * N + y) * 16;
                        int    off1 = off0 + 16;
                        __m512 er0  = _mm512_maskz_mov_ps(xmask, or_[y]);
                        __m512 ei0  = _mm512_maskz_mov_ps(xmask, oi_[y]);
                        __m512 er1  = _mm512_maskz_mov_ps(xmask, or_[y + 1]);
                        __m512 ei1  = _mm512_maskz_mov_ps(xmask, oi_[y + 1]);
                        __m512 i2_0 = _mm512_fmadd_ps(er0, er0, _mm512_mul_ps(ei0, ei0));
                        __m512 i2_1 = _mm512_fmadd_ps(er1, er1, _mm512_mul_ps(ei1, ei1));
                        __m512 sy   = _mm512_add_ps(i2_0, i2_1);
                        __m512 i2   = _mm512_add_ps(sy, _mm512_permute_ps(sy, 0xB1));
                        __m512 pg0  = _mm512_load_ps(lv->pg_col + off0);
                        __m512 ibg  = _mm512_load_ps(lv->i_bg_col + off0);
                        __m512 ic   = _mm512_max_ps(vzero, _mm512_fmadd_ps(pg0, i2, ibg));
                        __m512 iinc = _mm512_mul_ps(vfi, _mm512_load_ps(lv->i_inc_col + off0));
                        __m512 ih   = _mm512_fmadd_ps(vfc, ic, iinc);
                        __m512 var  = _mm512_add_ps(_mm512_max_ps(ih, vfl), vron);
                        __m512 sc   = _mm512_div_ps(_mm512_mul_ps(v2fc, pg0), _mm512_sqrt_ps(var));
                        sc          = _mm512_maskz_mov_ps(xmask, sc);
                        _mm512_store_ps(st->wsqrt_re + off0, _mm512_mul_ps(sc, er0));
                        _mm512_store_ps(st->wsqrt_im + off0, _mm512_mul_ps(sc, ei0));
                        _mm512_store_ps(st->wsqrt_re + off1, _mm512_mul_ps(sc, er1));
                        _mm512_store_ps(st->wsqrt_im + off1, _mm512_mul_ps(sc, ei1));
                    }
                }
                else
                {
                    for (int y = 0; y < N; y++)
                    {
                        int    off  = (sx * N + y) * 16;
                        __m512 er   = or_[y];
                        __m512 ei   = oi_[y];
                        __m512 pg0  = _mm512_load_ps(lv->pg_col + off);
                        __m512 ibg  = _mm512_load_ps(lv->i_bg_col + off);
                        __m512 i2   = _mm512_fmadd_ps(er, er, _mm512_mul_ps(ei, ei));
                        __m512 ic   = _mm512_max_ps(vzero, _mm512_fmadd_ps(pg0, i2, ibg));
                        __m512 iinc = _mm512_mul_ps(vfi, _mm512_load_ps(lv->i_inc_col + off));
                        __m512 ih   = _mm512_fmadd_ps(vfc, ic, iinc);
                        __m512 var  = _mm512_add_ps(_mm512_max_ps(ih, vfl), vron);
                        __m512 sc   = _mm512_div_ps(_mm512_mul_ps(v2fc, pg0), _mm512_sqrt_ps(var));
                        sc          = _mm512_maskz_mov_ps(xmask, sc);
                        _mm512_store_ps(st->wsqrt_re + off, _mm512_mul_ps(sc, er));
                        _mm512_store_ps(st->wsqrt_im + off, _mm512_mul_ps(sc, ei));
                    }
                }
            }
            else
            {
                if (lv->osamp == 2)
                {
                    const __m512 vhalf = _mm512_set1_ps(0.5f);
                    for (int y = 0; y < N; y += 2)
                    {
                        int    off0 = (sx * N + y) * 16;
                        int    off1 = off0 + 16;
                        __m512 jp0  = _mm512_fmadd_ps(_mm512_load_ps(st->wsqrt_re + off0), or_[y],
                                                      _mm512_mul_ps(_mm512_load_ps(st->wsqrt_im +
                                                                                   off0),
                                                                    oi_[y]));
                        __m512 jp1 =
                            _mm512_fmadd_ps(_mm512_load_ps(st->wsqrt_re + off1), or_[y + 1],
                                            _mm512_mul_ps(_mm512_load_ps(st->wsqrt_im + off1),
                                                          oi_[y + 1]));
                        __m512 jpy = _mm512_add_ps(jp0, jp1);
                        __m512 jph = _mm512_mul_ps(vhalf,
                                                   _mm512_add_ps(jpy, _mm512_permute_ps(jpy, 0xB1)));
                        if (j_out != NULL)
                        {
                            _mm512_store_ps(j_out + off0, jph);
                            _mm512_store_ps(j_out + off1, jph);
                        }
                        if (norm2_out != NULL)
                        {
                            __m512 j2 = _mm512_mul_ps(jph, jph);
                            vsum      = _mm512_add_ps(vsum, _mm512_add_ps(j2, j2));
                        }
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
        if (lv->osamp == 2)
        {
            const int Nc = lv->N_cam;
            for (int yc = 0; yc < Nc; yc++)
            {
                for (int xc = 0; xc < Nc; xc++)
                {
                    int   y0   = 2 * yc;
                    int   x0   = 2 * xc;
                    int   off0 = ((x0 >> 4) * N + y0) * 16 + (x0 & 15);
                    float i2   = 0.0f;
                    for (int dy = 0; dy < 2; dy++)
                    {
                        for (int dx = 0; dx < 2; dx++)
                        {
                            size_t idx = (size_t) (y0 + dy) * (size_t) N + (size_t) (x0 + dx);
                            i2 += buf[idx][0] * buf[idx][0] + buf[idx][1] * buf[idx][1];
                        }
                    }
                    float pg0 = lv->pg_col[off0];
                    float ic  = pg0 * i2 + lv->i_bg_col[off0];
                    if (ic < 0.0f) ic = 0.0f;
                    float ih  = fc * ic + fi * lv->i_inc_col[off0];
                    float var = ((ih > floor_lv) ? ih : floor_lv) + ron2_lv;
                    float sc  = (2.0f * fc * pg0) / sqrtf(var);
                    for (int dy = 0; dy < 2; dy++)
                    {
                        for (int dx = 0; dx < 2; dx++)
                        {
                            size_t idx        = (size_t) (y0 + dy) * (size_t) N + (size_t) (x0 + dx);
                            st->wsqrt_re[idx] = sc * buf[idx][0];
                            st->wsqrt_im[idx] = sc * buf[idx][1];
                        }
                    }
                }
            }
        }
        else
        {
            for (int y = 0; y < N; y++)
            {
                for (int x = 0; x < N; x++)
                {
                    int    off        = ((x >> 4) * N + y) * 16 + (x & 15);
                    size_t idx        = (size_t) y * (size_t) N + (size_t) x;
                    float  er         = buf[idx][0];
                    float  ei         = buf[idx][1];
                    float  pg0        = lv->pg_col[off];
                    float  ic         = pg0 * (er * er + ei * ei) + lv->i_bg_col[off];
                    if (ic < 0.0f) ic = 0.0f;
                    float  ih         = fc * ic + fi * lv->i_inc_col[off];
                    float  var        = ((ih > floor_lv) ? ih : floor_lv) + ron2_lv;
                    float  sc         = (2.0f * fc * pg0) / sqrtf(var);
                    st->wsqrt_re[idx] = sc * er;
                    st->wsqrt_im[idx] = sc * ei;
                }
            }
        }
    }
    else
    {
        double s2 = 0.0;
        if (lv->osamp == 2)
        {
            const int Nc = lv->N_cam;
            for (int yc = 0; yc < Nc; yc++)
            {
                for (int xc = 0; xc < Nc; xc++)
                {
                    int   y0 = 2 * yc;
                    int   x0 = 2 * xc;
                    float jp = 0.0f;
                    for (int dy = 0; dy < 2; dy++)
                    {
                        for (int dx = 0; dx < 2; dx++)
                        {
                            size_t idx = (size_t) (y0 + dy) * (size_t) N + (size_t) (x0 + dx);
                            jp += st->wsqrt_re[idx] * buf[idx][0] + st->wsqrt_im[idx] * buf[idx][1];
                        }
                    }
                    float jph = 0.5f * jp;
                    if (j_out != NULL)
                    {
                        for (int dy = 0; dy < 2; dy++)
                        {
                            for (int dx = 0; dx < 2; dx++)
                            {
                                size_t idx = (size_t) (y0 + dy) * (size_t) N + (size_t) (x0 + dx);
                                j_out[idx] = jph;
                            }
                        }
                    }
                    if (norm2_out != NULL)
                    {
                        s2 += (double) jp * (double) jp;
                    }
                }
            }
        }
        else
        {
            for (size_t i = 0; i < n2; i++)
            {
                float jp = st->wsqrt_re[i] * buf[i][0] + st->wsqrt_im[i] * buf[i][1];
                if (j_out != NULL)
                {
                    j_out[i] = jp;
                }
                if (norm2_out != NULL)
                {
                    s2 += (double) jp * (double) jp;
                }
            }
        }
        if (norm2_out != NULL)
        {
            *norm2_out = (float) s2;
        }
    }
}

/* ----------------------------------------------------------------------------
 * Parallel JVP, Tiled SYRK, and Radial Probe Pool Tasks
 * ---------------------------------------------------------------------------- */

void pywfs_fish_jvp_blk_task(int tid, int nth, void *varg)
{
    pywfs_fisher_t  *f   = (pywfs_fisher_t *) varg;
    const int        nb  = f->n_blk;
    const int        m0  = (tid * nb) / nth;
    const int        m1  = ((tid + 1) * nb) / nth;
    const int        npp = f->st_blk.lv->n_pup_pad;
    const size_t     ds  = (size_t) f->st_blk.det_stride;
    pywfs_fish_ws_t *ws  = &f->ws[tid];
    for (int m = m0; m < m1; m++)
    {
        pywfs_fish_prop_1t(&f->st_blk, ws, 1, 0.0f, 0.0f, 0.0f,
                           f->m2p_blk + (size_t) m * (size_t) npp, f->J_blk + (size_t) m * ds,
                           NULL);
    }
}

/* 4x4 register-blocked symmetric Gram F_blk = J_blk @ J_blk^T (upper triangle) */
void pywfs_fish_syrk_task(int tid, int nth, void *varg)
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
            if ((tidx % nth) != tid)
            {
                continue;
            }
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
                    a00       = _mm512_fmadd_ps(vr, vc0, a00);
                    a01       = _mm512_fmadd_ps(vr, vc1, a01);
                    a02       = _mm512_fmadd_ps(vr, vc2, a02);
                    a03       = _mm512_fmadd_ps(vr, vc3, a03);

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
                    for (int k = 0; k < ds; k++)
                    {
                        s += (double) ri[k] * (double) rj[k];
                    }
                    F[(size_t) (i0 + ii) * (size_t) nb + (size_t) (j0 + jj)] = (float) s;
                }
            }
        }
    }
    (void) ntot;
}

void pywfs_fish_probe_task(int tid, int nth, void *varg)
{
    pywfs_fisher_t        *f   = (pywfs_fisher_t *) varg;
    const int              np  = f->n_probe;
    const int              p0  = (tid * np) / nth;
    const int              p1  = ((tid + 1) * np) / nth;
    const int              npp = f->ctx->fine.n_pup_pad;
    pywfs_fish_lvlstate_t *st  = f->eff_coarse ? &f->st_fine : &f->st_blk;
    pywfs_fish_ws_t       *ws  = &f->ws[tid];
    for (int k = p0; k < p1; k++)
    {
        float n2 = 0.0f;
        pywfs_fish_prop_1t(st, ws, 1, 0.0f, 0.0f, 0.0f, f->m2p_probe + (size_t) k * (size_t) npp,
                           NULL, &n2);
        f->pr_val[k] = n2;
    }
}
