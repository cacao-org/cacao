// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

#ifndef _GNU_SOURCE
#    define _GNU_SOURCE
#endif

/**
 * @file    pywfs_fft_prop.c
 * @brief   Parallel AVX-512 & FFTW3F 2D optical propagation, halo alpha, Y-packing and chi2
 */

#include "pywfs_fft_internal.h"

#if defined(__AVX512F__)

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
            const float  eff_fl = (lv->var_floor > pa->floor_ph) ? lv->var_floor : pa->floor_ph;
            const float  wsc    = (lv->var_wscale > 0.0f) ? lv->var_wscale : 1.0f;
            const __m512 vfc    = _mm512_set1_ps(pa->flux * (1.0f - a_inc));
            const __m512 vfi    = _mm512_set1_ps(pa->flux * a_inc);
            const __m512 vtwo   = _mm512_set1_ps(2.0f);
            const __m512 vzero  = _mm512_setzero_ps();
            const __m512 vfloor = _mm512_set1_ps(eff_fl);
            const __m512 vron2  = _mm512_set1_ps(pa->ron2);
            const __m512 vwsc   = _mm512_set1_ps(wsc);
            const int    base   = sx * N * 16;
            const int    nval   = (sx * 16 + 16 <= N) ? 16 : (N - sx * 16);
            __mmask16    lmask  = (nval == 16) ? (__mmask16) 0xFFFFu
                                               : (__mmask16) ((1u << nval) - 1u);

            if (lv->osamp == 2)
            {
                for (int y = 0; y < N; y += 2)
                {
                    int    off0 = base + y * 16;
                    int    off1 = off0 + 16;
                    __m512 er0  = _mm512_maskz_mov_ps(lmask, or_[y]);
                    __m512 ei0  = _mm512_maskz_mov_ps(lmask, oi_[y]);
                    __m512 er1  = _mm512_maskz_mov_ps(lmask, or_[y + 1]);
                    __m512 ei1  = _mm512_maskz_mov_ps(lmask, oi_[y + 1]);
                    __m512 i2_0 = _mm512_fmadd_ps(er0, er0, _mm512_mul_ps(ei0, ei0));
                    __m512 i2_1 = _mm512_fmadd_ps(er1, er1, _mm512_mul_ps(ei1, ei1));
                    __m512 sy   = _mm512_add_ps(i2_0, i2_1);
                    __m512 i2   = _mm512_add_ps(sy, _mm512_permute_ps(sy, 0xB1));
                    __m512 pg0  = _mm512_load_ps(lv->pg_col + off0);
                    __m512 ibg  = _mm512_load_ps(lv->i_bg_col + off0);
                    __m512 ic   = _mm512_max_ps(vzero, _mm512_fmadd_ps(pg0, i2, ibg));
                    __m512 ih   = _mm512_fmadd_ps(
                        vfc, ic, _mm512_mul_ps(vfi, _mm512_load_ps(lv->i_inc_col + off0)));
                    __m512 p2 = _mm512_mul_ps(vtwo, _mm512_mul_ps(vfc, pg0));
                    __m512 iv = _mm512_maskz_mov_ps(
                        lmask,
                        _mm512_mul_ps(
                            vwsc, pywfs_avx512_rcp_nr_ps(_mm512_add_ps(_mm512_max_ps(ih, vfloor),
                                                                       vron2))));
                    __m512 wb =
                        _mm512_mul_ps(iv, _mm512_sub_ps(ih, _mm512_load_ps(lv->Y_col + off0)));
                    _mm512_store_ps(lv->Ew_re + off0, er0);
                    _mm512_store_ps(lv->Ew_im + off0, ei0);
                    _mm512_store_ps(lv->Ew_re + off1, er1);
                    _mm512_store_ps(lv->Ew_im + off1, ei1);
                    _mm512_store_ps(lv->I_coh + off0, ic);
                    _mm512_store_ps(lv->I_coh + off1, ic);
                    _mm512_store_ps(lv->I_hat + off0, ih);
                    _mm512_store_ps(lv->I_hat + off1, ih);
                    _mm512_store_ps(lv->wc_re + off0, _mm512_mul_ps(p2, er0));
                    _mm512_store_ps(lv->wc_im + off0, _mm512_mul_ps(p2, ei0));
                    _mm512_store_ps(lv->wc_re + off1, _mm512_mul_ps(p2, er1));
                    _mm512_store_ps(lv->wc_im + off1, _mm512_mul_ps(p2, ei1));
                    _mm512_store_ps(lv->inv_v + off0, iv);
                    _mm512_store_ps(lv->inv_v + off1, iv);
                    _mm512_store_ps(lv->wbuf + off0, wb);
                    _mm512_store_ps(lv->wbuf + off1, wb);
                }
            }
            else
            {
                for (int y = 0; y < N; y++)
                {
                    int    off = base + y * 16;
                    __m512 er  = _mm512_maskz_mov_ps(lmask, or_[y]);
                    __m512 ei  = _mm512_maskz_mov_ps(lmask, oi_[y]);
                    __m512 pg0 = _mm512_load_ps(lv->pg_col + off);
                    __m512 ibg = _mm512_load_ps(lv->i_bg_col + off);
                    __m512 i2  = _mm512_fmadd_ps(er, er, _mm512_mul_ps(ei, ei));
                    __m512 ic  = _mm512_max_ps(vzero, _mm512_fmadd_ps(pg0, i2, ibg));
                    __m512 ih  = _mm512_fmadd_ps(
                        vfc, ic, _mm512_mul_ps(vfi, _mm512_load_ps(lv->i_inc_col + off)));
                    __m512 p2 = _mm512_mul_ps(vtwo, _mm512_mul_ps(vfc, pg0));
                    __m512 iv = _mm512_maskz_mov_ps(
                        lmask,
                        _mm512_mul_ps(
                            vwsc, pywfs_avx512_rcp_nr_ps(_mm512_add_ps(_mm512_max_ps(ih, vfloor),
                                                                       vron2))));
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
        }
        else if (pa->mode == 1)
        {
            const int base = sx * N * 16;
            if (lv->osamp == 2)
            {
                for (int y = 0; y < N; y += 2)
                {
                    int    off0 = base + y * 16;
                    int    off1 = off0 + 16;
                    __m512 jp0  = _mm512_fmadd_ps(_mm512_load_ps(lv->wc_re + off0), or_[y],
                                                  _mm512_mul_ps(_mm512_load_ps(lv->wc_im + off0),
                                                                oi_[y]));
                    __m512 jp1  = _mm512_fmadd_ps(_mm512_load_ps(lv->wc_re + off1), or_[y + 1],
                                                  _mm512_mul_ps(_mm512_load_ps(lv->wc_im + off1),
                                                                oi_[y + 1]));
                    __m512 jpy  = _mm512_add_ps(jp0, jp1);
                    __m512 jp   = _mm512_add_ps(jpy, _mm512_permute_ps(jpy, 0xB1));
                    __m512 wb   = _mm512_mul_ps(_mm512_load_ps(lv->inv_v + off0), jp);
                    _mm512_store_ps(lv->wbuf + off0, wb);
                    _mm512_store_ps(lv->wbuf + off1, wb);
                }
            }
            else
            {
                for (int y = 0; y < N; y++)
                {
                    int    off = base + y * 16;
                    __m512 jp  = _mm512_fmadd_ps(_mm512_load_ps(lv->wc_re + off), or_[y],
                                                 _mm512_mul_ps(_mm512_load_ps(lv->wc_im + off),
                                                               oi_[y]));
                    _mm512_store_ps(lv->wbuf + off,
                                    _mm512_mul_ps(_mm512_load_ps(lv->inv_v + off), jp));
                }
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
            const float  eff_fl = (lv->var_floor > pa->floor_ph) ? lv->var_floor : pa->floor_ph;
            const float  wsc    = (lv->var_wscale > 0.0f) ? lv->var_wscale : 1.0f;
            const __m512 vfc    = _mm512_set1_ps(pa->flux * (1.0f - a_inc));
            const __m512 vfi    = _mm512_set1_ps(pa->flux * a_inc);
            const __m512 vtwo   = _mm512_set1_ps(2.0f);
            const __m512 vzero  = _mm512_setzero_ps();
            const __m512 vfloor = _mm512_set1_ps(eff_fl);
            const __m512 vron2  = _mm512_set1_ps(pa->ron2);
            const __m512 vwsc   = _mm512_set1_ps(wsc);
            if (lv->osamp == 2)
            {
                for (int y = 0; y < N; y += 2)
                {
                    int    off0 = base + y * 16;
                    int    off1 = off0 + 16;
                    __m512 er0  = _mm512_maskz_mov_ps(lmask, or_[y]);
                    __m512 ei0  = _mm512_maskz_mov_ps(lmask, oi_[y]);
                    __m512 er1  = _mm512_maskz_mov_ps(lmask, or_[y + 1]);
                    __m512 ei1  = _mm512_maskz_mov_ps(lmask, oi_[y + 1]);
                    __m512 i2_0 = _mm512_fmadd_ps(er0, er0, _mm512_mul_ps(ei0, ei0));
                    __m512 i2_1 = _mm512_fmadd_ps(er1, er1, _mm512_mul_ps(ei1, ei1));
                    __m512 sy   = _mm512_add_ps(i2_0, i2_1);
                    __m512 i2   = _mm512_add_ps(sy, _mm512_permute_ps(sy, 0xB1));
                    __m512 pg0  = _mm512_load_ps(lv->pg_col + off0);
                    __m512 ibg  = _mm512_load_ps(lv->i_bg_col + off0);
                    __m512 ic   = _mm512_max_ps(vzero, _mm512_fmadd_ps(pg0, i2, ibg));
                    __m512 ih   = _mm512_fmadd_ps(
                        vfc, ic, _mm512_mul_ps(vfi, _mm512_load_ps(lv->i_inc_col + off0)));
                    __m512 p2  = _mm512_mul_ps(vtwo, _mm512_mul_ps(vfc, pg0));
                    __m512 wr0 = _mm512_mul_ps(p2, er0);
                    __m512 wi0 = _mm512_mul_ps(p2, ei0);
                    __m512 wr1 = _mm512_mul_ps(p2, er1);
                    __m512 wi1 = _mm512_mul_ps(p2, ei1);
                    __m512 iv  = _mm512_maskz_mov_ps(
                        lmask,
                        _mm512_mul_ps(
                            vwsc, pywfs_avx512_rcp_nr_ps(_mm512_add_ps(_mm512_max_ps(ih, vfloor),
                                                                       vron2))));
                    __m512 wb =
                        _mm512_mul_ps(iv, _mm512_sub_ps(ih, _mm512_load_ps(lv->Y_col + off0)));
                    _mm512_store_ps(lv->Ew_re + off0, er0);
                    _mm512_store_ps(lv->Ew_im + off0, ei0);
                    _mm512_store_ps(lv->Ew_re + off1, er1);
                    _mm512_store_ps(lv->Ew_im + off1, ei1);
                    _mm512_store_ps(lv->I_coh + off0, ic);
                    _mm512_store_ps(lv->I_coh + off1, ic);
                    _mm512_store_ps(lv->I_hat + off0, ih);
                    _mm512_store_ps(lv->I_hat + off1, ih);
                    _mm512_store_ps(lv->wc_re + off0, wr0);
                    _mm512_store_ps(lv->wc_im + off0, wi0);
                    _mm512_store_ps(lv->wc_re + off1, wr1);
                    _mm512_store_ps(lv->wc_im + off1, wi1);
                    _mm512_store_ps(lv->inv_v + off0, iv);
                    _mm512_store_ps(lv->inv_v + off1, iv);
                    ar[y]     = _mm512_mul_ps(wb, wr0);
                    ai[y]     = _mm512_mul_ps(wb, wi0);
                    ar[y + 1] = _mm512_mul_ps(wb, wr1);
                    ai[y + 1] = _mm512_mul_ps(wb, wi1);
                }
            }
            else
            {
                for (int y = 0; y < N; y++)
                {
                    int    off = base + y * 16;
                    __m512 er  = _mm512_maskz_mov_ps(lmask, or_[y]);
                    __m512 ei  = _mm512_maskz_mov_ps(lmask, oi_[y]);
                    __m512 pg0 = _mm512_load_ps(lv->pg_col + off);
                    __m512 ibg = _mm512_load_ps(lv->i_bg_col + off);
                    __m512 i2  = _mm512_fmadd_ps(er, er, _mm512_mul_ps(ei, ei));
                    __m512 ic  = _mm512_max_ps(vzero, _mm512_fmadd_ps(pg0, i2, ibg));
                    __m512 ih  = _mm512_fmadd_ps(
                        vfc, ic, _mm512_mul_ps(vfi, _mm512_load_ps(lv->i_inc_col + off)));
                    __m512 p2 = _mm512_mul_ps(vtwo, _mm512_mul_ps(vfc, pg0));
                    __m512 wr = _mm512_mul_ps(p2, er);
                    __m512 wi = _mm512_mul_ps(p2, ei);
                    __m512 iv = _mm512_maskz_mov_ps(
                        lmask,
                        _mm512_mul_ps(
                            vwsc, pywfs_avx512_rcp_nr_ps(_mm512_add_ps(_mm512_max_ps(ih, vfloor),
                                                                       vron2))));
                    __m512 wb =
                        _mm512_mul_ps(iv, _mm512_sub_ps(ih, _mm512_load_ps(lv->Y_col + off)));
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
        }
        else
        {
            if (lv->osamp == 2)
            {
                for (int y = 0; y < N; y += 2)
                {
                    int    off0 = base + y * 16;
                    int    off1 = off0 + 16;
                    __m512 wr0  = _mm512_load_ps(lv->wc_re + off0);
                    __m512 wi0  = _mm512_load_ps(lv->wc_im + off0);
                    __m512 wr1  = _mm512_load_ps(lv->wc_re + off1);
                    __m512 wi1  = _mm512_load_ps(lv->wc_im + off1);
                    __m512 jp0  = _mm512_fmadd_ps(wr0, or_[y], _mm512_mul_ps(wi0, oi_[y]));
                    __m512 jp1  = _mm512_fmadd_ps(wr1, or_[y + 1], _mm512_mul_ps(wi1, oi_[y + 1]));
                    __m512 jpy  = _mm512_add_ps(jp0, jp1);
                    __m512 jp   = _mm512_add_ps(jpy, _mm512_permute_ps(jpy, 0xB1));
                    __m512 wb   = _mm512_mul_ps(_mm512_load_ps(lv->inv_v + off0), jp);
                    ar[y]       = _mm512_mul_ps(wb, wr0);
                    ai[y]       = _mm512_mul_ps(wb, wi0);
                    ar[y + 1]   = _mm512_mul_ps(wb, wr1);
                    ai[y + 1]   = _mm512_mul_ps(wb, wi1);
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

void pywfs_level_run_fused5_2d_amp(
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
        const float a_inc  = (lv->has_i_inc && alpha > 0.0f) ? alpha : 0.0f;
        const float eff_fl = (lv->var_floor > floor_ph) ? lv->var_floor : floor_ph;
        const float wsc    = (lv->var_wscale > 0.0f) ? lv->var_wscale : 1.0f;
        const float fc     = flux * (1.0f - a_inc);
        const float fi     = flux * a_inc;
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
                            float  er  = buf[idx][0];
                            float  ei  = buf[idx][1];
                            i2 += er * er + ei * ei;
                        }
                    }
                    float pg0 = lv->pg_col[off0];
                    float ic  = pg0 * i2 + lv->i_bg_col[off0];
                    if (ic < 0.0f) ic = 0.0f;
                    float ih  = fc * ic + fi * lv->i_inc_col[off0];
                    float p2  = 2.0f * fc * pg0;
                    float iv  = wsc / (((ih > eff_fl) ? ih : eff_fl) + ron2);
                    float wb  = iv * (ih - lv->Y_col[off0]);
                    for (int dy = 0; dy < 2; dy++)
                    {
                        for (int dx = 0; dx < 2; dx++)
                        {
                            int    y       = y0 + dy;
                            int    x       = x0 + dx;
                            int    off     = ((x >> 4) * N + y) * 16 + (x & 15);
                            size_t idx     = (size_t) y * (size_t) N + (size_t) x;
                            float  er      = buf[idx][0];
                            float  ei      = buf[idx][1];
                            lv->Ew_re[off] = er;
                            lv->Ew_im[off] = ei;
                            lv->I_coh[off] = ic;
                            lv->I_hat[off] = ih;
                            lv->wc_re[off] = p2 * er;
                            lv->wc_im[off] = p2 * ei;
                            lv->inv_v[off] = iv;
                            lv->wbuf[off]  = wb;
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
                    int    off     = ((x >> 4) * N + y) * 16 + (x & 15);
                    size_t idx     = (size_t) y * (size_t) N + (size_t) x;
                    float  er      = buf[idx][0];
                    float  ei      = buf[idx][1];
                    float  pg0     = lv->pg_col[off];
                    float  ic      = pg0 * (er * er + ei * ei) + lv->i_bg_col[off];
                    if (ic < 0.0f) ic = 0.0f;
                    float  ih      = fc * ic + fi * lv->i_inc_col[off];
                    float  p2      = 2.0f * fc * pg0;
                    float  iv      = wsc / (((ih > eff_fl) ? ih : eff_fl) + ron2);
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
    }
    else if (mode == 1)
    {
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
                    float jp   = 0.0f;
                    for (int dy = 0; dy < 2; dy++)
                    {
                        for (int dx = 0; dx < 2; dx++)
                        {
                            int    y   = y0 + dy;
                            int    x   = x0 + dx;
                            int    off = ((x >> 4) * N + y) * 16 + (x & 15);
                            size_t idx = (size_t) y * (size_t) N + (size_t) x;
                            jp += lv->wc_re[off] * buf[idx][0] + lv->wc_im[off] * buf[idx][1];
                        }
                    }
                    float wb = lv->inv_v[off0] * jp;
                    for (int dy = 0; dy < 2; dy++)
                    {
                        for (int dx = 0; dx < 2; dx++)
                        {
                            int off       = (((x0 + dx) >> 4) * N + (y0 + dy)) * 16 +
                                            ((x0 + dx) & 15);
                            lv->wbuf[off] = wb;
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
                    int    off    = ((x >> 4) * N + y) * 16 + (x & 15);
                    size_t idx    = (size_t) y * (size_t) N + (size_t) x;
                    float  jp     = lv->wc_re[off] * buf[idx][0] + lv->wc_im[off] * buf[idx][1];
                    lv->wbuf[off] = lv->inv_v[off] * jp;
                }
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

/* Closed-form 1D WLS estimate of incoherent super-Nyquist halo fraction alpha in [0, alpha_max]. */
float pywfs_level_est_alpha(const pywfs_fft_level_t *lv, float flux, float alpha_max)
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

/* Deterministic instrumental-variable projections onto Delta0 = i_inc - I_coh(0) with
 * fixed weights w0 = 1 / (max(flux * i_inc, 0.25) + ron2), eliminating single-frame
 * noise-product attenuation in incoherent-halo alpha estimation. */
void pywfs_level_iv_proj(
    const pywfs_fft_level_t *lv,
    float                    flux,
    float                    ron2,
    double                  *num_out,
    double                  *d1_out,
    double                  *d0_out)
{
    double num = 0.0, d1 = 0.0, d0s = 0.0;
    if (lv->has_i_inc && lv->has_i_coh0)
    {
        const int N = lv->N;
        const int S = lv->n_strips;
#if defined(__AVX512F__)
        const __m512 vflux  = _mm512_set1_ps(flux);
        const __m512 vfloor = _mm512_set1_ps(0.25f);
        const __m512 vron2  = _mm512_set1_ps(ron2);
        for (int sx = 0; sx < S; sx++)
        {
            int       nval  = (sx * 16 + 16 <= N) ? 16 : (N - sx * 16);
            __mmask16 lmask = (nval == 16) ? (__mmask16) 0xFFFFu : (__mmask16) ((1u << nval) - 1u);
            __m512    vnum  = _mm512_setzero_ps();
            __m512    vd1   = _mm512_setzero_ps();
            __m512    vd0s  = _mm512_setzero_ps();
            const int base  = sx * N * 16;
            for (int y = 0; y < N; y++)
            {
                int    off  = base + y * 16;
                __m512 ii   = _mm512_load_ps(lv->i_inc_col + off);
                __m512 ic0  = _mm512_load_ps(lv->I_coh0_col + off);
                __m512 ic   = _mm512_load_ps(lv->I_coh + off);
                __m512 fii  = _mm512_mul_ps(vflux, ii);
                __m512 w0   = pywfs_avx512_rcp_nr_ps(_mm512_add_ps(_mm512_max_ps(fii, vfloor), vron2));
                __m512 d0   = _mm512_sub_ps(ii, ic0);
                __m512 wd0  = _mm512_mul_ps(w0, d0);
                if (num_out != NULL)
                {
                    __m512 yv = _mm512_load_ps(lv->Y_col + off);
                    vnum      = _mm512_mask_add_ps(vnum, lmask, vnum,
                                                   _mm512_mul_ps(wd0, _mm512_sub_ps(fii, yv)));
                }
                if (d1_out != NULL)
                {
                    __m512 dc = _mm512_mul_ps(vflux, _mm512_sub_ps(ii, ic));
                    vd1       = _mm512_mask_add_ps(vd1, lmask, vd1, _mm512_mul_ps(wd0, dc));
                }
                if (d0_out != NULL)
                {
                    vd0s = _mm512_mask_add_ps(vd0s, lmask, vd0s,
                                              _mm512_mul_ps(wd0, _mm512_mul_ps(vflux, d0)));
                }
            }
            if (num_out != NULL) num += (double) _mm512_reduce_add_ps(vnum);
            if (d1_out != NULL)  d1  += (double) _mm512_reduce_add_ps(vd1);
            if (d0_out != NULL)  d0s += (double) _mm512_reduce_add_ps(vd0s);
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
                    float  ii  = lv->i_inc_col[off + l];
                    float  ic0 = lv->I_coh0_col[off + l];
                    float  fii = flux * ii;
                    double d0  = (double) (ii - ic0);
                    double wd0 = d0 / ((double) (fii > 0.25f ? fii : 0.25f) + (double) ron2);
                    if (num_out != NULL) num += wd0 * ((double) fii - (double) lv->Y_col[off + l]);
                    if (d1_out != NULL)  d1  += wd0 * (double) (flux * (ii - lv->I_coh[off + l]));
                    if (d0_out != NULL)  d0s += wd0 * (double) flux * d0;
                }
            }
        }
#endif
    }
    if (num_out != NULL) *num_out = num;
    if (d1_out != NULL)  *d1_out  = d1;
    if (d0_out != NULL)  *d0_out  = d0s;
}

void pywfs_level_update_alpha(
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
    const float  eff_fl = (lv->var_floor > floor_ph) ? lv->var_floor : floor_ph;
    const float  wsc    = (lv->var_wscale > 0.0f) ? lv->var_wscale : 1.0f;
    const __m512 vfc    = _mm512_set1_ps(flux * (1.0f - a));
    const __m512 vfi    = _mm512_set1_ps(flux * a);
    const __m512 vtwo   = _mm512_set1_ps(2.0f);
    const __m512 vfloor = _mm512_set1_ps(eff_fl);
    const __m512 vron2  = _mm512_set1_ps(ron2);
    const __m512 vwsc   = _mm512_set1_ps(wsc);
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
                lmask,
                _mm512_mul_ps(
                    vwsc, pywfs_avx512_rcp_nr_ps(_mm512_add_ps(_mm512_max_ps(ih, vfloor), vron2))));
            __m512 res = _mm512_sub_ps(ih, _mm512_load_ps(lv->Y_col + off));
            _mm512_store_ps(lv->I_hat + off, ih);
            _mm512_store_ps(lv->wc_re + off, _mm512_mul_ps(p2, _mm512_load_ps(lv->Ew_re + off)));
            _mm512_store_ps(lv->wc_im + off, _mm512_mul_ps(p2, _mm512_load_ps(lv->Ew_im + off)));
            _mm512_store_ps(lv->inv_v + off, iv);
            _mm512_store_ps(lv->wbuf + off, _mm512_mul_ps(iv, res));
        }
    }
#else
    const float eff_fl = (lv->var_floor > floor_ph) ? lv->var_floor : floor_ph;
    const float wsc    = (lv->var_wscale > 0.0f) ? lv->var_wscale : 1.0f;
    const float fc     = flux * (1.0f - a);
    const float fi     = flux * a;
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
                float iv           = wsc / (((ih > eff_fl) ? ih : eff_fl) + ron2);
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

void pywfs_level_build_ep(pywfs_fft_level_t *lv)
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
        if (lv->osamp == 2)
        {
            const int Nc = lv->N_cam;
            for (int sx = s0; sx < s1; sx++)
            {
                const int x0 = sx * 16;
                for (int yc = 0; yc < Nc; yc++)
                {
                    float        tmp[16];
                    const float *row = pa->Y_2d + (size_t) yc * (size_t) Nc;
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
                        tmp[lx]     = v;
                        tmp[lx + 1] = v;
                    }
                    memcpy(&lv->Y_col[(sx * N + 2 * yc + 0) * 16], tmp, 16u * sizeof(float));
                    memcpy(&lv->Y_col[(sx * N + 2 * yc + 1) * 16], tmp, 16u * sizeof(float));
                }
            }
        }
        else
        {
            for (int sx = s0; sx < s1; sx++)
            {
                const int x0   = sx * 16;
                const int nval = (x0 + 16 <= N) ? 16 : (N - x0);
#if defined(__AVX512F__)
                __mmask16 lmask = (nval == 16) ? (__mmask16) 0xFFFFu
                                               : (__mmask16) ((1u << nval) - 1u);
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

void pywfs_level_pack_y_mt(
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

void pywfs_level_pack_y_bin2_mt(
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

/* 4x4-binned active-camera-pixel reduced chi2 (~1.5 us with AVX-512) */
float pywfs_level_compute_chi2(const pywfs_fft_level_t *lv, float ron2, float floor_ph)
{
    const int   N      = lv->N;
    const int   Nc     = lv->N_cam;
    const int   nb     = Nc / 4;
    const float ii_thr = 0.25f / (float) (nb * nb > 0 ? nb * nb : 1);
    double      acc    = 0.0;
    int         n_act  = 0;

    if (lv->osamp == 2)
    {
        const float *ii_arr = lv->has_i_inc ? lv->i_inc_col : lv->I_coh;
        for (int bx = 0; bx < nb; bx++)
        {
            int xc0 = bx * 4;
            int xo0 = xc0 * 2;
            int sx  = xo0 / 16;
            int lx  = xo0 & 15; /* 0 or 8 (always aligned to 8 optical lanes = 4 camera cols) */
            int sb  = sx * N * 16;
            for (int by = 0; by < nb; by++)
            {
                int   yc0  = by * 4;
                float y_b  = 0.0f;
                float ih_b = 0.0f;
                float ii_b = 0.0f;
                float v_b  = 0.0f;
                for (int dy = 0; dy < 4; dy++)
                {
                    int          off = sb + (2 * (yc0 + dy)) * 16 + lx;
                    const float *py  = lv->Y_col + off;
                    const float *pih = lv->I_hat + off;
                    const float *pii = ii_arr + off;
                    for (int dx = 0; dx < 4; dx++)
                    {
                        int   k  = dx * 2;
                        float ih = pih[k];
                        y_b += py[k];
                        ih_b += ih;
                        ii_b += pii[k];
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
        return (n_act > 0) ? (float) (acc / (double) n_act) : 1.0f;
    }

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

/* Sum total predicted detector intensity sum(I_hat) over valid N x N pixels (<1.5 us in AVX-512) */
float pywfs_level_ihat_sum(const pywfs_fft_level_t *lv)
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
    return (float) (acc / (double) (lv->osamp * lv->osamp));
}

/* Unpack predicted detector intensity I_hat from strip-SoA layout into [N_cam x N_cam] row-major */
void pywfs_level_unpack_ihat_2d(const pywfs_fft_level_t *lv, float *out_2d)
{
    const int N  = lv->N;
    const int Nc = lv->N_cam;
    const int os = lv->osamp;
    if (os == 1)
    {
        const int S = lv->n_strips;
        for (int sx = 0; sx < S; sx++)
        {
            const int    x0   = sx * 16;
            const int    xend = (x0 + 16 < Nc) ? 16 : (Nc - x0);
            const float *base = lv->I_hat + (size_t) sx * (size_t) N * 16u;
            for (int y = 0; y < Nc; y++)
            {
                const float *src = base + (size_t) y * 16u;
                float       *dst = out_2d + (size_t) y * (size_t) Nc + x0;
                for (int lx = 0; lx < xend; lx++)
                {
                    dst[lx] = src[lx];
                }
            }
        }
    }
    else
    {
        for (int yc = 0; yc < Nc; yc++)
        {
            const int y   = yc * os;
            float    *dst = out_2d + (size_t) yc * (size_t) Nc;
            for (int xc = 0; xc < Nc; xc++)
            {
                const int x   = xc * os;
                const int off = ((x >> 4) * N + y) * 16 + (x & 15);
                dst[xc]       = lv->I_hat[off];
            }
        }
    }
}

/* Zero-FFT refresh of I_hat, inv_v, wbuf, wc_re, wc_im from pre-staged unit-flux (Ew, I_coh)
 * when a new detector frame Y_col arrives (bit-exact parity with forward pass3, ~3-5 us). */
typedef struct
{
    pywfs_fft_level_t *lv;
    float              flux;
    float              alpha;
    float              ron2;
    float              floor_ph;
} pywfs_refresh_icoh_arg_t;

static void pywfs_refresh_icoh_task(int tid, int nth, void *varg)
{
    const pywfs_refresh_icoh_arg_t *ra     = (const pywfs_refresh_icoh_arg_t *) varg;
    pywfs_fft_level_t              *lv     = ra->lv;
    const int                       N      = lv->N;
    const int                       S      = lv->n_strips;
    const int                       s0     = (tid * S) / nth;
    const int                       s1     = ((tid + 1) * S) / nth;
    const float                     a_inc  = (lv->has_i_inc && ra->alpha > 0.0f) ? ra->alpha : 0.0f;
    const float                     eff_fl = (lv->var_floor > ra->floor_ph) ? lv->var_floor
                                                                            : ra->floor_ph;
    const float                     wsc    = (lv->var_wscale > 0.0f) ? lv->var_wscale : 1.0f;
    const float                     fc     = ra->flux * (1.0f - a_inc);
    const float                     fi     = ra->flux * a_inc;
    const int                       ystep  = (lv->osamp == 2) ? 2 : 1;

#if defined(__AVX512F__)
    const __m512 vfc   = _mm512_set1_ps(fc);
    const __m512 vfi   = _mm512_set1_ps(fi);
    const __m512 vtwo  = _mm512_set1_ps(2.0f);
    const __m512 vfl   = _mm512_set1_ps(eff_fl);
    const __m512 vron2 = _mm512_set1_ps(ra->ron2);
    const __m512 vwsc  = _mm512_set1_ps(wsc);
    for (int sx = s0; sx < s1; sx++)
    {
        const int base  = sx * N * 16;
        const int nval  = (sx * 16 + 16 <= N) ? 16 : (N - sx * 16);
        __mmask16 lmask = (nval == 16) ? (__mmask16) 0xFFFFu : (__mmask16) ((1u << nval) - 1u);
        for (int y = 0; y < N; y += ystep)
        {
            const int off0 = base + y * 16;
            __m512    ic   = _mm512_load_ps(lv->I_coh + off0);
            __m512    ih   = _mm512_fmadd_ps(vfc, ic,
                                             _mm512_mul_ps(vfi, _mm512_load_ps(lv->i_inc_col + off0)));
            __m512    pg0  = _mm512_load_ps(lv->pg_col + off0);
            __m512    p2   = _mm512_mul_ps(vtwo, _mm512_mul_ps(vfc, pg0));
            __m512    iv   = _mm512_maskz_mov_ps(
                lmask,
                _mm512_mul_ps(
                    vwsc, pywfs_avx512_rcp_nr_ps(_mm512_add_ps(_mm512_max_ps(ih, vfl), vron2))));
            __m512 wb = _mm512_mul_ps(iv, _mm512_sub_ps(ih, _mm512_load_ps(lv->Y_col + off0)));
            _mm512_store_ps(lv->I_hat + off0, ih);
            _mm512_store_ps(lv->inv_v + off0, iv);
            _mm512_store_ps(lv->wbuf + off0, wb);
            _mm512_store_ps(lv->wc_re + off0, _mm512_mul_ps(p2, _mm512_load_ps(lv->Ew_re + off0)));
            _mm512_store_ps(lv->wc_im + off0, _mm512_mul_ps(p2, _mm512_load_ps(lv->Ew_im + off0)));
            if (lv->osamp == 2)
            {
                const int off1 = off0 + 16;
                _mm512_store_ps(lv->I_hat + off1, ih);
                _mm512_store_ps(lv->inv_v + off1, iv);
                _mm512_store_ps(lv->wbuf + off1, wb);
                _mm512_store_ps(lv->wc_re + off1,
                                _mm512_mul_ps(p2, _mm512_load_ps(lv->Ew_re + off1)));
                _mm512_store_ps(lv->wc_im + off1,
                                _mm512_mul_ps(p2, _mm512_load_ps(lv->Ew_im + off1)));
            }
        }
    }
#else
    for (int sx = s0; sx < s1; sx++)
    {
        const int base = sx * N * 16;
        const int nval = (sx * 16 + 16 <= N) ? 16 : (N - sx * 16);
        for (int y = 0; y < N; y += ystep)
        {
            const int off0 = base + y * 16;
            for (int lx = 0; lx < 16; lx++)
            {
                const int i0 = off0 + lx;
                if (lx < nval)
                {
                    float ih = fc * lv->I_coh[i0] + fi * lv->i_inc_col[i0];
                    float p2 = 2.0f * fc * lv->pg_col[i0];
                    float iv = wsc / (((ih > eff_fl) ? ih : eff_fl) + ra->ron2);
                    float wb = iv * (ih - lv->Y_col[i0]);
                    lv->I_hat[i0] = ih;
                    lv->inv_v[i0] = iv;
                    lv->wbuf[i0]  = wb;
                    lv->wc_re[i0] = p2 * lv->Ew_re[i0];
                    lv->wc_im[i0] = p2 * lv->Ew_im[i0];
                    if (lv->osamp == 2)
                    {
                        const int i1  = i0 + 16;
                        lv->I_hat[i1] = ih;
                        lv->inv_v[i1] = iv;
                        lv->wbuf[i1]  = wb;
                        lv->wc_re[i1] = p2 * lv->Ew_re[i1];
                        lv->wc_im[i1] = p2 * lv->Ew_im[i1];
                    }
                }
                else
                {
                    lv->I_hat[i0] = 0.0f;
                    lv->inv_v[i0] = 0.0f;
                    lv->wbuf[i0]  = 0.0f;
                    lv->wc_re[i0] = 0.0f;
                    lv->wc_im[i0] = 0.0f;
                    if (lv->osamp == 2)
                    {
                        const int i1  = i0 + 16;
                        lv->I_hat[i1] = 0.0f;
                        lv->inv_v[i1] = 0.0f;
                        lv->wbuf[i1]  = 0.0f;
                        lv->wc_re[i1] = 0.0f;
                        lv->wc_im[i1] = 0.0f;
                    }
                }
            }
        }
    }
#endif
}

void pywfs_level_refresh_from_icoh(
    pywfs_fft_pool_t  *pool,
    int                nth,
    pywfs_fft_level_t *lv,
    float              flux,
    float              alpha,
    float              ron2,
    float              floor_ph)
{
    int u_nth = (nth > lv->n_strips) ? lv->n_strips : nth;
    if (u_nth < 1) u_nth = 1;
    pywfs_refresh_icoh_arg_t ra = { lv, flux, alpha, ron2, floor_ph };
    pywfs_pool_run(pool, u_nth, pywfs_refresh_icoh_task, &ra);
}
