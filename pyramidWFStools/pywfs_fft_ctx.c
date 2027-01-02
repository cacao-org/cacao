// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

#ifndef _GNU_SOURCE
#    define _GNU_SOURCE
#endif

/**
 * @file    pywfs_fft_ctx.c
 * @brief   Two-level solver context, prolongation, low-precision modal GEMV and per-frame RTI driver
 */

#include "pywfs_fft_internal.h"
#include "pywfs_fft_dict.h"

void pywfs_ctx_init_prolong_table(pywfs_fft_ctx_t *ctx)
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

/* Generic island-preserving fine->coarse restriction using normalized transpose of P (R = D^-1 P^T) */
static void pywfs_restrict_f2c(const pywfs_fft_ctx_t *ctx, const float *phi_f, float *phi_c_out)
{
    const int n_c = ctx->coarse.n_pup;
    const int n_f = ctx->fine.n_pup;
    memset(phi_c_out, 0, (size_t) ctx->coarse.n_pup_pad * sizeof(float));
    if (!ctx->has_prol_tbl || n_c <= 0 || n_f <= 0)
    {
        return;
    }
    float *wsum = ctx->coarse.d_vec;
    memset(wsum, 0, (size_t) n_c * sizeof(float));
    for (int p = 0; p < n_f; p++)
    {
        const float vf = phi_f[p];
        const int   k  = p * 4;
        for (int j = 0; j < 4; j++)
        {
            const float w = ctx->prol_w[k + j];
            if (w > 0.0f)
            {
                const int cp = ctx->prol_i[k + j];
                phi_c_out[cp] += w * vf;
                wsum[cp] += w;
            }
        }
    }
    double msum = 0.0;
    for (int cp = 0; cp < n_c; cp++)
    {
        float v       = (wsum[cp] > 1e-6f) ? (phi_c_out[cp] / wsum[cp]) : 0.0f;
        phi_c_out[cp] = v;
        msum += (double) v;
    }
    const float mp = (float) (msum / (double) n_c);
    for (int cp = 0; cp < n_c; cp++)
    {
        phi_c_out[cp] -= mp;
    }
}

/* Prolongate a coarse correction delta_c and add onto fine phase (zero-mean + clamp + unwrap) */
static void pywfs_prolong_c2f_add(const pywfs_fft_ctx_t *ctx, const float *delta_c,
                                  pywfs_fft_level_t *lf)
{
    if (!ctx->has_prol_tbl || lf->n_pup <= 0)
    {
        return;
    }
    const int32_t *pi   = ctx->prol_i;
    const float   *pw   = ctx->prol_w;
    double         msum = 0.0;
    for (int p = 0; p < lf->n_pup; p++)
    {
        const int k = p * 4;
        float     d = pw[k] * delta_c[pi[k]] + pw[k + 1] * delta_c[pi[k + 1]] +
                      pw[k + 2] * delta_c[pi[k + 2]] + pw[k + 3] * delta_c[pi[k + 3]];
        if (d > 2.2f) d = 2.2f;
        if (d < -2.2f) d = -2.2f;
        float v = lf->phi[p] + d;
        if (v > 12.0f) v = 12.0f;
        if (v < -12.0f) v = -12.0f;
        lf->phi[p] = v;
        msum += (double) v;
    }
    const float mp = (float) (msum / (double) lf->n_pup);
    for (int p = 0; p < lf->n_pup; p++)
    {
        lf->phi[p] -= mp;
    }
    pywfs_level_unwrap_compact(lf, lf->phi);
    for (int p = lf->n_pup; p < lf->n_pup_pad; p++)
    {
        lf->phi[p] = 0.0f;
    }
}

void pywfs_ctx_init_lowprec_ex(pywfs_fft_ctx_t *ctx, int gemv_prec)
{
#if defined(__AVX512F__)
    if (ctx->p2m == NULL || ctx->n_mode <= 0 || ctx->fine.n_pup_pad <= 0)
    {
        return;
    }
    const int nm     = ctx->n_mode;
    const int np     = ctx->fine.n_pup;
    const int np_pad = ctx->fine.n_pup_pad; /* multiple of 32 */

    int want_f16 = (gemv_prec < 0 || gemv_prec == 1) ? 1 : 0;
#if defined(__AVX512BF16__)
    int want_bf16 = (gemv_prec < 0 || gemv_prec == 2) ? 1 : 0;
#else
    if (gemv_prec == 2) want_f16 = 1;
#endif

    /* Build row-scaled IEEE FP16 p2m table (10-bit mantissa, 2x smaller L3/DRAM footprint,
     * works on every AVX-512F CPU via vcvtph2ps + FP32 FMA with ~0.02% wavefront error) */
    if (want_f16 && !ctx->has_f16)
    {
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
    }

#if defined(__AVX512BF16__)
    /* Optional native BF16 table (vdpbf16ps, slightly faster on Zen 4/5 & SPR+) */
    if (want_bf16 && !ctx->has_bf16)
    {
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
    }
#endif /* __AVX512BF16__ */
#else
    (void) ctx;
    (void) gemv_prec;
#endif /* __AVX512F__ */
    if (!ctx->has_m2p_T && ctx->fine.has_junc_reg && ctx->m2p != NULL &&
        ctx->n_mode_hot == ctx->n_mode)
    {
        pywfs_ctx_init_junc_dm(ctx, NULL);
    }
}

void pywfs_ctx_init_lowprec(pywfs_fft_ctx_t *ctx)
{
    pywfs_ctx_init_lowprec_ex(ctx, -1);
}

void pywfs_ctx_init_junc_dm(pywfs_fft_ctx_t *ctx, const float *m2p_all_raw)
{
    if (ctx == NULL || ctx->has_m2p_T || !ctx->fine.has_junc_reg || ctx->fine.n_pup <= 0 ||
        ctx->n_mode <= 0)
    {
        return;
    }
    const pywfs_fft_level_t *lv     = &ctx->fine;
    const int                nm     = ctx->n_mode;
    const int                np     = lv->n_pup;
    const int                np_pad = lv->n_pup_pad;
    const float             *src    = m2p_all_raw;
    int                      stride = np;
    if (src == NULL)
    {
        if (ctx->m2p == NULL || ctx->n_mode_hot < nm)
        {
            return;
        }
        src    = ctx->m2p;
        stride = np_pad;
    }

    /* Generic sparse pixel subset needed for exact L_junc @ phi_dm + interior sig_g2_cam:
     *   1. All pixels with junc_diag > 0 and all their direct same-island neighbors (bit-exact RHS)
     *   2. Up to 512 uniformly strided interior edges for sig_g2_cam (all edges on small pupils) */
    uint8_t *need = (uint8_t *) calloc((size_t) np, sizeof(uint8_t));
    if (need == NULL)
    {
        return;
    }
    int n_act = 0;
    for (int p = 0; p < np; p++)
    {
        if (lv->junc_diag[p] > 0.0f)
        {
            n_act++;
            need[p] = 1u;
            const int32_t *nb  = lv->nbr_idx + (size_t) p * PYWFS_FFT_MAX_NBR;
            int            ncn = (int) lv->nbr_cnt[p];
            for (int j = 0; j < ncn; j++)
            {
                need[nb[j]] = 1u;
            }
        }
    }
    if (n_act == 0)
    {
        free(need);
        return;
    }

    int n_int_all = 0;
    for (int p = 0; p < np; p++)
    {
        if (lv->junc_w[p] > 0.0f) continue;
        const int32_t *nb  = lv->nbr_idx + (size_t) p * PYWFS_FFT_MAX_NBR;
        int            ncn = (int) lv->nbr_cnt[p];
        for (int j = 0; j < ncn; j++)
        {
            int q = nb[j];
            if (q > p && lv->junc_w[q] <= 0.0f) n_int_all++;
        }
    }
    const int e_step  = (n_int_all > 512) ? (n_int_all / 512) : 1;
    const int max_int = (n_int_all > 0) ? ((n_int_all + e_step - 1) / e_step) : 0;

    ctx->junc_act_idx = (int32_t *) pywfs_aligned_calloc((size_t) n_act, sizeof(int32_t));
    ctx->junc_int_p   = (max_int > 0) ? (int32_t *) pywfs_aligned_calloc((size_t) max_int, sizeof(int32_t)) : NULL;
    ctx->junc_int_q   = (max_int > 0) ? (int32_t *) pywfs_aligned_calloc((size_t) max_int, sizeof(int32_t)) : NULL;
    if (ctx->junc_act_idx == NULL || (max_int > 0 && (!ctx->junc_int_p || !ctx->junc_int_q)))
    {
        free(need);
        free(ctx->junc_act_idx); ctx->junc_act_idx = NULL;
        free(ctx->junc_int_p);   ctx->junc_int_p   = NULL;
        free(ctx->junc_int_q);   ctx->junc_int_q   = NULL;
        return;
    }

    int ia = 0;
    for (int p = 0; p < np; p++)
    {
        if (lv->junc_diag[p] > 0.0f) ctx->junc_act_idx[ia++] = p;
    }
    ctx->n_junc_act = ia;

    int ie = 0, seen_e = 0;
    for (int p = 0; p < np && ie < max_int; p++)
    {
        if (lv->junc_w[p] > 0.0f) continue;
        const int32_t *nb  = lv->nbr_idx + (size_t) p * PYWFS_FFT_MAX_NBR;
        int            ncn = (int) lv->nbr_cnt[p];
        for (int j = 0; j < ncn && ie < max_int; j++)
        {
            int q = nb[j];
            if (q > p && lv->junc_w[q] <= 0.0f)
            {
                if ((seen_e % e_step) == 0)
                {
                    ctx->junc_int_p[ie] = p;
                    ctx->junc_int_q[ie] = q;
                    need[p] = 1u;
                    need[q] = 1u;
                    ie++;
                }
                seen_e++;
            }
        }
    }
    ctx->n_junc_int_e = ie;

    int n_eval = 0;
    for (int p = 0; p < np; p++)
    {
        if (need[p]) n_eval++;
    }
    ctx->n_junc_eval   = n_eval;
    ctx->junc_eval_idx = (int32_t *) pywfs_aligned_calloc((size_t) n_eval, sizeof(int32_t));
    ctx->junc_eval_out = (float *) pywfs_aligned_calloc((size_t) n_eval, sizeof(float));
    const int nm_pad   = (nm + 31) & ~31; /* multiple of 32 for FP16 & BF16 */
    ctx->nm_pad        = nm_pad;
    ctx->dm_del_pad    = (float *) pywfs_aligned_calloc((size_t) nm_pad, sizeof(float));
    if (!ctx->junc_eval_idx || !ctx->junc_eval_out || !ctx->dm_del_pad)
    {
        free(need);
        return;
    }
    int ke = 0;
    for (int p = 0; p < np; p++)
    {
        if (need[p]) ctx->junc_eval_idx[ke++] = p;
    }
    free(need);

#if defined(__AVX512F__) && defined(__AVX512BF16__)
    ctx->m2p_T_bf16 =
        (uint16_t *) pywfs_aligned_calloc((size_t) n_eval * (size_t) nm_pad, sizeof(uint16_t));
    ctx->dm_del_bf16 = (uint16_t *) pywfs_aligned_calloc((size_t) nm_pad, sizeof(uint16_t));
    float *row_tmp   = (float *) pywfs_aligned_calloc((size_t) nm_pad, sizeof(float));
    if (ctx->m2p_T_bf16 != NULL && ctx->dm_del_bf16 != NULL && row_tmp != NULL)
    {
        for (int k = 0; k < n_eval; k++)
        {
            int p = ctx->junc_eval_idx[k];
            for (int m = 0; m < nm; m++)
            {
                row_tmp[m] = src[(size_t) m * (size_t) stride + (size_t) p];
            }
            for (int m = nm; m < nm_pad; m++) row_tmp[m] = 0.0f;
            uint16_t *dst = ctx->m2p_T_bf16 + (size_t) k * (size_t) nm_pad;
            for (int m = 0; m < nm_pad; m += 32)
            {
                __m512   v0 = _mm512_load_ps(row_tmp + m);
                __m512   v1 = _mm512_load_ps(row_tmp + m + 16);
                __m512bh b  = _mm512_cvtne2ps_pbh(v1, v0);
                _mm512_store_si512((void *) (dst + m), (__m512i) b);
            }
        }
        ctx->has_m2p_T = 1;
    }
    else
    {
        free(ctx->m2p_T_bf16);
        free(ctx->dm_del_bf16);
        ctx->m2p_T_bf16  = NULL;
        ctx->dm_del_bf16 = NULL;
    }
    free(row_tmp);
#elif defined(__AVX512F__)
    ctx->m2p_T_f16 = (uint16_t *) pywfs_aligned_calloc((size_t) n_eval * (size_t) nm_pad,
                                                       sizeof(uint16_t));
    ctx->m2p_T_f16_sc = (float *) pywfs_aligned_calloc((size_t) n_eval, sizeof(float));
    float *row_tmp    = (float *) pywfs_aligned_calloc((size_t) nm_pad, sizeof(float));
    if (ctx->m2p_T_f16 != NULL && ctx->m2p_T_f16_sc != NULL && row_tmp != NULL)
    {
        for (int k = 0; k < n_eval; k++)
        {
            int   p    = ctx->junc_eval_idx[k];
            float amax = 0.0f;
            for (int m = 0; m < nm; m++)
            {
                float v    = src[(size_t) m * (size_t) stride + (size_t) p];
                row_tmp[m] = v;
                float av   = fabsf(v);
                if (av > amax) amax = av;
            }
            for (int m = nm; m < nm_pad; m++) row_tmp[m] = 0.0f;
            float     s   = (amax > 1e-30f) ? (amax * (1.0f / 1024.0f)) : 1.0f;
            __m512    vis = _mm512_set1_ps(1.0f / s);
            uint16_t *dst = ctx->m2p_T_f16 + (size_t) k * (size_t) nm_pad;
            ctx->m2p_T_f16_sc[k] = s;
            for (int m = 0; m < nm_pad; m += 16)
            {
                __m512  v = _mm512_mul_ps(_mm512_load_ps(row_tmp + m), vis);
                __m256i h = _mm512_cvtps_ph(v, _MM_FROUND_TO_NEAREST_INT | _MM_FROUND_NO_EXC);
                _mm256_store_si256((__m256i *) (dst + m), h);
            }
        }
        ctx->has_m2p_T = 1;
    }
    else
    {
        free(ctx->m2p_T_f16);
        free(ctx->m2p_T_f16_sc);
        ctx->m2p_T_f16    = NULL;
        ctx->m2p_T_f16_sc = NULL;
    }
    free(row_tmp);
#else
    ctx->m2p_T = (float *) pywfs_aligned_calloc((size_t) n_eval * (size_t) nm_pad, sizeof(float));
    if (ctx->m2p_T != NULL)
    {
        for (int k = 0; k < n_eval; k++)
        {
            int    p   = ctx->junc_eval_idx[k];
            float *dst = ctx->m2p_T + (size_t) k * (size_t) nm_pad;
            for (int m = 0; m < nm; m++)
            {
                dst[m] = src[(size_t) m * (size_t) stride + (size_t) p];
            }
        }
        ctx->has_m2p_T = 1;
    }
#endif /* __AVX512F__ */
}

static void pywfs_level_build_junc_rhs_sparse(pywfs_fft_ctx_t *ctx, float lam_junc)
{
    pywfs_fft_level_t *lv     = &ctx->fine;
    float             *pdm    = lv->phi_dm;
    const int          n_eval = ctx->n_junc_eval;
    for (int k = 0; k < n_eval; k++)
    {
        pdm[ctx->junc_eval_idx[k]] = ctx->junc_eval_out[k];
    }

    double    g2s = 0.0;
    const int g2c = ctx->n_junc_int_e;
    for (int e = 0; e < g2c; e++)
    {
        float d = pdm[ctx->junc_int_p[e]] - pdm[ctx->junc_int_q[e]];
        g2s += (double) (d * d);
    }
    float os2_f      = (float) (lv->osamp * lv->osamp);
    float sig_g2_cam = (g2c > 0) ? (os2_f * (float) (g2s / (double) g2c)) : 0.0f;
    float beta_dm    = 1.0f / (1.0f + lam_junc * sig_g2_cam);

    const int n_act = ctx->n_junc_act;
    for (int k = 0; k < n_act; k++)
    {
        int            p   = ctx->junc_act_idx[k];
        int            i2d = lv->pup_2d_i[p];
        const int32_t *nb  = lv->nbr_idx + (size_t) p * PYWFS_FFT_MAX_NBR;
        int            ncn = (int) lv->nbr_cnt[p];
        float          wp  = lv->junc_w[p];
        float          vp  = pdm[p];
        float          acc = 0.0f;
        for (int j = 0; j < ncn; j++)
        {
            int q = nb[j];
            acc += 0.5f * (wp + lv->junc_w[q]) * (vp - pdm[q]);
        }
        acc *= beta_dm;
        lv->junc_rhs[p]      = acc;
        lv->junc_rhs_2d[i2d] = acc;
    }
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
void pywfs_gemv_f16_task(int tid, int nth, void *varg)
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
void pywfs_gemv_bf16_task(int tid, int nth, void *varg)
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
    pywfs_solve_stats_t     *stats_out)
{
    const int nth     = ctx->pool.nthreads;
    /* Keep 2D FFT transposes within a single 8-core CCD (avoids cross-CCD coherence traffic on
     * 16-thread ELT grids while letting GEMV/R_null span all `nth` threads across 2 CCDs' L3). */
    const int nth_fft = (nth > 8) ? 8 : nth;
    const int nm      = ctx->n_mode;
    const int use_rnull = (cfg->reg_mode == 1 && ctx->rnull.active) ? 1 : 0;
    pywfs_pool_begin_frame(&ctx->pool);
    float     flux_f;
    pywfs_level_pack_y_mt(&ctx->pool, nth_fft, &ctx->fine, Y_fine_2d, &flux_f);

    /* Causal detector-flux conservation (compensates ~3-4% aberrated spill outside M_foc) */
    if (!ctx->has_prev)
    {
        ctx->alpha_cnt     = 0u;
        ctx->alpha_num_ema = 0.0;
        ctx->alpha_d1_ema  = 0.0;
        ctx->alpha_da_ema  = 0.0;
    }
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

    ctx->fine.do_unwrap    = 1;
    ctx->fine.proximal_reg = 0;
    const float cg_tol2 = (cfg->cg_rel_tol > 0.0f) ? (cfg->cg_rel_tol * cfg->cg_rel_tol) : 0.0f;
    ctx->fine.early_chi2_thr = (cfg->early_chi2_thr > 0.0f) ? cfg->early_chi2_thr : 0.0f;
    ctx->fine.early_step_tol = (cfg->early_step_tol > 0.0f) ? cfg->early_step_tol : 0.0f;
    ctx->fine.cg_rel_tol2    = cg_tol2;
    ctx->fine.stop_fn        = NULL;
    ctx->fine.stop_user      = NULL;
    if (ctx->has_coarse)
    {
        ctx->coarse.do_unwrap      = 1;
        ctx->coarse.proximal_reg   = 0;
        ctx->coarse.early_chi2_thr = 0.0f;
        ctx->coarse.early_step_tol = (cfg->coarse_step_tol > 0.0f) ? cfg->coarse_step_tol : 0.0f;
        ctx->coarse.cg_rel_tol2    = cg_tol2;
        ctx->coarse.stop_fn        = NULL;
        ctx->coarse.stop_user      = NULL;
    }
    int gn_c_done = 0;
    int gn_f_done = 0;
    int cg_f_done = 0;

    const float os2_f       = (float) (ctx->fine.osamp * ctx->fine.osamp);
    const float n_pup_cam   = (float) (ctx->fine.n_pup > 0 ? ctx->fine.n_pup : 1) / os2_f;
    const int   coarse_bin2 = (ctx->has_coarse && ctx->coarse.N < ctx->fine.N_cam) ? 1 : 0;
    float       n_lit_w     = (ctx->rnull.active && ctx->rnull.n_det_lit > 1.0f)
                                  ? ctx->rnull.n_det_lit
                                  : (4.0f * n_pup_cam);
    float       i_bar_w     = flux_f / n_lit_w;
    int         do_cold     = (cfg->hotstart_mode == 0 || !ctx->has_prev || i_bar_w < 0.5f);
    int         instant_alpha = (!ctx->has_prev || cfg->alpha_ema_rate >= 0.999f);
    int         solve_amp   = (cfg->solve_amp != 0) ? 1 : 0;
    float       lam_lap_amp = (cfg->lam_lap_amp > 0.0f) ? cfg->lam_lap_amp : 30.0f;
    float       lam_l2_amp  = ((cfg->lam_l2_amp > 0.0f) ? cfg->lam_l2_amp : 8.0f) / os2_f;
    float       gamma_amp   = (cfg->gamma_amp > 0.0f) ? cfg->gamma_amp : 0.95f;
    float       ph_per_pup_f = flux_eff / n_pup_cam;
    float       ron2_phys   = cfg->ron_e * cfg->ron_e;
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
    /* Symmetric bright-star systematic variance floor: prevents dark Hilbert diffraction nulls
     * at spider/CO edges from getting 5-8x over-weighted (which lets quadratic |dEw|^2 flashes
     * flip the linear push-pull gradient sign), while staying exact Poisson+RON at faint flux. */
    float bright_frac     = 1.0f - bright_sc;
    float fl_f            = 2.0f * i_bar_sol * bright_frac;
    if (fl_f < 0.25f) fl_f = 0.25f;
    float ib_f            = (i_bar_sol > 0.25f) ? i_bar_sol : 0.25f;
    ctx->fine.var_floor   = fl_f;
    ctx->fine.var_wscale  = (((fl_f > ib_f) ? fl_f : ib_f) + ron2_phys) / (ib_f + ron2_phys);
    if (ctx->has_coarse)
    {
        float i_bar_c           = coarse_bin2 ? (4.0f * i_bar_sol) : i_bar_sol;
        float ron2_c            = coarse_bin2 ? (4.0f * ron2_phys) : ron2_phys;
        float fl_c              = 2.0f * i_bar_c * bright_frac;
        if (fl_c < 0.25f) fl_c  = 0.25f;
        float ib_c              = (i_bar_c > 0.25f) ? i_bar_c : 0.25f;
        ctx->coarse.var_floor   = fl_c;
        ctx->coarse.var_wscale  = (((fl_c > ib_c) ? fl_c : ib_c) + ron2_c) / (ib_c + ron2_c);
    }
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
    float lam_l2_rnull    = (lam_l2_base / os2_f) * fscale_f;
    float lam_l2_lap      = cfg->lam_l2 / os2_f;
    float chi2_pred       = 0.0f;
    float chi2_final      = 0.0f;
    float alpha_cur       = (cfg->use_alpha && ctx->has_prev) ? ctx->alpha_ema : 0.0f;
    int   alpha_est_valid = 0;
    int   has_fresh_fwd   = 0;

    /* Dimensionless Fisher-scaled spider-boundary junction SPD regularizer (multi-island only):
     * 2D Dirichlet energy phi^T L_junc phi is resolution-invariant, so scale by camera-grid
     * Fisher scale h_cam (~ 2 * flux / n_pup_cam) for identical physical strength at osamp=1/2. */
    if (use_rnull && ctx->fine.has_junc_reg && ctx->fine.n_pup > 0)
    {
        float coh_j = 1.0f - alpha_cur;
        if (coh_j < 0.25f) coh_j = 0.25f;
        float amp2_mean = (float) (ctx->fine.pup_amp2_sum / (double) ctx->fine.n_pup);
        float h_cam =
            (2.0f * flux_sol * coh_j * coh_j / (n_pup_cam > 1.0f ? n_pup_cam : 1.0f)) * amp2_mean;
        float eta_eff            = i_bar_sol / (i_bar_sol + 0.25f + ron2_phys);
        ctx->fine.junc_lam_scale = 0.625f * h_cam * eta_eff;
    }
    else
    {
        ctx->fine.junc_lam_scale = 0.0f;
    }

    /* Open-loop atmospheric junction MAP prior: regularize (phi - phi_dm) via L_junc so
     * smooth Kolmogorov turbulence and flat inter-petal pistons see zero bias while localized
     * +-2*pi DM corner wraps receive a direct restoring gradient every frame. */
    ctx->fine.has_junc_rhs = 0;
    if (ctx->fine.has_junc_reg && ctx->fine.junc_lam_scale > 0.0f && dm_modes_cur != NULL &&
        ctx->has_m2p_T && ctx->fine.phi_dm != NULL && ctx->fine.junc_rhs != NULL &&
        ctx->fine.phi_dm_2d != NULL && ctx->fine.junc_rhs_2d != NULL)
    {
        float dm_abs_max = 0.0f;
        for (int m = 0; m < nm; m++)
        {
            float v            = dm_del[m];
            ctx->dm_del_pad[m] = v;
            float av           = fabsf(v);
            if (av > dm_abs_max) dm_abs_max = av;
        }
        for (int m = nm; m < ctx->nm_pad; m++) ctx->dm_del_pad[m] = 0.0f;
        if (dm_abs_max > 1e-7f)
        {
#if defined(__AVX512F__) && defined(__AVX512BF16__)
            if (ctx->m2p_T_bf16 != NULL && ctx->dm_del_bf16 != NULL)
            {
                for (int m = 0; m < ctx->nm_pad; m += 32)
                {
                    __m512   v0 = _mm512_load_ps(ctx->dm_del_pad + m);
                    __m512   v1 = _mm512_load_ps(ctx->dm_del_pad + m + 16);
                    __m512bh b  = _mm512_cvtne2ps_pbh(v1, v0);
                    _mm512_store_si512((void *) (ctx->dm_del_bf16 + m), (__m512i) b);
                }
                pywfs_gemv_bf16_arg_t gba = { ctx->m2p_T_bf16, ctx->dm_del_bf16,
                                              ctx->junc_eval_out, ctx->n_junc_eval, ctx->nm_pad };
                pywfs_pool_run(&ctx->pool, nth, pywfs_gemv_bf16_task, &gba);
            }
            else
#endif
#if defined(__AVX512F__)
            if (ctx->m2p_T_f16 != NULL)
            {
                pywfs_gemv_f16_arg_t gfa = { ctx->m2p_T_f16, ctx->m2p_T_f16_sc, ctx->dm_del_pad,
                                             ctx->junc_eval_out, ctx->n_junc_eval, ctx->nm_pad };
                pywfs_pool_run(&ctx->pool, nth, pywfs_gemv_f16_task, &gfa);
            }
            else
#endif
            {
                pywfs_gemv_arg_t ga = { ctx->m2p_T, ctx->dm_del_pad, ctx->junc_eval_out,
                                        ctx->n_junc_eval, ctx->nm_pad };
                pywfs_pool_run(&ctx->pool, nth, pywfs_gemv_task, &ga);
            }
            pywfs_level_build_junc_rhs_sparse(ctx, ctx->fine.junc_lam_scale);
            ctx->fine.has_junc_rhs = 1;
        }
    }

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

    int   used_dict     = 0;
    int   dict_queried  = 0;
    float dict_dist1    = 0.0f;
    float dict_dt_us    = 0.0f;
    float flux_c        = 0.0f;
    float lam_c         = 0.0f;
    float ron_c         = 0.0f;
    float fscale_c      = 1.0f;
    int   coarse_packed = 0;
    int   rti_did_coarse = 0;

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

        /* Optional Phase-A Warm Coarse-Delta V-cycle (1c x n_cg_rti) before fine forward/RTI:
         * eliminates 1-frame low-order / island / upstream-DM1 lag on osamp=2 grids with ZERO
         * extra fine FFTs (fine forward prop below still feeds reuse_tag=2 into fine RTI!). */
        if (cfg->rti_coarse && ctx->has_coarse && !solve_amp)
        {
            int max_c = ctx->coarse.n_strips;
            if (ctx->coarse.N <= 128 && max_c > 4) max_c = 4;
            int nth_c = (nth_fft > max_c) ? max_c : nth_fft;
            if (nth_c < 1) nth_c = 1;
            if (coarse_bin2)
            {
                pywfs_level_pack_y_bin2_mt(&ctx->pool, nth_c, &ctx->coarse, Y_fine_2d,
                                           ctx->fine.N_cam, &flux_c);
            }
            else
            {
                pywfs_level_pack_y_mt(&ctx->pool, nth_c, &ctx->coarse, Y_fine_2d, &flux_c);
            }
            coarse_packed = 1;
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
            fscale_c = (ph_per_pup_c > 22.0f) ? (ph_per_pup_c / 22.0f) : 1.0f;
            lam_c    = (use_rnull ? 8.0f : (cfg->lam_lap * 3.5f)) * fscale_c;
            ron_c    = coarse_bin2 ? (2.0f * cfg->ron_e) : cfg->ron_e;

            const int n_c = ctx->coarse.n_pup;
            float     phi_c0_stk[4096];
            float    *phi_c0 = (n_c <= 4096) ? phi_c0_stk
                                             : (float *) malloc((size_t) n_c * sizeof(float));
            if (phi_c0 != NULL && n_c > 0)
            {
                pywfs_restrict_f2c(ctx, ctx->fine.phi, ctx->coarse.phi);
                memcpy(phi_c0, ctx->coarse.phi, (size_t) n_c * sizeof(float));
                float alpha_c = (cfg->use_alpha && ctx->coarse.has_i_inc) ? alpha_cur : 0.0f;
                int   n_cg_vc = (cfg->n_cg_rti > 0) ? cfg->n_cg_rti : 2;
                ctx->coarse.proximal_reg = 1;
                pywfs_level_solve_ex(&ctx->pool, nth_c, &ctx->coarse, flux_c, ron_c, lam_c,
                                     cfg->lam_l2 * fscale_c, 1, n_cg_vc, 0, cfg->use_alpha, 0,
                                     &alpha_c, NULL, 0, 0, lam_lap_amp, lam_l2_amp);
                ctx->coarse.proximal_reg = 0;
                if (ctx->coarse.last_gn_done > 0)
                {
                    for (int cp = 0; cp < n_c; cp++)
                    {
                        phi_c0[cp] = ctx->coarse.phi[cp] - phi_c0[cp];
                    }
                    pywfs_prolong_c2f_add(ctx, phi_c0, &ctx->fine);
                    gn_c_done += ctx->coarse.last_gn_done;
                    rti_did_coarse = 1;
                }
                if (phi_c0 != phi_c0_stk) free(phi_c0);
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
                            : (4.0f * n_pup_cam);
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
                                     cfg->lam_lap, lam_l2_lap, cfg->n_gn_rti, cfg->n_cg_rti,
                                     reuse_tag, cfg->use_alpha, instant_alpha, &alpha_cur,
                                     check_post ? &chi2_final : NULL, solve_amp, 0, lam_lap_amp,
                                     lam_l2_amp);
            }
            if (!check_post)
            {
                chi2_final = chi2_pred;
            }
            gn_f_done += ctx->fine.last_gn_done;
            cg_f_done += ctx->fine.last_cg_done;
            has_fresh_fwd         = check_post;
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
        int   n_gn_c_eff   = cfg->n_gn_c;
        int   n_gn_f_eff   = cfg->n_gn_f_cold;
        int   reuse_c_fwd  = 0;
        float alpha_c      = 0.0f;
        int   nth_c        = 1;

        if (ctx->has_coarse && cfg->n_gn_c > 0)
        {
            int max_c = ctx->coarse.n_strips;
            if (ctx->coarse.N <= 128 && max_c > 4)
            {
                max_c = 4;
            }
            nth_c = (nth_fft > max_c) ? max_c : nth_fft;
            if (nth_c < 1) nth_c = 1;

            alpha_c = (cfg->use_alpha && ctx->coarse.has_i_inc) ? alpha_cur : 0.0f;
            if (!coarse_packed)
            {
                if (coarse_bin2)
                {
                    pywfs_level_pack_y_bin2_mt(&ctx->pool, nth_c, &ctx->coarse, Y_fine_2d,
                                               ctx->fine.N_cam, &flux_c);
                }
                else
                {
                    pywfs_level_pack_y_mt(&ctx->pool, nth_c, &ctx->coarse, Y_fine_2d, &flux_c);
                }
                coarse_packed = 1;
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
                fscale_c = (ph_per_pup_c > 22.0f) ? (ph_per_pup_c / 22.0f) : 1.0f;
                /* Keep coarse grid strictly as a smooth low-order multigrid preconditioner so
                 * narrow 1-2 px pupil corners cannot alias/wrap onto a false coarse branch. */
                lam_c = (use_rnull ? 8.0f : (cfg->lam_lap * 3.5f)) * fscale_c;
                ron_c = coarse_bin2 ? (2.0f * cfg->ron_e) : cfg->ron_e;
            }

            /* Optional in-process libgric dictionary warm-start + zero-FFT c2_zero pre-gate.
             * Compute c2_zero FIRST (zero FFTs via I_coh0_col, ~1 us): in hotstart_mode=0, skip
             * the dictionary completely on quiet linear-basin frames (e.g. testOL pokes / flat WF)
             * so small-signal calibration & quiet closed-loop incur 0 us overhead and 0 bias. */
            pywfs_dict_t *dict_p = (pywfs_dict_t *) ctx->dict;
            if (cfg->use_dict && dict_p != NULL && dict_p->active)
            {
                const float ron_c2 = ron_c * ron_c;
                ctx->coarse.ep_use_chi = 0;

                float c2_zero;
                if (ctx->coarse.has_i_coh0)
                {
                    const int    n_soa = ctx->coarse.n_strips * ctx->coarse.N * 16;
                    const float  fc0   = flux_c * (1.0f - alpha_c);
                    const float  fi0   = flux_c * alpha_c;
                    const float *ic0   = ctx->coarse.I_coh0_col;
                    const float *iinc0 = ctx->coarse.i_inc_col;
                    const float *ibg0  = ctx->coarse.i_bg_col;
                    for (int p = 0; p < n_soa; p++)
                    {
                        float ih = fc0 * ic0[p];
                        if (ctx->coarse.has_i_inc) ih += fi0 * iinc0[p];
                        if (ctx->coarse.has_i_bg) ih += flux_c * ibg0[p];
                        ctx->coarse.I_hat[p] = ih;
                    }
                    c2_zero = pywfs_level_compute_chi2(&ctx->coarse, ron_c2, 0.25f);
                }
                else
                {
                    memset(ctx->coarse.phi, 0, (size_t) ctx->coarse.n_pup_pad * sizeof(float));
                    pywfs_level_build_ep(&ctx->coarse);
                    pywfs_level_run_prop(&ctx->pool, nth_c, &ctx->coarse, 0, flux_c, alpha_c,
                                         ron_c2, 0.25f, NULL, NULL);
                    c2_zero = pywfs_level_compute_chi2(&ctx->coarse, ron_c2, 0.25f);
                }

                const float i_bar_c =
                    flux_c / (float) ((ctx->coarse.N_cam > 0)
                                          ? ((size_t) ctx->coarse.N_cam * (size_t) ctx->coarse.N_cam)
                                          : 1u);
                const float c2_dict_entry = 1.0f + 1.2f * (1.0f + 0.25f * i_bar_c);
                const int   allow_dict    = (isfinite(c2_zero) && c2_zero > c2_dict_entry);

                if (allow_dict)
                {
                    dict_queried = 1;
                }
                if (allow_dict &&
                    pywfs_dict_query_warmstart(dict_p, ctx, Y_fine_2d, nth, cfg->dict_k,
                                               cfg->dict_max_dist, ctx->coarse.d_vec, &dict_dist1,
                                               &dict_dt_us))
                {
                    /* Candidate coarse chi2 at phi_dict_c (leaves Ep & I_hat ready for reuse!) */
                    memcpy(ctx->coarse.phi, ctx->coarse.d_vec,
                           (size_t) ctx->coarse.n_pup_pad * sizeof(float));
                    int cand_reuse = 1;
#if defined(__AVX512F__)
                    if (!ctx->coarse.use_fftw && ctx->coarse.lap_is_4nbr)
                    {
                        memset(ctx->coarse.phi_2d, 0, (size_t) ctx->coarse.wf_size * sizeof(float));
                        for (int p = 0; p < ctx->coarse.n_pup; p++)
                        {
                            ctx->coarse.phi_2d[ctx->coarse.pup_2d_i[p]] = ctx->coarse.phi[p];
                        }
                        pywfs_pool_run(&ctx->pool, nth_c, pywfs_build_ep_2d_task, &ctx->coarse);
                        pywfs_level_run_prop_ex(&ctx->pool, nth_c, &ctx->coarse, 0, 1, flux_c,
                                                alpha_c, ron_c2, 0.25f, NULL, NULL);
                        cand_reuse = 2;
                    }
                    else
#endif
                    {
                        pywfs_level_build_ep(&ctx->coarse);
                        pywfs_level_run_prop(&ctx->pool, nth_c, &ctx->coarse, 0, flux_c, alpha_c,
                                             ron_c2, 0.25f, NULL, NULL);
                    }
                    float c2_dict = pywfs_level_compute_chi2(&ctx->coarse, ron_c2, 0.25f);

                    if (isfinite(c2_dict) && c2_dict < 0.80f * c2_zero)
                    {
                        used_dict   = 1;
                        reuse_c_fwd = cand_reuse;
                        n_gn_c_eff  = (cfg->n_gn_c_warm >= 0) ? cfg->n_gn_c_warm : 1;
                        n_gn_f_eff  = (cfg->n_gn_f_warm > 0) ? cfg->n_gn_f_warm : 1;
                    }
                }
            }

            if (!used_dict)
            {
                memset(ctx->coarse.phi, 0, (size_t) ctx->coarse.n_pup_pad * sizeof(float));
            }
            if (n_gn_c_eff > 0)
            {
                pywfs_level_solve_ex(&ctx->pool, nth_c, &ctx->coarse, flux_c, ron_c, lam_c,
                                     cfg->lam_l2 * fscale_c, n_gn_c_eff, cfg->n_cg_c, reuse_c_fwd,
                                     cfg->use_alpha, instant_alpha, &alpha_c, NULL, 0, 0,
                                     lam_lap_amp, lam_l2_amp);
                gn_c_done += ctx->coarse.last_gn_done;
            }
            pywfs_prolong_c2f(ctx, &ctx->fine);
            pywfs_level_unwrap_compact(&ctx->fine, ctx->fine.phi);
        }
        else
        {
            memset(ctx->fine.phi, 0, (size_t) ctx->fine.n_pup_pad * sizeof(float));
        }
        memset(ctx->fine.chi, 0, (size_t) ctx->fine.n_pup_pad * sizeof(float));
        int skip_amp0 = (solve_amp && n_gn_f_eff >= 2) ? 1 : 0;
        if (use_rnull)
        {
            pywfs_rnull_solve_ex(&ctx->pool, nth_fft, nth, cfg->gemv_prec, &ctx->fine, &ctx->rnull,
                                 flux_sol, cfg->ron_e, lam_null, lam_l2_rnull, lam_mod_ptr,
                                 n_gn_f_eff, cfg->n_cg_f_cold, 0, cfg->use_alpha, instant_alpha,
                                 &alpha_cur, &chi2_final, solve_amp, skip_amp0, lam_lap_amp,
                                 lam_l2_amp);
        }
        else
        {
            pywfs_level_solve_ex(&ctx->pool, nth_fft, &ctx->fine, flux_sol, cfg->ron_e,
                                 cfg->lam_lap, lam_l2_lap, n_gn_f_eff, cfg->n_cg_f_cold, 0,
                                 cfg->use_alpha, instant_alpha, &alpha_cur, &chi2_final, solve_amp,
                                 skip_amp0, lam_lap_amp, lam_l2_amp);
        }
        gn_f_done += ctx->fine.last_gn_done;
        cg_f_done += ctx->fine.last_cg_done;

        /* Adaptive fine-GN polish: if WarmMG stopped early (n_gn_f_warm < n_gn_f_cold) before
         * high-order fine modes converged, continue directly in the WarmMG basin before considering
         * a full Cold TURBO restart. Preserves 4-island petal recovery AND full closed-loop Strehl. */
        if (used_dict && n_gn_f_eff < cfg->n_gn_f_cold && chi2_final > 1.25f)
        {
            int n_extra = cfg->n_gn_f_cold - n_gn_f_eff;
            if (use_rnull)
            {
                pywfs_rnull_solve_ex(&ctx->pool, nth_fft, nth, cfg->gemv_prec, &ctx->fine,
                                     &ctx->rnull, flux_sol, cfg->ron_e, lam_null, lam_l2_rnull,
                                     lam_mod_ptr, n_extra, cfg->n_cg_f_cold, 1, cfg->use_alpha,
                                     instant_alpha, &alpha_cur, &chi2_final, solve_amp, 0,
                                     lam_lap_amp, lam_l2_amp);
            }
            else
            {
                pywfs_level_solve_ex(&ctx->pool, nth_fft, &ctx->fine, flux_sol, cfg->ron_e,
                                     cfg->lam_lap, lam_l2_lap, n_extra, cfg->n_cg_f_cold, 1,
                                     cfg->use_alpha, instant_alpha, &alpha_cur, &chi2_final,
                                     solve_amp, 0, lam_lap_amp, lam_l2_amp);
            }
            gn_f_done += ctx->fine.last_gn_done;
            cg_f_done += ctx->fine.last_cg_done;
            n_gn_f_eff = cfg->n_gn_f_cold;
        }

        /* Monotonic safety fallback: if WarmMG still ended with high chi2, run full Cold TURBO
         * and keep whichever solution achieved lower reduced chi2. */
        float c2_warm_rescue = 1.0f + 1.5f * (1.0f + 0.35f * i_bar_sol);
        if (used_dict && ctx->has_coarse && chi2_final > c2_warm_rescue)
        {
            float chi2_warm = chi2_final;
            memcpy(ctx->fine.d_vec, ctx->fine.phi, (size_t) ctx->fine.n_pup_pad * sizeof(float));
            memset(ctx->coarse.phi, 0, (size_t) ctx->coarse.n_pup_pad * sizeof(float));
            float alpha_fb = alpha_cur;
            pywfs_level_solve_ex(&ctx->pool, nth_c, &ctx->coarse, flux_c, ron_c, lam_c,
                                 cfg->lam_l2 * fscale_c, cfg->n_gn_c, cfg->n_cg_c, 0,
                                 cfg->use_alpha, instant_alpha, &alpha_c, NULL, 0, 0, lam_lap_amp,
                                 lam_l2_amp);
            pywfs_prolong_c2f(ctx, &ctx->fine);
            pywfs_level_unwrap_compact(&ctx->fine, ctx->fine.phi);
            memset(ctx->fine.chi, 0, (size_t) ctx->fine.n_pup_pad * sizeof(float));
            int   skip_amp_fb = (solve_amp && cfg->n_gn_f_cold >= 2) ? 1 : 0;
            float chi2_cold   = chi2_warm;
            if (use_rnull)
            {
                pywfs_rnull_solve_ex(&ctx->pool, nth_fft, nth, cfg->gemv_prec, &ctx->fine,
                                     &ctx->rnull, flux_sol, cfg->ron_e, lam_null, lam_l2_rnull,
                                     lam_mod_ptr, cfg->n_gn_f_cold, cfg->n_cg_f_cold, 0,
                                     cfg->use_alpha, instant_alpha, &alpha_fb, &chi2_cold,
                                     solve_amp, skip_amp_fb, lam_lap_amp, lam_l2_amp);
            }
            else
            {
                pywfs_level_solve_ex(&ctx->pool, nth_fft, &ctx->fine, flux_sol, cfg->ron_e,
                                     cfg->lam_lap, lam_l2_lap, cfg->n_gn_f_cold, cfg->n_cg_f_cold,
                                     0, cfg->use_alpha, instant_alpha, &alpha_fb, &chi2_cold,
                                     solve_amp, skip_amp_fb, lam_lap_amp, lam_l2_amp);
            }
            if (chi2_cold < chi2_warm)
            {
                chi2_final = chi2_cold;
                alpha_cur  = alpha_fb;
                used_dict  = 0;
            }
            else
            {
                memcpy(ctx->fine.phi, ctx->fine.d_vec, (size_t) ctx->fine.n_pup_pad * sizeof(float));
            }
        }
        has_fresh_fwd   = 1;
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
        else if (!ctx->fine.has_i_coh0 && alpha_est_valid && cfg->alpha_ema_rate > 0.0f)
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
    int p2m_done = 0;
#if defined(__AVX512F__) && defined(__AVX512BF16__)
    if (!p2m_done && ctx->has_bf16 && (cfg->gemv_prec == 2 || (ctx->p2m == NULL && !ctx->has_f16)))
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
        p2m_done = 1;
    }
#endif
#if defined(__AVX512F__)
    if (!p2m_done && ctx->has_f16 && (cfg->gemv_prec >= 1 || ctx->p2m == NULL))
    {
        pywfs_gemv_f16_arg_t gfa = { ctx->p2m_f16, ctx->p2m_f16_scale, ctx->fine.phi, out_mval_wfs,
                                     nm, ctx->fine.n_pup_pad };
        pywfs_pool_run(&ctx->pool, nth, pywfs_gemv_f16_task, &gfa);
        p2m_done = 1;
    }
#endif
    if (!p2m_done && ctx->p2m != NULL)
    {
        pywfs_gemv_arg_t ga = { ctx->p2m, ctx->fine.phi, out_mval_wfs, nm, ctx->fine.n_pup_pad };
        pywfs_pool_run(&ctx->pool, nth, pywfs_gemv_task, &ga);
    }

    /* Noise-debiased causal incoherent halo alpha via two-point Richardson IV extrapolation:
     * Uses deterministic Delta0 = i_inc - I_coh(0) as instrumental variable and extrapolates
     * D(phi_t) vs D(0.5*(phi_t + phi_{t-1})) -> D_true = D_avg^2 / D_1 bounded in [D_1, D_0].
     * Runs every 8th valid frame (~0.2 forward props/frame amortized; zero bias across flux). */
    if (cfg->use_alpha && ctx->fine.has_i_inc && ctx->fine.has_i_coh0 && !instant_alpha &&
        alpha_est_valid && cfg->alpha_ema_rate > 0.0f)
    {
        const uint64_t k_stride = 8u;
        if ((ctx->alpha_cnt % k_stride) == 0u)
        {
            const int n_pup = ctx->fine.n_pup;
            if (!has_fresh_fwd)
            {
#if defined(__AVX512F__)
                if (!ctx->fine.use_fftw && ctx->fine.lap_is_4nbr)
                {
                    memset(ctx->fine.phi_2d, 0, (size_t) ctx->fine.wf_size * sizeof(float));
                    for (int p = 0; p < n_pup; p++)
                    {
                        ctx->fine.phi_2d[ctx->fine.pup_2d_i[p]] = ctx->fine.phi[p];
                    }
                    pywfs_pool_run(&ctx->pool, nth_fft, pywfs_build_ep_2d_task, &ctx->fine);
                    pywfs_level_run_prop_ex(&ctx->pool, nth_fft, &ctx->fine, 0, 1, flux_sol,
                                            alpha_cur, ron2_phys, 0.25f, NULL, NULL);
                }
                else
#endif
                {
                    pywfs_level_build_ep(&ctx->fine);
                    pywfs_level_run_prop(&ctx->pool, nth_fft, &ctx->fine, 0, flux_sol, alpha_cur,
                                         ron2_phys, 0.25f, NULL, NULL);
                }
            }
            double num_iv = 0.0, d1_iv = 0.0, d0_iv = 0.0, da_iv = 0.0;
            pywfs_level_iv_proj(&ctx->fine, flux_sol, ron2_phys, &num_iv, &d1_iv, &d0_iv);

            memcpy(ctx->fine.d_vec, ctx->fine.phi, (size_t) n_pup * sizeof(float));
            for (int p = 0; p < n_pup; p++)
            {
                ctx->fine.phi[p] = 0.5f * (ctx->fine.d_vec[p] + ctx->phi_prev[p]);
            }
            for (int p = n_pup; p < ctx->fine.n_pup_pad; p++)
            {
                ctx->fine.phi[p] = 0.0f;
            }
#if defined(__AVX512F__)
            if (!ctx->fine.use_fftw && ctx->fine.lap_is_4nbr)
            {
                memset(ctx->fine.phi_2d, 0, (size_t) ctx->fine.wf_size * sizeof(float));
                for (int p = 0; p < n_pup; p++)
                {
                    ctx->fine.phi_2d[ctx->fine.pup_2d_i[p]] = ctx->fine.phi[p];
                }
                pywfs_pool_run(&ctx->pool, nth_fft, pywfs_build_ep_2d_task, &ctx->fine);
                pywfs_level_run_prop_ex(&ctx->pool, nth_fft, &ctx->fine, 0, 1, flux_sol, alpha_cur,
                                        ron2_phys, 0.25f, NULL, NULL);
            }
            else
#endif
            {
                pywfs_level_build_ep(&ctx->fine);
                pywfs_level_run_prop(&ctx->pool, nth_fft, &ctx->fine, 0, flux_sol, alpha_cur,
                                     ron2_phys, 0.25f, NULL, NULL);
            }
            pywfs_level_iv_proj(&ctx->fine, flux_sol, ron2_phys, NULL, &da_iv, NULL);
            memcpy(ctx->fine.phi, ctx->fine.d_vec, (size_t) n_pup * sizeof(float));
            has_fresh_fwd = 0;

            if (d0_iv > 1e-9 && d1_iv > 0.05 * d0_iv && da_iv > 0.05 * d0_iv)
            {
                double rn = num_iv / d0_iv;
                double r1 = d1_iv / d0_iv;
                double ra = da_iv / d0_iv;
                if (ctx->alpha_cnt == 0u)
                {
                    ctx->alpha_num_ema = rn;
                    ctx->alpha_d1_ema  = r1;
                    ctx->alpha_da_ema  = ra;
                }
                else
                {
                    double rate_k =
                        1.0 - pow(1.0 - (double) cfg->alpha_ema_rate, (double) k_stride);
                    if (rate_k > 0.5) rate_k = 0.5;
                    ctx->alpha_num_ema += rate_k * (rn - ctx->alpha_num_ema);
                    ctx->alpha_d1_ema += rate_k * (r1 - ctx->alpha_d1_ema);
                    ctx->alpha_da_ema += rate_k * (ra - ctx->alpha_da_ema);
                }
                double r_true = (ctx->alpha_da_ema * ctx->alpha_da_ema) / ctx->alpha_d1_ema;
                if (r_true < ctx->alpha_d1_ema) r_true = ctx->alpha_d1_ema;
                if (r_true > 1.0) r_true = 1.0;
                double a_est = 1.0 - (ctx->alpha_num_ema / r_true);
                if (!isfinite(a_est) || a_est < 0.0) a_est = 0.0;
                if (a_est > 0.80) a_est = 0.80;
                ctx->alpha_ema = (float) a_est;
                alpha_cur      = ctx->alpha_ema;
            }
        }
        ctx->alpha_cnt++;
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
                            : (4.0f * n_pup_cam);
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

    /* Save Phase-A frame context so pywfs_fft_refine_frame() can keep refining between frames */
    ctx->ref_valid         = 1;
    ctx->ref_use_rnull     = use_rnull;
    ctx->ref_used_cold     = do_cold;
    ctx->ref_did_coarse    = (do_cold || rti_did_coarse);
    ctx->ref_coarse_packed = coarse_packed;
    ctx->ref_has_fresh_fwd = has_fresh_fwd;
    ctx->ref_has_lam_mod   = (lam_mod_ptr != NULL) ? 1 : 0;
    ctx->ref_solve_amp     = solve_amp;
    ctx->ref_flux_sol      = flux_sol;
    ctx->ref_flux_c        = flux_c;
    ctx->ref_bright_sc     = bright_sc;
    ctx->ref_alpha_cur     = alpha_cur;
    ctx->ref_lam_null      = lam_null;
    ctx->ref_lam_l2_rnull  = lam_l2_rnull;
    ctx->ref_lam_l2_lap    = lam_l2_lap;
    ctx->ref_lam_c         = lam_c;
    ctx->ref_ron_c         = ron_c;
    ctx->ref_fscale_c      = fscale_c;
    ctx->ref_lam_lap_amp   = lam_lap_amp;
    ctx->ref_lam_l2_amp    = lam_l2_amp;
    ctx->ref_chi2_final    = chi2_final;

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
        stats_out->used_cold    = do_cold;
        stats_out->used_dict    = used_dict;
        stats_out->dict_queried = dict_queried;
        stats_out->dict_dist1   = dict_dist1;
        stats_out->dict_dt_us   = dict_dt_us;
        stats_out->chi2_pred    = chi2_pred;
        stats_out->chi2_final   = chi2_final;
        stats_out->rms_rad      = (float) sqrt(s2 * inv_n);
        stats_out->scint_rms    = solve_amp ? (float) sqrt(c2 * inv_n) : 0.0f;
        stats_out->flux_ph      = flux_f;
        stats_out->coh_sr       = 1.0f - alpha_cur;
        stats_out->recgain_med  = rg_med;
        stats_out->gn_c_done    = gn_c_done;
        stats_out->gn_f_done    = gn_f_done;
        stats_out->cg_f_done    = cg_f_done;
    }
}

void pywfs_fft_refine_frame(
    pywfs_fft_ctx_t          *ctx,
    const float              *Y_fine_2d,
    const pywfs_solve_cfg_t  *scfg,
    const pywfs_refine_cfg_t *rcfg,
    pywfs_refine_stats_t     *rstats_out)
{
    if (rstats_out != NULL)
    {
        memset(rstats_out, 0, sizeof(*rstats_out));
    }
    if (ctx == NULL || scfg == NULL || rcfg == NULL || !ctx->ref_valid)
    {
        return;
    }
    if (rcfg->max_gn <= 0 && !rcfg->do_coarse)
    {
        return;
    }
    if (rcfg->stop_fn != NULL && rcfg->stop_fn(rcfg->stop_user))
    {
        if (rstats_out != NULL) rstats_out->preempted = 1;
        return;
    }

    const int   nth       = ctx->pool.nthreads;
    const int   nth_fft   = (nth > 8) ? 8 : nth;
    const int   use_rnull = ctx->ref_use_rnull;
    const int   solve_amp = ctx->ref_solve_amp;
    const int   n_cg_ref  = (rcfg->n_cg > 0) ? rcfg->n_cg : 2;
    const int   n_cg_c    = (rcfg->n_cg_c > 0) ? rcfg->n_cg_c : 2;
    const float step_tol  = (rcfg->step_tol > 0.0f) ? rcfg->step_tol : 0.02f;
    const float cg_tol2   = (scfg->cg_rel_tol > 0.0f) ? (scfg->cg_rel_tol * scfg->cg_rel_tol) : 0.0f;
    float       alpha_cur = ctx->ref_alpha_cur;
    float       chi2_now  = ctx->ref_chi2_final;
    int         fresh_fwd = ctx->ref_has_fresh_fwd;
    int         gn_done   = 0;
    int         c_done    = 0;
    int         preempted = 0;
    float       last_step = 0.0f;

    pywfs_pool_begin_frame(&ctx->pool);

    /* Phase B1: optional island-preserving coarse-delta V-cycle when Phase A skipped coarse */
    if (rcfg->do_coarse && ctx->has_coarse && !ctx->ref_did_coarse && !solve_amp &&
        Y_fine_2d != NULL)
    {
        int max_c = ctx->coarse.n_strips;
        if (ctx->coarse.N <= 128 && max_c > 4) max_c = 4;
        int nth_c = (nth_fft > max_c) ? max_c : nth_fft;
        if (nth_c < 1) nth_c = 1;

        const int coarse_bin2 = (ctx->coarse.N < ctx->fine.N_cam) ? 1 : 0;
        float     flux_c      = ctx->ref_flux_c;
        float     lam_c       = ctx->ref_lam_c;
        float     ron_c       = ctx->ref_ron_c;
        float     fscale_c    = ctx->ref_fscale_c;
        if (!ctx->ref_coarse_packed)
        {
            if (coarse_bin2)
            {
                pywfs_level_pack_y_bin2_mt(&ctx->pool, nth_c, &ctx->coarse, Y_fine_2d,
                                           ctx->fine.N_cam, &flux_c);
            }
            else
            {
                pywfs_level_pack_y_mt(&ctx->pool, nth_c, &ctx->coarse, Y_fine_2d, &flux_c);
            }
            if (ctx->ref_bright_sc < 1.0f)
            {
                const int n_y_c = ctx->coarse.n_strips * ctx->coarse.N * 16;
                for (int p = 0; p < n_y_c; p++)
                {
                    ctx->coarse.Y_col[p] *= ctx->ref_bright_sc;
                }
                flux_c *= ctx->ref_bright_sc;
            }
            float ph_per_pup_c =
                flux_c / (float) (ctx->coarse.n_pup > 0 ? ctx->coarse.n_pup : 1);
            fscale_c               = (ph_per_pup_c > 22.0f) ? (ph_per_pup_c / 22.0f) : 1.0f;
            lam_c                  = (use_rnull ? 8.0f : (scfg->lam_lap * 3.5f)) * fscale_c;
            ron_c                  = coarse_bin2 ? (2.0f * scfg->ron_e) : scfg->ron_e;
            ctx->ref_flux_c        = flux_c;
            ctx->ref_lam_c         = lam_c;
            ctx->ref_ron_c         = ron_c;
            ctx->ref_fscale_c      = fscale_c;
            ctx->ref_coarse_packed = 1;
        }

        if (rcfg->stop_fn != NULL && rcfg->stop_fn(rcfg->stop_user))
        {
            preempted = 1;
        }
        else
        {
            const int n_c    = ctx->coarse.n_pup;
            float    *phi_c0 = (float *) malloc((size_t) (n_c > 0 ? n_c : 1) * sizeof(float));
            if (phi_c0 != NULL)
            {
                pywfs_restrict_f2c(ctx, ctx->fine.phi, ctx->coarse.phi);
                memcpy(phi_c0, ctx->coarse.phi, (size_t) n_c * sizeof(float));
                float alpha_c = (scfg->use_alpha && ctx->coarse.has_i_inc) ? alpha_cur : 0.0f;
                ctx->coarse.proximal_reg   = 1;
                ctx->coarse.early_chi2_thr = 0.0f;
                ctx->coarse.early_step_tol = 0.0f;
                ctx->coarse.cg_rel_tol2    = cg_tol2;
                ctx->coarse.stop_fn        = rcfg->stop_fn;
                ctx->coarse.stop_user      = rcfg->stop_user;
                pywfs_level_solve_ex(&ctx->pool, nth_c, &ctx->coarse, flux_c, ron_c, lam_c,
                                     scfg->lam_l2 * fscale_c, 1, n_cg_c, 0, scfg->use_alpha, 0,
                                     &alpha_c, NULL, 0, 0, ctx->ref_lam_lap_amp,
                                     ctx->ref_lam_l2_amp);
                ctx->coarse.proximal_reg = 0;
                ctx->coarse.stop_fn      = NULL;
                ctx->coarse.stop_user    = NULL;
                if (ctx->coarse.last_preempted)
                {
                    preempted = 1;
                }
                else if (ctx->coarse.last_gn_done > 0)
                {
                    for (int cp = 0; cp < n_c; cp++)
                    {
                        phi_c0[cp] = ctx->coarse.phi[cp] - phi_c0[cp];
                    }
                    pywfs_prolong_c2f_add(ctx, phi_c0, &ctx->fine);
                    c_done    = 1;
                    fresh_fwd = 0;
                    if (rcfg->max_gn <= 0)
                    {
                        if (use_rnull && ctx->rnull.phi_ema != NULL)
                        {
                            const float w_ema = ctx->ref_used_cold ? 1.0f : 0.5f;
                            for (int p = 0; p < ctx->fine.n_pup; p++)
                            {
                                ctx->rnull.phi_ema[p] +=
                                    w_ema * (ctx->fine.phi[p] - ctx->phi_prev[p]);
                            }
                        }
                        memcpy(ctx->phi_prev, ctx->fine.phi,
                               (size_t) ctx->fine.n_pup_pad * sizeof(float));
                    }
                }
                free(phi_c0);
            }
        }
    }

    /* Phase B2: continuous fine GN polish steps until converged or new WFS frame arrives */
    const float *lam_mod_ptr =
        (use_rnull && ctx->ref_has_lam_mod) ? ctx->rnull.lam_mod : NULL;
    ctx->fine.early_chi2_thr = 0.0f;
    ctx->fine.early_step_tol = 0.0f;
    ctx->fine.cg_rel_tol2    = cg_tol2;
    ctx->fine.stop_fn        = rcfg->stop_fn;
    ctx->fine.stop_user      = rcfg->stop_user;

    for (int it = 0; !preempted && it < rcfg->max_gn; it++)
    {
        if (rcfg->stop_fn != NULL && rcfg->stop_fn(rcfg->stop_user))
        {
            preempted = 1;
            break;
        }
        float *c2_ptr    = (rcfg->chi2_tol > 0.0f) ? &chi2_now : NULL;
        int    reuse_tag = (fresh_fwd != 0) ? 1 : 0;
        if (use_rnull)
        {
            pywfs_rnull_solve_ex(&ctx->pool, nth_fft, nth, scfg->gemv_prec, &ctx->fine, &ctx->rnull,
                                 ctx->ref_flux_sol, scfg->ron_e, ctx->ref_lam_null,
                                 ctx->ref_lam_l2_rnull, lam_mod_ptr, 1, n_cg_ref, reuse_tag,
                                 scfg->use_alpha, 0, &alpha_cur, c2_ptr, solve_amp, 0,
                                 ctx->ref_lam_lap_amp, ctx->ref_lam_l2_amp);
        }
        else
        {
            pywfs_level_solve_ex(&ctx->pool, nth_fft, &ctx->fine, ctx->ref_flux_sol, scfg->ron_e,
                                 scfg->lam_lap, ctx->ref_lam_l2_lap, 1, n_cg_ref, reuse_tag,
                                 scfg->use_alpha, 0, &alpha_cur, c2_ptr, solve_amp, 0,
                                 ctx->ref_lam_lap_amp, ctx->ref_lam_l2_amp);
        }
        if (ctx->fine.last_gn_done > 0)
        {
            gn_done += ctx->fine.last_gn_done;
            last_step = ctx->fine.last_step_rms;
            /* Immediately commit refined solution to phi_prev (telescoping exact phi_ema) */
            if (use_rnull && ctx->rnull.phi_ema != NULL)
            {
                const float w_ema = ctx->ref_used_cold ? 1.0f : 0.5f;
                for (int p = 0; p < ctx->fine.n_pup; p++)
                {
                    ctx->rnull.phi_ema[p] += w_ema * (ctx->fine.phi[p] - ctx->phi_prev[p]);
                }
            }
            memcpy(ctx->phi_prev, ctx->fine.phi, (size_t) ctx->fine.n_pup_pad * sizeof(float));
            if (solve_amp && ctx->chi_prev != NULL)
            {
                memcpy(ctx->chi_prev, ctx->fine.chi,
                       (size_t) ctx->fine.n_pup_pad * sizeof(float));
            }
        }
        if (ctx->fine.last_preempted)
        {
            preempted = 1;
            break;
        }
        fresh_fwd = (c2_ptr != NULL) ? 1 : 0;
        if (last_step <= step_tol)
        {
            break;
        }
        if (rcfg->chi2_tol > 0.0f && isfinite(chi2_now) && chi2_now <= rcfg->chi2_tol)
        {
            break;
        }
    }

    ctx->fine.stop_fn      = NULL;
    ctx->fine.stop_user    = NULL;
    ctx->ref_has_fresh_fwd = fresh_fwd;
    ctx->ref_chi2_final    = chi2_now;
    pywfs_pool_end_frame(&ctx->pool);

    if (rstats_out != NULL)
    {
        rstats_out->gn_done       = gn_done;
        rstats_out->coarse_done   = c_done;
        rstats_out->preempted     = preempted;
        rstats_out->chi2_after    = chi2_now;
        rstats_out->last_step_rms = last_step;
    }
}

void pywfs_fft_compute_residual_2d(
    pywfs_fft_ctx_t *ctx,
    const float     *Y_fine_2d,
    const float     *mask_2d,
    int              fresh_fwd,
    int              use_alpha,
    int              solve_amp,
    float            ron_e,
    float           *out_res_2d)
{
    if (ctx == NULL || Y_fine_2d == NULL || out_res_2d == NULL)
    {
        return;
    }

    if (fresh_fwd)
    {
        int nth_fft = ctx->pool.nthreads;
        if (nth_fft > ctx->fine.n_strips) nth_fft = ctx->fine.n_strips;
        if (nth_fft < 1) nth_fft = 1;
        float alpha_r = (use_alpha && ctx->fine.has_i_inc) ? ctx->alpha_ema : 0.0f;
        ctx->fine.ep_use_chi = solve_amp ? 1 : 0;
        pywfs_level_build_ep(&ctx->fine);
        pywfs_level_run_prop(&ctx->pool, nth_fft, &ctx->fine, 0, 1.0f, alpha_r, ron_e * ron_e,
                             0.25f, NULL, NULL);
    }

    const size_t npix = (size_t) ctx->fine.N_cam * (size_t) ctx->fine.N_cam;
    pywfs_level_unpack_ihat_2d(&ctx->fine, out_res_2d);

    /* Keep Y strictly signed (NO max(Y, 0) pixel clamping!) to avoid RON rectification loss in
     * dark spider troughs; mask both sums identically to acquireWFSim's aol1_imWFS2 normalization. */
    double sum_y = 0.0;
    double sum_i = 0.0;
    if (mask_2d != NULL)
    {
        for (size_t i = 0; i < npix; i++)
        {
            float m = mask_2d[i];
            if (m > 0.0f)
            {
                float yv = isfinite(Y_fine_2d[i]) ? Y_fine_2d[i] : 0.0f;
                float iv = (isfinite(out_res_2d[i]) && out_res_2d[i] > 0.0f) ? out_res_2d[i] : 0.0f;
                sum_y += (double) (m * yv);
                sum_i += (double) (m * iv);
            }
        }
    }
    else
    {
        for (size_t i = 0; i < npix; i++)
        {
            float yv = isfinite(Y_fine_2d[i]) ? Y_fine_2d[i] : 0.0f;
            float iv = (isfinite(out_res_2d[i]) && out_res_2d[i] > 0.0f) ? out_res_2d[i] : 0.0f;
            sum_y += (double) yv;
            sum_i += (double) iv;
        }
    }

    const double inv_y = (sum_y > 1e-12) ? (1.0 / sum_y) : 0.0;
    const double inv_i = (sum_i > 1e-12) ? (1.0 / sum_i) : 0.0;
    if (mask_2d != NULL)
    {
        for (size_t i = 0; i < npix; i++)
        {
            float m = mask_2d[i];
            if (m > 0.0f)
            {
                float yv = isfinite(Y_fine_2d[i]) ? Y_fine_2d[i] : 0.0f;
                float iv = (isfinite(out_res_2d[i]) && out_res_2d[i] > 0.0f) ? out_res_2d[i] : 0.0f;
                out_res_2d[i] = (float) ((double) m * ((double) yv * inv_y - (double) iv * inv_i));
            }
            else
            {
                out_res_2d[i] = 0.0f;
            }
        }
    }
    else
    {
        for (size_t i = 0; i < npix; i++)
        {
            float yv = isfinite(Y_fine_2d[i]) ? Y_fine_2d[i] : 0.0f;
            float iv = (isfinite(out_res_2d[i]) && out_res_2d[i] > 0.0f) ? out_res_2d[i] : 0.0f;
            out_res_2d[i] = (float) ((double) yv * inv_y - (double) iv * inv_i);
        }
    }
}
