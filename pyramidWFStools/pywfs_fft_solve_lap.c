// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

#ifndef _GNU_SOURCE
#    define _GNU_SOURCE
#endif

/**
 * @file    pywfs_fft_solve_lap.c
 * @brief   Spider-aware unwrap, 2D pupil Laplacian tasks and legacy Laplacian GN-CG solver
 */

#include "pywfs_fft_internal.h"

/* Exact coordinate descent on same-island Dirichlet roughness E(phi) = sum_{(p,q)} (phi_p - phi_q)^2
 * over integer 2*pi shifts using ALL same-island neighbors (never BFS parents only).
 * Every accepted flip strictly lowers E(phi), making single-pixel +-2*pi avalanches impossible
 * while pulling local wrap outliers back to the smooth sheet and preserving smooth >pi ramps. */
void pywfs_level_unwrap_compact(const pywfs_fft_level_t *lv, float *phi)
{
    if (!lv->do_unwrap || lv->unwrap_ord == NULL || lv->n_pup <= 1)
    {
        return;
    }
    const int      n_pup = lv->n_pup;
    const int32_t *ord   = lv->unwrap_ord;
    const uint8_t *ncnt  = lv->unwrap_ncnt;
    const int32_t *nidx  = lv->unwrap_nidx;
    int            n_unw = 0;
    for (int pass = 0; pass < 4; pass++)
    {
        int n_flips = 0;
        for (int k = 0; k < n_pup; k++)
        {
            int nc = (int) ncnt[k];
            if (nc <= 0)
            {
                continue;
            }
            int            p   = ord[k];
            const int32_t *nb  = nidx + (size_t) k * PYWFS_FFT_MAX_NBR;
            float          ref = 0.0f;
            for (int j = 0; j < nc; j++)
            {
                ref += phi[nb[j]];
            }
            ref /= (float) nc;
            float d = phi[p] - ref;
            if (d > 3.14159265f || d < -3.14159265f)
            {
                float v = phi[p] - 6.283185307f * roundf(d * 0.159154943f);
                if (v > 12.0f) v = 12.0f;
                if (v < -12.0f) v = -12.0f;
                phi[p] = v;
                n_flips++;
                n_unw++;
            }
        }
        if (n_flips == 0)
        {
            break;
        }
    }
    if (n_unw > 0)
    {
        double msum = 0.0;
        for (int p = 0; p < n_pup; p++)
        {
            msum += (double) phi[p];
        }
        float mp = (float) (msum / (double) n_pup);
        for (int p = 0; p < n_pup; p++)
        {
            phi[p] -= mp;
        }
    }
}

#if defined(__AVX512F__)
void pywfs_level_unwrap_2d(const pywfs_fft_level_t *lv, float *phi_2d)
{
    if (!lv->do_unwrap || lv->unwrap_2d_i == NULL || lv->n_pup <= 1)
    {
        return;
    }
    const int      n_pup = lv->n_pup;
    const int32_t *ord2d = lv->unwrap_2d_i;
    const uint8_t *ncnt  = lv->unwrap_ncnt;
    const int32_t *n2d   = lv->unwrap_n2d;
    int            n_unw = 0;
    for (int pass = 0; pass < 4; pass++)
    {
        int n_flips = 0;
        for (int k = 0; k < n_pup; k++)
        {
            int nc = (int) ncnt[k];
            if (nc <= 0)
            {
                continue;
            }
            int            i2d = ord2d[k];
            const int32_t *nb  = n2d + (size_t) k * PYWFS_FFT_MAX_NBR;
            float          ref = 0.0f;
            for (int j = 0; j < nc; j++)
            {
                ref += phi_2d[nb[j]];
            }
            ref /= (float) nc;
            float d = phi_2d[i2d] - ref;
            if (d > 3.14159265f || d < -3.14159265f)
            {
                float v = phi_2d[i2d] - 6.283185307f * roundf(d * 0.159154943f);
                if (v > 12.0f) v = 12.0f;
                if (v < -12.0f) v = -12.0f;
                phi_2d[i2d] = v;
                n_flips++;
                n_unw++;
            }
        }
        if (n_flips == 0)
        {
            break;
        }
    }
    if (n_unw > 0)
    {
        double msum = 0.0;
        for (int p = 0; p < n_pup; p++)
        {
            msum += (double) phi_2d[lv->pup_2d_i[p]];
        }
        float mp = (float) (msum / (double) n_pup);
        for (int p = 0; p < n_pup; p++)
        {
            phi_2d[lv->pup_2d_i[p]] -= mp;
        }
    }
}
#endif /* __AVX512F__ */

#if defined(__AVX512F__)
/* Parallel AVX-512 2D-padded Ep builder (supports optional exp(chi) beam amplitude) */
void pywfs_build_ep_2d_task(int tid, int nth, void *varg)
{
    pywfs_fft_level_t *lv      = (pywfs_fft_level_t *) varg;
    const int          nc      = lv->n_chunks;
    const int          c0      = (tid * nc) / nth;
    const int          c1      = ((tid + 1) * nc) / nth;
    const int          use_chi = lv->ep_use_chi;
    for (int ch = c0; ch < c1; ch++)
    {
        __mmask16 ma  = (__mmask16) lv->m_act[ch];
        int       off = ch * 16;
        if (!ma)
        {
            _mm512_store_ps(lv->Ep_re_2d + off, _mm512_setzero_ps());
            _mm512_store_ps(lv->Ep_im_2d + off, _mm512_setzero_ps());
            continue;
        }
        __m512 ph = _mm512_load_ps(lv->phi_2d + off);
        __m512 am = _mm512_load_ps(lv->amp_2d + off);
        if (use_chi)
        {
            am = _mm512_mul_ps(am, pywfs_avx512_exp_ps(_mm512_load_ps(lv->chi_2d + off)));
        }
        __m512 sn, cs;
        pywfs_avx512_sincos_ps(ph, &sn, &cs);
        _mm512_store_ps(lv->Ep_re_2d + off, _mm512_maskz_mov_ps(ma, _mm512_mul_ps(am, cs)));
        _mm512_store_ps(lv->Ep_im_2d + off, _mm512_maskz_mov_ps(ma, _mm512_mul_ps(am, sn)));
    }
}

typedef struct
{
    pywfs_fft_level_t *lv;
    pywfs_fft_pool_t  *pool;
    const float       *xp;
    float             *yp;
    const float       *xc;
    float             *yc;
    float              lam_lap_p;
    float              lam_l2_p;
    float              lam_lap_c;
    float              lam_l2_c;
} pywfs_reg2d_joint_arg_t;

void pywfs_reg2d_and_dot_task(int tid, int nth, void *varg)
{
    pywfs_reg2d_arg_t *ra   = (pywfs_reg2d_arg_t *) varg;
    pywfs_fft_level_t *lv   = ra->lv;
    const int          nc   = lv->n_chunks;
    const int          ws   = lv->wf_stride;
    const int          c0   = (tid * nc) / nth;
    const int          c1   = ((tid + 1) * nc) / nth;
    const __m512       vl   = _mm512_set1_ps(ra->lam_lap);
    const __m512       v2   = _mm512_set1_ps(ra->lam_l2);
    __m512             vdot = _mm512_setzero_ps();

    for (int ch = c0; ch < c1; ch++)
    {
        __mmask16 ma = (__mmask16) lv->m_act[ch];
        if (!ma)
        {
            continue;
        }
        int    off = ch * 16;
        __m512 xc  = _mm512_load_ps(ra->x + off);
        __m512 acc = _mm512_mul_ps(_mm512_load_ps(lv->deg_2d + off), xc);
        acc = _mm512_mask_sub_ps(acc, (__mmask16) lv->m_L[ch], acc, _mm512_loadu_ps(ra->x + off - 1));
        acc = _mm512_mask_sub_ps(acc, (__mmask16) lv->m_R[ch], acc, _mm512_loadu_ps(ra->x + off + 1));
        acc = _mm512_mask_sub_ps(acc, (__mmask16) lv->m_U[ch], acc, _mm512_load_ps(ra->x + off - ws));
        acc = _mm512_mask_sub_ps(acc, (__mmask16) lv->m_D[ch], acc, _mm512_load_ps(ra->x + off + ws));
        __m512 yv = _mm512_load_ps(ra->y + off);
        yv        = _mm512_fmadd_ps(vl, acc, _mm512_fmadd_ps(v2, xc, yv));
        yv        = _mm512_maskz_mov_ps(ma, yv);
        _mm512_store_ps(ra->y + off, yv);
        vdot = _mm512_fmadd_ps(xc, yv, vdot);
    }
    ra->pool->reduce_buf[tid][0] = (double) _mm512_reduce_add_ps(vdot);
}

/* Single-barrier joint phase + log-amplitude Laplacian + fused total dot(xp,yp)+dot(xc,yc) */
static void pywfs_reg2d_joint_and_dot_task(int tid, int nth, void *varg)
{
    pywfs_reg2d_joint_arg_t *ra   = (pywfs_reg2d_joint_arg_t *) varg;
    pywfs_fft_level_t       *lv   = ra->lv;
    const int                nc   = lv->n_chunks;
    const int                ws   = lv->wf_stride;
    const int                c0   = (tid * nc) / nth;
    const int                c1   = ((tid + 1) * nc) / nth;
    const __m512             vlp  = _mm512_set1_ps(ra->lam_lap_p);
    const __m512             v2p  = _mm512_set1_ps(ra->lam_l2_p);
    const __m512             vlc  = _mm512_set1_ps(ra->lam_lap_c);
    const __m512             v2c  = _mm512_set1_ps(ra->lam_l2_c);
    __m512                   vdot = _mm512_setzero_ps();

    for (int ch = c0; ch < c1; ch++)
    {
        __mmask16 ma = (__mmask16) lv->m_act[ch];
        if (!ma)
        {
            continue;
        }
        __mmask16 ml  = (__mmask16) lv->m_L[ch];
        __mmask16 mr  = (__mmask16) lv->m_R[ch];
        __mmask16 mu  = (__mmask16) lv->m_U[ch];
        __mmask16 md  = (__mmask16) lv->m_D[ch];
        int       off = ch * 16;
        __m512    deg = _mm512_load_ps(lv->deg_2d + off);

        __m512 xp   = _mm512_load_ps(ra->xp + off);
        __m512 accp = _mm512_mul_ps(deg, xp);
        accp        = _mm512_mask_sub_ps(accp, ml, accp, _mm512_loadu_ps(ra->xp + off - 1));
        accp        = _mm512_mask_sub_ps(accp, mr, accp, _mm512_loadu_ps(ra->xp + off + 1));
        accp        = _mm512_mask_sub_ps(accp, mu, accp, _mm512_load_ps(ra->xp + off - ws));
        accp        = _mm512_mask_sub_ps(accp, md, accp, _mm512_load_ps(ra->xp + off + ws));
        __m512 yp   = _mm512_load_ps(ra->yp + off);
        yp          = _mm512_maskz_mov_ps(ma, _mm512_fmadd_ps(vlp, accp, _mm512_fmadd_ps(v2p, xp, yp)));
        _mm512_store_ps(ra->yp + off, yp);
        vdot = _mm512_fmadd_ps(xp, yp, vdot);

        __m512 xc   = _mm512_load_ps(ra->xc + off);
        __m512 accc = _mm512_mul_ps(deg, xc);
        accc        = _mm512_mask_sub_ps(accc, ml, accc, _mm512_loadu_ps(ra->xc + off - 1));
        accc        = _mm512_mask_sub_ps(accc, mr, accc, _mm512_loadu_ps(ra->xc + off + 1));
        accc        = _mm512_mask_sub_ps(accc, mu, accc, _mm512_load_ps(ra->xc + off - ws));
        accc        = _mm512_mask_sub_ps(accc, md, accc, _mm512_load_ps(ra->xc + off + ws));
        __m512 yc   = _mm512_load_ps(ra->yc + off);
        yc          = _mm512_maskz_mov_ps(ma, _mm512_fmadd_ps(vlc, accc, _mm512_fmadd_ps(v2c, xc, yc)));
        _mm512_store_ps(ra->yc + off, yc);
        vdot = _mm512_fmadd_ps(xc, yc, vdot);
    }
    ra->pool->reduce_buf[tid][0] = (double) _mm512_reduce_add_ps(vdot);
}

/* Fast AVX-512 2D-padded fused-5-pass solver (exact parity with compact path; supports optional
 * joint log-amplitude scintillation chi at zero extra 2D FFTs) */
static void pywfs_level_solve_avx512_2d(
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
    float              lam_l2_amp)
{
    const float ron2     = ron_e * ron_e;
    const float floor_ph = 0.25f;
    const int   n_pup    = lv->n_pup;
    const int   nc       = lv->n_chunks;
    float       alpha    = (alpha_io != NULL && use_alpha && lv->has_i_inc) ? *alpha_io : 0.0f;

    lv->ep_use_chi     = solve_amp ? 1 : 0;
    lv->last_gn_done   = 0;
    lv->last_cg_done   = 0;
    lv->last_step_rms  = 0.0f;
    lv->last_preempted = 0;

    /* reuse_first_fwd==2 means caller already populated phi_2d[, chi_2d] & Ep_2d and ran fwd */
    if (reuse_first_fwd != 2)
    {
        /* Scatter compact lv->phi [and lv->chi] -> 2D-padded buffers */
        memset(lv->phi_2d, 0, (size_t) lv->wf_size * sizeof(float));
        for (int p = 0; p < n_pup; p++)
        {
            lv->phi_2d[lv->pup_2d_i[p]] = lv->phi[p];
        }
        if (solve_amp)
        {
            memset(lv->chi_2d, 0, (size_t) lv->wf_size * sizeof(float));
            for (int p = 0; p < n_pup; p++)
            {
                lv->chi_2d[lv->pup_2d_i[p]] = lv->chi[p];
            }
        }
        /* If reusing first forward pass (RTI), sync Ep_re/im_2d from phi_2d[, chi_2d] */
        if (reuse_first_fwd == 1)
        {
            pywfs_pool_run(pool, nth, pywfs_build_ep_2d_task, lv);
        }
    }

    const __m512 z0     = _mm512_setzero_ps();
    const __m512 vmin4  = _mm512_set1_ps(1e-4f);
    const __m512 vhi12  = _mm512_set1_ps(12.0f);
    const __m512 vlo12  = _mm512_set1_ps(-12.0f);
    const __m512 vhi12c = _mm512_set1_ps(1.2f);
    const __m512 vlo12c = _mm512_set1_ps(-1.2f);

    int   early_fwd_done  = 0;
    int   have_chi2_final = 0;
    float chi2_cached     = 0.0f;

    for (int it = 0; it < n_gn; it++)
    {
        if (lv->stop_fn != NULL && lv->stop_fn(lv->stop_user))
        {
            lv->last_preempted = 1;
            break;
        }
        int do_amp      = (solve_amp && !(skip_amp_iter0 && it == 0));
        int need_fwd    = early_fwd_done ? 0 : (it > 0 || !reuse_first_fwd);
        early_fwd_done  = 0;
        int need_ialpha = (use_alpha && fit_alpha_inner && lv->has_i_inc);
        int can_fuse_fg = (need_fwd && !need_ialpha);

        if (need_fwd)
        {
            pywfs_pool_run(pool, nth, pywfs_build_ep_2d_task, lv);
        }

        if (can_fuse_fg)
        {
            /* Fused 5-pass forward + gradient (g_2d[, gc_2d]) = J^T(W(I_hat - Y)) */
            pywfs_level_run_fused5_2d_amp(pool, nth, lv, 0, flux, alpha, ron2, floor_ph, NULL, NULL,
                                          lv->g_2d, do_amp ? lv->gc_2d : NULL);
        }
        else
        {
            if (need_fwd)
            {
                pywfs_level_run_prop_ex(pool, nth, lv, 0, 1, flux, alpha, ron2, floor_ph, NULL,
                                        NULL);
            }
            if (need_ialpha)
            {
                float amax = (it == 0 && !reuse_first_fwd) ? 0.75f : 0.85f;
                pywfs_level_update_alpha(lv, flux, ron2, floor_ph, amax, &alpha);
            }
            pywfs_level_run_prop_amp(pool, nth, lv, 2, 1, flux, alpha, ron2, floor_ph, NULL, NULL,
                                     lv->g_2d, do_amp ? lv->gc_2d : NULL);
        }

        float coh_s       = 1.0f - alpha;
        float reg_scale   = (coh_s > 0.25f) ? coh_s : 0.25f;
        float lam_lap_eff = lam_lap * reg_scale;
        float lam_l2_eff  = lam_l2 * reg_scale;
        float os2_f       = (float) (lv->osamp * lv->osamp);
        float fish_scale  = 2.0f * flux * coh_s * coh_s /
                            ((float) (n_pup > 0 ? n_pup : 1) * os2_f);

        /* Add Laplacian + L2 to gradient(s) in parallel (skipped for proximal defect-correction) */
        if (!do_amp)
        {
            if (!lv->proximal_reg)
            {
                pywfs_reg2d_arg_t rga = { lv, pool, lv->phi_2d, lv->g_2d, lam_lap_eff, lam_l2_eff };
                pywfs_pool_run(pool, nth, pywfs_reg2d_and_dot_task, &rga);
            }
        }
        else
        {
            pywfs_reg2d_joint_arg_t rja = { lv,         pool,       lv->phi_2d, lv->g_2d,
                                            lv->chi_2d, lv->gc_2d,  lam_lap_eff, lam_l2_eff,
                                            lam_lap_amp, lam_l2_amp };
            pywfs_pool_run(pool, nth, pywfs_reg2d_joint_and_dot_task, &rja);
        }

        /* Build Jacobi preconditioner & initialize CG (vectorized AVX-512) */
        const __m512 vfish  = _mm512_set1_ps(fish_scale);
        const __m512 vfish2 = _mm512_set1_ps(2.0f * fish_scale);
        const __m512 vlap   = _mm512_set1_ps(lam_lap_eff);
        const __m512 vl2    = _mm512_set1_ps(lam_l2_eff);
        const __m512 vlapc  = _mm512_set1_ps(lam_lap_amp);
        const __m512 vl2c   = _mm512_set1_ps(lam_l2_amp);
        __m512       vrz    = z0;
        for (int ch = 0; ch < nc; ch++)
        {
            __mmask16 ma  = (__mmask16) lv->m_act[ch];
            int       off = ch * 16;
            if (!ma)
            {
                _mm512_store_ps(lv->d_2d + off, z0);
                _mm512_store_ps(lv->p_2d + off, z0);
                if (do_amp)
                {
                    _mm512_store_ps(lv->dc_2d + off, z0);
                    _mm512_store_ps(lv->pc_2d + off, z0);
                }
                continue;
            }
            __m512 deg = _mm512_load_ps(lv->deg_2d + off);
            __m512 a2;
            if (solve_amp)
            {
                __m512 er = _mm512_load_ps(lv->Ep_re_2d + off);
                __m512 ei = _mm512_load_ps(lv->Ep_im_2d + off);
                a2        = _mm512_fmadd_ps(er, er, _mm512_mul_ps(ei, ei));
            }
            else
            {
                a2 = _mm512_load_ps(lv->amp2_2d + off);
            }
            __m512 diag = _mm512_fmadd_ps(vfish, a2, _mm512_fmadd_ps(vlap, deg, vl2));
            __m512 ivd = _mm512_maskz_mov_ps(ma, pywfs_avx512_rcp_nr_ps(_mm512_max_ps(diag, vmin4)));
            __m512 rv  = _mm512_maskz_sub_ps(ma, z0, _mm512_load_ps(lv->g_2d + off));
            __m512 zv  = _mm512_mul_ps(ivd, rv);
            _mm512_store_ps(lv->inv_diag_2d + off, ivd);
            _mm512_store_ps(lv->d_2d + off, z0);
            _mm512_store_ps(lv->r_2d + off, rv);
            _mm512_store_ps(lv->z_2d + off, zv);
            _mm512_store_ps(lv->p_2d + off, zv);
            vrz = _mm512_fmadd_ps(rv, zv, vrz);

            if (do_amp)
            {
                __m512 diagc = _mm512_fmadd_ps(vfish2, a2, _mm512_fmadd_ps(vlapc, deg, vl2c));
                __m512 ivdc  = _mm512_maskz_mov_ps(
                    ma, pywfs_avx512_rcp_nr_ps(_mm512_max_ps(diagc, vmin4)));
                __m512 rvc = _mm512_maskz_sub_ps(ma, z0, _mm512_load_ps(lv->gc_2d + off));
                __m512 zvc = _mm512_mul_ps(ivdc, rvc);
                _mm512_store_ps(lv->inv_dchi_2d + off, ivdc);
                _mm512_store_ps(lv->dc_2d + off, z0);
                _mm512_store_ps(lv->rc_2d + off, rvc);
                _mm512_store_ps(lv->zc_2d + off, zvc);
                _mm512_store_ps(lv->pc_2d + off, zvc);
                vrz = _mm512_fmadd_ps(rvc, zvc, vrz);
            }
        }
        double rz_old  = (double) _mm512_reduce_add_ps(vrz);
        double rz_init = rz_old;

        for (int cg = 0; cg < n_cg; cg++)
        {
            if (rz_old < 1e-20)
            {
                break;
            }
            lv->last_cg_done++;
            /* Fused 5-pass J^T W J p -> Ap_2d[, Apc_2d] + single-barrier Laplacian & pAp dot */
            pywfs_level_run_fused5_2d_amp(pool, nth, lv, 1, flux, alpha, ron2, floor_ph, lv->p_2d,
                                          do_amp ? lv->pc_2d : NULL, lv->Ap_2d,
                                          do_amp ? lv->Apc_2d : NULL);
            if (!do_amp)
            {
                pywfs_reg2d_arg_t rca = { lv, pool, lv->p_2d, lv->Ap_2d, lam_lap_eff, lam_l2_eff };
                pywfs_pool_run(pool, nth, pywfs_reg2d_and_dot_task, &rca);
            }
            else
            {
                pywfs_reg2d_joint_arg_t rjc = { lv,         pool,       lv->p_2d, lv->Ap_2d,
                                                lv->pc_2d,  lv->Apc_2d, lam_lap_eff, lam_l2_eff,
                                                lam_lap_amp, lam_l2_amp };
                pywfs_pool_run(pool, nth, pywfs_reg2d_joint_and_dot_task, &rjc);
            }
            double pAp = 0.0;
            for (int t = 0; t < nth; t++)
            {
                pAp += pool->reduce_buf[t][0];
            }
            if (pAp <= 1e-20)
            {
                break;
            }
            __m512 va   = _mm512_set1_ps((float) (rz_old / pAp));
            __m512 vrz2 = z0;
            for (int ch = 0; ch < nc; ch++)
            {
                __mmask16 ma = (__mmask16) lv->m_act[ch];
                if (!ma) continue;
                int    off = ch * 16;
                __m512 pv  = _mm512_load_ps(lv->p_2d + off);
                _mm512_store_ps(lv->d_2d + off,
                                _mm512_fmadd_ps(va, pv, _mm512_load_ps(lv->d_2d + off)));
                __m512 rv = _mm512_fnmadd_ps(va, _mm512_load_ps(lv->Ap_2d + off),
                                             _mm512_load_ps(lv->r_2d + off));
                __m512 zv = _mm512_mul_ps(_mm512_load_ps(lv->inv_diag_2d + off), rv);
                _mm512_store_ps(lv->r_2d + off, rv);
                _mm512_store_ps(lv->z_2d + off, zv);
                vrz2 = _mm512_fmadd_ps(rv, zv, vrz2);
                if (do_amp)
                {
                    __m512 pvc = _mm512_load_ps(lv->pc_2d + off);
                    _mm512_store_ps(lv->dc_2d + off,
                                    _mm512_fmadd_ps(va, pvc, _mm512_load_ps(lv->dc_2d + off)));
                    __m512 rvc = _mm512_fnmadd_ps(va, _mm512_load_ps(lv->Apc_2d + off),
                                                  _mm512_load_ps(lv->rc_2d + off));
                    __m512 zvc = _mm512_mul_ps(_mm512_load_ps(lv->inv_dchi_2d + off), rvc);
                    _mm512_store_ps(lv->rc_2d + off, rvc);
                    _mm512_store_ps(lv->zc_2d + off, zvc);
                    vrz2 = _mm512_fmadd_ps(rvc, zvc, vrz2);
                }
            }
            double rz_new = (double) _mm512_reduce_add_ps(vrz2);
            if (rz_new < 1e-20)
            {
                break;
            }
            if (lv->cg_rel_tol2 > 0.0f && rz_new <= (double) lv->cg_rel_tol2 * rz_init)
            {
                break;
            }
            if (cg + 1 < n_cg && lv->stop_fn != NULL && lv->stop_fn(lv->stop_user))
            {
                lv->last_preempted = 1;
                break;
            }
            __m512 vb = _mm512_set1_ps((float) (rz_new / rz_old));
            for (int ch = 0; ch < nc; ch++)
            {
                __mmask16 ma = (__mmask16) lv->m_act[ch];
                if (!ma) continue;
                int off = ch * 16;
                _mm512_store_ps(lv->p_2d + off,
                                _mm512_fmadd_ps(vb, _mm512_load_ps(lv->p_2d + off),
                                                _mm512_load_ps(lv->z_2d + off)));
                if (do_amp)
                {
                    _mm512_store_ps(lv->pc_2d + off,
                                    _mm512_fmadd_ps(vb, _mm512_load_ps(lv->pc_2d + off),
                                                    _mm512_load_ps(lv->zc_2d + off)));
                }
            }
            rz_old = rz_new;
        }

        /* Damped step guard + NaN safety + clamp [-12, 12] + zero-mean piston removal */
        __m512 vn2  = z0;
        __m512 vnc2 = z0;
        for (int ch = 0; ch < nc; ch++)
        {
            __mmask16 ma = (__mmask16) lv->m_act[ch];
            if (!ma) continue;
            int       off = ch * 16;
            __m512    dv  = _mm512_load_ps(lv->d_2d + off);
            __m512    dz  = _mm512_sub_ps(dv, dv);
            __mmask16 ok  = _mm512_cmp_ps_mask(dz, dz, _CMP_EQ_OQ) & ma;
            dv            = _mm512_maskz_mov_ps(ok, dv);
            _mm512_store_ps(lv->d_2d + off, dv);
            vn2 = _mm512_fmadd_ps(dv, dv, vn2);
            if (do_amp)
            {
                __m512    dvc = _mm512_load_ps(lv->dc_2d + off);
                __m512    dzc = _mm512_sub_ps(dvc, dvc);
                __mmask16 okc = _mm512_cmp_ps_mask(dzc, dzc, _CMP_EQ_OQ) & ma;
                dvc           = _mm512_maskz_mov_ps(okc, dvc);
                _mm512_store_ps(lv->dc_2d + off, dvc);
                vnc2 = _mm512_fmadd_ps(dvc, dvc, vnc2);
            }
        }
        float        step_rms = (float) sqrt((double) _mm512_reduce_add_ps(vn2) /
                                             (double) (n_pup > 0 ? n_pup : 1));
        float        damp     = (step_rms > 1.5f) ? (1.5f / step_rms) : 1.0f;
        __m512       vdamp    = _mm512_set1_ps(damp);
        const __m512 vdhi     = _mm512_set1_ps(2.2f);
        const __m512 vdlo     = _mm512_set1_ps(-2.2f);
        __m512       vsum     = z0;
        for (int ch = 0; ch < nc; ch++)
        {
            __mmask16 ma = (__mmask16) lv->m_act[ch];
            if (!ma) continue;
            int    off = ch * 16;
            __m512 sd  = _mm512_mul_ps(vdamp, _mm512_load_ps(lv->d_2d + off));
            sd         = _mm512_min_ps(vdhi, _mm512_max_ps(vdlo, sd));
            __m512 nv  = _mm512_add_ps(sd, _mm512_load_ps(lv->phi_2d + off));
            nv         = _mm512_min_ps(vhi12, _mm512_max_ps(vlo12, nv));
            nv         = _mm512_maskz_mov_ps(ma, nv);
            _mm512_store_ps(lv->phi_2d + off, nv);
            vsum = _mm512_add_ps(vsum, nv);
        }
        __m512 vmp = _mm512_set1_ps(_mm512_reduce_add_ps(vsum) / (float) (n_pup > 0 ? n_pup : 1));
        for (int ch = 0; ch < nc; ch++)
        {
            __mmask16 ma = (__mmask16) lv->m_act[ch];
            if (!ma) continue;
            int off = ch * 16;
            _mm512_store_ps(lv->phi_2d + off,
                            _mm512_maskz_sub_ps(ma, _mm512_load_ps(lv->phi_2d + off), vmp));
        }
        pywfs_level_unwrap_2d(lv, lv->phi_2d);
        lv->last_gn_done  = it + 1;
        lv->last_step_rms = step_rms;

        if (do_amp)
        {
            float  sc_rms = (float) sqrt((double) _mm512_reduce_add_ps(vnc2) /
                                         (double) (n_pup > 0 ? n_pup : 1));
            float  damp_c = (sc_rms > 0.4f) ? (0.4f / sc_rms) : 1.0f;
            __m512 vdampc = _mm512_set1_ps(damp_c);
            __m512 vtwo   = _mm512_set1_ps(2.0f);
            __m512 ve1    = z0;
            for (int ch = 0; ch < nc; ch++)
            {
                __mmask16 ma = (__mmask16) lv->m_act[ch];
                if (!ma) continue;
                int    off = ch * 16;
                __m512 nc_ = _mm512_fmadd_ps(vdampc, _mm512_load_ps(lv->dc_2d + off),
                                             _mm512_load_ps(lv->chi_2d + off));
                nc_        = _mm512_min_ps(vhi12c, _mm512_max_ps(vlo12c, nc_));
                nc_        = _mm512_maskz_mov_ps(ma, nc_);
                _mm512_store_ps(lv->chi_2d + off, nc_);
                __m512 e2c = pywfs_avx512_exp_ps(_mm512_mul_ps(vtwo, nc_));
                ve1        = _mm512_fmadd_ps(_mm512_maskz_load_ps(ma, lv->amp2_2d + off), e2c, ve1);
            }
            double e1   = (double) _mm512_reduce_add_ps(ve1);
            float  dchi = (e1 > 1e-12) ? (-0.5f * (float) log(e1 / lv->pup_amp2_sum)) : 0.0f;
            __m512 vdc  = _mm512_set1_ps(dchi);
            for (int ch = 0; ch < nc; ch++)
            {
                __mmask16 ma = (__mmask16) lv->m_act[ch];
                if (!ma) continue;
                int    off = ch * 16;
                __m512 nc_ = _mm512_add_ps(_mm512_load_ps(lv->chi_2d + off), vdc);
                nc_        = _mm512_min_ps(vhi12c, _mm512_max_ps(vlo12c, nc_));
                _mm512_store_ps(lv->chi_2d + off, _mm512_maskz_mov_ps(ma, nc_));
            }
        }

        if (lv->last_preempted)
        {
            break;
        }
        if (it + 1 < n_gn && !solve_amp && step_rms <= 1.5f)
        {
            if (lv->early_chi2_thr <= 0.0f && lv->early_step_tol > 0.0f &&
                step_rms <= lv->early_step_tol)
            {
                break;
            }
            if (lv->early_chi2_thr > 0.0f &&
                (lv->early_step_tol <= 0.0f || step_rms <= lv->early_step_tol))
            {
                pywfs_pool_run(pool, nth, pywfs_build_ep_2d_task, lv);
                pywfs_level_run_prop_ex(pool, nth, lv, 0, 1, flux, alpha, ron2, floor_ph, NULL,
                                        NULL);
                float c2_now = pywfs_level_compute_chi2(lv, ron2, floor_ph);
                if (isfinite(c2_now) && c2_now <= lv->early_chi2_thr)
                {
                    chi2_cached     = c2_now;
                    have_chi2_final = 1;
                    break;
                }
                early_fwd_done = 1;
            }
        }
    }

    if (chi2_out != NULL)
    {
        if (have_chi2_final)
        {
            *chi2_out = chi2_cached;
        }
        else if (!lv->last_preempted)
        {
            pywfs_pool_run(pool, nth, pywfs_build_ep_2d_task, lv);
            pywfs_level_run_prop_ex(pool, nth, lv, 0, 1, flux, alpha, ron2, floor_ph, NULL, NULL);
            if (use_alpha && fit_alpha_inner && lv->has_i_inc)
            {
                pywfs_level_update_alpha(lv, flux, ron2, floor_ph, 0.85f, &alpha);
            }
            *chi2_out = pywfs_level_compute_chi2(lv, ron2, floor_ph);
        }
    }

    /* Gather 2D-padded lv->phi_2d [and lv->chi_2d] -> compact vectors */
    for (int p = 0; p < n_pup; p++)
    {
        lv->phi[p] = lv->phi_2d[lv->pup_2d_i[p]];
    }
    for (int p = n_pup; p < lv->n_pup_pad; p++)
    {
        lv->phi[p] = 0.0f;
    }
    if (solve_amp)
    {
        for (int p = 0; p < n_pup; p++)
        {
            lv->chi[p] = lv->chi_2d[lv->pup_2d_i[p]];
        }
        for (int p = n_pup; p < lv->n_pup_pad; p++)
        {
            lv->chi[p] = 0.0f;
        }
    }
    if (alpha_io != NULL)
    {
        *alpha_io = alpha;
    }
}
#endif /* __AVX512F__ */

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
    float              lam_l2_amp)
{
#if defined(__AVX512F__)
    if (!lv->use_fftw && lv->lap_is_4nbr)
    {
        pywfs_level_solve_avx512_2d(pool, nth, lv, flux, ron_e, lam_lap, lam_l2, n_gn, n_cg,
                                    reuse_first_fwd, use_alpha, fit_alpha_inner, alpha_io, chi2_out,
                                    solve_amp, skip_amp_iter0, lam_lap_amp, lam_l2_amp);
        return;
    }
#endif
    const float ron2     = ron_e * ron_e;
    const float floor_ph = 0.25f;
    const int   n_pup    = lv->n_pup;
    const int   n_pad    = lv->n_pup_pad;
    float       alpha    = (alpha_io != NULL && use_alpha && lv->has_i_inc) ? *alpha_io : 0.0f;

    lv->ep_use_chi     = solve_amp ? 1 : 0;
    lv->last_gn_done   = 0;
    lv->last_cg_done   = 0;
    lv->last_step_rms  = 0.0f;
    lv->last_preempted = 0;

    int   early_fwd_done  = 0;
    int   have_chi2_final = 0;
    float chi2_cached     = 0.0f;

    for (int it = 0; it < n_gn; it++)
    {
        if (lv->stop_fn != NULL && lv->stop_fn(lv->stop_user))
        {
            lv->last_preempted = 1;
            break;
        }
        int do_amp     = (solve_amp && !(skip_amp_iter0 && it == 0));
        int need_fwd   = early_fwd_done ? 0 : (it > 0 || !reuse_first_fwd);
        early_fwd_done = 0;
        if (need_fwd)
        {
            pywfs_level_build_ep(lv);
            pywfs_level_run_prop(pool, nth, lv, 0, flux, alpha, ron2, floor_ph, NULL, NULL);
        }
        if (use_alpha && fit_alpha_inner && lv->has_i_inc)
        {
            float amax = (it == 0 && !reuse_first_fwd) ? 0.75f : 0.85f;
            pywfs_level_update_alpha(lv, flux, ron2, floor_ph, amax, &alpha);
        }

        float coh_s       = 1.0f - alpha;
        float reg_scale   = (coh_s > 0.25f) ? coh_s : 0.25f;
        float lam_lap_eff = lam_lap * reg_scale;
        float lam_l2_eff  = lam_l2 * reg_scale;
        float os2_f       = (float) (lv->osamp * lv->osamp);
        float fish_scale  = 2.0f * flux * coh_s * coh_s /
                            ((float) (n_pup > 0 ? n_pup : 1) * os2_f);
        for (int p = 0; p < n_pup; p++)
        {
            float a2 = solve_amp ? (lv->Ep_re[p] * lv->Ep_re[p] + lv->Ep_im[p] * lv->Ep_im[p])
                                 : lv->pup_amp2[p];
            float diag = fish_scale * a2 + lam_lap_eff * lv->lap_deg[p] + lam_l2_eff;
            lv->inv_diag[p] = 1.0f / (diag > 1e-4f ? diag : 1e-4f);
            if (do_amp)
            {
                float diagc = 2.0f * fish_scale * a2 + lam_lap_amp * lv->lap_deg[p] + lam_l2_amp;
                lv->inv_dchi[p] = 1.0f / (diagc > 1e-4f ? diagc : 1e-4f);
            }
        }

        pywfs_level_run_prop_amp(pool, nth, lv, 2, 0, flux, alpha, ron2, floor_ph, NULL, NULL,
                                 lv->g_vec, do_amp ? lv->gc_vec : NULL);
        if (!lv->proximal_reg)
        {
            pywfs_level_add_reg(lv, lv->phi, lv->g_vec, lam_lap_eff, lam_l2_eff);
        }
        if (do_amp)
        {
            pywfs_level_add_reg(lv, lv->chi, lv->gc_vec, lam_lap_amp, lam_l2_amp);
        }

        double rz_old = 0.0;
        for (int p = 0; p < n_pup; p++)
        {
            float r      = -lv->g_vec[p];
            float z      = lv->inv_diag[p] * r;
            lv->d_vec[p] = 0.0f;
            lv->r_vec[p] = r;
            lv->z_vec[p] = z;
            lv->p_vec[p] = z;
            rz_old += (double) r * (double) z;
            if (do_amp)
            {
                float rc      = -lv->gc_vec[p];
                float zc      = lv->inv_dchi[p] * rc;
                lv->dc_vec[p] = 0.0f;
                lv->rc_vec[p] = rc;
                lv->zc_vec[p] = zc;
                lv->pc_vec[p] = zc;
                rz_old += (double) rc * (double) zc;
            }
        }
        for (int p = n_pup; p < n_pad; p++)
        {
            lv->d_vec[p] = 0.0f;
            lv->p_vec[p] = 0.0f;
            if (do_amp)
            {
                lv->dc_vec[p] = 0.0f;
                lv->pc_vec[p] = 0.0f;
            }
        }

        double rz_init = rz_old;
        for (int cg = 0; cg < n_cg; cg++)
        {
            if (rz_old < 1e-20)
            {
                break;
            }
            lv->last_cg_done++;
            pywfs_level_run_prop_amp(pool, nth, lv, 1, 0, flux, alpha, ron2, floor_ph, lv->p_vec,
                                     do_amp ? lv->pc_vec : NULL, NULL, NULL);
            pywfs_level_run_prop_amp(pool, nth, lv, 2, 0, flux, alpha, ron2, floor_ph, NULL, NULL,
                                     lv->Ap_vec, do_amp ? lv->Apc_vec : NULL);
            pywfs_level_add_reg(lv, lv->p_vec, lv->Ap_vec, lam_lap_eff, lam_l2_eff);
            if (do_amp)
            {
                pywfs_level_add_reg(lv, lv->pc_vec, lv->Apc_vec, lam_lap_amp, lam_l2_amp);
            }

            double pAp = 0.0;
            for (int p = 0; p < n_pup; p++)
            {
                pAp += (double) lv->p_vec[p] * (double) lv->Ap_vec[p];
                if (do_amp)
                {
                    pAp += (double) lv->pc_vec[p] * (double) lv->Apc_vec[p];
                }
            }
            if (pAp <= 1e-20)
            {
                break;
            }
            float  cg_a   = (float) (rz_old / pAp);
            double rz_new = 0.0;
            for (int p = 0; p < n_pup; p++)
            {
                lv->d_vec[p] += cg_a * lv->p_vec[p];
                float r       = lv->r_vec[p] - cg_a * lv->Ap_vec[p];
                float z       = lv->inv_diag[p] * r;
                lv->r_vec[p]  = r;
                lv->z_vec[p]  = z;
                rz_new += (double) r * (double) z;
                if (do_amp)
                {
                    lv->dc_vec[p] += cg_a * lv->pc_vec[p];
                    float rc       = lv->rc_vec[p] - cg_a * lv->Apc_vec[p];
                    float zc       = lv->inv_dchi[p] * rc;
                    lv->rc_vec[p]  = rc;
                    lv->zc_vec[p]  = zc;
                    rz_new += (double) rc * (double) zc;
                }
            }
            if (rz_new < 1e-20)
            {
                break;
            }
            if (lv->cg_rel_tol2 > 0.0f && rz_new <= (double) lv->cg_rel_tol2 * rz_init)
            {
                break;
            }
            if (cg + 1 < n_cg && lv->stop_fn != NULL && lv->stop_fn(lv->stop_user))
            {
                lv->last_preempted = 1;
                break;
            }
            float beta = (float) (rz_new / rz_old);
            for (int p = 0; p < n_pup; p++)
            {
                lv->p_vec[p] = lv->z_vec[p] + beta * lv->p_vec[p];
                if (do_amp)
                {
                    lv->pc_vec[p] = lv->zc_vec[p] + beta * lv->pc_vec[p];
                }
            }
            rz_old = rz_new;
        }

        double step_n2 = 0.0;
        double sc_n2   = 0.0;
        for (int p = 0; p < n_pup; p++)
        {
            float dp = lv->d_vec[p];
            if (!isfinite(dp)) dp = 0.0f;
            lv->d_vec[p] = dp;
            step_n2 += (double) dp * (double) dp;
            if (do_amp)
            {
                float dc = lv->dc_vec[p];
                if (!isfinite(dc)) dc = 0.0f;
                lv->dc_vec[p] = dc;
                sc_n2 += (double) dc * (double) dc;
            }
        }
        float  step_rms = (float) sqrt(step_n2 / (double) (n_pup > 0 ? n_pup : 1));
        float  damp     = (step_rms > 1.5f) ? (1.5f / step_rms) : 1.0f;
        double mean_ph  = 0.0;
        for (int p = 0; p < n_pup; p++)
        {
            float sd = damp * lv->d_vec[p];
            if (sd > 2.2f) sd = 2.2f;
            if (sd < -2.2f) sd = -2.2f;
            float v = lv->phi[p] + sd;
            if (v > 12.0f) v = 12.0f;
            if (v < -12.0f) v = -12.0f;
            lv->phi[p] = v;
            mean_ph += (double) v;
        }
        float mp = (float) (mean_ph / (double) (n_pup > 0 ? n_pup : 1));
        for (int p = 0; p < n_pup; p++)
        {
            lv->phi[p] -= mp;
        }
        pywfs_level_unwrap_compact(lv, lv->phi);
        for (int p = n_pup; p < n_pad; p++)
        {
            lv->phi[p] = 0.0f;
        }
        lv->last_gn_done  = it + 1;
        lv->last_step_rms = step_rms;
        if (do_amp)
        {
            float  sc_rms = (float) sqrt(sc_n2 / (double) (n_pup > 0 ? n_pup : 1));
            float  damp_c = (sc_rms > 0.4f) ? (0.4f / sc_rms) : 1.0f;
            double e1     = 0.0;
            for (int p = 0; p < n_pup; p++)
            {
                float c = lv->chi[p] + damp_c * lv->dc_vec[p];
                if (c > 1.2f) c = 1.2f;
                if (c < -1.2f) c = -1.2f;
                lv->chi[p] = c;
                e1 += (double) lv->pup_amp2[p] * exp(2.0 * (double) c);
            }
            float dchi = (e1 > 1e-12) ? (-0.5f * (float) log(e1 / lv->pup_amp2_sum)) : 0.0f;
            for (int p = 0; p < n_pup; p++)
            {
                float c = lv->chi[p] + dchi;
                if (c > 1.2f) c = 1.2f;
                if (c < -1.2f) c = -1.2f;
                lv->chi[p] = c;
            }
            for (int p = n_pup; p < n_pad; p++)
            {
                lv->chi[p] = 0.0f;
            }
        }
        if (lv->last_preempted)
        {
            break;
        }
        if (it + 1 < n_gn && !solve_amp && step_rms <= 1.5f)
        {
            if (lv->early_chi2_thr <= 0.0f && lv->early_step_tol > 0.0f &&
                step_rms <= lv->early_step_tol)
            {
                break;
            }
            if (lv->early_chi2_thr > 0.0f &&
                (lv->early_step_tol <= 0.0f || step_rms <= lv->early_step_tol))
            {
                pywfs_level_build_ep(lv);
                pywfs_level_run_prop(pool, nth, lv, 0, flux, alpha, ron2, floor_ph, NULL, NULL);
                float c2_now = pywfs_level_compute_chi2(lv, ron2, floor_ph);
                if (isfinite(c2_now) && c2_now <= lv->early_chi2_thr)
                {
                    chi2_cached     = c2_now;
                    have_chi2_final = 1;
                    break;
                }
                early_fwd_done = 1;
            }
        }
    }

    if (chi2_out != NULL)
    {
        if (have_chi2_final)
        {
            *chi2_out = chi2_cached;
        }
        else if (!lv->last_preempted)
        {
            pywfs_level_build_ep(lv);
            pywfs_level_run_prop(pool, nth, lv, 0, flux, alpha, ron2, floor_ph, NULL, NULL);
            if (use_alpha && fit_alpha_inner && lv->has_i_inc)
            {
                pywfs_level_update_alpha(lv, flux, ron2, floor_ph, 0.85f, &alpha);
            }
            *chi2_out = pywfs_level_compute_chi2(lv, ron2, floor_ph);
        }
    }
    if (alpha_io != NULL)
    {
        *alpha_io = alpha;
    }
}
