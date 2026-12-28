// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    eofpf_oos.c
 * @brief   Unified strictly out-of-sample (OOS) evaluation and finiteness/OOS publish guard
 *          for cacaopc-mkEOFPF (compiled with -fno-finite-math-only).
 */

// MILK_CMAKE_MANDATE_LAPACKE
// MILK_CMAKE_REQUEST_BLAS

#ifdef _OPENMP
#    include <omp.h>
#endif
#include <math.h>
#include <stdint.h>
#include <string.h>

#include "milk_blas_lapacke.h"

#include "AOloopControl_PredictiveControl/eofpf_internal.h"

int eofpf_eval_filter_oos(const EOFPF_SOLVER_CFG *cfg,
                          EOFPF_WORKSPACE        *ws,
                          const EOFPF_DM_KERN    *dm_kern,
                          const float            *pf_mat,
                          int                     is_block_eof,
                          uint32_t                t_start,
                          uint32_t                t_end,
                          uint32_t                P_need,
                          int                     compute_rho,
                          float                   prev_rms_pred,
                          EOFPF_OOS_METRICS      *out)
{
    uint32_t n_oos = (t_end > t_start) ? (t_end - t_start) : 0u;
    if (n_oos < 8u || pf_mat == NULL || out == NULL)
    {
        return 0;
    }

    uint32_t     NBmode    = cfg->NBmode;
    uint32_t     eff_modes = cfg->eff_modes;
    uint32_t     P         = cfg->P;
    uint32_t     P_diag    = cfg->P_diag;
    uint32_t     diag_tail = cfg->diag_tail;
    uint32_t     B         = cfg->B;
    uint32_t     stride    = cfg->stride;
    uint32_t     pb_len    = P * B;
    uint32_t     lat_i     = cfg->lat_i;
    double       lat_a     = cfg->lat_a;
    float        lat_fr    = cfg->lat_fr;
    const float *hist_fm   = ws->hist_fm;
    const float *hist_fx   = ws->hist_fx;
    double      *X_blk     = ws->X_blk;
    double      *W_blk     = ws->W_blk;
    double      *Y_blk     = ws->Y_blk;

    if (cfg->use_fx && dm_kern != NULL && ws->u_oos_buf != NULL && ws->y_oos_buf != NULL)
    {
        /* Exact delivered OOS evaluation under Pass-2 dm_kernel:
         *   u_pred[t]  = W * [phi[t], ..., phi[t-P+1]]
         *   y_deliv[t] = (H_eff * u_pred)[t]
         *   err[t]     = phi[t] - y_deliv[t]  vs  ZOH err = phi[t] - (H_eff * phi)[t] */
        uint32_t fx_t0 = cfg->fx_t0;
        uint32_t u_t0  = (t_start >= fx_t0) ? (t_start - fx_t0) : 0u;
        if (u_t0 < P_need - 1u)
        {
            u_t0 = P_need - 1u;
        }
        uint32_t n_u   = (t_end > u_t0) ? (t_end - u_t0) : 0u;
        uint32_t max_u = ws->max_slice_frames + EOFPF_MAX_DM_TAPS + 4u;
        if (n_u > max_u)
        {
            u_t0 += (n_u - max_u);
            n_u   = max_u;
        }
        if (n_u <= fx_t0 + 8u)
        {
            return 0;
        }

        uint32_t nblocks = (eff_modes + B - 1u) / B;
        memset(ws->u_oos_buf, 0, sizeof(float) * (size_t) n_u * NBmode);
        for (uint32_t blk = 0; blk < nblocks; blk++)
        {
            uint32_t s0 = blk * B;
            uint32_t b  = (s0 + B <= eff_modes) ? B : (eff_modes - s0);
            uint32_t D  = P * b;
            for (uint32_t r = 0; r < n_u; r++)
            {
                uint32_t tk   = u_t0 + r;
                double  *xrow = &X_blk[(size_t) r * D];
                for (uint32_t k = 0; k < P; k++)
                {
                    const float *hk = &hist_fm[(size_t) (tk - k) * NBmode + s0];
                    double      *xd = &xrow[(size_t) k * b];
                    for (uint32_t i = 0; i < b; i++)
                    {
                        xd[i] = (double) hk[i];
                    }
                }
            }
            for (uint32_t j = 0; j < b; j++)
            {
                const float *row_pf = &pf_mat[(size_t) (s0 + j) * stride];
                for (uint32_t k = 0; k < P; k++)
                {
                    const float *lag_pf = &row_pf[(size_t) k * B];
                    for (uint32_t i = 0; i < b; i++)
                    {
                        W_blk[(size_t) (k * b + i) * b + j] = (double) lag_pf[i];
                    }
                }
            }
            cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, (int) n_u, (int) b, (int) D, 1.0,
                        X_blk, (int) D, W_blk, (int) b, 0.0, Y_blk, (int) b);
            for (uint32_t r = 0; r < n_u; r++)
            {
                uint32_t tk = u_t0 + r;
                for (uint32_t j = 0; j < b; j++)
                {
                    double up = Y_blk[(size_t) r * b + j];
                    if (diag_tail > 0u)
                    {
                        const float *tail = &pf_mat[(size_t) (s0 + j) * stride + pb_len];
                        for (uint32_t kt = 0; kt < diag_tail; kt++)
                        {
                            up += (double) tail[kt] *
                                  (double) hist_fm[(size_t) (tk - (P + kt)) * NBmode + (s0 + j)];
                        }
                    }
                    ws->u_oos_buf[(size_t) r * NBmode + (s0 + j)] = (float) up;
                }
            }
        }

        eofpf_dm_kern_convolve(dm_kern, ws->u_oos_buf, n_u, NBmode, fx_t0, n_u, lat_fr,
                               ws->y_oos_buf);
        uint32_t ev_n     = n_u - fx_t0;
        double   oos_zoh2 = 0.0;
        double   oos_prd2 = 0.0;
        for (uint32_t r = fx_t0; r < n_u; r++)
        {
            uint32_t     tk  = u_t0 + r;
            const float *phi = &hist_fm[(size_t) tk * NBmode];
            const float *zoh = &hist_fx[(size_t) tk * NBmode];
            const float *del = &ws->y_oos_buf[(size_t) r * NBmode];
            for (uint32_t m = 0; m < eff_modes; m++)
            {
                double dz  = (double) phi[m] - (double) zoh[m];
                double err = (double) phi[m] - (double) del[m];
                oos_zoh2  += dz * dz;
                oos_prd2  += err * err;
            }
        }
        if (!isfinite(oos_prd2))
        {
            return 0;
        }
        double inv_ev      = 1.0 / (double) ev_n;
        double vz          = oos_zoh2 * inv_ev;
        double vp          = oos_prd2 * inv_ev;
        out->rms_zoh       = (float) sqrt(vz);
        out->rms_pred      = (float) sqrt(vp);
        out->var_red_pct   = (vz > 1.0e-24) ? (float) ((1.0 - vp / vz) * 100.0) : 0.0f;
        out->overfit_ratio = (prev_rms_pred > 1.0e-12f) ? (out->rms_pred / prev_rms_pred) : 1.0f;
        out->valid         = 1;
        return (oos_zoh2 > 1.0e-24) ? 2 : 1;
    }

    double   oos_zoh2   = 0.0;
    double   oos_prd2   = 0.0;
    uint32_t d_ceil     = (uint32_t) ceil((double) lat_fr - 1.0e-4);
    if (d_ceil < 1u)
    {
        d_ceil = 1u;
    }
    double b0_rho_num = 0.0;
    double b0_rho_den = 0.0;

    if (is_block_eof)
    {
        uint32_t nblocks = (eff_modes + B - 1u) / B;
        for (uint32_t blk = 0; blk < nblocks; blk++)
        {
            uint32_t s0 = blk * B;
            uint32_t b  = (s0 + B <= eff_modes) ? B : (eff_modes - s0);
            uint32_t D  = P * b;

#pragma omp parallel for schedule(static)
            for (uint32_t r = 0; r < n_oos; r++)
            {
                uint32_t tk   = t_start + r;
                double  *xrow = &X_blk[(size_t) r * D];
                for (uint32_t k = 0; k < P; k++)
                {
                    const float *hk = &hist_fm[(size_t) (tk - k) * NBmode + s0];
                    double      *xd = &xrow[(size_t) k * b];
                    for (uint32_t i = 0; i < b; i++)
                    {
                        xd[i] = (double) hk[i];
                    }
                }
            }
            for (uint32_t j = 0; j < b; j++)
            {
                const float *row_pf = &pf_mat[(size_t) (s0 + j) * stride];
                for (uint32_t k = 0; k < P; k++)
                {
                    const float *lag_pf = &row_pf[(size_t) k * B];
                    for (uint32_t i = 0; i < b; i++)
                    {
                        W_blk[(size_t) (k * b + i) * b + j] = (double) lag_pf[i];
                    }
                }
            }
            cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, (int) n_oos, (int) b, (int) D,
                        1.0, X_blk, (int) D, W_blk, (int) b, 0.0, Y_blk, (int) b);

            double blk_zoh = 0.0;
            double blk_prd = 0.0;
#pragma omp parallel for schedule(static) reduction(+ : blk_zoh, blk_prd)
            for (uint32_t r = 0; r < n_oos; r++)
            {
                uint32_t     tk  = t_start + r;
                const float *h0  = &hist_fm[(size_t) tk * NBmode + s0];
                const float *hf0 = &hist_fm[(size_t) (tk + lat_i) * NBmode + s0];
                const float *hf1 = &hist_fm[(size_t) (tk + lat_i + 1u) * NBmode + s0];
                double      *pr  = &Y_blk[(size_t) r * b];
                for (uint32_t j = 0; j < b; j++)
                {
                    double pred = pr[j];
                    if (diag_tail > 0u)
                    {
                        const float *tail = &pf_mat[(size_t) (s0 + j) * stride + pb_len];
                        for (uint32_t kt = 0; kt < diag_tail; kt++)
                        {
                            pred += (double) tail[kt] *
                                    (double) hist_fm[(size_t) (tk - (P + kt)) * NBmode + (s0 + j)];
                        }
                    }
                    double yv  = (1.0 - lat_a) * (double) hf0[j] + lat_a * (double) hf1[j];
                    double dz  = yv - (double) h0[j];
                    double err = yv - pred;
                    pr[j]      = err;
                    blk_zoh   += dz * dz;
                    blk_prd   += err * err;
                }
            }
            oos_zoh2 += blk_zoh;
            oos_prd2 += blk_prd;

            if (compute_rho && blk == 0u && n_oos > d_ceil + 4u)
            {
                for (uint32_t j = 0; j < b; j++)
                {
                    double mu = 0.0;
                    for (uint32_t r = 0; r < n_oos; r++)
                    {
                        mu += Y_blk[(size_t) r * b + j];
                    }
                    mu /= (double) n_oos;
                    double v0 = 0.0;
                    double vd = 0.0;
                    for (uint32_t r = 0; r < n_oos; r++)
                    {
                        double er = Y_blk[(size_t) r * b + j] - mu;
                        v0       += er * er;
                        if (r >= d_ceil)
                        {
                            double ep = Y_blk[(size_t) (r - d_ceil) * b + j] - mu;
                            vd       += er * ep;
                        }
                    }
                    b0_rho_num += vd;
                    b0_rho_den += v0;
                }
            }
        }
    }
    else
    {
        uint32_t b0_lim = (B < eff_modes) ? B : eff_modes;
#pragma omp parallel for schedule(static) reduction(+ : oos_zoh2, oos_prd2, b0_rho_num, b0_rho_den)
        for (uint32_t m = 0; m < eff_modes; m++)
        {
            uint32_t     local_m = m % B;
            const float *row_pf  = &pf_mat[(size_t) m * stride];
            double       w_loc[EOFPF_MAX_ORDER];
            for (uint32_t k = 0; k < P; k++)
            {
                w_loc[k] = (double) row_pf[(size_t) k * B + local_m];
            }
            for (uint32_t k = P; k < P_diag; k++)
            {
                w_loc[k] = (double) row_pf[pb_len + (k - P)];
            }

            double   mu      = 0.0;
            double   e_prev[32];
            uint32_t ring_sz = (compute_rho && d_ceil < 32u) ? 32u : 0u;
            double   v0      = 0.0;
            double   vd      = 0.0;
            for (uint32_t r = 0; r < n_oos; r++)
            {
                uint32_t tk = t_start + r;
                double   y0 = (double) hist_fm[(size_t) (tk + lat_i) * NBmode + m];
                double   y1 = (double) hist_fm[(size_t) (tk + lat_i + 1u) * NBmode + m];
                double   yv = (1.0 - lat_a) * y0 + lat_a * y1;
                double   h0 = (double) hist_fm[(size_t) tk * NBmode + m];
                double pred = 0.0;
                for (uint32_t k = 0; k < P_diag; k++)
                {
                    pred += w_loc[k] * (double) hist_fm[(size_t) (tk - k) * NBmode + m];
                }
                double dz  = yv - h0;
                double err = yv - pred;
                oos_zoh2  += dz * dz;
                oos_prd2  += err * err;
                if (m < b0_lim && ring_sz > 0u)
                {
                    mu             += err;
                    v0             += err * err;
                    e_prev[r & 31u] = err;
                    if (r >= d_ceil)
                    {
                        vd += err * e_prev[(r - d_ceil) & 31u];
                    }
                }
            }
            if (m < b0_lim && ring_sz > 0u && n_oos > d_ceil + 4u)
            {
                double mean_e = mu / (double) n_oos;
                double c0     = v0 - (double) n_oos * mean_e * mean_e;
                double cd     = vd - (double) (n_oos - d_ceil) * mean_e * mean_e;
                if (c0 > 0.0)
                {
                    b0_rho_num += cd;
                    b0_rho_den += c0;
                }
            }
        }
    }

    if (!isfinite(oos_prd2))
    {
        return 0;
    }
    double inv_noos    = 1.0 / (double) n_oos;
    double v_zoh_oos   = oos_zoh2 * inv_noos;
    double v_prd_oos   = oos_prd2 * inv_noos;
    out->rms_zoh       = (float) sqrt(v_zoh_oos);
    out->rms_pred      = (float) sqrt(v_prd_oos);
    out->var_red_pct   = (v_zoh_oos > 1.0e-24) ? (float) ((1.0 - v_prd_oos / v_zoh_oos) * 100.0)
                                               : 0.0f;
    out->overfit_ratio = (prev_rms_pred > 1.0e-12f) ? (out->rms_pred / prev_rms_pred) : 1.0f;
    if (compute_rho)
    {
        out->rho_d_b0 = (b0_rho_den > 1.0e-24) ? (float) (b0_rho_num / b0_rho_den) : 0.0f;
    }
    out->valid = 1;
    return (oos_zoh2 > 1.0e-24) ? 2 : 1;
}

int eofpf_eval_live_oos(const EOFPF_SOLVER_CFG *cfg,
                        EOFPF_WORKSPACE        *ws,
                        const EOFPF_DM_KERN    *dm_kern,
                        const float            *cur_pf,
                        uint32_t                eof_active,
                        uint32_t                n_valid,
                        uint32_t                n_added,
                        float                   prev_rms_pred,
                        EOFPF_OOS_METRICS      *out)
{
    memset(out, 0, sizeof(*out));
    out->P_need = cfg->P;

    if (n_added <= 1u || n_valid <= cfg->P_diag + cfg->lat_i + cfg->fx_t0 + 1u)
    {
        return 0;
    }

    uint32_t new_start = n_valid - n_added;
    uint32_t P_need    = (eof_active == 1u || cfg->diag_tail > 0u) ? cfg->P_diag : cfg->P;
    uint32_t t_start   = 0u;
    uint32_t t_end     = 0u;
    if (cfg->use_fx)
    {
        t_start = (new_start > cfg->fx_t0) ? new_start : cfg->fx_t0;
        if (t_start < P_need - 1u + cfg->fx_t0)
        {
            t_start = P_need - 1u + cfg->fx_t0;
        }
        t_end = n_valid;
    }
    else
    {
        t_start = (new_start > cfg->lat_i) ? (new_start - cfg->lat_i) : 0u;
        if (t_start < P_need - 1u)
        {
            t_start = P_need - 1u;
        }
        t_end = n_valid - cfg->lat_i - 1u;
    }

    out->t_start = t_start;
    out->t_end   = t_end;
    out->P_need  = P_need;

    int rc = eofpf_eval_filter_oos(cfg, ws, dm_kern, cur_pf, (eof_active == 2u), t_start, t_end,
                                   P_need, 1, prev_rms_pred, out);
    return (rc > 0) ? 1 : 0;
}

int eofpf_check_publish_guard(const EOFPF_SOLVER_CFG  *cfg,
                              EOFPF_WORKSPACE         *ws,
                              const EOFPF_DM_KERN     *dm_kern,
                              const EOFPF_OOS_METRICS *live_oos,
                              uint64_t                 n_updates,
                              int                      wind_switched_now,
                              float                   *alpha_io,
                              uint64_t                *oos_rejects_io)
{
    size_t n_elem       = (size_t) cfg->NBmode * cfg->stride;
    int    skip_publish = 0;
    int    cand_finite  = 1;

    for (size_t idx = 0; idx < n_elem; idx++)
    {
        if (!isfinite(ws->w_stage[idx]))
        {
            cand_finite = 0;
            break;
        }
    }
    if (cand_finite && cfg->mr_on)
    {
        for (size_t idx = 0; idx < n_elem; idx++)
        {
            if (!isfinite(ws->w_vel_stage[idx]))
            {
                cand_finite = 0;
                break;
            }
        }
    }
    if (!cand_finite)
    {
        skip_publish = 1;
        (*oos_rejects_io)++;
    }

    /* Smooth cross-fade from diag AR(P_diag) bootstrap into cross-mode EOF
     * (immediate full publish on first update or validated wind switch). */
    float alpha = (n_updates == 0u || wind_switched_now) ? 1.0f : cfg->loopgain;
    if (alpha <= 0.0f || alpha > 1.0f)
    {
        alpha = 0.5f;
    }

    if (!skip_publish && cfg->oos_guard && n_updates > 0u && live_oos != NULL && live_oos->valid)
    {
        EOFPF_OOS_METRICS cand;
        memset(&cand, 0, sizeof(cand));
        int rc = eofpf_eval_filter_oos(cfg, ws, dm_kern, ws->w_stage, 1, live_oos->t_start,
                                       live_oos->t_end, live_oos->P_need, 0, 0.0f, &cand);
        if (rc == 2)
        {
            double vr_cand = (double) cand.var_red_pct;
            double vr_cur  = (double) live_oos->var_red_pct;
            if ((vr_cand < -15.0 && vr_cand < vr_cur - 5.0) ||
                (wind_switched_now && vr_cur > 15.0 && vr_cand < vr_cur - 20.0))
            {
                skip_publish = 1;
                (*oos_rejects_io)++;
            }
            else if (wind_switched_now && vr_cur > 5.0 && vr_cand < vr_cur - 5.0)
            {
                float damp = (vr_cand < 0.0) ? 0.20f : cfg->loopgain;
                if (damp <= 0.0f || damp > 0.50f)
                {
                    damp = 0.50f;
                }
                alpha = damp;
            }
        }
    }

    *alpha_io = alpha;
    return skip_publish;
}
