// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    eofpf_regime_tlm.c
 * @brief   4D regime chunk descriptor, incremental chunk-Gram accumulation with online
 *          K x K transfer-loss / metric adaptation / Gram merge / BW-ladder scoring,
 *          and _regtbl / _reghist / _xfer buffer formatting for cacaopc-mkEOFPF
 *          (compiled with -fno-finite-math-only).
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

void eofpf_compute_chunk_descriptor(const float            *hist_fm,
                                    uint32_t                NBmode,
                                    uint32_t                eff_modes,
                                    uint32_t                n_valid,
                                    uint32_t                n_added,
                                    const EOFPF_PHYS_PRIOR *phys,
                                    const float            *ext_reg_arr,
                                    uint32_t                ext_reg_len,
                                    double                  act_shift_fac,
                                    double                  desc_out[EOFPF_REG_DIM])
{
    memset(desc_out, 0, sizeof(double) * EOFPF_REG_DIM);
    if (ext_reg_arr != NULL && ext_reg_len > 0u)
    {
        uint32_t n = (ext_reg_len > EOFPF_REG_DIM) ? EOFPF_REG_DIM : ext_reg_len;
        for (uint32_t i = 0; i < n; i++)
        {
            double v    = (double) ext_reg_arr[i];
            desc_out[i] = isfinite(v) ? v : 0.0;
        }
        return;
    }

    uint32_t start = (n_valid > n_added) ? (n_valid - n_added) : 0u;
    uint32_t n     = (n_valid > start) ? (n_valid - start) : 0u;
    if (n < 2u || eff_modes == 0u)
    {
        return;
    }

    uint32_t m_b0  = (eff_modes < 32u) ? eff_modes : 32u;
    double   e_lo  = 0.0;
    double   e_mid = 0.0;
    double   e_hi  = 0.0;
    double   c0    = 0.0;
    double   c1    = 0.0;
    uint32_t m1    = eff_modes / 3u;
    uint32_t m2    = (2u * eff_modes) / 3u;
    if (m1 < 1u)
    {
        m1 = 1u;
    }
    if (m2 <= m1)
    {
        m2 = eff_modes;
    }
    for (uint32_t t = start; t < n_valid; t++)
    {
        const float *row = &hist_fm[(size_t) t * NBmode];
        for (uint32_t m = 0; m < eff_modes; m++)
        {
            double v2 = (double) row[m] * (double) row[m];
            if (m < m1)
            {
                e_lo += v2;
            }
            else if (m < m2)
            {
                e_mid += v2;
            }
            else
            {
                e_hi += v2;
            }
        }
        if (t > start)
        {
            const float *prv = &hist_fm[(size_t) (t - 1u) * NBmode];
            for (uint32_t m = 0; m < m_b0; m++)
            {
                c0 += (double) row[m] * (double) row[m];
                c1 += (double) row[m] * (double) prv[m];
            }
        }
    }
    double l_lo  = log(sqrt(e_lo / (double) (n * m1)) + 1.0e-6);
    double l_mid = (m2 > m1) ? log(sqrt(e_mid / (double) (n * (m2 - m1))) + 1.0e-6) : l_lo;

    if (phys != NULL && (phys->has_layers || phys->has_wind_summary))
    {
        if (act_shift_fac > 0.0)
        {
            /* Dimensionless actuator-crossing shift: v * tau_lat / d_act [actuators] + 0.1*ln(RMS_mid)
             * (0.10 factor keeps wind shift primary and prevents gust/petal spikes from collapsing memory) */
            desc_out[0] = phys->vbar_x * act_shift_fac;
            desc_out[1] = phys->vbar_y * act_shift_fac;
            desc_out[2] = phys->v_std * act_shift_fac;
            desc_out[3] = 0.10 * l_mid;
        }
        else
        {
            desc_out[0] = phys->vbar_x;
            desc_out[1] = phys->vbar_y;
            desc_out[2] = phys->v_std;
            /* Use mid-order band log-RMS (immune to low-order TT/vib/LWE petaling, low chunk
             * variance) scaled by 1.5x so seeing/SNR shifts refine wind [m/s] without false splits. */
            desc_out[3] = 1.5 * l_mid;
        }
        return;
    }

    double ac1  = (c0 > 1.0e-24) ? (c1 / c0) : 0.0;
    double l_hi = (eff_modes > m2) ? log(sqrt(e_hi / (double) (n * (eff_modes - m2))) + 1.0e-6)
                                   : l_mid;
    desc_out[0] = 10.0 * ac1;
    desc_out[1] = l_lo;
    desc_out[2] = l_mid;
    desc_out[3] = l_hi;
}

void eofpf_ingest_chunk_gram(const EOFPF_SOLVER_CFG *cfg,
                             EOFPF_WORKSPACE        *ws,
                             EOFPF_GRAM_STATE       *gstate,
                             RV_BW_LADDER           *bw_lad,
                             const float            *hist_x,
                             uint32_t                n_valid,
                             uint32_t                n_added,
                             const double            desc_now[EOFPF_REG_DIM],
                             uint8_t                 cur_desc_mode,
                             uint64_t                total_in_frames,
                             int                     wind_switched_now,
                             float                  *xfer_out_arr,
                             int                    *xfer_updated_out,
                             EOFPF_REG_TRACKER      *trk)
{
    if (xfer_updated_out != NULL)
    {
        *xfer_updated_out = 0;
    }
    if (!cfg->use_gram || n_added == 0u)
    {
        return;
    }

    uint32_t P         = cfg->P;
    uint32_t B         = cfg->B;
    uint32_t NBmode    = cfg->NBmode;
    uint32_t eff_modes = cfg->eff_modes;
    int      use_fx    = cfg->use_fx;
    uint32_t fx_t0     = cfg->fx_t0;
    uint32_t lat_i     = cfg->lat_i;
    double   lat_a     = cfg->lat_a;

    uint32_t new_start = n_valid - n_added;
    uint32_t c_t0      = use_fx ? (fx_t0 + P - 1u) : (P - 1u);
    uint32_t c_t1      = use_fx ? n_valid : ((n_valid > lat_i + 1u) ? (n_valid - lat_i - 1u) : 0u);
    uint32_t inc_t0    = new_start;
    if (!use_fx)
    {
        inc_t0 = (new_start > lat_i + 1u) ? (new_start - lat_i - 1u) : 0u;
    }
    if (inc_t0 < c_t0)
    {
        inc_t0 = c_t0;
    }
    uint32_t n_chunk = (c_t1 > inc_t0) ? (c_t1 - inc_t0) : 0u;
    if (n_chunk < 4u)
    {
        return;
    }

    uint32_t anc =
        eofpf_gram_select_anchor_mode(gstate, desc_now, cfg->regime_rlim, cur_desc_mode);
    double dec = (cfg->gram_halflife > 1.0)
                     ? pow(0.5, (double) n_chunk / cfg->gram_halflife)
                     : 1.0;
    if (gstate->k_used > 1u && dec < 0.999999)
    {
        eofpf_gram_discount_all(gstate, dec);
    }

    double       anc_dec     = (gstate->k_used > 1u) ? 1.0 : dec;
    double       ch_y2       = 0.0;
    double       ch_zoh2     = 0.0;
    double       ch_sub_y2   = 0.0;
    double       ch_sub_zoh2 = 0.0;
    uint32_t     nblocks     = (eff_modes + B - 1u) / B;
    const float *hist_fm     = ws->hist_fm;
    double      *X_blk       = ws->X_blk;
    double      *Y_blk       = ws->Y_blk;
    double      *G_blk       = ws->G_blk;
    double      *R_blk       = ws->R_blk;

    for (uint32_t blk = 0; blk < nblocks; blk++)
    {
        uint32_t s0  = blk * B;
        uint32_t b   = (s0 + B <= eff_modes) ? B : (eff_modes - s0);
        uint32_t D   = P * b;
        double   by2 = 0.0;
        double   bz2 = 0.0;
#pragma omp parallel for schedule(static) reduction(+ : by2, bz2)
        for (uint32_t r = 0; r < n_chunk; r++)
        {
            uint32_t     tk   = inc_t0 + r;
            const float *h0   = &hist_x[(size_t) tk * NBmode + s0];
            double      *yrow = &Y_blk[(size_t) r * b];
            if (use_fx)
            {
                const float *hy = &hist_fm[(size_t) tk * NBmode + s0];
                for (uint32_t j = 0; j < b; j++)
                {
                    double yv = (double) hy[j];
                    double dz = yv - (double) h0[j];
                    yrow[j]   = yv;
                    by2      += yv * yv;
                    bz2      += dz * dz;
                }
            }
            else
            {
                const float *hf0 = &hist_fm[(size_t) (tk + lat_i) * NBmode + s0];
                const float *hf1 = &hist_fm[(size_t) (tk + lat_i + 1u) * NBmode + s0];
                for (uint32_t j = 0; j < b; j++)
                {
                    double yv = (1.0 - lat_a) * (double) hf0[j] + lat_a * (double) hf1[j];
                    double dz = yv - (double) h0[j];
                    yrow[j]   = yv;
                    by2      += yv * yv;
                    bz2      += dz * dz;
                }
            }
            double *xrow = &X_blk[(size_t) r * D];
            for (uint32_t k = 0; k < P; k++)
            {
                const float *hk = &hist_x[(size_t) (tk - k) * NBmode + s0];
                double      *xd = &xrow[(size_t) k * b];
                for (uint32_t j = 0; j < b; j++)
                {
                    xd[j] = (double) hk[j];
                }
            }
        }
        if (blk == 0u)
        {
            uint32_t b_sub = (b < 16u) ? b : 16u;
            uint32_t m_off = (b >= 32u) ? 16u : 0u;
            double   sy2 = 0.0, sz2 = 0.0;
            for (uint32_t r = 0; r < n_chunk; r++)
            {
                const double *yr = &Y_blk[(size_t) r * b + m_off];
                const double *xr = &X_blk[(size_t) r * D + m_off];
                for (uint32_t j = 0; j < b_sub; j++)
                {
                    double yv = yr[j];
                    double dz = yv - xr[j];
                    sy2      += yv * yv;
                    sz2      += dz * dz;
                }
            }
            ch_sub_y2   = sy2;
            ch_sub_zoh2 = sz2;
            if (cfg->regime_bw_adapt != 0 && gstate->k_used >= 2u)
            {
                (void) eofpf_gram_score_bw_ladder(gstate, desc_now, cfg->regime_kappa,
                                                  cfg->regime_bw, cfg->reg_raw, X_blk, Y_blk,
                                                  n_chunk, bw_lad);
            }
        }
        ch_y2   += by2;
        ch_zoh2 += bz2;

        cblas_dsyrk(CblasRowMajor, CblasLower, CblasTrans, (int) D, (int) n_chunk, 1.0, X_blk,
                    (int) D, 0.0, G_blk, (int) D);
        for (uint32_t i = 0; i < D; i++)
        {
            for (uint32_t j = 0; j < i; j++)
            {
                G_blk[(size_t) j * D + i] = G_blk[(size_t) i * D + j];
            }
        }
        cblas_dgemm(CblasRowMajor, CblasTrans, CblasNoTrans, (int) D, (int) b, (int) n_chunk, 1.0,
                    X_blk, (int) D, Y_blk, (int) b, 0.0, R_blk, (int) b);
        eofpf_gram_accum_block(gstate, anc, blk, G_blk, R_blk, anc_dec);
    }

    gstate->w_eff[anc]        = anc_dec * gstate->w_eff[anc] + (double) n_chunk;
    gstate->y2_sum[anc]       = anc_dec * gstate->y2_sum[anc] + ch_y2;
    gstate->zoh2_sum[anc]     = anc_dec * gstate->zoh2_sum[anc] + ch_zoh2;
    gstate->sub_y2_sum[anc]   = anc_dec * gstate->sub_y2_sum[anc] + ch_sub_y2;
    gstate->sub_zoh2_sum[anc] = anc_dec * gstate->sub_zoh2_sum[anc] + ch_sub_zoh2;
    gstate->cum_frames[anc]  += n_chunk;
    gstate->n_assigns[anc]++;
    if (gstate->n_assigns[anc] == 1u)
    {
        gstate->first_frame[anc] = total_in_frames;
    }
    trk->total_g_rows += n_chunk;

    int32_t pre_merge_k = (int32_t) gstate->cur_k;
    if (gstate->k_used >= 2u)
    {
        double min_w_xf = 1024.0;
        eofpf_gram_compute_xfer(gstate, cfg->reg_raw, min_w_xf, cfg->regime_merge_tau);
        if (cfg->regime_metric_adapt != 0 && gstate->k_used >= 4u)
        {
            (void) eofpf_gram_update_metric(gstate, 1, 0.30);
        }
        if (cfg->regime_merge != 0)
        {
            if (eofpf_gram_try_merge(gstate, cfg->reg_raw, cfg->regime_merge_thresh,
                                     cfg->regime_merge_tau) > 0)
            {
                eofpf_gram_compute_xfer(gstate, cfg->reg_raw, min_w_xf, cfg->regime_merge_tau);
            }
        }
    }
    else
    {
        gstate->last_xfer.K                = gstate->k_used;
        gstate->last_xfer.best_merge_ratio = 1.0e30;
        gstate->last_xfer.intrinsic_k_5pct = gstate->k_used;
    }

    if (xfer_out_arr != NULL)
    {
        memset(xfer_out_arr, 0, sizeof(float) * (size_t) EOFPF_REG_MAX_K * EOFPF_REG_MAX_K);
        uint32_t kx = (gstate->last_xfer.K <= EOFPF_REG_MAX_K) ? gstate->last_xfer.K
                                                               : EOFPF_REG_MAX_K;
        for (uint32_t i = 0; i < kx; i++)
        {
            for (uint32_t j = 0; j < kx; j++)
            {
                xfer_out_arr[(size_t) i * EOFPF_REG_MAX_K + j] =
                    (float) gstate->last_xfer.xfer_asym[(size_t) i * kx + j];
            }
        }
        if (xfer_updated_out != NULL)
        {
            *xfer_updated_out = 1;
        }
    }

    trk->regime_k       = gstate->k_used;
    trk->regime_cur_k   = (int32_t) gstate->cur_k;
    trk->regime_merges  = gstate->n_merges;
    trk->regime_eff_bw  = (float) (cfg->regime_bw *
                                   (cfg->regime_bw_adapt ? bw_lad->eff_bw_mult : 1.0));
    trk->regime_best_mr = (gstate->last_xfer.best_merge_ratio < 1.0e12)
                              ? (float) gstate->last_xfer.best_merge_ratio
                              : -1.0f;
    trk->regime_k5      = gstate->last_xfer.intrinsic_k_5pct;
    if (wind_switched_now || trk->prev_reg_k != pre_merge_k)
    {
        trk->frames_in_reg = n_chunk;
    }
    else
    {
        trk->frames_in_reg += n_chunk;
    }
    trk->prev_reg_k = trk->regime_cur_k;
}

int32_t eofpf_update_regime_tables(const EOFPF_SOLVER_CFG *cfg,
                                   const EOFPF_GRAM_STATE *gstate,
                                   const RV_BW_LADDER     *bw_lad,
                                   const double            desc_now[EOFPF_REG_DIM],
                                   uint8_t                 cur_desc_mode,
                                   uint32_t                n_valid,
                                   uint64_t                total_in_frames,
                                   uint32_t                eof_active,
                                   float                   var_red_pct,
                                   float                   var_red_oos,
                                   float                   overfit_ratio,
                                   uint64_t                wl_switches,
                                   float                  *regtbl_arr,
                                   float                  *reghist_arr,
                                   uint32_t               *reghist_cnt_io)
{
    double wk_now[EOFPF_REG_MAX_K];
    double sh_now[EOFPF_REG_MAX_K];
    double w_emp_now = (double) n_valid;
    double w_tot_now = (double) n_valid;
    double bw_active = cfg->regime_bw * (cfg->regime_bw_adapt ? bw_lad->eff_bw_mult : 1.0);
    if (cfg->use_gram)
    {
        eofpf_gram_compute_weights(gstate, desc_now, cfg->regime_kappa, bw_active, wk_now, sh_now,
                                   &w_emp_now, &w_tot_now);
    }
    else
    {
        memset(wk_now, 0, sizeof(wk_now));
        memset(sh_now, 0, sizeof(sh_now));
    }

    float desc_mode = (float) cur_desc_mode;
    float w_pri_now = cfg->phys_active ? (float) cfg->n_prior : 0.0f;

    if (regtbl_arr != NULL)
    {
        memset(regtbl_arr, 0, sizeof(float) * (size_t) EOFPF_REGTBL_COLS * EOFPF_REG_MAX_K);
        if (cfg->use_gram)
        {
            for (uint32_t k = 0; k < gstate->k_used && k < EOFPF_REG_MAX_K; k++)
            {
                float *row = &regtbl_arr[(size_t) k * EOFPF_REGTBL_COLS];
                double we  = gstate->w_eff[k];
                row[0]     = 1.0f;
                row[1]     = (float) gstate->desc[k][0];
                row[2]     = (float) gstate->desc[k][1];
                row[3]     = (float) gstate->desc[k][2];
                row[4]     = (float) gstate->desc[k][3];
                row[5]     = (float) we;
                row[6]     = (float) gstate->cum_frames[k];
                row[7]     = (float) wk_now[k];
                row[8]     = (float) sh_now[k];
                row[9]     = (we > 1.0e-9 && gstate->y2_sum[k] > 0.0)
                                 ? (float) sqrt(gstate->y2_sum[k] / we)
                                 : 0.0f;
                row[10]    = (we > 1.0e-9 && gstate->zoh2_sum[k] > 0.0)
                                 ? (float) sqrt(gstate->zoh2_sum[k] / we)
                                 : 0.0f;
                row[11]    = (float) gstate->n_assigns[k];
                row[12]    = (float) gstate->first_frame[k];
            }
        }
    }

    int32_t cur_hist_row = -1;
    if (reghist_arr != NULL && reghist_cnt_io != NULL)
    {
        uint32_t cnt = *reghist_cnt_io;
        if (cnt >= EOFPF_REGHIST_MAX)
        {
            memmove(reghist_arr, &reghist_arr[EOFPF_REGHIST_COLS],
                    sizeof(float) * (size_t) (EOFPF_REGHIST_MAX - 1u) * EOFPF_REGHIST_COLS);
            cur_hist_row = (int32_t) (EOFPF_REGHIST_MAX - 1u);
        }
        else
        {
            cur_hist_row = (int32_t) cnt;
            cnt++;
            *reghist_cnt_io = cnt;
        }

        float *hrow = &reghist_arr[(size_t) cur_hist_row * EOFPF_REGHIST_COLS];
        memset(hrow, 0, sizeof(float) * EOFPF_REGHIST_COLS);
        hrow[0]  = (float) total_in_frames;
        hrow[1]  = (float) eof_active;
        hrow[2]  = (float) (cfg->use_gram ? gstate->k_used : 0u);
        hrow[3]  = (float) (cfg->use_gram ? (int32_t) gstate->cur_k : -1);
        hrow[4]  = (float) desc_now[0];
        hrow[5]  = (float) desc_now[1];
        hrow[6]  = (float) desc_now[2];
        hrow[7]  = (float) desc_now[3];
        hrow[8]  = desc_mode;
        hrow[9]  = (float) w_emp_now;
        hrow[10] = w_pri_now;
        hrow[11] = (float) w_tot_now;
        hrow[12] = var_red_pct;
        hrow[13] = var_red_oos;
        hrow[14] = overfit_ratio;
        hrow[15] = (float) wl_switches;
        if (cfg->use_gram)
        {
            for (uint32_t k = 0; k < gstate->k_used && k < EOFPF_REG_MAX_K; k++)
            {
                hrow[16u + k] = (float) sh_now[k];
                hrow[32u + k] = (float) gstate->w_eff[k];
            }
        }
    }

    return cur_hist_row;
}
