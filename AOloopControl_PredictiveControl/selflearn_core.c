// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    selflearn_core.c
 * @brief   Public lifecycle and inspection API for the online GRIC + 2-level
 *          hierarchical factorized RLS selflearn engine.
 */

#include <stdlib.h>
#include <string.h>

#include "selflearn_internal.h"

static uint32_t resolve_key_dim(uint32_t key_mode, uint32_t ext_dim)
{
    switch (key_mode)
    {
        case SL_KEY_TT2_E2:
            return 4;
        case SL_KEY_E1_LOGE:
            return 1;
        case SL_KEY_WFS_LO4:
            return 4;
        case SL_KEY_TT2_DM2_E2:
            return 6;
        case SL_KEY_REGIME_E2_VEL:
            return 3;
        case SL_KEY_EXTERNAL:
            return (ext_dim >= 1 && ext_dim <= SL_MAX_KEY_DIM) ? ext_dim : 4;
        default:
            return 4;
    }
}

SL_ENGINE *sl_engine_create(const SL_CONFIG *cfg_in)
{
    if (cfg_in == NULL || cfg_in->n_modes == 0)
    {
        return NULL;
    }

    SL_ENGINE *eng = (SL_ENGINE *) calloc(1, sizeof(SL_ENGINE));
    if (eng == NULL)
    {
        return NULL;
    }

    eng->cfg = *cfg_in;
    if (eng->cfg.k_max < 1u)
    {
        eng->cfg.k_max = 1u;
    }
    if (eng->cfg.k_max > SL_MAX_CLUSTERS)
    {
        eng->cfg.k_max = SL_MAX_CLUSTERS;
    }
    if (eng->cfg.q_shared > SL_MAX_QSHARED)
    {
        eng->cfg.q_shared = SL_MAX_QSHARED;
    }
    if (eng->cfg.rlim < 0.05)
    {
        eng->cfg.rlim = 0.05;
    }
    if (eng->cfg.gate_mult < 0.5)
    {
        eng->cfg.gate_mult = 1.0;
    }
    if (eng->cfg.blend_bw < 0.1)
    {
        eng->cfg.blend_bw = 1.0;
    }
    if (eng->cfg.latency_fr < 1.0)
    {
        eng->cfg.latency_fr = 1.0;
    }
    if (eng->cfg.latency_fr > (double) (SL_RING_SIZE - 4))
    {
        eng->cfg.latency_fr = (double) (SL_RING_SIZE - 4);
    }
    if (eng->cfg.dc_leak <= 0.5 || eng->cfg.dc_leak >= 1.0)
    {
        eng->cfg.dc_leak = 0.985;
    }
    if (eng->cfg.aux_leak < 0.0 || eng->cfg.aux_leak >= 0.98)
    {
        eng->cfg.aux_leak = 0.75;
    }
    if (eng->cfg.max_wfs_gain < 0.0)
    {
        eng->cfg.max_wfs_gain = 0.5;
    }
    if (eng->cfg.max_ar_norm2 <= 0.0)
    {
        eng->cfg.max_ar_norm2 = 2.0;
    }
    if (eng->cfg.lam0 < 1.0e-3)
    {
        eng->cfg.lam0 = 20.0;
    }
    if (eng->cfg.lam1 < 1.0e-3)
    {
        eng->cfg.lam1 = 200.0;
    }
    if (eng->cfg.gamma0 < 0.9 || eng->cfg.gamma0 > 1.0)
    {
        eng->cfg.gamma0 = 0.998;
    }
    if (eng->cfg.gamma1 < 0.9 || eng->cfg.gamma1 > 1.0)
    {
        eng->cfg.gamma1 = 0.995;
    }
    if (eng->cfg.gate_eta < 0.9 || eng->cfg.gate_eta >= 1.0)
    {
        eng->cfg.gate_eta = 0.995;
    }
    if (eng->cfg.outlier_sig < 3.0)
    {
        eng->cfg.outlier_sig = 12.0;
    }
    if (eng->cfg.merge_thresh <= 0.0)
    {
        eng->cfg.merge_thresh = 1.25;
    }
    if (eng->cfg.merge_tau < 1.0)
    {
        eng->cfg.merge_tau = 2.5;
    }

    eng->M       = eng->cfg.n_modes;
    eng->q_sh    = (eng->cfg.q_shared <= eng->M) ? eng->cfg.q_shared : eng->M;
    eng->n_nl    = (eng->cfg.nl_mode >= 1u) ? SL_NL_WFS_TAPS : 0u;
    eng->n_wsh   = (eng->cfg.nl_mode >= 2u) ? eng->q_sh : 0u;
    eng->p_feat  = SL_AR_DIFF_TAPS + 1u + eng->n_nl + eng->q_sh + eng->n_wsh;
    eng->key_dim = resolve_key_dim(eng->cfg.key_mode, eng->cfg.ext_key_dim);

    uint32_t M    = eng->M;
    uint32_t p    = eng->p_feat;
    uint32_t Kmax = eng->cfg.k_max;
    size_t   mp   = (size_t) M * p;
    size_t   mpp  = (size_t) M * p * p;

    eng->w_mean       = (double *) calloc(M, sizeof(double));
    eng->w_m2         = (double *) calloc(M, sizeof(double));
    eng->w_sd         = (double *) calloc(M, sizeof(double));
    eng->dol_mean     = (double *) calloc(M, sizeof(double));
    eng->dol_m2       = (double *) calloc(M, sizeof(double));
    eng->dol_sd       = (double *) calloc(M, sizeof(double));
    eng->dm_mean      = (double *) calloc(M, sizeof(double));
    eng->dm_m2        = (double *) calloc(M, sizeof(double));
    eng->dm_sd        = (double *) calloc(M, sizeof(double));
    eng->ol_prev      = (float *) calloc(M, sizeof(float));
    eng->dol_hist     = (float *) calloc((size_t) SL_AR_DIFF_TAPS * M, sizeof(float));
    eng->G0           = (double *) calloc(mpp, sizeof(double));
    eng->b0           = (double *) calloc(mp, sizeof(double));
    eng->w0           = (double *) calloc(mp, sizeof(double));
    eng->G1           = (double *) calloc((size_t) Kmax * mpp, sizeof(double));
    eng->b1           = (double *) calloc((size_t) Kmax * mp, sizeof(double));
    eng->w1           = (double *) calloc((size_t) Kmax * mp, sizeof(double));
    eng->ring_phi     = (float *) calloc((size_t) SL_RING_SIZE * mp, sizeof(float));
    eng->ring_y0_fit  = (float *) calloc((size_t) SL_RING_SIZE * M, sizeof(float));
    eng->ring_y0_act  = (float *) calloc((size_t) SL_RING_SIZE * M, sizeof(float));
    eng->ring_y0_raw  = (float *) calloc((size_t) SL_RING_SIZE * M, sizeof(float));
    eng->ring_dy1_raw = (float *) calloc((size_t) SL_RING_SIZE * M, sizeof(float));
    eng->ring_dy1_bw  = (float *) calloc((size_t) SL_RING_SIZE * RV_NB_BW * M, sizeof(float));
    eng->ring_z       = (float *) calloc((size_t) SL_RING_SIZE * SL_MAX_KEY_DIM, sizeof(float));
    eng->ring_base    = (float *) calloc((size_t) SL_RING_SIZE * M, sizeof(float));
    eng->ring_ol      = (float *) calloc((size_t) SL_RING_SIZE * M, sizeof(float));
    eng->ring_wfs     = (float *) calloc((size_t) SL_RING_SIZE * M, sizeof(float));
    eng->ring_tweak   = (float *) calloc((size_t) SL_RING_SIZE * M, sizeof(float));
    eng->cur_phi      = (float *) calloc(mp, sizeof(float));
    eng->cur_dol      = (float *) calloc(M, sizeof(float));
    eng->cur_y0_fit   = (float *) calloc(M, sizeof(float));
    eng->cur_y0_act   = (float *) calloc(M, sizeof(float));
    eng->cur_y0_raw   = (float *) calloc(M, sizeof(float));
    eng->cur_dy1_raw  = (float *) calloc(M, sizeof(float));
    eng->cur_dy1_bw   = (float *) calloc((size_t) RV_NB_BW * M, sizeof(float));
    eng->cur_base     = (float *) calloc(M, sizeof(float));
    eng->blend_w      = (double *) calloc(mp, sizeof(double));

    if (!eng->w_mean || !eng->w_m2 || !eng->w_sd || !eng->dol_mean || !eng->dol_m2 ||
        !eng->dol_sd || !eng->dm_mean || !eng->dm_m2 || !eng->dm_sd || !eng->ol_prev ||
        !eng->dol_hist || !eng->G0 || !eng->b0 || !eng->w0 || !eng->G1 || !eng->b1 || !eng->w1 ||
        !eng->ring_phi || !eng->ring_y0_fit || !eng->ring_y0_act || !eng->ring_y0_raw ||
        !eng->ring_dy1_raw || !eng->ring_dy1_bw || !eng->ring_z || !eng->ring_base ||
        !eng->ring_ol || !eng->ring_wfs || !eng->ring_tweak || !eng->cur_phi || !eng->cur_dol ||
        !eng->cur_y0_fit || !eng->cur_y0_act || !eng->cur_y0_raw || !eng->cur_dy1_raw ||
        !eng->cur_dy1_bw || !eng->cur_base || !eng->blend_w)
    {
        sl_engine_destroy(eng);
        return NULL;
    }

    sl_engine_reset(eng);
    return eng;
}

void sl_engine_destroy(SL_ENGINE *eng)
{
    if (eng == NULL)
    {
        return;
    }
#ifdef HAVE_LIBGRIC
    if (eng->gric_ctx != NULL)
    {
        gric_cluster_destroy(eng->gric_ctx);
        eng->gric_ctx = NULL;
    }
#endif
    free(eng->w_mean);
    free(eng->w_m2);
    free(eng->w_sd);
    free(eng->dol_mean);
    free(eng->dol_m2);
    free(eng->dol_sd);
    free(eng->dm_mean);
    free(eng->dm_m2);
    free(eng->dm_sd);
    free(eng->ol_prev);
    free(eng->dol_hist);
    free(eng->G0);
    free(eng->b0);
    free(eng->w0);
    free(eng->G1);
    free(eng->b1);
    free(eng->w1);
    free(eng->ring_phi);
    free(eng->ring_y0_fit);
    free(eng->ring_y0_act);
    free(eng->ring_y0_raw);
    free(eng->ring_dy1_raw);
    free(eng->ring_dy1_bw);
    free(eng->ring_z);
    free(eng->ring_base);
    free(eng->ring_ol);
    free(eng->ring_wfs);
    free(eng->ring_tweak);
    free(eng->cur_phi);
    free(eng->cur_dol);
    free(eng->cur_y0_fit);
    free(eng->cur_y0_act);
    free(eng->cur_y0_raw);
    free(eng->cur_dy1_raw);
    free(eng->cur_dy1_bw);
    free(eng->cur_base);
    free(eng->blend_w);
    free(eng);
}

void sl_engine_reset(SL_ENGINE *eng)
{
    if (eng == NULL)
    {
        return;
    }
    uint32_t M    = eng->M;
    uint32_t p    = eng->p_feat;
    uint32_t Kmax = eng->cfg.k_max;
    size_t   mp   = (size_t) M * p;
    size_t   mpp  = (size_t) M * p * p;

    eng->stat_n = 0;
    for (uint32_t m = 0; m < M; m++)
    {
        eng->w_mean[m]   = 0.0;
        eng->w_m2[m]     = 0.0;
        eng->w_sd[m]     = 1.0e-3;
        eng->dol_mean[m] = 0.0;
        eng->dol_m2[m]   = 0.0;
        eng->dol_sd[m]   = 1.0e-3;
        eng->dm_mean[m]  = 0.0;
        eng->dm_m2[m]    = 0.0;
        eng->dm_sd[m]    = 1.0e-2;
    }
    for (uint32_t i = 0; i < SL_MAX_KEY_DIM; i++)
    {
        eng->key_mean[i] = 0.0;
        eng->key_m2[i]   = 0.0;
        eng->key_sd[i]   = 1.0;
    }

    memset(eng->e_lo_ring, 0, sizeof(eng->e_lo_ring));
    memset(eng->e_hi_ring, 0, sizeof(eng->e_hi_ring));
    memset(eng->e_tot_ring, 0, sizeof(eng->e_tot_ring));
    memset(eng->e_vel_ring, 0, sizeof(eng->e_vel_ring));
    eng->e_pos     = 0;
    eng->vel_pos   = 0;
    eng->e_lo_sum  = 0.0;
    eng->e_hi_sum  = 0.0;
    eng->e_tot_sum = 0.0;
    eng->e_vel_sum = 0.0;

    memset(eng->ol_prev, 0, sizeof(float) * M);
    memset(eng->dol_hist, 0, sizeof(float) * (size_t) SL_AR_DIFF_TAPS * M);
    eng->dol_head  = 0;
    eng->dol_count = 0;

    eng->k_used = 0;
    memset(eng->anchors, 0, sizeof(eng->anchors));
    sl_create_gric(eng);

    memset(eng->G0, 0, sizeof(double) * mpp);
    memset(eng->b0, 0, sizeof(double) * mp);
    memset(eng->w0, 0, sizeof(double) * mp);
    eng->n0_eff = 0.0;

    memset(eng->G1, 0, sizeof(double) * (size_t) Kmax * mpp);
    memset(eng->b1, 0, sizeof(double) * (size_t) Kmax * mp);
    memset(eng->w1, 0, sizeof(double) * (size_t) Kmax * mp);
    for (uint32_t k = 0; k < Kmax; k++)
    {
        eng->n1_eff[k]    = 0.0;
        eng->cl_e0_ema[k] = 0.0;
    }
    memset(eng->split_grad, 0, sizeof(eng->split_grad));
    for (uint32_t j = 0; j < SL_MAX_KEY_DIM; j++)
    {
        double ks             = eng->cfg.key_scale[j];
        eng->key_scale_cur[j] = (sl_isfinite_d(ks) && ks > 0.0) ? ks : 1.0;
    }
    rv_bw_ladder_init(&eng->bw_lad, eng->cfg.gate_eta);
    memset(&eng->last_xfer, 0, sizeof(eng->last_xfer));
    eng->last_xfer.best_merge_i     = -1;
    eng->last_xfer.best_merge_j     = -1;
    eng->last_xfer.best_merge_ratio = 1.0e30;
    eng->last_xfer_upd              = 0;

    eng->c0_ey       = 0.0;
    eng->c0_yy       = 0.0;
    eng->c1_ey       = 0.0;
    eng->c1_yy       = 0.0;
    eng->oos_e_base2 = 0.0;
    eng->oos_e_l0_2  = 0.0;
    eng->oos_e_l1_2  = 0.0;

    eng->ring_head   = 0;
    eng->ring_count  = 0;
    eng->pending_cid = -1;
    memset(eng->ring_valid, 0, sizeof(eng->ring_valid));
    memset(eng->ring_cid, 0, sizeof(eng->ring_cid));

    uint32_t g_act = eng->diag.gric_active;
    memset(&eng->diag, 0, sizeof(eng->diag));
    eng->diag.gric_active      = g_act;
    eng->diag.last_cid         = -1;
    eng->diag.eff_bw           = (float) (eng->cfg.rlim * eng->cfg.blend_bw);
    eng->diag.best_merge_ratio = 1.0e30f;
}

int sl_engine_save_gric(const SL_ENGINE *eng, const char *out_dir)
{
    if (eng == NULL || out_dir == NULL || out_dir[0] == '\0')
    {
        return -1;
    }
#ifdef HAVE_LIBGRIC
    if (eng->gric_ctx != NULL)
    {
        return (gric_cluster_save_results(eng->gric_ctx, out_dir) == GRIC_SUCCESS) ? 0 : -1;
    }
#endif
    return -1;
}

int sl_engine_get_xfer(const SL_ENGINE *eng, RV_XFER_RESULT *out)
{
    if (eng == NULL || out == NULL)
    {
        return -1;
    }
    *out = eng->last_xfer;
    return 0;
}

uint32_t sl_engine_get_cluster_summary(const SL_ENGINE *eng,
                                       float           *out_counts,
                                       uint32_t         max_k)
{
    if (eng == NULL)
    {
        return 0u;
    }
    uint32_t n = (eng->k_used < max_k) ? eng->k_used : max_k;
    if (out_counts != NULL)
    {
        for (uint32_t k = 0; k < n; k++)
        {
            out_counts[k] = (float) eng->n1_eff[k];
        }
    }
    return eng->k_used;
}
