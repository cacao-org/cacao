// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    selflearn_internal.h
 * @brief   Private engine state and cross-unit declarations shared across
 *          selflearn_core.c, selflearn_features.c, selflearn_cluster.c, and
 *          selflearn_rls.c (not installed as a public header).
 */

#ifndef CACAO_AOLOOPCONTROL_PC_SELFLEARN_INTERNAL_H
#define CACAO_AOLOOPCONTROL_PC_SELFLEARN_INTERNAL_H

#include <stdint.h>
#include <string.h>

#include "AOloopControl_PredictiveControl/selflearn_core.h"

struct SL_ENGINE
{
    SL_CONFIG cfg;
    uint32_t  M;
    uint32_t  key_dim;
    uint32_t  p_feat;    /* SL_AR_DIFF_TAPS + 1 + n_nl + q_sh + n_wsh */
    uint32_t  q_sh;
    uint32_t  n_nl;      /* 0 (nl_mode=0) or SL_NL_WFS_TAPS (nl_mode>=1) */
    uint32_t  n_wsh;     /* 0 (nl_mode<2) or q_sh (nl_mode>=2) */
    double    last_l_lo; /* Latest rolling log low-order WFS energy from extract_key */

    /* Online causal standardization stats */
    uint64_t stat_n;
    double  *w_mean;
    double  *w_m2;
    double  *w_sd;
    double  *dol_mean;
    double  *dol_m2;
    double  *dol_sd;
    double  *dm_mean;
    double  *dm_m2;
    double  *dm_sd;
    double   key_mean[SL_MAX_KEY_DIM];
    double   key_m2[SL_MAX_KEY_DIM];
    double   key_sd[SL_MAX_KEY_DIM];

    /* Rolling energy / velocity buffers for key extraction */
    double   e_lo_ring[SL_ENERGY_WIN];
    double   e_hi_ring[SL_ENERGY_WIN];
    double   e_tot_ring[SL_ENERGY_WIN];
    double   e_vel_ring[SL_VEL_WIN];
    uint32_t e_pos;
    uint32_t vel_pos;
    double   e_lo_sum;
    double   e_hi_sum;
    double   e_tot_sum;
    double   e_vel_sum;

    /* Lagged PSOL & dOL history buffers for zero-DC AR(4) increment features */
    float   *ol_prev;
    float   *dol_hist; /* [SL_AR_DIFF_TAPS * M] circular history */
    uint32_t dol_head;
    uint32_t dol_count;

    /* GRIC streaming cluster engine + cached anchors */
#ifdef HAVE_LIBGRIC
    gric_cluster_t *gric_ctx;
#endif
    uint32_t k_used;
    double   anchors[SL_MAX_CLUSTERS * SL_MAX_KEY_DIM];

    /* Level-0 global exponentially-weighted normal equations (G0 + lam0 I) w0 = b0 */
    double *G0;
    double *b0;
    double *w0;
    double  n0_eff;

    /* Level-1 per-cluster exponentially-weighted normal equations (G1 + lam1 I) w1 = b1 */
    double *G1;
    double *b1;
    double *w1;
    double  n1_eff[SL_MAX_CLUSTERS];
    double  cl_e0_ema[SL_MAX_CLUSTERS];
    double  split_grad[SL_MAX_CLUSTERS * SL_MAX_KEY_DIM];
    double  key_scale_cur[SL_MAX_KEY_DIM];

    /* C-native K x K Gram transfer-loss, merge & 4-bandwidth causal OOS ladder */
    RV_BW_LADDER   bw_lad;
    RV_XFER_RESULT last_xfer;
    uint64_t       last_xfer_upd;

    /* Causal OOS Stein gates & running OOS MSE accumulators */
    double c0_ey;
    double c0_yy;
    double c1_ey;
    double c1_yy;
    double oos_e_base2;
    double oos_e_l0_2;
    double oos_e_l1_2;

    /* Strictly causal delayed-target ring buffer */
    uint32_t ring_head;
    uint64_t ring_count;
    int32_t  pending_cid;
    float   *ring_phi;
    float   *ring_y0_fit;
    float   *ring_y0_act;
    float   *ring_y0_raw;
    float   *ring_dy1_raw;
    float   *ring_dy1_bw; /* [SL_RING_SIZE * RV_NB_BW * M] */
    float   *ring_z;      /* [SL_RING_SIZE * SL_MAX_KEY_DIM] */
    float   *ring_base;
    float   *ring_ol;
    float   *ring_wfs;
    float   *ring_tweak;
    int32_t  ring_cid[SL_RING_SIZE];
    uint8_t  ring_valid[SL_RING_SIZE];

    /* Scratch buffers */
    float  *cur_phi;
    float  *cur_dol;
    float  *cur_y0_fit;
    float  *cur_y0_act;
    float  *cur_y0_raw;
    float  *cur_dy1_raw;
    float  *cur_dy1_bw; /* [RV_NB_BW * M] */
    float  *cur_base;
    double *blend_w;

    SL_DIAG diag;
};

/* Bit-level finiteness checks remain valid even when compiled under -Ofast. */
static inline int sl_isfinite_d(double x)
{
    uint64_t u;
    memcpy(&u, &x, sizeof(u));
    return ((u >> 52) & 0x7FFULL) != 0x7FFULL;
}

static inline int sl_isfinite_f(float x)
{
    uint32_t u;
    memcpy(&u, &x, sizeof(u));
    return ((u >> 23) & 0xFFu) != 0xFFu;
}

/* selflearn_features.c */
void sl_update_running_stats(SL_ENGINE   *eng,
                             const float *wfs,
                             const float *dm,
                             const float *dol);
void sl_extract_key(SL_ENGINE   *eng,
                    const float *wfs,
                    const float *dm,
                    const float *dol,
                    const float *ext_key,
                    double      *z_out);
void sl_build_regressor(SL_ENGINE *eng, const float *wfs, uint32_t dh);

/* selflearn_cluster.c */
void    sl_create_gric(SL_ENGINE *eng);
int32_t sl_assign_cluster(SL_ENGINE *eng, const double *z, int learn_on, double *dist_out);
void    sl_periodic_validity_step(SL_ENGINE *eng);

#endif /* CACAO_AOLOOPCONTROL_PC_SELFLEARN_INTERNAL_H */
