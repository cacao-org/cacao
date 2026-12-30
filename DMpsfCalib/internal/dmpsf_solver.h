// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    dmpsf_solver.h
 * @brief   Staged L-BFGS joint oversampled-MFT solver, multi-session refinement & Cramér-Rao errors
 *
 * Internal API header for Stages 3-5 of DMpsfCalib, backed by:
 *   - dmpsf_solver_obj.c   : parameter packing, scaling, OpenMP + VarPro objective & gradients
 *   - dmpsf_solver_lbfgs.c : L-BFGS optimizer & 16-color Gauss-Newton Fisher Cramér-Rao errors
 *   - dmpsf_solver.c       : top-level Phase-1 staged calibration driver
 */

#ifndef DMPSF_SOLVER_H
#define DMPSF_SOLVER_H

#include <stdint.h>

#include "dmpsf_types.h"
#include "dmpsf_physics.h"
#include "dmpsf_mft.h"
#include "dmpsf_io.h"
#include "dmpsf_bootstrap.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    double   lambda_um;
    double   bw_frac;
    double   refl_factor;
    double   dm_sign;
    uint32_t os_per_act;
    uint32_t n_wf;
    int32_t  if_model;
    int32_t  refine_mode;    /* 0 = cumulative multi-session, 1 = Fisher-prior warm-start */
    double   prior_weight;   /* Prior weight for refine_mode == 1 */
    int32_t  fit_nonlin;     /* 1 = optimize k_nl */
    int32_t  fit_per_act;    /* 1 = optimize 2D per-actuator gain map */
    int32_t  nthreads;       /* <=0 -> auto */
    int32_t  max_iter_3a;    /* default 50 */
    int32_t  max_iter_3b;    /* default 60 */
    int32_t  max_iter_4;     /* default 80 */
    int32_t  verbose;
} dmpsf_solve_cfg_t;

typedef struct
{
    int     has_prior;
    double  M_prev[4];
    double  M_err_prev[4];
    double *gain_prev;     /* [nact] */
    double *gain_err_prev; /* [nact] */
    double  weight;
} dmpsf_prior_t;

/* ================================================================
 * 1.  Flat Parameter Packing & Scaling for L-BFGS
 * ============================================================= */

typedef struct
{
    int fit_geom;      /* s0 (2), M (4), rc (2), extra session ds0 (2*(nsess-1)) */
    int fit_if;        /* model-dependent IF params */
    int fit_knl;       /* k_nl (1) */
    int fit_global_g;  /* 1 = single scalar gain multiplier; 0 = per-actuator or fixed */
    int fit_per_act;   /* 1 = nact individual actuator gains */
    int fit_pup;       /* np*np pupil amplitude */
    int fit_opd0;      /* np*np static NCPA */

    /* Offsets in packed vector z */
    int off_s0;
    int off_M;
    int off_rc;
    int off_ds0;
    int off_if;
    int n_if_vars;
    int off_knl;
    int off_gain;
    int n_gain_vars;
    int off_pup;
    int off_opd0;
    int nvars;

    /* Curvature-balanced dynamic block scales (equalizes O(1) Hessian across scalar & dense blocks) */
    double sc_gain;
    double sc_pup;
    double sc_opd0;
} dmpsf_pack_layout_t;

/* Parameter scaling constants so L-BFGS sees well-conditioned O(1) coordinates */
#define DMPSF_SC_S0     0.5
#define DMPSF_SC_M      2.0
#define DMPSF_SC_RC     0.3
#define DMPSF_SC_LOGSIG 0.15
#define DMPSF_SC_THETA  0.25
#define DMPSF_SC_BETA   0.25
#define DMPSF_SC_K2     0.05
#define DMPSF_SC_K4     0.005
#define DMPSF_SC_NPC    0.2
#define DMPSF_SC_KNL    0.1
#define DMPSF_SC_GAIN   0.25
#define DMPSF_SC_PUP    0.25
#define DMPSF_SC_OPD0   0.08

/* ================================================================
 * 2.  Multi-Session Context & Precomputed Frame Weights
 * ============================================================= */

typedef struct
{
    dmpsf_tlm_t         *sessions;
    uint32_t             nsess;
    uint32_t             tot_frames;
    uint32_t            *frame_sess;     /* [tot_frames] session index */
    uint32_t            *frame_local;    /* [tot_frames] local frame index in session */
    float              **pix_weights;    /* [tot_frames] each [camx*camy] */
    double              *flux_est;       /* [tot_frames] VarPro flux per frame */
    double              *bg_est;         /* [tot_frames] VarPro constant pedestal per frame */
    double               ds0_x[DMPSF_MAX_SESS];
    double               ds0_y[DMPSF_MAX_SESS];
    double               data_norm;      /* sum w * I_meas^2 (for dimensionless loss) */
    double               pup_norm_ref;   /* target sum(pup_amp^2) to fix A vs flux scale */
    double               gamma_ref;      /* median/reference gain for edge Tikhonov prior */
    double              *act_illum;      /* [nact] per-actuator pupil illumination energy */
    double               act_illum_max;
    double              *act_gain_base;  /* [nact] frozen pattern when fit_global_g == 1 */
    double              *pup_gauge_w;    /* [np*np] snapshotted A^2 weight for exact opd0 gauge */

    /* Multi-thread scratch workspaces */
    int                  nthreads;
    dmpsf_mft_ws_t      *ws_thr;
    dmpsf_grad_t        *grad_thr;
    double             **pred_thr;       /* [nthreads] each [camx*camy] */

    dmpsf_model_t       *m;
    dmpsf_stencil_t     *st;
    const dmpsf_prior_t *prior;

    /* Regularization hyperparameters (dimensionless relative to data_norm) */
    double               reg_pup_smooth;
    double               reg_opd_smooth;
    double               reg_gauge;
    double               reg_gain_base;
    double               reg_np_smooth;
} dmpsf_opt_ctx_t;

/* Objective & parameter packing (dmpsf_solver_obj.c) */
void dmpsf_layout_init(
    dmpsf_pack_layout_t *L,
    const dmpsf_model_t *m,
    uint32_t             nsess,
    double               n_pup_eff,
    double               n_act_eff,
    int                  fit_geom,
    int                  fit_if,
    int                  fit_knl,
    int                  fit_global_g,
    int                  fit_per_act,
    int                  fit_pup,
    int                  fit_opd0);

void dmpsf_pack_from_model(
    const dmpsf_pack_layout_t *L,
    const dmpsf_opt_ctx_t     *ctx,
    double                    *z);

void dmpsf_unpack_to_model(
    const dmpsf_pack_layout_t *L,
    dmpsf_opt_ctx_t           *ctx,
    const double              *z);

double dmpsf_eval_objective(
    const dmpsf_pack_layout_t *L,
    dmpsf_opt_ctx_t           *ctx,
    const double              *z,
    double                    *gz,
    double                    *out_data_loss);

/* Optimizer & Fisher error bars (dmpsf_solver_lbfgs.c) */
double dmpsf_run_lbfgs(
    const dmpsf_pack_layout_t *L,
    dmpsf_opt_ctx_t           *ctx,
    int                        max_iter,
    double                     tol_rel,
    const char                *label,
    int                        verbose);

void dmpsf_compute_fisher_errors(
    dmpsf_opt_ctx_t   *ctx,
    dmpsf_cal_stats_t *stats);

/* Top-level Phase-1 calibration driver (dmpsf_solver.c) */
void dmpsf_update_act_illum(dmpsf_opt_ctx_t *ctx);

int dmpsf_solve_phase1(
    dmpsf_tlm_t             *sessions,
    uint32_t                 nsess,
    const dmpsf_solve_cfg_t *cfg,
    const char              *incaldir, /* NULL or "" for cold start */
    dmpsf_model_t           *m_out,
    dmpsf_cal_stats_t       *stats_out,
    dmpsf_cal_stats_t       *prev_stats_out,
    int                     *had_prev_out);

#ifdef __cplusplus
}
#endif

#endif /* DMPSF_SOLVER_H */
