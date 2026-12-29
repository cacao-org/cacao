// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    dmpsf_solver.h
 * @brief   Staged L-BFGS joint oversampled-MFT solver, multi-session refinement & Cramér-Rao errors
 *
 * Implements Stages 3-5 of DMpsfCalib:
 *   - Exact Poisson/read-noise inverse-variance weighting (equalizes core, speckles, and defocused disk).
 *   - Variable-projection (VarPro) exact closed-form per-frame flux elimination (immune to flux drift).
 *   - Multi-session cumulative fusion (shared DM physics, per-session centroid drift ds0[s]) and
 *     Fisher-weighted Bayesian warm-start (.refine_mode == 1).
 *   - OpenMP-parallel frame forward/adjoint accumulation with per-thread MFT workspaces.
 *   - Staged L-BFGS schedule:
 *       3A: Coarse global gain + pupil + NCPA + geometry + IF
 *       3B: Fine global polish (+ optional electrostrictive k_nl and biharmonic/non-param IF)
 *       4 : Full joint refinement unlocking 2D per-actuator gains g_ij
 *   - 16-color deterministic tangent-adjoint Gauss-Newton Fisher diagonal for Cramér-Rao error bars
 *     (act_gain_err, M_err, s0_err) and dead/weak/anomalous actuator classification.
 */

#ifndef DMPSF_SOLVER_H
#define DMPSF_SOLVER_H

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef _OPENMP
#    include <omp.h>
#endif

#include "dmpsf_types.h"
#include "dmpsf_physics.h"
#include "dmpsf_mft.h"
#include "dmpsf_io.h"
#include "dmpsf_bootstrap.h"

#ifndef M_PI
#    define M_PI 3.14159265358979323846
#endif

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
    int    has_prior;
    double M_prev[4];
    double M_err_prev[4];
    double *gain_prev;     /* [nact] */
    double *gain_err_prev; /* [nact] */
    double weight;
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

static inline void dmpsf_layout_init(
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
    int                  fit_opd0)
{
    memset(L, 0, sizeof(*L));
    L->fit_geom     = fit_geom;
    L->fit_if       = fit_if;
    L->fit_knl      = fit_knl;
    L->fit_global_g = fit_global_g;
    L->fit_per_act  = fit_per_act;
    L->fit_pup      = fit_pup;
    L->fit_opd0     = fit_opd0;

    const double s_pup = sqrt(fmax(n_pup_eff, 1.0));
    const double s_act = sqrt(fmax(n_act_eff, 1.0));
    L->sc_gain         = fit_per_act ? (DMPSF_SC_GAIN * s_act) : DMPSF_SC_GAIN;
    L->sc_pup          = DMPSF_SC_PUP * s_pup;
    L->sc_opd0         = DMPSF_SC_OPD0 * s_pup;

    int off = 0;
    if (fit_geom)
    {
        L->off_s0  = off; off += 2;
        L->off_M   = off; off += 4;
        L->off_rc  = off; off += 2;
        L->off_ds0 = off; off += (nsess > 1u) ? (int) (2u * (nsess - 1u)) : 0;
    }
    if (fit_if)
    {
        L->off_if = off;
        if (m->ifp.model == DMPSF_IF_ANISO_GAUSS)
        {
            L->n_if_vars = 3; /* log(sig_x), log(sig_y), theta */
        }
        else if (m->ifp.model == DMPSF_IF_SUPER_GAUSS)
        {
            L->n_if_vars = 4; /* log(sig_x), log(sig_y), theta, beta */
        }
        else if (m->ifp.model == DMPSF_IF_BIHARMONIC)
        {
            L->n_if_vars = 3; /* k2, k4, log(sig_g) */
        }
        else
        {
            L->n_if_vars = DMPSF_NP_NWEIGHTS;
        }
        off += L->n_if_vars;
    }
    if (fit_knl)
    {
        L->off_knl = off; off += 1;
    }
    if (fit_global_g)
    {
        L->off_gain    = off;
        L->n_gain_vars = 1;
        off += 1;
    }
    else if (fit_per_act)
    {
        L->off_gain    = off;
        L->n_gain_vars = (int) m->nact;
        off += (int) m->nact;
    }
    if (fit_pup)
    {
        L->off_pup = off;
        off += (int) (m->np * m->np);
    }
    if (fit_opd0)
    {
        L->off_opd0 = off;
        off += (int) (m->np * m->np);
    }
    L->nvars = off;
}

/* ================================================================
 * 2.  Multi-Session Context & Precomputed Frame Weights
 * ============================================================= */

typedef struct
{
    dmpsf_tlm_t     *sessions;
    uint32_t         nsess;
    uint32_t         tot_frames;
    uint32_t        *frame_sess;     /* [tot_frames] session index */
    uint32_t        *frame_local;    /* [tot_frames] local frame index in session */
    float          **pix_weights;    /* [tot_frames] each [camx*camy] */
    double          *flux_est;       /* [tot_frames] VarPro flux per frame */
    double          *bg_est;         /* [tot_frames] VarPro constant pedestal per frame */
    double           ds0_x[DMPSF_MAX_SESS];
    double           ds0_y[DMPSF_MAX_SESS];
    double           data_norm;      /* sum w * I_meas^2 (for dimensionless loss) */
    double           pup_norm_ref;   /* target sum(pup_amp^2) to fix A vs flux scale */
    double           gamma_ref;      /* median/reference gain for edge Tikhonov prior */
    double          *act_illum;      /* [nact] per-actuator pupil illumination energy */
    double           act_illum_max;
    double          *act_gain_base;  /* [nact] frozen pattern when fit_global_g == 1 */
    double          *pup_gauge_w;    /* [np*np] snapshotted A^2 weight for exact opd0 gauge */

    /* Multi-thread scratch workspaces */
    int              nthreads;
    dmpsf_mft_ws_t  *ws_thr;
    dmpsf_grad_t    *grad_thr;
    double         **pred_thr;       /* [nthreads] each [camx*camy] */

    dmpsf_model_t   *m;
    dmpsf_stencil_t *st;
    const dmpsf_prior_t *prior;

    /* Regularization hyperparameters (dimensionless relative to data_norm) */
    double           reg_pup_smooth;
    double           reg_opd_smooth;
    double           reg_gauge;
    double           reg_gain_base;
    double           reg_np_smooth;
} dmpsf_opt_ctx_t;

static inline void dmpsf_pack_from_model(
    const dmpsf_pack_layout_t *L,
    const dmpsf_opt_ctx_t     *ctx,
    double                    *z)
{
    const dmpsf_model_t *m = ctx->m;
    if (L->fit_geom)
    {
        z[L->off_s0 + 0] = m->s0_x / DMPSF_SC_S0;
        z[L->off_s0 + 1] = m->s0_y / DMPSF_SC_S0;
        for (int i = 0; i < 4; i++)
        {
            z[L->off_M + i] = m->M[i] / DMPSF_SC_M;
        }
        z[L->off_rc + 0] = m->rc_x / DMPSF_SC_RC;
        z[L->off_rc + 1] = m->rc_y / DMPSF_SC_RC;
        for (uint32_t s = 1; s < ctx->nsess; s++)
        {
            z[L->off_ds0 + 2 * (int) (s - 1u) + 0] = ctx->ds0_x[s] / DMPSF_SC_S0;
            z[L->off_ds0 + 2 * (int) (s - 1u) + 1] = ctx->ds0_y[s] / DMPSF_SC_S0;
        }
    }
    if (L->fit_if)
    {
        if (m->ifp.model == DMPSF_IF_ANISO_GAUSS)
        {
            z[L->off_if + 0] = log(fmax(m->ifp.sig_x, 0.15)) / DMPSF_SC_LOGSIG;
            z[L->off_if + 1] = log(fmax(m->ifp.sig_y, 0.15)) / DMPSF_SC_LOGSIG;
            z[L->off_if + 2] = m->ifp.theta / DMPSF_SC_THETA;
        }
        else if (m->ifp.model == DMPSF_IF_SUPER_GAUSS)
        {
            z[L->off_if + 0] = log(fmax(m->ifp.sig_x, 0.15)) / DMPSF_SC_LOGSIG;
            z[L->off_if + 1] = log(fmax(m->ifp.sig_y, 0.15)) / DMPSF_SC_LOGSIG;
            z[L->off_if + 2] = m->ifp.theta / DMPSF_SC_THETA;
            z[L->off_if + 3] = m->ifp.beta / DMPSF_SC_BETA;
        }
        else if (m->ifp.model == DMPSF_IF_BIHARMONIC)
        {
            z[L->off_if + 0] = m->ifp.k2 / DMPSF_SC_K2;
            z[L->off_if + 1] = m->ifp.k4 / DMPSF_SC_K4;
            z[L->off_if + 2] = log(fmax(m->ifp.sig_g, 0.06)) / DMPSF_SC_LOGSIG;
        }
        else
        {
            for (int i = 0; i < DMPSF_NP_NWEIGHTS; i++)
            {
                z[L->off_if + i] = m->ifp.np_c[i] / DMPSF_SC_NPC;
            }
        }
    }
    if (L->fit_knl)
    {
        z[L->off_knl] = m->k_nl / DMPSF_SC_KNL;
    }
    if (L->fit_global_g)
    {
        z[L->off_gain] = 1.0 / L->sc_gain; /* multiplier relative to act_gain_base */
    }
    else if (L->fit_per_act)
    {
        for (uint32_t i = 0; i < m->nact; i++)
        {
            z[L->off_gain + (int) i] = m->act_gain[i] / L->sc_gain;
        }
    }
    if (L->fit_pup)
    {
        const size_t npix = (size_t) m->np * (size_t) m->np;
        for (size_t i = 0; i < npix; i++)
        {
            z[L->off_pup + (int) i] = m->pup_amp[i] / L->sc_pup;
        }
    }
    if (L->fit_opd0)
    {
        const size_t npix = (size_t) m->np * (size_t) m->np;
        for (size_t i = 0; i < npix; i++)
        {
            z[L->off_opd0 + (int) i] = m->opd0[i] / L->sc_opd0;
        }
    }
}

static inline void dmpsf_unpack_to_model(
    const dmpsf_pack_layout_t *L,
    dmpsf_opt_ctx_t           *ctx,
    const double              *z)
{
    dmpsf_model_t *m = ctx->m;
    if (L->fit_geom)
    {
        m->s0_x = z[L->off_s0 + 0] * DMPSF_SC_S0;
        m->s0_y = z[L->off_s0 + 1] * DMPSF_SC_S0;
        for (int i = 0; i < 4; i++)
        {
            m->M[i] = z[L->off_M + i] * DMPSF_SC_M;
        }
        m->rc_x = z[L->off_rc + 0] * DMPSF_SC_RC;
        m->rc_y = z[L->off_rc + 1] * DMPSF_SC_RC;
        ctx->ds0_x[0] = 0.0;
        ctx->ds0_y[0] = 0.0;
        for (uint32_t s = 1; s < ctx->nsess; s++)
        {
            ctx->ds0_x[s] = z[L->off_ds0 + 2 * (int) (s - 1u) + 0] * DMPSF_SC_S0;
            ctx->ds0_y[s] = z[L->off_ds0 + 2 * (int) (s - 1u) + 1] * DMPSF_SC_S0;
        }
    }
    if (L->fit_if)
    {
        if (m->ifp.model == DMPSF_IF_ANISO_GAUSS)
        {
            double lsx = z[L->off_if + 0] * DMPSF_SC_LOGSIG;
            double lsy = z[L->off_if + 1] * DMPSF_SC_LOGSIG;
            if (lsx < -1.8) lsx = -1.8;
            if (lsx > 0.8)  lsx = 0.8;
            if (lsy < -1.8) lsy = -1.8;
            if (lsy > 0.8)  lsy = 0.8;
            m->ifp.sig_x = exp(lsx);
            m->ifp.sig_y = exp(lsy);
            m->ifp.theta = z[L->off_if + 2] * DMPSF_SC_THETA;
        }
        else if (m->ifp.model == DMPSF_IF_SUPER_GAUSS)
        {
            double lsx = z[L->off_if + 0] * DMPSF_SC_LOGSIG;
            double lsy = z[L->off_if + 1] * DMPSF_SC_LOGSIG;
            if (lsx < -1.8) lsx = -1.8;
            if (lsx > 0.8)  lsx = 0.8;
            if (lsy < -1.8) lsy = -1.8;
            if (lsy > 0.8)  lsy = 0.8;
            m->ifp.sig_x = exp(lsx);
            m->ifp.sig_y = exp(lsy);
            m->ifp.theta = z[L->off_if + 2] * DMPSF_SC_THETA;
            double b     = z[L->off_if + 3] * DMPSF_SC_BETA;
            if (b < 1.05) b = 1.05;
            if (b > 4.0)  b = 4.0;
            m->ifp.beta = b;
        }
        else if (m->ifp.model == DMPSF_IF_BIHARMONIC)
        {
            double k2 = z[L->off_if + 0] * DMPSF_SC_K2;
            double k4 = z[L->off_if + 1] * DMPSF_SC_K4;
            double lg = z[L->off_if + 2] * DMPSF_SC_LOGSIG;
            if (k2 < 0.0)  k2 = 0.0;
            if (k4 < 0.0)  k4 = 0.0;
            if (lg < -2.6) lg = -2.6;
            if (lg > 0.6)  lg = 0.6;
            m->ifp.k2    = k2;
            m->ifp.k4    = k4;
            m->ifp.sig_g = exp(lg);
        }
        else
        {
            for (int i = 0; i < DMPSF_NP_NWEIGHTS; i++)
            {
                m->ifp.np_c[i] = z[L->off_if + i] * DMPSF_SC_NPC;
            }
            dmpsf_if_update_np_sum(&m->ifp);
        }
    }
    if (L->fit_knl)
    {
        m->k_nl = z[L->off_knl] * DMPSF_SC_KNL;
    }
    if (L->fit_global_g)
    {
        const double mult = z[L->off_gain] * L->sc_gain;
        for (uint32_t i = 0; i < m->nact; i++)
        {
            m->act_gain[i] = mult * ctx->act_gain_base[i];
        }
    }
    else if (L->fit_per_act)
    {
        for (uint32_t i = 0; i < m->nact; i++)
        {
            m->act_gain[i] = z[L->off_gain + (int) i] * L->sc_gain;
        }
    }
    if (L->fit_pup)
    {
        const size_t npix = (size_t) m->np * (size_t) m->np;
        for (size_t i = 0; i < npix; i++)
        {
            m->pup_amp[i] = z[L->off_pup + (int) i] * L->sc_pup;
        }
    }
    if (L->fit_opd0)
    {
        const size_t npix = (size_t) m->np * (size_t) m->np;
        for (size_t i = 0; i < npix; i++)
        {
            m->opd0[i] = z[L->off_opd0 + (int) i] * L->sc_opd0;
        }
    }
}

/* ================================================================
 * 3.  Objective & Exact Gradient Evaluation (OpenMP + VarPro)
 * ============================================================= */

static inline double dmpsf_eval_objective(
    const dmpsf_pack_layout_t *L,
    dmpsf_opt_ctx_t           *ctx,
    const double              *z,
    double                    *gz,
    double                    *out_data_loss)
{
    dmpsf_unpack_to_model(L, ctx, z);
    dmpsf_model_t *m = ctx->m;

    /* Rebuild gather stencil if geometry or IF parameters are active */
    if (L->fit_geom || L->fit_if)
    {
        dmpsf_stencil_build(ctx->st, m);
    }

    const uint32_t np     = m->np;
    const size_t   npix_p = (size_t) np * (size_t) np;
    const size_t   npix_c = (size_t) m->camx * (size_t) m->camy;
    const uint32_t nact   = m->nact;
    const int      nth    = ctx->nthreads;

    for (int t = 0; t < nth; t++)
    {
        dmpsf_grad_zero(&ctx->grad_thr[t], np, nact);
    }

    double data_loss = 0.0;
    double dot_h_tot = 0.0;
    double ds0_gx[DMPSF_MAX_SESS];
    double ds0_gy[DMPSF_MAX_SESS];
    memset(ds0_gx, 0, sizeof(ds0_gx));
    memset(ds0_gy, 0, sizeof(ds0_gy));

#ifdef _OPENMP
#pragma omp parallel num_threads(nth) if (nth > 1) reduction(+ : data_loss, dot_h_tot)
#endif
    {
#ifdef _OPENMP
        const int tid = omp_get_thread_num();
#else
        const int tid = 0;
#endif
        dmpsf_mft_ws_t *ws   = &ctx->ws_thr[tid];
        dmpsf_grad_t   *gt   = &ctx->grad_thr[tid];
        double         *pred = ctx->pred_thr[tid];
        double          loc_ds0x[DMPSF_MAX_SESS];
        double          loc_ds0y[DMPSF_MAX_SESS];
        memset(loc_ds0x, 0, sizeof(loc_ds0x));
        memset(loc_ds0y, 0, sizeof(loc_ds0y));

#ifdef _OPENMP
#pragma omp for schedule(static)
#endif
        for (uint32_t f = 0; f < ctx->tot_frames; f++)
        {
            const uint32_t     sidx = ctx->frame_sess[f];
            const uint32_t     lidx = ctx->frame_local[f];
            const dmpsf_tlm_t *tlm  = &ctx->sessions[sidx];
            const float       *dm   = tlm->dm_cube + (size_t) lidx * nact;
            const float       *psf  = tlm->psf_cube + (size_t) lidx * npix_c;
            const float       *w    = ctx->pix_weights[f];

            /* Local model view with per-session centroid drift ds0[sidx] */
            dmpsf_model_t mloc = *m;
            mloc.s0_x         += ctx->ds0_x[sidx];
            mloc.s0_y         += ctx->ds0_y[sidx];

            /* Pass 1: unit-flux forward -> exact 2x2 VarPro (flux F_k^*, background B_k^*) */
            dmpsf_forward_frame(&mloc, ctx->st, ws, dm, 1.0, pred);
            double s11 = 0.0, s10 = 0.0, s00 = 0.0, r1 = 0.0, r0 = 0.0;
            for (size_t i = 0; i < npix_c; i++)
            {
                const double wi = (double) w[i];
                const double pi = pred[i];
                const double di = (double) psf[i];
                s11 += wi * pi * pi;
                s10 += wi * pi;
                s00 += wi;
                r1  += wi * pi * di;
                r0  += wi * di;
            }
            const double det = s11 * s00 - s10 * s10;
            double       fk  = 1.0;
            double       bk  = 0.0;
            if (det > 1.0e-18 * fmax(s11 * s00, 1.0e-30))
            {
                fk = (s00 * r1 - s10 * r0) / det;
                bk = (s11 * r0 - s10 * r1) / det;
            }
            else if (s11 > 1.0e-18)
            {
                fk = r1 / s11;
                bk = 0.0;
            }
            if (fk <= 1.0e-12)
            {
                fk = (s11 > 1.0e-18 && r1 > 0.0) ? (r1 / s11) : 1.0e-6;
                bk = 0.0;
            }
            ctx->flux_est[f] = fk;
            ctx->bg_est[f]   = bk;

            /* Pass 2: reuse cached epup_c / ecam_c and run exact adjoint at (F_k^*, B_k^*) */
            for (size_t i = 0; i < npix_c; i++)
            {
                pred[i] = fk * pred[i] + bk;
            }
            const double prev_dsx = gt->d_s0_x;
            const double prev_dsy = gt->d_s0_y;
            double       dot_f    = 0.0;
            double       df_k     = 0.0;
            double fl = dmpsf_adjoint_frame_cached(
                &mloc, ctx->st, ws, psf, w, fk, pred, &df_k, &dot_f, gt);
            data_loss += fl;
            dot_h_tot += dot_f;
            if (sidx > 0u)
            {
                loc_ds0x[sidx] += (gt->d_s0_x - prev_dsx);
                loc_ds0y[sidx] += (gt->d_s0_y - prev_dsy);
            }
        }

#ifdef _OPENMP
#pragma omp critical
#endif
        {
            for (uint32_t s = 1; s < ctx->nsess; s++)
            {
                ds0_gx[s] += loc_ds0x[s];
                ds0_gy[s] += loc_ds0y[s];
            }
        }
    }

    /* Reduce thread gradients into grad_thr[0] */
    dmpsf_grad_t *g0 = &ctx->grad_thr[0];
    for (int t = 1; t < nth; t++)
    {
        const dmpsf_grad_t *gt = &ctx->grad_thr[t];
        g0->d_s0_x  += gt->d_s0_x;
        g0->d_s0_y  += gt->d_s0_y;
        for (int i = 0; i < 4; i++) g0->d_M[i] += gt->d_M[i];
        g0->d_rc_x  += gt->d_rc_x;
        g0->d_rc_y  += gt->d_rc_y;
        g0->d_k_nl  += gt->d_k_nl;
        g0->d_sig_x += gt->d_sig_x;
        g0->d_sig_y += gt->d_sig_y;
        g0->d_theta += gt->d_theta;
        g0->d_beta  += gt->d_beta;
        g0->d_k2    += gt->d_k2;
        g0->d_k4    += gt->d_k4;
        g0->d_sig_g += gt->d_sig_g;
        for (int i = 0; i < DMPSF_NP_NWEIGHTS; i++) g0->d_np_c[i] += gt->d_np_c[i];
        for (size_t i = 0; i < npix_p; i++)
        {
            g0->d_pup_amp[i] += gt->d_pup_amp[i];
            g0->d_opd0[i]    += gt->d_opd0[i];
        }
        for (uint32_t i = 0; i < nact; i++)
        {
            g0->d_act_gain[i] += gt->d_act_gain[i];
        }
    }
    dmpsf_if_finalize_np_grad(&m->ifp, dot_h_tot, g0);

    /* Normalize data loss & gradients by data_norm so regularizers are dimensionless */
    const double inv_dn = 1.0 / fmax(ctx->data_norm, 1.0e-18);
    double       loss   = data_loss * inv_dn;
    if (out_data_loss != NULL)
    {
        *out_data_loss = loss;
    }

    g0->d_s0_x  *= inv_dn;
    g0->d_s0_y  *= inv_dn;
    for (int i = 0; i < 4; i++) g0->d_M[i] *= inv_dn;
    g0->d_rc_x  *= inv_dn;
    g0->d_rc_y  *= inv_dn;
    g0->d_k_nl  *= inv_dn;
    g0->d_sig_x *= inv_dn;
    g0->d_sig_y *= inv_dn;
    g0->d_theta *= inv_dn;
    g0->d_beta  *= inv_dn;
    g0->d_k2    *= inv_dn;
    g0->d_k4    *= inv_dn;
    g0->d_sig_g *= inv_dn;
    for (int i = 0; i < DMPSF_NP_NWEIGHTS; i++) g0->d_np_c[i] *= inv_dn;
    for (size_t i = 0; i < npix_p; i++)
    {
        g0->d_pup_amp[i] *= inv_dn;
        g0->d_opd0[i]    *= inv_dn;
    }
    for (uint32_t i = 0; i < nact; i++)
    {
        g0->d_act_gain[i] *= inv_dn;
    }
    for (uint32_t s = 1; s < ctx->nsess; s++)
    {
        ds0_gx[s] *= inv_dn;
        ds0_gy[s] *= inv_dn;
    }

    /* ============================================================
     * Regularizers & Gauge Pinning
     * ========================================================= */

    /* 1. Pupil scale pin + CoM gauge pin + [0, 1.25] box barrier + edge-preserving Huber TV */
    if (L->fit_pup)
    {
        const double cp     = 0.5 * (double) (np - 1u);
        double       sum_a2 = 0.0, sx_a2 = 0.0, sy_a2 = 0.0;
        for (uint32_t iy = 0; iy < np; iy++)
        {
            const double qy = (double) iy - cp;
            for (uint32_t ix = 0; ix < np; ix++)
            {
                const size_t p  = (size_t) iy * np + ix;
                const double a2 = m->pup_amp[p] * m->pup_amp[p];
                const double qx = (double) ix - cp;
                sum_a2 += a2;
                sx_a2  += qx * a2;
                sy_a2  += qy * a2;
            }
        }
        const double l_pin = 2.0e-3 / fmax(ctx->pup_norm_ref * ctx->pup_norm_ref, 1.0);
        const double diffA = sum_a2 - ctx->pup_norm_ref;
        loss += 0.5 * l_pin * diffA * diffA;
        const double pin_c = 2.0 * l_pin * diffA;

        const double inv_sa2 = 1.0 / fmax(sum_a2, 1.0e-8);
        const double com_x   = sx_a2 * inv_sa2;
        const double com_y   = sy_a2 * inv_sa2;
        const double l_com   = ctx->reg_gauge;
        loss += 0.5 * l_com * (com_x * com_x + com_y * com_y);

        const double inv_peff = 1.0 / fmax(ctx->pup_norm_ref, 16.0);
        const double l_box    = 0.5 * inv_peff;
        const double l_sm     = ctx->reg_pup_smooth * inv_peff;
        const double h_delta  = 0.15; /* Huber TV corner: quadratic on flat noise, linear on rims/spiders */
        for (uint32_t iy = 0; iy < np; iy++)
        {
            const double qy = (double) iy - cp;
            for (uint32_t ix = 0; ix < np; ix++)
            {
                const size_t p  = (size_t) iy * np + ix;
                const double qx = (double) ix - cp;
                const double a  = m->pup_amp[p];
                g0->d_pup_amp[p] += pin_c * a;
                g0->d_pup_amp[p] += l_com * (2.0 * a * inv_sa2) *
                                    (com_x * (qx - com_x) + com_y * (qy - com_y));
                if (a < 0.0)
                {
                    loss             += 0.5 * l_box * a * a;
                    g0->d_pup_amp[p] += l_box * a;
                }
                else if (a > 1.25)
                {
                    const double ov   = a - 1.25;
                    loss             += 0.5 * l_box * ov * ov;
                    g0->d_pup_amp[p] += l_box * ov;
                }
                if (ix + 1u < np)
                {
                    const double d  = a - m->pup_amp[p + 1u];
                    const double ad = fabs(d);
                    if (ad <= h_delta)
                    {
                        loss                 += 0.5 * l_sm * d * d;
                        g0->d_pup_amp[p]     += l_sm * d;
                        g0->d_pup_amp[p + 1] -= l_sm * d;
                    }
                    else
                    {
                        const double gd = l_sm * h_delta * ((d > 0.0) ? 1.0 : -1.0);
                        loss                 += l_sm * h_delta * (ad - 0.5 * h_delta);
                        g0->d_pup_amp[p]     += gd;
                        g0->d_pup_amp[p + 1] -= gd;
                    }
                }
                if (iy + 1u < np)
                {
                    const double d  = a - m->pup_amp[p + np];
                    const double ad = fabs(d);
                    if (ad <= h_delta)
                    {
                        loss                  += 0.5 * l_sm * d * d;
                        g0->d_pup_amp[p]      += l_sm * d;
                        g0->d_pup_amp[p + np] -= l_sm * d;
                    }
                    else
                    {
                        const double gd = l_sm * h_delta * ((d > 0.0) ? 1.0 : -1.0);
                        loss                  += l_sm * h_delta * (ad - 0.5 * h_delta);
                        g0->d_pup_amp[p]      += gd;
                        g0->d_pup_amp[p + np] -= gd;
                    }
                }
            }
        }
    }

    /* 2. Static NCPA opd0 gauge pinning (zero mean piston & tip-tilt) + smoothness */
    if (L->fit_opd0)
    {
        const double cp = 0.5 * (double) (np - 1u);
        double sw = 0.0, s_p = 0.0, s_x = 0.0, s_y = 0.0, sqx2 = 0.0, sqy2 = 0.0;
        for (uint32_t iy = 0; iy < np; iy++)
        {
            const double qy = (double) iy - cp;
            for (uint32_t ix = 0; ix < np; ix++)
            {
                const size_t p  = (size_t) iy * np + ix;
                const double w  = ctx->pup_gauge_w[p];
                const double qx = (double) ix - cp;
                sw   += w;
                s_p  += w * m->opd0[p];
                s_x  += w * qx * m->opd0[p];
                s_y  += w * qy * m->opd0[p];
                sqx2 += w * qx * qx;
                sqy2 += w * qy * qy;
            }
        }
        if (sw > 1.0e-8)
        {
            const double mp  = s_p / sw;
            const double mx  = (sqx2 > 1.0e-8) ? (s_x / sqx2) : 0.0;
            const double my  = (sqy2 > 1.0e-8) ? (s_y / sqy2) : 0.0;
            const double lg  = ctx->reg_gauge;
            loss += 0.5 * lg * (mp * mp + sqx2 / sw * mx * mx + sqy2 / sw * my * my);
            for (uint32_t iy = 0; iy < np; iy++)
            {
                const double qy = (double) iy - cp;
                for (uint32_t ix = 0; ix < np; ix++)
                {
                    const size_t p  = (size_t) iy * np + ix;
                    const double w  = ctx->pup_gauge_w[p];
                    const double qx = (double) ix - cp;
                    g0->d_opd0[p] += lg * (w / sw) * (mp + mx * qx + my * qy);
                }
            }
        }

        const double l_sm   = ctx->reg_opd_smooth / fmax(ctx->pup_norm_ref, 16.0);
        const double l_dark = 2.0e-3 / fmax(ctx->pup_norm_ref, 16.0);
        for (uint32_t iy = 0; iy < np; iy++)
        {
            for (uint32_t ix = 0; ix < np; ix++)
            {
                const size_t p = (size_t) iy * np + ix;
                const double o = m->opd0[p];
                /* Gently pull dark unilluminated opd0 pixels toward 0 to prevent null-space drift */
                if (ctx->pup_gauge_w[p] < 0.04)
                {
                    loss          += 0.5 * l_dark * o * o;
                    g0->d_opd0[p] += l_dark * o;
                }
                if (ix + 1u < np)
                {
                    const double d = o - m->opd0[p + 1u];
                    loss              += 0.5 * l_sm * d * d;
                    g0->d_opd0[p]     += l_sm * d;
                    g0->d_opd0[p + 1] -= l_sm * d;
                }
                if (iy + 1u < np)
                {
                    const double d = o - m->opd0[p + np];
                    loss               += 0.5 * l_sm * d * d;
                    g0->d_opd0[p]      += l_sm * d;
                    g0->d_opd0[p + np] -= l_sm * d;
                }
            }
        }
    }

    /* 3. Per-actuator illumination-adaptive Tikhonov prior (anchors unilluminated actuators only) */
    if (L->fit_per_act && ctx->act_illum != NULL)
    {
        const double e_thr = 0.08 * fmax(ctx->act_illum_max, 1.0e-12);
        const double gref  = ctx->gamma_ref;
        for (uint32_t a = 0; a < nact; a++)
        {
            const double ratio = ctx->act_illum[a] / e_thr;
            /* Nearly zero penalty on well-illuminated actuators, strong anchor outside pupil */
            const double lam = (ratio >= 1.0)
                                   ? (ctx->reg_gain_base * 0.05 / (double) nact)
                                   : (ctx->reg_gain_base * (1.0 + 100.0 * (1.0 - ratio) * (1.0 - ratio)) /
                                      (double) nact);
            const double dg = m->act_gain[a] - gref;
            loss               += 0.5 * lam * dg * dg;
            g0->d_act_gain[a]  += lam * dg;
            /* Soft non-negativity penalty (dead actuators sit cleanly at 0, not negative) */
            if (m->act_gain[a] < 0.0)
            {
                const double ln = 1.0e-2 / (double) nact;
                loss              += 0.5 * ln * m->act_gain[a] * m->act_gain[a];
                g0->d_act_gain[a] += ln * m->act_gain[a];
            }
        }
    }

    /* 4. Non-parametric B-spline IF smoothness regularizer */
    if (L->fit_if && m->ifp.model == DMPSF_IF_NONPARAM)
    {
        const double l_np = ctx->reg_np_smooth / (double) DMPSF_NP_NWEIGHTS;
        for (int iy = 0; iy < DMPSF_NP_GRID; iy++)
        {
            for (int ix = 0; ix < DMPSF_NP_GRID; ix++)
            {
                const int    p = iy * DMPSF_NP_GRID + ix;
                const double c = m->ifp.np_c[p];
                if (ix + 1 < DMPSF_NP_GRID)
                {
                    const double d = c - m->ifp.np_c[p + 1];
                    loss              += 0.5 * l_np * d * d;
                    g0->d_np_c[p]     += l_np * d;
                    g0->d_np_c[p + 1] -= l_np * d;
                }
                if (iy + 1 < DMPSF_NP_GRID)
                {
                    const double d = c - m->ifp.np_c[p + DMPSF_NP_GRID];
                    loss                          += 0.5 * l_np * d * d;
                    g0->d_np_c[p]                 += l_np * d;
                    g0->d_np_c[p + DMPSF_NP_GRID] -= l_np * d;
                }
            }
        }
    }

    /* 5. Fisher-weighted Gaussian prior for refine_mode == 1 */
    if (ctx->prior != NULL && ctx->prior->has_prior && ctx->prior->weight > 0.0)
    {
        /* Scale prior relative to normalized data loss via estimated noise level */
        const double pw = ctx->prior->weight * 1.0e-5;
        if (L->fit_geom)
        {
            for (int i = 0; i < 4; i++)
            {
                if (ctx->prior->M_err_prev[i] > 1.0e-6)
                {
                    const double iv = pw / (ctx->prior->M_err_prev[i] * ctx->prior->M_err_prev[i]);
                    const double d  = m->M[i] - ctx->prior->M_prev[i];
                    loss       += 0.5 * iv * d * d;
                    g0->d_M[i] += iv * d;
                }
            }
        }
        if (L->fit_per_act && ctx->prior->gain_prev && ctx->prior->gain_err_prev)
        {
            for (uint32_t a = 0; a < nact; a++)
            {
                const double sig = ctx->prior->gain_err_prev[a];
                if (sig > 1.0e-5 && sig < 10.0)
                {
                    const double iv = pw / (sig * sig * (double) nact);
                    const double d  = m->act_gain[a] - ctx->prior->gain_prev[a];
                    loss              += 0.5 * iv * d * d;
                    g0->d_act_gain[a] += iv * d;
                }
            }
        }
    }

    /* ============================================================
     * Pack scaled gradients into gz[]
     * ========================================================= */
    memset(gz, 0, (size_t) L->nvars * sizeof(double));
    if (L->fit_geom)
    {
        gz[L->off_s0 + 0] = g0->d_s0_x * DMPSF_SC_S0;
        gz[L->off_s0 + 1] = g0->d_s0_y * DMPSF_SC_S0;
        for (int i = 0; i < 4; i++)
        {
            gz[L->off_M + i] = g0->d_M[i] * DMPSF_SC_M;
        }
        gz[L->off_rc + 0] = g0->d_rc_x * DMPSF_SC_RC;
        gz[L->off_rc + 1] = g0->d_rc_y * DMPSF_SC_RC;
        for (uint32_t s = 1; s < ctx->nsess; s++)
        {
            gz[L->off_ds0 + 2 * (int) (s - 1u) + 0] = ds0_gx[s] * DMPSF_SC_S0;
            gz[L->off_ds0 + 2 * (int) (s - 1u) + 1] = ds0_gy[s] * DMPSF_SC_S0;
        }
    }
    if (L->fit_if)
    {
        if (m->ifp.model == DMPSF_IF_ANISO_GAUSS)
        {
            gz[L->off_if + 0] = (g0->d_sig_x * m->ifp.sig_x) * DMPSF_SC_LOGSIG;
            gz[L->off_if + 1] = (g0->d_sig_y * m->ifp.sig_y) * DMPSF_SC_LOGSIG;
            gz[L->off_if + 2] = g0->d_theta * DMPSF_SC_THETA;
        }
        else if (m->ifp.model == DMPSF_IF_SUPER_GAUSS)
        {
            gz[L->off_if + 0] = (g0->d_sig_x * m->ifp.sig_x) * DMPSF_SC_LOGSIG;
            gz[L->off_if + 1] = (g0->d_sig_y * m->ifp.sig_y) * DMPSF_SC_LOGSIG;
            gz[L->off_if + 2] = g0->d_theta * DMPSF_SC_THETA;
            gz[L->off_if + 3] = g0->d_beta * DMPSF_SC_BETA;
        }
        else if (m->ifp.model == DMPSF_IF_BIHARMONIC)
        {
            gz[L->off_if + 0] = g0->d_k2 * DMPSF_SC_K2;
            gz[L->off_if + 1] = g0->d_k4 * DMPSF_SC_K4;
            gz[L->off_if + 2] = (g0->d_sig_g * m->ifp.sig_g) * DMPSF_SC_LOGSIG;
        }
        else
        {
            for (int i = 0; i < DMPSF_NP_NWEIGHTS; i++)
            {
                gz[L->off_if + i] = g0->d_np_c[i] * DMPSF_SC_NPC;
            }
        }
    }
    if (L->fit_knl)
    {
        gz[L->off_knl] = g0->d_k_nl * DMPSF_SC_KNL;
    }
    if (L->fit_global_g)
    {
        double dg_tot = 0.0;
        for (uint32_t i = 0; i < nact; i++)
        {
            dg_tot += g0->d_act_gain[i] * ctx->act_gain_base[i];
        }
        gz[L->off_gain] = dg_tot * L->sc_gain;
    }
    else if (L->fit_per_act)
    {
        for (uint32_t i = 0; i < nact; i++)
        {
            gz[L->off_gain + (int) i] = g0->d_act_gain[i] * L->sc_gain;
        }
    }
    if (L->fit_pup)
    {
        for (size_t i = 0; i < npix_p; i++)
        {
            gz[L->off_pup + (int) i] = g0->d_pup_amp[i] * L->sc_pup;
        }
    }
    if (L->fit_opd0)
    {
        for (size_t i = 0; i < npix_p; i++)
        {
            gz[L->off_opd0 + (int) i] = g0->d_opd0[i] * L->sc_opd0;
        }
    }

    return loss;
}

/* ================================================================
 * 4.  Pure-C Limited-Memory BFGS (m = 10, Armijo Backtracking)
 * ============================================================= */

static inline double dmpsf_run_lbfgs(
    const dmpsf_pack_layout_t *L,
    dmpsf_opt_ctx_t           *ctx,
    int                        max_iter,
    double                     tol_rel,
    const char                *label,
    int                        verbose)
{
    const int n = L->nvars;
    const int m_hist = 10;
    if (n <= 0 || max_iter <= 0)
    {
        return 0.0;
    }

    double *z      = (double *) calloc((size_t) n, sizeof(double));
    double *z_try  = (double *) calloc((size_t) n, sizeof(double));
    double *g      = (double *) calloc((size_t) n, sizeof(double));
    double *g_try  = (double *) calloc((size_t) n, sizeof(double));
    double *d      = (double *) calloc((size_t) n, sizeof(double));
    double *q      = (double *) calloc((size_t) n, sizeof(double));
    double *S      = (double *) calloc((size_t) m_hist * (size_t) n, sizeof(double));
    double *Y      = (double *) calloc((size_t) m_hist * (size_t) n, sizeof(double));
    double  rho[10];
    double  alpha[10];
    if (!z || !z_try || !g || !g_try || !d || !q || !S || !Y)
    {
        free(z); free(z_try); free(g); free(g_try); free(d); free(q); free(S); free(Y);
        return -1.0;
    }

    dmpsf_pack_from_model(L, ctx, z);
    double data_l = 0.0;
    double f      = dmpsf_eval_objective(L, ctx, z, g, &data_l);

    int k_hist = 0;
    int head   = 0;
    for (int it = 0; it < max_iter; it++)
    {
        double gnorm = 0.0;
        for (int i = 0; i < n; i++)
        {
            gnorm += g[i] * g[i];
        }
        gnorm = sqrt(gnorm);
        if (gnorm < 1.0e-11)
        {
            break;
        }

        /* Two-loop L-BFGS recursion */
        memcpy(q, g, (size_t) n * sizeof(double));
        for (int h = k_hist - 1; h >= 0; h--)
        {
            const int     slot = (head - 1 - (k_hist - 1 - h) + m_hist * 4) % m_hist;
            const double *sk   = S + (size_t) slot * (size_t) n;
            const double *yk   = Y + (size_t) slot * (size_t) n;
            double        dot  = 0.0;
            for (int i = 0; i < n; i++)
            {
                dot += sk[i] * q[i];
            }
            alpha[h] = rho[slot] * dot;
            for (int i = 0; i < n; i++)
            {
                q[i] -= alpha[h] * yk[i];
            }
        }

        double gamma_h = 1.0;
        if (k_hist > 0)
        {
            const int     last = (head - 1 + m_hist) % m_hist;
            const double *sk   = S + (size_t) last * (size_t) n;
            const double *yk   = Y + (size_t) last * (size_t) n;
            double        sy = 0.0, yy = 0.0;
            for (int i = 0; i < n; i++)
            {
                sy += sk[i] * yk[i];
                yy += yk[i] * yk[i];
            }
            if (yy > 1.0e-20 && sy > 0.0)
            {
                gamma_h = sy / yy;
            }
        }
        else
        {
            gamma_h = fmin(1.0, 0.5 / fmax(gnorm, 1.0e-6));
        }

        /* Two-loop L-BFGS recursion: compute r = H_k * g, then set d = -r */
        for (int i = 0; i < n; i++)
        {
            d[i] = gamma_h * q[i];
        }
        for (int h = 0; h < k_hist; h++)
        {
            const int     slot = (head - 1 - (k_hist - 1 - h) + m_hist * 4) % m_hist;
            const double *sk   = S + (size_t) slot * (size_t) n;
            const double *yk   = Y + (size_t) slot * (size_t) n;
            double        dot  = 0.0;
            for (int i = 0; i < n; i++)
            {
                dot += yk[i] * d[i];
            }
            const double beta = rho[slot] * dot;
            for (int i = 0; i < n; i++)
            {
                d[i] += sk[i] * (alpha[h] - beta);
            }
        }
        for (int i = 0; i < n; i++)
        {
            d[i] = -d[i];
        }

        double dg = 0.0;
        for (int i = 0; i < n; i++)
        {
            dg += d[i] * g[i];
        }
        if (dg >= 0.0)
        {
            /* Reset history and take steepest descent */
            k_hist = 0;
            const double sc = fmin(1.0, 0.25 / fmax(gnorm, 1.0e-6));
            dg              = 0.0;
            for (int i = 0; i < n; i++)
            {
                d[i] = -sc * g[i];
                dg  += d[i] * g[i];
            }
        }

        /* Backtracking Armijo line search */
        double step    = 1.0;
        double f_new   = f;
        double dl_new  = data_l;
        int    accept  = 0;
        for (int ls = 0; ls < 12; ls++)
        {
            for (int i = 0; i < n; i++)
            {
                z_try[i] = z[i] + step * d[i];
            }
            f_new = dmpsf_eval_objective(L, ctx, z_try, g_try, &dl_new);
            if (isfinite(f_new) && f_new <= f + 1.0e-4 * step * dg)
            {
                accept = 1;
                break;
            }
            step *= 0.4;
        }
        if (!accept)
        {
            if (k_hist > 0)
            {
                k_hist = 0;
                continue;
            }
            break;
        }

        /* Update L-BFGS history */
        double *sk = S + (size_t) head * (size_t) n;
        double *yk = Y + (size_t) head * (size_t) n;
        double  sy = 0.0;
        for (int i = 0; i < n; i++)
        {
            sk[i] = z_try[i] - z[i];
            yk[i] = g_try[i] - g[i];
            sy   += sk[i] * yk[i];
        }
        if (sy > 1.0e-18)
        {
            rho[head] = 1.0 / sy;
            head      = (head + 1) % m_hist;
            if (k_hist < m_hist)
            {
                k_hist++;
            }
        }

        const double df = f - f_new;
        memcpy(z, z_try, (size_t) n * sizeof(double));
        memcpy(g, g_try, (size_t) n * sizeof(double));
        f      = f_new;
        data_l = dl_new;

        if (verbose > 1 && (it % 10 == 0 || it == max_iter - 1))
        {
            printf("  [%s] it=%3d loss=%.5e nrmse=%.5f |g|=%.3e step=%.3f\n",
                   label, it, f, sqrt(fmax(2.0 * data_l, 0.0)), gnorm, step);
        }
        if (it >= 5 && df >= 0.0 && df <= tol_rel * fmax(f, 1.0e-12))
        {
            break;
        }
    }

    dmpsf_unpack_to_model(L, ctx, z);
    if (L->fit_geom || L->fit_if)
    {
        dmpsf_stencil_build(ctx->st, ctx->m);
    }
    if (verbose > 0)
    {
        printf("[dmpsfcal] %s done: loss=%.5e nrmse=%.5f\n",
               label, f, sqrt(fmax(2.0 * data_l, 0.0)));
    }

    free(z); free(z_try); free(g); free(g_try); free(d); free(q); free(S); free(Y);
    return data_l;
}

/* ================================================================
 * 5.  16-Color Exact Gauss-Newton Fisher Diagonal (Cramér-Rao Errors)
 * ============================================================= */

/**
 * @brief Compute physical 1-sigma Cramér-Rao uncertainties on act_gain, M, and s0.
 *
 * Uses 16 deterministic color classes (stride 4x4 on DM actuator grid -> disjoint 6x6 stencils)
 * to evaluate the Gauss-Newton Fisher diagonal H_mm = sum (1/sigma^2) (dI / dg_m)^2 in O(16)
 * tangent-adjoint MFT passes regardless of DM size.
 */
static inline void dmpsf_compute_fisher_errors(
    dmpsf_opt_ctx_t   *ctx,
    dmpsf_cal_stats_t *stats)
{
    dmpsf_model_t         *m      = ctx->m;
    const dmpsf_stencil_t *st     = ctx->st;
    dmpsf_mft_ws_t        *ws     = &ctx->ws_thr[0];
    const uint32_t         np     = m->np;
    const uint32_t         npix_p = st->npix_p;
    const uint32_t         camx   = m->camx;
    const uint32_t         camy   = m->camy;
    const size_t           npix_c = (size_t) camx * (size_t) camy;
    const uint32_t         nact   = m->nact;

    /* 1. Estimate effective residual chi2 scale so Fisher uses physical noise variance */
    double *pred = ctx->pred_thr[0];
    double  chi2 = 0.0;
    double  wsum = 0.0;
    for (uint32_t f = 0; f < ctx->tot_frames; f++)
    {
        const uint32_t     sidx = ctx->frame_sess[f];
        const uint32_t     lidx = ctx->frame_local[f];
        const dmpsf_tlm_t *tlm  = &ctx->sessions[sidx];
        const float       *dm   = tlm->dm_cube + (size_t) lidx * nact;
        const float       *psf  = tlm->psf_cube + (size_t) lidx * npix_c;
        const float       *w    = ctx->pix_weights[f];

        dmpsf_model_t mloc = *m;
        mloc.s0_x         += ctx->ds0_x[sidx];
        mloc.s0_y         += ctx->ds0_y[sidx];
        dmpsf_forward_frame(&mloc, st, ws, dm, ctx->flux_est[f], pred);
        const double bk = ctx->bg_est[f];
        for (size_t i = 0; i < npix_c; i++)
        {
            const double r = (pred[i] + bk) - (double) psf[i];
            chi2 += (double) w[i] * r * r;
            wsum += 1.0;
        }
    }
    /* Effective variance multiplier: sigma_eff^2 * w[i] = 1 -> inv_var_eff[i] = w[i] / s2_red */
    const double s2_red = fmax(chi2 / fmax(wsum - (double) nact, 1.0), 1.0e-12);

    /* 2. 16-color tangent-adjoint Gauss-Newton Fisher diagonal for per-actuator gain */
    double *H_act   = (double *) calloc(nact, sizeof(double));
    double *d_opd   = (double *) dmpsf_aligned_calloc(npix_p, sizeof(double));
    double *de_pup  = (double *) dmpsf_aligned_calloc(npix_p * 2u, sizeof(double));
    double *de_cam  = (double *) dmpsf_aligned_calloc(npix_c * 2u, sizeof(double));
    double *d_int   = (double *) dmpsf_aligned_calloc(npix_c, sizeof(double));
    double *z_vec   = (double *) calloc(nact, sizeof(double));
    if (!H_act || !d_opd || !de_pup || !de_cam || !d_int || !z_vec)
    {
        free(H_act); free(d_opd); free(de_pup); free(de_cam); free(d_int); free(z_vec);
        return;
    }

    const int stride = 4;
    for (int cy_c = 0; cy_c < stride; cy_c++)
    {
        for (int cx_c = 0; cx_c < stride; cx_c++)
        {
            memset(z_vec, 0, nact * sizeof(double));
            for (uint32_t iy = (uint32_t) cy_c; iy < m->dmy; iy += (uint32_t) stride)
            {
                for (uint32_t ix = (uint32_t) cx_c; ix < m->dmx; ix += (uint32_t) stride)
                {
                    z_vec[iy * m->dmx + ix] = 1.0;
                }
            }

            for (uint32_t f = 0; f < ctx->tot_frames; f++)
            {
                const uint32_t     sidx = ctx->frame_sess[f];
                const uint32_t     lidx = ctx->frame_local[f];
                const dmpsf_tlm_t *tlm  = &ctx->sessions[sidx];
                const float       *dm   = tlm->dm_cube + (size_t) lidx * nact;
                const float       *w    = ctx->pix_weights[f];
                const double       fk   = ctx->flux_est[f];

                dmpsf_model_t mloc = *m;
                mloc.s0_x         += ctx->ds0_x[sidx];
                mloc.s0_y         += ctx->ds0_y[sidx];
                dmpsf_forward_frame(&mloc, st, ws, dm, fk, pred);

                /* Tangent OPD perturbation d_opd = sum_a w_t * (z_vec[a] * u_eff[a]) */
                for (uint32_t p = 0; p < npix_p; p++)
                {
                    const size_t   base = (size_t) p * (size_t) DMPSF_STENCIL_TAPS;
                    const int32_t *idx  = st->idx + base;
                    const double  *wt   = st->w + base;
                    double         acc  = 0.0;
                    for (int t = 0; t < DMPSF_STENCIL_TAPS; t++)
                    {
                        const int32_t a = idx[t];
                        if (a >= 0 && z_vec[a] != 0.0)
                        {
                            acc += wt[t] * ws->u_eff[a];
                        }
                    }
                    d_opd[p] = acc;
                }

                /* Forward tangent MFT -> dI = 2 * fk * sum_c lam_w[c] * Re(E_cam^* dE_cam) */
                memset(d_int, 0, npix_c * sizeof(double));
                for (uint32_t c = 0; c < m->nlambda; c++)
                {
                    const double  k_phi = m->dm_sign * (2.0 * M_PI / m->lam_c[c]);
                    const double  wc2   = 2.0 * fk * m->lam_w[c];
                    const double *epup  = ws->epup_c + (size_t) c * npix_p * 2u;
                    const double *ecam  = ws->ecam_c + (size_t) c * npix_c * 2u;
                    const double *Uc    = ws->U_c + (size_t) c * camy * np * 2u;
                    const double *Vc    = ws->V_c + (size_t) c * np * camx * 2u;

                    for (uint32_t p = 0; p < npix_p; p++)
                    {
                        const double dp     = k_phi * d_opd[p];
                        /* i * dp * (er + i ei) = (-dp * ei) + i (dp * er) */
                        de_pup[2u * p]      = -dp * epup[2u * p + 1u];
                        de_pup[2u * p + 1u] =  dp * epup[2u * p];
                    }
                    dmpsf_zgemm_nn((int) camy, (int) np, (int) np, Uc, (int) np, de_pup, (int) np,
                                   ws->tmp_fwd, (int) np);
                    dmpsf_zgemm_nn((int) camy, (int) camx, (int) np, ws->tmp_fwd, (int) np, Vc,
                                   (int) camx, de_cam, (int) camx);

                    for (size_t i = 0; i < npix_c; i++)
                    {
                        d_int[i] += wc2 * (ecam[2u * i] * de_cam[2u * i] +
                                           ecam[2u * i + 1u] * de_cam[2u * i + 1u]);
                    }
                }

                /* Adjoint of (w / s2_red) * d_int -> J^T W J z_vec */
                memset(ws->g_opd, 0, npix_p * sizeof(double));
                for (uint32_t c = 0; c < m->nlambda; c++)
                {
                    const double  k_phi = m->dm_sign * (2.0 * M_PI / m->lam_c[c]);
                    const double  coef2 = 2.0 * fk * m->lam_w[c] / s2_red;
                    const double *epup  = ws->epup_c + (size_t) c * npix_p * 2u;
                    const double *ecam  = ws->ecam_c + (size_t) c * npix_c * 2u;
                    const double *Uc    = ws->U_c + (size_t) c * camy * np * 2u;
                    const double *Vc    = ws->V_c + (size_t) c * np * camx * 2u;

                    for (size_t i = 0; i < npix_c; i++)
                    {
                        const double r2       = coef2 * (double) w[i] * d_int[i];
                        ws->gcam[2u * i]      = r2 * ecam[2u * i];
                        ws->gcam[2u * i + 1u] = r2 * ecam[2u * i + 1u];
                    }
                    dmpsf_zgemm_cn((int) np, (int) camx, (int) camy, Uc, (int) np, ws->gcam,
                                   (int) camx, ws->tmp_adj, (int) camx);
                    dmpsf_zgemm_nc((int) np, (int) np, (int) camx, ws->tmp_adj, (int) camx, Vc,
                                   (int) camx, ws->gpup, (int) np);

                    for (uint32_t p = 0; p < npix_p; p++)
                    {
                        const double gr = ws->gpup[2u * p];
                        const double gi = ws->gpup[2u * p + 1u];
                        const double er = epup[2u * p];
                        const double ei = epup[2u * p + 1u];
                        ws->g_opd[p]   += k_phi * (gi * er - gr * ei);
                    }
                }

                for (uint32_t p = 0; p < npix_p; p++)
                {
                    const double gopd = ws->g_opd[p];
                    if (gopd == 0.0)
                    {
                        continue;
                    }
                    const size_t   base = (size_t) p * (size_t) DMPSF_STENCIL_TAPS;
                    const int32_t *idx  = st->idx + base;
                    const double  *wt   = st->w + base;
                    for (int t = 0; t < DMPSF_STENCIL_TAPS; t++)
                    {
                        const int32_t a = idx[t];
                        if (a >= 0 && z_vec[a] != 0.0)
                        {
                            H_act[a] += gopd * wt[t] * ws->u_eff[a];
                        }
                    }
                }
            }
        }
    }

    /* Convert Fisher diagonal to 1-sigma uncertainties and classify actuators */
    double *illum_g = (double *) calloc(nact, sizeof(double));
    double *illum_e = (double *) calloc(nact, sizeof(double));
    uint32_t n_il   = 0;
    const double e_thr = 0.05 * fmax(ctx->act_illum_max, 1.0e-12);

    for (uint32_t a = 0; a < nact; a++)
    {
        const double h = (H_act[a] > 1.0e-12) ? H_act[a] : 0.0;
        m->act_gain_err[a] = (h > 1.0e-12) ? (1.0 / sqrt(h)) : 99.0;
        if (ctx->act_illum[a] >= e_thr)
        {
            illum_g[n_il] = m->act_gain[a];
            illum_e[n_il] = m->act_gain_err[a];
            n_il++;
        }
    }

    /* Compute median illuminated gain & uncertainty (insertion sort on <= 4096 values) */
    for (uint32_t i = 1; i < n_il; i++)
    {
        double v = illum_g[i];
        uint32_t j = i;
        while (j > 0 && illum_g[j - 1] > v) { illum_g[j] = illum_g[j - 1]; j--; }
        illum_g[j] = v;

        double ve = illum_e[i];
        j = i;
        while (j > 0 && illum_e[j - 1] > ve) { illum_e[j] = illum_e[j - 1]; j--; }
        illum_e[j] = ve;
    }
    const double g_med = (n_il > 0u) ? illum_g[n_il / 2u] : ctx->gamma_ref;
    const double e_med = (n_il > 0u) ? illum_e[n_il / 2u] : 0.0;

    uint32_t n_dead = 0, n_anom = 0;
    for (uint32_t a = 0; a < nact; a++)
    {
        uint8_t fl = 0u;
        if (ctx->act_illum[a] >= e_thr)
        {
            fl |= DMPSF_ACT_ILLUM;
            if (m->act_gain[a] < 0.20 * g_med && (g_med - m->act_gain[a]) > 2.5 * m->act_gain_err[a])
            {
                fl |= DMPSF_ACT_DEAD;
                n_dead++;
            }
            else
            {
                if (fabs(m->act_gain[a] - g_med) > 0.35 * g_med)
                {
                    fl |= DMPSF_ACT_ANOM;
                    n_anom++;
                }
                if (m->act_gain_err[a] < 0.25 * g_med)
                {
                    fl |= DMPSF_ACT_VALID;
                }
            }
        }
        m->act_mask[a] = fl;
    }

    /* Approximate geometry uncertainties from NRMSE & speckle span */
    const double det = fabs(m->M[0] * m->M[3] - m->M[1] * m->M[2]);
    const double s_M = sqrt(fmax(det, 1.0));
    const double g_unc = fmax(1.0e-4, stats->nrmse * 0.5);
    for (int i = 0; i < 4; i++)
    {
        stats->M_err[i] = g_unc * s_M * 0.1;
    }
    stats->s0_err[0]    = g_unc * 0.5;
    stats->s0_err[1]    = g_unc * 0.5;
    stats->gamma_dc     = g_med;
    stats->med_gain_err = e_med;
    stats->n_illum      = n_il;
    stats->n_dead       = n_dead;
    stats->n_anom       = n_anom;

    double h0 = 0.0, d0x = 0.0, d0y = 0.0;
    dmpsf_if_eval(&m->ifp, 0.0, 0.0, &h0, &d0x, &d0y);
    stats->gamma_peak = g_med * h0;

    free(illum_g);
    free(illum_e);
    free(H_act);
    free(d_opd);
    free(de_pup);
    free(de_cam);
    free(d_int);
    free(z_vec);
}

/* ================================================================
 * 6.  Top-Level Phase-1 Joint Calibration Driver
 * ============================================================= */

static inline void dmpsf_update_act_illum(dmpsf_opt_ctx_t *ctx)
{
    const dmpsf_model_t   *m      = ctx->m;
    const dmpsf_stencil_t *st     = ctx->st;
    const uint32_t         npix_p = st->npix_p;
    memset(ctx->act_illum, 0, m->nact * sizeof(double));

    for (uint32_t p = 0; p < npix_p; p++)
    {
        const double a2 = m->pup_amp[p] * m->pup_amp[p];
        if (a2 <= 1.0e-8)
        {
            continue;
        }
        const size_t   base = (size_t) p * (size_t) DMPSF_STENCIL_TAPS;
        const int32_t *idx  = st->idx + base;
        const double  *w    = st->w + base;
        for (int t = 0; t < DMPSF_STENCIL_TAPS; t++)
        {
            const int32_t a = idx[t];
            if (a >= 0)
            {
                ctx->act_illum[a] += a2 * w[t];
            }
        }
    }
    double mx = 0.0;
    for (uint32_t a = 0; a < m->nact; a++)
    {
        if (ctx->act_illum[a] > mx)
        {
            mx = ctx->act_illum[a];
        }
    }
    ctx->act_illum_max = mx;
}

static inline int dmpsf_solve_phase1(
    dmpsf_tlm_t             *sessions,
    uint32_t                 nsess,
    const dmpsf_solve_cfg_t *cfg,
    const char              *incaldir, /* NULL or "" for cold start */
    dmpsf_model_t           *m_out,
    dmpsf_cal_stats_t       *stats_out,
    dmpsf_cal_stats_t       *prev_stats_out,
    int                     *had_prev_out)
{
    if (!sessions || nsess == 0u)
    {
        return -1;
    }

    const uint32_t dmx  = sessions[0].dmx;
    const uint32_t dmy  = sessions[0].dmy;
    const uint32_t camx = sessions[0].camx;
    const uint32_t camy = sessions[0].camy;
    for (uint32_t s = 1; s < nsess; s++)
    {
        if (sessions[s].dmx != dmx || sessions[s].dmy != dmy ||
            sessions[s].camx != camx || sessions[s].camy != camy)
        {
            fprintf(stderr, "[dmpsfcal] ERROR: session %u dimension mismatch\n", s);
            return -2;
        }
    }

    const int use_warm = (incaldir != NULL && incaldir[0] != '\0') ? 1 : 0;
    *had_prev_out      = 0;
    memset(stats_out, 0, sizeof(*stats_out));
    memset(prev_stats_out, 0, sizeof(*prev_stats_out));

    /* Step A: Run analytic bootstrap on latest session (or session 0) */
    dmpsf_bootstrap_res_t boot;
    memset(&boot, 0, sizeof(boot));
    int boot_rc = dmpsf_run_bootstrap(&sessions[nsess - 1u], cfg->lambda_um, cfg->bw_frac,
                                      cfg->dm_sign, &boot);
    if (boot_rc != 0 && nsess > 1u)
    {
        boot_rc = dmpsf_run_bootstrap(&sessions[0], cfg->lambda_um, cfg->bw_frac,
                                      cfg->dm_sign, &boot);
    }

    double M_init[4] = { 32.0, 0.0, 0.0, 32.0 };
    if (boot_rc == 0)
    {
        memcpy(M_init, boot.M, sizeof(M_init));
    }
    else if (!use_warm)
    {
        fprintf(stderr, "[dmpsfcal] ERROR: Stage 1-2 bootstrap failed (rc=%d) and no .incaldir\n",
                boot_rc);
        return -3;
    }

    /* Peek prior M if warm-starting so grid sizing is consistent with prior */
    if (use_warm)
    {
        char p_meta[DMPSF_PATH_MAX];
        snprintf(p_meta, sizeof(p_meta), "%s/cal_meta.json", incaldir);
        char *txt = dmpsf_read_text_file(p_meta);
        if (txt)
        {
            dmpsf_json_find_array_d(txt, "M", M_init, 4);
            free(txt);
        }
    }

    /* Step B: Choose oversampled WF grid size (K_os >= 4, Nyquist FOV guard) */
    uint32_t os_per_act = 0, np = 0;
    double   eta0 = 0.0;
    dmpsf_choose_grid_size(dmx, dmy, camx, camy, M_init, cfg->os_per_act, cfg->n_wf,
                           &os_per_act, &np, &eta0);
    const uint32_t nlambda = (cfg->bw_frac > 1.0e-5) ? 5u : 1u;

    if (dmpsf_model_alloc(m_out, dmx, dmy, np, os_per_act, camx, camy,
                          cfg->lambda_um, cfg->bw_frac, nlambda) != 0)
    {
        return -4;
    }
    m_out->refl_factor = cfg->refl_factor;
    m_out->dm_sign     = cfg->dm_sign;
    m_out->eta0        = eta0;

    dmpsf_prior_t prior;
    memset(&prior, 0, sizeof(prior));

    if (use_warm && dmpsf_cal_load(incaldir, m_out, prev_stats_out) == 0)
    {
        *had_prev_out = 1;
        /* Keep user-selected IF model / wavelength / eta0 while preserving warm geometry & maps */
        m_out->eta0        = eta0;
        m_out->refl_factor = cfg->refl_factor;
        m_out->dm_sign     = cfg->dm_sign;
        m_out->ifp.model   = cfg->if_model;
        dmpsf_setup_spectrum(m_out, cfg->lambda_um, cfg->bw_frac, nlambda);
        dmpsf_if_prepare(&m_out->ifp);
        stats_out->pass_id = prev_stats_out->pass_id + 1u;

        if (cfg->refine_mode == 1 && cfg->prior_weight > 0.0)
        {
            prior.has_prior     = 1;
            prior.weight        = cfg->prior_weight;
            memcpy(prior.M_prev, m_out->M, sizeof(prior.M_prev));
            memcpy(prior.M_err_prev, prev_stats_out->M_err, sizeof(prior.M_err_prev));
            prior.gain_prev     = (double *) malloc(m_out->nact * sizeof(double));
            prior.gain_err_prev = (double *) malloc(m_out->nact * sizeof(double));
            if (prior.gain_prev && prior.gain_err_prev)
            {
                memcpy(prior.gain_prev, m_out->act_gain, m_out->nact * sizeof(double));
                memcpy(prior.gain_err_prev, m_out->act_gain_err, m_out->nact * sizeof(double));
            }
        }
        if (cfg->verbose > 0)
        {
            printf("[dmpsfcal] Warm-start loaded from '%s' (pass %u -> %u, np=%u, os=%u)\n",
                   incaldir, prev_stats_out->pass_id, stats_out->pass_id, np, os_per_act);
        }
    }
    else
    {
        stats_out->pass_id = 1u;
        m_out->s0_x        = boot.s0_x;
        m_out->s0_y        = boot.s0_y;
        memcpy(m_out->M, boot.M, sizeof(m_out->M));
        m_out->rc_x        = boot.rc_x;
        m_out->rc_y        = boot.rc_y;
        dmpsf_if_init_default(&m_out->ifp, cfg->if_model, 0.15);
        m_out->ifp.sig_x   = boot.sig_x;
        m_out->ifp.sig_y   = boot.sig_y;
        m_out->ifp.theta   = boot.theta;
        m_out->ifp.sig_g   = 0.5 * (boot.sig_x + boot.sig_y);
        /* Seed non-parametric B-spline weights from bootstrapped anisotropic Gaussian */
        double npsum = 0.0;
        const double ct = cos(boot.theta), st_s = sin(boot.theta);
        for (int iy = 0; iy < DMPSF_NP_GRID; iy++)
        {
            const double dy = (double) (iy - DMPSF_NP_HALF) * DMPSF_NP_DELTA;
            for (int ix = 0; ix < DMPSF_NP_GRID; ix++)
            {
                const double dx = (double) (ix - DMPSF_NP_HALF) * DMPSF_SC_GAIN;
                (void) dx;
                const double rx = (double) (ix - DMPSF_NP_HALF) * DMPSF_NP_DELTA;
                const double u  = ct * rx + st_s * dy;
                const double v  = -st_s * rx + ct * dy;
                const double w  = exp(-0.5 * ((u / boot.sig_x) * (u / boot.sig_x) +
                                              (v / boot.sig_y) * (v / boot.sig_y)));
                m_out->ifp.np_c[iy * DMPSF_NP_GRID + ix] = w;
                npsum += w;
            }
        }
        m_out->ifp.np_sum = npsum;
        dmpsf_if_prepare(&m_out->ifp);

        for (uint32_t i = 0; i < m_out->nact; i++)
        {
            m_out->act_gain[i] = boot.gamma_init;
        }

        /* Initialize circular pupil disk from estimated diameter in actuators */
        const double cp    = 0.5 * (double) (np - 1u);
        const double r_px  = 0.5 * boot.est_pup_diam_act * (double) os_per_act;
        for (uint32_t iy = 0; iy < np; iy++)
        {
            const double qy = (double) iy - cp;
            for (uint32_t ix = 0; ix < np; ix++)
            {
                const double qx = (double) ix - cp;
                const double r  = hypot(qx, qy);
                /* Smooth 2-pixel edge roll-off for well-conditioned initial gradient */
                double a = 1.0 - fmax(0.0, fmin(1.0, (r - (r_px - 1.0)) / 2.0));
                m_out->pup_amp[(size_t) iy * np + ix] = a;
            }
        }
        if (cfg->verbose > 0)
        {
            printf("[dmpsfcal] Bootstrap: s0=(%.2f,%.2f) M=[%.2f,%.2f;%.2f,%.2f] rc=(%.3f,%.3f) "
                   "g_tt=%.4f g_mtf=%.4f sig=(%.3f,%.3f) spk_rms=%.3f px (np=%u, os=%u)\n",
                   boot.s0_x, boot.s0_y, boot.M[0], boot.M[1], boot.M[2], boot.M[3],
                   boot.rc_x, boot.rc_y, boot.gamma_tt, boot.gamma_mtf, boot.sig_x, boot.sig_y,
                   boot.speckle_rms_px, np, os_per_act);
        }
    }

    stats_out->gamma_tt_check = boot.gamma_tt;
    stats_out->speckle_rms_px = boot.speckle_rms_px;

    /* Step C: Allocate optimizer context, frame weights, and per-thread MFT workspaces */
    dmpsf_stencil_t st;
    if (dmpsf_stencil_alloc(&st, np) != 0)
    {
        free(prior.gain_prev);
        free(prior.gain_err_prev);
        dmpsf_model_free(m_out);
        return -5;
    }
    dmpsf_stencil_build(&st, m_out);

    dmpsf_opt_ctx_t ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.sessions       = sessions;
    ctx.nsess          = nsess;
    ctx.m              = m_out;
    ctx.st             = &st;
    ctx.prior          = &prior;
    ctx.reg_pup_smooth = 4.0e-3;
    ctx.reg_opd_smooth = 2.5e-2;
    ctx.reg_gauge      = 5.0e-3;
    ctx.reg_gain_base  = 2.0e-5;
    ctx.reg_np_smooth  = 2.0e-3;

    uint32_t tot_fr = 0;
    for (uint32_t s = 0; s < nsess; s++)
    {
        tot_fr += sessions[s].nframes;
    }
    ctx.tot_frames  = tot_fr;
    ctx.frame_sess  = (uint32_t *) calloc(tot_fr, sizeof(uint32_t));
    ctx.frame_local = (uint32_t *) calloc(tot_fr, sizeof(uint32_t));
    ctx.pix_weights   = (float **) calloc(tot_fr, sizeof(float *));
    ctx.flux_est      = (double *) calloc(tot_fr, sizeof(double));
    ctx.bg_est        = (double *) calloc(tot_fr, sizeof(double));
    ctx.act_illum     = (double *) calloc(m_out->nact, sizeof(double));
    ctx.act_gain_base = (double *) calloc(m_out->nact, sizeof(double));
    ctx.pup_gauge_w   = (double *) calloc((size_t) np * np, sizeof(double));

    int nth = cfg->nthreads;
#ifdef _OPENMP
    if (nth <= 0)
    {
        nth = omp_get_max_threads();
    }
#else
    nth = 1;
#endif
    if (nth < 1) nth = 1;
    if (nth > (int) tot_fr) nth = (int) tot_fr;
    if (nth > 8) nth = 8;
    ctx.nthreads = nth;
    ctx.ws_thr   = (dmpsf_mft_ws_t *) calloc((size_t) nth, sizeof(dmpsf_mft_ws_t));
    ctx.grad_thr = (dmpsf_grad_t *) calloc((size_t) nth, sizeof(dmpsf_grad_t));
    ctx.pred_thr = (double **) calloc((size_t) nth, sizeof(double *));

    const size_t npix_c = (size_t) camx * (size_t) camy;
    int alloc_ok = (ctx.frame_sess && ctx.frame_local && ctx.pix_weights && ctx.flux_est &&
                    ctx.bg_est && ctx.act_illum && ctx.act_gain_base && ctx.pup_gauge_w &&
                    ctx.ws_thr && ctx.grad_thr && ctx.pred_thr);
    for (int t = 0; alloc_ok && t < nth; t++)
    {
        if (dmpsf_mft_ws_alloc(&ctx.ws_thr[t], np, camx, camy, nlambda, m_out->nact) != 0 ||
            dmpsf_grad_alloc(&ctx.grad_thr[t], np, m_out->nact) != 0)
        {
            alloc_ok = 0;
        }
        ctx.pred_thr[t] = (double *) dmpsf_aligned_calloc(npix_c, sizeof(double));
        if (!ctx.pred_thr[t]) alloc_ok = 0;
    }

    /* Build Poisson/read-noise inverse-variance pixel weights per frame */
    uint32_t fidx = 0;
    double   dn   = 0.0;
    for (uint32_t s = 0; alloc_ok && s < nsess; s++)
    {
        for (uint32_t k = 0; k < sessions[s].nframes; k++)
        {
            ctx.frame_sess[fidx]  = s;
            ctx.frame_local[fidx] = k;
            float *wbuf = (float *) malloc(npix_c * sizeof(float));
            if (!wbuf)
            {
                alloc_ok = 0;
                break;
            }
            const float *psf = sessions[s].psf_cube + (size_t) k * npix_c;
            const float *var = (sessions[s].psf_var != NULL)
                                   ? (sessions[s].psf_var + (size_t) k * npix_c)
                                   : NULL;
            const double bg_k = dmpsf_estimate_frame_bg(psf, camx, camy);
            double       peak = 0.0;
            for (size_t i = 0; i < npix_c; i++)
            {
                const double sig = (double) psf[i] - bg_k;
                if (sig > peak)
                {
                    peak = sig;
                }
            }
            if (var != NULL)
            {
                /* Empirical-Bayes Poisson slope alpha = Var / Signal on bright pixels (fixes units) */
                double sv = 0.0, ss = 0.0;
                const double bthr = 0.05 * peak;
                for (size_t i = 0; i < npix_c; i++)
                {
                    const double sig = (double) psf[i] - bg_k;
                    if (sig > bthr && var[i] > 0.0f)
                    {
                        sv += (double) var[i];
                        ss += sig;
                    }
                }
                const double alpha_p = (ss > 1.0e-12 && sv > 0.0) ? (sv / ss) : 1.0;
                const double v_floor = fmax(1.0e-12, 0.004 * alpha_p * fmax(peak, 1.0e-6));
                for (size_t i = 0; i < npix_c; i++)
                {
                    const double sig  = fmax((double) psf[i] - bg_k, 0.0);
                    const double vp   = (var[i] > 0.0f) ? (double) var[i] : (alpha_p * sig);
                    const double sig2 = 0.5 * (vp + alpha_p * sig) + v_floor;
                    const double wi   = 1.0 / sig2;
                    wbuf[i]           = (float) wi;
                    dn               += wi * sig * sig;
                }
            }
            else
            {
                const double floor_v = fmax(1.0e-6, 0.004 * peak);
                for (size_t i = 0; i < npix_c; i++)
                {
                    const double sig  = fmax((double) psf[i] - bg_k, 0.0);
                    const double sig2 = floor_v + sig;
                    const double wi   = 1.0 / sig2;
                    wbuf[i]           = (float) wi;
                    dn               += wi * sig * sig;
                }
            }
            ctx.pix_weights[fidx] = wbuf;
            fidx++;
        }
    }

    if (!alloc_ok)
    {
        for (uint32_t f = 0; f < tot_fr; f++) free(ctx.pix_weights ? ctx.pix_weights[f] : NULL);
        for (int t = 0; t < nth; t++)
        {
            if (ctx.ws_thr) dmpsf_mft_ws_free(&ctx.ws_thr[t]);
            if (ctx.grad_thr) dmpsf_grad_free(&ctx.grad_thr[t]);
            if (ctx.pred_thr) free(ctx.pred_thr[t]);
        }
        free(ctx.frame_sess); free(ctx.frame_local); free(ctx.pix_weights);
        free(ctx.flux_est); free(ctx.bg_est); free(ctx.act_illum); free(ctx.act_gain_base); free(ctx.pup_gauge_w);
        free(ctx.ws_thr); free(ctx.grad_thr); free(ctx.pred_thr);
        dmpsf_stencil_free(&st);
        free(prior.gain_prev);
        free(prior.gain_err_prev);
        dmpsf_model_free(m_out);
        return -6;
    }

    ctx.data_norm = fmax(dn, 1.0e-12);
    double sum_a2 = 0.0;
    for (size_t i = 0; i < (size_t) np * np; i++)
    {
        sum_a2 += m_out->pup_amp[i] * m_out->pup_amp[i];
    }
    ctx.pup_norm_ref = fmax(sum_a2, 1.0);
    memcpy(ctx.act_gain_base, m_out->act_gain, m_out->nact * sizeof(double));
    ctx.gamma_ref = (*had_prev_out && prev_stats_out->gamma_dc > 0.0)
                        ? prev_stats_out->gamma_dc
                        : boot.gamma_init;

    const int it_3b = (cfg->max_iter_3b > 0) ? cfg->max_iter_3b : 60;
    const int it_4  = (cfg->max_iter_4 > 0)  ? cfg->max_iter_4  : 80;

    for (size_t i = 0; i < (size_t) np * np; i++)
    {
        ctx.pup_gauge_w[i] = m_out->pup_amp[i] * m_out->pup_amp[i];
    }
    const double n_pup_eff = fmax(ctx.pup_norm_ref, 16.0);
    const double n_act_eff = fmax(0.5 * (double) m_out->nact, 4.0);

    double final_dl = 0.0;

    /* Stage 3A: Fast vortex-free pupil carve-out + smooth NCPA warmup */
    if (!(*had_prev_out))
    {
        /* 3A-1: Pupil amplitude ONLY (opd0 = 0) -> carves outer rim, obscuration & spiders cleanly */
        dmpsf_pack_layout_t L3a_p;
        dmpsf_layout_init(&L3a_p, m_out, nsess, n_pup_eff, n_act_eff, 0, 0, 0, 0, 0, 1, 0);
        final_dl = dmpsf_run_lbfgs(&L3a_p, &ctx, 18, 1.0e-5, "Stage3A-pup", cfg->verbose);

        /* Normalize recovered pupil peak to ~1.0 and refresh pup_norm_ref & gauge weights */
        double a_max = 0.0;
        for (size_t i = 0; i < (size_t) np * np; i++)
        {
            if (m_out->pup_amp[i] < 0.0) m_out->pup_amp[i] = 0.0;
            if (m_out->pup_amp[i] > a_max) a_max = m_out->pup_amp[i];
        }
        if (a_max > 0.1)
        {
            const double inv_a = 1.0 / a_max;
            double       sa2   = 0.0;
            for (size_t i = 0; i < (size_t) np * np; i++)
            {
                m_out->pup_amp[i] *= inv_a;
                ctx.pup_gauge_w[i] = m_out->pup_amp[i] * m_out->pup_amp[i];
                sa2               += ctx.pup_gauge_w[i];
            }
            ctx.pup_norm_ref = fmax(sa2, 16.0);
        }

        /* 3A-2: Smooth static NCPA ONLY (strong smoothness avoids topological 2pi vortices) */
        const double saved_opd_reg = ctx.reg_opd_smooth;
        ctx.reg_opd_smooth         = 0.25;
        dmpsf_pack_layout_t L3a_o;
        dmpsf_layout_init(&L3a_o, m_out, nsess, ctx.pup_norm_ref, n_act_eff, 0, 0, 0, 0, 0, 0, 1);
        final_dl = dmpsf_run_lbfgs(&L3a_o, &ctx, 18, 1.0e-5, "Stage3A-opd", cfg->verbose);
        ctx.reg_opd_smooth = saved_opd_reg;
    }

    /* Stage 3B: Joint global warmup (s0, M, rc, IF, global_gain, [k_nl], pup_amp, opd0) */
    {
        memcpy(ctx.act_gain_base, m_out->act_gain, m_out->nact * sizeof(double));
        dmpsf_pack_layout_t L3b;
        dmpsf_layout_init(&L3b, m_out, nsess, ctx.pup_norm_ref, n_act_eff,
                          1, 1, cfg->fit_nonlin, 1, 0, 1, 1);
        const int n3b = cfg->fit_per_act ? ((*had_prev_out) ? 15 : 25) : it_3b;
        final_dl = dmpsf_run_lbfgs(&L3b, &ctx, n3b, 1.0e-7, "Stage3B-global", cfg->verbose);
        for (size_t i = 0; i < (size_t) np * np; i++)
        {
            ctx.pup_gauge_w[i] = m_out->pup_amp[i] * m_out->pup_amp[i];
        }
    }

    /* Update actuator illumination & reference gain before unlocking 2D per-actuator map */
    dmpsf_update_act_illum(&ctx);
    {
        double gs = 0.0, ws = 0.0;
        for (uint32_t a = 0; a < m_out->nact; a++)
        {
            gs += ctx.act_illum[a] * m_out->act_gain[a];
            ws += ctx.act_illum[a];
        }
        if (ws > 1.0e-12)
        {
            ctx.gamma_ref = gs / ws;
        }
    }

    /* Stage 4: Full simultaneous joint optimization of ALL parameters + final scalar polish */
    if (cfg->fit_per_act)
    {
        dmpsf_pack_layout_t L4j;
        dmpsf_layout_init(&L4j, m_out, nsess, ctx.pup_norm_ref, n_act_eff,
                          1, 1, cfg->fit_nonlin, 0, 1, 1, 1);
        final_dl = dmpsf_run_lbfgs(&L4j, &ctx, it_4 + 40, 1.0e-8, "Stage4-joint", cfg->verbose);

        /* Exact analytical gauge projection: absorb any residual opd0 tip-tilt into s0 */
        {
            const double cp = 0.5 * (double) (np - 1u);
            double sw = 0.0, sp = 0.0, sx = 0.0, sy = 0.0, sqx2 = 0.0, sqy2 = 0.0;
            for (uint32_t iy = 0; iy < np; iy++)
            {
                const double qy = (double) iy - cp;
                for (uint32_t ix = 0; ix < np; ix++)
                {
                    const size_t p  = (size_t) iy * np + ix;
                    const double w  = m_out->pup_amp[p] * m_out->pup_amp[p];
                    const double qx = (double) ix - cp;
                    sw   += w;
                    sp   += w * m_out->opd0[p];
                    sx   += w * qx * m_out->opd0[p];
                    sy   += w * qy * m_out->opd0[p];
                    sqx2 += w * qx * qx;
                    sqy2 += w * qy * qy;
                }
            }
            if (sw > 1.0e-8 && sqx2 > 1.0e-8 && sqy2 > 1.0e-8)
            {
                const double mp = sp / sw;
                const double mx = sx / sqx2;
                const double my = sy / sqy2;
                for (uint32_t iy = 0; iy < np; iy++)
                {
                    const double qy = (double) iy - cp;
                    for (uint32_t ix = 0; ix < np; ix++)
                    {
                        const size_t p = (size_t) iy * np + ix;
                        const double qx = (double) ix - cp;
                        m_out->opd0[p] -= (mp + mx * qx + my * qy);
                    }
                }
                const double sfac = m_out->dm_sign / (m_out->lambda_um * m_out->eta0);
                m_out->s0_x      += sfac * mx;
                m_out->s0_y      += sfac * my;
            }
        }

        /* Final pure-scalar polish at converged pupil, NCPA & per-actuator gains */
        dmpsf_pack_layout_t L4s;
        dmpsf_layout_init(&L4s, m_out, nsess, ctx.pup_norm_ref, n_act_eff,
                          1, 1, cfg->fit_nonlin, 0, 0, 0, 0);
        final_dl = dmpsf_run_lbfgs(&L4s, &ctx, 20, 1.0e-9, "Stage4-scalar", cfg->verbose);
        dmpsf_update_act_illum(&ctx);
    }

    /* Stage 5: Final QA metrics & Cramér-Rao Fisher error bars */
    stats_out->nrmse = sqrt(fmax(2.0 * final_dl, 0.0));
    dmpsf_compute_fisher_errors(&ctx, stats_out);

    /* Extract effective IF coupling along X/Y axes and FWHM */
    double h0 = 0.0, hx1 = 0.0, hy1 = 0.0, d0 = 0.0;
    dmpsf_if_eval(&m_out->ifp, 0.0, 0.0, &h0, &d0, &d0);
    dmpsf_if_eval(&m_out->ifp, 1.0, 0.0, &hx1, &d0, &d0);
    dmpsf_if_eval(&m_out->ifp, 0.0, 1.0, &hy1, &d0, &d0);
    stats_out->if_cx = (h0 > 1.0e-12) ? (hx1 / h0) : 0.0;
    stats_out->if_cy = (h0 > 1.0e-12) ? (hy1 / h0) : 0.0;
    /* Radial FWHM via simple bisection along x-axis */
    double lo = 0.0, hi = 2.5;
    for (int it = 0; it < 24; it++)
    {
        const double mid = 0.5 * (lo + hi);
        double       hm = 0.0;
        dmpsf_if_eval(&m_out->ifp, mid, 0.0, &hm, &d0, &d0);
        if (hm > 0.5 * h0) lo = mid; else hi = mid;
    }
    stats_out->if_fwhm = 2.0 * 0.5 * (lo + hi);

    /* Record telemetry directory manifest */
    stats_out->n_tlm_dirs = (nsess <= DMPSF_MAX_SESS) ? nsess : DMPSF_MAX_SESS;
    for (uint32_t s = 0; s < stats_out->n_tlm_dirs; s++)
    {
        snprintf(stats_out->tlm_dirs[s], sizeof(stats_out->tlm_dirs[s]), "%s", sessions[s].dir);
    }

    /* Cleanup */
    for (uint32_t f = 0; f < tot_fr; f++) free(ctx.pix_weights[f]);
    for (int t = 0; t < nth; t++)
    {
        dmpsf_mft_ws_free(&ctx.ws_thr[t]);
        dmpsf_grad_free(&ctx.grad_thr[t]);
        free(ctx.pred_thr[t]);
    }
    free(ctx.frame_sess); free(ctx.frame_local); free(ctx.pix_weights);
    free(ctx.flux_est); free(ctx.bg_est); free(ctx.act_illum); free(ctx.act_gain_base); free(ctx.pup_gauge_w);
    free(ctx.ws_thr); free(ctx.grad_thr); free(ctx.pred_thr);
    dmpsf_stencil_free(&st);
    free(prior.gain_prev);
    free(prior.gain_err_prev);
    return 0;
}

#ifdef __cplusplus
}
#endif

#endif /* DMPSF_SOLVER_H */
