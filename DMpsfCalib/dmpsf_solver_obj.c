// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

// MILK_CMAKE_REQUEST_BLAS
// MILK_CMAKE_MANDATE_LAPACKE
// MILK_CMAKE_REQUEST_CFITSIO

/**
 * @file    dmpsf_solver_obj.c
 * @brief   L-BFGS parameter packing, curvature scaling, and OpenMP + VarPro objective/gradient
 */

#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#ifdef _OPENMP
#    include <omp.h>
#endif

#include "milk_blas_lapacke.h"
#include "internal/dmpsf_solver.h"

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

void dmpsf_pack_from_model(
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

void dmpsf_unpack_to_model(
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
        m->rc_x       = z[L->off_rc + 0] * DMPSF_SC_RC;
        m->rc_y       = z[L->off_rc + 1] * DMPSF_SC_RC;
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

double dmpsf_eval_objective(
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
            const double mp = s_p / sw;
            const double mx = (sqx2 > 1.0e-8) ? (s_x / sqx2) : 0.0;
            const double my = (sqy2 > 1.0e-8) ? (s_y / sqy2) : 0.0;
            const double lg = ctx->reg_gauge;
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
