// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

// MILK_CMAKE_REQUEST_BLAS
// MILK_CMAKE_MANDATE_LAPACKE
// MILK_CMAKE_REQUEST_CFITSIO

/**
 * @file    dmpsf_solver.c
 * @brief   Top-level Phase-1 joint calibration driver (bootstrap/warm-start, staged L-BFGS, QA)
 */

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef _OPENMP
#    include <omp.h>
#endif

#include "milk_blas_lapacke.h"
#include "internal/dmpsf_solver.h"

void dmpsf_update_act_illum(dmpsf_opt_ctx_t *ctx)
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

int dmpsf_solve_phase1(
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
        double       npsum = 0.0;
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
        const double cp   = 0.5 * (double) (np - 1u);
        const double r_px = 0.5 * boot.est_pup_diam_act * (double) os_per_act;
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
    ctx.tot_frames    = tot_fr;
    ctx.frame_sess    = (uint32_t *) calloc(tot_fr, sizeof(uint32_t));
    ctx.frame_local   = (uint32_t *) calloc(tot_fr, sizeof(uint32_t));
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
            float *wbuf           = (float *) malloc(npix_c * sizeof(float));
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
                double       sv   = 0.0, ss = 0.0;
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
        final_dl           = dmpsf_run_lbfgs(&L3a_o, &ctx, 18, 1.0e-5, "Stage3A-opd", cfg->verbose);
        ctx.reg_opd_smooth = saved_opd_reg;
    }

    /* Stage 3B: Joint global warmup (s0, M, rc, IF, global_gain, [k_nl], pup_amp, opd0) */
    {
        memcpy(ctx.act_gain_base, m_out->act_gain, m_out->nact * sizeof(double));
        dmpsf_pack_layout_t L3b;
        dmpsf_layout_init(&L3b, m_out, nsess, ctx.pup_norm_ref, n_act_eff,
                          1, 1, cfg->fit_nonlin, 1, 0, 1, 1);
        const int n3b = cfg->fit_per_act ? ((*had_prev_out) ? 15 : 25) : it_3b;
        final_dl      = dmpsf_run_lbfgs(&L3b, &ctx, n3b, 1.0e-7, "Stage3B-global", cfg->verbose);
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
                        const size_t p  = (size_t) iy * np + ix;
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
        double       hm  = 0.0;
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
