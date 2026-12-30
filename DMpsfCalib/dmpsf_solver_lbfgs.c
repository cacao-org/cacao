// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

// MILK_CMAKE_REQUEST_BLAS
// MILK_CMAKE_MANDATE_LAPACKE
// MILK_CMAKE_REQUEST_CFITSIO

/**
 * @file    dmpsf_solver_lbfgs.c
 * @brief   Pure-C L-BFGS optimizer (m=10, Armijo backtracking) and 16-color Gauss-Newton Fisher errors
 */

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "milk_blas_lapacke.h"
#include "internal/dmpsf_solver.h"

#ifndef M_PI
#    define M_PI 3.14159265358979323846
#endif

double dmpsf_run_lbfgs(
    const dmpsf_pack_layout_t *L,
    dmpsf_opt_ctx_t           *ctx,
    int                        max_iter,
    double                     tol_rel,
    const char                *label,
    int                        verbose)
{
    const int n      = L->nvars;
    const int m_hist = 10;
    if (n <= 0 || max_iter <= 0)
    {
        return 0.0;
    }

    double *z     = (double *) calloc((size_t) n, sizeof(double));
    double *z_try = (double *) calloc((size_t) n, sizeof(double));
    double *g     = (double *) calloc((size_t) n, sizeof(double));
    double *g_try = (double *) calloc((size_t) n, sizeof(double));
    double *d     = (double *) calloc((size_t) n, sizeof(double));
    double *q     = (double *) calloc((size_t) n, sizeof(double));
    double *S     = (double *) calloc((size_t) m_hist * (size_t) n, sizeof(double));
    double *Y     = (double *) calloc((size_t) m_hist * (size_t) n, sizeof(double));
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
        double step   = 1.0;
        double f_new  = f;
        double dl_new = data_l;
        int    accept = 0;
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

/**
 * @brief Compute physical 1-sigma Cramér-Rao uncertainties on act_gain, M, and s0.
 *
 * Uses 16 deterministic color classes (stride 4x4 on DM actuator grid -> disjoint 6x6 stencils)
 * to evaluate the Gauss-Newton Fisher diagonal H_mm = sum (1/sigma^2) (dI / dg_m)^2 in O(16)
 * tangent-adjoint MFT passes regardless of DM size.
 */
void dmpsf_compute_fisher_errors(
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
    double *H_act  = (double *) calloc(nact, sizeof(double));
    double *d_opd  = (double *) dmpsf_aligned_calloc(npix_p, sizeof(double));
    double *de_pup = (double *) dmpsf_aligned_calloc(npix_p * 2u, sizeof(double));
    double *de_cam = (double *) dmpsf_aligned_calloc(npix_c * 2u, sizeof(double));
    double *d_int  = (double *) dmpsf_aligned_calloc(npix_c, sizeof(double));
    double *z_vec  = (double *) calloc(nact, sizeof(double));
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
    double      *illum_g = (double *) calloc(nact, sizeof(double));
    double      *illum_e = (double *) calloc(nact, sizeof(double));
    uint32_t     n_il    = 0;
    const double e_thr   = 0.05 * fmax(ctx->act_illum_max, 1.0e-12);

    for (uint32_t a = 0; a < nact; a++)
    {
        const double h     = (H_act[a] > 1.0e-12) ? H_act[a] : 0.0;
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
        double   v = illum_g[i];
        uint32_t j = i;
        while (j > 0 && illum_g[j - 1] > v) { illum_g[j] = illum_g[j - 1]; j--; }
        illum_g[j] = v;

        double ve = illum_e[i];
        j         = i;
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
    const double det   = fabs(m->M[0] * m->M[3] - m->M[1] * m->M[2]);
    const double s_M   = sqrt(fmax(det, 1.0));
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
