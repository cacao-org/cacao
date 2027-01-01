// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    eofpf_trans_solver.c
 * @brief   Block-free [Self, Dx, Dy] (+ optional N_lo low-order core) unified
 *          difference-basis predictive filter solver, extended-memory / multi-regime
 *          Gram library, strictly OOS evaluation, and regime tables for cacaopc-mkEOFPF
 *          (compiled with -fno-finite-math-only).
 */

// MILK_CMAKE_MANDATE_LAPACKE
// MILK_CMAKE_REQUEST_BLAS

#ifdef _OPENMP
#    include <omp.h>
#endif
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "milk_blas_lapacke.h"

#include "AOloopControl_PredictiveControl/eofpf_trans.h"

/* ---------------------------------------------------------------------------
 * Workspace & Gram Lifecycle
 * --------------------------------------------------------------------------- */

void eofpf_trans_ws_free(EOFPF_TRANS_WS *tws)
{
    if (tws == NULL)
    {
        return;
    }
    free(tws->w_lo_stage);
    free(tws->hist_gy);
    free(tws->hist_gx);
    memset(tws, 0, sizeof(*tws));
}

int eofpf_trans_ws_alloc(EOFPF_TRANS_WS *tws,
                         uint32_t        cap_train,
                         uint32_t        NBmode,
                         uint32_t        eff_modes,
                         uint32_t        P,
                         uint32_t        n_lo)
{
    eofpf_trans_ws_free(tws);
    if (cap_train == 0u || NBmode == 0u || P == 0u)
    {
        return -1;
    }
    if (n_lo > EOFPF_TRANS_MAX_NLO)
    {
        n_lo = EOFPF_TRANS_MAX_NLO;
    }
    if (n_lo > eff_modes)
    {
        n_lo = eff_modes;
    }
    if (n_lo < 2u)
    {
        n_lo = 0u;
    }

    tws->cap_train  = cap_train;
    tws->NBmode     = NBmode;
    tws->eff_modes  = eff_modes;
    tws->P          = P;
    tws->n_lo       = n_lo;
    tws->hist_gx    = (float *) calloc((size_t) cap_train * NBmode, sizeof(float));
    tws->hist_gy    = (float *) calloc((size_t) cap_train * NBmode, sizeof(float));
    tws->w_lo_stage = (n_lo > 0u)
                          ? (float *) calloc((size_t) n_lo * n_lo * P, sizeof(float))
                          : NULL;
    if (!tws->hist_gx || !tws->hist_gy || (n_lo > 0u && !tws->w_lo_stage))
    {
        eofpf_trans_ws_free(tws);
        return -1;
    }
    return 0;
}

void eofpf_trans_gram_free(EOFPF_TRANS_GRAM *tg)
{
    if (tg == NULL)
    {
        return;
    }
    for (uint32_t k = 0; k < EOFPF_REG_MAX_K; k++)
    {
        free(tg->G[k]);
        free(tg->R[k]);
        free(tg->G_lo[k]);
        free(tg->R_lo[k]);
        free(tg->G_lg[k]);
    }
    memset(tg, 0, sizeof(*tg));
}

int eofpf_trans_gram_init(EOFPF_TRANS_GRAM *tg,
                          uint32_t          eff_modes,
                          uint32_t          P,
                          uint32_t          n_lo,
                          uint32_t          k_max)
{
    eofpf_trans_gram_free(tg);
    if (eff_modes == 0u || P == 0u)
    {
        return -1;
    }
    if (k_max < 1u)
    {
        k_max = 1u;
    }
    if (k_max > EOFPF_REG_MAX_K)
    {
        k_max = EOFPF_REG_MAX_K;
    }
    if (n_lo > EOFPF_TRANS_MAX_NLO)
    {
        n_lo = EOFPF_TRANS_MAX_NLO;
    }
    if (n_lo > eff_modes)
    {
        n_lo = eff_modes;
    }
    if (n_lo < 2u)
    {
        n_lo = 0u;
    }

    uint32_t D_m  = 3u * P;
    uint32_t D_lo = n_lo * P;
    tg->eff_modes = eff_modes;
    tg->P         = P;
    tg->D_m       = D_m;
    tg->n_lo      = n_lo;
    tg->k_max     = k_max;
    for (int i = 0; i < EOFPF_REG_DIM; i++)
    {
        tg->desc_scale[i] = 1.0;
    }

    size_t g_sz  = (size_t) eff_modes * D_m * D_m;
    size_t r_sz  = (size_t) eff_modes * D_m;
    size_t gl_sz = (size_t) D_lo * D_lo;
    size_t rl_sz = (size_t) D_lo * n_lo;
    size_t lg_sz = (size_t) n_lo * D_lo * (2u * P);

    for (uint32_t k = 0; k < k_max; k++)
    {
        tg->G[k] = (double *) calloc(g_sz, sizeof(double));
        tg->R[k] = (double *) calloc(r_sz, sizeof(double));
        if (!tg->G[k] || !tg->R[k])
        {
            eofpf_trans_gram_free(tg);
            return -1;
        }
        if (n_lo > 0u)
        {
            tg->G_lo[k] = (double *) calloc(gl_sz, sizeof(double));
            tg->R_lo[k] = (double *) calloc(rl_sz, sizeof(double));
            tg->G_lg[k] = (double *) calloc(lg_sz, sizeof(double));
            if (!tg->G_lo[k] || !tg->R_lo[k] || !tg->G_lg[k])
            {
                eofpf_trans_gram_free(tg);
                return -1;
            }
        }
    }
    return 0;
}

void eofpf_trans_gram_set_scales(EOFPF_TRANS_GRAM *tg, const double scales[EOFPF_REG_DIM])
{
    if (tg == NULL || scales == NULL)
    {
        return;
    }
    for (int i = 0; i < EOFPF_REG_DIM; i++)
    {
        tg->desc_scale[i] = (isfinite(scales[i]) && scales[i] > 0.0) ? scales[i] : 1.0;
    }
}

void eofpf_trans_gram_discount_all(EOFPF_TRANS_GRAM *tg, double factor)
{
    if (tg == NULL || factor >= 0.999999)
    {
        return;
    }
    if (factor < 0.0)
    {
        factor = 0.0;
    }
    size_t g_sz  = (size_t) tg->eff_modes * tg->D_m * tg->D_m;
    size_t r_sz  = (size_t) tg->eff_modes * tg->D_m;
    size_t D_lo  = (size_t) tg->n_lo * tg->P;
    size_t gl_sz = D_lo * D_lo;
    size_t rl_sz = D_lo * tg->n_lo;
    size_t lg_sz = (size_t) tg->n_lo * D_lo * (2u * tg->P);

    for (uint32_t k = 0; k < tg->k_used; k++)
    {
        tg->w_eff[k]    *= factor;
        tg->y2_sum[k]   *= factor;
        tg->zoh2_sum[k] *= factor;
        double *gk       = tg->G[k];
        double *rk       = tg->R[k];
#pragma omp parallel for schedule(static) if (g_sz > 65536)
        for (size_t i = 0; i < g_sz; i++)
        {
            gk[i] *= factor;
        }
        for (size_t i = 0; i < r_sz; i++)
        {
            rk[i] *= factor;
        }
        if (tg->n_lo > 0u)
        {
            for (size_t i = 0; i < gl_sz; i++)
            {
                tg->G_lo[k][i] *= factor;
            }
            for (size_t i = 0; i < rl_sz; i++)
            {
                tg->R_lo[k][i] *= factor;
            }
            for (size_t i = 0; i < lg_sz; i++)
            {
                tg->G_lg[k][i] *= factor;
            }
        }
    }
}

/* ---------------------------------------------------------------------------
 * Regime Anchor Selection & Kernel Blending
 * --------------------------------------------------------------------------- */

static double tg_desc_dist2_scaled(const EOFPF_TRANS_GRAM *tg,
                                   const double            a[EOFPF_REG_DIM],
                                   const double            b[EOFPF_REG_DIM])
{
    double d2 = 0.0;
    for (int i = 0; i < EOFPF_REG_DIM; i++)
    {
        double sc = (tg->desc_scale[i] > 0.0) ? tg->desc_scale[i] : 1.0;
        double dq = sc * (a[i] - b[i]);
        d2       += dq * dq;
    }
    return d2;
}

static void tg_compact_drop(EOFPF_TRANS_GRAM *tg, uint32_t drop_k)
{
    if (drop_k >= tg->k_used || tg->k_used == 0u)
    {
        return;
    }
    double *g_free  = tg->G[drop_k];
    double *r_free  = tg->R[drop_k];
    double *gl_free = tg->G_lo[drop_k];
    double *rl_free = tg->R_lo[drop_k];
    double *lg_free = tg->G_lg[drop_k];
    uint32_t last   = tg->k_used - 1u;

    for (uint32_t k = drop_k; k < last; k++)
    {
        tg->G[k]           = tg->G[k + 1u];
        tg->R[k]           = tg->R[k + 1u];
        tg->G_lo[k]        = tg->G_lo[k + 1u];
        tg->R_lo[k]        = tg->R_lo[k + 1u];
        tg->G_lg[k]        = tg->G_lg[k + 1u];
        tg->w_eff[k]       = tg->w_eff[k + 1u];
        tg->y2_sum[k]      = tg->y2_sum[k + 1u];
        tg->zoh2_sum[k]    = tg->zoh2_sum[k + 1u];
        tg->cum_frames[k]  = tg->cum_frames[k + 1u];
        tg->n_assigns[k]   = tg->n_assigns[k + 1u];
        tg->first_frame[k] = tg->first_frame[k + 1u];
        tg->last_visit[k]  = tg->last_visit[k + 1u];
        tg->desc_mode[k]   = tg->desc_mode[k + 1u];
        memcpy(tg->desc[k], tg->desc[k + 1u], sizeof(double) * EOFPF_REG_DIM);
    }

    size_t g_sz  = (size_t) tg->eff_modes * tg->D_m * tg->D_m;
    size_t r_sz  = (size_t) tg->eff_modes * tg->D_m;
    size_t D_lo  = (size_t) tg->n_lo * tg->P;
    size_t gl_sz = D_lo * D_lo;
    size_t rl_sz = D_lo * tg->n_lo;
    size_t lg_sz = (size_t) tg->n_lo * D_lo * (2u * tg->P);

    tg->G[last]    = g_free;
    tg->R[last]    = r_free;
    tg->G_lo[last] = gl_free;
    tg->R_lo[last] = rl_free;
    tg->G_lg[last] = lg_free;
    memset(tg->G[last], 0, sizeof(double) * g_sz);
    memset(tg->R[last], 0, sizeof(double) * r_sz);
    if (tg->n_lo > 0u)
    {
        memset(tg->G_lo[last], 0, sizeof(double) * gl_sz);
        memset(tg->R_lo[last], 0, sizeof(double) * rl_sz);
        memset(tg->G_lg[last], 0, sizeof(double) * lg_sz);
    }
    tg->w_eff[last]       = 0.0;
    tg->y2_sum[last]      = 0.0;
    tg->zoh2_sum[last]    = 0.0;
    tg->cum_frames[last]  = 0u;
    tg->n_assigns[last]   = 0u;
    tg->first_frame[last] = 0u;
    tg->last_visit[last]  = 0u;
    tg->desc_mode[last]   = 0u;
    memset(tg->desc[last], 0, sizeof(double) * EOFPF_REG_DIM);

    tg->k_used--;
    if (tg->cur_k == drop_k)
    {
        tg->cur_k = (tg->k_used > 0u) ? (tg->k_used - 1u) : 0u;
    }
    else if (tg->cur_k > drop_k)
    {
        tg->cur_k--;
    }
}

static uint32_t tg_select_anchor_mode(EOFPF_TRANS_GRAM *tg,
                                      const double      desc_now[EOFPF_REG_DIM],
                                      double            rlim,
                                      uint8_t           cur_mode)
{
    if (tg->k_max <= 1u || tg->k_used == 0u)
    {
        if (tg->k_used == 0u || tg->desc_mode[0] != cur_mode)
        {
            tg->k_used       = 1u;
            tg->desc_mode[0] = cur_mode;
            memcpy(tg->desc[0], desc_now, sizeof(double) * EOFPF_REG_DIM);
        }
        tg->cur_k         = 0u;
        tg->last_visit[0] = ++tg->visit_seq;
        return 0u;
    }

    int32_t best_k  = -1;
    double  best_d2 = 1.0e30;
    for (uint32_t k = 0u; k < tg->k_used; k++)
    {
        if (tg->desc_mode[k] != cur_mode)
        {
            continue;
        }
        double d2 = tg_desc_dist2_scaled(tg, desc_now, tg->desc[k]);
        if (d2 < best_d2)
        {
            best_d2 = d2;
            best_k  = (int32_t) k;
        }
    }

    if (best_k < 0 || best_d2 > rlim * rlim)
    {
        if (tg->k_used >= tg->k_max && cur_mode >= 1u)
        {
            for (uint32_t k = 0u; k < tg->k_used; k++)
            {
                if (tg->desc_mode[k] == 0u)
                {
                    tg_compact_drop(tg, k);
                    break;
                }
            }
        }
        if (tg->k_used < tg->k_max)
        {
            uint32_t nk        = tg->k_used++;
            tg->desc_mode[nk]  = cur_mode;
            memcpy(tg->desc[nk], desc_now, sizeof(double) * EOFPF_REG_DIM);
            tg->cur_k          = nk;
            tg->last_visit[nk] = ++tg->visit_seq;
            return nk;
        }
        if (best_k < 0)
        {
            tg->desc_mode[0]  = cur_mode;
            memcpy(tg->desc[0], desc_now, sizeof(double) * EOFPF_REG_DIM);
            tg->cur_k         = 0u;
            tg->last_visit[0] = ++tg->visit_seq;
            return 0u;
        }
    }

    uint32_t bk = (uint32_t) best_k;
    for (int i = 0; i < EOFPF_REG_DIM; i++)
    {
        tg->desc[bk][i] = 0.90 * tg->desc[bk][i] + 0.10 * desc_now[i];
    }
    tg->cur_k          = bk;
    tg->last_visit[bk] = ++tg->visit_seq;
    return bk;
}

static void tg_compute_weights(const EOFPF_TRANS_GRAM *tg,
                               const double            desc_now[EOFPF_REG_DIM],
                               double                  kappa,
                               double                  bw,
                               int                     apply_floor,
                               double                  wk_out[EOFPF_REG_MAX_K],
                               double                  share_out[EOFPF_REG_MAX_K],
                               double                 *w_emp_out,
                               double                 *w_tot_out)
{
    for (uint32_t k = 0; k < EOFPF_REG_MAX_K; k++)
    {
        if (wk_out != NULL)
        {
            wk_out[k] = 0.0;
        }
        if (share_out != NULL)
        {
            share_out[k] = 0.0;
        }
    }
    if (tg == NULL || tg->k_used == 0u)
    {
        if (w_emp_out != NULL)
        {
            *w_emp_out = 0.0;
        }
        if (w_tot_out != NULL)
        {
            *w_tot_out = 0.0;
        }
        return;
    }

    if (kappa < 0.0)
    {
        kappa = 0.0;
    }
    if (kappa > 1.0)
    {
        kappa = 1.0;
    }
    double inv_2bw2 = (bw > 1.0e-6) ? (0.5 / (bw * bw)) : 0.0;
    double wk_arr[EOFPF_REG_MAX_K];
    double w_raw     = 0.0;
    double w_sum_all = 0.0;

    for (uint32_t k = 0; k < tg->k_used; k++)
    {
        double we = (tg->w_eff[k] > 0.0) ? tg->w_eff[k] : 0.0;
        double wk = 1.0;
        if (tg->k_used > 1u && inv_2bw2 > 0.0)
        {
            double d2 = tg_desc_dist2_scaled(tg, desc_now, tg->desc[k]);
            wk        = kappa + (1.0 - kappa) * exp(-d2 * inv_2bw2);
        }
        wk_arr[k]  = wk;
        w_raw     += wk * we;
        w_sum_all += we;
    }

    if (apply_floor && tg->k_used > 1u)
    {
        double w_floor = fmin(0.25 * w_sum_all, 4.0 * (double) tg->D_m);
        if (w_raw < w_floor && w_sum_all > w_raw + 1.0e-9)
        {
            double alpha = (w_floor - w_raw) / (w_sum_all - w_raw);
            if (alpha > 1.0)
            {
                alpha = 1.0;
            }
            if (alpha > 0.0)
            {
                w_raw = 0.0;
                for (uint32_t k = 0; k < tg->k_used; k++)
                {
                    wk_arr[k] = (1.0 - alpha) * wk_arr[k] + alpha;
                    double we = (tg->w_eff[k] > 0.0) ? tg->w_eff[k] : 0.0;
                    w_raw    += wk_arr[k] * we;
                }
            }
        }
    }

    for (uint32_t k = 0; k < tg->k_used; k++)
    {
        if (wk_out != NULL)
        {
            wk_out[k] = wk_arr[k];
        }
        if (share_out != NULL && w_raw > 1.0e-12)
        {
            double we    = (tg->w_eff[k] > 0.0) ? tg->w_eff[k] : 0.0;
            share_out[k] = (wk_arr[k] * we) / w_raw;
        }
    }
    if (w_emp_out != NULL)
    {
        *w_emp_out = w_raw;
    }
    if (w_tot_out != NULL)
    {
        *w_tot_out = w_sum_all;
    }
}

/* ---------------------------------------------------------------------------
 * Incremental Chunk-Gram Ingestion
 * --------------------------------------------------------------------------- */

void eofpf_trans_ingest_chunk(const EOFPF_SOLVER_CFG *cfg,
                              const EOFPF_WORKSPACE  *ws,
                              const EOFPF_TRANS_WS   *tws,
                              EOFPF_TRANS_GRAM       *tg,
                              const float            *hist_x,
                              uint32_t                n_valid,
                              uint32_t                n_added,
                              const double            desc_now[EOFPF_REG_DIM],
                              uint8_t                 cur_desc_mode,
                              uint64_t                total_in_frames,
                              EOFPF_REG_TRACKER      *trk)
{
    if (!cfg->use_gram || tg == NULL || tws == NULL || n_added == 0u)
    {
        return;
    }

    uint32_t P         = cfg->P;
    uint32_t D_m       = tg->D_m;
    uint32_t NBmode    = cfg->NBmode;
    uint32_t eff_modes = (cfg->eff_modes < tg->eff_modes) ? cfg->eff_modes : tg->eff_modes;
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

    uint32_t anc = tg_select_anchor_mode(tg, desc_now, cfg->regime_rlim, cur_desc_mode);
    double   dec = (cfg->gram_halflife > 1.0)
                       ? pow(0.5, (double) n_chunk / cfg->gram_halflife)
                       : 1.0;
    if (tg->k_used > 1u && dec < 0.999999)
    {
        eofpf_trans_gram_discount_all(tg, dec);
    }
    double anc_dec = (tg->k_used > 1u) ? 1.0 : dec;

    const float *hist_fm = ws->hist_fm;
    const float *hist_gx = tws->hist_gx;
    const float *hist_gy = tws->hist_gy;
    double      *G_anc   = tg->G[anc];
    double      *R_anc   = tg->R[anc];

    double ch_y2   = 0.0;
    double ch_zoh2 = 0.0;
    size_t dm2     = (size_t) D_m * D_m;

#pragma omp parallel reduction(+ : ch_y2, ch_zoh2)
    {
        double *Xm = (double *) malloc(sizeof(double) * (size_t) n_chunk * D_m);
        double *ym = (double *) malloc(sizeof(double) * n_chunk);
        double *dG = (double *) malloc(sizeof(double) * dm2);
        double *dR = (double *) malloc(sizeof(double) * D_m);
        if (Xm && ym && dG && dR)
        {
#pragma omp for schedule(static)
            for (uint32_t m = 0; m < eff_modes; m++)
            {
                double my2 = 0.0;
                double mz2 = 0.0;
                for (uint32_t r = 0; r < n_chunk; r++)
                {
                    uint32_t tk = inc_t0 + r;
                    double   yv;
                    if (use_fx)
                    {
                        yv = (double) hist_fm[(size_t) tk * NBmode + m];
                    }
                    else
                    {
                        double y0 = (double) hist_fm[(size_t) (tk + lat_i) * NBmode + m];
                        double y1 = (double) hist_fm[(size_t) (tk + lat_i + 1u) * NBmode + m];
                        yv        = (1.0 - lat_a) * y0 + lat_a * y1;
                    }
                    double x0 = (double) hist_x[(size_t) tk * NBmode + m];
                    double dz = yv - x0;
                    ym[r]     = yv;
                    my2      += yv * yv;
                    mz2      += dz * dz;

                    double *xr = &Xm[(size_t) r * D_m];
                    for (uint32_t k = 0; k < P; k++)
                    {
                        size_t off     = (size_t) (tk - k) * NBmode + m;
                        xr[k]          = (double) hist_x[off];
                        xr[P + k]      = (double) hist_gx[off];
                        xr[2u * P + k] = (double) hist_gy[off];
                    }
                }
                ch_y2   += my2;
                ch_zoh2 += mz2;

                cblas_dsyrk(CblasRowMajor, CblasLower, CblasTrans, (int) D_m, (int) n_chunk, 1.0,
                            Xm, (int) D_m, 0.0, dG, (int) D_m);
                for (uint32_t i = 0; i < D_m; i++)
                {
                    for (uint32_t j = 0; j < i; j++)
                    {
                        dG[(size_t) j * D_m + i] = dG[(size_t) i * D_m + j];
                    }
                }
                cblas_dgemv(CblasRowMajor, CblasTrans, (int) n_chunk, (int) D_m, 1.0, Xm, (int) D_m,
                            ym, 1, 0.0, dR, 1);

                double *gm_dst = &G_anc[(size_t) m * dm2];
                double *rm_dst = &R_anc[(size_t) m * D_m];
                if (anc_dec < 0.999999)
                {
                    for (size_t i = 0; i < dm2; i++)
                    {
                        gm_dst[i] = anc_dec * gm_dst[i] + dG[i];
                    }
                    for (uint32_t i = 0; i < D_m; i++)
                    {
                        rm_dst[i] = anc_dec * rm_dst[i] + dR[i];
                    }
                }
                else
                {
                    for (size_t i = 0; i < dm2; i++)
                    {
                        gm_dst[i] += dG[i];
                    }
                    for (uint32_t i = 0; i < D_m; i++)
                    {
                        rm_dst[i] += dR[i];
                    }
                }
            }
        }
        free(dR);
        free(dG);
        free(ym);
        free(Xm);
    }

    /* Optional coupled low-order core Grams (channel-major j*P + k) */
    uint32_t n_lo = tg->n_lo;
    if (n_lo >= 2u && n_lo <= eff_modes)
    {
        uint32_t D_lo  = n_lo * P;
        uint32_t two_p = 2u * P;
        double  *X_lo  = (double *) malloc(sizeof(double) * (size_t) n_chunk * D_lo);
        double  *Y_lo  = (double *) malloc(sizeof(double) * (size_t) n_chunk * n_lo);
        double  *dG_lo = (double *) malloc(sizeof(double) * (size_t) D_lo * D_lo);
        double  *dR_lo = (double *) malloc(sizeof(double) * (size_t) D_lo * n_lo);
        double  *G_xy  = (double *) malloc(sizeof(double) * (size_t) n_chunk * two_p);
        double  *dG_lg = (double *) malloc(sizeof(double) * (size_t) D_lo * two_p);

        if (X_lo && Y_lo && dG_lo && dR_lo && G_xy && dG_lg)
        {
#pragma omp parallel for schedule(static)
            for (uint32_t r = 0; r < n_chunk; r++)
            {
                uint32_t tk = inc_t0 + r;
                double  *xr = &X_lo[(size_t) r * D_lo];
                double  *yr = &Y_lo[(size_t) r * n_lo];
                for (uint32_t j = 0; j < n_lo; j++)
                {
                    if (use_fx)
                    {
                        yr[j] = (double) hist_fm[(size_t) tk * NBmode + j];
                    }
                    else
                    {
                        double y0 = (double) hist_fm[(size_t) (tk + lat_i) * NBmode + j];
                        double y1 = (double) hist_fm[(size_t) (tk + lat_i + 1u) * NBmode + j];
                        yr[j]     = (1.0 - lat_a) * y0 + lat_a * y1;
                    }
                    double *xj = &xr[(size_t) j * P];
                    for (uint32_t k = 0; k < P; k++)
                    {
                        xj[k] = (double) hist_x[(size_t) (tk - k) * NBmode + j];
                    }
                }
            }

            cblas_dsyrk(CblasRowMajor, CblasLower, CblasTrans, (int) D_lo, (int) n_chunk, 1.0, X_lo,
                        (int) D_lo, 0.0, dG_lo, (int) D_lo);
            for (uint32_t i = 0; i < D_lo; i++)
            {
                for (uint32_t j = 0; j < i; j++)
                {
                    dG_lo[(size_t) j * D_lo + i] = dG_lo[(size_t) i * D_lo + j];
                }
            }
            cblas_dgemm(CblasRowMajor, CblasTrans, CblasNoTrans, (int) D_lo, (int) n_lo,
                        (int) n_chunk, 1.0, X_lo, (int) D_lo, Y_lo, (int) n_lo, 0.0, dR_lo,
                        (int) n_lo);

            size_t gl_sz = (size_t) D_lo * D_lo;
            size_t rl_sz = (size_t) D_lo * n_lo;
            for (size_t i = 0; i < gl_sz; i++)
            {
                tg->G_lo[anc][i] =
                    (anc_dec < 0.999999) ? (anc_dec * tg->G_lo[anc][i] + dG_lo[i])
                                         : (tg->G_lo[anc][i] + dG_lo[i]);
            }
            for (size_t i = 0; i < rl_sz; i++)
            {
                tg->R_lo[anc][i] =
                    (anc_dec < 0.999999) ? (anc_dec * tg->R_lo[anc][i] + dR_lo[i])
                                         : (tg->R_lo[anc][i] + dR_lo[i]);
            }

            size_t lg_stride = (size_t) D_lo * two_p;
            for (uint32_t m = 0; m < n_lo; m++)
            {
                for (uint32_t r = 0; r < n_chunk; r++)
                {
                    uint32_t tk = inc_t0 + r;
                    double  *gr = &G_xy[(size_t) r * two_p];
                    for (uint32_t k = 0; k < P; k++)
                    {
                        size_t off = (size_t) (tk - k) * NBmode + m;
                        gr[k]      = (double) hist_gx[off];
                        gr[P + k]  = (double) hist_gy[off];
                    }
                }
                cblas_dgemm(CblasRowMajor, CblasTrans, CblasNoTrans, (int) D_lo, (int) two_p,
                            (int) n_chunk, 1.0, X_lo, (int) D_lo, G_xy, (int) two_p, 0.0, dG_lg,
                            (int) two_p);
                double *dst = &tg->G_lg[anc][(size_t) m * lg_stride];
                if (anc_dec < 0.999999)
                {
                    for (size_t i = 0; i < lg_stride; i++)
                    {
                        dst[i] = anc_dec * dst[i] + dG_lg[i];
                    }
                }
                else
                {
                    for (size_t i = 0; i < lg_stride; i++)
                    {
                        dst[i] += dG_lg[i];
                    }
                }
            }
        }
        free(dG_lg);
        free(G_xy);
        free(dR_lo);
        free(dG_lo);
        free(Y_lo);
        free(X_lo);
    }

    tg->w_eff[anc]       = anc_dec * tg->w_eff[anc] + (double) n_chunk;
    tg->y2_sum[anc]      = anc_dec * tg->y2_sum[anc] + ch_y2;
    tg->zoh2_sum[anc]    = anc_dec * tg->zoh2_sum[anc] + ch_zoh2;
    tg->cum_frames[anc] += n_chunk;
    tg->n_assigns[anc]++;
    if (tg->n_assigns[anc] == 1u)
    {
        tg->first_frame[anc] = total_in_frames;
    }

    if (trk != NULL)
    {
        trk->total_g_rows  += n_chunk;
        trk->regime_k       = tg->k_used;
        trk->regime_cur_k   = (int32_t) tg->cur_k;
        trk->regime_eff_bw  = (float) cfg->regime_bw;
        trk->regime_best_mr = -1.0f;
        trk->regime_k5      = tg->k_used;
        if (trk->prev_reg_k != (int32_t) tg->cur_k)
        {
            trk->frames_in_reg = n_chunk;
        }
        else
        {
            trk->frames_in_reg += n_chunk;
        }
        trk->prev_reg_k = (int32_t) tg->cur_k;
    }
}

/* ---------------------------------------------------------------------------
 * Unified Multi-Channel Difference-Basis 1D Schur-Complement Solver
 * --------------------------------------------------------------------------- */

static void trans_unfold_nch(double        alpha_m,
                             const double *v_sol,
                             uint32_t      n_ch,
                             uint32_t      P,
                             double       *w_pos)
{
    uint32_t pm1 = P - 1u;
    for (uint32_t c = 0; c < n_ch; c++)
    {
        const double *vc = &v_sol[(size_t) c * pm1];
        double       *wc = &w_pos[(size_t) c * P];
        wc[0]            = (c == 0u) ? (alpha_m + vc[0]) : vc[0];
        for (uint32_t k = 1u; k < pm1; k++)
        {
            wc[k] = vc[k] - vc[k - 1u];
        }
        wc[pm1] = -vc[pm1 - 1u];
    }
}

/* Evaluate self-channel FIR frequency-response squared peaks over 16 Nyquist bins
 * w_k = k*pi/16 (k=1..16): overall max|F(e^iw)|^2 and high-freq (f >= fs/8, k>=4) peak. */
static void trans_self_freq_peaks(const double *w_self,
                                  uint32_t      P,
                                  double       *fmax2_out,
                                  double       *fhf2_out)
{
    /* cos(k*pi/16), sin(k*pi/16) for k = 1..16 */
    static const double cw[16] = {
        0.9807852804032304,  0.9238795325112867,  0.8314696123025452,  0.7071067811865476,
        0.5555702330196023,  0.3826834323650898,  0.1950903220161283,  0.0000000000000000,
        -0.1950903220161282, -0.3826834323650897, -0.5555702330196020, -0.7071067811865475,
        -0.8314696123025453, -0.9238795325112867, -0.9807852804032304, -1.0000000000000000
    };
    static const double sw[16] = {
        0.1950903220161283, 0.3826834323650898, 0.5555702330196022, 0.7071067811865475,
        0.8314696123025452, 0.9238795325112867, 0.9807852804032304, 1.0000000000000000,
        0.9807852804032304, 0.9238795325112867, 0.8314696123025453, 0.7071067811865476,
        0.5555702330196022, 0.3826834323650899, 0.1950903220161286, 0.0000000000000000
    };

    double fmax2 = 0.0;
    double fhf2  = 0.0;
    for (int k = 0; k < 16; k++)
    {
        double cwk = cw[k];
        double swk = sw[k];
        double c   = 1.0;
        double s   = 0.0;
        double re  = 0.0;
        double im  = 0.0;
        for (uint32_t t = 0; t < P; t++)
        {
            double wt = w_self[t];
            re       += wt * c;
            im       -= wt * s;
            double cn = c * cwk - s * swk;
            s         = s * cwk + c * swk;
            c         = cn;
        }
        double mag2 = re * re + im * im;
        if (mag2 > fmax2)
        {
            fmax2 = mag2;
        }
        if (k >= 3 && mag2 > fhf2)
        {
            fhf2 = mag2;
        }
    }
    *fmax2_out = fmax2;
    *fhf2_out  = fhf2;
}

static int trans_solve_nch_mode(const EOFPF_SOLVER_CFG *cfg,
                                uint32_t                n_ch,
                                uint32_t                P,
                                const double           *G_pos,
                                const double           *R_pos,
                                const double           *ch_n2_scale,
                                const double           *ch_reg_mult,
                                double                  w_tot,
                                double                 *Gdd,
                                double                 *A_dd,
                                double                 *gd0,
                                double                 *rdy,
                                double                 *v_pri_u,
                                double                 *d_sc,
                                double                 *rhs2,
                                double                 *b_vec,
                                double                 *v_sol,
                                double                 *w_pos_out,
                                double                 *lam_used_out,
                                double                 *e_self_out,
                                double                 *e_off_out)
{
    uint32_t D_pos = n_ch * P;
    memset(w_pos_out, 0, sizeof(double) * D_pos);
    *e_self_out = 0.0;
    *e_off_out  = 0.0;
    if (lam_used_out != NULL)
    {
        *lam_used_out = cfg->reg_init;
    }

    if (P == 1u)
    {
        double g00 = G_pos[0];
        if (g00 > 1.0e-26)
        {
            double w0 = R_pos[0] / (g00 * (1.0 + cfg->reg_init));
            if (w0 < 0.0)
            {
                w0 = 0.0;
            }
            if (w0 > cfg->max_dc)
            {
                w0 = cfg->max_dc;
            }
            w_pos_out[0] = w0;
            *e_self_out  = w0 * w0;
            return 1;
        }
        return 0;
    }

    uint32_t pm1 = P - 1u;
    uint32_t Dd  = n_ch * pm1;

    /* 1. Exact congruence transform into (a_m(t), {d_c(t-k)}_{c=0..n_ch-1, k=0..P-2}) */
    double g00 = G_pos[0];
    double r0y = R_pos[0];
    for (uint32_t c = 0; c < n_ch; c++)
    {
        uint32_t p_base = c * P;
        uint32_t d_base = c * pm1;
        for (uint32_t k = 0; k < pm1; k++)
        {
            uint32_t pi     = p_base + k;
            gd0[d_base + k] = G_pos[(size_t) pi * D_pos] - G_pos[(size_t) (pi + 1u) * D_pos];
            rdy[d_base + k] = R_pos[pi] - R_pos[pi + 1u];
        }
    }
    for (uint32_t c1 = 0; c1 < n_ch; c1++)
    {
        for (uint32_t k1 = 0; k1 < pm1; k1++)
        {
            uint32_t i  = c1 * pm1 + k1;
            uint32_t pi = c1 * P + k1;
            for (uint32_t c2 = 0; c2 <= c1; c2++)
            {
                uint32_t k2_lim = (c2 == c1) ? (k1 + 1u) : pm1;
                for (uint32_t k2 = 0; k2 < k2_lim; k2++)
                {
                    uint32_t j   = c2 * pm1 + k2;
                    uint32_t pj  = c2 * P + k2;
                    double   val = (G_pos[(size_t) pi * D_pos + pj] -
                                    G_pos[(size_t) pi * D_pos + (pj + 1u)]) -
                                   (G_pos[(size_t) (pi + 1u) * D_pos + pj] -
                                    G_pos[(size_t) (pi + 1u) * D_pos + (pj + 1u)]);
                    Gdd[(size_t) i * Dd + j] = val;
                    Gdd[(size_t) j * Dd + i] = val;
                }
            }
        }
    }

    if (g00 <= 1.0e-26)
    {
        return 0;
    }

    /* 2. Smooth data-driven SNR schedule + SNR-adaptive EWMA low-pass prior on Self */
    double vdx   = Gdd[0];
    double ratio = (vdx > 1.0e-30 && g00 > vdx) ? (g00 / vdx) : 1.0;
    double sj    = (log10(ratio) - 2.0) / 1.5;
    if (sj < 0.0)
    {
        sj = 0.0;
    }
    if (sj > 1.0)
    {
        sj = 1.0;
    }
    double alpha_lo  = (cfg->diff_max_dc > cfg->max_dc) ? cfg->diff_max_dc : cfg->max_dc;
    double max_n2_lo = (cfg->diff_max_norm2 > cfg->max_norm2) ? cfg->diff_max_norm2
                                                              : cfg->max_norm2;
    double alpha_max = cfg->max_dc + sj * (alpha_lo - cfg->max_dc);
    double cap_m     = (n_ch > 3u) ? (cfg->max_norm2 + sj * (max_n2_lo - cfg->max_norm2))
                                   : cfg->max_norm2;
    double a_z_cfg   = (cfg->zoh_ridge && cfg->zoh_decay > 1.0e-4 && cfg->zoh_decay < 0.95)
                           ? cfg->zoh_decay
                           : 0.0;

    /* Detect white-noise-dominated self increments (slow wind / low SNR) so the
     * self-channel prior smoothly lengthens toward a P-tap noise smoother rather
     * than pinning noisy slow modes to a short EMA. */
    double sig_frac_0 = 1.0;
    if (pm1 >= 2u && vdx > 1.0e-30)
    {
        double rho1_0 = Gdd[1] / vdx;
        sig_frac_0    = 1.0 + 2.0 * rho1_0;
        if (sig_frac_0 < 0.0)
        {
            sig_frac_0 = 0.0;
        }
        if (sig_frac_0 > 1.0)
        {
            sig_frac_0 = 1.0;
        }
    }
    double dec_base = a_z_cfg;
    if (a_z_cfg > 1.0e-4 && sig_frac_0 < 0.70)
    {
        double flat_w = (0.70 - sig_frac_0) / 0.70;
        double dec_hi = (0.94 > a_z_cfg) ? 0.94 : a_z_cfg;
        dec_base      = a_z_cfg + flat_w * (dec_hi - a_z_cfg);
    }
    double dec_m = dec_base * (1.0 - sj);

    memset(v_pri_u, 0, sizeof(double) * Dd);
    if (dec_m > 1.0e-4)
    {
        double pw[EOFPF_MAX_ORDER];
        double wsum = 0.0;
        double pk   = 1.0;
        for (uint32_t k = 0; k < P; k++)
        {
            pw[k]  = pk;
            wsum  += pk;
            pk    *= dec_m;
        }
        double tail_s = 0.0;
        for (uint32_t k = pm1; k > 0u; k--)
        {
            tail_s           += pw[k] / wsum;
            v_pri_u[k - 1u]   = -tail_s;
        }
    }

    /* 3. Scale-invariant per-channel ridge diagonal with increment whiteness multiplier
     *    applied only to cross/translation channels (c >= 1) so noisy self modes can
     *    freely learn optimal multi-tap Wiener smoothing without cumsum over-shrinkage. */
    for (uint32_t c = 0; c < n_ch; c++)
    {
        uint32_t d_base = c * pm1;
        double   tr_c   = 0.0;
        for (uint32_t k = 0; k < pm1; k++)
        {
            double gii = Gdd[(size_t) (d_base + k) * Dd + (d_base + k)];
            if (gii > 0.0)
            {
                tr_c += gii;
            }
        }
        tr_c /= (double) pm1;

        double wm_c = 1.0;
        if (c >= 1u && pm1 >= 2u && tr_c > 1.0e-30)
        {
            double v0 = Gdd[(size_t) d_base * Dd + d_base];
            if (v0 > 1.0e-30)
            {
                double rho1     = Gdd[(size_t) d_base * Dd + (d_base + 1u)] / v0;
                double sig_frac = 1.0 + 2.0 * rho1;
                if (sig_frac < 0.125)
                {
                    sig_frac = 0.125;
                }
                if (sig_frac > 1.0)
                {
                    sig_frac = 1.0;
                }
                wm_c = 1.0 / sig_frac;
            }
        }

        double floor_c = (tr_c > 1.0e-30) ? (1.0e-4 * tr_c) : 1.0;
        double mult_c  = wm_c * ch_reg_mult[c];
        for (uint32_t k = 0; k < pm1; k++)
        {
            uint32_t idx = d_base + k;
            double   gii = Gdd[(size_t) idx * Dd + idx];
            if (gii < floor_c)
            {
                gii = floor_c;
            }
            d_sc[idx] = gii * mult_c;
        }
    }

    double lam_rel = cfg->reg_init;
    if (w_tot > 1.0 && w_tot < 6.0 * (double) Dd)
    {
        double dof_sc = (6.0 * (double) Dd) / w_tot;
        if (dof_sc > 12.0)
        {
            dof_sc = 12.0;
        }
        lam_rel *= dof_sc;
    }

    /* 4. Exact 1D Schur-complement solve over adaptive ridge ladder */
    int    solved       = 0;
    double alpha_m      = 0.0;
    double lam_rel_used = lam_rel;
    double lam_dc       = 5.0e-4 + (1.0 - sj) * 0.05 * cfg->reg_init;

    for (int attempt = 0; attempt < 12; attempt++)
    {
        memcpy(A_dd, Gdd, sizeof(double) * (size_t) Dd * Dd);
        for (uint32_t i = 0; i < Dd; i++)
        {
            A_dd[(size_t) i * Dd + i] += lam_rel * d_sc[i];
        }
        if (LAPACKE_dpotrf(LAPACK_ROW_MAJOR, 'L', (lapack_int) Dd, A_dd, (lapack_int) Dd) != 0)
        {
            lam_rel *= 4.0;
            continue;
        }

        /* Pack two RHS columns [rdy, b_vec] where b_vec = gd0 - Lambda * v_pri_u */
        for (uint32_t i = 0; i < Dd; i++)
        {
            double bv           = gd0[i] - (lam_rel * d_sc[i]) * v_pri_u[i];
            b_vec[i]            = bv;
            rhs2[(size_t) i * 2u]      = rdy[i];
            rhs2[(size_t) i * 2u + 1u] = bv;
        }
        if (LAPACKE_dpotrs(LAPACK_ROW_MAJOR, 'L', (lapack_int) Dd, 2, A_dd, (lapack_int) Dd, rhs2,
                           2) != 0)
        {
            lam_rel *= 4.0;
            continue;
        }

        double bu_r  = 0.0;
        double bu_g  = 0.0;
        double vpLvp = 0.0;
        for (uint32_t i = 0; i < Dd; i++)
        {
            double bv = b_vec[i];
            bu_r     += bv * rhs2[(size_t) i * 2u];
            bu_g     += bv * rhs2[(size_t) i * 2u + 1u];
            double vp = v_pri_u[i];
            if (vp != 0.0)
            {
                vpLvp += (lam_rel * d_sc[i]) * vp * vp;
            }
        }
        double num = r0y - bu_r;
        double den = g00 * (1.0 + lam_dc) + vpLvp - bu_g;
        double aj  = (den > 1.0e-30) ? (num / den) : 0.0;
        if (aj < 0.0)
        {
            aj = 0.0;
        }
        if (aj > alpha_max)
        {
            aj = alpha_max;
        }
        alpha_m = aj;
        for (uint32_t i = 0; i < Dd; i++)
        {
            v_sol[i] = rhs2[(size_t) i * 2u] - aj * rhs2[(size_t) i * 2u + 1u];
        }

        trans_unfold_nch(alpha_m, v_sol, n_ch, P, w_pos_out);
        double n2_eff = 0.0;
        for (uint32_t c = 0; c < n_ch; c++)
        {
            double        sc = ch_n2_scale[c];
            const double *wc = &w_pos_out[(size_t) c * P];
            double        s2 = 0.0;
            for (uint32_t k = 0; k < P; k++)
            {
                s2 += wc[k] * wc[k];
            }
            n2_eff += sc * s2;
        }
        solved       = 1;
        lam_rel_used = lam_rel;
        double fmax2 = 0.0;
        double fhf2  = 0.0;
        trans_self_freq_peaks(w_pos_out, P, &fmax2, &fhf2);
        /* Parseval-scaled closed-loop waterbed passivity guard on self channel:
         * caps peak |F(e^iw)|^2 and high-freq (f >= fs/8) gain relative to cap_m
         * (e.g. cap_m=1.5 -> max|F|<=1.49, hf<=0.99; cap_m=2.0 -> 1.72 / 1.14). */
        double fmax2_cap = (n_ch > 3u) ? (1.95 * 1.95) : (1.48 * cap_m);
        int    hf_ok     = (n_ch > 3u) ? 1 : (fhf2 <= (0.65 * cap_m));
        if (n2_eff <= cap_m && fmax2 <= fmax2_cap && hf_ok)
        {
            break;
        }
        lam_rel *= 2.0;
    }

    if (!solved)
    {
        memset(w_pos_out, 0, sizeof(double) * D_pos);
        return 0;
    }

    /* 5. Exact DC-preserving hard norm cap via bisection toward EWMA prior v_pri */
    double hard_n2 = 1.5 * cap_m;
    double n2_cur  = 0.0;
    for (uint32_t c = 0; c < n_ch; c++)
    {
        double        sc = ch_n2_scale[c];
        const double *wc = &w_pos_out[(size_t) c * P];
        double        s2 = 0.0;
        for (uint32_t k = 0; k < P; k++)
        {
            s2 += wc[k] * wc[k];
        }
        n2_cur += sc * s2;
    }
    if (n2_cur > hard_n2)
    {
        double lo = 0.0;
        double hi = 1.0;
        for (int bs = 0; bs < 18; bs++)
        {
            double mid = 0.5 * (lo + hi);
            double n2m = 0.0;
            for (uint32_t c = 0; c < n_ch; c++)
            {
                double        sc     = ch_n2_scale[c];
                const double *vc     = &v_sol[(size_t) c * pm1];
                const double *vp     = &v_pri_u[(size_t) c * pm1];
                double        v_prev = 0.0;
                double        s2     = 0.0;
                for (uint32_t k = 0; k < pm1; k++)
                {
                    double vpk = alpha_m * vp[k];
                    double vk  = vpk + mid * (vc[k] - vpk);
                    double wk  = (k == 0u) ? ((c == 0u) ? (alpha_m + vk) : vk) : (vk - v_prev);
                    s2        += wk * wk;
                    v_prev     = vk;
                }
                s2  += v_prev * v_prev;
                n2m += sc * s2;
            }
            if (n2m <= hard_n2)
            {
                lo = mid;
            }
            else
            {
                hi = mid;
            }
        }
        for (uint32_t i = 0; i < Dd; i++)
        {
            double vpi = alpha_m * v_pri_u[i];
            v_sol[i]   = vpi + lo * (v_sol[i] - vpi);
        }
        trans_unfold_nch(alpha_m, v_sol, n_ch, P, w_pos_out);
    }

    double e_self = 0.0;
    double e_off  = 0.0;
    for (uint32_t c = 0; c < n_ch; c++)
    {
        double        sc = ch_n2_scale[c];
        const double *wc = &w_pos_out[(size_t) c * P];
        double        s2 = 0.0;
        for (uint32_t k = 0; k < P; k++)
        {
            s2 += wc[k] * wc[k];
        }
        if (c == 0u)
        {
            e_self += s2;
        }
        else
        {
            e_off += sc * s2;
        }
    }
    *e_self_out = e_self;
    *e_off_out  = e_off;
    if (lam_used_out != NULL)
    {
        *lam_used_out = lam_rel_used;
    }
    return 1;
}

/* ---------------------------------------------------------------------------
 * Leave-last-chunk-out OOS selection of adaptive wind-anchored N_prior
 * --------------------------------------------------------------------------- */

static double trans_select_n_prior_oos(const EOFPF_SOLVER_CFG *cfg,
                                       const EOFPF_WORKSPACE  *ws,
                                       const EOFPF_TRANS_OPS  *tops,
                                       const EOFPF_TRANS_WS   *tws,
                                       const EOFPF_TRANS_GRAM *tg,
                                       const EOFPF_TRANS_PHYS *tphys,
                                       const double            wk_arr[EOFPF_REG_MAX_K],
                                       double                  w_emp,
                                       const float            *hist_x,
                                       uint32_t                t0_idx,
                                       uint32_t                t1_idx,
                                       uint32_t                n_added,
                                       uint32_t                eff_modes,
                                       int                     use_gram)
{
    if (tphys == NULL || !tphys->has_layers || cfg->n_prior <= 0.0)
    {
        return 0.0;
    }

    double   np_base = cfg->n_prior;
    uint32_t nrows   = (t1_idx > t0_idx) ? (t1_idx - t0_idx) : 0u;
    uint32_t n_chk   = (n_added >= 64u) ? n_added : 256u;
    if (n_chk > 512u)
    {
        n_chk = 512u;
    }
    if (n_chk > nrows / 2u)
    {
        n_chk = nrows / 2u;
    }
    if (n_chk < 48u || w_emp < 2.0 * (double) n_chk)
    {
        /* Cold start: anchor directly when backed by multi-layer wl_layers;
         * require OOS validation before trusting single-vector bulk fallback. */
        return tphys->has_wl_layers ? np_base : 0.0;
    }

    uint32_t P      = cfg->P;
    uint32_t D_m    = 3u * P;
    uint32_t NBmode = cfg->NBmode;
    uint32_t pm1    = (P > 1u) ? (P - 1u) : 1u;
    uint32_t dd3    = 3u * pm1;
    size_t   dm2    = (size_t) D_m * D_m;

    uint32_t m_lim = (eff_modes < tphys->n_modes) ? eff_modes : tphys->n_modes;
    if (m_lim == 0u)
    {
        return 0.0;
    }

    /* Stratified probe modes spanning low, mid, and high spatial frequencies */
    uint32_t probes[48];
    uint32_t n_probe = 0u;
    for (uint32_t m = 0u; m < 16u && m < m_lim && n_probe < 8u; m += 2u)
    {
        probes[n_probe++] = m;
    }
    if (m_lim > 16u)
    {
        uint32_t rem = 48u - n_probe;
        uint32_t span = m_lim - 16u;
        if (rem > span)
        {
            rem = span;
        }
        for (uint32_t i = 0u; i < rem; i++)
        {
            uint32_t m = 16u + (uint32_t) (((uint64_t) i * (span - 1u)) /
                                           ((rem > 1u) ? (rem - 1u) : 1u));
            if (n_probe == 0u || m != probes[n_probe - 1u])
            {
                probes[n_probe++] = m;
            }
        }
    }
    if (n_probe == 0u)
    {
        return np_base;
    }

    const float *hist_fm = ws->hist_fm;
    const float *hist_gx = tws->hist_gx;
    const float *hist_gy = tws->hist_gy;
    int          use_fx  = cfg->use_fx;
    uint32_t     lat_i   = cfg->lat_i;
    double       lat_a   = cfg->lat_a;
    uint32_t     chk_t0  = t1_idx - n_chk;
    uint32_t     tr_n    = chk_t0 - t0_idx;
    double       wk_cur  = (use_gram && tg != NULL && tg->cur_k < tg->k_used) ? wk_arr[tg->cur_k]
                                                                              : 1.0;

    static const double sc_grid[4] = { 0.0, 0.25, 0.5, 1.0 };
    double              mse0 = 0.0, mse1 = 0.0, mse2 = 0.0, mse3 = 0.0;
    uint32_t            n_ok = 0u;

#pragma omp parallel reduction(+ : mse0, mse1, mse2, mse3, n_ok)
    {
        double *Gm    = (double *) malloc(sizeof(double) * dm2);
        double *Rm    = (double *) malloc(sizeof(double) * D_m);
        double *dGc   = (double *) malloc(sizeof(double) * dm2);
        double *dRc   = (double *) malloc(sizeof(double) * D_m);
        double *Gp    = (double *) malloc(sizeof(double) * dm2);
        double *Rp    = (double *) malloc(sizeof(double) * D_m);
        double *Gsol  = (double *) malloc(sizeof(double) * dm2);
        double *Rsol  = (double *) malloc(sizeof(double) * D_m);
        double *Xc    = (double *) malloc(sizeof(double) * (size_t) n_chk * D_m);
        double *yc    = (double *) malloc(sizeof(double) * n_chk);
        double *pred  = (double *) malloc(sizeof(double) * n_chk);
        double *Xtr   = (!use_gram && tr_n > 0u)
                            ? (double *) malloc(sizeof(double) * (size_t) tr_n * D_m)
                            : NULL;
        double *ytr   = (!use_gram && tr_n > 0u) ? (double *) malloc(sizeof(double) * tr_n) : NULL;
        double *Gdd   = (double *) malloc(sizeof(double) * (size_t) dd3 * dd3);
        double *A_dd  = (double *) malloc(sizeof(double) * (size_t) dd3 * dd3);
        double *gd0   = (double *) malloc(sizeof(double) * dd3);
        double *rdy   = (double *) malloc(sizeof(double) * dd3);
        double *vpri  = (double *) malloc(sizeof(double) * dd3);
        double *dsc   = (double *) malloc(sizeof(double) * dd3);
        double *rhs2  = (double *) malloc(sizeof(double) * 2u * dd3);
        double *bvec  = (double *) malloc(sizeof(double) * dd3);
        double *vsol  = (double *) malloc(sizeof(double) * dd3);
        double *wpos  = (double *) malloc(sizeof(double) * D_m);

        if (Gm && Rm && dGc && dRc && Gp && Rp && Gsol && Rsol && Xc && yc && pred && Gdd &&
            A_dd && gd0 && rdy && vpri && dsc && rhs2 && bvec && vsol && wpos &&
            (use_gram || (Xtr && ytr)))
        {
#pragma omp for schedule(static)
            for (uint32_t pi = 0u; pi < n_probe; pi++)
            {
                uint32_t m = probes[pi];

                /* Build held-out chunk (Xc, yc) */
                for (uint32_t r = 0u; r < n_chk; r++)
                {
                    uint32_t tk = chk_t0 + r;
                    if (use_fx)
                    {
                        yc[r] = (double) hist_fm[(size_t) tk * NBmode + m];
                    }
                    else
                    {
                        double y0 = (double) hist_fm[(size_t) (tk + lat_i) * NBmode + m];
                        double y1 = (double) hist_fm[(size_t) (tk + lat_i + 1u) * NBmode + m];
                        yc[r]     = (1.0 - lat_a) * y0 + lat_a * y1;
                    }
                    double *xr = &Xc[(size_t) r * D_m];
                    for (uint32_t k = 0u; k < P; k++)
                    {
                        size_t off     = (size_t) (tk - k) * NBmode + m;
                        xr[k]          = (double) hist_x[off];
                        xr[P + k]      = (double) hist_gx[off];
                        xr[2u * P + k] = (double) hist_gy[off];
                    }
                }

                /* Build strictly leave-last-chunk-out empirical Gram (Gm, Rm) */
                double w_loo = 0.0;
                if (use_gram)
                {
                    cblas_dsyrk(CblasRowMajor, CblasLower, CblasTrans, (int) D_m, (int) n_chk, 1.0,
                                Xc, (int) D_m, 0.0, dGc, (int) D_m);
                    for (uint32_t i = 0u; i < D_m; i++)
                    {
                        for (uint32_t j = 0u; j < i; j++)
                        {
                            dGc[(size_t) j * D_m + i] = dGc[(size_t) i * D_m + j];
                        }
                    }
                    cblas_dgemv(CblasRowMajor, CblasTrans, (int) n_chk, (int) D_m, 1.0, Xc,
                                (int) D_m, yc, 1, 0.0, dRc, 1);

                    memset(Gm, 0, sizeof(double) * dm2);
                    memset(Rm, 0, sizeof(double) * D_m);
                    for (uint32_t k = 0u; k < tg->k_used; k++)
                    {
                        double wk = wk_arr[k];
                        if (wk <= 0.0 || tg->w_eff[k] <= 0.0)
                        {
                            continue;
                        }
                        const double *gk = &tg->G[k][(size_t) m * dm2];
                        const double *rk = &tg->R[k][(size_t) m * D_m];
                        for (size_t i = 0; i < dm2; i++)
                        {
                            Gm[i] += wk * gk[i];
                        }
                        for (uint32_t i = 0u; i < D_m; i++)
                        {
                            Rm[i] += wk * rk[i];
                        }
                    }
                    double g00_full = Gm[0];
                    for (size_t i = 0; i < dm2; i++)
                    {
                        Gm[i] -= wk_cur * dGc[i];
                    }
                    for (uint32_t i = 0u; i < D_m; i++)
                    {
                        Rm[i] -= wk_cur * dRc[i];
                    }
                    w_loo = w_emp - wk_cur * (double) n_chk;
                    if (w_loo < 64.0 || g00_full <= 1.0e-22 || Gm[0] <= 0.10 * g00_full)
                    {
                        continue;
                    }
                }
                else
                {
                    for (uint32_t r = 0u; r < tr_n; r++)
                    {
                        uint32_t tk = t0_idx + r;
                        if (use_fx)
                        {
                            ytr[r] = (double) hist_fm[(size_t) tk * NBmode + m];
                        }
                        else
                        {
                            double y0 = (double) hist_fm[(size_t) (tk + lat_i) * NBmode + m];
                            double y1 = (double) hist_fm[(size_t) (tk + lat_i + 1u) * NBmode + m];
                            ytr[r]    = (1.0 - lat_a) * y0 + lat_a * y1;
                        }
                        double *xr = &Xtr[(size_t) r * D_m];
                        for (uint32_t k = 0u; k < P; k++)
                        {
                            size_t off     = (size_t) (tk - k) * NBmode + m;
                            xr[k]          = (double) hist_x[off];
                            xr[P + k]      = (double) hist_gx[off];
                            xr[2u * P + k] = (double) hist_gy[off];
                        }
                    }
                    cblas_dsyrk(CblasRowMajor, CblasLower, CblasTrans, (int) D_m, (int) tr_n, 1.0,
                                Xtr, (int) D_m, 0.0, Gm, (int) D_m);
                    for (uint32_t i = 0u; i < D_m; i++)
                    {
                        for (uint32_t j = 0u; j < i; j++)
                        {
                            Gm[(size_t) j * D_m + i] = Gm[(size_t) i * D_m + j];
                        }
                    }
                    cblas_dgemv(CblasRowMajor, CblasTrans, (int) tr_n, (int) D_m, 1.0, Xtr,
                                (int) D_m, ytr, 1, 0.0, Rm, 1);
                    w_loo = (double) tr_n;
                    if (w_loo < 64.0 || Gm[0] <= 1.0e-22)
                    {
                        continue;
                    }
                }

                if (!eofpf_trans_phys_assemble_mode(tphys, m, Gm, D_m, w_loo, Gp, Rp))
                {
                    continue;
                }

                double dx_n2    = (tops->ready && m < tops->n_modes) ? (double) tops->row_dx_n2[m]
                                                                     : 0.0;
                double dy_n2    = (tops->ready && m < tops->n_modes) ? (double) tops->row_dy_n2[m]
                                                                     : 0.0;
                double ch_n2[3]  = { 1.0, dx_n2, dy_n2 };
                double ch_reg[3] = { 1.0, 1.0, 1.0 };

                double m_err[4] = { 0.0, 0.0, 0.0, 0.0 };
                int    all_ok   = 1;
                for (int c = 0; c < 4; c++)
                {
                    double np_c = sc_grid[c] * np_base;
                    if (np_c > 0.0)
                    {
                        for (size_t i = 0; i < dm2; i++)
                        {
                            Gsol[i] = Gm[i] + np_c * Gp[i];
                        }
                        for (uint32_t i = 0u; i < D_m; i++)
                        {
                            Rsol[i] = Rm[i] + np_c * Rp[i];
                        }
                    }
                    else
                    {
                        memcpy(Gsol, Gm, sizeof(double) * dm2);
                        memcpy(Rsol, Rm, sizeof(double) * D_m);
                    }
                    double lam_u  = cfg->reg_init;
                    double e_self = 0.0;
                    double e_off  = 0.0;
                    if (!trans_solve_nch_mode(cfg, 3u, P, Gsol, Rsol, ch_n2, ch_reg, w_loo + np_c,
                                              Gdd, A_dd, gd0, rdy, vpri, dsc, rhs2, bvec, vsol,
                                              wpos, &lam_u, &e_self, &e_off))
                    {
                        all_ok = 0;
                        break;
                    }
                    cblas_dgemv(CblasRowMajor, CblasNoTrans, (int) n_chk, (int) D_m, 1.0, Xc,
                                (int) D_m, wpos, 1, 0.0, pred, 1);
                    double se = 0.0;
                    for (uint32_t r = 0u; r < n_chk; r++)
                    {
                        double d = yc[r] - pred[r];
                        se      += d * d;
                    }
                    if (!isfinite(se))
                    {
                        all_ok = 0;
                        break;
                    }
                    m_err[c] = se;
                }
                if (all_ok)
                {
                    mse0 += m_err[0];
                    mse1 += m_err[1];
                    mse2 += m_err[2];
                    mse3 += m_err[3];
                    n_ok++;
                }
            }
        }
        free(wpos);
        free(vsol);
        free(bvec);
        free(rhs2);
        free(dsc);
        free(vpri);
        free(rdy);
        free(gd0);
        free(A_dd);
        free(Gdd);
        free(ytr);
        free(Xtr);
        free(pred);
        free(yc);
        free(Xc);
        free(Rsol);
        free(Gsol);
        free(Rp);
        free(Gp);
        free(dRc);
        free(dGc);
        free(Rm);
        free(Gm);
    }

    if (n_ok < 8u)
    {
        return np_base;
    }
    double mses[4] = { mse0, mse1, mse2, mse3 };
    int    best_c  = 0;
    double margin  = (w_emp > 2000.0) ? 0.995 : 1.0;
    for (int c = 1; c < 4; c++)
    {
        double thr = (best_c == 0) ? (margin * mses[0]) : mses[best_c];
        if (mses[c] < thr)
        {
            best_c = c;
        }
    }
    return sc_grid[best_c] * np_base;
}

/* Pooled modal bulk-velocity fallback when external wl_layers SHM is absent */
static void trans_update_bulk_vel_fallback(const EOFPF_SOLVER_CFG *cfg,
                                           const EOFPF_WORKSPACE  *ws,
                                           const EOFPF_TRANS_WS   *tws,
                                           const EOFPF_TRANS_GRAM *tg,
                                           EOFPF_TRANS_PHYS       *tphys,
                                           const double            wk_arr[EOFPF_REG_MAX_K],
                                           const float            *hist_x,
                                           uint32_t                t0_idx,
                                           uint32_t                t1_idx,
                                           uint32_t                eff_modes,
                                           int                     use_gram)
{
    if (tphys == NULL || !tphys->ready || tphys->has_wl_layers || cfg->n_prior <= 0.0)
    {
        return;
    }
    uint32_t P      = cfg->P;
    uint32_t D_m    = 3u * P;
    size_t   dm2    = (size_t) D_m * D_m;
    uint32_t m_lo   = (eff_modes > 32u) ? 16u : 0u;
    uint32_t m_hi   = (eff_modes < 800u) ? eff_modes : 800u;
    if (m_hi > tphys->n_modes)
    {
        m_hi = tphys->n_modes;
    }
    if (m_hi <= m_lo)
    {
        return;
    }

    double gxx = 0.0, gxy = 0.0, gyy = 0.0, rx = 0.0, ry = 0.0;
    if (use_gram && tg != NULL)
    {
        for (uint32_t m = m_lo; m < m_hi; m++)
        {
            double c_xx = 0.0, c_xy = 0.0, c_yy = 0.0, c_rx = 0.0, c_ry = 0.0;
            for (uint32_t k = 0u; k < tg->k_used; k++)
            {
                double wk = wk_arr[k];
                if (wk <= 0.0 || tg->w_eff[k] <= 0.0)
                {
                    continue;
                }
                const double *gk = &tg->G[k][(size_t) m * dm2];
                const double *rk = &tg->R[k][(size_t) m * D_m];
                /* Use noise-free lag-1 autocov where available to avoid white-noise attenuation */
                double xx1 = (P > 1u && gk[(size_t) P * D_m + P + 1u] > 0.0)
                                 ? gk[(size_t) P * D_m + P + 1u]
                                 : gk[(size_t) P * D_m + P];
                double yy1 = (P > 1u && gk[(size_t) (2u * P) * D_m + 2u * P + 1u] > 0.0)
                                 ? gk[(size_t) (2u * P) * D_m + 2u * P + 1u]
                                 : gk[(size_t) (2u * P) * D_m + 2u * P];
                c_xx += wk * xx1;
                c_xy += wk * gk[(size_t) P * D_m + 2u * P];
                c_yy += wk * yy1;
                c_rx += wk * (gk[P] - rk[P]);
                c_ry += wk * (gk[2u * P] - rk[2u * P]);
            }
            gxx += c_xx;
            gxy += c_xy;
            gyy += c_yy;
            rx  += c_rx;
            ry  += c_ry;
        }
    }
    else if (t1_idx > t0_idx + 16u)
    {
        uint32_t     NBmode  = cfg->NBmode;
        uint32_t     lat_i   = cfg->lat_i;
        double       lat_a   = cfg->lat_a;
        const float *hist_fm = ws->hist_fm;
        const float *hist_gx = tws->hist_gx;
        const float *hist_gy = tws->hist_gy;
        for (uint32_t tk = t0_idx; tk < t1_idx; tk++)
        {
            for (uint32_t m = m_lo; m < m_hi; m++)
            {
                size_t off = (size_t) tk * NBmode + m;
                double a0  = (double) hist_x[off];
                double y0  = (double) hist_fm[(size_t) (tk + lat_i) * NBmode + m];
                double y1  = (double) hist_fm[(size_t) (tk + lat_i + 1u) * NBmode + m];
                double da  = (1.0 - lat_a) * y0 + lat_a * y1 - a0;
                double gx  = (double) hist_gx[off];
                double gy  = (double) hist_gy[off];
                gxx += gx * gx;
                gxy += gx * gy;
                gyy += gy * gy;
                rx  -= gx * da;
                ry  -= gy * da;
            }
        }
    }

    double tr = gxx + gyy;
    if (tr <= 1.0e-20)
    {
        return;
    }
    double reg = 1.0e-3 * tr;
    double d00 = gxx + reg;
    double d11 = gyy + reg;
    double det = d00 * d11 - gxy * gxy;
    if (det <= 1.0e-24)
    {
        return;
    }
    double sx     = (d11 * rx - gxy * ry) / det;
    double sy     = (-gxy * rx + d00 * ry) / det;
    double lat_fr = (double) cfg->lat_i + cfg->lat_a;
    if (lat_fr < 0.1)
    {
        lat_fr = 1.0;
    }
    double frate  = (cfg->frate_hz > 1.0f) ? (double) cfg->frate_hz : 1000.0;
    double vx_mps = (sx / lat_fr) * tphys->dx * frate;
    double vy_mps = (sy / lat_fr) * tphys->dx * frate;
    (void) eofpf_trans_phys_update_bulk_vel(tphys, vx_mps, vy_mps, (float) lat_fr, (float) frate);
}

/* ---------------------------------------------------------------------------
 * Full-Frame Block-Free [Self, Dx, Dy] (+ optional N_lo Core) Solver
 * --------------------------------------------------------------------------- */

/* Multi-rate zero-DC [Self, Dx, Dy] velocity filter solve with strictly-future
 * causal target, optional wind-anchored Bayesian prior, and James-Stein shrinkage */
static double trans_solve_vel_all(const EOFPF_SOLVER_CFG *cfg,
                                  const EOFPF_WORKSPACE  *ws,
                                  const EOFPF_TRANS_OPS  *tops,
                                  const EOFPF_TRANS_WS   *tws,
                                  const EOFPF_TRANS_PHYS *tphys,
                                  double                  n_prior_vel,
                                  const float            *hist_x,
                                  uint32_t                n_valid,
                                  uint32_t                eff_modes,
                                  float                  *w_vel_stage_out)
{
    uint32_t P      = cfg->P;
    uint32_t NBmode = cfg->NBmode;
    uint32_t stride = cfg->stride;
    if (w_vel_stage_out == NULL || P < 2u || eff_modes == 0u)
    {
        return 0.0;
    }
    memset(w_vel_stage_out, 0, sizeof(float) * (size_t) NBmode * stride);

    uint32_t t0_idx   = cfg->use_fx ? (cfg->fx_t0 + P - 1u) : (P - 1u);
    uint32_t lat_vpad = (cfg->lat_i + 2u > 3u) ? (cfg->lat_i + 2u) : 3u;
    uint32_t t1_vel   = cfg->use_fx ? ((n_valid > 2u) ? (n_valid - 2u) : 0u)
                                    : ((n_valid > lat_vpad) ? (n_valid - lat_vpad) : 0u);
    uint32_t nrows_v  = (t1_vel > t0_idx) ? (t1_vel - t0_idx) : 0u;
    if (nrows_v < 16u)
    {
        return 0.0;
    }

    uint32_t     D_d       = 3u * P;
    size_t       dd2       = (size_t) D_d * D_d;
    double       inv_p     = 1.0 / (double) P;
    const float *hist_fm   = ws->hist_fm;
    const float *hist_gx   = tws->hist_gx;
    const float *hist_gy   = tws->hist_gy;
    int          use_fx    = cfg->use_fx;
    double       lat_fr    = (double) cfg->lat_fr;
    double       vel_rmult = cfg->vel_reg_mult;
    double       vel_n2cap = cfg->vel_max_norm2;
    double       hard_vn2  = 1.75 * vel_n2cap;
    double       lam_base  = cfg->reg_init * vel_rmult;
    double       sum_var_v = 0.0;
    double       np_v      = n_prior_vel;
    if (np_v > 0.75 * (double) nrows_v)
    {
        np_v = 0.75 * (double) nrows_v;
    }
    int use_tphys_v = (tphys != NULL && tphys->has_layers && np_v > 0.0);

#pragma omp parallel reduction(+ : sum_var_v)
    {
        double *Xd   = (double *) malloc(sizeof(double) * (size_t) nrows_v * D_d);
        double *yv   = (double *) malloc(sizeof(double) * nrows_v);
        double *Gd   = (double *) malloc(sizeof(double) * dd2);
        double *Gtot = (double *) malloc(sizeof(double) * dd2);
        double *Ad   = (double *) malloc(sizeof(double) * dd2);
        double *Gp   = use_tphys_v ? (double *) malloc(sizeof(double) * dd2) : NULL;
        double *rd   = (double *) malloc(sizeof(double) * D_d);
        double *rtot = (double *) malloc(sizeof(double) * D_d);
        double *Rp   = use_tphys_v ? (double *) malloc(sizeof(double) * D_d) : NULL;
        double *vd   = (double *) malloc(sizeof(double) * D_d);
        double *Gv   = (double *) malloc(sizeof(double) * D_d);
        double *wpos = (double *) malloc(sizeof(double) * D_d);

        if (Xd && yv && Gd && Gtot && Ad && rd && rtot && vd && Gv && wpos &&
            (!use_tphys_v || (Gp && Rp)))
        {
#pragma omp for schedule(static)
            for (uint32_t m = 0u; m < eff_modes; m++)
            {
                double y2   = 0.0;
                double sm_s = 0.0;
                double sm_x = 0.0;
                double sm_y = 0.0;
                for (uint32_t r = 0u; r < nrows_v; r++)
                {
                    uint32_t tk = t0_idx + r;
                    double   tc = use_fx ? (double) tk : ((double) tk + lat_fr);
                    double   vy =
                        eofpf_eval_causal_vel_target(hist_fm, n_valid, NBmode, m, tk, tc, use_fx);
                    yv[r] = vy;
                    y2   += vy * vy;

                    size_t o_cur = (size_t) tk * NBmode + m;
                    sm_s        += (double) hist_x[o_cur];
                    sm_x        += (double) hist_gx[o_cur];
                    sm_y        += (double) hist_gy[o_cur];

                    /* Window-centered [Self, Gx, Gy]: spans exact zero-DC subspace with unit
                     * ridge norm on in-phase spatial advection -v . grad(a). */
                    double  ms = 0.0;
                    double  mx = 0.0;
                    double  my = 0.0;
                    double *xr = &Xd[(size_t) r * D_d];
                    for (uint32_t k = 0u; k < P; k++)
                    {
                        size_t o0      = (size_t) (tk - k) * NBmode + m;
                        double xs      = (double) hist_x[o0];
                        double xx      = (double) hist_gx[o0];
                        double xy      = (double) hist_gy[o0];
                        xr[k]          = xs;
                        xr[P + k]      = xx;
                        xr[2u * P + k] = xy;
                        ms            += xs;
                        mx            += xx;
                        my            += xy;
                    }
                    ms *= inv_p;
                    mx *= inv_p;
                    my *= inv_p;
                    for (uint32_t k = 0u; k < P; k++)
                    {
                        xr[k]          -= ms;
                        xr[P + k]      -= mx;
                        xr[2u * P + k] -= my;
                    }
                }
                sum_var_v += y2 / (double) nrows_v;

                cblas_dsyrk(CblasRowMajor, CblasLower, CblasTrans, (int) D_d, (int) nrows_v, 1.0,
                            Xd, (int) D_d, 0.0, Gd, (int) D_d);
                for (uint32_t i = 0u; i < D_d; i++)
                {
                    for (uint32_t j = 0u; j < i; j++)
                    {
                        Gd[(size_t) j * D_d + i] = Gd[(size_t) i * D_d + j];
                    }
                }
                cblas_dgemv(CblasRowMajor, CblasTrans, (int) nrows_v, (int) D_d, 1.0, Xd,
                            (int) D_d, yv, 1, 0.0, rd, 1);

                /* Optional wind-anchored Bayesian velocity prior (DC-free lag-0/1 covs) */
                int has_prior_m = 0;
                if (use_tphys_v)
                {
                    double inv_n = 1.0 / (double) nrows_v;
                    double mu_s  = sm_s * inv_n;
                    double mu_x  = sm_x * inv_n;
                    double mu_y  = sm_y * inv_n;
                    double c0_s  = 0.0;
                    double r1_s  = 0.0;
                    double c0_x  = 0.0;
                    double r1_x  = 0.0;
                    double c0_y  = 0.0;
                    double r1_y  = 0.0;
                    for (uint32_t r = 0u; r < nrows_v; r++)
                    {
                        uint32_t tk = t0_idx + r;
                        size_t   o0 = (size_t) tk * NBmode + m;
                        size_t   o1 = (size_t) (tk - 1u) * NBmode + m;
                        double   ds = (double) hist_x[o0] - mu_s;
                        double   dx = (double) hist_gx[o0] - mu_x;
                        double   dy = (double) hist_gy[o0] - mu_y;
                        c0_s       += ds * ds;
                        c0_x       += dx * dx;
                        c0_y       += dy * dy;
                        r1_s       += ds * ((double) hist_x[o1] - mu_s);
                        r1_x       += dx * ((double) hist_gx[o1] - mu_x);
                        r1_y       += dy * ((double) hist_gy[o1] - mu_y);
                    }
                    c0_s *= inv_n;
                    r1_s *= inv_n;
                    c0_x *= inv_n;
                    r1_x *= inv_n;
                    c0_y *= inv_n;
                    r1_y *= inv_n;
                    has_prior_m = eofpf_trans_phys_assemble_vel_mode(
                        tphys, m, c0_s, r1_s, c0_x, r1_x, c0_y, r1_y, (double) nrows_v, Gp, Rp);
                }

                if (has_prior_m > 0)
                {
                    for (size_t i = 0; i < dd2; i++)
                    {
                        Gtot[i] = Gd[i] + np_v * Gp[i];
                    }
                    for (uint32_t i = 0u; i < D_d; i++)
                    {
                        rtot[i] = rd[i] + np_v * Rp[i];
                    }
                }
                else
                {
                    memcpy(Gtot, Gd, sizeof(double) * dd2);
                    memcpy(rtot, rd, sizeof(double) * D_d);
                }

                double tr_d = 0.0;
                for (uint32_t i = 0u; i < D_d; i++)
                {
                    tr_d += Gtot[(size_t) i * D_d + i];
                }
                tr_d /= (double) D_d;
                if (tr_d <= 1.0e-26)
                {
                    continue;
                }

                double dx_n2 = (tops != NULL && tops->ready && m < tops->n_modes)
                                   ? (double) tops->row_dx_n2[m]
                                   : 0.0;
                double dy_n2 = (tops != NULL && tops->ready && m < tops->n_modes)
                                   ? (double) tops->row_dy_n2[m]
                                   : 0.0;
                double ch_n2[3]     = { 1.0, dx_n2, dy_n2 };
                double diag_floor_v = 1.0e-3 * tr_d;
                double lam_v        = lam_base;
                double lam_ok       = lam_base;
                int    solved_v     = 0;

                for (int attempt = 0; attempt < 10; attempt++)
                {
                    memcpy(Ad, Gtot, sizeof(double) * dd2);
                    for (uint32_t i = 0u; i < D_d; i++)
                    {
                        double gi = Gtot[(size_t) i * D_d + i];
                        double di = (gi > diag_floor_v) ? gi : diag_floor_v;
                        Ad[(size_t) i * D_d + i] += lam_v * di;
                    }
                    memcpy(vd, rtot, sizeof(double) * D_d);
                    if (LAPACKE_dpotrf(LAPACK_ROW_MAJOR, 'L', (lapack_int) D_d, Ad,
                                       (lapack_int) D_d) != 0)
                    {
                        lam_v *= 4.0;
                        continue;
                    }
                    if (LAPACKE_dpotrs(LAPACK_ROW_MAJOR, 'L', (lapack_int) D_d, 1, Ad,
                                       (lapack_int) D_d, vd, 1) != 0)
                    {
                        lam_v *= 4.0;
                        continue;
                    }
                    double n2_eff = 0.0;
                    for (uint32_t c = 0u; c < 3u; c++)
                    {
                        const double *vc = &vd[(size_t) c * P];
                        double       *wc = &wpos[(size_t) c * P];
                        double        cm = 0.0;
                        for (uint32_t k = 0u; k < P; k++)
                        {
                            cm += vc[k];
                        }
                        cm       *= inv_p;
                        double s2 = 0.0;
                        for (uint32_t k = 0u; k < P; k++)
                        {
                            double wk = vc[k] - cm;
                            wc[k]     = wk;
                            s2       += wk * wk;
                        }
                        n2_eff += ch_n2[c] * s2;
                    }
                    solved_v = 1;
                    lam_ok   = lam_v;
                    if (n2_eff <= vel_n2cap)
                    {
                        break;
                    }
                    lam_v *= 2.5;
                }
                if (!solved_v)
                {
                    continue;
                }

                /* Exact empirical-leverage James-Stein shrinkage (zeroes noise-only modes) */
                double df_eff = (double) (D_d - 3u);
                if (LAPACKE_dpotri(LAPACK_ROW_MAJOR, 'L', (lapack_int) D_d, Ad,
                                   (lapack_int) D_d) == 0)
                {
                    if (has_prior_m > 0)
                    {
                        double tr_ag = 0.0;
                        for (uint32_t i = 0u; i < D_d; i++)
                        {
                            tr_ag += Ad[(size_t) i * D_d + i] * Gd[(size_t) i * D_d + i];
                            for (uint32_t j = 0u; j < i; j++)
                            {
                                tr_ag +=
                                    2.0 * Ad[(size_t) i * D_d + j] * Gd[(size_t) i * D_d + j];
                            }
                        }
                        df_eff = tr_ag;
                    }
                    else
                    {
                        double tr_li = 0.0;
                        for (uint32_t i = 0u; i < D_d; i++)
                        {
                            double gi = Gd[(size_t) i * D_d + i];
                            double di = (gi > diag_floor_v) ? gi : diag_floor_v;
                            tr_li    += (lam_ok * di) * Ad[(size_t) i * D_d + i];
                        }
                        df_eff = (double) D_d - tr_li;
                    }
                    if (df_eff < 1.0)
                    {
                        df_eff = 1.0;
                    }
                    if (df_eff > (double) (D_d - 3u))
                    {
                        df_eff = (double) (D_d - 3u);
                    }
                }
                cblas_dsymv(CblasRowMajor, CblasLower, (int) D_d, 1.0, Gd, (int) D_d, vd, 1, 0.0,
                            Gv, 1);
                double vr  = 0.0;
                double vGv = 0.0;
                for (uint32_t i = 0u; i < D_d; i++)
                {
                    vr  += vd[i] * rd[i];
                    vGv += vd[i] * Gv[i];
                }
                double res2 = y2 - 2.0 * vr + vGv;
                if (res2 < 0.0)
                {
                    res2 = 0.0;
                }
                double vGtotv = vGv;
                if (has_prior_m > 0)
                {
                    cblas_dsymv(CblasRowMajor, CblasLower, (int) D_d, 1.0, Gtot, (int) D_d, vd, 1,
                                0.0, Gv, 1);
                    vGtotv = 0.0;
                    for (uint32_t i = 0u; i < D_d; i++)
                    {
                        vGtotv += vd[i] * Gv[i];
                    }
                }
                double dof_den = ((double) nrows_v > df_eff + 1.0)
                                     ? ((double) nrows_v - df_eff)
                                     : 1.0;
                double sig2_e  = res2 / dof_den;
                double js_mult = 1.5 + 3.0 / sqrt(df_eff);
                double alpha_s =
                    (vGtotv > 1.0e-30) ? (1.0 - js_mult * df_eff * sig2_e / vGtotv) : 0.0;
                if (alpha_s <= 0.0)
                {
                    continue;
                }
                double sc = alpha_s;
                double n2 = 0.0;
                for (uint32_t c = 0u; c < 3u; c++)
                {
                    const double *wc = &wpos[(size_t) c * P];
                    double        s2 = 0.0;
                    for (uint32_t k = 0u; k < P; k++)
                    {
                        double wk = sc * wc[k];
                        s2       += wk * wk;
                    }
                    n2 += ch_n2[c] * s2;
                }
                if (n2 > hard_vn2)
                {
                    sc *= sqrt(hard_vn2 / n2);
                }
                float *vout = &w_vel_stage_out[(size_t) m * stride];
                for (uint32_t i = 0u; i < 3u * P; i++)
                {
                    vout[i] = (float) (sc * wpos[i]);
                }
            }
        }
        free(wpos);
        free(Gv);
        free(vd);
        free(Rp);
        free(rtot);
        free(rd);
        free(Gp);
        free(Ad);
        free(Gtot);
        free(Gd);
        free(yv);
        free(Xd);
    }
    return sum_var_v;
}

int eofpf_trans_solve_all(const EOFPF_SOLVER_CFG *cfg,
                          const EOFPF_WORKSPACE  *ws,
                          const EOFPF_TRANS_OPS  *tops,
                          EOFPF_TRANS_WS         *tws,
                          const EOFPF_TRANS_GRAM *tg,
                          EOFPF_TRANS_PHYS       *tphys,
                          const double            desc_now[EOFPF_REG_DIM],
                          const float            *hist_x,
                          uint32_t                n_valid,
                          uint32_t                n_added,
                          double                  lo_perp_mult,
                          float                  *w_stage_out,
                          float                  *w_lo_stage_out,
                          float                  *w_vel_stage_out,
                          EOFPF_SOLVE_STATS      *stats_out)
{
    if (cfg == NULL || ws == NULL || tops == NULL || tws == NULL || w_stage_out == NULL ||
        stats_out == NULL)
    {
        return 0;
    }

    uint32_t P         = cfg->P;
    uint32_t D_m       = 3u * P;
    uint32_t NBmode    = cfg->NBmode;
    uint32_t stride    = cfg->stride;
    uint32_t eff_modes = cfg->eff_modes;
    int      use_gram  = cfg->use_gram && (tg != NULL) && (tg->k_used > 0u);
    if (use_gram && eff_modes > tg->eff_modes)
    {
        eff_modes = tg->eff_modes;
    }

    uint32_t n_lo_eff = (w_lo_stage_out != NULL && tws->n_lo >= 2u) ? tws->n_lo : 0u;
    if (use_gram && n_lo_eff > tg->n_lo)
    {
        n_lo_eff = tg->n_lo;
    }
    if (n_lo_eff > eff_modes)
    {
        n_lo_eff = eff_modes;
    }
    if (n_lo_eff < 2u)
    {
        n_lo_eff = 0u;
    }
    if (lo_perp_mult < 1.0)
    {
        lo_perp_mult = 1.0;
    }

    uint32_t t0_idx = cfg->use_fx ? (cfg->fx_t0 + P - 1u) : (P - 1u);
    uint32_t t1_idx = cfg->use_fx ? n_valid : ((n_valid > cfg->lat_i + 1u)
                                                   ? (n_valid - cfg->lat_i - 1u)
                                                   : 0u);
    uint32_t nrows  = (t1_idx > t0_idx) ? (t1_idx - t0_idx) : 0u;
    if (!use_gram && nrows < 32u)
    {
        return 0;
    }

    memset(stats_out, 0, sizeof(*stats_out));
    memset(w_stage_out, 0, sizeof(float) * (size_t) NBmode * stride);
    if (w_lo_stage_out != NULL && tws->n_lo > 0u)
    {
        memset(w_lo_stage_out, 0, sizeof(float) * (size_t) tws->n_lo * tws->n_lo * P);
    }

    double wk_arr[EOFPF_REG_MAX_K];
    double w_emp    = (double) nrows;
    double tot_y2   = 0.0;
    double tot_zoh2 = 0.0;
    double tot_mean = 0.0;
    if (use_gram)
    {
        double w_tot_all = 0.0;
        tg_compute_weights(tg, desc_now, cfg->regime_kappa, cfg->regime_bw, 1, wk_arr, NULL, &w_emp,
                           &w_tot_all);
        if (w_emp <= 1.0)
        {
            return 0;
        }
        for (uint32_t k = 0; k < tg->k_used; k++)
        {
            tot_y2   += wk_arr[k] * tg->y2_sum[k];
            tot_zoh2 += wk_arr[k] * tg->zoh2_sum[k];
        }
    }
    stats_out->w_eff_b0 = w_emp;

    const float *hist_fm = ws->hist_fm;
    const float *hist_gx = tws->hist_gx;
    const float *hist_gy = tws->hist_gy;
    int          use_fx  = cfg->use_fx;
    uint32_t     lat_i   = cfg->lat_i;
    double       lat_a   = cfg->lat_a;

    double tot_wr    = 0.0;
    double tot_wGw   = 0.0;
    double tot_etot  = 0.0;
    double tot_eoff  = 0.0;
    double lam_m0    = cfg->reg_init;
    size_t dm2       = (size_t) D_m * D_m;
    uint32_t pm1     = (P > 1u) ? (P - 1u) : 1u;
    uint32_t dd3     = 3u * pm1;

    /* 0. Optional standalone pooled-velocity fallback (only if wl_layers SHM is absent)
     *    followed by leave-last-chunk-out OOS selection of adaptive wind-anchored N_prior */
    if (tphys != NULL && tphys->ready && !tphys->has_wl_layers && cfg->n_prior > 0.0)
    {
        trans_update_bulk_vel_fallback(cfg, ws, tws, tg, tphys, wk_arr, hist_x, t0_idx, t1_idx,
                                       eff_modes, use_gram);
    }
    double n_prior_eff     = trans_select_n_prior_oos(cfg, ws, tops, tws, tg, tphys, wk_arr, w_emp,
                                                      hist_x, t0_idx, t1_idx, n_added, eff_modes,
                                                      use_gram);
    stats_out->n_prior_eff = n_prior_eff;
    int use_tphys          = (tphys != NULL && tphys->has_layers && n_prior_eff > 0.0);

    /* 1. Solve independent [Self, Dx, Dy] modes m = n_lo_eff .. eff_modes - 1 */
#pragma omp parallel reduction(+ : tot_y2, tot_zoh2, tot_mean, tot_wr, tot_wGw, tot_etot, tot_eoff)
    {
        double *Gm    = (double *) malloc(sizeof(double) * dm2);
        double *Rm    = (double *) malloc(sizeof(double) * D_m);
        double *Gp    = use_tphys ? (double *) malloc(sizeof(double) * dm2) : NULL;
        double *Rp    = use_tphys ? (double *) malloc(sizeof(double) * D_m) : NULL;
        double *Gsol  = use_tphys ? (double *) malloc(sizeof(double) * dm2) : NULL;
        double *Rsol  = use_tphys ? (double *) malloc(sizeof(double) * D_m) : NULL;
        double *Xm    = (!use_gram) ? (double *) malloc(sizeof(double) * (size_t) nrows * D_m)
                                    : NULL;
        double *ym    = (!use_gram) ? (double *) malloc(sizeof(double) * nrows) : NULL;
        double *Gdd   = (double *) malloc(sizeof(double) * (size_t) dd3 * dd3);
        double *A_dd  = (double *) malloc(sizeof(double) * (size_t) dd3 * dd3);
        double *gd0   = (double *) malloc(sizeof(double) * dd3);
        double *rdy   = (double *) malloc(sizeof(double) * dd3);
        double *vpri  = (double *) malloc(sizeof(double) * dd3);
        double *dsc   = (double *) malloc(sizeof(double) * dd3);
        double *rhs2  = (double *) malloc(sizeof(double) * 2u * dd3);
        double *bvec  = (double *) malloc(sizeof(double) * dd3);
        double *vsol  = (double *) malloc(sizeof(double) * dd3);
        double *wpos  = (double *) malloc(sizeof(double) * D_m);
        double *Gw    = (double *) malloc(sizeof(double) * D_m);

        if (Gm && Rm && Gdd && A_dd && gd0 && rdy && vpri && dsc && rhs2 && bvec && vsol && wpos &&
            Gw && (use_gram || (Xm && ym)) && (!use_tphys || (Gp && Rp && Gsol && Rsol)))
        {
#pragma omp for schedule(static)
            for (uint32_t m = n_lo_eff; m < eff_modes; m++)
            {
                if (use_gram)
                {
                    memset(Gm, 0, sizeof(double) * dm2);
                    memset(Rm, 0, sizeof(double) * D_m);
                    for (uint32_t k = 0; k < tg->k_used; k++)
                    {
                        double wk = wk_arr[k];
                        if (wk <= 0.0 || tg->w_eff[k] <= 0.0)
                        {
                            continue;
                        }
                        const double *gk = &tg->G[k][(size_t) m * dm2];
                        const double *rk = &tg->R[k][(size_t) m * D_m];
                        for (size_t i = 0; i < dm2; i++)
                        {
                            Gm[i] += wk * gk[i];
                        }
                        for (uint32_t i = 0; i < D_m; i++)
                        {
                            Rm[i] += wk * rk[i];
                        }
                    }
                }
                else
                {
                    double my1 = 0.0;
                    double my2 = 0.0;
                    double mz2 = 0.0;
                    for (uint32_t r = 0; r < nrows; r++)
                    {
                        uint32_t tk = t0_idx + r;
                        double   yv;
                        if (use_fx)
                        {
                            yv = (double) hist_fm[(size_t) tk * NBmode + m];
                        }
                        else
                        {
                            double y0 = (double) hist_fm[(size_t) (tk + lat_i) * NBmode + m];
                            double y1 = (double) hist_fm[(size_t) (tk + lat_i + 1u) * NBmode + m];
                            yv        = (1.0 - lat_a) * y0 + lat_a * y1;
                        }
                        double x0 = (double) hist_x[(size_t) tk * NBmode + m];
                        double dz = yv - x0;
                        ym[r]     = yv;
                        my1      += yv;
                        my2      += yv * yv;
                        mz2      += dz * dz;

                        double *xr = &Xm[(size_t) r * D_m];
                        for (uint32_t k = 0; k < P; k++)
                        {
                            size_t off     = (size_t) (tk - k) * NBmode + m;
                            xr[k]          = (double) hist_x[off];
                            xr[P + k]      = (double) hist_gx[off];
                            xr[2u * P + k] = (double) hist_gy[off];
                        }
                    }
                    double mu = my1 / (double) nrows;
                    tot_y2   += my2;
                    tot_zoh2 += mz2;
                    tot_mean += mu * mu;

                    cblas_dsyrk(CblasRowMajor, CblasLower, CblasTrans, (int) D_m, (int) nrows, 1.0,
                                Xm, (int) D_m, 0.0, Gm, (int) D_m);
                    for (uint32_t i = 0; i < D_m; i++)
                    {
                        for (uint32_t j = 0; j < i; j++)
                        {
                            Gm[(size_t) j * D_m + i] = Gm[(size_t) i * D_m + j];
                        }
                    }
                    cblas_dgemv(CblasRowMajor, CblasTrans, (int) nrows, (int) D_m, 1.0, Xm,
                                (int) D_m, ym, 1, 0.0, Rm, 1);
                }

                double dx_n2 = (tops->ready && m < tops->n_modes) ? (double) tops->row_dx_n2[m]
                                                                  : 0.0;
                double dy_n2 = (tops->ready && m < tops->n_modes) ? (double) tops->row_dy_n2[m]
                                                                  : 0.0;
                double ch_n2[3]  = { 1.0, dx_n2, dy_n2 };
                double ch_reg[3] = { 1.0, 1.0, 1.0 };
                double lam_u     = cfg->reg_init;
                double e_self    = 0.0;
                double e_off     = 0.0;

                const double *G_use = Gm;
                const double *R_use = Rm;
                double        w_use = w_emp;
                if (use_tphys && eofpf_trans_phys_assemble_mode(tphys, m, Gm, D_m, w_emp, Gp, Rp))
                {
                    for (size_t i = 0; i < dm2; i++)
                    {
                        Gsol[i] = Gm[i] + n_prior_eff * Gp[i];
                    }
                    for (uint32_t i = 0u; i < D_m; i++)
                    {
                        Rsol[i] = Rm[i] + n_prior_eff * Rp[i];
                    }
                    G_use = Gsol;
                    R_use = Rsol;
                    w_use = w_emp + n_prior_eff;
                }

                (void) trans_solve_nch_mode(cfg, 3u, P, G_use, R_use, ch_n2, ch_reg, w_use, Gdd,
                                            A_dd, gd0, rdy, vpri, dsc, rhs2, bvec, vsol, wpos,
                                            &lam_u, &e_self, &e_off);
                if (m == 0u)
                {
                    lam_m0 = lam_u;
                }

                cblas_dsymv(CblasRowMajor, CblasLower, (int) D_m, 1.0, Gm, (int) D_m, wpos, 1, 0.0,
                            Gw, 1);
                double wr  = 0.0;
                double wGw = 0.0;
                for (uint32_t i = 0; i < D_m; i++)
                {
                    wr  += wpos[i] * Rm[i];
                    wGw += wpos[i] * Gw[i];
                }
                tot_wr   += wr;
                tot_wGw  += wGw;
                tot_etot += (e_self + e_off);
                tot_eoff += e_off;

                float *row_out = &w_stage_out[(size_t) m * stride];
                for (uint32_t i = 0; i < D_m; i++)
                {
                    row_out[i] = (float) wpos[i];
                }
            }
        }
        free(Gw);
        free(wpos);
        free(vsol);
        free(bvec);
        free(rhs2);
        free(dsc);
        free(vpri);
        free(rdy);
        free(gd0);
        free(A_dd);
        free(Gdd);
        free(ym);
        free(Xm);
        free(Rsol);
        free(Gsol);
        free(Rp);
        free(Gp);
        free(Rm);
        free(Gm);
    }

    /* 2. Optional anisotropically regularized low-order core (m = 0 .. n_lo_eff - 1) */
    if (n_lo_eff >= 2u)
    {
        uint32_t D_lo      = n_lo_eff * P;
        uint32_t two_p     = 2u * P;
        uint32_t n_ch_lo   = n_lo_eff + 2u;
        uint32_t D_full    = n_ch_lo * P;
        uint32_t Dd_full   = n_ch_lo * pm1;
        size_t   lg_stride = (size_t) D_lo * two_p;

        double *G_lo_b = (double *) calloc((size_t) D_lo * D_lo, sizeof(double));
        double *R_lo_b = (double *) calloc((size_t) D_lo * n_lo_eff, sizeof(double));
        double *G_lg_b = (double *) calloc((size_t) n_lo_eff * lg_stride, sizeof(double));
        double *G_xy_b = (double *) calloc((size_t) n_lo_eff * two_p * two_p, sizeof(double));
        double *R_xy_b = (double *) calloc((size_t) n_lo_eff * two_p, sizeof(double));

        int lo_gram_ok = (G_lo_b && R_lo_b && G_lg_b && G_xy_b && R_xy_b);
        if (lo_gram_ok)
        {
            if (use_gram)
            {
                for (uint32_t k = 0; k < tg->k_used; k++)
                {
                    double wk = wk_arr[k];
                    if (wk <= 0.0 || tg->w_eff[k] <= 0.0)
                    {
                        continue;
                    }
                    for (size_t i = 0; i < (size_t) D_lo * D_lo; i++)
                    {
                        G_lo_b[i] += wk * tg->G_lo[k][i];
                    }
                    for (size_t i = 0; i < (size_t) D_lo * n_lo_eff; i++)
                    {
                        R_lo_b[i] += wk * tg->R_lo[k][i];
                    }
                    for (size_t i = 0; i < (size_t) n_lo_eff * lg_stride; i++)
                    {
                        G_lg_b[i] += wk * tg->G_lg[k][i];
                    }
                    for (uint32_t m = 0; m < n_lo_eff; m++)
                    {
                        const double *gm = &tg->G[k][(size_t) m * dm2];
                        const double *rm = &tg->R[k][(size_t) m * D_m];
                        double       *dg = &G_xy_b[(size_t) m * two_p * two_p];
                        double       *dr = &R_xy_b[(size_t) m * two_p];
                        for (uint32_t i = 0; i < two_p; i++)
                        {
                            dr[i] += wk * rm[P + i];
                            for (uint32_t j = 0; j < two_p; j++)
                            {
                                dg[(size_t) i * two_p + j] +=
                                    wk * gm[(size_t) (P + i) * D_m + (P + j)];
                            }
                        }
                    }
                }
            }
            else
            {
                double *X_lo = (double *) malloc(sizeof(double) * (size_t) nrows * D_lo);
                double *Y_lo = (double *) malloc(sizeof(double) * (size_t) nrows * n_lo_eff);
                double *G_xy = (double *) malloc(sizeof(double) * (size_t) nrows * two_p);
                if (X_lo && Y_lo && G_xy)
                {
                    double lo_y2   = 0.0;
                    double lo_zoh2 = 0.0;
                    double lo_y1[EOFPF_TRANS_MAX_NLO];
                    memset(lo_y1, 0, sizeof(lo_y1));
                    for (uint32_t r = 0; r < nrows; r++)
                    {
                        uint32_t tk = t0_idx + r;
                        double  *xr = &X_lo[(size_t) r * D_lo];
                        double  *yr = &Y_lo[(size_t) r * n_lo_eff];
                        for (uint32_t j = 0; j < n_lo_eff; j++)
                        {
                            double yv;
                            if (use_fx)
                            {
                                yv = (double) hist_fm[(size_t) tk * NBmode + j];
                            }
                            else
                            {
                                double y0 = (double) hist_fm[(size_t) (tk + lat_i) * NBmode + j];
                                double y1 = (double) hist_fm[(size_t) (tk + lat_i + 1u) * NBmode +
                                                             j];
                                yv        = (1.0 - lat_a) * y0 + lat_a * y1;
                            }
                            double dz = yv - (double) hist_x[(size_t) tk * NBmode + j];
                            yr[j]     = yv;
                            lo_y1[j] += yv;
                            lo_y2    += yv * yv;
                            lo_zoh2  += dz * dz;
                            double *xj = &xr[(size_t) j * P];
                            for (uint32_t k = 0; k < P; k++)
                            {
                                xj[k] = (double) hist_x[(size_t) (tk - k) * NBmode + j];
                            }
                        }
                    }
                    tot_y2   += lo_y2;
                    tot_zoh2 += lo_zoh2;
                    for (uint32_t j = 0; j < n_lo_eff; j++)
                    {
                        double mu = lo_y1[j] / (double) nrows;
                        tot_mean += mu * mu;
                    }

                    cblas_dsyrk(CblasRowMajor, CblasLower, CblasTrans, (int) D_lo, (int) nrows, 1.0,
                                X_lo, (int) D_lo, 0.0, G_lo_b, (int) D_lo);
                    for (uint32_t i = 0; i < D_lo; i++)
                    {
                        for (uint32_t j = 0; j < i; j++)
                        {
                            G_lo_b[(size_t) j * D_lo + i] = G_lo_b[(size_t) i * D_lo + j];
                        }
                    }
                    cblas_dgemm(CblasRowMajor, CblasTrans, CblasNoTrans, (int) D_lo, (int) n_lo_eff,
                                (int) nrows, 1.0, X_lo, (int) D_lo, Y_lo, (int) n_lo_eff, 0.0,
                                R_lo_b, (int) n_lo_eff);

                    for (uint32_t m = 0; m < n_lo_eff; m++)
                    {
                        for (uint32_t r = 0; r < nrows; r++)
                        {
                            uint32_t tk = t0_idx + r;
                            double  *gr = &G_xy[(size_t) r * two_p];
                            for (uint32_t k = 0; k < P; k++)
                            {
                                size_t off = (size_t) (tk - k) * NBmode + m;
                                gr[k]      = (double) hist_gx[off];
                                gr[P + k]  = (double) hist_gy[off];
                            }
                        }
                        double *dg_lg = &G_lg_b[(size_t) m * lg_stride];
                        double *dg_xy = &G_xy_b[(size_t) m * two_p * two_p];
                        double *dr_xy = &R_xy_b[(size_t) m * two_p];
                        cblas_dgemm(CblasRowMajor, CblasTrans, CblasNoTrans, (int) D_lo,
                                    (int) two_p, (int) nrows, 1.0, X_lo, (int) D_lo, G_xy,
                                    (int) two_p, 0.0, dg_lg, (int) two_p);
                        cblas_dsyrk(CblasRowMajor, CblasLower, CblasTrans, (int) two_p, (int) nrows,
                                    1.0, G_xy, (int) two_p, 0.0, dg_xy, (int) two_p);
                        for (uint32_t i = 0; i < two_p; i++)
                        {
                            for (uint32_t j = 0; j < i; j++)
                            {
                                dg_xy[(size_t) j * two_p + i] = dg_xy[(size_t) i * two_p + j];
                            }
                        }
                        for (uint32_t r = 0; r < nrows; r++)
                        {
                            double        yv = Y_lo[(size_t) r * n_lo_eff + m];
                            const double *gr = &G_xy[(size_t) r * two_p];
                            for (uint32_t i = 0; i < two_p; i++)
                            {
                                dr_xy[i] += gr[i] * yv;
                            }
                        }
                    }
                }
                else
                {
                    lo_gram_ok = 0;
                }
                free(G_xy);
                free(Y_lo);
                free(X_lo);
            }
        }

        if (lo_gram_ok)
        {
#pragma omp parallel reduction(+ : tot_wr, tot_wGw, tot_etot, tot_eoff)
            {
                double *Gm    = (double *) malloc(sizeof(double) * (size_t) D_full * D_full);
                double *Rm    = (double *) malloc(sizeof(double) * D_full);
                double *Gp    = use_tphys ? (double *) malloc(sizeof(double) * dm2) : NULL;
                double *Rp    = use_tphys ? (double *) malloc(sizeof(double) * D_m) : NULL;
                size_t  df2   = (size_t) D_full * D_full;
                double *Gsol  = use_tphys ? (double *) malloc(sizeof(double) * df2) : NULL;
                double *Rsol  = use_tphys ? (double *) malloc(sizeof(double) * D_full) : NULL;
                double *Gdd   = (double *) malloc(sizeof(double) * (size_t) Dd_full * Dd_full);
                double *A_dd  = (double *) malloc(sizeof(double) * (size_t) Dd_full * Dd_full);
                double *gd0   = (double *) malloc(sizeof(double) * Dd_full);
                double *rdy   = (double *) malloc(sizeof(double) * Dd_full);
                double *vpri  = (double *) malloc(sizeof(double) * Dd_full);
                double *dsc   = (double *) malloc(sizeof(double) * Dd_full);
                double *rhs2  = (double *) malloc(sizeof(double) * 2u * Dd_full);
                double *bvec  = (double *) malloc(sizeof(double) * Dd_full);
                double *vsol  = (double *) malloc(sizeof(double) * Dd_full);
                double *wpos  = (double *) malloc(sizeof(double) * D_full);
                double *Gw    = (double *) malloc(sizeof(double) * D_full);
                double *cn2   = (double *) malloc(sizeof(double) * n_ch_lo);
                double *creg  = (double *) malloc(sizeof(double) * n_ch_lo);

                if (Gm && Rm && Gdd && A_dd && gd0 && rdy && vpri && dsc && rhs2 && bvec && vsol &&
                    wpos && Gw && cn2 && creg && (!use_tphys || (Gp && Rp && Gsol && Rsol)))
                {
#pragma omp for schedule(static)
                    for (uint32_t m = 0; m < n_lo_eff; m++)
                    {
                        /* Channel mapping:
                         *   ch 0         : mode m (Self)
                         *   ch 1, 2      : gx_m, gy_m
                         *   ch 3..n_lo+1 : other low-order modes j != m */
                        uint32_t ch_mode[EOFPF_TRANS_MAX_NLO + 2u];
                        ch_mode[0] = m;
                        ch_mode[1] = UINT32_MAX;     /* gx_m */
                        ch_mode[2] = UINT32_MAX - 1; /* gy_m */
                        uint32_t ci = 3u;
                        for (uint32_t j = 0; j < n_lo_eff; j++)
                        {
                            if (j != m)
                            {
                                ch_mode[ci++] = j;
                            }
                        }

                        const double *glg_m = &G_lg_b[(size_t) m * lg_stride];
                        const double *gxy_m = &G_xy_b[(size_t) m * two_p * two_p];
                        const double *rxy_m = &R_xy_b[(size_t) m * two_p];

                        for (uint32_t c1 = 0; c1 < n_ch_lo; c1++)
                        {
                            uint32_t m1 = ch_mode[c1];
                            for (uint32_t k1 = 0; k1 < P; k1++)
                            {
                                uint32_t r_idx = c1 * P + k1;
                                if (m1 < n_lo_eff)
                                {
                                    Rm[r_idx] = R_lo_b[(size_t) (m1 * P + k1) * n_lo_eff + m];
                                }
                                else
                                {
                                    uint32_t go1 = (c1 == 1u) ? 0u : P;
                                    Rm[r_idx]    = rxy_m[go1 + k1];
                                }
                            }
                            for (uint32_t c2 = 0; c2 <= c1; c2++)
                            {
                                uint32_t m2 = ch_mode[c2];
                                for (uint32_t k1 = 0; k1 < P; k1++)
                                {
                                    uint32_t r_idx = c1 * P + k1;
                                    for (uint32_t k2 = 0; k2 < P; k2++)
                                    {
                                        uint32_t c_idx = c2 * P + k2;
                                        double   val   = 0.0;
                                        if (m1 < n_lo_eff && m2 < n_lo_eff)
                                        {
                                            val = G_lo_b[(size_t) (m1 * P + k1) * D_lo +
                                                         (m2 * P + k2)];
                                        }
                                        else if (m1 < n_lo_eff && m2 >= n_lo_eff)
                                        {
                                            uint32_t go2 = (c2 == 1u) ? 0u : P;
                                            val = glg_m[(size_t) (m1 * P + k1) * two_p + go2 + k2];
                                        }
                                        else if (m1 >= n_lo_eff && m2 < n_lo_eff)
                                        {
                                            uint32_t go1 = (c1 == 1u) ? 0u : P;
                                            val = glg_m[(size_t) (m2 * P + k2) * two_p + go1 + k1];
                                        }
                                        else
                                        {
                                            uint32_t go1 = (c1 == 1u) ? 0u : P;
                                            uint32_t go2 = (c2 == 1u) ? 0u : P;
                                            val = gxy_m[(size_t) (go1 + k1) * two_p + go2 + k2];
                                        }
                                        Gm[(size_t) r_idx * D_full + c_idx] = val;
                                        Gm[(size_t) c_idx * D_full + r_idx] = val;
                                    }
                                }
                            }
                        }

                        double dx_n2 = (tops->ready && m < tops->n_modes)
                                           ? (double) tops->row_dx_n2[m]
                                           : 0.0;
                        double dy_n2 = (tops->ready && m < tops->n_modes)
                                           ? (double) tops->row_dy_n2[m]
                                           : 0.0;
                        cn2[0]  = 1.0;
                        cn2[1]  = dx_n2;
                        cn2[2]  = dy_n2;
                        creg[0] = 1.0;
                        creg[1] = 1.0;
                        creg[2] = 1.0;
                        for (uint32_t c = 3u; c < n_ch_lo; c++)
                        {
                            cn2[c]  = 1.0;
                            creg[c] = lo_perp_mult;
                        }

                        double lam_u  = cfg->reg_init;
                        double e_self = 0.0;
                        double e_off  = 0.0;
                        const double *G_use = Gm;
                        const double *R_use = Rm;
                        double        w_use = w_emp;
                        if (use_tphys &&
                            eofpf_trans_phys_assemble_mode(tphys, m, Gm, D_full, w_emp, Gp, Rp))
                        {
                            memcpy(Gsol, Gm, sizeof(double) * (size_t) D_full * D_full);
                            memcpy(Rsol, Rm, sizeof(double) * D_full);
                            for (uint32_t i = 0u; i < D_m; i++)
                            {
                                Rsol[i] += n_prior_eff * Rp[i];
                                for (uint32_t j = 0u; j < D_m; j++)
                                {
                                    Gsol[(size_t) i * D_full + j] +=
                                        n_prior_eff * Gp[(size_t) i * D_m + j];
                                }
                            }
                            G_use = Gsol;
                            R_use = Rsol;
                            w_use = w_emp + n_prior_eff;
                        }
                        (void) trans_solve_nch_mode(cfg, n_ch_lo, P, G_use, R_use, cn2, creg, w_use,
                                                    Gdd, A_dd, gd0, rdy, vpri, dsc, rhs2, bvec,
                                                    vsol, wpos, &lam_u, &e_self, &e_off);
                        if (m == 0u)
                        {
                            lam_m0 = lam_u;
                        }

                        cblas_dsymv(CblasRowMajor, CblasLower, (int) D_full, 1.0, Gm, (int) D_full,
                                    wpos, 1, 0.0, Gw, 1);
                        double wr  = 0.0;
                        double wGw = 0.0;
                        for (uint32_t i = 0; i < D_full; i++)
                        {
                            wr  += wpos[i] * Rm[i];
                            wGw += wpos[i] * Gw[i];
                        }
                        tot_wr   += wr;
                        tot_wGw  += wGw;
                        tot_etot += (e_self + e_off);
                        tot_eoff += e_off;

                        /* Pack Self, Dx, Dy into eofPFmat; cross modes j != m into eofPFmat_lo */
                        float *row_out = &w_stage_out[(size_t) m * stride];
                        for (uint32_t i = 0; i < D_m; i++)
                        {
                            row_out[i] = (float) wpos[i];
                        }
                        float *lo_row = &w_lo_stage_out[(size_t) m * D_lo];
                        memset(lo_row, 0, sizeof(float) * D_lo);
                        for (uint32_t c = 3u; c < n_ch_lo; c++)
                        {
                            uint32_t      mj = ch_mode[c];
                            const double *wc = &wpos[(size_t) c * P];
                            for (uint32_t k = 0; k < P; k++)
                            {
                                lo_row[(size_t) k * n_lo_eff + mj] = (float) wc[k];
                            }
                        }
                    }
                }
                free(creg);
                free(cn2);
                free(Gw);
                free(wpos);
                free(vsol);
                free(bvec);
                free(rhs2);
                free(dsc);
                free(vpri);
                free(rdy);
                free(gd0);
                free(A_dd);
                free(Gdd);
                free(Rsol);
                free(Gsol);
                free(Rp);
                free(Gp);
                free(Rm);
                free(Gm);
            }
        }

        free(R_xy_b);
        free(G_xy_b);
        free(G_lg_b);
        free(R_lo_b);
        free(G_lo_b);
    }

    double inv_w    = 1.0 / ((w_emp > 1.0) ? w_emp : 1.0);
    double tot_prd2 = tot_y2 - 2.0 * tot_wr + tot_wGw;
    if (tot_prd2 < 0.0)
    {
        tot_prd2 = 0.0;
    }
    double vol = tot_y2 * inv_w - (use_gram ? 0.0 : tot_mean);
    if (vol < 0.0)
    {
        vol = 0.0;
    }
    stats_out->sum_var_ol   = vol;
    stats_out->sum_var_zoh  = tot_zoh2 * inv_w;
    stats_out->sum_var_pred = tot_prd2 * inv_w;
    stats_out->sum_e_tot    = tot_etot;
    stats_out->sum_e_off    = tot_eoff;
    stats_out->last_lam     = (float) lam_m0;
    if (cfg->mr_on && w_vel_stage_out != NULL)
    {
        double np_vel = 0.0;
        if (tphys != NULL && tphys->has_layers && cfg->n_prior > 0.0)
        {
            if (tphys->has_wl_layers)
            {
                np_vel = 0.5 * cfg->n_prior;
            }
            else if (n_prior_eff > 0.0)
            {
                np_vel = 0.5 * n_prior_eff;
            }
        }
        stats_out->sum_var_vel = trans_solve_vel_all(cfg, ws, tops, tws, tphys, np_vel, hist_x,
                                                     n_valid, eff_modes, w_vel_stage_out);
    }
    return 1;
}

/* ---------------------------------------------------------------------------
 * Strictly Out-of-Sample Evaluation & Publish Guard
 * --------------------------------------------------------------------------- */

int eofpf_trans_eval_oos(const EOFPF_SOLVER_CFG *cfg,
                         EOFPF_WORKSPACE        *ws,
                         const EOFPF_TRANS_OPS  *tops,
                         const EOFPF_TRANS_WS   *tws,
                         const EOFPF_DM_KERN    *dm_kern,
                         const float            *pf_mat,
                         const float            *pf_lo_mat,
                         uint32_t                n_lo,
                         uint32_t                t_start,
                         uint32_t                t_end,
                         uint32_t                P_need,
                         int                     compute_rho,
                         float                   prev_rms_pred,
                         EOFPF_OOS_METRICS      *out)
{
    uint32_t n_oos = (t_end > t_start) ? (t_end - t_start) : 0u;
    if (n_oos < 8u || pf_mat == NULL || tws == NULL || out == NULL)
    {
        return 0;
    }

    uint32_t     NBmode    = cfg->NBmode;
    uint32_t     eff_modes = cfg->eff_modes;
    uint32_t     P         = cfg->P;
    uint32_t     diag_tail = cfg->diag_tail;
    uint32_t     stride    = cfg->stride;
    uint32_t     lat_i     = cfg->lat_i;
    double       lat_a     = cfg->lat_a;
    float        lat_fr    = cfg->lat_fr;
    const float *hist_fm   = ws->hist_fm;
    const float *hist_fx   = ws->hist_fx;
    const float *hist_gx   = tws->hist_gx;
    const float *hist_gy   = tws->hist_gy;
    uint32_t     n_lo_use  = (pf_lo_mat != NULL && n_lo >= 2u) ? n_lo : 0u;
    if (n_lo_use > eff_modes)
    {
        n_lo_use = eff_modes;
    }

    if (cfg->use_fx && dm_kern != NULL && ws->u_oos_buf != NULL && ws->y_oos_buf != NULL)
    {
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

        uint32_t     hist_start = (u_t0 >= P_need - 1u) ? (u_t0 - (P_need - 1u)) : 0u;
        uint32_t     n_span     = t_end - hist_start;
        float       *gx_raw     = NULL;
        float       *gy_raw     = NULL;
        const float *gx_src     = hist_gx;
        const float *gy_src     = hist_gy;
        uint32_t     g_off_base = 0u;
        if (tops != NULL && tops->ready)
        {
            gx_raw = (float *) malloc(sizeof(float) * (size_t) n_span * NBmode);
            gy_raw = (float *) malloc(sizeof(float) * (size_t) n_span * NBmode);
            if (gx_raw && gy_raw)
            {
                eofpf_trans_apply_batch(tops, &hist_fm[(size_t) hist_start * NBmode], n_span,
                                        NBmode, gx_raw, gy_raw);
                gx_src     = gx_raw;
                gy_src     = gy_raw;
                g_off_base = hist_start;
            }
        }

        memset(ws->u_oos_buf, 0, sizeof(float) * (size_t) n_u * NBmode);
#pragma omp parallel for schedule(static)
        for (uint32_t m = 0; m < eff_modes; m++)
        {
            const float *row    = &pf_mat[(size_t) m * stride];
            const float *w_self = row;
            const float *w_gx   = row + P;
            const float *w_gy   = row + 2u * P;
            const float *w_tail = row + 3u * P;
            const float *lo_row = (m < n_lo_use) ? &pf_lo_mat[(size_t) m * n_lo_use * P] : NULL;
            for (uint32_t r = 0; r < n_u; r++)
            {
                uint32_t tk = u_t0 + r;
                double   up = 0.0;
                for (uint32_t k = 0; k < P; k++)
                {
                    size_t foff = (size_t) (tk - k) * NBmode + m;
                    size_t goff = (size_t) (tk - k - g_off_base) * NBmode + m;
                    up         += (double) w_self[k] * (double) hist_fm[foff] +
                                  (double) w_gx[k] * (double) gx_src[goff] +
                                  (double) w_gy[k] * (double) gy_src[goff];
                }
                for (uint32_t kt = 0; kt < diag_tail; kt++)
                {
                    up += (double) w_tail[kt] *
                          (double) hist_fm[(size_t) (tk - (P + kt)) * NBmode + m];
                }
                if (lo_row != NULL)
                {
                    for (uint32_t k = 0; k < P; k++)
                    {
                        const float *ak = &hist_fm[(size_t) (tk - k) * NBmode];
                        const float *lk = &lo_row[(size_t) k * n_lo_use];
                        for (uint32_t j = 0; j < n_lo_use; j++)
                        {
                            up += (double) lk[j] * (double) ak[j];
                        }
                    }
                }
                ws->u_oos_buf[(size_t) r * NBmode + m] = (float) up;
            }
        }
        free(gy_raw);
        free(gx_raw);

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

    uint32_t d_ceil = (uint32_t) ceil((double) lat_fr - 1.0e-4);
    if (d_ceil < 1u)
    {
        d_ceil = 1u;
    }
    uint32_t b0_lim     = (32u < eff_modes) ? 32u : eff_modes;
    double   oos_zoh2   = 0.0;
    double   oos_prd2   = 0.0;
    double   b0_rho_num = 0.0;
    double   b0_rho_den = 0.0;

#pragma omp parallel for schedule(static) reduction(+ : oos_zoh2, oos_prd2, b0_rho_num, b0_rho_den)
    for (uint32_t m = 0; m < eff_modes; m++)
    {
        const float *row    = &pf_mat[(size_t) m * stride];
        const float *w_self = row;
        const float *w_gx   = row + P;
        const float *w_gy   = row + 2u * P;
        const float *w_tail = row + 3u * P;
        const float *lo_row = (m < n_lo_use) ? &pf_lo_mat[(size_t) m * n_lo_use * P] : NULL;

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
            for (uint32_t k = 0; k < P; k++)
            {
                size_t off = (size_t) (tk - k) * NBmode + m;
                pred      += (double) w_self[k] * (double) hist_fm[off] +
                             (double) w_gx[k] * (double) hist_gx[off] +
                             (double) w_gy[k] * (double) hist_gy[off];
            }
            for (uint32_t kt = 0; kt < diag_tail; kt++)
            {
                pred += (double) w_tail[kt] *
                        (double) hist_fm[(size_t) (tk - (P + kt)) * NBmode + m];
            }
            if (lo_row != NULL)
            {
                for (uint32_t k = 0; k < P; k++)
                {
                    const float *ak = &hist_fm[(size_t) (tk - k) * NBmode];
                    const float *lk = &lo_row[(size_t) k * n_lo_use];
                    for (uint32_t j = 0; j < n_lo_use; j++)
                    {
                        pred += (double) lk[j] * (double) ak[j];
                    }
                }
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

int eofpf_trans_eval_live_oos(const EOFPF_SOLVER_CFG *cfg,
                              EOFPF_WORKSPACE        *ws,
                              const EOFPF_TRANS_OPS  *tops,
                              const EOFPF_TRANS_WS   *tws,
                              const EOFPF_DM_KERN    *dm_kern,
                              const float            *cur_pf,
                              const float            *cur_pf_lo,
                              uint32_t                n_lo,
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

    int rc = eofpf_trans_eval_oos(cfg, ws, tops, tws, dm_kern, cur_pf,
                                  (eof_active == 2u) ? cur_pf_lo : NULL,
                                  (eof_active == 2u) ? n_lo : 0u, t_start, t_end, P_need, 1,
                                  prev_rms_pred, out);
    return (rc > 0) ? 1 : 0;
}

int eofpf_trans_check_publish_guard(const EOFPF_SOLVER_CFG  *cfg,
                                    EOFPF_WORKSPACE         *ws,
                                    const EOFPF_TRANS_OPS   *tops,
                                    const EOFPF_TRANS_WS    *tws,
                                    const EOFPF_DM_KERN     *dm_kern,
                                    const EOFPF_OOS_METRICS *live_oos,
                                    uint32_t                 n_lo,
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
    if (cand_finite && n_lo >= 2u && tws->w_lo_stage != NULL)
    {
        size_t n_lo_elem = (size_t) n_lo * n_lo * cfg->P;
        for (size_t idx = 0; idx < n_lo_elem; idx++)
        {
            if (!isfinite(tws->w_lo_stage[idx]))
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

    float alpha = (n_updates == 0u || wind_switched_now) ? 1.0f : cfg->loopgain;
    if (alpha <= 0.0f || alpha > 1.0f)
    {
        alpha = 0.5f;
    }

    if (!skip_publish && cfg->oos_guard && n_updates > 0u && live_oos != NULL && live_oos->valid)
    {
        EOFPF_OOS_METRICS cand;
        memset(&cand, 0, sizeof(cand));
        int rc = eofpf_trans_eval_oos(cfg, ws, tops, tws, dm_kern, ws->w_stage,
                                      (n_lo >= 2u) ? tws->w_lo_stage : NULL, n_lo,
                                      live_oos->t_start, live_oos->t_end, live_oos->P_need, 0,
                                      0.0f, &cand);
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

/* ---------------------------------------------------------------------------
 * Regime Telemetry Table Formatting (Compatible with eof.html / eof_pf.py)
 * --------------------------------------------------------------------------- */

int32_t eofpf_trans_update_regime_tables(const EOFPF_SOLVER_CFG *cfg,
                                         const EOFPF_TRANS_GRAM *tg,
                                         const double            desc_now[EOFPF_REG_DIM],
                                         uint8_t                 cur_desc_mode,
                                         uint32_t                n_valid,
                                         uint64_t                total_in_frames,
                                         uint32_t                eof_active,
                                         float                   w_prior_eff,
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
    if (cfg->use_gram && tg != NULL)
    {
        tg_compute_weights(tg, desc_now, cfg->regime_kappa, cfg->regime_bw, 0, wk_now, sh_now,
                           &w_emp_now, &w_tot_now);
    }
    else
    {
        memset(wk_now, 0, sizeof(wk_now));
        memset(sh_now, 0, sizeof(sh_now));
    }

    if (regtbl_arr != NULL)
    {
        memset(regtbl_arr, 0, sizeof(float) * (size_t) EOFPF_REGTBL_COLS * EOFPF_REG_MAX_K);
        if (cfg->use_gram && tg != NULL)
        {
            for (uint32_t k = 0; k < tg->k_used && k < EOFPF_REG_MAX_K; k++)
            {
                float *row = &regtbl_arr[(size_t) k * EOFPF_REGTBL_COLS];
                double we  = tg->w_eff[k];
                row[0]     = 1.0f;
                row[1]     = (float) tg->desc[k][0];
                row[2]     = (float) tg->desc[k][1];
                row[3]     = (float) tg->desc[k][2];
                row[4]     = (float) tg->desc[k][3];
                row[5]     = (float) we;
                row[6]     = (float) tg->cum_frames[k];
                row[7]     = (float) wk_now[k];
                row[8]     = (float) sh_now[k];
                row[9]     = (we > 1.0e-9 && tg->y2_sum[k] > 0.0)
                                 ? (float) sqrt(tg->y2_sum[k] / we)
                                 : 0.0f;
                row[10]    = (we > 1.0e-9 && tg->zoh2_sum[k] > 0.0)
                                 ? (float) sqrt(tg->zoh2_sum[k] / we)
                                 : 0.0f;
                row[11]    = (float) tg->n_assigns[k];
                row[12]    = (float) tg->first_frame[k];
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
        hrow[2]  = (float) ((cfg->use_gram && tg != NULL) ? tg->k_used : 0u);
        hrow[3]  = (float) ((cfg->use_gram && tg != NULL) ? (int32_t) tg->cur_k : -1);
        hrow[4]  = (float) desc_now[0];
        hrow[5]  = (float) desc_now[1];
        hrow[6]  = (float) desc_now[2];
        hrow[7]  = (float) desc_now[3];
        hrow[8]  = (float) cur_desc_mode;
        hrow[9]  = (float) w_emp_now;
        hrow[10] = w_prior_eff;
        hrow[11] = (float) w_tot_now;
        hrow[12] = var_red_pct;
        hrow[13] = var_red_oos;
        hrow[14] = overfit_ratio;
        hrow[15] = (float) wl_switches;
        if (cfg->use_gram && tg != NULL)
        {
            for (uint32_t k = 0; k < tg->k_used && k < EOFPF_REG_MAX_K; k++)
            {
                hrow[16u + k] = (float) sh_now[k];
                hrow[32u + k] = (float) tg->w_eff[k];
            }
        }
    }

    return cur_hist_row;
}
