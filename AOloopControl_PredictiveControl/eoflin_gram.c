// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    eoflin_gram.c
 * @brief   Extended-memory & regime-weighted Gram library core: lifecycle,
 *          discounting, anchor selection, accumulation, blending, weights,
 *          and slot compaction/merging (`algo/eoflin`).
 */

// MILK_CMAKE_MANDATE_LAPACKE
// MILK_CMAKE_REQUEST_BLAS
// MILK_CMAKE_REQUEST_CFITSIO

#ifdef _OPENMP
#    include <omp.h>
#endif
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "eoflin_gram_internal.h"

void eofpf_gram_free(EOFPF_GRAM_STATE *gs)
{
    if (gs == NULL)
    {
        return;
    }
    for (uint32_t k = 0; k < EOFPF_REG_MAX_K; k++)
    {
        free(gs->G[k]);
        free(gs->R[k]);
    }
    free(gs->g_off);
    free(gs->r_off);
    memset(gs, 0, sizeof(*gs));
}

int eofpf_gram_init(EOFPF_GRAM_STATE *gs,
                    uint32_t          eff_modes,
                    uint32_t          B,
                    uint32_t          P,
                    uint32_t          k_max)
{
    eofpf_gram_free(gs);
    if (k_max < 1u)
    {
        k_max = 1u;
    }
    if (k_max > EOFPF_REG_MAX_K)
    {
        k_max = EOFPF_REG_MAX_K;
    }
    uint32_t nblocks = (eff_modes + B - 1u) / B;
    gs->nblocks      = nblocks;
    gs->B            = B;
    gs->P            = P;
    gs->eff_modes    = eff_modes;
    gs->k_max        = k_max;
    gs->g_off        = (size_t *) calloc(nblocks, sizeof(size_t));
    gs->r_off        = (size_t *) calloc(nblocks, sizeof(size_t));
    if (!gs->g_off || !gs->r_off)
    {
        eofpf_gram_free(gs);
        return -1;
    }
    size_t go = 0;
    size_t ro = 0;
    for (uint32_t blk = 0; blk < nblocks; blk++)
    {
        uint32_t s0    = blk * B;
        uint32_t b     = (s0 + B <= eff_modes) ? B : (eff_modes - s0);
        uint32_t D     = P * b;
        gs->g_off[blk] = go;
        gs->r_off[blk] = ro;
        go            += (size_t) D * D;
        ro            += (size_t) D * b;
    }
    gs->g_tot = go;
    gs->r_tot = ro;
    for (int i = 0; i < EOFPF_REG_DIM; i++)
    {
        gs->desc_scale[i] = 1.0;
    }
    gs->last_xfer.best_merge_i     = -1;
    gs->last_xfer.best_merge_j     = -1;
    gs->last_xfer.best_merge_ratio = 1.0e30;
    for (uint32_t k = 0; k < k_max; k++)
    {
        gs->G[k] = (double *) calloc(go, sizeof(double));
        gs->R[k] = (double *) calloc(ro, sizeof(double));
        if (!gs->G[k] || !gs->R[k])
        {
            eofpf_gram_free(gs);
            return -1;
        }
    }
    return 0;
}

void eofpf_gram_discount_all(EOFPF_GRAM_STATE *gs, double factor)
{
    if (gs == NULL || factor >= 0.999999)
    {
        return;
    }
    for (uint32_t k = 0; k < gs->k_used; k++)
    {
        gs->w_eff[k]        *= factor;
        gs->y2_sum[k]       *= factor;
        gs->zoh2_sum[k]     *= factor;
        gs->sub_y2_sum[k]   *= factor;
        gs->sub_zoh2_sum[k] *= factor;
        double *gk           = gs->G[k];
        double *rk           = gs->R[k];
        size_t  gt           = gs->g_tot;
        size_t  rt           = gs->r_tot;
#pragma omp parallel for schedule(static) if (gt > 65536)
        for (size_t i = 0; i < gt; i++)
        {
            gk[i] *= factor;
        }
#pragma omp parallel for schedule(static) if (rt > 65536)
        for (size_t i = 0; i < rt; i++)
        {
            rk[i] *= factor;
        }
    }
}

void eofpf_gram_compact_drop(EOFPF_GRAM_STATE *gs, uint32_t drop_k)
{
    if (drop_k >= gs->k_used || gs->k_used <= 1u)
    {
        return;
    }
    double *g_freed = gs->G[drop_k];
    double *r_freed = gs->R[drop_k];
    for (uint32_t k = drop_k; k + 1u < gs->k_used; k++)
    {
        memcpy(gs->desc[k], gs->desc[k + 1u], sizeof(double) * EOFPF_REG_DIM);
        gs->w_eff[k]        = gs->w_eff[k + 1u];
        gs->y2_sum[k]       = gs->y2_sum[k + 1u];
        gs->zoh2_sum[k]     = gs->zoh2_sum[k + 1u];
        gs->sub_y2_sum[k]   = gs->sub_y2_sum[k + 1u];
        gs->sub_zoh2_sum[k] = gs->sub_zoh2_sum[k + 1u];
        gs->cum_frames[k]   = gs->cum_frames[k + 1u];
        gs->n_assigns[k]    = gs->n_assigns[k + 1u];
        gs->first_frame[k]  = gs->first_frame[k + 1u];
        gs->last_visit[k]   = gs->last_visit[k + 1u];
        gs->desc_mode[k]    = gs->desc_mode[k + 1u];
        gs->G[k]            = gs->G[k + 1u];
        gs->R[k]            = gs->R[k + 1u];
    }
    uint32_t last = gs->k_used - 1u;
    gs->G[last]   = g_freed;
    gs->R[last]   = r_freed;
    memset(gs->G[last], 0, sizeof(double) * gs->g_tot);
    memset(gs->R[last], 0, sizeof(double) * gs->r_tot);
    memset(gs->desc[last], 0, sizeof(double) * EOFPF_REG_DIM);
    gs->w_eff[last]        = 0.0;
    gs->y2_sum[last]       = 0.0;
    gs->zoh2_sum[last]     = 0.0;
    gs->sub_y2_sum[last]   = 0.0;
    gs->sub_zoh2_sum[last] = 0.0;
    gs->cum_frames[last]   = 0;
    gs->n_assigns[last]    = 0;
    gs->first_frame[last]  = 0;
    gs->last_visit[last]   = 0;
    gs->desc_mode[last]    = 0;
    gs->k_used--;
    if (gs->cur_k == drop_k)
    {
        gs->cur_k = 0u;
    }
    else if (gs->cur_k > drop_k)
    {
        gs->cur_k--;
    }
}

void eofpf_gram_merge_into(EOFPF_GRAM_STATE *gs, uint32_t ui, uint32_t uj)
{
    double ni   = fmax(gs->w_eff[ui], 1.0);
    double nj   = fmax(gs->w_eff[uj], 1.0);
    double nsum = ni + nj;
    for (int d = 0; d < EOFPF_REG_DIM; d++)
    {
        gs->desc[ui][d] = (ni * gs->desc[ui][d] + nj * gs->desc[uj][d]) / nsum;
    }
    gs->w_eff[ui]        += gs->w_eff[uj];
    gs->y2_sum[ui]       += gs->y2_sum[uj];
    gs->zoh2_sum[ui]     += gs->zoh2_sum[uj];
    gs->sub_y2_sum[ui]   += gs->sub_y2_sum[uj];
    gs->sub_zoh2_sum[ui] += gs->sub_zoh2_sum[uj];
    gs->cum_frames[ui]   += gs->cum_frames[uj];
    gs->n_assigns[ui]    += gs->n_assigns[uj];
    if (gs->first_frame[uj] > 0 &&
        (gs->first_frame[ui] == 0 || gs->first_frame[uj] < gs->first_frame[ui]))
    {
        gs->first_frame[ui] = gs->first_frame[uj];
    }
    if (gs->last_visit[uj] > gs->last_visit[ui])
    {
        gs->last_visit[ui] = gs->last_visit[uj];
    }
    for (size_t q = 0; q < gs->g_tot; q++)
    {
        gs->G[ui][q] += gs->G[uj][q];
    }
    for (size_t q = 0; q < gs->r_tot; q++)
    {
        gs->R[ui][q] += gs->R[uj][q];
    }
    if (gs->cur_k == uj)
    {
        gs->cur_k = ui;
    }
    eofpf_gram_compact_drop(gs, uj);
    gs->n_merges++;
}

uint32_t eofpf_gram_select_anchor(EOFPF_GRAM_STATE *gs,
                                  const double      desc_now[EOFPF_REG_DIM],
                                  double            rlim)
{
    if (gs->k_max <= 1u)
    {
        if (gs->k_used == 0u)
        {
            gs->k_used = 1u;
            memcpy(gs->desc[0], desc_now, sizeof(double) * EOFPF_REG_DIM);
        }
        gs->cur_k         = 0u;
        gs->last_visit[0] = ++gs->visit_seq;
        return 0u;
    }
    if (gs->k_used == 0u)
    {
        gs->k_used = 1u;
        memcpy(gs->desc[0], desc_now, sizeof(double) * EOFPF_REG_DIM);
        gs->cur_k         = 0u;
        gs->last_visit[0] = ++gs->visit_seq;
        return 0u;
    }
    return eofpf_gram_select_anchor_mode(gs, desc_now, rlim, gs->desc_mode[0]);
}

uint32_t eofpf_gram_select_anchor_mode(EOFPF_GRAM_STATE *gs,
                                       const double      desc_now[EOFPF_REG_DIM],
                                       double            rlim,
                                       uint8_t           cur_mode)
{
    if (gs->k_max <= 1u)
    {
        if (gs->k_used == 0u || gs->desc_mode[0] != cur_mode)
        {
            gs->k_used       = 1u;
            gs->desc_mode[0] = cur_mode;
            memcpy(gs->desc[0], desc_now, sizeof(double) * EOFPF_REG_DIM);
        }
        gs->cur_k         = 0u;
        gs->last_visit[0] = ++gs->visit_seq;
        return 0u;
    }
    if (gs->k_used == 0u)
    {
        gs->k_used       = 1u;
        gs->desc_mode[0] = cur_mode;
        memcpy(gs->desc[0], desc_now, sizeof(double) * EOFPF_REG_DIM);
        gs->cur_k         = 0u;
        gs->last_visit[0] = ++gs->visit_seq;
        return 0u;
    }

    /* Search ONLY anchors sharing cur_mode so modal-bootstrap (mode 0) and wind/external
     * descriptors (mode >= 1) never mix in incompatible coordinate spaces. */
    int32_t best_k  = -1;
    double  best_d2 = 1.0e30;
    for (uint32_t k = 0u; k < gs->k_used; k++)
    {
        if (gs->desc_mode[k] != cur_mode)
        {
            continue;
        }
        double d2 = eofpf_gram_desc_dist2_scaled(gs, desc_now, gs->desc[k]);
        if (d2 < best_d2)
        {
            best_d2 = d2;
            best_k  = (int32_t) k;
        }
    }

    if (best_k < 0 || best_d2 > rlim * rlim)
    {
        /* If library is full and a stale mode-0 bootstrap orphan exists, evict it to make room. */
        if (gs->k_used >= gs->k_max && cur_mode >= 1u)
        {
            for (uint32_t k = 0u; k < gs->k_used; k++)
            {
                if (gs->desc_mode[k] == 0u)
                {
                    eofpf_gram_compact_drop(gs, k);
                    gs->n_merges++;
                    break;
                }
            }
        }
        if (gs->k_used < gs->k_max)
        {
            uint32_t nk        = gs->k_used++;
            gs->desc_mode[nk]  = cur_mode;
            memcpy(gs->desc[nk], desc_now, sizeof(double) * EOFPF_REG_DIM);
            gs->cur_k          = nk;
            gs->last_visit[nk] = ++gs->visit_seq;
            return nk;
        }
        if (best_k < 0)
        {
            /* Fallback: overwrite slot 0 cleanly if no matching-mode anchor existed */
            best_k            = 0;
            gs->desc_mode[0]  = cur_mode;
            memcpy(gs->desc[0], desc_now, sizeof(double) * EOFPF_REG_DIM);
            gs->cur_k         = 0u;
            gs->last_visit[0] = ++gs->visit_seq;
            return 0u;
        }
    }

    uint32_t bk = (uint32_t) best_k;
    for (int i = 0; i < EOFPF_REG_DIM; i++)
    {
        gs->desc[bk][i] = 0.90 * gs->desc[bk][i] + 0.10 * desc_now[i];
    }
    gs->cur_k          = bk;
    gs->last_visit[bk] = ++gs->visit_seq;
    return bk;
}

void eofpf_gram_accum_block(EOFPF_GRAM_STATE *gs,
                            uint32_t          anchor,
                            uint32_t          blk,
                            const double     *dG,
                            const double     *dR,
                            double            decay)
{
    uint32_t s0   = blk * gs->B;
    uint32_t b    = (s0 + gs->B <= gs->eff_modes) ? gs->B : (gs->eff_modes - s0);
    uint32_t D    = gs->P * b;
    size_t   ng   = (size_t) D * D;
    size_t   nr   = (size_t) D * b;
    double  *gptr = gs->G[anchor] + gs->g_off[blk];
    double  *rptr = gs->R[anchor] + gs->r_off[blk];

    if (decay < 0.999999)
    {
#pragma omp parallel for schedule(static) if (ng > 65536)
        for (size_t i = 0; i < ng; i++)
        {
            gptr[i] = decay * gptr[i] + dG[i];
        }
        for (size_t i = 0; i < nr; i++)
        {
            rptr[i] = decay * rptr[i] + dR[i];
        }
    }
    else
    {
#pragma omp parallel for schedule(static) if (ng > 65536)
        for (size_t i = 0; i < ng; i++)
        {
            gptr[i] += dG[i];
        }
        for (size_t i = 0; i < nr; i++)
        {
            rptr[i] += dR[i];
        }
    }
}

void eofpf_gram_blend_block(const EOFPF_GRAM_STATE *gs,
                            uint32_t                blk,
                            const double            desc_now[EOFPF_REG_DIM],
                            double                  kappa,
                            double                  bw,
                            double                 *G_out,
                            double                 *R_out,
                            double                 *w_out)
{
    uint32_t s0 = blk * gs->B;
    uint32_t b  = (s0 + gs->B <= gs->eff_modes) ? gs->B : (gs->eff_modes - s0);
    uint32_t D  = gs->P * b;
    size_t   ng = (size_t) D * D;
    size_t   nr = (size_t) D * b;

    memset(G_out, 0, ng * sizeof(double));
    memset(R_out, 0, nr * sizeof(double));
    double w_tot = 0.0;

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
    for (uint32_t k = 0; k < gs->k_used; k++)
    {
        double we = (gs->w_eff[k] > 0.0) ? gs->w_eff[k] : 0.0;
        double wk = 1.0;
        if (gs->k_used > 1u && inv_2bw2 > 0.0)
        {
            double d2 = eofpf_gram_desc_dist2_scaled(gs, desc_now, gs->desc[k]);
            wk        = kappa + (1.0 - kappa) * exp(-d2 * inv_2bw2);
        }
        wk_arr[k]  = wk;
        w_raw     += wk * we;
        w_sum_all += we;
    }

    /* Sample-sufficiency floor: prevent transient gusts or newly spawned anchors from starving
     * a D-parameter block-EOF solve below min(0.25 * w_sum_all, 4 * D) effective frames. */
    double w_floor = fmin(0.25 * w_sum_all, 4.0 * (double) D);
    if (gs->k_used > 1u && w_raw < w_floor && w_sum_all > w_raw + 1.0e-9)
    {
        double alpha = (w_floor - w_raw) / (w_sum_all - w_raw);
        if (alpha > 1.0)
        {
            alpha = 1.0;
        }
        if (alpha > 0.0)
        {
            for (uint32_t k = 0; k < gs->k_used; k++)
            {
                wk_arr[k] = (1.0 - alpha) * wk_arr[k] + alpha;
            }
        }
    }

    for (uint32_t k = 0; k < gs->k_used; k++)
    {
        if (gs->w_eff[k] <= 0.0)
        {
            continue;
        }
        double        wk = wk_arr[k];
        const double *gk = gs->G[k] + gs->g_off[blk];
        const double *rk = gs->R[k] + gs->r_off[blk];
#pragma omp parallel for schedule(static) if (ng > 65536)
        for (size_t i = 0; i < ng; i++)
        {
            G_out[i] += wk * gk[i];
        }
        for (size_t i = 0; i < nr; i++)
        {
            R_out[i] += wk * rk[i];
        }
        w_tot += wk * gs->w_eff[k];
    }
    if (w_out != NULL)
    {
        *w_out = w_tot;
    }
}

void eofpf_gram_compute_weights(const EOFPF_GRAM_STATE *gs,
                                const double            desc_now[EOFPF_REG_DIM],
                                double                  kappa,
                                double                  bw,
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
    double w_emp = 0.0;
    double w_tot = 0.0;
    if (gs == NULL || gs->k_used == 0u)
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
    double contrib[EOFPF_REG_MAX_K];
    for (uint32_t k = 0; k < gs->k_used; k++)
    {
        double wk = 1.0;
        if (gs->k_used > 1u && inv_2bw2 > 0.0)
        {
            double d2 = eofpf_gram_desc_dist2_scaled(gs, desc_now, gs->desc[k]);
            wk        = kappa + (1.0 - kappa) * exp(-d2 * inv_2bw2);
        }
        if (wk_out != NULL)
        {
            wk_out[k] = wk;
        }
        double we  = (gs->w_eff[k] > 0.0) ? gs->w_eff[k] : 0.0;
        contrib[k] = wk * we;
        w_emp     += contrib[k];
        w_tot     += we;
    }
    if (share_out != NULL && w_emp > 1.0e-12)
    {
        for (uint32_t k = 0; k < gs->k_used; k++)
        {
            share_out[k] = contrib[k] / w_emp;
        }
    }
    if (w_emp_out != NULL)
    {
        *w_emp_out = w_emp;
    }
    if (w_tot_out != NULL)
    {
        *w_tot_out = w_tot;
    }
}

void eofpf_gram_set_scales(EOFPF_GRAM_STATE *gs, const double scales[EOFPF_REG_DIM])
{
    if (gs == NULL || scales == NULL)
    {
        return;
    }
    for (int i = 0; i < EOFPF_REG_DIM; i++)
    {
        gs->desc_scale[i] = (isfinite(scales[i]) && scales[i] > 0.0) ? scales[i] : 1.0;
    }
}

void eofpf_gram_set_anchor_mode(EOFPF_GRAM_STATE *gs, uint32_t anchor, uint8_t mode)
{
    if (gs == NULL || anchor >= EOFPF_REG_MAX_K)
    {
        return;
    }
    gs->desc_mode[anchor] = mode;
}
