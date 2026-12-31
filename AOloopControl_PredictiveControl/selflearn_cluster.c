// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    selflearn_cluster.c
 * @brief   Online GRIC / leader state-space clustering, periodic K x K Gram
 *          transfer-loss diagnostics, NNLS metric refinement, and closed-form
 *          cluster merging for selflearn.
 */

#ifdef _OPENMP
#    include <omp.h>
#endif
#include <math.h>
#include <string.h>

#include "selflearn_internal.h"

void sl_create_gric(SL_ENGINE *eng)
{
#ifdef HAVE_LIBGRIC
    if (eng->gric_ctx != NULL)
    {
        gric_cluster_destroy(eng->gric_ctx);
        eng->gric_ctx = NULL;
    }
    gric_cluster_config_t gcfg;
    gric_cluster_config_default(&gcfg);
    gcfg.rlim             = eng->cfg.rlim;
    gcfg.maxnbclust       = (int) eng->cfg.k_max;
    gcfg.maxnbfr          = 65536;
    gcfg.tm_mixing_coeff  = eng->cfg.tm_mix;
    gcfg.use_double       = 1;
    gcfg.maxcl_strategy   = 0;
    gcfg.ncpu             = 1;
    eng->gric_ctx         = gric_cluster_create(&gcfg, (size_t) eng->key_dim);
    eng->diag.gric_active = (eng->gric_ctx != NULL) ? 1u : 0u;
#else
    eng->diag.gric_active = 0u;
#endif
}

int32_t sl_assign_cluster(SL_ENGINE *eng, const double *z, int learn_on, double *dist_out)
{
    uint32_t d_k  = eng->key_dim;
    int32_t  cid  = 0;
    double   dist = 0.0;

#ifdef HAVE_LIBGRIC
    if (eng->gric_ctx != NULL)
    {
        gric_cluster_set_query_mode(eng->gric_ctx, learn_on ? 0 : 1);
        int64_t       gid = -1;
        gric_status_t st  = gric_cluster_feed_frame(eng->gric_ctx, z, &gid);
        if (st == GRIC_SUCCESS && gid >= 0 && gid < (int64_t) eng->cfg.k_max)
        {
            cid  = (int32_t) gid;
            dist = gric_cluster_get_last_dist(eng->gric_ctx);
            if (dist < 0.0 || !sl_isfinite_d(dist))
            {
                dist = 0.0;
            }
            int64_t nk = gric_cluster_get_num_clusters(eng->gric_ctx);
            if (nk > (int64_t) eng->cfg.k_max)
            {
                nk = (int64_t) eng->cfg.k_max;
            }
            if (nk > (int64_t) eng->k_used)
            {
                int64_t got = gric_cluster_get_anchors(eng->gric_ctx, eng->anchors, NULL,
                                                       (size_t) eng->cfg.k_max);
                if (got > 0)
                {
                    eng->k_used = (uint32_t) got;
                }
            }
            *dist_out = dist;
            return cid;
        }
    }
#endif

    if (eng->k_used == 0u)
    {
        memcpy(eng->anchors, z, sizeof(double) * d_k);
        eng->k_used = 1u;
        *dist_out   = 0.0;
        return 0;
    }
    uint32_t best_k  = 0u;
    double   best_d2 = 1.0e30;
    for (uint32_t k = 0; k < eng->k_used; k++)
    {
        const double *ak = eng->anchors + (size_t) k * d_k;
        double        d2 = 0.0;
        for (uint32_t j = 0; j < d_k; j++)
        {
            double dj = z[j] - ak[j];
            d2       += dj * dj;
        }
        if (d2 < best_d2)
        {
            best_d2 = d2;
            best_k  = k;
        }
    }
    double r2 = eng->cfg.rlim * eng->cfg.rlim;
    if (learn_on && best_d2 > r2 && eng->k_used < eng->cfg.k_max)
    {
        uint32_t nk = eng->k_used++;
        memcpy(eng->anchors + (size_t) nk * d_k, z, sizeof(double) * d_k);
        *dist_out = 0.0;
        return (int32_t) nk;
    }
    *dist_out = sqrt(best_d2);
    return (int32_t) best_k;
}

static void rls_solve_only(const double *Gm,
                           const double *bm,
                           double       *wm,
                           uint32_t      p,
                           uint32_t      idx_wsh,
                           double        lam)
{
    double L[SL_MAX_PFEAT * SL_MAX_PFEAT];
    double y[SL_MAX_PFEAT];
    for (uint32_t i = 0; i < p; i++)
    {
        double lam_i = (i >= idx_wsh) ? (4.0 * lam) : lam;
        for (uint32_t j = 0; j <= i; j++)
        {
            double s = Gm[(size_t) i * p + j] + ((i == j) ? lam_i : 0.0);
            for (uint32_t k = 0; k < j; k++)
            {
                s -= L[i * p + k] * L[j * p + k];
            }
            if (i == j)
            {
                if (!sl_isfinite_d(s) || s <= 1.0e-18)
                {
                    return;
                }
                L[i * p + i] = sqrt(s);
            }
            else
            {
                L[i * p + j] = s / L[j * p + j];
            }
        }
    }
    for (uint32_t i = 0; i < p; i++)
    {
        double s = bm[i];
        for (uint32_t k = 0; k < i; k++)
        {
            s -= L[i * p + k] * y[k];
        }
        y[i] = s / L[i * p + i];
    }
    for (int32_t i = (int32_t) p - 1; i >= 0; i--)
    {
        double s = y[i];
        for (uint32_t k = (uint32_t) i + 1u; k < p; k++)
        {
            s -= L[k * p + (uint32_t) i] * wm[k];
        }
        double wi = s / L[(uint32_t) i * p + (uint32_t) i];
        wm[i]     = sl_isfinite_d(wi) ? wi : 0.0;
    }
}

static void sl_resync_gric_anchors(SL_ENGINE *eng)
{
#ifdef HAVE_LIBGRIC
    if (eng->gric_ctx == NULL)
    {
        return;
    }
    gric_cluster_reset(eng->gric_ctx);
    gric_cluster_set_query_mode(eng->gric_ctx, 0);
    for (uint32_t k = 0; k < eng->k_used; k++)
    {
        int64_t gid = -1;
        (void) gric_cluster_feed_frame(eng->gric_ctx,
                                       eng->anchors + (size_t) k * eng->key_dim, &gid);
    }
#else
    (void) eng;
#endif
}

static void sl_merge_cluster_pair(SL_ENGINE *eng, uint32_t bi, uint32_t bj)
{
    if (bi >= eng->k_used || bj >= eng->k_used || bi == bj)
    {
        return;
    }
    if (bi > bj)
    {
        uint32_t tmp = bi;
        bi           = bj;
        bj           = tmp;
    }

    uint32_t M    = eng->M;
    uint32_t p    = eng->p_feat;
    uint32_t d_k  = eng->key_dim;
    size_t   mp   = (size_t) M * p;
    size_t   mpp  = (size_t) M * p * p;
    double   ni   = fmax(eng->n1_eff[bi], 1.0);
    double   nj   = fmax(eng->n1_eff[bj], 1.0);
    double   nsum = ni + nj;

    /* Weighted anchor centroid & EMA residual merge */
    double *ai = eng->anchors + (size_t) bi * d_k;
    double *aj = eng->anchors + (size_t) bj * d_k;
    for (uint32_t j = 0; j < d_k; j++)
    {
        ai[j] = (ni * ai[j] + nj * aj[j]) / nsum;
        eng->split_grad[(size_t) bi * d_k + j] =
            (ni * eng->split_grad[(size_t) bi * d_k + j] +
             nj * eng->split_grad[(size_t) bj * d_k + j]) /
            nsum;
    }
    eng->cl_e0_ema[bi] = (ni * eng->cl_e0_ema[bi] + nj * eng->cl_e0_ema[bj]) / nsum;
    eng->n1_eff[bi]    = nsum;

    /* Exact Gram sum & Cholesky re-solve for merged cluster bi */
    double *Gi = eng->G1 + (size_t) bi * mpp;
    double *Gj = eng->G1 + (size_t) bj * mpp;
    double *Bi = eng->b1 + (size_t) bi * mp;
    double *Bj = eng->b1 + (size_t) bj * mp;
    double *Wi = eng->w1 + (size_t) bi * mp;
    for (size_t q = 0; q < mpp; q++)
    {
        Gi[q] += Gj[q];
    }
    for (size_t q = 0; q < mp; q++)
    {
        Bi[q] += Bj[q];
    }
    uint32_t idx_wsh = p - eng->n_wsh;
#ifdef _OPENMP
    int nt_sl = omp_get_max_threads();
    if (nt_sl > 4)
    {
        nt_sl = 4;
    }
    int sl_par = (nt_sl > 1) && (M >= 256u || (M >= 128u && p >= 16u));
#    pragma omp parallel for schedule(static) num_threads(nt_sl) if (sl_par)
#endif
    for (uint32_t m = 0; m < M; m++)
    {
        rls_solve_only(Gi + (size_t) m * p * p, Bi + (size_t) m * p, Wi + (size_t) m * p, p,
                       idx_wsh, eng->cfg.lam1);
    }

    /* Compact slots bj+1 .. k_used-1 down by 1 */
    uint32_t tail = eng->k_used - 1u - bj;
    if (tail > 0u)
    {
        memmove(eng->anchors + (size_t) bj * d_k, eng->anchors + (size_t) (bj + 1u) * d_k,
                sizeof(double) * (size_t) tail * d_k);
        memmove(eng->split_grad + (size_t) bj * d_k, eng->split_grad + (size_t) (bj + 1u) * d_k,
                sizeof(double) * (size_t) tail * d_k);
        memmove(&eng->n1_eff[bj], &eng->n1_eff[bj + 1u], sizeof(double) * tail);
        memmove(&eng->cl_e0_ema[bj], &eng->cl_e0_ema[bj + 1u], sizeof(double) * tail);
        memmove(eng->G1 + (size_t) bj * mpp, eng->G1 + (size_t) (bj + 1u) * mpp,
                sizeof(double) * (size_t) tail * mpp);
        memmove(eng->b1 + (size_t) bj * mp, eng->b1 + (size_t) (bj + 1u) * mp,
                sizeof(double) * (size_t) tail * mp);
        memmove(eng->w1 + (size_t) bj * mp, eng->w1 + (size_t) (bj + 1u) * mp,
                sizeof(double) * (size_t) tail * mp);
    }
    uint32_t last = eng->k_used - 1u;
    memset(eng->G1 + (size_t) last * mpp, 0, sizeof(double) * mpp);
    memset(eng->b1 + (size_t) last * mp, 0, sizeof(double) * mp);
    memset(eng->w1 + (size_t) last * mp, 0, sizeof(double) * mp);
    memset(eng->split_grad + (size_t) last * d_k, 0, sizeof(double) * d_k);
    eng->n1_eff[last]    = 0.0;
    eng->cl_e0_ema[last] = 0.0;
    eng->k_used--;
    eng->diag.merges_done++;

    /* Remap pending ring-buffer & in-flight cluster IDs */
    for (uint32_t s = 0; s < SL_RING_SIZE; s++)
    {
        if (eng->ring_cid[s] == (int32_t) bj)
        {
            eng->ring_cid[s] = (int32_t) bi;
        }
        else if (eng->ring_cid[s] > (int32_t) bj)
        {
            eng->ring_cid[s]--;
        }
    }
    if (eng->pending_cid == (int32_t) bj)
    {
        eng->pending_cid = (int32_t) bi;
    }
    else if (eng->pending_cid > (int32_t) bj)
    {
        eng->pending_cid--;
    }

    sl_resync_gric_anchors(eng);
}

void sl_periodic_validity_step(SL_ENGINE *eng)
{
    if (eng->k_used < 2u)
    {
        eng->diag.intrinsic_k_5pct = eng->k_used;
        eng->diag.best_merge_ratio = 1.0e30f;
        return;
    }

    double min_n = fmax(20.0, 0.5 * (double) eng->cfg.n_warmup);
    rv_gram_xfer_permode(eng->k_used, eng->M, eng->p_feat, eng->G1, eng->w1, eng->n1_eff,
                         eng->cl_e0_ema, eng->cfg.lam1, min_n, eng->cfg.merge_tau,
                         &eng->last_xfer);
    eng->last_xfer_upd         = eng->diag.updates;
    eng->diag.best_merge_ratio = (float) eng->last_xfer.best_merge_ratio;
    eng->diag.intrinsic_k_5pct = eng->last_xfer.intrinsic_k_5pct;

    /* Optional online NNLS metric refinement once >= 4 clusters exist */
    if (eng->cfg.metric_adapt && eng->k_used >= 4u)
    {
        double   raw_anc[SL_MAX_CLUSTERS * SL_MAX_KEY_DIM];
        uint32_t d_k = eng->key_dim;
        for (uint32_t k = 0; k < eng->k_used; k++)
        {
            for (uint32_t j = 0; j < d_k; j++)
            {
                double sc                     = fmax(eng->key_scale_cur[j], 1.0e-3);
                raw_anc[(size_t) k * d_k + j] = eng->anchors[(size_t) k * d_k + j] / sc;
            }
        }
        double new_sc[SL_MAX_KEY_DIM];
        if (rv_fit_nnls_metric(eng->k_used, d_k, raw_anc, eng->last_xfer.d_model, NULL, NULL,
                               eng->key_scale_cur, 0.25, 0.2, 5.0, new_sc, NULL) == 0)
        {
            /* Normalize geometric mean of scales so rlim remains comparable */
            double sum2 = 0.0;
            for (uint32_t j = 0; j < d_k; j++)
            {
                sum2 += new_sc[j] * new_sc[j];
            }
            if (sum2 > 1.0e-12)
            {
                double norm_f = sqrt((double) d_k / sum2);
                for (uint32_t j = 0; j < d_k; j++)
                {
                    double tgt = new_sc[j] * norm_f;
                    if (tgt < 0.2)
                    {
                        tgt = 0.2;
                    }
                    if (tgt > 3.0)
                    {
                        tgt = 3.0;
                    }
                    double old_s          = eng->key_scale_cur[j];
                    eng->key_scale_cur[j] = 0.85 * old_s + 0.15 * tgt;
                    double ratio          = eng->key_scale_cur[j] / fmax(old_s, 1.0e-6);
                    for (uint32_t k = 0; k < eng->k_used; k++)
                    {
                        eng->anchors[(size_t) k * d_k + j] *= ratio;
                    }
                }
                sl_resync_gric_anchors(eng);
            }
        }
    }

    /* Optional closed-form Gram merge of most redundant pair (or stale warmup orphan eviction) */
    if (eng->cfg.merge_on && eng->k_used >= 2u)
    {
        if (eng->last_xfer.best_merge_i >= 0 && eng->last_xfer.best_merge_j >= 0 &&
            eng->last_xfer.best_merge_ratio < eng->cfg.merge_thresh)
        {
            sl_merge_cluster_pair(eng, (uint32_t) eng->last_xfer.best_merge_i,
                                  (uint32_t) eng->last_xfer.best_merge_j);
        }
        else if (eng->diag.updates >= 512u)
        {
            /* Evict any dead/zombie anchor (n1_eff < 1.0) into its nearest populated neighbor */
            int32_t dead_k = -1;
            int32_t live_k = -1;
            for (uint32_t k = 0; k < eng->k_used; k++)
            {
                if (eng->n1_eff[k] < 1.0 && dead_k < 0)
                {
                    dead_k = (int32_t) k;
                }
                else if (eng->n1_eff[k] >= min_n)
                {
                    live_k = (int32_t) k;
                }
            }
            if (dead_k >= 0 && live_k >= 0)
            {
                uint32_t      d_k    = eng->key_dim;
                double        best_d = 1.0e30;
                int32_t       near_k = live_k;
                const double *ad     = eng->anchors + (size_t) dead_k * d_k;
                for (uint32_t k = 0; k < eng->k_used; k++)
                {
                    if ((int32_t) k == dead_k || eng->n1_eff[k] < min_n)
                    {
                        continue;
                    }
                    const double *ak = eng->anchors + (size_t) k * d_k;
                    double        d2 = 0.0;
                    for (uint32_t j = 0; j < d_k; j++)
                    {
                        double dj = ad[j] - ak[j];
                        d2       += dj * dj;
                    }
                    if (d2 < best_d)
                    {
                        best_d = d2;
                        near_k = (int32_t) k;
                    }
                }
                sl_merge_cluster_pair(eng, (uint32_t) near_k, (uint32_t) dead_k);
            }
        }
    }
}
