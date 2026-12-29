// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    eoflin_gram_adapt.c
 * @brief   Regime-weighted Gram library adaptation: compact sub-Gram extraction,
 *          K x K transfer-loss matrix, exact Cholesky pair-merge verification,
 *          NNLS anisotropic metric calibration, and causal OOS bandwidth ladder.
 */

// MILK_CMAKE_MANDATE_LAPACKE
// MILK_CMAKE_REQUEST_BLAS
// MILK_CMAKE_REQUEST_CFITSIO

#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "eoflin_gram_internal.h"

/* Extract compact block-0 sub-Gram (b_sub <= 16, P_sub <= 8 => D_sub <= 128) for fast O(0.1 ms)
 * transfer-loss, exact merge verification, and causal OOS bandwidth scoring. */
static void extract_sub_gram(const EOFPF_GRAM_STATE *gs,
                             uint32_t                k,
                             uint32_t               *b_sub_out,
                             uint32_t               *p_sub_out,
                             uint32_t               *m_off_out,
                             double                 *G_sub,
                             double                 *R_sub)
{
    uint32_t      b_full = (gs->B <= gs->eff_modes) ? gs->B : gs->eff_modes;
    uint32_t      P_full = gs->P;
    uint32_t      b_sub  = (b_full < 16u) ? b_full : 16u;
    uint32_t      m_off  = (b_full >= 32u) ? 16u : 0u;
    uint32_t      P_sub  = (P_full < 8u) ? P_full : 8u;
    uint32_t      D_full = P_full * b_full;
    uint32_t      D_sub  = P_sub * b_sub;
    const double *G0     = gs->G[k];
    const double *R0     = gs->R[k];

    *b_sub_out = b_sub;
    *p_sub_out = P_sub;
    if (m_off_out != NULL)
    {
        *m_off_out = m_off;
    }

    for (uint32_t r_p = 0; r_p < P_sub; r_p++)
    {
        for (uint32_t r_m = 0; r_m < b_sub; r_m++)
        {
            uint32_t rf = r_p * b_full + (m_off + r_m);
            uint32_t rs = r_p * b_sub + r_m;
            for (uint32_t c_p = 0; c_p < P_sub; c_p++)
            {
                for (uint32_t c_m = 0; c_m < b_sub; c_m++)
                {
                    uint32_t cf                     = c_p * b_full + (m_off + c_m);
                    uint32_t cs                     = c_p * b_sub + c_m;
                    G_sub[(size_t) rs * D_sub + cs] = G0[(size_t) rf * D_full + cf];
                }
            }
            for (uint32_t jm = 0; jm < b_sub; jm++)
            {
                R_sub[(size_t) rs * b_sub + jm] = R0[(size_t) rf * b_full + (m_off + jm)];
            }
        }
    }
}

/* ZOH-centered ridge solve: solve (G + lam I) dW = (R - G * W_ZOH), then W = W_ZOH + dW.
 * Prevents DC-shrinkage bias on high-persistence Stage-1 modes when reg_rel ~ 0.04. */
static int solve_sub_zoh_ridge(uint32_t      D_sub,
                               uint32_t      b_sub,
                               const double *G_sub,
                               const double *R_sub,
                               double        lam,
                               double       *W_out,
                               double       *df_out)
{
    size_t  db    = (size_t) D_sub * b_sub;
    double *R_inc = (double *) malloc(sizeof(double) * db);
    if (R_inc == NULL)
    {
        return -1;
    }
    for (uint32_t d = 0; d < D_sub; d++)
    {
        for (uint32_t j = 0; j < b_sub; j++)
        {
            /* Column j of W_ZOH is e_j (lag-0 self mode j), so (G * W_ZOH)[d, j] = G[d, j] */
            R_inc[(size_t) d * b_sub + j] =
                R_sub[(size_t) d * b_sub + j] - G_sub[(size_t) d * D_sub + j];
        }
    }
    int rc = rv_cholesky_solve_ridge(D_sub, b_sub, G_sub, R_inc, lam, W_out, df_out);
    free(R_inc);
    if (rc == 0)
    {
        for (uint32_t j = 0; j < b_sub; j++)
        {
            W_out[(size_t) j * b_sub + j] += 1.0;
        }
    }
    return rc;
}

/* Exact sub-block ZOH squared error and residual SSE using exact tracked sub_y2/sub_zoh2 */
static void sub_gram_energies(uint32_t      D_sub,
                              uint32_t      b_sub,
                              const double *G_sub,
                              const double *R_sub,
                              const double *W_sub,
                              double        y2_exact,
                              double        z2_exact,
                              double        z2_fallback,
                              double       *z2_out,
                              double       *sse_out)
{
    double tr_g0 = 0.0;
    for (uint32_t m = 0; m < b_sub; m++)
    {
        tr_g0 += G_sub[(size_t) m * D_sub + m];
    }
    double y2 = (isfinite(y2_exact) && y2_exact > 1.0e-30) ? y2_exact : tr_g0;
    double z2 = (isfinite(z2_exact) && z2_exact > 1.0e-30) ? z2_exact : z2_fallback;
    *z2_out   = z2;

    if (sse_out != NULL && W_sub != NULL)
    {
        double tr_wr  = 0.0;
        double tr_wgw = 0.0;
        for (uint32_t d = 0; d < D_sub; d++)
        {
            for (uint32_t j = 0; j < b_sub; j++)
            {
                double wdj = W_sub[(size_t) d * b_sub + j];
                tr_wr     += wdj * R_sub[(size_t) d * b_sub + j];
            }
        }
        for (uint32_t i = 0; i < D_sub; i++)
        {
            const double *gi = G_sub + (size_t) i * D_sub;
            for (uint32_t j = 0; j < b_sub; j++)
            {
                double gw_ij = 0.0;
                for (uint32_t c = 0; c < D_sub; c++)
                {
                    gw_ij += gi[c] * W_sub[(size_t) c * b_sub + j];
                }
                tr_wgw += W_sub[(size_t) i * b_sub + j] * gw_ij;
            }
        }
        double sse = y2 - 2.0 * tr_wr + tr_wgw;
        double flr = 0.05 * z2;
        if (!isfinite(sse) || sse < flr)
        {
            sse = flr;
        }
        *sse_out = sse;
    }
}

void eofpf_gram_compute_xfer(EOFPF_GRAM_STATE *gs,
                             double            reg_rel,
                             double            min_w_eff,
                             double            tau_corr)
{
    if (gs == NULL || gs->k_used < 2u || gs->nblocks == 0u)
    {
        if (gs != NULL)
        {
            gs->last_xfer.K                = gs->k_used;
            gs->last_xfer.best_merge_i     = -1;
            gs->last_xfer.best_merge_j     = -1;
            gs->last_xfer.best_merge_ratio = 1.0e30;
            gs->last_xfer.intrinsic_k_2pct = gs->k_used;
            gs->last_xfer.intrinsic_k_5pct = gs->k_used;
        }
        return;
    }

    uint32_t K      = gs->k_used;
    uint32_t b_full = (gs->B <= gs->eff_modes) ? gs->B : gs->eff_modes;
    uint32_t b_sub  = (b_full < 16u) ? b_full : 16u;
    uint32_t P_sub  = (gs->P < 8u) ? gs->P : 8u;
    uint32_t D_sub  = P_sub * b_sub;
    size_t   dd     = (size_t) D_sub * D_sub;
    size_t   db     = (size_t) D_sub * b_sub;

    double *G_all = (double *) calloc((size_t) K * dd, sizeof(double));
    double *R_all = (double *) calloc((size_t) K * db, sizeof(double));
    double *W_all = (double *) calloc((size_t) K * db, sizeof(double));
    if (!G_all || !R_all || !W_all)
    {
        free(G_all);
        free(R_all);
        free(W_all);
        return;
    }

    const double *G_ptrs[EOFPF_REG_MAX_K];
    const double *W_ptrs[EOFPF_REG_MAX_K];
    double        n_arr[EOFPF_REG_MAX_K];
    double        z2_arr[EOFPF_REG_MAX_K];
    double        ms_arr[EOFPF_REG_MAX_K];
    double        df_arr[EOFPF_REG_MAX_K];

    double frac_sub = (double) b_sub / (double) (gs->eff_modes > 0u ? gs->eff_modes : 1u);
    for (uint32_t k = 0; k < K; k++)
    {
        G_ptrs[k] = NULL;
        W_ptrs[k] = NULL;
        n_arr[k]  = gs->w_eff[k];
        z2_arr[k] = gs->zoh2_sum[k] * frac_sub;
        ms_arr[k] = 0.0;
        df_arr[k] = 0.0;

        if (gs->w_eff[k] < min_w_eff || gs->zoh2_sum[k] <= 1.0e-30)
        {
            continue;
        }
        double  *Gk     = G_all + (size_t) k * dd;
        double  *Rk     = R_all + (size_t) k * db;
        double  *Wk     = W_all + (size_t) k * db;
        uint32_t bs_chk = 0, ps_chk = 0;
        extract_sub_gram(gs, k, &bs_chk, &ps_chk, NULL, Gk, Rk);

        double tr = 0.0;
        for (uint32_t d = 0; d < D_sub; d++)
        {
            tr += Gk[(size_t) d * D_sub + d];
        }
        double lam = fmax(reg_rel, 1.0e-4) * fmax(tr / (double) D_sub, 1.0e-12);
        double df  = 0.0;
        if (solve_sub_zoh_ridge(D_sub, b_sub, Gk, Rk, lam, Wk, &df) == 0)
        {
            double z2_sub = 0.0, res_ss = 0.0;
            sub_gram_energies(D_sub, b_sub, Gk, Rk, Wk, gs->sub_y2_sum[k], gs->sub_zoh2_sum[k],
                              gs->zoh2_sum[k] * frac_sub, &z2_sub, &res_ss);
            z2_arr[k] = z2_sub;
            G_ptrs[k] = Gk;
            W_ptrs[k] = Wk;
            ms_arr[k] = res_ss / (fmax(gs->w_eff[k], 1.0) * (double) b_sub);
            df_arr[k] = df;
        }
    }

    rv_gram_xfer_block(K, D_sub, b_sub, G_ptrs, W_ptrs, n_arr, z2_arr, ms_arr, df_arr, min_w_eff,
                       tau_corr, &gs->last_xfer);

    free(G_all);
    free(R_all);
    free(W_all);
}

int eofpf_gram_try_merge(EOFPF_GRAM_STATE *gs,
                         double            reg_rel,
                         double            merge_thresh,
                         double            tau_corr)
{
    if (gs == NULL || gs->k_used < 2u)
    {
        return 0;
    }

    /* 1. Evict stale modal-bootstrap orphan (desc_mode == 0) once wind anchors (mode >= 1) mature */
    int has_mature_wind = 0;
    for (uint32_t k = 0; k < gs->k_used; k++)
    {
        if (gs->desc_mode[k] >= 1u && gs->w_eff[k] >= 1000.0)
        {
            has_mature_wind = 1;
            break;
        }
    }
    if (has_mature_wind)
    {
        for (uint32_t k = 0; k < gs->k_used; k++)
        {
            if (gs->desc_mode[k] == 0u)
            {
                eofpf_gram_compact_drop(gs, k);
                gs->n_merges++;
                return 1;
            }
        }
    }

    /* 1b. Absorb stale immature orphan (w_eff < 1024, unvisited for >= 12 chunks, not active)
     * into its nearest same-mode mature cluster so transient warmup glitches cannot occupy
     * permanent slots or leave empty rows in the K x K transfer-loss matrix. */
    for (uint32_t k = 0; k < gs->k_used; k++)
    {
        if (k == gs->cur_k || gs->w_eff[k] >= 1024.0)
        {
            continue;
        }
        if (gs->visit_seq < gs->last_visit[k] + 12u)
        {
            continue;
        }
        int32_t best_j  = -1;
        double  best_d2 = 1.0e30;
        for (uint32_t j = 0; j < gs->k_used; j++)
        {
            if (j == k || gs->desc_mode[j] != gs->desc_mode[k] || gs->w_eff[j] < 1024.0)
            {
                continue;
            }
            double d2 = eofpf_gram_desc_dist2_scaled(gs, gs->desc[k], gs->desc[j]);
            if (d2 < best_d2)
            {
                best_d2 = d2;
                best_j  = (int32_t) j;
            }
        }
        if (best_j >= 0)
        {
            eofpf_gram_merge_into(gs, (uint32_t) best_j, k);
            return 1;
        }
    }

    /* 2. Find best redundant MATURE pair from K x K Gram transfer-loss matrix */
    uint32_t b_full      = (gs->B <= gs->eff_modes) ? gs->B : gs->eff_modes;
    uint32_t b_sub       = (b_full < 16u) ? b_full : 16u;
    uint32_t P_sub       = (gs->P < 8u) ? gs->P : 8u;
    uint32_t D_sub       = P_sub * b_sub;
    double   min_merge_w = fmax(1024.0, 16.0 * (double) D_sub);

    uint32_t K   = gs->k_used;
    int32_t  bi  = -1;
    int32_t  bj  = -1;
    double   bmr = merge_thresh;
    if (gs->last_xfer.K == K)
    {
        for (uint32_t i = 0; i < K; i++)
        {
            if (gs->w_eff[i] < min_merge_w)
            {
                continue;
            }
            for (uint32_t j = i + 1u; j < K; j++)
            {
                if (gs->w_eff[j] < min_merge_w || gs->desc_mode[i] != gs->desc_mode[j])
                {
                    continue;
                }
                double mr = gs->last_xfer.merge_ratio[(size_t) i * K + j];
                if (isfinite(mr) && mr > 0.0 && mr < bmr)
                {
                    bmr = mr;
                    bi  = (int32_t) i;
                    bj  = (int32_t) j;
                }
            }
        }
    }
    if (bi < 0 || bj < 0)
    {
        return 0;
    }
    uint32_t ui = (uint32_t) bi;
    uint32_t uj = (uint32_t) bj;

    /* Exact sub-block Cholesky merge verification before committing */
    size_t  dd   = (size_t) D_sub * D_sub;
    size_t  db   = (size_t) D_sub * b_sub;
    double *Gi   = (double *) calloc(dd, sizeof(double));
    double *Ri   = (double *) calloc(db, sizeof(double));
    double *Wi   = (double *) calloc(db, sizeof(double));
    double *Gj   = (double *) calloc(dd, sizeof(double));
    double *Rj   = (double *) calloc(db, sizeof(double));
    double *Wj   = (double *) calloc(db, sizeof(double));
    int     do_m = 0;
    if (Gi && Ri && Wi && Gj && Rj && Wj)
    {
        uint32_t b0, p0;
        extract_sub_gram(gs, ui, &b0, &p0, NULL, Gi, Ri);
        extract_sub_gram(gs, uj, &b0, &p0, NULL, Gj, Rj);
        double tri = 0.0, trj = 0.0;
        for (uint32_t d = 0; d < D_sub; d++)
        {
            tri += Gi[(size_t) d * D_sub + d];
            trj += Gj[(size_t) d * D_sub + d];
        }
        double lami = fmax(reg_rel, 1.0e-4) * fmax(tri / (double) D_sub, 1.0e-12);
        double lamj = fmax(reg_rel, 1.0e-4) * fmax(trj / (double) D_sub, 1.0e-12);
        double dfi = 0.0, dfj = 0.0;
        if (solve_sub_zoh_ridge(D_sub, b_sub, Gi, Ri, lami, Wi, &dfi) == 0 &&
            solve_sub_zoh_ridge(D_sub, b_sub, Gj, Rj, lamj, Wj, &dfj) == 0)
        {
            double fsub = (double) b_sub / (double) (gs->eff_modes > 0u ? gs->eff_modes : 1u);
            double z2i = 0.0, ssei = 0.0, z2j = 0.0, ssej = 0.0;
            sub_gram_energies(D_sub, b_sub, Gi, Ri, Wi, gs->sub_y2_sum[ui], gs->sub_zoh2_sum[ui],
                              gs->zoh2_sum[ui] * fsub, &z2i, &ssei);
            sub_gram_energies(D_sub, b_sub, Gj, Rj, Wj, gs->sub_y2_sum[uj], gs->sub_zoh2_sum[uj],
                              gs->zoh2_sum[uj] * fsub, &z2j, &ssej);
            double sig2i = ssei / (fmax(gs->w_eff[ui], 1.0) * (double) b_sub);
            double sig2j = ssej / (fmax(gs->w_eff[uj], 1.0) * (double) b_sub);
            /* Shift Ri, Rj, Wi, Wj to ZOH increments so rv_exact_pair_merge_ratio's pooled solve
             * is also ZOH-centered (exact match for W_pool - W_i = dW_pool - dW_i). */
            for (uint32_t d = 0; d < D_sub; d++)
            {
                for (uint32_t j = 0; j < b_sub; j++)
                {
                    Ri[(size_t) d * b_sub + j] -= Gi[(size_t) d * D_sub + j];
                    Rj[(size_t) d * b_sub + j] -= Gj[(size_t) d * D_sub + j];
                }
            }
            for (uint32_t j = 0; j < b_sub; j++)
            {
                Wi[(size_t) j * b_sub + j] -= 1.0;
                Wj[(size_t) j * b_sub + j] -= 1.0;
            }
            double mr = rv_exact_pair_merge_ratio(D_sub, b_sub, Gi, Ri, Wi, gs->w_eff[ui], sig2i,
                                                  dfi, Gj, Rj, Wj, gs->w_eff[uj], sig2j, dfj,
                                                  fmax(reg_rel, 1.0e-4), tau_corr);
            if (mr < merge_thresh)
            {
                do_m = 1;
            }
        }
    }
    free(Gi);
    free(Ri);
    free(Wi);
    free(Gj);
    free(Rj);
    free(Wj);
    if (!do_m)
    {
        return 0;
    }

    /* Commit full-Gram merge of uj into ui */
    eofpf_gram_merge_into(gs, ui, uj);
    return 1;
}

int eofpf_gram_update_metric(EOFPF_GRAM_STATE *gs, int tie_wind_xy, double prior_ridge)
{
    if (gs == NULL || gs->k_used < 4u)
    {
        return -1;
    }
    uint32_t K = gs->k_used;
    double   desc_flat[EOFPF_REG_MAX_K * EOFPF_REG_DIM];
    double   pw[EOFPF_REG_MAX_K * EOFPF_REG_MAX_K];
    memset(pw, 0, sizeof(pw));
    for (uint32_t i = 0; i < K; i++)
    {
        for (int d = 0; d < EOFPF_REG_DIM; d++)
        {
            desc_flat[(size_t) i * EOFPF_REG_DIM + d] = gs->desc[i][d];
        }
        for (uint32_t j = 0; j < K; j++)
        {
            if (i != j && gs->desc_mode[i] == gs->desc_mode[j] && gs->w_eff[i] >= 500.0 &&
                gs->w_eff[j] >= 500.0)
            {
                pw[(size_t) i * K + j] = sqrt(gs->w_eff[i] * gs->w_eff[j]);
            }
        }
    }
    int    tie_xy[EOFPF_REG_DIM] = { 0, 0, 1, 2 };
    double new_sc[EOFPF_REG_DIM];
    double r2 = 0.0;
    if (rv_fit_nnls_metric(K, EOFPF_REG_DIM, desc_flat, gs->last_xfer.d_model, pw,
                           tie_wind_xy ? tie_xy : NULL, gs->desc_scale, prior_ridge, 0.05, 50.0,
                           new_sc, &r2) != 0)
    {
        return -1;
    }
    gs->last_metric_r2 = r2;
    /* Normalize so RMS scale across dims stays bounded, then EMA-blend gently when R^2 is informative */
    double s2 = 0.0;
    for (int d = 0; d < EOFPF_REG_DIM; d++)
    {
        s2 += new_sc[d] * new_sc[d];
    }
    if (r2 > 0.25 && s2 > 1.0e-12)
    {
        double nf = sqrt((double) EOFPF_REG_DIM / s2);
        for (int d = 0; d < EOFPF_REG_DIM; d++)
        {
            double tgt = new_sc[d] * nf;
            double hi  = (d == 3) ? 1.5 : 2.0;
            if (tgt < 0.5)
            {
                tgt = 0.5;
            }
            if (tgt > hi)
            {
                tgt = hi;
            }
            gs->desc_scale[d] = 0.85 * gs->desc_scale[d] + 0.15 * tgt;
        }
    }
    return 0;
}

int eofpf_gram_score_bw_ladder(const EOFPF_GRAM_STATE *gs,
                               const double            desc_now[EOFPF_REG_DIM],
                               double                  kappa,
                               double                  base_bw,
                               double                  reg_rel,
                               const double           *X_blk0,
                               const double           *Y_blk0,
                               uint32_t                n_chunk,
                               RV_BW_LADDER           *lad)
{
    if (gs == NULL || lad == NULL || gs->k_used < 2u || X_blk0 == NULL || Y_blk0 == NULL ||
        n_chunk < 8u)
    {
        return -1;
    }
    uint32_t b_full = (gs->B <= gs->eff_modes) ? gs->B : gs->eff_modes;
    uint32_t P_full = gs->P;
    uint32_t b_sub  = (b_full < 16u) ? b_full : 16u;
    uint32_t P_sub  = (P_full < 8u) ? P_full : 8u;
    uint32_t D_full = P_full * b_full;
    uint32_t D_sub  = P_sub * b_sub;
    size_t   dd     = (size_t) D_sub * D_sub;
    size_t   db     = (size_t) D_sub * b_sub;

    double *G_sub = (double *) calloc((size_t) gs->k_used * dd, sizeof(double));
    double *R_sub = (double *) calloc((size_t) gs->k_used * db, sizeof(double));
    double *G_mix = (double *) calloc(dd, sizeof(double));
    double *R_mix = (double *) calloc(db, sizeof(double));
    double *W_mix = (double *) calloc(db, sizeof(double));
    if (!G_sub || !R_sub || !G_mix || !R_mix || !W_mix)
    {
        free(G_sub);
        free(R_sub);
        free(G_mix);
        free(R_mix);
        free(W_mix);
        return -1;
    }

    uint32_t m_off = 0u;
    for (uint32_t k = 0; k < gs->k_used; k++)
    {
        uint32_t b0, p0;
        extract_sub_gram(gs, k, &b0, &p0, &m_off, G_sub + (size_t) k * dd, R_sub + (size_t) k * db);
    }

    double err2[RV_NB_BW];
    for (uint32_t bi = 0; bi < RV_NB_BW; bi++)
    {
        double mult    = lad->bw_mult[bi];
        double bw_cur  = (mult > 0.0) ? (base_bw * mult) : 0.0;
        double inv2bw2 = (bw_cur > 1.0e-6) ? (0.5 / (bw_cur * bw_cur)) : 0.0;
        memset(G_mix, 0, sizeof(double) * dd);
        memset(R_mix, 0, sizeof(double) * db);
        double w_tot = 0.0;
        for (uint32_t k = 0; k < gs->k_used; k++)
        {
            if (gs->w_eff[k] <= 0.0)
            {
                continue;
            }
            double wk = 1.0;
            if (inv2bw2 > 0.0)
            {
                double d2 = eofpf_gram_desc_dist2_scaled(gs, desc_now, gs->desc[k]);
                wk        = kappa + (1.0 - kappa) * exp(-d2 * inv2bw2);
            }
            const double *gk = G_sub + (size_t) k * dd;
            const double *rk = R_sub + (size_t) k * db;
            for (size_t q = 0; q < dd; q++)
            {
                G_mix[q] += wk * gk[q];
            }
            for (size_t q = 0; q < db; q++)
            {
                R_mix[q] += wk * rk[q];
            }
            w_tot += wk * gs->w_eff[k];
        }
        double tr = 0.0;
        for (uint32_t d = 0; d < D_sub; d++)
        {
            tr += G_mix[(size_t) d * D_sub + d];
        }
        double lam = fmax(reg_rel, 1.0e-4) * fmax(tr / (double) D_sub, 1.0e-12);
        double mse = 0.0;
        if (w_tot > 16.0 && solve_sub_zoh_ridge(D_sub, b_sub, G_mix, R_mix, lam, W_mix, NULL) == 0)
        {
            for (uint32_t r = 0; r < n_chunk; r++)
            {
                const double *xrow = X_blk0 + (size_t) r * D_full;
                const double *yrow = Y_blk0 + (size_t) r * b_full;
                for (uint32_t jm = 0; jm < b_sub; jm++)
                {
                    double pred = 0.0;
                    for (uint32_t kp = 0; kp < P_sub; kp++)
                    {
                        for (uint32_t im = 0; im < b_sub; im++)
                        {
                            pred += xrow[(size_t) kp * b_full + (m_off + im)] *
                                    W_mix[(size_t) (kp * b_sub + im) * b_sub + jm];
                        }
                    }
                    double e = yrow[m_off + jm] - pred;
                    mse     += e * e;
                }
            }
            mse /= ((double) n_chunk * (double) b_sub);
        }
        err2[bi] = mse;
    }

    rv_bw_ladder_update(lad, err2, 15.0);

    free(G_sub);
    free(R_sub);
    free(G_mix);
    free(R_mix);
    free(W_mix);
    return 0;
}
