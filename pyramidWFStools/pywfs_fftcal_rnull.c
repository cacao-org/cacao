// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

// MILK_CMAKE_MANDATE_LAPACKE
// MILK_CMAKE_REQUEST_BLAS
// MILK_CMAKE_REQUEST_CFITSIO

#ifndef _GNU_SOURCE
#    define _GNU_SOURCE
#endif

/**
 * @file    pywfs_fftcal_rnull.c
 * @brief   Null-space spectral regularizer (R_null = B_null^T B_null) & flat-WF Fisher calibration
 */

#include <fftw3.h>
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "milk_blas_lapacke.h"

#include "pywfs_fftcal_internal.h"

void pywfs_cal_rnull_free(pywfs_cal_rnull_out_t *rn)
{
    if (rn == NULL)
    {
        return;
    }
    free(rn->Q_dm);
    free(rn->B_null);
    free(rn->rnull_diag);
    free(rn->mode_fish_tbl);
    free(rn->mode_nvar_m);
    free(rn->mode_fish_m);
    free(rn->mode_fish_blk);
    free(rn->mode_cov_marg_blk);
    memset(rn, 0, sizeof(*rn));
}

static void build_flat_fisher(pywfs_cal_fft_t       *fws,
                              const double          *B_row,
                              const double          *P_row,
                              const double          *pup_f,
                              const int             *act_yx,
                              int                    n_mode,
                              int                    n_pup_f,
                              uint32_t               fish_blk_nmode,
                              pywfs_cal_rnull_out_t *rn)
{
    const int    n_f     = fws->n_f;
    const int    osamp   = fws->osamp;
    const int    n_wf_f  = fws->n_wf_f;
    const int    pad_f   = fws->pad_f;
    const size_t n_f2    = fws->n_f2;
    const size_t n_cam2  = fws->n_cam2;
    const double inv_n2f = fws->inv_n2f;

    /* Exact unit-flux flat-reference Fisher matrix H_Q = J_Q J_Q^T in Q_dm basis */
    float  *J_q     = (float *) calloc((size_t) n_mode * n_cam2, sizeof(float));
    double *inv_sqI = (double *) malloc(n_cam2 * sizeof(double));
    double *di_cam  = (double *) malloc(n_cam2 * sizeof(double));
    if (J_q == NULL || inv_sqI == NULL || di_cam == NULL)
    {
        free(di_cam);
        free(inv_sqI);
        free(J_q);
        return;
    }

    for (size_t i = 0; i < n_cam2; i++)
    {
        inv_sqI[i] = (fws->I0_f_cal[i] > 1e-10) ? (1.0 / sqrt(fws->I0_f_cal[i])) : 0.0;
    }
    for (int m = 0; m < n_mode; m++)
    {
        const double *qm = rn->Q_dm + (size_t) m * (size_t) n_pup_f;
        memset(fws->fb_in, 0, n_f2 * sizeof(fftw_complex));
        for (int p = 0; p < n_pup_f; p++)
        {
            int    y           = act_yx[p] / n_wf_f;
            int    x           = act_yx[p] % n_wf_f;
            size_t dst         = (size_t) (pad_f + y) * (size_t) n_f + (size_t) (pad_f + x);
            fws->fb_in[dst][1] = pup_f[act_yx[p]] * qm[p]; /* i * A * q_m */
        }
        fftw_execute(fws->pf_fwd);
        for (size_t i = 0; i < n_f2; i++)
        {
            double ar         = fws->fb_out[i][0];
            double ai         = fws->fb_out[i][1];
            double mr         = fws->mfoc_re_f[i] * inv_n2f;
            double mi         = fws->mfoc_im_f[i] * inv_n2f;
            fws->fb_out[i][0] = ar * mr - ai * mi;
            fws->fb_out[i][1] = ar * mi + ai * mr;
        }
        fftw_execute(fws->pf_inv2);
        pywfs_cal_dew_to_dicamera(fws->Ew0_f, fws->Ew_tmp, fws->pg_f, n_f, osamp, di_cam);
        float *jm = J_q + (size_t) m * n_cam2;
        for (size_t i = 0; i < n_cam2; i++)
        {
            jm[i] = (float) (di_cam[i] * inv_sqI[i]);
        }
    }
    free(di_cam);
    free(inv_sqI);

    float  *H_f32     = (float *) calloc((size_t) n_mode * (size_t) n_mode, sizeof(float));
    double *H_q       = (double *) calloc((size_t) n_mode * (size_t) n_mode, sizeof(double));
    rn->mode_fish_tbl = (double *) calloc((size_t) 2 * (size_t) n_mode, sizeof(double));
    rn->mode_nvar_m   = (double *) calloc((size_t) n_mode, sizeof(double));
    if (H_f32 && H_q && rn->mode_fish_tbl && rn->mode_nvar_m)
    {
        cblas_ssyrk(CblasRowMajor, CblasUpper, CblasNoTrans, n_mode, (int) n_cam2, 1.0f, J_q,
                    (int) n_cam2, 0.0f, H_f32, n_mode);
        double tr_h   = 0.0;
        double hmin_d = 1e30, hmax_d = 0.0;
        for (int r = 0; r < n_mode; r++)
        {
            double diag          = (double) H_f32[(size_t) r * (size_t) n_mode + (size_t) r];
            rn->mode_fish_tbl[r] = diag;
            tr_h                += diag;
            if (diag < hmin_d) hmin_d = diag;
            if (diag > hmax_d) hmax_d = diag;
            for (int c = r; c < n_mode; c++)
            {
                double v = (double) H_f32[(size_t) r * (size_t) n_mode + (size_t) c];
                H_q[(size_t) r * (size_t) n_mode + (size_t) c] = v;
                H_q[(size_t) c * (size_t) n_mode + (size_t) r] = v;
            }
        }
        double h_reg = 1e-6 * (tr_h / (double) n_mode);
        if (h_reg < 1e-12) h_reg = 1e-12;
        for (int r = 0; r < n_mode; r++)
        {
            H_q[(size_t) r * (size_t) n_mode + (size_t) r] += h_reg;
        }
        free(H_f32);
        H_f32 = NULL;

        /* Cholesky factor H_q = U^T U -> exact diag(H_q^-1) and diag(A H_q^-1 A^T) */
        lapack_int info_c =
            LAPACKE_dpotrf(LAPACK_ROW_MAJOR, 'U', (lapack_int) n_mode, H_q, (lapack_int) n_mode);
        if (info_c == 0)
        {
            /* A = P_row @ Q_dm^T [n_mode x n_mode] -> solve X U = A (so X = A U^-1) */
            double *A_pq = (double *) calloc((size_t) n_mode * (size_t) n_mode, sizeof(double));
            if (A_pq != NULL)
            {
                cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasTrans, n_mode, n_mode, n_pup_f, 1.0,
                            P_row, n_pup_f, rn->Q_dm, n_pup_f, 0.0, A_pq, n_mode);
                cblas_dtrsm(CblasRowMajor, CblasRight, CblasUpper, CblasNoTrans, CblasNonUnit,
                            n_mode, n_mode, 1.0, H_q, n_mode, A_pq, n_mode);
                for (int m = 0; m < n_mode; m++)
                {
                    const double *xr = A_pq + (size_t) m * (size_t) n_mode;
                    double        s2 = 0.0;
                    for (int k = 0; k < n_mode; k++) s2 += xr[k] * xr[k];
                    rn->mode_nvar_m[m] = s2;
                }
                /* Exact marginal covariance block (F_full^-1)_lo,lo = X_lo X_lo^T */
                if (fish_blk_nmode > 0u)
                {
                    int nb = ((int) fish_blk_nmode < n_mode) ? (int) fish_blk_nmode : n_mode;
                    rn->mode_cov_marg_blk =
                        (double *) calloc((size_t) nb * (size_t) nb, sizeof(double));
                    if (rn->mode_cov_marg_blk != NULL)
                    {
                        cblas_dsyrk(CblasRowMajor, CblasUpper, CblasNoTrans, nb, n_mode, 1.0, A_pq,
                                    n_mode, 0.0, rn->mode_cov_marg_blk, nb);
                        for (int r = 0; r < nb; r++)
                        {
                            for (int c = r + 1; c < nb; c++)
                            {
                                size_t i_rc = (size_t) r * (size_t) nb + (size_t) c;
                                size_t i_cr = (size_t) c * (size_t) nb + (size_t) r;
                                rn->mode_cov_marg_blk[i_cr] = rn->mode_cov_marg_blk[i_rc];
                            }
                        }
                        rn->n_fish_blk = nb;
                    }
                }
                free(A_pq);
            }
            /* Exact output-DM-mode Fisher F_c = L H_q L^T = (L U^T)(L U^T)^T
             * where L = B_row @ Q_dm^T [n_mode x n_mode] and H_q = U^T U. */
            double *L_bq    = (double *) calloc((size_t) n_mode * (size_t) n_mode, sizeof(double));
            rn->mode_fish_m = (double *) calloc((size_t) n_mode, sizeof(double));
            if (L_bq != NULL && rn->mode_fish_m != NULL)
            {
                cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasTrans, n_mode, n_mode, n_pup_f, 1.0,
                            B_row, n_pup_f, rn->Q_dm, n_pup_f, 0.0, L_bq, n_mode);
                cblas_dtrmm(CblasRowMajor, CblasRight, CblasUpper, CblasTrans, CblasNonUnit, n_mode,
                            n_mode, 1.0, H_q, n_mode, L_bq, n_mode);
                for (int m = 0; m < n_mode; m++)
                {
                    const double *zr = L_bq + (size_t) m * (size_t) n_mode;
                    double        s2 = 0.0;
                    for (int k = 0; k < n_mode; k++) s2 += zr[k] * zr[k];
                    rn->mode_fish_m[m] = s2;
                }
                if (fish_blk_nmode > 0u)
                {
                    int nb = ((int) fish_blk_nmode < n_mode) ? (int) fish_blk_nmode : n_mode;
                    rn->mode_fish_blk = (double *) calloc((size_t) nb * (size_t) nb, sizeof(double));
                    if (rn->mode_fish_blk != NULL)
                    {
                        cblas_dsyrk(CblasRowMajor, CblasUpper, CblasNoTrans, nb, n_mode, 1.0, L_bq,
                                    n_mode, 0.0, rn->mode_fish_blk, nb);
                        for (int r = 0; r < nb; r++)
                        {
                            for (int c = r + 1; c < nb; c++)
                            {
                                size_t i_rc            = (size_t) r * (size_t) nb + (size_t) c;
                                size_t i_cr            = (size_t) c * (size_t) nb + (size_t) r;
                                rn->mode_fish_blk[i_cr] = rn->mode_fish_blk[i_rc];
                            }
                        }
                        rn->n_fish_blk = nb;
                    }
                }
            }
            free(L_bq);
            /* Invert H_q in-place for exact diag(H_q^-1) -> mode_fish_tbl[n_mode..] */
            if (LAPACKE_dpotri(LAPACK_ROW_MAJOR, 'U', (lapack_int) n_mode, H_q,
                               (lapack_int) n_mode) == 0)
            {
                double vmax_inv = 0.0;
                for (int m = 0; m < n_mode; m++)
                {
                    double vi = H_q[(size_t) m * (size_t) n_mode + (size_t) m];
                    if (vi < 0.0) vi = 0.0;
                    rn->mode_fish_tbl[n_mode + m] = vi;
                    if (vi > vmax_inv) vmax_inv = vi;
                }
                rn->min_h_dm  = (vmax_inv > 1e-18) ? (1.0 / vmax_inv) : hmin_d;
                rn->cond_h_dm = (rn->min_h_dm > 1e-18) ? (hmax_d / rn->min_h_dm) : 0.0;
            }
            else
            {
                for (int m = 0; m < n_mode; m++)
                {
                    double d                      = rn->mode_fish_tbl[m];
                    rn->mode_fish_tbl[n_mode + m] = (d > 1e-12) ? (1.0 / d) : 0.0;
                }
                rn->min_h_dm  = hmin_d;
                rn->cond_h_dm = (hmin_d > 1e-18) ? (hmax_d / hmin_d) : 0.0;
            }
        }
        else
        {
            for (int m = 0; m < n_mode; m++)
            {
                double d                      = rn->mode_fish_tbl[m];
                rn->mode_fish_tbl[n_mode + m] = (d > 1e-12) ? (1.0 / d) : 0.0;
                rn->mode_nvar_m[m]            = rn->mode_fish_tbl[n_mode + m];
            }
            rn->min_h_dm  = hmin_d;
            rn->cond_h_dm = (hmin_d > 1e-18) ? (hmax_d / hmin_d) : 0.0;
        }
    }
    free(H_f32);
    free(H_q);
    free(J_q);
}

void pywfs_cal_build_rnull_and_fisher(pywfs_cal_fft_t       *fws,
                                      const double          *B_row,
                                      const double          *P_row,
                                      const double          *pup_f,
                                      const uint8_t         *mask_f,
                                      const int             *act_yx,
                                      int                    n_mode,
                                      int                    n_pup_f,
                                      uint32_t               fish_blk_nmode,
                                      pywfs_cal_rnull_out_t *rn)
{
    memset(rn, 0, sizeof(*rn));
    if (n_mode <= 0 || n_mode >= n_pup_f)
    {
        return;
    }

    const int n_wf_f = fws->n_wf_f;
    rn->Q_dm         = (double *) malloc((size_t) n_mode * (size_t) n_pup_f * sizeof(double));
    double *tau_lq   = (double *) calloc((size_t) n_mode, sizeof(double));
    if (rn->Q_dm == NULL || tau_lq == NULL)
    {
        free(tau_lq);
        pywfs_cal_rnull_free(rn);
        return;
    }

    memcpy(rn->Q_dm, B_row, (size_t) n_mode * (size_t) n_pup_f * sizeof(double));
    lapack_int info_lq = LAPACKE_dgelqf(LAPACK_ROW_MAJOR, (lapack_int) n_mode, (lapack_int) n_pup_f,
                                        rn->Q_dm, (lapack_int) n_pup_f, tau_lq);
    if (info_lq == 0)
    {
        info_lq = LAPACKE_dorglq(LAPACK_ROW_MAJOR, (lapack_int) n_mode, (lapack_int) n_pup_f,
                                 (lapack_int) n_mode, rn->Q_dm, (lapack_int) n_pup_f, tau_lq);
    }
    free(tau_lq);
    if (info_lq != 0)
    {
        return;
    }

    /* For oversampled (osamp > 1) or large pupil grids (n_pup_f > 6000), skip dense N_pup x N_pup
     * eigendecomposition and use exact Q-factorized R_null = (I - Q^T Q) L (I - Q^T Q) at runtime.
     * Compute exact diag(R_null)[p] = deg[p] - 2*(Q^T LQ)_{pp} + (Q^T (Q L Q^T) Q)_{pp} in O(M^2*N). */
    if (fws->osamp > 1 || n_pup_f > 6000)
    {
        int    *wf2p   = (int *) malloc((size_t) n_wf_f * (size_t) n_wf_f * sizeof(int));
        int    *nb_cnt = (int *) calloc((size_t) n_pup_f, sizeof(int));
        int    *nb_idx = (int *) calloc((size_t) n_pup_f * 4u, sizeof(int));
        double *LQ     = (double *) calloc((size_t) n_mode * (size_t) n_pup_f, sizeof(double));
        double *GL     = (double *) calloc((size_t) n_mode * (size_t) n_mode, sizeof(double));
        double *W      = (double *) calloc((size_t) n_mode * (size_t) n_pup_f, sizeof(double));
        rn->rnull_diag = (double *) calloc((size_t) n_pup_f, sizeof(double));
        if (wf2p && nb_cnt && nb_idx && LQ && GL && W && rn->rnull_diag)
        {
            for (int i = 0; i < n_wf_f * n_wf_f; i++) wf2p[i] = -1;
            for (int p = 0; p < n_pup_f; p++) wf2p[act_yx[p]] = p;
            const int dy4[4] = { -1, 1, 0, 0 };
            const int dx4[4] = { 0, 0, -1, 1 };
            for (int p = 0; p < n_pup_f; p++)
            {
                int     yx  = act_yx[p];
                int     py  = yx / n_wf_f;
                int     px  = yx % n_wf_f;
                uint8_t qp  = (uint8_t) ((mask_f[yx] >> 2) & 7u);
                int     deg = 0;
                for (int d = 0; d < 4; d++)
                {
                    int ny = py + dy4[d];
                    int nx = px + dx4[d];
                    if (ny < 0 || ny >= n_wf_f || nx < 0 || nx >= n_wf_f) continue;
                    int nyx = ny * n_wf_f + nx;
                    int q   = wf2p[nyx];
                    if (q < 0) continue;
                    uint8_t qq = (uint8_t) ((mask_f[nyx] >> 2) & 7u);
                    if (qp == 0u || qq == 0u || qp == qq)
                    {
                        nb_idx[p * 4 + deg++] = q;
                    }
                }
                nb_cnt[p] = deg;
            }
            for (int m = 0; m < n_mode; m++)
            {
                const double *qm  = rn->Q_dm + (size_t) m * (size_t) n_pup_f;
                double       *lqm = LQ + (size_t) m * (size_t) n_pup_f;
                for (int p = 0; p < n_pup_f; p++)
                {
                    int    deg = nb_cnt[p];
                    double acc = (double) deg * qm[p];
                    for (int k = 0; k < deg; k++) acc -= qm[nb_idx[p * 4 + k]];
                    lqm[p] = acc;
                }
            }
            cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasTrans, n_mode, n_mode, n_pup_f, 1.0,
                        rn->Q_dm, n_pup_f, LQ, n_pup_f, 0.0, GL, n_mode);
            cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, n_mode, n_pup_f, n_mode, 1.0,
                        GL, n_mode, rn->Q_dm, n_pup_f, 0.0, W, n_pup_f);
            for (int p = 0; p < n_pup_f; p++)
            {
                rn->rnull_diag[p] = (double) nb_cnt[p];
            }
            for (int m = 0; m < n_mode; m++)
            {
                const double *qm  = rn->Q_dm + (size_t) m * (size_t) n_pup_f;
                const double *lqm = LQ + (size_t) m * (size_t) n_pup_f;
                const double *wm  = W + (size_t) m * (size_t) n_pup_f;
                for (int p = 0; p < n_pup_f; p++)
                {
                    rn->rnull_diag[p] += qm[p] * (wm[p] - 2.0 * lqm[p]);
                }
            }
            for (int p = 0; p < n_pup_f; p++)
            {
                if (rn->rnull_diag[p] < 0.0) rn->rnull_diag[p] = 0.0;
            }
            rn->B_null        = NULL;
            rn->n_null        = 0;
            rn->rnull_err     = 0.0;
            rn->rnull_nullity = 0.0;
            rn->has_rnull     = 1;
        }
        free(wf2p);
        free(nb_cnt);
        free(nb_idx);
        free(LQ);
        free(GL);
        free(W);
        if (rn->has_rnull)
        {
            build_flat_fisher(fws, B_row, P_row, pup_f, act_yx, n_mode, n_pup_f, fish_blk_nmode,
                              rn);
        }
        return;
    }

    /* Build N_perp = I - Q_dm^T Q_dm [n_pup_f x n_pup_f] */
    size_t  np2_sz = (size_t) n_pup_f * (size_t) n_pup_f;
    double *Nperp  = (double *) calloc(np2_sz, sizeof(double));
    double *LNperp = (double *) calloc(np2_sz, sizeof(double));
    double *Rnull  = (double *) calloc(np2_sz, sizeof(double));
    int    *wf2p   = (int *) malloc((size_t) n_wf_f * (size_t) n_wf_f * sizeof(int));
    if (Nperp && LNperp && Rnull && wf2p)
    {
        for (int i = 0; i < n_wf_f * n_wf_f; i++) wf2p[i] = -1;
        for (int p = 0; p < n_pup_f; p++) wf2p[act_yx[p]] = p;

        for (int p = 0; p < n_pup_f; p++)
        {
            Nperp[(size_t) p * (size_t) n_pup_f + (size_t) p] = 1.0;
        }
        cblas_dsyrk(CblasRowMajor, CblasUpper, CblasTrans, n_pup_f, n_mode, -1.0, rn->Q_dm, n_pup_f,
                    1.0, Nperp, n_pup_f);
        for (int r = 0; r < n_pup_f; r++)
        {
            for (int c = 0; c < r; c++)
            {
                Nperp[(size_t) r * (size_t) n_pup_f + (size_t) c] =
                    Nperp[(size_t) c * (size_t) n_pup_f + (size_t) r];
            }
        }

        /* Apply exact spider-island 4-neighbor graph Laplacian L to columns of N_perp:
         * island ID is encoded identically to pywfs_fft_core.h as (mask_f >> 2) & 7 */
        const int dy4[4] = { -1, 1, 0, 0 };
        const int dx4[4] = { 0, 0, -1, 1 };
        for (int p = 0; p < n_pup_f; p++)
        {
            int     yx = act_yx[p];
            int     py = yx / n_wf_f;
            int     px = yx % n_wf_f;
            uint8_t qp = (uint8_t) ((mask_f[yx] >> 2) & 7u);
            int     nb[4];
            int     deg = 0;
            for (int d = 0; d < 4; d++)
            {
                int ny = py + dy4[d];
                int nx = px + dx4[d];
                if (ny < 0 || ny >= n_wf_f || nx < 0 || nx >= n_wf_f) continue;
                int nyx = ny * n_wf_f + nx;
                int q   = wf2p[nyx];
                if (q < 0) continue;
                uint8_t qq = (uint8_t) ((mask_f[nyx] >> 2) & 7u);
                if (qp == 0u || qq == 0u || qp == qq)
                {
                    nb[deg++] = q;
                }
            }
            double       *dst = LNperp + (size_t) p * (size_t) n_pup_f;
            const double *src = Nperp + (size_t) p * (size_t) n_pup_f;
            double        df  = (double) deg;
            for (int c = 0; c < n_pup_f; c++)
            {
                double acc = df * src[c];
                for (int k = 0; k < deg; k++)
                {
                    acc -= Nperp[(size_t) nb[k] * (size_t) n_pup_f + (size_t) c];
                }
                dst[c] = acc;
            }
        }

        /* R_null = N_perp * (L N_perp), exact symmetrization */
        cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, n_pup_f, n_pup_f, n_pup_f, 1.0,
                    Nperp, n_pup_f, LNperp, n_pup_f, 0.0, Rnull, n_pup_f);
        rn->rnull_diag = (double *) calloc((size_t) n_pup_f, sizeof(double));
        for (int r = 0; r < n_pup_f; r++)
        {
            rn->rnull_diag[r] = Rnull[(size_t) r * (size_t) n_pup_f + (size_t) r];
            if (rn->rnull_diag[r] < 0.0) rn->rnull_diag[r] = 0.0;
            for (int c = r + 1; c < n_pup_f; c++)
            {
                double avg = 0.5 * (Rnull[(size_t) r * (size_t) n_pup_f + (size_t) c] +
                                    Rnull[(size_t) c * (size_t) n_pup_f + (size_t) r]);
                Rnull[(size_t) r * (size_t) n_pup_f + (size_t) c] = avg;
                Rnull[(size_t) c * (size_t) n_pup_f + (size_t) r] = avg;
            }
        }

        /* Eigendecompose symmetric PSD R_null -> exact factor B_null = Sigma^{1/2} U^T */
        double    *evals   = (double *) calloc((size_t) n_pup_f, sizeof(double));
        lapack_int info_ev = LAPACKE_dsyevd(LAPACK_ROW_MAJOR, 'V', 'U', (lapack_int) n_pup_f, Rnull,
                                            (lapack_int) n_pup_f, evals);
        if (info_ev == 0 && evals[n_pup_f - 1] > 1e-12)
        {
            double ev_thr = 1e-5 * evals[n_pup_f - 1];
            int    k_cnt  = 0;
            for (int i = n_pup_f - 1; i >= 0; i--)
            {
                if (evals[i] > ev_thr)
                    k_cnt++;
                else
                    break;
            }
            if (k_cnt > 0)
            {
                rn->B_null = (double *) calloc((size_t) k_cnt * (size_t) n_pup_f, sizeof(double));
                if (rn->B_null != NULL)
                {
                    /* Columns of Rnull are eigenvectors in ascending order; store
                     * rows of B_null in descending eigenvalue order. */
                    for (int k = 0; k < k_cnt; k++)
                    {
                        int     col = n_pup_f - 1 - k;
                        double  sv  = sqrt(evals[col]);
                        double *row = rn->B_null + (size_t) k * (size_t) n_pup_f;
                        for (int p = 0; p < n_pup_f; p++)
                        {
                            row[p] = sv * Rnull[(size_t) p * (size_t) n_pup_f + (size_t) col];
                        }
                    }
                    /* Verify exact diagonal reconstruction and DM nullity ||B Q^T|| / ||B|| */
                    double max_derr = 0.0;
                    double b_frob2  = 0.0;
                    for (int p = 0; p < n_pup_f; p++)
                    {
                        double acc = 0.0;
                        for (int k = 0; k < k_cnt; k++)
                        {
                            double v = rn->B_null[(size_t) k * (size_t) n_pup_f + (size_t) p];
                            acc     += v * v;
                        }
                        b_frob2 += acc;
                        double d = fabs(acc - rn->rnull_diag[p]);
                        if (d > max_derr) max_derr = d;
                    }
                    double *BQt =
                        (double *) calloc((size_t) k_cnt * (size_t) n_mode, sizeof(double));
                    if (BQt != NULL)
                    {
                        cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasTrans, k_cnt, n_mode, n_pup_f,
                                    1.0, rn->B_null, n_pup_f, rn->Q_dm, n_pup_f, 0.0, BQt, n_mode);
                        double bq2 = 0.0;
                        for (size_t i = 0; i < (size_t) k_cnt * (size_t) n_mode; i++)
                        {
                            bq2 += BQt[i] * BQt[i];
                        }
                        rn->rnull_nullity = sqrt(bq2 / (b_frob2 > 1e-18 ? b_frob2 : 1.0));
                        free(BQt);
                    }
                    rn->rnull_err = max_derr;
                    rn->n_null    = k_cnt;
                    rn->has_rnull = 1;
                }
            }
        }
        free(evals);
    }
    free(wf2p);
    free(Rnull);
    free(LNperp);
    free(Nperp);

    if (rn->has_rnull)
    {
        build_flat_fisher(fws, B_row, P_row, pup_f, act_yx, n_mode, n_pup_f, fish_blk_nmode, rn);
    }
}
