// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    mfilt_fgate_math.c
 * @brief   FP64 eigen-subspace block gate solver for mfilt Fisher information gate (Layer-1 add-on)
 */

// MILK_CMAKE_REQUEST_LAPACKE
// MILK_CMAKE_REQUEST_BLAS

#include <math.h>
#include <stdlib.h>
#include <string.h>

#if defined(HAVE_BLAS) || defined(HAVE_LAPACKE)
#    include "milk_blas_lapacke.h"
#endif

#include "mfilt_fgate.h"

/* Symmetric eigendecomposition A = V * diag(eval) * V^T (columns of V = eigenvectors,
 * stored row-major: V[r * n + c] is r-th entry of c-th eigenvector).
 * Uses LAPACKE_dsyevd when available, else cyclic Jacobi fallback. */
static int mfilt_fg_sym_eig_f64(const double *A, double *V, double *eval, int n)
{
    memcpy(V, A, (size_t) n * (size_t) n * sizeof(double));
#ifdef HAVE_LAPACKE
    lapack_int info = LAPACKE_dsyevd(LAPACK_ROW_MAJOR, 'V', 'U', (lapack_int) n, V, (lapack_int) n,
                                     eval);
    return (info == 0) ? 0 : -1;
#else
    double *B = (double *) malloc((size_t) n * (size_t) n * sizeof(double));
    if (B == NULL)
    {
        return -1;
    }
    memcpy(B, A, (size_t) n * (size_t) n * sizeof(double));
    memset(V, 0, (size_t) n * (size_t) n * sizeof(double));
    for (int i = 0; i < n; i++)
    {
        V[(size_t) i * (size_t) n + (size_t) i] = 1.0;
    }
    for (int sweep = 0; sweep < 40; sweep++)
    {
        double off = 0.0;
        for (int p = 0; p < n - 1; p++)
        {
            for (int q = p + 1; q < n; q++)
            {
                double apq = B[(size_t) p * (size_t) n + (size_t) q];
                off += apq * apq;
            }
        }
        if (off < 1e-24)
        {
            break;
        }
        for (int p = 0; p < n - 1; p++)
        {
            for (int q = p + 1; q < n; q++)
            {
                double apq = B[(size_t) p * (size_t) n + (size_t) q];
                if (fabs(apq) < 1e-15)
                {
                    continue;
                }
                double app = B[(size_t) p * (size_t) n + (size_t) p];
                double aqq = B[(size_t) q * (size_t) n + (size_t) q];
                double tau = (aqq - app) / (2.0 * apq);
                double t   = (tau >= 0.0) ? (1.0 / (tau + sqrt(1.0 + tau * tau)))
                                          : (-1.0 / (-tau + sqrt(1.0 + tau * tau)));
                double c   = 1.0 / sqrt(1.0 + t * t);
                double s   = t * c;
                B[(size_t) p * (size_t) n + (size_t) p] = app - t * apq;
                B[(size_t) q * (size_t) n + (size_t) q] = aqq + t * apq;
                B[(size_t) p * (size_t) n + (size_t) q] = 0.0;
                B[(size_t) q * (size_t) n + (size_t) p] = 0.0;
                for (int r = 0; r < n; r++)
                {
                    if (r != p && r != q)
                    {
                        double brp = B[(size_t) r * (size_t) n + (size_t) p];
                        double brq = B[(size_t) r * (size_t) n + (size_t) q];
                        double nrp = c * brp - s * brq;
                        double nrq = s * brp + c * brq;
                        B[(size_t) r * (size_t) n + (size_t) p] = nrp;
                        B[(size_t) p * (size_t) n + (size_t) r] = nrp;
                        B[(size_t) r * (size_t) n + (size_t) q] = nrq;
                        B[(size_t) q * (size_t) n + (size_t) r] = nrq;
                    }
                    double vrp = V[(size_t) r * (size_t) n + (size_t) p];
                    double vrq = V[(size_t) r * (size_t) n + (size_t) q];
                    V[(size_t) r * (size_t) n + (size_t) p] = c * vrp - s * vrq;
                    V[(size_t) r * (size_t) n + (size_t) q] = s * vrp + c * vrq;
                }
            }
        }
    }
    for (int i = 0; i < n; i++)
    {
        eval[i] = B[(size_t) i * (size_t) n + (size_t) i];
    }
    free(B);
    return 0;
#endif
}

static void mfilt_fg_reconstruct_sym(const double *Q,
                                     const double *eigs,
                                     double       *tmp,
                                     double       *Wk,
                                     float        *W_out,
                                     int           n)
{
    const size_t n2 = (size_t) n * (size_t) n;
    for (int r = 0; r < n; r++)
    {
        const double *restrict qrow = Q + (size_t) r * (size_t) n;
        double *restrict       trow = tmp + (size_t) r * (size_t) n;
        for (int i = 0; i < n; i++)
        {
            trow[i] = qrow[i] * eigs[i];
        }
    }
#ifdef HAVE_BLAS
    cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasTrans, n, n, n, 1.0, tmp, n, Q, n, 0.0, Wk, n);
#else
    for (int r = 0; r < n; r++)
    {
        const double *restrict tr = tmp + (size_t) r * (size_t) n;
        for (int c = r; c < n; c++)
        {
            const double *restrict qc  = Q + (size_t) c * (size_t) n;
            double                 acc = 0.0;
            for (int i = 0; i < n; i++)
            {
                acc += tr[i] * qc[i];
            }
            Wk[(size_t) r * (size_t) n + (size_t) c] = acc;
            Wk[(size_t) c * (size_t) n + (size_t) r] = acc;
        }
    }
#endif
    for (size_t i = 0; i < n2; i++)
    {
        double v = Wk[i];
        W_out[i] = isfinite(v) ? (float) v : 0.0f;
    }
}

/*
 * Symmetric Eigen-Subspace Block Gate Solver: W_k^abs and W_k^inc on [nb x nb].
 *
 * Factorizes live symmetric Fisher block F_k = Q * diag(mu_i) * Q^T (mu_i >= 0) and
 * gates along each principal sensing eigenvector q_i:
 *   W_k^abs = Q * diag((1-wm)*w_abs_i + wm) * Q^T
 *   W_k^inc = Q * diag(w_inc_i) * Q^T
 */
int mfilt_fgate_solve_block(MFILT_FGATE_STATE     *fg,
                            const float           *fblk_raw,
                            const MFILT_FGATE_CFG *cfg,
                            float                  blk_inc_blend,
                            double                 eff_ref_alpha,
                            float                 *min_eig_out)
{
    const int    n  = (int) fg->nb;
    const size_t n2 = (size_t) n * (size_t) n;
    const double wm = (cfg->w_min >= 0.0f && cfg->w_min < 0.95f) ? (double) cfg->w_min : 0.0;

    /* 1. Symmetrize live F_k in FP64 and update slow reference F_ref */
    double tr_f = 0.0;
    for (int r = 0; r < n; r++)
    {
        for (int c = r; c < n; c++)
        {
            double v = 0.5 * ((double) fblk_raw[(size_t) r * (size_t) n + (size_t) c] +
                              (double) fblk_raw[(size_t) c * (size_t) n + (size_t) r]);
            if (!isfinite(v))
            {
                v = 0.0;
            }
            fg->d_F[(size_t) r * (size_t) n + (size_t) c] = v;
            fg->d_F[(size_t) c * (size_t) n + (size_t) r] = v;
        }
        double d = fg->d_F[(size_t) r * (size_t) n + (size_t) r];
        if (d < 0.0)
        {
            d                                             = 0.0;
            fg->d_F[(size_t) r * (size_t) n + (size_t) r] = 0.0;
        }
        tr_f += d;
    }

    if (!fg->has_ref_blk && tr_f > 0.0)
    {
        memcpy(fg->fref_blk, fg->d_F, n2 * sizeof(double));
        fg->has_ref_blk = 1;
    }
    else if (fg->has_ref_blk && eff_ref_alpha > 0.0)
    {
        double om = 1.0 - eff_ref_alpha;
        for (size_t i = 0; i < n2; i++)
        {
            fg->fref_blk[i] = om * fg->fref_blk[i] + eff_ref_alpha * fg->d_F[i];
        }
    }

    /* 2. Eigendecompose F_k = Q * diag(mu) * Q^T (Q stored row-major in d_A, cols = eigvecs) */
    if (mfilt_fg_sym_eig_f64(fg->d_F, fg->d_A, fg->d_eval, n) != 0)
    {
        return -1;
    }

    /* 3. Compute Rayleigh quotients f_ref_i = q_i^T F_ref q_i via d_tmp = F_ref * Q */
    const int need_inc = fg->has_ref_blk && ((blk_inc_blend > 1e-4f) || (cfg->psol_enable != 0));
    if (need_inc)
    {
#ifdef HAVE_BLAS
        cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, n, n, n, 1.0, fg->fref_blk, n,
                    fg->d_A, n, 0.0, fg->d_tmp, n);
#else
        memset(fg->d_tmp, 0, n2 * sizeof(double));
        for (int r = 0; r < n; r++)
        {
            const double *restrict frow = fg->fref_blk + (size_t) r * (size_t) n;
            double *restrict       trow = fg->d_tmp + (size_t) r * (size_t) n;
            for (int k = 0; k < n; k++)
            {
                double                 frk  = frow[k];
                const double *restrict qrow = fg->d_A + (size_t) k * (size_t) n;
                for (int c = 0; c < n; c++)
                {
                    trow[c] += frk * qrow[c];
                }
            }
        }
#endif
    }

    /* 4. Per-eigenvector exact 1D Wiener gates w_abs_i and w_inc_i in [wm, 1.0] */
    const double beta = need_inc ? (double) blk_inc_blend : 0.0;
    const double omb  = 1.0 - beta;
    const double omw  = 1.0 - wm;
    double       wmin = 1.0;

    for (int i = 0; i < n; i++)
    {
        double mu = fg->d_eval[i];
        if (!isfinite(mu) || mu < 0.0)
        {
            mu = 0.0;
        }

        double lam_i  = 0.0;
        double fref_i = 0.0;
        for (int m = 0; m < n; m++)
        {
            double qmi = fg->d_A[(size_t) m * (size_t) n + (size_t) i];
            double l0  = (double) fg->lam0[m];
            if (!(l0 > 1e-18) || !isfinite(l0))
            {
                l0 = 1e-12;
            }
            lam_i += qmi * qmi * l0;
            if (need_inc)
            {
                fref_i += qmi * fg->d_tmp[(size_t) m * (size_t) n + (size_t) i];
            }
        }
        if (lam_i < 1e-18)
        {
            lam_i = 1e-18;
        }
        if (!isfinite(fref_i) || fref_i < 0.0)
        {
            fref_i = 0.0;
        }

        double wabs = (mu + lam_i > 1e-18) ? (mu / (mu + lam_i)) : 0.0;
        double winc = wabs;
        if (need_inc)
        {
            double wref = (fref_i + lam_i > 1e-18) ? (fref_i / (fref_i + lam_i)) : 0.0;
            winc        = (wref > 1e-6) ? (wabs / (wref + 1e-12)) : 0.0;
            if (winc > 1.0) winc = 1.0;
            if (winc < wm) winc = wm;
        }
        double wabs_f = omw * wabs + wm;
        double weff   = omb * wabs_f + beta * winc;
        if (!isfinite(weff) || weff < wm) weff = wm;
        if (weff > 1.0) weff = 1.0;

        fg->d_s[i]     = weff;
        fg->d_inv_s[i] = winc;
        if (weff < wmin)
        {
            wmin = weff;
        }
    }

    /* 5. Reconstruct symmetric W_blk = Q * diag(d_s) * Q^T */
    mfilt_fg_reconstruct_sym(fg->d_A, fg->d_s, fg->d_tmp, fg->d_Wk, fg->W_blk, n);
    fg->has_w_blk = 1;

    /* 6. Reconstruct W_inc_blk if needed separately (e.g., mode=2 blend or mode=1 + psol) */
    if (need_inc)
    {
        if (beta >= 0.9999)
        {
            memcpy(fg->W_inc_blk, fg->W_blk, n2 * sizeof(float));
        }
        else
        {
            mfilt_fg_reconstruct_sym(fg->d_A, fg->d_inv_s, fg->d_tmp, fg->d_Wk, fg->W_inc_blk, n);
        }
        fg->has_w_inc_blk = 1;
    }

    if (min_eig_out != NULL)
    {
        *min_eig_out = (float) wmin;
    }
    return 0;
}
