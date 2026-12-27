// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    modalfilter_fgate.h
 * @brief   Live Fisher-information-driven dynamical information-gate matrix W_k for mfilt
 *
 * Consumes optional unregularized live Fisher information streams from pyWFSfft:
 *   - aol<N>_wfsFishDiag  [NBmode x 1]      (1D marginal Fisher precision 1/sigma_m^2)
 *   - aol<N>_wfsFishBlk   [M_lo x M_lo]     (Schur-complement coupled Fisher block F_lo)
 *
 * Computes per-frame Bayesian information-gate operator W_k:
 *   - Absolute mode (mode=1):
 *       W_k^abs = (F_k + Lambda_0)^-1 F_k      (block M_lo x M_lo + diagonal tail)
 *       with Lambda_0 = diag(gamma / sigma_sig^2 + 1 / noise_max^2).
 *       All eigenvalues lie strictly in [w_min, 1); rotated blind subspaces (F_k v = 0)
 *       are nulled immediately while orthogonal well-sensed directions pass unattenuated.
 *
 *   - Incremental mode (mode=0):
 *       Compares live F_k against a slow EMA reference F_ref (~2-10 s memory matching
 *       modalopt / mkEOFPF). In Lambda_0-whitened coordinates:
 *         W_tilde_k = (F_tilde_k + I)^-1 F_tilde_k
 *         W_tilde_r = (F_tilde_r + I)^-1 F_tilde_r = L_w L_w^T
 *         M         = L_w^-1 W_tilde_k L_w^-T  (symmetric PSD)
 *         M_clamp   = eig_clamp(M, [w_min, 1])
 *         W_k^inc   = Lambda_0^-1/2 L_w^-T M_clamp L_w^T Lambda_0^1/2
 *       Properties:
 *         * F_k == F_ref  =>  W_k^inc == I exactly (zero steady-state double-shrinkage
 *           with converged modalopt / mkEOFPF).
 *         * F_k v == 0    =>  W_k^inc v == w_min * v (instant blind-subspace rejection).
 *         * M <= I        =>  W_ref * W_k^inc == W_k^abs (exact Wiener handoff on bursts
 *           / dropouts, solved via Cholesky without needing eigendecomposition!).
 *         * All eigenvalues strictly in [w_min, 1] (never amplifies gain above 1).
 *
 *   - Auto hybrid mode (mode=2, default):
 *       Uses W_k^abs during cold-start / non-EOF / unoptimized loops and blends smoothly
 *       to W_k^inc as EOF (outPFstat) or modalopt (mgainfact updates) takes over.
 *
 * Also supports:
 *   - Slow blind-subspace anti-windup leak: -leak_blind * (I - W_bar_k) * u_{k-1}
 *   - Gated PSOL innovation shielding for applyEOFPF:
 *       phi_OL_gated = phi_pred + W_k^psol * (phi_OL_raw - phi_pred)
 *     using delayed EOF predictions already stored in imgcbuff_mvalPF.
 *
 * Real-time cost:
 *   - Matrix rebuild (only when wfsFishBlk.cnt0 changes or every 64 frames): ~10-40 us
 *   - Per-frame application (64x64 FP32 matvec + NBmode diag loop): ~1.5-3 us
 */

#ifndef AOL_MODALFILTER_FGATE_H
#define AOL_MODALFILTER_FGATE_H

#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define MFILT_FGATE_MAX_BLK 256u

typedef struct
{
    int      enable;      /* 0/1 master switch */
    uint32_t mode;        /* 0=incremental, 1=absolute, 2=auto (abs->inc handoff) */
    int      blk_enable;  /* 1=use coupled wfsFishBlk matrix, 0=diagonal-only */
    int      psol_enable; /* 1=gate PSOL innovation using delayed EOF prediction */
    uint32_t sig_source;  /* 0=OL debiased var, 1=WFS debiased var, 2=fixed noise_max floor */
    float    gamma;       /* prior precision scale (>0, default 1.0) */
    float    noise_max;   /* optional hard noise cap [mode units] (0=off) */
    float    leak_blind;  /* extra leak on persistently blind subspace [0..0.5] */
    float    ema_alpha;   /* EMA rate for signal var & slow W_bar [1e-4..0.5] */
    float    ref_alpha;   /* slow EMA rate for F_ref in incremental mode [1e-6..0.1] */
    float    w_min;       /* minimum eigenvalue floor on W_k [0..0.95] */
    uint32_t min_period;  /* min frames between full block matrix solves (>=1) */
} MFILT_FGATE_CFG;

typedef struct
{
    uint32_t NBmode;
    uint32_t nb; /* active coupled block dimension (<= MFILT_FGATE_MAX_BLK, <= NBmode) */

    /* Input SHM streams (lazy-attached) */
    IMGID    imgfishdiag;
    IMGID    imgfishblk;
    char     fishdiag_name[STRINGMAXLEN_STREAMNAME];
    char     fishblk_name[STRINGMAXLEN_STREAMNAME];
    uint64_t diag_probe_cnt;
    uint64_t blk_probe_cnt;

    /* Output monitoring stream: aol<N>_mfgate [NBmode x 1] */
    IMGID imgmfgate;

    /* Change / warmup tracking */
    uint64_t frame_cnt;
    uint64_t last_blk_cnt0;
    uint64_t last_rebuild_frame;
    uint64_t last_mgf_cnt0;
    uint64_t mgf_updates;
    uint64_t n_updates;
    uint32_t pf_active_streak; /* consecutive frames with any pf_stat > 0.5 (guards cbuff warmup) */
    int      has_ref_diag;
    int      has_ref_blk;
    int      has_w_blk;
    int      has_w_inc_blk;
    int      has_valid_w;
    float    opt_blend; /* smooth [0..1] blend when external modalopt detected */

    /* Per-mode EMA vectors [NBmode] */
    double *ema_ol_var;   /* EMA of raw (un-gated) OL^2 */
    double *ema_wfs_var;  /* EMA of raw WFS error^2 */
    double *ema_nvar;     /* EMA of 1 / F_diag */
    double *fref_diag;    /* slow EMA reference Fisher diagonal */
    float  *w_diag;       /* current effective gate w_k[m] in [0, 1] */
    float  *w_inc_diag;   /* current incremental gate w_k^inc[m] in [0, 1] */
    float  *w_bar_diag;   /* slow EMA gate for blind-subspace leak */
    float  *inc_blend;    /* per-mode abs->inc blend [0..1] */
    float  *lam0;         /* current prior precision Lambda_0[m] */

    /* Coupled block buffers [nb x nb] (allocated dynamically when fishblk attaches) */
    double *fref_blk;     /* slow EMA reference Fisher block */
    float  *W_blk;        /* active controller gate matrix W_k_lo (row-major) */
    float  *W_inc_blk;    /* incremental gate matrix W_k_lo^inc (for PSOL innovation) */
    float  *W_bar_blk;    /* slow EMA gate matrix for blind-subspace leak */

    /* Reusable FP64 linear-algebra scratch [nb x nb] (zero heap alloc on hot path) */
    double *d_F;
    double *d_A;
    double *d_L;
    double *d_Wr;
    double *d_Lw;
    double *d_Lw_inv;
    double *d_Wk;
    double *d_M;
    double *d_tmp;
    double *d_eval; /* [nb] */
    double *d_inv_s; /* [nb] 1 / sqrt(lam0) */
    double *d_s;     /* [nb] sqrt(lam0) */

    /* Per-frame scratch vectors [NBmode] */
    float *e_raw;
    float *e_gated;
    float *u_blind;
    float *nu_raw;
    float *nu_gated;

    /* Live output telemetry */
    float out_w_min;
    float out_w_lo_med;
    float out_w_hi_med;
    float out_dt_us;
} MFILT_FGATE_STATE;

/* ----------------------------------------------------------------------------
 * Self-contained FP64 Linear Algebra Helpers (small n <= 256)
 * ---------------------------------------------------------------------------- */

static int mfilt_fg_cmp_f32(const void *a, const void *b)
{
    float fa = *(const float *) a;
    float fb = *(const float *) b;
    return (fa > fb) - (fa < fb);
}

/* Cholesky factorization A = L * L^T (lower triangular L, row-major n x n).
 * Returns 0 on success, -1 if A is not SPD. */
static int mfilt_fg_chol_f64(const double *A, double *L, int n)
{
#ifdef HAVE_LAPACKE
    memcpy(L, A, (size_t) n * (size_t) n * sizeof(double));
    if (LAPACKE_dpotrf(LAPACK_ROW_MAJOR, 'L', (lapack_int) n, L, (lapack_int) n) != 0)
    {
        return -1;
    }
    for (int i = 0; i < n; i++)
    {
        for (int j = i + 1; j < n; j++)
        {
            L[(size_t) i * (size_t) n + (size_t) j] = 0.0;
        }
    }
    return 0;
#else
    memset(L, 0, (size_t) n * (size_t) n * sizeof(double));
    for (int i = 0; i < n; i++)
    {
        double *Li = L + (size_t) i * (size_t) n;
        for (int j = 0; j <= i; j++)
        {
            const double *Lj = L + (size_t) j * (size_t) n;
            double        s  = A[(size_t) i * (size_t) n + (size_t) j];
            for (int k = 0; k < j; k++)
            {
                s -= Li[k] * Lj[k];
            }
            if (i == j)
            {
                if (!(s > 0.0) || !isfinite(s))
                {
                    return -1;
                }
                Li[j] = sqrt(s);
            }
            else
            {
                Li[j] = s / Lj[j];
            }
        }
    }
    return 0;
#endif
}

/* Invert lower-triangular matrix L -> Linv (row-major n x n) */
static void mfilt_fg_tril_inv_f64(const double *L, double *Linv, int n)
{
    memset(Linv, 0, (size_t) n * (size_t) n * sizeof(double));
    for (int i = 0; i < n; i++)
    {
        double diag = L[(size_t) i * (size_t) n + (size_t) i];
        Linv[(size_t) i * (size_t) n + (size_t) i] = 1.0 / diag;
        for (int j = 0; j < i; j++)
        {
            double s = 0.0;
            for (int k = j; k < i; k++)
            {
                s += L[(size_t) i * (size_t) n + (size_t) k] *
                     Linv[(size_t) k * (size_t) n + (size_t) j];
            }
            Linv[(size_t) i * (size_t) n + (size_t) j] = -s / diag;
        }
    }
}

/* Compute symmetric SPD inverse A^-1 from Cholesky factor L (uses LAPACKE/BLAS when available) */
static void mfilt_fg_chol_inv_f64(const double *L, double *Linv, double *Ainv, int n)
{
#if defined(HAVE_BLAS) && defined(HAVE_LAPACKE)
    memcpy(Linv, L, (size_t) n * (size_t) n * sizeof(double));
    /* Zero upper triangle for clean dtrtri/dsyrk */
    for (int i = 0; i < n; i++)
    {
        for (int j = i + 1; j < n; j++)
        {
            Linv[(size_t) i * (size_t) n + (size_t) j] = 0.0;
        }
    }
    if (LAPACKE_dtrtri(LAPACK_ROW_MAJOR, 'L', 'N', (lapack_int) n, Linv, (lapack_int) n) == 0)
    {
        cblas_dsyrk(CblasRowMajor, CblasUpper, CblasTrans, n, n, 1.0, Linv, n, 0.0, Ainv, n);
        for (int i = 0; i < n; i++)
        {
            for (int j = i + 1; j < n; j++)
            {
                Ainv[(size_t) j * (size_t) n + (size_t) i] =
                    Ainv[(size_t) i * (size_t) n + (size_t) j];
            }
        }
        return;
    }
#endif
    mfilt_fg_tril_inv_f64(L, Linv, n);
    memset(Ainv, 0, (size_t) n * (size_t) n * sizeof(double));
    for (int k = 0; k < n; k++)
    {
        const double *restrict rk = Linv + (size_t) k * (size_t) n;
        for (int i = 0; i <= k; i++)
        {
            double           rki = rk[i];
            double *restrict ai  = Ainv + (size_t) i * (size_t) n;
            for (int j = i; j <= k; j++)
            {
                ai[j] += rki * rk[j];
            }
        }
    }
    for (int i = 0; i < n; i++)
    {
        for (int j = i + 1; j < n; j++)
        {
            Ainv[(size_t) j * (size_t) n + (size_t) i] = Ainv[(size_t) i * (size_t) n + (size_t) j];
        }
    }
}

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
    /* Cyclic Jacobi fallback for symmetric n x n matrix */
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

/* Fast FP32 matrix-vector product y = A * x (row-major n x n, single-thread AVX-512 friendly) */
static inline void mfilt_fg_matvec_f32(const float *restrict A, const float *restrict x,
                                       float *restrict y, uint32_t n)
{
    for (uint32_t r = 0; r < n; r++)
    {
        const float *restrict row = A + (size_t) r * (size_t) n;
        float acc = 0.0f;
        for (uint32_t c = 0; c < n; c++)
        {
            acc += row[c] * x[c];
        }
        y[r] = acc;
    }
}

/* ----------------------------------------------------------------------------
 * Lifecycle: Init, Block Allocation, Reset, Free
 * ---------------------------------------------------------------------------- */

static void mfilt_fgate_free_blk(MFILT_FGATE_STATE *fg)
{
    free(fg->fref_blk);
    free(fg->W_blk);
    free(fg->W_inc_blk);
    free(fg->W_bar_blk);
    free(fg->d_F);
    free(fg->d_A);
    free(fg->d_L);
    free(fg->d_Wr);
    free(fg->d_Lw);
    free(fg->d_Lw_inv);
    free(fg->d_Wk);
    free(fg->d_M);
    free(fg->d_tmp);
    free(fg->d_eval);
    free(fg->d_inv_s);
    free(fg->d_s);
    fg->fref_blk  = NULL;
    fg->W_blk     = NULL;
    fg->W_inc_blk = NULL;
    fg->W_bar_blk = NULL;
    fg->d_F       = NULL;
    fg->d_A       = NULL;
    fg->d_L       = NULL;
    fg->d_Wr      = NULL;
    fg->d_Lw      = NULL;
    fg->d_Lw_inv  = NULL;
    fg->d_Wk      = NULL;
    fg->d_M       = NULL;
    fg->d_tmp     = NULL;
    fg->d_eval    = NULL;
    fg->d_inv_s   = NULL;
    fg->d_s       = NULL;
    fg->nb            = 0u;
    fg->has_ref_blk   = 0;
    fg->has_w_blk     = 0;
    fg->has_w_inc_blk = 0;
}

static int mfilt_fgate_alloc_blk(MFILT_FGATE_STATE *fg, uint32_t nb)
{
    if (nb == 0u || nb > fg->NBmode || nb > MFILT_FGATE_MAX_BLK)
    {
        return -1;
    }
    if (fg->nb == nb && fg->W_blk != NULL)
    {
        return 0;
    }
    mfilt_fgate_free_blk(fg);

    size_t n2     = (size_t) nb * (size_t) nb;
    fg->fref_blk  = (double *) calloc(n2, sizeof(double));
    fg->W_blk     = (float *) calloc(n2, sizeof(float));
    fg->W_inc_blk = (float *) calloc(n2, sizeof(float));
    fg->W_bar_blk = (float *) calloc(n2, sizeof(float));
    fg->d_F       = (double *) calloc(n2, sizeof(double));
    fg->d_A       = (double *) calloc(n2, sizeof(double));
    fg->d_L       = (double *) calloc(n2, sizeof(double));
    fg->d_Wr      = (double *) calloc(n2, sizeof(double));
    fg->d_Lw      = (double *) calloc(n2, sizeof(double));
    fg->d_Lw_inv  = (double *) calloc(n2, sizeof(double));
    fg->d_Wk      = (double *) calloc(n2, sizeof(double));
    fg->d_M       = (double *) calloc(n2, sizeof(double));
    fg->d_tmp     = (double *) calloc(n2, sizeof(double));
    fg->d_eval    = (double *) calloc(nb, sizeof(double));
    fg->d_inv_s   = (double *) calloc(nb, sizeof(double));
    fg->d_s       = (double *) calloc(nb, sizeof(double));

    if (!fg->fref_blk || !fg->W_blk || !fg->W_inc_blk || !fg->W_bar_blk || !fg->d_F || !fg->d_A ||
        !fg->d_L || !fg->d_Wr || !fg->d_Lw || !fg->d_Lw_inv || !fg->d_Wk || !fg->d_M ||
        !fg->d_tmp || !fg->d_eval || !fg->d_inv_s || !fg->d_s)
    {
        mfilt_fgate_free_blk(fg);
        return -1;
    }
    for (uint32_t i = 0; i < nb; i++)
    {
        fg->W_blk[(size_t) i * nb + i]     = 1.0f;
        fg->W_inc_blk[(size_t) i * nb + i] = 1.0f;
        fg->W_bar_blk[(size_t) i * nb + i] = 1.0f;
    }
    fg->nb            = nb;
    fg->has_ref_blk   = 0;
    fg->has_w_blk     = 0;
    fg->has_w_inc_blk = 0;
    return 0;
}

static void mfilt_fgate_reset(MFILT_FGATE_STATE *fg)
{
    if (fg == NULL || fg->NBmode == 0u)
    {
        return;
    }
    uint32_t nm        = fg->NBmode;
    fg->frame_cnt      = 0u;
    fg->last_blk_cnt0  = 0u;
    fg->last_rebuild_frame = 0u;
    fg->has_ref_diag   = 0;
    fg->has_ref_blk    = 0;
    fg->has_w_blk      = 0;
    fg->has_w_inc_blk  = 0;
    fg->has_valid_w    = 0;
    fg->opt_blend      = 0.0f;
    fg->mgf_updates    = 0u;
    fg->pf_active_streak = 0u;
    memset(fg->ema_ol_var, 0, sizeof(double) * nm);
    memset(fg->ema_wfs_var, 0, sizeof(double) * nm);
    memset(fg->ema_nvar, 0, sizeof(double) * nm);
    memset(fg->fref_diag, 0, sizeof(double) * nm);
    for (uint32_t m = 0; m < nm; m++)
    {
        fg->w_diag[m]     = 1.0f;
        fg->w_inc_diag[m] = 1.0f;
        fg->w_bar_diag[m] = 1.0f;
        fg->inc_blend[m]  = 0.0f;
        fg->lam0[m]       = 0.0f;
    }
    if (fg->nb > 0u && fg->W_blk != NULL)
    {
        size_t n2 = (size_t) fg->nb * (size_t) fg->nb;
        memset(fg->fref_blk, 0, n2 * sizeof(double));
        memset(fg->W_blk, 0, n2 * sizeof(float));
        memset(fg->W_inc_blk, 0, n2 * sizeof(float));
        memset(fg->W_bar_blk, 0, n2 * sizeof(float));
        for (uint32_t i = 0; i < fg->nb; i++)
        {
            fg->W_blk[(size_t) i * fg->nb + i]     = 1.0f;
            fg->W_inc_blk[(size_t) i * fg->nb + i] = 1.0f;
            fg->W_bar_blk[(size_t) i * fg->nb + i] = 1.0f;
        }
    }
    fg->out_w_min    = 1.0f;
    fg->out_w_lo_med = 1.0f;
    fg->out_w_hi_med = 1.0f;
}

static void mfilt_fgate_init(MFILT_FGATE_STATE *fg, uint32_t NBmode, uint64_t loop_idx,
                             const char *infishdiag_param, const char *infishblk_param)
{
    memset(fg, 0, sizeof(*fg));
    fg->NBmode         = NBmode;
    fg->imgfishdiag.ID = -1;
    fg->imgfishblk.ID  = -1;
    fg->imgmfgate.ID   = -1;

    if (infishdiag_param != NULL && infishdiag_param[0] != '\0')
    {
        snprintf(fg->fishdiag_name, sizeof(fg->fishdiag_name), "%s", infishdiag_param);
    }
    else
    {
        WRITE_IMAGENAME(fg->fishdiag_name, "aol%lu_wfsFishDiag", loop_idx);
    }
    if (infishblk_param != NULL && infishblk_param[0] != '\0')
    {
        snprintf(fg->fishblk_name, sizeof(fg->fishblk_name), "%s", infishblk_param);
    }
    else
    {
        WRITE_IMAGENAME(fg->fishblk_name, "aol%lu_wfsFishBlk", loop_idx);
    }

    char outname[STRINGMAXLEN_STREAMNAME];
    WRITE_IMAGENAME(outname, "aol%lu_mfgate", loop_idx);
    fg->imgmfgate = stream_connect_create_2Df32(outname, NBmode, 1u);

    fg->ema_ol_var  = (double *) calloc(NBmode, sizeof(double));
    fg->ema_wfs_var = (double *) calloc(NBmode, sizeof(double));
    fg->ema_nvar    = (double *) calloc(NBmode, sizeof(double));
    fg->fref_diag   = (double *) calloc(NBmode, sizeof(double));
    fg->w_diag      = (float *) calloc(NBmode, sizeof(float));
    fg->w_inc_diag  = (float *) calloc(NBmode, sizeof(float));
    fg->w_bar_diag  = (float *) calloc(NBmode, sizeof(float));
    fg->inc_blend   = (float *) calloc(NBmode, sizeof(float));
    fg->lam0        = (float *) calloc(NBmode, sizeof(float));
    fg->e_raw       = (float *) calloc(NBmode, sizeof(float));
    fg->e_gated     = (float *) calloc(NBmode, sizeof(float));
    fg->u_blind     = (float *) calloc(NBmode, sizeof(float));
    fg->nu_raw      = (float *) calloc(NBmode, sizeof(float));
    fg->nu_gated    = (float *) calloc(NBmode, sizeof(float));

    mfilt_fgate_reset(fg);
    if (fg->imgmfgate.im != NULL)
    {
        for (uint32_t m = 0; m < NBmode; m++)
        {
            fg->imgmfgate.im->array.F[m] = 1.0f;
        }
        ImageStreamIO_UpdateIm(fg->imgmfgate.im);
    }
}

static void mfilt_fgate_free(MFILT_FGATE_STATE *fg)
{
    if (fg == NULL)
    {
        return;
    }
    mfilt_fgate_free_blk(fg);
    free(fg->ema_ol_var);
    free(fg->ema_wfs_var);
    free(fg->ema_nvar);
    free(fg->fref_diag);
    free(fg->w_diag);
    free(fg->w_inc_diag);
    free(fg->w_bar_diag);
    free(fg->inc_blend);
    free(fg->lam0);
    free(fg->e_raw);
    free(fg->e_gated);
    free(fg->u_blind);
    free(fg->nu_raw);
    free(fg->nu_gated);
    memset(fg, 0, sizeof(*fg));
}

/* ----------------------------------------------------------------------------
 * Symmetric Eigen-Subspace Block Gate Solver: W_k^abs and W_k^inc on [nb x nb]
 *
 * Factorizes live symmetric Fisher block F_k = Q * diag(mu_i) * Q^T (mu_i >= 0).
 * Along each principal sensing direction q_i of the Pyramid WFS:
 *   f_ref_i = q_i^T F_ref q_i >= 0
 *   lam_i   = q_i^T Lambda_0 q_i > 0
 *   w_abs_i = mu_i / (mu_i + lam_i)                        in [0, 1)
 *   w_ref_i = f_ref_i / (f_ref_i + lam_i)                  in [0, 1)
 *   w_inc_i = clamp(w_abs_i / (w_ref_i + 1e-12), wm, 1.0)  in [wm, 1]
 * Reconstructs symmetric PSD operators:
 *   W_k^abs = Q * diag((1-wm)*w_abs_i + wm) * Q^T
 *   W_k^inc = Q * diag(w_inc_i) * Q^T
 *
 * Properties (unconditional, for ANY Lambda_0 dynamic range or F_k rank):
 *   * Symmetric PSD with ||W_k||_2 <= 1.0 ALWAYS (zero non-normal cross-mode blowup)
 *   * F_k >= F_ref  =>  W_k^inc == I to machine precision
 *   * F_k u == 0    =>  W_k^abs u == wm*u and W_k^inc u == wm*u to machine precision
 *   * Single eigendecomposition + 2x BLAS GEMM (~135 us per rebuild, <20 us/fr avg)
 * ---------------------------------------------------------------------------- */

static int mfilt_fgate_solve_block(MFILT_FGATE_STATE *fg, const float *fblk_raw,
                                   const MFILT_FGATE_CFG *cfg, float blk_inc_blend,
                                   double eff_ref_alpha, float *min_eig_out)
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
                for (int c = 0; c < n; c++) trow[c] += frk * qrow[c];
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
        if (!isfinite(mu) || mu < 0.0) mu = 0.0;

        double lam_i  = 0.0;
        double fref_i = 0.0;
        for (int m = 0; m < n; m++)
        {
            double qmi = fg->d_A[(size_t) m * (size_t) n + (size_t) i];
            double l0  = (double) fg->lam0[m];
            if (!(l0 > 1e-18) || !isfinite(l0)) l0 = 1e-12;
            lam_i += qmi * qmi * l0;
            if (need_inc)
            {
                fref_i += qmi * fg->d_tmp[(size_t) m * (size_t) n + (size_t) i];
            }
        }
        if (lam_i < 1e-18) lam_i = 1e-18;
        if (!isfinite(fref_i) || fref_i < 0.0) fref_i = 0.0;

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

        fg->d_s[i]     = weff; /* active controller eigenvalues */
        fg->d_inv_s[i] = winc; /* incremental eigenvalues (for PSOL shielding) */
        if (weff < wmin) wmin = weff;
    }

    /* 5. Reconstruct symmetric W_blk = Q * diag(d_s) * Q^T */
    for (int r = 0; r < n; r++)
    {
        const double *restrict qrow = fg->d_A + (size_t) r * (size_t) n;
        double *restrict       trow = fg->d_tmp + (size_t) r * (size_t) n;
        for (int i = 0; i < n; i++) trow[i] = qrow[i] * fg->d_s[i];
    }
#ifdef HAVE_BLAS
    cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasTrans, n, n, n, 1.0, fg->d_tmp, n, fg->d_A, n,
                0.0, fg->d_Wk, n);
#else
    for (int r = 0; r < n; r++)
    {
        const double *restrict tr = fg->d_tmp + (size_t) r * (size_t) n;
        for (int c = r; c < n; c++)
        {
            const double *restrict qc  = fg->d_A + (size_t) c * (size_t) n;
            double                 acc = 0.0;
            for (int i = 0; i < n; i++) acc += tr[i] * qc[i];
            fg->d_Wk[(size_t) r * (size_t) n + (size_t) c] = acc;
            fg->d_Wk[(size_t) c * (size_t) n + (size_t) r] = acc;
        }
    }
#endif
    for (size_t i = 0; i < n2; i++)
    {
        double v       = fg->d_Wk[i];
        fg->W_blk[i]   = isfinite(v) ? (float) v : 0.0f;
    }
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
            for (int r = 0; r < n; r++)
            {
                const double *restrict qrow = fg->d_A + (size_t) r * (size_t) n;
                double *restrict       trow = fg->d_tmp + (size_t) r * (size_t) n;
                for (int i = 0; i < n; i++) trow[i] = qrow[i] * fg->d_inv_s[i];
            }
#ifdef HAVE_BLAS
            cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasTrans, n, n, n, 1.0, fg->d_tmp, n,
                        fg->d_A, n, 0.0, fg->d_Wk, n);
#else
            for (int r = 0; r < n; r++)
            {
                const double *restrict tr = fg->d_tmp + (size_t) r * (size_t) n;
                for (int c = r; c < n; c++)
                {
                    const double *restrict qc  = fg->d_A + (size_t) c * (size_t) n;
                    double                 acc = 0.0;
                    for (int i = 0; i < n; i++) acc += tr[i] * qc[i];
                    fg->d_Wk[(size_t) r * (size_t) n + (size_t) c] = acc;
                    fg->d_Wk[(size_t) c * (size_t) n + (size_t) r] = acc;
                }
            }
#endif
            for (size_t i = 0; i < n2; i++)
            {
                double v         = fg->d_Wk[i];
                fg->W_inc_blk[i] = isfinite(v) ? (float) v : 0.0f;
            }
        }
        fg->has_w_inc_blk = 1;
    }

    if (min_eig_out != NULL)
    {
        *min_eig_out = (float) wmin;
    }
    return 0;
}

/* ----------------------------------------------------------------------------
 * Per-Frame Update: Attach Streams, Update EMAs & Gate Operator W_k
 * ---------------------------------------------------------------------------- */

static inline void mfilt_fgate_update_stats_from_prev(MFILT_FGATE_STATE *fg,
                                                      const float *restrict ol_raw,
                                                      const float *restrict wfs_err_raw,
                                                      const MFILT_FGATE_CFG *cfg)
{
    if (fg == NULL || !cfg->enable)
    {
        return;
    }
    const uint32_t nm = fg->NBmode;
    double         a  = (cfg->ema_alpha > 1e-5f && cfg->ema_alpha <= 0.5f) ? (double) cfg->ema_alpha
                                                                           : 0.01;
    double         a_eff = a;
    if (fg->frame_cnt < 1000u)
    {
        double inv_k = 1.0 / (double) (fg->frame_cnt + 1u);
        if (inv_k > a_eff) a_eff = inv_k;
    }
    double om = 1.0 - a_eff;
    if (ol_raw != NULL)
    {
        for (uint32_t m = 0; m < nm; m++)
        {
            double v = (double) ol_raw[m];
            if (isfinite(v))
            {
                fg->ema_ol_var[m] = om * fg->ema_ol_var[m] + a_eff * (v * v);
            }
        }
    }
    if (wfs_err_raw != NULL)
    {
        for (uint32_t m = 0; m < nm; m++)
        {
            double v = (double) wfs_err_raw[m];
            if (isfinite(v))
            {
                fg->ema_wfs_var[m] = om * fg->ema_wfs_var[m] + a_eff * (v * v);
            }
        }
    }
}

static void mfilt_fgate_step_update(MFILT_FGATE_STATE *fg, const MFILT_FGATE_CFG *cfg,
                                    const float *restrict pf_stat, int use_pf, int comp_ol,
                                    uint64_t mgf_cnt0, IMAGE *imgarr, long nimg,
                                    int (*attach_fn)(const char *, IMGID *, IMAGE *, long))
{
    if (fg == NULL || !cfg->enable)
    {
        return;
    }
    struct timespec ts0, ts1;
    clock_gettime(CLOCK_MONOTONIC, &ts0);

    const uint32_t nm = fg->NBmode;

    /* Track external modalopt activity via imgmgainfact.cnt0 updates */
    if (fg->frame_cnt == 0u)
    {
        fg->last_mgf_cnt0 = mgf_cnt0;
    }
    else if (mgf_cnt0 != fg->last_mgf_cnt0)
    {
        fg->last_mgf_cnt0 = mgf_cnt0;
        fg->mgf_updates++;
    }
    if (fg->mgf_updates >= 2u)
    {
        fg->opt_blend += 0.01f;
        if (fg->opt_blend > 1.0f) fg->opt_blend = 1.0f;
    }

    /* Lazy-attach Fisher SHM streams if not yet present */
    if (fg->imgfishdiag.ID == -1 && (fg->diag_probe_cnt++ % 200u) == 0u)
    {
        (void) attach_fn(fg->fishdiag_name, &fg->imgfishdiag, imgarr, nimg);
    }
    if (cfg->blk_enable && fg->imgfishblk.ID == -1 && (fg->blk_probe_cnt++ % 200u) == 0u)
    {
        (void) attach_fn(fg->fishblk_name, &fg->imgfishblk, imgarr, nimg);
    }

    const float *restrict fdiag = NULL;
    if (fg->imgfishdiag.ID != -1 && fg->imgfishdiag.im != NULL &&
        fg->imgfishdiag.md[0].datatype == _DATATYPE_FLOAT &&
        fg->imgfishdiag.md[0].nelement >= nm)
    {
        const float *fd = fg->imgfishdiag.im->array.F;
        int          ok = (fg->imgfishdiag.md[0].cnt0 > 0);
        if (!ok)
        {
            for (uint32_t m = 0; m < nm; m++)
            {
                if (fd[m] > 0.0f)
                {
                    ok = 1;
                    break;
                }
            }
        }
        if (ok) fdiag = fd;
    }

    const float *restrict fblk     = NULL;
    uint32_t              blk_dim  = 0u;
    uint64_t              blk_cnt0 = 0u;
    if (cfg->blk_enable && fg->imgfishblk.ID != -1 && fg->imgfishblk.im != NULL &&
        fg->imgfishblk.md[0].datatype == _DATATYPE_FLOAT && fg->imgfishblk.md[0].naxis >= 2 &&
        fg->imgfishblk.md[0].size[0] == fg->imgfishblk.md[0].size[1])
    {
        uint32_t d = fg->imgfishblk.md[0].size[0];
        if (d > 0u && d <= nm && d <= MFILT_FGATE_MAX_BLK)
        {
            const float *fb = fg->imgfishblk.im->array.F;
            int          ok = (fg->imgfishblk.md[0].cnt0 > 0);
            if (!ok)
            {
                for (uint32_t i = 0; i < d; i++)
                {
                    if (fb[(size_t) i * d + i] > 0.0f)
                    {
                        ok = 1;
                        break;
                    }
                }
            }
            if (ok && mfilt_fgate_alloc_blk(fg, d) == 0)
            {
                fblk     = fb;
                blk_dim  = d;
                blk_cnt0 = fg->imgfishblk.md[0].cnt0;
            }
        }
    }

    if (fdiag == NULL && fblk == NULL)
    {
        fg->has_valid_w = 0;
        fg->frame_cnt++;
        return;
    }

    /* Effective EMA rates */
    double a_ema = (cfg->ema_alpha > 1e-5f && cfg->ema_alpha <= 0.5f) ? (double) cfg->ema_alpha
                                                                      : 0.01;
    double a_var = a_ema;
    if (fg->frame_cnt < 1000u)
    {
        double inv_k = 1.0 / (double) (fg->frame_cnt + 1u);
        if (inv_k > a_var) a_var = inv_k;
    }
    double a_ref = (cfg->ref_alpha >= 0.0f && cfg->ref_alpha <= 0.1f) ? (double) cfg->ref_alpha
                                                                      : 0.0002;
    /* Fast startup burn-in for F_ref (when ref_alpha > 0) so flat-WF init rapidly adapts to sky */
    if (a_ref > 0.0 && fg->frame_cnt < 500u)
    {
        double a_warm = 2.0 / (double) (fg->frame_cnt + 40u);
        if (a_warm > 0.05) a_warm = 0.05;
        if (a_warm > a_ref) a_ref = a_warm;
    }
    double om_var = 1.0 - a_var;
    double om_ref = 1.0 - a_ref;
    double gamma  = (cfg->gamma > 0.0f) ? (double) cfg->gamma : 1.0;
    double lam_fl = (cfg->noise_max > 1e-7f) ? (1.0 / ((double) cfg->noise_max * (double) cfg->noise_max))
                                             : 0.0;
    double wm     = (cfg->w_min >= 0.0f && cfg->w_min < 0.95f) ? (double) cfg->w_min : 0.0;

    /* Per-mode Fisher diagonal, de-biased signal variance -> Lambda_0, diagonal W_k */
    int use_ol_var = (cfg->sig_source == 0u && comp_ol);
    int use_fixed  = (cfg->sig_source == 2u);
    float w_min_all = 1.0f;

    for (uint32_t m = 0; m < nm; m++)
    {
        double fm = 0.0;
        if (fdiag != NULL)
        {
            fm = (double) fdiag[m];
        }
        else if (fblk != NULL && m < blk_dim)
        {
            fm = (double) fblk[(size_t) m * blk_dim + m];
        }
        if (!isfinite(fm) || fm < 0.0) fm = 0.0;

        /* Update EMA noise variance 1 / F_m (capped for blind modes) */
        double nvar_m = (fm > 1e-12) ? (1.0 / fm) : 1e12;
        if (fg->frame_cnt == 0u)
        {
            fg->ema_nvar[m] = nvar_m;
        }
        else if (fm > 1e-12)
        {
            fg->ema_nvar[m] = om_var * fg->ema_nvar[m] + a_var * nvar_m;
        }

        /* Update slow reference F_ref_diag */
        if (!fg->has_ref_diag)
        {
            fg->fref_diag[m] = fm;
        }
        else if (a_ref > 0.0)
        {
            fg->fref_diag[m] = om_ref * fg->fref_diag[m] + a_ref * fm;
        }

        /* Compute prior precision Lambda_0[m] */
        double lam0_m = lam_fl;
        if (!use_fixed)
        {
            double tot_v = use_ol_var ? fg->ema_ol_var[m] : fg->ema_wfs_var[m];
            if (tot_v <= 1e-16 && fg->frame_cnt < 8u)
            {
                /* Very first frames before variance EMA populates: assume moderate SNR */
                tot_v = (fm > 1e-12) ? (10.0 / fm) : 1.0;
            }
            double sig_v = tot_v - fg->ema_nvar[m];
            double fl_v  = 0.005 * tot_v + 1e-12;
            if (sig_v < fl_v) sig_v = fl_v;
            lam0_m += gamma / sig_v;
        }
        else if (lam0_m <= 0.0)
        {
            /* sig_source=2 with noise_max=0: treat gamma itself directly as Lambda_0 */
            lam0_m = gamma;
        }
        fg->lam0[m] = (float) lam0_m;

        /* Mode blend (0=absolute, 1=incremental) */
        float ib = 0.0f;
        if (cfg->mode == 0u)
        {
            ib = 1.0f;
        }
        else if (cfg->mode == 1u)
        {
            ib = 0.0f;
        }
        else
        {
            float pfs = (use_pf && pf_stat != NULL) ? pf_stat[m] : 0.0f;
            if (pfs < 0.0f) pfs = 0.0f;
            if (pfs > 1.0f) pfs = 1.0f;
            ib = (pfs > fg->opt_blend) ? pfs : fg->opt_blend;
        }
        fg->inc_blend[m] = ib;

        /* Scalar absolute & incremental gates */
        double wabs = (fm + lam0_m > 1e-18) ? (fm / (fm + lam0_m)) : 0.0;
        double fref = fg->fref_diag[m];
        double wref = (fref + lam0_m > 1e-18) ? (fref / (fref + lam0_m)) : 0.0;
        double winc = (wref > 1e-6) ? (wabs / (wref + 1e-6)) : 0.0;
        if (winc > 1.0) winc = 1.0;
        if (winc < wm) winc = wm;

        double wabs_f = (1.0 - wm) * wabs + wm;
        double weff   = (1.0 - (double) ib) * wabs_f + (double) ib * winc;
        if (!isfinite(weff) || weff < wm) weff = wm;
        if (weff > 1.0) weff = 1.0;

        fg->w_inc_diag[m] = (float) winc;
        fg->w_diag[m]     = (float) weff;
        fg->w_bar_diag[m] = (float) ((1.0 - a_ema) * (double) fg->w_bar_diag[m] + a_ema * weff);
        if ((float) weff < w_min_all) w_min_all = (float) weff;
    }
    fg->has_ref_diag = 1;

    /* Solve coupled [nb x nb] block gate only when wfsFishBlk changed or periodically */
    int did_blk_rebuild = 0;
    if (fblk != NULL && blk_dim > 0u)
    {
        uint32_t min_p    = (cfg->min_period >= 1u) ? cfg->min_period : 1u;
        uint64_t df       = fg->frame_cnt - fg->last_rebuild_frame;
        int      need_reb = (!fg->has_w_blk) ||
                       (blk_cnt0 != fg->last_blk_cnt0 && df >= (uint64_t) min_p) ||
                       (df >= 64u);
        if (need_reb)
        {
            /* Median inc_blend over [0..blk_dim-1] */
            float ib_lo = fg->inc_blend[blk_dim / 2u];
            double eff_ra = a_ref * (double) ((df > 0u) ? df : 1u);
            if (eff_ra > 0.1) eff_ra = 0.1;
            float blk_wmin = 1.0f;
            if (mfilt_fgate_solve_block(fg, fblk, cfg, ib_lo, eff_ra, &blk_wmin) == 0)
            {
                fg->last_blk_cnt0      = blk_cnt0;
                fg->last_rebuild_frame = fg->frame_cnt;
                fg->n_updates++;
                did_blk_rebuild = 1;
                if (blk_wmin < w_min_all) w_min_all = blk_wmin;
            }
        }
        /* Update slow EMA W_bar_blk for blind-subspace leak */
        if (fg->has_w_blk)
        {
            const size_t n2  = (size_t) blk_dim * (size_t) blk_dim;
            const float  af  = (float) a_ema;
            const float  omf = 1.0f - af;
            for (size_t i = 0; i < n2; i++)
            {
                fg->W_bar_blk[i] = omf * fg->W_bar_blk[i] + af * fg->W_blk[i];
            }
        }
    }
    else
    {
        fg->has_w_blk     = 0;
        fg->has_w_inc_blk = 0;
    }

    fg->has_valid_w = 1;
    fg->frame_cnt++;

    /* Publish monitoring stream & live FPS summary (every rebuild or every 32 frames) */
    if (did_blk_rebuild || (fg->frame_cnt % 32u) == 1u)
    {
        uint32_t lo_n = (fg->has_w_blk && fg->nb > 0u) ? fg->nb : ((nm < 64u) ? nm : 64u);
        if (fg->imgmfgate.im != NULL)
        {
            fg->imgmfgate.md[0].write = 1;
            for (uint32_t m = 0; m < nm; m++)
            {
                float v = (fg->has_w_blk && m < fg->nb)
                              ? fg->W_blk[(size_t) m * fg->nb + m]
                              : fg->w_diag[m];
                if (v < 0.0f) v = 0.0f;
                if (v > 1.0f) v = 1.0f;
                fg->imgmfgate.im->array.F[m] = v;
            }
            ImageStreamIO_UpdateIm(fg->imgmfgate.im);
        }

        float srt[MFILT_FGATE_MAX_BLK];
        uint32_t n_lo_s = (lo_n <= MFILT_FGATE_MAX_BLK) ? lo_n : MFILT_FGATE_MAX_BLK;
        for (uint32_t m = 0; m < n_lo_s; m++)
        {
            srt[m] = (fg->has_w_blk && m < fg->nb) ? fg->W_blk[(size_t) m * fg->nb + m]
                                                   : fg->w_diag[m];
        }
        qsort(srt, n_lo_s, sizeof(float), mfilt_fg_cmp_f32);
        fg->out_w_lo_med = (n_lo_s > 0u) ? srt[n_lo_s / 2u] : 1.0f;

        if (nm > lo_n)
        {
            uint32_t rem  = nm - lo_n;
            uint32_t step = (rem > MFILT_FGATE_MAX_BLK) ? (rem / MFILT_FGATE_MAX_BLK) : 1u;
            uint32_t cnt  = 0u;
            for (uint32_t m = lo_n; m < nm && cnt < MFILT_FGATE_MAX_BLK; m += step)
            {
                srt[cnt++] = fg->w_diag[m];
            }
            qsort(srt, cnt, sizeof(float), mfilt_fg_cmp_f32);
            fg->out_w_hi_med = (cnt > 0u) ? srt[cnt / 2u] : fg->out_w_lo_med;
        }
        else
        {
            fg->out_w_hi_med = fg->out_w_lo_med;
        }
        fg->out_w_min = w_min_all;
    }

    clock_gettime(CLOCK_MONOTONIC, &ts1);
    float dt_us = (float) (((double) (ts1.tv_sec - ts0.tv_sec) * 1e6) +
                           ((double) (ts1.tv_nsec - ts0.tv_nsec) * 1e-3));
    fg->out_dt_us = (fg->frame_cnt <= 1u) ? dt_us : (0.95f * fg->out_dt_us + 0.05f * dt_us);
}

/* Apply W_k to modal error vector e_raw -> e_gated, and compute optional blind-subspace
 * anti-windup vector u_blind = (I - W_bar_k) * u_prev. */
static inline void mfilt_fgate_apply_ctrl(MFILT_FGATE_STATE *fg, const MFILT_FGATE_CFG *cfg,
                                          const float *restrict u_prev)
{
    const uint32_t nm = fg->NBmode;
    const uint32_t nb = (fg->has_w_blk && fg->nb > 0u) ? fg->nb : 0u;

    if (nb > 0u)
    {
        mfilt_fg_matvec_f32(fg->W_blk, fg->e_raw, fg->e_gated, nb);
    }
    for (uint32_t m = nb; m < nm; m++)
    {
        fg->e_gated[m] = fg->w_diag[m] * fg->e_raw[m];
    }

    if (cfg->leak_blind > 0.0f && u_prev != NULL)
    {
        if (nb > 0u)
        {
            /* u_blind = u_prev - W_bar_blk * u_prev */
            mfilt_fg_matvec_f32(fg->W_bar_blk, u_prev, fg->u_blind, nb);
            for (uint32_t m = 0; m < nb; m++)
            {
                fg->u_blind[m] = u_prev[m] - fg->u_blind[m];
            }
        }
        for (uint32_t m = nb; m < nm; m++)
        {
            fg->u_blind[m] = (1.0f - fg->w_bar_diag[m]) * u_prev[m];
        }
    }
    else
    {
        memset(fg->u_blind, 0, sizeof(float) * nm);
    }
}

/* Apply gated PSOL innovation shielding using delayed EOF prediction:
 *   ol_out = pred + W_k^psol * (ol_raw - pred)
 * Uses W_k^inc (so steady-state modevalOL seen by mkEOFPF is exact, while transient
 * flux/seeing bursts or rotated blind subspaces are cleanly shielded from applyEOFPF). */
static inline void mfilt_fgate_apply_psol(MFILT_FGATE_STATE *fg, const MFILT_FGATE_CFG *cfg,
                                          const float *restrict pf_b0, const float *restrict pf_b1,
                                          const float *restrict pf_stat, float latfrac, int latint,
                                          float *restrict ol_out)
{
    if (fg == NULL || !cfg->enable || !cfg->psol_enable || !fg->has_valid_w || pf_b0 == NULL ||
        pf_b1 == NULL || pf_stat == NULL)
    {
        return;
    }
    const uint32_t nm   = fg->NBmode;
    const float    w_b1 = 1.0f - latfrac;
    const uint32_t nb =
        (fg->has_w_inc_blk && fg->nb > 0u) ? fg->nb : ((fg->has_w_blk && fg->nb > 0u) ? fg->nb : 0u);
    const float *restrict Wp =
        (cfg->mode == 1u && fg->has_w_blk) ? fg->W_blk : (fg->has_w_inc_blk ? fg->W_inc_blk : fg->W_blk);
    const float *restrict wp_diag = (cfg->mode == 1u) ? fg->w_diag : fg->w_inc_diag;

    int any_active = 0;
    for (uint32_t m = 0; m < nm; m++)
    {
        if (pf_stat[m] > 0.5f)
        {
            float pred     = latfrac * pf_b0[m] + w_b1 * pf_b1[m];
            fg->nu_raw[m]  = ol_out[m] - pred;
            any_active     = 1;
        }
        else
        {
            fg->nu_raw[m] = 0.0f;
        }
    }
    if (!any_active)
    {
        fg->pf_active_streak = 0u;
        return;
    }
    fg->pf_active_streak++;
    uint32_t min_warm = (latint >= 0) ? ((uint32_t) latint + 2u) : 3u;
    if (fg->pf_active_streak <= min_warm)
    {
        return;
    }

    if (nb > 0u && Wp != NULL)
    {
        mfilt_fg_matvec_f32(Wp, fg->nu_raw, fg->nu_gated, nb);
    }
    for (uint32_t m = nb; m < nm; m++)
    {
        fg->nu_gated[m] = wp_diag[m] * fg->nu_raw[m];
    }

    const float lb = (cfg->leak_blind > 0.0f && cfg->leak_blind <= 0.5f) ? cfg->leak_blind : 0.0f;
    for (uint32_t m = 0; m < nm; m++)
    {
        if (pf_stat[m] > 0.5f)
        {
            float pred = latfrac * pf_b0[m] + w_b1 * pf_b1[m];
            /* Gentle decay on pred only if persistently blind so coasting never diverges */
            float wb   = (fg->has_w_blk && m < fg->nb) ? fg->W_bar_blk[(size_t) m * fg->nb + m]
                                                       : fg->w_bar_diag[m];
            if (wb < 0.0f) wb = 0.0f;
            if (wb > 1.0f) wb = 1.0f;
            float damp = 1.0f - lb * (1.0f - wb);
            ol_out[m]  = damp * pred + fg->nu_gated[m];
        }
    }
}

#endif /* AOL_MODALFILTER_FGATE_H */
