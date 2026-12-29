// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    dmpsf_mft.h
 * @brief   Oversampled pupil grid sizing, separable affine Matrix-DFT forward & reverse-mode adjoint
 *
 * Evaluates Fraunhofer diffraction on an arbitrary invertible 2x2 DM-to-camera mapping M:
 *   E_cam(q, p; lam_c) = (U_c * E_pup(lam_c) * V_c)[q, p]
 *   I_cam(q, p)        = flux * sum_c lam_w[c] * |E_cam(q, p; lam_c)|^2
 *
 * Uses cblas_zgemm when BLAS is available (MILK_CMAKE_REQUEST_BLAS) with a clean plain-C fallback.
 * Computes exact analytical gradients with respect to every model parameter in one adjoint MFT.
 */

#ifndef DMPSF_MFT_H
#define DMPSF_MFT_H

#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "dmpsf_types.h"
#include "dmpsf_physics.h"

#ifndef M_PI
#    define M_PI 3.14159265358979323846
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* ================================================================
 * 1.  Aligned allocation helpers & oversampled WF grid auto-sizing
 * ============================================================= */

static inline void *dmpsf_aligned_calloc(size_t nmemb, size_t size)
{
    size_t bytes = nmemb * size;
    if (bytes == 0)
    {
        bytes = 64;
    }
    const size_t aligned = (bytes + 63u) & ~(size_t) 63u;
    void        *ptr     = NULL;
    if (posix_memalign(&ptr, 64u, aligned) != 0)
    {
        return NULL;
    }
    memset(ptr, 0, aligned);
    return ptr;
}

/**
 * @brief Choose oversampled WF pixels per actuator pitch (K_os) and pupil grid size (np).
 *
 * Enforces Nyquist FOV guard: K_os >= max(4, ceil(2.5 * f_roi_max)) so the MFT spans
 * +-K_os/2 cycles/actuator without focal-plane wrap-around.
 */
static inline void dmpsf_choose_grid_size(
    uint32_t     dmx,
    uint32_t     dmy,
    uint32_t     camx,
    uint32_t     camy,
    const double M[4],
    uint32_t     user_os_per_act,
    uint32_t     user_n_wf,
    uint32_t    *out_os_per_act,
    uint32_t    *out_np,
    double      *out_eta0)
{
    const double det   = fabs(M[0] * M[3] - M[1] * M[2]);
    const double s_M   = (det > 1.0e-12) ? sqrt(det) : 32.0;
    const double f_max = 0.5 * (double) ((camx > camy) ? camx : camy) / s_M;

    uint32_t k_os = user_os_per_act;
    if (k_os == 0)
    {
        uint32_t k_nyq = (uint32_t) ceil(2.5 * f_max);
        if (k_nyq < 4u)
        {
            k_nyq = 4u;
        }
        const uint32_t dmax = (dmx > dmy) ? dmx : dmy;
        uint32_t       k_def = (dmax <= 16u) ? 8u : ((dmax <= 24u) ? 6u : 4u);
        k_os                 = (k_def > k_nyq) ? k_def : k_nyq;
        if (k_os > 12u)
        {
            k_os = 12u;
        }
    }
    if (k_os < 4u)
    {
        k_os = 4u;
    }

    uint32_t np = user_n_wf;
    if (np == 0)
    {
        const uint32_t dmax = (dmx > dmy) ? dmx : dmy;
        /* Cover DM footprint plus ~4 actuator pitches total margin (2 pitches each side) */
        np = (dmax + 4u) * k_os;
        /* Round up to multiple of 8 for clean SIMD/BLAS alignment */
        np = (np + 7u) & ~7u;
        if (np < 32u)
        {
            np = 32u;
        }
    }

    *out_os_per_act = k_os;
    *out_np         = np;
    *out_eta0       = 1.0 / ((double) k_os * s_M);
}

/**
 * @brief Populate polychromatic spectral quadrature nodes and weights around lambda_um.
 */
static inline void dmpsf_setup_spectrum(dmpsf_model_t *m, double lambda_um, double bw_frac, uint32_t nlambda)
{
    m->lambda_um = (lambda_um > 1.0e-4) ? lambda_um : 1.0;
    m->bw_frac   = (bw_frac > 0.0) ? bw_frac : 0.0;
    if (m->bw_frac <= 1.0e-6 || nlambda <= 1u)
    {
        m->nlambda  = 1u;
        m->lam_c[0] = m->lambda_um;
        m->lam_w[0] = 1.0;
        return;
    }
    if (nlambda > DMPSF_MAX_LAMBDA)
    {
        nlambda = DMPSF_MAX_LAMBDA;
    }
    m->nlambda = nlambda;
    const double dlam = m->lambda_um * m->bw_frac;
    const double lmin = m->lambda_um - 0.5 * dlam;
    const double invn = 1.0 / (double) nlambda;
    for (uint32_t c = 0; c < nlambda; c++)
    {
        m->lam_c[c] = lmin + ((double) c + 0.5) * dlam * invn;
        m->lam_w[c] = invn;
    }
}

/* ================================================================
 * 2.  Model, Gradient & MFT Workspace Allocation
 * ============================================================= */

static inline int dmpsf_model_alloc(
    dmpsf_model_t *m,
    uint32_t       dmx,
    uint32_t       dmy,
    uint32_t       np,
    uint32_t       os_per_act,
    uint32_t       camx,
    uint32_t       camy,
    double         lambda_um,
    double         bw_frac,
    uint32_t       nlambda)
{
    memset(m, 0, sizeof(*m));
    m->dmx         = dmx;
    m->dmy         = dmy;
    m->nact        = dmx * dmy;
    m->np          = np;
    m->os_per_act  = os_per_act;
    m->camx        = camx;
    m->camy        = camy;
    m->refl_factor = 2.0;
    m->dm_sign     = -1.0;
    m->s0_x        = 0.5 * (double) (camx - 1u);
    m->s0_y        = 0.5 * (double) (camy - 1u);
    m->M[0]        = 32.0;
    m->M[1]        = 0.0;
    m->M[2]        = 0.0;
    m->M[3]        = 32.0;
    m->eta0        = 1.0 / ((double) os_per_act * 32.0);
    dmpsf_setup_spectrum(m, lambda_um, bw_frac, nlambda);
    dmpsf_if_init_default(&m->ifp, DMPSF_IF_ANISO_GAUSS, 0.15);

    const size_t npix = (size_t) np * (size_t) np;
    m->pup_amp      = (double *) dmpsf_aligned_calloc(npix, sizeof(double));
    m->opd0         = (double *) dmpsf_aligned_calloc(npix, sizeof(double));
    m->act_gain     = (double *) dmpsf_aligned_calloc(m->nact, sizeof(double));
    m->act_gain_err = (double *) dmpsf_aligned_calloc(m->nact, sizeof(double));
    m->act_mask     = (uint8_t *) calloc(m->nact, sizeof(uint8_t));
    if (!m->pup_amp || !m->opd0 || !m->act_gain || !m->act_gain_err || !m->act_mask)
    {
        free(m->pup_amp);
        free(m->opd0);
        free(m->act_gain);
        free(m->act_gain_err);
        free(m->act_mask);
        memset(m, 0, sizeof(*m));
        return -1;
    }
    for (uint32_t i = 0; i < m->nact; i++)
    {
        m->act_gain[i] = 1.0;
        m->act_mask[i] = DMPSF_ACT_ILLUM | DMPSF_ACT_VALID;
    }
    return 0;
}

static inline void dmpsf_model_free(dmpsf_model_t *m)
{
    if (!m)
    {
        return;
    }
    free(m->pup_amp);
    free(m->opd0);
    free(m->act_gain);
    free(m->act_gain_err);
    free(m->act_mask);
    memset(m, 0, sizeof(*m));
}

static inline int dmpsf_grad_alloc(dmpsf_grad_t *g, uint32_t np, uint32_t nact)
{
    memset(g, 0, sizeof(*g));
    const size_t npix = (size_t) np * (size_t) np;
    g->d_pup_amp      = (double *) dmpsf_aligned_calloc(npix, sizeof(double));
    g->d_opd0         = (double *) dmpsf_aligned_calloc(npix, sizeof(double));
    g->d_act_gain     = (double *) dmpsf_aligned_calloc(nact, sizeof(double));
    if (!g->d_pup_amp || !g->d_opd0 || !g->d_act_gain)
    {
        free(g->d_pup_amp);
        free(g->d_opd0);
        free(g->d_act_gain);
        memset(g, 0, sizeof(*g));
        return -1;
    }
    return 0;
}

static inline void dmpsf_grad_zero(dmpsf_grad_t *g, uint32_t np, uint32_t nact)
{
    double *p_amp = g->d_pup_amp;
    double *p_opd = g->d_opd0;
    double *p_act = g->d_act_gain;
    memset(g, 0, sizeof(*g));
    g->d_pup_amp  = p_amp;
    g->d_opd0     = p_opd;
    g->d_act_gain = p_act;
    memset(p_amp, 0, (size_t) np * (size_t) np * sizeof(double));
    memset(p_opd, 0, (size_t) np * (size_t) np * sizeof(double));
    memset(p_act, 0, (size_t) nact * sizeof(double));
}

static inline void dmpsf_grad_free(dmpsf_grad_t *g)
{
    if (!g)
    {
        return;
    }
    free(g->d_pup_amp);
    free(g->d_opd0);
    free(g->d_act_gain);
    memset(g, 0, sizeof(*g));
}

static inline int dmpsf_mft_ws_alloc(
    dmpsf_mft_ws_t *ws,
    uint32_t        np,
    uint32_t        camx,
    uint32_t        camy,
    uint32_t        nlambda,
    uint32_t        nact)
{
    memset(ws, 0, sizeof(*ws));
    ws->np      = np;
    ws->camx    = camx;
    ws->camy    = camy;
    ws->nlambda = (nlambda > 0u) ? nlambda : 1u;

    const size_t npix_p = (size_t) np * (size_t) np;
    const size_t npix_c = (size_t) camx * (size_t) camy;

    ws->U_c         = (double *) dmpsf_aligned_calloc((size_t) ws->nlambda * camy * np * 2u, sizeof(double));
    ws->V_c         = (double *) dmpsf_aligned_calloc((size_t) ws->nlambda * np * camx * 2u, sizeof(double));
    ws->dm_opd      = (double *) dmpsf_aligned_calloc(npix_p, sizeof(double));
    ws->tot_opd     = (double *) dmpsf_aligned_calloc(npix_p, sizeof(double));
    ws->epup_c      = (double *) dmpsf_aligned_calloc((size_t) ws->nlambda * npix_p * 2u, sizeof(double));
    ws->ecam_c      = (double *) dmpsf_aligned_calloc((size_t) ws->nlambda * npix_c * 2u, sizeof(double));
    ws->tmp_fwd     = (double *) dmpsf_aligned_calloc((size_t) camy * np * 2u, sizeof(double));
    ws->gcam        = (double *) dmpsf_aligned_calloc(npix_c * 2u, sizeof(double));
    ws->tmp_adj     = (double *) dmpsf_aligned_calloc((size_t) np * camx * 2u, sizeof(double));
    ws->gpup        = (double *) dmpsf_aligned_calloc(npix_p * 2u, sizeof(double));
    ws->g_opd       = (double *) dmpsf_aligned_calloc(npix_p, sizeof(double));
    ws->u_eff       = (double *) dmpsf_aligned_calloc(nact, sizeof(double));
    ws->du_eff_dknl = (double *) dmpsf_aligned_calloc(nact, sizeof(double));
    ws->gu_eff      = (double *) dmpsf_aligned_calloc(nact, sizeof(double));

    if (!ws->U_c || !ws->V_c || !ws->dm_opd || !ws->tot_opd || !ws->epup_c || !ws->ecam_c ||
        !ws->tmp_fwd || !ws->gcam || !ws->tmp_adj || !ws->gpup || !ws->g_opd || !ws->u_eff ||
        !ws->du_eff_dknl || !ws->gu_eff)
    {
        free(ws->U_c);
        free(ws->V_c);
        free(ws->dm_opd);
        free(ws->tot_opd);
        free(ws->epup_c);
        free(ws->ecam_c);
        free(ws->tmp_fwd);
        free(ws->gcam);
        free(ws->tmp_adj);
        free(ws->gpup);
        free(ws->g_opd);
        free(ws->u_eff);
        free(ws->du_eff_dknl);
        free(ws->gu_eff);
        memset(ws, 0, sizeof(*ws));
        return -1;
    }
    return 0;
}

static inline void dmpsf_mft_ws_free(dmpsf_mft_ws_t *ws)
{
    if (!ws)
    {
        return;
    }
    free(ws->U_c);
    free(ws->V_c);
    free(ws->dm_opd);
    free(ws->tot_opd);
    free(ws->epup_c);
    free(ws->ecam_c);
    free(ws->tmp_fwd);
    free(ws->gcam);
    free(ws->tmp_adj);
    free(ws->gpup);
    free(ws->g_opd);
    free(ws->u_eff);
    free(ws->du_eff_dknl);
    free(ws->gu_eff);
    memset(ws, 0, sizeof(*ws));
}

/* ================================================================
 * 3.  Complex matrix multiply (CBLAS zgemm with plain-C fallback)
 * ============================================================= */

static inline void dmpsf_zgemm_nn(
    int           M,
    int           N,
    int           K,
    const double *A,
    int           lda,
    const double *B,
    int           ldb,
    double       *C,
    int           ldc)
{
#if defined(HAVE_OPENBLAS) || defined(HAVE_MKL)
    const double alpha[2] = { 1.0, 0.0 };
    const double beta[2]  = { 0.0, 0.0 };
    cblas_zgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, M, N, K, alpha, A, lda, B, ldb, beta, C, ldc);
#else
    for (int i = 0; i < M; i++)
    {
        for (int j = 0; j < N; j++)
        {
            double sr = 0.0, si = 0.0;
            for (int k = 0; k < K; k++)
            {
                const double ar = A[2 * (i * lda + k)];
                const double ai = A[2 * (i * lda + k) + 1];
                const double br = B[2 * (k * ldb + j)];
                const double bi = B[2 * (k * ldb + j) + 1];
                sr += ar * br - ai * bi;
                si += ar * bi + ai * br;
            }
            C[2 * (i * ldc + j)]     = sr;
            C[2 * (i * ldc + j) + 1] = si;
        }
    }
#endif
}

static inline void dmpsf_zgemm_cn(
    int           M,
    int           N,
    int           K,
    const double *A,
    int           lda,
    const double *B,
    int           ldb,
    double       *C,
    int           ldc)
{
#if defined(HAVE_OPENBLAS) || defined(HAVE_MKL)
    const double alpha[2] = { 1.0, 0.0 };
    const double beta[2]  = { 0.0, 0.0 };
    cblas_zgemm(CblasRowMajor, CblasConjTrans, CblasNoTrans, M, N, K, alpha, A, lda, B, ldb, beta, C, ldc);
#else
    for (int i = 0; i < M; i++)
    {
        for (int j = 0; j < N; j++)
        {
            double sr = 0.0, si = 0.0;
            for (int k = 0; k < K; k++)
            {
                const double ar = A[2 * (k * lda + i)];
                const double ai = -A[2 * (k * lda + i) + 1];
                const double br = B[2 * (k * ldb + j)];
                const double bi = B[2 * (k * ldb + j) + 1];
                sr += ar * br - ai * bi;
                si += ar * bi + ai * br;
            }
            C[2 * (i * ldc + j)]     = sr;
            C[2 * (i * ldc + j) + 1] = si;
        }
    }
#endif
}

static inline void dmpsf_zgemm_nc(
    int           M,
    int           N,
    int           K,
    const double *A,
    int           lda,
    const double *B,
    int           ldb,
    double       *C,
    int           ldc)
{
#if defined(HAVE_OPENBLAS) || defined(HAVE_MKL)
    const double alpha[2] = { 1.0, 0.0 };
    const double beta[2]  = { 0.0, 0.0 };
    cblas_zgemm(CblasRowMajor, CblasNoTrans, CblasConjTrans, M, N, K, alpha, A, lda, B, ldb, beta, C, ldc);
#else
    for (int i = 0; i < M; i++)
    {
        for (int j = 0; j < N; j++)
        {
            double sr = 0.0, si = 0.0;
            for (int k = 0; k < K; k++)
            {
                const double ar = A[2 * (i * lda + k)];
                const double ai = A[2 * (i * lda + k) + 1];
                const double br = B[2 * (j * ldb + k)];
                const double bi = -B[2 * (j * ldb + k) + 1];
                sr += ar * br - ai * bi;
                si += ar * bi + ai * br;
            }
            C[2 * (i * ldc + j)]     = sr;
            C[2 * (i * ldc + j) + 1] = si;
        }
    }
#endif
}

/* ================================================================
 * 4.  MFT Matrix Construction & Forward / Adjoint Evaluation
 * ============================================================= */

/**
 * @brief Rebuild separable 1D MFT matrices U_c [camy, np] and V_c [np, camx] if (s0, eta0) changed.
 *
 * Includes physical Fraunhofer chromatic flux scaling sqrt(lambda_eff / lambda_c) per axis
 * so |E_cam,c|^2 scales as (lambda_eff / lambda_c)^2 and preserves Parseval energy across bandpass.
 */
static inline void dmpsf_mft_update_uv(dmpsf_mft_ws_t *ws, const dmpsf_model_t *m)
{
    if (ws->uv_valid &&
        ws->cached_s0_x == m->s0_x &&
        ws->cached_s0_y == m->s0_y &&
        ws->cached_eta0 == m->eta0)
    {
        return;
    }

    const uint32_t np   = m->np;
    const uint32_t camx = m->camx;
    const uint32_t camy = m->camy;
    const double   cp   = 0.5 * (double) (np - 1u);
    const double   norm = 1.0 / sqrt((double) np);

    for (uint32_t c = 0; c < m->nlambda; c++)
    {
        const double ratio = m->lambda_um / m->lam_c[c];
        const double etac  = m->eta0 * ratio;
        const double sc    = norm * sqrt(ratio);
        const double coef  = -2.0 * M_PI * etac;

        double *Uc = ws->U_c + (size_t) c * camy * np * 2u;
        for (uint32_t q = 0; q < camy; q++)
        {
            const double dy = (double) q - m->s0_y;
            for (uint32_t iyp = 0; iyp < np; iyp++)
            {
                const double qy  = (double) iyp - cp;
                const double ang = coef * dy * qy;
                const size_t idx = ((size_t) q * np + iyp) * 2u;
                Uc[idx]          = sc * cos(ang);
                Uc[idx + 1u]     = sc * sin(ang);
            }
        }

        double *Vc = ws->V_c + (size_t) c * np * camx * 2u;
        for (uint32_t ixp = 0; ixp < np; ixp++)
        {
            const double qx = (double) ixp - cp;
            for (uint32_t p = 0; p < camx; p++)
            {
                const double dx  = (double) p - m->s0_x;
                const double ang = coef * dx * qx;
                const size_t idx = ((size_t) ixp * camx + p) * 2u;
                Vc[idx]          = sc * cos(ang);
                Vc[idx + 1u]     = sc * sin(ang);
            }
        }
    }

    ws->cached_s0_x = m->s0_x;
    ws->cached_s0_y = m->s0_y;
    ws->cached_eta0 = m->eta0;
    ws->uv_valid    = 1;
}

/**
 * @brief Render DM OPD and focal-plane intensity I_pred [camy * camx] for one DM command frame u.
 *
 * Precondition: dmpsf_stencil_build(st, m) has been called for current (M, rc, ifp).
 * Returns predicted PSF intensity scaled by `flux`.
 */
static inline void dmpsf_forward_frame(
    const dmpsf_model_t   *m,
    const dmpsf_stencil_t *st,
    dmpsf_mft_ws_t        *ws,
    const float           *dm_cmd,
    double                 flux,
    double                *psf_out)
{
    dmpsf_mft_update_uv(ws, m);

    const uint32_t nact   = m->nact;
    const uint32_t np     = m->np;
    const uint32_t npix_p = st->npix_p;
    const uint32_t camx   = m->camx;
    const uint32_t camy   = m->camy;
    const size_t   npix_c = (size_t) camx * (size_t) camy;
    const double   k_nl   = m->k_nl;

    /* 1. Condition DM commands with optional quadratic nonlinearity and actuator gains */
    for (uint32_t a = 0; a < nact; a++)
    {
        const double u     = (double) dm_cmd[a];
        const double u_abs = fabs(u);
        const double ueff  = u + k_nl * u * u_abs;
        ws->u_eff[a]       = ueff;
        ws->du_eff_dknl[a] = u * u_abs;
        ws->gu_eff[a]      = m->act_gain[a] * ueff;
    }

    /* 2. Gather DM OPD onto oversampled pupil grid via 6x6 stencil */
    const double *gu = ws->gu_eff;
    for (uint32_t p = 0; p < npix_p; p++)
    {
        const size_t   base = (size_t) p * (size_t) DMPSF_STENCIL_TAPS;
        const int32_t *idx  = st->idx + base;
        const double  *w    = st->w + base;
        double         opd  = 0.0;
        for (int t = 0; t < DMPSF_STENCIL_TAPS; t++)
        {
            const int32_t a = idx[t];
            if (a >= 0)
            {
                opd += w[t] * gu[a];
            }
        }
        ws->dm_opd[p]  = opd;
        ws->tot_opd[p] = m->opd0[p] + opd;
    }

    /* 3. Polychromatic Fraunhofer propagation via separable affine MFT */
    memset(psf_out, 0, npix_c * sizeof(double));
    for (uint32_t c = 0; c < m->nlambda; c++)
    {
        const double  k_phi  = m->dm_sign * (2.0 * M_PI / m->lam_c[c]);
        const double  wc     = flux * m->lam_w[c];
        double       *epup   = ws->epup_c + (size_t) c * npix_p * 2u;
        double       *ecam   = ws->ecam_c + (size_t) c * npix_c * 2u;
        const double *Uc     = ws->U_c + (size_t) c * camy * np * 2u;
        const double *Vc     = ws->V_c + (size_t) c * np * camx * 2u;

        for (uint32_t p = 0; p < npix_p; p++)
        {
            const double amp = m->pup_amp[p];
            if (amp == 0.0)
            {
                epup[2u * p]      = 0.0;
                epup[2u * p + 1u] = 0.0;
            }
            else
            {
                const double phi  = k_phi * ws->tot_opd[p];
                epup[2u * p]      = amp * cos(phi);
                epup[2u * p + 1u] = amp * sin(phi);
            }
        }

        dmpsf_zgemm_nn((int) camy, (int) np, (int) np, Uc, (int) np, epup, (int) np, ws->tmp_fwd, (int) np);
        dmpsf_zgemm_nn((int) camy, (int) camx, (int) np, ws->tmp_fwd, (int) np, Vc, (int) camx, ecam, (int) camx);

        for (size_t i = 0; i < npix_c; i++)
        {
            const double re = ecam[2u * i];
            const double im = ecam[2u * i + 1u];
            psf_out[i] += wc * (re * re + im * im);
        }
    }
}

/**
 * @brief Forward + exact reverse-mode adjoint for one frame, accumulating into `grad`.
 *
 * Loss for this frame:
 *   L_k = 0.5 * sum_{p,q} weight[p,q] * (I_pred[p,q] - psf_meas[p,q])^2
 *
 * Accumulates gradients w.r.t. s0, M, rc, k_nl, IF parameters, pup_amp, opd0, and act_gain.
 * Note: For DMPSF_IF_NONPARAM, caller must pass `dot_adj_h_accum` across frames and call
 * dmpsf_if_finalize_np_grad() once after summing all frames.
 *
 * Returns frame loss L_k. Also optionally returns dL_k / d(flux) in `d_flux_out`.
 */
/**
 * @brief Exact reverse-mode adjoint reusing epup_c / ecam_c already computed by dmpsf_forward_frame.
 *
 * Precondition: dmpsf_forward_frame(m, st, ws, dm_cmd, 1.0, psf_unit_buf) was just called so
 * ws->epup_c, ws->ecam_c, ws->dm_opd, ws->tot_opd, ws->u_eff, ws->du_eff_dknl, ws->gu_eff are valid,
 * and psf_pred_buf holds `flux * I_unit`.
 */
static inline double dmpsf_adjoint_frame_cached(
    const dmpsf_model_t   *m,
    const dmpsf_stencil_t *st,
    dmpsf_mft_ws_t        *ws,
    const float           *psf_meas,
    const float           *pix_weight, /* NULL -> uniform 1.0 */
    double                 flux,
    const double          *psf_pred_buf,
    double                *d_flux_out,
    double                *dot_adj_h_accum,
    dmpsf_grad_t          *grad)
{
    const uint32_t np     = m->np;
    const uint32_t npix_p = st->npix_p;
    const uint32_t camx   = m->camx;
    const uint32_t camy   = m->camy;
    const size_t   npix_c = (size_t) camx * (size_t) camy;
    const double   cp     = 0.5 * (double) (np - 1u);

    /* 1. Compute frame loss and dL/d(flux) */
    double loss   = 0.0;
    double d_flux = 0.0;
    const double inv_flux = (flux > 0.0) ? (1.0 / flux) : 0.0;
    for (size_t i = 0; i < npix_c; i++)
    {
        const double w   = (pix_weight != NULL) ? (double) pix_weight[i] : 1.0;
        const double res = psf_pred_buf[i] - (double) psf_meas[i];
        loss   += 0.5 * w * res * res;
        d_flux += w * res * (psf_pred_buf[i] * inv_flux);
    }
    if (d_flux_out != NULL)
    {
        *d_flux_out = d_flux;
    }

    /* 2. Back-propagate focal residuals to pupil plane (g_opd, d_pup_amp, d_s0) */
    memset(ws->g_opd, 0, npix_p * sizeof(double));
    for (uint32_t c = 0; c < m->nlambda; c++)
    {
        const double  k_phi = m->dm_sign * (2.0 * M_PI / m->lam_c[c]);
        const double  etac  = m->eta0 * (m->lambda_um / m->lam_c[c]);
        const double  coef2 = 2.0 * flux * m->lam_w[c];
        const double *epup  = ws->epup_c + (size_t) c * npix_p * 2u;
        const double *ecam  = ws->ecam_c + (size_t) c * npix_c * 2u;
        const double *Uc    = ws->U_c + (size_t) c * camy * np * 2u;
        const double *Vc    = ws->V_c + (size_t) c * np * camx * 2u;

        for (size_t i = 0; i < npix_c; i++)
        {
            const double w   = (pix_weight != NULL) ? (double) pix_weight[i] : 1.0;
            const double r2  = coef2 * w * (psf_pred_buf[i] - (double) psf_meas[i]);
            ws->gcam[2u * i]      = r2 * ecam[2u * i];
            ws->gcam[2u * i + 1u] = r2 * ecam[2u * i + 1u];
        }

        /* G_pup = U_c^H * G_cam * V_c^H */
        dmpsf_zgemm_cn((int) np, (int) camx, (int) camy, Uc, (int) np, ws->gcam, (int) camx, ws->tmp_adj, (int) camx);
        dmpsf_zgemm_nc((int) np, (int) np, (int) camx, ws->tmp_adj, (int) camx, Vc, (int) camx, ws->gpup, (int) np);

        double ds0x_c = 0.0;
        double ds0y_c = 0.0;
        for (uint32_t iyp = 0; iyp < np; iyp++)
        {
            const double qy   = (double) iyp - cp;
            const size_t rowp = (size_t) iyp * np;
            for (uint32_t ixp = 0; ixp < np; ixp++)
            {
                const size_t p   = rowp + ixp;
                const double qx  = (double) ixp - cp;
                const double gr  = ws->gpup[2u * p];
                const double gi  = ws->gpup[2u * p + 1u];
                const double er  = epup[2u * p];
                const double ei  = epup[2u * p + 1u];
                const double phi = k_phi * ws->tot_opd[p];
                const double co  = cos(phi);
                const double si  = sin(phi);

                /* dL/dA = Re(G_pup^* * exp(i phi)) = gr*co + gi*si */
                grad->d_pup_amp[p] += gr * co + gi * si;

                /* dL/dphi = Im(G_pup * E_pup^*) = gi*er - gr*ei */
                const double g_phi = gi * er - gr * ei;
                ws->g_opd[p]      += k_phi * g_phi;
                ds0x_c            += qx * g_phi;
                ds0y_c            += qy * g_phi;
            }
        }
        grad->d_s0_x += (2.0 * M_PI * etac) * ds0x_c;
        grad->d_s0_y += (2.0 * M_PI * etac) * ds0y_c;
    }

    /* 3. Back-propagate g_opd into opd0, act_gain, k_nl, M, rc, and IF parameters */
    double        d_rcx = 0.0, d_rcy = 0.0;
    double        d_m00 = 0.0, d_m01 = 0.0, d_m10 = 0.0, d_m11 = 0.0;
    double        d_knl = 0.0;
    double        dot_h = 0.0;
    const double  eta0  = m->eta0;
    const double *gu    = ws->gu_eff;
    const double *ueff  = ws->u_eff;
    const double *duknl = ws->du_eff_dknl;

    for (uint32_t iyp = 0; iyp < np; iyp++)
    {
        const double qy   = (double) iyp - cp;
        const size_t rowp = (size_t) iyp * np;
        for (uint32_t ixp = 0; ixp < np; ixp++)
        {
            const size_t p    = rowp + ixp;
            const double qx   = (double) ixp - cp;
            const double gopd = ws->g_opd[p];
            grad->d_opd0[p]  += gopd;
            if (gopd == 0.0)
            {
                continue;
            }
            dot_h += gopd * ws->dm_opd[p];

            const size_t   base = p * (size_t) DMPSF_STENCIL_TAPS;
            const int32_t *idx  = st->idx + base;
            const double  *w    = st->w + base;
            const double  *dwx  = st->dw_dx + base;
            const double  *dwy  = st->dw_dy + base;
            const double  *dxt  = st->dx_tap + base;
            const double  *dyt  = st->dy_tap + base;

            double dopd_dx = 0.0;
            double dopd_dy = 0.0;
            for (int t = 0; t < DMPSF_STENCIL_TAPS; t++)
            {
                const int32_t a = idx[t];
                if (a < 0)
                {
                    continue;
                }
                const double g_u = gu[a];
                grad->d_act_gain[a] += gopd * w[t] * ueff[a];
                d_knl               += gopd * w[t] * m->act_gain[a] * duknl[a];
                dopd_dx             += g_u * dwx[t];
                dopd_dy             += g_u * dwy[t];

                if (g_u != 0.0)
                {
                    dmpsf_if_accum_param_grad(&m->ifp, dxt[t], dyt[t], gopd * g_u, grad);
                }
            }

            const double gx = gopd * dopd_dx;
            const double gy = gopd * dopd_dy;
            d_rcx += gx;
            d_rcy += gy;
            d_m00 += eta0 * gx * qx;
            d_m10 += eta0 * gx * qy;
            d_m01 += eta0 * gy * qx;
            d_m11 += eta0 * gy * qy;
        }
    }

    grad->d_rc_x += d_rcx;
    grad->d_rc_y += d_rcy;
    grad->d_M[0] += d_m00;
    grad->d_M[1] += d_m01;
    grad->d_M[2] += d_m10;
    grad->d_M[3] += d_m11;
    grad->d_k_nl += d_knl;
    if (dot_adj_h_accum != NULL)
    {
        *dot_adj_h_accum += dot_h;
    }

    return loss;
}

static inline double dmpsf_forward_adjoint_frame(
    const dmpsf_model_t   *m,
    const dmpsf_stencil_t *st,
    dmpsf_mft_ws_t        *ws,
    const float           *dm_cmd,
    const float           *psf_meas,
    const float           *pix_weight, /* NULL -> uniform 1.0 */
    double                 flux,
    double                *psf_pred_buf, /* caller [camx * camy] scratch */
    double                *d_flux_out,
    double                *dot_adj_h_accum,
    dmpsf_grad_t          *grad)
{
    dmpsf_forward_frame(m, st, ws, dm_cmd, flux, psf_pred_buf);
    return dmpsf_adjoint_frame_cached(m, st, ws, psf_meas, pix_weight, flux, psf_pred_buf,
                                      d_flux_out, dot_adj_h_accum, grad);
}

#ifdef __cplusplus
}
#endif

#endif /* DMPSF_MFT_H */
