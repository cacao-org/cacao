// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

// MILK_CMAKE_REQUEST_BLAS
// MILK_CMAKE_MANDATE_LAPACKE
// MILK_CMAKE_REQUEST_CFITSIO

/**
 * @file    dmpsf_strob_jac.c
 * @brief   Stroboscopic beat-frequency snapping, timing/jitter estimation, exact analytical MFT
 *          tangent Jacobian, SVD pseudoinverse, and incoherent speckle-excess inversion
 */

#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "milk_blas_lapacke.h"
#include "internal/dmpsf_strob.h"

/* ================================================================
 * 1.  Beat-Frequency Auto-Snapping & Timing Helpers
 * ============================================================= */

double dmpsf_snap_beat_freq(
    double   f_req,
    double   cam_hz,
    uint32_t nwin_fr,
    double  *out_f_beat)
{
    if (cam_hz <= 1.0e-6 || f_req <= 0.0)
    {
        if (out_f_beat)
        {
            *out_f_beat = f_req;
        }
        return f_req;
    }

    const double k_near = floor(f_req / cam_hz + 0.5);
    double       f_beat = f_req - k_near * cam_hz;
    const double sgn    = (f_beat >= 0.0) ? 1.0 : -1.0;
    double       ab     = fabs(f_beat);
    const double b_lo   = 0.12 * cam_hz;
    const double b_hi   = 0.38 * cam_hz;

    if (ab < b_lo)
    {
        ab = b_lo;
    }
    else if (ab > b_hi)
    {
        ab = b_hi;
    }

    /* Snap to an integer number of beat cycles in nwin_fr frames for zero spectral leakage */
    if (nwin_fr >= 8u)
    {
        const double df    = cam_hz / (double) nwin_fr;
        double       m_cyc = floor(ab / df + 0.5);
        const double m_lo  = ceil(b_lo / df);
        const double m_hi  = floor(b_hi / df);
        if (m_cyc < 2.0) m_cyc = 2.0;
        if (m_cyc < m_lo) m_cyc = m_lo;
        if (m_hi >= m_lo && m_cyc > m_hi) m_cyc = m_hi;
        ab = m_cyc * df;
    }

    double f_snap = k_near * cam_hz + sgn * ab;
    if (f_snap <= 0.05 * cam_hz)
    {
        f_snap = k_near * cam_hz + ab;
    }
    if (out_f_beat)
    {
        *out_f_beat = fabs(f_snap - floor(f_snap / cam_hz + 0.5) * cam_hz);
    }
    return f_snap;
}

uint32_t dmpsf_compute_settle_frames(
    double   cam_hz,
    uint32_t settle_fr_min,
    double   settle_ms)
{
    const uint32_t min_fr = (settle_fr_min >= 1u) ? settle_fr_min : 1u;
    const uint32_t ms_fr  = (settle_ms > 0.0 && cam_hz > 0.0)
                                ? (uint32_t) ceil(settle_ms * 1.0e-3 * cam_hz)
                                : 0u;
    uint32_t eff          = (ms_fr > min_fr) ? ms_fr : min_fr;
    if (eff > 500u)
    {
        eff = 500u;
    }
    return eff;
}

uint32_t dmpsf_compute_nwin_frames(double cam_hz, uint32_t nwin_req)
{
    if (nwin_req >= 6u)
    {
        return nwin_req;
    }
    if (nwin_req > 0u)
    {
        return 6u;
    }
    long auto_n = llround(0.25 * fmax(cam_hz, 1.0));
    if (auto_n < 12) auto_n = 12;
    if (auto_n > 64) auto_n = 64;
    return (uint32_t) auto_n;
}

int dmpsf_estimate_ts_rate_jitter(
    const uint64_t *cnt,
    const double   *ts_s,
    int             n,
    double         *out_hz,
    double         *out_jitter_s)
{
    if (n < 3 || cnt == NULL || ts_s == NULL)
    {
        return -1;
    }
    double mx = 0.0, mt = 0.0;
    for (int i = 0; i < n; i++)
    {
        mx += (double) (cnt[i] - cnt[0]);
        mt += ts_s[i] - ts_s[0];
    }
    mx /= (double) n;
    mt /= (double) n;

    double sxx = 0.0, sxt = 0.0;
    for (int i = 0; i < n; i++)
    {
        const double dx = (double) (cnt[i] - cnt[0]) - mx;
        const double dt = (ts_s[i] - ts_s[0]) - mt;
        sxx += dx * dx;
        sxt += dx * dt;
    }
    if (sxx <= 1.0e-12 || sxt <= 1.0e-12)
    {
        return -2;
    }
    const double slope = sxt / sxx; /* frame period [s] */
    const double icpt  = mt - slope * mx;
    double       sse   = 0.0;
    for (int i = 0; i < n; i++)
    {
        const double x = (double) (cnt[i] - cnt[0]);
        const double r = (ts_s[i] - ts_s[0]) - (icpt + slope * x);
        sse += r * r;
    }
    if (out_hz)
    {
        *out_hz = 1.0 / slope;
    }
    if (out_jitter_s)
    {
        *out_jitter_s = sqrt(sse / (double) ((n > 2) ? (n - 2) : 1));
    }
    return 0;
}

/* ================================================================
 * 2.  Exact Analytical MFT Tangent Jacobian & SVD Pseudoinverse
 * ============================================================= */

/**
 * @brief Compute exact analytical tangent dI/da for a single DM perturbation mode `v_mode`.
 *
 * Precondition: `epup0_c` and `ecam0_c` contain the complex fields at `u_bias`, and `du_scale[a]`
 * holds `act_gain[a] * (1 + 2 * k_nl * |u_bias[a]|)`.
 */
static void dmpsf_strob_tangent_col(
    const dmpsf_model_t   *m,
    const dmpsf_stencil_t *st,
    dmpsf_mft_ws_t        *ws,
    const double          *epup0_c,
    const double          *ecam0_c,
    const double          *du_scale,
    const float           *v_mode,
    double                 flux_ref,
    double                *d_opd_buf,
    double                *de_pup_buf,
    double                *de_cam_buf,
    double                *j_out)
{
    const uint32_t np     = m->np;
    const uint32_t npix_p = st->npix_p;
    const uint32_t camx   = m->camx;
    const uint32_t camy   = m->camy;
    const size_t   npix_c = (size_t) camx * (size_t) camy;

    for (uint32_t p = 0; p < npix_p; p++)
    {
        const size_t   base = (size_t) p * (size_t) DMPSF_STENCIL_TAPS;
        const int32_t *idx  = st->idx + base;
        const double  *wt   = st->w + base;
        double         acc  = 0.0;
        for (int t = 0; t < DMPSF_STENCIL_TAPS; t++)
        {
            const int32_t a = idx[t];
            if (a >= 0)
            {
                acc += wt[t] * du_scale[a] * (double) v_mode[a];
            }
        }
        d_opd_buf[p] = acc;
    }

    memset(j_out, 0, npix_c * sizeof(double));
    for (uint32_t c = 0; c < m->nlambda; c++)
    {
        const double  k_phi = m->dm_sign * (2.0 * M_PI / m->lam_c[c]);
        const double  fac   = 2.0 * flux_ref * m->lam_w[c];
        const double *ep0   = epup0_c + (size_t) c * npix_p * 2u;
        const double *ec0   = ecam0_c + (size_t) c * npix_c * 2u;
        const double *Uc    = ws->U_c + (size_t) c * camy * np * 2u;
        const double *Vc    = ws->V_c + (size_t) c * np * camx * 2u;

        for (uint32_t p = 0; p < npix_p; p++)
        {
            const double dphi       = k_phi * d_opd_buf[p];
            de_pup_buf[2u * p]      = -dphi * ep0[2u * p + 1u];
            de_pup_buf[2u * p + 1u] = dphi * ep0[2u * p];
        }
        dmpsf_zgemm_nn((int) camy, (int) np, (int) np, Uc, (int) np, de_pup_buf, (int) np,
                       ws->tmp_fwd, (int) np);
        dmpsf_zgemm_nn((int) camy, (int) camx, (int) np, ws->tmp_fwd, (int) np, Vc, (int) camx,
                       de_cam_buf, (int) camx);
        for (size_t i = 0; i < npix_c; i++)
        {
            j_out[i] += fac * (ec0[2u * i] * de_cam_buf[2u * i] +
                               ec0[2u * i + 1u] * de_cam_buf[2u * i + 1u]);
        }
    }
}

/**
 * @brief Compute regularized weighted pseudoinverse P = (J^T W J + reg)^-1 J^T W.
 *
 * J has shape [ncols, npix] (row-major: column k is J + k*npix).
 * Returns P with shape [ncols, npix] such that x_hat = P * delta_I.
 */
static int dmpsf_strob_weighted_pinv(
    const double *J,
    const double *w,
    uint32_t      ncols,
    uint32_t      npix,
    double        svdlim,
    double       *P_out)
{
    if (ncols == 0u || npix == 0u)
    {
        return -1;
    }
    const size_t n    = (size_t) ncols;
    double      *G    = (double *) calloc(n * n, sizeof(double));
    double      *E    = (double *) calloc(n, sizeof(double));
    double      *JW   = (double *) malloc(n * (size_t) npix * sizeof(double));
    double      *Ginv = (double *) calloc(n * n, sizeof(double));
    if (!G || !E || !JW || !Ginv)
    {
        free(G); free(E); free(JW); free(Ginv);
        return -2;
    }

    for (size_t k = 0; k < n; k++)
    {
        const double *jk = J + k * (size_t) npix;
        double       *wk = JW + k * (size_t) npix;
        for (size_t i = 0; i < (size_t) npix; i++)
        {
            wk[i] = jk[i] * w[i];
        }
    }

    /* G = J * diag(w) * J^T  (row-major [n x npix] * [npix x n]) */
    cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasTrans,
                (int) n, (int) n, (int) npix,
                1.0, JW, (int) npix, J, (int) npix,
                0.0, G, (int) n);

    /* Symmetrize strictly for numerical hygiene */
    for (size_t i = 0; i < n; i++)
    {
        for (size_t j = i + 1; j < n; j++)
        {
            const double v = 0.5 * (G[i * n + j] + G[j * n + i]);
            G[i * n + j]   = v;
            G[j * n + i]   = v;
        }
    }

    lapack_int info = LAPACKE_dsyevd(LAPACK_ROW_MAJOR, 'V', 'U', (lapack_int) n, G, (lapack_int) n, E);
    if (info != 0)
    {
        free(G); free(E); free(JW); free(Ginv);
        return -3;
    }

    const double emax = E[n - 1u];
    const double reg  = (svdlim > 0.0) ? (svdlim * svdlim * fmax(emax, 1.0e-30)) : 0.0;
    const double ecut = 1.0e-12 * fmax(emax, 1.0e-30);

    /* Ginv = V * diag(1 / (e + reg)) * V^T  (G columns are eigenvectors in row-major) */
    for (size_t r = 0; r < n; r++)
    {
        const double ev = E[r];
        if (ev <= ecut)
        {
            continue;
        }
        const double inv_e = ev / ((ev + reg) * (ev + reg));
        /* Actually Tikhonov (G + reg I)^-1 has eigenvalues 1/(ev + reg) */
        const double fac = 1.0 / (ev + reg);
        (void) inv_e;
        for (size_t i = 0; i < n; i++)
        {
            const double vi = G[i * n + r] * fac;
            for (size_t j = i; j < n; j++)
            {
                Ginv[i * n + j] += vi * G[j * n + r];
            }
        }
    }
    for (size_t i = 0; i < n; i++)
    {
        for (size_t j = i + 1; j < n; j++)
        {
            Ginv[j * n + i] = Ginv[i * n + j];
        }
    }

    /* P_out = Ginv * JW */
    cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans,
                (int) n, (int) npix, (int) n,
                1.0, Ginv, (int) n, JW, (int) npix,
                0.0, P_out, (int) npix);

    free(G); free(E); free(JW); free(Ginv);
    return 0;
}

int dmpsf_strob_build_jacobian(
    const dmpsf_model_t   *m,
    const dmpsf_stencil_t *st,
    dmpsf_mft_ws_t        *ws,
    const float           *u_bias,       /* [nact] static bias applied (NULL -> zeros) */
    const float           *psf_ref,      /* [npix_c] measured static reference PSF at u_bias */
    const float           *modes,        /* [nmodes * nact] excited DM modes */
    uint32_t               nmodes,
    double                 svdlim,
    int                    build_2d_act, /* 1 = also build illuminated-actuator 2D pseudoinverse */
    dmpsf_strob_jac_t     *jac)
{
    memset(jac, 0, sizeof(*jac));
    const uint32_t nact   = m->nact;
    const uint32_t npix_p = st->npix_p;
    const size_t   npix_c = (size_t) m->camx * (size_t) m->camy;

    jac->nact       = nact;
    jac->npix_c     = (uint32_t) npix_c;
    jac->nmodes     = nmodes;
    jac->pix_w      = (double *) calloc(npix_c, sizeof(double));
    jac->J_mod      = (double *) calloc((size_t) nmodes * npix_c, sizeof(double));
    jac->Q_mod      = (double *) calloc((size_t) nmodes * npix_c, sizeof(double));
    jac->J_mod_pinv = (double *) calloc((size_t) nmodes * npix_c, sizeof(double));
    jac->j_norm2    = (double *) calloc(nmodes, sizeof(double));
    jac->q_norm2    = (double *) calloc(nmodes, sizeof(double));

    float  *ub     = (float *) calloc(nact, sizeof(float));
    float  *u_tmp  = (float *) calloc(nact, sizeof(float));
    double *du_sc  = (double *) calloc(nact, sizeof(double));
    double *i0     = (double *) calloc(npix_c, sizeof(double));
    double *ip     = (double *) calloc(npix_c, sizeof(double));
    double *im     = (double *) calloc(npix_c, sizeof(double));
    double *epup0  = (double *) dmpsf_aligned_calloc((size_t) m->nlambda * npix_p * 2u, sizeof(double));
    double *ecam0  = (double *) dmpsf_aligned_calloc((size_t) m->nlambda * npix_c * 2u, sizeof(double));
    double *d_opd  = (double *) dmpsf_aligned_calloc(npix_p, sizeof(double));
    double *de_pup = (double *) dmpsf_aligned_calloc(npix_p * 2u, sizeof(double));
    double *de_cam = (double *) dmpsf_aligned_calloc(npix_c * 2u, sizeof(double));

    if (!jac->pix_w || !jac->J_mod || !jac->Q_mod || !jac->J_mod_pinv || !jac->j_norm2 ||
        !jac->q_norm2 || !ub || !u_tmp || !du_sc || !i0 || !ip || !im || !epup0 || !ecam0 ||
        !d_opd || !de_pup || !de_cam)
    {
        free(ub); free(u_tmp); free(du_sc); free(i0); free(ip); free(im);
        free(epup0); free(ecam0); free(d_opd); free(de_pup); free(de_cam);
        dmpsf_strob_jac_free(jac);
        return -1;
    }

    if (u_bias != NULL)
    {
        memcpy(ub, u_bias, nact * sizeof(float));
    }

    /* 1. Compute pixel weights and VarPro (flux_ref, bg_ref) matching psf_ref */
    const double bg0 = (psf_ref != NULL) ? dmpsf_estimate_frame_bg(psf_ref, m->camx, m->camy) : 0.0;
    double       pk  = 0.0;
    if (psf_ref != NULL)
    {
        for (size_t i = 0; i < npix_c; i++)
        {
            const double sig = (double) psf_ref[i] - bg0;
            if (sig > pk) pk = sig;
        }
    }
    const double floor_v = fmax(1.0e-6, 0.004 * fmax(pk, 1.0));
    for (size_t i = 0; i < npix_c; i++)
    {
        const double sig = (psf_ref != NULL) ? fmax((double) psf_ref[i] - bg0, 0.0) : 1.0;
        jac->pix_w[i]    = 1.0 / (floor_v + sig);
    }

    dmpsf_forward_frame(m, st, ws, ub, 1.0, i0);
    memcpy(epup0, ws->epup_c, (size_t) m->nlambda * npix_p * 2u * sizeof(double));
    memcpy(ecam0, ws->ecam_c, (size_t) m->nlambda * npix_c * 2u * sizeof(double));

    double flux_ref = 1.0, bg_ref = bg0;
    if (psf_ref != NULL)
    {
        double s11 = 0.0, s10 = 0.0, s00 = 0.0, r1 = 0.0, r0 = 0.0;
        for (size_t i = 0; i < npix_c; i++)
        {
            const double wi = jac->pix_w[i];
            s11 += wi * i0[i] * i0[i];
            s10 += wi * i0[i];
            s00 += wi;
            r1  += wi * i0[i] * (double) psf_ref[i];
            r0  += wi * (double) psf_ref[i];
        }
        const double det = s11 * s00 - s10 * s10;
        if (det > 1.0e-18 * fmax(s11 * s00, 1.0e-30))
        {
            flux_ref = (s00 * r1 - s10 * r0) / det;
            bg_ref   = (s11 * r0 - s10 * r1) / det;
        }
        else if (s11 > 1.0e-18)
        {
            flux_ref = r1 / s11;
        }
        if (flux_ref <= 1.0e-12)
        {
            flux_ref = 1.0;
        }
    }
    jac->flux_ref = flux_ref;
    jac->bg_ref   = bg_ref;

    for (uint32_t a = 0; a < nact; a++)
    {
        du_sc[a] = m->act_gain[a] * (1.0 + 2.0 * m->k_nl * fabs((double) ub[a]));
    }

    /* 2. Exact modal tangent columns J_mod and 2nd-order quadratic maps Q_mod */
    for (uint32_t k = 0; k < nmodes; k++)
    {
        const float *vk = modes + (size_t) k * nact;
        double      *jk = jac->J_mod + (size_t) k * npix_c;
        double      *qk = jac->Q_mod + (size_t) k * npix_c;

        dmpsf_strob_tangent_col(m, st, ws, epup0, ecam0, du_sc, vk, flux_ref,
                                d_opd, de_pup, de_cam, jk);

        /* 2nd-order optical sensitivity q_k = 0.5 * d^2I/da^2 via symmetric small step */
        double vmax = 0.0;
        for (uint32_t a = 0; a < nact; a++)
        {
            const double av = fabs((double) vk[a]);
            if (av > vmax) vmax = av;
        }
        const double eps = 0.015 / fmax(vmax, 1.0e-3);
        for (uint32_t a = 0; a < nact; a++) u_tmp[a] = ub[a] + (float) (eps * (double) vk[a]);
        dmpsf_forward_frame(m, st, ws, u_tmp, flux_ref, ip);
        for (uint32_t a = 0; a < nact; a++) u_tmp[a] = ub[a] - (float) (eps * (double) vk[a]);
        dmpsf_forward_frame(m, st, ws, u_tmp, flux_ref, im);

        const double inv2e2 = 0.5 / (eps * eps);
        double       jn2 = 0.0, qn2 = 0.0;
        for (size_t i = 0; i < npix_c; i++)
        {
            const double qv = (ip[i] + im[i] - 2.0 * flux_ref * i0[i]) * inv2e2;
            qk[i]           = qv;
            jn2            += jac->pix_w[i] * jk[i] * jk[i];
            qn2            += jac->pix_w[i] * qv * qv;
        }
        jac->j_norm2[k] = jn2;
        jac->q_norm2[k] = qn2;
    }

    if (nmodes > 0u)
    {
        (void) dmpsf_strob_weighted_pinv(jac->J_mod, jac->pix_w, nmodes, (uint32_t) npix_c,
                                         svdlim, jac->J_mod_pinv);
    }

    /* 3. Optional illuminated-actuator 2D Jacobian J_act_pinv (for full-surface DM reconstruction) */
    if (build_2d_act)
    {
        uint32_t n_il = 0;
        for (uint32_t a = 0; a < nact; a++)
        {
            const int illum = (m->act_mask != NULL) ? ((m->act_mask[a] & DMPSF_ACT_ILLUM) != 0) : 1;
            const int dead  = (m->act_mask != NULL) ? ((m->act_mask[a] & DMPSF_ACT_DEAD) != 0) : 0;
            if (illum && !dead)
            {
                n_il++;
            }
        }
        if (n_il > 0u && n_il <= 400u)
        {
            jac->illum_idx  = (uint32_t *) malloc(n_il * sizeof(uint32_t));
            jac->J_act_pinv = (double *) calloc((size_t) n_il * npix_c, sizeof(double));
            double *J_act   = (double *) calloc((size_t) n_il * npix_c, sizeof(double));
            float  *v_one   = (float *) calloc(nact, sizeof(float));
            if (jac->illum_idx && jac->J_act_pinv && J_act && v_one)
            {
                uint32_t cidx = 0;
                for (uint32_t a = 0; a < nact; a++)
                {
                    const int illum = (m->act_mask != NULL) ? ((m->act_mask[a] & DMPSF_ACT_ILLUM) != 0) : 1;
                    const int dead  = (m->act_mask != NULL) ? ((m->act_mask[a] & DMPSF_ACT_DEAD) != 0) : 0;
                    if (!illum || dead)
                    {
                        continue;
                    }
                    jac->illum_idx[cidx] = a;
                    v_one[a]             = 1.0f;
                    dmpsf_strob_tangent_col(m, st, ws, epup0, ecam0, du_sc, v_one, flux_ref,
                                            d_opd, de_pup, de_cam, J_act + (size_t) cidx * npix_c);
                    v_one[a]             = 0.0f;
                    cidx++;
                }
                jac->n_illum = n_il;
                if (dmpsf_strob_weighted_pinv(J_act, jac->pix_w, n_il, (uint32_t) npix_c,
                                              fmax(svdlim, 3.0e-2), jac->J_act_pinv) != 0)
                {
                    free(jac->illum_idx); jac->illum_idx = NULL;
                    free(jac->J_act_pinv); jac->J_act_pinv = NULL;
                    jac->n_illum = 0;
                }
            }
            free(J_act);
            free(v_one);
        }
    }

    free(ub); free(u_tmp); free(du_sc); free(i0); free(ip); free(im);
    free(epup0); free(ecam0); free(d_opd); free(de_pup); free(de_cam);
    return 0;
}

double dmpsf_strob_invert_incoherent(
    const dmpsf_model_t     *m,
    const dmpsf_stencil_t   *st,
    dmpsf_mft_ws_t          *ws,
    const dmpsf_strob_jac_t *jac,
    const float             *u_bias,
    const float             *v_mode,
    uint32_t                 mode_idx,
    double                   amp_drive,
    const float             *dI_inc)
{
    if (amp_drive <= 1.0e-12 || mode_idx >= jac->nmodes)
    {
        return 0.0;
    }
    const size_t  npix_c = jac->npix_c;
    const double *qk     = jac->Q_mod + (size_t) mode_idx * npix_c;
    const double  qn2    = jac->q_norm2[mode_idx];
    if (qn2 <= 1.0e-24)
    {
        return 0.0;
    }

    /* Project measured dI_inc onto qk after removing any constant residual background shift */
    double sw = 0.0, sq = 0.0, sd = 0.0, sqd = 0.0, sq2 = 0.0;
    for (size_t i = 0; i < npix_c; i++)
    {
        const double wi = jac->pix_w[i];
        const double qi = qk[i];
        const double di = (double) dI_inc[i];
        sw  += wi;
        sq  += wi * qi;
        sd  += wi * di;
        sqd += wi * qi * di;
        sq2 += wi * qi * qi;
    }
    const double det = sq2 * sw - sq * sq;
    double       c_q = (det > 1.0e-24) ? ((sw * sqd - sq * sd) / det) : (sqd / qn2);
    if (c_q <= 0.0)
    {
        return 0.0;
    }
    /* Small-amplitude analytic estimate: c_q = 0.5 * A^2 => A = sqrt(2 * c_q) */
    const double a_lin = sqrt(2.0 * c_q);
    if (m == NULL || st == NULL || ws == NULL)
    {
        return a_lin / amp_drive;
    }

    /* Refine A against exact 4-point phase-averaged nonlinear MFT curve g(A) = proj_q(I_avg(A)-I0) */
    const uint32_t nact = m->nact;
    float         *u_t  = (float *) malloc(nact * sizeof(float));
    double        *i0   = (double *) malloc(npix_c * sizeof(double));
    double        *itmp = (double *) malloc(npix_c * sizeof(double));
    double        *iavg = (double *) malloc(npix_c * sizeof(double));
    if (!u_t || !i0 || !itmp || !iavg)
    {
        free(u_t); free(i0); free(itmp); free(iavg);
        return a_lin / amp_drive;
    }

    for (uint32_t a = 0; a < nact; a++) u_t[a] = (u_bias != NULL) ? u_bias[a] : 0.0f;
    dmpsf_forward_frame(m, st, ws, u_t, jac->flux_ref, i0);

    /* 4-point Chebyshev nodes cos((2j+1)*pi/8) integrate cos(theta)^2..cos(theta)^6 exactly */
    const double cnodes[4] = { 0.9238795325112867, 0.3826834323650898,
                               -0.3826834323650898, -0.9238795325112867 };

    double lo = 0.0;
    double hi = fmax(a_lin * 1.4, amp_drive * 0.25);
    /* Expand upper bracket if nonlinear saturation pushes g(hi) below c_q */
    for (int ex = 0; ex < 6; ex++)
    {
        memset(iavg, 0, npix_c * sizeof(double));
        for (int j = 0; j < 4; j++)
        {
            for (uint32_t a = 0; a < nact; a++)
            {
                u_t[a] = ((u_bias != NULL) ? u_bias[a] : 0.0f) +
                         (float) (hi * cnodes[j] * (double) v_mode[a]);
            }
            dmpsf_forward_frame(m, st, ws, u_t, jac->flux_ref, itmp);
            for (size_t i = 0; i < npix_c; i++) iavg[i] += 0.25 * itmp[i];
        }
        double sd_m = 0.0, sqd_m = 0.0;
        for (size_t i = 0; i < npix_c; i++)
        {
            const double wi = jac->pix_w[i];
            const double di = iavg[i] - i0[i];
            sd_m  += wi * di;
            sqd_m += wi * qk[i] * di;
        }
        const double g_hi = (det > 1.0e-24) ? ((sw * sqd_m - sq * sd_m) / det) : (sqd_m / qn2);
        if (g_hi >= c_q)
        {
            break;
        }
        hi *= 1.6;
        if (hi > 15.0 * amp_drive)
        {
            break;
        }
    }

    double a_est = a_lin;
    for (int it = 0; it < 10; it++)
    {
        const double mid = 0.5 * (lo + hi);
        memset(iavg, 0, npix_c * sizeof(double));
        for (int j = 0; j < 4; j++)
        {
            for (uint32_t a = 0; a < nact; a++)
            {
                u_t[a] = ((u_bias != NULL) ? u_bias[a] : 0.0f) +
                         (float) (mid * cnodes[j] * (double) v_mode[a]);
            }
            dmpsf_forward_frame(m, st, ws, u_t, jac->flux_ref, itmp);
            for (size_t i = 0; i < npix_c; i++) iavg[i] += 0.25 * itmp[i];
        }
        double sd_m = 0.0, sqd_m = 0.0;
        for (size_t i = 0; i < npix_c; i++)
        {
            const double wi = jac->pix_w[i];
            const double di = iavg[i] - i0[i];
            sd_m  += wi * di;
            sqd_m += wi * qk[i] * di;
        }
        const double g_mid = (det > 1.0e-24) ? ((sw * sqd_m - sq * sd_m) / det) : (sqd_m / qn2);
        if (g_mid < c_q)
        {
            lo = mid;
        }
        else
        {
            hi = mid;
        }
        a_est = mid;
    }

    free(u_t); free(i0); free(itmp); free(iavg);
    return a_est / amp_drive;
}
