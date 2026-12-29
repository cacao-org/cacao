// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    dmpsf_strob.h
 * @brief   Phase-2 stroboscopic DM vibration physics, optical Jacobian inversion, modal/dispersion
 *          fitting, and CACAO resp3D.fits export
 *
 * Implements:
 *   - Exact beat-frequency auto-snapping avoiding DC and camera Nyquist aliasing.
 *   - Calibrated analytical MFT tangent Jacobian J_dm = dI/du at an arbitrary static diversity
 *     bias (defocus or heterodyne speckle bias), plus 2nd-order sensitivity Q_m for long-exposure
 *     incoherent speckle-excess demodulation (zero shutter-speed limitation).
 *   - Exposure-aware damped harmonic oscillator transfer-function fitting (coherent complex,
 *     incoherent magnitude, or hybrid across sinc nulls without sinc division).
 *   - Exact analytical boxcar-exposure-convolved step-response fitting for cacaoac-measdynresp
 *     3D PSF step cubes.
 *   - Exact nonnegative least-squares thin-plate dispersion identification (f0, c_m, beta, g0, g2)
 *     matching cacaosim.dmsim and cacaocc-compdmpreshaper.
 *   - CACAO-compatible 3D step response FITS (resp3D.fits) writer with exact timing keywords.
 */

#ifndef DMPSF_STROB_H
#define DMPSF_STROB_H

#include <fitsio.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "milk_blas_lapacke.h"

#include "dmpsf_types.h"
#include "dmpsf_physics.h"
#include "dmpsf_mft.h"
#include "dmpsf_io.h"
#include "dmpsf_bootstrap.h"

#ifndef M_PI
#    define M_PI 3.14159265358979323846
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define DMPSF_SWEEP_META_COLS 12
#define DMPSF_VIB_MAX_MODES   256

/**
 * @brief Per-mode fitted 2nd-order damped oscillator parameters.
 */
typedef struct
{
    int32_t mode_idx;
    double  fx;              /* Spatial frequency X [cyc/act] (0 if non-Fourier) */
    double  fy;              /* Spatial frequency Y [cyc/act] (0 if non-Fourier) */
    double  k_lap;           /* Discrete 5-pt Laplacian eigenvalue 4*sin^2(pi*fx)+4*sin^2(pi*fy) */
    double  f0_hz;           /* Natural resonance frequency [Hz] */
    double  zeta;            /* Viscous damping ratio */
    double  q_factor;        /* 1 / (2 * zeta) */
    double  peak_db;         /* Peak amplification relative to DC [dB] */
    double  dc_gain;         /* Static gain (expected ~1.0 in Phase-1 calibrated DM units) */
    double  tau_us;          /* Pure transport delay [us] */
    double  r2;              /* Goodness-of-fit R^2 */
    int32_t n_pts;           /* Samples used in fit */
    int32_t used_incoherent; /* Non-zero if incoherent magnitude points contributed */
    int32_t valid;
} dmpsf_vib_mode_fit_t;

/**
 * @brief Thin-plate continuous-facesheet dispersion parameters (cacaosim dyn_mode=3 / preshaper).
 */
typedef struct
{
    int32_t valid;
    int32_t n_modes_used;
    double  act_pitch_mm;
    double  f0_hz;
    double  wave_c_ms;
    double  bend_beta_m2s;
    double  damp_g0;
    double  damp_g2;
    double  r2_w2;
    double  r2_damp;
} dmpsf_plate_disp_t;

/**
 * @brief Frequency-domain transfer sample (complex coherent + optional incoherent magnitude).
 */
typedef struct
{
    double  freq_hz;
    double  h_re;
    double  h_im;
    double  h_inc;          /* Incoherent |H(f)| estimate (valid when has_inc != 0) */
    double  texp_s;         /* Camera exposure time [s] */
    double  weight;         /* Positive fit weight */
    int32_t use_coherent;   /* 1 = use complex (h_re, h_im) * sinc(f*texp); 0 = use h_inc */
} dmpsf_freq_pt_t;

/**
 * @brief Calibrated optical Jacobian and sensitivity bundle at a fixed static bias u_bias.
 */
typedef struct
{
    uint32_t nact;
    uint32_t npix_c;
    uint32_t nmodes;
    double   flux_ref;
    double   bg_ref;
    double  *pix_w;      /* [npix_c] Poisson/RON inverse-variance pixel weights */
    double  *J_mod;      /* [nmodes * npix_c] row-major: mode m -> npix_c */
    double  *Q_mod;      /* [nmodes * npix_c] 2nd-order sensitivity 0.5 * d^2I/da^2 */
    double  *J_mod_pinv; /* [nmodes * npix_c] weighted pseudoinverse applied to (I - I_ref) */
    double  *j_norm2;    /* [nmodes] <j_m, j_m>_W */
    double  *q_norm2;    /* [nmodes] <q_m, q_m>_W */

    /* Optional illuminated-actuator 2D Jacobian for full-surface spatial reconstruction */
    uint32_t  n_illum;
    uint32_t *illum_idx;  /* [n_illum] actuator index in [0..nact-1] */
    double   *J_act_pinv; /* [n_illum * npix_c] */
} dmpsf_strob_jac_t;

static inline void dmpsf_strob_jac_free(dmpsf_strob_jac_t *jac)
{
    if (!jac)
    {
        return;
    }
    free(jac->pix_w);
    free(jac->J_mod);
    free(jac->Q_mod);
    free(jac->J_mod_pinv);
    free(jac->j_norm2);
    free(jac->q_norm2);
    free(jac->illum_idx);
    free(jac->J_act_pinv);
    memset(jac, 0, sizeof(*jac));
}

/* ================================================================
 * 1.  Beat-Frequency Auto-Snapping & Math Primitives
 * ============================================================= */

static inline double dmpsf_sinc_pi(double x)
{
    const double ax = fabs(x);
    if (ax < 1.0e-7)
    {
        const double px = M_PI * x;
        return 1.0 - (px * px) / 6.0;
    }
    const double px = M_PI * x;
    return sin(px) / px;
}

/**
 * @brief Snap a requested drive frequency so its stroboscopic alias avoids DC and Nyquist.
 *
 * Ensures |f_beat| = |f_drive - round(f_drive / cam_hz) * cam_hz| lies in [0.12, 0.38] * cam_hz
 * and lands on an integer number of beat cycles within the `nwin_fr`-frame acquisition window.
 */
static inline double dmpsf_snap_beat_freq(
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

/**
 * @brief Compute framerate-adaptive settling frame count from physical settle time [ms].
 */
static inline uint32_t dmpsf_compute_settle_frames(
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

/**
 * @brief Compute framerate-adaptive lock-in window frame count (0 = auto ~0.25 s in [12..64]).
 */
static inline uint32_t dmpsf_compute_nwin_frames(double cam_hz, uint32_t nwin_req)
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

/**
 * @brief Estimate camera framerate [Hz] and arrival-timestamp RMS jitter [s] via OLS against cnt0.
 *
 * Regressing timestamps `ts_s[k]` against monotonic frame counters `cnt[k] - cnt[0]` remains
 * accurate even when frames are dropped during the startup probe.
 */
static inline int dmpsf_estimate_ts_rate_jitter(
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
static inline void dmpsf_strob_tangent_col(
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
static inline int dmpsf_strob_weighted_pinv(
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
    const size_t n = (size_t) ncols;
    double      *G = (double *) calloc(n * n, sizeof(double));
    double      *E = (double *) calloc(n, sizeof(double));
    double      *JW = (double *) malloc(n * (size_t) npix * sizeof(double));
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

/**
 * @brief Build calibrated optical Jacobian J_mod, 2nd-order Q_mod, and optional 2D actuator pinv.
 */
static inline int dmpsf_strob_build_jacobian(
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

    jac->nact   = nact;
    jac->npix_c = (uint32_t) npix_c;
    jac->nmodes = nmodes;
    jac->pix_w  = (double *) calloc(npix_c, sizeof(double));
    jac->J_mod  = (double *) calloc((size_t) nmodes * npix_c, sizeof(double));
    jac->Q_mod  = (double *) calloc((size_t) nmodes * npix_c, sizeof(double));
    jac->J_mod_pinv = (double *) calloc((size_t) nmodes * npix_c, sizeof(double));
    jac->j_norm2 = (double *) calloc(nmodes, sizeof(double));
    jac->q_norm2 = (double *) calloc(nmodes, sizeof(double));

    float  *ub      = (float *) calloc(nact, sizeof(float));
    float  *u_tmp   = (float *) calloc(nact, sizeof(float));
    double *du_sc   = (double *) calloc(nact, sizeof(double));
    double *i0      = (double *) calloc(npix_c, sizeof(double));
    double *ip      = (double *) calloc(npix_c, sizeof(double));
    double *im      = (double *) calloc(npix_c, sizeof(double));
    double *epup0   = (double *) dmpsf_aligned_calloc((size_t) m->nlambda * npix_p * 2u, sizeof(double));
    double *ecam0   = (double *) dmpsf_aligned_calloc((size_t) m->nlambda * npix_c * 2u, sizeof(double));
    double *d_opd   = (double *) dmpsf_aligned_calloc(npix_p, sizeof(double));
    double *de_pup  = (double *) dmpsf_aligned_calloc(npix_p * 2u, sizeof(double));
    double *de_cam  = (double *) dmpsf_aligned_calloc(npix_c * 2u, sizeof(double));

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

/**
 * @brief Estimate incoherent oscillation amplitude |H(f)| from excess mean PSF delta_I_inc.
 *
 * Uses quadratic sensitivity Q_mod for initial estimate, then refines via 4-point Gauss-Chebyshev
 * phase-averaged forward MFT bisection to eliminate O(A^4) Bessel saturation bias.
 */
static inline double dmpsf_strob_invert_incoherent(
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

/* ================================================================
 * 3.  Exposure-Aware Frequency-Domain Oscillator Fitter
 * ============================================================= */

/**
 * @brief Evaluate exposure-convolved 2nd-order complex transfer function H_obs(f).
 *
 * H_obs(f) = g0 * exp(-i*2*pi*f*tau) * sinc(f*texp) / (1 - (f/f0)^2 + i*2*zeta*(f/f0))
 */
static inline void dmpsf_eval_osc_freq(
    double  f_hz,
    double  texp_s,
    double  g0,
    double  f0_hz,
    double  zeta,
    double  tau_s,
    double *out_re,
    double *out_im)
{
    const double u   = f_hz / fmax(f0_hz, 1.0e-3);
    const double dr  = 1.0 - u * u;
    const double di  = 2.0 * zeta * u;
    const double d2  = fmax(dr * dr + di * di, 1.0e-18);
    const double sc  = g0 * dmpsf_sinc_pi(f_hz * texp_s) / d2;
    const double ang = -2.0 * M_PI * f_hz * tau_s;
    const double co  = cos(ang);
    const double si  = sin(ang);
    /* (co + i*si) * (dr - i*di) */
    *out_re = sc * (co * dr + si * di);
    *out_im = sc * (si * dr - co * di);
}

/**
 * @brief Fit damped harmonic oscillator (g0, f0, zeta, tau) to coherent, incoherent, or hybrid
 *        frequency-domain transfer samples via global grid initialization + Levenberg-Marquardt.
 */
static inline int dmpsf_fit_osc_freq(
    const dmpsf_freq_pt_t *pts,
    int                    npts,
    dmpsf_vib_mode_fit_t  *out)
{
    memset(out, 0, sizeof(*out));
    if (npts < 3)
    {
        return -1;
    }

    int    n_coh = 0, n_inc = 0;
    double f_min = 1.0e30, f_max = 0.0;
    double f_pk = 1000.0, mag_pk = -1.0;
    for (int i = 0; i < npts; i++)
    {
        if (pts[i].freq_hz < f_min) f_min = pts[i].freq_hz;
        if (pts[i].freq_hz > f_max) f_max = pts[i].freq_hz;
        double mval = 0.0;
        if (pts[i].use_coherent)
        {
            n_coh++;
            const double sc = fmax(fabs(dmpsf_sinc_pi(pts[i].freq_hz * pts[i].texp_s)), 0.25);
            mval            = hypot(pts[i].h_re, pts[i].h_im) / sc;
        }
        else
        {
            n_inc++;
            mval = pts[i].h_inc;
        }
        if (mval > mag_pk)
        {
            mag_pk = mval;
            f_pk   = pts[i].freq_hz;
        }
    }

    /* 1. Global coarse grid search over (f0, zeta, tau) with exact closed-form optimal g0 */
    const int n_f0   = 60;
    const int n_zeta = 12;
    const int n_tau  = (n_coh > 0) ? 11 : 1;
    const double lf_lo = log(fmax(0.75 * f_min, 10.0));
    const double lf_hi = log(fmax(1.30 * f_max, 20.0));
    const double lz_lo = log(0.008);
    const double lz_hi = log(0.85);
    /* Max reasonable transport delay for grid: 3 ms */
    const double tau_max = (n_coh > 0) ? fmin(3.0e-3, 0.5 / fmax(f_min, 50.0)) : 0.0;

    double best_sse = 1.0e300;
    double best_g0  = 1.0;
    double best_f0  = f_pk;
    double best_z   = 0.08;
    double best_tau = 0.0;

    for (int jf = 0; jf <= n_f0; jf++)
    {
        const double f0 = (jf == n_f0)
                              ? f_pk
                              : exp(lf_lo + (lf_hi - lf_lo) * (double) jf / (double) (n_f0 - 1));
        for (int jz = 0; jz < n_zeta; jz++)
        {
            const double z = exp(lz_lo + (lz_hi - lz_lo) * (double) jz / (double) (n_zeta - 1));
            for (int jt = 0; jt < n_tau; jt++)
            {
                const double tau = (n_tau > 1)
                                       ? (tau_max * (double) jt / (double) (n_tau - 1))
                                       : 0.0;
                double num = 0.0, den = 0.0;
                for (int i = 0; i < npts; i++)
                {
                    const double w = pts[i].weight;
                    if (pts[i].use_coherent)
                    {
                        double hr, hi;
                        dmpsf_eval_osc_freq(pts[i].freq_hz, pts[i].texp_s, 1.0, f0, z, tau, &hr, &hi);
                        num += w * (hr * pts[i].h_re + hi * pts[i].h_im);
                        den += w * (hr * hr + hi * hi);
                    }
                    else
                    {
                        const double u   = pts[i].freq_hz / f0;
                        const double mag = 1.0 / sqrt((1.0 - u * u) * (1.0 - u * u) +
                                                      4.0 * z * z * u * u);
                        num += w * mag * pts[i].h_inc;
                        den += w * mag * mag;
                    }
                }
                const double g0 = (den > 1.0e-24 && num > 0.0) ? (num / den) : 1.0;
                double       sse = 0.0;
                for (int i = 0; i < npts; i++)
                {
                    const double w = pts[i].weight;
                    if (pts[i].use_coherent)
                    {
                        double hr, hi;
                        dmpsf_eval_osc_freq(pts[i].freq_hz, pts[i].texp_s, g0, f0, z, tau, &hr, &hi);
                        const double er = hr - pts[i].h_re;
                        const double ei = hi - pts[i].h_im;
                        sse += w * (er * er + ei * ei);
                    }
                    else
                    {
                        const double u   = pts[i].freq_hz / f0;
                        const double mag = g0 / sqrt((1.0 - u * u) * (1.0 - u * u) +
                                                     4.0 * z * z * u * u);
                        const double em  = mag - pts[i].h_inc;
                        sse += w * em * em;
                    }
                }
                if (sse < best_sse)
                {
                    best_sse = sse;
                    best_g0  = g0;
                    best_f0  = f0;
                    best_z   = z;
                    best_tau = tau;
                }
            }
        }
    }

    /* 2. Levenberg-Marquardt polish in well-conditioned coords: [g0, log(f0), log(zeta), tau*1e3] */
    const int npar   = (n_coh > 0) ? 4 : 3;
    double    p[4]   = { best_g0, log(fmax(best_f0, 1.0)), log(fmax(best_z, 1.0e-4)), best_tau * 1.0e3 };
    double    lambda = 1.0e-3;
    double    cur_sse = best_sse;

    for (int it = 0; it < 60; it++)
    {
        double H[16], gvec[4], dp[4];
        memset(H, 0, sizeof(H));
        memset(gvec, 0, sizeof(gvec));

        const double g0  = p[0];
        const double f0  = exp(p[1]);
        const double z   = exp(p[2]);
        const double tau = (npar == 4) ? (p[3] * 1.0e-3) : 0.0;
        const double eps_fd = 1.0e-6;

        for (int i = 0; i < npts; i++)
        {
            const double w = pts[i].weight;
            if (pts[i].use_coherent)
            {
                double hr0, hi0;
                dmpsf_eval_osc_freq(pts[i].freq_hz, pts[i].texp_s, g0, f0, z, tau, &hr0, &hi0);
                const double er = hr0 - pts[i].h_re;
                const double ei = hi0 - pts[i].h_im;
                double jr[4], ji[4];
                for (int c = 0; c < npar; c++)
                {
                    double pt[4];
                    memcpy(pt, p, sizeof(pt));
                    pt[c] += eps_fd;
                    double hr1, hi1;
                    dmpsf_eval_osc_freq(pts[i].freq_hz, pts[i].texp_s, pt[0], exp(pt[1]),
                                        exp(pt[2]), (npar == 4) ? (pt[3] * 1.0e-3) : 0.0,
                                        &hr1, &hi1);
                    jr[c] = (hr1 - hr0) / eps_fd;
                    ji[c] = (hi1 - hi0) / eps_fd;
                }
                for (int r = 0; r < npar; r++)
                {
                    gvec[r] += w * (jr[r] * er + ji[r] * ei);
                    for (int c = 0; c < npar; c++)
                    {
                        H[r * npar + c] += w * (jr[r] * jr[c] + ji[r] * ji[c]);
                    }
                }
            }
            else
            {
                const double u0   = pts[i].freq_hz / f0;
                const double mag0 = g0 / sqrt((1.0 - u0 * u0) * (1.0 - u0 * u0) +
                                              4.0 * z * z * u0 * u0);
                const double em   = mag0 - pts[i].h_inc;
                double       jm[4] = { 0.0, 0.0, 0.0, 0.0 };
                for (int c = 0; c < 3; c++)
                {
                    double pt[4];
                    memcpy(pt, p, sizeof(pt));
                    pt[c] += eps_fd;
                    const double f1  = exp(pt[1]);
                    const double z1  = exp(pt[2]);
                    const double u1  = pts[i].freq_hz / f1;
                    const double m1  = pt[0] / sqrt((1.0 - u1 * u1) * (1.0 - u1 * u1) +
                                                    4.0 * z1 * z1 * u1 * u1);
                    jm[c] = (m1 - mag0) / eps_fd;
                }
                for (int r = 0; r < npar; r++)
                {
                    gvec[r] += w * jm[r] * em;
                    for (int c = 0; c < npar; c++)
                    {
                        H[r * npar + c] += w * jm[r] * jm[c];
                    }
                }
            }
        }

        double A[16], rhs[4];
        for (int r = 0; r < npar; r++)
        {
            rhs[r] = -gvec[r];
            for (int c = 0; c < npar; c++)
            {
                A[r * npar + c] = H[r * npar + c];
            }
            A[r * npar + r] += lambda * fmax(H[r * npar + r], 1.0e-6);
        }
        if (dmpsf_solve_nxn(npar, A, rhs, dp) != 0)
        {
            lambda *= 10.0;
            continue;
        }

        double p_try[4];
        for (int c = 0; c < npar; c++) p_try[c] = p[c] + dp[c];
        if (p_try[0] < 1.0e-4) p_try[0] = 1.0e-4;
        if (p_try[1] < log(5.0)) p_try[1] = log(5.0);
        if (p_try[1] > log(1.0e5)) p_try[1] = log(1.0e5);
        if (p_try[2] < log(1.0e-3)) p_try[2] = log(1.0e-3);
        if (p_try[2] > log(5.0)) p_try[2] = log(5.0);
        if (npar == 4)
        {
            if (p_try[3] < -2.0) p_try[3] = -2.0;
            if (p_try[3] > 20.0) p_try[3] = 20.0;
        }

        const double g1   = p_try[0];
        const double f1   = exp(p_try[1]);
        const double z1   = exp(p_try[2]);
        const double tau1 = (npar == 4) ? (p_try[3] * 1.0e-3) : 0.0;
        double       sse1 = 0.0;
        for (int i = 0; i < npts; i++)
        {
            const double w = pts[i].weight;
            if (pts[i].use_coherent)
            {
                double hr, hi;
                dmpsf_eval_osc_freq(pts[i].freq_hz, pts[i].texp_s, g1, f1, z1, tau1, &hr, &hi);
                const double er = hr - pts[i].h_re;
                const double ei = hi - pts[i].h_im;
                sse1 += w * (er * er + ei * ei);
            }
            else
            {
                const double u  = pts[i].freq_hz / f1;
                const double m1 = g1 / sqrt((1.0 - u * u) * (1.0 - u * u) + 4.0 * z1 * z1 * u * u);
                const double em = m1 - pts[i].h_inc;
                sse1 += w * em * em;
            }
        }
        if (sse1 < cur_sse)
        {
            const double imp = (cur_sse - sse1) / fmax(cur_sse, 1.0e-18);
            memcpy(p, p_try, sizeof(p));
            cur_sse = sse1;
            lambda  = fmax(lambda * 0.3, 1.0e-9);
            if (imp < 1.0e-10)
            {
                break;
            }
        }
        else
        {
            lambda *= 5.0;
            if (lambda > 1.0e9)
            {
                break;
            }
        }
    }

    /* Compute weighted R^2 */
    double sst = 0.0;
    for (int i = 0; i < npts; i++)
    {
        const double w = pts[i].weight;
        if (pts[i].use_coherent)
        {
            sst += w * (pts[i].h_re * pts[i].h_re + pts[i].h_im * pts[i].h_im);
        }
        else
        {
            sst += w * pts[i].h_inc * pts[i].h_inc;
        }
    }

    const double f0_f = exp(p[1]);
    const double z_f  = exp(p[2]);
    out->f0_hz           = f0_f;
    out->zeta            = z_f;
    out->q_factor        = 0.5 / fmax(z_f, 1.0e-6);
    if (z_f < 0.70710678)
    {
        const double peak = 1.0 / (2.0 * z_f * sqrt(1.0 - z_f * z_f));
        out->peak_db      = 20.0 * log10(fmax(peak, 1.0));
    }
    else
    {
        out->peak_db = 0.0;
    }
    out->dc_gain         = p[0];
    out->tau_us          = (npar == 4) ? (p[3] * 1.0e3) : 0.0;
    out->r2              = 1.0 - cur_sse / fmax(sst, 1.0e-18);
    out->n_pts           = npts;
    out->used_incoherent = (n_inc > 0) ? 1 : 0;
    out->valid           = 1;
    return 0;
}

/* ================================================================
 * 4.  Exact Exposure-Convolved Time-Domain Step Response & Fitter
 * ============================================================= */

/**
 * @brief Exact unit-gain physical 2nd-order step response s_phys(t) for t >= 0.
 */
static inline double dmpsf_osc_step_phys(double t, double f0_hz, double zeta)
{
    if (t <= 0.0)
    {
        return 0.0;
    }
    const double w0 = 2.0 * M_PI * fmax(f0_hz, 1.0e-3);
    if (zeta < 0.9999)
    {
        const double sr = sqrt(1.0 - zeta * zeta);
        const double wd = w0 * sr;
        const double ex = exp(-zeta * w0 * t);
        return 1.0 - ex * (cos(wd * t) + (zeta / sr) * sin(wd * t));
    }
    else if (zeta <= 1.0001)
    {
        const double x = w0 * t;
        return 1.0 - exp(-x) * (1.0 + x);
    }
    else
    {
        const double sr = sqrt(zeta * zeta - 1.0);
        const double r1 = w0 * (zeta - sr);
        const double r2 = w0 * (zeta + sr);
        return 1.0 - (r2 * exp(-r1 * t) - r1 * exp(-r2 * t)) / (r2 - r1);
    }
}

/**
 * @brief Exact antiderivative S_int(t) = int_0^t s_phys(u) du for analytical boxcar exposure.
 */
static inline double dmpsf_osc_step_antideriv(double t, double f0_hz, double zeta)
{
    if (t <= 0.0)
    {
        return 0.0;
    }
    const double w0 = 2.0 * M_PI * fmax(f0_hz, 1.0e-3);
    const double s  = zeta * w0;
    if (zeta < 0.9999)
    {
        const double sr = sqrt(1.0 - zeta * zeta);
        const double wd = w0 * sr;
        const double ex = exp(-s * t);
        return t + (ex / (w0 * w0)) *
                       (2.0 * s * cos(wd * t) + ((s * s - wd * wd) / wd) * sin(wd * t)) -
               (2.0 * s) / (w0 * w0);
    }
    else if (zeta <= 1.0001)
    {
        const double x = w0 * t;
        return t + (exp(-x) * (2.0 + x) - 2.0) / w0;
    }
    else
    {
        const double sr = sqrt(zeta * zeta - 1.0);
        const double r1 = w0 * (zeta - sr);
        const double r2 = w0 * (zeta + sr);
        return t + (r2 * (exp(-r1 * t) - 1.0) / r1 - r1 * (exp(-r2 * t) - 1.0) / r2) / (r2 - r1);
    }
}

/**
 * @brief Exposure-averaged 2nd-order step response over [t - texp_s, t] with causal delay tau_s.
 */
static inline double dmpsf_osc_step_obs(
    double t,
    double texp_s,
    double g0,
    double f0_hz,
    double zeta,
    double tau_s)
{
    if (texp_s <= 1.0e-9)
    {
        return g0 * dmpsf_osc_step_phys(t - tau_s, f0_hz, zeta);
    }
    const double a = dmpsf_osc_step_antideriv(t - tau_s, f0_hz, zeta);
    const double b = dmpsf_osc_step_antideriv(t - texp_s - tau_s, f0_hz, zeta);
    return g0 * (a - b) / texp_s;
}

/**
 * @brief Fit exposure-convolved 2nd-order damped oscillator to time-domain step trace s(t_k).
 */
static inline int dmpsf_fit_osc_step(
    const double         *t_sec,
    const double         *s_obs,
    int                   nt,
    double                texp_s,
    dmpsf_vib_mode_fit_t *out)
{
    memset(out, 0, sizeof(*out));
    if (nt < 6)
    {
        return -1;
    }
    const double t_span = t_sec[nt - 1] - t_sec[0];
    const double dt     = (nt > 1) ? ((t_sec[nt - 1] - t_sec[0]) / (double) (nt - 1)) : 1.0e-4;
    const double f_lo   = fmax(1.0 / fmax(t_span, 1.0e-3), 30.0);
    const double f_hi   = fmin(0.45 / fmax(dt, 1.0e-6), 8000.0);

    /* Coarse grid over (f0, zeta, tau) with exact linear g0 */
    const int n_f0 = 36, n_z = 10, n_tau = 9;
    const double lf0 = log(f_lo), lf1 = log(fmax(f_hi, f_lo * 2.0));
    const double lz0 = log(0.01), lz1 = log(1.2);
    const double tau_hi = fmin(0.25 * t_span, 2.5e-3);

    double best_sse = 1.0e300;
    double best_g0 = 1.0, best_f0 = 500.0, best_z = 0.1, best_tau = 0.0;
    for (int jf = 0; jf < n_f0; jf++)
    {
        const double f0 = exp(lf0 + (lf1 - lf0) * (double) jf / (double) (n_f0 - 1));
        for (int jz = 0; jz < n_z; jz++)
        {
            const double z = exp(lz0 + (lz1 - lz0) * (double) jz / (double) (n_z - 1));
            for (int jt = 0; jt < n_tau; jt++)
            {
                const double tau = tau_hi * (double) jt / (double) (n_tau - 1);
                double       num = 0.0, den = 0.0;
                for (int k = 0; k < nt; k++)
                {
                    const double y = dmpsf_osc_step_obs(t_sec[k], texp_s, 1.0, f0, z, tau);
                    num += y * s_obs[k];
                    den += y * y;
                }
                const double g0 = (den > 1.0e-18) ? (num / den) : 1.0;
                double       sse = 0.0;
                for (int k = 0; k < nt; k++)
                {
                    const double e = dmpsf_osc_step_obs(t_sec[k], texp_s, g0, f0, z, tau) - s_obs[k];
                    sse += e * e;
                }
                if (sse < best_sse)
                {
                    best_sse = sse;
                    best_g0  = g0;
                    best_f0  = f0;
                    best_z   = z;
                    best_tau = tau;
                }
            }
        }
    }

    /* Levenberg-Marquardt polish on [g0, log(f0), log(zeta), tau*1e3] */
    double p[4]    = { best_g0, log(best_f0), log(best_z), best_tau * 1.0e3 };
    double cur_sse = best_sse;
    double lambda  = 1.0e-3;
    const double eps = 1.0e-6;

    for (int it = 0; it < 60; it++)
    {
        double H[16], gvec[4], dp[4];
        memset(H, 0, sizeof(H));
        memset(gvec, 0, sizeof(gvec));
        const double g0  = p[0];
        const double f0  = exp(p[1]);
        const double z   = exp(p[2]);
        const double tau = p[3] * 1.0e-3;

        for (int k = 0; k < nt; k++)
        {
            const double y0 = dmpsf_osc_step_obs(t_sec[k], texp_s, g0, f0, z, tau);
            const double e  = y0 - s_obs[k];
            double       j[4];
            for (int c = 0; c < 4; c++)
            {
                double pt[4];
                memcpy(pt, p, sizeof(pt));
                pt[c] += eps;
                const double y1 = dmpsf_osc_step_obs(t_sec[k], texp_s, pt[0], exp(pt[1]),
                                                     exp(pt[2]), pt[3] * 1.0e-3);
                j[c] = (y1 - y0) / eps;
            }
            for (int r = 0; r < 4; r++)
            {
                gvec[r] += j[r] * e;
                for (int c = 0; c < 4; c++) H[r * 4 + c] += j[r] * j[c];
            }
        }

        double A[16], rhs[4];
        for (int r = 0; r < 4; r++)
        {
            rhs[r] = -gvec[r];
            for (int c = 0; c < 4; c++) A[r * 4 + c] = H[r * 4 + c];
            A[r * 4 + r] += lambda * fmax(H[r * 4 + r], 1.0e-6);
        }
        if (dmpsf_solve_nxn(4, A, rhs, dp) != 0)
        {
            lambda *= 10.0;
            continue;
        }
        double pt[4];
        for (int c = 0; c < 4; c++) pt[c] = p[c] + dp[c];
        if (pt[1] < log(5.0)) pt[1] = log(5.0);
        if (pt[1] > log(5.0e4)) pt[1] = log(5.0e4);
        if (pt[2] < log(1.0e-3)) pt[2] = log(1.0e-3);
        if (pt[2] > log(5.0)) pt[2] = log(5.0);
        if (pt[3] < -1.0) pt[3] = -1.0;
        if (pt[3] > 20.0) pt[3] = 20.0;

        double sse1 = 0.0;
        for (int k = 0; k < nt; k++)
        {
            const double e = dmpsf_osc_step_obs(t_sec[k], texp_s, pt[0], exp(pt[1]),
                                                exp(pt[2]), pt[3] * 1.0e-3) - s_obs[k];
            sse1 += e * e;
        }
        if (sse1 < cur_sse)
        {
            const double imp = (cur_sse - sse1) / fmax(cur_sse, 1.0e-18);
            memcpy(p, pt, sizeof(p));
            cur_sse = sse1;
            lambda  = fmax(lambda * 0.3, 1.0e-9);
            if (imp < 1.0e-10) break;
        }
        else
        {
            lambda *= 5.0;
            if (lambda > 1.0e9) break;
        }
    }

    double sst = 0.0, smean = 0.0;
    for (int k = 0; k < nt; k++) smean += s_obs[k];
    smean /= (double) nt;
    for (int k = 0; k < nt; k++) sst += (s_obs[k] - smean) * (s_obs[k] - smean);

    const double f0_f = exp(p[1]);
    const double z_f  = exp(p[2]);
    out->f0_hz    = f0_f;
    out->zeta     = z_f;
    out->q_factor = 0.5 / fmax(z_f, 1.0e-6);
    out->peak_db  = (z_f < 0.70710678)
                        ? (20.0 * log10(fmax(1.0 / (2.0 * z_f * sqrt(1.0 - z_f * z_f)), 1.0)))
                        : 0.0;
    out->dc_gain  = p[0];
    out->tau_us   = p[3] * 1.0e3;
    out->r2       = 1.0 - cur_sse / fmax(sst, 1.0e-18);
    out->n_pts    = nt;
    out->valid    = 1;
    return 0;
}

/* ================================================================
 * 5.  Exact Nonnegative Thin-Plate Dispersion Fitter
 * ============================================================= */

/**
 * @brief Fit thin-plate PDE dispersion (f0, c_m, beta, gamma_0, gamma_2) from modal fits.
 *
 * Matches cacaosim_dm_engine.c exactly:
 *   omega_n^2(k) = (2*pi*f0)^2 + (c_m / p)^2 * lam + (beta / p^2)^2 * lam^2
 *   zeta*omega_n = gamma_0 + gamma_2 * lam
 * where lam = 4*sin^2(pi*fx) + 4*sin^2(pi*fy) and p = act_pitch_mm * 1e-3 [m].
 */
static inline int dmpsf_fit_plate_dispersion(
    const dmpsf_vib_mode_fit_t *fits,
    int                         nfits,
    double                      act_pitch_mm,
    dmpsf_plate_disp_t         *out)
{
    memset(out, 0, sizeof(*out));
    out->act_pitch_mm = (act_pitch_mm > 1.0e-4) ? act_pitch_mm : 1.5;

    double lam[DMPSF_VIB_MAX_MODES];
    double y_w2[DMPSF_VIB_MAX_MODES];
    double y_dm[DMPSF_VIB_MAX_MODES];
    double wt[DMPSF_VIB_MAX_MODES];
    int    n = 0;

    for (int i = 0; i < nfits && n < DMPSF_VIB_MAX_MODES; i++)
    {
        if (!fits[i].valid || fits[i].f0_hz <= 1.0 || fits[i].r2 < 0.25)
        {
            continue;
        }
        /* Require spatial-frequency tagged mode (or DC piston with fx=fy=0 explicitly) */
        const double l_val = fits[i].k_lap;
        if (l_val < 0.0)
        {
            continue;
        }
        const double w0 = 2.0 * M_PI * fits[i].f0_hz;
        lam[n]  = l_val;
        y_w2[n] = w0 * w0;
        y_dm[n] = fits[i].zeta * w0;
        wt[n]   = fmax(fits[i].r2, 0.1);
        n++;
    }
    if (n < 3)
    {
        return -1;
    }

    /* Check distinct lambda spread */
    double lmin = lam[0], lmax = lam[0];
    for (int i = 1; i < n; i++)
    {
        if (lam[i] < lmin) lmin = lam[i];
        if (lam[i] > lmax) lmax = lam[i];
    }
    if (lmax - lmin < 0.15)
    {
        return -2;
    }

    /* Exact 3-variable active-set NNLS for y_w2 = a0 + a1*lam + a2*lam^2, a_j >= 0 */
    double best_a[3]   = { 0.0, 0.0, 0.0 };
    double best_sse_w2 = 1.0e300;
    for (int mask = 1; mask < 8; mask++)
    {
        int    idx[3], k = 0;
        for (int j = 0; j < 3; j++)
        {
            if (mask & (1 << j)) idx[k++] = j;
        }
        double A[9], b[3], x[3];
        memset(A, 0, sizeof(A));
        memset(b, 0, sizeof(b));
        for (int i = 0; i < n; i++)
        {
            const double phi[3] = { 1.0, lam[i], lam[i] * lam[i] };
            for (int r = 0; r < k; r++)
            {
                b[r] += wt[i] * phi[idx[r]] * y_w2[i];
                for (int c = 0; c < k; c++)
                {
                    A[r * k + c] += wt[i] * phi[idx[r]] * phi[idx[c]];
                }
            }
        }
        if (dmpsf_solve_nxn(k, A, b, x) != 0)
        {
            continue;
        }
        int    ok = 1;
        double a[3] = { 0.0, 0.0, 0.0 };
        for (int r = 0; r < k; r++)
        {
            if (x[r] < 0.0) ok = 0;
            a[idx[r]] = x[r];
        }
        if (!ok) continue;
        double sse = 0.0;
        for (int i = 0; i < n; i++)
        {
            const double pred = a[0] + a[1] * lam[i] + a[2] * lam[i] * lam[i];
            const double e    = pred - y_w2[i];
            sse += wt[i] * e * e;
        }
        if (sse < best_sse_w2)
        {
            best_sse_w2 = sse;
            memcpy(best_a, a, sizeof(best_a));
        }
    }

    /* Exact 2-variable NNLS for y_dm = g0 + g2*lam, g_j >= 0 */
    double best_g[2]   = { 0.0, 0.0 };
    double best_sse_dm = 1.0e300;
    for (int mask = 1; mask < 4; mask++)
    {
        int idx[2], k = 0;
        for (int j = 0; j < 2; j++)
        {
            if (mask & (1 << j)) idx[k++] = j;
        }
        double A[4], b[2], x[2];
        memset(A, 0, sizeof(A));
        memset(b, 0, sizeof(b));
        for (int i = 0; i < n; i++)
        {
            const double phi[2] = { 1.0, lam[i] };
            for (int r = 0; r < k; r++)
            {
                b[r] += wt[i] * phi[idx[r]] * y_dm[i];
                for (int c = 0; c < k; c++)
                {
                    A[r * k + c] += wt[i] * phi[idx[r]] * phi[idx[c]];
                }
            }
        }
        if (dmpsf_solve_nxn(k, A, b, x) != 0) continue;
        int    ok = 1;
        double g[2] = { 0.0, 0.0 };
        for (int r = 0; r < k; r++)
        {
            if (x[r] < 0.0) ok = 0;
            g[idx[r]] = x[r];
        }
        if (!ok) continue;
        double sse = 0.0;
        for (int i = 0; i < n; i++)
        {
            const double e = (g[0] + g[1] * lam[i]) - y_dm[i];
            sse += wt[i] * e * e;
        }
        if (sse < best_sse_dm)
        {
            best_sse_dm = sse;
            memcpy(best_g, g, sizeof(best_g));
        }
    }

    /* R^2 metrics */
    double sw = 0.0, mw = 0.0, md = 0.0;
    for (int i = 0; i < n; i++)
    {
        sw += wt[i];
        mw += wt[i] * y_w2[i];
        md += wt[i] * y_dm[i];
    }
    mw /= fmax(sw, 1.0e-18);
    md /= fmax(sw, 1.0e-18);
    double sst_w = 0.0, sst_d = 0.0;
    for (int i = 0; i < n; i++)
    {
        sst_w += wt[i] * (y_w2[i] - mw) * (y_w2[i] - mw);
        sst_d += wt[i] * (y_dm[i] - md) * (y_dm[i] - md);
    }

    const double p_m     = out->act_pitch_mm * 1.0e-3;
    out->f0_hz           = sqrt(fmax(best_a[0], 0.0)) / (2.0 * M_PI);
    out->wave_c_ms       = p_m * sqrt(fmax(best_a[1], 0.0));
    out->bend_beta_m2s   = (p_m * p_m) * sqrt(fmax(best_a[2], 0.0));
    out->damp_g0         = best_g[0];
    out->damp_g2         = best_g[1];
    out->r2_w2           = 1.0 - best_sse_w2 / fmax(sst_w, 1.0e-18);
    out->r2_damp         = 1.0 - best_sse_dm / fmax(sst_d, 1.0e-18);
    out->n_modes_used    = n;
    out->valid           = 1;
    return 0;
}

/* ================================================================
 * 6.  CACAO-Compatible resp3D.fits FITS I/O
 * ============================================================= */

typedef struct
{
    double   wfsfreq;
    double   wfsdt;
    uint32_t nbsubfr;
    double   dt_sec;
    uint32_t q0_bin;
    uint32_t nbrespfr;
    uint32_t nbprefr;
    double   ampl;
    uint32_t n_out;
    uint32_t n_in;
    uint32_t n_t;
    uint32_t dmx;
    uint32_t dmy;
    uint32_t wfsx;
    uint32_t wfsy;
} dmpsf_resp3d_hdr_t;

static inline int dmpsf_read_resp3d_fits(
    const char         *path,
    float             **out_data,
    dmpsf_resp3d_hdr_t *hdr)
{
    memset(hdr, 0, sizeof(*hdr));
    fitsfile *fptr   = NULL;
    int       status = 0;
    int       naxis  = 0;
    long      naxes[3] = { 1, 1, 1 };

    if (fits_open_file(&fptr, path, READONLY, &status) != 0)
    {
        return -1;
    }
    if (fits_get_img_dim(fptr, &naxis, &status) != 0 || naxis != 3)
    {
        fits_close_file(fptr, &status);
        return -2;
    }
    if (fits_get_img_size(fptr, 3, naxes, &status) != 0)
    {
        fits_close_file(fptr, &status);
        return -3;
    }

    int  kst = 0;
    long lv  = 0;
    hdr->n_out = (uint32_t) naxes[0];
    hdr->n_in  = (uint32_t) naxes[1];
    hdr->n_t   = (uint32_t) naxes[2];

    kst = 0; (void) fits_read_key(fptr, TDOUBLE, "WFSFREQ", &hdr->wfsfreq, NULL, &kst);
    kst = 0; (void) fits_read_key(fptr, TDOUBLE, "WFSDT", &hdr->wfsdt, NULL, &kst);
    kst = 0; if (fits_read_key(fptr, TLONG, "NBSUBFR", &lv, NULL, &kst) == 0) hdr->nbsubfr = (uint32_t) lv;
    kst = 0; (void) fits_read_key(fptr, TDOUBLE, "DT_SEC", &hdr->dt_sec, NULL, &kst);
    kst = 0; if (fits_read_key(fptr, TLONG, "Q0_BIN", &lv, NULL, &kst) == 0) hdr->q0_bin = (uint32_t) lv;
    kst = 0; if (fits_read_key(fptr, TLONG, "NBRESPFR", &lv, NULL, &kst) == 0) hdr->nbrespfr = (uint32_t) lv;
    kst = 0; if (fits_read_key(fptr, TLONG, "NBPREFR", &lv, NULL, &kst) == 0) hdr->nbprefr = (uint32_t) lv;
    kst = 0; (void) fits_read_key(fptr, TDOUBLE, "AMPL", &hdr->ampl, NULL, &kst);
    kst = 0; if (fits_read_key(fptr, TLONG, "DMSIZEX", &lv, NULL, &kst) == 0) hdr->dmx = (uint32_t) lv;
    kst = 0; if (fits_read_key(fptr, TLONG, "DMSIZEY", &lv, NULL, &kst) == 0) hdr->dmy = (uint32_t) lv;
    kst = 0; if (fits_read_key(fptr, TLONG, "WFSSIZEX", &lv, NULL, &kst) == 0) hdr->wfsx = (uint32_t) lv;
    kst = 0; if (fits_read_key(fptr, TLONG, "WFSSIZEY", &lv, NULL, &kst) == 0) hdr->wfsy = (uint32_t) lv;

    if (hdr->dt_sec <= 0.0 && hdr->wfsdt > 0.0 && hdr->nbsubfr >= 1u)
    {
        hdr->dt_sec = hdr->wfsdt / (double) hdr->nbsubfr;
    }

    const size_t nelem = (size_t) naxes[0] * (size_t) naxes[1] * (size_t) naxes[2];
    float       *buf   = (float *) malloc(nelem * sizeof(float));
    if (!buf)
    {
        fits_close_file(fptr, &status);
        return -4;
    }
    int anynul = 0;
    fits_read_img(fptr, TFLOAT, 1, (LONGLONG) nelem, NULL, buf, &anynul, &status);
    fits_close_file(fptr, &status);
    if (status != 0)
    {
        free(buf);
        return -5;
    }
    *out_data = buf;
    return 0;
}

/**
 * @brief Write CACAO-compatible 3D step response FITS [N_out, N_in, N_t] with timing keywords.
 *
 * Directly consumable by cacao-fpsexec-cacaocc-compdmpreshaper.
 */
static inline int dmpsf_write_resp3d_fits(
    const char               *path,
    const float              *data,
    const dmpsf_resp3d_hdr_t *hdr)
{
    char tmp_path[DMPSF_PATH_MAX];
    char bang_path[DMPSF_PATH_MAX + 2];
    snprintf(tmp_path, sizeof(tmp_path), "%s.%d.tmp", path, (int) getpid());
    snprintf(bang_path, sizeof(bang_path), "!%s", tmp_path);

    fitsfile *fptr   = NULL;
    int       status = 0;
    long      ax[3]  = { (long) hdr->n_out, (long) hdr->n_in, (long) hdr->n_t };
    LONGLONG  nelem  = (LONGLONG) ax[0] * (LONGLONG) ax[1] * (LONGLONG) ax[2];

    if (fits_create_file(&fptr, bang_path, &status) != 0)
    {
        return -1;
    }
    fits_create_img(fptr, FLOAT_IMG, 3, ax, &status);

    double dval;
    long   lval;
    dval = hdr->wfsfreq;
    fits_update_key(fptr, TDOUBLE, "WFSFREQ", &dval, "Effective sensor/synthesis rate [Hz]", &status);
    dval = hdr->wfsdt;
    fits_update_key(fptr, TDOUBLE, "WFSDT", &dval, "Exposure window width [s] (0 = deconvolved)", &status);
    lval = (long) ((hdr->nbsubfr >= 1u) ? hdr->nbsubfr : 1u);
    fits_update_key(fptr, TLONG, "NBSUBFR", &lval, "Sub-frame phase bins per frame", &status);
    dval = hdr->dt_sec;
    fits_update_key(fptr, TDOUBLE, "DT_SEC", &dval, "Time-bin width [s]", &status);
    lval = (long) hdr->q0_bin;
    fits_update_key(fptr, TLONG, "Q0_BIN", &lval, "Zero-lag step bin index", &status);
    lval = (long) hdr->nbrespfr;
    fits_update_key(fptr, TLONG, "NBRESPFR", &lval, "Post-poke response frames", &status);
    lval = (long) hdr->nbprefr;
    fits_update_key(fptr, TLONG, "NBPREFR", &lval, "Pre-poke baseline frames", &status);
    dval = (hdr->ampl > 0.0) ? hdr->ampl : 1.0;
    fits_update_key(fptr, TDOUBLE, "AMPL", &dval, "Nominal poke amplitude", &status);
    lval = (long) hdr->n_out;
    fits_update_key(fptr, TLONG, "NBOUT", &lval, "Output axis size (DM actuators)", &status);
    lval = (long) hdr->n_in;
    fits_update_key(fptr, TLONG, "NBIN", &lval, "Input axis size (poked modes)", &status);
    lval = (long) hdr->n_t;
    fits_update_key(fptr, TLONG, "NBT", &lval, "Time axis size (bins)", &status);
    lval = (long) hdr->dmx;
    fits_update_key(fptr, TLONG, "DMSIZEX", &lval, "DM X size", &status);
    lval = (long) hdr->dmy;
    fits_update_key(fptr, TLONG, "DMSIZEY", &lval, "DM Y size", &status);
    lval = (long) hdr->wfsx;
    fits_update_key(fptr, TLONG, "WFSSIZEX", &lval, "Original camera X size", &status);
    lval = (long) hdr->wfsy;
    fits_update_key(fptr, TLONG, "WFSSIZEY", &lval, "Original camera Y size", &status);

    fits_write_img(fptr, TFLOAT, 1, nelem, (void *) data, &status);
    fits_close_file(fptr, &status);
    if (status != 0)
    {
        remove(tmp_path);
        return -2;
    }
    if (rename(tmp_path, path) != 0)
    {
        remove(tmp_path);
        return -3;
    }
    return 0;
}

#ifdef __cplusplus
}
#endif

#endif /* DMPSF_STROB_H */
