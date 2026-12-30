// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    dmpsf_strob.h
 * @brief   Phase-2 stroboscopic DM vibration physics, optical Jacobian inversion, modal/dispersion
 *          fitting, and CACAO resp3D.fits export
 *
 * Internal API header backed by:
 *   - dmpsf_strob_jac.c : beat snapping, timing/jitter estimation, MFT Jacobian & incoherent inversion
 *   - dmpsf_strob_fit.c : exposure-aware freq/step oscillator fitters & thin-plate NNLS dispersion
 *   - dmpsf_strob_io.c  : CACAO-compatible resp3D.fits reader/writer
 */

#ifndef DMPSF_STROB_H
#define DMPSF_STROB_H

#include <math.h>
#include <stdint.h>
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
    double  h_inc;        /* Incoherent |H(f)| estimate (valid when has_inc != 0) */
    double  texp_s;       /* Camera exposure time [s] */
    double  weight;       /* Positive fit weight */
    int32_t use_coherent; /* 1 = use complex (h_re, h_im) * sinc(f*texp); 0 = use h_inc */
} dmpsf_freq_pt_t;

/**
 * @brief Calibrated optical Jacobian and sensitivity bundle at a fixed static bias u_bias.
 */
typedef struct
{
    uint32_t  nact;
    uint32_t  npix_c;
    uint32_t  nmodes;
    double    flux_ref;
    double    bg_ref;
    double   *pix_w;      /* [npix_c] Poisson/RON inverse-variance pixel weights */
    double   *J_mod;      /* [nmodes * npix_c] row-major: mode m -> npix_c */
    double   *Q_mod;      /* [nmodes * npix_c] 2nd-order sensitivity 0.5 * d^2I/da^2 */
    double   *J_mod_pinv; /* [nmodes * npix_c] weighted pseudoinverse applied to (I - I_ref) */
    double   *j_norm2;    /* [nmodes] <j_m, j_m>_W */
    double   *q_norm2;    /* [nmodes] <q_m, q_m>_W */

    /* Optional illuminated-actuator 2D Jacobian for full-surface spatial reconstruction */
    uint32_t  n_illum;
    uint32_t *illum_idx;  /* [n_illum] actuator index in [0..nact-1] */
    double   *J_act_pinv; /* [n_illum * npix_c] */
} dmpsf_strob_jac_t;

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

/* Beat snapping, timing helpers & analytical MFT Jacobian (dmpsf_strob_jac.c) */
double dmpsf_snap_beat_freq(
    double   f_req,
    double   cam_hz,
    uint32_t nwin_fr,
    double  *out_f_beat);

uint32_t dmpsf_compute_settle_frames(
    double   cam_hz,
    uint32_t settle_fr_min,
    double   settle_ms);

uint32_t dmpsf_compute_nwin_frames(double cam_hz, uint32_t nwin_req);

int dmpsf_estimate_ts_rate_jitter(
    const uint64_t *cnt,
    const double   *ts_s,
    int             n,
    double         *out_hz,
    double         *out_jitter_s);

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
    dmpsf_strob_jac_t     *jac);

double dmpsf_strob_invert_incoherent(
    const dmpsf_model_t     *m,
    const dmpsf_stencil_t   *st,
    dmpsf_mft_ws_t          *ws,
    const dmpsf_strob_jac_t *jac,
    const float             *u_bias,
    const float             *v_mode,
    uint32_t                 mode_idx,
    double                   amp_drive,
    const float             *dI_inc);

/* Exposure-aware oscillator & thin-plate dispersion fitters (dmpsf_strob_fit.c) */
int dmpsf_fit_osc_freq(
    const dmpsf_freq_pt_t *pts,
    int                    npts,
    dmpsf_vib_mode_fit_t  *out);

double dmpsf_osc_step_phys(double t, double f0_hz, double zeta);

int dmpsf_fit_osc_step(
    const double         *t_sec,
    const double         *s_obs,
    int                   nt,
    double                texp_s,
    dmpsf_vib_mode_fit_t *out);

int dmpsf_fit_plate_dispersion(
    const dmpsf_vib_mode_fit_t *fits,
    int                         nfits,
    double                      act_pitch_mm,
    dmpsf_plate_disp_t         *out);

/* CACAO-compatible resp3D.fits I/O (dmpsf_strob_io.c) */
int dmpsf_read_resp3d_fits(
    const char         *path,
    float             **out_data,
    dmpsf_resp3d_hdr_t *hdr);

int dmpsf_write_resp3d_fits(
    const char               *path,
    const float              *data,
    const dmpsf_resp3d_hdr_t *hdr);

#ifdef __cplusplus
}
#endif

#endif /* DMPSF_STROB_H */
