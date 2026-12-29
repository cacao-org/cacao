// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    dmpsf_types.h
 * @brief   Internal core data structures for oversampled DM-to-PSF modeling and calibration
 *
 * Conventions:
 *   - All 2D images are row-major: index = iy * nx + ix (FITS NAXIS1 = nx, NAXIS2 = ny).
 *   - DM actuator coordinates are centered in actuator-pitch units:
 *       x_act(ix) = ix - 0.5 * (dmx - 1),   y_act(iy) = iy - 0.5 * (dmy - 1).
 *   - Focal-plane mapping from DM spatial frequency f_dm [cycles/actuator] to camera ROI
 *     pixels s = (p, q):
 *       s = s0 + M * f_dm,   M = [[M00, M01], [M10, M11]] (row-major M[4]).
 *   - Optical OPD [um] from DM command u:
 *       OPD(r) = opd0(r) + sum_m g_m * Phi_nl(u_m) * h_IF(r - r_m),
 *       Phi_nl(u) = u + k_nl * u * |u|,
 *       phi(r, lambda) = dm_sign * (2*pi / lambda) * OPD(r).
 *   - Influence function h_IF(dr) is normalized to unit continuous 2D integral:
 *       iint h_IF(dr) d^2 r = 1.
 *     Hence g_m is the piston/DC optical OPD gain [um OPD / cmd], and single-actuator peak
 *     optical gain is g_m * h_IF(0).
 */

#ifndef DMPSF_TYPES_H
#define DMPSF_TYPES_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DMPSF_MAX_LAMBDA   16
#define DMPSF_STENCIL_RAD  3       /* 6x6 = 36 nearest actuators covering +-3 pitches */
#define DMPSF_STENCIL_SIDE (2 * DMPSF_STENCIL_RAD)
#define DMPSF_STENCIL_TAPS (DMPSF_STENCIL_SIDE * DMPSF_STENCIL_SIDE)
#define DMPSF_BIHARM_NLUT  1024
#define DMPSF_BIHARM_RMAX  4.5     /* [actuator pitches] */
#define DMPSF_NP_GRID      25      /* 25x25 B-spline non-parametric IF grid covering +-3 pitches */
#define DMPSF_NP_HALF      12
#define DMPSF_NP_DELTA     0.25    /* [actuator pitches per spline knot] */
#define DMPSF_NP_NWEIGHTS  (DMPSF_NP_GRID * DMPSF_NP_GRID)

/* Actuator status bitmask flags (act_mask.fits, uint8) */
#define DMPSF_ACT_ILLUM    0x01u
#define DMPSF_ACT_VALID    0x02u
#define DMPSF_ACT_DEAD     0x04u
#define DMPSF_ACT_ANOM     0x08u

/* Telemetry probe type tags (matches frame_meta) */
typedef enum
{
    DMPSF_PROBE_UNKNOWN  = 0,
    DMPSF_PROBE_REF      = 1,
    DMPSF_PROBE_TIPTILT  = 2,
    DMPSF_PROBE_SINE     = 3,
    DMPSF_PROBE_DEFOCUS  = 4,
    DMPSF_PROBE_SPARSE   = 5,
    DMPSF_PROBE_HADAMARD = 6
} dmpsf_probe_type_t;

/* Influence function model selector */
typedef enum
{
    DMPSF_IF_ANISO_GAUSS = 0, /* Rotated anisotropic 2D Gaussian (sig_x, sig_y, theta) */
    DMPSF_IF_SUPER_GAUSS = 1, /* Anisotropic super-Gaussian (sig_x, sig_y, theta, beta) */
    DMPSF_IF_BIHARMONIC  = 2, /* Biharmonic thin-plate (1 + k2 q^2 + k4 q^4)^-1 exp(-sig_g^2 q^2/2) */
    DMPSF_IF_NONPARAM    = 3  /* Regularized 2D cubic B-spline kernel on 25x25 grid */
} dmpsf_if_model_t;

/**
 * @brief Influence function parameters and precomputed lookup table (biharmonic / non-parametric).
 */
typedef struct
{
    int32_t model;     /* dmpsf_if_model_t */

    /* Gaussian / Super-Gaussian parameters (units: actuator pitches, radians) */
    double  sig_x;     /* Principal-axis sigma X (> 0.15) */
    double  sig_y;     /* Principal-axis sigma Y (> 0.15) */
    double  theta;     /* Principal-axis rotation angle [rad] */
    double  beta;      /* Super-Gaussian exponent in [1.0, 4.0] (2.0 = Gaussian) */

    /* Biharmonic thin-plate parameters */
    double  k2;        /* Membrane/Laplacian coefficient k2 >= 0 */
    double  k4;        /* Bending/biharmonic coefficient k4 >= 0 */
    double  sig_g;     /* High-q Gaussian taper sigma [pitches] (> 0.05) */

    /* Non-parametric 2D cubic B-spline control weights [DMPSF_NP_NWEIGHTS] */
    double  np_c[DMPSF_NP_NWEIGHTS];
    double  np_sum;    /* Cached sum(np_c) for exact unit-integral normalization */

    /* Cached radial LUT for DMPSF_IF_BIHARMONIC */
    int32_t biharm_valid;
    double  biharm_k2_cached;
    double  biharm_k4_cached;
    double  biharm_sg_cached;
    double  lut_h[DMPSF_BIHARM_NLUT];
    double  lut_dh_dr[DMPSF_BIHARM_NLUT];
    double  lut_dh_dk2[DMPSF_BIHARM_NLUT];
    double  lut_dh_dk4[DMPSF_BIHARM_NLUT];
    double  lut_dh_dsg[DMPSF_BIHARM_NLUT];
} dmpsf_if_params_t;

/**
 * @brief Complete physical optical model state for DM-to-PSF forward/adjoint computation.
 */
typedef struct
{
    /* Dimensions */
    uint32_t dmx;          /* DM actuator count along X */
    uint32_t dmy;          /* DM actuator count along Y */
    uint32_t nact;         /* dmx * dmy */
    uint32_t np;           /* Oversampled pupil WF grid dimension (np x np) */
    uint32_t os_per_act;   /* WF pixels per actuator pitch (>= 4) */
    uint32_t camx;         /* Focal-plane camera ROI width [pixels] */
    uint32_t camy;         /* Focal-plane camera ROI height [pixels] */

    /* Optical / wavelength setup */
    double   lambda_um;    /* Effective camera wavelength [um] */
    double   bw_frac;      /* Fractional spectral bandwidth dlambda / lambda (0 = mono) */
    uint32_t nlambda;      /* Spectral quadrature channels in [1..DMPSF_MAX_LAMBDA] */
    double   lam_c[DMPSF_MAX_LAMBDA]; /* Channel wavelengths [um] */
    double   lam_w[DMPSF_MAX_LAMBDA]; /* Channel weights (sum = 1) */
    double   refl_factor;  /* OPD / mechanical-stroke ratio (default 2.0) */
    double   dm_sign;      /* Phase sign: -1.0 (reflective default) or +1.0 */

    /* Geometry parameters */
    double   s0_x;         /* PSF optical axis center X in ROI [cam px] */
    double   s0_y;         /* PSF optical axis center Y in ROI [cam px] */
    double   M[4];         /* 2x2 affine Jacobian [M00, M01, M10, M11] [cam px / (cyc/act)] */
    double   rc_x;         /* DM center coordinate at pupil grid center X [act] */
    double   rc_y;         /* DM center coordinate at pupil grid center Y [act] */
    double   eta0;         /* Fixed MFT spatial sampling factor [1 / cam px] */

    /* DM nonlinearity (optional electrostrictive quadratic term) */
    double   k_nl;         /* Phi_nl(u) = u + k_nl * u * |u| */

    /* Influence function */
    dmpsf_if_params_t ifp;

    /* Heap-allocated arrays (owned by dmpsf_model_t) */
    double  *pup_amp;      /* [np * np] pupil amplitude A(q) */
    double  *opd0;         /* [np * np] static NCPA OPD [um] */
    double  *act_gain;     /* [nact] per-actuator optical OPD gain [um OPD / cmd] */
    double  *act_gain_err; /* [nact] Cramér-Rao 1-sigma gain uncertainty [um OPD / cmd] */
    uint8_t *act_mask;     /* [nact] actuator status flags */
} dmpsf_model_t;

/**
 * @brief Gradient accumulator matching every differentiable parameter in dmpsf_model_t.
 */
typedef struct
{
    double  d_s0_x;
    double  d_s0_y;
    double  d_M[4];
    double  d_rc_x;
    double  d_rc_y;
    double  d_k_nl;

    /* Influence function gradients */
    double  d_sig_x;
    double  d_sig_y;
    double  d_theta;
    double  d_beta;
    double  d_k2;
    double  d_k4;
    double  d_sig_g;
    double  d_np_c[DMPSF_NP_NWEIGHTS];

    /* Dense array gradients (caller-allocated or owned by dmpsf_grad_t) */
    double *d_pup_amp;     /* [np * np] */
    double *d_opd0;        /* [np * np] */
    double *d_act_gain;    /* [nact] */
} dmpsf_grad_t;

/**
 * @brief Precomputed 6x6 gather stencil and derivatives for all oversampled pupil pixels.
 *
 * Stored in Structure-of-Arrays (or compact tap blocks) for zero-allocation forward & adjoint
 * passes across all telemetry frames. Rebuilt only when (M, rc, ifp) changes.
 */
typedef struct
{
    uint32_t np;
    uint32_t npix_p;       /* np * np */
    int32_t *idx;          /* [npix_p * DMPSF_STENCIL_TAPS] actuator index (-1 if OOB) */
    double  *w;            /* [npix_p * DMPSF_STENCIL_TAPS] h_IF */
    double  *dw_dx;        /* [npix_p * DMPSF_STENCIL_TAPS] dh_IF / d(x_dm) */
    double  *dw_dy;        /* [npix_p * DMPSF_STENCIL_TAPS] dh_IF / d(y_dm) */
    double  *dx_tap;       /* [npix_p * DMPSF_STENCIL_TAPS] x_dm - x_act (for IF param grads) */
    double  *dy_tap;       /* [npix_p * DMPSF_STENCIL_TAPS] y_dm - y_act */
} dmpsf_stencil_t;

/**
 * @brief Reusable complex MFT workspace (zero heap allocations inside forward/adjoint loops).
 *
 * Complex arrays use interleaved double [re, im] layout compatible with CBLAS cblas_zgemm.
 */
typedef struct
{
    uint32_t np;
    uint32_t camx;
    uint32_t camy;
    uint32_t nlambda;

    /* Cached U_c [nlambda][camy * np * 2] and V_c [nlambda][np * camx * 2] */
    double  *U_c;
    double  *V_c;
    double   cached_s0_x;
    double   cached_s0_y;
    double   cached_eta0;
    int32_t  uv_valid;

    /* Per-frame scratch buffers */
    double  *dm_opd;       /* [np * np] DM OPD */
    double  *tot_opd;      /* [np * np] opd0 + dm_opd */
    double  *epup_c;       /* [nlambda * np * np * 2] complex pupil field per channel */
    double  *ecam_c;       /* [nlambda * camy * camx * 2] complex focal field per channel */
    double  *tmp_fwd;      /* [camy * np * 2] intermediate U_c * E_pup */
    double  *gcam;         /* [camy * camx * 2] focal-plane adjoint residual */
    double  *tmp_adj;      /* [np * camx * 2] intermediate U_c^H * G_cam */
    double  *gpup;         /* [np * np * 2] pupil-plane adjoint field */
    double  *g_opd;        /* [np * np] dL / d(OPD) */
    double  *u_eff;        /* [nact] Phi_nl(u) */
    double  *du_eff_dknl;  /* [nact] u * |u| */
    double  *gu_eff;       /* [nact] g_m * Phi_nl(u_m) */
} dmpsf_mft_ws_t;

#ifdef __cplusplus
}
#endif

#endif /* DMPSF_TYPES_H */
