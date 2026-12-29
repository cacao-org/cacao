// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

// MILK_CMAKE_REQUEST_BLAS
// MILK_CMAKE_MANDATE_LAPACKE
// MILK_CMAKE_REQUEST_CFITSIO

/**
 * @file    dmpsf_core_api.c
 * @brief   Compiled C ABI wrappers for oversampled MFT forward & reverse-mode adjoint evaluation
 *
 * Exports clean C entry points into libcacaoDMpsfCalib.so for internal FPS units and direct
 * ctypes unit-test verification (e.g., central finite-difference gradient checks).
 */

#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "milk_blas_lapacke.h"
#include "internal/dmpsf_types.h"
#include "internal/dmpsf_physics.h"
#include "internal/dmpsf_mft.h"
#include "internal/dmpsf_strob.h"

/**
 * @brief Flat POD struct for passing scalar model parameters across the C ABI (ctypes friendly).
 */
typedef struct
{
    uint32_t dmx;
    uint32_t dmy;
    uint32_t np;
    uint32_t os_per_act;
    uint32_t camx;
    uint32_t camy;
    uint32_t nlambda;
    int32_t  if_model;

    double lambda_um;
    double bw_frac;
    double refl_factor;
    double dm_sign;

    double s0_x;
    double s0_y;
    double M[4];
    double rc_x;
    double rc_y;
    double eta0;
    double k_nl;

    double sig_x;
    double sig_y;
    double theta;
    double beta;
    double k2;
    double k4;
    double sig_g;
} dmpsf_abi_params_t;

typedef struct
{
    double loss;
    double d_flux;
    double d_s0_x;
    double d_s0_y;
    double d_M[4];
    double d_rc_x;
    double d_rc_y;
    double d_k_nl;
    double d_sig_x;
    double d_sig_y;
    double d_theta;
    double d_beta;
    double d_k2;
    double d_k4;
    double d_sig_g;
} dmpsf_abi_scalar_grad_t;

static void dmpsf_load_abi_model(
    dmpsf_model_t            *m,
    const dmpsf_abi_params_t *p,
    const double             *pup_amp,
    const double             *opd0,
    const double             *act_gain,
    const double             *np_c)
{
    m->refl_factor = p->refl_factor;
    m->dm_sign     = p->dm_sign;
    m->s0_x        = p->s0_x;
    m->s0_y        = p->s0_y;
    memcpy(m->M, p->M, sizeof(m->M));
    m->rc_x        = p->rc_x;
    m->rc_y        = p->rc_y;
    m->eta0        = p->eta0;
    m->k_nl        = p->k_nl;

    m->ifp.model   = p->if_model;
    m->ifp.sig_x   = p->sig_x;
    m->ifp.sig_y   = p->sig_y;
    m->ifp.theta   = p->theta;
    m->ifp.beta    = p->beta;
    m->ifp.k2      = p->k2;
    m->ifp.k4      = p->k4;
    m->ifp.sig_g   = p->sig_g;
    m->ifp.biharm_valid = 0;
    if (np_c != NULL)
    {
        memcpy(m->ifp.np_c, np_c, sizeof(m->ifp.np_c));
    }
    dmpsf_if_prepare(&m->ifp);

    const size_t npix_p = (size_t) m->np * (size_t) m->np;
    memcpy(m->pup_amp, pup_amp, npix_p * sizeof(double));
    memcpy(m->opd0, opd0, npix_p * sizeof(double));
    memcpy(m->act_gain, act_gain, (size_t) m->nact * sizeof(double));
}

/**
 * @brief Forward-simulate a batch of `nframes` PSF images from DM commands.
 */
int dmpsf_abi_forward_batch(
    const dmpsf_abi_params_t *p,
    const double             *pup_amp,
    const double             *opd0,
    const double             *act_gain,
    const double             *np_c,
    const float              *dm_cube,
    const double             *fluxes,
    uint32_t                  nframes,
    double                   *psf_out_cube)
{
    dmpsf_model_t   m;
    dmpsf_stencil_t st;
    dmpsf_mft_ws_t  ws;

    if (dmpsf_model_alloc(&m, p->dmx, p->dmy, p->np, p->os_per_act, p->camx, p->camy,
                          p->lambda_um, p->bw_frac, p->nlambda) != 0)
    {
        return -1;
    }
    dmpsf_load_abi_model(&m, p, pup_amp, opd0, act_gain, np_c);

    if (dmpsf_stencil_alloc(&st, m.np) != 0 ||
        dmpsf_mft_ws_alloc(&ws, m.np, m.camx, m.camy, m.nlambda, m.nact) != 0)
    {
        dmpsf_stencil_free(&st);
        dmpsf_mft_ws_free(&ws);
        dmpsf_model_free(&m);
        return -2;
    }

    dmpsf_stencil_build(&st, &m);
    const size_t npix_c = (size_t) m.camx * (size_t) m.camy;
    for (uint32_t k = 0; k < nframes; k++)
    {
        dmpsf_forward_frame(&m, &st, &ws, dm_cube + (size_t) k * m.nact, fluxes[k],
                            psf_out_cube + (size_t) k * npix_c);
    }

    dmpsf_mft_ws_free(&ws);
    dmpsf_stencil_free(&st);
    dmpsf_model_free(&m);
    return 0;
}

/**
 * @brief Evaluate loss and exact analytical gradients across a batch of `nframes` frames.
 */
int dmpsf_abi_eval_grad_batch(
    const dmpsf_abi_params_t *p,
    const double             *pup_amp,
    const double             *opd0,
    const double             *act_gain,
    const double             *np_c,
    const float              *dm_cube,
    const float              *psf_meas_cube,
    const float              *pix_weight_cube, /* nullable */
    const double             *fluxes,
    uint32_t                  nframes,
    dmpsf_abi_scalar_grad_t  *out_sgrad,
    double                   *out_d_pup_amp,
    double                   *out_d_opd0,
    double                   *out_d_act_gain,
    double                   *out_d_np_c,      /* nullable */
    double                   *out_d_fluxes)    /* nullable */
{
    dmpsf_model_t   m;
    dmpsf_stencil_t st;
    dmpsf_mft_ws_t  ws;
    dmpsf_grad_t    g;

    if (dmpsf_model_alloc(&m, p->dmx, p->dmy, p->np, p->os_per_act, p->camx, p->camy,
                          p->lambda_um, p->bw_frac, p->nlambda) != 0)
    {
        return -1;
    }
    dmpsf_load_abi_model(&m, p, pup_amp, opd0, act_gain, np_c);

    const size_t npix_c = (size_t) m.camx * (size_t) m.camy;
    double      *pred   = (double *) dmpsf_aligned_calloc(npix_c, sizeof(double));
    if (!pred ||
        dmpsf_stencil_alloc(&st, m.np) != 0 ||
        dmpsf_mft_ws_alloc(&ws, m.np, m.camx, m.camy, m.nlambda, m.nact) != 0 ||
        dmpsf_grad_alloc(&g, m.np, m.nact) != 0)
    {
        free(pred);
        dmpsf_grad_free(&g);
        dmpsf_mft_ws_free(&ws);
        dmpsf_stencil_free(&st);
        dmpsf_model_free(&m);
        return -2;
    }

    dmpsf_stencil_build(&st, &m);
    dmpsf_grad_zero(&g, m.np, m.nact);

    double tot_loss = 0.0;
    double sum_df   = 0.0;
    double dot_h    = 0.0;

    for (uint32_t k = 0; k < nframes; k++)
    {
        double       df_k = 0.0;
        const float *wk   = (pix_weight_cube != NULL) ? (pix_weight_cube + (size_t) k * npix_c) : NULL;
        tot_loss += dmpsf_forward_adjoint_frame(
            &m, &st, &ws,
            dm_cube + (size_t) k * m.nact,
            psf_meas_cube + (size_t) k * npix_c,
            wk,
            fluxes[k],
            pred,
            &df_k,
            &dot_h,
            &g);
        sum_df += df_k;
        if (out_d_fluxes != NULL)
        {
            out_d_fluxes[k] = df_k;
        }
    }
    dmpsf_if_finalize_np_grad(&m.ifp, dot_h, &g);

    out_sgrad->loss    = tot_loss;
    out_sgrad->d_flux  = sum_df;
    out_sgrad->d_s0_x  = g.d_s0_x;
    out_sgrad->d_s0_y  = g.d_s0_y;
    memcpy(out_sgrad->d_M, g.d_M, sizeof(out_sgrad->d_M));
    out_sgrad->d_rc_x  = g.d_rc_x;
    out_sgrad->d_rc_y  = g.d_rc_y;
    out_sgrad->d_k_nl  = g.d_k_nl;
    out_sgrad->d_sig_x = g.d_sig_x;
    out_sgrad->d_sig_y = g.d_sig_y;
    out_sgrad->d_theta = g.d_theta;
    out_sgrad->d_beta  = g.d_beta;
    out_sgrad->d_k2    = g.d_k2;
    out_sgrad->d_k4    = g.d_k4;
    out_sgrad->d_sig_g = g.d_sig_g;

    const size_t npix_p = (size_t) m.np * (size_t) m.np;
    if (out_d_pup_amp != NULL)
    {
        memcpy(out_d_pup_amp, g.d_pup_amp, npix_p * sizeof(double));
    }
    if (out_d_opd0 != NULL)
    {
        memcpy(out_d_opd0, g.d_opd0, npix_p * sizeof(double));
    }
    if (out_d_act_gain != NULL)
    {
        memcpy(out_d_act_gain, g.d_act_gain, (size_t) m.nact * sizeof(double));
    }
    if (out_d_np_c != NULL)
    {
        memcpy(out_d_np_c, g.d_np_c, sizeof(g.d_np_c));
    }

    free(pred);
    dmpsf_grad_free(&g);
    dmpsf_mft_ws_free(&ws);
    dmpsf_stencil_free(&st);
    dmpsf_model_free(&m);
    return 0;
}

/* ================================================================
 * Phase-2 Stroboscopic C ABI Wrappers (for unit tests)
 * ============================================================= */

double dmpsf_abi_snap_beat_freq(double f_req, double cam_hz, uint32_t nwin_fr, double *out_fbeat)
{
    return dmpsf_snap_beat_freq(f_req, cam_hz, nwin_fr, out_fbeat);
}

uint32_t dmpsf_abi_compute_settle_frames(double cam_hz, uint32_t settle_fr_min, double settle_ms)
{
    return dmpsf_compute_settle_frames(cam_hz, settle_fr_min, settle_ms);
}

uint32_t dmpsf_abi_compute_nwin_frames(double cam_hz, uint32_t nwin_req)
{
    return dmpsf_compute_nwin_frames(cam_hz, nwin_req);
}

int dmpsf_abi_estimate_ts_rate_jitter(
    const uint64_t *cnt,
    const double   *ts_s,
    int             n,
    double         *out_hz,
    double         *out_jitter_s)
{
    return dmpsf_estimate_ts_rate_jitter(cnt, ts_s, n, out_hz, out_jitter_s);
}

int dmpsf_abi_fit_osc_freq(
    const double *freq_hz,
    const double *h_re,
    const double *h_im,
    const double *h_inc,
    const double *texp_s,
    const int    *use_coh,
    int           npts,
    double       *out_params) /* [6]: f0_hz, zeta, dc_gain, tau_us, r2, peak_db */
{
    if (npts < 3 || npts > 4096)
    {
        return -1;
    }
    dmpsf_freq_pt_t *pts = (dmpsf_freq_pt_t *) calloc((size_t) npts, sizeof(dmpsf_freq_pt_t));
    if (!pts)
    {
        return -2;
    }
    for (int i = 0; i < npts; i++)
    {
        pts[i].freq_hz      = freq_hz[i];
        pts[i].h_re         = h_re[i];
        pts[i].h_im         = h_im[i];
        pts[i].h_inc        = h_inc[i];
        pts[i].texp_s       = texp_s[i];
        pts[i].weight       = 1.0;
        pts[i].use_coherent = use_coh[i];
    }
    dmpsf_vib_mode_fit_t res;
    const int            rc = dmpsf_fit_osc_freq(pts, npts, &res);
    free(pts);
    if (rc != 0)
    {
        return rc;
    }
    out_params[0] = res.f0_hz;
    out_params[1] = res.zeta;
    out_params[2] = res.dc_gain;
    out_params[3] = res.tau_us;
    out_params[4] = res.r2;
    out_params[5] = res.peak_db;
    return 0;
}

int dmpsf_abi_fit_osc_step(
    const double *t_sec,
    const double *s_obs,
    int           nt,
    double        texp_s,
    double       *out_params) /* [5]: f0_hz, zeta, dc_gain, tau_us, r2 */
{
    dmpsf_vib_mode_fit_t res;
    const int            rc = dmpsf_fit_osc_step(t_sec, s_obs, nt, texp_s, &res);
    if (rc != 0)
    {
        return rc;
    }
    out_params[0] = res.f0_hz;
    out_params[1] = res.zeta;
    out_params[2] = res.dc_gain;
    out_params[3] = res.tau_us;
    out_params[4] = res.r2;
    return 0;
}

int dmpsf_abi_fit_plate_disp(
    const double *fx,
    const double *fy,
    const double *f0_hz,
    const double *zeta,
    int           nmodes,
    double        act_pitch_mm,
    double       *out_params) /* [7]: f0_hz, wave_c_ms, bend_beta_m2s, damp_g0, damp_g2, r2_w2, r2_damp */
{
    if (nmodes < 3 || nmodes > DMPSF_VIB_MAX_MODES)
    {
        return -1;
    }
    dmpsf_vib_mode_fit_t fits[DMPSF_VIB_MAX_MODES];
    memset(fits, 0, sizeof(fits));
    for (int i = 0; i < nmodes; i++)
    {
        fits[i].valid = 1;
        fits[i].r2    = 0.99;
        fits[i].fx    = fx[i];
        fits[i].fy    = fy[i];
        const double sx = sin(M_PI * fx[i]);
        const double sy = sin(M_PI * fy[i]);
        fits[i].k_lap   = 4.0 * (sx * sx + sy * sy);
        fits[i].f0_hz   = f0_hz[i];
        fits[i].zeta    = zeta[i];
    }
    dmpsf_plate_disp_t disp;
    const int          rc = dmpsf_fit_plate_dispersion(fits, nmodes, act_pitch_mm, &disp);
    if (rc != 0)
    {
        return rc;
    }
    out_params[0] = disp.f0_hz;
    out_params[1] = disp.wave_c_ms;
    out_params[2] = disp.bend_beta_m2s;
    out_params[3] = disp.damp_g0;
    out_params[4] = disp.damp_g2;
    out_params[5] = disp.r2_w2;
    out_params[6] = disp.r2_damp;
    return 0;
}
