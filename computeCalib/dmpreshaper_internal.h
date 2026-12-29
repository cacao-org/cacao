// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    dmpreshaper_internal.h
 * @brief   Private cross-module declarations for compute_dm_preshaper
 *
 * Internal header shared across dmpreshaper_*.c and compute_dm_preshaper.c; not installed.
 */

#ifndef DMPRESHAPER_INTERNAL_H
#define DMPRESHAPER_INTERNAL_H

#include <stddef.h>
#include <stdint.h>

typedef struct
{
    double dt_sec;
    double wfsdt_sec;
    long   q0_bin;
    long   nbsubfr;
    long   has_dt;
    long   has_q0;
    long   has_nsub;
} PS_RESP_HDR;

typedef struct
{
    uint32_t kmode;
    double   dt_sec;
    uint32_t dmx;
    uint32_t dmy;
    uint32_t n_in;
    uint32_t m_buf;
    uint32_t stencil_rad;
    uint32_t stencil_nb;
    double   tau_tar_us;
    double   delay_us;
    double   texp_us;
    double   lam_ctrl;
    double   lam_diff;
    double   lam_deconv;
    int      deconv_exp;
    int      energy_weight;
    double   max_gain;
    double   err_before;
    double   err_after;
    double   ov_before_pct;
    double   ov_after_pct;
    double   off_red_x;
    int      has_s_stat;
    uint32_t sstat_rad;
    uint32_t sstat_nb;
    int      has_a_fwd;
    uint32_t afwd_rad;
    uint32_t afwd_nb;
} PS_OUT_META;

typedef struct
{
    int    *mode_ax;
    int    *mode_ay;
    double *mode_amp;
    int    *act2mode;
    size_t  dmx;
    size_t  dmy;
    size_t  n_in;
} PS_ACT_MAP;

typedef struct
{
    double err_before;
    double err_after;
    double err_red_x;
    double ov_before_pct;
    double ov_after_pct;
    double off_red_x;
    double max_step_gain;
} PS_DIAG_STATS;

/* ================================================================
 * dmpreshaper_io.c — FITS I/O & MEF kernel writer
 * ============================================================= */

int ps_load_fits_f64(const char  *raw_path,
                     double     **out_data,
                     int         *out_naxis,
                     long         out_naxes[3],
                     PS_RESP_HDR *hdr_opt);

int ps_write_mef_kernel(const char        *raw_path,
                        const float       *c_data,
                        const long         c_naxes[3],
                        const float       *p_fwd,
                        const float       *p_pinv,
                        const long         p_naxes[3],
                        const float       *s_stat,
                        const float       *a_fwd,
                        const PS_OUT_META *meta);

int ps_write_simple_fits_f32(const char  *raw_path,
                             const float *data,
                             const long   naxes[3],
                             double       dt_sec);

/* ================================================================
 * dmpreshaper_linalg.c — SVD pinv, target step & Toeplitz deconv
 * ============================================================= */

int ps_svd_pinv_transpose(const double *mat_in,
                          size_t        rows,
                          size_t        cols,
                          double        svdlim,
                          double       *pinv_t_out);

double ps_crossing_time(const double *y, size_t len, double dt_sec, double thr);

void ps_build_target_step(double *s_tar,
                          size_t  len,
                          double  dt_sec,
                          double  delay_sec,
                          double  tau_tar_sec,
                          double  texp_sec);

double ps_estimate_auto_delay(const double *s_work,
                              size_t        len,
                              size_t        n_in,
                              double        dt_sec,
                              double        tau_tar_sec,
                              double        texp_tar_sec);

int ps_deconv_twosided_toeplitz(const double *s_obs,
                                size_t        len,
                                size_t        n_in,
                                size_t        n_box,
                                double        dt_sec,
                                double        lam_dec,
                                double        tmax_ms,
                                double       *s_phys_out,
                                size_t       *out_n_on);

/* ================================================================
 * dmpreshaper_sstat.c — Static OPD->force zonal stencils
 * ============================================================= */

int ps_build_plate_sstat(size_t  dmx,
                         size_t  dmy,
                         double  f0_hz,
                         double  pitch_mm,
                         double  wave_c,
                         double  bend_beta,
                         int     rim_bc,
                         double  reg,
                         float **sstat_out,
                         float **afwd_out);

int ps_build_blind_sstat(const char   *opdrm_path,
                         size_t        dmx,
                         size_t        dmy,
                         const int    *mode_ax,
                         const int    *mode_ay,
                         const double *mode_amp,
                         const int    *act2mode,
                         size_t        n_in,
                         uint32_t      rad,
                         double        reg,
                         int           fill_uncal,
                         float       **sstat_out);

/* ================================================================
 * dmpreshaper_solve.c — Normal-equation solvers & diagnostics
 * ============================================================= */

int  ps_build_act_map(const double *inm_raw,
                      size_t        dmx,
                      size_t        dmy,
                      size_t        n_in,
                      PS_ACT_MAP   *amap);
void ps_free_act_map(PS_ACT_MAP *amap);

int ps_solve_mimo_modal(const double *s_work,
                        const double *h_raw,
                        const double *s_tar,
                        const double *w_out,
                        const double *w_act,
                        size_t        len,
                        size_t        n_in,
                        size_t        m_buf,
                        double        lam_ctrl,
                        double        lam_diff,
                        double       *c_kern);

int ps_solve_mimo_stencil(const double     *s_work,
                          const double     *h_raw,
                          const double     *s_tar,
                          const double     *w_out,
                          const double     *w_act,
                          const PS_ACT_MAP *amap,
                          size_t            len,
                          size_t            m_buf,
                          uint32_t          st_rad,
                          uint32_t          st_nb,
                          double            lam_ctrl,
                          double            lam_diff,
                          double           *c_kern);

int ps_solve_siso(const double *s_work,
                  const double *s_tar,
                  uint32_t      kmode,
                  size_t        len,
                  size_t        n_in,
                  size_t        m_buf,
                  double        lam_ctrl,
                  double        lam_diff,
                  double       *c_kern);

double ps_apply_gain_cap(double *c_kern,
                         size_t  m_buf,
                         size_t  n_in,
                         float   max_gain_cfg);

int ps_eval_shaped_diagnostics(const double  *s_work,
                               const double  *h_raw,
                               const double  *c_kern,
                               const double  *s_tar,
                               size_t         len,
                               size_t         n_in,
                               size_t         m_buf,
                               double       **s_shaped_out,
                               PS_DIAG_STATS *stats);

/* ================================================================
 * dmpreshaper_pack.c — Kernel layout packing & uncal interpolation
 * ============================================================= */

int ps_pack_and_write_kernel(const char        *outkernel_path,
                             uint32_t           kmode,
                             const double      *c_kern,
                             const double      *inm_raw,
                             const double      *p_pinv_d,
                             const PS_ACT_MAP  *amap,
                             size_t             dmx,
                             size_t             dmy,
                             size_t             n_in,
                             size_t             m_buf,
                             uint32_t           st_rad,
                             uint32_t           st_side,
                             uint32_t           st_nb,
                             int                fill_uncal,
                             int                fill_radial,
                             const float       *sstat_f32,
                             const float       *afwd_f32,
                             const PS_OUT_META *meta);

#endif /* DMPRESHAPER_INTERNAL_H */
