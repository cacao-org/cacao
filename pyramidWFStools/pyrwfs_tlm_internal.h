// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    pyrwfs_tlm_internal.h
 * @brief   Private internal declarations shared across the pure-C pyrwfs core modules
 *
 * Not installed publicly; included only by `pyrwfs_*.c`.
 */

#ifndef CACAO_PYRWFS_TLM_INTERNAL_H
#define CACAO_PYRWFS_TLM_INTERNAL_H

#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "pyrwfs_tlm_core.h"

/* ---- pyrwfs_math.c ---- */

int      pyrwfs_solve_3x3(double A[3][3], double b[3], double x[3]);
double   pyrwfs_percentile_double(const double *vals, size_t n, double frac);
uint32_t pyrwfs_next_pow2(uint32_t v);
void     pyrwfs_fft1d(double *re, double *im, uint32_t n, int inv);
void     pyrwfs_fft2d(double  *re,
                      double  *im,
                      uint32_t nx,
                      uint32_t ny,
                      int      inv,
                      double  *tmp_re,
                      double  *tmp_im);
void     pyrwfs_bicubic_eval(const double *tab,
                             int           nx,
                             int           ny,
                             double        x,
                             double        y,
                             double       *val_out,
                             double       *gx_out,
                             double       *gy_out);
void     pyrwfs_p_to_delta(const double p[6], double dx[4], double dy[4]);

/* ---- pyrwfs_detect_align.c ---- */

int pyrwfs_align_diag_pair_sums_ex(const float  *img_net,
                                   uint32_t      nx,
                                   uint32_t      ny,
                                   double        cx0,
                                   double        cy0,
                                   const double  del_x[4],
                                   const double  del_y[4],
                                   double        sep_min,
                                   int           log_balance,
                                   double       *dx_out,
                                   double       *dy_out);

int pyrwfs_align_pupil_pair_zncc(const float *img_net,
                                 uint32_t     nx,
                                 uint32_t     ny,
                                 const int    c0x[4],
                                 const int    c0y[4],
                                 int          qA,
                                 int          qB,
                                 double       sep_min,
                                 double      *du_out,
                                 double      *dv_out);

int pyrwfs_fit_aligned_sum_circle(const float  *img_net,
                                  uint32_t      nx,
                                  uint32_t      ny,
                                  double        cx0,
                                  double        cy0,
                                  const double  del_x[4],
                                  const double  del_y[4],
                                  double        sep_min,
                                  double       *cx_out,
                                  double       *cy_out,
                                  double       *rout_out,
                                  double       *rin_out);

/* ---- pyrwfs_detect_xcov.c ---- */

/* Helper struct for 6-DOF cross-covariance objective evaluation */
typedef struct
{
    double *K_tabs[6];
    int     M;
    int     tab_w;
    int     c0x[4];
    int     c0y[4];
    double  dx_e;
    double  dy_e;
    double  lam_c;
} pyrwfs_xcov_obj_t;

int pyrwfs_edge_autocorr(const float *mean_net,
                         uint32_t     nx,
                         uint32_t     ny,
                         int          bin2,
                         uint32_t     px,
                         uint32_t     py,
                         double      *r_edge_out);

double pyrwfs_lattice_polish(const double *re_a,
                             const double *r_edge,
                             uint32_t      px,
                             uint32_t      py,
                             uint32_t      nxb,
                             uint32_t      nyb,
                             double        a_rms,
                             double        e_peak,
                             int          *hx_io,
                             int          *hy_io,
                             int          *vx_io,
                             int          *vy_io);

double pyrwfs_xcov_eval(const pyrwfs_xcov_obj_t *ctx, const double p[6], double grad[6]);

void pyrwfs_debias_radial_quadrupole(const pyrwfs_xcov_obj_t *ctx, double p[6]);

void pyrwfs_min2d_bicubic(const double *tab, int M, double *u_out, double *v_out);

/* ---- pyrwfs_detect_cube_coarse.c ---- */

double *pyrwfs_cube_compute_temporal_autocov(const float    *dX,
                                             const uint32_t *keep_t,
                                             uint32_t        T_use,
                                             uint32_t        nx,
                                             uint32_t        ny,
                                             int             bin2,
                                             uint32_t        px,
                                             uint32_t        py);

int pyrwfs_cube_find_coarse_lattice(const double *re_a,
                                    const double *r_edge,
                                    uint32_t      px,
                                    uint32_t      py,
                                    uint32_t      nxb,
                                    uint32_t      nyb,
                                    double        scale_b,
                                    double        p0_out[6]);

/* ---- pyrwfs_detect_cube_refine.c ---- */

int pyrwfs_cube_build_voronoi_xcov(const float       *dX,
                                   const uint32_t    *keep_t,
                                   uint32_t           T_use,
                                   uint32_t           nx,
                                   uint32_t           ny,
                                   const int          c0x[4],
                                   const int          c0y[4],
                                   double             sep_min,
                                   pyrwfs_xcov_obj_t *xobj,
                                   int               *M_out);

void pyrwfs_cube_refine_subpix_geometry(const float       *mean_net,
                                        uint32_t           nx,
                                        uint32_t           ny,
                                        double             cx0,
                                        double             cy0,
                                        const double       p0[6],
                                        double             sep_min,
                                        int                M,
                                        pyrwfs_xcov_obj_t *xobj,
                                        double             p_out[6]);

#endif /* CACAO_PYRWFS_TLM_INTERNAL_H */
