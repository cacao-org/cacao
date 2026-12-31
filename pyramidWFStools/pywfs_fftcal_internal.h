// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    pywfs_fftcal_internal.h
 * @brief   Private cross-module declarations for pyWFSfftcal (`cacao-fpsexec-pywfsfftcal`)
 *
 * Internal header shared across pywfs_fftcal_*.c and pyWFSfftcal.c; not installed.
 */

#ifndef PYWFS_FFTCAL_INTERNAL_H
#define PYWFS_FFTCAL_INTERNAL_H

#include <fftw3.h>
#include <stddef.h>
#include <stdint.h>

#ifndef M_PI
#    define M_PI 3.14159265358979323846
#endif

/* Fine-grid FFTW3 workspace and calibrated optical operator arrays */
typedef struct
{
    int           n_f;     /* Optical FFT grid size (= osamp * n_cam) */
    int           n_cam;   /* Detector camera grid size (e.g. 120, 160) */
    int           osamp;   /* Optical oversampling factor (1 or 2) */
    int           n_wf_f;
    int           pad_f;
    size_t        n_f2;
    size_t        n_cam2;
    double        inv_n2f;
    double       *mfoc_re_f; /* [n_f x n_f] */
    double       *mfoc_im_f; /* [n_f x n_f] */
    double       *pg_f;      /* [n_cam x n_cam] */
    double       *i_bg_f;    /* [n_cam x n_cam] */
    double       *i_inc_f;   /* [n_cam x n_cam] */
    double       *I0_f_raw;  /* [n_cam x n_cam] */
    double       *I0_f_cal;  /* [n_cam x n_cam] */
    fftw_complex *fb_in;
    fftw_complex *fb_out;
    fftw_complex *Ew0_f;
    fftw_complex *Ew_tmp;
    fftw_plan     pf_fwd;
    fftw_plan     pf_inv;
    fftw_plan     pf_inv2;
} pywfs_cal_fft_t;

/* Coarse 2x2 binned optical operator arrays (allocated only when has_coarse == 1) */
typedef struct
{
    int     has_coarse;
    int     n_c;
    int     n_wf_c;
    int     pad_c;
    double *mfoc_re_c;
    double *mfoc_im_c;
    double *pg_c;
    double *i_bg_c;
    double *i_inc_c;
    double  corr_flat_c;
} pywfs_cal_coarse_t;

/* Null-space spectral regularizer & flat-WF Fisher calibration bundle */
typedef struct
{
    int     has_rnull;
    int     n_null;
    int     n_fish_blk;
    double  cond_h_dm;
    double  min_h_dm;
    double  rnull_err;
    double  rnull_nullity;
    double *Q_dm;          /* [n_mode  x n_pup_f] orthonormal rows */
    double *B_null;        /* [n_null  x n_pup_f] exact PSD factor: B_null^T B_null = R_null */
    double *rnull_diag;    /* [n_pup_f] exact diag(R_null) */
    double *mode_fish_tbl; /* [2 x n_mode]: row0=diag(H_Q), row1=diag(H_Q^-1) */
    double *mode_nvar_m;   /* [n_mode]: exact unit-flux noise var of output DM modes */
    double *mode_fish_m;       /* [n_mode]: exact unit-flux Fisher diag in output DM basis */
    double *mode_fish_blk;     /* [n_fish_blk x n_fish_blk]: leading output-DM Fisher block */
    double *mode_cov_marg_blk; /* [n_fish_blk x n_fish_blk]: exact marginal (F^-1)_lo,lo */
} pywfs_cal_rnull_out_t;

/* ================================================================
 * pywfs_fftcal_io.c — FITS / MILK SHM I/O helpers
 * ============================================================= */

int     pywfs_cal_mkdir_p(const char *path);
double *pywfs_cal_load_array_f64(const char *spec, int *nx_out, int *ny_out, int *nz_out);
int     pywfs_cal_save_fits_f32(const char *path, const double *src, int nx, int ny);
int     pywfs_cal_save_fits_f32_3d(const char *path, const double *src, int nx, int ny, int nz);
int     pywfs_cal_save_fits_u8(const char *path, const uint8_t *src, int nx, int ny);
int     pywfs_cal_cmp_double(const void *a, const void *b);

/* ================================================================
 * pywfs_fftcal_optics.c — Pyramid mask, GS pupil recovery, BFS islands & operators
 * ============================================================= */

void   pywfs_cal_bin_2d_exact(const double *src, int n_in, double *dst, int n_out);
double pywfs_cal_pearson_corr(const double *a, const double *b, size_t n);
void   pywfs_cal_ew_to_icamera(const fftw_complex *ew, int n_f, int osamp, double *i_cam);
void   pywfs_cal_dew_to_dicamera(const fftw_complex *ew0,
                                 const fftw_complex *dew,
                                 const double       *pg_f,
                                 int                 n_f,
                                 int                 osamp,
                                 double             *di_cam);
void   pywfs_cal_build_pyramid_mask_2d(int     n_fft,
                                       double  sep_x,
                                       double  sep_y,
                                       double  fstop_frac,
                                       double *re_out,
                                       double *im_out);

void pywfs_cal_refine_sep_and_pupil(pywfs_cal_fft_t *fws,
                                    const double    *wr_full,
                                    int              has_inpup,
                                    int              has_coarse,
                                    double           pup_sep_cfg,
                                    double           fstop_frac,
                                    double          *sep_x_io,
                                    double          *sep_y_io,
                                    double          *pup_f,
                                    double          *pup_c,
                                    int              n_wf_c);

int  pywfs_cal_build_pup_mask_ex(const double *pup_amp,
                                 int           n_wf,
                                 int           seg_islands,
                                 int           max_islands,
                                 uint8_t      *mask_out,
                                 uint8_t      *island_id_out,
                                 int          *n_pup_out);

int  pywfs_cal_build_pup_mask_generic(const double *pup_amp,
                                      int           n_wf,
                                      int           seg_islands,
                                      uint8_t      *mask_out,
                                      int          *n_pup_out);

void pywfs_cal_derive_coarse_mask_ex(const double  *pup_c,
                                     int            n_wf_c,
                                     const uint8_t *mask_f,
                                     const uint8_t *island_id_f,
                                     int            n_wf_f,
                                     int            n_isl_f,
                                     uint8_t       *mask_c_out,
                                     uint8_t       *island_id_c_out,
                                     int           *n_pup_c_out);

void pywfs_cal_derive_coarse_mask_from_fine(const double  *pup_c,
                                            int            n_wf_c,
                                            const uint8_t *mask_f,
                                            int            n_wf_f,
                                            int            n_isl_f,
                                            uint8_t       *mask_c_out,
                                            int           *n_pup_c_out);

double pywfs_cal_build_fine_and_coarse_ops(pywfs_cal_fft_t    *fws,
                                           pywfs_cal_coarse_t *cws,
                                           const double       *wr_full,
                                           const double       *pup_f,
                                           const double       *pup_c,
                                           double              sep_x,
                                           double              sep_y,
                                           double              fstop_frac,
                                           uint32_t            n_inc_samples);

/* ================================================================
 * pywfs_fftcal_dm.c — Plate compliance, DM stencil, m2p/p2m, gain cal & dm2m
 * ============================================================= */

int pywfs_cal_apply_plate_compliance(double *U_col_major,
                                     int     dmx,
                                     int     dmy,
                                     int     n_mode,
                                     double  k2,
                                     double  k4);

void pywfs_cal_build_dm_stencil(const int *act_yx,
                                int        n_pup_f,
                                int        n_wf_f,
                                int        dmx,
                                int        dmy,
                                double     dm_diam,
                                double     if_coupling,
                                int       *st_idx,
                                double    *st_w,
                                int       *st_cnt);

int pywfs_cal_build_modal_basis_and_projector(const double  *cm_dm,
                                              int            dmx,
                                              int            dmy,
                                              int            n_mode,
                                              const int     *act_yx,
                                              const double  *w_p,
                                              const uint8_t *mask_f,
                                              int            n_pup_f,
                                              const int     *st_idx,
                                              const double  *st_w,
                                              const int     *st_cnt,
                                              double         dm_scale,
                                              double         proj_ridge,
                                              int            null_islands,
                                              int            seg_islands,
                                              int            n_isl_f,
                                              double       **B_row_out,
                                              double       **P_row_out);

void pywfs_cal_empirical_gain_cal(pywfs_cal_fft_t *fws,
                                  const char      *incmwfs,
                                  const char      *inwfsmask,
                                  int              gain_cal_enable,
                                  int              n_mode,
                                  int              n_pup_f,
                                  const int       *act_yx,
                                  const double    *pup_f,
                                  double          *B_row,
                                  double          *P_row,
                                  double          *g_min_out,
                                  double          *g_med_out,
                                  double          *g_max_out);

int pywfs_cal_write_dm2m(const char   *outcaldir,
                         const double *P_row,
                         int           n_mode,
                         int           n_pup_f,
                         int           dmx,
                         int           dmy,
                         const int    *st_idx,
                         const double *st_w,
                         const int    *st_cnt,
                         double        dm_scale);

/* ================================================================
 * pywfs_fftcal_rnull.c — Null-space regularizer R_null & flat-WF Fisher
 * ============================================================= */

void pywfs_cal_rnull_free(pywfs_cal_rnull_out_t *rn);

void pywfs_cal_build_rnull_and_fisher(pywfs_cal_fft_t       *fws,
                                      const double          *B_row,
                                      const double          *P_row,
                                      const double          *pup_f,
                                      const uint8_t         *mask_f,
                                      const int             *act_yx,
                                      int                    n_mode,
                                      int                    n_pup_f,
                                      uint32_t               fish_blk_nmode,
                                      pywfs_cal_rnull_out_t *rn_out);

#endif /* PYWFS_FFTCAL_INTERNAL_H */
