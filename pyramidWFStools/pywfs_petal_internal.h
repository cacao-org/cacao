// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    pywfs_petal_internal.h
 * @brief   Internal declarations for generic K-island graph petal calibration & unwrapping
 */

#ifndef PYWFS_PETAL_INTERNAL_H
#define PYWFS_PETAL_INTERNAL_H

#include <fftw3.h>
#include <stddef.h>
#include <stdint.h>

#ifndef M_PI
#    define M_PI 3.14159265358979323846
#endif

#define PYWFS_PETAL_MAX_ISLANDS 32
#define PYWFS_PETAL_MAX_EDGES   96
#define PYWFS_PETAL_MAX_LAM     16

/* Generic K-island pupil topology & Voronoi spider-edge adjacency graph */
typedef struct
{
    int      n_wf;
    int      n_isl;
    int      n_edges;
    uint8_t *isl_map;  /* [n_wf x n_wf] strict illuminated island IDs: 0=dark, 1..K (CCW sorted) */
    uint8_t *vor_map;  /* [n_wf x n_wf] full Voronoi partition: 1..K on every pixel */
    double  *dist_sp;  /* [n_wf x n_wf] Euclidean distance [px] to nearest spider gap */
    double   cx[PYWFS_PETAL_MAX_ISLANDS];
    double   cy[PYWFS_PETAL_MAX_ISLANDS];
    double   ang[PYWFS_PETAL_MAX_ISLANDS];
    double   area[PYWFS_PETAL_MAX_ISLANDS];
    double   r_in;
    double   r_out;
    int      edge_u[PYWFS_PETAL_MAX_EDGES];
    int      edge_v[PYWFS_PETAL_MAX_EDGES];
    int      edge_len[PYWFS_PETAL_MAX_EDGES];
} pywfs_island_graph_t;

/* Polychromatic PyWFS forward model (supports osamp=1/2, modulation ring & chrom_sep) */
typedef struct
{
    int           n_f;
    int           n_cam;
    int           osamp;
    int           n_wf;
    int           pad;
    int           n_lam;
    int           n_mod;
    double        lam0;
    double        chrom_sep;
    double        mod_rad_ld;
    double        lams[PYWFS_PETAL_MAX_LAM];
    double        weights[PYWFS_PETAL_MAX_LAM];
    double       *pup_amp;  /* [n_wf x n_wf] */
    double       *pg_f;     /* [n_cam x n_cam] */
    float        *mfoc_re;  /* [n_lam x n_f x n_f] */
    float        *mfoc_im;  /* [n_lam x n_f x n_f] */
    double       *mod_tx;   /* [n_mod] */
    double       *mod_ty;   /* [n_mod] */
    double       *norm0_inv;
    double        norm0;
    fftwf_complex *buf_in;
    fftwf_complex *buf_out;
    fftwf_plan     pln_fwd;
    fftwf_plan     pln_inv;
} pywfs_poly_model_t;

/* pywfs_petal_graph.c */
int  pywfs_island_graph_build(const double         *pup_amp,
                              int                   n_wf,
                              const uint8_t        *isl_id_opt,
                              pywfs_island_graph_t *g);
void pywfs_island_graph_free(pywfs_island_graph_t *g);

int  pywfs_poly_init(pywfs_poly_model_t *m,
                     int                 n_f,
                     int                 n_cam,
                     const double       *pup_amp,
                     const double       *pg_f,
                     double              sep_x,
                     double              sep_y,
                     double              fstop_frac,
                     double              lam0_um,
                     double              bw_frac,
                     int                 n_lam,
                     double              teff_k,
                     double              chrom_sep,
                     double              mod_rad_ld);
void pywfs_poly_free(pywfs_poly_model_t *m);

/* Forward propagate 2D [n_wf x n_wf] or 3D [n_lam x n_wf x n_wf] OPD [um] -> [n_cam x n_cam] */
void pywfs_poly_forward_unit(pywfs_poly_model_t *m,
                             const double       *opd_um,
                             int                 is_3d,
                             const double       *pup_amp_opt,
                             double             *out_cam);

/* Fit background/flux ratio beta and bisect chromatic equilibrium lock p_eq [um] */
double pywfs_petal_fit_beta(const double *ref_unit,
                            const double *wfsref,
                            const double *msk,
                            size_t        npix,
                            double       *corr_out);

double pywfs_petal_find_eq_lock(pywfs_poly_model_t         *m,
                                const pywfs_island_graph_t *g,
                                const double               *msk,
                                double                      beta);

/* Generic K-island Voronoi DM modes [K x dmy x dmx] & DM->island projector [K x (dmx*dmy)] */
void pywfs_petal_build_dm_modes(const pywfs_island_graph_t *g,
                                int                         dmx,
                                int                         dmy,
                                double                      dm_diam,
                                double                      if_coupling,
                                double                      plate_k2,
                                double                      plate_k4,
                                int                         opd_preshaped,
                                double                      p_eq_um,
                                double                      refl_scale,
                                double                     *modes_out);

void pywfs_petal_render_dm_opd(const double *dm_surf,
                               int           n_pup_wf,
                               int           n_wf,
                               const int    *act_yx,
                               const int    *st_idx,
                               const double *st_w,
                               const int    *st_cnt,
                               double        refl_scale,
                               double       *opd_2d_out);

int pywfs_petal_build_dm_projector(const pywfs_island_graph_t *g,
                                   const double               *pup_amp,
                                   int                         dmx,
                                   int                         dmy,
                                   double                      dm_diam,
                                   double                      if_coupling,
                                   double                      plate_k2,
                                   double                      plate_k4,
                                   int                         opd_preshaped,
                                   double                      p_eq_um,
                                   double                      refl_scale,
                                   int                         orth_quad,
                                   int                         step_mode,
                                   double                     *proj_out);

/* Orthonormal column basis via Gram eigendecomposition (LAPACKE_dsyevd) */
int pywfs_petal_orth_cols(const double *A_row_major,
                          int           n_rows,
                          size_t        n_cols,
                          int           max_rank,
                          double        rtol,
                          double      **Q_row_out);

/* Parse a simple numeric key from cal_meta.json (returns def_val if missing) */
double pywfs_petal_json_get_double(const char *json_path, const char *key, double def_val);

#endif /* PYWFS_PETAL_INTERNAL_H */
