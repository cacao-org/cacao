// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    pyrwfs_tlm_core.h
 * @brief   Public pure-C API for Pyramid WFS telemetry, pupil detection, registration, and 4-pupil gather
 *
 * Pure C (libm + optional OpenMP, zero milk dependency) shared by:
 *   - `pyWFStlm.c`             (Tier 3 MILK_RUNNABLE live 2D stream & offline 3D cube unit)
 *   - `calc/pyrwfs_calc_ext.c` (Tier 2 @calc extension operators in lib/milk/calc.d/)
 *   - `pyWFSgridmatch.c`       (DM-to-4-pupil affine geometry calibration)
 *   - `pyWFSfftcal.c`          (Cal-FFT-GN pupil calibration)
 *
 * Implementation lives in `pyrwfs_math.c`, `pyrwfs_detect_single.c`, `pyrwfs_detect_align.c`,
 * `pyrwfs_detect_xcov.c`, `pyrwfs_detect_cube.c`, `pyrwfs_pupreg.c`, and `pyrwfs_tlm_engine.c`.
 *
 * Packed zone-label encoding (`uint8_t`, also exact in float32 from `@calc`):
 *   Low nibble (`val & 0x0F`, mutually exclusive regions):
 *     0 = NONE       (ignored)
 *     1 = PUP0       (bottom-left pupil,  dx < 0, dy < 0)
 *     2 = PUP1       (top-left pupil,     dx < 0, dy > 0)
 *     3 = PUP2       (bottom-right pupil, dx > 0, dy < 0)
 *     4 = PUP3       (top-right pupil,    dx > 0, dy > 0)
 *     5 = DIAMOND    (central apex diffraction gap between all 4 pupils)
 *     6 = BRIDGE_H   (horizontal inter-pupil bridges along y ~ yc)
 *     7 = BRIDGE_V   (vertical inter-pupil bridges along x ~ xc)
 *     8 = OUTER      (outer diffraction halo & central obscuration diffraction shadows)
 *     9 = BG         (far-corner background / bias monitor)
 *   High nibble (`val & 0xF0`, overlay flags valid on pupil pixels):
 *     0x10 = INNER_PUP (eroded interior pupil pixels for curl/div/scintillation)
 *     0x20 = SPIDER    (bands flanking telescope spider arms for LWE / petaling)
 *     0x40 = INNER_RIM (pupil rim facing the pyramid center)
 */

#ifndef CACAO_PYRWFS_TLM_CORE_H
#define CACAO_PYRWFS_TLM_CORE_H

#include <math.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

#define PYRWFS_ZONE_MASK      0x0Fu
#define PYRWFS_ZONE_NONE      0u
#define PYRWFS_ZONE_PUP0      1u
#define PYRWFS_ZONE_PUP1      2u
#define PYRWFS_ZONE_PUP2      3u
#define PYRWFS_ZONE_PUP3      4u
#define PYRWFS_ZONE_DIAMOND   5u
#define PYRWFS_ZONE_BRIDGE_H  6u
#define PYRWFS_ZONE_BRIDGE_V  7u
#define PYRWFS_ZONE_OUTER     8u
#define PYRWFS_ZONE_BG        9u

#define PYRWFS_FLAG_INNER_PUP 0x10u
#define PYRWFS_FLAG_SPIDER    0x20u
#define PYRWFS_FLAG_INNER_RIM 0x40u

#define PYRWFS_NPUP           4
#define PYRWFS_DOF_NCOL       8
#define PYRWFS_TLM_NCOL       29

/* Indices in packed telemetry vector `tlm_vec[PYRWFS_TLM_NCOL]` */
enum pyrwfs_tlm_idx
{
    PYRWFS_TLM_TS            = 0,
    PYRWFS_TLM_FTOT          = 1,
    PYRWFS_TLM_BG_MEAN       = 2,
    PYRWFS_TLM_BG_STD        = 3,
    PYRWFS_TLM_SAT_HI_FRAC   = 4,
    PYRWFS_TLM_SAT_DARK_FRAC = 5,
    PYRWFS_TLM_F_PUP         = 6,
    PYRWFS_TLM_F_DIAM        = 7,
    PYRWFS_TLM_F_BH          = 8,
    PYRWFS_TLM_F_BV          = 9,
    PYRWFS_TLM_F_OUT         = 10,
    PYRWFS_TLM_DF_PUP        = 11,
    PYRWFS_TLM_ANISO         = 12,
    PYRWFS_TLM_NL_RATIO      = 13,
    PYRWFS_TLM_QX_MEAN       = 14,
    PYRWFS_TLM_QY_MEAN       = 15,
    PYRWFS_TLM_QX_RMS        = 16,
    PYRWFS_TLM_QY_RMS        = 17,
    PYRWFS_TLM_QDIAG         = 18,
    PYRWFS_TLM_SCINT_IDX     = 19,
    PYRWFS_TLM_CURL_RATIO    = 20,
    PYRWFS_TLM_LWE_METRIC    = 21,
    PYRWFS_TLM_PUP_DX        = 22,
    PYRWFS_TLM_PUP_DY        = 23,
    PYRWFS_TLM_PUP_DS        = 24,
    PYRWFS_TLM_PUP_DAST      = 25,
    PYRWFS_TLM_PUP_ROT       = 26,
    PYRWFS_TLM_PUP_CORR      = 27,
    PYRWFS_TLM_FLUX_OK       = 28
};

/* Per-pupil geometry row (4 pupils: 0=BL, 1=TL, 2=BR, 3=TR) */
typedef struct
{
    float xc[PYRWFS_NPUP];
    float yc[PYRWFS_NPUP];
    float rout[PYRWFS_NPUP];
    float rin[PYRWFS_NPUP];
    float corr[PYRWFS_NPUP];
} pyrwfs_pupgeom_t;

/* 6-DOF + residual decomposition of the 4 measured pupil shifts */
typedef struct
{
    float dx;    /* Common horizontal shift [pix] */
    float dy;    /* Common vertical shift [pix] */
    float dsx;   /* Horizontal half-separation shift [pix] (+ = outward) */
    float dsy;   /* Vertical half-separation shift [pix] (+ = outward) */
    float rot;   /* Global rotation [rad] */
    float scale; /* Relative magnification 0.5*(dsx/sx0 + dsy/sy0) */
    float skew;  /* Shear / skew [rad] */
    float resid; /* Non-rigid RMS residual across 4 pupils [pix] */
} pyrwfs_pupdof_t;

/* Single-frame flux, quad-cell, and nonlinearity metrics */
typedef struct
{
    double ftot;
    double bg_mean;
    double bg_std;
    double sat_hi_frac;
    double sat_dark_frac;
    double f_pup;
    double f_diam;
    double f_bH;
    double f_bV;
    double f_out;
    double df_pup;
    double aniso;
    double c_even;
    double nl_ratio;
    double qx;
    double qy;
    double qdiag;
    double pup_flux[PYRWFS_NPUP];
    int    flux_ok;
} pyrwfs_frame_metrics_t;

/* Configuration for the telemetry core */
typedef struct
{
    uint32_t nx;
    uint32_t ny;
    uint32_t npix;       /* Registered pupil grid size (npix x npix) */
    int      sub_bg;     /* 1: subtract bg_mean before flux budget, 0: subtract bg_const */
    int      norm_mode;  /* 0: global mean Isum norm, 1: local Isum norm */
    int      edge_mode;  /* 0: full soft-Sobel, 1: downweight inner diffraction quadrant */
    int      maxshift;   /* Registration search half-width [pix] */
    double   bg_const;   /* Fixed camera dark/bias pedestal [ADU] used when sub_bg == 0 */
    double   sat_hi;     /* High saturation threshold [ADU] */
    double   dark_floor; /* Dark-floor / facet-dropout threshold [ADU] */
    double   flux_min;   /* Minimum valid total flux for flux_ok interlock */
    double   f_pup0;     /* Reference flat-WF in-pupil flux fraction */
    double   a_slow;     /* Slow EMA weight (centering, scintillation, local var) */
    double   a_fast;     /* Fast EMA weight (TT jitter RMS) */
    double   a_reg;      /* EMA weight for registration frame smoothing */
    double   corr_min;   /* Minimum xcorr peak to accept live pupil tracking update */
} pyrwfs_tlm_cfg_t;

/* Persistent state for edge-based pupil registration */
typedef struct
{
    uint32_t         nx;
    uint32_t         ny;
    int              edge_mode;
    pyrwfs_pupgeom_t nom;
    float           *ref_edge; /* [nx * ny] precomputed soft-clipped Sobel magnitude */
    float           *cur_edge; /* [nx * ny] scratch Sobel magnitude */
    float           *wgt_map;  /* [nx * ny] per-pixel registration weight (e.g. inner-arc taper) */
    int              ready;
} pyrwfs_pupreg_state_t;

/* Full persistent telemetry state */
typedef struct
{
    pyrwfs_tlm_cfg_t      cfg;
    pyrwfs_pupgeom_t      nom;
    pyrwfs_pupgeom_t      live;
    pyrwfs_pupdof_t       dof;
    pyrwfs_pupreg_state_t reg;

    uint8_t *zones_nom;      /* [nx * ny] nominal packed zone labels + flags */
    uint8_t *zones;          /* [nx * ny] live co-registered zone labels + flags */
    float   *ref_norm_nom;   /* [nx * ny] nominal flux-normalized flat reference */
    float   *ref_norm;       /* [nx * ny] live co-registered flat reference */
    float   *even_basis_nom; /* [nx * ny] nominal unit-norm even-mode basis */
    float   *even_basis;     /* [nx * ny] live co-registered even-mode basis */
    float   *im_avg;         /* [nx * ny] EMA image for registration */
    int      zones_sx;       /* current integer X shift applied to zones [pix] */
    int      zones_sy;       /* current integer Y shift applied to zones [pix] */

    /* Registered pupil-grid buffers [npix * npix] */
    uint8_t *p_in_mask;        /* interior pupil mask on npix x npix */
    uint8_t *p_sp_mask;        /* spider-flanking mask on npix x npix */
    float   *isum;             /* current 4-pupil sum */
    float   *sx;               /* current x-slope */
    float   *sy;               /* current y-slope */
    float   *isum_avg;         /* EMA 4-pupil sum */
    float   *isum0_norm;       /* reference normalized 4-pupil sum */
    float   *isum_rel_prev;    /* previous valid frame's relative Isum fluctuation (lag-1 cov) */
    float   *scint_map;        /* EMA normalized intensity variance map (raw, incl. noise) */
    float   *scint_debias_map; /* EMA lag-1 noise-debiased scintillation covariance map */
    float   *lvar_map;         /* local phase-variance / vignetting map */

    /* Running scalar EMAs */
    uint64_t nframe;
    double   qx_mean;
    double   qy_mean;
    double   qx_var;
    double   qy_var;
    double   scint_idx;
    double   scint_debias;
    double   curl_ratio;
    double   lwe_metric;
    double   pup_corr_min;
    int      has_ref;
    int      has_even;
    int      maps_seeded;
    int      has_prev_rel;
} pyrwfs_tlm_state_t;

/* Inline bilinear sampler with clamp-to-edge (hot per-pixel helper) */
static inline float pyrwfs_sample_bilinear(const float *im,
                                           uint32_t     nx,
                                           uint32_t     ny,
                                           float        x,
                                           float        y)
{
    if (x < 0.0f || y < 0.0f || x > (float) (nx - 1u) || y > (float) (ny - 1u))
    {
        return 0.0f;
    }
    int   x0 = (int) floorf(x);
    int   y0 = (int) floorf(y);
    int   x1 = (x0 + 1 < (int) nx) ? (x0 + 1) : x0;
    int   y1 = (y0 + 1 < (int) ny) ? (y0 + 1) : y0;
    float fx = x - (float) x0;
    float fy = y - (float) y0;

    const float *r0 = im + (size_t) y0 * nx;
    const float *r1 = im + (size_t) y1 * nx;
    float        v0 = r0[x0] + fx * (r0[x1] - r0[x0]);
    float        v1 = r1[x0] + fx * (r1[x1] - r1[x0]);
    return v0 + fy * (v1 - v0);
}

/* 4-pupil geometry detection (single-frame and 3D temporal-variance cube) */
int pyrwfs_detect_pupils(const float      *im,
                         uint32_t          nx,
                         uint32_t          ny,
                         float             thr_frac,
                         pyrwfs_pupgeom_t *out);

int pyrwfs_detect_pupils_cube(const float      *cube,
                              uint32_t          nx,
                              uint32_t          ny,
                              uint32_t          nframes,
                              const float      *ref_im,
                              pyrwfs_pupgeom_t *out);

/* Packed zone map, edge-based 6-DOF pupil registration, and 4-pupil gather */
void pyrwfs_build_default_zones(uint32_t                nx,
                                uint32_t                ny,
                                const pyrwfs_pupgeom_t *g,
                                float                   spider_angle_deg,
                                float                   spider_halfwidth,
                                uint8_t                *zones);

void pyrwfs_compute_soft_sobel(const float *im, uint32_t nx, uint32_t ny, float *edge_out);

int pyrwfs_pupreg_init(pyrwfs_pupreg_state_t  *st,
                       uint32_t                nx,
                       uint32_t                ny,
                       const float            *ref_im,
                       const pyrwfs_pupgeom_t *nom,
                       int                     edge_mode);

void pyrwfs_pupreg_free(pyrwfs_pupreg_state_t *st);

int pyrwfs_pupreg_run(pyrwfs_pupreg_state_t *st,
                      const float           *im,
                      int                    maxshift,
                      pyrwfs_pupgeom_t      *geom_out,
                      pyrwfs_pupdof_t       *dof_out);

void pyrwfs_extract4_run_bg(const float            *im,
                            uint32_t                nx,
                            uint32_t                ny,
                            const pyrwfs_pupgeom_t *geom,
                            uint32_t                npix,
                            int                     norm_mode,
                            float                   bg_sub,
                            float                  *isum_out,
                            float                  *sx_out,
                            float                  *sy_out);

void pyrwfs_extract4_run(const float            *im,
                         uint32_t                nx,
                         uint32_t                ny,
                         const pyrwfs_pupgeom_t *geom,
                         uint32_t                npix,
                         int                     norm_mode,
                         float                  *isum_out,
                         float                  *sx_out,
                         float                  *sy_out);

/* Single-pass packed-zone frame metrics, default even basis, and telemetry engine */
void pyrwfs_compute_frame_metrics(const float            *im,
                                  const uint8_t          *zones,
                                  const float            *ref_norm,
                                  const float            *even_basis,
                                  uint32_t                nx,
                                  uint32_t                ny,
                                  const pyrwfs_tlm_cfg_t *cfg,
                                  pyrwfs_frame_metrics_t *out);

void pyrwfs_build_default_even_basis(const uint8_t *zones,
                                     const float   *ref_norm,
                                     uint32_t       nx,
                                     uint32_t       ny,
                                     float         *even_out);

int pyrwfs_tlm_init(pyrwfs_tlm_state_t     *st,
                    const pyrwfs_tlm_cfg_t *cfg,
                    const pyrwfs_pupgeom_t *nom,
                    const uint8_t          *zones_in,
                    const float            *ref_im,
                    const float            *even_in);

int pyrwfs_tlm_recalibrate_geom(pyrwfs_tlm_state_t     *st,
                                const pyrwfs_pupgeom_t *new_nom,
                                const float            *ref_im,
                                const uint8_t          *custom_zones,
                                const float            *custom_even,
                                float                   sp_ang,
                                float                   sp_hw,
                                double                  f_pup0_override);

void pyrwfs_shift_live_maps(pyrwfs_tlm_state_t *st, int sx, int sy);

void pyrwfs_tlm_free(pyrwfs_tlm_state_t *st);

void pyrwfs_tlm_step(pyrwfs_tlm_state_t     *st,
                     const float            *im,
                     double                  ts,
                     int                     do_reg,
                     pyrwfs_frame_metrics_t *fm_out,
                     float                   tlm_vec[PYRWFS_TLM_NCOL]);

#ifdef __cplusplus
}
#endif

#endif /* CACAO_PYRWFS_TLM_CORE_H */
