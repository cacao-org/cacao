// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    mbudget_internal.h
 * @brief   Internal shared contracts, constants, aligned data layouts, and APIs
 *          for the AOloopControl/modalbudget/ real-time variance breakdown suite.
 */

#ifndef CACAO_AOLOOPCONTROL_MBUDGET_INTERNAL_H
#define CACAO_AOLOOPCONTROL_MBUDGET_INTERNAL_H

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#ifdef __has_include
#    if __has_include("milk_compiler.h")
#        include "milk_compiler.h"
#    endif
#endif

#ifndef MILK_HOT
#    ifdef __GNUC__
#        define MILK_HOT __attribute__((hot))
#    else
#        define MILK_HOT
#    endif
#endif

#ifndef MILK_COLD
#    ifdef __GNUC__
#        define MILK_COLD __attribute__((cold))
#    else
#        define MILK_COLD
#    endif
#endif

#ifndef MILK_RESTRICT
#    define MILK_RESTRICT restrict
#endif

#ifndef MILK_ALIGNED
#    ifdef __GNUC__
#        define MILK_ALIGNED(n) __attribute__((aligned(n)))
#    else
#        define MILK_ALIGNED(n)
#    endif
#endif

#ifndef LIKELY
#    ifdef __GNUC__
#        define LIKELY(x)   __builtin_expect(!!(x), 1)
#        define UNLIKELY(x) __builtin_expect(!!(x), 0)
#    else
#        define LIKELY(x)   (!!(x))
#        define UNLIKELY(x) (!!(x))
#    endif
#endif

#ifndef M_PI
#    define M_PI 3.14159265358979323846
#endif

#ifdef __cplusplus
extern "C"
{
#endif

#define MBUDGET_MAX_NSEG     512u
#define MBUDGET_MAX_LDEC     256u
#define MBUDGET_MAX_NF       256u
#define MBUDGET_MAX_TAPS     32u
#define MBUDGET_MAX_PF_TAPS  128u
#define MBUDGET_MAX_LO_MODES 64u
#define MBUDGET_MAX_BANDS    6u

/**
 * Column indices of the 2D SHM stream `aol<N>_modal_varbudget` [size0=NBmode, size1=14]
 * (all values in physical OPD^2 [nm^2] when scale_nm is active, else mode_units^2).
 */
typedef enum
{
    MB_COL_TOT_SKY    = 0,
    MB_COL_PHOT       = 1,
    MB_COL_RON        = 2,
    MB_COL_LAG_PRED   = 3,
    MB_COL_DC_LEAK    = 4,
    MB_COL_VIB        = 5,
    MB_COL_PROBE      = 6,
    MB_COL_OVERSHOOT  = 7,
    MB_COL_NOISE_XEOF = 8,
    MB_COL_NOPF_LAG   = 9,
    MB_COL_NOPF_NOISE = 10,
    MB_COL_WFS_OBS    = 11,
    MB_COL_WFS_MOD    = 12,
    MB_COL_NOISE_1FR  = 13,
    MB_N_COLS         = 14
} MBUDGET_COL;

/**
 * Immutable configuration snapshot for one budget step.
 */
typedef struct
{
    double   fs_hz;
    float    latency_fr;
    uint32_t slice_len;
    uint32_t nseg_hi;
    uint32_t decim;
    uint32_t l_dec;
    uint32_t pf_mode;       /* 1 = parallel residual-integrator, 0 = legacy convex */
    uint32_t pf_order;
    uint32_t pf_blocksize;
    int      pf_trans;
    float    pf_leak;
    uint32_t pf_leak_start;
    double   tau_fast_s;
    double   tau_faint_s;
    double   snr_mid;
    float    hf_lo_frac;
    float    hf_hi_frac;
    float    vib_ratio_thr;
    float    vib_max_freq_frac;
    uint32_t vib_mode_max;
    float    wfsfact;
    float    og_scalar;
    float    rg_floor;
    int      use_recgain_comp;
    float    eta_phot_override; /* >0: use directly; <=0: compute from flux_ph, ron_e, n_det_lit */
    float    flux_ph;
    float    ron_e;
    float    n_det_lit;
    int      n_threads;
} MBUDGET_CFG;

/**
 * Precomputed radix-2 Cooley-Tukey FFT plan (zero runtime cos/sin calls).
 */
typedef struct
{
    uint32_t  n;
    uint32_t  log2n;
    uint32_t *bitrev; /* [n] */
    float    *tw_re;  /* [n] stage-packed cos(-2*pi*k/len) */
    float    *tw_im;  /* [n] stage-packed sin(-2*pi*k/len) */
} MBUDGET_FFT_PLAN;

/**
 * Precomputed 2-band Parseval frequency grid, Hann windows, and plant response.
 */
typedef struct
{
    double   fs_hz;
    uint32_t nseg_hi;
    uint32_t nf_hi;
    double   df_hi;
    uint32_t decim;
    uint32_t l_dec;
    double   fs_dec;
    double   df_lo;

    uint32_t k_hi_start;
    uint32_t k_lo_end;
    uint32_t n_hi_keep;
    uint32_t nf_comb;
    uint32_t nf_pad; /* multiple of 16 >= nf_comb for 64-byte SIMD alignment */
    double   splice_w0;
    double   hann_hi_s2;
    double   hann_dec_s2;
    uint32_t k_hf0;
    uint32_t k_hf1;
    double   hf_bw_frac;

    float *f_comb;    /* [nf_pad] Hz */
    float *w_comb;    /* [nf_pad] rad/fr */
    float *bw_comb;   /* [nf_pad] Hz */
    float *bw_frac;   /* [nf_pad] sums to 1.0 */
    float *z1_re;     /* [nf_pad] cos(w) */
    float *z1_im;     /* [nf_pad] -sin(w) */
    float *hann_hi;   /* [nseg_hi] */
    float *hann_dec;  /* [l_dec] */
    float *sinc2_inv; /* [k_lo_end] */

    /* Cached plant H(e^{iw}): either uniform [nf_pad] or per-mode [nbmode * nf_pad] */
    int    plant_per_mode;
    float *h_re;
    float *h_im;
    float  cached_lat_fr;

    /* Precomputed FFT plans: high-rate nseg_hi and power-of-2 decimated sizes 16..l_dec */
    MBUDGET_FFT_PLAN plan_hi;
    MBUDGET_FFT_PLAN plan_dec[6]; /* indices 0..5 -> N = 16, 32, 64, 128, 256, 512 */
} MBUDGET_GEOM;

/**
 * Optional loaded dynpsol FIR plant kernel (0=2-tap delay, 1=uniform FIR, 2=per-mode diag FIR).
 */
typedef struct
{
    uint32_t mode;
    uint32_t ntaps;
    uint32_t nmode;
    float   *h_diag; /* [ntaps * nmode] */
} MBUDGET_KERN;

/**
 * Cached frequency-domain EOF predictive filter responses (recomputed only when eofPFmat updates).
 * All arrays are mode-major [NBmode * nf_pad] (64-byte aligned rows).
 */
typedef struct
{
    int      ready;
    int      pf_trans;
    uint32_t nbmode;
    uint32_t nf_comb;
    uint32_t nf_pad;
    uint32_t p_ord;
    uint32_t block_size;
    uint32_t n_lo;
    uint32_t trans_k;
    uint32_t trans_k_cap;
    uint32_t n_lo_cap;
    uint32_t blk_cap;

    /* Precomputed exp(-i w_k p) basis for SGEMM [p_cap * nf_pad] */
    uint32_t p_lut_cap;
    float   *exps_re; /* [p_lut_cap * nf_pad] */
    float   *exps_im; /* [p_lut_cap * nf_pad] */

    /* Per-mode self response F_{m,m}(w_k) [nbmode * nf_pad] */
    float *f_mm_re;
    float *f_mm_im;

    /* Translation-mode (Gx, Gy) filter responses [nbmode * nf_pad] + off-diag sparse (Dx, Dy) */
    float    *w_gx_re;
    float    *w_gx_im;
    float    *w_gy_re;
    float    *w_gy_im;
    uint32_t *col_idx; /* [nbmode * K] */
    float    *dx_off;  /* [nbmode * K] */
    float    *dy_off;  /* [nbmode * K] */

    /* Optional low-order coupled core off-diag |F_lo(w_k, m, j)|^2 [n_lo * n_lo * nf_pad] */
    float *f_lo_off2;

    /* Optional Block-EOF off-diag |F_blk(w_k, m, local_j)|^2 [nbmode * block_size * nf_pad] */
    float *f_blk_off2;
} MBUDGET_EOF_CACHE;

/**
 * Scalar totals & diagnostics from one update step (variances in [nm^2], RMS in [nm]).
 */
typedef struct
{
    double   t_s;
    uint64_t n_updates;
    double   solve_ms;
    double   closure_ratio;
    double   emp_vs_fisher;
    double   wfs_rho_d_med;
    double   eta_phot;
    double   g_med;
    double   a_med;
    double   mu_med;
    double   var_tot[MB_N_COLS];
    double   rms_tot[MB_N_COLS];
    double   nopf_tot_rms;
    /* Optional radial band totals (6 bands: 0..16, 16..64, 64..256, 256..600, 600..1232, 1232..M) */
    uint32_t n_bands;
    uint32_t band_edges[MBUDGET_MAX_BANDS + 1u];
    double   band_tot_var[MBUDGET_MAX_BANDS];
    double   band_phot_var[MBUDGET_MAX_BANDS];
    double   band_ron_var[MBUDGET_MAX_BANDS];
    double   band_lag_var[MBUDGET_MAX_BANDS];
} MBUDGET_SUMMARY;

/**
 * Persistent streaming engine state (all buffers allocated once at init; zero hot-path mallocs).
 */
typedef struct
{
    uint32_t nbmode;
    uint32_t slice_len;
    uint32_t hi_cap; /* mode-major rolling buffer length (>= max(2*slice_len, nseg_hi), mult of 16) */
    uint32_t hi_fill;
    uint32_t dec_head;
    uint32_t dec_fill;
    int      ema_inited;
    int      has_probe;
    int      prev_has_pf;
    uint64_t n_updates;
    uint64_t total_frames;

    MBUDGET_GEOM      geom;
    MBUDGET_EOF_CACHE eof;

    /* Physical mode scale [nm OPD / mode unit] and squared scale [nm^2 / mode^2] */
    float *scale_nm; /* [nbmode] */
    float *scale2;   /* [nbmode] */

    /* Mode-major rolling high-rate ring buffers [nbmode * hi_cap] (64B aligned rows) */
    float *hi_ol;
    float *hi_wfs;
    float *hi_pfres;
    float *hi_probe;

    /* Mode-major decimated low-rate ring buffers [nbmode * l_dec] */
    float *dec_ol;
    float *dec_wfs;
    float *dec_pfres;

    /* Mode-major persistent EWMA 2-band Parseval PSDs [nbmode * nf_pad] */
    float *pow_ol_ema;
    float *pow_wfs_ema;
    float *pow_res_ema;
    float *xre_or_ema;
    float *pow_probe_ema;

    /* Per-mode scalar statistics & scratch [nbmode] */
    float  *nvar_ema;
    float  *n_eff_m;
    float  *rho_d_m;
    float  *cxx_m;
    float  *cyy_m;
    float  *cxy_m;
    float  *lag_pred_raw_m;
    float  *ovsh_raw_m;
    float  *nopf_lag_raw_m;
    double *med_scratch; /* [nbmode] */

    /* Per-mode physical variance table [MB_N_COLS * nbmode] (contiguous per column) */
    float *out_cols;
} MBUDGET_STATE;

/* ---- Aligned memory helpers ---- */

void *mbudget_alloc_aligned(size_t nbytes);
void  mbudget_free_aligned(void *ptr);

/* ---- mbudget_math.c: FFT, median, plant response, DM-stencil physical norms, FITS helpers ---- */

int  mbudget_fft_plan_init(MBUDGET_FFT_PLAN *pl, uint32_t n);
void mbudget_fft_plan_free(MBUDGET_FFT_PLAN *pl);

void mbudget_fft_pair_real(const MBUDGET_FFT_PLAN *MILK_RESTRICT pl,
                           const float *MILK_RESTRICT            a,
                           const float *MILK_RESTRICT            b,
                           float *MILK_RESTRICT                  buf_re,
                           float *MILK_RESTRICT                  buf_im,
                           float *MILK_RESTRICT                  A_re,
                           float *MILK_RESTRICT                  A_im,
                           float *MILK_RESTRICT                  B_re,
                           float *MILK_RESTRICT                  B_im);

/**
 * 8-lane SIMD-batched real-pair FFT: transforms 8 independent real pairs simultaneously.
 * Layouts: `a[n * 8]`, `b[n * 8]` (or NULL), `buf_re[n * 8]`, `buf_im[n * 8]`,
 * outputs `A_re[(n/2+1) * 8]`, `A_im[(n/2+1) * 8]`, `B_re[(n/2+1) * 8]`, `B_im[(n/2+1) * 8]`.
 * Every butterfly stage (len=2..n) operates contiguously across the 8 SIMD lanes.
 */
void mbudget_fft_pair_real_x8(const MBUDGET_FFT_PLAN *MILK_RESTRICT pl,
                              const float *MILK_RESTRICT            a,
                              const float *MILK_RESTRICT            b,
                              float *MILK_RESTRICT                  buf_re,
                              float *MILK_RESTRICT                  buf_im,
                              float *MILK_RESTRICT                  A_re,
                              float *MILK_RESTRICT                  A_im,
                              float *MILK_RESTRICT                  B_re,
                              float *MILK_RESTRICT                  B_im);

float mbudget_median_f64(double *vals, uint32_t n);
float mbudget_median_f32(const float *src, uint32_t n, double *scratch);

int  mbudget_geom_init(MBUDGET_GEOM *g, const MBUDGET_CFG *cfg, uint32_t nbmode);
void mbudget_geom_free(MBUDGET_GEOM *g);
void mbudget_geom_update_plant(MBUDGET_GEOM *g, const MBUDGET_KERN *kern, float lat_fr);

void mbudget_kern_free(MBUDGET_KERN *k);
int  mbudget_load_kernel_fits(MBUDGET_KERN *k, uint32_t nbmode, const char *raw_path);

/**
 * Load a float32 FITS image (1D..4D) via CFITSIO into a newly malloc'd array.
 * Returns NULL if CFITSIO is unavailable or reading fails. Caller must free().
 */
float *mbudget_load_fits_f32(const char *raw_path, int *naxis_out, long naxes_out[4]);

/**
 * Write a 2D [ny x nx] or 3D [nz x ny x nx] float32 FITS image (overwriting if exists).
 */
int mbudget_write_fits_2d_f32(const char *path, const float *data, uint32_t nx, uint32_t ny);
int mbudget_write_fits_3d_f32(const char *path,
                              const float *data,
                              uint32_t    nx,
                              uint32_t    ny,
                              uint32_t    nz);

/**
 * Compute physical pupil-OPD scale [nm / mode unit] from DM modes [nbmode x ny x nx].
 * If `pup` (nwf x nwf) is provided, propagates each DM mode through the exact 4x4 Gaussian
 * partition-of-unity stencil (refl_scale = 2.0, piston removed over pup > 0.5).
 * Otherwise computes active-actuator RMS * 2000.0 * surf_to_opd_factor.
 */
void mbudget_compute_dm_scale_nm(const float *cm_modes,
                                 uint32_t     nbmode,
                                 uint32_t     nx,
                                 uint32_t     ny,
                                 const float *pup,
                                 uint32_t     nwf,
                                 float        dm_diam,
                                 float        if_coupling,
                                 float       *scale_nm_out);

/**
 * Compute exact participation ratio n_det_lit = 1 / sum((ref/sum(ref))^2) from wfsref + optional mask.
 */
float mbudget_compute_n_det_lit(const float *wfsref, const float *wfsmask, size_t npix);

/* ---- mbudget_eof.c: EOF frequency-domain cache & cross-mode noise coefficients ---- */

int  mbudget_eof_init(MBUDGET_EOF_CACHE *eof, uint32_t nbmode, const MBUDGET_GEOM *g,
                      uint32_t p_lut_cap);
void mbudget_eof_free(MBUDGET_EOF_CACHE *eof);

int mbudget_eof_update(MBUDGET_EOF_CACHE *eof,
                       const MBUDGET_GEOM *g,
                       const float       *pfmat,
                       uint32_t           pfmat_stride,
                       int                pf_trans,
                       uint32_t           p_ord,
                       uint32_t           block_size,
                       const float       *pfmat_trans,
                       uint32_t           trans_k,
                       const float       *pfmat_lo,
                       uint32_t           n_lo);

void mbudget_eof_update_xnoise_coeffs(const MBUDGET_EOF_CACHE *eof,
                                      const float *MILK_RESTRICT nvar,
                                      float *MILK_RESTRICT       cxx_out,
                                      float *MILK_RESTRICT       cyy_out,
                                      float *MILK_RESTRICT       cxy_out,
                                      int                        n_threads);

/* ---- mbudget_psd.c: State lifecycle, blocked transpose, 2-band Parseval PSD & EWMA ---- */

int  mbudget_state_init(MBUDGET_STATE *st, uint32_t nbmode, const MBUDGET_CFG *cfg);
void mbudget_state_reset(MBUDGET_STATE *st);
void mbudget_state_free(MBUDGET_STATE *st);

void mbudget_ingest_and_update_psd(MBUDGET_STATE            *st,
                                   const MBUDGET_CFG        *cfg,
                                   const float *MILK_RESTRICT ol_slice,
                                   const float *MILK_RESTRICT wfs_slice,
                                   const float *MILK_RESTRICT wfs_scale,
                                   const float *MILK_RESTRICT pfres_slice,
                                   const float *MILK_RESTRICT probe_slice,
                                   uint32_t                   ns);

/* ---- mbudget_budget.c: Fused closed-loop variance breakdown & CSV logger ---- */

void mbudget_eval_step(MBUDGET_STATE            *st,
                       const MBUDGET_CFG        *cfg,
                       const float *MILK_RESTRICT g_live,
                       const float *MILK_RESTRICT a_live,
                       const float *MILK_RESTRICT u_live,
                       const float *MILK_RESTRICT pfstat_live,
                       const float *MILK_RESTRICT og_vec,
                       const float *MILK_RESTRICT recvar_ol,
                       int                        has_pf,
                       int                        has_probe,
                       float                      eta_phot,
                       MBUDGET_SUMMARY           *sum_out);

void mbudget_csv_write_header(FILE *fp, uint32_t n_bands, const uint32_t *band_edges);
void mbudget_csv_write_row(FILE *fp, const MBUDGET_SUMMARY *s);

#ifdef __cplusplus
}
#endif

#endif /* CACAO_AOLOOPCONTROL_MBUDGET_INTERNAL_H */
