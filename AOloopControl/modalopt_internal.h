// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    modalopt_internal.h
 * @brief   Internal shared types, constants, inline helpers, and module contracts
 *          for cacao-fpsexec-modalopt.
 */

#ifndef CACAO_AOLOOPCONTROL_MODALOPT_INTERNAL_H
#define CACAO_AOLOOPCONTROL_MODALOPT_INTERNAL_H

#include <math.h>
#include <stddef.h>
#include <stdint.h>

#ifndef M_PI
#    define M_PI 3.14159265358979323846
#endif

#ifdef __cplusplus
extern "C"
{
#endif

#define MOPT_MAX_TAPS    32
#define MOPT_L_DEC       256
#define MOPT_NSEG_HI     256
#define MOPT_N_G_GRID    20
#define MOPT_N_A_GRID    15
#define MOPT_MAX_CAND    (MOPT_N_G_GRID * (MOPT_N_A_GRID + 2))
#define MOPT_DENSE_NF    257
#define MOPT_DIAG_NF     129
#define MOPT_MAX_PF_TAPS 128
#define MOPT_EB_NBINS    48

    /**
     * Immutable per-iteration snapshot of modalopt FPS parameters.
     */
    typedef struct
    {
        double   fs_hz;
        float    cur_lat;
        float    cur_amin;
        float    cur_amax;
        float    cur_msmax;
        float    lam_dm;
        float    lam_slew;
        float    og_scalar;
        int      use_recgain_comp;
        float    g_min;
        float    g_max;
        float    alpha_max_hi;
        float    rv_gdc_scale;
        float    dc_uncorr_max;
        uint32_t pf_mode;
        float    pf_mix_max;
        float    pf_prior_w;
        uint32_t pf_order;
        uint32_t pf_blocksize;
        int      pf_trans;
        float    pf_leak;
        uint32_t pf_leak_start;
        double   tau_fast;
        double   tau_faint;
        double   snr_mid;
        int      eb_enable;
        float    eb_bw;
        uint32_t n_free;
        double   chg_ratio;
        int      ring_enable;
        float    ring_thresh;
        float    clip_thresh;
        float    ema_up;
        float    ema_down;
        int      apply_gain;
        int      apply_mult;
        int      apply_pfmix;
    } MOPT_CFG;

    /**
     * Loaded dynpsol plant FIR kernel (0=2-tap delay, 1=uniform FIR, 2=per-mode diag FIR).
     */
    typedef struct
    {
        uint32_t mode;
        uint32_t ntaps;
        uint32_t nmode;
        float   *h_diag; /* [ntaps * nmode] (when mode==1, nmode==1) */
    } MOPT_KERN;

    /**
     * Precomputed stable (g_eff, alpha) candidate grid and frequency-domain transfer matrices.
     */
    typedef struct
    {
        uint32_t ncand;
        uint32_t nf;
        float    g_eff[MOPT_MAX_CAND];
        float    alpha[MOPT_MAX_CAND];
        float   *etf2;     /* [ncand * nf] row-major */
        float   *ctf2;     /* [ncand * nf] row-major */
        float   *cslew;    /* [ncand * nf] = ctf2 * (1 + 16 sin^2(w/2)) */
        float   *wt_mat;   /* [ncand * nf] = etf2 + lam * ctf2 (DC unpenalized) */
        float   *cint_r;   /* [ncand * nf] Re(C_int(z)) for optional eofPFmat prior */
        float   *cint_i;   /* [ncand * nf] Im(C_int(z)) for optional eofPFmat prior */
        float   *h2_plant; /* [nf] |H_plant(w)|^2 clamped to [0.06, 1.0] */
    } MOPT_GRID;

    /**
     * Precomputed 2-band Parseval & diagnostic frequency-grid geometry and Hann windows.
     */
    typedef struct
    {
        double   fs_cur;
        double   fs_dec;
        double   df_lo;
        double   df_hi;
        double   f_split;
        double   f_lo_cut;
        double   splice_w0;
        uint32_t decim;
        uint32_t nseg_hi;
        uint32_t nf_hi_all;
        uint32_t k_lo_end;
        uint32_t k_hi_start;
        uint32_t n_hi_keep;
        uint32_t nf_comb;
        uint32_t k_10hz;
        uint32_t k_nf0;
        uint32_t k_nf1;
        double   nf_bw_frac;
        double   hann_hi_s2;
        double   hann_dec_s2;

        double *w_comb;    /* [nf_comb] */
        double *slew_w;    /* [nf_comb] */
        double *sinc2_inv; /* [k_lo_end] */
        double *w_dense;   /* [MOPT_DENSE_NF] */
        double *cos_wd;    /* [MOPT_DENSE_NF] */
        double *sin_wd;    /* [MOPT_DENSE_NF] */
        double *w_diag;    /* [MOPT_DIAG_NF] */
        double *f_diag;    /* [MOPT_DIAG_NF] */
        double *hd_diag_r; /* [MOPT_DIAG_NF] */
        double *hd_diag_i; /* [MOPT_DIAG_NF] */
        double *cos_dp;    /* [MOPT_DIAG_NF * MOPT_MAX_PF_TAPS] */
        double *sin_dp;    /* [MOPT_DIAG_NF * MOPT_MAX_PF_TAPS] */
        float  *hann_hi;   /* [nseg_hi] */
        float  *hann_dec;  /* [MOPT_L_DEC] */
    } MOPT_FREQ_GEOM;

    /**
     * All per-mode persistent sufficient statistics, workspaces, and output staging arrays.
     */
    typedef struct
    {
        uint32_t NBmode;
        uint32_t slice_len;
        uint32_t nf_comb;
        int      has_wfs;
        int      pf_cfg_en;

        /* Incoming slice copies */
        float *tmp_ol;
        float *tmp_wfs;
        float *tmp_pfres;

        /* Decimated low-rate ring buffers */
        float   *dec_ring;
        float   *dec_ring_pf;
        uint32_t dec_head;
        uint32_t dec_fill;

        /* 2-band Parseval slice & EWMA PSDs (OL + matched PF 3-spectrum) */
        float *pow_sl;
        float *pow_ema;
        float *pow_ol_pf_sl;
        float *pow_ol_pf_ema;
        float *pow_res_sl;
        float *pow_res_ema;
        float *xre_or_sl;
        float *xre_or_ema;

        /* Parseval cost matrices & EB pooled copies */
        float *cost_mat;
        float *cost_ctf;
        float *cost_eb;
        float *cost_ol_pf;
        float *cost_res;
        float *cost_x;
        float *cost_ol_eb;
        float *cost_res_eb;
        float *cost_x_eb;
        float *cost_ol_pool;
        float *cost_res_pool;
        float *cost_x_pool;

        /* Per-mode statistics, guards, targets, and published parameters */
        float    *nvar_sl;
        float    *nvar_ema;
        float    *rv_ol_vec;
        float    *rv_anom;
        float    *d_lam_m;
        float    *pf_hf_var;
        float    *ol_ms_sl;
        float    *ol_tot_vec;
        float    *wfs_ms_sl;
        float    *gdc_cap_vec;
        float    *n_eff_m;
        float    *n_eff_pf;
        uint32_t *pf_dec_valid;
        uint8_t  *pf_active;
        uint8_t  *pf_was_act;
        float    *mode_snr;
        float    *tau_mem_m;
        float    *g_pub;
        float    *a_pub;
        float    *mu_pub;
        float    *g_tgt;
        float    *a_tgt;
        float    *mu_tgt;
        float    *og_vec;
        float    *pf_dc_vec;
        float    *pf_hinf_vec;
        float    *ring_scl;
        float    *pf_ring_scl;
        uint8_t  *ring_flg;
        uint8_t  *ring_cln;
        uint8_t  *pf_ring_cln;
        uint8_t  *dc_excused;
        double   *med_buf;
        float    *dc_wfs;
        float    *r_coord;
        uint32_t *eb_bof;

        /* Combined (integrator + PF) diagnostic outputs */
        float *geff_out;
        float *bw_out;
        float *dc_out;

        /* 48-bin James-Stein radial EB pooling scratch */
        double *eb_bin_y;
        double *eb_sm_y;
        double *eb_bin_a;
        double *eb_bin_b;
        double *eb_bin_d;
        double *eb_sm_a;
        double *eb_sm_b;
        double *eb_sm_d;

        /* Persistent regime/EMA scalar state */
        int      ema_inited;
        int      ref_inited;
        int      ref_rv_inited;
        double   ref_tot;
        double   ref_noise;
        double   ref_recvar;
        uint32_t chg_streak;
    } MOPT_STATE;

    /**
     * Persistent state for optional rotated-basis CMODES (.inQ) Parseval solver.
     */
    typedef struct
    {
        uint32_t rot_M;
        uint32_t nf_hi_all;
        uint32_t slice_len;
        uint32_t rot_n_upd;
        uint64_t rot_q_cnt0;
        float   *A_in;
        float   *A_tmp;
        float   *z_ol;
        float   *pow_ema;
        float   *g_pub;
        float   *a_pub;
    } MOPT_ROT_STATE;

    typedef struct
    {
        uint32_t stride;
        uint32_t b;
        uint32_t p_ord;
        uint32_t pb;
        uint32_t diag_tail;
        uint32_t is_trans;
    } MOPT_PFMAT_LAYOUT;

    /**
     * Outputs from cost assembly & EB pooling (Stages 6–7) passed to selection (Stage 8).
     */
    typedef struct
    {
        const float *cost_use;
        const float *cost_ol_use;
        const float *cost_res_use;
        const float *cost_x_use;
        double       sum_ol_v;
    } MOPT_COST_VIEWS;

    /* ---- Shared inline helpers ---- */

    static inline double mopt_rv_gdc_max(double rv_gdc_scale, double rv_m, double rv_lo_ref)
    {
        if (rv_gdc_scale <= 0.0 || rv_lo_ref <= 1.0e-24 || rv_m <= 2.0 * rv_lo_ref)
        {
            return 1.0e9;
        }
        double kappa = sqrt(rv_m / rv_lo_ref);
        double gdc   = rv_gdc_scale / kappa;
        if (gdc < 2.0)
        {
            gdc = 2.0;
        }
        return gdc;
    }

    static inline float mopt_alpha_max_for_mode(float    cur_amin,
                                                float    cur_amax,
                                                float    alpha_max_hi,
                                                uint32_t m)
    {
        if (alpha_max_hi >= cur_amin && alpha_max_hi < cur_amax && m >= 20u)
        {
            float t = (float) (m - 20u) / 80.0f;
            if (t > 1.0f)
            {
                t = 1.0f;
            }
            return cur_amax + t * (alpha_max_hi - cur_amax);
        }
        return cur_amax;
    }

    static inline double mopt_dc_uncorr_eval(uint32_t pf_mode,
                                             double   g_eff,
                                             double   alpha,
                                             double   mu,
                                             double   dc_pf,
                                             double   pf_leak,
                                             uint32_t pf_leak_start,
                                             uint32_t m)
    {
        double leak = 1.0 - alpha;
        if (leak < 1.0e-6)
        {
            leak = 1.0e-6;
        }
        double pf_mm = 1.0;
        if (pf_leak > 0.0 && m >= pf_leak_start)
        {
            pf_mm = 1.0 - pf_leak * leak;
            if (pf_mm < 0.0)
            {
                pf_mm = 0.0;
            }
            else if (pf_mm > 1.0)
            {
                pf_mm = 1.0;
            }
        }
        double mu_dc = mu * pf_mm * dc_pf;
        if (pf_mode == 1u)
        {
            double den = leak + g_eff;
            return (den > 1.0e-12) ? (leak * fabs(1.0 - mu_dc) / den) : 1.0;
        }
        double omu = 1.0 - mu;
        double dr  = 1.0 - omu * alpha;
        double den = dr + omu * g_eff;
        return (den > 1.0e-12) ? (fabs(dr - mu_dc) / den) : 1.0;
    }

    static inline double mopt_alpha_floor_for_dc(uint32_t pf_mode,
                                                 double   g_eff,
                                                 double   mu,
                                                 double   dc_pf,
                                                 double   pf_leak,
                                                 uint32_t pf_leak_start,
                                                 uint32_t m,
                                                 double   dc_lim,
                                                 double   a_min,
                                                 double   a_max)
    {
        if (dc_lim <= 0.0 || dc_lim >= 0.9999 || g_eff <= 1.0e-9)
        {
            return a_min;
        }
        double pf_mm = 1.0;
        if (pf_leak > 0.0 && m >= pf_leak_start)
        {
            pf_mm = 1.0 - pf_leak * (1.0 - a_max);
            if (pf_mm < 0.0)
            {
                pf_mm = 0.0;
            }
            else if (pf_mm > 1.0)
            {
                pf_mm = 1.0;
            }
        }
        double mu_dc = mu * pf_mm * dc_pf;
        double a_req = a_min;
        if (pf_mode == 1u)
        {
            double r = 1.0 - mu_dc;
            if (r < 0.0)
            {
                r = 0.0;
            }
            if (r > dc_lim)
            {
                double g_req = (r / dc_lim) - 1.0;
                if (g_req > 1.0e-9)
                {
                    a_req = 1.0 - g_eff / g_req;
                }
            }
        }
        else
        {
            double omu = 1.0 - mu;
            if (omu > 1.0e-4)
            {
                double rhs = (dc_lim * omu * g_eff + mu_dc) / (1.0 - dc_lim);
                a_req      = (1.0 - rhs) / omu;
            }
        }
        if (a_req < a_min)
        {
            a_req = a_min;
        }
        if (a_req > a_max)
        {
            a_req = a_max;
        }
        return a_req;
    }

    static inline void mopt_parse_pfmat_layout(uint32_t           stride,
                                               uint32_t           pf_order,
                                               uint32_t           pf_blocksize,
                                               int                pf_trans,
                                               MOPT_PFMAT_LAYOUT *out)
    {
        uint32_t p_b      = (pf_blocksize > 0u) ? pf_blocksize : 1u;
        uint32_t p_ord    = (pf_order > 0u) ? pf_order : 1u;
        uint32_t is_trans = (pf_trans != 0) ? 1u : 0u;
        if (!is_trans && p_b > 3u && p_ord > 0u && stride >= 3u * p_ord && stride < p_ord * p_b)
        {
            is_trans = 1u;
        }
        uint32_t p_pb = is_trans ? (3u * p_ord) : (p_ord * p_b);
        uint32_t p_dt = 0u;
        if (is_trans)
        {
            p_b = 1u;
            if (stride >= p_pb && p_pb > 0u)
            {
                p_dt = stride - p_pb;
            }
            else if (stride >= 3u && (stride % 3u) == 0u)
            {
                p_ord = stride / 3u;
                p_pb  = stride;
            }
            else
            {
                is_trans = 0u;
                p_ord    = stride;
                p_pb     = stride;
            }
        }
        else if (stride >= p_pb && p_pb > 0u)
        {
            p_dt = stride - p_pb;
        }
        else if (p_b > 1u && (stride % p_b) == 0u)
        {
            p_ord = stride / p_b;
            p_pb  = stride;
        }
        else
        {
            p_b   = 1u;
            p_ord = stride;
            p_pb  = stride;
        }
        if (p_ord > MOPT_MAX_PF_TAPS)
        {
            p_ord = MOPT_MAX_PF_TAPS;
            p_dt  = 0u;
        }
        else if (p_ord + p_dt > MOPT_MAX_PF_TAPS)
        {
            p_dt = MOPT_MAX_PF_TAPS - p_ord;
        }
        out->stride    = stride;
        out->b         = p_b;
        out->p_ord     = p_ord;
        out->pb        = p_pb;
        out->diag_tail = p_dt;
        out->is_trans  = is_trans;
    }

    static inline double mopt_pfmat_self_tap(const float             *row,
                                             const MOPT_PFMAT_LAYOUT *lay,
                                             uint32_t                 m,
                                             uint32_t                 t)
    {
        if (t < lay->p_ord)
        {
            return lay->is_trans ? (double) row[t]
                                 : (double) row[(size_t) t * lay->b + (m % lay->b)];
        }
        return (double) row[lay->pb + (t - lay->p_ord)];
    }

    /* ---- modalopt_plant.c ---- */

    void     mopt_fft1d_c2c(float *re_im, uint32_t n);
    int      mopt_cmp_f64(const void *a, const void *b);
    float    mopt_median_f64(double *vals, uint32_t n);
    float    mopt_median_f32(const float *src, uint32_t start, uint32_t count, double *scratch);

    void     mopt_kern_free(MOPT_KERN *k);
    int      mopt_load_kernel(MOPT_KERN *k, uint32_t nbmode, const char *raw_path);
    void     mopt_eval_plant_resp(const float  *h_taps,
                                  uint32_t      ntaps,
                                  double        lat_fr,
                                  const double *w_rad,
                                  uint32_t      nf,
                                  double       *hr_out,
                                  double       *hi_out);
    int      mopt_is_stable_pair(double        g_eff,
                                 double        alpha,
                                 double        ms_max,
                                 const double *hd_r,
                                 const double *hd_i,
                                 const double *cos_wd,
                                 const double *sin_wd);
    int      mopt_grid_alloc(MOPT_GRID *gr, uint32_t nf_comb);
    void     mopt_grid_free(MOPT_GRID *gr);
    uint32_t mopt_build_grid(MOPT_GRID    *gr,
                             const float  *h_taps,
                             uint32_t      ntaps,
                             double        lat_fr,
                             double        alpha_min,
                             double        alpha_max,
                             double        ms_max,
                             const double *w_comb,
                             uint32_t      nf,
                             const double *w_dense,
                             const double *cos_wd,
                             const double *sin_wd);
    void     mopt_update_grid_weights(MOPT_GRID            *gr,
                                      const MOPT_FREQ_GEOM *fg,
                                      float                 lam_dm,
                                      float                 lam_slew);

    int  mopt_freq_geom_init(MOPT_FREQ_GEOM *fg, double fs_cur, uint32_t slice_len);
    void mopt_freq_geom_free(MOPT_FREQ_GEOM *fg);

    int  mopt_state_alloc(MOPT_STATE *st,
                          uint32_t    NBmode,
                          uint32_t    slice_len,
                          uint32_t    nf_comb,
                          int         has_wfs,
                          int         pf_cfg_en);
    void mopt_state_free(MOPT_STATE *st);
    void mopt_state_reset_stats(MOPT_STATE *st);

    /* ---- modalopt_psd.c ---- */

    int mopt_ingest_dec_rings(MOPT_STATE           *st,
                              const MOPT_FREQ_GEOM *fg,
                              uint32_t              ns_ol,
                              int                   slice_has_pfres,
                              const float          *pfstat_arr,
                              int                   pfstat_live,
                              int                   user_reset,
                              int                   reg_switch_now,
                              uint32_t             *n_dec_add_out);

    void mopt_compute_slice_psd(MOPT_STATE           *st,
                                const MOPT_FREQ_GEOM *fg,
                                uint32_t              ns_ol,
                                int                   any_pf_active);

    uint32_t mopt_eval_ringing_guard(MOPT_STATE     *st,
                                     const MOPT_CFG *cfg,
                                     uint32_t        ns_wfs);

    int mopt_eval_recvar_anomaly(MOPT_STATE     *st,
                                 const MOPT_CFG *cfg,
                                 const float    *recvar_arr,
                                 int             use_rv,
                                 const float    *mwfs_arr);

    int mopt_check_regime_change(MOPT_STATE     *st,
                                 const MOPT_CFG *cfg,
                                 int             use_rv,
                                 uint32_t        ring_now_cnt,
                                 uint32_t        n_dec_add);

    void mopt_update_psd_ema(MOPT_STATE           *st,
                             const MOPT_CFG       *cfg,
                             const MOPT_FREQ_GEOM *fg,
                             uint32_t              ns_ol,
                             int                   reset_now,
                             int                   user_reset,
                             uint32_t              n_dec_add);

    /* ---- modalopt_cost.c ---- */

    void mopt_compute_costs_and_eb(MOPT_STATE           *st,
                                   const MOPT_CFG       *cfg,
                                   const MOPT_FREQ_GEOM *fg,
                                   const MOPT_GRID      *grid,
                                   const MOPT_KERN      *kern,
                                   int                   any_pf_active,
                                   int                   any_d_lam,
                                   const float          *pfmat_arr,
                                   uint32_t              pfmat_stride,
                                   int                   pfmat_live,
                                   MOPT_COST_VIEWS      *views_out);

    /* ---- modalopt_select.c ---- */

    double mopt_select_and_smooth(MOPT_STATE            *st,
                                  const MOPT_CFG        *cfg,
                                  const MOPT_FREQ_GEOM  *fg,
                                  const MOPT_GRID       *grid,
                                  const MOPT_COST_VIEWS *views,
                                  int                    any_pf_active,
                                  int                    use_rv,
                                  int                    reset_now,
                                  int                    reg_switch_now,
                                  uint64_t               n_updates,
                                  const float           *og_arr,
                                  const float           *mwfs_arr,
                                  const float           *recgain_arr,
                                  int                    use_rg,
                                  const float           *lim_arr,
                                  const float           *pfmat_arr,
                                  uint32_t               pfmat_stride,
                                  int                    pfmat_live);

    /* ---- modalopt_diag_rot.c ---- */

    void mopt_compute_combined_diag(MOPT_STATE           *st,
                                    const MOPT_CFG       *cfg,
                                    const MOPT_FREQ_GEOM *fg,
                                    const MOPT_KERN      *kern,
                                    int                   any_pf_active,
                                    const float          *pfmat_arr,
                                    uint32_t              pfmat_stride,
                                    int                   pfmat_live,
                                    const float          *mg_live_arr,
                                    const float          *mm_live_arr,
                                    const float          *mpf_live_arr);

    int  mopt_rot_init(MOPT_ROT_STATE *rot,
                       uint32_t        rot_M,
                       uint32_t        slice_len,
                       uint32_t        nf_hi_all,
                       const float    *g_pub_init,
                       const float    *a_pub_init);
    void mopt_rot_free(MOPT_ROT_STATE *rot);
    void mopt_rot_solve_step(MOPT_ROT_STATE       *rot,
                             const MOPT_CFG       *cfg,
                             const MOPT_FREQ_GEOM *fg,
                             const MOPT_GRID      *grid,
                             const float          *tmp_ol,
                             uint32_t              NBmode,
                             uint32_t              ns_ol);

#ifdef __cplusplus
}
#endif

#endif /* CACAO_AOLOOPCONTROL_MODALOPT_INTERNAL_H */
