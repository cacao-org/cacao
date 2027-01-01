// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    eofpf_internal.h
 * @brief   Internal shared types, math helpers, and module contracts for cacaopc-mkEOFPF.
 */

#ifndef CACAO_AOLOOPCONTROL_PC_EOFPF_INTERNAL_H
#define CACAO_AOLOOPCONTROL_PC_EOFPF_INTERNAL_H

#include <math.h>
#include <stddef.h>
#include <stdint.h>

#include "AOloopControl_PredictiveControl/eoflin_phys.h"
#include "AOloopControl_PredictiveControl/regime_validity.h"

#ifdef __cplusplus
extern "C"
{
#endif

#define EOFPF_MAX_ORDER 64
#define EOFPF_MAX_BLOCK 512

    /**
     * Immutable per-iteration snapshot of mkEOFPF solver & regime parameters.
     * Eliminates direct reads of file-scope FPS globals inside numerical solvers.
     */
    typedef struct
    {
        /* Dimensions & latency */
        uint32_t NBmode;
        uint32_t eff_modes;
        uint32_t P;
        uint32_t P_diag;
        uint32_t P_diff_cfg;
        uint32_t diag_tail;
        uint32_t B;
        uint32_t stride;
        float    lat_fr;
        uint32_t lat_i;
        double   lat_a;

        /* Mode toggles & Filtered-X */
        int      trans_mode;
        int      use_fx;
        uint32_t fx_t0;
        int      use_diff_basis;
        uint32_t n_diff_eff;
        int      mr_on;
        int      zoh_ridge;
        double   zoh_decay;
        int      oos_guard;

        /* Regularization & norm/DC bounds */
        double reg_raw;        /* raw p_reglambda (for gram xfer/merge/bw ladder) */
        double reg_init;       /* clamped EOF Tikhonov lambda */
        double diag_reg;       /* clamped bootstrap diag AR lambda */
        double max_norm2;      /* clamped EOF p95 row norm^2 cap */
        double max_norm2_raw;  /* raw p_maxnorm2 (for legacy diff_loworder check) */
        double diag_max_norm2; /* clamped bootstrap diag norm^2 cap */
        double max_dc;         /* clamped self-DC gain ceiling */
        double max_dc_raw;     /* raw p_maxdcgain (for legacy diff_loworder check) */
        double spec_off_ratio; /* off-diag spectral norm ratio (<= 1.0 disables) */
        double diff_reg;       /* clamped legacy diff-space lambda */
        double diff_reg_raw;   /* raw p_diff_reg (for unified diff tail check) */
        double diff_max_norm2; /* clamped diff-space position-equivalent norm^2 cap */
        double diff_max_dc;    /* clamped diff-space self-DC ceiling */
        double vel_reg_mult;   /* multi-rate velocity ridge multiplier */
        double vel_max_norm2;  /* multi-rate velocity row norm^2 cap */

        /* Physics prior & regime-weighted Gram */
        int    phys_active;
        double n_prior;
        int    use_gram;
        double gram_halflife;
        double regime_kappa;
        double regime_bw;
        double regime_rlim;
        int    regime_merge;
        int    regime_metric_adapt;
        int    regime_bw_adapt;
        double regime_merge_thresh;
        double regime_merge_tau;
        float  loopgain;
        float  frate_hz;
    } EOFPF_SOLVER_CFG;

    /**
     * Reusable heap buffers allocated once per mkEOFPF run.
     */
    typedef struct
    {
        uint32_t cap_train;
        uint32_t max_slice_frames;
        uint32_t NBmode;
        uint32_t stride;
        size_t   D_max;
        int      has_fx;

        float  *hist_fm;
        float  *hist_fx;
        float  *u_oos_buf;
        float  *y_oos_buf;
        float  *w_stage;
        float  *w_vel_stage;
        float  *tmp_in;

        double *X_blk;
        double *Y_blk;
        double *G_blk;
        double *A_blk;
        double *R_blk;
        double *W_blk;
        double *GW;
    } EOFPF_WORKSPACE;

    typedef struct
    {
        int      valid;
        uint32_t t_start;
        uint32_t t_end;
        uint32_t P_need;
        float    rms_zoh;
        float    rms_pred;
        float    var_red_pct;
        float    overfit_ratio;
        float    rho_d_b0;
    } EOFPF_OOS_METRICS;

    typedef struct
    {
        double sum_var_ol;
        double sum_var_zoh;
        double sum_var_pred;
        double sum_var_vel;
        double sum_e_tot;
        double sum_e_off;
        double w_eff_b0;
        double n_prior_eff;
        float  last_lam;
    } EOFPF_SOLVE_STATS;

    typedef struct
    {
        uint32_t regime_k;
        int32_t  regime_cur_k;
        uint32_t regime_merges;
        float    regime_eff_bw;
        float    regime_best_mr;
        uint32_t regime_k5;
        uint64_t total_g_rows;
        uint32_t frames_in_reg;
        int32_t  prev_reg_k;
    } EOFPF_REG_TRACKER;

    /* ---- Small shared inline math utilities ---- */

    static inline int eofpf_cmp_double_asc(const void *a, const void *b)
    {
        double da = *(const double *) a;
        double db = *(const double *) b;
        return (da > db) - (da < db);
    }

    /* 4-point Catmull-Rom cubic interpolation of PSOL history at continuous frame coordinate t_f. */
    static inline double eofpf_eval_cr_sample(const float *hist_fm,
                                              uint32_t     n_valid,
                                              uint32_t     NBmode,
                                              uint32_t     m,
                                              double       t_f)
    {
        int64_t n  = (int64_t) n_valid;
        int64_t i1 = (int64_t) floor(t_f);
        double  u  = t_f - (double) i1;
        if (i1 < 0)
        {
            i1 = 0;
            u  = 0.0;
        }
        if (i1 >= n)
        {
            i1 = n - 1;
            u  = 0.0;
        }
        int64_t i0 = (i1 > 0) ? (i1 - 1) : 0;
        int64_t i2 = (i1 + 1 < n) ? (i1 + 1) : (n - 1);
        int64_t i3 = (i1 + 2 < n) ? (i1 + 2) : (n - 1);

        double p0 = (double) hist_fm[(size_t) i0 * NBmode + m];
        double p1 = (double) hist_fm[(size_t) i1 * NBmode + m];
        double p2 = (double) hist_fm[(size_t) i2 * NBmode + m];
        double p3 = (double) hist_fm[(size_t) i3 * NBmode + m];
        double u2 = u * u;
        double u3 = u2 * u;
        return 0.5 * ((2.0 * p1) + (-p0 + p2) * u +
                      (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * u2 +
                      (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * u3);
    }

    static inline double eofpf_eval_cr_vel_target(const float *hist_fm,
                                                  uint32_t     n_valid,
                                                  uint32_t     NBmode,
                                                  uint32_t     m,
                                                  double       t_center)
    {
        return eofpf_eval_cr_sample(hist_fm, n_valid, NBmode, m, t_center + 0.5) -
               eofpf_eval_cr_sample(hist_fm, n_valid, NBmode, m, t_center - 0.5);
    }

    static inline double eofpf_eval_lerp_sample(const float *hist_fm,
                                                uint32_t     n_valid,
                                                uint32_t     NBmode,
                                                uint32_t     m,
                                                double       t_f)
    {
        int64_t n  = (int64_t) n_valid;
        int64_t i0 = (int64_t) floor(t_f);
        double  u  = t_f - (double) i0;
        if (i0 < 0)
        {
            i0 = 0;
            u  = 0.0;
        }
        if (i0 >= n)
        {
            i0 = n - 1;
            u  = 0.0;
        }
        int64_t i1 = (i0 + 1 < n) ? (i0 + 1) : (n - 1);
        double  p0 = (double) hist_fm[(size_t) i0 * NBmode + m];
        double  p1 = (double) hist_fm[(size_t) i1 * NBmode + m];
        return p0 + u * (p1 - p0);
    }

    /* Strictly-future causal velocity target for multi-rate training: when !use_fx,
     * never touches hist_fm[<= tk], eliminating white-noise target-to-regressor leakage
     * that flips velocity sign on faint stars when lat_fr < 2.5 frames. */
    static inline double eofpf_eval_causal_vel_target(const float *hist_fm,
                                                      uint32_t     n_valid,
                                                      uint32_t     NBmode,
                                                      uint32_t     m,
                                                      uint32_t     tk,
                                                      double       t_center,
                                                      int          use_fx)
    {
        if (use_fx || t_center >= (double) tk + 2.5)
        {
            return eofpf_eval_cr_vel_target(hist_fm, n_valid, NBmode, m, t_center);
        }
        if (t_center >= (double) tk + 1.5)
        {
            return eofpf_eval_lerp_sample(hist_fm, n_valid, NBmode, m, t_center + 0.5) -
                   eofpf_eval_lerp_sample(hist_fm, n_valid, NBmode, m, t_center - 0.5);
        }
        uint32_t i1 = (tk + 1u < n_valid) ? (tk + 1u) : (n_valid - 1u);
        uint32_t i2 = (tk + 2u < n_valid) ? (tk + 2u) : (n_valid - 1u);
        uint32_t i3 = (tk + 3u < n_valid) ? (tk + 3u) : (n_valid - 1u);
        double   d  = t_center - (double) (tk + 1u);
        double   p1 = (double) hist_fm[(size_t) i1 * NBmode + m];
        double   p2 = (double) hist_fm[(size_t) i2 * NBmode + m];
        double   p3 = (double) hist_fm[(size_t) i3 * NBmode + m];
        return (d - 1.5) * p1 + (2.0 - 2.0 * d) * p2 + (d - 0.5) * p3;
    }

    /* Populate unit-DC geometric-decay ZOH/EWMA ridge prior weights of length P. */
    static inline void eofpf_fill_zoh_prior_weights(uint32_t P, double a_z, double *w_out)
    {
        if (a_z > 1.0e-4 && a_z < 0.95 && P > 1u)
        {
            double w_sum = 0.0;
            double pw    = 1.0;
            for (uint32_t k = 0; k < P; k++)
            {
                w_sum += pw;
                pw    *= a_z;
            }
            pw = 1.0 / w_sum;
            for (uint32_t k = 0; k < P; k++)
            {
                w_out[k] = pw;
                pw      *= a_z;
            }
        }
        else
        {
            for (uint32_t k = 0; k < P; k++)
            {
                w_out[k] = (k == 0u) ? 1.0 : 0.0;
            }
        }
    }

    /* ---- eofpf_diff_solver.c ---- */

    void eofpf_unfold_diff_cols_to_pos(const double *alpha_vec,
                                       const double *V,
                                       uint32_t      P,
                                       uint32_t      b,
                                       double       *W_pos);

    int eofpf_solve_unified_diff_block(const EOFPF_SOLVER_CFG *cfg,
                                       const double           *G_blk,
                                       const double           *R_blk,
                                       uint32_t                P,
                                       uint32_t                b,
                                       uint32_t                diag_tail,
                                       const float            *hist_x,
                                       const float            *hist_fm,
                                       int                     use_fx,
                                       uint32_t                fx_t0,
                                       uint32_t                NBmode,
                                       uint32_t                s0,
                                       uint32_t                n_valid,
                                       uint32_t                max_tail_rows,
                                       uint32_t                lat_i,
                                       double                  lat_a,
                                       double                  w_emp,
                                       double                  w_tot,
                                       double                  reg_init,
                                       double                  max_norm2,
                                       double                  max_dc,
                                       double                 *W_pos_out,
                                       double                 *W_tail_out,
                                       double                 *lam_used_out,
                                       double                 *blk_mse_out);

    void eofpf_diff_blend_phys_prior(const EOFPF_PHYS_PRIOR *phys,
                                     uint32_t                blk,
                                     uint32_t                P,
                                     uint32_t                b,
                                     double                  w_emp,
                                     double                  n_prior,
                                     double                 *G_blk,
                                     double                 *R_blk,
                                     double                 *A_scratch,
                                     double                 *W_scratch,
                                     double                 *prior_y2_out,
                                     double                 *w_prior_out);

    /* ---- eofpf_diag_solver.c ---- */

    void eofpf_solve_diag_bootstrap(const EOFPF_SOLVER_CFG *cfg,
                                    const float            *hist_x,
                                    const float            *hist_y,
                                    uint32_t                m_start,
                                    uint32_t                m_end,
                                    uint32_t                n_valid,
                                    float                  *w_stage,
                                    float                  *w_vel_stage,
                                    double                 *out_var_ol,
                                    double                 *out_var_zoh,
                                    double                 *out_var_pred);

    void eofpf_solve_diff_loworder(const EOFPF_SOLVER_CFG *cfg,
                                   const float            *hist_x,
                                   const float            *hist_y,
                                   uint32_t                n_diff,
                                   uint32_t                n_valid,
                                   int                     couple,
                                   float                  *w_stage,
                                   double                 *out_var_ol,
                                   double                 *out_var_zoh,
                                   double                 *out_var_pred,
                                   double                 *out_e_tot,
                                   double                 *out_e_off);

    /* ---- eofpf_block_solver.c ---- */

    void eofpf_block_spec_norm(const double *W_blk,
                               uint32_t      P,
                               uint32_t      b,
                               double       *rho_blk_out,
                               double       *rho_diag_out);

    void eofpf_assemble_block_gram(const EOFPF_SOLVER_CFG *cfg,
                                   EOFPF_WORKSPACE        *ws,
                                   const EOFPF_GRAM_STATE *gstate,
                                   const RV_BW_LADDER     *bw_lad,
                                   const double            desc_now[EOFPF_REG_DIM],
                                   const float            *hist_x,
                                   uint32_t                blk,
                                   uint32_t                s0,
                                   uint32_t                b,
                                   uint32_t                t0_idx,
                                   uint32_t                nrows,
                                   double                 *b_y2_out,
                                   double                 *b_zoh2_out,
                                   double                 *b_sum_y_out,
                                   double                 *w_emp_out,
                                   EOFPF_SOLVE_STATS      *stats);

    int eofpf_solve_pos_block(const EOFPF_SOLVER_CFG *cfg,
                              EOFPF_WORKSPACE        *ws,
                              uint32_t                b,
                              uint32_t                j_start,
                              double                  tr,
                              double                  w_emp,
                              double                  w_prior,
                              double                 *lam_used_out);

    void eofpf_accum_block_residual_and_pack(const EOFPF_SOLVER_CFG *cfg,
                                             EOFPF_WORKSPACE        *ws,
                                             const float            *hist_x,
                                             uint32_t                s0,
                                             uint32_t                b,
                                             uint32_t                j_start,
                                             uint32_t                t0_idx,
                                             uint32_t                nrows,
                                             double                  b_y2,
                                             double                  b_zoh2,
                                             const double           *b_sum_y,
                                             double                  prior_y2,
                                             double                  w_emp,
                                             double                  w_prior,
                                             double                  blk_mse_diff,
                                             const double           *W_tail_blk,
                                             EOFPF_SOLVE_STATS      *stats);

    void eofpf_solve_vel_block(const EOFPF_SOLVER_CFG *cfg,
                               EOFPF_WORKSPACE        *ws,
                               const float            *hist_x,
                               uint32_t                s0,
                               uint32_t                b,
                               uint32_t                n_valid,
                               uint32_t                t0_idx,
                               uint32_t                nrows_vel,
                               double                  lam_rel_used,
                               double                 *sum_var_vel_io);

    /* ---- eofpf_oos.c ---- */

    int eofpf_eval_filter_oos(const EOFPF_SOLVER_CFG *cfg,
                              EOFPF_WORKSPACE        *ws,
                              const EOFPF_DM_KERN    *dm_kern,
                              const float            *pf_mat,
                              int                     is_block_eof,
                              uint32_t                t_start,
                              uint32_t                t_end,
                              uint32_t                P_need,
                              int                     compute_rho,
                              float                   prev_rms_pred,
                              EOFPF_OOS_METRICS      *out);

    int eofpf_eval_live_oos(const EOFPF_SOLVER_CFG *cfg,
                            EOFPF_WORKSPACE        *ws,
                            const EOFPF_DM_KERN    *dm_kern,
                            const float            *cur_pf,
                            uint32_t                eof_active,
                            uint32_t                n_valid,
                            uint32_t                n_added,
                            float                   prev_rms_pred,
                            EOFPF_OOS_METRICS      *out);

    int eofpf_check_publish_guard(const EOFPF_SOLVER_CFG  *cfg,
                                  EOFPF_WORKSPACE         *ws,
                                  const EOFPF_DM_KERN     *dm_kern,
                                  const EOFPF_OOS_METRICS *live_oos,
                                  uint64_t                 n_updates,
                                  int                      wind_switched_now,
                                  float                   *alpha_io,
                                  uint64_t                *oos_rejects_io);

    /* ---- eofpf_regime_tlm.c ---- */

    void eofpf_compute_chunk_descriptor(const float            *hist_fm,
                                        uint32_t                NBmode,
                                        uint32_t                eff_modes,
                                        uint32_t                n_valid,
                                        uint32_t                n_added,
                                        const EOFPF_PHYS_PRIOR *phys,
                                        const float            *ext_reg_arr,
                                        uint32_t                ext_reg_len,
                                        double                  act_shift_fac,
                                        double                  desc_out[EOFPF_REG_DIM]);

    void eofpf_ingest_chunk_gram(const EOFPF_SOLVER_CFG *cfg,
                                 EOFPF_WORKSPACE        *ws,
                                 EOFPF_GRAM_STATE       *gstate,
                                 RV_BW_LADDER           *bw_lad,
                                 const float            *hist_x,
                                 uint32_t                n_valid,
                                 uint32_t                n_added,
                                 const double            desc_now[EOFPF_REG_DIM],
                                 uint8_t                 cur_desc_mode,
                                 uint64_t                total_in_frames,
                                 int                     wind_switched_now,
                                 float                  *xfer_out_arr,
                                 int                    *xfer_updated_out,
                                 EOFPF_REG_TRACKER      *trk);

    int32_t eofpf_update_regime_tables(const EOFPF_SOLVER_CFG *cfg,
                                       const EOFPF_GRAM_STATE *gstate,
                                       const RV_BW_LADDER     *bw_lad,
                                       const double            desc_now[EOFPF_REG_DIM],
                                       uint8_t                 cur_desc_mode,
                                       uint32_t                n_valid,
                                       uint64_t                total_in_frames,
                                       uint32_t                eof_active,
                                       float                   var_red_pct,
                                       float                   var_red_oos,
                                       float                   overfit_ratio,
                                       uint64_t                wl_switches,
                                       float                  *regtbl_arr,
                                       float                  *reghist_arr,
                                       uint32_t               *reghist_cnt_io);

#ifdef __cplusplus
}
#endif

#endif /* CACAO_AOLOOPCONTROL_PC_EOFPF_INTERNAL_H */
