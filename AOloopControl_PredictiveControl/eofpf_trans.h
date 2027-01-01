// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    eofpf_trans.h
 * @brief   Analytically continued modal translation operators (Dx, Dy) and block-free
 *          [Self, Dx, Dy] predictive filter solver for cacaopc-mkEOFPF / applyEOFPF.
 */

#ifndef CACAO_AOLOOPCONTROL_PC_EOFPF_TRANS_H
#define CACAO_AOLOOPCONTROL_PC_EOFPF_TRANS_H

#include <stddef.h>
#include <stdint.h>

#include "AOloopControl_PredictiveControl/eofpf_internal.h"

#ifdef __cplusplus
extern "C"
{
#endif

#define EOFPF_TRANS_MAX_K   256u
#define EOFPF_TRANS_MAX_NLO 32u

    /**
     * Static sparse modal translation operators (Dx, Dy) with shared top-K column indices per row.
     * Built once from CMmodesDM.fits + dmmask.fits via von Karman RKHS analytical continuation
     * across spiders, central obstruction, and pupil edges.
     */
    typedef struct
    {
        int       ready;
        uint32_t  n_modes;   /* Number of modes M covered by (Dx, Dy) */
        uint32_t  K;         /* Sparse nonzeros per row (<= M) */
        uint32_t *col_idx;   /* [M * K] sorted column indices in [0 .. M-1] */
        float    *dx_w;      /* [M * K] Dx weights */
        float    *dy_w;      /* [M * K] Dy weights */
        float    *row_dx_n2; /* [M] ||Dx[m,:]||_2^2 for scale-aware norm guard */
        float    *row_dy_n2; /* [M] ||Dy[m,:]||_2^2 for scale-aware norm guard */
    } EOFPF_TRANS_OPS;

    /**
     * Extended-memory & multi-regime Gram library for block-free [Self, Dx, Dy] EOF
     * (per-mode D_m = 3*P symmetric Grams + optional N_lo low-order core).
     */
    typedef struct
    {
        uint32_t eff_modes;
        uint32_t P;
        uint32_t D_m;    /* 3 * P */
        uint32_t n_lo;   /* Optional coupled low-order core size (0..32) */
        uint32_t k_max;  /* Max regime anchors (1..EOFPF_REG_MAX_K) */
        uint32_t k_used; /* Active anchors */
        uint32_t cur_k;  /* Last assigned anchor */

        double   desc[EOFPF_REG_MAX_K][EOFPF_REG_DIM];
        double   w_eff[EOFPF_REG_MAX_K];
        double   y2_sum[EOFPF_REG_MAX_K];
        double   zoh2_sum[EOFPF_REG_MAX_K];
        uint64_t cum_frames[EOFPF_REG_MAX_K];
        uint32_t n_assigns[EOFPF_REG_MAX_K];
        uint64_t first_frame[EOFPF_REG_MAX_K];
        uint32_t last_visit[EOFPF_REG_MAX_K];
        uint32_t visit_seq;
        double   desc_scale[EOFPF_REG_DIM];
        uint8_t  desc_mode[EOFPF_REG_MAX_K];

        /* Per-anchor flat storage:
         *   G[k]    : [eff_modes * D_m * D_m]  (3P x 3P per mode, [Self, Gx, Gy])
         *   R[k]    : [eff_modes * D_m]        (3P x 1 per mode)
         *   G_lo[k] : [(n_lo*P) * (n_lo*P)]    shared low-order position Gram (if n_lo > 0)
         *   R_lo[k] : [(n_lo*P) * n_lo]        shared low-order cross-cov
         *   G_lg[k] : [n_lo * (n_lo*P) * (2*P)] cross Gram between low-order a and (Gx, Gy) */
        double *G[EOFPF_REG_MAX_K];
        double *R[EOFPF_REG_MAX_K];
        double *G_lo[EOFPF_REG_MAX_K];
        double *R_lo[EOFPF_REG_MAX_K];
        double *G_lg[EOFPF_REG_MAX_K];
    } EOFPF_TRANS_GRAM;

    /**
     * Reusable history & staging buffers for translation-mode mkEOFPF.
     */
    typedef struct
    {
        uint32_t cap_train;
        uint32_t NBmode;
        uint32_t eff_modes;
        uint32_t P;
        uint32_t n_lo;
        float   *hist_gx;    /* [cap_train * NBmode] */
        float   *hist_gy;    /* [cap_train * NBmode] */
        float   *w_lo_stage; /* [n_lo * (n_lo * P)] position-space low-order cross weights */
    } EOFPF_TRANS_WS;

    /**
     * Multi-layer physical wind-speed-anchored Bayesian Gram prior in [Self, Dx, Dy] space.
     * Precomputes normalized 2D von Karman modal power density sm_unit[M * nf] once at init;
     * live mlt-windlayers updates populate 6 compact lag-correlation arrays [M * 2P].
     */
    typedef struct
    {
        int      ready;
        int      has_layers;
        int      has_wl_layers; /* 1 when populated from external wl_layers SHM */
        uint32_t n_modes;
        uint32_t P;
        uint32_t npad;
        uint32_t nf;
        double   dx;
        double   l0_m;
        float   *sm_unit; /* [n_modes * nf] normalized |W_m(f)|^2 P_vK(f) */
        double  *fx;      /* [nf] cycles/m */
        double  *fy;      /* [nf] cycles/m */
        double  *wx_act;  /* [nf] 2*pi*fx*dx [rad/act] */
        double  *wy_act;  /* [nf] 2*pi*fy*dx [rad/act] */
        float   *c_ss;    /* [n_modes * 2*P] lag autocov (0..P-1, lat+0..lat+P-1) */
        float   *c_sx;    /* [n_modes * 2*P] E[a(t+tau) Dx(t)] */
        float   *c_sy;    /* [n_modes * 2*P] E[a(t+tau) Dy(t)] */
        float   *c_xx;    /* [n_modes * 2*P] E[Dx(t+tau) Dx(t)] */
        float   *c_xy;    /* [n_modes * 2*P] E[Dx(t+tau) Dy(t)] */
        float   *c_yy;    /* [n_modes * 2*P] E[Dy(t+tau) Dy(t)] */
        float   *c_vs;    /* [n_modes * P] E[a_dot(t+lat+k)*dt * a(t)] */
        float   *c_vx;    /* [n_modes * P] E[a_dot(t+lat+k)*dt * Dx(t)] */
        float   *c_vy;    /* [n_modes * P] E[a_dot(t+lat+k)*dt * Dy(t)] */
        double   vbar_x;
        double   vbar_y;
        double   v_std;
        double   static_frac;
        int      n_layers;
        /* Optional upstream Stage-1 closed-loop rejection weighting (0=off / open-loop vK) */
        double   up_bw_hz;
        double   up_lat_s;
        double   up_floor;
    } EOFPF_TRANS_PHYS;

    /* ---- eofpf_trans.c: RKHS analytical continuation & sparse (Dx, Dy) I/O + apply ---- */

    void eofpf_trans_free(EOFPF_TRANS_OPS *ops);

    int eofpf_trans_build_from_dmmodes(EOFPF_TRANS_OPS *ops,
                                       const char      *dmmodes_path,
                                       const char      *dmmask_path,
                                       uint32_t         nbmode,
                                       uint32_t         k_req,
                                       float            pup_diam,
                                       float            dm_dx,
                                       float            l0_m);

    int eofpf_trans_save_fits(const EOFPF_TRANS_OPS *ops, const char *path);

    int eofpf_trans_load_fits(EOFPF_TRANS_OPS *ops, const char *path, uint32_t nbmode);

    int eofpf_trans_from_shm_array(EOFPF_TRANS_OPS *ops,
                                   const float     *arr,
                                   uint32_t         K,
                                   uint32_t         M);

    void eofpf_trans_to_shm_array(const EOFPF_TRANS_OPS *ops, float *arr);

    void eofpf_trans_apply_frame(const EOFPF_TRANS_OPS *ops,
                                 const float           *a_in,
                                 uint32_t               nbmode,
                                 float                 *gx_out,
                                 float                 *gy_out,
                                 int                    nthreads);

    void eofpf_trans_apply_batch(const EOFPF_TRANS_OPS *ops,
                                 const float           *a_fm,
                                 uint32_t               n_frames,
                                 uint32_t               nbmode,
                                 float                 *gx_fm,
                                 float                 *gy_fm);

    /* ---- eofpf_trans_phys.c: multi-layer physical wind-speed-anchored Gram prior ---- */

    int  eofpf_trans_phys_init(EOFPF_TRANS_PHYS *tp,
                               const char       *dmmodes_path,
                               const char       *dmmask_path,
                               uint32_t          eff_modes,
                               uint32_t          P,
                               float             pup_diam,
                               float             dm_dx,
                               float             l0_m);
    void eofpf_trans_phys_free(EOFPF_TRANS_PHYS *tp);
    void eofpf_trans_phys_set_upstream(EOFPF_TRANS_PHYS *tp, double up_bw_hz, double up_lat_s);
    int  eofpf_trans_phys_update_layers(EOFPF_TRANS_PHYS *tp,
                                        const float      *wl_tbl,
                                        uint32_t          ncol,
                                        uint32_t          nrow,
                                        float             lat_fr,
                                        float             frate_hz,
                                        int              *wind_switched_out);
    int  eofpf_trans_phys_update_bulk_vel(EOFPF_TRANS_PHYS *tp,
                                          double            vx_mps,
                                          double            vy_mps,
                                          float             lat_fr,
                                          float             frate_hz);
    int  eofpf_trans_phys_assemble_mode(const EOFPF_TRANS_PHYS *tp,
                                        uint32_t                m,
                                        const double           *G_emp_m,
                                        uint32_t                ld_emp,
                                        double                  w_emp,
                                        double                 *G_phys_out,
                                        double                 *R_phys_out);
    int  eofpf_trans_phys_assemble_vel_mode(const EOFPF_TRANS_PHYS *tp,
                                            uint32_t                m,
                                            double                  c0_s,
                                            double                  r1_s,
                                            double                  c0_x,
                                            double                  r1_x,
                                            double                  c0_y,
                                            double                  r1_y,
                                            double                  n_obs,
                                            double                 *G_vel_out,
                                            double                 *R_vel_out);

    /* ---- eofpf_trans_solver.c: block-free [Self, Dx, Dy] Gram, solver & OOS ---- */

    int  eofpf_trans_ws_alloc(EOFPF_TRANS_WS *tws,
                              uint32_t        cap_train,
                              uint32_t        NBmode,
                              uint32_t        eff_modes,
                              uint32_t        P,
                              uint32_t        n_lo);
    void eofpf_trans_ws_free(EOFPF_TRANS_WS *tws);

    int  eofpf_trans_gram_init(EOFPF_TRANS_GRAM *tg,
                               uint32_t          eff_modes,
                               uint32_t          P,
                               uint32_t          n_lo,
                               uint32_t          k_max);
    void eofpf_trans_gram_free(EOFPF_TRANS_GRAM *tg);
    void eofpf_trans_gram_set_scales(EOFPF_TRANS_GRAM *tg, const double scales[EOFPF_REG_DIM]);
    void eofpf_trans_gram_discount_all(EOFPF_TRANS_GRAM *tg, double factor);

    void eofpf_trans_ingest_chunk(const EOFPF_SOLVER_CFG *cfg,
                                  const EOFPF_WORKSPACE  *ws,
                                  const EOFPF_TRANS_WS   *tws,
                                  EOFPF_TRANS_GRAM       *tg,
                                  const float            *hist_x,
                                  uint32_t                n_valid,
                                  uint32_t                n_added,
                                  const double            desc_now[EOFPF_REG_DIM],
                                  uint8_t                 cur_desc_mode,
                                  uint64_t                total_in_frames,
                                  EOFPF_REG_TRACKER      *trk);

    int eofpf_trans_solve_all(const EOFPF_SOLVER_CFG *cfg,
                              const EOFPF_WORKSPACE  *ws,
                              const EOFPF_TRANS_OPS  *tops,
                              EOFPF_TRANS_WS         *tws,
                              const EOFPF_TRANS_GRAM *tg,
                              EOFPF_TRANS_PHYS       *tphys,
                              const double            desc_now[EOFPF_REG_DIM],
                              const float            *hist_x,
                              uint32_t                n_valid,
                              uint32_t                n_added,
                              double                  lo_perp_mult,
                              float                  *w_stage_out,
                              float                  *w_lo_stage_out,
                              float                  *w_vel_stage_out,
                              EOFPF_SOLVE_STATS      *stats_out);

    int eofpf_trans_eval_oos(const EOFPF_SOLVER_CFG *cfg,
                             EOFPF_WORKSPACE        *ws,
                             const EOFPF_TRANS_OPS  *tops,
                             const EOFPF_TRANS_WS   *tws,
                             const EOFPF_DM_KERN    *dm_kern,
                             const float            *pf_mat,
                             const float            *pf_lo_mat,
                             uint32_t                n_lo,
                             uint32_t                t_start,
                             uint32_t                t_end,
                             uint32_t                P_need,
                             int                     compute_rho,
                             float                   prev_rms_pred,
                             EOFPF_OOS_METRICS      *out);

    int eofpf_trans_eval_live_oos(const EOFPF_SOLVER_CFG *cfg,
                                  EOFPF_WORKSPACE        *ws,
                                  const EOFPF_TRANS_OPS  *tops,
                                  const EOFPF_TRANS_WS   *tws,
                                  const EOFPF_DM_KERN    *dm_kern,
                                  const float            *cur_pf,
                                  const float            *cur_pf_lo,
                                  uint32_t                n_lo,
                                  uint32_t                eof_active,
                                  uint32_t                n_valid,
                                  uint32_t                n_added,
                                  float                   prev_rms_pred,
                                  EOFPF_OOS_METRICS      *out);

    int eofpf_trans_check_publish_guard(const EOFPF_SOLVER_CFG  *cfg,
                                        EOFPF_WORKSPACE         *ws,
                                        const EOFPF_TRANS_OPS   *tops,
                                        const EOFPF_TRANS_WS    *tws,
                                        const EOFPF_DM_KERN     *dm_kern,
                                        const EOFPF_OOS_METRICS *live_oos,
                                        uint32_t                 n_lo,
                                        uint64_t                 n_updates,
                                        int                      wind_switched_now,
                                        float                   *alpha_io,
                                        uint64_t                *oos_rejects_io);

    int32_t eofpf_trans_update_regime_tables(const EOFPF_SOLVER_CFG *cfg,
                                             const EOFPF_TRANS_GRAM *tg,
                                             const double            desc_now[EOFPF_REG_DIM],
                                             uint8_t                 cur_desc_mode,
                                             uint32_t                n_valid,
                                             uint64_t                total_in_frames,
                                             uint32_t                eof_active,
                                             float                   w_prior_eff,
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

#endif /* CACAO_AOLOOPCONTROL_PC_EOFPF_TRANS_H */
