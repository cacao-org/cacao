// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    mfilt_internal.h
 * @brief   Private layered contract between core modalfilter.c and Layer-1/Layer-2 add-ons
 */

#ifndef AOL_MFILT_INTERNAL_H
#define AOL_MFILT_INTERNAL_H

#include <math.h>
#include <stdint.h>
#include <stdio.h>

#include "milk_runnable.h"
#include "ImageStreamIO/ImageStruct.h"
#include "COREMOD_memory/COREMOD_memory.h"
#include "fps.h"
#include "processinfo.h"

#include "mfilt_fgate.h"

#define MFILT_NBDMTSTEP        64
#define MFILT_PFCBUFF_SIZE     32
#define MFILT_CMODES_MAX_M     256u
#define MFILT_CMODES_MAX_NOTCH 32u
#define MFILT_CMODES_MAX_P     128u
#define MFILT_CMODES_PSTRIDE   (4u + MFILT_CMODES_MAX_P)

/* ==============================================================================================
 * LAYER-1 ADD-ON STATES & CONFIGS
 * ============================================================================================== */

/* --- Dynamic FIR PSOL (2D diag / 3D MIMO impulse kernel) --- */
typedef struct
{
    int      ready;
    uint32_t mode;   /* 0=legacy 2-tap, 1=diag FIR, 2=MIMO FIR */
    uint32_t ntaps;
    uint32_t nmode;
    float   *H_diag; /* [ntaps * nmode] */
    float   *H_mimo; /* [ntaps * nmode * nmode] */
    uint8_t  tap_nz[MFILT_NBDMTSTEP];
    char     loaded_path[FUNCTION_PARAMETER_STRMAXLEN];
    int      prev_enable;
} MFILT_DYNPSOL_STATE;

/* --- Pseudo-Open-Loop (PSOL) reconstruction --- */
typedef struct
{
    float *mvalDMbuff;    /* [MFILT_NBDMTSTEP * NBmode] */
    float *mvalDMvelbuff; /* [MFILT_NBDMTSTEP * NBmode] */
    float *mvalDMOL;      /* [NBmode] */
    int    DMtstep;
    int    have_prev;
    IMGID  imgOLmval;
    IMGID  imgmWFSfact;
} MFILT_PSOL_STATE;

typedef struct
{
    float    latencyhardwfr;
    float    latencysoftwfr;
    float    psol_WFSfact;
    float    rg_floor;
    int      pf_mr_enable;
    uint32_t pf_mr_substeps;
    int      dyn_enable;
    const char *dyn_kernel_path;
    int64_t *dyn_reload_io;
    uint32_t *dyn_mode_out;
    uint32_t *dyn_ntaps_out;
    uint32_t *dyn_nmode_out;
} MFILT_PSOL_CFG;

typedef struct
{
    int   latint;
    float latfrac;
    float w_b1;
    int   next_tstep;
} MFILT_PSOL_FRAME;

/* --- Predictive Filter (PF) mixing & residual tracking --- */
typedef struct
{
    IMGID    imgmvalPF;
    IMGID    imgmvalPFvel;
    IMGID    imgDMtraj;
    IMGID    imgoutPFstat;
    IMGID    imgmPFmixfact;
    IMGID    imgmPFmix;
    IMGID    imgcbuff_mvalPF;
    int      semindex_PF;
    uint32_t PFcbuff_index;
    double  *mvalPFres;
    double  *mvalPFold;
    float   *pf_prev_mixf;
    float   *pf_prev_cmd;
    float    prev_pfmix;
    uint64_t prev_mpf_cnt0;
} MFILT_PF_STATE;

typedef struct
{
    int       pf_parallel;
    uint32_t  nbblock;
    uint32_t  maxwaitus;
    float     mixcoeff;
    float     leak;
    uint32_t  leak_start;
    int       mr_enable;
    float     mr_velgain;
    uint32_t  mr_substeps;
    float     psol_WFSfact;
    float     rg_floor;
    int       aux_enable;
    float     aux_fact;
    uint64_t *timeout_cnt_io;
} MFILT_PF_CFG;

/* --- Actuator-stroke / realized-OPD anti-windup (dmclip) --- */
typedef struct
{
    IMGID     imgDMclip;
    IMGID     imgDMact;
    IMGID     imgDMdef;
    IMGID     imgCMdm;
    int       ready;
    uint64_t  dmact_probe_cnt;
    uint64_t  dmdef_probe_cnt;
    uint32_t  npix;
    uint64_t  cm_cnt0;
    float    *inv_norm2;
    float    *pinv; /* [NBmode * npix] Tikhonov pseudoinverse */
    uint8_t  *cm_active;
    float    *raw;
    float    *aw;
    uint32_t *idx;
    float    *du;
} MFILT_DMCLIP_STATE;

typedef struct
{
    int         enable;
    float       maxstroke;
    float       gain;
    float       psol_gain;
    uint32_t    start;
    const char *dmstream;
    const char *actstream;
    const char *defstream;
    const char *cmstream;
    uint64_t   *clip_frames_io;
    float      *peak_um_io;
    float      *peak_deficit_um_io;
} MFILT_DMCLIP_CFG;

/* --- Decoupled Inner CMODES (rotated integrator + selective AR(P) notch) --- */
typedef struct
{
    IMGID    imgCmodesQ;
    IMGID    imgCmodesParams;
    char     q_name[STRINGMAXLEN_STREAMNAME];
    char     p_name[STRINGMAXLEN_STREAMNAME];
    uint64_t probe_cnt;
    uint64_t q_cnt0;
    uint64_t p_cnt0;
    uint32_t M;
    int      ready;
    int      was_on;
    int      has_q;
    int      has_params;
    float   *A_in;
    float   *A_out;
    float   *A_in_tmp;
    float   *A_out_tmp;
    float   *T_tmp;
    float   *params;
    float   *p_tmp;
    float   *u_rot;
    float   *e_outer;
    float   *e_rot;
    float   *u_outer;
    float   *prev_u;
    float   *z_ol;
    float   *dn_rot;
    float   *dm_notch;
    float   *H_ol;
    float   *H_tmp;
    uint32_t hist_head;
    uint32_t hist_fill;
} MFILT_CMODES_STATE;

typedef struct
{
    int       enable;
    int       rot_int;
    int       notch_enable;
    uint32_t  nbnotch;
    uint32_t  notch_order;
    float     max_notch;
    uint64_t *swaps_io;
    uint64_t *rejects_io;
    float    *orth_err_io;
    float    *notch_rms_io;
} MFILT_CMODES_CFG;

/* ==============================================================================================
 * LAYER-2 ADD-ON STATES & CONFIGS (CALIBRATION / PROBES & TELEMETRY / OFFLOAD)
 * ============================================================================================== */

typedef struct
{
    /* Online optical-gain exogenous probe */
    IMGID    imgmogprobew;
    float   *ogprobecmd;
    uint64_t ogprobe_rng;
    uint32_t ogprobe_hold_cnt;
    int      ogprobe_was_on;

    /* SelfRM modal poke state machine */
    IMGID    imgselfRM;
    float   *selfRMpokecmd;
    int      blockcnt;
    int      selfRMpokeparity;
    uint32_t selfRMiter;
    uint32_t selfRM_pokemode;
    uint32_t selfRM_pokecnt;
    float    selfRMpokesign;

    /* TestOL chirp latency & optical-gain identification */
    float   *psOL_probe;
    float   *psOL_wfs;
    float   *psOL_dm;
    uint32_t psOL_cap;
    float    testOL_pokecmd;
    uint32_t testOL_active_mode;
} MFILT_CALIB_STATE;

typedef struct
{
    int       og_enable;
    float     og_ampl;
    uint32_t  og_start;
    uint32_t  og_nbmode;
    uint32_t  og_stride;
    uint32_t  og_hold;
    int       comp_ol;
    int64_t  *testol_enable_io;
    int       testol_loop;
    float     testol_updategain;
    uint32_t  testol_mode;
    float     testol_ampl;
    uint32_t  testol_nbsample;
    uint32_t *testol_cnt_io;
    float     latencyhardwfr;
    float    *latencysoftwfr_io;
    float    *psol_wfsfact_io;
    int64_t  *selfrm_enable_io;
    uint32_t  selfrm_nbmode;
    float     selfrm_pokeampl;
    uint32_t  selfrm_zsize;
    uint32_t  selfrm_nbiter;
    uint32_t  selfrm_nbsettle;
    int       selfrm_savefits;
} MFILT_CALIB_CFG;

typedef struct
{
    /* Offload slow loop */
    IMGID    imgoffloadmgain;
    IMGID    imgoffloadmgainfact;
    IMGID    imgoffloadmmult;
    IMGID    imgoffloadmmultfact;
    IMGID    imgoffloadmlimit;
    IMGID    imgoffloadmlimitfact;
    IMGID    imgmvaloffloadDM;
    float    offload_valold[3];
    uint64_t offload_cntold[3];

    /* Telemetry double buffers & running modal ave/RMS stats */
    IMGID    imgtbuff_mvalDM;
    IMGID    imgtbuff_mvalWFS;
    IMGID    imgtbuff_mvalOL;
    IMGID    imgtbuff_mvalPFres;
    IMGID    imgtbuff_mvalprobe;
    uint32_t tbuff_alloc_size;
    uint32_t tbuffindex;
    int      tbuffslice;
    uint64_t stats_accum_cnt;

    double *mvalDMave;
    double *mvalDMrms;
    double *mvalWFSave;
    double *mvalWFSrms;
    double *mvalOLave;
    double *mvalOLrms;
    double *mvalPFresave;
    double *mvalPFresrms;
    double *autolimDMsigma;

    IMGID imgmvalDMave;
    IMGID imgmvalDMrms;
    IMGID imgmvalWFSave;
    IMGID imgmvalWFSrms;
    IMGID imgmvalOLave;
    IMGID imgmvalOLrms;
    IMGID imgmvalPFresave;
    IMGID imgmvalPFresrms;

    /* Single-mode burst telemetry log */
    uint64_t recburstsample;
    FILE    *fprec;
} MFILT_TLM_STATE;

/* ==============================================================================================
 * LAYER-0 CORE STATE (LEAKY INTEGRATOR + EMBEDDED ADD-ON SUB-STATES)
 * ============================================================================================== */

typedef struct
{
    uint32_t NBmode;

    /* Core modal integrator state & output buffers */
    float *mvalDMc;
    float *mvalout;
    float *mvaloutapply;
    float *mvalvelapply;

    /* Core gain / mult / limit / zeropoint / auxDM / recgain / DMf streams */
    IMGID    imgmgain;
    IMGID    imgmgainfact;
    IMGID    imgmmult;
    IMGID    imgmmultfact;
    IMGID    imgmlimit;
    IMGID    imgmlimitfact;
    IMGID    imgmzeropoint;
    IMGID    imgauxmDM;
    IMGID    imgmodevalDMf;
    uint64_t imgmodevalDMfcnt0old;
    IMGID    imgrecgain;
    char     recgain_name[STRINGMAXLEN_STREAMNAME];
    uint64_t recgain_probe_cnt;

    float    prev_loopgain;
    float    prev_loopmult;
    float    prev_looplimit;
    uint64_t prev_mgf_cnt0;
    uint64_t prev_mmf_cnt0;
    uint64_t prev_mlf_cnt0;
    double   modpha;

    /* Modal clip counters (incremented by core/cmodes/pf, flushed by tlm) */
    long *mlimitcntarray;
    long  modal_limit_counter;
    IMGID imgmlimitcntfrac;

    /* Layer-1 real-time control add-ons */
    MFILT_PSOL_STATE    psol;
    MFILT_DYNPSOL_STATE dynpsol;
    MFILT_PF_STATE      pf;
    MFILT_DMCLIP_STATE  dmclip;
    MFILT_CMODES_STATE  cmodes;
    MFILT_FGATE_STATE   fgate;

    /* Layer-2 calibration & telemetry add-ons */
    MFILT_CALIB_STATE calib;
    MFILT_TLM_STATE   tlm;
} MFILT_STATE;

/* ==============================================================================================
 * SHARED CORE HELPERS (defined in modalfilter.c)
 * ============================================================================================== */

static inline float mfilt_clamp_recgain(const float *recg, uint32_t mi, float rg_floor)
{
    if (recg == NULL)
    {
        return 1.0f;
    }
    float rg = recg[mi];
    if (!isfinite(rg) || rg < rg_floor)
    {
        return rg_floor;
    }
    if (rg > 4.0f)
    {
        return 4.0f;
    }
    return rg;
}

void mfilt_init_ones_if_all_zero(IMGID img, uint32_t n);

int mfilt_try_attach_shm(const char *sname, IMGID *out, IMAGE *imgarr, long nimg);

void mfilt_update_scaled(PROCESSINFO *processinfo,
                         IMGID       *out,
                         IMGID       *fact,
                         float        val,
                         float       *valold,
                         uint64_t    *cntold,
                         uint32_t     NBmode);

void mfilt_emit_dm_output(PROCESSINFO *processinfo,
                          MFILT_STATE *state,
                          IMAGE       *imgout,
                          int          pf_mr_enable,
                          int          pf_mr_pacer_out,
                          int          has_vel);

typedef struct
{
    uint64_t    loop_idx;
    int         use_recgain;
    const char *inrecgain;
    uint32_t    cmodes_nbmode;
    const char *fgate_infishdiag;
    const char *fgate_infishblk;
    const char *dmclip_dmstream;
    const char *dmclip_actstream;
    const char *dmclip_defstream;
    const char *dmclip_cmstream;
    uint64_t    ogprobe_seed;
    uint32_t    selfrm_zsize;
    uint32_t    tbuffsize;
} MFILT_INIT_CFG;

MFILT_STATE *mfilt_core_init(uint32_t              NBmode,
                             const MFILT_INIT_CFG *cfg,
                             const char           *fpsname,
                             IMAGE                *imgarr,
                             long                  nimg);

void mfilt_core_cleanup(MFILT_STATE *state);

void mfilt_core_zero(PROCESSINFO *processinfo, IMAGE *imgout, MFILT_STATE *state);

void mfilt_refresh_gml(MFILT_STATE *state,
                       uint32_t     NBmode,
                       float        loopgain,
                       float        loopmult,
                       float        looplimit);

/* ==============================================================================================
 * LAYER-1 ADD-ON INTERFACES
 * ============================================================================================== */

/* Dynamic FIR PSOL (mfilt_dynpsol.c) */
void mfilt_dynpsol_free(MFILT_DYNPSOL_STATE *dyn);
int  mfilt_dynpsol_load_kernel(PROCESSINFO         *processinfo,
                               MFILT_DYNPSOL_STATE *dyn,
                               uint32_t             NBmode,
                               const char          *raw_path);
void mfilt_dynpsol_sync(PROCESSINFO         *processinfo,
                        MFILT_DYNPSOL_STATE *dyn,
                        uint32_t             NBmode,
                        int                  enable,
                        const char          *kernel_path,
                        int64_t             *reload_io,
                        uint32_t            *mode_out,
                        uint32_t            *ntaps_out,
                        uint32_t            *nmode_out);
void mfilt_dynpsol_eval(const MFILT_DYNPSOL_STATE *dyn,
                        const float               *mvalDMbuff,
                        int                        DMtstep,
                        uint32_t                   NBmode,
                        float                     *mvalDMOL);

/* PSOL reconstruction (mfilt_psol.c) */
void   mfilt_psol_init(MFILT_PSOL_STATE *psol, uint32_t NBmode, uint64_t loop_idx);
void   mfilt_psol_reset(MFILT_PSOL_STATE *psol, uint32_t NBmode);
void   mfilt_psol_free(MFILT_PSOL_STATE *psol);
float *mfilt_psol_prev_dm_slot(MFILT_PSOL_STATE *psol, uint32_t NBmode);
void   mfilt_psol_reconstruct(PROCESSINFO          *processinfo,
                              MFILT_PSOL_STATE     *psol,
                              MFILT_DYNPSOL_STATE  *dyn,
                              const MFILT_PSOL_CFG *cfg,
                              uint32_t              NBmode,
                              const float          *wfs_in,
                              const float          *recg,
                              MFILT_PSOL_FRAME     *frame_out);
void   mfilt_psol_push_dm(MFILT_PSOL_STATE *psol,
                          uint32_t          NBmode,
                          const float      *mvaloutapply,
                          const float      *mvalvelapply,
                          int               next_tstep);

/* Predictive Filter mixing (mfilt_pf.c) */
void mfilt_pf_init(MFILT_PF_STATE *pf, uint32_t NBmode, uint64_t loop_idx);
void mfilt_pf_reset(MFILT_PF_STATE *pf, uint32_t NBmode);
void mfilt_pf_free(MFILT_PF_STATE *pf);
void mfilt_pf_bumpless_disengage(MFILT_PF_STATE *pf,
                                 uint32_t        NBmode,
                                 const float    *ml,
                                 float          *mvalDMc);
uint64_t mfilt_pf_drain_sem(MFILT_PF_STATE *pf);
void     mfilt_pf_get_delayed_ptrs(const MFILT_PF_STATE *pf,
                                   uint32_t              NBmode,
                                   int                   latint,
                                   const float         **pb0_out,
                                   const float         **pb1_out);
void     mfilt_pf_mix(MFILT_PF_STATE     *pf,
                      const MFILT_PF_CFG *cfg,
                      uint64_t            pf_cnt_before,
                      uint32_t            NBmode,
                      const float        *zpo,
                      const float        *mm,
                      const float        *ml,
                      const float        *aux,
                      const float        *mwfsf,
                      const float        *recg,
                      const float        *selfrm_poke,
                      const float        *og_probe,
                      int                 dmclip_active,
                      const float        *dmclip_aw,
                      int                 cm_notch_on,
                      uint32_t            cm_M,
                      const float        *cm_dm_notch,
                      float              *mvalDMc,
                      float              *mvalout,
                      float              *mvaloutapply,
                      float              *mvalvelapply,
                      long               *mlimitcntarray);
void     mfilt_pf_update_residual(MFILT_PF_STATE         *pf,
                                  const MFILT_PSOL_FRAME *pfr,
                                  uint32_t                NBmode,
                                  int                     use_pf,
                                  float                   mixcoeff,
                                  const float            *ol_out);

/* Actuator-stroke / realized-OPD anti-windup (mfilt_dmclip.c) */
void mfilt_dmclip_init(MFILT_DMCLIP_STATE     *dc,
                       const MFILT_DMCLIP_CFG *cfg,
                       uint32_t                NBmode,
                       uint64_t                loop_idx,
                       const char             *fpsname,
                       IMAGE                  *imgarr,
                       long                    nimg);
void mfilt_dmclip_free(MFILT_DMCLIP_STATE *dc);
int  mfilt_dmclip_step(MFILT_DMCLIP_STATE     *dc,
                       const MFILT_DMCLIP_CFG *cfg,
                       uint32_t                NBmode,
                       int                     comp_ol,
                       float                  *dm_prev,
                       float                  *mvalDMc,
                       const float            *mvalout,
                       long                   *mlimitcntarray,
                       IMAGE                  *imgarr,
                       long                    nimg);

/* Decoupled Inner CMODES (mfilt_cmodes.c) */
void mfilt_cmodes_init(MFILT_CMODES_STATE *cm,
                       uint32_t            NBmode,
                       uint64_t            loop_idx,
                       uint32_t            nbmode_param);
void mfilt_cmodes_reset(MFILT_CMODES_STATE *cm);
void mfilt_cmodes_free(MFILT_CMODES_STATE *cm);
void mfilt_cmodes_sync_external_dm(MFILT_CMODES_STATE *cm, const float *mvalDMc);
void mfilt_cmodes_integrator_step(PROCESSINFO            *processinfo,
                                  MFILT_CMODES_STATE     *cm,
                                  const MFILT_CMODES_CFG *cfg,
                                  int                     dmclip_active,
                                  const float            *dmclip_aw,
                                  int                     integrator_use_recgain,
                                  const float            *recg,
                                  float                   rg_floor,
                                  int                     use_fgate,
                                  const float            *fg_e_gated,
                                  const float            *fg_u_blind,
                                  float                   fg_leak_blind,
                                  const float            *zpo,
                                  const float            *wfs_in,
                                  const float            *mg,
                                  const float            *mm,
                                  const float            *ml,
                                  const float            *aux,
                                  int                     aux_enable,
                                  float                   aux_fact,
                                  const float            *selfrm_poke,
                                  const float            *og_probe,
                                  float                  *mvalDMc,
                                  float                  *mvalout,
                                  float                  *mvaloutapply,
                                  long                   *mlimitcntarray,
                                  IMAGE                  *imgarr,
                                  long                    nimg);
int  mfilt_cmodes_notch_step(MFILT_CMODES_STATE     *cm,
                             const MFILT_CMODES_CFG *cfg,
                             const float            *ol_out);
void mfilt_cmodes_apply_deferred_notch(const MFILT_CMODES_STATE *cm,
                                       const float              *ml,
                                       const float              *selfrm_poke,
                                       const float              *og_probe,
                                       float                    *mvalout,
                                       float                    *mvaloutapply);
void mfilt_cmodes_save_pre_pf(MFILT_CMODES_STATE *cm, const float *mvalDMc);
void mfilt_cmodes_sync_after_pf(MFILT_CMODES_STATE *cm, const float *mvalDMc);

/* ==============================================================================================
 * LAYER-2 ADD-ON INTERFACES (CALIBRATION / PROBES & TELEMETRY / OFFLOAD)
 * ============================================================================================== */

void mfilt_calib_init(MFILT_CALIB_STATE *cal,
                      uint32_t           NBmode,
                      uint64_t           loop_idx,
                      uint64_t           ogprobe_seed,
                      uint32_t           selfrm_zsize);
void mfilt_calib_reset(MFILT_CALIB_STATE *cal, uint32_t NBmode);
void mfilt_calib_free(MFILT_CALIB_STATE *cal);
void mfilt_calib_prepare_probes(MFILT_CALIB_STATE     *cal,
                                const MFILT_CALIB_CFG *cfg,
                                uint32_t               NBmode);
void mfilt_calib_testol_record(PROCESSINFO           *processinfo,
                               FPS                   *fps,
                               MFILT_CALIB_STATE     *cal,
                               const MFILT_CALIB_CFG *cfg,
                               const float           *wfs_in,
                               const float           *mvalout);
void mfilt_calib_selfrm_step(PROCESSINFO           *processinfo,
                             MFILT_CALIB_STATE     *cal,
                             const MFILT_CALIB_CFG *cfg,
                             uint32_t               NBmode,
                             int                    loop_on,
                             int                    enable_pf,
                             const float           *wfs_in,
                             const float           *mvalout,
                             float                 *mvaloutapply,
                             IMAGE                 *imgout);

void mfilt_tlm_init(MFILT_TLM_STATE *tlm,
                    uint32_t         NBmode,
                    uint64_t         loop_idx,
                    uint32_t         tbuffsize_param);
void mfilt_tlm_free(MFILT_TLM_STATE *tlm);
void mfilt_tlm_offload_step(PROCESSINFO     *processinfo,
                            MFILT_TLM_STATE *tlm,
                            uint32_t         NBmode,
                            float            offload_gain,
                            float            offload_mult,
                            float            offload_limit,
                            const float     *dm_out);
void mfilt_tlm_buff_and_stats_step(PROCESSINFO *processinfo,
                                   MFILT_STATE *state,
                                   const float *wfs_in,
                                   int          aux_enable,
                                   float        aux_fact,
                                   int          autolim_enable,
                                   float        autolim_probegain,
                                   float        autolim_sigmafact,
                                   float        looplimit);
void mfilt_tlm_recburst_step(MFILT_TLM_STATE *tlm,
                             uint32_t         NBmode,
                             int64_t         *recburst_io,
                             uint32_t         recburst_mode,
                             uint32_t         recburst_nbsample,
                             const float     *wfs_in,
                             const float     *dm_out,
                             const float     *ol_out,
                             const float     *pf_out);

#endif /* AOL_MFILT_INTERNAL_H */
