// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    modalfilter.c
 * @brief   Real-time modal filtering, pseudo-open-loop (PSOL) reconstruction, and predictive mixing
 */

// MILK_CMAKE_MANDATE_LAPACKE
// MILK_CMAKE_REQUEST_BLAS

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#if defined(HAVE_BLAS) || defined(HAVE_LAPACKE)
#    include "milk_blas_lapacke.h"
#endif

#include "milk_runnable.h"
#include "libmilkcommon/milk_shm_seqlock.h"
#include "ImageStreamIO/ImageStruct.h"
#include "COREMOD_iofits/COREMOD_iofits.h"
#include "timeutils.h"

#include "fps.h"
#include "fps_globals.h"
#include "COREMOD_memory/COREMOD_memory.h"
#include "processinfo.h"
#include "processtools.h"

#include "AOloopControl.h"
#include "modalfilter_fgate.h"

#ifndef M_PI
#    define M_PI 3.14159265358979323846
#endif

#define MFILT_NBDMTSTEP        64
#define MFILT_PFCBUFF_SIZE     32
#define MFILT_CMODES_MAX_M     256u
#define MFILT_CMODES_MAX_NOTCH 32u
#define MFILT_CMODES_MAX_P     128u
#define MFILT_CMODES_PSTRIDE   (4u + MFILT_CMODES_MAX_P)

/* ================================================================
 * 1.  LOCAL PARAMETER VARIABLES
 * ============================================================= */

static char     inmval[FUNCTION_PARAMETER_STRMAXLEN]         = "aol0_modevalWFS";
static char     outmval[FUNCTION_PARAMETER_STRMAXLEN]        = "aol0_modevalDM";
static float    loopgain                                     = 0.01f;
static float    loopmult                                     = 0.95f;
static float    looplimit                                    = 1.0f;
static int64_t  loopZERO                                     = 0;
static uint64_t AOloopindex                                  = 0;
static int64_t  loopON                                       = 0;
static int64_t  loopNBstep                                   = -1;
static int64_t  compOL                                       = 0;
static float    psol_WFSfact                                 = 1.0f;
static int64_t  use_recgain                                  = 1;
static char     inrecgain[FUNCTION_PARAMETER_STRMAXLEN]      = "";
static float    recgain_min                                  = 0.25f;
static int64_t  integrator_use_recgain                       = 0;
static int64_t  fgate_enable                                 = 0;
static uint32_t fgate_mode                                   = 2;
static int64_t  fgate_blk_enable                             = 1;
static int64_t  fgate_psol                                   = 1;
static uint32_t fgate_sig_source                             = 0;
static float    fgate_gamma                                  = 1.0f;
static float    fgate_noise_max                              = 0.0f;
static float    fgate_leak_blind                             = 0.02f;
static float    fgate_ema_alpha                              = 0.01f;
static float    fgate_ref_alpha                              = 0.0002f;
static float    fgate_w_min                                  = 0.0f;
static uint32_t fgate_min_period                             = 8;
static char     fgate_infishdiag[FUNCTION_PARAMETER_STRMAXLEN] = "";
static char     fgate_infishblk[FUNCTION_PARAMETER_STRMAXLEN]  = "";
static float    fgate_out_w_min                              = 1.0f;
static float    fgate_out_w_lo_med                           = 1.0f;
static float    fgate_out_w_hi_med                           = 1.0f;
static float    fgate_out_dt_us                              = 0.0f;
static uint64_t fgate_out_updates                            = 0;
static float    latencyhardwfr                               = 1.7f;
static float    latencysoftwfr                               = 1.5f;
static int64_t  dynpsol_enable                               = 0;
static char     dynpsol_kernel[FUNCTION_PARAMETER_STRMAXLEN] = "";
static int64_t  dynpsol_reload                               = 0;
static uint32_t dynpsol_mode                                 = 0;
static uint32_t dynpsol_ntaps                                = 0;
static uint32_t dynpsol_nmode                                = 0;
static int64_t  ogprobe_enable                               = 0;
static float    ogprobe_ampl                                 = 0.002f;
static uint32_t ogprobe_start                                = 0;
static uint32_t ogprobe_nbmode                               = 64;
static uint32_t ogprobe_stride                               = 1;
static uint32_t ogprobe_hold                                 = 3;
static uint64_t ogprobe_seed                                 = 0x506F6B654F47ULL;
static int64_t  dmclip_enable                                 = 0;
static float    dmclip_maxstroke                              = 8.0f;
static float    dmclip_gain                                   = 0.38f;
static float    dmclip_psol_gain                              = 1.0f;
static uint32_t dmclip_start                                  = 0;
static char     dmclip_dmstream[FUNCTION_PARAMETER_STRMAXLEN]  = "";
static char     dmclip_actstream[FUNCTION_PARAMETER_STRMAXLEN] = "";
static char     dmclip_defstream[FUNCTION_PARAMETER_STRMAXLEN] = "";
static char     dmclip_cmstream[FUNCTION_PARAMETER_STRMAXLEN]  = "";
static uint64_t dmclip_clip_frames                            = 0;
static float    dmclip_peak_um                                = 0.0f;
static float    dmclip_peak_deficit_um                        = 0.0f;
static int64_t  comptbuff                                    = 0;
static int64_t  autolim                                      = 0;
static float    autolimprobegain                             = 0.1f;
static float    autolimsigmafact                             = 2.0f;
static uint32_t tbuffsize                                    = 512;
static int64_t  auxDMmvalenable                              = 0;
static float    auxDMmvalmixfact                             = 1.0f;
static int64_t  auxDMmvalmodulate                            = 0;
static float    auxDMmvalmodperiod                           = 20.0f;
static int64_t  enablePF                                     = 0;
static uint32_t PF_mode                                      = 0;
static uint32_t PF_NBblock                                   = 0;
static uint32_t PF_maxwaitus                                 = 500;
static float    PFmixcoeff                                   = 1.0f;
static float    PFleak                                       = 0.0f;
static uint32_t PFleak_start                                 = 64;
static uint64_t PF_timeout_cnt                               = 0;
static int64_t  PF_mr_enable                                 = 0;
static float    PF_mr_velgain                                = 1.0f;
static uint32_t PF_mr_substeps                               = 1;
static int64_t  PF_mr_pacer_out                              = 0;
static int64_t  autoloopenable                               = 0;
static float    autoloopsleep                                = 0.001f;
static int64_t  selfRMenable                                 = 0;
static uint32_t selfRMnbmode                                 = 32;
static float    selfRMpokeampl                               = 0.01f;
static uint32_t selfRMzsize                                  = 20;
static uint32_t selfRMnbiter                                 = 8;
static uint32_t selfRMnbsettlestep                           = 1;
static int64_t  selfRMsaveFITS                               = 1;
static int64_t  testOL                                       = 0;
static int64_t  testOLloop                                   = 0;
static float    testOLupdategain                             = 0.5f;
static uint32_t testOLmode                                   = 0;
static float    testOLampl                                   = 0.01f;
static uint32_t testOLnbsample                               = 400;
static uint32_t testOLcnt                                    = 0;
static int64_t  offload                                      = 0;
static float    offloadloopgain                              = 0.01f;
static float    offloadloopmult                              = 0.95f;
static float    offloadlooplimit                             = 1.0f;
static int64_t  recburst                                     = 0;
static uint32_t recburst_mode                                = 5;
static uint32_t recburst_nbsample                            = 1000;

// Decoupled Inner CMODES (rotated integrator + selective AR(P) notch with history re-projection)
static int64_t  cmodes_enable                                = 0;
static int64_t  cmodes_rot_int                               = 1;
static int64_t  cmodes_notch_enable                          = 0;
static uint32_t cmodes_nbmode                                = 128;
static uint32_t cmodes_nbnotch                               = 16;
static uint32_t cmodes_notch_order                           = 48;
static float    cmodes_max_notch                             = 0.15f;
static uint64_t cmodes_swaps                                 = 0;
static uint64_t cmodes_rejects                               = 0;
static float    cmodes_orth_err                              = 0.0f;
static float    cmodes_notch_rms                             = 0.0f;

static uint64_t processinfo_change_cnt_local = 0;

typedef struct
{
    float *mvalDMc;
    float *mvalout;
    float *mvaloutapply;

    // Pseudo-Open-Loop (PSOL) reconstruction
    float   *mvalDMbuff;
    float   *mvalDMvelbuff;
    float   *mvalvelapply;
    float   *mvalDMOL;
    int      DMtstep;
    IMGID    imgOLmval;
    IMGID    imgmWFSfact;
    IMGID    imgrecgain;
    char     recgain_name[STRINGMAXLEN_STREAMNAME];
    uint64_t recgain_probe_cnt;
    IMGID    imgmvalPFvel;
    IMGID    imgDMtraj;
    int      dyn_ready;
    uint32_t dyn_mode;   /* 0=legacy 2-tap, 1=diag FIR, 2=MIMO FIR */
    uint32_t dyn_ntaps;
    uint32_t dyn_nmode;
    float   *dyn_H_diag; /* [dyn_ntaps * dyn_nmode] */
    float   *dyn_H_mimo; /* [dyn_ntaps * dyn_nmode * dyn_nmode] */
    uint8_t  dyn_tap_nz[MFILT_NBDMTSTEP];
    char     dyn_loaded_path[FUNCTION_PARAMETER_STRMAXLEN];
    int      dyn_prev_enable;

    // Aux DM
    IMGID  imgauxmDM;
    double modpha;

    // Predictive Filter (PF)
    IMGID    imgmvalPF;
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

    // Gain/Mult/Limit/Zero
    IMGID    imgmgain;
    IMGID    imgmgainfact;
    IMGID    imgmmult;
    IMGID    imgmmultfact;
    IMGID    imgmlimit;
    IMGID    imgmlimitfact;
    IMGID    imgmzeropoint;
    float    prev_loopgain;
    float    prev_loopmult;
    float    prev_looplimit;
    float    prev_pfmix;
    uint64_t prev_mgf_cnt0;
    uint64_t prev_mmf_cnt0;
    uint64_t prev_mlf_cnt0;
    uint64_t prev_mpf_cnt0;

    // Offload
    IMGID imgoffloadmgain;
    IMGID imgoffloadmgainfact;
    IMGID imgoffloadmmult;
    IMGID imgoffloadmmultfact;
    IMGID imgoffloadmlimit;
    IMGID imgoffloadmlimitfact;
    IMGID imgmvaloffloadDM;

    // Change detection for gain/mult/limit outputs: [0..2] loop, [3..5] offload
    float    gmlvalold[6];
    uint64_t gmlcntold[6];

    // Counters
    long *mlimitcntarray;
    long  modal_limit_counter;
    IMGID imgmlimitcntfrac;

    // Telemetry Buffers & Running Stats
    IMGID    imgtbuff_mvalDM;
    IMGID    imgtbuff_mvalWFS;
    IMGID    imgtbuff_mvalOL;
    IMGID    imgtbuff_mvalPFres;
    IMGID    imgtbuff_mvalprobe;
    uint32_t tbuff_alloc_size;
    uint32_t tbuffindex;
    int      tbuffslice;
    uint64_t stats_accum_cnt;

    // Online optical-gain exogenous probe generator
    IMGID    imgmogprobew;
    float   *ogprobecmd;
    uint64_t ogprobe_rng;
    uint32_t ogprobe_hold_cnt;
    int      ogprobe_was_on;

    double *mvalDMave;
    double *mvalDMrms;
    double *mvalWFSave;
    double *mvalWFSrms;
    double *mvalOLave;
    double *mvalOLrms;
    double *mvalPFresave;
    double *mvalPFresrms;

    IMGID imgmvalDMave;
    IMGID imgmvalDMrms;
    IMGID imgmvalWFSave;
    IMGID imgmvalWFSrms;
    IMGID imgmvalOLave;
    IMGID imgmvalOLrms;
    IMGID imgmvalPFresave;
    IMGID imgmvalPFresrms;

    double *autolimDMsigma;

    // SelfRM
    IMGID    imgselfRM;
    float   *selfRMpokecmd;
    int      blockcnt;
    int      selfRMpokeparity;
    uint32_t selfRMiter;
    uint32_t selfRM_pokemode;
    uint32_t selfRM_pokecnt;
    float    selfRMpokesign;

    // TestOL (in-loop latency & optical-gain identification)
    float   *psOL_probe;
    float   *psOL_wfs;
    float   *psOL_dm;
    uint32_t psOL_cap;
    float    testOL_pokecmd;
    uint32_t testOL_active_mode;

    // Burst telemetry log
    uint64_t recburstsample;
    FILE    *fprec;

    // External DM modeval update detection
    IMGID    imgmodevalDMf;
    uint64_t imgmodevalDMfcnt0old;

    // Actuator-stroke / realized-OPD tracking anti-windup & exact clipped-DM PSOL
    IMGID     imgDMclip;
    IMGID     imgDMact;
    IMGID     imgDMdef;
    IMGID     imgCMdm;
    int       dmclip_ready;
    int       dmclip_have_prev;
    uint64_t  dmact_probe_cnt;
    uint64_t  dmdef_probe_cnt;
    uint32_t  dmclip_npix;
    uint64_t  dmclip_cm_cnt0;
    float    *dmclip_inv_norm2;
    float    *dmclip_pinv; /* [NBmode * npix] exact Tikhonov pseudoinverse (G + lam I)^-1 CM */
    uint8_t  *dmclip_cm_active;
    float    *dmclip_raw;
    float    *dmclip_aw;
    uint32_t *dmclip_idx;
    float    *dmclip_du;

    // Decoupled Inner CMODES (fixed outer streams; internal rotation + AR(P) notch on leading M)
    IMGID    imgCmodesQ;
    IMGID    imgCmodesParams;
    char     cmodes_q_name[STRINGMAXLEN_STREAMNAME];
    char     cmodes_p_name[STRINGMAXLEN_STREAMNAME];
    uint64_t cmodes_probe_cnt;
    uint64_t cmodes_q_cnt0;
    uint64_t cmodes_p_cnt0;
    uint32_t cmodes_M;
    int      cmodes_ready;
    int      cmodes_was_on;
    int      cmodes_has_q;
    int      cmodes_has_params;
    float   *cmodes_A_in;
    float   *cmodes_A_out;
    float   *cmodes_A_in_tmp;
    float   *cmodes_A_out_tmp;
    float   *cmodes_T_tmp;
    float   *cmodes_params;
    float   *cmodes_p_tmp;
    float   *cmodes_u_rot;
    float   *cmodes_e_outer;
    float   *cmodes_e_rot;
    float   *cmodes_u_outer;
    float   *cmodes_prev_u;
    float   *cmodes_z_ol;
    float   *cmodes_dn_rot;
    float   *cmodes_dm_notch;
    float   *cmodes_H_ol;
    float   *cmodes_H_tmp;
    uint32_t cmodes_hist_head;
    uint32_t cmodes_hist_fill;

    // Live Fisher-information dynamical information-gate matrix W_k
    MFILT_FGATE_STATE fgate;

} MFILT_STATE;

/* ============================================================================================== */
/* COMPUTE LOGIC                                                                                  */
/* ============================================================================================== */

static void init_ones_if_all_zero(IMGID img, uint32_t n)
{
    int any_nonzero = 0;
    for (uint32_t i = 0; i < n; i++)
    {
        if (fabsf(img.im->array.F[i]) > 1.0e-20f)
        {
            any_nonzero = 1;
            break;
        }
    }
    if (!any_nonzero)
    {
        for (uint32_t i = 0; i < n; i++)
        {
            img.im->array.F[i] = 1.0f;
        }
        ImageStreamIO_UpdateIm(img.im);
    }
}

static int mfilt_try_attach_shm(const char *sname, IMGID *out, IMAGE *imgarr, long nimg)
{
    if (sname == NULL || sname[0] == '\0') return 0;
    const char *shmdir = getenv("MILK_SHM_DIR");
    if (shmdir == NULL || shmdir[0] == '\0') shmdir = "/milk/shm";
    char sm_path[512];
    snprintf(sm_path, sizeof(sm_path), "%s/%s.im.shm", shmdir, sname);
    if (access(sm_path, R_OK) != 0) return 0;
    if (read_sharedmem_image(sname, imgarr, nimg) == -1) return 0;
    *out = imgid_make_from_name(sname);
    resolveIMGID(out, ERRMODE_NULL, imgarr, nimg);
    return (out->ID != -1) ? 1 : 0;
}

static MFILT_STATE *modal_filter_init(uint32_t NBmode)
{
    MFILT_STATE *state = (MFILT_STATE *) calloc(1, sizeof(MFILT_STATE));

    state->mvalDMc      = (float *) calloc(NBmode, sizeof(float));
    state->mvalout      = (float *) calloc(NBmode, sizeof(float));
    state->mvaloutapply = (float *) calloc(NBmode, sizeof(float));

    // Pseudo-Open-Loop (PSOL)
    state->mvalDMbuff    = (float *) calloc((size_t) NBmode * MFILT_NBDMTSTEP, sizeof(float));
    state->mvalDMvelbuff = (float *) calloc((size_t) NBmode * MFILT_NBDMTSTEP, sizeof(float));
    state->mvalvelapply  = (float *) calloc(NBmode, sizeof(float));
    state->mvalDMOL      = (float *) calloc(NBmode, sizeof(float));

    char name[STRINGMAXLEN_STREAMNAME];

    WRITE_IMAGENAME(name, "aol%lu_modevalOL", AOloopindex);
    state->imgOLmval = stream_connect_create_2Df32(name, NBmode, 1);

    WRITE_IMAGENAME(name, "aol%lu_mWFSfact", AOloopindex);
    state->imgmWFSfact = stream_connect_create_2Df32(name, NBmode, 1);
    init_ones_if_all_zero(state->imgmWFSfact, NBmode);

    state->imgrecgain.ID     = -1;
    state->recgain_probe_cnt = 0;
    if (inrecgain[0] != '\0')
    {
        snprintf(state->recgain_name, sizeof(state->recgain_name), "%s", inrecgain);
    }
    else
    {
        WRITE_IMAGENAME(state->recgain_name, "aol%lu_wfsRecGain", AOloopindex);
    }
    if (use_recgain == 1)
    {
        (void) mfilt_try_attach_shm(state->recgain_name, &state->imgrecgain, dcimg, dcnimg);
    }

    WRITE_IMAGENAME(name, "aol%lu_modevalPF_vel", AOloopindex);
    state->imgmvalPFvel = stream_connect_create_2Df32(name, NBmode, 1);

    WRITE_IMAGENAME(name, "aol%lu_modevalDM_traj", AOloopindex);
    state->imgDMtraj = stream_connect_create_2Df32(name, NBmode, 2);

    WRITE_IMAGENAME(name, "aol%lu_modevalauxDM", AOloopindex);
    state->imgauxmDM = stream_connect_create_2Df32(name, NBmode, 1);

    // Predictive Filter (PF)
    WRITE_IMAGENAME(name, "aol%lu_modevalPF", AOloopindex);
    state->imgmvalPF   = stream_connect_create_2Df32(name, NBmode, 1);
    state->semindex_PF = ImageStreamIO_getsemwaitindex(state->imgmvalPF.im, -1);

    WRITE_IMAGENAME(name, "aol%lu_outPFstat", AOloopindex);
    state->imgoutPFstat = stream_connect_create_2Df32(name, NBmode, 1);

    WRITE_IMAGENAME(name, "aol%lu_mPFmixfact", AOloopindex);
    state->imgmPFmixfact = stream_connect_create_2Df32(name, NBmode, 1);
    init_ones_if_all_zero(state->imgmPFmixfact, NBmode);

    WRITE_IMAGENAME(name, "aol%lu_mPFmix", AOloopindex);
    state->imgmPFmix = stream_connect_create_2Df32(name, NBmode, 1);

    WRITE_IMAGENAME(name, "aol%lu_modevalPF_cbuff", AOloopindex);
    state->imgcbuff_mvalPF = stream_connect_create_2Df32(name, MFILT_PFCBUFF_SIZE, NBmode);

    state->mvalPFres    = (double *) calloc(NBmode, sizeof(double));
    state->mvalPFold    = (double *) calloc(NBmode, sizeof(double));
    state->pf_prev_mixf = (float *) calloc(NBmode, sizeof(float));
    state->pf_prev_cmd  = (float *) calloc(NBmode, sizeof(float));

    // Gain / Mult / Limit / Zeropoint
    WRITE_IMAGENAME(name, "aol%lu_mgain", AOloopindex);
    state->imgmgain = stream_connect_create_2Df32(name, NBmode, 1);

    WRITE_IMAGENAME(name, "aol%lu_mgainfact", AOloopindex);
    state->imgmgainfact = stream_connect_create_2Df32(name, NBmode, 1);
    init_ones_if_all_zero(state->imgmgainfact, NBmode);

    WRITE_IMAGENAME(name, "aol%lu_mmult", AOloopindex);
    state->imgmmult = stream_connect_create_2Df32(name, NBmode, 1);

    WRITE_IMAGENAME(name, "aol%lu_mmultfact", AOloopindex);
    state->imgmmultfact = stream_connect_create_2Df32(name, NBmode, 1);
    init_ones_if_all_zero(state->imgmmultfact, NBmode);

    WRITE_IMAGENAME(name, "aol%lu_mzeropoint", AOloopindex);
    state->imgmzeropoint = stream_connect_create_2Df32(name, NBmode, 1);

    WRITE_IMAGENAME(name, "aol%lu_mlimit", AOloopindex);
    state->imgmlimit = stream_connect_create_2Df32(name, NBmode, 1);

    WRITE_IMAGENAME(name, "aol%lu_mlimitfact", AOloopindex);
    state->imgmlimitfact = stream_connect_create_2Df32(name, NBmode, 1);
    init_ones_if_all_zero(state->imgmlimitfact, NBmode);

    state->prev_loopgain  = -1.0f;
    state->prev_loopmult  = -1.0f;
    state->prev_looplimit = -1.0f;
    state->prev_pfmix     = -1.0f;

    // Offload
    WRITE_IMAGENAME(name, "aol%lu_offloadmgain", AOloopindex);
    state->imgoffloadmgain = stream_connect_create_2Df32(name, NBmode, 1);

    WRITE_IMAGENAME(name, "aol%lu_offloadmgainfact", AOloopindex);
    state->imgoffloadmgainfact = stream_connect_create_2Df32(name, NBmode, 1);
    init_ones_if_all_zero(state->imgoffloadmgainfact, NBmode);

    WRITE_IMAGENAME(name, "aol%lu_offloadmmult", AOloopindex);
    state->imgoffloadmmult = stream_connect_create_2Df32(name, NBmode, 1);

    WRITE_IMAGENAME(name, "aol%lu_offloadmmultfact", AOloopindex);
    state->imgoffloadmmultfact = stream_connect_create_2Df32(name, NBmode, 1);
    init_ones_if_all_zero(state->imgoffloadmmultfact, NBmode);

    WRITE_IMAGENAME(name, "aol%lu_offloadmlimit", AOloopindex);
    state->imgoffloadmlimit = stream_connect_create_2Df32(name, NBmode, 1);

    WRITE_IMAGENAME(name, "aol%lu_offloadmlimitfact", AOloopindex);
    state->imgoffloadmlimitfact = stream_connect_create_2Df32(name, NBmode, 1);
    init_ones_if_all_zero(state->imgoffloadmlimitfact, NBmode);

    WRITE_IMAGENAME(name, "aol%lu_mvaloffloadDM", AOloopindex);
    state->imgmvaloffloadDM = stream_connect_create_2Df32(name, NBmode, 1);

    // Limit Counter
    state->mlimitcntarray = (long *) calloc(NBmode, sizeof(long));
    WRITE_IMAGENAME(name, "aol%lu_mlimitcntfrac", AOloopindex);
    state->imgmlimitcntfrac = stream_connect_create_2Df32(name, NBmode, 1);

    // Running Stats
    state->mvalDMave      = (double *) calloc(NBmode, sizeof(double));
    state->mvalDMrms      = (double *) calloc(NBmode, sizeof(double));
    state->mvalWFSave     = (double *) calloc(NBmode, sizeof(double));
    state->mvalWFSrms     = (double *) calloc(NBmode, sizeof(double));
    state->mvalOLave      = (double *) calloc(NBmode, sizeof(double));
    state->mvalOLrms      = (double *) calloc(NBmode, sizeof(double));
    state->mvalPFresave   = (double *) calloc(NBmode, sizeof(double));
    state->mvalPFresrms   = (double *) calloc(NBmode, sizeof(double));
    state->autolimDMsigma = (double *) calloc(NBmode, sizeof(double));

    WRITE_IMAGENAME(name, "aol%lu_mvalDMave", AOloopindex);
    state->imgmvalDMave = stream_connect_create_2Df32(name, NBmode, 1);
    WRITE_IMAGENAME(name, "aol%lu_mvalDMrms", AOloopindex);
    state->imgmvalDMrms = stream_connect_create_2Df32(name, NBmode, 1);
    WRITE_IMAGENAME(name, "aol%lu_mvalWFSave", AOloopindex);
    state->imgmvalWFSave = stream_connect_create_2Df32(name, NBmode, 1);
    WRITE_IMAGENAME(name, "aol%lu_mvalWFSrms", AOloopindex);
    state->imgmvalWFSrms = stream_connect_create_2Df32(name, NBmode, 1);
    WRITE_IMAGENAME(name, "aol%lu_mvalOLave", AOloopindex);
    state->imgmvalOLave = stream_connect_create_2Df32(name, NBmode, 1);
    WRITE_IMAGENAME(name, "aol%lu_mvalOLrms", AOloopindex);
    state->imgmvalOLrms = stream_connect_create_2Df32(name, NBmode, 1);
    WRITE_IMAGENAME(name, "aol%lu_mvalPFresave", AOloopindex);
    state->imgmvalPFresave = stream_connect_create_2Df32(name, NBmode, 1);
    WRITE_IMAGENAME(name, "aol%lu_mvalPFresrms", AOloopindex);
    state->imgmvalPFresrms = stream_connect_create_2Df32(name, NBmode, 1);

    // Telemetry Double Buffers
    uint32_t tbsize         = (tbuffsize > 0) ? tbuffsize : 512;
    state->tbuff_alloc_size = tbsize;
    WRITE_IMAGENAME(name, "aol%lu_modevalDM_buff", AOloopindex);
    state->imgtbuff_mvalDM = stream_connect_create_3Df32(name, NBmode, tbsize, 2);
    WRITE_IMAGENAME(name, "aol%lu_modevalWFS_buff", AOloopindex);
    state->imgtbuff_mvalWFS = stream_connect_create_3Df32(name, NBmode, tbsize, 2);
    WRITE_IMAGENAME(name, "aol%lu_modevalOL_buff", AOloopindex);
    state->imgtbuff_mvalOL = stream_connect_create_3Df32(name, NBmode, tbsize, 2);
    WRITE_IMAGENAME(name, "aol%lu_modevalPFres_buff", AOloopindex);
    state->imgtbuff_mvalPFres = stream_connect_create_3Df32(name, NBmode, tbsize, 2);
    WRITE_IMAGENAME(name, "aol%lu_modevalprobe_buff", AOloopindex);
    state->imgtbuff_mvalprobe = stream_connect_create_3Df32(name, NBmode, tbsize, 2);

    // Online optical-gain probe weights & state
    WRITE_IMAGENAME(name, "aol%lu_mogprobe_w", AOloopindex);
    state->imgmogprobew = stream_connect_create_2Df32(name, NBmode, 1);
    init_ones_if_all_zero(state->imgmogprobew, NBmode);
    state->ogprobecmd  = (float *) calloc(NBmode, sizeof(float));
    state->ogprobe_rng = (ogprobe_seed != 0ULL) ? ogprobe_seed : 0x506F6B654F47ULL;

    // SelfRM
    uint32_t srmzsize = (selfRMzsize > 0) ? selfRMzsize : 20;
    WRITE_IMAGENAME(name, "aol%lu_mfiltselfRM", AOloopindex);
    state->imgselfRM      = stream_connect_create_3Df32(name, NBmode, NBmode, srmzsize);
    state->selfRMpokecmd  = (float *) calloc(NBmode, sizeof(float));
    state->selfRMpokesign = 1.0f;

    // External DMf
    WRITE_IMAGENAME(name, "aol%lu_modevalDMf", AOloopindex);
    state->imgmodevalDMf        = stream_connect_create_2Df32(name, NBmode, 1);
    state->imgmodevalDMfcnt0old = state->imgmodevalDMf.md[0].cnt0;

    // Decoupled Inner CMODES state (allocated once; zero hot-path overhead when disabled)
    state->imgCmodesQ.ID      = -1;
    state->imgCmodesParams.ID = -1;
    WRITE_IMAGENAME(state->cmodes_q_name, "aol%lu_cmodes_Q", AOloopindex);
    WRITE_IMAGENAME(state->cmodes_p_name, "aol%lu_cmodes_params", AOloopindex);
    uint32_t cm_M = (cmodes_nbmode > 0u) ? cmodes_nbmode : 128u;
    if (cm_M > MFILT_CMODES_MAX_M)
    {
        cm_M = MFILT_CMODES_MAX_M;
    }
    if (cm_M > NBmode)
    {
        cm_M = NBmode;
    }
    state->cmodes_M = cm_M;
    if (cm_M > 0u)
    {
        size_t mm_sz            = (size_t) cm_M * cm_M;
        state->cmodes_A_in      = (float *) calloc(mm_sz, sizeof(float));
        state->cmodes_A_out     = (float *) calloc(mm_sz, sizeof(float));
        state->cmodes_A_in_tmp  = (float *) calloc(mm_sz, sizeof(float));
        state->cmodes_A_out_tmp = (float *) calloc(mm_sz, sizeof(float));
        state->cmodes_T_tmp     = (float *) calloc(mm_sz, sizeof(float));
        state->cmodes_params    = (float *) calloc((size_t) cm_M * MFILT_CMODES_PSTRIDE, sizeof(float));
        state->cmodes_p_tmp     = (float *) calloc((size_t) cm_M * MFILT_CMODES_PSTRIDE, sizeof(float));
        state->cmodes_u_rot     = (float *) calloc(cm_M, sizeof(float));
        state->cmodes_e_outer   = (float *) calloc(cm_M, sizeof(float));
        state->cmodes_e_rot     = (float *) calloc(cm_M, sizeof(float));
        state->cmodes_u_outer   = (float *) calloc(cm_M, sizeof(float));
        state->cmodes_prev_u    = (float *) calloc(cm_M, sizeof(float));
        state->cmodes_z_ol      = (float *) calloc(cm_M, sizeof(float));
        state->cmodes_dn_rot    = (float *) calloc(MFILT_CMODES_MAX_NOTCH, sizeof(float));
        state->cmodes_dm_notch  = (float *) calloc(cm_M, sizeof(float));
        state->cmodes_H_ol      = (float *) calloc((size_t) MFILT_CMODES_MAX_P * cm_M, sizeof(float));
        state->cmodes_H_tmp     = (float *) calloc((size_t) MFILT_CMODES_MAX_P * cm_M, sizeof(float));
        if (state->cmodes_A_in && state->cmodes_A_out && state->cmodes_A_in_tmp &&
            state->cmodes_A_out_tmp && state->cmodes_T_tmp && state->cmodes_params &&
            state->cmodes_p_tmp && state->cmodes_u_rot && state->cmodes_e_outer &&
            state->cmodes_e_rot && state->cmodes_u_outer && state->cmodes_prev_u &&
            state->cmodes_z_ol && state->cmodes_dn_rot && state->cmodes_dm_notch &&
            state->cmodes_H_ol && state->cmodes_H_tmp)
        {
            for (uint32_t i = 0; i < cm_M; i++)
            {
                state->cmodes_A_in[(size_t) i * cm_M + i]  = 1.0f;
                state->cmodes_A_out[(size_t) i * cm_M + i] = 1.0f;
            }
            state->cmodes_ready = 1;
        }
    }

    // Live Fisher information gate (opt-in via .comp.fgate.enable)
    mfilt_fgate_init(&state->fgate, NBmode, AOloopindex, fgate_infishdiag, fgate_infishblk);

    return state;
}

static void modal_filter_cleanup(MFILT_STATE *state)
{
    if (!state)
    {
        return;
    }
    if (state->fprec)
    {
        fclose(state->fprec);
        state->fprec = NULL;
    }
    free(state->mvalDMc);
    free(state->mvalout);
    free(state->mvaloutapply);
    free(state->mvalDMbuff);
    free(state->mvalDMvelbuff);
    free(state->mvalvelapply);
    free(state->mvalDMOL);
    free(state->dyn_H_diag);
    free(state->dyn_H_mimo);
    free(state->mvalPFres);
    free(state->mvalPFold);
    free(state->pf_prev_mixf);
    free(state->pf_prev_cmd);
    free(state->mlimitcntarray);
    free(state->mvalDMave);
    free(state->mvalDMrms);
    free(state->mvalWFSave);
    free(state->mvalWFSrms);
    free(state->mvalOLave);
    free(state->mvalOLrms);
    free(state->mvalPFresave);
    free(state->mvalPFresrms);
    free(state->autolimDMsigma);
    free(state->ogprobecmd);
    free(state->selfRMpokecmd);
    free(state->psOL_probe);
    free(state->psOL_wfs);
    free(state->psOL_dm);
    free(state->dmclip_inv_norm2);
    free(state->dmclip_pinv);
    free(state->dmclip_cm_active);
    free(state->dmclip_raw);
    free(state->dmclip_aw);
    free(state->dmclip_idx);
    free(state->dmclip_du);
    free(state->cmodes_A_in);
    free(state->cmodes_A_out);
    free(state->cmodes_A_in_tmp);
    free(state->cmodes_A_out_tmp);
    free(state->cmodes_T_tmp);
    free(state->cmodes_params);
    free(state->cmodes_p_tmp);
    free(state->cmodes_u_rot);
    free(state->cmodes_e_outer);
    free(state->cmodes_e_rot);
    free(state->cmodes_u_outer);
    free(state->cmodes_prev_u);
    free(state->cmodes_z_ol);
    free(state->cmodes_dn_rot);
    free(state->cmodes_dm_notch);
    free(state->cmodes_H_ol);
    free(state->cmodes_H_tmp);
    mfilt_fgate_free(&state->fgate);
    free(state);
}

static inline void mfilt_matvec_f32(uint32_t m, uint32_t n, const float *A, const float *x, float *y)
{
#ifdef HAVE_BLAS
    cblas_sgemv(CblasRowMajor, CblasNoTrans, (int) m, (int) n, 1.0f, A, (int) n, x, 1, 0.0f, y, 1);
#else
    for (uint32_t i = 0; i < m; i++)
    {
        const float *row = &A[(size_t) i * n];
        float        acc = 0.0f;
        for (uint32_t j = 0; j < n; j++)
        {
            acc += row[j] * x[j];
        }
        y[i] = acc;
    }
#endif
}

static inline void mfilt_matvec_add_f32(uint32_t m, uint32_t n, const float *A, const float *x, float *y)
{
#ifdef HAVE_BLAS
    cblas_sgemv(CblasRowMajor, CblasNoTrans, (int) m, (int) n, 1.0f, A, (int) n, x, 1, 1.0f, y, 1);
#else
    for (uint32_t i = 0; i < m; i++)
    {
        const float *row = &A[(size_t) i * n];
        float        acc = 0.0f;
        for (uint32_t j = 0; j < n; j++)
        {
            acc += row[j] * x[j];
        }
        y[i] += acc;
    }
#endif
}

static inline void mfilt_matmul_nn_f32(uint32_t M, const float *A, const float *B, float *C)
{
#ifdef HAVE_BLAS
    cblas_sgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, (int) M, (int) M, (int) M, 1.0f, A,
                (int) M, B, (int) M, 0.0f, C, (int) M);
#else
    for (uint32_t i = 0; i < M; i++)
    {
        float *ci = &C[(size_t) i * M];
        memset(ci, 0, sizeof(float) * M);
        for (uint32_t k = 0; k < M; k++)
        {
            float        aik = A[(size_t) i * M + k];
            const float *bk  = &B[(size_t) k * M];
            for (uint32_t j = 0; j < M; j++)
            {
                ci[j] += aik * bk[j];
            }
        }
    }
#endif
}

/**
 * @brief Lock-free poll of `aolN_cmodes_Q` and `aolN_cmodes_params` with atomic basis swap,
 *        bumpless integrator transfer `u_rot_new = T u_rot_old`, and mandatory AR(P) history
 *        ring re-projection `H_new[k] = T H_old[k]` where `T = A_in_new * A_out_old`.
 */
static void mfilt_cmodes_poll_swap(PROCESSINFO *processinfo, MFILT_STATE *state)
{
    if (!state->cmodes_ready || state->cmodes_M == 0u)
    {
        return;
    }
    const uint32_t M = state->cmodes_M;

    if ((state->imgCmodesQ.ID == -1 || state->imgCmodesParams.ID == -1) &&
        (state->cmodes_probe_cnt++ % 20u) == 0u)
    {
        if (state->imgCmodesQ.ID == -1)
        {
            (void) mfilt_try_attach_shm(state->cmodes_q_name, &state->imgCmodesQ, dcimg, dcnimg);
        }
        if (state->imgCmodesParams.ID == -1)
        {
            (void) mfilt_try_attach_shm(state->cmodes_p_name, &state->imgCmodesParams, dcimg, dcnimg);
        }
    }

    /* 1. Poll ping-pong params stream (committed AFTER cmodes_Q by mlt-cmodes) */
    if (state->imgCmodesParams.ID != -1 && state->imgCmodesParams.im != NULL &&
        state->imgCmodesParams.md[0].datatype == _DATATYPE_FLOAT &&
        state->imgCmodesParams.md[0].naxis == 3 &&
        state->imgCmodesParams.md[0].size[0] == MFILT_CMODES_PSTRIDE &&
        state->imgCmodesParams.md[0].size[1] == M && state->imgCmodesParams.md[0].size[2] == 2)
    {
        uint32_t p_slice = 0u;
        uint64_t prev_c0 = state->cmodes_p_cnt0;
        if (milk_shm_pingpong_try_acquire(state->imgCmodesParams.im, &state->cmodes_p_cnt0, &p_slice))
        {
            size_t       pelems = (size_t) M * MFILT_CMODES_PSTRIDE;
            const float *src    = &state->imgCmodesParams.im->array.F[
                milk_shm_pingpong_slice_offset(pelems, p_slice)];
            memcpy(state->cmodes_p_tmp, src, sizeof(float) * pelems);
            if (!milk_shm_pingpong_verify_read(state->imgCmodesParams.im, state->cmodes_p_cnt0))
            {
                state->cmodes_p_cnt0 = prev_c0;
            }
            else
            {
                int all_fin = 1;
                for (size_t k = 0; k < pelems; k++)
                {
                    if (!isfinite(state->cmodes_p_tmp[k]))
                    {
                        all_fin = 0;
                        break;
                    }
                }
                if (all_fin)
                {
                    memcpy(state->cmodes_params, state->cmodes_p_tmp, sizeof(float) * pelems);
                    state->cmodes_has_params = 1;
                }
                else
                {
                    cmodes_rejects++;
                }
            }
        }
    }

    /* 2. Poll ping-pong rotation stream [A_in; A_out] with invertibility gate & history re-proj */
    if (state->imgCmodesQ.ID != -1 && state->imgCmodesQ.im != NULL &&
        state->imgCmodesQ.md[0].datatype == _DATATYPE_FLOAT &&
        state->imgCmodesQ.md[0].naxis == 3 && state->imgCmodesQ.md[0].size[0] == M &&
        state->imgCmodesQ.md[0].size[1] == 2u * M && state->imgCmodesQ.md[0].size[2] == 2)
    {
        uint32_t q_slice = 0u;
        uint64_t prev_c0 = state->cmodes_q_cnt0;
        if (milk_shm_pingpong_try_acquire(state->imgCmodesQ.im, &state->cmodes_q_cnt0, &q_slice))
        {
            size_t       mm_sz  = (size_t) M * M;
            const float *src    = &state->imgCmodesQ.im->array.F[
                milk_shm_pingpong_slice_offset(2u * mm_sz, q_slice)];
            memcpy(state->cmodes_A_in_tmp, src, sizeof(float) * mm_sz);
            memcpy(state->cmodes_A_out_tmp, src + mm_sz, sizeof(float) * mm_sz);
            if (!milk_shm_pingpong_verify_read(state->imgCmodesQ.im, state->cmodes_q_cnt0))
            {
                state->cmodes_q_cnt0 = prev_c0;
                return;
            }

            int all_fin = 1;
            for (size_t k = 0; k < mm_sz; k++)
            {
                if (!isfinite(state->cmodes_A_in_tmp[k]) || !isfinite(state->cmodes_A_out_tmp[k]))
                {
                    all_fin = 0;
                    break;
                }
            }
            if (!all_fin)
            {
                cmodes_rejects++;
                return;
            }

            /* Validate ||A_in_new * A_out_new - I||_F / sqrt(M) < 1e-2 */
            mfilt_matmul_nn_f32(M, state->cmodes_A_in_tmp, state->cmodes_A_out_tmp,
                                state->cmodes_T_tmp);
            double err2 = 0.0;
            for (uint32_t i = 0; i < M; i++)
            {
                for (uint32_t j = 0; j < M; j++)
                {
                    double d = (double) state->cmodes_T_tmp[(size_t) i * M + j] -
                               ((i == j) ? 1.0 : 0.0);
                    err2 += d * d;
                }
            }
            float orth_err = (float) sqrt(err2 / (double) M);
            if (!isfinite(orth_err) || orth_err >= 1.0e-2f)
            {
                cmodes_rejects++;
                processinfo_WriteMessage_fmt(processinfo, "cmodes: REJECT Q orth_err=%.2e",
                                             (double) orth_err);
                return;
            }

            /* Transition matrix T = A_in_new * A_out_old */
            mfilt_matmul_nn_f32(M, state->cmodes_A_in_tmp, state->cmodes_A_out, state->cmodes_T_tmp);

            /* Bumpless integrator state transfer: u_rot_new = T * u_rot_old */
            mfilt_matvec_f32(M, M, state->cmodes_T_tmp, state->cmodes_u_rot, state->cmodes_e_rot);
            memcpy(state->cmodes_u_rot, state->cmodes_e_rot, sizeof(float) * M);

            /* Mandatory AR(P) history ring re-projection: H_new[k] = T * H_old[k] */
            if (state->cmodes_hist_fill > 0u)
            {
#ifdef HAVE_BLAS
                cblas_sgemm(CblasRowMajor, CblasNoTrans, CblasTrans, (int) MFILT_CMODES_MAX_P,
                            (int) M, (int) M, 1.0f, state->cmodes_H_ol, (int) M,
                            state->cmodes_T_tmp, (int) M, 0.0f, state->cmodes_H_tmp, (int) M);
#else
                for (uint32_t k = 0; k < MFILT_CMODES_MAX_P; k++)
                {
                    mfilt_matvec_f32(M, M, state->cmodes_T_tmp,
                                     &state->cmodes_H_ol[(size_t) k * M],
                                     &state->cmodes_H_tmp[(size_t) k * M]);
                }
#endif
                memcpy(state->cmodes_H_ol, state->cmodes_H_tmp,
                       sizeof(float) * (size_t) MFILT_CMODES_MAX_P * M);
            }

            memcpy(state->cmodes_A_in, state->cmodes_A_in_tmp, sizeof(float) * mm_sz);
            memcpy(state->cmodes_A_out, state->cmodes_A_out_tmp, sizeof(float) * mm_sz);
            state->cmodes_has_q = 1;
            cmodes_swaps++;
            cmodes_orth_err = orth_err;
            processinfo_WriteMessage_fmt(processinfo, "cmodes: swap #%lu M=%u err=%.1e",
                                         (unsigned long) cmodes_swaps, M, (double) orth_err);
        }
    }
}

static void solve_and_apply_testOL(PROCESSINFO *processinfo, FPS *fps, MFILT_STATE *state,
                                   uint32_t nbspl)
{
    float lat_curr = latencyhardwfr + latencysoftwfr;
    if (lat_curr < 1.0f)
    {
        lat_curr = 2.0f;
    }
    float lat_min  = (lat_curr * 0.4f > 1.0f) ? (lat_curr * 0.4f) : 1.0f;
    float lat_max  = (lat_curr * 1.8f < 12.0f) ? (lat_curr * 1.8f) : 12.0f;
    float wfs_base = (psol_WFSfact > 0.1f) ? psol_WFSfact : 1.0f;
    float wfs_min  = 0.65f * wfs_base;
    float wfs_max  = 1.45f * wfs_base;

    double best_err = 1.0e38;
    float  opt_lat  = lat_curr;
    float  opt_wf   = wfs_base;

    for (float lat_cand = lat_min; lat_cand <= lat_max; lat_cand += 0.02f)
    {
        float lag_act  = lat_cand;
        int   l_int    = (int) lag_act;
        float l_frac   = lag_act - (float) l_int;
        int   t_start  = l_int + 3;
        int   t_end    = (int) nbspl - (l_int + 3);
        if (t_end <= t_start + 16)
        {
            continue;
        }
        for (float wf_cand = wfs_min; wf_cand <= wfs_max; wf_cand += 0.01f)
        {
            double err = 0.0;
            for (int ii = t_start; ii < t_end; ii++)
            {
                float tf   = (float) ii + lag_act;
                int   jj0  = (int) tf;
                float jfr  = tf - (float) jj0;
                int   jj1  = jj0 + 1;
                float ol0  = wf_cand * state->psOL_wfs[jj0] -
                             ((1.0f - l_frac) * state->psOL_dm[jj0 - l_int] +
                              l_frac * state->psOL_dm[jj0 - l_int - 1]);
                float ol1  = wf_cand * state->psOL_wfs[jj1] -
                             ((1.0f - l_frac) * state->psOL_dm[jj1 - l_int] +
                              l_frac * state->psOL_dm[jj1 - l_int - 1]);
                double olv = (1.0 - (double) jfr) * (double) ol0 + (double) jfr * (double) ol1;
                double res = olv - (double) state->psOL_probe[ii];
                err += res * res;
            }
            if (err < best_err)
            {
                best_err = err;
                opt_lat  = lat_cand;
                opt_wf   = wf_cand;
            }
        }
    }

    float g1 =
        (testOLupdategain >= 0.0f && testOLupdategain <= 1.0f) ? testOLupdategain : 0.5f;
    float g0       = 1.0f - g1;
    latencysoftwfr = g0 * latencysoftwfr + g1 * (opt_lat - latencyhardwfr);
    psol_WFSfact   = g0 * psol_WFSfact + g1 * opt_wf;

    if (fps != NULL && fps->md != NULL)
    {
        char ffname[STRINGMAXLEN_FULLFILENAME];
        WRITE_FULLFILENAME(ffname, "%s/cacaovars.bash", fps->md->datadir);
        FILE *fpout = fopen(ffname, "w");
        if (fpout != NULL)
        {
            fprintf(fpout, "export CACAO_PSOL_WFSFACT=%.4f\n", psol_WFSfact);
            fprintf(fpout, "export CACAO_LATENCYSOFTWFR=%.4f\n", latencysoftwfr);
            fprintf(fpout, "export CACAO_LATENCYFR=%.4f\n", latencyhardwfr + latencysoftwfr);
            fclose(fpout);
        }
    }
    processinfo_WriteMessage_fmt(processinfo, "testOL lag=%.3ffr WFSf=%.3f",
                                 latencyhardwfr + latencysoftwfr, psol_WFSfact);
}

static int mfilt_cmp_dbl(const void *a, const void *b)
{
    double da = *(const double *) a;
    double db = *(const double *) b;
    return (da > db) - (da < db);
}

static void mfilt_refresh_dmclip_norms(MFILT_STATE *state, uint32_t NBmode)
{
    if (!state->dmclip_ready || state->imgCMdm.ID == -1 || state->imgCMdm.im == NULL)
    {
        return;
    }
    const float *cm   = state->imgCMdm.im->array.F;
    uint32_t     npix = state->dmclip_npix;
    if (state->dmclip_cm_active != NULL)
    {
        memset(state->dmclip_cm_active, 0, sizeof(uint8_t) * npix);
    }
    double *diag_nz = (double *) malloc(sizeof(double) * NBmode);
    uint32_t n_nz   = 0;
    for (uint32_t mi = 0; mi < NBmode; mi++)
    {
        const float *row = &cm[(size_t) mi * npix];
        double       s   = 0.0;
        for (uint32_t p = 0; p < npix; p++)
        {
            double v = (double) row[p];
            s += v * v;
            if (state->dmclip_cm_active != NULL && fabs(v) > 1.0e-6)
            {
                state->dmclip_cm_active[p] = 1u;
            }
        }
        state->dmclip_inv_norm2[mi] = (s > 1.0e-12) ? (float) (1.0 / s) : 0.0f;
        if (diag_nz != NULL && s > 1.0e-12)
        {
            diag_nz[n_nz++] = s;
        }
    }

    /* Build exact Tikhonov-regularized pseudoinverse P_pinv = (CM * CM^T + lam I)^-1 * CM so
     * that P * P_pinv has all eigenvalues strictly in [0, 1) even for correlated or slaved
     * modal bases (preventing diagonal-projection Gram-overlap overshoot). */
    int pinv_ok = 0;
#if defined(HAVE_BLAS) && defined(HAVE_LAPACKE)
    if (state->dmclip_pinv != NULL && NBmode > 0 && NBmode <= 4096 && n_nz > 0)
    {
        uint32_t *act_cols = (uint32_t *) malloc(sizeof(uint32_t) * npix);
        uint32_t  n_act    = 0;
        if (act_cols != NULL)
        {
            for (uint32_t p = 0; p < npix; p++)
            {
                if (state->dmclip_cm_active == NULL || state->dmclip_cm_active[p])
                {
                    act_cols[n_act++] = p;
                }
            }
        }
        if (n_act > 0)
        {
            double *G = (double *) calloc((size_t) NBmode * NBmode, sizeof(double));
            double *B = (double *) malloc((size_t) NBmode * n_act * sizeof(double));
            if (G != NULL && B != NULL)
            {
                for (uint32_t mi = 0; mi < NBmode; mi++)
                {
                    const float *src = &cm[(size_t) mi * npix];
                    double      *dst = &B[(size_t) mi * n_act];
                    for (uint32_t k = 0; k < n_act; k++)
                    {
                        dst[k] = (double) src[act_cols[k]];
                    }
                }
                cblas_dsyrk(CblasRowMajor, CblasUpper, CblasNoTrans, (int) NBmode, (int) n_act,
                            1.0, B, (int) n_act, 0.0, G, (int) NBmode);

                qsort(diag_nz, n_nz, sizeof(double), mfilt_cmp_dbl);
                double med_d = diag_nz[n_nz / 2u];
                double lam   = 0.002 * med_d;
                if (lam < 1.0e-9)
                {
                    lam = 1.0e-9;
                }
                for (uint32_t mi = 0; mi < NBmode; mi++)
                {
                    G[(size_t) mi * NBmode + mi] += lam;
                }
                lapack_int info =
                    LAPACKE_dpotrf(LAPACK_ROW_MAJOR, 'U', (lapack_int) NBmode, G,
                                   (lapack_int) NBmode);
                if (info == 0)
                {
                    info = LAPACKE_dpotrs(LAPACK_ROW_MAJOR, 'U', (lapack_int) NBmode,
                                          (lapack_int) n_act, G, (lapack_int) NBmode, B,
                                          (lapack_int) n_act);
                }
                if (info == 0)
                {
                    memset(state->dmclip_pinv, 0, sizeof(float) * (size_t) NBmode * npix);
                    for (uint32_t mi = 0; mi < NBmode; mi++)
                    {
                        const double *src = &B[(size_t) mi * n_act];
                        float        *dst = &state->dmclip_pinv[(size_t) mi * npix];
                        for (uint32_t k = 0; k < n_act; k++)
                        {
                            dst[act_cols[k]] = (float) src[k];
                        }
                    }
                    pinv_ok = 1;
                }
            }
            free(B);
            free(G);
        }
        free(act_cols);
    }
#endif
    if (!pinv_ok && state->dmclip_pinv != NULL)
    {
        /* Safe normalized fallback if LAPACKE unavailable or NBmode > 4096 */
        double max_col_s = 1.0;
        for (uint32_t p = 0; p < npix; p++)
        {
            double cs = 0.0;
            for (uint32_t mi = 0; mi < NBmode; mi++)
            {
                float v = cm[(size_t) mi * npix + p];
                cs += (double) v * (double) v * (double) state->dmclip_inv_norm2[mi];
            }
            if (cs > max_col_s)
            {
                max_col_s = cs;
            }
        }
        float scale = (float) (1.0 / max_col_s);
        for (uint32_t mi = 0; mi < NBmode; mi++)
        {
            const float *src = &cm[(size_t) mi * npix];
            float       *dst = &state->dmclip_pinv[(size_t) mi * npix];
            float        f   = state->dmclip_inv_norm2[mi] * scale;
            for (uint32_t p = 0; p < npix; p++)
            {
                dst[p] = src[p] * f;
            }
        }
    }
    free(diag_nz);
    state->dmclip_cm_cnt0 = state->imgCMdm.md[0].cnt0;
}

/**
 * @brief Load 2D H_diag [N_in, L] or 3D H_mimo [N_in, N_in, L] FITS kernel for Dynamic PSOL.
 */
static int mfilt_load_dyn_kernel(PROCESSINFO *processinfo,
                                 MFILT_STATE *state,
                                 uint32_t     NBmode,
                                 const char  *raw_path)
{
    free(state->dyn_H_diag);
    free(state->dyn_H_mimo);
    state->dyn_H_diag = NULL;
    state->dyn_H_mimo = NULL;
    state->dyn_ready  = 0;
    state->dyn_mode   = 0;
    state->dyn_ntaps  = 0;
    state->dyn_nmode  = 0;
    memset(state->dyn_tap_nz, 0, sizeof(state->dyn_tap_nz));
    snprintf(state->dyn_loaded_path, sizeof(state->dyn_loaded_path), "%s",
             (raw_path != NULL) ? raw_path : "");

    if (raw_path == NULL || raw_path[0] == '\0' || strcmp(raw_path, "none") == 0)
    {
        return -1;
    }

#ifdef USE_CFITSIO
    const char *path   = (raw_path[0] == '!') ? (raw_path + 1) : raw_path;
    fitsfile   *fptr   = NULL;
    int         status = 0;
    if (fits_open_file(&fptr, path, READONLY, &status) != 0)
    {
        processinfo_WriteMessage_fmt(processinfo, "dynpsol: cannot open %s", path);
        return -1;
    }
    int  naxis    = 0;
    long naxes[3] = { 1, 1, 1 };
    fits_get_img_dim(fptr, &naxis, &status);
    if (status != 0 || (naxis != 2 && naxis != 3))
    {
        fits_close_file(fptr, &status);
        processinfo_WriteMessage_fmt(processinfo, "dynpsol: bad naxis=%d", naxis);
        return -1;
    }
    fits_get_img_size(fptr, naxis, naxes, &status);
    if (status != 0)
    {
        fits_close_file(fptr, &status);
        return -1;
    }

    LONGLONG nelem = (LONGLONG) naxes[0] * (LONGLONG) naxes[1] *
                     ((naxis == 3) ? (LONGLONG) naxes[2] : 1LL);
    float *raw = (float *) malloc(sizeof(float) * (size_t) nelem);
    if (raw == NULL)
    {
        fits_close_file(fptr, &status);
        return -1;
    }
    int anynul = 0;
    fits_read_img(fptr, TFLOAT, 1, nelem, NULL, raw, &anynul, &status);
    fits_close_file(fptr, &status);
    if (status != 0)
    {
        free(raw);
        return -1;
    }

    if (naxis == 2)
    {
        uint32_t f_nin = (uint32_t) naxes[0];
        uint32_t f_L   = (uint32_t) naxes[1];
        if (f_nin == 0 || f_L < 2 || f_L >= MFILT_NBDMTSTEP)
        {
            free(raw);
            processinfo_WriteMessage_fmt(processinfo, "dynpsol: bad 2D dims %ux%u", f_nin, f_L);
            return -1;
        }
        uint32_t n_dyn = (f_nin == 1) ? NBmode : ((f_nin < NBmode) ? f_nin : NBmode);
        float   *hd    = (float *) calloc((size_t) f_L * n_dyn, sizeof(float));
        if (hd == NULL)
        {
            free(raw);
            return -1;
        }
        for (uint32_t l = 0; l < f_L; l++)
        {
            float maxv = 0.0f;
            for (uint32_t m = 0; m < n_dyn; m++)
            {
                float v                  = (f_nin == 1) ? raw[l] : raw[(size_t) l * f_nin + m];
                hd[(size_t) l * n_dyn + m] = v;
                float av                 = fabsf(v);
                if (av > maxv)
                {
                    maxv = av;
                }
            }
            state->dyn_tap_nz[l] = (maxv > 1.0e-7f) ? 1u : 0u;
        }
        free(raw);
        state->dyn_H_diag = hd;
        state->dyn_mode   = 1;
        state->dyn_ntaps  = f_L;
        state->dyn_nmode  = n_dyn;
        state->dyn_ready  = 1;
        processinfo_WriteMessage_fmt(processinfo, "dynpsol: DIAG N=%u L=%u", n_dyn, f_L);
        return 0;
    }

    // 3D MIMO kernel [N_in, N_in, L]
    uint32_t f_nin = (uint32_t) naxes[0];
    uint32_t f_ns  = (uint32_t) naxes[1];
    uint32_t f_L   = (uint32_t) naxes[2];
    if (f_nin == 0 || f_nin != f_ns || f_L < 2 || f_L >= MFILT_NBDMTSTEP)
    {
        free(raw);
        processinfo_WriteMessage_fmt(processinfo, "dynpsol: bad 3D %ux%ux%u", f_nin, f_ns, f_L);
        return -1;
    }
    if (f_nin == 1)
    {
        float *hd = (float *) calloc((size_t) f_L * NBmode, sizeof(float));
        if (hd == NULL)
        {
            free(raw);
            return -1;
        }
        for (uint32_t l = 0; l < f_L; l++)
        {
            float v = raw[l];
            for (uint32_t m = 0; m < NBmode; m++)
            {
                hd[(size_t) l * NBmode + m] = v;
            }
            state->dyn_tap_nz[l] = (fabsf(v) > 1.0e-7f) ? 1u : 0u;
        }
        free(raw);
        state->dyn_H_diag = hd;
        state->dyn_mode   = 1;
        state->dyn_ntaps  = f_L;
        state->dyn_nmode  = NBmode;
        state->dyn_ready  = 1;
        processinfo_WriteMessage_fmt(processinfo, "dynpsol: DIAG(bcast) N=%u L=%u", NBmode, f_L);
        return 0;
    }

    uint32_t n_dyn = (f_nin < NBmode) ? f_nin : NBmode;
    float   *hm    = (float *) calloc((size_t) f_L * n_dyn * n_dyn, sizeof(float));
    if (hm == NULL)
    {
        free(raw);
        return -1;
    }
    for (uint32_t l = 0; l < f_L; l++)
    {
        float maxv = 0.0f;
        for (uint32_t s = 0; s < n_dyn; s++)
        {
            const float *src = &raw[((size_t) l * f_nin + s) * f_nin];
            float       *dst = &hm[((size_t) l * n_dyn + s) * n_dyn];
            for (uint32_t q = 0; q < n_dyn; q++)
            {
                float v  = src[q];
                dst[q]   = v;
                float av = fabsf(v);
                if (av > maxv)
                {
                    maxv = av;
                }
            }
        }
        state->dyn_tap_nz[l] = (maxv > 1.0e-7f) ? 1u : 0u;
    }
    free(raw);
    state->dyn_H_mimo = hm;
    state->dyn_mode   = 2;
    state->dyn_ntaps  = f_L;
    state->dyn_nmode  = n_dyn;
    state->dyn_ready  = 1;
    processinfo_WriteMessage_fmt(processinfo, "dynpsol: MIMO N=%u L=%u", n_dyn, f_L);
    return 0;
#else
    (void) processinfo;
    (void) NBmode;
    return -1;
#endif
}

/**
 * @brief Recompute and post out = fact * val, only when val or the fact stream changed.
 */
static void mfilt_update_scaled(PROCESSINFO *processinfo,
                                IMGID       *out,
                                IMGID       *fact,
                                float        val,
                                float       *valold,
                                uint64_t    *cntold,
                                uint32_t     NBmode)
{
    uint64_t cnt = fact->md->cnt0;
    if (val == *valold && cnt == *cntold)
    {
        return;
    }
    *valold = val;
    *cntold = cnt;
    for (uint32_t mi = 0; mi < NBmode; mi++)
    {
        out->im->array.F[mi] = fact->im->array.F[mi] * val;
    }
    processinfo_update_output_stream(processinfo, out->im, NULL);
}

/**
 * @brief Real-time modal filtering, PSOL reconstruction, and predictive control step.
 */
static MILK_HOT void modal_filter_step(PROCESSINFO *processinfo,
                                       FPS         *fps,
                                       IMAGE       *imginWFS,
                                       IMAGE       *imgout,
                                       MFILT_STATE *state)
{
    if (fps)
    {
        if (fps->md->processinfo_change_cnt != processinfo_change_cnt_local)
        {
            fps_to_processinfo(fps, processinfo);
            processinfo_change_cnt_local = fps->md->processinfo_change_cnt;
        }
    }

    if (!imginWFS || !imgout || !state)
    {
        return;
    }

    uint32_t NBmode = imginWFS->md[0].size[0];

    // Zero loop
    if (loopZERO)
    {
        memset(state->mvalDMc, 0, sizeof(float) * NBmode);
        memset(state->mvalout, 0, sizeof(float) * NBmode);
        memset(state->mvaloutapply, 0, sizeof(float) * NBmode);
        memset(state->mvalDMbuff, 0, sizeof(float) * NBmode * MFILT_NBDMTSTEP);
        memset(state->mvalDMOL, 0, sizeof(float) * NBmode);
        memset(state->pf_prev_mixf, 0, sizeof(float) * NBmode);
        memset(state->pf_prev_cmd, 0, sizeof(float) * NBmode);
        memset(state->ogprobecmd, 0, sizeof(float) * NBmode);
        state->ogprobe_hold_cnt = 0;
        state->dmclip_have_prev = 0;
        dmclip_clip_frames      = 0;
        dmclip_peak_um          = 0.0f;
        dmclip_peak_deficit_um  = 0.0f;
        if (state->cmodes_ready && state->cmodes_M > 0u)
        {
            memset(state->cmodes_u_rot, 0, sizeof(float) * state->cmodes_M);
            memset(state->cmodes_dm_notch, 0, sizeof(float) * state->cmodes_M);
            memset(state->cmodes_H_ol, 0,
                   sizeof(float) * (size_t) MFILT_CMODES_MAX_P * state->cmodes_M);
            state->cmodes_hist_head = 0u;
            state->cmodes_hist_fill = 0u;
            cmodes_notch_rms        = 0.0f;
        }
        mfilt_fgate_reset(&state->fgate);
        fgate_out_w_min         = 1.0f;
        fgate_out_w_lo_med      = 1.0f;
        fgate_out_w_hi_med      = 1.0f;
        fgate_out_dt_us         = 0.0f;
        fgate_out_updates       = 0;
        imgout->md[0].write = 1;
        memset(imgout->array.F, 0, sizeof(float) * NBmode);
        processinfo_update_output_stream(processinfo, imgout, NULL);
        loopZERO = 0;
    }

    if (loopON == 1)
    {
        if (loopNBstep > 0)
        {
            loopNBstep = loopNBstep - 1;
        }
        if (loopNBstep == 0)
        {
            loopON     = 0;
            loopNBstep = 1;
        }

        // Aux DM modulation factor
        float auxDMfact = auxDMmvalmixfact;
        if (auxDMmvalmodulate == 1 && auxDMmvalmodperiod > 0.1f)
        {
            state->modpha += 1.0 / (double) auxDMmvalmodperiod;
            if (state->modpha > 1.0)
            {
                state->modpha -= 1.0;
            }
            auxDMfact *= sinf(2.0f * (float) M_PI * (float) state->modpha);
        }

        // External DM modal state update
        uint64_t imgmodevalDMfcnt0 = state->imgmodevalDMf.md[0].cnt0;
        if (imgmodevalDMfcnt0 != state->imgmodevalDMfcnt0old)
        {
            state->imgmodevalDMfcnt0old = imgmodevalDMfcnt0;
            memcpy(state->mvalDMc, state->imgmodevalDMf.im->array.F, sizeof(float) * NBmode);
            if (state->cmodes_ready && state->cmodes_was_on && state->cmodes_M > 0u)
            {
                mfilt_matvec_f32(state->cmodes_M, state->cmodes_M, state->cmodes_A_in,
                                 state->mvalDMc, state->cmodes_u_rot);
            }
        }

        // Refresh Gain / Mult / Limit streams when scalar or per-mode factors change
        int upd_gml = 0;
        if (loopgain != state->prev_loopgain || loopmult != state->prev_loopmult ||
            looplimit != state->prev_looplimit ||
            state->imgmgainfact.md[0].cnt0 != state->prev_mgf_cnt0 ||
            state->imgmmultfact.md[0].cnt0 != state->prev_mmf_cnt0 ||
            state->imgmlimitfact.md[0].cnt0 != state->prev_mlf_cnt0)
        {
            upd_gml               = 1;
            state->prev_loopgain  = loopgain;
            state->prev_loopmult  = loopmult;
            state->prev_looplimit = looplimit;
            state->prev_mgf_cnt0  = state->imgmgainfact.md[0].cnt0;
            state->prev_mmf_cnt0  = state->imgmmultfact.md[0].cnt0;
            state->prev_mlf_cnt0  = state->imgmlimitfact.md[0].cnt0;
            for (uint32_t mi = 0; mi < NBmode; mi++)
            {
                float mg_v = state->imgmgainfact.im->array.F[mi] * loopgain;
                float mm_v = state->imgmmultfact.im->array.F[mi] * loopmult;
                if (!isfinite(mg_v) || mg_v < 0.0f)
                {
                    mg_v = 0.0f;
                }
                else if (mg_v > 2.0f)
                {
                    mg_v = 2.0f;
                }
                if (!isfinite(mm_v) || mm_v < 0.0f)
                {
                    mm_v = 0.0f;
                }
                else if (mm_v > 1.0f)
                {
                    mm_v = 1.0f;
                }
                state->imgmgain.im->array.F[mi]  = mg_v;
                state->imgmmult.im->array.F[mi]  = mm_v;
                state->imgmlimit.im->array.F[mi] = state->imgmlimitfact.im->array.F[mi] * looplimit;
            }
            ImageStreamIO_UpdateIm(state->imgmgain.im);
            ImageStreamIO_UpdateIm(state->imgmmult.im);
            ImageStreamIO_UpdateIm(state->imgmlimit.im);
        }
        (void) upd_gml;

        // Prepare optional testOL chirp probe (excluded from PSOL DM history)
        state->testOL_pokecmd     = 0.0f;
        state->testOL_active_mode = (testOLmode < NBmode) ? testOLmode : 0;
        if (testOL == 1 && compOL == 1)
        {
            uint32_t nbspl = (testOLnbsample >= 64) ? testOLnbsample : 400;
            if (testOLcnt == 0 && state->psOL_cap < nbspl)
            {
                free(state->psOL_probe);
                free(state->psOL_wfs);
                free(state->psOL_dm);
                state->psOL_probe = (float *) calloc(nbspl, sizeof(float));
                state->psOL_wfs   = (float *) calloc(nbspl, sizeof(float));
                state->psOL_dm    = (float *) calloc(nbspl, sizeof(float));
                state->psOL_cap   = nbspl;
            }
            float x               = (float) testOLcnt / (float) nbspl;
            float freqfact        = 0.02f + 1.98f * x;
            state->testOL_pokecmd = testOLampl * sinf((float) testOLcnt * 0.16f * freqfact);
        }

        // Optional low-RMS orthogonal exogenous probe for online optical-gain ID
        if (ogprobe_enable == 1)
        {
            uint32_t hold = (ogprobe_hold >= 1) ? ogprobe_hold : 1;
            if (state->ogprobe_hold_cnt == 0 || !state->ogprobe_was_on)
            {
                uint32_t eff_nb =
                    (ogprobe_nbmode > 0 && ogprobe_nbmode < NBmode) ? ogprobe_nbmode : NBmode;
                uint32_t start = (ogprobe_start < eff_nb) ? ogprobe_start : eff_nb;
                uint32_t st    = (ogprobe_stride >= 1) ? ogprobe_stride : 1;
                const float *restrict pw = state->imgmogprobew.im->array.F;
                memset(state->ogprobecmd, 0, sizeof(float) * NBmode);
                uint64_t rng = state->ogprobe_rng;
                for (uint32_t mi = start; mi < eff_nb; mi += st)
                {
                    float w = pw[mi];
                    if (w == 0.0f)
                    {
                        continue;
                    }
                    rng ^= rng >> 12;
                    rng ^= rng << 25;
                    rng ^= rng >> 27;
                    float sgn = ((rng * 0x2545F4914F6CDD1DULL) >> 63) ? 1.0f : -1.0f;
                    state->ogprobecmd[mi] = sgn * ogprobe_ampl * w;
                }
                state->ogprobe_rng      = rng;
                state->ogprobe_hold_cnt = hold;
            }
            state->ogprobe_hold_cnt--;
            state->ogprobe_was_on = 1;
        }
        else if (state->ogprobe_was_on)
        {
            memset(state->ogprobecmd, 0, sizeof(float) * NBmode);
            state->ogprobe_hold_cnt = 0;
            state->ogprobe_was_on   = 0;
        }

        // Optional realized-OPD deficit (dm01deficit / dm01actual - dm01disp) or stroke rail
        // tracking anti-windup and exact realized-DM PSOL via P_pinv = (CM CM^T + lam I)^-1 CM
        if (dmclip_enable == 1 && dmclip_defstream[0] != '\0' &&
            strcmp(dmclip_defstream, "none") != 0 && state->imgDMdef.ID == -1 &&
            (state->dmdef_probe_cnt++ % 100u) == 0u)
        {
            (void) mfilt_try_attach_shm(dmclip_defstream, &state->imgDMdef, dcimg, dcnimg);
        }
        if (dmclip_enable == 1 && dmclip_actstream[0] != '\0' &&
            strcmp(dmclip_actstream, "none") != 0 && state->imgDMact.ID == -1 &&
            (state->dmact_probe_cnt++ % 100u) == 0u)
        {
            (void) mfilt_try_attach_shm(dmclip_actstream, &state->imgDMact, dcimg, dcnimg);
        }
        const int use_defstream =
            (state->imgDMdef.ID != -1 && state->imgDMdef.im != NULL &&
             state->imgDMdef.md[0].datatype == _DATATYPE_FLOAT &&
             (uint32_t) state->imgDMdef.md[0].nelement == state->dmclip_npix &&
             state->imgDMdef.md[0].cnt0 > 0);
        const int use_actstream =
            (!use_defstream && state->imgDMact.ID != -1 && state->imgDMact.im != NULL &&
             state->imgDMact.md[0].datatype == _DATATYPE_FLOAT &&
             (uint32_t) state->imgDMact.md[0].nelement == state->dmclip_npix &&
             state->imgDMact.md[0].cnt0 > 0);
        const int use_realized_fb = (use_defstream || use_actstream);

        int dmclip_active = 0;
        if (dmclip_enable == 1 && (use_realized_fb || dmclip_maxstroke > 0.0f) &&
            state->dmclip_ready && testOL == 0 && selfRMenable == 0 &&
            state->imgDMclip.im->md[0].cnt0 > 0)
        {
            if (state->imgCMdm.md[0].cnt0 != state->dmclip_cm_cnt0)
            {
                mfilt_refresh_dmclip_norms(state, NBmode);
            }
            const float *restrict u_disp = state->imgDMclip.im->array.F;
            const uint32_t npix          = state->dmclip_npix;
            uint32_t       nclip         = 0;
            float          pk            = 0.0f;
            float          pk_def        = 0.0f;

            if (use_defstream)
            {
                const float   *restrict u_def  = state->imgDMdef.im->array.F;
                const uint8_t *restrict cm_act = state->dmclip_cm_active;
                for (uint32_t p = 0; p < npix; p++)
                {
                    float au = fabsf(u_disp[p]);
                    if (au > pk)
                    {
                        pk = au;
                    }
                    if (cm_act != NULL && !cm_act[p])
                    {
                        continue;
                    }
                    float dw  = u_def[p];
                    float adw = fabsf(dw);
                    if (adw > pk_def)
                    {
                        pk_def = adw;
                    }
                    if (adw > 1.0e-5f)
                    {
                        state->dmclip_idx[nclip] = p;
                        state->dmclip_du[nclip]  = dw;
                        nclip++;
                    }
                }
            }
            else if (use_actstream)
            {
                const float   *restrict u_act  = state->imgDMact.im->array.F;
                const uint8_t *restrict cm_act = state->dmclip_cm_active;
                for (uint32_t p = 0; p < npix; p++)
                {
                    float u  = u_disp[p];
                    float au = fabsf(u);
                    if (au > pk)
                    {
                        pk = au;
                    }
                    if (cm_act != NULL && !cm_act[p])
                    {
                        continue;
                    }
                    float dw  = u_act[p] - u;
                    float adw = fabsf(dw);
                    if (adw > pk_def)
                    {
                        pk_def = adw;
                    }
                    if (adw > 1.0e-5f)
                    {
                        state->dmclip_idx[nclip] = p;
                        state->dmclip_du[nclip]  = dw;
                        nclip++;
                    }
                }
            }
            else
            {
                const float umax = dmclip_maxstroke;
                for (uint32_t p = 0; p < npix; p++)
                {
                    float u  = u_disp[p];
                    float au = fabsf(u);
                    if (au > pk)
                    {
                        pk = au;
                    }
                    if (u > umax)
                    {
                        float dw = umax - u;
                        state->dmclip_idx[nclip] = p;
                        state->dmclip_du[nclip]  = dw;
                        if (-dw > pk_def)
                        {
                            pk_def = -dw;
                        }
                        nclip++;
                    }
                    else if (u < -umax)
                    {
                        float dw = -umax - u;
                        state->dmclip_idx[nclip] = p;
                        state->dmclip_du[nclip]  = dw;
                        if (dw > pk_def)
                        {
                            pk_def = dw;
                        }
                        nclip++;
                    }
                }
            }
            if (pk > dmclip_peak_um)
            {
                dmclip_peak_um = pk;
            }
            if (pk_def > dmclip_peak_deficit_um)
            {
                dmclip_peak_deficit_um = pk_def;
            }
            if (nclip > 0)
            {
                dmclip_clip_frames++;
                const float g_aw_cap = use_realized_fb ? 0.85f : 0.50f;
                float       g_aw     = dmclip_gain;
                if (g_aw < 0.0f)
                {
                    g_aw = 0.0f;
                }
                else if (g_aw > g_aw_cap)
                {
                    g_aw = g_aw_cap;
                }
                float g_psol = use_realized_fb ? dmclip_psol_gain : (1.5f * g_aw);
                if (g_psol < 0.0f)
                {
                    g_psol = 0.0f;
                }
                else if (g_psol > (use_realized_fb ? 1.0f : 0.70f))
                {
                    g_psol = use_realized_fb ? 1.0f : 0.70f;
                }
                const float *restrict pinv    = state->dmclip_pinv;
                const uint32_t *restrict cidx = state->dmclip_idx;
                const float *restrict    cdu  = state->dmclip_du;
                int prev_slot = (state->DMtstep - 1 + MFILT_NBDMTSTEP) % MFILT_NBDMTSTEP;
                float *restrict dm_prev =
                    (compOL == 1 && state->dmclip_have_prev)
                        ? &state->mvalDMbuff[(size_t) prev_slot * NBmode]
                        : NULL;

                uint32_t m_start = (dmclip_start < NBmode) ? dmclip_start : NBmode;
                uint32_t mi_beg  = (use_realized_fb && dm_prev != NULL) ? 0u : m_start;
                for (uint32_t mi = 0; mi < mi_beg; mi++)
                {
                    state->dmclip_aw[mi] = 0.0f;
                }
                for (uint32_t mi = mi_beg; mi < NBmode; mi++)
                {
                    const float *restrict prow = &pinv[(size_t) mi * npix];
                    float acc = 0.0f;
                    for (uint32_t j = 0; j < nclip; j++)
                    {
                        acc += prow[cidx[j]] * cdu[j];
                    }
                    if (dm_prev != NULL)
                    {
                        dm_prev[mi] += g_psol * acc;
                    }
                    if (mi >= m_start)
                    {
                        float aw             = g_aw * acc;
                        state->dmclip_aw[mi] = aw;
                        state->mvalDMc[mi]  += aw;
                    }
                    else
                    {
                        state->dmclip_aw[mi] = 0.0f;
                    }
                }
                dmclip_active = (m_start < NBmode);
            }
        }

        // Optional live reconstructor modal gain stream (aol<N>_wfsRecGain)
        if (use_recgain == 1 && state->imgrecgain.ID == -1 && (state->recgain_probe_cnt++ % 200u) == 0u)
        {
            (void) mfilt_try_attach_shm(state->recgain_name, &state->imgrecgain, dcimg, dcnimg);
        }
        const float *restrict recg =
            (use_recgain == 1 && state->imgrecgain.ID != -1 &&
             state->imgrecgain.md[0].datatype == _DATATYPE_FLOAT &&
             state->imgrecgain.md[0].nelement >= NBmode)
                ? state->imgrecgain.im->array.F
                : NULL;
        const float rg_floor = (recgain_min > 0.05f && recgain_min <= 1.0f) ? recgain_min : 0.25f;

        // Standard Modal Leaky-Integrator Step
        const float *restrict wfs_in = imginWFS->array.F;
        const float *restrict zpo    = state->imgmzeropoint.im->array.F;
        const float *restrict mg     = state->imgmgain.im->array.F;
        const float *restrict mm     = state->imgmmult.im->array.F;
        const float *restrict ml     = state->imgmlimit.im->array.F;
        const float *restrict aux    = state->imgauxmDM.im->array.F;

        int use_pf      = (enablePF == 1) && (compOL == 1);
        int pf_parallel = (PF_mode == 1u);

        // Optional live Fisher-information gate matrix W_k
        MFILT_FGATE_CFG fg_cfg = {
            .enable      = (fgate_enable == 1 && testOL == 0 && selfRMenable == 0),
            .mode        = fgate_mode,
            .blk_enable  = (fgate_blk_enable == 1),
            .psol_enable = (fgate_psol == 1),
            .sig_source  = fgate_sig_source,
            .gamma       = fgate_gamma,
            .noise_max   = fgate_noise_max,
            .leak_blind  = (fgate_leak_blind >= 0.0f && fgate_leak_blind <= 0.5f) ? fgate_leak_blind
                                                                                  : 0.0f,
            .ema_alpha   = fgate_ema_alpha,
            .ref_alpha   = fgate_ref_alpha,
            .w_min       = fgate_w_min,
            .min_period  = fgate_min_period,
        };
        int use_fgate = 0;
        if (fg_cfg.enable)
        {
            const float *pfs_cur =
                (state->imgoutPFstat.im != NULL) ? state->imgoutPFstat.im->array.F : NULL;
            mfilt_fgate_step_update(&state->fgate, &fg_cfg, pfs_cur, use_pf, (compOL == 1),
                                    state->imgmgainfact.md[0].cnt0, dcimg, dcnimg,
                                    mfilt_try_attach_shm);
            use_fgate          = state->fgate.has_valid_w;
            fgate_out_w_min    = state->fgate.out_w_min;
            fgate_out_w_lo_med = state->fgate.out_w_lo_med;
            fgate_out_w_hi_med = state->fgate.out_w_hi_med;
            fgate_out_dt_us    = state->fgate.out_dt_us;
            fgate_out_updates  = state->fgate.n_updates;
        }

        // If parallel PF was previously active and PF is now disabled or switched back to
        // convex, bumplessly absorb the previous feedforward offset into the integrator state.
        if (!use_pf || !pf_parallel)
        {
            for (uint32_t mi = 0; mi < NBmode; mi++)
            {
                if (state->pf_prev_mixf[mi] != 0.0f)
                {
                    float dmc = state->mvalDMc[mi] +
                                state->pf_prev_mixf[mi] * state->pf_prev_cmd[mi];
                    float limit = ml[mi];
                    if (dmc > limit)
                    {
                        dmc = limit;
                    }
                    else if (dmc < -limit)
                    {
                        dmc = -limit;
                    }
                    state->mvalDMc[mi]      = dmc;
                    state->pf_prev_mixf[mi] = 0.0f;
                    state->pf_prev_cmd[mi]  = 0.0f;
                }
            }
        }

        if (use_fgate)
        {
            for (uint32_t mi = 0; mi < NBmode; mi++)
            {
                float e = zpo[mi] - wfs_in[mi];
                /* Prevent double-shrinkage with faint_noise_max_rad wfsRecGain in absolute mode */
                if (recg != NULL && integrator_use_recgain == 0)
                {
                    float ib = state->fgate.inc_blend[mi];
                    if (ib < 0.999f)
                    {
                        float rg = recg[mi];
                        if (!isfinite(rg) || rg < rg_floor) rg = rg_floor;
                        else if (rg > 4.0f) rg = 4.0f;
                        float rg_eff = 1.0f + (rg - 1.0f) * (1.0f - ib);
                        e /= rg_eff;
                    }
                }
                state->fgate.e_raw[mi] = e;
            }
            mfilt_fgate_apply_ctrl(&state->fgate, &fg_cfg, state->mvalDMc);
        }

        // Decoupled Inner CMODES: poll ping-pong updates and handle bumpless engage/disengage
        int cm_active     = (cmodes_enable == 1 && state->cmodes_ready && state->cmodes_M > 0u);
        int cm_rot_int_on = (cm_active && cmodes_rot_int == 1);
        if (cm_active)
        {
            const uint32_t cm_M = state->cmodes_M;
            if (!state->cmodes_was_on)
            {
                /* Bumpless engage: project current outer integrator state into active A_in */
                mfilt_matvec_f32(cm_M, cm_M, state->cmodes_A_in, state->mvalDMc,
                                 state->cmodes_u_rot);
                state->cmodes_was_on = 1;
            }
            else if (cm_rot_int_on && dmclip_active)
            {
                /* Sync dmclip pullback into rotated integrator state */
                mfilt_matvec_add_f32(cm_M, cm_M, state->cmodes_A_in, state->dmclip_aw,
                                     state->cmodes_u_rot);
            }
            mfilt_cmodes_poll_swap(processinfo, state);

            if (cm_rot_int_on)
            {
                /* Rotated integrator on leading cm_M modes */
                for (uint32_t mi = 0; mi < cm_M; mi++)
                {
                    float rg_inv = 1.0f;
                    if (integrator_use_recgain == 1 && recg != NULL)
                    {
                        float rg = recg[mi];
                        if (!isfinite(rg) || rg < rg_floor) rg = rg_floor;
                        else if (rg > 4.0f) rg = 4.0f;
                        rg_inv = 1.0f / rg;
                    }
                    float err_m = use_fgate ? state->fgate.e_gated[mi] : (zpo[mi] - wfs_in[mi]);
                    state->cmodes_e_outer[mi] = err_m * rg_inv;
                }
                mfilt_matvec_f32(cm_M, cm_M, state->cmodes_A_in, state->cmodes_e_outer,
                                 state->cmodes_e_rot);

                for (uint32_t j = 0; j < cm_M; j++)
                {
                    float gj = 0.0f;
                    float aj = 0.0f;
                    if (state->cmodes_has_params)
                    {
                        const float *prow = &state->cmodes_params[(size_t) j * MFILT_CMODES_PSTRIDE];
                        gj                = prow[0];
                        aj                = prow[1];
                    }
                    if (!(gj > 0.0f && isfinite(gj)))
                    {
                        /* Inherit outer mg via Rayleigh projection sum_i A_in[j,i]*A_out[i,j]*mg[i] */
                        const float *ain_row = &state->cmodes_A_in[(size_t) j * cm_M];
                        float        g_acc   = 0.0f;
                        float        w_acc   = 0.0f;
                        for (uint32_t i = 0; i < cm_M; i++)
                        {
                            float w = ain_row[i] * state->cmodes_A_out[(size_t) i * cm_M + j];
                            if (w > 0.0f)
                            {
                                g_acc += w * mg[i];
                                w_acc += w;
                            }
                        }
                        gj = (w_acc > 1.0e-6f) ? (g_acc / w_acc) : mg[j];
                    }
                    if (!(aj > 0.0f && isfinite(aj)))
                    {
                        const float *ain_row = &state->cmodes_A_in[(size_t) j * cm_M];
                        float        a_acc   = 0.0f;
                        float        w_acc   = 0.0f;
                        for (uint32_t i = 0; i < cm_M; i++)
                        {
                            float w = ain_row[i] * state->cmodes_A_out[(size_t) i * cm_M + j];
                            if (w > 0.0f)
                            {
                                a_acc += w * mm[i];
                                w_acc += w;
                            }
                        }
                        aj = (w_acc > 1.0e-6f) ? (a_acc / w_acc) : mm[j];
                    }
                    if (gj > 0.95f) gj = 0.95f;
                    if (gj < 0.0f) gj = 0.0f;
                    if (aj > 0.9999f) aj = 0.9999f;
                    if (aj < 0.50f) aj = 0.50f;
                    state->cmodes_u_rot[j] = aj * state->cmodes_u_rot[j] + gj * state->cmodes_e_rot[j];
                }

                mfilt_matvec_f32(cm_M, cm_M, state->cmodes_A_out, state->cmodes_u_rot,
                                 state->cmodes_u_outer);

                int any_clip_cm = 0;
                for (uint32_t mi = 0; mi < cm_M; mi++)
                {
                    float u_pre = state->cmodes_u_outer[mi];
                    float dmc   = u_pre;
                    if (use_fgate && fg_cfg.leak_blind > 0.0f)
                    {
                        dmc -= fg_cfg.leak_blind * state->fgate.u_blind[mi];
                    }
                    float limit = ml[mi];
                    if (dmc > limit)
                    {
                        dmc = limit;
                        state->mlimitcntarray[mi]++;
                    }
                    else if (dmc < -limit)
                    {
                        dmc = -limit;
                        state->mlimitcntarray[mi]++;
                    }
                    float du = dmc - u_pre;
                    if (du != 0.0f)
                    {
                        any_clip_cm = 1;
                    }
                    state->cmodes_e_outer[mi] = du;
                    state->mvalDMc[mi]        = dmc;
                    if (auxDMmvalenable == 1)
                    {
                        state->mvalout[mi] = dmc + auxDMfact * aux[mi];
                    }
                    else
                    {
                        state->mvalout[mi] = dmc;
                    }
                    state->mvaloutapply[mi] =
                        state->mvalout[mi] + state->selfRMpokecmd[mi] + state->ogprobecmd[mi];
                }
                if (any_clip_cm)
                {
                    mfilt_matvec_add_f32(cm_M, cm_M, state->cmodes_A_in, state->cmodes_e_outer,
                                         state->cmodes_u_rot);
                }
            }
        }
        else if (state->cmodes_was_on)
        {
            state->cmodes_was_on = 0;
            cmodes_notch_rms     = 0.0f;
        }

        uint32_t mi_int_start = cm_rot_int_on ? state->cmodes_M : 0u;
        for (uint32_t mi = mi_int_start; mi < NBmode; mi++)
        {
            float eff_mg = mg[mi];
            if (integrator_use_recgain == 1 && recg != NULL)
            {
                float rg = recg[mi];
                if (!isfinite(rg) || rg < rg_floor) rg = rg_floor;
                else if (rg > 4.0f) rg = 4.0f;
                eff_mg /= rg;
                if (eff_mg > 0.95f) eff_mg = 0.95f;
            }
            float err_m = use_fgate ? state->fgate.e_gated[mi] : (zpo[mi] - wfs_in[mi]);
            float dmval = err_m * eff_mg;
            float dmc   = dmval + state->mvalDMc[mi] * mm[mi];
            if (use_fgate && fg_cfg.leak_blind > 0.0f)
            {
                dmc -= fg_cfg.leak_blind * state->fgate.u_blind[mi];
            }
            float limit = ml[mi];
            if (dmc > limit)
            {
                dmc = limit;
                state->mlimitcntarray[mi]++;
            }
            else if (dmc < -limit)
            {
                dmc = -limit;
                state->mlimitcntarray[mi]++;
            }
            state->mvalDMc[mi] = dmc;

            if (auxDMmvalenable == 1)
            {
                state->mvalout[mi] = dmc + auxDMfact * aux[mi];
            }
            else
            {
                state->mvalout[mi] = dmc;
            }
            state->mvaloutapply[mi] =
                state->mvalout[mi] + state->selfRMpokecmd[mi] + state->ogprobecmd[mi];
        }
        if (testOL == 1 && compOL == 1)
        {
            state->mvaloutapply[state->testOL_active_mode] += state->testOL_pokecmd;
        }
        state->modal_limit_counter++;

        int defer_int_emit =
            (!use_pf && cm_active && cmodes_notch_enable == 1 && compOL == 1 &&
             state->cmodes_has_params);

        // Emit immediately on critical path when PF is disabled (unless deferred for CMODES notch)
        if (!use_pf && !defer_int_emit)
        {
            if (fg_cfg.enable && compOL == 0)
            {
                mfilt_fgate_update_stats_from_prev(&state->fgate, NULL,
                                                   use_fgate ? state->fgate.e_raw : NULL, &fg_cfg);
            }
            memset(state->mvalvelapply, 0, sizeof(float) * NBmode);
            if (PF_mr_enable == 1)
            {
                state->imgDMtraj.md[0].write = 1;
                memcpy(state->imgDMtraj.im->array.F, state->mvaloutapply, sizeof(float) * NBmode);
                memset(&state->imgDMtraj.im->array.F[NBmode], 0, sizeof(float) * NBmode);
                processinfo_update_output_stream(processinfo, state->imgDMtraj.im, NULL);
            }
            if (!(PF_mr_enable == 1 && PF_mr_pacer_out == 1))
            {
                imgout->md[0].write = 1;
                memcpy(imgout->array.F, state->mvaloutapply, sizeof(float) * NBmode);
                processinfo_update_output_stream(processinfo, imgout, NULL);
            }
        }

        // Pseudo-Open-Loop (PSOL) Reconstruction & Optional Predictive Control
        if (compOL == 1)
        {
            int   next_tstep     = (state->DMtstep + 1) % MFILT_NBDMTSTEP;
            float latencytotalfr = latencyhardwfr + latencysoftwfr;
            if (latencytotalfr < 1.0f)
            {
                latencytotalfr = 1.0f;
            }
            if (latencytotalfr > (float) (MFILT_NBDMTSTEP - 3))
            {
                latencytotalfr = (float) (MFILT_NBDMTSTEP - 3);
            }
            int   latint   = (int) latencytotalfr;
            float latfrac  = latencytotalfr - (float) latint;
            int   DMtstep1 = state->DMtstep - latint;
            int   DMtstep0 = DMtstep1 - 1;
            while (DMtstep1 < 0)
            {
                DMtstep1 += MFILT_NBDMTSTEP;
            }
            while (DMtstep0 < 0)
            {
                DMtstep0 += MFILT_NBDMTSTEP;
            }

            uint64_t PFcnt = state->imgmvalPF.md[0].cnt0;
            if (use_pf && state->semindex_PF >= 0)
            {
                while (ImageStreamIO_semtrywait(state->imgmvalPF.im, state->semindex_PF) == 0)
                {
                }
            }

            const float *restrict dm_b0  = &state->mvalDMbuff[(size_t) DMtstep0 * NBmode];
            const float *restrict dm_b1  = &state->mvalDMbuff[(size_t) DMtstep1 * NBmode];
            const float *restrict mwfsf  = state->imgmWFSfact.im->array.F;
            float       *restrict ol_out = state->imgOLmval.im->array.F;
            float w_b1                   = 1.0f - latfrac;

            // Lazy-load or reload Dynamic PSOL kernel off hot path when enabled/changed
            if (dynpsol_enable == 1)
            {
                int need_load = (dynpsol_reload == 1) ||
                                (strcmp(dynpsol_kernel, state->dyn_loaded_path) != 0) ||
                                (!state->dyn_ready && state->dyn_prev_enable == 0);
                if (need_load)
                {
                    (void) mfilt_load_dyn_kernel(processinfo, state, NBmode, dynpsol_kernel);
                    dynpsol_reload = 0;
                }
                dynpsol_mode  = state->dyn_ready ? state->dyn_mode : 0u;
                dynpsol_ntaps = state->dyn_ready ? state->dyn_ntaps : 0u;
                dynpsol_nmode = state->dyn_ready ? state->dyn_nmode : 0u;
            }
            else if (state->dyn_prev_enable != 0)
            {
                dynpsol_mode  = 0;
                dynpsol_ntaps = 0;
                dynpsol_nmode = 0;
            }
            state->dyn_prev_enable = (dynpsol_enable != 0);

            state->imgOLmval.md[0].write = 1;
            if (dynpsol_enable == 1 && state->dyn_ready)
            {
                uint32_t n_dyn = state->dyn_nmode;
                uint32_t L     = state->dyn_ntaps;
                memset(state->mvalDMOL, 0, sizeof(float) * n_dyn);

                if (state->dyn_mode == 1)
                {
                    for (uint32_t l = 1; l < L; l++)
                    {
                        if (!state->dyn_tap_nz[l])
                        {
                            continue;
                        }
                        uint32_t slot =
                            (uint32_t) (state->DMtstep - (int) l) & (MFILT_NBDMTSTEP - 1);
                        const float *restrict u_l = &state->mvalDMbuff[(size_t) slot * NBmode];
                        const float *restrict h_l = &state->dyn_H_diag[(size_t) l * n_dyn];
                        for (uint32_t mi = 0; mi < n_dyn; mi++)
                        {
                            state->mvalDMOL[mi] += h_l[mi] * u_l[mi];
                        }
                    }
                }
                else if (state->dyn_mode == 2)
                {
                    for (uint32_t l = 1; l < L; l++)
                    {
                        if (!state->dyn_tap_nz[l])
                        {
                            continue;
                        }
                        uint32_t slot =
                            (uint32_t) (state->DMtstep - (int) l) & (MFILT_NBDMTSTEP - 1);
                        const float *restrict u_l = &state->mvalDMbuff[(size_t) slot * NBmode];
                        const float *restrict h_l =
                            &state->dyn_H_mimo[(size_t) l * n_dyn * n_dyn];
#ifdef HAVE_BLAS
                        cblas_sgemv(CblasRowMajor, CblasNoTrans, (int) n_dyn, (int) n_dyn, 1.0f,
                                    h_l, (int) n_dyn, u_l, 1, 1.0f, state->mvalDMOL, 1);
#else
                        for (uint32_t s = 0; s < n_dyn; s++)
                        {
                            const float *restrict h_row = &h_l[(size_t) s * n_dyn];
                            float acc                   = 0.0f;
                            for (uint32_t q = 0; q < n_dyn; q++)
                            {
                                acc += h_row[q] * u_l[q];
                            }
                            state->mvalDMOL[s] += acc;
                        }
#endif
                    }
                }

                // Hybrid fallback for uncalibrated high-order modes (mi >= n_dyn)
                for (uint32_t mi = n_dyn; mi < NBmode; mi++)
                {
                    state->mvalDMOL[mi] = latfrac * dm_b0[mi] + w_b1 * dm_b1[mi];
                }
                if (PF_mr_enable == 1 && PF_mr_substeps > 1u)
                {
                    const float *restrict dmv_b0 = &state->mvalDMvelbuff[(size_t) DMtstep0 * NBmode];
                    const float *restrict dmv_b1 = &state->mvalDMvelbuff[(size_t) DMtstep1 * NBmode];
                    float c_ramp                 = 0.5f * latfrac * w_b1;
                    for (uint32_t mi = 0; mi < NBmode; mi++)
                    {
                        state->mvalDMOL[mi] += c_ramp * (dmv_b0[mi] - dmv_b1[mi]);
                    }
                }
                for (uint32_t mi = 0; mi < NBmode; mi++)
                {
                    float rg = 1.0f;
                    if (recg != NULL)
                    {
                        rg = recg[mi];
                        if (!isfinite(rg) || rg < rg_floor) rg = rg_floor;
                        else if (rg > 4.0f) rg = 4.0f;
                    }
                    ol_out[mi] =
                        ((psol_WFSfact * mwfsf[mi]) / rg) * wfs_in[mi] - state->mvalDMOL[mi];
                }
            }
            else
            {
                const float *restrict dmv_b0 = &state->mvalDMvelbuff[(size_t) DMtstep0 * NBmode];
                const float *restrict dmv_b1 = &state->mvalDMvelbuff[(size_t) DMtstep1 * NBmode];
                float c_ramp =
                    (PF_mr_enable == 1 && PF_mr_substeps > 1u) ? (0.5f * latfrac * w_b1) : 0.0f;
                for (uint32_t mi = 0; mi < NBmode; mi++)
                {
                    float tmpmDMval = latfrac * dm_b0[mi] + w_b1 * dm_b1[mi] +
                                      c_ramp * (dmv_b0[mi] - dmv_b1[mi]);
                    state->mvalDMOL[mi] = tmpmDMval;
                    float rg            = 1.0f;
                    if (recg != NULL)
                    {
                        rg = recg[mi];
                        if (!isfinite(rg) || rg < rg_floor) rg = rg_floor;
                        else if (rg > 4.0f) rg = 4.0f;
                    }
                    ol_out[mi] = ((psol_WFSfact * mwfsf[mi]) / rg) * wfs_in[mi] - tmpmDMval;
                }
            }

            // Update Fisher-gate variance EMAs from RAW un-gated PSOL/WFS (prevents self-shrinkage)
            if (fg_cfg.enable)
            {
                mfilt_fgate_update_stats_from_prev(&state->fgate, ol_out,
                                                   use_fgate ? state->fgate.e_raw : NULL, &fg_cfg);
                if (use_fgate && fg_cfg.psol_enable && use_pf &&
                    state->imgmvalPF.md[0].cnt0 > 0 && state->imgoutPFstat.im != NULL)
                {
                    int pti1 = (int) state->PFcbuff_index - latint;
                    int pti0 = pti1 - 1;
                    while (pti1 < 0) pti1 += MFILT_PFCBUFF_SIZE;
                    while (pti0 < 0) pti0 += MFILT_PFCBUFF_SIZE;
                    const float *restrict p_b0 =
                        &state->imgcbuff_mvalPF.im->array.F[(size_t) pti0 * NBmode];
                    const float *restrict p_b1 =
                        &state->imgcbuff_mvalPF.im->array.F[(size_t) pti1 * NBmode];
                    mfilt_fgate_apply_psol(&state->fgate, &fg_cfg, p_b0, p_b1,
                                           state->imgoutPFstat.im->array.F, latfrac, latint,
                                           ol_out);
                }
            }
            processinfo_update_output_stream(processinfo, state->imgOLmval.im, NULL);

            // Decoupled Inner CMODES: push rotated PSOL into AR(P) ring & compute bounded notch
            int cm_notch_on = 0;
            if (cm_active)
            {
                const uint32_t cm_M = state->cmodes_M;
                mfilt_matvec_f32(cm_M, cm_M, state->cmodes_A_in, ol_out, state->cmodes_z_ol);
                state->cmodes_hist_head = (state->cmodes_hist_head + 1u) % MFILT_CMODES_MAX_P;
                memcpy(&state->cmodes_H_ol[(size_t) state->cmodes_hist_head * cm_M],
                       state->cmodes_z_ol, sizeof(float) * cm_M);
                if (state->cmodes_hist_fill < MFILT_CMODES_MAX_P)
                {
                    state->cmodes_hist_fill++;
                }

                uint32_t p_ord = (cmodes_notch_order >= 1u && cmodes_notch_order <= MFILT_CMODES_MAX_P)
                                     ? cmodes_notch_order
                                     : 48u;
                uint32_t nb_n = cmodes_nbnotch;
                if (nb_n > MFILT_CMODES_MAX_NOTCH) nb_n = MFILT_CMODES_MAX_NOTCH;
                if (nb_n > cm_M) nb_n = cm_M;

                if (cmodes_notch_enable == 1 && state->cmodes_has_params && nb_n > 0u &&
                    state->cmodes_hist_fill >= p_ord && cmodes_max_notch > 0.0f)
                {
                    float max_dn = cmodes_max_notch;
                    float sum_dn2 = 0.0f;
                    int   any_nz  = 0;
                    for (uint32_t j = 0; j < nb_n; j++)
                    {
                        const float *prow  = &state->cmodes_params[(size_t) j * MFILT_CMODES_PSTRIDE];
                        float        alpha = prow[2];
                        if (!(alpha > 1.0e-6f && isfinite(alpha)))
                        {
                            state->cmodes_dn_rot[j] = 0.0f;
                            continue;
                        }
                        if (alpha > 1.0f) alpha = 1.0f;
                        const float *w_ar = prow + 4;
                        float        pred = 0.0f;
                        uint32_t     slot = state->cmodes_hist_head;
                        for (uint32_t l = 0; l < p_ord; l++)
                        {
                            pred += w_ar[l] * state->cmodes_H_ol[(size_t) slot * cm_M + j];
                            slot  = (slot == 0u) ? (MFILT_CMODES_MAX_P - 1u) : (slot - 1u);
                        }
                        float dn = alpha * pred;
                        if (!isfinite(dn))
                        {
                            dn = 0.0f;
                        }
                        else if (dn > max_dn)
                        {
                            dn = max_dn;
                        }
                        else if (dn < -max_dn)
                        {
                            dn = -max_dn;
                        }
                        state->cmodes_dn_rot[j] = dn;
                        sum_dn2 += dn * dn;
                        if (dn != 0.0f) any_nz = 1;
                    }
                    cmodes_notch_rms = sqrtf(sum_dn2);
                    if (any_nz)
                    {
                        for (uint32_t mi = 0; mi < cm_M; mi++)
                        {
                            const float *aout_row = &state->cmodes_A_out[(size_t) mi * cm_M];
                            float        acc      = 0.0f;
                            for (uint32_t j = 0; j < nb_n; j++)
                            {
                                acc += aout_row[j] * state->cmodes_dn_rot[j];
                            }
                            state->cmodes_dm_notch[mi] = isfinite(acc) ? acc : 0.0f;
                        }
                        cm_notch_on = 1;
                    }
                }
                else
                {
                    cmodes_notch_rms = 0.0f;
                }
            }

            if (defer_int_emit)
            {
                if (cm_notch_on)
                {
                    const uint32_t cm_M = state->cmodes_M;
                    for (uint32_t mi = 0; mi < cm_M; mi++)
                    {
                        float dmc_n = state->mvalout[mi] - state->cmodes_dm_notch[mi];
                        float limit = ml[mi];
                        if (dmc_n > limit) dmc_n = limit;
                        else if (dmc_n < -limit) dmc_n = -limit;
                        state->mvalout[mi] = dmc_n;
                        state->mvaloutapply[mi] =
                            dmc_n + state->selfRMpokecmd[mi] + state->ogprobecmd[mi];
                    }
                    if (testOL == 1)
                    {
                        state->mvaloutapply[state->testOL_active_mode] += state->testOL_pokecmd;
                    }
                }
                memset(state->mvalvelapply, 0, sizeof(float) * NBmode);
                if (PF_mr_enable == 1)
                {
                    state->imgDMtraj.md[0].write = 1;
                    memcpy(state->imgDMtraj.im->array.F, state->mvaloutapply,
                           sizeof(float) * NBmode);
                    memset(&state->imgDMtraj.im->array.F[NBmode], 0, sizeof(float) * NBmode);
                    processinfo_update_output_stream(processinfo, state->imgDMtraj.im, NULL);
                }
                if (!(PF_mr_enable == 1 && PF_mr_pacer_out == 1))
                {
                    imgout->md[0].write = 1;
                    memcpy(imgout->array.F, state->mvaloutapply, sizeof(float) * NBmode);
                    processinfo_update_output_stream(processinfo, imgout, NULL);
                }
            }

            if (use_pf)
            {
                if (cm_rot_int_on)
                {
                    memcpy(state->cmodes_prev_u, state->mvalDMc, sizeof(float) * state->cmodes_M);
                }
                if (PF_NBblock > 0 && PF_maxwaitus > 0)
                {
                    struct timespec ts_dl;
                    clock_gettime(CLOCK_REALTIME, &ts_dl);
                    uint64_t add_ns  = (uint64_t) PF_maxwaitus * 1000ULL;
                    ts_dl.tv_sec    += (time_t) ((ts_dl.tv_nsec + add_ns) / 1000000000ULL);
                    ts_dl.tv_nsec    = (long) ((ts_dl.tv_nsec + add_ns) % 1000000000ULL);
                    uint64_t PFcntOK = PFcnt + (uint64_t) PF_NBblock;

                    while (state->imgmvalPF.md[0].cnt0 < PFcntOK)
                    {
                        if (state->semindex_PF >= 0)
                        {
                            if (ImageStreamIO_semtimedwait(state->imgmvalPF.im,
                                                           state->semindex_PF, &ts_dl) != 0)
                            {
                                break;
                            }
                        }
                        else
                        {
                            struct timespec now;
                            clock_gettime(CLOCK_REALTIME, &now);
                            if (now.tv_sec > ts_dl.tv_sec ||
                                (now.tv_sec == ts_dl.tv_sec && now.tv_nsec >= ts_dl.tv_nsec))
                            {
                                break;
                            }
                            usleep(5);
                        }
                    }
                    if (state->imgmvalPF.md[0].cnt0 < PFcntOK)
                    {
                        PF_timeout_cnt++;
                    }
                }

                const float *restrict mval_pf     = state->imgmvalPF.im->array.F;
                const float *restrict mval_pf_vel = state->imgmvalPFvel.im->array.F;
                const float *restrict pf_stat     = state->imgoutPFstat.im->array.F;
                const float *restrict mix_fact    = state->imgmPFmixfact.im->array.F;
                float       *restrict mix_out     = state->imgmPFmix.im->array.F;
                int mr_vel_on =
                    (PF_mr_enable == 1 && PF_mr_substeps > 1u && state->imgmvalPFvel.md[0].cnt0 > 0);

                for (uint32_t mi = 0; mi < NBmode; mi++)
                {
                    float st = pf_stat[mi];
                    if (st < 0.0f)
                    {
                        st = 0.0f;
                    }
                    else if (st > 1.0f)
                    {
                        st = 1.0f;
                    }
                    float mixf = PFmixcoeff * mix_fact[mi] * st;
                    if (mixf < 0.0f)
                    {
                        mixf = 0.0f;
                    }
                    else if (mixf > 1.0f)
                    {
                        mixf = 1.0f;
                    }
                    mix_out[mi]             = mixf;
                    state->mvalvelapply[mi] = 0.0f;

                    if (pf_parallel)
                    {
                        float rg = 1.0f;
                        if (recg != NULL)
                        {
                            rg = recg[mi];
                            if (!isfinite(rg) || rg < rg_floor) rg = rg_floor;
                            else if (rg > 4.0f) rg = 4.0f;
                        }
                        float wfs_to_dm = (psol_WFSfact * mwfsf[mi]) / rg;
                        float pf_val    = mval_pf[mi] +
                                          ((cm_notch_on && mi < state->cmodes_M)
                                               ? state->cmodes_dm_notch[mi]
                                               : 0.0f);
                        float cmd_pf    = wfs_to_dm * zpo[mi] - pf_val;
                        if (PFleak > 0.0f && mi >= PFleak_start)
                        {
                            float pf_mm = 1.0f - PFleak * (1.0f - mm[mi]);
                            if (pf_mm < 0.0f)
                            {
                                pf_mm = 0.0f;
                            }
                            else if (pf_mm > 1.0f)
                            {
                                pf_mm = 1.0f;
                            }
                            cmd_pf *= pf_mm;
                        }

                        // Bumpless transfer when mixf changes so u_total has zero step jump
                        float u_int = state->mvalDMc[mi];
                        float d_mix = mixf - state->pf_prev_mixf[mi];
                        if (d_mix != 0.0f)
                        {
                            float ref_pf = (mixf > 0.0f) ? cmd_pf : state->pf_prev_cmd[mi];
                            u_int       -= d_mix * ref_pf;
                        }

                        float limit   = ml[mi];
                        float dmc_new = u_int + mixf * cmd_pf;
                        if (dmc_new > limit)
                        {
                            dmc_new = limit;
                            state->mlimitcntarray[mi]++;
                            u_int = dmc_new - mixf * cmd_pf;
                        }
                        else if (dmc_new < -limit)
                        {
                            dmc_new = -limit;
                            state->mlimitcntarray[mi]++;
                            u_int = dmc_new - mixf * cmd_pf;
                        }
                        if (u_int > limit)
                        {
                            u_int = limit;
                        }
                        else if (u_int < -limit)
                        {
                            u_int = -limit;
                        }

                        state->mvalDMc[mi]      = u_int;
                        state->pf_prev_mixf[mi] = mixf;
                        state->pf_prev_cmd[mi]  = (mixf > 0.0f) ? cmd_pf : 0.0f;

                        if (auxDMmvalenable == 1)
                        {
                            state->mvalout[mi] = dmc_new + auxDMfact * aux[mi];
                        }
                        else
                        {
                            state->mvalout[mi] = dmc_new;
                        }
                        state->mvaloutapply[mi] =
                            state->mvalout[mi] + state->selfRMpokecmd[mi] + state->ogprobecmd[mi];

                        if (mr_vel_on && mixf > 0.0f)
                        {
                            float vr   = -mixf * PF_mr_velgain * mval_pf_vel[mi];
                            float vlim = 0.5f * limit;
                            if (vr > vlim)
                            {
                                vr = vlim;
                            }
                            else if (vr < -vlim)
                            {
                                vr = -vlim;
                            }
                            state->mvalvelapply[mi] = vr;
                        }
                    }
                    else if (mixf > 0.0f)
                    {
                        // Legacy convex blend: u = mixf * cmd_pf + (1 - mixf) * dmc_int
                        // PSOL modevalOL/PF has +phi_turb sign in DM units; scale WFS zpo by 1/(g*H_reg)
                        float rg = 1.0f;
                        if (recg != NULL)
                        {
                            rg = recg[mi];
                            if (!isfinite(rg) || rg < rg_floor) rg = rg_floor;
                            else if (rg > 4.0f) rg = 4.0f;
                        }
                        float wfs_to_dm = (psol_WFSfact * mwfsf[mi]) / rg;
                        float pf_val    = mval_pf[mi] +
                                          ((cm_notch_on && mi < state->cmodes_M)
                                               ? state->cmodes_dm_notch[mi]
                                               : 0.0f);
                        float cmd_pf    = wfs_to_dm * zpo[mi] - pf_val;
                        if (PFleak > 0.0f && mi >= PFleak_start)
                        {
                            float pf_mm = 1.0f - PFleak * (1.0f - mm[mi]);
                            if (pf_mm < 0.0f)
                            {
                                pf_mm = 0.0f;
                            }
                            else if (pf_mm > 1.0f)
                            {
                                pf_mm = 1.0f;
                            }
                            cmd_pf *= pf_mm;
                        }
                        if (dmclip_active)
                        {
                            cmd_pf += state->dmclip_aw[mi];
                        }
                        float dmc_new = mixf * cmd_pf + (1.0f - mixf) * state->mvalDMc[mi];
                        float limit   = ml[mi];
                        if (dmc_new > limit)
                        {
                            dmc_new = limit;
                            state->mlimitcntarray[mi]++;
                        }
                        else if (dmc_new < -limit)
                        {
                            dmc_new = -limit;
                            state->mlimitcntarray[mi]++;
                        }
                        state->mvalDMc[mi] = dmc_new;
                        if (auxDMmvalenable == 1)
                        {
                            state->mvalout[mi] = dmc_new + auxDMfact * aux[mi];
                        }
                        else
                        {
                            state->mvalout[mi] = dmc_new;
                        }
                        state->mvaloutapply[mi] =
                            state->mvalout[mi] + state->selfRMpokecmd[mi] + state->ogprobecmd[mi];

                        if (mr_vel_on)
                        {
                            float vr   = -mixf * PF_mr_velgain * mval_pf_vel[mi];
                            float vlim = 0.5f * limit;
                            if (vr > vlim)
                            {
                                vr = vlim;
                            }
                            else if (vr < -vlim)
                            {
                                vr = -vlim;
                            }
                            state->mvalvelapply[mi] = vr;
                        }
                    }
                }
                if (cm_rot_int_on)
                {
                    /* Keep rotated integrator state locked to outer mvalDMc after PF mix/clip */
                    const uint32_t cm_M   = state->cmodes_M;
                    int            any_du = 0;
                    for (uint32_t mi = 0; mi < cm_M; mi++)
                    {
                        float du                  = state->mvalDMc[mi] - state->cmodes_prev_u[mi];
                        state->cmodes_e_outer[mi] = du;
                        if (du != 0.0f) any_du = 1;
                    }
                    if (any_du)
                    {
                        mfilt_matvec_add_f32(cm_M, cm_M, state->cmodes_A_in,
                                             state->cmodes_e_outer, state->cmodes_u_rot);
                    }
                }
                if (testOL == 1)
                {
                    state->mvaloutapply[state->testOL_active_mode] += state->testOL_pokecmd;
                }

                if (PF_mr_enable == 1)
                {
                    state->imgDMtraj.md[0].write = 1;
                    memcpy(state->imgDMtraj.im->array.F, state->mvaloutapply,
                           sizeof(float) * NBmode);
                    memcpy(&state->imgDMtraj.im->array.F[NBmode], state->mvalvelapply,
                           sizeof(float) * NBmode);
                    processinfo_update_output_stream(processinfo, state->imgDMtraj.im, NULL);
                }
                if (!(PF_mr_enable == 1 && PF_mr_pacer_out == 1))
                {
                    imgout->md[0].write = 1;
                    memcpy(imgout->array.F, state->mvaloutapply, sizeof(float) * NBmode);
                    processinfo_update_output_stream(processinfo, imgout, NULL);
                }

                if (PFmixcoeff != state->prev_pfmix ||
                    state->imgmPFmixfact.md[0].cnt0 != state->prev_mpf_cnt0)
                {
                    state->prev_pfmix    = PFmixcoeff;
                    state->prev_mpf_cnt0 = state->imgmPFmixfact.md[0].cnt0;
                    ImageStreamIO_UpdateIm(state->imgmPFmix.im);
                }

                // Store prediction history and evaluate delayed prediction residual
                memcpy(&state->imgcbuff_mvalPF.im->array.F[(size_t) state->PFcbuff_index * NBmode],
                       mval_pf, sizeof(float) * NBmode);
                state->PFcbuff_index = (state->PFcbuff_index + 1) % MFILT_PFCBUFF_SIZE;

                int ti1 = (int) state->PFcbuff_index - 1 - latint;
                int ti0 = ti1 - 1;
                while (ti1 < 0)
                {
                    ti1 += MFILT_PFCBUFF_SIZE;
                }
                while (ti0 < 0)
                {
                    ti0 += MFILT_PFCBUFF_SIZE;
                }
                const float *restrict pf_b0 =
                    &state->imgcbuff_mvalPF.im->array.F[(size_t) ti0 * NBmode];
                const float *restrict pf_b1 =
                    &state->imgcbuff_mvalPF.im->array.F[(size_t) ti1 * NBmode];
                for (uint32_t mi = 0; mi < NBmode; mi++)
                {
                    double pfold         = (double) (latfrac * pf_b0[mi] + w_b1 * pf_b1[mi]);
                    state->mvalPFold[mi] = pfold;
                    state->mvalPFres[mi] = (double) ol_out[mi] - pfold;
                }
            }
            else if (state->imgmvalPF.md[0].cnt0 > 0)
            {
                // Shadow PF monitoring when PF.enable == 0 but applyEOFPF is already active
                const float *restrict mval_pf = state->imgmvalPF.im->array.F;
                memcpy(&state->imgcbuff_mvalPF.im->array.F[(size_t) state->PFcbuff_index * NBmode],
                       mval_pf, sizeof(float) * NBmode);
                state->PFcbuff_index = (state->PFcbuff_index + 1) % MFILT_PFCBUFF_SIZE;

                int ti1 = (int) state->PFcbuff_index - 1 - latint;
                int ti0 = ti1 - 1;
                while (ti1 < 0)
                {
                    ti1 += MFILT_PFCBUFF_SIZE;
                }
                while (ti0 < 0)
                {
                    ti0 += MFILT_PFCBUFF_SIZE;
                }
                const float *restrict pf_b0 =
                    &state->imgcbuff_mvalPF.im->array.F[(size_t) ti0 * NBmode];
                const float *restrict pf_b1 =
                    &state->imgcbuff_mvalPF.im->array.F[(size_t) ti1 * NBmode];
                for (uint32_t mi = 0; mi < NBmode; mi++)
                {
                    double pfold         = (double) (latfrac * pf_b0[mi] + w_b1 * pf_b1[mi]);
                    state->mvalPFold[mi] = pfold;
                    state->mvalPFres[mi] = (double) ol_out[mi] - pfold;
                }
            }
            else
            {
                for (uint32_t mi = 0; mi < NBmode; mi++)
                {
                    state->mvalPFold[mi] = 0.0;
                    state->mvalPFres[mi] = (double) ol_out[mi];
                }
            }

            // Record actual applied DM command & ramp velocity into PSOL ring buffers
            memcpy(&state->mvalDMbuff[(size_t) state->DMtstep * NBmode], state->mvaloutapply,
                   sizeof(float) * NBmode);
            memcpy(&state->mvalDMvelbuff[(size_t) state->DMtstep * NBmode], state->mvalvelapply,
                   sizeof(float) * NBmode);
            state->DMtstep          = next_tstep;
            state->dmclip_have_prev = 1;

            // Optional testOL identification step
            if (testOL == 1 && state->psOL_probe != NULL)
            {
                uint32_t nbspl = state->psOL_cap;
                uint32_t tm    = state->testOL_active_mode;
                if (testOLcnt < nbspl)
                {
                    state->psOL_probe[testOLcnt] = state->testOL_pokecmd;
                    state->psOL_wfs[testOLcnt]   = wfs_in[tm];
                    state->psOL_dm[testOLcnt]    = state->mvalout[tm];
                    testOLcnt++;
                }
                if (testOLcnt >= nbspl)
                {
                    solve_and_apply_testOL(processinfo, fps, state, nbspl);
                    testOLcnt = 0;
                    if (testOLloop == 0)
                    {
                        testOL = 0;
                    }
                }
            }
        }

        // Offload Loop
        if (offload == 1)
        {
            mfilt_update_scaled(processinfo, &state->imgoffloadmgain, &state->imgoffloadmgainfact,
                                offloadloopgain, &state->gmlvalold[3], &state->gmlcntold[3],
                                NBmode);
            mfilt_update_scaled(processinfo, &state->imgoffloadmmult, &state->imgoffloadmmultfact,
                                offloadloopmult, &state->gmlvalold[4], &state->gmlcntold[4],
                                NBmode);
            mfilt_update_scaled(processinfo, &state->imgoffloadmlimit, &state->imgoffloadmlimitfact,
                                offloadlooplimit, &state->gmlvalold[5], &state->gmlcntold[5],
                                NBmode);

            for (uint32_t mi = 0; mi < NBmode; mi++)
            {
                float val = state->imgmvaloffloadDM.im->array.F[mi];
                val += state->imgoffloadmgain.im->array.F[mi] * imgout->array.F[mi];
                val *= state->imgoffloadmmult.im->array.F[mi];
                float limit = state->imgoffloadmlimit.im->array.F[mi];
                if (val > limit)
                {
                    val = limit;
                }
                else if (val < -limit)
                {
                    val = -limit;
                }
                state->imgmvaloffloadDM.im->array.F[mi] = val;
            }
            processinfo_update_output_stream(processinfo, state->imgmvaloffloadDM.im, NULL);
        }

        // Telemetry Double-Buffering & Modal RMS Statistics
        if (comptbuff == 1 && state->tbuff_alloc_size > 0)
        {
            uint32_t eff_tb = state->tbuff_alloc_size;
            size_t   kkoff  = ((size_t) state->tbuffslice * eff_tb + state->tbuffindex) * NBmode;
            memcpy(&state->imgtbuff_mvalWFS.im->array.F[kkoff], wfs_in, sizeof(float) * NBmode);
            memcpy(&state->imgtbuff_mvalOL.im->array.F[kkoff], state->imgOLmval.im->array.F,
                   sizeof(float) * NBmode);
            for (uint32_t mi = 0; mi < NBmode; mi++)
            {
                state->imgtbuff_mvalPFres.im->array.F[kkoff + mi] = (float) state->mvalPFres[mi];
            }
            memcpy(&state->imgtbuff_mvalprobe.im->array.F[kkoff], state->ogprobecmd,
                   sizeof(float) * NBmode);
            if (auxDMmvalenable == 1)
            {
                for (uint32_t mi = 0; mi < NBmode; mi++)
                {
                    state->imgtbuff_mvalDM.im->array.F[kkoff + mi] =
                        state->mvalout[mi] - auxDMfact * aux[mi];
                }
            }
            else
            {
                memcpy(&state->imgtbuff_mvalDM.im->array.F[kkoff], state->mvalout,
                       sizeof(float) * NBmode);
            }

            const float *restrict ol_cur = state->imgOLmval.im->array.F;
            for (uint32_t mi = 0; mi < NBmode; mi++)
            {
                double dv = (double) state->mvalout[mi];
                double wv = (double) wfs_in[mi];
                double ov = (double) ol_cur[mi];
                double pv = state->mvalPFres[mi];
                state->mvalDMave[mi]    += dv;
                state->mvalDMrms[mi]    += dv * dv;
                state->mvalWFSave[mi]   += wv;
                state->mvalWFSrms[mi]   += wv * wv;
                state->mvalOLave[mi]    += ov;
                state->mvalOLrms[mi]    += ov * ov;
                state->mvalPFresave[mi] += pv;
                state->mvalPFresrms[mi] += pv * pv;
            }
            state->stats_accum_cnt++;
            state->tbuffindex++;

            if (state->tbuffindex >= eff_tb)
            {
                int done_slice    = state->tbuffslice;
                state->tbuffindex = 0;
                state->tbuffslice = 1 - done_slice;

                state->imgtbuff_mvalDM.md[0].cnt1    = (uint64_t) done_slice;
                state->imgtbuff_mvalprobe.md[0].cnt1 = (uint64_t) done_slice;
                state->imgtbuff_mvalWFS.md[0].cnt1   = (uint64_t) done_slice;
                state->imgtbuff_mvalPFres.md[0].cnt1 = (uint64_t) done_slice;
                state->imgtbuff_mvalOL.md[0].cnt1    = (uint64_t) done_slice;
                processinfo_update_output_stream(processinfo, state->imgtbuff_mvalDM.im, NULL);
                processinfo_update_output_stream(processinfo, state->imgtbuff_mvalprobe.im, NULL);
                processinfo_update_output_stream(processinfo, state->imgtbuff_mvalWFS.im, NULL);
                processinfo_update_output_stream(processinfo, state->imgtbuff_mvalPFres.im, NULL);
                processinfo_update_output_stream(processinfo, state->imgtbuff_mvalOL.im, NULL);

                double inv_n =
                    (state->stats_accum_cnt > 0) ? (1.0 / (double) state->stats_accum_cnt) : 1.0;
                double inv_l = (state->modal_limit_counter > 0)
                                   ? (1.0 / (double) state->modal_limit_counter)
                                   : 1.0;
                for (uint32_t mi = 0; mi < NBmode; mi++)
                {
                    state->imgmlimitcntfrac.im->array.F[mi] =
                        (float) ((double) state->mlimitcntarray[mi] * inv_l);
                    state->mlimitcntarray[mi] = 0;

                    state->imgmvalDMave.im->array.F[mi] = (float) (state->mvalDMave[mi] * inv_n);
                    state->imgmvalDMrms.im->array.F[mi] =
                        (float) sqrt(state->mvalDMrms[mi] * inv_n);
                    state->imgmvalWFSave.im->array.F[mi] = (float) (state->mvalWFSave[mi] * inv_n);
                    state->imgmvalWFSrms.im->array.F[mi] =
                        (float) sqrt(state->mvalWFSrms[mi] * inv_n);
                    state->imgmvalOLave.im->array.F[mi] = (float) (state->mvalOLave[mi] * inv_n);
                    state->imgmvalOLrms.im->array.F[mi] =
                        (float) sqrt(state->mvalOLrms[mi] * inv_n);
                    state->imgmvalPFresave.im->array.F[mi] =
                        (float) (state->mvalPFresave[mi] * inv_n);
                    state->imgmvalPFresrms.im->array.F[mi] =
                        (float) sqrt(state->mvalPFresrms[mi] * inv_n);

                    state->mvalDMave[mi]    = 0.0;
                    state->mvalDMrms[mi]    = 0.0;
                    state->mvalWFSave[mi]   = 0.0;
                    state->mvalWFSrms[mi]   = 0.0;
                    state->mvalOLave[mi]    = 0.0;
                    state->mvalOLrms[mi]    = 0.0;
                    state->mvalPFresave[mi] = 0.0;
                    state->mvalPFresrms[mi] = 0.0;
                }
                state->modal_limit_counter = 0;
                state->stats_accum_cnt     = 0;

                processinfo_update_output_stream(processinfo, state->imgmlimitcntfrac.im, NULL);
                processinfo_update_output_stream(processinfo, state->imgmvalDMave.im, NULL);
                processinfo_update_output_stream(processinfo, state->imgmvalDMrms.im, NULL);
                processinfo_update_output_stream(processinfo, state->imgmvalWFSave.im, NULL);
                processinfo_update_output_stream(processinfo, state->imgmvalWFSrms.im, NULL);
                processinfo_update_output_stream(processinfo, state->imgmvalOLave.im, NULL);
                processinfo_update_output_stream(processinfo, state->imgmvalOLrms.im, NULL);
                processinfo_update_output_stream(processinfo, state->imgmvalPFresave.im, NULL);
                processinfo_update_output_stream(processinfo, state->imgmvalPFresrms.im, NULL);

                if (autolim == 1 && looplimit > 1.0e-9f)
                {
                    for (uint32_t mi = 0; mi < NBmode; mi++)
                    {
                        double dm_rms_i = (double) state->imgmvalDMrms.im->array.F[mi];
                        state->autolimDMsigma[mi] =
                            (1.0 - (double) autolimprobegain) * state->autolimDMsigma[mi] +
                            (double) autolimprobegain * dm_rms_i;
                        float cliplim = autolimsigmafact * (float) state->autolimDMsigma[mi];
                        state->imgmlimitfact.im->array.F[mi] = cliplim / looplimit;
                    }
                    ImageStreamIO_UpdateIm(state->imgmlimitfact.im);
                }
            }
        }
    }
    else if (selfRMenable == 1 && enablePF == 0)
    {
        // Open-loop selfRM: propagate modal probe perturbations while integrator is frozen
        for (uint32_t mi = 0; mi < NBmode; mi++)
        {
            state->mvaloutapply[mi] = state->mvalout[mi] + state->selfRMpokecmd[mi];
        }
        imgout->md[0].write = 1;
        memcpy(imgout->array.F, state->mvaloutapply, sizeof(float) * NBmode);
        processinfo_update_output_stream(processinfo, imgout, NULL);
    }

    if (selfRMenable == 1)
    {
        uint32_t max_z      = state->imgselfRM.md[0].size[2];
        uint32_t eff_zsize  = (selfRMzsize > 0 && selfRMzsize <= max_z) ? selfRMzsize : max_z;
        uint32_t eff_nbmode = (selfRMnbmode > 0 && selfRMnbmode < NBmode) ? selfRMnbmode : NBmode;
        uint32_t eff_nbiter = (selfRMnbiter > 0) ? selfRMnbiter : 1;
        float    eff_ampl   = (fabsf(selfRMpokeampl) > 1.0e-9f) ? selfRMpokeampl : 0.01f;

        if (state->selfRM_pokecnt == 0 && state->selfRM_pokemode == 0 && state->blockcnt == 0 &&
            state->selfRMiter == 0)
        {
            processinfo_WriteMessage(processinfo, "init selfRM");
            memset(state->imgselfRM.im->array.F, 0, sizeof(float) * NBmode * NBmode * max_z);
            memset(state->selfRMpokecmd, 0, sizeof(float) * NBmode);
        }

        if (state->selfRM_pokecnt == 0 && state->selfRM_pokemode == 0)
        {
            if (state->blockcnt == 0)
            {
                state->selfRMpokesign = 1.0f - 2.0f * (float) ((state->selfRMiter / 4) % 2);
            }
            processinfo_WriteMessage_fmt(processinfo, "sRM %u/%u ppol %d sign %+3.1f",
                                         state->selfRMiter, eff_nbiter, state->selfRMpokeparity,
                                         state->selfRMpokesign);
        }

        uint32_t pkmode   = state->selfRM_pokemode;
        float    signmult = ((pkmode % 2 == 0) && (state->selfRMpokeparity == 1)) ? -1.0f : 1.0f;

        if (state->selfRM_pokecnt < eff_zsize)
        {
            state->selfRMpokecmd[pkmode] = state->selfRMpokesign * eff_ampl * signmult;
            float scale = 0.5f * signmult * state->selfRMpokesign / eff_ampl / (float) eff_nbiter;
            long  base  = (long) NBmode * NBmode * state->selfRM_pokecnt + (long) NBmode * pkmode;
            for (uint32_t mi = 0; mi < NBmode; mi++)
            {
                state->imgselfRM.im->array.F[base + mi] += scale * imginWFS->array.F[mi];
            }
        }
        else
        {
            state->selfRMpokecmd[pkmode] = 0.0f;
        }

        state->selfRM_pokecnt++;
        if (state->selfRM_pokecnt > eff_zsize + selfRMnbsettlestep)
        {
            state->selfRMpokecmd[pkmode] = 0.0f;
            if (((state->selfRMiter % 8) < 2) || ((state->selfRMiter % 8) > 5))
            {
                state->selfRMpokesign *= -1.0f;
            }
            state->blockcnt++;
            if (state->blockcnt == 2)
            {
                state->selfRM_pokemode++;
                state->blockcnt = 0;
            }
            state->selfRM_pokecnt = 0;
        }

        if (state->selfRM_pokemode >= eff_nbmode)
        {
            state->selfRMpokeparity = 1 - state->selfRMpokeparity;
            state->selfRM_pokemode  = 0;
            state->selfRM_pokecnt   = 0;
            state->selfRMiter++;
        }

        if (state->selfRMiter >= eff_nbiter)
        {
            state->selfRMiter       = 0;
            state->selfRM_pokemode  = 0;
            state->selfRM_pokecnt   = 0;
            state->blockcnt         = 0;
            state->selfRMpokeparity = 0;
            memset(state->selfRMpokecmd, 0, sizeof(float) * NBmode);
            if (loopON == 0 && enablePF == 0)
            {
                imgout->md[0].write = 1;
                memcpy(imgout->array.F, state->mvalout, sizeof(float) * NBmode);
                processinfo_update_output_stream(processinfo, imgout, NULL);
            }
            processinfo_update_output_stream(processinfo, state->imgselfRM.im, NULL);
            if (selfRMsaveFITS)
            {
                save_fits(state->imgselfRM.name, "!selfRM.fits");
            }
            selfRMenable = 0;
            processinfo_WriteMessage(processinfo, "selfRM done");
        }
    }

    if (recburst == 1)
    {
        uint32_t rmode = (recburst_mode < NBmode) ? recburst_mode : 0;
        if (state->recburstsample == 0)
        {
            char recfname[STRINGMAXLEN_FILENAME];
            WRITE_FILENAME(recfname, "mfilt.rec.m%u.log", rmode);
            state->fprec = fopen(recfname, "w");
            if (state->fprec != NULL)
            {
                fprintf(state->fprec, "# 1:step 2:WFS 3:DM 4:OL 5:PF\n");
            }
        }
        if (state->fprec != NULL)
        {
            fprintf(state->fprec, "%05lu  %+8.6f  %+8.6f  %+8.6f  %+8.6f\n",
                    state->recburstsample, imginWFS->array.F[rmode], imgout->array.F[rmode],
                    state->imgOLmval.im->array.F[rmode], state->imgmvalPF.im->array.F[rmode]);
        }
        state->recburstsample++;
        if (state->recburstsample >= (uint64_t) recburst_nbsample)
        {
            state->recburstsample = 0;
            recburst              = 0;
            if (state->fprec != NULL)
            {
                fclose(state->fprec);
                state->fprec = NULL;
            }
        }
    }
    else
    {
        state->recburstsample = 0;
    }
}

/* ================================================================
 * 2.  UNIFIED PARAMETER TABLE (X-Macro)
 * ============================================================= */

#define FPS_PARAMS(X)                                                                              \
    X(".inmval", inmval, FPTYPE_STREAMNAME, 1, FPFLAG_DEFAULT_TRIGGER_STREAM,                      \
      "input mode values from WFS")                                                                \
    X(".outmval", outmval, FPTYPE_STREAMNAME, 1, FPFLAG_DEFAULT_INPUT,                             \
      "output mode values to DM")                                                                  \
    X(".loopgain", &loopgain, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,           \
      "loop gain")                                                                                 \
    X(".loopmult", &loopmult, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,           \
      "loop mult")                                                                                 \
    X(".looplimit", &looplimit, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,         \
      "loop limit")                                                                                \
    X(".loopZERO", &loopZERO, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,             \
      "loop zero")                                                                                 \
    X(".AOloopindex", &AOloopindex, FPTYPE_UINT64, 1, FPFLAG_DEFAULT_INPUT, "AO loop index")       \
    X(".loopON", &loopON, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,                 \
      "loop on/off (off=freeze)")                                                                  \
    X(".loopNBstep", &loopNBstep, FPTYPE_INT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,         \
      "loop nb steps (-1 = inf)")                                                                  \
    X(".comp.OLmodes", &compOL, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,           \
      "compute open loop modes")                                                                   \
    X(".comp.WFSfact", &psol_WFSfact, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,   \
      "ampl correction factor WFS")                                                                \
    X(".comp.use_recgain", &use_recgain, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,  \
      "divide WFS PSOL/ZPO by live reconstructor gain aolN_wfsRecGain")                            \
    X(".comp.inrecgain", inrecgain, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT,                    \
      "optional reconstructor gain stream (empty = auto aolN_wfsRecGain)")                         \
    X(".comp.recgain_min", &recgain_min, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,\
      "minimum safety clamp on wfsRecGain (default 0.25)")                                         \
    X(".comp.integrator_use_recgain", &integrator_use_recgain, FPTYPE_ONOFF, 0,                    \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,                                                      \
      "also apply 1/wfsRecGain inside leaky integrator (capped at 0.95)")                          \
    X(".comp.fgate.enable", &fgate_enable, FPTYPE_ONOFF, 0,                                        \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,                                                      \
      "enable live Fisher-information dynamical gate matrix W_k")                                  \
    X(".comp.fgate.mode", &fgate_mode, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,   \
      "gate mode: 0=incremental vs F_ref, 1=absolute (F+Lam0)^-1 F, 2=auto handoff")               \
    X(".comp.fgate.blk_enable", &fgate_blk_enable, FPTYPE_ONOFF, 0,                                \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,                                                      \
      "use coupled wfsFishBlk matrix (OFF=diagonal-only wfsFishDiag)")                             \
    X(".comp.fgate.psol", &fgate_psol, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,    \
      "shield EOF PSOL innovation with W_k using delayed mvalPF predictions")                      \
    X(".comp.fgate.sig_source", &fgate_sig_source, FPTYPE_UINT32, 0,                               \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,                                                      \
      "signal variance source: 0=OL debiased, 1=WFS debiased, 2=fixed noise_max")                  \
    X(".comp.fgate.gamma", &fgate_gamma, FPTYPE_FLOAT32, 0,                                        \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "prior precision multiplier gamma (>0)")             \
    X(".comp.fgate.noise_max", &fgate_noise_max, FPTYPE_FLOAT32, 0,                                \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "optional hard noise RMS cap [mode units] (0=off)")  \
    X(".comp.fgate.leak_blind", &fgate_leak_blind, FPTYPE_FLOAT32, 0,                              \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,                                                      \
      "extra anti-windup leak rate on persistently blind subspace [0..0.5]")                       \
    X(".comp.fgate.ema_alpha", &fgate_ema_alpha, FPTYPE_FLOAT32, 0,                                \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "EMA rate for signal variance and slow W_bar")       \
    X(".comp.fgate.ref_alpha", &fgate_ref_alpha, FPTYPE_FLOAT32, 0,                                \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,                                                      \
      "slow EMA rate for F_ref in incremental mode (default 0.0002)")                              \
    X(".comp.fgate.w_min", &fgate_w_min, FPTYPE_FLOAT32, 0,                                        \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "minimum eigenvalue floor on W_k [0..0.95]")         \
    X(".comp.fgate.min_period", &fgate_min_period, FPTYPE_UINT32, 0,                               \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "min frames between full block W_k solves")          \
    X(".comp.fgate.infishdiag", fgate_infishdiag, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT,      \
      "optional Fisher diagonal stream (empty = auto aolN_wfsFishDiag)")                           \
    X(".comp.fgate.infishblk", fgate_infishblk, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT,        \
      "optional Fisher block stream (empty = auto aolN_wfsFishBlk)")                               \
    X(".comp.fgate.w_min_out", &fgate_out_w_min, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,         \
      "minimum live Fisher gate weight across modes")                                              \
    X(".comp.fgate.w_lo_med", &fgate_out_w_lo_med, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,       \
      "median live Fisher gate weight on low-order block")                                         \
    X(".comp.fgate.w_hi_med", &fgate_out_w_hi_med, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,       \
      "median live Fisher gate weight on high-order modes")                                        \
    X(".comp.fgate.dt_us", &fgate_out_dt_us, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,             \
      "EMA per-frame Fisher gate compute time [us]")                                               \
    X(".comp.fgate.updates", &fgate_out_updates, FPTYPE_UINT64, 0, FPFLAG_DEFAULT_OUTPUT,          \
      "completed coupled Fisher block matrix solves")                                              \
    X(".comp.latencyhardwfr", &latencyhardwfr, FPTYPE_FLOAT32, 0,                                  \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "hw DM-to-WFS latency [fr]")                         \
    X(".comp.latencysoftwfr", &latencysoftwfr, FPTYPE_FLOAT32, 0,                                  \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "sw latency [frame]")                                \
    X(".comp.dynpsol.enable", &dynpsol_enable, FPTYPE_ONOFF, 0,                                    \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "enable 3D FIR dynamic PSOL")                        \
    X(".comp.dynpsol.kernel", dynpsol_kernel, FPTYPE_FITSFILENAME, 0,                              \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "H_diag/H_mimo FITS kernel")                         \
    X(".comp.dynpsol.reload", &dynpsol_reload, FPTYPE_ONOFF, 0,                                    \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "reload dynamic PSOL kernel")                        \
    X(".comp.dynpsol.mode", &dynpsol_mode, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                \
      "active PSOL mode (0=2tap 1=diag 2=MIMO)")                                                   \
    X(".comp.dynpsol.ntaps", &dynpsol_ntaps, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,              \
      "active dynamic PSOL tap length L")                                                          \
    X(".comp.dynpsol.nmode", &dynpsol_nmode, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,              \
      "active dynamic PSOL modal span")                                                            \
    X(".comp.ogprobe.enable", &ogprobe_enable, FPTYPE_ONOFF, 0,                                    \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "enable online OG DM probe")                         \
    X(".comp.ogprobe.ampl", &ogprobe_ampl, FPTYPE_FLOAT32, 0,                                      \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "online OG probe amplitude")                         \
    X(".comp.ogprobe.start", &ogprobe_start, FPTYPE_UINT32, 0,                                     \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "first mode index probed")                           \
    X(".comp.ogprobe.nbmode", &ogprobe_nbmode, FPTYPE_UINT32, 0,                                   \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "leading modes probed (0=all)")                      \
    X(".comp.ogprobe.stride", &ogprobe_stride, FPTYPE_UINT32, 0,                                   \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "mode stride for sparse probes")                     \
    X(".comp.ogprobe.hold", &ogprobe_hold, FPTYPE_UINT32, 0,                                       \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "frames per probe chip (>=1)")                       \
    X(".comp.ogprobe.seed", &ogprobe_seed, FPTYPE_UINT64, 0, FPFLAG_DEFAULT_INPUT,                 \
      "PRNG seed for Rademacher OG probe")                                                         \
    X(".comp.dmclip.enable", &dmclip_enable, FPTYPE_ONOFF, 0,                                      \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,                                                      \
      "enable DM actuator-stroke anti-windup & clipped-DM PSOL")                                   \
    X(".comp.dmclip.maxstroke", &dmclip_maxstroke, FPTYPE_FLOAT32, 0,                              \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "symmetric DM actuator stroke rail [+/- um]")        \
    X(".comp.dmclip.gain", &dmclip_gain, FPTYPE_FLOAT32, 0,                                        \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "modal anti-windup pullback gain [0..0.85]")         \
    X(".comp.dmclip.psol_gain", &dmclip_psol_gain, FPTYPE_FLOAT32, 0,                              \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,                                                      \
      "PSOL realized-OPD feedback weight when actstream is connected [0..1]")                      \
    X(".comp.dmclip.start", &dmclip_start, FPTYPE_UINT32, 0,                                       \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,                                                      \
      "first mode index pulled back by dmclip (protects low-order/petal modes)")                   \
    X(".comp.dmclip.dmstream", dmclip_dmstream, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT,        \
      "total DM disp stream to monitor (requested OPD)")                                           \
    X(".comp.dmclip.actstream", dmclip_actstream, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT,      \
      "optional realized-OPD stream from dmpreshaper (e.g. dm01actual)")                           \
    X(".comp.dmclip.defstream", dmclip_defstream, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT,      \
      "optional atomic OPD deficit stream from dmpreshaper (e.g. dm01deficit)")                    \
    X(".comp.dmclip.cmstream", dmclip_cmstream, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT,        \
      "DM modal basis cube (def: aolN_CMmodesDM)")                                                 \
    X(".comp.dmclip.clip_frames", &dmclip_clip_frames, FPTYPE_UINT64, 0, FPFLAG_DEFAULT_OUTPUT,    \
      "cumulative frames with >= 1 clipped/deficit DM actuator")                                   \
    X(".comp.dmclip.peak_um", &dmclip_peak_um, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,           \
      "peak |dmstream| actuator command seen [um]")                                                \
    X(".comp.dmclip.peak_deficit_um", &dmclip_peak_deficit_um, FPTYPE_FLOAT32, 0,                  \
      FPFLAG_DEFAULT_OUTPUT, "peak |actstream - dmstream| OPD deficit seen [um]")                  \
    X(".comp.tbuff", &comptbuff, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,          \
      "compute telemetry buffers")                                                                 \
    X(".comp.autolim", &autolim, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,          \
      "automatic modal limits")                                                                    \
    X(".comp.autolimprobegain", &autolimprobegain, FPTYPE_FLOAT32, 0,                              \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "sigma measurement gain")                            \
    X(".comp.autolimsigmafact", &autolimsigmafact, FPTYPE_FLOAT32, 0,                              \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "autolimit sigma clip factor")                       \
    X(".comp.tbuffsize", &tbuffsize, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT, "buffer time size")   \
    X(".auxDMmval.enable", &auxDMmvalenable, FPTYPE_ONOFF, 0,                                      \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "mixing aux DM mode vals")                           \
    X(".auxDMmval.mixfact", &auxDMmvalmixfact, FPTYPE_FLOAT32, 0,                                  \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "mixing mult factor")                                \
    X(".auxDMmval.modulate", &auxDMmvalmodulate, FPTYPE_ONOFF, 0,                                  \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "modulate auxDM temporally")                         \
    X(".auxDMmval.modperiod", &auxDMmvalmodperiod, FPTYPE_FLOAT32, 0,                              \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "auxDM mod period [frame]")                          \
    X(".PF.enable", &enablePF, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,            \
      "enable predictive filter")                                                                  \
    X(".PF.mode", &PF_mode, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,              \
      "PF blend law (0=convex legacy, 1=parallel residual-integrator)")                            \
    X(".PF.NBblock", &PF_NBblock, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,        \
      "nb blocks to wait from")                                                                    \
    X(".PF.maxwaitus", &PF_maxwaitus, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,    \
      "max wait time blks [us]")                                                                   \
    X(".PF.mixcoeff", &PFmixcoeff, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,      \
      "mixing coeff")                                                                              \
    X(".PF.leak", &PFleak, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,              \
      "PF modal leak scale on (1 - mmult) (0=off, 1=match integrator)")                            \
    X(".PF.leak_start", &PFleak_start, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,   \
      "first mode index where PF.leak applies")                                                    \
    X(".PF.mr_enable", &PF_mr_enable, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,     \
      "enable multi-rate trajectory output and exposure-averaged PSOL")                            \
    X(".PF.mr_velgain", &PF_mr_velgain, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, \
      "multi-rate velocity ramp gain multiplier")                                                  \
    X(".PF.mr_substeps", &PF_mr_substeps, FPTYPE_UINT32, 0,                                        \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,                                                      \
      "DM sub-steps per WFS frame (1=ZOH, >1=multi-rate)")                                         \
    X(".PF.mr_pacer_out", &PF_mr_pacer_out, FPTYPE_ONOFF, 0,                                       \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,                                                      \
      "suppress direct outmval write when mvalpacer owns modevalDM")                               \
    X(".PF.timeout_cnt", &PF_timeout_cnt, FPTYPE_UINT64, 0, FPFLAG_DEFAULT_OUTPUT,                 \
      "PF wait timeouts")                                                                          \
    X(".autoloop.enable", &autoloopenable, FPTYPE_ONOFF, 0,                                        \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "autoloop self-test")                                \
    X(".autoloop.sleep", &autoloopsleep, FPTYPE_FLOAT32, 0,                                        \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "loop sleep time")                                   \
    X(".selfRM.enable", &selfRMenable, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,    \
      "start self RM measurement")                                                                 \
    X(".selfRM.NBmode", &selfRMnbmode, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,   \
      "number of mode poked")                                                                      \
    X(".selfRM.pokeampl", &selfRMpokeampl, FPTYPE_FLOAT32, 0,                                      \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "poke amplitude")                                    \
    X(".selfRM.zsize", &selfRMzsize, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,    \
      "nb time steps recorded")                                                                    \
    X(".selfRM.nbiter", &selfRMnbiter, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,   \
      "nb iterations averaged")                                                                    \
    X(".selfRM.nbsettle", &selfRMnbsettlestep, FPTYPE_UINT32, 0,                                   \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "nb loop iter to settle")                            \
    X(".selfRM.saveFITS", &selfRMsaveFITS, FPTYPE_ONOFF, 0,                                        \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "save !selfRM.fits on done")                         \
    X(".testOL.enable", &testOL, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,          \
      "OL reconstruction test")                                                                    \
    X(".testOL.loop", &testOLloop, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,        \
      "run inloop")                                                                                \
    X(".testOL.updategain", &testOLupdategain, FPTYPE_FLOAT32, 0,                                  \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "update gain")                                       \
    X(".testOL.mode", &testOLmode, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,       \
      "mode index")                                                                                \
    X(".testOL.ampl", &testOLampl, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,      \
      "amplitude")                                                                                 \
    X(".testOL.nbsample", &testOLnbsample, FPTYPE_UINT32, 0,                                       \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "number of samples")                                 \
    X(".testOL.cnt", &testOLcnt, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT, "samples count")         \
    X(".offload.enable", &offload, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,        \
      "offload output ON/OFF")                                                                     \
    X(".offload.loopgain", &offloadloopgain, FPTYPE_FLOAT32, 0,                                    \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "offload loop gain")                                 \
    X(".offload.loopmult", &offloadloopmult, FPTYPE_FLOAT32, 0,                                    \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "offload loop mult")                                 \
    X(".offload.looplimit", &offloadlooplimit, FPTYPE_FLOAT32, 0,                                  \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "offload loop limit")                                \
    X(".rec.enable", &recburst, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,           \
      "telemetry burst write")                                                                     \
    X(".rec.mode", &recburst_mode, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,       \
      "mode index")                                                                                \
    X(".rec.nbstep", &recburst_nbsample, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, \
      "number of steps recorded")                                                                  \
    X(".cmodes.enable", &cmodes_enable, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,   \
      "enable decoupled inner CMODES rotation on leading modes (outer streams fixed)")             \
    X(".cmodes.rot_int", &cmodes_rot_int, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, \
      "rotate leaky integrator through Q (OFF = keep outer modalopt integrator, run AR notch)")    \
    X(".cmodes.notch_enable", &cmodes_notch_enable, FPTYPE_ONOFF, 0,                               \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN,                                                      \
      "enable selective inner AR(P) narrowband vibration notch with history re-projection")        \
    X(".cmodes.nbmode", &cmodes_nbmode, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT,                    \
      "leading rotated subspace size M_rot (max 256)")                                             \
    X(".cmodes.nbnotch", &cmodes_nbnotch, FPTYPE_UINT32, 0,                                        \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "leading rotated channels eligible for AR notch")    \
    X(".cmodes.notch_order", &cmodes_notch_order, FPTYPE_UINT32, 0,                                \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "AR(P) notch tap depth P (1..128)")                  \
    X(".cmodes.max_notch", &cmodes_max_notch, FPTYPE_FLOAT32, 0,                                   \
      FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN, "per-mode notch delta safety clamp [um DM]")         \
    X(".cmodes.swaps", &cmodes_swaps, FPTYPE_UINT64, 0, FPFLAG_DEFAULT_OUTPUT,                     \
      "accepted atomic Q-rotation swaps")                                                          \
    X(".cmodes.rejects", &cmodes_rejects, FPTYPE_UINT64, 0, FPFLAG_DEFAULT_OUTPUT,                 \
      "rejected invalid/non-invertible Q or params updates")                                       \
    X(".cmodes.orth_err", &cmodes_orth_err, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,              \
      "last accepted ||A_in A_out - I||_F / sqrt(M)")                                              \
    X(".cmodes.notch_rms", &cmodes_notch_rms, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,            \
      "instantaneous RMS of active rotated AR(P) notch correction [um DM]")


/* ================================================================
 * 3.  COMPUTE WRAPPER
 * ============================================================= */

MILK_PARAMS_DEFINE(modalfilter, FPS_PARAMS);

static MILK_HOT errno_t modalfilter_compute(const MILK_RUNNABLE *self)
{
    IMGID imginWFS = imgid_make_from_fpskey(inmval, dcfpsname, ".inmval");
    resolveIMGID(&imginWFS, ERRMODE_WARN, dcimg, dcnimg);
    if (imginWFS.ID == -1)
    {
        return RETURN_FAILURE;
    }

    uint32_t NBmode = imginWFS.md[0].size[0];

    IMGID imgout = stream_connect_create_2Df32(outmval, NBmode, 1);

    MFILT_STATE *state = modal_filter_init(NBmode);

    // Optional DM actuator-stroke / realized-OPD anti-windup streams (dm01disp/actual/deficit)
    state->imgDMclip.ID = -1;
    state->imgDMact.ID  = -1;
    state->imgDMdef.ID  = -1;
    state->imgCMdm.ID   = -1;
    if (dmclip_dmstream[0] != '\0' && strcmp(dmclip_dmstream, "none") != 0)
    {
        state->imgDMclip = imgid_make_from_fpskey(dmclip_dmstream, dcfpsname, ".comp.dmclip.dmstream");
        resolveIMGID(&state->imgDMclip, ERRMODE_NULL, dcimg, dcnimg);

        if (dmclip_defstream[0] != '\0' && strcmp(dmclip_defstream, "none") != 0)
        {
            state->imgDMdef =
                imgid_make_from_fpskey(dmclip_defstream, dcfpsname, ".comp.dmclip.defstream");
            resolveIMGID(&state->imgDMdef, ERRMODE_NULL, dcimg, dcnimg);
        }
        if (dmclip_actstream[0] != '\0' && strcmp(dmclip_actstream, "none") != 0)
        {
            state->imgDMact =
                imgid_make_from_fpskey(dmclip_actstream, dcfpsname, ".comp.dmclip.actstream");
            resolveIMGID(&state->imgDMact, ERRMODE_NULL, dcimg, dcnimg);
        }

        char cm_name[STRINGMAXLEN_STREAMNAME];
        if (dmclip_cmstream[0] != '\0' && strcmp(dmclip_cmstream, "none") != 0)
        {
            snprintf(cm_name, sizeof(cm_name), "%s", dmclip_cmstream);
        }
        else
        {
            WRITE_IMAGENAME(cm_name, "aol%lu_CMmodesDM", AOloopindex);
        }
        state->imgCMdm = imgid_make_from_fpskey(cm_name, dcfpsname, ".comp.dmclip.cmstream");
        resolveIMGID(&state->imgCMdm, ERRMODE_NULL, dcimg, dcnimg);

        if (state->imgDMclip.ID != -1 && state->imgCMdm.ID != -1 &&
            state->imgCMdm.md[0].naxis == 3 && state->imgCMdm.md[0].size[2] == NBmode)
        {
            uint32_t dm_npix = (uint32_t) state->imgDMclip.md[0].nelement;
            uint32_t cm_npix = state->imgCMdm.md[0].size[0] * state->imgCMdm.md[0].size[1];
            if (dm_npix > 0 && dm_npix == cm_npix)
            {
                state->dmclip_npix      = dm_npix;
                state->dmclip_inv_norm2 = (float *) calloc(NBmode, sizeof(float));
                state->dmclip_pinv =
                    (float *) calloc((size_t) NBmode * dm_npix, sizeof(float));
                state->dmclip_cm_active = (uint8_t *) calloc(dm_npix, sizeof(uint8_t));
                state->dmclip_raw       = (float *) calloc(NBmode, sizeof(float));
                state->dmclip_aw        = (float *) calloc(NBmode, sizeof(float));
                state->dmclip_idx       = (uint32_t *) calloc(dm_npix, sizeof(uint32_t));
                state->dmclip_du        = (float *) calloc(dm_npix, sizeof(float));
                state->dmclip_ready     = 1;
                mfilt_refresh_dmclip_norms(state, NBmode);
            }
        }
    }

    MILK_PROCINFO_INIT(self)
    MILK_PROCINFO_LOOPSTART(self)
    modal_filter_step(processinfo, milk_data.fpsptr, imginWFS.im, imgout.im, state);
    MILK_PROCINFO_END(self)

    modal_filter_cleanup(state);
    return RETURN_SUCCESS;
}


const MILK_RUNNABLE runnable_AOloopControl_modalfilter = {
    .kind    = MILK_RUNNABLE_FPS,
    .app     = { .fps_name    = "mfilt",
                 .cmdkey      = "modalfilter",
                 .description = "Modal Filtering AO processing",
                 .description_long =
                     "Apply modal filtering, pseudo-open-loop (PSOL) reconstruction, and "
                     "predictive control mixing in a real-time AO control loop." },
    .srcfile = __FILE__,
    MILK_PARAMS_REF(modalfilter),
    .compute = modalfilter_compute,
};
EXPORT_FPSEXEC(cacao, "mfilt", runnable_AOloopControl_modalfilter);
