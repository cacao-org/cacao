// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    measure_dyn_resp_internal.h
 * @brief   Private context, metadata, and cross-unit declarations shared across
 *          measure_dyn_resp.c, measure_dyn_resp_util.c, measure_dyn_resp_io.c,
 *          and measure_dyn_resp_acq.c (not installed as a public header).
 */

#ifndef CACAO_AOLOOPCONTROL_AC_MEASURE_DYN_RESP_INTERNAL_H
#define CACAO_AOLOOPCONTROL_AC_MEASURE_DYN_RESP_INTERNAL_H

#include <stddef.h>
#include <stdint.h>
#include <time.h>

#include "milk_runnable.h"
#include "COREMOD_memory/COREMOD_memory.h"
#include "processinfo.h"

#if defined(__x86_64__) || defined(__i386__)
#    include <immintrin.h>
#    define MDR_CPU_PAUSE() _mm_pause()
#else
#    define MDR_CPU_PAUSE() ((void) 0)
#endif

typedef struct
{
    double   wfsfreq;
    double   wfsdt;
    uint32_t nbsubfr;
    double   dt_sec;
    uint32_t q0_bin;
    uint32_t nbrespfr;
    uint32_t nbprefr;
    double   ampl;
    uint32_t pokemode;
    uint64_t n_out;
    uint32_t n_in;
    uint32_t n_t;
    uint32_t wfsx;
    uint32_t wfsy;
    uint32_t dmx;
    uint32_t dmy;
    double   jitter_us;
    uint64_t dropped_frames;
    uint64_t late_pokes;
    int      lockstep;
    uint32_t completed_cycles;
} MDR_META;

typedef struct
{
    const char *streamin;
    const char *streamout;
    const char *inmodes;
    const char *outmask;
    const char *trigstream;
    const char *outcube;
    const char *outdir;
} MDR_OUT_PATHS;

typedef struct
{
    IMGID        imgin;
    IMGID        imgout;
    IMGID        imgtrig;
    int          sem_out;
    int          sem_trig;
    int          use_lockstep;
    PROCESSINFO *processinfo;

    uint32_t dmx;
    uint32_t dmy;
    uint64_t n_dm;
    uint32_t wfsx;
    uint32_t wfsy;
    uint64_t n_out;
    uint32_t n_in;
    uint32_t n_subfr;
    uint32_t n_respfr;
    uint32_t n_prefr;
    uint32_t n_settlefr;
    uint32_t n_hold;
    uint32_t q0_bin;
    uint32_t n_t;

    double   t_grid_s;
    double   dt_bin_s;
    double   t_live_ns;
    float    ampl;
    int      normalize;
    uint32_t spinus;
    uint32_t pokemode;
    uint32_t phaseorder;
    int      saveall;

    float    *inmodes;  /* [n_in x n_dm] */
    uint64_t *out_idx;  /* [n_out] */
    float    *pre_ring; /* [n_prefr x n_out] */
    uint32_t  pre_head;
    float    *base_vec; /* [n_out] */
    float    *k0_vec;   /* [n_out] */
    float    *cur_vec;  /* [n_out] */

    /* Accumulators: FITS order [N_out, N_in, N_t] => C [t][m_in][out] */
    float    *acc;       /* [n_t * n_in * n_out] */
    float    *asym_acc;  /* [n_t * n_in * n_out] if saveall */
    double   *wsum;      /* [n_t * n_in] */
    double   *asym_wsum; /* [n_t * n_in] if saveall (w_+ - w_-) */
    double   *tsum;      /* [n_t * n_in] */
    uint32_t *cnt;       /* [n_t * n_in] */

    uint64_t last_wfs_t_ns;
    uint64_t last_cnt0;
    uint64_t dropped_frames;
    uint64_t late_pokes;
    double   jitter_sq_sum_ns2;
    uint64_t jitter_cnt;
    uint64_t rng_state;
} MDR_CTX;

static inline uint64_t mdr_now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t) ts.tv_sec * 1000000000ULL + (uint64_t) ts.tv_nsec;
}

static inline int mdr_exit_requested(PROCESSINFO *processinfo)
{
    return (processinfo != NULL && processinfo_exit_requested(processinfo)) ? 1 : 0;
}

/* measure_dyn_resp_util.c */
void   mdr_sleep_until_ns(uint64_t target_ns, uint32_t spin_us, PROCESSINFO *processinfo);
int    mdr_semwait_timeout(IMAGE *im, int semidx, double timeout_s, PROCESSINFO *processinfo);
int    mdr_cmp_double_asc(const void *a, const void *b);
void   mdr_build_phase_order(uint32_t *order, uint32_t n_subfr, uint32_t phaseorder);
double mdr_rand_u01(uint64_t *state);
void   mdr_shuffle_modes(uint32_t *seq, uint32_t n_modes, uint64_t seed);
int    mdr_mkdir_p(const char *path);
void   mdr_ensure_parent_dir(const char *filepath);

/* measure_dyn_resp_io.c */
int mdr_load_fits_f32(const char *fname, float **out_data, int *out_naxis, long out_naxes[3]);
int mdr_write_fits_atomic(const char     *raw_path,
                          int             bitpix,
                          int             datatype,
                          int             naxis,
                          const long     *naxes,
                          const void     *data,
                          const MDR_META *meta);
int mdr_save_outputs(const MDR_CTX       *ctx,
                     const MDR_OUT_PATHS *paths,
                     uint32_t             completed_cycles,
                     int                  write_aux);

/* measure_dyn_resp_acq.c */
int  mdr_read_wfs_frame(const IMAGE    *im,
                        const uint64_t *out_idx,
                        uint64_t        n_out,
                        int             norm_flag,
                        float          *dst);
void mdr_publish_dm(PROCESSINFO *processinfo,
                    IMGID       *imgin,
                    const float *pattern,
                    float        scale,
                    uint64_t     n_dm,
                    uint64_t     cnt1_tag);
int  mdr_settle_state(MDR_CTX     *ctx,
                      const float *pattern,
                      float        scale,
                      uint32_t     n_frames,
                      uint64_t     tag);
int  mdr_run_transition(MDR_CTX     *ctx,
                        uint32_t     mode_idx,
                        uint32_t     phase_idx,
                        const float *target_pat,
                        float        target_scale,
                        float        step_ampl,
                        float        asym_sign,
                        uint64_t     tag);
int  mdr_measure_wfs_rate(MDR_CTX *ctx, double wait_s, double *out_dt_s);

#endif /* CACAO_AOLOOPCONTROL_AC_MEASURE_DYN_RESP_INTERNAL_H */
