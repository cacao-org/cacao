// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    factor_dyn_resp_internal.h
 * @brief   Private declarations shared across factor_dyn_resp.c,
 *          factor_dyn_resp_io.c, factor_dyn_resp_kernel.c, and
 *          factor_dyn_resp_latency.c (not installed as a public header).
 */

#ifndef CACAO_AOLOOPCONTROL_AC_FACTOR_DYN_RESP_INTERNAL_H
#define CACAO_AOLOOPCONTROL_AC_FACTOR_DYN_RESP_INTERNAL_H

#include <stddef.h>
#include <stdint.h>

#define FDR_MAX_TAPS 32

typedef struct
{
    double dt_sec;
    double wfsfreq;
    long   q0_bin;
    long   nbsubfr;
    long   nbrespfr;
    long   wfsx;
    long   wfsy;
    long   dmx;
    long   dmy;
    int    has_dt;
    int    has_wfsfreq;
    int    has_q0;
    int    has_nsub;
    int    has_nresp;
    int    has_wfssize;
    int    has_dmsize;
} FDR_HDR;

typedef struct
{
    uint32_t L_truth;
    uint32_t L_kern;
    double   phase_fr;
    double   tail_err_pct;
    double   lat_cent;
    double   dc_err_max;
    float    p2tap;
    float    pdiag;
    float    pmimo;
    double  *S_wfs;
    double  *H_truth;
    double  *H_mimo;
    double  *H_diag;
} FDR_KERN_RES;

typedef struct
{
    double   lat_mode_min;
    double   lat_mode_max;
    double   lat_mode_std;
    uint32_t lat_p_valid;
    double   lat_p_med;
    double   lat_p_std;
    double   lat_p_span;
    double   lat_p_gradx;
    double   lat_p_grady;
    int      have_wfs_2d;
    uint32_t wfsx;
    uint32_t wfsy;
    double  *lat_mode;
    double  *lat_pix_1d;
    uint8_t *pix_ok;
    float   *lat_pix_2d;
} FDR_LAT_RES;

typedef struct
{
    const char *outmimo;
    const char *outdiag;
    const char *outstatic;
    const char *outstep;
    const char *inmodes;
    const char *outlatmode;
    const char *outlatpix;
    const char *outlatdm;
} FDR_OUT_PATHS;

/* factor_dyn_resp_io.c */
void fdr_mkdir_parent(const char *path);
int  fdr_sibling_fits(const char *raw_path, const char *suffix, char *out, size_t out_sz);
int  fdr_load_fits_f64(const char *raw_path,
                       double    **out_data,
                       int        *out_naxis,
                       long        out_naxes[3],
                       FDR_HDR    *hdr_opt);
int  fdr_write_fits_f32(const char  *raw_path,
                        const float *data,
                        int          naxis,
                        const long   naxes[3],
                        int          hmode,
                        long         n_mode,
                        long         n_taps,
                        double       phase_fr,
                        double       lat_cent,
                        double       wfsfreq,
                        double       dt_sec,
                        long         nbsubfr,
                        double       oversht,
                        double       offdiag,
                        double       tailerr,
                        double       p2tap,
                        double       pdiag,
                        double       pmimo);
int  fdr_write_lat_fits_f32(const char  *raw_path,
                            const float *data,
                            int          naxis,
                            const long   naxes[3],
                            int          hmode,
                            long         n_mode,
                            double       wfsfreq,
                            double       dt_sec,
                            long         nbsubfr,
                            double       lat_cent,
                            double       lat_mmin,
                            double       lat_mmax,
                            double       lat_mstd,
                            long         lat_pval,
                            double       lat_pmed,
                            double       lat_pstd,
                            double       lat_pspn,
                            double       lat_pgrx,
                            double       lat_pgry);
int  fdr_write_all_outputs(const FDR_OUT_PATHS *paths,
                           const FDR_HDR       *hdr,
                           uint32_t             n_in,
                           uint32_t             n_out,
                           uint32_t             n_t,
                           uint32_t             q0_bin,
                           uint32_t             nbsubfr,
                           double               wfsfreq,
                           double               dt_sec,
                           double               mean_ov,
                           double               peak_off,
                           const double        *m_stat,
                           const double        *s_sub,
                           const FDR_KERN_RES  *kr,
                           const FDR_LAT_RES   *lr);

/* factor_dyn_resp_kernel.c */
uint32_t fdr_repair_dropped_bins(double     *r3_raw,
                                 uint32_t    n_out,
                                 uint32_t    n_in,
                                 uint32_t    n_t,
                                 uint32_t    q0_bin,
                                 uint32_t    nbsubfr,
                                 const char *resp3d_path);
int      fdr_load_or_build_static_rm(const char   *resp3d_path,
                                     const char   *staticrm_path,
                                     uint32_t      tail_fr_param,
                                     const double *r3_raw,
                                     uint32_t      n_out,
                                     uint32_t      n_in,
                                     uint32_t      n_t,
                                     uint32_t      q0_bin,
                                     uint32_t      nbsubfr,
                                     double      **m_stat_out);
int      fdr_svd_project_step(const double *r3_raw,
                              const double *m_stat,
                              uint32_t      n_out,
                              uint32_t      n_in,
                              uint32_t      n_t,
                              uint32_t      q0_bin,
                              uint32_t      nbsubfr,
                              float         svdlim,
                              double      **s_sub_out,
                              double       *mean_ov_out,
                              double       *peak_off_out);
int      fdr_extract_wfs_kernels(const double *s_sub,
                                 uint32_t      n_in,
                                 uint32_t      n_t,
                                 uint32_t      q0_bin,
                                 uint32_t      nbsubfr,
                                 float         phase_fr_param,
                                 uint32_t      ntaps_param,
                                 uint32_t      blocksize_param,
                                 float         offdiag_thr_param,
                                 FDR_KERN_RES *kr);
void     fdr_free_kern_res(FDR_KERN_RES *kr);

/* factor_dyn_resp_latency.c */
int  fdr_compute_latencies(const double  *r3_raw,
                           const double  *m_stat,
                           const double  *s_sub,
                           const FDR_HDR *hdr,
                           const char    *outmask_path,
                           uint32_t       n_out,
                           uint32_t       n_in,
                           uint32_t       n_t,
                           uint32_t       q0_bin,
                           uint32_t       nbsubfr,
                           uint32_t       tail_fr_param,
                           FDR_LAT_RES   *lr);
void fdr_free_lat_res(FDR_LAT_RES *lr);

#endif /* CACAO_AOLOOPCONTROL_AC_FACTOR_DYN_RESP_INTERNAL_H */
