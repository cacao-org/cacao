// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

// MILK_CMAKE_REQUEST_CFITSIO

#ifndef _GNU_SOURCE
#    define _GNU_SOURCE
#endif

/**
 * @file    pyWFSpetal.c
 * @brief   Generic real-time K-island broadband petal-unwrap & LWE-offload compute unit
 *          (`cacao-fpsexec-pywfspetal`)
 *
 * Pupil-agnostic MILK/CACAO FPS real-time controller for any K-island spider topology
 * (2 <= K <= 32). Triggered directly on `pyWFSfft`'s signed monochromatic residual stream
 * (`aol1_fft_res`) or standard `aol1_imWFS2`, loads the calibrated FITS bundle from
 * `cacao-fpsexec-pywfspetalcal` (`petal_wfs_M.fits`, `petal_resp_ev.fits`,
 * `petal_dm_modes.fits`, optional `petal_off_M.fits`, `petal_v2_M.fits`), and executes
 * dual-timescale EMA detection, online quiescent baseline subtraction, optional Vernier
 * coincidence, universal 2-stage post-jump verification (abort + rollback), and optional
 * smooth continuous-DM LWE offload in ~5-10 us/frame.
 */

#include <fitsio.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#if defined(__AVX512F__) || defined(__AVX2__)
#    include <immintrin.h>
#endif

#include "milk_runnable.h"
#include "COREMOD_memory/COREMOD_memory.h"
#include "fps_cli_sync.h"
#include "processinfo.h"

#include "pyramidWFStools.h"
#include "pywfs_petal_internal.h"

/* ================================================================
 * 1.  FPS PARAMETERS
 * ============================================================= */

static char p_caldir[FUNCTION_PARAMETER_STRMAXLEN]   = "./pywfspetal_cal";
static char p_inwfs[FUNCTION_PARAMETER_STRMAXLEN]    = "aol1_fft_res";
static char p_outdm[FUNCTION_PARAMETER_STRMAXLEN]    = "dm01disp06";
static char p_outdmoff[FUNCTION_PARAMETER_STRMAXLEN] = "";
static char p_indmc[FUNCTION_PARAMETER_STRMAXLEN]    = "";
static char p_inv2[FUNCTION_PARAMETER_STRMAXLEN]     = "";
static char p_outraw[FUNCTION_PARAMETER_STRMAXLEN]   = "";
static char p_outema[FUNCTION_PARAMETER_STRMAXLEN]   = "";
static char p_outcmd[FUNCTION_PARAMETER_STRMAXLEN]   = "";
static char p_outv2[FUNCTION_PARAMETER_STRMAXLEN]    = "";
static char p_outoff[FUNCTION_PARAMETER_STRMAXLEN]   = "";

static int64_t p_enable       = 1;
static int64_t p_reset        = 0;
static int64_t p_use_sign     = 1;
static int64_t p_use_v2       = 0;
static float   p_alpha        = 0.0018f;
static int64_t p_min_warmup   = 900;
static int64_t p_settle_fr    = 20;
static float   p_th_even      = 0.72f;
static float   p_th_sign      = 0.65f;
static float   p_alpha_fast   = 0.0f;
static int64_t p_fast_warmup  = 250;
static float   p_fast_th_even = 0.85f;
static float   p_fast_th_sign = 0.75f;
static float   p_fast_th_con  = 1.15f;
static int64_t p_fast_dwell   = 20;
static float   p_alpha_v2     = 0.04f;
static float   p_v2_th        = 0.62f;
static float   p_v2_ev_th     = 0.43f;
static int64_t p_v2_dwell     = 22;
static int64_t p_v2_warmup    = 80;
static int64_t p_v2_ver_win   = 100;
static float   p_th_abort     = 2.90f;
static int64_t p_abort_win    = 250;
static int64_t p_verify_win   = 500;
static float   p_base_alpha   = 0.0008f;
static float   p_off_gain     = 0.0f;
static float   p_step_scale   = 1.0f;
static int64_t p_max_waves    = 4;

/* Live FPS telemetry outputs */
static uint32_t o_n_islands  = 0u;
static uint32_t o_k_ev       = 0u;
static uint64_t o_nframes    = 0u;
static uint32_t o_n_jumps    = 0u;
static uint32_t o_n_v2_jumps = 0u;
static uint32_t o_n_fast_j   = 0u;
static uint32_t o_n_aborts   = 0u;
static uint32_t o_n_rb       = 0u;
static int64_t  o_last_petal = -1;
static int64_t  o_last_dir   = 0;
static int64_t  o_age_fr     = 0;
static int64_t  o_trial_p    = -1;
static int64_t  o_trial_dir  = 0;
static float    o_max_ev     = 0.0f;
static float    o_max_sg     = 0.0f;
static float    o_dt_us      = 0.0f;

#define FPS_PARAMS_PYWFSPETAL(X)                                                                 \
    X(".caldir", p_caldir, FPTYPE_DIRNAME, 1, FPFLAG_DEFAULT_INPUT | FPFLAG_PRIMARY_CLI_INPUT,   \
      "pyWFSpetalcal calibration directory")                                                     \
    X(".inwfs", p_inwfs, FPTYPE_STREAMNAME, 1,                                                   \
      FPFLAG_DEFAULT_INPUT | FPFLAG_PRIMARY_CLI_INPUT | FPFLAG_TRIGGER_STREAM,                   \
      "input WFS residual stream (aol1_fft_res or aol1_imWFS2)")                                 \
    X(".outdm", p_outdm, FPTYPE_STREAMNAME, 1, FPFLAG_DEFAULT_INPUT | FPFLAG_PRIMARY_CLI_INPUT,  \
      "output atomic integer-wave DM channel (e.g. dm01disp06)")                                 \
    X(".outdmoff", p_outdmoff, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,    \
      "optional continuous-DM slow LWE offload channel (e.g. dm01disp07)")                       \
    X(".indmc", p_indmc, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,          \
      "optional Stage-1 closed-loop DM stream for LWE offload (e.g. aol1_dmC)")                  \
    X(".inv2", p_inv2, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,            \
      "optional secondary Vernier stream (e.g. dm02disp or aol2_imWFS2)")                        \
    X(".outraw", p_outraw, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,        \
      "optional [K_ev+K] instantaneous matched-filter projection stream")                        \
    X(".outema", p_outema, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,        \
      "optional [K_ev+K] baseline-subtracted slow EMA stream")                                   \
    X(".outcmd", p_outcmd, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,        \
      "optional [K+4] state vector [w_0..w_{K-1}, n_jumps, n_aborts, n_rb, trial_p]")            \
    X(".outv2", p_outv2, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,          \
      "optional [K] Vernier EMA stream")                                                         \
    X(".outoff", p_outoff, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,        \
      "optional [K] continuous LWE offload waves stream")                                        \
    X(".enable", &p_enable, FPTYPE_ONOFF, 0,                                                     \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "arm/disarm petal jumps and LWE offload")                                                  \
    X(".reset", &p_reset, FPTYPE_ONOFF, 0,                                                       \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "reset EMAs, baselines, waves, and zero DM outputs")                                       \
    X(".use_sign", &p_use_sign, FPTYPE_INT64, 0,                                                 \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "1=use odd chromatic sign, 0=achromatic trial-and-verify")                                 \
    X(".use_v2", &p_use_v2, FPTYPE_INT64, 0,                                                     \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "0=off, 1=WFS2 Vernier, 2=DM2 Vernier coincidence")                                        \
    X(".alpha", &p_alpha, FPTYPE_FLOAT32, 0,                                                     \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "slow EMA smoothing alpha")     \
    X(".min_warmup", &p_min_warmup, FPTYPE_INT64, 0,                                             \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "slow branch warmup frames before jump trigger")                                           \
    X(".settle_fr", &p_settle_fr, FPTYPE_INT64, 0,                                               \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "post-jump latency blanking frames")                                                       \
    X(".th_even", &p_th_even, FPTYPE_FLOAT32, 0,                                                 \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "slow branch Even match threshold [waves]")                                                \
    X(".th_sign", &p_th_sign, FPTYPE_FLOAT32, 0,                                                 \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "slow branch Odd chromatic sign threshold [waves]")                                        \
    X(".alpha_fast", &p_alpha_fast, FPTYPE_FLOAT32, 0,                                           \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "optional fast-branch EMA alpha (0=off unless use_v2>0)")                                  \
    X(".fast_warmup", &p_fast_warmup, FPTYPE_INT64, 0,                                           \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "fast branch warmup frames")    \
    X(".fast_th_even", &p_fast_th_even, FPTYPE_FLOAT32, 0,                                       \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "fast branch Even threshold")   \
    X(".fast_th_sign", &p_fast_th_sign, FPTYPE_FLOAT32, 0,                                       \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "fast branch Sign threshold")   \
    X(".fast_th_con", &p_fast_th_con, FPTYPE_FLOAT32, 0,                                         \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "fast branch sign contrast over other K-1 islands")                                        \
    X(".fast_dwell", &p_fast_dwell, FPTYPE_INT64, 0,                                             \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "fast branch dwell frames")     \
    X(".alpha_v2", &p_alpha_v2, FPTYPE_FLOAT32, 0,                                               \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "Vernier EMA alpha")            \
    X(".v2_th", &p_v2_th, FPTYPE_FLOAT32, 0,                                                     \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "Vernier amplitude threshold [waves]")                                                     \
    X(".v2_ev_th", &p_v2_ev_th, FPTYPE_FLOAT32, 0,                                               \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "fast Even coincidence threshold for Vernier trigger")                                     \
    X(".v2_dwell", &p_v2_dwell, FPTYPE_INT64, 0,                                                 \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "Vernier dwell frames")         \
    X(".v2_warmup", &p_v2_warmup, FPTYPE_INT64, 0,                                               \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "Vernier warmup frames")        \
    X(".v2_verify_win", &p_v2_ver_win, FPTYPE_INT64, 0,                                          \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "Vernier verify window")        \
    X(".th_abort", &p_th_abort, FPTYPE_FLOAT32, 0,                                               \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "early wrong-way abort Even")   \
    X(".abort_win", &p_abort_win, FPTYPE_INT64, 0,                                               \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "abort / early-confirm window") \
    X(".verify_win", &p_verify_win, FPTYPE_INT64, 0,                                             \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "rollback verification window") \
    X(".base_alpha", &p_base_alpha, FPTYPE_FLOAT32, 0,                                           \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "online quiescent baseline EMA alpha (0=off)")                                             \
    X(".off_gain", &p_off_gain, FPTYPE_FLOAT32, 0,                                               \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "continuous-DM slow LWE offload gain per frame (0=off)")                                   \
    X(".step_scale", &p_step_scale, FPTYPE_FLOAT32, 0,                                           \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "jump amplitude scale")         \
    X(".max_waves", &p_max_waves, FPTYPE_INT64, 0,                                               \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                 \
      "max absolute integer waves per island")                                                   \
    X(".out.n_islands", &o_n_islands, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                   \
      "active pupil island count K")                                                             \
    X(".out.k_ev", &o_k_ev, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT, "even channel count K_ev")  \
    X(".out.nframes", &o_nframes, FPTYPE_UINT64, 0, FPFLAG_DEFAULT_OUTPUT, "frames processed")   \
    X(".out.n_jumps", &o_n_jumps, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT, "total jumps")        \
    X(".out.n_v2_jumps", &o_n_v2_jumps, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                 \
      "Vernier-triggered jumps")                                                                 \
    X(".out.n_fast_jumps", &o_n_fast_j, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                 \
      "fast-branch jumps")                                                                       \
    X(".out.n_aborts", &o_n_aborts, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT, "wrong-way aborts") \
    X(".out.n_rollbacks", &o_n_rb, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT, "rollbacks")         \
    X(".out.last_petal", &o_last_petal, FPTYPE_INT64, 0, FPFLAG_DEFAULT_OUTPUT,                  \
      "last jumped island index (0..K-1)")                                                       \
    X(".out.last_dir", &o_last_dir, FPTYPE_INT64, 0, FPFLAG_DEFAULT_OUTPUT, "last jump dir")     \
    X(".out.age_fr", &o_age_fr, FPTYPE_INT64, 0, FPFLAG_DEFAULT_OUTPUT, "frames since jump")     \
    X(".out.trial_p", &o_trial_p, FPTYPE_INT64, 0, FPFLAG_DEFAULT_OUTPUT,                        \
      "island under post-jump verification (-1=none)")                                           \
    X(".out.trial_dir", &o_trial_dir, FPTYPE_INT64, 0, FPFLAG_DEFAULT_OUTPUT, "trial jump dir")  \
    X(".out.max_ev", &o_max_ev, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT, "peak island Even")    \
    X(".out.max_sg", &o_max_sg, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT, "peak |island Sign|")  \
    X(".out.dt_us", &o_dt_us, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT, "per-frame runtime [us]")

MILK_PARAMS_DEFINE(pyWFSpetal, FPS_PARAMS_PYWFSPETAL);

/* ================================================================
 * 2.  FITS / SHM HELPERS
 * ============================================================= */

static float *petal_load_fits_f32(const char *path, long *nx, long *ny, long *nz)
{
    fitsfile *fp     = NULL;
    int       status = 0;
    if (fits_open_file(&fp, path, READONLY, &status) != 0) return NULL;
    int  naxis    = 0;
    long naxes[4] = { 1, 1, 1, 1 };
    fits_get_img_dim(fp, &naxis, &status);
    fits_get_img_size(fp, 4, naxes, &status);
    if (status != 0 || naxis < 1)
    {
        fits_close_file(fp, &status);
        return NULL;
    }
    long   ax0 = naxes[0];
    long   ax1 = (naxis >= 2) ? naxes[1] : 1;
    long   ax2 = (naxis >= 3) ? naxes[2] : 1;
    size_t ne  = (size_t) ax0 * (size_t) ax1 * (size_t) ax2;
    float *buf = (float *) calloc(ne, sizeof(float));
    if (buf != NULL)
    {
        long fpix[4] = { 1, 1, 1, 1 };
        int  anynul  = 0;
        fits_read_pix(fp, TFLOAT, fpix, (LONGLONG) ne, NULL, buf, &anynul, &status);
    }
    fits_close_file(fp, &status);
    if (status != 0)
    {
        free(buf);
        return NULL;
    }
    if (nx) *nx = ax0;
    if (ny) *ny = ax1;
    if (nz) *nz = ax2;
    return buf;
}

static int petal_try_attach_shm(const char *sname, IMGID *out, IMAGE *imgarr, long nimg)
{
    if (sname == NULL || sname[0] == '\0') return 0;
    const char *shmdir = getenv("MILK_SHM_DIR");
    if (shmdir == NULL || shmdir[0] == '\0') shmdir = "/milk/shm";
    char shmpath[512];
    snprintf(shmpath, sizeof(shmpath), "%s/%s.im.shm", shmdir, sname);
    if (access(shmpath, R_OK) != 0) return 0;
    (void) read_sharedmem_image(sname, imgarr, nimg);
    *out = imgid_make_from_name(sname);
    resolveIMGID(out, ERRMODE_NULL, imgarr, nimg);
    return (out->ID != -1) ? 1 : 0;
}

static inline float dot_f32(const float *a, const float *b, size_t n)
{
    size_t i = 0;
#if defined(__AVX512F__)
    __m512 acc0 = _mm512_setzero_ps();
    __m512 acc1 = _mm512_setzero_ps();
    for (; i + 32 <= n; i += 32)
    {
        acc0 = _mm512_fmadd_ps(_mm512_loadu_ps(a + i), _mm512_loadu_ps(b + i), acc0);
        acc1 = _mm512_fmadd_ps(_mm512_loadu_ps(a + i + 16), _mm512_loadu_ps(b + i + 16), acc1);
    }
    acc0       = _mm512_add_ps(acc0, acc1);
    double acc = (double) _mm512_reduce_add_ps(acc0);
#elif defined(__AVX2__) && defined(__FMA__)
    __m256 acc0 = _mm256_setzero_ps();
    __m256 acc1 = _mm256_setzero_ps();
    for (; i + 16 <= n; i += 16)
    {
        acc0 = _mm256_fmadd_ps(_mm256_loadu_ps(a + i), _mm256_loadu_ps(b + i), acc0);
        acc1 = _mm256_fmadd_ps(_mm256_loadu_ps(a + i + 8), _mm256_loadu_ps(b + i + 8), acc1);
    }
    acc0 = _mm256_add_ps(acc0, acc1);
    float tmp8[8];
    _mm256_storeu_ps(tmp8, acc0);
    double acc = (double) tmp8[0] + (double) tmp8[1] + (double) tmp8[2] + (double) tmp8[3] +
                 (double) tmp8[4] + (double) tmp8[5] + (double) tmp8[6] + (double) tmp8[7];
#else
    double acc = 0.0;
#endif
    for (; i < n; i++) acc += (double) a[i] * (double) b[i];
    return (float) acc;
}

/* ================================================================
 * 3.  MAIN REAL-TIME COMPUTE LOOP
 * ============================================================= */

static MILK_HOT errno_t pyWFSpetal_compute(const MILK_RUNNABLE *self)
{
    DEBUG_TRACE_FSTART();

    char path[FUNCTION_PARAMETER_STRMAXLEN + 128];
    long npix_l = 0, nrows_l = 0, rev_k = 0, rev_kev = 0;
    long dmx_l = 0, dmy_l = 0, dmk_l = 0;

    snprintf(path, sizeof(path), "%s/petal_wfs_M.fits", p_caldir);
    float *W_all = petal_load_fits_f32(path, &npix_l, &nrows_l, NULL);
    snprintf(path, sizeof(path), "%s/petal_resp_ev.fits", p_caldir);
    float *R_ev = petal_load_fits_f32(path, &rev_k, &rev_kev, NULL);
    snprintf(path, sizeof(path), "%s/petal_dm_modes.fits", p_caldir);
    float *dm_modes = petal_load_fits_f32(path, &dmx_l, &dmy_l, &dmk_l);

    if (!W_all || !R_ev || !dm_modes || rev_k < 2 || rev_k > PYWFS_PETAL_MAX_ISLANDS ||
        rev_kev < 1 || rev_kev > PYWFS_PETAL_MAX_ISLANDS || dmk_l != rev_k ||
        nrows_l != rev_kev + rev_k)
    {
        fprintf(stderr,
                "[pyWFSpetal] ERROR: invalid petal caldir '%s' (M=%ldx%ld, R_ev=%ldx%ld, DM=%ldx%ldx%ld)\n",
                p_caldir, npix_l, nrows_l, rev_k, rev_kev, dmx_l, dmy_l, dmk_l);
        free(W_all);
        free(R_ev);
        free(dm_modes);
        DEBUG_TRACE_FEXIT();
        return RETURN_FAILURE;
    }

    const int    K     = (int) rev_k;
    const int    K_ev  = (int) rev_kev;
    const int    n_row = K_ev + K;
    const size_t npix  = (size_t) npix_l;
    const int    dmx   = (int) dmx_l;
    const int    dmy   = (int) dmy_l;
    const size_t n_act = (size_t) dmx * (size_t) dmy;

    /* Optional continuous LWE offload projector & secondary Vernier projector */
    long   off_n = 0, off_k = 0, v2_n = 0, v2_k = 0;
    snprintf(path, sizeof(path), "%s/petal_off_M.fits", p_caldir);
    float *off_M = petal_load_fits_f32(path, &off_n, &off_k, NULL);
    if (off_M != NULL && (off_n != (long) n_act || off_k != K))
    {
        free(off_M);
        off_M = NULL;
    }
    snprintf(path, sizeof(path), "%s/petal_v2_M.fits", p_caldir);
    float *v2_M = petal_load_fits_f32(path, &v2_n, &v2_k, NULL);
    if (v2_M != NULL && v2_k != K)
    {
        free(v2_M);
        v2_M = NULL;
        v2_n = 0;
    }

    /* Precompute ||R_ev[:, p]||^2 for generic K-island matched Even scoring */
    float rev_norm2[PYWFS_PETAL_MAX_ISLANDS];
    for (int p = 0; p < K; p++)
    {
        double s2 = 0.0;
        for (int r = 0; r < K_ev; r++)
        {
            double v = (double) R_ev[r * K + p];
            s2 += v * v;
        }
        rev_norm2[p] = (s2 > 1e-12) ? (float) (1.0 / s2) : 0.0f;
    }

    /* Connect required input WFS stream & output DM stream */
    IMGID img_wfs = { .ID = -1 };
    if (!petal_try_attach_shm(p_inwfs, &img_wfs, dcimg, dcnimg) ||
        img_wfs.md->datatype != _DATATYPE_FLOAT || (size_t) img_wfs.md->nelement < npix)
    {
        fprintf(stderr, "[pyWFSpetal] ERROR: cannot attach float32 stream '%s' (need >= %zu px)\n",
                p_inwfs, npix);
        free(W_all);
        free(R_ev);
        free(dm_modes);
        free(off_M);
        free(v2_M);
        DEBUG_TRACE_FEXIT();
        return RETURN_FAILURE;
    }

    IMGID img_dm = stream_connect_create_2Df32(p_outdm, (uint32_t) dmx, (uint32_t) dmy);
    IMGID img_dmoff = { .ID = -1 };
    if (p_outdmoff[0] != '\0')
    {
        img_dmoff = stream_connect_create_2Df32(p_outdmoff, (uint32_t) dmx, (uint32_t) dmy);
    }
    IMGID img_dmc = { .ID = -1 };
    IMGID img_v2  = { .ID = -1 };
    (void) petal_try_attach_shm(p_indmc, &img_dmc, dcimg, dcnimg);
    (void) petal_try_attach_shm(p_inv2, &img_v2, dcimg, dcnimg);

    IMGID img_raw = { .ID = -1 };
    IMGID img_ema = { .ID = -1 };
    IMGID img_cmd = { .ID = -1 };
    IMGID img_v2o = { .ID = -1 };
    IMGID img_ofo = { .ID = -1 };
    if (p_outraw[0] != '\0') img_raw = stream_connect_create_2Df32(p_outraw, (uint32_t) n_row, 1u);
    if (p_outema[0] != '\0') img_ema = stream_connect_create_2Df32(p_outema, (uint32_t) n_row, 1u);
    if (p_outcmd[0] != '\0') img_cmd = stream_connect_create_2Df32(p_outcmd, (uint32_t) (K + 4), 1u);
    if (p_outv2[0] != '\0') img_v2o = stream_connect_create_2Df32(p_outv2, (uint32_t) K, 1u);
    if (p_outoff[0] != '\0') img_ofo = stream_connect_create_2Df32(p_outoff, (uint32_t) K, 1u);

    /* Generic K-island state arrays (zero heap allocations inside RT loop) */
    float   raw_v[2 * PYWFS_PETAL_MAX_ISLANDS];
    float   raw_ema_ev[PYWFS_PETAL_MAX_ISLANDS];
    float   ema_sg[PYWFS_PETAL_MAX_ISLANDS];
    float   fev[PYWFS_PETAL_MAX_ISLANDS];
    float   fsg[PYWFS_PETAL_MAX_ISLANDS];
    float   base_ev[PYWFS_PETAL_MAX_ISLANDS];
    float   base_sg[PYWFS_PETAL_MAX_ISLANDS];
    float   dev_ev[PYWFS_PETAL_MAX_ISLANDS];
    float   fdev_ev[PYWFS_PETAL_MAX_ISLANDS];
    float   dsg[PYWFS_PETAL_MAX_ISLANDS];
    float   fdsg[PYWFS_PETAL_MAX_ISLANDS];
    float   a_ev[PYWFS_PETAL_MAX_ISLANDS];
    float   fa_ev[PYWFS_PETAL_MAX_ISLANDS];
    float   v2_ema[PYWFS_PETAL_MAX_ISLANDS];
    float   off_w[PYWFS_PETAL_MAX_ISLANDS];
    int     waves[PYWFS_PETAL_MAX_ISLANDS];
    float  *dm_buf    = (float *) calloc(n_act, sizeof(float));
    float  *dmoff_buf = (float *) calloc(n_act, sizeof(float));
    float  *wfs_snap  = (float *) calloc(npix, sizeof(float));

    memset(raw_ema_ev, 0, sizeof(raw_ema_ev));
    memset(ema_sg, 0, sizeof(ema_sg));
    memset(fev, 0, sizeof(fev));
    memset(fsg, 0, sizeof(fsg));
    memset(base_ev, 0, sizeof(base_ev));
    memset(base_sg, 0, sizeof(base_sg));
    memset(v2_ema, 0, sizeof(v2_ema));
    memset(off_w, 0, sizeof(off_w));
    memset(waves, 0, sizeof(waves));

    int64_t age_fr      = 0;
    int64_t base_n      = 0;
    int     trial_p     = -1;
    int     trial_dir   = 0;
    float   trial_ev0   = 0.0f;
    int     fast_cand   = -1;
    int     fast_streak = 0;
    int     v2_cand     = -1;
    int     v2_streak   = 0;
    int64_t prev_enable = p_enable;

    o_n_islands  = (uint32_t) K;
    o_k_ev       = (uint32_t) K_ev;
    o_nframes    = 0u;
    o_n_jumps    = 0u;
    o_n_v2_jumps = 0u;
    o_n_fast_j   = 0u;
    o_n_aborts   = 0u;
    o_n_rb       = 0u;
    o_last_petal = -1;
    o_last_dir   = 0;
    o_age_fr     = 0;
    o_trial_p    = -1;
    o_trial_dir  = 0;
    o_max_ev     = 0.0f;
    o_max_sg     = 0.0f;
    o_dt_us      = 0.0f;

    MILK_PROCINFO_INIT(self)
    MILK_PROCINFO_LOOPSTART(self)
    {
        struct timespec ts0, ts1;
        clock_gettime(CLOCK_MONOTONIC, &ts0);

        if (p_reset)
        {
            memset(raw_ema_ev, 0, sizeof(raw_ema_ev));
            memset(ema_sg, 0, sizeof(ema_sg));
            memset(fev, 0, sizeof(fev));
            memset(fsg, 0, sizeof(fsg));
            memset(base_ev, 0, sizeof(base_ev));
            memset(base_sg, 0, sizeof(base_sg));
            memset(v2_ema, 0, sizeof(v2_ema));
            memset(off_w, 0, sizeof(off_w));
            memset(waves, 0, sizeof(waves));
            age_fr = 0;
            base_n = 0;
            trial_p = -1;
            trial_dir = 0;
            trial_ev0 = 0.0f;
            fast_cand = -1;
            fast_streak = 0;
            v2_cand = -1;
            v2_streak = 0;
            memset(dm_buf, 0, n_act * sizeof(float));
            img_dm.md->write = 1;
            memcpy(img_dm.im->array.F, dm_buf, n_act * sizeof(float));
            processinfo_update_output_stream(processinfo, img_dm.im, img_wfs.im);
            if (img_dmoff.ID != -1)
            {
                memset(dmoff_buf, 0, n_act * sizeof(float));
                img_dmoff.md->write = 1;
                memcpy(img_dmoff.im->array.F, dmoff_buf, n_act * sizeof(float));
                processinfo_update_output_stream(processinfo, img_dmoff.im, img_wfs.im);
            }
            p_reset = 0;
        }

        /* Freshly armed (enable: OFF -> ON): restart EMA warmup cleanly while keeping
         * converged quiescent baselines (base_ev, base_sg), waves, and LWE offload. */
        if (prev_enable == 0 && p_enable != 0)
        {
            memset(raw_ema_ev, 0, sizeof(raw_ema_ev));
            memset(ema_sg, 0, sizeof(ema_sg));
            memset(fev, 0, sizeof(fev));
            memset(fsg, 0, sizeof(fsg));
            memset(v2_ema, 0, sizeof(v2_ema));
            age_fr      = 0;
            fast_cand   = -1;
            fast_streak = 0;
            v2_cand     = -1;
            v2_streak   = 0;
        }
        prev_enable = p_enable;

        if ((o_nframes % 100u) == 0u)
        {
            if (img_dmc.ID == -1 && p_indmc[0] != '\0')
                (void) petal_try_attach_shm(p_indmc, &img_dmc, dcimg, dcnimg);
            if (img_v2.ID == -1 && p_inv2[0] != '\0')
                (void) petal_try_attach_shm(p_inv2, &img_v2, dcimg, dcnimg);
        }

        /* 1. Instantaneous linear projection W_all @ vec(inwfs) */
        memcpy(wfs_snap, img_wfs.im->array.F, npix * sizeof(float));
        for (int r = 0; r < n_row; r++)
        {
            raw_v[r] = dot_f32(W_all + (size_t) r * npix, wfs_snap, npix);
        }

        float v2_raw[PYWFS_PETAL_MAX_ISLANDS];
        memset(v2_raw, 0, sizeof(v2_raw));
        int has_v2 = (p_use_v2 != 0 && v2_M != NULL && img_v2.ID != -1 &&
                      img_v2.md->datatype == _DATATYPE_FLOAT &&
                      (long) img_v2.md->nelement >= v2_n);
        if (has_v2)
        {
            const float *v2p = img_v2.im->array.F;
            for (int p = 0; p < K; p++)
            {
                v2_raw[p] = dot_f32(v2_M + (size_t) p * (size_t) v2_n, v2p, (size_t) v2_n);
            }
        }

        /* 2. Causal unbiased EMAs with latency blanking */
        age_fr++;
        int64_t eff_n = age_fr - p_settle_fr;
        if (eff_n <= 0)
        {
            for (int r = 0; r < K_ev; r++)
            {
                raw_ema_ev[r] = 0.0f;
                fev[r]        = 0.0f;
            }
            for (int p = 0; p < K; p++)
            {
                ema_sg[p] = 0.0f;
                fsg[p]    = 0.0f;
                v2_ema[p] = 0.0f;
            }
            fast_cand   = -1;
            fast_streak = 0;
            v2_cand     = -1;
            v2_streak   = 0;
        }
        else
        {
            float a_eff = p_alpha;
            if ((float) eff_n * a_eff < 1.0f) a_eff = 1.0f / (float) eff_n;
            float om_a = 1.0f - a_eff;
            for (int r = 0; r < K_ev; r++)
                raw_ema_ev[r] = om_a * raw_ema_ev[r] + a_eff * raw_v[r];
            for (int p = 0; p < K; p++)
                ema_sg[p] = om_a * ema_sg[p] + a_eff * raw_v[K_ev + p];

            float af_use = p_alpha_fast;
            if (af_use <= 0.0f && has_v2)
            {
                af_use = (p_alpha_v2 > 0.025f) ? (1.4f * p_alpha_v2) : 0.035f;
                if (af_use > 0.25f) af_use = 0.25f;
            }
            if (af_use > 0.0f)
            {
                float af_eff = af_use;
                if ((float) eff_n * af_eff < 1.0f) af_eff = 1.0f / (float) eff_n;
                float om_af = 1.0f - af_eff;
                for (int r = 0; r < K_ev; r++) fev[r] = om_af * fev[r] + af_eff * raw_v[r];
                for (int p = 0; p < K; p++) fsg[p] = om_af * fsg[p] + af_eff * raw_v[K_ev + p];
            }

            if (has_v2)
            {
                float av2 = p_alpha_v2;
                if ((float) eff_n * av2 < 1.0f) av2 = 1.0f / (float) eff_n;
                float om_v2 = 1.0f - av2;
                for (int p = 0; p < K; p++) v2_ema[p] = om_v2 * v2_ema[p] + av2 * v2_raw[p];
            }
        }

        /* Baseline-subtracted signals & generic K-island matched Even scores a_ev[0..K-1] */
        float max_ev_abs = 0.0f, max_sg_abs = 0.0f, max_v2_abs = 0.0f;
        for (int r = 0; r < K_ev; r++)
        {
            dev_ev[r]  = (eff_n > 0) ? (raw_ema_ev[r] - base_ev[r]) : 0.0f;
            fdev_ev[r] = (eff_n > 0) ? (fev[r] - base_ev[r]) : 0.0f;
        }
        for (int p = 0; p < K; p++)
        {
            dsg[p]  = (eff_n > 0) ? (has_v2 ? ema_sg[p] : (ema_sg[p] - base_sg[p])) : 0.0f;
            fdsg[p] = (eff_n > 0) ? (has_v2 ? fsg[p] : (fsg[p] - base_sg[p])) : 0.0f;

            float se = 0.0f, sfe = 0.0f;
            for (int r = 0; r < K_ev; r++)
            {
                float rp = R_ev[r * K + p];
                se += rp * dev_ev[r];
                sfe += rp * fdev_ev[r];
            }
            a_ev[p]  = se * rev_norm2[p];
            fa_ev[p] = sfe * rev_norm2[p];

            if (a_ev[p] > max_ev_abs) max_ev_abs = a_ev[p];
            if (fabsf(dsg[p]) > max_sg_abs) max_sg_abs = fabsf(dsg[p]);
            if (fabsf(v2_ema[p]) > max_v2_abs) max_v2_abs = fabsf(v2_ema[p]);
        }

        /* 3. Online quiescent baseline tracking (wrap-frozen & clamped) */
        if (p_base_alpha > 0.0f && eff_n > 0 && trial_p < 0)
        {
            int quiet_ok    = 1;
            int sg_quiet_ok = 1;
            if (has_v2 && max_v2_abs > 0.25f) quiet_ok = 0;
            if (max_ev_abs > 0.35f) quiet_ok = 0;
            if (max_ev_abs > 0.25f) sg_quiet_ok = 0;

            if (quiet_ok)
            {
                base_n++;
                float ab = p_base_alpha;
                if (base_n < 400 && ab < 0.005f) ab = 0.005f;
                float om_b = 1.0f - ab;
                for (int r = 0; r < K_ev; r++)
                {
                    float v = om_b * base_ev[r] + ab * raw_v[r];
                    if (v > 0.45f) v = 0.45f;
                    if (v < -0.45f) v = -0.45f;
                    base_ev[r] = v;
                }
                if (!has_v2 && sg_quiet_ok)
                {
                    for (int p = 0; p < K; p++)
                    {
                        float v = om_b * base_sg[p] + ab * raw_v[K_ev + p];
                        if (v > 2.50f) v = 2.50f;
                        if (v < -2.50f) v = -2.50f;
                        base_sg[p] = v;
                    }
                }
            }
        }

        /* 4. Generic K-island state machine (only acts when p_enable != 0) */
        if (p_enable)
        {
            int   jpet          = -1;
            int   jdir          = 0;
            int   next_ver_p    = -1;
            int   next_ver_dir  = 0;
            float next_ver_ev0  = 0.0f;
            int   is_abort      = 0;
            int   is_rollback   = 0;
            int   jump_src      = 0; /* 0=slow, 1=fast, 2=vernier */

            /* Priority 1: Universal 2-stage post-jump verification on trial_p */
            if (trial_p >= 0 && trial_p < K)
            {
                float ev_chk  = a_ev[trial_p];
                float fev_chk = fa_ev[trial_p];
                float sg_chk  = dsg[trial_p];
                float v2_chk  = v2_ema[trial_p];
                float opp_sg  = -(float) trial_dir * sg_chk;
                float opp_v2  = -(float) trial_dir * v2_chk;

                int v2_ok = 0, v2_rb = 0;
                if (has_v2 && eff_n >= p_v2_ver_win)
                {
                    if (fabsf(v2_chk) < 0.25f && fev_chk < 0.35f) v2_ok = 1;
                    else if (p_use_v2 >= 2 && fabsf(v2_chk) < 0.20f && fev_chk < 0.55f) v2_ok = 1;
                    else if (opp_v2 > 0.48f && fev_chk > 0.35f) v2_rb = 1;
                }

                if (v2_ok)
                {
                    trial_p   = -1;
                    trial_dir = 0;
                    trial_ev0 = 0.0f;
                }
                else if (v2_rb)
                {
                    jpet        = trial_p;
                    jdir        = -trial_dir;
                    is_rollback = 1;
                    trial_p     = -1;
                    trial_dir   = 0;
                    trial_ev0   = 0.0f;
                }
                else if (eff_n >= p_abort_win)
                {
                    int do_abort = 0;
                    if (ev_chk > p_th_abort && ev_chk > trial_ev0 + 1.40f)
                    {
                        if (p_use_sign == 0 || opp_sg > 1.30f) do_abort = 1;
                    }
                    float early_lim = has_v2 ? 0.35f : 0.25f;
                    int   early_ok  = (ev_chk < early_lim && (p_use_sign == 0 || opp_sg < 0.45f));
                    if (has_v2 && p_use_v2 >= 2 && opp_v2 > 0.35f) early_ok = 0;

                    if (do_abort)
                    {
                        jpet      = trial_p;
                        jdir      = -2 * trial_dir;
                        is_abort  = 1;
                        trial_p   = -1;
                        trial_dir = 0;
                        trial_ev0 = 0.0f;
                    }
                    else if (early_ok)
                    {
                        trial_p   = -1;
                        trial_dir = 0;
                        trial_ev0 = 0.0f;
                    }
                    else if (eff_n >= p_verify_win)
                    {
                        int do_rb = 0;
                        if (ev_chk > trial_ev0 + 0.65f) do_rb = 1;
                        else if (ev_chk > trial_ev0 + 0.05f && (p_use_sign == 0 || opp_sg > 0.50f))
                            do_rb = 1;
                        else if (!has_v2 && p_use_sign != 0 && ev_chk > 0.35f && opp_sg > 0.90f)
                            do_rb = 1;

                        if (do_rb)
                        {
                            jpet        = trial_p;
                            jdir        = -trial_dir;
                            is_rollback = 1;
                        }
                        trial_p   = -1;
                        trial_dir = 0;
                        trial_ev0 = 0.0f;
                    }
                }
            }

            /* Priority 2a: Secondary Vernier coincidence fast branch */
            if (jpet < 0 && trial_p < 0 && has_v2 && eff_n >= p_v2_warmup)
            {
                int   best_p = 0;
                float best_v = fabsf(v2_ema[0]);
                for (int p = 1; p < K; p++)
                {
                    if (fabsf(v2_ema[p]) > best_v)
                    {
                        best_v = fabsf(v2_ema[p]);
                        best_p = p;
                    }
                }
                if (best_v >= p_v2_th && fa_ev[best_p] >= p_v2_ev_th)
                {
                    if (v2_cand == best_p) v2_streak++;
                    else
                    {
                        v2_cand   = best_p;
                        v2_streak = 1;
                    }
                    if (v2_streak >= p_v2_dwell)
                    {
                        jpet         = best_p;
                        jdir         = (v2_ema[best_p] >= 0.0f) ? 1 : -1;
                        next_ver_p   = jpet;
                        next_ver_dir = jdir;
                        next_ver_ev0 = a_ev[best_p];
                        jump_src     = 2;
                        v2_cand      = -1;
                        v2_streak    = 0;
                    }
                }
                else
                {
                    v2_cand   = -1;
                    v2_streak = 0;
                }
            }

            /* Priority 2b: Dual-timescale fast Stage-1 chromatic branch */
            if (jpet < 0 && trial_p < 0 && p_alpha_fast > 0.0f && p_use_sign != 0 &&
                eff_n >= p_fast_warmup)
            {
                float max_fe = fa_ev[0];
                for (int p = 1; p < K; p++)
                    if (fa_ev[p] > max_fe) max_fe = fa_ev[p];

                int   best_p  = -1;
                float best_sg = -1.0f;
                for (int p = 0; p < K; p++)
                {
                    if (fa_ev[p] >= p_fast_th_even && fa_ev[p] >= 0.80f * max_fe &&
                        fabsf(fdsg[p]) >= p_fast_th_sign && fabsf(fdsg[p]) > best_sg)
                    {
                        best_sg = fabsf(fdsg[p]);
                        best_p  = p;
                    }
                }
                if (best_p >= 0)
                {
                    float s_pk    = best_sg;
                    float s_other = 0.0f;
                    for (int q = 0; q < K; q++)
                    {
                        if (q != best_p && fabsf(fdsg[q]) > s_other) s_other = fabsf(fdsg[q]);
                    }
                    float con = (s_other > 1e-6f) ? (s_pk / s_other) : 99.0f;
                    if (con >= p_fast_th_con)
                    {
                        if (fast_cand == best_p) fast_streak++;
                        else
                        {
                            fast_cand   = best_p;
                            fast_streak = 1;
                        }
                        if (fast_streak >= p_fast_dwell)
                        {
                            jpet         = best_p;
                            jdir         = (fdsg[best_p] >= 0.0f) ? 1 : -1;
                            next_ver_p   = jpet;
                            next_ver_dir = jdir;
                            next_ver_ev0 = a_ev[best_p];
                            jump_src     = 1;
                            fast_cand    = -1;
                            fast_streak  = 0;
                        }
                    }
                    else
                    {
                        fast_cand   = -1;
                        fast_streak = 0;
                    }
                }
                else
                {
                    fast_cand   = -1;
                    fast_streak = 0;
                }
            }

            /* Priority 3: Slow Stage-1 chromatic (or achromatic trial) branch */
            if (jpet < 0 && trial_p < 0 && eff_n >= p_min_warmup)
            {
                int   top_p = 0;
                float max_e = a_ev[0];
                for (int p = 1; p < K; p++)
                {
                    if (a_ev[p] > max_e)
                    {
                        max_e = a_ev[p];
                        top_p = p;
                    }
                }
                if (max_e >= p_th_even)
                {
                    if (p_use_sign != 0)
                    {
                        int   best_p  = -1;
                        float best_sg = -1.0f;
                        for (int p = 0; p < K; p++)
                        {
                            if (a_ev[p] >= p_th_even && a_ev[p] >= 0.80f * max_e &&
                                fabsf(dsg[p]) >= p_th_sign && fabsf(dsg[p]) > best_sg)
                            {
                                best_sg = fabsf(dsg[p]);
                                best_p  = p;
                            }
                        }
                        if (best_p >= 0)
                        {
                            jpet         = best_p;
                            jdir         = (dsg[best_p] >= 0.0f) ? 1 : -1;
                            next_ver_p   = jpet;
                            next_ver_dir = jdir;
                            next_ver_ev0 = a_ev[best_p];
                        }
                    }
                    else
                    {
                        jpet         = top_p;
                        jdir         = (o_last_petal == top_p && o_last_dir > 0) ? -1 : 1;
                        next_ver_p   = jpet;
                        next_ver_dir = jdir;
                        next_ver_ev0 = max_e;
                    }
                }
            }

            /* Apply atomic jump to waves[jpet], re-center common-mode piston, and synthesize */
            if (jpet >= 0 && jpet < K && jdir != 0)
            {
                int w_cand[PYWFS_PETAL_MAX_ISLANDS];
                int w_sum = 0;
                for (int p = 0; p < K; p++)
                {
                    w_cand[p] = waves[p] + ((p == jpet) ? jdir : 0);
                    w_sum += w_cand[p];
                }
                int w_shift = (int) lround((double) w_sum / (double) K);
                int w_ok    = 1;
                for (int p = 0; p < K; p++)
                {
                    w_cand[p] -= w_shift;
                    if (w_cand[p] < -(int) p_max_waves || w_cand[p] > (int) p_max_waves)
                    {
                        w_ok = 0;
                    }
                }
                if (w_ok)
                {
                    for (int p = 0; p < K; p++) waves[p] = w_cand[p];
                    memset(dm_buf, 0, n_act * sizeof(float));
                    for (int p = 0; p < K; p++)
                    {
                        if (waves[p] == 0) continue;
                        float        amp = p_step_scale * (float) waves[p];
                        const float *mp  = dm_modes + (size_t) p * n_act;
                        for (size_t a = 0; a < n_act; a++) dm_buf[a] += amp * mp[a];
                    }
                    img_dm.md->write = 1;
                    memcpy(img_dm.im->array.F, dm_buf, n_act * sizeof(float));
                    processinfo_update_output_stream(processinfo, img_dm.im, img_wfs.im);

                    o_n_jumps++;
                    if (jump_src == 2) o_n_v2_jumps++;
                    if (jump_src == 1) o_n_fast_j++;
                    if (is_abort) o_n_aborts++;
                    if (is_rollback) o_n_rb++;
                    o_last_petal = jpet;
                    o_last_dir   = jdir;
                    age_fr       = 0;
                    trial_p      = next_ver_p;
                    trial_dir    = next_ver_dir;
                    trial_ev0    = next_ver_ev0;
                }
            }

            /* Priority 4: Proactive slow continuous-DM LWE offload (frozen during active wrap) */
            float off_ev_lim = has_v2 ? 0.50f : 0.35f;
            int   off_min_n  = (p_v2_ver_win > 0 && p_v2_ver_win < 100) ? (int) p_v2_ver_win : 100;
            int   off_guard  = (eff_n >= off_min_n && max_ev_abs < off_ev_lim &&
                                (!has_v2 || max_v2_abs <= 0.52f));
            if (p_off_gain > 0.0f && off_M != NULL && img_dmoff.ID != -1 && img_dmc.ID != -1 &&
                img_dmc.md->datatype == _DATATYPE_FLOAT && (size_t) img_dmc.md->nelement >= n_act &&
                trial_p < 0 && off_guard)
            {
                const float *dmcp = img_dmc.im->array.F;
                float        mean_o = 0.0f;
                for (int p = 0; p < K; p++)
                {
                    float w_dm = dot_f32(off_M + (size_t) p * n_act, dmcp, n_act);
                    float step = p_off_gain * w_dm;
                    if (step > 0.003f) step = 0.003f;
                    if (step < -0.003f) step = -0.003f;
                    off_w[p] += step;
                    if (off_w[p] > 4.0f) off_w[p] = 4.0f;
                    if (off_w[p] < -4.0f) off_w[p] = -4.0f;
                    mean_o += off_w[p];
                }
                mean_o /= (float) K;
                memset(dmoff_buf, 0, n_act * sizeof(float));
                for (int p = 0; p < K; p++)
                {
                    off_w[p] -= mean_o;
                    float        amp = p_step_scale * off_w[p];
                    const float *mp  = dm_modes + (size_t) p * n_act;
                    for (size_t a = 0; a < n_act; a++) dmoff_buf[a] += amp * mp[a];
                }
                img_dmoff.md->write = 1;
                memcpy(img_dmoff.im->array.F, dmoff_buf, n_act * sizeof(float));
                processinfo_update_output_stream(processinfo, img_dmoff.im, img_wfs.im);
            }
        }

        /* 5. Publish optional SHM telemetry streams */
        if (img_raw.ID != -1)
        {
            img_raw.md->write = 1;
            memcpy(img_raw.im->array.F, raw_v, (size_t) n_row * sizeof(float));
            processinfo_update_output_stream(processinfo, img_raw.im, img_wfs.im);
        }
        if (img_ema.ID != -1)
        {
            img_ema.md->write = 1;
            for (int r = 0; r < K_ev; r++) img_ema.im->array.F[r] = dev_ev[r];
            for (int p = 0; p < K; p++) img_ema.im->array.F[K_ev + p] = dsg[p];
            processinfo_update_output_stream(processinfo, img_ema.im, img_wfs.im);
        }
        if (img_cmd.ID != -1)
        {
            img_cmd.md->write = 1;
            for (int p = 0; p < K; p++) img_cmd.im->array.F[p] = (float) waves[p];
            img_cmd.im->array.F[K + 0] = (float) o_n_jumps;
            img_cmd.im->array.F[K + 1] = (float) o_n_aborts;
            img_cmd.im->array.F[K + 2] = (float) o_n_rb;
            img_cmd.im->array.F[K + 3] = (float) trial_p;
            processinfo_update_output_stream(processinfo, img_cmd.im, img_wfs.im);
        }
        if (img_v2o.ID != -1)
        {
            img_v2o.md->write = 1;
            memcpy(img_v2o.im->array.F, v2_ema, (size_t) K * sizeof(float));
            processinfo_update_output_stream(processinfo, img_v2o.im, img_wfs.im);
        }
        if (img_ofo.ID != -1)
        {
            img_ofo.md->write = 1;
            memcpy(img_ofo.im->array.F, off_w, (size_t) K * sizeof(float));
            processinfo_update_output_stream(processinfo, img_ofo.im, img_wfs.im);
        }

        clock_gettime(CLOCK_MONOTONIC, &ts1);
        float dt_us = (float) (((double) (ts1.tv_sec - ts0.tv_sec) * 1e6) +
                               ((double) (ts1.tv_nsec - ts0.tv_nsec) * 1e-3));
        o_nframes++;
        o_age_fr    = age_fr;
        o_trial_p   = trial_p;
        o_trial_dir = trial_dir;
        o_max_ev    = max_ev_abs;
        o_max_sg    = max_sg_abs;
        o_dt_us     = (o_nframes == 1u) ? dt_us : (0.98f * o_dt_us + 0.02f * dt_us);
    }
    MILK_PROCINFO_END(self)

    free(wfs_snap);
    free(dmoff_buf);
    free(dm_buf);
    free(v2_M);
    free(off_M);
    free(dm_modes);
    free(R_ev);
    free(W_all);

    DEBUG_TRACE_FEXIT();
    return RETURN_SUCCESS;
}

const MILK_RUNNABLE runnable_pyramidWFStools_pyWFSpetal = {
    .kind = MILK_RUNNABLE_FPS,
    .app  = { .fps_name         = "pyWFSpetal",
              .cmdkey           = "pyWFSpetal",
              .description      = "Generic real-time K-island PyWFS petal-unwrap controller",
              .description_long = "Pupil-agnostic real-time MILK/CACAO FPS controller for passive "
                                  "broadband integer-wave petal unwrapping across arbitrary K-island "
                                  "spider geometries (2..32). Driven natively by pyWFSfft's signed "
                                  "monochromatic residual (.outres) or imWFS2." },
    .srcfile = __FILE__,
    MILK_PARAMS_REF(pyWFSpetal),
    .compute = pyWFSpetal_compute,
};
EXPORT_FPSEXEC(cacao, "pywfspetal", runnable_pyramidWFStools_pyWFSpetal);
