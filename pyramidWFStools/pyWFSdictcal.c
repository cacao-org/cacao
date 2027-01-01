// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

// MILK_CMAKE_MANDATE_LAPACKE
// MILK_CMAKE_REQUEST_BLAS
// MILK_CMAKE_REQUEST_CFITSIO

#ifndef _GNU_SOURCE
#    define _GNU_SOURCE
#endif

/**
 * @file    pyWFSdictcal.c
 * @brief   Pure-C GRIC k-NN shock / petal-ambiguity warm-start dictionary builder
 *          (`cacao-fpsexec-pywfsdictcal`)
 *
 * Pupil-agnostic, Python-free builder that reads a `pyWFSfftcal` calibration bundle (any
 * 1..64 island topology, `osamp=1` or `osamp=2`), synthesizes multi-island petal jumps +
 * von Karman seeing gusts using the multithreaded AVX-512/FFTW3f PyWFS forward propagator,
 * extracts flux-normalized Hellinger PCA descriptors via OpenBLAS/LAPACKE, indexes them
 * directly in-process via `libgric`, and exports the exact dictionary bundle consumed by
 * `cacao-fpsexec-pywfsfft`.
 */

#include <fftw3.h>
#include <fitsio.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "milk_blas_lapacke.h"
#include "milk_runnable.h"
#include "fps_cli_sync.h"
#include "processinfo.h"

#ifdef PYWFS_HAVE_GRIC
#    include <gric/gric.h>
#endif

#include "pyramidWFStools.h"
#include "pywfs_fft_core.h"
#include "pywfs_fft_dict.h"
#include "pywfs_fftcal_internal.h"

#ifndef M_PI
#    define M_PI 3.14159265358979323846
#endif

/* ================================================================
 * 1.  FPS PARAMETERS
 * ============================================================= */

static char     p_caldir[FUNCTION_PARAMETER_STRMAXLEN] = "./pywfsfft_cal";
static char     p_outdir[FUNCTION_PARAMETER_STRMAXLEN] = "./pywfsfft_dict";
static int64_t  p_n_petals                             = 6000;
static int64_t  p_n_gusts                              = 2000;
static int64_t  p_bin_fac                              = 4;
static int64_t  p_pca_dim                              = 64;
static int64_t  p_maxcl                                = 512;
static double   p_rlim                                 = 0.0; /* <=0: auto 20th percentile */
static double   p_flux                                 = 0.0; /* <=0 or >=1e9: noiseless */
static double   p_ron                                  = 0.0;
static double   p_petal_max_rad                        = 2.8;
static double   p_gust_lo_rad                          = 0.5;
static double   p_gust_hi_rad                          = 2.5;
static int64_t  p_ncpu                                 = 8;
static uint64_t p_seed                                 = 42u;

static uint32_t o_n_dict      = 0u;
static uint32_t o_d_pca       = 0u;
static uint32_t o_n_islands   = 0u;
static uint32_t o_n_clusters  = 0u;
static float    o_pca_var_exp = 0.0f;
static float    o_build_sec   = 0.0f;

#define FPS_PARAMS_PYWFSDICTCAL(X)                                                               \
    X(".caldir", p_caldir, FPTYPE_DIRNAME, 1, FPFLAG_DEFAULT_INPUT | FPFLAG_PRIMARY_CLI_INPUT,   \
      "pyWFSfftcal calibration directory")                                                       \
    X(".outdir", p_outdir, FPTYPE_DIRNAME, 1, FPFLAG_DEFAULT_INPUT | FPFLAG_PRIMARY_CLI_INPUT,   \
      "output clustered warm-start dictionary directory")                                        \
    X(".n_petals", &p_n_petals, FPTYPE_INT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,        \
      "synthetic multi-island petal + mild-turb frames (0 = gust-only, e.g. Vis Stage 2)")       \
    X(".n_gusts", &p_n_gusts, FPTYPE_INT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,          \
      "synthetic strong von Karman seeing-gust frames")                                          \
    X(".bin_fac", &p_bin_fac, FPTYPE_INT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,          \
      "camera spatial binning factor for Hellinger descriptors (must divide N_cam)")             \
    X(".pca_dim", &p_pca_dim, FPTYPE_INT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,          \
      "PCA feature dimensionality (default 64)")                                                 \
    X(".maxcl", &p_maxcl, FPTYPE_INT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,              \
      "maximum regime clusters for Pass-1 index")                                                \
    X(".rlim", &p_rlim, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,              \
      "regime cluster radius (<=0: auto 20th-percentile pairwise distance)")                     \
    X(".flux", &p_flux, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,              \
      "optional simulated WFS flux [ph/frame] for synthetic noise (<=0 or >=1e9: noiseless)")   \
    X(".ron", &p_ron, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                \
      "optional simulated WFS readout noise [e-/pixel] when flux enables noise (default 0)")     \
    X(".petal_max_rad", &p_petal_max_rad, FPTYPE_FLOAT64, 0,                                     \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT, "max uniform random island piston [rad]")         \
    X(".gust_lo_rad", &p_gust_lo_rad, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,\
      "min von Karman gust RMS [rad]")                                                           \
    X(".gust_hi_rad", &p_gust_hi_rad, FPTYPE_FLOAT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,\
      "max von Karman gust RMS [rad]")                                                           \
    X(".ncpu", &p_ncpu, FPTYPE_INT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                \
      "worker threads for PyWFS forward propagation and libgric indexing")                       \
    X(".seed", &p_seed, FPTYPE_UINT64, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,               \
      "deterministic PRNG seed")                                                                 \
    X(".out.n_dict", &o_n_dict, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                         \
      "total synthesized dictionary frames")                                                     \
    X(".out.d_pca", &o_d_pca, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                           \
      "PCA feature dimension")                                                                   \
    X(".out.n_islands", &o_n_islands, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                   \
      "pupil islands detected in caldir")                                                        \
    X(".out.n_clusters", &o_n_clusters, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                 \
      "regime clusters built")                                                                   \
    X(".out.pca_var_exp", &o_pca_var_exp, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,              \
      "fraction of Hellinger feature variance captured by PCA")                                  \
    X(".out.build_sec", &o_build_sec, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                  \
      "dictionary build wall time [s]")

MILK_PARAMS_DEFINE(pyWFSdictcal, FPS_PARAMS_PYWFSDICTCAL);

/* ================================================================
 * 2.  FAST DETERMINISTIC PRNG + NOISE + FITS HELPERS
 * ============================================================= */

typedef struct
{
    uint64_t s[4];
    int      has_spare;
    double   spare;
} dict_rng_t;

static inline uint64_t splitmix64_next(uint64_t *x)
{
    uint64_t z = (*x += 0x9e3779b97f4a7c15ULL);
    z          = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
    z          = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
    return z ^ (z >> 31);
}

static void dict_rng_seed(dict_rng_t *r, uint64_t seed)
{
    uint64_t x = seed + 0x243f6a8885a308d3ULL;
    for (int i = 0; i < 4; i++) r->s[i] = splitmix64_next(&x);
    r->has_spare = 0;
    r->spare     = 0.0;
}

static inline uint64_t rotl64(uint64_t x, int k)
{
    return (x << k) | (x >> (64 - k));
}

static inline uint64_t dict_rng_u64(dict_rng_t *r)
{
    uint64_t result = rotl64(r->s[1] * 5ULL, 7) * 9ULL;
    uint64_t t      = r->s[1] << 17;
    r->s[2] ^= r->s[0];
    r->s[3] ^= r->s[1];
    r->s[1] ^= r->s[2];
    r->s[0] ^= r->s[3];
    r->s[2] ^= t;
    r->s[3]  = rotl64(r->s[3], 45);
    return result;
}

static inline double dict_rng_u01(dict_rng_t *r)
{
    return (double) (dict_rng_u64(r) >> 11) * (1.0 / 9007199254740992.0);
}

static inline double dict_rng_uniform(dict_rng_t *r, double lo, double hi)
{
    return lo + (hi - lo) * dict_rng_u01(r);
}

static inline double dict_rng_norm(dict_rng_t *r)
{
    if (r->has_spare)
    {
        r->has_spare = 0;
        return r->spare;
    }
    double u1, u2;
    do
    {
        u1 = dict_rng_u01(r);
    } while (u1 <= 1e-15);
    u2           = dict_rng_u01(r);
    double mag   = sqrt(-2.0 * log(u1));
    double ang   = 2.0 * M_PI * u2;
    r->spare     = mag * sin(ang);
    r->has_spare = 1;
    return mag * cos(ang);
}

static inline float dict_rng_poisson(dict_rng_t *r, float lam)
{
    if (lam <= 0.0f) return 0.0f;
    if (lam < 16.0f)
    {
        double L = exp(-(double) lam);
        double p = 1.0;
        int    k = 0;
        do
        {
            k++;
            p *= dict_rng_u01(r);
        } while (p > L && k < 256);
        return (float) (k - 1);
    }
    double v = (double) lam + sqrt((double) lam) * dict_rng_norm(r);
    return (v > 0.0) ? (float) floor(v + 0.5) : 0.0f;
}

static float *dict_load_fits_f32(const char *path, long *nx_out, long *ny_out)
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
    long   nx = naxes[0];
    long   ny = (naxis >= 2) ? naxes[1] : 1;
    size_t ne = (size_t) nx * (size_t) ny;
    float *b  = (float *) pywfs_aligned_calloc(ne, sizeof(float));
    if (b != NULL)
    {
        long fpix[4] = { 1, 1, 1, 1 };
        int  anynul  = 0;
        fits_read_pix(fp, TFLOAT, fpix, (LONGLONG) ne, NULL, b, &anynul, &status);
    }
    fits_close_file(fp, &status);
    if (status != 0)
    {
        free(b);
        return NULL;
    }
    if (nx_out) *nx_out = nx;
    if (ny_out) *ny_out = ny;
    return b;
}

static uint8_t *dict_load_fits_u8(const char *path, long *nx_out, long *ny_out)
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
    long     nx = naxes[0];
    long     ny = (naxis >= 2) ? naxes[1] : 1;
    size_t   ne = (size_t) nx * (size_t) ny;
    uint8_t *b  = (uint8_t *) calloc(ne, sizeof(uint8_t));
    if (b != NULL)
    {
        long fpix[4] = { 1, 1, 1, 1 };
        int  anynul  = 0;
        fits_read_pix(fp, TBYTE, fpix, (LONGLONG) ne, NULL, b, &anynul, &status);
    }
    fits_close_file(fp, &status);
    if (status != 0)
    {
        free(b);
        return NULL;
    }
    if (nx_out) *nx_out = nx;
    if (ny_out) *ny_out = ny;
    return b;
}

static int dict_save_fits_f32(const char *path, const float *src, long nx, long ny)
{
    char spec[FUNCTION_PARAMETER_STRMAXLEN + 128];
    snprintf(spec, sizeof(spec), "!%s", path);
    fitsfile *fp     = NULL;
    int       status = 0;
    long      naxes[2];
    int       naxis = (ny > 1) ? 2 : 1;
    naxes[0]        = nx;
    naxes[1]        = ny;
    if (fits_create_file(&fp, spec, &status) != 0) return -1;
    if (fits_create_img(fp, FLOAT_IMG, naxis, naxes, &status) != 0)
    {
        fits_close_file(fp, &status);
        return -1;
    }
    long fpix[2] = { 1, 1 };
    fits_write_pix(fp, TFLOAT, fpix, (LONGLONG) nx * (LONGLONG) ny, (void *) src, &status);
    fits_close_file(fp, &status);
    return (status == 0) ? 0 : -1;
}

/* Exact 64-byte GRIC binary feature header matching libgric gric_knn_open() */
static int dict_write_gric_features_bin(const char *path, const float *feat, uint64_t n, uint64_t d)
{
    FILE *fp = fopen(path, "wb");
    if (fp == NULL) return -1;
    struct __attribute__((packed))
    {
        char     magic[4];
        uint8_t  version;
        uint8_t  file_type;
        uint8_t  data_type;
        uint8_t  flags;
        uint16_t header_size;
        uint16_t ndim;
        uint32_t reserved;
        uint64_t num_elements;
        uint64_t data_bytes;
        uint64_t dims[4];
    } hdr;
    memset(&hdr, 0, sizeof(hdr));
    memcpy(hdr.magic, "GRIC", 4);
    hdr.version      = 1u;
    hdr.file_type    = 6u; /* GRIC_BIN_TYPE_DATASET / FEATURES */
    hdr.data_type    = 1u; /* FLOAT32 */
    hdr.flags        = 1u; /* ROW_MAJOR */
    hdr.header_size  = 64u;
    hdr.ndim         = 2u;
    hdr.reserved     = 1u;
    hdr.num_elements = n * d;
    hdr.data_bytes   = n * d * sizeof(float);
    hdr.dims[0]      = n;
    hdr.dims[1]      = d;
    hdr.dims[2]      = 0u;
    hdr.dims[3]      = 0u;

    int ok = (fwrite(&hdr, 1, sizeof(hdr), fp) == sizeof(hdr));
    if (ok)
    {
        ok = (fwrite(feat, sizeof(float), (size_t) (n * d), fp) == (size_t) (n * d));
    }
    fclose(fp);
    return ok ? 0 : -1;
}

static int cmp_f32_asc(const void *a, const void *b)
{
    float fa = *(const float *) a;
    float fb = *(const float *) b;
    return (fa < fb) ? -1 : ((fa > fb) ? 1 : 0);
}

/* ================================================================
 * 3.  ISLAND-AWARE 2x2 DOWNSAMPLE TABLE (fine [n_wf_f^2] -> coarse [n_pup_c])
 * ============================================================= */

typedef struct
{
    int   n_pup_c;
    int   max_k;
    int  *cnt; /* [n_pup_c] */
    int  *idx; /* [n_pup_c * max_k] */
    float *w;  /* [n_pup_c * max_k] */
} dict_ds_table_t;

static void dict_ds_init(dict_ds_table_t *ds,
                         const float     *pup_amp_f,
                         const uint8_t   *mask_f,
                         const uint8_t   *isl_f,
                         int              n_wf_f,
                         const uint8_t   *mask_c,
                         const uint8_t   *isl_c,
                         int              n_wf_c)
{
    int ratio = n_wf_f / n_wf_c;
    if (ratio < 1) ratio = 1;
    int max_k   = ratio * ratio;
    int n_pup_c = 0;
    for (int i = 0; i < n_wf_c * n_wf_c; i++)
    {
        if (mask_c[i] & 1u) n_pup_c++;
    }
    ds->n_pup_c = n_pup_c;
    ds->max_k   = max_k;
    ds->cnt     = (int *) calloc((size_t) n_pup_c, sizeof(int));
    ds->idx     = (int *) calloc((size_t) n_pup_c * (size_t) max_k, sizeof(int));
    ds->w       = (float *) calloc((size_t) n_pup_c * (size_t) max_k, sizeof(float));

    int pc = 0;
    for (int yc = 0; yc < n_wf_c; yc++)
    {
        for (int xc = 0; xc < n_wf_c; xc++)
        {
            int ic = yc * n_wf_c + xc;
            if (!(mask_c[ic] & 1u)) continue;
            uint8_t qc = isl_c[ic];
            int     n0 = 0;
            double  ws = 0.0;
            /* First pass: strictly same-island fine pixels */
            for (int dy = 0; dy < ratio; dy++)
            {
                int yf = yc * ratio + dy;
                if (yf >= n_wf_f) continue;
                for (int dx = 0; dx < ratio; dx++)
                {
                    int xf = xc * ratio + dx;
                    if (xf >= n_wf_f) continue;
                    int ifine = yf * n_wf_f + xf;
                    if ((mask_f[ifine] & 1u) && isl_f[ifine] == qc && pup_amp_f[ifine] > 0.0f)
                    {
                        ds->idx[(size_t) pc * (size_t) max_k + n0] = ifine;
                        ds->w[(size_t) pc * (size_t) max_k + n0]   = pup_amp_f[ifine];
                        ws += (double) pup_amp_f[ifine];
                        n0++;
                    }
                }
            }
            /* Fallback: any active fine pixel in the block */
            if (n0 == 0)
            {
                for (int dy = 0; dy < ratio; dy++)
                {
                    int yf = yc * ratio + dy;
                    if (yf >= n_wf_f) continue;
                    for (int dx = 0; dx < ratio; dx++)
                    {
                        int xf = xc * ratio + dx;
                        if (xf >= n_wf_f) continue;
                        int ifine = yf * n_wf_f + xf;
                        if ((mask_f[ifine] & 1u) && pup_amp_f[ifine] > 0.0f)
                        {
                            ds->idx[(size_t) pc * (size_t) max_k + n0] = ifine;
                            ds->w[(size_t) pc * (size_t) max_k + n0]   = pup_amp_f[ifine];
                            ws += (double) pup_amp_f[ifine];
                            n0++;
                        }
                    }
                }
            }
            if (n0 > 0)
            {
                float inv = (ws > 1e-12) ? (float) (1.0 / ws) : (1.0f / (float) n0);
                for (int j = 0; j < n0; j++)
                {
                    ds->w[(size_t) pc * (size_t) max_k + j] *= inv;
                }
            }
            ds->cnt[pc] = n0;
            pc++;
        }
    }
}

static void dict_ds_free(dict_ds_table_t *ds)
{
    free(ds->cnt);
    free(ds->idx);
    free(ds->w);
    memset(ds, 0, sizeof(*ds));
}

/* ================================================================
 * 4.  MAIN FPS COMPUTE FUNCTION
 * ============================================================= */

static MILK_HOT errno_t pyWFSdictcal_compute(const MILK_RUNNABLE *self)
{
    DEBUG_TRACE_FSTART();
    (void) self;

    struct timespec ts0, ts1;
    clock_gettime(CLOCK_MONOTONIC, &ts0);

    if (p_caldir[0] == '\0' || p_outdir[0] == '\0')
    {
        fprintf(stderr, "[pyWFSdictcal] ERROR: caldir and outdir are required\n");
        DEBUG_TRACE_FEXIT();
        return RETURN_FAILURE;
    }

    char path[FUNCTION_PARAMETER_STRMAXLEN + 128];
    long n_wf_f = 0, n_wf_fy = 0, n_fft = 0, n_ffty = 0, n_cam = 0, n_camy = 0;
    long n_wf_c = 0, n_wf_cy = 0;

    snprintf(path, sizeof(path), "%s/pup_amp_f.fits", p_caldir);
    float *pup_amp_f = dict_load_fits_f32(path, &n_wf_f, &n_wf_fy);
    snprintf(path, sizeof(path), "%s/pup_mask_f.fits", p_caldir);
    uint8_t *mask_f = dict_load_fits_u8(path, NULL, NULL);
    snprintf(path, sizeof(path), "%s/mfoc_re_f.fits", p_caldir);
    float *mfoc_re_f = dict_load_fits_f32(path, &n_fft, &n_ffty);
    snprintf(path, sizeof(path), "%s/mfoc_im_f.fits", p_caldir);
    float *mfoc_im_f = dict_load_fits_f32(path, NULL, NULL);
    snprintf(path, sizeof(path), "%s/pg_f.fits", p_caldir);
    float *pg_f = dict_load_fits_f32(path, &n_cam, &n_camy);
    snprintf(path, sizeof(path), "%s/pup_mask_c.fits", p_caldir);
    uint8_t *mask_c = dict_load_fits_u8(path, &n_wf_c, &n_wf_cy);

    if (!pup_amp_f || !mask_f || !mfoc_re_f || !mfoc_im_f || !pg_f || !mask_c ||
        n_wf_f != n_wf_fy || n_fft != n_ffty || n_cam != n_camy || n_wf_c != n_wf_cy ||
        n_fft <= 0 || n_cam <= 0 || (n_fft % n_cam) != 0)
    {
        fprintf(stderr, "[pyWFSdictcal] ERROR: invalid or incomplete caldir '%s'\n", p_caldir);
        free(pup_amp_f);
        free(mask_f);
        free(mfoc_re_f);
        free(mfoc_im_f);
        free(pg_f);
        free(mask_c);
        DEBUG_TRACE_FEXIT();
        return RETURN_FAILURE;
    }

    int osamp   = (int) (n_fft / n_cam);
    int bin_fac = (int) p_bin_fac;
    if (bin_fac < 1 || (n_cam % bin_fac) != 0)
    {
        fprintf(stderr, "[pyWFSdictcal] ERROR: N_cam=%ld not divisible by bin_fac=%d\n", n_cam,
                bin_fac);
        free(pup_amp_f);
        free(mask_f);
        free(mfoc_re_f);
        free(mfoc_im_f);
        free(pg_f);
        free(mask_c);
        DEBUG_TRACE_FEXIT();
        return RETURN_FAILURE;
    }
    int n_bin = (int) n_cam / bin_fac;
    int d_in  = n_bin * n_bin;

    /* Load full uint8 island IDs if available (supports up to 64 islands), else unpack legacy bitfield */
    snprintf(path, sizeof(path), "%s/island_id_f.fits", p_caldir);
    uint8_t *isl_f = dict_load_fits_u8(path, NULL, NULL);
    snprintf(path, sizeof(path), "%s/island_id_c.fits", p_caldir);
    uint8_t *isl_c = dict_load_fits_u8(path, NULL, NULL);
    if (isl_f == NULL)
    {
        isl_f = (uint8_t *) calloc((size_t) n_wf_f * (size_t) n_wf_f, sizeof(uint8_t));
        for (long i = 0; i < n_wf_f * n_wf_f; i++)
        {
            if (mask_f[i] & 1u)
            {
                uint8_t q = (uint8_t) ((mask_f[i] >> 2) & 7u);
                isl_f[i]  = (q > 0u) ? q : 1u;
            }
        }
    }
    if (isl_c == NULL)
    {
        isl_c = (uint8_t *) calloc((size_t) n_wf_c * (size_t) n_wf_c, sizeof(uint8_t));
        for (long i = 0; i < n_wf_c * n_wf_c; i++)
        {
            if (mask_c[i] & 1u)
            {
                uint8_t q = (uint8_t) ((mask_c[i] >> 2) & 7u);
                isl_c[i]  = (q > 0u) ? q : 1u;
            }
        }
    }

    /* Discover distinct active island IDs (arbitrary 1..64) */
    uint8_t isl_ids[PYWFS_DICT_MAX_ISLANDS];
    int     seen[256];
    memset(seen, 0, sizeof(seen));
    int n_isl = 0;
    for (long i = 0; i < n_wf_f * n_wf_f; i++)
    {
        if ((mask_f[i] & 1u) && isl_f[i] > 0u && !seen[isl_f[i]])
        {
            seen[isl_f[i]] = 1;
            if (n_isl < PYWFS_DICT_MAX_ISLANDS)
            {
                isl_ids[n_isl++] = isl_f[i];
            }
        }
    }
    if (n_isl == 0)
    {
        n_isl      = 1;
        isl_ids[0] = 1u;
    }

    int n_pet  = (n_isl > 1 && p_n_petals > 0) ? (int) p_n_petals : 0;
    int n_gust = (p_n_gusts > 0) ? (int) p_n_gusts : 0;
    if (n_pet == 0 && n_gust == 0) n_gust = 2000;
    int n_tot = n_pet + n_gust;

    int d_pca = (int) p_pca_dim;
    if (d_pca > d_in) d_pca = d_in;
    if (d_pca > n_tot) d_pca = n_tot;
    if (d_pca < 1) d_pca = 1;

    /* Initialize fast multithreaded AVX-512/FFTW3f PyWFS propagator */
    int nth = (int) p_ncpu;
    if (nth < 1) nth = 1;
    if (nth > PYWFS_FFT_MAX_THREADS) nth = PYWFS_FFT_MAX_THREADS;

    pywfs_fft_level_t lv;
    memset(&lv, 0, sizeof(lv));
    if (pywfs_level_init_ex(&lv, (int) n_fft, (int) n_cam, pup_amp_f, mask_f, mfoc_re_f, mfoc_im_f,
                            pg_f, NULL) != 0)
    {
        fprintf(stderr, "[pyWFSdictcal] ERROR: pywfs_level_init_ex failed\n");
        free(pup_amp_f);
        free(mask_f);
        free(mfoc_re_f);
        free(mfoc_im_f);
        free(pg_f);
        free(mask_c);
        free(isl_f);
        free(isl_c);
        DEBUG_TRACE_FEXIT();
        return RETURN_FAILURE;
    }
    lv.var_floor  = 0.25f;
    lv.var_wscale = 1.0f;
    lv.ep_use_chi = 0;

    pywfs_fft_pool_t pool;
    pywfs_pool_init(&pool, nth, -2);
    int nth_fft = (nth > lv.n_strips) ? lv.n_strips : nth;
    if (nth_fft < 1) nth_fft = 1;

    /* Island-aware 2x2 downsample table */
    dict_ds_table_t ds;
    dict_ds_init(&ds, pup_amp_f, mask_f, isl_f, (int) n_wf_f, mask_c, isl_c, (int) n_wf_c);
    int n_pup_c = ds.n_pup_c;

    printf("[pyWFSdictcal] caldir=%s N_fft=%ld N_cam=%ld osamp=%d islands=%d n_pup_c=%d "
           "frames=%d (%d petals + %d gusts) bin=%d->PCA-%d threads=%d\n",
           p_caldir, n_fft, n_cam, osamp, n_isl, n_pup_c, n_tot, n_pet, n_gust, bin_fac, d_pca,
           nth);

    /* Precompute von Karman PSD on ng x ng */
    int ng = (int) (2 * n_wf_f);
    if (ng < 64) ng = 64;
    double l0_pix = 0.8 * (double) n_wf_f;
    float *psd_rt = (float *) malloc((size_t) ng * (size_t) ng * sizeof(float));
    for (int ky = 0; ky < ng; ky++)
    {
        double fy = (ky <= ng / 2) ? ((double) ky / (double) ng) : ((double) (ky - ng) / (double) ng);
        for (int kx = 0; kx < ng; kx++)
        {
            double fx = (kx <= ng / 2) ? ((double) kx / (double) ng)
                                       : ((double) (kx - ng) / (double) ng);
            double f2 = fx * fx + fy * fy;
            psd_rt[(size_t) ky * (size_t) ng + (size_t) kx] =
                (ky == 0 && kx == 0) ? 0.0f
                                     : (float) pow(f2 + 1.0 / (l0_pix * l0_pix), -11.0 / 12.0);
        }
    }
    fftwf_complex *vk_in  = (fftwf_complex *) fftwf_malloc((size_t) ng * (size_t) ng * sizeof(fftwf_complex));
    fftwf_complex *vk_out = (fftwf_complex *) fftwf_malloc((size_t) ng * (size_t) ng * sizeof(fftwf_complex));
    fftwf_plan     vk_pln = fftwf_plan_dft_2d(ng, ng, vk_in, vk_out, FFTW_BACKWARD, FFTW_ESTIMATE);

    /* Allocate feature matrix [n_tot x d_in] and coarse phase bank [n_tot x n_pup_c] */
    float *X_feat     = (float *) pywfs_aligned_calloc((size_t) n_tot * (size_t) d_in, sizeof(float));
    float *phi_c_bank = (float *) pywfs_aligned_calloc((size_t) n_tot * (size_t) n_pup_c, sizeof(float));
    float *phi_2d     = (float *) calloc((size_t) n_wf_f * (size_t) n_wf_f, sizeof(float));
    float *i_cam      = (float *) pywfs_aligned_calloc((size_t) n_cam * (size_t) n_cam, sizeof(float));
    if (!X_feat || !phi_c_bank || !phi_2d || !i_cam)
    {
        fprintf(stderr, "[pyWFSdictcal] ERROR: OOM allocating dictionary buffers\n");
        goto fail_cleanup;
    }

    dict_rng_t rng;
    dict_rng_seed(&rng, p_seed);

    const int n_wf2 = (int) (n_wf_f * n_wf_f);
    const int n_pup = lv.n_pup;

    for (int f = 0; f < n_tot; f++)
    {
        int is_petal = (f < n_pet);

        /* 1. Synthesize von Karman phase screen on active pupil */
        for (int i = 0; i < ng * ng; i++)
        {
            float p      = psd_rt[i];
            vk_in[i][0]  = p * (float) dict_rng_norm(&rng);
            vk_in[i][1]  = p * (float) dict_rng_norm(&rng);
        }
        fftwf_execute(vk_pln);

        double m_sum = 0.0;
        for (int p = 0; p < n_pup; p++)
        {
            int   yx = lv.pup_yx[p];
            int   y  = yx / (int) n_wf_f;
            int   x  = yx % (int) n_wf_f;
            float v  = vk_out[(size_t) y * (size_t) ng + (size_t) x][0];
            lv.phi[p] = v;
            m_sum += (double) v;
        }
        double mean_v = m_sum / (double) (n_pup > 0 ? n_pup : 1);
        double var_v  = 0.0;
        for (int p = 0; p < n_pup; p++)
        {
            double d  = (double) lv.phi[p] - mean_v;
            lv.phi[p] = (float) d;
            var_v += d * d;
        }
        double sd = sqrt(var_v / (double) (n_pup > 0 ? n_pup : 1));
        double tgt_rms =
            is_petal ? dict_rng_uniform(&rng, 0.05, 0.65)
                     : dict_rng_uniform(&rng, p_gust_lo_rad, p_gust_hi_rad);
        float sc = (sd > 1e-12) ? (float) (tgt_rms / sd) : 0.0f;

        memset(phi_2d, 0, (size_t) n_wf2 * sizeof(float));
        if (is_petal)
        {
            float isl_off[256];
            memset(isl_off, 0, sizeof(isl_off));
            /* Keep reference island isl_ids[0] at 0; randomize all other islands in [-max, +max] */
            for (int k = 1; k < n_isl; k++)
            {
                isl_off[isl_ids[k]] = (float) dict_rng_uniform(&rng, -p_petal_max_rad, p_petal_max_rad);
            }
            double pmean = 0.0;
            for (int p = 0; p < n_pup; p++)
            {
                int   yx  = lv.pup_yx[p];
                float val = lv.phi[p] * sc + isl_off[isl_f[yx]];
                lv.phi[p] = val;
                pmean += (double) val;
            }
            float pm = (float) (pmean / (double) (n_pup > 0 ? n_pup : 1));
            for (int p = 0; p < n_pup; p++)
            {
                lv.phi[p] -= pm;
                phi_2d[lv.pup_yx[p]] = lv.phi[p];
            }
        }
        else
        {
            for (int p = 0; p < n_pup; p++)
            {
                lv.phi[p] *= sc;
                phi_2d[lv.pup_yx[p]] = lv.phi[p];
            }
        }

        /* 2. Island-aware 2x2 downsample to coarse phase target */
        float *pc_dst = phi_c_bank + (size_t) f * (size_t) n_pup_c;
        for (int pc = 0; pc < n_pup_c; pc++)
        {
            int         nk   = ds.cnt[pc];
            const int  *idxs = ds.idx + (size_t) pc * (size_t) ds.max_k;
            const float *ws  = ds.w + (size_t) pc * (size_t) ds.max_k;
            float       acc  = 0.0f;
            for (int j = 0; j < nk; j++) acc += ws[j] * phi_2d[idxs[j]];
            pc_dst[pc] = acc;
        }

        /* 3. Multithreaded AVX-512/FFTW3f PyWFS forward propagation -> i_cam */
        pywfs_level_build_ep(&lv);
        pywfs_level_run_prop(&pool, nth_fft, &lv, 0, 1.0f, 0.0f, 0.25f, 0.25f, NULL, NULL);
        pywfs_level_unpack_ihat_2d(&lv, i_cam);

        const size_t npix    = (size_t) n_cam * (size_t) n_cam;
        const int    do_shot = (p_flux > 0.0 && p_flux < 1e9);
        if (do_shot)
        {
            double fsum = 0.0;
            for (size_t i = 0; i < npix; i++)
            {
                if (i_cam[i] > 0.0f) fsum += (double) i_cam[i];
            }
            float fscale = (fsum > 1e-12) ? (float) (p_flux / fsum) : 1.0f;
            for (size_t i = 0; i < npix; i++)
            {
                float v = (i_cam[i] > 0.0f) ? (i_cam[i] * fscale) : 0.0f;
                v       = dict_rng_poisson(&rng, v);
                if (p_ron > 0.0) v += (float) (p_ron * dict_rng_norm(&rng));
                i_cam[i] = v;
            }
        }
        else
        {
            for (size_t i = 0; i < npix; i++)
            {
                if (i_cam[i] < 0.0f) i_cam[i] = 0.0f;
            }
        }

        /* 4. Bin bin_fac x bin_fac (signed sum, clamp after binning) + flux-normalize + Hellinger */
        float *fdst = X_feat + (size_t) f * (size_t) d_in;
        double bsum = 0.0;
        for (int by = 0; by < n_bin; by++)
        {
            for (int bx = 0; bx < n_bin; bx++)
            {
                float s = 0.0f;
                for (int dy = 0; dy < bin_fac; dy++)
                {
                    const float *row = i_cam + (size_t) (by * bin_fac + dy) * (size_t) n_cam +
                                       (size_t) (bx * bin_fac);
                    for (int dx = 0; dx < bin_fac; dx++) s += row[dx];
                }
                if (s < 0.0f) s = 0.0f;
                fdst[by * n_bin + bx] = s;
                bsum += (double) s;
            }
        }
        float inv_b = (bsum > 1e-12) ? (float) (1.0 / bsum) : 0.0f;
        for (int i = 0; i < d_in; i++)
        {
            float v = fdst[i] * inv_b;
            fdst[i] = (v > 0.0f) ? sqrtf(v) : 0.0f;
        }
    }

    /* 5. PCA compression via OpenBLAS cblas_ssyrk + LAPACKE_ssyevd */
    float *pca_mean = (float *) pywfs_aligned_calloc((size_t) d_in, sizeof(float));
    float *cov      = (float *) pywfs_aligned_calloc((size_t) d_in * (size_t) d_in, sizeof(float));
    float *evals    = (float *) calloc((size_t) d_in, sizeof(float));
    float *pca_mat  = (float *) pywfs_aligned_calloc((size_t) d_pca * (size_t) d_in, sizeof(float));
    float *F_pca    = (float *) pywfs_aligned_calloc((size_t) n_tot * (size_t) d_pca, sizeof(float));
    if (!pca_mean || !cov || !evals || !pca_mat || !F_pca)
    {
        fprintf(stderr, "[pyWFSdictcal] ERROR: OOM allocating PCA buffers\n");
        free(pca_mean);
        free(cov);
        free(evals);
        free(pca_mat);
        free(F_pca);
        goto fail_cleanup;
    }

    for (int f = 0; f < n_tot; f++)
    {
        const float *row = X_feat + (size_t) f * (size_t) d_in;
        for (int c = 0; c < d_in; c++) pca_mean[c] += row[c];
    }
    float inv_n = 1.0f / (float) n_tot;
    for (int c = 0; c < d_in; c++) pca_mean[c] *= inv_n;
    for (int f = 0; f < n_tot; f++)
    {
        float *row = X_feat + (size_t) f * (size_t) d_in;
        for (int c = 0; c < d_in; c++) row[c] -= pca_mean[c];
    }

    cblas_ssyrk(CblasRowMajor, CblasUpper, CblasTrans, d_in, n_tot, inv_n, X_feat, d_in, 0.0f, cov,
                d_in);
    lapack_int info = LAPACKE_ssyevd(LAPACK_ROW_MAJOR, 'V', 'U', (lapack_int) d_in, cov,
                                     (lapack_int) d_in, evals);
    if (info != 0)
    {
        fprintf(stderr, "[pyWFSdictcal] ERROR: LAPACKE_ssyevd failed (info=%d)\n", (int) info);
        free(pca_mean);
        free(cov);
        free(evals);
        free(pca_mat);
        free(F_pca);
        goto fail_cleanup;
    }

    double tot_var = 0.0, top_var = 0.0;
    for (int i = 0; i < d_in; i++)
    {
        if (evals[i] > 0.0f) tot_var += (double) evals[i];
    }
    /* LAPACKE_ssyevd sorts eigenvalues ascending; eigenvectors are columns of cov */
    for (int k = 0; k < d_pca; k++)
    {
        int col = d_in - 1 - k;
        if (evals[col] > 0.0f) top_var += (double) evals[col];
        float *dst = pca_mat + (size_t) k * (size_t) d_in;
        for (int r = 0; r < d_in; r++)
        {
            dst[r] = cov[(size_t) r * (size_t) d_in + (size_t) col];
        }
    }
    double var_exp = (tot_var > 1e-20) ? (top_var / tot_var) : 1.0;

    cblas_sgemm(CblasRowMajor, CblasNoTrans, CblasTrans, n_tot, d_pca, d_in, 1.0f, X_feat, d_in,
                pca_mat, d_in, 0.0f, F_pca, d_pca);

    /* 6. Export FITS bundle + features.bin + direct in-process libgric Pass-1 clusterdat/ */
    if (pywfs_cal_mkdir_p(p_outdir) != 0)
    {
        fprintf(stderr, "[pyWFSdictcal] ERROR: cannot create outdir '%s'\n", p_outdir);
        free(pca_mean);
        free(cov);
        free(evals);
        free(pca_mat);
        free(F_pca);
        goto fail_cleanup;
    }

    int err = 0;
    snprintf(path, sizeof(path), "%s/dict_pca_mean.fits", p_outdir);
    err |= dict_save_fits_f32(path, pca_mean, d_in, 1);
    snprintf(path, sizeof(path), "%s/dict_pca_mat.fits", p_outdir);
    err |= dict_save_fits_f32(path, pca_mat, d_in, d_pca);
    snprintf(path, sizeof(path), "%s/dict_feat.fits", p_outdir);
    err |= dict_save_fits_f32(path, F_pca, d_pca, n_tot);
    snprintf(path, sizeof(path), "%s/dict_phi_c.fits", p_outdir);
    err |= dict_save_fits_f32(path, phi_c_bank, n_pup_c, n_tot);
    snprintf(path, sizeof(path), "%s/features.bin", p_outdir);
    err |= dict_write_gric_features_bin(path, F_pca, (uint64_t) n_tot, (uint64_t) d_pca);

    int    gric_ncl     = 0;
    int    gric_att     = 0;
    double gric_rlim    = p_rlim;
    int    gric_ran     = 0;
#ifdef PYWFS_HAVE_GRIC
    {
        /* Auto rlim from 20th percentile pairwise distance on 512 sampled entries */
        if (gric_rlim <= 0.0)
        {
            int    ns   = (n_tot < 512) ? n_tot : 512;
            size_t npai = (size_t) ns * (size_t) (ns - 1) / 2u;
            int   *sidx = (int *) malloc((size_t) ns * sizeof(int));
            float *pd   = (float *) malloc((npai > 0 ? npai : 1u) * sizeof(float));
            for (int i = 0; i < ns; i++) sidx[i] = (int) (((int64_t) i * n_tot) / ns);
            size_t k = 0;
            for (int i = 0; i < ns; i++)
            {
                const float *ai = F_pca + (size_t) sidx[i] * (size_t) d_pca;
                for (int j = i + 1; j < ns; j++)
                {
                    const float *aj = F_pca + (size_t) sidx[j] * (size_t) d_pca;
                    float        s2 = 0.0f;
                    for (int c = 0; c < d_pca; c++)
                    {
                        float d = ai[c] - aj[c];
                        s2 += d * d;
                    }
                    pd[k++] = sqrtf(s2);
                }
            }
            if (k > 0)
            {
                qsort(pd, k, sizeof(float), cmp_f32_asc);
                gric_rlim = (double) pd[(size_t) (0.20 * (double) (k - 1))];
            }
            if (gric_rlim < 1e-4) gric_rlim = 0.25;
            free(sidx);
            free(pd);
        }

        char cldir[FUNCTION_PARAMETER_STRMAXLEN + 64];
        snprintf(cldir, sizeof(cldir), "%s/clusterdat", p_outdir);
        (void) pywfs_cal_mkdir_p(cldir);

        int64_t *cids = (int64_t *) malloc((size_t) n_tot * sizeof(int64_t));
        for (int att = 0; att < 6; att++)
        {
            gric_att = att + 1;
            gric_cluster_config_t gcfg;
            gric_cluster_config_default(&gcfg);
            gcfg.rlim       = gric_rlim;
            gcfg.maxnbclust = (int) p_maxcl;
            gcfg.maxnbfr    = (long) n_tot;
            gcfg.ncpu       = nth;

            gric_cluster_t *gctx = gric_cluster_create(&gcfg, (size_t) d_pca);
            if (gctx == NULL) break;
            gric_status_t st = gric_cluster_feed_batch_f32(gctx, F_pca, (size_t) n_tot, cids);
            gric_cluster_stats_t gst;
            memset(&gst, 0, sizeof(gst));
            (void) gric_cluster_get_stats(gctx, &gst);
            gric_ncl = (int) gric_cluster_get_num_clusters(gctx);

            if ((st == GRIC_SUCCESS && gst.total_frames_processed >= (uint64_t) n_tot) || att == 5)
            {
                if (gric_cluster_save_results(gctx, cldir) == GRIC_SUCCESS)
                {
                    gric_ran = 1;
                }
                gric_cluster_destroy(gctx);
                break;
            }
            gric_cluster_destroy(gctx);
            gric_rlim *= 1.35;
        }
        free(cids);
    }
#endif

    clock_gettime(CLOCK_MONOTONIC, &ts1);
    double dt_s = (double) (ts1.tv_sec - ts0.tv_sec) + 1e-9 * (double) (ts1.tv_nsec - ts0.tv_nsec);

    const int is_noiseless = !(p_flux > 0.0 && p_flux < 1e9);

    snprintf(path, sizeof(path), "%s/dict_meta.json", p_outdir);
    FILE *mfp = fopen(path, "w");
    if (mfp != NULL)
    {
        fprintf(mfp,
                "{\n"
                "  \"unit\": \"cacao-fpsexec-pywfsdictcal\",\n"
                "  \"caldir\": \"%s\",\n"
                "  \"n_dict\": %d,\n"
                "  \"n_petals\": %d,\n"
                "  \"n_gusts\": %d,\n"
                "  \"n_fft\": %ld,\n"
                "  \"n_cam\": %ld,\n"
                "  \"osamp\": %d,\n"
                "  \"bin_fac\": %d,\n"
                "  \"d_in\": %d,\n"
                "  \"d_pca\": %d,\n"
                "  \"pca_var_explained\": %.5f,\n"
                "  \"n_pup_c\": %d,\n"
                "  \"n_islands\": %d,\n"
                "  \"noiseless\": %s,\n"
                "  \"flux\": %.1f,\n"
                "  \"ron\": %.3f,\n"
                "  \"gric_cluster\": {\"ran\": %s, \"rlim\": %.6f, \"clusters\": %d, \"attempts\": %d},\n"
                "  \"build_sec\": %.3f\n"
                "}\n",
                p_caldir, n_tot, n_pet, n_gust, n_fft, n_cam, osamp, bin_fac, d_in, d_pca, var_exp,
                n_pup_c, n_isl, is_noiseless ? "true" : "false", p_flux, p_ron,
                gric_ran ? "true" : "false", gric_rlim, gric_ncl, gric_att, dt_s);
        fclose(mfp);
    }

    o_n_dict      = (uint32_t) n_tot;
    o_d_pca       = (uint32_t) d_pca;
    o_n_islands   = (uint32_t) n_isl;
    o_n_clusters  = (uint32_t) gric_ncl;
    o_pca_var_exp = (float) var_exp;
    o_build_sec   = (float) dt_s;
    if (dcfpsptr != NULL)
    {
        fpsresync_modvar_to_fps(dcfpsptr, dcfpsbindings, dcfpsnbindings);
    }

    printf("[pyWFSdictcal] Built in %.2fs: N=%d, PCA-%d (var=%.1f%%), GRIC clusters=%d (rlim=%.4f) -> %s\n",
           dt_s, n_tot, d_pca, 100.0 * var_exp, gric_ncl, gric_rlim, p_outdir);

    free(pca_mean);
    free(cov);
    free(evals);
    free(pca_mat);
    free(F_pca);
    free(X_feat);
    free(phi_c_bank);
    free(phi_2d);
    free(i_cam);
    fftwf_destroy_plan(vk_pln);
    fftwf_free(vk_in);
    fftwf_free(vk_out);
    free(psd_rt);
    dict_ds_free(&ds);
    pywfs_pool_free(&pool);
    pywfs_level_free(&lv);
    free(pup_amp_f);
    free(mask_f);
    free(mfoc_re_f);
    free(mfoc_im_f);
    free(pg_f);
    free(mask_c);
    free(isl_f);
    free(isl_c);

    DEBUG_TRACE_FEXIT();
    return (err == 0) ? RETURN_SUCCESS : RETURN_FAILURE;

fail_cleanup:
    free(X_feat);
    free(phi_c_bank);
    free(phi_2d);
    free(i_cam);
    fftwf_destroy_plan(vk_pln);
    fftwf_free(vk_in);
    fftwf_free(vk_out);
    free(psd_rt);
    dict_ds_free(&ds);
    pywfs_pool_free(&pool);
    pywfs_level_free(&lv);
    free(pup_amp_f);
    free(mask_f);
    free(mfoc_re_f);
    free(mfoc_im_f);
    free(pg_f);
    free(mask_c);
    free(isl_f);
    free(isl_c);
    DEBUG_TRACE_FEXIT();
    return RETURN_FAILURE;
}

const MILK_RUNNABLE runnable_pyramidWFStools_pyWFSdictcal = {
    .kind = MILK_RUNNABLE_FPS,
    .app  = { .fps_name         = "pyWFSdictcal",
              .cmdkey           = "pyWFSdictcal",
              .description      = "Pure-C GRIC k-NN shock/petal warm-start dictionary builder",
              .description_long = "Pupil-agnostic C17/AVX-512/LAPACKE/libgric dictionary builder "
                                  "for cacao-fpsexec-pywfsfft. Synthesizes arbitrary multi-island "
                                  "petal + von Karman seeing-gust frames, computes Hellinger PCA "
                                  "descriptors, and builds an in-process libgric k-NN index." },
    .srcfile = __FILE__,
    MILK_PARAMS_REF(pyWFSdictcal),
    .compute = pyWFSdictcal_compute,
};
EXPORT_FPSEXEC(cacao, "pywfsdictcal", runnable_pyramidWFStools_pyWFSdictcal);
