// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    dmpsf_io.h
 * @brief   Self-contained CFITSIO + JSON I/O for telemetry datasets and calibration bundles
 *
 * Implements:
 *   - Synchronized telemetry loading (dm_cube.fits, psf_cube.fits, optional psf_var.fits,
 *     dark.fits, frame_meta.fits).
 *   - Calibration bundle save with atomic staging rename and non-destructive pass history
 *     archival (history/pass_NNNN/ + refine_history.json).
 *   - Calibration bundle load for warm-start / multi-session iterative refinement (.incaldir).
 */

#ifndef DMPSF_IO_H
#define DMPSF_IO_H

#include <errno.h>
#include <fitsio.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include "dmpsf_types.h"
#include "dmpsf_physics.h"
#include "dmpsf_mft.h"

#ifdef __cplusplus
extern "C" {
#endif

#define DMPSF_META_COLS  12
#define DMPSF_MAX_SESS   16
#define DMPSF_PATH_MAX   1024

/**
 * @brief Per-frame probe metadata (populated from frame_meta.fits or auto-classified).
 */
typedef struct
{
    int32_t probe_type;   /* dmpsf_probe_type_t */
    double  fx;           /* Sine spatial frequency X [cyc/act] or TT gx */
    double  fy;           /* Sine spatial frequency Y [cyc/act] or TT gy */
    double  phase_rad;    /* Sine phase [rad] */
    double  amp;          /* Probe amplitude [cmd units] */
    double  t_dm_s;       /* DM write timestamp [s] */
    double  t_psf_s;      /* PSF acquire timestamp [s] */
    double  frame_flux;   /* Measured total flux */
    double  settle_rms;   /* Frame-to-frame settle delta RMS */
    int32_t sat_flag;     /* Non-zero if saturation warning triggered */
} dmpsf_frame_meta_t;

/**
 * @brief Synchronized DM + PSF telemetry dataset for a single acquisition session.
 */
typedef struct
{
    char                dir[DMPSF_PATH_MAX];
    uint32_t            dmx;
    uint32_t            dmy;
    uint32_t            camx;
    uint32_t            camy;
    uint32_t            nframes;
    float              *dm_cube;   /* [nframes * dmy * dmx] */
    float              *psf_cube;  /* [nframes * camy * camx] */
    float              *psf_var;   /* [nframes * camy * camx] or NULL */
    dmpsf_frame_meta_t *meta;      /* [nframes] */
    int32_t             has_meta_file;
} dmpsf_tlm_t;

/**
 * @brief Calibration bundle summary & QA statistics persisted in cal_meta.json.
 */
typedef struct
{
    uint32_t pass_id;
    double   nrmse;
    double   speckle_rms_px;
    double   gamma_dc;
    double   gamma_peak;
    double   gamma_tt_check;
    double   if_cx;
    double   if_cy;
    double   if_fwhm;
    double   M_err[4];
    double   s0_err[2];
    double   med_gain_err;
    uint32_t n_illum;
    uint32_t n_dead;
    uint32_t n_anom;
    uint32_t n_tlm_dirs;
    char     tlm_dirs[DMPSF_MAX_SESS][DMPSF_PATH_MAX];
} dmpsf_cal_stats_t;

/* ================================================================
 * 1.  Filesystem & FITS Helpers
 * ============================================================= */

static inline int dmpsf_mkdir_p(const char *path)
{
    char        resolved[DMPSF_PATH_MAX];
    struct stat lst;
    if (lstat(path, &lst) == 0 && S_ISLNK(lst.st_mode))
    {
        ssize_t rlen = readlink(path, resolved, sizeof(resolved) - 1u);
        if (rlen > 0)
        {
            resolved[rlen] = '\0';
            return dmpsf_mkdir_p(resolved);
        }
    }

    char   tmp[DMPSF_PATH_MAX];
    size_t len = strlen(path);
    if (len == 0 || len >= sizeof(tmp))
    {
        return -1;
    }
    memcpy(tmp, path, len + 1);
    if (tmp[len - 1] == '/' && len > 1)
    {
        tmp[len - 1] = '\0';
    }
    for (char *p = tmp + 1; *p; p++)
    {
        if (*p == '/')
        {
            *p = '\0';
            if (mkdir(tmp, 0755) != 0 && errno != EEXIST)
            {
                return -1;
            }
            *p = '/';
        }
    }
    if (mkdir(tmp, 0755) != 0 && errno != EEXIST)
    {
        return -1;
    }
    return 0;
}

static inline int dmpsf_file_exists(const char *path)
{
    struct stat st;
    return (stat(path, &st) == 0 && S_ISREG(st.st_mode)) ? 1 : 0;
}

static inline int dmpsf_fits_read_f32(
    const char *path,
    float     **out_data,
    int        *out_naxis,
    long        out_naxes[3])
{
    fitsfile *fptr   = NULL;
    int       status = 0;
    int       naxis  = 0;
    long      naxes[3] = { 1, 1, 1 };

    if (fits_open_file(&fptr, path, READONLY, &status) != 0)
    {
        return -1;
    }
    if (fits_get_img_dim(fptr, &naxis, &status) != 0 || naxis < 1 || naxis > 3)
    {
        fits_close_file(fptr, &status);
        return -2;
    }
    if (fits_get_img_size(fptr, naxis, naxes, &status) != 0)
    {
        fits_close_file(fptr, &status);
        return -3;
    }
    const size_t nelem = (size_t) naxes[0] * (size_t) naxes[1] * (size_t) naxes[2];
    float       *buf   = (float *) calloc(nelem > 0 ? nelem : 1, sizeof(float));
    if (!buf)
    {
        fits_close_file(fptr, &status);
        return -4;
    }
    long fpixel[3] = { 1, 1, 1 };
    int  anynul    = 0;
    if (fits_read_pix(fptr, TFLOAT, fpixel, (LONGLONG) nelem, NULL, buf, &anynul, &status) != 0)
    {
        free(buf);
        fits_close_file(fptr, &status);
        return -5;
    }
    fits_close_file(fptr, &status);

    *out_data    = buf;
    *out_naxis   = naxis;
    out_naxes[0] = naxes[0];
    out_naxes[1] = naxes[1];
    out_naxes[2] = naxes[2];
    return 0;
}

static inline int dmpsf_fits_read_f64(
    const char *path,
    double    **out_data,
    int        *out_naxis,
    long        out_naxes[3])
{
    fitsfile *fptr   = NULL;
    int       status = 0;
    int       naxis  = 0;
    long      naxes[3] = { 1, 1, 1 };

    if (fits_open_file(&fptr, path, READONLY, &status) != 0)
    {
        return -1;
    }
    if (fits_get_img_dim(fptr, &naxis, &status) != 0 || naxis < 1 || naxis > 3)
    {
        fits_close_file(fptr, &status);
        return -2;
    }
    if (fits_get_img_size(fptr, naxis, naxes, &status) != 0)
    {
        fits_close_file(fptr, &status);
        return -3;
    }
    const size_t nelem = (size_t) naxes[0] * (size_t) naxes[1] * (size_t) naxes[2];
    double      *buf   = (double *) calloc(nelem > 0 ? nelem : 1, sizeof(double));
    if (!buf)
    {
        fits_close_file(fptr, &status);
        return -4;
    }
    long fpixel[3] = { 1, 1, 1 };
    int  anynul    = 0;
    if (fits_read_pix(fptr, TDOUBLE, fpixel, (LONGLONG) nelem, NULL, buf, &anynul, &status) != 0)
    {
        free(buf);
        fits_close_file(fptr, &status);
        return -5;
    }
    fits_close_file(fptr, &status);

    *out_data    = buf;
    *out_naxis   = naxis;
    out_naxes[0] = naxes[0];
    out_naxes[1] = naxes[1];
    out_naxes[2] = naxes[2];
    return 0;
}

static inline int dmpsf_fits_read_u8(
    const char *path,
    uint8_t   **out_data,
    int        *out_naxis,
    long        out_naxes[3])
{
    fitsfile *fptr   = NULL;
    int       status = 0;
    int       naxis  = 0;
    long      naxes[3] = { 1, 1, 1 };

    if (fits_open_file(&fptr, path, READONLY, &status) != 0)
    {
        return -1;
    }
    if (fits_get_img_dim(fptr, &naxis, &status) != 0 || naxis < 1 || naxis > 3)
    {
        fits_close_file(fptr, &status);
        return -2;
    }
    if (fits_get_img_size(fptr, naxis, naxes, &status) != 0)
    {
        fits_close_file(fptr, &status);
        return -3;
    }
    const size_t nelem = (size_t) naxes[0] * (size_t) naxes[1] * (size_t) naxes[2];
    uint8_t     *buf   = (uint8_t *) calloc(nelem > 0 ? nelem : 1, sizeof(uint8_t));
    if (!buf)
    {
        fits_close_file(fptr, &status);
        return -4;
    }
    long fpixel[3] = { 1, 1, 1 };
    int  anynul    = 0;
    if (fits_read_pix(fptr, TBYTE, fpixel, (LONGLONG) nelem, NULL, buf, &anynul, &status) != 0)
    {
        free(buf);
        fits_close_file(fptr, &status);
        return -5;
    }
    fits_close_file(fptr, &status);

    *out_data    = buf;
    *out_naxis   = naxis;
    out_naxes[0] = naxes[0];
    out_naxes[1] = naxes[1];
    out_naxes[2] = naxes[2];
    return 0;
}

static inline int dmpsf_fits_write_f32(
    const char  *path,
    const float *data,
    int          naxis,
    const long  *naxes)
{
    char      opath[DMPSF_PATH_MAX + 4];
    fitsfile *fptr   = NULL;
    int       status = 0;
    snprintf(opath, sizeof(opath), "!%s", path);
    if (fits_create_file(&fptr, opath, &status) != 0)
    {
        return -1;
    }
    if (fits_create_img(fptr, FLOAT_IMG, naxis, (long *) naxes, &status) != 0)
    {
        fits_close_file(fptr, &status);
        return -2;
    }
    size_t nelem = 1;
    for (int i = 0; i < naxis; i++)
    {
        nelem *= (size_t) naxes[i];
    }
    long fpixel[3] = { 1, 1, 1 };
    if (fits_write_pix(fptr, TFLOAT, fpixel, (LONGLONG) nelem, (void *) data, &status) != 0)
    {
        fits_close_file(fptr, &status);
        return -3;
    }
    fits_close_file(fptr, &status);
    return (status == 0) ? 0 : -4;
}

static inline int dmpsf_fits_write_f64(
    const char   *path,
    const double *data,
    int           naxis,
    const long   *naxes)
{
    char      opath[DMPSF_PATH_MAX + 4];
    fitsfile *fptr   = NULL;
    int       status = 0;
    snprintf(opath, sizeof(opath), "!%s", path);
    if (fits_create_file(&fptr, opath, &status) != 0)
    {
        return -1;
    }
    if (fits_create_img(fptr, DOUBLE_IMG, naxis, (long *) naxes, &status) != 0)
    {
        fits_close_file(fptr, &status);
        return -2;
    }
    size_t nelem = 1;
    for (int i = 0; i < naxis; i++)
    {
        nelem *= (size_t) naxes[i];
    }
    long fpixel[3] = { 1, 1, 1 };
    if (fits_write_pix(fptr, TDOUBLE, fpixel, (LONGLONG) nelem, (void *) data, &status) != 0)
    {
        fits_close_file(fptr, &status);
        return -3;
    }
    fits_close_file(fptr, &status);
    return (status == 0) ? 0 : -4;
}

static inline int dmpsf_fits_write_u8(
    const char    *path,
    const uint8_t *data,
    int            naxis,
    const long    *naxes)
{
    char      opath[DMPSF_PATH_MAX + 4];
    fitsfile *fptr   = NULL;
    int       status = 0;
    snprintf(opath, sizeof(opath), "!%s", path);
    if (fits_create_file(&fptr, opath, &status) != 0)
    {
        return -1;
    }
    if (fits_create_img(fptr, BYTE_IMG, naxis, (long *) naxes, &status) != 0)
    {
        fits_close_file(fptr, &status);
        return -2;
    }
    size_t nelem = 1;
    for (int i = 0; i < naxis; i++)
    {
        nelem *= (size_t) naxes[i];
    }
    long fpixel[3] = { 1, 1, 1 };
    if (fits_write_pix(fptr, TBYTE, fpixel, (LONGLONG) nelem, (void *) data, &status) != 0)
    {
        fits_close_file(fptr, &status);
        return -3;
    }
    fits_close_file(fptr, &status);
    return (status == 0) ? 0 : -4;
}

/* ================================================================
 * 2.  Telemetry Loading & Cleanup
 * ============================================================= */

static inline void dmpsf_tlm_free(dmpsf_tlm_t *t)
{
    if (!t)
    {
        return;
    }
    free(t->dm_cube);
    free(t->psf_cube);
    free(t->psf_var);
    free(t->meta);
    memset(t, 0, sizeof(*t));
}

static inline int dmpsf_tlm_load_dir(const char *dir, dmpsf_tlm_t *t)
{
    memset(t, 0, sizeof(*t));
    snprintf(t->dir, sizeof(t->dir), "%s", dir);

    char p_dm[DMPSF_PATH_MAX];
    char p_psf[DMPSF_PATH_MAX];
    char p_var[DMPSF_PATH_MAX];
    char p_dark[DMPSF_PATH_MAX];
    char p_meta[DMPSF_PATH_MAX];
    snprintf(p_dm, sizeof(p_dm), "%s/dm_cube.fits", dir);
    snprintf(p_psf, sizeof(p_psf), "%s/psf_cube.fits", dir);
    snprintf(p_var, sizeof(p_var), "%s/psf_var.fits", dir);
    snprintf(p_dark, sizeof(p_dark), "%s/dark.fits", dir);
    snprintf(p_meta, sizeof(p_meta), "%s/frame_meta.fits", dir);

    int  naxis_dm = 0, naxis_psf = 0;
    long dm_ax[3] = { 1, 1, 1 }, psf_ax[3] = { 1, 1, 1 };
    if (dmpsf_fits_read_f32(p_dm, &t->dm_cube, &naxis_dm, dm_ax) != 0)
    {
        fprintf(stderr, "[DMpsfCalib] ERROR: failed to read %s\n", p_dm);
        return -1;
    }
    if (dmpsf_fits_read_f32(p_psf, &t->psf_cube, &naxis_psf, psf_ax) != 0)
    {
        fprintf(stderr, "[DMpsfCalib] ERROR: failed to read %s\n", p_psf);
        dmpsf_tlm_free(t);
        return -2;
    }
    if (naxis_dm < 2 || naxis_psf < 2 || dm_ax[2] != psf_ax[2] || dm_ax[2] < 2)
    {
        fprintf(stderr, "[DMpsfCalib] ERROR: incompatible cube shapes dm=[%ld,%ld,%ld] psf=[%ld,%ld,%ld]\n",
                dm_ax[0], dm_ax[1], dm_ax[2], psf_ax[0], psf_ax[1], psf_ax[2]);
        dmpsf_tlm_free(t);
        return -3;
    }

    t->dmx     = (uint32_t) dm_ax[0];
    t->dmy     = (uint32_t) dm_ax[1];
    t->camx    = (uint32_t) psf_ax[0];
    t->camy    = (uint32_t) psf_ax[1];
    t->nframes = (uint32_t) dm_ax[2];

    /* Optional dark subtraction */
    if (dmpsf_file_exists(p_dark))
    {
        float *dark = NULL;
        int    nd   = 0;
        long   dax[3] = { 1, 1, 1 };
        if (dmpsf_fits_read_f32(p_dark, &dark, &nd, dax) == 0 &&
            dax[0] == (long) t->camx && dax[1] == (long) t->camy)
        {
            const size_t npix_c = (size_t) t->camx * (size_t) t->camy;
            for (uint32_t k = 0; k < t->nframes; k++)
            {
                float *fr = t->psf_cube + (size_t) k * npix_c;
                for (size_t i = 0; i < npix_c; i++)
                {
                    fr[i] -= dark[i];
                }
            }
        }
        free(dark);
    }

    /* Optional variance cube */
    if (dmpsf_file_exists(p_var))
    {
        int  nv = 0;
        long vax[3] = { 1, 1, 1 };
        if (dmpsf_fits_read_f32(p_var, &t->psf_var, &nv, vax) != 0 ||
            vax[0] != (long) t->camx || vax[1] != (long) t->camy || vax[2] != (long) t->nframes)
        {
            free(t->psf_var);
            t->psf_var = NULL;
        }
    }

    /* Optional frame_meta.fits [DMPSF_META_COLS, nframes] float64 */
    t->meta = (dmpsf_frame_meta_t *) calloc(t->nframes, sizeof(dmpsf_frame_meta_t));
    if (!t->meta)
    {
        dmpsf_tlm_free(t);
        return -4;
    }
    if (dmpsf_file_exists(p_meta))
    {
        double *mbuf = NULL;
        int     nm   = 0;
        long    maxs[3] = { 1, 1, 1 };
        if (dmpsf_fits_read_f64(p_meta, &mbuf, &nm, maxs) == 0 &&
            nm == 2 && maxs[0] >= 10 && maxs[1] == (long) t->nframes)
        {
            const long cols = maxs[0];
            for (uint32_t k = 0; k < t->nframes; k++)
            {
                const double *row    = mbuf + (size_t) k * (size_t) cols;
                t->meta[k].probe_type = (int32_t) llround(row[0]);
                t->meta[k].fx         = row[1];
                t->meta[k].fy         = row[2];
                t->meta[k].phase_rad  = row[3];
                t->meta[k].amp        = row[4];
                t->meta[k].t_dm_s     = row[5];
                t->meta[k].t_psf_s    = row[6];
                t->meta[k].frame_flux = row[7];
                t->meta[k].settle_rms = row[8];
                t->meta[k].sat_flag   = (int32_t) llround(row[9]);
            }
            t->has_meta_file = 1;
        }
        free(mbuf);
    }

    return 0;
}

/* ================================================================
 * 3.  Minimal JSON Helpers for cal_meta.json & refine_history.json
 * ============================================================= */

static inline int dmpsf_json_find_double(const char *buf, const char *key, double *out)
{
    char pat[128];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char *p = strstr(buf, pat);
    if (!p)
    {
        return -1;
    }
    p = strchr(p + strlen(pat), ':');
    if (!p)
    {
        return -1;
    }
    char  *end = NULL;
    double v   = strtod(p + 1, &end);
    if (end == p + 1)
    {
        return -1;
    }
    *out = v;
    return 0;
}

static inline int dmpsf_json_find_array_d(const char *buf, const char *key, double *out, int n)
{
    char pat[128];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char *p = strstr(buf, pat);
    if (!p)
    {
        return -1;
    }
    p = strchr(p + strlen(pat), '[');
    if (!p)
    {
        return -1;
    }
    p++;
    for (int i = 0; i < n; i++)
    {
        while (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r' || *p == ',')
        {
            p++;
        }
        char *end = NULL;
        out[i]    = strtod(p, &end);
        if (end == p)
        {
            return -1;
        }
        p = end;
    }
    return 0;
}

static inline int dmpsf_json_find_str_array(
    const char *buf,
    const char *key,
    char        out[][DMPSF_PATH_MAX],
    uint32_t    max_n,
    uint32_t   *out_n)
{
    *out_n = 0;
    char pat[128];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char *p = strstr(buf, pat);
    if (!p)
    {
        return -1;
    }
    p = strchr(p + strlen(pat), '[');
    if (!p)
    {
        return -1;
    }
    p++;
    while (*p && *p != ']' && *out_n < max_n)
    {
        const char *q1 = strchr(p, '"');
        const char *rb = strchr(p, ']');
        if (!q1 || (rb && rb < q1))
        {
            break;
        }
        const char *q2 = strchr(q1 + 1, '"');
        if (!q2)
        {
            break;
        }
        size_t len = (size_t) (q2 - (q1 + 1));
        if (len >= DMPSF_PATH_MAX)
        {
            len = DMPSF_PATH_MAX - 1;
        }
        memcpy(out[*out_n], q1 + 1, len);
        out[*out_n][len] = '\0';
        (*out_n)++;
        p = q2 + 1;
    }
    return 0;
}

static inline char *dmpsf_read_text_file(const char *path)
{
    FILE *fp = fopen(path, "rb");
    if (!fp)
    {
        return NULL;
    }
    fseek(fp, 0, SEEK_END);
    long sz = ftell(fp);
    fseek(fp, 0, SEEK_SET);
    if (sz <= 0 || sz > 16 * 1024 * 1024)
    {
        fclose(fp);
        return NULL;
    }
    char *buf = (char *) malloc((size_t) sz + 1u);
    if (!buf)
    {
        fclose(fp);
        return NULL;
    }
    size_t nr = fread(buf, 1, (size_t) sz, fp);
    buf[nr]   = '\0';
    fclose(fp);
    return buf;
}

/* ================================================================
 * 4.  Calibration Bundle Load (for Warm-Start / Refinement)
 * ============================================================= */

static inline void dmpsf_bilinear_resample(
    const double *src,
    uint32_t      ns,
    double       *dst,
    uint32_t      nd)
{
    if (ns == nd)
    {
        memcpy(dst, src, (size_t) nd * (size_t) nd * sizeof(double));
        return;
    }
    const double scale = (ns > 1u && nd > 1u) ? ((double) (ns - 1u) / (double) (nd - 1u)) : 1.0;
    for (uint32_t iy = 0; iy < nd; iy++)
    {
        const double sy  = (double) iy * scale;
        uint32_t     y0  = (uint32_t) floor(sy);
        uint32_t     y1  = (y0 + 1u < ns) ? (y0 + 1u) : (ns - 1u);
        const double ty  = sy - (double) y0;
        for (uint32_t ix = 0; ix < nd; ix++)
        {
            const double sx = (double) ix * scale;
            uint32_t     x0 = (uint32_t) floor(sx);
            uint32_t     x1 = (x0 + 1u < ns) ? (x0 + 1u) : (ns - 1u);
            const double tx = sx - (double) x0;
            const double v00 = src[(size_t) y0 * ns + x0];
            const double v10 = src[(size_t) y0 * ns + x1];
            const double v01 = src[(size_t) y1 * ns + x0];
            const double v11 = src[(size_t) y1 * ns + x1];
            dst[(size_t) iy * nd + ix] =
                (1.0 - tx) * (1.0 - ty) * v00 + tx * (1.0 - ty) * v10 +
                (1.0 - tx) * ty * v01 + tx * ty * v11;
        }
    }
}

/**
 * @brief Load a previously saved calibration bundle into `m` and `stats`.
 *
 * `m` must already be allocated for target dimensions `(dmx, dmy, np, camx, camy)`.
 * Pupil amplitude and NCPA maps are resampled cleanly if `np` differs from the prior bundle.
 */
static inline int dmpsf_cal_load(
    const char        *caldir,
    dmpsf_model_t     *m,
    dmpsf_cal_stats_t *stats)
{
    memset(stats, 0, sizeof(*stats));
    char p_meta[DMPSF_PATH_MAX];
    snprintf(p_meta, sizeof(p_meta), "%s/cal_meta.json", caldir);
    char *txt = dmpsf_read_text_file(p_meta);
    if (!txt)
    {
        return -1;
    }

    double v = 0.0;
    if (dmpsf_json_find_double(txt, "pass_id", &v) == 0)
    {
        stats->pass_id = (uint32_t) llround(v);
    }
    if (dmpsf_json_find_double(txt, "s0_x", &v) == 0)
    {
        m->s0_x = v;
    }
    if (dmpsf_json_find_double(txt, "s0_y", &v) == 0)
    {
        m->s0_y = v;
    }
    dmpsf_json_find_array_d(txt, "M", m->M, 4);
    if (dmpsf_json_find_double(txt, "rc_x", &v) == 0)
    {
        m->rc_x = v;
    }
    if (dmpsf_json_find_double(txt, "rc_y", &v) == 0)
    {
        m->rc_y = v;
    }
    if (dmpsf_json_find_double(txt, "k_nl", &v) == 0)
    {
        m->k_nl = v;
    }
    if (dmpsf_json_find_double(txt, "if_sig_x", &v) == 0)
    {
        m->ifp.sig_x = v;
    }
    if (dmpsf_json_find_double(txt, "if_sig_y", &v) == 0)
    {
        m->ifp.sig_y = v;
    }
    if (dmpsf_json_find_double(txt, "if_theta", &v) == 0)
    {
        m->ifp.theta = v;
    }
    if (dmpsf_json_find_double(txt, "if_beta", &v) == 0)
    {
        m->ifp.beta = v;
    }
    if (dmpsf_json_find_double(txt, "if_k2", &v) == 0)
    {
        m->ifp.k2 = v;
    }
    if (dmpsf_json_find_double(txt, "if_k4", &v) == 0)
    {
        m->ifp.k4 = v;
    }
    if (dmpsf_json_find_double(txt, "if_sig_g", &v) == 0)
    {
        m->ifp.sig_g = v;
    }
    if (dmpsf_json_find_double(txt, "gamma_dc", &v) == 0)
    {
        stats->gamma_dc = v;
    }
    if (dmpsf_json_find_double(txt, "nrmse", &v) == 0)
    {
        stats->nrmse = v;
    }
    dmpsf_json_find_array_d(txt, "M_err", stats->M_err, 4);
    dmpsf_json_find_array_d(txt, "s0_err", stats->s0_err, 2);
    dmpsf_json_find_str_array(txt, "tlm_dirs", stats->tlm_dirs, DMPSF_MAX_SESS, &stats->n_tlm_dirs);
    free(txt);

    /* Load act_gain.fits (slice 0 = optical OPD gain [um/cmd]) */
    char p_file[DMPSF_PATH_MAX];
    snprintf(p_file, sizeof(p_file), "%s/act_gain.fits", caldir);
    if (dmpsf_file_exists(p_file))
    {
        float *gbuf = NULL;
        int    na   = 0;
        long   ax[3] = { 1, 1, 1 };
        if (dmpsf_fits_read_f32(p_file, &gbuf, &na, ax) == 0 &&
            ax[0] == (long) m->dmx && ax[1] == (long) m->dmy)
        {
            for (uint32_t i = 0; i < m->nact; i++)
            {
                m->act_gain[i] = (double) gbuf[i];
            }
        }
        free(gbuf);
    }

    snprintf(p_file, sizeof(p_file), "%s/act_gain_err.fits", caldir);
    if (dmpsf_file_exists(p_file))
    {
        float *ebuf = NULL;
        int    na   = 0;
        long   ax[3] = { 1, 1, 1 };
        if (dmpsf_fits_read_f32(p_file, &ebuf, &na, ax) == 0 &&
            ax[0] == (long) m->dmx && ax[1] == (long) m->dmy)
        {
            for (uint32_t i = 0; i < m->nact; i++)
            {
                m->act_gain_err[i] = (double) ebuf[i];
            }
        }
        free(ebuf);
    }

    snprintf(p_file, sizeof(p_file), "%s/act_mask.fits", caldir);
    if (dmpsf_file_exists(p_file))
    {
        uint8_t *mbuf = NULL;
        int      na   = 0;
        long     ax[3] = { 1, 1, 1 };
        if (dmpsf_fits_read_u8(p_file, &mbuf, &na, ax) == 0 &&
            ax[0] == (long) m->dmx && ax[1] == (long) m->dmy)
        {
            memcpy(m->act_mask, mbuf, m->nact * sizeof(uint8_t));
        }
        free(mbuf);
    }

    snprintf(p_file, sizeof(p_file), "%s/pup_amp.fits", caldir);
    if (dmpsf_file_exists(p_file))
    {
        float *pbuf = NULL;
        int    na   = 0;
        long   ax[3] = { 1, 1, 1 };
        if (dmpsf_fits_read_f32(p_file, &pbuf, &na, ax) == 0 && ax[0] == ax[1] && ax[0] >= 8)
        {
            const uint32_t ns  = (uint32_t) ax[0];
            double        *tmp = (double *) malloc((size_t) ns * ns * sizeof(double));
            if (tmp)
            {
                for (size_t i = 0; i < (size_t) ns * ns; i++)
                {
                    tmp[i] = (double) pbuf[i];
                }
                dmpsf_bilinear_resample(tmp, ns, m->pup_amp, m->np);
                free(tmp);
            }
        }
        free(pbuf);
    }

    snprintf(p_file, sizeof(p_file), "%s/ncpa_opd.fits", caldir);
    if (dmpsf_file_exists(p_file))
    {
        float *obuf = NULL;
        int    na   = 0;
        long   ax[3] = { 1, 1, 1 };
        if (dmpsf_fits_read_f32(p_file, &obuf, &na, ax) == 0 && ax[0] == ax[1] && ax[0] >= 8)
        {
            const uint32_t ns  = (uint32_t) ax[0];
            double        *tmp = (double *) malloc((size_t) ns * ns * sizeof(double));
            if (tmp)
            {
                for (size_t i = 0; i < (size_t) ns * ns; i++)
                {
                    tmp[i] = (double) obuf[i];
                }
                dmpsf_bilinear_resample(tmp, ns, m->opd0, m->np);
                free(tmp);
            }
        }
        free(obuf);
    }

    /* Load non-parametric B-spline weights if present */
    snprintf(p_file, sizeof(p_file), "%s/if_np_weights.fits", caldir);
    if (dmpsf_file_exists(p_file))
    {
        double *wbuf = NULL;
        int     na   = 0;
        long    ax[3] = { 1, 1, 1 };
        if (dmpsf_fits_read_f64(p_file, &wbuf, &na, ax) == 0 &&
            ax[0] == DMPSF_NP_GRID && ax[1] == DMPSF_NP_GRID)
        {
            memcpy(m->ifp.np_c, wbuf, sizeof(m->ifp.np_c));
            dmpsf_if_update_np_sum(&m->ifp);
        }
        free(wbuf);
    }

    m->ifp.biharm_valid = 0;
    dmpsf_if_prepare(&m->ifp);
    return 0;
}

/* ================================================================
 * 5.  Atomic Calibration Bundle Save + Pass Versioning
 * ============================================================= */

static inline int dmpsf_copy_file(const char *src, const char *dst)
{
    FILE *fi = fopen(src, "rb");
    if (!fi)
    {
        return -1;
    }
    FILE *fo = fopen(dst, "wb");
    if (!fo)
    {
        fclose(fi);
        return -2;
    }
    char   buf[16384];
    size_t nr;
    while ((nr = fread(buf, 1, sizeof(buf), fi)) > 0)
    {
        if (fwrite(buf, 1, nr, fo) != nr)
        {
            fclose(fi);
            fclose(fo);
            return -3;
        }
    }
    fclose(fi);
    fclose(fo);
    return 0;
}

/**
 * @brief Atomically save complete calibration bundle to `outcaldir` with pass history archival.
 */
static inline int dmpsf_cal_save_atomic(
    const char              *outcaldir,
    dmpsf_model_t           *m,
    const dmpsf_cal_stats_t *stats,
    const dmpsf_cal_stats_t *prev_stats) /* NULL on Pass 1 */
{
    if (dmpsf_mkdir_p(outcaldir) != 0)
    {
        return -1;
    }

    /* Archive existing cal_meta.json / dm_geom.fits / act_gain.fits before overwriting */
    char p_exist[DMPSF_PATH_MAX];
    snprintf(p_exist, sizeof(p_exist), "%s/cal_meta.json", outcaldir);
    if (dmpsf_file_exists(p_exist))
    {
        uint32_t prev_id = (prev_stats != NULL && prev_stats->pass_id > 0u)
                               ? prev_stats->pass_id
                               : ((stats->pass_id > 1u) ? (stats->pass_id - 1u) : 1u);
        char     hdir[DMPSF_PATH_MAX];
        snprintf(hdir, sizeof(hdir), "%s/history/pass_%04u", outcaldir, prev_id);
        if (dmpsf_mkdir_p(hdir) == 0)
        {
            const char *arch_files[] = { "cal_meta.json", "dm_geom.fits", "act_gain.fits",
                                         "act_gain_err.fits" };
            for (size_t i = 0; i < 4; i++)
            {
                char s[DMPSF_PATH_MAX], d[DMPSF_PATH_MAX];
                snprintf(s, sizeof(s), "%s/%s", outcaldir, arch_files[i]);
                snprintf(d, sizeof(d), "%s/%s", hdir, arch_files[i]);
                if (dmpsf_file_exists(s))
                {
                    (void) dmpsf_copy_file(s, d);
                }
            }
        }
    }

    /* Stage new bundle in temporary subdirectory inside outcaldir (same filesystem -> atomic rename) */
    char stg[DMPSF_PATH_MAX];
    snprintf(stg, sizeof(stg), "%s/.staging_%ld", outcaldir, (long) getpid());
    if (dmpsf_mkdir_p(stg) != 0)
    {
        return -2;
    }

    char path[DMPSF_PATH_MAX];

    /* 1. dm_geom.fits [4, 4] float64 */
    double geom[16];
    memset(geom, 0, sizeof(geom));
    const double det    = m->M[0] * m->M[3] - m->M[1] * m->M[2];
    const double scale  = sqrt(fabs(det));
    const double rot    = atan2(m->M[2], m->M[0]);
    const double parity = (det >= 0.0) ? 1.0 : -1.0;
    geom[0]  = m->M[0];
    geom[1]  = m->M[1];
    geom[2]  = m->M[2];
    geom[3]  = m->M[3];
    geom[4]  = m->s0_x;
    geom[5]  = m->s0_y;
    geom[6]  = m->rc_x;
    geom[7]  = m->rc_y;
    geom[8]  = scale;
    geom[9]  = rot;
    geom[10] = parity;
    geom[11] = m->eta0;
    geom[12] = m->lambda_um;
    geom[13] = m->refl_factor;
    geom[14] = m->dm_sign;
    geom[15] = (double) m->os_per_act;
    {
        long ax[2] = { 4, 4 };
        snprintf(path, sizeof(path), "%s/dm_geom.fits", stg);
        if (dmpsf_fits_write_f64(path, geom, 2, ax) != 0)
        {
            return -3;
        }
    }

    /* 2. if_kernel.fits [K_if, K_if] float32 evaluated on oversampled grid */
    dmpsf_if_prepare(&m->ifp);
    const uint32_t k_os = (m->os_per_act >= 4u) ? m->os_per_act : 4u;
    const uint32_t k_if = 6u * k_os + 1u; /* spans +-3 actuator pitches */
    float         *kbuf = (float *) calloc((size_t) k_if * k_if, sizeof(float));
    if (!kbuf)
    {
        return -4;
    }
    const double half_k = 0.5 * (double) (k_if - 1u);
    for (uint32_t iy = 0; iy < k_if; iy++)
    {
        const double dy = ((double) iy - half_k) / (double) k_os;
        for (uint32_t ix = 0; ix < k_if; ix++)
        {
            const double dx = ((double) ix - half_k) / (double) k_os;
            double       h = 0.0, dhx = 0.0, dhy = 0.0;
            dmpsf_if_eval(&m->ifp, dx, dy, &h, &dhx, &dhy);
            kbuf[(size_t) iy * k_if + ix] = (float) h;
        }
    }
    {
        long ax[2] = { (long) k_if, (long) k_if };
        snprintf(path, sizeof(path), "%s/if_kernel.fits", stg);
        if (dmpsf_fits_write_f32(path, kbuf, 2, ax) != 0)
        {
            free(kbuf);
            return -5;
        }
    }
    free(kbuf);

    /* Optional non-parametric B-spline weights */
    if (m->ifp.model == DMPSF_IF_NONPARAM)
    {
        long ax[2] = { DMPSF_NP_GRID, DMPSF_NP_GRID };
        snprintf(path, sizeof(path), "%s/if_np_weights.fits", stg);
        if (dmpsf_fits_write_f64(path, m->ifp.np_c, 2, ax) != 0)
        {
            return -6;
        }
    }

    /* 3. act_gain.fits [dmx, dmy, 2] float32 (slice 0: OPD gain, slice 1: mechanical gain) */
    float *gbuf = (float *) calloc((size_t) m->nact * 2u, sizeof(float));
    float *ebuf = (float *) calloc((size_t) m->nact, sizeof(float));
    if (!gbuf || !ebuf)
    {
        free(gbuf);
        free(ebuf);
        return -7;
    }
    const double inv_refl = (fabs(m->refl_factor) > 1.0e-6) ? (1.0 / m->refl_factor) : 0.5;
    for (uint32_t i = 0; i < m->nact; i++)
    {
        gbuf[i]           = (float) m->act_gain[i];
        gbuf[m->nact + i] = (float) (m->act_gain[i] * inv_refl);
        ebuf[i]           = (float) m->act_gain_err[i];
    }
    {
        long ax3[3] = { (long) m->dmx, (long) m->dmy, 2 };
        long ax2[2] = { (long) m->dmx, (long) m->dmy };
        snprintf(path, sizeof(path), "%s/act_gain.fits", stg);
        if (dmpsf_fits_write_f32(path, gbuf, 3, ax3) != 0)
        {
            free(gbuf);
            free(ebuf);
            return -8;
        }
        snprintf(path, sizeof(path), "%s/act_gain_err.fits", stg);
        if (dmpsf_fits_write_f32(path, ebuf, 2, ax2) != 0)
        {
            free(gbuf);
            free(ebuf);
            return -9;
        }
        snprintf(path, sizeof(path), "%s/act_mask.fits", stg);
        if (dmpsf_fits_write_u8(path, m->act_mask, 2, ax2) != 0)
        {
            free(gbuf);
            free(ebuf);
            return -10;
        }
    }
    free(gbuf);
    free(ebuf);

    /* 4. pup_amp.fits and ncpa_opd.fits [np, np] float32 */
    const size_t npix_p = (size_t) m->np * (size_t) m->np;
    float       *pbuf   = (float *) calloc(npix_p, sizeof(float));
    float       *obuf   = (float *) calloc(npix_p, sizeof(float));
    if (!pbuf || !obuf)
    {
        free(pbuf);
        free(obuf);
        return -11;
    }
    for (size_t i = 0; i < npix_p; i++)
    {
        pbuf[i] = (float) m->pup_amp[i];
        obuf[i] = (float) m->opd0[i];
    }
    {
        long ax[2] = { (long) m->np, (long) m->np };
        snprintf(path, sizeof(path), "%s/pup_amp.fits", stg);
        if (dmpsf_fits_write_f32(path, pbuf, 2, ax) != 0)
        {
            free(pbuf);
            free(obuf);
            return -12;
        }
        snprintf(path, sizeof(path), "%s/ncpa_opd.fits", stg);
        if (dmpsf_fits_write_f32(path, obuf, 2, ax) != 0)
        {
            free(pbuf);
            free(obuf);
            return -13;
        }
    }
    free(pbuf);
    free(obuf);

    /* 5. cal_meta.json */
    snprintf(path, sizeof(path), "%s/cal_meta.json", stg);
    FILE *fp = fopen(path, "wb");
    if (!fp)
    {
        return -14;
    }
    fprintf(fp, "{\n");
    fprintf(fp, "  \"pass_id\": %u,\n", stats->pass_id);
    fprintf(fp, "  \"dmx\": %u,\n  \"dmy\": %u,\n", m->dmx, m->dmy);
    fprintf(fp, "  \"camx\": %u,\n  \"camy\": %u,\n", m->camx, m->camy);
    fprintf(fp, "  \"np\": %u,\n  \"os_per_act\": %u,\n", m->np, m->os_per_act);
    fprintf(fp, "  \"lambda_um\": %.8f,\n  \"bw_frac\": %.8f,\n  \"nlambda\": %u,\n",
            m->lambda_um, m->bw_frac, m->nlambda);
    fprintf(fp, "  \"refl_factor\": %.6f,\n  \"dm_sign\": %.1f,\n", m->refl_factor, m->dm_sign);
    fprintf(fp, "  \"s0_x\": %.8f,\n  \"s0_y\": %.8f,\n", m->s0_x, m->s0_y);
    fprintf(fp, "  \"M\": [%.10f, %.10f, %.10f, %.10f],\n", m->M[0], m->M[1], m->M[2], m->M[3]);
    fprintf(fp, "  \"M_err\": [%.8e, %.8e, %.8e, %.8e],\n",
            stats->M_err[0], stats->M_err[1], stats->M_err[2], stats->M_err[3]);
    fprintf(fp, "  \"s0_err\": [%.8e, %.8e],\n", stats->s0_err[0], stats->s0_err[1]);
    fprintf(fp, "  \"plate_scale_px_per_cyc\": %.8f,\n  \"rot_deg\": %.6f,\n  \"parity\": %.1f,\n",
            scale, rot * 180.0 / M_PI, parity);
    fprintf(fp, "  \"rc_x\": %.8f,\n  \"rc_y\": %.8f,\n  \"eta0\": %.10e,\n",
            m->rc_x, m->rc_y, m->eta0);
    fprintf(fp, "  \"k_nl\": %.8e,\n", m->k_nl);
    fprintf(fp, "  \"if_model\": %d,\n", m->ifp.model);
    fprintf(fp, "  \"if_sig_x\": %.8f,\n  \"if_sig_y\": %.8f,\n  \"if_theta\": %.8f,\n",
            m->ifp.sig_x, m->ifp.sig_y, m->ifp.theta);
    fprintf(fp, "  \"if_beta\": %.8f,\n  \"if_k2\": %.8e,\n  \"if_k4\": %.8e,\n  \"if_sig_g\": %.8f,\n",
            m->ifp.beta, m->ifp.k2, m->ifp.k4, m->ifp.sig_g);
    fprintf(fp, "  \"if_cx\": %.6f,\n  \"if_cy\": %.6f,\n  \"if_fwhm\": %.6f,\n",
            stats->if_cx, stats->if_cy, stats->if_fwhm);
    fprintf(fp, "  \"gamma_dc\": %.8f,\n  \"gamma_peak\": %.8f,\n  \"gamma_mech_dc\": %.8f,\n",
            stats->gamma_dc, stats->gamma_peak, stats->gamma_dc * inv_refl);
    fprintf(fp, "  \"gamma_tt_check\": %.8f,\n", stats->gamma_tt_check);
    fprintf(fp, "  \"nrmse\": %.8e,\n  \"speckle_rms_px\": %.6f,\n  \"med_gain_err\": %.8e,\n",
            stats->nrmse, stats->speckle_rms_px, stats->med_gain_err);
    fprintf(fp, "  \"n_illum\": %u,\n  \"n_dead\": %u,\n  \"n_anom\": %u,\n",
            stats->n_illum, stats->n_dead, stats->n_anom);
    fprintf(fp, "  \"tlm_dirs\": [");
    for (uint32_t i = 0; i < stats->n_tlm_dirs; i++)
    {
        fprintf(fp, "%s\"%s\"", (i > 0u) ? ", " : "", stats->tlm_dirs[i]);
    }
    fprintf(fp, "]\n}\n");
    fclose(fp);

    /* 6. Append entry to refine_history.jsonl / refine_history.json */
    char p_hist[DMPSF_PATH_MAX];
    snprintf(p_hist, sizeof(p_hist), "%s/refine_history.jsonl", outcaldir);
    FILE *fh = fopen(p_hist, "ab");
    if (fh)
    {
        const double dg_dc = (prev_stats != NULL) ? (stats->gamma_dc - prev_stats->gamma_dc) : 0.0;
        const double dnrm  = (prev_stats != NULL) ? (stats->nrmse - prev_stats->nrmse) : 0.0;
        fprintf(fh,
                "{\"pass_id\": %u, \"n_tlm\": %u, \"nrmse\": %.8e, \"delta_nrmse\": %.8e, "
                "\"gamma_dc\": %.8f, \"delta_gamma_dc\": %.8e, \"med_gain_err\": %.8e, "
                "\"if_cx\": %.6f, \"if_cy\": %.6f}\n",
                stats->pass_id, stats->n_tlm_dirs, stats->nrmse, dnrm,
                stats->gamma_dc, dg_dc, stats->med_gain_err, stats->if_cx, stats->if_cy);
        fclose(fh);
    }

    /* 7. Atomically move all staged artifacts into outcaldir */
    const char *files[] = {
        "dm_geom.fits", "if_kernel.fits", "if_np_weights.fits",
        "act_gain.fits", "act_gain_err.fits", "act_mask.fits",
        "pup_amp.fits", "ncpa_opd.fits", "cal_meta.json"
    };
    for (size_t i = 0; i < sizeof(files) / sizeof(files[0]); i++)
    {
        char s[DMPSF_PATH_MAX], d[DMPSF_PATH_MAX];
        snprintf(s, sizeof(s), "%s/%s", stg, files[i]);
        snprintf(d, sizeof(d), "%s/%s", outcaldir, files[i]);
        if (dmpsf_file_exists(s))
        {
            if (rename(s, d) != 0)
            {
                return -15;
            }
        }
    }
    (void) rmdir(stg);
    return 0;
}

#ifdef __cplusplus
}
#endif

#endif /* DMPSF_IO_H */
