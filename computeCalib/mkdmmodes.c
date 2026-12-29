// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    mkdmmodes.c
 * @brief   Track-B exact DM-orthogonal outer modal basis generator (`cacaocc-mkdmmodes`)
 *
 * Generates exact DM-orthonormal, piston-free modal bases directly on the active
 * controlled DM actuator mask (`dmmask.fits`) for nonlinear wavefront-space WFS
 * reconstructors (`pyWFSfft + R_null`) where WFS-space orthogonality is no longer
 * required:
 *   - `dm-kl`      : von Karman atmospheric phase-covariance Karhunen-Loeve modes
 *                    ordered strictly by descending atmospheric turbulence variance.
 *   - `dm-fourier` : Isotropic Gaussian-bridged active-DM graph Laplacian modes
 *                    ordered strictly by ascending spatial frequency |k|^2.
 *
 * Guarantees:
 *   1. Exact DM orthogonality on `dmmask` (`max |<v_i, v_j>| / N_act < 1e-6`, `cond = 1.000`).
 *   2. Exact zero mean (piston-free) and unit pupil RMS (`rms_ctrl = 1.00000 um`) matching
 *      CACAO `CMmodesDM.fits` conventions.
 *   3. Optional pinned Tip/Tilt (modes 0 and 1) for drop-in compatibility with downstream
 *      TT gain/leak/PF/ZPO controls (`MGAIN_TT`, `PF_LO_NMODE`, `ZPO_TT_SCALE`).
 *   4. Generic BFS optical pupil-island piston handling (`null_petals=ON` to exclude
 *      TT-orthogonal island-piston modes, e.g. Stage-2 DM2; or `pin_petals=ON` to isolate
 *      them canonically right after Tip/Tilt, e.g. Stage-1 DM1).
 */

// MILK_CMAKE_MANDATE_LAPACKE
// MILK_CMAKE_REQUEST_BLAS
// MILK_CMAKE_MANDATE_CFITSIO

#ifdef _OPENMP
#    include <omp.h>
#endif
#include <ctype.h>
#include <fitsio.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "milk_blas_lapacke.h"
#include "milk_runnable.h"
#include "processinfo.h"

#include "computeCalib.h"

#ifndef M_PI
#    define M_PI 3.14159265358979323846
#endif

/* ================================================================
 * 1.  FPS PARAMETERS
 * ============================================================= */

static char     p_indmmask[FUNCTION_PARAMETER_STRMAXLEN] = "../conf/dmmask.fits";
static char     p_outcmdm[FUNCTION_PARAMETER_STRMAXLEN]  = "../conf/CMmodesDM.fits";
static char     p_refcmdm[FUNCTION_PARAMETER_STRMAXLEN]  = "";
static char     p_inpup[FUNCTION_PARAMETER_STRMAXLEN]    = "";
static char     p_basis[FUNCTION_PARAMETER_STRMAXLEN]    = "dm-fourier";
static uint32_t p_nbmode                                 = 0;
static float    p_L0_diam                                = 3.14465f;
static float    p_pup_diam                               = 0.0f;
static float    p_dm_diam                                = 0.0f;
static int64_t  p_pin_tt                                 = 1;
static int64_t  p_null_petals                            = 0;
static int64_t  p_pin_petals                             = 0;
static float    p_spider_deg                             = 51.75f;
static float    p_lap_sigma                              = 0.75f;
static float    p_lap_rmax                               = 3.5f;
static float    p_mode_frac                              = 0.88f;

static uint32_t o_nbmode      = 0;
static uint32_t o_n_act       = 0;
static uint32_t o_n_islands   = 0;
static uint32_t o_n_petals    = 0;
static float    o_dm_orth_max = 0.0f;
static float    o_dm_cond     = 1.0f;
static float    o_solve_s     = 0.0f;

#define FPS_PARAMS_MKDMMODES(X)                                                                    \
    X(".indmmask", p_indmmask, FPTYPE_FITSFILENAME, 1,                                             \
      FPFLAG_DEFAULT_INPUT | FPFLAG_PRIMARY_CLI_INPUT,                                             \
      "input 2D active DM actuator mask FITS (dmmask.fits)")                                       \
    X(".outcmdm", p_outcmdm, FPTYPE_FITSFILENAME, 1,                                               \
      FPFLAG_DEFAULT_INPUT | FPFLAG_PRIMARY_CLI_INPUT,                                             \
      "output 3D DM-orthogonal modal cube FITS (CMmodesDM.fits)")                                  \
    X(".inpup", p_inpup, FPTYPE_FITSFILENAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,          \
      "optional 2D entrance pupil amplitude FITS for generic BFS island-piston nulling")           \
    X(".dm_diam", &p_dm_diam, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,          \
      "DM grid span fraction of .inpup box (0 = auto-match via pup_diam / pupil radius)")          \
    X(".basis", p_basis, FPTYPE_STRING, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                \
      "Track-B basis type: dm-kl (von Karman KL) or dm-fourier (isotropic DM Laplacian)")          \
    X(".nbmode", &p_nbmode, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,             \
      "number of output modes (0 = match .refcmdm or 88% of active actuators)")                    \
    X(".refcmdm", p_refcmdm, FPTYPE_FITSFILENAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,      \
      "optional reference CMmodesDM.fits to match mode count when nbmode=0")                       \
    X(".L0_diam", &p_L0_diam, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,          \
      "von Karman outer scale ratio L0 / D for dm-kl (default 25/7.95 = 3.145)")                   \
    X(".pup_diam", &p_pup_diam, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,        \
      "pupil diameter in actuators (0 = auto from active mask bounding box)")                      \
    X(".pin_tt", &p_pin_tt, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,              \
      "pin modes 0 and 1 to exact orthonormal Tip and Tilt on dmmask")                             \
    X(".null_petals", &p_null_petals, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,    \
      "project out TT-orthogonal pupil island-piston modes prior to eigen-solve")                  \
    X(".pin_petals", &p_pin_petals, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,      \
      "pin canonical TT-orthogonal pupil island-piston modes right after Tip/Tilt")                \
    X(".spider_deg", &p_spider_deg, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,    \
      "legacy fallback spider half-angle [deg] when .inpup is unset and dmmask is 1-connected")    \
    X(".lap_sigma", &p_lap_sigma, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,      \
      "Gaussian kernel width [act pitch] for dm-fourier graph Laplacian (default 0.75)")           \
    X(".lap_rmax", &p_lap_rmax, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,        \
      "Gaussian neighbor cutoff [act pitch] bridging spider gaps for dm-fourier (default 3.5)")    \
    X(".mode_frac", &p_mode_frac, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,      \
      "auto fraction of active DM actuators kept when nbmode=0 (default 0.88)")                    \
    X(".out.nbmode", &o_nbmode, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                           \
      "number of output modes generated")                                                          \
    X(".out.n_act", &o_n_act, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                             \
      "number of active controlled DM actuators")                                                  \
    X(".out.n_islands", &o_n_islands, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                     \
      "number of detected pupil islands used for island-piston handling")                          \
    X(".out.n_petals", &o_n_petals, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                       \
      "number of TT-orthogonal island-piston modes pinned or nulled")                              \
    X(".out.dm_orth_max", &o_dm_orth_max, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                \
      "max off-diagonal DM inner product across leading 128 modes")                                \
    X(".out.dm_cond", &o_dm_cond, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                        \
      "DM basis condition number on active mask")                                                  \
    X(".out.solve_s", &o_solve_s, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                        \
      "eigensolver wall time [s]")

MILK_PARAMS_DEFINE(mkdmmodes, FPS_PARAMS_MKDMMODES);

/* ================================================================
 * 2.  MATH & FITS HELPERS
 * ============================================================= */

static double mkdm_wall_s(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double) ts.tv_sec + 1.0e-9 * (double) ts.tv_nsec;
}

/**
 * @brief Normalized von Karman phase covariance f(u) = (2^(1/6) / Gamma(5/6)) * u^(5/6) * K_{5/6}(u)
 *
 * Uses the exact integral representation K_nu(u) = int_0^inf exp(-u cosh t) cosh(nu t) dt
 * evaluated by uniform trapezoid quadrature (exponentially convergent for analytic even
 * integrands), with the exact small-u Maclaurin series for u < 1e-3.
 */
static double mkdm_vk_cov_exact(double u)
{
    /* 2^(1/6) / Gamma(5/6) = 1.1224620483093730 / 1.1287870299080268 */
    static const double C_NORM = 0.9943966564228291;
    /* Gamma(1/6) / Gamma(11/6) = 5.5663160017802352 / 0.9406558582566890 */
    static const double C_S53  = 5.9174839481655290;

    if (u <= 0.0)
    {
        return 1.0;
    }
    if (u < 1.0e-3)
    {
        double hu = 0.5 * u;
        return 1.0 - C_S53 * pow(hu, 5.0 / 3.0) + 1.5 * hu * hu;
    }
    if (u > 60.0)
    {
        return 0.0;
    }

    const double nu = 5.0 / 6.0;
    const double h  = 0.04;
    double       sum = 0.5 * exp(-u); /* k = 0 half-weight */
    for (int k = 1; k < 512; k++)
    {
        double t   = (double) k * h;
        double arg = u * cosh(t);
        if (arg > 60.0)
        {
            break;
        }
        sum += exp(-arg) * cosh(nu * t);
    }
    double k_nu = h * sum;
    return C_NORM * pow(u, nu) * k_nu;
}

typedef struct
{
    double  u_max;
    double  du;
    int     n_pts;
    double *vals;
} vk_lut_t;

static int mkdm_vk_lut_init(vk_lut_t *lut, double u_max, int n_pts)
{
    lut->u_max = (u_max > 0.1) ? u_max : 0.1;
    lut->n_pts = (n_pts >= 256) ? n_pts : 256;
    lut->du    = lut->u_max / (double) (lut->n_pts - 1);
    lut->vals  = (double *) malloc(sizeof(double) * (size_t) lut->n_pts);
    if (lut->vals == NULL)
    {
        return -1;
    }
    for (int i = 0; i < lut->n_pts; i++)
    {
        lut->vals[i] = mkdm_vk_cov_exact((double) i * lut->du);
    }
    return 0;
}

static inline double mkdm_vk_lut_eval(const vk_lut_t *lut, double u)
{
    if (u <= 0.0)
    {
        return 1.0;
    }
    if (u >= lut->u_max)
    {
        return 0.0;
    }
    double f = u / lut->du;
    int    i = (int) f;
    if (i >= lut->n_pts - 1)
    {
        return lut->vals[lut->n_pts - 1];
    }
    double frac = f - (double) i;
    return (1.0 - frac) * lut->vals[i] + frac * lut->vals[i + 1];
}

static int mkdm_read_fits_2d(const char *raw_path, float **data_out, uint32_t *nx_out, uint32_t *ny_out)
{
    const char *path   = (raw_path[0] == '!') ? (raw_path + 1) : raw_path;
    fitsfile   *fptr   = NULL;
    int         status = 0;
    if (fits_open_file(&fptr, path, READONLY, &status) != 0)
    {
        fprintf(stderr, "[mkdmmodes] ERROR: cannot open FITS mask '%s' (cfitsio=%d)\n", path, status);
        return -1;
    }
    int  naxis    = 0;
    long naxes[3] = { 1, 1, 1 };
    fits_get_img_dim(fptr, &naxis, &status);
    if (status != 0 || naxis < 2)
    {
        fits_close_file(fptr, &status);
        fprintf(stderr, "[mkdmmodes] ERROR: mask '%s' has invalid naxis=%d\n", path, naxis);
        return -1;
    }
    fits_get_img_size(fptr, 2, naxes, &status);
    if (status != 0 || naxes[0] <= 0 || naxes[1] <= 0)
    {
        fits_close_file(fptr, &status);
        return -1;
    }
    LONGLONG nelem = (LONGLONG) naxes[0] * (LONGLONG) naxes[1];
    float   *buf   = (float *) malloc(sizeof(float) * (size_t) nelem);
    if (buf == NULL)
    {
        fits_close_file(fptr, &status);
        return -1;
    }
    int anynul = 0;
    fits_read_img(fptr, TFLOAT, 1, nelem, NULL, buf, &anynul, &status);
    fits_close_file(fptr, &status);
    if (status != 0)
    {
        free(buf);
        return -1;
    }
    *data_out = buf;
    *nx_out   = (uint32_t) naxes[0];
    *ny_out   = (uint32_t) naxes[1];
    return 0;
}

/* Generic 4-neighbor BFS connected-components segmentation on a binary 2D grid,
 * keeping components with area >= 2% of total active pixels (up to max_isl), sorted
 * by descending area, followed by multi-source Voronoi BFS dilation onto all pixels. */
static uint32_t mkdm_segment_binary_grid(const uint8_t *bin,
                                         uint32_t       gx,
                                         uint32_t       gy,
                                         uint32_t       max_isl,
                                         uint8_t       *isl_out)
{
    uint32_t ntot = gx * gy;
    memset(isl_out, 0, ntot);
    uint32_t n_on = 0;
    for (uint32_t i = 0; i < ntot; i++)
    {
        if (bin[i])
        {
            n_on++;
        }
    }
    if (n_on == 0u)
    {
        return 0u;
    }

    int32_t  *comp = (int32_t *) calloc(ntot, sizeof(int32_t));
    uint32_t *q    = (uint32_t *) malloc(sizeof(uint32_t) * ntot);
    uint32_t *csz  = (uint32_t *) calloc(ntot + 1u, sizeof(uint32_t));
    if (comp == NULL || q == NULL || csz == NULL)
    {
        free(comp);
        free(q);
        free(csz);
        return 0u;
    }

    int32_t ncomp = 0;
    for (uint32_t p = 0; p < ntot; p++)
    {
        if (!bin[p] || comp[p] != 0)
        {
            continue;
        }
        ncomp++;
        uint32_t head = 0, tail = 0;
        comp[p]   = ncomp;
        q[tail++] = p;
        while (head < tail)
        {
            uint32_t cur = q[head++];
            uint32_t cy  = cur / gx;
            uint32_t cx  = cur % gx;
            if (cx > 0u)
            {
                uint32_t nb = cur - 1u;
                if (bin[nb] && comp[nb] == 0) { comp[nb] = ncomp; q[tail++] = nb; }
            }
            if (cx + 1u < gx)
            {
                uint32_t nb = cur + 1u;
                if (bin[nb] && comp[nb] == 0) { comp[nb] = ncomp; q[tail++] = nb; }
            }
            if (cy > 0u)
            {
                uint32_t nb = cur - gx;
                if (bin[nb] && comp[nb] == 0) { comp[nb] = ncomp; q[tail++] = nb; }
            }
            if (cy + 1u < gy)
            {
                uint32_t nb = cur + gx;
                if (bin[nb] && comp[nb] == 0) { comp[nb] = ncomp; q[tail++] = nb; }
            }
        }
        csz[ncomp] = tail;
    }

    uint32_t min_area = (uint32_t) (0.02 * (double) n_on);
    if (min_area < 4u)
    {
        min_area = 4u;
    }
    int32_t *keep_id = (int32_t *) calloc((size_t) max_isl, sizeof(int32_t));
    uint32_t n_isl   = 0;
    if (keep_id != NULL)
    {
        for (uint32_t k = 0; k < max_isl; k++)
        {
            int32_t  best_c  = 0;
            uint32_t best_sz = 0;
            for (int32_t c = 1; c <= ncomp; c++)
            {
                if (csz[c] < min_area)
                {
                    continue;
                }
                int used = 0;
                for (uint32_t j = 0; j < n_isl; j++)
                {
                    if (keep_id[j] == c) { used = 1; break; }
                }
                if (!used && csz[c] > best_sz)
                {
                    best_sz = csz[c];
                    best_c  = c;
                }
            }
            if (best_c == 0)
            {
                break;
            }
            keep_id[n_isl++] = best_c;
        }
    }

    if (n_isl >= 1u)
    {
        for (uint32_t p = 0; p < ntot; p++)
        {
            if (comp[p] <= 0)
            {
                continue;
            }
            for (uint32_t j = 0; j < n_isl; j++)
            {
                if (comp[p] == keep_id[j])
                {
                    isl_out[p] = (uint8_t) (j + 1u);
                    break;
                }
            }
        }
        /* Exact isotropic Euclidean Voronoi dilation across spider shadows and edges
         * via separable 1D Felzenszwalb-Huttenlocher squared distance transform per island. */
        uint32_t  max_dim = (gx > gy) ? gx : gy;
        uint32_t *best_d2 = (uint32_t *) malloc(sizeof(uint32_t) * ntot);
        uint32_t *col_d2  = (uint32_t *) malloc(sizeof(uint32_t) * ntot);
        int32_t  *v_env   = (int32_t *) malloc(sizeof(int32_t) * max_dim);
        double   *z_env   = (double *) malloc(sizeof(double) * (max_dim + 1u));
        const uint32_t INF_D2 = (uint32_t) (gx * gx + gy * gy + 1u);
        if (best_d2 != NULL && col_d2 != NULL && v_env != NULL && z_env != NULL)
        {
            for (uint32_t p = 0; p < ntot; p++)
            {
                best_d2[p] = (isl_out[p] != 0u) ? 0u : INF_D2;
            }
            for (uint32_t j = 1u; j <= n_isl; j++)
            {
                /* Pass 1: exact vertical squared distance to island j */
                for (uint32_t x = 0; x < gx; x++)
                {
                    uint32_t d = INF_D2;
                    for (uint32_t y = 0; y < gy; y++)
                    {
                        uint32_t p = y * gx + x;
                        if (isl_out[p] == (uint8_t) j)
                        {
                            d = 0u;
                        }
                        else if (d < INF_D2)
                        {
                            d++;
                        }
                        col_d2[p] = (d < INF_D2) ? (d * d) : INF_D2;
                    }
                    d = INF_D2;
                    for (int32_t y = (int32_t) gy - 1; y >= 0; y--)
                    {
                        uint32_t p = (uint32_t) y * gx + x;
                        if (isl_out[p] == (uint8_t) j)
                        {
                            d = 0u;
                        }
                        else if (d < INF_D2)
                        {
                            d++;
                        }
                        if (d < INF_D2)
                        {
                            uint32_t d2 = d * d;
                            if (d2 < col_d2[p])
                            {
                                col_d2[p] = d2;
                            }
                        }
                    }
                }
                /* Pass 2: exact horizontal lower envelope of parabolas per row */
                for (uint32_t y = 0; y < gy; y++)
                {
                    const uint32_t *row = &col_d2[(size_t) y * gx];
                    int32_t         k   = -1;
                    for (uint32_t x = 0; x < gx; x++)
                    {
                        if (row[x] >= INF_D2)
                        {
                            continue;
                        }
                        double fx = (double) row[x];
                        double dx = (double) x;
                        double s  = -1.0e30;
                        while (k >= 0)
                        {
                            int32_t vk = v_env[k];
                            double  dv = (double) vk;
                            s = ((fx + dx * dx) - ((double) row[vk] + dv * dv)) / (2.0 * (dx - dv));
                            if (s > z_env[k])
                            {
                                break;
                            }
                            k--;
                        }
                        k++;
                        v_env[k] = (int32_t) x;
                        z_env[k] = (k == 0) ? -1.0e30 : s;
                        z_env[k + 1] = 1.0e30;
                    }
                    if (k < 0)
                    {
                        continue;
                    }
                    int32_t env_i = 0;
                    for (uint32_t x = 0; x < gx; x++)
                    {
                        uint32_t p = y * gx + x;
                        if (best_d2[p] == 0u)
                        {
                            continue;
                        }
                        while (z_env[env_i + 1] < (double) x)
                        {
                            env_i++;
                        }
                        int32_t  vx  = v_env[env_i];
                        int32_t  ddx = (int32_t) x - vx;
                        uint32_t d2  = (uint32_t) (ddx * ddx) + row[vx];
                        if (d2 < best_d2[p])
                        {
                            best_d2[p] = d2;
                            isl_out[p] = (uint8_t) j;
                        }
                    }
                }
            }
        }
        free(z_env);
        free(v_env);
        free(col_d2);
        free(best_d2);
    }

    free(keep_id);
    free(comp);
    free(q);
    free(csz);
    return n_isl;
}

/* Label each active DM actuator [0..n_act-1] with its true entrance-pupil island ID (1..K)
 * using generic BFS connected-components on .inpup (works for any spider geometry/offset/angle). */
static uint32_t mkdm_label_actuators_from_pup(const char     *pup_path,
                                              double          dm_diam,
                                              double          D_pup_act,
                                              uint32_t        dmx,
                                              uint32_t        dmy,
                                              const double   *act_x,
                                              const double   *act_y,
                                              uint32_t        n_act,
                                              uint32_t        max_isl,
                                              uint8_t        *act_isl_out)
{
    if (pup_path == NULL || pup_path[0] == '\0' || strcmp(pup_path, "none") == 0)
    {
        return 0u;
    }
    float   *pup_f = NULL;
    uint32_t npx = 0, npy = 0;
    if (mkdm_read_fits_2d(pup_path, &pup_f, &npx, &npy) != 0)
    {
        return 0u;
    }
    uint32_t np = npx * npy;
    float    pmax = 0.0f;
    for (uint32_t i = 0; i < np; i++)
    {
        if (pup_f[i] > pmax) pmax = pup_f[i];
    }
    if (pmax <= 1.0e-12f)
    {
        free(pup_f);
        return 0u;
    }

    uint8_t *bin     = (uint8_t *) calloc(np, sizeof(uint8_t));
    uint8_t *pup_isl = (uint8_t *) calloc(np, sizeof(uint8_t));
    if (bin == NULL || pup_isl == NULL)
    {
        free(pup_f);
        free(bin);
        free(pup_isl);
        return 0u;
    }
    double pcx   = 0.5 * (double) (npx - 1u);
    double pcy   = 0.5 * (double) (npy - 1u);
    double r_max = 0.0;
    float  thr   = 0.55f * pmax;
    for (uint32_t iy = 0; iy < npy; iy++)
    {
        for (uint32_t ix = 0; ix < npx; ix++)
        {
            uint32_t idx = iy * npx + ix;
            if (pup_f[idx] > thr)
            {
                bin[idx] = 1u;
                double r = hypot((double) ix - pcx, (double) iy - pcy);
                if (r > r_max) r_max = r;
            }
        }
    }
    free(pup_f);

    uint32_t n_isl = mkdm_segment_binary_grid(bin, npx, npy, max_isl, pup_isl);
    free(bin);

    if (n_isl >= 2u)
    {
        double span_x, span_y;
        if (dm_diam > 0.05)
        {
            /* Exact match to pyWFSfftcal.c actuator-to-pupil mapping */
            span_x = dm_diam * (double) npx;
            span_y = dm_diam * (double) npy;
        }
        else
        {
            /* Auto-match pitch using pupil radius in pixels and pupil diameter in actuators */
            double pitch = (D_pup_act > 1.0 && r_max > 1.0) ? ((2.0 * r_max) / D_pup_act) : 1.0;
            span_x       = pitch * (double) (dmx - 1u);
            span_y       = pitch * (double) (dmy - 1u);
        }
        double px_x = (dmx > 1u) ? (span_x / (double) (dmx - 1u)) : 1.0;
        double px_y = (dmy > 1u) ? (span_y / (double) (dmy - 1u)) : 1.0;
        double x0   = pcx - 0.5 * span_x;
        double y0   = pcy - 0.5 * span_y;
        for (uint32_t i = 0; i < n_act; i++)
        {
            long ix = lround(x0 + act_x[i] * px_x);
            long iy = lround(y0 + act_y[i] * px_y);
            if (ix < 0) ix = 0;
            if (ix >= (long) npx) ix = (long) npx - 1;
            if (iy < 0) iy = 0;
            if (iy >= (long) npy) iy = (long) npy - 1;
            act_isl_out[i] = pup_isl[(size_t) iy * npx + (size_t) ix];
        }
    }

    free(pup_isl);
    return n_isl;
}

static uint32_t mkdm_read_ref_nmodes(const char *raw_path)
{
    if (raw_path == NULL || raw_path[0] == '\0' || strcmp(raw_path, "none") == 0)
    {
        return 0u;
    }
    const char *path   = (raw_path[0] == '!') ? (raw_path + 1) : raw_path;
    fitsfile   *fptr   = NULL;
    int         status = 0;
    if (fits_open_file(&fptr, path, READONLY, &status) != 0)
    {
        return 0u;
    }
    int  naxis    = 0;
    long naxes[3] = { 1, 1, 1 };
    fits_get_img_dim(fptr, &naxis, &status);
    if (status == 0 && naxis == 3)
    {
        fits_get_img_size(fptr, 3, naxes, &status);
    }
    fits_close_file(fptr, &status);
    return (status == 0 && naxis == 3 && naxes[2] > 0) ? (uint32_t) naxes[2] : 0u;
}

static int mkdm_write_fits_3d(const char *raw_path,
                              const float *cube,
                              uint32_t    nx,
                              uint32_t    ny,
                              uint32_t    nz,
                              const char *basis_tag,
                              uint32_t    n_act,
                              float       L0_diam,
                              int         pin_tt,
                              uint32_t    n_islands,
                              uint32_t    n_null_pet,
                              uint32_t    n_pin_pet,
                              float       dm_orth_max,
                              float       dm_cond)
{
    char outpath[FUNCTION_PARAMETER_STRMAXLEN + 4];
    if (raw_path[0] == '!')
    {
        snprintf(outpath, sizeof(outpath), "%s", raw_path);
    }
    else
    {
        snprintf(outpath, sizeof(outpath), "!%s", raw_path);
    }

    fitsfile *fptr   = NULL;
    int       status = 0;
    if (fits_create_file(&fptr, outpath, &status) != 0)
    {
        fprintf(stderr, "[mkdmmodes] ERROR: cannot create FITS '%s' (cfitsio=%d)\n", outpath, status);
        return -1;
    }
    long naxes[3] = { (long) nx, (long) ny, (long) nz };
    fits_create_img(fptr, FLOAT_IMG, 3, naxes, &status);

    char btag[32];
    snprintf(btag, sizeof(btag), "%s", basis_tag);
    long  l_nact   = (long) n_act;
    long  l_tt     = (long) (pin_tt ? 1 : 0);
    long  l_npet   = (long) (n_null_pet > 0u ? 1 : 0);
    long  l_ppet   = (long) (n_pin_pet > 0u ? 1 : 0);
    long  l_nisl   = (long) n_islands;
    long  l_petcnt = (long) (n_pin_pet > 0u ? n_pin_pet : n_null_pet);
    long  l_petpin = (long) n_pin_pet;
    long  l_petnul = (long) n_null_pet;
    double d_l0  = (double) L0_diam;
    double d_ort = (double) dm_orth_max;
    double d_cnd = (double) dm_cond;

    fits_update_key(fptr, TSTRING, "CMBASIS", btag, "Control mode basis type", &status);
    fits_update_key(fptr, TLONG, "NACT_CTR", &l_nact, "Active controlled DM actuators", &status);
    fits_update_key(fptr, TDOUBLE, "L0_DIAM", &d_l0, "von Karman L0/D ratio", &status);
    fits_update_key(fptr, TLONG, "PIN_TT", &l_tt, "Modes 0-1 pinned to Tip/Tilt", &status);
    fits_update_key(fptr, TLONG, "NULLPET", &l_npet, "Pupil island-piston modes nulled", &status);
    fits_update_key(fptr, TLONG, "PINPET", &l_ppet, "Pupil island-piston modes pinned after TT", &status);
    fits_update_key(fptr, TLONG, "NISLANDS", &l_nisl, "Detected optical pupil islands", &status);
    fits_update_key(fptr, TLONG, "NPETALS", &l_petcnt, "Island-piston modes pinned or nulled", &status);
    fits_update_key(fptr, TLONG, "NPETPIN", &l_petpin, "Pinned island-piston mode count", &status);
    fits_update_key(fptr, TLONG, "NPETNULL", &l_petnul, "Nulled island-piston mode count", &status);
    fits_update_key(fptr, TDOUBLE, "DM_ORTH", &d_ort, "Max off-diag DM inner product", &status);
    fits_update_key(fptr, TDOUBLE, "DM_COND", &d_cnd, "DM basis condition number", &status);

    LONGLONG nelem = (LONGLONG) nx * (LONGLONG) ny * (LONGLONG) nz;
    fits_write_img(fptr, TFLOAT, 1, nelem, (void *) cube, &status);
    fits_close_file(fptr, &status);
    if (status != 0)
    {
        fprintf(stderr, "[mkdmmodes] ERROR: FITS write failed for '%s' (cfitsio=%d)\n", outpath, status);
        return -1;
    }
    return 0;
}

/**
 * @brief Append vector v[0..n-1] to orthonormal matrix U[0..p-1][0..n-1] via two-pass MGS.
 * @return 1 if accepted (norm > tol), 0 if linearly dependent.
 */
static int mkdm_mgs_append(double *U, uint32_t *p_io, uint32_t n, const double *v_in, double tol)
{
    uint32_t p   = *p_io;
    double  *dst = &U[(size_t) p * n];
    memcpy(dst, v_in, sizeof(double) * n);

    for (int pass = 0; pass < 2; pass++)
    {
        for (uint32_t c = 0; c < p; c++)
        {
            const double *uc  = &U[(size_t) c * n];
            double        dot = 0.0;
            for (uint32_t i = 0; i < n; i++)
            {
                dot += uc[i] * dst[i];
            }
            for (uint32_t i = 0; i < n; i++)
            {
                dst[i] -= dot * uc[i];
            }
        }
    }

    double norm2 = 0.0;
    for (uint32_t i = 0; i < n; i++)
    {
        norm2 += dst[i] * dst[i];
    }
    double norm = sqrt(norm2);
    if (norm <= tol)
    {
        return 0;
    }
    double inv = 1.0 / norm;
    for (uint32_t i = 0; i < n; i++)
    {
        dst[i] *= inv;
    }
    *p_io = p + 1u;
    return 1;
}

/**
 * @brief Symmetric subspace projection A <- (I - U U^T) A (I - U U^T) + pen * U U^T
 *
 * U is stored as p rows of length n (row-major [p x n], with orthonormal rows).
 * A is row-major [n x n] symmetric.
 */
static void mkdm_project_sym(double *A, const double *U, uint32_t n, uint32_t p, double pen)
{
    if (p == 0u)
    {
        return;
    }
    double *W = (double *) calloc((size_t) p * n, sizeof(double));
    double *M = (double *) calloc((size_t) p * p, sizeof(double));
    if (W == NULL || M == NULL)
    {
        free(W);
        free(M);
        return;
    }

    /* W = U * A  ([p x n] = [p x n] * [n x n]) */
#ifdef HAVE_BLAS
    cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, (int) p, (int) n, (int) n, 1.0, U,
                (int) n, A, (int) n, 0.0, W, (int) n);
    /* M = W * U^T  ([p x p]) */
    cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasTrans, (int) p, (int) p, (int) n, 1.0, W,
                (int) n, U, (int) n, 0.0, M, (int) p);
#else
#    pragma omp parallel for schedule(static)
    for (uint32_t r = 0; r < p; r++)
    {
        const double *ur = &U[(size_t) r * n];
        double       *wr = &W[(size_t) r * n];
        for (uint32_t j = 0; j < n; j++)
        {
            double s = 0.0;
            for (uint32_t k = 0; k < n; k++)
            {
                s += ur[k] * A[(size_t) k * n + j];
            }
            wr[j] = s;
        }
    }
    for (uint32_t r = 0; r < p; r++)
    {
        for (uint32_t c = 0; c < p; c++)
        {
            double s = 0.0;
            for (uint32_t k = 0; k < n; k++)
            {
                s += W[(size_t) r * n + k] * U[(size_t) c * n + k];
            }
            M[(size_t) r * p + c] = s;
        }
    }
#endif

    /* Add pen * I to M so that + U^T M U yields + U^T (U A U^T + pen I) U */
    for (uint32_t r = 0; r < p; r++)
    {
        M[(size_t) r * p + r] += pen;
    }

    /* Pre-multiply Z = M * U ([p x n]), then A += U^T Z - U^T W - W^T U */
    double *Z = (double *) calloc((size_t) p * n, sizeof(double));
    if (Z != NULL)
    {
        for (uint32_t r = 0; r < p; r++)
        {
            double *zr = &Z[(size_t) r * n];
            for (uint32_t c = 0; c < p; c++)
            {
                double        mrc = M[(size_t) r * p + c];
                const double *uc  = &U[(size_t) c * n];
                for (uint32_t j = 0; j < n; j++)
                {
                    zr[j] += mrc * uc[j];
                }
            }
        }
#ifdef HAVE_BLAS
        /* A <- A - U^T * W - W^T * U + U^T * Z  =  A + U^T * (Z - W) - W^T * U */
        for (size_t idx = 0; idx < (size_t) p * n; idx++)
        {
            Z[idx] -= W[idx];
        }
        cblas_dgemm(CblasRowMajor, CblasTrans, CblasNoTrans, (int) n, (int) n, (int) p, 1.0, U,
                    (int) n, Z, (int) n, 1.0, A, (int) n);
        cblas_dgemm(CblasRowMajor, CblasTrans, CblasNoTrans, (int) n, (int) n, (int) p, -1.0, W,
                    (int) n, U, (int) n, 1.0, A, (int) n);
#else
#    pragma omp parallel for schedule(static)
        for (uint32_t i = 0; i < n; i++)
        {
            double *ai = &A[(size_t) i * n];
            for (uint32_t j = i; j < n; j++)
            {
                double delta = 0.0;
                for (uint32_t r = 0; r < p; r++)
                {
                    double ui = U[(size_t) r * n + i];
                    double uj = U[(size_t) r * n + j];
                    double wi = W[(size_t) r * n + i];
                    double wj = W[(size_t) r * n + j];
                    double zj = Z[(size_t) r * n + j];
                    delta += ui * (zj - wj) - wi * uj;
                }
                double v = ai[j] + delta;
                ai[j]    = v;
                A[(size_t) j * n + i] = v;
            }
        }
#endif
        free(Z);
    }

    /* Enforce exact symmetry */
#pragma omp parallel for schedule(static)
    for (uint32_t i = 0; i < n; i++)
    {
        for (uint32_t j = i + 1u; j < n; j++)
        {
            double v              = 0.5 * (A[(size_t) i * n + j] + A[(size_t) j * n + i]);
            A[(size_t) i * n + j] = v;
            A[(size_t) j * n + i] = v;
        }
    }

    free(M);
    free(W);
}

/* ================================================================
 * 3.  COMPUTE ENTRY POINT
 * ============================================================= */

static errno_t mkdmmodes_run_once(void)
{
    double t0 = mkdm_wall_s();

    /* Normalize basis name to lowercase */
    char basis_lc[64];
    size_t blen = strlen(p_basis);
    if (blen >= sizeof(basis_lc))
    {
        blen = sizeof(basis_lc) - 1;
    }
    for (size_t i = 0; i < blen; i++)
    {
        basis_lc[i] = (char) tolower((unsigned char) p_basis[i]);
    }
    basis_lc[blen] = '\0';

    int is_fourier = 0;
    if (strcmp(basis_lc, "dm-fourier") == 0 || strcmp(basis_lc, "fourier") == 0 ||
        strcmp(basis_lc, "dm-lap") == 0)
    {
        is_fourier = 1;
    }
    else if (strcmp(basis_lc, "dm-kl") != 0 && strcmp(basis_lc, "kl") != 0)
    {
        fprintf(stderr,
                "[mkdmmodes] ERROR: unknown .basis='%s' (expected 'dm-kl' or 'dm-fourier')\n",
                p_basis);
        return RETURN_FAILURE;
    }

    if (p_null_petals != 0 && p_pin_petals != 0)
    {
        fprintf(stderr,
                "[mkdmmodes] ERROR: .null_petals and .pin_petals are mutually exclusive\n");
        return RETURN_FAILURE;
    }

    float   *mask_f = NULL;
    uint32_t nx     = 0;
    uint32_t ny     = 0;
    if (mkdm_read_fits_2d(p_indmmask, &mask_f, &nx, &ny) != 0)
    {
        return RETURN_FAILURE;
    }

    uint32_t npix  = nx * ny;
    uint32_t n_act = 0;
    for (uint32_t p = 0; p < npix; p++)
    {
        if (mask_f[p] > 0.5f)
        {
            n_act++;
        }
    }
    if (n_act < 8u)
    {
        fprintf(stderr, "[mkdmmodes] ERROR: too few active DM actuators (%u)\n", n_act);
        free(mask_f);
        return RETURN_FAILURE;
    }

    uint32_t *act_pix = (uint32_t *) malloc(sizeof(uint32_t) * n_act);
    double   *act_x   = (double *) malloc(sizeof(double) * n_act);
    double   *act_y   = (double *) malloc(sizeof(double) * n_act);
    if (act_pix == NULL || act_x == NULL || act_y == NULL)
    {
        free(mask_f);
        free(act_pix);
        free(act_x);
        free(act_y);
        return RETURN_FAILURE;
    }

    double min_x = (double) nx, max_x = 0.0;
    double min_y = (double) ny, max_y = 0.0;
    uint32_t k_act = 0;
    for (uint32_t iy = 0; iy < ny; iy++)
    {
        for (uint32_t ix = 0; ix < nx; ix++)
        {
            uint32_t p = iy * nx + ix;
            if (mask_f[p] > 0.5f)
            {
                act_pix[k_act] = p;
                act_x[k_act]   = (double) ix;
                act_y[k_act]   = (double) iy;
                if ((double) ix < min_x) min_x = (double) ix;
                if ((double) ix > max_x) max_x = (double) ix;
                if ((double) iy < min_y) min_y = (double) iy;
                if ((double) iy > max_y) max_y = (double) iy;
                k_act++;
            }
        }
    }
    free(mask_f);

    double cx = 0.5 * (double) (nx - 1u);
    double cy = 0.5 * (double) (ny - 1u);
    double D_pup = (double) p_pup_diam;
    if (D_pup <= 1.0)
    {
        double dx_span = (max_x - min_x) + 1.0;
        double dy_span = (max_y - min_y) + 1.0;
        D_pup          = (dx_span > dy_span) ? dx_span : dy_span;
    }

    /* Build orthonormal constrained subspace U_all:
     *   row 0              : piston
     *   rows 1, 2          : exact Tip (X-tilt) and Tilt (Y-tilt) if pin_tt == 1
     *   next <=MAX_ISLANDS : TT-orthogonal pupil island-piston modes if null_petals or pin_petals */
    const uint32_t MAX_ISLANDS = 32u;
    const uint32_t U_MAX_ROWS  = 3u + MAX_ISLANDS;
    double        *U_all       = (double *) calloc((size_t) U_MAX_ROWS * n_act, sizeof(double));
    double        *tmp_v       = (double *) malloc(sizeof(double) * n_act);
    if (U_all == NULL || tmp_v == NULL)
    {
        free(U_all);
        free(tmp_v);
        free(act_pix);
        free(act_x);
        free(act_y);
        return RETURN_FAILURE;
    }

    uint32_t p_all = 0;
    for (uint32_t i = 0; i < n_act; i++)
    {
        tmp_v[i] = 1.0;
    }
    (void) mkdm_mgs_append(U_all, &p_all, n_act, tmp_v, 1.0e-12);

    int      has_tt = 0;
    uint32_t tx_row = 0, ty_row = 0;
    if (p_pin_tt != 0)
    {
        for (uint32_t i = 0; i < n_act; i++)
        {
            tmp_v[i] = act_x[i] - cx;
        }
        if (mkdm_mgs_append(U_all, &p_all, n_act, tmp_v, 1.0e-9))
        {
            tx_row = p_all - 1u;
            for (uint32_t i = 0; i < n_act; i++)
            {
                tmp_v[i] = act_y[i] - cy;
            }
            if (mkdm_mgs_append(U_all, &p_all, n_act, tmp_v, 1.0e-9))
            {
                ty_row = p_all - 1u;
                has_tt = 1;
            }
        }
    }

    uint32_t pet_row0  = p_all;
    uint32_t n_pet     = 0;
    uint32_t n_islands = 0;
    int      has_inpup = (p_inpup[0] != '\0' && strcmp(p_inpup, "none") != 0);
    if (p_null_petals != 0 || p_pin_petals != 0)
    {
        uint8_t *act_isl = (uint8_t *) calloc(n_act, sizeof(uint8_t));
        if (act_isl != NULL)
        {
            /* 1. Preferred telescope-agnostic path: BFS connected-components on .inpup.
             *    When .inpup is valid and has 1 connected island (unobstructed/monolithic),
             *    n_islands==1 is authoritative -> 0 island-piston modes (never fall back!). */
            if (has_inpup)
            {
                n_islands = mkdm_label_actuators_from_pup(p_inpup, (double) p_dm_diam, D_pup, nx,
                                                          ny, act_x, act_y, n_act, MAX_ISLANDS,
                                                          act_isl);
            }

            /* 2. Fallback when .inpup is unset (or unreadable): BFS directly on indmmask */
            if (n_islands == 0u)
            {
                uint8_t *dm_bin = (uint8_t *) calloc(npix, sizeof(uint8_t));
                uint8_t *dm_isl = (uint8_t *) calloc(npix, sizeof(uint8_t));
                if (dm_bin != NULL && dm_isl != NULL)
                {
                    for (uint32_t i = 0; i < n_act; i++) dm_bin[act_pix[i]] = 1u;
                    uint32_t n_dm = mkdm_segment_binary_grid(dm_bin, nx, ny, MAX_ISLANDS, dm_isl);
                    if (n_dm >= 1u)
                    {
                        n_islands = n_dm;
                        for (uint32_t i = 0; i < n_act; i++) act_isl[i] = dm_isl[act_pix[i]];
                    }
                }
                free(dm_bin);
                free(dm_isl);
            }

            if (n_islands >= 2u)
            {
                for (uint32_t q = 1u; q <= n_islands && p_all < U_MAX_ROWS; q++)
                {
                    for (uint32_t i = 0; i < n_act; i++)
                    {
                        tmp_v[i] = (act_isl[i] == (uint8_t) q) ? 1.0 : 0.0;
                    }
                    if (mkdm_mgs_append(U_all, &p_all, n_act, tmp_v, 1.0e-6))
                    {
                        n_pet++;
                    }
                }
            }
            else if (p_null_petals != 0 && !has_inpup)
            {
                /* 3. Legacy fallback ONLY for .null_petals when .inpup is unset and dmmask is 1-connected */
                n_islands    = 4u;
                double slope = tan((double) p_spider_deg * M_PI / 180.0);
                for (int q = 0; q < 4 && p_all < U_MAX_ROWS; q++)
                {
                    for (uint32_t i = 0; i < n_act; i++)
                    {
                        double dx    = act_x[i] - cx;
                        double dy    = act_y[i] - cy;
                        int    is_ns = fabs(dx) < slope * fabs(dy);
                        int    qe    = (!is_ns) && (dx >= 0.0);
                        int    qw    = (!is_ns) && (dx < 0.0);
                        int    qn    = is_ns && (dy >= 0.0);
                        int    qs    = is_ns && (dy < 0.0);
                        int    in_q  = (q == 0) ? qe : ((q == 1) ? qn : ((q == 2) ? qw : qs));
                        tmp_v[i]     = in_q ? 1.0 : 0.0;
                    }
                    if (mkdm_mgs_append(U_all, &p_all, n_act, tmp_v, 1.0e-6))
                    {
                        n_pet++;
                    }
                }
            }
            free(act_isl);
        }
    }
    free(tmp_v);

    uint32_t n_null_pet = (p_null_petals != 0) ? n_pet : 0u;
    uint32_t n_pin_pet  = (p_pin_petals != 0) ? n_pet : 0u;

    /* Determine output mode count M */
    uint32_t n_keep_tt   = has_tt ? 2u : 0u;
    uint32_t n_keep_pin  = n_keep_tt + n_pin_pet;
    uint32_t max_avail   = (n_act > p_all) ? (n_act - p_all + n_keep_pin) : n_keep_pin;
    uint32_t target_mode = p_nbmode;
    if (target_mode == 0u)
    {
        uint32_t ref_m = mkdm_read_ref_nmodes(p_refcmdm);
        if (ref_m > 0u)
        {
            target_mode = ref_m;
        }
        else
        {
            double mf = (p_mode_frac > 0.10f && p_mode_frac <= 0.995f) ? (double) p_mode_frac : 0.88;
            target_mode = (uint32_t) lround(mf * (double) n_act);
        }
    }
    if (target_mode > max_avail)
    {
        target_mode = max_avail;
    }
    if (target_mode < n_keep_pin + 1u)
    {
        fprintf(stderr, "[mkdmmodes] ERROR: target_mode=%u too small (max_avail=%u)\n",
                target_mode, max_avail);
        free(U_all);
        free(act_pix);
        free(act_x);
        free(act_y);
        return RETURN_FAILURE;
    }

    double *A       = (double *) calloc((size_t) n_act * n_act, sizeof(double));
    double *eigvals = (double *) calloc(n_act, sizeof(double));
    if (A == NULL || eigvals == NULL)
    {
        fprintf(stderr, "[mkdmmodes] ERROR: failed to allocate %ux%u double operator\n", n_act, n_act);
        free(A);
        free(eigvals);
        free(U_all);
        free(act_pix);
        free(act_x);
        free(act_y);
        return RETURN_FAILURE;
    }

    double proj_pen = 0.0;
    if (!is_fourier)
    {
        /* Track B1: Exact von Karman pupil phase-covariance Karhunen-Loeve operator */
        double L0_ratio = (p_L0_diam > 0.1f) ? (double) p_L0_diam : 3.14465;
        double u_scale  = (2.0 * M_PI) / (D_pup * L0_ratio);
        double r_max    = hypot(max_x - min_x, max_y - min_y) + 1.0;

        vk_lut_t lut;
        if (mkdm_vk_lut_init(&lut, u_scale * r_max * 1.05, 8192) != 0)
        {
            free(A);
            free(eigvals);
            free(U_all);
            free(act_pix);
            free(act_x);
            free(act_y);
            return RETURN_FAILURE;
        }

#pragma omp parallel for schedule(static)
        for (uint32_t i = 0; i < n_act; i++)
        {
            double  xi = act_x[i];
            double  yi = act_y[i];
            double *ai = &A[(size_t) i * n_act];
            ai[i]      = 1.0;
            for (uint32_t j = i + 1u; j < n_act; j++)
            {
                double r = hypot(xi - act_x[j], yi - act_y[j]);
                double c = mkdm_vk_lut_eval(&lut, u_scale * r);
                ai[j]    = c;
                A[(size_t) j * n_act + i] = c;
            }
        }
        free(lut.vals);
        proj_pen = 0.0;
    }
    else
    {
        /* Track B2: Isotropic Gaussian-bridged DM graph Laplacian (bridges spider gaps smoothly) */
        double sigma   = (p_lap_sigma > 0.25f) ? (double) p_lap_sigma : 1.0;
        double rmax    = (p_lap_rmax >= 1.5f) ? (double) p_lap_rmax : 3.5;
        double rmax2   = rmax * rmax;
        double inv_2s2 = 0.5 / (sigma * sigma);

        double max_diag = 0.0;
#pragma omp parallel for schedule(static) reduction(max : max_diag)
        for (uint32_t i = 0; i < n_act; i++)
        {
            double  xi   = act_x[i];
            double  yi   = act_y[i];
            double *ai   = &A[(size_t) i * n_act];
            double  dsum = 0.0;
            for (uint32_t j = 0; j < n_act; j++)
            {
                if (j == i)
                {
                    continue;
                }
                double dx = xi - act_x[j];
                if (fabs(dx) > rmax)
                {
                    continue;
                }
                double dy = yi - act_y[j];
                double r2 = dx * dx + dy * dy;
                if (r2 <= rmax2)
                {
                    double w = exp(-r2 * inv_2s2);
                    ai[j]    = -w;
                    dsum    += w;
                }
            }
            ai[i] = dsum;
            if (dsum > max_diag)
            {
                max_diag = dsum;
            }
        }
        proj_pen = (max_diag > 1.0e-6) ? (20.0 * max_diag) : 100.0;
    }

    /* Canonicalize pinned island-piston basis via tiny projected eigenproblem
     * M_pet = U_pet * A * U_pet^T (rotation- and island-labeling-invariant for any K). */
    if (n_pin_pet >= 2u)
    {
        double *U_pet  = &U_all[(size_t) pet_row0 * n_act];
        double *W_pet  = (double *) calloc((size_t) n_pin_pet * n_act, sizeof(double));
        double *M_pet  = (double *) calloc((size_t) n_pin_pet * n_pin_pet, sizeof(double));
        double *ev_pet = (double *) calloc(n_pin_pet, sizeof(double));
        double *U_rot  = (double *) calloc((size_t) n_pin_pet * n_act, sizeof(double));
        if (W_pet != NULL && M_pet != NULL && ev_pet != NULL && U_rot != NULL)
        {
#ifdef HAVE_BLAS
            cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, (int) n_pin_pet, (int) n_act,
                        (int) n_act, 1.0, U_pet, (int) n_act, A, (int) n_act, 0.0, W_pet,
                        (int) n_act);
            cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasTrans, (int) n_pin_pet, (int) n_pin_pet,
                        (int) n_act, 1.0, W_pet, (int) n_act, U_pet, (int) n_act, 0.0, M_pet,
                        (int) n_pin_pet);
#else
            for (uint32_t r = 0; r < n_pin_pet; r++)
            {
                const double *ur = &U_pet[(size_t) r * n_act];
                double       *wr = &W_pet[(size_t) r * n_act];
                for (uint32_t j = 0; j < n_act; j++)
                {
                    double s = 0.0;
                    for (uint32_t k = 0; k < n_act; k++) s += ur[k] * A[(size_t) k * n_act + j];
                    wr[j] = s;
                }
            }
            for (uint32_t r = 0; r < n_pin_pet; r++)
            {
                for (uint32_t c = 0; c < n_pin_pet; c++)
                {
                    double s = 0.0;
                    for (uint32_t k = 0; k < n_act; k++)
                        s += W_pet[(size_t) r * n_act + k] * U_pet[(size_t) c * n_act + k];
                    M_pet[(size_t) r * n_pin_pet + c] = s;
                }
            }
#endif
            for (uint32_t r = 0; r < n_pin_pet; r++)
            {
                for (uint32_t c = r + 1u; c < n_pin_pet; c++)
                {
                    double v = 0.5 * (M_pet[(size_t) r * n_pin_pet + c] +
                                      M_pet[(size_t) c * n_pin_pet + r]);
                    M_pet[(size_t) r * n_pin_pet + c] = v;
                    M_pet[(size_t) c * n_pin_pet + r] = v;
                }
            }
            lapack_int pinfo = LAPACKE_dsyevd(LAPACK_ROW_MAJOR, 'V', 'U', (lapack_int) n_pin_pet,
                                              M_pet, (lapack_int) n_pin_pet, ev_pet);
            if (pinfo == 0)
            {
                /* dm-fourier: ascending Laplacian eigenvalue; dm-kl: descending KL variance */
                for (uint32_t k = 0; k < n_pin_pet; k++)
                {
                    uint32_t ecol = is_fourier ? k : (n_pin_pet - 1u - k);
                    double  *dst  = &U_rot[(size_t) k * n_act];
                    for (uint32_t r = 0; r < n_pin_pet; r++)
                    {
                        double        coeff = M_pet[(size_t) r * n_pin_pet + ecol];
                        const double *ur    = &U_pet[(size_t) r * n_act];
                        for (uint32_t i = 0; i < n_act; i++)
                        {
                            dst[i] += coeff * ur[i];
                        }
                    }
                }
                memcpy(U_pet, U_rot, sizeof(double) * (size_t) n_pin_pet * n_act);
            }
        }
        free(U_rot);
        free(ev_pet);
        free(M_pet);
        free(W_pet);
    }

    /* Project out {piston, [Tip, Tilt], [island-piston petals]} prior to full eigen-solve */
    mkdm_project_sym(A, U_all, n_act, p_all, proj_pen);

    /* Full symmetric eigendecomposition (eigenvalues returned in ascending order) */
    lapack_int info = LAPACKE_dsyevd(LAPACK_ROW_MAJOR, 'V', 'U', (lapack_int) n_act, A,
                                     (lapack_int) n_act, eigvals);
    if (info != 0)
    {
        fprintf(stderr, "[mkdmmodes] ERROR: LAPACKE_dsyevd failed (info=%d)\n", (int) info);
        free(A);
        free(eigvals);
        free(U_all);
        free(act_pix);
        free(act_x);
        free(act_y);
        return RETURN_FAILURE;
    }

    /* Assemble 3D output cube [nx, ny, target_mode] with exact unit RMS on active mask */
    float *cube = (float *) calloc((size_t) target_mode * npix, sizeof(float));
    if (cube == NULL)
    {
        free(A);
        free(eigvals);
        free(U_all);
        free(act_pix);
        free(act_x);
        free(act_y);
        return RETURN_FAILURE;
    }

    const double rms_scale = sqrt((double) n_act);
    uint32_t     out_m     = 0;

    if (has_tt)
    {
        const double *utx = &U_all[(size_t) tx_row * n_act];
        const double *uty = &U_all[(size_t) ty_row * n_act];
        /* Enforce positive +x / +y slope convention */
        double sgn_x = 0.0, sgn_y = 0.0;
        for (uint32_t i = 0; i < n_act; i++)
        {
            sgn_x += utx[i] * (act_x[i] - cx);
            sgn_y += uty[i] * (act_y[i] - cy);
        }
        double fx = (sgn_x < 0.0) ? -rms_scale : rms_scale;
        double fy = (sgn_y < 0.0) ? -rms_scale : rms_scale;
        float *m0 = &cube[(size_t) 0u * npix];
        float *m1 = &cube[(size_t) 1u * npix];
        for (uint32_t i = 0; i < n_act; i++)
        {
            m0[act_pix[i]] = (float) (fx * utx[i]);
            m1[act_pix[i]] = (float) (fy * uty[i]);
        }
        out_m = 2u;
    }

    if (n_pin_pet > 0u)
    {
        for (uint32_t k = 0; k < n_pin_pet; k++)
        {
            const double *up      = &U_all[(size_t) (pet_row0 + k) * n_act];
            double        max_abs = 0.0;
            double        max_val = 1.0;
            for (uint32_t i = 0; i < n_act; i++)
            {
                double av = fabs(up[i]);
                if (av > max_abs)
                {
                    max_abs = av;
                    max_val = up[i];
                }
            }
            double sgn = (max_val < 0.0) ? -rms_scale : rms_scale;
            float *dst = &cube[(size_t) (out_m + k) * npix];
            for (uint32_t i = 0; i < n_act; i++)
            {
                dst[act_pix[i]] = (float) (sgn * up[i]);
            }
        }
        out_m += n_pin_pet;
    }

    uint32_t n_rem = target_mode - out_m;
    for (uint32_t k = 0; k < n_rem; k++)
    {
        /* dm-kl: largest eigenvalues descending; dm-fourier: smallest eigenvalues ascending */
        uint32_t eig_col = is_fourier ? k : (n_act - 1u - k);
        /* Canonicalize sign: largest-magnitude active entry is positive */
        double max_abs = 0.0;
        double max_val = 1.0;
        for (uint32_t i = 0; i < n_act; i++)
        {
            double v  = A[(size_t) i * n_act + eig_col];
            double av = fabs(v);
            if (av > max_abs)
            {
                max_abs = av;
                max_val = v;
            }
        }
        double sgn = (max_val < 0.0) ? -rms_scale : rms_scale;
        float *dst = &cube[(size_t) (out_m + k) * npix];
        for (uint32_t i = 0; i < n_act; i++)
        {
            dst[act_pix[i]] = (float) (sgn * A[(size_t) i * n_act + eig_col]);
        }
    }

    /* Verify DM orthogonality across leading min(128, target_mode) modes */
    uint32_t n_chk    = (target_mode < 128u) ? target_mode : 128u;
    double   max_off  = 0.0;
    double   min_diag = 1.0e9, max_diag = 0.0;
    for (uint32_t a = 0; a < n_chk; a++)
    {
        const float *va = &cube[(size_t) a * npix];
        for (uint32_t b = a; b < n_chk; b++)
        {
            const float *vb = &cube[(size_t) b * npix];
            double       s  = 0.0;
            for (uint32_t i = 0; i < n_act; i++)
            {
                s += (double) va[act_pix[i]] * (double) vb[act_pix[i]];
            }
            s /= (double) n_act;
            if (a == b)
            {
                if (s < min_diag) min_diag = s;
                if (s > max_diag) max_diag = s;
            }
            else
            {
                double as = fabs(s);
                if (as > max_off) max_off = as;
            }
        }
    }

    float cond_est = (min_diag > 1.0e-12) ? (float) sqrt(max_diag / min_diag) : 1.0f;
    const char *tag = is_fourier ? "dm-fourier" : "dm-kl";

    int wr_rc = mkdm_write_fits_3d(p_outcmdm, cube, nx, ny, target_mode, tag, n_act, p_L0_diam,
                                   has_tt, n_islands, n_null_pet, n_pin_pet, (float) max_off,
                                   cond_est);

    double dt = mkdm_wall_s() - t0;
    o_nbmode      = target_mode;
    o_n_act       = n_act;
    o_n_islands   = n_islands;
    o_n_petals    = (n_pin_pet > 0u) ? n_pin_pet : n_null_pet;
    o_dm_orth_max = (float) max_off;
    o_dm_cond     = cond_est;
    o_solve_s     = (float) dt;

    printf("[mkdmmodes] basis=%s (%ux%u, n_act=%u, M=%u, pin_tt=%d, islands=%u, null_petals=%u, "
           "pin_petals=%u) DM_orth_max=%.2e DM_cond=%.5f in %.2fs -> %s\n",
           tag, nx, ny, n_act, target_mode, has_tt, n_islands, n_null_pet, n_pin_pet, max_off,
           (double) cond_est, dt, p_outcmdm);

    free(cube);
    free(A);
    free(eigvals);
    free(U_all);
    free(act_pix);
    free(act_x);
    free(act_y);

    return (wr_rc == 0) ? RETURN_SUCCESS : RETURN_FAILURE;
}

static errno_t mkdmmodes_compute(const MILK_RUNNABLE *self)
{
    errno_t rc = RETURN_SUCCESS;
    MILK_PROCINFO_INIT(self)
    MILK_PROCINFO_LOOPSTART(self)
    {
        rc = mkdmmodes_run_once();
        if (dcfpsptr != NULL)
        {
            fpsresync_modvar_to_fps(dcfpsptr, dcfpsbindings, dcfpsnbindings);
        }
        break;
    }
    MILK_PROCINFO_END(self)
    return rc;
}

const MILK_RUNNABLE runnable_computeCalib_mkdmmodes = {
    .kind = MILK_RUNNABLE_FPS,
    .app  = { .fps_name    = "mkdmmodes",
              .cmdkey      = "mkdmmodes",
              .description = "compute exact DM-orthogonal Track-B modal basis (dm-kl / dm-fourier)",
              .description_long =
                  "Compute exact DM-orthonormal, piston-free Karhunen-Loeve (dm-kl) or "
                  "isotropic graph-Laplacian Fourier (dm-fourier) control modes directly "
                  "on the active DM actuator mask for nonlinear wavefront-space WFS "
                  "reconstructors (pyWFSfft + R_null)." },
    .srcfile = __FILE__,
    MILK_PARAMS_REF(mkdmmodes),
    .compute = mkdmmodes_compute,
};
EXPORT_FPSEXEC(cacao, "cacaocc-mkdmmodes", runnable_computeCalib_mkdmmodes);
