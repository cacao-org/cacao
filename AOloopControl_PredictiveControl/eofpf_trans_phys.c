// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    eofpf_trans_phys.c
 * @brief   Multi-layer physical wind-speed-anchored Bayesian Gram prior for block-free
 *          [Self, Dx, Dy] translation-basis EOF predictive control.
 *
 * Precomputes each DM mode's exact 2D von Karman spectral power density |W_m(f)|^2 P_vK(f)
 * on a compact padded half-plane frequency grid (npad = 64..128) using the pupil-masked dual
 * modal basis W = (M M^T)^{-1} M. Whenever live mlt-windlayers updates arrive, 6 compact
 * BLAS SGEMMs evaluate the exact analytical multi-layer frozen-flow 3x3 lag cross-covariances
 * C_m(tau) = E[z_m(t+tau) z_m(t)^T] for z_m = [a_m, (Dx a)_m, (Dy a)_m]^T across all lags
 * tau = 0..P-1 and prediction horizons lat + (0..P-1), including static/LWE layer weights.
 *
 * During eofpf_trans_solve_all(), each mode blends empirical Gram G_emp with its noise-aware
 * multi-layer physics Gram G_phys_noisy (preserving each channel's empirical signal vs white
 * photon-noise floor), selected safely via leave-last-chunk-out OOS validation.
 */

// MILK_CMAKE_MANDATE_LAPACKE
// MILK_CMAKE_REQUEST_BLAS
// MILK_CMAKE_REQUEST_CFITSIO

#ifdef _OPENMP
#    include <omp.h>
#endif
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef USE_CFITSIO
#    include <fitsio.h>
#endif

#include "milk_blas_lapacke.h"
#include "AOloopControl_PredictiveControl/eofpf_trans.h"

#define TP_PI 3.14159265358979323846

static uint32_t tp_next_pow2(uint32_t v)
{
    uint32_t p = 64u;
    while (p < v && p < 128u)
    {
        p <<= 1;
    }
    return p;
}

static void tp_fft1d(double *re, double *im, uint32_t n)
{
    for (uint32_t i = 1u, j = 0u; i < n; i++)
    {
        uint32_t bit = n >> 1;
        for (; (j & bit) != 0u; bit >>= 1)
        {
            j ^= bit;
        }
        j ^= bit;
        if (i < j)
        {
            double tr = re[i];
            double ti = im[i];
            re[i]     = re[j];
            im[i]     = im[j];
            re[j]     = tr;
            im[j]     = ti;
        }
    }
    for (uint32_t len = 2u; len <= n; len <<= 1)
    {
        double   ang = -2.0 * TP_PI / (double) len;
        double   wlr = cos(ang);
        double   wli = sin(ang);
        uint32_t h   = len >> 1;
        for (uint32_t i = 0u; i < n; i += len)
        {
            double wr = 1.0;
            double wi = 0.0;
            for (uint32_t j = 0u; j < h; j++)
            {
                uint32_t u  = i + j;
                uint32_t v  = u + h;
                double   vr = re[v] * wr - im[v] * wi;
                double   vi = re[v] * wi + im[v] * wr;
                re[v]       = re[u] - vr;
                im[v]       = im[u] - vi;
                re[u]      += vr;
                im[u]      += vi;
                double nwr  = wr * wlr - wi * wli;
                wi          = wr * wli + wi * wlr;
                wr          = nwr;
            }
        }
    }
}

static void tp_fft2d(double *re, double *im, uint32_t n)
{
    for (uint32_t y = 0u; y < n; y++)
    {
        tp_fft1d(re + (size_t) y * n, im + (size_t) y * n, n);
    }
    double col_r[128];
    double col_i[128];
    for (uint32_t x = 0u; x < n; x++)
    {
        for (uint32_t y = 0u; y < n; y++)
        {
            col_r[y] = re[(size_t) y * n + x];
            col_i[y] = im[(size_t) y * n + x];
        }
        tp_fft1d(col_r, col_i, n);
        for (uint32_t y = 0u; y < n; y++)
        {
            re[(size_t) y * n + x] = col_r[y];
            im[(size_t) y * n + x] = col_i[y];
        }
    }
}

#ifdef USE_CFITSIO
static int tp_read_mask_2d(const char *path, uint32_t nx_exp, uint32_t ny_exp, uint8_t *mask_out)
{
    if (path == NULL || path[0] == '\0')
    {
        return 0;
    }
    fitsfile *fptr   = NULL;
    int       status = 0;
    if (fits_open_file(&fptr, path, READONLY, &status) != 0)
    {
        return 0;
    }
    int  naxis   = 0;
    long naxes[3] = { 1, 1, 1 };
    fits_get_img_dim(fptr, &naxis, &status);
    fits_get_img_size(fptr, 3, naxes, &status);
    if (status != 0 || naxis < 2 || (uint32_t) naxes[0] != nx_exp ||
        (uint32_t) naxes[1] != ny_exp)
    {
        status = 0;
        fits_close_file(fptr, &status);
        return 0;
    }
    size_t npix = (size_t) nx_exp * ny_exp;
    float *buf  = (float *) malloc(sizeof(float) * npix);
    if (!buf)
    {
        status = 0;
        fits_close_file(fptr, &status);
        return 0;
    }
    int anynul = 0;
    fits_read_img(fptr, TFLOAT, 1, (LONGLONG) npix, NULL, buf, &anynul, &status);
    int cstat = 0;
    fits_close_file(fptr, &cstat);
    if (status != 0)
    {
        free(buf);
        return 0;
    }
    uint32_t active = 0u;
    for (size_t i = 0; i < npix; i++)
    {
        uint8_t on  = (isfinite(buf[i]) && buf[i] > 0.5f) ? 1u : 0u;
        mask_out[i] = on;
        active     += on;
    }
    free(buf);
    return (active >= 16u) ? 1 : 0;
}
#endif

void eofpf_trans_phys_free(EOFPF_TRANS_PHYS *tp)
{
    if (tp == NULL)
    {
        return;
    }
    free(tp->sm_unit);
    free(tp->fx);
    free(tp->fy);
    free(tp->wx_act);
    free(tp->wy_act);
    free(tp->c_ss);
    free(tp->c_sx);
    free(tp->c_sy);
    free(tp->c_xx);
    free(tp->c_xy);
    free(tp->c_yy);
    free(tp->c_vs);
    free(tp->c_vx);
    free(tp->c_vy);
    memset(tp, 0, sizeof(*tp));
}

int eofpf_trans_phys_init(EOFPF_TRANS_PHYS *tp,
                          const char       *dmmodes_path,
                          const char       *dmmask_path,
                          uint32_t          eff_modes,
                          uint32_t          P,
                          float             pup_diam,
                          float             dm_dx,
                          float             l0_m)
{
    if (tp == NULL)
    {
        return -1;
    }
    eofpf_trans_phys_free(tp);
    if (dmmodes_path == NULL || dmmodes_path[0] == '\0' || eff_modes == 0u || P == 0u)
    {
        return -1;
    }

#ifdef USE_CFITSIO
    fitsfile *fptr   = NULL;
    int       status = 0;
    if (fits_open_file(&fptr, dmmodes_path, READONLY, &status) != 0)
    {
        return -1;
    }
    int  naxis    = 0;
    long naxes[4] = { 1, 1, 1, 1 };
    fits_get_img_dim(fptr, &naxis, &status);
    fits_get_img_size(fptr, 4, naxes, &status);
    if (status != 0 || naxis != 3 || naxes[0] < 4 || naxes[1] < 4 || naxes[2] < 2)
    {
        status = 0;
        fits_close_file(fptr, &status);
        return -1;
    }

    uint32_t nx    = (uint32_t) naxes[0];
    uint32_t ny    = (uint32_t) naxes[1];
    uint32_t Mfile = (uint32_t) naxes[2];
    uint32_t M     = (eff_modes < Mfile) ? eff_modes : Mfile;
    size_t   ngrid = (size_t) nx * ny;

    float *raw = (float *) malloc(sizeof(float) * (size_t) M * ngrid);
    if (!raw)
    {
        status = 0;
        fits_close_file(fptr, &status);
        return -1;
    }
    int anynul = 0;
    fits_read_img(fptr, TFLOAT, 1, (LONGLONG) ((size_t) M * ngrid), NULL, raw, &anynul, &status);
    int cstat = 0;
    fits_close_file(fptr, &cstat);
    if (status != 0)
    {
        free(raw);
        return -1;
    }

    /* 1. Determine active pupil mask */
    uint8_t *mask = (uint8_t *) calloc(ngrid, sizeof(uint8_t));
    if (!mask)
    {
        free(raw);
        return -1;
    }
    int got_mask = tp_read_mask_2d(dmmask_path, nx, ny, mask);
    if (!got_mask)
    {
        const char *slash = strrchr(dmmodes_path, '/');
        if (slash != NULL)
        {
            char   sib[1024];
            size_t dlen = (size_t) (slash - dmmodes_path);
            if (dlen + 16u < sizeof(sib))
            {
                memcpy(sib, dmmodes_path, dlen);
                snprintf(sib + dlen, sizeof(sib) - dlen, "/dmmask.fits");
                got_mask = tp_read_mask_2d(sib, nx, ny, mask);
            }
        }
    }
    if (!got_mask)
    {
        for (size_t p = 0; p < ngrid; p++)
        {
            float mx = 0.0f;
            for (uint32_t m = 0u; m < M; m++)
            {
                float av = fabsf(raw[(size_t) m * ngrid + p]);
                if (av > mx)
                {
                    mx = av;
                }
            }
            mask[p] = (mx > 1.0e-6f) ? 1u : 0u;
        }
    }

    uint32_t npix = 0u;
    for (size_t p = 0; p < ngrid; p++)
    {
        npix += mask[p];
    }
    if (npix < 16u)
    {
        free(mask);
        free(raw);
        return -1;
    }

    uint32_t *iy_m  = (uint32_t *) malloc(sizeof(uint32_t) * npix);
    uint32_t *ix_m  = (uint32_t *) malloc(sizeof(uint32_t) * npix);
    double   *M_pup = (double *) malloc(sizeof(double) * (size_t) M * npix);
    double   *G_mm  = (double *) calloc((size_t) M * M, sizeof(double));
    if (!iy_m || !ix_m || !M_pup || !G_mm)
    {
        free(G_mm);
        free(M_pup);
        free(ix_m);
        free(iy_m);
        free(mask);
        free(raw);
        return -1;
    }

    uint32_t pi = 0u;
    for (uint32_t y = 0u; y < ny; y++)
    {
        for (uint32_t x = 0u; x < nx; x++)
        {
            size_t p = (size_t) y * nx + x;
            if (mask[p])
            {
                iy_m[pi] = y;
                ix_m[pi] = x;
                for (uint32_t m = 0u; m < M; m++)
                {
                    float v = raw[(size_t) m * ngrid + p];
                    M_pup[(size_t) m * npix + pi] = isfinite(v) ? (double) v : 0.0;
                }
                pi++;
            }
        }
    }
    free(mask);
    free(raw);

    /* 2. Exact pupil-masked dual basis: (M_pup M_pup^T + eps I) W_pup = M_pup */
    cblas_dsyrk(CblasRowMajor, CblasUpper, CblasNoTrans, (int) M, (int) npix, 1.0, M_pup,
                (int) npix, 0.0, G_mm, (int) M);
    double tr = 0.0;
    for (uint32_t m = 0u; m < M; m++)
    {
        tr += G_mm[(size_t) m * M + m];
    }
    double eps = 1.0e-6 * (tr / (double) M);
    if (eps < 1.0e-12)
    {
        eps = 1.0e-12;
    }
    for (uint32_t m = 0u; m < M; m++)
    {
        G_mm[(size_t) m * M + m] += eps;
    }

    lapack_int info = LAPACKE_dposv(LAPACK_ROW_MAJOR, 'U', (lapack_int) M, (lapack_int) npix, G_mm,
                                    (lapack_int) M, M_pup, (lapack_int) npix);
    free(G_mm);
    if (info != 0)
    {
        fprintf(stderr, "mkEOFPF(trans_phys): dual basis Cholesky failed (info=%d)\n", (int) info);
        free(M_pup);
        free(ix_m);
        free(iy_m);
        return -1;
    }
    /* M_pup now holds the dual basis W_pup [M x npix] */

    /* 3. Half-plane frequency grid and von Karman PSD */
    uint32_t max_side = (nx > ny) ? nx : ny;
    uint32_t npad     = tp_next_pow2(max_side);
    uint32_t nh       = npad / 2u + 1u;
    uint32_t nf       = npad * nh;
    uint32_t two_p    = 2u * P;

    double dx = (dm_dx > 1.0e-6f)
                    ? (double) dm_dx
                    : (((pup_diam > 0.1f) ? (double) pup_diam : 8.0) / (double) max_side);
    double l0 = (l0_m > 0.5f) ? (double) l0_m : 25.0;

    tp->n_modes = M;
    tp->P       = P;
    tp->npad    = npad;
    tp->nf      = nf;
    tp->dx      = dx;
    tp->l0_m    = l0;
    tp->sm_unit = (float *) malloc(sizeof(float) * (size_t) M * nf);
    tp->fx      = (double *) malloc(sizeof(double) * nf);
    tp->fy      = (double *) malloc(sizeof(double) * nf);
    tp->wx_act  = (double *) malloc(sizeof(double) * nf);
    tp->wy_act  = (double *) malloc(sizeof(double) * nf);
    tp->c_ss    = (float *) calloc((size_t) M * two_p, sizeof(float));
    tp->c_sx    = (float *) calloc((size_t) M * two_p, sizeof(float));
    tp->c_sy    = (float *) calloc((size_t) M * two_p, sizeof(float));
    tp->c_xx    = (float *) calloc((size_t) M * two_p, sizeof(float));
    tp->c_xy    = (float *) calloc((size_t) M * two_p, sizeof(float));
    tp->c_yy    = (float *) calloc((size_t) M * two_p, sizeof(float));
    tp->c_vs    = (float *) calloc((size_t) M * P, sizeof(float));
    tp->c_vx    = (float *) calloc((size_t) M * P, sizeof(float));
    tp->c_vy    = (float *) calloc((size_t) M * P, sizeof(float));
    double *psd = (double *) malloc(sizeof(double) * nf);

    if (!tp->sm_unit || !tp->fx || !tp->fy || !tp->wx_act || !tp->wy_act || !tp->c_ss ||
        !tp->c_sx || !tp->c_sy || !tp->c_xx || !tp->c_xy || !tp->c_yy || !tp->c_vs ||
        !tp->c_vx || !tp->c_vy || !psd)
    {
        free(psd);
        free(M_pup);
        free(ix_m);
        free(iy_m);
        eofpf_trans_phys_free(tp);
        return -1;
    }

    double df    = 1.0 / ((double) npad * dx);
    double invl2 = 1.0 / (l0 * l0);
    for (uint32_t ky = 0u; ky < npad; ky++)
    {
        int    iy = (ky <= npad / 2u) ? (int) ky : ((int) ky - (int) npad);
        double fy = (double) iy * df;
        for (uint32_t kx = 0u; kx < nh; kx++)
        {
            double   fx   = (double) kx * df;
            uint32_t fidx = ky * nh + kx;
            double   fr2  = fx * fx + fy * fy;
            double   wsym = (kx == 0u || kx == npad / 2u) ? 1.0 : 2.0;
            tp->fx[fidx]     = fx;
            tp->fy[fidx]     = fy;
            tp->wx_act[fidx] = 2.0 * TP_PI * fx * dx;
            tp->wy_act[fidx] = 2.0 * TP_PI * fy * dx;
            psd[fidx] = (ky == 0u && kx == 0u) ? 0.0 : (wsym * pow(fr2 + invl2, -11.0 / 6.0));
        }
    }

    /* 4. 2D FFT each dual mode -> normalized von Karman modal power density sm_unit[M x nf] */
#pragma omp parallel
    {
        double *re = (double *) malloc(sizeof(double) * (size_t) npad * npad);
        double *im = (double *) malloc(sizeof(double) * (size_t) npad * npad);
        if (re && im)
        {
#pragma omp for schedule(static)
            for (uint32_t m = 0u; m < M; m++)
            {
                memset(re, 0, sizeof(double) * (size_t) npad * npad);
                memset(im, 0, sizeof(double) * (size_t) npad * npad);
                const double *wm = &M_pup[(size_t) m * npix];
                for (uint32_t p = 0u; p < npix; p++)
                {
                    if (iy_m[p] < npad && ix_m[p] < npad)
                    {
                        re[(size_t) iy_m[p] * npad + ix_m[p]] = wm[p];
                    }
                }
                tp_fft2d(re, im, npad);
                float *dst  = &tp->sm_unit[(size_t) m * nf];
                double ctot = 0.0;
                for (uint32_t ky = 0u; ky < npad; ky++)
                {
                    for (uint32_t kx = 0u; kx < nh; kx++)
                    {
                        size_t   gidx = (size_t) ky * npad + kx;
                        uint32_t fidx = ky * nh + kx;
                        double   pwr  = (re[gidx] * re[gidx] + im[gidx] * im[gidx]) * psd[fidx];
                        dst[fidx]     = (float) pwr;
                        ctot         += pwr;
                    }
                }
                float inv_c = (ctot > 1.0e-30) ? (float) (1.0 / ctot) : 0.0f;
                for (uint32_t f = 0u; f < nf; f++)
                {
                    dst[f] *= inv_c;
                }
            }
        }
        free(im);
        free(re);
    }

    free(psd);
    free(M_pup);
    free(ix_m);
    free(iy_m);
    tp->up_bw_hz = 0.0;
    tp->up_lat_s = 0.0025;
    tp->up_floor = 0.04;
    tp->ready    = 1;
    return 1;
#else
    (void) pup_diam;
    (void) dm_dx;
    (void) l0_m;
    return -1;
#endif
}

void eofpf_trans_phys_set_upstream(EOFPF_TRANS_PHYS *tp, double up_bw_hz, double up_lat_s)
{
    if (tp == NULL)
    {
        return;
    }
    if (!isfinite(up_bw_hz) || up_bw_hz <= 0.5)
    {
        tp->up_bw_hz = 0.0;
    }
    else
    {
        tp->up_bw_hz = (up_bw_hz > 500.0) ? 500.0 : up_bw_hz;
    }
    if (!isfinite(up_lat_s) || up_lat_s < 0.0)
    {
        tp->up_lat_s = 0.0025;
    }
    else
    {
        tp->up_lat_s = (up_lat_s > 0.05) ? 0.05 : up_lat_s;
    }
    if (tp->up_floor <= 1.0e-4 || tp->up_floor > 0.5)
    {
        tp->up_floor = 0.04;
    }
}

/* Upstream Stage-1 closed-loop rejection power |S_1(nu)|^2 + floor at Taylor freq nu = f.v */
static inline double tp_upstream_rej_pwr(double nu_hz,
                                         double fc_hz,
                                         double tau_s,
                                         double floor_p)
{
    if (fc_hz <= 0.0)
    {
        return 1.0;
    }
    double nu = fabs(nu_hz);
    if (nu < 1.0e-6)
    {
        return floor_p;
    }
    double g     = fc_hz / nu;
    double theta = 2.0 * TP_PI * nu * tau_s;
    double re    = 1.0 - g * sin(theta);
    double im    = -g * cos(theta);
    double den   = re * re + im * im;
    /* Cap Stage-1 waterbed overshoot cleanly at +4 dB (2.5x power) */
    double s2 = (den > 0.4) ? (1.0 / den) : 2.5;
    return floor_p + s2;
}

static int tp_compute_lag_covs(EOFPF_TRANS_PHYS *tp,
                               const double     *vx,
                               const double     *vy,
                               const double     *wt,
                               int               n_tot,
                               float             lat_fr,
                               float             frate_hz)
{
    uint32_t M     = tp->n_modes;
    uint32_t P     = tp->P;
    uint32_t two_p = 2u * P;
    uint32_t nf    = tp->nf;
    double   dt    = 1.0 / ((frate_hz > 1.0f) ? (double) frate_hz : 1000.0);
    double   lat   = (lat_fr > 0.01f && lat_fr < 64.0f) ? (double) lat_fr : 2.4;

    float *k_cos  = (float *) calloc((size_t) two_p * nf, sizeof(float));
    float *k_msin = (float *) calloc((size_t) two_p * nf, sizeof(float));
    float *k_vs   = (float *) calloc((size_t) P * nf, sizeof(float));
    float *k_vc   = (float *) calloc((size_t) P * nf, sizeof(float));
    float *k_work = (float *) malloc(sizeof(float) * (size_t) two_p * nf);
    if (!k_cos || !k_msin || !k_vs || !k_vc || !k_work)
    {
        free(k_work);
        free(k_vc);
        free(k_vs);
        free(k_msin);
        free(k_cos);
        return 0;
    }

    double taus[128];
    for (uint32_t k = 0u; k < P; k++)
    {
        taus[k]     = (double) k;
        taus[P + k] = lat + (double) k;
    }

    double up_bw = tp->up_bw_hz;
    double up_lt = tp->up_lat_s;
    double up_fl = (tp->up_floor > 1.0e-4) ? tp->up_floor : 0.04;

#pragma omp parallel for schedule(static)
    for (uint32_t t = 0u; t < two_p; t++)
    {
        double tau = taus[t];
        double env = exp(-fabs(tau) * dt / 0.25);
        float *rc  = &k_cos[(size_t) t * nf];
        float *rs  = &k_msin[(size_t) t * nf];
        float *rvs = (t >= P) ? &k_vs[(size_t) (t - P) * nf] : NULL;
        float *rvc = (t >= P) ? &k_vc[(size_t) (t - P) * nf] : NULL;
        for (uint32_t f = 0u; f < nf; f++)
        {
            double fxf = tp->fx[f];
            double fyf = tp->fy[f];
            double cs  = 0.0;
            double ms  = 0.0;
            double vs  = 0.0;
            double vc  = 0.0;
            for (int l = 0; l < n_tot; l++)
            {
                double nu  = fxf * vx[l] + fyf * vy[l];
                double sl  = tp_upstream_rej_pwr(nu, up_bw, up_lt, up_fl);
                double wl  = wt[l] * sl;
                double om  = 2.0 * TP_PI * nu * dt;
                double ang = tau * om;
                double ca  = cos(ang);
                double sa  = sin(ang);
                cs        += wl * ca;
                ms        -= wl * sa;
                if (rvs != NULL)
                {
                    vs -= wl * om * sa;
                    vc -= wl * om * ca;
                }
            }
            rc[f] = (float) (env * cs);
            rs[f] = (float) (env * ms);
            if (rvs != NULL)
            {
                rvs[f] = (float) (env * vs);
                rvc[f] = (float) (env * vc);
            }
        }
    }

    /* 6 compact SGEMMs: sm_unit[M x nf] @ kern[two_p x nf]^T -> [M x two_p] */
    cblas_sgemm(CblasRowMajor, CblasNoTrans, CblasTrans, (int) M, (int) two_p, (int) nf, 1.0f,
                tp->sm_unit, (int) nf, k_cos, (int) nf, 0.0f, tp->c_ss, (int) two_p);

    for (uint32_t t = 0u; t < two_p; t++)
    {
        const float *src = &k_msin[(size_t) t * nf];
        float       *dst = &k_work[(size_t) t * nf];
        for (uint32_t f = 0u; f < nf; f++)
        {
            dst[f] = src[f] * (float) tp->wx_act[f];
        }
    }
    cblas_sgemm(CblasRowMajor, CblasNoTrans, CblasTrans, (int) M, (int) two_p, (int) nf, 1.0f,
                tp->sm_unit, (int) nf, k_work, (int) nf, 0.0f, tp->c_sx, (int) two_p);

    for (uint32_t t = 0u; t < two_p; t++)
    {
        const float *src = &k_msin[(size_t) t * nf];
        float       *dst = &k_work[(size_t) t * nf];
        for (uint32_t f = 0u; f < nf; f++)
        {
            dst[f] = src[f] * (float) tp->wy_act[f];
        }
    }
    cblas_sgemm(CblasRowMajor, CblasNoTrans, CblasTrans, (int) M, (int) two_p, (int) nf, 1.0f,
                tp->sm_unit, (int) nf, k_work, (int) nf, 0.0f, tp->c_sy, (int) two_p);

    for (uint32_t t = 0u; t < two_p; t++)
    {
        const float *src = &k_cos[(size_t) t * nf];
        float       *dst = &k_work[(size_t) t * nf];
        for (uint32_t f = 0u; f < nf; f++)
        {
            double wx = tp->wx_act[f];
            dst[f]    = src[f] * (float) (wx * wx);
        }
    }
    cblas_sgemm(CblasRowMajor, CblasNoTrans, CblasTrans, (int) M, (int) two_p, (int) nf, 1.0f,
                tp->sm_unit, (int) nf, k_work, (int) nf, 0.0f, tp->c_xx, (int) two_p);

    for (uint32_t t = 0u; t < two_p; t++)
    {
        const float *src = &k_cos[(size_t) t * nf];
        float       *dst = &k_work[(size_t) t * nf];
        for (uint32_t f = 0u; f < nf; f++)
        {
            dst[f] = src[f] * (float) (tp->wx_act[f] * tp->wy_act[f]);
        }
    }
    cblas_sgemm(CblasRowMajor, CblasNoTrans, CblasTrans, (int) M, (int) two_p, (int) nf, 1.0f,
                tp->sm_unit, (int) nf, k_work, (int) nf, 0.0f, tp->c_xy, (int) two_p);

    for (uint32_t t = 0u; t < two_p; t++)
    {
        const float *src = &k_cos[(size_t) t * nf];
        float       *dst = &k_work[(size_t) t * nf];
        for (uint32_t f = 0u; f < nf; f++)
        {
            double wy = tp->wy_act[f];
            dst[f]    = src[f] * (float) (wy * wy);
        }
    }
    cblas_sgemm(CblasRowMajor, CblasNoTrans, CblasTrans, (int) M, (int) two_p, (int) nf, 1.0f,
                tp->sm_unit, (int) nf, k_work, (int) nf, 0.0f, tp->c_yy, (int) two_p);

    /* 3 compact velocity SGEMMs: E[a_dot(t+lat+k)*dt * (a, Dx, Dy)(t)] -> [M x P] */
    cblas_sgemm(CblasRowMajor, CblasNoTrans, CblasTrans, (int) M, (int) P, (int) nf, 1.0f,
                tp->sm_unit, (int) nf, k_vs, (int) nf, 0.0f, tp->c_vs, (int) P);

    for (uint32_t k = 0u; k < P; k++)
    {
        const float *src = &k_vc[(size_t) k * nf];
        float       *dst = &k_work[(size_t) k * nf];
        for (uint32_t f = 0u; f < nf; f++)
        {
            dst[f] = src[f] * (float) tp->wx_act[f];
        }
    }
    cblas_sgemm(CblasRowMajor, CblasNoTrans, CblasTrans, (int) M, (int) P, (int) nf, 1.0f,
                tp->sm_unit, (int) nf, k_work, (int) nf, 0.0f, tp->c_vx, (int) P);

    for (uint32_t k = 0u; k < P; k++)
    {
        const float *src = &k_vc[(size_t) k * nf];
        float       *dst = &k_work[(size_t) k * nf];
        for (uint32_t f = 0u; f < nf; f++)
        {
            dst[f] = src[f] * (float) tp->wy_act[f];
        }
    }
    cblas_sgemm(CblasRowMajor, CblasNoTrans, CblasTrans, (int) M, (int) P, (int) nf, 1.0f,
                tp->sm_unit, (int) nf, k_work, (int) nf, 0.0f, tp->c_vy, (int) P);

    /* Renormalize each mode to unit lag-0 residual variance when upstream S_1(f.v) is active */
    if (up_bw > 0.0)
    {
#pragma omp parallel for schedule(static)
        for (uint32_t m = 0u; m < M; m++)
        {
            size_t off  = (size_t) m * two_p;
            size_t offv = (size_t) m * P;
            float  c0   = tp->c_ss[off];
            if (c0 > 1.0e-18f && isfinite(c0))
            {
                float inv = 1.0f / c0;
                for (uint32_t t = 0u; t < two_p; t++)
                {
                    tp->c_ss[off + t] *= inv;
                    tp->c_sx[off + t] *= inv;
                    tp->c_sy[off + t] *= inv;
                    tp->c_xx[off + t] *= inv;
                    tp->c_xy[off + t] *= inv;
                    tp->c_yy[off + t] *= inv;
                }
                for (uint32_t k = 0u; k < P; k++)
                {
                    tp->c_vs[offv + k] *= inv;
                    tp->c_vx[offv + k] *= inv;
                    tp->c_vy[offv + k] *= inv;
                }
            }
        }
    }

    free(k_work);
    free(k_vc);
    free(k_vs);
    free(k_msin);
    free(k_cos);
    return 1;
}

int eofpf_trans_phys_update_bulk_vel(EOFPF_TRANS_PHYS *tp,
                                     double            vx_mps,
                                     double            vy_mps,
                                     float             lat_fr,
                                     float             frate_hz)
{
    if (tp == NULL || !tp->ready || tp->has_wl_layers || !isfinite(vx_mps) || !isfinite(vy_mps))
    {
        return 0;
    }
    double spd = hypot(vx_mps, vy_mps);
    if (spd > 60.0)
    {
        double sc = 60.0 / spd;
        vx_mps   *= sc;
        vy_mps   *= sc;
    }
    double vx[1] = { vx_mps };
    double vy[1] = { vy_mps };
    double wt[1] = { 1.0 };
    if (!tp_compute_lag_covs(tp, vx, vy, wt, 1, lat_fr, frate_hz))
    {
        return 0;
    }
    tp->vbar_x      = vx_mps;
    tp->vbar_y      = vy_mps;
    tp->v_std       = 0.0;
    tp->static_frac = (spd < 0.15) ? 1.0 : 0.0;
    tp->n_layers    = (spd < 0.15) ? 0 : 1;
    tp->has_layers  = 1;
    return 1;
}

int eofpf_trans_phys_update_layers(EOFPF_TRANS_PHYS *tp,
                                   const float      *wl_tbl,
                                   uint32_t          ncol,
                                   uint32_t          nrow,
                                   float             lat_fr,
                                   float             frate_hz,
                                   int              *wind_switched_out)
{
    if (wind_switched_out != NULL)
    {
        *wind_switched_out = 0;
    }
    if (tp == NULL || !tp->ready || wl_tbl == NULL || ncol < 16u || nrow == 0u)
    {
        return 0;
    }

    double   vx[EOFPF_MAX_WL_LAYER + 1u];
    double   vy[EOFPF_MAX_WL_LAYER + 1u];
    double   wt[EOFPF_MAX_WL_LAYER + 1u];
    int      nl     = 0;
    double   w_dyn  = 0.0;
    double   w_stat = 0.0;
    uint32_t nr     = (nrow < EOFPF_MAX_WL_LAYER) ? nrow : EOFPF_MAX_WL_LAYER;

    for (uint32_t r = 0u; r < nr; r++)
    {
        const float *row = wl_tbl + (size_t) r * ncol;
        if (row[15] < 0.5f)
        {
            continue;
        }
        double lx = (double) row[0];
        double ly = (double) row[1];
        double lw = (double) row[8]; /* frac_k */
        if (!isfinite(lw) || lw <= 0.005)
        {
            lw = (double) row[5]; /* pk_k fallback */
        }
        if (!isfinite(lx) || !isfinite(ly) || !isfinite(lw) || lw <= 0.005)
        {
            continue;
        }
        if (hypot(lx, ly) < 0.15)
        {
            w_stat += lw;
            continue;
        }
        vx[nl] = lx;
        vy[nl] = ly;
        wt[nl] = lw;
        w_dyn += lw;
        nl++;
    }
    if (nl == 0 && w_stat <= 0.005)
    {
        return 0;
    }

    double vbx  = 0.0;
    double vby  = 0.0;
    double vvar = 0.0;
    if (nl > 0 && w_dyn > 1.0e-12)
    {
        for (int l = 0; l < nl; l++)
        {
            double wn = wt[l] / w_dyn;
            vbx      += wn * vx[l];
            vby      += wn * vy[l];
        }
        for (int l = 0; l < nl; l++)
        {
            double wn  = wt[l] / w_dyn;
            double dxv = vx[l] - vbx;
            double dyv = vy[l] - vby;
            vvar      += wn * (dxv * dxv + dyv * dyv);
        }
    }

    if (tp->has_wl_layers && wind_switched_out != NULL)
    {
        double dv   = hypot(vbx - tp->vbar_x, vby - tp->vbar_y);
        double vref = hypot(tp->vbar_x, tp->vbar_y);
        double thr  = (3.0 > 0.25 * vref) ? 3.0 : (0.25 * vref);
        if (dv > thr)
        {
            *wind_switched_out = 1;
        }
    }

    double w_all = w_dyn + w_stat;
    double sfrac = (w_all > 1.0e-12) ? (w_stat / w_all) : 0.0;
    if (nl == 0)
    {
        sfrac = 1.0;
    }
    else if (sfrac > 0.95)
    {
        sfrac = 0.95;
    }

    /* Assemble final normalized layer list (moving layers + static layer at v=0) */
    int n_tot = 0;
    if (nl > 0 && w_dyn > 1.0e-12)
    {
        double scale_dyn = (1.0 - sfrac) / w_dyn;
        for (int l = 0; l < nl; l++)
        {
            wt[n_tot] = wt[l] * scale_dyn;
            n_tot++;
        }
    }
    if (sfrac > 1.0e-4 || n_tot == 0)
    {
        vx[n_tot] = 0.0;
        vy[n_tot] = 0.0;
        wt[n_tot] = (n_tot == 0) ? 1.0 : sfrac;
        n_tot++;
    }

    if (!tp_compute_lag_covs(tp, vx, vy, wt, n_tot, lat_fr, frate_hz))
    {
        return 0;
    }

    tp->vbar_x        = vbx;
    tp->vbar_y        = vby;
    tp->v_std         = sqrt(vvar);
    tp->static_frac   = sfrac;
    tp->n_layers      = nl;
    tp->has_layers    = 1;
    tp->has_wl_layers = 1;
    return 1;
}

int eofpf_trans_phys_assemble_mode(const EOFPF_TRANS_PHYS *tp,
                                   uint32_t                m,
                                   const double           *G_emp_m,
                                   uint32_t                ld_emp,
                                   double                  w_emp,
                                   double                 *G_phys_out,
                                   double                 *R_phys_out)
{
    if (tp == NULL || !tp->has_layers || m >= tp->n_modes || G_emp_m == NULL ||
        G_phys_out == NULL || R_phys_out == NULL || w_emp <= 1.0e-9)
    {
        return 0;
    }

    uint32_t P     = tp->P;
    uint32_t D_m   = 3u * P;
    uint32_t two_p = 2u * P;
    size_t   off   = (size_t) m * two_p;

    const float *css = &tp->c_ss[off];
    const float *csx = &tp->c_sx[off];
    const float *csy = &tp->c_sy[off];
    const float *cxx = &tp->c_xx[off];
    const float *cxy = &tp->c_xy[off];
    const float *cyy = &tp->c_yy[off];

    double inv_w = 1.0 / w_emp;
    double c0_s  = G_emp_m[0] * inv_w;
    if (!isfinite(c0_s) || c0_s <= 1.0e-18)
    {
        return 0;
    }
    double r1_s = (P > 1u) ? (G_emp_m[1] * inv_w) : c0_s;
    double c0_x = G_emp_m[(size_t) P * ld_emp + P] * inv_w;
    double r1_x = (P > 1u) ? (G_emp_m[(size_t) P * ld_emp + P + 1u] * inv_w) : c0_x;
    double c0_y = G_emp_m[(size_t) (2u * P) * ld_emp + (2u * P)] * inv_w;
    double r1_y = (P > 1u) ? (G_emp_m[(size_t) (2u * P) * ld_emp + (2u * P) + 1u] * inv_w) : c0_y;
    if (c0_x < 0.0)
    {
        c0_x = 0.0;
    }
    if (c0_y < 0.0)
    {
        c0_y = 0.0;
    }

    /* Split signal vs white photon-noise variance per channel via lag-1 autocovariance */
    double rho1_s = (P > 1u) ? (double) css[1] : 0.95;
    if (rho1_s < 0.15)
    {
        rho1_s = 0.15;
    }
    if (rho1_s > 0.9999)
    {
        rho1_s = 0.9999;
    }
    double sig2_s = r1_s / rho1_s;
    if (sig2_s < 0.0)
    {
        sig2_s = 0.0;
    }
    if (sig2_s > c0_s)
    {
        sig2_s = c0_s;
    }
    double noise2_s = c0_s - sig2_s;
    double floor_s  = 0.015 * c0_s;
    if (noise2_s < floor_s)
    {
        noise2_s = floor_s;
        sig2_s   = c0_s - noise2_s;
    }

    double gx_u   = ((double) cxx[0] > 1.0e-18) ? (double) cxx[0] : 1.0e-18;
    double gy_u   = ((double) cyy[0] > 1.0e-18) ? (double) cyy[0] : 1.0e-18;
    double rho1_x = (P > 1u) ? ((double) cxx[1] / gx_u) : 0.90;
    double rho1_y = (P > 1u) ? ((double) cyy[1] / gy_u) : 0.90;
    if (rho1_x < 0.15)
    {
        rho1_x = 0.15;
    }
    if (rho1_x > 0.9999)
    {
        rho1_x = 0.9999;
    }
    if (rho1_y < 0.15)
    {
        rho1_y = 0.15;
    }
    if (rho1_y > 0.9999)
    {
        rho1_y = 0.9999;
    }

    double sig2_x = r1_x / rho1_x;
    if (sig2_x < 0.0)
    {
        sig2_x = 0.0;
    }
    if (sig2_x > c0_x)
    {
        sig2_x = c0_x;
    }
    double noise2_x = c0_x - sig2_x;
    double floor_x  = 0.015 * c0_x;
    if (noise2_x < floor_x)
    {
        noise2_x = floor_x;
        sig2_x   = c0_x - noise2_x;
    }

    double sig2_y = r1_y / rho1_y;
    if (sig2_y < 0.0)
    {
        sig2_y = 0.0;
    }
    if (sig2_y > c0_y)
    {
        sig2_y = c0_y;
    }
    double noise2_y = c0_y - sig2_y;
    double floor_y  = 0.015 * c0_y;
    if (noise2_y < floor_y)
    {
        noise2_y = floor_y;
        sig2_y   = c0_y - noise2_y;
    }

    /* Calibrate RKHS sparse (Dx, Dy) amplitude ratio relative to full Fourier derivative */
    double kx = 1.0;
    double ky = 1.0;
    if (sig2_s > 1.0e-18 && sig2_x > 1.0e-18)
    {
        kx = sqrt(sig2_x / (sig2_s * gx_u));
        if (kx < 0.35)
        {
            kx = 0.35;
        }
        if (kx > 1.50)
        {
            kx = 1.50;
        }
    }
    if (sig2_s > 1.0e-18 && sig2_y > 1.0e-18)
    {
        ky = sqrt(sig2_y / (sig2_s * gy_u));
        if (ky < 0.35)
        {
            ky = 0.35;
        }
        if (ky > 1.50)
        {
            ky = 1.50;
        }
    }

    /* Assemble symmetric 3P x 3P noise-aware physics Gram G_phys_out (per-sample scale) */
    for (uint32_t i = 0u; i < P; i++)
    {
        for (uint32_t j = 0u; j < P; j++)
        {
            uint32_t lag = (j >= i) ? (j - i) : (i - j);
            double   sgn = (j > i) ? 1.0 : ((j < i) ? -1.0 : 0.0);

            double v_ss = sig2_s * (double) css[lag];
            double v_xx = sig2_s * (kx * kx) * (double) cxx[lag];
            double v_yy = sig2_s * (ky * ky) * (double) cyy[lag];
            double v_xy = sig2_s * (kx * ky) * (double) cxy[lag];
            double v_sx = sig2_s * kx * sgn * (double) csx[lag];
            double v_sy = sig2_s * ky * sgn * (double) csy[lag];

            if (i == j)
            {
                v_ss += noise2_s;
                v_xx += noise2_x;
                v_yy += noise2_y;
            }

            /* (S, S), (X, X), (Y, Y) */
            G_phys_out[(size_t) i * D_m + j]                     = v_ss;
            G_phys_out[(size_t) (P + i) * D_m + (P + j)]         = v_xx;
            G_phys_out[(size_t) (2u * P + i) * D_m + (2u * P + j)] = v_yy;
            /* (X, Y) and (Y, X) */
            G_phys_out[(size_t) (P + i) * D_m + (2u * P + j)]    = v_xy;
            G_phys_out[(size_t) (2u * P + j) * D_m + (P + i)]    = v_xy;
            /* (S, X) and (X, S) */
            G_phys_out[(size_t) i * D_m + (P + j)]               = v_sx;
            G_phys_out[(size_t) (P + j) * D_m + i]               = v_sx;
            /* (S, Y) and (Y, S) */
            G_phys_out[(size_t) i * D_m + (2u * P + j)]          = v_sy;
            G_phys_out[(size_t) (2u * P + j) * D_m + i]          = v_sy;
        }
    }

    /* Assemble 3P target cross-covariance R_phys_out (per-sample scale) */
    for (uint32_t k = 0u; k < P; k++)
    {
        R_phys_out[k]          = sig2_s * (double) css[P + k];
        R_phys_out[P + k]      = sig2_s * kx * (double) csx[P + k];
        R_phys_out[2u * P + k] = sig2_s * ky * (double) csy[P + k];
    }

    return 1;
}

int eofpf_trans_phys_assemble_vel_mode(const EOFPF_TRANS_PHYS *tp,
                                       uint32_t                m,
                                       double                  c0_s,
                                       double                  r1_s,
                                       double                  c0_x,
                                       double                  r1_x,
                                       double                  c0_y,
                                       double                  r1_y,
                                       double                  n_obs,
                                       double                 *G_vel_out,
                                       double                 *R_vel_out)
{
    if (tp == NULL || !tp->has_layers || m >= tp->n_modes || G_vel_out == NULL ||
        R_vel_out == NULL || !isfinite(c0_s) || c0_s <= 1.0e-18 || n_obs < 16.0)
    {
        return 0;
    }

    uint32_t P     = tp->P;
    uint32_t D_m   = 3u * P;
    uint32_t two_p = 2u * P;
    size_t   off   = (size_t) m * two_p;
    size_t   offv  = (size_t) m * P;

    const float *css = &tp->c_ss[off];
    const float *csx = &tp->c_sx[off];
    const float *csy = &tp->c_sy[off];
    const float *cxx = &tp->c_xx[off];
    const float *cxy = &tp->c_xy[off];
    const float *cyy = &tp->c_yy[off];
    const float *cvs = &tp->c_vs[offv];
    const float *cvx = &tp->c_vx[offv];
    const float *cvy = &tp->c_vy[offv];

    if (c0_x < 0.0)
    {
        c0_x = 0.0;
    }
    if (c0_y < 0.0)
    {
        c0_y = 0.0;
    }

    /* 3-sigma temporal autocorrelation gate ensures pure white noise gets exact sig2_s = 0 */
    double rho1_s = (P > 1u) ? (double) css[1] : 0.95;
    if (rho1_s < 0.15)
    {
        rho1_s = 0.15;
    }
    if (rho1_s > 0.9999)
    {
        rho1_s = 0.9999;
    }
    double r1_thr   = (3.0 / sqrt(n_obs)) * c0_s;
    double sig2_s   = (r1_s > r1_thr) ? (r1_s / rho1_s) : 0.0;
    if (sig2_s > c0_s)
    {
        sig2_s = c0_s;
    }
    double noise2_s = c0_s - sig2_s;
    double floor_s  = 0.015 * c0_s;
    if (noise2_s < floor_s)
    {
        noise2_s = floor_s;
        sig2_s   = c0_s - noise2_s;
    }

    double gx_u   = ((double) cxx[0] > 1.0e-18) ? (double) cxx[0] : 1.0e-18;
    double gy_u   = ((double) cyy[0] > 1.0e-18) ? (double) cyy[0] : 1.0e-18;
    double rho1_x = (P > 1u) ? ((double) cxx[1] / gx_u) : 0.90;
    double rho1_y = (P > 1u) ? ((double) cyy[1] / gy_u) : 0.90;
    if (rho1_x < 0.15)
    {
        rho1_x = 0.15;
    }
    if (rho1_x > 0.9999)
    {
        rho1_x = 0.9999;
    }
    if (rho1_y < 0.15)
    {
        rho1_y = 0.15;
    }
    if (rho1_y > 0.9999)
    {
        rho1_y = 0.9999;
    }

    double sig2_x = (r1_x > 0.0) ? (r1_x / rho1_x) : 0.0;
    if (sig2_x > c0_x)
    {
        sig2_x = c0_x;
    }
    double noise2_x = c0_x - sig2_x;
    double floor_x  = 0.015 * c0_x;
    if (noise2_x < floor_x)
    {
        noise2_x = floor_x;
        sig2_x   = c0_x - noise2_x;
    }

    double sig2_y = (r1_y > 0.0) ? (r1_y / rho1_y) : 0.0;
    if (sig2_y > c0_y)
    {
        sig2_y = c0_y;
    }
    double noise2_y = c0_y - sig2_y;
    double floor_y  = 0.015 * c0_y;
    if (noise2_y < floor_y)
    {
        noise2_y = floor_y;
        sig2_y   = c0_y - noise2_y;
    }

    double kx = 1.0;
    double ky = 1.0;
    if (sig2_s > 1.0e-18 && sig2_x > 1.0e-18)
    {
        kx = sqrt(sig2_x / (sig2_s * gx_u));
        if (kx < 0.35)
        {
            kx = 0.35;
        }
        if (kx > 1.50)
        {
            kx = 1.50;
        }
    }
    if (sig2_s > 1.0e-18 && sig2_y > 1.0e-18)
    {
        ky = sqrt(sig2_y / (sig2_s * gy_u));
        if (ky < 0.35)
        {
            ky = 0.35;
        }
        if (ky > 1.50)
        {
            ky = 1.50;
        }
    }

    /* Assemble uncentered noise-aware 3P x 3P physics Gram */
    for (uint32_t i = 0u; i < P; i++)
    {
        for (uint32_t j = 0u; j < P; j++)
        {
            uint32_t lag = (j >= i) ? (j - i) : (i - j);
            double   sgn = (j > i) ? 1.0 : ((j < i) ? -1.0 : 0.0);

            double v_ss = sig2_s * (double) css[lag];
            double v_xx = sig2_s * (kx * kx) * (double) cxx[lag];
            double v_yy = sig2_s * (ky * ky) * (double) cyy[lag];
            double v_xy = sig2_s * (kx * ky) * (double) cxy[lag];
            double v_sx = sig2_s * kx * sgn * (double) csx[lag];
            double v_sy = sig2_s * ky * sgn * (double) csy[lag];

            if (i == j)
            {
                v_ss += noise2_s;
                v_xx += noise2_x;
                v_yy += noise2_y;
            }

            G_vel_out[(size_t) i * D_m + j]                       = v_ss;
            G_vel_out[(size_t) (P + i) * D_m + (P + j)]           = v_xx;
            G_vel_out[(size_t) (2u * P + i) * D_m + (2u * P + j)] = v_yy;
            G_vel_out[(size_t) (P + i) * D_m + (2u * P + j)]      = v_xy;
            G_vel_out[(size_t) (2u * P + j) * D_m + (P + i)]      = v_xy;
            G_vel_out[(size_t) i * D_m + (P + j)]                 = v_sx;
            G_vel_out[(size_t) (P + j) * D_m + i]                 = v_sx;
            G_vel_out[(size_t) i * D_m + (2u * P + j)]            = v_sy;
            G_vel_out[(size_t) (2u * P + j) * D_m + i]            = v_sy;
        }
    }

    /* Assemble uncentered 3P velocity cross-covariance */
    for (uint32_t k = 0u; k < P; k++)
    {
        R_vel_out[k]          = sig2_s * (double) cvs[k];
        R_vel_out[P + k]      = sig2_s * kx * (double) cvx[k];
        R_vel_out[2u * P + k] = sig2_s * ky * (double) cvy[k];
    }

    /* Exact per-channel window centering H = I - (1/P) 1 1^T on both G_vel_out and R_vel_out */
    double inv_p = 1.0 / (double) P;
    for (uint32_t c = 0u; c < 3u; c++)
    {
        double rm = 0.0;
        for (uint32_t k = 0u; k < P; k++)
        {
            rm += R_vel_out[(size_t) c * P + k];
        }
        rm *= inv_p;
        for (uint32_t k = 0u; k < P; k++)
        {
            R_vel_out[(size_t) c * P + k] -= rm;
        }
    }
    for (uint32_t cb = 0u; cb < 3u; cb++)
    {
        for (uint32_t ca = 0u; ca < 3u; ca++)
        {
            double rmean[128];
            double cmean[128];
            double gmean = 0.0;
            for (uint32_t i = 0u; i < P; i++)
            {
                double s = 0.0;
                for (uint32_t j = 0u; j < P; j++)
                {
                    s += G_vel_out[(size_t) (ca * P + i) * D_m + (cb * P + j)];
                }
                rmean[i] = s * inv_p;
                gmean   += rmean[i];
            }
            gmean *= inv_p;
            for (uint32_t j = 0u; j < P; j++)
            {
                double s = 0.0;
                for (uint32_t i = 0u; i < P; i++)
                {
                    s += G_vel_out[(size_t) (ca * P + i) * D_m + (cb * P + j)];
                }
                cmean[j] = s * inv_p;
            }
            for (uint32_t i = 0u; i < P; i++)
            {
                for (uint32_t j = 0u; j < P; j++)
                {
                    G_vel_out[(size_t) (ca * P + i) * D_m + (cb * P + j)] +=
                        gmean - rmean[i] - cmean[j];
                }
            }
        }
    }

    return (sig2_s > 0.0) ? 2 : 1;
}
