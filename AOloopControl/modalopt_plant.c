// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    modalopt_plant.c
 * @brief   FFT/median math, dynpsol FIR kernel loader, Argument-Principle Nyquist
 *          stability grid, 2-band Parseval frequency-grid geometry, and workspace
 *          lifecycle for cacao-fpsexec-modalopt.
 */

// MILK_CMAKE_REQUEST_CFITSIO

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "COREMOD_iofits/COREMOD_iofits.h"

#include "AOloopControl/modalopt_internal.h"

static const double MOPT_G_BASE[MOPT_N_G_GRID] = {
    0.0,  0.005, 0.010, 0.015, 0.025, 0.04, 0.06, 0.09, 0.12, 0.16,
    0.21, 0.26,  0.32,  0.38,  0.44,  0.50, 0.58, 0.66, 0.74, 0.82
};
static const double MOPT_A_BASE[MOPT_N_A_GRID] = {
    0.75,  0.82,  0.88,  0.92,   0.95,   0.97,   0.985,  0.992,
    0.996, 0.998, 0.999, 0.9995, 0.9998, 0.99992, 0.99998
};

void mopt_fft1d_c2c(float *re_im, uint32_t n)
{
    /* In-place radix-2 Cooley-Tukey forward FFT (n power of 2 >= 2) */
    uint32_t j = 0;
    for (uint32_t i = 1; i < n; i++)
    {
        uint32_t bit = n >> 1;
        for (; j & bit; bit >>= 1)
        {
            j ^= bit;
        }
        j ^= bit;
        if (i < j)
        {
            float tr           = re_im[2u * i];
            float ti           = re_im[2u * i + 1u];
            re_im[2u * i]      = re_im[2u * j];
            re_im[2u * i + 1u] = re_im[2u * j + 1u];
            re_im[2u * j]      = tr;
            re_im[2u * j + 1u] = ti;
        }
    }
    for (uint32_t len = 2; len <= n; len <<= 1)
    {
        double   ang = -2.0 * M_PI / (double) len;
        float    wlr = (float) cos(ang);
        float    wli = (float) sin(ang);
        uint32_t h   = len >> 1;
        for (uint32_t i = 0; i < n; i += len)
        {
            float wr = 1.0f;
            float wi = 0.0f;
            for (uint32_t k = 0; k < h; k++)
            {
                uint32_t i0    = 2u * (i + k);
                uint32_t i1    = 2u * (i + k + h);
                float    ur    = re_im[i0];
                float    ui    = re_im[i0 + 1u];
                float    vr    = re_im[i1] * wr - re_im[i1 + 1u] * wi;
                float    vi    = re_im[i1] * wi + re_im[i1 + 1u] * wr;
                re_im[i0]      = ur + vr;
                re_im[i0 + 1u] = ui + vi;
                re_im[i1]      = ur - vr;
                re_im[i1 + 1u] = ui - vi;
                float nwr      = wr * wlr - wi * wli;
                wi             = wr * wli + wi * wlr;
                wr             = nwr;
            }
        }
    }
}

int mopt_cmp_f64(const void *a, const void *b)
{
    double da = *(const double *) a;
    double db = *(const double *) b;
    return (da > db) - (da < db);
}

float mopt_median_f64(double *vals, uint32_t n)
{
    if (n == 0)
    {
        return 0.0f;
    }
    qsort(vals, n, sizeof(double), mopt_cmp_f64);
    if ((n & 1u) != 0u)
    {
        return (float) vals[n / 2u];
    }
    return (float) (0.5 * (vals[n / 2u - 1u] + vals[n / 2u]));
}

float mopt_median_f32(const float *src, uint32_t start, uint32_t count, double *scratch)
{
    if (count == 0u)
    {
        return 0.0f;
    }
    for (uint32_t i = 0; i < count; i++)
    {
        scratch[i] = (double) src[start + i];
    }
    return mopt_median_f64(scratch, count);
}

void mopt_kern_free(MOPT_KERN *k)
{
    free(k->h_diag);
    memset(k, 0, sizeof(*k));
}

int mopt_load_kernel(MOPT_KERN *k, uint32_t nbmode, const char *raw_path)
{
    mopt_kern_free(k);
    if (raw_path == NULL || raw_path[0] == '\0' || strcmp(raw_path, "none") == 0)
    {
        return 0;
    }

#ifdef USE_CFITSIO
    const char *path   = (raw_path[0] == '!') ? (raw_path + 1) : raw_path;
    fitsfile   *fptr   = NULL;
    int         status = 0;
    if (fits_open_file(&fptr, path, READONLY, &status) != 0)
    {
        fprintf(stderr, "modalopt: cannot open kernel '%s'\n", path);
        return -1;
    }
    int  naxis    = 0;
    long naxes[3] = { 1, 1, 1 };
    fits_get_img_dim(fptr, &naxis, &status);
    if (status != 0 || (naxis != 2 && naxis != 3))
    {
        fits_close_file(fptr, &status);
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
        if (f_nin == 0 || f_L < 2 || f_L > MOPT_MAX_TAPS)
        {
            free(raw);
            return -1;
        }
        if (f_nin == 1)
        {
            float *hd = (float *) calloc(f_L, sizeof(float));
            if (hd == NULL)
            {
                free(raw);
                return -1;
            }
            for (uint32_t l = 0; l < f_L; l++)
            {
                hd[l] = raw[l];
            }
            free(raw);
            k->mode   = 1;
            k->ntaps  = f_L;
            k->nmode  = 1;
            k->h_diag = hd;
            return 0;
        }
        uint32_t n_dyn = (f_nin < nbmode) ? f_nin : nbmode;
        float   *hd    = (float *) calloc((size_t) f_L * n_dyn, sizeof(float));
        if (hd == NULL)
        {
            free(raw);
            return -1;
        }
        for (uint32_t l = 0; l < f_L; l++)
        {
            for (uint32_t m = 0; m < n_dyn; m++)
            {
                hd[(size_t) l * n_dyn + m] = raw[(size_t) l * f_nin + m];
            }
        }
        free(raw);
        k->mode   = 2;
        k->ntaps  = f_L;
        k->nmode  = n_dyn;
        k->h_diag = hd;
        return 0;
    }

    /* 3D MIMO kernel [N_in, N_in, L]: extract per-mode diagonal impulse h_{m,m}[l] */
    uint32_t f_nin = (uint32_t) naxes[0];
    uint32_t f_ns  = (uint32_t) naxes[1];
    uint32_t f_L   = (uint32_t) naxes[2];
    if (f_nin == 0 || f_nin != f_ns || f_L < 2 || f_L > MOPT_MAX_TAPS)
    {
        free(raw);
        return -1;
    }
    if (f_nin == 1)
    {
        float *hd = (float *) calloc(f_L, sizeof(float));
        if (hd == NULL)
        {
            free(raw);
            return -1;
        }
        for (uint32_t l = 0; l < f_L; l++)
        {
            hd[l] = raw[l];
        }
        free(raw);
        k->mode   = 1;
        k->ntaps  = f_L;
        k->nmode  = 1;
        k->h_diag = hd;
        return 0;
    }

    uint32_t n_dyn = (f_nin < nbmode) ? f_nin : nbmode;
    float   *hd    = (float *) calloc((size_t) f_L * n_dyn, sizeof(float));
    if (hd == NULL)
    {
        free(raw);
        return -1;
    }
    for (uint32_t l = 0; l < f_L; l++)
    {
        for (uint32_t m = 0; m < n_dyn; m++)
        {
            hd[(size_t) l * n_dyn + m] = raw[((size_t) l * f_nin + m) * f_nin + m];
        }
    }
    free(raw);
    k->mode   = 2;
    k->ntaps  = f_L;
    k->nmode  = n_dyn;
    k->h_diag = hd;
    return 0;
#else
    (void) nbmode;
    return -1;
#endif
}

/* Evaluate plant H(e^{iw}) for either a causal FIR vector h[1..L-1] or 2-tap fractional delay */
void mopt_eval_plant_resp(const float  *h_taps,
                          uint32_t      ntaps,
                          double        lat_fr,
                          const double *w_rad,
                          uint32_t      nf,
                          double       *hr_out,
                          double       *hi_out)
{
    if (h_taps != NULL && ntaps >= 2)
    {
        for (uint32_t k = 0; k < nf; k++)
        {
            double w  = w_rad[k];
            double re = 0.0;
            double im = 0.0;
            for (uint32_t l = 1; l < ntaps; l++)
            {
                double hl = (double) h_taps[l];
                if (fabs(hl) < 1.0e-12)
                {
                    continue;
                }
                double ang = w * (double) l;
                re        += hl * cos(ang);
                im        -= hl * sin(ang);
            }
            hr_out[k] = re;
            hi_out[k] = im;
        }
        return;
    }

    double lat = (lat_fr < 1.0) ? 1.0 : ((lat_fr > 24.0) ? 24.0 : lat_fr);
    int    di  = (int) floor(lat);
    double df  = lat - (double) di;
    double w0  = 1.0 - df;
    for (uint32_t k = 0; k < nf; k++)
    {
        double w  = w_rad[k];
        double a0 = w * (double) di;
        double a1 = w * (double) (di + 1);
        hr_out[k] = w0 * cos(a0) + df * cos(a1);
        hi_out[k] = -(w0 * sin(a0) + df * sin(a1));
    }
}

/* Exact Nyquist Argument-Principle stability & modulus-margin check on dense [0..pi] grid */
int mopt_is_stable_pair(double        g_eff,
                        double        alpha,
                        double        ms_max,
                        const double *hd_r,
                        const double *hd_i,
                        const double *cos_wd,
                        const double *sin_wd)
{
    if (alpha < 0.0 || alpha >= 0.99999 || g_eff < 0.0)
    {
        return 0;
    }
    if (g_eff == 0.0)
    {
        return 1;
    }

    double prev_ang = 0.0;
    double wind     = 0.0;
    for (uint32_t k = 0; k < MOPT_DENSE_NF; k++)
    {
        double dr = 1.0 - alpha * cos_wd[k];
        double di = alpha * sin_wd[k];
        double d2 = dr * dr + di * di;
        if (d2 < 1.0e-18)
        {
            return 0;
        }
        double nr  = g_eff * hd_r[k];
        double ni  = g_eff * hd_i[k];
        /* 1 + L = (D + N) / D */
        double clr = dr + nr;
        double cli = di + ni;
        double cl2 = clr * clr + cli * cli;
        if (cl2 < 1.0e-16)
        {
            return 0;
        }
        double etf_mag = sqrt(d2 / cl2);
        if (etf_mag > ms_max)
        {
            return 0;
        }
        /* Complex ratio 1 + L = (clr + i*cli) / (dr + i*di) */
        double rr  = (clr * dr + cli * di) / d2;
        double ri  = (cli * dr - clr * di) / d2;
        double ang = atan2(ri, rr);
        if (k == 0)
        {
            if (rr <= 0.0)
            {
                return 0;
            }
            prev_ang = ang;
        }
        else
        {
            double da = ang - prev_ang;
            if (da > M_PI)
            {
                da -= 2.0 * M_PI;
            }
            else if (da < -M_PI)
            {
                da += 2.0 * M_PI;
            }
            wind    += da;
            prev_ang = ang;
        }
    }
    /* Zero unstable closed-loop poles iff net upper-half winding of (1 + L) is 0 */
    if (fabs(wind) > 0.35 * M_PI)
    {
        return 0;
    }
    return 1;
}

void mopt_grid_free(MOPT_GRID *gr)
{
    free(gr->etf2);
    free(gr->ctf2);
    free(gr->cslew);
    free(gr->wt_mat);
    free(gr->cint_r);
    free(gr->cint_i);
    free(gr->h2_plant);
    memset(gr, 0, sizeof(*gr));
}

int mopt_grid_alloc(MOPT_GRID *gr, uint32_t nf_comb)
{
    memset(gr, 0, sizeof(*gr));
    gr->etf2     = (float *) calloc((size_t) MOPT_MAX_CAND * nf_comb, sizeof(float));
    gr->ctf2     = (float *) calloc((size_t) MOPT_MAX_CAND * nf_comb, sizeof(float));
    gr->cslew    = (float *) calloc((size_t) MOPT_MAX_CAND * nf_comb, sizeof(float));
    gr->wt_mat   = (float *) calloc((size_t) MOPT_MAX_CAND * nf_comb, sizeof(float));
    gr->cint_r   = (float *) calloc((size_t) MOPT_MAX_CAND * nf_comb, sizeof(float));
    gr->cint_i   = (float *) calloc((size_t) MOPT_MAX_CAND * nf_comb, sizeof(float));
    gr->h2_plant = (float *) calloc(nf_comb, sizeof(float));
    if (!gr->etf2 || !gr->ctf2 || !gr->cslew || !gr->wt_mat || !gr->cint_r || !gr->cint_i ||
        !gr->h2_plant)
    {
        mopt_grid_free(gr);
        return 0;
    }
    return 1;
}

uint32_t mopt_build_grid(MOPT_GRID    *gr,
                         const float  *h_taps,
                         uint32_t      ntaps,
                         double        lat_fr,
                         double        alpha_min,
                         double        alpha_max,
                         double        ms_max,
                         const double *w_comb,
                         uint32_t      nf,
                         const double *w_dense,
                         const double *cos_wd,
                         const double *sin_wd)
{
    double hd_r[MOPT_DENSE_NF];
    double hd_i[MOPT_DENSE_NF];
    mopt_eval_plant_resp(h_taps, ntaps, lat_fr, w_dense, MOPT_DENSE_NF, hd_r, hd_i);

    double *hc_r  = (double *) malloc(sizeof(double) * nf);
    double *hc_i  = (double *) malloc(sizeof(double) * nf);
    double *cos_c = (double *) malloc(sizeof(double) * nf);
    double *sin_c = (double *) malloc(sizeof(double) * nf);
    if (!hc_r || !hc_i || !cos_c || !sin_c)
    {
        free(hc_r);
        free(hc_i);
        free(cos_c);
        free(sin_c);
        gr->ncand = 0;
        return 0;
    }
    mopt_eval_plant_resp(h_taps, ntaps, lat_fr, w_comb, nf, hc_r, hc_i);
    for (uint32_t k = 0; k < nf; k++)
    {
        cos_c[k] = cos(w_comb[k]);
        sin_c[k] = sin(w_comb[k]);
        if (gr->h2_plant != NULL)
        {
            double h2 = hc_r[k] * hc_r[k] + hc_i[k] * hc_i[k];
            if (h2 < 0.06)
            {
                h2 = 0.06;
            }
            if (h2 > 1.0)
            {
                h2 = 1.0;
            }
            gr->h2_plant[k] = (float) h2;
        }
    }

    /* Build clamped unique alpha candidates spanning [alpha_min, alpha_max] */
    double   a_list[MOPT_N_A_GRID + 2];
    uint32_t na   = 0;
    double   amin = (alpha_min < 0.50) ? 0.50 : ((alpha_min > 0.9999) ? 0.9999 : alpha_min);
    double   amax = (alpha_max < amin) ? amin : ((alpha_max > 0.99998) ? 0.99998 : alpha_max);
    a_list[na++]  = amin;
    for (uint32_t ia = 0; ia < MOPT_N_A_GRID; ia++)
    {
        double av = MOPT_A_BASE[ia];
        if (av > amin + 1.0e-6 && av < amax - 1.0e-6)
        {
            a_list[na++] = av;
        }
    }
    if (amax > amin + 1.0e-6)
    {
        a_list[na++] = amax;
    }

    uint32_t nc = 0;
    for (uint32_t ia = 0; ia < na; ia++)
    {
        double av = a_list[ia];
        for (uint32_t ig = 0; ig < MOPT_N_G_GRID; ig++)
        {
            double gv = MOPT_G_BASE[ig];
            if (nc >= MOPT_MAX_CAND)
            {
                break;
            }
            if (!mopt_is_stable_pair(gv, av, ms_max, hd_r, hd_i, cos_wd, sin_wd))
            {
                continue;
            }
            gr->g_eff[nc] = (float) gv;
            gr->alpha[nc] = (float) av;
            float *erow   = &gr->etf2[(size_t) nc * nf];
            float *crow   = &gr->ctf2[(size_t) nc * nf];
            float *srow   = &gr->cslew[(size_t) nc * nf];
            float *cr_row = &gr->cint_r[(size_t) nc * nf];
            float *ci_row = &gr->cint_i[(size_t) nc * nf];
            for (uint32_t k = 0; k < nf; k++)
            {
                double dr    = 1.0 - av * cos_c[k];
                double di    = av * sin_c[k];
                double d2    = dr * dr + di * di;
                double clr   = dr + gv * hc_r[k];
                double cli   = di + gv * hc_i[k];
                double cl2   = clr * clr + cli * cli;
                double sw    = sin(0.5 * w_comb[k]);
                double slew4 = 16.0 * sw * sw;
                erow[k]      = (float) ((cl2 > 1.0e-15) ? (d2 / cl2) : 1.0);
                crow[k]      = (float) ((cl2 > 1.0e-15) ? ((gv * gv) / cl2) : 0.0);
                srow[k]      = crow[k] * (float) (1.0 + slew4);
                cr_row[k]    = (float) ((cl2 > 1.0e-15) ? ((gv * clr) / cl2) : 0.0);
                ci_row[k]    = (float) ((cl2 > 1.0e-15) ? ((-gv * cli) / cl2) : 0.0);
            }
            nc++;
        }
    }

    gr->ncand = nc;
    gr->nf    = nf;
    free(hc_r);
    free(hc_i);
    free(cos_c);
    free(sin_c);
    return nc;
}

void mopt_update_grid_weights(MOPT_GRID            *gr,
                              const MOPT_FREQ_GEOM *fg,
                              float                 lam_dm,
                              float                 lam_slew)
{
    uint32_t nc      = gr->ncand;
    uint32_t nf_comb = fg->nf_comb;
    for (uint32_t c = 0; c < nc; c++)
    {
        size_t row = (size_t) c * nf_comb;
        for (uint32_t k = 0; k < nf_comb; k++)
        {
            /* Dynamic DM-effort regularization applies to AC bins (k >= 1);
             * keeping DC (k = 0) unpenalized preserves static shape accuracy
             * and prevents parallel-PF from gaining an unphysical DC discount
             * over the integrator while static windup is bounded via G_DC. */
            float lm           = (k == 0u) ? 0.0f : (lam_dm + lam_slew * (float) fg->slew_w[k]);
            gr->wt_mat[row + k] = gr->etf2[row + k] + lm * gr->ctf2[row + k];
        }
    }
}

void mopt_freq_geom_free(MOPT_FREQ_GEOM *fg)
{
    free(fg->w_comb);
    free(fg->slew_w);
    free(fg->sinc2_inv);
    free(fg->w_dense);
    free(fg->cos_wd);
    free(fg->sin_wd);
    free(fg->w_diag);
    free(fg->f_diag);
    free(fg->hd_diag_r);
    free(fg->hd_diag_i);
    free(fg->cos_dp);
    free(fg->sin_dp);
    free(fg->hann_hi);
    free(fg->hann_dec);
    memset(fg, 0, sizeof(*fg));
}

int mopt_freq_geom_init(MOPT_FREQ_GEOM *fg, double fs_cur, uint32_t slice_len)
{
    memset(fg, 0, sizeof(*fg));
    fg->fs_cur = fs_cur;

    /* Choose power-of-2 decimation so fs_dec ~ 50..125 Hz and divides slice_len cleanly */
    uint32_t decim = 16u;
    if (fs_cur < 200.0)
    {
        decim = 2u;
    }
    else if (fs_cur < 450.0)
    {
        decim = 4u;
    }
    else if (fs_cur < 900.0)
    {
        decim = 8u;
    }
    while (decim > 1u && slice_len < decim * 4u)
    {
        decim >>= 1u;
    }
    uint32_t nseg_hi = MOPT_NSEG_HI;
    while (nseg_hi > slice_len && nseg_hi > 32u)
    {
        nseg_hi >>= 1u;
    }
    uint32_t nf_hi_all = nseg_hi / 2u + 1u;
    double   fs_dec    = fs_cur / (double) decim;
    double   df_lo     = fs_dec / (double) MOPT_L_DEC;
    double   df_hi     = fs_cur / (double) nseg_hi;
    double   f_split   = (3.0 * df_hi > 12.0) ? (3.0 * df_hi) : 12.0;
    if (f_split > 0.35 * fs_dec)
    {
        f_split = 0.35 * fs_dec;
    }
    uint32_t k_lo_end = (uint32_t) ceil(f_split / df_lo);
    if (k_lo_end < 2u)
    {
        k_lo_end = 2u;
    }
    if (k_lo_end > MOPT_L_DEC / 2u - 1u)
    {
        k_lo_end = MOPT_L_DEC / 2u - 1u;
    }
    double   f_lo_cut   = ((double) k_lo_end - 0.5) * df_lo;
    uint32_t k_hi_start = (uint32_t) floor(f_lo_cut / df_hi + 0.5);
    if (k_hi_start < 1u)
    {
        k_hi_start = 1u;
    }
    if (k_hi_start >= nf_hi_all - 2u)
    {
        k_hi_start = nf_hi_all - 2u;
    }
    double splice_w0 = (((double) k_hi_start + 0.5) * df_hi - f_lo_cut) / df_hi;
    if (splice_w0 < 0.15)
    {
        splice_w0 = 0.15;
    }
    else if (splice_w0 > 1.5)
    {
        splice_w0 = 1.5;
    }

    uint32_t n_hi_keep = nf_hi_all - k_hi_start;
    uint32_t nf_comb   = k_lo_end + n_hi_keep;

    fg->decim      = decim;
    fg->nseg_hi    = nseg_hi;
    fg->nf_hi_all  = nf_hi_all;
    fg->fs_dec     = fs_dec;
    fg->df_lo      = df_lo;
    fg->df_hi      = df_hi;
    fg->f_split    = f_split;
    fg->k_lo_end   = k_lo_end;
    fg->f_lo_cut   = f_lo_cut;
    fg->k_hi_start = k_hi_start;
    fg->splice_w0  = splice_w0;
    fg->n_hi_keep  = n_hi_keep;
    fg->nf_comb    = nf_comb;

    fg->w_comb    = (double *) malloc(sizeof(double) * nf_comb);
    fg->slew_w    = (double *) malloc(sizeof(double) * nf_comb);
    fg->sinc2_inv = (double *) malloc(sizeof(double) * k_lo_end);
    fg->w_dense   = (double *) malloc(sizeof(double) * MOPT_DENSE_NF);
    fg->cos_wd    = (double *) malloc(sizeof(double) * MOPT_DENSE_NF);
    fg->sin_wd    = (double *) malloc(sizeof(double) * MOPT_DENSE_NF);
    fg->w_diag    = (double *) malloc(sizeof(double) * MOPT_DIAG_NF);
    fg->f_diag    = (double *) malloc(sizeof(double) * MOPT_DIAG_NF);
    fg->hd_diag_r = (double *) malloc(sizeof(double) * MOPT_DIAG_NF);
    fg->hd_diag_i = (double *) malloc(sizeof(double) * MOPT_DIAG_NF);
    fg->cos_dp    = (double *) malloc(sizeof(double) * MOPT_DIAG_NF * MOPT_MAX_PF_TAPS);
    fg->sin_dp    = (double *) malloc(sizeof(double) * MOPT_DIAG_NF * MOPT_MAX_PF_TAPS);
    fg->hann_hi   = (float *) malloc(sizeof(float) * nseg_hi);
    fg->hann_dec  = (float *) malloc(sizeof(float) * MOPT_L_DEC);

    if (!fg->w_comb || !fg->slew_w || !fg->sinc2_inv || !fg->w_dense || !fg->cos_wd ||
        !fg->sin_wd || !fg->w_diag || !fg->f_diag || !fg->hd_diag_r || !fg->hd_diag_i ||
        !fg->cos_dp || !fg->sin_dp || !fg->hann_hi || !fg->hann_dec)
    {
        mopt_freq_geom_free(fg);
        return 0;
    }

    fg->w_comb[0]    = 0.0;
    fg->sinc2_inv[0] = 1.0;
    for (uint32_t k = 1; k < k_lo_end; k++)
    {
        double f_k       = (double) k * df_lo;
        fg->w_comb[k]    = 2.0 * M_PI * f_k / fs_cur;
        double x         = M_PI * f_k / fs_dec;
        double s         = (x > 1.0e-8) ? (sin(x) / x) : 1.0;
        fg->sinc2_inv[k] = 1.0 / (s * s);
    }
    for (uint32_t j = 0; j < n_hi_keep; j++)
    {
        double f_k               = (double) (k_hi_start + j) * df_hi;
        fg->w_comb[k_lo_end + j] = 2.0 * M_PI * f_k / fs_cur;
    }

    uint32_t k_10hz = 1u;
    double   w_10hz = 2.0 * M_PI * 10.0 / fs_cur;
    double   d_10hz = 1.0e30;
    for (uint32_t k = 0; k < nf_comb; k++)
    {
        double sw     = sin(0.5 * fg->w_comb[k]);
        fg->slew_w[k] = 4.0 * sw * sw;
        if (k >= 1u)
        {
            double diff = fabs(fg->w_comb[k] - w_10hz);
            if (diff < d_10hz)
            {
                d_10hz = diff;
                k_10hz = k;
            }
        }
    }
    fg->k_10hz = k_10hz;

    for (uint32_t k = 0; k < MOPT_DENSE_NF; k++)
    {
        double w       = M_PI * (double) k / (double) (MOPT_DENSE_NF - 1u);
        fg->w_dense[k] = w;
        fg->cos_wd[k]  = cos(w);
        fg->sin_wd[k]  = sin(w);
    }

    /* Log+linear diagnostic frequency grid [0 .. fs/2] for combined (int+PF) BW & DC leak */
    fg->f_diag[0] = 0.0;
    fg->w_diag[0] = 0.0;
    {
        double f_min = 0.0005 * fs_cur;
        double f_max = 0.5 * fs_cur;
        double lr    = log(f_max / f_min);
        for (uint32_t k = 1; k < MOPT_DIAG_NF; k++)
        {
            double u  = (double) (k - 1u) / (double) (MOPT_DIAG_NF - 2u);
            double fk = f_min * exp(lr * u);
            if (k == MOPT_DIAG_NF - 1u)
            {
                fk = f_max;
            }
            fg->f_diag[k] = fk;
            fg->w_diag[k] = 2.0 * M_PI * fk / fs_cur;
        }
        for (uint32_t k = 0; k < MOPT_DIAG_NF; k++)
        {
            double wk = fg->w_diag[k];
            for (uint32_t p = 0; p < MOPT_MAX_PF_TAPS; p++)
            {
                double ang                                    = wk * (double) p;
                fg->cos_dp[(size_t) k * MOPT_MAX_PF_TAPS + p] = cos(ang);
                fg->sin_dp[(size_t) k * MOPT_MAX_PF_TAPS + p] = sin(ang);
            }
        }
    }

    double hann_hi_s2 = 0.0;
    for (uint32_t i = 0; i < nseg_hi; i++)
    {
        double w       = 0.5 * (1.0 - cos(2.0 * M_PI * (double) i / (double) nseg_hi));
        fg->hann_hi[i] = (float) w;
        hann_hi_s2    += w * w;
    }
    fg->hann_hi_s2 = hann_hi_s2;

    double hann_dec_s2 = 0.0;
    for (uint32_t i = 0; i < MOPT_L_DEC; i++)
    {
        double w        = 0.5 * (1.0 - cos(2.0 * M_PI * (double) i / (double) MOPT_L_DEC));
        fg->hann_dec[i] = (float) w;
        hann_dec_s2    += w * w;
    }
    fg->hann_dec_s2 = hann_dec_s2;

    /* High-frequency white-noise reference band [0.30, 0.44] fs_hz */
    uint32_t k_nf0 = (uint32_t) ceil(0.30 * (double) nseg_hi);
    uint32_t k_nf1 = (uint32_t) floor(0.44 * (double) nseg_hi);
    if (k_nf0 < 1u)
    {
        k_nf0 = 1u;
    }
    if (k_nf1 >= nf_hi_all - 1u)
    {
        k_nf1 = nf_hi_all - 2u;
    }
    if (k_nf1 <= k_nf0)
    {
        k_nf0 = nf_hi_all / 2u;
        k_nf1 = nf_hi_all - 1u;
    }
    fg->k_nf0      = k_nf0;
    fg->k_nf1      = k_nf1;
    fg->nf_bw_frac = (double) (k_nf1 - k_nf0 + 1u) / (double) (nseg_hi / 2u);
    return 1;
}

void mopt_state_free(MOPT_STATE *st)
{
    free(st->tmp_ol);
    free(st->tmp_wfs);
    free(st->tmp_pfres);
    free(st->dec_ring);
    free(st->dec_ring_pf);
    free(st->pow_sl);
    free(st->pow_ema);
    free(st->pow_ol_pf_sl);
    free(st->pow_ol_pf_ema);
    free(st->pow_res_sl);
    free(st->pow_res_ema);
    free(st->xre_or_sl);
    free(st->xre_or_ema);
    free(st->cost_mat);
    free(st->cost_ctf);
    free(st->cost_eb);
    free(st->cost_ol_pf);
    free(st->cost_res);
    free(st->cost_x);
    free(st->cost_ol_eb);
    free(st->cost_res_eb);
    free(st->cost_x_eb);
    free(st->cost_ol_pool);
    free(st->cost_res_pool);
    free(st->cost_x_pool);
    free(st->nvar_sl);
    free(st->nvar_ema);
    free(st->rv_ol_vec);
    free(st->rv_anom);
    free(st->d_lam_m);
    free(st->pf_hf_var);
    free(st->ol_ms_sl);
    free(st->ol_tot_vec);
    free(st->wfs_ms_sl);
    free(st->gdc_cap_vec);
    free(st->n_eff_m);
    free(st->n_eff_pf);
    free(st->pf_dec_valid);
    free(st->pf_active);
    free(st->pf_was_act);
    free(st->mode_snr);
    free(st->tau_mem_m);
    free(st->g_pub);
    free(st->a_pub);
    free(st->mu_pub);
    free(st->g_tgt);
    free(st->a_tgt);
    free(st->mu_tgt);
    free(st->og_vec);
    free(st->pf_dc_vec);
    free(st->pf_hinf_vec);
    free(st->ring_scl);
    free(st->pf_ring_scl);
    free(st->ring_flg);
    free(st->ring_cln);
    free(st->pf_ring_cln);
    free(st->dc_excused);
    free(st->med_buf);
    free(st->dc_wfs);
    free(st->r_coord);
    free(st->eb_bof);
    free(st->geff_out);
    free(st->bw_out);
    free(st->dc_out);
    free(st->eb_bin_y);
    free(st->eb_sm_y);
    free(st->eb_bin_a);
    free(st->eb_bin_b);
    free(st->eb_bin_d);
    free(st->eb_sm_a);
    free(st->eb_sm_b);
    free(st->eb_sm_d);
    memset(st, 0, sizeof(*st));
}

int mopt_state_alloc(MOPT_STATE *st,
                     uint32_t    NBmode,
                     uint32_t    slice_len,
                     uint32_t    nf_comb,
                     int         has_wfs,
                     int         pf_cfg_en)
{
    memset(st, 0, sizeof(*st));
    st->NBmode    = NBmode;
    st->slice_len = slice_len;
    st->nf_comb   = nf_comb;
    st->has_wfs   = has_wfs;
    st->pf_cfg_en = pf_cfg_en;

    size_t n_sl = (size_t) slice_len * NBmode;
    size_t n_dr = (size_t) MOPT_L_DEC * NBmode;
    size_t n_pm = (size_t) nf_comb * NBmode;
    size_t n_cm = (size_t) MOPT_MAX_CAND * NBmode;
    size_t n_eb = (size_t) MOPT_EB_NBINS * MOPT_MAX_CAND;

    st->tmp_ol        = (float *) calloc(n_sl, sizeof(float));
    st->tmp_wfs       = has_wfs ? (float *) calloc(n_sl, sizeof(float)) : NULL;
    st->tmp_pfres     = pf_cfg_en ? (float *) calloc(n_sl, sizeof(float)) : NULL;
    st->dec_ring      = (float *) calloc(n_dr, sizeof(float));
    st->dec_ring_pf   = pf_cfg_en ? (float *) calloc(n_dr, sizeof(float)) : NULL;
    st->pow_sl        = (float *) calloc(n_pm, sizeof(float));
    st->pow_ema       = (float *) calloc(n_pm, sizeof(float));
    st->pow_ol_pf_sl  = pf_cfg_en ? (float *) calloc(n_pm, sizeof(float)) : NULL;
    st->pow_ol_pf_ema = pf_cfg_en ? (float *) calloc(n_pm, sizeof(float)) : NULL;
    st->pow_res_sl    = pf_cfg_en ? (float *) calloc(n_pm, sizeof(float)) : NULL;
    st->pow_res_ema   = pf_cfg_en ? (float *) calloc(n_pm, sizeof(float)) : NULL;
    st->xre_or_sl     = pf_cfg_en ? (float *) calloc(n_pm, sizeof(float)) : NULL;
    st->xre_or_ema    = pf_cfg_en ? (float *) calloc(n_pm, sizeof(float)) : NULL;
    st->cost_mat      = (float *) calloc(n_cm, sizeof(float));
    st->cost_ctf      = (float *) calloc(n_cm, sizeof(float));
    st->cost_eb       = (float *) calloc(n_cm, sizeof(float));
    st->cost_ol_pf    = pf_cfg_en ? (float *) calloc(n_cm, sizeof(float)) : NULL;
    st->cost_res      = pf_cfg_en ? (float *) calloc(n_cm, sizeof(float)) : NULL;
    st->cost_x        = pf_cfg_en ? (float *) calloc(n_cm, sizeof(float)) : NULL;
    st->cost_ol_eb    = pf_cfg_en ? (float *) calloc(n_cm, sizeof(float)) : NULL;
    st->cost_res_eb   = pf_cfg_en ? (float *) calloc(n_cm, sizeof(float)) : NULL;
    st->cost_x_eb     = pf_cfg_en ? (float *) calloc(n_cm, sizeof(float)) : NULL;
    st->cost_ol_pool  = pf_cfg_en ? (float *) calloc(n_cm, sizeof(float)) : NULL;
    st->cost_res_pool = pf_cfg_en ? (float *) calloc(n_cm, sizeof(float)) : NULL;
    st->cost_x_pool   = pf_cfg_en ? (float *) calloc(n_cm, sizeof(float)) : NULL;

    st->nvar_sl      = (float *) calloc(NBmode, sizeof(float));
    st->nvar_ema     = (float *) calloc(NBmode, sizeof(float));
    st->rv_ol_vec    = (float *) calloc(NBmode, sizeof(float));
    st->rv_anom      = (float *) calloc(NBmode, sizeof(float));
    st->d_lam_m      = (float *) calloc(NBmode, sizeof(float));
    st->pf_hf_var    = (float *) calloc(NBmode, sizeof(float));
    st->ol_ms_sl     = (float *) calloc(NBmode, sizeof(float));
    st->ol_tot_vec   = (float *) calloc(NBmode, sizeof(float));
    st->wfs_ms_sl    = (float *) calloc(NBmode, sizeof(float));
    st->gdc_cap_vec  = (float *) calloc(NBmode, sizeof(float));
    st->n_eff_m      = (float *) calloc(NBmode, sizeof(float));
    st->n_eff_pf     = (float *) calloc(NBmode, sizeof(float));
    st->pf_dec_valid = (uint32_t *) calloc(NBmode, sizeof(uint32_t));
    st->pf_active    = (uint8_t *) calloc(NBmode, sizeof(uint8_t));
    st->pf_was_act   = (uint8_t *) calloc(NBmode, sizeof(uint8_t));
    st->mode_snr     = (float *) calloc(NBmode, sizeof(float));
    st->tau_mem_m    = (float *) calloc(NBmode, sizeof(float));
    st->g_pub        = (float *) calloc(NBmode, sizeof(float));
    st->a_pub        = (float *) calloc(NBmode, sizeof(float));
    st->mu_pub       = (float *) calloc(NBmode, sizeof(float));
    st->g_tgt        = (float *) calloc(NBmode, sizeof(float));
    st->a_tgt        = (float *) calloc(NBmode, sizeof(float));
    st->mu_tgt       = (float *) calloc(NBmode, sizeof(float));
    st->og_vec       = (float *) calloc(NBmode, sizeof(float));
    st->pf_dc_vec    = (float *) calloc(NBmode, sizeof(float));
    st->pf_hinf_vec  = (float *) calloc(NBmode, sizeof(float));
    st->ring_scl     = (float *) calloc(NBmode, sizeof(float));
    st->pf_ring_scl  = (float *) calloc(NBmode, sizeof(float));
    st->ring_flg     = (uint8_t *) calloc(NBmode, sizeof(uint8_t));
    st->ring_cln     = (uint8_t *) calloc(NBmode, sizeof(uint8_t));
    st->pf_ring_cln  = (uint8_t *) calloc(NBmode, sizeof(uint8_t));
    st->dc_excused   = (uint8_t *) calloc(NBmode, sizeof(uint8_t));
    st->med_buf      = (double *) calloc(NBmode, sizeof(double));
    st->dc_wfs       = (float *) calloc(NBmode, sizeof(float));
    st->r_coord      = (float *) calloc(NBmode, sizeof(float));
    st->eb_bof       = (uint32_t *) calloc(NBmode, sizeof(uint32_t));
    st->geff_out     = (float *) calloc(NBmode, sizeof(float));
    st->bw_out       = (float *) calloc(NBmode, sizeof(float));
    st->dc_out       = (float *) calloc(NBmode, sizeof(float));

    st->eb_bin_y = (double *) calloc(n_eb, sizeof(double));
    st->eb_sm_y  = (double *) calloc(n_eb, sizeof(double));
    st->eb_bin_a = pf_cfg_en ? (double *) calloc(n_eb, sizeof(double)) : NULL;
    st->eb_bin_b = pf_cfg_en ? (double *) calloc(n_eb, sizeof(double)) : NULL;
    st->eb_bin_d = pf_cfg_en ? (double *) calloc(n_eb, sizeof(double)) : NULL;
    st->eb_sm_a  = pf_cfg_en ? (double *) calloc(n_eb, sizeof(double)) : NULL;
    st->eb_sm_b  = pf_cfg_en ? (double *) calloc(n_eb, sizeof(double)) : NULL;
    st->eb_sm_d  = pf_cfg_en ? (double *) calloc(n_eb, sizeof(double)) : NULL;

    int pf_ok = !pf_cfg_en ||
                (st->tmp_pfres && st->dec_ring_pf && st->pow_ol_pf_sl && st->pow_ol_pf_ema &&
                 st->pow_res_sl && st->pow_res_ema && st->xre_or_sl && st->xre_or_ema &&
                 st->cost_ol_pf && st->cost_res && st->cost_x && st->cost_ol_eb &&
                 st->cost_res_eb && st->cost_x_eb && st->cost_ol_pool && st->cost_res_pool &&
                 st->cost_x_pool && st->eb_bin_a && st->eb_bin_b && st->eb_bin_d && st->eb_sm_a &&
                 st->eb_sm_b && st->eb_sm_d);

    if (!st->tmp_ol || (has_wfs && !st->tmp_wfs) || !st->dec_ring || !st->pow_sl || !st->pow_ema ||
        !st->cost_mat || !st->cost_ctf || !st->cost_eb || !st->nvar_sl || !st->nvar_ema ||
        !st->rv_ol_vec || !st->rv_anom || !st->d_lam_m || !st->pf_hf_var || !st->ol_ms_sl ||
        !st->ol_tot_vec || !st->wfs_ms_sl || !st->gdc_cap_vec || !st->n_eff_m ||
        !st->n_eff_pf || !st->pf_dec_valid || !st->pf_active || !st->pf_was_act || !st->mode_snr ||
        !st->tau_mem_m || !st->g_pub || !st->a_pub || !st->mu_pub || !st->g_tgt || !st->a_tgt ||
        !st->mu_tgt || !st->og_vec || !st->pf_dc_vec || !st->pf_hinf_vec || !st->ring_scl ||
        !st->pf_ring_scl ||
        !st->ring_flg || !st->ring_cln || !st->pf_ring_cln || !st->dc_excused || !st->med_buf ||
        !st->dc_wfs || !st->r_coord || !st->eb_bof || !st->geff_out || !st->bw_out ||
        !st->dc_out || !st->eb_bin_y || !st->eb_sm_y || !pf_ok)
    {
        mopt_state_free(st);
        return 0;
    }
    return 1;
}

void mopt_state_reset_stats(MOPT_STATE *st)
{
    uint32_t NBmode   = st->NBmode;
    st->ema_inited    = 0;
    st->ref_inited    = 0;
    st->ref_rv_inited = 0;
    st->chg_streak    = 0;
    st->dec_fill      = 0;
    st->dec_head      = 0;
    memset(st->n_eff_m, 0, sizeof(float) * NBmode);
    memset(st->n_eff_pf, 0, sizeof(float) * NBmode);
    memset(st->pf_dec_valid, 0, sizeof(uint32_t) * NBmode);
    memset(st->pf_was_act, 0, sizeof(uint8_t) * NBmode);
    for (uint32_t m = 0; m < NBmode; m++)
    {
        st->ring_scl[m]    = 1.0f;
        st->pf_ring_scl[m] = 1.0f;
        st->ring_cln[m]    = 0u;
        st->pf_ring_cln[m] = 0u;
    }
}
