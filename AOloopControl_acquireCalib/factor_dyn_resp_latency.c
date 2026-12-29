// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    factor_dyn_resp_latency.c
 * @brief   Sub-frame physical centroid latency maps (per-mode, per-WFS-pixel,
 *          and 2D WFS spatial OLS plane gradient) for cacaoac-factordynrm.
 */

// MILK_CMAKE_MANDATE_LAPACKE
// MILK_CMAKE_REQUEST_BLAS

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "factor_dyn_resp_internal.h"

static int fdr_cmp_double(const void *a, const void *b)
{
    double da = *(const double *) a;
    double db = *(const double *) b;
    return (da > db) - (da < db);
}

void fdr_free_lat_res(FDR_LAT_RES *lr)
{
    if (lr == NULL)
    {
        return;
    }
    free(lr->lat_mode);
    free(lr->lat_pix_1d);
    free(lr->pix_ok);
    free(lr->lat_pix_2d);
    memset(lr, 0, sizeof(*lr));
}

int fdr_compute_latencies(const double  *r3_raw,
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
                          FDR_LAT_RES   *lr)
{
    memset(lr, 0, sizeof(*lr));

    size_t   nn            = (size_t) n_in * n_in;
    uint32_t n_post        = (n_t > q0_bin) ? (n_t - q0_bin) : 0;
    uint32_t lat_tail_fr   = (tail_fr_param >= 1) ? tail_fr_param : 2;
    uint32_t lat_tail_bins = lat_tail_fr * nbsubfr;
    if (n_post > 0 && lat_tail_bins > n_post / 4)
    {
        lat_tail_bins = n_post / 4;
    }
    if (lat_tail_bins < 1)
    {
        lat_tail_bins = 1;
    }
    if (lat_tail_bins > n_post && n_post > 0)
    {
        lat_tail_bins = n_post;
    }
    double inv_nsub = 1.0 / (double) nbsubfr;

    lr->lat_mode   = (double *) calloc((size_t) n_in, sizeof(double));
    lr->lat_pix_1d = (double *) calloc((size_t) n_out, sizeof(double));
    lr->pix_ok     = (uint8_t *) calloc((size_t) n_out, sizeof(uint8_t));
    if (!lr->lat_mode || !lr->lat_pix_1d || !lr->pix_ok)
    {
        fdr_free_lat_res(lr);
        return -1;
    }

    double lat_mode_min  = 0.0;
    double lat_mode_max  = 0.0;
    double lat_mode_mean = 0.0;
    double lat_mode_std  = 0.0;
    if (n_in > 0 && n_post > 0)
    {
        uint32_t n_valid_m = 0;
        for (uint32_t m = 0; m < n_in; m++)
        {
            double stail = 0.0;
            for (uint32_t q = n_post - lat_tail_bins; q < n_post; q++)
            {
                stail += s_sub[(size_t) (q0_bin + q) * nn + (size_t) m * n_in + m];
            }
            stail /= (double) lat_tail_bins;
            double lm = 0.0;
            if (fabs(stail) > 0.1)
            {
                for (uint32_t q = 0; q < n_post; q++)
                {
                    double sv = s_sub[(size_t) (q0_bin + q) * nn + (size_t) m * n_in + m] / stail;
                    lm       += 1.0 - sv;
                }
                lm *= inv_nsub;
            }
            lr->lat_mode[m] = lm;
            if (n_valid_m == 0)
            {
                lat_mode_min = lm;
                lat_mode_max = lm;
            }
            else
            {
                if (lm < lat_mode_min)
                {
                    lat_mode_min = lm;
                }
                if (lm > lat_mode_max)
                {
                    lat_mode_max = lm;
                }
            }
            lat_mode_mean += lm;
            n_valid_m++;
        }
        lat_mode_mean /= (double) n_in;
        double var_m   = 0.0;
        for (uint32_t m = 0; m < n_in; m++)
        {
            double d = lr->lat_mode[m] - lat_mode_mean;
            var_m   += d * d;
        }
        lat_mode_std = sqrt(var_m / (double) n_in);
    }

    // Per-WFS-pixel sub-frame matched-filter latency
    double *ep_arr = (double *) calloc((size_t) n_out, sizeof(double));
    if (ep_arr == NULL)
    {
        fdr_free_lat_res(lr);
        return -1;
    }
    double e_max = 0.0;
    for (uint32_t p = 0; p < n_out; p++)
    {
        double ep = 0.0;
        for (uint32_t m = 0; m < n_in; m++)
        {
            double v = m_stat[(size_t) m * n_out + p];
            ep      += v * v;
        }
        ep_arr[p] = ep;
        if (ep > e_max)
        {
            e_max = ep;
        }
    }
    double max_lat_bound = (double) n_post * inv_nsub;
    if (n_post > 0 && e_max > 1.0e-30)
    {
        double *sp_buf = (double *) malloc(sizeof(double) * (size_t) n_post);
        if (sp_buf == NULL)
        {
            free(ep_arr);
            fdr_free_lat_res(lr);
            return -1;
        }
        for (uint32_t p = 0; p < n_out; p++)
        {
            double ep = ep_arr[p];
            if (ep < 1.0e-4 * e_max)
            {
                lr->lat_pix_1d[p] = 0.0;
                lr->pix_ok[p]     = 0;
                continue;
            }
            for (uint32_t q = 0; q < n_post; q++)
            {
                const double *rrow = &r3_raw[(size_t) (q0_bin + q) * n_in * n_out];
                double        dot  = 0.0;
                for (uint32_t m = 0; m < n_in; m++)
                {
                    dot += m_stat[(size_t) m * n_out + p] * rrow[(size_t) m * n_out + p];
                }
                sp_buf[q] = dot / ep;
            }
            double tail_p = 0.0;
            for (uint32_t q = n_post - lat_tail_bins; q < n_post; q++)
            {
                tail_p += sp_buf[q];
            }
            tail_p /= (double) lat_tail_bins;
            if (tail_p > 0.1)
            {
                double lp = 0.0;
                for (uint32_t q = 0; q < n_post; q++)
                {
                    lp += 1.0 - sp_buf[q] / tail_p;
                }
                lp *= inv_nsub;
                if (isfinite(lp) && lp > -0.5 && lp < max_lat_bound)
                {
                    lr->lat_pix_1d[p] = lp;
                    lr->pix_ok[p]     = 1;
                }
            }
        }
        free(sp_buf);
    }
    free(ep_arr);

    // Optional 2D WFS coordinate mapping (via .outmask or WFSSIZEX/Y) + OLS plane gradient
    double  *mask_data   = NULL;
    int      have_wfs_2d = 0;
    uint32_t wfsx        = 0;
    uint32_t wfsy        = 0;
    if (outmask_path[0] != '\0' && strcmp(outmask_path, "none") != 0 &&
        strcmp(outmask_path, "null") != 0)
    {
        int  na_m    = 0;
        long ax_m[3] = { 1, 1, 1 };
        if (fdr_load_fits_f64(outmask_path, &mask_data, &na_m, ax_m, NULL) != 0 || na_m != 2 ||
            ax_m[0] <= 0 || ax_m[1] <= 0)
        {
            fprintf(stderr, "factordynrm: invalid 2D outmask '%s'\n", outmask_path);
            free(mask_data);
            fdr_free_lat_res(lr);
            return -1;
        }
        wfsx            = (uint32_t) ax_m[0];
        wfsy            = (uint32_t) ax_m[1];
        uint64_t npix2d = (uint64_t) wfsx * (uint64_t) wfsy;
        uint32_t n_act  = 0;
        for (uint64_t a = 0; a < npix2d; a++)
        {
            if (mask_data[a] > 0.5)
            {
                n_act++;
            }
        }
        if (n_act != n_out)
        {
            fprintf(stderr, "factordynrm: outmask '%s' active pixels %u != N_out %u\n", outmask_path,
                    n_act, n_out);
            free(mask_data);
            fdr_free_lat_res(lr);
            return -1;
        }
        lr->lat_pix_2d = (float *) calloc((size_t) npix2d, sizeof(float));
        if (lr->lat_pix_2d == NULL)
        {
            free(mask_data);
            fdr_free_lat_res(lr);
            return -1;
        }
        uint32_t pidx = 0;
        for (uint64_t a = 0; a < npix2d; a++)
        {
            if (mask_data[a] > 0.5)
            {
                lr->lat_pix_2d[a] = lr->pix_ok[pidx] ? (float) lr->lat_pix_1d[pidx] : 0.0f;
                pidx++;
            }
        }
        have_wfs_2d = 1;
    }
    else if (hdr->has_wfssize && hdr->wfsx > 0 && hdr->wfsy > 0 &&
             (uint64_t) hdr->wfsx * (uint64_t) hdr->wfsy == (uint64_t) n_out)
    {
        wfsx           = (uint32_t) hdr->wfsx;
        wfsy           = (uint32_t) hdr->wfsy;
        lr->lat_pix_2d = (float *) calloc((size_t) n_out, sizeof(float));
        if (lr->lat_pix_2d == NULL)
        {
            fdr_free_lat_res(lr);
            return -1;
        }
        for (uint32_t p = 0; p < n_out; p++)
        {
            lr->lat_pix_2d[p] = lr->pix_ok[p] ? (float) lr->lat_pix_1d[p] : 0.0f;
        }
        have_wfs_2d = 1;
    }

    uint32_t lat_p_valid = 0;
    double   lat_p_med   = 0.0;
    double   lat_p_std   = 0.0;
    double   lat_p_span  = 0.0;
    double   lat_p_gradx = 0.0;
    double   lat_p_grady = 0.0;
    {
        double *pvals = (double *) malloc(sizeof(double) * (size_t) n_out);
        double *pxc   = (double *) malloc(sizeof(double) * (size_t) n_out);
        double *pyc   = (double *) malloc(sizeof(double) * (size_t) n_out);
        if (!pvals || !pxc || !pyc)
        {
            free(pvals);
            free(pxc);
            free(pyc);
            free(mask_data);
            fdr_free_lat_res(lr);
            return -1;
        }
        if (have_wfs_2d && mask_data != NULL)
        {
            uint64_t npix2d = (uint64_t) wfsx * (uint64_t) wfsy;
            uint32_t pidx   = 0;
            for (uint64_t a = 0; a < npix2d; a++)
            {
                if (mask_data[a] > 0.5)
                {
                    if (lr->pix_ok[pidx])
                    {
                        pvals[lat_p_valid] = lr->lat_pix_1d[pidx];
                        pxc[lat_p_valid]   = (double) (a % wfsx);
                        pyc[lat_p_valid]   = (double) (a / wfsx);
                        lat_p_valid++;
                    }
                    pidx++;
                }
            }
        }
        else
        {
            for (uint32_t p = 0; p < n_out; p++)
            {
                if (lr->pix_ok[p])
                {
                    pvals[lat_p_valid] = lr->lat_pix_1d[p];
                    if (have_wfs_2d)
                    {
                        pxc[lat_p_valid] = (double) (p % wfsx);
                        pyc[lat_p_valid] = (double) (p / wfsx);
                    }
                    lat_p_valid++;
                }
            }
        }
        if (lat_p_valid > 0)
        {
            double mean_p = 0.0, mean_x = 0.0, mean_y = 0.0;
            for (uint32_t i = 0; i < lat_p_valid; i++)
            {
                mean_p += pvals[i];
                if (have_wfs_2d)
                {
                    mean_x += pxc[i];
                    mean_y += pyc[i];
                }
            }
            mean_p /= (double) lat_p_valid;
            mean_x /= (double) lat_p_valid;
            mean_y /= (double) lat_p_valid;

            double var_p = 0.0, sxx = 0.0, syy = 0.0, sxy = 0.0, sxt = 0.0, syt = 0.0;
            for (uint32_t i = 0; i < lat_p_valid; i++)
            {
                double dt = pvals[i] - mean_p;
                var_p    += dt * dt;
                if (have_wfs_2d)
                {
                    double dx = pxc[i] - mean_x;
                    double dy = pyc[i] - mean_y;
                    sxx      += dx * dx;
                    syy      += dy * dy;
                    sxy      += dx * dy;
                    sxt      += dx * dt;
                    syt      += dy * dt;
                }
            }
            lat_p_std = sqrt(var_p / (double) lat_p_valid);
            if (have_wfs_2d && lat_p_valid >= 3)
            {
                double det = sxx * syy - sxy * sxy;
                if (fabs(det) > 1.0e-12)
                {
                    double bx   = (syy * sxt - sxy * syt) / det;
                    double by   = (sxx * syt - sxy * sxt) / det;
                    lat_p_gradx = (wfsx > 1u) ? (bx * (double) (wfsx - 1u)) : 0.0;
                    lat_p_grady = (wfsy > 1u) ? (by * (double) (wfsy - 1u)) : 0.0;
                }
            }
            qsort(pvals, (size_t) lat_p_valid, sizeof(double), fdr_cmp_double);
            lat_p_med = (lat_p_valid % 2u == 1u)
                            ? pvals[lat_p_valid / 2u]
                            : 0.5 * (pvals[lat_p_valid / 2u - 1u] + pvals[lat_p_valid / 2u]);
            size_t i10 = (size_t) floor(0.10 * (double) (lat_p_valid - 1u));
            size_t i90 = (size_t) floor(0.90 * (double) (lat_p_valid - 1u));
            lat_p_span = pvals[i90] - pvals[i10];
        }
        free(pvals);
        free(pxc);
        free(pyc);
    }
    free(mask_data);

    lr->lat_mode_min = lat_mode_min;
    lr->lat_mode_max = lat_mode_max;
    lr->lat_mode_std = lat_mode_std;
    lr->lat_p_valid  = lat_p_valid;
    lr->lat_p_med    = lat_p_med;
    lr->lat_p_std    = lat_p_std;
    lr->lat_p_span   = lat_p_span;
    lr->lat_p_gradx  = lat_p_gradx;
    lr->lat_p_grady  = lat_p_grady;
    lr->have_wfs_2d  = have_wfs_2d;
    lr->wfsx         = wfsx;
    lr->wfsy         = wfsy;
    return 0;
}
