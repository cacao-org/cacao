// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    factor_dyn_resp_kernel.c
 * @brief   Dropped-bin repair, static RM construction, regularized SVD step
 *          projection, WFS-rate MIMO/diagonal impulse kernel extraction, and
 *          synthetic Kolmogorov PSOL benchmark for cacaoac-factordynrm.
 */

// MILK_CMAKE_MANDATE_LAPACKE
// MILK_CMAKE_REQUEST_BLAS

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "milk_blas_lapacke.h"
#include "factor_dyn_resp_internal.h"

/* ================================================================
 * 1.  DETERMINISTIC RNG & KOLMOGOROV PSOL BENCHMARK
 * ============================================================= */

static double fdr_randn(uint64_t *st)
{
    double u1 = 0.0;
    double u2 = 0.0;
    for (int i = 0; i < 2; i++)
    {
        uint64_t x = *st;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        *st      = x;
        double u = (double) ((x * 0x2545F4914F6CDD1DULL) >> 11) * (1.0 / 9007199254740992.0);
        if (i == 0)
        {
            u1 = (u < 1.0e-15) ? 1.0e-15 : u;
        }
        else
        {
            u2 = u;
        }
    }
    return sqrt(-2.0 * log(u1)) * cos(6.28318530717958647692 * u2);
}

/**
 * @brief Score 2-tap scalar delay, diagonal FIR, and MIMO FIR on a synthetic 1 kHz-like
 *        Kolmogorov AR(1) command stream against the unpruned full-length WFS-rate truth H_truth.
 */
static void fdr_bench_psol(const double *H_truth,
                           uint32_t      L_truth,
                           const double *H_mimo,
                           const double *H_diag,
                           uint32_t      L_kern,
                           uint32_t      n_in,
                           float        *out_2tap,
                           float        *out_diag,
                           float        *out_mimo)
{
    uint32_t n_sim  = 1600;
    uint32_t t_eval = (L_truth > L_kern ? L_truth : L_kern) + 4;
    if (t_eval + 128 >= n_sim || n_in == 0)
    {
        *out_2tap = 0.0f;
        *out_diag = 0.0f;
        *out_mimo = 0.0f;
        return;
    }

    double *u_cmd = (double *) calloc((size_t) n_sim * n_in, sizeof(double));
    double *y_tru = (double *) calloc((size_t) n_sim * n_in, sizeof(double));
    double *y_mim = (double *) calloc((size_t) n_sim * n_in, sizeof(double));
    double *y_dia = (double *) calloc((size_t) n_sim * n_in, sizeof(double));
    if (!u_cmd || !y_tru || !y_mim || !y_dia)
    {
        free(u_cmd);
        free(y_tru);
        free(y_mim);
        free(y_dia);
        return;
    }

    uint64_t rng = 0x51A7C0DE2026ULL;
    for (uint32_t m = 0; m < n_in; m++)
    {
        double rad = sqrt((double) (m + 1));
        double rho = 0.985 - 0.020 * rad;
        if (rho < 0.80)
        {
            rho = 0.80;
        }
        double amp = pow(rad + 1.0, -1.1) * sqrt(1.0 - rho * rho);
        for (uint32_t t = 1; t < n_sim; t++)
        {
            u_cmd[(size_t) t * n_in + m] =
                rho * u_cmd[(size_t) (t - 1) * n_in + m] + amp * fdr_randn(&rng);
        }
    }

    // Convolve truth, MIMO, and diag kernels: y[t] += u[t - l] * H[l]^T
    for (uint32_t l = 0; l < L_truth; l++)
    {
        uint32_t nrows = n_sim - l;
        cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasTrans, (int) nrows, (int) n_in, (int) n_in,
                    1.0, u_cmd, (int) n_in, &H_truth[(size_t) l * n_in * n_in], (int) n_in, 1.0,
                    &y_tru[(size_t) l * n_in], (int) n_in);
    }
    for (uint32_t l = 0; l < L_kern; l++)
    {
        uint32_t nrows = n_sim - l;
        cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasTrans, (int) nrows, (int) n_in, (int) n_in,
                    1.0, u_cmd, (int) n_in, &H_mimo[(size_t) l * n_in * n_in], (int) n_in, 1.0,
                    &y_mim[(size_t) l * n_in], (int) n_in);
        const double *hd = &H_diag[(size_t) l * n_in];
        for (uint32_t t = l; t < n_sim; t++)
        {
            const double *u_r = &u_cmd[(size_t) (t - l) * n_in];
            double       *y_r = &y_dia[(size_t) t * n_in];
            for (uint32_t m = 0; m < n_in; m++)
            {
                y_r[m] += hd[m] * u_r[m];
            }
        }
    }

    double s_tru = 0.0;
    double s_dia = 0.0;
    double s_mim = 0.0;
    for (uint32_t t = t_eval; t < n_sim; t++)
    {
        for (uint32_t m = 0; m < n_in; m++)
        {
            size_t idx = (size_t) t * n_in + m;
            double yt  = y_tru[idx];
            double ed  = yt - y_dia[idx];
            double em  = yt - y_mim[idx];
            s_tru     += yt * yt;
            s_dia     += ed * ed;
            s_mim     += em * em;
        }
    }

    // Best-fit 2-tap scalar latency observer (CACAO baseline)
    double best_2tap = 1.0e30;
    for (int step = 0; step <= 160; step++)
    {
        double   lat_c = 0.0 + 0.025 * (double) step;
        uint32_t li    = (uint32_t) lat_c;
        double   lf    = lat_c - (double) li;
        if (li + 1 >= t_eval)
        {
            break;
        }
        double s_err = 0.0;
        for (uint32_t t = t_eval; t < n_sim; t++)
        {
            const double *u0 = &u_cmd[(size_t) (t - li) * n_in];
            const double *u1 = &u_cmd[(size_t) (t - li - 1) * n_in];
            const double *yt = &y_tru[(size_t) t * n_in];
            for (uint32_t m = 0; m < n_in; m++)
            {
                double est = (1.0 - lf) * u0[m] + lf * u1[m];
                double e   = yt[m] - est;
                s_err     += e * e;
            }
        }
        if (s_err < best_2tap)
        {
            best_2tap = s_err;
        }
    }

    double denom = (s_tru > 1.0e-30) ? s_tru : 1.0e-30;
    *out_2tap    = (float) (100.0 * sqrt(best_2tap / denom));
    *out_diag    = (float) (100.0 * sqrt(s_dia / denom));
    *out_mimo    = (float) (100.0 * sqrt(s_mim / denom));

    free(u_cmd);
    free(y_tru);
    free(y_mim);
    free(y_dia);
}

/* ================================================================
 * 2.  DROPPED-BIN REPAIR & STATIC RM EXTRACTION
 * ============================================================= */

/**
 * @brief Repair dropped (t, mode) bins (cnt == 0 or late exact zero) by temporal interpolation.
 */
uint32_t fdr_repair_dropped_bins(double     *r3_raw,
                                 uint32_t    n_out,
                                 uint32_t    n_in,
                                 uint32_t    n_t,
                                 uint32_t    q0_bin,
                                 uint32_t    nbsubfr,
                                 const char *resp3d_path)
{
    uint8_t *valid = (uint8_t *) malloc((size_t) n_t * n_in);
    if (valid == NULL)
    {
        return 0;
    }
    memset(valid, 1, (size_t) n_t * n_in);

    // 1. Prefer authoritative <resp3d>_cnt.fits when present
    char    cnt_path[1024];
    double *cnt_data = NULL;
    int     na_c     = 0;
    long    ax_c[3]  = { 1, 1, 1 };
    int     have_cnt = 0;
    if (fdr_sibling_fits(resp3d_path, "_cnt.fits", cnt_path, sizeof(cnt_path)) == 0 &&
        fdr_load_fits_f64(cnt_path, &cnt_data, &na_c, ax_c, NULL) == 0)
    {
        if (na_c == 2 && (uint32_t) ax_c[0] == n_in && (uint32_t) ax_c[1] == n_t)
        {
            have_cnt = 1;
            for (uint32_t t = 0; t < n_t; t++)
            {
                for (uint32_t m = 0; m < n_in; m++)
                {
                    if (cnt_data[(size_t) t * n_in + m] < 0.5)
                    {
                        valid[(size_t) t * n_in + m] = 0;
                    }
                }
            }
        }
        free(cnt_data);
    }

    // 2. Fallback heuristic if _cnt.fits absent: detect exact-zero post-rise slices
    if (!have_cnt)
    {
        uint32_t t_chk0 = q0_bin + 3 * nbsubfr;
        for (uint32_t t = t_chk0; t < n_t; t++)
        {
            for (uint32_t m = 0; m < n_in; m++)
            {
                const double *v   = &r3_raw[((size_t) t * n_in + m) * n_out];
                double        nrm = 0.0;
                for (uint32_t p = 0; p < n_out; p++)
                {
                    nrm += v[p] * v[p];
                }
                if (nrm <= 1.0e-30)
                {
                    valid[(size_t) t * n_in + m] = 0;
                }
            }
        }
    }

    uint32_t n_repaired = 0;
    for (uint32_t m = 0; m < n_in; m++)
    {
        for (uint32_t t = 0; t < n_t; t++)
        {
            if (valid[(size_t) t * n_in + m])
            {
                continue;
            }
            int tp = (int) t - 1;
            while (tp >= 0 && !valid[(size_t) tp * n_in + m])
            {
                tp--;
            }
            int tn = (int) t + 1;
            while (tn < (int) n_t && !valid[(size_t) tn * n_in + m])
            {
                tn++;
            }
            double *dst = &r3_raw[((size_t) t * n_in + m) * n_out];
            if (tp >= 0 && tn < (int) n_t)
            {
                double        a  = (double) ((int) t - tp) / (double) (tn - tp);
                const double *vp = &r3_raw[((size_t) tp * n_in + m) * n_out];
                const double *vn = &r3_raw[((size_t) tn * n_in + m) * n_out];
                for (uint32_t p = 0; p < n_out; p++)
                {
                    dst[p] = (1.0 - a) * vp[p] + a * vn[p];
                }
                n_repaired++;
            }
            else if (tp >= 0)
            {
                const double *vp = &r3_raw[((size_t) tp * n_in + m) * n_out];
                memcpy(dst, vp, sizeof(double) * n_out);
                n_repaired++;
            }
            else if (tn < (int) n_t)
            {
                const double *vn = &r3_raw[((size_t) tn * n_in + m) * n_out];
                memcpy(dst, vn, sizeof(double) * n_out);
                n_repaired++;
            }
        }
    }

    free(valid);
    return n_repaired;
}

int fdr_load_or_build_static_rm(const char   *resp3d_path,
                                const char   *staticrm_path,
                                uint32_t      tail_fr_param,
                                const double *r3_raw,
                                uint32_t      n_out,
                                uint32_t      n_in,
                                uint32_t      n_t,
                                uint32_t      q0_bin,
                                uint32_t      nbsubfr,
                                double      **m_stat_out)
{
    double *m_stat    = NULL;
    int     have_stat = 0;
    *m_stat_out       = NULL;

    if (staticrm_path[0] != '\0' && strcmp(staticrm_path, "none") != 0)
    {
        int  na_s    = 0;
        long ax_s[3] = { 1, 1, 1 };
        if (fdr_load_fits_f64(staticrm_path, &m_stat, &na_s, ax_s, NULL) != 0 || na_s != 2 ||
            (uint32_t) ax_s[0] != n_out || (uint32_t) ax_s[1] != n_in)
        {
            fprintf(stderr, "factordynrm: invalid staticrm '%s' (expected %u x %u)\n",
                    staticrm_path, n_out, n_in);
            free(m_stat);
            return -1;
        }
        have_stat = 1;
    }
    if (!have_stat)
    {
        char auto_stat[1024];
        int  na_s    = 0;
        long ax_s[3] = { 1, 1, 1 };
        if (fdr_sibling_fits(resp3d_path, "_static.fits", auto_stat, sizeof(auto_stat)) == 0 &&
            fdr_load_fits_f64(auto_stat, &m_stat, &na_s, ax_s, NULL) == 0)
        {
            if (na_s == 2 && (uint32_t) ax_s[0] == n_out && (uint32_t) ax_s[1] == n_in)
            {
                have_stat = 1;
            }
            else
            {
                free(m_stat);
                m_stat = NULL;
            }
        }
    }
    if (!have_stat)
    {
        uint32_t tail_fr   = (tail_fr_param >= 1) ? tail_fr_param : 2;
        uint32_t tail_bins = tail_fr * nbsubfr;
        if (tail_bins >= n_t - q0_bin)
        {
            tail_bins = (n_t > q0_bin + 1) ? ((n_t - q0_bin) / 4 + 1) : 1;
        }
        uint32_t t_tail0 = n_t - tail_bins;
        m_stat           = (double *) calloc((size_t) n_in * n_out, sizeof(double));
        if (m_stat == NULL)
        {
            return -1;
        }
        for (uint32_t t = t_tail0; t < n_t; t++)
        {
            const double *sl = &r3_raw[(size_t) t * n_in * n_out];
            for (size_t idx = 0; idx < (size_t) n_in * n_out; idx++)
            {
                m_stat[idx] += sl[idx];
            }
        }
        double inv_tb = 1.0 / (double) tail_bins;
        for (size_t idx = 0; idx < (size_t) n_in * n_out; idx++)
        {
            m_stat[idx] *= inv_tb;
        }
    }

    *m_stat_out = m_stat;
    return 0;
}

/* ================================================================
 * 3.  SVD PROJECTION & WFS-RATE KERNEL EXTRACTION
 * ============================================================= */

int fdr_svd_project_step(const double *r3_raw,
                         const double *m_stat,
                         uint32_t      n_out,
                         uint32_t      n_in,
                         uint32_t      n_t,
                         uint32_t      q0_bin,
                         uint32_t      nbsubfr,
                         float         svdlim,
                         double      **s_sub_out,
                         double       *mean_ov_out,
                         double       *peak_off_out)
{
    *s_sub_out    = NULL;
    *mean_ov_out  = 0.0;
    *peak_off_out = 0.0;

    uint32_t k_svd  = (n_in < n_out) ? n_in : n_out;
    double  *m_copy = (double *) malloc(sizeof(double) * (size_t) n_in * n_out);
    double  *svd_s  = (double *) calloc(k_svd, sizeof(double));
    double  *svd_u  = (double *) malloc(sizeof(double) * (size_t) n_in * k_svd);
    double  *svd_vt = (double *) malloc(sizeof(double) * (size_t) k_svd * n_out);
    double  *c_pinv = (double *) calloc((size_t) n_in * n_out, sizeof(double));
    double  *s_sub  = (double *) calloc((size_t) n_t * n_in * n_in, sizeof(double));

    if (!m_copy || !svd_s || !svd_u || !svd_vt || !c_pinv || !s_sub)
    {
        free(m_copy);
        free(svd_s);
        free(svd_u);
        free(svd_vt);
        free(c_pinv);
        free(s_sub);
        return -1;
    }

    memcpy(m_copy, m_stat, sizeof(double) * (size_t) n_in * n_out);
    lapack_int info = LAPACKE_dgesdd(LAPACK_ROW_MAJOR, 'S', (lapack_int) n_in, (lapack_int) n_out,
                                     m_copy, (lapack_int) n_out, svd_s, svd_u, (lapack_int) k_svd,
                                     svd_vt, (lapack_int) n_out);
    if (info != 0 || svd_s[0] <= 1.0e-30)
    {
        fprintf(stderr, "factordynrm: SVD failed (info=%d, s0=%.3e)\n", (int) info, svd_s[0]);
        free(m_copy);
        free(svd_s);
        free(svd_u);
        free(svd_vt);
        free(c_pinv);
        free(s_sub);
        return -1;
    }

    double thr = ((svdlim > 0.0f) ? (double) svdlim : 1.0e-4) * svd_s[0];
    for (uint32_t r = 0; r < k_svd; r++)
    {
        double scale = (svd_s[r] > thr) ? (1.0 / svd_s[r]) : 0.0;
        for (uint32_t i = 0; i < n_in; i++)
        {
            svd_u[(size_t) i * k_svd + r] *= scale;
        }
    }
    cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, (int) n_in, (int) n_out, (int) k_svd,
                1.0, svd_u, (int) k_svd, svd_vt, (int) n_out, 0.0, c_pinv, (int) n_out);

    // Project every time slice t: S_sub[t] = C_pinv * R_raw[t]^T  [n_in x n_in]
    for (uint32_t t = 0; t < n_t; t++)
    {
        cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasTrans, (int) n_in, (int) n_in, (int) n_out,
                    1.0, c_pinv, (int) n_out, &r3_raw[(size_t) t * n_in * n_out], (int) n_out, 0.0,
                    &s_sub[(size_t) t * n_in * n_in], (int) n_in);
    }

    free(m_copy);
    free(svd_s);
    free(svd_u);
    free(svd_vt);
    free(c_pinv);

    // Sub-frame diagnostics (peak overshoot & peak transient off-diagonal coupling)
    double sum_ov = 0.0;
    for (uint32_t m = 0; m < n_in; m++)
    {
        double pk = 0.0;
        for (uint32_t t = q0_bin; t < n_t; t++)
        {
            double v = s_sub[(size_t) t * n_in * n_in + (size_t) m * n_in + m];
            if (v > pk)
            {
                pk = v;
            }
        }
        sum_ov += (pk - 1.0) * 100.0;
    }
    double mean_ov = sum_ov / (double) n_in;

    double   diag_dc = 0.0;
    uint32_t n_dc    = (2 * nbsubfr < n_t) ? (2 * nbsubfr) : 1;
    for (uint32_t t = n_t - n_dc; t < n_t; t++)
    {
        double dn2 = 0.0;
        for (uint32_t m = 0; m < n_in; m++)
        {
            double v = s_sub[(size_t) t * n_in * n_in + (size_t) m * n_in + m];
            dn2     += v * v;
        }
        diag_dc += sqrt(dn2);
    }
    diag_dc /= (double) n_dc;

    double peak_off = 0.0;
    for (uint32_t t = q0_bin; t < n_t; t++)
    {
        double        dn2 = 0.0;
        double        on2 = 0.0;
        const double *st  = &s_sub[(size_t) t * n_in * n_in];
        for (uint32_t i = 0; i < n_in; i++)
        {
            for (uint32_t j = 0; j < n_in; j++)
            {
                double v = st[(size_t) i * n_in + j];
                if (i == j)
                {
                    dn2 += v * v;
                }
                else
                {
                    on2 += v * v;
                }
            }
        }
        double dn = sqrt(dn2);
        if (dn >= 0.25 * diag_dc && dn > 1.0e-12)
        {
            double frac = 100.0 * sqrt(on2) / dn;
            if (frac > peak_off)
            {
                peak_off = frac;
            }
        }
    }

    *s_sub_out    = s_sub;
    *mean_ov_out  = mean_ov;
    *peak_off_out = peak_off;
    return 0;
}

void fdr_free_kern_res(FDR_KERN_RES *kr)
{
    if (kr == NULL)
    {
        return;
    }
    free(kr->S_wfs);
    free(kr->H_truth);
    free(kr->H_mimo);
    free(kr->H_diag);
    memset(kr, 0, sizeof(*kr));
}

int fdr_extract_wfs_kernels(const double *s_sub,
                            uint32_t      n_in,
                            uint32_t      n_t,
                            uint32_t      q0_bin,
                            uint32_t      nbsubfr,
                            float         phase_fr_param,
                            uint32_t      ntaps_param,
                            uint32_t      blocksize_param,
                            float         offdiag_thr_param,
                            FDR_KERN_RES *kr)
{
    memset(kr, 0, sizeof(*kr));

    // Sample WFS-rate step response at elapsed time tau_l = (l - phase_fr) * T_wfs
    // measdynresp bin q has center tau(q) = (q - q0_bin + 0.5) * dt_bin
    // => continuous bin index fbin(l) = q0_bin + (l - phase_fr) * nbsubfr - 0.5
    // When phase_fr < 0 (auto), phase_fr = 0.5 / nbsubfr selects exact bin q0 + l*nbsubfr - 1
    // (matching measdynresp phase_idx=0 immediate post-WFS RTC publish).
    // For l = 0, tau_0 <= 0 => strictly causal S_wfs[0] = 0 (H_eff[0] = 0).
    double phase_fr = (phase_fr_param < 0.0f) ? (0.5 / (double) nbsubfr) : (double) phase_fr_param;
    if (phase_fr >= 1.0)
    {
        phase_fr = 0.9999;
    }

    uint32_t avail_fr = 1;
    while ((double) q0_bin + ((double) avail_fr - phase_fr) * (double) nbsubfr - 0.5 <
           (double) (n_t - 1))
    {
        avail_fr++;
    }
    if (avail_fr < 3)
    {
        avail_fr = 3;
    }
    uint32_t L_truth = avail_fr;
    uint32_t L_kern  = (ntaps_param >= 2) ? ntaps_param : 12;
    if (L_kern > FDR_MAX_TAPS)
    {
        L_kern = FDR_MAX_TAPS;
    }
    if (L_kern > L_truth)
    {
        L_kern = L_truth;
    }

    size_t  nn      = (size_t) n_in * n_in;
    double *S_wfs   = (double *) calloc((size_t) L_truth * nn, sizeof(double));
    double *H_truth = (double *) calloc((size_t) L_truth * nn, sizeof(double));
    double *H_mimo  = (double *) calloc((size_t) L_kern * nn, sizeof(double));
    double *H_diag  = (double *) calloc((size_t) L_kern * n_in, sizeof(double));
    if (!S_wfs || !H_truth || !H_mimo || !H_diag)
    {
        free(S_wfs);
        free(H_truth);
        free(H_mimo);
        free(H_diag);
        return -1;
    }

    // S_wfs[0] remains 0 (strict causality); sample l = 1 .. L_truth - 1
    for (uint32_t l = 1; l < L_truth; l++)
    {
        double fbin = (double) q0_bin + ((double) l - phase_fr) * (double) nbsubfr - 0.5;
        if (fbin <= (double) q0_bin - 0.5)
        {
            continue;
        }
        if (fbin < 0.0)
        {
            fbin = 0.0;
        }
        if (fbin > (double) (n_t - 1))
        {
            fbin = (double) (n_t - 1);
        }
        uint32_t b0 = (uint32_t) floor(fbin);
        if (b0 >= n_t - 1)
        {
            b0 = n_t - 2;
        }
        double        frac = fbin - (double) b0;
        const double *s0   = &s_sub[(size_t) b0 * nn];
        const double *s1   = &s_sub[(size_t) (b0 + 1) * nn];
        double       *dst  = &S_wfs[(size_t) l * nn];
        for (size_t idx = 0; idx < nn; idx++)
        {
            dst[idx] = (1.0 - frac) * s0[idx] + frac * s1[idx];
        }
    }

    // Pre-closure tail error at S_wfs[L_kern - 2]
    double        tail_sq = 0.0;
    const double *s_pen   = &S_wfs[(size_t) (L_kern - 2) * nn];
    for (uint32_t i = 0; i < n_in; i++)
    {
        for (uint32_t j = 0; j < n_in; j++)
        {
            double target = (i == j) ? 1.0 : 0.0;
            double d      = s_pen[(size_t) i * n_in + j] - target;
            tail_sq      += d * d;
        }
    }
    double tail_err_pct = 100.0 * sqrt(tail_sq / (double) n_in);

    // Full-length truth impulse kernel H_truth (exact DC closure at L_truth - 1)
    memcpy(H_truth, S_wfs, sizeof(double) * nn);
    for (uint32_t l = 1; l + 1 < L_truth; l++)
    {
        for (size_t idx = 0; idx < nn; idx++)
        {
            H_truth[(size_t) l * nn + idx] =
                S_wfs[(size_t) l * nn + idx] - S_wfs[(size_t) (l - 1) * nn + idx];
        }
    }
    for (uint32_t i = 0; i < n_in; i++)
    {
        for (uint32_t j = 0; j < n_in; j++)
        {
            double target = (i == j) ? 1.0 : 0.0;
            size_t idx    = (size_t) i * n_in + j;
            H_truth[(size_t) (L_truth - 1) * nn + idx] =
                target - S_wfs[(size_t) (L_truth - 2) * nn + idx];
        }
    }

    // Truncated L_kern MIMO impulse kernel with exact DC closure at tap L_kern - 1
    memcpy(H_mimo, S_wfs, sizeof(double) * nn);
    for (uint32_t l = 1; l + 1 < L_kern; l++)
    {
        for (size_t idx = 0; idx < nn; idx++)
        {
            H_mimo[(size_t) l * nn + idx] =
                S_wfs[(size_t) l * nn + idx] - S_wfs[(size_t) (l - 1) * nn + idx];
        }
    }
    for (uint32_t i = 0; i < n_in; i++)
    {
        for (uint32_t j = 0; j < n_in; j++)
        {
            double target = (i == j) ? 1.0 : 0.0;
            size_t idx    = (size_t) i * n_in + j;
            H_mimo[(size_t) (L_kern - 1) * nn + idx] =
                target - S_wfs[(size_t) (L_kern - 2) * nn + idx];
        }
    }

    // Optional block-diagonal truncation and/or off-diagonal pruning, preserving sum H = I
    if (blocksize_param > 0 || offdiag_thr_param > 0.0f)
    {
        uint32_t blk = blocksize_param;
        double   oth = (offdiag_thr_param > 0.0f) ? (double) offdiag_thr_param : 0.0;
        for (uint32_t i = 0; i < n_in; i++)
        {
            for (uint32_t j = 0; j < n_in; j++)
            {
                if (i == j)
                {
                    continue;
                }
                int drop_pair = (blk > 0 && (i / blk) != (j / blk));
                if (drop_pair)
                {
                    for (uint32_t l = 0; l < L_kern; l++)
                    {
                        H_mimo[(size_t) l * nn + (size_t) i * n_in + j] = 0.0;
                    }
                }
                else if (oth > 0.0)
                {
                    double sum_od = 0.0;
                    for (uint32_t l = 0; l + 1 < L_kern; l++)
                    {
                        double *vp = &H_mimo[(size_t) l * nn + (size_t) i * n_in + j];
                        if (fabs(*vp) < oth)
                        {
                            *vp = 0.0;
                        }
                        sum_od += *vp;
                    }
                    H_mimo[(size_t) (L_kern - 1) * nn + (size_t) i * n_in + j] = -sum_od;
                }
            }
        }
    }

    // Extract normalized diagonal kernel H_diag[l, m] with sum_l H_diag[l, m] = 1.0
    double sum_lat = 0.0;
    for (uint32_t m = 0; m < n_in; m++)
    {
        double sd = 0.0;
        for (uint32_t l = 0; l < L_kern; l++)
        {
            double v                      = H_mimo[(size_t) l * nn + (size_t) m * n_in + m];
            H_diag[(size_t) l * n_in + m] = v;
            sd                           += v;
        }
        if (fabs(sd) > 1.0e-12)
        {
            double inv_sd = 1.0 / sd;
            for (uint32_t l = 0; l < L_kern; l++)
            {
                H_diag[(size_t) l * n_in + m] *= inv_sd;
            }
        }
        double cm = 0.0;
        for (uint32_t l = 0; l < L_kern; l++)
        {
            cm += (double) l * H_diag[(size_t) l * n_in + m];
        }
        sum_lat += cm;
    }
    double lat_cent = sum_lat / (double) n_in;

    // Verify exact DC gain error max |sum_l H_mimo[l] - I|
    double dc_err_max = 0.0;
    for (uint32_t i = 0; i < n_in; i++)
    {
        for (uint32_t j = 0; j < n_in; j++)
        {
            double s = 0.0;
            for (uint32_t l = 0; l < L_kern; l++)
            {
                s += H_mimo[(size_t) l * nn + (size_t) i * n_in + j];
            }
            double e = fabs(s - ((i == j) ? 1.0 : 0.0));
            if (e > dc_err_max)
            {
                dc_err_max = e;
            }
        }
    }

    // Synthetic Kolmogorov AR(1) PSOL benchmark (2-tap vs diag FIR vs MIMO FIR)
    float p2tap = 0.0f, pdiag = 0.0f, pmimo = 0.0f;
    fdr_bench_psol(H_truth, L_truth, H_mimo, H_diag, L_kern, n_in, &p2tap, &pdiag, &pmimo);

    kr->L_truth      = L_truth;
    kr->L_kern       = L_kern;
    kr->phase_fr     = phase_fr;
    kr->tail_err_pct = tail_err_pct;
    kr->lat_cent     = lat_cent;
    kr->dc_err_max   = dc_err_max;
    kr->p2tap        = p2tap;
    kr->pdiag        = pdiag;
    kr->pmimo        = pmimo;
    kr->S_wfs        = S_wfs;
    kr->H_truth      = H_truth;
    kr->H_mimo       = H_mimo;
    kr->H_diag       = H_diag;
    return 0;
}
