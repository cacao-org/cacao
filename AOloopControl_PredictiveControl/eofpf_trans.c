// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    eofpf_trans.c
 * @brief   Analytically continued modal translation operators (Dx, Dy) via von Karman RKHS
 *          continuation across spiders, central obstruction, and pupil edges; sparse top-K
 *          FITS/SHM I/O and L1-resident real-time application.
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

#define ET_PI 3.14159265358979323846

/* ---- Minimal self-contained radix-2 2D FFT (double precision, zero FFTW dep) ---- */

static uint32_t et_next_pow2(uint32_t v)
{
    uint32_t p = 2u;
    while (p < v && p < 256u)
    {
        p <<= 1;
    }
    return p;
}

static void et_fft1d(double *re, double *im, uint32_t n)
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
        double   ang = -2.0 * ET_PI / (double) len;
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

static void et_ifft2d_real(const double *f_re, const double *f_im, uint32_t n, double *out_re)
{
    size_t  nn = (size_t) n * n;
    double *re = (double *) malloc(sizeof(double) * nn);
    double *im = (double *) malloc(sizeof(double) * nn);
    if (!re || !im)
    {
        free(re);
        free(im);
        return;
    }
    for (size_t i = 0; i < nn; i++)
    {
        re[i] = f_re ? f_re[i] : 0.0;
        im[i] = f_im ? -f_im[i] : 0.0;
    }
    for (uint32_t y = 0; y < n; y++)
    {
        et_fft1d(re + (size_t) y * n, im + (size_t) y * n, n);
    }
    double col_r[256];
    double col_i[256];
    for (uint32_t x = 0; x < n; x++)
    {
        for (uint32_t y = 0; y < n; y++)
        {
            col_r[y] = re[(size_t) y * n + x];
            col_i[y] = im[(size_t) y * n + x];
        }
        et_fft1d(col_r, col_i, n);
        for (uint32_t y = 0; y < n; y++)
        {
            re[(size_t) y * n + x] = col_r[y];
        }
    }
    double inv_nn = 1.0 / (double) nn;
    for (size_t i = 0; i < nn; i++)
    {
        out_re[i] = re[i] * inv_nn;
    }
    free(im);
    free(re);
}

typedef struct
{
    uint32_t col;
    double   score;
} ET_COL_SCORE;

static int et_cmp_score_desc(const void *a, const void *b)
{
    double sa = ((const ET_COL_SCORE *) a)->score;
    double sb = ((const ET_COL_SCORE *) b)->score;
    return (sb > sa) - (sb < sa);
}

static int et_cmp_u32_asc(const void *a, const void *b)
{
    uint32_t ua = *(const uint32_t *) a;
    uint32_t ub = *(const uint32_t *) b;
    return (ua > ub) - (ua < ub);
}

void eofpf_trans_free(EOFPF_TRANS_OPS *ops)
{
    if (ops == NULL)
    {
        return;
    }
    free(ops->col_idx);
    free(ops->dx_w);
    free(ops->dy_w);
    free(ops->row_dx_n2);
    free(ops->row_dy_n2);
    memset(ops, 0, sizeof(*ops));
}

static void et_compute_row_norms(EOFPF_TRANS_OPS *ops)
{
    uint32_t M = ops->n_modes;
    uint32_t K = ops->K;
    for (uint32_t m = 0; m < M; m++)
    {
        double       nx2 = 0.0;
        double       ny2 = 0.0;
        const float *rx  = &ops->dx_w[(size_t) m * K];
        const float *ry  = &ops->dy_w[(size_t) m * K];
        for (uint32_t r = 0; r < K; r++)
        {
            double vx = (double) rx[r];
            double vy = (double) ry[r];
            nx2      += vx * vx;
            ny2      += vy * vy;
        }
        ops->row_dx_n2[m] = (float) nx2;
        ops->row_dy_n2[m] = (float) ny2;
    }
}

#ifdef USE_CFITSIO
static int et_read_mask_2d(const char *raw_path, uint32_t nx, uint32_t ny, uint8_t *mask_out)
{
    if (raw_path == NULL || raw_path[0] == '\0' || strcmp(raw_path, "none") == 0)
    {
        return 0;
    }
    const char *path   = (raw_path[0] == '!') ? (raw_path + 1) : raw_path;
    fitsfile   *fptr   = NULL;
    int         status = 0;
    if (fits_open_file(&fptr, path, READONLY, &status) != 0)
    {
        return 0;
    }
    int  naxis    = 0;
    long naxes[3] = { 1, 1, 1 };
    fits_get_img_dim(fptr, &naxis, &status);
    if (status != 0 || naxis < 2)
    {
        fits_close_file(fptr, &status);
        return 0;
    }
    fits_get_img_size(fptr, 2, naxes, &status);
    if (status != 0 || (uint32_t) naxes[0] != nx || (uint32_t) naxes[1] != ny)
    {
        fits_close_file(fptr, &status);
        return 0;
    }
    size_t npix = (size_t) nx * ny;
    float *buf  = (float *) malloc(sizeof(float) * npix);
    if (!buf)
    {
        fits_close_file(fptr, &status);
        return 0;
    }
    int anynul = 0;
    fits_read_img(fptr, TFLOAT, 1, (LONGLONG) npix, NULL, buf, &anynul, &status);
    fits_close_file(fptr, &status);
    if (status != 0)
    {
        free(buf);
        return 0;
    }
    uint32_t cnt = 0u;
    for (size_t i = 0; i < npix; i++)
    {
        uint8_t on  = (isfinite(buf[i]) && buf[i] > 0.5f) ? 1u : 0u;
        mask_out[i] = on;
        cnt        += on;
    }
    free(buf);
    return (cnt >= 16u) ? 1 : 0;
}
#endif

int eofpf_trans_build_from_dmmodes(EOFPF_TRANS_OPS *ops,
                                   const char      *dmmodes_path,
                                   const char      *dmmask_path,
                                   uint32_t         nbmode,
                                   uint32_t         k_req,
                                   float            pup_diam,
                                   float            dm_dx,
                                   float            l0_m)
{
    eofpf_trans_free(ops);
    if (dmmodes_path == NULL || dmmodes_path[0] == '\0' || strcmp(dmmodes_path, "none") == 0)
    {
        return -1;
    }

#ifdef USE_CFITSIO
    const char *path   = (dmmodes_path[0] == '!') ? (dmmodes_path + 1) : dmmodes_path;
    fitsfile   *fptr   = NULL;
    int         status = 0;
    if (fits_open_file(&fptr, path, READONLY, &status) != 0)
    {
        fprintf(stderr, "mkEOFPF(trans): cannot open dmmodes '%s'\n", path);
        return -1;
    }
    int  naxis    = 0;
    long naxes[3] = { 1, 1, 1 };
    fits_get_img_dim(fptr, &naxis, &status);
    if (status != 0 || naxis != 3)
    {
        fits_close_file(fptr, &status);
        fprintf(stderr, "mkEOFPF(trans): dmmodes '%s' must be 3D [nx,ny,M]\n", path);
        return -1;
    }
    fits_get_img_size(fptr, 3, naxes, &status);
    if (status != 0)
    {
        fits_close_file(fptr, &status);
        return -1;
    }

    uint32_t nx     = (uint32_t) naxes[0];
    uint32_t ny     = (uint32_t) naxes[1];
    uint32_t n_file = (uint32_t) naxes[2];
    uint32_t M      = (nbmode > 0u && nbmode < n_file) ? nbmode : n_file;
    uint32_t ngrid  = nx * ny;
    if (nx == 0u || ny == 0u || M < 2u)
    {
        fits_close_file(fptr, &status);
        return -1;
    }

    size_t nelem = (size_t) ngrid * M;
    float *raw   = (float *) malloc(sizeof(float) * nelem);
    if (!raw)
    {
        fits_close_file(fptr, &status);
        return -1;
    }
    int anynul = 0;
    fits_read_img(fptr, TFLOAT, 1, (LONGLONG) nelem, NULL, raw, &anynul, &status);
    fits_close_file(fptr, &status);
    if (status != 0)
    {
        free(raw);
        return -1;
    }

    /* 1. Determine illuminated pupil mask (explicit dmmask -> sibling dmmask.fits -> active) */
    uint8_t *mask = (uint8_t *) calloc(ngrid, sizeof(uint8_t));
    if (!mask)
    {
        free(raw);
        return -1;
    }
    int got_mask = et_read_mask_2d(dmmask_path, nx, ny, mask);
    if (!got_mask)
    {
        const char *slash = strrchr(path, '/');
        if (slash != NULL)
        {
            char   sib[1024];
            size_t dlen = (size_t) (slash - path);
            if (dlen + 16u < sizeof(sib))
            {
                memcpy(sib, path, dlen);
                snprintf(sib + dlen, sizeof(sib) - dlen, "/dmmask.fits");
                got_mask = et_read_mask_2d(sib, nx, ny, mask);
            }
        }
    }
    if (!got_mask)
    {
        for (uint32_t p = 0; p < ngrid; p++)
        {
            float mx = 0.0f;
            for (uint32_t m = 0; m < M; m++)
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
    for (uint32_t p = 0; p < ngrid; p++)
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
    double   *alpha = (double *) malloc(sizeof(double) * (size_t) npix * M);
    if (!iy_m || !ix_m || !M_pup || !alpha)
    {
        free(alpha);
        free(M_pup);
        free(ix_m);
        free(iy_m);
        free(mask);
        free(raw);
        return -1;
    }
    uint32_t pi = 0u;
    for (uint32_t y = 0; y < ny; y++)
    {
        for (uint32_t x = 0; x < nx; x++)
        {
            uint32_t p = y * nx + x;
            if (mask[p])
            {
                iy_m[pi] = y;
                ix_m[pi] = x;
                for (uint32_t m = 0; m < M; m++)
                {
                    float  v                      = raw[(size_t) m * ngrid + p];
                    double dv                     = isfinite(v) ? (double) v : 0.0;
                    M_pup[(size_t) m * npix + pi] = dv;
                    alpha[(size_t) pi * M + m]    = dv; /* M_pup^T for dposv */
                }
                pi++;
            }
        }
    }
    free(mask);
    free(raw);

    /* 2. Build von Karman RKHS kernel and its exact analytical derivatives on padded grid */
    uint32_t max_side = (nx > ny) ? nx : ny;
    uint32_t npad     = et_next_pow2(max_side + 32u);
    if (npad < 64u)
    {
        npad = 64u;
    }
    if (npad > 256u)
    {
        npad = 256u;
    }
    size_t  nn     = (size_t) npad * npad;
    double  dx_act = (dm_dx > 1.0e-5f) ? (double) dm_dx
                                       : (((pup_diam > 0.1f) ? (double) pup_diam : 8.0) /
                                          (double) max_side);
    double  l0     = (l0_m > 0.5f) ? (double) l0_m : 25.0;
    double  k02    = (dx_act / l0) * (dx_act / l0);

    double *pk      = (double *) malloc(sizeof(double) * nn);
    double *pkx_im  = (double *) malloc(sizeof(double) * nn);
    double *pky_im  = (double *) malloc(sizeof(double) * nn);
    double *K_grid  = (double *) malloc(sizeof(double) * nn);
    double *Kx_grid = (double *) malloc(sizeof(double) * nn);
    double *Ky_grid = (double *) malloc(sizeof(double) * nn);
    if (!pk || !pkx_im || !pky_im || !K_grid || !Kx_grid || !Ky_grid)
    {
        free(Ky_grid);
        free(Kx_grid);
        free(K_grid);
        free(pky_im);
        free(pkx_im);
        free(pk);
        free(alpha);
        free(M_pup);
        free(ix_m);
        free(iy_m);
        return -1;
    }

    double pk_max = 0.0;
    for (uint32_t ky = 0; ky < npad; ky++)
    {
        int    iy = (ky <= npad / 2u) ? (int) ky : ((int) ky - (int) npad);
        double fy = (double) iy / (double) npad;
        for (uint32_t kx = 0; kx < npad; kx++)
        {
            int    ix  = (kx <= npad / 2u) ? (int) kx : ((int) kx - (int) npad);
            double fx  = (double) ix / (double) npad;
            double fr2 = fx * fx + fy * fy;
            double fr  = sqrt(fr2);
            double tap = exp(-pow(fr / 0.50, 8.0));
            double val = pow(fr2 + k02, -11.0 / 6.0) * tap;
            size_t idx = (size_t) ky * npad + kx;
            pk[idx]    = val;
            if (val > pk_max)
            {
                pk_max = val;
            }
        }
    }
    pk[0] = 1000.0 * pk_max;
    for (uint32_t ky = 0; ky < npad; ky++)
    {
        int    iy = (ky <= npad / 2u) ? (int) ky : ((int) ky - (int) npad);
        double fy = (double) iy / (double) npad;
        for (uint32_t kx = 0; kx < npad; kx++)
        {
            int    ix   = (kx <= npad / 2u) ? (int) kx : ((int) kx - (int) npad);
            double fx   = (double) ix / (double) npad;
            size_t idx  = (size_t) ky * npad + kx;
            pkx_im[idx] = 2.0 * ET_PI * fx * pk[idx];
            pky_im[idx] = 2.0 * ET_PI * fy * pk[idx];
        }
    }

    et_ifft2d_real(pk, NULL, npad, K_grid);
    et_ifft2d_real(NULL, pkx_im, npad, Kx_grid);
    et_ifft2d_real(NULL, pky_im, npad, Ky_grid);
    free(pky_im);
    free(pkx_im);
    free(pk);

    /* 3. RKHS analytical continuation solve: (K_pp + reg_k I) alpha = M_pup^T */
    double *K_pp = (double *) malloc(sizeof(double) * (size_t) npix * npix);
    if (!K_pp)
    {
        free(Ky_grid);
        free(Kx_grid);
        free(K_grid);
        free(alpha);
        free(M_pup);
        free(ix_m);
        free(iy_m);
        return -1;
    }
    double tr_k = 0.0;
#pragma omp parallel for schedule(static) reduction(+ : tr_k)
    for (uint32_t p = 0; p < npix; p++)
    {
        double  *krow = &K_pp[(size_t) p * npix];
        uint32_t yp   = iy_m[p];
        uint32_t xp   = ix_m[p];
        for (uint32_t q = 0; q < npix; q++)
        {
            uint32_t dy = (yp + npad - iy_m[q]) & (npad - 1u);
            uint32_t dx = (xp + npad - ix_m[q]) & (npad - 1u);
            krow[q]     = K_grid[(size_t) dy * npad + dx];
        }
        tr_k += krow[p];
    }
    free(K_grid);
    double reg_k = 1.0e-4 * (tr_k / (double) npix);
    for (uint32_t p = 0; p < npix; p++)
    {
        K_pp[(size_t) p * npix + p] += reg_k;
    }

    lapack_int info = LAPACKE_dposv(LAPACK_ROW_MAJOR, 'U', (lapack_int) npix, (lapack_int) M, K_pp,
                                    (lapack_int) npix, alpha, (lapack_int) M);
    if (info != 0)
    {
        fprintf(stderr, "mkEOFPF(trans): RKHS continuation Cholesky failed (info=%d)\n",
                (int) info);
        free(K_pp);
        free(Ky_grid);
        free(Kx_grid);
        free(alpha);
        free(M_pup);
        free(ix_m);
        free(iy_m);
        return -1;
    }

    /* 4. Exact analytically continued pupil derivatives: dMx = Kx_pp @ alpha, dMy = Ky_pp @ a */
    double *dMx = (double *) malloc(sizeof(double) * (size_t) npix * M);
    double *dMy = (double *) malloc(sizeof(double) * (size_t) npix * M);
    if (!dMx || !dMy)
    {
        free(dMy);
        free(dMx);
        free(K_pp);
        free(Ky_grid);
        free(Kx_grid);
        free(alpha);
        free(M_pup);
        free(ix_m);
        free(iy_m);
        return -1;
    }
    /* Reuse K_pp buffer for Kx_pp, then Ky_pp to minimize peak RAM */
#pragma omp parallel for schedule(static)
    for (uint32_t p = 0; p < npix; p++)
    {
        double  *krow = &K_pp[(size_t) p * npix];
        uint32_t yp   = iy_m[p];
        uint32_t xp   = ix_m[p];
        for (uint32_t q = 0; q < npix; q++)
        {
            uint32_t dy = (yp + npad - iy_m[q]) & (npad - 1u);
            uint32_t dx = (xp + npad - ix_m[q]) & (npad - 1u);
            krow[q]     = Kx_grid[(size_t) dy * npad + dx];
        }
    }
    free(Kx_grid);
    cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, (int) npix, (int) M, (int) npix, 1.0,
                K_pp, (int) npix, alpha, (int) M, 0.0, dMx, (int) M);

#pragma omp parallel for schedule(static)
    for (uint32_t p = 0; p < npix; p++)
    {
        double  *krow = &K_pp[(size_t) p * npix];
        uint32_t yp   = iy_m[p];
        uint32_t xp   = ix_m[p];
        for (uint32_t q = 0; q < npix; q++)
        {
            uint32_t dy = (yp + npad - iy_m[q]) & (npad - 1u);
            uint32_t dx = (xp + npad - ix_m[q]) & (npad - 1u);
            krow[q]     = Ky_grid[(size_t) dy * npad + dx];
        }
    }
    free(Ky_grid);
    cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, (int) npix, (int) M, (int) npix, 1.0,
                K_pp, (int) npix, alpha, (int) M, 0.0, dMy, (int) M);
    free(K_pp);
    free(alpha);
    free(ix_m);
    free(iy_m);

    /* 5. Pupil dual basis W_pup = (M_pup M_pup^T + 1e-5*tr/M I)^{-1} M_pup */
    double *G_m = (double *) malloc(sizeof(double) * (size_t) M * M);
    if (!G_m)
    {
        free(dMy);
        free(dMx);
        free(M_pup);
        return -1;
    }
    cblas_dsyrk(CblasRowMajor, CblasUpper, CblasNoTrans, (int) M, (int) npix, 1.0, M_pup,
                (int) npix, 0.0, G_m, (int) M);
    double tr_m = 0.0;
    for (uint32_t m = 0; m < M; m++)
    {
        tr_m += G_m[(size_t) m * M + m];
    }
    double reg_m = 1.0e-5 * ((tr_m > 1.0e-30) ? (tr_m / (double) M) : 1.0);
    for (uint32_t m = 0; m < M; m++)
    {
        G_m[(size_t) m * M + m] += reg_m;
    }
    info = LAPACKE_dposv(LAPACK_ROW_MAJOR, 'U', (lapack_int) M, (lapack_int) npix, G_m,
                         (lapack_int) M, M_pup, (lapack_int) npix);
    free(G_m);
    if (info != 0)
    {
        fprintf(stderr, "mkEOFPF(trans): dual basis Cholesky failed (info=%d)\n", (int) info);
        free(dMy);
        free(dMx);
        free(M_pup);
        return -1;
    }

    /* 6. Modal translation generators Dx = W_pup @ dMx, Dy = W_pup @ dMy [M x M] */
    double *Dx = (double *) malloc(sizeof(double) * (size_t) M * M);
    double *Dy = (double *) malloc(sizeof(double) * (size_t) M * M);
    if (!Dx || !Dy)
    {
        free(Dy);
        free(Dx);
        free(dMy);
        free(dMx);
        free(M_pup);
        return -1;
    }
    cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, (int) M, (int) M, (int) npix, 1.0,
                M_pup, (int) npix, dMx, (int) M, 0.0, Dx, (int) M);
    cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, (int) M, (int) M, (int) npix, 1.0,
                M_pup, (int) npix, dMy, (int) M, 0.0, Dy, (int) M);
    free(M_pup);
    free(dMy);
    free(dMx);

    /* 7. Extract shared top-K columns per row (excluding self j==m), sorted ascending for L1 */
    uint32_t K = (k_req >= 4u) ? k_req : 64u;
    if (K > EOFPF_TRANS_MAX_K)
    {
        K = EOFPF_TRANS_MAX_K;
    }
    if (K > M - 1u)
    {
        K = M - 1u;
    }

    ops->n_modes   = M;
    ops->K         = K;
    ops->col_idx   = (uint32_t *) malloc(sizeof(uint32_t) * (size_t) M * K);
    ops->dx_w      = (float *) malloc(sizeof(float) * (size_t) M * K);
    ops->dy_w      = (float *) malloc(sizeof(float) * (size_t) M * K);
    ops->row_dx_n2 = (float *) calloc(M, sizeof(float));
    ops->row_dy_n2 = (float *) calloc(M, sizeof(float));
    if (!ops->col_idx || !ops->dx_w || !ops->dy_w || !ops->row_dx_n2 || !ops->row_dy_n2)
    {
        free(Dy);
        free(Dx);
        eofpf_trans_free(ops);
        return -1;
    }

#pragma omp parallel
    {
        ET_COL_SCORE *sc   = (ET_COL_SCORE *) malloc(sizeof(ET_COL_SCORE) * M);
        uint32_t     *cols = (uint32_t *) malloc(sizeof(uint32_t) * K);
        if (sc && cols)
        {
#pragma omp for schedule(static)
            for (uint32_t m = 0; m < M; m++)
            {
                const double *rx = &Dx[(size_t) m * M];
                const double *ry = &Dy[(size_t) m * M];
                uint32_t      nc = 0u;
                for (uint32_t j = 0; j < M; j++)
                {
                    if (j == m)
                    {
                        continue;
                    }
                    sc[nc].col   = j;
                    sc[nc].score = rx[j] * rx[j] + ry[j] * ry[j];
                    nc++;
                }
                qsort(sc, nc, sizeof(ET_COL_SCORE), et_cmp_score_desc);
                for (uint32_t r = 0; r < K; r++)
                {
                    cols[r] = sc[r].col;
                }
                qsort(cols, K, sizeof(uint32_t), et_cmp_u32_asc);
                uint32_t *d_idx = &ops->col_idx[(size_t) m * K];
                float    *d_x   = &ops->dx_w[(size_t) m * K];
                float    *d_y   = &ops->dy_w[(size_t) m * K];
                for (uint32_t r = 0; r < K; r++)
                {
                    uint32_t c = cols[r];
                    d_idx[r]   = c;
                    d_x[r]     = (float) rx[c];
                    d_y[r]     = (float) ry[c];
                }
            }
        }
        free(cols);
        free(sc);
    }

    free(Dy);
    free(Dx);
    et_compute_row_norms(ops);
    ops->ready = 1;
    printf("[mkEOFPF] built sparse RKHS translation ops (M=%u, K=%u, npix=%u, npad=%u, mask=%s)\n",
           M, K, npix, npad, got_mask ? "dmmask" : "support");
    return 1;
#else
    (void) dmmask_path;
    (void) nbmode;
    (void) k_req;
    (void) pup_diam;
    (void) dm_dx;
    (void) l0_m;
    return -1;
#endif
}

int eofpf_trans_save_fits(const EOFPF_TRANS_OPS *ops, const char *path)
{
    if (ops == NULL || !ops->ready || path == NULL || path[0] == '\0')
    {
        return -1;
    }
#ifdef USE_CFITSIO
    char fpath[1040];
    if (path[0] == '!')
    {
        snprintf(fpath, sizeof(fpath), "%s", path);
    }
    else
    {
        snprintf(fpath, sizeof(fpath), "!%s", path);
    }
    fitsfile *fptr   = NULL;
    int       status = 0;
    if (fits_create_file(&fptr, fpath, &status) != 0)
    {
        return -1;
    }
    long naxes[3] = { (long) ops->K, (long) ops->n_modes, 3L };
    fits_create_img(fptr, FLOAT_IMG, 3, naxes, &status);
    size_t plane = (size_t) ops->n_modes * ops->K;
    float *buf   = (float *) malloc(sizeof(float) * 3u * plane);
    if (!buf)
    {
        fits_close_file(fptr, &status);
        return -1;
    }
    eofpf_trans_to_shm_array(ops, buf);
    fits_write_img(fptr, TFLOAT, 1, (LONGLONG) (3u * plane), buf, &status);
    long lm = (long) ops->n_modes;
    long lk = (long) ops->K;
    fits_update_key(fptr, TLONG, "NBMODE", &lm, "Number of modes in Dx/Dy", &status);
    fits_update_key(fptr, TLONG, "TRANSK", &lk, "Sparse top-K entries per mode row", &status);
    free(buf);
    fits_close_file(fptr, &status);
    return (status == 0) ? 0 : -1;
#else
    return -1;
#endif
}

int eofpf_trans_load_fits(EOFPF_TRANS_OPS *ops, const char *path, uint32_t nbmode)
{
    eofpf_trans_free(ops);
    if (path == NULL || path[0] == '\0' || strcmp(path, "none") == 0)
    {
        return -1;
    }
#ifdef USE_CFITSIO
    const char *p      = (path[0] == '!') ? (path + 1) : path;
    fitsfile   *fptr   = NULL;
    int         status = 0;
    if (fits_open_file(&fptr, p, READONLY, &status) != 0)
    {
        return -1;
    }
    int  naxis    = 0;
    long naxes[3] = { 1, 1, 1 };
    fits_get_img_dim(fptr, &naxis, &status);
    if (status != 0 || naxis != 3)
    {
        fits_close_file(fptr, &status);
        return -1;
    }
    fits_get_img_size(fptr, 3, naxes, &status);
    if (status != 0 || naxes[2] != 3 || naxes[0] <= 0 || naxes[1] <= 0)
    {
        fits_close_file(fptr, &status);
        return -1;
    }
    uint32_t K      = (uint32_t) naxes[0];
    uint32_t M_file = (uint32_t) naxes[1];
    size_t   nelem  = (size_t) K * M_file * 3u;
    float   *buf    = (float *) malloc(sizeof(float) * nelem);
    if (!buf)
    {
        fits_close_file(fptr, &status);
        return -1;
    }
    int anynul = 0;
    fits_read_img(fptr, TFLOAT, 1, (LONGLONG) nelem, NULL, buf, &anynul, &status);
    fits_close_file(fptr, &status);
    if (status != 0)
    {
        free(buf);
        return -1;
    }
    uint32_t M_use = (nbmode > 0u && nbmode < M_file) ? nbmode : M_file;
    int      rc    = 0;
    if (M_use == M_file)
    {
        rc = eofpf_trans_from_shm_array(ops, buf, K, M_use);
    }
    else
    {
        size_t plane_file = (size_t) M_file * K;
        size_t plane_use  = (size_t) M_use * K;
        float *packed     = (float *) malloc(sizeof(float) * 3u * plane_use);
        if (!packed)
        {
            free(buf);
            return -1;
        }
        memcpy(packed, buf, sizeof(float) * plane_use);
        memcpy(packed + plane_use, buf + plane_file, sizeof(float) * plane_use);
        memcpy(packed + 2u * plane_use, buf + 2u * plane_file, sizeof(float) * plane_use);
        rc = eofpf_trans_from_shm_array(ops, packed, K, M_use);
        free(packed);
    }
    free(buf);
    return rc;
#else
    (void) nbmode;
    return -1;
#endif
}

int eofpf_trans_from_shm_array(EOFPF_TRANS_OPS *ops,
                               const float     *arr,
                               uint32_t         K,
                               uint32_t         M)
{
    eofpf_trans_free(ops);
    if (arr == NULL || K == 0u || M == 0u || K > EOFPF_TRANS_MAX_K)
    {
        return -1;
    }
    size_t plane   = (size_t) M * K;
    ops->n_modes   = M;
    ops->K         = K;
    ops->col_idx   = (uint32_t *) malloc(sizeof(uint32_t) * plane);
    ops->dx_w      = (float *) malloc(sizeof(float) * plane);
    ops->dy_w      = (float *) malloc(sizeof(float) * plane);
    ops->row_dx_n2 = (float *) calloc(M, sizeof(float));
    ops->row_dy_n2 = (float *) calloc(M, sizeof(float));
    if (!ops->col_idx || !ops->dx_w || !ops->dy_w || !ops->row_dx_n2 || !ops->row_dy_n2)
    {
        eofpf_trans_free(ops);
        return -1;
    }
    const float *p_idx = arr;
    const float *p_dx  = arr + plane;
    const float *p_dy  = arr + 2u * plane;
    for (size_t i = 0; i < plane; i++)
    {
        float    fv = p_idx[i];
        uint32_t c  = (isfinite(fv) && fv >= 0.0f) ? (uint32_t) (fv + 0.5f) : M;
        if (c >= M)
        {
            ops->col_idx[i] = 0u;
            ops->dx_w[i]    = 0.0f;
            ops->dy_w[i]    = 0.0f;
        }
        else
        {
            ops->col_idx[i] = c;
            ops->dx_w[i]    = isfinite(p_dx[i]) ? p_dx[i] : 0.0f;
            ops->dy_w[i]    = isfinite(p_dy[i]) ? p_dy[i] : 0.0f;
        }
    }
    et_compute_row_norms(ops);
    ops->ready = 1;
    return 1;
}

void eofpf_trans_to_shm_array(const EOFPF_TRANS_OPS *ops, float *arr)
{
    if (ops == NULL || !ops->ready || arr == NULL)
    {
        return;
    }
    size_t plane = (size_t) ops->n_modes * ops->K;
    float *p_idx = arr;
    float *p_dx  = arr + plane;
    float *p_dy  = arr + 2u * plane;
    for (size_t i = 0; i < plane; i++)
    {
        p_idx[i] = (float) ops->col_idx[i];
        p_dx[i]  = ops->dx_w[i];
        p_dy[i]  = ops->dy_w[i];
    }
}

void eofpf_trans_apply_frame(const EOFPF_TRANS_OPS *ops,
                             const float           *a_in,
                             uint32_t               nbmode,
                             float                 *gx_out,
                             float                 *gy_out,
                             int                    nthreads)
{
    if (ops == NULL || !ops->ready || a_in == NULL || gx_out == NULL || gy_out == NULL)
    {
        return;
    }
    uint32_t M = (ops->n_modes < nbmode) ? ops->n_modes : nbmode;
    uint32_t K = ops->K;
    int      nt = (nthreads >= 1 && nthreads <= 16) ? nthreads : 1;

    const uint32_t *restrict col_idx = ops->col_idx;
    const float *restrict dx_w       = ops->dx_w;
    const float *restrict dy_w       = ops->dy_w;

#pragma omp parallel for schedule(static) num_threads(nt) if (nt > 1 && M >= 128u)
    for (uint32_t m = 0; m < M; m++)
    {
        const uint32_t *restrict ci = &col_idx[(size_t) m * K];
        const float *restrict rx    = &dx_w[(size_t) m * K];
        const float *restrict ry    = &dy_w[(size_t) m * K];
        float sx                    = 0.0f;
        float sy                    = 0.0f;
        for (uint32_t r = 0; r < K; r++)
        {
            float av = a_in[ci[r]];
            sx      += rx[r] * av;
            sy      += ry[r] * av;
        }
        gx_out[m] = sx;
        gy_out[m] = sy;
    }
    for (uint32_t m = M; m < nbmode; m++)
    {
        gx_out[m] = 0.0f;
        gy_out[m] = 0.0f;
    }
}

void eofpf_trans_apply_batch(const EOFPF_TRANS_OPS *ops,
                             const float           *a_fm,
                             uint32_t               n_frames,
                             uint32_t               nbmode,
                             float                 *gx_fm,
                             float                 *gy_fm)
{
    if (ops == NULL || !ops->ready || n_frames == 0u)
    {
        return;
    }
    uint32_t M = (ops->n_modes < nbmode) ? ops->n_modes : nbmode;
    uint32_t K = ops->K;

    const uint32_t *restrict col_idx = ops->col_idx;
    const float *restrict dx_w       = ops->dx_w;
    const float *restrict dy_w       = ops->dy_w;

#pragma omp parallel for schedule(static)
    for (uint32_t t = 0; t < n_frames; t++)
    {
        const float *restrict a_t = &a_fm[(size_t) t * nbmode];
        float *restrict gx_t      = &gx_fm[(size_t) t * nbmode];
        float *restrict gy_t      = &gy_fm[(size_t) t * nbmode];
        for (uint32_t m = 0; m < M; m++)
        {
            const uint32_t *restrict ci = &col_idx[(size_t) m * K];
            const float *restrict rx    = &dx_w[(size_t) m * K];
            const float *restrict ry    = &dy_w[(size_t) m * K];
            float sx                    = 0.0f;
            float sy                    = 0.0f;
            for (uint32_t r = 0; r < K; r++)
            {
                float av = a_t[ci[r]];
                sx      += rx[r] * av;
                sy      += ry[r] * av;
            }
            gx_t[m] = sx;
            gy_t[m] = sy;
        }
        for (uint32_t m = M; m < nbmode; m++)
        {
            gx_t[m] = 0.0f;
            gy_t[m] = 0.0f;
        }
    }
}
