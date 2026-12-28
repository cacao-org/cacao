// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    pyrwfs_math.c
 * @brief   Self-contained numeric primitives for Pyramid WFS geometry detection
 */

#include "pyrwfs_tlm_internal.h"

/* Exact 3x3 linear solver for Kasa circle fit */
int pyrwfs_solve_3x3(double A[3][3], double b[3], double x[3])
{
    double M[3][4];
    for (int i = 0; i < 3; i++)
    {
        for (int j = 0; j < 3; j++)
        {
            M[i][j] = A[i][j];
        }
        M[i][3] = b[i];
    }
    for (int col = 0; col < 3; col++)
    {
        int    piv = col;
        double am  = fabs(M[col][col]);
        for (int r = col + 1; r < 3; r++)
        {
            if (fabs(M[r][col]) > am)
            {
                am  = fabs(M[r][col]);
                piv = r;
            }
        }
        if (am < 1e-12)
        {
            return -1;
        }
        if (piv != col)
        {
            for (int j = col; j < 4; j++)
            {
                double t  = M[col][j];
                M[col][j] = M[piv][j];
                M[piv][j] = t;
            }
        }
        double d = M[col][col];
        for (int r = col + 1; r < 3; r++)
        {
            double f = M[r][col] / d;
            for (int j = col; j < 4; j++)
            {
                M[r][j] -= f * M[col][j];
            }
        }
    }
    for (int i = 2; i >= 0; i--)
    {
        double s = M[i][3];
        for (int j = i + 1; j < 3; j++)
        {
            s -= M[i][j] * x[j];
        }
        x[i] = s / M[i][i];
    }
    return 0;
}

static int pyrwfs_cmp_double(const void *a, const void *b)
{
    double da = *(const double *) a;
    double db = *(const double *) b;
    return (da < db) ? -1 : ((da > db) ? 1 : 0);
}

double pyrwfs_percentile_double(const double *vals, size_t n, double frac)
{
    if (vals == NULL || n == 0u)
    {
        return 0.0;
    }
    double *tmp = (double *) malloc(n * sizeof(double));
    if (tmp == NULL)
    {
        return vals[0];
    }
    memcpy(tmp, vals, n * sizeof(double));
    qsort(tmp, n, sizeof(double), pyrwfs_cmp_double);
    if (frac <= 0.0)
    {
        double r = tmp[0];
        free(tmp);
        return r;
    }
    if (frac >= 1.0)
    {
        double r = tmp[n - 1u];
        free(tmp);
        return r;
    }
    double pos = frac * (double) (n - 1u);
    size_t i0  = (size_t) floor(pos);
    size_t i1  = (i0 + 1u < n) ? (i0 + 1u) : i0;
    double f   = pos - (double) i0;
    double r   = tmp[i0] + f * (tmp[i1] - tmp[i0]);
    free(tmp);
    return r;
}

uint32_t pyrwfs_next_pow2(uint32_t v)
{
    uint32_t p = 8u;
    while (p < v && p < (1u << 30))
    {
        p <<= 1u;
    }
    return p;
}

/* Self-contained iterative radix-2 Cooley-Tukey 1D FFT (inv=0 forward, inv=1 inverse/N) */
void pyrwfs_fft1d(double *re, double *im, uint32_t n, int inv)
{
    for (uint32_t i = 1u, j = 0u; i < n; i++)
    {
        uint32_t bit = n >> 1u;
        for (; j & bit; bit >>= 1u)
        {
            j ^= bit;
        }
        j ^= bit;
        if (i < j)
        {
            double tr = re[i];
            re[i]     = re[j];
            re[j]     = tr;
            double ti = im[i];
            im[i]     = im[j];
            im[j]     = ti;
        }
    }

    const double sign = inv ? 1.0 : -1.0;
    for (uint32_t len = 2u; len <= n; len <<= 1u)
    {
        double   ang  = sign * (2.0 * 3.14159265358979323846) / (double) len;
        double   wlr  = cos(ang);
        double   wli  = sin(ang);
        uint32_t half = len >> 1u;
        for (uint32_t i = 0u; i < n; i += len)
        {
            double wr = 1.0;
            double wi = 0.0;
            for (uint32_t j = 0u; j < half; j++)
            {
                uint32_t u  = i + j;
                uint32_t v  = u + half;
                double   vr = re[v] * wr - im[v] * wi;
                double   vi = re[v] * wi + im[v] * wr;
                re[v]       = re[u] - vr;
                im[v]       = im[u] - vi;
                re[u] += vr;
                im[u] += vi;
                double nwr = wr * wlr - wi * wli;
                wi         = wr * wli + wi * wlr;
                wr         = nwr;
            }
        }
    }

    if (inv)
    {
        double invn = 1.0 / (double) n;
        for (uint32_t i = 0u; i < n; i++)
        {
            re[i] *= invn;
            im[i] *= invn;
        }
    }
}

/* 2D radix-2 complex FFT (nx, ny must be powers of 2; tmp_re/tmp_im >= ny doubles) */
void pyrwfs_fft2d(double  *re,
                  double  *im,
                  uint32_t nx,
                  uint32_t ny,
                  int      inv,
                  double  *tmp_re,
                  double  *tmp_im)
{
    for (uint32_t y = 0u; y < ny; y++)
    {
        pyrwfs_fft1d(re + (size_t) y * nx, im + (size_t) y * nx, nx, inv);
    }
    for (uint32_t x = 0u; x < nx; x++)
    {
        for (uint32_t y = 0u; y < ny; y++)
        {
            tmp_re[y] = re[(size_t) y * nx + x];
            tmp_im[y] = im[(size_t) y * nx + x];
        }
        pyrwfs_fft1d(tmp_re, tmp_im, ny, inv);
        for (uint32_t y = 0u; y < ny; y++)
        {
            re[(size_t) y * nx + x] = tmp_re[y];
            im[(size_t) y * nx + x] = tmp_im[y];
        }
    }
}

/* Catmull-Rom bicubic interpolation and exact gradient on a 2D double table */
void pyrwfs_bicubic_eval(const double *tab,
                         int           nx,
                         int           ny,
                         double        x,
                         double        y,
                         double       *val_out,
                         double       *gx_out,
                         double       *gy_out)
{
    int ix = (int) floor(x);
    int iy = (int) floor(y);
    if (ix < 1)
    {
        ix = 1;
    }
    else if (ix > nx - 3)
    {
        ix = nx - 3;
    }
    if (iy < 1)
    {
        iy = 1;
    }
    else if (iy > ny - 3)
    {
        iy = ny - 3;
    }
    double fx = x - (double) ix;
    double fy = y - (double) iy;
    if (fx < 0.0)
    {
        fx = 0.0;
    }
    else if (fx > 1.0)
    {
        fx = 1.0;
    }
    if (fy < 0.0)
    {
        fy = 0.0;
    }
    else if (fy > 1.0)
    {
        fy = 1.0;
    }

    double fx2   = fx * fx;
    double fx3   = fx2 * fx;
    double wx[4] = {
        -0.5 * fx + fx2 - 0.5 * fx3,
        1.0 - 2.5 * fx2 + 1.5 * fx3,
        0.5 * fx + 2.0 * fx2 - 1.5 * fx3,
        -0.5 * fx2 + 0.5 * fx3
    };
    double dwx[4] = {
        -0.5 + 2.0 * fx - 1.5 * fx2,
        -5.0 * fx + 4.5 * fx2,
        0.5 + 4.0 * fx - 4.5 * fx2,
        -1.0 * fx + 1.5 * fx2
    };

    double fy2   = fy * fy;
    double fy3   = fy2 * fy;
    double wy[4] = {
        -0.5 * fy + fy2 - 0.5 * fy3,
        1.0 - 2.5 * fy2 + 1.5 * fy3,
        0.5 * fy + 2.0 * fy2 - 1.5 * fy3,
        -0.5 * fy2 + 0.5 * fy3
    };
    double dwy[4] = {
        -0.5 + 2.0 * fy - 1.5 * fy2,
        -5.0 * fy + 4.5 * fy2,
        0.5 + 4.0 * fy - 4.5 * fy2,
        -1.0 * fy + 1.5 * fy2
    };

    double val = 0.0;
    double gx  = 0.0;
    double gy  = 0.0;
    for (int j = 0; j < 4; j++)
    {
        const double *row = tab + (size_t) (iy + j - 1) * (size_t) nx;
        double        rv  = wx[0] * row[ix - 1] + wx[1] * row[ix] + wx[2] * row[ix + 1] +
                            wx[3] * row[ix + 2];
        double        rgx = dwx[0] * row[ix - 1] + dwx[1] * row[ix] + dwx[2] * row[ix + 1] +
                            dwx[3] * row[ix + 2];
        val += wy[j] * rv;
        gx += wy[j] * rgx;
        gy += dwy[j] * rv;
    }
    *val_out = val;
    *gx_out  = gx;
    *gy_out  = gy;
}

void pyrwfs_p_to_delta(const double p[6], double dx[4], double dy[4])
{
    double ax = p[0], ay = p[1], bx = p[2], by = p[3], cx = p[4], cy = p[5];
    dx[0] = -ax - bx + cx;
    dy[0] = -ay - by + cy;
    dx[1] = -ax + bx - cx;
    dy[1] = -ay + by - cy;
    dx[2] = +ax - bx - cx;
    dy[2] = +ay - by - cy;
    dx[3] = +ax + bx + cx;
    dy[3] = +ay + by + cy;
}
