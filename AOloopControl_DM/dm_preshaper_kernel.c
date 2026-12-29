// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    dm_preshaper_kernel.c
 * @brief   MEF pre-shaper kernel loader and continuous-time rate resampler
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "COREMOD_iofits/COREMOD_iofits.h"

#include "dm_preshaper_internal.h"

void dmps_kernel_free(DMPS_KERNEL *k)
{
    free(k->c_kern);
    free(k->p_fwd);
    free(k->p_pinv);
    free(k->s_stat);
    free(k->a_fwd);
    free(k->afwd_inv_diag);
    free(k->afwd_active);
    memset(k, 0, sizeof(*k));
}

int dmps_load_kernel(const char *raw_path, DMPS_KERNEL *out)
{
    memset(out, 0, sizeof(*out));
    if (raw_path == NULL || raw_path[0] == '\0')
    {
        return -1;
    }
    const char *path = (raw_path[0] == '!') ? (raw_path + 1) : raw_path;

#ifdef USE_CFITSIO
    fitsfile *fptr   = NULL;
    int       status = 0;
    if (fits_open_file(&fptr, path, READONLY, &status) != 0)
    {
        fprintf(stderr, "dmpreshaper: cannot open kernel '%s' (status=%d)\n", path, status);
        return -1;
    }

    long   lval = 0;
    double dval = 0.0;
    int    kst  = 0;

    if (fits_read_key(fptr, TLONG, "KMODE", &lval, NULL, &kst) == 0)
    {
        out->kmode = (uint32_t) lval;
    }
    kst = 0;
    if (fits_read_key(fptr, TDOUBLE, "DT_SEC", &dval, NULL, &kst) == 0 && dval > 0.0)
    {
        out->dt_kern_s = dval;
    }
    else
    {
        out->dt_kern_s = 2.5e-4;
    }
    kst = 0;
    if (fits_read_key(fptr, TLONG, "DMX", &lval, NULL, &kst) == 0)
    {
        out->dmx = (uint32_t) lval;
    }
    kst = 0;
    if (fits_read_key(fptr, TLONG, "DMY", &lval, NULL, &kst) == 0)
    {
        out->dmy = (uint32_t) lval;
    }

    int  naxis    = 0;
    long naxes[3] = { 1, 1, 1 };
    fits_get_img_dim(fptr, &naxis, &status);
    fits_get_img_size(fptr, (naxis <= 3) ? naxis : 3, naxes, &status);
    if (status != 0 || naxis < 1 || naxis > 3)
    {
        fits_close_file(fptr, &status);
        return -1;
    }

    if (out->kmode > 4u)
    {
        fprintf(stderr, "dmpreshaper: unsupported KMODE=%u in '%s'\n", out->kmode, path);
        fits_close_file(fptr, &status);
        return -1;
    }

    if (out->kmode == 2u)
    {
        out->n_in  = 1u;
        out->m_buf = (naxis == 3) ? (uint32_t) naxes[2] : (uint32_t) naxes[0];
    }
    else if (out->kmode == 3u)
    {
        if (naxis != 3)
        {
            fprintf(stderr, "dmpreshaper: expected 3D [dmx, dmy, M_buf] kernel for KMODE=3\n");
            fits_close_file(fptr, &status);
            return -1;
        }
        out->dmx   = (uint32_t) naxes[0];
        out->dmy   = (uint32_t) naxes[1];
        out->n_in  = 1u;
        out->m_buf = (uint32_t) naxes[2];
    }
    else if (out->kmode == 4u)
    {
        if (naxis != 3)
        {
            fprintf(stderr, "dmpreshaper: expected 3D [N_nb, N_dm, M_buf] kernel for KMODE=4\n");
            fits_close_file(fptr, &status);
            return -1;
        }
        kst = 0;
        if (fits_read_key(fptr, TLONG, "STNCLRAD", &lval, NULL, &kst) != 0 || lval < 1 || lval > 5)
        {
            fprintf(stderr, "dmpreshaper: missing/invalid STNCLRAD header for KMODE=4\n");
            fits_close_file(fptr, &status);
            return -1;
        }
        out->stencil_rad = (uint32_t) lval;
        uint32_t s_side  = 2u * out->stencil_rad + 1u;
        out->stencil_nb  = s_side * s_side;
        if ((uint32_t) naxes[0] != out->stencil_nb ||
            (uint64_t) naxes[1] != (uint64_t) out->dmx * out->dmy)
        {
            fprintf(stderr,
                    "dmpreshaper: KMODE=4 shape mismatch [%ld,%ld,%ld] vs nb=%u dmx=%u dmy=%u\n",
                    naxes[0], naxes[1], naxes[2], out->stencil_nb, out->dmx, out->dmy);
            fits_close_file(fptr, &status);
            return -1;
        }
        out->n_in  = 1u;
        out->m_buf = (uint32_t) naxes[2];
    }
    else
    {
        if (naxis != 3 || naxes[0] != naxes[1])
        {
            fprintf(stderr, "dmpreshaper: expected square 3D kernel for KMODE=%u\n", out->kmode);
            fits_close_file(fptr, &status);
            return -1;
        }
        out->n_in  = (uint32_t) naxes[0];
        out->m_buf = (uint32_t) naxes[2];
    }

    LONGLONG n_c = (LONGLONG) naxes[0] * naxes[1] * ((naxis == 3) ? naxes[2] : 1);
    out->c_kern  = (float *) malloc(sizeof(float) * (size_t) n_c);
    if (out->c_kern == NULL)
    {
        fits_close_file(fptr, &status);
        return -1;
    }
    int anynul = 0;
    fits_read_img(fptr, TFLOAT, 1, n_c, NULL, out->c_kern, &anynul, &status);
    if (status != 0)
    {
        fits_close_file(fptr, &status);
        dmps_kernel_free(out);
        return -1;
    }

    if (out->kmode <= 1u)
    {
        int  hdutype = 0;
        long pax[3]  = { 1, 1, 1 };
        int  pnax    = 0;

        /* Extension P_FWD */
        if (fits_movnam_hdu(fptr, IMAGE_HDU, (char *) "P_FWD", 0, &status) != 0)
        {
            fprintf(stderr, "dmpreshaper: missing P_FWD extension in '%s'\n", path);
            fits_close_file(fptr, &status);
            dmps_kernel_free(out);
            return -1;
        }
        fits_get_img_dim(fptr, &pnax, &status);
        fits_get_img_size(fptr, 3, pax, &status);
        out->dmx     = (uint32_t) pax[0];
        out->dmy     = (uint32_t) pax[1];
        LONGLONG n_p = (LONGLONG) pax[0] * pax[1] * ((pnax >= 3) ? pax[2] : 1);
        out->p_fwd   = (float *) malloc(sizeof(float) * (size_t) n_p);
        if (out->p_fwd == NULL)
        {
            fits_close_file(fptr, &status);
            dmps_kernel_free(out);
            return -1;
        }
        fits_read_img(fptr, TFLOAT, 1, n_p, NULL, out->p_fwd, &anynul, &status);

        /* Extension P_PINV */
        if (fits_movnam_hdu(fptr, IMAGE_HDU, (char *) "P_PINV", 0, &status) != 0)
        {
            fprintf(stderr, "dmpreshaper: missing P_PINV extension in '%s'\n", path);
            fits_close_file(fptr, &status);
            dmps_kernel_free(out);
            return -1;
        }
        (void) hdutype;
        out->p_pinv = (float *) malloc(sizeof(float) * (size_t) n_p);
        if (out->p_pinv == NULL)
        {
            fits_close_file(fptr, &status);
            dmps_kernel_free(out);
            return -1;
        }
        fits_read_img(fptr, TFLOAT, 1, n_p, NULL, out->p_pinv, &anynul, &status);
        if (status != 0)
        {
            fits_close_file(fptr, &status);
            dmps_kernel_free(out);
            return -1;
        }
    }

    /* Optional static OPD->force zonal stencil extension S_STAT [sstat_nb, n_dm] */
    {
        int sst_st = 0;
        if (fits_movnam_hdu(fptr, IMAGE_HDU, (char *) "S_STAT", 0, &sst_st) == 0)
        {
            int  snax   = 0;
            long sax[3] = { 1, 1, 1 };
            long srad_l = 2;
            fits_get_img_dim(fptr, &snax, &sst_st);
            fits_get_img_size(fptr, (snax <= 3) ? snax : 3, sax, &sst_st);
            int k2 = 0;
            (void) fits_read_key(fptr, TLONG, "SSTATRAD", &srad_l, NULL, &k2);
            const uint32_t srad = (srad_l >= 1 && srad_l <= 5) ? (uint32_t) srad_l : 2u;
            const uint32_t snb  = (2u * srad + 1u) * (2u * srad + 1u);
            const uint64_t ndm  = (uint64_t) out->dmx * out->dmy;
            if (sst_st == 0 && snax == 2 && (uint32_t) sax[0] == snb && (uint64_t) sax[1] == ndm)
            {
                const size_t n_el = (size_t) snb * (size_t) ndm;
                out->s_stat       = (float *) malloc(sizeof(float) * n_el);
                if (out->s_stat != NULL)
                {
                    int any2 = 0;
                    fits_read_img(fptr, TFLOAT, 1, (LONGLONG) n_el, NULL, out->s_stat, &any2,
                                  &sst_st);
                    if (sst_st == 0)
                    {
                        out->has_s_stat = 1;
                        out->sstat_rad  = srad;
                        out->sstat_nb   = snb;
                    }
                    else
                    {
                        free(out->s_stat);
                        out->s_stat = NULL;
                    }
                }
            }
        }
    }

    /* Optional exact SPD static forward operator A_FWD [afwd_nb, n_dm] for dm01actual */
    {
        int af_st = 0;
        if (fits_movnam_hdu(fptr, IMAGE_HDU, (char *) "A_FWD", 0, &af_st) == 0)
        {
            int  fnax   = 0;
            long fax[3] = { 1, 1, 1 };
            long frad_l = 2;
            fits_get_img_dim(fptr, &fnax, &af_st);
            fits_get_img_size(fptr, (fnax <= 3) ? fnax : 3, fax, &af_st);
            int k2 = 0;
            (void) fits_read_key(fptr, TLONG, "AFWDRAD", &frad_l, NULL, &k2);
            const uint32_t frad = (frad_l >= 1 && frad_l <= 5) ? (uint32_t) frad_l : 2u;
            const uint32_t fnb  = (2u * frad + 1u) * (2u * frad + 1u);
            const uint64_t ndm  = (uint64_t) out->dmx * out->dmy;
            if (af_st == 0 && fnax == 2 && (uint32_t) fax[0] == fnb && (uint64_t) fax[1] == ndm)
            {
                const size_t n_el = (size_t) fnb * (size_t) ndm;
                out->a_fwd        = (float *) malloc(sizeof(float) * n_el);
                if (out->a_fwd != NULL)
                {
                    int any2 = 0;
                    fits_read_img(fptr, TFLOAT, 1, (LONGLONG) n_el, NULL, out->a_fwd, &any2,
                                  &af_st);
                    if (af_st == 0)
                    {
                        out->has_a_fwd = 1;
                        out->afwd_rad  = frad;
                        out->afwd_nb   = fnb;
                    }
                    else
                    {
                        free(out->a_fwd);
                        out->a_fwd = NULL;
                    }
                }
            }
        }
    }

    /* Precompute Jacobi preconditioner and check whether S_STAT differs from A_FWD */
    if (out->has_s_stat || out->has_a_fwd)
    {
        const float   *af    = out->has_a_fwd ? out->a_fwd : out->s_stat;
        const uint32_t frad  = out->has_a_fwd ? out->afwd_rad : out->sstat_rad;
        const uint32_t fnb   = out->has_a_fwd ? out->afwd_nb : out->sstat_nb;
        const uint32_t fside = 2u * frad + 1u;
        const size_t   ctr_p = (size_t) (frad * fside + frad);
        const size_t   n_dm  = (size_t) out->dmx * out->dmy;
        out->afwd_inv_diag   = (float *) calloc(n_dm, sizeof(float));
        out->afwd_active     = (uint8_t *) calloc(n_dm, sizeof(uint8_t));
        if (out->afwd_inv_diag != NULL && out->afwd_active != NULL)
        {
            for (size_t i = 0; i < n_dm; i++)
            {
                float d = af[i * fnb + ctr_p];
                if (d > 1.0e-6f)
                {
                    out->afwd_inv_diag[i] = 1.0f / d;
                    out->afwd_active[i]   = 1u;
                }
            }
        }
        out->sstat_differs = 0;
        if (out->has_s_stat && out->has_a_fwd)
        {
            if (out->sstat_rad != out->afwd_rad)
            {
                out->sstat_differs = 1;
            }
            else
            {
                const size_t n_el = n_dm * fnb;
                for (size_t i = 0; i < n_el; i++)
                {
                    if (fabsf(out->s_stat[i] - out->a_fwd[i]) > 1.0e-5f)
                    {
                        out->sstat_differs = 1;
                        break;
                    }
                }
            }
        }
    }

    fits_close_file(fptr, &status);
    return 0;
#else
    (void) path;
    fprintf(stderr, "dmpreshaper: built without CFITSIO support\n");
    return -1;
#endif
}

/**
 * Resample look-ahead kernel C(t) from dt_kern_s onto target hardware period dt_hw_s.
 * C(t) = 0 for t >= m_buf * dt_kern_s so unity DC gain is strictly preserved at any rate.
 */
int dmps_resample_kernel(const DMPS_KERNEL *k,
                         double             dt_hw_s,
                         float            **c_hw_out,
                         uint32_t          *m_hw_out)
{
    size_t block_sz = 1u;
    if (k->kmode <= 1u)
    {
        block_sz = (size_t) k->n_in * k->n_in;
    }
    else if (k->kmode == 3u)
    {
        block_sz = (size_t) k->dmx * k->dmy;
    }
    else if (k->kmode == 4u)
    {
        block_sz = (size_t) k->dmx * k->dmy * k->stencil_nb;
    }
    const double rel_diff = fabs(dt_hw_s - k->dt_kern_s) / k->dt_kern_s;

    if (rel_diff < 1.0e-4)
    {
        float *copy = (float *) malloc(sizeof(float) * k->m_buf * block_sz);
        if (copy == NULL)
        {
            return -1;
        }
        memcpy(copy, k->c_kern, sizeof(float) * k->m_buf * block_sz);
        *c_hw_out = copy;
        *m_hw_out = k->m_buf;
        return 0;
    }

    const double dur_s = (double) k->m_buf * k->dt_kern_s;
    uint32_t     m_hw  = (uint32_t) ceil(dur_s / dt_hw_s);
    if (m_hw < 1u)
    {
        m_hw = 1u;
    }

    float *dst = (float *) calloc((size_t) m_hw * block_sz, sizeof(float));
    if (dst == NULL)
    {
        return -1;
    }

    for (uint32_t j = 0; j < m_hw; j++)
    {
        double u   = ((double) j * dt_hw_s) / k->dt_kern_s;
        size_t i0  = (size_t) floor(u);
        double f   = u - (double) i0;
        float *row = &dst[(size_t) j * block_sz];

        if (i0 >= k->m_buf)
        {
            continue; /* 0 */
        }
        const float *s0 = &k->c_kern[i0 * block_sz];
        const float *s1 = (i0 + 1 < k->m_buf) ? &k->c_kern[(i0 + 1) * block_sz] : NULL;
        const float  w0 = (float) (1.0 - f);
        const float  w1 = (float) f;
        for (size_t q = 0; q < block_sz; q++)
        {
            row[q] = w0 * s0[q] + ((s1 != NULL) ? (w1 * s1[q]) : 0.0f);
        }
    }

    *c_hw_out = dst;
    *m_hw_out = m_hw;
    return 0;
}
