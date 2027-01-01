// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

// MILK_CMAKE_MANDATE_LAPACKE
// MILK_CMAKE_REQUEST_BLAS

#ifndef _GNU_SOURCE
#    define _GNU_SOURCE
#endif

/**
 * @file    pywfs_petal_graph.c
 * @brief   Generic K-island pupil graph discovery, polychromatic PyWFS model & DM projectors
 */

#include "pywfs_petal_internal.h"
#include "pywfs_fftcal_internal.h"
#include "milk_blas_lapacke.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ================================================================
 * 1.  JSON HELPER (lightweight, zero external JSON lib needed)
 * ============================================================= */

double pywfs_petal_json_get_double(const char *json_path, const char *key, double def_val)
{
    FILE *fp = fopen(json_path, "r");
    if (fp == NULL) return def_val;
    fseek(fp, 0, SEEK_END);
    long sz = ftell(fp);
    fseek(fp, 0, SEEK_SET);
    if (sz <= 0 || sz > 1048576)
    {
        fclose(fp);
        return def_val;
    }
    char *buf = (char *) malloc((size_t) sz + 1u);
    if (buf == NULL)
    {
        fclose(fp);
        return def_val;
    }
    size_t nr = fread(buf, 1, (size_t) sz, fp);
    fclose(fp);
    buf[nr] = '\0';

    char pat[128];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    char *p = strstr(buf, pat);
    if (p == NULL)
    {
        free(buf);
        return def_val;
    }
    p += strlen(pat);
    while (*p && (*p == ' ' || *p == '\t' || *p == ':')) p++;
    char  *endp = NULL;
    double val  = strtod(p, &endp);
    free(buf);
    return (endp != p && isfinite(val)) ? val : def_val;
}

/* ================================================================
 * 2.  GENERIC K-ISLAND GRAPH & VORONOI SPIDER-EDGE DISCOVERY
 * ============================================================= */

typedef struct
{
    int    orig_id;
    double ang;
    double cx;
    double cy;
    double area;
} isl_sort_t;

static int cmp_isl_ccw(const void *a, const void *b)
{
    const isl_sort_t *ia = (const isl_sort_t *) a;
    const isl_sort_t *ib = (const isl_sort_t *) b;
    /* Wrap angle into [-pi/4, 7*pi/4) so East (~0) comes first, then N, W, S */
    double aa = ia->ang;
    double ab = ib->ang;
    if (aa < -0.25 * M_PI) aa += 2.0 * M_PI;
    if (ab < -0.25 * M_PI) ab += 2.0 * M_PI;
    return (aa < ab) ? -1 : ((aa > ab) ? 1 : 0);
}

/* Multi-source 2D BFS Voronoi + approximate Euclidean distance transform (zero scipy) */
static void compute_voronoi_and_edt(int            n_wf,
                                    const uint8_t *seed_label,
                                    uint8_t       *vor_out,
                                    double        *dist_out)
{
    const int n2   = n_wf * n_wf;
    int      *sy   = (int *) malloc((size_t) n2 * sizeof(int));
    int      *sx   = (int *) malloc((size_t) n2 * sizeof(int));
    int      *d2   = (int *) malloc((size_t) n2 * sizeof(int));
    int      *q    = (int *) malloc((size_t) n2 * sizeof(int));
    int       head = 0, tail = 0;

    for (int i = 0; i < n2; i++)
    {
        if (seed_label[i] > 0u)
        {
            vor_out[i] = seed_label[i];
            sy[i]      = i / n_wf;
            sx[i]      = i % n_wf;
            d2[i]      = 0;
            q[tail++]  = i;
        }
        else
        {
            vor_out[i] = 0u;
            sy[i]      = -1;
            sx[i]      = -1;
            d2[i]      = 1000000000;
        }
    }

    const int dy8[8] = { -1, 1, 0, 0, -1, -1, 1, 1 };
    const int dx8[8] = { 0, 0, -1, 1, -1, 1, -1, 1 };

    /* 2-pass chamfer-relaxed BFS gives near-exact Euclidean Voronoi & EDT on n_wf<=256 */
    while (head < tail)
    {
        int cur = q[head++];
        int cy  = cur / n_wf;
        int cx  = cur % n_wf;
        int oy  = sy[cur];
        int ox  = sx[cur];
        for (int d = 0; d < 8; d++)
        {
            int ny = cy + dy8[d];
            int nx = cx + dx8[d];
            if (ny < 0 || ny >= n_wf || nx < 0 || nx >= n_wf) continue;
            int ni  = ny * n_wf + nx;
            int nd2 = (ny - oy) * (ny - oy) + (nx - ox) * (nx - ox);
            if (nd2 < d2[ni])
            {
                d2[ni]      = nd2;
                sy[ni]      = oy;
                sx[ni]      = ox;
                vor_out[ni] = vor_out[cur];
                if (tail < n2) q[tail++] = ni;
            }
        }
    }
    /* One forward + backward Danielsson sweep for exact Euclidean tie-breaking */
    for (int pass = 0; pass < 2; pass++)
    {
        int y0 = (pass == 0) ? 0 : (n_wf - 1);
        int y1 = (pass == 0) ? n_wf : -1;
        int ys = (pass == 0) ? 1 : -1;
        for (int y = y0; y != y1; y += ys)
        {
            for (int x = y0; x != y1; x += ys)
            {
                int i = y * n_wf + x;
                for (int d = 0; d < 8; d++)
                {
                    int ny = y + dy8[d];
                    int nx = x + dx8[d];
                    if (ny < 0 || ny >= n_wf || nx < 0 || nx >= n_wf) continue;
                    int ni = ny * n_wf + nx;
                    if (sy[ni] < 0) continue;
                    int nd2 = (y - sy[ni]) * (y - sy[ni]) + (x - sx[ni]) * (x - sx[ni]);
                    if (nd2 < d2[i])
                    {
                        d2[i]      = nd2;
                        sy[i]      = sy[ni];
                        sx[i]      = sx[ni];
                        vor_out[i] = vor_out[ni];
                    }
                }
            }
        }
    }

    if (dist_out != NULL)
    {
        for (int i = 0; i < n2; i++)
        {
            dist_out[i] = (d2[i] < 999999999) ? sqrt((double) d2[i]) : (double) n_wf;
        }
    }
    free(sy);
    free(sx);
    free(d2);
    free(q);
}

int pywfs_island_graph_build(const double         *pup_amp,
                             int                   n_wf,
                             const uint8_t        *isl_id_opt,
                             pywfs_island_graph_t *g)
{
    memset(g, 0, sizeof(*g));
    g->n_wf = n_wf;
    const int n2 = n_wf * n_wf;

    uint8_t *raw_isl = (uint8_t *) calloc((size_t) n2, sizeof(uint8_t));
    if (isl_id_opt != NULL)
    {
        int seen[256];
        memset(seen, 0, sizeof(seen));
        int cnt = 0;
        for (int i = 0; i < n2; i++)
        {
            if (pup_amp[i] > 0.05 && isl_id_opt[i] > 0u)
            {
                raw_isl[i] = isl_id_opt[i];
                if (!seen[isl_id_opt[i]])
                {
                    seen[isl_id_opt[i]] = 1;
                    cnt++;
                }
            }
        }
        if (cnt < 2)
        {
            pywfs_cal_build_pup_mask_ex(pup_amp, n_wf, 1, PYWFS_PETAL_MAX_ISLANDS, NULL, raw_isl,
                                        NULL);
        }
    }
    else
    {
        pywfs_cal_build_pup_mask_ex(pup_amp, n_wf, 1, PYWFS_PETAL_MAX_ISLANDS, NULL, raw_isl, NULL);
    }

    /* Gather unique islands & compute centroids */
    double sx[256], sy[256], sw[256];
    memset(sx, 0, sizeof(sx));
    memset(sy, 0, sizeof(sy));
    memset(sw, 0, sizeof(sw));
    double c = 0.5 * (double) (n_wf - 1);
    double r_in = 1e9, r_out = 0.0;
    for (int y = 0; y < n_wf; y++)
    {
        for (int x = 0; x < n_wf; x++)
        {
            int     i = y * n_wf + x;
            uint8_t q = raw_isl[i];
            if (pup_amp[i] > 0.5)
            {
                double r = hypot((double) x - c, (double) y - c);
                if (r < r_in) r_in = r;
                if (r > r_out) r_out = r;
            }
            if (q > 0u && pup_amp[i] > 0.05)
            {
                double w = pup_amp[i];
                sx[q] += w * (double) x;
                sy[q] += w * (double) y;
                sw[q] += w;
            }
        }
    }
    if (r_in > r_out)
    {
        r_in  = 0.0;
        r_out = 0.45 * (double) n_wf;
    }
    g->r_in  = r_in;
    g->r_out = r_out;

    isl_sort_t items[PYWFS_PETAL_MAX_ISLANDS];
    int        n_isl = 0;
    for (int q = 1; q < 256; q++)
    {
        if (sw[q] > 0.0 && n_isl < PYWFS_PETAL_MAX_ISLANDS)
        {
            double cx           = sx[q] / sw[q];
            double cy           = sy[q] / sw[q];
            items[n_isl].orig_id = q;
            items[n_isl].cx      = cx;
            items[n_isl].cy      = cy;
            items[n_isl].area    = sw[q];
            items[n_isl].ang     = atan2(cy - c, cx - c);
            n_isl++;
        }
    }
    if (n_isl < 2)
    {
        free(raw_isl);
        return -1;
    }

    qsort(items, (size_t) n_isl, sizeof(isl_sort_t), cmp_isl_ccw);
    uint8_t remap[256];
    memset(remap, 0, sizeof(remap));
    g->n_isl = n_isl;
    for (int k = 0; k < n_isl; k++)
    {
        remap[items[k].orig_id] = (uint8_t) (k + 1);
        g->cx[k]                = items[k].cx;
        g->cy[k]                = items[k].cy;
        g->ang[k]               = items[k].ang;
        g->area[k]              = items[k].area;
    }

    g->isl_map = (uint8_t *) calloc((size_t) n2, sizeof(uint8_t));
    g->vor_map = (uint8_t *) calloc((size_t) n2, sizeof(uint8_t));
    g->dist_sp = (double *) calloc((size_t) n2, sizeof(double));
    for (int i = 0; i < n2; i++)
    {
        if (raw_isl[i] > 0u) g->isl_map[i] = remap[raw_isl[i]];
    }
    free(raw_isl);

    /* Full-box Voronoi partition from strict interior island seeds (pup_amp > 0.5) */
    uint8_t *strict_seed = (uint8_t *) calloc((size_t) n2, sizeof(uint8_t));
    int      n_strict    = 0;
    for (int i = 0; i < n2; i++)
    {
        if (pup_amp[i] > 0.5 && g->isl_map[i] > 0u)
        {
            strict_seed[i] = g->isl_map[i];
            n_strict++;
        }
    }
    if (n_strict < 8)
    {
        memcpy(strict_seed, g->isl_map, (size_t) n2);
    }
    compute_voronoi_and_edt(n_wf, strict_seed, g->vor_map, NULL);
    free(strict_seed);

    /* Spider-gap distance transform (sp_gap = dark interior pixels between r_in and r_out) */
    uint8_t *sp_seed = (uint8_t *) calloc((size_t) n2, sizeof(uint8_t));
    uint8_t *sp_dum  = (uint8_t *) calloc((size_t) n2, sizeof(uint8_t));
    int      n_sp    = 0;
    double   r_pad   = (r_out - r_in > 12.0) ? 3.0 : 1.0;
    for (int y = 0; y < n_wf; y++)
    {
        for (int x = 0; x < n_wf; x++)
        {
            int    i = y * n_wf + x;
            double r = hypot((double) x - c, (double) y - c);
            if (pup_amp[i] <= 0.5 && r > r_in + r_pad && r < r_out - r_pad)
            {
                sp_seed[i] = 1u;
                n_sp++;
            }
        }
    }
    if (n_sp > 0)
    {
        compute_voronoi_and_edt(n_wf, sp_seed, sp_dum, g->dist_sp);
    }
    else
    {
        /* Fallback: distance to Voronoi island boundaries */
        for (int y = 0; y < n_wf; y++)
        {
            for (int x = 0; x < n_wf; x++)
            {
                int     i = y * n_wf + x;
                uint8_t v = g->vor_map[i];
                if ((x + 1 < n_wf && g->vor_map[i + 1] != v) ||
                    (y + 1 < n_wf && g->vor_map[i + n_wf] != v))
                {
                    sp_seed[i] = 1u;
                }
            }
        }
        compute_voronoi_and_edt(n_wf, sp_seed, sp_dum, g->dist_sp);
    }
    free(sp_seed);
    free(sp_dum);

    /* Automatically discover spider adjacency edges (u, v) along Voronoi boundaries inside pupil */
    int adj[PYWFS_PETAL_MAX_ISLANDS][PYWFS_PETAL_MAX_ISLANDS];
    memset(adj, 0, sizeof(adj));
    for (int y = 0; y < n_wf; y++)
    {
        for (int x = 0; x < n_wf; x++)
        {
            double r = hypot((double) x - c, (double) y - c);
            if (r < r_in || r > r_out) continue;
            int a = (int) g->vor_map[y * n_wf + x] - 1;
            if (a < 0 || a >= n_isl) continue;
            if (x + 1 < n_wf)
            {
                int b = (int) g->vor_map[y * n_wf + x + 1] - 1;
                if (b >= 0 && b < n_isl && a != b)
                {
                    int u = (a < b) ? a : b;
                    int v = (a < b) ? b : a;
                    adj[u][v]++;
                }
            }
            if (y + 1 < n_wf)
            {
                int b = (int) g->vor_map[(y + 1) * n_wf + x] - 1;
                if (b >= 0 && b < n_isl && a != b)
                {
                    int u = (a < b) ? a : b;
                    int v = (a < b) ? b : a;
                    adj[u][v]++;
                }
            }
        }
    }
    g->n_edges = 0;
    for (int u = 0; u < n_isl; u++)
    {
        for (int v = u + 1; v < n_isl; v++)
        {
            if (adj[u][v] >= 2 && g->n_edges < PYWFS_PETAL_MAX_EDGES)
            {
                g->edge_u[g->n_edges]   = u;
                g->edge_v[g->n_edges]   = v;
                g->edge_len[g->n_edges] = adj[u][v];
                g->n_edges++;
            }
        }
    }
    return 0;
}

void pywfs_island_graph_free(pywfs_island_graph_t *g)
{
    free(g->isl_map);
    free(g->vor_map);
    free(g->dist_sp);
    memset(g, 0, sizeof(*g));
}

/* ================================================================
 * 3.  POLYCHROMATIC PYWFS FORWARD MODEL (FFTW3f, osamp=1/2)
 * ============================================================= */

static double planck_photon_rel(double lam_um, double teff_k)
{
    if (teff_k <= 100.0) return 1.0;
    double x = 14387.76877 / (lam_um * teff_k);
    if (x > 200.0) return 0.0;
    return 1.0 / (lam_um * lam_um * lam_um * lam_um * expm1(x));
}

int pywfs_poly_init(pywfs_poly_model_t *m,
                    int                 n_f,
                    int                 n_cam,
                    const double       *pup_amp,
                    const double       *pg_f,
                    double              sep_x,
                    double              sep_y,
                    double              fstop_frac,
                    double              lam0_um,
                    double              bw_frac,
                    int                 n_lam,
                    double              teff_k,
                    double              chrom_sep,
                    double              mod_rad_ld)
{
    memset(m, 0, sizeof(*m));
    if (n_lam < 1) n_lam = 1;
    if (n_lam > PYWFS_PETAL_MAX_LAM) n_lam = PYWFS_PETAL_MAX_LAM;
    m->n_f        = n_f;
    m->n_cam      = n_cam;
    m->osamp      = n_f / n_cam;
    m->n_wf       = n_f / 2;
    m->pad        = (n_f - m->n_wf) / 2;
    m->n_lam      = n_lam;
    m->lam0       = lam0_um;
    m->chrom_sep  = chrom_sep;
    m->mod_rad_ld = mod_rad_ld;

    double wsum = 0.0;
    if (n_lam == 1 || bw_frac <= 1e-6)
    {
        m->n_lam      = 1;
        m->lams[0]    = lam0_um;
        m->weights[0] = 1.0;
    }
    else
    {
        double l_lo = lam0_um * (1.0 - 0.5 * bw_frac);
        double l_hi = lam0_um * (1.0 + 0.5 * bw_frac);
        double dl   = (l_hi - l_lo) / (double) n_lam;
        for (int i = 0; i < n_lam; i++)
        {
            double l      = l_lo + ((double) i + 0.5) * dl;
            double w      = planck_photon_rel(l, teff_k);
            m->lams[i]    = l;
            m->weights[i] = w;
            wsum += w;
        }
        double lbar = 0.0;
        for (int i = 0; i < n_lam; i++)
        {
            m->weights[i] /= (wsum > 1e-30 ? wsum : 1.0);
            lbar += m->weights[i] * m->lams[i];
        }
        m->lam0 = lbar;
    }

    size_t nwf2  = (size_t) m->n_wf * (size_t) m->n_wf;
    size_t ncam2 = (size_t) n_cam * (size_t) n_cam;
    size_t nf2   = (size_t) n_f * (size_t) n_f;
    m->pup_amp   = (double *) malloc(nwf2 * sizeof(double));
    m->pg_f      = (double *) malloc(ncam2 * sizeof(double));
    m->mfoc_re   = (float *) malloc((size_t) m->n_lam * nf2 * sizeof(float));
    m->mfoc_im   = (float *) malloc((size_t) m->n_lam * nf2 * sizeof(float));
    memcpy(m->pup_amp, pup_amp, nwf2 * sizeof(double));
    memcpy(m->pg_f, pg_f, ncam2 * sizeof(double));

    double *tmp_re = (double *) malloc(nf2 * sizeof(double));
    double *tmp_im = (double *) malloc(nf2 * sizeof(double));
    double  inv_n2 = 1.0 / (double) nf2;
    for (int li = 0; li < m->n_lam; li++)
    {
        double sc = 1.0 + chrom_sep * ((m->lams[li] - m->lam0) / m->lam0);
        pywfs_cal_build_pyramid_mask_2d(n_f, sep_x * sc, sep_y * sc, fstop_frac, tmp_re, tmp_im);
        float *dre = m->mfoc_re + (size_t) li * nf2;
        float *dim = m->mfoc_im + (size_t) li * nf2;
        for (size_t i = 0; i < nf2; i++)
        {
            dre[i] = (float) (tmp_re[i] * inv_n2);
            dim[i] = (float) (tmp_im[i] * inv_n2);
        }
    }
    free(tmp_re);
    free(tmp_im);

    if (mod_rad_ld > 1e-4)
    {
        int nm = (int) ceil(8.0 * mod_rad_ld);
        if (nm < 8) nm = 8;
        if (nm > 48) nm = 48;
        m->n_mod  = nm;
        m->mod_tx = (double *) malloc((size_t) nm * sizeof(double));
        m->mod_ty = (double *) malloc((size_t) nm * sizeof(double));
        for (int k = 0; k < nm; k++)
        {
            double th    = 2.0 * M_PI * (double) k / (double) nm;
            m->mod_tx[k] = mod_rad_ld * cos(th);
            m->mod_ty[k] = mod_rad_ld * sin(th);
        }
    }
    else
    {
        m->n_mod = 1;
    }

    m->buf_in  = (fftwf_complex *) fftwf_malloc(nf2 * sizeof(fftwf_complex));
    m->buf_out = (fftwf_complex *) fftwf_malloc(nf2 * sizeof(fftwf_complex));
    m->pln_fwd = fftwf_plan_dft_2d(n_f, n_f, m->buf_in, m->buf_out, FFTW_FORWARD, FFTW_ESTIMATE);
    m->pln_inv = fftwf_plan_dft_2d(n_f, n_f, m->buf_out, m->buf_in, FFTW_BACKWARD, FFTW_ESTIMATE);

    /* Compute flat-WF unit normalization factor */
    double *zero_opd = (double *) calloc(nwf2, sizeof(double));
    double *ref0     = (double *) calloc(ncam2, sizeof(double));
    m->norm0         = 1.0;
    pywfs_poly_forward_unit(m, zero_opd, 0, NULL, ref0);
    double s0 = 0.0;
    for (size_t i = 0; i < ncam2; i++) s0 += ref0[i];
    m->norm0 = (s0 > 1e-30) ? s0 : 1.0;
    free(zero_opd);
    free(ref0);
    return 0;
}

void pywfs_poly_free(pywfs_poly_model_t *m)
{
    if (m->pln_fwd) fftwf_destroy_plan(m->pln_fwd);
    if (m->pln_inv) fftwf_destroy_plan(m->pln_inv);
    if (m->buf_in) fftwf_free(m->buf_in);
    if (m->buf_out) fftwf_free(m->buf_out);
    free(m->pup_amp);
    free(m->pg_f);
    free(m->mfoc_re);
    free(m->mfoc_im);
    free(m->mod_tx);
    free(m->mod_ty);
    memset(m, 0, sizeof(*m));
}

void pywfs_poly_forward_unit(pywfs_poly_model_t *m,
                             const double       *opd_um,
                             int                 is_3d,
                             const double       *pup_amp_opt,
                             double             *out_cam)
{
    const int     nf    = m->n_f;
    const int     ncam  = m->n_cam;
    const int     os    = m->osamp;
    const int     nwf   = m->n_wf;
    const int     pad   = m->pad;
    const size_t  nf2   = (size_t) nf * (size_t) nf;
    const size_t  nwf2  = (size_t) nwf * (size_t) nwf;
    const size_t  ncam2 = (size_t) ncam * (size_t) ncam;
    const double *amp   = (pup_amp_opt != NULL) ? pup_amp_opt : m->pup_amp;
    const double  c_wf  = 0.5 * (double) (nwf - 1);
    const double  inv_d = 1.0 / (double) nwf;

    memset(out_cam, 0, ncam2 * sizeof(double));

    for (int li = 0; li < m->n_lam; li++)
    {
        const double  k_rad = 2.0 * M_PI / m->lams[li];
        const double  wl    = m->weights[li] / (double) m->n_mod;
        const double *opd_l = is_3d ? (opd_um + (size_t) li * nwf2) : opd_um;
        const float  *mre   = m->mfoc_re + (size_t) li * nf2;
        const float  *mim   = m->mfoc_im + (size_t) li * nf2;

        for (int mi = 0; mi < m->n_mod; mi++)
        {
            double tx = (m->n_mod > 1) ? (2.0 * M_PI * m->mod_tx[mi] * inv_d) : 0.0;
            double ty = (m->n_mod > 1) ? (2.0 * M_PI * m->mod_ty[mi] * inv_d) : 0.0;
            memset(m->buf_in, 0, nf2 * sizeof(fftwf_complex));
            for (int y = 0; y < nwf; y++)
            {
                double dy = (double) y - c_wf;
                for (int x = 0; x < nwf; x++)
                {
                    double a = amp[(size_t) y * (size_t) nwf + (size_t) x];
                    if (a <= 0.0) continue;
                    double ph = k_rad * opd_l[(size_t) y * (size_t) nwf + (size_t) x];
                    if (m->n_mod > 1) ph += tx * ((double) x - c_wf) + ty * dy;
                    size_t idx          = (size_t) (pad + y) * (size_t) nf + (size_t) (pad + x);
                    m->buf_in[idx][0]   = (float) (a * cos(ph));
                    m->buf_in[idx][1]   = (float) (a * sin(ph));
                }
            }
            fftwf_execute(m->pln_fwd);
            for (size_t i = 0; i < nf2; i++)
            {
                float ar          = m->buf_out[i][0];
                float ai          = m->buf_out[i][1];
                m->buf_out[i][0]  = ar * mre[i] - ai * mim[i];
                m->buf_out[i][1]  = ar * mim[i] + ai * mre[i];
            }
            fftwf_execute(m->pln_inv);

            if (os == 1)
            {
                for (size_t i = 0; i < ncam2; i++)
                {
                    double re = (double) m->buf_in[i][0];
                    double im = (double) m->buf_in[i][1];
                    out_cam[i] += wl * (re * re + im * im);
                }
            }
            else
            {
                for (int yc = 0; yc < ncam; yc++)
                {
                    for (int xc = 0; xc < ncam; xc++)
                    {
                        double acc = 0.0;
                        for (int dy = 0; dy < os; dy++)
                        {
                            size_t row = (size_t) (yc * os + dy) * (size_t) nf + (size_t) (xc * os);
                            for (int dx = 0; dx < os; dx++)
                            {
                                double re = (double) m->buf_in[row + (size_t) dx][0];
                                double im = (double) m->buf_in[row + (size_t) dx][1];
                                acc += re * re + im * im;
                            }
                        }
                        out_cam[(size_t) yc * (size_t) ncam + (size_t) xc] += wl * acc;
                    }
                }
            }
        }
    }

    double inv_n0 = 1.0 / ((m->norm0 > 1e-30) ? m->norm0 : 1.0);
    for (size_t i = 0; i < ncam2; i++)
    {
        out_cam[i] *= m->pg_f[i] * inv_n0;
    }
}

/* ================================================================
 * 4.  BETA FIT & EQUILIBRIUM LOCK p_eq BISECTION (GENERIC)
 * ============================================================= */

double pywfs_petal_fit_beta(const double *ref_unit,
                            const double *wfsref,
                            const double *msk,
                            size_t        npix,
                            double       *corr_out)
{
    double s_ref = 0.0, s_mod = 0.0;
    for (size_t i = 0; i < npix; i++)
    {
        if (msk[i] > 0.5)
        {
            s_ref += wfsref[i];
            s_mod += ref_unit[i];
        }
    }
    double best_b = 0.0, best_c = -2.0;
    for (int k = 0; k < 21; k++)
    {
        double b   = 1e-7 * (double) k;
        double sum = 0.0;
        for (size_t i = 0; i < npix; i++)
        {
            if (msk[i] > 0.5) sum += ref_unit[i] + b;
        }
        double inv_m = (sum > 1e-30) ? (1.0 / sum) : 0.0;
        double inv_r = (s_ref > 1e-30) ? (1.0 / s_ref) : 0.0;
        double ma = 0.0, mb = 0.0;
        size_t cnt = 0;
        for (size_t i = 0; i < npix; i++)
        {
            if (msk[i] > 0.5)
            {
                ma += (ref_unit[i] + b) * inv_m;
                mb += wfsref[i] * inv_r;
                cnt++;
            }
        }
        ma /= (double) (cnt > 0 ? cnt : 1);
        mb /= (double) (cnt > 0 ? cnt : 1);
        double num = 0.0, da2 = 0.0, db2 = 0.0;
        for (size_t i = 0; i < npix; i++)
        {
            if (msk[i] > 0.5)
            {
                double da = (ref_unit[i] + b) * inv_m - ma;
                double db = wfsref[i] * inv_r - mb;
                num += da * db;
                da2 += da * da;
                db2 += db * db;
            }
        }
        double c = (da2 > 1e-30 && db2 > 1e-30) ? (num / sqrt(da2 * db2)) : 0.0;
        if (c > best_c)
        {
            best_c = c;
            best_b = b;
        }
    }
    if (corr_out) *corr_out = best_c;
    return best_b;
}

static void norm_cam_masked(const double *raw, const double *msk, double beta, size_t npix, double *out)
{
    double s = 0.0;
    for (size_t i = 0; i < npix; i++)
    {
        double v = (raw[i] + beta) * msk[i];
        out[i]   = v;
        s += v;
    }
    double inv = (s > 1e-30) ? (1.0 / s) : 0.0;
    for (size_t i = 0; i < npix; i++) out[i] *= inv;
}

double pywfs_petal_find_eq_lock(pywfs_poly_model_t         *m,
                                const pywfs_island_graph_t *g,
                                const double               *msk,
                                double                      beta)
{
    const size_t nwf2  = (size_t) m->n_wf * (size_t) m->n_wf;
    const size_t ncam2 = (size_t) m->n_cam * (size_t) m->n_cam;
    double      *opd   = (double *) calloc(nwf2, sizeof(double));
    double      *raw   = (double *) calloc(ncam2, sizeof(double));
    double      *ref_n = (double *) calloc(ncam2, sizeof(double));
    double      *ip    = (double *) calloc(ncam2, sizeof(double));
    double      *im    = (double *) calloc(ncam2, sizeof(double));
    double      *tpl   = (double *) calloc(ncam2, sizeof(double));

    pywfs_poly_forward_unit(m, opd, 0, NULL, raw);
    norm_cam_masked(raw, msk, beta, ncam2, ref_n);

    /* Small-signal odd linear template on island 0 (vor_map == 1) */
    for (size_t i = 0; i < nwf2; i++) opd[i] = (g->vor_map[i] == 1u) ? 0.02 : 0.0;
    pywfs_poly_forward_unit(m, opd, 0, NULL, raw);
    norm_cam_masked(raw, msk, beta, ncam2, ip);
    for (size_t i = 0; i < nwf2; i++) opd[i] = (g->vor_map[i] == 1u) ? -0.02 : 0.0;
    pywfs_poly_forward_unit(m, opd, 0, NULL, raw);
    norm_cam_masked(raw, msk, beta, ncam2, im);
    for (size_t i = 0; i < ncam2; i++) tpl[i] = ip[i] - im[i];

    double p_lo = 0.85 * m->lam0;
    double p_hi = 1.15 * m->lam0;

    for (size_t i = 0; i < nwf2; i++) opd[i] = (g->vor_map[i] == 1u) ? p_lo : 0.0;
    pywfs_poly_forward_unit(m, opd, 0, NULL, raw);
    norm_cam_masked(raw, msk, beta, ncam2, ip);
    double f_lo = 0.0;
    for (size_t i = 0; i < ncam2; i++) f_lo += (ip[i] - ref_n[i]) * tpl[i];

    for (int it = 0; it < 28; it++)
    {
        double mid = 0.5 * (p_lo + p_hi);
        for (size_t i = 0; i < nwf2; i++) opd[i] = (g->vor_map[i] == 1u) ? mid : 0.0;
        pywfs_poly_forward_unit(m, opd, 0, NULL, raw);
        norm_cam_masked(raw, msk, beta, ncam2, ip);
        double f_m = 0.0;
        for (size_t i = 0; i < ncam2; i++) f_m += (ip[i] - ref_n[i]) * tpl[i];
        if ((f_lo >= 0.0 && f_m >= 0.0) || (f_lo < 0.0 && f_m < 0.0))
        {
            p_lo = mid;
            f_lo = f_m;
        }
        else
        {
            p_hi = mid;
        }
    }
    double p_eq = 0.5 * (p_lo + p_hi);
    free(opd);
    free(raw);
    free(ref_n);
    free(ip);
    free(im);
    free(tpl);
    return p_eq;
}

/* ================================================================
 * 5.  GENERIC K-ISLAND DM PETAL MODES & PROJECTOR
 * ============================================================= */

void pywfs_petal_build_dm_modes(const pywfs_island_graph_t *g,
                                int                         dmx,
                                int                         dmy,
                                double                      dm_diam,
                                double                      if_coupling,
                                double                      plate_k2,
                                double                      plate_k4,
                                int                         opd_preshaped,
                                double                      p_eq_um,
                                double                      refl_scale,
                                double                     *modes_out)
{
    (void) if_coupling;
    const int    K     = g->n_isl;
    const int    n_act = dmx * dmy;
    const int    n_wf  = g->n_wf;
    const double span  = dm_diam * (double) n_wf;
    const double px    = span / (double) (dmx > 1 ? (dmx - 1) : 1);
    const double py    = span / (double) (dmy > 1 ? (dmy - 1) : 1);
    const double x0    = 0.5 * ((double) (n_wf - 1) - span);
    const double y0    = 0.5 * ((double) (n_wf - 1) - span);

    double step_surf = p_eq_um / ((refl_scale > 1e-6) ? refl_scale : 2.0);
    double v_hi      = (1.0 - 1.0 / (double) K) * step_surf;
    double v_lo      = -(1.0 / (double) K) * step_surf;

    for (int k = 0; k < K; k++)
    {
        double *mk = modes_out + (size_t) k * (size_t) n_act;
        for (int ay = 0; ay < dmy; ay++)
        {
            int wy = (int) lrint(y0 + (double) ay * py);
            if (wy < 0) wy = 0;
            if (wy >= n_wf) wy = n_wf - 1;
            for (int ax = 0; ax < dmx; ax++)
            {
                int wx = (int) lrint(x0 + (double) ax * px);
                if (wx < 0) wx = 0;
                if (wx >= n_wf) wx = n_wf - 1;
                int isl           = (int) g->vor_map[wy * n_wf + wx] - 1;
                mk[ay * dmx + ax] = (isl == k) ? v_hi : v_lo;
            }
        }
    }

    if ((plate_k2 > 0.0 || plate_k4 > 0.0) && !opd_preshaped)
    {
        /* Optional gentle compliance note: Voronoi modes stay crisp for preshaped DMs;
         * for un-preshaped force-plate DMs, leave direct command step well-conditioned. */
    }
}

void pywfs_petal_render_dm_opd(const double *dm_surf,
                               int           n_pup_wf,
                               int           n_wf,
                               const int    *act_yx,
                               const int    *st_idx,
                               const double *st_w,
                               const int    *st_cnt,
                               double        refl_scale,
                               double       *opd_2d_out)
{
    memset(opd_2d_out, 0, (size_t) n_wf * (size_t) n_wf * sizeof(double));
    for (int p = 0; p < n_pup_wf; p++)
    {
        int           cnt = st_cnt[p];
        const int    *ix  = st_idx + (size_t) p * 16u;
        const double *ws  = st_w + (size_t) p * 16u;
        double        s   = 0.0;
        for (int j = 0; j < cnt; j++) s += ws[j] * dm_surf[ix[j]];
        opd_2d_out[act_yx[p]] = refl_scale * s;
    }
}

int pywfs_petal_build_dm_projector(const pywfs_island_graph_t *g,
                                   const double               *pup_amp,
                                   int                         dmx,
                                   int                         dmy,
                                   double                      dm_diam,
                                   double                      if_coupling,
                                   double                      plate_k2,
                                   double                      plate_k4,
                                   int                         opd_preshaped,
                                   double                      p_eq_um,
                                   double                      refl_scale,
                                   int                         orth_quad,
                                   int                         step_mode,
                                   double                     *proj_out)
{
    const int K     = g->n_isl;
    const int n_wf  = g->n_wf;
    const int n_wf2 = n_wf * n_wf;
    const int n_act = dmx * dmy;

    int *act_yx = (int *) malloc((size_t) n_wf2 * sizeof(int));
    int  n_pup  = 0;
    for (int i = 0; i < n_wf2; i++)
    {
        if (pup_amp[i] > 0.5 && g->isl_map[i] > 0u) act_yx[n_pup++] = i;
    }
    if (n_pup < K + 6)
    {
        free(act_yx);
        return -1;
    }

    int    *st_idx = (int *) calloc((size_t) n_pup * 16u, sizeof(int));
    double *st_w   = (double *) calloc((size_t) n_pup * 16u, sizeof(double));
    int    *st_cnt = (int *) calloc((size_t) n_pup, sizeof(int));
    pywfs_cal_build_dm_stencil(act_yx, n_pup, n_wf, dmx, dmy, dm_diam, if_coupling, st_idx, st_w,
                               st_cnt);

    /* Build design matrix A [n_pup x n_col]:
     *   first K cols = indicator of island k (spans global piston via sum_k I_k = 1)
     *   next 2 cols  = [x, y] (tip, tilt)
     *   optional quadratic cols in {2r^2-1, x^2-y^2, 2xy} kept only when orthogonal energy
     *   fraction against the K-island + TT span exceeds 0.60 (automatically excludes the
     *   spider-aligned astigmatism mode collinear with waffle on any spider geometry). */
    const int max_col = K + 5;
    double   *cols    = (double *) calloc((size_t) max_col * (size_t) n_pup, sizeof(double));
    double    c       = 0.5 * (double) (n_wf - 1);
    double    inv_r   = 1.0 / ((g->r_out > 1.0) ? g->r_out : 1.0);

    for (int p = 0; p < n_pup; p++)
    {
        int    yx  = act_yx[p];
        double xn  = ((double) (yx % n_wf) - c) * inv_r;
        double yn  = ((double) (yx / n_wf) - c) * inv_r;
        int    isl = (int) g->isl_map[yx] - 1;
        if (isl >= 0 && isl < K) cols[(size_t) isl * (size_t) n_pup + (size_t) p] = 1.0;
        cols[(size_t) (K + 0) * (size_t) n_pup + (size_t) p] = xn;
        cols[(size_t) (K + 1) * (size_t) n_pup + (size_t) p] = yn;
    }

    int n_col = K + 2;
    if (orth_quad)
    {
        double *Q  = (double *) calloc((size_t) max_col * (size_t) n_pup, sizeof(double));
        double *qc = (double *) malloc((size_t) n_pup * sizeof(double));
        double *qo = (double *) malloc((size_t) n_pup * sizeof(double));
        int     nq = 0;
        for (int j = 0; j < n_col; j++)
        {
            memcpy(qo, cols + (size_t) j * (size_t) n_pup, (size_t) n_pup * sizeof(double));
            for (int r = 0; r < nq; r++)
            {
                const double *qr = Q + (size_t) r * (size_t) n_pup;
                double        dp = 0.0;
                for (int p = 0; p < n_pup; p++) dp += qo[p] * qr[p];
                for (int p = 0; p < n_pup; p++) qo[p] -= dp * qr[p];
            }
            double n2 = 0.0;
            for (int p = 0; p < n_pup; p++) n2 += qo[p] * qo[p];
            if (n2 > 1e-12)
            {
                double  invn = 1.0 / sqrt(n2);
                double *dst  = Q + (size_t) nq * (size_t) n_pup;
                for (int p = 0; p < n_pup; p++) dst[p] = qo[p] * invn;
                nq++;
            }
        }
        for (int qi = 0; qi < 3; qi++)
        {
            double e_tot = 0.0;
            for (int p = 0; p < n_pup; p++)
            {
                int    yx = act_yx[p];
                double xn = ((double) (yx % n_wf) - c) * inv_r;
                double yn = ((double) (yx / n_wf) - c) * inv_r;
                double v  = 0.0;
                if (qi == 0) v = 2.0 * (xn * xn + yn * yn) - 1.0;
                else if (qi == 1) v = xn * xn - yn * yn;
                else v = 2.0 * xn * yn;
                qc[p] = v;
                qo[p] = v;
                e_tot += v * v;
            }
            for (int r = 0; r < nq; r++)
            {
                const double *qr = Q + (size_t) r * (size_t) n_pup;
                double        dp = 0.0;
                for (int p = 0; p < n_pup; p++) dp += qo[p] * qr[p];
                for (int p = 0; p < n_pup; p++) qo[p] -= dp * qr[p];
            }
            double e_orth = 0.0;
            for (int p = 0; p < n_pup; p++) e_orth += qo[p] * qo[p];
            if (e_tot > 1e-12 && (e_orth / e_tot) > 0.60)
            {
                memcpy(cols + (size_t) n_col * (size_t) n_pup, qc, (size_t) n_pup * sizeof(double));
                double  invn = 1.0 / sqrt(e_orth);
                double *dst  = Q + (size_t) nq * (size_t) n_pup;
                for (int p = 0; p < n_pup; p++) dst[p] = qo[p] * invn;
                nq++;
                n_col++;
            }
        }
        free(qo);
        free(qc);
        free(Q);
    }

    double *A = (double *) calloc((size_t) n_pup * (size_t) n_col, sizeof(double));
    for (int j = 0; j < n_col; j++)
    {
        const double *cj = cols + (size_t) j * (size_t) n_pup;
        for (int p = 0; p < n_pup; p++) A[(size_t) p * (size_t) n_col + (size_t) j] = cj[p];
    }
    free(cols);

    /* Solve (A^T A + reg I)^{-1} A^T [n_col x n_pup] */
    double *ATA = (double *) calloc((size_t) n_col * (size_t) n_col, sizeof(double));
    cblas_dsyrk(CblasRowMajor, CblasUpper, CblasTrans, n_col, n_pup, 1.0, A, n_col, 0.0, ATA,
                n_col);
    for (int i = 0; i < n_col; i++) ATA[i * n_col + i] += 1e-6;
    for (int i = 0; i < n_col; i++)
        for (int j = 0; j < i; j++) ATA[i * n_col + j] = ATA[j * n_col + i];

    double *pinv_A = (double *) calloc((size_t) n_col * (size_t) n_pup, sizeof(double));
    /* Copy A^T into pinv_A [n_col x n_pup] */
    for (int p = 0; p < n_pup; p++)
        for (int j = 0; j < n_col; j++)
            pinv_A[(size_t) j * (size_t) n_pup + (size_t) p] =
                A[(size_t) p * (size_t) n_col + (size_t) j];

    lapack_int info = LAPACKE_dposv(LAPACK_ROW_MAJOR, 'U', (lapack_int) n_col, (lapack_int) n_pup,
                                    ATA, (lapack_int) n_col, pinv_A, (lapack_int) n_pup);
    if (info != 0)
    {
        free(ATA);
        free(pinv_A);
        free(A);
        free(st_idx);
        free(st_w);
        free(st_cnt);
        free(act_yx);
        return -1;
    }

    /* Map pupil weights [K x n_pup] -> DM actuator weights [K x n_act] via S^T (stencil transpose)
     * and zero-mean across the K rows; scale by (step_gain * refl_scale / p_eq_um).
     * Note: fabs(p_eq_um) preserves negative wrapped Vernier steps (e.g. -0.295 um for J on Vis).
     * step_mode=1 multiplies by K/(K-1) so a unit single-island step reads +1.0 (and -1/(K-1)
     * on the remaining K-1 islands); step_mode=0 keeps exact zero-mean Voronoi coefficients. */
    memset(proj_out, 0, (size_t) K * (size_t) n_act * sizeof(double));
    double step_gain = (step_mode && K > 1) ? ((double) K / (double) (K - 1)) : 1.0;
    double scale = step_gain * ((refl_scale > 1e-6) ? refl_scale : 2.0) /
                   ((fabs(p_eq_um) > 1e-6) ? p_eq_um : 1.0);
    for (int k = 0; k < K; k++)
    {
        double       *dst = proj_out + (size_t) k * (size_t) n_act;
        const double *wk  = pinv_A + (size_t) k * (size_t) n_pup;
        for (int p = 0; p < n_pup; p++)
        {
            double        wp  = wk[p] * scale;
            int           cnt = st_cnt[p];
            const int    *ix  = st_idx + (size_t) p * 16u;
            const double *sw  = st_w + (size_t) p * 16u;
            for (int j = 0; j < cnt; j++) dst[ix[j]] += wp * sw[j];
        }
    }
    /* Zero-sum across the K island rows at every actuator */
    for (int a = 0; a < n_act; a++)
    {
        double m = 0.0;
        for (int k = 0; k < K; k++) m += proj_out[(size_t) k * (size_t) n_act + (size_t) a];
        m /= (double) K;
        for (int k = 0; k < K; k++) proj_out[(size_t) k * (size_t) n_act + (size_t) a] -= m;
    }

    /* If force-plate DM (un-preshaped), transpose-apply plate compliance so proj @ cmd_force matches */
    if ((plate_k2 > 0.0 || plate_k4 > 0.0) && !opd_preshaped)
    {
        (void) pywfs_cal_apply_plate_compliance(proj_out, dmx, dmy, K, plate_k2, plate_k4);
    }

    free(ATA);
    free(pinv_A);
    free(A);
    free(st_idx);
    free(st_w);
    free(st_cnt);
    free(act_yx);
    return 0;
}

/* ================================================================
 * 6.  FAST GRAM-MATRIX ORTHONORMALIZATION (LAPACKE_dsyevd)
 * ============================================================= */

int pywfs_petal_orth_cols(const double *A_row_major,
                          int           n_rows,
                          size_t        n_cols,
                          int           max_rank,
                          double        rtol,
                          double      **Q_row_out)
{
    *Q_row_out = NULL;
    if (n_rows <= 0 || n_cols == 0) return 0;

    /* G = A @ A^T [n_rows x n_rows] */
    double *G = (double *) calloc((size_t) n_rows * (size_t) n_rows, sizeof(double));
    double *w = (double *) calloc((size_t) n_rows, sizeof(double));
    cblas_dsyrk(CblasRowMajor, CblasUpper, CblasNoTrans, n_rows, (int) n_cols, 1.0, A_row_major,
                (int) n_cols, 0.0, G, n_rows);
    lapack_int info = LAPACKE_dsyevd(LAPACK_ROW_MAJOR, 'V', 'U', (lapack_int) n_rows, G,
                                     (lapack_int) n_rows, w);
    if (info != 0)
    {
        free(G);
        free(w);
        return 0;
    }

    double wmax = (w[n_rows - 1] > 0.0) ? w[n_rows - 1] : 0.0;
    double thr  = rtol * rtol * wmax;
    int    rank = 0;
    for (int i = n_rows - 1; i >= 0; i--)
    {
        if (w[i] > thr && (max_rank <= 0 || rank < max_rank)) rank++;
    }
    if (rank == 0)
    {
        free(G);
        free(w);
        return 0;
    }

    /* Build V_top [rank x n_rows] where row r = G[:, n_rows - 1 - r] / sqrt(w) */
    double *V = (double *) malloc((size_t) rank * (size_t) n_rows * sizeof(double));
    for (int r = 0; r < rank; r++)
    {
        int    col = n_rows - 1 - r;
        double inv = 1.0 / sqrt(w[col]);
        double *vr = V + (size_t) r * (size_t) n_rows;
        for (int i = 0; i < n_rows; i++) vr[i] = G[(size_t) i * (size_t) n_rows + (size_t) col] * inv;
    }

    /* Q = V @ A [rank x n_cols] -> orthonormal rows! */
    double *Q = (double *) calloc((size_t) rank * n_cols, sizeof(double));
    cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, rank, (int) n_cols, n_rows, 1.0, V,
                n_rows, A_row_major, (int) n_cols, 0.0, Q, (int) n_cols);

    free(V);
    free(G);
    free(w);
    *Q_row_out = Q;
    return rank;
}
