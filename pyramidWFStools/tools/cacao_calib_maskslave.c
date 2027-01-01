// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    cacao_calib_maskslave.c
 * @brief   High-performance pure-C17 calibration utility replacing calib_masks_slave.py
 *          and inline Python FITS/mask/kernel helpers (zero Python/SciPy dependency).
 *
 * Subcommands:
 *   dilate-wfsmask     CO-cavity (default), inward, or full Euclidean disk dilation of
 *                      a 2D PyWFS pixel mask (optional --compare <prev.fits>).
 *   trim-spider-mask   Remove opaque or low-sensitivity spider-bridging actuators from
 *                      ctrl_mask using generic BFS multi-island segmentation (up to 64
 *                      islands) + radial 75th-percentile dmmap normalization.
 *   harmonic-slave-dm  Exact discrete harmonic slaving (5-point Laplacian = 0) across a
 *                      3D DM modal cube via banded SPD Cholesky (LAPACKE_dpbsv), with
 *                      optional TT-orthogonal island-piston nulling & spider trimming.
 *   scale-zpo-tt       Scale tip/tilt coupling in a 3D zonal response matrix zrespC for
 *                      Stage-2 ZPO MVM using BLAS dgemm.
 *   align-kernel       Fractional-lag shift of a 1D/2D/3D DM impulse-response kernel FITS
 *                      to match closed-loop testOL latency.
 *   fits-key           Read one or more FITS primary header keyword values (< 1 ms).
 */

#ifndef _GNU_SOURCE
#    define _GNU_SOURCE
#endif

#include <cblas.h>
#include <ctype.h>
#include <errno.h>
#include <fitsio.h>
#include <glob.h>
#include <lapacke.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

#ifndef M_PI
#    define M_PI 3.14159265358979323846
#endif

#define MAX_ISLANDS 64

/* ================================================================
 * 1.  FITS I/O HELPERS
 * ============================================================= */

static int load_fits_f64_maxz(const char *path,
                              double    **out_buf,
                              int        *naxis_out,
                              long        naxes_out[4],
                              long        max_z)
{
    fitsfile *fp     = NULL;
    int       status = 0;
    if (fits_open_file(&fp, path, READONLY, &status) != 0)
    {
        fprintf(stderr, "[cacao-calib-maskslave] ERROR: cannot open FITS '%s' (cfitsio=%d)\n",
                path, status);
        return -1;
    }
    int  naxis    = 0;
    long naxes[4] = { 1, 1, 1, 1 };
    fits_get_img_dim(fp, &naxis, &status);
    fits_get_img_size(fp, 4, naxes, &status);
    if (status != 0 || naxis < 1 || naxis > 3)
    {
        fprintf(stderr, "[cacao-calib-maskslave] ERROR: invalid FITS dims in '%s' (naxis=%d)\n",
                path, naxis);
        fits_close_file(fp, &status);
        return -1;
    }
    if (max_z > 0 && naxis == 3 && naxes[2] > max_z) naxes[2] = max_z;
    size_t ne = 1;
    for (int i = 0; i < naxis; i++) ne *= (size_t) naxes[i];
    double *buf = (double *) malloc(ne * sizeof(double));
    if (!buf)
    {
        fits_close_file(fp, &status);
        return -1;
    }
    long fpix[4] = { 1, 1, 1, 1 };
    int  anynul  = 0;
    fits_read_pix(fp, TDOUBLE, fpix, (LONGLONG) ne, NULL, buf, &anynul, &status);
    fits_close_file(fp, &status);
    if (status != 0)
    {
        free(buf);
        fprintf(stderr, "[cacao-calib-maskslave] ERROR: read error in '%s' (cfitsio=%d)\n",
                path, status);
        return -1;
    }
    *out_buf   = buf;
    *naxis_out = naxis;
    for (int i = 0; i < 4; i++) naxes_out[i] = naxes[i];
    return 0;
}

static int load_fits_f64(const char *path, double **out_buf, int *naxis_out, long naxes_out[4])
{
    return load_fits_f64_maxz(path, out_buf, naxis_out, naxes_out, 0);
}

static int save_fits_f32_with_hdr(const char *path,
                                  const float *data,
                                  int          naxis,
                                  const long   naxes[4],
                                  const char  *copy_hdr_from,
                                  int          set_null_pet)
{
    /* Ensure parent directory exists if path contains '/' */
    const char *slash = strrchr(path, '/');
    if (slash && slash != path)
    {
        char dir[1024];
        size_t len = (size_t) (slash - path);
        if (len < sizeof(dir))
        {
            memcpy(dir, path, len);
            dir[len] = '\0';
            for (char *p = dir + 1; *p; p++)
            {
                if (*p == '/')
                {
                    *p = '\0';
                    (void) mkdir(dir, 0775);
                    *p = '/';
                }
            }
            (void) mkdir(dir, 0775);
        }
    }

    char bang[2048];
    snprintf(bang, sizeof(bang), "!%s", path);
    fitsfile *fp     = NULL;
    int       status = 0;
    if (fits_create_file(&fp, bang, &status) != 0)
    {
        fprintf(stderr, "[cacao-calib-maskslave] ERROR: cannot create '%s' (cfitsio=%d)\n",
                path, status);
        return -1;
    }
    long na[4] = { naxes[0], naxes[1], naxes[2], naxes[3] };
    fits_create_img(fp, FLOAT_IMG, naxis, na, &status);

    /* Preserve selected metadata header cards from source FITS */
    if (copy_hdr_from != NULL && copy_hdr_from[0] != '\0')
    {
        static const char *const keep_keys[] = {
            "CMBASIS", "NACT_CTR", "L0_DIAM",  "PIN_TT",  "NULLPET", "PINPET",
            "NISLANDS", "NPETALS", "NPETPIN", "NPETNULL", "DM_ORTH", "DM_COND",
        };
        fitsfile *src    = NULL;
        int       sstat  = 0;
        if (fits_open_file(&src, copy_hdr_from, READONLY, &sstat) == 0)
        {
            for (size_t k = 0; k < sizeof(keep_keys) / sizeof(keep_keys[0]); k++)
            {
                char card[FLEN_CARD];
                sstat = 0;
                if (fits_read_card(src, keep_keys[k], card, &sstat) == 0)
                {
                    fits_write_record(fp, card, &status);
                }
            }
            sstat = 0;
            fits_close_file(src, &sstat);
        }
    }

    if (set_null_pet > 0)
    {
        int one = 1;
        fits_update_key(fp, TINT, "NULLPET", &one, "Pupil island-piston modes nulled", &status);
        fits_update_key(fp, TINT, "NPETNULL", &set_null_pet, "Nulled island-piston mode count",
                        &status);
    }

    size_t ne = 1;
    for (int i = 0; i < naxis; i++) ne *= (size_t) na[i];
    long fpix[4] = { 1, 1, 1, 1 };
    fits_write_pix(fp, TFLOAT, fpix, (LONGLONG) ne, (void *) data, &status);
    fits_close_file(fp, &status);
    if (status != 0)
    {
        fprintf(stderr, "[cacao-calib-maskslave] ERROR: write error in '%s' (cfitsio=%d)\n",
                path, status);
        return -1;
    }
    return 0;
}

/* ================================================================
 * 2.  LINEAR-TIME O(N) EUCLIDEAN DISTANCE TRANSFORM & VORONOI
 *     (Felzenszwalb & Huttenlocher 2012, exact squared Euclidean)
 * ============================================================= */

static void dt1d_parabola(const double *f,
                          int           n,
                          double       *d_out,
                          int          *src_out,
                          int          *v,
                          double       *z)
{
    int k = 0;
    v[0]  = 0;
    z[0]  = -1e30;
    z[1]  = +1e30;
    for (int q = 1; q < n; q++)
    {
        if (f[q] >= 1e20) continue;
        if (k == 0 && f[v[0]] >= 1e20)
        {
            v[0] = q;
            continue;
        }
        double s;
        while (1)
        {
            int p = v[k];
            s     = ((f[q] + (double) q * (double) q) - (f[p] + (double) p * (double) p)) /
                (2.0 * (double) (q - p));
            if (s <= z[k])
            {
                if (k == 0)
                {
                    v[0] = q;
                    break;
                }
                k--;
            }
            else
            {
                k++;
                v[k]     = q;
                z[k]     = s;
                z[k + 1] = +1e30;
                break;
            }
        }
    }
    k = 0;
    for (int q = 0; q < n; q++)
    {
        while (z[k + 1] < (double) q) k++;
        int    p   = v[k];
        double dq  = (double) (q - p);
        d_out[q]   = dq * dq + f[p];
        src_out[q] = p;
    }
}

/* Exact EDT: dist_out[i] = Euclidean distance from pixel i to nearest pixel with is_bg[j] != 0.
 * If vor_labels_in != NULL (non-zero on background/seed pixels), vor_out[i] receives the label
 * of the nearest seed pixel (exact match to scipy.ndimage.distance_transform_edt). */
static void compute_edt_2d(int            nx,
                           int            ny,
                           const uint8_t *is_bg,
                           const int     *vor_labels_in,
                           double        *dist_out,
                           int           *vor_out)
{
    const size_t npix = (size_t) nx * (size_t) ny;
    double      *g    = (double *) malloc(npix * sizeof(double));
    int         *sy   = (int *) malloc(npix * sizeof(int));
    int          mmax = (nx > ny) ? nx : ny;
    double      *f1   = (double *) malloc((size_t) mmax * sizeof(double));
    double      *d1   = (double *) malloc((size_t) mmax * sizeof(double));
    int         *s1   = (int *) malloc((size_t) mmax * sizeof(int));
    int         *v    = (int *) malloc((size_t) (mmax + 2) * sizeof(int));
    double      *z    = (double *) malloc((size_t) (mmax + 2) * sizeof(double));

    /* Pass 1: columns (along y) */
    for (int x = 0; x < nx; x++)
    {
        for (int y = 0; y < ny; y++)
            f1[y] = is_bg[(size_t) y * (size_t) nx + (size_t) x] ? 0.0 : 1e25;
        dt1d_parabola(f1, ny, d1, s1, v, z);
        for (int y = 0; y < ny; y++)
        {
            g[(size_t) y * (size_t) nx + (size_t) x]  = d1[y];
            sy[(size_t) y * (size_t) nx + (size_t) x] = s1[y];
        }
    }

    /* Pass 2: rows (along x) */
    for (int y = 0; y < ny; y++)
    {
        const double *grow  = g + (size_t) y * (size_t) nx;
        const int    *syrow = sy + (size_t) y * (size_t) nx;
        dt1d_parabola(grow, nx, d1, s1, v, z);
        for (int x = 0; x < nx; x++)
        {
            size_t idx = (size_t) y * (size_t) nx + (size_t) x;
            if (dist_out) dist_out[idx] = (d1[x] < 1e20) ? sqrt(d1[x]) : 0.0;
            if (vor_out && vor_labels_in)
            {
                int nx_src = s1[x];
                int ny_src = syrow[nx_src];
                vor_out[idx] = vor_labels_in[(size_t) ny_src * (size_t) nx + (size_t) nx_src];
            }
        }
    }

    free(z);
    free(v);
    free(s1);
    free(d1);
    free(f1);
    free(sy);
    free(g);
}

/* ================================================================
 * 3.  4-CONNECTED BFS LABELING & HOLE FILLING
 * ============================================================= */

static int label_4conn(int nx, int ny, const uint8_t *mask, int *lbl_out)
{
    const size_t npix = (size_t) nx * (size_t) ny;
    memset(lbl_out, 0, npix * sizeof(int));
    int *q    = (int *) malloc(npix * sizeof(int));
    int  nlab = 0;

    static const int dx[4] = { -1, 1, 0, 0 };
    static const int dy[4] = { 0, 0, -1, 1 };

    for (size_t i = 0; i < npix; i++)
    {
        if (!mask[i] || lbl_out[i] != 0) continue;
        nlab++;
        int head = 0, tail = 0;
        lbl_out[i] = nlab;
        q[tail++]  = (int) i;
        while (head < tail)
        {
            int cur = q[head++];
            int cy  = cur / nx;
            int cx  = cur % nx;
            for (int d = 0; d < 4; d++)
            {
                int nx2 = cx + dx[d];
                int ny2 = cy + dy[d];
                if (nx2 >= 0 && nx2 < nx && ny2 >= 0 && ny2 < ny)
                {
                    int nb = ny2 * nx + nx2;
                    if (mask[nb] && lbl_out[nb] == 0)
                    {
                        lbl_out[nb] = nlab;
                        q[tail++]   = nb;
                    }
                }
            }
        }
    }
    free(q);
    return nlab;
}

/* Exact binary_fill_holes(mask) & (~mask): 4-connected BFS from border on !mask. */
static void find_enclosed_holes(int nx, int ny, const uint8_t *mask, uint8_t *holes_out)
{
    const size_t npix = (size_t) nx * (size_t) ny;
    uint8_t     *ext  = (uint8_t *) calloc(npix, sizeof(uint8_t));
    int         *q    = (int *) malloc(npix * sizeof(int));
    int          head = 0, tail = 0;

    for (int x = 0; x < nx; x++)
    {
        int top = x;
        int bot = (ny - 1) * nx + x;
        if (!mask[top] && !ext[top]) { ext[top] = 1; q[tail++] = top; }
        if (!mask[bot] && !ext[bot]) { ext[bot] = 1; q[tail++] = bot; }
    }
    for (int y = 0; y < ny; y++)
    {
        int lft = y * nx;
        int rgt = y * nx + (nx - 1);
        if (!mask[lft] && !ext[lft]) { ext[lft] = 1; q[tail++] = lft; }
        if (!mask[rgt] && !ext[rgt]) { ext[rgt] = 1; q[tail++] = rgt; }
    }

    static const int dx[4] = { -1, 1, 0, 0 };
    static const int dy[4] = { 0, 0, -1, 1 };
    while (head < tail)
    {
        int cur = q[head++];
        int cy  = cur / nx;
        int cx  = cur % nx;
        for (int d = 0; d < 4; d++)
        {
            int nx2 = cx + dx[d];
            int ny2 = cy + dy[d];
            if (nx2 >= 0 && nx2 < nx && ny2 >= 0 && ny2 < ny)
            {
                int nb = ny2 * nx + nx2;
                if (!mask[nb] && !ext[nb])
                {
                    ext[nb]   = 1;
                    q[tail++] = nb;
                }
            }
        }
    }

    for (size_t i = 0; i < npix; i++) holes_out[i] = (!mask[i] && !ext[i]) ? 1u : 0u;
    free(q);
    free(ext);
}

/* ================================================================
 * 4.  SUBCOMMAND 1: dilate-wfsmask
 * ============================================================= */

static int cmd_dilate_wfsmask(int argc, char **argv)
{
    const char *in_path      = NULL;
    const char *out_path     = NULL;
    const char *compare_path = NULL;
    const char *mode         = "cobs";
    double      radius       = -1.0;
    double      cobs_scale   = 1.37;

    for (int i = 0; i < argc; i++)
    {
        if (strcmp(argv[i], "--in") == 0 && i + 1 < argc) in_path = argv[++i];
        else if (strcmp(argv[i], "--out") == 0 && i + 1 < argc) out_path = argv[++i];
        else if (strcmp(argv[i], "--radius") == 0 && i + 1 < argc) radius = atof(argv[++i]);
        else if (strcmp(argv[i], "--mode") == 0 && i + 1 < argc) mode = argv[++i];
        else if (strcmp(argv[i], "--cobs-scale") == 0 && i + 1 < argc) cobs_scale = atof(argv[++i]);
        else if (strcmp(argv[i], "--compare") == 0 && i + 1 < argc) compare_path = argv[++i];
        else
        {
            fprintf(stderr, "[cacao-calib-maskslave] Unknown dilate-wfsmask option: %s\n", argv[i]);
            return 2;
        }
    }
    if (!in_path || !out_path || radius < 0.0)
    {
        fprintf(stderr,
                "Usage: cacao-calib-maskslave dilate-wfsmask --in <fits> --out <fits> "
                "--radius <f> [--mode cobs|inward|full] [--cobs-scale 1.37] [--compare <prev.fits>]\n");
        return 2;
    }

    double *raw   = NULL;
    int     naxis = 0;
    long    na[4] = { 1, 1, 1, 1 };
    if (load_fits_f64(in_path, &raw, &naxis, na) != 0) return 1;
    if (naxis != 2)
    {
        fprintf(stderr, "[cacao-calib-maskslave] ERROR: expected 2D wfsmask, got naxis=%d\n", naxis);
        free(raw);
        return 1;
    }
    const int    nx   = (int) na[0];
    const int    ny   = (int) na[1];
    const size_t npix = (size_t) nx * (size_t) ny;

    uint8_t *mask = (uint8_t *) malloc(npix);
    uint8_t *dil  = (uint8_t *) malloc(npix);
    int      n0   = 0;
    for (size_t i = 0; i < npix; i++)
    {
        mask[i] = (raw[i] > 0.5) ? 1u : 0u;
        n0 += mask[i];
    }
    free(raw);

    const char *eff_mode = mode;
    if (radius > 0.0)
    {
        /* Exact Euclidean disk dilation */
        int    ir  = (int) ceil(radius);
        double r2  = radius * radius + 1e-9;
        int   *ox  = (int *) malloc((size_t) (2 * ir + 1) * (size_t) (2 * ir + 1) * sizeof(int));
        int   *oy  = (int *) malloc((size_t) (2 * ir + 1) * (size_t) (2 * ir + 1) * sizeof(int));
        int    nok = 0;
        for (int dy = -ir; dy <= ir; dy++)
        {
            for (int dx = -ir; dx <= ir; dx++)
            {
                if ((double) (dx * dx + dy * dy) <= r2)
                {
                    ox[nok] = dx;
                    oy[nok] = dy;
                    nok++;
                }
            }
        }
        memset(dil, 0, npix);
        for (int y = 0; y < ny; y++)
        {
            for (int x = 0; x < nx; x++)
            {
                if (!mask[(size_t) y * (size_t) nx + (size_t) x]) continue;
                for (int k = 0; k < nok; k++)
                {
                    int nx2 = x + ox[k];
                    int ny2 = y + oy[k];
                    if (nx2 >= 0 && nx2 < nx && ny2 >= 0 && ny2 < ny)
                        dil[(size_t) ny2 * (size_t) nx + (size_t) nx2] = 1u;
                }
            }
        }
        free(ox);
        free(oy);

        if (strcmp(mode, "inward") == 0)
        {
            uint8_t *holes = (uint8_t *) calloc(npix, 1);
            find_enclosed_holes(nx, ny, mask, holes);
            int any_h = 0;
            for (size_t i = 0; i < npix; i++) any_h |= holes[i];
            if (any_h)
            {
                for (size_t i = 0; i < npix; i++) dil[i] = (mask[i] || (dil[i] && holes[i])) ? 1u : 0u;
            }
            else
            {
                eff_mode = "full-fallback";
            }
            free(holes);
        }
        else if (strcmp(mode, "cobs") == 0)
        {
            uint8_t *holes  = (uint8_t *) calloc(npix, 1);
            uint8_t *region = (uint8_t *) calloc(npix, 1);
            find_enclosed_holes(nx, ny, mask, holes);
            int any_h = 0;
            for (size_t i = 0; i < npix; i++) any_h |= holes[i];

            if (any_h)
            {
                int hy       = ny / 2;
                int hx       = nx / 2;
                int qy0[4]   = { 0, 0, hy, hy };
                int qy1[4]   = { hy, hy, ny, ny };
                int qx0[4]   = { 0, hx, 0, hx };
                int qx1[4]   = { hx, nx, hx, nx };

                for (int q = 0; q < 4; q++)
                {
                    int qw = qx1[q] - qx0[q];
                    int qh = qy1[q] - qy0[q];
                    if (qw <= 0 || qh <= 0) continue;
                    size_t   qnpix = (size_t) qw * (size_t) qh;
                    uint8_t *qbg   = (uint8_t *) malloc(qnpix);
                    int      qany  = 0;
                    for (int y = 0; y < qh; y++)
                    {
                        for (int x = 0; x < qw; x++)
                        {
                            uint8_t h = holes[(size_t) (qy0[q] + y) * (size_t) nx + (size_t) (qx0[q] + x)];
                            qbg[(size_t) y * (size_t) qw + (size_t) x] = h ? 0u : 1u;
                            qany |= h;
                        }
                    }
                    if (!qany)
                    {
                        free(qbg);
                        continue;
                    }
                    double *edt = (double *) malloc(qnpix * sizeof(double));
                    compute_edt_2d(qw, qh, qbg, NULL, edt, NULL);
                    double r_co = 0.0;
                    int    best = 0;
                    for (size_t i = 0; i < qnpix; i++)
                    {
                        if (edt[i] > r_co)
                        {
                            r_co = edt[i];
                            best = (int) i;
                        }
                    }
                    if (r_co >= 1.5)
                    {
                        double cy = (double) (qy0[q] + best / qw);
                        double cx = (double) (qx0[q] + best % qw);
                        double rlim = r_co * cobs_scale;
                        double rlim2 = rlim * rlim;
                        for (int y = 0; y < ny; y++)
                        {
                            double dy = (double) y - cy;
                            for (int x = 0; x < nx; x++)
                            {
                                size_t idx = (size_t) y * (size_t) nx + (size_t) x;
                                if (!holes[idx]) continue;
                                double dx = (double) x - cx;
                                if (dx * dx + dy * dy <= rlim2) region[idx] = 1u;
                            }
                        }
                    }
                    free(edt);
                    free(qbg);
                }
            }

            int any_reg = 0;
            for (size_t i = 0; i < npix; i++) any_reg |= region[i];
            if (any_reg)
            {
                for (size_t i = 0; i < npix; i++)
                    dil[i] = (mask[i] || (dil[i] && region[i])) ? 1u : 0u;
            }
            else
            {
                eff_mode = "full-fallback";
            }
            free(region);
            free(holes);
        }
    }
    else
    {
        memcpy(dil, mask, npix);
    }

    int    n1   = 0;
    float *outf = (float *) malloc(npix * sizeof(float));
    for (size_t i = 0; i < npix; i++)
    {
        outf[i] = dil[i] ? 1.0f : 0.0f;
        n1 += dil[i];
    }

    int rc = save_fits_f32_with_hdr(out_path, outf, 2, na, NULL, 0);

    int changed = -1;
    if (rc == 0 && compare_path != NULL && compare_path[0] != '\0')
    {
        double *prev   = NULL;
        int     pnaxis = 0;
        long    pna[4] = { 1, 1, 1, 1 };
        if (load_fits_f64(compare_path, &prev, &pnaxis, pna) == 0 && pnaxis == 2 &&
            pna[0] == na[0] && pna[1] == na[1])
        {
            changed = 0;
            for (size_t i = 0; i < npix; i++)
            {
                uint8_t pm = (prev[i] > 0.5) ? 1u : 0u;
                if (pm != dil[i])
                {
                    changed = 1;
                    break;
                }
            }
        }
        else
        {
            changed = 1;
        }
        free(prev);
    }

    if (rc == 0)
    {
        if (changed >= 0)
        {
            printf("[cacao-calib-maskslave] dilate-wfsmask r=%g (%s) pix: %d -> %d active pixels "
                   "(+%d) changed=%d\n",
                   radius, eff_mode, n0, n1, n1 - n0, changed);
        }
        else
        {
            printf("[cacao-calib-maskslave] dilate-wfsmask r=%g (%s) pix: %d -> %d active pixels "
                   "(+%d)\n",
                   radius, eff_mode, n0, n1, n1 - n0);
        }
    }

    free(outf);
    free(dil);
    free(mask);
    return (rc == 0) ? 0 : 1;
}

/* ================================================================
 * 5.  GENERIC MULTI-ISLAND PUPIL MAPPING & SPIDER TRIMMING
 * ============================================================= */

typedef struct
{
    int area;
    int cid;
} comp_item_t;

static int cmp_comp_desc(const void *a, const void *b)
{
    int da = ((const comp_item_t *) a)->area;
    int db = ((const comp_item_t *) b)->area;
    return (db > da) - (db < da);
}

static int cmp_f64_asc(const void *a, const void *b)
{
    double da = *(const double *) a;
    double db = *(const double *) b;
    return (da > db) - (da < db);
}

static double percentile_linear(double *vals, int n, double q_pct)
{
    if (n <= 0) return 0.0;
    qsort(vals, (size_t) n, sizeof(double), cmp_f64_asc);
    double pos = (q_pct / 100.0) * (double) (n - 1);
    int    lo  = (int) floor(pos);
    int    hi  = (int) ceil(pos);
    if (lo < 0) lo = 0;
    if (hi >= n) hi = n - 1;
    double f = pos - (double) lo;
    return (1.0 - f) * vals[lo] + f * vals[hi];
}

/* Map generic 4-neighbor BFS pupil islands (Voronoi-extended across spiders) onto DM grid.
 * Returns 1 if pupil was checked, 0 otherwise; writes n_isl_out. */
static int map_pup_islands_to_dm(const uint8_t *ctrl_mask,
                                 int            nx,
                                 int            ny,
                                 const char    *pup_path,
                                 double         dm_diam,
                                 int           *dm_isl_out,
                                 double        *pup_act_out,
                                 int           *n_isl_out)
{
    const size_t nact = (size_t) nx * (size_t) ny;
    memset(dm_isl_out, 0, nact * sizeof(int));
    for (size_t i = 0; i < nact; i++) pup_act_out[i] = 1.0;
    *n_isl_out = 0;

    if (!pup_path || pup_path[0] == '\0') return 0;
    struct stat st;
    if (stat(pup_path, &st) != 0) return 0;

    double *pup   = NULL;
    int     naxis = 0;
    long    na[4] = { 1, 1, 1, 1 };
    if (load_fits_f64(pup_path, &pup, &naxis, na) != 0) return 0;
    if (naxis != 2)
    {
        free(pup);
        return 0;
    }
    const int    npx   = (int) na[0];
    const int    npy   = (int) na[1];
    const size_t nppix = (size_t) npx * (size_t) npy;

    double pmax = 0.0;
    for (size_t i = 0; i < nppix; i++)
        if (pup[i] > pmax) pmax = pup[i];
    if (pmax <= 1e-12)
    {
        free(pup);
        return 0;
    }

    uint8_t *bin_p  = (uint8_t *) malloc(nppix);
    int      n_bin  = 0;
    double   pthr   = 0.55 * pmax;
    for (size_t i = 0; i < nppix; i++)
    {
        bin_p[i] = (pup[i] > pthr) ? 1u : 0u;
        n_bin += bin_p[i];
    }

    int *lbl   = (int *) malloc(nppix * sizeof(int));
    int  ncomp = label_4conn(npx, npy, bin_p, lbl);

    int *areas = (int *) calloc((size_t) (ncomp + 1), sizeof(int));
    for (size_t i = 0; i < nppix; i++)
        if (lbl[i] > 0) areas[lbl[i]]++;

    int          min_area = (int) (0.02 * (double) n_bin);
    if (min_area < 4) min_area = 4;
    comp_item_t *comps = (comp_item_t *) malloc((size_t) (ncomp + 1) * sizeof(comp_item_t));
    int          nkeep = 0;
    for (int cid = 1; cid <= ncomp; cid++)
    {
        if (areas[cid] >= min_area)
        {
            comps[nkeep].area = areas[cid];
            comps[nkeep].cid  = cid;
            nkeep++;
        }
    }
    free(areas);
    qsort(comps, (size_t) nkeep, sizeof(comp_item_t), cmp_comp_desc);
    if (nkeep > MAX_ISLANDS) nkeep = MAX_ISLANDS;

    if (nkeep <= 1)
    {
        *n_isl_out = nkeep;
        free(comps);
        free(lbl);
        free(bin_p);
        free(pup);
        return 1;
    }

    int *remap = (int *) calloc((size_t) (ncomp + 1), sizeof(int));
    for (int j = 0; j < nkeep; j++) remap[comps[j].cid] = j + 1;
    free(comps);

    int     *isl_map  = (int *) calloc(nppix, sizeof(int));
    uint8_t *is_seed  = (uint8_t *) calloc(nppix, 1);
    int     *isl_full = (int *) calloc(nppix, sizeof(int));
    for (size_t i = 0; i < nppix; i++)
    {
        if (lbl[i] > 0 && remap[lbl[i]] > 0)
        {
            isl_map[i] = remap[lbl[i]];
            is_seed[i] = 1u;
        }
    }
    free(remap);
    free(lbl);

    compute_edt_2d(npx, npy, is_seed, isl_map, NULL, isl_full);
    free(is_seed);
    free(isl_map);

    double pcx = 0.5 * (double) (npx - 1);
    double pcy = 0.5 * (double) (npy - 1);
    double span_x, span_y;
    if (dm_diam > 0.05)
    {
        span_x = dm_diam * (double) npx;
        span_y = dm_diam * (double) npy;
    }
    else
    {
        double r_pup = 0.0;
        for (int y = 0; y < npy; y++)
            for (int x = 0; x < npx; x++)
                if (bin_p[(size_t) y * (size_t) npx + (size_t) x])
                {
                    double r = hypot((double) x - pcx, (double) y - pcy);
                    if (r > r_pup) r_pup = r;
                }
        double r_dm = 0.0;
        double dcx  = 0.5 * (double) (nx - 1);
        double dcy  = 0.5 * (double) (ny - 1);
        for (int y = 0; y < ny; y++)
            for (int x = 0; x < nx; x++)
                if (ctrl_mask[(size_t) y * (size_t) nx + (size_t) x])
                {
                    double r = hypot((double) x - dcx, (double) y - dcy);
                    if (r > r_dm) r_dm = r;
                }
        if (r_dm < 1.0) r_dm = 1.0;
        double pitch = r_pup / r_dm;
        span_x       = pitch * (double) (nx - 1);
        span_y       = pitch * (double) (ny - 1);
    }
    free(bin_p);

    double px_x = span_x / ((nx > 1) ? (double) (nx - 1) : 1.0);
    double px_y = span_y / ((ny > 1) ? (double) (ny - 1) : 1.0);
    double x0   = pcx - 0.5 * span_x;
    double y0   = pcy - 0.5 * span_y;
    double invp = 1.0 / pmax;

    for (int ay = 0; ay < ny; ay++)
    {
        double fy  = y0 + (double) ay * px_y;
        int    iy  = (int) llround(fy);
        if (iy < 0) iy = 0;
        if (iy >= npy) iy = npy - 1;
        int    y0f = (int) floor(fy);
        double dyf = fy - (double) y0f;
        int    y0c = (y0f < 0) ? 0 : ((y0f >= npy) ? (npy - 1) : y0f);
        int    y1c = (y0f + 1 < 0) ? 0 : ((y0f + 1 >= npy) ? (npy - 1) : (y0f + 1));

        for (int ax = 0; ax < nx; ax++)
        {
            double fx  = x0 + (double) ax * px_x;
            int    ix  = (int) llround(fx);
            if (ix < 0) ix = 0;
            if (ix >= npx) ix = npx - 1;
            int    x0f = (int) floor(fx);
            double dxf = fx - (double) x0f;
            int    x0c = (x0f < 0) ? 0 : ((x0f >= npx) ? (npx - 1) : x0f);
            int    x1c = (x0f + 1 < 0) ? 0 : ((x0f + 1 >= npx) ? (npx - 1) : (x0f + 1));

            size_t idx       = (size_t) ay * (size_t) nx + (size_t) ax;
            dm_isl_out[idx]  = isl_full[(size_t) iy * (size_t) npx + (size_t) ix];
            double p00       = pup[(size_t) y0c * (size_t) npx + (size_t) x0c];
            double p01       = pup[(size_t) y0c * (size_t) npx + (size_t) x1c];
            double p10       = pup[(size_t) y1c * (size_t) npx + (size_t) x0c];
            double p11       = pup[(size_t) y1c * (size_t) npx + (size_t) x1c];
            pup_act_out[idx] = ((1.0 - dyf) * (1.0 - dxf) * p00 + (1.0 - dyf) * dxf * p01 +
                                dyf * (1.0 - dxf) * p10 + dyf * dxf * p11) *
                               invp;
        }
    }

    free(isl_full);
    free(pup);
    *n_isl_out = nkeep;
    return 1;
}

static int trim_spider_mask_core(uint8_t       *ctrl_mask,
                                 const double  *dmmap,
                                 int            nx,
                                 int            ny,
                                 double         spider_thr,
                                 const char    *pup_path,
                                 double         dm_diam,
                                 int           *pup_used_out)
{
    if (pup_used_out) *pup_used_out = 0;
    if (spider_thr <= 0.0) return 0;

    const size_t nact = (size_t) nx * (size_t) ny;
    const double cx   = 0.5 * (double) (nx - 1);
    const double cy   = 0.5 * (double) (ny - 1);
    double      *rr   = (double *) malloc(nact * sizeof(double));
    double       rmax = 0.0;
    for (int y = 0; y < ny; y++)
    {
        for (int x = 0; x < nx; x++)
        {
            double r = hypot((double) x - cx, (double) y - cy);
            rr[(size_t) y * (size_t) nx + (size_t) x] = r;
            if (r > rmax) rmax = r;
        }
    }

    int     max_r   = (int) ceil(rmax) + 2;
    double *rad_p75 = (double *) calloc((size_t) max_r, sizeof(double));
    double *rbuf    = (double *) malloc(nact * sizeof(double));
    for (int ri = 0; ri < max_r; ri++)
    {
        int cnt = 0;
        for (size_t i = 0; i < nact; i++)
        {
            if (ctrl_mask[i] && fabs(rr[i] - (double) ri) < 1.5) rbuf[cnt++] = dmmap[i];
        }
        if (cnt >= 5) rad_p75[ri] = percentile_linear(rbuf, cnt, 75.0);
    }
    free(rbuf);

    uint8_t *low_sens = (uint8_t *) calloc(nact, 1);
    for (size_t i = 0; i < nact; i++)
    {
        if (!ctrl_mask[i]) continue;
        int ri = (int) llround(rr[i]);
        if (ri < 0) ri = 0;
        if (ri >= max_r) ri = max_r - 1;
        double den = rad_p75[ri];
        if (den > 1e-12 && (dmmap[i] / den) < spider_thr) low_sens[i] = 1u;
    }
    free(rad_p75);
    free(rr);

    int    *dm_isl  = (int *) malloc(nact * sizeof(int));
    double *pup_act = (double *) malloc(nact * sizeof(double));
    int     n_isl   = 0;
    int     pchk    = map_pup_islands_to_dm(ctrl_mask, nx, ny, pup_path, dm_diam, dm_isl, pup_act,
                                            &n_isl);
    if (pup_used_out) *pup_used_out = pchk;

    uint8_t *drop = (uint8_t *) calloc(nact, 1);
    if (pchk)
    {
        if (n_isl > 1)
        {
            for (int y = 0; y < ny; y++)
            {
                for (int x = 0; x < nx; x++)
                {
                    size_t i = (size_t) y * (size_t) nx + (size_t) x;
                    if (!ctrl_mask[i]) continue;
                    if (pup_act[i] < 0.06)
                    {
                        drop[i] = 1u;
                        continue;
                    }
                    if (!low_sens[i]) continue;
                    int first_isl = -1;
                    int multi     = 0;
                    for (int dy = -1; dy <= 1 && !multi; dy++)
                    {
                        int yy = y + dy;
                        if (yy < 0 || yy >= ny) continue;
                        for (int dx = -1; dx <= 1; dx++)
                        {
                            int xx = x + dx;
                            if (xx < 0 || xx >= nx) continue;
                            size_t nb = (size_t) yy * (size_t) nx + (size_t) xx;
                            if (!ctrl_mask[nb]) continue;
                            int isl = dm_isl[nb];
                            if (first_isl < 0) first_isl = isl;
                            else if (isl != first_isl)
                            {
                                multi = 1;
                                break;
                            }
                        }
                    }
                    if (multi) drop[i] = 1u;
                }
            }
        }
    }
    else
    {
        memcpy(drop, low_sens, nact);
    }

    int n_drop = 0;
    for (size_t i = 0; i < nact; i++)
    {
        if (drop[i] && ctrl_mask[i])
        {
            ctrl_mask[i] = 0u;
            n_drop++;
        }
    }

    free(drop);
    free(pup_act);
    free(dm_isl);
    free(low_sens);
    return n_drop;
}

static int cmd_trim_spider_mask(int argc, char **argv)
{
    const char *ctrl_path  = NULL;
    const char *dmmap_path = NULL;
    const char *out_path   = NULL;
    const char *pup_path   = NULL;
    double      spider_thr = -1.0;
    double      dm_diam    = 0.0;

    for (int i = 0; i < argc; i++)
    {
        if (strcmp(argv[i], "--ctrl-mask") == 0 && i + 1 < argc) ctrl_path = argv[++i];
        else if (strcmp(argv[i], "--dmmap") == 0 && i + 1 < argc) dmmap_path = argv[++i];
        else if (strcmp(argv[i], "--spider-thr") == 0 && i + 1 < argc) spider_thr = atof(argv[++i]);
        else if (strcmp(argv[i], "--out") == 0 && i + 1 < argc) out_path = argv[++i];
        else if (strcmp(argv[i], "--pup") == 0 && i + 1 < argc) pup_path = argv[++i];
        else if (strcmp(argv[i], "--dm-diam") == 0 && i + 1 < argc) dm_diam = atof(argv[++i]);
        else
        {
            fprintf(stderr, "[cacao-calib-maskslave] Unknown trim-spider-mask option: %s\n",
                    argv[i]);
            return 2;
        }
    }
    if (!ctrl_path || !dmmap_path || !out_path || spider_thr < 0.0)
    {
        fprintf(stderr,
                "Usage: cacao-calib-maskslave trim-spider-mask --ctrl-mask <fits> --dmmap <fits> "
                "--spider-thr <f> --out <fits> [--pup <fits>] [--dm-diam <f>]\n");
        return 2;
    }

    double *cm = NULL, *dm = NULL;
    int     nc = 0, nd = 0;
    long    nac[4] = { 1, 1, 1, 1 }, nad[4] = { 1, 1, 1, 1 };
    if (load_fits_f64(ctrl_path, &cm, &nc, nac) != 0) return 1;
    if (load_fits_f64(dmmap_path, &dm, &nd, nad) != 0) { free(cm); return 1; }
    if (nc != 2 || nd != 2 || nac[0] != nad[0] || nac[1] != nad[1])
    {
        fprintf(stderr, "[cacao-calib-maskslave] ERROR: ctrl-mask and dmmap shape mismatch\n");
        free(cm);
        free(dm);
        return 1;
    }

    const int    nx   = (int) nac[0];
    const int    ny   = (int) nac[1];
    const size_t nact = (size_t) nx * (size_t) ny;
    uint8_t     *mask = (uint8_t *) malloc(nact);
    int          n0   = 0;
    for (size_t i = 0; i < nact; i++)
    {
        mask[i] = (cm[i] > 0.5) ? 1u : 0u;
        n0 += mask[i];
    }
    free(cm);

    int pup_used = 0;
    int n_drop   = trim_spider_mask_core(mask, dm, nx, ny, spider_thr, pup_path, dm_diam, &pup_used);
    free(dm);

    float *outf = (float *) malloc(nact * sizeof(float));
    int    n1   = 0;
    for (size_t i = 0; i < nact; i++)
    {
        outf[i] = mask[i] ? 1.0f : 0.0f;
        n1 += mask[i];
    }
    int rc = save_fits_f32_with_hdr(out_path, outf, 2, nac, NULL, 0);
    if (rc == 0)
    {
        printf("[cacao-calib-maskslave] trim-spider-mask thr=%.2f (pup=%s): %d -> %d active "
               "(-%d spider-bridging)\n",
               spider_thr, pup_used ? "yes" : "no", n0, n1, n_drop);
    }
    free(outf);
    free(mask);
    return (rc == 0) ? 0 : 1;
}

/* ================================================================
 * 6.  SUBCOMMAND 3: harmonic-slave-dm (LAPACKE_dpbsv banded Cholesky)
 * ============================================================= */

/* Build orthonormal TT-orthogonal island-piston basis U_po [na x r] (col-major). */
static int build_tt_orth_petal_basis(const uint8_t *ctrl_mask,
                                     const int     *a_idx,
                                     int            na,
                                     int            nx,
                                     int            ny,
                                     double         spider_deg,
                                     const char    *pup_path,
                                     double         dm_diam,
                                     double       **U_out)
{
    *U_out = NULL;
    if (na < 4) return 0;

    const size_t nact = (size_t) nx * (size_t) ny;
    const double cx   = 0.5 * (double) (nx - 1);
    const double cy   = 0.5 * (double) (ny - 1);

    /* TT matrix [na x 3] col-major -> SVD to get U_tt [na x 3] */
    double *tt = (double *) malloc((size_t) na * 3u * sizeof(double));
    for (int i = 0; i < na; i++)
    {
        int ay             = a_idx[i] / nx;
        int ax             = a_idx[i] % nx;
        tt[0 * na + i]     = 1.0;
        tt[1 * na + i]     = (double) ax - cx;
        tt[2 * na + i]     = (double) ay - cy;
    }
    double *u_tt = (double *) malloc((size_t) na * 3u * sizeof(double));
    double  s_tt[3], vt_tt[9];
    (void) LAPACKE_dgesdd(LAPACK_COL_MAJOR, 'S', na, 3, tt, na, s_tt, u_tt, na, vt_tt, 3);
    free(tt);

    int    *dm_isl  = (int *) malloc(nact * sizeof(int));
    double *pup_act = (double *) malloc(nact * sizeof(double));
    int     n_isl   = 0;
    int     pchk    = map_pup_islands_to_dm(ctrl_mask, nx, ny, pup_path, dm_diam, dm_isl, pup_act,
                                            &n_isl);
    free(pup_act);

    int *act_isl = (int *) calloc((size_t) na, sizeof(int));
    if (pchk)
    {
        if (n_isl <= 1)
        {
            free(act_isl);
            free(dm_isl);
            free(u_tt);
            return 0;
        }
        for (int i = 0; i < na; i++) act_isl[i] = dm_isl[a_idx[i]];
    }
    else
    {
        /* Try connected components of ctrl_mask itself */
        int *lbl   = (int *) malloc(nact * sizeof(int));
        int  ncomp = label_4conn(nx, ny, ctrl_mask, lbl);
        int *areas = (int *) calloc((size_t) (ncomp + 1), sizeof(int));
        for (size_t i = 0; i < nact; i++)
            if (lbl[i] > 0) areas[lbl[i]]++;
        int          min_area = (int) (0.02 * (double) na);
        if (min_area < 4) min_area = 4;
        comp_item_t *comps = (comp_item_t *) malloc((size_t) (ncomp + 1) * sizeof(comp_item_t));
        int          nkeep = 0;
        for (int cid = 1; cid <= ncomp; cid++)
            if (areas[cid] >= min_area)
            {
                comps[nkeep].area = areas[cid];
                comps[nkeep].cid  = cid;
                nkeep++;
            }
        free(areas);
        qsort(comps, (size_t) nkeep, sizeof(comp_item_t), cmp_comp_desc);
        if (nkeep >= 2)
        {
            if (nkeep > MAX_ISLANDS) nkeep = MAX_ISLANDS;
            int *remap = (int *) calloc((size_t) (ncomp + 1), sizeof(int));
            for (int j = 0; j < nkeep; j++) remap[comps[j].cid] = j + 1;
            for (int i = 0; i < na; i++) act_isl[i] = remap[lbl[a_idx[i]]];
            n_isl = nkeep;
            free(remap);
        }
        free(comps);
        free(lbl);
    }
    free(dm_isl);

    int     ncols = (n_isl >= 2) ? n_isl : 4;
    double *q_mat = (double *) calloc((size_t) na * (size_t) ncols, sizeof(double));
    if (n_isl >= 2)
    {
        for (int i = 0; i < na; i++)
        {
            int j = act_isl[i] - 1;
            if (j >= 0 && j < n_isl) q_mat[(size_t) j * (size_t) na + (size_t) i] = 1.0;
        }
    }
    else
    {
        double slope = tan(spider_deg * M_PI / 180.0);
        for (int i = 0; i < na; i++)
        {
            double dx    = (double) (a_idx[i] % nx) - cx;
            double dy    = (double) (a_idx[i] / nx) - cy;
            int    is_ns = (fabs(dx) < slope * fabs(dy));
            int    col   = (!is_ns && dx >= 0.0) ? 0 : (is_ns && dy >= 0.0) ? 1
                         : (!is_ns && dx < 0.0)  ? 2
                                                 : 3;
            q_mat[(size_t) col * (size_t) na + (size_t) i] = 1.0;
        }
    }
    free(act_isl);

    /* Project out U_tt: q_mat -= u_tt @ (u_tt^T @ q_mat) */
    double *proj = (double *) malloc(3u * (size_t) ncols * sizeof(double));
    cblas_dgemm(CblasColMajor, CblasTrans, CblasNoTrans, 3, ncols, na, 1.0, u_tt, na, q_mat, na,
                0.0, proj, 3);
    cblas_dgemm(CblasColMajor, CblasNoTrans, CblasNoTrans, na, ncols, 3, -1.0, u_tt, na, proj, 3,
                1.0, q_mat, na);
    free(proj);
    free(u_tt);

    /* Thin SVD of q_mat [na x ncols] */
    double *u_po  = (double *) malloc((size_t) na * (size_t) ncols * sizeof(double));
    double *s_po  = (double *) malloc((size_t) ncols * sizeof(double));
    double *vt_po = (double *) malloc((size_t) ncols * (size_t) ncols * sizeof(double));
    (void) LAPACKE_dgesdd(LAPACK_COL_MAJOR, 'S', na, ncols, q_mat, na, s_po, u_po, na, vt_po,
                          ncols);
    free(q_mat);
    free(vt_po);

    double smax = (s_po[0] > 1e-12) ? s_po[0] : 1e-12;
    int    r    = 0;
    for (int j = 0; j < ncols; j++)
        if (s_po[j] > 1e-6 * smax) r++;
    free(s_po);

    if (r == 0)
    {
        free(u_po);
        return 0;
    }
    *U_out = u_po;
    return r;
}

static int cmd_harmonic_slave_dm(int argc, char **argv)
{
    const char *modes_path    = NULL;
    const char *ctrl_path     = NULL;
    const char *act_path      = NULL;
    const char *out_path      = NULL;
    const char *pup_path      = NULL;
    const char *dmmap_path    = NULL;
    const char *out_ctrl_path = NULL;
    int         null_petals   = 0;
    double      spider_deg    = 51.75;
    double      dm_diam       = 0.0;
    double      spider_thr    = 0.0;

    for (int i = 0; i < argc; i++)
    {
        if (strcmp(argv[i], "--modes") == 0 && i + 1 < argc) modes_path = argv[++i];
        else if (strcmp(argv[i], "--ctrl-mask") == 0 && i + 1 < argc) ctrl_path = argv[++i];
        else if (strcmp(argv[i], "--act-mask") == 0 && i + 1 < argc) act_path = argv[++i];
        else if (strcmp(argv[i], "--out") == 0 && i + 1 < argc) out_path = argv[++i];
        else if (strcmp(argv[i], "--null-petals") == 0) null_petals = 1;
        else if (strcmp(argv[i], "--spider-deg") == 0 && i + 1 < argc) spider_deg = atof(argv[++i]);
        else if (strcmp(argv[i], "--pup") == 0 && i + 1 < argc) pup_path = argv[++i];
        else if (strcmp(argv[i], "--dm-diam") == 0 && i + 1 < argc) dm_diam = atof(argv[++i]);
        else if (strcmp(argv[i], "--dmmap") == 0 && i + 1 < argc) dmmap_path = argv[++i];
        else if (strcmp(argv[i], "--spider-thr") == 0 && i + 1 < argc) spider_thr = atof(argv[++i]);
        else if (strcmp(argv[i], "--out-ctrl-mask") == 0 && i + 1 < argc) out_ctrl_path = argv[++i];
        else
        {
            fprintf(stderr, "[cacao-calib-maskslave] Unknown harmonic-slave-dm option: %s\n",
                    argv[i]);
            return 2;
        }
    }
    if (!modes_path || !ctrl_path || !act_path || !out_path)
    {
        fprintf(stderr,
                "Usage: cacao-calib-maskslave harmonic-slave-dm --modes <3D.fits> "
                "--ctrl-mask <2D.fits> --act-mask <2D.fits> --out <3D.fits> [options]\n");
        return 2;
    }

    double *modes = NULL, *cm_d = NULL, *am_d = NULL;
    int     nm_ax = 0, nc_ax = 0, na_ax = 0;
    long    nm_na[4] = { 1, 1, 1, 1 }, nc_na[4] = { 1, 1, 1, 1 }, na_na[4] = { 1, 1, 1, 1 };
    if (load_fits_f64(modes_path, &modes, &nm_ax, nm_na) != 0) return 1;
    if (load_fits_f64(ctrl_path, &cm_d, &nc_ax, nc_na) != 0) { free(modes); return 1; }
    if (load_fits_f64(act_path, &am_d, &na_ax, na_na) != 0)
    {
        free(cm_d);
        free(modes);
        return 1;
    }

    if (nm_ax != 3 || nc_ax != 2 || na_ax != 2 || nc_na[0] != nm_na[0] || nc_na[1] != nm_na[1] ||
        na_na[0] != nm_na[0] || na_na[1] != nm_na[1])
    {
        fprintf(stderr, "[cacao-calib-maskslave] ERROR: shape mismatch among modes/ctrl/act\n");
        free(am_d);
        free(cm_d);
        free(modes);
        return 1;
    }

    const int    nx     = (int) nm_na[0];
    const int    ny     = (int) nm_na[1];
    const int    nmodes = (int) nm_na[2];
    const size_t nact   = (size_t) nx * (size_t) ny;

    uint8_t *a_mask = (uint8_t *) malloc(nact);
    uint8_t *d_mask = (uint8_t *) malloc(nact);
    for (size_t i = 0; i < nact; i++)
    {
        a_mask[i] = (cm_d[i] > 0.5) ? 1u : 0u;
        d_mask[i] = (am_d[i] > 0.5 || a_mask[i]) ? 1u : 0u;
    }
    free(cm_d);
    free(am_d);

    int n_sp_drop = 0;
    if (spider_thr > 0.0 && dmmap_path && dmmap_path[0] != '\0')
    {
        double *dm   = NULL;
        int     nd   = 0;
        long    dn[4] = { 1, 1, 1, 1 };
        if (load_fits_f64(dmmap_path, &dm, &nd, dn) == 0 && nd == 2 && dn[0] == nx && dn[1] == ny)
        {
            n_sp_drop = trim_spider_mask_core(a_mask, dm, nx, ny, spider_thr, pup_path, dm_diam,
                                              NULL);
            if (out_ctrl_path && out_ctrl_path[0] != '\0' && n_sp_drop > 0)
            {
                float *cf = (float *) malloc(nact * sizeof(float));
                for (size_t i = 0; i < nact; i++) cf[i] = a_mask[i] ? 1.0f : 0.0f;
                (void) save_fits_f32_with_hdr(out_ctrl_path, cf, 2, nc_na, NULL, 0);
                free(cf);
            }
        }
        free(dm);
    }

    /* Slaved mask S = D \ A, keeping only 4-connected components adjacent to A */
    uint8_t *s_mask = (uint8_t *) calloc(nact, 1);
    int      n_d    = 0;
    for (size_t i = 0; i < nact; i++)
    {
        if (a_mask[i]) d_mask[i] = 1u;
        n_d += d_mask[i];
        s_mask[i] = (d_mask[i] && !a_mask[i]) ? 1u : 0u;
    }

    int *slbl  = (int *) malloc(nact * sizeof(int));
    int  ncomp = label_4conn(nx, ny, s_mask, slbl);
    if (ncomp > 0)
    {
        uint8_t *touches_a = (uint8_t *) calloc((size_t) (ncomp + 1), 1);
        for (int y = 0; y < ny; y++)
        {
            for (int x = 0; x < nx; x++)
            {
                int cid = slbl[(size_t) y * (size_t) nx + (size_t) x];
                if (cid <= 0 || touches_a[cid]) continue;
                if ((x > 0 && a_mask[y * nx + x - 1]) || (x + 1 < nx && a_mask[y * nx + x + 1]) ||
                    (y > 0 && a_mask[(y - 1) * nx + x]) ||
                    (y + 1 < ny && a_mask[(y + 1) * nx + x]))
                {
                    touches_a[cid] = 1u;
                }
            }
        }
        for (size_t i = 0; i < nact; i++)
            if (slbl[i] > 0 && !touches_a[slbl[i]]) s_mask[i] = 0u;
        free(touches_a);
    }
    free(slbl);

    int *a_idx = (int *) malloc(nact * sizeof(int));
    int *s_idx = (int *) malloc(nact * sizeof(int));
    int *a_pos = (int *) malloc(nact * sizeof(int));
    int *s_pos = (int *) malloc(nact * sizeof(int));
    int  na = 0, ns = 0;
    for (size_t i = 0; i < nact; i++)
    {
        a_pos[i] = -1;
        s_pos[i] = -1;
        if (a_mask[i])
        {
            a_pos[i]    = na;
            a_idx[na++] = (int) i;
        }
        else if (s_mask[i])
        {
            s_pos[i]    = ns;
            s_idx[ns++] = (int) i;
        }
    }

    float *out_cube   = (float *) calloc((size_t) nmodes * nact, sizeof(float));
    int    n_null_pet = 0;

    if (na > 0 && nmodes > 0)
    {
        /* U_A [na x nmodes] in column-major (mode m is column m -> unit stride!) */
        double *U_A = (double *) malloc((size_t) na * (size_t) nmodes * sizeof(double));
        for (int m = 0; m < nmodes; m++)
        {
            const double *src = modes + (size_t) m * nact;
            double       *dst = U_A + (size_t) m * (size_t) na;
            for (int i = 0; i < na; i++) dst[i] = src[a_idx[i]];
        }

        if (null_petals)
        {
            double *U_po = NULL;
            n_null_pet   = build_tt_orth_petal_basis(a_mask, a_idx, na, nx, ny, spider_deg,
                                                     pup_path, dm_diam, &U_po);
            if (n_null_pet > 0 && U_po != NULL)
            {
                double *coef = (double *) malloc((size_t) n_null_pet * (size_t) nmodes *
                                                 sizeof(double));
                cblas_dgemm(CblasColMajor, CblasTrans, CblasNoTrans, n_null_pet, nmodes, na, 1.0,
                            U_po, na, U_A, na, 0.0, coef, n_null_pet);
                cblas_dgemm(CblasColMajor, CblasNoTrans, CblasNoTrans, na, nmodes, n_null_pet, -1.0,
                            U_po, na, coef, n_null_pet, 1.0, U_A, na);
                free(coef);
                free(U_po);
            }
        }

        /* Scatter active actuators U_A into output cube */
        for (int m = 0; m < nmodes; m++)
        {
            const double *src = U_A + (size_t) m * (size_t) na;
            float        *dst = out_cube + (size_t) m * nact;
            for (int i = 0; i < na; i++) dst[a_idx[i]] = (float) src[i];
        }

        if (ns > 0)
        {
            /* Compute exact upper half-bandwidth kd of SPD matrix A = -L_SS */
            int kd = 0;
            static const int dx4[4] = { -1, 1, 0, 0 };
            static const int dy4[4] = { 0, 0, -1, 1 };

            for (int i = 0; i < ns; i++)
            {
                int ay = s_idx[i] / nx;
                int ax = s_idx[i] % nx;
                for (int d = 0; d < 4; d++)
                {
                    int ny2 = ay + dy4[d];
                    int nx2 = ax + dx4[d];
                    if (ny2 >= 0 && ny2 < ny && nx2 >= 0 && nx2 < nx)
                    {
                        int j = s_pos[ny2 * nx + nx2];
                        if (j > i && (j - i) > kd) kd = j - i;
                    }
                }
            }

            /* Assemble upper-banded SPD matrix AB [(kd + 1) x ns] and RHS B [ns x nmodes] */
            const int ldab = kd + 1;
            double   *AB   = (double *) calloc((size_t) ldab * (size_t) ns, sizeof(double));
            double   *B    = (double *) calloc((size_t) ns * (size_t) nmodes, sizeof(double));

            /* Store per-row Dirichlet neighbor lists for fast vectorizable RHS accumulation */
            int *sa_nb  = (int *) malloc((size_t) ns * 4u * sizeof(int));
            int *sa_cnt = (int *) calloc((size_t) ns, sizeof(int));

            for (int i = 0; i < ns; i++)
            {
                int    ay  = s_idx[i] / nx;
                int    ax  = s_idx[i] % nx;
                double deg = 0.0;
                for (int d = 0; d < 4; d++)
                {
                    int ny2 = ay + dy4[d];
                    int nx2 = ax + dx4[d];
                    if (ny2 >= 0 && ny2 < ny && nx2 >= 0 && nx2 < nx && d_mask[ny2 * nx + nx2])
                    {
                        int nb = ny2 * nx + nx2;
                        deg += 1.0;
                        int sp = s_pos[nb];
                        if (sp >= 0)
                        {
                            if (sp >= i)
                            {
                                AB[(kd + i - sp) + (size_t) sp * (size_t) ldab] = -1.0;
                            }
                        }
                        else
                        {
                            int ap = a_pos[nb];
                            if (ap >= 0)
                            {
                                sa_nb[4 * i + sa_cnt[i]++] = ap;
                            }
                        }
                    }
                }
                AB[kd + (size_t) i * (size_t) ldab] = deg;
            }

            /* RHS: B[:, m] = (+L_SA) @ U_A[:, m] (each row has <= 4 Dirichlet neighbors) */
            for (int m = 0; m < nmodes; m++)
            {
                const double *ua_m = U_A + (size_t) m * (size_t) na;
                double       *b_m  = B + (size_t) m * (size_t) ns;
                for (int i = 0; i < ns; i++)
                {
                    int    cnt = sa_cnt[i];
                    double acc = 0.0;
                    for (int k = 0; k < cnt; k++) acc += ua_m[sa_nb[4 * i + k]];
                    b_m[i] = acc;
                }
            }
            free(sa_nb);
            free(sa_cnt);

            /* Exact banded Cholesky solve for all nmodes columns simultaneously! */
            lapack_int info = LAPACKE_dpbsv(LAPACK_COL_MAJOR, 'U', (lapack_int) ns, (lapack_int) kd,
                                            (lapack_int) nmodes, AB, (lapack_int) ldab, B,
                                            (lapack_int) ns);
            free(AB);
            if (info != 0)
            {
                fprintf(stderr,
                        "[cacao-calib-maskslave] ERROR: LAPACKE_dpbsv failed (info=%d, ns=%d, "
                        "kd=%d)\n",
                        (int) info, ns, kd);
                free(B);
                free(U_A);
                free(out_cube);
                free(s_pos);
                free(a_pos);
                free(s_idx);
                free(a_idx);
                free(s_mask);
                free(d_mask);
                free(a_mask);
                free(modes);
                return 1;
            }

            for (int m = 0; m < nmodes; m++)
            {
                const double *us_m = B + (size_t) m * (size_t) ns;
                float        *dst  = out_cube + (size_t) m * nact;
                for (int i = 0; i < ns; i++) dst[s_idx[i]] = (float) us_m[i];
            }
            free(B);
        }
        free(U_A);
    }

    int rc = save_fits_f32_with_hdr(out_path, out_cube, 3, nm_na, modes_path, n_null_pet);
    if (rc == 0)
    {
        char sp_msg[64]  = "";
        char pet_msg[64] = "";
        if (n_sp_drop > 0) snprintf(sp_msg, sizeof(sp_msg), ", spider_slaved=%d(thr=%.2f)", n_sp_drop, spider_thr);
        if (n_null_pet > 0) snprintf(pet_msg, sizeof(pet_msg), ", null_petals=%d", n_null_pet);
        printf("[cacao-calib-maskslave] harmonic-slave-dm: %d modes (%dx%d), active=%d, "
               "slaved=%d, total_act=%d%s%s\n",
               nmodes, nx, ny, na, ns, n_d, sp_msg, pet_msg);
    }

    free(out_cube);
    free(s_pos);
    free(a_pos);
    free(s_idx);
    free(a_idx);
    free(s_mask);
    free(d_mask);
    free(a_mask);
    free(modes);
    return (rc == 0) ? 0 : 1;
}

/* ================================================================
 * 7.  SUBCOMMAND 4: scale-zpo-tt  (BLAS dgemm, replaces cacaoloop inline Py)
 * ============================================================= */

static int cmd_scale_zpo_tt(int argc, char **argv)
{
    const char *zr_path  = NULL;
    const char *cmd_path = NULL;
    const char *cmw_path = NULL;
    const char *wm_path  = NULL;
    const char *out_path = NULL;
    double      r_tt     = 1.0;

    for (int i = 0; i < argc; i++)
    {
        if (strcmp(argv[i], "--zresp") == 0 && i + 1 < argc) zr_path = argv[++i];
        else if (strcmp(argv[i], "--cm-dm") == 0 && i + 1 < argc) cmd_path = argv[++i];
        else if (strcmp(argv[i], "--cm-wfs") == 0 && i + 1 < argc) cmw_path = argv[++i];
        else if (strcmp(argv[i], "--wfsmask") == 0 && i + 1 < argc) wm_path = argv[++i];
        else if (strcmp(argv[i], "--scale") == 0 && i + 1 < argc) r_tt = atof(argv[++i]);
        else if (strcmp(argv[i], "--out") == 0 && i + 1 < argc) out_path = argv[++i];
        else
        {
            fprintf(stderr, "[cacao-calib-maskslave] Unknown scale-zpo-tt option: %s\n", argv[i]);
            return 2;
        }
    }
    if (!zr_path || !cmd_path || !cmw_path || !wm_path || !out_path)
    {
        fprintf(stderr,
                "Usage: cacao-calib-maskslave scale-zpo-tt --zresp <3D> --cm-dm <3D> "
                "--cm-wfs <3D> --wfsmask <2D> --scale <f> --out <3D>\n");
        return 2;
    }

    double *zr = NULL, *cmd = NULL, *cmw = NULL, *wm = NULL;
    int     nz = 0, nd = 0, nw = 0, nm = 0;
    long    az[4], ad[4], aw[4], am[4];
    if (load_fits_f64(zr_path, &zr, &nz, az) != 0) return 1;
    if (load_fits_f64_maxz(cmd_path, &cmd, &nd, ad, 2) != 0 ||
        load_fits_f64_maxz(cmw_path, &cmw, &nw, aw, 2) != 0 ||
        load_fits_f64(wm_path, &wm, &nm, am) != 0)
    {
        free(zr);
        free(cmd);
        free(cmw);
        free(wm);
        return 1;
    }

    const size_t npix  = (size_t) az[0] * (size_t) az[1];
    const int    n_act = (int) az[2];
    if (nz != 3 || nd != 3 || nw != 3 || nm != 2 || (size_t) (ad[0] * ad[1]) != (size_t) n_act ||
        (size_t) (aw[0] * aw[1]) != npix || (size_t) (am[0] * am[1]) != npix || ad[2] < 2 ||
        aw[2] < 2)
    {
        fprintf(stderr, "[cacao-calib-maskslave] ERROR: scale-zpo-tt dimension mismatch\n");
        free(zr);
        free(cmd);
        free(cmw);
        free(wm);
        return 1;
    }

    /* Active WFS pixels */
    int *midx = (int *) malloc(npix * sizeof(int));
    int  n_m  = 0;
    for (size_t i = 0; i < npix; i++)
        if (wm[i] > 0.5) midx[n_m++] = (int) i;
    free(wm);

    /* W_norm [2 x n_m] */
    double *W_norm = (double *) malloc(2u * (size_t) n_m * sizeof(double));
    for (int k = 0; k < 2; k++)
    {
        double s2 = 0.0;
        for (int j = 0; j < n_m; j++)
        {
            double v               = cmw[(size_t) k * npix + (size_t) midx[j]];
            W_norm[k * n_m + j]    = v;
            s2 += v * v;
        }
        double inv = 1.0 / ((s2 > 1e-20) ? s2 : 1e-20);
        for (int j = 0; j < n_m; j++) W_norm[k * n_m + j] *= inv;
    }
    free(cmw);

    /* p01 [2 x n_act] = W_norm [2 x n_m] @ Z_m^T [n_m x n_act] */
    double *p01 = (double *) calloc(2u * (size_t) n_act, sizeof(double));
    for (int a = 0; a < n_act; a++)
    {
        const double *za = zr + (size_t) a * npix;
        double        s0 = 0.0, s1 = 0.0;
        for (int j = 0; j < n_m; j++)
        {
            double v = za[midx[j]];
            s0 += W_norm[0 * n_m + j] * v;
            s1 += W_norm[1 * n_m + j] * v;
        }
        p01[0 * n_act + a] = s0;
        p01[1 * n_act + a] = s1;
    }
    free(W_norm);
    free(midx);

    /* r01 [2 x npix] = cmd[:2] [2 x n_act] @ Z [n_act x npix] */
    double *r01 = (double *) malloc(2u * npix * sizeof(double));
    cblas_dgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, 2, (int) npix, n_act, 1.0, cmd, n_act,
                zr, (int) npix, 0.0, r01, (int) npix);
    free(cmd);

    /* Z -= (1 - r_tt) * (p01^T @ r01) */
    cblas_dgemm(CblasRowMajor, CblasTrans, CblasNoTrans, n_act, (int) npix, 2, -(1.0 - r_tt), p01,
                n_act, r01, (int) npix, 1.0, zr, (int) npix);
    free(r01);
    free(p01);

    size_t tot  = (size_t) n_act * npix;
    float *outf = (float *) malloc(tot * sizeof(float));
    for (size_t i = 0; i < tot; i++) outf[i] = (float) zr[i];
    free(zr);

    int rc = save_fits_f32_with_hdr(out_path, outf, 3, az, NULL, 0);
    free(outf);
    return (rc == 0) ? 0 : 1;
}

/* ================================================================
 * 8.  SUBCOMMAND 5: align-kernel (fractional lag alignment for 1D/2D/3D)
 * ============================================================= */

static int cmd_align_kernel(int argc, char **argv)
{
    const char *in_path    = NULL;
    const char *out_path   = NULL;
    const char *label      = "DM kernel";
    double      target_lat = -1.0;

    for (int i = 0; i < argc; i++)
    {
        if (strcmp(argv[i], "--in") == 0 && i + 1 < argc) in_path = argv[++i];
        else if (strcmp(argv[i], "--out") == 0 && i + 1 < argc) out_path = argv[++i];
        else if (strcmp(argv[i], "--target-lat") == 0 && i + 1 < argc) target_lat = atof(argv[++i]);
        else if (strcmp(argv[i], "--label") == 0 && i + 1 < argc) label = argv[++i];
        else
        {
            fprintf(stderr, "[cacao-calib-maskslave] Unknown align-kernel option: %s\n", argv[i]);
            return 2;
        }
    }
    if (!in_path || !out_path || target_lat < 0.0)
    {
        fprintf(stderr,
                "Usage: cacao-calib-maskslave align-kernel --in <fits> --target-lat <f> "
                "--out <fits> [--label <name>]\n");
        return 2;
    }

    double *H     = NULL;
    int     naxis = 0;
    long    na[4] = { 1, 1, 1, 1 };
    if (load_fits_f64(in_path, &H, &naxis, na) != 0) return 1;

    /* Last FITS axis is tap axis L (= NumPy axis 0) */
    int    L     = (int) na[naxis - 1];
    size_t slice = 1;
    for (int i = 0; i < naxis - 1; i++) slice *= (size_t) na[i];

    double *hm = (double *) calloc((size_t) L, sizeof(double));
    for (int l = 0; l < L; l++)
    {
        const double *sl = H + (size_t) l * slice;
        if (naxis == 3)
        {
            int    m = (int) ((na[0] < na[1]) ? na[0] : na[1]);
            double s = 0.0;
            for (int d = 0; d < m; d++) s += sl[(size_t) d * (size_t) na[0] + (size_t) d];
            hm[l] = s / (double) (m > 0 ? m : 1);
        }
        else if (naxis == 2)
        {
            double s = 0.0;
            for (size_t j = 0; j < slice; j++) s += sl[j];
            hm[l] = s / (double) (slice > 0 ? slice : 1);
        }
        else
        {
            hm[l] = sl[0];
        }
    }

    double sum_hm = 0.0, num_c0 = 0.0;
    for (int l = 0; l < L; l++)
    {
        sum_hm += hm[l];
        num_c0 += (double) l * hm[l];
    }
    double c0    = (fabs(sum_hm) > 1e-9) ? (num_c0 / sum_hm) : target_lat;
    double shift = target_lat - c0;
    free(hm);

    int     out_L = L;
    double *out   = NULL;
    if (shift > 1e-4)
    {
        int    k0    = (int) floor(shift);
        double alpha = shift - (double) k0;
        out_L        = L + k0 + 2;
        if (out_L > 24) out_L = 24;
        out = (double *) calloc((size_t) out_L * slice, sizeof(double));
        for (int l = 0; l < L; l++)
        {
            int           i0  = (l + k0 < out_L - 1) ? (l + k0) : (out_L - 1);
            int           i1  = (l + k0 + 1 < out_L - 1) ? (l + k0 + 1) : (out_L - 1);
            const double *src = H + (size_t) l * slice;
            double       *d0  = out + (size_t) i0 * slice;
            double       *d1  = out + (size_t) i1 * slice;
            for (size_t j = 0; j < slice; j++)
            {
                d0[j] += (1.0 - alpha) * src[j];
                d1[j] += alpha * src[j];
            }
        }
    }
    else
    {
        out = (double *) malloc((size_t) out_L * slice * sizeof(double));
        memcpy(out, H, (size_t) out_L * slice * sizeof(double));
    }
    free(H);

    /* Zero tap 0 */
    memset(out, 0, slice * sizeof(double));

    /* Compute post-alignment centroid c_new */
    double sum_new = 0.0, num_new = 0.0;
    for (int l = 0; l < out_L; l++)
    {
        const double *sl = out + (size_t) l * slice;
        double        v  = 0.0;
        if (naxis == 3)
        {
            int m = (int) ((na[0] < na[1]) ? na[0] : na[1]);
            for (int d = 0; d < m; d++) v += sl[(size_t) d * (size_t) na[0] + (size_t) d];
            v /= (double) (m > 0 ? m : 1);
        }
        else if (naxis == 2)
        {
            for (size_t j = 0; j < slice; j++) v += sl[j];
            v /= (double) (slice > 0 ? slice : 1);
        }
        else
        {
            v = sl[0];
        }
        sum_new += v;
        num_new += (double) l * v;
    }
    double c_new = (fabs(sum_new) > 1e-12) ? (num_new / sum_new) : target_lat;

    long out_na[4] = { na[0], na[1], na[2], na[3] };
    out_na[naxis - 1] = (long) out_L;
    size_t tot  = (size_t) out_L * slice;
    float *outf = (float *) malloc(tot * sizeof(float));
    for (size_t i = 0; i < tot; i++) outf[i] = (float) out[i];
    free(out);

    int rc = save_fits_f32_with_hdr(out_path, outf, naxis, out_na, NULL, 0);
    free(outf);
    if (rc == 0)
    {
        printf("[ao3k-scexao]      Aligned %s: centroid %.3f -> %.3f fr (shift %+.3f fr, L=%d)\n",
               label, c0, c_new, shift, out_L);
    }
    return (rc == 0) ? 0 : 1;
}

/* ================================================================
 * 9.  SUBCOMMAND 6: fits-key (sub-millisecond FITS header reader)
 * ============================================================= */

static int cmd_fits_key(int argc, char **argv)
{
    const char *in_path = NULL;
    const char *key     = NULL;
    const char *defval  = "0";

    for (int i = 0; i < argc; i++)
    {
        if (strcmp(argv[i], "--in") == 0 && i + 1 < argc) in_path = argv[++i];
        else if (strcmp(argv[i], "--key") == 0 && i + 1 < argc) key = argv[++i];
        else if (strcmp(argv[i], "--default") == 0 && i + 1 < argc) defval = argv[++i];
        else
        {
            fprintf(stderr, "[cacao-calib-maskslave] Unknown fits-key option: %s\n", argv[i]);
            return 2;
        }
    }
    if (!in_path || !key)
    {
        fprintf(stderr, "Usage: cacao-calib-maskslave fits-key --in <fits> --key <KEY> [--default 0]\n");
        return 2;
    }

    fitsfile *fp     = NULL;
    int       status = 0;
    if (fits_open_file(&fp, in_path, READONLY, &status) != 0)
    {
        printf("%s\n", defval);
        return 0;
    }
    char val[FLEN_VALUE];
    char com[FLEN_COMMENT];
    if (fits_read_key_str(fp, key, val, com, &status) == 0)
    {
        /* Trim surrounding whitespace/quotes */
        char *p = val;
        while (*p && isspace((unsigned char) *p)) p++;
        char *e = p + strlen(p);
        while (e > p && isspace((unsigned char) e[-1])) *--e = '\0';
        printf("%s\n", p);
    }
    else
    {
        printf("%s\n", defval);
    }
    status = 0;
    fits_close_file(fp, &status);
    return 0;
}

/* ================================================================
 * 10.  SUBCOMMAND 7: fit-dm-tt (coma-orthogonalized annular DM TT fit)
 * ============================================================= */

static int cmd_fit_dm_tt(int argc, char **argv)
{
    const char *in_path      = NULL;
    double      rmin         = 0.307;
    double      rmax         = 0.98;
    double      pup_diam_act = 0.0;
    double      mas_per_um   = (4.0e-6 / 7.95) * 206264806.24709636;

    for (int i = 0; i < argc; i++)
    {
        if (strcmp(argv[i], "--in") == 0 && i + 1 < argc) in_path = argv[++i];
        else if (strcmp(argv[i], "--rmin") == 0 && i + 1 < argc) rmin = atof(argv[++i]);
        else if (strcmp(argv[i], "--rmax") == 0 && i + 1 < argc) rmax = atof(argv[++i]);
        else if (strcmp(argv[i], "--pup-diam-act") == 0 && i + 1 < argc)
            pup_diam_act = atof(argv[++i]);
        else if (strcmp(argv[i], "--mas-per-um") == 0 && i + 1 < argc)
            mas_per_um = atof(argv[++i]);
        else
        {
            fprintf(stderr, "[cacao-calib-maskslave] Unknown fit-dm-tt option: %s\n", argv[i]);
            return 2;
        }
    }
    if (!in_path)
    {
        fprintf(stderr,
                "Usage: cacao-calib-maskslave fit-dm-tt --in <dm.fits> [--pup-diam-act 60] "
                "[--rmin 0.307 --rmax 0.98 --mas-per-um 103.7805]\n");
        return 2;
    }

    double *dm    = NULL;
    int     naxis = 0;
    long    na[4] = { 1, 1, 1, 1 };
    if (load_fits_f64(in_path, &dm, &naxis, na) != 0 || naxis != 2)
    {
        free(dm);
        return 1;
    }
    const int    nx  = (int) na[0];
    const int    ny  = (int) na[1];
    const double cx  = 0.5 * (double) (nx - 1);
    const double cy  = 0.5 * (double) (ny - 1);
    const double rad = (pup_diam_act > 1.0) ? (0.5 * pup_diam_act) : (0.5 * (double) (nx - 4));

    int     n_m = 0;
    double *ux  = (double *) malloc((size_t) nx * (size_t) ny * sizeof(double));
    double *uy  = (double *) malloc((size_t) nx * (size_t) ny * sizeof(double));
    double *rr  = (double *) malloc((size_t) nx * (size_t) ny * sizeof(double));
    double *rhs = (double *) malloc((size_t) nx * (size_t) ny * sizeof(double));
    for (int y = 0; y < ny; y++)
    {
        double yn = ((double) y - cy) / rad;
        for (int x = 0; x < nx; x++)
        {
            double xn = ((double) x - cx) / rad;
            double r  = hypot(xn, yn);
            if (r >= rmin && r <= rmax)
            {
                ux[n_m]  = xn;
                uy[n_m]  = yn;
                rr[n_m]  = r;
                rhs[n_m] = dm[(size_t) y * (size_t) nx + (size_t) x];
                n_m++;
            }
        }
    }
    free(dm);

    if (n_m < 6)
    {
        free(ux);
        free(uy);
        free(rr);
        free(rhs);
        printf("0.000000 0.000000 0.0000 0.0000\n");
        return 0;
    }

    double *Z = (double *) malloc((size_t) n_m * 5u * sizeof(double));
    for (int i = 0; i < n_m; i++)
    {
        double c3          = 3.0 * rr[i] * rr[i] - 2.0;
        Z[i + 0 * n_m]     = 1.0;
        Z[i + 1 * n_m]     = ux[i];
        Z[i + 2 * n_m]     = uy[i];
        Z[i + 3 * n_m]     = c3 * ux[i];
        Z[i + 4 * n_m]     = c3 * uy[i];
    }
    double     sv[5];
    lapack_int rank = 0;
    (void) LAPACKE_dgelsd(LAPACK_COL_MAJOR, (lapack_int) n_m, 5, 1, Z, (lapack_int) n_m, rhs,
                          (lapack_int) n_m, sv, 1e-12, &rank);
    double dx_um = rhs[1];
    double dy_um = rhs[2];
    printf("%.6f %.6f %.4f %.4f\n", dx_um, dy_um, dx_um * mas_per_um, dy_um * mas_per_um);

    free(Z);
    free(ux);
    free(uy);
    free(rr);
    free(rhs);
    return 0;
}

/* ================================================================
 * 11.  SUBCOMMAND 8: build-tt-proj (coma- & island-orth DM/modal TT projector)
 * ============================================================= */

static int compute_pinv_colmajor(int m, int n, const double *A_cm, double *pinv_rm)
{
    /* Compute exact pseudoinverse pinv(A) [n x m, row-major] via SVD (LAPACKE_dgesdd). */
    const int mn = (m < n) ? m : n;
    double   *Ac = (double *) malloc((size_t) m * (size_t) n * sizeof(double));
    double   *sv = (double *) calloc((size_t) mn, sizeof(double));
    double   *U  = (double *) calloc((size_t) m * (size_t) mn, sizeof(double));
    double   *Vt = (double *) calloc((size_t) mn * (size_t) n, sizeof(double));
    memcpy(Ac, A_cm, (size_t) m * (size_t) n * sizeof(double));

    lapack_int info = LAPACKE_dgesdd(LAPACK_COL_MAJOR, 'S', (lapack_int) m, (lapack_int) n, Ac,
                                     (lapack_int) m, sv, U, (lapack_int) m, Vt, (lapack_int) mn);
    free(Ac);
    if (info != 0)
    {
        free(sv);
        free(U);
        free(Vt);
        return -1;
    }

    double thr = (sv[0] > 0.0) ? (1e-12 * sv[0]) : 0.0;
    /* Scale rows of Vt by 1/sv[k] -> V_s [mn x n, col-major], then pinv = V_s^T @ U^T */
    for (int j = 0; j < n; j++)
    {
        for (int k = 0; k < mn; k++)
        {
            double invs = (sv[k] > thr) ? (1.0 / sv[k]) : 0.0;
            Vt[(size_t) k + (size_t) j * (size_t) mn] *= invs;
        }
    }
    /* pinv_rm [n x m, row-major]: (row r, col i) = sum_k Vt[k, r] * U[i, k] */
    cblas_dgemm(CblasColMajor, CblasNoTrans, CblasNoTrans, m, n, mn, 1.0, U, m, Vt, mn, 0.0,
                pinv_rm, m);
    /* Note: CblasColMajor (m x n) output IS identical to CblasRowMajor (n x m)! */
    free(sv);
    free(U);
    free(Vt);
    return 0;
}

static int cmd_build_tt_proj(int argc, char **argv)
{
    int         dmx          = 50;
    int         dmy          = 50;
    double      pup_diam_act = 46.0;
    double      rmin         = 0.307;
    double      rmax         = 0.98;
    const char *pup_path     = NULL;
    double      dm_diam      = 0.9986413;
    const char *cm_dm_path   = NULL;
    const char *cm_wfs_path  = NULL;
    const char *out_path     = NULL;

    for (int i = 0; i < argc; i++)
    {
        if (strcmp(argv[i], "--dmx") == 0 && i + 1 < argc) dmx = atoi(argv[++i]);
        else if (strcmp(argv[i], "--dmy") == 0 && i + 1 < argc) dmy = atoi(argv[++i]);
        else if (strcmp(argv[i], "--pup-diam-act") == 0 && i + 1 < argc)
            pup_diam_act = atof(argv[++i]);
        else if (strcmp(argv[i], "--rmin") == 0 && i + 1 < argc) rmin = atof(argv[++i]);
        else if (strcmp(argv[i], "--rmax") == 0 && i + 1 < argc) rmax = atof(argv[++i]);
        else if (strcmp(argv[i], "--pup") == 0 && i + 1 < argc) pup_path = argv[++i];
        else if (strcmp(argv[i], "--dm-diam") == 0 && i + 1 < argc) dm_diam = atof(argv[++i]);
        else if (strcmp(argv[i], "--cm-dm") == 0 && i + 1 < argc) cm_dm_path = argv[++i];
        else if (strcmp(argv[i], "--cm-wfs") == 0 && i + 1 < argc) cm_wfs_path = argv[++i];
        else if (strcmp(argv[i], "--out") == 0 && i + 1 < argc) out_path = argv[++i];
        else
        {
            fprintf(stderr, "[cacao-calib-maskslave] Unknown build-tt-proj option: %s\n", argv[i]);
            return 2;
        }
    }
    if (!out_path || dmx < 4 || dmy < 4 || pup_diam_act <= 0.0)
    {
        fprintf(stderr,
                "Usage: cacao-calib-maskslave build-tt-proj --dmx <nx> --dmy <ny> "
                "--pup-diam-act <D> [--pup <fits> --dm-diam <f>] [--cm-dm <fits> --cm-wfs <fits>] "
                "--out <M.fits>\n");
        return 2;
    }

    const size_t nact = (size_t) dmx * (size_t) dmy;
    const double cx   = 0.5 * (double) (dmx - 1);
    const double cy   = 0.5 * (double) (dmy - 1);
    const double rad  = 0.5 * pup_diam_act;

    uint8_t *mask = (uint8_t *) calloc(nact, 1);
    int     *midx = (int *) malloc(nact * sizeof(int));
    double  *ux   = (double *) malloc(nact * sizeof(double));
    double  *uy   = (double *) malloc(nact * sizeof(double));
    double  *rr   = (double *) malloc(nact * sizeof(double));
    int      n_m  = 0;
    for (int y = 0; y < dmy; y++)
    {
        double yn = ((double) y - cy) / rad;
        for (int x = 0; x < dmx; x++)
        {
            double xn = ((double) x - cx) / rad;
            double r  = hypot(xn, yn);
            size_t id = (size_t) y * (size_t) dmx + (size_t) x;
            if (r >= rmin && r <= rmax)
            {
                mask[id]  = 1u;
                midx[n_m] = (int) id;
                ux[n_m]   = xn;
                uy[n_m]   = yn;
                rr[n_m]   = r;
                n_m++;
            }
        }
    }
    if (n_m < 8)
    {
        free(mask);
        free(midx);
        free(ux);
        free(uy);
        free(rr);
        fprintf(stderr, "[cacao-calib-maskslave] build-tt-proj: too few mask actuators (%d)\n", n_m);
        return 1;
    }

    if (!cm_dm_path || cm_dm_path[0] == '\0')
    {
        /* Mode A: Direct DM-command projector (2 x nact), coma- & island-piston-orthogonalized */
        int    *dm_isl  = (int *) calloc(nact, sizeof(int));
        double *pup_act = (double *) calloc(nact, sizeof(double));
        int     n_isl   = 0;
        (void) map_pup_islands_to_dm(mask, dmx, dmy, pup_path, dm_diam, dm_isl, pup_act, &n_isl);
        if (n_isl > 12) n_isl = 12;

        int     n_ic  = (n_isl >= 2) ? n_isl : 1;
        int     n_col = n_ic + 4;
        double *Z     = (double *) calloc((size_t) n_m * (size_t) n_col, sizeof(double));
        for (int i = 0; i < n_m; i++)
        {
            if (n_isl >= 2)
            {
                int k = dm_isl[midx[i]];
                if (k >= 1 && k <= n_ic) Z[(size_t) i + (size_t) (k - 1) * (size_t) n_m] = 1.0;
            }
            else
            {
                Z[(size_t) i + 0] = 1.0;
            }
            double c3                                       = 3.0 * rr[i] * rr[i] - 2.0;
            Z[(size_t) i + (size_t) (n_ic + 0) * (size_t) n_m] = ux[i];
            Z[(size_t) i + (size_t) (n_ic + 1) * (size_t) n_m] = uy[i];
            Z[(size_t) i + (size_t) (n_ic + 2) * (size_t) n_m] = c3 * ux[i];
            Z[(size_t) i + (size_t) (n_ic + 3) * (size_t) n_m] = c3 * uy[i];
        }
        double *pinvZ = (double *) calloc((size_t) n_col * (size_t) n_m, sizeof(double));
        int     rc    = compute_pinv_colmajor(n_m, n_col, Z, pinvZ);
        free(Z);
        free(dm_isl);
        free(pup_act);
        if (rc != 0)
        {
            free(pinvZ);
            free(mask);
            free(midx);
            free(ux);
            free(uy);
            free(rr);
            return 1;
        }
        /* MILK FITS convention: NAXIS1=2, NAXIS2=nact so M @ vec(dm) = (2,) */
        float *outf = (float *) calloc(2u * nact, sizeof(float));
        const double *px_row = pinvZ + (size_t) (n_ic + 0) * (size_t) n_m;
        const double *py_row = pinvZ + (size_t) (n_ic + 1) * (size_t) n_m;
        for (int i = 0; i < n_m; i++)
        {
            outf[2u * (size_t) midx[i] + 0u] = (float) px_row[i];
            outf[2u * (size_t) midx[i] + 1u] = (float) py_row[i];
        }
        long na_out[4] = { 2, (long) nact, 1, 1 };
        rc             = save_fits_f32_with_hdr(out_path, outf, 2, na_out, NULL, 0);
        free(outf);
        free(pinvZ);
        free(mask);
        free(midx);
        free(ux);
        free(uy);
        free(rr);
        return (rc == 0) ? 0 : 1;
    }

    /* Mode B: Modal TT projector (2 x n_modes) with optional CMmodesWFS conditioning filter */
    double *Z5 = (double *) malloc((size_t) n_m * 5u * sizeof(double));
    for (int i = 0; i < n_m; i++)
    {
        double c3            = 3.0 * rr[i] * rr[i] - 2.0;
        Z5[i + 0 * n_m]      = 1.0;
        Z5[i + 1 * n_m]      = ux[i];
        Z5[i + 2 * n_m]      = uy[i];
        Z5[i + 3 * n_m]      = c3 * ux[i];
        Z5[i + 4 * n_m]      = c3 * uy[i];
    }
    double *pinv5 = (double *) calloc(5u * (size_t) n_m, sizeof(double));
    if (compute_pinv_colmajor(n_m, 5, Z5, pinv5) != 0)
    {
        free(Z5);
        free(pinv5);
        free(mask);
        free(midx);
        free(ux);
        free(uy);
        free(rr);
        return 1;
    }
    free(Z5);

    double *cm_dm = NULL;
    int     na_d  = 0;
    long    ax_d[4] = { 1, 1, 1, 1 };
    int     n_modes = 14;
    if (load_fits_f64(cm_dm_path, &cm_dm, &na_d, ax_d) == 0 && na_d == 3 &&
        (size_t) ax_d[0] * (size_t) ax_d[1] == nact)
    {
        n_modes = (int) ax_d[2];
    }
    else
    {
        free(cm_dm);
        cm_dm = NULL;
    }

    float *outf = (float *) calloc(2u * (size_t) n_modes, sizeof(float));
    if (cm_dm != NULL)
    {
        double  *tx_m   = (double *) calloc((size_t) n_modes, sizeof(double));
        double  *ty_m   = (double *) calloc((size_t) n_modes, sizeof(double));
        double  *dm_rms = (double *) calloc((size_t) n_modes, sizeof(double));
        uint8_t *keep   = (uint8_t *) malloc((size_t) n_modes);
        memset(keep, 1, (size_t) n_modes);

        const double *px_row = pinv5 + (size_t) n_m;
        const double *py_row = pinv5 + 2u * (size_t) n_m;
        double        max_tt = 0.0;
        for (int k = 0; k < n_modes; k++)
        {
            const double *mk = cm_dm + (size_t) k * nact;
            double        sx = 0.0, sy = 0.0, s2 = 0.0;
            for (int i = 0; i < n_m; i++)
            {
                double v = mk[midx[i]];
                sx += px_row[i] * v;
                sy += py_row[i] * v;
                s2 += v * v;
            }
            tx_m[k]   = sx;
            ty_m[k]   = sy;
            dm_rms[k] = sqrt(s2 / (double) n_m) + 1e-12;
            double tm = hypot(sx, sy);
            if (tm > max_tt) max_tt = tm;
        }
        if (cm_wfs_path && cm_wfs_path[0] != '\0')
        {
            struct stat st;
            if (stat(cm_wfs_path, &st) == 0)
            {
                double *cm_w = NULL;
                int     na_w = 0;
                long    ax_w[4] = { 1, 1, 1, 1 };
                if (load_fits_f64(cm_wfs_path, &cm_w, &na_w, ax_w) == 0 && na_w == 3 &&
                    (int) ax_w[2] == n_modes)
                {
                    size_t  npix_w  = (size_t) ax_w[0] * (size_t) ax_w[1];
                    double *sigma   = (double *) calloc((size_t) n_modes, sizeof(double));
                    double  sig_ref = 0.0;
                    int     any_sel = 0;
                    for (int k = 0; k < n_modes; k++)
                    {
                        const double *wk = cm_w + (size_t) k * npix_w;
                        double        w2 = 0.0;
                        for (size_t p = 0; p < npix_w; p++) w2 += wk[p] * wk[p];
                        sigma[k] = sqrt(w2) / dm_rms[k];
                        if (hypot(tx_m[k], ty_m[k]) > 0.25 * (max_tt + 1e-12))
                        {
                            any_sel = 1;
                            if (sigma[k] > sig_ref) sig_ref = sigma[k];
                        }
                    }
                    if (any_sel)
                    {
                        int any_kept = 0;
                        for (int k = 0; k < n_modes; k++)
                        {
                            keep[k] = (sigma[k] >= 0.65 * sig_ref) ? 1u : 0u;
                            if (keep[k] && hypot(tx_m[k], ty_m[k]) > 0.25 * (max_tt + 1e-12))
                            {
                                any_kept = 1;
                            }
                        }
                        if (!any_kept) memset(keep, 1, (size_t) n_modes);
                    }
                    free(sigma);
                }
                free(cm_w);
            }
        }
        for (int k = 0; k < n_modes; k++)
        {
            outf[2 * k + 0] = keep[k] ? (float) tx_m[k] : 0.0f;
            outf[2 * k + 1] = keep[k] ? (float) ty_m[k] : 0.0f;
        }
        free(tx_m);
        free(ty_m);
        free(dm_rms);
        free(keep);
        free(cm_dm);
    }

    long na_out[4] = { 2, (long) n_modes, 1, 1 };
    int  rc        = save_fits_f32_with_hdr(out_path, outf, 2, na_out, NULL, 0);
    free(outf);
    free(pinv5);
    free(mask);
    free(midx);
    free(ux);
    free(uy);
    free(rr);
    return (rc == 0) ? 0 : 1;
}

/* ================================================================
 * 12.  SUBCOMMAND 9: fits-concat (telemetry cube concat + stats/CSV)
 * ============================================================= */

typedef struct
{
    int    step;
    double v[6];
} vistt_row_t;

static int cmp_vistt_row(const void *a, const void *b)
{
    int sa = ((const vistt_row_t *) a)->step;
    int sb = ((const vistt_row_t *) b)->step;
    return (sa > sb) - (sa < sb);
}

static int read_txt_timestamps(const char *fits_path, double **ts_out, long long **cnt_out, int *n_out)
{
    *ts_out  = NULL;
    *cnt_out = NULL;
    *n_out   = 0;
    size_t len = strlen(fits_path);
    if (len < 6 || strcmp(fits_path + len - 5, ".fits") != 0) return -1;
    char *tp = (char *) malloc(len + 1);
    memcpy(tp, fits_path, len - 5);
    strcpy(tp + len - 5, ".txt");
    FILE *fp = fopen(tp, "r");
    free(tp);
    if (!fp) return -1;

    int        cap = 256, n = 0;
    double    *ts  = (double *) malloc((size_t) cap * sizeof(double));
    long long *cnt = (long long *) malloc((size_t) cap * sizeof(long long));
    char       line[512];
    while (fgets(line, sizeof(line), fp) != NULL)
    {
        char *p = line;
        while (*p && isspace((unsigned char) *p)) p++;
        if (*p == '\0' || *p == '#') continue;
        char      c0[64], c1[64], c2[64], c4[64];
        double    tval = 0.0;
        long long cval = 0;
        if (sscanf(p, "%63s %63s %63s %lf %63s %lld", c0, c1, c2, &tval, c4, &cval) == 6)
        {
            if (n >= cap)
            {
                cap *= 2;
                ts  = (double *) realloc(ts, (size_t) cap * sizeof(double));
                cnt = (long long *) realloc(cnt, (size_t) cap * sizeof(long long));
            }
            ts[n]  = tval;
            cnt[n] = cval;
            n++;
        }
    }
    fclose(fp);
    *ts_out  = ts;
    *cnt_out = cnt;
    *n_out   = n;
    return 0;
}

static int cmd_fits_concat(int argc, char **argv)
{
    const char *dir_path   = NULL;
    const char *prefix     = NULL;
    const char *out_path   = NULL;
    const char *stats_json = NULL;
    const char *csv_vistt  = NULL;
    int         digits_only = 0;
    int         row0_only   = 0;
    int         tail_n      = 0;
    int         max_cols    = 0;
    int         has_window  = 0;
    double      t0 = 0.0, t1 = 0.0, phys_time = 0.0;
    int         sci_start = 0;
    double      period_s  = 1.0;

    for (int i = 0; i < argc; i++)
    {
        if (strcmp(argv[i], "--dir") == 0 && i + 1 < argc) dir_path = argv[++i];
        else if (strcmp(argv[i], "--prefix") == 0 && i + 1 < argc) prefix = argv[++i];
        else if (strcmp(argv[i], "--out") == 0 && i + 1 < argc) out_path = argv[++i];
        else if (strcmp(argv[i], "--stats-json") == 0 && i + 1 < argc) stats_json = argv[++i];
        else if (strcmp(argv[i], "--csv-vistt") == 0 && i + 1 < argc) csv_vistt = argv[++i];
        else if (strcmp(argv[i], "--digits-only") == 0) digits_only = 1;
        else if (strcmp(argv[i], "--row0-only") == 0) row0_only = 1;
        else if (strcmp(argv[i], "--tail") == 0 && i + 1 < argc) tail_n = atoi(argv[++i]);
        else if (strcmp(argv[i], "--max-cols") == 0 && i + 1 < argc) max_cols = atoi(argv[++i]);
        else if (strcmp(argv[i], "--t0") == 0 && i + 1 < argc) { t0 = atof(argv[++i]); has_window = 1; }
        else if (strcmp(argv[i], "--t1") == 0 && i + 1 < argc) { t1 = atof(argv[++i]); has_window = 1; }
        else if (strcmp(argv[i], "--phys-time") == 0 && i + 1 < argc) phys_time = atof(argv[++i]);
        else if (strcmp(argv[i], "--sci-start") == 0 && i + 1 < argc)
            sci_start = (int) lrint(atof(argv[++i]));
        else if (strcmp(argv[i], "--period") == 0 && i + 1 < argc) period_s = atof(argv[++i]);
        else
        {
            fprintf(stderr, "[cacao-calib-maskslave] Unknown fits-concat option: %s\n", argv[i]);
            return 2;
        }
    }
    if (!dir_path || !prefix)
    {
        fprintf(stderr,
                "Usage: cacao-calib-maskslave fits-concat --dir <dir> --prefix <pfx> "
                "[--digits-only --row0-only --tail N --max-cols M --out <fits> "
                "--t0 f --t1 f --phys-time f --stats-json <json> "
                "--csv-vistt <csv> --sci-start n --period f]\n");
        return 2;
    }

    char pattern[2048];
    snprintf(pattern, sizeof(pattern), "%s/%s%s*.fits", dir_path, prefix,
             digits_only ? "[0-9]" : "");
    glob_t g;
    memset(&g, 0, sizeof(g));
    if (glob(pattern, 0, NULL, &g) != 0 || g.gl_pathc == 0)
    {
        globfree(&g);
        printf("0\n");
        return 0;
    }

    size_t     n_cols  = 0;
    size_t     n_rows  = 0;
    size_t     cap_r   = 0;
    float     *cube    = NULL;
    double    *ts_all  = NULL;
    long long *cnt_all = NULL;
    size_t     ts_len  = 0;
    int        ts_ok   = 1;
    int        cnt_ok  = 1;

    for (size_t fi = 0; fi < g.gl_pathc; fi++)
    {
        fitsfile *fp     = NULL;
        int       status = 0;
        if (fits_open_file(&fp, g.gl_pathv[fi], READONLY, &status) != 0) continue;
        int  naxis    = 0;
        long naxes[4] = { 1, 1, 1, 1 };
        fits_get_img_dim(fp, &naxis, &status);
        fits_get_img_size(fp, 4, naxes, &status);
        if (status != 0 || naxis < 1 || naxis > 3)
        {
            status = 0;
            fits_close_file(fp, &status);
            continue;
        }
        size_t f_rows = 0, f_cols = 0, f_stride = 0;
        if (naxis == 1)
        {
            f_rows   = 1;
            f_cols   = (size_t) naxes[0];
            f_stride = f_cols;
        }
        else if (naxis == 2)
        {
            f_rows   = (size_t) naxes[1];
            f_cols   = (size_t) naxes[0];
            f_stride = f_cols;
        }
        else
        {
            f_rows = (size_t) naxes[2];
            if (row0_only && naxes[1] >= 1)
            {
                f_cols   = (size_t) naxes[0];
                f_stride = (size_t) naxes[0] * (size_t) naxes[1];
            }
            else
            {
                f_cols   = (size_t) naxes[0] * (size_t) naxes[1];
                f_stride = f_cols;
            }
        }
        if (f_rows == 0 || f_cols == 0)
        {
            fits_close_file(fp, &status);
            continue;
        }
        if (n_cols == 0) n_cols = f_cols;
        if (f_cols != n_cols)
        {
            fits_close_file(fp, &status);
            continue;
        }

        size_t ne  = f_rows * f_stride;
        float *buf = (float *) malloc(ne * sizeof(float));
        long   fpix[4] = { 1, 1, 1, 1 };
        int    anynul  = 0;
        fits_read_pix(fp, TFLOAT, fpix, (LONGLONG) ne, NULL, buf, &anynul, &status);
        fits_close_file(fp, &status);
        if (status != 0)
        {
            free(buf);
            continue;
        }

        if (n_rows + f_rows > cap_r)
        {
            size_t nc = (cap_r > 0) ? (2u * cap_r) : 1024u;
            while (nc < n_rows + f_rows) nc *= 2u;
            cube = (float *) realloc(cube, nc * n_cols * sizeof(float));
            if (has_window)
            {
                ts_all  = (double *) realloc(ts_all, nc * sizeof(double));
                cnt_all = (long long *) realloc(cnt_all, nc * sizeof(long long));
            }
            cap_r = nc;
        }
        if (f_stride == f_cols)
        {
            memcpy(cube + n_rows * n_cols, buf, f_rows * n_cols * sizeof(float));
        }
        else
        {
            for (size_t r = 0; r < f_rows; r++)
            {
                memcpy(cube + (n_rows + r) * n_cols, buf + r * f_stride, n_cols * sizeof(float));
            }
        }
        free(buf);

        if (has_window)
        {
            double    *tf  = NULL;
            long long *cf  = NULL;
            int        tnf = 0;
            if (read_txt_timestamps(g.gl_pathv[fi], &tf, &cf, &tnf) == 0 && (size_t) tnf == f_rows)
            {
                memcpy(ts_all + ts_len, tf, f_rows * sizeof(double));
                memcpy(cnt_all + ts_len, cf, f_rows * sizeof(long long));
                ts_len += f_rows;
            }
            else
            {
                ts_ok  = 0;
                cnt_ok = 0;
            }
            free(tf);
            free(cf);
        }
        n_rows += f_rows;
    }
    globfree(&g);

    if (n_rows == 0 || n_cols == 0)
    {
        free(cube);
        free(ts_all);
        free(cnt_all);
        printf("0\n");
        return 0;
    }

    /* Optional timestamp window filtering [t0 - 0.25, t1 + 1.5] */
    if (has_window && ts_ok && ts_len == n_rows && n_rows >= 2)
    {
        size_t keep_n = 0;
        for (size_t r = 0; r < n_rows; r++)
        {
            if (ts_all[r] >= t0 - 0.25 && ts_all[r] <= t1 + 1.5) keep_n++;
        }
        if (keep_n >= 2)
        {
            size_t dst = 0;
            for (size_t r = 0; r < n_rows; r++)
            {
                if (ts_all[r] >= t0 - 0.25 && ts_all[r] <= t1 + 1.5)
                {
                    if (dst != r)
                    {
                        memmove(cube + dst * n_cols, cube + r * n_cols, n_cols * sizeof(float));
                        ts_all[dst]  = ts_all[r];
                        cnt_all[dst] = cnt_all[r];
                    }
                    dst++;
                }
            }
            n_rows = dst;
            ts_len = dst;
        }
    }

    /* Optional tail slicing and column cap */
    size_t row_off  = (tail_n > 0 && n_rows > (size_t) tail_n) ? (n_rows - (size_t) tail_n) : 0u;
    size_t out_rows = n_rows - row_off;
    size_t out_cols = (max_cols > 0 && n_cols > (size_t) max_cols) ? (size_t) max_cols : n_cols;

    float *out_buf = cube + row_off * n_cols;
    float *packed  = NULL;
    if (out_cols < n_cols)
    {
        packed = (float *) malloc(out_rows * out_cols * sizeof(float));
        for (size_t r = 0; r < out_rows; r++)
        {
            memcpy(packed + r * out_cols, out_buf + r * n_cols, out_cols * sizeof(float));
        }
        out_buf = packed;
    }

    int rc = 0;
    if (out_path && out_path[0] != '\0')
    {
        long na_out[4] = { (long) out_cols, (long) out_rows, 1, 1 };
        rc             = save_fits_f32_with_hdr(out_path, out_buf, 2, na_out, NULL, 0);
    }

    if (stats_json && stats_json[0] != '\0')
    {
        size_t  n_all = out_rows * out_cols;
        size_t  lo_c  = (out_cols < 20u) ? out_cols : 20u;
        double *v_all = (double *) malloc(n_all * sizeof(double));
        double *v_lo  = (double *) malloc(out_rows * lo_c * sizeof(double));
        double *v_hi  = (out_cols > 20u)
                            ? (double *) malloc(out_rows * (out_cols - 20u) * sizeof(double))
                            : NULL;
        int     na_f = 0, nlo_f = 0, nhi_f = 0;
        for (size_t r = 0; r < out_rows; r++)
        {
            const float *row = out_buf + r * out_cols;
            for (size_t c = 0; c < out_cols; c++)
            {
                double v = (double) row[c];
                if (!isfinite(v)) continue;
                v_all[na_f++] = v;
                if (c < 20u) v_lo[nlo_f++] = v;
                else if (v_hi) v_hi[nhi_f++] = v;
            }
        }
        double med_all = percentile_linear(v_all, na_f, 50.0);
        double p10     = percentile_linear(v_all, na_f, 10.0);
        double p90     = percentile_linear(v_all, na_f, 90.0);
        double med_lo  = percentile_linear(v_lo, nlo_f, 50.0);
        double med_hi  = (nhi_f > 0) ? percentile_linear(v_hi, nhi_f, 50.0) : 0.0;
        free(v_all);
        free(v_lo);
        free(v_hi);

        FILE *jfp = fopen(stats_json, "w");
        if (jfp)
        {
            fprintf(jfp,
                    "{\n"
                    "  \"n_frames\": %zu,\n"
                    "  \"n_modes\": %zu,\n"
                    "  \"med_all\": %.9g,\n"
                    "  \"med_lo\": %.9g,\n"
                    "  \"med_hi\": %.9g,\n"
                    "  \"p10\": %.9g,\n"
                    "  \"p90\": %.9g,\n"
                    "  \"t_phys_s\": [",
                    out_rows, out_cols, med_all, med_lo, med_hi, p10, p90);
            int use_cnt = (has_window && cnt_ok && ts_len == n_rows && out_rows >= 2 &&
                           cnt_all[row_off + out_rows - 1] > cnt_all[row_off]);
            double c0   = use_cnt ? (double) cnt_all[row_off] : 0.0;
            double dc   = use_cnt ? (double) (cnt_all[row_off + out_rows - 1] - cnt_all[row_off] + 1)
                                  : (double) out_rows;
            for (size_t r = 0; r < out_rows; r++)
            {
                double tr = use_cnt ? ((((double) cnt_all[row_off + r] - c0 + 0.5) / dc) * phys_time)
                                    : ((((double) r + 0.5) / (double) out_rows) * phys_time);
                fprintf(jfp, "%s%.4f", (r > 0) ? ", " : "", tr);
            }
            fprintf(jfp, "]\n}\n");
            fclose(jfp);
        }
    }

    if (csv_vistt && csv_vistt[0] != '\0' && out_cols >= 7u)
    {
        vistt_row_t *rows = (vistt_row_t *) malloc(out_rows * sizeof(vistt_row_t));
        size_t       nr   = 0;
        for (size_t r = 0; r < out_rows; r++)
        {
            const float *p = out_buf + r * out_cols;
            if (p[0] > 0.5f)
            {
                rows[nr].step = (int) lrint((double) p[0]);
                for (int k = 0; k < 6; k++) rows[nr].v[k] = (double) p[k + 1];
                nr++;
            }
        }
        qsort(rows, nr, sizeof(vistt_row_t), cmp_vistt_row);
        if (nr > 0)
        {
            FILE *cfp = fopen(csv_vistt, "w");
            if (cfp)
            {
                fprintf(cfp,
                        "step,phase,t_offload_s,t_science_s,"
                        "mean_dm2_tt_x_mas,mean_dm2_tt_y_mas,"
                        "ttm_cmd_x_mas,ttm_cmd_y_mas,step_dx_mas,step_dy_mas\n");
                for (size_t i = 0; i < nr; i++)
                {
                    int         st    = rows[i].step;
                    const char *phase = (st > sci_start) ? "science"
                                                         : ((st <= 5) ? "settle" : "warmup");
                    fprintf(cfp, "%d,%s,%.3f,%.3f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n", st, phase,
                            (double) st * period_s, (double) (st - sci_start) * period_s,
                            rows[i].v[0], rows[i].v[1], rows[i].v[2], rows[i].v[3], rows[i].v[4],
                            rows[i].v[5]);
                }
                fclose(cfp);
            }
        }
        free(rows);
    }

    printf("%zu\n", out_rows);
    free(packed);
    free(cube);
    free(ts_all);
    free(cnt_all);
    return (rc == 0) ? 0 : 1;
}

/* ================================================================
 * 13.  SUBCOMMAND 10: mwhite-profile (modalwhite FITS -> profile JSON)
 * ============================================================= */

static int cmd_mwhite_profile(int argc, char **argv)
{
    const char *acf_path   = NULL;
    const char *tcorr_path = NULL;
    const char *lagd_path  = NULL;
    const char *pred_path  = NULL;
    const char *out_path   = NULL;
    int         n_samp     = 0;
    int         causal_lag = 3;
    int         blk        = 128;

    for (int i = 0; i < argc; i++)
    {
        if (strcmp(argv[i], "--acf") == 0 && i + 1 < argc) acf_path = argv[++i];
        else if (strcmp(argv[i], "--tcorr") == 0 && i + 1 < argc) tcorr_path = argv[++i];
        else if (strcmp(argv[i], "--lagd") == 0 && i + 1 < argc) lagd_path = argv[++i];
        else if (strcmp(argv[i], "--pred") == 0 && i + 1 < argc) pred_path = argv[++i];
        else if (strcmp(argv[i], "--n-samp") == 0 && i + 1 < argc)
            n_samp = (int) lrint(atof(argv[++i]));
        else if (strcmp(argv[i], "--causal-lag") == 0 && i + 1 < argc)
            causal_lag = (int) lrint(atof(argv[++i]));
        else if (strcmp(argv[i], "--blocksize") == 0 && i + 1 < argc)
            blk = (int) lrint(atof(argv[++i]));
        else if (strcmp(argv[i], "--out") == 0 && i + 1 < argc) out_path = argv[++i];
        else
        {
            fprintf(stderr, "[cacao-calib-maskslave] Unknown mwhite-profile option: %s\n", argv[i]);
            return 2;
        }
    }
    if (!acf_path || !tcorr_path || !out_path)
    {
        fprintf(stderr,
                "Usage: cacao-calib-maskslave mwhite-profile --acf <fits> --tcorr <fits> "
                "[--lagd <fits> --pred <fits>] --n-samp N --causal-lag D --blocksize B "
                "--out <json>\n");
        return 2;
    }

    double *acf = NULL, *q = NULL, *rhod = NULL, *pred = NULL;
    int     na_a = 0, na_q = 0, na_r = 0, na_p = 0;
    long    ax_a[4] = { 1, 1, 1, 1 }, ax_q[4] = { 1, 1, 1, 1 };
    long    ax_r[4] = { 1, 1, 1, 1 }, ax_p[4] = { 1, 1, 1, 1 };
    if (load_fits_f64(acf_path, &acf, &na_a, ax_a) != 0 ||
        load_fits_f64(tcorr_path, &q, &na_q, ax_q) != 0)
    {
        free(acf);
        free(q);
        return 1;
    }
    if (lagd_path && lagd_path[0] != '\0')
    {
        struct stat st;
        if (stat(lagd_path, &st) == 0) (void) load_fits_f64(lagd_path, &rhod, &na_r, ax_r);
    }
    if (pred_path && pred_path[0] != '\0')
    {
        struct stat st;
        if (stat(pred_path, &st) == 0) (void) load_fits_f64(pred_path, &pred, &na_p, ax_p);
    }

    int m_cnt = 1;
    for (int i = 0; i < na_q; i++) m_cnt *= (int) ax_q[i];
    int acf_lag_fast = 0;
    if (na_a == 2 && ax_a[0] == 64 && ax_a[1] == m_cnt) acf_lag_fast = 1;
    else if (na_a == 2 && ax_a[0] == m_cnt && ax_a[1] == 64) acf_lag_fast = 0;
    else
    {
        free(acf);
        free(q);
        free(rhod);
        free(pred);
        return 1;
    }

    int b0 = (blk > 2) ? blk : 2;
    if (b0 > m_cnt) b0 = m_cnt;
    const int max_lag = 20;
    double    rho_signed[20], rho_rms[20];
    for (int l = 1; l <= max_lag; l++)
    {
        double s = 0.0, s2 = 0.0;
        for (int m = 0; m < b0; m++)
        {
            double v = acf_lag_fast ? acf[(size_t) m * 64u + (size_t) l]
                                    : acf[(size_t) l * (size_t) m_cnt + (size_t) m];
            s += v;
            s2 += v * v;
        }
        rho_signed[l - 1] = s / (double) b0;
        rho_rms[l - 1]    = sqrt(s2 / (double) b0);
    }
    double v_sum = 0.0;
    int    clag  = (causal_lag > 1) ? causal_lag : 1;
    if (clag > 63) clag = 63;
    for (int m = 0; m < b0; m++)
    {
        double s2 = 0.0;
        for (int l = 1; l < clag; l++)
        {
            double v = acf_lag_fast ? acf[(size_t) m * 64u + (size_t) l]
                                    : acf[(size_t) l * (size_t) m_cnt + (size_t) m];
            s2 += v * v;
        }
        v_sum += 1.0 + 2.0 * s2;
    }
    double v_b0_mean = v_sum / (double) b0;

    FILE *fp = fopen(out_path, "w");
    if (!fp)
    {
        free(acf);
        free(q);
        free(rhod);
        free(pred);
        return 1;
    }
    fprintf(fp,
            "{\"n_samples\": %d, \"n_modes\": %d, \"blocksize\": %d, \"causal_lag\": %d, "
            "\"lags\": [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20], "
            "\"rho_b0_signed\": [",
            n_samp, m_cnt, b0, causal_lag);
    for (int i = 0; i < max_lag; i++) fprintf(fp, "%s%.8g", i ? ", " : "", rho_signed[i]);
    fprintf(fp, "], \"rho_b0_rms\": [");
    for (int i = 0; i < max_lag; i++) fprintf(fp, "%s%.8g", i ? ", " : "", rho_rms[i]);
    fprintf(fp, "], \"v_b0_mean\": %.8g, \"tcorr_mode\": [", v_b0_mean);
    for (int m = 0; m < m_cnt; m++) fprintf(fp, "%s%.8g", m ? ", " : "", q[m]);
    fprintf(fp, "], \"acf_lagd_mode\": [");
    for (int m = 0; m < m_cnt; m++)
    {
        double v = rhod ? rhod[m]
                        : (acf_lag_fast ? acf[(size_t) m * 64u + (size_t) clag]
                                        : acf[(size_t) clag * (size_t) m_cnt + (size_t) m]);
        fprintf(fp, "%s%.8g", m ? ", " : "", v);
    }
    fprintf(fp, "], \"pred_mode_nm\": [");
    for (int m = 0; m < m_cnt; m++)
    {
        double v = pred ? (1000.0 * pred[m]) : 0.0;
        fprintf(fp, "%s%.8g", m ? ", " : "", v);
    }
    fprintf(fp, "]}\n");
    fclose(fp);

    free(acf);
    free(q);
    free(rhod);
    free(pred);
    return 0;
}

/* ================================================================
 * 14.  MAIN DISPATCH
 * ============================================================= */

static void print_usage(void)
{
    printf("Usage: cacao-calib-maskslave <subcommand> [options...]\n\n"
           "Subcommands:\n"
           "  dilate-wfsmask     CO-cavity, inward, or full Euclidean disk dilation of 2D WFS mask\n"
           "  trim-spider-mask   Trim opaque/low-sensitivity spider-bridging DM actuators\n"
           "  harmonic-slave-dm  Banded SPD Cholesky harmonic slaving of 3D DM mode cubes\n"
           "  scale-zpo-tt       BLAS dgemm tip/tilt scaling on 3D zonal RM zrespC\n"
           "  align-kernel       Fractional-lag shift of 1D/2D/3D DM impulse-response kernel\n"
           "  fits-key           Read a FITS primary header keyword value\n"
           "  fit-dm-tt          Coma-orthogonalized annular tip/tilt fit on a 2D DM surface\n"
           "  build-tt-proj      Build coma- & island-piston-orth DM or modal TT projector FITS\n"
           "  fits-concat        Concatenate FITS telemetry cubes (+ optional window/stats/CSV)\n"
           "  mwhite-profile     Export modalwhite diagnostic FITS arrays to profile JSON\n");
}

int main(int argc, char **argv)
{
    if (argc < 2)
    {
        print_usage();
        return 2;
    }
    if (strcmp(argv[1], "-h1") == 0 || strcmp(argv[1], "--help-oneline") == 0)
    {
        printf("pure-C PyWFS mask dilation, harmonic DM slaving, TT projectors, and FITS telemetry utils\n");
        return 0;
    }
    if (strcmp(argv[1], "-h2") == 0 || strcmp(argv[1], "--help-description") == 0)
    {
        printf("High-performance C17/LAPACKE/CFITSIO calibration & telemetry utility replacing bench Python helpers.\n");
        return 0;
    }
    if (strcmp(argv[1], "-h") == 0 || strcmp(argv[1], "--help") == 0 ||
        strcmp(argv[1], "-hm") == 0 || strcmp(argv[1], "--help-mono") == 0)
    {
        print_usage();
        return 0;
    }

    if (strcmp(argv[1], "dilate-wfsmask") == 0) return cmd_dilate_wfsmask(argc - 2, argv + 2);
    if (strcmp(argv[1], "trim-spider-mask") == 0) return cmd_trim_spider_mask(argc - 2, argv + 2);
    if (strcmp(argv[1], "harmonic-slave-dm") == 0) return cmd_harmonic_slave_dm(argc - 2, argv + 2);
    if (strcmp(argv[1], "scale-zpo-tt") == 0) return cmd_scale_zpo_tt(argc - 2, argv + 2);
    if (strcmp(argv[1], "align-kernel") == 0) return cmd_align_kernel(argc - 2, argv + 2);
    if (strcmp(argv[1], "fits-key") == 0) return cmd_fits_key(argc - 2, argv + 2);
    if (strcmp(argv[1], "fit-dm-tt") == 0) return cmd_fit_dm_tt(argc - 2, argv + 2);
    if (strcmp(argv[1], "build-tt-proj") == 0) return cmd_build_tt_proj(argc - 2, argv + 2);
    if (strcmp(argv[1], "fits-concat") == 0) return cmd_fits_concat(argc - 2, argv + 2);
    if (strcmp(argv[1], "mwhite-profile") == 0) return cmd_mwhite_profile(argc - 2, argv + 2);

    fprintf(stderr, "[cacao-calib-maskslave] Unknown subcommand: %s\n", argv[1]);
    print_usage();
    return 2;
}
