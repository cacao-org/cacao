// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    cacao_pyrwfs_biascal.c
 * @brief   High-performance pure-C17 unmodulated-PyWFS bias calibration CLI replacing
 *          calib_wfs_bias.py (zero Python dependency).
 *
 * Subcommands:
 *   make-pokes         Generate 8-fold dihedral + antithetic high-order Fourier DM poke
 *                      cube orthogonalized against Noll Z1..Z15, including static plate
 *                      PDE + Gaussian influence-function roll-off.
 *   compute-templates  Compute wfsref_full.fits, wfsbias_in.fits, wfsbias_out.fits, and
 *                      wfsbias_meta.json (+ optional Z4/Z11 modal diagnostics).
 *   orth-template      Orthogonalize wfsbias_in.fits against an auxiliary detector filter
 *                      bank (e.g. petal_wfs_M.fits) while preserving exact wfsmask
 *                      support and zero sum (cblas_dsyrk + LAPACKE_dsyevd).
 */

#ifndef _GNU_SOURCE
#    define _GNU_SOURCE
#endif

#include <fftw3.h>
#include <cblas.h>
#include <fitsio.h>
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

/* ================================================================
 * 1.  PRNG (splitmix64 -> xoshiro256** + Box-Muller) & FITS I/O
 * ============================================================= */

typedef struct
{
    uint64_t s[4];
    int      has_spare;
    double   spare;
} rng_t;

static uint64_t splitmix64(uint64_t *x)
{
    uint64_t z = (*x += 0x9e3779b97f4a7c15ULL);
    z          = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
    z          = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
    return z ^ (z >> 31);
}

static void rng_seed(rng_t *r, uint64_t seed)
{
    uint64_t x = seed;
    for (int i = 0; i < 4; i++) r->s[i] = splitmix64(&x);
    r->has_spare = 0;
    r->spare     = 0.0;
}

static inline uint64_t rotl64(uint64_t x, int k)
{
    return (x << k) | (x >> (64 - k));
}

static uint64_t rng_u64(rng_t *r)
{
    const uint64_t res = rotl64(r->s[1] * 5ULL, 7) * 9ULL;
    const uint64_t t   = r->s[1] << 17;
    r->s[2] ^= r->s[0];
    r->s[3] ^= r->s[1];
    r->s[1] ^= r->s[2];
    r->s[0] ^= r->s[3];
    r->s[2] ^= t;
    r->s[3] = rotl64(r->s[3], 45);
    return res;
}

static double rng_normal(rng_t *r)
{
    if (r->has_spare)
    {
        r->has_spare = 0;
        return r->spare;
    }
    double u1, u2;
    do {
        u1 = ((double) (rng_u64(r) >> 11)) * (1.0 / 9007199254740992.0);
    } while (u1 <= 1e-16);
    u2           = ((double) (rng_u64(r) >> 11)) * (1.0 / 9007199254740992.0);
    double mag   = sqrt(-2.0 * log(u1));
    r->spare     = mag * sin(2.0 * M_PI * u2);
    r->has_spare = 1;
    return mag * cos(2.0 * M_PI * u2);
}

static void mkdir_p_parent(const char *path, int is_dir)
{
    char buf[1024];
    if (is_dir)
    {
        snprintf(buf, sizeof(buf), "%s", path);
    }
    else
    {
        const char *slash = strrchr(path, '/');
        if (!slash || slash == path) return;
        size_t len = (size_t) (slash - path);
        if (len >= sizeof(buf)) return;
        memcpy(buf, path, len);
        buf[len] = '\0';
    }
    for (char *p = buf + 1; *p; p++)
    {
        if (*p == '/')
        {
            *p = '\0';
            (void) mkdir(buf, 0775);
            *p = '/';
        }
    }
    (void) mkdir(buf, 0775);
}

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
        fprintf(stderr, "[cacao-pyrwfs-biascal] ERROR: cannot open FITS '%s' (cfitsio=%d)\n",
                path, status);
        return -1;
    }
    int  naxis    = 0;
    long naxes[4] = { 1, 1, 1, 1 };
    fits_get_img_dim(fp, &naxis, &status);
    fits_get_img_size(fp, 4, naxes, &status);
    if (status != 0 || naxis < 1 || naxis > 3)
    {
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

static int save_fits_f32(const char *path, const float *data, int naxis, const long naxes[4])
{
    mkdir_p_parent(path, 0);
    char bang[2048];
    snprintf(bang, sizeof(bang), "!%s", path);
    fitsfile *fp     = NULL;
    int       status = 0;
    if (fits_create_file(&fp, bang, &status) != 0) return -1;
    long na[4] = { naxes[0], naxes[1], naxes[2], naxes[3] };
    fits_create_img(fp, FLOAT_IMG, naxis, na, &status);
    size_t ne = 1;
    for (int i = 0; i < naxis; i++) ne *= (size_t) na[i];
    long fpix[4] = { 1, 1, 1, 1 };
    fits_write_pix(fp, TFLOAT, fpix, (LONGLONG) ne, (void *) data, &status);
    fits_close_file(fp, &status);
    return (status == 0) ? 0 : -1;
}

/* ================================================================
 * 2.  PUPIL GEOMETRY, ZERNIKE Z1..Z15, AND DM OPTICAL SURFACE MTF
 * ============================================================= */

static int build_pupil_and_z15(int            nx,
                               int            ny,
                               double         pup_diam_act,
                               double         cobs,
                               const uint8_t *opt_mask,
                               double        *rr_out,
                               uint8_t       *pup_out,
                               double        *z15_out)
{
    const double cx  = 0.5 * (double) (nx - 1);
    const double cy  = 0.5 * (double) (ny - 1);
    const double rad = (0.5 * pup_diam_act > 1.0) ? (0.5 * pup_diam_act) : 1.0;
    const size_t n2  = (size_t) nx * (size_t) ny;

    const double s3  = sqrt(3.0);
    const double s5  = sqrt(5.0);
    const double s6  = sqrt(6.0);
    const double s8  = sqrt(8.0);
    const double s10 = sqrt(10.0);

    int npup = 0;
    for (int y = 0; y < ny; y++)
    {
        double uy = ((double) y - cy) / rad;
        for (int x = 0; x < nx; x++)
        {
            double ux  = ((double) x - cx) / rad;
            double r   = hypot(ux, uy);
            double r2  = r * r;
            double r3  = r2 * r;
            double r4  = r2 * r2;
            double th  = atan2(uy, ux);
            size_t idx = (size_t) y * (size_t) nx + (size_t) x;
            rr_out[idx] = r;
            uint8_t in  = opt_mask ? opt_mask[idx] : ((r >= cobs && r <= 0.98) ? 1u : 0u);
            pup_out[idx] = in;
            npup += in;

            z15_out[0u * n2 + idx]  = 1.0;
            z15_out[1u * n2 + idx]  = 2.0 * ux;
            z15_out[2u * n2 + idx]  = 2.0 * uy;
            z15_out[3u * n2 + idx]  = s3 * (2.0 * r2 - 1.0);
            z15_out[4u * n2 + idx]  = s6 * r2 * sin(2.0 * th);
            z15_out[5u * n2 + idx]  = s6 * r2 * cos(2.0 * th);
            z15_out[6u * n2 + idx]  = s8 * (3.0 * r3 - 2.0 * r) * sin(th);
            z15_out[7u * n2 + idx]  = s8 * (3.0 * r3 - 2.0 * r) * cos(th);
            z15_out[8u * n2 + idx]  = s8 * r3 * sin(3.0 * th);
            z15_out[9u * n2 + idx]  = s8 * r3 * cos(3.0 * th);
            z15_out[10u * n2 + idx] = s5 * (6.0 * r4 - 6.0 * r2 + 1.0);
            z15_out[11u * n2 + idx] = s10 * (4.0 * r4 - 3.0 * r2) * cos(2.0 * th);
            z15_out[12u * n2 + idx] = s10 * (4.0 * r4 - 3.0 * r2) * sin(2.0 * th);
            z15_out[13u * n2 + idx] = s10 * r4 * cos(4.0 * th);
            z15_out[14u * n2 + idx] = s10 * r4 * sin(4.0 * th);
        }
    }
    return npup;
}

static void build_dm_mtf(int nx, int ny, double k2, double k4, double if_coupling, double *H_out)
{
    const int nxh = nx / 2 + 1;
    for (int y = 0; y < ny; y++)
    {
        double fy = (y <= ny / 2) ? ((double) y / (double) ny) : ((double) (y - ny) / (double) ny);
        double sy = sin(M_PI * fy);
        for (int x = 0; x < nxh; x++)
        {
            double fx = (double) x / (double) nx;
            double h  = 1.0;
            if (k2 > 0.0 || k4 > 0.0)
            {
                double sx = sin(M_PI * fx);
                double q2 = 4.0 * (sx * sx + sy * sy);
                h /= (1.0 + k2 * q2 + k4 * q2 * q2);
            }
            if (if_coupling >= 0.005 && if_coupling <= 0.45)
            {
                double alpha = -log(if_coupling);
                h *= exp(-(M_PI * M_PI / alpha) * (fx * fx + fy * fy));
            }
            H_out[(size_t) y * (size_t) nxh + (size_t) x] = h;
        }
    }
}

/* Least-squares fit of Z1..Z15 coefficients on pupil pixels: solve min ||Z_pup c - y_pup||_2 */
static void fit_z15_lsq(const double *z15_pup_col, int npup, const double *y_pup, double coeff_out[15])
{
    double *A = (double *) malloc((size_t) npup * 15u * sizeof(double));
    double *b = (double *) malloc((size_t) npup * sizeof(double));
    memcpy(A, z15_pup_col, (size_t) npup * 15u * sizeof(double));
    memcpy(b, y_pup, (size_t) npup * sizeof(double));
    double     s[15];
    lapack_int rank = 0;
    (void) LAPACKE_dgelsd(LAPACK_COL_MAJOR, (lapack_int) npup, 15, 1, A, (lapack_int) npup, b,
                          (lapack_int) npup, s, 1e-12, &rank);
    for (int k = 0; k < 15; k++) coeff_out[k] = (k < npup) ? b[k] : 0.0;
    free(b);
    free(A);
}

/* ================================================================
 * 3.  SUBCOMMAND 1: make-pokes
 * ============================================================= */

static int cmd_make_pokes(int argc, char **argv)
{
    const char *cm_dm_path   = "";
    const char *dmmask_path  = "";
    const char *out_path     = NULL;
    int         dmx          = 64;
    int         dmy          = 64;
    double      pup_diam_act = -1.0;
    double      cobs         = 0.307;
    double      lam_um       = -1.0;
    double      sig_opd_nm   = -1.0;
    double      if_coupling  = 0.10;
    double      plate_k2     = 0.0;
    double      plate_k4     = 0.0;
    int         n_seeds      = 16;
    double      k_min        = 8.0;
    double      k_max        = 16.0;
    double      max_cmd_um   = 3.0;
    uint64_t    seed         = 42;

    for (int i = 0; i < argc; i++)
    {
        if (strcmp(argv[i], "--cm-dm") == 0 && i + 1 < argc) cm_dm_path = argv[++i];
        else if (strcmp(argv[i], "--dmx") == 0 && i + 1 < argc) dmx = atoi(argv[++i]);
        else if (strcmp(argv[i], "--dmy") == 0 && i + 1 < argc) dmy = atoi(argv[++i]);
        else if (strcmp(argv[i], "--dmmask") == 0 && i + 1 < argc) dmmask_path = argv[++i];
        else if (strcmp(argv[i], "--pup-diam-act") == 0 && i + 1 < argc) pup_diam_act = atof(argv[++i]);
        else if (strcmp(argv[i], "--cobs") == 0 && i + 1 < argc) cobs = atof(argv[++i]);
        else if (strcmp(argv[i], "--lam-um") == 0 && i + 1 < argc) lam_um = atof(argv[++i]);
        else if (strcmp(argv[i], "--sig-opd-nm") == 0 && i + 1 < argc) sig_opd_nm = atof(argv[++i]);
        else if (strcmp(argv[i], "--if-coupling") == 0 && i + 1 < argc) if_coupling = atof(argv[++i]);
        else if (strcmp(argv[i], "--plate-k2") == 0 && i + 1 < argc) plate_k2 = atof(argv[++i]);
        else if (strcmp(argv[i], "--plate-k4") == 0 && i + 1 < argc) plate_k4 = atof(argv[++i]);
        else if (strcmp(argv[i], "--n-seeds") == 0 && i + 1 < argc) n_seeds = atoi(argv[++i]);
        else if (strcmp(argv[i], "--k-min") == 0 && i + 1 < argc) k_min = atof(argv[++i]);
        else if (strcmp(argv[i], "--k-max") == 0 && i + 1 < argc) k_max = atof(argv[++i]);
        else if (strcmp(argv[i], "--max-cmd-um") == 0 && i + 1 < argc) max_cmd_um = atof(argv[++i]);
        else if (strcmp(argv[i], "--seed") == 0 && i + 1 < argc) seed = (uint64_t) strtoull(argv[++i], NULL, 10);
        else if (strcmp(argv[i], "--out") == 0 && i + 1 < argc) out_path = argv[++i];
        else
        {
            fprintf(stderr, "[cacao-pyrwfs-biascal] Unknown make-pokes option: %s\n", argv[i]);
            return 2;
        }
    }
    if (!out_path || pup_diam_act <= 0.0 || lam_um <= 0.0 || sig_opd_nm <= 0.0)
    {
        fprintf(stderr,
                "Usage: cacao-pyrwfs-biascal make-pokes --pup-diam-act <f> --lam-um <f> "
                "--sig-opd-nm <f> --out <fits> [options]\n");
        return 2;
    }

    int nx = dmx, ny = dmy;
    if (cm_dm_path[0] != '\0')
    {
        fitsfile *fp = NULL;
        int       st = 0;
        if (fits_open_file(&fp, cm_dm_path, READONLY, &st) == 0)
        {
            int  naxis = 0;
            long na[4] = { 1, 1, 1, 1 };
            fits_get_img_dim(fp, &naxis, &st);
            fits_get_img_size(fp, 4, na, &st);
            fits_close_file(fp, &st);
            if (naxis == 3 && na[0] >= 4 && na[1] >= 4)
            {
                nx = (int) na[0];
                ny = (int) na[1];
            }
        }
    }

    const size_t n2  = (size_t) nx * (size_t) ny;
    const int    nxh = nx / 2 + 1;
    const size_t nc  = (size_t) ny * (size_t) nxh;

    /* Optional explicit dmmask for non-annular pupils when --cobs < 0 */
    uint8_t *opt_mask = NULL;
    if (cobs < 0.0 && dmmask_path[0] != '\0')
    {
        double *dm = NULL;
        int     na = 0;
        long    ns[4];
        if (load_fits_f64(dmmask_path, &dm, &na, ns) == 0 && na == 2 && ns[0] == nx && ns[1] == ny)
        {
            opt_mask = (uint8_t *) malloc(n2);
            for (size_t i = 0; i < n2; i++) opt_mask[i] = (dm[i] > 0.5) ? 1u : 0u;
        }
        free(dm);
    }
    if (cobs < 0.0) cobs = 0.0;

    double  *rr      = (double *) malloc(n2 * sizeof(double));
    uint8_t *pup     = (uint8_t *) malloc(n2);
    double  *z15     = (double *) malloc(15u * n2 * sizeof(double));
    int      npup    = build_pupil_and_z15(nx, ny, pup_diam_act, cobs, opt_mask, rr, pup, z15);
    free(opt_mask);

    int *pidx = (int *) malloc((size_t) npup * sizeof(int));
    int  pi   = 0;
    for (size_t i = 0; i < n2; i++)
        if (pup[i]) pidx[pi++] = (int) i;

    double *z15_pup = (double *) malloc((size_t) npup * 15u * sizeof(double));
    for (int k = 0; k < 15; k++)
        for (int i = 0; i < npup; i++) z15_pup[(size_t) k * (size_t) npup + (size_t) i] = z15[(size_t) k * n2 + (size_t) pidx[i]];

    /* Band-pass amplitude spectrum + DM MTF */
    double  nyq_cd   = 0.48 * pup_diam_act;
    double  k_max_ef = (k_max < nyq_cd) ? k_max : nyq_cd;
    double *amp_spec = (double *) calloc(nc, sizeof(double));
    double *H_dm     = (double *) malloc(nc * sizeof(double));
    build_dm_mtf(nx, ny, plate_k2, plate_k4, if_coupling, H_dm);

    for (int y = 0; y < ny; y++)
    {
        double fy = (y <= ny / 2) ? ((double) y / (double) ny) : ((double) (y - ny) / (double) ny);
        double sy = sin(M_PI * fy);
        for (int x = 0; x < nxh; x++)
        {
            double fx   = (double) x / (double) nx;
            double k_cd = hypot(fx, fy) * pup_diam_act;
            if (k_cd >= k_min && k_cd <= k_max_ef)
            {
                double a = 1.0 / ((k_cd > 1.0) ? k_cd : 1.0);
                if (plate_k2 > 0.0 || plate_k4 > 0.0)
                {
                    double sx = sin(M_PI * fx);
                    double q2 = 4.0 * (sx * sx + sy * sy);
                    double hp = 1.0 / (1.0 + plate_k2 * q2 + plate_k4 * q2 * q2);
                    a /= ((hp > 0.25) ? hp : 0.25);
                }
                amp_spec[(size_t) y * (size_t) nxh + (size_t) x] = a;
            }
        }
    }

    double *taper = (double *) malloc(n2 * sizeof(double));
    for (size_t i = 0; i < n2; i++)
    {
        if (rr[i] <= 1.05) taper[i] = 1.0;
        else if (rr[i] >= 1.18) taper[i] = 0.0;
        else taper[i] = 0.5 * (1.0 + cos(M_PI * (rr[i] - 1.05) / 0.13));
    }

    /* FFTW plans */
    double       *rbuf    = (double *) fftw_malloc(n2 * sizeof(double));
    fftw_complex *cbuf    = (fftw_complex *) fftw_malloc(nc * sizeof(fftw_complex));
    fftw_plan     pln_c2r = fftw_plan_dft_c2r_2d(ny, nx, cbuf, rbuf, FFTW_ESTIMATE);
    fftw_plan     pln_r2c = fftw_plan_dft_r2c_2d(ny, nx, rbuf, cbuf, FFTW_ESTIMATE);
    const double  inv_n2  = 1.0 / (double) n2;

    if (n_seeds < 4) n_seeds = 4;
    const int n_pokes = 8 * n_seeds;
    float    *cube    = (float *) calloc((size_t) n_pokes * n2, sizeof(float));
    double   *u_buf   = (double *) malloc(n2 * sizeof(double));
    double   *u_pup   = (double *) malloc((size_t) npup * sizeof(double));

    rng_t  rng;
    rng_seed(&rng, seed);
    double sum_sig_nm = 0.0;
    int    cnt_sig    = 0;
    double max_peak   = 0.0;

    for (int k = 0; k < n_seeds; k++)
    {
        for (size_t i = 0; i < nc; i++)
        {
            double a   = amp_spec[i];
            cbuf[i][0] = a * rng_normal(&rng);
            cbuf[i][1] = a * rng_normal(&rng);
        }
        fftw_execute(pln_c2r);
        for (size_t i = 0; i < n2; i++) u_buf[i] = rbuf[i] * inv_n2;

        /* Remove Z1..Z15 on pupil smoothly and apply edge taper */
        for (int i = 0; i < npup; i++) u_pup[i] = u_buf[pidx[i]];
        double zc[15];
        fit_z15_lsq(z15_pup, npup, u_pup, zc);
        for (size_t i = 0; i < n2; i++)
        {
            double zsum = 0.0;
            for (int z = 0; z < 15; z++) zsum += zc[z] * z15[(size_t) z * n2 + i];
            u_buf[i] = (u_buf[i] - zsum) * taper[i];
        }

        /* Apply DM static plate + Gaussian IF MTF to evaluate true optical OPD RMS */
        memcpy(rbuf, u_buf, n2 * sizeof(double));
        fftw_execute(pln_r2c);
        for (size_t i = 0; i < nc; i++)
        {
            cbuf[i][0] *= H_dm[i];
            cbuf[i][1] *= H_dm[i];
        }
        fftw_execute(pln_c2r);

        double wmean = 0.0;
        for (int i = 0; i < npup; i++) wmean += rbuf[pidx[i]] * inv_n2;
        wmean /= (double) (npup > 0 ? npup : 1);
        double wvar = 0.0;
        for (int i = 0; i < npup; i++)
        {
            double d = rbuf[pidx[i]] * inv_n2 - wmean;
            wvar += d * d;
        }
        double opd_rms_nm = 2000.0 * sqrt(wvar / (double) (npup > 0 ? npup : 1));
        if (opd_rms_nm < 1e-6) continue;

        double scale   = sig_opd_nm / opd_rms_nm;
        double peak_um = 0.0;
        for (size_t i = 0; i < n2; i++)
        {
            u_buf[i] *= scale;
            double a = fabs(u_buf[i]);
            if (a > peak_um) peak_um = a;
        }
        double eff_k = sig_opd_nm;
        if (peak_um > max_cmd_um)
        {
            double cf = max_cmd_um / peak_um;
            for (size_t i = 0; i < n2; i++) u_buf[i] *= cf;
            eff_k   = sig_opd_nm * cf;
            peak_um = max_cmd_um;
        }
        sum_sig_nm += eff_k;
        cnt_sig++;
        if (peak_um > max_peak) max_peak = peak_um;

        /* Emit all 8 exact dihedral + antithetic partners -> 0.000 LR/TB MC asymmetry */
        size_t base = (size_t) (8 * k) * n2;
        for (int y = 0; y < ny; y++)
        {
            int yr = ny - 1 - y;
            for (int x = 0; x < nx; x++)
            {
                int   xr = nx - 1 - x;
                float v  = (float) u_buf[(size_t) y * (size_t) nx + (size_t) x];
                cube[base + 0u * n2 + (size_t) y * (size_t) nx + (size_t) x]   = +v;
                cube[base + 1u * n2 + (size_t) y * (size_t) nx + (size_t) x]   = -v;
                cube[base + 2u * n2 + (size_t) y * (size_t) nx + (size_t) xr]  = +v;
                cube[base + 3u * n2 + (size_t) y * (size_t) nx + (size_t) xr]  = -v;
                cube[base + 4u * n2 + (size_t) yr * (size_t) nx + (size_t) x]  = +v;
                cube[base + 5u * n2 + (size_t) yr * (size_t) nx + (size_t) x]  = -v;
                cube[base + 6u * n2 + (size_t) yr * (size_t) nx + (size_t) xr] = +v;
                cube[base + 7u * n2 + (size_t) yr * (size_t) nx + (size_t) xr] = -v;
            }
        }
    }

    double eff_sig_nm = (cnt_sig > 0) ? (sum_sig_nm / (double) cnt_sig) : sig_opd_nm;
    double phi_rad    = 2.0 * M_PI * (eff_sig_nm * 1e-3) / lam_um;
    double a_cal      = 1.0 - exp(-(phi_rad * phi_rad));

    /* Write FITS cube with exact calibration header keywords */
    mkdir_p_parent(out_path, 0);
    char bang[2048];
    snprintf(bang, sizeof(bang), "!%s", out_path);
    fitsfile *fp     = NULL;
    int       status = 0;
    long      na[3]  = { nx, ny, n_pokes };
    if (fits_create_file(&fp, bang, &status) == 0)
    {
        fits_create_img(fp, FLOAT_IMG, 3, na, &status);
        fits_update_key(fp, TDOUBLE, "ACAL", &a_cal, "Expected 1-S = 1-exp(-sig_phi^2)", &status);
        fits_update_key(fp, TDOUBLE, "SIGOPDNM", &eff_sig_nm, "Target optical OPD RMS [nm]", &status);
        fits_update_key(fp, TDOUBLE, "LAMUM", &lam_um, "PyWFS wavelength [um]", &status);
        fits_update_key(fp, TINT, "NSEEDS", &n_seeds, "Random seeds (x8 symmetries)", &status);
        int np = n_pokes;
        fits_update_key(fp, TINT, "NPOKES", &np, "Total DM poke frames", &status);
        fits_update_key(fp, TDOUBLE, "KMINCD", &k_min, "Min spatial freq [c/D]", &status);
        fits_update_key(fp, TDOUBLE, "KMAXCD", &k_max_ef, "Max spatial freq [c/D]", &status);
        fits_update_key(fp, TDOUBLE, "IFCOUPL", &if_coupling, "Gaussian DM IF coupling", &status);
        fits_update_key(fp, TDOUBLE, "PLATEK2", &plate_k2, "DM plate tension k2", &status);
        fits_update_key(fp, TDOUBLE, "PLATEK4", &plate_k4, "DM plate bending k4", &status);
        long fpix[3] = { 1, 1, 1 };
        fits_write_pix(fp, TFLOAT, fpix, (LONGLONG) ((size_t) n_pokes * n2), cube, &status);
        fits_close_file(fp, &status);
    }

    fftw_destroy_plan(pln_c2r);
    fftw_destroy_plan(pln_r2c);
    fftw_free(cbuf);
    fftw_free(rbuf);
    free(u_pup);
    free(u_buf);
    free(cube);
    free(taper);
    free(H_dm);
    free(amp_spec);
    free(z15_pup);
    free(pidx);
    free(z15);
    free(pup);
    free(rr);

    if (status != 0)
    {
        fprintf(stderr, "[cacao-pyrwfs-biascal] ERROR: FITS write failed (cfitsio=%d)\n", status);
        return 1;
    }

    printf("%d %.8f %.2f %.4f\n", n_pokes, a_cal, eff_sig_nm, max_peak);
    return 0;
}

/* ================================================================
 * 4.  SUBCOMMAND 2: compute-templates
 * ============================================================= */

static int cmd_compute_templates(int argc, char **argv)
{
    const char *i0_path      = NULL;
    const char *ical_path    = NULL;
    const char *wfsmask_path = NULL;
    const char *cm_wfs_path  = "";
    const char *cm_dm_path   = "";
    const char *outdir       = NULL;
    double      a_cal        = -1.0;
    double      normfloor    = 0.001;
    double      out_thr_rel  = 0.005;
    double      pup_diam_act = 46.0;
    double      cobs         = 0.307;
    double      if_coupling  = 0.10;
    double      plate_k2     = 0.0;
    double      plate_k4     = 0.0;

    for (int i = 0; i < argc; i++)
    {
        if (strcmp(argv[i], "--i0") == 0 && i + 1 < argc) i0_path = argv[++i];
        else if (strcmp(argv[i], "--ical") == 0 && i + 1 < argc) ical_path = argv[++i];
        else if (strcmp(argv[i], "--wfsmask") == 0 && i + 1 < argc) wfsmask_path = argv[++i];
        else if (strcmp(argv[i], "--a-cal") == 0 && i + 1 < argc) a_cal = atof(argv[++i]);
        else if (strcmp(argv[i], "--normfloor") == 0 && i + 1 < argc) normfloor = atof(argv[++i]);
        else if (strcmp(argv[i], "--out-thresh-rel") == 0 && i + 1 < argc) out_thr_rel = atof(argv[++i]);
        else if (strcmp(argv[i], "--cm-wfs") == 0 && i + 1 < argc) cm_wfs_path = argv[++i];
        else if (strcmp(argv[i], "--cm-dm") == 0 && i + 1 < argc) cm_dm_path = argv[++i];
        else if (strcmp(argv[i], "--pup-diam-act") == 0 && i + 1 < argc) pup_diam_act = atof(argv[++i]);
        else if (strcmp(argv[i], "--cobs") == 0 && i + 1 < argc) cobs = atof(argv[++i]);
        else if (strcmp(argv[i], "--if-coupling") == 0 && i + 1 < argc) if_coupling = atof(argv[++i]);
        else if (strcmp(argv[i], "--plate-k2") == 0 && i + 1 < argc) plate_k2 = atof(argv[++i]);
        else if (strcmp(argv[i], "--plate-k4") == 0 && i + 1 < argc) plate_k4 = atof(argv[++i]);
        else if (strcmp(argv[i], "--outdir") == 0 && i + 1 < argc) outdir = argv[++i];
        else
        {
            fprintf(stderr, "[cacao-pyrwfs-biascal] Unknown compute-templates option: %s\n", argv[i]);
            return 2;
        }
    }
    if (!i0_path || !ical_path || !wfsmask_path || !outdir || a_cal <= 1e-6)
    {
        fprintf(stderr,
                "Usage: cacao-pyrwfs-biascal compute-templates --i0 <fits> --ical <fits> "
                "--wfsmask <fits> --a-cal <f> --outdir <dir> [options]\n");
        return 2;
    }

    double *i0 = NULL, *ical = NULL, *wm = NULL;
    int     n0 = 0, nc = 0, nm = 0;
    long    a0[4], ac[4], am[4];
    if (load_fits_f64(i0_path, &i0, &n0, a0) != 0 ||
        load_fits_f64(ical_path, &ical, &nc, ac) != 0 ||
        load_fits_f64(wfsmask_path, &wm, &nm, am) != 0)
    {
        free(i0);
        free(ical);
        free(wm);
        return 1;
    }
    if (n0 != 2 || nc != 2 || nm != 2 || a0[0] != ac[0] || a0[1] != ac[1] || a0[0] != am[0] ||
        a0[1] != am[1])
    {
        fprintf(stderr, "[cacao-pyrwfs-biascal] ERROR: shape mismatch among i0/ical/wfsmask\n");
        free(i0);
        free(ical);
        free(wm);
        return 1;
    }

    const int    nx   = (int) a0[0];
    const int    ny   = (int) a0[1];
    const size_t npix = (size_t) nx * (size_t) ny;

    uint8_t *msk       = (uint8_t *) malloc(npix);
    double   sum0_full = 0.0, sumc_full = 0.0;
    double   sum0_in   = 0.0, sumc_in   = 0.0;
    int      n_mask    = 0;
    for (size_t i = 0; i < npix; i++)
    {
        msk[i] = (wm[i] > 0.5) ? 1u : 0u;
        sum0_full += i0[i];
        sumc_full += ical[i];
        if (msk[i])
        {
            sum0_in += i0[i];
            sumc_in += ical[i];
            n_mask++;
        }
    }
    free(wm);
    if (sum0_full <= 1e-9 || sumc_full <= 1e-9 || sum0_in <= 1e-9 || sumc_in <= 1e-9)
    {
        fprintf(stderr, "[cacao-pyrwfs-biascal] ERROR: non-positive flux\n");
        free(msk);
        free(i0);
        free(ical);
        return 1;
    }

    double *i0_full   = (double *) malloc(npix * sizeof(double));
    double *ical_full = (double *) malloc(npix * sizeof(double));
    double *bias_in   = (double *) calloc(npix, sizeof(double));
    double *d_out_raw = (double *) calloc(npix, sizeof(double));
    double *bias_out  = (double *) calloc(npix, sizeof(double));

    double norm_off  = normfloor * (double) npix;
    double inv0_full = 1.0 / sum0_full;
    double invc_full = 1.0 / sumc_full;
    double inv0_in   = 1.0 / (sum0_in + norm_off);
    double invc_in   = 1.0 / (sumc_in + norm_off);
    double inv_a     = 1.0 / a_cal;

    double f_out_0 = 0.0, f_out_cal = 0.0;
    double mean_bi = 0.0, max_abs_out = 0.0;

    for (size_t i = 0; i < npix; i++)
    {
        i0_full[i]   = i0[i] * inv0_full;
        ical_full[i] = ical[i] * invc_full;
        if (msk[i])
        {
            double b   = (ical[i] * invc_in - i0[i] * inv0_in) * inv_a;
            bias_in[i] = b;
            mean_bi += b;
        }
        else
        {
            f_out_0 += i0_full[i];
            f_out_cal += ical_full[i];
            double d     = (ical_full[i] - i0_full[i]) * inv_a;
            d_out_raw[i] = d;
            if (fabs(d) > max_abs_out) max_abs_out = fabs(d);
        }
    }
    free(i0);
    free(ical);

    mean_bi /= (double) (n_mask > 0 ? n_mask : 1);
    for (size_t i = 0; i < npix; i++)
        if (msk[i]) bias_in[i] -= mean_bi;

    double df_out      = f_out_0 - f_out_cal;
    double d_out_norm2 = 0.0;
    int    n_out_act   = 0;
    if (max_abs_out > 1e-12)
    {
        double thr = out_thr_rel * max_abs_out;
        for (size_t i = 0; i < npix; i++)
        {
            if (!msk[i] && fabs(d_out_raw[i]) >= thr)
            {
                d_out_norm2 += d_out_raw[i] * d_out_raw[i];
                n_out_act++;
            }
            else
            {
                d_out_raw[i] = 0.0;
            }
        }
    }

    int    active      = (d_out_norm2 > 1e-18 && f_out_0 > 0.01 && df_out > 1e-4);
    double alpha_check = 0.0;
    if (active)
    {
        double inv_n2 = 1.0 / d_out_norm2;
        for (size_t i = 0; i < npix; i++)
        {
            bias_out[i] = d_out_raw[i] * inv_n2;
            alpha_check += (ical_full[i] - i0_full[i]) * bias_out[i];
        }
    }
    else
    {
        memset(bias_in, 0, npix * sizeof(double));
        memset(bias_out, 0, npix * sizeof(double));
    }
    free(d_out_raw);
    free(ical_full);

    double bi_n2 = 0.0, bo_n2 = 0.0, lr_n2 = 0.0, tb_n2 = 0.0;
    for (int y = 0; y < ny; y++)
    {
        int yr = ny - 1 - y;
        for (int x = 0; x < nx; x++)
        {
            int    xr  = nx - 1 - x;
            double v   = bias_in[(size_t) y * (size_t) nx + (size_t) x];
            double vlr = bias_in[(size_t) y * (size_t) nx + (size_t) xr];
            double vtb = bias_in[(size_t) yr * (size_t) nx + (size_t) x];
            bi_n2 += v * v;
            lr_n2 += (v - vlr) * (v - vlr);
            tb_n2 += (v - vtb) * (v - vtb);
            double vo = bias_out[(size_t) y * (size_t) nx + (size_t) x];
            bo_n2 += vo * vo;
        }
    }
    double bi_norm = sqrt(bi_n2);
    double bo_norm = sqrt(bo_n2);
    double asym_lr = (bi_norm > 1e-12) ? (sqrt(lr_n2) / bi_norm) : 0.0;
    double asym_tb = (bi_norm > 1e-12) ? (sqrt(tb_n2) / bi_norm) : 0.0;

    /* Optional Z4/Z11 diagnostic via CMmodesWFS + CMmodesDM */
    int    has_z  = 0;
    double z4_nm  = 0.0;
    double z11_nm = 0.0;
    if (cm_wfs_path[0] != '\0' && cm_dm_path[0] != '\0')
    {
        struct stat st1, st2;
        if (stat(cm_wfs_path, &st1) == 0 && stat(cm_dm_path, &st2) == 0)
        {
            double *cmw = NULL, *cmd = NULL;
            int     nw = 0, nd = 0;
            long    aw[4], ad[4];
            if (load_fits_f64_maxz(cm_wfs_path, &cmw, &nw, aw, 64) == 0 &&
                load_fits_f64_maxz(cm_dm_path, &cmd, &nd, ad, 64) == 0 && nw == 3 && nd == 3 &&
                aw[2] == ad[2] && aw[0] == nx && aw[1] == ny)
            {
                int    m_use  = (aw[2] < 64) ? (int) aw[2] : 64;
                int    dmx    = (int) ad[0];
                int    dmy    = (int) ad[1];
                size_t dn2    = (size_t) dmx * (size_t) dmy;
                double *dm_m  = (double *) calloc(dn2, sizeof(double));
                for (int m = 0; m < m_use; m++)
                {
                    const double *wm_row = cmw + (size_t) m * npix;
                    double        den = 0.0, num = 0.0;
                    for (size_t i = 0; i < npix; i++)
                    {
                        if (!msk[i]) continue;
                        den += wm_row[i] * wm_row[i];
                        num += wm_row[i] * bias_in[i];
                    }
                    double cm_val = (den > 1e-24) ? (num / den) : 0.0;
                    cblas_daxpy((int) dn2, cm_val, cmd + (size_t) m * dn2, 1, dm_m, 1);
                }

                /* Apply DM MTF to dm_m */
                int           dnxh  = dmx / 2 + 1;
                size_t        dnc   = (size_t) dmy * (size_t) dnxh;
                double       *H_dm  = (double *) malloc(dnc * sizeof(double));
                double       *rbuf  = (double *) fftw_malloc(dn2 * sizeof(double));
                fftw_complex *cbuf  = (fftw_complex *) fftw_malloc(dnc * sizeof(fftw_complex));
                build_dm_mtf(dmx, dmy, plate_k2, plate_k4, if_coupling, H_dm);
                fftw_plan pr = fftw_plan_dft_r2c_2d(dmy, dmx, rbuf, cbuf, FFTW_ESTIMATE);
                fftw_plan pc = fftw_plan_dft_c2r_2d(dmy, dmx, cbuf, rbuf, FFTW_ESTIMATE);
                memcpy(rbuf, dm_m, dn2 * sizeof(double));
                fftw_execute(pr);
                for (size_t i = 0; i < dnc; i++)
                {
                    cbuf[i][0] *= H_dm[i];
                    cbuf[i][1] *= H_dm[i];
                }
                fftw_execute(pc);
                double inv_dn2 = 1.0 / (double) dn2;
                for (size_t i = 0; i < dn2; i++) dm_m[i] = 2000.0 * rbuf[i] * inv_dn2;
                fftw_destroy_plan(pr);
                fftw_destroy_plan(pc);
                fftw_free(cbuf);
                fftw_free(rbuf);
                free(H_dm);

                double  *rr  = (double *) malloc(dn2 * sizeof(double));
                uint8_t *pup = (uint8_t *) malloc(dn2);
                double  *z15 = (double *) malloc(15u * dn2 * sizeof(double));
                int      np  = build_pupil_and_z15(dmx, dmy, pup_diam_act, cobs, NULL, rr, pup, z15);
                if (np >= 15)
                {
                    double *zp = (double *) malloc((size_t) np * 15u * sizeof(double));
                    double *yp = (double *) malloc((size_t) np * sizeof(double));
                    int     p  = 0;
                    for (size_t i = 0; i < dn2; i++)
                    {
                        if (!pup[i]) continue;
                        yp[p] = dm_m[i];
                        for (int k = 0; k < 15; k++)
                            zp[(size_t) k * (size_t) np + (size_t) p] = z15[(size_t) k * dn2 + i];
                        p++;
                    }
                    double zc[15];
                    fit_z15_lsq(zp, np, yp, zc);
                    z4_nm  = zc[3];
                    z11_nm = zc[10];
                    has_z  = 1;
                    free(yp);
                    free(zp);
                }
                free(z15);
                free(pup);
                free(rr);
                free(dm_m);
            }
            free(cmw);
            free(cmd);
        }
    }

    /* Save FITS outputs + wfsbias_meta.json */
    mkdir_p_parent(outdir, 1);
    float *fbuf = (float *) malloc(npix * sizeof(float));
    char   path[2048];
    int    rc = 0;

    for (size_t i = 0; i < npix; i++) fbuf[i] = (float) i0_full[i];
    snprintf(path, sizeof(path), "%s/wfsref_full.fits", outdir);
    rc |= save_fits_f32(path, fbuf, 2, a0);

    for (size_t i = 0; i < npix; i++) fbuf[i] = (float) bias_in[i];
    snprintf(path, sizeof(path), "%s/wfsbias_in.fits", outdir);
    rc |= save_fits_f32(path, fbuf, 2, a0);

    for (size_t i = 0; i < npix; i++) fbuf[i] = (float) bias_out[i];
    snprintf(path, sizeof(path), "%s/wfsbias_out.fits", outdir);
    rc |= save_fits_f32(path, fbuf, 2, a0);
    free(fbuf);

    snprintf(path, sizeof(path), "%s/wfsbias_meta.json", outdir);
    FILE *mfp = fopen(path, "w");
    if (mfp)
    {
        fprintf(mfp,
                "{\n"
                "  \"active\": %s,\n"
                "  \"a_cal\": %.10g,\n"
                "  \"alpha_check\": %.10g,\n"
                "  \"f_out_0\": %.10g,\n"
                "  \"f_out_cal\": %.10g,\n"
                "  \"df_out\": %.10g,\n"
                "  \"n_pix_mask\": %d,\n"
                "  \"n_pix_out_active\": %d,\n"
                "  \"bias_in_l2\": %.10g,\n"
                "  \"bias_out_l2\": %.10g,\n"
                "  \"bias_in_asym_lr\": %.10g,\n"
                "  \"bias_in_asym_tb\": %.10g,\n",
                active ? "true" : "false", a_cal, alpha_check, f_out_0, f_out_cal, df_out, n_mask,
                n_out_act, bi_norm, bo_norm, asym_lr, asym_tb);
        if (has_z)
            fprintf(mfp, "  \"z4_nm_per_alpha\": %.6f,\n  \"z11_nm_per_alpha\": %.6f\n}\n", z4_nm,
                    z11_nm);
        else fprintf(mfp, "  \"z4_nm_per_alpha\": null,\n  \"z11_nm_per_alpha\": null\n}\n");
        fclose(mfp);
    }

    free(bias_out);
    free(bias_in);
    free(i0_full);
    free(msk);

    if (rc != 0) return 1;

    if (has_z)
    {
        printf("active=%d f_out=%.2f%%->%.2f%% (df=%+.2f%%), a_cal=%.3f, n_out=%d, "
               "asym=(%.3f,%.3f), Z4=%+.1f nm/(1-S), Z11=%+.1f nm/(1-S)\n",
               active, 100.0 * f_out_0, 100.0 * f_out_cal, 100.0 * df_out, a_cal, n_out_act,
               asym_lr, asym_tb, z4_nm, z11_nm);
    }
    else
    {
        printf("active=%d f_out=%.2f%%->%.2f%% (df=%+.2f%%), a_cal=%.3f, n_out=%d, "
               "asym=(%.3f,%.3f)\n",
               active, 100.0 * f_out_0, 100.0 * f_out_cal, 100.0 * df_out, a_cal, n_out_act,
               asym_lr, asym_tb);
    }
    return 0;
}

/* ================================================================
 * 5.  SUBCOMMAND 3: orth-template (fast Gram eigendecomposition)
 * ============================================================= */

static int cmd_orth_template(int argc, char **argv)
{
    const char *bi_path    = NULL;
    const char *msk_path   = NULL;
    const char *basis_path = NULL;
    const char *out_path   = NULL;

    for (int i = 0; i < argc; i++)
    {
        if (strcmp(argv[i], "--bias-in") == 0 && i + 1 < argc) bi_path = argv[++i];
        else if (strcmp(argv[i], "--wfsmask") == 0 && i + 1 < argc) msk_path = argv[++i];
        else if (strcmp(argv[i], "--basis") == 0 && i + 1 < argc) basis_path = argv[++i];
        else if (strcmp(argv[i], "--out") == 0 && i + 1 < argc) out_path = argv[++i];
        else
        {
            fprintf(stderr, "[cacao-pyrwfs-biascal] Unknown orth-template option: %s\n", argv[i]);
            return 2;
        }
    }
    if (!bi_path || !msk_path || !basis_path || !out_path)
    {
        fprintf(stderr,
                "Usage: cacao-pyrwfs-biascal orth-template --bias-in <fits> --wfsmask <fits> "
                "--basis <fits> --out <fits>\n");
        return 2;
    }

    double *bi = NULL, *wm = NULL, *bas = NULL;
    int     nb = 0, nm = 0, nbs = 0;
    long    ab[4], am[4], abs_[4];
    if (load_fits_f64(bi_path, &bi, &nb, ab) != 0 ||
        load_fits_f64(msk_path, &wm, &nm, am) != 0 ||
        load_fits_f64(basis_path, &bas, &nbs, abs_) != 0)
    {
        free(bi);
        free(wm);
        free(bas);
        return 1;
    }
    const size_t npix = (size_t) ab[0] * (size_t) ab[1];
    if (nb != 2 || nm != 2 || ab[0] != am[0] || ab[1] != am[1])
    {
        fprintf(stderr, "[cacao-pyrwfs-biascal] ERROR: bias-in and wfsmask shape mismatch\n");
        free(bi);
        free(wm);
        free(bas);
        return 1;
    }

    /* Extract M [n_cols x npix] row-major (one basis vector per row) */
    int     n_cols = 0;
    double *M_rows = NULL;
    if (nbs == 2 && (size_t) abs_[0] == npix)
    {
        /* FITS (npix, n_cols) -> C row-major [n_cols x npix] */
        n_cols = (int) abs_[1];
        M_rows = bas;
        bas    = NULL;
    }
    else if (nbs == 2 && (size_t) abs_[1] == npix)
    {
        /* FITS (n_cols, npix) -> C row-major [npix x n_cols] -> transpose */
        n_cols = (int) abs_[0];
        M_rows = (double *) malloc((size_t) n_cols * npix * sizeof(double));
        for (int c = 0; c < n_cols; c++)
            for (size_t i = 0; i < npix; i++) M_rows[(size_t) c * npix + i] = bas[i * (size_t) n_cols + (size_t) c];
        free(bas);
        bas = NULL;
    }
    else if (nbs == 3 && abs_[0] == ab[0] && abs_[1] == ab[1])
    {
        n_cols = (int) abs_[2];
        M_rows = bas;
        bas    = NULL;
    }
    else
    {
        fprintf(stderr, "[cacao-pyrwfs-biascal] ERROR: incompatible basis dims (%ld,%ld,%ld)\n",
                abs_[0], abs_[1], abs_[2]);
        free(bi);
        free(wm);
        free(bas);
        return 1;
    }

    int *midx = (int *) malloc(npix * sizeof(int));
    int  n_m  = 0;
    for (size_t i = 0; i < npix; i++)
        if (wm[i] > 0.5) midx[n_m++] = (int) i;
    free(wm);

    /* A_rows [(n_cols + 1) x n_m]: row 0 = ones, rows 1..n_cols = M_rows restricted to msk */
    const int n_a    = n_cols + 1;
    double   *A_rows = (double *) malloc((size_t) n_a * (size_t) n_m * sizeof(double));
    for (int j = 0; j < n_m; j++) A_rows[j] = 1.0;
    for (int c = 0; c < n_cols; c++)
    {
        const double *src = M_rows + (size_t) c * npix;
        double       *dst = A_rows + (size_t) (c + 1) * (size_t) n_m;
        for (int j = 0; j < n_m; j++) dst[j] = src[midx[j]];
    }

    /* Fast Gram eigendecomposition: G = A_rows @ A_rows^T [n_a x n_a] */
    double *G = (double *) calloc((size_t) n_a * (size_t) n_a, sizeof(double));
    double *w = (double *) calloc((size_t) n_a, sizeof(double));
    cblas_dsyrk(CblasRowMajor, CblasUpper, CblasNoTrans, n_a, n_m, 1.0, A_rows, n_m, 0.0, G, n_a);
    (void) LAPACKE_dsyevd(LAPACK_ROW_MAJOR, 'V', 'U', (lapack_int) n_a, G, (lapack_int) n_a, w);

    double wmax = (w[n_a - 1] > 0.0) ? w[n_a - 1] : 0.0;
    double wthr = 1e-20 * wmax; /* singular value > 1e-10 * s_max */

    double *v = (double *) malloc((size_t) n_m * sizeof(double));
    for (int j = 0; j < n_m; j++) v[j] = bi[midx[j]];

    /* av = A_rows @ v [n_a], then v -= A_rows^T @ (G_keep diag(1/w_keep) G_keep^T av) */
    double *av  = (double *) calloc((size_t) n_a, sizeof(double));
    double *gav = (double *) calloc((size_t) n_a, sizeof(double));
    double *wgt = (double *) calloc((size_t) n_a, sizeof(double));
    cblas_dgemv(CblasRowMajor, CblasNoTrans, n_a, n_m, 1.0, A_rows, n_m, v, 1, 0.0, av, 1);

    /* G is row-major eigenvectors in columns -> col k is eigenvector k */
    for (int k = 0; k < n_a; k++)
    {
        if (w[k] <= wthr) continue;
        double dot = 0.0;
        for (int r = 0; r < n_a; r++) dot += G[r * n_a + k] * av[r];
        gav[k] = dot / w[k];
    }
    for (int r = 0; r < n_a; r++)
    {
        double s = 0.0;
        for (int k = 0; k < n_a; k++) s += G[r * n_a + k] * gav[k];
        wgt[r] = s;
    }
    cblas_dgemv(CblasRowMajor, CblasTrans, n_a, n_m, -1.0, A_rows, n_m, wgt, 1, 1.0, v, 1);

    double *out_d = (double *) calloc(npix, sizeof(double));
    for (int j = 0; j < n_m; j++) out_d[midx[j]] = v[j];

    double diff2 = 0.0, bi2 = 0.0;
    for (size_t i = 0; i < npix; i++)
    {
        double d = out_d[i] - bi[i];
        diff2 += d * d;
        bi2 += bi[i] * bi[i];
    }
    double rel_delta = sqrt(diff2) / (sqrt(bi2) + 1e-30);

    double res_max = 0.0;
    for (int c = 0; c < n_cols; c++)
    {
        double p = fabs(cblas_ddot((int) npix, M_rows + (size_t) c * npix, 1, out_d, 1));
        if (p > res_max) res_max = p;
    }

    float *outf = (float *) malloc(npix * sizeof(float));
    for (size_t i = 0; i < npix; i++) outf[i] = (float) out_d[i];
    int rc = save_fits_f32(out_path, outf, 2, ab);

    if (rc == 0)
    {
        printf("orth_cols=%d rel_delta=%.4f max_proj=%.2e\n", n_cols, rel_delta, res_max);
    }

    free(outf);
    free(out_d);
    free(wgt);
    free(gav);
    free(av);
    free(v);
    free(w);
    free(G);
    free(A_rows);
    free(midx);
    free(M_rows);
    free(bi);
    return (rc == 0) ? 0 : 1;
}

/* ================================================================
 * 6.  MAIN DISPATCH
 * ============================================================= */

static void print_usage(void)
{
    printf("Usage: cacao-pyrwfs-biascal <subcommand> [options...]\n\n"
           "Subcommands:\n"
           "  make-pokes         Generate 8-fold symmetric high-order Fourier DM poke cube\n"
           "  compute-templates  Compute wfsref_full/wfsbias_in/wfsbias_out FITS & meta\n"
           "  orth-template      Orthogonalize wfsbias_in against auxiliary detector filter bank\n");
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
        printf("pure-C unmodulated-PyWFS bias calibration (make-pokes, compute-templates, orth-template)\n");
        return 0;
    }
    if (strcmp(argv[1], "-h2") == 0 || strcmp(argv[1], "--help-description") == 0)
    {
        printf("High-performance C17/FFTW3/LAPACKE/CFITSIO calibration utility replacing calib_wfs_bias.py.\n");
        return 0;
    }
    if (strcmp(argv[1], "-h") == 0 || strcmp(argv[1], "--help") == 0 ||
        strcmp(argv[1], "-hm") == 0 || strcmp(argv[1], "--help-mono") == 0)
    {
        print_usage();
        return 0;
    }

    if (strcmp(argv[1], "make-pokes") == 0) return cmd_make_pokes(argc - 2, argv + 2);
    if (strcmp(argv[1], "compute-templates") == 0) return cmd_compute_templates(argc - 2, argv + 2);
    if (strcmp(argv[1], "orth-template") == 0) return cmd_orth_template(argc - 2, argv + 2);

    fprintf(stderr, "[cacao-pyrwfs-biascal] Unknown subcommand: %s\n", argv[1]);
    print_usage();
    return 2;
}
