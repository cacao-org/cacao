// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    modalbudget_replay.c
 * @brief   Standalone ultra-fast C batch replay tool (`cacao-modalbudget-replay`) for
 *          producing per-mode and time-trace residual variance breakdowns from saved
 *          CACAO / cacaosim FITS telemetry directories.
 *
 * Shares the exact same numerical core (`mbudget_{math,psd,eof,budget}.c`) as the live
 * asynchronous FPS executable `cacao-fpsexec-modalbudget`, with zero SHM or CLIcore
 * dependencies.
 */

#define _GNU_SOURCE

#ifdef _OPENMP
#    include <omp.h>
#endif
#include <ctype.h>
#include <glob.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#ifdef USE_CFITSIO
#    include <fitsio.h>
#endif

#include "AOloopControl/modalbudget/mbudget_internal.h"

/* ================================================================
 * 1.  SMALL ZERO-DEPENDENCY CONFIG / JSON / CSV LOADERS
 * ============================================================= */

static char *read_entire_text_file(const char *path)
{
    FILE *fp = fopen(path, "rb");
    if (!fp) return NULL;
    if (fseek(fp, 0, SEEK_END) != 0)
    {
        fclose(fp);
        return NULL;
    }
    long sz = ftell(fp);
    if (sz <= 0 || sz > 32 * 1024 * 1024)
    {
        fclose(fp);
        return NULL;
    }
    rewind(fp);
    char *buf = (char *) malloc((size_t) sz + 1u);
    if (!buf)
    {
        fclose(fp);
        return NULL;
    }
    size_t nr = fread(buf, 1, (size_t) sz, fp);
    fclose(fp);
    buf[nr] = '\0';
    return buf;
}

/* Extract a numeric JSON value for `"key": <number>` within [start, end) */
static int json_find_number(const char *start, const char *end, const char *key, double *out)
{
    char pat[128];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    size_t      plen = strlen(pat);
    const char *p    = start;
    while (p && p < end)
    {
        p = strstr(p, pat);
        if (!p || p >= end) return 0;
        p += plen;
        while (p < end && isspace((unsigned char) *p)) p++;
        if (p < end && *p == ':')
        {
            p++;
            while (p < end && isspace((unsigned char) *p)) p++;
            if (p < end)
            {
                if (strncmp(p, "true", 4) == 0)
                {
                    *out = 1.0;
                    return 1;
                }
                if (strncmp(p, "false", 5) == 0)
                {
                    *out = 0.0;
                    return 1;
                }
                char  *ep = NULL;
                double v  = strtod(p, &ep);
                if (ep && ep != p)
                {
                    *out = v;
                    return 1;
                }
            }
        }
    }
    return 0;
}

/* Parse `pf_stats.json` (fast ~1.5 KB) or fallback to `ao3k_scexao_metrics.json` */
static void parse_pf_json(const char *rundir,
                          int         stage,
                          double     *fs_hz,
                          float      *lat_fr,
                          float      *wfsfact,
                          uint32_t   *pf_order,
                          uint32_t   *pf_blocksize,
                          int        *pf_trans)
{
    char path[1024];
    snprintf(path, sizeof(path), "%s/pf_stats.json", rundir);
    char *txt = read_entire_text_file(path);
    if (!txt)
    {
        snprintf(path, sizeof(path), "%s/ao3k_scexao_metrics.json", rundir);
        txt = read_entire_text_file(path);
    }
    if (!txt) return;

    const char *base = strstr(txt, "\"predictive_control\"");
    if (!base) base = txt;
    const char *tend = txt + strlen(txt);

    double v = 0.0;
    if (json_find_number(base, tend, "pf_order", &v) && v >= 1.0) *pf_order = (uint32_t) lround(v);
    if (json_find_number(base, tend, "pf_blocksize", &v) && v >= 1.0)
        *pf_blocksize = (uint32_t) lround(v);
    if (json_find_number(base, tend, "pf_trans", &v)) *pf_trans = (v > 0.5) ? 1 : 0;

    char skey[32];
    snprintf(skey, sizeof(skey), "\"stage%d\"", stage);
    const char *sb = strstr(base, skey);
    if (sb)
    {
        const char *brace = strchr(sb, '{');
        const char *se    = brace ? strchr(brace, '}') : NULL;
        if (brace && se && se > brace)
        {
            if (json_find_number(brace, se, "frate_hz", &v) && v > 10.0) *fs_hz = v;
            if (json_find_number(brace, se, "pflatency_fr", &v) && v >= 0.5) *lat_fr = (float) v;
            if (json_find_number(brace, se, "wfsfact", &v) && v > 0.01) *wfsfact = (float) v;
            if (json_find_number(brace, se, "tap_order", &v) && v >= 1.0)
                *pf_order = (uint32_t) lround(v);
            if (json_find_number(brace, se, "trans_active", &v)) *pf_trans = (v > 0.5) ? 1 : 0;
            if (json_find_number(brace, se, "trans_mode", &v)) *pf_trans = (v > 0.5) ? 1 : 0;
        }
    }
    free(txt);
}

/* Parse `*.bench` in rundir for stage DM `dm_diam` & `if_coupling` (matching dm0<stage>disp) */
static void parse_bench_dm(const char *rundir, int stage, float *dm_diam, float *if_coupling)
{
    char   pat[1024];
    glob_t g;
    snprintf(pat, sizeof(pat), "%s/*.bench", rundir);
    if (glob(pat, 0, NULL, &g) != 0 || g.gl_pathc == 0)
    {
        globfree(&g);
        return;
    }
    FILE *fp = fopen(g.gl_pathv[0], "r");
    globfree(&g);
    if (!fp) return;

    char target_dm[32];
    snprintf(target_dm, sizeof(target_dm), "dm%02ddisp", stage);

    char  line[512];
    int   in_target = 0;
    float cur_diam  = -1.0f;
    float cur_ifc   = -1.0f;
    while (fgets(line, sizeof(line), fp) != NULL)
    {
        char *p = line;
        while (*p && isspace((unsigned char) *p)) p++;
        if (*p == '#' || *p == '\0') continue;
        if (*p == '[')
        {
            if (in_target && cur_diam > 0.0f && cur_ifc > 0.0f)
            {
                *dm_diam     = cur_diam;
                *if_coupling = cur_ifc;
                break;
            }
            in_target = 0;
            cur_diam  = -1.0f;
            cur_ifc   = -1.0f;
            continue;
        }
        if (strstr(p, "in_cmd") && strstr(p, target_dm))
        {
            in_target = 1;
        }
        else if (in_target && strncmp(p, "dm_diam", 7) == 0)
        {
            char *eq = strchr(p, '=');
            if (eq) cur_diam = (float) atof(eq + 1);
        }
        else if (in_target && strncmp(p, "if_coupling", 11) == 0)
        {
            char *eq = strchr(p, '=');
            if (eq) cur_ifc = (float) atof(eq + 1);
        }
    }
    if (in_target && cur_diam > 0.0f && cur_ifc > 0.0f)
    {
        *dm_diam     = cur_diam;
        *if_coupling = cur_ifc;
    }
    fclose(fp);
}

typedef struct
{
    double *t_s;
    double *ftot;
    size_t  n;
} FLUX_SERIES;

static void flux_series_free(FLUX_SERIES *fs)
{
    free(fs->t_s);
    free(fs->ftot);
    memset(fs, 0, sizeof(*fs));
}

/* Load `t_phys_s` and `ftot` columns from pyrwfs_tlm_stg<S>.csv */
static int load_pyrwfs_flux_csv(const char *path, FLUX_SERIES *out)
{
    memset(out, 0, sizeof(*out));
    FILE *fp = fopen(path, "r");
    if (!fp) return -1;

    char line[4096];
    if (!fgets(line, sizeof(line), fp))
    {
        fclose(fp);
        return -1;
    }
    int col_t = -1;
    int col_f = -1;
    int idx   = 0;
    for (char *tok = strtok(line, ",\r\n"); tok != NULL; tok = strtok(NULL, ",\r\n"), idx++)
    {
        if (strcmp(tok, "t_phys_s") == 0) col_t = idx;
        else if (strcmp(tok, "ftot") == 0) col_f = idx;
    }
    if (col_t < 0 || col_f < 0)
    {
        fclose(fp);
        return -1;
    }

    size_t cap = 8192u;
    out->t_s   = (double *) malloc(sizeof(double) * cap);
    out->ftot  = (double *) malloc(sizeof(double) * cap);
    if (!out->t_s || !out->ftot)
    {
        flux_series_free(out);
        fclose(fp);
        return -1;
    }

    int max_col = (col_t > col_f) ? col_t : col_f;
    while (fgets(line, sizeof(line), fp) != NULL)
    {
        double tv = 0.0;
        double fv = 0.0;
        int    got_t = 0;
        int    got_f = 0;
        char  *p     = line;
        for (int c = 0; c <= max_col && p && *p; c++)
        {
            char *comma = strchr(p, ',');
            if (c == col_t)
            {
                tv    = strtod(p, NULL);
                got_t = 1;
            }
            if (c == col_f)
            {
                fv    = strtod(p, NULL);
                got_f = 1;
            }
            if (!comma) break;
            p = comma + 1;
        }
        if (got_t && got_f)
        {
            if (out->n >= cap)
            {
                cap     *= 2u;
                double *nt = (double *) realloc(out->t_s, sizeof(double) * cap);
                double *nf = (double *) realloc(out->ftot, sizeof(double) * cap);
                if (!nt || !nf)
                {
                    free(nt ? nt : out->t_s);
                    free(nf ? nf : out->ftot);
                    memset(out, 0, sizeof(*out));
                    fclose(fp);
                    return -1;
                }
                out->t_s  = nt;
                out->ftot = nf;
            }
            out->t_s[out->n]  = tv;
            out->ftot[out->n] = fv;
            out->n++;
        }
    }
    fclose(fp);
    return (out->n > 0u) ? 0 : -1;
}

static double flux_mean_range(const FLUX_SERIES *fs, double t0, double t1)
{
    if (!fs || fs->n == 0u) return 0.0;
    /* Binary search for first index >= t0 */
    size_t lo = 0u, hi = fs->n;
    while (lo < hi)
    {
        size_t mid = lo + ((hi - lo) >> 1u);
        if (fs->t_s[mid] < t0) lo = mid + 1u;
        else hi = mid;
    }
    size_t i0 = lo;
    double s  = 0.0;
    size_t c  = 0u;
    for (size_t i = i0; i < fs->n && fs->t_s[i] <= t1; i++)
    {
        s += fs->ftot[i];
        c++;
    }
    if (c == 0u)
    {
        size_t idx = (i0 < fs->n) ? i0 : (fs->n - 1u);
        return fs->ftot[idx];
    }
    return s / (double) c;
}

/* ================================================================
 * 2.  CONCATENATED FITS TELEMETRY CUBE LOADER
 * ============================================================= */

static int load_concat_cubes(const char *pattern,
                             float     **data_out,
                             uint32_t   *nbmode_out,
                             size_t     *nframes_out)
{
    *data_out    = NULL;
    *nbmode_out  = 0u;
    *nframes_out = 0u;

    glob_t g;
    if (glob(pattern, 0, NULL, &g) != 0 || g.gl_pathc == 0)
    {
        globfree(&g);
        return -1;
    }

#ifdef USE_CFITSIO
    /* First pass: inspect headers to get exact total frames & NBmode */
    uint32_t nbmode    = 0u;
    size_t   tot_fr    = 0u;
    size_t  *file_nfr  = (size_t *) calloc(g.gl_pathc, sizeof(size_t));
    if (!file_nfr)
    {
        globfree(&g);
        return -1;
    }
    for (size_t fi = 0u; fi < g.gl_pathc; fi++)
    {
        fitsfile *fptr   = NULL;
        int       status = 0;
        if (fits_open_file(&fptr, g.gl_pathv[fi], READONLY, &status) != 0)
        {
            free(file_nfr);
            globfree(&g);
            return -1;
        }
        int  naxis    = 0;
        long naxes[4] = { 1, 1, 1, 1 };
        fits_get_img_dim(fptr, &naxis, &status);
        fits_get_img_size(fptr, (naxis > 4) ? 4 : naxis, naxes, &status);
        fits_close_file(fptr, &status);
        if (status != 0 || naxis < 2)
        {
            free(file_nfr);
            globfree(&g);
            return -1;
        }
        uint32_t m_cur = (uint32_t) naxes[0];
        size_t   f_cur = (naxis == 3) ? (size_t) naxes[2] : (size_t) naxes[1];
        if (naxis == 3 && naxes[1] > 1 && naxes[2] == 1) f_cur = (size_t) naxes[1];
        if (nbmode == 0u) nbmode = m_cur;
        else if (m_cur != nbmode)
        {
            fprintf(stderr, "cacao-modalbudget-replay: NBmode mismatch in %s (%u vs %u)\n",
                    g.gl_pathv[fi], m_cur, nbmode);
            free(file_nfr);
            globfree(&g);
            return -1;
        }
        file_nfr[fi] = f_cur;
        tot_fr      += f_cur;
    }

    float *buf = (float *) malloc(sizeof(float) * tot_fr * (size_t) nbmode);
    if (!buf)
    {
        free(file_nfr);
        globfree(&g);
        return -1;
    }

    size_t offset = 0u;
    for (size_t fi = 0u; fi < g.gl_pathc; fi++)
    {
        fitsfile *fptr   = NULL;
        int       status = 0;
        fits_open_file(&fptr, g.gl_pathv[fi], READONLY, &status);
        LONGLONG nelem  = (LONGLONG) file_nfr[fi] * (LONGLONG) nbmode;
        int      anynul = 0;
        fits_read_img(fptr, TFLOAT, 1, nelem, NULL, buf + offset, &anynul, &status);
        fits_close_file(fptr, &status);
        if (status != 0)
        {
            free(buf);
            free(file_nfr);
            globfree(&g);
            return -1;
        }
        offset += (size_t) nelem;
    }

    free(file_nfr);
    globfree(&g);
    *data_out    = buf;
    *nbmode_out  = nbmode;
    *nframes_out = tot_fr;
    return 0;
#else
    globfree(&g);
    fprintf(stderr, "cacao-modalbudget-replay: built without CFITSIO support\n");
    return -1;
#endif
}

/* ================================================================
 * 3.  CLI USAGE & MAIN REPLAY DRIVER
 * ============================================================= */

static void print_usage(const char *prog)
{
    printf(
        "Usage: %s [OPTIONS]\n"
        "\n"
        "Ultra-fast standalone C replay of CACAO / cacaosim modal telemetry producing a\n"
        "per-mode & time-trace quantitative residual variance breakdown.\n"
        "\n"
        "Run-directory auto-discovery:\n"
        "  --rundir DIR          Simulation/telemetry run directory (auto-discovers FITS/CSV/JSON)\n"
        "  --stage N             Stage/loop index inside rundir (default: 1)\n"
        "\n"
        "Explicit input overrides (optional):\n"
        "  --ol-glob PATTERN     Glob for modevalOL FITS cubes\n"
        "  --wfs-glob PATTERN    Glob for modevalWFS FITS cubes\n"
        "  --pf-glob PATTERN     Glob for modevalPF FITS cubes (PFres reconstructed via latency)\n"
        "  --pfres-glob PATTERN  Glob for pre-computed modevalPFres FITS cubes\n"
        "  --kernel FILE         Optional dynpsol FIR plant kernel FITS\n"
        "\n"
        "Outputs:\n"
        "  --outcsv FILE         Output time-trace CSV path (default: none)\n"
        "  --outfits FILE        Output steady-state per-mode [NBmode x 14] variance FITS [nm^2]\n"
        "  --outwf FILE          Output [NBmode x Nslices x 4] waterfall FITS (tot,phot+ron,lag,vib+dc)\n"
        "\n"
        "Physics & estimator overrides:\n"
        "  --fs HZ               Loop frame rate [Hz]\n"
        "  --latency FR          Total loop latency [frames]\n"
        "  --wfsfact VAL         WFS-to-OL scalar factor\n"
        "  --ron E               WFS detector readout noise [e- RMS] (default: 0.8 stg1 / 0.2 stg2)\n"
        "  --flux PH             Constant total WFS flux [e-/frame] (if no pyrwfs CSV)\n"
        "  --eta-phot FRAC       Direct photon-noise fraction [0..1] override (disables flux/RON calc)\n"
        "  --dm-diam VAL         DM active diameter in pupil units (default: parsed from .bench)\n"
        "  --if-coupling VAL     DM Gaussian IF coupling (default: parsed from .bench)\n"
        "  --gain VAL            Fallback scalar integrator gain if no mopt_gain_hist.fits (0.2)\n"
        "  --mult VAL            Fallback scalar integrator mult if no mopt_mult_hist.fits (0.99)\n"
        "  --pfmix VAL           Fallback scalar PF mix if no mopt_pfmix_hist.fits (0.0)\n"
        "  --pf-mode 0|1         1=parallel residual-integrator (default), 0=legacy convex\n"
        "  --pf-order P          EOF lookback order P\n"
        "  --pf-blocksize B      EOF block size B (non-translation mode)\n"
        "  --pf-trans 0|1        1=translation [Self,Dx,Dy] EOF, 0=block/diagonal EOF\n"
        "  --pf-leak VAL         PF leak factor matching mfilt (default: 0.0)\n"
        "  --slice-len N         Slice cadence [frames] (default: 256)\n"
        "  --tau-fast S          High-SNR EWMA memory [s] (default: 1.5)\n"
        "  --tau-faint S         Low-SNR EWMA memory [s] (default: 3.0)\n"
        "  --snr-mid VAL         SNR midpoint for memory blend (default: 1.0)\n"
        "  --vib-thr VAL         Harmonic vibration peak ratio threshold (default: 4.5)\n"
        "  --vib-mode-max N      Max mode index scanned for vibrations (default: 64)\n"
        "  --t-ss S              Steady-state summary start time [s] (default: 3.0)\n"
        "  --threads N           OpenMP threads (default: auto/max)\n"
        "  --quiet               Suppress stdout summary table\n"
        "  -h, --help            Show this help message\n",
        prog);
}

static int cmp_double_asc(const void *a, const void *b)
{
    double da = *(const double *) a;
    double db = *(const double *) b;
    return (da > db) - (da < db);
}

int main(int argc, char **argv)
{
    const char *rundir     = NULL;
    int         stage      = 1;
    const char *ol_glob    = NULL;
    const char *wfs_glob   = NULL;
    const char *pf_glob    = NULL;
    const char *pfres_glob = NULL;
    const char *kern_path  = NULL;
    const char *outcsv     = NULL;
    const char *outfits    = NULL;
    const char *outwf      = NULL;

    double   cli_fs       = -1.0;
    float    cli_lat      = -1.0f;
    float    cli_wfsfact  = -1.0f;
    float    cli_ron      = -1.0f;
    float    cli_flux     = -1.0f;
    float    cli_eta_phot = -1.0f;
    float    cli_dm_diam  = -1.0f;
    float    cli_if_coup  = -1.0f;
    float    cli_gain     = 0.20f;
    float    cli_mult     = 0.99f;
    float    cli_pfmix    = 0.0f;
    int      cli_pf_mode  = 1;
    int      cli_pf_ord   = -1;
    int      cli_pf_blk   = -1;
    int      cli_pf_trans = -1;
    float    cli_pf_leak  = 0.0f;
    uint32_t slice_len    = 256u;
    double   tau_fast     = 1.5;
    double   tau_faint    = 3.0;
    double   snr_mid      = 1.0;
    float    vib_thr      = 4.5f;
    uint32_t vib_mmax     = 64u;
    double   t_ss         = 3.0;
    int      n_threads    = 0;
    int      quiet        = 0;

    for (int i = 1; i < argc; i++)
    {
        const char *a = argv[i];
        if (strcmp(a, "-h") == 0 || strcmp(a, "--help") == 0)
        {
            print_usage(argv[0]);
            return 0;
        }
        else if (strcmp(a, "--quiet") == 0) quiet = 1;
        else if (i + 1 < argc)
        {
            const char *v = argv[++i];
            if (strcmp(a, "--rundir") == 0) rundir = v;
            else if (strcmp(a, "--stage") == 0) stage = atoi(v);
            else if (strcmp(a, "--ol-glob") == 0) ol_glob = v;
            else if (strcmp(a, "--wfs-glob") == 0) wfs_glob = v;
            else if (strcmp(a, "--pf-glob") == 0) pf_glob = v;
            else if (strcmp(a, "--pfres-glob") == 0) pfres_glob = v;
            else if (strcmp(a, "--kernel") == 0) kern_path = v;
            else if (strcmp(a, "--outcsv") == 0) outcsv = v;
            else if (strcmp(a, "--outfits") == 0) outfits = v;
            else if (strcmp(a, "--outwf") == 0) outwf = v;
            else if (strcmp(a, "--fs") == 0) cli_fs = atof(v);
            else if (strcmp(a, "--latency") == 0) cli_lat = (float) atof(v);
            else if (strcmp(a, "--wfsfact") == 0) cli_wfsfact = (float) atof(v);
            else if (strcmp(a, "--ron") == 0) cli_ron = (float) atof(v);
            else if (strcmp(a, "--flux") == 0) cli_flux = (float) atof(v);
            else if (strcmp(a, "--eta-phot") == 0) cli_eta_phot = (float) atof(v);
            else if (strcmp(a, "--dm-diam") == 0) cli_dm_diam = (float) atof(v);
            else if (strcmp(a, "--if-coupling") == 0) cli_if_coup = (float) atof(v);
            else if (strcmp(a, "--gain") == 0) cli_gain = (float) atof(v);
            else if (strcmp(a, "--mult") == 0) cli_mult = (float) atof(v);
            else if (strcmp(a, "--pfmix") == 0) cli_pfmix = (float) atof(v);
            else if (strcmp(a, "--pf-mode") == 0) cli_pf_mode = atoi(v);
            else if (strcmp(a, "--pf-order") == 0) cli_pf_ord = atoi(v);
            else if (strcmp(a, "--pf-blocksize") == 0) cli_pf_blk = atoi(v);
            else if (strcmp(a, "--pf-trans") == 0) cli_pf_trans = atoi(v);
            else if (strcmp(a, "--pf-leak") == 0) cli_pf_leak = (float) atof(v);
            else if (strcmp(a, "--slice-len") == 0) slice_len = (uint32_t) atoi(v);
            else if (strcmp(a, "--tau-fast") == 0) tau_fast = atof(v);
            else if (strcmp(a, "--tau-faint") == 0) tau_faint = atof(v);
            else if (strcmp(a, "--snr-mid") == 0) snr_mid = atof(v);
            else if (strcmp(a, "--vib-thr") == 0) vib_thr = (float) atof(v);
            else if (strcmp(a, "--vib-mode-max") == 0) vib_mmax = (uint32_t) atoi(v);
            else if (strcmp(a, "--t-ss") == 0) t_ss = atof(v);
            else if (strcmp(a, "--threads") == 0) n_threads = atoi(v);
            else
            {
                fprintf(stderr, "Unknown option: %s\n", a);
                return 1;
            }
        }
        else
        {
            fprintf(stderr, "Missing value for option: %s\n", a);
            return 1;
        }
    }

    if (!rundir && !ol_glob)
    {
        print_usage(argv[0]);
        return 1;
    }

    struct timespec tw0, tw1;
    clock_gettime(CLOCK_MONOTONIC, &tw0);

    /* Defaults + auto-discovery from rundir */
    double   fs_hz        = (stage == 2) ? 2000.0 : 1000.0;
    float    lat_fr       = (stage == 2) ? 2.09f : 2.503f;
    float    wfsfact      = (stage == 2) ? 1.0417f : 1.0f;
    float    ron_e        = (stage == 2) ? 0.2f : 0.8f;
    float    dm_diam      = (stage == 2) ? 0.9986413f : 0.984375f;
    float    if_coup      = (stage == 2) ? 0.15f : 0.08f;
    uint32_t pf_order     = 24u;
    uint32_t pf_blocksize = 32u;
    int      pf_trans     = 1;

    if (rundir)
    {
        parse_pf_json(rundir, stage, &fs_hz, &lat_fr, &wfsfact, &pf_order, &pf_blocksize,
                      &pf_trans);
        parse_bench_dm(rundir, stage, &dm_diam, &if_coup);
    }
    if (cli_fs > 10.0) fs_hz = cli_fs;
    if (cli_lat > 0.5f) lat_fr = cli_lat;
    if (cli_wfsfact > 0.0f) wfsfact = cli_wfsfact;
    if (cli_ron >= 0.0f) ron_e = cli_ron;
    if (cli_dm_diam > 0.0f) dm_diam = cli_dm_diam;
    if (cli_if_coup > 0.0f) if_coup = cli_if_coup;
    if (cli_pf_ord > 0) pf_order = (uint32_t) cli_pf_ord;
    if (cli_pf_blk > 0) pf_blocksize = (uint32_t) cli_pf_blk;
    if (cli_pf_trans >= 0) pf_trans = cli_pf_trans;

    if (n_threads <= 0)
    {
#ifdef _OPENMP
        n_threads = omp_get_max_threads();
        if (n_threads > 8) n_threads = 8;
#else
        n_threads = 1;
#endif
    }

    /* Build default globs if rundir provided */
    char ol_pat[1024], wfs_pat[1024], pf_pat[1024], pfr_pat[1024];
    if (ol_glob) snprintf(ol_pat, sizeof(ol_pat), "%s", ol_glob);
    else snprintf(ol_pat, sizeof(ol_pat), "%s/telemetry/aol%d_modevalOL_*.fits", rundir, stage);

    if (wfs_glob) snprintf(wfs_pat, sizeof(wfs_pat), "%s", wfs_glob);
    else snprintf(wfs_pat, sizeof(wfs_pat), "%s/telemetry/aol%d_modevalWFS_*.fits", rundir, stage);

    if (pf_glob) snprintf(pf_pat, sizeof(pf_pat), "%s", pf_glob);
    else snprintf(pf_pat, sizeof(pf_pat), "%s/telemetry/aol%d_modevalPF_*.fits", rundir, stage);

    if (pfres_glob) snprintf(pfr_pat, sizeof(pfr_pat), "%s", pfres_glob);
    else snprintf(pfr_pat, sizeof(pfr_pat), "%s/telemetry/aol%d_modevalPFres_*.fits", rundir, stage);

    /* Load high-rate modal telemetry cubes */
    float   *ol_all  = NULL;
    float   *wfs_all = NULL;
    float   *pf_all  = NULL;
    float   *pfr_all = NULL;
    uint32_t nbmode = 0u, m_wfs = 0u, m_pf = 0u;
    size_t   nfr_ol = 0u, nfr_wfs = 0u, nfr_pf = 0u;

    if (load_concat_cubes(ol_pat, &ol_all, &nbmode, &nfr_ol) != 0 || nbmode == 0u ||
        nfr_ol < slice_len)
    {
        fprintf(stderr, "cacao-modalbudget-replay: failed loading OL telemetry '%s'\n", ol_pat);
        return 1;
    }
    if (load_concat_cubes(wfs_pat, &wfs_all, &m_wfs, &nfr_wfs) != 0 || m_wfs != nbmode)
    {
        fprintf(stderr, "cacao-modalbudget-replay: failed loading WFS telemetry '%s'\n", wfs_pat);
        free(ol_all);
        return 1;
    }
    size_t n_tot = (nfr_ol < nfr_wfs) ? nfr_ol : nfr_wfs;

    int has_pf_data = 0;
    if (load_concat_cubes(pfr_pat, &pfr_all, &m_pf, &nfr_pf) == 0 && m_pf == nbmode &&
        nfr_pf >= slice_len)
    {
        has_pf_data = 1;
        if (nfr_pf < n_tot) n_tot = nfr_pf;
    }
    else if (load_concat_cubes(pf_pat, &pf_all, &m_pf, &nfr_pf) == 0 && m_pf == nbmode &&
             nfr_pf >= slice_len)
    {
        has_pf_data = 1;
        if (nfr_pf < n_tot) n_tot = nfr_pf;
        /* Reconstruct exact delayed PF residual: PFres[t] = OL[t] - (lf*PF[t-li-1] + (1-lf)*PF[t-li]) */
        pfr_all = (float *) malloc(sizeof(float) * n_tot * (size_t) nbmode);
        if (!pfr_all)
        {
            fprintf(stderr, "cacao-modalbudget-replay: OOM allocating PFres buffer\n");
            free(ol_all);
            free(wfs_all);
            free(pf_all);
            return 1;
        }
        int   li = (int) floor((double) lat_fr);
        float lf = lat_fr - (float) li;
        float w0 = 1.0f - lf;
        if (li < 0) li = 0;
        size_t li1 = (size_t) li + 1u;

#pragma omp parallel for schedule(static) num_threads(n_threads) if (parallel : n_threads > 1)
        for (size_t t = 0u; t < n_tot; t++)
        {
            const float *ol_t  = &ol_all[t * nbmode];
            float       *pfr_t = &pfr_all[t * nbmode];
            if (t < li1)
            {
                const float *pf0 = pf_all;
                for (uint32_t m = 0u; m < nbmode; m++) pfr_t[m] = ol_t[m] - pf0[m];
            }
            else
            {
                const float *pfa = &pf_all[(t - li1) * nbmode];
                const float *pfb = &pf_all[(t - (size_t) li) * nbmode];
#pragma omp simd
                for (uint32_t m = 0u; m < nbmode; m++)
                {
                    pfr_t[m] = ol_t[m] - (lf * pfa[m] + w0 * pfb[m]);
                }
            }
        }
        free(pf_all);
        pf_all = NULL;
    }

    /* Configure engine */
    MBUDGET_CFG cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.fs_hz             = fs_hz;
    cfg.latency_fr        = lat_fr;
    cfg.slice_len         = slice_len;
    cfg.nseg_hi           = 256u;
    cfg.decim             = 16u;
    cfg.l_dec             = 128u;
    cfg.pf_mode           = (uint32_t) cli_pf_mode;
    cfg.pf_order          = pf_order;
    cfg.pf_blocksize      = pf_blocksize;
    cfg.pf_trans          = pf_trans;
    cfg.pf_leak           = cli_pf_leak;
    cfg.pf_leak_start     = 64u;
    cfg.tau_fast_s        = tau_fast;
    cfg.tau_faint_s       = tau_faint;
    cfg.snr_mid           = snr_mid;
    cfg.hf_lo_frac        = 0.32f;
    cfg.hf_hi_frac        = 0.46f;
    cfg.vib_ratio_thr     = vib_thr;
    cfg.vib_max_freq_frac = 0.30f;
    cfg.vib_mode_max      = (vib_mmax < nbmode) ? vib_mmax : nbmode;
    cfg.wfsfact           = wfsfact;
    cfg.og_scalar         = 1.0f;
    cfg.rg_floor          = 0.25f;
    cfg.n_threads         = n_threads;

    MBUDGET_STATE st;
    if (mbudget_state_init(&st, nbmode, &cfg) != 0)
    {
        fprintf(stderr, "cacao-modalbudget-replay: failed initializing engine state\n");
        free(ol_all);
        free(wfs_all);
        free(pfr_all);
        return 1;
    }

    /* Optional dynpsol FIR kernel */
    MBUDGET_KERN kern;
    memset(&kern, 0, sizeof(kern));
    if (kern_path) mbudget_load_kernel_fits(&kern, nbmode, kern_path);
    mbudget_geom_update_plant(&st.geom, &kern, lat_fr);

    /* Calibration vectors & physical scaling */
    float *wfs_scale = (float *) malloc(sizeof(float) * nbmode);
    float *og_vec    = (float *) malloc(sizeof(float) * nbmode);
    float *rv_ol     = NULL;
    for (uint32_t m = 0u; m < nbmode; m++)
    {
        wfs_scale[m] = wfsfact;
        og_vec[m]    = 1.0f;
    }

    float      *g_hist = NULL, *a_hist = NULL, *u_hist = NULL;
    uint32_t    n_ghist = 0u;
    float       n_det_lit = 1.0f;
    FLUX_SERIES flux_ts;
    memset(&flux_ts, 0, sizeof(flux_ts));

    if (rundir)
    {
        char fpath[1024];
        int  na = 0;
        long ax[4];

        /* 1) Physical scale_nm from CMmodesDM + csim_pup */
        snprintf(fpath, sizeof(fpath), "%s/telemetry/calib_stg%d/CMmodesDM.fits", rundir, stage);
        float *cm = mbudget_load_fits_f32(fpath, &na, ax);
        if (cm && na == 3 && (uint32_t) ax[2] >= nbmode)
        {
            int  pna = 0;
            long pax[4];
            snprintf(fpath, sizeof(fpath), "%s/telemetry/csim_pup.fits", rundir);
            float *pup = mbudget_load_fits_f32(fpath, &pna, pax);
            if (!pup)
            {
                snprintf(fpath, sizeof(fpath), "%s/csim_pup.fits", rundir);
                pup = mbudget_load_fits_f32(fpath, &pna, pax);
            }
            uint32_t nwf = (pup && pna >= 2) ? (uint32_t) pax[0] : 0u;
            mbudget_compute_dm_scale_nm(cm, nbmode, (uint32_t) ax[0], (uint32_t) ax[1], pup, nwf,
                                        dm_diam, if_coup, st.scale_nm);
            for (uint32_t m = 0u; m < nbmode; m++) st.scale2[m] = st.scale_nm[m] * st.scale_nm[m];
            free(pup);
        }
        free(cm);

        /* 2) mWFSfact, wfsRecGain, wfsRecVar */
        snprintf(fpath, sizeof(fpath), "%s/aol%d_mWFSfact.fits", rundir, stage);
        float *mw = mbudget_load_fits_f32(fpath, &na, ax);
        snprintf(fpath, sizeof(fpath), "%s/aol%d_wfsRecGain.fits", rundir, stage);
        float *rg = mbudget_load_fits_f32(fpath, &na, ax);
        snprintf(fpath, sizeof(fpath), "%s/aol%d_wfsRecVar.fits", rundir, stage);
        float *rv = mbudget_load_fits_f32(fpath, &na, ax);
        if (rv) rv_ol = (float *) malloc(sizeof(float) * nbmode);
        for (uint32_t m = 0u; m < nbmode; m++)
        {
            float mwm    = (mw && isfinite(mw[m]) && mw[m] > 1.0e-4f) ? mw[m] : 1.0f;
            float rgm    = (rg && isfinite(rg[m]) && rg[m] > cfg.rg_floor) ? rg[m] : cfg.rg_floor;
            if (!rg) rgm = 1.0f;
            float sc     = wfsfact * mwm / rgm;
            wfs_scale[m] = sc;
            float mwc    = (mwm < 0.2f) ? 0.2f : ((mwm > 5.0f) ? 5.0f : mwm);
            og_vec[m]    = 1.0f / mwc;
            if (rv && rv_ol) rv_ol[m] = rv[m] * sc * sc;
        }
        free(mw);
        free(rg);
        free(rv);

        /* 3) EOF matrices */
        if (has_pf_data)
        {
            int  mna = 0, tna = 0, lna = 0;
            long max_[4], tax[4], lax[4];
            snprintf(fpath, sizeof(fpath), "%s/aol%d_eofPFmat.fits", rundir, stage);
            float *pfm = mbudget_load_fits_f32(fpath, &mna, max_);
            snprintf(fpath, sizeof(fpath), "%s/aol%d_eofPFmat_trans.fits", rundir, stage);
            float *pft = mbudget_load_fits_f32(fpath, &tna, tax);
            snprintf(fpath, sizeof(fpath), "%s/aol%d_eofPFmat_lo.fits", rundir, stage);
            float *pflo = mbudget_load_fits_f32(fpath, &lna, lax);
            if (pfm && mna == 2 && (uint32_t) max_[1] >= nbmode)
            {
                uint32_t tk = (pft && tna == 3 && (uint32_t) tax[1] >= nbmode && tax[2] == 3)
                                  ? (uint32_t) tax[0]
                                  : 0u;
                uint32_t nl = (pflo && lna == 2 && lax[0] == lax[1] * (long) pf_order)
                                  ? (uint32_t) lax[1]
                                  : 0u;
                mbudget_eof_update(&st.eof, &st.geom, pfm, (uint32_t) max_[0], pf_trans, pf_order,
                                   pf_blocksize, tk ? pft : NULL, tk, nl ? pflo : NULL, nl);
            }
            free(pfm);
            free(pft);
            free(pflo);
        }

        /* 4) modalopt live gain/mult/pfmix histories */
        snprintf(fpath, sizeof(fpath), "%s/aol%d_mopt_gain_hist.fits", rundir, stage);
        g_hist = mbudget_load_fits_f32(fpath, &na, ax);
        if (g_hist && na == 2 && (uint32_t) ax[0] == nbmode)
        {
            n_ghist = (uint32_t) ax[1];
            snprintf(fpath, sizeof(fpath), "%s/aol%d_mopt_mult_hist.fits", rundir, stage);
            a_hist = mbudget_load_fits_f32(fpath, &na, ax);
            snprintf(fpath, sizeof(fpath), "%s/aol%d_mopt_pfmix_hist.fits", rundir, stage);
            u_hist = mbudget_load_fits_f32(fpath, &na, ax);
        }
        else
        {
            free(g_hist);
            g_hist = NULL;
        }

        /* 5) wfsref + wfsmask -> exact n_det_lit, and pyrwfs_tlm_stg<S>.csv -> ftot(t) */
        snprintf(fpath, sizeof(fpath), "%s/telemetry/calib_stg%d/wfsref.fits", rundir, stage);
        float *wref = mbudget_load_fits_f32(fpath, &na, ax);
        if (wref && na >= 2)
        {
            size_t npix = (size_t) ax[0] * (size_t) ax[1];
            snprintf(fpath, sizeof(fpath), "%s/telemetry/calib_stg%d/wfsmask.fits", rundir, stage);
            int  mna = 0;
            long max_[4];
            float *wmsk = mbudget_load_fits_f32(fpath, &mna, max_);
            n_det_lit   = mbudget_compute_n_det_lit(
                wref, (wmsk && (size_t) max_[0] * (size_t) max_[1] == npix) ? wmsk : NULL, npix);
            free(wmsk);
        }
        free(wref);

        snprintf(fpath, sizeof(fpath), "%s/pyrwfs_tlm_stg%d.csv", rundir, stage);
        load_pyrwfs_flux_csv(fpath, &flux_ts);
    }

    /* Fallback static gain/mult/pfmix arrays */
    float *g_def = (float *) malloc(sizeof(float) * nbmode);
    float *a_def = (float *) malloc(sizeof(float) * nbmode);
    float *u_def = (float *) malloc(sizeof(float) * nbmode);
    for (uint32_t m = 0u; m < nbmode; m++)
    {
        g_def[m] = cli_gain;
        a_def[m] = cli_mult;
        u_def[m] = has_pf_data ? cli_pfmix : 0.0f;
    }

    const size_t n_slices = n_tot / slice_len;
    double      *solve_ms_arr = (double *) calloc(n_slices, sizeof(double));
    double      *pm_ss_acc    = outfits ? (double *) calloc((size_t) MB_N_COLS * nbmode, sizeof(double))
                                        : NULL;
    float       *wf_cube      = outwf ? (float *) calloc(4u * n_slices * (size_t) nbmode, sizeof(float))
                                      : NULL;

    FILE *csv_fp = NULL;
    if (outcsv && outcsv[0] != '\0')
    {
        csv_fp = fopen(outcsv, "w");
        if (!csv_fp)
        {
            fprintf(stderr, "cacao-modalbudget-replay: failed opening CSV '%s'\n", outcsv);
        }
    }

    /* Steady-state accumulators (t >= t_ss) */
    double ss_var[MB_N_COLS];
    memset(ss_var, 0, sizeof(ss_var));
    double ss_clos = 0.0, ss_ef = 0.0, ss_rho = 0.0, ss_eta = 0.0, ss_nopf_v = 0.0;
    size_t ss_cnt  = 0u;
    int    hdr_written = 0;

    for (size_t s = 0u; s < n_slices; s++)
    {
        struct timespec ts0, ts1;
        clock_gettime(CLOCK_MONOTONIC, &ts0);

        size_t i0 = s * slice_len;
        size_t i1 = i0 + slice_len;
        double t0 = (double) i0 / fs_hz;
        double t1 = (double) i1 / fs_hz;

        const float *g_cur = g_def;
        const float *a_cur = a_def;
        const float *u_cur = u_def;
        if (g_hist && n_ghist > 0u)
        {
            size_t h_idx = (n_slices > 1u)
                               ? (size_t) llround((double) s * (double) (n_ghist - 1u) /
                                                  (double) (n_slices - 1u))
                               : 0u;
            if (h_idx >= n_ghist) h_idx = n_ghist - 1u;
            g_cur = &g_hist[h_idx * nbmode];
            if (a_hist) a_cur = &a_hist[h_idx * nbmode];
            if (u_hist) u_cur = &u_hist[h_idx * nbmode];
        }

        float eta_p = 1.0f;
        if (cli_eta_phot >= 0.0f)
        {
            eta_p = (cli_eta_phot > 1.0f) ? 1.0f : cli_eta_phot;
        }
        else if (flux_ts.n > 0u || cli_flux > 0.0f)
        {
            double ftot = (flux_ts.n > 0u) ? flux_mean_range(&flux_ts, t0, t1) : (double) cli_flux;
            double ibar = ftot / ((n_det_lit > 1.0f) ? (double) n_det_lit : 1.0);
            eta_p       = (float) (ibar / (ibar + (double) ron_e * (double) ron_e + 1.0e-9));
        }

        const float *ol_sl  = &ol_all[i0 * nbmode];
        const float *wfs_sl = &wfs_all[i0 * nbmode];
        const float *pfr_sl = (has_pf_data && pfr_all) ? &pfr_all[i0 * nbmode] : NULL;

        mbudget_ingest_and_update_psd(&st, &cfg, ol_sl, wfs_sl, wfs_scale, pfr_sl, NULL, slice_len);

        MBUDGET_SUMMARY sum;
        mbudget_eval_step(&st, &cfg, g_cur, a_cur, u_cur, NULL, og_vec, rv_ol, has_pf_data, 0,
                          eta_p, &sum);

        clock_gettime(CLOCK_MONOTONIC, &ts1);
        double dt_ms = ((double) (ts1.tv_sec - ts0.tv_sec) * 1.0e3) +
                       ((double) (ts1.tv_nsec - ts0.tv_nsec) * 1.0e-6);
        sum.solve_ms    = dt_ms;
        solve_ms_arr[s] = dt_ms;

        if (csv_fp)
        {
            if (!hdr_written)
            {
                mbudget_csv_write_header(csv_fp, sum.n_bands, sum.band_edges);
                hdr_written = 1;
            }
            mbudget_csv_write_row(csv_fp, &sum);
        }

        if (wf_cube)
        {
            const float *c_tot = &st.out_cols[(size_t) MB_COL_TOT_SKY * nbmode];
            const float *c_ph  = &st.out_cols[(size_t) MB_COL_PHOT * nbmode];
            const float *c_rn  = &st.out_cols[(size_t) MB_COL_RON * nbmode];
            const float *c_lg  = &st.out_cols[(size_t) MB_COL_LAG_PRED * nbmode];
            const float *c_dc  = &st.out_cols[(size_t) MB_COL_DC_LEAK * nbmode];
            const float *c_vb  = &st.out_cols[(size_t) MB_COL_VIB * nbmode];
            size_t       pln   = n_slices * (size_t) nbmode;
            float       *p0    = &wf_cube[0u * pln + s * nbmode];
            float       *p1    = &wf_cube[1u * pln + s * nbmode];
            float       *p2    = &wf_cube[2u * pln + s * nbmode];
            float       *p3    = &wf_cube[3u * pln + s * nbmode];
            for (uint32_t m = 0u; m < nbmode; m++)
            {
                p0[m] = c_tot[m];
                p1[m] = c_ph[m] + c_rn[m];
                p2[m] = c_lg[m];
                p3[m] = c_dc[m] + c_vb[m];
            }
        }

        if (sum.t_s >= t_ss)
        {
            for (int c = 0; c < MB_N_COLS; c++) ss_var[c] += sum.var_tot[c];
            ss_nopf_v += sum.var_tot[MB_COL_NOPF_LAG] + sum.var_tot[MB_COL_NOPF_NOISE];
            ss_clos   += sum.closure_ratio;
            ss_ef     += sum.emp_vs_fisher;
            ss_rho    += sum.wfs_rho_d_med;
            ss_eta    += sum.eta_phot;
            if (pm_ss_acc)
            {
                for (size_t k = 0u; k < (size_t) MB_N_COLS * nbmode; k++)
                {
                    pm_ss_acc[k] += (double) st.out_cols[k];
                }
            }
            ss_cnt++;
        }
    }

    if (csv_fp)
    {
        fflush(csv_fp);
        fclose(csv_fp);
    }

    /* Write optional steady-state per-mode FITS table [NBmode x 14] */
    if (outfits && pm_ss_acc && ss_cnt > 0u)
    {
        float *pm_f32 = (float *) malloc(sizeof(float) * (size_t) MB_N_COLS * nbmode);
        if (pm_f32)
        {
            double inv_ss = 1.0 / (double) ss_cnt;
            for (size_t k = 0u; k < (size_t) MB_N_COLS * nbmode; k++)
            {
                pm_f32[k] = (float) (pm_ss_acc[k] * inv_ss);
            }
            mbudget_write_fits_2d_f32(outfits, pm_f32, nbmode, MB_N_COLS);
            free(pm_f32);
        }
    }

    /* Write optional waterfall FITS [NBmode x n_slices x 4] */
    if (outwf && wf_cube && n_slices > 0u)
    {
        mbudget_write_fits_3d_f32(outwf, wf_cube, nbmode, (uint32_t) n_slices, 4u);
    }

    clock_gettime(CLOCK_MONOTONIC, &tw1);
    double wall_s = ((double) (tw1.tv_sec - tw0.tv_sec)) + ((double) (tw1.tv_nsec - tw0.tv_nsec) * 1.0e-9);

    /* Compute median and p95 per-slice compute latency */
    qsort(solve_ms_arr, n_slices, sizeof(double), cmp_double_asc);
    double med_ms = (n_slices > 0u) ? solve_ms_arr[n_slices / 2u] : 0.0;
    double p95_ms = (n_slices > 0u) ? solve_ms_arr[(size_t) ((double) (n_slices - 1u) * 0.95)] : 0.0;
    double slice_period_ms = 1000.0 * (double) slice_len / fs_hz;

    if (!quiet)
    {
        double inv_ss = (ss_cnt > 0u) ? (1.0 / (double) ss_cnt) : 1.0;
        printf("=== cacao-modalbudget-replay (stage=%d, M=%u, %.0f Hz, %zu slices / %.1f s, threads=%d) ===\n",
               stage, nbmode, fs_hz, n_slices, (double) (n_slices * slice_len) / fs_hz, n_threads);
        if (ss_cnt > 0u)
        {
            printf("Steady-state (t >= %.1f s, %zu slices) RMS [nm OPD]:\n", t_ss, ss_cnt);
            printf("  Tot=%.2f  [Phot=%.2f  RON=%.2f  Lag/Pred=%.2f  DC=%.2f  Vib=%.2f]\n",
                   sqrt(fmax(ss_var[MB_COL_TOT_SKY] * inv_ss, 0.0)),
                   sqrt(fmax(ss_var[MB_COL_PHOT] * inv_ss, 0.0)),
                   sqrt(fmax(ss_var[MB_COL_RON] * inv_ss, 0.0)),
                   sqrt(fmax(ss_var[MB_COL_LAG_PRED] * inv_ss, 0.0)),
                   sqrt(fmax(ss_var[MB_COL_DC_LEAK] * inv_ss, 0.0)),
                   sqrt(fmax(ss_var[MB_COL_VIB] * inv_ss, 0.0)));
            printf("  Diag: Ovsh=%.2f  xEOF=%.2f  NoPF=%.2f (Lag=%.2f, Noi=%.2f)\n",
                   sqrt(fmax(ss_var[MB_COL_OVERSHOOT] * inv_ss, 0.0)),
                   sqrt(fmax(ss_var[MB_COL_NOISE_XEOF] * inv_ss, 0.0)),
                   sqrt(fmax(ss_nopf_v * inv_ss, 0.0)),
                   sqrt(fmax(ss_var[MB_COL_NOPF_LAG] * inv_ss, 0.0)),
                   sqrt(fmax(ss_var[MB_COL_NOPF_NOISE] * inv_ss, 0.0)));
            printf("  QA  : Closure=%.4f  Emp/Fisher=%.3f  rho(d)=%+.4f  eta_phot=%.3f\n",
                   ss_clos * inv_ss, ss_ef * inv_ss, ss_rho * inv_ss, ss_eta * inv_ss);
        }
        printf("  Perf: solve median=%.2f ms/sl  p95=%.2f ms/sl  (budget=%.1f ms/sl -> %.1fx realtime) | total wall=%.2f s\n",
               med_ms, p95_ms, slice_period_ms, (med_ms > 1e-6) ? (slice_period_ms / med_ms) : 0.0,
               wall_s);
    }

    free(wf_cube);
    free(pm_ss_acc);
    free(solve_ms_arr);
    free(g_def);
    free(a_def);
    free(u_def);
    free(g_hist);
    free(a_hist);
    free(u_hist);
    free(wfs_scale);
    free(og_vec);
    free(rv_ol);
    flux_series_free(&flux_ts);
    mbudget_kern_free(&kern);
    mbudget_state_free(&st);
    free(ol_all);
    free(wfs_all);
    free(pfr_all);
    return 0;
}
