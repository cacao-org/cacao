// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    measure_dyn_resp_io.c
 * @brief   FITS input/output and auxiliary diagnostic writers (`resp3D.fits`,
 *          `_cnt.fits`, `_tmean.fits`, `_static.fits`, `_asym.fits`, `_meta.txt`)
 *          for cacaoac-measdynresp.
 */

#include <errno.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#ifdef _OPENMP
#    include <omp.h>
#endif

#include "measure_dyn_resp_internal.h"
#include "COREMOD_iofits/COREMOD_iofits.h"

int mdr_load_fits_f32(const char *fname, float **out_data, int *out_naxis, long out_naxes[3])
{
    *out_data    = NULL;
    *out_naxis   = 0;
    out_naxes[0] = 1;
    out_naxes[1] = 1;
    out_naxes[2] = 1;

#ifdef USE_CFITSIO
    fitsfile *fptr   = NULL;
    int       status = 0;

    if (fits_open_file(&fptr, fname, READONLY, &status) != 0)
    {
        fprintf(stderr, "measdynresp: cannot open FITS '%s' (cfitsio status=%d)\n", fname, status);
        return -1;
    }

    int  naxis    = 0;
    long naxes[4] = { 1, 1, 1, 1 };
    fits_get_img_dim(fptr, &naxis, &status);
    if (status != 0 || naxis < 1 || naxis > 3)
    {
        fprintf(stderr, "measdynresp: unsupported FITS naxis=%d in '%s'\n", naxis, fname);
        fits_close_file(fptr, &status);
        return -1;
    }
    fits_get_img_size(fptr, naxis, naxes, &status);
    if (status != 0)
    {
        fits_close_file(fptr, &status);
        return -1;
    }

    size_t nelem = 1;
    for (int i = 0; i < naxis; i++)
    {
        out_naxes[i] = naxes[i];
        nelem       *= (size_t) naxes[i];
    }
    *out_naxis = naxis;

    float *buf = (float *) malloc(sizeof(float) * nelem);
    if (buf == NULL)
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
        fprintf(stderr, "measdynresp: error reading FITS '%s' (status=%d)\n", fname, status);
        return -1;
    }
    *out_data = buf;
    return 0;
#else
    (void) fname;
    fprintf(stderr, "measdynresp: built without CFITSIO support\n");
    return -1;
#endif
}

int mdr_write_fits_atomic(const char     *raw_path,
                          int             bitpix,
                          int             datatype,
                          int             naxis,
                          const long     *naxes,
                          const void     *data,
                          const MDR_META *meta)
{
    if (raw_path == NULL || raw_path[0] == '\0')
    {
        return -1;
    }
    const char *path = (raw_path[0] == '!') ? (raw_path + 1) : raw_path;
    mdr_ensure_parent_dir(path);

#ifdef USE_CFITSIO
    char tmp_path[STRINGMAXLEN_FULLFILENAME];
    char cfits_path[STRINGMAXLEN_FULLFILENAME];
    snprintf(tmp_path, sizeof(tmp_path), "%s.%d.tmp", path, (int) getpid());
    snprintf(cfits_path, sizeof(cfits_path), "!%s", tmp_path);

    fitsfile *fptr   = NULL;
    int       status = 0;

    if (fits_create_file(&fptr, cfits_path, &status) != 0)
    {
        fprintf(stderr, "measdynresp: fits_create_file '%s' failed (status=%d)\n", tmp_path,
                status);
        return -1;
    }

    LONGLONG nelem = 1;
    long     ax[3] = { 1, 1, 1 };
    for (int i = 0; i < naxis; i++)
    {
        ax[i]  = naxes[i];
        nelem *= (LONGLONG) naxes[i];
    }

    fits_create_img(fptr, bitpix, naxis, ax, &status);

    if (meta != NULL)
    {
        double dval;
        long   lval;

        dval = meta->wfsfreq;
        fits_update_key(fptr, TDOUBLE, "WFSFREQ", &dval, "WFS frame rate [Hz]", &status);
        dval = meta->wfsdt;
        fits_update_key(fptr, TDOUBLE, "WFSDT", &dval, "WFS frame period [s]", &status);
        lval = (long) meta->nbsubfr;
        fits_update_key(fptr, TLONG, "NBSUBFR", &lval, "Sub-frame phase bins per WFS frame",
                        &status);
        dval = meta->dt_sec;
        fits_update_key(fptr, TDOUBLE, "DT_SEC", &dval, "Time-bin width [s]", &status);
        lval = (long) meta->q0_bin;
        fits_update_key(fptr, TLONG, "Q0_BIN", &lval, "Zero-lag bin index", &status);
        lval = (long) meta->nbrespfr;
        fits_update_key(fptr, TLONG, "NBRESPFR", &lval, "Post-poke response window [frames]",
                        &status);
        lval = (long) meta->nbprefr;
        fits_update_key(fptr, TLONG, "NBPREFR", &lval, "Pre-poke baseline frames averaged",
                        &status);
        dval = meta->ampl;
        fits_update_key(fptr, TDOUBLE, "AMPL", &dval, "Nominal poke amplitude", &status);
        lval = (long) meta->pokemode;
        fits_update_key(fptr, TLONG, "POKEMODE", &lval, "0=4seg, 1=pushpull, 2=unipolar", &status);
        lval = (long) meta->n_out;
        fits_update_key(fptr, TLONG, "NBOUT", &lval, "Output axis size (sensed modes/pixels)",
                        &status);
        lval = (long) meta->n_in;
        fits_update_key(fptr, TLONG, "NBIN", &lval, "Input axis size (poked modes)", &status);
        lval = (long) meta->n_t;
        fits_update_key(fptr, TLONG, "NBT", &lval, "Time axis size (bins)", &status);
        lval = (long) meta->wfsx;
        fits_update_key(fptr, TLONG, "WFSSIZEX", &lval, "Original streamout X size", &status);
        lval = (long) meta->wfsy;
        fits_update_key(fptr, TLONG, "WFSSIZEY", &lval, "Original streamout Y size", &status);
        lval = (long) meta->dmx;
        fits_update_key(fptr, TLONG, "DMSIZEX", &lval, "Original streamin X size", &status);
        lval = (long) meta->dmy;
        fits_update_key(fptr, TLONG, "DMSIZEY", &lval, "Original streamin Y size", &status);
        dval = meta->jitter_us;
        fits_update_key(fptr, TDOUBLE, "JITTERUS", &dval, "Poke timing RMS jitter [us]", &status);
        lval = (long) meta->dropped_frames;
        fits_update_key(fptr, TLONG, "NDROP", &lval, "Detected dropped WFS frames", &status);
        lval = (long) meta->late_pokes;
        fits_update_key(fptr, TLONG, "NLATEPK", &lval, "Skipped late-poke overruns", &status);
        lval = (long) meta->lockstep;
        fits_update_key(fptr, TLONG, "LOCKSTEP", &lval, "1=trigstream lockstep, 0=wall-clock",
                        &status);
        lval = (long) meta->completed_cycles;
        fits_update_key(fptr, TLONG, "NCYCLE", &lval, "Completed outer cycles", &status);
    }

    fits_write_img(fptr, datatype, 1, nelem, (void *) data, &status);
    fits_close_file(fptr, &status);

    if (status != 0)
    {
        remove(tmp_path);
        fprintf(stderr, "measdynresp: FITS write failed for '%s' (status=%d)\n", path, status);
        return -1;
    }

    if (rename(tmp_path, path) != 0)
    {
        remove(tmp_path);
        fprintf(stderr, "measdynresp: rename '%s' -> '%s' failed: %s\n", tmp_path, path,
                strerror(errno));
        return -1;
    }
    return 0;
#else
    (void) bitpix;
    (void) datatype;
    (void) naxis;
    (void) naxes;
    (void) data;
    (void) meta;
    return -1;
#endif
}

static void mdr_build_aux_path(const char *outcube,
                               const char *outdir,
                               const char *suffix,
                               char       *dst,
                               size_t      dst_sz)
{
    const char *cube = (outcube[0] == '!') ? (outcube + 1) : outcube;
    if (outdir != NULL && outdir[0] != '\0')
    {
        snprintf(dst, dst_sz, "%s/resp3D%s", outdir, suffix);
        return;
    }

    char   base[STRINGMAXLEN_FULLFILENAME];
    size_t len = strlen(cube);
    if (len >= sizeof(base))
    {
        len = sizeof(base) - 1;
    }
    memcpy(base, cube, len);
    base[len] = '\0';
    if (len > 5 && strcmp(base + len - 5, ".fits") == 0)
    {
        base[len - 5] = '\0';
    }
    snprintf(dst, dst_sz, "%s%s", base, suffix);
}

int mdr_save_outputs(const MDR_CTX       *ctx,
                     const MDR_OUT_PATHS *paths,
                     uint32_t             completed_cycles,
                     int                  write_aux)
{
    const uint64_t n_out   = ctx->n_out;
    const uint32_t n_in    = ctx->n_in;
    const uint32_t n_t     = ctx->n_t;
    const size_t   n_bins  = (size_t) n_t * n_in;
    const size_t   n_elems = n_bins * n_out;

    float *norm_cube = (float *) malloc(sizeof(float) * n_elems);
    if (norm_cube == NULL)
    {
        return -1;
    }

#ifdef _OPENMP
#    pragma omp parallel for schedule(static)
#endif
    for (size_t bin = 0; bin < n_bins; bin++)
    {
        const float *src = &ctx->acc[bin * n_out];
        float       *dst = &norm_cube[bin * n_out];
        if (ctx->wsum[bin] > 1.0e-30)
        {
            float inv = (float) (1.0 / ctx->wsum[bin]);
            for (uint64_t i = 0; i < n_out; i++)
            {
                dst[i] = src[i] * inv;
            }
        }
        else
        {
            memset(dst, 0, sizeof(float) * n_out);
        }
    }

    double jitter_us =
        (ctx->jitter_cnt > 0)
            ? (sqrt(ctx->jitter_sq_sum_ns2 / (double) ctx->jitter_cnt) * 1.0e-3)
            : 0.0;

    MDR_META meta = {
        .wfsfreq          = 1.0 / ctx->t_grid_s,
        .wfsdt            = ctx->t_grid_s,
        .nbsubfr          = ctx->n_subfr,
        .dt_sec           = ctx->dt_bin_s,
        .q0_bin           = ctx->q0_bin,
        .nbrespfr         = ctx->n_respfr,
        .nbprefr          = ctx->n_prefr,
        .ampl             = (double) ctx->ampl,
        .pokemode         = ctx->pokemode,
        .n_out            = n_out,
        .n_in             = n_in,
        .n_t              = n_t,
        .wfsx             = ctx->wfsx,
        .wfsy             = ctx->wfsy,
        .dmx              = ctx->dmx,
        .dmy              = ctx->dmy,
        .jitter_us        = jitter_us,
        .dropped_frames   = ctx->dropped_frames,
        .late_pokes       = ctx->late_pokes,
        .lockstep         = ctx->use_lockstep,
        .completed_cycles = completed_cycles,
    };

    long naxes3[3] = { (long) n_out, (long) n_in, (long) n_t };
    int  rc        = mdr_write_fits_atomic(paths->outcube, FLOAT_IMG, TFLOAT, 3, naxes3, norm_cube,
                                           &meta);

    if (write_aux && rc == 0)
    {
        char auxpath[STRINGMAXLEN_FULLFILENAME];

        /* 1. Hit count map [N_in, N_t] (int32) */
        int32_t *cnt_i32 = (int32_t *) malloc(sizeof(int32_t) * n_bins);
        float   *tmean   = (float *) malloc(sizeof(float) * n_bins);
        if (cnt_i32 != NULL && tmean != NULL)
        {
            for (size_t bin = 0; bin < n_bins; bin++)
            {
                cnt_i32[bin] = (int32_t) ctx->cnt[bin];
                tmean[bin]   = (ctx->cnt[bin] > 0)
                                   ? (float) (ctx->tsum[bin] / (double) ctx->cnt[bin])
                                   : 0.0f;
            }
            long naxes2_bt[2] = { (long) n_in, (long) n_t };
            mdr_build_aux_path(paths->outcube, paths->outdir, "_cnt.fits", auxpath,
                               sizeof(auxpath));
            mdr_write_fits_atomic(auxpath, LONG_IMG, TINT, 2, naxes2_bt, cnt_i32, &meta);

            mdr_build_aux_path(paths->outcube, paths->outdir, "_tmean.fits", auxpath,
                               sizeof(auxpath));
            mdr_write_fits_atomic(auxpath, FLOAT_IMG, TFLOAT, 2, naxes2_bt, tmean, &meta);
        }
        free(cnt_i32);
        free(tmean);

        /* 2. Settled static 2D RM [N_out, N_in] from last tail bins */
        uint32_t tail_len  = ctx->n_subfr * 2u;
        uint32_t post_bins = ctx->n_respfr * ctx->n_subfr;
        uint32_t tail_cap  = (post_bins >= 4u) ? (post_bins / 4u) : 1u;
        if (tail_len > tail_cap)
        {
            tail_len = tail_cap;
        }
        if (tail_len < 1u)
        {
            tail_len = 1u;
        }
        uint32_t q_tail0 = n_t - tail_len;

        float *static_rm = (float *) calloc((size_t) n_in * n_out, sizeof(float));
        if (static_rm != NULL)
        {
            for (uint32_t m = 0; m < n_in; m++)
            {
                uint32_t n_valid = 0;
                float   *dst     = &static_rm[(size_t) m * n_out];
                for (uint32_t q = q_tail0; q < n_t; q++)
                {
                    size_t bin = (size_t) q * n_in + m;
                    if (ctx->cnt[bin] > 0)
                    {
                        const float *src = &norm_cube[bin * n_out];
                        for (uint64_t i = 0; i < n_out; i++)
                        {
                            dst[i] += src[i];
                        }
                        n_valid++;
                    }
                }
                if (n_valid > 0)
                {
                    float inv = 1.0f / (float) n_valid;
                    for (uint64_t i = 0; i < n_out; i++)
                    {
                        dst[i] *= inv;
                    }
                }
            }
            long naxes2_rm[2] = { (long) n_out, (long) n_in };
            mdr_build_aux_path(paths->outcube, paths->outdir, "_static.fits", auxpath,
                               sizeof(auxpath));
            mdr_write_fits_atomic(auxpath, FLOAT_IMG, TFLOAT, 2, naxes2_rm, static_rm, &meta);
        }
        free(static_rm);

        /* 3. Optional polarity-balanced asymmetry cube [N_out, N_in, N_t]: 0.5*(y_+ - y_-) */
        if (ctx->saveall && ctx->asym_acc != NULL && ctx->asym_wsum != NULL)
        {
            float *asym_cube = (float *) malloc(sizeof(float) * n_elems);
            if (asym_cube != NULL)
            {
#ifdef _OPENMP
#    pragma omp parallel for schedule(static)
#endif
                for (size_t bin = 0; bin < n_bins; bin++)
                {
                    const float *asrc  = &ctx->asym_acc[bin * n_out];
                    const float *ssrc  = &ctx->acc[bin * n_out];
                    float       *dst   = &asym_cube[bin * n_out];
                    double       w_pos = 0.5 * (ctx->wsum[bin] + ctx->asym_wsum[bin]);
                    double       w_neg = 0.5 * (ctx->wsum[bin] - ctx->asym_wsum[bin]);
                    if (w_pos > 1.0e-30 && w_neg > 1.0e-30)
                    {
                        float c_sum  = (float) (0.25 / w_pos - 0.25 / w_neg);
                        float c_diff = (float) (0.25 / w_pos + 0.25 / w_neg);
                        for (uint64_t i = 0; i < n_out; i++)
                        {
                            dst[i] = c_sum * ssrc[i] + c_diff * asrc[i];
                        }
                    }
                    else
                    {
                        memset(dst, 0, sizeof(float) * n_out);
                    }
                }
                mdr_build_aux_path(paths->outcube, paths->outdir, "_asym.fits", auxpath,
                                   sizeof(auxpath));
                mdr_write_fits_atomic(auxpath, FLOAT_IMG, TFLOAT, 3, naxes3, asym_cube, &meta);
                free(asym_cube);
            }
        }

        /* 4. Human-readable metadata text file */
        mdr_build_aux_path(paths->outcube, paths->outdir, "_meta.txt", auxpath, sizeof(auxpath));
        mdr_ensure_parent_dir(auxpath);
        FILE *fp = fopen(auxpath, "w");
        if (fp != NULL)
        {
            fprintf(fp, "streamin          %s\n", paths->streamin);
            fprintf(fp, "streamout         %s\n", paths->streamout);
            fprintf(fp, "inmodes           %s\n", paths->inmodes);
            fprintf(fp, "outmask           %s\n", paths->outmask[0] ? paths->outmask : "none");
            fprintf(fp, "trigstream        %s\n", paths->trigstream[0] ? paths->trigstream : "none");
            fprintf(fp, "wfsfreq_hz        %.6f\n", meta.wfsfreq);
            fprintf(fp, "wfsdt_s           %.9f\n", meta.wfsdt);
            fprintf(fp, "nbsubfr           %u\n", meta.nbsubfr);
            fprintf(fp, "dt_bin_s          %.9f\n", meta.dt_sec);
            fprintf(fp, "q0_bin            %u\n", meta.q0_bin);
            fprintf(fp, "nbrespfr          %u\n", meta.nbrespfr);
            fprintf(fp, "nbprefr           %u\n", meta.nbprefr);
            fprintf(fp, "nbsettlefr        %u\n", ctx->n_settlefr);
            fprintf(fp, "ampl              %.6g\n", meta.ampl);
            fprintf(fp, "pokemode          %u\n", meta.pokemode);
            fprintf(fp, "phaseorder        %u\n", ctx->phaseorder);
            fprintf(fp, "n_out             %lu\n", (unsigned long) meta.n_out);
            fprintf(fp, "n_in              %u\n", meta.n_in);
            fprintf(fp, "n_t               %u\n", meta.n_t);
            fprintf(fp, "jitter_us         %.3f\n", meta.jitter_us);
            fprintf(fp, "dropped_frames    %lu\n", (unsigned long) meta.dropped_frames);
            fprintf(fp, "late_pokes        %lu\n", (unsigned long) meta.late_pokes);
            fprintf(fp, "lockstep          %d\n", meta.lockstep);
            fprintf(fp, "completed_cycles  %u\n", meta.completed_cycles);
            fclose(fp);
        }
    }

    free(norm_cube);
    return rc;
}
