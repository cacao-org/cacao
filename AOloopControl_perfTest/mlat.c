// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file mlat.c
 * @brief Mlat module
 */


#include <math.h>
#include <stdlib.h>
#include <time.h>

#include "milk_runnable.h"
#include "COREMOD_memory/COREMOD_memory.h"

#include "COREMOD_iofits/COREMOD_iofits.h"

#include "COREMOD_tools/COREMOD_tools.h" // quicksort
#include "statistic/statistic.h"         // ran1()

#include "AOloopControl_perfTest.h"


/* ================================================================
 * 2.  LOCAL PARAMETER VARIABLES
 * ============================================================= */

static char     dmstream[FUNCTION_PARAMETER_STRMAXLEN]  = "null";
static char     wfsstream[FUNCTION_PARAMETER_STRMAXLEN] = "null";
static float    frameratewait                           = 5.0f;
static float    OPDamp                                  = 0.1f;
static char     pokemap[FUNCTION_PARAMETER_STRMAXLEN]   = "null";
static float    CPA                                     = 20.0f;
static uint32_t NBiter                                  = 100;
static uint32_t wfsNBframemax                           = 50;
static float    wfsdt                                   = 0.0f;
static float    twaitus                                 = 0.0f;
static float    refdtoffset                             = 0.0f;
static float    dtoffset                                = 0.0f;
static float    framerateHz                             = 0.0f;
static float    latencyfr                               = 0.0f;
static int32_t  saveraw                                 = 0;
static int32_t  saveseq                                 = 0;
static uint32_t seqNBframe                              = 100;
static float    seqdtframe                              = 0.1f;
static int32_t  savepixlat                              = 1;
static float    pixlat_snrmin                           = 5.0f;
static uint32_t pixlat_valid                            = 0;
static float    pixlat_med                              = 0.0f;
static float    pixlat_std                              = 0.0f;
static float    pixlat_span                             = 0.0f;
static float    pixlat_gradx                            = 0.0f;
static float    pixlat_grady                            = 0.0f;


/* ================================================================
 * 3.  UNIFIED PARAMETER TABLE (X-Macro)
 * ============================================================= */

#define FPS_PARAMS(X)                                                                             \
    X(".dmstream", dmstream, FPTYPE_STREAMNAME, 1, FPFLAG_DEFAULT_INPUT, "DM stream")             \
    X(".wfsstream", wfsstream, FPTYPE_STREAMNAME, 1, FPFLAG_DEFAULT_INPUT, "WFS stream")          \
    X(".OPDamp", &OPDamp, FPTYPE_FLOAT32, 1, FPFLAG_DEFAULT_INPUT, "poke amplitude [um]")         \
    X(".pokemap", pokemap, FPTYPE_STREAMNAME, 1, FPFLAG_DEFAULT_INPUT, "optional DM poke map")    \
    X(".CPA", &CPA, FPTYPE_FLOAT32, 1, FPFLAG_DEFAULT_INPUT, "Cycles/aperture [float]")           \
    X(".frameratewait", &frameratewait, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_INPUT,                  \
      "time for frame rate measurement")                                                          \
    X(".NBiter", &NBiter, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT, "Number of iteration")          \
    X(".wfsNBframemax", &wfsNBframemax, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT,                   \
      "Number frames in meas sequence")                                                           \
    X(".status.wfsdt", &wfsdt, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT, "WFS frame interval")    \
    X(".status.twaitus", &twaitus, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT, "initial wait [us]") \
    X(".status.refdtoffset", &refdtoffset, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,              \
      "baseline time offset to poke")                                                             \
    X(".status.dtoffset", &dtoffset, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                    \
      "actual time offset to poke")                                                               \
    X(".out.framerateHz", &framerateHz, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                 \
      "WFS frame rate [Hz]")                                                                      \
    X(".out.latencyfr", &latencyfr, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                     \
      "hardware latency [frame]")                                                                 \
    X(".option.saveraw", &saveraw, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT, "Save raw image cubes") \
    X(".option.saveseq", &saveseq, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT,                         \
      "Save sequence image cube")                                                                 \
    X(".option.seqNBframe", &seqNBframe, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT,                  \
      "Number of frames in seq cube")                                                             \
    X(".option.seqdtfr", &seqdtframe, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                   \
      "seq cube time resolution [fr]")                                                            \
    X(".option.savepixlat", &savepixlat, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT, \
      "Save 2D WFS pixel latency & SNR maps")                                                    \
    X(".option.pixlat_snrmin", &pixlat_snrmin, FPTYPE_FLOAT32, 0,                                 \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,                                                    \
      "Min matched-filter SNR for valid pixel latency")                                           \
    X(".out.pixlat_valid", &pixlat_valid, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_OUTPUT,                \
      "Valid high-SNR WFS pixels in latency map")                                                 \
    X(".out.pixlat_med", &pixlat_med, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                   \
      "Median per-pixel WFS latency [frame]")                                                     \
    X(".out.pixlat_std", &pixlat_std, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                   \
      "Std dev of per-pixel WFS latency [frame]")                                                 \
    X(".out.pixlat_span", &pixlat_span, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                 \
      "P90-P10 per-pixel WFS latency span [frame]")                                               \
    X(".out.pixlat_gradx", &pixlat_gradx, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,               \
      "Linear X pixel latency gradient [fr/width]")                                               \
    X(".out.pixlat_grady", &pixlat_grady, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,               \
      "Linear Y pixel latency gradient [fr/height]")


MILK_PARAMS_DEFINE(mlat, FPS_PARAMS);


/** Write DM pattern IDsrc (local float image, DM-sized) to the DM stream and publish it. */
static void mlat_setdm(PROCESSINFO *processinfo, IMGID *imgdm, imageID IDsrc)
{
    memcpy(imgdm->im->array.F, dcimg[IDsrc].array.F, sizeof(float) * imgdm->md->nelement);
    processinfo_update_output_stream(processinfo, imgdm->im, NULL);
}


static int mlat_cmp_double(const void *a, const void *b)
{
    double da = *(const double *) a;
    double db = *(const double *) b;
    return (da > db) - (da < db);
}


/**
 * @brief Compute 2D per-WFS-pixel latency and matched-filter SNR maps from imgdiffseq.
 *
 * Applies a unit-exposure triangular matched filter K(d) = max(0, 1 - |tau - tau_k|) over
 * populated sub-frame bins, refines peak lag with 3-point quadratic interpolation, gates by SNR,
 * computes summary statistics (median, std, P90-P10 span, linear X/Y gradients), and saves
 * 2D FITS maps ("mlat-pixlat", "mlat-pixlat-snr") when enabled.
 */
static void mlat_compute_pixlat_map(const float  *diffseq,
                                    const float  *diffseqkkcnt,
                                    const double *diffseq_tsum,
                                    uint32_t      wfsx,
                                    uint32_t      wfsy,
                                    long          diffseqsize,
                                    float         diffseqdtframe,
                                    double        framerateHz_init,
                                    float         framerateHz_val,
                                    float         snr_min,
                                    int32_t       save_map,
                                    FUNCTION_PARAMETER_STRUCT *fpsptr)
{
    pixlat_valid = 0;
    pixlat_med   = 0.0f;
    pixlat_std   = 0.0f;
    pixlat_span  = 0.0f;
    pixlat_gradx = 0.0f;
    pixlat_grady = 0.0f;

    uint64_t wfssize = (uint64_t) wfsx * (uint64_t) wfsy;
    if (diffseq == NULL || diffseqkkcnt == NULL || diffseq_tsum == NULL || wfssize == 0 ||
        diffseqsize < 3 || framerateHz_val <= 0.0f)
    {
        return;
    }

    double fr_init = (framerateHz_init > 0.0) ? framerateHz_init : (double) framerateHz_val;
    double fr_rate = (double) framerateHz_val;
    double dt_nom  = (double) diffseqdtframe * (fr_rate / fr_init);
    long   nbins   = diffseqsize;

    double  *tau_bin  = (double *) calloc((size_t) nbins, sizeof(double));
    uint8_t *pop      = (uint8_t *) calloc((size_t) nbins, sizeof(uint8_t));
    long    *pop_idx  = (long *) calloc((size_t) nbins, sizeof(long));
    double  *wsum     = (double *) calloc((size_t) nbins, sizeof(double));
    long    *j_lo     = (long *) calloc((size_t) nbins, sizeof(long));
    long    *j_hi     = (long *) calloc((size_t) nbins, sizeof(long));
    double  *mf       = (double *) calloc((size_t) nbins, sizeof(double));
    double  *pk_abs   = (double *) calloc((size_t) wfssize, sizeof(double));
    double  *t_lat    = (double *) calloc((size_t) wfssize, sizeof(double));
    double  *bg_rms   = (double *) calloc((size_t) wfssize, sizeof(double));
    float   *pix_lat  = (float *) calloc((size_t) wfssize, sizeof(float));
    float   *pix_snr  = (float *) calloc((size_t) wfssize, sizeof(float));

    if (!tau_bin || !pop || !pop_idx || !wsum || !j_lo || !j_hi || !mf || !pk_abs || !t_lat ||
        !bg_rms || !pix_lat || !pix_snr)
    {
        free(tau_bin);
        free(pop);
        free(pop_idx);
        free(wsum);
        free(j_lo);
        free(j_hi);
        free(mf);
        free(pk_abs);
        free(t_lat);
        free(bg_rms);
        free(pix_lat);
        free(pix_snr);
        return;
    }

    long n_pop = 0;
    for (long k = 0; k < nbins; k++)
    {
        if (diffseqkkcnt[k] > 0.5f)
        {
            pop[k]           = 1u;
            tau_bin[k]       = (diffseq_tsum[k] / (double) diffseqkkcnt[k]) * fr_rate;
            pop_idx[n_pop++] = k;
        }
        else
        {
            tau_bin[k] = ((double) k + 0.5) * dt_nom;
        }
    }

    if (n_pop < 3)
    {
        free(tau_bin);
        free(pop);
        free(pop_idx);
        free(wsum);
        free(j_lo);
        free(j_hi);
        free(mf);
        free(pk_abs);
        free(t_lat);
        free(bg_rms);
        free(pix_lat);
        free(pix_snr);
        return;
    }

    // Precompute triangular matched-filter support and normalization per populated bin
    for (long k = 0; k < nbins; k++)
    {
        j_lo[k] = nbins;
        j_hi[k] = -1;
        wsum[k] = 0.0;
        if (!pop[k])
        {
            continue;
        }
        double tk = tau_bin[k];
        for (long j = 0; j < nbins; j++)
        {
            if (!pop[j])
            {
                continue;
            }
            double w = 1.0 - fabs(tau_bin[j] - tk);
            if (w > 0.0)
            {
                if (j < j_lo[k])
                {
                    j_lo[k] = j;
                }
                if (j > j_hi[k])
                {
                    j_hi[k] = j;
                }
                wsum[k] += w;
            }
        }
    }

    double max_pk_abs = 0.0;
    for (uint64_t ii = 0; ii < wfssize; ii++)
    {
        double best_abs = -1.0;
        long   p_pk     = -1;

        for (long p = 0; p < n_pop; p++)
        {
            long k = pop_idx[p];
            if (wsum[k] <= 0.5)
            {
                mf[k] = 0.0;
                continue;
            }
            double tk  = tau_bin[k];
            double acc = 0.0;
            for (long j = j_lo[k]; j <= j_hi[k]; j++)
            {
                if (!pop[j])
                {
                    continue;
                }
                double w = 1.0 - fabs(tau_bin[j] - tk);
                if (w > 0.0)
                {
                    acc += w * (double) diffseq[(size_t) j * wfssize + ii];
                }
            }
            mf[k]     = acc / wsum[k];
            double av = fabs(mf[k]);
            if (av > best_abs)
            {
                best_abs = av;
                p_pk     = p;
            }
        }

        if (p_pk < 0 || best_abs <= 0.0)
        {
            continue;
        }

        long   k_pk     = pop_idx[p_pk];
        double t_center = tau_bin[k_pk];
        double sgn      = (mf[k_pk] >= 0.0) ? 1.0 : -1.0;
        double t_ref    = t_center;

        // 3-point non-uniform quadratic vertex over neighboring populated bins
        if (p_pk > 0 && p_pk + 1 < n_pop)
        {
            long   k0 = pop_idx[p_pk - 1];
            long   k1 = k_pk;
            long   k2 = pop_idx[p_pk + 1];
            double t0 = tau_bin[k0];
            double t1 = tau_bin[k1];
            double t2 = tau_bin[k2];
            double y0 = sgn * mf[k0];
            double y1 = sgn * mf[k1];
            double y2 = sgn * mf[k2];
            if (t0 < t1 && t1 < t2 && (t2 - t0) > 1.0e-9 && y1 >= y0 && y1 >= y2)
            {
                double d01 = (y1 - y0) / (t1 - t0);
                double d12 = (y2 - y1) / (t2 - t1);
                double a   = (d12 - d01) / (t2 - t0);
                if (a < -1.0e-15)
                {
                    double tstar = 0.5 * (t0 + t1) - d01 / (2.0 * a);
                    if (tstar < t0)
                    {
                        tstar = t0;
                    }
                    if (tstar > t2)
                    {
                        tstar = t2;
                    }
                    t_ref = tstar;
                }
            }
        }

        // Background RMS outside +/- 2.0 frames (fallback > 1.25 frames if sparse)
        double bg_ss  = 0.0;
        long   bg_cnt = 0;
        for (long p = 0; p < n_pop; p++)
        {
            long k = pop_idx[p];
            if (wsum[k] > 0.5 && fabs(tau_bin[k] - t_center) > 2.0)
            {
                bg_ss += mf[k] * mf[k];
                bg_cnt++;
            }
        }
        if (bg_cnt < 5)
        {
            bg_ss  = 0.0;
            bg_cnt = 0;
            for (long p = 0; p < n_pop; p++)
            {
                long k = pop_idx[p];
                if (wsum[k] > 0.5 && fabs(tau_bin[k] - t_center) > 1.25)
                {
                    bg_ss += mf[k] * mf[k];
                    bg_cnt++;
                }
            }
        }

        pk_abs[ii] = best_abs;
        t_lat[ii]  = t_ref;
        bg_rms[ii] = (bg_cnt > 0) ? sqrt(bg_ss / (double) bg_cnt) : 0.0;
        if (best_abs > max_pk_abs)
        {
            max_pk_abs = best_abs;
        }
    }

    double *valid_vals = (double *) malloc(sizeof(double) * (size_t) wfssize);
    double *valid_x    = (double *) malloc(sizeof(double) * (size_t) wfssize);
    double *valid_y    = (double *) malloc(sizeof(double) * (size_t) wfssize);
    uint32_t n_val     = 0;

    if (valid_vals && valid_x && valid_y)
    {
        for (uint64_t ii = 0; ii < wfssize; ii++)
        {
            if (max_pk_abs <= 1.0e-20 || pk_abs[ii] < 2.0e-2 * max_pk_abs)
            {
                pix_snr[ii] = 0.0f;
                pix_lat[ii] = 0.0f;
                continue;
            }
            double snr  = (bg_rms[ii] > 1.0e-12 * pk_abs[ii]) ? (pk_abs[ii] / bg_rms[ii]) : 1.0e6;
            pix_snr[ii] = (float) snr;
            if (snr >= (double) snr_min && isfinite(t_lat[ii]) && t_lat[ii] > 0.0)
            {
                pix_lat[ii]         = (float) t_lat[ii];
                valid_vals[n_val]   = t_lat[ii];
                valid_x[n_val]      = (double) (ii % wfsx);
                valid_y[n_val]      = (double) (ii / wfsx);
                n_val++;
            }
            else
            {
                pix_lat[ii] = 0.0f;
            }
        }

        pixlat_valid = n_val;
        if (n_val > 0)
        {
            double mean_t = 0.0;
            double mean_x = 0.0;
            double mean_y = 0.0;
            for (uint32_t i = 0; i < n_val; i++)
            {
                mean_t += valid_vals[i];
                mean_x += valid_x[i];
                mean_y += valid_y[i];
            }
            mean_t /= (double) n_val;
            mean_x /= (double) n_val;
            mean_y /= (double) n_val;

            double var_t = 0.0;
            double sxx   = 0.0;
            double syy   = 0.0;
            double sxy   = 0.0;
            double sxt   = 0.0;
            double syt   = 0.0;
            for (uint32_t i = 0; i < n_val; i++)
            {
                double dt = valid_vals[i] - mean_t;
                double dx = valid_x[i] - mean_x;
                double dy = valid_y[i] - mean_y;
                var_t    += dt * dt;
                sxx      += dx * dx;
                syy      += dy * dy;
                sxy      += dx * dy;
                sxt      += dx * dt;
                syt      += dy * dt;
            }
            pixlat_std = (float) sqrt(var_t / (double) n_val);

            double det = sxx * syy - sxy * sxy;
            if (n_val >= 3 && fabs(det) > 1.0e-12)
            {
                double bx    = (syy * sxt - sxy * syt) / det;
                double by    = (sxx * syt - sxy * sxt) / det;
                pixlat_gradx = (wfsx > 1u) ? (float) (bx * (double) (wfsx - 1u)) : 0.0f;
                pixlat_grady = (wfsy > 1u) ? (float) (by * (double) (wfsy - 1u)) : 0.0f;
            }

            qsort(valid_vals, (size_t) n_val, sizeof(double), mlat_cmp_double);
            double med = (n_val % 2u == 1u)
                             ? valid_vals[n_val / 2u]
                             : 0.5 * (valid_vals[n_val / 2u - 1u] + valid_vals[n_val / 2u]);
            size_t i10 = (size_t) floor(0.10 * (double) (n_val - 1u));
            size_t i90 = (size_t) floor(0.90 * (double) (n_val - 1u));
            pixlat_med  = (float) med;
            pixlat_span = (float) (valid_vals[i90] - valid_vals[i10]);
        }
    }

    if (save_map != 0 && fpsptr != NULL)
    {
        char ffname[STRINGMAXLEN_FULLFILENAME];

        IMGID imgpixlat = imgid_make_from_name_2D("@L:_mlatpixlat", wfsx, wfsy);
        createimagefromIMGID(&imgpixlat);
        if (imgpixlat.ID != -1)
        {
            memcpy(imgpixlat.im->array.F, pix_lat, sizeof(float) * (size_t) wfssize);
            WRITE_FULLFILENAME(ffname, "%s/mlat-pixlat.fits", fpsptr->md->datadir);
            saveFITS_opt_trunc_IMGID(&imgpixlat, -1, ffname, 0, NULL, NULL, 0, "");
            fps_write_RUNoutput_image(fpsptr, imgpixlat.name, "mlat-pixlat");
            delete_image_ID(imgpixlat.name, DELETE_IMAGE_ERRMODE_IGNORE);
            imgid_free(&imgpixlat);
        }

        IMGID imgpixsnr = imgid_make_from_name_2D("@L:_mlatpixsnr", wfsx, wfsy);
        createimagefromIMGID(&imgpixsnr);
        if (imgpixsnr.ID != -1)
        {
            memcpy(imgpixsnr.im->array.F, pix_snr, sizeof(float) * (size_t) wfssize);
            WRITE_FULLFILENAME(ffname, "%s/mlat-pixlat-snr.fits", fpsptr->md->datadir);
            saveFITS_opt_trunc_IMGID(&imgpixsnr, -1, ffname, 0, NULL, NULL, 0, "");
            fps_write_RUNoutput_image(fpsptr, imgpixsnr.name, "mlat-pixlat-snr");
            delete_image_ID(imgpixsnr.name, DELETE_IMAGE_ERRMODE_IGNORE);
            imgid_free(&imgpixsnr);
        }
    }

    printf("PIX_LAT valid=%u med=%.4f std=%.4f span=%.4f gradx=%.4f grady=%.4f [fr]\n",
           pixlat_valid, pixlat_med, pixlat_std, pixlat_span, pixlat_gradx, pixlat_grady);

    free(valid_vals);
    free(valid_x);
    free(valid_y);
    free(tau_bin);
    free(pop);
    free(pop_idx);
    free(wsum);
    free(j_lo);
    free(j_hi);
    free(mf);
    free(pk_abs);
    free(t_lat);
    free(bg_rms);
    free(pix_lat);
    free(pix_snr);
}


static MILK_HOT errno_t mlat_compute(const MILK_RUNNABLE *self)
{
    DEBUG_TRACE_FSTART();

    // Parameters are read before the processinfo macros resync them
    if (dcfpsptr != NULL)
    {
        fpsresync_fps_to_modvar(dcfpsptr, dcfpsbindings, dcfpsnbindings, 1);
    }

    // connect to DM
    IMGID imgdm = imgid_make_from_name(dmstream);
    resolveIMGID(&imgdm, ERRMODE_WARN, dcimg, dcnimg);
    if (imgdm.ID == -1)
    {
        return RETURN_FAILURE;
    }
    printf("DM size : %u %u\n", imgdm.md->size[0], imgdm.md->size[1]);
    uint32_t dmxsize = imgdm.md->size[0];
    uint32_t dmysize = imgdm.md->size[1];

    // connect to WFS
    IMGID imgwfs = imgid_make_from_name(wfsstream);
    resolveIMGID(&imgwfs, ERRMODE_WARN, dcimg, dcnimg);
    if (imgwfs.ID == -1)
    {
        return RETURN_FAILURE;
    }
    printf("WFS size : %u %u\n", imgwfs.md->size[0], imgwfs.md->size[1]);

    // connect to optional pokemap
    IMGID imgpokemap = imgid_make_from_name(pokemap);
    resolveIMGID(&imgpokemap, ERRMODE_WARN, dcimg, dcnimg);
    if (imgpokemap.ID != -1)
    {
        printf("pokemap size : %u %u\n", imgpokemap.md->size[0], imgpokemap.md->size[1]);
    }

    // create wfs image cube for storage
    IMGID imgwfsc =
        imgid_make_from_name_3D("_testwfsc", imgwfs.md->size[0], imgwfs.md->size[1], wfsNBframemax);
    imgwfsc.mdt->datatype = imgwfs.md->datatype;
    imgwfsc.im            = (IMAGE *) calloc(1, sizeof(IMAGE));
    createimagefromIMGID(&imgwfsc);

    float *latencyarray = (float *) malloc(sizeof(float) * NBiter);
    if (latencyarray == NULL)
    {
        PRINT_ERROR("malloc returns NULL pointer");
        abort(); // or handle error in other ways
    }

    float *latencysteparray = (float *) malloc(sizeof(float) * NBiter);
    if (latencysteparray == NULL)
    {
        PRINT_ERROR("malloc returns NULL pointer");
        abort();
    }


    // Prepare output diff cube sequence
    // if saveraw = ON
    //
    long   diffseqsize    = (seqNBframe > 0) ? seqNBframe : 1; // number of slices
    float  diffseqdtframe = seqdtframe; // time increment per slice [frame]
    float *diffseqkkcnt =
        (float *) malloc(sizeof(float) * diffseqsize); // count how many frames go in each slice
    double *diffseq_tsum = (double *) calloc((size_t) diffseqsize, sizeof(double));
    for (int diffseqkk = 0; diffseqkk < diffseqsize; diffseqkk++)
    {
        diffseqkkcnt[diffseqkk] = 0.0;
    }
    IMGID imgdiffseq;
    imgdiffseq =
        imgid_make_from_name_3D("CMmodesWFS", imgwfs.md->size[0], imgwfs.md->size[1], diffseqsize);
    createimagefromIMGID(&imgdiffseq);


    // Create DM patterns
    imageID IDdm0 = -1;
    imageID IDdm1 = -1;
    {
        create_2Dimage_ID("_mlattestdm0", dmxsize, dmysize, &IDdm0);
        create_2Dimage_ID("_mlattestdm", dmxsize, dmysize, &IDdm1);

        float RMStot = 0.0;
        for (uint32_t ii = 0; ii < dmxsize; ii++)
        {
            for (uint32_t jj = 0; jj < dmysize; jj++)
            {
                float x                                 = (2.0 * ii - 1.0 * dmxsize) / dmxsize;
                float y                                 = (2.0 * jj - 1.0 * dmxsize) / dmysize;
                dcimg[IDdm0].array.F[jj * dmxsize + ii] = 0.0;
                dcimg[IDdm1].array.F[jj * dmxsize + ii] = OPDamp * (sinf(CPA * x) * sinf(CPA * y));
                RMStot += dcimg[IDdm1].array.F[jj * dmxsize + ii] *
                          dcimg[IDdm1].array.F[jj * dmxsize + ii];
            }
        }
        RMStot = sqrtf(RMStot / dmxsize / dmysize);

        printf("RMStot = %f", RMStot);

        if (RMStot > 0.0f)
        {
            for (uint32_t ii = 0; ii < dmxsize; ii++)
            {
                for (uint32_t jj = 0; jj < dmysize; jj++)
                {
                    dcimg[IDdm1].array.F[jj * dmxsize + ii] *= OPDamp / RMStot;
                }
            }
        }

        // An explicit pokemap replaces the sine pattern
        if (imgpokemap.ID != -1)
        {
            for (uint32_t ii = 0; ii < dmxsize * dmysize; ii++)
            {
                dcimg[IDdm1].array.F[ii] = OPDamp * imgpokemap.im->array.F[ii];
            }
        }

        // save output
        fps_write_RUNoutput_image(milk_data.fpsptr, "_mlattestdm", "mlatpokeDM");
    }


    MILK_PROCINFO_INIT(self)
    MILK_PROCINFO_LOOPSTART(self)
    {
        // Measure coarse estimate of frame rate
        //
        int    framerateOK      = 0;
        double framerateHz_init = 0.0;
        {
            double          tdouble_start;
            double          tdouble_end;
            long            wfscntstart;
            long            wfscntend;
            struct timespec tnow;

            long stringmaxlen = 200;
            char msgstring[stringmaxlen];
            snprintf(msgstring, stringmaxlen, "Measuring approx frame rate over %.1f sec",
                     frameratewait);
            processinfo_WriteMessage(processinfo, msgstring);

            clock_gettime(CLOCK_MILK, &tnow);
            tdouble_start = 1.0 * tnow.tv_sec + 1.0e-9 * tnow.tv_nsec;
            wfscntstart   = imgwfs.md->cnt0;

            {
                long nsec           = (long) (1000000000 * frameratewait);
                long nsec_remaining = nsec % 1000000000;
                long sec            = nsec / 1000000000;

                struct timespec timesleep;
                timesleep.tv_sec  = sec;
                timesleep.tv_nsec = nsec_remaining;

                nanosleep(&timesleep, NULL);
            }


            clock_gettime(CLOCK_MILK, &tnow);
            tdouble_end = 1.0 * tnow.tv_sec + 1.0e-9 * tnow.tv_nsec;
            wfscntend   = imgwfs.md->cnt0;
            wfsdt       = (tdouble_end - tdouble_start) / (wfscntend - wfscntstart);

            printf("wfs dt = %f sec\n", wfsdt);

            if (wfscntend - wfscntstart < 5)
            {
                snprintf(msgstring, stringmaxlen,
                         "Number of frames %ld too small -> cannot proceed",
                         wfscntend - wfscntstart);
                processinfo_error(processinfo, msgstring);
                printf("%s\n", msgstring);
            }
            else
            {
                framerateOK = 1;
                snprintf(msgstring, stringmaxlen, "frame period wfsdt = %f sec  ( %f Hz )\n", wfsdt,
                         1.0 / wfsdt);
                processinfo_WriteMessage(processinfo, msgstring);

                // This is approximate, will be measured more precisely later on
                framerateHz      = 1.0 / wfsdt;
                framerateHz_init = framerateHz;
            }
        }


        // Measure latency
        //
        if (framerateOK == 1)
        {
            // store all raw measurements in these arrays
            //
            double *valarrayall = (double *) malloc(sizeof(double) * wfsNBframemax * NBiter);
            double *dtarrayall  = (double *) malloc(sizeof(double) * wfsNBframemax * NBiter);

            // number of raw measurements
            int NBrawmeas = 0;


            // Measure latency
            double tdouble_start;
            double tdouble_end;

            double dtmax; // Max running time per iteration

            // update timing parameters for poke test
            dtmax       = wfsdt * wfsNBframemax * 1.2 + 0.5;
            twaitus     = 1000000.0 * wfsdt * 3.0; // wait 3 frames
            refdtoffset = 0.5 * wfsdt;

            struct timespec *tarray;
            tarray = (struct timespec *) malloc(sizeof(struct timespec) * wfsNBframemax);
            if (tarray == NULL)
            {
                PRINT_ERROR("malloc returns NULL pointer");
                abort(); // or handle error in other ways
            }

            double *dtarray;
            dtarray = (double *) malloc(sizeof(double) * wfsNBframemax);
            if (dtarray == NULL)
            {
                PRINT_ERROR("malloc returns NULL pointer");
                abort(); // or handle error in other ways
            }

            FILE *fphwlat = fps_write_RUNoutput_file(milk_data.fpsptr, "hardwlatency", "dat");

            struct timespec tnow;
            clock_gettime(CLOCK_MILK, &tnow);
            tdouble_start       = 1.0 * tnow.tv_sec + 1.0e-9 * tnow.tv_nsec;
            long wfscntstart    = imgwfs.md->cnt0;
            long wfsframeoffset = (long) (0.1 * wfsNBframemax);

            // Measurement loop

            uint32_t iter   = 0;
            int      loopOK = 1;
            while (loopOK == 1)
            {
                double        tstartdouble;
                long          NBwfsframe;
                unsigned long wfscnt0;
                double        latencymax = 0.0;
                double        latency;


                uint64_t wfssize = imgwfs.md->size[0] * imgwfs.md->size[1];

                struct timespec tstart;
                long            kkoffset = 0;
                long            kkmax    = 0;


                processinfo_WriteMessage_fmt(processinfo, "iteration %5u / %5u", iter, NBiter);


                mlat_setdm(processinfo, &imgdm, IDdm0);


                unsigned int dmstate = 0;

                // Waiting for streams to settle
                // Wait time is a few frames
                //
                {
                    long nsec = (long) (1000 * twaitus);

                    long nsec_remaining = nsec % 1000000000;
                    long sec            = nsec / 1000000000;

                    struct timespec timesleep;
                    timesleep.tv_sec  = sec;
                    timesleep.tv_nsec = nsec_remaining;

                    nanosleep(&timesleep, NULL);
                }

                // Waiting for a number of frames for streams to settle
                //
                wfscnt0 = imgwfs.md->cnt0;
                for (uint32_t wfsframe = 0; wfsframe < wfsNBframemax; wfsframe++)
                {
                    while (wfscnt0 == imgwfs.md->cnt0)
                    {
                        long nsec = (long) (1000 * 50); // 50 usec

                        long nsec_remaining = nsec % 1000000000;
                        long sec            = nsec / 1000000000;

                        struct timespec timesleep;
                        timesleep.tv_sec  = sec;
                        timesleep.tv_nsec = nsec_remaining;

                        nanosleep(&timesleep, NULL);
                    }
                    wfscnt0 = imgwfs.md->cnt0;
                }


                // Set timer reference point
                //
                double dt = 0.0;
                clock_gettime(CLOCK_MILK, &tstart);
                tstartdouble = 1.0 * tstart.tv_sec + 1.0e-9 * tstart.tv_nsec;


                long wfsframe = 0;
                int  wfsslice = 0;
                wfscnt0       = imgwfs.md->cnt0;

                while ((dt < dtmax) && (wfsframe < wfsNBframemax))
                {
                    // WAITING for new image
                    //
                    while (wfscnt0 == imgwfs.md->cnt0)
                    {
                        long nsec = (long) (1000 * 2); // 2 usec

                        long nsec_remaining = nsec % 1000000000;
                        long sec            = nsec / 1000000000;

                        struct timespec timesleep;
                        timesleep.tv_sec  = sec;
                        timesleep.tv_nsec = nsec_remaining;

                        nanosleep(&timesleep, NULL);
                    }
                    wfscnt0 = imgwfs.md->cnt0;


                    // Copy output (WFS) image to storage cube, into slide # wfsframe
                    //
                    wfsslice            = 0;
                    int   datatype_size = ImageStreamIO_typesize(imgwfs.md->datatype);
                    char *ptr0          = ImageStreamIO_get_image_d_ptr(imgwfs.im);
                    ptr0 += datatype_size * wfsslice * wfssize;

                    char *ptr = ImageStreamIO_get_image_d_ptr(imgwfsc.im);
                    ptr += datatype_size * wfsframe * wfssize;

                    memcpy(ptr, ptr0, datatype_size * wfssize);
                    // Record time
                    // store in dtarray
                    //
                    clock_gettime(CLOCK_MILK, &tarray[wfsframe]);

                    double tdouble =
                        1.0 * tarray[wfsframe].tv_sec + 1.0e-9 * tarray[wfsframe].tv_nsec;
                    dt                = tdouble - tstartdouble;
                    dtarray[wfsframe] = dt;


                    // At roughly the half time, apply DM pattern #1
                    // This is only done once per sequence, using dmstate toggle from 0 to 1
                    //
                    if ((dmstate == 0) && (dt > refdtoffset) && (wfsframe > wfsframeoffset))
                    {
                        // Add a random wait to obtain continuous time offset sampling
                        //
                        {
                            long nsec = (long) (1000000000.0 * ran1() * wfsdt);

                            long nsec_remaining = nsec % 1000000000;
                            long sec            = nsec / 1000000000;

                            struct timespec timesleep;
                            timesleep.tv_sec  = sec;
                            timesleep.tv_nsec = nsec_remaining;

                            nanosleep(&timesleep, NULL);
                        }

                        kkoffset = wfsframe;

                        dmstate = 1;
                        mlat_setdm(processinfo, &imgdm, IDdm1);

                        // Record time at which DM command is sent
                        //
                        clock_gettime(CLOCK_MILK, &tnow);
                        tdouble  = 1.0 * tnow.tv_sec + 1.0e-9 * tnow.tv_nsec;
                        dt       = tdouble - tstartdouble;
                        dtoffset = dt; // time at which DM command is sent
                    }
                    wfsframe++;
                }


                mlat_setdm(processinfo, &imgdm, IDdm1);
                dmstate = 0;


                if (functionparameter_GetParamValue_ONOFF(milk_data.fpsptr, ".option.saveraw") == 1)
                {
                    // Save each datacube
                    //
                    char ffnameC[STRINGMAXLEN_FULLFILENAME];
                    WRITE_FULLFILENAME(ffnameC, "mlat-testC-%04d", iter);
                    fps_write_RUNoutput_image(milk_data.fpsptr, "_testwfsc", ffnameC);
                }

                // Computing difference between consecutive images
                NBwfsframe = wfsframe;

                double *valarray = (double *) malloc(sizeof(double) * NBwfsframe);
                if (valarray == NULL)
                {
                    PRINT_ERROR("malloc returns NULL pointer");
                    abort();
                }

                double valmax   = 0.0;
                double valmaxdt = 0.0;


                float *diffseqvalarray = (float *) malloc(sizeof(float) * wfssize);
                // Measure latency from stored image cube
                // For each time step (= slice in cube), measure magnitude of change
                // between current and previous frame.
                // Store result in valarray
                // Scan valarry looking for maximum -> store in valmax
                //
                // Define a macro for the type switching that follows
#define IMAGE_SUMMING_CASE(IMG_PTR_ID)                                                \
    {                                                                                 \
        for (uint64_t ii = 0; ii < wfssize; ii++)                                     \
        {                                                                             \
            double tmp = 1.0 * imgwfsc.im->array.IMG_PTR_ID[kk * wfssize + ii] -      \
                         1.0 * imgwfsc.im->array.IMG_PTR_ID[(kk - 1) * wfssize + ii]; \
            valarray[kk] += 1.0 * tmp * tmp;                                          \
            diffseqvalarray[ii] = tmp;                                                \
        }                                                                             \
    }


                for (long kk = 1; kk < NBwfsframe; kk++)
                {
                    valarray[kk] = 0.0;

                    switch (imgwfs.md->datatype)
                    {
                    case _DATATYPE_FLOAT:
                        IMAGE_SUMMING_CASE(F);
                        break;
                    case _DATATYPE_DOUBLE:
                        IMAGE_SUMMING_CASE(D);
                        break;
                    case _DATATYPE_UINT16:
                        IMAGE_SUMMING_CASE(UI16);
                        break;
                    case _DATATYPE_INT16:
                        IMAGE_SUMMING_CASE(SI16);
                        break;
                    case _DATATYPE_UINT32:
                        IMAGE_SUMMING_CASE(UI32);
                        break;
                    case _DATATYPE_INT32:
                        IMAGE_SUMMING_CASE(SI32);
                        break;
                    case _DATATYPE_UINT64:
                        IMAGE_SUMMING_CASE(UI64);
                        break;
                    case _DATATYPE_INT64:
                        IMAGE_SUMMING_CASE(SI64);
                        break;
                    case _DATATYPE_COMPLEX_FLOAT:
                    case _DATATYPE_COMPLEX_DOUBLE:
                    default:
                        PRINT_ERROR("COMPLEX TYPES UNSUPPORTED");
                        return RETURN_FAILURE;
                    }

                    valarray[kk] = sqrt(valarray[kk] / wfssize / 2);

                    {
                        double dt_mid_s   = 0.5 * (dtarray[kk] + dtarray[kk - 1]) - dtoffset;
                        float  timeoffset = (float) (dt_mid_s * framerateHz_init);
                        int    diffseqkk =
                            (timeoffset >= 0.0f) ? (int) floorf(timeoffset / diffseqdtframe) : -1;
                        if ((diffseqkk >= 0) && (diffseqkk < diffseqsize))
                        {
                            for (uint64_t ii = 0; ii < wfssize; ii++)
                            {
                                imgdiffseq.im->array.F[diffseqkk * wfssize + ii] +=
                                    diffseqvalarray[ii];
                            }
                            diffseqkkcnt[diffseqkk] += 1.0f;
                            diffseq_tsum[diffseqkk] += dt_mid_s;
                        }
                    }


                    // Look for maximum change between frames
                    //
                    // CONVENTION:
                    // Time of max change (valmaxdt) is midpoint between arrival (read) time of frames k and k-1
                    //
                    if (valarray[kk] > valmax)
                    {
                        valmax   = valarray[kk];
                        valmaxdt = 0.5 * (dtarray[kk - 1] + dtarray[kk]);
                        kkmax    = kk - kkoffset;
                    }
                }

                free(diffseqvalarray);

                //
                //
                //
                for (wfsframe = 1; wfsframe < NBwfsframe; wfsframe++)
                {
                    double ptdt  = (0.5 * (dtarray[wfsframe] + dtarray[wfsframe - 1]) - dtoffset);
                    double ptval = valarray[wfsframe];

                    valarrayall[NBrawmeas] = ptval;
                    dtarrayall[NBrawmeas]  = ptdt;
                    NBrawmeas++;

                    fprintf(fphwlat, "%ld   %10.2f     %g\n", wfsframe - kkoffset,
                            1.0e6 * (0.5 * (dtarray[wfsframe] + dtarray[wfsframe - 1]) - dtoffset),
                            valarray[wfsframe]);
                }


                free(valarray);

                latency = valmaxdt - dtoffset;
                // latencystep = kkmax;


                if (latency > latencymax)
                {
                    latencymax = latency;
                }

                fprintf(fphwlat, "# %5u  %8.6f\n", iter, (valmaxdt - dtoffset));

                latencysteparray[iter] = 1.0 * kkmax;
                latencyarray[iter]     = (valmaxdt - dtoffset);

                // process signals, increment loop counter
                iter++;
                if (iter == NBiter)
                {
                    loopOK = 0;
                }
            }
            fclose(fphwlat);

            clock_gettime(CLOCK_MILK, &tnow);
            tdouble_end    = 1.0 * tnow.tv_sec + 1.0e-9 * tnow.tv_nsec;
            long wfscntend = imgwfs.md->cnt0;

            free(tarray);
            free(dtarray);


            // PROCESS RESULTS
            //
            processinfo_WriteMessage_fmt(processinfo, "Processing Data (%u iterations)", NBiter);


            // normalize imgdiffseq
            {
                uint64_t wfssize = imgwfs.md->size[0] * imgwfs.md->size[1];
                for (int diffseqkk = 0; diffseqkk < diffseqsize; diffseqkk++)
                {
                    if (diffseqkkcnt[diffseqkk] > 0.5)
                    {
                        for (uint64_t ii = 0; ii < wfssize; ii++)
                        {
                            imgdiffseq.im->array.F[diffseqkk * wfssize + ii] /=
                                diffseqkkcnt[diffseqkk];
                        }
                    }
                }
            }
            // Save imgdiffseq
            //
            if (functionparameter_GetParamValue_ONOFF(milk_data.fpsptr, ".option.saveseq") == 1)
            {
                char ffnameC[STRINGMAXLEN_FULLFILENAME];
                WRITE_FULLFILENAME(ffnameC, "mlat-diffseq");
                fps_write_RUNoutput_image(milk_data.fpsptr, imgdiffseq.name, ffnameC);
            }


            mlat_setdm(processinfo, &imgdm, IDdm0);

            float latencyave     = 0.0;
            float latencystepave = 0.0;
            float minlatency     = latencyarray[0];
            float maxlatency     = latencyarray[0];
            for (uint32_t iter = 0; iter < NBiter; iter++)
            {
                if (latencyarray[iter] > maxlatency)
                {
                    maxlatency = latencyarray[iter];
                }

                if (latencyarray[iter] < minlatency)
                {
                    minlatency = latencyarray[iter];
                }

                latencyave += latencyarray[iter];
                latencystepave += latencysteparray[iter];
            }
            latencyave /= NBiter;
            latencystepave /= NBiter;

            // measure precise frame rate
            //
            double dt = tdouble_end - tdouble_start;
            printf("FRAME RATE = %.3f Hz\n", 1.0 * (wfscntend - wfscntstart) / dt);
            framerateHz = 1.0 * (wfscntend - wfscntstart) / dt;
            fpsresync_modvar_to_fps(dcfpsptr, dcfpsbindings, dcfpsnbindings);
            functionparameter_SaveParam2disk(milk_data.fpsptr, ".out.framerateHz");

            mlat_compute_pixlat_map(imgdiffseq.im->array.F, diffseqkkcnt, diffseq_tsum,
                                    imgwfs.md->size[0], imgwfs.md->size[1], diffseqsize,
                                    diffseqdtframe, framerateHz_init, framerateHz, pixlat_snrmin,
                                    savepixlat, milk_data.fpsptr);
            fpsresync_modvar_to_fps(dcfpsptr, dcfpsbindings, dcfpsnbindings);
            functionparameter_SaveParam2disk(milk_data.fpsptr, ".out.pixlat_valid");
            functionparameter_SaveParam2disk(milk_data.fpsptr, ".out.pixlat_med");
            functionparameter_SaveParam2disk(milk_data.fpsptr, ".out.pixlat_std");
            functionparameter_SaveParam2disk(milk_data.fpsptr, ".out.pixlat_span");
            functionparameter_SaveParam2disk(milk_data.fpsptr, ".out.pixlat_gradx");
            functionparameter_SaveParam2disk(milk_data.fpsptr, ".out.pixlat_grady");


            // Detect peak using all points
            //
            double latencymeaspeakdt  = 0.0;
            double latencymeaspeakval = 0.0;
            quick_sort2(dtarrayall, valarrayall, NBrawmeas);

            {
                FILE *fpout;
                fpout       = fps_write_RUNoutput_file(milk_data.fpsptr, "hardwlatencypts", "dat");
                int   iimin = 0;
                int   iimax = 0;
                float dtrange = 0.5 / framerateHz; // in sec
                for (int ii = 0; ii < NBrawmeas; ii++)
                {
                    while ((dtarrayall[iimax] < dtarrayall[ii] + dtrange) &&
                           (iimax < NBrawmeas - 1))
                    {
                        iimax++;
                    }
                    while ((dtarrayall[iimin] < dtarrayall[ii] - dtrange) &&
                           (iimax < NBrawmeas - 1))
                    {
                        iimin++;
                    }

                    long   nbpts     = iimax - iimin;
                    double dtmedian  = dtarrayall[ii];
                    double valmedian = valarrayall[ii];
                    if (nbpts > 0)
                    {
                        // Take average of median 1/3 values

                        double *ptsval = (double *) malloc(sizeof(double) * nbpts);
                        double *ptsdt  = (double *) malloc(sizeof(double) * nbpts);
                        for (int jj = 0; jj < nbpts; jj++)
                        {
                            ptsval[jj] = valarrayall[iimin + jj];
                            ptsdt[jj]  = dtarrayall[iimin + jj];
                        }
                        quick_sort2(ptsval, ptsdt, nbpts);
                        double dtave  = 0.0;
                        double valave = 0.0;
                        double cave   = 0.0;

                        for (int jj = nbpts / 3; jj < 2 * nbpts / 3; jj++)
                        {
                            double coeff = 1.0;
                            dtave += coeff * ptsdt[jj];
                            valave += coeff * ptsval[jj];
                            cave += coeff;
                        }
                        dtave /= cave;
                        valave /= cave;

                        dtmedian  = dtave;
                        valmedian = valave;

                        free(ptsval);
                        free(ptsdt);
                    }

                    if (valmedian > latencymeaspeakval)
                    {
                        latencymeaspeakval = valmedian;
                        latencymeaspeakdt  = dtmedian;
                    }

                    fprintf(fpout, "%d %g %g %d %d %g %g  %g %g %ld\n", ii, dtarrayall[ii],
                            valarrayall[ii], iimin, iimax, dtarrayall[iimin], dtarrayall[iimax],
                            dtmedian, valmedian, nbpts);
                }

                fclose(fpout);
            }

            free(dtarrayall);
            free(valarrayall);

            printf("latency peak at %g, value %g\n", latencymeaspeakdt, latencymeaspeakval);


            // update latencystepave from framerate


            latencyfr = latencymeaspeakdt * framerateHz;
            printf("latency = %f frame\n", latencyfr);
            fpsresync_modvar_to_fps(dcfpsptr, dcfpsbindings, dcfpsnbindings);
            functionparameter_SaveParam2disk(milk_data.fpsptr, ".out.latencyfr");

            {
                FILE *fpout;
                fpout = fps_write_RUNoutput_file(milk_data.fpsptr, "param_hardwlatency", "txt");
                fprintf(fpout, "%8.6f", 1.01);
                fclose(fpout);
            }


            // write results as env variables
            {
                // file will be sourced by cacao-check-cacaovars
                //
                char ffname[STRINGMAXLEN_FULLFILENAME];
                WRITE_FULLFILENAME(ffname, "%s/cacaovars.bash", milk_data.fpsptr->md->datadir);

                printf("SAVING TO %s\n", ffname);

                FILE *fpout;
                fpout = fopen(ffname, "w");
                fprintf(fpout, "export CACAO_WFSFRATE=%.3f\n", framerateHz);
                fprintf(fpout, "export CACAO_LATENCYHARDWFR=%.3f\n", latencyfr);
                fprintf(fpout, "export CACAO_LATENCYPIXMED=%.4f\n", pixlat_med);
                fprintf(fpout, "export CACAO_LATENCYPIXSPAN=%.4f\n", pixlat_span);
                fprintf(fpout, "export CACAO_LATENCYPIXGRADX=%.4f\n", pixlat_gradx);
                fprintf(fpout, "export CACAO_LATENCYPIXGRADY=%.4f\n", pixlat_grady);
                fclose(fpout);
            }
        }
    }
    MILK_PROCINFO_END(self)

    free(latencyarray);
    free(latencysteparray);

    free(diffseqkkcnt);
    free(diffseq_tsum);

    imgid_free(&imgdm);
    imgid_free(&imgwfs);
    imgid_free(&imgpokemap);
    imgid_free(&imgdiffseq);

    DEBUG_TRACE_FEXIT();
    return RETURN_SUCCESS;
}

/* ================================================================
 * 7.  MILK_RUNNABLE
 * ============================================================= */

const MILK_RUNNABLE runnable_AOloopControl_perfTest_mlat = {
    .kind    = MILK_RUNNABLE_FPS,
    .app     = { .fps_name         = "mlat",
                 .cmdkey           = "mlat",
                 .description      = "measure latency between DM and WFS",
                 .description_long = "Measure the end-to-end latency between DM commands and WFS "
                                     "responses. Applies a known DM pattern and cross-correlates "
                                     "with WFS to find the delay." },
    .srcfile = __FILE__,
    MILK_PARAMS_REF(mlat),
    .compute = mlat_compute,
};
EXPORT_FPSEXEC(cacao, "cacaopt-mlat", runnable_AOloopControl_perfTest_mlat);
