// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file acquireWFSim.c
 * @brief Acquirewfsim module
 */


#include "milk_runnable.h"

#include <math.h>

#include "COREMOD_memory/COREMOD_memory.h"


/* ================================================================
 * 2.  LOCAL PARAMETER VARIABLES
 * ============================================================= */

static char     insname[FUNCTION_PARAMETER_STRMAXLEN]     = "inV";
static uint32_t AOloopindex                               = 0;
static uint32_t semindex                                  = 1;
static float    fluxtotal                                 = 0.0f;
static float    GPUalpha                                  = 0.0f;
static float    GPUbeta                                   = 0.0f;
static float    WFSnormfloor                              = 0.0f;
static float    WFStaveragegain                           = 0.01f;
static float    WFStaveragemult                           = 0.999f;
static float    WFSrefcgain                               = 0.0f;
static float    WFSrefcmult                               = 1.0f;
static int64_t  compWFSsubdark                            = 1;
static int64_t  compWFSnormalize                          = 1;
static int64_t  compWFSmask                               = 1;
static int64_t  compWFSrefsub                             = 1;
static int64_t  compWFSsigav                              = 1;
static int64_t  compWFSrefc                               = 1;
static int64_t  resetWFSrefc                              = 0;
static float    WFSzpogain                                = 1.0f;
static int64_t  compWFSzpo_ogtrack                        = 0;
static float    WFSzpogain_eff                            = 1.0f;
static char     wfszposname[FUNCTION_PARAMETER_STRMAXLEN] = "aolX_wfszpo";
static int64_t  compWFSbias                               = 0;
static float    WFSbias_gain                              = 1.0f;
static float    WFSbias_ema                               = 0.02f;
static float    WFSbias_max                               = 1.3f;
static float    WFSbias_alpha                             = 0.0f;
static float    WFSbias_alpha_raw                         = 0.0f;


/* ================================================================
 * 3.  UNIFIED PARAMETER TABLE (X-Macro)
 * ============================================================= */

#define FPS_PARAMS(X)                                                                               \
    X(".insname", insname, FPTYPE_STREAMNAME, 1, FPFLAG_DEFAULT_TRIGGER_STREAM,                     \
      "input stream name")                                                                          \
    X(".AOloopindex", &AOloopindex, FPTYPE_UINT32, 1, FPFLAG_DEFAULT_INPUT, "loop index")           \
    X(".semindex", &semindex, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT, "input semaphore index")      \
    X(".WFStaveragegain", &WFStaveragegain, FPTYPE_FLOAT32, 0,                                      \
      (FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN), "tmlt*(1-tg)*imwfs3+tg*imwfs2")                     \
    X(".WFStaveragemult", &WFStaveragemult, FPTYPE_FLOAT32, 0,                                      \
      (FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN), "tmlt*(1-tg)*imwfs3+tg*imwfs2")                     \
    X(".WFSrefcmult", &WFSrefcmult, FPTYPE_FLOAT32, 0, (FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN),    \
      "mlt*(wfsref-zpo)+(1-m)*refc")                                                                \
    X(".WFSrefcgain", &WFSrefcgain, FPTYPE_FLOAT32, 0, (FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN),    \
      "wfsrefc+gain*imwfs3->wfsrefc")                                                               \
    X(".out.fluxtotal", &fluxtotal, FPTYPE_FLOAT32, 0, (FPFLAG_DEFAULT_OUTPUT | FPFLAG_WRITERUN),   \
      "total flux")                                                                                 \
    X(".out.GPUalpha", &GPUalpha, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT,                         \
      "GPU alpha coefficient")                                                                      \
    X(".out.GPUbeta", &GPUbeta, FPTYPE_FLOAT32, 0, FPFLAG_DEFAULT_OUTPUT, "GPU beta coefficient")   \
    X(".WFSnormfloor", &WFSnormfloor, FPTYPE_FLOAT32, 0, (FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN),  \
      "WFS flux floor for normalize")                                                               \
    X(".comp.darksub", &compWFSsubdark, FPTYPE_ONOFF, 0, (FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN),  \
      "-wfsdark, x wfsmult->imWFS0")                                                                \
    X(".comp.WFSnormalize", &compWFSnormalize, FPTYPE_ONOFF, 0,                                     \
      (FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN), "normalize over wfsmask->imWFS1")                   \
    X(".comp.compWFSmask", &compWFSmask, FPTYPE_ONOFF, 0, (FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN), \
      "x wfsmask ?")                                                                                \
    X(".comp.WFSrefsub", &compWFSrefsub, FPTYPE_ONOFF, 0, (FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN), \
      "subtract WFS ref ->imWFS2")                                                                  \
    X(".comp.WFSsigav", &compWFSsigav, FPTYPE_ONOFF, 0, (FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN),   \
      "average WFS signal")                                                                         \
    X(".comp.WFSrefc", &compWFSrefc, FPTYPE_ONOFF, 0, (FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN),     \
      "WFS reference correction")                                                                   \
    X(".comp.resetWFSrefc", &resetWFSrefc, FPTYPE_ONOFF, 0,                                         \
      (FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN), "reset WFS reference correction")                   \
    X(".WFSzpogain", &WFSzpogain, FPTYPE_FLOAT32, 0, (FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN),      \
      "optical-gain scale applied to wfszpo")                                                       \
    X(".comp.WFSzpo_ogtrack", &compWFSzpo_ogtrack, FPTYPE_ONOFF, 0,                                 \
      (FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN),                                                     \
      "scale WFSzpogain dynamically by clamp(1-WFSbias_alpha,0,1) for unmod PyWFS")                 \
    X(".out.WFSzpogain_eff", &WFSzpogain_eff, FPTYPE_FLOAT32, 0,                                    \
      (FPFLAG_DEFAULT_OUTPUT | FPFLAG_WRITERUN), "effective WFSzpogain after dynamic OG tracking")  \
    X(".wfszpo", wfszposname, FPTYPE_STREAMNAME, 1, FPFLAG_DEFAULT_INPUT, "WFS zero point offset")  \
    X(".comp.WFSbias", &compWFSbias, FPTYPE_ONOFF, 0,                                               \
      (FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN), "dynamic unmod-PyWFS diffraction bias comp")        \
    X(".WFSbias_gain", &WFSbias_gain, FPTYPE_FLOAT32, 0,                                            \
      (FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN), "gain multiplier on WFS bias reference shift")      \
    X(".WFSbias_ema", &WFSbias_ema, FPTYPE_FLOAT32, 0,                                              \
      (FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN), "EMA rate per frame for WFS bias alpha")            \
    X(".WFSbias_max", &WFSbias_max, FPTYPE_FLOAT32, 0,                                              \
      (FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN), "upper clamp on estimated bias alpha")              \
    X(".out.WFSbias_alpha", &WFSbias_alpha, FPTYPE_FLOAT32, 0,                                      \
      (FPFLAG_DEFAULT_OUTPUT | FPFLAG_WRITERUN), "EMA-smoothed WFS bias alpha (1-S)")               \
    X(".out.WFSbias_alpha_raw", &WFSbias_alpha_raw, FPTYPE_FLOAT32, 0,                              \
      (FPFLAG_DEFAULT_OUTPUT | FPFLAG_WRITERUN), "instantaneous outer-cross WFS bias alpha")


MILK_PARAMS_DEFINE(acquireWFSim, FPS_PARAMS);


static MILK_HOT errno_t acquireWFSim_compute(const MILK_RUNNABLE *self)
{
    DEBUG_TRACE_FSTART();


    // connect to WFS image
    IMGID imgwfsim = stream_connect(insname);
    if (imgwfsim.ID == -1)
    {
        printf("ERROR: no WFS input\n");
        return RETURN_FAILURE;
    }
    uint32_t sizexWFS = imgwfsim.md->size[0];
    uint32_t sizeyWFS = imgwfsim.md->size[1];
    uint64_t sizeWFS  = sizexWFS * sizeyWFS;
    uint8_t  WFSatype = imgwfsim.md->datatype;


    // create/read images
    IMGID imgimWFS0;
    IMGID imgimWFS1;
    IMGID imgimWFS2;
    IMGID imgimWFS3;
    IMGID imgwfsref;
    IMGID imgwfsrefc;
    IMGID imgwfsmask;
    {
        char name[STRINGMAXLEN_IMGNAME];

        WRITE_IMAGENAME(name, "aol%u_imWFS0", AOloopindex);
        imgimWFS0 = stream_connect_create_2Df32(name, sizexWFS, sizeyWFS);

        WRITE_IMAGENAME(name, "aol%u_imWFS1", AOloopindex);
        imgimWFS1 = stream_connect_create_2Df32(name, sizexWFS, sizeyWFS);

        WRITE_IMAGENAME(name, "aol%u_imWFS2", AOloopindex);
        imgimWFS2 = stream_connect_create_2Df32(name, sizexWFS, sizeyWFS);

        WRITE_IMAGENAME(name, "aol%u_imWFS3", AOloopindex);
        imgimWFS3 = stream_connect_create_2Df32(name, sizexWFS, sizeyWFS);

        WRITE_IMAGENAME(name, "aol%u_wfsref", AOloopindex);
        imgwfsref = stream_connect_create_2Df32(name, sizexWFS, sizeyWFS);

        WRITE_IMAGENAME(name, "aol%u_wfsrefc", AOloopindex);
        imgwfsrefc = stream_connect_create_2Df32(name, sizexWFS, sizeyWFS);

        WRITE_IMAGENAME(name, "aol%u_wfsmask", AOloopindex);
        imgwfsmask = stream_connect_create_2Df32(name, sizexWFS, sizeyWFS);
    }


    if (imgwfsmask.md->creatorPID == getpid())
    {
        // if wfsmask created here, initialize it to 1
        printf("INITIALIZING wfsmask to 1\n");
        for (uint64_t ii = 0; ii < imgwfsmask.md->nelement; ii++)
        {
            imgwfsmask.im->array.F[ii] = 1.0;
        }
    }


    list_image_ID();

    int wfsim_semwaitindex = ImageStreamIO_getsemwaitindex(imgwfsim.im, semindex);
    if (wfsim_semwaitindex > -1)
    {
        semindex = wfsim_semwaitindex;
    }

    // initialize camera averaging arrays if not already done
    void *__restrict array_tmp;
    array_tmp = malloc(sizeof(float) * sizeWFS);
    if (array_tmp == NULL)
    {
        PRINT_ERROR("malloc returns NULL pointer");
        abort();
    }
    float *__restrict arrayftmp    = (float *) array_tmp;
    uint16_t *__restrict arrayutmp = (uint16_t *) array_tmp;
    int16_t *__restrict arraystmp  = (int16_t *) array_tmp;

    // LOAD DARK
    IMGID imgwfsdark;
    {
        char wfsdarkname[STRINGMAXLEN_STREAMNAME];
        WRITE_IMAGENAME(wfsdarkname, "aol%u_wfsdark", AOloopindex);
        imgwfsdark = stream_connect(wfsdarkname);
    }


    // LOAD WFS MULT
    IMGID imgwfsmult;
    {
        char wfsmultname[STRINGMAXLEN_STREAMNAME];
        WRITE_IMAGENAME(wfsmultname, "aol%u_wfsmult", AOloopindex);
        imgwfsmult = stream_connect(wfsmultname);
    }


    // WFS zero point offset
    //
    IMGID imgdispzpo;
    {
        imgdispzpo = stream_connect_create_2Df32(wfszposname, sizexWFS, sizeyWFS);
    }

    // Dynamic unmodulated-PyWFS diffraction-washout bias reference streams
    //
    IMGID imgwfsreffull;
    IMGID imgwfsbiasin;
    IMGID imgwfsbiasout;
    {
        char name[STRINGMAXLEN_IMGNAME];

        WRITE_IMAGENAME(name, "aol%u_wfsref_full", AOloopindex);
        imgwfsreffull = stream_connect_create_2Df32(name, sizexWFS, sizeyWFS);

        WRITE_IMAGENAME(name, "aol%u_wfsbias_in", AOloopindex);
        imgwfsbiasin = stream_connect_create_2Df32(name, sizexWFS, sizeyWFS);

        WRITE_IMAGENAME(name, "aol%u_wfsbias_out", AOloopindex);
        imgwfsbiasout = stream_connect_create_2Df32(name, sizexWFS, sizeyWFS);
    }

    float bias_alpha_state = 0.0f;
    int   bias_primed      = 0;


    struct timespec time1, time2;
    long            n_print_timings = 5000;

    MILK_PROCINFO_INIT(self)
    MILK_PROCINFO_LOOPSTART(self)
    {
        // ===========================================
        // COPY FRAME TO LOCAL MEMORY BUFFER
        // ===========================================

        int slice = 0;


        DEBUG_TRACEPOINT(" ");

        if (processinfo->loopcnt % n_print_timings == 0)
        {
            clock_gettime(CLOCK_MILK, &time1);
        }

        void *ptrv = NULL;
        switch (WFSatype)
        {
        case _DATATYPE_FLOAT:
        case _DATATYPE_UINT16:
        case _DATATYPE_INT16:
        {
            int ts = ImageStreamIO_typesize(imgwfsim.md->datatype);
            ptrv   = imgwfsim.im->array.raw + ts * slice * sizeWFS;
            memcpy(array_tmp, ptrv, ts * sizeWFS);
        }
        break;

        default:
            PRINT_ERROR("DATA TYPE NOT SUPPORTED");
            abort();
            break;
        }

        if (processinfo->loopcnt % n_print_timings == 0)
        {
            clock_gettime(CLOCK_MILK, &time2);
            printf("Pre-copy time: %f us\n", timespec_diff_double(time1, time2) * 1e6);
        }


        // ===================================================
        // SUBTRACT WFSDARK AND MULTIPLY BY WFSMULT-> imWFS0
        // ===================================================
        DEBUG_TRACEPOINT(" ");

        // check wfsdark is to be subtracted
        int status_darksub = 0;


        // check if wfsmult to be applied
        //int status_wfsmult = 0;

        if (compWFSsubdark && imgwfsdark.ID != -1)
        {
            status_darksub = 1;
        }

        if (processinfo->loopcnt % n_print_timings == 0)
        {
            clock_gettime(CLOCK_MILK, &time1);
        }

        imgimWFS0.md->write = 1;

        switch (WFSatype)
        {
        case _DATATYPE_UINT16:
            if (status_darksub == 0)
            {
                // no dark subtraction, convert data to float
                for (uint_fast64_t ii = 0; ii < sizeWFS; ii++)
                {
                    imgimWFS0.im->array.F[ii] = ((float) arrayutmp[ii]);
                }
            }
            else
            {
                // dark subtraction
                for (uint_fast64_t ii = 0; ii < sizeWFS; ii++)
                {
                    imgimWFS0.im->array.F[ii] =
                        ((float) arrayutmp[ii]) - imgwfsdark.im->array.F[ii];
                }
            }
            break;

        case _DATATYPE_INT16:
            if (status_darksub == 0)
            {
                // no dark subtraction, convert data to float
                for (uint_fast64_t ii = 0; ii < sizeWFS; ii++)
                {
                    imgimWFS0.im->array.F[ii] = ((float) arraystmp[ii]);
                }
            }
            else
            {
                // dark subtraction
                for (uint_fast64_t ii = 0; ii < sizeWFS; ii++)
                {
                    imgimWFS0.im->array.F[ii] =
                        ((float) arraystmp[ii]) - imgwfsdark.im->array.F[ii];
                }
            }
            break;

        case _DATATYPE_FLOAT:
            if (status_darksub == 0)
            {
                // no dark subtraction, copy data to imWFS0
                memcpy(imgimWFS0.im->array.F, arrayftmp, sizeof(float) * sizeWFS);
            }
            else
            {
                // dark subtraction
                for (uint_fast64_t ii = 0; ii < sizeWFS; ii++)
                {
                    imgimWFS0.im->array.F[ii] = arrayftmp[ii] - imgwfsdark.im->array.F[ii];
                }
            }
            break;

        default:
            printf("ERROR: WFS data type not recognized\n File %s, line %d\n", __FILE__, __LINE__);
            printf("datatype = %d\n", WFSatype);
            exit(0);
            break;
        }

        if (status_darksub == 1)
        {
            if (imgwfsmult.ID != -1)
            {
                for (uint_fast64_t ii = 0; ii < sizeWFS; ii++)
                {
                    imgimWFS0.im->array.F[ii] *= imgwfsmult.im->array.F[ii];
                }
            }
        }

        processinfo_update_output_stream(processinfo, imgimWFS0.im, NULL);
        if (processinfo->loopcnt % n_print_timings == 0)
        {
            clock_gettime(CLOCK_MILK, &time2);
            printf("Dark sub to imWFS0: %f us\n", timespec_diff_double(time1, time2) * 1e6);
        }


        DEBUG_TRACEPOINT(" ");


        // ===========================================
        // NORMALIZE imWFS0 -> imWFS1
        // ===========================================
        int status_normalize = 0;

        if (processinfo->loopcnt % n_print_timings == 0)
        {
            clock_gettime(CLOCK_MILK, &time1);
        }
        imgimWFS1.md->write = 1;

        if (compWFSnormalize)
        {
            status_normalize = 1;

            // Compute image total over wfsmask
            //
            double   imtotal = 0.0;
            uint64_t nelem   = imgimWFS0.md->size[0] * imgimWFS0.md->size[1];

            if (imgwfsmask.ID != -1)
            {
                for (uint64_t ii = 0; ii < nelem; ii++)
                {
                    imtotal += imgimWFS0.im->array.F[ii] * imgwfsmask.im->array.F[ii];
                }
            }
            else
            {
                for (uint64_t ii = 0; ii < nelem; ii++)
                {
                    imtotal += imgimWFS0.im->array.F[ii];
                }
            }
            fluxtotal = imtotal;


            // avoiding division by zero
            //
            double fluxtotpos = fluxtotal;
            if (fluxtotpos < 0.0)
            {
                fluxtotpos = 0.0;
            }
            double totalinv = 1.0 / (fluxtotal + WFSnormfloor * sizeWFS);


            if ((imgwfsmask.ID != -1) && compWFSmask)
            {
                for (uint64_t ii = 0; ii < sizeWFS; ii++)
                {
                    imgimWFS1.im->array.F[ii] =
                        imgimWFS0.im->array.F[ii] * totalinv * imgwfsmask.im->array.F[ii];
                }
            }
            else
            {
                for (uint64_t ii = 0; ii < sizeWFS; ii++)
                {
                    imgimWFS1.im->array.F[ii] = imgimWFS0.im->array.F[ii] * totalinv;
                }
            }
        }
        else
        {
            uint64_t nelem = imgimWFS0.md->size[0] * imgimWFS0.md->size[1];
            if (imgwfsmask.ID != -1)
            {
                for (uint64_t ii = 0; ii < nelem; ii++)
                {
                    imgimWFS1.im->array.F[ii] =
                        imgimWFS0.im->array.F[ii] * imgwfsmask.im->array.F[ii];
                }
            }
            else
            {
                memcpy(imgimWFS1.im->array.F, imgimWFS0.im->array.F, sizeof(float) * sizeWFS);
            }
        }
        processinfo_update_output_stream(processinfo, imgimWFS1.im, NULL);
        if (processinfo->loopcnt % n_print_timings == 0)
        {
            clock_gettime(CLOCK_MILK, &time2);
            printf("Renorm to imWFS1: %f us\n", timespec_diff_double(time1, time2) * 1e6);
        }


        // ===========================================
        // REFERENCE SUBTRACT imWFS2 -> imWFS2
        // ===========================================

        int status_refsub = 0;
        if (processinfo->loopcnt % n_print_timings == 0)
        {
            clock_gettime(CLOCK_MILK, &time1);
        }
        if (compWFSrefsub)
        {
            // subtract reference
            status_refsub       = 1;
            imgimWFS2.md->write = 1;

            if (imgwfsrefc.ID != -1)
            {
                for (uint64_t ii = 0; ii < sizeWFS; ii++)
                {
                    imgimWFS2.im->array.F[ii] =
                        imgimWFS1.im->array.F[ii] - imgwfsrefc.im->array.F[ii];
                }
            }

            processinfo_update_output_stream(processinfo, imgimWFS2.im, NULL);
        }
        else
        {
            imgimWFS2.md->write = 1;
            memcpy(imgimWFS2.im->array.F, imgimWFS1.im->array.F, sizeof(float) * sizeWFS);

            processinfo_update_output_stream(processinfo, imgimWFS2.im, NULL);
        }
        if (processinfo->loopcnt % n_print_timings == 0)
        {
            clock_gettime(CLOCK_MILK, &time2);
            printf("Refsub to imWFS2: %f us\n", timespec_diff_double(time1, time2) * 1e6);
        }


        // ===========================================
        // AVERAGE -> imWFS3
        // ===========================================

        int status_ave = 0;
        if (processinfo->loopcnt % n_print_timings == 0)
        {
            clock_gettime(CLOCK_MILK, &time1);
        }
        if (compWFSsigav)
        {
            status_ave          = 1;
            imgimWFS3.md->write = 1;
            float tave_gain     = WFStaveragegain;
            float tave_mult     = WFStaveragemult;
            for (uint64_t ii = 0; ii < sizeWFS; ii++)
            {
                float valf = tave_mult * ((1.0 - tave_gain) * imgimWFS3.im->array.F[ii] +
                                          tave_gain * imgimWFS2.im->array.F[ii]);

                // clean any NaN or inf, as they would loop back to wfsrefc
                if (isnormal(valf))
                {
                    imgimWFS3.im->array.F[ii] = valf;
                }
                else
                {
                    imgimWFS3.im->array.F[ii] = 0.0;
                }
            }
            processinfo_update_output_stream(processinfo, imgimWFS3.im, NULL);
        }
        if (processinfo->loopcnt % n_print_timings == 0)
        {
            clock_gettime(CLOCK_MILK, &time2);
            printf("Av to imWFS3: %f us\n", timespec_diff_double(time1, time2) * 1e6);
        }

        // ===========================================
        // UPDATE wfsrefc
        // ===========================================

        int status_wfsrefc = 0;
        if (processinfo->loopcnt % n_print_timings == 0)
        {
            clock_gettime(CLOCK_MILK, &time1);
        }


        // Reset imWFS3, wfsrefc and wfszpo to zero
        //
        if (resetWFSrefc)
        {
            for (uint64_t ii = 0; ii < sizeWFS; ii++)
            {
                imgwfsrefc.im->array.F[ii] = imgwfsref.im->array.F[ii];
                imgdispzpo.im->array.F[ii] = 0.0;
                imgimWFS3.im->array.F[ii]  = 0.0;
            }
            bias_alpha_state  = 0.0f;
            bias_primed       = 0;
            WFSbias_alpha     = 0.0f;
            WFSbias_alpha_raw = 0.0f;

            // toggle back to OFF
            resetWFSrefc = 0;
            functionparameter_SetParamValue_ONOFF(milk_data.fpsptr, ".comp.resetWFSrefc", 0);
        }

        // Estimate dynamic unmodulated-PyWFS diffraction-washout scalar alpha(t) from
        // unclipped dark-subtracted imWFS0 outside wfsmask (disjoint from slope pixels).
        float bias_scale = 0.0f;
        if (compWFSbias && imgwfsreffull.ID != -1 && imgwfsbiasout.ID != -1 &&
            imgwfsbiasin.ID != -1)
        {
            const float *wf0      = imgimWFS0.im->array.F;
            const float *rfull    = imgwfsreffull.im->array.F;
            const float *wout     = imgwfsbiasout.im->array.F;
            double       full_sum = 0.0;
            for (uint64_t ii = 0; ii < sizeWFS; ii++)
            {
                full_sum += (double) wf0[ii];
            }
            double flux_min = (double) WFSnormfloor * (double) sizeWFS;
            if (full_sum > flux_min && full_sum > 1e-12)
            {
                double inv_full = 1.0 / full_sum;
                double a_raw    = 0.0;
                for (uint64_t ii = 0; ii < sizeWFS; ii++)
                {
                    float w = wout[ii];
                    if (w != 0.0f)
                    {
                        a_raw += ((double) wf0[ii] * inv_full - (double) rfull[ii]) * (double) w;
                    }
                }
                if (!isfinite(a_raw))
                {
                    a_raw = 0.0;
                }
                WFSbias_alpha_raw = (float) a_raw;
                float amax = (isfinite(WFSbias_max) && WFSbias_max > 0.0f) ? WFSbias_max : 1.3f;
                float a_cl = (float) a_raw;
                if (a_cl < 0.0f)
                {
                    a_cl = 0.0f;
                }
                else if (a_cl > amax)
                {
                    a_cl = amax;
                }
                float ema = (isfinite(WFSbias_ema) && WFSbias_ema > 0.0f && WFSbias_ema <= 1.0f)
                                ? WFSbias_ema
                                : 0.02f;
                if (!bias_primed)
                {
                    bias_alpha_state = a_cl;
                    bias_primed      = 1;
                }
                else
                {
                    bias_alpha_state = (1.0f - ema) * bias_alpha_state + ema * a_cl;
                }
                WFSbias_alpha = bias_alpha_state;
                float bgain   = isfinite(WFSbias_gain) ? WFSbias_gain : 1.0f;
                bias_scale    = bgain * bias_alpha_state;
            }
        }
        else if (!compWFSbias && bias_primed)
        {
            bias_alpha_state  = 0.0f;
            bias_primed       = 0;
            WFSbias_alpha     = 0.0f;
            WFSbias_alpha_raw = 0.0f;
        }

        if (compWFSrefc)
        {
            status_wfsrefc       = 1;
            imgwfsrefc.md->write = 1;
            float refcgain       = WFSrefcgain;
            float refcmult       = WFSrefcmult;
            float zpogain        = isfinite(WFSzpogain) ? WFSzpogain : 1.0f;
            if (compWFSzpo_ogtrack && compWFSbias && bias_primed)
            {
                float og_track = 1.0f - bias_alpha_state;
                if (og_track < 0.0f)
                {
                    og_track = 0.0f;
                }
                else if (og_track > 1.0f)
                {
                    og_track = 1.0f;
                }
                zpogain *= og_track;
            }
            WFSzpogain_eff = zpogain;
            if (imgwfsref.ID != -1)
            {
                // refcmult is pulling refc toward ref + bias_scale*wfsbias_in + zpogain*wfszpo
                const float *bias_in = (bias_scale != 0.0f && imgwfsbiasin.ID != -1)
                                           ? imgwfsbiasin.im->array.F
                                           : NULL;
                for (uint64_t ii = 0; ii < sizeWFS; ii++)
                {
                    float ref_eff = imgwfsref.im->array.F[ii] + zpogain * imgdispzpo.im->array.F[ii];
                    if (bias_in != NULL)
                    {
                        ref_eff += bias_scale * bias_in[ii];
                    }
                    imgwfsrefc.im->array.F[ii] =
                        imgwfsmask.im->array.F[ii] * refcmult * ref_eff +
                        (1.0f - refcmult) * imgwfsrefc.im->array.F[ii];
                }
            }

            for (uint64_t ii = 0; ii < sizeWFS; ii++)
            {
                // refcgain is zeroing residual
                //
                imgwfsrefc.im->array.F[ii] =
                    imgwfsrefc.im->array.F[ii] + refcgain * imgimWFS3.im->array.F[ii];
            }

            // normalize
            if (compWFSnormalize)
            {
                // Compute image total
                double   imtotal = 0.0;
                uint64_t nelem   = imgwfsrefc.md->size[0] * imgwfsrefc.md->size[1];

                for (uint64_t ii = 0; ii < nelem; ii++)
                {
                    imtotal += imgwfsrefc.im->array.F[ii];
                }
                for (uint64_t ii = 0; ii < nelem; ii++)
                {
                    float valf = imgwfsrefc.im->array.F[ii];
                    valf /= imtotal;

                    if (isnormal(valf))
                    {
                        imgwfsrefc.im->array.F[ii] = valf;
                    }
                    else
                    {
                        imgwfsrefc.im->array.F[ii] = 0.0;
                    }
                }
            }

            // clean any NaN or inf, as they would loop back to wfsrefc
            for (uint64_t ii = 0; ii < imgwfsrefc.md->size[0] * imgwfsrefc.md->size[1]; ii++)
            {
                float valf = imgwfsrefc.im->array.F[ii];
                if (isnormal(valf))
                {
                    imgwfsrefc.im->array.F[ii] = valf;
                }
                else
                {
                    imgwfsrefc.im->array.F[ii] = 0.0;
                }
            }


            processinfo_update_output_stream(processinfo, imgwfsrefc.im, NULL);
        }
        if (processinfo->loopcnt % n_print_timings == 0)
        {
            clock_gettime(CLOCK_MILK, &time2);
            printf("refc to imgwfsrefc: %f us\n", timespec_diff_double(time1, time2) * 1e6);
            fflush(stdout);
        }

        processinfo_WriteMessage_fmt(processinfo, "d%d n%d s%d a%d c%d", status_darksub,
                                     status_normalize, status_refsub, status_ave, status_wfsrefc);
    }
    MILK_PROCINFO_END(self)


    DEBUG_TRACE_FEXIT();
    return RETURN_SUCCESS;
}

const MILK_RUNNABLE runnable_AOloopControl_IOtools_acquireWFSim = {
    .kind    = MILK_RUNNABLE_FPS,
    .app     = { .fps_name         = "acquireWFS",
                 .cmdkey           = "acquireWFS",
                 .description      = "acquire WFS image",
                 .description_long = "Acquire and preprocess wavefront sensor images from a camera "
                                     "stream. Applies background subtraction and normalization." },
    .srcfile = __FILE__,
    MILK_PARAMS_REF(acquireWFSim),
    .compute = acquireWFSim_compute,
};
EXPORT_FPSEXEC(cacao, "cacaoiot-acquireWFS", runnable_AOloopControl_IOtools_acquireWFSim);
EXPORT_FPSEXEC(cacao, "cacaoiot-acqWFS", runnable_AOloopControl_IOtools_acquireWFSim);
