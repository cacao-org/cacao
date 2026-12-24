// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    WFScamsim.c
 * @brief   camera simulation for WFS
 *
 */
#include "milk_runnable.h"

#include "ImageStreamIO/ImageStruct.h"

#include "COREMOD_memory/COREMOD_memory.h"


#include "statistic/statistic.h"

// Local variables
static char    wfssignal_in[FUNCTION_PARAMETER_STRMAXLEN] = "";
static char    wfsim_out[FUNCTION_PARAMETER_STRMAXLEN]    = "";
static int64_t compdarkadd                                = 0;
static char    wfsdark[FUNCTION_PARAMETER_STRMAXLEN]      = "";
static float   zerolevel                                  = 0.0f;
static float   fluxtotal                                  = -1.0f;
static float   camgain                                    = 1.0f;
static int64_t compphnoise                                = 0;
static float   camRON                                     = 0.0f;

#define FPS_PARAMS(X)                                                                              \
    X(".wfssignal", wfssignal_in, FPTYPE_STREAMNAME, 1, (FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT), \
      "Wavefront sensor input signal")                                                             \
    X(".wfscamim", wfsim_out, FPTYPE_STREAMNAME, 1, (FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT),     \
      "Wavefront sensor ouput image")                                                              \
    X(".compdarkadd", &compdarkadd, FPTYPE_ONOFF, 1, (FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN),     \
      "subtract dark")                                                                             \
    X(".camdark", wfsdark, FPTYPE_STREAMNAME, 1, (FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT),        \
      "camera dark frame")                                                                         \
    X(".zerolevel", &zerolevel, FPTYPE_FLOAT32, 1, (FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN),       \
      "added to the input signal before scaling [signal units]")                                   \
    X(".fluxtotal", &fluxtotal, FPTYPE_FLOAT32, 1, (FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN),       \
      "total output flux [phe-], <0 if no scaling")                                                \
    X(".camgain", &camgain, FPTYPE_FLOAT32, 1, (FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN),           \
      "camera gain [e- / ADU]")                                                                    \
    X(".compphnoise", &compphnoise, FPTYPE_ONOFF, 1, (FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN),     \
      "compute photon noise")                                                                      \
    X(".camRON", &camRON, FPTYPE_FLOAT32, 1, (FPFLAG_DEFAULT_INPUT | FPFLAG_WRITERUN),             \
      "camera readout noise [e-] (neg = 0)")

MILK_PARAMS_DEFINE(WFScamsim, FPS_PARAMS);


// Optional custom configuration checks.
// Runs at every configuration check loop iteration
//
static errno_t customCONFcheck()
{
    if (milk_data.fpsptr != NULL)
    {
        long fpi_compdarkadd = functionparameter_GetParamIndex(milk_data.fpsptr, ".compdarkadd");
        long fpi_zerolevel   = functionparameter_GetParamIndex(milk_data.fpsptr, ".zerolevel");
        long fpi_fluxtotal   = functionparameter_GetParamIndex(milk_data.fpsptr, ".fluxtotal");
        long fpi_camgain     = functionparameter_GetParamIndex(milk_data.fpsptr, ".camgain");
        long fpi_compphnoise = functionparameter_GetParamIndex(milk_data.fpsptr, ".compphnoise");
        long fpi_camRON      = functionparameter_GetParamIndex(milk_data.fpsptr, ".camRON");

        if (fpi_compdarkadd > -1)
        {
            milk_data.fpsptr->parray[fpi_compdarkadd].fpflag |= FPFLAG_WRITERUN;
        }
        if (fpi_zerolevel > -1)
        {
            milk_data.fpsptr->parray[fpi_zerolevel].fpflag |= FPFLAG_WRITERUN;
        }
        if (fpi_fluxtotal > -1)
        {
            milk_data.fpsptr->parray[fpi_fluxtotal].fpflag |= FPFLAG_WRITERUN;
        }
        if (fpi_camgain > -1)
        {
            milk_data.fpsptr->parray[fpi_camgain].fpflag |= FPFLAG_WRITERUN;
        }
        if (fpi_compphnoise > -1)
        {
            milk_data.fpsptr->parray[fpi_compphnoise].fpflag |= FPFLAG_WRITERUN;
        }
        if (fpi_camRON > -1)
        {
            milk_data.fpsptr->parray[fpi_camRON].fpflag |= FPFLAG_WRITERUN;
        }
    }

    return RETURN_SUCCESS;
}


// detailed help
static errno_t __attribute__((unused)) help_function()
{
    return RETURN_SUCCESS;
}


static MILK_HOT errno_t WFScamsim_compute(const MILK_RUNNABLE *self)
{
    DEBUG_TRACE_FSTART();


    IMGID wfssignalimg = imgid_make_from_name(wfssignal_in);
    resolveIMGID(&wfssignalimg, ERRMODE_WARN, dcimg, dcnimg);
    if (wfssignalimg.ID == -1)
    {
        return RETURN_FAILURE;
    }

    uint32_t sizexWFS = wfssignalimg.md->size[0];
    uint32_t sizeyWFS = wfssignalimg.md->size[1];

    uint64_t sizeWFS = (uint64_t) sizexWFS;
    sizeWFS *= sizeyWFS;

    IMGID wfsdarkimg = imgid_make_from_name(wfsdark);

    resolveIMGID(&wfsdarkimg, ERRMODE_WARN, dcimg, dcnimg);

    IMGID imcamtmpimg = imgid_make_from_name_2D("imcamtmp", sizexWFS, sizeyWFS);
    createimagefromIMGID(&imcamtmpimg);

    // Create output
    //
    IMGID wfsoutimg;
    {
        wfsoutimg = stream_connect_create_2D(wfsim_out, sizexWFS, sizeyWFS, _DATATYPE_UINT16);
    }


    MILK_PROCINFO_INIT(self)
    MILK_PROCINFO_LOOPSTART(self)
    {
        // scale flux
        // ensure there is no negative value
        //
        if (fluxtotal < 0.0)
        {
            // do not scale
            for (uint64_t ii = 0; ii < sizeWFS; ii++)
            {
                imcamtmpimg.im->array.F[ii] = wfssignalimg.im->array.F[ii] + zerolevel;
            }
        }
        else
        {
            for (uint64_t ii = 0; ii < sizeWFS; ii++)
            {
                float val = wfssignalimg.im->array.F[ii] + zerolevel;
                if (val > 0.0)
                {
                    imcamtmpimg.im->array.F[ii] = fluxtotal * val;
                }
                else
                {
                    imcamtmpimg.im->array.F[ii] = 0.0;
                }
            }
        }

        // add photon noise
        //
        if (fluxtotal >= 0.0)
        {
            if (compphnoise)
            {
                for (uint64_t ii = 0; ii < sizeWFS; ii++)
                {
                    imcamtmpimg.im->array.F[ii] = poisson(imcamtmpimg.im->array.F[ii]);
                }
            }
        }

        // add readout noise
        //
        if (fluxtotal >= 0.0)
        {
            if (camRON > 0.0)
            {
                for (uint64_t ii = 0; ii < sizeWFS; ii++)
                {
                    imcamtmpimg.im->array.F[ii] += camRON * gauss();
                }
            }
        }

        // convert to ADU
        //
        if (fluxtotal >= 0.0)
        {
            for (uint64_t ii = 0; ii < sizeWFS; ii++)
            {
                imcamtmpimg.im->array.F[ii] /= camgain;
            }
        }


        // add dark
        //
        if (fluxtotal >= 0.0)
        {
            if (wfsdarkimg.ID != -1)
            {
                for (uint64_t ii = 0; ii < sizeWFS; ii++)
                {
                    imcamtmpimg.im->array.F[ii] += wfsdarkimg.im->array.F[ii];
                }
            }
        }

        // write to output camera
        //
        for (uint64_t ii = 0; ii < sizeWFS; ii++)
        {
            float tmpval = imcamtmpimg.im->array.F[ii];
            if (tmpval < 0.0)
            {
                wfsoutimg.im->array.UI16[ii] = 0;
            }
            else if (tmpval > 65535)
            {
                wfsoutimg.im->array.UI16[ii] = 65535;
            }
            else
            {
                wfsoutimg.im->array.UI16[ii] = (uint16_t) tmpval;
            }
        }

        DEBUG_TRACEPOINT(" ");

        struct timespec ts;
        if (clock_gettime(CLOCK_ISIO, &ts) == -1)
        {
            perror("clock_gettime");
            exit(EXIT_FAILURE);
        }
        wfsoutimg.im->md->atime = ts;

        processinfo_update_output_stream(processinfo, wfsoutimg.im, NULL);
    }
    MILK_PROCINFO_END(self)

    imgid_free(&wfssignalimg);
    imgid_free(&wfsdarkimg);
    imgid_free(&imcamtmpimg);
    imgid_free(&wfsoutimg);

    DEBUG_TRACE_FEXIT();
    return RETURN_SUCCESS;
}

const MILK_RUNNABLE runnable_AOloopControl_IOtools_WFScamsim = {
    .kind = MILK_RUNNABLE_FPS,
    .app  = { .fps_name         = "WFScamsim",
              .cmdkey           = "WFScamsim",
              .description      = "simulate WFS camera",
              .description_long = "Simulate a wavefront sensor camera by applying photon noise, "
                                  "readout noise, and detector response to an ideal WFS image." },
    .srcfile = __FILE__,
    MILK_PARAMS_REF(WFScamsim),
    .compute   = WFScamsim_compute,
    .confcheck = customCONFcheck,
};
EXPORT_FPSEXEC(cacao, "cacaoiot-wfscamsim", runnable_AOloopControl_IOtools_WFScamsim);
