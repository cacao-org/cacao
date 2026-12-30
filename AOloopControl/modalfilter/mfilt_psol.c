// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    mfilt_psol.c
 * @brief   Pseudo-Open-Loop (PSOL) reconstruction Layer-1 add-on for mfilt
 */

#include <stdlib.h>
#include <string.h>

#include "mfilt_internal.h"

void mfilt_psol_init(MFILT_PSOL_STATE *psol, uint32_t NBmode, uint64_t loop_idx)
{
    psol->mvalDMbuff    = (float *) calloc((size_t) NBmode * MFILT_NBDMTSTEP, sizeof(float));
    psol->mvalDMvelbuff = (float *) calloc((size_t) NBmode * MFILT_NBDMTSTEP, sizeof(float));
    psol->mvalDMOL      = (float *) calloc(NBmode, sizeof(float));
    psol->DMtstep       = 0;
    psol->have_prev     = 0;

    char name[STRINGMAXLEN_STREAMNAME];
    WRITE_IMAGENAME(name, "aol%lu_modevalOL", loop_idx);
    psol->imgOLmval = stream_connect_create_2Df32(name, NBmode, 1);

    WRITE_IMAGENAME(name, "aol%lu_mWFSfact", loop_idx);
    psol->imgmWFSfact = stream_connect_create_2Df32(name, NBmode, 1);
    mfilt_init_ones_if_all_zero(psol->imgmWFSfact, NBmode);
}

void mfilt_psol_reset(MFILT_PSOL_STATE *psol, uint32_t NBmode)
{
    memset(psol->mvalDMbuff, 0, sizeof(float) * (size_t) NBmode * MFILT_NBDMTSTEP);
    memset(psol->mvalDMvelbuff, 0, sizeof(float) * (size_t) NBmode * MFILT_NBDMTSTEP);
    memset(psol->mvalDMOL, 0, sizeof(float) * NBmode);
    psol->have_prev = 0;
}

void mfilt_psol_free(MFILT_PSOL_STATE *psol)
{
    if (psol == NULL)
    {
        return;
    }
    free(psol->mvalDMbuff);
    free(psol->mvalDMvelbuff);
    free(psol->mvalDMOL);
    psol->mvalDMbuff    = NULL;
    psol->mvalDMvelbuff = NULL;
    psol->mvalDMOL      = NULL;
}

float *mfilt_psol_prev_dm_slot(MFILT_PSOL_STATE *psol, uint32_t NBmode)
{
    if (!psol->have_prev)
    {
        return NULL;
    }
    int prev_slot = (psol->DMtstep - 1 + MFILT_NBDMTSTEP) % MFILT_NBDMTSTEP;
    return &psol->mvalDMbuff[(size_t) prev_slot * NBmode];
}

void mfilt_psol_reconstruct(PROCESSINFO          *processinfo,
                            MFILT_PSOL_STATE     *psol,
                            MFILT_DYNPSOL_STATE  *dyn,
                            const MFILT_PSOL_CFG *cfg,
                            uint32_t              NBmode,
                            const float          *wfs_in,
                            const float          *recg,
                            MFILT_PSOL_FRAME     *frame_out)
{
    int   next_tstep     = (psol->DMtstep + 1) % MFILT_NBDMTSTEP;
    float latencytotalfr = cfg->latencyhardwfr + cfg->latencysoftwfr;
    if (latencytotalfr < 1.0f)
    {
        latencytotalfr = 1.0f;
    }
    if (latencytotalfr > (float) (MFILT_NBDMTSTEP - 3))
    {
        latencytotalfr = (float) (MFILT_NBDMTSTEP - 3);
    }
    int   latint   = (int) latencytotalfr;
    float latfrac  = latencytotalfr - (float) latint;
    float w_b1     = 1.0f - latfrac;
    int   DMtstep1 = psol->DMtstep - latint;
    int   DMtstep0 = DMtstep1 - 1;
    while (DMtstep1 < 0)
    {
        DMtstep1 += MFILT_NBDMTSTEP;
    }
    while (DMtstep0 < 0)
    {
        DMtstep0 += MFILT_NBDMTSTEP;
    }

    frame_out->latint     = latint;
    frame_out->latfrac    = latfrac;
    frame_out->w_b1       = w_b1;
    frame_out->next_tstep = next_tstep;

    const float *restrict dm_b0  = &psol->mvalDMbuff[(size_t) DMtstep0 * NBmode];
    const float *restrict dm_b1  = &psol->mvalDMbuff[(size_t) DMtstep1 * NBmode];
    const float *restrict dmv_b0 = &psol->mvalDMvelbuff[(size_t) DMtstep0 * NBmode];
    const float *restrict dmv_b1 = &psol->mvalDMvelbuff[(size_t) DMtstep1 * NBmode];
    const float *restrict mwfsf  = psol->imgmWFSfact.im->array.F;
    float *restrict       ol_out = psol->imgOLmval.im->array.F;

    mfilt_dynpsol_sync(processinfo, dyn, NBmode, cfg->dyn_enable, cfg->dyn_kernel_path,
                       cfg->dyn_reload_io, cfg->dyn_mode_out, cfg->dyn_ntaps_out,
                       cfg->dyn_nmode_out);

    const float c_ramp =
        (cfg->pf_mr_enable == 1 && cfg->pf_mr_substeps > 1u) ? (0.5f * latfrac * w_b1) : 0.0f;

    psol->imgOLmval.md[0].write = 1;
    if (cfg->dyn_enable == 1 && dyn->ready)
    {
        mfilt_dynpsol_eval(dyn, psol->mvalDMbuff, psol->DMtstep, NBmode, psol->mvalDMOL);

        /* Hybrid fallback for uncalibrated high-order modes (mi >= n_dyn) */
        for (uint32_t mi = dyn->nmode; mi < NBmode; mi++)
        {
            psol->mvalDMOL[mi] = latfrac * dm_b0[mi] + w_b1 * dm_b1[mi];
        }
        if (c_ramp != 0.0f)
        {
            for (uint32_t mi = 0; mi < NBmode; mi++)
            {
                psol->mvalDMOL[mi] += c_ramp * (dmv_b0[mi] - dmv_b1[mi]);
            }
        }
        for (uint32_t mi = 0; mi < NBmode; mi++)
        {
            float rg   = mfilt_clamp_recgain(recg, mi, cfg->rg_floor);
            ol_out[mi] = ((cfg->psol_WFSfact * mwfsf[mi]) / rg) * wfs_in[mi] - psol->mvalDMOL[mi];
        }
    }
    else
    {
        for (uint32_t mi = 0; mi < NBmode; mi++)
        {
            float tmpmDMval =
                latfrac * dm_b0[mi] + w_b1 * dm_b1[mi] + c_ramp * (dmv_b0[mi] - dmv_b1[mi]);
            psol->mvalDMOL[mi] = tmpmDMval;
            float rg           = mfilt_clamp_recgain(recg, mi, cfg->rg_floor);
            ol_out[mi]         = ((cfg->psol_WFSfact * mwfsf[mi]) / rg) * wfs_in[mi] - tmpmDMval;
        }
    }
}

void mfilt_psol_push_dm(MFILT_PSOL_STATE *psol,
                        uint32_t          NBmode,
                        const float      *mvaloutapply,
                        const float      *mvalvelapply,
                        int               next_tstep)
{
    memcpy(&psol->mvalDMbuff[(size_t) psol->DMtstep * NBmode], mvaloutapply,
           sizeof(float) * NBmode);
    memcpy(&psol->mvalDMvelbuff[(size_t) psol->DMtstep * NBmode], mvalvelapply,
           sizeof(float) * NBmode);
    psol->DMtstep   = next_tstep;
    psol->have_prev = 1;
}
