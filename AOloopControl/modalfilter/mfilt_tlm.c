// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    mfilt_tlm.c
 * @brief   Offload loop, telemetry double-buffers, modal stats, autolim, & burst log (Layer-2)
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "mfilt_internal.h"

void mfilt_tlm_init(MFILT_TLM_STATE *tlm,
                    uint32_t         NBmode,
                    uint64_t         loop_idx,
                    uint32_t         tbuffsize_param)
{
    char name[STRINGMAXLEN_STREAMNAME];

    /* Offload */
    WRITE_IMAGENAME(name, "aol%lu_offloadmgain", loop_idx);
    tlm->imgoffloadmgain = stream_connect_create_2Df32(name, NBmode, 1);
    WRITE_IMAGENAME(name, "aol%lu_offloadmgainfact", loop_idx);
    tlm->imgoffloadmgainfact = stream_connect_create_2Df32(name, NBmode, 1);
    mfilt_init_ones_if_all_zero(tlm->imgoffloadmgainfact, NBmode);

    WRITE_IMAGENAME(name, "aol%lu_offloadmmult", loop_idx);
    tlm->imgoffloadmmult = stream_connect_create_2Df32(name, NBmode, 1);
    WRITE_IMAGENAME(name, "aol%lu_offloadmmultfact", loop_idx);
    tlm->imgoffloadmmultfact = stream_connect_create_2Df32(name, NBmode, 1);
    mfilt_init_ones_if_all_zero(tlm->imgoffloadmmultfact, NBmode);

    WRITE_IMAGENAME(name, "aol%lu_offloadmlimit", loop_idx);
    tlm->imgoffloadmlimit = stream_connect_create_2Df32(name, NBmode, 1);
    WRITE_IMAGENAME(name, "aol%lu_offloadmlimitfact", loop_idx);
    tlm->imgoffloadmlimitfact = stream_connect_create_2Df32(name, NBmode, 1);
    mfilt_init_ones_if_all_zero(tlm->imgoffloadmlimitfact, NBmode);

    WRITE_IMAGENAME(name, "aol%lu_mvaloffloadDM", loop_idx);
    tlm->imgmvaloffloadDM = stream_connect_create_2Df32(name, NBmode, 1);

    /* Running Stats */
    tlm->mvalDMave      = (double *) calloc(NBmode, sizeof(double));
    tlm->mvalDMrms      = (double *) calloc(NBmode, sizeof(double));
    tlm->mvalWFSave     = (double *) calloc(NBmode, sizeof(double));
    tlm->mvalWFSrms     = (double *) calloc(NBmode, sizeof(double));
    tlm->mvalOLave      = (double *) calloc(NBmode, sizeof(double));
    tlm->mvalOLrms      = (double *) calloc(NBmode, sizeof(double));
    tlm->mvalPFresave   = (double *) calloc(NBmode, sizeof(double));
    tlm->mvalPFresrms   = (double *) calloc(NBmode, sizeof(double));
    tlm->autolimDMsigma = (double *) calloc(NBmode, sizeof(double));

    WRITE_IMAGENAME(name, "aol%lu_mvalDMave", loop_idx);
    tlm->imgmvalDMave = stream_connect_create_2Df32(name, NBmode, 1);
    WRITE_IMAGENAME(name, "aol%lu_mvalDMrms", loop_idx);
    tlm->imgmvalDMrms = stream_connect_create_2Df32(name, NBmode, 1);
    WRITE_IMAGENAME(name, "aol%lu_mvalWFSave", loop_idx);
    tlm->imgmvalWFSave = stream_connect_create_2Df32(name, NBmode, 1);
    WRITE_IMAGENAME(name, "aol%lu_mvalWFSrms", loop_idx);
    tlm->imgmvalWFSrms = stream_connect_create_2Df32(name, NBmode, 1);
    WRITE_IMAGENAME(name, "aol%lu_mvalOLave", loop_idx);
    tlm->imgmvalOLave = stream_connect_create_2Df32(name, NBmode, 1);
    WRITE_IMAGENAME(name, "aol%lu_mvalOLrms", loop_idx);
    tlm->imgmvalOLrms = stream_connect_create_2Df32(name, NBmode, 1);
    WRITE_IMAGENAME(name, "aol%lu_mvalPFresave", loop_idx);
    tlm->imgmvalPFresave = stream_connect_create_2Df32(name, NBmode, 1);
    WRITE_IMAGENAME(name, "aol%lu_mvalPFresrms", loop_idx);
    tlm->imgmvalPFresrms = stream_connect_create_2Df32(name, NBmode, 1);

    /* Telemetry Double Buffers */
    uint32_t tbsize       = (tbuffsize_param > 0u) ? tbuffsize_param : 512u;
    tlm->tbuff_alloc_size = tbsize;
    WRITE_IMAGENAME(name, "aol%lu_modevalDM_buff", loop_idx);
    tlm->imgtbuff_mvalDM = stream_connect_create_3Df32(name, NBmode, tbsize, 2);
    WRITE_IMAGENAME(name, "aol%lu_modevalWFS_buff", loop_idx);
    tlm->imgtbuff_mvalWFS = stream_connect_create_3Df32(name, NBmode, tbsize, 2);
    WRITE_IMAGENAME(name, "aol%lu_modevalOL_buff", loop_idx);
    tlm->imgtbuff_mvalOL = stream_connect_create_3Df32(name, NBmode, tbsize, 2);
    WRITE_IMAGENAME(name, "aol%lu_modevalPFres_buff", loop_idx);
    tlm->imgtbuff_mvalPFres = stream_connect_create_3Df32(name, NBmode, tbsize, 2);
    WRITE_IMAGENAME(name, "aol%lu_modevalprobe_buff", loop_idx);
    tlm->imgtbuff_mvalprobe = stream_connect_create_3Df32(name, NBmode, tbsize, 2);
}

void mfilt_tlm_free(MFILT_TLM_STATE *tlm)
{
    if (tlm == NULL)
    {
        return;
    }
    if (tlm->fprec != NULL)
    {
        fclose(tlm->fprec);
        tlm->fprec = NULL;
    }
    free(tlm->mvalDMave);
    free(tlm->mvalDMrms);
    free(tlm->mvalWFSave);
    free(tlm->mvalWFSrms);
    free(tlm->mvalOLave);
    free(tlm->mvalOLrms);
    free(tlm->mvalPFresave);
    free(tlm->mvalPFresrms);
    free(tlm->autolimDMsigma);
    tlm->mvalDMave      = NULL;
    tlm->mvalDMrms      = NULL;
    tlm->mvalWFSave     = NULL;
    tlm->mvalWFSrms     = NULL;
    tlm->mvalOLave      = NULL;
    tlm->mvalOLrms      = NULL;
    tlm->mvalPFresave   = NULL;
    tlm->mvalPFresrms   = NULL;
    tlm->autolimDMsigma = NULL;
}

void mfilt_tlm_offload_step(PROCESSINFO     *processinfo,
                            MFILT_TLM_STATE *tlm,
                            uint32_t         NBmode,
                            float            offload_gain,
                            float            offload_mult,
                            float            offload_limit,
                            const float     *dm_out)
{
    mfilt_update_scaled(processinfo, &tlm->imgoffloadmgain, &tlm->imgoffloadmgainfact, offload_gain,
                        &tlm->offload_valold[0], &tlm->offload_cntold[0], NBmode);
    mfilt_update_scaled(processinfo, &tlm->imgoffloadmmult, &tlm->imgoffloadmmultfact, offload_mult,
                        &tlm->offload_valold[1], &tlm->offload_cntold[1], NBmode);
    mfilt_update_scaled(processinfo, &tlm->imgoffloadmlimit, &tlm->imgoffloadmlimitfact,
                        offload_limit, &tlm->offload_valold[2], &tlm->offload_cntold[2], NBmode);

    for (uint32_t mi = 0; mi < NBmode; mi++)
    {
        float val = tlm->imgmvaloffloadDM.im->array.F[mi];
        val += tlm->imgoffloadmgain.im->array.F[mi] * dm_out[mi];
        val *= tlm->imgoffloadmmult.im->array.F[mi];
        float limit = tlm->imgoffloadmlimit.im->array.F[mi];
        if (val > limit) val = limit;
        else if (val < -limit) val = -limit;
        tlm->imgmvaloffloadDM.im->array.F[mi] = val;
    }
    processinfo_update_output_stream(processinfo, tlm->imgmvaloffloadDM.im, NULL);
}

void mfilt_tlm_buff_and_stats_step(PROCESSINFO *processinfo,
                                   MFILT_STATE *state,
                                   const float *wfs_in,
                                   int          aux_enable,
                                   float        aux_fact,
                                   int          autolim_enable,
                                   float        autolim_probegain,
                                   float        autolim_sigmafact,
                                   float        looplimit)
{
    MFILT_TLM_STATE *tlm    = &state->tlm;
    const uint32_t   NBmode = state->NBmode;
    if (tlm->tbuff_alloc_size == 0u)
    {
        return;
    }

    const uint32_t        eff_tb = tlm->tbuff_alloc_size;
    const size_t          kkoff  = ((size_t) tlm->tbuffslice * eff_tb + tlm->tbuffindex) * NBmode;
    const float *restrict ol_cur = state->psol.imgOLmval.im->array.F;
    const float *restrict aux    = state->imgauxmDM.im->array.F;

    memcpy(&tlm->imgtbuff_mvalWFS.im->array.F[kkoff], wfs_in, sizeof(float) * NBmode);
    memcpy(&tlm->imgtbuff_mvalOL.im->array.F[kkoff], ol_cur, sizeof(float) * NBmode);
    for (uint32_t mi = 0; mi < NBmode; mi++)
    {
        tlm->imgtbuff_mvalPFres.im->array.F[kkoff + mi] = (float) state->pf.mvalPFres[mi];
    }
    memcpy(&tlm->imgtbuff_mvalprobe.im->array.F[kkoff], state->calib.ogprobecmd,
           sizeof(float) * NBmode);

    if (aux_enable == 1)
    {
        for (uint32_t mi = 0; mi < NBmode; mi++)
        {
            tlm->imgtbuff_mvalDM.im->array.F[kkoff + mi] = state->mvalout[mi] - aux_fact * aux[mi];
        }
    }
    else
    {
        memcpy(&tlm->imgtbuff_mvalDM.im->array.F[kkoff], state->mvalout, sizeof(float) * NBmode);
    }

    for (uint32_t mi = 0; mi < NBmode; mi++)
    {
        double dv = (double) state->mvalout[mi];
        double wv = (double) wfs_in[mi];
        double ov = (double) ol_cur[mi];
        double pv = state->pf.mvalPFres[mi];
        tlm->mvalDMave[mi]    += dv;
        tlm->mvalDMrms[mi]    += dv * dv;
        tlm->mvalWFSave[mi]   += wv;
        tlm->mvalWFSrms[mi]   += wv * wv;
        tlm->mvalOLave[mi]    += ov;
        tlm->mvalOLrms[mi]    += ov * ov;
        tlm->mvalPFresave[mi] += pv;
        tlm->mvalPFresrms[mi] += pv * pv;
    }
    tlm->stats_accum_cnt++;
    tlm->tbuffindex++;

    if (tlm->tbuffindex < eff_tb)
    {
        return;
    }

    int done_slice  = tlm->tbuffslice;
    tlm->tbuffindex = 0u;
    tlm->tbuffslice = 1 - done_slice;

    tlm->imgtbuff_mvalDM.md[0].cnt1    = (uint64_t) done_slice;
    tlm->imgtbuff_mvalprobe.md[0].cnt1 = (uint64_t) done_slice;
    tlm->imgtbuff_mvalWFS.md[0].cnt1   = (uint64_t) done_slice;
    tlm->imgtbuff_mvalPFres.md[0].cnt1 = (uint64_t) done_slice;
    tlm->imgtbuff_mvalOL.md[0].cnt1    = (uint64_t) done_slice;
    processinfo_update_output_stream(processinfo, tlm->imgtbuff_mvalDM.im, NULL);
    processinfo_update_output_stream(processinfo, tlm->imgtbuff_mvalprobe.im, NULL);
    processinfo_update_output_stream(processinfo, tlm->imgtbuff_mvalWFS.im, NULL);
    processinfo_update_output_stream(processinfo, tlm->imgtbuff_mvalPFres.im, NULL);
    processinfo_update_output_stream(processinfo, tlm->imgtbuff_mvalOL.im, NULL);

    double inv_n = (tlm->stats_accum_cnt > 0u) ? (1.0 / (double) tlm->stats_accum_cnt) : 1.0;
    double inv_l =
        (state->modal_limit_counter > 0) ? (1.0 / (double) state->modal_limit_counter) : 1.0;

    for (uint32_t mi = 0; mi < NBmode; mi++)
    {
        state->imgmlimitcntfrac.im->array.F[mi] =
            (float) ((double) state->mlimitcntarray[mi] * inv_l);
        state->mlimitcntarray[mi] = 0;

        tlm->imgmvalDMave.im->array.F[mi]    = (float) (tlm->mvalDMave[mi] * inv_n);
        tlm->imgmvalDMrms.im->array.F[mi]    = (float) sqrt(tlm->mvalDMrms[mi] * inv_n);
        tlm->imgmvalWFSave.im->array.F[mi]   = (float) (tlm->mvalWFSave[mi] * inv_n);
        tlm->imgmvalWFSrms.im->array.F[mi]   = (float) sqrt(tlm->mvalWFSrms[mi] * inv_n);
        tlm->imgmvalOLave.im->array.F[mi]    = (float) (tlm->mvalOLave[mi] * inv_n);
        tlm->imgmvalOLrms.im->array.F[mi]    = (float) sqrt(tlm->mvalOLrms[mi] * inv_n);
        tlm->imgmvalPFresave.im->array.F[mi] = (float) (tlm->mvalPFresave[mi] * inv_n);
        tlm->imgmvalPFresrms.im->array.F[mi] = (float) sqrt(tlm->mvalPFresrms[mi] * inv_n);

        tlm->mvalDMave[mi]    = 0.0;
        tlm->mvalDMrms[mi]    = 0.0;
        tlm->mvalWFSave[mi]   = 0.0;
        tlm->mvalWFSrms[mi]   = 0.0;
        tlm->mvalOLave[mi]    = 0.0;
        tlm->mvalOLrms[mi]    = 0.0;
        tlm->mvalPFresave[mi] = 0.0;
        tlm->mvalPFresrms[mi] = 0.0;
    }
    state->modal_limit_counter = 0;
    tlm->stats_accum_cnt       = 0u;

    processinfo_update_output_stream(processinfo, state->imgmlimitcntfrac.im, NULL);
    processinfo_update_output_stream(processinfo, tlm->imgmvalDMave.im, NULL);
    processinfo_update_output_stream(processinfo, tlm->imgmvalDMrms.im, NULL);
    processinfo_update_output_stream(processinfo, tlm->imgmvalWFSave.im, NULL);
    processinfo_update_output_stream(processinfo, tlm->imgmvalWFSrms.im, NULL);
    processinfo_update_output_stream(processinfo, tlm->imgmvalOLave.im, NULL);
    processinfo_update_output_stream(processinfo, tlm->imgmvalOLrms.im, NULL);
    processinfo_update_output_stream(processinfo, tlm->imgmvalPFresave.im, NULL);
    processinfo_update_output_stream(processinfo, tlm->imgmvalPFresrms.im, NULL);

    if (autolim_enable == 1 && looplimit > 1.0e-9f)
    {
        for (uint32_t mi = 0; mi < NBmode; mi++)
        {
            double dm_rms_i        = (double) tlm->imgmvalDMrms.im->array.F[mi];
            tlm->autolimDMsigma[mi] = (1.0 - (double) autolim_probegain) * tlm->autolimDMsigma[mi] +
                                      (double) autolim_probegain * dm_rms_i;
            float cliplim                        = autolim_sigmafact * (float) tlm->autolimDMsigma[mi];
            state->imgmlimitfact.im->array.F[mi] = cliplim / looplimit;
        }
        ImageStreamIO_UpdateIm(state->imgmlimitfact.im);
    }
}

void mfilt_tlm_recburst_step(MFILT_TLM_STATE *tlm,
                             uint32_t         NBmode,
                             int64_t         *recburst_io,
                             uint32_t         recburst_mode,
                             uint32_t         recburst_nbsample,
                             const float     *wfs_in,
                             const float     *dm_out,
                             const float     *ol_out,
                             const float     *pf_out)
{
    if (*recburst_io != 1)
    {
        tlm->recburstsample = 0u;
        return;
    }

    uint32_t rmode = (recburst_mode < NBmode) ? recburst_mode : 0u;
    if (tlm->recburstsample == 0u)
    {
        char recfname[STRINGMAXLEN_FILENAME];
        WRITE_FILENAME(recfname, "mfilt.rec.m%u.log", rmode);
        tlm->fprec = fopen(recfname, "w");
        if (tlm->fprec != NULL)
        {
            fprintf(tlm->fprec, "# 1:step 2:WFS 3:DM 4:OL 5:PF\n");
        }
    }
    if (tlm->fprec != NULL)
    {
        fprintf(tlm->fprec, "%05lu  %+8.6f  %+8.6f  %+8.6f  %+8.6f\n",
                (unsigned long) tlm->recburstsample, wfs_in[rmode], dm_out[rmode], ol_out[rmode],
                pf_out[rmode]);
    }
    tlm->recburstsample++;
    if (tlm->recburstsample >= (uint64_t) recburst_nbsample)
    {
        tlm->recburstsample = 0u;
        *recburst_io        = 0;
        if (tlm->fprec != NULL)
        {
            fclose(tlm->fprec);
            tlm->fprec = NULL;
        }
    }
}
