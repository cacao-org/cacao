// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    mfilt_pf.c
 * @brief   Predictive Filter (PF) mixing, bumpless transfer, & residual Layer-1 add-on for mfilt
 */

#include <errno.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "mfilt_internal.h"

void mfilt_pf_init(MFILT_PF_STATE *pf, uint32_t NBmode, uint64_t loop_idx)
{
    char name[STRINGMAXLEN_STREAMNAME];

    WRITE_IMAGENAME(name, "aol%lu_modevalPF_vel", loop_idx);
    pf->imgmvalPFvel = stream_connect_create_2Df32(name, NBmode, 1);

    WRITE_IMAGENAME(name, "aol%lu_modevalDM_traj", loop_idx);
    pf->imgDMtraj = stream_connect_create_2Df32(name, NBmode, 2);

    WRITE_IMAGENAME(name, "aol%lu_modevalPF", loop_idx);
    pf->imgmvalPF   = stream_connect_create_2Df32(name, NBmode, 1);
    pf->semindex_PF = ImageStreamIO_getsemwaitindex(pf->imgmvalPF.im, -1);

    WRITE_IMAGENAME(name, "aol%lu_outPFstat", loop_idx);
    pf->imgoutPFstat = stream_connect_create_2Df32(name, NBmode, 1);

    WRITE_IMAGENAME(name, "aol%lu_mPFmixfact", loop_idx);
    pf->imgmPFmixfact = stream_connect_create_2Df32(name, NBmode, 1);
    mfilt_init_ones_if_all_zero(pf->imgmPFmixfact, NBmode);

    WRITE_IMAGENAME(name, "aol%lu_mPFmix", loop_idx);
    pf->imgmPFmix = stream_connect_create_2Df32(name, NBmode, 1);

    WRITE_IMAGENAME(name, "aol%lu_modevalPF_cbuff", loop_idx);
    pf->imgcbuff_mvalPF = stream_connect_create_2Df32(name, MFILT_PFCBUFF_SIZE, NBmode);

    pf->mvalPFres     = (double *) calloc(NBmode, sizeof(double));
    pf->mvalPFold     = (double *) calloc(NBmode, sizeof(double));
    pf->pf_prev_mixf  = (float *) calloc(NBmode, sizeof(float));
    pf->pf_prev_cmd   = (float *) calloc(NBmode, sizeof(float));
    pf->prev_pfmix    = -1.0f;
    pf->prev_mpf_cnt0 = 0;
    pf->PFcbuff_index = 0;
}

void mfilt_pf_reset(MFILT_PF_STATE *pf, uint32_t NBmode)
{
    memset(pf->pf_prev_mixf, 0, sizeof(float) * NBmode);
    memset(pf->pf_prev_cmd, 0, sizeof(float) * NBmode);
}

void mfilt_pf_free(MFILT_PF_STATE *pf)
{
    if (pf == NULL)
    {
        return;
    }
    free(pf->mvalPFres);
    free(pf->mvalPFold);
    free(pf->pf_prev_mixf);
    free(pf->pf_prev_cmd);
    pf->mvalPFres    = NULL;
    pf->mvalPFold    = NULL;
    pf->pf_prev_mixf = NULL;
    pf->pf_prev_cmd  = NULL;
}

void mfilt_pf_bumpless_disengage(MFILT_PF_STATE *pf,
                                 uint32_t        NBmode,
                                 const float    *ml,
                                 float          *mvalDMc)
{
    for (uint32_t mi = 0; mi < NBmode; mi++)
    {
        if (pf->pf_prev_mixf[mi] != 0.0f)
        {
            float dmc   = mvalDMc[mi] + pf->pf_prev_mixf[mi] * pf->pf_prev_cmd[mi];
            float limit = ml[mi];
            if (dmc > limit)
            {
                dmc = limit;
            }
            else if (dmc < -limit)
            {
                dmc = -limit;
            }
            mvalDMc[mi]          = dmc;
            pf->pf_prev_mixf[mi] = 0.0f;
            pf->pf_prev_cmd[mi]  = 0.0f;
        }
    }
}

uint64_t mfilt_pf_drain_sem(MFILT_PF_STATE *pf)
{
    uint64_t cnt0 = pf->imgmvalPF.md[0].cnt0;
    if (pf->semindex_PF >= 0)
    {
        while (ImageStreamIO_semtrywait(pf->imgmvalPF.im, pf->semindex_PF) == 0)
        {
        }
    }
    return cnt0;
}

void mfilt_pf_get_delayed_ptrs(const MFILT_PF_STATE *pf,
                               uint32_t              NBmode,
                               int                   latint,
                               const float         **pb0_out,
                               const float         **pb1_out)
{
    int pti1 = (int) pf->PFcbuff_index - latint;
    int pti0 = pti1 - 1;
    while (pti1 < 0) pti1 += MFILT_PFCBUFF_SIZE;
    while (pti0 < 0) pti0 += MFILT_PFCBUFF_SIZE;
    *pb0_out = &pf->imgcbuff_mvalPF.im->array.F[(size_t) pti0 * NBmode];
    *pb1_out = &pf->imgcbuff_mvalPF.im->array.F[(size_t) pti1 * NBmode];
}

void mfilt_pf_mix(MFILT_PF_STATE     *pf,
                  const MFILT_PF_CFG *cfg,
                  uint64_t            pf_cnt_before,
                  uint32_t            NBmode,
                  const float        *zpo,
                  const float        *mm,
                  const float        *ml,
                  const float        *aux,
                  const float        *mwfsf,
                  const float        *recg,
                  const float        *selfrm_poke,
                  const float        *og_probe,
                  int                 dmclip_active,
                  const float        *dmclip_aw,
                  int                 cm_notch_on,
                  uint32_t            cm_M,
                  const float        *cm_dm_notch,
                  float              *mvalDMc,
                  float              *mvalout,
                  float              *mvaloutapply,
                  float              *mvalvelapply,
                  long               *mlimitcntarray)
{
    if (cfg->nbblock > 0 && cfg->maxwaitus > 0)
    {
        struct timespec ts_dl;
        clock_gettime(CLOCK_REALTIME, &ts_dl);
        uint64_t add_ns  = (uint64_t) cfg->maxwaitus * 1000ULL;
        ts_dl.tv_sec    += (time_t) ((ts_dl.tv_nsec + add_ns) / 1000000000ULL);
        ts_dl.tv_nsec    = (long) ((ts_dl.tv_nsec + add_ns) % 1000000000ULL);
        uint64_t PFcntOK = pf_cnt_before + (uint64_t) cfg->nbblock;

        while (pf->imgmvalPF.md[0].cnt0 < PFcntOK)
        {
            if (pf->semindex_PF >= 0)
            {
                if (ImageStreamIO_semtimedwait(pf->imgmvalPF.im, pf->semindex_PF, &ts_dl) != 0)
                {
                    if (errno == EINTR)
                    {
                        continue;
                    }
                    break;
                }
            }
            else
            {
                struct timespec now;
                clock_gettime(CLOCK_REALTIME, &now);
                if (now.tv_sec > ts_dl.tv_sec ||
                    (now.tv_sec == ts_dl.tv_sec && now.tv_nsec >= ts_dl.tv_nsec))
                {
                    break;
                }
                usleep(5);
            }
        }
        if (pf->imgmvalPF.md[0].cnt0 < PFcntOK)
        {
            (*cfg->timeout_cnt_io)++;
        }
    }

    const float *restrict mval_pf     = pf->imgmvalPF.im->array.F;
    const float *restrict mval_pf_vel = pf->imgmvalPFvel.im->array.F;
    const float *restrict pf_stat     = pf->imgoutPFstat.im->array.F;
    const float *restrict mix_fact    = pf->imgmPFmixfact.im->array.F;
    float *restrict       mix_out     = pf->imgmPFmix.im->array.F;
    const int             mr_vel_on =
        (cfg->mr_enable == 1 && cfg->mr_substeps > 1u && pf->imgmvalPFvel.md[0].cnt0 > 0);

    for (uint32_t mi = 0; mi < NBmode; mi++)
    {
        float st = pf_stat[mi];
        if (st < 0.0f) st = 0.0f;
        else if (st > 1.0f) st = 1.0f;

        float mixf = cfg->mixcoeff * mix_fact[mi] * st;
        if (mixf < 0.0f) mixf = 0.0f;
        else if (mixf > 1.0f) mixf = 1.0f;

        mix_out[mi]      = mixf;
        mvalvelapply[mi] = 0.0f;

        if (!cfg->pf_parallel && mixf <= 0.0f)
        {
            continue;
        }

        float rg        = mfilt_clamp_recgain(recg, mi, cfg->rg_floor);
        float wfs_to_dm = (cfg->psol_WFSfact * mwfsf[mi]) / rg;
        float pf_val    = mval_pf[mi] + ((cm_notch_on && mi < cm_M) ? cm_dm_notch[mi] : 0.0f);
        float cmd_pf    = wfs_to_dm * zpo[mi] - pf_val;
        if (cfg->leak > 0.0f && mi >= cfg->leak_start)
        {
            float pf_mm = 1.0f - cfg->leak * (1.0f - mm[mi]);
            if (pf_mm < 0.0f) pf_mm = 0.0f;
            else if (pf_mm > 1.0f) pf_mm = 1.0f;
            cmd_pf *= pf_mm;
        }

        float limit   = ml[mi];
        float dmc_new = 0.0f;
        if (cfg->pf_parallel)
        {
            /* Parallel residual-integrator with bumpless transfer on mixf changes */
            float u_int = mvalDMc[mi];
            float d_mix = mixf - pf->pf_prev_mixf[mi];
            if (d_mix != 0.0f)
            {
                float ref_pf = (mixf > 0.0f) ? cmd_pf : pf->pf_prev_cmd[mi];
                u_int       -= d_mix * ref_pf;
            }
            dmc_new = u_int + mixf * cmd_pf;
            if (dmc_new > limit)
            {
                dmc_new = limit;
                mlimitcntarray[mi]++;
                u_int = dmc_new - mixf * cmd_pf;
            }
            else if (dmc_new < -limit)
            {
                dmc_new = -limit;
                mlimitcntarray[mi]++;
                u_int = dmc_new - mixf * cmd_pf;
            }
            if (u_int > limit) u_int = limit;
            else if (u_int < -limit) u_int = -limit;

            mvalDMc[mi]          = u_int;
            pf->pf_prev_mixf[mi] = mixf;
            pf->pf_prev_cmd[mi]  = (mixf > 0.0f) ? cmd_pf : 0.0f;
        }
        else
        {
            /* Legacy convex blend: u = mixf * cmd_pf + (1 - mixf) * dmc_int */
            if (dmclip_active)
            {
                cmd_pf += dmclip_aw[mi];
            }
            dmc_new = mixf * cmd_pf + (1.0f - mixf) * mvalDMc[mi];
            if (dmc_new > limit)
            {
                dmc_new = limit;
                mlimitcntarray[mi]++;
            }
            else if (dmc_new < -limit)
            {
                dmc_new = -limit;
                mlimitcntarray[mi]++;
            }
            mvalDMc[mi] = dmc_new;
        }

        mvalout[mi]      = (cfg->aux_enable == 1) ? (dmc_new + cfg->aux_fact * aux[mi]) : dmc_new;
        mvaloutapply[mi] = mvalout[mi] + selfrm_poke[mi] + og_probe[mi];

        if (mr_vel_on && mixf > 0.0f)
        {
            float vr   = -mixf * cfg->mr_velgain * mval_pf_vel[mi];
            float vlim = 0.5f * limit;
            if (vr > vlim) vr = vlim;
            else if (vr < -vlim) vr = -vlim;
            mvalvelapply[mi] = vr;
        }
    }
}

void mfilt_pf_update_residual(MFILT_PF_STATE         *pf,
                              const MFILT_PSOL_FRAME *pfr,
                              uint32_t                NBmode,
                              int                     use_pf,
                              float                   mixcoeff,
                              const float            *ol_out)
{
    if (use_pf)
    {
        if (mixcoeff != pf->prev_pfmix || pf->imgmPFmixfact.md[0].cnt0 != pf->prev_mpf_cnt0)
        {
            pf->prev_pfmix    = mixcoeff;
            pf->prev_mpf_cnt0 = pf->imgmPFmixfact.md[0].cnt0;
            ImageStreamIO_UpdateIm(pf->imgmPFmix.im);
        }
    }

    if (use_pf || pf->imgmvalPF.md[0].cnt0 > 0)
    {
        const float *restrict mval_pf = pf->imgmvalPF.im->array.F;
        memcpy(&pf->imgcbuff_mvalPF.im->array.F[(size_t) pf->PFcbuff_index * NBmode], mval_pf,
               sizeof(float) * NBmode);
        pf->PFcbuff_index = (pf->PFcbuff_index + 1u) % MFILT_PFCBUFF_SIZE;

        int ti1 = (int) pf->PFcbuff_index - 1 - pfr->latint;
        int ti0 = ti1 - 1;
        while (ti1 < 0) ti1 += MFILT_PFCBUFF_SIZE;
        while (ti0 < 0) ti0 += MFILT_PFCBUFF_SIZE;

        const float *restrict pf_b0 = &pf->imgcbuff_mvalPF.im->array.F[(size_t) ti0 * NBmode];
        const float *restrict pf_b1 = &pf->imgcbuff_mvalPF.im->array.F[(size_t) ti1 * NBmode];
        for (uint32_t mi = 0; mi < NBmode; mi++)
        {
            double pfold     = (double) (pfr->latfrac * pf_b0[mi] + pfr->w_b1 * pf_b1[mi]);
            pf->mvalPFold[mi] = pfold;
            pf->mvalPFres[mi] = (double) ol_out[mi] - pfold;
        }
    }
    else
    {
        for (uint32_t mi = 0; mi < NBmode; mi++)
        {
            pf->mvalPFold[mi] = 0.0;
            pf->mvalPFres[mi] = (double) ol_out[mi];
        }
    }
}
