// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    mfilt_util.c
 * @brief   Shared SHM/stream helpers, core lifecycle, zeroing, & GML refresh for modalfilter
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "mfilt_internal.h"

void mfilt_init_ones_if_all_zero(IMGID img, uint32_t n)
{
    int any_nonzero = 0;
    for (uint32_t i = 0; i < n; i++)
    {
        if (fabsf(img.im->array.F[i]) > 1.0e-20f)
        {
            any_nonzero = 1;
            break;
        }
    }
    if (!any_nonzero)
    {
        for (uint32_t i = 0; i < n; i++)
        {
            img.im->array.F[i] = 1.0f;
        }
        ImageStreamIO_UpdateIm(img.im);
    }
}

int mfilt_try_attach_shm(const char *sname, IMGID *out, IMAGE *imgarr, long nimg)
{
    if (sname == NULL || sname[0] == '\0') return 0;
    const char *shmdir = getenv("MILK_SHM_DIR");
    if (shmdir == NULL || shmdir[0] == '\0') shmdir = "/milk/shm";
    char sm_path[512];
    snprintf(sm_path, sizeof(sm_path), "%s/%s.im.shm", shmdir, sname);
    if (access(sm_path, R_OK) != 0) return 0;
    if (read_sharedmem_image(sname, imgarr, nimg) == -1) return 0;
    *out = imgid_make_from_name(sname);
    resolveIMGID(out, ERRMODE_NULL, imgarr, nimg);
    return (out->ID != -1) ? 1 : 0;
}

void mfilt_update_scaled(PROCESSINFO *processinfo,
                         IMGID       *out,
                         IMGID       *fact,
                         float        val,
                         float       *valold,
                         uint64_t    *cntold,
                         uint32_t     NBmode)
{
    uint64_t cnt = fact->md->cnt0;
    if (val == *valold && cnt == *cntold)
    {
        return;
    }
    *valold = val;
    *cntold = cnt;
    for (uint32_t mi = 0; mi < NBmode; mi++)
    {
        out->im->array.F[mi] = fact->im->array.F[mi] * val;
    }
    processinfo_update_output_stream(processinfo, out->im, NULL);
}

void mfilt_emit_dm_output(PROCESSINFO *processinfo,
                          MFILT_STATE *state,
                          IMAGE       *imgout,
                          int          pf_mr_enable,
                          int          pf_mr_pacer_out,
                          int          has_vel)
{
    const uint32_t NBmode = state->NBmode;
    if (!has_vel)
    {
        memset(state->mvalvelapply, 0, sizeof(float) * NBmode);
    }
    if (pf_mr_enable == 1)
    {
        state->pf.imgDMtraj.md[0].write = 1;
        memcpy(state->pf.imgDMtraj.im->array.F, state->mvaloutapply, sizeof(float) * NBmode);
        if (has_vel)
        {
            memcpy(&state->pf.imgDMtraj.im->array.F[NBmode], state->mvalvelapply,
                   sizeof(float) * NBmode);
        }
        else
        {
            memset(&state->pf.imgDMtraj.im->array.F[NBmode], 0, sizeof(float) * NBmode);
        }
        processinfo_update_output_stream(processinfo, state->pf.imgDMtraj.im, NULL);
    }
    if (!(pf_mr_enable == 1 && pf_mr_pacer_out == 1))
    {
        imgout->md[0].write = 1;
        memcpy(imgout->array.F, state->mvaloutapply, sizeof(float) * NBmode);
        processinfo_update_output_stream(processinfo, imgout, NULL);
    }
}

MFILT_STATE *mfilt_core_init(uint32_t              NBmode,
                             const MFILT_INIT_CFG *cfg,
                             const char           *fpsname,
                             IMAGE                *imgarr,
                             long                  nimg)
{
    MFILT_STATE *state = (MFILT_STATE *) calloc(1, sizeof(MFILT_STATE));
    state->NBmode      = NBmode;

    state->mvalDMc      = (float *) calloc(NBmode, sizeof(float));
    state->mvalout      = (float *) calloc(NBmode, sizeof(float));
    state->mvaloutapply = (float *) calloc(NBmode, sizeof(float));
    state->mvalvelapply = (float *) calloc(NBmode, sizeof(float));

    char           name[STRINGMAXLEN_STREAMNAME];
    const uint64_t idx = cfg->loop_idx;

    /* Core Gain / Mult / Limit / Zeropoint / AuxDM / External DMf / RecGain */
    WRITE_IMAGENAME(name, "aol%lu_mgain", idx);
    state->imgmgain = stream_connect_create_2Df32(name, NBmode, 1);
    WRITE_IMAGENAME(name, "aol%lu_mgainfact", idx);
    state->imgmgainfact = stream_connect_create_2Df32(name, NBmode, 1);
    mfilt_init_ones_if_all_zero(state->imgmgainfact, NBmode);

    WRITE_IMAGENAME(name, "aol%lu_mmult", idx);
    state->imgmmult = stream_connect_create_2Df32(name, NBmode, 1);
    WRITE_IMAGENAME(name, "aol%lu_mmultfact", idx);
    state->imgmmultfact = stream_connect_create_2Df32(name, NBmode, 1);
    mfilt_init_ones_if_all_zero(state->imgmmultfact, NBmode);

    WRITE_IMAGENAME(name, "aol%lu_mzeropoint", idx);
    state->imgmzeropoint = stream_connect_create_2Df32(name, NBmode, 1);

    WRITE_IMAGENAME(name, "aol%lu_mlimit", idx);
    state->imgmlimit = stream_connect_create_2Df32(name, NBmode, 1);
    WRITE_IMAGENAME(name, "aol%lu_mlimitfact", idx);
    state->imgmlimitfact = stream_connect_create_2Df32(name, NBmode, 1);
    mfilt_init_ones_if_all_zero(state->imgmlimitfact, NBmode);

    WRITE_IMAGENAME(name, "aol%lu_modevalauxDM", idx);
    state->imgauxmDM = stream_connect_create_2Df32(name, NBmode, 1);

    WRITE_IMAGENAME(name, "aol%lu_modevalDMf", idx);
    state->imgmodevalDMf        = stream_connect_create_2Df32(name, NBmode, 1);
    state->imgmodevalDMfcnt0old = state->imgmodevalDMf.md[0].cnt0;

    state->mlimitcntarray = (long *) calloc(NBmode, sizeof(long));
    WRITE_IMAGENAME(name, "aol%lu_mlimitcntfrac", idx);
    state->imgmlimitcntfrac = stream_connect_create_2Df32(name, NBmode, 1);

    state->imgrecgain.ID     = -1;
    state->recgain_probe_cnt = 0;
    if (cfg->inrecgain != NULL && cfg->inrecgain[0] != '\0')
    {
        snprintf(state->recgain_name, sizeof(state->recgain_name), "%s", cfg->inrecgain);
    }
    else
    {
        WRITE_IMAGENAME(state->recgain_name, "aol%lu_wfsRecGain", idx);
    }
    if (cfg->use_recgain == 1)
    {
        (void) mfilt_try_attach_shm(state->recgain_name, &state->imgrecgain, imgarr, nimg);
    }

    state->prev_loopgain  = -1.0f;
    state->prev_loopmult  = -1.0f;
    state->prev_looplimit = -1.0f;

    /* Layer-1 real-time control add-ons */
    mfilt_psol_init(&state->psol, NBmode, idx);
    mfilt_pf_init(&state->pf, NBmode, idx);
    mfilt_cmodes_init(&state->cmodes, NBmode, idx, cfg->cmodes_nbmode);
    mfilt_fgate_init(&state->fgate, NBmode, idx, cfg->fgate_infishdiag, cfg->fgate_infishblk);

    const MFILT_DMCLIP_CFG dc_cfg = {
        .dmstream  = cfg->dmclip_dmstream,
        .actstream = cfg->dmclip_actstream,
        .defstream = cfg->dmclip_defstream,
        .cmstream  = cfg->dmclip_cmstream,
    };
    mfilt_dmclip_init(&state->dmclip, &dc_cfg, NBmode, idx, fpsname, imgarr, nimg);

    /* Layer-2 calibration & telemetry add-ons */
    mfilt_calib_init(&state->calib, NBmode, idx, cfg->ogprobe_seed, cfg->selfrm_zsize);
    mfilt_tlm_init(&state->tlm, NBmode, idx, cfg->tbuffsize);

    return state;
}

void mfilt_core_cleanup(MFILT_STATE *state)
{
    if (!state)
    {
        return;
    }
    mfilt_tlm_free(&state->tlm);
    mfilt_calib_free(&state->calib);
    mfilt_fgate_free(&state->fgate);
    mfilt_cmodes_free(&state->cmodes);
    mfilt_dmclip_free(&state->dmclip);
    mfilt_pf_free(&state->pf);
    mfilt_dynpsol_free(&state->dynpsol);
    mfilt_psol_free(&state->psol);

    free(state->mvalDMc);
    free(state->mvalout);
    free(state->mvaloutapply);
    free(state->mvalvelapply);
    free(state->mlimitcntarray);
    free(state);
}

void mfilt_core_zero(PROCESSINFO *processinfo, IMAGE *imgout, MFILT_STATE *state)
{
    const uint32_t NBmode = state->NBmode;
    memset(state->mvalDMc, 0, sizeof(float) * NBmode);
    memset(state->mvalout, 0, sizeof(float) * NBmode);
    memset(state->mvaloutapply, 0, sizeof(float) * NBmode);
    memset(state->mvalvelapply, 0, sizeof(float) * NBmode);

    mfilt_psol_reset(&state->psol, NBmode);
    mfilt_pf_reset(&state->pf, NBmode);
    mfilt_calib_reset(&state->calib, NBmode);
    mfilt_cmodes_reset(&state->cmodes);
    mfilt_fgate_reset(&state->fgate);

    imgout->md[0].write = 1;
    memset(imgout->array.F, 0, sizeof(float) * NBmode);
    processinfo_update_output_stream(processinfo, imgout, NULL);
}

void mfilt_refresh_gml(MFILT_STATE *state,
                       uint32_t     NBmode,
                       float        loopgain,
                       float        loopmult,
                       float        looplimit)
{
    if (loopgain == state->prev_loopgain && loopmult == state->prev_loopmult &&
        looplimit == state->prev_looplimit &&
        state->imgmgainfact.md[0].cnt0 == state->prev_mgf_cnt0 &&
        state->imgmmultfact.md[0].cnt0 == state->prev_mmf_cnt0 &&
        state->imgmlimitfact.md[0].cnt0 == state->prev_mlf_cnt0)
    {
        return;
    }

    state->prev_loopgain  = loopgain;
    state->prev_loopmult  = loopmult;
    state->prev_looplimit = looplimit;
    state->prev_mgf_cnt0  = state->imgmgainfact.md[0].cnt0;
    state->prev_mmf_cnt0  = state->imgmmultfact.md[0].cnt0;
    state->prev_mlf_cnt0  = state->imgmlimitfact.md[0].cnt0;

    for (uint32_t mi = 0; mi < NBmode; mi++)
    {
        float mg_v = state->imgmgainfact.im->array.F[mi] * loopgain;
        float mm_v = state->imgmmultfact.im->array.F[mi] * loopmult;
        if (!isfinite(mg_v) || mg_v < 0.0f) mg_v = 0.0f;
        else if (mg_v > 2.0f) mg_v = 2.0f;
        if (!isfinite(mm_v) || mm_v < 0.0f) mm_v = 0.0f;
        else if (mm_v > 1.0f) mm_v = 1.0f;

        state->imgmgain.im->array.F[mi]  = mg_v;
        state->imgmmult.im->array.F[mi]  = mm_v;
        state->imgmlimit.im->array.F[mi] = state->imgmlimitfact.im->array.F[mi] * looplimit;
    }
    ImageStreamIO_UpdateIm(state->imgmgain.im);
    ImageStreamIO_UpdateIm(state->imgmmult.im);
    ImageStreamIO_UpdateIm(state->imgmlimit.im);
}
