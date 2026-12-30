// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    mfilt_calib.c
 * @brief   Calibration & identification probes (ogprobe, testOL, selfRM) Layer-2 add-on for mfilt
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "COREMOD_iofits/COREMOD_iofits.h"
#include "mfilt_internal.h"

void mfilt_calib_init(MFILT_CALIB_STATE *cal,
                      uint32_t           NBmode,
                      uint64_t           loop_idx,
                      uint64_t           ogprobe_seed,
                      uint32_t           selfrm_zsize)
{
    char name[STRINGMAXLEN_STREAMNAME];

    /* Online optical-gain probe weights & state */
    WRITE_IMAGENAME(name, "aol%lu_mogprobe_w", loop_idx);
    cal->imgmogprobew = stream_connect_create_2Df32(name, NBmode, 1);
    mfilt_init_ones_if_all_zero(cal->imgmogprobew, NBmode);
    cal->ogprobecmd  = (float *) calloc(NBmode, sizeof(float));
    cal->ogprobe_rng = (ogprobe_seed != 0ULL) ? ogprobe_seed : 0x506F6B654F47ULL;

    /* SelfRM */
    uint32_t srmzsize = (selfrm_zsize > 0u) ? selfrm_zsize : 20u;
    WRITE_IMAGENAME(name, "aol%lu_mfiltselfRM", loop_idx);
    cal->imgselfRM      = stream_connect_create_3Df32(name, NBmode, NBmode, srmzsize);
    cal->selfRMpokecmd  = (float *) calloc(NBmode, sizeof(float));
    cal->selfRMpokesign = 1.0f;
}

void mfilt_calib_reset(MFILT_CALIB_STATE *cal, uint32_t NBmode)
{
    memset(cal->ogprobecmd, 0, sizeof(float) * NBmode);
    cal->ogprobe_hold_cnt = 0u;
}

void mfilt_calib_free(MFILT_CALIB_STATE *cal)
{
    if (cal == NULL)
    {
        return;
    }
    free(cal->ogprobecmd);
    free(cal->selfRMpokecmd);
    free(cal->psOL_probe);
    free(cal->psOL_wfs);
    free(cal->psOL_dm);
    cal->ogprobecmd    = NULL;
    cal->selfRMpokecmd = NULL;
    cal->psOL_probe    = NULL;
    cal->psOL_wfs      = NULL;
    cal->psOL_dm       = NULL;
    cal->psOL_cap      = 0u;
}

void mfilt_calib_prepare_probes(MFILT_CALIB_STATE     *cal,
                                const MFILT_CALIB_CFG *cfg,
                                uint32_t               NBmode)
{
    /* Optional testOL chirp probe (excluded from PSOL DM history) */
    cal->testOL_pokecmd     = 0.0f;
    cal->testOL_active_mode = (cfg->testol_mode < NBmode) ? cfg->testol_mode : 0u;
    if (*cfg->testol_enable_io == 1 && cfg->comp_ol == 1)
    {
        uint32_t nbspl = (cfg->testol_nbsample >= 64u) ? cfg->testol_nbsample : 400u;
        uint32_t cnt   = *cfg->testol_cnt_io;
        if (cnt == 0u && cal->psOL_cap < nbspl)
        {
            free(cal->psOL_probe);
            free(cal->psOL_wfs);
            free(cal->psOL_dm);
            cal->psOL_probe = (float *) calloc(nbspl, sizeof(float));
            cal->psOL_wfs   = (float *) calloc(nbspl, sizeof(float));
            cal->psOL_dm    = (float *) calloc(nbspl, sizeof(float));
            cal->psOL_cap   = nbspl;
        }
        float x             = (float) cnt / (float) nbspl;
        float freqfact      = 0.02f + 1.98f * x;
        cal->testOL_pokecmd = cfg->testol_ampl * sinf((float) cnt * 0.16f * freqfact);
    }

    /* Optional low-RMS orthogonal exogenous probe for online optical-gain ID */
    if (cfg->og_enable == 1)
    {
        uint32_t hold = (cfg->og_hold >= 1u) ? cfg->og_hold : 1u;
        if (cal->ogprobe_hold_cnt == 0u || !cal->ogprobe_was_on)
        {
            uint32_t eff_nb =
                (cfg->og_nbmode > 0u && cfg->og_nbmode < NBmode) ? cfg->og_nbmode : NBmode;
            uint32_t              start = (cfg->og_start < eff_nb) ? cfg->og_start : eff_nb;
            uint32_t              st    = (cfg->og_stride >= 1u) ? cfg->og_stride : 1u;
            const float *restrict pw    = cal->imgmogprobew.im->array.F;
            memset(cal->ogprobecmd, 0, sizeof(float) * NBmode);
            uint64_t rng = cal->ogprobe_rng;
            for (uint32_t mi = start; mi < eff_nb; mi += st)
            {
                float w = pw[mi];
                if (w == 0.0f)
                {
                    continue;
                }
                rng ^= rng >> 12;
                rng ^= rng << 25;
                rng ^= rng >> 27;
                float sgn          = ((rng * 0x2545F4914F6CDD1DULL) >> 63) ? 1.0f : -1.0f;
                cal->ogprobecmd[mi] = sgn * cfg->og_ampl * w;
            }
            cal->ogprobe_rng      = rng;
            cal->ogprobe_hold_cnt = hold;
        }
        cal->ogprobe_hold_cnt--;
        cal->ogprobe_was_on = 1;
    }
    else if (cal->ogprobe_was_on)
    {
        memset(cal->ogprobecmd, 0, sizeof(float) * NBmode);
        cal->ogprobe_hold_cnt = 0u;
        cal->ogprobe_was_on   = 0;
    }
}

static void solve_and_apply_testOL(PROCESSINFO           *processinfo,
                                   FPS                   *fps,
                                   MFILT_CALIB_STATE     *cal,
                                   const MFILT_CALIB_CFG *cfg,
                                   uint32_t               nbspl)
{
    float lat_curr = cfg->latencyhardwfr + *cfg->latencysoftwfr_io;
    if (lat_curr < 1.0f) lat_curr = 2.0f;
    float lat_min  = (lat_curr * 0.4f > 1.0f) ? (lat_curr * 0.4f) : 1.0f;
    float lat_max  = (lat_curr * 1.8f < 12.0f) ? (lat_curr * 1.8f) : 12.0f;
    float wfs_base = (*cfg->psol_wfsfact_io > 0.1f) ? *cfg->psol_wfsfact_io : 1.0f;
    float wfs_min  = 0.65f * wfs_base;
    float wfs_max  = 1.45f * wfs_base;

    double best_err = 1.0e38;
    float  opt_lat  = lat_curr;
    float  opt_wf   = wfs_base;

    for (float lat_cand = lat_min; lat_cand <= lat_max; lat_cand += 0.02f)
    {
        float lag_act = lat_cand;
        int   l_int   = (int) lag_act;
        float l_frac  = lag_act - (float) l_int;
        int   t_start = l_int + 3;
        int   t_end   = (int) nbspl - (l_int + 3);
        if (t_end <= t_start + 16)
        {
            continue;
        }
        for (float wf_cand = wfs_min; wf_cand <= wfs_max; wf_cand += 0.01f)
        {
            double err = 0.0;
            for (int ii = t_start; ii < t_end; ii++)
            {
                float  tf  = (float) ii + lag_act;
                int    jj0 = (int) tf;
                float  jfr = tf - (float) jj0;
                int    jj1 = jj0 + 1;
                float  ol0 = wf_cand * cal->psOL_wfs[jj0] -
                            ((1.0f - l_frac) * cal->psOL_dm[jj0 - l_int] +
                             l_frac * cal->psOL_dm[jj0 - l_int - 1]);
                float  ol1 = wf_cand * cal->psOL_wfs[jj1] -
                            ((1.0f - l_frac) * cal->psOL_dm[jj1 - l_int] +
                             l_frac * cal->psOL_dm[jj1 - l_int - 1]);
                double olv = (1.0 - (double) jfr) * (double) ol0 + (double) jfr * (double) ol1;
                double res = olv - (double) cal->psOL_probe[ii];
                err += res * res;
            }
            if (err < best_err)
            {
                best_err = err;
                opt_lat  = lat_cand;
                opt_wf   = wf_cand;
            }
        }
    }

    float g1 = (cfg->testol_updategain >= 0.0f && cfg->testol_updategain <= 1.0f)
                   ? cfg->testol_updategain
                   : 0.5f;
    float g0 = 1.0f - g1;
    *cfg->latencysoftwfr_io = g0 * (*cfg->latencysoftwfr_io) + g1 * (opt_lat - cfg->latencyhardwfr);
    *cfg->psol_wfsfact_io   = g0 * (*cfg->psol_wfsfact_io) + g1 * opt_wf;

    if (fps != NULL && fps->md != NULL)
    {
        char ffname[STRINGMAXLEN_FULLFILENAME];
        WRITE_FULLFILENAME(ffname, "%s/cacaovars.bash", fps->md->datadir);
        FILE *fpout = fopen(ffname, "w");
        if (fpout != NULL)
        {
            fprintf(fpout, "export CACAO_PSOL_WFSFACT=%.4f\n", *cfg->psol_wfsfact_io);
            fprintf(fpout, "export CACAO_LATENCYSOFTWFR=%.4f\n", *cfg->latencysoftwfr_io);
            fprintf(fpout, "export CACAO_LATENCYFR=%.4f\n",
                    cfg->latencyhardwfr + *cfg->latencysoftwfr_io);
            fclose(fpout);
        }
    }
    processinfo_WriteMessage_fmt(processinfo, "testOL lag=%.3ffr WFSf=%.3f",
                                 cfg->latencyhardwfr + *cfg->latencysoftwfr_io,
                                 *cfg->psol_wfsfact_io);
}

void mfilt_calib_testol_record(PROCESSINFO           *processinfo,
                               FPS                   *fps,
                               MFILT_CALIB_STATE     *cal,
                               const MFILT_CALIB_CFG *cfg,
                               const float           *wfs_in,
                               const float           *mvalout)
{
    if (*cfg->testol_enable_io != 1 || cal->psOL_probe == NULL)
    {
        return;
    }
    uint32_t nbspl = cal->psOL_cap;
    uint32_t tm    = cal->testOL_active_mode;
    if (*cfg->testol_cnt_io < nbspl)
    {
        uint32_t idx         = *cfg->testol_cnt_io;
        cal->psOL_probe[idx] = cal->testOL_pokecmd;
        cal->psOL_wfs[idx]   = wfs_in[tm];
        cal->psOL_dm[idx]    = mvalout[tm];
        (*cfg->testol_cnt_io)++;
    }
    if (*cfg->testol_cnt_io >= nbspl)
    {
        solve_and_apply_testOL(processinfo, fps, cal, cfg, nbspl);
        *cfg->testol_cnt_io = 0u;
        if (cfg->testol_loop == 0)
        {
            *cfg->testol_enable_io = 0;
        }
    }
}

void mfilt_calib_selfrm_step(PROCESSINFO           *processinfo,
                             MFILT_CALIB_STATE     *cal,
                             const MFILT_CALIB_CFG *cfg,
                             uint32_t               NBmode,
                             int                    loop_on,
                             int                    enable_pf,
                             const float           *wfs_in,
                             const float           *mvalout,
                             float                 *mvaloutapply,
                             IMAGE                 *imgout)
{
    if (loop_on == 0 && enable_pf == 0)
    {
        /* Open-loop selfRM: propagate modal probe perturbations while integrator is frozen */
        for (uint32_t mi = 0; mi < NBmode; mi++)
        {
            mvaloutapply[mi] = mvalout[mi] + cal->selfRMpokecmd[mi];
        }
        imgout->md[0].write = 1;
        memcpy(imgout->array.F, mvaloutapply, sizeof(float) * NBmode);
        processinfo_update_output_stream(processinfo, imgout, NULL);
    }

    uint32_t max_z     = cal->imgselfRM.md[0].size[2];
    uint32_t eff_zsize = (cfg->selfrm_zsize > 0u && cfg->selfrm_zsize <= max_z) ? cfg->selfrm_zsize
                                                                                 : max_z;
    uint32_t eff_nbmode =
        (cfg->selfrm_nbmode > 0u && cfg->selfrm_nbmode < NBmode) ? cfg->selfrm_nbmode : NBmode;
    uint32_t eff_nbiter = (cfg->selfrm_nbiter > 0u) ? cfg->selfrm_nbiter : 1u;
    float    eff_ampl   = (fabsf(cfg->selfrm_pokeampl) > 1.0e-9f) ? cfg->selfrm_pokeampl : 0.01f;

    if (cal->selfRM_pokecnt == 0u && cal->selfRM_pokemode == 0u && cal->blockcnt == 0 &&
        cal->selfRMiter == 0u)
    {
        processinfo_WriteMessage(processinfo, "init selfRM");
        memset(cal->imgselfRM.im->array.F, 0, sizeof(float) * NBmode * NBmode * max_z);
        memset(cal->selfRMpokecmd, 0, sizeof(float) * NBmode);
    }

    if (cal->selfRM_pokecnt == 0u && cal->selfRM_pokemode == 0u)
    {
        if (cal->blockcnt == 0)
        {
            cal->selfRMpokesign = 1.0f - 2.0f * (float) ((cal->selfRMiter / 4u) % 2u);
        }
        processinfo_WriteMessage_fmt(processinfo, "sRM %u/%u ppol %d sign %+3.1f", cal->selfRMiter,
                                     eff_nbiter, cal->selfRMpokeparity, cal->selfRMpokesign);
    }

    uint32_t pkmode   = cal->selfRM_pokemode;
    float    signmult = ((pkmode % 2u == 0u) && (cal->selfRMpokeparity == 1)) ? -1.0f : 1.0f;

    if (cal->selfRM_pokecnt < eff_zsize)
    {
        cal->selfRMpokecmd[pkmode] = cal->selfRMpokesign * eff_ampl * signmult;
        float scale = 0.5f * signmult * cal->selfRMpokesign / eff_ampl / (float) eff_nbiter;
        long  base  = (long) NBmode * NBmode * (long) cal->selfRM_pokecnt + (long) NBmode * pkmode;
        for (uint32_t mi = 0; mi < NBmode; mi++)
        {
            cal->imgselfRM.im->array.F[base + mi] += scale * wfs_in[mi];
        }
    }
    else
    {
        cal->selfRMpokecmd[pkmode] = 0.0f;
    }

    cal->selfRM_pokecnt++;
    if (cal->selfRM_pokecnt > eff_zsize + cfg->selfrm_nbsettle)
    {
        cal->selfRMpokecmd[pkmode] = 0.0f;
        if (((cal->selfRMiter % 8u) < 2u) || ((cal->selfRMiter % 8u) > 5u))
        {
            cal->selfRMpokesign *= -1.0f;
        }
        cal->blockcnt++;
        if (cal->blockcnt == 2)
        {
            cal->selfRM_pokemode++;
            cal->blockcnt = 0;
        }
        cal->selfRM_pokecnt = 0u;
    }

    if (cal->selfRM_pokemode >= eff_nbmode)
    {
        cal->selfRMpokeparity = 1 - cal->selfRMpokeparity;
        cal->selfRM_pokemode  = 0u;
        cal->selfRM_pokecnt   = 0u;
        cal->selfRMiter++;
    }

    if (cal->selfRMiter >= eff_nbiter)
    {
        cal->selfRMiter       = 0u;
        cal->selfRM_pokemode  = 0u;
        cal->selfRM_pokecnt   = 0u;
        cal->blockcnt         = 0;
        cal->selfRMpokeparity = 0;
        memset(cal->selfRMpokecmd, 0, sizeof(float) * NBmode);
        if (loop_on == 0 && enable_pf == 0)
        {
            imgout->md[0].write = 1;
            memcpy(imgout->array.F, mvalout, sizeof(float) * NBmode);
            processinfo_update_output_stream(processinfo, imgout, NULL);
        }
        processinfo_update_output_stream(processinfo, cal->imgselfRM.im, NULL);
        if (cfg->selfrm_savefits)
        {
            save_fits(cal->imgselfRM.name, "!selfRM.fits");
        }
        *cfg->selfrm_enable_io = 0;
        processinfo_WriteMessage(processinfo, "selfRM done");
    }
}
