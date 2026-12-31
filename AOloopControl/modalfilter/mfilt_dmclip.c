// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    mfilt_dmclip.c
 * @brief   DM actuator-stroke / realized-OPD anti-windup & clipped-DM PSOL Layer-1 add-on
 */

// MILK_CMAKE_REQUEST_LAPACKE
// MILK_CMAKE_REQUEST_BLAS

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if defined(HAVE_BLAS) || defined(HAVE_LAPACKE)
#    include "milk_blas_lapacke.h"
#endif

#include "mfilt_internal.h"

static int mfilt_dmclip_cmp_dbl(const void *a, const void *b)
{
    double da = *(const double *) a;
    double db = *(const double *) b;
    return (da > db) - (da < db);
}

static void mfilt_dmclip_refresh_norms(MFILT_DMCLIP_STATE *dc, uint32_t NBmode)
{
    if (!dc->ready || dc->imgCMdm.ID == -1 || dc->imgCMdm.im == NULL)
    {
        return;
    }
    const float *cm   = dc->imgCMdm.im->array.F;
    uint32_t     npix = dc->npix;
    if (dc->cm_active != NULL)
    {
        memset(dc->cm_active, 0, sizeof(uint8_t) * npix);
    }
    double  *diag_nz = (double *) malloc(sizeof(double) * NBmode);
    uint32_t n_nz    = 0;
    for (uint32_t mi = 0; mi < NBmode; mi++)
    {
        const float *row = &cm[(size_t) mi * npix];
        double       s   = 0.0;
        for (uint32_t p = 0; p < npix; p++)
        {
            double v = (double) row[p];
            s += v * v;
            if (dc->cm_active != NULL && fabs(v) > 1.0e-6)
            {
                dc->cm_active[p] = 1u;
            }
        }
        dc->inv_norm2[mi] = (s > 1.0e-12) ? (float) (1.0 / s) : 0.0f;
        if (diag_nz != NULL && s > 1.0e-12)
        {
            diag_nz[n_nz++] = s;
        }
    }

    /* Build exact Tikhonov-regularized pseudoinverse P_pinv = (CM * CM^T + lam I)^-1 * CM */
    int pinv_ok = 0;
#if defined(HAVE_BLAS) && defined(HAVE_LAPACKE)
    if (dc->pinv != NULL && NBmode > 0 && NBmode <= 4096 && n_nz > 0)
    {
        uint32_t *act_cols = (uint32_t *) malloc(sizeof(uint32_t) * npix);
        uint32_t  n_act    = 0;
        if (act_cols != NULL)
        {
            for (uint32_t p = 0; p < npix; p++)
            {
                if (dc->cm_active == NULL || dc->cm_active[p])
                {
                    act_cols[n_act++] = p;
                }
            }
        }
        if (n_act > 0)
        {
            double *G = (double *) calloc((size_t) NBmode * NBmode, sizeof(double));
            double *B = (double *) malloc((size_t) NBmode * n_act * sizeof(double));
            if (G != NULL && B != NULL)
            {
                for (uint32_t mi = 0; mi < NBmode; mi++)
                {
                    const float *src = &cm[(size_t) mi * npix];
                    double      *dst = &B[(size_t) mi * n_act];
                    for (uint32_t k = 0; k < n_act; k++)
                    {
                        dst[k] = (double) src[act_cols[k]];
                    }
                }
                cblas_dsyrk(CblasRowMajor, CblasUpper, CblasNoTrans, (int) NBmode, (int) n_act,
                            1.0, B, (int) n_act, 0.0, G, (int) NBmode);

                qsort(diag_nz, n_nz, sizeof(double), mfilt_dmclip_cmp_dbl);
                double med_d = diag_nz[n_nz / 2u];
                double lam   = 0.002 * med_d;
                if (lam < 1.0e-9)
                {
                    lam = 1.0e-9;
                }
                for (uint32_t mi = 0; mi < NBmode; mi++)
                {
                    G[(size_t) mi * NBmode + mi] += lam;
                }
                lapack_int info = LAPACKE_dpotrf(LAPACK_ROW_MAJOR, 'U', (lapack_int) NBmode, G,
                                                 (lapack_int) NBmode);
                if (info == 0)
                {
                    info = LAPACKE_dpotrs(LAPACK_ROW_MAJOR, 'U', (lapack_int) NBmode,
                                          (lapack_int) n_act, G, (lapack_int) NBmode, B,
                                          (lapack_int) n_act);
                }
                if (info == 0)
                {
                    memset(dc->pinv, 0, sizeof(float) * (size_t) NBmode * npix);
                    for (uint32_t mi = 0; mi < NBmode; mi++)
                    {
                        const double *src = &B[(size_t) mi * n_act];
                        float        *dst = &dc->pinv[(size_t) mi * npix];
                        for (uint32_t k = 0; k < n_act; k++)
                        {
                            dst[act_cols[k]] = (float) src[k];
                        }
                    }
                    pinv_ok = 1;
                }
            }
            free(B);
            free(G);
        }
        free(act_cols);
    }
#endif
    if (!pinv_ok && dc->pinv != NULL)
    {
        double max_col_s = 1.0;
        for (uint32_t p = 0; p < npix; p++)
        {
            double cs = 0.0;
            for (uint32_t mi = 0; mi < NBmode; mi++)
            {
                float v = cm[(size_t) mi * npix + p];
                cs += (double) v * (double) v * (double) dc->inv_norm2[mi];
            }
            if (cs > max_col_s)
            {
                max_col_s = cs;
            }
        }
        float scale = (float) (1.0 / max_col_s);
        for (uint32_t mi = 0; mi < NBmode; mi++)
        {
            const float *src = &cm[(size_t) mi * npix];
            float       *dst = &dc->pinv[(size_t) mi * npix];
            float        f   = dc->inv_norm2[mi] * scale;
            for (uint32_t p = 0; p < npix; p++)
            {
                dst[p] = src[p] * f;
            }
        }
    }
    free(diag_nz);
    dc->cm_cnt0 = dc->imgCMdm.md[0].cnt0;
}

void mfilt_dmclip_init(MFILT_DMCLIP_STATE     *dc,
                       const MFILT_DMCLIP_CFG *cfg,
                       uint32_t                NBmode,
                       uint64_t                loop_idx,
                       const char             *fpsname,
                       IMAGE                  *imgarr,
                       long                    nimg)
{
    dc->imgDMclip.ID = -1;
    dc->imgDMact.ID  = -1;
    dc->imgDMdef.ID  = -1;
    dc->imgCMdm.ID   = -1;
    dc->ready        = 0;

    if (cfg->dmstream == NULL || cfg->dmstream[0] == '\0' || strcmp(cfg->dmstream, "none") == 0)
    {
        return;
    }

    dc->imgDMclip = imgid_make_from_fpskey(cfg->dmstream, fpsname, ".comp.dmclip.dmstream");
    resolveIMGID(&dc->imgDMclip, ERRMODE_NULL, imgarr, nimg);

    if (cfg->defstream != NULL && cfg->defstream[0] != '\0' && strcmp(cfg->defstream, "none") != 0)
    {
        dc->imgDMdef = imgid_make_from_fpskey(cfg->defstream, fpsname, ".comp.dmclip.defstream");
        resolveIMGID(&dc->imgDMdef, ERRMODE_NULL, imgarr, nimg);
    }
    if (cfg->actstream != NULL && cfg->actstream[0] != '\0' && strcmp(cfg->actstream, "none") != 0)
    {
        dc->imgDMact = imgid_make_from_fpskey(cfg->actstream, fpsname, ".comp.dmclip.actstream");
        resolveIMGID(&dc->imgDMact, ERRMODE_NULL, imgarr, nimg);
    }

    char cm_name[STRINGMAXLEN_STREAMNAME];
    if (cfg->cmstream != NULL && cfg->cmstream[0] != '\0' && strcmp(cfg->cmstream, "none") != 0)
    {
        snprintf(cm_name, sizeof(cm_name), "%s", cfg->cmstream);
    }
    else
    {
        WRITE_IMAGENAME(cm_name, "aol%lu_CMmodesDM", loop_idx);
    }
    dc->imgCMdm = imgid_make_from_fpskey(cm_name, fpsname, ".comp.dmclip.cmstream");
    resolveIMGID(&dc->imgCMdm, ERRMODE_NULL, imgarr, nimg);

    if (dc->imgDMclip.ID != -1 && dc->imgCMdm.ID != -1 && dc->imgCMdm.md[0].naxis == 3 &&
        dc->imgCMdm.md[0].size[2] == NBmode)
    {
        uint32_t dm_npix = (uint32_t) dc->imgDMclip.md[0].nelement;
        uint32_t cm_npix = dc->imgCMdm.md[0].size[0] * dc->imgCMdm.md[0].size[1];
        if (dm_npix > 0 && dm_npix == cm_npix)
        {
            dc->npix      = dm_npix;
            dc->inv_norm2 = (float *) calloc(NBmode, sizeof(float));
            dc->pinv      = (float *) calloc((size_t) NBmode * dm_npix, sizeof(float));
            dc->cm_active = (uint8_t *) calloc(dm_npix, sizeof(uint8_t));
            dc->raw       = (float *) calloc(NBmode, sizeof(float));
            dc->aw        = (float *) calloc(NBmode, sizeof(float));
            dc->idx       = (uint32_t *) calloc(dm_npix, sizeof(uint32_t));
            dc->du        = (float *) calloc(dm_npix, sizeof(float));
            dc->ready     = 1;
            mfilt_dmclip_refresh_norms(dc, NBmode);
        }
    }
}

void mfilt_dmclip_free(MFILT_DMCLIP_STATE *dc)
{
    if (dc == NULL)
    {
        return;
    }
    free(dc->inv_norm2);
    free(dc->pinv);
    free(dc->cm_active);
    free(dc->raw);
    free(dc->aw);
    free(dc->idx);
    free(dc->du);
    dc->inv_norm2 = NULL;
    dc->pinv      = NULL;
    dc->cm_active = NULL;
    dc->raw       = NULL;
    dc->aw        = NULL;
    dc->idx       = NULL;
    dc->du        = NULL;
    dc->ready     = 0;
}

int mfilt_dmclip_step(MFILT_DMCLIP_STATE     *dc,
                      const MFILT_DMCLIP_CFG *cfg,
                      uint32_t                NBmode,
                      int                     comp_ol,
                      float                  *dm_prev,
                      float                  *mvalDMc,
                      const float            *mvalout,
                      long                   *mlimitcntarray,
                      IMAGE                  *imgarr,
                      long                    nimg)
{
    if (!cfg->enable)
    {
        return 0;
    }
    if (cfg->defstream != NULL && cfg->defstream[0] != '\0' && strcmp(cfg->defstream, "none") != 0 &&
        dc->imgDMdef.ID == -1 && (dc->dmdef_probe_cnt++ % 100u) == 0u)
    {
        (void) mfilt_try_attach_shm(cfg->defstream, &dc->imgDMdef, imgarr, nimg);
    }
    if (cfg->actstream != NULL && cfg->actstream[0] != '\0' && strcmp(cfg->actstream, "none") != 0 &&
        dc->imgDMact.ID == -1 && (dc->dmact_probe_cnt++ % 100u) == 0u)
    {
        (void) mfilt_try_attach_shm(cfg->actstream, &dc->imgDMact, imgarr, nimg);
    }

    const int use_defstream =
        (dc->imgDMdef.ID != -1 && dc->imgDMdef.im != NULL &&
         dc->imgDMdef.md[0].datatype == _DATATYPE_FLOAT &&
         (uint32_t) dc->imgDMdef.md[0].nelement == dc->npix && dc->imgDMdef.md[0].cnt0 > 0);
    const int use_actstream =
        (!use_defstream && dc->imgDMact.ID != -1 && dc->imgDMact.im != NULL &&
         dc->imgDMact.md[0].datatype == _DATATYPE_FLOAT &&
         (uint32_t) dc->imgDMact.md[0].nelement == dc->npix && dc->imgDMact.md[0].cnt0 > 0);
    const int use_realized_fb = (use_defstream || use_actstream);

    if (!(use_realized_fb || cfg->maxstroke > 0.0f) || !dc->ready ||
        dc->imgDMclip.im->md[0].cnt0 == 0)
    {
        return 0;
    }

    if (dc->imgCMdm.md[0].cnt0 != dc->cm_cnt0)
    {
        mfilt_dmclip_refresh_norms(dc, NBmode);
    }

    const float *restrict u_disp  = dc->imgDMclip.im->array.F;
    const uint32_t        npix    = dc->npix;
    uint32_t              nclip   = 0;
    float                 pk      = 0.0f;
    float                 pk_def  = 0.0f;
    double                sum_du2 = 0.0;

    if (use_defstream)
    {
        const float *restrict   u_def  = dc->imgDMdef.im->array.F;
        const uint8_t *restrict cm_act = dc->cm_active;
        for (uint32_t p = 0; p < npix; p++)
        {
            float au = fabsf(u_disp[p]);
            if (au > pk) pk = au;
            if (cm_act != NULL && !cm_act[p]) continue;
            float dw  = u_def[p];
            float adw = fabsf(dw);
            if (adw > pk_def) pk_def = adw;
            if (adw > 1.0e-5f)
            {
                dc->idx[nclip] = p;
                dc->du[nclip]  = dw;
                sum_du2       += (double) dw * (double) dw;
                nclip++;
            }
        }
    }
    else if (use_actstream)
    {
        const float *restrict   u_act  = dc->imgDMact.im->array.F;
        const uint8_t *restrict cm_act = dc->cm_active;
        for (uint32_t p = 0; p < npix; p++)
        {
            float u  = u_disp[p];
            float au = fabsf(u);
            if (au > pk) pk = au;
            if (cm_act != NULL && !cm_act[p]) continue;
            float dw  = u_act[p] - u;
            float adw = fabsf(dw);
            if (adw > pk_def) pk_def = adw;
            if (adw > 1.0e-5f)
            {
                dc->idx[nclip] = p;
                dc->du[nclip]  = dw;
                sum_du2       += (double) dw * (double) dw;
                nclip++;
            }
        }
    }
    else
    {
        const float umax = cfg->maxstroke;
        for (uint32_t p = 0; p < npix; p++)
        {
            float u  = u_disp[p];
            float au = fabsf(u);
            if (au > pk) pk = au;
            if (u > umax)
            {
                float dw       = umax - u;
                dc->idx[nclip] = p;
                dc->du[nclip]  = dw;
                sum_du2       += (double) dw * (double) dw;
                if (-dw > pk_def) pk_def = -dw;
                nclip++;
            }
            else if (u < -umax)
            {
                float dw       = -umax - u;
                dc->idx[nclip] = p;
                dc->du[nclip]  = dw;
                sum_du2       += (double) dw * (double) dw;
                if (dw > pk_def) pk_def = dw;
                nclip++;
            }
        }
    }

    if (pk > *cfg->peak_um_io) *cfg->peak_um_io = pk;
    if (pk_def > *cfg->peak_deficit_um_io) *cfg->peak_deficit_um_io = pk_def;
    if (nclip == 0)
    {
        return 0;
    }

    (*cfg->clip_frames_io)++;
    const float g_aw_cap = use_realized_fb ? 0.85f : 0.50f;
    float       g_aw     = cfg->gain;
    if (g_aw < 0.0f) g_aw = 0.0f;
    else if (g_aw > g_aw_cap) g_aw = g_aw_cap;

    float g_psol = cfg->psol_gain;
    if (g_psol < 0.0f) g_psol = 0.0f;
    else if (g_psol > 1.0f) g_psol = 1.0f;

    const float *restrict    pinv = dc->pinv;
    const uint32_t *restrict cidx = dc->idx;
    const float *restrict    cdu  = dc->du;
    float *restrict          prev = (comp_ol == 1) ? dm_prev : NULL;

    const float du_rms     = sqrtf((float) (sum_du2 / (double) npix));
    const float clip_m_thr = (0.05f * du_rms > 0.002f) ? (0.05f * du_rms) : 0.002f;
    const int   flag_clip  = (mlimitcntarray != NULL && pk_def > 0.02f);

    uint32_t m_start = (cfg->start < NBmode) ? cfg->start : NBmode;
    uint32_t mi_beg  = (prev != NULL) ? 0u : m_start;
    for (uint32_t mi = 0; mi < mi_beg; mi++)
    {
        dc->aw[mi] = 0.0f;
    }
    for (uint32_t mi = mi_beg; mi < NBmode; mi++)
    {
        const float *restrict prow = &pinv[(size_t) mi * npix];
        float                 acc  = 0.0f;
        for (uint32_t j = 0; j < nclip; j++)
        {
            acc += prow[cidx[j]] * cdu[j];
        }
        if (prev != NULL)
        {
            prev[mi] += g_psol * acc;
        }
        if (mi >= m_start)
        {
            float u_cur  = (mvalout != NULL) ? mvalout[mi] : mvalDMc[mi];
            float aw     = g_aw * acc;
            dc->aw[mi]   = aw;
            mvalDMc[mi] += aw;
            if (flag_clip && acc * u_cur < 0.0f && fabsf(acc) > clip_m_thr &&
                fabsf(u_cur) > 0.05f * du_rms)
            {
                mlimitcntarray[mi]++;
            }
        }
        else
        {
            dc->aw[mi] = 0.0f;
        }
    }
    return (m_start < NBmode) ? 1 : 0;
}
