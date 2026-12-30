// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    mfilt_cmodes.c
 * @brief   Decoupled Inner CMODES (rotated integrator + AR(P) notch) Layer-1 add-on for mfilt
 */

// MILK_CMAKE_REQUEST_BLAS

#include <math.h>
#include <stdlib.h>
#include <string.h>

#if defined(HAVE_BLAS)
#    include "milk_blas_lapacke.h"
#endif

#include "libmilkcommon/milk_shm_seqlock.h"
#include "mfilt_internal.h"

static inline void cm_matvec_f32(uint32_t m, uint32_t n, const float *A, const float *x, float *y)
{
#ifdef HAVE_BLAS
    cblas_sgemv(CblasRowMajor, CblasNoTrans, (int) m, (int) n, 1.0f, A, (int) n, x, 1, 0.0f, y, 1);
#else
    for (uint32_t i = 0; i < m; i++)
    {
        const float *row = &A[(size_t) i * n];
        float        acc = 0.0f;
        for (uint32_t j = 0; j < n; j++)
        {
            acc += row[j] * x[j];
        }
        y[i] = acc;
    }
#endif
}

static inline void cm_matvec_add_f32(uint32_t     m,
                                     uint32_t     n,
                                     const float *A,
                                     const float *x,
                                     float       *y)
{
#ifdef HAVE_BLAS
    cblas_sgemv(CblasRowMajor, CblasNoTrans, (int) m, (int) n, 1.0f, A, (int) n, x, 1, 1.0f, y, 1);
#else
    for (uint32_t i = 0; i < m; i++)
    {
        const float *row = &A[(size_t) i * n];
        float        acc = 0.0f;
        for (uint32_t j = 0; j < n; j++)
        {
            acc += row[j] * x[j];
        }
        y[i] += acc;
    }
#endif
}

static inline void cm_matmul_nn_f32(uint32_t M, const float *A, const float *B, float *C)
{
#ifdef HAVE_BLAS
    cblas_sgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, (int) M, (int) M, (int) M, 1.0f, A,
                (int) M, B, (int) M, 0.0f, C, (int) M);
#else
    for (uint32_t i = 0; i < M; i++)
    {
        float *ci = &C[(size_t) i * M];
        memset(ci, 0, sizeof(float) * M);
        for (uint32_t k = 0; k < M; k++)
        {
            float        aik = A[(size_t) i * M + k];
            const float *bk  = &B[(size_t) k * M];
            for (uint32_t j = 0; j < M; j++)
            {
                ci[j] += aik * bk[j];
            }
        }
    }
#endif
}

void mfilt_cmodes_init(MFILT_CMODES_STATE *cm,
                       uint32_t            NBmode,
                       uint64_t            loop_idx,
                       uint32_t            nbmode_param)
{
    cm->imgCmodesQ.ID      = -1;
    cm->imgCmodesParams.ID = -1;
    WRITE_IMAGENAME(cm->q_name, "aol%lu_cmodes_Q", loop_idx);
    WRITE_IMAGENAME(cm->p_name, "aol%lu_cmodes_params", loop_idx);

    uint32_t cm_M = (nbmode_param > 0u) ? nbmode_param : 128u;
    if (cm_M > MFILT_CMODES_MAX_M) cm_M = MFILT_CMODES_MAX_M;
    if (cm_M > NBmode) cm_M = NBmode;
    cm->M = cm_M;

    if (cm_M == 0u)
    {
        return;
    }

    size_t mm_sz  = (size_t) cm_M * cm_M;
    cm->A_in      = (float *) calloc(mm_sz, sizeof(float));
    cm->A_out     = (float *) calloc(mm_sz, sizeof(float));
    cm->A_in_tmp  = (float *) calloc(mm_sz, sizeof(float));
    cm->A_out_tmp = (float *) calloc(mm_sz, sizeof(float));
    cm->T_tmp     = (float *) calloc(mm_sz, sizeof(float));
    cm->params    = (float *) calloc((size_t) cm_M * MFILT_CMODES_PSTRIDE, sizeof(float));
    cm->p_tmp     = (float *) calloc((size_t) cm_M * MFILT_CMODES_PSTRIDE, sizeof(float));
    cm->u_rot     = (float *) calloc(cm_M, sizeof(float));
    cm->e_outer   = (float *) calloc(cm_M, sizeof(float));
    cm->e_rot     = (float *) calloc(cm_M, sizeof(float));
    cm->u_outer   = (float *) calloc(cm_M, sizeof(float));
    cm->prev_u    = (float *) calloc(cm_M, sizeof(float));
    cm->z_ol      = (float *) calloc(cm_M, sizeof(float));
    cm->dn_rot    = (float *) calloc(MFILT_CMODES_MAX_NOTCH, sizeof(float));
    cm->dm_notch  = (float *) calloc(cm_M, sizeof(float));
    cm->H_ol      = (float *) calloc((size_t) MFILT_CMODES_MAX_P * cm_M, sizeof(float));
    cm->H_tmp     = (float *) calloc((size_t) MFILT_CMODES_MAX_P * cm_M, sizeof(float));

    if (cm->A_in && cm->A_out && cm->A_in_tmp && cm->A_out_tmp && cm->T_tmp && cm->params &&
        cm->p_tmp && cm->u_rot && cm->e_outer && cm->e_rot && cm->u_outer && cm->prev_u &&
        cm->z_ol && cm->dn_rot && cm->dm_notch && cm->H_ol && cm->H_tmp)
    {
        for (uint32_t i = 0; i < cm_M; i++)
        {
            cm->A_in[(size_t) i * cm_M + i]  = 1.0f;
            cm->A_out[(size_t) i * cm_M + i] = 1.0f;
        }
        cm->ready = 1;
    }
}

void mfilt_cmodes_reset(MFILT_CMODES_STATE *cm)
{
    if (!cm->ready || cm->M == 0u)
    {
        return;
    }
    memset(cm->u_rot, 0, sizeof(float) * cm->M);
    memset(cm->dm_notch, 0, sizeof(float) * cm->M);
    memset(cm->H_ol, 0, sizeof(float) * (size_t) MFILT_CMODES_MAX_P * cm->M);
    cm->hist_head = 0u;
    cm->hist_fill = 0u;
}

void mfilt_cmodes_free(MFILT_CMODES_STATE *cm)
{
    if (cm == NULL)
    {
        return;
    }
    free(cm->A_in);
    free(cm->A_out);
    free(cm->A_in_tmp);
    free(cm->A_out_tmp);
    free(cm->T_tmp);
    free(cm->params);
    free(cm->p_tmp);
    free(cm->u_rot);
    free(cm->e_outer);
    free(cm->e_rot);
    free(cm->u_outer);
    free(cm->prev_u);
    free(cm->z_ol);
    free(cm->dn_rot);
    free(cm->dm_notch);
    free(cm->H_ol);
    free(cm->H_tmp);
    memset(cm, 0, sizeof(*cm));
}

void mfilt_cmodes_sync_external_dm(MFILT_CMODES_STATE *cm, const float *mvalDMc)
{
    if (cm->ready && cm->was_on && cm->M > 0u)
    {
        cm_matvec_f32(cm->M, cm->M, cm->A_in, mvalDMc, cm->u_rot);
    }
}

static void mfilt_cmodes_poll_swap(PROCESSINFO            *processinfo,
                                   MFILT_CMODES_STATE     *cm,
                                   const MFILT_CMODES_CFG *cfg,
                                   IMAGE                  *imgarr,
                                   long                    nimg)
{
    if (!cm->ready || cm->M == 0u)
    {
        return;
    }
    const uint32_t M = cm->M;

    if ((cm->imgCmodesQ.ID == -1 || cm->imgCmodesParams.ID == -1) && (cm->probe_cnt++ % 20u) == 0u)
    {
        if (cm->imgCmodesQ.ID == -1)
        {
            (void) mfilt_try_attach_shm(cm->q_name, &cm->imgCmodesQ, imgarr, nimg);
        }
        if (cm->imgCmodesParams.ID == -1)
        {
            (void) mfilt_try_attach_shm(cm->p_name, &cm->imgCmodesParams, imgarr, nimg);
        }
    }

    /* 1. Poll ping-pong params stream (committed AFTER cmodes_Q by mlt-cmodes) */
    if (cm->imgCmodesParams.ID != -1 && cm->imgCmodesParams.im != NULL &&
        cm->imgCmodesParams.md[0].datatype == _DATATYPE_FLOAT &&
        cm->imgCmodesParams.md[0].naxis == 3 &&
        cm->imgCmodesParams.md[0].size[0] == MFILT_CMODES_PSTRIDE &&
        cm->imgCmodesParams.md[0].size[1] == M && cm->imgCmodesParams.md[0].size[2] == 2)
    {
        uint32_t p_slice = 0u;
        uint64_t prev_c0 = cm->p_cnt0;
        if (milk_shm_pingpong_try_acquire(cm->imgCmodesParams.im, &cm->p_cnt0, &p_slice))
        {
            size_t       pelems = (size_t) M * MFILT_CMODES_PSTRIDE;
            const float *src    = &cm->imgCmodesParams.im->array.F[milk_shm_pingpong_slice_offset(
                pelems, p_slice)];
            memcpy(cm->p_tmp, src, sizeof(float) * pelems);
            if (!milk_shm_pingpong_verify_read(cm->imgCmodesParams.im, cm->p_cnt0))
            {
                cm->p_cnt0 = prev_c0;
            }
            else
            {
                int all_fin = 1;
                for (size_t k = 0; k < pelems; k++)
                {
                    if (!isfinite(cm->p_tmp[k]))
                    {
                        all_fin = 0;
                        break;
                    }
                }
                if (all_fin)
                {
                    memcpy(cm->params, cm->p_tmp, sizeof(float) * pelems);
                    cm->has_params = 1;
                }
                else
                {
                    (*cfg->rejects_io)++;
                }
            }
        }
    }

    /* 2. Poll ping-pong rotation stream [A_in; A_out] with invertibility gate & history re-proj */
    if (cm->imgCmodesQ.ID != -1 && cm->imgCmodesQ.im != NULL &&
        cm->imgCmodesQ.md[0].datatype == _DATATYPE_FLOAT && cm->imgCmodesQ.md[0].naxis == 3 &&
        cm->imgCmodesQ.md[0].size[0] == M && cm->imgCmodesQ.md[0].size[1] == 2u * M &&
        cm->imgCmodesQ.md[0].size[2] == 2)
    {
        uint32_t q_slice = 0u;
        uint64_t prev_c0 = cm->q_cnt0;
        if (milk_shm_pingpong_try_acquire(cm->imgCmodesQ.im, &cm->q_cnt0, &q_slice))
        {
            size_t       mm_sz = (size_t) M * M;
            const float *src   = &cm->imgCmodesQ.im->array.F[milk_shm_pingpong_slice_offset(
                2u * mm_sz, q_slice)];
            memcpy(cm->A_in_tmp, src, sizeof(float) * mm_sz);
            memcpy(cm->A_out_tmp, src + mm_sz, sizeof(float) * mm_sz);
            if (!milk_shm_pingpong_verify_read(cm->imgCmodesQ.im, cm->q_cnt0))
            {
                cm->q_cnt0 = prev_c0;
                return;
            }

            int all_fin = 1;
            for (size_t k = 0; k < mm_sz; k++)
            {
                if (!isfinite(cm->A_in_tmp[k]) || !isfinite(cm->A_out_tmp[k]))
                {
                    all_fin = 0;
                    break;
                }
            }
            if (!all_fin)
            {
                (*cfg->rejects_io)++;
                return;
            }

            /* Validate ||A_in_new * A_out_new - I||_F / sqrt(M) < 1e-2 */
            cm_matmul_nn_f32(M, cm->A_in_tmp, cm->A_out_tmp, cm->T_tmp);
            double err2 = 0.0;
            for (uint32_t i = 0; i < M; i++)
            {
                for (uint32_t j = 0; j < M; j++)
                {
                    double d = (double) cm->T_tmp[(size_t) i * M + j] - ((i == j) ? 1.0 : 0.0);
                    err2 += d * d;
                }
            }
            float orth_err = (float) sqrt(err2 / (double) M);
            if (!isfinite(orth_err) || orth_err >= 1.0e-2f)
            {
                (*cfg->rejects_io)++;
                processinfo_WriteMessage_fmt(processinfo, "cmodes: REJECT Q orth_err=%.2e",
                                             (double) orth_err);
                return;
            }

            /* Transition matrix T = A_in_new * A_out_old */
            cm_matmul_nn_f32(M, cm->A_in_tmp, cm->A_out, cm->T_tmp);

            /* Bumpless integrator state transfer: u_rot_new = T * u_rot_old */
            cm_matvec_f32(M, M, cm->T_tmp, cm->u_rot, cm->e_rot);
            memcpy(cm->u_rot, cm->e_rot, sizeof(float) * M);

            /* Mandatory AR(P) history ring re-projection: H_new[k] = T * H_old[k] */
            if (cm->hist_fill > 0u)
            {
#ifdef HAVE_BLAS
                cblas_sgemm(CblasRowMajor, CblasNoTrans, CblasTrans, (int) MFILT_CMODES_MAX_P,
                            (int) M, (int) M, 1.0f, cm->H_ol, (int) M, cm->T_tmp, (int) M, 0.0f,
                            cm->H_tmp, (int) M);
#else
                for (uint32_t k = 0; k < MFILT_CMODES_MAX_P; k++)
                {
                    cm_matvec_f32(M, M, cm->T_tmp, &cm->H_ol[(size_t) k * M],
                                  &cm->H_tmp[(size_t) k * M]);
                }
#endif
                memcpy(cm->H_ol, cm->H_tmp, sizeof(float) * (size_t) MFILT_CMODES_MAX_P * M);
            }

            memcpy(cm->A_in, cm->A_in_tmp, sizeof(float) * mm_sz);
            memcpy(cm->A_out, cm->A_out_tmp, sizeof(float) * mm_sz);
            cm->has_q = 1;
            (*cfg->swaps_io)++;
            *cfg->orth_err_io = orth_err;
            processinfo_WriteMessage_fmt(processinfo, "cmodes: swap #%lu M=%u err=%.1e",
                                         (unsigned long) *cfg->swaps_io, M, (double) orth_err);
        }
    }
}

void mfilt_cmodes_integrator_step(PROCESSINFO            *processinfo,
                                  MFILT_CMODES_STATE     *cm,
                                  const MFILT_CMODES_CFG *cfg,
                                  int                     dmclip_active,
                                  const float            *dmclip_aw,
                                  int                     integrator_use_recgain,
                                  const float            *recg,
                                  float                   rg_floor,
                                  int                     use_fgate,
                                  const float            *fg_e_gated,
                                  const float            *fg_u_blind,
                                  float                   fg_leak_blind,
                                  const float            *zpo,
                                  const float            *wfs_in,
                                  const float            *mg,
                                  const float            *mm,
                                  const float            *ml,
                                  const float            *aux,
                                  int                     aux_enable,
                                  float                   aux_fact,
                                  const float            *selfrm_poke,
                                  const float            *og_probe,
                                  float                  *mvalDMc,
                                  float                  *mvalout,
                                  float                  *mvaloutapply,
                                  long                   *mlimitcntarray,
                                  IMAGE                  *imgarr,
                                  long                    nimg)
{
    const uint32_t cm_M = cm->M;
    if (!cm->was_on)
    {
        /* Bumpless engage: project current outer integrator state into active A_in */
        cm_matvec_f32(cm_M, cm_M, cm->A_in, mvalDMc, cm->u_rot);
        cm->was_on = 1;
    }
    else if (cfg->rot_int && dmclip_active)
    {
        /* Sync dmclip pullback into rotated integrator state */
        cm_matvec_add_f32(cm_M, cm_M, cm->A_in, dmclip_aw, cm->u_rot);
    }

    mfilt_cmodes_poll_swap(processinfo, cm, cfg, imgarr, nimg);

    if (!cfg->rot_int)
    {
        return;
    }

    for (uint32_t mi = 0; mi < cm_M; mi++)
    {
        float rg_inv =
            (integrator_use_recgain == 1) ? (1.0f / mfilt_clamp_recgain(recg, mi, rg_floor)) : 1.0f;
        float err_m     = use_fgate ? fg_e_gated[mi] : (zpo[mi] - wfs_in[mi]);
        cm->e_outer[mi] = err_m * rg_inv;
    }
    cm_matvec_f32(cm_M, cm_M, cm->A_in, cm->e_outer, cm->e_rot);

    for (uint32_t j = 0; j < cm_M; j++)
    {
        float gj = 0.0f;
        float aj = 0.0f;
        if (cm->has_params)
        {
            const float *prow = &cm->params[(size_t) j * MFILT_CMODES_PSTRIDE];
            gj                = prow[0];
            aj                = prow[1];
        }
        if (!(gj > 0.0f && isfinite(gj)))
        {
            const float *ain_row = &cm->A_in[(size_t) j * cm_M];
            float        g_acc   = 0.0f;
            float        w_acc   = 0.0f;
            for (uint32_t i = 0; i < cm_M; i++)
            {
                float w = ain_row[i] * cm->A_out[(size_t) i * cm_M + j];
                if (w > 0.0f)
                {
                    g_acc += w * mg[i];
                    w_acc += w;
                }
            }
            gj = (w_acc > 1.0e-6f) ? (g_acc / w_acc) : mg[j];
        }
        if (!(aj > 0.0f && isfinite(aj)))
        {
            const float *ain_row = &cm->A_in[(size_t) j * cm_M];
            float        a_acc   = 0.0f;
            float        w_acc   = 0.0f;
            for (uint32_t i = 0; i < cm_M; i++)
            {
                float w = ain_row[i] * cm->A_out[(size_t) i * cm_M + j];
                if (w > 0.0f)
                {
                    a_acc += w * mm[i];
                    w_acc += w;
                }
            }
            aj = (w_acc > 1.0e-6f) ? (a_acc / w_acc) : mm[j];
        }
        if (gj > 0.95f) gj = 0.95f;
        if (gj < 0.0f) gj = 0.0f;
        if (aj > 0.9999f) aj = 0.9999f;
        if (aj < 0.50f) aj = 0.50f;
        cm->u_rot[j] = aj * cm->u_rot[j] + gj * cm->e_rot[j];
    }

    cm_matvec_f32(cm_M, cm_M, cm->A_out, cm->u_rot, cm->u_outer);

    int any_clip_cm = 0;
    for (uint32_t mi = 0; mi < cm_M; mi++)
    {
        float u_pre = cm->u_outer[mi];
        float dmc   = u_pre;
        if (use_fgate && fg_leak_blind > 0.0f)
        {
            dmc -= fg_leak_blind * fg_u_blind[mi];
        }
        float limit = ml[mi];
        if (dmc > limit)
        {
            dmc = limit;
            mlimitcntarray[mi]++;
        }
        else if (dmc < -limit)
        {
            dmc = -limit;
            mlimitcntarray[mi]++;
        }
        float du = dmc - u_pre;
        if (du != 0.0f) any_clip_cm = 1;
        cm->e_outer[mi]  = du;
        mvalDMc[mi]      = dmc;
        mvalout[mi]      = (aux_enable == 1) ? (dmc + aux_fact * aux[mi]) : dmc;
        mvaloutapply[mi] = mvalout[mi] + selfrm_poke[mi] + og_probe[mi];
    }
    if (any_clip_cm)
    {
        cm_matvec_add_f32(cm_M, cm_M, cm->A_in, cm->e_outer, cm->u_rot);
    }
}

int mfilt_cmodes_notch_step(MFILT_CMODES_STATE     *cm,
                            const MFILT_CMODES_CFG *cfg,
                            const float            *ol_out)
{
    const uint32_t cm_M = cm->M;
    cm_matvec_f32(cm_M, cm_M, cm->A_in, ol_out, cm->z_ol);
    cm->hist_head = (cm->hist_head + 1u) % MFILT_CMODES_MAX_P;
    memcpy(&cm->H_ol[(size_t) cm->hist_head * cm_M], cm->z_ol, sizeof(float) * cm_M);
    if (cm->hist_fill < MFILT_CMODES_MAX_P)
    {
        cm->hist_fill++;
    }

    uint32_t p_ord =
        (cfg->notch_order >= 1u && cfg->notch_order <= MFILT_CMODES_MAX_P) ? cfg->notch_order : 48u;
    uint32_t nb_n = cfg->nbnotch;
    if (nb_n > MFILT_CMODES_MAX_NOTCH) nb_n = MFILT_CMODES_MAX_NOTCH;
    if (nb_n > cm_M) nb_n = cm_M;

    if (!cfg->notch_enable || !cm->has_params || nb_n == 0u || cm->hist_fill < p_ord ||
        cfg->max_notch <= 0.0f)
    {
        *cfg->notch_rms_io = 0.0f;
        return 0;
    }

    float max_dn  = cfg->max_notch;
    float sum_dn2 = 0.0f;
    int   any_nz  = 0;
    for (uint32_t j = 0; j < nb_n; j++)
    {
        const float *prow  = &cm->params[(size_t) j * MFILT_CMODES_PSTRIDE];
        float        alpha = prow[2];
        if (!(alpha > 1.0e-6f && isfinite(alpha)))
        {
            cm->dn_rot[j] = 0.0f;
            continue;
        }
        if (alpha > 1.0f) alpha = 1.0f;
        const float *w_ar = prow + 4;
        float        pred = 0.0f;
        uint32_t     slot = cm->hist_head;
        for (uint32_t l = 0; l < p_ord; l++)
        {
            pred += w_ar[l] * cm->H_ol[(size_t) slot * cm_M + j];
            slot  = (slot == 0u) ? (MFILT_CMODES_MAX_P - 1u) : (slot - 1u);
        }
        float dn = alpha * pred;
        if (!isfinite(dn)) dn = 0.0f;
        else if (dn > max_dn) dn = max_dn;
        else if (dn < -max_dn) dn = -max_dn;

        cm->dn_rot[j] = dn;
        sum_dn2 += dn * dn;
        if (dn != 0.0f) any_nz = 1;
    }

    *cfg->notch_rms_io = sqrtf(sum_dn2);
    if (!any_nz)
    {
        return 0;
    }

    for (uint32_t mi = 0; mi < cm_M; mi++)
    {
        const float *aout_row = &cm->A_out[(size_t) mi * cm_M];
        float        acc      = 0.0f;
        for (uint32_t j = 0; j < nb_n; j++)
        {
            acc += aout_row[j] * cm->dn_rot[j];
        }
        cm->dm_notch[mi] = isfinite(acc) ? acc : 0.0f;
    }
    return 1;
}

void mfilt_cmodes_apply_deferred_notch(const MFILT_CMODES_STATE *cm,
                                       const float              *ml,
                                       const float              *selfrm_poke,
                                       const float              *og_probe,
                                       float                    *mvalout,
                                       float                    *mvaloutapply)
{
    const uint32_t cm_M = cm->M;
    for (uint32_t mi = 0; mi < cm_M; mi++)
    {
        float dmc_n = mvalout[mi] - cm->dm_notch[mi];
        float limit = ml[mi];
        if (dmc_n > limit) dmc_n = limit;
        else if (dmc_n < -limit) dmc_n = -limit;
        mvalout[mi]      = dmc_n;
        mvaloutapply[mi] = dmc_n + selfrm_poke[mi] + og_probe[mi];
    }
}

void mfilt_cmodes_save_pre_pf(MFILT_CMODES_STATE *cm, const float *mvalDMc)
{
    memcpy(cm->prev_u, mvalDMc, sizeof(float) * cm->M);
}

void mfilt_cmodes_sync_after_pf(MFILT_CMODES_STATE *cm, const float *mvalDMc)
{
    const uint32_t cm_M   = cm->M;
    int            any_du = 0;
    for (uint32_t mi = 0; mi < cm_M; mi++)
    {
        float du        = mvalDMc[mi] - cm->prev_u[mi];
        cm->e_outer[mi] = du;
        if (du != 0.0f) any_du = 1;
    }
    if (any_du)
    {
        cm_matvec_add_f32(cm_M, cm_M, cm->A_in, cm->e_outer, cm->u_rot);
    }
}
