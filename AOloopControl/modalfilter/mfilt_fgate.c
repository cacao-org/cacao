// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    mfilt_fgate.c
 * @brief   Live Fisher-information gate lifecycle, EMA updates, and RT operators (Layer-1 add-on)
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "mfilt_fgate.h"

static int mfilt_fg_cmp_f32(const void *a, const void *b)
{
    float fa = *(const float *) a;
    float fb = *(const float *) b;
    return (fa > fb) - (fa < fb);
}

/* Fast FP32 matrix-vector product y = A * x (row-major n x n, single-thread AVX-512 friendly) */
static inline void mfilt_fg_matvec_f32(const float *restrict A,
                                       const float *restrict x,
                                       float *restrict y,
                                       uint32_t n)
{
    for (uint32_t r = 0; r < n; r++)
    {
        const float *restrict row = A + (size_t) r * (size_t) n;
        float                 acc = 0.0f;
        for (uint32_t c = 0; c < n; c++)
        {
            acc += row[c] * x[c];
        }
        y[r] = acc;
    }
}

static void mfilt_fgate_free_blk(MFILT_FGATE_STATE *fg)
{
    free(fg->fref_blk);
    free(fg->W_blk);
    free(fg->W_inc_blk);
    free(fg->W_bar_blk);
    free(fg->d_F);
    free(fg->d_A);
    free(fg->d_Wk);
    free(fg->d_tmp);
    free(fg->d_eval);
    free(fg->d_inv_s);
    free(fg->d_s);
    fg->fref_blk      = NULL;
    fg->W_blk         = NULL;
    fg->W_inc_blk     = NULL;
    fg->W_bar_blk     = NULL;
    fg->d_F           = NULL;
    fg->d_A           = NULL;
    fg->d_Wk          = NULL;
    fg->d_tmp         = NULL;
    fg->d_eval        = NULL;
    fg->d_inv_s       = NULL;
    fg->d_s           = NULL;
    fg->nb            = 0u;
    fg->has_ref_blk   = 0;
    fg->has_w_blk     = 0;
    fg->has_w_inc_blk = 0;
}

static int mfilt_fgate_alloc_blk(MFILT_FGATE_STATE *fg, uint32_t nb)
{
    if (nb == 0u || nb > fg->NBmode || nb > MFILT_FGATE_MAX_BLK)
    {
        return -1;
    }
    if (fg->nb == nb && fg->W_blk != NULL)
    {
        return 0;
    }
    mfilt_fgate_free_blk(fg);

    size_t n2     = (size_t) nb * (size_t) nb;
    fg->fref_blk  = (double *) calloc(n2, sizeof(double));
    fg->W_blk     = (float *) calloc(n2, sizeof(float));
    fg->W_inc_blk = (float *) calloc(n2, sizeof(float));
    fg->W_bar_blk = (float *) calloc(n2, sizeof(float));
    fg->d_F       = (double *) calloc(n2, sizeof(double));
    fg->d_A       = (double *) calloc(n2, sizeof(double));
    fg->d_Wk      = (double *) calloc(n2, sizeof(double));
    fg->d_tmp     = (double *) calloc(n2, sizeof(double));
    fg->d_eval    = (double *) calloc(nb, sizeof(double));
    fg->d_inv_s   = (double *) calloc(nb, sizeof(double));
    fg->d_s       = (double *) calloc(nb, sizeof(double));

    if (!fg->fref_blk || !fg->W_blk || !fg->W_inc_blk || !fg->W_bar_blk || !fg->d_F || !fg->d_A ||
        !fg->d_Wk || !fg->d_tmp || !fg->d_eval || !fg->d_inv_s || !fg->d_s)
    {
        mfilt_fgate_free_blk(fg);
        return -1;
    }
    for (uint32_t i = 0; i < nb; i++)
    {
        fg->W_blk[(size_t) i * nb + i]     = 1.0f;
        fg->W_inc_blk[(size_t) i * nb + i] = 1.0f;
        fg->W_bar_blk[(size_t) i * nb + i] = 1.0f;
    }
    fg->nb            = nb;
    fg->has_ref_blk   = 0;
    fg->has_w_blk     = 0;
    fg->has_w_inc_blk = 0;
    return 0;
}

void mfilt_fgate_reset(MFILT_FGATE_STATE *fg)
{
    if (fg == NULL || fg->NBmode == 0u)
    {
        return;
    }
    uint32_t nm            = fg->NBmode;
    fg->frame_cnt          = 0u;
    fg->last_blk_cnt0      = 0u;
    fg->last_rebuild_frame = 0u;
    fg->has_ref_diag       = 0;
    fg->has_ref_blk        = 0;
    fg->has_w_blk          = 0;
    fg->has_w_inc_blk      = 0;
    fg->has_valid_w        = 0;
    fg->opt_blend          = 0.0f;
    fg->mgf_updates        = 0u;
    fg->pf_active_streak   = 0u;
    memset(fg->ema_ol_var, 0, sizeof(double) * nm);
    memset(fg->ema_wfs_var, 0, sizeof(double) * nm);
    memset(fg->ema_nvar, 0, sizeof(double) * nm);
    memset(fg->fref_diag, 0, sizeof(double) * nm);
    for (uint32_t m = 0; m < nm; m++)
    {
        fg->w_diag[m]     = 1.0f;
        fg->w_inc_diag[m] = 1.0f;
        fg->w_bar_diag[m] = 1.0f;
        fg->inc_blend[m]  = 0.0f;
        fg->lam0[m]       = 0.0f;
    }
    if (fg->nb > 0u && fg->W_blk != NULL)
    {
        size_t n2 = (size_t) fg->nb * (size_t) fg->nb;
        memset(fg->fref_blk, 0, n2 * sizeof(double));
        memset(fg->W_blk, 0, n2 * sizeof(float));
        memset(fg->W_inc_blk, 0, n2 * sizeof(float));
        memset(fg->W_bar_blk, 0, n2 * sizeof(float));
        for (uint32_t i = 0; i < fg->nb; i++)
        {
            fg->W_blk[(size_t) i * fg->nb + i]     = 1.0f;
            fg->W_inc_blk[(size_t) i * fg->nb + i] = 1.0f;
            fg->W_bar_blk[(size_t) i * fg->nb + i] = 1.0f;
        }
    }
    fg->out_w_min    = 1.0f;
    fg->out_w_lo_med = 1.0f;
    fg->out_w_hi_med = 1.0f;
}

void mfilt_fgate_init(MFILT_FGATE_STATE *fg,
                      uint32_t           NBmode,
                      uint64_t           loop_idx,
                      const char        *infishdiag_param,
                      const char        *infishblk_param)
{
    memset(fg, 0, sizeof(*fg));
    fg->NBmode         = NBmode;
    fg->imgfishdiag.ID = -1;
    fg->imgfishblk.ID  = -1;
    fg->imgmfgate.ID   = -1;

    if (infishdiag_param != NULL && infishdiag_param[0] != '\0')
    {
        snprintf(fg->fishdiag_name, sizeof(fg->fishdiag_name), "%s", infishdiag_param);
    }
    else
    {
        WRITE_IMAGENAME(fg->fishdiag_name, "aol%lu_wfsFishDiag", loop_idx);
    }
    if (infishblk_param != NULL && infishblk_param[0] != '\0')
    {
        snprintf(fg->fishblk_name, sizeof(fg->fishblk_name), "%s", infishblk_param);
    }
    else
    {
        WRITE_IMAGENAME(fg->fishblk_name, "aol%lu_wfsFishBlk", loop_idx);
    }

    char outname[STRINGMAXLEN_STREAMNAME];
    WRITE_IMAGENAME(outname, "aol%lu_mfgate", loop_idx);
    fg->imgmfgate = stream_connect_create_2Df32(outname, NBmode, 1u);

    fg->ema_ol_var  = (double *) calloc(NBmode, sizeof(double));
    fg->ema_wfs_var = (double *) calloc(NBmode, sizeof(double));
    fg->ema_nvar    = (double *) calloc(NBmode, sizeof(double));
    fg->fref_diag   = (double *) calloc(NBmode, sizeof(double));
    fg->w_diag      = (float *) calloc(NBmode, sizeof(float));
    fg->w_inc_diag  = (float *) calloc(NBmode, sizeof(float));
    fg->w_bar_diag  = (float *) calloc(NBmode, sizeof(float));
    fg->inc_blend   = (float *) calloc(NBmode, sizeof(float));
    fg->lam0        = (float *) calloc(NBmode, sizeof(float));
    fg->e_raw       = (float *) calloc(NBmode, sizeof(float));
    fg->e_gated     = (float *) calloc(NBmode, sizeof(float));
    fg->u_blind     = (float *) calloc(NBmode, sizeof(float));
    fg->nu_raw      = (float *) calloc(NBmode, sizeof(float));
    fg->nu_gated    = (float *) calloc(NBmode, sizeof(float));

    mfilt_fgate_reset(fg);
    if (fg->imgmfgate.im != NULL)
    {
        for (uint32_t m = 0; m < NBmode; m++)
        {
            fg->imgmfgate.im->array.F[m] = 1.0f;
        }
        ImageStreamIO_UpdateIm(fg->imgmfgate.im);
    }
}

void mfilt_fgate_free(MFILT_FGATE_STATE *fg)
{
    if (fg == NULL)
    {
        return;
    }
    mfilt_fgate_free_blk(fg);
    free(fg->ema_ol_var);
    free(fg->ema_wfs_var);
    free(fg->ema_nvar);
    free(fg->fref_diag);
    free(fg->w_diag);
    free(fg->w_inc_diag);
    free(fg->w_bar_diag);
    free(fg->inc_blend);
    free(fg->lam0);
    free(fg->e_raw);
    free(fg->e_gated);
    free(fg->u_blind);
    free(fg->nu_raw);
    free(fg->nu_gated);
    memset(fg, 0, sizeof(*fg));
}

void mfilt_fgate_update_stats_from_prev(MFILT_FGATE_STATE     *fg,
                                        const float *restrict  ol_raw,
                                        const float *restrict  wfs_err_raw,
                                        const MFILT_FGATE_CFG *cfg)
{
    if (fg == NULL || !cfg->enable)
    {
        return;
    }
    const uint32_t nm = fg->NBmode;
    double         a  = (cfg->ema_alpha > 1e-5f && cfg->ema_alpha <= 0.5f) ? (double) cfg->ema_alpha
                                                                           : 0.01;
    double         a_eff = a;
    if (fg->frame_cnt < 1000u)
    {
        double inv_k = 1.0 / (double) (fg->frame_cnt + 1u);
        if (inv_k > a_eff) a_eff = inv_k;
    }
    double om = 1.0 - a_eff;
    if (ol_raw != NULL)
    {
        for (uint32_t m = 0; m < nm; m++)
        {
            double v = (double) ol_raw[m];
            if (isfinite(v))
            {
                fg->ema_ol_var[m] = om * fg->ema_ol_var[m] + a_eff * (v * v);
            }
        }
    }
    if (wfs_err_raw != NULL)
    {
        for (uint32_t m = 0; m < nm; m++)
        {
            double v = (double) wfs_err_raw[m];
            if (isfinite(v))
            {
                fg->ema_wfs_var[m] = om * fg->ema_wfs_var[m] + a_eff * (v * v);
            }
        }
    }
}

void mfilt_fgate_step_update(MFILT_FGATE_STATE     *fg,
                             const MFILT_FGATE_CFG *cfg,
                             const float *restrict  pf_stat,
                             int                    use_pf,
                             int                    comp_ol,
                             uint64_t               mgf_cnt0,
                             IMAGE                 *imgarr,
                             long                   nimg,
                             int (*attach_fn)(const char *, IMGID *, IMAGE *, long))
{
    if (fg == NULL || !cfg->enable)
    {
        return;
    }
    struct timespec ts0, ts1;
    clock_gettime(CLOCK_MONOTONIC, &ts0);

    const uint32_t nm = fg->NBmode;

    /* Track external modalopt activity via imgmgainfact.cnt0 updates */
    if (fg->frame_cnt == 0u)
    {
        fg->last_mgf_cnt0 = mgf_cnt0;
    }
    else if (mgf_cnt0 != fg->last_mgf_cnt0)
    {
        fg->last_mgf_cnt0 = mgf_cnt0;
        fg->mgf_updates++;
    }
    if (fg->mgf_updates >= 2u)
    {
        fg->opt_blend += 0.01f;
        if (fg->opt_blend > 1.0f) fg->opt_blend = 1.0f;
    }

    /* Lazy-attach Fisher SHM streams if not yet present */
    if (fg->imgfishdiag.ID == -1 && (fg->diag_probe_cnt++ % 200u) == 0u)
    {
        (void) attach_fn(fg->fishdiag_name, &fg->imgfishdiag, imgarr, nimg);
    }
    if (cfg->blk_enable && fg->imgfishblk.ID == -1 && (fg->blk_probe_cnt++ % 200u) == 0u)
    {
        (void) attach_fn(fg->fishblk_name, &fg->imgfishblk, imgarr, nimg);
    }

    const float *restrict fdiag = NULL;
    if (fg->imgfishdiag.ID != -1 && fg->imgfishdiag.im != NULL &&
        fg->imgfishdiag.md[0].datatype == _DATATYPE_FLOAT &&
        fg->imgfishdiag.md[0].nelement >= nm)
    {
        const float *fd = fg->imgfishdiag.im->array.F;
        int          ok = (fg->imgfishdiag.md[0].cnt0 > 0);
        if (!ok)
        {
            for (uint32_t m = 0; m < nm; m++)
            {
                if (fd[m] > 0.0f)
                {
                    ok = 1;
                    break;
                }
            }
        }
        if (ok) fdiag = fd;
    }

    const float *restrict fblk     = NULL;
    uint32_t              blk_dim  = 0u;
    uint64_t              blk_cnt0 = 0u;
    if (cfg->blk_enable && fg->imgfishblk.ID != -1 && fg->imgfishblk.im != NULL &&
        fg->imgfishblk.md[0].datatype == _DATATYPE_FLOAT && fg->imgfishblk.md[0].naxis >= 2 &&
        fg->imgfishblk.md[0].size[0] == fg->imgfishblk.md[0].size[1])
    {
        uint32_t d = fg->imgfishblk.md[0].size[0];
        if (d > 0u && d <= nm && d <= MFILT_FGATE_MAX_BLK)
        {
            const float *fb = fg->imgfishblk.im->array.F;
            int          ok = (fg->imgfishblk.md[0].cnt0 > 0);
            if (!ok)
            {
                for (uint32_t i = 0; i < d; i++)
                {
                    if (fb[(size_t) i * d + i] > 0.0f)
                    {
                        ok = 1;
                        break;
                    }
                }
            }
            if (ok && mfilt_fgate_alloc_blk(fg, d) == 0)
            {
                fblk     = fb;
                blk_dim  = d;
                blk_cnt0 = fg->imgfishblk.md[0].cnt0;
            }
        }
    }

    if (fdiag == NULL && fblk == NULL)
    {
        fg->has_valid_w = 0;
        fg->frame_cnt++;
        return;
    }

    /* Effective EMA rates */
    double a_ema = (cfg->ema_alpha > 1e-5f && cfg->ema_alpha <= 0.5f) ? (double) cfg->ema_alpha
                                                                      : 0.01;
    double a_var = a_ema;
    if (fg->frame_cnt < 1000u)
    {
        double inv_k = 1.0 / (double) (fg->frame_cnt + 1u);
        if (inv_k > a_var) a_var = inv_k;
    }
    double a_ref = (cfg->ref_alpha >= 0.0f && cfg->ref_alpha <= 0.1f) ? (double) cfg->ref_alpha
                                                                      : 0.0002;
    if (a_ref > 0.0 && fg->frame_cnt < 500u)
    {
        double a_warm = 2.0 / (double) (fg->frame_cnt + 40u);
        if (a_warm > 0.05) a_warm = 0.05;
        if (a_warm > a_ref) a_ref = a_warm;
    }
    double om_var = 1.0 - a_var;
    double om_ref = 1.0 - a_ref;
    double gamma  = (cfg->gamma > 0.0f) ? (double) cfg->gamma : 1.0;
    double lam_fl =
        (cfg->noise_max > 1e-7f) ? (1.0 / ((double) cfg->noise_max * (double) cfg->noise_max)) : 0.0;
    double wm = (cfg->w_min >= 0.0f && cfg->w_min < 0.95f) ? (double) cfg->w_min : 0.0;

    int   use_ol_var = (cfg->sig_source == 0u && comp_ol);
    int   use_fixed  = (cfg->sig_source == 2u);
    float w_min_all  = 1.0f;

    for (uint32_t m = 0; m < nm; m++)
    {
        double fm = 0.0;
        if (fdiag != NULL)
        {
            fm = (double) fdiag[m];
        }
        else if (fblk != NULL && m < blk_dim)
        {
            fm = (double) fblk[(size_t) m * blk_dim + m];
        }
        if (!isfinite(fm) || fm < 0.0) fm = 0.0;

        double nvar_m = (fm > 1e-12) ? (1.0 / fm) : 1e12;
        if (fg->frame_cnt == 0u)
        {
            fg->ema_nvar[m] = nvar_m;
        }
        else if (fm > 1e-12)
        {
            fg->ema_nvar[m] = om_var * fg->ema_nvar[m] + a_var * nvar_m;
        }

        if (!fg->has_ref_diag)
        {
            fg->fref_diag[m] = fm;
        }
        else if (a_ref > 0.0)
        {
            fg->fref_diag[m] = om_ref * fg->fref_diag[m] + a_ref * fm;
        }

        double lam0_m = lam_fl;
        if (!use_fixed)
        {
            double tot_v = use_ol_var ? fg->ema_ol_var[m] : fg->ema_wfs_var[m];
            if (tot_v <= 1e-16 && fg->frame_cnt < 8u)
            {
                tot_v = (fm > 1e-12) ? (10.0 / fm) : 1.0;
            }
            double sig_v = tot_v - fg->ema_nvar[m];
            double fl_v  = 0.005 * tot_v + 1e-12;
            if (sig_v < fl_v) sig_v = fl_v;
            lam0_m += gamma / sig_v;
        }
        else if (lam0_m <= 0.0)
        {
            lam0_m = gamma;
        }
        fg->lam0[m] = (float) lam0_m;

        float ib = 0.0f;
        if (cfg->mode == 0u)
        {
            ib = 1.0f;
        }
        else if (cfg->mode == 1u)
        {
            ib = 0.0f;
        }
        else
        {
            float pfs = (use_pf && pf_stat != NULL) ? pf_stat[m] : 0.0f;
            if (pfs < 0.0f) pfs = 0.0f;
            if (pfs > 1.0f) pfs = 1.0f;
            ib = (pfs > fg->opt_blend) ? pfs : fg->opt_blend;
        }
        fg->inc_blend[m] = ib;

        double wabs = (fm + lam0_m > 1e-18) ? (fm / (fm + lam0_m)) : 0.0;
        double fref = fg->fref_diag[m];
        double wref = (fref + lam0_m > 1e-18) ? (fref / (fref + lam0_m)) : 0.0;
        double winc = (wref > 1e-6) ? (wabs / (wref + 1e-6)) : 0.0;
        if (winc > 1.0) winc = 1.0;
        if (winc < wm) winc = wm;

        double wabs_f = (1.0 - wm) * wabs + wm;
        double weff   = (1.0 - (double) ib) * wabs_f + (double) ib * winc;
        if (!isfinite(weff) || weff < wm) weff = wm;
        if (weff > 1.0) weff = 1.0;

        fg->w_inc_diag[m] = (float) winc;
        fg->w_diag[m]     = (float) weff;
        fg->w_bar_diag[m] = (float) ((1.0 - a_ema) * (double) fg->w_bar_diag[m] + a_ema * weff);
        if ((float) weff < w_min_all) w_min_all = (float) weff;
    }
    fg->has_ref_diag = 1;

    /* Solve coupled [nb x nb] block gate only when wfsFishBlk changed or periodically */
    int did_blk_rebuild = 0;
    if (fblk != NULL && blk_dim > 0u)
    {
        uint32_t min_p    = (cfg->min_period >= 1u) ? cfg->min_period : 1u;
        uint64_t df       = fg->frame_cnt - fg->last_rebuild_frame;
        int      need_reb = (!fg->has_w_blk) ||
                       (blk_cnt0 != fg->last_blk_cnt0 && df >= (uint64_t) min_p) || (df >= 64u);
        if (need_reb)
        {
            float  ib_lo  = fg->inc_blend[blk_dim / 2u];
            double eff_ra = a_ref * (double) ((df > 0u) ? df : 1u);
            if (eff_ra > 0.1) eff_ra = 0.1;
            float blk_wmin = 1.0f;
            if (mfilt_fgate_solve_block(fg, fblk, cfg, ib_lo, eff_ra, &blk_wmin) == 0)
            {
                fg->last_blk_cnt0      = blk_cnt0;
                fg->last_rebuild_frame = fg->frame_cnt;
                fg->n_updates++;
                did_blk_rebuild = 1;
                if (blk_wmin < w_min_all) w_min_all = blk_wmin;
            }
        }
        if (fg->has_w_blk)
        {
            const size_t n2  = (size_t) blk_dim * (size_t) blk_dim;
            const float  af  = (float) a_ema;
            const float  omf = 1.0f - af;
            for (size_t i = 0; i < n2; i++)
            {
                fg->W_bar_blk[i] = omf * fg->W_bar_blk[i] + af * fg->W_blk[i];
            }
        }
    }
    else
    {
        fg->has_w_blk     = 0;
        fg->has_w_inc_blk = 0;
    }

    fg->has_valid_w = 1;
    fg->frame_cnt++;

    /* Publish monitoring stream & live FPS summary (every rebuild or every 32 frames) */
    if (did_blk_rebuild || (fg->frame_cnt % 32u) == 1u)
    {
        uint32_t lo_n = (fg->has_w_blk && fg->nb > 0u) ? fg->nb : ((nm < 64u) ? nm : 64u);
        if (fg->imgmfgate.im != NULL)
        {
            fg->imgmfgate.md[0].write = 1;
            for (uint32_t m = 0; m < nm; m++)
            {
                float v = (fg->has_w_blk && m < fg->nb) ? fg->W_blk[(size_t) m * fg->nb + m]
                                                        : fg->w_diag[m];
                if (v < 0.0f) v = 0.0f;
                if (v > 1.0f) v = 1.0f;
                fg->imgmfgate.im->array.F[m] = v;
            }
            ImageStreamIO_UpdateIm(fg->imgmfgate.im);
        }

        float    srt[MFILT_FGATE_MAX_BLK];
        uint32_t n_lo_s = (lo_n <= MFILT_FGATE_MAX_BLK) ? lo_n : MFILT_FGATE_MAX_BLK;
        for (uint32_t m = 0; m < n_lo_s; m++)
        {
            srt[m] = (fg->has_w_blk && m < fg->nb) ? fg->W_blk[(size_t) m * fg->nb + m]
                                                   : fg->w_diag[m];
        }
        qsort(srt, n_lo_s, sizeof(float), mfilt_fg_cmp_f32);
        fg->out_w_lo_med = (n_lo_s > 0u) ? srt[n_lo_s / 2u] : 1.0f;

        if (nm > lo_n)
        {
            uint32_t rem  = nm - lo_n;
            uint32_t step = (rem > MFILT_FGATE_MAX_BLK) ? (rem / MFILT_FGATE_MAX_BLK) : 1u;
            uint32_t cnt  = 0u;
            for (uint32_t m = lo_n; m < nm && cnt < MFILT_FGATE_MAX_BLK; m += step)
            {
                srt[cnt++] = fg->w_diag[m];
            }
            qsort(srt, cnt, sizeof(float), mfilt_fg_cmp_f32);
            fg->out_w_hi_med = (cnt > 0u) ? srt[cnt / 2u] : fg->out_w_lo_med;
        }
        else
        {
            fg->out_w_hi_med = fg->out_w_lo_med;
        }
        fg->out_w_min = w_min_all;
    }

    clock_gettime(CLOCK_MONOTONIC, &ts1);
    float dt_us = (float) (((double) (ts1.tv_sec - ts0.tv_sec) * 1e6) +
                           ((double) (ts1.tv_nsec - ts0.tv_nsec) * 1e-3));
    fg->out_dt_us = (fg->frame_cnt <= 1u) ? dt_us : (0.95f * fg->out_dt_us + 0.05f * dt_us);
}

void mfilt_fgate_apply_ctrl(MFILT_FGATE_STATE     *fg,
                            const MFILT_FGATE_CFG *cfg,
                            const float *restrict  u_prev)
{
    const uint32_t nm = fg->NBmode;
    const uint32_t nb = (fg->has_w_blk && fg->nb > 0u) ? fg->nb : 0u;

    if (nb > 0u)
    {
        mfilt_fg_matvec_f32(fg->W_blk, fg->e_raw, fg->e_gated, nb);
    }
    for (uint32_t m = nb; m < nm; m++)
    {
        fg->e_gated[m] = fg->w_diag[m] * fg->e_raw[m];
    }

    if (cfg->leak_blind > 0.0f && u_prev != NULL)
    {
        if (nb > 0u)
        {
            mfilt_fg_matvec_f32(fg->W_bar_blk, u_prev, fg->u_blind, nb);
            for (uint32_t m = 0; m < nb; m++)
            {
                fg->u_blind[m] = u_prev[m] - fg->u_blind[m];
            }
        }
        for (uint32_t m = nb; m < nm; m++)
        {
            fg->u_blind[m] = (1.0f - fg->w_bar_diag[m]) * u_prev[m];
        }
    }
    else
    {
        memset(fg->u_blind, 0, sizeof(float) * nm);
    }
}

void mfilt_fgate_apply_psol(MFILT_FGATE_STATE     *fg,
                            const MFILT_FGATE_CFG *cfg,
                            const float *restrict  pf_b0,
                            const float *restrict  pf_b1,
                            const float *restrict  pf_stat,
                            float                  latfrac,
                            int                    latint,
                            float *restrict        ol_out)
{
    if (fg == NULL || !cfg->enable || !cfg->psol_enable || !fg->has_valid_w || pf_b0 == NULL ||
        pf_b1 == NULL || pf_stat == NULL)
    {
        return;
    }
    const uint32_t nm   = fg->NBmode;
    const float    w_b1 = 1.0f - latfrac;
    const uint32_t nb =
        (fg->has_w_inc_blk && fg->nb > 0u) ? fg->nb : ((fg->has_w_blk && fg->nb > 0u) ? fg->nb : 0u);
    const float *restrict Wp = (cfg->mode == 1u && fg->has_w_blk)
                                   ? fg->W_blk
                                   : (fg->has_w_inc_blk ? fg->W_inc_blk : fg->W_blk);
    const float *restrict wp_diag = (cfg->mode == 1u) ? fg->w_diag : fg->w_inc_diag;

    int any_active = 0;
    for (uint32_t m = 0; m < nm; m++)
    {
        if (pf_stat[m] > 0.5f)
        {
            float pred    = latfrac * pf_b0[m] + w_b1 * pf_b1[m];
            fg->nu_raw[m] = ol_out[m] - pred;
            any_active    = 1;
        }
        else
        {
            fg->nu_raw[m] = 0.0f;
        }
    }
    if (!any_active)
    {
        fg->pf_active_streak = 0u;
        return;
    }
    fg->pf_active_streak++;
    uint32_t min_warm = (latint >= 0) ? ((uint32_t) latint + 2u) : 3u;
    if (fg->pf_active_streak <= min_warm)
    {
        return;
    }

    if (nb > 0u && Wp != NULL)
    {
        mfilt_fg_matvec_f32(Wp, fg->nu_raw, fg->nu_gated, nb);
    }
    for (uint32_t m = nb; m < nm; m++)
    {
        fg->nu_gated[m] = wp_diag[m] * fg->nu_raw[m];
    }

    const float lb = (cfg->leak_blind > 0.0f && cfg->leak_blind <= 0.5f) ? cfg->leak_blind : 0.0f;
    for (uint32_t m = 0; m < nm; m++)
    {
        if (pf_stat[m] > 0.5f)
        {
            float pred = latfrac * pf_b0[m] + w_b1 * pf_b1[m];
            float wb   = (fg->has_w_blk && m < fg->nb) ? fg->W_bar_blk[(size_t) m * fg->nb + m]
                                                       : fg->w_bar_diag[m];
            if (wb < 0.0f) wb = 0.0f;
            if (wb > 1.0f) wb = 1.0f;
            float damp = 1.0f - lb * (1.0f - wb);
            ol_out[m]  = damp * pred + fg->nu_gated[m];
        }
    }
}
