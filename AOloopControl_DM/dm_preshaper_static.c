// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    dm_preshaper_static.c
 * @brief   Static OPD-to-force stencil, differential-stroke/slew limiters & Jacobi-PCG OPD observer
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "dm_preshaper_internal.h"

void dmps_apply_stencil(const float *__restrict st,
                        uint32_t                rad,
                        uint32_t                nb,
                        uint32_t                dmx,
                        uint32_t                dmy,
                        const float *__restrict in,
                        float *__restrict       out)
{
    const int dmx_i = (int) dmx;
    const int dmy_i = (int) dmy;
    const int rad_i = (int) rad;
    const int side  = 2 * rad_i + 1;

    for (int iy = 0; iy < dmy_i; iy++)
    {
        const int dy0 = (iy - rad_i < 0) ? -iy : -rad_i;
        const int dy1 = (iy + rad_i >= dmy_i) ? (dmy_i - 1 - iy) : rad_i;
        for (int ix = 0; ix < dmx_i; ix++)
        {
            const size_t i_dm = (size_t) iy * (size_t) dmx_i + (size_t) ix;
            const float *w    = &st[i_dm * nb];
            const int    dx0  = (ix - rad_i < 0) ? -ix : -rad_i;
            const int    dx1  = (ix + rad_i >= dmx_i) ? (dmx_i - 1 - ix) : rad_i;
            float        acc  = 0.0f;
            for (int dy = dy0; dy <= dy1; dy++)
            {
                const float *wrow = &w[(size_t) (dy + rad_i) * (size_t) side + (size_t) rad_i];
                const float *irow = &in[(size_t) (iy + dy) * (size_t) dmx_i + (size_t) ix];
                for (int dx = dx0; dx <= dx1; dx++)
                {
                    acc += wrow[dx] * irow[dx];
                }
            }
            out[i_dm] = acc;
        }
    }
}

static int dmps_project_diff_limit(float *__restrict         w,
                                   uint32_t                  dmx,
                                   uint32_t                  dmy,
                                   const uint8_t *__restrict act,
                                   const uint8_t *__restrict dmask,
                                   float                     dmax,
                                   float                     dmax_gap,
                                   uint32_t                  max_sweeps)
{
    if (dmax <= 0.0f || dmx < 2u || dmy < 2u)
    {
        return 0;
    }
    const int dmx_i = (int) dmx;
    const int dmy_i = (int) dmy;

    /* Fast scan: zero modification when all active 4-neighbor pairs satisfy their limit. */
    int need = 0;
    for (int y = 0; y < dmy_i && !need; y++)
    {
        const size_t row = (size_t) y * (size_t) dmx_i;
        for (int x = 0; x + 1 < dmx_i; x++)
        {
            const size_t i = row + (size_t) x;
            const size_t j = i + 1u;
            if (act != NULL && (!act[i] || !act[j]))
            {
                continue;
            }
            const float lim = (dmask == NULL || (dmask[i] && dmask[j])) ? dmax : dmax_gap;
            if (lim > 0.0f && fabsf(w[i] - w[j]) > lim)
            {
                need = 1;
                break;
            }
        }
    }
    for (int y = 0; y + 1 < dmy_i && !need; y++)
    {
        const size_t r0 = (size_t) y * (size_t) dmx_i;
        const size_t r1 = r0 + (size_t) dmx_i;
        for (int x = 0; x < dmx_i; x++)
        {
            const size_t i = r0 + (size_t) x;
            const size_t j = r1 + (size_t) x;
            if (act != NULL && (!act[i] || !act[j]))
            {
                continue;
            }
            const float lim = (dmask == NULL || (dmask[i] && dmask[j])) ? dmax : dmax_gap;
            if (lim > 0.0f && fabsf(w[i] - w[j]) > lim)
            {
                need = 1;
                break;
            }
        }
    }
    if (!need)
    {
        return 0;
    }

    /* Alternating 4-matching exact Euclidean edge projections (piston-conserving). */
    const float tol = 1.0e-4f * dmax;
    for (uint32_t sw = 0; sw < max_sweeps; sw++)
    {
        float max_ex = 0.0f;
        for (int par = 0; par < 2; par++)
        {
            for (int y = 0; y < dmy_i; y++)
            {
                const size_t row = (size_t) y * (size_t) dmx_i;
                for (int x = par; x + 1 < dmx_i; x += 2)
                {
                    const size_t i = row + (size_t) x;
                    const size_t j = i + 1u;
                    if (act != NULL && (!act[i] || !act[j]))
                    {
                        continue;
                    }
                    const float lim =
                        (dmask == NULL || (dmask[i] && dmask[j])) ? dmax : dmax_gap;
                    if (lim <= 0.0f)
                    {
                        continue;
                    }
                    float diff = w[i] - w[j];
                    if (diff > lim)
                    {
                        float ex = diff - lim;
                        if (ex > max_ex) max_ex = ex;
                        float h = 0.5f * ex;
                        w[i] -= h;
                        w[j] += h;
                    }
                    else if (diff < -lim)
                    {
                        float ex = -diff - lim;
                        if (ex > max_ex) max_ex = ex;
                        float h = 0.5f * ex;
                        w[i] += h;
                        w[j] -= h;
                    }
                }
            }
        }
        for (int par = 0; par < 2; par++)
        {
            for (int y = par; y + 1 < dmy_i; y += 2)
            {
                const size_t r0 = (size_t) y * (size_t) dmx_i;
                const size_t r1 = r0 + (size_t) dmx_i;
                for (int x = 0; x < dmx_i; x++)
                {
                    const size_t i = r0 + (size_t) x;
                    const size_t j = r1 + (size_t) x;
                    if (act != NULL && (!act[i] || !act[j]))
                    {
                        continue;
                    }
                    const float lim =
                        (dmask == NULL || (dmask[i] && dmask[j])) ? dmax : dmax_gap;
                    if (lim <= 0.0f)
                    {
                        continue;
                    }
                    float diff = w[i] - w[j];
                    if (diff > lim)
                    {
                        float ex = diff - lim;
                        if (ex > max_ex) max_ex = ex;
                        float h = 0.5f * ex;
                        w[i] -= h;
                        w[j] += h;
                    }
                    else if (diff < -lim)
                    {
                        float ex = -diff - lim;
                        if (ex > max_ex) max_ex = ex;
                        float h = 0.5f * ex;
                        w[i] += h;
                        w[j] -= h;
                    }
                }
            }
        }
        if (max_ex <= tol)
        {
            break;
        }
    }
    return 1;
}

static void dmps_poll_diff_mask(DMPS_CTX *ctx)
{
    const char *mask_name = ctx->cfg.clip_diff_mask;
    if (mask_name[0] == '\0' || strcmp(mask_name, "none") == 0 || strcmp(mask_name, "null") == 0)
    {
        return;
    }
    if (ctx->img_dmask.ID == -1)
    {
        if ((ctx->dmask_probe_cnt++ & 63ULL) != 0ULL)
        {
            return;
        }
        const char *shmdir = getenv("MILK_SHM_DIR");
        if (shmdir == NULL || shmdir[0] == '\0')
        {
            shmdir = "/milk/shm";
        }
        char sm_path[512];
        snprintf(sm_path, sizeof(sm_path), "%s/%s.im.shm", shmdir, mask_name);
        if (access(sm_path, R_OK) != 0)
        {
            return;
        }
        if (read_sharedmem_image(mask_name, dcimg, dcnimg) == -1)
        {
            return;
        }
        ctx->img_dmask = imgid_make_from_name(mask_name);
        resolveIMGID(&ctx->img_dmask, ERRMODE_NULL, dcimg, dcnimg);
        if (ctx->img_dmask.ID == -1)
        {
            return;
        }
        ctx->last_dmask_cnt0 = UINT64_MAX;
    }
    IMAGE *im = ctx->img_dmask.im;
    if (im == NULL || im->md->datatype != _DATATYPE_FLOAT ||
        (uint64_t) im->md->nelement != ctx->n_dm)
    {
        return;
    }
    if (ctx->has_diff_mask && im->md->cnt0 == ctx->last_dmask_cnt0)
    {
        return;
    }
    const uint8_t *act = ctx->kern.afwd_active;
    for (uint64_t i = 0; i < ctx->n_dm; i++)
    {
        uint8_t on        = (im->array.F[i] > 0.5f) ? 1u : 0u;
        ctx->diff_mask[i] = (act != NULL) ? (uint8_t) (on & act[i]) : on;
    }
    ctx->last_dmask_cnt0 = im->md->cnt0;
    ctx->has_diff_mask   = 1;
}

void dmps_refresh_static_base(DMPS_CTX *ctx, int use_static, int apply_slew)
{
    const DMPS_CFG *cfg = &ctx->cfg;
    memcpy(ctx->w_feas, ctx->w_des, sizeof(float) * ctx->n_dm);
    int diff_hit = 0;
    int slew_hit = 0;
    if (use_static && ctx->kern.has_s_stat && ctx->kern.s_stat != NULL)
    {
        if (cfg->clip_enable != 0 && cfg->clip_diff_max > 0.0f)
        {
            dmps_poll_diff_mask(ctx);
            const int want_mask = (cfg->clip_diff_mask[0] != '\0' &&
                                   strcmp(cfg->clip_diff_mask, "none") != 0 &&
                                   strcmp(cfg->clip_diff_mask, "null") != 0);
            const float dgap =
                (cfg->clip_diff_gap > 0.0f) ? cfg->clip_diff_gap : (2.0f * cfg->clip_diff_max);
            if (!want_mask)
            {
                diff_hit = dmps_project_diff_limit(
                    ctx->w_feas, ctx->dmx, ctx->dmy, ctx->kern.afwd_active, NULL,
                    cfg->clip_diff_max, cfg->clip_diff_max, 24u);
            }
            else if (ctx->has_diff_mask)
            {
                diff_hit = dmps_project_diff_limit(
                    ctx->w_feas, ctx->dmx, ctx->dmy, ctx->kern.afwd_active, ctx->diff_mask,
                    cfg->clip_diff_max, dgap, 24u);
            }
        }
        memcpy(ctx->w_stat_feas, ctx->w_feas, sizeof(float) * ctx->n_dm);
        if (apply_slew && cfg->clip_enable != 0 && cfg->clip_slew_max > 0.0f && ctx->w_slew != NULL)
        {
            const float    smax = cfg->clip_slew_max;
            const uint8_t *act  = ctx->kern.afwd_active;
            for (uint64_t i = 0; i < ctx->n_dm; i++)
            {
                if (act != NULL && !act[i])
                {
                    ctx->w_slew[i] = ctx->w_feas[i];
                    continue;
                }
                float dw = ctx->w_feas[i] - ctx->w_slew[i];
                if (dw > smax)
                {
                    ctx->w_feas[i] = ctx->w_slew[i] + smax;
                    slew_hit       = 1;
                }
                else if (dw < -smax)
                {
                    ctx->w_feas[i] = ctx->w_slew[i] - smax;
                    slew_hit       = 1;
                }
                ctx->w_slew[i] = ctx->w_feas[i];
            }
        }
        else if (ctx->w_slew != NULL)
        {
            memcpy(ctx->w_slew, ctx->w_feas, sizeof(float) * ctx->n_dm);
        }
        ctx->w_diff_clipped = diff_hit;
        ctx->w_feas_clipped = (diff_hit || slew_hit) ? 1 : 0;
        ctx->slew_pending   = slew_hit;
        dmps_apply_stencil(ctx->kern.s_stat, ctx->kern.sstat_rad, ctx->kern.sstat_nb, ctx->dmx,
                           ctx->dmy, ctx->w_feas, ctx->u_base);
    }
    else
    {
        memcpy(ctx->w_stat_feas, ctx->w_des, sizeof(float) * ctx->n_dm);
        if (ctx->w_slew != NULL)
        {
            memcpy(ctx->w_slew, ctx->w_des, sizeof(float) * ctx->n_dm);
        }
        ctx->w_diff_clipped = 0;
        ctx->w_feas_clipped = 0;
        ctx->slew_pending   = 0;
        memcpy(ctx->u_base, ctx->w_des, sizeof(float) * ctx->n_dm);
    }
}

void dmps_solve_actual_opd(DMPS_CTX *ctx, int any_stat_clip, int use_static)
{
    const DMPS_CFG *cfg  = &ctx->cfg;
    const uint64_t  n_dm = ctx->n_dm;
    float          *w    = ctx->w_actual;
    const float    *b    = ctx->f_eq_act;
    const float    *wf   = ctx->w_feas;

    if (!use_static || (!ctx->kern.has_s_stat && !ctx->kern.has_a_fwd))
    {
        memcpy(w, b, sizeof(float) * n_dm);
        ctx->obs_iters = 0u;
        ctx->obs_warm  = 1;
        return;
    }

    const uint8_t *act = ctx->kern.afwd_active;
    if ((!any_stat_clip && !ctx->kern.sstat_differs) || cfg->obs_maxiter == 0u)
    {
        for (uint64_t i = 0; i < n_dm; i++)
        {
            w[i] = (act != NULL && !act[i]) ? 0.0f : wf[i];
        }
        ctx->obs_iters = 0u;
        ctx->obs_warm  = 1;
        return;
    }

    /* Warm-started Jacobi-preconditioned CG solving A_FWD * w = f_eq_act */
    const float   *af   = ctx->kern.has_a_fwd ? ctx->kern.a_fwd : ctx->kern.s_stat;
    const uint32_t frad = ctx->kern.has_a_fwd ? ctx->kern.afwd_rad : ctx->kern.sstat_rad;
    const uint32_t fnb  = ctx->kern.has_a_fwd ? ctx->kern.afwd_nb : ctx->kern.sstat_nb;
    const float   *invd = ctx->kern.afwd_inv_diag;
    float         *r    = ctx->obs_r;
    float         *z    = ctx->obs_z;
    float         *p    = ctx->obs_p;
    float         *ap   = ctx->obs_ap;

    if (!ctx->obs_warm)
    {
        for (uint64_t i = 0; i < n_dm; i++)
        {
            w[i] = (act != NULL && !act[i]) ? 0.0f : wf[i];
        }
        ctx->obs_warm = 1;
    }

    dmps_apply_stencil(af, frad, fnb, ctx->dmx, ctx->dmy, w, ap);
    double bn2 = 0.0;
    double rr  = 0.0;
    double rz  = 0.0;
    for (uint64_t i = 0; i < n_dm; i++)
    {
        const float bi = (act != NULL && !act[i]) ? 0.0f : b[i];
        const float ri = bi - ap[i];
        const float zi = (invd != NULL) ? (invd[i] * ri) : ri;
        r[i]           = ri;
        z[i]           = zi;
        p[i]           = zi;
        bn2           += (double) bi * (double) bi;
        rr            += (double) ri * (double) ri;
        rz            += (double) ri * (double) zi;
    }

    uint32_t it_done = 0u;
    if (bn2 > 1.0e-24)
    {
        const double tol  = (cfg->obs_tol > 1.0e-7f) ? (double) cfg->obs_tol : 1.0e-7;
        const double tol2 = tol * tol * bn2;
        for (uint32_t it = 0; it < cfg->obs_maxiter && rr > tol2; it++)
        {
            dmps_apply_stencil(af, frad, fnb, ctx->dmx, ctx->dmy, p, ap);
            double pap = 0.0;
            for (uint64_t i = 0; i < n_dm; i++)
            {
                pap += (double) p[i] * (double) ap[i];
            }
            if (pap <= 1.0e-30)
            {
                break;
            }
            const float alpha  = (float) (rz / pap);
            double      rr_new = 0.0;
            double      rz_new = 0.0;
            for (uint64_t i = 0; i < n_dm; i++)
            {
                w[i]          += alpha * p[i];
                const float ri = r[i] - alpha * ap[i];
                const float zi = (invd != NULL) ? (invd[i] * ri) : ri;
                r[i]           = ri;
                z[i]           = zi;
                rr_new        += (double) ri * (double) ri;
                rz_new        += (double) ri * (double) zi;
            }
            it_done++;
            if (rr_new <= tol2 || fabs(rz) <= 1.0e-30)
            {
                rr = rr_new;
                break;
            }
            const float beta = (float) (rz_new / rz);
            for (uint64_t i = 0; i < n_dm; i++)
            {
                p[i] = z[i] + beta * p[i];
            }
            rr = rr_new;
            rz = rz_new;
        }
    }
    else
    {
        memset(w, 0, sizeof(float) * n_dm);
    }

    if (act != NULL)
    {
        for (uint64_t i = 0; i < n_dm; i++)
        {
            if (!act[i])
            {
                w[i] = 0.0f;
            }
        }
    }
    ctx->obs_iters = it_done;
}
