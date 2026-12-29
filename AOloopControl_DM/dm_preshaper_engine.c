// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    dm_preshaper_engine.c
 * @brief   Look-ahead ring buffer ingest, synthesis, rail clipping & SHM publish engine
 */

#include <math.h>
#include <stdint.h>
#include <string.h>
#include <time.h>
#ifdef _OPENMP
#    include <omp.h>
#endif

#include "dm_preshaper_internal.h"

void dmps_clear_ring(DMPS_CTX *ctx)
{
    const size_t slot_len = (ctx->kern.kmode >= 2u) ? (size_t) ctx->n_dm : (size_t) ctx->kern.n_in;
    memset(ctx->ring, 0, sizeof(float) * ctx->m_ring * slot_len);
    memset(ctx->r_cur, 0, sizeof(float) * slot_len);
    ctx->r_cur_nz   = 0;
    ctx->head       = 0;
    ctx->active_rem = 0;
}

void dmps_publish_out(DMPS_CTX    *ctx,
                      const float *f_eq,
                      const float *f_dyn,
                      int          apply_clip,
                      int          use_static,
                      int          post_sem)
{
    const DMPS_CFG *cfg     = &ctx->cfg;
    IMAGE          *im      = ctx->img_out.im;
    uint64_t        n_dm    = ctx->n_dm;
    float          *feq_act = ctx->f_eq_act;
    uint64_t        sat_cnt = 0;

    im->md->write = 1;
    if (apply_clip)
    {
        const float vmin     = cfg->clip_min;
        const float vmax     = cfg->clip_max;
        const int   prio_dyn = (cfg->clip_prio_dyn != 0);
        uint64_t    clips    = 0;
        for (uint64_t i = 0; i < n_dm; i++)
        {
            float fe      = f_eq[i];
            float fa      = fe;
            int   clipped = 0;
            if (fa < vmin)
            {
                fa = vmin;
                sat_cnt++;
                clipped = 1;
            }
            else if (fa > vmax)
            {
                fa = vmax;
                sat_cnt++;
                clipped = 1;
            }
            feq_act[i] = fa;

            float fd = (f_dyn != NULL) ? f_dyn[i] : 0.0f;
            float v  = prio_dyn ? (fa + fd) : (fe + fd);
            if (v < vmin)
            {
                v       = vmin;
                clipped = 1;
            }
            else if (v > vmax)
            {
                v       = vmax;
                clipped = 1;
            }
            if (clipped)
            {
                clips++;
            }
            im->array.F[i] = v;
        }
        if (post_sem)
        {
            ctx->clip_cnt += clips;
        }
    }
    else
    {
        memcpy(feq_act, f_eq, sizeof(float) * n_dm);
        if (f_dyn != NULL)
        {
            for (uint64_t i = 0; i < n_dm; i++)
            {
                im->array.F[i] = f_eq[i] + f_dyn[i];
            }
        }
        else
        {
            memcpy(im->array.F, f_eq, sizeof(float) * n_dm);
        }
    }

    clock_gettime(CLOCK_REALTIME, &im->md->writetime);
    im->md->atime = im->md->writetime;
    if (post_sem)
    {
        im->md->cnt0++;
    }
    im->md->write = 0;
    if (post_sem)
    {
        ImageStreamIO_sempost(im, -1);
        ctx->out_cnt++;
    }

    ctx->sat_act_cnt = sat_cnt;
    if (post_sem && sat_cnt > 0u)
    {
        ctx->sat_frames++;
    }
    if (post_sem && ctx->w_diff_clipped)
    {
        ctx->diff_clip_frames++;
    }

    /* Off DM hardware critical path: compute & publish realized-OPD feedback & atomic deficit */
    if (ctx->use_actual || ctx->use_deficit)
    {
        dmps_solve_actual_opd(ctx, (sat_cnt > 0u) ? 1 : 0, use_static);

        const uint8_t *act = ctx->kern.afwd_active;
        float          pkd = 0.0f;
        for (uint64_t i = 0; i < n_dm; i++)
        {
            if (use_static && act != NULL && !act[i])
            {
                continue;
            }
            /* Static infeasibility (rail + clip_diff), excluding transient slew-ramp lag */
            float d = fabsf((ctx->w_actual[i] - ctx->w_feas[i]) +
                            (ctx->w_stat_feas[i] - ctx->w_des[i]));
            if (d > pkd)
            {
                pkd = d;
            }
        }
        if (pkd > ctx->peak_deficit_um)
        {
            ctx->peak_deficit_um = pkd;
        }

        struct timespec ts_fb;
        clock_gettime(CLOCK_REALTIME, &ts_fb);

        if (ctx->use_actual)
        {
            IMAGE *ima         = ctx->img_actual.im;
            ima->md->write     = 1;
            memcpy(ima->array.F, ctx->w_actual, sizeof(float) * n_dm);
            ima->md->writetime = ts_fb;
            ima->md->atime     = ts_fb;
            if (post_sem)
            {
                ima->md->cnt0++;
            }
            ima->md->write = 0;
            if (post_sem)
            {
                ImageStreamIO_sempost(ima, -1);
            }
        }

        if (ctx->use_deficit)
        {
            IMAGE *imd     = ctx->img_deficit.im;
            imd->md->write = 1;
            if (ctx->obs_iters == 0u && sat_cnt == 0u && !ctx->w_diff_clipped)
            {
                memset(imd->array.F, 0, sizeof(float) * n_dm);
            }
            else
            {
                for (uint64_t i = 0; i < n_dm; i++)
                {
                    if (use_static && act != NULL && !act[i])
                    {
                        imd->array.F[i] = 0.0f;
                    }
                    else
                    {
                        imd->array.F[i] = (ctx->w_actual[i] - ctx->w_feas[i]) +
                                          (ctx->w_stat_feas[i] - ctx->w_des[i]);
                    }
                }
            }
            imd->md->writetime = ts_fb;
            imd->md->atime     = ts_fb;
            if (post_sem)
            {
                imd->md->cnt0++;
            }
            imd->md->write = 0;
            if (post_sem)
            {
                ImageStreamIO_sempost(imd, -1);
            }
        }
    }
}

static void dmps_schedule_kmode4(DMPS_CTX *ctx, const float *du, float gain, int mid_tick)
{
    /* Per-actuator spatially-varying local-stencil MIMO gather:
     * c_hw [m_hw, n_dm, n_nb], ring [m_ring, n_dm].
     * Build row non-zero mask so sparse pokes skip empty rows cleanly. */
    const uint64_t n_dm   = ctx->n_dm;
    const uint32_t m_hw   = ctx->m_hw;
    const uint32_t m_ring = ctx->m_ring;
    const uint32_t head   = ctx->head;
    const int      dmx_i  = (int) ctx->dmx;
    const int      dmy_i  = (int) ctx->dmy;
    const int      rad_i  = (int) ctx->kern.stencil_rad;
    const int      side   = 2 * rad_i + 1;
    const uint32_t n_nb   = ctx->kern.stencil_nb;
    uint8_t       *rnz    = ctx->row_nz;

    for (int jy = 0; jy < dmy_i; jy++)
    {
        uint8_t      nz   = 0;
        const float *drow = &du[(size_t) jy * (size_t) dmx_i];
        for (int jx = 0; jx < dmx_i; jx++)
        {
            if (fabsf(drow[jx]) > 1.0e-12f)
            {
                nz = 1;
                break;
            }
        }
        rnz[jy] = nz;
    }

#ifdef _OPENMP
#    pragma omp parallel for schedule(static) if ((size_t) m_hw * (size_t) n_dm * n_nb > 32768u)
#endif
    for (uint32_t k = 0; k < m_hw; k++)
    {
        float       *dst = (mid_tick && k == 0u)
                               ? ctx->r_cur
                               : &ctx->ring[(size_t) ((head + (mid_tick ? (k - 1u) : k)) % m_ring) *
                                            n_dm];
        const float *ck  = &ctx->c_hw[(size_t) k * n_dm * n_nb];

        for (int iy = 0; iy < dmy_i; iy++)
        {
            const int dy0 = (iy - rad_i < 0) ? -iy : -rad_i;
            const int dy1 = (iy + rad_i >= dmy_i) ? (dmy_i - 1 - iy) : rad_i;
            int       any = 0;
            for (int dy = dy0; dy <= dy1; dy++)
            {
                if (rnz[iy + dy])
                {
                    any = 1;
                    break;
                }
            }
            if (!any)
            {
                continue;
            }
            for (int ix = 0; ix < dmx_i; ix++)
            {
                const size_t i_dm = (size_t) iy * (size_t) dmx_i + (size_t) ix;
                const float *w    = &ck[i_dm * n_nb];
                const int    dx0  = (ix - rad_i < 0) ? -ix : -rad_i;
                const int    dx1  = (ix + rad_i >= dmx_i) ? (dmx_i - 1 - ix) : rad_i;
                float        acc  = 0.0f;
                for (int dy = dy0; dy <= dy1; dy++)
                {
                    const int jy = iy + dy;
                    if (!rnz[jy])
                    {
                        continue;
                    }
                    const float *wrow = &w[(size_t) (dy + rad_i) * (size_t) side + (size_t) rad_i];
                    const float *drow = &du[(size_t) jy * (size_t) dmx_i + (size_t) ix];
                    for (int dx = dx0; dx <= dx1; dx++)
                    {
                        acc += wrow[dx] * drow[dx];
                    }
                }
                dst[i_dm] += gain * acc;
            }
        }
    }
}

static void dmps_schedule_modal(DMPS_CTX *ctx, const float *du, float gain, int mid_tick)
{
    /* Modal / Subspace MIMO (kmode=0) or Decoupled Modal SISO (kmode=1) */
    const uint64_t n_dm   = ctx->n_dm;
    const uint32_t m_hw   = ctx->m_hw;
    const uint32_t m_ring = ctx->m_ring;
    const uint32_t head   = ctx->head;
    const uint32_t n_in   = ctx->kern.n_in;
    const float   *p_pinv = ctx->kern.p_pinv;
    float         *dc     = ctx->dc;

    for (uint32_t m = 0; m < n_in; m++)
    {
        const float *prow = &p_pinv[(size_t) m * n_dm];
        float        sum  = 0.0f;
#pragma omp simd reduction(+ : sum)
        for (uint64_t i = 0; i < n_dm; i++)
        {
            sum += prow[i] * du[i];
        }
        dc[m] = sum;
    }

    if (ctx->kern.kmode == 0u)
    {
        for (uint32_t k = 0; k < m_hw; k++)
        {
            float       *dst  = (mid_tick && k == 0u)
                                    ? ctx->r_cur
                                    : &ctx->ring[(size_t) ((head + (mid_tick ? (k - 1u) : k)) %
                                                           m_ring) *
                                                 n_in];
            const float *c_bl = &ctx->c_hw[(size_t) k * n_in * n_in];
            for (uint32_t r = 0; r < n_in; r++)
            {
                const float *crow = &c_bl[(size_t) r * n_in];
                float        acc  = 0.0f;
#pragma omp simd reduction(+ : acc)
                for (uint32_t c = 0; c < n_in; c++)
                {
                    acc += crow[c] * dc[c];
                }
                dst[r] += gain * acc;
            }
        }
    }
    else
    {
        for (uint32_t k = 0; k < m_hw; k++)
        {
            float       *dst  = (mid_tick && k == 0u)
                                    ? ctx->r_cur
                                    : &ctx->ring[(size_t) ((head + (mid_tick ? (k - 1u) : k)) %
                                                           m_ring) *
                                                 n_in];
            const float *c_bl = &ctx->c_hw[(size_t) k * n_in * n_in];
            for (uint32_t r = 0; r < n_in; r++)
            {
                dst[r] += gain * c_bl[(size_t) r * n_in + r] * dc[r];
            }
        }
    }
}

int dmps_ingest_input(DMPS_CTX *ctx, int mid_tick)
{
    const DMPS_CFG *cfg    = &ctx->cfg;
    const IMAGE    *imin   = ctx->img_in.im;
    const int       new_in = (imin->md->cnt0 != ctx->last_in_cnt0);
    if (!new_in && !ctx->slew_pending)
    {
        return 0;
    }
    const uint64_t n_dm = ctx->n_dm;
    if (new_in)
    {
        ctx->last_in_cnt0 = imin->md->cnt0;
        ctx->in_cnt++;
        memcpy(ctx->w_des, imin->array.F, sizeof(float) * n_dm);
    }

    const int use_static = (cfg->enable != 0 && cfg->static_enable != 0 && ctx->kern.has_s_stat);
    dmps_refresh_static_base(ctx, use_static, 1);

    const float *base   = ctx->u_base;
    float       *prev   = ctx->u_prev;
    float       *du     = ctx->du;
    float        max_du = 0.0f;
    for (uint64_t i = 0; i < n_dm; i++)
    {
        float v = base[i];
        float d = v - prev[i];
        prev[i] = v;
        du[i]   = d;
        float a = fabsf(d);
        if (a > max_du)
        {
            max_du = a;
        }
    }

    if (!cfg->enable || fabsf(cfg->gain) < 1.0e-7f || max_du < 1.0e-12f)
    {
        return 1;
    }

    const float    gain   = cfg->gain;
    const uint32_t m_hw   = ctx->m_hw;
    const uint32_t m_ring = ctx->m_ring;
    const uint32_t head   = ctx->head;

    if (ctx->kern.kmode == 2u)
    {
        /* Uniform broadcast SISO: ring [m_ring x n_dm] */
        for (uint32_t k = 0; k < m_hw; k++)
        {
            const float w = gain * ctx->c_hw[k];
            if (fabsf(w) < 1.0e-12f)
            {
                continue;
            }
            float *dst = (mid_tick && k == 0u)
                             ? ctx->r_cur
                             : &ctx->ring[(size_t) ((head + (mid_tick ? (k - 1u) : k)) % m_ring) *
                                          n_dm];
#pragma omp simd
            for (uint64_t i = 0; i < n_dm; i++)
            {
                dst[i] += w * du[i];
            }
        }
    }
    else if (ctx->kern.kmode == 3u)
    {
        /* Per-actuator diagonal SISO: c_hw [m_hw x n_dm], ring [m_ring x n_dm] */
        for (uint32_t k = 0; k < m_hw; k++)
        {
            float       *dst = (mid_tick && k == 0u)
                                   ? ctx->r_cur
                                   : &ctx->ring[(size_t) ((head + (mid_tick ? (k - 1u) : k)) %
                                                          m_ring) *
                                                n_dm];
            const float *ck  = &ctx->c_hw[(size_t) k * n_dm];
#pragma omp simd
            for (uint64_t i = 0; i < n_dm; i++)
            {
                dst[i] += gain * ck[i] * du[i];
            }
        }
    }
    else if (ctx->kern.kmode == 4u)
    {
        dmps_schedule_kmode4(ctx, du, gain, mid_tick);
    }
    else
    {
        dmps_schedule_modal(ctx, du, gain, mid_tick);
    }

    if (mid_tick)
    {
        ctx->r_cur_nz = 1;
        /* Tap 0 is in r_cur; schedule m_hw - 1 future taps + 1 trailing zero slot. */
        if (ctx->active_rem < m_hw)
        {
            ctx->active_rem = m_hw;
        }
    }
    else
    {
        /* Schedule m_hw correction ticks + 1 trailing zero-slot tick to settle cleanly to u_base */
        ctx->active_rem = m_ring;
    }
    return 1;
}

void dmps_render_rcur(DMPS_CTX *ctx, int post_sem)
{
    const DMPS_CFG *cfg  = &ctx->cfg;
    const uint64_t  n_dm = ctx->n_dm;

    if (!cfg->enable)
    {
        if (ctx->prev_enable)
        {
            dmps_clear_ring(ctx);
            dmps_refresh_static_base(ctx, 0, 0);
            memcpy(ctx->u_prev, ctx->u_base, sizeof(float) * n_dm);
            ctx->prev_enable        = 0;
            ctx->prev_static_enable = 0;
        }
        dmps_publish_out(ctx, ctx->u_base, NULL, cfg->clip_enable, 0, post_sem);
        return;
    }

    const int use_static = (cfg->static_enable != 0 && ctx->kern.has_s_stat);
    if (!ctx->prev_enable || ctx->prev_static_enable != use_static)
    {
        dmps_clear_ring(ctx);
        dmps_refresh_static_base(ctx, use_static, 0);
        memcpy(ctx->u_prev, ctx->u_base, sizeof(float) * n_dm);
        ctx->prev_enable        = 1;
        ctx->prev_static_enable = use_static;
    }

    if (!ctx->r_cur_nz)
    {
        dmps_publish_out(ctx, ctx->u_base, NULL, cfg->clip_enable, use_static, post_sem);
        return;
    }

    float *f_dyn = ctx->u_out;
    float  pk    = 0.0f;
    if (ctx->kern.kmode >= 2u)
    {
        const float *rslot = ctx->r_cur;
        for (uint64_t i = 0; i < n_dm; i++)
        {
            float c  = rslot[i];
            f_dyn[i] = c;
            float a  = fabsf(c);
            if (a > pk)
            {
                pk = a;
            }
        }
    }
    else
    {
        const uint32_t n_in  = ctx->kern.n_in;
        const float   *p_fwd = ctx->kern.p_fwd;
        const float   *rslot = ctx->r_cur;
        memset(f_dyn, 0, sizeof(float) * n_dm);

        for (uint32_t m = 0; m < n_in; m++)
        {
            const float coeff = rslot[m];
            if (fabsf(coeff) < 1.0e-12f)
            {
                continue;
            }
            const float *prow = &p_fwd[(size_t) m * n_dm];
#pragma omp simd
            for (uint64_t i = 0; i < n_dm; i++)
            {
                f_dyn[i] += coeff * prow[i];
            }
        }
        for (uint64_t i = 0; i < n_dm; i++)
        {
            float a = fabsf(f_dyn[i]);
            if (a > pk)
            {
                pk = a;
            }
        }
    }

    if (pk > ctx->peak_corr)
    {
        ctx->peak_corr = pk;
    }
    dmps_publish_out(ctx, ctx->u_base, f_dyn, cfg->clip_enable, use_static, post_sem);
}

void dmps_emit_tick(DMPS_CTX *ctx)
{
    const DMPS_CFG *cfg        = &ctx->cfg;
    const uint64_t  n_dm       = ctx->n_dm;
    const size_t    slot_len   = (ctx->kern.kmode >= 2u) ? (size_t) n_dm : (size_t) ctx->kern.n_in;
    const int       use_static = (cfg->enable != 0 && cfg->static_enable != 0 &&
                                  ctx->kern.has_s_stat);

    if (cfg->enable && ctx->prev_enable && ctx->prev_static_enable == use_static)
    {
        if (ctx->active_rem > 0u)
        {
            const uint32_t slot = ctx->head;
            ctx->head           = (ctx->head + 1u) % ctx->m_ring;
            ctx->active_rem--;
            float *rslot = &ctx->ring[(size_t) slot * slot_len];
            memcpy(ctx->r_cur, rslot, sizeof(float) * slot_len);
            memset(rslot, 0, sizeof(float) * slot_len);
            ctx->r_cur_nz = 1;
        }
        else if (ctx->r_cur_nz)
        {
            memset(ctx->r_cur, 0, sizeof(float) * slot_len);
            ctx->r_cur_nz = 0;
        }
    }

    dmps_render_rcur(ctx, 1);
}
