// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    measure_dyn_resp_acq.c
 * @brief   Real-time WFS frame reader, DM publisher, baseline ring buffer,
 *          sub-frame stroboscopic poke transition engine, and WFS frame-rate
 *          measurement for cacaoac-measdynresp.
 */

#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#ifdef _OPENMP
#    include <omp.h>
#endif

#include "measure_dyn_resp_internal.h"

/* ================================================================
 * 1.  TYPED STREAM READ / DM PUBLISH HELPERS
 * ============================================================= */

int mdr_read_wfs_frame(const IMAGE    *im,
                       const uint64_t *out_idx,
                       uint64_t        n_out,
                       int             norm_flag,
                       float          *dst)
{
    switch (im->md->datatype)
    {
        case _DATATYPE_FLOAT:
            for (uint64_t i = 0; i < n_out; i++)
            {
                dst[i] = im->array.F[out_idx[i]];
            }
            break;
        case _DATATYPE_DOUBLE:
            for (uint64_t i = 0; i < n_out; i++)
            {
                dst[i] = (float) im->array.D[out_idx[i]];
            }
            break;
        case _DATATYPE_UINT16:
            for (uint64_t i = 0; i < n_out; i++)
            {
                dst[i] = (float) im->array.UI16[out_idx[i]];
            }
            break;
        case _DATATYPE_INT16:
            for (uint64_t i = 0; i < n_out; i++)
            {
                dst[i] = (float) im->array.SI16[out_idx[i]];
            }
            break;
        case _DATATYPE_UINT32:
            for (uint64_t i = 0; i < n_out; i++)
            {
                dst[i] = (float) im->array.UI32[out_idx[i]];
            }
            break;
        case _DATATYPE_INT32:
            for (uint64_t i = 0; i < n_out; i++)
            {
                dst[i] = (float) im->array.SI32[out_idx[i]];
            }
            break;
        case _DATATYPE_UINT64:
            for (uint64_t i = 0; i < n_out; i++)
            {
                dst[i] = (float) im->array.UI64[out_idx[i]];
            }
            break;
        case _DATATYPE_INT64:
            for (uint64_t i = 0; i < n_out; i++)
            {
                dst[i] = (float) im->array.SI64[out_idx[i]];
            }
            break;
        default:
            return -1;
    }

    if (norm_flag)
    {
        double sum = 0.0;
        for (uint64_t i = 0; i < n_out; i++)
        {
            sum += (double) dst[i];
        }
        if (fabs(sum) > 1.0e-20)
        {
            float inv = (float) (1.0 / sum);
            for (uint64_t i = 0; i < n_out; i++)
            {
                dst[i] *= inv;
            }
        }
    }
    return 0;
}

void mdr_publish_dm(PROCESSINFO *processinfo,
                    IMGID       *imgin,
                    const float *pattern,
                    float        scale,
                    uint64_t     n_dm,
                    uint64_t     cnt1_tag)
{
    imgin->md->write = 1;
    float *dst       = imgin->im->array.F;
    if (pattern == NULL || scale == 0.0f)
    {
        memset(dst, 0, sizeof(float) * n_dm);
    }
    else
    {
        for (uint64_t i = 0; i < n_dm; i++)
        {
            dst[i] = scale * pattern[i];
        }
    }
    imgin->md->cnt1 = cnt1_tag;
    processinfo_update_output_stream(processinfo, imgin->im, NULL);
}

/* ================================================================
 * 2.  CORE TRANSITION ENGINE & WFS FRAME-RATE MEASUREMENT
 * ============================================================= */

static void mdr_push_pre_ring(MDR_CTX *ctx, const float *frame)
{
    memcpy(&ctx->pre_ring[(size_t) ctx->pre_head * ctx->n_out], frame, sizeof(float) * ctx->n_out);
    ctx->pre_head = (ctx->pre_head + 1u) % ctx->n_prefr;
}

static void mdr_compute_baseline(MDR_CTX *ctx)
{
    const uint64_t n_out = ctx->n_out;
    const uint32_t n_pre = ctx->n_prefr;
    const float    inv   = 1.0f / (float) n_pre;

    memset(ctx->base_vec, 0, sizeof(float) * n_out);
    for (uint32_t p = 0; p < n_pre; p++)
    {
        const float *src = &ctx->pre_ring[(size_t) p * n_out];
        for (uint64_t i = 0; i < n_out; i++)
        {
            ctx->base_vec[i] += src[i];
        }
    }
    for (uint64_t i = 0; i < n_out; i++)
    {
        ctx->base_vec[i] *= inv;
    }

    uint32_t latest = (ctx->pre_head + n_pre - 1u) % n_pre;
    memcpy(ctx->k0_vec, &ctx->pre_ring[(size_t) latest * n_out], sizeof(float) * n_out);
}

static int mdr_wait_next_wfs(MDR_CTX *ctx, int track_drops)
{
    int rc = mdr_semwait_timeout(ctx->imgout.im, ctx->sem_out, 2.0, ctx->processinfo);
    if (rc != 0)
    {
        return rc;
    }
    uint64_t t_now    = mdr_now_ns();
    uint64_t cnt0_now = ctx->imgout.md->cnt0;

    if (mdr_read_wfs_frame(ctx->imgout.im, ctx->out_idx, ctx->n_out, ctx->normalize,
                           ctx->cur_vec) != 0)
    {
        return -1;
    }

    if (track_drops && ctx->last_wfs_t_ns != 0)
    {
        uint64_t dcnt = (cnt0_now >= ctx->last_cnt0) ? (cnt0_now - ctx->last_cnt0) : 1ULL;
        double   dt   = (double) (t_now - ctx->last_wfs_t_ns);
        if (dcnt > 1ULL)
        {
            ctx->dropped_frames += (dcnt - 1ULL);
        }
        else if (!ctx->use_lockstep && ctx->t_live_ns > 0.0 && dt > 1.6 * ctx->t_live_ns)
        {
            ctx->dropped_frames++;
        }
        else if (!ctx->use_lockstep && dt > 0.90 * ctx->t_live_ns && dt < 1.10 * ctx->t_live_ns)
        {
            ctx->t_live_ns = 0.99 * ctx->t_live_ns + 0.01 * dt;
        }
    }

    ctx->last_wfs_t_ns = t_now;
    ctx->last_cnt0     = cnt0_now;
    mdr_push_pre_ring(ctx, ctx->cur_vec);
    return 0;
}

static void mdr_accum_sample(MDR_CTX     *ctx,
                             uint32_t     mode_idx,
                             int          q,
                             double       tau_s,
                             const float *frame,
                             float        step_ampl,
                             float        asym_sign)
{
    if (q < 0 || (uint32_t) q >= ctx->n_t)
    {
        return;
    }
    const uint64_t n_out = ctx->n_out;
    const size_t   bin   = (size_t) q * ctx->n_in + mode_idx;
    float         *dst   = &ctx->acc[bin * n_out];
    const float   *base  = ctx->base_vec;

#pragma omp simd
    for (uint64_t i = 0; i < n_out; i++)
    {
        dst[i] += step_ampl * (frame[i] - base[i]);
    }

    const double w_samp = (double) step_ampl * (double) step_ampl;

    if (ctx->asym_acc != NULL && asym_sign != 0.0f)
    {
        float      *adst = &ctx->asym_acc[bin * n_out];
        const float w    = asym_sign * step_ampl;
#pragma omp simd
        for (uint64_t i = 0; i < n_out; i++)
        {
            adst[i] += w * (frame[i] - base[i]);
        }
        if (ctx->asym_wsum != NULL)
        {
            ctx->asym_wsum[bin] += (double) asym_sign * w_samp;
        }
    }

    ctx->wsum[bin] += w_samp;
    ctx->tsum[bin] += tau_s;
    ctx->cnt[bin]  += 1u;
}

int mdr_settle_state(MDR_CTX     *ctx,
                     const float *pattern,
                     float        scale,
                     uint32_t     n_frames,
                     uint64_t     tag)
{
    mdr_publish_dm(ctx->processinfo, &ctx->imgin, pattern, scale, ctx->n_dm, tag);
    for (uint32_t r = 0; r < n_frames; r++)
    {
        int rc = mdr_wait_next_wfs(ctx, 0);
        if (rc != 0)
        {
            return rc;
        }
    }
    return 0;
}

int mdr_run_transition(MDR_CTX     *ctx,
                       uint32_t     mode_idx,
                       uint32_t     phase_idx,
                       const float *target_pat,
                       float        target_scale,
                       float        step_ampl,
                       float        asym_sign,
                       uint64_t     tag)
{
    mdr_compute_baseline(ctx);
    const uint64_t t_k0    = ctx->last_wfs_t_ns;
    const uint64_t cnt0_k0 = ctx->last_cnt0;
    uint64_t       t_poke  = 0;
    int            skip_ac = 0;

    if (ctx->use_lockstep)
    {
        ImageStreamIO_semflush(ctx->imgtrig.im, ctx->sem_trig);
        for (uint32_t s = 0; s < phase_idx; s++)
        {
            int rc = mdr_semwait_timeout(ctx->imgtrig.im, ctx->sem_trig, 2.0, ctx->processinfo);
            if (rc != 0)
            {
                return rc;
            }
        }
        mdr_publish_dm(ctx->processinfo, &ctx->imgin, target_pat, target_scale, ctx->n_dm, tag);
        t_poke = mdr_now_ns();
    }
    else
    {
        double frac;
        if (ctx->phaseorder == 2)
        {
            frac = mdr_rand_u01(&ctx->rng_state);
        }
        else
        {
            frac = ((double) phase_idx + 0.5) / (double) ctx->n_subfr;
        }
        uint64_t off_ns    = (uint64_t) llround(frac * ctx->t_live_ns);
        uint64_t target_ns = t_k0 + off_ns;
        mdr_sleep_until_ns(target_ns, ctx->spinus, ctx->processinfo);
        if (mdr_exit_requested(ctx->processinfo))
        {
            return -2;
        }

        /* Guard against OS sleep overrun past the next WFS arrival */
        uint64_t cnt0_pre = ctx->imgout.md->cnt0;
        if (cnt0_pre > cnt0_k0)
        {
            ctx->late_pokes++;
            skip_ac = 1;
            /* Consume already-arrived pre-poke frame so post-poke frame count stays aligned */
            if (ImageStreamIO_semtrywait(ctx->imgout.im, ctx->sem_out) == 0)
            {
                ctx->last_wfs_t_ns = mdr_now_ns();
                ctx->last_cnt0     = ctx->imgout.md->cnt0;
                if (mdr_read_wfs_frame(ctx->imgout.im, ctx->out_idx, ctx->n_out, ctx->normalize,
                                       ctx->cur_vec) == 0)
                {
                    mdr_push_pre_ring(ctx, ctx->cur_vec);
                }
            }
        }

        uint64_t t_b = mdr_now_ns();
        mdr_publish_dm(ctx->processinfo, &ctx->imgin, target_pat, target_scale, ctx->n_dm, tag);
        uint64_t t_a = mdr_now_ns();
        t_poke       = t_b + ((t_a - t_b) / 2ULL);

        if (!skip_ac)
        {
            double err_ns           = (double) t_poke - (double) target_ns;
            ctx->jitter_sq_sum_ns2 += err_ns * err_ns;
            ctx->jitter_cnt++;
        }
    }

    /* Bin pre-poke reference frame k0 into negative-lag verification bins [0 .. q0_bin-1] */
    const double dt_bin_live_s = (!ctx->use_lockstep && ctx->t_live_ns > 0.0)
                                     ? ((ctx->t_live_ns * 1.0e-9) / (double) ctx->n_subfr)
                                     : ctx->dt_bin_s;
    const double tau_scale =
        (!ctx->use_lockstep && dt_bin_live_s > 1.0e-12) ? (ctx->dt_bin_s / dt_bin_live_s) : 1.0;

    if (!skip_ac)
    {
        int    q_pre;
        double tau_pre;
        if (ctx->use_lockstep)
        {
            q_pre   = (int) ctx->q0_bin - (int) phase_idx - 1;
            tau_pre = ((double) (q_pre - (int) ctx->q0_bin) + 0.5) * ctx->dt_bin_s;
        }
        else
        {
            double tau_wall = ((double) t_k0 - (double) t_poke) * 1.0e-9;
            q_pre           = (int) floor(tau_wall / dt_bin_live_s) + (int) ctx->q0_bin;
            tau_pre         = tau_wall * tau_scale;
        }
        mdr_accum_sample(ctx, mode_idx, q_pre, tau_pre, ctx->k0_vec, step_ampl, asym_sign);
    }

    /* Stream NBhold post-poke WFS frames */
    for (uint32_t r = 1; r <= ctx->n_hold; r++)
    {
        int rc = mdr_wait_next_wfs(ctx, 1);
        if (rc != 0)
        {
            return rc;
        }

        if (!skip_ac && r <= ctx->n_respfr)
        {
            int    q;
            double tau_s;
            if (ctx->use_lockstep)
            {
                q     = (int) ctx->q0_bin + (int) (r * ctx->n_subfr) - (int) phase_idx - 1;
                tau_s = ((double) (q - (int) ctx->q0_bin) + 0.5) * ctx->dt_bin_s;
            }
            else
            {
                double tau_wall = ((double) ctx->last_wfs_t_ns - (double) t_poke) * 1.0e-9;
                q               = (int) floor(tau_wall / dt_bin_live_s) + (int) ctx->q0_bin;
                tau_s           = tau_wall * tau_scale;
            }
            mdr_accum_sample(ctx, mode_idx, q, tau_s, ctx->cur_vec, step_ampl, asym_sign);
        }
    }

    return 0;
}

int mdr_measure_wfs_rate(MDR_CTX *ctx, double wait_s, double *out_dt_s)
{
    const uint32_t max_samp = 2000;
    double        *deltas   = (double *) malloc(sizeof(double) * max_samp);
    if (deltas == NULL)
    {
        return -1;
    }

    ImageStreamIO_semflush(ctx->imgout.im, ctx->sem_out);

    /* Kickstart lockstep benches by publishing zero once */
    mdr_publish_dm(ctx->processinfo, &ctx->imgin, NULL, 0.0f, ctx->n_dm, 0);

    uint64_t t_start  = mdr_now_ns();
    uint64_t t_prev   = 0;
    uint32_t n_deltas = 0;
    uint32_t min_s    = 12;
    double   eff_wait = (wait_s > 0.05) ? wait_s : 0.25;

    while (n_deltas < max_samp)
    {
        int rc = mdr_semwait_timeout(ctx->imgout.im, ctx->sem_out, 2.0, ctx->processinfo);
        if (rc != 0)
        {
            free(deltas);
            return rc;
        }
        uint64_t t_now = mdr_now_ns();
        if (t_prev != 0)
        {
            double d = (double) (t_now - t_prev) * 1.0e-9;
            if (d > 1.0e-7)
            {
                deltas[n_deltas++] = d;
            }
        }
        t_prev = t_now;
        if (n_deltas >= min_s && ((double) (t_now - t_start) * 1.0e-9 >= eff_wait))
        {
            break;
        }
    }

    if (n_deltas < 3)
    {
        free(deltas);
        return -1;
    }

    qsort(deltas, n_deltas, sizeof(double), mdr_cmp_double_asc);
    *out_dt_s = deltas[n_deltas / 2];
    free(deltas);
    return 0;
}
