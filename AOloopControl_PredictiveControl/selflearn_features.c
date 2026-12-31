// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    selflearn_features.c
 * @brief   Online causal standardization stats, low-D regime key extraction,
 *          and zero-DC / nonlinear PyWFS regressor assembly for selflearn.
 */

#include <math.h>
#include <string.h>

#include "selflearn_internal.h"

void sl_update_running_stats(SL_ENGINE   *eng,
                             const float *wfs,
                             const float *dm,
                             const float *dol)
{
    uint32_t M = eng->M;
    eng->stat_n++;
    if (eng->stat_n <= (uint64_t) eng->cfg.key_warmup || eng->cfg.key_warmup == 0u)
    {
        double inv_n = 1.0 / (double) eng->stat_n;
        for (uint32_t m = 0; m < M; m++)
        {
            double wv = (double) wfs[m];
            double dw = wv - eng->w_mean[m];
            eng->w_mean[m] += dw * inv_n;
            eng->w_m2[m]   += dw * (wv - eng->w_mean[m]);
            if (eng->stat_n >= 8)
            {
                double v     = eng->w_m2[m] / (double) (eng->stat_n - 1);
                eng->w_sd[m] = sqrt(v > 1.0e-10 ? v : 1.0e-10);
            }

            double dv = (double) dol[m];
            double dd = dv - eng->dol_mean[m];
            eng->dol_mean[m] += dd * inv_n;
            eng->dol_m2[m]   += dd * (dv - eng->dol_mean[m]);
            if (eng->stat_n >= 8)
            {
                double v       = eng->dol_m2[m] / (double) (eng->stat_n - 1);
                eng->dol_sd[m] = sqrt(v > 1.0e-10 ? v : 1.0e-10);
            }

            if (dm != NULL)
            {
                double mv  = (double) dm[m];
                double ddm = mv - eng->dm_mean[m];
                eng->dm_mean[m] += ddm * inv_n;
                eng->dm_m2[m]   += ddm * (mv - eng->dm_mean[m]);
                if (eng->stat_n >= 8)
                {
                    double v      = eng->dm_m2[m] / (double) (eng->stat_n - 1);
                    eng->dm_sd[m] = sqrt(v > 1.0e-10 ? v : 1.0e-10);
                }
            }
        }
    }
}

void sl_extract_key(SL_ENGINE   *eng,
                    const float *wfs,
                    const float *dm,
                    const float *dol,
                    const float *ext_key,
                    double      *z_out)
{
    uint32_t M    = eng->M;
    uint32_t d_k  = eng->key_dim;
    uint32_t n_lo = (M >= 10u) ? 10u : ((M >= 2u) ? (M / 2u) : 1u);
    uint32_t n_hi = (M > n_lo) ? (M - n_lo) : 1u;

    double e_lo_cur  = 0.0;
    double e_hi_cur  = 0.0;
    double e_vel_cur = 0.0;
    for (uint32_t m = 0; m < M; m++)
    {
        double wz = ((double) wfs[m] - eng->w_mean[m]) / eng->w_sd[m];
        double w2 = wz * wz;
        if (m < n_lo)
        {
            e_lo_cur += w2;
        }
        else
        {
            e_hi_cur += w2;
        }
        if (m < 48u)
        {
            double dz  = ((double) dol[m] - eng->dol_mean[m]) / eng->dol_sd[m];
            e_vel_cur += dz * dz;
        }
    }
    e_lo_cur /= (double) n_lo;
    e_hi_cur  = (M > n_lo) ? (e_hi_cur / (double) n_hi) : e_lo_cur;
    double e_tot_cur =
        (e_lo_cur * (double) n_lo + e_hi_cur * (double) ((M > n_lo) ? n_hi : 0)) / (double) M;
    e_vel_cur /= (double) ((M < 48u) ? M : 48u);

    uint32_t ep         = eng->e_pos;
    eng->e_lo_sum      += e_lo_cur - eng->e_lo_ring[ep];
    eng->e_hi_sum      += e_hi_cur - eng->e_hi_ring[ep];
    eng->e_tot_sum     += e_tot_cur - eng->e_tot_ring[ep];
    eng->e_lo_ring[ep]  = e_lo_cur;
    eng->e_hi_ring[ep]  = e_hi_cur;
    eng->e_tot_ring[ep] = e_tot_cur;
    eng->e_pos          = (ep + 1u) % SL_ENERGY_WIN;

    uint32_t vp         = eng->vel_pos;
    eng->e_vel_sum     += e_vel_cur - eng->e_vel_ring[vp];
    eng->e_vel_ring[vp] = e_vel_cur;
    eng->vel_pos        = (vp + 1u) % SL_VEL_WIN;

    double ew_n    = (eng->stat_n < SL_ENERGY_WIN) ? (double) eng->stat_n : (double) SL_ENERGY_WIN;
    double vw_n    = (eng->stat_n < SL_VEL_WIN) ? (double) eng->stat_n : (double) SL_VEL_WIN;
    double l_lo    = log(fmax(eng->e_lo_sum / ew_n, 1.0e-8));
    double l_hi    = log(fmax(eng->e_hi_sum / ew_n, 1.0e-8));
    double l_tot   = log(fmax(eng->e_tot_sum / ew_n, 1.0e-8));
    double l_vel   = log(fmax(eng->e_vel_sum / vw_n, 1.0e-8));
    eng->last_l_lo = l_lo;

    double raw[SL_MAX_KEY_DIM];
    memset(raw, 0, sizeof(raw));

    switch (eng->cfg.key_mode)
    {
        case SL_KEY_TT2_E2:
            raw[0] = (M > 0) ? (((double) wfs[0] - eng->w_mean[0]) / eng->w_sd[0]) : 0.0;
            raw[1] = (M > 1) ? (((double) wfs[1] - eng->w_mean[1]) / eng->w_sd[1]) : 0.0;
            raw[2] = l_lo;
            raw[3] = l_hi;
            break;
        case SL_KEY_E1_LOGE:
            raw[0] = l_tot;
            break;
        case SL_KEY_WFS_LO4:
            for (uint32_t j = 0; j < 4u && j < M; j++)
            {
                raw[j] = ((double) wfs[j] - eng->w_mean[j]) / eng->w_sd[j];
            }
            break;
        case SL_KEY_TT2_DM2_E2:
            raw[0] = (M > 0) ? (((double) wfs[0] - eng->w_mean[0]) / eng->w_sd[0]) : 0.0;
            raw[1] = (M > 1) ? (((double) wfs[1] - eng->w_mean[1]) / eng->w_sd[1]) : 0.0;
            raw[2] = (dm && M > 0) ? (((double) dm[0] - eng->dm_mean[0]) / eng->dm_sd[0]) : 0.0;
            raw[3] = (dm && M > 1) ? (((double) dm[1] - eng->dm_mean[1]) / eng->dm_sd[1]) : 0.0;
            raw[4] = l_lo;
            raw[5] = l_hi;
            break;
        case SL_KEY_REGIME_E2_VEL:
            raw[0] = l_lo;
            raw[1] = l_hi;
            raw[2] = l_vel;
            break;
        case SL_KEY_EXTERNAL:
            if (ext_key != NULL)
            {
                for (uint32_t j = 0; j < d_k; j++)
                {
                    raw[j] = sl_isfinite_f(ext_key[j]) ? (double) ext_key[j] : 0.0;
                }
            }
            break;
        default:
            break;
    }

    if (eng->stat_n <= (uint64_t) eng->cfg.key_warmup || eng->cfg.key_warmup == 0u)
    {
        double inv_n = 1.0 / (double) eng->stat_n;
        for (uint32_t j = 0; j < d_k; j++)
        {
            double dj = raw[j] - eng->key_mean[j];
            eng->key_mean[j] += dj * inv_n;
            eng->key_m2[j]   += dj * (raw[j] - eng->key_mean[j]);
            if (eng->stat_n >= 16)
            {
                double v       = eng->key_m2[j] / (double) (eng->stat_n - 1);
                eng->key_sd[j] = sqrt(v > 1.0e-6 ? v : 1.0e-6);
            }
        }
    }

    for (uint32_t j = 0; j < d_k; j++)
    {
        double zv = (raw[j] - eng->key_mean[j]) / eng->key_sd[j];
        if (!sl_isfinite_d(zv))
        {
            zv = 0.0;
        }
        if (zv > 10.0)
        {
            zv = 10.0;
        }
        else if (zv < -10.0)
        {
            zv = -10.0;
        }
        z_out[j] = zv * eng->key_scale_cur[j];
    }
}

/* Build zero-DC per-mode regressor:
 *   phi[0..3]          = dOL_m(t..t-3) / dol_sd[m]
 *   phi[4]             = w_m(t) / w_sd[m]
 *   if nl_mode >= 1:
 *     phi[5]           = w_z * min(|w_z|, 3) / 3          (odd PyWFS S-curve saturation)
 *     phi[6]           = w_z * tanh(0.5 * log(E_lo))      (Strehl/energy OG modulation)
 *     phi[7]           = w_z * tanh(0.5 * (r_TT - 1))     (TT off-apex OG modulation)
 *   phi[idx_dol..+q]   = dOL_j(t) / dol_sd[j]             (shared low-order velocity)
 *   if nl_mode >= 2:
 *     phi[idx_wsh..+q] = w_j(t) / w_sd[j]                 (shared low-order WFS crosstalk) */
void sl_build_regressor(SL_ENGINE *eng, const float *wfs, uint32_t dh)
{
    uint32_t M   = eng->M;
    uint32_t p   = eng->p_feat;
    uint32_t q   = eng->q_sh;
    double   cap = eng->cfg.outlier_sig;
    float    dol_lo_z[SL_MAX_QSHARED];
    float    wfs_lo_z[SL_MAX_QSHARED];

    for (uint32_t j = 0; j < q; j++)
    {
        double dz = (double) eng->cur_dol[j] / eng->dol_sd[j];
        if (!sl_isfinite_d(dz))
        {
            dz = 0.0;
        }
        if (dz > cap)
        {
            dz = cap;
        }
        else if (dz < -cap)
        {
            dz = -cap;
        }
        dol_lo_z[j] = (float) dz;

        double wzj = (double) wfs[j] / eng->w_sd[j];
        if (!sl_isfinite_d(wzj))
        {
            wzj = 0.0;
        }
        if (wzj > cap)
        {
            wzj = cap;
        }
        else if (wzj < -cap)
        {
            wzj = -cap;
        }
        wfs_lo_z[j] = (float) wzj;
    }

    double og_mod = 0.0;
    double tt_mod = 0.0;
    if (eng->n_nl > 0u)
    {
        og_mod     = tanh(0.5 * eng->last_l_lo);
        double w0z = (M > 0u) ? ((double) wfs[0] / eng->w_sd[0]) : 0.0;
        double w1z = (M > 1u) ? ((double) wfs[1] / eng->w_sd[1]) : 0.0;
        if (!sl_isfinite_d(w0z))
        {
            w0z = 0.0;
        }
        if (!sl_isfinite_d(w1z))
        {
            w1z = 0.0;
        }
        double r_tt = sqrt(w0z * w0z + w1z * w1z);
        tt_mod      = tanh(0.5 * (r_tt - 1.0));
    }

    uint32_t tap_slot[SL_AR_DIFF_TAPS];
    for (uint32_t k = 0; k < SL_AR_DIFF_TAPS; k++)
    {
        tap_slot[k] = (dh + SL_AR_DIFF_TAPS - k) % SL_AR_DIFF_TAPS;
    }

    uint32_t idx_nl  = SL_AR_DIFF_TAPS + 1u;
    uint32_t idx_dol = idx_nl + eng->n_nl;
    uint32_t idx_wsh = idx_dol + q;

    for (uint32_t m = 0; m < M; m++)
    {
        float *pm      = eng->cur_phi + (size_t) m * p;
        double inv_dsd = 1.0 / eng->dol_sd[m];
        for (uint32_t k = 0; k < SL_AR_DIFF_TAPS; k++)
        {
            double dv = (eng->dol_count >= k)
                            ? ((double) eng->dol_hist[(size_t) tap_slot[k] * M + m] * inv_dsd)
                            : 0.0;
            if (!sl_isfinite_d(dv))
            {
                dv = 0.0;
            }
            if (dv > cap)
            {
                dv = cap;
            }
            else if (dv < -cap)
            {
                dv = -cap;
            }
            pm[k] = (float) dv;
        }
        double wz = (double) wfs[m] / eng->w_sd[m];
        if (!sl_isfinite_d(wz))
        {
            wz = 0.0;
        }
        if (wz > cap)
        {
            wz = cap;
        }
        else if (wz < -cap)
        {
            wz = -cap;
        }
        pm[SL_AR_DIFF_TAPS] = (float) wz;
        if (eng->n_nl > 0u)
        {
            double sat_fac  = fmin(fabs(wz), 3.0) / 3.0;
            pm[idx_nl + 0u] = (float) (wz * sat_fac);
            pm[idx_nl + 1u] = (float) (wz * og_mod);
            pm[idx_nl + 2u] = (float) (wz * tt_mod);
        }
        for (uint32_t j = 0; j < q; j++)
        {
            pm[idx_dol + j] = dol_lo_z[j];
        }
        for (uint32_t j = 0; j < eng->n_wsh; j++)
        {
            /* Avoid duplicating self-mode WFS feature pm[SL_AR_DIFF_TAPS] */
            pm[idx_wsh + j] = (j == m) ? 0.0f : wfs_lo_z[j];
        }
    }
}
