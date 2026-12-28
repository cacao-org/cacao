// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    pyrwfs_tlm_engine.c
 * @brief   Single-pass packed-zone frame metrics, even-mode basis, and stateful telemetry engine
 */

#include "pyrwfs_tlm_internal.h"

/* =========================================================================
 * Single-pass packed-zone flux budget, quad-cell, saturation & NL metrics
 * ========================================================================= */
void pyrwfs_compute_frame_metrics(const float            *im,
                                  const uint8_t          *zones,
                                  const float            *ref_norm,
                                  const float            *even_basis,
                                  uint32_t                nx,
                                  uint32_t                ny,
                                  const pyrwfs_tlm_cfg_t *cfg,
                                  pyrwfs_frame_metrics_t *out)
{
    memset(out, 0, sizeof(*out));
    const size_t npix = (size_t) nx * ny;

    /* Pass 1: single fused scan over image + packed uint8_t zones */
    double bg_sum  = 0.0;
    double bg_sum2 = 0.0;
    size_t bg_cnt  = 0;

    double qsum[PYRWFS_NPUP] = { 0.0, 0.0, 0.0, 0.0 };
    size_t qcnt[PYRWFS_NPUP] = { 0u, 0u, 0u, 0u };
    double s_diam            = 0.0;
    size_t c_diam            = 0;
    double s_bH              = 0.0;
    size_t c_bH              = 0;
    double s_bV              = 0.0;
    size_t c_bV              = 0;
    double s_out             = 0.0;
    size_t c_out             = 0;

    size_t n_sat_hi   = 0;
    size_t n_sat_dark = 0;
    size_t n_pup      = 0;

    const float sat_hi     = (float) cfg->sat_hi;
    const float dark_floor = (float) cfg->dark_floor;

    for (size_t i = 0; i < npix; i++)
    {
        uint8_t code = zones[i] & PYRWFS_ZONE_MASK;
        float   v    = im[i];
        switch (code)
        {
        case PYRWFS_ZONE_PUP0:
        case PYRWFS_ZONE_PUP1:
        case PYRWFS_ZONE_PUP2:
        case PYRWFS_ZONE_PUP3:
        {
            int q = (int) (code - PYRWFS_ZONE_PUP0);
            qsum[q] += (double) v;
            qcnt[q]++;
            n_pup++;
            if (v > sat_hi)
            {
                n_sat_hi++;
            }
            if (v < dark_floor)
            {
                n_sat_dark++;
            }
            break;
        }
        case PYRWFS_ZONE_DIAMOND:
            s_diam += (double) v;
            c_diam++;
            break;
        case PYRWFS_ZONE_BRIDGE_H:
            s_bH += (double) v;
            c_bH++;
            break;
        case PYRWFS_ZONE_BRIDGE_V:
            s_bV += (double) v;
            c_bV++;
            break;
        case PYRWFS_ZONE_OUTER:
            s_out += (double) v;
            c_out++;
            break;
        case PYRWFS_ZONE_BG:
            bg_sum += (double) v;
            bg_sum2 += (double) v * (double) v;
            bg_cnt++;
            break;
        default:
            break;
        }
    }

    double bg_mean = (bg_cnt > 0u) ? (bg_sum / (double) bg_cnt) : 0.0;
    double bg_var  = (bg_cnt > 1u) ? (bg_sum2 / (double) bg_cnt - bg_mean * bg_mean) : 0.0;
    if (bg_var < 0.0)
    {
        bg_var = 0.0;
    }

    double bg_sub = cfg->sub_bg ? bg_mean : cfg->bg_const;
    double fpup   = 0.0;
    for (int q = 0; q < PYRWFS_NPUP; q++)
    {
        double fq        = qsum[q] - bg_sub * (double) qcnt[q];
        out->pup_flux[q] = fq;
        fpup += fq;
    }
    double fdiam = s_diam - bg_sub * (double) c_diam;
    double fbH   = s_bH - bg_sub * (double) c_bH;
    double fbV   = s_bV - bg_sub * (double) c_bV;
    double fout  = s_out - bg_sub * (double) c_out;
    double ftot  = fpup + fdiam + fbH + fbV + fout;

    double inv_tot = (ftot > 1e-9) ? (1.0 / ftot) : 0.0;
    double inv_pup = (fpup > 1e-9) ? (1.0 / fpup) : 0.0;

    out->ftot          = ftot;
    out->bg_mean       = bg_mean;
    out->bg_std        = sqrt(bg_var);
    out->sat_hi_frac   = (n_pup > 0u) ? ((double) n_sat_hi / (double) n_pup) : 0.0;
    out->sat_dark_frac = (n_pup > 0u) ? ((double) n_sat_dark / (double) n_pup) : 0.0;

    out->f_pup  = fpup * inv_tot;
    out->f_diam = fdiam * inv_tot;
    out->f_bH   = fbH * inv_tot;
    out->f_bV   = fbV * inv_tot;
    out->f_out  = fout * inv_tot;
    out->df_pup = out->f_pup - cfg->f_pup0;
    out->aniso  = (fbH - fbV) / (fabs(fbH) + fabs(fbV) + 1e-12);

    out->qx =
        ((out->pup_flux[2] + out->pup_flux[3]) - (out->pup_flux[0] + out->pup_flux[1])) * inv_pup;
    out->qy =
        ((out->pup_flux[1] + out->pup_flux[3]) - (out->pup_flux[0] + out->pup_flux[2])) * inv_pup;
    out->qdiag =
        ((out->pup_flux[0] + out->pup_flux[3]) - (out->pup_flux[1] + out->pup_flux[2])) * inv_pup;

    out->flux_ok = (ftot > cfg->flux_min && out->sat_hi_frac < 0.02) ? 1 : 0;

    /* Optional nonlinearity projection onto even-order Strehl mode */
    if (ref_norm != NULL && inv_tot > 0.0)
    {
        double dot_even = 0.0;
        double dI2_pup  = 0.0;
        for (size_t i = 0; i < npix; i++)
        {
            uint8_t code = zones[i] & PYRWFS_ZONE_MASK;
            if (code == PYRWFS_ZONE_NONE || code == PYRWFS_ZONE_BG)
            {
                continue;
            }
            double dI = ((double) im[i] - bg_sub) * inv_tot - (double) ref_norm[i];
            if (even_basis != NULL)
            {
                dot_even += dI * (double) even_basis[i];
            }
            if (code >= PYRWFS_ZONE_PUP0 && code <= PYRWFS_ZONE_PUP3)
            {
                dI2_pup += dI * dI;
            }
        }
        out->c_even   = dot_even;
        double rms_p  = (n_pup > 0u) ? sqrt(dI2_pup / (double) n_pup) : 0.0;
        out->nl_ratio = (rms_p > 1e-12) ? (fabs(dot_even) / sqrt(dI2_pup + 1e-24)) : 0.0;
    }
}

/* =========================================================================
 * Build default unit-norm even-mode basis (in-pupil positive, between+outer
 * negative, zero-mean over active zones) when no custom basis is provided
 * ========================================================================= */
void pyrwfs_build_default_even_basis(const uint8_t *zones,
                                     const float   *ref_norm,
                                     uint32_t       nx,
                                     uint32_t       ny,
                                     float         *even_out)
{
    size_t npix = (size_t) nx * ny;
    memset(even_out, 0, npix * sizeof(float));

    double mean = 0.0;
    size_t cnt  = 0;
    for (size_t i = 0; i < npix; i++)
    {
        uint8_t code = zones[i] & PYRWFS_ZONE_MASK;
        if (code >= PYRWFS_ZONE_PUP0 && code <= PYRWFS_ZONE_OUTER)
        {
            double v = (code <= PYRWFS_ZONE_PUP3) ? 1.0 : -1.0;
            if (ref_norm != NULL && code > PYRWFS_ZONE_PUP3)
            {
                /* Weight negative lobe by flat-WF diffraction brightness */
                v = -(double) ref_norm[i];
            }
            even_out[i] = (float) v;
            mean += v;
            cnt++;
        }
    }
    if (cnt == 0u)
    {
        return;
    }
    mean /= (double) cnt;
    double n2 = 0.0;
    for (size_t i = 0; i < npix; i++)
    {
        uint8_t code = zones[i] & PYRWFS_ZONE_MASK;
        if (code >= PYRWFS_ZONE_PUP0 && code <= PYRWFS_ZONE_OUTER)
        {
            double v    = (double) even_out[i] - mean;
            even_out[i] = (float) v;
            n2 += v * v;
        }
    }
    if (n2 > 1e-24)
    {
        float invn = (float) (1.0 / sqrt(n2));
        for (size_t i = 0; i < npix; i++)
        {
            even_out[i] *= invn;
        }
    }
}

/* =========================================================================
 * Initialize / recalibrate / shift / free full telemetry state
 * ========================================================================= */
int pyrwfs_tlm_init(pyrwfs_tlm_state_t     *st,
                    const pyrwfs_tlm_cfg_t *cfg,
                    const pyrwfs_pupgeom_t *nom,
                    const uint8_t          *zones_in,
                    const float            *ref_im,
                    const float            *even_in)
{
    memset(st, 0, sizeof(*st));
    st->cfg  = *cfg;
    st->nom  = *nom;
    st->live = *nom;

    if (st->cfg.npix == 0u)
    {
        float rmax = 0.0f;
        for (int q = 0; q < PYRWFS_NPUP; q++)
        {
            if (nom->rout[q] > rmax)
            {
                rmax = nom->rout[q];
            }
        }
        uint32_t np = (uint32_t) (2 * (int) ceilf(rmax) + 4);
        if (np < 8u)
        {
            np = 8u;
        }
        if (np & 1u)
        {
            np++;
        }
        st->cfg.npix = np;
    }

    const uint32_t nx   = st->cfg.nx;
    const uint32_t ny   = st->cfg.ny;
    const uint32_t npix = st->cfg.npix;
    const size_t   nimg = (size_t) nx * ny;
    const size_t   np2  = (size_t) npix * npix;

    st->zones_nom        = (uint8_t *) calloc(nimg, sizeof(uint8_t));
    st->zones            = (uint8_t *) calloc(nimg, sizeof(uint8_t));
    st->ref_norm_nom     = (float *) calloc(nimg, sizeof(float));
    st->ref_norm         = (float *) calloc(nimg, sizeof(float));
    st->even_basis_nom   = (float *) calloc(nimg, sizeof(float));
    st->even_basis       = (float *) calloc(nimg, sizeof(float));
    st->im_avg           = (float *) calloc(nimg, sizeof(float));
    st->p_in_mask        = (uint8_t *) calloc(np2, sizeof(uint8_t));
    st->p_sp_mask        = (uint8_t *) calloc(np2, sizeof(uint8_t));
    st->isum             = (float *) calloc(np2, sizeof(float));
    st->sx               = (float *) calloc(np2, sizeof(float));
    st->sy               = (float *) calloc(np2, sizeof(float));
    st->isum_avg         = (float *) calloc(np2, sizeof(float));
    st->isum0_norm       = (float *) calloc(np2, sizeof(float));
    st->isum_rel_prev    = (float *) calloc(np2, sizeof(float));
    st->scint_map        = (float *) calloc(np2, sizeof(float));
    st->scint_debias_map = (float *) calloc(np2, sizeof(float));
    st->lvar_map         = (float *) calloc(np2, sizeof(float));

    if (!st->zones_nom || !st->zones || !st->ref_norm_nom || !st->ref_norm ||
        !st->even_basis_nom || !st->even_basis || !st->im_avg || !st->p_in_mask ||
        !st->p_sp_mask || !st->isum || !st->sx || !st->sy || !st->isum_avg || !st->isum0_norm ||
        !st->isum_rel_prev || !st->scint_map || !st->scint_debias_map || !st->lvar_map)
    {
        return -1;
    }

    if (zones_in != NULL)
    {
        memcpy(st->zones_nom, zones_in, nimg);
    }
    else
    {
        pyrwfs_build_default_zones(nx, ny, nom, 45.0f, 1.5f, st->zones_nom);
    }
    memcpy(st->zones, st->zones_nom, nimg);

    /* Project pupil-interior and spider flags onto the registered npix x npix pupil grid */
    float half = 0.5f * (float) (npix - 1u);
    for (uint32_t j = 0; j < npix; j++)
    {
        float v = (float) j - half;
        for (uint32_t i = 0; i < npix; i++)
        {
            float u     = (float) i - half;
            int   in_ok = 1;
            int   sp_ok = 0;
            for (int q = 0; q < PYRWFS_NPUP; q++)
            {
                int ix = (int) lroundf(nom->xc[q] + u);
                int iy = (int) lroundf(nom->yc[q] + v);
                if (ix < 0 || iy < 0 || ix >= (int) nx || iy >= (int) ny)
                {
                    in_ok = 0;
                    continue;
                }
                uint8_t zv = st->zones[(size_t) iy * nx + (size_t) ix];
                if ((zv & PYRWFS_FLAG_INNER_PUP) == 0u)
                {
                    in_ok = 0;
                }
                if ((zv & PYRWFS_FLAG_SPIDER) != 0u)
                {
                    sp_ok = 1;
                }
            }
            st->p_in_mask[(size_t) j * npix + i] = (uint8_t) in_ok;
            st->p_sp_mask[(size_t) j * npix + i] = (uint8_t) (in_ok && sp_ok);
        }
    }

    if (ref_im != NULL)
    {
        st->has_ref = 1;
        pyrwfs_frame_metrics_t fm0;
        pyrwfs_compute_frame_metrics(ref_im, st->zones, NULL, NULL, nx, ny, &st->cfg, &fm0);
        double bg_sub = st->cfg.sub_bg ? fm0.bg_mean : st->cfg.bg_const;
        double inv_t  = (fm0.ftot > 1e-9) ? (1.0 / fm0.ftot) : 0.0;
        for (size_t i = 0; i < nimg; i++)
        {
            st->ref_norm_nom[i] = (float) (((double) ref_im[i] - bg_sub) * inv_t);
        }
        memcpy(st->ref_norm, st->ref_norm_nom, nimg * sizeof(float));
        if (st->cfg.f_pup0 <= 0.0 && fm0.f_pup > 0.0)
        {
            st->cfg.f_pup0 = fm0.f_pup;
        }
        /* Precompute reference normalized 4-pupil sum (background-subtracted when sub_bg) */
        pyrwfs_extract4_run_bg(ref_im, nx, ny, nom, npix, st->cfg.norm_mode, (float) bg_sub,
                               st->isum0_norm, st->sx, st->sy);
        double isum_m = 0.0;
        size_t icnt   = 0;
        for (size_t i = 0; i < np2; i++)
        {
            if (st->p_in_mask[i])
            {
                isum_m += (double) st->isum0_norm[i];
                icnt++;
            }
        }
        float invm = (icnt > 0u && isum_m > 1e-9) ? (float) ((double) icnt / isum_m) : 1.0f;
        for (size_t i = 0; i < np2; i++)
        {
            st->isum0_norm[i] *= invm;
        }
        /* Initialize edge-based pupil registration state */
        if (pyrwfs_pupreg_init(&st->reg, nx, ny, ref_im, nom, st->cfg.edge_mode) != 0)
        {
            return -1;
        }
    }

    if (even_in != NULL)
    {
        memcpy(st->even_basis_nom, even_in, nimg * sizeof(float));
        st->has_even = 1;
    }
    else
    {
        pyrwfs_build_default_even_basis(st->zones_nom, st->has_ref ? st->ref_norm_nom : NULL, nx,
                                        ny, st->even_basis_nom);
        st->has_even = 1;
    }
    memcpy(st->even_basis, st->even_basis_nom, nimg * sizeof(float));

    st->pup_corr_min = 1.0;
    st->maps_seeded  = 0;
    return 0;
}

/* Recalibrate nominal pupil geometry in-place (preserving allocated npix SHM size) */
int pyrwfs_tlm_recalibrate_geom(pyrwfs_tlm_state_t     *st,
                                const pyrwfs_pupgeom_t *new_nom,
                                const float            *ref_im,
                                const uint8_t          *custom_zones,
                                const float            *custom_even,
                                float                   sp_ang,
                                float                   sp_hw,
                                double                  f_pup0_override)
{
    if (st == NULL || new_nom == NULL)
    {
        return -1;
    }
    const uint32_t nx   = st->cfg.nx;
    const uint32_t ny   = st->cfg.ny;
    const uint32_t npix = st->cfg.npix;
    const size_t   nimg = (size_t) nx * ny;
    const size_t   np2  = (size_t) npix * npix;

    st->nom      = *new_nom;
    st->live     = *new_nom;
    memset(&st->dof, 0, sizeof(st->dof));
    st->zones_sx = 0;
    st->zones_sy = 0;

    if (custom_zones == NULL)
    {
        pyrwfs_build_default_zones(nx, ny, new_nom, sp_ang, sp_hw, st->zones_nom);
    }
    else
    {
        memcpy(st->zones_nom, custom_zones, nimg);
    }
    memcpy(st->zones, st->zones_nom, nimg);

    /* Reproject pupil-interior and spider flags onto the existing npix x npix grid */
    float half = 0.5f * (float) (npix - 1u);
    for (uint32_t j = 0u; j < npix; j++)
    {
        float v = (float) j - half;
        for (uint32_t i = 0u; i < npix; i++)
        {
            float u     = (float) i - half;
            int   in_ok = 1;
            int   sp_ok = 0;
            for (int q = 0; q < PYRWFS_NPUP; q++)
            {
                int ix = (int) lroundf(new_nom->xc[q] + u);
                int iy = (int) lroundf(new_nom->yc[q] + v);
                if (ix < 0 || iy < 0 || ix >= (int) nx || iy >= (int) ny)
                {
                    in_ok = 0;
                    continue;
                }
                uint8_t zv = st->zones[(size_t) iy * nx + (size_t) ix];
                if ((zv & PYRWFS_FLAG_INNER_PUP) == 0u)
                {
                    in_ok = 0;
                }
                if ((zv & PYRWFS_FLAG_SPIDER) != 0u)
                {
                    sp_ok = 1;
                }
            }
            st->p_in_mask[(size_t) j * npix + i] = (uint8_t) in_ok;
            st->p_sp_mask[(size_t) j * npix + i] = (uint8_t) (in_ok && sp_ok);
        }
    }

    if (ref_im != NULL)
    {
        st->has_ref = 1;
        pyrwfs_frame_metrics_t fm0;
        pyrwfs_compute_frame_metrics(ref_im, st->zones, NULL, NULL, nx, ny, &st->cfg, &fm0);
        double bg_sub = st->cfg.sub_bg ? fm0.bg_mean : st->cfg.bg_const;
        double inv_t  = (fm0.ftot > 1e-9) ? (1.0 / fm0.ftot) : 0.0;
        for (size_t i = 0; i < nimg; i++)
        {
            st->ref_norm_nom[i] = (float) (((double) ref_im[i] - bg_sub) * inv_t);
        }
        memcpy(st->ref_norm, st->ref_norm_nom, nimg * sizeof(float));
        if (f_pup0_override <= 0.0 && fm0.f_pup > 0.0)
        {
            st->cfg.f_pup0 = fm0.f_pup;
        }
        pyrwfs_extract4_run_bg(ref_im, nx, ny, new_nom, npix, st->cfg.norm_mode, (float) bg_sub,
                               st->isum0_norm, st->sx, st->sy);
        double isum_m = 0.0;
        size_t icnt   = 0u;
        for (size_t i = 0; i < np2; i++)
        {
            if (st->p_in_mask[i])
            {
                isum_m += (double) st->isum0_norm[i];
                icnt++;
            }
        }
        float invm = (icnt > 0u && isum_m > 1e-9) ? (float) ((double) icnt / isum_m) : 1.0f;
        for (size_t i = 0; i < np2; i++)
        {
            st->isum0_norm[i] *= invm;
        }
        pyrwfs_pupreg_free(&st->reg);
        if (pyrwfs_pupreg_init(&st->reg, nx, ny, ref_im, new_nom, st->cfg.edge_mode) != 0)
        {
            return -1;
        }
    }
    else if (st->reg.ready)
    {
        pyrwfs_pupreg_free(&st->reg);
        (void) pyrwfs_pupreg_init(&st->reg, nx, ny, st->im_avg, new_nom, st->cfg.edge_mode);
    }

    if (custom_even == NULL)
    {
        pyrwfs_build_default_even_basis(st->zones_nom, st->has_ref ? st->ref_norm_nom : NULL, nx,
                                        ny, st->even_basis_nom);
    }
    else
    {
        memcpy(st->even_basis_nom, custom_even, nimg * sizeof(float));
    }
    memcpy(st->even_basis, st->even_basis_nom, nimg * sizeof(float));

    /* Reset 2D EMA maps so post-calibration maps have zero pre-lock ghosting */
    memset(st->isum_avg, 0, np2 * sizeof(float));
    memset(st->isum_rel_prev, 0, np2 * sizeof(float));
    memset(st->scint_map, 0, np2 * sizeof(float));
    memset(st->scint_debias_map, 0, np2 * sizeof(float));
    memset(st->lvar_map, 0, np2 * sizeof(float));
    st->scint_idx    = 0.0;
    st->scint_debias = 0.0;
    st->maps_seeded  = 0;
    st->has_prev_rel = 0;
    st->pup_corr_min = 1.0;
    return 0;
}

void pyrwfs_shift_live_maps(pyrwfs_tlm_state_t *st, int sx, int sy)
{
    if (st->zones_sx == sx && st->zones_sy == sy)
    {
        return;
    }
    const uint32_t nx = st->cfg.nx;
    const uint32_t ny = st->cfg.ny;
    for (uint32_t y = 0; y < ny; y++)
    {
        int src_y = (int) y - sy;
        for (uint32_t x = 0; x < nx; x++)
        {
            int    src_x = (int) x - sx;
            size_t dst_i = (size_t) y * nx + x;
            if (src_x >= 0 && src_x < (int) nx && src_y >= 0 && src_y < (int) ny)
            {
                size_t src_i          = (size_t) src_y * nx + (size_t) src_x;
                st->zones[dst_i]      = st->zones_nom[src_i];
                st->ref_norm[dst_i]   = st->ref_norm_nom[src_i];
                st->even_basis[dst_i] = st->even_basis_nom[src_i];
            }
            else
            {
                st->zones[dst_i]      = PYRWFS_ZONE_BG;
                st->ref_norm[dst_i]   = 0.0f;
                st->even_basis[dst_i] = 0.0f;
            }
        }
    }
    st->zones_sx = sx;
    st->zones_sy = sy;
}

void pyrwfs_tlm_free(pyrwfs_tlm_state_t *st)
{
    if (st == NULL)
    {
        return;
    }
    pyrwfs_pupreg_free(&st->reg);
    free(st->zones_nom);
    free(st->zones);
    free(st->ref_norm_nom);
    free(st->ref_norm);
    free(st->even_basis_nom);
    free(st->even_basis);
    free(st->im_avg);
    free(st->p_in_mask);
    free(st->p_sp_mask);
    free(st->isum);
    free(st->sx);
    free(st->sy);
    free(st->isum_avg);
    free(st->isum0_norm);
    free(st->isum_rel_prev);
    free(st->scint_map);
    free(st->scint_debias_map);
    free(st->lvar_map);
    memset(st, 0, sizeof(*st));
}

/* =========================================================================
 * Process one WFS frame -> updates state & fills `tlm_vec[PYRWFS_TLM_NCOL]`
 * ========================================================================= */
void pyrwfs_tlm_step(pyrwfs_tlm_state_t     *st,
                     const float            *im,
                     double                  ts,
                     int                     do_reg,
                     pyrwfs_frame_metrics_t *fm_out,
                     float                   tlm_vec[PYRWFS_TLM_NCOL])
{
    const uint32_t nx   = st->cfg.nx;
    const uint32_t ny   = st->cfg.ny;
    const uint32_t npix = st->cfg.npix;
    const size_t   nimg = (size_t) nx * ny;
    const size_t   np2  = (size_t) npix * npix;

    /* 1. Single-pass zone flux budget, quad-cell, saturation & NL projection */
    pyrwfs_frame_metrics_t fm;
    pyrwfs_compute_frame_metrics(im, st->zones, st->has_ref ? st->ref_norm : NULL,
                                 st->has_even ? st->even_basis : NULL, nx, ny, &st->cfg, &fm);

    /* 2. Quad-cell EMA mean & TT jitter RMS */
    if (st->nframe == 0u)
    {
        st->qx_mean = fm.qx;
        st->qy_mean = fm.qy;
        st->qx_var  = 0.0;
        st->qy_var  = 0.0;
    }
    else
    {
        double as   = st->cfg.a_slow;
        double af   = st->cfg.a_fast;
        st->qx_mean = (1.0 - as) * st->qx_mean + as * fm.qx;
        st->qy_mean = (1.0 - as) * st->qy_mean + as * fm.qy;
        double dqx  = fm.qx - st->qx_mean;
        double dqy  = fm.qy - st->qy_mean;
        st->qx_var  = (1.0 - af) * st->qx_var + af * dqx * dqx;
        st->qy_var  = (1.0 - af) * st->qy_var + af * dqy * dqy;
    }

    /* 3. EMA-averaged frame for edge registration */
    if (st->nframe == 0u)
    {
        memcpy(st->im_avg, im, nimg * sizeof(float));
        if (!st->reg.ready)
        {
            (void) pyrwfs_pupreg_init(&st->reg, nx, ny, im, &st->nom, st->cfg.edge_mode);
        }
    }
    else
    {
        float ar  = (float) st->cfg.a_reg;
        float omr = 1.0f - ar;
        for (size_t i = 0; i < nimg; i++)
        {
            st->im_avg[i] = omr * st->im_avg[i] + ar * im[i];
        }
    }

    /* 4. Optional decimated edge-based 4-pupil alignment update */
    if (do_reg && fm.flux_ok && st->reg.ready)
    {
        pyrwfs_pupgeom_t cand;
        pyrwfs_pupdof_t  dof;
        if (pyrwfs_pupreg_run(&st->reg, st->im_avg, st->cfg.maxshift, &cand, &dof) == 0)
        {
            double cmin = (double) cand.corr[0];
            for (int q = 1; q < PYRWFS_NPUP; q++)
            {
                if ((double) cand.corr[q] < cmin)
                {
                    cmin = (double) cand.corr[q];
                }
            }
            st->pup_corr_min = cmin;
            st->dof          = dof;
            if (cmin >= st->cfg.corr_min)
            {
                st->live = cand;
                pyrwfs_shift_live_maps(st, (int) lroundf(dof.dx), (int) lroundf(dof.dy));
            }
            else
            {
                st->live = st->nom;
                pyrwfs_shift_live_maps(st, 0, 0);
                for (int q = 0; q < PYRWFS_NPUP; q++)
                {
                    st->live.corr[q] = cand.corr[q];
                }
            }
        }
    }

    /* 5. Registered 4-pupil gather -> Isum, Sx, Sy (background-subtracted) */
    float frm_bg = st->cfg.sub_bg ? (float) fm.bg_mean : (float) st->cfg.bg_const;
    pyrwfs_extract4_run_bg(im, nx, ny, &st->live, npix, st->cfg.norm_mode, frm_bg, st->isum,
                           st->sx, st->sy);

    /* 6. Scintillation map (raw & lag-1 noise-debiased), local phase-variance map, and spider LWE */
    double as     = st->cfg.a_slow;
    double mean_i = 0.0;
    size_t cnt_in = 0;
    double sc_sum = 0.0;
    double sd_sum = 0.0;
    double sp_sum = 0.0;
    size_t cnt_sp = 0;

    int seeded_now = 0;
    if (!st->maps_seeded)
    {
        memcpy(st->isum_avg, st->isum, np2 * sizeof(float));
        memset(st->isum_rel_prev, 0, np2 * sizeof(float));
        memset(st->scint_map, 0, np2 * sizeof(float));
        memset(st->scint_debias_map, 0, np2 * sizeof(float));
        st->maps_seeded  = 1;
        st->has_prev_rel = 0;
        seeded_now       = 1;
    }
    else if (fm.flux_ok)
    {
        float asf = (float) as;
        float oms = 1.0f - asf;
        for (size_t i = 0; i < np2; i++)
        {
            st->isum_avg[i] = oms * st->isum_avg[i] + asf * st->isum[i];
        }
    }

    for (size_t i = 0; i < np2; i++)
    {
        if (st->p_in_mask[i])
        {
            mean_i += (double) st->isum_avg[i];
            cnt_in++;
        }
    }
    double mean_p = (cnt_in > 0u) ? (mean_i / (double) cnt_in) : 0.0;
    double inv_mi = (mean_p > 1e-9) ? (1.0 / mean_p) : 0.0;
    double ifloor = 0.15 * mean_p;
    if (ifloor < 1e-6)
    {
        ifloor = 1e-6;
    }

    /* Exact EMA lag-1 white-noise cancellation: for white noise e_t = n_t - EMA(n)_t,
     * E[e_t * e_{t-1}] = -(a/2) * E[e_t^2], so (e_t * e_{t-1} + (a/2) * e_t^2) / (1 + a/2)
     * has identically zero photon/readout noise bias for any EMA weight a in (0, 1). */
    const double deb_w   = 0.5 * as;
    const double deb_inv = 1.0 / (1.0 + deb_w);
    const int    do_deb  = (!seeded_now && st->has_prev_rel && fm.flux_ok);

    for (size_t i = 0; i < np2; i++)
    {
        double ia  = (double) st->isum_avg[i];
        double den = (ia > ifloor) ? ia : ifloor;
        double rel = (st->p_in_mask[i] && mean_p > 1e-9) ? (((double) st->isum[i] - ia) / den) : 0.0;
        double sc  = (double) st->scint_map[i];
        double sd  = (double) st->scint_debias_map[i];
        if (fm.flux_ok)
        {
            sc               = (1.0 - as) * sc + as * rel * rel;
            st->scint_map[i] = (float) sc;
            if (do_deb)
            {
                double rprev            = (double) st->isum_rel_prev[i];
                double sample_deb       = (rel * rprev + deb_w * rel * rel) * deb_inv;
                sd                      = (1.0 - as) * sd + as * sample_deb;
                st->scint_debias_map[i] = (float) sd;
            }
            st->isum_rel_prev[i] = (float) rel;
        }
        st->lvar_map[i] = (float) (ia * inv_mi - (double) st->isum0_norm[i]);

        if (st->p_in_mask[i])
        {
            sc_sum += sc;
            sd_sum += sd;
        }
        if (st->p_sp_mask[i])
        {
            sp_sum += rel * rel;
            cnt_sp++;
        }
    }
    if (fm.flux_ok && !seeded_now)
    {
        st->has_prev_rel = 1;
    }
    else if (!fm.flux_ok)
    {
        st->has_prev_rel = 0;
    }
    st->scint_idx    = (cnt_in > 0u) ? (sc_sum / (double) cnt_in) : 0.0;
    st->scint_debias = (cnt_in > 0u) ? (sd_sum / (double) cnt_in) : 0.0;
    st->lwe_metric   = (cnt_sp > 0u) ? sqrt(sp_sum / (double) cnt_sp) : 0.0;

    /* 7. Slope curl vs divergence ratio on interior pupil pixels */
    double curl2 = 0.0;
    double div2  = 0.0;
    for (uint32_t j = 1u; j + 1u < npix; j++)
    {
        for (uint32_t i = 1u; i + 1u < npix; i++)
        {
            size_t idx = (size_t) j * npix + i;
            if (!st->p_in_mask[idx])
            {
                continue;
            }
            double dsx_dx = 0.5 * ((double) st->sx[idx + 1u] - (double) st->sx[idx - 1u]);
            double dsy_dy = 0.5 * ((double) st->sy[idx + npix] - (double) st->sy[idx - npix]);
            double dsy_dx = 0.5 * ((double) st->sy[idx + 1u] - (double) st->sy[idx - 1u]);
            double dsx_dy = 0.5 * ((double) st->sx[idx + npix] - (double) st->sx[idx - npix]);
            double div    = dsx_dx + dsy_dy;
            double curl   = dsy_dx - dsx_dy;
            div2 += div * div;
            curl2 += curl * curl;
        }
    }
    st->curl_ratio = sqrt(curl2) / (sqrt(div2) + 1e-12);

    st->nframe++;

    if (fm_out != NULL)
    {
        *fm_out = fm;
    }
    if (tlm_vec != NULL)
    {
        tlm_vec[PYRWFS_TLM_TS]            = (float) ts;
        tlm_vec[PYRWFS_TLM_FTOT]          = (float) fm.ftot;
        tlm_vec[PYRWFS_TLM_BG_MEAN]       = (float) fm.bg_mean;
        tlm_vec[PYRWFS_TLM_BG_STD]        = (float) fm.bg_std;
        tlm_vec[PYRWFS_TLM_SAT_HI_FRAC]   = (float) fm.sat_hi_frac;
        tlm_vec[PYRWFS_TLM_SAT_DARK_FRAC] = (float) fm.sat_dark_frac;
        tlm_vec[PYRWFS_TLM_F_PUP]         = (float) fm.f_pup;
        tlm_vec[PYRWFS_TLM_F_DIAM]        = (float) fm.f_diam;
        tlm_vec[PYRWFS_TLM_F_BH]          = (float) fm.f_bH;
        tlm_vec[PYRWFS_TLM_F_BV]          = (float) fm.f_bV;
        tlm_vec[PYRWFS_TLM_F_OUT]         = (float) fm.f_out;
        tlm_vec[PYRWFS_TLM_DF_PUP]        = (float) fm.df_pup;
        tlm_vec[PYRWFS_TLM_ANISO]         = (float) fm.aniso;
        tlm_vec[PYRWFS_TLM_NL_RATIO]      = (float) fm.nl_ratio;
        tlm_vec[PYRWFS_TLM_QX_MEAN]       = (float) st->qx_mean;
        tlm_vec[PYRWFS_TLM_QY_MEAN]       = (float) st->qy_mean;
        tlm_vec[PYRWFS_TLM_QX_RMS]        = (float) sqrt((st->qx_var > 0.0) ? st->qx_var : 0.0);
        tlm_vec[PYRWFS_TLM_QY_RMS]        = (float) sqrt((st->qy_var > 0.0) ? st->qy_var : 0.0);
        tlm_vec[PYRWFS_TLM_QDIAG]         = (float) fm.qdiag;
        tlm_vec[PYRWFS_TLM_SCINT_IDX]     = (float) st->scint_idx;
        tlm_vec[PYRWFS_TLM_CURL_RATIO]    = (float) st->curl_ratio;
        tlm_vec[PYRWFS_TLM_LWE_METRIC]    = (float) st->lwe_metric;
        tlm_vec[PYRWFS_TLM_PUP_DX]        = st->dof.dx;
        tlm_vec[PYRWFS_TLM_PUP_DY]        = st->dof.dy;
        tlm_vec[PYRWFS_TLM_PUP_DS]        = 0.5f * (st->dof.dsx + st->dof.dsy);
        tlm_vec[PYRWFS_TLM_PUP_DAST]      = st->dof.dsx - st->dof.dsy;
        tlm_vec[PYRWFS_TLM_PUP_ROT]       = st->dof.rot * 1000.0f; /* mrad */
        tlm_vec[PYRWFS_TLM_PUP_CORR]      = (float) st->pup_corr_min;
        tlm_vec[PYRWFS_TLM_FLUX_OK]       = (float) fm.flux_ok;
    }
}
