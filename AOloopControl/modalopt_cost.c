// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    modalopt_cost.c
 * @brief   Stages 6–7 for cacao-fpsexec-modalopt: Parseval cost matrix assembly via BLAS
 *          SGEMM (with plain-C fallback), slew-aware d_lam penalty, per-mode dynpsol FIR
 *          refinement, OL normalization & modal SNR, optional faint-mode eofPFmat->IIR
 *          prior, and 48-bin James-Stein radial Empirical-Bayes cost pooling.
 */

// MILK_CMAKE_REQUEST_BLAS

#ifdef _OPENMP
#    include <omp.h>
#endif
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#ifdef HAVE_BLAS
#    include "milk_blas_lapacke.h"
#endif

#include "AOloopControl/modalopt_internal.h"

/* Stage 6a: Parseval-exact unclamped cost matrices via BLAS SGEMM + slew-aware d_lam penalty */
static void compute_cost_sgemm(MOPT_STATE      *st,
                               const MOPT_GRID *grid,
                               const MOPT_KERN *kern,
                               int              any_pf_active,
                               int              any_d_lam)
{
    uint32_t NBmode  = st->NBmode;
    uint32_t nc      = grid->ncand;
    uint32_t nf_comb = st->nf_comb;

#ifdef HAVE_BLAS
    (void) kern;
    cblas_sgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, (int) nc, (int) NBmode, (int) nf_comb,
                1.0f, grid->wt_mat, (int) nf_comb, st->pow_ema, (int) NBmode, 0.0f, st->cost_mat,
                (int) NBmode);
    if (any_pf_active)
    {
        cblas_sgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, (int) nc, (int) NBmode,
                    (int) nf_comb, 1.0f, grid->wt_mat, (int) nf_comb, st->pow_ol_pf_ema,
                    (int) NBmode, 0.0f, st->cost_ol_pf, (int) NBmode);
        cblas_sgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, (int) nc, (int) NBmode,
                    (int) nf_comb, 1.0f, grid->wt_mat, (int) nf_comb, st->pow_res_ema,
                    (int) NBmode, 0.0f, st->cost_res, (int) NBmode);
        cblas_sgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, (int) nc, (int) NBmode,
                    (int) nf_comb, 1.0f, grid->wt_mat, (int) nf_comb, st->xre_or_ema, (int) NBmode,
                    0.0f, st->cost_x, (int) NBmode);
    }
#else
#    pragma omp parallel for schedule(static)
    for (uint32_t c = 0; c < nc; c++)
    {
        const float *wrow = &grid->wt_mat[(size_t) c * nf_comb];
        float       *out  = &st->cost_mat[(size_t) c * NBmode];
        memset(out, 0, sizeof(float) * NBmode);
        if (any_pf_active)
        {
            memset(&st->cost_ol_pf[(size_t) c * NBmode], 0, sizeof(float) * NBmode);
            memset(&st->cost_res[(size_t) c * NBmode], 0, sizeof(float) * NBmode);
            memset(&st->cost_x[(size_t) c * NBmode], 0, sizeof(float) * NBmode);
        }
        for (uint32_t k = 0; k < nf_comb; k++)
        {
            float        wt = wrow[k];
            const float *pk = &st->pow_ema[(size_t) k * NBmode];
            for (uint32_t m = 0; m < NBmode; m++)
            {
                out[m] += wt * pk[m];
            }
            if (any_pf_active)
            {
                const float *po  = &st->pow_ol_pf_ema[(size_t) k * NBmode];
                const float *pr  = &st->pow_res_ema[(size_t) k * NBmode];
                const float *px  = &st->xre_or_ema[(size_t) k * NBmode];
                float       *oo  = &st->cost_ol_pf[(size_t) c * NBmode];
                float       *or_ = &st->cost_res[(size_t) c * NBmode];
                float       *ox  = &st->cost_x[(size_t) c * NBmode];
                for (uint32_t m = 0; m < NBmode; m++)
                {
                    oo[m]  += wt * po[m];
                    or_[m] += wt * pr[m];
                    ox[m]  += wt * px[m];
                }
            }
        }
    }
#endif

    /* Add condition-number & spider slew-aware DM-effort penalty */
    if (any_d_lam)
    {
#ifdef HAVE_BLAS
        cblas_sgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, (int) nc, (int) NBmode,
                    (int) nf_comb, 1.0f, grid->cslew, (int) nf_comb, st->pow_ema, (int) NBmode,
                    0.0f, st->cost_ctf, (int) NBmode);
        for (uint32_t c = 0; c < nc; c++)
        {
            float       *dst = &st->cost_mat[(size_t) c * NBmode];
            const float *src = &st->cost_ctf[(size_t) c * NBmode];
            for (uint32_t m = 0; m < NBmode; m++)
            {
                dst[m] += st->d_lam_m[m] * src[m];
            }
        }
        if (any_pf_active)
        {
            cblas_sgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, (int) nc, (int) NBmode,
                        (int) nf_comb, 1.0f, grid->cslew, (int) nf_comb, st->pow_ol_pf_ema,
                        (int) NBmode, 0.0f, st->cost_ctf, (int) NBmode);
            for (uint32_t c = 0; c < nc; c++)
            {
                float       *dst = &st->cost_ol_pf[(size_t) c * NBmode];
                const float *src = &st->cost_ctf[(size_t) c * NBmode];
                for (uint32_t m = 0; m < NBmode; m++)
                {
                    dst[m] += st->d_lam_m[m] * src[m];
                }
            }
            cblas_sgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, (int) nc, (int) NBmode,
                        (int) nf_comb, 1.0f, grid->cslew, (int) nf_comb, st->pow_res_ema,
                        (int) NBmode, 0.0f, st->cost_ctf, (int) NBmode);
            for (uint32_t c = 0; c < nc; c++)
            {
                float       *dst = &st->cost_res[(size_t) c * NBmode];
                const float *src = &st->cost_ctf[(size_t) c * NBmode];
                for (uint32_t m = 0; m < NBmode; m++)
                {
                    dst[m] += st->d_lam_m[m] * src[m];
                }
            }
            cblas_sgemm(CblasRowMajor, CblasNoTrans, CblasNoTrans, (int) nc, (int) NBmode,
                        (int) nf_comb, 1.0f, grid->cslew, (int) nf_comb, st->xre_or_ema,
                        (int) NBmode, 0.0f, st->cost_ctf, (int) NBmode);
            for (uint32_t c = 0; c < nc; c++)
            {
                float       *dst = &st->cost_x[(size_t) c * NBmode];
                const float *src = &st->cost_ctf[(size_t) c * NBmode];
                for (uint32_t m = 0; m < NBmode; m++)
                {
                    dst[m] += st->d_lam_m[m] * src[m];
                }
            }
        }
#else
        uint32_t m_dyn_end = (kern->mode == 2 && kern->nmode > 0) ? kern->nmode : 0u;
#    pragma omp parallel for schedule(dynamic, 4)
        for (uint32_t m = m_dyn_end; m < NBmode; m++)
        {
            float dl = st->d_lam_m[m];
            if (dl <= 1.0e-6f)
            {
                continue;
            }
            int do_pf = (any_pf_active && st->pf_active[m]);
            for (uint32_t c = 0; c < nc; c++)
            {
                const float *crow = &grid->cslew[(size_t) c * nf_comb];
                double       c_ol = 0.0;
                double       c_po = 0.0;
                double       c_pr = 0.0;
                double       c_px = 0.0;
                for (uint32_t k = 0; k < nf_comb; k++)
                {
                    double cw   = (double) crow[k];
                    size_t kidx = (size_t) k * NBmode + m;
                    c_ol       += cw * (double) st->pow_ema[kidx];
                    if (do_pf)
                    {
                        c_po += cw * (double) st->pow_ol_pf_ema[kidx];
                        c_pr += cw * (double) st->pow_res_ema[kidx];
                        c_px += cw * (double) st->xre_or_ema[kidx];
                    }
                }
                size_t cidx         = (size_t) c * NBmode + m;
                st->cost_mat[cidx] += (float) ((double) dl * c_ol);
                if (do_pf)
                {
                    st->cost_ol_pf[cidx] += (float) ((double) dl * c_po);
                    st->cost_res[cidx]   += (float) ((double) dl * c_pr);
                    st->cost_x[cidx]     += (float) ((double) dl * c_px);
                }
            }
        }
#endif
    }
}

/* Stage 6b: Refine costs on m < kern->nmode when per-mode dynpsol FIR kernel is loaded */
static void refine_permode_fir_costs(MOPT_STATE           *st,
                                     const MOPT_CFG       *cfg,
                                     const MOPT_FREQ_GEOM *fg,
                                     const MOPT_GRID      *grid,
                                     const MOPT_KERN      *kern,
                                     int                   any_pf_active)
{
    if (kern->mode != 2u || kern->nmode == 0u)
    {
        return;
    }

    uint32_t NBmode  = st->NBmode;
    uint32_t nc      = grid->ncand;
    uint32_t nf_comb = fg->nf_comb;
    uint32_t n_dyn   = kern->nmode;

#pragma omp parallel
    {
        float  *ht    = (float *) malloc(sizeof(float) * kern->ntaps);
        double *hcr   = (double *) malloc(sizeof(double) * nf_comb);
        double *hci   = (double *) malloc(sizeof(double) * nf_comb);
        double *hdr   = (double *) malloc(sizeof(double) * MOPT_DENSE_NF);
        double *hdi   = (double *) malloc(sizeof(double) * MOPT_DENSE_NF);
        double *cos_c = (double *) malloc(sizeof(double) * nf_comb);
        double *sin_c = (double *) malloc(sizeof(double) * nf_comb);
        if (ht && hcr && hci && hdr && hdi && cos_c && sin_c)
        {
            for (uint32_t k = 0; k < nf_comb; k++)
            {
                cos_c[k] = cos(fg->w_comb[k]);
                sin_c[k] = sin(fg->w_comb[k]);
            }
#pragma omp for schedule(static)
            for (uint32_t m = 0; m < n_dyn; m++)
            {
                int do_pf = (any_pf_active && st->pf_active[m]);
                for (uint32_t l = 0; l < kern->ntaps; l++)
                {
                    ht[l] = kern->h_diag[(size_t) l * n_dyn + m];
                }
                mopt_eval_plant_resp(ht, kern->ntaps, cfg->cur_lat, fg->w_dense, MOPT_DENSE_NF, hdr,
                                     hdi);
                mopt_eval_plant_resp(ht, kern->ntaps, cfg->cur_lat, fg->w_comb, nf_comb, hcr, hci);
                for (uint32_t c = 0; c < nc; c++)
                {
                    size_t cidx = (size_t) c * NBmode + m;
                    double gv   = (double) grid->g_eff[c];
                    double av   = (double) grid->alpha[c];
                    if (!mopt_is_stable_pair(gv, av, (double) cfg->cur_msmax, hdr, hdi, fg->cos_wd,
                                             fg->sin_wd))
                    {
                        st->cost_mat[cidx] = 1.0e30f;
                        if (do_pf)
                        {
                            st->cost_ol_pf[cidx] = 1.0e30f;
                            st->cost_res[cidx]   = 1.0e30f;
                            st->cost_x[cidx]     = 1.0e30f;
                        }
                        continue;
                    }
                    double acc   = 0.0;
                    double acc_o = 0.0;
                    double acc_r = 0.0;
                    double acc_x = 0.0;
                    double dlm   = (double) st->d_lam_m[m];
                    for (uint32_t k = 0; k < nf_comb; k++)
                    {
                        double dr    = 1.0 - av * cos_c[k];
                        double di    = av * sin_c[k];
                        double d2    = dr * dr + di * di;
                        double clr   = dr + gv * hcr[k];
                        double cli   = di + gv * hci[k];
                        double cl2   = clr * clr + cli * cli;
                        double lam_k = (k == 0u)
                                           ? dlm
                                           : ((double) cfg->lam_dm +
                                              (double) cfg->lam_slew * fg->slew_w[k] +
                                              dlm * (1.0 + 4.0 * fg->slew_w[k]));
                        double wt    = (cl2 > 1.0e-15) ? ((d2 + lam_k * gv * gv) / cl2) : 1.0;
                        size_t kidx  = (size_t) k * NBmode + m;
                        acc         += wt * (double) st->pow_ema[kidx];
                        if (do_pf)
                        {
                            acc_o += wt * (double) st->pow_ol_pf_ema[kidx];
                            acc_r += wt * (double) st->pow_res_ema[kidx];
                            acc_x += wt * (double) st->xre_or_ema[kidx];
                        }
                    }
                    st->cost_mat[cidx] = (float) acc;
                    if (do_pf)
                    {
                        st->cost_ol_pf[cidx] = (float) acc_o;
                        st->cost_res[cidx]   = (float) acc_r;
                        st->cost_x[cidx]     = (float) acc_x;
                    }
                }
            }
        }
        free(ht);
        free(hcr);
        free(hci);
        free(hdr);
        free(hdi);
        free(cos_c);
        free(sin_c);
    }
}

/* Stage 6c: Normalize cost matrices by open-loop mean-square & compute modal SNR & PF HF slew */
static double normalize_costs_and_snr(MOPT_STATE           *st,
                                      const MOPT_FREQ_GEOM *fg,
                                      const MOPT_GRID      *grid,
                                      int                   any_pf_active)
{
    uint32_t NBmode   = st->NBmode;
    uint32_t nc       = grid->ncand;
    uint32_t nf_comb  = fg->nf_comb;
    double   sum_ol_v = 0.0;

    for (uint32_t m = 0; m < NBmode; m++)
    {
        double tot_m = 0.0;
        for (uint32_t k = 0; k < nf_comb; k++)
        {
            tot_m += (double) st->pow_ema[(size_t) k * NBmode + m];
        }
        sum_ol_v          += tot_m;
        st->ol_tot_vec[m]  = (float) tot_m;
        double nv          = (double) st->nvar_ema[m];
        double nveff       = (nv > (double) st->rv_ol_vec[m]) ? nv : (double) st->rv_ol_vec[m];
        double sn          = (tot_m > nveff) ? ((tot_m - nveff) / (nveff + 1.0e-24)) : 0.0;
        st->mode_snr[m]    = (float) sn;
        double inv_m       = (tot_m > 1.0e-24) ? (1.0 / tot_m) : 0.0;
        for (uint32_t c = 0; c < nc; c++)
        {
            st->cost_eb[(size_t) c * NBmode + m] =
                (float) ((double) st->cost_mat[(size_t) c * NBmode + m] * inv_m);
        }
        st->pf_hf_var[m] = 0.0f;
        if (any_pf_active && st->pf_active[m])
        {
            double tot_pf  = 0.0;
            double slew_pf = 0.0;
            for (uint32_t k = 0; k < nf_comb; k++)
            {
                size_t kidx = (size_t) k * NBmode + m;
                double po   = (double) st->pow_ol_pf_ema[kidx];
                tot_pf     += po;
                double spf  = po + (double) st->pow_res_ema[kidx] -
                              2.0 * (double) st->xre_or_ema[kidx];
                if (spf > 0.0)
                {
                    /* Deconvolve fractional-delay |H_plant(w)|^2 WFS attenuation so
                     * high-frequency cmd_pf slew on the physical DM is measured accurately. */
                    double h2 = (double) grid->h2_plant[k];
                    slew_pf  += fg->slew_w[k] * (spf / h2);
                }
            }
            double inv_pf    = (tot_pf > 1.0e-24) ? (1.0 / tot_pf) : 0.0;
            st->pf_hf_var[m] = (float) (slew_pf * inv_pf);
            for (uint32_t c = 0; c < nc; c++)
            {
                size_t cidx           = (size_t) c * NBmode + m;
                st->cost_ol_eb[cidx]  = (float) ((double) st->cost_ol_pf[cidx] * inv_pf);
                st->cost_res_eb[cidx] = (float) ((double) st->cost_res[cidx] * inv_pf);
                st->cost_x_eb[cidx]   = (float) ((double) st->cost_x[cidx] * inv_pf);
            }
        }
    }
    return sum_ol_v;
}

/* Stage 6d: Optional faint-mode eofPFmat -> IIR transfer prior on non-PF modes */
static void apply_pfmat_iir_prior(MOPT_STATE           *st,
                                  const MOPT_CFG       *cfg,
                                  const MOPT_FREQ_GEOM *fg,
                                  const MOPT_GRID      *grid,
                                  const float          *pfmat_arr,
                                  uint32_t              pfmat_stride,
                                  int                   pfmat_live)
{
    if (cfg->pf_prior_w <= 1.0e-5f || pfmat_arr == NULL || !pfmat_live)
    {
        return;
    }

    uint32_t NBmode  = st->NBmode;
    uint32_t nc      = grid->ncand;
    uint32_t nf_comb = fg->nf_comb;
    uint32_t p_eff   = 0u;
    uint32_t b_eff   = 1u;
    if (cfg->pf_blocksize > 0u && (pfmat_stride % cfg->pf_blocksize) == 0u)
    {
        b_eff = cfg->pf_blocksize;
        p_eff = pfmat_stride / b_eff;
    }
    else if (cfg->pf_order > 0u && (pfmat_stride % cfg->pf_order) == 0u)
    {
        p_eff = cfg->pf_order;
        b_eff = pfmat_stride / p_eff;
    }
    if (p_eff < 1u || p_eff > 64u)
    {
        return;
    }

#pragma omp parallel
    {
        double *fr = (double *) malloc(sizeof(double) * nf_comb);
        double *fi = (double *) malloc(sizeof(double) * nf_comb);
        if (fr && fi)
        {
#pragma omp for schedule(static)
            for (uint32_t m = 0; m < NBmode; m++)
            {
                if (st->pf_active[m])
                {
                    continue;
                }
                double sn      = (double) st->mode_snr[m];
                double sn_gate = 1.0 / (1.0 + (sn / 0.8) * (sn / 0.8));
                if (sn_gate < 0.05)
                {
                    continue;
                }
                double tot_m = 0.0;
                for (uint32_t k = 0; k < nf_comb; k++)
                {
                    tot_m += (double) st->pow_ema[(size_t) k * NBmode + m];
                }
                if (tot_m <= 1.0e-24)
                {
                    continue;
                }
                const float *row_pf = &pfmat_arr[(size_t) m * pfmat_stride];
                uint32_t     jloc   = m % b_eff;
                for (uint32_t k = 0; k < nf_comb; k++)
                {
                    double wr = 0.0;
                    double wi = 0.0;
                    double wk = fg->w_comb[k];
                    for (uint32_t tap = 0; tap < p_eff; tap++)
                    {
                        double fv  = (double) row_pf[(size_t) tap * b_eff + jloc];
                        double ang = wk * (double) tap;
                        wr        += fv * cos(ang);
                        wi        -= fv * sin(ang);
                    }
                    fr[k] = wr;
                    fi[k] = wi;
                }
                double w_pr = (double) cfg->pf_prior_w * sn_gate / tot_m;
                for (uint32_t c = 0; c < nc; c++)
                {
                    const float *cr = &grid->cint_r[(size_t) c * nf_comb];
                    const float *ci = &grid->cint_i[(size_t) c * nf_comb];
                    double       d2 = 0.0;
                    for (uint32_t k = 0; k < nf_comb; k++)
                    {
                        double dr = (double) cr[k] - fr[k];
                        double di = (double) ci[k] - fi[k];
                        d2       += (double) st->pow_ema[(size_t) k * NBmode + m] *
                                    (dr * dr + di * di);
                    }
                    st->cost_eb[(size_t) c * NBmode + m] += (float) (w_pr * d2);
                }
            }
        }
        free(fr);
        free(fi);
    }
}

/* Stage 7: Fast 48-bin James-Stein radial EB pooling (OL & matched PF triplet) */
static void apply_radial_eb_pooling(MOPT_STATE      *st,
                                    const MOPT_CFG  *cfg,
                                    const MOPT_GRID *grid,
                                    int              any_pf_active,
                                    MOPT_COST_VIEWS *views)
{
    uint32_t NBmode = st->NBmode;
    uint32_t nc     = grid->ncand;
    uint32_t n_free = (cfg->n_free < NBmode) ? cfg->n_free : NBmode;

    views->cost_use     = st->cost_eb;
    views->cost_ol_use  = st->cost_ol_eb;
    views->cost_res_use = st->cost_res_eb;
    views->cost_x_use   = st->cost_x_eb;

    if (cfg->eb_enable == 0 || cfg->eb_bw <= 1.0e-3f || NBmode <= n_free + 4u)
    {
        return;
    }

    memcpy(st->cost_ctf, st->cost_eb, sizeof(float) * (size_t) nc * NBmode);
    if (any_pf_active)
    {
        memcpy(st->cost_ol_pool, st->cost_ol_eb, sizeof(float) * (size_t) nc * NBmode);
        memcpy(st->cost_res_pool, st->cost_res_eb, sizeof(float) * (size_t) nc * NBmode);
        memcpy(st->cost_x_pool, st->cost_x_eb, sizeof(float) * (size_t) nc * NBmode);
    }

    double   inv2bw2 = 0.5 / ((double) cfg->eb_bw * (double) cfg->eb_bw);
    uint32_t nb_eff  = NBmode - n_free;
    if (nb_eff > MOPT_EB_NBINS)
    {
        nb_eff = MOPT_EB_NBINS;
    }
    double r_min  = (double) st->r_coord[n_free];
    double r_max  = (double) st->r_coord[NBmode - 1u];
    double r_span = (r_max - r_min > 1.0e-6) ? (r_max - r_min) : 1.0;

    double rc[MOPT_EB_NBINS];
    double bin_cnt[MOPT_EB_NBINS];
    double bin_pcnt[MOPT_EB_NBINS];
    double sm_w[MOPT_EB_NBINS];
    double sm_pw[MOPT_EB_NBINS];
    for (uint32_t b = 0; b < nb_eff; b++)
    {
        rc[b]       = r_min + r_span * (double) b / (double) (nb_eff - 1u);
        bin_cnt[b]  = 0.0;
        bin_pcnt[b] = 0.0;
        sm_w[b]     = 0.0;
        sm_pw[b]    = 0.0;
    }

    size_t n_bmat = (size_t) nb_eff * nc;
    memset(st->eb_bin_y, 0, sizeof(double) * n_bmat);
    memset(st->eb_sm_y, 0, sizeof(double) * n_bmat);
    if (any_pf_active)
    {
        memset(st->eb_bin_a, 0, sizeof(double) * n_bmat);
        memset(st->eb_bin_b, 0, sizeof(double) * n_bmat);
        memset(st->eb_bin_d, 0, sizeof(double) * n_bmat);
        memset(st->eb_sm_a, 0, sizeof(double) * n_bmat);
        memset(st->eb_sm_b, 0, sizeof(double) * n_bmat);
        memset(st->eb_sm_d, 0, sizeof(double) * n_bmat);
    }

    /* Step A: Deposit non-anomalous modes into radial histogram bins */
    for (uint32_t m = n_free; m < NBmode; m++)
    {
        double   f = ((double) st->r_coord[m] - r_min) / r_span * (double) (nb_eff - 1u);
        uint32_t b = (uint32_t) lround(f);
        if (b >= nb_eff)
        {
            b = nb_eff - 1u;
        }
        st->eb_bof[m] = b;
        if (st->rv_anom[m] > 2.5f)
        {
            continue;
        }
        bin_cnt[b]    += 1.0;
        double *by_row = &st->eb_bin_y[(size_t) b * nc];
        for (uint32_t c = 0; c < nc; c++)
        {
            by_row[c] += (double) st->cost_eb[(size_t) c * NBmode + m];
        }
        if (any_pf_active && st->pf_active[m])
        {
            bin_pcnt[b]   += 1.0;
            double *ba_row = &st->eb_bin_a[(size_t) b * nc];
            double *bb_row = &st->eb_bin_b[(size_t) b * nc];
            double *bd_row = &st->eb_bin_d[(size_t) b * nc];
            for (uint32_t c = 0; c < nc; c++)
            {
                size_t cidx = (size_t) c * NBmode + m;
                ba_row[c]  += (double) st->cost_ol_eb[cidx];
                bb_row[c]  += (double) st->cost_res_eb[cidx];
                bd_row[c]  += (double) st->cost_x_eb[cidx];
            }
        }
    }

    /* Step B: Gaussian-convolve across radial bins (O(nb_eff^2 * nc)) */
    for (uint32_t b = 0; b < nb_eff; b++)
    {
        double *sy_row = &st->eb_sm_y[(size_t) b * nc];
        double *sa_row = any_pf_active ? &st->eb_sm_a[(size_t) b * nc] : NULL;
        double *sb_row = any_pf_active ? &st->eb_sm_b[(size_t) b * nc] : NULL;
        double *sd_row = any_pf_active ? &st->eb_sm_d[(size_t) b * nc] : NULL;
        for (uint32_t b2 = 0; b2 < nb_eff; b2++)
        {
            double dr = rc[b2] - rc[b];
            double kw = exp(-dr * dr * inv2bw2);
            if (kw < 1.0e-6)
            {
                continue;
            }
            if (bin_cnt[b2] > 0.0)
            {
                sm_w[b]             += kw * bin_cnt[b2];
                const double *by_row = &st->eb_bin_y[(size_t) b2 * nc];
                for (uint32_t c = 0; c < nc; c++)
                {
                    sy_row[c] += kw * by_row[c];
                }
            }
            if (any_pf_active && bin_pcnt[b2] > 0.0)
            {
                sm_pw[b]            += kw * bin_pcnt[b2];
                const double *ba_row = &st->eb_bin_a[(size_t) b2 * nc];
                const double *bb_row = &st->eb_bin_b[(size_t) b2 * nc];
                const double *bd_row = &st->eb_bin_d[(size_t) b2 * nc];
                for (uint32_t c = 0; c < nc; c++)
                {
                    sa_row[c] += kw * ba_row[c];
                    sb_row[c] += kw * bb_row[c];
                    sd_row[c] += kw * bd_row[c];
                }
            }
        }
    }

    /* Step C: Exact LOO James-Stein shrinkage per mode (O(NBmode * nc)) */
#pragma omp parallel for schedule(static)
    for (uint32_t m = n_free; m < NBmode; m++)
    {
        if (st->rv_anom[m] > 2.5f)
        {
            continue;
        }
        double sn      = (double) st->mode_snr[m];
        double sn_gate = 1.0 / (1.0 + (sn / 3.0) * (sn / 3.0));
        if (sn_gate < 0.03)
        {
            continue;
        }
        uint32_t b      = st->eb_bof[m];
        double   w_full = sm_w[b];
        double   w_loo  = w_full - 1.0;
        if (w_full > 1.0e-9 && w_loo > 1.0e-6)
        {
            const double *sy_row = &st->eb_sm_y[(size_t) b * nc];
            double        diff2  = 0.0;
            for (uint32_t c = 0; c < nc; c++)
            {
                double ym  = (double) st->cost_eb[(size_t) c * NBmode + m];
                double ylo = (sy_row[c] - ym) / w_loo;
                double d   = ym - ylo;
                diff2     += d * d;
            }
            diff2        /= (double) nc;
            double ne     = (st->n_eff_m[m] > 64.0f) ? (double) st->n_eff_m[m] : 64.0;
            double v_samp = (2.5 / ne) * (1.0 / (1.0 + 2.0 * sn));
            double w_js   = (diff2 > v_samp) ? (v_samp / diff2) : 1.0;
            w_js         *= sn_gate;
            if (w_js > 0.92)
            {
                w_js = 0.92;
            }
            for (uint32_t c = 0; c < nc; c++)
            {
                double ym  = (double) st->cost_eb[(size_t) c * NBmode + m];
                double ypr = sy_row[c] / w_full;
                st->cost_ctf[(size_t) c * NBmode + m] = (float) ((1.0 - w_js) * ym + w_js * ypr);
            }
        }

        if (any_pf_active && st->pf_active[m])
        {
            double wp_full = sm_pw[b];
            double wp_loo  = wp_full - 1.0;
            if (wp_full > 1.0e-9 && wp_loo > 1.0e-6)
            {
                const double *sa_row = &st->eb_sm_a[(size_t) b * nc];
                const double *sb_row = &st->eb_sm_b[(size_t) b * nc];
                const double *sd_row = &st->eb_sm_d[(size_t) b * nc];
                double        diff2  = 0.0;
                for (uint32_t c = 0; c < nc; c++)
                {
                    double vb  = (double) st->cost_res_eb[(size_t) c * NBmode + m];
                    double blo = (sb_row[c] - vb) / wp_loo;
                    double d   = vb - blo;
                    diff2     += d * d;
                }
                diff2        /= (double) nc;
                double nep    = (st->n_eff_pf[m] > 64.0f) ? (double) st->n_eff_pf[m] : 64.0;
                double v_samp = (2.5 / nep) * (1.0 / (1.0 + 2.0 * sn));
                double w_js   = (diff2 > v_samp) ? (v_samp / diff2) : 1.0;
                w_js         *= sn_gate;
                if (w_js > 0.92)
                {
                    w_js = 0.92;
                }
                for (uint32_t c = 0; c < nc; c++)
                {
                    size_t cidx            = (size_t) c * NBmode + m;
                    double va              = (double) st->cost_ol_eb[cidx];
                    double vb              = (double) st->cost_res_eb[cidx];
                    double vd              = (double) st->cost_x_eb[cidx];
                    st->cost_ol_pool[cidx] =
                        (float) ((1.0 - w_js) * va + w_js * (sa_row[c] / wp_full));
                    st->cost_res_pool[cidx] =
                        (float) ((1.0 - w_js) * vb + w_js * (sb_row[c] / wp_full));
                    st->cost_x_pool[cidx] =
                        (float) ((1.0 - w_js) * vd + w_js * (sd_row[c] / wp_full));
                }
            }
        }
    }

    views->cost_use = st->cost_ctf;
    if (any_pf_active)
    {
        views->cost_ol_use  = st->cost_ol_pool;
        views->cost_res_use = st->cost_res_pool;
        views->cost_x_use   = st->cost_x_pool;
    }
}

void mopt_compute_costs_and_eb(MOPT_STATE           *st,
                               const MOPT_CFG       *cfg,
                               const MOPT_FREQ_GEOM *fg,
                               const MOPT_GRID      *grid,
                               const MOPT_KERN      *kern,
                               int                   any_pf_active,
                               int                   any_d_lam,
                               const float          *pfmat_arr,
                               uint32_t              pfmat_stride,
                               int                   pfmat_live,
                               MOPT_COST_VIEWS      *views_out)
{
    compute_cost_sgemm(st, grid, kern, any_pf_active, any_d_lam);
    refine_permode_fir_costs(st, cfg, fg, grid, kern, any_pf_active);
    views_out->sum_ol_v = normalize_costs_and_snr(st, fg, grid, any_pf_active);
    apply_pfmat_iir_prior(st, cfg, fg, grid, pfmat_arr, pfmat_stride, pfmat_live);
    apply_radial_eb_pooling(st, cfg, grid, any_pf_active, views_out);
}
