// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    AOloopControl_PredictiveControl_applyEOFPF.c
 * @brief   Low-latency SIMD/OpenMP real-time application of block cross-mode EOF filter
 */

#ifdef _OPENMP
#    include <omp.h>
#endif
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "milk_runnable.h"
#include "COREMOD_memory/COREMOD_memory.h"
#include "processinfo.h"

#include "AOloopControl_PredictiveControl/AOloopControl_PredictiveControl.h"
#include "AOloopControl_PredictiveControl/eofpf_trans.h"

#define EOFPF_MAX_ORDER 64
#define EOFPF_MAX_BLOCK 512

static uint64_t p_loopindex                             = 0;
static char     p_indata[FUNCTION_PARAMETER_STRMAXLEN]  = "aol0_modevalOL";
static char     p_PFmat[FUNCTION_PARAMETER_STRMAXLEN]      = "aol0_eofPFmat";
static char     p_PFmat_vel[FUNCTION_PARAMETER_STRMAXLEN]  = "aol0_eofPFmat_vel";
static char     p_outdata[FUNCTION_PARAMETER_STRMAXLEN]    = "aol0_modevalPF";
static char     p_outdata_vel[FUNCTION_PARAMETER_STRMAXLEN] = "aol0_modevalPF_vel";
static char     p_outstat[FUNCTION_PARAMETER_STRMAXLEN]    = "aol0_outPFstat";
static uint32_t p_pforder                                  = 8;
static uint32_t p_diagorder                                = 16;
static uint32_t p_blocksize                                = 128;
static uint32_t p_nbmodemax                                = 4096;
static uint32_t p_rampsteps                                = 64;
static uint32_t p_nthreads                                 = 4;
static int64_t  p_mr_enable                                = 0;
static int64_t  p_trans_mode                               = 0;
static char     p_trans_ops[FUNCTION_PARAMETER_STRMAXLEN]  = "";
static char     p_PFmat_lo[FUNCTION_PARAMETER_STRMAXLEN]   = "";

static uint64_t o_active_frames = 0;

#define FPS_PARAMS_APPLYEOFPF(X)                                                                  \
    X(".AOloopindex", &p_loopindex, FPTYPE_UINT64, 1,                                             \
      FPFLAG_DEFAULT_INPUT | FPFLAG_PRIMARY_CLI_INPUT, "AO loop index")                           \
    X(".indata", p_indata, FPTYPE_STREAMNAME, 1,                                                  \
      FPFLAG_DEFAULT_TRIGGER_STREAM | FPFLAG_PRIMARY_CLI_INPUT, "input PSOL mode stream")         \
    X(".PFmat", p_PFmat, FPTYPE_STREAMNAME, 1, FPFLAG_DEFAULT_INPUT | FPFLAG_PRIMARY_CLI_INPUT,   \
      "input block-EOF matrix [(PForder*B) x NBmode]")                                            \
    X(".PFmat_vel", p_PFmat_vel, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,   \
      "optional multi-rate velocity block-EOF matrix")                                            \
    X(".outdata", p_outdata, FPTYPE_STREAMNAME, 1,                                                \
      FPFLAG_DEFAULT_INPUT | FPFLAG_PRIMARY_CLI_INPUT, "output predicted mode stream")            \
    X(".outdata_vel", p_outdata_vel, FPTYPE_STREAMNAME, 0,                                        \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT, "optional multi-rate velocity mode stream")         \
    X(".outPFstat", p_outstat, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,     \
      "output per-mode active status [0..1]")                                                     \
    X(".PForder", &p_pforder, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,          \
      "EOF lookback tap order (1..64)")                                                           \
    X(".diagorder", &p_diagorder, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,      \
      "bootstrap diag AR order (1..64)")                                                          \
    X(".blocksize", &p_blocksize, FPTYPE_UINT32, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,      \
      "coupled mode block size B (1..512)")                                                       \
    X(".NBmodeMax", &p_nbmodemax, FPTYPE_UINT32, 0,                                               \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "max modes predicted")           \
    X(".rampsteps", &p_rampsteps, FPTYPE_UINT32, 0,                                               \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "fade-in ramp steps")            \
    X(".nthreads", &p_nthreads, FPTYPE_UINT32, 0,                                                 \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN, "OpenMP threads across blocks")  \
    X(".mr_enable", &p_mr_enable, FPTYPE_ONOFF, 0,                                                \
      FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT | FPFLAG_WRITERUN,                                  \
      "enable multi-rate position+velocity prediction")                                           \
    X(".trans_mode", &p_trans_mode, FPTYPE_ONOFF, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,     \
      "block-free [Self,Dx,Dy] translation-basis EOF application mode")                           \
    X(".trans_ops", p_trans_ops, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,   \
      "optional sparse (Dx,Dy) SHM stream (empty => <PFmat>_trans)")                              \
    X(".PFmat_lo", p_PFmat_lo, FPTYPE_STREAMNAME, 0, FPFLAG_DEFAULT_INPUT | FPFLAG_CLI_INPUT,     \
      "optional low-order core SHM stream (empty => <PFmat>_lo)")                                 \
    X(".out.active_frames", &o_active_frames, FPTYPE_UINT64, 0, FPFLAG_DEFAULT_OUTPUT,            \
      "frames predicted with trained filter")

MILK_PARAMS_DEFINE(cacaopc_applyEOFPF, FPS_PARAMS_APPLYEOFPF);

static IMGID apply_try_connect_optional_stream(const char *name)
{
    IMGID img = { .ID = -1 };
    if (name[0] != '\0')
    {
        img = imgid_make_from_name(name);
        resolveIMGID(&img, ERRMODE_NULL, dcimg, dcnimg);
        if (img.ID == -1)
        {
            read_sharedmem_image(img.name, dcimg, dcnimg);
            resolveIMGID(&img, ERRMODE_NULL, dcimg, dcnimg);
        }
    }
    return img;
}

static MILK_HOT errno_t applyEOFPF_compute(const MILK_RUNNABLE *self)
{
    IMGID imgin = imgid_make_from_fpskey(p_indata, dcfpsname, ".indata");
    resolveIMGID(&imgin, ERRMODE_WARN, dcimg, dcnimg);
    if (imgin.ID == -1)
    {
        return RETURN_FAILURE;
    }

    uint32_t NBmode = imgin.md[0].size[0] * imgin.md[0].size[1];
    if (NBmode == 0)
    {
        return RETURN_FAILURE;
    }

    uint32_t P = p_pforder;
    if (P < 1)
    {
        P = 1;
    }
    if (P > EOFPF_MAX_ORDER)
    {
        P = EOFPF_MAX_ORDER;
    }

    uint32_t P_diag = p_diagorder;
    if (P_diag < P)
    {
        P_diag = P;
    }
    if (P_diag > EOFPF_MAX_ORDER)
    {
        P_diag = EOFPF_MAX_ORDER;
    }
    uint32_t diag_tail = P_diag - P;

    uint32_t B = p_blocksize;
    if (B < 1)
    {
        B = 1;
    }
    if (B > EOFPF_MAX_BLOCK)
    {
        B = EOFPF_MAX_BLOCK;
    }
    if (B > NBmode)
    {
        B = NBmode;
    }

    int trans_mode = (p_trans_mode != 0);
    if (!trans_mode)
    {
        const char *env_tr = getenv("CACAO_PF_TRANS");
        if (env_tr != NULL &&
            (strcmp(env_tr, "1") == 0 || strcmp(env_tr, "ON") == 0 || strcmp(env_tr, "on") == 0))
        {
            trans_mode = 1;
        }
    }

    uint32_t pb_len   = trans_mode ? (3u * P) : (P * B);
    uint32_t stride   = pb_len + diag_tail;
    IMGID    imgPFmat = apply_try_connect_optional_stream(p_PFmat);
    if (imgPFmat.ID != -1 && imgPFmat.im != NULL)
    {
        uint32_t mc = imgPFmat.md[0].size[0];
        int      ok = (imgPFmat.md[0].naxis == 2 && imgPFmat.md[0].datatype == _DATATYPE_FLOAT &&
                       imgPFmat.md[0].size[1] == NBmode);
        if (ok && mc >= pb_len && P + (mc - pb_len) <= EOFPF_MAX_ORDER)
        {
            diag_tail = mc - pb_len;
            P_diag    = P + diag_tail;
            stride    = mc;
        }
        else if (ok && trans_mode && mc >= 3u && (mc % 3u == 0u) && (mc / 3u) <= EOFPF_MAX_ORDER)
        {
            P         = mc / 3u;
            P_diag    = P;
            diag_tail = 0u;
            pb_len    = 3u * P;
            stride    = mc;
        }
        else if (ok && !trans_mode && mc >= B && (mc % B == 0u) && (mc / B) <= EOFPF_MAX_ORDER)
        {
            P         = mc / B;
            P_diag    = P;
            diag_tail = 0u;
            pb_len    = P * B;
            stride    = mc;
        }
        else
        {
            imgid_free(&imgPFmat);
            imgPFmat.ID = -1;
        }
    }
    if (imgPFmat.ID == -1)
    {
        imgPFmat = stream_connect_create_2Df32(p_PFmat, stride, NBmode);
    }
    uint32_t mat_cols = imgPFmat.md[0].size[0];
    if (mat_cols >= pb_len)
    {
        uint32_t dt = mat_cols - pb_len;
        if (P + dt <= EOFPF_MAX_ORDER)
        {
            diag_tail = dt;
            P_diag    = P + diag_tail;
            stride    = mat_cols;
        }
    }
    else if (trans_mode && mat_cols >= 3u && (mat_cols % 3u == 0u))
    {
        uint32_t p_live = mat_cols / 3u;
        if (p_live >= 1u && p_live <= EOFPF_MAX_ORDER)
        {
            P         = p_live;
            P_diag    = P;
            diag_tail = 0u;
            pb_len    = 3u * P;
            stride    = pb_len;
        }
    }
    else if (!trans_mode && mat_cols >= B && (mat_cols % B == 0))
    {
        uint32_t p_live = mat_cols / B;
        if (p_live >= 1 && p_live <= EOFPF_MAX_ORDER)
        {
            P         = p_live;
            P_diag    = P;
            diag_tail = 0;
            pb_len    = P * B;
            stride    = pb_len;
        }
    }
    uint32_t P_ring = P_diag;

    char trans_ops_name[FUNCTION_PARAMETER_STRMAXLEN + 16];
    char pf_lo_name[FUNCTION_PARAMETER_STRMAXLEN + 16];
    if (p_trans_ops[0] != '\0')
    {
        snprintf(trans_ops_name, sizeof(trans_ops_name), "%s", p_trans_ops);
    }
    else
    {
        snprintf(trans_ops_name, sizeof(trans_ops_name), "%s_trans", p_PFmat);
    }
    if (p_PFmat_lo[0] != '\0')
    {
        snprintf(pf_lo_name, sizeof(pf_lo_name), "%s", p_PFmat_lo);
    }
    else
    {
        snprintf(pf_lo_name, sizeof(pf_lo_name), "%s_lo", p_PFmat);
    }

    IMGID           img_tops = { .ID = -1 };
    IMGID           img_pflo = { .ID = -1 };
    EOFPF_TRANS_OPS tops;
    memset(&tops, 0, sizeof(tops));
    uint64_t tops_cnt = 0u;
    if (trans_mode)
    {
        img_tops = apply_try_connect_optional_stream(trans_ops_name);
        if (img_tops.ID != -1 && img_tops.im != NULL && img_tops.md[0].cnt0 > 0 &&
            img_tops.md[0].naxis == 3 && img_tops.md[0].size[2] == 3)
        {
            if (eofpf_trans_from_shm_array(&tops, img_tops.im->array.F, img_tops.md[0].size[0],
                                           img_tops.md[0].size[1]) > 0)
            {
                tops_cnt = img_tops.md[0].cnt0;
            }
        }
        img_pflo = apply_try_connect_optional_stream(pf_lo_name);
    }

    IMGID imgout     = stream_connect_create_2Df32(p_outdata, NBmode, 1);
    IMGID imgoutstat = stream_connect_create_2Df32(p_outstat, NBmode, 1);

    char vel_mat_name[FUNCTION_PARAMETER_STRMAXLEN + 16];
    char vel_out_name[FUNCTION_PARAMETER_STRMAXLEN + 16];
    if (p_PFmat_vel[0] != '\0' && strcmp(p_PFmat_vel, "aol0_eofPFmat_vel") != 0)
    {
        snprintf(vel_mat_name, sizeof(vel_mat_name), "%s", p_PFmat_vel);
    }
    else
    {
        snprintf(vel_mat_name, sizeof(vel_mat_name), "%s_vel", p_PFmat);
    }
    if (p_outdata_vel[0] != '\0' && strcmp(p_outdata_vel, "aol0_modevalPF_vel") != 0)
    {
        snprintf(vel_out_name, sizeof(vel_out_name), "%s", p_outdata_vel);
    }
    else
    {
        snprintf(vel_out_name, sizeof(vel_out_name), "%s_vel", p_outdata);
    }

    IMGID imgPFmat_vel = stream_connect_create_2Df32(vel_mat_name, stride, NBmode);
    IMGID imgout_vel   = stream_connect_create_2Df32(vel_out_name, NBmode, 1);

    memset(imgout.im->array.F, 0, sizeof(float) * NBmode);
    memset(imgout_vel.im->array.F, 0, sizeof(float) * NBmode);
    memset(imgoutstat.im->array.F, 0, sizeof(float) * NBmode);
    ImageStreamIO_UpdateIm(imgoutstat.im);
    ImageStreamIO_UpdateIm(imgout_vel.im);

    float *hist_ring = NULL;
    float *hist_tm   = NULL;
    size_t tm_stride = 3u * (size_t) P_ring;
    if (posix_memalign((void **) &hist_ring, 64, sizeof(float) * (size_t) NBmode * P_ring) != 0 ||
        hist_ring == NULL)
    {
        eofpf_trans_free(&tops);
        return RETURN_FAILURE;
    }
    memset(hist_ring, 0, sizeof(float) * (size_t) NBmode * P_ring);
    if (trans_mode)
    {
        if (posix_memalign((void **) &hist_tm, 64,
                           sizeof(float) * (size_t) NBmode * tm_stride) != 0 ||
            hist_tm == NULL)
        {
            free(hist_tm);
            free(hist_ring);
            eofpf_trans_free(&tops);
            return RETURN_FAILURE;
        }
        memset(hist_tm, 0, sizeof(float) * (size_t) NBmode * tm_stride);
    }

    float *out_buf     = NULL;
    float *out_vel_buf = NULL;
    if (posix_memalign((void **) &out_buf, 64, sizeof(float) * NBmode) != 0 || out_buf == NULL ||
        posix_memalign((void **) &out_vel_buf, 64, sizeof(float) * NBmode) != 0 ||
        out_vel_buf == NULL)
    {
        free(out_vel_buf);
        free(out_buf);
        free(hist_tm);
        free(hist_ring);
        eofpf_trans_free(&tops);
        return RETURN_FAILURE;
    }
    memset(out_buf, 0, sizeof(float) * NBmode);
    memset(out_vel_buf, 0, sizeof(float) * NBmode);

    uint32_t max_blocks = trans_mode ? 1u : ((NBmode + B - 1) / B);
    float   *x_pack     = NULL;
    if (posix_memalign((void **) &x_pack, 64, sizeof(float) * (size_t) max_blocks * pb_len) != 0 ||
        x_pack == NULL)
    {
        free(out_vel_buf);
        free(out_buf);
        free(hist_tm);
        free(hist_ring);
        eofpf_trans_free(&tops);
        return RETURN_FAILURE;
    }
    memset(x_pack, 0, sizeof(float) * (size_t) max_blocks * pb_len);

    uint32_t head          = 0;
    uint64_t n_hist        = 0;
    uint32_t prev_effmodes = 0;
    float    prev_stat_val = -1.0f;
    uint64_t prev_pf_cnt   = 0u;
    o_active_frames        = 0;

    MILK_PROCINFO_INIT(self)
    MILK_PROCINFO_LOOPSTART(self)
    {
        // 1. Insert latest PSOL modal vector into circular tap ring
        const float *a_in = imgin.im->array.F;
        memcpy(&hist_ring[(size_t) head * NBmode], a_in, sizeof(float) * NBmode);
        n_hist++;

        uint32_t eff_modes = (p_nbmodemax < NBmode) ? p_nbmodemax : NBmode;
        uint64_t pf_cnt    = imgPFmat.md[0].cnt0;
        int      pf_ready  = (pf_cnt > 0) && (n_hist >= (uint64_t) P_ring);
        int      nt        = (p_nthreads >= 1 && p_nthreads <= 16) ? (int) p_nthreads : 4;

        if (trans_mode)
        {
            int pf_bumped = (pf_cnt != prev_pf_cnt);
            if (img_tops.ID == -1 && (pf_bumped || n_hist == 1u || (n_hist & 63u) == 0u))
            {
                img_tops = apply_try_connect_optional_stream(trans_ops_name);
            }
            if (img_tops.ID != -1 && img_tops.im != NULL)
            {
                uint64_t tc = img_tops.md[0].cnt0;
                if (tc > 0u && (!tops.ready || tc != tops_cnt) && img_tops.md[0].naxis == 3 &&
                    img_tops.md[0].size[2] == 3)
                {
                    if (eofpf_trans_from_shm_array(&tops, img_tops.im->array.F,
                                                   img_tops.md[0].size[0],
                                                   img_tops.md[0].size[1]) > 0)
                    {
                        tops_cnt = tc;
                    }
                }
            }
            if (img_pflo.ID == -1 && pf_bumped)
            {
                img_pflo = apply_try_connect_optional_stream(pf_lo_name);
            }
            prev_pf_cnt = pf_cnt;

            if (!pf_ready || eff_modes == 0u)
            {
                const uint32_t *restrict col_idx = tops.ready ? tops.col_idx : NULL;
                const float *restrict dx_w       = tops.ready ? tops.dx_w : NULL;
                const float *restrict dy_w       = tops.ready ? tops.dy_w : NULL;
                uint32_t m_tops                  = 0u;
                if (tops.ready)
                {
                    m_tops = (tops.n_modes < NBmode) ? tops.n_modes : NBmode;
                }
                uint32_t k_tops = tops.ready ? tops.K : 0u;
#pragma omp parallel for schedule(static) num_threads(nt) if (nt > 1 && NBmode >= 64u)
                for (uint32_t m = 0; m < NBmode; m++)
                {
                    float gxm = 0.0f;
                    float gym = 0.0f;
                    if (m < m_tops)
                    {
                        const uint32_t *restrict ci = &col_idx[(size_t) m * k_tops];
                        const float *restrict rx    = &dx_w[(size_t) m * k_tops];
                        const float *restrict ry    = &dy_w[(size_t) m * k_tops];
                        for (uint32_t r = 0; r < k_tops; r++)
                        {
                            float av = a_in[ci[r]];
                            gxm     += rx[r] * av;
                            gym     += ry[r] * av;
                        }
                    }
                    float *restrict hm_s = &hist_tm[(size_t) m * tm_stride];
                    hm_s[head]           = a_in[m];
                    hm_s[P_ring + head]  = gxm;
                    hm_s[2u * P_ring + head] = gym;
                }
            }
        }

        int vel_ready = pf_ready && (p_mr_enable == 1) && (imgPFmat_vel.md[0].cnt0 > 0) &&
                        (imgPFmat_vel.md[0].size[0] == stride) &&
                        (imgPFmat_vel.md[0].size[1] == NBmode);

        if (pf_ready && eff_modes > 0)
        {
            const float *restrict pf_w     = imgPFmat.im->array.F;
            const float *restrict pf_w_vel = vel_ready ? imgPFmat_vel.im->array.F : NULL;

            if (eff_modes < NBmode)
            {
                memset(&out_buf[eff_modes], 0, sizeof(float) * (NBmode - eff_modes));
                if (vel_ready)
                {
                    memset(&out_vel_buf[eff_modes], 0, sizeof(float) * (NBmode - eff_modes));
                }
            }

            if (trans_mode)
            {
                size_t   slot_off[EOFPF_MAX_ORDER];
                uint32_t tail_slot[EOFPF_MAX_ORDER];
                for (uint32_t k = 0; k < P; k++)
                {
                    uint32_t slot = (head + P_ring - k) % P_ring;
                    slot_off[k]   = (size_t) slot * NBmode;
                }
                for (uint32_t t = 0; t < diag_tail; t++)
                {
                    tail_slot[t] = (head + P_ring - (P + t)) % P_ring;
                }
                uint32_t seg1 = (head + 1u < P) ? (head + 1u) : P;

                const float *restrict pf_w_lo = NULL;
                uint32_t n_lo_live            = 0u;
                if (img_pflo.ID != -1 && img_pflo.im != NULL && img_pflo.md[0].cnt0 > 0 &&
                    img_pflo.md[0].size[1] >= 2u &&
                    img_pflo.md[0].size[0] == img_pflo.md[0].size[1] * P)
                {
                    n_lo_live = img_pflo.md[0].size[1];
                    if (n_lo_live > eff_modes)
                    {
                        n_lo_live = eff_modes;
                    }
                    pf_w_lo = img_pflo.im->array.F;
                }

                uint32_t lo_stride_k             = (n_lo_live > 0u) ? img_pflo.md[0].size[1] : 0u;
                uint32_t lo_row_len              = lo_stride_k * P;
                const uint32_t *restrict col_idx = tops.ready ? tops.col_idx : NULL;
                const float *restrict dx_w       = tops.ready ? tops.dx_w : NULL;
                const float *restrict dy_w       = tops.ready ? tops.dy_w : NULL;
                uint32_t m_tops                  = 0u;
                if (tops.ready)
                {
                    m_tops = (tops.n_modes < NBmode) ? tops.n_modes : NBmode;
                }
                uint32_t k_tops = tops.ready ? tops.K : 0u;

                /* Fused single-barrier pass: sparse (Dx, Dy) + L1-contiguous mode-major FIR */
#pragma omp parallel for schedule(static) num_threads(nt) if (nt > 1 && NBmode >= 64u)
                for (uint32_t m = 0; m < NBmode; m++)
                {
                    float gxm = 0.0f;
                    float gym = 0.0f;
                    if (m < m_tops)
                    {
                        const uint32_t *restrict ci = &col_idx[(size_t) m * k_tops];
                        const float *restrict rx    = &dx_w[(size_t) m * k_tops];
                        const float *restrict ry    = &dy_w[(size_t) m * k_tops];
                        for (uint32_t r = 0; r < k_tops; r++)
                        {
                            float av = a_in[ci[r]];
                            gxm     += rx[r] * av;
                            gym     += ry[r] * av;
                        }
                    }
                    float *restrict hm_s = &hist_tm[(size_t) m * tm_stride];
                    float *restrict hm_x = hm_s + P_ring;
                    float *restrict hm_y = hm_x + P_ring;
                    hm_s[head]           = a_in[m];
                    hm_x[head]           = gxm;
                    hm_y[head]           = gym;

                    if (m >= eff_modes)
                    {
                        continue;
                    }

                    const float *restrict row    = &pf_w[(size_t) m * stride];
                    const float *restrict w_self = row;
                    const float *restrict w_gx   = row + P;
                    const float *restrict w_gy   = row + 2u * P;
                    float acc                    = w_self[0] * a_in[m] + w_gx[0] * gxm +
                                                   w_gy[0] * gym;
                    for (uint32_t k = 1u; k < seg1; k++)
                    {
                        uint32_t s = head - k;
                        acc       += w_self[k] * hm_s[s] + w_gx[k] * hm_x[s] + w_gy[k] * hm_y[s];
                    }
                    for (uint32_t k = seg1; k < P; k++)
                    {
                        uint32_t s = P_ring + head - k;
                        acc       += w_self[k] * hm_s[s] + w_gx[k] * hm_x[s] + w_gy[k] * hm_y[s];
                    }
                    for (uint32_t t = 0; t < diag_tail; t++)
                    {
                        acc += row[3u * P + t] * hm_s[tail_slot[t]];
                    }
                    if (m < n_lo_live && pf_w_lo != NULL)
                    {
                        const float *restrict lrow = &pf_w_lo[(size_t) m * lo_row_len];
                        for (uint32_t k = 0; k < P; k++)
                        {
                            const float *restrict ak = &hist_ring[slot_off[k]];
                            const float *restrict lk = &lrow[(size_t) k * lo_stride_k];
                            for (uint32_t j = 0; j < n_lo_live; j++)
                            {
                                acc += lk[j] * ak[j];
                            }
                        }
                    }
                    out_buf[m] = acc;

                    if (pf_w_vel != NULL)
                    {
                        const float *restrict vrow    = &pf_w_vel[(size_t) m * stride];
                        const float *restrict w_vself = vrow;
                        const float *restrict w_vgx   = vrow + P;
                        const float *restrict w_vgy   = vrow + 2u * P;
                        float vacc                    = w_vself[0] * a_in[m] + w_vgx[0] * gxm +
                                                        w_vgy[0] * gym;
                        for (uint32_t k = 1u; k < seg1; k++)
                        {
                            uint32_t s = head - k;
                            vacc      += w_vself[k] * hm_s[s] + w_vgx[k] * hm_x[s] +
                                         w_vgy[k] * hm_y[s];
                        }
                        for (uint32_t k = seg1; k < P; k++)
                        {
                            uint32_t s = P_ring + head - k;
                            vacc      += w_vself[k] * hm_s[s] + w_vgx[k] * hm_x[s] +
                                         w_vgy[k] * hm_y[s];
                        }
                        for (uint32_t t = 0; t < diag_tail; t++)
                        {
                            vacc += vrow[3u * P + t] * hm_s[tail_slot[t]];
                        }
                        out_vel_buf[m] = vacc;
                    }
                }
            }
            else
            {
                uint32_t nblocks = (eff_modes + B - 1) / B;
                int      nt_blk  = nt;
                if ((uint32_t) nt_blk > nblocks)
                {
                    nt_blk = (int) nblocks;
                }

                size_t tail_off[EOFPF_MAX_ORDER];
                for (uint32_t t = 0; t < diag_tail; t++)
                {
                    uint32_t slot = (head + P_ring - (P + t)) % P_ring;
                    tail_off[t]   = (size_t) slot * NBmode;
                }

#pragma omp parallel for schedule(static) num_threads(nt_blk) if (nt_blk > 1)
                for (uint32_t blk = 0; blk < nblocks; blk++)
                {
                    uint32_t s0   = blk * B;
                    uint32_t b    = (s0 + B <= eff_modes) ? B : (eff_modes - s0);
                    float   *xblk = &x_pack[(size_t) blk * pb_len];

                    for (uint32_t k = 0; k < P; k++)
                    {
                        uint32_t     slot = (head + P_ring - k) % P_ring;
                        const float *src  = &hist_ring[(size_t) slot * NBmode + s0];
                        float       *dst  = &xblk[(size_t) k * B];
                        memcpy(dst, src, sizeof(float) * b);
                        if (b < B)
                        {
                            memset(&dst[b], 0, sizeof(float) * (B - b));
                        }
                    }

                    for (uint32_t r = 0; r < b; r++)
                    {
                        uint32_t     m            = s0 + r;
                        const float *restrict row = &pf_w[(size_t) m * stride];
                        float acc                 = 0.0f;
#pragma omp simd reduction(+ : acc)
                        for (uint32_t d = 0; d < pb_len; d++)
                        {
                            acc += row[d] * xblk[d];
                        }
                        for (uint32_t t = 0; t < diag_tail; t++)
                        {
                            acc += row[pb_len + t] * hist_ring[tail_off[t] + m];
                        }
                        out_buf[m] = acc;

                        if (pf_w_vel != NULL)
                        {
                            const float *restrict vrow = &pf_w_vel[(size_t) m * stride];
                            float vacc                 = 0.0f;
#pragma omp simd reduction(+ : vacc)
                            for (uint32_t d = 0; d < pb_len; d++)
                            {
                                vacc += vrow[d] * xblk[d];
                            }
                            for (uint32_t t = 0; t < diag_tail; t++)
                            {
                                vacc += vrow[pb_len + t] * hist_ring[tail_off[t] + m];
                            }
                            out_vel_buf[m] = vacc;
                        }
                    }
                }
            }

            o_active_frames++;
            uint32_t rsteps   = (p_rampsteps > 0) ? p_rampsteps : 1;
            float    stat_val = (o_active_frames >= (uint64_t) rsteps)
                                    ? 1.0f
                                    : ((float) o_active_frames / (float) rsteps);

            if (stat_val != prev_stat_val || eff_modes != prev_effmodes)
            {
                prev_stat_val          = stat_val;
                prev_effmodes          = eff_modes;
                imgoutstat.md[0].write = 1;
                for (uint32_t m = 0; m < eff_modes; m++)
                {
                    imgoutstat.im->array.F[m] = stat_val;
                }
                for (uint32_t m = eff_modes; m < NBmode; m++)
                {
                    imgoutstat.im->array.F[m] = 0.0f;
                }
                processinfo_update_output_stream(processinfo, imgoutstat.im, NULL);
            }

            /* Publish velocity stream BEFORE imgout so modalfilter wakes with synchronized pair */
            if (p_mr_enable == 1)
            {
                imgout_vel.md[0].write = 1;
                if (vel_ready)
                {
                    memcpy(imgout_vel.im->array.F, out_vel_buf, sizeof(float) * NBmode);
                }
                else
                {
                    memset(imgout_vel.im->array.F, 0, sizeof(float) * NBmode);
                }
                processinfo_update_output_stream(processinfo, imgout_vel.im, NULL);
            }

            imgout.md[0].write = 1;
            memcpy(imgout.im->array.F, out_buf, sizeof(float) * NBmode);
            processinfo_update_output_stream(processinfo, imgout.im, NULL);
        }
        else
        {
            if (prev_stat_val != 0.0f)
            {
                prev_stat_val          = 0.0f;
                prev_effmodes          = 0;
                imgoutstat.md[0].write = 1;
                memset(imgoutstat.im->array.F, 0, sizeof(float) * NBmode);
                processinfo_update_output_stream(processinfo, imgoutstat.im, NULL);
            }
            if (p_mr_enable == 1)
            {
                imgout_vel.md[0].write = 1;
                memset(imgout_vel.im->array.F, 0, sizeof(float) * NBmode);
                processinfo_update_output_stream(processinfo, imgout_vel.im, NULL);
            }
            imgout.md[0].write = 1;
            memset(imgout.im->array.F, 0, sizeof(float) * NBmode);
            processinfo_update_output_stream(processinfo, imgout.im, NULL);
        }

        head = (head + 1) % P_ring;
    }
    MILK_PROCINFO_END(self)

    if (img_tops.ID != -1)
    {
        imgid_free(&img_tops);
    }
    if (img_pflo.ID != -1)
    {
        imgid_free(&img_pflo);
    }
    eofpf_trans_free(&tops);
    free(x_pack);
    free(out_vel_buf);
    free(out_buf);
    free(hist_tm);
    free(hist_ring);
    return RETURN_SUCCESS;
}

const MILK_RUNNABLE runnable_AOloopControl_PredictiveControl_applyEOFPF = {
    .kind    = MILK_RUNNABLE_FPS,
    .app     = { .fps_name    = "applyEOFPF",
                 .cmdkey      = "applyEOFPF",
                 .description = "apply block cross-mode EOF predictive filter in real time",
                 .description_long =
                     "Apply learned block cross-mode Empirical Orthogonal Functions (VAR(P)) "
                     "transition matrix to live pseudo-open-loop (PSOL) modes and publish "
                     "predicted modal values." },
    .srcfile = __FILE__,
    MILK_PARAMS_REF(cacaopc_applyEOFPF),
    .compute = applyEOFPF_compute,
};
EXPORT_FPSEXEC(cacao, "cacaopc-applyEOFPF", runnable_AOloopControl_PredictiveControl_applyEOFPF);
