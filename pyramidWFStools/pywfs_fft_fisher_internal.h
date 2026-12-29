// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    pywfs_fft_fisher_internal.h
 * @brief   Private cross-unit declarations shared between pywfs_fft_fisher_prop.c
 *          and pywfs_fft_fisher.c (not installed as a public header).
 */

#ifndef PYWFS_FFT_FISHER_INTERNAL_H
#define PYWFS_FFT_FISHER_INTERNAL_H

#include "pywfs_fft_fisher.h"

int  pywfs_fish_lvlstate_init(pywfs_fish_lvlstate_t   *st,
                              const pywfs_fft_level_t *lv,
                              float                    ron_scale2);
void pywfs_fish_lvlstate_free(pywfs_fish_lvlstate_t *st);

int  pywfs_fish_ws_init(pywfs_fish_ws_t *ws,
                        int              max_n,
                        int              max_s,
                        int              max_wf_size,
                        int              need_fftw);
void pywfs_fish_ws_free(pywfs_fish_ws_t *ws);

void pywfs_fish_build_ep(pywfs_fish_lvlstate_t *st, const float *phi, const float *chi);
void pywfs_fish_prop_1t(pywfs_fish_lvlstate_t *st,
                        pywfs_fish_ws_t       *ws,
                        int                    mode,
                        float                  flux,
                        float                  alpha,
                        float                  ron2,
                        const float           *mode_m,
                        float                 *j_out,
                        float                 *norm2_out);

void pywfs_fish_jvp_blk_task(int tid, int nth, void *varg);
void pywfs_fish_syrk_task(int tid, int nth, void *varg);
void pywfs_fish_probe_task(int tid, int nth, void *varg);

#endif /* PYWFS_FFT_FISHER_INTERNAL_H */
