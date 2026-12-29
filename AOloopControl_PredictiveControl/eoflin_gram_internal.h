// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    eoflin_gram_internal.h
 * @brief   Private cross-unit declarations shared between eoflin_gram.c and
 *          eoflin_gram_adapt.c (not installed as a public header).
 */

#ifndef CACAO_AOLOOPCONTROL_PC_EOFLIN_GRAM_INTERNAL_H
#define CACAO_AOLOOPCONTROL_PC_EOFLIN_GRAM_INTERNAL_H

#include "eoflin_phys.h"

static inline double eofpf_gram_desc_dist2_scaled(const EOFPF_GRAM_STATE *gs,
                                                  const double            a[EOFPF_REG_DIM],
                                                  const double            b[EOFPF_REG_DIM])
{
    double s = 0.0;
    for (int i = 0; i < EOFPF_REG_DIM; i++)
    {
        double sc = (gs != NULL && gs->desc_scale[i] > 0.0) ? gs->desc_scale[i] : 1.0;
        double d  = sc * (a[i] - b[i]);
        s        += d * d;
    }
    return s;
}

void eofpf_gram_compact_drop(EOFPF_GRAM_STATE *gs, uint32_t drop_k);
void eofpf_gram_merge_into(EOFPF_GRAM_STATE *gs, uint32_t ui, uint32_t uj);

#endif /* CACAO_AOLOOPCONTROL_PC_EOFLIN_GRAM_INTERNAL_H */
