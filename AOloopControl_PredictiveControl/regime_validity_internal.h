// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    regime_validity_internal.h
 * @brief   Private shared helpers for the regime_validity translation units.
 */

#ifndef CACAO_AOLOOPCONTROL_PC_REGIME_VALIDITY_INTERNAL_H
#define CACAO_AOLOOPCONTROL_PC_REGIME_VALIDITY_INTERNAL_H

#include <stdint.h>
#include <string.h>

#include "AOloopControl_PredictiveControl/regime_validity.h"

static inline int rv_isfinite_d(double x)
{
    uint64_t u;
    memcpy(&u, &x, sizeof(u));
    return ((u >> 52) & 0x7FFULL) != 0x7FFULL;
}

#endif /* CACAO_AOLOOPCONTROL_PC_REGIME_VALIDITY_INTERNAL_H */
