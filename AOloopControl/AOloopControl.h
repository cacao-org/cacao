// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    AOloopControl.h
 * @brief   Function prototypes for Adaptive Optics Control loop engine
 *
 *
 * AO engine uses stream data structure
 *
 *
 */


#ifndef _AOLOOPCONTROL_H
#define _AOLOOPCONTROL_H

#include "milk_runnable.h"

/** @brief Apply modal filtering in mode space (fpsexec "mfilt"). */
extern const MILK_RUNNABLE runnable_AOloopControl_modalfilter;

/** @brief Test input sequence for modal filter. */
extern const MILK_RUNNABLE runnable_AOloopControl_modalfilter_test;

/** @brief Modal control statistics. */
extern const MILK_RUNNABLE runnable_AOloopControl_modalCTRL_stats;

/** @brief Closed-loop modal residual whiteness and predictability monitor. */
extern const MILK_RUNNABLE runnable_AOloopControl_modalwhite;

/** @brief Online single-stage optical-gain estimator via closed-loop DM pokes. */
extern const MILK_RUNNABLE runnable_AOloopControl_modalog;

/** @brief Online per-mode leaky-integrator (gain, leak) autotuner. */
extern const MILK_RUNNABLE runnable_AOloopControl_modalopt;

/** @brief Real-time per-mode AO residual variance breakdown monitor. */
extern const MILK_RUNNABLE runnable_AOloopControl_modalbudget;

/** @brief Apply zonal filtering in DM space (fpsexec "cacao-zonalfilter"). */
extern const MILK_RUNNABLE runnable_AOloopControl_zonalfilter;

#endif
