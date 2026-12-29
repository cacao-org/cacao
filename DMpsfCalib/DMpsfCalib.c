// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    DMpsfCalib.c
 * @brief   Module registration (`cacaodmpsf`) for DM calibration from PSF telemetry
 */

#define MODULE_SHORTNAME_DEFAULT "cacaodmpsf"
#define MODULE_DESCRIPTION       "DM calibration from focal-plane PSF telemetry"

#define _GNU_SOURCE

#include "milk_runnable.h"

#include "DMpsfCalib.h"

static const MILK_RUNNABLE *const runnables[] = { &runnable_DMpsfCalib_dmpsfacq,
                                                  &runnable_DMpsfCalib_dmpsfcal,
                                                  &runnable_DMpsfCalib_dmpsfstrobharm,
                                                  &runnable_DMpsfCalib_dmpsfvibfit };

MILK_MODULE_RUNNABLES(DMpsfCalib, NULL, runnables);
