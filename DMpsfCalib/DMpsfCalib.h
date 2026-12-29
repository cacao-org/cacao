// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    DMpsfCalib.h
 * @brief   Public API and runnable declarations for DM calibration from focal-plane PSF telemetry
 */

#ifndef CACAO_DMPSFCALIB_H
#define CACAO_DMPSFCALIB_H

#include "milk_runnable.h"

extern const MILK_RUNNABLE runnable_DMpsfCalib_dmpsfacq;
extern const MILK_RUNNABLE runnable_DMpsfCalib_dmpsfcal;
extern const MILK_RUNNABLE runnable_DMpsfCalib_dmpsfstrobharm;
extern const MILK_RUNNABLE runnable_DMpsfCalib_dmpsfvibfit;

#endif /* CACAO_DMPSFCALIB_H */
