// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    pyramidWFStools.h
 * @brief   Function prototypes for Pyramid WFS calibration and telemetry tools
 */

#ifndef _PYRAMIDWFSTOOLS_H
#define _PYRAMIDWFSTOOLS_H

#include "milk_runnable.h"

extern const MILK_RUNNABLE runnable_pyramidWFStools_pyWFSgridmatch;
extern const MILK_RUNNABLE runnable_pyramidWFStools_pyWFStlm;
extern const MILK_RUNNABLE runnable_pyramidWFStools_pyWFSfft;
extern const MILK_RUNNABLE runnable_pyramidWFStools_pyWFSfftcal;
extern const MILK_RUNNABLE runnable_pyramidWFStools_pyWFSdictcal;
extern const MILK_RUNNABLE runnable_pyramidWFStools_pyWFSpetalcal;
extern const MILK_RUNNABLE runnable_pyramidWFStools_pyWFSpetal;

#endif
