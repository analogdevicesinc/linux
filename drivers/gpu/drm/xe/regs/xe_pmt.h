/* SPDX-License-Identifier: MIT */
/*
 * Copyright © 2024 Intel Corporation
 */
#ifndef _XE_PMT_H_
#define _XE_PMT_H_

#include "xe_regs.h"

#define BMG_PMT_BASE_OFFSET		0xDB000
#define BMG_DISCOVERY_OFFSET		(SOC_BASE + BMG_PMT_BASE_OFFSET)

#define XE_PMT_BASE_OFFSET		0xE0000

#define BMG_TELEMETRY_OFFSET		(SOC_BASE + XE_PMT_BASE_OFFSET)

/* for CRI discovery and telemetry are in an indexed window */
#define CRI_PMT_OFFSET			(SOC_BASE + XE_PMT_BASE_OFFSET)

#endif
