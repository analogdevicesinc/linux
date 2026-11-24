// SPDX-License-Identifier: BSD-3-Clause-Clear
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */
#include "../hal.h"
#include "../hif.h"
#include "hal.h"
#include "hal_qcn9575.h"

static const struct ath12k_hw_version_map ath12k_wifi8_hw_ver_map[] = {
	[ATH12K_HW_QCN9575_HW20] = {
		.hw_regs = &qcn9575_regs,
	},
};

void ath12k_wifi8_hal_init(struct ath12k_base *ab)
{
	struct ath12k_hal *hal = &ab->hal;

	memset(hal, 0, sizeof(*hal));

	hal->regs = ath12k_wifi8_hw_ver_map[ab->hw_rev].hw_regs;
}
