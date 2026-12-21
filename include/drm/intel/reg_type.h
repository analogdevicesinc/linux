/* SPDX-License-Identifier: MIT */
/* Copyright © 2026 Intel Corporation */

#ifndef __DRM_INTEL_REG_TYPE_H__
#define __DRM_INTEL_REG_TYPE_H__

#include <linux/types.h>

typedef struct {
	u32 reg;
} __intel_reg_t;

#define _MMIO(r) ((const __intel_reg_t){ .reg = (r) })

#endif
