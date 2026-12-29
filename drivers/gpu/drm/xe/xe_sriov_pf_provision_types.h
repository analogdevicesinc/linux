/* SPDX-License-Identifier: MIT */
/*
 * Copyright © 2025 Intel Corporation
 */

#ifndef _XE_SRIOV_PF_PROVISION_TYPES_H_
#define _XE_SRIOV_PF_PROVISION_TYPES_H_

#include <linux/build_bug.h>

struct xe_vgpu_profile;

/**
 * enum xe_sriov_provisioning_mode - SR-IOV provisioning mode.
 *
 * @XE_SRIOV_PROVISIONING_MODE_AUTO: VFs are provisioned during VFs enabling.
 *                                   Any allocated resources to the VFs will be
 *                                   automatically released when disabling VFs.
 *                                   This is a default mode.
 * @XE_SRIOV_PROVISIONING_MODE_CUSTOM: Explicit VFs provisioning using uABI interfaces.
 *                                     VFs resources remains allocated regardless if
 *                                     VFs are enabled or not.
 * @XE_SRIOV_PROVISIONING_MODE_PROFILE: VFs provisioned using predefined VGPU profile.
 *                                      All VFs resources will be released when disabling VFs
 *                                      and the mode will change back to the auto mode.
 */
enum xe_sriov_provisioning_mode {
	XE_SRIOV_PROVISIONING_MODE_AUTO,
	XE_SRIOV_PROVISIONING_MODE_CUSTOM,
	XE_SRIOV_PROVISIONING_MODE_PROFILE,
};
static_assert(XE_SRIOV_PROVISIONING_MODE_AUTO == 0);

/**
 * struct xe_sriov_pf_provision - Data used by the PF provisioning.
 */
struct xe_sriov_pf_provision {
	/** @mode: selected provisioning mode. */
	enum xe_sriov_provisioning_mode mode;
	/** @profile: VGPU profile used in the profile mode, NULL otherwise. */
	const struct xe_vgpu_profile *profile;
};

#endif
