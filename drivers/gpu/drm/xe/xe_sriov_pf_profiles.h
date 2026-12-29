/* SPDX-License-Identifier: MIT */
/*
 * Copyright © 2026 Intel Corporation
 */

#ifndef _XE_SRIOV_PF_PROFILES_H_
#define _XE_SRIOV_PF_PROFILES_H_

#include <linux/sizes.h>
#include <linux/types.h>

/* XE_SRIOV_PF_PROFILES_BLOB_MAX_SIZE - Max size of the VGPU profiles blob */
#define XE_SRIOV_PF_PROFILES_BLOB_MAX_SIZE	SZ_64K

/* XE_SRIOV_PF_PROFILE_NAME_SIZE - Max size of the VGPU profile name, including NUL */
#define XE_SRIOV_PF_PROFILE_NAME_SIZE		16

struct drm_printer;
struct xe_device;
struct xe_vgpu_profile;

int xe_sriov_pf_profiles_init(struct xe_device *xe);
int xe_sriov_pf_profiles_import(struct xe_device *xe, const void *buf, size_t len);
int xe_sriov_pf_profiles_replace(struct xe_device *xe, const void *buf, size_t len);
bool xe_sriov_pf_profiles_in_use(struct xe_device *xe);
int xe_sriov_pf_profiles_hold(struct xe_device *xe, const char *name);
void xe_sriov_pf_profiles_release(struct xe_device *xe);
void xe_sriov_pf_profiles_print(struct xe_device *xe, struct drm_printer *p);

size_t xe_sriov_pf_profiles_enum_locked(struct xe_device *xe, const char *names[], size_t size);
const struct xe_vgpu_profile *xe_sriov_pf_profiles_find_locked(struct xe_device *xe,
							       const char *name);

#endif
