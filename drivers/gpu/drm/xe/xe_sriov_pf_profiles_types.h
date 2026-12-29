/* SPDX-License-Identifier: MIT */
/*
 * Copyright © 2026 Intel Corporation
 */

#ifndef _XE_SRIOV_PF_PROFILES_TYPES_H_
#define _XE_SRIOV_PF_PROFILES_TYPES_H_

#include <linux/types.h>

/**
 * struct xe_vgpu_profile - VGPU Profile definition
 */
struct xe_vgpu_profile {
	/** @name: short name of the profile, can't contain spaces */
	char *name;

	/** @desc: full description of this profile */
	char *desc;

	/** @devids: PCI device IDs of the PF for which this profile is applicable */
	u16 *devids;

	/** @num_devids: number of entries in @devids */
	unsigned int num_devids;

	/** @num_vfs: number of VFs supported by this profile */
	u16 num_vfs;

	/** @pf: VGPU PF config */
	struct xe_vgpu_pf_config {
		/** @pf.eq: PF execution quantum */
		u32 eq;
		/** @pf.pt: PF preemption timeout */
		u32 pt;
		/** @pf.priority: PF scheduling priority */
		u32 priority;
	} pf;

	/** @vf: VGPU VFs config */
	struct xe_vgpu_vf_config {
		/** @vf.eq: execution quantum assigned for each VF */
		u32 eq;
		/** @vf.pt: preemption timeout assigned for each VF */
		u32 pt;
		/** @vf.priority: scheduling priority assigned for each VF */
		u32 priority;
		/** @vf.ggtt_size: GGTT size assigned per VF on each tile */
		u64 ggtt_size;
		/**
		 * @vf.vram_size: total VRAM size (if applicable) assigned per VF,
		 * split evenly between tiles
		 */
		u64 vram_size;
		/** @vf.num_ctxs: number of GuC context IDs assigned per VF */
		u32 num_ctxs;
		/** @vf.num_dbs: number of GuC doorbells IDs assigned per VF */
		u32 num_dbs;
	} vf;

	/** @link: list link */
	struct list_head link;
};

/**
 * struct xe_sriov_pf_profiles - PF VGPU profiles management
 */
struct xe_sriov_pf_profiles {
	/** @profiles: list of known VGPU profiles */
	struct list_head profiles;

	/** @holds: number of holds preventing @profiles from being replaced */
	unsigned int holds;
};

#endif
