// SPDX-License-Identifier: MIT
/*
 * Copyright © 2025 Intel Corporation
 */

#include "regs/xe_gtt_defs.h"

#include "xe_assert.h"
#include "xe_device.h"
#include "xe_gt_sriov_pf_config.h"
#include "xe_gt_sriov_pf_policy.h"
#include "xe_lmtt.h"
#include "xe_sriov.h"
#include "xe_sriov_pf.h"
#include "xe_sriov_pf_helpers.h"
#include "xe_sriov_pf_profiles.h"
#include "xe_sriov_pf_provision.h"
#include "xe_sriov_pf_provision_types.h"
#include "xe_sriov_printk.h"
#include "xe_vram.h"

static const char *mode_to_string(enum xe_sriov_provisioning_mode mode)
{
	switch (mode) {
	case XE_SRIOV_PROVISIONING_MODE_AUTO:
		return "auto";
	case XE_SRIOV_PROVISIONING_MODE_CUSTOM:
		return "custom";
	case XE_SRIOV_PROVISIONING_MODE_PROFILE:
		return "profile";
	default:
		return "<invalid>";
	}
}

static bool pf_auto_provisioning_mode(struct xe_device *xe)
{
	xe_assert(xe, IS_SRIOV_PF(xe));

	return xe->sriov.pf.provision.mode == XE_SRIOV_PROVISIONING_MODE_AUTO;
}

static bool pf_custom_provisioning_mode(struct xe_device *xe)
{
	xe_assert(xe, IS_SRIOV_PF(xe));

	return xe->sriov.pf.provision.mode == XE_SRIOV_PROVISIONING_MODE_CUSTOM;
}

static bool pf_profile_provisioning_mode(struct xe_device *xe)
{
	xe_assert(xe, IS_SRIOV_PF(xe));

	return xe->sriov.pf.provision.mode == XE_SRIOV_PROVISIONING_MODE_PROFILE;
}

static int pf_provision_vfs(struct xe_device *xe, unsigned int num_vfs)
{
	struct xe_gt *gt;
	unsigned int id;
	int result = 0;
	int err;

	lockdep_assert_held(xe_sriov_pf_master_mutex(xe));

	for_each_gt(gt, xe, id) {
		err = xe_gt_sriov_pf_config_set_fair_sched_locked(gt, num_vfs);
		result = result ?: err;
		err = xe_gt_sriov_pf_config_set_fair_locked(gt, VFID(1), num_vfs);
		result = result ?: err;
	}

	return result;
}

static void pf_unprovision_vfs(struct xe_device *xe, unsigned int num_vfs)
{
	struct xe_gt *gt;
	unsigned int id;
	unsigned int n;

	lockdep_assert_held(xe_sriov_pf_master_mutex(xe));

	for_each_gt(gt, xe, id)
		for (n = 1; n <= num_vfs; n++)
			xe_gt_sriov_pf_config_release_locked(gt, n, true);
}

static void pf_unprovision_all_vfs(struct xe_device *xe)
{
	pf_unprovision_vfs(xe, xe_sriov_pf_get_totalvfs(xe));
}

/**
 * xe_sriov_pf_provision_vfs() - Provision VFs in auto-mode.
 * @xe: the PF &xe_device
 * @num_vfs: the number of VFs to auto-provision
 *
 * This function can only be called on PF.
 *
 * Return: 0 on success or a negative error code on failure.
 */
int xe_sriov_pf_provision_vfs(struct xe_device *xe, unsigned int num_vfs)
{
	xe_assert(xe, IS_SRIOV_PF(xe));

	guard(mutex)(xe_sriov_pf_master_mutex(xe));

	if (!pf_auto_provisioning_mode(xe))
		return 0;

	return pf_provision_vfs(xe, num_vfs);
}

/**
 * xe_sriov_pf_unprovision_vfs() - Unprovision VFs in auto or profile mode.
 * @xe: the PF &xe_device
 * @num_vfs: the number of VFs to unprovision
 *
 * In the profile mode, this also changes the mode back to the auto mode.
 * This function can only be called on PF.
 *
 * Return: 0 on success or a negative error code on failure.
 */
int xe_sriov_pf_unprovision_vfs(struct xe_device *xe, unsigned int num_vfs)
{
	xe_assert(xe, IS_SRIOV_PF(xe));

	guard(mutex)(xe_sriov_pf_master_mutex(xe));

	if (pf_custom_provisioning_mode(xe))
		return 0;

	pf_unprovision_vfs(xe, num_vfs);

	/*
	 * The VGPU profile only lasts until its VFs are unprovisioned.
	 * The PF EQ, PT and scheduling priority are expected to be already
	 * restored to defaults by the xe_sriov_pf_reprovision_default().
	 */
	if (pf_profile_provisioning_mode(xe)) {
		xe_sriov_dbg(xe, "mode %s changed to %s\n",
			     mode_to_string(XE_SRIOV_PROVISIONING_MODE_PROFILE),
			     mode_to_string(XE_SRIOV_PROVISIONING_MODE_AUTO));
		xe->sriov.pf.provision.mode = XE_SRIOV_PROVISIONING_MODE_AUTO;
		xe->sriov.pf.provision.profile = NULL;
	}

	return 0;
}

static int pf_reprovision_default(struct xe_device *xe)
{
	struct xe_gt *gt;
	unsigned int id;
	int result = 0;
	int err;

	lockdep_assert_held(xe_sriov_pf_master_mutex(xe));

	for_each_gt(gt, xe, id) {
		err = xe_gt_sriov_pf_policy_set_sched_if_idle_locked(gt, false);
		result = result ?: err;
		err = xe_gt_sriov_pf_config_set_exec_quantum_locked(gt, PFID, 0);
		result = result ?: err;
		err = xe_gt_sriov_pf_config_set_preempt_timeout_locked(gt, PFID, 0);
		result = result ?: err;
	}

	return result;
}

/**
 * xe_sriov_pf_reprovision_default() - Reprovision default PF in auto or profile mode.
 * @xe: the PF &xe_device
 *
 * This function can only be called on PF.
 *
 * Return: 0 on success or a negative error code on failure.
 */
int xe_sriov_pf_reprovision_default(struct xe_device *xe)
{
	xe_assert(xe, IS_SRIOV_PF(xe));

	guard(mutex)(xe_sriov_pf_master_mutex(xe));

	if (pf_custom_provisioning_mode(xe))
		return 0;

	return pf_reprovision_default(xe);
}

static int pf_reset_provisioning(struct xe_device *xe)
{
	lockdep_assert_held(xe_sriov_pf_master_mutex(xe));

	if (xe_sriov_pf_num_vfs(xe)) {
		xe_sriov_dbg(xe, "can't reset provisioning: VFs must be disabled!\n");
		return -EBUSY;
	}
	pf_unprovision_all_vfs(xe);

	/* custom PF EQ/PT/sched_if_idle would block fair VF scheduling */
	return pf_reprovision_default(xe);
}

static void pf_set_mode(struct xe_device *xe, enum xe_sriov_provisioning_mode mode, void *who)
{
	lockdep_assert_held(xe_sriov_pf_master_mutex(xe));

	if (mode != xe->sriov.pf.provision.mode)
		xe_sriov_dbg(xe, "mode %s changed to %s by %ps\n",
			     mode_to_string(xe->sriov.pf.provision.mode),
			     mode_to_string(mode), who);
	xe->sriov.pf.provision.mode = mode;
	xe->sriov.pf.provision.profile = NULL;
}

static int pf_change_mode(struct xe_device *xe, enum xe_sriov_provisioning_mode mode, void *who)
{
	lockdep_assert_held(xe_sriov_pf_master_mutex(xe));

	if (mode == xe->sriov.pf.provision.mode)
		return 0;

	if (mode == XE_SRIOV_PROVISIONING_MODE_AUTO) {
		int err;

		err = pf_reset_provisioning(xe);
		if (err)
			return err;
	}

	pf_set_mode(xe, mode, who);
	return 0;
}

/**
 * xe_sriov_pf_provision_set_mode() - Change VFs provision mode.
 * @xe: the PF &xe_device
 * @mode: the new VFs provisioning mode
 *
 * When changing to CUSTOM mode, any already allocated VFs resources
 * will remain allocated and will not be released upon VFs disabling.
 *
 * When changing back to AUTO mode, if VFs are not enabled, already allocated
 * VFs resources will be immediately released. If VFs are still enabled, or
 * are being enabled, such mode change is rejected.
 *
 * The PROFILE mode can't be selected here, use xe_sriov_pf_provision_profile().
 *
 * This function can only be called on PF.
 *
 * Return: 0 on success or a negative error code on failure.
 */
int xe_sriov_pf_provision_set_mode(struct xe_device *xe, enum xe_sriov_provisioning_mode mode)
{
	int err;

	xe_assert(xe, IS_SRIOV_PF(xe));
	xe_assert(xe, mode != XE_SRIOV_PROVISIONING_MODE_PROFILE);

	/* switching to auto releases VFs resources, don't race with VFs enabling */
	if (mode == XE_SRIOV_PROVISIONING_MODE_AUTO) {
		err = xe_sriov_pf_lockdown(xe);
		if (err)
			return err;
	}

	scoped_guard(mutex, xe_sriov_pf_master_mutex(xe))
		err = pf_change_mode(xe, mode, __builtin_return_address(0));

	if (mode == XE_SRIOV_PROVISIONING_MODE_AUTO)
		xe_sriov_pf_end_lockdown(xe);

	return err;
}

static size_t pf_enum_modes(struct xe_device *xe, const char *names[], size_t size)
{
	size_t count = 0;

	lockdep_assert_held(xe_sriov_pf_master_mutex(xe));

	/* auto is always available */
	if (count < size)
		names[count] = mode_to_string(XE_SRIOV_PROVISIONING_MODE_AUTO);
	count++;

	/* custom is always available, as it can be selected explicitly */
	if (count < size)
		names[count] = mode_to_string(XE_SRIOV_PROVISIONING_MODE_CUSTOM);
	count++;

	count += xe_sriov_pf_profiles_enum_locked(xe, names ? names + count : NULL,
						  size > count ? size - count : 0);

	return count;
}

/**
 * xe_sriov_pf_provision_query_modes() - Query available and active provisioning modes.
 * @xe: the PF &xe_device
 * @names: where to store the allocated array with the provisioning mode names
 * @active: where to store the index of the active mode in the @names array
 *
 * The provisioning mode names include the names of the available VGPU profiles.
 * All names are copied, as the profiles could be deleted at any time.
 * The caller must release the @names array using kfree().
 * This function can only be called on PF.
 *
 * Return: number of the provisioning modes in @names or a negative error code.
 */
int xe_sriov_pf_provision_query_modes(struct xe_device *xe, const char ***names, int *active)
{
	const size_t name_size = XE_SRIOV_PF_PROFILE_NAME_SIZE;
	const char *active_name;
	const char **array;
	size_t count, n;
	char *buf;

	xe_assert(xe, IS_SRIOV_PF(xe));

	guard(mutex)(xe_sriov_pf_master_mutex(xe));

	count = pf_enum_modes(xe, NULL, 0);
	array = kcalloc(count, sizeof(*array) + name_size, GFP_KERNEL);
	if (!array)
		return -ENOMEM;
	pf_enum_modes(xe, array, count);

	/* names are stored right after the array of pointers */
	buf = (char *)(array + count);
	for (n = 0; n < count; n++, buf += name_size) {
		strscpy(buf, array[n], name_size);
		array[n] = buf;
	}

	xe_assert(xe, !pf_profile_provisioning_mode(xe) || xe->sriov.pf.provision.profile);
	active_name = pf_profile_provisioning_mode(xe) ?
		      xe->sriov.pf.provision.profile->name :
		      mode_to_string(xe->sriov.pf.provision.mode);

	*active = match_string(array, count, active_name);
	*names = array;
	return count;
}

/**
 * xe_sriov_pf_provision_bulk_apply_eq() - Change execution quantum for all VFs and PF.
 * @xe: the PF &xe_device
 * @eq: execution quantum in [ms] to set
 *
 * Change execution quantum (EQ) provisioning on all tiles/GTs.
 *
 * This function can only be called on PF.
 *
 * Return: 0 on success or a negative error code on failure.
 */
int xe_sriov_pf_provision_bulk_apply_eq(struct xe_device *xe, u32 eq)
{
	struct xe_gt *gt;
	unsigned int id;
	int result = 0;
	int err;

	guard(mutex)(xe_sriov_pf_master_mutex(xe));

	for_each_gt(gt, xe, id) {
		err = xe_gt_sriov_pf_config_bulk_set_exec_quantum_locked(gt, eq);
		result = result ?: err;
	}

	return result;
}

/**
 * xe_sriov_pf_provision_apply_vf_eq() - Change VF's execution quantum.
 * @xe: the PF &xe_device
 * @vfid: the VF identifier
 * @eq: execution quantum in [ms] to set
 *
 * Change VF's execution quantum (EQ) provisioning on all tiles/GTs.
 *
 * This function can only be called on PF.
 *
 * Return: 0 on success or a negative error code on failure.
 */
int xe_sriov_pf_provision_apply_vf_eq(struct xe_device *xe, unsigned int vfid, u32 eq)
{
	struct xe_gt *gt;
	unsigned int id;
	int result = 0;
	int err;

	guard(mutex)(xe_sriov_pf_master_mutex(xe));

	for_each_gt(gt, xe, id) {
		err = xe_gt_sriov_pf_config_set_exec_quantum_locked(gt, vfid, eq);
		result = result ?: err;
	}

	return result;
}

static int pf_report_unclean(struct xe_gt *gt, unsigned int vfid,
			     const char *what, u32 found, u32 expected)
{
	char name[8];

	xe_sriov_dbg(gt_to_xe(gt), "%s on GT%u has %s=%u (expected %u)\n",
		     xe_sriov_function_name(vfid, name, sizeof(name)),
		     gt->info.id, what, found, expected);
	return -EUCLEAN;
}

/**
 * xe_sriov_pf_provision_query_vf_eq() - Query VF's execution quantum.
 * @xe: the PF &xe_device
 * @vfid: the VF identifier
 * @eq: placeholder for the returned execution quantum in [ms]
 *
 * Query VF's execution quantum (EQ) provisioning from all tiles/GTs.
 * If values across tiles/GTs are inconsistent then -EUCLEAN error will be returned.
 *
 * This function can only be called on PF.
 *
 * Return: 0 on success or a negative error code on failure.
 */
int xe_sriov_pf_provision_query_vf_eq(struct xe_device *xe, unsigned int vfid, u32 *eq)
{
	struct xe_gt *gt;
	unsigned int id;
	int count = 0;
	u32 value;

	guard(mutex)(xe_sriov_pf_master_mutex(xe));

	for_each_gt(gt, xe, id) {
		value = xe_gt_sriov_pf_config_get_exec_quantum_locked(gt, vfid);
		if (!count++)
			*eq = value;
		else if (value != *eq)
			return pf_report_unclean(gt, vfid, "EQ", value, *eq);
	}

	return !count ? -ENODATA : 0;
}

/**
 * xe_sriov_pf_provision_bulk_apply_pt() - Change preemption timeout for all VFs and PF.
 * @xe: the PF &xe_device
 * @pt: preemption timeout in [us] to set
 *
 * Change preemption timeout (PT) provisioning on all tiles/GTs.
 *
 * This function can only be called on PF.
 *
 * Return: 0 on success or a negative error code on failure.
 */
int xe_sriov_pf_provision_bulk_apply_pt(struct xe_device *xe, u32 pt)
{
	struct xe_gt *gt;
	unsigned int id;
	int result = 0;
	int err;

	guard(mutex)(xe_sriov_pf_master_mutex(xe));

	for_each_gt(gt, xe, id) {
		err = xe_gt_sriov_pf_config_bulk_set_preempt_timeout_locked(gt, pt);
		result = result ?: err;
	}

	return result;
}

/**
 * xe_sriov_pf_provision_apply_vf_pt() - Change VF's preemption timeout.
 * @xe: the PF &xe_device
 * @vfid: the VF identifier
 * @pt: preemption timeout in [us] to set
 *
 * Change VF's preemption timeout (PT) provisioning on all tiles/GTs.
 *
 * This function can only be called on PF.
 *
 * Return: 0 on success or a negative error code on failure.
 */
int xe_sriov_pf_provision_apply_vf_pt(struct xe_device *xe, unsigned int vfid, u32 pt)
{
	struct xe_gt *gt;
	unsigned int id;
	int result = 0;
	int err;

	guard(mutex)(xe_sriov_pf_master_mutex(xe));

	for_each_gt(gt, xe, id) {
		err = xe_gt_sriov_pf_config_set_preempt_timeout_locked(gt, vfid, pt);
		result = result ?: err;
	}

	return result;
}

/**
 * xe_sriov_pf_provision_query_vf_pt() - Query VF's preemption timeout.
 * @xe: the PF &xe_device
 * @vfid: the VF identifier
 * @pt: placeholder for the returned preemption timeout in [us]
 *
 * Query VF's preemption timeout (PT) provisioning from all tiles/GTs.
 * If values across tiles/GTs are inconsistent then -EUCLEAN error will be returned.
 *
 * This function can only be called on PF.
 *
 * Return: 0 on success or a negative error code on failure.
 */
int xe_sriov_pf_provision_query_vf_pt(struct xe_device *xe, unsigned int vfid, u32 *pt)
{
	struct xe_gt *gt;
	unsigned int id;
	int count = 0;
	u32 value;

	guard(mutex)(xe_sriov_pf_master_mutex(xe));

	for_each_gt(gt, xe, id) {
		value = xe_gt_sriov_pf_config_get_preempt_timeout_locked(gt, vfid);
		if (!count++)
			*pt = value;
		else if (value != *pt)
			return pf_report_unclean(gt, vfid, "PT", value, *pt);
	}

	return !count ? -ENODATA : 0;
}

static int pf_bulk_apply_priority(struct xe_device *xe, u32 prio)
{
	bool sched_if_idle;
	struct xe_gt *gt;
	unsigned int id;
	int result = 0;
	int err;

	lockdep_assert_held(xe_sriov_pf_master_mutex(xe));

	/*
	 * Currently, priority changes that involves VFs are only allowed using
	 * the 'sched_if_idle' policy KLV, so only LOW and NORMAL are supported.
	 */
	xe_assert(xe, prio < GUC_SCHED_PRIORITY_HIGH);
	sched_if_idle = prio == GUC_SCHED_PRIORITY_NORMAL;

	for_each_gt(gt, xe, id) {
		err = xe_gt_sriov_pf_policy_set_sched_if_idle_locked(gt, sched_if_idle);
		result = result ?: err;
	}

	return result;
}

/**
 * xe_sriov_pf_provision_bulk_apply_priority() - Change scheduling priority of all VFs and PF.
 * @xe: the PF &xe_device
 * @prio: scheduling priority to set
 *
 * Change the scheduling priority provisioning on all tiles/GTs.
 *
 * This function can only be called on PF.
 *
 * Return: 0 on success or a negative error code on failure.
 */
int xe_sriov_pf_provision_bulk_apply_priority(struct xe_device *xe, u32 prio)
{
	guard(mutex)(xe_sriov_pf_master_mutex(xe));

	return pf_bulk_apply_priority(xe, prio);
}

/**
 * xe_sriov_pf_provision_apply_vf_priority() - Change VF's scheduling priority.
 * @xe: the PF &xe_device
 * @vfid: the VF identifier
 * @prio: scheduling priority to set
 *
 * Change VF's scheduling priority provisioning on all tiles/GTs.
 *
 * This function can only be called on PF.
 *
 * Return: 0 on success or a negative error code on failure.
 */
int xe_sriov_pf_provision_apply_vf_priority(struct xe_device *xe, unsigned int vfid, u32 prio)
{
	struct xe_gt *gt;
	unsigned int id;
	int result = 0;
	int err;

	for_each_gt(gt, xe, id) {
		err = xe_gt_sriov_pf_config_set_sched_priority(gt, vfid, prio);
		result = result ?: err;
	}

	return result;
}

/**
 * xe_sriov_pf_provision_query_vf_priority() - Query VF's scheduling priority.
 * @xe: the PF &xe_device
 * @vfid: the VF identifier
 * @prio: placeholder for the returned scheduling priority
 *
 * Query VF's scheduling priority provisioning from all tiles/GTs.
 * If values across tiles/GTs are inconsistent then -EUCLEAN error will be returned.
 *
 * This function can only be called on PF.
 *
 * Return: 0 on success or a negative error code on failure.
 */
int xe_sriov_pf_provision_query_vf_priority(struct xe_device *xe, unsigned int vfid, u32 *prio)
{
	struct xe_gt *gt;
	unsigned int id;
	int count = 0;
	u32 value;

	for_each_gt(gt, xe, id) {
		value = xe_gt_sriov_pf_config_get_sched_priority(gt, vfid);
		if (!count++)
			*prio = value;
		else if (value != *prio)
			return pf_report_unclean(gt, vfid, "priority", value, *prio);
	}

	return !count ? -ENODATA : 0;
}

static u64 vram_per_tile(struct xe_tile *tile, u64 total)
{
	struct xe_device *xe = tile->xe;
	unsigned int tcount = xe->info.tile_count;
	u64 alignment = xe_lmtt_page_size(&tile->sriov.pf.lmtt);

	total = round_up(total, tcount * alignment);
	return div_u64(total, tcount);
}

static int pf_check_profile_sizes(struct xe_device *xe, const struct xe_vgpu_profile *profile)
{
	struct xe_tile *tile;
	u64 vram = 0;
	unsigned int id;

	if (profile->vf.ggtt_size > div_u64(GUC_GGTT_TOP, profile->num_vfs))
		return -E2BIG;

	if (!xe_device_has_lmtt(xe))
		return 0;

	for_each_tile(tile, xe, id)
		vram += xe_vram_pool_usable_size(tile->mem.vram);
	if (profile->vf.vram_size > div_u64(vram, profile->num_vfs))
		return -E2BIG;

	return 0;
}

static int pf_provision_profile(struct xe_device *xe, const struct xe_vgpu_profile *profile)
{
	struct xe_gt *gt;
	unsigned int id;
	u64 vram;
	int result = 0;
	int err;

	lockdep_assert_held(xe_sriov_pf_master_mutex(xe));
	xe_sriov_dbg(xe, "provisioning %u VF%s using profile %s\n",
		     profile->num_vfs, str_plural(profile->num_vfs), profile->name);

	err = pf_check_profile_sizes(xe, profile);
	if (err)
		return err;

	for_each_gt_with_type(gt, xe, id, BIT(XE_GT_TYPE_MAIN)) {
		err = xe_gt_sriov_pf_config_bulk_set_ggtt_locked(gt, VFID(1), profile->num_vfs,
								 profile->vf.ggtt_size);
		result = result ?: err;

		if (!xe_device_has_lmtt(xe))
			continue;

		/* the profile VRAM size is the total size, split between tiles */
		vram = vram_per_tile(gt->tile, profile->vf.vram_size);
		err = xe_gt_sriov_pf_config_bulk_set_lmem_locked(gt, VFID(1), profile->num_vfs,
								 vram);
		result = result ?: err;
	}

	for_each_gt(gt, xe, id) {
		err = xe_gt_sriov_pf_config_bulk_set_ctxs_locked(gt, VFID(1), profile->num_vfs,
								 profile->vf.num_ctxs);
		result = result ?: err;
		err = xe_gt_sriov_pf_config_bulk_set_dbs_locked(gt, VFID(1), profile->num_vfs,
								profile->vf.num_dbs);
		result = result ?: err;
		err = xe_gt_sriov_pf_config_bulk_set_vfs_exec_quantum_locked(gt, VFID(1),
									     profile->num_vfs,
									     profile->vf.eq);
		result = result ?: err;
		err = xe_gt_sriov_pf_config_bulk_set_vfs_preempt_timeout_locked(gt, VFID(1),
										profile->num_vfs,
										profile->vf.pt);
		result = result ?: err;
	}

	/*
	 * As of today, this is the only way to change the VFs priority.
	 * It also impacts the PF priority, but it is set right below.
	 */
	err = pf_bulk_apply_priority(xe, profile->vf.priority);
	result = result ?: err;

	for_each_gt(gt, xe, id) {
		err = xe_gt_sriov_pf_config_set_sched_priority_locked(gt, PFID,
								      profile->pf.priority);
		result = result ?: err;
		err = xe_gt_sriov_pf_config_set_exec_quantum_locked(gt, PFID, profile->pf.eq);
		result = result ?: err;
		err = xe_gt_sriov_pf_config_set_preempt_timeout_locked(gt, PFID, profile->pf.pt);
		result = result ?: err;
	}

	if (result) {
		xe_assert(xe, result < 0);
		return result;
	}

	return profile->num_vfs;
}

/**
 * xe_sriov_pf_provision_profile() - Provision VFs using a VGPU profile.
 * @xe: the PF &xe_device
 * @name: name of the VGPU profile to apply
 *
 * The VFs must be disabled. Any existing VFs provisioning is released and the
 * provisioning mode is changed to the profile mode. It is changed back to the
 * auto mode once VFs are unprovisioned, see xe_sriov_pf_unprovision_vfs(),
 * or if the provisioning using the profile fails.
 *
 * Return: number of the VFs in the profile on success,
 *         -EBUSY if VFs are enabled, or other negative error code on failure.
 */
int xe_sriov_pf_provision_profile(struct xe_device *xe, const char *name)
{
	const struct xe_vgpu_profile *profile;
	int ret;

	xe_assert(xe, IS_SRIOV_PF(xe));

	guard(mutex)(xe_sriov_pf_master_mutex(xe));

	profile = xe_sriov_pf_profiles_find_locked(xe, name);
	if (!profile)
		return -EINVAL;

	/*
	 * Start from a clean state, even if we are already in the auto mode,
	 * as VFs could be provisioned using sysfs.
	 */
	ret = pf_reset_provisioning(xe);
	if (ret)
		return ret;

	ret = pf_provision_profile(xe, profile);
	if (ret < 0) {
		/*
		 * Don't leave partially applied profile, VFs are still disabled.
		 * Even if the reset fails, VFs resources are already released,
		 * so switch to the auto mode anyway.
		 */
		pf_reset_provisioning(xe);
		pf_set_mode(xe, XE_SRIOV_PROVISIONING_MODE_AUTO, __builtin_return_address(0));
		return ret;
	}

	pf_set_mode(xe, XE_SRIOV_PROVISIONING_MODE_PROFILE, __builtin_return_address(0));
	xe->sriov.pf.provision.profile = profile;
	return ret;
}

/**
 * xe_sriov_pf_provision_bulk_apply_vram() - Change VRAM provisioning for all VFs.
 * @xe: the PF &xe_device
 * @size: the VRAM size in [bytes] to set
 *
 * Change all VFs VRAM (LMEM) provisioning on all tiles.
 *
 * This function can only be called on PF.
 *
 * Return: 0 on success or a negative error code on failure.
 */
int xe_sriov_pf_provision_bulk_apply_vram(struct xe_device *xe, u64 size)
{
	unsigned int num_vfs = xe_sriov_pf_get_totalvfs(xe);
	struct xe_tile *tile;
	unsigned int id;
	int result = 0;
	int err;

	xe_assert(xe, xe_device_has_lmtt(xe));

	guard(mutex)(xe_sriov_pf_master_mutex(xe));

	for_each_tile(tile, xe, id) {
		err = xe_gt_sriov_pf_config_bulk_set_lmem_locked(tile->primary_gt,
								 VFID(1), num_vfs,
								 vram_per_tile(tile, size));
		result = result ?: err;
	}

	return result;
}

/**
 * xe_sriov_pf_provision_apply_vf_vram() - Change single VF VRAM allocation.
 * @xe: the PF &xe_device
 * @vfid: the VF identifier (can't be 0 == PFID)
 * @size: VRAM size to set
 *
 * Change VF's VRAM provisioning on all tiles/GTs.
 *
 * This function can only be called on PF.
 *
 * Return: 0 on success or a negative error code on failure.
 */
int xe_sriov_pf_provision_apply_vf_vram(struct xe_device *xe, unsigned int vfid, u64 size)
{
	struct xe_tile *tile;
	unsigned int id;
	int result = 0;
	int err;

	xe_assert(xe, vfid);
	xe_assert(xe, xe_device_has_lmtt(xe));

	guard(mutex)(xe_sriov_pf_master_mutex(xe));

	for_each_tile(tile, xe, id) {
		err = xe_gt_sriov_pf_config_set_lmem_locked(tile->primary_gt, vfid,
							    vram_per_tile(tile, size));
		result = result ?: err;
	}

	return result;
}

/**
 * xe_sriov_pf_provision_query_vf_vram() - Query VF's VRAM allocation.
 * @xe: the PF &xe_device
 * @vfid: the VF identifier (can't be 0 == PFID)
 * @size: placeholder for the returned VRAM size
 *
 * Query VF's VRAM provisioning from all tiles/GTs.
 *
 * This function can only be called on PF.
 *
 * Return: 0 on success or a negative error code on failure.
 */
int xe_sriov_pf_provision_query_vf_vram(struct xe_device *xe, unsigned int vfid, u64 *size)
{
	struct xe_tile *tile;
	unsigned int id;
	u64 total = 0;

	xe_assert(xe, vfid);

	guard(mutex)(xe_sriov_pf_master_mutex(xe));

	for_each_tile(tile, xe, id)
		total += xe_gt_sriov_pf_config_get_lmem_locked(tile->primary_gt, vfid);

	*size = total;
	return 0;
}
