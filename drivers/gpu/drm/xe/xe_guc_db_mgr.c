// SPDX-License-Identifier: MIT
/*
 * Copyright © 2023 Intel Corporation
 */

#include <linux/bitmap.h>
#include <linux/mutex.h>

#include <drm/drm_managed.h>

#include "regs/xe_guc_regs.h"

#include "xe_assert.h"
#include "xe_gt_printk.h"
#include "xe_guc.h"
#include "xe_guc_db_mgr.h"
#include "xe_guc_types.h"

/**
 * DOC: GuC Doorbells
 *
 * The GFX doorbell solution provides a mechanism for submission of workload
 * to the graphics hardware by a ring3 application without the penalty of
 * ring transition for each workload submission.
 *
 * In SR-IOV mode, the doorbells are treated as shared resource and PF must
 * be able to provision exclusive range of IDs across VFs, which may want to
 * use this feature.
 */

static struct xe_guc *dbm_to_guc(struct xe_guc_db_mgr *dbm)
{
	return container_of(dbm, struct xe_guc, dbm);
}

static struct xe_gt *dbm_to_gt(struct xe_guc_db_mgr *dbm)
{
	return guc_to_gt(dbm_to_guc(dbm));
}

static struct xe_device *dbm_to_xe(struct xe_guc_db_mgr *dbm)
{
	return gt_to_xe(dbm_to_gt(dbm));
}

#define dbm_assert(_dbm, _cond)		xe_gt_assert(dbm_to_gt(_dbm), _cond)
#define dbm_mutex(_dbm)			(&dbm_to_guc(_dbm)->submission_state.lock)

static void dbm_print_locked(struct xe_guc_db_mgr *dbm, struct drm_printer *p, int indent);

static unsigned int dbm_total(struct xe_guc_db_mgr *dbm)
{
	if (dbm->usable > GUC_NUM_DOORBELLS - dbm->shareable)
		return GUC_NUM_DOORBELLS;

	return dbm->usable + dbm->shareable;
}

static unsigned int dbm_shareable_start(struct xe_guc_db_mgr *dbm)
{
	return dbm_total(dbm) - dbm->shareable;
}

static unsigned int dbm_used_usable(struct xe_guc_db_mgr *dbm)
{
	lockdep_assert_held(dbm_mutex(dbm));

	return bitmap_weight(dbm->bitmap, dbm->usable);
}

static unsigned int dbm_used_shareable(struct xe_guc_db_mgr *dbm)
{
	lockdep_assert_held(dbm_mutex(dbm));

	return bitmap_weight(dbm->bitmap, dbm_total(dbm)) -
	       bitmap_weight(dbm->bitmap, dbm_shareable_start(dbm));
}

static void __fini_dbm(struct drm_device *drm, void *arg)
{
	struct xe_guc_db_mgr *dbm = arg;
	unsigned int weight;

	mutex_lock(dbm_mutex(dbm));

	weight = bitmap_weight(dbm->bitmap, dbm_total(dbm));
	if (weight) {
		struct drm_printer p = xe_gt_info_printer(dbm_to_gt(dbm));

		xe_gt_err(dbm_to_gt(dbm), "GuC doorbells manager unclean (%u/%u)\n",
			  weight, dbm_total(dbm));
		dbm_print_locked(dbm, &p, 1);
	}

	bitmap_free(dbm->bitmap);
	dbm->bitmap = NULL;
	dbm->usable = 0;
	dbm->shareable = 0;

	mutex_unlock(dbm_mutex(dbm));
}

static int dbm_init(struct xe_guc_db_mgr *dbm, unsigned int usable, unsigned int shareable)
{
	bool overlap = usable > GUC_NUM_DOORBELLS - shareable;
	unsigned int total;
	int ret;

	if (usable > GUC_NUM_DOORBELLS || shareable > GUC_NUM_DOORBELLS)
		return -ERANGE;

	dbm_assert(dbm, !dbm->bitmap);
	dbm_assert(dbm, !shareable || IS_SRIOV_PF(dbm_to_xe(dbm)));
	total = overlap ? GUC_NUM_DOORBELLS : usable + shareable;

	if (!total)
		goto done;

	dbm->bitmap = bitmap_zalloc(total, GFP_KERNEL);
	if (!dbm->bitmap)
		return -ENOMEM;

	dbm->usable = usable;
	dbm->shareable = shareable;

	ret = drmm_add_action_or_reset(&dbm_to_xe(dbm)->drm, __fini_dbm, dbm);
	if (ret)
		return ret;
done:
	xe_gt_dbg(dbm_to_gt(dbm), "using %u doorbell%s, %u doorbell%s shareable with VFs\n",
		  dbm->usable, str_plural(dbm->usable),
		  dbm->shareable, str_plural(dbm->shareable));
	return 0;
}

/**
 * xe_guc_db_mgr_init() - Initialize GuC Doorbells Manager for native.
 * @dbm: the &xe_guc_db_mgr to initialize
 *
 * This function initializes the GuC Doorbells Manager to manage the full range
 * of GuC doorbells (0..GUC_NUM_DOORBELLS - 1) for use by the driver.
 * No GuC doorbells will be reserved for sharing with VFs.
 *
 * Can only be called when the device is not in SR-IOV mode.
 *
 * Return: 0 on success or a negative error code on failure.
 */
int xe_guc_db_mgr_init(struct xe_guc_db_mgr *dbm)
{
	dbm_assert(dbm, !IS_SRIOV(dbm_to_xe(dbm)));

	return dbm_init(dbm, GUC_NUM_DOORBELLS, 0);
}

#ifdef CONFIG_PCI_IOV
/**
 * xe_guc_db_mgr_init_shared() - Initialize GuC Doorbells Manager for PF.
 * @dbm: the &xe_guc_db_mgr to initialize
 *
 * This function initializes the GuC Doorbells Manager to manage the full range
 * of GuC doorbells (0..GUC_NUM_DOORBELLS - 1) for use by the PF driver.
 * All GuC doorbells will be shareable with VFs.
 *
 * Can only be called when the device is in SR-IOV PF mode.
 *
 * Return: 0 on success or a negative error code on failure.
 */
int xe_guc_db_mgr_init_shared(struct xe_guc_db_mgr *dbm)
{
	dbm_assert(dbm, IS_SRIOV_PF(dbm_to_xe(dbm)));

	return dbm_init(dbm, GUC_NUM_DOORBELLS, GUC_NUM_DOORBELLS);
}
#endif /* CONFIG_PCI_IOV */

/**
 * xe_guc_db_mgr_max_shareable() - Get maximum number of shareable GuC doorbells.
 * @dbm: the &xe_guc_db_mgr to query
 *
 * Return: maximum number of GuC doorbells that can be shared with VFs.
 */
unsigned int xe_guc_db_mgr_max_shareable(struct xe_guc_db_mgr *dbm)
{
	return dbm->shareable;
}

static unsigned int dbm_find_last_zero_area_in_range(unsigned long *bitmap,
						     unsigned int range_start,
						     unsigned int range_end,
						     unsigned int count)
{
	unsigned int found = range_end;
	unsigned int rs, re;

	for_each_clear_bitrange(rs, re, bitmap, range_end) {
		unsigned int start = max(rs, range_start);
		unsigned int end = min(re, range_end);
		unsigned int range;

		if (start >= end)
			continue;

		range = end - start;
		if (range < count)
			continue;

		found = start + (range - count);
	}

	return found;
}

static int dbm_check_quota(unsigned int used, unsigned int count,
			   unsigned int spare, unsigned int limit)
{
	return used + count + spare > limit ? -EDQUOT : 0;
}

static int dbm_reserve_chunk_shareable_locked(struct xe_guc_db_mgr *dbm, unsigned int count,
					      unsigned int spare)
{
	unsigned int shareable_start = dbm_shareable_start(dbm);
	unsigned int total = dbm_total(dbm);
	int id;

	dbm_assert(dbm, count);
	lockdep_assert_held(dbm_mutex(dbm));

	if (!dbm->shareable)
		return -ENODATA;

	if (shareable_start < dbm->usable)
		id = dbm_find_last_zero_area_in_range(dbm->bitmap, shareable_start, total, count);
	else
		id = bitmap_find_next_zero_area(dbm->bitmap, total, shareable_start, count, 0);

	if (id >= total)
		return -ENOSPC;

	/*
	 * Spare is meaningful only for doorbells that are shared between usable
	 * and shareable pools. Only doorbells taken from the overlapping part
	 * reduce PF usable capacity, so a chunk located entirely in the
	 * VF-exclusive part (or any chunk from non-overlapping pools) is never
	 * limited by the spare.
	 */
	if (spare && id < dbm->usable) {
		unsigned int need_overlap = min(id + count, dbm->usable) - id;
		int err;

		err = dbm_check_quota(dbm_used_usable(dbm), need_overlap, spare, dbm->usable);
		if (err)
			return err;
	}

	bitmap_set(dbm->bitmap, id, count);

	return id;
}

static int dbm_reserve_chunk_locked(struct xe_guc_db_mgr *dbm,
				    unsigned int count, unsigned int spare)
{
	unsigned int total = dbm_total(dbm);
	int index;

	dbm_assert(dbm, count);
	dbm_assert(dbm, count <= GUC_NUM_DOORBELLS);
	lockdep_assert_held(dbm_mutex(dbm));

	if (!total)
		return -ENODATA;

	if (spare) {
		int err;

		err = dbm_check_quota(bitmap_weight(dbm->bitmap, total), count, spare, total);
		if (err)
			return err;
	}

	index = bitmap_find_next_zero_area(dbm->bitmap, total, 0, count, 0);
	if (index >= total)
		return -ENOSPC;

	bitmap_set(dbm->bitmap, index, count);

	return index;
}

static void dbm_release_chunk_locked(struct xe_guc_db_mgr *dbm,
				     unsigned int start, unsigned int count)
{
	dbm_assert(dbm, count);
	dbm_assert(dbm, start < dbm_total(dbm));
	dbm_assert(dbm, start + count - 1 < dbm_total(dbm));
	lockdep_assert_held(dbm_mutex(dbm));

	if (IS_ENABLED(CONFIG_DRM_XE_DEBUG)) {
		unsigned int n;

		for (n = 0; n < count; n++)
			dbm_assert(dbm, test_bit(start + n, dbm->bitmap));
	}
	bitmap_clear(dbm->bitmap, start, count);
}

static int dbm_release_chunk_in_range_locked(struct xe_guc_db_mgr *dbm,
					     unsigned int start,
					     unsigned int count,
					     unsigned int range_start,
					     unsigned int range_end)
{
	lockdep_assert_held(dbm_mutex(dbm));

	if (!count)
		return -EINVAL;

	if (start < range_start || start >= range_end)
		return -ERANGE;

	if (count > range_end - start)
		return -ERANGE;

	dbm_release_chunk_locked(dbm, start, count);

	return 0;
}

/**
 * xe_guc_db_mgr_reserve_shareable() - Reserve one or more shareable GuC doorbells for VFs.
 * @dbm: the &xe_guc_db_mgr
 * @count: number of shareable GuC doorbells to reserve (can't be 0)
 * @spare: number of usable doorbells to keep available for the PF
 *
 * This function is dedicated for use by the PF driver, which expects the
 * reserved range of doorbells to be contiguous.
 *
 * Return: starting ID of the allocated GuC doorbell range or
 *         a negative error code on failure.
 */
int xe_guc_db_mgr_reserve_shareable(struct xe_guc_db_mgr *dbm, unsigned int count,
				    unsigned int spare)
{
	guard(mutex)(dbm_mutex(dbm));

	return dbm_reserve_chunk_shareable_locked(dbm, count, spare);
}

/**
 * xe_guc_db_mgr_release_shareable() - Release one or more shareable GuC doorbells.
 * @dbm: the &xe_guc_db_mgr
 * @id: the first shareable GuC doorbell to release
 * @count: number of shareable GuC doorbells to release
 *
 * Return: 0 on success, or a negative error code on failure.
 */
int xe_guc_db_mgr_release_shareable(struct xe_guc_db_mgr *dbm, unsigned int id,
				    unsigned int count)
{
	guard(mutex)(dbm_mutex(dbm));

	return dbm_release_chunk_in_range_locked(dbm, id, count,
						 dbm_shareable_start(dbm), dbm_total(dbm));
}

/**
 * xe_guc_db_mgr_reserve_id_locked() - Reserve a single GuC Doorbell ID.
 * @dbm: the &xe_guc_db_mgr
 *
 * This function expects that submission lock is already taken.
 *
 * Return: ID of the allocated GuC doorbell or a negative error code on failure.
 */
int xe_guc_db_mgr_reserve_id_locked(struct xe_guc_db_mgr *dbm)
{
	return dbm_reserve_chunk_locked(dbm, 1, 0);
}

/**
 * xe_guc_db_mgr_release_id_locked() - Release a single GuC Doorbell ID.
 * @dbm: the &xe_guc_db_mgr
 * @id: the GuC Doorbell ID to release
 *
 * This function expects that submission lock is already taken.
 */
void xe_guc_db_mgr_release_id_locked(struct xe_guc_db_mgr *dbm, unsigned int id)
{
	return dbm_release_chunk_locked(dbm, id, 1);
}

/**
 * xe_guc_db_mgr_reserve_range() - Reserve a range of GuC Doorbell IDs.
 * @dbm: the &xe_guc_db_mgr
 * @count: number of GuC doorbell IDs to reserve
 * @spare: number of GuC doorbell IDs to keep available
 *
 * This function is dedicated for the for use by the PF which expects that
 * allocated range for the VF will be contiguous and that there will be at
 * least &spare IDs still available for the PF use after this reservation.
 *
 * Return: starting ID of the allocated GuC doorbell ID range or
 *         a negative error code on failure.
 */
int xe_guc_db_mgr_reserve_range(struct xe_guc_db_mgr *dbm,
				unsigned int count, unsigned int spare)
{
	guard(mutex)(dbm_mutex(dbm));

	return dbm_reserve_chunk_locked(dbm, count, spare);
}

/**
 * xe_guc_db_mgr_release_range() - Release a range of Doorbell IDs.
 * @dbm: the &xe_guc_db_mgr
 * @start: the starting ID of GuC doorbell ID range to release
 * @count: number of GuC doorbell IDs to release
 */
void xe_guc_db_mgr_release_range(struct xe_guc_db_mgr *dbm,
				 unsigned int start, unsigned int count)
{
	guard(mutex)(dbm_mutex(dbm));

	dbm_release_chunk_locked(dbm, start, count);
}

static void dbm_print_range_locked(struct xe_guc_db_mgr *dbm,
				   struct drm_printer *p,
				   int indent,
				   const char *name,
				   unsigned int range_start,
				   unsigned int range_end,
				   unsigned int used)
{
	unsigned int rs, re;

	lockdep_assert_held(dbm_mutex(dbm));

	drm_printf_indent(p, indent, "%s count: %u\n", name, range_end - range_start);
	for_each_set_bitrange(rs, re, dbm->bitmap, range_end) {
		rs = max(rs, range_start);
		re = min(re, range_end);

		if (rs < re)
			drm_printf_indent(p, indent, "%s reserved range: %u..%u (%u)\n",
					  name, rs, re - 1, re - rs);
	}
	drm_printf_indent(p, indent, "%s reserved total: %u\n", name, used);
}

static void dbm_print_locked(struct xe_guc_db_mgr *dbm, struct drm_printer *p, int indent)
{
	lockdep_assert_held(dbm_mutex(dbm));

	drm_printf_indent(p, indent, "count: %u\n", dbm_total(dbm));
	if (!dbm->bitmap)
		return;

	dbm_print_range_locked(dbm, p, indent, "usable", 0, dbm->usable,
			       dbm_used_usable(dbm));
	dbm_print_range_locked(dbm, p, indent, "shareable",
			       dbm_shareable_start(dbm), dbm_total(dbm),
			       dbm_used_shareable(dbm));
}

/**
 * xe_guc_db_mgr_print() - Print status of GuC Doorbells Manager.
 * @dbm: the &xe_guc_db_mgr to print
 * @p: the &drm_printer to print to
 * @indent: tab indentation level
 */
void xe_guc_db_mgr_print(struct xe_guc_db_mgr *dbm,
			 struct drm_printer *p, int indent)
{
	guard(mutex)(dbm_mutex(dbm));
	dbm_print_locked(dbm, p, indent);
}

#if IS_BUILTIN(CONFIG_DRM_XE_KUNIT_TEST)
#include "tests/xe_guc_db_mgr_test.c"
#endif
