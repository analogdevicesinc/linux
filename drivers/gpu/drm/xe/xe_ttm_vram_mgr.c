// SPDX-License-Identifier: MIT
/*
 * Copyright © 2021-2022 Intel Corporation
 * Copyright (C) 2021-2022 Red Hat
 */

#include <linux/cgroup_dmem.h>
#include <linux/debugfs.h>

#include <drm/drm_managed.h>
#include <drm/drm_drv.h>
#include <drm/drm_buddy.h>
#include <drm/drm_ras.h>
#include <uapi/drm/xe_drm.h>

#include <drm/ttm/ttm_placement.h>
#include <drm/ttm/ttm_range_manager.h>

#include "regs/xe_regs.h"
#include "xe_bo.h"
#include "xe_configfs.h"
#include "xe_device.h"
#include "xe_exec_queue.h"
#include "xe_lrc.h"
#include "xe_mmio.h"
#include "xe_pm.h"
#include "xe_printk.h"
#include "xe_ras.h"
#include "xe_res_cursor.h"
#include "xe_ttm_stolen_mgr.h"
#include "xe_ttm_vram_mgr.h"
#include "xe_vram.h"
#include "xe_vram_types.h"

static inline struct gpu_buddy_block *
xe_ttm_vram_mgr_first_block(struct list_head *list)
{
	return list_first_entry_or_null(list, struct gpu_buddy_block, link);
}

static inline bool
xe_is_vram_mgr_blocks_contiguous(struct xe_ttm_vram_mgr_zone *zone,
				 struct list_head *head)
{
	struct gpu_buddy_block *block;
	u64 start, size;

	block = xe_ttm_vram_mgr_first_block(head);
	if (!block)
		return false;

	while (head != block->link.next) {
		start = xe_ttm_vram_mgr_block_offset(zone, block);
		size = xe_ttm_vram_mgr_block_size(zone, block);

		block = list_entry(block->link.next, struct gpu_buddy_block,
				   link);
		if (start + size != xe_ttm_vram_mgr_block_offset(zone, block))
			return false;
	}

	return true;
}

/*
 * Find the zone containing the [start, end) range of the VRAM region. Zones
 * do not overlap, so at most one zone can contain the range. exact is set if
 * the range covers the whole zone, in which case the caller does not need
 * GPU_BUDDY_RANGE_ALLOCATION.
 */
static struct xe_ttm_vram_mgr_zone *
xe_ttm_vram_mgr_select_zone(struct xe_ttm_vram_mgr *mgr, u64 start, u64 end,
			    bool *exact)
{
	unsigned int i;

	for (i = 0; i < mgr->num_zones; ++i) {
		struct xe_ttm_vram_mgr_zone *zone = &mgr->zones[i];
		u64 zone_end = zone->offset + zone->size;

		if (start >= zone->offset && end <= zone_end) {
			*exact = start == zone->offset && end == zone_end;
			return zone;
		}
	}

	return NULL;
}

/*
 * Allocate from the [start, end) range of the VRAM region in zone. The range
 * must be inside the zone and is converted to zone relative offsets for its
 * buddy allocator.
 */
static int xe_ttm_vram_buddy_alloc(struct xe_ttm_vram_mgr *mgr,
				   struct xe_ttm_vram_mgr_zone *zone, u64 start,
				   u64 end, u64 size, u64 min_page_size,
				   struct list_head *blocks, unsigned long flags,
				   struct ttm_resource *res, u64 *used_visible)
{
	struct gpu_buddy_block *block;
	int err;

	err = gpu_buddy_alloc_blocks(&zone->mm,
				     start - zone->offset,
				     end - zone->offset,
				     size, min_page_size, blocks, flags);
	if (err)
		return err;

	/*
	 * Track the owning resource, never the owning BO. A BO backpointer
	 * cached here goes stale the moment TTM hands the resource to a ghost
	 * object (ttm_buffer_object_transfer()), which happens on every
	 * accelerated move and on pipelined gutting. The resource, in
	 * contrast, has exactly the same lifetime as these blocks and TTM
	 * keeps &ttm_resource.bo pointing at the current owner for us.
	 */
	list_for_each_entry(block, blocks, link)
		block->private = res;

	if (end <= mgr->visible_size) {
		*used_visible = size;
	} else {
		list_for_each_entry(block, blocks, link) {
			u64 blk_start = xe_ttm_vram_mgr_block_offset(zone, block);

			if (blk_start < mgr->visible_size) {
				u64 blk_end = blk_start +
					xe_ttm_vram_mgr_block_size(zone, block);

				*used_visible += min(blk_end, mgr->visible_size) - blk_start;
			}
		}
	}

	mgr->visible_avail -= *used_visible;
	zone->used_visible += *used_visible;
	return 0;
}

/* The CPU visible range starts at the beginning of the region */
static u64 zone_visible_size(const struct xe_ttm_vram_mgr *mgr,
			     const struct xe_ttm_vram_mgr_zone *zone)
{
	u64 end = zone->offset + zone->size;

	return zone->offset < mgr->visible_size ?
	       min(end, mgr->visible_size) - zone->offset : 0;
}

static int xe_ttm_vram_mgr_new(struct ttm_resource_manager *man,
			       struct ttm_buffer_object *tbo,
			       const struct ttm_place *place,
			       struct ttm_resource **res)
{
	struct xe_ttm_vram_mgr *mgr = to_xe_ttm_vram_mgr(man);
	struct xe_ttm_vram_mgr_resource *vres;
	struct xe_ttm_vram_mgr_zone *zone;
	u64 size, min_page_size;
	unsigned long lpfn;
	bool exact;
	int err;

	lpfn = place->lpfn;
	if (!lpfn || lpfn > man->size >> PAGE_SHIFT)
		lpfn = man->size >> PAGE_SHIFT;

	/* don't trigger eviction for the impossible */
	if (place->fpfn >= lpfn ||
	    tbo->base.size >> PAGE_SHIFT > (lpfn - place->fpfn))
		return -E2BIG;

	/*
	 * Zones are fixed, so neither the zone nor its alignment can change by
	 * evicting. Check them before the usage check below, which would make
	 * TTM evict for an allocation that can never succeed.
	 */
	zone = xe_ttm_vram_mgr_select_zone(mgr, (u64)place->fpfn << PAGE_SHIFT,
					   (u64)lpfn << PAGE_SHIFT, &exact);
	if (WARN_ON_ONCE(!zone))
		return -E2BIG;

	min_page_size = mgr->default_page_size;
	if (tbo->page_alignment)
		min_page_size = (u64)tbo->page_alignment << PAGE_SHIFT;

	if (WARN_ON(min_page_size < zone->mm.chunk_size))
		return -EINVAL;

	/*
	 * Buddy offsets are relative to the zone, so an allocation aligned
	 * within the zone is only aligned in the region if the zone offset is
	 * aligned too.
	 */
	if (!IS_ALIGNED(zone->offset, min_page_size))
		return -E2BIG;

	vres = kzalloc_obj(*vres);
	if (!vres)
		return -ENOMEM;

	ttm_resource_init(tbo, place, &vres->base);

	/* bail out quickly if there's likely not enough VRAM for this BO */
	if (ttm_resource_manager_usage(man) > man->size) {
		err = -ENOSPC;
		goto error_fini;
	}

	INIT_LIST_HEAD(&vres->blocks);
	vres->zone = zone;

	if (place->flags & TTM_PL_FLAG_TOPDOWN)
		vres->flags |= GPU_BUDDY_TOPDOWN_ALLOCATION;

	if (place->flags & TTM_PL_FLAG_CONTIGUOUS)
		vres->flags |= GPU_BUDDY_CONTIGUOUS_ALLOCATION;

	if (!exact)
		vres->flags |= GPU_BUDDY_RANGE_ALLOCATION;

	if (WARN_ON(!vres->base.size)) {
		err = -EINVAL;
		goto error_fini;
	}
	size = vres->base.size;

	if (WARN_ON(!IS_ALIGNED(size, min_page_size))) {
		err = -EINVAL;
		goto error_fini;
	}

	mutex_lock(&mgr->lock);
	if (size > zone->mm.avail ||
	    (lpfn <= mgr->visible_size >> PAGE_SHIFT &&
	     size > zone_visible_size(mgr, zone) - zone->used_visible)) {
		err = -ENOSPC;
		goto error_unlock;
	}

	err = xe_ttm_vram_buddy_alloc(mgr, zone, (u64)place->fpfn << PAGE_SHIFT,
				      (u64)lpfn << PAGE_SHIFT, size,
				      min_page_size, &vres->blocks, vres->flags,
				      &vres->base, &vres->used_visible_size);
	if (err)
		goto error_unlock;
	mutex_unlock(&mgr->lock);

	if (!(vres->base.placement & TTM_PL_FLAG_CONTIGUOUS) &&
	    xe_is_vram_mgr_blocks_contiguous(zone, &vres->blocks))
		vres->base.placement |= TTM_PL_FLAG_CONTIGUOUS;

	/*
	 * For some kernel objects we still rely on the start when io mapping
	 * the object.
	 */
	if (vres->base.placement & TTM_PL_FLAG_CONTIGUOUS) {
		struct gpu_buddy_block *block = list_first_entry(&vres->blocks,
								 typeof(*block),
								 link);

		vres->base.start =
			xe_ttm_vram_mgr_block_offset(zone, block) >> PAGE_SHIFT;
	} else {
		vres->base.start = XE_BO_INVALID_OFFSET;
	}

	*res = &vres->base;
	return 0;
error_unlock:
	mutex_unlock(&mgr->lock);
error_fini:
	ttm_resource_fini(man, &vres->base);
	kfree(vres);

	return err;
}

static void xe_ttm_vram_buddy_free(struct xe_ttm_vram_mgr *mgr,
				   struct xe_ttm_vram_mgr_zone *zone,
				   struct list_head *blocks,
				   u64 used_visible)
{
	struct gpu_buddy_block *block;

	list_for_each_entry(block, blocks, link)
		block->private = NULL;
	gpu_buddy_free_list(&zone->mm, blocks, 0);
	mgr->visible_avail += used_visible;
	zone->used_visible -= used_visible;
}

/*
 * Retry pending page-offline reservations.
 *
 * A reservation can fail because the blocks backing the bad page are still
 * allocated: either the owning BO could not be purged, or the purge was
 * pipelined and TTM handed the resource to a ghost object which frees it
 * only once the move fences signal. Rather than giving up, entries stay on
 * @queued_pages and are retried here every time VRAM blocks come back.
 *
 * Called with @mgr->lock held.
 */
static unsigned long xe_ttm_vram_decay_gc_period(struct xe_ttm_vram_mgr *mgr);

static void xe_ttm_vram_retry_queued_pages(struct xe_ttm_vram_mgr *mgr)
{
	struct xe_ttm_vram_offline_resource *pos, *n;

	lockdep_assert_held(&mgr->lock);

	list_for_each_entry_safe(pos, n, &mgr->queued_pages, queued_link) {
		if (xe_ttm_vram_buddy_alloc(mgr, pos->zone, pos->addr,
					    pos->addr + PAGE_SIZE,
					    PAGE_SIZE, PAGE_SIZE, &pos->blocks,
					    GPU_BUDDY_RANGE_ALLOCATION, NULL,
					    &pos->used_visible_size)) {
			pos->status = XE_PAGE_RESERVE_FAIL;
			continue;
		}
		--mgr->n_queued_pages;
		list_del(&pos->queued_link);
		++mgr->n_offlined_pages;
		list_add(&pos->offlined_link, &mgr->offlined_pages);

		if (pos->mode == XE_PAGE_OFFLINE_SOFT && mgr->decay_interval_jiffies &&
		    !delayed_work_pending(&mgr->decay_gc_work))
			schedule_delayed_work(&mgr->decay_gc_work,
					      xe_ttm_vram_decay_gc_period(mgr));
	}
}

static void xe_ttm_vram_mgr_del(struct ttm_resource_manager *man,
				struct ttm_resource *res)
{
	struct xe_ttm_vram_mgr_resource *vres =
		to_xe_ttm_vram_mgr_resource(res);
	struct xe_ttm_vram_mgr *mgr = to_xe_ttm_vram_mgr(man);

	mutex_lock(&mgr->lock);
	xe_ttm_vram_buddy_free(mgr, vres->zone, &vres->blocks,
			       vres->used_visible_size);
	if (unlikely(!list_empty(&mgr->queued_pages)))
		xe_ttm_vram_retry_queued_pages(mgr);
	mutex_unlock(&mgr->lock);

	ttm_resource_fini(man, res);

	kfree(vres);
}

static void xe_ttm_vram_mgr_debug(struct ttm_resource_manager *man,
				  struct drm_printer *printer)
{
	struct xe_ttm_vram_mgr *mgr = to_xe_ttm_vram_mgr(man);
	unsigned int i;

	mutex_lock(&mgr->lock);
	drm_printf(printer, "default_page_size: %lluKiB\n",
		   mgr->default_page_size >> 10);
	drm_printf(printer, "visible_avail: %lluMiB\n",
		   (u64)mgr->visible_avail >> 20);
	drm_printf(printer, "visible_size: %lluMiB\n",
		   (u64)mgr->visible_size >> 20);

	for (i = 0; i < mgr->num_zones; ++i) {
		struct xe_ttm_vram_mgr_zone *zone = &mgr->zones[i];

		drm_printf(printer, "zone %u: offset %lluMiB size %lluMiB\n",
			   i, zone->offset >> 20, zone->size >> 20);
		drm_buddy_print(&zone->mm, printer);
	}
	mutex_unlock(&mgr->lock);
	drm_printf(printer, "man size:%llu\n", man->size);
}

static bool xe_ttm_vram_mgr_intersects(struct ttm_resource_manager *man,
				       struct ttm_resource *res,
				       const struct ttm_place *place,
				       size_t size)
{
	struct xe_ttm_vram_mgr *mgr = to_xe_ttm_vram_mgr(man);
	struct xe_ttm_vram_mgr_resource *vres =
		to_xe_ttm_vram_mgr_resource(res);
	unsigned long zone_fpfn = vres->zone->offset >> PAGE_SHIFT;
	unsigned long zone_lpfn = zone_fpfn + (vres->zone->size >> PAGE_SHIFT);
	struct gpu_buddy_block *block;
	unsigned long place_lpfn;

	if (!place->fpfn && !place->lpfn)
		return true;

	/* A zero lpfn means no upper limit */
	place_lpfn = place->lpfn ? place->lpfn : man->size >> PAGE_SHIFT;

	/* The blocks of a resource never leave its zone */
	if (place->fpfn >= zone_lpfn || place_lpfn <= zone_fpfn)
		return false;

	if (place->fpfn <= zone_fpfn && place_lpfn >= zone_lpfn)
		return true;

	if (place->fpfn <= zone_fpfn && place->lpfn == mgr->visible_size >> PAGE_SHIFT)
		return vres->used_visible_size > 0;

	list_for_each_entry(block, &vres->blocks, link) {
		unsigned long fpfn =
			xe_ttm_vram_mgr_block_offset(vres->zone, block) >> PAGE_SHIFT;
		unsigned long lpfn = fpfn +
			(xe_ttm_vram_mgr_block_size(vres->zone, block) >> PAGE_SHIFT);

		if (place->fpfn < lpfn && place_lpfn > fpfn)
			return true;
	}

	return false;
}

static bool xe_ttm_vram_mgr_compatible(struct ttm_resource_manager *man,
				       struct ttm_resource *res,
				       const struct ttm_place *place,
				       size_t size)
{
	struct xe_ttm_vram_mgr *mgr = to_xe_ttm_vram_mgr(man);
	struct xe_ttm_vram_mgr_resource *vres =
		to_xe_ttm_vram_mgr_resource(res);
	unsigned long zone_fpfn = vres->zone->offset >> PAGE_SHIFT;
	unsigned long zone_lpfn = zone_fpfn + (vres->zone->size >> PAGE_SHIFT);
	struct gpu_buddy_block *block;
	unsigned long place_lpfn;

	if (!place->fpfn && !place->lpfn)
		return true;

	/* A zero lpfn means no upper limit */
	place_lpfn = place->lpfn ? place->lpfn : man->size >> PAGE_SHIFT;

	/* The blocks of a resource never leave its zone */
	if (place->fpfn >= zone_lpfn || place_lpfn <= zone_fpfn)
		return false;

	if (place->fpfn <= zone_fpfn && place_lpfn >= zone_lpfn)
		return true;

	if (place->fpfn <= zone_fpfn && place->lpfn == mgr->visible_size >> PAGE_SHIFT)
		return vres->used_visible_size == size;

	list_for_each_entry(block, &vres->blocks, link) {
		unsigned long fpfn =
			xe_ttm_vram_mgr_block_offset(vres->zone, block) >> PAGE_SHIFT;
		unsigned long lpfn = fpfn +
			(xe_ttm_vram_mgr_block_size(vres->zone, block) >> PAGE_SHIFT);

		if (fpfn < place->fpfn || lpfn > place_lpfn)
			return false;
	}

	return true;
}

static const struct ttm_resource_manager_func xe_ttm_vram_mgr_func = {
	.alloc	= xe_ttm_vram_mgr_new,
	.free	= xe_ttm_vram_mgr_del,
	.intersects = xe_ttm_vram_mgr_intersects,
	.compatible = xe_ttm_vram_mgr_compatible,
	.debug	= xe_ttm_vram_mgr_debug
};

static unsigned long xe_ttm_vram_decay_gc_period(struct xe_ttm_vram_mgr *mgr)
{
	unsigned long decay = mgr->decay_interval_jiffies;
	unsigned long period = decay / 8;
	unsigned long floor = msecs_to_jiffies(60 * 1000);

	/* Never poll less often than the configured decay itself. */
	if (period < floor)
		period = min(floor, decay);
	return period;
}

static void xe_ttm_vram_decay_gc_worker(struct work_struct *work)
{
	struct xe_ttm_vram_mgr *mgr = container_of(to_delayed_work(work),
						   struct xe_ttm_vram_mgr,
						   decay_gc_work);
	struct xe_ttm_vram_offline_resource *pos, *n;
	struct xe_device *xe = ttm_to_xe_device(mgr->manager.bdev);
	unsigned long now = jiffies;
	unsigned long decay;
	bool soft_remaining = false;

	mutex_lock(&mgr->lock);
	decay = mgr->decay_interval_jiffies;
	if (!decay)
		goto unlock;

	list_for_each_entry_safe(pos, n, &mgr->offlined_pages, offlined_link) {
		if (pos->mode != XE_PAGE_OFFLINE_SOFT)
			continue;
		if (time_before(now, pos->last_seen + decay)) {
			soft_remaining = true;
			continue;
		}

		list_del(&pos->offlined_link);
		xe_ttm_vram_buddy_free(mgr, pos->zone, &pos->blocks, pos->used_visible_size);
		--mgr->n_offlined_pages;
		drm_info(&xe->drm,
			 "decay: reinstated soft-offlined page 0x%llx\n",
			 pos->addr);
		kfree(pos);
	}

	/* Nothing left to track; re-armed on demand when a new SOFT entry appears */
	if (soft_remaining)
		schedule_delayed_work(&mgr->decay_gc_work,
				      xe_ttm_vram_decay_gc_period(mgr));
unlock:
	mutex_unlock(&mgr->lock);
}

static const struct dmem_cgroup_ops xe_ttm_vram_mgr_dmem_ops;

static int xe_ttm_vram_mgr_dmem_reclaim(struct dmem_cgroup_pool_state *pool,
					u64 target_bytes, void *priv)
{
	struct ttm_resource_manager *man = priv;
	struct xe_device *xe = ttm_to_xe_device(man->bdev);
	int ret, idx;

	if (!drm_dev_enter(&xe->drm, &idx))
		return -ENODEV;

	{
		ACQUIRE(xe_pm_runtime_ioctl, pm)(xe);

		ret = ACQUIRE_ERR(xe_pm_runtime_ioctl, &pm);
		if (ret >= 0)
			ret = ttm_resource_manager_dmem_reclaim(pool, target_bytes, priv);
	}

	drm_dev_exit(idx);
	return ret;
}

static const struct dmem_cgroup_ops xe_ttm_vram_mgr_dmem_ops = {
	.reclaim = xe_ttm_vram_mgr_dmem_reclaim,
};

static void xe_ttm_vram_mgr_set_unused(struct drm_device *dev, void *arg)
{
	struct ttm_resource_manager *man = arg;

	ttm_resource_manager_set_used(man, false);
}

static void xe_ttm_vram_free_bad_pages(struct xe_ttm_vram_mgr *mgr)
{
	struct xe_ttm_vram_offline_resource *pos, *n;

	list_for_each_entry_safe(pos, n, &mgr->offlined_pages, offlined_link) {
		list_del(&pos->offlined_link);
		xe_ttm_vram_buddy_free(mgr, pos->zone, &pos->blocks,
				       pos->used_visible_size);
		--mgr->n_offlined_pages;
		kfree(pos);
	}
	list_for_each_entry_safe(pos, n, &mgr->queued_pages, queued_link) {
		list_del(&pos->queued_link);
		/* queued entries have no buddy reservation yet */
		xe_ttm_vram_buddy_free(mgr, pos->zone, &pos->blocks, 0);
		--mgr->n_queued_pages;
		kfree(pos);
	}
}

/* Tear down the buddy allocators of the first @count zones */
static void xe_ttm_vram_mgr_fini_zones(struct xe_ttm_vram_mgr *mgr,
				       unsigned int count)
{
	while (count--)
		gpu_buddy_fini(&mgr->zones[count].mm);
}

static void xe_ttm_vram_mgr_fini(struct drm_device *dev, void *arg)
{
	struct xe_device *xe = to_xe_device(dev);
	struct xe_ttm_vram_mgr *mgr = arg;
	struct ttm_resource_manager *man = &mgr->manager;

	/* Disable, not cancel: in-flight mgr_del() or RAS paths may re-arm it */
	disable_delayed_work_sync(&mgr->decay_gc_work);

	mutex_lock(&mgr->lock);
	xe_ttm_vram_free_bad_pages(mgr);
	mutex_unlock(&mgr->lock);

	if (ttm_resource_manager_evict_all(&xe->ttm, man))
		return;

	WARN_ON_ONCE(mgr->visible_avail != mgr->visible_size);

	xe_ttm_vram_mgr_fini_zones(mgr, mgr->num_zones);

	ttm_resource_manager_cleanup(&mgr->manager);

	ttm_set_driver_manager(&xe->ttm, mgr->mem_type, NULL);
}

/**
 * xe_ttm_vram_mgr_setup_zones - Set up the default zone layout of a manager
 * @mgr: the VRAM manager, not initialized yet
 * @size: usable size of the VRAM region
 *
 * Describe a single zone spanning the whole usable range of the region. The
 * region can be split later, as long as the manager is not initialized.
 */
void xe_ttm_vram_mgr_setup_zones(struct xe_ttm_vram_mgr *mgr, u64 size)
{
	mgr->zones[0] = (struct xe_ttm_vram_mgr_zone) {
		.offset = 0,
		.size = size,
	};
	mgr->num_zones = 1;
}

/**
 * xe_ttm_vram_mgr_add_zone - Carve a new zone out of a region
 * @mgr: the VRAM manager, not initialized yet
 * @size: size of the new zone
 * @top: carve the new zone out of the top of zones[0], not the bottom
 *
 * Carve the new zone out of zones[0] and shrink zones[0] by the same size.
 * With @top, the new zone is carved out of the top of zones[0], so zones[0]
 * keeps its offset, see %XE_TTM_VRAM_MGR_ZONE_ALIGN. As the zone offset has to
 * be aligned, a new zone at the top extends up to the end of zones[0] if that
 * end is not aligned. Without @top, the new zone is carved out of the bottom
 * of zones[0].
 *
 * Return: the new zone, or NULL if it cannot be added, e.g. because the
 * manager is already initialized, all zones are in use, @size is not aligned
 * to %XE_TTM_VRAM_MGR_ZONE_ALIGN or zone 0 is not larger than @size.
 */
struct xe_ttm_vram_mgr_zone *
xe_ttm_vram_mgr_add_zone(struct xe_ttm_vram_mgr *mgr, u64 size, bool top)
{
	struct xe_ttm_vram_mgr_zone *zone0 = &mgr->zones[0];
	struct xe_ttm_vram_mgr_zone *zone;
	u64 offset, end;

	/* The zones can only change while nothing can be allocated from them */
	if (ttm_resource_manager_used(&mgr->manager))
		return NULL;

	/* A manager without zones, e.g. of the device aggregate, cannot split */
	if (!mgr->num_zones || mgr->num_zones >= XE_TTM_VRAM_MGR_MAX_ZONES)
		return NULL;

	if (!size || !IS_ALIGNED(size, XE_TTM_VRAM_MGR_ZONE_ALIGN) ||
	    size >= zone0->size)
		return NULL;

	end = zone0->offset + zone0->size;
	if (top) {
		offset = ALIGN_DOWN(end - size, XE_TTM_VRAM_MGR_ZONE_ALIGN);
		/* zones[0] can't be left empty */
		if (offset <= zone0->offset)
			return NULL;
		size = end - offset;
	} else {
		offset = zone0->offset;
	}

	zone = &mgr->zones[mgr->num_zones++];
	*zone = (struct xe_ttm_vram_mgr_zone) {
		.offset = offset,
		.size = size,
	};
	if (!top)
		zone0->offset += size;
	zone0->size -= size;

	return zone;
}

/**
 * xe_ttm_vram_mgr_addr_to_zone - Find the zone containing an address
 * @mgr: the VRAM manager
 * @addr: the offset from the start of the VRAM region
 *
 * Return: the zone containing @addr, or NULL if no zone contains it.
 */
struct xe_ttm_vram_mgr_zone *
xe_ttm_vram_mgr_addr_to_zone(struct xe_ttm_vram_mgr *mgr, u64 addr)
{
	unsigned int i;

	for (i = 0; i < mgr->num_zones; ++i) {
		struct xe_ttm_vram_mgr_zone *zone = &mgr->zones[i];

		if (addr >= zone->offset && addr < zone->offset + zone->size)
			return zone;
	}

	return NULL;
}

/*
 * Create a buddy allocator for every zone of the region.
 *
 * Buddy offsets are zone relative, so zone offsets must be aligned to
 * XE_TTM_VRAM_MGR_ZONE_ALIGN for aligned buddy blocks to stay aligned in the
 * region. xe_ttm_vram_mgr_new() rejects allocations that need a larger
 * alignment than the zone offset provides.
 */
static int xe_ttm_vram_mgr_init_zones(struct xe_device *xe, struct xe_ttm_vram_mgr *mgr,
				      struct xe_vram_region *vram)
{
	unsigned int i;
	int err;

	xe_assert(xe, mgr->num_zones);

	for (i = 0; i < mgr->num_zones; ++i) {
		struct xe_ttm_vram_mgr_zone *zone = &mgr->zones[i];

		xe_assert(xe, IS_ALIGNED(zone->offset, XE_TTM_VRAM_MGR_ZONE_ALIGN));
		xe_assert(xe, zone->offset + zone->size <= vram->usable_size);

		err = gpu_buddy_init(&zone->mm, zone->size, mgr->default_page_size);
		if (err) {
			xe_ttm_vram_mgr_fini_zones(mgr, i);
			return err;
		}

		gpu_buddy_driver_set_lock(&zone->mm, &mgr->lock);
	}

	return 0;
}

/**
 * xe_ttm_vram_mgr_init - initialize TTM VRAM region
 * @xe: pointer to Xe device
 * @vram: pointer to xe_vram_region that contains the memory region attributes
 *
 * Initialize the Xe TTM manager of @vram, with one buddy allocator per zone
 * of the region.
 *
 * Returns 0 for success, negative error code otherwise.
 */
int xe_ttm_vram_mgr_init(struct xe_device *xe, struct xe_vram_region *vram)
{
	struct xe_ttm_vram_mgr *mgr = &vram->ttm;
	struct ttm_resource_manager *man = &mgr->manager;
	u64 io_size = xe_vram_region_io_size(vram);
	struct dmem_cgroup_region *cg;
	u32 decay_secs;
	int err;

	man->func = &xe_ttm_vram_mgr_func;
	mgr->mem_type = vram->placement;
	err = drmm_mutex_init(&xe->drm, &mgr->lock);
	if (err)
		return err;
	INIT_LIST_HEAD(&mgr->offlined_pages);
	INIT_LIST_HEAD(&mgr->queued_pages);
	INIT_DELAYED_WORK(&mgr->decay_gc_work, xe_ttm_vram_decay_gc_worker);
	decay_secs = xe_configfs_get_bad_page_decay_secs(to_pci_dev(xe->drm.dev));
	/* secs_to_jiffies() multiplies in u32 and would overflow */
	mgr->decay_interval_jiffies = (unsigned long)decay_secs * HZ;
	mgr->default_page_size = PAGE_SIZE;
	mgr->visible_size = io_size;
	mgr->visible_avail = io_size;

	ttm_resource_manager_init(man, &xe->ttm, xe_vram_region_usable_size(vram));

	err = xe_ttm_vram_mgr_init_zones(xe, mgr, vram);
	if (err)
		return err;

	ttm_set_driver_manager(&xe->ttm, mgr->mem_type, man);

	/*
	 * Register the fini action before the cgroup region so that devres
	 * LIFO teardown runs unregister_region before manager teardown
	 * (draining any in-flight reclaim callbacks) and the manager fini second.
	 */
	err = drmm_add_action_or_reset(&xe->drm, xe_ttm_vram_mgr_fini, mgr);
	if (err)
		return err;

	cg = drmm_cgroup_register_region(&xe->drm, xe_mem_type_to_name[mgr->mem_type],
					 &(struct dmem_cgroup_init){
						.size = man->size,
						.ops = &xe_ttm_vram_mgr_dmem_ops,
						.reclaim_priv = man,
					 });
	if (IS_ERR(cg))
		return PTR_ERR(cg);

	ttm_resource_manager_set_dmem_region(man, cg);
	ttm_resource_manager_set_used(man, true);

	return drmm_add_action_or_reset(&xe->drm, xe_ttm_vram_mgr_set_unused, man);
}

int xe_ttm_vram_mgr_alloc_sgt(struct xe_device *xe,
			      struct ttm_resource *res,
			      u64 offset, u64 length,
			      struct device *dev,
			      enum dma_data_direction dir,
			      struct sg_table **sgt)
{
	struct xe_vram_region *vram = xe_map_resource_to_region(res);
	struct xe_ttm_vram_mgr_resource *vres = to_xe_ttm_vram_mgr_resource(res);
	struct xe_res_cursor cursor;
	struct scatterlist *sg;
	int num_entries = 0;
	int i, r;

	if (vres->used_visible_size < res->size)
		return -EOPNOTSUPP;

	*sgt = kmalloc_obj(**sgt);
	if (!*sgt)
		return -ENOMEM;

	/* Determine the number of GPU_BUDDY blocks to export */
	xe_res_first(res, offset, length, &cursor);
	while (cursor.remaining) {
		num_entries++;
		/* Limit maximum size to 2GiB due to SG table limitations. */
		xe_res_next(&cursor, min_t(u64, cursor.size, SZ_2G));
	}

	r = sg_alloc_table(*sgt, num_entries, GFP_KERNEL);
	if (r)
		goto error_free;

	/* Initialize scatterlist nodes of sg_table */
	for_each_sgtable_sg((*sgt), sg, i)
		sg->length = 0;

	/*
	 * Walk down GPU_BUDDY blocks to populate scatterlist nodes
	 * @note: Use iterator api to get first the GPU_BUDDY block
	 * and the number of bytes from it. Access the following
	 * GPU_BUDDY block(s) if more buffer needs to exported
	 */
	xe_res_first(res, offset, length, &cursor);
	for_each_sgtable_sg((*sgt), sg, i) {
		phys_addr_t phys = cursor.start + xe_vram_region_io_start(vram);
		size_t size = min_t(u64, cursor.size, SZ_2G);
		dma_addr_t addr;

		addr = dma_map_resource(dev, phys, size, dir,
					DMA_ATTR_SKIP_CPU_SYNC);
		r = dma_mapping_error(dev, addr);
		if (r)
			goto error_unmap;

		sg_set_page(sg, NULL, size, 0);
		sg_dma_address(sg) = addr;
		sg_dma_len(sg) = size;

		xe_res_next(&cursor, size);
	}

	return 0;

error_unmap:
	for_each_sgtable_sg((*sgt), sg, i) {
		if (!sg->length)
			continue;

		dma_unmap_resource(dev, sg->dma_address,
				   sg->length, dir,
				   DMA_ATTR_SKIP_CPU_SYNC);
	}
	sg_free_table(*sgt);

error_free:
	kfree(*sgt);
	return r;
}

void xe_ttm_vram_mgr_free_sgt(struct device *dev, enum dma_data_direction dir,
			      struct sg_table *sgt)
{
	struct scatterlist *sg;
	int i;

	for_each_sgtable_sg(sgt, sg, i)
		dma_unmap_resource(dev, sg->dma_address,
				   sg->length, dir,
				   DMA_ATTR_SKIP_CPU_SYNC);
	sg_free_table(sgt);
	kfree(sgt);
}

/**
 * xe_ttm_vram_get_pool_sizes - Size of a VRAM pool
 * @pool: the VRAM pool
 * @size: returns the size of @pool
 * @cpu_visible_size: returns the CPU visible part of @size
 *
 * The CPU visible range starts at the beginning of the region, so only the
 * part of the zone of @pool below the end of that range is CPU visible.
 */
void xe_ttm_vram_get_pool_sizes(const struct xe_vram_pool *pool,
				u64 *size, u64 *cpu_visible_size)
{
	const struct xe_ttm_vram_mgr *mgr = &pool->region->ttm;
	const struct xe_ttm_vram_mgr_zone *zone = pool->zone;

	*size = zone->size;
	*cpu_visible_size = zone_visible_size(mgr, zone);
}

/**
 * xe_ttm_vram_get_pool_used - VRAM allocated from a pool
 * @pool: the VRAM pool, its region manager must be initialized
 * @used: returns the number of bytes allocated from @pool
 * @used_visible: returns the CPU visible part of @used
 *
 * Only the zone of @pool is counted, e.g. VRAM allocated from a zone kept
 * for the kernel is not counted for the general pool.
 */
void xe_ttm_vram_get_pool_used(const struct xe_vram_pool *pool,
			       u64 *used, u64 *used_visible)
{
	struct xe_ttm_vram_mgr *mgr = &pool->region->ttm;
	struct xe_ttm_vram_mgr_zone *zone = pool->zone;

	mutex_lock(&mgr->lock);
	*used = zone->mm.size - zone->mm.avail;
	*used_visible = zone->used_visible;
	mutex_unlock(&mgr->lock);
}

/**
 * xe_ttm_vram_get_pool_avail - Free VRAM of a pool
 * @pool: the VRAM pool, its region manager must be initialized
 *
 * Return: the number of bytes that can still be allocated from @pool.
 */
u64 xe_ttm_vram_get_pool_avail(const struct xe_vram_pool *pool)
{
	struct xe_ttm_vram_mgr *mgr = &pool->region->ttm;
	u64 avail;

	mutex_lock(&mgr->lock);
	avail = pool->zone->mm.avail;
	mutex_unlock(&mgr->lock);

	return avail;
}

/**
 * xe_ttm_vram_get_retired_pages - Get a snapshot of the retired VRAM pages
 * @xe: xe device instance
 * @list: drm-ras snapshot to add the retired pages to
 *
 * Return: 0 on success, negative error code otherwise.
 */
int xe_ttm_vram_get_retired_pages(struct xe_device *xe, struct drm_ras_retired_pages *list)
{
	struct xe_ttm_vram_offline_resource *pos;
	struct drm_ras_retired_page page;
	struct xe_tile *tile;
	u8 id;
	int ret;

	for_each_tile(tile, xe, id) {
		struct ttm_resource_manager *man;
		struct xe_ttm_vram_mgr *mgr;
		struct xe_vram_region *vr;

		man = ttm_manager_type(&xe->ttm, XE_PL_VRAM0 + id);
		if (!man || !tile->mem.vram)
			continue;
		vr = tile->mem.vram->region;
		mgr = to_xe_ttm_vram_mgr(man);

		guard(mutex)(&mgr->lock);

		list_for_each_entry(pos, &mgr->offlined_pages, offlined_link) {
			page = (struct drm_ras_retired_page) {
				.address = pos->addr + vr->dpa_base,
				.size = PAGE_SIZE,
				.status = DRM_RAS_RETIRED_PAGE_STATUS_RETIRED,
			};

			ret = drm_ras_retired_pages_add(list, &page);
			if (ret)
				return ret;
		}

		list_for_each_entry(pos, &mgr->queued_pages, queued_link) {
			page = (struct drm_ras_retired_page) {
				.address = pos->addr + vr->dpa_base,
				.size = PAGE_SIZE,
				.status = pos->status == XE_PAGE_RESERVE_FAIL ?
					  DRM_RAS_RETIRED_PAGE_STATUS_FAILED :
					  DRM_RAS_RETIRED_PAGE_STATUS_PENDING,
			};

			ret = drm_ras_retired_pages_add(list, &page);
			if (ret)
				return ret;
		}
	}

	return 0;
}

static int xe_ttm_vram_purge_page(struct xe_device *xe, struct xe_bo *bo)
{
	u32 q_flag = DRM_XE_EXEC_QUEUE_BAN_REASON_PAGE_OFFLINE;
	struct ttm_operation_ctx ctx = {};
	struct xe_exec_queue *q_to_put = NULL;
	struct xe_exec_queue *q = NULL;
	struct xe_vm *vm = NULL;
	u32	flags;
	int ret = 0;

	xe_bo_lock(bo, false);
	if (bo->vm)
		vm = xe_vm_get(bo->vm);
	flags = bo->flags;
	xe_bo_unlock(bo);
	/*  Ban VM if BO is PPGTT */
	if (vm && (flags & XE_BO_FLAG_PAGETABLE)) {
		struct xe_exec_queue *eq;
		int id;

		down_write(&vm->lock);
		if (xe->info.has_ctx_tlb_inval) {
			/*
			 * Must be the write lock: send_tlb_inval_ctx_ppgtt()
			 * mutates this list (list_move_tail() onto an on-stack
			 * head) while holding only the read lock, relying on
			 * tlb_inval->seqno_lock to keep itself the sole
			 * mutator. Traversing it under down_read() would let
			 * this walk follow entries onto that stack list.
			 */
			down_write(&vm->exec_queues.lock);
			for (id = 0; id < ARRAY_SIZE(vm->exec_queues.list); id++)
				list_for_each_entry(eq, &vm->exec_queues.list[id],
						    vm_exec_queue_link)
					atomic_or(q_flag, &eq->ban_reason);
			up_write(&vm->exec_queues.lock);
		} else {
			list_for_each_entry(eq, &vm->preempt.exec_queues, lr.link)
				atomic_or(q_flag, &eq->ban_reason);
		}
		smp_wmb(); /* Force all queue bits to be visible before killing the VM */
		xe_vm_kill(vm, true);
		up_write(&vm->lock);
	}
	if (vm)
		xe_vm_put(vm);

	xe_bo_lock(bo, false);
	q = READ_ONCE(bo->q);
	/*  Ban exec queue if BO is lrc */
	if (q && xe_exec_queue_get_unless_zero(q)) {
		/* ban queue */
		atomic_or(q_flag, &q->ban_reason);
		smp_wmb(); /* Force bit change to finish before state change triggers */
		q_to_put = q;
	}

	if (bo->purgeable.state == XE_MADV_PURGEABLE_PURGED) {
		/* Already purged by shrinker during unlocked window — nothing to do */
		xe_bo_unlock(bo);
		goto out;
	}

	/*
	 * The caller's user+pinned check was lockless (mgr->lock only), so an
	 * external pin can race in before we get here. Re-validate now that
	 * we hold the reservation lock and reject the purge instead of
	 * unpinning a BO userspace still expects to be resident. Request SBR
	 * the same way the caller's own critical-BO check does.
	 */
	if (xe_bo_is_user(bo) && xe_bo_is_pinned(bo)) {
		xe_bo_unlock(bo);
		ret = -EIO;
		goto out;
	}

	xe_bo_set_purgeable_state(bo, XE_MADV_PURGEABLE_DONTNEED);
	ttm_bo_unmap_virtual(&bo->ttm);   /* nuke CPU mmap + VRAM IO mappings */
	if (xe_bo_is_pinned(bo))
		xe_bo_unpin(bo);
	ret = xe_ttm_bo_purge(&bo->ttm, &ctx);
	xe_bo_unlock(bo);

out:
	if (q_to_put) {
		xe_exec_queue_kill(q_to_put);
		xe_exec_queue_put(q_to_put);
	}

	return ret;
}

static bool xe_ttm_vram_page_already_processed(struct xe_ttm_vram_mgr *mgr,
					       u64 addr)
{
	struct xe_ttm_vram_offline_resource *pos;

	lockdep_assert_held(&mgr->lock);

	list_for_each_entry(pos, &mgr->offlined_pages, offlined_link) {
		if (pos->addr == addr) {
			if (pos->mode == XE_PAGE_OFFLINE_SOFT)
				pos->mode = XE_PAGE_OFFLINE_HARD;
			pos->last_seen = jiffies;
			return true;
		}
	}

	list_for_each_entry(pos, &mgr->queued_pages, queued_link) {
		if (pos->addr == addr) {
			if (pos->mode == XE_PAGE_OFFLINE_SOFT)
				pos->mode = XE_PAGE_OFFLINE_HARD;
			pos->last_seen = jiffies;
			return true;
		}
	}

	return false;
}

/*
 * Resolve the BO currently owning @block and take a reference on it.
 *
 * Called with @mgr->lock held, which serializes against
 * xe_ttm_vram_buddy_free() clearing block->private.
 *
 * Returns NULL when there is no xe_bo we can act on: either the block is
 * free, or the resource is temporarily owned by a TTM ghost object because
 * a move or a pipelined gutting is still in flight. In both cases the
 * blocks will hit xe_ttm_vram_mgr_del() on their own and the pending
 * reservation is retried from there.
 */
static struct xe_bo *xe_ttm_vram_block_owner_get(struct xe_device *xe,
						 struct gpu_buddy_block *block)
{
	struct ttm_resource *res = block->private;
	struct ttm_buffer_object *tbo;
	struct xe_bo *bo;

	if (!res)
		return NULL;

	guard(spinlock)(&xe->ttm.lru_lock);

	/*
	 * res->bo is updated under bdev->lru_lock by ttm_resource_set_bo().
	 * Racing with a ghost transfer here is benign: we either see the old
	 * owner (whose purge is a no-op and the retry path recovers) or the
	 * ghost (rejected below).
	 *
	 * A ghost is a bare ttm_transfer_obj, not an xe_bo, so ttm_to_xe_bo()
	 * on one would be out of bounds. xe_bo_is_xe_bo() rejects it since
	 * only our own BOs carry xe_ttm_bo_destroy().
	 */
	tbo = READ_ONCE(res->bo);
	if (!tbo || !xe_bo_is_xe_bo(tbo))
		return NULL;

	bo = ttm_to_xe_bo(tbo);

	/* The BO may already be in teardown with a zero refcount */
	return xe_bo_get_unless_zero(bo) ? bo : NULL;
}

static int xe_ttm_vram_reserve_page_at_addr(struct xe_device *xe, u64 addr,
					    struct xe_ttm_vram_mgr *vram_mgr, bool permanent)
{
	struct xe_ttm_vram_offline_resource *nentry;
	struct xe_ttm_vram_mgr_zone *zone;
	struct xe_bo *pbo_to_put = NULL;
	struct xe_bo *pbo = NULL;
	struct gpu_buddy_block *block;
	u64 size = PAGE_SIZE;
	int ret = 0;

	scoped_guard(mutex, &vram_mgr->lock) {
		if (xe_ttm_vram_page_already_processed(vram_mgr, addr))
			return -EEXIST;
		zone = xe_ttm_vram_mgr_addr_to_zone(vram_mgr, addr);
		if (WARN_ON(!zone))
			return -ENXIO;
		block = gpu_buddy_allocated_addr_to_block(&zone->mm,
							  addr - zone->offset);
		if (WARN_ON(IS_ERR(block)))
			return PTR_ERR(block);

		nentry = kzalloc_obj(*nentry);
		if (!nentry)
			return -ENOMEM;
		INIT_LIST_HEAD(&nentry->blocks);
		nentry->status = XE_PAGE_RESERVE_PENDING;
		nentry->addr = addr;
		nentry->zone = zone;
		/*
		 * Pages reloaded from firmware's non-volatile permanent list are
		 * already confirmed bad by a prior boot; never let them decay back in.
		 */
		nentry->mode = permanent ? XE_PAGE_OFFLINE_HARD : XE_PAGE_OFFLINE_SOFT;
		nentry->last_seen = jiffies;

		if (block) {
			pbo = xe_ttm_vram_block_owner_get(xe, block);

			/*
			 * Critical kernel BO? Best-effort check without resv lock;
			 * worst case a concurrent pin causes reset path unnecessarily.
			 */
			if (pbo && ((pbo->ttm.type == ttm_bo_type_kernel &&
				     !(pbo->flags & XE_BO_FLAG_PINNED_LATE_RESTORE)) ||
				    (xe_bo_is_user(pbo) && xe_bo_is_pinned(pbo)))) {
				kfree(nentry);
				pbo_to_put = pbo;
				drm_err(&xe->drm,
					"%s: addr: 0x%llx is critical kernel bo, requesting SBR\n",
					__func__, addr);
				break;
			}
			/* Queue free(to-be-purged) pages */
			++vram_mgr->n_queued_pages;
			list_add(&nentry->queued_link, &vram_mgr->queued_pages);
		} else {
			/* Immediately offline unoccupied pages */
			/* Queue free(to-be-reserved) pages */
			ret = xe_ttm_vram_buddy_alloc(vram_mgr, zone, addr,
						      addr + size,
						      size, size, &nentry->blocks,
						      GPU_BUDDY_RANGE_ALLOCATION,
						      NULL, &nentry->used_visible_size);
			if (ret) {
				nentry->status = XE_PAGE_RESERVE_FAIL;
				drm_dbg(&xe->drm,
					"Page at addr:0x%llx still busy (%d), deferring reservation\n",
					addr, ret);
				++vram_mgr->n_queued_pages;
				list_add(&nentry->queued_link, &vram_mgr->queued_pages);
				return 0;
			}
			++vram_mgr->n_offlined_pages;
			list_add(&nentry->offlined_link, &vram_mgr->offlined_pages);
			if (!permanent && vram_mgr->decay_interval_jiffies &&
			    !delayed_work_pending(&vram_mgr->decay_gc_work)) {
				schedule_delayed_work(&vram_mgr->decay_gc_work,
						      xe_ttm_vram_decay_gc_period(vram_mgr));
			}
			return ret;
		}
	}

	/* Deferred put outside lock to avoid recursive deadlock */
	if (pbo_to_put) {
		xe_bo_put(pbo_to_put);
		/* Hint System controller driver for reset with -EIO  */
		return -EIO;
	}

	if (pbo) {
		/*
		 * Purge BO containing address - reference held from above.
		 * This does not necessarily free the blocks synchronously: if
		 * the BO is not idle, ttm_bo_pipeline_gutting() hands the
		 * resource to a ghost object and it is released only once the
		 * move fences signal. The reservation below then fails and is
		 * retried from xe_ttm_vram_mgr_del().
		 */
		ret = xe_ttm_vram_purge_page(xe, pbo);
		xe_bo_put(pbo);
		if (ret == -EIO) {
			/* Raced into an external pin after the lockless check above */
			drm_err(&xe->drm,
				"%s: addr: 0x%llx became externally pinned, requesting SBR\n",
				__func__, addr);
			return ret;
		}
		if (ret)
			drm_warn(&xe->drm, "Purge failed at addr:0x%llx, ret:%d\n", addr, ret);
	}

	return 0;
}

static struct xe_vram_region *xe_ttm_vram_addr_to_region(struct xe_device *xe, u64 addr)
{
	struct xe_tile *tile;
	u8 id;

	for_each_tile(tile, xe, id) {
		struct xe_vram_region *vr;

		if (!tile->mem.vram)
			continue;

		vr = tile->mem.vram->region;

		if (addr >= vr->dpa_base && addr < (vr->dpa_base + vr->usable_size))
			return vr;

		/* CCS, GSM, or DSM — infrastructure zone, needs reset */
		if (addr >= (vr->dpa_base + vr->usable_size) &&
		    addr < (vr->dpa_base + vr->actual_physical_size))
			return NULL;
	}

	/*
	 * Return an explicit error pointer so the caller knows the addr
	 * is invalid and should be ignored, NOT SBR.
	 */
	return ERR_PTR(-EOPNOTSUPP);
}

/**
 * xe_ttm_vram_handle_addr_fault - Handle vram physical address error flagged
 * @xe: pointer to parent device
 * @addr: physical faulty address
 * @permanent: true if the address is already confirmed bad from a prior boot
 * (e.g. sourced from firmware's non-volatile list) and must never be eligible
 * for decay-based reinstatement
 *
 * Handle the physical faulty address error on specific tile.
 *
 * Returns 0 for success, negative error code otherwise as follow:
 * * %-EIO - critical BO or address outside any VRAM region; next action is reset.
 * * %-EOPNOTSUPP - log-only policy or unknown address; no further action.
 * * %-ENOMEM - allocation failure; next action is reset.
 * * %-ENXIO - address not found in buddy; no further action.
 * * %-EEXIST - address already processed; no further action.
 *
 * A return of 0 means the page is tracked. It may still be listed as
 * pending if the blocks backing it could not be freed immediately; the
 * reservation is then completed from xe_ttm_vram_mgr_del().
 */
int xe_ttm_vram_handle_addr_fault(struct xe_device *xe, u64 addr, bool permanent)
{
	struct xe_ttm_vram_mgr *vram_mgr;
	struct xe_vram_region *vr;

	/* Assert that the address is PAGE_SIZE aligned */
	if (WARN_ON_ONCE(!IS_ALIGNED(addr, PAGE_SIZE))) {
		drm_err(&xe->drm, "Address %llx is not %lu aligned!\n", addr, PAGE_SIZE);
		return -EINVAL;
	}

	vr = xe_ttm_vram_addr_to_region(xe, addr);
	if (IS_ERR(vr)) {
		/*
		 * The addr is outside VRAM and GSM.
		 * Log a debug message if needed, and safely exit/ignore.
		 */
		drm_dbg(&xe->drm, "Address %llx is out of bounds, ignoring fault.\n", addr);
		return PTR_ERR(vr);
	}
	if (!vr) {
		drm_err(&xe->drm, "%s:%d GSM addr:%llx error requesting SBR\n",
			__func__, __LINE__, addr);
		/* Hint System controller driver for reset with -EIO  */
		return -EIO;
	}
	vram_mgr = &vr->ttm;

	if (!xe_ras_get_enable_vram_page_offline(xe)) {
		xe_err(xe, "0x%llx is reported as corrupted address by HW\n",
		       addr);
		return -EOPNOTSUPP;
	}

	/* Reserve page at address */
	return xe_ttm_vram_reserve_page_at_addr(xe, addr - vr->dpa_base, vram_mgr, permanent);
}
EXPORT_SYMBOL(xe_ttm_vram_handle_addr_fault);

/**
 * xe_ttm_vram_inject_fault - Inject a VRAM page fault for testing
 * @xe: xe device instance
 *
 * Picks the last unallocated VRAM page and reports it as faulted
 * via xe_ttm_vram_handle_addr_fault(). Used by the fault-inject
 * debugfs interface for testing page offlining.
 *
 * Note: Executing this test will permanently retire the allocated
 * memory tracking pages. The driver must be rebound (unbind and bind)
 * post-test execution to reclaim the reserved space, as these pages
 * cannot be freed or reclaimed dynamically while the current instance
 * remains active.
 *
 * Return: 0 on success, negative error code on failure.
 */
int xe_ttm_vram_inject_fault(struct xe_device *xe)
{
	struct xe_tile *tile = xe_device_get_root_tile(xe);
	struct xe_vram_region *vr = tile->mem.vram->region;
	struct xe_ttm_vram_mgr *vram_mgr = &vr->ttm;
	u64 addr;

	/* Stay within the buddy-managed range; CCS/GSM/DSM sit beyond usable_size */
	if (vr->usable_size < PAGE_SIZE)
		return -ENOSPC;

	addr = ALIGN_DOWN(vr->usable_size - PAGE_SIZE, PAGE_SIZE);
	while (addr < vr->usable_size) {
		struct xe_ttm_vram_mgr_zone *zone;
		struct gpu_buddy_block *block;
		bool found = false;

		scoped_guard(mutex, &vram_mgr->lock) {
			zone = xe_ttm_vram_mgr_addr_to_zone(vram_mgr, addr);
			if (zone) {
				u64 offset = addr - zone->offset;

				block = gpu_buddy_allocated_addr_to_block(&zone->mm, offset);
				if (!block)
					found = true;
			}
		}

		/*
		 * Intentional race window: xe_ttm_vram_handle_addr_fault()
		 * re-acquires vram_mgr->lock internally, so we cannot hold
		 * it here. A concurrent allocation claiming this page between
		 * the two calls is an acceptable false negative for this
		 * test-only path.
		 */
		if (found)
			return xe_ttm_vram_handle_addr_fault(xe, addr + vr->dpa_base, false);

		cond_resched();
		if (addr == 0)
			break;
		addr -= PAGE_SIZE;
	}

	return -ENOSPC;
}
EXPORT_SYMBOL(xe_ttm_vram_inject_fault);

static int vram_bad_pages_show(struct seq_file *m, void *unused)
{
	struct xe_device *xe = m->private;
	struct xe_ttm_vram_offline_resource *pos;
	struct ttm_resource_manager *man;
	struct xe_ttm_vram_mgr *mgr;
	struct xe_tile *tile;
	u8 id;

	seq_printf(m, "max_pages: %u\n", xe_ras_get_max_pages(xe));

	for_each_tile(tile, xe, id) {
		struct xe_vram_region *vr;

		man = ttm_manager_type(&xe->ttm, XE_PL_VRAM0 + id);
		if (!man || !tile->mem.vram)
			continue;

		vr = tile->mem.vram->region;
		mgr = to_xe_ttm_vram_mgr(man);

		mutex_lock(&mgr->lock);

		list_for_each_entry(pos, &mgr->offlined_pages, offlined_link) {
			u64 pfn;

			pfn = (pos->addr + vr->dpa_base) >> PAGE_SHIFT;
			seq_printf(m, "0x%016llx : 0x%016lx : R\n", pfn, PAGE_SIZE);
		}

		list_for_each_entry(pos, &mgr->queued_pages, queued_link) {
			u64 pfn;

			pfn = (pos->addr + vr->dpa_base) >> PAGE_SHIFT;
			seq_printf(m, "0x%016llx : 0x%016lx : %c\n",
				   pfn, PAGE_SIZE, pos->status ? 'F' : 'P');
		}

		mutex_unlock(&mgr->lock);
	}

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(vram_bad_pages);

/**
 * xe_ttm_vram_debugfs_init - Initialize VRAM debugfs interfaces
 * @xe: The xe device structure pointer
 * @root: The root dentry of the debugfs directory
 *
 * This function registers platform-specific VRAM debugfs files used for
 * testing and debugging. Currently, it exposes the "vram_bad_pages" interface
 * to inspect marked faulty memory pages, restricted specifically to the
 * %XE_CRESCENTISLAND platform.
 *
 * Return: Void.
 */
void xe_ttm_vram_debugfs_init(struct xe_device *xe, struct dentry *root)
{
	/*
	 * TODO: Replace platform check with xe->info
	 * once the feature flag is plumbed through device info.
	 */
	if (xe->info.platform != XE_CRESCENTISLAND)
		return;
	debugfs_create_file("vram_bad_pages", 0444, root, xe, &vram_bad_pages_fops);
}

#if IS_BUILTIN(CONFIG_DRM_XE_KUNIT_TEST)
#include "tests/xe_ttm_vram_mgr_kunit.c"
#endif
