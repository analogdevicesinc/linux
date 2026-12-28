/* SPDX-License-Identifier: MIT */
/*
 * Copyright © 2022 Intel Corporation
 */

#ifndef _XE_TTM_VRAM_MGR_TYPES_H_
#define _XE_TTM_VRAM_MGR_TYPES_H_

#include <linux/gpu_buddy.h>
#include <linux/sizes.h>
#include <linux/workqueue.h>
#include <drm/ttm/ttm_device.h>

#define XE_BAD_PAGE_DECAY_SECS_DEFAULT	(24 * 60 * 60)

enum xe_page_offline_mode {
	XE_PAGE_OFFLINE_SOFT = 0,
	XE_PAGE_OFFLINE_HARD,
};

/**
 * struct xe_ttm_vram_mgr_zone - Non-overlapping part of a VRAM region
 *
 * Each zone is backed by a separate buddy allocator, so an allocation is
 * always served by exactly one zone and never crosses a zone boundary.
 * Allocating a whole zone does not need %GPU_BUDDY_RANGE_ALLOCATION, which
 * has to walk the buddy tree looking for free blocks inside the range.
 *
 * The zone layout is set up before the manager is initialized and is fixed
 * afterwards. The buddy allocators are created by xe_ttm_vram_mgr_init().
 */
struct xe_ttm_vram_mgr_zone {
	/** @offset: offset of the zone from the start of the VRAM region */
	u64 offset;
	/** @size: size of the zone in bytes */
	u64 size;
	/** @mm: DRM buddy allocator which manages this zone */
	struct gpu_buddy mm;
	/** @used_visible: CPU visible bytes allocated from this zone */
	u64 used_visible;
};

/**
 * define XE_TTM_VRAM_MGR_MAX_ZONES - Maximum number of zones in a VRAM region
 */
#define XE_TTM_VRAM_MGR_MAX_ZONES	2

/**
 * define XE_TTM_VRAM_MGR_ZONE_ALIGN - Required alignment of a zone offset
 *
 * Buddy offsets are relative to the start of the zone, so a block aligned
 * within the zone is only aligned in the region if the zone offset is. Align
 * zone offsets to 2M, which keeps 64K and 2M pages usable in every zone, as
 * a zone that has to fit in the CPU visible VRAM can't be 1G aligned.
 *
 * In a zone with an offset not aligned to 1G, blocks are not 1G aligned in
 * the region, so they are mapped with 2M PTEs instead of 1G PTEs, and the
 * allocations that need 1G alignment are rejected by xe_ttm_vram_mgr_new().
 * Hence a new zone is carved out of the top of the region, unless it has to
 * be CPU visible on small BAR, so that zones[0] keeps starting at 0.
 */
#define XE_TTM_VRAM_MGR_ZONE_ALIGN	SZ_2M

/**
 * struct xe_ttm_vram_mgr - Xe TTM VRAM manager
 *
 * Manages placement of TTM resource in VRAM.
 */
struct xe_ttm_vram_mgr {
	/** @manager: Base TTM resource manager */
	struct ttm_resource_manager manager;
	/** @mm: DRM buddy allocator which manages the VRAM */
	struct gpu_buddy mm;
	/** @zones: Zones the VRAM region is split into */
	struct xe_ttm_vram_mgr_zone zones[XE_TTM_VRAM_MGR_MAX_ZONES];
	/** @num_zones: Number of valid entries in @zones */
	unsigned int num_zones;
	/** @offlined_pages: List of offlined pages */
	struct list_head offlined_pages;
	/** @n_offlined_pages: Number of offlined pages */
	u16 n_offlined_pages;
	/** @queued_pages: List of queued pages */
	struct list_head queued_pages;
	/** @n_queued_pages: Number of queued pages */
	u16 n_queued_pages;
	/** @visible_size: Probed size of the CPU visible portion */
	u64 visible_size;
	/** @visible_avail: CPU visible portion still unallocated */
	u64 visible_avail;
	/** @default_page_size: default page size */
	u64 default_page_size;
	/** @lock: protects allocations of VRAM */
	struct mutex lock;
	/** @mem_type: The TTM memory type */
	u32 mem_type;
	/** @decay_gc_work: reinstates expired soft-offlined pages */
	struct delayed_work decay_gc_work;
	/** @decay_interval_jiffies: soft-offline decay interval */
	unsigned long decay_interval_jiffies;
};

/**
 * struct xe_ttm_vram_mgr_resource - Xe TTM VRAM resource
 */
struct xe_ttm_vram_mgr_resource {
	/** @base: Base TTM resource */
	struct ttm_resource base;
	/** @blocks: list of DRM buddy blocks */
	struct list_head blocks;
	/** @zone: Zone @blocks were allocated from */
	struct xe_ttm_vram_mgr_zone *zone;
	/** @used_visible_size: How many CPU visible bytes this resource is using */
	u64 used_visible_size;
	/** @flags: flags associated with the resource */
	unsigned long flags;
};

/**
 * enum xe_page_reserve_status - Buddy reservation status
 * @XE_PAGE_RESERVE_PENDING: reservation in progress
 * @XE_PAGE_RESERVE_FAIL: reservation failed
 */
enum xe_page_reserve_status {
	XE_PAGE_RESERVE_PENDING = 0,
	XE_PAGE_RESERVE_FAIL,
};

/**
 * struct xe_ttm_vram_offline_resource - Tracks a single offlined VRAM page
 */
struct xe_ttm_vram_offline_resource {
	/** @offlined_link: Link into mgr->offlined_pages */
	struct list_head offlined_link;
	/** @queued_link: Link into mgr->queued_pages */
	struct list_head queued_link;
	/** @blocks: Buddy blocks reserved for this page */
	struct list_head blocks;
	/** @zone: Zone @blocks were reserved from */
	struct xe_ttm_vram_mgr_zone *zone;
	/** @used_visible_size: CPU-visible bytes consumed */
	u64 used_visible_size;
	/** @addr: Faulty DPA reported by HW */
	u64 addr;
	/** @status: buddy reservation status */
	enum xe_page_reserve_status status;
	/** @mode: soft or hard offline mode */
	enum xe_page_offline_mode mode;
	/** @last_seen: most recent hardware report time */
	unsigned long last_seen;
};

#endif
