/* SPDX-License-Identifier: MIT */
/*
 * Copyright © 2025 Intel Corporation
 */

#ifndef _XE_VRAM_TYPES_H_
#define _XE_VRAM_TYPES_H_

#if IS_ENABLED(CONFIG_DRM_XE_PAGEMAP)
#include <drm/drm_pagemap.h>
#endif

#include "xe_ttm_vram_mgr_types.h"

struct xe_device;
struct xe_migrate;

/**
 * enum xe_vram_binding - VRAM region binding types
 * @XE_VRAM_BINDING_NONE: no binding assigned, default value of a zeroed region
 * @XE_VRAM_BINDING_DEVICE: device-level region aggregating all tile VRAM regions
 * @XE_VRAM_BINDING_TILE: VRAM region bound to a tile
 */
enum xe_vram_binding {
	XE_VRAM_BINDING_NONE = 0,
	XE_VRAM_BINDING_DEVICE,
	XE_VRAM_BINDING_TILE,
};

/**
 * enum xe_vram_pool_type - Intended use of a VRAM pool
 * @XE_VRAM_POOL_GENERAL: general use, available to userspace
 * @XE_VRAM_POOL_KERNEL: kernel only, never exposed to userspace
 */
enum xe_vram_pool_type {
	XE_VRAM_POOL_GENERAL = 0,
	XE_VRAM_POOL_KERNEL,
};

/**
 * DOC: VRAM regions, pools and zones
 *
 * VRAM is described by three objects:
 *
 * - struct xe_vram_region: a physically contiguous range of VRAM with its
 *   DPA range, BAR mapping and TTM resource manager.
 * - struct xe_ttm_vram_mgr_zone: a non-overlapping part of a region, backed
 *   by a separate buddy allocator.
 * - struct xe_vram_pool: the handle used to allocate VRAM. It carries the
 *   intended use (general or kernel-only) and points to the region and zone
 *   backing it, so allocation paths never deal with regions or zones
 *   directly.
 *
 * Regions
 * -------
 *
 * A VRAM region is the physical representation of a piece of VRAM. It holds
 * the hardware properties of that memory: its DPA range, the part mapped
 * through the VRAM BAR and its usable size. It also owns the TTM placement
 * and resource manager, so TTM sees every region as a separate memory type.
 *
 * Each tile has at least one VRAM region. A region is identified by the
 * (binding, id) pair. For tile regions the id is the tile id, which the uAPI
 * relies on.
 *
 * The device-level aggregate region only sums up the tile regions for
 * reporting. It has no resource manager and no zones, and nothing is ever
 * allocated from it::
 *
 *         xe_vram_region "device" (VRAM region id 0, binding DEVICE)
 *         ,-------------------------------------------------------------.
 *         | ttm:   unused, no resource manager                          |
 *         | zones: none, nothing is allocated from this region          |
 *         | size:  total VRAM of all tiles                              |
 *         `-------------------------------------------------------------'
 *
 * Zones
 * -----
 *
 * The VRAM manager of a region holds its zone layout. An allocation is
 * always served by a single zone and never crosses a zone boundary.
 *
 * By default a tile region has a single zone, zones[0], spanning the whole
 * usable range. zones[0] always backs the general pool. Before the manager
 * is initialized, a dedicated zone can be carved out of zones[0]. It takes
 * the next free index, and zones[0] is shrunk by the same size.
 *
 * Buddy offsets are zone relative, so a zone can only use 1G pages if it
 * starts at a 1G aligned offset. A dedicated zone is therefore carved out
 * of the top of the region, so zones[0] keeps starting at 0.
 *
 * The VRAM BAR maps a region from its bottom, so on small BAR only the
 * bottom of the region is CPU visible. A zone is a single range, and only
 * zones[0] may cross the end of the CPU visible range. On small BAR a
 * dedicated zone is therefore carved out of the bottom of the region and
 * has to fit in the CPU visible range, leaving some of it to zones[0].
 *
 * Example of a region split on small BAR for a CPU visible kernel pool and
 * of a region with the default layout::
 *
 *         xe_vram_region "tile0" (VRAM region id 0, binding TILE)
 *         ,-------------------------------------------------------------.
 *         | ttm: struct xe_ttm_vram_mgr (one manager)                   |
 *         | .---------------------------------------------------------. |
 *         | |  zones[1]                 |  zones[0]                   | |
 *         | |  offset 0                 |  offset zone_size           | |
 *         | |  size   zone_size         |  size   usable - zone_size  | |
 *         | |  own buddy allocator      |  own buddy allocator        | |
 *         | `---------------------------------------------------------' |
 *         `-------------------------------------------------------------'
 *                  ^                               ^
 *                  |                               |
 *             kernel pool                     general pool
 *
 *         xe_vram_region "tile1" (VRAM region id 1, binding TILE)
 *         ,-------------------------------------------------------------.
 *         | ttm: struct xe_ttm_vram_mgr (one manager)                   |
 *         | .---------------------------------------------------------. |
 *         | |  zones[0]                                               | |
 *         | |  offset 0                                               | |
 *         | |  size   whole usable range                              | |
 *         | |  own buddy allocator                                    | |
 *         | `---------------------------------------------------------' |
 *         `-------------------------------------------------------------'
 *                                     ^
 *                                     |
 *                                general pool
 *
 * Pools
 * -----
 *
 * BO placement takes the pools from the tile (&xe_tile.mem.vram and
 * &xe_tile.mem.kernel_vram) and turns them into a TTM placement restricted
 * to the pool's zone.
 *
 * A full zone never spills into another zone or another region, otherwise
 * the reservation would be meaningless. Until a dedicated kernel zone is
 * carved out, &xe_tile.mem.kernel_vram simply points to the general pool.
 */

/**
 * struct xe_vram_pool - VRAM allocation handle
 *
 * Stateless handle tying an intended use to the VRAM region and zone that
 * back it. See the DOC above.
 */
struct xe_vram_pool {
	/** @region: VRAM region serving this pool */
	struct xe_vram_region *region;
	/** @zone: zone of the @region manager serving this pool */
	struct xe_ttm_vram_mgr_zone *zone;
	/** @type: what allocations from this pool are for */
	enum xe_vram_pool_type type;
};

/**
 * struct xe_vram_region - memory region structure
 * This is used to describe a memory region in xe
 * device, such as HBM memory or CXL extension memory.
 */
struct xe_vram_region {
	/** @xe: Back pointer to xe device */
	struct xe_device *xe;
	/**
	 * @id: VRAM region instance id
	 *
	 * The pair (@binding, @id) must uniquely identify a VRAM region.
	 */
	u8 id;
	/** @binding: VRAM region instance binding */
	enum xe_vram_binding binding;
	/** @io_start: IO start address of this VRAM instance */
	resource_size_t io_start;
	/**
	 * @io_size: IO size of this VRAM instance
	 *
	 * This represents how much of this VRAM we can access
	 * via the CPU through the VRAM BAR. This can be smaller
	 * than @usable_size, in which case only part of VRAM is CPU
	 * accessible (typically the first 256M). This
	 * configuration is known as small-bar.
	 */
	resource_size_t io_size;
	/** @dpa_base: This memory regions's DPA (device physical address) base */
	resource_size_t dpa_base;
	/**
	 * @usable_size: usable size of VRAM
	 *
	 * Usable size of VRAM excluding reserved portions
	 * (e.g stolen mem)
	 */
	resource_size_t usable_size;
	/**
	 * @actual_physical_size: Actual VRAM size
	 *
	 * Actual VRAM size including reserved portions
	 * (e.g stolen mem)
	 */
	resource_size_t actual_physical_size;
	/** @mapping: pointer to VRAM mappable space */
	void __iomem *mapping;
	/** @ttm: VRAM TTM manager */
	struct xe_ttm_vram_mgr ttm;
	/** @placement: TTM placement dedicated for this region */
	u32 placement;
#if IS_ENABLED(CONFIG_DRM_XE_PAGEMAP)
	/** @migrate: Back pointer to migrate */
	struct xe_migrate *migrate;
	/** @dpagemap_cache: drm_pagemap cache. */
	struct drm_pagemap_cache *dpagemap_cache;
#endif
};

#endif
