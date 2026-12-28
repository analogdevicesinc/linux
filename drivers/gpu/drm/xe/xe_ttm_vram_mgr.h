/* SPDX-License-Identifier: MIT */
/*
 * Copyright © 2022 Intel Corporation
 */

#ifndef _XE_TTM_VRAM_MGR_H_
#define _XE_TTM_VRAM_MGR_H_

#include "xe_ttm_vram_mgr_types.h"
#include "xe_vram_types.h"

enum dma_data_direction;
struct drm_ras_retired_pages;
struct xe_device;
struct xe_tile;
struct xe_vram_region;

int xe_ttm_vram_mgr_init(struct xe_device *xe, struct xe_vram_region *vram);
void xe_ttm_vram_mgr_setup_zones(struct xe_ttm_vram_mgr *mgr, u64 size);
struct xe_ttm_vram_mgr_zone *
xe_ttm_vram_mgr_add_zone(struct xe_ttm_vram_mgr *mgr, u64 size, bool top);
struct xe_ttm_vram_mgr_zone *
xe_ttm_vram_mgr_addr_to_zone(struct xe_ttm_vram_mgr *mgr, u64 addr);
void xe_ttm_vram_debugfs_init(struct xe_device *xe, struct dentry *root);
int xe_ttm_vram_mgr_alloc_sgt(struct xe_device *xe,
			      struct ttm_resource *res,
			      u64 offset, u64 length,
			      struct device *dev,
			      enum dma_data_direction dir,
			      struct sg_table **sgt);
void xe_ttm_vram_mgr_free_sgt(struct device *dev, enum dma_data_direction dir,
			      struct sg_table *sgt);

u64 xe_ttm_vram_get_pool_avail(const struct xe_vram_pool *pool);
void xe_ttm_vram_get_pool_sizes(const struct xe_vram_pool *pool,
				u64 *size, u64 *cpu_visible_size);
void xe_ttm_vram_get_pool_used(const struct xe_vram_pool *pool,
			       u64 *used, u64 *used_visible);
int xe_ttm_vram_handle_addr_fault(struct xe_device *xe, u64 addr, bool permanent);
int xe_ttm_vram_inject_fault(struct xe_device *xe);
int xe_ttm_vram_get_retired_pages(struct xe_device *xe, struct drm_ras_retired_pages *list);

static inline struct xe_ttm_vram_mgr_resource *
to_xe_ttm_vram_mgr_resource(struct ttm_resource *res)
{
	return container_of(res, struct xe_ttm_vram_mgr_resource, base);
}

static inline struct xe_ttm_vram_mgr *
to_xe_ttm_vram_mgr(struct ttm_resource_manager *man)
{
	return container_of(man, struct xe_ttm_vram_mgr, manager);
}

/**
 * xe_ttm_vram_mgr_block_offset - VRAM region relative offset of a block
 * @zone: Zone @block was allocated from
 * @block: The buddy block
 *
 * The buddy allocator of a zone works with offsets from the start of the
 * zone, so a &gpu_buddy_block alone does not say where its memory is in the
 * region. The caller has to pass the zone the block was allocated from,
 * which is the @zone of the &xe_ttm_vram_mgr_resource owning the block.
 *
 * Use this instead of gpu_buddy_block_offset() wherever an offset in the
 * VRAM region, i.e. a DPA relative to the region base, is needed.
 *
 * Return: Offset of @block relative to the start of the VRAM region.
 */
static inline u64
xe_ttm_vram_mgr_block_offset(const struct xe_ttm_vram_mgr_zone *zone,
			     const struct gpu_buddy_block *block)
{
	return zone->offset + gpu_buddy_block_offset(block);
}

/**
 * xe_ttm_vram_mgr_block_size - Size of a buddy block
 * @zone: Zone @block was allocated from
 * @block: The buddy block
 *
 * Wrapper around gpu_buddy_block_size() taking the zone @block was
 * allocated from, see xe_ttm_vram_mgr_block_offset().
 *
 * Return: Size of @block in bytes.
 */
static inline u64
xe_ttm_vram_mgr_block_size(struct xe_ttm_vram_mgr_zone *zone,
			   struct gpu_buddy_block *block)
{
	return gpu_buddy_block_size(&zone->mm, block);
}

#endif
