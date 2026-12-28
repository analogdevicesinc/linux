// SPDX-License-Identifier: GPL-2.0 AND MIT
/*
 * Copyright © 2026 Intel Corporation
 */

#include <kunit/test.h>

#include "tests/xe_kunit_helpers.h"
#include "tests/xe_pci_test.h"

static int xe_vram_test_init(struct kunit *test)
{
	/* test->priv is restored to this pointer when the test ends */
	static struct xe_pci_fake_data fake = {
		.platform = XE_BATTLEMAGE,
		.graphics_verx100 = 2001,
	};

	test->priv = &fake;
	xe_kunit_helper_xe_device_test_init(test);

	return 0;
}

static struct xe_vram_pool *tile_pool(struct kunit *test, struct xe_device *xe)
{
	struct xe_vram_region *vram = xe_vram_region_alloc_tile(xe, 0);
	struct xe_vram_pool *pool;

	KUNIT_ASSERT_NOT_NULL(test, vram);
	vram->usable_size = SZ_64M;
	vram->io_size = SZ_64M;
	xe_ttm_vram_mgr_setup_zones(&vram->ttm, SZ_64M);
	pool = xe_vram_region_alloc_general_pool(vram);
	KUNIT_ASSERT_NOT_NULL(test, pool);

	return pool;
}

static void general_pool(struct kunit *test)
{
	struct xe_device *xe = test->priv;
	struct xe_vram_pool *general = tile_pool(test, xe);

	KUNIT_EXPECT_EQ(test, general->type, XE_VRAM_POOL_GENERAL);
	KUNIT_EXPECT_PTR_EQ(test, general->zone, &general->region->ttm.zones[0]);
	KUNIT_EXPECT_EQ(test, xe_vram_pool_usable_size(general), (resource_size_t)SZ_64M);
}

static void kernel_pool_defaults_to_general(struct kunit *test)
{
	struct xe_device *xe = test->priv;
	struct xe_vram_pool *general = tile_pool(test, xe);
	struct xe_tile *tile = &xe->tiles[0];

	tile->mem.vram = general;
	tile->mem.kernel_vram = NULL;

	KUNIT_ASSERT_EQ(test, xe_vram_tile_alloc_kernel(tile), 0);
	KUNIT_EXPECT_PTR_EQ(test, tile->mem.kernel_vram, tile->mem.vram);
}

static void pool_create(struct kunit *test)
{
	struct xe_device *xe = test->priv;
	struct xe_vram_pool *general = tile_pool(test, xe);
	struct xe_vram_region *vram = general->region;
	struct xe_vram_pool *kernel;

	KUNIT_EXPECT_NULL(test, xe_vram_pool_create(vram, XE_VRAM_POOL_KERNEL, 0));
	KUNIT_EXPECT_NULL(test, xe_vram_pool_create(vram, XE_VRAM_POOL_KERNEL, SZ_1M));
	KUNIT_EXPECT_NULL(test, xe_vram_pool_create(vram, XE_VRAM_POOL_KERNEL, SZ_64M));
	KUNIT_EXPECT_EQ(test, vram->ttm.num_zones, 1u);

	kernel = xe_vram_pool_create(vram, XE_VRAM_POOL_KERNEL, SZ_8M);
	KUNIT_ASSERT_NOT_NULL(test, kernel);
	KUNIT_EXPECT_EQ(test, kernel->type, XE_VRAM_POOL_KERNEL);
	KUNIT_EXPECT_PTR_EQ(test, kernel->zone, &vram->ttm.zones[1]);
	KUNIT_EXPECT_EQ(test, kernel->zone->offset, (u64)(SZ_64M - SZ_8M));
	KUNIT_EXPECT_EQ(test, kernel->zone->size, (u64)SZ_8M);

	/* Without small BAR, the general pool keeps zone 0 starting at 0 */
	KUNIT_EXPECT_PTR_EQ(test, general->zone, &vram->ttm.zones[0]);
	KUNIT_EXPECT_EQ(test, general->zone->offset, 0ull);
	KUNIT_EXPECT_EQ(test, general->zone->size, (u64)(SZ_64M - SZ_8M));

	/* Both pools use the same region, manager and placement */
	KUNIT_EXPECT_PTR_EQ(test, kernel->region, vram);
	KUNIT_EXPECT_PTR_EQ(test, general->region, vram);
	KUNIT_EXPECT_EQ(test, vram->placement, (u32)XE_PL_VRAM0);

	KUNIT_EXPECT_EQ(test, xe_vram_pool_usable_size(kernel), (resource_size_t)SZ_8M);
	KUNIT_EXPECT_EQ(test, xe_vram_pool_usable_size(general),
			(resource_size_t)(SZ_64M - SZ_8M));
}

static void pool_create_invalid(struct kunit *test)
{
	struct xe_device *xe = test->priv;
	struct xe_vram_pool *general = tile_pool(test, xe);
	struct xe_vram_region *vram = general->region;

	/* The general pool always exists */
	KUNIT_EXPECT_NULL(test, xe_vram_pool_create(vram, XE_VRAM_POOL_GENERAL, SZ_8M));
	/* Unknown type */
	KUNIT_EXPECT_NULL(test, xe_vram_pool_create(vram, (enum xe_vram_pool_type)2,
						    SZ_8M));
	KUNIT_EXPECT_EQ(test, vram->ttm.num_zones, 1u);
}

static void pool_create_small_bar(struct kunit *test)
{
	struct xe_device *xe = test->priv;
	struct xe_vram_pool *general = tile_pool(test, xe);
	struct xe_vram_region *vram = general->region;
	struct xe_vram_pool *pool;

	vram->io_size = SZ_16M;

	/* A new pool has to leave CPU visible VRAM to the general pool */
	KUNIT_EXPECT_NULL(test, xe_vram_pool_create(vram, XE_VRAM_POOL_KERNEL, SZ_16M));
	KUNIT_EXPECT_EQ(test, vram->ttm.num_zones, 1u);

	/* On small BAR, the new pool is carved out of the CPU visible bottom */
	pool = xe_vram_pool_create(vram, XE_VRAM_POOL_KERNEL, SZ_8M);
	KUNIT_ASSERT_NOT_NULL(test, pool);
	KUNIT_EXPECT_EQ(test, pool->zone->offset, 0ull);
	KUNIT_EXPECT_EQ(test, general->zone->offset, (u64)SZ_8M);
}

static void pool_limit(struct kunit *test)
{
	struct xe_device *xe = test->priv;
	struct xe_vram_pool *general = tile_pool(test, xe);
	struct xe_vram_region *vram = general->region;
	unsigned int i;

	for (i = 1; i < XE_TTM_VRAM_MGR_MAX_ZONES; i++)
		KUNIT_ASSERT_NOT_NULL(test,
				      xe_vram_pool_create(vram, XE_VRAM_POOL_KERNEL, SZ_2M));

	KUNIT_EXPECT_EQ(test, vram->ttm.num_zones, XE_TTM_VRAM_MGR_MAX_ZONES);
	KUNIT_EXPECT_NULL(test, xe_vram_pool_create(vram, XE_VRAM_POOL_KERNEL, SZ_2M));
}

static void pool_place(struct kunit *test)
{
	struct xe_device *xe = test->priv;
	struct xe_vram_pool *general = tile_pool(test, xe);
	struct xe_vram_region *vram = general->region;
	struct xe_vram_pool *kernel;
	struct ttm_place place = {};

	/* A pool spanning the whole region only sets the memory type */
	xe_vram_pool_place(general, &place);
	KUNIT_EXPECT_EQ(test, place.mem_type, (u32)XE_PL_VRAM0);
	KUNIT_EXPECT_EQ(test, place.fpfn, 0u);
	KUNIT_EXPECT_EQ(test, place.lpfn, 0u);

	/* On small BAR, so the new pool is at the bottom, below the general one */
	vram->io_size = SZ_16M;
	kernel = xe_vram_pool_create(vram, XE_VRAM_POOL_KERNEL, SZ_8M);
	KUNIT_ASSERT_NOT_NULL(test, kernel);

	place = (struct ttm_place) {};
	xe_vram_pool_place(kernel, &place);
	KUNIT_EXPECT_EQ(test, place.fpfn, 0u);
	KUNIT_EXPECT_EQ(test, place.lpfn, SZ_8M >> PAGE_SHIFT);

	place = (struct ttm_place) {};
	xe_vram_pool_place(general, &place);
	KUNIT_EXPECT_EQ(test, place.fpfn, SZ_8M >> PAGE_SHIFT);
	KUNIT_EXPECT_EQ(test, place.lpfn, SZ_64M >> PAGE_SHIFT);

	/* A range set by the caller, e.g. the CPU visible one, is clamped, never widened */
	place = (struct ttm_place) { .lpfn = SZ_4M >> PAGE_SHIFT };
	xe_vram_pool_place(kernel, &place);
	KUNIT_EXPECT_EQ(test, place.fpfn, 0u);
	KUNIT_EXPECT_EQ(test, place.lpfn, SZ_4M >> PAGE_SHIFT);

	place = (struct ttm_place) { .lpfn = SZ_32M >> PAGE_SHIFT };
	xe_vram_pool_place(general, &place);
	KUNIT_EXPECT_EQ(test, place.fpfn, SZ_8M >> PAGE_SHIFT);
	KUNIT_EXPECT_EQ(test, place.lpfn, SZ_32M >> PAGE_SHIFT);
}

static struct kunit_case xe_vram_tests[] = {
	KUNIT_CASE(general_pool),
	KUNIT_CASE(kernel_pool_defaults_to_general),
	KUNIT_CASE(pool_create),
	KUNIT_CASE(pool_create_invalid),
	KUNIT_CASE(pool_create_small_bar),
	KUNIT_CASE(pool_limit),
	KUNIT_CASE(pool_place),
	{}
};

static struct kunit_suite xe_vram_test_suite = {
	.name = "xe_vram",
	.test_cases = xe_vram_tests,
	.init = xe_vram_test_init,
};

kunit_test_suite(xe_vram_test_suite);
