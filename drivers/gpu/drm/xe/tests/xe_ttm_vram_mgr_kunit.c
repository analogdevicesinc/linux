// SPDX-License-Identifier: GPL-2.0 AND MIT
/*
 * Copyright © 2026 Intel Corporation
 */

#include <kunit/test.h>

#include "xe_vram_types.h"

/*
 * A region of size bytes with a kernel zone of kernel_size bytes carved out
 * of its bottom: zones[1] is [0, kernel_size), zones[0] is [kernel_size, size).
 */
static struct xe_vram_region *split_region(struct kunit *test, u64 kernel_size, u64 size)
{
	struct xe_vram_region *vram;

	vram = kunit_kzalloc(test, sizeof(*vram), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, vram);
	vram->usable_size = size;

	xe_ttm_vram_mgr_setup_zones(&vram->ttm, size);
	KUNIT_ASSERT_PTR_EQ(test, xe_ttm_vram_mgr_add_zone(&vram->ttm, kernel_size, false),
			    &vram->ttm.zones[1]);

	return vram;
}

static void add_zone(struct kunit *test)
{
	struct xe_vram_region *vram = split_region(test, SZ_128M, SZ_1G);
	struct xe_ttm_vram_mgr *mgr = &vram->ttm;

	KUNIT_EXPECT_EQ(test, mgr->num_zones, 2u);
	KUNIT_EXPECT_EQ(test, mgr->zones[0].offset, (u64)SZ_128M);
	KUNIT_EXPECT_EQ(test, mgr->zones[0].size, (u64)(SZ_1G - SZ_128M));
	KUNIT_EXPECT_EQ(test, mgr->zones[1].offset, 0ull);
	KUNIT_EXPECT_EQ(test, mgr->zones[1].size, (u64)SZ_128M);

	/* All zones are in use */
	KUNIT_EXPECT_NULL(test, xe_ttm_vram_mgr_add_zone(mgr, SZ_2M, false));
}

static void add_zone_top(struct kunit *test)
{
	struct xe_vram_region *vram;
	struct xe_ttm_vram_mgr *mgr;

	vram = kunit_kzalloc(test, sizeof(*vram), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, vram);
	mgr = &vram->ttm;

	/* zones[0] keeps starting at 0 */
	xe_ttm_vram_mgr_setup_zones(mgr, SZ_1G);
	KUNIT_ASSERT_PTR_EQ(test, xe_ttm_vram_mgr_add_zone(mgr, SZ_128M, true),
			    &mgr->zones[1]);
	KUNIT_EXPECT_EQ(test, mgr->num_zones, 2u);
	KUNIT_EXPECT_EQ(test, mgr->zones[0].offset, 0ull);
	KUNIT_EXPECT_EQ(test, mgr->zones[0].size, (u64)(SZ_1G - SZ_128M));
	KUNIT_EXPECT_EQ(test, mgr->zones[1].offset, (u64)(SZ_1G - SZ_128M));
	KUNIT_EXPECT_EQ(test, mgr->zones[1].size, (u64)SZ_128M);

	/* The aligned zone offset extends the new zone up to an unaligned end */
	xe_ttm_vram_mgr_setup_zones(mgr, SZ_1G - SZ_1M);
	KUNIT_ASSERT_PTR_EQ(test, xe_ttm_vram_mgr_add_zone(mgr, SZ_128M, true),
			    &mgr->zones[1]);
	KUNIT_EXPECT_EQ(test, mgr->zones[0].offset, 0ull);
	KUNIT_EXPECT_EQ(test, mgr->zones[0].size, (u64)(SZ_1G - SZ_128M - SZ_2M));
	KUNIT_EXPECT_EQ(test, mgr->zones[1].offset, (u64)(SZ_1G - SZ_128M - SZ_2M));
	KUNIT_EXPECT_EQ(test, mgr->zones[1].size, (u64)(SZ_128M + SZ_1M));

	/* zones[0] can't be left empty by the alignment */
	xe_ttm_vram_mgr_setup_zones(mgr, SZ_128M + SZ_1M);
	KUNIT_EXPECT_NULL(test, xe_ttm_vram_mgr_add_zone(mgr, SZ_128M, true));
	KUNIT_EXPECT_EQ(test, mgr->num_zones, 1u);
	KUNIT_EXPECT_EQ(test, mgr->zones[0].size, (u64)(SZ_128M + SZ_1M));
}

static void add_zone_invalid(struct kunit *test)
{
	struct xe_vram_region *vram;
	struct xe_ttm_vram_mgr *mgr;

	vram = kunit_kzalloc(test, sizeof(*vram), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, vram);
	mgr = &vram->ttm;

	/* A manager without zones, e.g. of the device aggregate */
	KUNIT_EXPECT_NULL(test, xe_ttm_vram_mgr_add_zone(mgr, SZ_2M, false));

	xe_ttm_vram_mgr_setup_zones(mgr, SZ_64M);
	KUNIT_EXPECT_NULL(test, xe_ttm_vram_mgr_add_zone(mgr, 0, false));
	KUNIT_EXPECT_NULL(test, xe_ttm_vram_mgr_add_zone(mgr, SZ_1M, false));
	KUNIT_EXPECT_NULL(test, xe_ttm_vram_mgr_add_zone(mgr, SZ_64M, false));
	KUNIT_EXPECT_EQ(test, mgr->num_zones, 1u);
	KUNIT_EXPECT_EQ(test, mgr->zones[0].offset, 0ull);
	KUNIT_EXPECT_EQ(test, mgr->zones[0].size, (u64)SZ_64M);
}

static void select_zone(struct kunit *test)
{
	struct xe_ttm_vram_mgr *mgr = &split_region(test, SZ_128M, SZ_1G)->ttm;
	struct xe_ttm_vram_mgr_zone *zone;
	bool exact = false;

	/* The ranges a pool places in cover a whole zone */
	zone = xe_ttm_vram_mgr_select_zone(mgr, 0, SZ_128M, &exact);
	KUNIT_EXPECT_PTR_EQ(test, zone, &mgr->zones[1]);
	KUNIT_EXPECT_TRUE(test, exact);

	zone = xe_ttm_vram_mgr_select_zone(mgr, SZ_128M, SZ_1G, &exact);
	KUNIT_EXPECT_PTR_EQ(test, zone, &mgr->zones[0]);
	KUNIT_EXPECT_TRUE(test, exact);

	/* A smaller range still works, but needs a range allocation */
	zone = xe_ttm_vram_mgr_select_zone(mgr, SZ_256M, SZ_512M, &exact);
	KUNIT_EXPECT_PTR_EQ(test, zone, &mgr->zones[0]);
	KUNIT_EXPECT_FALSE(test, exact);

	/* A range can never cross a zone boundary */
	zone = xe_ttm_vram_mgr_select_zone(mgr, 0, SZ_256M, &exact);
	KUNIT_EXPECT_NULL(test, zone);
	zone = xe_ttm_vram_mgr_select_zone(mgr, 0, SZ_2G, &exact);
	KUNIT_EXPECT_NULL(test, zone);
}

static void addr_to_zone(struct kunit *test)
{
	struct xe_ttm_vram_mgr *mgr = &split_region(test, SZ_128M, SZ_1G)->ttm;

	KUNIT_EXPECT_PTR_EQ(test, xe_ttm_vram_mgr_addr_to_zone(mgr, 0), &mgr->zones[1]);
	KUNIT_EXPECT_PTR_EQ(test, xe_ttm_vram_mgr_addr_to_zone(mgr, SZ_128M - PAGE_SIZE),
			    &mgr->zones[1]);
	KUNIT_EXPECT_PTR_EQ(test, xe_ttm_vram_mgr_addr_to_zone(mgr, SZ_128M), &mgr->zones[0]);
	KUNIT_EXPECT_PTR_EQ(test, xe_ttm_vram_mgr_addr_to_zone(mgr, SZ_1G - PAGE_SIZE),
			    &mgr->zones[0]);
	KUNIT_EXPECT_NULL(test, xe_ttm_vram_mgr_addr_to_zone(mgr, SZ_1G));
}

KUNIT_DEFINE_ACTION_WRAPPER(mutex_destroy_action, mutex_destroy, struct mutex *);
KUNIT_DEFINE_ACTION_WRAPPER(buddy_fini_action, gpu_buddy_fini, struct gpu_buddy *);

/*
 * Initialize the lock and the buddy allocators of a region set up by
 * split_region(), with only the bottom visible_size bytes CPU visible.
 */
static void init_zones(struct kunit *test, struct xe_ttm_vram_mgr *mgr, u64 visible_size)
{
	unsigned int i;

	mutex_init(&mgr->lock);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, mutex_destroy_action,
							&mgr->lock), 0);
	mgr->manager.size = mgr->zones[0].offset + mgr->zones[0].size;
	mgr->visible_size = visible_size;
	mgr->visible_avail = visible_size;
	for (i = 0; i < mgr->num_zones; ++i) {
		KUNIT_ASSERT_EQ(test, gpu_buddy_init(&mgr->zones[i].mm,
						     mgr->zones[i].size,
						     PAGE_SIZE), 0);
		KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, buddy_fini_action,
								&mgr->zones[i].mm), 0);
		gpu_buddy_driver_set_lock(&mgr->zones[i].mm, &mgr->lock);
	}
}

static void pool_usage(struct kunit *test)
{
	struct xe_vram_region *vram = split_region(test, SZ_128M, SZ_1G);
	struct xe_ttm_vram_mgr *mgr = &vram->ttm;
	struct xe_vram_pool general = {
		.region = vram,
		.zone = &mgr->zones[0],
		.type = XE_VRAM_POOL_GENERAL,
	};
	struct xe_vram_pool kernel = {
		.region = vram,
		.zone = &mgr->zones[1],
		.type = XE_VRAM_POOL_KERNEL,
	};
	LIST_HEAD(kernel_blocks);
	LIST_HEAD(general_blocks);
	u64 kernel_visible = 0;
	u64 general_visible = 0;
	u64 used, used_visible;
	u64 size, visible_size;
	int err;

	/* Only the bottom 256M are CPU visible */
	init_zones(test, mgr, SZ_256M);

	xe_ttm_vram_get_pool_sizes(&general, &size, &visible_size);
	KUNIT_EXPECT_EQ(test, size, (u64)(SZ_1G - SZ_128M));
	KUNIT_EXPECT_EQ(test, visible_size, (u64)(SZ_256M - SZ_128M));
	xe_ttm_vram_get_pool_sizes(&kernel, &size, &visible_size);
	KUNIT_EXPECT_EQ(test, size, (u64)SZ_128M);
	KUNIT_EXPECT_EQ(test, visible_size, (u64)SZ_128M);

	mutex_lock(&mgr->lock);
	err = xe_ttm_vram_buddy_alloc(mgr, kernel.zone, 0, SZ_128M, SZ_8M,
				      PAGE_SIZE, &kernel_blocks,
				      GPU_BUDDY_RANGE_ALLOCATION, NULL,
				      &kernel_visible);
	KUNIT_EXPECT_EQ(test, err, 0);
	/* Crosses the end of the CPU visible range */
	err = xe_ttm_vram_buddy_alloc(mgr, general.zone, SZ_256M - SZ_4M,
				      SZ_256M + SZ_4M, SZ_8M, PAGE_SIZE,
				      &general_blocks,
				      GPU_BUDDY_RANGE_ALLOCATION, NULL,
				      &general_visible);
	KUNIT_EXPECT_EQ(test, err, 0);
	mutex_unlock(&mgr->lock);

	KUNIT_EXPECT_EQ(test, kernel_visible, (u64)SZ_8M);
	KUNIT_EXPECT_EQ(test, general_visible, (u64)SZ_4M);
	KUNIT_EXPECT_EQ(test, mgr->visible_avail, (u64)(SZ_256M - SZ_8M - SZ_4M));

	/* Each pool only counts the VRAM allocated from its own zone */
	xe_ttm_vram_get_pool_used(&general, &used, &used_visible);
	KUNIT_EXPECT_EQ(test, used, (u64)SZ_8M);
	KUNIT_EXPECT_EQ(test, used_visible, (u64)SZ_4M);
	xe_ttm_vram_get_pool_used(&kernel, &used, &used_visible);
	KUNIT_EXPECT_EQ(test, used, (u64)SZ_8M);
	KUNIT_EXPECT_EQ(test, used_visible, (u64)SZ_8M);
	KUNIT_EXPECT_EQ(test, xe_ttm_vram_get_pool_avail(&kernel),
			(u64)(SZ_128M - SZ_8M));

	mutex_lock(&mgr->lock);
	xe_ttm_vram_buddy_free(mgr, kernel.zone, &kernel_blocks, kernel_visible);
	xe_ttm_vram_buddy_free(mgr, general.zone, &general_blocks, general_visible);
	mutex_unlock(&mgr->lock);

	xe_ttm_vram_get_pool_used(&general, &used, &used_visible);
	KUNIT_EXPECT_EQ(test, used, 0ull);
	KUNIT_EXPECT_EQ(test, used_visible, 0ull);
	KUNIT_EXPECT_EQ(test, mgr->visible_avail, (u64)SZ_256M);
}

struct place_case {
	u64 start, end;
	bool intersects, compatible;
};

/*
 * Allocate size bytes of the general zone of a region set up by
 * split_region() and init_zones() at offset start, and check how
 * intersects() and compatible() see the resource for each place.
 */
static void check_places(struct kunit *test, struct xe_ttm_vram_mgr *mgr,
			 u64 start, u64 size, const struct place_case *cases,
			 unsigned int count)
{
	struct xe_ttm_vram_mgr_resource *vres;
	unsigned int i;
	int err;

	vres = kunit_kzalloc(test, sizeof(*vres), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, vres);
	INIT_LIST_HEAD(&vres->blocks);
	vres->zone = &mgr->zones[0];

	mutex_lock(&mgr->lock);
	err = xe_ttm_vram_buddy_alloc(mgr, vres->zone, start, start + size, size,
				      PAGE_SIZE, &vres->blocks,
				      GPU_BUDDY_RANGE_ALLOCATION, NULL,
				      &vres->used_visible_size);
	mutex_unlock(&mgr->lock);
	KUNIT_ASSERT_EQ(test, err, 0);

	for (i = 0; i < count; i++) {
		struct ttm_place place = {
			.fpfn = cases[i].start >> PAGE_SHIFT,
			.lpfn = cases[i].end >> PAGE_SHIFT,
		};

		KUNIT_EXPECT_EQ_MSG(test,
				    xe_ttm_vram_mgr_intersects(&mgr->manager, &vres->base,
							       &place, size),
				    cases[i].intersects,
				    "resource 0x%llx, place [0x%llx, 0x%llx)",
				    start, cases[i].start, cases[i].end);
		KUNIT_EXPECT_EQ_MSG(test,
				    xe_ttm_vram_mgr_compatible(&mgr->manager, &vres->base,
							       &place, size),
				    cases[i].compatible,
				    "resource 0x%llx, place [0x%llx, 0x%llx)",
				    start, cases[i].start, cases[i].end);
	}

	mutex_lock(&mgr->lock);
	xe_ttm_vram_buddy_free(mgr, vres->zone, &vres->blocks, vres->used_visible_size);
	mutex_unlock(&mgr->lock);
}

static void intersects_compatible(struct kunit *test)
{
	/* 8M of the general zone, above the CPU visible range */
	static const struct place_case above_visible[] = {
		/* Anywhere */
		{ 0, 0, true, true },
		/* A zero end means no upper limit */
		{ SZ_256M, 0, true, true },
		{ SZ_512M + SZ_256M, 0, false, false },
		/* The kernel zone */
		{ 0, SZ_128M, false, false },
		/* The whole general zone */
		{ SZ_128M, SZ_1G, true, true },
		/* The CPU visible range, also limited to the general zone */
		{ 0, SZ_256M, false, false },
		{ SZ_128M, SZ_256M, false, false },
		/* Parts of the general zone */
		{ SZ_512M - SZ_4M, SZ_512M + SZ_4M, true, false },
		{ SZ_512M - SZ_4M, SZ_512M + SZ_16M, true, true },
		{ SZ_512M + SZ_256M, SZ_1G, false, false },
	};
	/* 8M of the general zone, across the end of the CPU visible range */
	static const struct place_case across_visible[] = {
		{ 0, 0, true, true },
		{ SZ_256M, 0, true, false },
		{ SZ_128M, SZ_1G, true, true },
		{ 0, SZ_256M, true, false },
		{ SZ_128M, SZ_256M, true, false },
		{ SZ_512M, SZ_1G, false, false },
	};
	struct xe_vram_region *vram = split_region(test, SZ_128M, SZ_1G);
	struct xe_ttm_vram_mgr *mgr = &vram->ttm;

	init_zones(test, mgr, SZ_256M);

	check_places(test, mgr, SZ_512M, SZ_8M, above_visible, ARRAY_SIZE(above_visible));
	check_places(test, mgr, SZ_256M - SZ_4M, SZ_8M, across_visible,
		     ARRAY_SIZE(across_visible));
}

static struct kunit_case xe_ttm_vram_mgr_tests[] = {
	KUNIT_CASE(add_zone),
	KUNIT_CASE(add_zone_top),
	KUNIT_CASE(add_zone_invalid),
	KUNIT_CASE(select_zone),
	KUNIT_CASE(addr_to_zone),
	KUNIT_CASE(pool_usage),
	KUNIT_CASE(intersects_compatible),
	{}
};

static struct kunit_suite xe_ttm_vram_mgr_test_suite = {
	.name = "xe_ttm_vram_mgr",
	.test_cases = xe_ttm_vram_mgr_tests,
};

kunit_test_suite(xe_ttm_vram_mgr_test_suite);
