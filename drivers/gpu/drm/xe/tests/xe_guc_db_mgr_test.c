// SPDX-License-Identifier: GPL-2.0 AND MIT
/*
 * Copyright © 2023 Intel Corporation
 */

#include <kunit/test.h>

#include "xe_device.h"
#include "xe_kunit_helpers.h"
#include "xe_pci_test.h"

/* Small usable and shareable pools that don't overlap. */
#define DBM_TEST_DISJOINT_POOL_SIZE	8
/* Usable and shareable pools that overlap only in the middle of the doorbells range. */
#define DBM_TEST_OVERLAP_POOL_SIZE	((GUC_NUM_DOORBELLS / 4) * 3)

static int guc_dbm_test_init_mode(struct kunit *test, enum xe_sriov_mode mode)
{
	struct xe_pci_fake_data *fake;
	struct xe_guc_db_mgr *dbm;

	fake = kunit_kzalloc(test, sizeof(*fake), GFP_KERNEL);
	if (!fake)
		return -ENOMEM;

	*fake = (struct xe_pci_fake_data) {
		.sriov_mode = mode,
		.platform = XE_TIGERLAKE, /* some random platform */
		.subplatform = XE_SUBPLATFORM_NONE,
	};
	test->priv = fake;

	xe_kunit_helper_xe_device_test_init(test);
	dbm = &xe_root_mmio_gt(test->priv)->uc.guc.dbm;

	mutex_init(dbm_mutex(dbm));
	test->priv = dbm;
	return 0;
}

static int guc_dbm_test_init(struct kunit *test)
{
	return guc_dbm_test_init_mode(test, XE_SRIOV_MODE_NONE);
}

static int guc_dbm_pf_test_init(struct kunit *test)
{
	/* The shareable pool can only be used by the PF. */
	if (!IS_ENABLED(CONFIG_PCI_IOV))
		kunit_skip(test, "requires CONFIG_PCI_IOV");

	return guc_dbm_test_init_mode(test, XE_SRIOV_MODE_PF);
}

static unsigned int test_dbm_used_total(struct xe_guc_db_mgr *dbm)
{
	lockdep_assert_held(dbm_mutex(dbm));

	return bitmap_weight(dbm->bitmap, dbm_total(dbm));
}

/* There is no allocator for usable doorbells yet, simulate PF use of them. */
static int test_dbm_reserve_usable_locked(struct xe_guc_db_mgr *dbm, unsigned int count)
{
	int id;

	lockdep_assert_held(dbm_mutex(dbm));

	if (!dbm->usable)
		return -ENODATA;

	id = bitmap_find_next_zero_area(dbm->bitmap, dbm->usable, 0, count, 0);
	if (id >= dbm->usable)
		return -ENOSPC;

	bitmap_set(dbm->bitmap, id, count);

	return id;
}

static int test_dbm_reserve_usable(struct xe_guc_db_mgr *dbm, unsigned int count)
{
	guard(mutex)(dbm_mutex(dbm));

	return test_dbm_reserve_usable_locked(dbm, count);
}

static int test_dbm_release_usable_locked(struct xe_guc_db_mgr *dbm, unsigned int id,
					  unsigned int count)
{
	return dbm_release_chunk_in_range_locked(dbm, id, count, 0, dbm->usable);
}

static int test_dbm_release_usable(struct xe_guc_db_mgr *dbm, unsigned int id,
				   unsigned int count)
{
	guard(mutex)(dbm_mutex(dbm));

	return test_dbm_release_usable_locked(dbm, id, count);
}

static int test_dbm_release_shareable_locked(struct xe_guc_db_mgr *dbm, unsigned int id,
					     unsigned int count)
{
	return dbm_release_chunk_in_range_locked(dbm, id, count,
						 dbm_shareable_start(dbm), dbm_total(dbm));
}

static void test_init_out_of_range(struct kunit *test)
{
	struct xe_guc_db_mgr *dbm = test->priv;

	KUNIT_EXPECT_EQ(test, dbm_init(dbm, GUC_NUM_DOORBELLS + 1, 0), -ERANGE);
	KUNIT_EXPECT_EQ(test, dbm_init(dbm, 0, GUC_NUM_DOORBELLS + 1), -ERANGE);
	KUNIT_EXPECT_NULL(test, dbm->bitmap);
}

static void test_empty(struct kunit *test)
{
	struct xe_guc_db_mgr *dbm = test->priv;

	KUNIT_ASSERT_EQ(test, dbm_init(dbm, 0, 0), 0);
	KUNIT_ASSERT_EQ(test, dbm_total(dbm), 0);

	scoped_guard(mutex, dbm_mutex(dbm))
		KUNIT_EXPECT_EQ(test, test_dbm_reserve_usable_locked(dbm, 1), -ENODATA);

	KUNIT_EXPECT_EQ(test, xe_guc_db_mgr_reserve_shareable(dbm, 1, 0), -ENODATA);
}

static void test_default(struct kunit *test)
{
	struct xe_guc_db_mgr *dbm = test->priv;

	KUNIT_ASSERT_EQ(test, dbm_init(dbm, GUC_NUM_DOORBELLS, 0), 0);
	KUNIT_EXPECT_EQ(test, dbm->usable, GUC_NUM_DOORBELLS);
	KUNIT_EXPECT_EQ(test, xe_guc_db_mgr_max_shareable(dbm), 0);
	KUNIT_EXPECT_EQ(test, dbm_total(dbm), GUC_NUM_DOORBELLS);
}

static void test_init_shared(struct kunit *test)
{
	struct xe_guc_db_mgr *dbm = test->priv;

	KUNIT_ASSERT_TRUE(test, IS_SRIOV_PF(dbm_to_xe(dbm)));
	KUNIT_ASSERT_EQ(test, xe_guc_db_mgr_init_shared(dbm), 0);
	KUNIT_EXPECT_EQ(test, dbm->usable, GUC_NUM_DOORBELLS);
	KUNIT_EXPECT_EQ(test, xe_guc_db_mgr_max_shareable(dbm), GUC_NUM_DOORBELLS);
	KUNIT_EXPECT_EQ(test, dbm_total(dbm), GUC_NUM_DOORBELLS);
}

static const unsigned int guc_dbm_params[] = {
	GUC_NUM_DOORBELLS / 64,
	GUC_NUM_DOORBELLS / 32,
	GUC_NUM_DOORBELLS / 8,
	GUC_NUM_DOORBELLS,
};

static void uint_param_get_desc(const unsigned int *p, char *desc)
{
	snprintf(desc, KUNIT_PARAM_DESC_SIZE, "%u", *p);
}

KUNIT_ARRAY_PARAM(guc_dbm, guc_dbm_params, uint_param_get_desc);

static void test_size(struct kunit *test)
{
	const unsigned int *p = test->param_value;
	struct xe_guc_db_mgr *dbm = test->priv;
	unsigned int n;
	int id;

	KUNIT_ASSERT_EQ(test, dbm_init(dbm, *p, 0), 0);
	KUNIT_ASSERT_EQ(test, dbm_total(dbm), *p);

	guard(mutex)(dbm_mutex(dbm));

	for (n = 0; n < *p; n++) {
		id = test_dbm_reserve_usable_locked(dbm, 1);
		KUNIT_EXPECT_GE(test, id, 0);
		if (id < 0)
			break;
		KUNIT_EXPECT_LT(test, id, dbm_total(dbm));
	}
	if (n == *p)
		KUNIT_EXPECT_EQ(test, test_dbm_reserve_usable_locked(dbm, 1), -ENOSPC);

	if (n)
		KUNIT_EXPECT_EQ(test, test_dbm_release_usable_locked(dbm, 0, n), 0);
}

static void test_reuse(struct kunit *test)
{
	const unsigned int *p = test->param_value;
	struct xe_guc_db_mgr *dbm = test->priv;
	unsigned int n;
	int id;

	KUNIT_ASSERT_EQ(test, dbm_init(dbm, *p, 0), 0);

	guard(mutex)(dbm_mutex(dbm));

	for (n = 0; n < *p; n++) {
		id = test_dbm_reserve_usable_locked(dbm, 1);
		KUNIT_EXPECT_EQ(test, id, n);
		if (id < 0)
			break;
	}
	if (n < *p) {
		if (n)
			dbm_release_chunk_locked(dbm, 0, n);
		return;
	}
	KUNIT_EXPECT_EQ(test, test_dbm_reserve_usable_locked(dbm, 1), -ENOSPC);

	for (n = 0; n < *p; n++) {
		KUNIT_EXPECT_EQ(test, test_dbm_release_usable_locked(dbm, n, 1), 0);
		id = test_dbm_reserve_usable_locked(dbm, 1);
		KUNIT_EXPECT_EQ(test, id, n);
		if (id < 0) {
			if (n)
				dbm_release_chunk_locked(dbm, 0, n);
			if (n + 1 < *p)
				dbm_release_chunk_locked(dbm, n + 1, *p - n - 1);
			return;
		}
	}
	KUNIT_EXPECT_EQ(test, test_dbm_reserve_usable_locked(dbm, 1), -ENOSPC);

	KUNIT_EXPECT_EQ(test, test_dbm_release_usable_locked(dbm, 0, *p), 0);
}

static void test_range_overlap(struct kunit *test)
{
	const unsigned int *p = test->param_value;
	struct xe_guc_db_mgr *dbm = test->priv;
	int id1, id2, id3;
	unsigned int n;

	KUNIT_ASSERT_EQ(test, dbm_init(dbm, GUC_NUM_DOORBELLS, 0), 0);
	KUNIT_ASSERT_LE(test, *p, dbm_total(dbm));

	KUNIT_ASSERT_GE(test, id1 = test_dbm_reserve_usable(dbm, *p), 0);
	for (n = 0; n < dbm_total(dbm) - *p; n++) {
		KUNIT_ASSERT_GE(test, id2 = test_dbm_reserve_usable(dbm, 1), 0);
		KUNIT_ASSERT_NE(test, id2, id1);
		KUNIT_ASSERT_NE_MSG(test, id2 < id1, id2 > id1 + *p - 1,
				    "id1=%d id2=%d", id1, id2);
	}
	KUNIT_ASSERT_LT(test, test_dbm_reserve_usable(dbm, 1), 0);
	KUNIT_ASSERT_EQ(test, test_dbm_release_usable(dbm, 0, dbm_total(dbm)), 0);

	if (*p >= 1) {
		KUNIT_ASSERT_GE(test, id1 = test_dbm_reserve_usable(dbm, 1), 0);
		KUNIT_ASSERT_GE(test, id2 = test_dbm_reserve_usable(dbm, *p - 1), 0);
		KUNIT_ASSERT_NE(test, id2, id1);
		KUNIT_ASSERT_NE_MSG(test, id1 < id2, id1 > id2 + *p - 2,
				    "id1=%d id2=%d", id1, id2);
		for (n = 0; n < dbm_total(dbm) - *p; n++) {
			KUNIT_ASSERT_GE(test, id3 = test_dbm_reserve_usable(dbm, 1), 0);
			KUNIT_ASSERT_NE(test, id3, id1);
			KUNIT_ASSERT_NE(test, id3, id2);
			KUNIT_ASSERT_NE_MSG(test, id3 < id2, id3 > id2 + *p - 2,
					    "id3=%d id2=%d", id3, id2);
		}
		KUNIT_ASSERT_LT(test, test_dbm_reserve_usable(dbm, 1), 0);
		KUNIT_ASSERT_EQ(test, test_dbm_release_usable(dbm, 0, dbm_total(dbm)), 0);
	}
}

static void test_range_compact(struct kunit *test)
{
	const unsigned int *p = test->param_value;
	struct xe_guc_db_mgr *dbm = test->priv;
	unsigned int n;

	KUNIT_ASSERT_EQ(test, dbm_init(dbm, GUC_NUM_DOORBELLS, 0), 0);
	KUNIT_ASSERT_NE(test, *p, 0);
	KUNIT_ASSERT_LE(test, *p, dbm_total(dbm));
	if (dbm_total(dbm) % *p)
		kunit_skip(test, "must be divisible");

	KUNIT_ASSERT_GE(test, test_dbm_reserve_usable(dbm, *p), 0);
	for (n = 1; n < dbm_total(dbm) / *p; n++)
		KUNIT_ASSERT_GE(test, test_dbm_reserve_usable(dbm, *p), 0);
	KUNIT_ASSERT_LT(test, test_dbm_reserve_usable(dbm, 1), 0);
	KUNIT_ASSERT_EQ(test, test_dbm_release_usable(dbm, 0, dbm_total(dbm)), 0);
}

static void test_range_spare(struct kunit *test)
{
	const unsigned int *p = test->param_value;
	struct xe_guc_db_mgr *dbm = test->priv;
	unsigned int total;
	int id;

	KUNIT_ASSERT_EQ(test, dbm_init(dbm, GUC_NUM_DOORBELLS, GUC_NUM_DOORBELLS), 0);
	total = dbm_total(dbm);
	KUNIT_ASSERT_LE(test, *p, total);

	KUNIT_ASSERT_EQ(test, xe_guc_db_mgr_reserve_shareable(dbm, *p, total), -EDQUOT);
	KUNIT_ASSERT_EQ(test, xe_guc_db_mgr_reserve_shareable(dbm, *p, total - *p + 1), -EDQUOT);
	KUNIT_ASSERT_EQ(test, id = xe_guc_db_mgr_reserve_shareable(dbm, *p, total - *p),
			total - *p);
	KUNIT_ASSERT_LT(test, xe_guc_db_mgr_reserve_shareable(dbm, 1, total - *p), 0);
	KUNIT_ASSERT_EQ(test, xe_guc_db_mgr_release_shareable(dbm, id, *p), 0);
}

static void test_limits(struct kunit *test)
{
	struct xe_guc_db_mgr *dbm = test->priv;
	const unsigned int usable = 10;
	const unsigned int shareable = 20;

	KUNIT_ASSERT_EQ(test, dbm_init(dbm, usable, shareable), 0);

	KUNIT_EXPECT_EQ(test, dbm->usable, usable);
	KUNIT_EXPECT_EQ(test, xe_guc_db_mgr_max_shareable(dbm), shareable);
	KUNIT_EXPECT_EQ(test, dbm_total(dbm), usable + shareable);
	KUNIT_EXPECT_EQ(test, dbm_shareable_start(dbm), usable);
}

static void test_overlap(struct kunit *test)
{
	struct xe_guc_db_mgr *dbm = test->priv;

	KUNIT_ASSERT_EQ(test, dbm_init(dbm, GUC_NUM_DOORBELLS, GUC_NUM_DOORBELLS), 0);

	KUNIT_EXPECT_EQ(test, dbm->usable, GUC_NUM_DOORBELLS);
	KUNIT_EXPECT_EQ(test, xe_guc_db_mgr_max_shareable(dbm), GUC_NUM_DOORBELLS);
	KUNIT_EXPECT_EQ(test, dbm_total(dbm), GUC_NUM_DOORBELLS);
	KUNIT_EXPECT_EQ(test, dbm_shareable_start(dbm), 0);
}

static void test_overlap_alloc(struct kunit *test)
{
	struct xe_guc_db_mgr *dbm = test->priv;
	const unsigned int usable_count = 2;
	const unsigned int shareable_count = 3;
	int usable_id, shareable_id;
	unsigned int total;

	KUNIT_ASSERT_EQ(test, dbm_init(dbm, GUC_NUM_DOORBELLS, GUC_NUM_DOORBELLS), 0);

	guard(mutex)(dbm_mutex(dbm));
	total = dbm_total(dbm);

	usable_id = test_dbm_reserve_usable_locked(dbm, usable_count);
	KUNIT_EXPECT_EQ(test, usable_id, 0);
	if (usable_id < 0)
		return;

	shareable_id = dbm_reserve_chunk_shareable_locked(dbm, shareable_count, 0);
	KUNIT_EXPECT_EQ(test, shareable_id, total - shareable_count);
	if (shareable_id < 0) {
		dbm_release_chunk_locked(dbm, usable_id, usable_count);
		return;
	}

	KUNIT_EXPECT_EQ(test, test_dbm_used_total(dbm), usable_count + shareable_count);
	KUNIT_EXPECT_EQ(test, dbm_used_usable(dbm), usable_count + shareable_count);
	KUNIT_EXPECT_EQ(test, dbm_used_shareable(dbm), usable_count + shareable_count);

	KUNIT_EXPECT_EQ(test,
			test_dbm_release_usable_locked(dbm, usable_id, usable_count), 0);
	KUNIT_EXPECT_EQ(test,
			test_dbm_release_shareable_locked(dbm, shareable_id,
							  shareable_count), 0);
	KUNIT_EXPECT_EQ(test, test_dbm_used_total(dbm), 0);
}

static void test_overlap_release(struct kunit *test)
{
	struct xe_guc_db_mgr *dbm = test->priv;
	const unsigned int count = 4;
	unsigned int total;
	int id;

	KUNIT_ASSERT_EQ(test, dbm_init(dbm, GUC_NUM_DOORBELLS, GUC_NUM_DOORBELLS), 0);

	guard(mutex)(dbm_mutex(dbm));
	total = dbm_total(dbm);

	id = test_dbm_reserve_usable_locked(dbm, count);
	KUNIT_EXPECT_EQ(test, id, 0);
	if (id < 0)
		return;

	KUNIT_EXPECT_EQ(test, test_dbm_release_shareable_locked(dbm, id, count), 0);
	KUNIT_EXPECT_EQ(test, test_dbm_used_total(dbm), 0);

	id = dbm_reserve_chunk_shareable_locked(dbm, count, 0);
	KUNIT_EXPECT_EQ(test, id, total - count);
	if (id < 0)
		return;

	KUNIT_EXPECT_EQ(test, test_dbm_release_usable_locked(dbm, id, count), 0);
	KUNIT_EXPECT_EQ(test, test_dbm_used_total(dbm), 0);

	KUNIT_EXPECT_EQ(test, test_dbm_release_usable_locked(dbm, 0, 0), -EINVAL);
	KUNIT_EXPECT_EQ(test, test_dbm_release_shareable_locked(dbm, 0, 0), -EINVAL);
}

static void test_overlap_partial_init(struct kunit *test)
{
	struct xe_guc_db_mgr *dbm = test->priv;
	const unsigned int pools_size = DBM_TEST_OVERLAP_POOL_SIZE;
	unsigned int shareable_start;
	int usable_id, shareable_id;
	unsigned int rest;

	KUNIT_ASSERT_EQ(test, dbm_init(dbm, pools_size, pools_size), 0);

	guard(mutex)(dbm_mutex(dbm));

	shareable_start = dbm_shareable_start(dbm);
	rest = dbm_total(dbm) - pools_size;

	KUNIT_EXPECT_EQ(test, dbm_total(dbm), GUC_NUM_DOORBELLS);
	KUNIT_EXPECT_EQ(test, dbm->usable, pools_size);
	KUNIT_EXPECT_EQ(test, xe_guc_db_mgr_max_shareable(dbm), pools_size);
	KUNIT_EXPECT_EQ(test, shareable_start, GUC_NUM_DOORBELLS - pools_size);

	usable_id = test_dbm_reserve_usable_locked(dbm, pools_size);
	KUNIT_EXPECT_EQ(test, usable_id, 0);
	if (usable_id < 0)
		return;

	shareable_id = dbm_reserve_chunk_shareable_locked(dbm, rest, 0);
	KUNIT_EXPECT_EQ(test, shareable_id, pools_size);
	if (shareable_id < 0) {
		dbm_release_chunk_locked(dbm, usable_id, pools_size);
		return;
	}

	KUNIT_EXPECT_EQ(test, test_dbm_used_total(dbm), GUC_NUM_DOORBELLS);
	KUNIT_EXPECT_EQ(test, dbm_used_usable(dbm), pools_size);
	KUNIT_EXPECT_EQ(test, dbm_used_shareable(dbm), pools_size);

	KUNIT_EXPECT_EQ(test,
			test_dbm_release_usable_locked(dbm, usable_id, pools_size), 0);
	KUNIT_EXPECT_EQ(test,
			test_dbm_release_shareable_locked(dbm, shareable_id, rest), 0);
	KUNIT_EXPECT_EQ(test, test_dbm_used_total(dbm), 0);
}

static void test_overlap_partial_shared_range_blocking(struct kunit *test)
{
	struct xe_guc_db_mgr *dbm = test->priv;
	const unsigned int pools_size = DBM_TEST_OVERLAP_POOL_SIZE;
	int usable_id, shareable_range_id, shareable_overlap_id;
	unsigned int shareable_start;
	unsigned int nonoverlap_size;
	unsigned int overlap_size;
	unsigned int total;

	KUNIT_ASSERT_EQ(test, dbm_init(dbm, pools_size, pools_size), 0);

	guard(mutex)(dbm_mutex(dbm));

	total = dbm_total(dbm);
	shareable_start = dbm_shareable_start(dbm);
	nonoverlap_size = total - pools_size;
	overlap_size = pools_size - shareable_start;

	KUNIT_EXPECT_GT(test, nonoverlap_size, 0);
	KUNIT_EXPECT_GT(test, overlap_size, 0);

	shareable_range_id = dbm_reserve_chunk_shareable_locked(dbm, nonoverlap_size, 0);
	KUNIT_EXPECT_EQ(test, shareable_range_id, pools_size);
	if (shareable_range_id < 0)
		return;

	usable_id = test_dbm_reserve_usable_locked(dbm, pools_size);
	KUNIT_EXPECT_EQ(test, usable_id, 0);
	if (usable_id < 0) {
		dbm_release_chunk_locked(dbm, shareable_range_id, nonoverlap_size);
		return;
	}

	KUNIT_EXPECT_EQ(test, dbm_reserve_chunk_shareable_locked(dbm, 1, 0), -ENOSPC);

	KUNIT_EXPECT_EQ(test, test_dbm_release_usable_locked(dbm, usable_id, pools_size), 0);

	shareable_overlap_id = dbm_reserve_chunk_shareable_locked(dbm, overlap_size, 0);
	KUNIT_EXPECT_EQ(test, shareable_overlap_id, shareable_start);
	if (shareable_overlap_id < 0) {
		dbm_release_chunk_locked(dbm, shareable_range_id, nonoverlap_size);
		return;
	}

	usable_id = test_dbm_reserve_usable_locked(dbm, shareable_start);
	KUNIT_EXPECT_EQ(test, usable_id, 0);
	if (usable_id < 0) {
		dbm_release_chunk_locked(dbm, shareable_overlap_id, overlap_size);
		dbm_release_chunk_locked(dbm, shareable_range_id, nonoverlap_size);
		return;
	}
	KUNIT_EXPECT_EQ(test, test_dbm_reserve_usable_locked(dbm, 1), -ENOSPC);

	KUNIT_EXPECT_EQ(test,
			test_dbm_release_usable_locked(dbm, usable_id, shareable_start),
			0);
	KUNIT_EXPECT_EQ(test,
			test_dbm_release_shareable_locked(dbm, shareable_overlap_id,
							  overlap_size),
			0);
	KUNIT_EXPECT_EQ(test,
			test_dbm_release_shareable_locked(dbm, shareable_range_id,
							  nonoverlap_size),
			0);
	KUNIT_EXPECT_EQ(test, test_dbm_used_total(dbm), 0);
}

static void test_used_usable(struct kunit *test)
{
	struct xe_guc_db_mgr *dbm = test->priv;
	const unsigned int count = 2;
	int id;

	KUNIT_ASSERT_EQ(test, dbm_init(dbm, DBM_TEST_DISJOINT_POOL_SIZE, 0), 0);

	guard(mutex)(dbm_mutex(dbm));

	KUNIT_EXPECT_EQ(test, dbm_used_usable(dbm), 0);
	KUNIT_EXPECT_EQ(test, dbm_used_shareable(dbm), 0);

	id = test_dbm_reserve_usable_locked(dbm, count);
	KUNIT_EXPECT_GE(test, id, 0);
	if (id < 0)
		return;

	KUNIT_EXPECT_EQ(test, dbm_used_usable(dbm), count);
	KUNIT_EXPECT_EQ(test, dbm_used_shareable(dbm), 0);
	KUNIT_EXPECT_EQ(test, test_dbm_used_total(dbm), count);

	dbm_release_chunk_locked(dbm, id, count);
	KUNIT_EXPECT_EQ(test, test_dbm_used_total(dbm), 0);
}

static void test_used_shareable(struct kunit *test)
{
	struct xe_guc_db_mgr *dbm = test->priv;
	const unsigned int count = 3;
	unsigned int shareable_start;
	int id;

	KUNIT_ASSERT_EQ(test,
			dbm_init(dbm, DBM_TEST_DISJOINT_POOL_SIZE, DBM_TEST_DISJOINT_POOL_SIZE), 0);

	guard(mutex)(dbm_mutex(dbm));
	shareable_start = dbm_shareable_start(dbm);

	KUNIT_EXPECT_EQ(test, dbm_used_usable(dbm), 0);
	KUNIT_EXPECT_EQ(test, dbm_used_shareable(dbm), 0);

	id = dbm_reserve_chunk_shareable_locked(dbm, count, 0);
	KUNIT_EXPECT_EQ(test, id, shareable_start);
	if (id < 0)
		return;

	KUNIT_EXPECT_EQ(test, dbm_used_usable(dbm), 0);
	KUNIT_EXPECT_EQ(test, dbm_used_shareable(dbm), count);
	KUNIT_EXPECT_EQ(test, test_dbm_used_total(dbm), count);

	dbm_release_chunk_locked(dbm, id, count);
	KUNIT_EXPECT_EQ(test, test_dbm_used_total(dbm), 0);
}

static void test_used_mixed(struct kunit *test)
{
	struct xe_guc_db_mgr *dbm = test->priv;
	const unsigned int usable_count = 2;
	const unsigned int shareable_count = 3;
	unsigned int shareable_start;
	int usable_id, shareable_id;

	KUNIT_ASSERT_EQ(test,
			dbm_init(dbm, DBM_TEST_DISJOINT_POOL_SIZE, DBM_TEST_DISJOINT_POOL_SIZE), 0);

	guard(mutex)(dbm_mutex(dbm));
	shareable_start = dbm_shareable_start(dbm);

	usable_id = test_dbm_reserve_usable_locked(dbm, usable_count);
	KUNIT_EXPECT_EQ(test, usable_id, 0);
	if (usable_id < 0)
		return;

	shareable_id = dbm_reserve_chunk_shareable_locked(dbm, shareable_count, 0);
	KUNIT_EXPECT_EQ(test, shareable_id, shareable_start);
	if (shareable_id < 0) {
		dbm_release_chunk_locked(dbm, usable_id, usable_count);
		return;
	}

	KUNIT_EXPECT_EQ(test, dbm_used_usable(dbm), usable_count);
	KUNIT_EXPECT_EQ(test, dbm_used_shareable(dbm), shareable_count);
	KUNIT_EXPECT_EQ(test, test_dbm_used_total(dbm), usable_count + shareable_count);

	KUNIT_EXPECT_EQ(test,
			test_dbm_release_usable_locked(dbm, usable_id, usable_count), 0);
	KUNIT_EXPECT_EQ(test,
			test_dbm_release_shareable_locked(dbm, shareable_id,
							  shareable_count), 0);
	KUNIT_EXPECT_EQ(test, test_dbm_used_total(dbm), 0);
}

static void test_release_usable_range(struct kunit *test)
{
	struct xe_guc_db_mgr *dbm = test->priv;
	const unsigned int count = 4;
	int id;

	KUNIT_ASSERT_EQ(test, dbm_init(dbm, DBM_TEST_DISJOINT_POOL_SIZE, 0), 0);

	guard(mutex)(dbm_mutex(dbm));

	id = test_dbm_reserve_usable_locked(dbm, count);
	KUNIT_EXPECT_EQ(test, id, 0);
	if (id < 0)
		return;

	KUNIT_EXPECT_EQ(test,
			test_dbm_release_usable_locked(dbm, count,
						       DBM_TEST_DISJOINT_POOL_SIZE - count + 1),
			-ERANGE);
	KUNIT_EXPECT_EQ(test, dbm_used_usable(dbm), count);

	KUNIT_EXPECT_EQ(test, test_dbm_release_usable_locked(dbm, 0, 0), -EINVAL);
	KUNIT_EXPECT_EQ(test, dbm_used_usable(dbm), count);

	KUNIT_EXPECT_EQ(test, test_dbm_release_usable_locked(dbm, id, count), 0);
	KUNIT_EXPECT_EQ(test, dbm_used_usable(dbm), 0);
}

static void test_release_shareable_range(struct kunit *test)
{
	struct xe_guc_db_mgr *dbm = test->priv;
	const unsigned int count = 4;
	unsigned int shareable_start;
	int id;

	KUNIT_ASSERT_EQ(test,
			dbm_init(dbm, DBM_TEST_DISJOINT_POOL_SIZE, DBM_TEST_DISJOINT_POOL_SIZE), 0);

	guard(mutex)(dbm_mutex(dbm));

	shareable_start = dbm_shareable_start(dbm);
	id = dbm_reserve_chunk_shareable_locked(dbm, count, 0);
	KUNIT_EXPECT_EQ(test, id, shareable_start);
	if (id < 0)
		return;

	KUNIT_EXPECT_EQ(test,
			test_dbm_release_shareable_locked(dbm, shareable_start - 1, count),
			-ERANGE);
	KUNIT_EXPECT_EQ(test, dbm_used_shareable(dbm), count);

	KUNIT_EXPECT_EQ(test,
			test_dbm_release_shareable_locked(dbm, shareable_start, 0),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, dbm_used_shareable(dbm), count);

	KUNIT_EXPECT_EQ(test, test_dbm_release_shareable_locked(dbm, id, count), 0);
	KUNIT_EXPECT_EQ(test, dbm_used_shareable(dbm), 0);
}

static void test_split_boundaries(struct kunit *test)
{
	struct xe_guc_db_mgr *dbm = test->priv;
	const unsigned int pool_size = DBM_TEST_DISJOINT_POOL_SIZE;
	unsigned int shareable_start;
	int usable_id, shareable_id;

	KUNIT_ASSERT_EQ(test, dbm_init(dbm, pool_size, pool_size), 0);

	guard(mutex)(dbm_mutex(dbm));

	shareable_start = dbm_shareable_start(dbm);

	usable_id = test_dbm_reserve_usable_locked(dbm, pool_size);
	KUNIT_EXPECT_EQ(test, usable_id, 0);
	if (usable_id < 0)
		return;
	KUNIT_EXPECT_EQ(test, test_dbm_reserve_usable_locked(dbm, 1), -ENOSPC);

	shareable_id = dbm_reserve_chunk_shareable_locked(dbm, pool_size, 0);
	KUNIT_EXPECT_EQ(test, shareable_id, shareable_start);
	if (shareable_id < 0) {
		dbm_release_chunk_locked(dbm, usable_id, pool_size);
		return;
	}
	KUNIT_EXPECT_EQ(test, dbm_reserve_chunk_shareable_locked(dbm, 1, 0), -ENOSPC);

	KUNIT_EXPECT_EQ(test, dbm_used_usable(dbm), pool_size);
	KUNIT_EXPECT_EQ(test, dbm_used_shareable(dbm), pool_size);

	dbm_release_chunk_locked(dbm, usable_id, pool_size);
	dbm_release_chunk_locked(dbm, shareable_id, pool_size);
	KUNIT_EXPECT_EQ(test, test_dbm_used_total(dbm), 0);
}

static void test_shareable_quota(struct kunit *test)
{
	struct xe_guc_db_mgr *dbm = test->priv;
	const unsigned int overlap = 10;
	const unsigned int tail = 10;
	const unsigned int usable = GUC_NUM_DOORBELLS - tail;
	const unsigned int shareable = overlap + tail;
	const unsigned int spare = overlap + 1;
	int usable_id, tail_id;

	KUNIT_ASSERT_EQ(test, dbm_init(dbm, usable, shareable), 0);

	guard(mutex)(dbm_mutex(dbm));

	/* spare is larger than the overlap, but the VF-exclusive tail is not limited by it */
	usable_id = test_dbm_reserve_usable_locked(dbm, usable - spare);
	KUNIT_EXPECT_GE(test, usable_id, 0);
	if (usable_id < 0)
		return;

	tail_id = dbm_reserve_chunk_shareable_locked(dbm, tail, spare);
	KUNIT_EXPECT_EQ(test, tail_id, usable);
	if (tail_id < 0) {
		dbm_release_chunk_locked(dbm, usable_id, usable - spare);
		return;
	}

	KUNIT_EXPECT_EQ(test,
			dbm_reserve_chunk_shareable_locked(dbm, 1, spare), -EDQUOT);

	dbm_release_chunk_locked(dbm, usable_id, usable - spare);
	dbm_release_chunk_locked(dbm, tail_id, tail);
	KUNIT_EXPECT_EQ(test, test_dbm_used_total(dbm), 0);
}

static void test_shareable_spare(struct kunit *test)
{
	struct xe_guc_db_mgr *dbm = test->priv;
	const unsigned int pools_size = DBM_TEST_OVERLAP_POOL_SIZE;
	unsigned int shareable_start;
	unsigned int overlap_size;
	unsigned int shared_tail;
	int id_tail, id_overlap, id_extra;

	KUNIT_ASSERT_EQ(test, dbm_init(dbm, pools_size, pools_size), 0);

	guard(mutex)(dbm_mutex(dbm));
	shareable_start = dbm_shareable_start(dbm);
	overlap_size = dbm->usable - shareable_start;
	shared_tail = dbm_total(dbm) - dbm->usable;

	KUNIT_EXPECT_GT(test, overlap_size, 0);
	KUNIT_EXPECT_GT(test, shared_tail, 0);

	id_tail = dbm_reserve_chunk_shareable_locked(dbm, shared_tail, 1);
	KUNIT_EXPECT_EQ(test, id_tail, dbm->usable);
	if (id_tail < 0)
		return;
	KUNIT_EXPECT_EQ(test, dbm_used_shareable(dbm), shared_tail);

	id_overlap = dbm_reserve_chunk_shareable_locked(dbm, overlap_size - 1, 1);
	KUNIT_EXPECT_EQ(test, id_overlap, shareable_start + 1);
	if (id_overlap < 0) {
		dbm_release_chunk_locked(dbm, id_tail, shared_tail);
		return;
	}
	KUNIT_EXPECT_EQ(test, dbm_used_shareable(dbm), dbm->shareable - 1);

	id_extra = dbm_reserve_chunk_shareable_locked(dbm, 1, 1);
	KUNIT_EXPECT_EQ(test, id_extra, shareable_start);
	if (id_extra < 0) {
		dbm_release_chunk_locked(dbm, id_tail, shared_tail);
		dbm_release_chunk_locked(dbm, id_overlap, overlap_size - 1);
		return;
	}
	KUNIT_EXPECT_EQ(test, dbm_used_shareable(dbm), dbm->shareable);

	dbm_release_chunk_locked(dbm, id_tail, shared_tail);
	dbm_release_chunk_locked(dbm, id_overlap, overlap_size - 1);
	dbm_release_chunk_locked(dbm, id_extra, 1);
	KUNIT_EXPECT_EQ(test, dbm_used_shareable(dbm), 0);
}

static void test_shareable_spare_fragmented_tail(struct kunit *test)
{
	struct xe_guc_db_mgr *dbm = test->priv;
	const unsigned int overlap = 40;
	const unsigned int tail = 50;
	const unsigned int usable = GUC_NUM_DOORBELLS - tail;
	const unsigned int shareable = overlap + tail;
	const unsigned int stride = 5;
	const unsigned int count = overlap - 1;
	const unsigned int spare = 10;
	const unsigned int overlap_free = 30;
	const unsigned int tail_free = 20;
	unsigned int shareable_start;
	unsigned int i;

	KUNIT_ASSERT_EQ(test, dbm_init(dbm, usable, shareable), 0);

	guard(mutex)(dbm_mutex(dbm));
	shareable_start = dbm_shareable_start(dbm);
	KUNIT_EXPECT_EQ(test, dbm->usable - shareable_start, overlap);

	/*
	 * Fragmented tail cannot fit @count doorbells, so the request must fall
	 * back to the overlap, where it is limited by @spare.
	 */
	bitmap_fill(dbm->bitmap, dbm_total(dbm));
	bitmap_clear(dbm->bitmap, shareable_start + 1, count);
	for (i = dbm->usable; i < dbm_total(dbm); i++) {
		if ((i - dbm->usable) % stride)
			bitmap_clear(dbm->bitmap, i, 1);
	}

	KUNIT_EXPECT_EQ(test, dbm_reserve_chunk_shareable_locked(dbm, count, spare),
			-EDQUOT);

	bitmap_fill(dbm->bitmap, dbm_total(dbm));
	bitmap_clear(dbm->bitmap, shareable_start, overlap_free);
	bitmap_clear(dbm->bitmap, dbm_total(dbm) - tail_free, tail_free);
	KUNIT_EXPECT_EQ(test, dbm_reserve_chunk_shareable_locked(dbm, overlap_free, 1),
			-EDQUOT);

	bitmap_zero(dbm->bitmap, dbm_total(dbm));
}

static struct kunit_case guc_dbm_test_cases[] = {
	KUNIT_CASE(test_init_out_of_range),
	KUNIT_CASE(test_empty),
	KUNIT_CASE(test_default),
	KUNIT_CASE_PARAM(test_size, guc_dbm_gen_params),
	KUNIT_CASE_PARAM(test_reuse, guc_dbm_gen_params),
	KUNIT_CASE_PARAM(test_range_overlap, guc_dbm_gen_params),
	KUNIT_CASE_PARAM(test_range_compact, guc_dbm_gen_params),
	KUNIT_CASE(test_used_usable),
	KUNIT_CASE(test_release_usable_range),
	{}
};

static struct kunit_suite guc_dbm_suite = {
	.name = "guc_dbm",
	.test_cases = guc_dbm_test_cases,
	.init = guc_dbm_test_init,
};

static struct kunit_case guc_dbm_pf_test_cases[] = {
	KUNIT_CASE(test_init_shared),
	KUNIT_CASE_PARAM(test_range_spare, guc_dbm_gen_params),
	KUNIT_CASE(test_limits),
	KUNIT_CASE(test_overlap),
	KUNIT_CASE(test_overlap_alloc),
	KUNIT_CASE(test_overlap_release),
	KUNIT_CASE(test_overlap_partial_init),
	KUNIT_CASE(test_overlap_partial_shared_range_blocking),
	KUNIT_CASE(test_used_shareable),
	KUNIT_CASE(test_used_mixed),
	KUNIT_CASE(test_release_shareable_range),
	KUNIT_CASE(test_split_boundaries),
	KUNIT_CASE(test_shareable_quota),
	KUNIT_CASE(test_shareable_spare),
	KUNIT_CASE(test_shareable_spare_fragmented_tail),
	{}
};

static struct kunit_suite guc_dbm_pf_suite = {
	.name = "guc_dbm_pf",
	.test_cases = guc_dbm_pf_test_cases,
	.init = guc_dbm_pf_test_init,
};

kunit_test_suites(&guc_dbm_suite, &guc_dbm_pf_suite);
