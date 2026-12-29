// SPDX-License-Identifier: GPL-2.0 AND MIT
/*
 * Copyright © 2026 Google LLC
 */

#include <kunit/test.h>
#include <linux/seq_file.h>
#include <linux/vmalloc.h>

#define TEST_NUM_CHUNKS 3
#define SENTINEL_VALUE 0xaa
#define GUARD_VALUE 0xff

static void action_vfree(void *ptr)
{
	vfree(ptr);
}

static void *test_vzalloc(struct kunit *test, size_t size)
{
	void *ptr = vzalloc(size);

	KUNIT_ASSERT_NOT_NULL(test, ptr);
	KUNIT_ASSERT_EQ(test, 0, kunit_add_action_or_reset(test, action_vfree, ptr));
	return ptr;
}

static struct xe_guc_log_snapshot *
alloc_test_snapshot(struct kunit *test, int num_chunks)
{
	struct xe_guc_log_snapshot *snapshot;
	int i;

	snapshot = kunit_kzalloc(test, sizeof(*snapshot), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, snapshot);

	snapshot->num_chunks = num_chunks;
	snapshot->size = (size_t)num_chunks * GUC_LOG_CHUNK_SIZE;
	snapshot->copy = kunit_kcalloc(test, num_chunks, sizeof(*snapshot->copy),
				       GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, snapshot->copy);

	/* use vzalloc() to place guard page after every chunk */
	for (i = 0; i < num_chunks; i++)
		snapshot->copy[i] = test_vzalloc(test, GUC_LOG_CHUNK_SIZE);

	return snapshot;
}

static void snapshot_write(struct xe_guc_log_snapshot *snapshot, size_t offset,
			   u8 value)
{
	u32 chunk_id = offset / GUC_LOG_CHUNK_SIZE;
	u8 *chunk = snapshot->copy[chunk_id];

	chunk[offset % GUC_LOG_CHUNK_SIZE] = value;
}

struct add_crash_dump_param {
	const char *name;
	size_t offset;
	size_t buf_size;
	ssize_t sentinel_offset;
	bool guard_region;
};

/* tests xe_guc_log_add_crash_dump buffer access safety */
static void test_add_crash_dump(struct kunit *test)
{
	size_t guc_lfd_hdr_size = offsetof(struct guc_lfd_data, data);
	const struct add_crash_dump_param *param = test->param_value;
	struct xe_guc_log_snapshot *snapshot;
	struct guc_lic_save config = {};
	struct seq_file seq = {};
	struct drm_printer p;
	int ret;

	snapshot = alloc_test_snapshot(test, TEST_NUM_CHUNKS);

	if (param->guard_region) {
		if (param->offset > 0)
			snapshot_write(snapshot, param->offset - 1, GUARD_VALUE);
		if (param->offset + param->buf_size < snapshot->size)
			snapshot_write(snapshot, param->offset + param->buf_size,
				       GUARD_VALUE);
	}

	if (param->sentinel_offset >= 0) {
		snapshot_write(snapshot, param->offset + param->sentinel_offset,
			       SENTINEL_VALUE);
	}

	/* setup fake crash dump region */
	config.entry[GUC_LOG_TYPE_CRASH_DUMP].offset = param->offset;
	config.entry[GUC_LOG_TYPE_CRASH_DUMP].buf_size = param->buf_size;

	seq.size = guc_lfd_hdr_size + param->buf_size + 1;
	seq.buf = test_vzalloc(test, seq.size);
	p = drm_seq_file_printer(&seq);

	ret = xe_guc_log_add_crash_dump(&p, snapshot, &config);
	KUNIT_EXPECT_FALSE(test, seq_has_overflowed(&seq));

	if (param->sentinel_offset < 0) {
		/* empty crash dump should not print anything. */
		KUNIT_ASSERT_EQ(test, 0, ret);
		KUNIT_ASSERT_EQ(test, 0, seq.count);
	} else {
		const struct guc_lfd_data *lfd = (const struct guc_lfd_data *)seq.buf;

		/* checks for crash dump buffer underrun/overrun, header
		 * validity, and sentinel value placement.
		 */
		KUNIT_EXPECT_EQ(test, guc_lfd_hdr_size, ret);
		KUNIT_EXPECT_EQ(test, guc_lfd_hdr_size + param->buf_size, seq.count);
		KUNIT_EXPECT_EQ(test, GUC_LFD_DATA_HEADER_MAGIC,
				FIELD_GET(GUC_LFD_DATA_HEADER_MASK_MAGIC, lfd->header));
		KUNIT_EXPECT_EQ(test, GUC_LFD_TYPE_FW_CRASH_DUMP,
				FIELD_GET(GUC_LFD_DATA_HEADER_MASK_TYPE, lfd->header));
		KUNIT_EXPECT_EQ(test, DIV_ROUND_UP(param->buf_size, sizeof(u32)),
				lfd->data_count);
		KUNIT_EXPECT_EQ(test, SENTINEL_VALUE,
				(u8)seq.buf[guc_lfd_hdr_size + param->sentinel_offset]);
	}
}

static const struct add_crash_dump_param add_crash_dump_params[] = {
	{
		.name = "zero_size",
		.offset = 0,
		.buf_size = 0,
		.sentinel_offset = -1,
	},
	{
		.name = "single_chunk_all_zero",
		.offset = SZ_4K,
		.buf_size = SZ_4K,
		.sentinel_offset = -1,
		.guard_region = true,
	},
	{
		.name = "single_chunk_nonzero",
		.offset = SZ_4K,
		.buf_size = SZ_4K,
		.sentinel_offset = 12,
	},
	{
		.name = "span_two_chunks_all_zero",
		.offset = GUC_LOG_CHUNK_SIZE - SZ_4K,
		.buf_size = 2 * SZ_4K,
		.sentinel_offset = -1,
		.guard_region = true,
	},
	{
		.name = "span_two_chunks_nonzero_in_first",
		.offset = GUC_LOG_CHUNK_SIZE - SZ_4K,
		.buf_size = 2 * SZ_4K,
		.sentinel_offset = 0,
	},
	{
		.name = "span_two_chunks_nonzero_in_second",
		.offset = GUC_LOG_CHUNK_SIZE - SZ_4K,
		.buf_size = 2 * SZ_4K,
		.sentinel_offset = SZ_4K,
	},
	{
		.name = "span_three_chunks_nonzero_last_byte",
		.offset = GUC_LOG_CHUNK_SIZE - 64,
		.buf_size = GUC_LOG_CHUNK_SIZE + 128,
		.sentinel_offset = GUC_LOG_CHUNK_SIZE + 127,
	},
	{
		.name = "end_at_snapshot_size_all_zero",
		.offset = GUC_LOG_CHUNK_SIZE,
		.buf_size = 2 * GUC_LOG_CHUNK_SIZE,
		.sentinel_offset = -1,
		.guard_region = true,
	},
	{
		.name = "end_at_snapshot_size_nonzero",
		.offset = GUC_LOG_CHUNK_SIZE,
		.buf_size = 2 * GUC_LOG_CHUNK_SIZE,
		.sentinel_offset = 2 * GUC_LOG_CHUNK_SIZE - 1,
	},
};

KUNIT_ARRAY_PARAM_DESC(add_crash_dump, add_crash_dump_params, name);

static struct kunit_case xe_guc_log_test_cases[] = {
	KUNIT_CASE_PARAM(test_add_crash_dump, add_crash_dump_gen_params),
	{},
};

static struct kunit_suite xe_guc_log_suite = {
	.name = "xe_guc_log",
	.test_cases = xe_guc_log_test_cases,
};

kunit_test_suites(&xe_guc_log_suite);
