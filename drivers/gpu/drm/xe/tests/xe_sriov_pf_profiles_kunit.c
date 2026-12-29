// SPDX-License-Identifier: GPL-2.0 AND MIT
/*
 * Copyright © 2026 Intel Corporation
 */

#include <kunit/test.h>

#include "xe_kunit_helpers.h"
#include "xe_pci_test.h"

#define TEST_DEVID		0xe211
#define TEST_OTHER_DEVID	0xe212
#define TEST_MAX_VFS		63
#define TEST_UNKNOWN_KEY	0xf0ffu

struct test_blob {
	unsigned int n;
	u32 dw[];
};

#define TEST_BLOB_MAX_DWORDS	(XE_SRIOV_PF_PROFILES_BLOB_MAX_SIZE / sizeof(u32) + 1)

KUNIT_DEFINE_ACTION_WRAPPER(kvfree_wrapper, kvfree, const void *);

static struct test_blob *new_blob(struct kunit *test)
{
	struct test_blob *b;

	/* more than 64 KiB, don't require physically contiguous memory */
	b = kvzalloc(struct_size(b, dw, TEST_BLOB_MAX_DWORDS), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, b);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, kvfree_wrapper, b), 0);
	return b;
}

static void put_klv(struct test_blob *b, u16 key, u16 len, const u32 *value)
{
	if (WARN_ON(b->n + GUC_KLV_LEN_MIN + len > TEST_BLOB_MAX_DWORDS))
		return;

	b->dw[b->n++] = PREP_GUC_KLV(key, len);
	memcpy(&b->dw[b->n], value, len * sizeof(u32));
	b->n += len;
}

static void put_u32(struct test_blob *b, u16 key, u32 value)
{
	put_klv(b, key, 1, &value);
}

static void put_u64(struct test_blob *b, u16 key, u64 value)
{
	u32 dw[] = { lower_32_bits(value), upper_32_bits(value) };

	put_klv(b, key, ARRAY_SIZE(dw), dw);
}

static void put_string(struct test_blob *b, u16 key, const char *str)
{
	u16 len = DIV_ROUND_UP(strlen(str) + 1, sizeof(u32));

	if (WARN_ON(b->n + GUC_KLV_LEN_MIN + len > TEST_BLOB_MAX_DWORDS))
		return;

	/* the blob could be reused, so clear the NUL terminator and padding */
	b->dw[b->n++] = PREP_GUC_KLV(key, len);
	memset(&b->dw[b->n], 0, len * sizeof(u32));
	memcpy(&b->dw[b->n], str, strlen(str));
	b->n += len;
}

static unsigned int begin_group(struct test_blob *b)
{
	/* on overflow, return the index that end_group() will ignore */
	if (WARN_ON(b->n + GUC_KLV_LEN_MIN > TEST_BLOB_MAX_DWORDS))
		return TEST_BLOB_MAX_DWORDS;

	return b->n++;
}

static void end_group(struct test_blob *b, unsigned int at, u16 key)
{
	if (at < TEST_BLOB_MAX_DWORDS)
		b->dw[at] = PREP_GUC_KLV(key, b->n - at - 1);
}

static void put_version(struct test_blob *b, u16 major, u16 minor)
{
	put_u32(b, XE_KLV_VGPU_BLOB_VERSION_KEY,
		FIELD_PREP(XE_KLV_VGPU_BLOB_VERSION_MAJOR, major) |
		FIELD_PREP(XE_KLV_VGPU_BLOB_VERSION_MINOR, minor));
}

struct test_profile {
	const char *name;
	const char *desc;
	const u32 *devids;
	unsigned int num_devids;
	u32 num_vfs;
	u32 pf_priority;
	u32 vf_priority;
	bool unknown_key;
	u16 dup_key;
	u16 dup_pf_key;
	u16 dup_vf_key;
	u16 skip_key;
	u16 skip_pf_key;
	u16 skip_vf_key;
	u16 zero_pf_key;
	u16 zero_vf_key;
};

static const u32 test_devids[] = { TEST_OTHER_DEVID, TEST_DEVID };
static const u32 test_other_devids[] = { TEST_OTHER_DEVID };

#define TEST_PROFILE(_name) ((struct test_profile) {		\
	.name = (_name),					\
	.desc = "Test profile",					\
	.devids = test_devids,					\
	.num_devids = ARRAY_SIZE(test_devids),			\
	.num_vfs = 4,						\
	.pf_priority = GUC_SCHED_PRIORITY_NORMAL,		\
	.vf_priority = GUC_SCHED_PRIORITY_LOW,			\
})

static void put_duplicate(struct test_blob *b, u16 key)
{
	unsigned int group;

	switch (key) {
	case XE_KLV_VGPU_NAME_ID_KEY:
	case XE_KLV_VGPU_DESCRIPTION_KEY:
		put_string(b, key, "VGPU_2");
		break;
	case XE_KLV_VGPU_DEVIDS_KEY:
		put_klv(b, key, ARRAY_SIZE(test_devids), test_devids);
		break;
	case XE_KLV_VGPU_PF_CONFIG_KEY:
	case XE_KLV_VGPU_VF_CONFIG_KEY:
		group = begin_group(b);
		end_group(b, group, key);
		break;
	case GUC_KLV_VF_CFG_GGTT_SIZE_KEY:
	case GUC_KLV_VF_CFG_LMEM_SIZE_KEY:
		put_u64(b, key, SZ_64M);
		break;
	default:
		put_u32(b, key, 1);
		break;
	}
}

static void put_config(struct test_blob *b, u16 key, u64 value, u16 skip_key, u16 zero_key)
{
	if (key == skip_key)
		return;
	if (key == zero_key)
		value = 0;

	if (key == GUC_KLV_VF_CFG_GGTT_SIZE_KEY || key == GUC_KLV_VF_CFG_LMEM_SIZE_KEY)
		put_u64(b, key, value);
	else
		put_u32(b, key, value);
}

static void put_pf_config(struct test_blob *b, const struct test_profile *tp, u16 key, u64 value)
{
	put_config(b, key, value, tp->skip_pf_key, tp->zero_pf_key);
}

static void put_vf_config(struct test_blob *b, const struct test_profile *tp, u16 key, u64 value)
{
	put_config(b, key, value, tp->skip_vf_key, tp->zero_vf_key);
}

static void put_profile(struct test_blob *b, const struct test_profile *tp)
{
	unsigned int profile, config;

	profile = begin_group(b);

	if (tp->name)
		put_string(b, XE_KLV_VGPU_NAME_ID_KEY, tp->name);
	if (tp->num_devids)
		put_klv(b, XE_KLV_VGPU_DEVIDS_KEY, tp->num_devids, tp->devids);
	if (tp->skip_key != XE_KLV_VGPU_NUM_VFS_KEY)
		put_u32(b, XE_KLV_VGPU_NUM_VFS_KEY, tp->num_vfs);
	if (tp->desc)
		put_string(b, XE_KLV_VGPU_DESCRIPTION_KEY, tp->desc);

	config = begin_group(b);
	put_pf_config(b, tp, GUC_KLV_VF_CFG_EXEC_QUANTUM_KEY, 10);
	put_pf_config(b, tp, GUC_KLV_VF_CFG_PREEMPT_TIMEOUT_KEY, 20000);
	put_pf_config(b, tp, GUC_KLV_VF_CFG_SCHED_PRIORITY_KEY, tp->pf_priority);
	if (tp->dup_pf_key)
		put_duplicate(b, tp->dup_pf_key);
	end_group(b, config, XE_KLV_VGPU_PF_CONFIG_KEY);

	config = begin_group(b);
	put_vf_config(b, tp, GUC_KLV_VF_CFG_EXEC_QUANTUM_KEY, 5);
	put_vf_config(b, tp, GUC_KLV_VF_CFG_PREEMPT_TIMEOUT_KEY, 10000);
	put_vf_config(b, tp, GUC_KLV_VF_CFG_SCHED_PRIORITY_KEY, tp->vf_priority);
	put_vf_config(b, tp, GUC_KLV_VF_CFG_GGTT_SIZE_KEY, SZ_64M);
	put_vf_config(b, tp, GUC_KLV_VF_CFG_LMEM_SIZE_KEY, SZ_1G);
	put_vf_config(b, tp, GUC_KLV_VF_CFG_NUM_CONTEXTS_KEY, 1024);
	put_vf_config(b, tp, GUC_KLV_VF_CFG_NUM_DOORBELLS_KEY, 16);
	if (tp->dup_vf_key)
		put_duplicate(b, tp->dup_vf_key);
	end_group(b, config, XE_KLV_VGPU_VF_CONFIG_KEY);

	if (tp->unknown_key)
		put_u32(b, TEST_UNKNOWN_KEY, 0);
	if (tp->dup_key)
		put_duplicate(b, tp->dup_key);

	end_group(b, profile, XE_KLV_VGPU_PROFILE_KEY);
}

static int import_blob(struct xe_device *xe, const struct test_blob *b)
{
	return xe_sriov_pf_profiles_import(xe, b->dw, b->n * sizeof(u32));
}

static int replace_blob(struct xe_device *xe, const struct test_blob *b)
{
	return xe_sriov_pf_profiles_replace(xe, b->dw, b->n * sizeof(u32));
}

static int import_one(struct kunit *test, const struct test_profile *tp)
{
	struct test_blob *b = new_blob(test);

	put_version(b, VGPU_BLOB_VERSION_MAJOR, VGPU_BLOB_VERSION_MINOR);
	put_profile(b, tp);
	return import_blob(test->priv, b);
}

static int replace_one(struct kunit *test, const struct test_profile *tp)
{
	struct test_blob *b = new_blob(test);

	put_version(b, VGPU_BLOB_VERSION_MAJOR, VGPU_BLOB_VERSION_MINOR);
	put_profile(b, tp);
	return replace_blob(test->priv, b);
}

static unsigned int num_profiles(struct xe_device *xe)
{
	guard(mutex)(xe_sriov_pf_master_mutex(xe));
	return pf_num_profiles(xe);
}

static const struct xe_vgpu_profile *test_find(struct xe_device *xe, const char *name)
{
	guard(mutex)(xe_sriov_pf_master_mutex(xe));
	return xe_sriov_pf_profiles_find_locked(xe, name);
}

static int pf_profiles_test_init(struct kunit *test)
{
	struct xe_pci_fake_data fake = {
		.sriov_mode = XE_SRIOV_MODE_PF,
		.platform = XE_BATTLEMAGE, /* any random DGFX platform with SR-IOV */
		.subplatform = XE_SUBPLATFORM_NONE,
		.graphics_verx100 = 2001,
	};
	struct xe_device *xe;

	test->priv = &fake;
	xe_kunit_helper_xe_device_test_init(test);

	xe = test->priv;
	KUNIT_ASSERT_TRUE(test, IS_SRIOV_PF(xe));
	KUNIT_ASSERT_TRUE(test, IS_DGFX(xe));

	xe->info.devid = TEST_DEVID;
	xe->sriov.pf.device_total_vfs = TEST_MAX_VFS;
	xe->sriov.pf.driver_max_vfs = TEST_MAX_VFS;
	KUNIT_ASSERT_EQ(test, xe_sriov_init(xe), 0);
	KUNIT_ASSERT_EQ(test, num_profiles(xe), 0);

	return 0;
}

static void import_valid(struct kunit *test)
{
	struct xe_device *xe = test->priv;
	const struct xe_vgpu_profile *profile;

	KUNIT_ASSERT_EQ(test, import_one(test, &TEST_PROFILE("VGPU_1")), 1);
	KUNIT_EXPECT_EQ(test, num_profiles(xe), 1);

	profile = test_find(xe, "VGPU_1");
	KUNIT_ASSERT_NOT_NULL(test, profile);
	KUNIT_EXPECT_STREQ(test, profile->desc, "Test profile");
	KUNIT_EXPECT_EQ(test, profile->num_vfs, 4);
	KUNIT_EXPECT_EQ(test, profile->num_devids, ARRAY_SIZE(test_devids));
	KUNIT_EXPECT_EQ(test, profile->devids[1], TEST_DEVID);
	KUNIT_EXPECT_EQ(test, profile->pf.eq, 10);
	KUNIT_EXPECT_EQ(test, profile->pf.pt, 20000);
	KUNIT_EXPECT_EQ(test, profile->pf.priority, GUC_SCHED_PRIORITY_NORMAL);
	KUNIT_EXPECT_EQ(test, profile->vf.eq, 5);
	KUNIT_EXPECT_EQ(test, profile->vf.pt, 10000);
	KUNIT_EXPECT_EQ(test, profile->vf.priority, GUC_SCHED_PRIORITY_LOW);
	KUNIT_EXPECT_EQ(test, profile->vf.ggtt_size, SZ_64M);
	KUNIT_EXPECT_EQ(test, profile->vf.vram_size, SZ_1G);
	KUNIT_EXPECT_EQ(test, profile->vf.num_ctxs, 1024);
	KUNIT_EXPECT_EQ(test, profile->vf.num_dbs, 16);
}

static void import_without_version(struct kunit *test)
{
	struct xe_device *xe = test->priv;
	struct test_blob *b = new_blob(test);

	put_profile(b, &TEST_PROFILE("VGPU_1"));
	KUNIT_EXPECT_EQ(test, import_blob(xe, b), -EPROTO);
	KUNIT_EXPECT_EQ(test, num_profiles(xe), 0);
}

static void import_version_not_first(struct kunit *test)
{
	struct xe_device *xe = test->priv;
	struct test_blob *b = new_blob(test);

	put_profile(b, &TEST_PROFILE("VGPU_1"));
	put_version(b, VGPU_BLOB_VERSION_MAJOR, VGPU_BLOB_VERSION_MINOR);
	KUNIT_EXPECT_EQ(test, import_blob(xe, b), -EPROTO);
	KUNIT_EXPECT_EQ(test, num_profiles(xe), 0);
}

static void import_concatenated(struct kunit *test)
{
	struct test_profile tp = TEST_PROFILE("VGPU_2");
	struct xe_device *xe = test->priv;
	struct test_blob *b = new_blob(test);

	tp.unknown_key = true;
	put_version(b, VGPU_BLOB_VERSION_MAJOR, VGPU_BLOB_VERSION_MINOR);
	put_profile(b, &TEST_PROFILE("VGPU_1"));
	put_version(b, VGPU_BLOB_VERSION_MAJOR, VGPU_BLOB_VERSION_MINOR + 1);
	put_profile(b, &tp);
	put_version(b, VGPU_BLOB_VERSION_MAJOR, VGPU_BLOB_VERSION_MINOR);
	KUNIT_EXPECT_EQ(test, import_blob(xe, b), 2);
	KUNIT_EXPECT_EQ(test, num_profiles(xe), 2);
	KUNIT_EXPECT_NOT_NULL(test, test_find(xe, "VGPU_1"));
	KUNIT_EXPECT_NOT_NULL(test, test_find(xe, "VGPU_2"));
}

static void import_concatenated_is_atomic(struct kunit *test)
{
	struct xe_device *xe = test->priv;
	struct test_blob *b = new_blob(test);

	put_version(b, VGPU_BLOB_VERSION_MAJOR, VGPU_BLOB_VERSION_MINOR);
	put_profile(b, &TEST_PROFILE("VGPU_1"));
	put_version(b, VGPU_BLOB_VERSION_MAJOR + 1, 0);
	put_profile(b, &TEST_PROFILE("VGPU_2"));
	KUNIT_EXPECT_EQ(test, import_blob(xe, b), -EPROTONOSUPPORT);
	KUNIT_EXPECT_EQ(test, num_profiles(xe), 0);

	b->n = 0;
	put_version(b, VGPU_BLOB_VERSION_MAJOR, VGPU_BLOB_VERSION_MINOR);
	put_profile(b, &TEST_PROFILE("VGPU_1"));
	put_version(b, VGPU_BLOB_VERSION_MAJOR, VGPU_BLOB_VERSION_MINOR);
	put_profile(b, &TEST_PROFILE("VGPU_1"));
	KUNIT_EXPECT_EQ(test, import_blob(xe, b), -EEXIST);
	KUNIT_EXPECT_EQ(test, num_profiles(xe), 0);
}

static void import_unsupported_major(struct kunit *test)
{
	struct xe_device *xe = test->priv;
	struct test_blob *b = new_blob(test);

	put_version(b, VGPU_BLOB_VERSION_MAJOR + 1, 0);
	put_profile(b, &TEST_PROFILE("VGPU_1"));
	KUNIT_EXPECT_EQ(test, import_blob(xe, b), -EPROTONOSUPPORT);
	KUNIT_EXPECT_EQ(test, num_profiles(xe), 0);
}

static void import_newer_minor(struct kunit *test)
{
	struct test_profile tp = TEST_PROFILE("VGPU_1");
	struct xe_device *xe = test->priv;
	struct test_blob *b = new_blob(test);

	tp.unknown_key = true;
	put_version(b, VGPU_BLOB_VERSION_MAJOR, VGPU_BLOB_VERSION_MINOR + 1);
	put_u32(b, TEST_UNKNOWN_KEY, 0);
	put_profile(b, &tp);
	KUNIT_EXPECT_EQ(test, import_blob(xe, b), 1);
	KUNIT_EXPECT_EQ(test, num_profiles(xe), 1);
}

static void import_other_device(struct kunit *test)
{
	struct test_profile tp = TEST_PROFILE("VGPU_1");
	struct xe_device *xe = test->priv;

	tp.devids = test_other_devids;
	tp.num_devids = ARRAY_SIZE(test_other_devids);
	KUNIT_EXPECT_EQ(test, import_one(test, &tp), 0);
	KUNIT_EXPECT_EQ(test, num_profiles(xe), 0);
}

static void import_same_name_other_device(struct kunit *test)
{
	struct test_profile other = TEST_PROFILE("VGPU_1");
	struct xe_device *xe = test->priv;
	struct test_blob *b = new_blob(test);

	other.devids = test_other_devids;
	other.num_devids = ARRAY_SIZE(test_other_devids);
	other.num_vfs = 2;

	put_version(b, VGPU_BLOB_VERSION_MAJOR, VGPU_BLOB_VERSION_MINOR);
	put_profile(b, &other);
	put_profile(b, &TEST_PROFILE("VGPU_1"));
	KUNIT_EXPECT_EQ(test, import_blob(xe, b), 1);
	KUNIT_ASSERT_NOT_NULL(test, test_find(xe, "VGPU_1"));
	KUNIT_EXPECT_EQ(test, test_find(xe, "VGPU_1")->num_vfs, 4);
}

static void import_duplicate_is_atomic(struct kunit *test)
{
	struct xe_device *xe = test->priv;
	struct test_blob *b = new_blob(test);

	put_version(b, VGPU_BLOB_VERSION_MAJOR, VGPU_BLOB_VERSION_MINOR);
	put_profile(b, &TEST_PROFILE("VGPU_1"));
	put_profile(b, &TEST_PROFILE("VGPU_2"));
	put_profile(b, &TEST_PROFILE("VGPU_1"));
	KUNIT_EXPECT_EQ(test, import_blob(xe, b), -EEXIST);
	KUNIT_EXPECT_EQ(test, num_profiles(xe), 0);
}

static void import_already_imported(struct kunit *test)
{
	struct xe_device *xe = test->priv;

	KUNIT_ASSERT_EQ(test, import_one(test, &TEST_PROFILE("VGPU_1")), 1);
	KUNIT_EXPECT_EQ(test, import_one(test, &TEST_PROFILE("VGPU_1")), -EEXIST);
	KUNIT_EXPECT_EQ(test, num_profiles(xe), 1);
}

static void import_duplicate_keys(struct kunit *test)
{
	static const u16 keys[] = {
		XE_KLV_VGPU_NAME_ID_KEY,
		XE_KLV_VGPU_DESCRIPTION_KEY,
		XE_KLV_VGPU_DEVIDS_KEY,
		XE_KLV_VGPU_NUM_VFS_KEY,
		XE_KLV_VGPU_PF_CONFIG_KEY,
		XE_KLV_VGPU_VF_CONFIG_KEY,
	};
	static const u16 pf_keys[] = {
		GUC_KLV_VF_CFG_EXEC_QUANTUM_KEY,
		GUC_KLV_VF_CFG_PREEMPT_TIMEOUT_KEY,
		GUC_KLV_VF_CFG_SCHED_PRIORITY_KEY,
	};
	static const u16 vf_keys[] = {
		GUC_KLV_VF_CFG_EXEC_QUANTUM_KEY,
		GUC_KLV_VF_CFG_PREEMPT_TIMEOUT_KEY,
		GUC_KLV_VF_CFG_SCHED_PRIORITY_KEY,
		GUC_KLV_VF_CFG_GGTT_SIZE_KEY,
		GUC_KLV_VF_CFG_LMEM_SIZE_KEY,
		GUC_KLV_VF_CFG_NUM_CONTEXTS_KEY,
		GUC_KLV_VF_CFG_NUM_DOORBELLS_KEY,
	};
	struct xe_device *xe = test->priv;
	struct test_profile tp;
	unsigned int n;

	for (n = 0; n < ARRAY_SIZE(keys); n++) {
		tp = TEST_PROFILE("VGPU_1");
		tp.dup_key = keys[n];
		KUNIT_EXPECT_EQ_MSG(test, import_one(test, &tp), -EUCLEAN, "key %#x", keys[n]);
	}

	for (n = 0; n < ARRAY_SIZE(pf_keys); n++) {
		tp = TEST_PROFILE("VGPU_1");
		tp.dup_pf_key = pf_keys[n];
		KUNIT_EXPECT_EQ_MSG(test, import_one(test, &tp), -EUCLEAN,
				    "PF key %#x", pf_keys[n]);
	}

	for (n = 0; n < ARRAY_SIZE(vf_keys); n++) {
		tp = TEST_PROFILE("VGPU_1");
		tp.dup_vf_key = vf_keys[n];
		KUNIT_EXPECT_EQ_MSG(test, import_one(test, &tp), -EUCLEAN,
				    "VF key %#x", vf_keys[n]);
	}

	KUNIT_EXPECT_EQ(test, num_profiles(xe), 0);

	/* unknown KLVs are ignored, even if duplicated */
	tp = TEST_PROFILE("VGPU_1");
	tp.unknown_key = true;
	tp.dup_key = TEST_UNKNOWN_KEY;
	KUNIT_EXPECT_EQ(test, import_one(test, &tp), 1);
}

static void import_missing_keys(struct kunit *test)
{
	static const u16 required_pf_keys[] = {
		GUC_KLV_VF_CFG_EXEC_QUANTUM_KEY,
		GUC_KLV_VF_CFG_PREEMPT_TIMEOUT_KEY,
	};
	static const u16 required_vf_keys[] = {
		GUC_KLV_VF_CFG_EXEC_QUANTUM_KEY,
		GUC_KLV_VF_CFG_PREEMPT_TIMEOUT_KEY,
		GUC_KLV_VF_CFG_GGTT_SIZE_KEY,
		GUC_KLV_VF_CFG_LMEM_SIZE_KEY, /* required on DGFX */
		GUC_KLV_VF_CFG_NUM_CONTEXTS_KEY,
	};
	static const u16 optional_vf_keys[] = {
		GUC_KLV_VF_CFG_SCHED_PRIORITY_KEY,
		GUC_KLV_VF_CFG_NUM_DOORBELLS_KEY,
	};
	struct xe_device *xe = test->priv;
	struct test_profile tp;
	unsigned int n;

	tp = TEST_PROFILE("VGPU_1");
	tp.skip_key = XE_KLV_VGPU_NUM_VFS_KEY;
	KUNIT_EXPECT_EQ(test, replace_one(test, &tp), -ENOKEY);

	for (n = 0; n < ARRAY_SIZE(required_pf_keys); n++) {
		tp = TEST_PROFILE("VGPU_1");
		tp.skip_pf_key = required_pf_keys[n];
		KUNIT_EXPECT_EQ_MSG(test, replace_one(test, &tp), -ENOKEY,
				    "PF key %#x", required_pf_keys[n]);
	}

	for (n = 0; n < ARRAY_SIZE(required_vf_keys); n++) {
		tp = TEST_PROFILE("VGPU_1");
		tp.skip_vf_key = required_vf_keys[n];
		KUNIT_EXPECT_EQ_MSG(test, replace_one(test, &tp), -ENOKEY,
				    "VF key %#x", required_vf_keys[n]);
	}

	KUNIT_EXPECT_EQ(test, num_profiles(xe), 0);

	tp = TEST_PROFILE("VGPU_1");
	tp.skip_pf_key = GUC_KLV_VF_CFG_SCHED_PRIORITY_KEY;
	KUNIT_EXPECT_EQ(test, replace_one(test, &tp), 1);

	for (n = 0; n < ARRAY_SIZE(optional_vf_keys); n++) {
		tp = TEST_PROFILE("VGPU_1");
		tp.skip_vf_key = optional_vf_keys[n];
		KUNIT_EXPECT_EQ_MSG(test, replace_one(test, &tp), 1,
				    "VF key %#x", optional_vf_keys[n]);
	}

	tp = TEST_PROFILE("VGPU_1");
	tp.desc = NULL;
	KUNIT_EXPECT_EQ(test, replace_one(test, &tp), 1);
	KUNIT_EXPECT_EQ(test, num_profiles(xe), 1);
}

static void import_zero_values(struct kunit *test)
{
	static const u16 sched_keys[] = {
		GUC_KLV_VF_CFG_EXEC_QUANTUM_KEY,
		GUC_KLV_VF_CFG_PREEMPT_TIMEOUT_KEY,
	};
	static const u16 size_keys[] = {
		GUC_KLV_VF_CFG_GGTT_SIZE_KEY,
		GUC_KLV_VF_CFG_LMEM_SIZE_KEY, /* required on DGFX */
		GUC_KLV_VF_CFG_NUM_CONTEXTS_KEY,
	};
	struct test_profile tp;
	unsigned int n;

	for (n = 0; n < ARRAY_SIZE(size_keys); n++) {
		tp = TEST_PROFILE("VGPU_1");
		tp.zero_vf_key = size_keys[n];
		KUNIT_EXPECT_EQ_MSG(test, replace_one(test, &tp), -ERANGE,
				    "VF key %#x", size_keys[n]);
	}

	/* zero EQ and PT mean infinity */
	for (n = 0; n < ARRAY_SIZE(sched_keys); n++) {
		tp = TEST_PROFILE("VGPU_1");
		tp.zero_pf_key = sched_keys[n];
		KUNIT_EXPECT_EQ_MSG(test, replace_one(test, &tp), 1,
				    "PF key %#x", sched_keys[n]);

		tp = TEST_PROFILE("VGPU_1");
		tp.zero_vf_key = sched_keys[n];
		KUNIT_EXPECT_EQ_MSG(test, replace_one(test, &tp), 1,
				    "VF key %#x", sched_keys[n]);
	}
}

static void import_invalid_num_vfs(struct kunit *test)
{
	struct test_profile tp = TEST_PROFILE("VGPU_1");

	tp.num_vfs = 0;
	KUNIT_EXPECT_EQ(test, import_one(test, &tp), -ERANGE);

	tp.num_vfs = TEST_MAX_VFS + 1;
	KUNIT_EXPECT_EQ(test, import_one(test, &tp), -ERANGE);

	tp.num_vfs = TEST_MAX_VFS;
	KUNIT_EXPECT_EQ(test, import_one(test, &tp), 1);
}

static void import_over_max_vfs(struct kunit *test)
{
	struct test_profile over = TEST_PROFILE("VGPU_8");
	struct test_profile invalid = TEST_PROFILE("VGPU_X");
	struct xe_device *xe = test->priv;
	struct test_blob *b = new_blob(test);

	/* like limited using max_vfs */
	xe->sriov.pf.driver_max_vfs = 4;
	over.num_vfs = 8;

	put_version(b, VGPU_BLOB_VERSION_MAJOR, VGPU_BLOB_VERSION_MINOR);
	put_profile(b, &TEST_PROFILE("VGPU_4"));
	put_profile(b, &over);
	KUNIT_EXPECT_EQ(test, import_blob(xe, b), 1);
	KUNIT_EXPECT_NOT_NULL(test, test_find(xe, "VGPU_4"));
	KUNIT_EXPECT_NULL(test, test_find(xe, "VGPU_8"));

	/* still more than the device supports */
	invalid.num_vfs = TEST_MAX_VFS + 1;
	KUNIT_EXPECT_EQ(test, import_one(test, &invalid), -ERANGE);
	KUNIT_EXPECT_EQ(test, num_profiles(xe), 1);

	/* still validated, even if over the limit */
	over.name = "VGPU_4";
	KUNIT_EXPECT_EQ(test, import_one(test, &over), -EEXIST);
	KUNIT_EXPECT_EQ(test, num_profiles(xe), 1);
}

static void import_invalid_pf_priority(struct kunit *test)
{
	struct test_profile tp = TEST_PROFILE("VGPU_1");

	tp.pf_priority = GUC_SCHED_PRIORITY_HIGH + 1;
	KUNIT_EXPECT_EQ(test, import_one(test, &tp), -ERANGE);

	tp.pf_priority = GUC_SCHED_PRIORITY_HIGH;
	KUNIT_EXPECT_EQ(test, import_one(test, &tp), 1);
}

static void import_invalid_vf_priority(struct kunit *test)
{
	struct test_profile tp = TEST_PROFILE("VGPU_1");

	tp.vf_priority = GUC_SCHED_PRIORITY_HIGH;
	KUNIT_EXPECT_EQ(test, import_one(test, &tp), -ERANGE);

	tp.vf_priority = GUC_SCHED_PRIORITY_NORMAL;
	KUNIT_EXPECT_EQ(test, import_one(test, &tp), 1);
}

static void import_invalid_name(struct kunit *test)
{
	struct test_profile tp = TEST_PROFILE(NULL);

	KUNIT_EXPECT_EQ(test, import_one(test, &tp), -ENOKEY);

	tp.name = "auto";
	KUNIT_EXPECT_EQ(test, import_one(test, &tp), -EROFS);

	tp.name = "profile";
	KUNIT_EXPECT_EQ(test, import_one(test, &tp), -EROFS);

	tp.name = "custom";
	KUNIT_EXPECT_EQ(test, import_one(test, &tp), -EROFS);

	tp.name = "VGPU_\xc0";
	KUNIT_EXPECT_EQ(test, import_one(test, &tp), -ENOTNAM);

	tp.name = "VGPU-1";
	KUNIT_EXPECT_EQ(test, import_one(test, &tp), -ENOTNAM);

	tp.name = "VGPU_NAME_16CHAR";
	KUNIT_EXPECT_EQ(test, import_one(test, &tp), -ENAMETOOLONG);

	tp.name = "VGPU_NAME_15CHR";
	KUNIT_EXPECT_EQ(test, import_one(test, &tp), 1);
}

static void import_invalid_description(struct kunit *test)
{
	const size_t maxlen = sizeof(u32) * XE_KLV_VGPU_DESCRIPTION_MAX_LEN;
	struct test_profile tp = TEST_PROFILE("VGPU_1");
	char *desc;

	tp.desc = "tab\tseparated";
	KUNIT_EXPECT_EQ(test, import_one(test, &tp), -EILSEQ);

	tp.desc = "non\xa0space";
	KUNIT_EXPECT_EQ(test, import_one(test, &tp), -EILSEQ);

	tp.desc = NULL;
	KUNIT_EXPECT_EQ(test, import_one(test, &tp), 1);
	tp.name = "VGPU_2";

	desc = kunit_kzalloc(test, maxlen + 1, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, desc);

	memset(desc, 'x', maxlen);
	tp.desc = desc;
	KUNIT_EXPECT_EQ(test, import_one(test, &tp), -E2BIG);

	desc[maxlen - 1] = '\0';
	KUNIT_EXPECT_EQ(test, import_one(test, &tp), 1);
}

static void import_invalid_devids(struct kunit *test)
{
	static const u32 mbz_devids[] = { BIT(16) | TEST_DEVID };
	struct test_profile tp = TEST_PROFILE("VGPU_1");
	u32 *devids;
	unsigned int n;

	tp.num_devids = 0;
	KUNIT_EXPECT_EQ(test, import_one(test, &tp), -ENOKEY);

	tp.devids = mbz_devids;
	tp.num_devids = ARRAY_SIZE(mbz_devids);
	KUNIT_EXPECT_EQ(test, import_one(test, &tp), -EPROTO);

	devids = kunit_kcalloc(test, XE_KLV_VGPU_DEVIDS_MAX_LEN + 1, sizeof(u32), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, devids);
	for (n = 0; n <= XE_KLV_VGPU_DEVIDS_MAX_LEN; n++)
		devids[n] = TEST_DEVID;

	tp.devids = devids;
	tp.num_devids = XE_KLV_VGPU_DEVIDS_MAX_LEN + 1;
	KUNIT_EXPECT_EQ(test, import_one(test, &tp), -E2BIG);

	tp.num_devids = XE_KLV_VGPU_DEVIDS_MAX_LEN;
	KUNIT_EXPECT_EQ(test, import_one(test, &tp), 1);
}

static void import_too_many_profiles(struct kunit *test)
{
	struct xe_device *xe = test->priv;
	struct test_blob *b = new_blob(test);
	char name[XE_SRIOV_PF_PROFILE_NAME_SIZE];
	unsigned int n;

	put_version(b, VGPU_BLOB_VERSION_MAJOR, VGPU_BLOB_VERSION_MINOR);
	for (n = 0; n < VGPU_PROFILES_MAX; n++) {
		snprintf(name, sizeof(name), "VGPU_%u", n);
		put_profile(b, &TEST_PROFILE(name));
	}
	KUNIT_ASSERT_EQ(test, import_blob(xe, b), VGPU_PROFILES_MAX);
	KUNIT_EXPECT_EQ(test, num_profiles(xe), VGPU_PROFILES_MAX);

	KUNIT_EXPECT_EQ(test, import_one(test, &TEST_PROFILE("VGPU_MORE")), -ENOSPC);
	KUNIT_EXPECT_EQ(test, num_profiles(xe), VGPU_PROFILES_MAX);
}

static void import_invalid_blob_size(struct kunit *test)
{
	struct xe_device *xe = test->priv;
	struct test_blob *b = new_blob(test);

	put_version(b, VGPU_BLOB_VERSION_MAJOR, VGPU_BLOB_VERSION_MINOR);
	put_profile(b, &TEST_PROFILE("VGPU_1"));

	KUNIT_EXPECT_EQ(test, xe_sriov_pf_profiles_import(xe, b->dw, b->n * sizeof(u32) - 1),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, xe_sriov_pf_profiles_import(xe, b->dw,
							  XE_SRIOV_PF_PROFILES_BLOB_MAX_SIZE +
							  sizeof(u32)),
			-EFBIG);
	KUNIT_EXPECT_EQ(test, num_profiles(xe), 0);
}

static void replace_profiles(struct kunit *test)
{
	struct xe_device *xe = test->priv;
	struct test_blob *b = new_blob(test);

	KUNIT_ASSERT_EQ(test, import_one(test, &TEST_PROFILE("VGPU_1")), 1);
	KUNIT_ASSERT_EQ(test, import_one(test, &TEST_PROFILE("VGPU_2")), 1);

	put_version(b, VGPU_BLOB_VERSION_MAJOR, VGPU_BLOB_VERSION_MINOR);
	put_profile(b, &TEST_PROFILE("VGPU_2"));
	put_profile(b, &TEST_PROFILE("VGPU_3"));
	KUNIT_EXPECT_EQ(test, replace_blob(xe, b), 2);
	KUNIT_EXPECT_EQ(test, num_profiles(xe), 2);
	KUNIT_EXPECT_NULL(test, test_find(xe, "VGPU_1"));
	KUNIT_EXPECT_NOT_NULL(test, test_find(xe, "VGPU_2"));
	KUNIT_EXPECT_NOT_NULL(test, test_find(xe, "VGPU_3"));
}

static void replace_invalid_keeps_profiles(struct kunit *test)
{
	struct test_profile tp = TEST_PROFILE("VGPU_2");
	struct xe_device *xe = test->priv;
	struct test_blob *b = new_blob(test);

	KUNIT_ASSERT_EQ(test, import_one(test, &TEST_PROFILE("VGPU_1")), 1);

	tp.num_vfs = 0;
	put_version(b, VGPU_BLOB_VERSION_MAJOR, VGPU_BLOB_VERSION_MINOR);
	put_profile(b, &tp);
	KUNIT_EXPECT_EQ(test, replace_blob(xe, b), -ERANGE);
	KUNIT_EXPECT_EQ(test, num_profiles(xe), 1);
	KUNIT_EXPECT_NOT_NULL(test, test_find(xe, "VGPU_1"));

	b->n = 0;
	put_profile(b, &TEST_PROFILE("VGPU_2"));
	KUNIT_EXPECT_EQ(test, replace_blob(xe, b), -EPROTO);
	KUNIT_EXPECT_EQ(test, num_profiles(xe), 1);
}

static void replace_other_device_keeps_profiles(struct kunit *test)
{
	struct test_profile tp = TEST_PROFILE("VGPU_2");
	struct xe_device *xe = test->priv;
	struct test_blob *b = new_blob(test);

	KUNIT_ASSERT_EQ(test, import_one(test, &TEST_PROFILE("VGPU_1")), 1);

	tp.devids = test_other_devids;
	tp.num_devids = ARRAY_SIZE(test_other_devids);
	put_version(b, VGPU_BLOB_VERSION_MAJOR, VGPU_BLOB_VERSION_MINOR);
	put_profile(b, &tp);
	KUNIT_EXPECT_EQ(test, replace_blob(xe, b), -ENOENT);
	KUNIT_EXPECT_EQ(test, num_profiles(xe), 1);
	KUNIT_EXPECT_NOT_NULL(test, test_find(xe, "VGPU_1"));

	/* the blob with just a version is not empty either */
	b->n = 0;
	put_version(b, VGPU_BLOB_VERSION_MAJOR, VGPU_BLOB_VERSION_MINOR);
	KUNIT_EXPECT_EQ(test, replace_blob(xe, b), -ENOENT);
	KUNIT_EXPECT_EQ(test, num_profiles(xe), 1);
}

static void replace_empty_deletes_all(struct kunit *test)
{
	struct xe_device *xe = test->priv;

	KUNIT_ASSERT_EQ(test, import_one(test, &TEST_PROFILE("VGPU_1")), 1);
	KUNIT_ASSERT_EQ(test, import_one(test, &TEST_PROFILE("VGPU_2")), 1);

	KUNIT_EXPECT_EQ(test, xe_sriov_pf_profiles_replace(xe, NULL, 0), 0);
	KUNIT_EXPECT_EQ(test, num_profiles(xe), 0);

	/* but empty blob can't be imported */
	KUNIT_EXPECT_EQ(test, xe_sriov_pf_profiles_import(xe, NULL, 0), -EPROTO);
}

static void replace_frees_space(struct kunit *test)
{
	struct xe_device *xe = test->priv;
	struct test_blob *b = new_blob(test);
	char name[XE_SRIOV_PF_PROFILE_NAME_SIZE];
	unsigned int n;

	put_version(b, VGPU_BLOB_VERSION_MAJOR, VGPU_BLOB_VERSION_MINOR);
	for (n = 0; n < VGPU_PROFILES_MAX; n++) {
		snprintf(name, sizeof(name), "VGPU_%u", n);
		put_profile(b, &TEST_PROFILE(name));
	}
	KUNIT_ASSERT_EQ(test, import_blob(xe, b), VGPU_PROFILES_MAX);
	KUNIT_EXPECT_EQ(test, replace_blob(xe, b), VGPU_PROFILES_MAX);
	KUNIT_EXPECT_EQ(test, num_profiles(xe), VGPU_PROFILES_MAX);
}

static void reset_provision_profile(void *arg)
{
	struct xe_device *xe = arg;

	xe->sriov.pf.provision.profile = NULL;
}

static void replace_busy(struct kunit *test)
{
	struct xe_device *xe = test->priv;
	struct test_blob *b = new_blob(test);

	KUNIT_ASSERT_EQ(test, import_one(test, &TEST_PROFILE("VGPU_1")), 1);
	KUNIT_EXPECT_FALSE(test, xe_sriov_pf_profiles_in_use(xe));

	/* pretend that VFs are provisioned using the profile */
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, reset_provision_profile, xe), 0);
	xe->sriov.pf.provision.profile = test_find(xe, "VGPU_1");
	KUNIT_ASSERT_NOT_NULL(test, xe->sriov.pf.provision.profile);
	KUNIT_EXPECT_TRUE(test, xe_sriov_pf_profiles_in_use(xe));

	put_version(b, VGPU_BLOB_VERSION_MAJOR, VGPU_BLOB_VERSION_MINOR);
	put_profile(b, &TEST_PROFILE("VGPU_2"));
	KUNIT_EXPECT_EQ(test, replace_blob(xe, b), -EBUSY);
	KUNIT_EXPECT_EQ(test, xe_sriov_pf_profiles_replace(xe, NULL, 0), -EBUSY);
	KUNIT_EXPECT_EQ(test, num_profiles(xe), 1);

	/* adding new profiles is still possible */
	KUNIT_EXPECT_EQ(test, import_blob(xe, b), 1);
	KUNIT_EXPECT_EQ(test, num_profiles(xe), 2);
}

static void replace_held(struct kunit *test)
{
	struct xe_device *xe = test->priv;

	KUNIT_ASSERT_EQ(test, import_one(test, &TEST_PROFILE("VGPU_1")), 1);
	KUNIT_EXPECT_EQ(test, xe_sriov_pf_profiles_hold(xe, "VGPU_2"), -EINVAL);
	KUNIT_EXPECT_FALSE(test, xe_sriov_pf_profiles_in_use(xe));

	KUNIT_ASSERT_EQ(test, xe_sriov_pf_profiles_hold(xe, "VGPU_1"), 0);
	KUNIT_ASSERT_EQ(test, xe_sriov_pf_profiles_hold(xe, "VGPU_1"), 0);
	KUNIT_EXPECT_TRUE(test, xe_sriov_pf_profiles_in_use(xe));
	KUNIT_EXPECT_EQ(test, xe_sriov_pf_profiles_replace(xe, NULL, 0), -EBUSY);

	xe_sriov_pf_profiles_release(xe);
	KUNIT_EXPECT_TRUE(test, xe_sriov_pf_profiles_in_use(xe));
	KUNIT_EXPECT_EQ(test, xe_sriov_pf_profiles_replace(xe, NULL, 0), -EBUSY);

	xe_sriov_pf_profiles_release(xe);
	KUNIT_EXPECT_FALSE(test, xe_sriov_pf_profiles_in_use(xe));
	KUNIT_EXPECT_EQ(test, xe_sriov_pf_profiles_replace(xe, NULL, 0), 0);
	KUNIT_EXPECT_EQ(test, num_profiles(xe), 0);
}

static struct kunit_case pf_profiles_test_cases[] = {
	KUNIT_CASE(import_valid),
	KUNIT_CASE(import_without_version),
	KUNIT_CASE(import_version_not_first),
	KUNIT_CASE(import_concatenated),
	KUNIT_CASE(import_concatenated_is_atomic),
	KUNIT_CASE(import_unsupported_major),
	KUNIT_CASE(import_newer_minor),
	KUNIT_CASE(import_other_device),
	KUNIT_CASE(import_same_name_other_device),
	KUNIT_CASE(import_duplicate_is_atomic),
	KUNIT_CASE(import_already_imported),
	KUNIT_CASE(import_duplicate_keys),
	KUNIT_CASE(import_missing_keys),
	KUNIT_CASE(import_zero_values),
	KUNIT_CASE(import_invalid_num_vfs),
	KUNIT_CASE(import_over_max_vfs),
	KUNIT_CASE(import_invalid_pf_priority),
	KUNIT_CASE(import_invalid_vf_priority),
	KUNIT_CASE(import_invalid_name),
	KUNIT_CASE(import_invalid_description),
	KUNIT_CASE(import_invalid_devids),
	KUNIT_CASE(import_too_many_profiles),
	KUNIT_CASE(import_invalid_blob_size),
	KUNIT_CASE(replace_profiles),
	KUNIT_CASE(replace_invalid_keeps_profiles),
	KUNIT_CASE(replace_other_device_keeps_profiles),
	KUNIT_CASE(replace_empty_deletes_all),
	KUNIT_CASE(replace_frees_space),
	KUNIT_CASE(replace_busy),
	KUNIT_CASE(replace_held),
	{}
};

static struct kunit_suite pf_profiles_suite = {
	.name = "pf_profiles",
	.test_cases = pf_profiles_test_cases,
	.init = pf_profiles_test_init,
};

kunit_test_suite(pf_profiles_suite);
