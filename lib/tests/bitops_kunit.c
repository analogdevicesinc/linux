// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2020 Intel Corporation
 * Copyright (C) 2026 Ryota Sakamoto <sakamo.ryota@gmail.com>
 */

#include <linux/bitops.h>
#include <linux/module.h>
#include <kunit/test.h>

/* use an enum because that's the most common BITMAP usage */
enum bitops_fun {
	BITOPS_4 = 4,
	BITOPS_7 = 7,
	BITOPS_11 = 11,
	BITOPS_31 = 31,
	BITOPS_88 = 88,
	BITOPS_LENGTH = 256
};

struct bitops_test_case {
	const char *str;
	const long nr;
};

static struct bitops_test_case bitops_cases[] = {
	{
		.str = "BITOPS_4",
		.nr = BITOPS_4,
	},
	{
		.str = "BITOPS_7",
		.nr = BITOPS_7,
	},
	{
		.str = "BITOPS_11",
		.nr = BITOPS_11,
	},
	{
		.str = "BITOPS_31",
		.nr = BITOPS_31,
	},
	{
		.str = "BITOPS_88",
		.nr = BITOPS_88,
	},
};

KUNIT_ARRAY_PARAM_DESC(bitops, bitops_cases, str);

static void test_set_bit_clear_bit(struct kunit *test)
{
	const struct bitops_test_case *params = test->param_value;
	DECLARE_BITMAP(bitmap, BITOPS_LENGTH);
	int bit_set;

	bitmap_zero(bitmap, BITOPS_LENGTH);

	set_bit(params->nr, bitmap);
	KUNIT_EXPECT_TRUE(test, test_bit(params->nr, bitmap));

	clear_bit(params->nr, bitmap);
	KUNIT_EXPECT_FALSE(test, test_bit(params->nr, bitmap));

	bit_set = find_first_bit(bitmap, BITOPS_LENGTH);
	KUNIT_EXPECT_EQ(test, bit_set, BITOPS_LENGTH);
}

static void test_change_bit(struct kunit *test)
{
	const struct bitops_test_case *params = test->param_value;
	DECLARE_BITMAP(bitmap, BITOPS_LENGTH);
	int bit_set;

	bitmap_zero(bitmap, BITOPS_LENGTH);

	change_bit(params->nr, bitmap);
	KUNIT_EXPECT_TRUE(test, test_bit(params->nr, bitmap));

	change_bit(params->nr, bitmap);
	KUNIT_EXPECT_FALSE(test, test_bit(params->nr, bitmap));

	bit_set = find_first_bit(bitmap, BITOPS_LENGTH);
	KUNIT_EXPECT_EQ(test, bit_set, BITOPS_LENGTH);
}

static void test_test_and_set_bit_test_and_clear_bit(struct kunit *test)
{
	const struct bitops_test_case *params = test->param_value;
	DECLARE_BITMAP(bitmap, BITOPS_LENGTH);
	int bit_set;

	bitmap_zero(bitmap, BITOPS_LENGTH);

	KUNIT_EXPECT_FALSE(test, test_and_set_bit(params->nr, bitmap));
	KUNIT_EXPECT_TRUE(test, test_bit(params->nr, bitmap));

	KUNIT_EXPECT_TRUE(test, test_and_set_bit(params->nr, bitmap));
	KUNIT_EXPECT_TRUE(test, test_bit(params->nr, bitmap));

	KUNIT_EXPECT_TRUE(test, test_and_clear_bit(params->nr, bitmap));
	KUNIT_EXPECT_FALSE(test, test_bit(params->nr, bitmap));

	KUNIT_EXPECT_FALSE(test, test_and_clear_bit(params->nr, bitmap));
	KUNIT_EXPECT_FALSE(test, test_bit(params->nr, bitmap));

	bit_set = find_first_bit(bitmap, BITOPS_LENGTH);
	KUNIT_EXPECT_EQ(test, bit_set, BITOPS_LENGTH);
}

static void test_test_and_change_bit(struct kunit *test)
{
	const struct bitops_test_case *params = test->param_value;
	DECLARE_BITMAP(bitmap, BITOPS_LENGTH);
	int bit_set;

	bitmap_zero(bitmap, BITOPS_LENGTH);

	KUNIT_EXPECT_FALSE(test, test_and_change_bit(params->nr, bitmap));
	KUNIT_EXPECT_TRUE(test, test_bit(params->nr, bitmap));

	KUNIT_EXPECT_TRUE(test, test_and_change_bit(params->nr, bitmap));
	KUNIT_EXPECT_FALSE(test, test_bit(params->nr, bitmap));

	bit_set = find_first_bit(bitmap, BITOPS_LENGTH);
	KUNIT_EXPECT_EQ(test, bit_set, BITOPS_LENGTH);
}

struct order_test_case {
	const char *str;
	const unsigned int count;
	const int expected;
};

static struct order_test_case order_test_cases[] = {
	{"0x00000003", 0x00000003,  2},
	{"0x00000004", 0x00000004,  2},
	{"0x00001fff", 0x00001fff, 13},
	{"0x00002000", 0x00002000, 13},
	{"0x50000000", 0x50000000, 31},
	{"0x80000000", 0x80000000, 31},
	{"0x80003000", 0x80003000, 32},
};

KUNIT_ARRAY_PARAM_DESC(order, order_test_cases, str);

static void test_get_count_order(struct kunit *test)
{
	const struct order_test_case *params = test->param_value;

	KUNIT_EXPECT_EQ(test, get_count_order(params->count), params->expected);
	KUNIT_EXPECT_EQ(test, get_count_order_long(params->count), params->expected);
}

#ifdef CONFIG_64BIT
struct order_long_test_case {
	const char *str;
	const unsigned long count;
	const int expected;
};

static struct order_long_test_case order_long_test_cases[] = {
	{"0x0000000300000000", 0x0000000300000000, 34},
	{"0x0000000400000000", 0x0000000400000000, 34},
	{"0x00001fff00000000", 0x00001fff00000000, 45},
	{"0x0000200000000000", 0x0000200000000000, 45},
	{"0x5000000000000000", 0x5000000000000000, 63},
	{"0x8000000000000000", 0x8000000000000000, 63},
	{"0x8000300000000000", 0x8000300000000000, 64},
};

KUNIT_ARRAY_PARAM_DESC(order_long, order_long_test_cases, str);

static void test_get_count_order_long(struct kunit *test)
{
	const struct order_long_test_case *params = test->param_value;

	KUNIT_EXPECT_EQ(test, get_count_order_long(params->count), params->expected);
}
#endif

static unsigned int reference_hweight64(u64 val)
{
	unsigned int count = 0;

	while (val) {
		count += val & 1;
		val >>= 1;
	}

	return count;
}

static void test_hweight8(struct kunit *test)
{
	unsigned int i;

	for (i = 0; i <= U8_MAX; i++) {
		u8 val = i;

		OPTIMIZER_HIDE_VAR(val);
		KUNIT_EXPECT_EQ(test, hweight8(val), reference_hweight64(i));
	}
}

static void test_hweight16(struct kunit *test)
{
	static const struct {
		u16 val;
		unsigned int expected;
	} cases[] = {
		{ 0x0000, 0 },
		{ 0x0001, 1 },
		{ 0x8000, 1 },
		{ 0x00ff, 8 },
		{ 0xff00, 8 },
		{ 0x5555, 8 },
		{ 0xaaaa, 8 },
		{ 0x0f0f, 8 },
		{ 0x1234, 5 },
		{ U16_MAX, 16 },
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		u16 val = cases[i].val;

		OPTIMIZER_HIDE_VAR(val);
		KUNIT_EXPECT_EQ(test, hweight16(val), cases[i].expected);
	}

	for (i = 0; i < 16; i++) {
		u16 single = BIT(i);
		u16 inverted = ~single;

		OPTIMIZER_HIDE_VAR(single);
		OPTIMIZER_HIDE_VAR(inverted);
		KUNIT_EXPECT_EQ(test, hweight16(single), 1);
		KUNIT_EXPECT_EQ(test, hweight16(inverted), 15);
	}
}

static void test_hweight32(struct kunit *test)
{
	static const struct {
		u32 val;
		unsigned int expected;
	} cases[] = {
		{ 0x00000000U, 0 },
		{ 0x00000001U, 1 },
		{ 0x80000000U, 1 },
		{ 0x0000ffffU, 16 },
		{ 0xffff0000U, 16 },
		{ 0x55555555U, 16 },
		{ 0xaaaaaaaaU, 16 },
		{ 0x12345678U, 13 },
		{ U32_MAX, 32 },
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		u32 val = cases[i].val;

		OPTIMIZER_HIDE_VAR(val);
		KUNIT_EXPECT_EQ(test, hweight32(val), cases[i].expected);
	}

	for (i = 0; i < 32; i++) {
		u32 single = BIT(i);
		u32 inverted = ~single;

		OPTIMIZER_HIDE_VAR(single);
		OPTIMIZER_HIDE_VAR(inverted);
		KUNIT_EXPECT_EQ(test, hweight32(single), 1);
		KUNIT_EXPECT_EQ(test, hweight32(inverted), 31);
	}
}

static void test_hweight64(struct kunit *test)
{
	static const struct {
		u64 val;
		unsigned int expected;
	} cases[] = {
		{ 0x0000000000000000ULL, 0 },
		{ 0x0000000000000001ULL, 1 },
		{ 0x0000000080000000ULL, 1 },
		{ 0x0000000100000000ULL, 1 },
		{ 0x8000000000000000ULL, 1 },
		{ 0x00000000ffffffffULL, 32 },
		{ 0xffffffff00000000ULL, 32 },
		{ 0x5555555555555555ULL, 32 },
		{ 0xaaaaaaaaaaaaaaaaULL, 32 },
		{ 0x0123456789abcdefULL, 32 },
		{ U64_MAX, 64 },
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		u64 val = cases[i].val;

		OPTIMIZER_HIDE_VAR(val);
		KUNIT_EXPECT_EQ(test, hweight64(val), cases[i].expected);
	}

	for (i = 0; i < 64; i++) {
		u64 single = BIT_ULL(i);
		u64 inverted = ~single;

		OPTIMIZER_HIDE_VAR(single);
		OPTIMIZER_HIDE_VAR(inverted);
		KUNIT_EXPECT_EQ(test, hweight64(single), 1);
		KUNIT_EXPECT_EQ(test, hweight64(inverted), 63);
	}
}

static void test_hweight_long(struct kunit *test)
{
	const unsigned long alt_low = ~0UL / 3;		/* 0x5555... */
	const unsigned long alt_high = alt_low << 1;	/* 0xaaaa... */
	const unsigned long half_mask = GENMASK(BITS_PER_LONG / 2 - 1, 0);
	unsigned long val;
	unsigned int i;

	val = 0UL;
	OPTIMIZER_HIDE_VAR(val);
	KUNIT_EXPECT_EQ(test, hweight_long(val), 0UL);

	val = ~0UL;
	OPTIMIZER_HIDE_VAR(val);
	KUNIT_EXPECT_EQ(test, hweight_long(val), (unsigned long)BITS_PER_LONG);

	val = alt_low;
	OPTIMIZER_HIDE_VAR(val);
	KUNIT_EXPECT_EQ(test, hweight_long(val), (unsigned long)(BITS_PER_LONG / 2));

	val = alt_high;
	OPTIMIZER_HIDE_VAR(val);
	KUNIT_EXPECT_EQ(test, hweight_long(val), (unsigned long)(BITS_PER_LONG / 2));

	val = half_mask;
	OPTIMIZER_HIDE_VAR(val);
	KUNIT_EXPECT_EQ(test, hweight_long(val), (unsigned long)(BITS_PER_LONG / 2));

	for (i = 0; i < BITS_PER_LONG; i++) {
		unsigned long single = BIT(i);
		unsigned long inverted = ~single;

		OPTIMIZER_HIDE_VAR(single);
		OPTIMIZER_HIDE_VAR(inverted);
		KUNIT_EXPECT_EQ(test, hweight_long(single), 1UL);
		KUNIT_EXPECT_EQ(test, hweight_long(inverted),
				(unsigned long)(BITS_PER_LONG - 1));
	}
}

static void test_hweight_const(struct kunit *test)
{
	static_assert(HWEIGHT8(0x00) == 0);
	static_assert(HWEIGHT8(0xa5) == 4);
	static_assert(HWEIGHT8(0xff) == 8);
	static_assert(HWEIGHT16(0x0000) == 0);
	static_assert(HWEIGHT16(0x5a5a) == 8);
	static_assert(HWEIGHT16(0xffff) == 16);
	static_assert(HWEIGHT32(0x00000000U) == 0);
	static_assert(HWEIGHT32(0x12345678U) == 13);
	static_assert(HWEIGHT32(0xffffffffU) == 32);
	static_assert(HWEIGHT64(0x0000000000000000ULL) == 0);
	static_assert(HWEIGHT64(0x0123456789abcdefULL) == 32);
	static_assert(HWEIGHT64(0xffffffffffffffffULL) == 64);
	static_assert(HWEIGHT(0x0123456789abcdefULL) == 32);

	KUNIT_EXPECT_EQ(test, hweight8(0x00), 0U);
	KUNIT_EXPECT_EQ(test, hweight8(0xa5), 4U);
	KUNIT_EXPECT_EQ(test, hweight8(0xff), 8U);
	KUNIT_EXPECT_EQ(test, HWEIGHT8(0xa5), 4U);

	KUNIT_EXPECT_EQ(test, hweight16(0x0000), 0U);
	KUNIT_EXPECT_EQ(test, hweight16(0x5a5a), 8U);
	KUNIT_EXPECT_EQ(test, hweight16(0xffff), 16U);
	KUNIT_EXPECT_EQ(test, HWEIGHT16(0x5a5a), 8U);

	KUNIT_EXPECT_EQ(test, hweight32(0x00000000U), 0U);
	KUNIT_EXPECT_EQ(test, hweight32(0x12345678U), 13U);
	KUNIT_EXPECT_EQ(test, hweight32(0xffffffffU), 32U);
	KUNIT_EXPECT_EQ(test, HWEIGHT32(0x12345678U), 13U);

	KUNIT_EXPECT_EQ(test, hweight64(0x0000000000000000ULL), 0UL);
	KUNIT_EXPECT_EQ(test, hweight64(0x0123456789abcdefULL), 32UL);
	KUNIT_EXPECT_EQ(test, hweight64(0xffffffffffffffffULL), 64UL);
	KUNIT_EXPECT_EQ(test, HWEIGHT64(0x0123456789abcdefULL), 32U);
	KUNIT_EXPECT_EQ(test, HWEIGHT(0x0123456789abcdefULL), 32U);
}

static struct kunit_case bitops_test_cases[] = {
	KUNIT_CASE_PARAM(test_set_bit_clear_bit, bitops_gen_params),
	KUNIT_CASE_PARAM(test_change_bit, bitops_gen_params),
	KUNIT_CASE_PARAM(test_test_and_set_bit_test_and_clear_bit, bitops_gen_params),
	KUNIT_CASE_PARAM(test_test_and_change_bit, bitops_gen_params),
	KUNIT_CASE_PARAM(test_get_count_order, order_gen_params),
#ifdef CONFIG_64BIT
	KUNIT_CASE_PARAM(test_get_count_order_long, order_long_gen_params),
#endif
	KUNIT_CASE(test_hweight8),
	KUNIT_CASE(test_hweight16),
	KUNIT_CASE(test_hweight32),
	KUNIT_CASE(test_hweight64),
	KUNIT_CASE(test_hweight_long),
	KUNIT_CASE(test_hweight_const),
	{},
};

static struct kunit_suite bitops_test_suite = {
	.name = "bitops",
	.test_cases = bitops_test_cases,
};

kunit_test_suite(bitops_test_suite);

MODULE_AUTHOR("Jesse Brandeburg <jesse.brandeburg@intel.com>");
MODULE_AUTHOR("Wei Yang <richard.weiyang@gmail.com>");
MODULE_AUTHOR("Ryota Sakamoto <sakamo.ryota@gmail.com>");
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Bit testing module");
