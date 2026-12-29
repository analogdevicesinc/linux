/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * SM3 optimized for x86_64
 *
 * Copyright 2026 Google LLC
 */
#include <asm/fpu/api.h>
#include <linux/static_call.h>

asmlinkage void sm3_transform_avx(struct sm3_block_state *state,
				  const u8 *data, size_t nblocks);

static void sm3_blocks_avx(struct sm3_block_state *state,
			   const u8 *data, size_t nblocks)
{
	if (unlikely(!irq_fpu_usable())) {
		sm3_blocks_generic(state, data, nblocks);
		return;
	}
	do {
		/* Allow rescheduling every 4 KiB. */
		size_t n = min_t(size_t, nblocks, 4096 / SM3_BLOCK_SIZE);

		kernel_fpu_begin_mask(0);
		sm3_transform_avx(state, data, n);
		kernel_fpu_end();
		data += n * SM3_BLOCK_SIZE;
		nblocks -= n;
	} while (nblocks);
}

DEFINE_STATIC_CALL(sm3_blocks_x86, sm3_blocks_generic);

static void sm3_blocks(struct sm3_block_state *state,
		       const u8 *data, size_t nblocks)
{
	static_call(sm3_blocks_x86)(state, data, nblocks);
}

#define sm3_mod_init_arch sm3_mod_init_arch
static void sm3_mod_init_arch(void)
{
	if (boot_cpu_has(X86_FEATURE_AVX) && boot_cpu_has(X86_FEATURE_BMI2))
		static_call_update(sm3_blocks_x86, sm3_blocks_avx);
}
