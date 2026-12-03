// SPDX-License-Identifier: GPL-2.0-only
/*
 * Analog Devices ADSP Precision Clock Generator (PCG) driver
 *
 * Copyright (c) 2026 Analog Devices, Inc.
 *
 * ADSP SoCs' Digital Audio Interfaces (DAIs) feature PCG units for generating
 * serial audio clock pairs: a bit clock (named CLK) and a frame sync (named
 * FS). This auxiliary driver binds to a single DAI instance and controls all
 * PCG units of that DAI.
 *
 * Functionally the hardware looks something like this for a given PCG unit
 * (with various details omitted):
 *
 *             .-- PCGx -------------------------------.
 *             |                     enable [CLKEN]    |
 *   input   --|-+->                           v       |
 *   clock   --|-+-> [CLKSRC] ---> [CLKDIV] ------> pcg_clkX (PCG output)
 *   sources --|-+->   mux          divider            |
 *             | |                                     |
 *             | |                   enable [FSEN]     |
 *             | `--->                        v        |
 *             | `---> [FSSRC] ---> [FSDIV] ------> pcg_fsX (PCG output)
 *             | `--->   mux        divider            |
 *             `_______________________________________'
 *
 * Although the two clocks can be independently controlled, the hardware places
 * a few restrictions:
 *
 *  - only if CLKEN and FSEN control bits are written atomically
 *    in one register write can CLK and FS be synchronized
 *
 *  - moreover, FSDIV must be an integer multiple of CLKDIV, and
 *    the same input clock must be sourced, for synchronized clocks
 *
 *  - the hardware doesn't tolerate adjusting the dividers, or any
 *    other reprogramming of the clock, when its output is enabled
 *
 * Since the normal use-case is for digital audio where the two clocks really
 * should be synchronized, and since the clk API has no way of atomically
 * enabling two discrete clocks at once, the driver models the hardware as
 * follows:
 *
 *                                  ,--> pcg_clkX (divider)
 *   pcg_srcX (mux) --> pcg_gateX --+
 *                                  `--> pcg_fsX (divider)
 *
 * This means that preparing any one of the two output clocks will write CLKEN
 * and FSEN atomically to ensure synchronization. It also requires some small
 * checks to ensure that rate changes are denied even on an unprepared clock if
 * its sibling is prepared. And it means that the source selection muxes are
 * operated together. But otherwise, consumers are free to set whatever rates
 * they want.
 */

#include <linux/auxiliary_bus.h>
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/math.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regmap.h>

/*
 * Register field macros. The register offsets vary per PCG unit and are
 * specified below. The SYNC register is shared between two PCG units and the
 * fields here are unshifted bitmasks.
 */
#define PCG_CTL0_CLKEN		BIT(31)
#define PCG_CTL0_FSEN		BIT(30)
#define PCG_CTL0_FSDIV		GENMASK(19, 0)

#define PCG_CTL1_CLKSRC		BIT(31)
#define PCG_CTL1_FSSRC		BIT(30)
#define PCG_CTL1_CLKDIV		GENMASK(19, 0)

#define PCG_SYNC_CLKSRC		BIT(2)
#define PCG_SYNC_FSSRC		BIT(3)
#define PCG_SYNC_CLK_CLKINSEL	BIT(4)
#define PCG_SYNC_FS_CLKINSEL	BIT(5)
#define PCG_SYNC_CLK_FPCLKSEL	BIT(10)
#define PCG_SYNC_FS_FPCLKSEL	BIT(11)
#define PCG_SYNC_CLK_FP1CLKSEL	BIT(12)
#define PCG_SYNC_FS_FP1CLKSEL	BIT(13)

/*
 * Possible clock parents for a PCG unit. SYS_CLKIN is for SoCs where the CLKIN
 * of a PCG is fixed.
 */
enum adsp_pcg_src {
	ADSP_PCG_SRC_SYS_CLKIN,
	ADSP_PCG_SRC_SYS_CLKIN0,
	ADSP_PCG_SRC_SYS_CLKIN1,
	ADSP_PCG_SRC_SCLK0,
	ADSP_PCG_SRC_EXT,
	ADSP_PCG_SRC_FRACN0,
	ADSP_PCG_SRC_FRACN1,
	ADSP_PCG_SRC_NUM
};

/*
 * DT clock-names of the PCG units' clock sources. EXT is per unit and named by
 * its index within the DAI, e.g. "ext1" for unit D of DAI1.
 */
static const char *const adsp_pcg_src_names[ADSP_PCG_SRC_NUM] = {
	[ADSP_PCG_SRC_SYS_CLKIN] = "sys_clkin",
	[ADSP_PCG_SRC_SYS_CLKIN0] = "sys_clkin0",
	[ADSP_PCG_SRC_SYS_CLKIN1] = "sys_clkin1",
	[ADSP_PCG_SRC_SCLK0] = "sclk",
	[ADSP_PCG_SRC_FRACN0] = "fracnpll0",
	[ADSP_PCG_SRC_FRACN1] = "fracnpll1",
};

#define ADSP_PCG_MAX_DAIS	2

/**
 * struct adsp_pcg_unit_desc - static description of a PCG unit
 *
 * @ctl0: offset of the PCG_CTLx0 register for this unit
 * @ctl1: offset of the PCG_CTLx1 register for this unit
 * @sync: offset of the PCG_SYNCn register for this unit (shared among 2 units)
 * @shift: bit offset of this unit's fields in PCG_SYNCn
 * @letters: HRM letter of the unit on DAI0 and DAI1 (i.e. PCGA, PCGB, ...)
 */
struct adsp_pcg_unit_desc {
	unsigned int ctl0;
	unsigned int ctl1;
	unsigned int sync;
	unsigned int shift;
	char letters[ADSP_PCG_MAX_DAIS];
};

/**
 * struct adsp_pcg_info - per-SoC PCG information
 *
 * @num_units: number of units per PCG
 * @num_dais: number of DAIs
 * @srcs: array of possible PCG unit clock sources
 * @num_srcs: number of entries in @srcs
 */
struct adsp_pcg_info {
	unsigned int num_units;
	unsigned int num_dais;
	const enum adsp_pcg_src *srcs;
	u8 num_srcs;
};

struct adsp_pcg;

/**
 * struct adsp_pcg_unit - runtime state of a PCG unit
 *
 * @pcg: driver private data
 * @index: unit number within the DAI, 0 to 3
 * @letter: HRM letter of the unit, e.g. 'c' for unit 0 of DAI1
 * @desc: static description of the unit (register offsets, etc.)
 * @src: input source mux
 * @gate: joint enable of bit clock and frame sync, parent of @clk and @fs
 * @clk: bit clock output
 * @fs: frame sync output
 */
struct adsp_pcg_unit {
	struct adsp_pcg *pcg;
	unsigned int index;
	char letter;
	const struct adsp_pcg_unit_desc *desc;
	struct clk_hw src;
	struct clk_hw gate;
	struct clk_hw clk;
	struct clk_hw fs;
};

/**
 * struct adsp_pcg - driver private data
 *
 * @dev: device
 * @info: SoC description
 * @regmap: DAI regmap
 * @num_units: number of entries in @units
 * @units: PCG units
 */
struct adsp_pcg {
	struct device *dev;
	const struct adsp_pcg_info *info;
	struct regmap *regmap;
	unsigned int num_units;
	struct adsp_pcg_unit units[] __counted_by(num_units);
};

#define to_pcg_unit(_hw, _member) \
	container_of(_hw, struct adsp_pcg_unit, _member)

/*
 * Source mux
 */

#define PCG_CTL1_SRC		(PCG_CTL1_CLKSRC | PCG_CTL1_FSSRC)
#define PCG_SYNC_SRC		(PCG_SYNC_CLKSRC | PCG_SYNC_FSSRC)
#define PCG_SYNC_CLKINSEL	(PCG_SYNC_CLK_CLKINSEL | PCG_SYNC_FS_CLKINSEL)
#define PCG_SYNC_FPCLKSEL	(PCG_SYNC_CLK_FPCLKSEL | PCG_SYNC_FS_FPCLKSEL)
#define PCG_SYNC_FP1CLKSEL	(PCG_SYNC_CLK_FP1CLKSEL | PCG_SYNC_FS_FP1CLKSEL)
#define PCG_SYNC_SRC_ALL	(PCG_SYNC_SRC | \
				 PCG_SYNC_CLKINSEL | \
				 PCG_SYNC_FPCLKSEL | \
				 PCG_SYNC_FP1CLKSEL)

/**
 * struct adsp_pcg_src_regs - register encoding of a PCG unit source
 *
 * @ctl1: value of the PCG_CTLx1 source fields
 * @ctl1_mask: PCG_CTLx1 source fields which must match @ctl1
 * @sync: value of the PCG_SYNCn source fields, unshifted
 * @sync_mask: PCG_SYNCn source fields which must match @sync, unshifted
 */
struct adsp_pcg_src_regs {
	u32 ctl1;
	u32 ctl1_mask;
	u32 sync;
	u32 sync_mask;
};

/*
 * Register encoding of each source, according to the following truth table:
 *
 *                  CTL1                        SYNC
 *  Source      {CLK,FS}SRC  {CLK,FS}SRC  CLKINSEL  FPCLKSEL  FP1CLKSEL
 *  ----------  -----------  ------------------------------------------
 *  SYS_CLKIN        0            0          ~         ~          ~
 *  SYS_CLKIN0       0            0          0         ~          ~
 *  SYS_CLKIN1       0            0          1         ~          ~
 *  SCLK0            ~            1          ~         ~          ~
 *  EXT              1            0          ~         0          ~
 *  FRACN0           1            0          ~         1          0
 *  FRACN1           1            0          ~         1          1
 *
 * In the above table, ~ means "don't care": the field is not in the mask, so
 * it is ignored when reading the source and set to 0 when writing it. For SoCs
 * which do not implement certain fields (e.g. FPCLKSEL), the HRM says the
 * default value is 0 anyway.
 */
static const struct adsp_pcg_src_regs adsp_pcg_src_regs[ADSP_PCG_SRC_NUM] = {
	[ADSP_PCG_SRC_SYS_CLKIN] = {
		.ctl1 = 0,
		.ctl1_mask = PCG_CTL1_SRC,
		.sync = 0,
		.sync_mask = PCG_SYNC_SRC,
	},
	[ADSP_PCG_SRC_SYS_CLKIN0] = {
		.ctl1 = 0,
		.ctl1_mask = PCG_CTL1_SRC,
		.sync = 0,
		.sync_mask = PCG_SYNC_SRC | PCG_SYNC_CLKINSEL,
	},
	[ADSP_PCG_SRC_SYS_CLKIN1] = {
		.ctl1 = 0,
		.ctl1_mask = PCG_CTL1_SRC,
		.sync = PCG_SYNC_CLKINSEL,
		.sync_mask = PCG_SYNC_SRC | PCG_SYNC_CLKINSEL,
	},
	[ADSP_PCG_SRC_SCLK0] = {
		.sync = PCG_SYNC_SRC,
		.sync_mask = PCG_SYNC_SRC,
	},
	[ADSP_PCG_SRC_EXT] = {
		.ctl1 = PCG_CTL1_SRC,
		.ctl1_mask = PCG_CTL1_SRC,
		.sync = 0,
		.sync_mask = PCG_SYNC_SRC | PCG_SYNC_FPCLKSEL,
	},
	[ADSP_PCG_SRC_FRACN0] = {
		.ctl1 = PCG_CTL1_SRC,
		.ctl1_mask = PCG_CTL1_SRC,
		.sync = PCG_SYNC_FPCLKSEL,
		.sync_mask = PCG_SYNC_SRC | PCG_SYNC_FPCLKSEL |
			     PCG_SYNC_FP1CLKSEL,
	},
	[ADSP_PCG_SRC_FRACN1] = {
		.ctl1 = PCG_CTL1_SRC,
		.ctl1_mask = PCG_CTL1_SRC,
		.sync = PCG_SYNC_FPCLKSEL | PCG_SYNC_FP1CLKSEL,
		.sync_mask = PCG_SYNC_SRC | PCG_SYNC_FPCLKSEL |
			     PCG_SYNC_FP1CLKSEL,
	},
};

static u8 adsp_pcg_src_get_parent(struct clk_hw *hw)
{
	struct adsp_pcg_unit *unit = to_pcg_unit(hw, src);
	const struct adsp_pcg_info *info = unit->pcg->info;
	unsigned int ctl1 = 0;
	unsigned int sync = 0;
	int ret;

	ret = regmap_read(unit->pcg->regmap, unit->desc->ctl1, &ctl1);
	if (ret)
		goto err;

	ret = regmap_read(unit->pcg->regmap, unit->desc->sync, &sync);
	if (ret)
		goto err;

	sync >>= unit->desc->shift;

	for (u8 i = 0; i < info->num_srcs; i++) {
		enum adsp_pcg_src src = info->srcs[i];
		const struct adsp_pcg_src_regs *regs = &adsp_pcg_src_regs[src];

		if ((ctl1 & regs->ctl1_mask) == regs->ctl1 &&
		    (sync & regs->sync_mask) == regs->sync)
			return i;
	}

err:
	return info->num_srcs;
}

static int adsp_pcg_src_set_parent(struct clk_hw *hw, u8 index)
{
	struct adsp_pcg_unit *unit = to_pcg_unit(hw, src);
	const struct adsp_pcg_info *info = unit->pcg->info;
	const struct adsp_pcg_src_regs *regs;
	unsigned int shift = unit->desc->shift;
	int ret;

	if (index >= info->num_srcs)
		return -EINVAL;

	regs = &adsp_pcg_src_regs[info->srcs[index]];

	ret = regmap_update_bits(unit->pcg->regmap, unit->desc->ctl1,
				 PCG_CTL1_SRC, regs->ctl1);
	if (ret)
		return ret;

	ret = regmap_update_bits(unit->pcg->regmap, unit->desc->sync,
				 PCG_SYNC_SRC_ALL << shift,
				 regs->sync << shift);
	if (ret)
		return ret;

	return 0;
}

static const struct clk_ops adsp_pcg_src_ops = {
	.get_parent = adsp_pcg_src_get_parent,
	.set_parent = adsp_pcg_src_set_parent,
	.determine_rate = clk_hw_determine_rate_no_reparent,
};

/*
 * Gate
 */

static int adsp_pcg_gate_prepare(struct clk_hw *hw)
{
	struct adsp_pcg_unit *unit = to_pcg_unit(hw, gate);

	return regmap_set_bits(unit->pcg->regmap, unit->desc->ctl0,
			       PCG_CTL0_CLKEN | PCG_CTL0_FSEN);
}

static void adsp_pcg_gate_unprepare(struct clk_hw *hw)
{
	struct adsp_pcg_unit *unit = to_pcg_unit(hw, gate);
	unsigned long rate = clk_hw_get_rate(hw);

	regmap_clear_bits(unit->pcg->regmap, unit->desc->ctl0,
			  PCG_CTL0_CLKEN | PCG_CTL0_FSEN);

	/*
	 * The hardware requires us to wait at least one input clock period
	 * after disabling before reprogramming the unit.
	 */
	if (rate)
		fsleep(DIV_ROUND_UP(USEC_PER_SEC, rate));
}

static const struct clk_ops adsp_pcg_gate_ops = {
	.prepare = adsp_pcg_gate_prepare,
	.unprepare = adsp_pcg_gate_unprepare,
};

/* Common arguments for the clk-divider helpers for both CLKDIV and FSDIV */
#define PCG_DIV_WIDTH	20
#define PCG_DIV_FLAGS	(CLK_DIVIDER_ONE_BASED | \
			 CLK_DIVIDER_ALLOW_ZERO | \
			 CLK_DIVIDER_ROUND_CLOSEST)

static int adsp_pcg_div_determine_rate(struct clk_hw *hw,
				       struct clk_rate_request *req)
{
	struct adsp_pcg_unit *unit = to_pcg_unit(clk_hw_get_parent(hw), gate);
	unsigned int ctl0;
	int ret;

	/*
	 * CLK and FS share a common gate hw to ensure synchronicity, and the
	 * hardware doesn't tolerate reprogramming of a divider when the
	 * corresponding clock is running. That is, preparing one clock in
	 * software will enable both clocks in hardware. Since the two clock are
	 * siblings of one another, the clk core doesn't provide any protection
	 * against reprogramming of an unprepared clock even though its sibling
	 * might be prepared. Check the state of the CLK/FS enable register
	 * fields and reject such attempts if the hardware clocks are already
	 * running.
	 */
	ret = regmap_read(unit->pcg->regmap, unit->desc->ctl0, &ctl0);
	if (ret)
		return ret;

	if (ctl0 & (PCG_CTL0_CLKEN | PCG_CTL0_FSEN))
		return -EBUSY;

	return divider_determine_rate(hw, req, NULL, PCG_DIV_WIDTH,
				      PCG_DIV_FLAGS);
}

/*
 * Bit clock (CLK)
 */

static unsigned long adsp_pcg_clk_recalc_rate(struct clk_hw *hw,
					       unsigned long parent_rate)
{
	struct adsp_pcg_unit *unit = to_pcg_unit(hw, clk);
	unsigned int ctl1;
	int ret;

	ret = regmap_read(unit->pcg->regmap, unit->desc->ctl1, &ctl1);
	if (ret)
		return 0;

	return divider_recalc_rate(hw, parent_rate,
				   FIELD_GET(PCG_CTL1_CLKDIV, ctl1), NULL,
				   PCG_DIV_FLAGS, PCG_DIV_WIDTH);
}

static int adsp_pcg_clk_set_rate(struct clk_hw *hw, unsigned long rate,
				  unsigned long parent_rate)
{
	struct adsp_pcg_unit *unit = to_pcg_unit(hw, clk);
	int div;
	int ret;

	div = divider_get_val(rate, parent_rate, NULL, PCG_DIV_WIDTH,
			      PCG_DIV_FLAGS);
	if (div < 0)
		return div;

	ret = regmap_update_bits(unit->pcg->regmap, unit->desc->ctl1,
				 PCG_CTL1_CLKDIV,
				 FIELD_PREP(PCG_CTL1_CLKDIV, div));
	if (ret)
		return ret;

	return 0;
}

static const struct clk_ops adsp_pcg_clk_ops = {
	.recalc_rate = adsp_pcg_clk_recalc_rate,
	.determine_rate = adsp_pcg_div_determine_rate,
	.set_rate = adsp_pcg_clk_set_rate,
};

/*
 * Frame sync (FS)
 */

static unsigned long adsp_pcg_fs_recalc_rate(struct clk_hw *hw,
						unsigned long parent_rate)
{
	struct adsp_pcg_unit *unit = to_pcg_unit(hw, fs);
	unsigned int ctl0;
	int ret;

	ret = regmap_read(unit->pcg->regmap, unit->desc->ctl0, &ctl0);
	if (ret)
		return 0;

	return divider_recalc_rate(hw, parent_rate,
				   FIELD_GET(PCG_CTL0_FSDIV, ctl0), NULL,
				   PCG_DIV_FLAGS, PCG_DIV_WIDTH);
}

static int adsp_pcg_fs_set_rate(struct clk_hw *hw, unsigned long rate,
				   unsigned long parent_rate)
{
	struct adsp_pcg_unit *unit = to_pcg_unit(hw, fs);
	int div;
	int ret;

	div = divider_get_val(rate, parent_rate, NULL, PCG_DIV_WIDTH,
			      PCG_DIV_FLAGS);
	if (div < 0)
		return div;

	ret = regmap_update_bits(unit->pcg->regmap, unit->desc->ctl0,
				 PCG_CTL0_FSDIV,
				 FIELD_PREP(PCG_CTL0_FSDIV, div));
	if (ret)
		return ret;

	return 0;
}

static const struct clk_ops adsp_pcg_fs_ops = {
	.recalc_rate = adsp_pcg_fs_recalc_rate,
	.determine_rate = adsp_pcg_div_determine_rate,
	.set_rate = adsp_pcg_fs_set_rate,
};

static int adsp_pcg_hw_register(struct device *dev, struct clk_hw *hw,
				struct clk_init_data *init, char letter,
				const char *prefix)
{
	char name[sizeof("pcg_gateX")];

	snprintf(name, sizeof(name), "pcg_%s%c", prefix, letter);
	init->name = name;
	hw->init = init;

	return devm_clk_hw_register(dev, hw);
}

static int adsp_pcg_register_unit(struct adsp_pcg_unit *unit)
{
	struct device *dev = unit->pcg->dev;
	const struct adsp_pcg_info *info = unit->pcg->info;
	char ext_name[sizeof("extN")];
	struct clk_parent_data src_parents[ADSP_PCG_SRC_NUM] = { };
	const struct clk_hw *gate_parent = &unit->src;
	const struct clk_hw *div_parent = &unit->gate;
	struct clk_init_data src_init = {
		.ops = &adsp_pcg_src_ops,
		.parent_data = src_parents,
		.num_parents = info->num_srcs,
		.flags = CLK_SET_PARENT_GATE,
	};
	struct clk_init_data gate_init = {
		.ops = &adsp_pcg_gate_ops,
		.parent_hws = &gate_parent,
		.num_parents = 1,
	};
	struct clk_init_data clk_init = {
		.ops = &adsp_pcg_clk_ops,
		.parent_hws = &div_parent,
		.num_parents = 1,
		.flags = CLK_SET_RATE_GATE,
	};
	struct clk_init_data fs_init = {
		.ops = &adsp_pcg_fs_ops,
		.parent_hws = &div_parent,
		.num_parents = 1,
		.flags = CLK_SET_RATE_GATE,
	};
	int ret;

	/*
	 * Set up the parents for the src mux. Each unit PCGx has its own
	 * external input, routed to PCG_EXTCLKx_I via the SRU. Although the
	 * PCGs are alphabetically named, the DT bindings expect a numerical
	 * "ext1" for DAI0's PCGB unit.
	 */
	snprintf(ext_name, sizeof(ext_name), "ext%u", unit->index);

	for (u8 i = 0; i < info->num_srcs; i++) {
		enum adsp_pcg_src src = info->srcs[i];

		if (src == ADSP_PCG_SRC_EXT)
			src_parents[i].fw_name = ext_name;
		else
			src_parents[i].fw_name = adsp_pcg_src_names[src];
	}

	ret = adsp_pcg_hw_register(dev, &unit->src, &src_init, unit->letter,
				   "src");
	if (ret)
		return ret;

	ret = adsp_pcg_hw_register(dev, &unit->gate, &gate_init, unit->letter,
				   "gate");
	if (ret)
		return ret;

	ret = adsp_pcg_hw_register(dev, &unit->clk, &clk_init, unit->letter,
				   "clk");
	if (ret)
		return ret;

	ret = adsp_pcg_hw_register(dev, &unit->fs, &fs_init, unit->letter,
				   "fs");
	if (ret)
		return ret;

	return 0;
}

/* Clock hws exposed per unit, aligned with the DAI devicetree bindings */
enum {
	ADSP_PCG_ID_SRC,
	ADSP_PCG_ID_CLK,
	ADSP_PCG_ID_FS,
	ADSP_PCG_ID_COUNT
};

static struct clk_hw *adsp_pcg_of_clk_get(struct of_phandle_args *clkspec,
					  void *data)
{
	struct adsp_pcg *pcg = data;
	struct adsp_pcg_unit *unit = NULL;
	unsigned int id;
	char letter;

	if (clkspec->args_count != 1)
		return ERR_PTR(-EINVAL);

	/*
	 * The bindings' clock ID macros are letter-based to match the SoC HRM
	 * and SRU signal descriptions, enumerated sequentially per unit
	 * (letter) per hw. Since the letters don't map linearly into a given
	 * PCG, we decode the letter below and use it to look up the
	 * corresponding unit.
	 */
	id = clkspec->args[0];
	letter = 'a' + id / ADSP_PCG_ID_COUNT;

	for (unsigned int i = 0; i < pcg->num_units; i++) {
		if (pcg->units[i].letter == letter) {
			unit = &pcg->units[i];
			break;
		}
	}

	if (!unit)
		return ERR_PTR(-EINVAL);

	switch (id % ADSP_PCG_ID_COUNT) {
	case ADSP_PCG_ID_SRC:
		return &unit->src;
	case ADSP_PCG_ID_CLK:
		return &unit->clk;
	case ADSP_PCG_ID_FS:
	default:
		return &unit->fs;
	}
}

static const struct adsp_pcg_unit_desc adsp_pcg_unit_descs[];
static const struct of_device_id adsp_pcg_of_match[];

static int adsp_pcg_probe(struct auxiliary_device *adev,
			  const struct auxiliary_device_id *id)
{
	struct device *dev = &adev->dev;
	const struct of_device_id *match;
	const struct adsp_pcg_info *info;
	struct adsp_pcg *pcg;
	int ret;

	match = of_match_node(adsp_pcg_of_match, dev->of_node);
	if (!match)
		return -ENODEV;

	info = match->data;
	if (adev->id >= info->num_dais)
		return -EINVAL;

	pcg = devm_kzalloc(dev, struct_size(pcg, units, info->num_units),
			   GFP_KERNEL);
	if (!pcg)
		return -ENOMEM;

	pcg->dev = dev;
	pcg->info = info;
	pcg->num_units = info->num_units;

	pcg->regmap = dev_get_regmap(dev->parent, NULL);
	if (!pcg->regmap)
		return -ENODEV;

	for (unsigned int i = 0; i < pcg->num_units; i++) {
		struct adsp_pcg_unit *unit = &pcg->units[i];

		unit->pcg = pcg;
		unit->index = i;
		unit->desc = &adsp_pcg_unit_descs[i];
		unit->letter = unit->desc->letters[adev->id];

		ret = adsp_pcg_register_unit(unit);
		if (ret)
			return ret;
	}

	return devm_of_clk_add_hw_provider(dev, adsp_pcg_of_clk_get, pcg);
}

#define ADSP_PCG_UNIT(_ctl0, _ctl1, _sync, _shift, _dai0, _dai1) \
	{                                                        \
		.ctl0 = _ctl0,                                   \
		.ctl1 = _ctl1,                                   \
		.sync = _sync,                                   \
		.shift = _shift,                                 \
		.letters = { _dai0, _dai1 },                     \
	}

static const struct adsp_pcg_unit_desc adsp_pcg_unit_descs[] = {
	/*            ctl0   ctl1   sync   shift  DAI0  DAI1 */
	ADSP_PCG_UNIT(0x300, 0x304, 0x314, 0,     'a',  'c'),
	ADSP_PCG_UNIT(0x308, 0x30c, 0x314, 16,    'b',  'd'),
	ADSP_PCG_UNIT(0x318, 0x31c, 0x32c, 0,     'e',  'g'),
	ADSP_PCG_UNIT(0x320, 0x324, 0x32c, 16,    'f',  'h'),
};

static const enum adsp_pcg_src adsp_sc573_pcg_srcs[] = {
	ADSP_PCG_SRC_SYS_CLKIN0,
	ADSP_PCG_SRC_SYS_CLKIN1,
	ADSP_PCG_SRC_SCLK0,
	ADSP_PCG_SRC_EXT,
};

static const struct adsp_pcg_info adsp_sc573_pcg_info = {
	.num_units = 2,
	.num_dais = 1,
	.srcs = adsp_sc573_pcg_srcs,
	.num_srcs = ARRAY_SIZE(adsp_sc573_pcg_srcs),
};

static const enum adsp_pcg_src adsp_sc589_pcg_srcs[] = {
	ADSP_PCG_SRC_SYS_CLKIN,
	ADSP_PCG_SRC_SCLK0,
	ADSP_PCG_SRC_EXT,
};

static const struct adsp_pcg_info adsp_sc589_pcg_info = {
	.num_units = 2,
	.num_dais = 2,
	.srcs = adsp_sc589_pcg_srcs,
	.num_srcs = ARRAY_SIZE(adsp_sc589_pcg_srcs),
};

static const enum adsp_pcg_src adsp_sc598_pcg_srcs[] = {
	ADSP_PCG_SRC_SYS_CLKIN0,
	ADSP_PCG_SRC_SYS_CLKIN1,
	ADSP_PCG_SRC_SCLK0,
	ADSP_PCG_SRC_EXT,
};

static const struct adsp_pcg_info adsp_sc598_pcg_info = {
	.num_units = 4,
	.num_dais = 2,
	.srcs = adsp_sc598_pcg_srcs,
	.num_srcs = ARRAY_SIZE(adsp_sc598_pcg_srcs),
};

static const enum adsp_pcg_src adsp_sc846_pcg_srcs[] = {
	ADSP_PCG_SRC_SYS_CLKIN0,
	ADSP_PCG_SRC_SYS_CLKIN1,
	ADSP_PCG_SRC_SCLK0,
	ADSP_PCG_SRC_EXT,
	ADSP_PCG_SRC_FRACN0,
	ADSP_PCG_SRC_FRACN1,
};

static const struct adsp_pcg_info adsp_sc846_pcg_info = {
	.num_units = 4,
	.num_dais = 2,
	.srcs = adsp_sc846_pcg_srcs,
	.num_srcs = ARRAY_SIZE(adsp_sc846_pcg_srcs),
};

/* Matched against the DAI node, which the auxiliary device shares */
static const struct of_device_id adsp_pcg_of_match[] = {
	{ .compatible = "adi,adsp-sc573-dai", .data = &adsp_sc573_pcg_info },
	{ .compatible = "adi,adsp-sc589-dai", .data = &adsp_sc589_pcg_info },
	{ .compatible = "adi,adsp-sc598-dai", .data = &adsp_sc598_pcg_info },
	{ .compatible = "adi,adsp-sc846-dai", .data = &adsp_sc846_pcg_info },
	{ }
};

static const struct auxiliary_device_id adsp_pcg_id_table[] = {
	{ .name = "adsp_dai.pcg" },
	{ }
};
MODULE_DEVICE_TABLE(auxiliary, adsp_pcg_id_table);

static struct auxiliary_driver adsp_pcg_driver = {
	.probe = adsp_pcg_probe,
	.id_table = adsp_pcg_id_table,
};
module_auxiliary_driver(adsp_pcg_driver);

MODULE_AUTHOR("Alvin Šipraga <alvin.sipraga@analog.com>");
MODULE_DESCRIPTION("ADI ADSP PCG driver");
MODULE_LICENSE("GPL");
