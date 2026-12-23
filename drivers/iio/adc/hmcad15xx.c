// SPDX-License-Identifier: GPL-2.0+
/*
 * HMCAD15XX Analog to digital converters driver
 *
 * Copyright 2025 Analog Devices Inc.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/math64.h>
#include <linux/units.h>
#include <linux/spi/spi.h>
#include <linux/dma-mapping.h>
#include <linux/dmaengine.h>
#include <linux/gpio/driver.h>
#include <linux/regulator/consumer.h>

#include <linux/iio/iio.h>
#include <linux/iio/sysfs.h>
#include <linux/iio/buffer.h>
#include <linux/iio/buffer_impl.h>
#include <linux/iio/buffer-dma.h>
#include <linux/iio/buffer-dmaengine.h>

#include "cf_axi_adc.h"

/* HMCAD15XX register addresses */
#define HMCAD15XX_REG_RST		0x00
#define HMCAD15XX_REG_PD		0x0F
#define HMCAD15XX_REG_TEST_PATTERN	0x25
#define HMCAD15XX_REG_BITS_CUSTOM1	0x26
#define HMCAD15XX_REG_OPERATION_MODE	0x31
#define HMCAD15XX_REG_INP_SEL_ADC1_ADC2	0x3A
#define HMCAD15XX_REG_INP_SEL_ADC3_ADC4	0x3B
#define HMCAD15XX_REG_PHASE_DDR		0x42
#define HMCAD15XX_REG_BTC_MODE		0x46
#define HMCAD15XX_REG_LVDS_OUTPUT_MODE	0x53

/* HMCAD15XX_REG_RST (0x00) */
#define HMCAD15XX_RST_SW_RESET		0x0001

/* HMCAD15XX_REG_PD (0x0F) */
#define HMCAD15XX_PD_MSK		BIT(9)
#define HMCAD15XX_PD_POWER_DOWN		BIT(9)
#define HMCAD15XX_PD_POWER_UP		0

/* HMCAD15XX_REG_TEST_PATTERN (0x25) */
#define HMCAD15XX_TEST_PATTERN_MSK	GENMASK(6, 4)
#define HMCAD15XX_SINGLE_CUSTOM_PAT	BIT(4)

/*
 * IDELAY calibration
 * The ADC outputs a constant custom pattern, the HDL lane checker compares
 * every assembled lane word against the expected value written in
 * ADI_REG_ADC_CONFIG_CTRL[15:0]. Lane errors are reported through the
 * channel status registers: lane 2c in ADI_PN_ERR and lane 2c + 1 in
 * ADI_PN_OOS of channel c. Lane 8 is the frame clock.
 * Both bytes of the pattern are equal, so the expected lane word is the same
 * on all lanes for 8-bit and dual 8-bit LVDS output too.
 */
#define HMCAD15XX_REG_HDL_CHK_PATTERN	0x008C	/* ADC_CONFIG_CTRL */
#define HMCAD15XX_CAL_PATTERN		0xB4B4
#define HMCAD15XX_NUM_DATA_LANES	8
#define HMCAD15XX_FRAME_LANE		8
#define HMCAD15XX_NUM_TAPS		32

/* HMCAD15XX_REG_PHASE_DDR (0x42) */
#define HMCAD15XX_PHASE_DDR_MSK		GENMASK(15, 0)

/* HMCAD15XX_REG_LVDS_OUTPUT_MODE (0x53) */
#define HMCAD15XX_LVDS_OUTPUT_MODE_MSK		GENMASK(2, 0)
#define HMCAD15XX_LVDS_OUTPUT_8BIT		0x0
#define HMCAD15XX_LVDS_OUTPUT_12BIT		0x1
#define HMCAD15XX_LVDS_OUTPUT_16BIT		0x3
#define HMCAD15XX_LVDS_OUTPUT_DUAL_8BIT		0x4
#define HMCAD15XX_LVDS_OUTPUT_14BIT		0x5

/* HMCAD15XX_REG_OPERATION_MODE (0x31) - combined high_speed + clk_divide */
/* HMCAD1511: D[2:0]=channel_num (1/2/4), D[9:8]=clk_divide */
/* HMCAD1520: D[2:0]=high_speed_mode, D[3]=precision_mode, D[9:8]=clk_divide */
#define HMCAD15XX_OP_MODE_MSK			(GENMASK(9, 8) | GENMASK(2, 0))
#define HMCAD1520_OP_MODE_MSK			(GENMASK(9, 8) | GENMASK(3, 0))
#define HMCAD15XX_OP_MODE_CLK_DIV_MSK		GENMASK(9, 8)
#define HMCAD15XX_OP_MODE_SINGLE_CH		0x0001
#define HMCAD15XX_OP_MODE_DUAL_CH		0x0102
#define HMCAD15XX_OP_MODE_QUAD_CH		0x0204
/* HMCAD1520 14-bit precision: precision_mode=1, high_speed_mode=0, clk_divide=8 */
#define HMCAD1520_OP_MODE_PRECISION		0x0308

/* HMCAD15XX_REG_INP_SEL */
#define HMCAD15XX_INP_SEL_ADC1_MSK		GENMASK(4, 1)
#define HMCAD15XX_INP_SEL_ADC2_MSK		GENMASK(12, 9)

#define HMCAD15XX_ADC_1_3_GET_SEL(x)	(__builtin_ctz(((x) & HMCAD15XX_INP_SEL_ADC1_MSK) >> 1))
#define HMCAD15XX_ADC_2_4_GET_SEL(x)	(__builtin_ctz(((x) & HMCAD15XX_INP_SEL_ADC2_MSK) >> 9))

#define HMCAD15XX_INP_1_3_SEL(x)	(((1 << (x)) & 0xf) << 1)
#define HMCAD15XX_INP_2_4_SEL(x)	(((1 << (x)) & 0xf) << 9)

/* HMCAD15XX_REG_BTC_MODE (0x46) */
#define HMCAD15XX_BTC_MODE_MSK			BIT(2)
#define HMCAD15XX_BTC_MODE_TWOS_COMPLEMENT	BIT(2)
#define HMCAD15XX_BTC_MODE_OFFSET_BINARY	0

/* Output mode for AXI ADC converter */
#define HMCAD15XX_OUTPUT_MODE_OFFSET_BINARY	0x00

enum hmcad15xx_clk_div {
	CLK_DIV_1 = 0,
	CLK_DIV_2 = 1,
	CLK_DIV_4 = 2,
	CLK_DIV_8 = 3,
};

enum hmcad15xx_input_select {
	IP1_IN1,
	IP2_IN2,
	IP3_IN3,
	IP4_IN4
};

/* Width of the LVDS output word, selected through lvds_output_mode (0x53) */
enum hmcad15xx_lvds_mode {
	LVDS_8BIT,
	LVDS_12BIT,
	LVDS_14BIT,
	LVDS_16BIT,
	LVDS_DUAL_8BIT,
	LVDS_NUM_MODES
};

/* Columns of the maximum sampling rate table (datasheet Table 17) */
enum hmcad15xx_op_mode {
	OP_HS_SINGLE,
	OP_HS_DUAL,
	OP_HS_QUAD,
	OP_PRECISION,
	OP_NUM_MODES
};

struct hmcad15xx_lvds_info {
	unsigned int reg_val;		/* lvds_output_mode<2:0> */
	unsigned int hdl_res;		/* HDL resolution field */
	bool hdl_lvds16;
	/* Maximum sampling rate in Hz, 0 if the combination is not valid */
	unsigned long max_rate[OP_NUM_MODES];
};

static const struct hmcad15xx_lvds_info hmcad15xx_lvds_info[LVDS_NUM_MODES] = {
	[LVDS_8BIT] = {
		.reg_val = HMCAD15XX_LVDS_OUTPUT_8BIT,
		.hdl_res = 0,
		.max_rate = { 1000000000, 500000000, 250000000, 0 },
	},
	[LVDS_12BIT] = {
		.reg_val = HMCAD15XX_LVDS_OUTPUT_12BIT,
		.hdl_res = 2,
		.max_rate = { 660000000, 330000000, 165000000, 82500000 },
	},
	[LVDS_14BIT] = {
		.reg_val = HMCAD15XX_LVDS_OUTPUT_14BIT,
		.hdl_res = 3,
		.max_rate = { 560000000, 280000000, 140000000, 70000000 },
	},
	[LVDS_16BIT] = {
		.reg_val = HMCAD15XX_LVDS_OUTPUT_16BIT,
		.hdl_res = 2,
		.hdl_lvds16 = true,
		.max_rate = { 500000000, 250000000, 125000000, 62500000 },
	},
	[LVDS_DUAL_8BIT] = {
		.reg_val = HMCAD15XX_LVDS_OUTPUT_DUAL_8BIT,
		.hdl_res = 1,
		.max_rate = { 0, 0, 0, 125000000 },
	},
};

static const int hmcad15xx_clk_div_value[] = {
	[CLK_DIV_1] = 1,
	[CLK_DIV_2] = 2,
	[CLK_DIV_4] = 4,
	[CLK_DIV_8] = 8,
};

struct hmcad15xx_state {
	struct spi_device *spi;
	struct clk *clk;
	/* Protects against concurrent register access */
	struct mutex lock;
	struct gpio_desc *gpio_reset;
	struct gpio_desc *gpio_pd;
	unsigned long regs_hw[86];
	enum hmcad15xx_clk_div clk_div;
	unsigned int en_channels;
	unsigned int pol_mask;
	enum hmcad15xx_lvds_mode lvds_mode;
	bool precision;
	unsigned int data_bits;
	const struct axiadc_chip_info *chip_info;
	__be32 d32;
};

static bool hmcad15xx_has_axi_adc(struct device *dev)
{
	return device_property_present(dev, "spibus-connected");
}

static struct hmcad15xx_state *hmcad15xx_get_data(struct iio_dev *indio_dev)
{
	struct axiadc_converter *conv;

	if (hmcad15xx_has_axi_adc(&indio_dev->dev)) {
		conv = iio_device_get_drvdata(indio_dev);
		return conv->phy;
	} else {
		return iio_priv(indio_dev);
	}
}

static int hmcad15xx_spi_reg_read(struct hmcad15xx_state *st, unsigned int addr,
				  unsigned int *val)
{
	*val = st->regs_hw[addr];
	return 0;
}

static int hmcad15xx_spi_reg_write(struct hmcad15xx_state *st,
				   unsigned int addr, unsigned int val)
{
	st->d32 = cpu_to_be32(((addr & 0xFF) << 24) | ((val & 0xFFFF) << 8));
	st->regs_hw[addr] = val;
	return spi_write(st->spi, &st->d32, sizeof(st->d32));
}

static int hmcad15xx_spi_write_mask(struct hmcad15xx_state *st,
				    unsigned int addr, unsigned long mask,
				    unsigned int val)
{
	unsigned int regval;
	int ret;

	ret = hmcad15xx_spi_reg_read(st, addr, &regval);
	if (ret < 0)
		return ret;

	regval &= ~mask;
	regval |= val;

	return hmcad15xx_spi_reg_write(st, addr, regval);
}

static int hmcad15xx_reg_access(struct iio_dev *indio_dev, unsigned int reg,
				unsigned int writeval, unsigned int *readval)
{
	struct hmcad15xx_state *st = hmcad15xx_get_data(indio_dev);
	int ret;

	mutex_lock(&st->lock);
	if (readval) {
		ret = hmcad15xx_spi_reg_read(st, reg, readval);
		if (ret < 0)
			goto exit;
		ret = 0;
	} else {
		ret = hmcad15xx_spi_reg_write(st, reg, writeval);
	}
exit:
	mutex_unlock(&st->lock);
	return ret;
}

static int hmcad15xx_set_input_select(struct iio_dev *dev,
				      const struct iio_chan_spec *chan,
				      unsigned int mode)
{
	struct hmcad15xx_state *st = hmcad15xx_get_data(dev);

	switch (chan->channel) {
	case 0:
		return hmcad15xx_spi_write_mask(st, HMCAD15XX_REG_INP_SEL_ADC1_ADC2,
						HMCAD15XX_INP_SEL_ADC1_MSK,
						HMCAD15XX_INP_1_3_SEL(mode));
	case 1:
		return hmcad15xx_spi_write_mask(st, HMCAD15XX_REG_INP_SEL_ADC1_ADC2,
						HMCAD15XX_INP_SEL_ADC2_MSK,
						HMCAD15XX_INP_2_4_SEL(mode));
	case 2:
		return hmcad15xx_spi_write_mask(st, HMCAD15XX_REG_INP_SEL_ADC3_ADC4,
						HMCAD15XX_INP_SEL_ADC1_MSK,
						HMCAD15XX_INP_1_3_SEL(mode));
	case 3:
		return hmcad15xx_spi_write_mask(st, HMCAD15XX_REG_INP_SEL_ADC3_ADC4,
						HMCAD15XX_INP_SEL_ADC2_MSK,
						HMCAD15XX_INP_2_4_SEL(mode));
	default:
		return -EINVAL;
	}
}

static int hmcad15xx_get_input_select(struct iio_dev *dev,
				      const struct iio_chan_spec *chan)
{
	struct hmcad15xx_state *st = hmcad15xx_get_data(dev);
	unsigned int regval;
	int ret;

	switch (chan->channel) {
	case 0:
		ret = hmcad15xx_spi_reg_read(st, HMCAD15XX_REG_INP_SEL_ADC1_ADC2, &regval);
		if (ret < 0)
			return ret;
		return HMCAD15XX_ADC_1_3_GET_SEL(regval);
	case 1:
		ret = hmcad15xx_spi_reg_read(st, HMCAD15XX_REG_INP_SEL_ADC1_ADC2, &regval);
		if (ret < 0)
			return ret;
		return HMCAD15XX_ADC_2_4_GET_SEL(regval);
	case 2:
		ret = hmcad15xx_spi_reg_read(st, HMCAD15XX_REG_INP_SEL_ADC3_ADC4, &regval);
		if (ret < 0)
			return ret;
		return HMCAD15XX_ADC_1_3_GET_SEL(regval);
	case 3:
		ret = hmcad15xx_spi_reg_read(st, HMCAD15XX_REG_INP_SEL_ADC3_ADC4, &regval);
		if (ret < 0)
			return ret;
		return HMCAD15XX_ADC_2_4_GET_SEL(regval);
	default:
		return -EINVAL;
	}
}

static const char * const hmcad15xx_input_select_iio_enum[] = {
	[IP1_IN1] = "IP1_IN1",
	[IP2_IN2] = "IP2_IN2",
	[IP3_IN3] = "IP3_IN3",
	[IP4_IN4] = "IP4_IN4"
};

static const struct iio_enum hmcad15xx_input_select_enum = {
	.items = hmcad15xx_input_select_iio_enum,
	.num_items = ARRAY_SIZE(hmcad15xx_input_select_iio_enum),
	.set = hmcad15xx_set_input_select,
	.get = hmcad15xx_get_input_select,
};

static ssize_t hmcad15xx_scale(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	const struct iio_chan_spec *chan = &indio_dev->channels[0];
	u64 scale;

	scale = div64_ul(1000000, BIT(chan->scan_type.realbits));
	return scnprintf(buf, PAGE_SIZE, "0.%012llu\n", scale);
}

static IIO_DEVICE_ATTR(in_voltage_scale, 0444, hmcad15xx_scale, NULL, 0);

/* Same power-down sequence as in probe(), required after a mode change. */
static int hmcad15xx_set_power_down(struct hmcad15xx_state *st, bool power_down)
{
	int ret;

	if (st->gpio_pd) {
		gpiod_set_value_cansleep(st->gpio_pd, power_down);
		fsleep(power_down ? 1660 : 2000);
		return 0;
	}

	ret = hmcad15xx_spi_write_mask(st, HMCAD15XX_REG_PD, HMCAD15XX_PD_MSK,
				       power_down ? HMCAD15XX_PD_POWER_DOWN :
						    HMCAD15XX_PD_POWER_UP);
	if (ret < 0)
		return ret;

	fsleep(power_down ? 100 : 2000);

	return 0;
}

static unsigned long hmcad15xx_max_rate(struct hmcad15xx_state *st)
{
	enum hmcad15xx_op_mode op;

	if (st->precision)
		op = OP_PRECISION;
	else if (st->en_channels == 1)
		op = OP_HS_SINGLE;
	else if (st->en_channels == 2)
		op = OP_HS_DUAL;
	else
		op = OP_HS_QUAD;

	return hmcad15xx_lvds_info[st->lvds_mode].max_rate[op];
}

/* Expected lane word for HMCAD15XX_CAL_PATTERN, MSB aligned in 16 bits */
static unsigned int hmcad15xx_cal_expected(struct hmcad15xx_state *st)
{
	switch (st->lvds_mode) {
	case LVDS_12BIT:
		return HMCAD15XX_CAL_PATTERN & GENMASK(15, 4);
	case LVDS_14BIT:
		return HMCAD15XX_CAL_PATTERN & GENMASK(15, 2);
	default:
		return HMCAD15XX_CAL_PATTERN;
	}
}

/* Precision mode with 12/14/16-bit LVDS output only uses the A (even) lanes */
static unsigned int hmcad15xx_cal_lanes(struct hmcad15xx_state *st)
{
	if (st->precision && st->lvds_mode != LVDS_DUAL_8BIT)
		return 0x55;

	return GENMASK(HMCAD15XX_NUM_DATA_LANES - 1, 0);
}

/* Returns the mask of data lanes that received the pattern without errors */
static unsigned int hmcad15xx_cal_check(struct axiadc_state *axiadc_st)
{
	unsigned int err = 0, stat, c;

	/* Clear twice, a status transfer may still be in flight */
	for (c = 0; c < HMCAD15XX_NUM_DATA_LANES / 2; c++)
		axiadc_write(axiadc_st, ADI_REG_CHAN_STATUS(c),
			     ADI_PN_ERR | ADI_PN_OOS);
	fsleep(200);
	for (c = 0; c < HMCAD15XX_NUM_DATA_LANES / 2; c++)
		axiadc_write(axiadc_st, ADI_REG_CHAN_STATUS(c),
			     ADI_PN_ERR | ADI_PN_OOS);
	fsleep(1000);

	for (c = 0; c < HMCAD15XX_NUM_DATA_LANES / 2; c++) {
		stat = axiadc_read(axiadc_st, ADI_REG_CHAN_STATUS(c));
		if (stat & ADI_PN_ERR)
			err |= BIT(2 * c);
		if (stat & ADI_PN_OOS)
			err |= BIT(2 * c + 1);
	}

	return ~err & GENMASK(HMCAD15XX_NUM_DATA_LANES - 1, 0);
}

/* Center of the longest run of taps where ok[] is true, -1 if none */
static int hmcad15xx_cal_center(const bool *ok)
{
	int tap, start = -1, best_start = -1, best_len = 0;

	for (tap = 0; tap <= HMCAD15XX_NUM_TAPS; tap++) {
		if (tap < HMCAD15XX_NUM_TAPS && ok[tap]) {
			if (start < 0)
				start = tap;
			continue;
		}
		if (start >= 0 && tap - start > best_len) {
			best_len = tap - start;
			best_start = start;
		}
		start = -1;
	}

	if (!best_len)
		return -1;

	return best_start + best_len / 2;
}

static void hmcad15xx_cal_set_taps(struct axiadc_state *axiadc_st,
				   unsigned int lanes, unsigned int tap)
{
	unsigned int lane;

	for (lane = 0; lane <= HMCAD15XX_FRAME_LANE; lane++)
		if (lanes & BIT(lane))
			axiadc_idelay_set(axiadc_st, lane, tap);
	fsleep(100);
}

/*
 * Per lane IDELAY calibration, called with st->lock held.
 * Step 1: sweep all lanes, frame clock included, with a common tap and pick
 *         the frame clock tap in the middle of the window where most lanes
 *         are error free.
 * Step 2: keep the frame clock tap, sweep the data lanes and set each one
 *         to the middle of its own error free window.
 * On failure the previous taps are restored.
 */
static int hmcad15xx_calibrate(struct iio_dev *indio_dev,
			       struct hmcad15xx_state *st)
{
	struct axiadc_state *axiadc_st = iio_priv(indio_dev);
	struct device *dev = &st->spi->dev;
	unsigned int used = hmcad15xx_cal_lanes(st);
	unsigned int saved_taps[HMCAD15XX_FRAME_LANE + 1];
	unsigned int pass[HMCAD15XX_NUM_TAPS];
	unsigned int saved_btc, saved_pat, saved_custom;
	unsigned int tap, lane, max_cnt = 0, lanes_ok = 0;
	int frame_tap, lane_tap[HMCAD15XX_NUM_DATA_LANES];
	bool ok[HMCAD15XX_NUM_TAPS];
	int ret;

	for (lane = 0; lane <= HMCAD15XX_FRAME_LANE; lane++)
		saved_taps[lane] = axiadc_read(axiadc_st, ADI_REG_DELAY(lane)) &
				   GENMASK(4, 0);

	saved_btc = st->regs_hw[HMCAD15XX_REG_BTC_MODE];
	saved_pat = st->regs_hw[HMCAD15XX_REG_TEST_PATTERN];
	saved_custom = st->regs_hw[HMCAD15XX_REG_BITS_CUSTOM1];

	/* The pattern goes through the BTC conversion, use offset binary */
	ret = hmcad15xx_spi_write_mask(st, HMCAD15XX_REG_BTC_MODE,
				       HMCAD15XX_BTC_MODE_MSK,
				       HMCAD15XX_BTC_MODE_OFFSET_BINARY);
	if (ret)
		goto restore;
	ret = hmcad15xx_spi_reg_write(st, HMCAD15XX_REG_BITS_CUSTOM1,
				      HMCAD15XX_CAL_PATTERN);
	if (ret)
		goto restore;
	ret = hmcad15xx_spi_write_mask(st, HMCAD15XX_REG_TEST_PATTERN,
				       HMCAD15XX_TEST_PATTERN_MSK,
				       HMCAD15XX_SINGLE_CUSTOM_PAT);
	if (ret)
		goto restore;

	axiadc_write(axiadc_st, HMCAD15XX_REG_HDL_CHK_PATTERN,
		     hmcad15xx_cal_expected(st));

	/* Step 1: common tap on all lanes */
	for (tap = 0; tap < HMCAD15XX_NUM_TAPS; tap++) {
		hmcad15xx_cal_set_taps(axiadc_st,
				       GENMASK(HMCAD15XX_FRAME_LANE, 0), tap);
		pass[tap] = hmcad15xx_cal_check(axiadc_st) & used;
		max_cnt = max(max_cnt, hweight32(pass[tap]));
	}

	if (!max_cnt) {
		dev_warn(dev, "IDELAY calibration failed, no valid tap\n");
		ret = -EIO;
		goto restore;
	}

	for (tap = 0; tap < HMCAD15XX_NUM_TAPS; tap++)
		ok[tap] = hweight32(pass[tap]) == max_cnt;
	frame_tap = hmcad15xx_cal_center(ok);
	axiadc_idelay_set(axiadc_st, HMCAD15XX_FRAME_LANE, frame_tap);

	/* Step 2: frame clock fixed, sweep the data lanes */
	for (tap = 0; tap < HMCAD15XX_NUM_TAPS; tap++) {
		hmcad15xx_cal_set_taps(axiadc_st,
				       GENMASK(HMCAD15XX_NUM_DATA_LANES - 1, 0),
				       tap);
		pass[tap] = hmcad15xx_cal_check(axiadc_st) & used;
	}

	for (lane = 0; lane < HMCAD15XX_NUM_DATA_LANES; lane++) {
		for (tap = 0; tap < HMCAD15XX_NUM_TAPS; tap++)
			ok[tap] = pass[tap] & BIT(lane);
		lane_tap[lane] = hmcad15xx_cal_center(ok);
		if (lane_tap[lane] < 0) {
			/* No window (or unused lane): follow the frame clock */
			lane_tap[lane] = frame_tap;
			if (used & BIT(lane))
				dev_warn(dev, "IDELAY calibration: no valid tap for lane %u\n",
					 lane);
		}
		axiadc_idelay_set(axiadc_st, lane, lane_tap[lane]);
	}
	fsleep(100);

	lanes_ok = hmcad15xx_cal_check(axiadc_st) & used;
	dev_info(dev, "IDELAY calibration: frame %d, lanes %d %d %d %d %d %d %d %d, %s\n",
		 frame_tap, lane_tap[0], lane_tap[1], lane_tap[2], lane_tap[3],
		 lane_tap[4], lane_tap[5], lane_tap[6], lane_tap[7],
		 lanes_ok == used ? "all lanes valid" : "errors remaining");
	if (lanes_ok != used)
		ret = -EIO;

restore:
	if (ret == -EIO && !lanes_ok) {
		for (lane = 0; lane <= HMCAD15XX_FRAME_LANE; lane++)
			axiadc_idelay_set(axiadc_st, lane, saved_taps[lane]);
	}
	hmcad15xx_spi_reg_write(st, HMCAD15XX_REG_TEST_PATTERN, saved_pat);
	hmcad15xx_spi_reg_write(st, HMCAD15XX_REG_BITS_CUSTOM1, saved_custom);
	hmcad15xx_spi_reg_write(st, HMCAD15XX_REG_BTC_MODE, saved_btc);

	return ret;
}

static ssize_t hmcad15xx_clk_div_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	struct hmcad15xx_state *st = hmcad15xx_get_data(dev_to_iio_dev(dev));
	int div;

	mutex_lock(&st->lock);
	div = hmcad15xx_clk_div_value[st->clk_div];
	mutex_unlock(&st->lock);

	return sysfs_emit(buf, "%d\n", div);
}

static ssize_t hmcad15xx_clk_div_store(struct device *dev,
				       struct device_attribute *attr,
				       const char *buf, size_t len)
{
	struct hmcad15xx_state *st = hmcad15xx_get_data(dev_to_iio_dev(dev));
	unsigned int div, i;
	int ret, ret_pd;

	ret = kstrtouint(buf, 10, &div);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(hmcad15xx_clk_div_value); i++) {
		if (hmcad15xx_clk_div_value[i] == div)
			break;
	}
	if (i == ARRAY_SIZE(hmcad15xx_clk_div_value))
		return -EINVAL;

	mutex_lock(&st->lock);
	if (i == st->clk_div) {
		ret = 0;
		goto unlock;
	}

	if (DIV_ROUND_CLOSEST(clk_get_rate(st->clk), div) > hmcad15xx_max_rate(st))
		dev_warn(dev, "Sampling rate exceeds the maximum for this LVDS output mode\n");

	ret = hmcad15xx_set_power_down(st, true);
	if (ret)
		goto unlock;

	/* The enum values match the clk_divide encoding of reg 0x31, D[9:8]. */
	ret = hmcad15xx_spi_write_mask(st, HMCAD15XX_REG_OPERATION_MODE,
				       HMCAD15XX_OP_MODE_CLK_DIV_MSK,
				       FIELD_PREP(HMCAD15XX_OP_MODE_CLK_DIV_MSK, i));
	if (!ret)
		st->clk_div = i;

	ret_pd = hmcad15xx_set_power_down(st, false);
	if (!ret)
		ret = ret_pd;

	/* The LVDS bit period changed, the sampling point has to be tuned */
	if (!ret && hmcad15xx_has_axi_adc(dev))
		hmcad15xx_calibrate(dev_to_iio_dev(dev), st);
unlock:
	mutex_unlock(&st->lock);

	return ret ? ret : len;
}

static ssize_t hmcad15xx_clk_div_available_show(struct device *dev,
						struct device_attribute *attr,
						char *buf)
{
	ssize_t len = 0;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(hmcad15xx_clk_div_value); i++)
		len += sysfs_emit_at(buf, len, "%d ", hmcad15xx_clk_div_value[i]);

	buf[len - 1] = '\n';

	return len;
}

static IIO_DEVICE_ATTR(clk_div, 0644, hmcad15xx_clk_div_show,
		       hmcad15xx_clk_div_store, 0);
static IIO_DEVICE_ATTR(clk_div_available, 0444,
		       hmcad15xx_clk_div_available_show, NULL, 0);

static unsigned int hmcad15xx_get_sampling_freq(struct hmcad15xx_state *st)
{
	unsigned long clk_rate = clk_get_rate(st->clk);
	unsigned int clk_div = hmcad15xx_clk_div_value[st->clk_div];

	return DIV_ROUND_CLOSEST(clk_rate, clk_div);
}

static int hmcad15xx_read_raw(struct iio_dev *indio_dev,
			      const struct iio_chan_spec *chan,
			      int *val, int *val2, long info)
{
	struct hmcad15xx_state *st = hmcad15xx_get_data(indio_dev);

	switch (info) {
	case IIO_CHAN_INFO_SAMP_FREQ:
		*val = hmcad15xx_get_sampling_freq(st);
		return IIO_VAL_INT;
	default:
		return -EINVAL;
	}
}

static int hmcad15xx_write_raw(struct iio_dev *indio_dev,
			       struct iio_chan_spec const *chan,
			       int val, int val2, long mask)
{
	switch (mask) {
	case IIO_CHAN_INFO_SAMP_FREQ:
		return -EINVAL;
	default:
		return -EINVAL;
	}
}

static struct iio_chan_spec_ext_info hmcad15xx_ext_info[] = {
	IIO_ENUM("input_select", IIO_SEPARATE, &hmcad15xx_input_select_enum),
	IIO_ENUM_AVAILABLE("input_select", IIO_SHARED_BY_TYPE,
			   &hmcad15xx_input_select_enum),
	{ },
};

static struct attribute *hmcad15xx_attributes[] = {
	&iio_dev_attr_in_voltage_scale.dev_attr.attr,
	&iio_dev_attr_clk_div.dev_attr.attr,
	&iio_dev_attr_clk_div_available.dev_attr.attr,
	NULL
};

static const struct attribute_group hmcad15xx_group = {
	.attrs = hmcad15xx_attributes,
};

static const struct iio_info hmcad15xx_info = {
	.attrs = &hmcad15xx_group,
	.read_raw = &hmcad15xx_read_raw,
	.write_raw = &hmcad15xx_write_raw,
	.debugfs_reg_access = &hmcad15xx_reg_access,
};

#define HMCAD15XX_CHAN(_idx, _realbits, _storagebits, _shift)	\
	{							\
		.type = IIO_VOLTAGE,				\
		.info_mask_shared_by_all = BIT(IIO_CHAN_INFO_SAMP_FREQ), \
		.address = _idx,				\
		.indexed = 1,					\
		.channel = _idx,				\
		.scan_index = _idx,				\
		.ext_info = hmcad15xx_ext_info,			\
		.scan_type = {					\
			.sign = 's',				\
			.realbits = _realbits,			\
			.storagebits = _storagebits,		\
			.shift = _shift,			\
		},						\
	}

static const struct axiadc_chip_info hmcad15xx_chip_info_8bit = {
	.id = 0,
	.name = "hmcad15xx_axi_adc",
	.num_channels = 4,
	.channel[0] = HMCAD15XX_CHAN(0, 8, 8, 0),
	.channel[1] = HMCAD15XX_CHAN(1, 8, 8, 0),
	.channel[2] = HMCAD15XX_CHAN(2, 8, 8, 0),
	.channel[3] = HMCAD15XX_CHAN(3, 8, 8, 0),
};

static const struct axiadc_chip_info hmcad15xx_chip_info_12bit = {
	.id = 0,
	.name = "hmcad15xx_axi_adc",
	.num_channels = 4,
	.channel[0] = HMCAD15XX_CHAN(0, 12, 16, 4),
	.channel[1] = HMCAD15XX_CHAN(1, 12, 16, 4),
	.channel[2] = HMCAD15XX_CHAN(2, 12, 16, 4),
	.channel[3] = HMCAD15XX_CHAN(3, 12, 16, 4),
};

static const struct axiadc_chip_info hmcad15xx_chip_info_14bit = {
	.id = 0,
	.name = "hmcad15xx_axi_adc",
	.num_channels = 4,
	.channel[0] = HMCAD15XX_CHAN(0, 14, 16, 2),
	.channel[1] = HMCAD15XX_CHAN(1, 14, 16, 2),
	.channel[2] = HMCAD15XX_CHAN(2, 14, 16, 2),
	.channel[3] = HMCAD15XX_CHAN(3, 14, 16, 2),
};

static const struct axiadc_chip_info *
hmcad15xx_get_chip_info(unsigned int data_bits)
{
	switch (data_bits) {
	case 14:
		return &hmcad15xx_chip_info_14bit;
	case 12:
		return &hmcad15xx_chip_info_12bit;
	case 8:
	default:
		return &hmcad15xx_chip_info_8bit;
	}
}

/* HDL ADI_REG_CNTRL_3 bit fields for HMCAD15xx */
#define HMCAD15XX_HDL_MODE_MSK		GENMASK(4, 2)
#define HMCAD15XX_HDL_MODE(x)		(((x) & 0x7) << 2)
#define HMCAD15XX_HDL_RES_MSK		GENMASK(1, 0)
#define HMCAD15XX_HDL_PRECISION		BIT(5)
#define HMCAD15XX_HDL_LVDS16		BIT(6)

/* HDL ADI_REG_ADC_CONFIG_WR bit fields */
#define HMCAD15XX_HDL_POL_MSK		GENMASK(7, 0)

static int hmcad15xx_post_setup(struct iio_dev *indio_dev)
{
	struct axiadc_state *axiadc_st = iio_priv(indio_dev);
	struct axiadc_converter *conv = iio_device_get_drvdata(indio_dev);
	struct hmcad15xx_state *st = conv->phy;
	const struct hmcad15xx_lvds_info *lvds = &hmcad15xx_lvds_info[st->lvds_mode];
	unsigned int hdl_mode;
	unsigned int reg;

	switch (st->en_channels) {
	case 4:
		hdl_mode = 4;
		break;
	case 2:
		hdl_mode = 2;
		break;
	case 1:
	default:
		hdl_mode = 1;
		break;
	}

	reg = axiadc_read(axiadc_st, ADI_REG_CNTRL_3);
	reg &= ~(HMCAD15XX_HDL_MODE_MSK | HMCAD15XX_HDL_RES_MSK |
		 HMCAD15XX_HDL_PRECISION | HMCAD15XX_HDL_LVDS16);
	reg |= HMCAD15XX_HDL_MODE(hdl_mode) | lvds->hdl_res;
	if (st->precision)
		reg |= HMCAD15XX_HDL_PRECISION;
	if (lvds->hdl_lvds16)
		reg |= HMCAD15XX_HDL_LVDS16;
	axiadc_write(axiadc_st, ADI_REG_CNTRL_3, reg);

	reg = axiadc_read(axiadc_st, ADI_REG_ADC_CONFIG_WR);
	reg &= ~HMCAD15XX_HDL_POL_MSK;
	reg |= st->pol_mask & HMCAD15XX_HDL_POL_MSK;
	axiadc_write(axiadc_st, ADI_REG_ADC_CONFIG_WR, reg);

	/* A failed calibration is not fatal, the data may still be usable */
	mutex_lock(&st->lock);
	hmcad15xx_calibrate(indio_dev, st);
	mutex_unlock(&st->lock);

	return 0;
}

static int hmcad15xx_register_axi_adc(struct hmcad15xx_state *st)
{
	struct axiadc_converter *conv;

	conv = devm_kzalloc(&st->spi->dev, sizeof(*conv), GFP_KERNEL);
	if (!conv)
		return -ENOMEM;

	conv->spi = st->spi;
	conv->chip_info = st->chip_info;
	conv->adc_output_mode = HMCAD15XX_OUTPUT_MODE_OFFSET_BINARY;
	conv->reg_access = &hmcad15xx_reg_access;
	conv->write_raw = &hmcad15xx_write_raw;
	conv->read_raw = &hmcad15xx_read_raw;
	conv->post_setup = &hmcad15xx_post_setup;
	conv->attrs = &hmcad15xx_group;
	conv->phy = st;
	spi_set_drvdata(st->spi, conv);

	return 0;
}

static int hmcad15xx_probe(struct spi_device *spi)
{
	struct hmcad15xx_state *st;
	struct iio_dev *indio_dev;
	unsigned int resolution_bits;
	unsigned int regval;
	bool dual_8bit;
	int ret;

	indio_dev = devm_iio_device_alloc(&spi->dev, sizeof(*st));
	if (!indio_dev)
		return -ENOMEM;

	st = iio_priv(indio_dev);
	memset(st->regs_hw, 0x00, sizeof(st->regs_hw));

	st->clk = devm_clk_get_enabled(&spi->dev, "clk");
	if (IS_ERR(st->clk))
		return PTR_ERR(st->clk);

	st->spi = spi;

	st->en_channels = 1;
	ret = device_property_read_u32(&spi->dev, "adi,num-channels",
				       &st->en_channels);
	if (ret < 0 && ret != -EINVAL)
		return ret;

	resolution_bits = 8;
	ret = device_property_read_u32(&spi->dev, "adi,resolution",
				       &resolution_bits);
	if (ret < 0 && ret != -EINVAL)
		return ret;

	st->precision = device_property_read_bool(&spi->dev,
						  "adi,precision-mode");
	dual_8bit = device_property_read_bool(&spi->dev, "adi,dual-8bit-lvds");

	if (st->en_channels != 1 && st->en_channels != 2 &&
	    st->en_channels != 4) {
		dev_err(&spi->dev, "Invalid number of channels %u (must be 1, 2, or 4)\n",
			st->en_channels);
		return -EINVAL;
	}

	if (dual_8bit) {
		if (resolution_bits != 14) {
			dev_err(&spi->dev, "adi,dual-8bit-lvds requires adi,resolution = <14>\n");
			return -EINVAL;
		}
		st->lvds_mode = LVDS_DUAL_8BIT;
	} else {
		switch (resolution_bits) {
		case 8:
			st->lvds_mode = LVDS_8BIT;
			break;
		case 12:
			st->lvds_mode = LVDS_12BIT;
			break;
		case 14:
			/*
			 * The 14-bit LVDS code (101) is not applied by the ADC,
			 * it keeps sending 12-bit words.
			 * High speed modes deliver 12 bits of data, a 14-bit
			 * LVDS word only adds zeros on the LSB side, so use the
			 * 12-bit LVDS output (datasheet Table 14 recommended
			 * setting for high speed modes).
			 * Precision mode delivers 14 bits of data, use the
			 * 16-bit LVDS output (14-bit left justified word, '00'
			 * on the LSB side) to keep all of them.
			 */
			if (st->precision) {
				dev_info(&spi->dev, "14-bit LVDS in precision mode, using 16-bit LVDS output\n");
				st->lvds_mode = LVDS_16BIT;
			} else {
				dev_info(&spi->dev, "14-bit LVDS in high speed mode, using 12-bit LVDS output\n");
				st->lvds_mode = LVDS_12BIT;
			}
			break;
		case 16:
			st->lvds_mode = LVDS_16BIT;
			break;
		default:
			dev_err(&spi->dev, "Invalid resolution %u (must be 8, 12, 14, or 16)\n",
				resolution_bits);
			return -EINVAL;
		}
	}

	if (st->precision && st->en_channels != 4) {
		dev_err(&spi->dev, "adi,precision-mode requires adi,num-channels = <4>\n");
		return -EINVAL;
	}

	if (!hmcad15xx_max_rate(st)) {
		dev_err(&spi->dev, "Unsupported combination: %u-bit LVDS output%s%s\n",
			resolution_bits, dual_8bit ? " (dual 8-bit)" : "",
			st->precision ? " in precision mode" : " in high speed mode");
		return -EINVAL;
	}

	/*
	 * The HDL always delivers the sample MSB aligned in 16 bits. High speed
	 * modes carry 12 bits of data (padded with zeros on 14/16-bit LVDS
	 * words), precision mode carries 14 bits (truncated on 12 and 8-bit
	 * LVDS words).
	 */
	switch (st->lvds_mode) {
	case LVDS_8BIT:
		st->data_bits = 8;
		break;
	case LVDS_12BIT:
		st->data_bits = 12;
		break;
	case LVDS_DUAL_8BIT:
		st->data_bits = 14;
		break;
	default:
		st->data_bits = st->precision ? 14 : 12;
		break;
	}

	st->chip_info = hmcad15xx_get_chip_info(st->data_bits);

	ret = device_property_read_u32(&spi->dev, "adi,pol-mask", &st->pol_mask);
	if (ret < 0 && ret != -EINVAL)
		return ret;

	st->gpio_reset = devm_gpiod_get_optional(&spi->dev, "reset",
						 GPIOD_OUT_HIGH);
	if (IS_ERR(st->gpio_reset))
		return PTR_ERR(st->gpio_reset);

	st->gpio_pd = devm_gpiod_get_optional(&spi->dev, "pd", GPIOD_OUT_HIGH);
	if (IS_ERR(st->gpio_pd))
		return PTR_ERR(st->gpio_pd);

	if (st->gpio_reset) {
		gpiod_set_value_cansleep(st->gpio_reset, 1);
		fsleep(100);
		gpiod_set_value_cansleep(st->gpio_reset, 0);
		fsleep(100);
	} else {
		ret = hmcad15xx_spi_reg_write(st, HMCAD15XX_REG_RST,
					      HMCAD15XX_RST_SW_RESET);
		if (ret < 0)
			return ret;
		fsleep(100);
	}

	if (st->gpio_pd) {
		gpiod_set_value_cansleep(st->gpio_pd, 1);
		fsleep(1660);
	} else {
		ret = hmcad15xx_spi_write_mask(st, HMCAD15XX_REG_PD,
					       HMCAD15XX_PD_MSK,
					       HMCAD15XX_PD_POWER_DOWN);
		if (ret < 0)
			return ret;
		fsleep(100);
	}

	ret = hmcad15xx_spi_write_mask(st, HMCAD15XX_REG_PHASE_DDR,
				       HMCAD15XX_PHASE_DDR_MSK, 0x00);
	if (ret < 0)
		return ret;

	ret = hmcad15xx_spi_write_mask(st, HMCAD15XX_REG_LVDS_OUTPUT_MODE,
				       HMCAD15XX_LVDS_OUTPUT_MODE_MSK,
				       hmcad15xx_lvds_info[st->lvds_mode].reg_val);
	if (ret < 0)
		return ret;

	/*
	 * HMCAD1520 precision mode uses a dedicated precision_mode bit
	 * (D[3]) in reg 0x31 with high_speed_mode=0 and clk_divide=8.
	 * All other modes use the high_speed_mode field (D[2:0]) shared with
	 * HMCAD1511 channel_num encoding.
	 */
	if (st->precision) {
		regval = HMCAD1520_OP_MODE_PRECISION;
		st->clk_div = CLK_DIV_8;
		ret = hmcad15xx_spi_write_mask(st, HMCAD15XX_REG_OPERATION_MODE,
					       HMCAD1520_OP_MODE_MSK, regval);
	} else {
		switch (st->en_channels) {
		case 1:
			regval = HMCAD15XX_OP_MODE_SINGLE_CH;
			st->clk_div = CLK_DIV_1;
			break;
		case 2:
			regval = HMCAD15XX_OP_MODE_DUAL_CH;
			st->clk_div = CLK_DIV_2;
			break;
		case 4:
		default:
			regval = HMCAD15XX_OP_MODE_QUAD_CH;
			st->clk_div = CLK_DIV_4;
			break;
		}
		ret = hmcad15xx_spi_write_mask(st, HMCAD15XX_REG_OPERATION_MODE,
					       HMCAD15XX_OP_MODE_MSK, regval);
	}
	if (ret < 0)
		return ret;

	if (hmcad15xx_get_sampling_freq(st) > hmcad15xx_max_rate(st))
		dev_warn(&spi->dev, "Sampling rate %u Hz exceeds the maximum of %lu Hz for this configuration\n",
			 hmcad15xx_get_sampling_freq(st), hmcad15xx_max_rate(st));

	ret = hmcad15xx_spi_write_mask(st, HMCAD15XX_REG_INP_SEL_ADC1_ADC2,
				       HMCAD15XX_INP_SEL_ADC1_MSK,
				       HMCAD15XX_INP_1_3_SEL(IP4_IN4));
	if (ret < 0)
		return ret;

	ret = hmcad15xx_spi_write_mask(st, HMCAD15XX_REG_INP_SEL_ADC1_ADC2,
				       HMCAD15XX_INP_SEL_ADC2_MSK,
				       HMCAD15XX_INP_2_4_SEL(IP4_IN4));
	if (ret < 0)
		return ret;

	ret = hmcad15xx_spi_write_mask(st, HMCAD15XX_REG_INP_SEL_ADC3_ADC4,
				       HMCAD15XX_INP_SEL_ADC1_MSK,
				       HMCAD15XX_INP_1_3_SEL(IP4_IN4));
	if (ret < 0)
		return ret;

	ret = hmcad15xx_spi_write_mask(st, HMCAD15XX_REG_INP_SEL_ADC3_ADC4,
				       HMCAD15XX_INP_SEL_ADC2_MSK,
				       HMCAD15XX_INP_2_4_SEL(IP4_IN4));
	if (ret < 0)
		return ret;

	ret = hmcad15xx_spi_write_mask(st, HMCAD15XX_REG_BTC_MODE,
				       HMCAD15XX_BTC_MODE_MSK,
				       HMCAD15XX_BTC_MODE_TWOS_COMPLEMENT);
	if (ret < 0)
		return ret;

	if (st->gpio_pd) {
		gpiod_set_value_cansleep(st->gpio_pd, 0);
		fsleep(2000);
	} else {
		ret = hmcad15xx_spi_write_mask(st, HMCAD15XX_REG_PD,
					       HMCAD15XX_PD_MSK,
					       HMCAD15XX_PD_POWER_UP);
		if (ret < 0)
			return ret;
		fsleep(2000);
	}

	mutex_init(&st->lock);

	return hmcad15xx_register_axi_adc(st);
}

static const struct spi_device_id hmcad15xx_id[] = {
	{ "hmcad15xx", 0 },
	{ }
};
MODULE_DEVICE_TABLE(spi, hmcad15xx_id);

static const struct of_device_id hmcad15xx_of_match[] = {
	{ .compatible = "adi,hmcad15xx" },
	{ }
};
MODULE_DEVICE_TABLE(of, hmcad15xx_of_match);

static struct spi_driver hmcad15xx_driver = {
	.driver = {
		.name = "hmcad15xx",
		.of_match_table = hmcad15xx_of_match,
	},
	.probe = hmcad15xx_probe,
	.id_table = hmcad15xx_id,
};
module_spi_driver(hmcad15xx_driver);

MODULE_AUTHOR("Paul Pop <paul.pop@analog.com>");
MODULE_DESCRIPTION("Analog Devices HMCAD15XX ADC");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS(IIO_DMAENGINE_BUFFER);
