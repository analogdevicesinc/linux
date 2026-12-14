// SPDX-License-Identifier: GPL-2.0
/*
 * Analog Devices AD74416H quad-channel software configurable input/output
 *
 * Copyright (C) 2023-2026 Analog Devices, Inc.
 * Author: Antoniu Miclaus <antoniu.miclaus@analog.com>
 */

#include <linux/array_size.h>
#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/cleanup.h>
#include <linux/completion.h>
#include <linux/crc8.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/gpio/driver.h>
#include <linux/iio/buffer.h>
#include <linux/iio/iio.h>
#include <linux/iio/trigger.h>
#include <linux/iio/trigger_consumer.h>
#include <linux/iio/triggered_buffer.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/spi/spi.h>
#include <linux/time.h>
#include <linux/types.h>
#include <linux/unaligned.h>

#define AD74416H_REG_NOP			0x00

#define AD74416H_REG_CH_FUNC_SETUP(x)		(0x01 + (x) * 12)
#define AD74416H_CH_FUNC_MSK			GENMASK(3, 0)

#define AD74416H_REG_ADC_CONFIG(x)		(0x02 + (x) * 12)
#define AD74416H_ADC_CONV_RATE_MSK		GENMASK(11, 8)
#define AD74416H_ADC_CONV_RANGE_MSK		GENMASK(6, 4)

#define AD74416H_REG_DIN_CONFIG0(x)		(0x03 + (x) * 12)
#define AD74416H_DIN_SINK_RANGE_MSK		BIT(12)
#define AD74416H_DIN_SINK_MSK			GENMASK(11, 7)
#define AD74416H_DIN_DEBOUNCE_TIME_MSK		GENMASK(4, 0)

#define AD74416H_REG_DAC_CODE(x)		(0x0a + (x) * 12)

#define AD74416H_REG_GPIO_CONFIG(x)		(0x32 + (x))
#define AD74416H_GPIO_DIN_DO_CH_MSK		GENMASK(7, 6)
#define AD74416H_GPIO_GPO_DATA_MSK		BIT(4)
#define AD74416H_GPIO_WK_PD_EN_MSK		BIT(3)
#define AD74416H_GPIO_SELECT_MSK		GENMASK(2, 0)
#define AD74416H_GPIO_SELECT_HIGH_Z		0x0
#define AD74416H_GPIO_SELECT_GPO		0x1
#define AD74416H_GPIO_SELECT_DIN		0x3

#define AD74416H_REG_PWR_OPTIM_CONFIG		0x38
#define AD74416H_REF_EN_MSK			BIT(13)

#define AD74416H_REG_ADC_CONV_CTRL		0x39
#define AD74416H_CONV_SEQ_MSK			GENMASK(9, 8)
#define AD74416H_CONV_EN_MSK			GENMASK(3, 0)

#define AD74416H_REG_DIN_COMP_OUT		0x3e

#define AD74416H_REG_ALERT_STATUS		0x3f
#define AD74416H_RESET_OCCURRED_MSK		BIT(0)

#define AD74416H_REG_LIVE_STATUS		0x40
#define AD74416H_ADC_DATA_RDY_MSK		BIT(2)
#define AD74416H_ADC_BUSY_MSK			BIT(1)

#define AD74416H_REG_ADC_RESULT_UPR(x)		(0x41 + (x) * 2)
#define AD74416H_CONV_RES_UPR_MSK		GENMASK(7, 0)
#define AD74416H_REG_ADC_RESULT(x)		(0x42 + (x) * 2)

#define AD74416H_REG_READ_SELECT		0x6e

#define AD74416H_REG_CMD_KEY			0x74
#define AD74416H_CMD_KEY_RESET1			0x15fa
#define AD74416H_CMD_KEY_RESET2			0xaf51

#define AD74416H_REG_MAX			0xc4

/*
 * Every SPI frame is 40 bits wide: the device address, the register address,
 * 16 bits of data and an 8-bit CRC. Read frames start with 0b10 instead.
 */
#define AD74416H_FRAME_SIZE			5
#define AD74416H_FRAME_RD_HDR_MSK		GENMASK(7, 6)
#define AD74416H_FRAME_RD_HDR			0x2
#define AD74416H_FRAME_DEV_ADDR_MSK		GENMASK(5, 4)

#define AD74416H_CRC_POLYNOMIAL			0x07
DECLARE_CRC8_TABLE(ad74416h_crc8_table);

#define AD74416H_CHANNEL_MAX			4
/* Upper and lower result frame per channel, plus a trailing NOP frame */
#define AD74416H_SCAN_FRAMES_MAX		(2 * AD74416H_CHANNEL_MAX + 1)

#define AD74416H_ADC_RES_BITS			24
#define AD74416H_DAC_RES_BITS			16
#define AD74416H_DAC_VOLTAGE_MAX_MV		12000
#define AD74416H_DAC_CURRENT_MAX_MA		25
#define AD74416H_RSENSE_OHMS			12
#define AD74416H_RTD_RREF_OHMS			2012

#define AD74416H_DIN_SINK_STEP_UA		120
#define AD74416H_DIN_SINK_HIGH_STEP_UA		240
#define AD74416H_DIN_DEBOUNCE_LEN		32

/* Device reset and power-up time, including calibration memory upload */
#define AD74416H_RESET_TIME_US			1000
#define AD74416H_RESET_PULSE_US			50
#define AD74416H_CH_SWITCH_DELAY_US		300
#define AD74416H_CH_INIT_TIME_US		300
#define AD74416H_CH_INIT_TIME_HART_US		4200
#define AD74416H_ADC_POWER_UP_US		100

enum ad74416h_ch_func {
	AD74416H_CH_FUNC_HIGH_IMPEDANCE = 0x0,
	AD74416H_CH_FUNC_VOLTAGE_OUTPUT = 0x1,
	AD74416H_CH_FUNC_CURRENT_OUTPUT = 0x2,
	AD74416H_CH_FUNC_VOLTAGE_INPUT = 0x3,
	AD74416H_CH_FUNC_CURRENT_INPUT_EXT_POWER = 0x4,
	AD74416H_CH_FUNC_CURRENT_INPUT_LOOP_POWER = 0x5,
	AD74416H_CH_FUNC_RESISTANCE_INPUT = 0x7,
	AD74416H_CH_FUNC_DIGITAL_INPUT_LOGIC = 0x8,
	AD74416H_CH_FUNC_DIGITAL_INPUT_LOOP_POWER = 0x9,
	AD74416H_CH_FUNC_CURRENT_OUTPUT_HART = 0xa,
	AD74416H_CH_FUNC_CURRENT_INPUT_EXT_POWER_HART = 0xb,
	AD74416H_CH_FUNC_CURRENT_INPUT_LOOP_POWER_HART = 0xc,
};

enum ad74416h_conv_seq {
	AD74416H_CONV_SEQ_STOP_PWR_UP,
	AD74416H_CONV_SEQ_SINGLE,
	AD74416H_CONV_SEQ_CONTINUOUS,
	AD74416H_CONV_SEQ_STOP_PWR_DOWN,
};

enum ad74416h_adc_range {
	AD74416H_ADC_RANGE_0_12V,
	AD74416H_ADC_RANGE_NEG12_12V,
	AD74416H_ADC_RANGE_NEG312P5_312P5MV,
	AD74416H_ADC_RANGE_NEG312P5_0MV,
	AD74416H_ADC_RANGE_0_312P5MV,
	AD74416H_ADC_RANGE_0_625MV,
	AD74416H_ADC_RANGE_NEG104P16_104P16MV,
	AD74416H_ADC_RANGE_NEG2P5_2P5V,
};

struct ad74416h_adc_range_info {
	/* Full span of the range, in mV, as a fraction */
	int span_num;
	int span_den;
	bool bipolar;
};

static const struct ad74416h_adc_range_info ad74416h_adc_ranges[] = {
	[AD74416H_ADC_RANGE_0_12V] = {
		.span_num = 12000, .span_den = 1,
	},
	[AD74416H_ADC_RANGE_NEG12_12V] = {
		.span_num = 24000, .span_den = 1, .bipolar = true,
	},
	[AD74416H_ADC_RANGE_NEG312P5_312P5MV] = {
		.span_num = 625, .span_den = 1, .bipolar = true,
	},
	/*
	 * The code is proportional to the magnitude of the input voltage, with
	 * zero scale at 0 V and full scale at -312.5 mV.
	 */
	[AD74416H_ADC_RANGE_NEG312P5_0MV] = {
		.span_num = 625, .span_den = 2,
	},
	[AD74416H_ADC_RANGE_0_312P5MV] = {
		.span_num = 625, .span_den = 2,
	},
	[AD74416H_ADC_RANGE_0_625MV] = {
		.span_num = 625, .span_den = 1,
	},
	/* +/-2.5 V / 24 */
	[AD74416H_ADC_RANGE_NEG104P16_104P16MV] = {
		.span_num = 625, .span_den = 3, .bipolar = true,
	},
	[AD74416H_ADC_RANGE_NEG2P5_2P5V] = {
		.span_num = 5000, .span_den = 1, .bipolar = true,
	},
};

static const int ad74416h_adc_rates[] = {
	10, 20, 200, 1200, 4800, 9600,
};

/*
 * CONV_RATE codes for each of the rates above, without and with rejection of
 * the HART fundamental frequencies. The rejection is used for the channel
 * functions with HART.
 */
static const u8 ad74416h_adc_rate_codes[][2] = {
	{ 0x0, 0x0 },
	{ 0x1, 0x3 },
	{ 0x4, 0x6 },
	{ 0x8, 0x9 },
	{ 0xc, 0xc },
	{ 0xd, 0xd },
};

static_assert(ARRAY_SIZE(ad74416h_adc_rate_codes) == ARRAY_SIZE(ad74416h_adc_rates));

/* Debounce times in microseconds, indexed by the DEBOUNCE_TIME code */
static const unsigned int ad74416h_debounce_map[AD74416H_DIN_DEBOUNCE_LEN] = {
	0,     13,    18,    24,    32,    42,    56,    75,
	100,   130,   180,   240,   320,   420,   560,   750,
	1000,  1300,  1800,  2400,  3200,  4200,  5600,  7500,
	10000, 13000, 18000, 24000, 32000, 42000, 56000, 75000,
};

struct ad74416h_channel_config {
	u32	func;
	u32	drive_strength;
	bool	gpo_comparator;
	bool	initialized;
};

struct ad74416h_channels {
	const struct iio_chan_spec	*channels;
	unsigned int			num_channels;
};

struct ad74416h_state {
	struct ad74416h_channel_config	channel_configs[AD74416H_CHANNEL_MAX];
	unsigned int			gpo_gpio_offsets[AD74416H_CHANNEL_MAX];
	unsigned int			comp_gpio_offsets[AD74416H_CHANNEL_MAX];
	struct gpio_chip		gpo_gpiochip;
	struct gpio_chip		comp_gpiochip;
	unsigned int			num_gpo_gpios;
	unsigned int			num_comp_gpios;
	struct completion		adc_data_completion;
	/*
	 * Synchronize consecutive operations when doing a one-shot
	 * conversion and when updating the ADC samples SPI message.
	 */
	struct mutex			lock;

	struct spi_device		*spi;
	struct regmap			*regmap;
	struct device			*dev;
	struct iio_trigger		*trig;
	int				irq;
	u32				dev_addr;

	struct spi_message		adc_samples_msg;
	struct spi_transfer		adc_samples_xfer[AD74416H_SCAN_FRAMES_MAX];

	IIO_DECLARE_BUFFER_WITH_TS(u32, scan, AD74416H_CHANNEL_MAX);

	/*
	 * DMA (thus cache coherency maintenance) may require the
	 * transfer buffers to live in their own cache lines.
	 */
	u8	reg_tx_buf[2][AD74416H_FRAME_SIZE] __aligned(IIO_DMA_MINALIGN);
	u8	reg_rx_buf[AD74416H_FRAME_SIZE];
	u8	adc_samples_tx_buf[AD74416H_SCAN_FRAMES_MAX][AD74416H_FRAME_SIZE]
		__aligned(IIO_DMA_MINALIGN);
	u8	adc_samples_rx_buf[AD74416H_SCAN_FRAMES_MAX][AD74416H_FRAME_SIZE];
};

static void ad74416h_format_frame(struct ad74416h_state *st, u8 *buf, u8 reg,
				  u16 val)
{
	buf[0] = FIELD_PREP(AD74416H_FRAME_DEV_ADDR_MSK, st->dev_addr);
	buf[1] = reg;
	put_unaligned_be16(val, &buf[2]);
	buf[4] = crc8(ad74416h_crc8_table, buf, 4, 0);
}

static int ad74416h_check_frame(struct ad74416h_state *st, const u8 *buf,
				u8 reg)
{
	u8 crc = crc8(ad74416h_crc8_table, buf, 4, 0);

	if (buf[4] != crc) {
		dev_err_ratelimited(st->dev, "Bad CRC %02x for %*ph\n", buf[4],
				    4, buf);
		return -EIO;
	}

	if (FIELD_GET(AD74416H_FRAME_RD_HDR_MSK, buf[0]) != AD74416H_FRAME_RD_HDR ||
	    FIELD_GET(AD74416H_FRAME_DEV_ADDR_MSK, buf[0]) != st->dev_addr ||
	    buf[1] != reg) {
		dev_err_ratelimited(st->dev, "Unexpected readback frame %*ph\n",
				    AD74416H_FRAME_SIZE, buf);
		return -EIO;
	}

	return 0;
}

static int ad74416h_reg_write(void *context, unsigned int reg, unsigned int val)
{
	struct ad74416h_state *st = context;

	ad74416h_format_frame(st, st->reg_tx_buf[0], reg, val);

	return spi_write(st->spi, st->reg_tx_buf[0], AD74416H_FRAME_SIZE);
}

static int ad74416h_reg_read(void *context, unsigned int reg, unsigned int *val)
{
	struct ad74416h_state *st = context;
	struct spi_transfer xfers[] = {
		{
			.tx_buf = st->reg_tx_buf[0],
			.len = AD74416H_FRAME_SIZE,
			.cs_change = 1,
		},
		{
			.tx_buf = st->reg_tx_buf[1],
			.rx_buf = st->reg_rx_buf,
			.len = AD74416H_FRAME_SIZE,
		},
	};
	int ret;

	/*
	 * The first frame selects the register to read back, which the device
	 * then clocks out during the second frame.
	 */
	ad74416h_format_frame(st, st->reg_tx_buf[0], AD74416H_REG_READ_SELECT,
			      reg);
	ad74416h_format_frame(st, st->reg_tx_buf[1], AD74416H_REG_NOP, 0);

	ret = spi_sync_transfer(st->spi, xfers, ARRAY_SIZE(xfers));
	if (ret)
		return ret;

	ret = ad74416h_check_frame(st, st->reg_rx_buf, reg);
	if (ret)
		return ret;

	*val = get_unaligned_be16(&st->reg_rx_buf[2]);

	return 0;
}

static const struct regmap_config ad74416h_regmap_config = {
	.reg_bits = 8,
	.val_bits = 16,
	.max_register = AD74416H_REG_MAX,
	.reg_read = ad74416h_reg_read,
	.reg_write = ad74416h_reg_write,
};

static bool ad74416h_func_is_hart(u32 func)
{
	switch (func) {
	case AD74416H_CH_FUNC_CURRENT_OUTPUT_HART:
	case AD74416H_CH_FUNC_CURRENT_INPUT_EXT_POWER_HART:
	case AD74416H_CH_FUNC_CURRENT_INPUT_LOOP_POWER_HART:
		return true;
	default:
		return false;
	}
}

static int ad74416h_set_channel_function(struct ad74416h_state *st,
					 unsigned int channel, u32 func)
{
	int ret;

	/*
	 * Switching functions goes through high impedance, with the DAC code
	 * cleared before the new function is selected.
	 */
	ret = regmap_update_bits(st->regmap, AD74416H_REG_CH_FUNC_SETUP(channel),
				 AD74416H_CH_FUNC_MSK,
				 AD74416H_CH_FUNC_HIGH_IMPEDANCE);
	if (ret)
		return ret;

	ret = regmap_write(st->regmap, AD74416H_REG_DAC_CODE(channel), 0);
	if (ret)
		return ret;

	fsleep(AD74416H_CH_SWITCH_DELAY_US);

	ret = regmap_update_bits(st->regmap, AD74416H_REG_CH_FUNC_SETUP(channel),
				 AD74416H_CH_FUNC_MSK, func);
	if (ret)
		return ret;

	/* Channel initialization time */
	if (func == AD74416H_CH_FUNC_CURRENT_OUTPUT_HART)
		fsleep(AD74416H_CH_INIT_TIME_HART_US);
	else
		fsleep(AD74416H_CH_INIT_TIME_US);

	return 0;
}

static int ad74416h_set_adc_conv_seq(struct ad74416h_state *st,
				     enum ad74416h_conv_seq seq)
{
	int ret;

	/*
	 * CONV_SEQ does not clear when a conversion completes, so always write
	 * it to start a new sequence.
	 */
	ret = regmap_write_bits(st->regmap, AD74416H_REG_ADC_CONV_CTRL,
				AD74416H_CONV_SEQ_MSK,
				FIELD_PREP(AD74416H_CONV_SEQ_MSK, seq));
	if (ret)
		return ret;

	fsleep(AD74416H_ADC_POWER_UP_US);

	return 0;
}

static int ad74416h_set_adc_channels(struct ad74416h_state *st,
				     unsigned long mask)
{
	return regmap_update_bits(st->regmap, AD74416H_REG_ADC_CONV_CTRL,
				  AD74416H_CONV_EN_MSK, mask);
}

static int ad74416h_get_adc_range(struct ad74416h_state *st,
				  unsigned int channel,
				  const struct ad74416h_adc_range_info **info,
				  unsigned int *range)
{
	unsigned int val;
	int ret;

	ret = regmap_read(st->regmap, AD74416H_REG_ADC_CONFIG(channel), &val);
	if (ret)
		return ret;

	*range = FIELD_GET(AD74416H_ADC_CONV_RANGE_MSK, val);
	*info = &ad74416h_adc_ranges[*range];

	return 0;
}

static int ad74416h_get_adc_rate(struct ad74416h_state *st,
				 unsigned int channel, int *val)
{
	unsigned int reg_val, code, i;
	int ret;

	ret = regmap_read(st->regmap, AD74416H_REG_ADC_CONFIG(channel), &reg_val);
	if (ret)
		return ret;

	code = FIELD_GET(AD74416H_ADC_CONV_RATE_MSK, reg_val);

	for (i = 0; i < ARRAY_SIZE(ad74416h_adc_rate_codes); i++) {
		if (code == ad74416h_adc_rate_codes[i][0] ||
		    code == ad74416h_adc_rate_codes[i][1]) {
			*val = ad74416h_adc_rates[i];
			return IIO_VAL_INT;
		}
	}

	return -EINVAL;
}

static int ad74416h_set_adc_rate(struct ad74416h_state *st,
				 unsigned int channel, int val)
{
	bool hart = ad74416h_func_is_hart(st->channel_configs[channel].func);
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ad74416h_adc_rates); i++) {
		if (val == ad74416h_adc_rates[i])
			return regmap_update_bits(st->regmap,
						  AD74416H_REG_ADC_CONFIG(channel),
						  AD74416H_ADC_CONV_RATE_MSK,
						  FIELD_PREP(AD74416H_ADC_CONV_RATE_MSK,
							     ad74416h_adc_rate_codes[i][hart]));
	}

	return -EINVAL;
}

static int ad74416h_get_input_voltage_scale(struct ad74416h_state *st,
					    unsigned int channel,
					    int *val, int *val2)
{
	const struct ad74416h_adc_range_info *info;
	unsigned int range;
	int ret;

	ret = ad74416h_get_adc_range(st, channel, &info, &range);
	if (ret)
		return ret;

	*val = info->span_num;
	if (range == AD74416H_ADC_RANGE_NEG312P5_0MV)
		*val = -*val;
	*val2 = info->span_den << AD74416H_ADC_RES_BITS;

	return IIO_VAL_FRACTIONAL;
}

static int ad74416h_get_input_current_scale(struct ad74416h_state *st,
					    unsigned int channel,
					    int *val, int *val2)
{
	const struct ad74416h_adc_range_info *info;
	unsigned int range;
	int ret;

	ret = ad74416h_get_adc_range(st, channel, &info, &range);
	if (ret)
		return ret;

	/*
	 * The current is measured across RSENSE. In the -312.5 mV to 0 V range,
	 * used by the externally powered current inputs, the current flowing
	 * into the device is reported as positive.
	 */
	*val = info->span_num;
	*val2 = (info->span_den * AD74416H_RSENSE_OHMS) << AD74416H_ADC_RES_BITS;

	return IIO_VAL_FRACTIONAL;
}

static int ad74416h_get_input_offset(struct ad74416h_state *st,
				     unsigned int channel, int *val)
{
	const struct ad74416h_adc_range_info *info;
	unsigned int range;
	int ret;

	ret = ad74416h_get_adc_range(st, channel, &info, &range);
	if (ret)
		return ret;

	*val = info->bipolar ? -(int)BIT(AD74416H_ADC_RES_BITS - 1) : 0;

	return IIO_VAL_INT;
}

static int ad74416h_get_resistance_scale(struct ad74416h_state *st,
					 unsigned int channel,
					 int *val, int *val2)
{
	const struct ad74416h_adc_range_info *info;
	unsigned int range;
	int ret;

	ret = ad74416h_get_adc_range(st, channel, &info, &range);
	if (ret)
		return ret;

	/* RRTD = ADC_CODE / (2^24 * ADC_GAIN) * RREF */
	switch (range) {
	case AD74416H_ADC_RANGE_0_625MV:
		/* ADC_GAIN = 4 */
		*val = AD74416H_RTD_RREF_OHMS;
		*val2 = 4 << AD74416H_ADC_RES_BITS;
		return IIO_VAL_FRACTIONAL;
	case AD74416H_ADC_RANGE_0_12V:
		/* ADC_GAIN = 1 / 4.8 */
		*val = AD74416H_RTD_RREF_OHMS * 24;
		*val2 = 5 << AD74416H_ADC_RES_BITS;
		return IIO_VAL_FRACTIONAL;
	default:
		return -EINVAL;
	}
}

static irqreturn_t ad74416h_adc_data_interrupt(int irq, void *data)
{
	struct iio_dev *indio_dev = data;
	struct ad74416h_state *st = iio_priv(indio_dev);

	if (iio_buffer_enabled(indio_dev))
		iio_trigger_poll(st->trig);
	else
		complete(&st->adc_data_completion);

	return IRQ_HANDLED;
}

static int ad74416h_wait_adc_data(struct ad74416h_state *st,
				  unsigned int channel)
{
	unsigned int val;
	int rate, ret;

	if (st->irq) {
		if (!wait_for_completion_timeout(&st->adc_data_completion,
						 msecs_to_jiffies(1000)))
			return -ETIMEDOUT;

		return 0;
	}

	ret = ad74416h_get_adc_rate(st, channel, &rate);
	if (ret < 0)
		return ret;

	return regmap_read_poll_timeout(st->regmap, AD74416H_REG_LIVE_STATUS,
					val, val & AD74416H_ADC_DATA_RDY_MSK,
					DIV_ROUND_UP(USEC_PER_SEC, rate),
					USEC_PER_SEC);
}

static int ad74416h_read_adc_result(struct ad74416h_state *st,
				    unsigned int channel, int *val)
{
	unsigned int upr, lwr;
	int ret;

	/*
	 * ADC_RESULT_UPR must be read first, the device then holds the matching
	 * lower 16 bits until ADC_RESULT is read.
	 */
	ret = regmap_read(st->regmap, AD74416H_REG_ADC_RESULT_UPR(channel), &upr);
	if (ret)
		return ret;

	ret = regmap_read(st->regmap, AD74416H_REG_ADC_RESULT(channel), &lwr);
	if (ret)
		return ret;

	*val = FIELD_GET(AD74416H_CONV_RES_UPR_MSK, upr) << 16 | lwr;

	return 0;
}

static int ad74416h_single_conversion(struct ad74416h_state *st,
				      unsigned int channel, int *val)
{
	int ret;

	guard(mutex)(&st->lock);

	reinit_completion(&st->adc_data_completion);

	ret = ad74416h_set_adc_channels(st, BIT(channel));
	if (ret)
		return ret;

	ret = ad74416h_set_adc_conv_seq(st, AD74416H_CONV_SEQ_SINGLE);
	if (ret)
		return ret;

	ret = ad74416h_wait_adc_data(st, channel);
	if (ret)
		return ret;

	ret = ad74416h_read_adc_result(st, channel, val);
	if (ret)
		return ret;

	ret = ad74416h_set_adc_conv_seq(st, AD74416H_CONV_SEQ_STOP_PWR_DOWN);
	if (ret)
		return ret;

	ret = ad74416h_set_adc_channels(st, 0);
	if (ret)
		return ret;

	return IIO_VAL_INT;
}

static int ad74416h_get_single_adc_result(struct iio_dev *indio_dev,
					  unsigned int channel, int *val)
{
	struct ad74416h_state *st = iio_priv(indio_dev);
	int ret;

	if (!iio_device_claim_direct(indio_dev))
		return -EBUSY;

	ret = ad74416h_single_conversion(st, channel, val);
	iio_device_release_direct(indio_dev);

	return ret;
}

static int ad74416h_update_scan_mode(struct iio_dev *indio_dev,
				     const unsigned long *active_scan_mask)
{
	struct ad74416h_state *st = iio_priv(indio_dev);
	unsigned long channels = *active_scan_mask &
				 GENMASK(AD74416H_CHANNEL_MAX - 1, 0);
	unsigned int ch, i, n = 0;
	int ret;

	if (!channels)
		return -EINVAL;

	guard(mutex)(&st->lock);

	ret = ad74416h_set_adc_channels(st, channels);
	if (ret)
		return ret;

	/*
	 * Each frame selects the next register to read back through the
	 * READ_SELECT register and clocks out the register selected by the
	 * previous frame. Read the upper and the lower part of the result of
	 * each enabled channel, then clock out the last one with a NOP frame.
	 *
	 * TX: [SEL UPR0] [SEL RES0] [SEL UPR1] [SEL RES1] [NOP     ]
	 * RX: [        ] [UPR0    ] [RES0    ] [UPR1    ] [RES1    ]
	 */
	for_each_set_bit(ch, &channels, AD74416H_CHANNEL_MAX) {
		ad74416h_format_frame(st, st->adc_samples_tx_buf[n++],
				      AD74416H_REG_READ_SELECT,
				      AD74416H_REG_ADC_RESULT_UPR(ch));
		ad74416h_format_frame(st, st->adc_samples_tx_buf[n++],
				      AD74416H_REG_READ_SELECT,
				      AD74416H_REG_ADC_RESULT(ch));
	}

	ad74416h_format_frame(st, st->adc_samples_tx_buf[n++],
			      AD74416H_REG_NOP, 0);

	spi_message_init(&st->adc_samples_msg);

	for (i = 0; i < n; i++) {
		st->adc_samples_xfer[i] = (struct spi_transfer) {
			.tx_buf = st->adc_samples_tx_buf[i],
			.rx_buf = st->adc_samples_rx_buf[i],
			.len = AD74416H_FRAME_SIZE,
			.cs_change = i < n - 1,
		};

		spi_message_add_tail(&st->adc_samples_xfer[i],
				     &st->adc_samples_msg);
	}

	return 0;
}

static irqreturn_t ad74416h_trigger_handler(int irq, void *p)
{
	struct iio_poll_func *pf = p;
	struct iio_dev *indio_dev = pf->indio_dev;
	struct ad74416h_state *st = iio_priv(indio_dev);
	unsigned int ch, i = 0;
	int ret;

	ret = spi_sync(st->spi, &st->adc_samples_msg);
	if (ret)
		goto out;

	for_each_set_bit(ch, indio_dev->active_scan_mask, AD74416H_CHANNEL_MAX) {
		const u8 *upr = st->adc_samples_rx_buf[2 * i + 1];
		const u8 *lwr = st->adc_samples_rx_buf[2 * i + 2];

		if (ad74416h_check_frame(st, upr, AD74416H_REG_ADC_RESULT_UPR(ch)) ||
		    ad74416h_check_frame(st, lwr, AD74416H_REG_ADC_RESULT(ch)))
			goto out;

		st->scan[i++] = FIELD_GET(AD74416H_CONV_RES_UPR_MSK,
					  get_unaligned_be16(&upr[2])) << 16 |
				get_unaligned_be16(&lwr[2]);
	}

	iio_push_to_buffers_with_ts(indio_dev, st->scan, sizeof(st->scan),
				    pf->timestamp);

out:
	iio_trigger_notify_done(indio_dev->trig);

	return IRQ_HANDLED;
}

static int ad74416h_buffer_postenable(struct iio_dev *indio_dev)
{
	struct ad74416h_state *st = iio_priv(indio_dev);

	return ad74416h_set_adc_conv_seq(st, AD74416H_CONV_SEQ_CONTINUOUS);
}

static int ad74416h_buffer_predisable(struct iio_dev *indio_dev)
{
	struct ad74416h_state *st = iio_priv(indio_dev);
	unsigned int ch, val;
	int ret;

	ret = ad74416h_set_adc_conv_seq(st, AD74416H_CONV_SEQ_STOP_PWR_DOWN);
	if (ret)
		return ret;

	/*
	 * Continuous conversions stop at the end of the current sequence, which
	 * must complete before a new one is started.
	 */
	ret = regmap_read_poll_timeout(st->regmap, AD74416H_REG_LIVE_STATUS,
				       val, !(val & AD74416H_ADC_BUSY_MSK),
				       1000, USEC_PER_SEC);
	if (ret)
		return ret;

	/* Reading the last result of the sequence clears ADC_DATA_RDY. */
	ch = find_last_bit(indio_dev->active_scan_mask, AD74416H_CHANNEL_MAX);
	if (ch < AD74416H_CHANNEL_MAX) {
		ret = regmap_read(st->regmap, AD74416H_REG_ADC_RESULT(ch), &val);
		if (ret)
			return ret;
	}

	return ad74416h_set_adc_channels(st, 0);
}

static int ad74416h_read_raw(struct iio_dev *indio_dev,
			     struct iio_chan_spec const *chan,
			     int *val, int *val2, long info)
{
	struct ad74416h_state *st = iio_priv(indio_dev);
	unsigned int code;
	int ret;

	switch (info) {
	case IIO_CHAN_INFO_RAW:
		if (!chan->output)
			return ad74416h_get_single_adc_result(indio_dev,
							      chan->channel,
							      val);

		ret = regmap_read(st->regmap,
				  AD74416H_REG_DAC_CODE(chan->channel), &code);
		if (ret)
			return ret;

		*val = code;

		return IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		if (chan->output) {
			switch (chan->type) {
			case IIO_VOLTAGE:
				*val = AD74416H_DAC_VOLTAGE_MAX_MV;
				break;
			case IIO_CURRENT:
				*val = AD74416H_DAC_CURRENT_MAX_MA;
				break;
			default:
				return -EINVAL;
			}

			*val2 = AD74416H_DAC_RES_BITS;

			return IIO_VAL_FRACTIONAL_LOG2;
		}

		switch (chan->type) {
		case IIO_VOLTAGE:
			return ad74416h_get_input_voltage_scale(st,
								chan->channel,
								val, val2);
		case IIO_CURRENT:
			return ad74416h_get_input_current_scale(st,
								chan->channel,
								val, val2);
		case IIO_RESISTANCE:
			return ad74416h_get_resistance_scale(st, chan->channel,
							     val, val2);
		default:
			return -EINVAL;
		}
	case IIO_CHAN_INFO_OFFSET:
		return ad74416h_get_input_offset(st, chan->channel, val);
	case IIO_CHAN_INFO_SAMP_FREQ:
		return ad74416h_get_adc_rate(st, chan->channel, val);
	default:
		return -EINVAL;
	}
}

static int ad74416h_write_raw(struct iio_dev *indio_dev,
			      struct iio_chan_spec const *chan,
			      int val, int val2, long info)
{
	struct ad74416h_state *st = iio_priv(indio_dev);
	int ret;

	switch (info) {
	case IIO_CHAN_INFO_RAW:
		if (!chan->output)
			return -EINVAL;

		if (val < 0 || val >= BIT(AD74416H_DAC_RES_BITS))
			return -EINVAL;

		return regmap_write(st->regmap,
				    AD74416H_REG_DAC_CODE(chan->channel), val);
	case IIO_CHAN_INFO_SAMP_FREQ:
		if (!iio_device_claim_direct(indio_dev))
			return -EBUSY;

		ret = ad74416h_set_adc_rate(st, chan->channel, val);
		iio_device_release_direct(indio_dev);

		return ret;
	default:
		return -EINVAL;
	}
}

static int ad74416h_read_avail(struct iio_dev *indio_dev,
			       struct iio_chan_spec const *chan,
			       const int **vals, int *type, int *length,
			       long info)
{
	switch (info) {
	case IIO_CHAN_INFO_SAMP_FREQ:
		*vals = ad74416h_adc_rates;
		*length = ARRAY_SIZE(ad74416h_adc_rates);
		*type = IIO_VAL_INT;

		return IIO_AVAIL_LIST;
	default:
		return -EINVAL;
	}
}

static int ad74416h_reg_access(struct iio_dev *indio_dev, unsigned int reg,
			       unsigned int writeval, unsigned int *readval)
{
	struct ad74416h_state *st = iio_priv(indio_dev);

	if (readval)
		return regmap_read(st->regmap, reg, readval);

	return regmap_write(st->regmap, reg, writeval);
}

static const struct iio_buffer_setup_ops ad74416h_buffer_ops = {
	.postenable = ad74416h_buffer_postenable,
	.predisable = ad74416h_buffer_predisable,
};

static const struct iio_trigger_ops ad74416h_trigger_ops = {
	.validate_device = iio_trigger_validate_own_device,
};

static const struct iio_info ad74416h_info = {
	.read_raw = ad74416h_read_raw,
	.write_raw = ad74416h_write_raw,
	.read_avail = ad74416h_read_avail,
	.update_scan_mode = ad74416h_update_scan_mode,
	.debugfs_reg_access = ad74416h_reg_access,
};

#define AD74416H_DAC_CHANNEL(_type)					\
	{								\
		.type = (_type),					\
		.indexed = 1,						\
		.output = 1,						\
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |		\
				      BIT(IIO_CHAN_INFO_SCALE),		\
	}

#define AD74416H_ADC_CHANNEL(_type, _extra_mask)			\
	{								\
		.type = (_type),					\
		.indexed = 1,						\
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |		\
				      BIT(IIO_CHAN_INFO_SCALE) |	\
				      BIT(IIO_CHAN_INFO_SAMP_FREQ) |	\
				      (_extra_mask),			\
		.info_mask_separate_available =				\
				      BIT(IIO_CHAN_INFO_SAMP_FREQ),	\
		.scan_type = {						\
			.sign = 'u',					\
			.realbits = AD74416H_ADC_RES_BITS,		\
			.storagebits = 32,				\
			.endianness = IIO_CPU,				\
		},							\
	}

#define AD74416H_ADC_VOLTAGE_CHANNEL					\
	AD74416H_ADC_CHANNEL(IIO_VOLTAGE, BIT(IIO_CHAN_INFO_OFFSET))

#define AD74416H_ADC_CURRENT_CHANNEL					\
	AD74416H_ADC_CHANNEL(IIO_CURRENT, BIT(IIO_CHAN_INFO_OFFSET))

static const struct iio_chan_spec ad74416h_voltage_input_channels[] = {
	AD74416H_ADC_VOLTAGE_CHANNEL,
};

static const struct iio_chan_spec ad74416h_voltage_output_channels[] = {
	AD74416H_DAC_CHANNEL(IIO_VOLTAGE),
	AD74416H_ADC_CURRENT_CHANNEL,
};

/*
 * Also used for the loop powered digital input, where the DAC sets the
 * wetting current.
 */
static const struct iio_chan_spec ad74416h_current_output_channels[] = {
	AD74416H_DAC_CHANNEL(IIO_CURRENT),
	AD74416H_ADC_VOLTAGE_CHANNEL,
};

static const struct iio_chan_spec ad74416h_current_input_channels[] = {
	AD74416H_ADC_CURRENT_CHANNEL,
};

/* The DAC sets the loop current limit. */
static const struct iio_chan_spec ad74416h_current_input_loop_channels[] = {
	AD74416H_DAC_CHANNEL(IIO_CURRENT),
	AD74416H_ADC_CURRENT_CHANNEL,
};

static const struct iio_chan_spec ad74416h_resistance_input_channels[] = {
	AD74416H_ADC_CHANNEL(IIO_RESISTANCE, 0),
};

static const struct iio_chan_spec ad74416h_timestamp_channel =
	IIO_CHAN_SOFT_TIMESTAMP(AD74416H_CHANNEL_MAX);

#define AD74416H_CHANNELS(name)						\
	{								\
		.channels = ad74416h_ ## name ## _channels,		\
		.num_channels = ARRAY_SIZE(ad74416h_ ## name ## _channels), \
	}

static const struct ad74416h_channels ad74416h_channels_map[] = {
	[AD74416H_CH_FUNC_HIGH_IMPEDANCE] = AD74416H_CHANNELS(voltage_input),
	[AD74416H_CH_FUNC_VOLTAGE_OUTPUT] = AD74416H_CHANNELS(voltage_output),
	[AD74416H_CH_FUNC_CURRENT_OUTPUT] = AD74416H_CHANNELS(current_output),
	[AD74416H_CH_FUNC_VOLTAGE_INPUT] = AD74416H_CHANNELS(voltage_input),
	[AD74416H_CH_FUNC_CURRENT_INPUT_EXT_POWER] = AD74416H_CHANNELS(current_input),
	[AD74416H_CH_FUNC_CURRENT_INPUT_LOOP_POWER] = AD74416H_CHANNELS(current_input_loop),
	[AD74416H_CH_FUNC_RESISTANCE_INPUT] = AD74416H_CHANNELS(resistance_input),
	[AD74416H_CH_FUNC_DIGITAL_INPUT_LOGIC] = AD74416H_CHANNELS(voltage_input),
	[AD74416H_CH_FUNC_DIGITAL_INPUT_LOOP_POWER] = AD74416H_CHANNELS(current_output),
	[AD74416H_CH_FUNC_CURRENT_OUTPUT_HART] = AD74416H_CHANNELS(current_output),
	[AD74416H_CH_FUNC_CURRENT_INPUT_EXT_POWER_HART] = AD74416H_CHANNELS(current_input),
	[AD74416H_CH_FUNC_CURRENT_INPUT_LOOP_POWER_HART] = AD74416H_CHANNELS(current_input),
};

static int ad74416h_gpo_set(struct gpio_chip *chip, unsigned int offset,
			    int val)
{
	struct ad74416h_state *st = gpiochip_get_data(chip);
	unsigned int real_offset = st->gpo_gpio_offsets[offset];

	return regmap_update_bits(st->regmap,
				  AD74416H_REG_GPIO_CONFIG(real_offset),
				  AD74416H_GPIO_SELECT_MSK |
				  AD74416H_GPIO_GPO_DATA_MSK,
				  FIELD_PREP(AD74416H_GPIO_SELECT_MSK,
					     AD74416H_GPIO_SELECT_GPO) |
				  FIELD_PREP(AD74416H_GPIO_GPO_DATA_MSK, !!val));
}

static int ad74416h_gpo_get_direction(struct gpio_chip *chip,
				      unsigned int offset)
{
	return GPIO_LINE_DIRECTION_OUT;
}

static int ad74416h_gpo_set_config(struct gpio_chip *chip, unsigned int offset,
				   unsigned long config)
{
	struct ad74416h_state *st = gpiochip_get_data(chip);
	unsigned int reg = AD74416H_REG_GPIO_CONFIG(st->gpo_gpio_offsets[offset]);

	switch (pinconf_to_config_param(config)) {
	case PIN_CONFIG_BIAS_DISABLE:
		return regmap_clear_bits(st->regmap, reg,
					 AD74416H_GPIO_WK_PD_EN_MSK);
	case PIN_CONFIG_BIAS_PULL_DOWN:
		return regmap_set_bits(st->regmap, reg,
				       AD74416H_GPIO_WK_PD_EN_MSK);
	case PIN_CONFIG_BIAS_HIGH_IMPEDANCE:
		return regmap_update_bits(st->regmap, reg,
					  AD74416H_GPIO_SELECT_MSK,
					  FIELD_PREP(AD74416H_GPIO_SELECT_MSK,
						     AD74416H_GPIO_SELECT_HIGH_Z));
	default:
		return -ENOTSUPP;
	}
}

static int ad74416h_comp_get(struct gpio_chip *chip, unsigned int offset)
{
	struct ad74416h_state *st = gpiochip_get_data(chip);
	unsigned int val;
	int ret;

	ret = regmap_read(st->regmap, AD74416H_REG_DIN_COMP_OUT, &val);
	if (ret)
		return ret;

	return !!(val & BIT(st->comp_gpio_offsets[offset]));
}

static int ad74416h_comp_get_multiple(struct gpio_chip *chip,
				      unsigned long *mask, unsigned long *bits)
{
	struct ad74416h_state *st = gpiochip_get_data(chip);
	unsigned int offset, val;
	int ret;

	ret = regmap_read(st->regmap, AD74416H_REG_DIN_COMP_OUT, &val);
	if (ret)
		return ret;

	for_each_set_bit(offset, mask, chip->ngpio)
		__assign_bit(offset, bits,
			     val & BIT(st->comp_gpio_offsets[offset]));

	return 0;
}

static int ad74416h_comp_get_direction(struct gpio_chip *chip,
				       unsigned int offset)
{
	return GPIO_LINE_DIRECTION_IN;
}

static int ad74416h_set_comp_debounce(struct ad74416h_state *st,
				      unsigned int channel,
				      unsigned int debounce)
{
	unsigned int val = AD74416H_DIN_DEBOUNCE_LEN - 1;
	unsigned int i;

	for (i = 0; i < AD74416H_DIN_DEBOUNCE_LEN; i++) {
		if (debounce <= ad74416h_debounce_map[i]) {
			val = i;
			break;
		}
	}

	return regmap_update_bits(st->regmap, AD74416H_REG_DIN_CONFIG0(channel),
				  AD74416H_DIN_DEBOUNCE_TIME_MSK,
				  FIELD_PREP(AD74416H_DIN_DEBOUNCE_TIME_MSK, val));
}

static int ad74416h_comp_set_config(struct gpio_chip *chip,
				    unsigned int offset, unsigned long config)
{
	struct ad74416h_state *st = gpiochip_get_data(chip);
	unsigned int channel = st->comp_gpio_offsets[offset];

	switch (pinconf_to_config_param(config)) {
	case PIN_CONFIG_INPUT_DEBOUNCE:
		return ad74416h_set_comp_debounce(st, channel,
						  pinconf_to_config_argument(config));
	default:
		return -ENOTSUPP;
	}
}

static int ad74416h_set_comp_drive_strength(struct ad74416h_state *st,
					    unsigned int channel, u32 strength)
{
	unsigned int max_code = FIELD_MAX(AD74416H_DIN_SINK_MSK);
	unsigned int range = 0, code;

	/*
	 * The low range has 120 uA steps up to 3.72 mA, the high range has
	 * 240 uA steps up to 7.44 mA.
	 */
	if (strength > max_code * AD74416H_DIN_SINK_STEP_UA) {
		range = 1;
		code = min(strength / AD74416H_DIN_SINK_HIGH_STEP_UA, max_code);
	} else {
		code = strength / AD74416H_DIN_SINK_STEP_UA;
	}

	return regmap_update_bits(st->regmap, AD74416H_REG_DIN_CONFIG0(channel),
				  AD74416H_DIN_SINK_RANGE_MSK |
				  AD74416H_DIN_SINK_MSK,
				  FIELD_PREP(AD74416H_DIN_SINK_RANGE_MSK, range) |
				  FIELD_PREP(AD74416H_DIN_SINK_MSK, code));
}

static int ad74416h_parse_channel_config(struct ad74416h_state *st,
					 struct fwnode_handle *node)
{
	struct ad74416h_channel_config *config;
	u32 index;
	int ret;

	ret = fwnode_property_read_u32(node, "reg", &index);
	if (ret)
		return dev_err_probe(st->dev, ret, "Failed to read channel reg\n");

	if (index >= AD74416H_CHANNEL_MAX)
		return dev_err_probe(st->dev, -EINVAL,
				     "Channel index %u is too large\n", index);

	config = &st->channel_configs[index];
	if (config->initialized)
		return dev_err_probe(st->dev, -EINVAL,
				     "Channel %u already initialized\n", index);

	config->func = AD74416H_CH_FUNC_HIGH_IMPEDANCE;
	fwnode_property_read_u32(node, "adi,ch-func", &config->func);

	if (config->func >= ARRAY_SIZE(ad74416h_channels_map) ||
	    !ad74416h_channels_map[config->func].num_channels)
		return dev_err_probe(st->dev, -EINVAL,
				     "Invalid channel function %u\n",
				     config->func);

	config->gpo_comparator = fwnode_property_read_bool(node,
							   "adi,gpo-comparator");

	fwnode_property_read_u32(node, "drive-strength-microamp",
				 &config->drive_strength);

	config->initialized = true;

	return 0;
}

static int ad74416h_parse_channel_configs(struct ad74416h_state *st)
{
	int ret;

	device_for_each_child_node_scoped(st->dev, node) {
		ret = ad74416h_parse_channel_config(st, node);
		if (ret)
			return ret;
	}

	return 0;
}

static int ad74416h_setup_channels(struct iio_dev *indio_dev)
{
	struct ad74416h_state *st = iio_priv(indio_dev);
	const struct ad74416h_channels *map;
	struct iio_chan_spec *channels, *chan;
	unsigned int num_channels = 1; /* timestamp */
	unsigned int i, j;
	int ret;

	for (i = 0; i < AD74416H_CHANNEL_MAX; i++)
		num_channels +=
			ad74416h_channels_map[st->channel_configs[i].func].num_channels;

	channels = devm_kcalloc(st->dev, num_channels, sizeof(*channels),
				GFP_KERNEL);
	if (!channels)
		return -ENOMEM;

	chan = channels;
	for (i = 0; i < AD74416H_CHANNEL_MAX; i++) {
		map = &ad74416h_channels_map[st->channel_configs[i].func];

		for (j = 0; j < map->num_channels; j++, chan++) {
			*chan = map->channels[j];
			chan->channel = i;
			chan->scan_index = chan->output ? -1 : i;
		}

		ret = ad74416h_set_channel_function(st, i,
						    st->channel_configs[i].func);
		if (ret)
			return ret;

		/*
		 * CONV_RATE is not updated by a function change, so set the
		 * 20 SPS reset default explicitly. On the HART functions this
		 * selects the variant that rejects the HART frequencies.
		 */
		ret = ad74416h_set_adc_rate(st, i, 20);
		if (ret)
			return ret;
	}

	*chan = ad74416h_timestamp_channel;

	indio_dev->channels = channels;
	indio_dev->num_channels = num_channels;

	return 0;
}

static int ad74416h_setup_gpios(struct ad74416h_state *st)
{
	struct ad74416h_channel_config *config;
	unsigned int i, val;
	int ret;

	for (i = 0; i < AD74416H_CHANNEL_MAX; i++) {
		config = &st->channel_configs[i];

		/* The sink current is cleared when the function is changed. */
		if (config->func == AD74416H_CH_FUNC_DIGITAL_INPUT_LOGIC ||
		    config->func == AD74416H_CH_FUNC_DIGITAL_INPUT_LOOP_POWER) {
			st->comp_gpio_offsets[st->num_comp_gpios++] = i;

			ret = ad74416h_set_comp_drive_strength(st, i,
							       config->drive_strength);
			if (ret)
				return ret;
		}

		if (config->gpo_comparator) {
			val = FIELD_PREP(AD74416H_GPIO_SELECT_MSK,
					 AD74416H_GPIO_SELECT_DIN) |
			      FIELD_PREP(AD74416H_GPIO_DIN_DO_CH_MSK, i);
		} else {
			val = FIELD_PREP(AD74416H_GPIO_SELECT_MSK,
					 AD74416H_GPIO_SELECT_GPO);
			st->gpo_gpio_offsets[st->num_gpo_gpios++] = i;
		}

		/* The weak pull-down must be disabled on logic outputs. */
		ret = regmap_update_bits(st->regmap, AD74416H_REG_GPIO_CONFIG(i),
					 AD74416H_GPIO_SELECT_MSK |
					 AD74416H_GPIO_DIN_DO_CH_MSK |
					 AD74416H_GPIO_WK_PD_EN_MSK, val);
		if (ret)
			return ret;
	}

	if (st->num_gpo_gpios) {
		st->gpo_gpiochip.owner = THIS_MODULE;
		st->gpo_gpiochip.label = "ad74416h-gpo";
		st->gpo_gpiochip.base = -1;
		st->gpo_gpiochip.ngpio = st->num_gpo_gpios;
		st->gpo_gpiochip.parent = st->dev;
		st->gpo_gpiochip.can_sleep = true;
		st->gpo_gpiochip.set = ad74416h_gpo_set;
		st->gpo_gpiochip.set_config = ad74416h_gpo_set_config;
		st->gpo_gpiochip.get_direction = ad74416h_gpo_get_direction;

		ret = devm_gpiochip_add_data(st->dev, &st->gpo_gpiochip, st);
		if (ret)
			return ret;
	}

	if (st->num_comp_gpios) {
		st->comp_gpiochip.owner = THIS_MODULE;
		st->comp_gpiochip.label = "ad74416h-comp";
		st->comp_gpiochip.base = -1;
		st->comp_gpiochip.ngpio = st->num_comp_gpios;
		st->comp_gpiochip.parent = st->dev;
		st->comp_gpiochip.can_sleep = true;
		st->comp_gpiochip.get = ad74416h_comp_get;
		st->comp_gpiochip.get_multiple = ad74416h_comp_get_multiple;
		st->comp_gpiochip.set_config = ad74416h_comp_set_config;
		st->comp_gpiochip.get_direction = ad74416h_comp_get_direction;

		ret = devm_gpiochip_add_data(st->dev, &st->comp_gpiochip, st);
		if (ret)
			return ret;
	}

	return 0;
}

static int ad74416h_reset(struct ad74416h_state *st)
{
	struct gpio_desc *reset_gpio;
	int ret;

	reset_gpio = devm_gpiod_get_optional(st->dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(reset_gpio))
		return dev_err_probe(st->dev, PTR_ERR(reset_gpio),
				     "Failed to get reset GPIO\n");

	if (reset_gpio) {
		fsleep(AD74416H_RESET_PULSE_US);
		gpiod_set_value_cansleep(reset_gpio, 0);
	} else {
		/* The device must not be accessed before it has powered up. */
		fsleep(AD74416H_RESET_TIME_US);

		ret = regmap_write(st->regmap, AD74416H_REG_CMD_KEY,
				   AD74416H_CMD_KEY_RESET1);
		if (ret)
			return ret;

		ret = regmap_write(st->regmap, AD74416H_REG_CMD_KEY,
				   AD74416H_CMD_KEY_RESET2);
		if (ret)
			return ret;
	}

	fsleep(AD74416H_RESET_TIME_US);

	/* Acknowledge the reset, which also deasserts the ALERT pin. */
	return regmap_write(st->regmap, AD74416H_REG_ALERT_STATUS,
			    AD74416H_RESET_OCCURRED_MSK);
}

static int ad74416h_setup_trigger(struct iio_dev *indio_dev)
{
	struct ad74416h_state *st = iio_priv(indio_dev);
	int ret;

	st->irq = fwnode_irq_get_byname(dev_fwnode(st->dev), "adc_rdy");
	if (st->irq == -EPROBE_DEFER)
		return st->irq;

	/* Fall back to polling for conversion results. */
	if (st->irq < 0) {
		st->irq = 0;
		return 0;
	}

	ret = devm_request_irq(st->dev, st->irq, ad74416h_adc_data_interrupt,
			       0, indio_dev->name, indio_dev);
	if (ret)
		return dev_err_probe(st->dev, ret, "Failed to request irq\n");

	st->trig = devm_iio_trigger_alloc(st->dev, "%s-dev%d", indio_dev->name,
					  iio_device_id(indio_dev));
	if (!st->trig)
		return -ENOMEM;

	st->trig->ops = &ad74416h_trigger_ops;
	iio_trigger_set_drvdata(st->trig, st);

	ret = devm_iio_trigger_register(st->dev, st->trig);
	if (ret)
		return ret;

	indio_dev->default_trigger = st->trig;

	return 0;
}

static int ad74416h_probe(struct spi_device *spi)
{
	static const char * const regulator_names[] = {
		"avdd-hi", "avdd-lo", "avss", "avcc", "dvcc", "do-vdd",
	};
	struct device *dev = &spi->dev;
	struct ad74416h_state *st;
	struct iio_dev *indio_dev;
	bool internal_ref;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*st));
	if (!indio_dev)
		return -ENOMEM;

	st = iio_priv(indio_dev);
	st->spi = spi;
	st->dev = dev;

	ret = devm_mutex_init(dev, &st->lock);
	if (ret)
		return ret;

	init_completion(&st->adc_data_completion);

	ret = devm_regulator_bulk_get_enable(dev, ARRAY_SIZE(regulator_names),
					     regulator_names);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to enable regulators\n");

	ret = devm_regulator_get_enable_optional(dev, "refio");
	if (ret < 0 && ret != -ENODEV)
		return dev_err_probe(dev, ret,
				     "Failed to enable REFIO regulator\n");

	internal_ref = ret == -ENODEV;

	st->dev_addr = 0;
	device_property_read_u32(dev, "adi,device-addr", &st->dev_addr);
	if (st->dev_addr > FIELD_MAX(AD74416H_FRAME_DEV_ADDR_MSK))
		return dev_err_probe(dev, -EINVAL, "Invalid device address %u\n",
				     st->dev_addr);

	st->regmap = devm_regmap_init(dev, NULL, st, &ad74416h_regmap_config);
	if (IS_ERR(st->regmap))
		return PTR_ERR(st->regmap);

	ret = ad74416h_reset(st);
	if (ret)
		return ret;

	if (internal_ref) {
		ret = regmap_set_bits(st->regmap, AD74416H_REG_PWR_OPTIM_CONFIG,
				      AD74416H_REF_EN_MSK);
		if (ret)
			return ret;
	}

	indio_dev->name = "ad74416h";
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->info = &ad74416h_info;

	ret = ad74416h_parse_channel_configs(st);
	if (ret)
		return ret;

	ret = ad74416h_setup_channels(indio_dev);
	if (ret)
		return ret;

	ret = ad74416h_setup_gpios(st);
	if (ret)
		return ret;

	ret = ad74416h_set_adc_conv_seq(st, AD74416H_CONV_SEQ_STOP_PWR_DOWN);
	if (ret)
		return ret;

	ret = ad74416h_setup_trigger(indio_dev);
	if (ret)
		return ret;

	ret = devm_iio_triggered_buffer_setup(dev, indio_dev,
					      iio_pollfunc_store_time,
					      ad74416h_trigger_handler,
					      &ad74416h_buffer_ops);
	if (ret)
		return ret;

	return devm_iio_device_register(dev, indio_dev);
}

static const struct of_device_id ad74416h_of_match[] = {
	{ .compatible = "adi,ad74416h" },
	{ }
};
MODULE_DEVICE_TABLE(of, ad74416h_of_match);

static const struct spi_device_id ad74416h_spi_id[] = {
	{ .name = "ad74416h" },
	{ }
};
MODULE_DEVICE_TABLE(spi, ad74416h_spi_id);

static struct spi_driver ad74416h_driver = {
	.driver = {
		.name = "ad74416h",
		.of_match_table = ad74416h_of_match,
	},
	.probe = ad74416h_probe,
	.id_table = ad74416h_spi_id,
};

static int __init ad74416h_register_driver(struct spi_driver *spi)
{
	crc8_populate_msb(ad74416h_crc8_table, AD74416H_CRC_POLYNOMIAL);

	return spi_register_driver(spi);
}

static void __exit ad74416h_unregister_driver(struct spi_driver *spi)
{
	spi_unregister_driver(spi);
}

module_driver(ad74416h_driver, ad74416h_register_driver,
	      ad74416h_unregister_driver);

MODULE_AUTHOR("Antoniu Miclaus <antoniu.miclaus@analog.com>");
MODULE_DESCRIPTION("Analog Devices AD74416H quad-channel software configurable I/O driver");
MODULE_LICENSE("GPL");
