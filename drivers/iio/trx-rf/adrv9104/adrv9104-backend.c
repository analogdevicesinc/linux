// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright 2026 Analog Devices Inc.
 */
#include "linux/dev_printk.h"
#include "linux/stddef.h"
#include <linux/bitfield.h>
#include <linux/bitmap.h>
#include <linux/delay.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/time64.h>

#include <linux/iio/iio.h>
#include <linux/iio/backend.h>

#include "adrv9104.h"
#include "adrv9104-backend.h"

#include "device_profile_ssi_t.h"

#define ADRV9104_BACK_REG_CONFIG		0xc
#define   ADRV9104_BACK_IS_CMOS_MSK		BIT(7)
#define   ADRV9104_BACK_TX_REF_CLK_MSK		GENMASK(11, 10)
#define ADRV9104_BACK_RX_REG_CTRL		0x44
#define   ADRV9104_BACK_R1_MODE_MSK		BIT(2)
#define ADRV9104_BACK_TX_REG_CTRL2		0x48
#define   ADRV9104_BACK_SSI_N_LANES_MSK		GENMASK(12, 8)
#define   ADRV9104_BACK_SSI_SDR_DDR_N_MSK	BIT(16)
#define ADRV9104_BACK_TX_REG_RATE		0x4c
#define   ADRV9104_BACK_SSI_RATE_MSK		GENMASK(7, 0)
#define ADRV9104_BACK_REG_STATUS1		0x58
#define ADRV9104_BACK_REG_CHAN_STATUS(c)	(0x404 + (c) * 0x40)
#define   ADRV9104_BACK_CHAN_PN_OOS		BIT(1)
#define   ADRV9104_BACK_CHAN_PN_ERR		BIT(2)
#define   ADRV9104_BACK_CHAN_PN_MSK		GENMASK(2, 1)

/* Every backend has two channels: I and Q */
#define ADRV9104_BACK_N_CHANS			2

enum {
	ADRV9104_TX_REF_CLK_OWN,
	ADRV9104_TX_REF_CLK_RX1,
	ADRV9104_TX_REF_CLK_RX2,
	ADRV9104_TX_REF_CLK_MAX
};

static const unsigned long adrv9104_valid_scan_masks[ADRV9104_CHAN_MAX] = {
	GENMASK(ADRV9104_RX1_Q_SCAN, ADRV9104_RX1_I_SCAN),
	GENMASK(ADRV9104_RX2_Q_SCAN, ADRV9104_RX2_I_SCAN),
	GENMASK(ADRV9104_TX_Q_SCAN, ADRV9104_TX_I_SCAN),
};

enum {
	ADRV9104_TX_DDS_I,
	ADRV9104_TX_DDS_Q,
};

static int adrv9104_backend_channel_set(struct iio_dev *indio_dev, const struct adrv9104_chan *chan,
					unsigned long buf_mask, bool enable)
{
	struct adrv9104_rf_phy *phy = adrv9104_chan_to_phy(chan);
	unsigned int bit;
	int ret;

	guard(mutex)(&phy->lock);

	if (!chan->enabled)
		return -ENODEV;

	iio_for_each_active_channel(indio_dev, bit) {
		if (!test_bit(bit, &buf_mask))
			continue;

		/*
		 * Even bits are for I channels which is index 0. Odd bits are for Q channels which
		 * is index 1. Take care that if we do add support for rx2tx this will not hold
		 * true!
		 */
		dev_info(indio_dev->dev.parent, "Handle chan: %u, port: %u, scan: %u, enable:%u\n",
			 chan->idx, chan->port, bit, enable);

		if (enable) {
			if (chan->port == ADI_RX) {
				ret = iio_backend_chan_enable(chan->back, bit % 2);
				if (ret)
					return ret;
			} else {
				ret = iio_backend_data_source_set(chan->back, bit % 2,
								  IIO_BACKEND_EXTERNAL);
				if (ret)
					return ret;
			}

			continue;
		}

		if (chan->port == ADI_RX) {
			ret = iio_backend_chan_disable(chan->back, bit % 2);
			if (ret)
				return ret;

			continue;
		}

		ret = iio_backend_data_source_set(chan->back, bit % 2,
						  IIO_BACKEND_INTERNAL_CONTINUOUS_WAVE);
		if (ret)
			return ret;
	}

	return 0;
}

static int adrv9104_tx_preenable(struct iio_dev *indio_dev)
{
	struct adrv9104_rf_phy *phy = iio_priv(indio_dev);

	return adrv9104_backend_channel_set(indio_dev, &phy->tx_channel.channel,
					    adrv9104_valid_scan_masks[ADRV9104_TX], true);
}

static int adrv9104_tx_postdisable(struct iio_dev *indio_dev)
{
	struct adrv9104_rf_phy *phy = iio_priv(indio_dev);

	return adrv9104_backend_channel_set(indio_dev, &phy->tx_channel.channel,
					    adrv9104_valid_scan_masks[ADRV9104_TX], false);
}

static int adrv9104_rx1_preenable(struct iio_dev *indio_dev)
{
	struct adrv9104_rf_phy *phy = iio_priv(indio_dev);

	return adrv9104_backend_channel_set(indio_dev, &phy->rx_channels[ADRV9104_RX1].channel,
					    adrv9104_valid_scan_masks[ADRV9104_RX1], true);
}

static int adrv9104_rx1_postdisable(struct iio_dev *indio_dev)
{
	struct adrv9104_rf_phy *phy = iio_priv(indio_dev);

	return adrv9104_backend_channel_set(indio_dev, &phy->rx_channels[ADRV9104_RX1].channel,
					    adrv9104_valid_scan_masks[ADRV9104_RX1], false);
}

static int adrv9104_rx2_preenable(struct iio_dev *indio_dev)
{
	struct adrv9104_rf_phy *phy = iio_priv(indio_dev);

	return adrv9104_backend_channel_set(indio_dev, &phy->rx_channels[ADRV9104_RX2].channel,
					    adrv9104_valid_scan_masks[ADRV9104_RX2], true);
}

static int adrv9104_rx2_postdisable(struct iio_dev *indio_dev)
{
	struct adrv9104_rf_phy *phy = iio_priv(indio_dev);

	return adrv9104_backend_channel_set(indio_dev, &phy->rx_channels[ADRV9104_RX2].channel,
					    adrv9104_valid_scan_masks[ADRV9104_RX2], false);
}

static bool adrv9104_validate_scan_mask(const unsigned long *scan_mask,
					const unsigned long *allowed_mask)
{
	if (bitmap_weight_andnot(scan_mask, allowed_mask, ADRV9104_MAX_SCAN))
		return false;

	return true;
}

static bool adrv9104_tx_validate_scan_mask(struct iio_dev *indio_dev,
					   const unsigned long *scan_mask)
{
	return adrv9104_validate_scan_mask(scan_mask, &adrv9104_valid_scan_masks[ADRV9104_TX]);
}

static bool adrv9104_rx1_validate_scan_mask(struct iio_dev *indio_dev,
					    const unsigned long *scan_mask)
{
	return adrv9104_validate_scan_mask(scan_mask, &adrv9104_valid_scan_masks[ADRV9104_RX1]);
}

static bool adrv9104_rx2_validate_scan_mask(struct iio_dev *indio_dev,
					    const unsigned long *scan_mask)
{
	return adrv9104_validate_scan_mask(scan_mask, &adrv9104_valid_scan_masks[ADRV9104_RX2]);
}

static const char * const adrv9104_rx_backend_names[] = {
	"rx1-backend",
	"rx2-backend",
};

static const struct iio_buffer_setup_ops adrv9104_tx_buffer_ops = {
	.preenable = adrv9104_tx_preenable,
	.postdisable = adrv9104_tx_postdisable,
	.validate_scan_mask = adrv9104_tx_validate_scan_mask,
};

static const struct iio_buffer_setup_ops adrv9104_rx_buffer_ops[] = {
	{
		.preenable = adrv9104_rx1_preenable,
		.postdisable = adrv9104_rx1_postdisable,
		.validate_scan_mask = adrv9104_rx1_validate_scan_mask,
	},
	{
		.preenable = adrv9104_rx2_preenable,
		.postdisable = adrv9104_rx2_postdisable,
		.validate_scan_mask = adrv9104_rx2_validate_scan_mask,
	}
};

static int adrv9104_backend_set_ssi_type(struct adrv9104_rf_phy *phy, struct adrv9104_chan *chan)
{
	unsigned int val, reg, divider;
	ssiNumLane_e n_lanes;
	bool ddr_en;
	int ret;

	if (chan->port == ADI_TX) {
		n_lanes = phy->profile.txConfig[chan->idx].txSsiConfig.numLaneSel;
		ddr_en = phy->profile.txConfig[chan->idx].txSsiConfig.ddrEn;
		reg = ADRV9104_BACK_TX_REG_CTRL2;
	} else {
		n_lanes = phy->profile.rxConfig[chan->idx].rxSsiConfig.numLaneSel;
		ddr_en = phy->profile.rxConfig[chan->idx].rxSsiConfig.ddrEn;
		reg = ADRV9104_BACK_RX_REG_CTRL;
	}

	ret = iio_backend_reg_read(chan->back, reg, &val);
	if (ret)
		return ret;

	val &= ~(ADRV9104_BACK_SSI_N_LANES_MSK | ADRV9104_BACK_SSI_SDR_DDR_N_MSK);

	switch (n_lanes) {
	case SSI_1_LANE:
		val |= FIELD_PREP(ADRV9104_BACK_SSI_N_LANES_MSK, 1);
		break;
	case SSI_2_LANE:
		if (chan->ssi_type == SSI_TYPE_CMOS)
			return -EINVAL;
		val |= FIELD_PREP(ADRV9104_BACK_SSI_N_LANES_MSK, 2);
		break;
	case SSI_4_LANE:
		if (chan->ssi_type != SSI_TYPE_CMOS)
			return -EINVAL;
		val |= FIELD_PREP(ADRV9104_BACK_SSI_N_LANES_MSK, 4);
		break;
	default:
		return -EINVAL;
	}

	/* The HDL bit is SDR_DDR_N, so set it for SDR. LVDS is always DDR. */
	if (chan->ssi_type == SSI_TYPE_CMOS)
		val |= FIELD_PREP(ADRV9104_BACK_SSI_SDR_DDR_N_MSK, !ddr_en);

	ret = iio_backend_reg_write(chan->back, reg, val);
	if (ret)
		return ret;

	if (chan->port == ADI_RX)
		return 0;

	ret = iio_backend_reg_read(chan->back, ADRV9104_BACK_REG_STATUS1, &divider);
	if (ret)
		return ret;

	/* in LVDS, data type is always DDR */
	if (chan->ssi_type == SSI_TYPE_LVDS)
		ddr_en = true;

	val = 32 / ((1 << n_lanes) * (1 + ddr_en) * divider) - 1;

	return iio_backend_reg_write(chan->back, ADRV9104_BACK_TX_REG_RATE,
				     FIELD_PREP(ADRV9104_BACK_SSI_RATE_MSK, val));
}

int adrv9104_backend_get(struct adrv9104_rf_phy *phy, struct adrv9104_chan *chan,
			 struct iio_dev *indio_dev, struct iio_chan_spec *dds_base_chan)
{
	const struct iio_buffer_setup_ops *setup_ops;
	const char *back_name;
	int ret;

	if (chan->port == ADI_TX) {
		setup_ops = &adrv9104_tx_buffer_ops;
		back_name = "tx-backend";
	} else {
		setup_ops = &adrv9104_rx_buffer_ops[chan->idx];
		back_name = adrv9104_rx_backend_names[chan->idx];
	}

	chan->back = devm_iio_backend_get(phy->dev, back_name);
	if (IS_ERR(chan->back))
		return PTR_ERR(chan->back);

	ret = devm_iio_backend_request_buffer_with_ops(phy->dev, chan->back, indio_dev, setup_ops);
	if (ret)
		return ret;

	if (chan->port == ADI_RX)
		/* For now just go with split mode */
		return iio_backend_reg_write(chan->back, ADRV9104_BACK_RX_REG_CTRL,
					     FIELD_PREP(ADRV9104_BACK_R1_MODE_MSK, 1));

	/* Position for ADRV9104_TX_DDS_CHAN() channels */
	ret = iio_backend_extend_chan_spec(chan->back, dds_base_chan);
	if (ret)
		return ret;

	return iio_backend_extend_chan_spec(chan->back, &dds_base_chan[1]);
}

static const char * const adrv9104_tx_clk[ADRV9104_TX_REF_CLK_MAX] = {
	"OWN REF", "RX1 REF", "RX2 REF"
};

int adrv9104_backend_get_tx_ref_clock(struct adrv9104_rf_phy *phy)
{
	struct adrv9104_tx *tx = &phy->tx_channel;
	unsigned int val;
	int ret;

	/* We can't have backends with different SSI interfaces. So, let's just read for TX. */
	ret = iio_backend_reg_read(tx->channel.back, ADRV9104_BACK_REG_CONFIG, &val);
	if (ret)
		return ret;

	tx->tx_ref_clock = FIELD_GET(ADRV9104_BACK_TX_REF_CLK_MSK, val);
	if (tx->tx_ref_clock > ADRV9104_TX_REF_CLK_RX2)
		return dev_err_probe(phy->dev, -EINVAL, "Got Invalid TX ref clock(%u) from HW\n",
				     tx->tx_ref_clock);

	dev_dbg(phy->dev, "Tx SSI clk driven by %s\n", adrv9104_tx_clk[tx->tx_ref_clock]);
	return 0;
}

int adrv9104_backend_get_ssi_type(struct adrv9104_rf_phy *phy)
{
	enum iio_backend_interface_type type;
	struct adrv9104_chan *chan;
	int ret;

	/* The SSI type is a per port HDL synthesis option. */
	adrv9104_for_each_chan(phy, chan) {
		ret = iio_backend_interface_type_get(chan->back, &type);
		if (ret)
			return ret;

		chan->ssi_type = type == IIO_BACKEND_INTERFACE_SERIAL_CMOS ?
				 SSI_TYPE_CMOS : SSI_TYPE_LVDS;
	}

	return 0;
}

struct iio_backend *adrv9104_backend_get_from_chan(struct iio_dev *indio_dev,
						   uintptr_t private,
						   const struct iio_chan_spec *chan)
{
	struct adrv9104_rf_phy *phy = iio_priv(indio_dev);

	/* Only get's called for the TX DDS channel extension */
	return phy->tx_channel.channel.back;
}

static const struct {
	enum iio_backend_test_pattern rx;
	enum iio_backend_data_source tx;
} adrv9104_ssi_patterns[] = {
	[ADI_ADRV910X_SSI_TESTMODE_DATA_NORMAL] = {
		IIO_BACKEND_NO_TEST_PATTERN, IIO_BACKEND_INTERNAL_CONTINUOUS_WAVE
	},
	[ADI_ADRV910X_SSI_TESTMODE_DATA_RAMP_NIBBLE] = {
		IIO_BACKEND_ADI_RAMP_NIBBLE, IIO_BACKEND_INTERNAL_RAMP_NIBBLE
	},
	[ADI_ADRV910X_SSI_TESTMODE_DATA_RAMP_16_BIT] = {
		IIO_BACKEND_RAMP_16BIT, IIO_BACKEND_INTERNAL_RAMP_16BIT
	},
	[ADI_ADRV910X_SSI_TESTMODE_DATA_PRBS15] = {
		IIO_BACKEND_PRBS15, IIO_BACKEND_INTERNAL_PRBS15
	},
	[ADI_ADRV910X_SSI_TESTMODE_DATA_PRBS7] = {
		IIO_BACKEND_PRBS7, IIO_BACKEND_INTERNAL_PRBS7
	},
};

int adrv9104_backend_ssi_test_set(struct adrv9104_chan *chan,
				  adi_adrv910x_SsiTestModeData_e pattern)
{
	int ret;

	if (pattern >= ARRAY_SIZE(adrv9104_ssi_patterns) ||
	    pattern == ADI_ADRV910X_SSI_TESTMODE_DATA_FIXED_PATTERN)
		return -EINVAL;

	for (unsigned int c = 0; c < ADRV9104_BACK_N_CHANS; c++) {
		if (chan->port == ADI_RX)
			ret = iio_backend_test_pattern_set(chan->back, c,
							   adrv9104_ssi_patterns[pattern].rx);
		else
			ret = iio_backend_data_source_set(chan->back, c,
							  adrv9104_ssi_patterns[pattern].tx);
		if (ret)
			return ret;
	}

	return 0;
}

/*
 * The channel status in the core is not live. The PN monitor flags are collected for this many
 * core clock cycles and only then published. Any published error sets the sticky status bits and
 * clearing them only works while the last published value is clean.
 */
#define ADRV9104_BACK_STATUS_UPDATE_CYCLES	64
/* Core clock cycles to check the PN monitor for (at least two updates) */
#define ADRV9104_BACK_PN_CHECK_CYCLES		128

/* The core clock follows from the interface settings: 32 bits (I/Q) per sample. */
static int adrv9104_backend_rx_core_clk(struct adrv9104_chan *chan, u64 *core_hz)
{
	struct adrv9104_rf_phy *phy = adrv9104_chan_to_phy(chan);
	const ssiConfig_t *ssi = &phy->profile.rxConfig[chan->idx].rxSsiConfig;
	/* in LVDS, data type is always DDR */
	bool ddr = chan->ssi_type == SSI_TYPE_LVDS || ssi->ddrEn;
	unsigned int ratio;
	int ret;

	/* Interface clock to core clock ratio */
	ret = iio_backend_reg_read(chan->back, ADRV9104_BACK_REG_STATUS1, &ratio);
	if (ret)
		return ret;
	if (!ratio)
		return -EIO;

	*core_hz = div_u64((u64)chan->rate * 32, (1 << ssi->numLaneSel) * (1 + ddr) * ratio);
	if (!*core_hz)
		return -EINVAL;

	return 0;
}

/*
 * Check I and Q together. The caller just changed something (eg: interface delays), so first wait
 * for the stale status to go away and for the PN monitor to get back in sync (a few samples, well
 * within one update). Then clear both channels, look at the data and read both.
 *
 * \note: In theory we woulk use the standard backend API iio_backend_chan_status() for this. The
 * issue is that it checks a channel per call wich would double the sleep time on the RX sweep.
 * That and the lack of upstream users to propose something like iio_backend_chan_group_status()
 * makes it cleaner to just implement the check here.
 */
static int adrv9104_backend_ssi_rx_check(struct adrv9104_chan *chan,
					 unsigned int status[ADRV9104_BACK_N_CHANS])
{
	unsigned long update_us, check_us;
	u64 core_hz;
	int ret;

	ret = adrv9104_backend_rx_core_clk(chan, &core_hz);
	if (ret)
		return ret;

	update_us = DIV64_U64_ROUND_UP(ADRV9104_BACK_STATUS_UPDATE_CYCLES * USEC_PER_SEC, core_hz);
	check_us = DIV64_U64_ROUND_UP(ADRV9104_BACK_PN_CHECK_CYCLES * USEC_PER_SEC, core_hz);

	fsleep(4 * update_us);

	for (unsigned int c = 0; c < ADRV9104_BACK_N_CHANS; c++) {
		ret = iio_backend_reg_write(chan->back, ADRV9104_BACK_REG_CHAN_STATUS(c),
					    ADRV9104_BACK_CHAN_PN_MSK);
		if (ret)
			return ret;
	}

	fsleep(max(USEC_PER_MSEC, check_us));

	for (unsigned int c = 0; c < ADRV9104_BACK_N_CHANS; c++) {
		ret = iio_backend_reg_read(chan->back, ADRV9104_BACK_REG_CHAN_STATUS(c),
					   &status[c]);
		if (ret)
			return ret;
	}

	return 0;
}

int adrv9104_backend_ssi_rx_status(struct adrv9104_chan *chan, bool *error)
{
	unsigned int status[ADRV9104_BACK_N_CHANS];
	int ret;

	ret = adrv9104_backend_ssi_rx_check(chan, status);
	if (ret)
		return ret;

	/* I and Q are one check: any error means the point is bad */
	*error = false;
	for (unsigned int c = 0; c < ADRV9104_BACK_N_CHANS; c++)
		*error |= !!(status[c] & ADRV9104_BACK_CHAN_PN_MSK);

	return 0;
}

ssize_t adrv9104_backend_ssi_rx_status_print(struct adrv9104_chan *chan, char *buf, size_t len)
{
	unsigned int status[ADRV9104_BACK_N_CHANS];
	ssize_t n = 0;
	int ret;

	ret = adrv9104_backend_ssi_rx_check(chan, status);
	if (ret)
		return ret;

	for (unsigned int c = 0; c < ADRV9104_BACK_N_CHANS; c++) {
		const char *iq = c == 0 ? "i" : "q";

		/* PN_ERR is cleared when out of sync, so check OOS first */
		if (status[c] & ADRV9104_BACK_CHAN_PN_OOS)
			n += scnprintf(buf + n, len - n, "rx%u_%s: Out of Sync.\n", chan->idx, iq);
		else if (status[c] & ADRV9104_BACK_CHAN_PN_ERR)
			n += scnprintf(buf + n, len - n, "rx%u_%s: Spurious Out of Sync.\n",
				       chan->idx, iq);
		else
			n += scnprintf(buf + n, len - n, "rx%u_%s: OK.\n", chan->idx, iq);
	}

	return n;
}

int adrv9104_backend_setup(struct adrv9104_rf_phy *phy, struct adrv9104_chan *chan)
{
	int ret;

	if (chan->port == ADI_TX) {
		ret = iio_backend_set_sampling_freq(chan->back, ADRV9104_TX_DDS_I, chan->rate);
		if (ret)
			return ret;

		ret = iio_backend_set_sampling_freq(chan->back, ADRV9104_TX_DDS_Q, chan->rate);
		if (ret)
			return ret;
	}

	return adrv9104_backend_set_ssi_type(phy, chan);
}
