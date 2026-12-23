// SPDX-License-Identifier: GPL-2.0
/*
 * ADRV9104 SSI interface tuning
 *
 * Copyright 2026 Analog Devices Inc.
 */
#include <linux/bitmap.h>
#include <linux/delay.h>
#include <linux/dev_printk.h>
#include <linux/errno.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/time64.h>
#include <linux/types.h>

#include "adi_adrv910x_ssi.h"
#include "adi_adrv910x_ssi_types.h"

#include "adrv9104.h"
#include "adrv9104-backend.h"

/*
 * At low rates, the TX interface takes some samples to settle after a delay change (measured: about
 * 6 at 24kSPS) and a check done in the meantime reports errors.
 */
#define ADRV9104_SSI_TX_SETTLE_SAMPLES	16

static const char *adrv9104_port_str(const struct adrv9104_chan *chan)
{
	if (chan->port == ADI_TX)
		return "TX";

	return chan->idx ? "RX2" : "RX1";
}

static ssiDataFormat_e adrv9104_ssi_data_format(const struct adrv9104_rf_phy *phy,
						const struct adrv9104_chan *chan)
{
	if (chan->port == ADI_TX)
		return phy->profile.txConfig[chan->idx].txSsiConfig.ssiDataFormatSel;

	return phy->profile.rxConfig[chan->idx].rxSsiConfig.ssiDataFormatSel;
}

static adi_adrv910x_SsiTestModeData_e adrv9104_ssi_tune_pattern(const struct adrv9104_chan *chan)
{
	if (chan->ssi_type == SSI_TYPE_LVDS)
		return ADI_ADRV910X_SSI_TESTMODE_DATA_PRBS15;

	return ADI_ADRV910X_SSI_TESTMODE_DATA_RAMP_NIBBLE;
}

static void adrv9104_ssi_delays_store(struct adrv9104_rf_phy *phy,
				      const struct adrv9104_chan *chan, u8 clk, u8 data)
{
	struct adi_adrv910x_SsiCalibrationCfg *delays = &phy->ssi_delays;

	if (chan->port == ADI_TX) {
		delays->txClkDelay = clk;
		delays->txStrobeDelay = data;
		delays->txIDataDelay = data;
		delays->txQDataDelay = data;
	} else {
		delays->rxClkDelay[chan->idx] = clk;
		delays->rxStrobeDelay[chan->idx] = data;
		delays->rxIDataDelay[chan->idx] = data;
		delays->rxQDataDelay[chan->idx] = data;
	}
}

static int adrv9104_ssi_point_write(struct adrv9104_rf_phy *phy,
				    const struct adrv9104_chan *chan, u8 clk, u8 data)
{
	adrv9104_ssi_delays_store(phy, chan, clk, data);

	return adrv9104_api_call(phy, adi_adrv910x_Ssi_Delay_Configure, chan->ssi_type,
				 &phy->ssi_delays);
}

/*
 * The delays API writes (or reads) the delays of all ports, but only the registers of the given SSI
 * type. LVDS and CMOS have their own registers for every port so, with mixed types, a call per type
 * in use (by the enabled ports) is needed.
 */
static unsigned long adrv9104_ssi_types(struct adrv9104_rf_phy *phy)
{
	struct adrv9104_chan *chan;
	unsigned long types = 0;

	adrv9104_for_each_enabled_chan(phy, chan)
		types |= BIT(chan->ssi_type);

	return types;
}

static void adrv9104_ssi_delays_copy(struct adi_adrv910x_SsiCalibrationCfg *dst,
				     const struct adi_adrv910x_SsiCalibrationCfg *src,
				     const struct adrv9104_chan *chan)
{
	if (chan->port == ADI_TX) {
		dst->txClkDelay = src->txClkDelay;
		dst->txRefClkDelay = src->txRefClkDelay;
		dst->txStrobeDelay = src->txStrobeDelay;
		dst->txIDataDelay = src->txIDataDelay;
		dst->txQDataDelay = src->txQDataDelay;
		return;
	}

	dst->rxClkDelay[chan->idx] = src->rxClkDelay[chan->idx];
	dst->rxStrobeDelay[chan->idx] = src->rxStrobeDelay[chan->idx];
	dst->rxIDataDelay[chan->idx] = src->rxIDataDelay[chan->idx];
	dst->rxQDataDelay[chan->idx] = src->rxQDataDelay[chan->idx];
}

/* Only the delays of the enabled ports are read back. */
int adrv9104_ssi_delays_get(struct adrv9104_rf_phy *phy,
			    struct adi_adrv910x_SsiCalibrationCfg *delays)
{
	struct adi_adrv910x_SsiCalibrationCfg tmp[SSI_TYPE_LVDS + 1];
	unsigned long types = adrv9104_ssi_types(phy);
	struct adrv9104_chan *chan;
	unsigned int type;
	int ret;

	for_each_set_bit(type, &types, SSI_TYPE_LVDS + 1) {
		ret = adrv9104_api_call(phy, adi_adrv910x_Ssi_Delay_Inspect, type, &tmp[type]);
		if (ret)
			return ret;
	}

	adrv9104_for_each_enabled_chan(phy, chan)
		adrv9104_ssi_delays_copy(delays, &tmp[chan->ssi_type], chan);

	return 0;
}

int adrv9104_ssi_delays_apply(struct adrv9104_rf_phy *phy)
{
	unsigned long types = adrv9104_ssi_types(phy);
	unsigned int type;
	int ret;

	for_each_set_bit(type, &types, SSI_TYPE_LVDS + 1) {
		ret = adrv9104_api_call(phy, adi_adrv910x_Ssi_Delay_Configure, type,
					&phy->ssi_delays);
		if (ret)
			return ret;
	}

	return 0;
}

int adrv9104_ssi_test_start(struct adrv9104_rf_phy *phy, struct adrv9104_chan *chan,
			    adi_adrv910x_SsiTestModeData_e pattern)
{
	ssiDataFormat_e fmt = adrv9104_ssi_data_format(phy, chan);
	struct adi_adrv910x_RxSsiTestModeCfg cfg = {
		.testData = pattern,
	};
	int ret;

	ret = adrv9104_backend_ssi_test_set(chan, pattern);
	if (ret)
		return ret;

	if (chan->port == ADI_TX) {
		struct adi_adrv910x_TxSsiTestModeCfg tx_cfg = {
			.testData = pattern,
		};

		return adrv9104_api_call(phy, adi_adrv910x_Ssi_Tx_TestMode_Configure, chan->number,
					 chan->ssi_type, fmt, &tx_cfg);
	}

	return adrv9104_api_call(phy, adi_adrv910x_ssi_Rx_TestMode_Configure, chan->number,
				 chan->ssi_type, fmt, &cfg);
}

int adrv9104_ssi_test_stop(struct adrv9104_rf_phy *phy, struct adrv9104_chan *chan)
{
	ssiDataFormat_e fmt = adrv9104_ssi_data_format(phy, chan);
	int ret, ret2;

	if (chan->port == ADI_TX) {
		struct adi_adrv910x_TxSsiTestModeCfg cfg = {
			.testData = ADI_ADRV910X_SSI_TESTMODE_DATA_NORMAL,
		};

		ret = adrv9104_api_call(phy, adi_adrv910x_Ssi_Tx_TestMode_Configure, chan->number,
					chan->ssi_type, fmt, &cfg);
	} else {
		struct adi_adrv910x_RxSsiTestModeCfg cfg = {
			.testData = ADI_ADRV910X_SSI_TESTMODE_DATA_NORMAL,
		};

		ret = adrv9104_api_call(phy, adi_adrv910x_ssi_Rx_TestMode_Configure, chan->number,
					chan->ssi_type, fmt, &cfg);
	}

	ret2 = adrv9104_backend_ssi_test_set(chan, ADI_ADRV910X_SSI_TESTMODE_DATA_NORMAL);

	return ret ?: ret2;
}

int adrv9104_ssi_tx_status(struct adrv9104_rf_phy *phy, struct adrv9104_chan *chan,
			   adi_adrv910x_SsiTestModeData_e pattern,
			   struct adi_adrv910x_TxSsiTestModeStatus *status)
{
	ssiDataFormat_e fmt = adrv9104_ssi_data_format(phy, chan);
	struct adi_adrv910x_TxSsiTestModeCfg cfg = {
		.testData = pattern,
	};

	/* Let the interface settle after a delay change */
	fsleep(DIV_ROUND_UP(ADRV9104_SSI_TX_SETTLE_SAMPLES * USEC_PER_SEC, chan->rate));

	return adrv9104_api_call(phy, adi_adrv910x_Ssi_Tx_TestMode_Status_Inspect, chan->number,
				 chan->ssi_type, fmt, &cfg, status);
}

static int adrv9104_ssi_check(struct adrv9104_rf_phy *phy, struct adrv9104_chan *chan,
			      adi_adrv910x_SsiTestModeData_e pattern, bool *error)
{
	struct adi_adrv910x_TxSsiTestModeStatus status = {};
	int ret;

	if (chan->port == ADI_RX)
		return adrv9104_backend_ssi_rx_status(chan, error);

	ret = adrv9104_ssi_tx_status(phy, chan, pattern, &status);
	if (ret)
		return ret;

	dev_dbg(phy->dev, "TX: d_e:%u, f_f:%u f_e:%u, s_e:%u\n", status.dataError,
		status.fifoFull, status.fifoEmpty, status.strobeAlignError);

	*error = status.dataError;

	return 0;
}

/* A window shorter than this has no good delay on at least one side of its middle */
#define ADRV9104_SSI_MIN_WINDOW	3

struct adrv9104_ssi_point {
	u8 clk;
	u8 data;
	u8 window;
};

/*
 * Pick the middle of the longest window of consecutive good data delays, over all clock delays.
 * Ties go to the first window found (lowest clock delay, then lowest data delay).
 */
static int adrv9104_ssi_find_point(const unsigned long *map, struct adrv9104_ssi_point *point)
{
	unsigned long start, end, best = 0;

	/* Thanks to the guard bits, each range is a window of one clock delay row */
	for_each_clear_bitrange(start, end, map, ADRV9104_SSI_N_POINTS) {
		if (end - start <= best)
			continue;

		best = end - start;
		point->clk = start / ADRV9104_SSI_ROW_LEN;
		point->data = start % ADRV9104_SSI_ROW_LEN + best / 2;
	}

	if (!best)
		return -EIO;

	point->window = best;

	return 0;
}

static int adrv9104_ssi_sweep(struct adrv9104_rf_phy *phy, struct adrv9104_chan *chan,
			      adi_adrv910x_SsiTestModeData_e pattern)
{
	bool error;
	int ret;

	for (unsigned int clk = 0; clk < ADRV9104_SSI_N_DELAYS; clk++) {
		for (unsigned int data = 0; data < ADRV9104_SSI_N_DELAYS; data++) {
			ret = adrv9104_ssi_point_write(phy, chan, clk, data);
			if (ret)
				return ret;

			ret = adrv9104_ssi_check(phy, chan, pattern, &error);
			if (ret)
				return ret;

			if (!error)
				__clear_bit(ADRV9104_SSI_POINT(clk, data), chan->ssi_map);
		}
	}

	return 0;
}

static int adrv9104_ssi_tune_chan(struct adrv9104_rf_phy *phy, struct adrv9104_chan *chan)
{
	adi_adrv910x_SsiTestModeData_e pattern = adrv9104_ssi_tune_pattern(chan);
	struct adrv9104_ssi_point point;
	int ret, ret2;

	ret = adrv9104_ssi_test_start(phy, chan, pattern);
	if (ret)
		return ret;

	ret = adrv9104_ssi_sweep(phy, chan, pattern);
	ret2 = adrv9104_ssi_test_stop(phy, chan);
	if (ret || ret2)
		return ret ?: ret2;

	ret = adrv9104_ssi_find_point(chan->ssi_map, &point);
	if (ret) {
		dev_err(phy->dev, "%s: SSI tuning failed. No valid point found\n",
			adrv9104_port_str(chan));
		return ret;
	}

	if (point.window < ADRV9104_SSI_MIN_WINDOW)
		dev_warn(phy->dev, "%s: Marginal SSI timing (clk=%u, data=%u, window=%u)\n",
			 adrv9104_port_str(chan), point.clk, point.data, point.window);
	else
		dev_dbg(phy->dev, "%s: SSI tuned (clk=%u, data=%u, window=%u)\n",
			adrv9104_port_str(chan), point.clk, point.data, point.window);

	adrv9104_ssi_delays_store(phy, chan, point.clk, point.data);

	return 0;
}

int adrv9104_ssi_tune(struct adrv9104_rf_phy *phy)
{
	struct adrv9104_chan *chan;
	int ret;

	adrv9104_for_each_enabled_chan(phy, chan) {
		ret = adrv9104_ssi_tune_chan(phy, chan);
		if (ret)
			return ret;
	}

	return adrv9104_ssi_delays_apply(phy);
}
