// SPDX-License-Identifier: GPL-2.0
/*
 * ADRV9104 debugfs interface
 *
 * Copyright 2026 Analog Devices Inc.
 */
#include <linux/array_size.h>
#include <linux/bitops.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/debugfs.h>
#include <linux/errno.h>
#include <linux/find.h>
#include <linux/fs.h>
#include <linux/mutex.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/sprintf.h>
#include <linux/string.h>
#include <linux/types.h>

#include <linux/iio/iio.h>
#include <linux/iio/backend.h>

#include "adrv9104.h"
#include "adrv9104-backend.h"
#include "adrv9104-profile.h"
#include "adi_adrv910x.h"
#include "adi_adrv910x_ssi.h"
#include "adi_adrv910x_stream.h"

static int adrv9104_init_set(void *arg, u64 val)
{
	struct adrv9104_rf_phy *phy = arg;

	if (!val)
		return -EINVAL;

	return adrv9104_init(phy);
}
DEFINE_DEBUGFS_ATTRIBUTE(adrv9104_init_fops,
			 NULL, adrv9104_init_set, "%llu");

static int adrv9104_live_profile_show(struct seq_file *s, void *ignored)
{
	struct adrv9104_rf_phy *phy = s->private;
	int n;

	char *buf __free(kfree) = kzalloc(ADRV9104_PROFILE_MAX_SZ, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	scoped_guard(mutex, &phy->lock) {
		n = adrv9104_profile_serialize(phy, buf, ADRV9104_PROFILE_MAX_SZ);
		if (n < 0)
			return n;
	}

	seq_write(s, buf, n);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(adrv9104_live_profile);

static int adrv9104_api_version_show(struct seq_file *s, void *ignored)
{
	struct adi_common_ApiVersion api_version;
	struct adrv9104_rf_phy *phy = s->private;
	int ret;

	ret = adrv9104_api_call(phy, adi_adrv910x_apiVersion_get, &api_version);
	if (ret)
		return ret;

	seq_printf(s, "%u.%u.%u\n", api_version.major, api_version.minor,
		   api_version.patch);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(adrv9104_api_version);

static int adrv9104_stream_version_show(struct seq_file *s, void *ignored)
{
	struct adi_adrv910x_StreamVersion stream_version;
	struct adrv9104_rf_phy *phy = s->private;
	int ret;

	scoped_guard(mutex, &phy->lock) {
		ret = adrv9104_api_call(phy, adi_adrv910x_Stream_Version, &stream_version);
		if (ret)
			return ret;
	}

	seq_printf(s, "%u.%u.%u.%u\n", stream_version.majorVer, stream_version.minorVer,
		   stream_version.maintVer, stream_version.buildVer);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(adrv9104_stream_version);

static ssize_t adrv9104_ssi_delays_write(struct file *file, const char __user *userbuf,
					 size_t count, loff_t *ppos)
{
	struct seq_file *s = file->private_data;
	struct adrv9104_rf_phy *phy = s->private;
	int ret;

	guard(mutex)(&phy->lock);
	ret = adrv9104_ssi_delays_apply(phy);
	if (ret)
		return ret;

	return count;
}

static int adrv9104_ssi_delays_show(struct seq_file *s, void *ignored)
{
	struct adi_adrv910x_SsiCalibrationCfg delays = {0};
	struct adrv9104_rf_phy *phy = s->private;
	struct adrv9104_rx *rx;
	int ret;

	guard(mutex)(&phy->lock);
	ret = adrv9104_ssi_delays_get(phy, &delays);
	if (ret)
		return ret;

	adrv9104_for_each_enabled_rx(phy, rx) {
		unsigned int idx = rx->channel.idx;

		seq_printf(s, "rx%u_ClkDelay: %u\n", idx, delays.rxClkDelay[idx]);
		seq_printf(s, "rx%u_StrobeDelay: %u\n", idx, delays.rxStrobeDelay[idx]);
		seq_printf(s, "rx%u_rxIDataDelay: %u\n", idx, delays.rxIDataDelay[idx]);
		seq_printf(s, "rx%u_rxQDataDelay: %u\n", idx, delays.rxQDataDelay[idx]);
	}

	if (!phy->tx_channel.channel.enabled)
		return 0;

	seq_printf(s, "tx_ClkDelay: %u\n", delays.txClkDelay);
	seq_printf(s, "tx_RefClkDelay: %u\n", delays.txRefClkDelay);
	seq_printf(s, "tx_StrobeDelay: %u\n", delays.txStrobeDelay);
	seq_printf(s, "tx_rxIDataDelay: %u\n", delays.txIDataDelay);
	seq_printf(s, "tx_rxQDataDelay: %u\n", delays.txQDataDelay);

	return 0;
}
DEFINE_SHOW_STORE_ATTRIBUTE(adrv9104_ssi_delays);

static int adrv9104_ssi_tuning_map_show(struct seq_file *s, void *ignored)
{
	struct adrv9104_chan *chan = s->private;
	struct adrv9104_rf_phy *phy = adrv9104_chan_to_phy(chan);

	guard(mutex)(&phy->lock);

	seq_puts(s, "  ");
	for (unsigned int data = 0; data < ADRV9104_SSI_N_DELAYS; data++)
		seq_printf(s, "%u", data);
	seq_putc(s, '\n');

	for (unsigned int clk = 0; clk < ADRV9104_SSI_N_DELAYS; clk++) {
		seq_printf(s, "%u ", clk);
		for (unsigned int data = 0; data < ADRV9104_SSI_N_DELAYS; data++)
			seq_putc(s, test_bit(ADRV9104_SSI_POINT(clk, data), chan->ssi_map) ?
				 'x' : 'o');
		seq_putc(s, '\n');
	}

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(adrv9104_ssi_tuning_map);

static const char * const adrv9104_ssi_test_modes[] = {
	[ADI_ADRV910X_SSI_TESTMODE_DATA_NORMAL] = "normal",
	[ADI_ADRV910X_SSI_TESTMODE_DATA_RAMP_NIBBLE] = "ramp_nibble",
	[ADI_ADRV910X_SSI_TESTMODE_DATA_RAMP_16_BIT] = "ramp_16bit",
	[ADI_ADRV910X_SSI_TESTMODE_DATA_PRBS15] = "prbs15",
	[ADI_ADRV910X_SSI_TESTMODE_DATA_PRBS7] = "prbs7",
};

static unsigned long adrv9104_ssi_test_modes_avail(const struct adrv9104_chan *chan)
{
	if (chan->ssi_type == SSI_TYPE_LVDS)
		return BIT(ADI_ADRV910X_SSI_TESTMODE_DATA_NORMAL) |
		       BIT(ADI_ADRV910X_SSI_TESTMODE_DATA_RAMP_16_BIT) |
		       BIT(ADI_ADRV910X_SSI_TESTMODE_DATA_PRBS15) |
		       BIT(ADI_ADRV910X_SSI_TESTMODE_DATA_PRBS7);

	return BIT(ADI_ADRV910X_SSI_TESTMODE_DATA_NORMAL) |
	       BIT(ADI_ADRV910X_SSI_TESTMODE_DATA_RAMP_NIBBLE) |
	       BIT(ADI_ADRV910X_SSI_TESTMODE_DATA_RAMP_16_BIT);
}

static int adrv9104_ssi_test_mode_available_show(struct seq_file *s, void *ignored)
{
	unsigned long avail = adrv9104_ssi_test_modes_avail(s->private);
	unsigned int mode;

	for_each_set_bit(mode, &avail, ARRAY_SIZE(adrv9104_ssi_test_modes))
		seq_printf(s, "%s\n", adrv9104_ssi_test_modes[mode]);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(adrv9104_ssi_test_mode_available);

static int adrv9104_ssi_test_mode_show(struct seq_file *s, void *ignored)
{
	struct adrv9104_chan *chan = s->private;
	struct adrv9104_rf_phy *phy = adrv9104_chan_to_phy(chan);

	guard(mutex)(&phy->lock);
	seq_printf(s, "%s\n", adrv9104_ssi_test_modes[chan->ssi_test_mode]);

	return 0;
}

static ssize_t adrv9104_ssi_test_mode_write(struct file *file, const char __user *userbuf,
					    size_t count, loff_t *ppos)
{
	struct seq_file *s = file->private_data;
	struct adrv9104_chan *chan = s->private;
	struct adrv9104_rf_phy *phy = adrv9104_chan_to_phy(chan);
	unsigned long avail = adrv9104_ssi_test_modes_avail(chan);
	char buf[16] = {};
	unsigned int mode;
	ssize_t ret;

	ret = simple_write_to_buffer(buf, sizeof(buf) - 1, ppos, userbuf, count);
	if (ret < 0)
		return ret;

	for_each_set_bit(mode, &avail, ARRAY_SIZE(adrv9104_ssi_test_modes)) {
		if (sysfs_streq(buf, adrv9104_ssi_test_modes[mode]))
			break;
	}

	if (mode == ARRAY_SIZE(adrv9104_ssi_test_modes))
		return -EINVAL;

	guard(mutex)(&phy->lock);
	if (!chan->enabled)
		return -ENODEV;

	if (mode == ADI_ADRV910X_SSI_TESTMODE_DATA_NORMAL)
		ret = adrv9104_ssi_test_stop(phy, chan);
	else
		ret = adrv9104_ssi_test_start(phy, chan, mode);
	if (ret)
		return ret;

	chan->ssi_test_mode = mode;

	return count;
}
DEFINE_SHOW_STORE_ATTRIBUTE(adrv9104_ssi_test_mode);

static int adrv9104_ssi_test_mode_status_show(struct seq_file *s, void *ignored)
{
	struct adrv9104_chan *chan = s->private;
	struct adrv9104_rf_phy *phy = adrv9104_chan_to_phy(chan);
	struct adi_adrv910x_TxSsiTestModeStatus status = {};
	char buf[128];
	ssize_t ret;

	scoped_guard(mutex, &phy->lock) {
		if (!chan->enabled)
			return -ENODEV;
		if (chan->ssi_test_mode == ADI_ADRV910X_SSI_TESTMODE_DATA_NORMAL)
			return -EINVAL;

		if (chan->port == ADI_RX)
			ret = adrv9104_backend_ssi_rx_status_print(chan, buf, sizeof(buf));
		else
			ret = adrv9104_ssi_tx_status(phy, chan, chan->ssi_test_mode, &status);
		if (ret < 0)
			return ret;
	}

	if (chan->port == ADI_RX) {
		seq_write(s, buf, ret);
		return 0;
	}

	seq_printf(s, "dataError: %u\n", status.dataError);
	seq_printf(s, "fifoFull: %u\n", status.fifoFull);
	seq_printf(s, "fifoEmpty: %u\n", status.fifoEmpty);
	seq_printf(s, "strobeAlignError: %u\n", status.strobeAlignError);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(adrv9104_ssi_test_mode_status);

static int adrv9104_rx_ssi_loopback_get(void *arg, u64 *val)
{
	struct adrv9104_rx *rx = arg;
	struct adrv9104_rf_phy *phy = adrv9104_rx_to_phy(rx, rx->channel.idx);

	guard(mutex)(&phy->lock);
	*val = rx->ssi_loopback;

	return 0;
}

/*
 * Loops the TX SSI data back to the RX SSI. It's up to the user to make sure the RX and TX SSI
 * configurations (rate, lanes, format) are compatible.
 */
static int adrv9104_rx_ssi_loopback_set(void *arg, u64 val)
{
	struct adrv9104_rx *rx = arg;
	struct adrv9104_rf_phy *phy = adrv9104_rx_to_phy(rx, rx->channel.idx);
	bool enable = val;
	int ret;

	guard(mutex)(&phy->lock);
	if (!rx->channel.enabled || !phy->tx_channel.channel.enabled)
		return -ENODEV;

	ret = adrv9104_api_call(phy, adi_adrv910x_Ssi_Loopback_Set, rx->channel.number,
				&phy->profile, enable);
	if (ret)
		return ret;

	rx->ssi_loopback = enable;

	return 0;
}
DEFINE_DEBUGFS_ATTRIBUTE(adrv9104_rx_ssi_loopback_fops, adrv9104_rx_ssi_loopback_get,
			 adrv9104_rx_ssi_loopback_set, "%llu\n");

static void adrv9104_debugfs_ssi_test_create(struct dentry *d, struct adrv9104_chan *chan,
					     const char *port)
{
	char attr[64];

	snprintf(attr, sizeof(attr), "%s_ssi_tuning_map", port);
	debugfs_create_file(attr, 0400, d, chan, &adrv9104_ssi_tuning_map_fops);
	snprintf(attr, sizeof(attr), "%s_ssi_test_mode_available", port);
	debugfs_create_file(attr, 0400, d, chan, &adrv9104_ssi_test_mode_available_fops);
	snprintf(attr, sizeof(attr), "%s_ssi_test_mode", port);
	debugfs_create_file(attr, 0600, d, chan, &adrv9104_ssi_test_mode_fops);
	snprintf(attr, sizeof(attr), "%s_ssi_test_mode_status", port);
	debugfs_create_file(attr, 0400, d, chan, &adrv9104_ssi_test_mode_status_fops);
}

void adrv9104_debugfs_create(struct adrv9104_rf_phy *phy, struct iio_dev *indio_dev)
{
	struct dentry *d = iio_get_debugfs_dentry(indio_dev);
	struct adrv9104_rx *rx;
	char attr[64];

	if (!d)
		return;

	debugfs_create_file_unsafe("initialize", 0600, d, phy, &adrv9104_init_fops);
	debugfs_create_file("live_profile", 0400, d, phy, &adrv9104_live_profile_fops);
	debugfs_create_file("api_version", 0400, d, phy, &adrv9104_api_version_fops);
	debugfs_create_file("stream_version", 0400, d, phy, &adrv9104_stream_version_fops);
	debugfs_create_file("ssi_delays", 0600, d, phy, &adrv9104_ssi_delays_fops);
	debugfs_create_bool("rerun_calls_on_lo_retune", 0600, d, &phy->rerun_calls);

	adrv9104_for_each_rx(phy, rx) {
		sprintf(attr, "rx%d_carrier_hz", rx->channel.idx);
		debugfs_create_u64(attr, 0600, d, &rx->channel.carrier_hz);

		iio_backend_debugfs_add(rx->channel.back, indio_dev);

		sprintf(attr, "rx%d", rx->channel.idx);
		adrv9104_debugfs_ssi_test_create(d, &rx->channel, attr);
		sprintf(attr, "rx%d_ssi_loopback_en", rx->channel.idx);
		debugfs_create_file_unsafe(attr, 0600, d, rx, &adrv9104_rx_ssi_loopback_fops);

		sprintf(attr, "rx%d_ssi_clk_delay", rx->channel.idx);
		debugfs_create_u8(attr, 0600, d, &phy->ssi_delays.rxClkDelay[rx->channel.idx]);
		sprintf(attr, "rx%d_ssi_strobe_delay", rx->channel.idx);
		debugfs_create_u8(attr, 0600, d, &phy->ssi_delays.rxStrobeDelay[rx->channel.idx]);
		sprintf(attr, "rx%d_ssi_i_data_delay", rx->channel.idx);
		debugfs_create_u8(attr, 0600, d, &phy->ssi_delays.rxIDataDelay[rx->channel.idx]);
		sprintf(attr, "rx%d_ssi_q_data_delay", rx->channel.idx);
		debugfs_create_u8(attr, 0600, d, &phy->ssi_delays.rxQDataDelay[rx->channel.idx]);
	}

	if (!phy->tx_channel.channel.enabled)
		return;

	debugfs_create_u64("tx_carrier_hz", 0600, d, &phy->tx_channel.channel.carrier_hz);

	iio_backend_debugfs_add(phy->tx_channel.channel.back, indio_dev);

	adrv9104_debugfs_ssi_test_create(d, &phy->tx_channel.channel, "tx");

	debugfs_create_u8("tx_ssi_clk_delay", 0600, d, &phy->ssi_delays.txClkDelay);
	debugfs_create_u8("tx_ssi_refclk_delay", 0600, d, &phy->ssi_delays.txRefClkDelay);
	debugfs_create_u8("tx_ssi_strobe_delay", 0600, d, &phy->ssi_delays.txStrobeDelay);
	debugfs_create_u8("tx_ssi_i_data_delay", 0600, d, &phy->ssi_delays.txIDataDelay);
	debugfs_create_u8("tx_ssi_q_data_delay", 0600, d, &phy->ssi_delays.txQDataDelay);
}
