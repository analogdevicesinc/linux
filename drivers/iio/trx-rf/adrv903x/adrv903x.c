// SPDX-License-Identifier: GPL-2.0
/*
 * ADRV903X RF Transceiver
 *
 * Copyright 2020-2026 Analog Devices Inc.
 */

#include <linux/cleanup.h>
#include <linux/uaccess.h>
#include <linux/spi/spi.h>
#include <linux/module.h>
#include <linux/device.h>
#include <linux/kernel.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/unaligned.h>
#include <linux/slab.h>
#include <linux/err.h>
#include <linux/firmware.h>

#include <linux/gpio/consumer.h>
#include <linux/of.h>
#include <linux/property.h>

#include <linux/iio/sysfs.h>
#include <linux/iio/iio.h>

#include <linux/clk-provider.h>
#include <linux/clk.h>

#include <linux/jesd204/jesd204.h>

#include <dt-bindings/iio/adc/adi,adrv903x.h>

#include "adrv903x.h"
#include "adrv903x_cpu_device_profile_types.h"
#include "initdata.h"

#define ADI_FILE ADI_COMMON_FILE_HAL

enum adrv903x_iio_dev_attr {
	ADRV903X_INIT_CAL,
	ADRV903X_CAL_MASK_RX,
	ADRV903X_CAL_MASK_TX,
	ADRV903X_CAL_MASK_ORX,
	ADRV903X_JESD204_FSM_ERROR,
	ADRV903X_JESD204_FSM_PAUSED,
	ADRV903X_JESD204_FSM_STATE,
	ADRV903X_JESD204_FSM_RESUME,
	ADRV903X_JESD204_FSM_CTRL,
	ADRV903X_TX_CAL_MODE,
};

int __adrv903x_dev_err(struct adrv903x_rf_phy *phy, const char *function,
		       const int line)
{
	int ret = 0;

	dev_err(&phy->spi->dev, "%s, %d: failed with %s (%d)\n", function, line,
		phy->palauDevice->common.errPtr->errDebugInfo.errCause,
		phy->palauDevice->common.errPtr->errDebugInfo.highestPriorityAction);

	switch (phy->palauDevice->common.errPtr->errDebugInfo.highestPriorityAction) {
	case ADI_COMMON_ERR_ACT_CHECK_PARAM:
		ret = -EINVAL;
		break;
	case ADI_COMMON_ERR_ACT_RESET_FEATURE:
		ret = -EFAULT;
		break;
	case ADI_COMMON_ERR_ACT_CHECK_INTERFACE:
		ret = -EIO;
		break;
	case ADI_COMMON_ERR_ACT_NONE:
		ret = 0;
		break;
	default:
		ret = -EFAULT;
	}

	adi_common_ErrClear(phy->palauDevice->common.errPtr);

	return ret;
}

#define adrv903x_dev_err(phy) __adrv903x_dev_err(phy, __func__, __LINE__)

int adrv903x_spi_read(struct spi_device *spi, unsigned int reg)
{
	unsigned char buf[3];
	int ret;

	buf[0] = 0x80 | (reg >> 8);
	buf[1] = reg & 0xFF;
	ret = spi_write_then_read(spi, &buf[0], 2, &buf[2], 1);

	dev_dbg(&spi->dev, "%s: REG: 0x%X VAL: 0x%X (%d)\n", __func__, reg,
		buf[2], ret);

	if (ret < 0) {
		dev_err(&spi->dev, "%s: failed (%d)\n", __func__, ret);
		return ret;
	}

	return buf[2];
}

int adrv903x_spi_write(struct spi_device *spi, unsigned int reg, unsigned int val)
{
	unsigned char buf[3];
	int ret;

	buf[0] = reg >> 8;
	buf[1] = reg & 0xFF;
	buf[2] = val;

	ret = spi_write_then_read(spi, buf, 3, NULL, 0);
	if (ret < 0) {
		dev_err(&spi->dev, "%s: failed (%d)\n", __func__, ret);
		return ret;
	}

	dev_dbg(&spi->dev, "%s: REG: 0x%X VAL: 0x%X (%d)\n", __func__, reg, val,
		ret);

	return 0;
}

/*
 * Helper function to find the sampling rate for a specific deframer
 * Returns recovery action required.
 */
static int adrv903x_TxLinkSamplingRateFind(adi_adrv903x_Device_t *device,
					   adi_adrv903x_DeframerSel_e deframerSel,
					   u32 *iqRate_kHz)
{
	int recoveryAction = ADI_COMMON_ERR_ACT_NONE;
	u32 deframerIndex = 0;
	u32 rate;

	/* Check device pointer is not null */
	ADI_NULL_DEVICE_PTR_RETURN(device);
	ADI_NULL_PTR_RETURN(iqRate_kHz);

	ADI_FUNCTION_ENTRY_LOG(&device->common, ADI_HAL_LOG_API);

	switch (deframerSel) {
	case ADI_ADRV903X_DEFRAMER_0:
		deframerIndex = 0;
		break;
	case ADI_ADRV903X_DEFRAMER_1:
		deframerIndex = 1;
		break;
	default:
		ADI_ERROR_REPORT(&device->common, ADI_COMMON_ERRSRC_API,
				 ADI_COMMON_ERRCODE_INVALID_PARAM,
				 ADI_COMMON_ERR_ACT_CHECK_PARAM, deframerSel,
				 "Only one deframer can be selected at a time.");
		if (device->common.errPtr->errDebugInfo.highestPriorityAction)
			return device->common.errPtr->errDebugInfo.highestPriorityAction;
		break;
	}

	if (device->initExtract.jesdSetting.deframerSetting[deframerIndex].jesdM < 1) {
		*iqRate_kHz = 0;
		return recoveryAction;
	}

	rate = device->initExtract.jesdSetting.deframerSetting[deframerIndex].iqRate_kHz;

	*iqRate_kHz = rate;

	return recoveryAction;
}

static ssize_t adrv903x_phy_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t len)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct iio_dev_attr *this_attr = to_iio_dev_attr(attr);
	struct adrv903x_rf_phy *phy = iio_priv(indio_dev);
	bool enable;
	int ret = 0;
	u64 val;

	guard(mutex)(&phy->lock);

	switch ((u32)this_attr->address & 0xFF) {
	case ADRV903X_INIT_CAL:
		ret = kstrtobool(buf, &enable);
		if (ret)
			break;

		val = (u64)this_attr->address >> 8;

		if (val) {
			if (enable)
				phy->cal_mask.calMask |= val;
			else
				phy->cal_mask.calMask &= ~val;
		} else if (enable) {
			static const u32 INIT_CALS_TIMEOUT_MS =
				60000; /*60 seconds timeout*/

			if (!phy->cal_mask.orxChannelMask)
				phy->cal_mask.orxChannelMask =
					phy->adrv903xPostMcsInitInst.initCals.orxChannelMask;
			if (!phy->cal_mask.rxChannelMask)
				phy->cal_mask.rxChannelMask =
					phy->adrv903xPostMcsInitInst.initCals.rxChannelMask;
			if (!phy->cal_mask.txChannelMask)
				phy->cal_mask.txChannelMask =
					phy->adrv903xPostMcsInitInst.initCals.txChannelMask;

			/* Run Init Cals */
			ret = adrv903x_api_call(phy, adi_adrv903x_InitCalsRun,
						&phy->cal_mask);
			if (ret)
				break;

			ret = adrv903x_api_call(phy, adi_adrv903x_InitCalsWait,
						INIT_CALS_TIMEOUT_MS);
		}
		break;
	case ADRV903X_CAL_MASK_RX:
		ret = kstrtou64(buf, 0, &val);
		if (ret)
			break;

		if (phy->chip_info->is_adrv9032r && val & 0xEE) {
			ret = -EINVAL;
			break;
		}

		if (val <= 0xFF)
			phy->cal_mask.rxChannelMask = val;
		else
			ret = -EINVAL;
		break;
	case ADRV903X_CAL_MASK_TX:
		ret = kstrtou64(buf, 0, &val);
		if (ret)
			break;

		if (phy->chip_info->is_adrv9032r && val & 0xEE) {
			ret = -EINVAL;
			break;
		}

		if (val <= 0xFF)
			phy->cal_mask.txChannelMask = val;
		else
			ret = -EINVAL;
		break;
	case ADRV903X_CAL_MASK_ORX:
		ret = kstrtou64(buf, 0, &val);
		if (ret)
			break;

		if (val <= 0x03)
			phy->cal_mask.orxChannelMask = val;
		else
			ret = -EINVAL;
		break;
	case ADRV903X_JESD204_FSM_RESUME:
		if (!phy->jdev) {
			ret = -EOPNOTSUPP;
			break;
		}

		ret = jesd204_fsm_resume(phy->jdev, JESD204_LINKS_ALL);
		break;
	case ADRV903X_JESD204_FSM_CTRL:
		if (!phy->jdev) {
			ret = -EOPNOTSUPP;
			break;
		}

		ret = kstrtobool(buf, &enable);
		if (ret)
			break;

		if (enable) {
			jesd204_fsm_stop(phy->jdev, JESD204_LINKS_ALL);
			jesd204_fsm_clear_errors(phy->jdev, JESD204_LINKS_ALL);
			ret = jesd204_fsm_start(phy->jdev, JESD204_LINKS_ALL);
		} else {
			jesd204_fsm_stop(phy->jdev, JESD204_LINKS_ALL);
			jesd204_fsm_clear_errors(phy->jdev, JESD204_LINKS_ALL);
			ret = 0;
		}

		break;
	case ADRV903X_TX_CAL_MODE:
		ret = kstrtou64(buf, 0, &val);
		if (ret)
			break;

		if (val <= ADRV903X_LO_CAL_INIT)
			phy->tx_cal_mode = val;
		else
			ret = -EINVAL;
		break;
	default:
		ret = -EINVAL;
	}

	return ret ? ret : len;
}

static ssize_t adrv903x_phy_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct iio_dev_attr *this_attr = to_iio_dev_attr(attr);
	struct adrv903x_rf_phy *phy = iio_priv(indio_dev);
	struct jesd204_dev *jdev = phy->jdev;
	struct jesd204_link *links[5];
	int ret = 0, i, err, num_links;
	bool paused;
	u64 val;

	guard(mutex)(&phy->lock);
	switch ((u32)this_attr->address & 0xFF) {
	case ADRV903X_INIT_CAL:
		val = this_attr->address >> 8;

		if (val)
			ret = sysfs_emit(buf, "%d\n",
					 !!(phy->cal_mask.calMask & val));
		break;
	case ADRV903X_CAL_MASK_RX:
		ret = sysfs_emit(buf, "0x%x\n",
				 phy->cal_mask.rxChannelMask);
		break;
	case ADRV903X_CAL_MASK_TX:
		ret = sysfs_emit(buf, "0x%x\n",
				 phy->cal_mask.txChannelMask);
		break;
	case ADRV903X_CAL_MASK_ORX:
		ret = sysfs_emit(buf, "0x%x\n",
				 phy->cal_mask.orxChannelMask);
		break;
	case ADRV903X_JESD204_FSM_ERROR:
		if (!phy->jdev) {
			ret = -EOPNOTSUPP;
			break;
		}

		num_links = jesd204_get_active_links_num(jdev);
		if (num_links < 0) {
			ret = num_links;
			break;
		}

		ret = jesd204_get_links_data(jdev, links, num_links);
		if (ret)
			break;

		err = 0;
		for (i = 0; i < num_links; i++) {
			if (links[i]->error) {
				err = links[i]->error;
				break;
			}
		}
		ret = sysfs_emit(buf, "%d\n", err);
		break;
	case ADRV903X_JESD204_FSM_PAUSED:
		if (!phy->jdev) {
			ret = -EOPNOTSUPP;
			break;
		}

		num_links = jesd204_get_active_links_num(jdev);
		if (num_links < 0) {
			ret = num_links;
			break;
		}

		ret = jesd204_get_links_data(jdev, links, num_links);
		if (ret)
			break;
		/*
		 * Take the slowest link; if there are N links and one is paused, all are paused.
		 * Not sure if this can happen yet, but best design it like this here.
		 */
		paused = false;
		for (i = 0; i < num_links; i++) {
			if (jesd204_link_get_paused(links[i])) {
				paused = true;
				break;
			}
		}
		ret = sysfs_emit(buf, "%d\n", paused);
		break;
	case ADRV903X_JESD204_FSM_STATE:
		if (!phy->jdev) {
			ret = -EOPNOTSUPP;
			break;
		}

		num_links = jesd204_get_active_links_num(jdev);
		if (num_links < 0) {
			ret = num_links;
			break;
		}

		ret = jesd204_get_links_data(jdev, links, num_links);
		if (ret)
			break;
		/*
		 * just get the first link state; we're assuming that all 3 are in sync
		 * and that ADRV903X_JESD204_FSM_PAUSED was called before
		 */
		ret = sysfs_emit(buf, "%s\n", jesd204_link_get_state_str(links[0]));
		break;
	case ADRV903X_JESD204_FSM_CTRL:
		if (!phy->jdev) {
			ret = -EOPNOTSUPP;
			break;
		}

		ret = sysfs_emit(buf, "%d\n", phy->is_initialized);
		break;
	case ADRV903X_TX_CAL_MODE:
		ret = sysfs_emit(buf, "%u\n", phy->tx_cal_mode);
		break;
	default:
		ret = -EINVAL;
	}

	return ret;
}

static IIO_DEVICE_ATTR(calibrate, 0644, adrv903x_phy_show,
		       adrv903x_phy_store, ADRV903X_INIT_CAL);

static IIO_DEVICE_ATTR(calibrate_rx_dc_offset_en, 0644,
		       adrv903x_phy_show, adrv903x_phy_store,
		       ADRV903X_INIT_CAL | (ADI_ADRV903X_IC_RX_DC_OFFSET << 8));

static IIO_DEVICE_ATTR(calibrate_rx_adc_en, 0644,
		       adrv903x_phy_show, adrv903x_phy_store,
		       ADRV903X_INIT_CAL | (ADI_ADRV903X_IC_ADC_RX << 8));

static IIO_DEVICE_ATTR(calibrate_orx_adc_en, 0644,
		       adrv903x_phy_show, adrv903x_phy_store,
		       ADRV903X_INIT_CAL | (ADI_ADRV903X_IC_ADC_ORX << 8));

static IIO_DEVICE_ATTR(calibrate_tx_loopback_en, 0644,
		       adrv903x_phy_show, adrv903x_phy_store,
		       ADRV903X_INIT_CAL | (ADI_ADRV903X_IC_ADC_TXLB << 8));

static IIO_DEVICE_ATTR(calibrate_tx_dac_en, 0644,
		       adrv903x_phy_show, adrv903x_phy_store,
		       ADRV903X_INIT_CAL | (ADI_ADRV903X_IC_TXDAC << 8));

static IIO_DEVICE_ATTR(calibrate_tx_bb_filter_en, 0644,
		       adrv903x_phy_show, adrv903x_phy_store,
		       ADRV903X_INIT_CAL | (ADI_ADRV903X_IC_TXBBF << 8));

static IIO_DEVICE_ATTR(calibrate_tx_loopback_filter_en, 0644,
		       adrv903x_phy_show, adrv903x_phy_store,
		       ADRV903X_INIT_CAL | (ADI_ADRV903X_IC_TXLB_FILTER << 8));

static IIO_DEVICE_ATTR(calibrate_tx_loopback_path_delay_en, 0644,
		       adrv903x_phy_show, adrv903x_phy_store,
		       ADRV903X_INIT_CAL | (ADI_ADRV903X_IC_TXLB_PATH_DLY << 8));

static IIO_DEVICE_ATTR(calibrate_tx_hrm_en, 0644,
		       adrv903x_phy_show, adrv903x_phy_store,
		       ADRV903X_INIT_CAL | (ADI_ADRV903X_IC_HRM << 8));

static IIO_DEVICE_ATTR(calibrate_tx_qec_en, 0644,
		       adrv903x_phy_show, adrv903x_phy_store,
		       ADRV903X_INIT_CAL | (ADI_ADRV903X_IC_TXQEC << 8));

static IIO_DEVICE_ATTR(calibrate_tx_lol_en, 0644,
		       adrv903x_phy_show, adrv903x_phy_store,
		       ADRV903X_INIT_CAL |
			       (ADI_ADRV903X_IC_TXLOL << 8));

static IIO_DEVICE_ATTR(calibrate_mask_rx, 0644, adrv903x_phy_show,
		       adrv903x_phy_store, ADRV903X_CAL_MASK_RX);

static IIO_DEVICE_ATTR(calibrate_mask_tx, 0644, adrv903x_phy_show,
		       adrv903x_phy_store, ADRV903X_CAL_MASK_TX);

static IIO_DEVICE_ATTR(calibrate_mask_orx, 0644, adrv903x_phy_show,
		       adrv903x_phy_store, ADRV903X_CAL_MASK_ORX);

static IIO_DEVICE_ATTR(jesd204_fsm_error, 0444,
		       adrv903x_phy_show,
		       NULL,
		       ADRV903X_JESD204_FSM_ERROR);

static IIO_DEVICE_ATTR(jesd204_fsm_paused, 0444,
		       adrv903x_phy_show,
		       NULL,
		       ADRV903X_JESD204_FSM_PAUSED);

static IIO_DEVICE_ATTR(jesd204_fsm_state, 0444,
		       adrv903x_phy_show,
		       NULL,
		       ADRV903X_JESD204_FSM_STATE);

static IIO_DEVICE_ATTR(jesd204_fsm_resume, 0200,
		       NULL,
		       adrv903x_phy_store,
		       ADRV903X_JESD204_FSM_RESUME);

static IIO_DEVICE_ATTR(jesd204_fsm_ctrl, 0644,
		       adrv903x_phy_show,
		       adrv903x_phy_store,
		       ADRV903X_JESD204_FSM_CTRL);

static IIO_DEVICE_ATTR(tx_cal_mode, 0644,
		       adrv903x_phy_show,
		       adrv903x_phy_store,
		       ADRV903X_TX_CAL_MODE);

static IIO_CONST_ATTR(tx_cal_mode_available, "0 1 2");

static struct attribute *adrv903x_phy_attributes[] = {
	&iio_dev_attr_calibrate.dev_attr.attr,
	&iio_dev_attr_calibrate_rx_dc_offset_en.dev_attr.attr,
	&iio_dev_attr_calibrate_rx_adc_en.dev_attr.attr,
	&iio_dev_attr_calibrate_orx_adc_en.dev_attr.attr,
	&iio_dev_attr_calibrate_tx_loopback_en.dev_attr.attr,
	&iio_dev_attr_calibrate_tx_dac_en.dev_attr.attr,
	&iio_dev_attr_calibrate_tx_bb_filter_en.dev_attr.attr,
	&iio_dev_attr_calibrate_tx_loopback_filter_en.dev_attr.attr,
	&iio_dev_attr_calibrate_tx_loopback_path_delay_en.dev_attr.attr,
	&iio_dev_attr_calibrate_tx_hrm_en.dev_attr.attr,
	&iio_dev_attr_calibrate_tx_qec_en.dev_attr.attr,
	&iio_dev_attr_calibrate_tx_lol_en.dev_attr.attr,
	&iio_dev_attr_calibrate_mask_rx.dev_attr.attr,
	&iio_dev_attr_calibrate_mask_tx.dev_attr.attr,
	&iio_dev_attr_calibrate_mask_orx.dev_attr.attr,
	&iio_dev_attr_jesd204_fsm_error.dev_attr.attr,
	&iio_dev_attr_jesd204_fsm_state.dev_attr.attr,
	&iio_dev_attr_jesd204_fsm_paused.dev_attr.attr,
	&iio_dev_attr_jesd204_fsm_resume.dev_attr.attr,
	&iio_dev_attr_jesd204_fsm_ctrl.dev_attr.attr,
	&iio_dev_attr_tx_cal_mode.dev_attr.attr,
	&iio_const_attr_tx_cal_mode_available.dev_attr.attr,
	NULL,
};

static const struct attribute_group adrv903x_phy_attribute_group = {
	.attrs = adrv903x_phy_attributes,
};

static int adrv903x_phy_reg_access(struct iio_dev *indio_dev, u32 reg,
				   u32 writeval, u32 *readval)
{
	struct adrv903x_rf_phy *phy = iio_priv(indio_dev);
	int ret;

	guard(mutex)(&phy->lock);
	if (!readval) {
		ret = adrv903x_spi_write(phy->spi, reg, writeval);
	} else {
		*readval = adrv903x_spi_read(phy->spi, reg);
		ret = 0;
	}

	return ret;
}

enum lo_ext_info {
	LOEXT_FREQ,
	LOEXT_LOOP_BW,
	LOEXT_PHASE_MARGIN,
	LOEXT_BLACKOUT,
};

/* Init cals rerun after an LO change that invalidates the Tx cals */
#define ADRV903X_LO_RETUNE_CAL_MASK \
	(ADI_ADRV903X_IC_HRM | ADI_ADRV903X_IC_TXLB_FILTER | \
	 ADI_ADRV903X_IC_TXLB_PATH_DLY | ADI_ADRV903X_IC_TXQEC | \
	 ADI_ADRV903X_IC_TXLOL)
#define ADRV903X_LO_RETUNE_CAL_TIMEOUT_MS	60000U

/* Minimum distance of the LO from the Tx QEC tracking cal blackout frequencies */
#define ADRV903X_LO_BLACKOUT_MARGIN_HZ		1000000ULL

/* LO step from which the init cals must be rerun */
#define ADRV903X_LO_RETUNE_MAX_STEP_HZ		100000000ULL

struct adrv903x_vco_boundary {
	u64 lo_min_hz;
	u64 lo_max_hz;
};

/* LO frequency ranges served by the same VCO/divider setting */
static const struct adrv903x_vco_boundary adrv903x_vco_boundaries[] = {
	{  650000000ULL,  887500000ULL },
	{  887500000ULL, 1256250000ULL },
	{ 1256250000ULL, 1775000000ULL },
	{ 1775000000ULL, 2512500000ULL },
	{ 2512500000ULL, 2800000000ULL },
	{ 2800000000ULL, 3550000000ULL },
	{ 3550000000ULL, 5025000000ULL },
	{ 5025000000ULL, 7100000000ULL },
};

/* LO frequencies at which the Tx upconverter bias setting changes */
static const u64 adrv903x_tx_upconv_bias_hz[] = {
	1200000000ULL,
	1600000000ULL,
	3600000000ULL,
};

/*
 * An LO change needs the init cals rerun (type 2) when the step is large,
 * the VCO/divider setting changes or a Tx upconverter bias boundary is
 * crossed. Otherwise resetting the Tx tracking cals (type 1) is enough.
 */
static bool adrv903x_lo_change_is_type2(u64 old_hz, u64 new_hz)
{
	int old_band = -1, new_band = -1;
	u64 lo_min, lo_max;
	unsigned int i;

	if (abs_diff(new_hz, old_hz) >= ADRV903X_LO_RETUNE_MAX_STEP_HZ)
		return true;

	for (i = 0; i < ARRAY_SIZE(adrv903x_vco_boundaries); i++) {
		lo_min = adrv903x_vco_boundaries[i].lo_min_hz;
		lo_max = adrv903x_vco_boundaries[i].lo_max_hz;
		if (old_hz >= lo_min && old_hz < lo_max)
			old_band = i;
		if (new_hz >= lo_min && new_hz < lo_max)
			new_band = i;
	}
	if (old_band != new_band)
		return true;

	lo_min = min(old_hz, new_hz);
	lo_max = max(old_hz, new_hz);
	for (i = 0; i < ARRAY_SIZE(adrv903x_tx_upconv_bias_hz); i++) {
		if (adrv903x_tx_upconv_bias_hz[i] > lo_min &&
		    adrv903x_tx_upconv_bias_hz[i] <= lo_max)
			return true;
	}

	return false;
}

int adrv903x_lo_loop_filter_get(struct adrv903x_rf_phy *phy,
				adi_adrv903x_LoName_e loName,
				u32 *bw_khz, u32 *phase_deg)
{
	adi_adrv903x_LoLoopFilterCfg_t filterCfg = { 0 };
	int ret;

	ret = adrv903x_api_call(phy, adi_adrv903x_LoLoopFilterGet,
				loName, &filterCfg);
	if (ret)
		return ret;

	*bw_khz = filterCfg.loopBandwidth_kHz;
	*phase_deg = filterCfg.phaseMargin_degrees;

	return 0;
}

int adrv903x_lo_loop_filter_set(struct adrv903x_rf_phy *phy,
				adi_adrv903x_LoName_e loName,
				bool set_bw, u32 val)
{
	adi_adrv903x_LoLoopFilterCfg_t filterCfg = { 0 };
	int ret;

	ret = adrv903x_api_call(phy, adi_adrv903x_LoLoopFilterGet,
				loName, &filterCfg);
	if (ret)
		return ret;

	filterCfg.loopBandwidth_kHz = clamp(filterCfg.loopBandwidth_kHz, 60, 1000);
	filterCfg.phaseMargin_degrees = clamp(filterCfg.phaseMargin_degrees, 45, 75);

	if (set_bw)
		filterCfg.loopBandwidth_kHz = clamp(val, 60, 1000);
	else
		filterCfg.phaseMargin_degrees = clamp(val, 45, 75);

	ret = adrv903x_api_call(phy, adi_adrv903x_LoLoopFilterSet,
				loName, &filterCfg);
	if (ret)
		return ret;

	if (set_bw) {
		adi_adrv903x_LoConfigReadback_t loReadback = { 0 };
		adi_adrv903x_LoConfig_t loConfig = { 0 };

		loReadback.loName = loName;
		ret = adrv903x_api_call(phy, adi_adrv903x_LoFrequencyGet,
					&loReadback);
		if (ret)
			return ret;
		loConfig.loName = loName;
		loConfig.loFrequency_Hz = loReadback.loFrequency_Hz;
		ret = adrv903x_api_call(phy, adi_adrv903x_LoFrequencySet,
					&loConfig);
	}

	return ret;
}

/*
 * The Tx DAC sample rate is not part of the data the API extracts from the
 * profile, so read it from the Tx profile of the first enabled Tx channel.
 */
static int adrv903x_tx_dac_rate_get(struct adrv903x_rf_phy *phy)
{
	const u8 *assign = phy->palauDevice->initExtract.chanAssign;
	struct device *dev = &phy->spi->dev;
	const struct firmware *fw;
	unsigned int i;
	size_t offset;
	int ret;

	for (i = 0; i < ADRV903X_NUM_TXRX_CHAN; i++) {
		if (assign[i] < ADRV903X_NUM_TX_PROFILES)
			break;
	}

	if (i == ADRV903X_NUM_TXRX_CHAN)
		return 0;

	ret = request_firmware(&fw, phy->trxBinaryInfoPtr.cpuProfile.filePath,
			       dev);
	if (ret)
		return ret;

	offset = offsetof(adrv903x_RadioProfile_t, txConfig) +
		 assign[i] * sizeof(adrv903x_TxConfig_t) +
		 offsetof(adrv903x_TxConfig_t, txDacRate_kHz);

	if (offset + sizeof(u32) <= fw->size)
		phy->tx_dac_rate_khz = get_unaligned_le32(fw->data + offset);
	else
		ret = -EINVAL;

	release_firmware(fw);

	return ret;
}

/*
 * The Tx QEC tracking cal needs the LO to be more than 1 MHz away from
 * i * fs / (2 * m), for all integers i and m = 2, 4, ... 12, where fs is the
 * Tx DAC sample rate. An LO frequency closer than that is a "blackout"
 * frequency.
 */
static bool adrv903x_lo_is_blackout(struct adrv903x_rf_phy *phy, u64 freq_hz)
{
	u64 fs_hz = (u64)phy->tx_dac_rate_khz * 1000;
	unsigned int m;
	u64 rem;

	if (!fs_hz || !freq_hz)
		return false;

	/* compare 2 * m * LO against the multiples of fs, to stay in integers */
	for (m = 2; m <= 12; m += 2) {
		div64_u64_rem(2 * m * freq_hz, fs_hz, &rem);
		if (min(rem, fs_hz - rem) <= 2 * m * ADRV903X_LO_BLACKOUT_MARGIN_HZ)
			return true;
	}

	return false;
}

static int adrv903x_phy_lo_freq_set(struct adrv903x_rf_phy *phy,
				    int lo_idx, u64 freq_hz)
{
	adi_adrv903x_TrackingCalEnableMasks_t saved_tc = { 0 };
	adi_adrv903x_LoConfig_t lo_config = {
		.loName = ADI_ADRV903X_LO0 + lo_idx,
		.loFrequency_Hz = freq_hz,
	};
	u32 saved_orx, saved_rx, saved_tx;
	bool type2, blackout;
	unsigned int i;
	int ret, err;

	if (phy->tx_cal_mode == ADRV903X_LO_CAL_NONE) {
		ret = adrv903x_api_call(phy, adi_adrv903x_LoFrequencySet,
					&lo_config);
		if (!ret)
			phy->lo_freq_hz[lo_idx] = freq_hz;
		return ret;
	}

	type2 = phy->tx_cal_mode == ADRV903X_LO_CAL_INIT ||
		adrv903x_lo_change_is_type2(phy->lo_freq_hz[lo_idx], freq_hz);
	blackout = adrv903x_lo_is_blackout(phy, freq_hz);

	ret = adrv903x_api_call(phy, adi_adrv903x_RxTxEnableGet,
				&saved_orx, &saved_rx, &saved_tx);
	if (ret)
		return ret;

	ret = adrv903x_api_call(phy, adi_adrv903x_TrackingCalsEnableGet,
				&saved_tc);
	if (ret)
		return ret;

	/* also restore what a previous blackout frequency left disabled */
	if (phy->lo_blackout_tc_valid) {
		for (i = 0; i < ADI_ADRV903X_NUM_TRACKING_CAL_CHANNELS; i++)
			saved_tc.enableMask[i] |= phy->lo_blackout_tc.enableMask[i];
	}

	ret = adrv903x_api_call(phy, adi_adrv903x_TrackingCalsEnableSet,
				ADI_ADRV903X_TC_ALL_CALS, 0xFFU,
				ADI_ADRV903X_TRACKING_CAL_DISABLE);
	if (ret)
		return ret;

	ret = adrv903x_api_call(phy, adi_adrv903x_RxTxEnableSet,
				saved_orx, 0x00U, saved_rx, 0x00U,
				saved_tx, 0x00U);
	if (ret)
		goto restore_tc;

	ret = adrv903x_api_call(phy, adi_adrv903x_LoFrequencySet, &lo_config);
	if (ret)
		goto restore_en;

	phy->lo_freq_hz[lo_idx] = freq_hz;

	/*
	 * Do not run the Tx cals at a blackout frequency: skip them and leave
	 * the tracking cals disabled until the LO is moved away from it.
	 */
	if (blackout) {
		dev_warn(&phy->spi->dev,
			 "LO%d: %llu Hz is a blackout frequency, Tx cals skipped, tracking cals left disabled\n",
			 lo_idx, freq_hz);
		goto restore_en;
	}

	if (type2) {
		adi_adrv903x_InitCals_t cals = {
			.calMask = ADRV903X_LO_RETUNE_CAL_MASK,
			.txChannelMask = phy->adrv903xPostMcsInitInst.initCals.txChannelMask,
			.rxChannelMask = phy->adrv903xPostMcsInitInst.initCals.rxChannelMask,
			.orxChannelMask = phy->adrv903xPostMcsInitInst.initCals.orxChannelMask,
		};

		ret = adrv903x_api_call(phy, adi_adrv903x_InitCalsRun,
					&cals);
		if (ret)
			goto restore_en;

		ret = adrv903x_api_call(phy, adi_adrv903x_InitCalsWait,
					ADRV903X_LO_RETUNE_CAL_TIMEOUT_MS);
	} else {
		adi_adrv903x_TxLolReset_t lol_reset = {
			.channelMask = saved_tx,
			.resetType = ADI_ADRV903X_TX_LOL_SOFT_RESET,
		};
		adi_adrv903x_TxQecReset_t qec_reset = {
			.channelMask = saved_tx,
			.resetType = ADI_ADRV903X_TX_QEC_TRACKING_CHANNEL_RESET,
		};

		ret = adrv903x_api_call(phy, adi_adrv903x_TxLolReset,
					&lol_reset);
		if (ret)
			goto restore_en;

		ret = adrv903x_api_call(phy, adi_adrv903x_TxQecReset,
					&qec_reset);
	}

restore_en:
	err = adrv903x_api_call(phy, adi_adrv903x_RxTxEnableSet,
				saved_orx, saved_orx, saved_rx, saved_rx,
				saved_tx, saved_tx);
	if (!ret)
		ret = err;

	if (blackout && !ret) {
		phy->lo_blackout_tc = saved_tc;
		phy->lo_blackout_tc_valid = true;
		return 0;
	}
restore_tc:
	for (i = 0; i < ADI_ADRV903X_NUM_TRACKING_CAL_CHANNELS; i++) {
		if (!saved_tc.enableMask[i])
			continue;

		err = adrv903x_api_call(phy, adi_adrv903x_TrackingCalsEnableSet,
					saved_tc.enableMask[i], BIT(i),
					ADI_ADRV903X_TRACKING_CAL_ENABLE);
		if (!ret)
			ret = err;
	}

	if (!ret)
		phy->lo_blackout_tc_valid = false;

	return ret;
}

static ssize_t adrv903x_phy_lo_write(struct iio_dev *indio_dev,
				     uintptr_t private,
				     const struct iio_chan_spec *chan,
				     const char *buf, size_t len)
{
	struct adrv903x_rf_phy *phy = iio_priv(indio_dev);
	int ret = 0;
	u64 readin;

	switch (private) {
	case LOEXT_FREQ:
		ret = kstrtoull(buf, 10, &readin);
		if (ret)
			return ret;

		scoped_guard(mutex, &phy->lock) {
			ret = adrv903x_phy_lo_freq_set(phy, chan->channel,
						       readin);
		}
		break;
	case LOEXT_LOOP_BW:
	case LOEXT_PHASE_MARGIN:
		ret = kstrtoull(buf, 10, &readin);
		if (ret)
			return ret;

		scoped_guard(mutex, &phy->lock) {
			ret = adrv903x_lo_loop_filter_set(phy,
							  ADI_ADRV903X_LO0 + chan->channel,
							  private == LOEXT_LOOP_BW,
							  readin);
		}
		break;
	default:
		ret = -EINVAL;
		break;
	}

	return ret ? ret : len;
}

static ssize_t adrv903x_phy_lo_read(struct iio_dev *indio_dev,
				    uintptr_t private,
				    const struct iio_chan_spec *chan, char *buf)
{
	struct adrv903x_rf_phy *phy = iio_priv(indio_dev);
	adi_adrv903x_LoConfigReadback_t loConfig = { 0 };
	u32 bw_khz, phase_deg;
	int ret;

	guard(mutex)(&phy->lock);
	switch (private) {
	case LOEXT_FREQ:
		loConfig.loName = ADI_ADRV903X_LO0 + chan->channel;
		ret = adrv903x_api_call(phy, adi_adrv903x_LoFrequencyGet, &loConfig);
		if (ret)
			return ret;
		return sysfs_emit(buf, "%llu\n", loConfig.loFrequency_Hz);
	case LOEXT_LOOP_BW:
	case LOEXT_PHASE_MARGIN:
		ret = adrv903x_lo_loop_filter_get(phy,
						  ADI_ADRV903X_LO0 + chan->channel,
						  &bw_khz, &phase_deg);
		if (ret)
			return ret;
		if (private == LOEXT_LOOP_BW)
			return sysfs_emit(buf, "%u\n", bw_khz);
		return sysfs_emit(buf, "%u\n", phase_deg);
	case LOEXT_BLACKOUT:
		return sysfs_emit(buf, "%d\n",
				  adrv903x_lo_is_blackout(phy,
							  phy->lo_freq_hz[chan->channel]));
	default:
		return -EINVAL;
	}
}

#define _ADRV903X_EXT_LO_INFO(_name, _ident)                                   \
	{                                                                      \
		.name = _name, .read = adrv903x_phy_lo_read,                   \
		.write = adrv903x_phy_lo_write, .private = _ident,             \
	}

static const struct iio_chan_spec_ext_info adrv903x_phy_ext_lo_info[] = {
	/* Ideally we use IIO_CHAN_INFO_FREQUENCY, but there are
	 * values > 2^32 in order to support the entire frequency range
	 * in Hz. Using scale is a bit ugly.
	 */
	_ADRV903X_EXT_LO_INFO("frequency", LOEXT_FREQ),
	_ADRV903X_EXT_LO_INFO("lo_loop_filter_bandwidth_khz", LOEXT_LOOP_BW),
	_ADRV903X_EXT_LO_INFO("lo_loop_filter_phase_margin_degrees", LOEXT_PHASE_MARGIN),
	{
		.name = "frequency_blackout",
		.read = adrv903x_phy_lo_read,
		.private = LOEXT_BLACKOUT,
	},
	{},
};

/* Helper function to populate rxNcoConfig structure with stored values */
static void adrv903x_populate_rx_nco_config(struct adrv903x_rf_phy *phy,
					    adi_adrv903x_RxNcoConfig_t *rxNcoConfig,
					    u8 channel)
{
	rxNcoConfig->chanSelect = ADI_ADRV903X_RX0 << channel;
	rxNcoConfig->enable = phy->rx_nco_en[channel];
	rxNcoConfig->bandSelect = phy->rx_nco_band_sel[channel];
	rxNcoConfig->frequencyKhz = phy->rx_nco_freq_khz[channel];
	rxNcoConfig->phase = phy->rx_nco_phase[channel];
}

/* Helper function to populate orxNcoConfig structure with stored values */
static void adrv903x_populate_orx_nco_config(struct adrv903x_rf_phy *phy,
					     adi_adrv903x_ORxNcoConfig_t *orxNcoConfig,
					     u8 orx_channel)
{
	orxNcoConfig->chanSelect = ADI_ADRV903X_ORX0 << orx_channel;
	orxNcoConfig->enable = phy->orx_nco_en[orx_channel];
	orxNcoConfig->ncoSelect = phy->orx_nco_sel[orx_channel];
	orxNcoConfig->frequencyKhz = phy->orx_nco_freq_khz[orx_channel];
	orxNcoConfig->phase = phy->orx_nco_phase[orx_channel];
}

static ssize_t adrv903x_phy_rx_write(struct iio_dev *indio_dev,
				     uintptr_t private,
				     const struct iio_chan_spec *chan,
				     const char *buf, size_t len)
{
	struct adrv903x_rf_phy *phy = iio_priv(indio_dev);

	adi_adrv903x_TrackingCalibrationMask_t calMask = 0;
	bool enable;
	int ret = 0;
	u32 mask;
	s32 val;

	switch (private) {
	case RX_NCO_FREQ:
	case RX_NCO_PHASE:
	case RX_NCO_BAND_SEL:
	case ORX_NCO_FREQ:
	case ORX_NCO_PHASE:
	case ORX_NCO_SEL:
		ret = kstrtos32(buf, 0, &val);
		if (ret)
			return ret;
		break;
	default:
		ret = kstrtobool(buf, &enable);
		if (ret)
			return ret;
		break;
	}

	guard(mutex)(&phy->lock);

	switch (private) {
	case RX_QEC:
		if (chan->channel <= CHAN_RX8) {
			mask = ADI_ADRV903X_RX0 << chan->channel;
			calMask = ADI_ADRV903X_TC_RX_QEC_MASK;

			ret = adrv903x_api_call(phy, adi_adrv903x_TrackingCalsEnableSet, calMask,
						mask,
						enable ? ADI_ADRV903X_TRACKING_CAL_ENABLE :
							ADI_ADRV903X_TRACKING_CAL_DISABLE);
		}
		break;
	case RX_DIG_DC:
		if (chan->channel <= CHAN_RX8) {
			mask = ADI_ADRV903X_RX0 << chan->channel;

			ret = adrv903x_api_call(phy, adi_adrv903x_DigDcOffsetEnableSet, mask,
						enable ? 0xFF : 0x00);
		}
		break;
	case RX_ADC:
		if (chan->channel <= CHAN_RX8) {
			mask = ADI_ADRV903X_RX0 << chan->channel;
			calMask = ADI_ADRV903X_TC_RX_ADC_MASK;

			ret = adrv903x_api_call(phy, adi_adrv903x_TrackingCalsEnableSet, calMask,
						mask,
						enable ? ADI_ADRV903X_TRACKING_CAL_ENABLE :
							ADI_ADRV903X_TRACKING_CAL_DISABLE);
		} else {
			mask = chan->channel - CHAN_RX8;
			calMask = ADI_ADRV903X_TC_ORX_ADC_MASK;

			ret = adrv903x_api_call(phy, adi_adrv903x_TrackingCalsEnableSet, calMask,
						mask,
						enable ? ADI_ADRV903X_TRACKING_CAL_ENABLE :
							ADI_ADRV903X_TRACKING_CAL_DISABLE);
		}
		break;
	case RX_NCO_EN:
		if (chan->channel <= CHAN_RX8) {
			adi_adrv903x_RxNcoConfig_t rxNcoConfig = { 0 };

			adrv903x_populate_rx_nco_config(phy, &rxNcoConfig, chan->channel);
			rxNcoConfig.enable = enable;

			ret = adrv903x_api_call(phy, adi_adrv903x_RxNcoShifterSet, &rxNcoConfig);
			if (!ret)
				phy->rx_nco_en[chan->channel] = enable;
		} else {
			ret = -EINVAL;
		}
		break;
	case RX_NCO_FREQ:
		if (chan->channel <= CHAN_RX8) {
			adi_adrv903x_RxNcoConfig_t rxNcoConfigFreq = { 0 };

			phy->rx_nco_freq_khz[chan->channel] = val;

			if (phy->rx_nco_en[chan->channel]) {
				adrv903x_populate_rx_nco_config(phy, &rxNcoConfigFreq, chan->channel);
				rxNcoConfigFreq.frequencyKhz = val;

				ret = adrv903x_api_call(phy, adi_adrv903x_RxNcoShifterSet, &rxNcoConfigFreq);
			}
		} else {
			ret = -EINVAL;
		}
		break;
	case RX_NCO_PHASE:
		if (chan->channel <= CHAN_RX8) {
			adi_adrv903x_RxNcoConfig_t rxNcoConfigPhase = { 0 };

			if (val < 0 || val > 359) {
				ret = -EINVAL;
				break;
			}

			phy->rx_nco_phase[chan->channel] = val;

			if (phy->rx_nco_en[chan->channel]) {
				adrv903x_populate_rx_nco_config(phy, &rxNcoConfigPhase, chan->channel);
				rxNcoConfigPhase.phase = val;

				ret = adrv903x_api_call(phy, adi_adrv903x_RxNcoShifterSet, &rxNcoConfigPhase);
			}
		} else {
			ret = -EINVAL;
		}
		break;
	case RX_NCO_BAND_SEL:
		if (chan->channel <= CHAN_RX8) {
			adi_adrv903x_RxNcoConfig_t rxNcoConfigBand = { 0 };

			if (val < 0 || val > 1) {
				ret = -EINVAL;
				break;
			}

			phy->rx_nco_band_sel[chan->channel] = val;

			if (phy->rx_nco_en[chan->channel]) {
				adrv903x_populate_rx_nco_config(phy, &rxNcoConfigBand, chan->channel);
				rxNcoConfigBand.bandSelect = val;

				ret = adrv903x_api_call(phy, adi_adrv903x_RxNcoShifterSet, &rxNcoConfigBand);
			}
		} else {
			ret = -EINVAL;
		}
		break;
	case ORX_NCO_EN:
		if (chan->channel > CHAN_RX8) {
			adi_adrv903x_ORxNcoConfig_t orxNcoConfig = { 0 };
			u8 orx_idx = chan->channel - CHAN_OBS_RX1;

			adrv903x_populate_orx_nco_config(phy, &orxNcoConfig, orx_idx);
			orxNcoConfig.enable = enable;

			ret = adrv903x_api_call(phy, adi_adrv903x_OrxNcoSet_v2, &orxNcoConfig);
			if (!ret)
				phy->orx_nco_en[orx_idx] = enable;
		} else {
			ret = -EINVAL;
		}
		break;
	case ORX_NCO_FREQ:
		if (chan->channel > CHAN_RX8) {
			adi_adrv903x_ORxNcoConfig_t orxNcoConfigFreq = { 0 };
			u8 orx_idx = chan->channel - CHAN_OBS_RX1;

			phy->orx_nco_freq_khz[orx_idx] = val;

			if (phy->orx_nco_en[orx_idx]) {
				adrv903x_populate_orx_nco_config(phy, &orxNcoConfigFreq, orx_idx);
				orxNcoConfigFreq.frequencyKhz = val;

				ret = adrv903x_api_call(phy, adi_adrv903x_OrxNcoSet_v2, &orxNcoConfigFreq);
			}
		} else {
			ret = -EINVAL;
		}
		break;
	case ORX_NCO_PHASE:
		if (chan->channel > CHAN_RX8) {
			adi_adrv903x_ORxNcoConfig_t orxNcoConfigPhase = { 0 };
			u8 orx_idx = chan->channel - CHAN_OBS_RX1;

			if (val < 0 || val > 359) {
				ret = -EINVAL;
				break;
			}

			phy->orx_nco_phase[orx_idx] = val;

			if (phy->orx_nco_en[orx_idx]) {
				adrv903x_populate_orx_nco_config(phy, &orxNcoConfigPhase, orx_idx);
				orxNcoConfigPhase.phase = val;

				ret = adrv903x_api_call(phy, adi_adrv903x_OrxNcoSet_v2, &orxNcoConfigPhase);
			}
		} else {
			ret = -EINVAL;
		}
		break;
	case ORX_NCO_SEL:
		if (chan->channel > CHAN_RX8) {
			adi_adrv903x_ORxNcoConfig_t orxNcoConfigSel = { 0 };
			u8 orx_idx = chan->channel - CHAN_OBS_RX1;

			if (val < 0 || val > 1) {
				ret = -EINVAL;
				break;
			}

			phy->orx_nco_sel[orx_idx] = val;

			if (phy->orx_nco_en[orx_idx]) {
				adrv903x_populate_orx_nco_config(phy, &orxNcoConfigSel, orx_idx);
				orxNcoConfigSel.ncoSelect = val;

				ret = adrv903x_api_call(phy, adi_adrv903x_OrxNcoSet_v2, &orxNcoConfigSel);
			}
		} else {
			ret = -EINVAL;
		}
		break;
	default:
		ret = -EINVAL;
	}

	return ret ? ret : len;
}

static ssize_t adrv903x_phy_rx_read(struct iio_dev *indio_dev,
				    uintptr_t private,
				    const struct iio_chan_spec *chan, char *buf)
{
	struct adrv903x_rf_phy *phy = iio_priv(indio_dev);
	adi_adrv903x_TrackingCalEnableMasks_t enableMasks;
	adi_adrv903x_TrackingCalibrationMask_t chan_cals;
	u8 isEnabled;
	int ret = 0;
	u32 mask;

	guard(mutex)(&phy->lock);

	switch (private) {
	case RX_QEC:
		if (chan->channel <= CHAN_RX8) {
			ret = adi_adrv903x_TrackingCalsEnableGet(phy->palauDevice, &enableMasks);
			if (ret == 0) {
				chan_cals = enableMasks.enableMask[chan->channel];
				ret = sysfs_emit(buf, "%d\n",
						 !!(chan_cals & ADI_ADRV903X_TC_RX_QEC_MASK));
			}
		}
		break;
	case RX_DIG_DC:
		mask = ADI_ADRV903X_RX0 << chan->channel;
		ret = adrv903x_api_call(phy, adi_adrv903x_DigDcOffsetEnableGet, mask, &isEnabled);

		if (ret == 0)
			ret = sysfs_emit(buf, "%d\n", isEnabled);
		break;
	case RX_RF_BANDWIDTH:
		if (chan->channel <= CHAN_RX8)
			ret = sysfs_emit(buf, "%u\n",
					 phy->adi_adrv903x_device.initExtract.rx.rxChannelCfg[chan->channel].rfBandwidth_kHz *
					 1000);
		else
			ret = sysfs_emit(buf, "%u\n",
					 phy->adi_adrv903x_device.initExtract.orx.orxChannelCfg[chan->channel - CHAN_OBS_RX1].rfBandwidth_kHz *
					 1000);
		break;
	case RX_ADC:
		if (chan->channel <= CHAN_RX8) {
			ret = adi_adrv903x_TrackingCalsEnableGet(phy->palauDevice, &enableMasks);
			if (ret == 0) {
				chan_cals = enableMasks.enableMask[chan->channel];
				ret = sysfs_emit(buf, "%d\n",
						 !!(chan_cals & ADI_ADRV903X_TC_RX_ADC_MASK));
			}
		} else {
			ret = adi_adrv903x_TrackingCalsEnableGet(phy->palauDevice, &enableMasks);
			if (ret == 0) {
				chan_cals = enableMasks.enableMask[chan->channel - CHAN_OBS_RX1];
				ret = sysfs_emit(buf, "%d\n",
						 !!(chan_cals & ADI_ADRV903X_TC_ORX_ADC_MASK));
			}
		}
		break;
	case RX_NCO_EN:
		if (chan->channel <= CHAN_RX8)
			ret = sysfs_emit(buf, "%d\n", phy->rx_nco_en[chan->channel]);
		else
			ret = -EINVAL;
		break;
	case RX_NCO_FREQ:
		if (chan->channel <= CHAN_RX8)
			ret = sysfs_emit(buf, "%d\n", phy->rx_nco_freq_khz[chan->channel]);
		else
			ret = -EINVAL;
		break;
	case RX_NCO_PHASE:
		if (chan->channel <= CHAN_RX8)
			ret = sysfs_emit(buf, "%d\n", phy->rx_nco_phase[chan->channel]);
		else
			ret = -EINVAL;
		break;
	case RX_NCO_BAND_SEL:
		if (chan->channel <= CHAN_RX8)
			ret = sysfs_emit(buf, "%d\n", phy->rx_nco_band_sel[chan->channel]);
		else
			ret = -EINVAL;
		break;
	case ORX_NCO_EN:
		if (chan->channel > CHAN_RX8)
			ret = sysfs_emit(buf, "%d\n", phy->orx_nco_en[chan->channel - CHAN_OBS_RX1]);
		else
			ret = -EINVAL;
		break;
	case ORX_NCO_FREQ:
		if (chan->channel > CHAN_RX8)
			ret = sysfs_emit(buf, "%d\n", phy->orx_nco_freq_khz[chan->channel - CHAN_OBS_RX1]);
		else
			ret = -EINVAL;
		break;
	case ORX_NCO_PHASE:
		if (chan->channel > CHAN_RX8)
			ret = sysfs_emit(buf, "%d\n", phy->orx_nco_phase[chan->channel - CHAN_OBS_RX1]);
		else
			ret = -EINVAL;
		break;
	case ORX_NCO_SEL:
		if (chan->channel > CHAN_RX8)
			ret = sysfs_emit(buf, "%d\n", phy->orx_nco_sel[chan->channel - CHAN_OBS_RX1]);
		else
			ret = -EINVAL;
		break;
	default:
		ret = -EINVAL;
	}

	return ret;
}

#define _ADRV903X_EXT_RX_INFO(_name, _ident)                                   \
	{                                                                      \
		.name = _name, .read = adrv903x_phy_rx_read,                   \
		.write = adrv903x_phy_rx_write, .private = _ident,             \
	}

static ssize_t adrv903x_phy_tx_read(struct iio_dev *indio_dev,
				    uintptr_t private,
				    const struct iio_chan_spec *chan, char *buf)
{
	struct adrv903x_rf_phy *phy = iio_priv(indio_dev);
	adi_adrv903x_TrackingCalEnableMasks_t enableMasks[ADI_ADRV903X_NUM_TRACKING_CAL_CHANNELS] = { 0 };
	adi_adrv903x_TrackingCalibrationMask_t chan_cals;
	int val, ret = 0;

	if (chan->channel > CHAN_TX8)
		return -EINVAL;

	guard(mutex)(&phy->lock);
	switch (private) {
	case TX_QEC:
		ret = adrv903x_api_call(phy, adi_adrv903x_TrackingCalsEnableGet, enableMasks);
		if (ret == 0) {
			chan_cals = enableMasks->enableMask[chan->channel];
			val = !!(chan_cals & ADI_ADRV903X_TC_TX_QEC_MASK);
		}
		break;
	case TX_LOL:
		ret = adrv903x_api_call(phy, adi_adrv903x_TrackingCalsEnableGet, enableMasks);
		if (ret == 0) {
			chan_cals = enableMasks->enableMask[chan->channel];
			val = !!(chan_cals & ADI_ADRV903X_TC_TX_LOL_MASK);
		}
		break;
	case TX_RF_BANDWIDTH:
		val = phy->adi_adrv903x_device.initExtract.tx.txChannelCfg[chan->channel]
			      .rfBandwidth_kHz * 1000;
		break;
	case TX_LB_ADC:
		ret = adrv903x_api_call(phy, adi_adrv903x_TrackingCalsEnableGet, enableMasks);
		if (ret == 0) {
			chan_cals = enableMasks->enableMask[chan->channel];
			val = !!(chan_cals & ADI_ADRV903X_TC_TX_LB_ADC_MASK);
		}
		break;
	case TX_TEST_TONE_EN:
		/* Store test tone enable state in phy structure */
		val = phy->tx_test_tone_en[chan->channel];
		break;
	case TX_TEST_TONE_FREQ:
		val = phy->tx_test_tone_freq_khz[chan->channel];
		break;
	case TX_TEST_TONE_PHASE:
		val = phy->tx_test_tone_phase[chan->channel];
		break;
	case TX_TEST_TONE_NCO_SEL:
		val = phy->tx_test_tone_nco_sel[chan->channel];
		break;
	case TX_TEST_TONE_ATTEN:
		val = phy->tx_test_tone_atten[chan->channel];
		break;
	default:
		ret = -EINVAL;
	}

	if (ret == 0)
		ret = sysfs_emit(buf, "%d\n", val);

	return ret;
}

static void adrv903x_populate_tx_nco_config(struct adrv903x_rf_phy *phy,
					    adi_adrv903x_TxTestNcoConfig_t *txNcoConfig,
					    u8 channel)
{
	txNcoConfig->chanSelect = ADI_ADRV903X_TX0 << channel;
	txNcoConfig->enable = phy->tx_test_tone_en[channel];
	txNcoConfig->ncoSelect = phy->tx_test_tone_nco_sel[channel];
	txNcoConfig->frequencyKhz = phy->tx_test_tone_freq_khz[channel] ?: 10000;
	txNcoConfig->phase = phy->tx_test_tone_phase[channel];
	txNcoConfig->attenCtrl = phy->tx_test_tone_atten[channel];
}

static ssize_t adrv903x_phy_tx_write(struct iio_dev *indio_dev,
				     uintptr_t private,
				     const struct iio_chan_spec *chan,
				     const char *buf, size_t len)
{
	adi_adrv903x_TrackingCalibrationMask_t calMask = 0;
	struct adrv903x_rf_phy *phy = iio_priv(indio_dev);
	bool enable;
	int ret = 0;
	u64 mask;
	u32 val;

	if (chan->channel > CHAN_TX8)
		return -EINVAL;

	switch (private) {
	case TX_TEST_TONE_FREQ:
	case TX_TEST_TONE_PHASE:
	case TX_TEST_TONE_NCO_SEL:
	case TX_TEST_TONE_ATTEN:
		ret = kstrtou32(buf, 0, &val);
		if (ret)
			return ret;
		break;
	default:
		ret = kstrtobool(buf, &enable);
		if (ret)
			return ret;
		break;
	}

	guard(mutex)(&phy->lock);

	switch (private) {
	case TX_QEC:
		mask = ADI_ADRV903X_TX0 << chan->channel;
		calMask = ADI_ADRV903X_TC_TX_QEC_MASK;

		ret = adrv903x_api_call(phy, adi_adrv903x_TrackingCalsEnableSet, calMask,
					mask,
					enable ? ADI_ADRV903X_TRACKING_CAL_ENABLE :
						ADI_ADRV903X_TRACKING_CAL_DISABLE);
		break;
	case TX_LOL:
		mask = ADI_ADRV903X_TX0 << chan->channel;
		calMask = ADI_ADRV903X_TC_TX_LOL_MASK;

		ret = adrv903x_api_call(phy, adi_adrv903x_TrackingCalsEnableSet,
					calMask, mask,
					enable ? ADI_ADRV903X_TRACKING_CAL_ENABLE :
						ADI_ADRV903X_TRACKING_CAL_DISABLE);
		break;
	case TX_LB_ADC:
		mask = ADI_ADRV903X_TX0 << chan->channel;
		calMask = ADI_ADRV903X_TC_TX_LB_ADC_MASK;

		ret = adrv903x_api_call(phy, adi_adrv903x_TrackingCalsEnableSet, calMask,
					mask,
					enable ? ADI_ADRV903X_TRACKING_CAL_ENABLE :
						ADI_ADRV903X_TRACKING_CAL_DISABLE);
		break;
	case TX_TEST_TONE_EN: {
		adi_adrv903x_TxTestNcoConfig_t txNcoConfig = { 0 };

		adrv903x_populate_tx_nco_config(phy, &txNcoConfig, chan->channel);
		txNcoConfig.enable = enable;

		ret = adrv903x_api_call(phy, adi_adrv903x_TxTestToneSet, &txNcoConfig);
		if (!ret)
			phy->tx_test_tone_en[chan->channel] = enable;
		break;
	}
	case TX_TEST_TONE_FREQ: {
		adi_adrv903x_TxTestNcoConfig_t txNcoConfigFreq = { 0 };

		phy->tx_test_tone_freq_khz[chan->channel] = val;

		if (phy->tx_test_tone_en[chan->channel]) {
			adrv903x_populate_tx_nco_config(phy, &txNcoConfigFreq, chan->channel);
			txNcoConfigFreq.frequencyKhz = val;

			ret = adrv903x_api_call(phy, adi_adrv903x_TxTestToneSet, &txNcoConfigFreq);
		}
		break;
	}
	case TX_TEST_TONE_PHASE: {
		adi_adrv903x_TxTestNcoConfig_t txNcoConfigPhase = { 0 };

		if (val > 359) {
			ret = -EINVAL;
			break;
		}

		phy->tx_test_tone_phase[chan->channel] = val;

		if (phy->tx_test_tone_en[chan->channel]) {
			adrv903x_populate_tx_nco_config(phy, &txNcoConfigPhase, chan->channel);
			txNcoConfigPhase.phase = val;

			ret = adrv903x_api_call(phy, adi_adrv903x_TxTestToneSet, &txNcoConfigPhase);
		}
		break;
	}
	case TX_TEST_TONE_NCO_SEL: {
		adi_adrv903x_TxTestNcoConfig_t txNcoConfigNco = { 0 };

		if (val > 1) {
			ret = -EINVAL;
			break;
		}

		phy->tx_test_tone_nco_sel[chan->channel] = val;

		if (phy->tx_test_tone_en[chan->channel]) {
			adrv903x_populate_tx_nco_config(phy, &txNcoConfigNco, chan->channel);
			txNcoConfigNco.ncoSelect = val;

			ret = adrv903x_api_call(phy, adi_adrv903x_TxTestToneSet, &txNcoConfigNco);
		}
		break;
	}
	case TX_TEST_TONE_ATTEN: {
		adi_adrv903x_TxTestNcoConfig_t txNcoConfigAtten = { 0 };

		if (val > 8) {
			ret = -EINVAL;
			break;
		}

		phy->tx_test_tone_atten[chan->channel] = val;

		if (phy->tx_test_tone_en[chan->channel]) {
			adrv903x_populate_tx_nco_config(phy, &txNcoConfigAtten, chan->channel);
			txNcoConfigAtten.attenCtrl = val;

			ret = adrv903x_api_call(phy, adi_adrv903x_TxTestToneSet, &txNcoConfigAtten);
		}
		break;
	}
	default:
		ret = -EINVAL;
	}

	return ret ? ret : len;
}

#define _ADRV903X_EXT_TX_INFO(_name, _ident)                                   \
	{                                                                      \
		.name = _name, .read = adrv903x_phy_tx_read,                   \
		.write = adrv903x_phy_tx_write, .private = _ident,             \
	}

static int adrv903x_set_agc_mode(struct iio_dev *indio_dev,
				 const struct iio_chan_spec *chan, u32 mode)
{
	struct adrv903x_rf_phy *phy = iio_priv(indio_dev);
	adi_adrv903x_RxGainCtrlModeCfg_t modeCfg = { 0 };

	if (chan->channel > CHAN_RX8)
		return -EINVAL;

	modeCfg.rxChannelMask = ADI_ADRV903X_RX0 << chan->channel;
	modeCfg.gainCtrlMode = mode == 0 ? ADI_ADRV903X_MGC : ADI_ADRV903X_AGC;

	guard(mutex)(&phy->lock);
	return adrv903x_api_call(phy, adi_adrv903x_RxGainCtrlModeSet, &modeCfg, 1);
}

static int adrv903x_get_agc_mode(struct iio_dev *indio_dev,
				 const struct iio_chan_spec *chan)
{
	struct adrv903x_rf_phy *phy = iio_priv(indio_dev);
	adi_adrv903x_RxGainCtrlMode_e mode;
	int ret;

	if (chan->channel > CHAN_RX8)
		return -EINVAL;

	guard(mutex)(&phy->lock);
	ret = adrv903x_api_call(phy, adi_adrv903x_RxGainCtrlModeGet,
				ADI_ADRV903X_RX0 << chan->channel, &mode);
	if (ret)
		return ret;

	return mode == ADI_ADRV903X_AGC ? 1 : 0;
}

static const char * const adrv903x_agc_modes[] = { "manual", "automatic" };

static const struct iio_enum adrv903x_agc_modes_available = {
	.items = adrv903x_agc_modes,
	.num_items = ARRAY_SIZE(adrv903x_agc_modes),
	.get = adrv903x_get_agc_mode,
	.set = adrv903x_set_agc_mode,
};

static const struct iio_chan_spec_ext_info adrv903x_phy_rx_ext_info[] = {
	/* Ideally we use IIO_CHAN_INFO_FREQUENCY, but there are
	 * values > 2^32 in order to support the entire frequency range
	 * in Hz. Using scale is a bit ugly.
	 */
	IIO_ENUM_AVAILABLE("gain_control_mode", IIO_SEPARATE, &adrv903x_agc_modes_available),
	IIO_ENUM("gain_control_mode", IIO_SEPARATE, &adrv903x_agc_modes_available),
	_ADRV903X_EXT_RX_INFO("quadrature_tracking_en", RX_QEC),
	_ADRV903X_EXT_RX_INFO("bb_dc_offset_tracking_en", RX_DIG_DC),
	_ADRV903X_EXT_RX_INFO("rf_bandwidth", RX_RF_BANDWIDTH),
	_ADRV903X_EXT_RX_INFO("adc_tracking_en", RX_ADC),
	_ADRV903X_EXT_RX_INFO("nco_en", RX_NCO_EN),
	_ADRV903X_EXT_RX_INFO("nco_frequency_khz", RX_NCO_FREQ),
	_ADRV903X_EXT_RX_INFO("nco_phase_degrees", RX_NCO_PHASE),
	_ADRV903X_EXT_RX_INFO("nco_band_select", RX_NCO_BAND_SEL),
	{},
};

static const struct iio_chan_spec_ext_info adrv903x_phy_obs_rx_ext_info[] = {
	/* Ideally we use IIO_CHAN_INFO_FREQUENCY, but there are
	 * values > 2^32 in order to support the entire frequency range
	 * in Hz. Using scale is a bit ugly.
	 */
	_ADRV903X_EXT_RX_INFO("rf_bandwidth", RX_RF_BANDWIDTH),
	_ADRV903X_EXT_RX_INFO("adc_tracking_en", RX_ADC),
	_ADRV903X_EXT_RX_INFO("nco_en", ORX_NCO_EN),
	_ADRV903X_EXT_RX_INFO("nco_frequency_khz", ORX_NCO_FREQ),
	_ADRV903X_EXT_RX_INFO("nco_phase_degrees", ORX_NCO_PHASE),
	_ADRV903X_EXT_RX_INFO("nco_select", ORX_NCO_SEL),
	{},
};

static struct iio_chan_spec_ext_info adrv903x_phy_tx_ext_info[] = {
	_ADRV903X_EXT_TX_INFO("quadrature_tracking_en", TX_QEC),
	_ADRV903X_EXT_TX_INFO("lo_leakage_tracking_en", TX_LOL),
	_ADRV903X_EXT_TX_INFO("rf_bandwidth", TX_RF_BANDWIDTH),
	_ADRV903X_EXT_TX_INFO("loopback_adc_tracking_en", TX_LB_ADC),
	_ADRV903X_EXT_TX_INFO("test_tone_en", TX_TEST_TONE_EN),
	_ADRV903X_EXT_TX_INFO("test_tone_frequency_khz", TX_TEST_TONE_FREQ),
	_ADRV903X_EXT_TX_INFO("test_tone_phase_degrees", TX_TEST_TONE_PHASE),
	_ADRV903X_EXT_TX_INFO("test_tone_nco_select", TX_TEST_TONE_NCO_SEL),
	_ADRV903X_EXT_TX_INFO("test_tone_attenuation", TX_TEST_TONE_ATTEN),
	{},
};

static int adrv903x_gainindex_to_gain(struct adrv903x_rf_phy *phy, int channel,
				      unsigned int index, int *val, int *val2)
{
	int code;

	code = MAX_RX_GAIN_mdB - (255 - index) * RX_GAIN_STEP_mdB;

	*val = code / 1000;
	*val2 = (code % 1000) * 1000;
	if (!*val)
		*val2 *= -1;

	return 0;
}

static int adrv903x_gain_to_gainindex(struct adrv903x_rf_phy *phy, int channel,
				      int val, int val2, unsigned int *index)
{
	int gain = ((abs(val) * 1000) + (abs(val2) / 1000));

	gain = clamp(gain, MIN_GAIN_mdB, MAX_RX_GAIN_mdB);
	*index = (gain - MAX_RX_GAIN_mdB) / RX_GAIN_STEP_mdB + 255;

	return 0;
}

static int adrv903x_phy_read_raw(struct iio_dev *indio_dev,
				 struct iio_chan_spec const *chan, int *val,
				 int *val2, long m)
{
	adi_adrv903x_DevTempSensorMask_e avg_mask = ADI_ADRV903X_DEVTEMP_MASK_TX0;
	struct adrv903x_rf_phy *phy = iio_priv(indio_dev);
	u32 orxchan = 0, rxchan = 0, txchan = 0;
	adi_adrv903x_DevTempData_t temp = { 0 };
	int ret;

	guard(mutex)(&phy->lock);
	switch (m) {
	case IIO_CHAN_INFO_ENABLE:
		ret = adrv903x_api_call(phy, adi_adrv903x_RxTxEnableGet, &orxchan, &rxchan,
					&txchan);
		if (ret)
			break;

		if (chan->output)
			*val = !!(txchan & (ADI_ADRV903X_TX0 << chan->channel));
		else if (chan->channel <= CHAN_RX8)
			*val = !!(rxchan & (ADI_ADRV903X_RX0 << chan->channel));
		else
			*val = !!(orxchan & (ADI_ADRV903X_RX0 << chan->channel));

		ret = IIO_VAL_INT;
		break;
	case IIO_CHAN_INFO_HARDWAREGAIN:
		if (chan->output) {
			adi_adrv903x_TxAtten_t txAtten;

			ret = adrv903x_api_call(phy, adi_adrv903x_TxAttenGet,
						1 << chan->channel, &txAtten);
			if (ret)
				break;

			*val = -1 * (txAtten.txAttenuation_mdB / 1000);
			*val2 = (txAtten.txAttenuation_mdB % 1000) * 1000;
			if (!*val)
				*val2 *= -1;

		} else {
			if (chan->channel <= CHAN_RX8) {
				adi_adrv903x_RxGain_t rxGain;

				ret = adrv903x_api_call(phy, adi_adrv903x_RxGainGet,
							1 << chan->channel, &rxGain);
				if (ret)
					break;

				ret = adrv903x_gainindex_to_gain(phy, chan->channel,
								 rxGain.gainIndex, val,
								 val2);
				if (ret)
					break;
			} else {
				u8 attenDb = 0;

				ret = adrv903x_api_call(phy, adi_adrv903x_OrxAttenGet, chan->channel - CHAN_OBS_RX1, &attenDb);
				if (ret)
					break;
				*val = attenDb;
			}
		}
		ret = IIO_VAL_INT_PLUS_MICRO_DB;
		break;
	case IIO_CHAN_INFO_SAMP_FREQ:
		switch (chan->channel) {
		case CHAN_RX1:
		case CHAN_RX2:
		case CHAN_RX3:
		case CHAN_RX4:
		case CHAN_RX5:
		case CHAN_RX6:
		case CHAN_RX7:
		case CHAN_RX8:
			*val = clk_get_rate(phy->clks[RX_SAMPL_CLK]);
			break;
		case CHAN_OBS_RX1:
		case CHAN_OBS_RX2:
			*val = clk_get_rate(phy->clks[OBS_SAMPL_CLK]);
			break;
		}

		ret = IIO_VAL_INT;
		break;
	case IIO_CHAN_INFO_PROCESSED:
		adi_adrv903x_TemperatureGet(phy->palauDevice, avg_mask, &temp);
		*val = (temp.tempDegreesCelsius[avg_mask] * 1000);
		ret = IIO_VAL_INT;
		break;
	default:
		ret = -EINVAL;
	}

	return ret;
};

static int adrv903x_write_tx_gain(struct adrv903x_rf_phy *phy,
				  const struct iio_chan_spec *chan,
				  int val, int val2)
{
	adi_adrv903x_TxAtten_t txAtten;
	int ret;

	if (val > 0 || (val == 0 && val2 > 0))
		return -EINVAL;

	txAtten.txChannelMask = 1 << chan->channel;
	txAtten.txAttenuation_mdB = (abs(val) * 1000) + (abs(val2) / 1000);

	ret = adrv903x_api_call(phy, adi_adrv903x_TxAttenSet, &txAtten, 1);

	return ret;
}

static int adrv903x_write_rx_gain(struct adrv903x_rf_phy *phy,
				  const struct iio_chan_spec *chan,
				  int val, int val2)
{
	adi_adrv903x_RxGain_t rxGain;
	u32 code;
	int ret;

	ret = adrv903x_gain_to_gainindex(phy, chan->channel, val, val2, &code);
	if (ret < 0)
		return ret;

	rxGain.gainIndex = code;
	rxGain.rxChannelMask = 1 << chan->channel;

	ret = adrv903x_api_call(phy, adi_adrv903x_RxGainSet, &rxGain, 1);

	return ret;
}

static int adrv903x_write_orx_gain(struct adrv903x_rf_phy *phy,
				   const struct iio_chan_spec *chan,
				   int val)
{
	int ret;

	ret = adrv903x_api_call(phy, adi_adrv903x_OrxAttenSet,
				chan->channel - CHAN_RX8, (u8)val);

	return ret;
}

static int adrv903x_phy_write_raw(struct iio_dev *indio_dev,
				  struct iio_chan_spec const *chan, int val,
				  int val2, long mask)
{
	u32 orxchan_msk = 0, rxchan_msk = 0, txchan_msk = 0;
	struct adrv903x_rf_phy *phy = iio_priv(indio_dev);
	u32 orxchan_en = 0, rxchan_en = 0, txchan_en = 0;
	int ret = 0;

	guard(mutex)(&phy->lock);
	switch (mask) {
	case IIO_CHAN_INFO_ENABLE:
		ret = adrv903x_api_call(phy, adi_adrv903x_RxTxEnableGet, &orxchan_msk, &rxchan_msk,
					&txchan_msk);
		if (ret)
			break;

		txchan_msk = 0;
		rxchan_msk = 0;
		orxchan_msk = 0;
		if (chan->output) {
			txchan_msk = (1 << chan->channel);
			if (val)
				txchan_en |= (ADI_ADRV903X_TX0 << chan->channel);
			else
				txchan_en &= ~(ADI_ADRV903X_TX0 << chan->channel);
		} else {
			if (chan->channel <= CHAN_RX8) {
				rxchan_msk = (1 << chan->channel);
				if (val)
					rxchan_en |= (ADI_ADRV903X_RX0 << chan->channel);
				else
					rxchan_en &= ~(ADI_ADRV903X_RX0 << chan->channel);
			} else {
				orxchan_msk = (1 << chan->channel);
				if (val)
					orxchan_en |= (ADI_ADRV903X_RX0 << chan->channel);
				else
					orxchan_en &= ~(ADI_ADRV903X_RX0 << chan->channel);
			}
		}

		ret = adrv903x_api_call(phy, adi_adrv903x_RxTxEnableSet, orxchan_msk, orxchan_en, rxchan_msk, rxchan_en,
					txchan_msk, txchan_en);
		break;

	case IIO_CHAN_INFO_HARDWAREGAIN:
		if (chan->output)
			ret = adrv903x_write_tx_gain(phy, chan, val, val2);
		else if (chan->channel <= CHAN_RX8)
			ret = adrv903x_write_rx_gain(phy, chan, val, val2);
		else
			ret = adrv903x_write_orx_gain(phy, chan, val);
		break;
	case IIO_CHAN_INFO_SAMP_FREQ:
		break;
	default:
		ret = -EINVAL;
	}

	return ret;
}

static const struct iio_chan_spec adrv903x_phy_chan[] = {
	{
		/* LO1 */
		.type = IIO_ALTVOLTAGE,
		.indexed = 1,
		.output = 1,
		.channel = 0,
		.extend_name = "LO1",
		.ext_info = adrv903x_phy_ext_lo_info,
	},
	{
		/* LO2 */
		.type = IIO_ALTVOLTAGE,
		.indexed = 1,
		.output = 1,
		.channel = 1,
		.extend_name = "LO2",
		.ext_info = adrv903x_phy_ext_lo_info,
	},
	{
		/* TX1 */
		.type = IIO_VOLTAGE,
		.indexed = 1,
		.output = 1,
		.channel = CHAN_TX1,
		.info_mask_separate = BIT(IIO_CHAN_INFO_HARDWAREGAIN) |
				      BIT(IIO_CHAN_INFO_ENABLE),
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = adrv903x_phy_tx_ext_info,
	},
	{
		/* RX1 */
		.type = IIO_VOLTAGE,
		.indexed = 1,
		.channel = CHAN_RX1,
		.info_mask_separate = BIT(IIO_CHAN_INFO_HARDWAREGAIN) |
				      BIT(IIO_CHAN_INFO_ENABLE),
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = adrv903x_phy_rx_ext_info,
	},
	{
		/* TX2 */
		.type = IIO_VOLTAGE,
		.indexed = 1,
		.output = 1,
		.channel = CHAN_TX2,
		.info_mask_separate = BIT(IIO_CHAN_INFO_HARDWAREGAIN) |
				      BIT(IIO_CHAN_INFO_ENABLE),
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = adrv903x_phy_tx_ext_info,
	},
	{
		/* RX2 */
		.type = IIO_VOLTAGE,
		.indexed = 1,
		.channel = CHAN_RX2,
		.info_mask_separate = BIT(IIO_CHAN_INFO_HARDWAREGAIN) |
				      BIT(IIO_CHAN_INFO_ENABLE),
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = adrv903x_phy_rx_ext_info,
	},
	{
		/* TX3 */
		.type = IIO_VOLTAGE,
		.indexed = 1,
		.output = 1,
		.channel = CHAN_TX3,
		.info_mask_separate = BIT(IIO_CHAN_INFO_HARDWAREGAIN) |
				      BIT(IIO_CHAN_INFO_ENABLE),
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = adrv903x_phy_tx_ext_info,
	},
	{
		/* RX3 */
		.type = IIO_VOLTAGE,
		.indexed = 1,
		.channel = CHAN_RX3,
		.info_mask_separate = BIT(IIO_CHAN_INFO_HARDWAREGAIN) |
				      BIT(IIO_CHAN_INFO_ENABLE),
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = adrv903x_phy_rx_ext_info,
	},
	{
		/* TX4 */
		.type = IIO_VOLTAGE,
		.indexed = 1,
		.output = 1,
		.channel = CHAN_TX4,
		.info_mask_separate = BIT(IIO_CHAN_INFO_HARDWAREGAIN) |
				      BIT(IIO_CHAN_INFO_ENABLE),
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = adrv903x_phy_tx_ext_info,
	},
	{
		/* RX4 */
		.type = IIO_VOLTAGE,
		.indexed = 1,
		.channel = CHAN_RX4,
		.info_mask_separate = BIT(IIO_CHAN_INFO_HARDWAREGAIN) |
				      BIT(IIO_CHAN_INFO_ENABLE),
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = adrv903x_phy_rx_ext_info,
	},
	{
		/* TX5 */
		.type = IIO_VOLTAGE,
		.indexed = 1,
		.output = 1,
		.channel = CHAN_TX5,
		.info_mask_separate = BIT(IIO_CHAN_INFO_HARDWAREGAIN) |
				      BIT(IIO_CHAN_INFO_ENABLE),
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = adrv903x_phy_tx_ext_info,
	},
	{
		/* RX5 */
		.type = IIO_VOLTAGE,
		.indexed = 1,
		.channel = CHAN_RX5,
		.info_mask_separate = BIT(IIO_CHAN_INFO_HARDWAREGAIN) |
				      BIT(IIO_CHAN_INFO_ENABLE),
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = adrv903x_phy_rx_ext_info,
	},
	{
		/* TX6 */
		.type = IIO_VOLTAGE,
		.indexed = 1,
		.output = 1,
		.channel = CHAN_TX6,
		.info_mask_separate = BIT(IIO_CHAN_INFO_HARDWAREGAIN) |
				      BIT(IIO_CHAN_INFO_ENABLE),
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = adrv903x_phy_tx_ext_info,
	},
	{
		/* RX6 */
		.type = IIO_VOLTAGE,
		.indexed = 1,
		.channel = CHAN_RX6,
		.info_mask_separate = BIT(IIO_CHAN_INFO_HARDWAREGAIN) |
				      BIT(IIO_CHAN_INFO_ENABLE),
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = adrv903x_phy_rx_ext_info,
	},
	{
		/* TX7 */
		.type = IIO_VOLTAGE,
		.indexed = 1,
		.output = 1,
		.channel = CHAN_TX7,
		.info_mask_separate = BIT(IIO_CHAN_INFO_HARDWAREGAIN) |
				      BIT(IIO_CHAN_INFO_ENABLE),
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = adrv903x_phy_tx_ext_info,
	},
	{
		/* RX7 */
		.type = IIO_VOLTAGE,
		.indexed = 1,
		.channel = CHAN_RX7,
		.info_mask_separate = BIT(IIO_CHAN_INFO_HARDWAREGAIN) |
				      BIT(IIO_CHAN_INFO_ENABLE),
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = adrv903x_phy_rx_ext_info,
	},
	{
		/* TX8 */
		.type = IIO_VOLTAGE,
		.indexed = 1,
		.output = 1,
		.channel = CHAN_TX8,
		.info_mask_separate = BIT(IIO_CHAN_INFO_HARDWAREGAIN) |
				      BIT(IIO_CHAN_INFO_ENABLE),
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = adrv903x_phy_tx_ext_info,
	},
	{
		/* RX8 */
		.type = IIO_VOLTAGE,
		.indexed = 1,
		.channel = CHAN_RX8,
		.info_mask_separate = BIT(IIO_CHAN_INFO_HARDWAREGAIN) |
				      BIT(IIO_CHAN_INFO_ENABLE),
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = adrv903x_phy_rx_ext_info,
	},
	{
		/* RX Sniffer/Observation */
		.type = IIO_VOLTAGE,
		.indexed = 1,
		.channel = CHAN_OBS_RX1,
		.info_mask_separate = BIT(IIO_CHAN_INFO_HARDWAREGAIN) |
				      BIT(IIO_CHAN_INFO_ENABLE),
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = adrv903x_phy_obs_rx_ext_info,
	},
	{
		/* RX Sniffer/Observation */
		.type = IIO_VOLTAGE,
		.indexed = 1,
		.channel = CHAN_OBS_RX2,
		.info_mask_separate = BIT(IIO_CHAN_INFO_HARDWAREGAIN) |
				      BIT(IIO_CHAN_INFO_ENABLE),
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = adrv903x_phy_obs_rx_ext_info,
	},
	{
		.type = IIO_TEMP,
		.indexed = 1,
		.channel = 0,
		.info_mask_separate = BIT(IIO_CHAN_INFO_PROCESSED),
	},
};

static const struct iio_chan_spec adrv903x_phy_chan_2t2r[] = {
	{
		/* LO1 */
		.type = IIO_ALTVOLTAGE,
		.indexed = 1,
		.output = 1,
		.channel = 0,
		.extend_name = "LO1",
		.ext_info = adrv903x_phy_ext_lo_info,
	},
	{
		/* LO2 */
		.type = IIO_ALTVOLTAGE,
		.indexed = 1,
		.output = 1,
		.channel = 1,
		.extend_name = "LO2",
		.ext_info = adrv903x_phy_ext_lo_info,
	},
	{
		/* TX1 */
		.type = IIO_VOLTAGE,
		.indexed = 1,
		.output = 1,
		.channel = CHAN_TX1,
		.info_mask_separate = BIT(IIO_CHAN_INFO_HARDWAREGAIN) |
				      BIT(IIO_CHAN_INFO_ENABLE),
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = adrv903x_phy_tx_ext_info,
	},
	{
		/* RX1 */
		.type = IIO_VOLTAGE,
		.indexed = 1,
		.channel = CHAN_RX1,
		.info_mask_separate = BIT(IIO_CHAN_INFO_HARDWAREGAIN) |
				      BIT(IIO_CHAN_INFO_ENABLE),
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = adrv903x_phy_rx_ext_info,
	},
	{
		/* TX2 - mapped to TX4 hardware channel (output 3) */
		.type = IIO_VOLTAGE,
		.indexed = 1,
		.output = 1,
		.channel = CHAN_TX5,
		.info_mask_separate = BIT(IIO_CHAN_INFO_HARDWAREGAIN) |
				      BIT(IIO_CHAN_INFO_ENABLE),
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = adrv903x_phy_tx_ext_info,
	},
	{
		/* RX2 - mapped to RX4 hardware channel (input 3) */
		.type = IIO_VOLTAGE,
		.indexed = 1,
		.channel = CHAN_RX5,
		.info_mask_separate = BIT(IIO_CHAN_INFO_HARDWAREGAIN) |
				      BIT(IIO_CHAN_INFO_ENABLE),
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = adrv903x_phy_rx_ext_info,
	},
	{
		/* RX Sniffer/Observation */
		.type = IIO_VOLTAGE,
		.indexed = 1,
		.channel = CHAN_OBS_RX1,
		.info_mask_separate = BIT(IIO_CHAN_INFO_HARDWAREGAIN) |
				      BIT(IIO_CHAN_INFO_ENABLE),
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = adrv903x_phy_obs_rx_ext_info,
	},
	{
		/* RX Sniffer/Observation */
		.type = IIO_VOLTAGE,
		.indexed = 1,
		.channel = CHAN_OBS_RX2,
		.info_mask_separate = BIT(IIO_CHAN_INFO_HARDWAREGAIN) |
				      BIT(IIO_CHAN_INFO_ENABLE),
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = adrv903x_phy_obs_rx_ext_info,
	},
	{
		.type = IIO_TEMP,
		.indexed = 1,
		.channel = 0,
		.info_mask_separate = BIT(IIO_CHAN_INFO_PROCESSED),
	},
};

static const struct iio_info adrv903x_phy_info = {
	.read_raw = &adrv903x_phy_read_raw,
	.write_raw = &adrv903x_phy_write_raw,
	.debugfs_reg_access = &adrv903x_phy_reg_access,
	.attrs = &adrv903x_phy_attribute_group,
};

#define ADRV903X_MAX_CLK_NAME 79

static char *adrv903x_clk_set_dev_name(struct adrv903x_rf_phy *phy, char *dest,
				       const char *name)
{
	size_t len = 0;

	if (!name)
		return NULL;

	if (*name == '-')
		len = strscpy(dest, dev_name(&phy->spi->dev),
			      ADRV903X_MAX_CLK_NAME);
	else
		*dest = '\0';

	return strncat(dest, name, ADRV903X_MAX_CLK_NAME - len);
}

static unsigned long adrv903x_bb_recalc_rate(struct clk_hw *hw,
					     unsigned long parent_rate)
{
	struct adrv903x_clock *clk_priv = to_clk_priv(hw);

	return clk_priv->rate;
}

static int adrv903x_bb_set_rate(struct clk_hw *hw, unsigned long rate,
				unsigned long parent_rate)
{
	struct adrv903x_clock *clk_priv = to_clk_priv(hw);

	clk_priv->rate = rate;

	return 0;
}

static long adrv903x_bb_round_rate(struct clk_hw *hw, unsigned long rate,
				   unsigned long *prate)
{
	struct adrv903x_clock *clk_priv __maybe_unused = to_clk_priv(hw);

	dev_dbg(&clk_priv->spi->dev, "%s: Rate %lu Hz", __func__, rate);

	return rate;
}

static const struct clk_ops bb_clk_ops = {
	.round_rate = adrv903x_bb_round_rate,
	.set_rate = adrv903x_bb_set_rate,
	.recalc_rate = adrv903x_bb_recalc_rate,
};

static int adrv903x_clk_register(struct adrv903x_rf_phy *phy, const char *name,
				 const char *parent_name,
				 const char *parent_name2, unsigned long flags,
				 u32 source)
{
	struct adrv903x_clock *clk_priv = &phy->clk_priv[source];
	struct clk_init_data init;
	int ret;
	char c_name[ADRV903X_MAX_CLK_NAME + 1],
		p_name[2][ADRV903X_MAX_CLK_NAME + 1];
	const char *_parent_name[2];
	u32 rate = 0;

	/* struct adrv903x_clock assignments */
	clk_priv->source = source;
	clk_priv->hw.init = &init;
	clk_priv->spi = phy->spi;
	clk_priv->phy = phy;

	_parent_name[0] = adrv903x_clk_set_dev_name(phy, p_name[0], parent_name);
	_parent_name[1] = adrv903x_clk_set_dev_name(phy, p_name[1], parent_name2);

	init.name = adrv903x_clk_set_dev_name(phy, c_name, name);
	init.flags = flags;
	init.parent_names = &_parent_name[0];
	init.num_parents = _parent_name[1] ? 2 : _parent_name[0] ? 1 : 0;

	switch (source) {
	case RX_SAMPL_CLK:
		phy->rx_iqRate_kHz = phy->palauDevice->initExtract.rx.rxChannelCfg[0].rxDdc0OutputRate_kHz;
		init.ops = &bb_clk_ops;
		clk_priv->rate = phy->rx_iqRate_kHz;
		break;
	case OBS_SAMPL_CLK:
		phy->orx_iqRate_kHz = phy->palauDevice->initExtract.jesdSetting.framerSetting[1].iqRate_kHz;
		init.ops = &bb_clk_ops;
		clk_priv->rate = phy->orx_iqRate_kHz;
		break;
	case TX_SAMPL_CLK:
		if (adrv903x_TxLinkSamplingRateFind(phy->palauDevice,
						    ADI_ADRV903X_DEFRAMER_0,
						    &rate))
			return -EINVAL;
		init.ops = &bb_clk_ops;
		clk_priv->rate = rate;
		break;
	default:
		return -EINVAL;
	}

	clk_priv->rate *= 1000;

	ret = devm_clk_hw_register(&phy->spi->dev, &clk_priv->hw);
	if (ret)
		return ret;

	phy->clks[source] = clk_priv->hw.clk;

	return 0;
}

static void adrv903x_info(struct adrv903x_rf_phy *phy)
{
	struct spi_device *spi = phy->spi;
	adi_adrv903x_Version_t apiVersion;
	u8 siRevision = 0xbb;

	adi_adrv903x_ApiVersionGet(phy->palauDevice, &apiVersion);
	adi_adrv903x_DeviceRevGet(phy->palauDevice, &siRevision);

	dev_info(&spi->dev, "\n%s Rev %d, API version: %u.%u.%u.%u successfully initialized%s",
		 phy->chip_info->name,
		 phy->palauDevice->devStateInfo.deviceSiRev,
		 apiVersion.majorVer, apiVersion.minorVer,
		 apiVersion.maintenanceVer, apiVersion.buildVer,
		 phy->jdev ? " via jesd204-fsm" : "");
}

struct adrv903x_jesd204_link {
	unsigned int source_id;
	bool is_framer;
};

struct adrv903x_jesd204_priv {
	struct adrv903x_rf_phy *phy;
	struct adrv903x_jesd204_link link[5];
};

static int adrv903x_jesd204_device_init(struct jesd204_dev *jdev,
					enum jesd204_state_op_reason reason)
{
	adi_adrv903x_ErrAction_e recoveryAction = ADI_ADRV903X_ERR_ACT_NONE;
	struct adrv903x_jesd204_priv *priv = jesd204_dev_priv(jdev);
	struct device *dev = jesd204_dev_to_device(jdev);
	struct adrv903x_rf_phy *phy = priv->phy;

	dev_dbg(dev, "%s:%d device init %s\n", __func__, __LINE__, jesd204_state_op_reason_str(reason));

	switch (reason) {
	case JESD204_STATE_OP_REASON_INIT:
		break;
	default:
		return JESD204_STATE_CHANGE_DONE;
	}

	ADI_LIBRARY_MEMSET(&phy->adi_adrv903x_device.devStateInfo, 0,
			   sizeof(phy->adi_adrv903x_device.devStateInfo));

	recoveryAction = adi_adrv903x_HwOpen(phy->palauDevice, &phy->spiSettings);
	if (recoveryAction != ADI_ADRV903X_ERR_ACT_NONE) {
		dev_err(dev, "ERROR adi_adrv903x_HwOpen failed\n");
		return JESD204_STATE_CHANGE_ERROR;
	}

	adi_adrv903x_LogLevelSet(&phy->palauDevice->common,
				 ADI_HAL_LOG_ERR | ADI_HAL_LOG_WARN);

	adi_adrv903x_HwReset(phy->palauDevice);

	recoveryAction = adi_adrv903x_PreMcsInit(phy->palauDevice, &deviceInitStruct,
						 &phy->trxBinaryInfoPtr);
	if (recoveryAction != ADI_ADRV903X_ERR_ACT_NONE) {
		dev_err(dev, "ERROR adi_adrv903x_PreMcsInit failed\n");
		return JESD204_STATE_CHANGE_ERROR;
	}

	recoveryAction = adi_adrv903x_PreMcsInit_NonBroadcast(phy->palauDevice,
							      &deviceInitStruct);
	if (recoveryAction != ADI_ADRV903X_ERR_ACT_NONE) {
		dev_err(dev, "ERROR adi_adrv903x_PreMcsInit_NonBroadcast failed\n");
		return JESD204_STATE_CHANGE_ERROR;
	}

	return JESD204_STATE_CHANGE_DONE;
}

static int adrv903x_jesd204_link_init(struct jesd204_dev *jdev,
				      enum jesd204_state_op_reason reason,
				      struct jesd204_link *lnk)
{
	adi_adrv903x_ErrAction_e recoveryAction = ADI_ADRV903X_ERR_ACT_NONE;
	struct adrv903x_jesd204_priv *priv = jesd204_dev_priv(jdev);
	struct device *dev = jesd204_dev_to_device(jdev);
	struct adrv903x_rf_phy *phy = priv->phy;
	u8 source_id;
	u32 rate;

	dev_dbg(dev, "%s:%d link_num %u reason %s\n", __func__, __LINE__,
		lnk->link_id, jesd204_state_op_reason_str(reason));

	switch (reason) {
	case JESD204_STATE_OP_REASON_INIT:
		break;
	default:
		return JESD204_STATE_CHANGE_DONE;
	}

	switch (lnk->link_id) {
	case DEFRAMER0_LINK_TX:
	case DEFRAMER1_LINK_TX: {
		adi_adrv903x_DeframerCfg_t deframerCfg = { 0 };

		if (lnk->link_id == DEFRAMER0_LINK_TX)
			source_id = ADI_ADRV903X_DEFRAMER_0;
		else
			source_id = ADI_ADRV903X_DEFRAMER_1;

		recoveryAction = adi_adrv903x_DeframerCfgGet(phy->palauDevice, source_id, &deframerCfg);
		if (recoveryAction != ADI_ADRV903X_ERR_ACT_NONE) {
			dev_err(dev, "ERROR adi_adrv903x_DeframerCfgGet failed\n");
			return JESD204_STATE_CHANGE_ERROR;
		}

		priv->link[lnk->link_id].source_id = source_id;
		phy->tx_iqRate_kHz  =
			phy->palauDevice->initExtract.jesdSetting.deframerSetting[source_id - 1].iqRate_kHz;
		rate = phy->palauDevice->initExtract.jesdSetting.deframerSetting[source_id - 1].iqRate_kHz;
		lnk->num_lanes =
			hweight8(phy->palauDevice->initExtract.jesdSetting.deframerSetting[source_id - 1].deserialLaneEnabled);
		lnk->num_converters =
			phy->palauDevice->initExtract.jesdSetting.deframerSetting[source_id - 1].jesdM;
		lnk->bits_per_sample =
			phy->palauDevice->initExtract.jesdSetting.deframerSetting[source_id - 1].jesdNp;

		lnk->octets_per_frame = deframerCfg.jesd204F;
		lnk->frames_per_multiframe = deframerCfg.jesd204K;
		lnk->device_id = deframerCfg.deviceId;
		lnk->bank_id = deframerCfg.bankId;
		lnk->scrambling = deframerCfg.decrambling;
		lnk->converter_resolution = deframerCfg.jesd204Np;
		lnk->ctrl_bits_per_sample = 0; // ToDo - from where
		lnk->jesd_version = deframerCfg.enableJesd204C ? JESD204_VERSION_C :
						    JESD204_VERSION_B;
		lnk->subclass = JESD204_SUBCLASS_1; // ToDo - from where
		lnk->is_transmit = true;
		lnk->jesd_encoder = JESD204_ENCODER_64B66B;
		break;
	}
	case FRAMER0_LINK_RX:
	case FRAMER1_LINK_RX:
	case FRAMER2_LINK_RX: {
		adi_adrv903x_FramerCfg_t framerCfg = { 0 };

		if (lnk->link_id == FRAMER0_LINK_RX)
			source_id = ADI_ADRV903X_FRAMER_0;
		else if (lnk->link_id == FRAMER1_LINK_RX)
			source_id = ADI_ADRV903X_FRAMER_1;
		else
			source_id = ADI_ADRV903X_FRAMER_2;

		recoveryAction = adi_adrv903x_FramerCfgGet(phy->palauDevice, source_id, &framerCfg);
		if (recoveryAction != ADI_ADRV903X_ERR_ACT_NONE) {
			dev_err(dev, "ERROR adi_adrv903x_FramerCfgGet failed\n");
			return JESD204_STATE_CHANGE_ERROR;
		}

		priv->link[lnk->link_id].source_id = source_id;
		priv->link[lnk->link_id].is_framer = true;
		rate = phy->palauDevice->initExtract.jesdSetting.framerSetting[source_id - 1].iqRate_kHz;
		if (lnk->link_id == FRAMER0_LINK_RX)
			phy->rx_iqRate_kHz = rate;
		if (lnk->link_id == FRAMER1_LINK_RX)
			phy->orx_iqRate_kHz = rate;
		lnk->num_lanes =
			hweight8(phy->palauDevice->initExtract.jesdSetting.framerSetting[source_id - 1].serialLaneEnabled);
		lnk->num_converters =
			phy->palauDevice->initExtract.jesdSetting.framerSetting[source_id - 1].jesdM;
		lnk->bits_per_sample =
			phy->palauDevice->initExtract.jesdSetting.framerSetting[source_id - 1].jesdNp;

		lnk->octets_per_frame = framerCfg.jesd204F;
		lnk->frames_per_multiframe = framerCfg.jesd204K;
		lnk->device_id = framerCfg.deviceId;
		lnk->bank_id = framerCfg.bankId;
		lnk->scrambling = framerCfg.scramble;
		lnk->converter_resolution = framerCfg.jesd204Np;
		lnk->ctrl_bits_per_sample = 0;
		lnk->jesd_version = framerCfg.enableJesd204C ? JESD204_VERSION_C :
			    JESD204_VERSION_B;
		lnk->subclass = JESD204_SUBCLASS_1;
		lnk->is_transmit = false;
		lnk->jesd_encoder = JESD204_ENCODER_64B66B;

		break;
	}
	default:
		return -EINVAL;
	}

	lnk->sample_rate = rate * 1000;

	return JESD204_STATE_CHANGE_DONE;
}

static int adrv903x_jesd204_link_pre_setup(struct jesd204_dev *jdev,
					   enum jesd204_state_op_reason reason)
{
	struct adrv903x_jesd204_priv *priv = jesd204_dev_priv(jdev);
	struct device *dev = jesd204_dev_to_device(jdev);
	struct adrv903x_rf_phy *phy = priv->phy;
	u32 deviceClockScaled_kHz = 0;
	long dev_clk;

	dev_dbg(dev, "%s:%d reason %s\n", __func__, __LINE__,
		jesd204_state_op_reason_str(reason));

	switch (reason) {
	case JESD204_STATE_OP_REASON_INIT:
		break;
	default:
		return JESD204_STATE_CHANGE_DONE;
	}

	deviceClockScaled_kHz =
		phy->palauDevice->initExtract.clocks.deviceClockScaled_kHz;

	dev_clk = clk_round_rate(phy->dev_clk,
				 deviceClockScaled_kHz * 1000);

	if (dev_clk > 0 && ((dev_clk / 1000) ==
		deviceClockScaled_kHz)) {
		clk_set_rate(phy->dev_clk, (unsigned long)dev_clk);
	} else {
		dev_err(&phy->spi->dev,
			"Requesting device clock %u failed got %ld",
			deviceClockScaled_kHz * 1000, dev_clk);
		return -EINVAL;
	}

	return JESD204_STATE_CHANGE_DONE;
}

static int adrv903x_jesd204_link_setup(struct jesd204_dev *jdev,
				       enum jesd204_state_op_reason reason)
{
	struct adrv903x_jesd204_priv *priv = jesd204_dev_priv(jdev);
	struct device *dev = jesd204_dev_to_device(jdev);
	struct adrv903x_rf_phy *phy = priv->phy;
	int ret;

	dev_dbg(dev, "%s:%d reason %s\n", __func__, __LINE__,
		jesd204_state_op_reason_str(reason));

	if (reason == JESD204_STATE_OP_REASON_UNINIT) {
		phy->is_initialized = 0;

		adi_adrv903x_Shutdown(phy->palauDevice);
		adi_adrv903x_HwClose(phy->palauDevice);

		memset(&phy->adi_adrv903x_device.devStateInfo, 0,
		       sizeof(phy->adi_adrv903x_device.devStateInfo));

		return JESD204_STATE_CHANGE_DONE;
	}

	ret = adrv903x_api_call(phy, adi_adrv903x_MultichipSyncSet_v2, ADI_ENABLE);
	if (ret)
		return ret;

	return JESD204_STATE_CHANGE_DONE;
}

static int adrv903x_jesd204_setup_stage1(struct jesd204_dev *jdev,
					 enum jesd204_state_op_reason reason)
{
	struct adrv903x_jesd204_priv *priv = jesd204_dev_priv(jdev);
	struct device *dev = jesd204_dev_to_device(jdev);
	struct adrv903x_rf_phy *phy = priv->phy;
	int ret, i;
	u32 mcsStatus;

	dev_dbg(dev, "%s:%d reason %s\n", __func__, __LINE__,
		jesd204_state_op_reason_str(reason));

	if (reason != JESD204_STATE_OP_REASON_INIT)
		return JESD204_STATE_CHANGE_DONE;

	/* This loop will send SysRef pulses up to 255 times unless MCS status achieved before. */
	for (i = 0; i < 255; i++) {
		ret = adrv903x_api_call(phy, adi_adrv903x_MultichipSyncStatusGet,
					&mcsStatus);
		if (ret)
			return ret;

		if ((mcsStatus & 0x01) == 0x01)
			break;

		jesd204_sysref_async_force(phy->jdev);
	}

	if (mcsStatus != 0x01) {
		dev_err(&phy->spi->dev,
			"%s:%d Unexpected MCS sync status (0x%X)",
			__func__, __LINE__, mcsStatus);

		return adrv903x_dev_err(phy);
	}

	return JESD204_STATE_CHANGE_DONE;
}

static int adrv903x_jesd204_setup_stage2(struct jesd204_dev *jdev,
					 enum jesd204_state_op_reason reason)
{
	struct adrv903x_jesd204_priv *priv = jesd204_dev_priv(jdev);
	struct device *dev = jesd204_dev_to_device(jdev);
	struct adrv903x_rf_phy *phy = priv->phy;
	int ret;

	dev_dbg(dev, "%s:%d reason %s\n", __func__, __LINE__,
		jesd204_state_op_reason_str(reason));

	if (reason != JESD204_STATE_OP_REASON_INIT)
		return JESD204_STATE_CHANGE_DONE;

	/* MCS end sequence*/
	ret = adrv903x_api_call(phy, adi_adrv903x_MultichipSyncSet_v2, ADI_DISABLE);
	if (ret)
		return ret;

	/* Post MCS */
	ret = adrv903x_api_call(phy, adi_adrv903x_PostMcsInit,
				&utilityInit);
	if (ret)
		return ret;

	ret = adrv903x_api_call(phy, adi_adrv903x_SerializerReset);
	if (ret)
		return ret;

	return JESD204_STATE_CHANGE_DONE;
}

static int adrv903x_jesd204_clks_enable(struct jesd204_dev *jdev,
					enum jesd204_state_op_reason reason,
					struct jesd204_link *lnk)
{
	struct adrv903x_jesd204_priv *priv = jesd204_dev_priv(jdev);
	struct device *dev = jesd204_dev_to_device(jdev);
	struct adrv903x_rf_phy *phy = priv->phy;
	int ret;

	dev_err(dev, "%s:%d link_num %u reason %s\n", __func__, __LINE__,
		lnk->link_id, jesd204_state_op_reason_str(reason));

	if (reason != JESD204_STATE_OP_REASON_INIT)
		return JESD204_STATE_CHANGE_DONE;

	if (!lnk->num_converters)
		return JESD204_STATE_CHANGE_DONE;

	if (priv->link[lnk->link_id].is_framer) {
		if (phy->palauDevice->devStateInfo.linkSharingEnabled == 1) {
			ret = adrv903x_api_call(phy, adi_adrv903x_FramerSysrefCtrlSet,
						ADI_ADRV903X_FRAMER_1,
						ADI_DISABLE);
			if (ret)
				return ret;

			ret = adrv903x_api_call(phy, adi_adrv903x_FramerLinkStateSet,
						ADI_ADRV903X_FRAMER_1,
						ADI_DISABLE);
			if (ret)
				return ret;

			ret = adrv903x_api_call(phy, adi_adrv903x_FramerLinkStateSet,
						ADI_ADRV903X_FRAMER_1,
						ADI_ENABLE);
			if (ret)
				return ret;

			dev_dbg(&phy->spi->dev,
				"%s:%d Link %d Framer enabled", __func__, __LINE__,
				ADI_ADRV903X_FRAMER_1);

			/*************************************************/
			/***** Enable SYSREF to Koror JESD204B Framer ****/
			/*************************************************/
			/*** < User: Make sure SYSREF is stopped/disabled > ***/
			ret = adrv903x_api_call(phy, adi_adrv903x_FramerSysrefCtrlSet,
						ADI_ADRV903X_FRAMER_1,
						ADI_ENABLE);
			if (ret)
				return ret;

			jesd204_sysref_async_force(phy->jdev);

			ret = adrv903x_api_call(phy, adi_adrv903x_FramerLinkStateSet,
						ADI_ADRV903X_FRAMER_1,
						ADI_DISABLE);
			if (ret)
				return ret;

			ret = adrv903x_api_call(phy, adi_adrv903x_FramerSysrefCtrlSet,
						ADI_ADRV903X_FRAMER_1,
						ADI_DISABLE);
			if (ret)
				return ret;
		}

		ret = adrv903x_api_call(phy, adi_adrv903x_FramerSysrefCtrlSet,
					priv->link[lnk->link_id].source_id,
					ADI_ENABLE);
		if (ret)
			return ret;

		ret = adrv903x_api_call(phy, adi_adrv903x_FramerLinkStateSet,
					priv->link[lnk->link_id].source_id,
					ADI_DISABLE);
		if (ret)
			return ret;

		ret = adrv903x_api_call(phy, adi_adrv903x_FramerLinkStateSet,
					priv->link[lnk->link_id].source_id,
					ADI_ENABLE);
		if (ret)
			return ret;

		dev_dbg(&phy->spi->dev,
			"%s:%d Link %d Framer enabled", __func__, __LINE__,
			priv->link[lnk->link_id].source_id);

		ret = adrv903x_api_call(phy, adi_adrv903x_FramerSysrefCtrlSet,
					priv->link[lnk->link_id].source_id,
					ADI_DISABLE);
		if (ret)
			return ret;

	} else {
		ret = adrv903x_api_call(phy, adi_adrv903x_DeframerSysrefCtrlSet,
					(uint8_t)ADI_ADRV903X_ALL_DEFRAMER,
					ADI_DISABLE);
		if (ret)
			return ret;

		ret = adrv903x_api_call(phy, adi_adrv903x_DeframerLinkStateSet,
					(uint8_t)ADI_ADRV903X_ALL_DEFRAMER,
					ADI_DISABLE);
		if (ret)
			return ret;
	}

	return JESD204_STATE_CHANGE_DONE;
}

static int adrv903x_jesd204_link_enable(struct jesd204_dev *jdev,
					enum jesd204_state_op_reason reason,
					struct jesd204_link *lnk)
{
	struct adrv903x_jesd204_priv *priv = jesd204_dev_priv(jdev);
	struct device *dev = jesd204_dev_to_device(jdev);
	struct adrv903x_rf_phy *phy = priv->phy;
	int ret;

	dev_dbg(dev, "%s:%d link_num %u reason %s\n", __func__, __LINE__,
		lnk->link_id, jesd204_state_op_reason_str(reason));

	if (reason != JESD204_STATE_OP_REASON_INIT)
		return JESD204_STATE_CHANGE_DONE;

	if (!lnk->num_converters)
		return JESD204_STATE_CHANGE_DONE;

	if (!priv->link[lnk->link_id].is_framer) { /* DEFRAMER */
		unsigned long lane_rate_khz = 0;

		ret = adrv903x_api_call(phy, adi_adrv903x_DeframerLinkStateSet,
					priv->link[lnk->link_id].source_id,
					ADI_ENABLE);
		if (ret)
			return ret;

		jesd204_link_get_rate_khz(lnk, &lane_rate_khz);

		/* SERDES cal only needed in quarter rate mode (lane rate >= 16 Gbps) */
		if (lane_rate_khz >= 16000000UL) {
			adi_adrv903x_InitCals_t serdesCal = {
				.calMask = ADI_ADRV903X_IC_SERDES,
				.orxChannelMask = 0x00U,
				.rxChannelMask = 0xFFU,
				.txChannelMask = 0x00U,
				.warmBoot = 0,
			};

			ret = adrv903x_api_call(phy, adi_adrv903x_InitCalsRun,
						&serdesCal);
			if (ret)
				return ret;

			ret = adrv903x_api_call(phy, adi_adrv903x_InitCalsWait,
						60000);
			if (ret) {
				dev_err(&phy->spi->dev,
					"Error: InitCalsWait SERDES\n");
				return ret;
			}
		} else {
			dev_dbg(&phy->spi->dev,
				"SERDES cal skipped (lane rate %lu kHz < 16 Gbps)\n",
				lane_rate_khz);
		}

		/***********************************************************/
		/**** Enable SYSREF to Koror JESD204B/JESD204C Deframer ****/
		/***********************************************************/
		ret = adrv903x_api_call(phy, adi_adrv903x_DeframerSysrefCtrlSet,
					priv->link[lnk->link_id].source_id,
					ADI_DISABLE);
		if (ret)
			return ret;

		ret = adrv903x_api_call(phy, adi_adrv903x_DeframerLinkStateSet,
					priv->link[lnk->link_id].source_id,
					ADI_ENABLE);
		if (ret)
			return ret;

		ret = adrv903x_api_call(phy, adi_adrv903x_DeframerSysrefCtrlSet,
					priv->link[lnk->link_id].source_id,
					ADI_ENABLE);
		if (ret)
			return ret;
	}

	return JESD204_STATE_CHANGE_DONE;
}

static int adrv903x_jesd204_link_running(struct jesd204_dev *jdev,
					 enum jesd204_state_op_reason reason,
					 struct jesd204_link *lnk)
{
	struct adrv903x_jesd204_priv *priv = jesd204_dev_priv(jdev);
	struct device *dev = jesd204_dev_to_device(jdev);
	struct adrv903x_rf_phy *phy = priv->phy;
	int ret;

	adi_adrv903x_DeframerStatus_v2_t deframerStatus;
	adi_adrv903x_FramerStatus_t framerStatus;
	u8 deframerLinkCondition = 0;

	dev_dbg(dev, "%s:%d link_num %u reason %s\n", __func__, __LINE__,
		lnk->link_id, jesd204_state_op_reason_str(reason));

	if (reason != JESD204_STATE_OP_REASON_INIT)
		return JESD204_STATE_CHANGE_DONE;

	if (!lnk->num_converters)
		return JESD204_STATE_CHANGE_DONE;

	if (priv->link[lnk->link_id].is_framer) {
		ret = adrv903x_api_call(phy, adi_adrv903x_FramerStatusGet,
					priv->link[lnk->link_id].source_id,
					&framerStatus);
		if (ret)
			return ret;

		if (framerStatus.status != 0x82)
			dev_warn(&phy->spi->dev,
				 "Link%u framerStatus 0x%X",
				 lnk->link_id, framerStatus.status);
	} else {
		ret = adrv903x_api_call(phy, adi_adrv903x_DeframerStatusGet_v2,
					priv->link[lnk->link_id].source_id,
					&deframerStatus);
		if (ret)
			return ret;

		ret  = adrv903x_api_call(phy, adi_adrv903x_DfrmLinkConditionGet,
					 priv->link[lnk->link_id].source_id,
					 &deframerLinkCondition);
		if (ret)
			return ret;

		for (int i = 0; i < lnk->num_lanes; i++) {
			dev_warn(&phy->spi->dev,
				 "Link%u deframerStatus lane %d 0x%X",
				 lnk->link_id, i, deframerStatus.laneStatus[i]);
		}
	}

	return JESD204_STATE_CHANGE_DONE;
}

/* Helper function to convert between tracking cals to init cals
 *
 * Returns init cal.
 */
static ADI_API adi_adrv903x_InitCalibrations_e drv_cals_TrackingCalConvert(const adi_adrv903x_TrackingCalibrationMask_e trackingCal)
{
	adi_adrv903x_InitCalibrations_e initCal = (adi_adrv903x_InitCalibrations_e) 0U;

	switch (trackingCal) {
	case ADI_ADRV903X_TC_TX_LOL_MASK:
		initCal = ADI_ADRV903X_IC_TXLOL;
		break;
	case ADI_ADRV903X_TC_TX_QEC_MASK:
		initCal = ADI_ADRV903X_IC_TXQEC;
		break;
	case ADI_ADRV903X_TC_TX_SERDES_MASK:
		initCal = ADI_ADRV903X_IC_SERDES;
		break;
	case ADI_ADRV903X_TC_RX_ADC_MASK:
		initCal = ADI_ADRV903X_IC_ADC_RX;
		break;
	case ADI_ADRV903X_TC_TX_LB_ADC_MASK:
		initCal = ADI_ADRV903X_IC_ADC_TXLB;
		break;
	case ADI_ADRV903X_TC_ORX_ADC_MASK:
		initCal = ADI_ADRV903X_IC_ADC_ORX;
		break;
	case ADI_ADRV903X_TC_RX_QEC_MASK:
		fallthrough;
	default:
		initCal = (adi_adrv903x_InitCalibrations_e)0U;
		break;
	}

	return initCal;
}

static int adrv903x_jesd204_post_running_stage(struct jesd204_dev *jdev,
					       enum jesd204_state_op_reason reason)
{
	adi_adrv903x_TrackingCalibrationMask_e trackingCal = (adi_adrv903x_TrackingCalibrationMask_e)0U;
	adi_adrv903x_InitCalibrations_e currentInitCalMask = (adi_adrv903x_InitCalibrations_e)0U;
	struct adrv903x_jesd204_priv *priv = jesd204_dev_priv(jdev);
	static adi_adrv903x_InitCalStatus_t initCalStatus;
	struct device *dev = jesd204_dev_to_device(jdev);
	u32 tx_mask = 0, rx_mask = 0, orx_mask = 0;
	const u32 ALL_CHANNELS_MASK = 0xFFU;
	struct adrv903x_rf_phy *phy = priv->phy;
	adi_adrv903x_TxAtten_t txAttenuation[1];
	const u32 NUM_TRACKING_CALS = 7U;
	u32 init_chans = 0;
	u8 i, j;
	int ret;

	const u32 trackingCalMask = (u32)(ADI_ADRV903X_TC_RX_ADC_MASK   |
					ADI_ADRV903X_TC_ORX_ADC_MASK    |
					ADI_ADRV903X_TC_TX_LB_ADC_MASK  |
					ADI_ADRV903X_TC_TX_SERDES_MASK);

	dev_dbg(dev, "%s:%d reason %s\n", __func__, __LINE__,
		jesd204_state_op_reason_str(reason));

	if (reason != JESD204_STATE_OP_REASON_INIT) {
		phy->is_initialized = 0;
		return JESD204_STATE_CHANGE_DONE;
	}

	clk_set_rate(phy->clks[RX_SAMPL_CLK], phy->rx_iqRate_kHz * 1000);
	clk_set_rate(phy->clks[OBS_SAMPL_CLK], phy->orx_iqRate_kHz * 1000);
	clk_set_rate(phy->clks[TX_SAMPL_CLK], phy->tx_iqRate_kHz * 1000);

	init_chans = phy->palauDevice->devStateInfo.initializedChannels;

	for (i = 0; i < ADI_ADRV903X_MAX_TXCHANNELS; i++) {
		if (init_chans & (1 << (i + ADI_ADRV903X_TX_INITIALIZED_CH_OFFSET)))
			tx_mask |= (ADI_ADRV903X_TX0 << i);
	}

	for (i = 0; i < ADI_ADRV903X_MAX_RX_ONLY; i++) {
		if (init_chans & (1 << (i)))
			rx_mask |= (ADI_ADRV903X_RX0 << i);
	}

	for (i = 0; i < ADI_ADRV903X_MAX_ORX_ONLY; i++) {
		if (init_chans & (1 << (i + ADI_ADRV903X_MAX_TXCHANNELS)))
			orx_mask |= (ADI_ADRV903X_ORX0 << i);
	}

	dev_info(dev, "Initialized RF channels: 0x%x (TX: 0x%x, RX: 0x%x, ORX: 0x%x)\n",
		 init_chans, tx_mask, rx_mask, orx_mask);

	ret = adrv903x_api_call(phy, adi_adrv903x_RxTxEnableSet, orx_mask, orx_mask,
				rx_mask, rx_mask, tx_mask, tx_mask);
	if (ret)
		return ret;

	ret = adrv903x_api_call(phy, adi_adrv903x_RxTxEnableSet, orx_mask, 0x00,
				rx_mask, 0x00, tx_mask, 0x00);
	if (ret)
		return ret;

	ret = adrv903x_api_call(phy, adi_adrv903x_RxTxEnableSet, orx_mask, orx_mask,
				rx_mask, rx_mask, tx_mask, tx_mask);
	if (ret)
		return ret;

	txAttenuation[0].txChannelMask = tx_mask;
	txAttenuation[0].txAttenuation_mdB = 6000;
	ret = adrv903x_api_call(phy, adi_adrv903x_TxAttenSet, txAttenuation, 1);
	if (ret)
		return ret;

	memset(&initCalStatus, 0, sizeof(adi_adrv903x_InitCalStatus_t));

	ret = adrv903x_api_call(phy, adi_adrv903x_InitCalsDetailedStatusGet, &initCalStatus);
	if (ret)
		return ret;

	for (i = 0U; i < NUM_TRACKING_CALS; ++i) {
		trackingCal = (adi_adrv903x_TrackingCalibrationMask_e)(1U << i);

		if (((uint32_t)trackingCal & trackingCalMask) == 0U) {
			/* Tracking Cal not configured to run */
			continue;
		}

		/* Check if the Current Tracking Cal was initially run */
		currentInitCalMask = drv_cals_TrackingCalConvert(trackingCal);

		for (j = 0U; j < ADI_ADRV903X_MAX_CHANNELS; ++j) {
			if ((initCalStatus.calsSincePowerUp[j] & currentInitCalMask) == 0U) {
				/* Tracking Cal was already run */
				continue;
			}
		}

		ret = adrv903x_api_call(phy, adi_adrv903x_TrackingCalsEnableSet,
					trackingCal,
					ALL_CHANNELS_MASK,
					ADI_ADRV903X_TRACKING_CAL_ENABLE);
		if (ret)
			return ret;
	}

	/* Reference for classifying the next LO change */
	for (i = 0; i < ARRAY_SIZE(phy->lo_freq_hz); i++) {
		adi_adrv903x_LoConfigReadback_t lo_readback = {
			.loName = ADI_ADRV903X_LO0 + i,
		};

		ret = adrv903x_api_call(phy, adi_adrv903x_LoFrequencyGet,
					&lo_readback);
		if (!ret)
			phy->lo_freq_hz[i] = lo_readback.loFrequency_Hz;
	}

	phy->is_initialized = 1;
	adrv903x_info(phy);

	return JESD204_STATE_CHANGE_DONE;
}

static const struct jesd204_dev_data jesd204_adrv903x_init = {
	.state_ops = {
		[JESD204_OP_DEVICE_INIT] = {
			.per_device = adrv903x_jesd204_device_init,
			.mode = JESD204_STATE_OP_MODE_PER_DEVICE,
		},
		[JESD204_OP_LINK_INIT] = {
			.per_link = adrv903x_jesd204_link_init,
		},
		[JESD204_OP_LINK_PRE_SETUP] = {
			.per_device = adrv903x_jesd204_link_pre_setup,
			.mode = JESD204_STATE_OP_MODE_PER_DEVICE,
		},
		[JESD204_OP_LINK_SETUP] = {
			.per_device = adrv903x_jesd204_link_setup,
			.mode = JESD204_STATE_OP_MODE_PER_DEVICE,
			.post_state_sysref = true,
		},
		[JESD204_OP_OPT_SETUP_STAGE1] = {
			.per_device = adrv903x_jesd204_setup_stage1,
			.mode = JESD204_STATE_OP_MODE_PER_DEVICE,
			.post_state_sysref = true,
		},
		[JESD204_OP_OPT_SETUP_STAGE2] = {
			.per_device = adrv903x_jesd204_setup_stage2,
			.mode = JESD204_STATE_OP_MODE_PER_DEVICE,
			.post_state_sysref = true,
		},
		[JESD204_OP_CLOCKS_ENABLE] = {
			.per_link = adrv903x_jesd204_clks_enable,
		},
		[JESD204_OP_LINK_ENABLE] = {
			.per_link = adrv903x_jesd204_link_enable,
			.post_state_sysref = true,
		},
		[JESD204_OP_LINK_RUNNING] = {
			.per_link = adrv903x_jesd204_link_running,
		},
		[JESD204_OP_OPT_POST_RUNNING_STAGE] = {
			.per_device = adrv903x_jesd204_post_running_stage,
			.mode = JESD204_STATE_OP_MODE_PER_DEVICE,
		},
	},

	.max_num_links = 10,
	.sizeof_priv = sizeof(struct adrv903x_jesd204_priv),
};

static int adrv903x_probe(struct spi_device *spi)
{
	adi_adrv903x_ExtractInitDataOutput_e checkExtractInitData =
		ADI_ADRV903X_EXTRACT_INIT_DATA_NOT_POPULATED;
	adi_common_ErrData_t *errData = NULL;
	struct adrv903x_jesd204_priv *priv;
	adi_adrv903x_Version_t apiVersion;
	struct adrv903x_rf_phy *phy;
	struct iio_dev *indio_dev;
	struct jesd204_dev *jdev;
	struct clk *clk = NULL;
	const char *name;
	int ret, i;

	const struct adrv903x_chip_info *chip_info = device_get_match_data(&spi->dev);

	if (!chip_info)
		return -ENODEV;

	jdev = devm_jesd204_dev_register(&spi->dev, &jesd204_adrv903x_init);
	if (IS_ERR(jdev))
		return PTR_ERR(jdev);

	clk = devm_clk_get_enabled(&spi->dev, "dev_clk");
	if (IS_ERR(clk))
		return PTR_ERR(clk);

	indio_dev = devm_iio_device_alloc(&spi->dev, sizeof(*phy));
	if (!indio_dev)
		return -ENOMEM;

	phy = iio_priv(indio_dev);
	phy->indio_dev = indio_dev;
	phy->spi = spi;
	phy->chip_info = chip_info;
	phy->dev_clk = clk;
	phy->jdev = jdev;
	ret = devm_mutex_init(&spi->dev, &phy->lock);
	if (ret)
		return ret;

	priv = jesd204_dev_priv(jdev);
	priv->phy = phy;

	phy->palauDevice = &phy->adi_adrv903x_device;
	phy->linux_hal.spi = spi;
	phy->linux_hal.logCfg.logMask = ADI_HAL_LOG_ERR | ADI_HAL_LOG_WARN;
	phy->palauDevice->common.devHalInfo = &phy->linux_hal;
	phy->palauDevice->common.type = "RF";

	if (!device_property_read_string(&spi->dev, "adi,device-config-name", &name)) {
		ret = strscpy(phy->trxBinaryInfoPtr.cpuProfile.filePath, name,
			      sizeof(phy->trxBinaryInfoPtr.cpuProfile.filePath));
		if (ret < 0)
			return dev_err_probe(&spi->dev, ret, "device-config-name too long\n");
	} else {
		return dev_err_probe(&spi->dev, -EINVAL,
				     "error missing property: adi,device-config-name\n");
	}

	if (!device_property_read_string(&spi->dev, "adi,arm-firmware-name", &name)) {
		ret = strscpy(phy->trxBinaryInfoPtr.cpu.filePath, name,
			      sizeof(phy->trxBinaryInfoPtr.cpu.filePath));
		if (ret < 0)
			return dev_err_probe(&spi->dev, ret, "arm-firmware-name too long\n");
	} else {
		return dev_err_probe(&spi->dev, -EINVAL,
				     "error missing property: adi,arm-firmware-name\n");
	}

	if (!device_property_read_string(&spi->dev, "adi,stream-firmware-name", &name)) {
		ret = strscpy(phy->trxBinaryInfoPtr.stream.filePath, name,
			      sizeof(phy->trxBinaryInfoPtr.stream.filePath));
		if (ret < 0)
			return dev_err_probe(&spi->dev, ret, "stream-firmware-name too long\n");
	} else {
		return dev_err_probe(&spi->dev, -EINVAL,
				     "error missing property: adi,stream-firmware-name\n");
	}

	{
		const char *names[ADI_ADRV903X_RX_GAIN_TABLE_ARR_MAX];
		u32 masks[ADI_ADRV903X_RX_GAIN_TABLE_ARR_MAX];
		int n;

		n = device_property_read_string_array(&spi->dev, "adi,rx-gaintable-names",
						      names, ARRAY_SIZE(names));
		if (n > 0 && !device_property_read_u32_array(&spi->dev,
							     "adi,rx-gaintable-channel-masks",
							     masks, n)) {
			for (i = 0; i < n; i++) {
				ret = strscpy(phy->trxBinaryInfoPtr.rxGainTable[i].filePath,
					      names[i],
					      sizeof(phy->trxBinaryInfoPtr.rxGainTable[i].filePath));
				if (ret < 0)
					return dev_err_probe(&spi->dev, ret,
							     "rx-gaintable-name[%d] too long\n", i);
				phy->trxBinaryInfoPtr.rxGainTable[i].channelMask = masks[i];
			}
		}
	}

	if (adi_adrv903x_hal_PlatformSetup(ADI_LINUX) != ADI_HAL_ERR_OK)
		return dev_err_probe(&spi->dev, -EINVAL,
				     "error HAL function(s) not implemented.\n");

	phy->linux_hal.reset_gpio = devm_gpiod_get_optional(&spi->dev, "reset", GPIOD_OUT_LOW);

	phy->spiSettings.msbFirst = 1;
	phy->spiOptions.allowSpiStreaming = 0;
	phy->spiOptions.allowAhbAutoIncrement = 1;
	phy->spiOptions.allowAhbSpiFifoMode = 0;
	phy->spiSettings.fourWireMode = 1;
	phy->spiSettings.cmosPadDrvStrength = ADI_ADRV903X_CMOSPAD_DRV_STRONG;
	phy->linux_hal.spiCfg.interfaceEnabled = 1;

	adi_adrv903x_LogLevelSet(&phy->palauDevice->common, ADI_HAL_LOG_ALL);

	/* Register errData to use for API calls */
	errData = ADI_CREATE_ERROR_MEMORY();
	if (!errData)
		return -ENOMEM;

	ret = adrv903x_TlsSet(HAL_TLS_ERR, errData);
	if (ret != ADI_HAL_ERR_OK) {
		(void)ADI_DESTROY_ERROR_MEMORY(errData);
		return -EINVAL;
	}

	phy->palauDevice->common.deviceInfo.id = phy->chip_info->device_id;
	phy->palauDevice->common.deviceInfo.name = phy->chip_info->name;
	phy->palauDevice->common.deviceInfo.type = 0x00;

	ret = adrv903x_api_call(phy, adi_adrv903x_HwOpen, &phy->spiSettings);
	if (ret)
		return ret;

	ret = adrv903x_api_call(phy, adi_adrv903x_SpiVerify);
	if (ret)
		return ret;

	ret = adrv903x_api_call(phy, adi_adrv903x_ApiVersionGet, &apiVersion);
	if (ret)
		return ret;

	dev_info(&spi->dev,
		 "%s Rev %d, API version: %u.%u.%u.%u found",
		 spi_get_device_id(spi)->name,
		 phy->palauDevice->devStateInfo.deviceSiRev,
		 apiVersion.majorVer, apiVersion.minorVer,
		 apiVersion.maintenanceVer, apiVersion.buildVer);

	if (apiVersion.majorVer > 1U) {
		ret = adi_adrv903x_InitDataExtract(phy->palauDevice,
						   &phy->trxBinaryInfoPtr.cpuProfile,
						   &initStructApiVersion,
						   &initStructArmVersion,
						   &initStructStreamVersion,
						   &deviceInitStruct,
						   &utilityInit,
						   &checkExtractInitData);

		switch (checkExtractInitData) {
		case ADI_ADRV903X_EXTRACT_INIT_DATA_LEGACY_PROFILE_BIN:
			dev_info(&spi->dev, "\tUsing the Default Init and PostMcsInit Structures\n");
			break;
		case ADI_ADRV903X_EXTRACT_INIT_DATA_POPULATED:
			dev_info(&spi->dev, "\tUsing the Profile Init and PostMcsInit Structures\n");
			break;
		case ADI_ADRV903X_EXTRACT_INIT_DATA_NOT_POPULATED:
			fallthrough;
		default:
			ADI_APP_ERROR_REPORT(ADI_COMMON_ERRCODE_INVALID_PARAM,
					     ret,
					     &deviceInitStruct,
					     "PreMcsInit and/or PostMcsInit Data Structures Not Populated");
			return -EINVAL;
		}
	}

	/* Copy the data structure that holds Utility Init structures to the device */
	memcpy(&phy->adrv903xPostMcsInitInst, &utilityInit, sizeof(adi_adrv903x_PostMcsInit_t));

	/* Extract Info from CPU Profile Binary */
	/* Required for Link init */
	ret = adi_adrv903x_DeviceInfoExtract(phy->palauDevice,
					     &phy->trxBinaryInfoPtr.cpuProfile);
	if (ret != ADI_ADRV903X_ERR_ACT_NONE) {
		ADI_API_ERROR_REPORT(&phy->palauDevice->common, ret,
				     "Issue during CPU Profile Binary Image Extract");
		return -EINVAL;
	}

	ret = adrv903x_tx_dac_rate_get(phy);
	if (ret)
		return dev_err_probe(&spi->dev, ret,
				     "failed to read the Tx DAC rate from the profile\n");

	phy->clk_data = devm_kzalloc(&spi->dev,
				     struct_size(phy->clk_data, hws, NUM_ADRV903X_CLKS),
				     GFP_KERNEL);
	if (!phy->clk_data)
		return -ENOMEM;

	phy->clk_data->num = NUM_ADRV903X_CLKS;

	ret = adrv903x_clk_register(phy, "-rx_sampl_clk", __clk_get_name(phy->dev_clk), NULL,
				    CLK_GET_RATE_NOCACHE | CLK_IGNORE_UNUSED,
				    RX_SAMPL_CLK);
	if (ret)
		return ret;

	phy->clk_data->hws[RX_SAMPL_CLK] = &phy->clk_priv[RX_SAMPL_CLK].hw;

	ret = adrv903x_clk_register(phy, "-obs_sampl_clk", __clk_get_name(phy->dev_clk), NULL,
				    CLK_GET_RATE_NOCACHE | CLK_IGNORE_UNUSED,
				    OBS_SAMPL_CLK);
	if (ret)
		return ret;

	phy->clk_data->hws[OBS_SAMPL_CLK] = &phy->clk_priv[OBS_SAMPL_CLK].hw;

	ret = adrv903x_clk_register(phy, "-tx_sampl_clk", __clk_get_name(phy->dev_clk), NULL,
				    CLK_GET_RATE_NOCACHE | CLK_IGNORE_UNUSED,
				    TX_SAMPL_CLK);
	if (ret)
		return ret;

	phy->clk_data->hws[TX_SAMPL_CLK] = &phy->clk_priv[TX_SAMPL_CLK].hw;

	ret = devm_of_clk_add_hw_provider(&spi->dev, of_clk_hw_onecell_get, phy->clk_data);
	if (ret)
		return ret;

	indio_dev->name = "adrv903x-phy";
	indio_dev->modes = INDIO_DIRECT_MODE;

	indio_dev->info = &adrv903x_phy_info;
	indio_dev->channels = chip_info->channels;
	indio_dev->num_channels = chip_info->num_channels;

	ret = devm_iio_device_register(&spi->dev, indio_dev);
	if (ret < 0)
		return ret;

	ret = adrv903x_register_axi_converter(phy);
	if (ret < 0)
		return ret;

	adrv903x_register_debugfs(indio_dev);
	adrv903x_agc_debugfs_register(indio_dev);

	ret = adrv903x_ramc_probe(phy);
	if (ret < 0)
		return ret;

	return devm_jesd204_fsm_start(&spi->dev, phy->jdev, JESD204_LINKS_ALL);
}

static const struct adrv903x_chip_info adrv9032_chip_info = {
	.name = "adrv9032",
	.channels = adrv903x_phy_chan,
	.num_channels = ARRAY_SIZE(adrv903x_phy_chan),
	.device_id = 0x01,
	.is_adrv9032r = false,
};

static const struct adrv903x_chip_info adrv9032r_chip_info = {
	.name = "adrv9032r",
	.channels = adrv903x_phy_chan_2t2r,
	.num_channels = ARRAY_SIZE(adrv903x_phy_chan_2t2r),
	.device_id = 0x02,
	.is_adrv9032r = true,
};

static const struct spi_device_id adrv903x_id[] = {
	{ "adrv9032", (kernel_ulong_t)&adrv9032_chip_info },
	{ "adrv9032r", (kernel_ulong_t)&adrv9032r_chip_info },
	{ }
};
MODULE_DEVICE_TABLE(spi, adrv903x_id);

static const struct of_device_id adrv903x_of_match[] = {
	{ .compatible = "adi,adrv9032", .data = &adrv9032_chip_info },
	{ .compatible = "adi,adrv9032r", .data = &adrv9032r_chip_info },
	{ }
};
MODULE_DEVICE_TABLE(of, adrv903x_of_match);

static struct spi_driver adrv903x_driver = {
	.driver = {
		.name = "adrv903x",
		.of_match_table = adrv903x_of_match,
	},
	.probe = adrv903x_probe,
	.id_table = adrv903x_id,
};
module_spi_driver(adrv903x_driver);

MODULE_AUTHOR("George Mois <george.mois@analog.com>");
MODULE_AUTHOR("Stefan Popa <stefan.popa@analog.com>");
MODULE_DESCRIPTION("Analog Devices ADRV903X TRX");
MODULE_LICENSE("GPL");
