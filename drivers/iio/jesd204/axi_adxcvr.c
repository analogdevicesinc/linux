// SPDX-License-Identifier: GPL-2.0
/*
 * ADI AXI-ADXCVR Module
 *
 * Copyright 2016-2026 Analog Devices Inc.
 *
 * https://wiki.analog.com/resources/fpga/docs/axi_adxcvr
 */

#include <asm/io.h>
#include <linux/module.h>
#include <linux/delay.h>
#include <linux/of_device.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/platform_device.h>
#include <dt-bindings/jesd204/adxcvr.h>

#include "axi_adxcvr.h"
#include "xilinx_transceiver.h"
#include "axi_adxcvr_eyescan.h"

static const char *const adxcvr_sys_clock_sel_names[] = {
	"CPLL", "UNDEF", "QPLL1", "QPLL"
};

static struct adxcvr_state *xcvr_to_adxcvr(struct xilinx_xcvr *xcvr)
{
	return container_of(xcvr, struct adxcvr_state, xcvr);
}

static inline unsigned int adxcvr_read(struct adxcvr_state *st,
				       unsigned int reg)
{
	dev_vdbg(st->dev, "%s: reg 0x%X val 0x%X\n", __func__,
			 reg, ioread32(st->regs + reg));

	return ioread32(st->regs + reg);
}

static inline void adxcvr_write(struct adxcvr_state *st,
				unsigned int reg,
				unsigned int val)
{
	dev_vdbg(st->dev, "%s: reg 0x%X val 0x%X\n", __func__,
			 reg, val);

	iowrite32(val, st->regs + reg);
}

static void adxcvr_bit_toggle_high(struct adxcvr_state *st,
	unsigned int reg, unsigned int bit_mask)
{
	unsigned int val;

	val = adxcvr_read(st, reg);
	adxcvr_write(st, reg, val | bit_mask);
	val &= ~bit_mask;
	adxcvr_write(st, reg, val);
}

static int adxcvr_drp_wait_idle(struct adxcvr_state *st, unsigned int drp_addr)
{
	unsigned int val;
	int timeout = 20;

	do {
		val = adxcvr_read(st, ADXCVR_REG_DRP_STATUS(drp_addr));
		if (!(val & ADXCVR_DRP_STATUS_BUSY))
			return ADXCVR_DRP_STATUS_RDATA(val);

		mdelay(1);
	} while (timeout--);

	dev_err(st->dev, "%s: Timeout!", __func__);

	return -ETIMEDOUT;
}

static int adxcvr_drp_read(struct xilinx_xcvr *xcvr,
			   unsigned int drp_port,
			   unsigned int reg)
{
	struct adxcvr_state *st = xcvr_to_adxcvr(xcvr);
	unsigned int drp_addr, drp_sel;
	int ret;

	if (drp_port < ADXCVR_DRP_PORT_CHANNEL(0))
		drp_addr = ADXCVR_DRP_PORT_ADDR_COMMON;
	else
		drp_addr = ADXCVR_DRP_PORT_ADDR_CHANNEL;

	drp_sel = drp_port & 0xFF;

	adxcvr_write(st, ADXCVR_REG_DRP_SEL(drp_addr), drp_sel);
	adxcvr_write(st, ADXCVR_REG_DRP_CTRL(drp_addr),
		     ADXCVR_DRP_CTRL_ADDR(reg));

	ret = adxcvr_drp_wait_idle(st, drp_addr);
	if (ret < 0)
		return ret;

	return ret & 0xffff;
}

static int adxcvr_drp_write(struct xilinx_xcvr *xcvr,
			    unsigned int drp_port,
			    unsigned int reg,
			    unsigned int val)
{
	struct adxcvr_state *st = xcvr_to_adxcvr(xcvr);
	unsigned int drp_addr, drp_sel;
	int ret;

	if (drp_port < ADXCVR_DRP_PORT_CHANNEL(0))
		drp_addr = ADXCVR_DRP_PORT_ADDR_COMMON;
	else
		drp_addr = ADXCVR_DRP_PORT_ADDR_CHANNEL;

	drp_sel = drp_port & 0xFF;

	adxcvr_write(st, ADXCVR_REG_DRP_SEL(drp_addr), drp_sel);
	adxcvr_write(st, ADXCVR_REG_DRP_CTRL(drp_addr),
		(ADXCVR_DRP_CTRL_WR |
		 ADXCVR_DRP_CTRL_ADDR(reg) |
		 ADXCVR_DRP_CTRL_WDATA(val)));

	ret = adxcvr_drp_wait_idle(st, drp_addr);
	if (ret < 0)
		return ret;

	return 0;
}

static const struct xilinx_xcvr_drp_ops adxcvr_drp_ops = {
	.read = adxcvr_drp_read,
	.write = adxcvr_drp_write,
};

static ssize_t adxcvr_debug_reg_write(struct device *dev,
				      struct device_attribute *attr,
				      const char *buf, size_t count)
{
	struct adxcvr_state *st = dev_get_drvdata(dev);
	int ret, val, val2, val3;
	char dest[] = "axi";

	ret = sscanf(buf, "%3s %i %i %i", dest, &val, &val2, &val3);

	if (ret > 1) {
		if (strncmp(dest, "axi", sizeof(dest)) == 0) {

			st->addr = val & 0xFFFF;

			if (ret == 3) {
				guard(mutex)(&st->mutex);
				adxcvr_write(st, st->addr, val2);
			}
		} else if (strncmp(dest, "drp", sizeof(dest)) == 0 && ret > 2) {
			st->addr = BIT(31) | (val & 0x1FF) << 16 |
				   (val2 & 0xFFFF);

			if (ret == 4) {
				guard(mutex)(&st->mutex);
				ret = adxcvr_drp_write(&st->xcvr,
							val & 0x1FF,
							val2 & 0xFFFF, val3);
				if (ret)
					return ret;
			}

		} else {
			return -EINVAL;
		}
	} else {
		return -EINVAL;
	}

	return count;
}

static ssize_t adxcvr_debug_reg_read(struct device *dev,
				     struct device_attribute *attr,
				     char *buf)
{
	struct adxcvr_state *st = dev_get_drvdata(dev);
	unsigned int val;
	int ret;

	guard(mutex)(&st->mutex);
	if (st->addr & BIT(31)) {
		ret = adxcvr_drp_read(&st->xcvr,
				      (st->addr >> 16) & 0x1FF,
				      st->addr & 0xFFFF);
		if (ret < 0)
			return ret;

		val = ret;
	} else {
		val = adxcvr_read(st, st->addr);
	}

	return sprintf(buf, "0x%X\n", val);
}

static DEVICE_ATTR(reg_access, 0644, adxcvr_debug_reg_read,
		   adxcvr_debug_reg_write);

static ssize_t adxcvr_prbs_select_store(struct device *dev,
					struct device_attribute *attr,
					const char *buf, size_t count)
{
	struct adxcvr_state *st = dev_get_drvdata(dev);
	unsigned int val, eval, rval, rst = 0;
	int ret, i;

	ret = kstrtouint(buf, 10, &rval);
	if (ret)
		return ret;

	ret = xilinx_xcvr_prbsel_enc_get(&st->xcvr, rval, false);
	if (ret < 0)
		return ret;

	eval = ret;

	guard(mutex)(&st->mutex);

	if (st->xcvr.encoding == ENC_66B64B && !st->ext_owner) {
		rst = adxcvr_read(st, ADXCVR_REG_RESETN);
		adxcvr_write(st, ADXCVR_REG_RESETN, 0);

		for (i = 0; i < st->num_lanes; i++) {
			ret = xilinx_xcvr_write_async_gearbox_en(&st->xcvr,
				ADXCVR_DRP_PORT_CHANNEL(i), rval == 0);
			if (ret < 0)
				return ret;
		}

		adxcvr_write(st, ADXCVR_REG_CONTROL,
			((st->lpm_enable ? ADXCVR_LPM_DFE_N : 0) |
			ADXCVR_SYSCLK_SEL(st->sys_clk_sel) |
			ADXCVR_OUTCLK_SEL(rval ? XCVR_OUTCLK_PMA :
			st->out_clk_sel)));
	}

	val = adxcvr_read(st, ADXCVR_REG_REG_PRBS_CNTRL);

	val &= ~ADXCVR_PRBSEL(~0);
	val |=  ADXCVR_PRBSEL(eval);

	adxcvr_write(st, ADXCVR_REG_REG_PRBS_CNTRL, val);

	adxcvr_bit_toggle_high(st, ADXCVR_REG_REG_PRBS_CNTRL,
		ADXCVR_PRBS_CNT_RESET);

	if (st->xcvr.encoding == ENC_66B64B && !st->ext_owner)
		adxcvr_write(st, ADXCVR_REG_RESETN, rst);

	return count;
}

static ssize_t adxcvr_prbs_select_show(struct device *dev,
				     struct device_attribute *attr,
				     char *buf)
{
	struct adxcvr_state *st = dev_get_drvdata(dev);
	unsigned int val;
	int ret;

	guard(mutex)(&st->mutex);
	val = adxcvr_read(st, ADXCVR_REG_REG_PRBS_CNTRL);

	ret = xilinx_xcvr_prbsel_enc_get(&st->xcvr, ADXCVR_PRBSEL(val), true);
	if (ret < 0)
		return ret;

	return sprintf(buf, "%u\n", ret);
}

static DEVICE_ATTR(prbs_select, 0644, adxcvr_prbs_select_show,
	adxcvr_prbs_select_store);

static ssize_t adxcvr_prbs_counter_reset_store(struct device *dev,
					struct device_attribute *attr,
					const char *buf, size_t count)
{
	struct adxcvr_state *st = dev_get_drvdata(dev);
	bool reset;
	int ret;

	ret = kstrtobool(buf, &reset);
	if (ret)
		return ret;

	if (reset) {
		guard(mutex)(&st->mutex);
		adxcvr_bit_toggle_high(st, ADXCVR_REG_REG_PRBS_CNTRL,
			ADXCVR_PRBS_CNT_RESET);
	}

	return count;
}

static DEVICE_ATTR(prbs_counter_reset, 0200, NULL, adxcvr_prbs_counter_reset_store);

static ssize_t adxcvr_prbs_error_counter_show(struct device *dev,
				     struct device_attribute *attr,
				     char *buf)
{
	struct adxcvr_state *st = dev_get_drvdata(dev);
	unsigned int count, val;
	ssize_t len = 0;
	int i, ret;

	guard(mutex)(&st->mutex);

	/* Check if prbs_select was written with non-zero value */
	val = adxcvr_read(st, ADXCVR_REG_REG_PRBS_CNTRL);
	if ((val & 0xF) == 0)
		return -ENODATA;
	for (i = 0; i < st->num_lanes; i++) {
		ret = xilinx_xcvr_prbs_err_cnt_get(&st->xcvr,
			ADXCVR_DRP_PORT_CHANNEL(i), &count);
		if (ret < 0)
			return ret;
		len += sprintf(buf + len, "%u ", count);
	}

	len += sprintf(buf + len, "\n");

	return len;
}

static DEVICE_ATTR(prbs_error_counters, 0644, adxcvr_prbs_error_counter_show,
	adxcvr_prbs_counter_reset_store);

static ssize_t adxcvr_prbs_error_inject_store(struct device *dev,
					struct device_attribute *attr,
					const char *buf, size_t count)
{
	struct adxcvr_state *st = dev_get_drvdata(dev);
	bool inject;
	int ret;

	ret = kstrtobool(buf, &inject);
	if (ret)
		return ret;

	if (inject) {
		guard(mutex)(&st->mutex);
		adxcvr_bit_toggle_high(st, ADXCVR_REG_REG_PRBS_CNTRL,
			ADXCVR_PRBS_FORCE_ERR);
	}

	return count;
}

static DEVICE_ATTR(prbs_error_inject, 0200, NULL,
	adxcvr_prbs_error_inject_store);

static ssize_t adxcvr_prbs_status_show(struct device *dev,
				     struct device_attribute *attr,
				     char *buf)
{
	struct adxcvr_state *st = dev_get_drvdata(dev);
	unsigned int val;
	const char *status;

	guard(mutex)(&st->mutex);

	/* Check if prbs_select was written with non-zero value */
	val = adxcvr_read(st, ADXCVR_REG_REG_PRBS_CNTRL);
	if ((val & 0xF) == 0)
		return -ENODATA;

	val = adxcvr_read(st, ADXCVR_REG_REG_PRBS_STATUS);

	if (ADXCVR_PRBS_LOCKED(val))
		if (ADXCVR_PRBS_ERR(val))
			status = "error";
		else
			status = "valid";
	else
		status = "unlocked";

	return sprintf(buf, "%s\n", status);
}

static DEVICE_ATTR(prbs_status, 0444, adxcvr_prbs_status_show, NULL);

static ssize_t loopback_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct adxcvr_state *st = dev_get_drvdata(dev);
	unsigned int val;

	scoped_guard(mutex, &st->mutex)
		val = adxcvr_read(st, ADXCVR_REG_LOOPBACK);

	return sysfs_emit(buf, "%u\n", ADXCVR_LOOPBACK(val));
}

static ssize_t loopback_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct adxcvr_state *st = dev_get_drvdata(dev);
	unsigned int val;
	int ret;

	ret = kstrtouint(buf, 0, &val);
	if (ret)
		return ret;

	if (val > ADXCVR_LOOPBACK(~0U))
		return -EINVAL;

	guard(mutex)(&st->mutex);
	adxcvr_write(st, ADXCVR_REG_LOOPBACK, val);

	return count;
}

static DEVICE_ATTR_RW(loopback);

/*
 * With an external link owner the GT is shared by both directions, so the
 * PRBS generator and checker controls are all exposed, whatever TX_OR_RX_N.
 */
static struct attribute *adxcvr_ext_owner_attrs[] = {
	&dev_attr_reg_access.attr,
	&dev_attr_prbs_select.attr,
	&dev_attr_prbs_counter_reset.attr,
	&dev_attr_prbs_error_counters.attr,
	&dev_attr_prbs_status.attr,
	&dev_attr_prbs_error_inject.attr,
	&dev_attr_loopback.attr,
	NULL
};

static umode_t adxcvr_ext_owner_attr_visible(struct kobject *kobj,
					     struct attribute *attr, int n)
{
	struct adxcvr_state *st = dev_get_drvdata(kobj_to_dev(kobj));

	if (attr == &dev_attr_reg_access.attr)
		return attr->mode;

	if (attr == &dev_attr_loopback.attr)
		return st->xcvr.version >= ADI_AXI_PCORE_VER(17, 6, 'a') ?
			attr->mode : 0;

	return st->xcvr.version >= ADI_AXI_PCORE_VER(17, 2, 'a') ?
		attr->mode : 0;
}

static const struct attribute_group adxcvr_ext_owner_group = {
	.attrs = adxcvr_ext_owner_attrs,
	.is_visible = adxcvr_ext_owner_attr_visible,
};

static int adxcvr_status_error(struct device *dev)
{
	struct adxcvr_state *st = dev_get_drvdata(dev);
	int timeout = 100;
	unsigned int status;

	do {
		mdelay(1);
		status = adxcvr_read(st, ADXCVR_REG_STATUS);
	} while ((timeout--) && !(status & BIT(0)));

	if (!(status & BIT(0))) {
		if (!st->qpll_enable && !st->cpll_enable) {
			dev_info(dev, "%s %s: Not ready defer probe",
				 adxcvr_sys_clock_sel_names[st->sys_clk_sel],
				 st->tx_enable ? "TX" : "RX");
			return -EPROBE_DEFER;
		}

		if (st->xcvr.version >= ADI_AXI_PCORE_VER(17, 4, 'a'))
			dev_err(dev, "%s %s %s Error: %x",
				adxcvr_sys_clock_sel_names[st->sys_clk_sel],
				st->tx_enable ? "TX" : "RX",
				status & BIT(4) ? "Unlocked" : "", status);
		else
			dev_err(dev, "%s %s Error: %x",
				adxcvr_sys_clock_sel_names[st->sys_clk_sel],
				st->tx_enable ? "TX" : "RX", status);
		return -EIO;
	}

	return 0;
}

static void adxcvr_work_func(struct work_struct *work)
{
	struct adxcvr_state *st =
		container_of(work, struct adxcvr_state, work);
	unsigned long div40_rate;
	int ret;

	scoped_guard(mutex, &st->mutex)
		div40_rate = st->lane_rate * (1000 / 40);

	dev_dbg(st->dev, "%s: setting MMCM on %s rate %lu\n",
		__func__, st->tx_enable ? "TX" : "RX", div40_rate);

	if (__clk_is_enabled(st->lane_rate_div40_clk))
		clk_disable_unprepare(st->lane_rate_div40_clk);

	ret = clk_set_rate(st->lane_rate_div40_clk, div40_rate);
	if (ret < 0)
		dev_err(st->dev, "%s: setting MMCM on %s rate %lu failed (%d)\n",
			__func__, st->tx_enable ? "TX" : "RX", div40_rate, ret);

	ret = clk_prepare_enable(st->lane_rate_div40_clk);
	if (ret < 0)
		dev_err(st->dev, "%s: enabling MMCM rate %lu failed (%d)\n",
			__func__, div40_rate, ret);
}

static int adxcvr_reset(struct adxcvr_state *st)
{
	int ret, retry = 1;

	do {
		adxcvr_write(st, ADXCVR_REG_RESETN, 0);
		udelay(2);
		adxcvr_write(st, ADXCVR_REG_RESETN, ADXCVR_RESETN);
		dev_dbg(st->dev, "%s: %s %s Reset\n",
			__func__,
			adxcvr_sys_clock_sel_names[st->sys_clk_sel],
			st->tx_enable ? "TX" : "RX");
		ret = adxcvr_status_error(st->dev);
	} while (ret < 0 && retry--);

	return ret;
}

static int adxcvr_clk_enable(struct clk_hw *hw)
{
	struct adxcvr_state *st =
		container_of(hw, struct adxcvr_state, lane_clk_hw);
	int ret, retry = 10;
	unsigned int status;
	int bufstatus_err;

	dev_dbg(st->dev, "%s: %s\n", __func__, st->tx_enable ? "TX" : "RX");

	ret = adxcvr_reset(st);
	if (ret < 0)
		return ret;

	if (st->xcvr.version >= ADI_AXI_PCORE_VER(17, 5, 'a')) {
		do {
			adxcvr_write(st, ADXCVR_REG_RESETN, ADXCVR_BUFSTATUS_RST | ADXCVR_RESETN);
			adxcvr_write(st, ADXCVR_REG_RESETN, ADXCVR_RESETN);
			mdelay(1);
			status = adxcvr_read(st, ADXCVR_REG_STATUS);
			bufstatus_err = ((status & BIT(5)) || (status & BIT(6)));
			if (bufstatus_err) {
				ret = adxcvr_reset(st);
				if (ret < 0)
					return ret;
			}
		} while (bufstatus_err && retry--);

		if (status & BIT(5))
			dev_err(st->dev, "%s: %s %s %s error, status: 0x%x\n",
				__func__,
				adxcvr_sys_clock_sel_names[st->sys_clk_sel],
				st->tx_enable ? "TX" : "RX",
				"buffer underflow", status);

		if (status & BIT(6))
			dev_err(st->dev, "%s: %s %s %s error, status: 0x%x\n",
				__func__,
				adxcvr_sys_clock_sel_names[st->sys_clk_sel],
				st->tx_enable ? "TX" : "RX",
				"buffer overflow", status);
	}

	return ret;
}

static void adxcvr_clk_disable(struct clk_hw *hw)
{
	struct adxcvr_state *st =
		container_of(hw, struct adxcvr_state, lane_clk_hw);

	dev_dbg(st->dev, "%s: %s", __func__, st->tx_enable ? "TX" : "RX");

	adxcvr_write(st, ADXCVR_REG_RESETN, 0);
}

static unsigned long adxcvr_clk_recalc_rate(struct clk_hw *hw,
					    unsigned long parent_rate)
{
	struct adxcvr_state *st =
		container_of(hw, struct adxcvr_state, lane_clk_hw);
	unsigned int *rx_out_div;
	unsigned int *tx_out_div;
	unsigned int out_div;

	dev_dbg(st->dev, "%s: Parent Rate %lu Hz",
		__func__, parent_rate);

	if (st->tx_enable) {
		rx_out_div = NULL;
		tx_out_div = &out_div;
	} else {
		rx_out_div = &out_div;
		tx_out_div = NULL;
	}

	xilinx_xcvr_read_out_div(&st->xcvr, ADXCVR_DRP_PORT_CHANNEL(0),
		rx_out_div, tx_out_div);

	if (st->cpll_enable) {
		struct xilinx_xcvr_cpll_config cpll_conf;

		xilinx_xcvr_cpll_read_config(&st->xcvr, ADXCVR_DRP_PORT_CHANNEL(0),
			&cpll_conf);
		return xilinx_xcvr_cpll_calc_lane_rate(&st->xcvr, parent_rate,
			&cpll_conf, out_div);

	} else {
		struct xilinx_xcvr_qpll_config qpll_conf;

		if (!st->qpll_enable)
			return st->lane_rate;

		xilinx_xcvr_qpll_read_config(&st->xcvr, st->sys_clk_sel,
			ADXCVR_DRP_PORT_COMMON(0), &qpll_conf);
		return xilinx_xcvr_qpll_calc_lane_rate(&st->xcvr,
			st->sys_clk_sel, parent_rate, &qpll_conf, out_div);
	}
}

static long adxcvr_clk_round_rate(struct clk_hw *hw,
				  unsigned long rate,
				  unsigned long *prate)
{
	struct adxcvr_state *st =
		container_of(hw, struct adxcvr_state, lane_clk_hw);
	int ret;

	if (st->ref_is_div40)
		*prate = rate * (1000 / 40);

	dev_dbg(st->dev, "%s: Rate %lu kHz Parent Rate %lu Hz",
		__func__, rate, *prate);

	/* Just check if we can support the requested rate */
	if (st->cpll_enable)
		ret = xilinx_xcvr_calc_cpll_config(&st->xcvr, *prate, rate,
			NULL, NULL);
	else
		ret = xilinx_xcvr_calc_qpll_config(&st->xcvr,
				st->sys_clk_sel, *prate, rate,	NULL, NULL);

	return ret < 0 ? ret : rate;
}

static int adxcvr_clk_set_rate(struct clk_hw *hw,
			       unsigned long rate,
			       unsigned long parent_rate)
{
	struct adxcvr_state *st =
		container_of(hw, struct adxcvr_state, lane_clk_hw);
	struct xilinx_xcvr_cpll_config cpll_conf;
	struct xilinx_xcvr_qpll_config qpll_conf;
	unsigned int out_div, clk25_div, prog_div;
	unsigned int i;
	int ret;

	dev_dbg(st->dev, "%s: Rate %lu kHz Parent Rate %lu Hz",
		__func__, rate, parent_rate);

	clk25_div = DIV_ROUND_CLOSEST(parent_rate, 25000000);

	if (st->cpll_enable)
		ret = xilinx_xcvr_calc_cpll_config(&st->xcvr, parent_rate, rate,
			&cpll_conf, &out_div);
	else
		ret = xilinx_xcvr_calc_qpll_config(&st->xcvr, st->sys_clk_sel,
			parent_rate, rate, &qpll_conf, &out_div);
	if (ret < 0)
		return ret;


	for (i = 0; i < st->num_lanes; i++) {

		if (st->cpll_enable)
			ret = xilinx_xcvr_cpll_write_config(&st->xcvr,
							    ADXCVR_DRP_PORT_CHANNEL(i), &cpll_conf);
		else if ((i % 4 == 0) && st->qpll_enable)
			ret = xilinx_xcvr_qpll_write_config(&st->xcvr,
					st->sys_clk_sel,
					ADXCVR_DRP_PORT_COMMON(i), &qpll_conf);
		if (ret < 0)
			return ret;

		ret = xilinx_xcvr_write_out_div(&st->xcvr,
			ADXCVR_DRP_PORT_CHANNEL(i),
			st->tx_enable ? -1 : out_div,
			st->tx_enable ? out_div : -1);
		if (ret < 0)
			return ret;

		if (st->out_clk_sel == XCVR_PROGDIV_CLK) {
			unsigned int max_progdiv, div = 1, ratio;

			if (st->xcvr.encoding == ENC_66B64B)
				ratio = 66;
			else
				ratio = 40;

			/* Set RX|TX_PROGDIV_RATE = 2 on GTY4 */
			ret = xilinx_xcvr_write_prog_div_rate(&st->xcvr,
				ADXCVR_DRP_PORT_CHANNEL(i),
				st->tx_enable ? -1 : 2,
				st->tx_enable ? 2 : -1);
			if (!ret)
				div = 2;

			switch (st->xcvr.type) {
			case XILINX_XCVR_TYPE_US_GTH3:
				max_progdiv = 100;
				/* This is done in the FPGA fabric */
				if (st->xcvr.encoding == ENC_66B64B)
					div = 2;
				break;
			case XILINX_XCVR_TYPE_US_GTH4:
				max_progdiv = 132;
				/* This is done in the FPGA fabric */
				if (st->xcvr.encoding == ENC_66B64B)
					div = 2;
				break;
			case XILINX_XCVR_TYPE_US_GTY4:
				max_progdiv = 100;
				break;
			default:
				return -EINVAL;
			}

			prog_div = DIV_ROUND_CLOSEST(ratio * out_div, 2 * div);

			if (prog_div > max_progdiv) {
				prog_div = 0; /* disabled */
				dev_warn(st->dev,
					"%s: No PROGDIV divider found for OUTDIV=%u, disabling output!",
					__func__, out_div);
			}

			ret = xilinx_xcvr_write_prog_div(&st->xcvr,
				ADXCVR_DRP_PORT_CHANNEL(i),
				st->tx_enable ? -1 : prog_div,
				st->tx_enable ? prog_div : -1);
			if (ret < 0)
				return ret;
		}

		if (!st->tx_enable) {
			ret = xilinx_xcvr_configure_cdr(&st->xcvr,
							ADXCVR_DRP_PORT_CHANNEL(i), rate, out_div,
							st->lpm_enable);
			if (ret < 0)
				return ret;

			ret = xilinx_xcvr_write_rx_clk25_div(&st->xcvr,
							     ADXCVR_DRP_PORT_CHANNEL(i), clk25_div);
		} else {
			ret = xilinx_xcvr_write_tx_clk25_div(&st->xcvr,
							     ADXCVR_DRP_PORT_CHANNEL(i), clk25_div);
		}

		if (ret < 0)
			return ret;
	}

	st->lane_rate = rate;

	if (!IS_ERR(st->lane_rate_div40_clk))
		schedule_work(&st->work);

	return 0;
}

static const struct clk_ops clkout_ops = {
	.recalc_rate = adxcvr_clk_recalc_rate,
	.enable = adxcvr_clk_enable,
	.disable = adxcvr_clk_disable,
	.round_rate = adxcvr_clk_round_rate,
	.set_rate = adxcvr_clk_set_rate,
};

static unsigned long adxcvr_qpll_recalc_rate(struct clk_hw *hw,
					    unsigned long parent_rate)
{
	struct adxcvr_state *st =
		container_of(hw, struct adxcvr_state, qpll_clk_hw);
	struct xilinx_xcvr_qpll_config qpll_conf;

	dev_dbg(st->dev, "%s: Parent Rate %lu Hz",
		__func__, parent_rate);

	xilinx_xcvr_qpll_read_config(&st->xcvr, st->sys_clk_sel,
		ADXCVR_DRP_PORT_COMMON(0), &qpll_conf);

	return xilinx_xcvr_qpll_calc_lane_rate(&st->xcvr,
		st->sys_clk_sel, parent_rate, &qpll_conf, 1);
}

static const struct clk_ops qpll_ops = {
	.recalc_rate = adxcvr_qpll_recalc_rate,
};

static int adxcvr_clk_register(struct device *dev,
			       struct device_node *node,
			       const char *parent_name)
{
	struct adxcvr_state *st = dev_get_drvdata(dev);
	unsigned int out_clk_divider, out_clk_multiplier;
	struct clk_hw *fixed_factor;
	struct clk_init_data init;
	const char *clk_names[3];
	unsigned int num_clks;
	unsigned int i;
	int ret;

	num_clks = of_property_count_strings(node, "clock-output-names");
	if (num_clks < 1 || num_clks > 3)
		return -EINVAL;

	for (i = 0; i < num_clks; i++) {
		ret = of_property_read_string_index(node, "clock-output-names",
			i, &clk_names[i]);
		if (ret < 0)
			return ret;
	}

	init.name = clk_names[0];
	init.ops = &clkout_ops;
	init.flags = CLK_SET_RATE_GATE | CLK_SET_RATE_PARENT;

	init.parent_names = (parent_name ? &parent_name : NULL);
	init.num_parents = (parent_name ? 1 : 0);

	st->lane_clk_hw.init = &init;

	/* register the clock */
	ret = devm_clk_hw_register(dev, &st->lane_clk_hw);
	if (ret)
		return ret;

	/* Backwards compatibility */
	if (num_clks == 1)
		return devm_of_clk_add_hw_provider(dev, of_clk_hw_simple_get, &st->lane_clk_hw);

	st->clk_lookup = devm_kzalloc(dev, struct_size(st->clk_lookup, hws, num_clks),
				      GFP_KERNEL);
	if (!st->clk_lookup)
		return -ENOMEM;

	if (num_clks == 3) {
		init.name = clk_names[2];
		init.ops = &qpll_ops;
		init.flags = CLK_GET_RATE_NOCACHE;

		init.parent_names = (parent_name ? &parent_name : NULL);
		init.num_parents = (parent_name ? 1 : 0);

		st->qpll_clk_hw.init = &init;

		/* register the clock */
		ret = devm_clk_hw_register(dev, &st->qpll_clk_hw);
		if (ret)
			return ret;

		st->clk_lookup->hws[2] = &st->qpll_clk_hw;
	}

	switch (st->out_clk_sel) {
	case XCVR_OUTCLK_PCS:
	case XCVR_OUTCLK_PMA:
		/* lane rate / 40 */
		out_clk_divider = 2; /* 40 */
		out_clk_multiplier = 50; /* 1000 */
		parent_name = clk_names[0];
		break;
	case XCVR_REFCLK:
		out_clk_divider = 1;
		out_clk_multiplier = 1;
		break;
	case XCVR_REFCLK_DIV2:
		out_clk_divider = 2;
		out_clk_multiplier = 1;
		break;
	case XCVR_PROGDIV_CLK:
		switch (st->xcvr.type) {
		case XILINX_XCVR_TYPE_US_GTH3:
		case XILINX_XCVR_TYPE_US_GTH4:
		case XILINX_XCVR_TYPE_US_GTY4:
			if (st->xcvr.encoding == ENC_66B64B)
				out_clk_divider = 66; /* lane rate / 66 */
			else
				out_clk_divider = 40;
			break;
		default:
			/* No clock */
			return 0;
		}

		out_clk_multiplier = 1000;
		parent_name = clk_names[0];
		break;
	default:
		/* No clock */
		return 0;
	}

	fixed_factor = devm_clk_hw_register_fixed_factor(dev, clk_names[1], parent_name, 0,
							 out_clk_multiplier, out_clk_divider);
	if (IS_ERR(fixed_factor))
		return PTR_ERR(fixed_factor);

	st->clk_lookup->hws[0] = &st->lane_clk_hw;
	st->clk_lookup->hws[1] = fixed_factor;
	st->clk_lookup->num = num_clks;

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, st->clk_lookup);
}

static void adxcvr_parse_dt_vco_ranges(struct adxcvr_state *st,
				       struct device_node *np)
{
	u32 tmp;

	if (st->cpll_enable) {
		if (of_property_read_u32(np, "adi,vco-min-khz", &tmp) == 0)
			st->xcvr.vco0_min = tmp;
		else
			st->xcvr.vco0_min = 0;

		if (of_property_read_u32(np, "adi,vco-max-khz", &tmp) == 0)
			st->xcvr.vco0_max = tmp;
		else
			st->xcvr.vco0_max = 0;

		return;
	}

	if (of_property_read_u32(np, "adi,vco0-min-khz", &tmp) == 0)
		st->xcvr.vco0_min = tmp;
	else
		st->xcvr.vco0_min = 0;

	if (of_property_read_u32(np, "adi,vco0-max-khz", &tmp) == 0)
		st->xcvr.vco0_max = tmp;
	else
		st->xcvr.vco0_max = 0;

	if (of_property_read_u32(np, "adi,vco1-min-khz", &tmp) == 0)
		st->xcvr.vco1_min = tmp;
	else
		st->xcvr.vco1_min = 0;

	if (of_property_read_u32(np, "adi,vco1-max-khz", &tmp) == 0)
		st->xcvr.vco1_max = tmp;
	else
		st->xcvr.vco1_max = 0;
}

static void adxcvr_parse_dt(struct adxcvr_state *st, struct device_node *np)
{
	of_property_read_u32(np, "adi,sys-clk-select", &st->sys_clk_sel);
	of_property_read_u32(np, "adi,out-clk-select", &st->out_clk_sel);
	st->lpm_enable = of_property_read_bool(np, "adi,use-lpm-enable");

	st->cpll_enable = st->sys_clk_sel == XCVR_CPLL;

	of_property_read_u32(np, "adi,jesd204-fsm-delayed-start-ms",
		&st->fsm_enable_delay_ms);

	adxcvr_parse_dt_vco_ranges(st, np);
}

/* Match table for of_platform binding */
static const struct of_device_id adxcvr_of_match[] = {
	{ .compatible = "adi,axi-adxcvr-1.0", .data = (void *) 1},
	{ /* end of list */ },
};
MODULE_DEVICE_TABLE(of, adxcvr_of_match);

static void adxcvr_enforce_settings(struct adxcvr_state *st)
{
	unsigned long lane_rate, parent_rate;

	/*
	 * Make sure filter settings, etc. are correct for the supplied reference
	 * clock. This is done since the reference clock might differ from the
	 * one specified during HDL synthesis.
	 */

	parent_rate = clk_get_rate(st->conv_clk);
	if (st->conv2_clk)
		clk_set_rate(st->conv2_clk, parent_rate);

	if (!st->qpll_enable && !st->cpll_enable) {
		dev_warn(st->dev,
			"%s: Using QPLL without access, assuming desired "
			"Lane rate will be configured by a different instance",
			__func__);
		return;
	}

	lane_rate = adxcvr_clk_recalc_rate(&st->lane_clk_hw, parent_rate);

	adxcvr_clk_set_rate(&st->lane_clk_hw, lane_rate, parent_rate);
}

static void adxcvr_get_info(struct adxcvr_state *st)
{
	unsigned int reg_value;

	reg_value = adxcvr_read(st, ADI_AXI_REG_FPGA_INFO);
	st->xcvr.tech = ADI_AXI_INFO_FPGA_TECH(reg_value);
	st->xcvr.family = ADI_AXI_INFO_FPGA_FAMILY(reg_value);
	st->xcvr.speed_grade = ADI_AXI_INFO_FPGA_SPEED_GRADE(reg_value);
	st->xcvr.dev_package = ADI_AXI_INFO_FPGA_DEV_PACKAGE(reg_value);

	reg_value = adxcvr_read(st, ADI_AXI_REG_FPGA_VOLTAGE);
	st->xcvr.voltage = ADI_AXI_INFO_FPGA_VOLTAGE(reg_value);
}

static const char *adxcvr_gt_names[] = {
	[XILINX_XCVR_TYPE_S7_GTX2] = "GTX2",
	[XILINX_XCVR_TYPE_US_GTH3] = "GTH3",
	[XILINX_XCVR_TYPE_US_GTH4] = "GTH4",
	[XILINX_XCVR_TYPE_US_GTY4] = "GTY4",
};

static const struct jesd204_dev_data adxcvr_jesd204_data = {
};

static void adxcvr_clock_disable(void *clk)
{
	clk_disable_unprepare(clk);
}

static void adxvcr_lane_rate_disable(void *data)
{
	struct adxcvr_state *st = data;

	/* sync up the worker */
	cancel_work_sync(&st->work);
	if (__clk_is_enabled(st->lane_rate_div40_clk))
		clk_disable_unprepare(st->lane_rate_div40_clk);
}

static void adxcvr_device_remove_files(void *data)
{
	struct adxcvr_state *st = data;

	if (st->xcvr.version >= ADI_AXI_PCORE_VER(17, 2, 'a')) {
		if (st->tx_enable) {
			device_remove_file(st->dev, &dev_attr_prbs_error_inject);
		} else {
			device_remove_file(st->dev, &dev_attr_prbs_counter_reset);
			device_remove_file(st->dev, &dev_attr_prbs_error_counters);
			device_remove_file(st->dev, &dev_attr_prbs_status);
		}
		device_remove_file(st->dev, &dev_attr_prbs_select);
	}

	device_remove_file(st->dev, &dev_attr_reg_access);
}

static void adxcvr_unregister_eyescan(void *st)
{
	adxcvr_eyescan_unregister(st);
}

/*
 * Another core, such as an Aurora 64B/66B link, owns the reset and clocking of
 * the transceivers. Only monitor the link: never reset or retune the GT, and
 * neither provide clocks nor take part in the JESD204 framework. The eye scan,
 * PRBS and loopback controls remain available.
 */
static int adxcvr_ext_owner_probe(struct adxcvr_state *st)
{
	struct device *dev = st->dev;
	unsigned int ctrl;
	u32 lane_rate_khz;
	int ret;

	ret = device_property_read_u32(dev, "adi,lane-rate-khz", &lane_rate_khz);
	if (ret)
		return dev_err_probe(dev, ret,
				     "adi,lane-rate-khz is required with an external link owner\n");

	st->lane_rate = lane_rate_khz;
	st->lane_rate_div40_clk = ERR_PTR(-ENOENT);
	st->lpm_enable = device_property_read_bool(dev, "adi,use-lpm-enable");

	st->rx_data_width = 40;
	device_property_read_u32(dev, "adi,rx-data-width", &st->rx_data_width);
	switch (st->rx_data_width) {
	case 16:
	case 20:
	case 32:
	case 40:
	case 64:
	case 80:
		break;
	default:
		return dev_err_probe(dev, -EINVAL, "invalid adi,rx-data-width %u\n",
				     st->rx_data_width);
	}

	/* The reference clock belongs to the link owner, just keep it running */
	st->conv_clk = devm_clk_get_optional_enabled(dev, "conv");
	if (IS_ERR(st->conv_clk))
		return dev_err_probe(dev, PTR_ERR(st->conv_clk),
				     "failed to enable the conv clock\n");

	/*
	 * The eye scan engine selects its buffer format from the LPM bit, the
	 * remaining CONTROL fields are left as they are.
	 */
	ctrl = adxcvr_read(st, ADXCVR_REG_CONTROL);
	if (st->lpm_enable)
		ctrl |= ADXCVR_LPM_DFE_N;
	else
		ctrl &= ~ADXCVR_LPM_DFE_N;
	adxcvr_write(st, ADXCVR_REG_CONTROL, ctrl);

	ret = adxcvr_eyescan_register(st);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, adxcvr_unregister_eyescan, st);
	if (ret)
		return ret;

	ret = devm_device_add_group(dev, &adxcvr_ext_owner_group);
	if (ret)
		return ret;

	dev_info(dev, "AXI-ADXCVR-%s (%d.%.2d.%c) on %s, external link owner. Number of lanes: %d. Lane rate: %lu kHz.",
		 st->tx_enable ? "TX" : "RX", ADI_AXI_PCORE_VER_MAJOR(st->xcvr.version),
		 ADI_AXI_PCORE_VER_MINOR(st->xcvr.version),
		 ADI_AXI_PCORE_VER_PATCH(st->xcvr.version),
		 adxcvr_gt_names[st->xcvr.type], st->num_lanes, st->lane_rate);

	return 0;
}

static void adxcvr_fsm_en_work(struct work_struct *work)
{
	struct adxcvr_state *st =
		container_of(work, struct adxcvr_state, jesd_fsm_en_work.work);

	st->fsm_start_delayed_ret = jesd204_fsm_start(st->jdev, JESD204_LINKS_ALL);
}

static void adxvcr_jesd204_fsm_stop(void *data)
{
	struct adxcvr_state *st = data;

	/* unlikely but just in case... */
	if (st->fsm_enable_delay_ms)
		cancel_delayed_work_sync(&st->jesd_fsm_en_work);

	if (st->fsm_start_delayed_ret)
		return;

	jesd204_fsm_stop(st->jdev, JESD204_LINKS_ALL);
}

static int adxcvr_probe(struct platform_device *pdev)
{
	struct device_node *np = pdev->dev.of_node;
	struct adxcvr_state *st;
	unsigned int synth_conf, xcvr_type;
	struct clk *axi_clk;
	int i, ret;

	st = devm_kzalloc(&pdev->dev, sizeof(*st), GFP_KERNEL);
	if (!st)
		return -ENOMEM;

	/* Optional AXI interface clock, kept enabled while bound */
	axi_clk = devm_clk_get_optional_enabled(&pdev->dev, "s_axi_aclk");
	if (IS_ERR(axi_clk))
		return dev_err_probe(&pdev->dev, PTR_ERR(axi_clk),
				     "failed to enable the s_axi_aclk clock\n");

	st->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(st->regs)) {
		ret = PTR_ERR(st->regs);
		return ret;
	}

	st->dev = &pdev->dev;
	st->xcvr.dev = &pdev->dev;
	st->xcvr.drp_ops = &adxcvr_drp_ops;
	INIT_WORK(&st->work, adxcvr_work_func);
	mutex_init(&st->mutex);

	st->xcvr.version = adxcvr_read(st, ADI_AXI_REG_VERSION);
	if (ADI_AXI_PCORE_VER_MAJOR(st->xcvr.version) > 0x10)
		adxcvr_get_info(st);
	platform_set_drvdata(pdev, st);

	synth_conf = adxcvr_read(st, ADXCVR_REG_SYNTH);
	st->tx_enable = !!(synth_conf & BIT(8));
	st->num_lanes = synth_conf & 0xff;
	st->qpll_enable = !!(synth_conf & BIT(20));

	xcvr_type = (synth_conf >> 16) & 0xf;

	/* Ensure compliance with legacy xcvr type */
	if (ADI_AXI_PCORE_VER_MAJOR(st->xcvr.version) <= 0x10) {
		switch (xcvr_type) {
		case XILINX_XCVR_LEGACY_TYPE_S7_GTX2:
			st->xcvr.type = XILINX_XCVR_TYPE_S7_GTX2;
			break;
		case XILINX_XCVR_LEGACY_TYPE_US_GTH3:
			st->xcvr.type = XILINX_XCVR_TYPE_US_GTH3;
			break;
		case XILINX_XCVR_LEGACY_TYPE_US_GTH4:
			st->xcvr.type = XILINX_XCVR_TYPE_US_GTH4;
			break;
		case XILINX_XCVR_LEGACY_TYPE_US_GTY4:
			st->xcvr.type = XILINX_XCVR_TYPE_US_GTY4;
			break;
		default:
			pr_err("axi_adxcvr: not supported\n");
			return -EINVAL;
		}
	} else
		st->xcvr.type = xcvr_type;

	switch (st->xcvr.type) {
	case XILINX_XCVR_TYPE_S7_GTX2:
	case XILINX_XCVR_TYPE_US_GTH3:
	case XILINX_XCVR_TYPE_US_GTH4:
	case XILINX_XCVR_TYPE_US_GTY4:
		break;
	default:
		dev_err(&pdev->dev, "Unknown transceiver type: %d\n",
			st->xcvr.type);
		return -EINVAL;
	}

	st->xcvr.encoding = ENC_8B10B;
	st->xcvr.refclk_ppm = PM_200; /* TODO use clock accuracy */

	if (st->xcvr.version >= ADI_AXI_PCORE_VER(17, 3, 'a')) {
		if (((synth_conf >> 12) & 0x3) == 2)
			st->xcvr.encoding = ENC_66B64B;
	}

	st->ext_owner = of_property_read_bool(np, "adi,external-link-owner");
	if (st->xcvr.version >= ADI_AXI_PCORE_VER(17, 6, 'a') &&
	    (synth_conf & ADXCVR_SYNTH_LINK_OWNER_EXT))
		st->ext_owner = true;

	if (st->ext_owner)
		return adxcvr_ext_owner_probe(st);

	st->jdev = devm_jesd204_dev_register(&pdev->dev, &adxcvr_jesd204_data);
	if (IS_ERR(st->jdev))
		return PTR_ERR(st->jdev);

	st->conv_clk = devm_clk_get_enabled(&pdev->dev, "conv");
	if (IS_ERR(st->conv_clk))
		return PTR_ERR(st->conv_clk);

	/*
	 * Otional CPLL/QPLL REFCLK from a difference source
	 * which rate and state must be in sync with the conv clk
	 */
	st->conv2_clk = devm_clk_get_optional(&pdev->dev, "conv2");
	if (IS_ERR(st->conv2_clk))
		return PTR_ERR(st->conv2_clk);

	st->lane_rate_div40_clk = devm_clk_get(&pdev->dev, "div40");
	if (IS_ERR(st->lane_rate_div40_clk)) {
		if (PTR_ERR(st->lane_rate_div40_clk) != -ENOENT)
			return PTR_ERR(st->lane_rate_div40_clk);
	}

	if (clk_is_match(st->conv_clk, st->lane_rate_div40_clk)) {
		/*
		 * In this case we need to make sure that the reference clock
		 * runs at lanerate / 40. No need to keep two references to the
		 * same clock around.
		 */
		st->ref_is_div40 = true;
		devm_clk_put(&pdev->dev, st->lane_rate_div40_clk);
		st->lane_rate_div40_clk = ERR_PTR(-ENOENT);
	}

	if (st->conv2_clk) {
		ret = clk_prepare_enable(st->conv2_clk);
		if (ret)
			return ret;

		ret = devm_add_action_or_reset(&pdev->dev, adxcvr_clock_disable,
					       st->conv2_clk);
		if (ret)
			return ret;
	}

	adxcvr_parse_dt(st, np);

	if (st->sys_clk_sel > XCVR_QPLL)
		return -EINVAL;

	adxcvr_write(st, ADXCVR_REG_RESETN, 0);

	adxcvr_write(st, ADXCVR_REG_CONTROL,
				 ((st->lpm_enable ? ADXCVR_LPM_DFE_N : 0) |
				  ADXCVR_SYSCLK_SEL(st->sys_clk_sel) |
				  ADXCVR_OUTCLK_SEL(st->out_clk_sel)));

	if (!st->tx_enable) {
		for (i = 0; i < st->num_lanes; i++) {
			xilinx_xcvr_configure_lpm_dfe_mode(&st->xcvr,
							   ADXCVR_DRP_PORT_CHANNEL(i),
							   st->lpm_enable);
		}
	}

	adxcvr_enforce_settings(st);

	ret = adxcvr_clk_register(&pdev->dev, np, __clk_get_name(st->conv_clk));
	if (ret)
		return ret;

	ret = adxcvr_eyescan_register(st);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(&pdev->dev, adxcvr_unregister_eyescan, st);
	if (ret)
		return ret;

	device_create_file(st->dev, &dev_attr_reg_access);

	if (st->xcvr.version >= ADI_AXI_PCORE_VER(17, 2, 'a')) {
		device_create_file(st->dev, &dev_attr_prbs_select);

		if (st->tx_enable) {
			device_create_file(st->dev, &dev_attr_prbs_error_inject);
		} else {
			device_create_file(st->dev, &dev_attr_prbs_counter_reset);
			device_create_file(st->dev, &dev_attr_prbs_error_counters);
			device_create_file(st->dev, &dev_attr_prbs_status);
		}
	}

	ret = devm_add_action_or_reset(st->dev, adxcvr_device_remove_files, st);
	if (ret)
		return ret;

	if (st->jdev) {
		if (st->fsm_enable_delay_ms) {
			INIT_DELAYED_WORK(&st->jesd_fsm_en_work, adxcvr_fsm_en_work);
			schedule_delayed_work(&st->jesd_fsm_en_work,
					      msecs_to_jiffies(st->fsm_enable_delay_ms));
		} else {
			ret = jesd204_fsm_start(st->jdev, JESD204_LINKS_ALL);
			if (ret)
				return ret;
		}

		ret = devm_add_action_or_reset(&pdev->dev, adxvcr_jesd204_fsm_stop, st);
		if (ret)
			return ret;
	}

	if (!IS_ERR(st->lane_rate_div40_clk)) {
		ret = devm_add_action_or_reset(&pdev->dev, adxvcr_lane_rate_disable, st);
		if (ret)
			return ret;
	}

	dev_info(&pdev->dev, "AXI-ADXCVR-%s (%d.%.2d.%c) using %s on %s. Number of lanes: %d.",
		 st->tx_enable ? "TX" : "RX", ADI_AXI_PCORE_VER_MAJOR(st->xcvr.version),
		 ADI_AXI_PCORE_VER_MINOR(st->xcvr.version),
		 ADI_AXI_PCORE_VER_PATCH(st->xcvr.version),
		 adxcvr_sys_clock_sel_names[st->sys_clk_sel], adxcvr_gt_names[st->xcvr.type],
		 st->num_lanes);

	return 0;
}

static struct platform_driver adxcvr_of_driver = {
	.driver = {
		.name = KBUILD_MODNAME,
		.of_match_table = adxcvr_of_match,
	},
	.probe  = adxcvr_probe,
};

module_platform_driver(adxcvr_of_driver);

MODULE_AUTHOR("Michael Hennerich <michael.hennerich@analog.com>");
MODULE_DESCRIPTION("Analog Devices AXI-ADXCVR Module");
MODULE_LICENSE("GPL v2");
