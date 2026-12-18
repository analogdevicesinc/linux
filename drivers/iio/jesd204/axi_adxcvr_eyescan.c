/*
 * ADI AXI-ADXCVR Module
 *
 * Copyright 2018, 2026 Analog Devices Inc.
 *
 * Licensed under the GPL-2.
 *
 * https://wiki.analog.com/resources/fpga/docs/axi_adxcvr
 */
#include <linux/bitfield.h>
#include <linux/module.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/sysfs.h>
#include <linux/vmalloc.h>

#include "axi_adxcvr_eyescan.h"

static inline u32 adxcvr_eyescan_read(struct adxcvr_state *st, u32 reg)
{
	dev_vdbg(st->dev, "%s: reg 0x%X val 0x%X\n", __func__,
		 reg, ioread32(st->regs + reg));

	return ioread32(st->regs + reg);
}

static inline void adxcvr_eyescan_write(struct adxcvr_state *st,
					u32 reg, u32 val)
{
	dev_vdbg(st->dev, "%s: reg 0x%X val 0x%X\n", __func__, reg, val);

	iowrite32(val, st->regs + reg);
}

static int adxcvr_get_eyescan_es_hsize(struct adxcvr_state *st, u32 *hsize)
{
	u32 out_div;
	int ret;

	if (!hsize)
		return -EINVAL;

	ret = xilinx_xcvr_read_out_div(&st->xcvr, ADXCVR_DRP_PORT_CHANNEL(0),
				       &out_div, NULL);
	if (ret < 0)
		return ret;


	switch (out_div) {
	case 0x1:
		*hsize = ES_HSIZE_FULL;
		break;
	case 0x2:
		*hsize = ES_HSIZE_HALF;
		break;
	case 0x4:
		*hsize = ES_HSIZE_QRTR;
		break;
	case 0x8:
		*hsize = ES_HSIZE_OCT;
		break;
	case 0x10:
		*hsize = ES_HSIZE_HEX;
		break;
	default:
		dev_err(st->dev, "Failed get EYESCAN_RATE/RXOUT_DIV\n");
		return -EINVAL;
	}

	return 0;
}

static void adxcvr_eyescan_es_realignment(struct adxcvr_state *st, u32 lane)
{
	/*
	 * AR# 70872: Manual Eye Scan with UltraScale+ GTH
	 */
	if (st->xcvr.type == XILINX_XCVR_TYPE_US_GTH4 ||
		st->xcvr.type == XILINX_XCVR_TYPE_US_GTY4) {
		dev_dbg(st->dev, "Executing realignment sequence\n");

		adxcvr_eyescan_write(st, ADXCVR_REG_ES_REQ, 0);
		xilinx_xcvr_drp_update(&st->xcvr, ADXCVR_DRP_PORT_CHANNEL(lane),
				       ES_DRP_HOFFSET_ADDR, 0xFFF0, 0x8800);
		adxcvr_eyescan_write(st, ADXCVR_REG_ES_RESET, 1 << lane);
		xilinx_xcvr_drp_update(&st->xcvr, ADXCVR_DRP_PORT_CHANNEL(lane),
				       ES_DRP_HOFFSET_ADDR, 0xFFF0, 0x8000);
		adxcvr_eyescan_write(st, ADXCVR_REG_ES_RESET, 0);
	}
}

static int adxcvr_eyescan_es(struct adxcvr_state *st, u32 lane)
{
	u32 stat, hsize;
	int ret;

	adxcvr_eyescan_write(st, ADXCVR_REG_ES_REQ, 0);

	ret = adxcvr_get_eyescan_es_hsize(st, &hsize);
	if (ret < 0)
		return ret;

	adxcvr_eyescan_write(st, ADXCVR_REG_ES_SEL, ADXCVR_ES_SEL(lane));
	adxcvr_eyescan_write(st, ADXCVR_REG_ES_CONTROL_1,
			     ADXCVR_ES_PRESCALE(st->eye->prescale));
	adxcvr_eyescan_write(st, ADXCVR_REG_ES_CONTROL_2,
			     ADXCVR_ES_VOFFSET_RANGE(0) |
			     ADXCVR_ES_VOFFSET_STEP(1) |
			     ADXCVR_ES_VOFFSET_MAX(ES_VSIZE / 2) |
			     ADXCVR_ES_VOFFSET_MIN(-1 * (ES_VSIZE / 2)));
	adxcvr_eyescan_write(st, ADXCVR_REG_ES_CONTROL_3,
			     ADXCVR_ES_HOFFSET_MAX(hsize / 2) |
			     ADXCVR_ES_HOFFSET_MIN(-1 * (hsize / 2)));
	adxcvr_eyescan_write(st, ADXCVR_REG_ES_CONTROL_4,
			     ADXCVR_ES_HOFFSET_STEP(1));
	adxcvr_eyescan_write(st, ADXCVR_REG_ES_CONTROL_5, st->eye->buf_phys);
	adxcvr_eyescan_write(st, ADXCVR_REG_ES_REQ, ADXCVR_ES_REQ);

	do {
		msleep(50 * ((st->eye->prescale & 0x1F) + 1));
		stat = adxcvr_eyescan_read(st, ADXCVR_REG_ES_STATUS);
		if (stat & ADXCVR_ES_STATUS)
			return -EIO;
		stat = adxcvr_eyescan_read(st, ADXCVR_REG_ES_REQ);

	} while (stat & ADXCVR_ES_REQ);

	st->eye->words_available = hsize * ES_VSIZE;

	if (st->xcvr.type == XILINX_XCVR_TYPE_US_GTH4 ||
		st->xcvr.type == XILINX_XCVR_TYPE_US_GTY4) {
		u32 midpoint = ((ES_VSIZE + 1) / 2) * hsize + hsize / 2;
		u64 errors;
		size_t max_elements;

		if (st->lpm_enable) {
			u32 *buf32 = st->eye->buf_virt;
			max_elements = st->eye->bin.size / sizeof(u32);

			if (midpoint >= max_elements)
				return -EINVAL;

			errors = buf32[midpoint] & 0xFFFF;
		} else {
			u64 *buf64 = st->eye->buf_virt;
			max_elements = st->eye->bin.size / sizeof(u64);

			if (midpoint >= max_elements)
				return -EINVAL;

			errors = buf64[midpoint] & 0xFFFF0000FFFF;
		}

		if (errors)
			return -EAGAIN;
	}

	return 0;
}

static void adxcvr_eyescan_stop(struct adxcvr_state *st)
{
	if (xilinx_xcvr_is_versal(st->xcvr.type))
		WRITE_ONCE(st->eye->stop, true);
	else
		adxcvr_eyescan_write(st, ADXCVR_REG_ES_REQ, 0);
}

static bool adxcvr_eyescan_lpm(struct adxcvr_state *st)
{
	if (!(st->versal_caps & ADXCVR_VERSAL_CAPS_LPM))
		return st->lpm_enable;

	return adxcvr_eyescan_read(st, ADXCVR_REG_CONTROL) & ADXCVR_LPM_DFE_N;
}

static int adxcvr_versal_es_hsize(struct adxcvr_state *st, u32 quad, u32 ch,
				  u32 *hsize)
{
	static const u32 hsizes[] = {
		ES_HSIZE_FULL, ES_HSIZE_HALF, ES_HSIZE_QRTR, ES_HSIZE_OCT,
		ES_HSIZE_HEX
	};
	u32 val, div;
	int ret;

	ret = adxcvr_versal_qreg_read(st, quad, ES_VERSAL_CH(ch) +
				      ES_VERSAL_PIPE_CTRL_CFG3_ADDR, &val);
	if (ret)
		return ret;

	div = FIELD_GET(ES_VERSAL_RXOUT_DIV, val);
	if (div >= ARRAY_SIZE(hsizes)) {
		dev_err(st->dev, "Unsupported RXOUT_DIV %u\n", div);
		return -EINVAL;
	}

	*hsize = hsizes[div];

	return 0;
}

static int adxcvr_versal_es_width(struct adxcvr_state *st, u32 quad, u32 ch,
				  u32 *width)
{
	u32 val, bytes;
	int ret;

	ret = adxcvr_versal_qreg_read(st, quad, ES_VERSAL_CH(ch) +
				      ES_VERSAL_RX_PCS_CFG0_ADDR, &val);
	if (ret)
		return ret;

	bytes = 2 << FIELD_GET(ES_VERSAL_RX_INT_DATA_WIDTH, val);
	if (bytes > 8) {
		dev_err(st->dev, "Unsupported RX_INT_DATA_WIDTH\n");
		return -EINVAL;
	}

	*width = bytes * (FIELD_GET(ES_VERSAL_RX_DATA_WIDTH, val) & 1 ? 10 : 8);

	return 0;
}

/*
 * ES_EYE_SCAN_EN powers the eye scan circuitry, which comes up only on a PMA
 * reset after the bit is set; *enabled reports whether it was already set.
 */
static int adxcvr_versal_es_setup(struct adxcvr_state *st, u32 quad, u32 ch,
				  u32 width, bool *enabled)
{
	u32 base = ES_VERSAL_CH(ch);
	u32 val, mask, pos;
	int ret;

	for (unsigned int i = 0; i < 5; i++) {
		ret = adxcvr_versal_qreg_write(st, quad, base +
					       ES_VERSAL_QUAL_MASK_ADDR(i),
					       0xFFFFFFFF);
		if (ret)
			return ret;

		/* Unlike UltraScale, the data is in Sdata[width - 1:0] */
		mask = 0;
		for (unsigned int bit = 0; bit < 32; bit++) {
			pos = i * 32 + bit;
			if (pos >= width)
				mask |= BIT(bit);
		}

		ret = adxcvr_versal_qreg_write(st, quad, base +
					       ES_VERSAL_SDATA_MASK_ADDR(i),
					       mask);
		if (ret)
			return ret;
	}

	ret = adxcvr_versal_qreg_read(st, quad, base + ES_VERSAL_CFG0_ADDR,
				      &val);
	if (ret)
		return ret;

	if (enabled)
		*enabled = val & ES_VERSAL_EYE_SCAN_EN;

	val &= ~ES_VERSAL_CONTROL;
	val |= ES_VERSAL_EYE_SCAN_EN | ES_VERSAL_ERRDET_EN;

	return adxcvr_versal_qreg_write(st, quad, base + ES_VERSAL_CFG0_ADDR,
					val);
}

static void adxcvr_versal_es_setup_lanes(struct adxcvr_state *st)
{
	u32 quad, ch, width;
	int ret;

	if (adxcvr_eyescan_read(st, ADXCVR_REG_STATUS) & ADXCVR_STATUS_PG_N)
		return;

	for (u32 lane = 0; lane < st->num_lanes; lane++) {
		adxcvr_versal_lane_slot(st, lane, &quad, &ch);
		ret = adxcvr_versal_es_width(st, quad, ch, &width);
		if (!ret)
			ret = adxcvr_versal_es_setup(st, quad, ch, width, NULL);
		if (ret) {
			dev_warn(st->dev, "Lane %u: eye scan setup failed (%d)\n",
				 lane, ret);
			return;
		}
	}
}

static int adxcvr_versal_es_wait_idle(struct adxcvr_state *st, u32 quad,
				      u32 ch)
{
	ktime_t timeout = ktime_add_us(ktime_get(), 1000);
	u32 status;
	int ret;

	for (;;) {
		ret = adxcvr_versal_qreg_read(st, quad, ES_VERSAL_CH(ch) +
					      ES_VERSAL_STATUS_ADDR, &status);
		if (ret)
			return ret;

		if (FIELD_GET(ES_VERSAL_STATUS_STATE, status) ==
		    ES_VERSAL_STATE_WAIT)
			return 0;

		if (ktime_after(ktime_get(), timeout)) {
			dev_err(st->dev, "Eye scan did not stop, ES_CONTROL_STATUS 0x%x\n",
				status);
			return -ETIMEDOUT;
		}

		usleep_range(10, 20);
	}
}

static int adxcvr_versal_es_measure(struct adxcvr_state *st, u32 quad,
				    u32 ch, u32 cfg0, u32 cfg16,
				    u64 timeout_ns, unsigned int poll_us,
				    u32 *count)
{
	u32 base = ES_VERSAL_CH(ch);
	ktime_t timeout;
	u32 status;
	int ret;

	if (READ_ONCE(st->eye->stop))
		return -ECANCELED;

	/* Stopping the previous run (END -> WAIT) also moves the offsets */
	ret = adxcvr_versal_qreg_write(st, quad, base + ES_VERSAL_CFG0_ADDR,
				       cfg0);
	if (ret)
		return ret;

	/* Otherwise the poll below can see the END state of the previous run */
	ret = adxcvr_versal_es_wait_idle(st, quad, ch);
	if (ret)
		return ret;

	ret = adxcvr_versal_qreg_write(st, quad, base + ES_VERSAL_CFG16_ADDR,
				       cfg16);
	if (ret)
		return ret;

	ret = adxcvr_versal_qreg_write(st, quad, base + ES_VERSAL_CFG0_ADDR,
				       cfg0 | ES_VERSAL_CONTROL_RUN);
	if (ret)
		return ret;

	timeout = ktime_add_ns(ktime_get(), timeout_ns);
	for (;;) {
		usleep_range(poll_us, 2 * poll_us);

		ret = adxcvr_versal_qreg_read(st, quad,
					      base + ES_VERSAL_STATUS_ADDR,
					      &status);
		if (ret)
			return ret;

		if (FIELD_GET(ES_VERSAL_STATUS, status) ==
		    ES_VERSAL_STATUS_END_DONE)
			break;

		if (READ_ONCE(st->eye->stop))
			return -ECANCELED;

		if (ktime_after(ktime_get(), timeout)) {
			dev_err(st->dev, "Eye scan stuck, ES_CONTROL_STATUS 0x%x\n",
				status);
			return -ETIMEDOUT;
		}
	}

	return adxcvr_versal_qreg_read(st, quad, base + ES_VERSAL_COUNT_ADDR,
				       count);
}

static int adxcvr_versal_eyescan_es(struct adxcvr_state *st, u32 lane)
{
	struct adxcvr_eyescan *eye = st->eye;
	u32 quad, ch, hsize, width, prescale, cfg0, cfg16, vs, count[2];
	u32 orig_cfg0, orig_cfg16;
	unsigned long lane_rate;
	unsigned int idx = 0, poll_us;
	bool dfe = !eye->lpm;
	u32 *buf32 = eye->buf_virt;
	u64 *buf64 = eye->buf_virt;
	u64 dwell_ns, timeout_ns;
	bool enabled;
	int h, v, ut, ret;

	eye->words_available = 0;

	if (lane >= st->num_lanes)
		return -EINVAL;

	if (adxcvr_eyescan_read(st, ADXCVR_REG_STATUS) & ADXCVR_STATUS_PG_N)
		return -ENODEV;

	lane_rate = clk_hw_get_rate(&st->lane_clk_hw);
	if (!lane_rate)
		return -EINVAL;

	adxcvr_versal_lane_slot(st, lane, &quad, &ch);

	ret = adxcvr_versal_es_hsize(st, quad, ch, &hsize);
	if (ret)
		return ret;

	ret = adxcvr_versal_es_width(st, quad, ch, &width);
	if (ret)
		return ret;

	ret = adxcvr_versal_es_setup(st, quad, ch, width, &enabled);
	if (ret)
		return ret;

	if (!enabled) {
		dev_err(st->dev,
			"Lane %u: eye scan was off, it works after the next link reset\n",
			lane);
		return -EAGAIN;
	}

	ret = adxcvr_versal_qreg_read(st, quad, ES_VERSAL_CH(ch) +
				      ES_VERSAL_CFG0_ADDR, &cfg0);
	if (ret)
		return ret;

	ret = adxcvr_versal_qreg_read(st, quad, ES_VERSAL_CH(ch) +
				      ES_VERSAL_CFG16_ADDR, &cfg16);
	if (ret)
		return ret;

	orig_cfg0 = cfg0;
	orig_cfg16 = cfg16;

	prescale = eye->prescale & 0x1F;
	cfg0 &= ~(ES_VERSAL_CONTROL | ES_VERSAL_PRESCALE |
		  ES_VERSAL_HORZ_OFFSET);
	cfg0 |= FIELD_PREP(ES_VERSAL_PRESCALE, prescale);
	cfg16 &= ~(ES_VERSAL_VS_UT_SIGN | ES_VERSAL_VS_RANGE |
		   ES_VERSAL_VS_NEG_DIR | ES_VERSAL_VS_CODE);

	dwell_ns = mul_u64_u32_div((u64)width << (17 + prescale),
				   NSEC_PER_MSEC, lane_rate);
	timeout_ns = 2 * dwell_ns + 10 * NSEC_PER_MSEC;
	poll_us = clamp_t(u64, div_u64(dwell_ns, 16 * NSEC_PER_USEC), 10,
			  10000);

	for (v = -(ES_VSIZE / 2); v <= ES_VSIZE / 2; v++) {
		vs = cfg16 | FIELD_PREP(ES_VERSAL_VS_CODE, abs(v));
		if (v < 0)
			vs |= ES_VERSAL_VS_NEG_DIR;

		for (h = -(int)(hsize / 2); h <= (int)(hsize / 2); h++) {
			/* Bit 11, the phase unification bit, is the sign */
			u32 hcfg0 = cfg0 | FIELD_PREP(ES_VERSAL_HORZ_OFFSET,
						      (u32)h);

			for (ut = 0; ut <= dfe; ut++) {
				u32 ut_vs = ut ? vs | ES_VERSAL_VS_UT_SIGN : vs;

				ret = adxcvr_versal_es_measure(st, quad, ch,
							       hcfg0, ut_vs,
							       timeout_ns,
							       poll_us,
							       &count[ut]);
				if (ret)
					goto out;
			}

			if (dfe)
				buf64[idx++] = (u64)count[1] << 32 | count[0];
			else
				buf32[idx++] = count[0];
		}
	}

	eye->words_available = idx;
out:
	if (adxcvr_versal_qreg_write(st, quad, ES_VERSAL_CH(ch) +
				     ES_VERSAL_CFG0_ADDR, orig_cfg0) ||
	    adxcvr_versal_qreg_write(st, quad, ES_VERSAL_CH(ch) +
				     ES_VERSAL_CFG16_ADDR, orig_cfg16))
		dev_warn(st->dev, "Lane %u: eye scan settings not restored\n",
			 lane);

	return ret;
}

/*
 * AR# 70872: after a PMA reset the eye scan sampler can sit half a UI off the
 * data sampler. On GTYE5 each run of this sequence moves it to the other half,
 * so it is only run when the midpoint has errors.
 */
static int adxcvr_versal_es_realignment(struct adxcvr_state *st, u32 lane)
{
	u32 quad, ch, cfg0, addr;
	int ret, ret2;

	adxcvr_versal_lane_slot(st, lane, &quad, &ch);
	addr = ES_VERSAL_CH(ch) + ES_VERSAL_CFG0_ADDR;

	ret = adxcvr_versal_qreg_read(st, quad, addr, &cfg0);
	if (ret)
		return ret;

	ret = adxcvr_versal_qreg_write(st, quad, addr,
				       (cfg0 & ~ES_VERSAL_HORZ_OFFSET) |
				       FIELD_PREP(ES_VERSAL_HORZ_OFFSET, 0x880));
	if (ret)
		return ret;

	adxcvr_eyescan_write(st, ADXCVR_REG_ES_RESET, BIT(lane));
	ret = adxcvr_versal_qreg_write(st, quad, addr,
				       (cfg0 & ~ES_VERSAL_HORZ_OFFSET) |
				       FIELD_PREP(ES_VERSAL_HORZ_OFFSET, 0x800));
	adxcvr_eyescan_write(st, ADXCVR_REG_ES_RESET, 0);

	ret2 = adxcvr_versal_qreg_write(st, quad, addr, cfg0);

	return ret ? ret : ret2;
}

static bool adxcvr_versal_es_midpoint_errors(struct adxcvr_eyescan *eye)
{
	u32 hsize = eye->words_available / ES_VSIZE;
	u32 midpoint = (ES_VSIZE / 2) * hsize + hsize / 2;

	if (!hsize)
		return false;

	if (eye->lpm)
		return ((u32 *)eye->buf_virt)[midpoint] & ES_VERSAL_ERROR_COUNT;

	return ((u64 *)eye->buf_virt)[midpoint] &
	       ((u64)ES_VERSAL_ERROR_COUNT << 32 | ES_VERSAL_ERROR_COUNT);
}

static void adxcvr_eyescan_work_func(struct work_struct *work)
{
	struct adxcvr_eyescan *eye =
		container_of(work, struct adxcvr_eyescan, work);
	int ret;

	if (xilinx_xcvr_is_versal(eye->st->xcvr.type)) {
		ret = adxcvr_versal_eyescan_es(eye->st, eye->lane);
		if (!ret && adxcvr_versal_es_midpoint_errors(eye)) {
			ret = adxcvr_versal_es_realignment(eye->st, eye->lane);
			if (!ret)
				ret = adxcvr_versal_eyescan_es(eye->st,
							       eye->lane);
		}
	} else {
		ret = adxcvr_eyescan_es(eye->st, eye->lane);
		if (ret == -EAGAIN) {
			adxcvr_eyescan_es_realignment(eye->st, eye->lane);
			ret = adxcvr_eyescan_es(eye->st, eye->lane);
		}
	}

	if (ret && ret != -ECANCELED)
		dev_warn(eye->st->dev, "Eye Scan failed (%d)\n", ret);


	complete_all(&eye->complete);
}

static ssize_t
adxcvr_eyescan_bin_read(struct file *filp, struct kobject *kobj,
		     struct bin_attribute *bin_attr,
		     char *buf, loff_t off, size_t count)
{
	struct adxcvr_state *st;
	struct device *dev;

	dev = container_of(kobj, struct device, kobj);
	st = dev_get_drvdata(dev);

	/* Check if eye scan is enabled and lane is set */
	if (st->eye->lane == -1)
		return -ENODATA;

	if (unlikely(off >= st->eye->bin.size))
		return 0;
	if ((off + count) > st->eye->bin.size)
		count = st->eye->bin.size - off;
	if (unlikely(!count))
		return count;

	if (wait_for_completion_interruptible(&st->eye->complete)) {
		adxcvr_eyescan_stop(st);
		return -EINTR;
	}

	memcpy(buf, st->eye->buf_virt + off, count);

	return count;
}

static ssize_t
adxcvr_eyescan_bin_read_partial(struct file *filp, struct kobject *kobj,
		     struct bin_attribute *bin_attr,
		     char *buf, loff_t off, size_t count)
{
	struct adxcvr_state *st;
	struct device *dev;
	int words_to_read, i = 0;
	size_t len = 0;

	dev = container_of(kobj, struct device, kobj);
	st = dev_get_drvdata(dev);

	if (off)
		return 0;

	/* Check if eye scan is enabled and lane is set */
	if (st->eye->lane == -1)
		return -ENODATA;

	words_to_read = st->eye->words_available - st->eye->words_read;

	if (words_to_read <= 0)
		return 0;

	if (wait_for_completion_interruptible(&st->eye->complete)) {
		adxcvr_eyescan_stop(st);
		return -EINTR;
	}

	if (st->eye->lpm) {
		u32 *buf32 = st->eye->buf_virt;

		do {
			len += scnprintf(buf + len, count - len, "%x,",
					buf32[st->eye->words_read + i++]);
		} while (len < (count - strlen("ffffffff,")) && i < words_to_read);
		buf[len - 1] = '\0';
	} else {
		u64 *buf64 = st->eye->buf_virt;

		do {
			len += scnprintf(buf + len, count - len, "%llx,",
					buf64[st->eye->words_read + i++]);
		} while (len < (count - strlen("ffffffffffffffff,")) && i < words_to_read);
		buf[len - 1] = '\0';
	}

	st->eye->words_read += i;

	return count;
}

static ssize_t adxcvr_eyescan_set_enable(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct adxcvr_state *st = dev_get_drvdata(dev);
	int ret, lane;

	ret = kstrtoint(buf, 0, &lane);
	if (ret)
		return ret;

	if (lane >= 0xFF || lane < 0)
		return -EINVAL;

	if (xilinx_xcvr_is_versal(st->xcvr.type) && lane >= st->num_lanes)
		return -EINVAL;

	st->eye->words_read = 0;

	if (!completion_done(&st->eye->complete)) {
		adxcvr_eyescan_stop(st);
		cancel_work_sync(&st->eye->work);
		complete_all(&st->eye->complete);
	}

	st->eye->lpm = adxcvr_eyescan_lpm(st);
	st->eye->lane = lane;
	WRITE_ONCE(st->eye->stop, false);
	reinit_completion(&st->eye->complete);
	schedule_work(&st->eye->work);

	return count;
}

static ssize_t adxcvr_eyescan_get_enable(struct device *dev,
					   struct device_attribute *attr,
					   char *buf)
{
	struct adxcvr_state *st = dev_get_drvdata(dev);

	if (!completion_done(&st->eye->complete) && (st->eye->lane != -1))
		return -EBUSY;

	return sprintf(buf, "%d\n", st->eye->lane);
}

static DEVICE_ATTR(enable, 0644, adxcvr_eyescan_get_enable,
		   adxcvr_eyescan_set_enable);

static ssize_t adxcvr_eyescan_set_prescale(struct device *dev,
					struct device_attribute *attr,
					const char *buf, size_t count)
{
	struct adxcvr_state *st = dev_get_drvdata(dev);
	int ret;

	ret = kstrtoint(buf, 0,  &st->eye->prescale);
	if (ret)
		return ret;

	return count;
}

static ssize_t adxcvr_eyescan_get_prescale(struct device *dev,
				     struct device_attribute *attr,
				     char *buf)
{
	struct adxcvr_state *st = dev_get_drvdata(dev);

	return sprintf(buf, "%d\n", st->eye->prescale);
}

static DEVICE_ATTR(prescale, 0644, adxcvr_eyescan_get_prescale,
		   adxcvr_eyescan_set_prescale);

static ssize_t adxcvr_eyescan_info_read(struct device *dev,
					struct device_attribute *attr,
					char *buf)
{
	struct adxcvr_state *st = dev_get_drvdata(dev);
	u32 hsize;
	int ret;

	/* Check if eye scan is enabled and lane is set */
	if (st->eye->lane == -1)
		return -ENODATA;

	if (xilinx_xcvr_is_versal(st->xcvr.type)) {
		u32 quad, ch, width;

		if (st->eye->lane >= st->num_lanes)
			return -EINVAL;

		adxcvr_versal_lane_slot(st, st->eye->lane, &quad, &ch);

		ret = adxcvr_versal_es_hsize(st, quad, ch, &hsize);
		if (ret)
			return ret;

		ret = adxcvr_versal_es_width(st, quad, ch, &width);
		if (ret)
			return ret;

		return sprintf(buf, "x%d,y%d CDRDW: %d LPM: %d NL: %d LR: %lu\n",
			       hsize, ES_VSIZE, width, st->eye->lpm,
			       st->num_lanes, clk_hw_get_rate(&st->lane_clk_hw));
	}

	ret = adxcvr_get_eyescan_es_hsize(st, &hsize);
	if (ret < 0)
		return ret;

	return sprintf(buf, "x%d,y%d CDRDW: %d LPM: %d NL: %d LR: %lu\n",
		       hsize, ES_VSIZE, 40, st->lpm_enable,
		       st->num_lanes, st->lane_rate);
}

static DEVICE_ATTR(eyescan_info, 0444, adxcvr_eyescan_info_read, NULL);


static ssize_t adxcvr_eyescan_get_available(struct device *dev,
					   struct device_attribute *attr,
					   char *buf)
{
	struct adxcvr_state *st = dev_get_drvdata(dev);

	if (!completion_done(&st->eye->complete) && (st->eye->lane != -1))
		return -EBUSY;

	return sprintf(buf, "%d\n", st->eye->words_available - st->eye->words_read);
}

static DEVICE_ATTR(eye_data_available, 0444, adxcvr_eyescan_get_available, NULL);

static void adxcvr_eyescan_free_buf(struct adxcvr_state *st)
{
	if (xilinx_xcvr_is_versal(st->xcvr.type))
		vfree(st->eye->buf_virt);
	else
		dma_free_coherent(st->dev, PAGE_ALIGN(st->eye->bin.size),
				  st->eye->buf_virt, st->eye->buf_phys);
}

int adxcvr_eyescan_register(struct adxcvr_state *st)
{
	struct adxcvr_eyescan *eye;
	int ret;

	if (st->tx_enable)
		return 0;

	if (st->xcvr.type == XILINX_XCVR_TYPE_VERSAL_GTME5) {
		dev_info(st->dev, "Eye scan not supported on GTME5\n");
		return 0;
	}

	if (xilinx_xcvr_is_versal(st->xcvr.type) &&
	    !(st->versal_caps & ADXCVR_VERSAL_CAPS_EYESCAN)) {
		dev_info(st->dev, "Eye scan not supported by the HDL core\n");
		return 0;
	}

	eye = devm_kzalloc(st->dev, sizeof(*eye), GFP_KERNEL);
	if (!eye)
		return -ENOMEM;

	st->eye = eye;
	eye->st = st;
	eye->lane = -1;
	eye->lpm = adxcvr_eyescan_lpm(st);

	sysfs_bin_attr_init(&eye->bin);
	eye->bin.attr.name = "eye_data";
	eye->bin.attr.mode = 0444;
	eye->bin.read = adxcvr_eyescan_bin_read;
	eye->bin.size = ES_HSIZE_HEX * ES_VSIZE * sizeof(u64);

	sysfs_bin_attr_init(&eye->bin_partial);
	eye->bin_partial.attr.name = "eye_data_partial";
	eye->bin_partial.attr.mode = 0444;
	eye->bin_partial.read = adxcvr_eyescan_bin_read_partial;
	eye->bin_partial.size = 4095;

	if (xilinx_xcvr_is_versal(st->xcvr.type)) {
		eye->buf_virt = vzalloc(eye->bin.size);
		if (!eye->buf_virt)
			return -ENOMEM;

		adxcvr_versal_es_setup_lanes(st);
	} else {
		eye->buf_virt = dma_alloc_coherent(st->dev,
						   PAGE_ALIGN(eye->bin.size),
						   &eye->buf_phys, GFP_KERNEL);

		if (!eye->buf_virt) {
			dev_err(st->dev, "Not enough dma memory for device\n");
			return -ENOMEM;
		}

		memset(eye->buf_virt, 0, PAGE_ALIGN(eye->bin.size));
	}

	ret = sysfs_create_bin_file(&st->dev->kobj, &eye->bin);
	if (ret) {
		dev_err(st->dev, "Failed to create sysfs bin file\n");
		goto err_dma_free;
	}

	ret = sysfs_create_bin_file(&st->dev->kobj, &eye->bin_partial);
	if (ret) {
		dev_err(st->dev, "Failed to create sysfs bin file\n");
		goto err_dma_free;
	}

	device_create_file(st->dev, &dev_attr_enable);
	device_create_file(st->dev, &dev_attr_prescale);
	device_create_file(st->dev, &dev_attr_eyescan_info);
	device_create_file(st->dev, &dev_attr_eye_data_available);

	INIT_WORK(&eye->work, adxcvr_eyescan_work_func);
	init_completion(&eye->complete);

	return 0;

err_dma_free:
	adxcvr_eyescan_free_buf(st);

	return ret;

}

int adxcvr_eyescan_unregister(struct adxcvr_state *st)
{
	if (!st->eye)
		return 0;

	WRITE_ONCE(st->eye->stop, true);
	cancel_work_sync(&st->eye->work);
	complete_all(&st->eye->complete);

	sysfs_remove_bin_file(&st->dev->kobj, &st->eye->bin);
	sysfs_remove_bin_file(&st->dev->kobj, &st->eye->bin_partial);
	device_remove_file(st->dev, &dev_attr_enable);
	device_remove_file(st->dev, &dev_attr_prescale);
	device_remove_file(st->dev, &dev_attr_eyescan_info);
	device_remove_file(st->dev, &dev_attr_eye_data_available);

	adxcvr_eyescan_free_buf(st);

	return 0;
}
