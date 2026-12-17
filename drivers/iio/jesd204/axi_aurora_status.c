// SPDX-License-Identifier: GPL-2.0-only
/*
 * Analog Devices AXI Aurora link status driver
 *
 * Reports the state of an AMD Aurora 64B/66B link and the error count of
 * its PRBS-31 payload checker. The transceivers of the link are handled
 * by the AXI ADXCVR driver in external link owner mode, except on Versal
 * GTM, where the optional gt-quad window gives access to the PRBS checker,
 * loopback and adaptation codes of the quad (AMD AM017).
 *
 * Copyright 2026 Analog Devices Inc.
 */

#include <linux/adi-axi-common.h>
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/kstrtox.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/overflow.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/types.h>

#include <linux/iio/iio.h>
#include <linux/iio/sysfs.h>

#define AXI_AURORA_REG_VERSION			0x00
#define AXI_AURORA_REG_MAGIC			0x0c
#define   AXI_AURORA_MAGIC			0x41555241 /* "AURA" */
#define AXI_AURORA_REG_SYNTH			0x10
#define   AXI_AURORA_SYNTH_NUM_LANES		GENMASK(7, 0)
#define   AXI_AURORA_SYNTH_GT_PRBS		BIT(9)
#define   AXI_AURORA_SYNTH_GT_RECOVERY		BIT(10)
#define AXI_AURORA_REG_STATUS			0x40
#define   AXI_AURORA_STATUS_CHANNEL_UP		BIT(0)
#define   AXI_AURORA_STATUS_GT_PLL_LOCK		BIT(1)
#define   AXI_AURORA_STATUS_MMCM_LOCKED		BIT(2)
#define   AXI_AURORA_STATUS_RX_RESET_DONE	BIT(4)
#define   AXI_AURORA_STATUS_PAYLOAD_LOCKED	BIT(7)
#define AXI_AURORA_REG_LANE_UP			0x44
#define   AXI_AURORA_LANE_UP_MASK		GENMASK(15, 0)
#define AXI_AURORA_REG_SOFT_ERRORS		0x48
#define AXI_AURORA_REG_HARD_ERRORS		0x4c
#define AXI_AURORA_REG_LINK_DROPS		0x50
#define AXI_AURORA_REG_PAYLOAD_ERRORS		0x54
#define AXI_AURORA_REG_PAYLOAD_WORDS_LO		0x58
#define AXI_AURORA_REG_PAYLOAD_WORDS_HI		0x5c
#define AXI_AURORA_REG_GT_RECOVERIES		0x60
#define AXI_AURORA_REG_CONTROL			0x80
#define   AXI_AURORA_CONTROL_PAYLOAD_EN		BIT(4)
#define   AXI_AURORA_CONTROL_GT_PRBS_SEL	GENMASK(15, 12)
#define AXI_AURORA_REG_ACTION			0x84
#define   AXI_AURORA_ACTION_CLEAR_COUNTERS	BIT(0)
#define   AXI_AURORA_ACTION_INJECT_ERROR	BIT(1)
#define   AXI_AURORA_ACTION_GT_PRBS_CNT_RESET	BIT(2)
#define   AXI_AURORA_ACTION_GT_PRBS_FORCE_ERR	BIT(3)

/*
 * Versal GTM quad registers (AMD AM017), as APB3 word addresses of channel
 * 0. Channel N is at +0x100 * N, and the AXI4-Lite window of gt_quad_base
 * maps word address A at byte offset 4 * A.
 */
#define GTM_PRBSERR_CNT_LSB			0x0840 /* latches the next three */
#define GTM_PRBSERR_CNT_MSB			0x0841
#define GTM_RX_CYCLE_CNT_LSB			0x0842
#define GTM_RX_CYCLE_CNT_MSB			0x0843
#define GTM_PRBS_STATUS				0x0844
#define   GTM_PRBS_STATUS_LOCKED		BIT(17)
#define GTM_ADAPT_LOOP_FIRST			0x0887
#define GTM_ADAPT_LOOP_LAST			0x089b
#define GTM_FABRIC_INTF_CFG0			0x0c4c
#define   GTM_LOOPBACK_PIN_EN			BIT(23)
#define GTM_FABRIC_INTF_CFG1			0x0c4d
#define   GTM_A_LOOPBACK			GENMASK(9, 7)
#define GTM_RX_APT_CFG5				0x0c65
#define   GTM_DMON_SEL				GENMASK(20, 17)
#define   GTM_DMON_EN				BIT(16)
#define GTM_RX_APT_CFG53			0x0c95
#define   GTM_DMON_CFG53_CLR			BIT(28)
#define GTM_RX_APT_CFG56			0x0c98
#define   GTM_DMON_CFG56_EN			BIT(17)
#define   GTM_DMON_CFG56_CLR			GENMASK(16, 15)
#define GTM_MAX_LANES				4
#define GTM_ADDR(reg, lane)			(((reg) + 0x100 * (lane)) * 4)
/* Highest channel register used, for the window size check */
#define GTM_WINDOW_MIN				GTM_ADDR(GTM_RX_APT_CFG56 + 1, 3)
/*
 * Bits per RX cycle count, used for the BER. Measured on a VPK180 with an
 * Aurora 64B/66B link (64-bit RX interface): RX_CYCLECNT advances by the
 * lane rate / 80 per second, not by the lane rate / 64.
 */
#define GTM_RX_BITS_PER_CYCLE			80
/*
 * After a GT reset the GTM reset controller rewrites the attribute space
 * (AMD AR 000036642). Stay off the quad registers for this long after the
 * RX reset completes.
 */
#define GTM_SETTLE_TIME				(4 * HZ)

/* Marks the attributes of the optional GT quad, with the lane in [7:0] */
#define AXI_AURORA_GT_ATTR			BIT(31)
#define AXI_AURORA_GT_LANE			GENMASK(7, 0)

struct axi_aurora_status {
	void __iomem *base;
	void __iomem *gt;
	/*
	 * Serializes the payload word snapshot, CONTROL updates and all
	 * access to the GT quad, including the settle state below.
	 */
	struct mutex lock;
	const char *xcvr_label;
	unsigned int gt_lanes;
	bool gt_prbs_ctrl;
	bool gt_recovery;
	bool gt_settling;
	unsigned long gt_settle_start;
	u32 gt_link_drops;
	u32 gt_recoveries;
	bool gt_dmon_on[GTM_MAX_LANES];
};

static const u8 axi_aurora_gt_prbs_lut[] = { 0, 7, 9, 15, 23, 31 };

static u32 axi_aurora_read(struct axi_aurora_status *st, u32 reg)
{
	return ioread32(st->base + reg);
}

static void axi_aurora_write(struct axi_aurora_status *st, u32 reg, u32 val)
{
	iowrite32(val, st->base + reg);
}

static ssize_t axi_aurora_status_bit_show(struct device *dev,
					  struct device_attribute *attr,
					  char *buf)
{
	struct axi_aurora_status *st = iio_priv(dev_to_iio_dev(dev));
	u32 mask = to_iio_dev_attr(attr)->address;

	return sysfs_emit(buf, "%u\n",
			  !!(axi_aurora_read(st, AXI_AURORA_REG_STATUS) & mask));
}

static ssize_t axi_aurora_counter_show(struct device *dev,
				       struct device_attribute *attr, char *buf)
{
	struct axi_aurora_status *st = iio_priv(dev_to_iio_dev(dev));
	u32 reg = to_iio_dev_attr(attr)->address;

	return sysfs_emit(buf, "%u\n", axi_aurora_read(st, reg));
}

static ssize_t axi_aurora_lane_up_mask_show(struct device *dev,
					    struct device_attribute *attr,
					    char *buf)
{
	struct axi_aurora_status *st = iio_priv(dev_to_iio_dev(dev));
	u32 val = axi_aurora_read(st, AXI_AURORA_REG_LANE_UP);

	return sysfs_emit(buf, "%lu\n", FIELD_GET(AXI_AURORA_LANE_UP_MASK, val));
}

static ssize_t axi_aurora_num_lanes_show(struct device *dev,
					 struct device_attribute *attr,
					 char *buf)
{
	struct axi_aurora_status *st = iio_priv(dev_to_iio_dev(dev));
	u32 val = axi_aurora_read(st, AXI_AURORA_REG_SYNTH);

	return sysfs_emit(buf, "%lu\n", FIELD_GET(AXI_AURORA_SYNTH_NUM_LANES, val));
}

static ssize_t axi_aurora_payload_words_show(struct device *dev,
					     struct device_attribute *attr,
					     char *buf)
{
	struct axi_aurora_status *st = iio_priv(dev_to_iio_dev(dev));
	u32 lo, hi;

	/* Reading LO latches HI, so the pair must not be split */
	scoped_guard(mutex, &st->lock) {
		lo = axi_aurora_read(st, AXI_AURORA_REG_PAYLOAD_WORDS_LO);
		hi = axi_aurora_read(st, AXI_AURORA_REG_PAYLOAD_WORDS_HI);
	}

	return sysfs_emit(buf, "%llu\n", ((u64)hi << 32) | lo);
}

static ssize_t axi_aurora_payload_enable_show(struct device *dev,
					      struct device_attribute *attr,
					      char *buf)
{
	struct axi_aurora_status *st = iio_priv(dev_to_iio_dev(dev));
	u32 val = axi_aurora_read(st, AXI_AURORA_REG_CONTROL);

	return sysfs_emit(buf, "%u\n", !!(val & AXI_AURORA_CONTROL_PAYLOAD_EN));
}

static ssize_t axi_aurora_payload_enable_store(struct device *dev,
					       struct device_attribute *attr,
					       const char *buf, size_t len)
{
	struct axi_aurora_status *st = iio_priv(dev_to_iio_dev(dev));
	bool enable;
	u32 val;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	guard(mutex)(&st->lock);
	val = axi_aurora_read(st, AXI_AURORA_REG_CONTROL);
	if (enable)
		val |= AXI_AURORA_CONTROL_PAYLOAD_EN;
	else
		val &= ~AXI_AURORA_CONTROL_PAYLOAD_EN;
	axi_aurora_write(st, AXI_AURORA_REG_CONTROL, val);

	return len;
}

static ssize_t axi_aurora_action_store(struct device *dev,
				       struct device_attribute *attr,
				       const char *buf, size_t len)
{
	struct axi_aurora_status *st = iio_priv(dev_to_iio_dev(dev));
	u32 action = to_iio_dev_attr(attr)->address;
	bool trigger;
	int ret;

	ret = kstrtobool(buf, &trigger);
	if (ret)
		return ret;

	/* The ACTION bits clear themselves */
	if (trigger)
		axi_aurora_write(st, AXI_AURORA_REG_ACTION, action);

	return len;
}

static ssize_t axi_aurora_xcvr_label_show(struct device *dev,
					  struct device_attribute *attr,
					  char *buf)
{
	struct axi_aurora_status *st = iio_priv(dev_to_iio_dev(dev));

	return sysfs_emit(buf, "%s\n", st->xcvr_label);
}

static u32 axi_aurora_gt_read(struct axi_aurora_status *st, u32 reg,
			      unsigned int lane)
{
	return ioread32(st->gt + GTM_ADDR(reg, lane));
}

static void axi_aurora_gt_update(struct axi_aurora_status *st, u32 reg,
				 unsigned int lane, u32 mask, u32 val)
{
	u32 tmp = axi_aurora_gt_read(st, reg, lane);

	iowrite32((tmp & ~mask) | (val & mask), st->gt + GTM_ADDR(reg, lane));
}

static void axi_aurora_gt_settle_restart(struct axi_aurora_status *st)
{
	st->gt_settling = true;
	st->gt_settle_start = jiffies;
	memset(st->gt_dmon_on, 0, sizeof(st->gt_dmon_on));
}

/*
 * Must be called with the lock held. Returns -EAGAIN until the RX reset has
 * been done for GTM_SETTLE_TIME, with no link drop and no GT reset of the
 * HDL core (GT reset recovery, end of a GT PRBS test) in between. Such a
 * reset may come while the link is down and be too short to be seen in the
 * RX reset done status, so its counter is checked as well.
 */
static int axi_aurora_gt_ready(struct axi_aurora_status *st)
{
	u32 status = axi_aurora_read(st, AXI_AURORA_REG_STATUS);
	u32 drops = axi_aurora_read(st, AXI_AURORA_REG_LINK_DROPS);
	u32 recoveries = 0;

	if (st->gt_recovery)
		recoveries = axi_aurora_read(st, AXI_AURORA_REG_GT_RECOVERIES);

	if (!(status & AXI_AURORA_STATUS_RX_RESET_DONE)) {
		st->gt_settling = false;
		return -EAGAIN;
	}

	if (!st->gt_settling || drops != st->gt_link_drops ||
	    recoveries != st->gt_recoveries) {
		st->gt_link_drops = drops;
		st->gt_recoveries = recoveries;
		axi_aurora_gt_settle_restart(st);
		return -EAGAIN;
	}

	if (time_before(jiffies, st->gt_settle_start + GTM_SETTLE_TIME))
		return -EAGAIN;

	return 0;
}

static unsigned int axi_aurora_gt_lane(struct device_attribute *attr)
{
	return FIELD_GET(AXI_AURORA_GT_LANE, to_iio_dev_attr(attr)->address);
}

static ssize_t axi_aurora_gt_loopback_show(struct device *dev,
					   struct device_attribute *attr,
					   char *buf)
{
	struct axi_aurora_status *st = iio_priv(dev_to_iio_dev(dev));
	unsigned int lane = axi_aurora_gt_lane(attr);
	u32 val;
	int ret;

	guard(mutex)(&st->lock);
	ret = axi_aurora_gt_ready(st);
	if (ret)
		return ret;

	/* With LOOPBACK_PIN_EN set, the fabric pins select the mode */
	val = axi_aurora_gt_read(st, GTM_FABRIC_INTF_CFG0, lane);
	if (val & GTM_LOOPBACK_PIN_EN)
		return -ENODATA;

	val = axi_aurora_gt_read(st, GTM_FABRIC_INTF_CFG1, lane);

	return sysfs_emit(buf, "%lu\n", FIELD_GET(GTM_A_LOOPBACK, val));
}

static ssize_t axi_aurora_gt_loopback_store(struct device *dev,
					    struct device_attribute *attr,
					    const char *buf, size_t len)
{
	struct axi_aurora_status *st = iio_priv(dev_to_iio_dev(dev));
	unsigned int lane = axi_aurora_gt_lane(attr);
	unsigned int mode;
	int ret;

	ret = kstrtouint(buf, 0, &mode);
	if (ret)
		return ret;

	if (mode > FIELD_MAX(GTM_A_LOOPBACK))
		return -EINVAL;

	guard(mutex)(&st->lock);
	ret = axi_aurora_gt_ready(st);
	if (ret)
		return ret;

	axi_aurora_gt_update(st, GTM_FABRIC_INTF_CFG1, lane, GTM_A_LOOPBACK,
			     FIELD_PREP(GTM_A_LOOPBACK, mode));
	axi_aurora_gt_update(st, GTM_FABRIC_INTF_CFG0, lane,
			     GTM_LOOPBACK_PIN_EN, 0);
	/* A loopback change may reset the RX path, wait for it again */
	axi_aurora_gt_settle_restart(st);

	return len;
}

static ssize_t axi_aurora_gt_prbs_locked_show(struct device *dev,
					      struct device_attribute *attr,
					      char *buf)
{
	struct axi_aurora_status *st = iio_priv(dev_to_iio_dev(dev));
	unsigned int lane = axi_aurora_gt_lane(attr);
	u32 val;
	int ret;

	guard(mutex)(&st->lock);
	ret = axi_aurora_gt_ready(st);
	if (ret)
		return ret;

	val = axi_aurora_gt_read(st, GTM_PRBS_STATUS, lane);

	return sysfs_emit(buf, "%u\n", !!(val & GTM_PRBS_STATUS_LOCKED));
}

/* Reading the error count LSB latches its MSB and the RX cycle counter */
static int axi_aurora_gt_prbs_counters(struct axi_aurora_status *st,
				       unsigned int lane, u64 *errors,
				       u64 *cycles)
{
	u32 err_lo, err_hi, cyc_lo, cyc_hi;
	int ret;

	guard(mutex)(&st->lock);
	ret = axi_aurora_gt_ready(st);
	if (ret)
		return ret;

	err_lo = axi_aurora_gt_read(st, GTM_PRBSERR_CNT_LSB, lane);
	err_hi = axi_aurora_gt_read(st, GTM_PRBSERR_CNT_MSB, lane);
	cyc_lo = axi_aurora_gt_read(st, GTM_RX_CYCLE_CNT_LSB, lane);
	cyc_hi = axi_aurora_gt_read(st, GTM_RX_CYCLE_CNT_MSB, lane);

	*errors = ((u64)err_hi << 32) | err_lo;
	*cycles = ((u64)cyc_hi << 32) | cyc_lo;

	return 0;
}

static ssize_t axi_aurora_gt_prbs_errors_show(struct device *dev,
					      struct device_attribute *attr,
					      char *buf)
{
	struct axi_aurora_status *st = iio_priv(dev_to_iio_dev(dev));
	u64 errors, cycles;
	int ret;

	ret = axi_aurora_gt_prbs_counters(st, axi_aurora_gt_lane(attr),
					  &errors, &cycles);
	if (ret)
		return ret;

	return sysfs_emit(buf, "%llu\n", errors);
}

static ssize_t axi_aurora_gt_prbs_cycles_show(struct device *dev,
					      struct device_attribute *attr,
					      char *buf)
{
	struct axi_aurora_status *st = iio_priv(dev_to_iio_dev(dev));
	u64 errors, cycles;
	int ret;

	ret = axi_aurora_gt_prbs_counters(st, axi_aurora_gt_lane(attr),
					  &errors, &cycles);
	if (ret)
		return ret;

	return sysfs_emit(buf, "%llu\n", cycles);
}

/* Prints num / den as d.ddde[+-]xx, as there is no floating point here */
static ssize_t axi_aurora_emit_sci(char *buf, u64 num, u64 den)
{
	int exp = 0;
	u32 mant;

	if (!num)
		return sysfs_emit(buf, "0.000e+00\n");

	while (num < den) {
		if (num <= div_u64(U64_MAX, 10))
			num *= 10;
		else
			den = div_u64(den, 10);
		exp--;
	}

	while (div64_u64(num, den) >= 10) {
		if (den <= div_u64(U64_MAX, 10))
			den *= 10;
		else
			num = div_u64(num, 10);
		exp++;
	}

	/* 1 <= num / den < 10, so this is 1000..9999 */
	mant = mul_u64_u64_div_u64(num, 1000, den);

	return sysfs_emit(buf, "%u.%03ue%c%02d\n", mant / 1000, mant % 1000,
			  exp < 0 ? '-' : '+', abs(exp));
}

static ssize_t axi_aurora_gt_prbs_ber_show(struct device *dev,
					   struct device_attribute *attr,
					   char *buf)
{
	struct axi_aurora_status *st = iio_priv(dev_to_iio_dev(dev));
	u64 errors, cycles, bits;
	int ret;

	ret = axi_aurora_gt_prbs_counters(st, axi_aurora_gt_lane(attr),
					  &errors, &cycles);
	if (ret)
		return ret;

	if (!cycles)
		return -ENODATA;

	if (check_mul_overflow(cycles, (u64)GTM_RX_BITS_PER_CYCLE, &bits))
		return -EOVERFLOW;

	return axi_aurora_emit_sci(buf, errors, bits);
}

static ssize_t axi_aurora_gt_eq_codes_show(struct device *dev,
					   struct device_attribute *attr,
					   char *buf)
{
	struct axi_aurora_status *st = iio_priv(dev_to_iio_dev(dev));
	unsigned int lane = axi_aurora_gt_lane(attr);
	ssize_t len = 0;
	u32 reg;
	int ret;

	guard(mutex)(&st->lock);
	ret = axi_aurora_gt_ready(st);
	if (ret)
		return ret;

	/* Digital monitor use mode, AM017. Redone after every GT reset */
	if (!st->gt_dmon_on[lane]) {
		axi_aurora_gt_update(st, GTM_RX_APT_CFG5, lane,
				     GTM_DMON_SEL | GTM_DMON_EN, GTM_DMON_EN);
		axi_aurora_gt_update(st, GTM_RX_APT_CFG53, lane,
				     GTM_DMON_CFG53_CLR, 0);
		axi_aurora_gt_update(st, GTM_RX_APT_CFG56, lane,
				     GTM_DMON_CFG56_EN | GTM_DMON_CFG56_CLR,
				     GTM_DMON_CFG56_EN);
		st->gt_dmon_on[lane] = true;
	}

	for (reg = GTM_ADAPT_LOOP_FIRST; reg <= GTM_ADAPT_LOOP_LAST; reg++)
		len += sysfs_emit_at(buf, len, "%s%08x",
				     reg == GTM_ADAPT_LOOP_FIRST ? "" : " ",
				     axi_aurora_gt_read(st, reg, lane));

	len += sysfs_emit_at(buf, len, "\n");

	return len;
}

static ssize_t axi_aurora_gt_prbs_select_show(struct device *dev,
					      struct device_attribute *attr,
					      char *buf)
{
	struct axi_aurora_status *st = iio_priv(dev_to_iio_dev(dev));
	u32 sel;

	if (!st->gt_prbs_ctrl)
		return -EOPNOTSUPP;

	sel = FIELD_GET(AXI_AURORA_CONTROL_GT_PRBS_SEL,
			axi_aurora_read(st, AXI_AURORA_REG_CONTROL));
	if (sel >= ARRAY_SIZE(axi_aurora_gt_prbs_lut))
		return -EIO;

	return sysfs_emit(buf, "%u\n", axi_aurora_gt_prbs_lut[sel]);
}

static ssize_t axi_aurora_gt_prbs_select_store(struct device *dev,
					       struct device_attribute *attr,
					       const char *buf, size_t len)
{
	struct axi_aurora_status *st = iio_priv(dev_to_iio_dev(dev));
	unsigned int prbs, sel;
	u32 val;
	int ret;

	if (!st->gt_prbs_ctrl)
		return -EOPNOTSUPP;

	ret = kstrtouint(buf, 10, &prbs);
	if (ret)
		return ret;

	for (sel = 0; sel < ARRAY_SIZE(axi_aurora_gt_prbs_lut); sel++)
		if (axi_aurora_gt_prbs_lut[sel] == prbs)
			break;

	if (sel == ARRAY_SIZE(axi_aurora_gt_prbs_lut))
		return -EINVAL;

	guard(mutex)(&st->lock);
	val = axi_aurora_read(st, AXI_AURORA_REG_CONTROL);
	val &= ~AXI_AURORA_CONTROL_GT_PRBS_SEL;
	val |= FIELD_PREP(AXI_AURORA_CONTROL_GT_PRBS_SEL, sel);
	axi_aurora_write(st, AXI_AURORA_REG_CONTROL, val);

	return len;
}

static ssize_t axi_aurora_gt_prbs_action(struct device *dev, u32 action,
					 const char *buf, size_t len)
{
	struct axi_aurora_status *st = iio_priv(dev_to_iio_dev(dev));
	bool trigger;
	int ret;

	if (!st->gt_prbs_ctrl)
		return -EOPNOTSUPP;

	ret = kstrtobool(buf, &trigger);
	if (ret)
		return ret;

	/* Quad wide, the ACTION bits clear themselves */
	if (trigger)
		axi_aurora_write(st, AXI_AURORA_REG_ACTION, action);

	return len;
}

static ssize_t axi_aurora_gt_prbs_counter_reset_store(struct device *dev,
						      struct device_attribute *attr,
						      const char *buf, size_t len)
{
	return axi_aurora_gt_prbs_action(dev, AXI_AURORA_ACTION_GT_PRBS_CNT_RESET,
					 buf, len);
}

static ssize_t axi_aurora_gt_prbs_error_inject_store(struct device *dev,
						     struct device_attribute *attr,
						     const char *buf, size_t len)
{
	return axi_aurora_gt_prbs_action(dev, AXI_AURORA_ACTION_GT_PRBS_FORCE_ERR,
					 buf, len);
}

static IIO_DEVICE_ATTR(channel_up, 0444, axi_aurora_status_bit_show, NULL,
		       AXI_AURORA_STATUS_CHANNEL_UP);
static IIO_DEVICE_ATTR(gt_pll_lock, 0444, axi_aurora_status_bit_show, NULL,
		       AXI_AURORA_STATUS_GT_PLL_LOCK);
static IIO_DEVICE_ATTR(mmcm_locked, 0444, axi_aurora_status_bit_show, NULL,
		       AXI_AURORA_STATUS_MMCM_LOCKED);
static IIO_DEVICE_ATTR(payload_locked, 0444, axi_aurora_status_bit_show, NULL,
		       AXI_AURORA_STATUS_PAYLOAD_LOCKED);
static IIO_DEVICE_ATTR(lane_up_mask, 0444, axi_aurora_lane_up_mask_show, NULL,
		       0);
static IIO_DEVICE_ATTR(soft_errors, 0444, axi_aurora_counter_show, NULL,
		       AXI_AURORA_REG_SOFT_ERRORS);
static IIO_DEVICE_ATTR(hard_errors, 0444, axi_aurora_counter_show, NULL,
		       AXI_AURORA_REG_HARD_ERRORS);
static IIO_DEVICE_ATTR(link_drops, 0444, axi_aurora_counter_show, NULL,
		       AXI_AURORA_REG_LINK_DROPS);
static IIO_DEVICE_ATTR(gt_recoveries, 0444, axi_aurora_counter_show, NULL,
		       AXI_AURORA_REG_GT_RECOVERIES);
static IIO_DEVICE_ATTR(payload_errors, 0444, axi_aurora_counter_show, NULL,
		       AXI_AURORA_REG_PAYLOAD_ERRORS);
static IIO_DEVICE_ATTR(payload_words, 0444, axi_aurora_payload_words_show,
		       NULL, 0);
static IIO_DEVICE_ATTR(num_lanes, 0444, axi_aurora_num_lanes_show, NULL, 0);
static IIO_DEVICE_ATTR(payload_enable, 0644, axi_aurora_payload_enable_show,
		       axi_aurora_payload_enable_store, 0);
static IIO_DEVICE_ATTR(clear_counters, 0200, NULL, axi_aurora_action_store,
		       AXI_AURORA_ACTION_CLEAR_COUNTERS);
static IIO_DEVICE_ATTR(inject_payload_error, 0200, NULL,
		       axi_aurora_action_store, AXI_AURORA_ACTION_INJECT_ERROR);
static IIO_DEVICE_ATTR(xcvr_label, 0444, axi_aurora_xcvr_label_show, NULL, 0);

/*
 * All GT attributes are per lane. The PRBS select, counter reset and error
 * inject controls are quad wide in the HDL core, so every lane's attribute
 * acts on all lanes.
 */
static IIO_DEVICE_ATTR(lane0_gt_loopback, 0644, axi_aurora_gt_loopback_show,
		       axi_aurora_gt_loopback_store, AXI_AURORA_GT_ATTR | 0);
static IIO_DEVICE_ATTR(lane0_gt_prbs_select, 0644, axi_aurora_gt_prbs_select_show,
		       axi_aurora_gt_prbs_select_store, AXI_AURORA_GT_ATTR | 0);
static IIO_DEVICE_ATTR(lane0_gt_prbs_counter_reset, 0200, NULL,
		       axi_aurora_gt_prbs_counter_reset_store, AXI_AURORA_GT_ATTR | 0);
static IIO_DEVICE_ATTR(lane0_gt_prbs_error_inject, 0200, NULL,
		       axi_aurora_gt_prbs_error_inject_store, AXI_AURORA_GT_ATTR | 0);
static IIO_DEVICE_ATTR(lane0_gt_prbs_locked, 0444, axi_aurora_gt_prbs_locked_show,
		       NULL, AXI_AURORA_GT_ATTR | 0);
static IIO_DEVICE_ATTR(lane0_gt_prbs_errors, 0444, axi_aurora_gt_prbs_errors_show,
		       NULL, AXI_AURORA_GT_ATTR | 0);
static IIO_DEVICE_ATTR(lane0_gt_prbs_cycles, 0444, axi_aurora_gt_prbs_cycles_show,
		       NULL, AXI_AURORA_GT_ATTR | 0);
static IIO_DEVICE_ATTR(lane0_gt_prbs_ber, 0444, axi_aurora_gt_prbs_ber_show,
		       NULL, AXI_AURORA_GT_ATTR | 0);
static IIO_DEVICE_ATTR(lane0_gt_eq_codes, 0444, axi_aurora_gt_eq_codes_show,
		       NULL, AXI_AURORA_GT_ATTR | 0);

static IIO_DEVICE_ATTR(lane1_gt_loopback, 0644, axi_aurora_gt_loopback_show,
		       axi_aurora_gt_loopback_store, AXI_AURORA_GT_ATTR | 1);
static IIO_DEVICE_ATTR(lane1_gt_prbs_select, 0644, axi_aurora_gt_prbs_select_show,
		       axi_aurora_gt_prbs_select_store, AXI_AURORA_GT_ATTR | 1);
static IIO_DEVICE_ATTR(lane1_gt_prbs_counter_reset, 0200, NULL,
		       axi_aurora_gt_prbs_counter_reset_store, AXI_AURORA_GT_ATTR | 1);
static IIO_DEVICE_ATTR(lane1_gt_prbs_error_inject, 0200, NULL,
		       axi_aurora_gt_prbs_error_inject_store, AXI_AURORA_GT_ATTR | 1);
static IIO_DEVICE_ATTR(lane1_gt_prbs_locked, 0444, axi_aurora_gt_prbs_locked_show,
		       NULL, AXI_AURORA_GT_ATTR | 1);
static IIO_DEVICE_ATTR(lane1_gt_prbs_errors, 0444, axi_aurora_gt_prbs_errors_show,
		       NULL, AXI_AURORA_GT_ATTR | 1);
static IIO_DEVICE_ATTR(lane1_gt_prbs_cycles, 0444, axi_aurora_gt_prbs_cycles_show,
		       NULL, AXI_AURORA_GT_ATTR | 1);
static IIO_DEVICE_ATTR(lane1_gt_prbs_ber, 0444, axi_aurora_gt_prbs_ber_show,
		       NULL, AXI_AURORA_GT_ATTR | 1);
static IIO_DEVICE_ATTR(lane1_gt_eq_codes, 0444, axi_aurora_gt_eq_codes_show,
		       NULL, AXI_AURORA_GT_ATTR | 1);

static IIO_DEVICE_ATTR(lane2_gt_loopback, 0644, axi_aurora_gt_loopback_show,
		       axi_aurora_gt_loopback_store, AXI_AURORA_GT_ATTR | 2);
static IIO_DEVICE_ATTR(lane2_gt_prbs_select, 0644, axi_aurora_gt_prbs_select_show,
		       axi_aurora_gt_prbs_select_store, AXI_AURORA_GT_ATTR | 2);
static IIO_DEVICE_ATTR(lane2_gt_prbs_counter_reset, 0200, NULL,
		       axi_aurora_gt_prbs_counter_reset_store, AXI_AURORA_GT_ATTR | 2);
static IIO_DEVICE_ATTR(lane2_gt_prbs_error_inject, 0200, NULL,
		       axi_aurora_gt_prbs_error_inject_store, AXI_AURORA_GT_ATTR | 2);
static IIO_DEVICE_ATTR(lane2_gt_prbs_locked, 0444, axi_aurora_gt_prbs_locked_show,
		       NULL, AXI_AURORA_GT_ATTR | 2);
static IIO_DEVICE_ATTR(lane2_gt_prbs_errors, 0444, axi_aurora_gt_prbs_errors_show,
		       NULL, AXI_AURORA_GT_ATTR | 2);
static IIO_DEVICE_ATTR(lane2_gt_prbs_cycles, 0444, axi_aurora_gt_prbs_cycles_show,
		       NULL, AXI_AURORA_GT_ATTR | 2);
static IIO_DEVICE_ATTR(lane2_gt_prbs_ber, 0444, axi_aurora_gt_prbs_ber_show,
		       NULL, AXI_AURORA_GT_ATTR | 2);
static IIO_DEVICE_ATTR(lane2_gt_eq_codes, 0444, axi_aurora_gt_eq_codes_show,
		       NULL, AXI_AURORA_GT_ATTR | 2);

static IIO_DEVICE_ATTR(lane3_gt_loopback, 0644, axi_aurora_gt_loopback_show,
		       axi_aurora_gt_loopback_store, AXI_AURORA_GT_ATTR | 3);
static IIO_DEVICE_ATTR(lane3_gt_prbs_select, 0644, axi_aurora_gt_prbs_select_show,
		       axi_aurora_gt_prbs_select_store, AXI_AURORA_GT_ATTR | 3);
static IIO_DEVICE_ATTR(lane3_gt_prbs_counter_reset, 0200, NULL,
		       axi_aurora_gt_prbs_counter_reset_store, AXI_AURORA_GT_ATTR | 3);
static IIO_DEVICE_ATTR(lane3_gt_prbs_error_inject, 0200, NULL,
		       axi_aurora_gt_prbs_error_inject_store, AXI_AURORA_GT_ATTR | 3);
static IIO_DEVICE_ATTR(lane3_gt_prbs_locked, 0444, axi_aurora_gt_prbs_locked_show,
		       NULL, AXI_AURORA_GT_ATTR | 3);
static IIO_DEVICE_ATTR(lane3_gt_prbs_errors, 0444, axi_aurora_gt_prbs_errors_show,
		       NULL, AXI_AURORA_GT_ATTR | 3);
static IIO_DEVICE_ATTR(lane3_gt_prbs_cycles, 0444, axi_aurora_gt_prbs_cycles_show,
		       NULL, AXI_AURORA_GT_ATTR | 3);
static IIO_DEVICE_ATTR(lane3_gt_prbs_ber, 0444, axi_aurora_gt_prbs_ber_show,
		       NULL, AXI_AURORA_GT_ATTR | 3);
static IIO_DEVICE_ATTR(lane3_gt_eq_codes, 0444, axi_aurora_gt_eq_codes_show,
		       NULL, AXI_AURORA_GT_ATTR | 3);

static struct attribute *axi_aurora_attrs[] = {
	&iio_dev_attr_channel_up.dev_attr.attr,
	&iio_dev_attr_lane_up_mask.dev_attr.attr,
	&iio_dev_attr_gt_pll_lock.dev_attr.attr,
	&iio_dev_attr_mmcm_locked.dev_attr.attr,
	&iio_dev_attr_soft_errors.dev_attr.attr,
	&iio_dev_attr_hard_errors.dev_attr.attr,
	&iio_dev_attr_link_drops.dev_attr.attr,
	&iio_dev_attr_gt_recoveries.dev_attr.attr,
	&iio_dev_attr_payload_errors.dev_attr.attr,
	&iio_dev_attr_payload_words.dev_attr.attr,
	&iio_dev_attr_payload_locked.dev_attr.attr,
	&iio_dev_attr_num_lanes.dev_attr.attr,
	&iio_dev_attr_payload_enable.dev_attr.attr,
	&iio_dev_attr_clear_counters.dev_attr.attr,
	&iio_dev_attr_inject_payload_error.dev_attr.attr,
	&iio_dev_attr_xcvr_label.dev_attr.attr,
	&iio_dev_attr_lane0_gt_loopback.dev_attr.attr,
	&iio_dev_attr_lane0_gt_prbs_select.dev_attr.attr,
	&iio_dev_attr_lane0_gt_prbs_counter_reset.dev_attr.attr,
	&iio_dev_attr_lane0_gt_prbs_error_inject.dev_attr.attr,
	&iio_dev_attr_lane0_gt_prbs_locked.dev_attr.attr,
	&iio_dev_attr_lane0_gt_prbs_errors.dev_attr.attr,
	&iio_dev_attr_lane0_gt_prbs_cycles.dev_attr.attr,
	&iio_dev_attr_lane0_gt_prbs_ber.dev_attr.attr,
	&iio_dev_attr_lane0_gt_eq_codes.dev_attr.attr,
	&iio_dev_attr_lane1_gt_loopback.dev_attr.attr,
	&iio_dev_attr_lane1_gt_prbs_select.dev_attr.attr,
	&iio_dev_attr_lane1_gt_prbs_counter_reset.dev_attr.attr,
	&iio_dev_attr_lane1_gt_prbs_error_inject.dev_attr.attr,
	&iio_dev_attr_lane1_gt_prbs_locked.dev_attr.attr,
	&iio_dev_attr_lane1_gt_prbs_errors.dev_attr.attr,
	&iio_dev_attr_lane1_gt_prbs_cycles.dev_attr.attr,
	&iio_dev_attr_lane1_gt_prbs_ber.dev_attr.attr,
	&iio_dev_attr_lane1_gt_eq_codes.dev_attr.attr,
	&iio_dev_attr_lane2_gt_loopback.dev_attr.attr,
	&iio_dev_attr_lane2_gt_prbs_select.dev_attr.attr,
	&iio_dev_attr_lane2_gt_prbs_counter_reset.dev_attr.attr,
	&iio_dev_attr_lane2_gt_prbs_error_inject.dev_attr.attr,
	&iio_dev_attr_lane2_gt_prbs_locked.dev_attr.attr,
	&iio_dev_attr_lane2_gt_prbs_errors.dev_attr.attr,
	&iio_dev_attr_lane2_gt_prbs_cycles.dev_attr.attr,
	&iio_dev_attr_lane2_gt_prbs_ber.dev_attr.attr,
	&iio_dev_attr_lane2_gt_eq_codes.dev_attr.attr,
	&iio_dev_attr_lane3_gt_loopback.dev_attr.attr,
	&iio_dev_attr_lane3_gt_prbs_select.dev_attr.attr,
	&iio_dev_attr_lane3_gt_prbs_counter_reset.dev_attr.attr,
	&iio_dev_attr_lane3_gt_prbs_error_inject.dev_attr.attr,
	&iio_dev_attr_lane3_gt_prbs_locked.dev_attr.attr,
	&iio_dev_attr_lane3_gt_prbs_errors.dev_attr.attr,
	&iio_dev_attr_lane3_gt_prbs_cycles.dev_attr.attr,
	&iio_dev_attr_lane3_gt_prbs_ber.dev_attr.attr,
	&iio_dev_attr_lane3_gt_eq_codes.dev_attr.attr,
	NULL
};

static umode_t axi_aurora_attr_is_visible(struct kobject *kobj,
					  struct attribute *attr, int n)
{
	struct axi_aurora_status *st = iio_priv(dev_to_iio_dev(kobj_to_dev(kobj)));
	struct device_attribute *dattr;
	unsigned int i;
	u64 address;

	if (attr == &iio_dev_attr_xcvr_label.dev_attr.attr && !st->xcvr_label)
		return 0;

	/* pma_init pulses of the core's GT reset recovery, if built in */
	if (attr == &iio_dev_attr_gt_recoveries.dev_attr.attr &&
	    !(axi_aurora_read(st, AXI_AURORA_REG_SYNTH) &
	      AXI_AURORA_SYNTH_GT_RECOVERY))
		return 0;

	/*
	 * The IIO core adds its own attributes, such as name, to this group.
	 * Only the ones of this driver are IIO device attributes.
	 */
	for (i = 0; axi_aurora_attrs[i]; i++)
		if (axi_aurora_attrs[i] == attr)
			break;

	if (!axi_aurora_attrs[i])
		return attr->mode;

	dattr = container_of(attr, struct device_attribute, attr);
	address = to_iio_dev_attr(dattr)->address;
	if (!(address & AXI_AURORA_GT_ATTR))
		return attr->mode;

	if (!st->gt)
		return 0;

	if (FIELD_GET(AXI_AURORA_GT_LANE, address) >= st->gt_lanes)
		return 0;

	return attr->mode;
}

static const struct attribute_group axi_aurora_attr_group = {
	.attrs = axi_aurora_attrs,
	.is_visible = axi_aurora_attr_is_visible,
};

static const struct iio_info axi_aurora_info = {
	.attrs = &axi_aurora_attr_group,
};

static int axi_aurora_get_xcvr_label(struct device *dev,
				     struct axi_aurora_status *st)
{
	struct fwnode_handle *xcvr;
	int ret;

	xcvr = fwnode_find_reference(dev_fwnode(dev), "adi,xcvr", 0);
	if (IS_ERR(xcvr)) {
		if (PTR_ERR(xcvr) == -ENOENT)
			return 0;
		return dev_err_probe(dev, PTR_ERR(xcvr),
				     "invalid adi,xcvr reference\n");
	}

	ret = fwnode_property_read_string(xcvr, "label", &st->xcvr_label);
	if (ret)
		st->xcvr_label = devm_kasprintf(dev, GFP_KERNEL, "%pfwP", xcvr);
	else
		st->xcvr_label = devm_kstrdup_const(dev, st->xcvr_label,
						    GFP_KERNEL);
	fwnode_handle_put(xcvr);

	return st->xcvr_label ? 0 : -ENOMEM;
}

static int axi_aurora_gt_init(struct platform_device *pdev,
			      struct axi_aurora_status *st)
{
	struct device *dev = &pdev->dev;
	struct resource *res;
	u32 synth;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "gt-quad");
	if (!res)
		return 0;

	if (device_property_match_string(dev, "adi,gt-type", "gtm") < 0)
		return dev_err_probe(dev, -EINVAL,
				     "gt-quad needs adi,gt-type = \"gtm\"\n");

	if (resource_size(res) < GTM_WINDOW_MIN)
		return dev_err_probe(dev, -EINVAL, "gt-quad window too small\n");

	st->gt = devm_ioremap_resource(dev, res);
	if (IS_ERR(st->gt))
		return PTR_ERR(st->gt);

	synth = axi_aurora_read(st, AXI_AURORA_REG_SYNTH);
	st->gt_lanes = min_t(unsigned int, GTM_MAX_LANES,
			     FIELD_GET(AXI_AURORA_SYNTH_NUM_LANES, synth));
	st->gt_prbs_ctrl = !!(synth & AXI_AURORA_SYNTH_GT_PRBS);
	st->gt_recovery = !!(synth & AXI_AURORA_SYNTH_GT_RECOVERY);

	return 0;
}

static int axi_aurora_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct axi_aurora_status *st;
	struct iio_dev *indio_dev;
	struct clk *clk;
	u32 version;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*st));
	if (!indio_dev)
		return -ENOMEM;

	st = iio_priv(indio_dev);

	st->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(st->base))
		return PTR_ERR(st->base);

	/* Keep the AXI interface clock running while the device is bound */
	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk),
				     "failed to enable the AXI clock\n");

	if (axi_aurora_read(st, AXI_AURORA_REG_MAGIC) != AXI_AURORA_MAGIC)
		return dev_err_probe(dev, -ENODEV, "no AXI Aurora status core found\n");

	version = axi_aurora_read(st, AXI_AURORA_REG_VERSION);
	if (ADI_AXI_PCORE_VER_MAJOR(version) != 1)
		return dev_err_probe(dev, -ENODEV,
				     "unsupported core version %u.%.2u.%c\n",
				     ADI_AXI_PCORE_VER_MAJOR(version),
				     ADI_AXI_PCORE_VER_MINOR(version),
				     ADI_AXI_PCORE_VER_PATCH(version));

	ret = devm_mutex_init(dev, &st->lock);
	if (ret)
		return ret;

	ret = axi_aurora_get_xcvr_label(dev, st);
	if (ret)
		return ret;

	ret = axi_aurora_gt_init(pdev, st);
	if (ret)
		return ret;

	indio_dev->name = "axi-aurora-status";
	indio_dev->info = &axi_aurora_info;
	indio_dev->modes = INDIO_DIRECT_MODE;

	ret = devm_iio_device_register(dev, indio_dev);
	if (ret)
		return ret;

	dev_info(dev, "AXI Aurora status (%u.%.2u.%c), %lu lane(s)\n",
		 ADI_AXI_PCORE_VER_MAJOR(version),
		 ADI_AXI_PCORE_VER_MINOR(version),
		 ADI_AXI_PCORE_VER_PATCH(version),
		 FIELD_GET(AXI_AURORA_SYNTH_NUM_LANES,
			   axi_aurora_read(st, AXI_AURORA_REG_SYNTH)));

	return 0;
}

static const struct of_device_id axi_aurora_of_match[] = {
	{ .compatible = "adi,axi-aurora-status-1.0" },
	{ }
};
MODULE_DEVICE_TABLE(of, axi_aurora_of_match);

static struct platform_driver axi_aurora_driver = {
	.driver = {
		.name = "axi-aurora-status",
		.of_match_table = axi_aurora_of_match,
	},
	.probe = axi_aurora_probe,
};
module_platform_driver(axi_aurora_driver);

MODULE_AUTHOR("Travis F. Collins <travis.collins@analog.com>");
MODULE_DESCRIPTION("Analog Devices AXI Aurora link status driver");
MODULE_LICENSE("GPL");
