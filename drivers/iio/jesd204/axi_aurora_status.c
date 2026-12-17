// SPDX-License-Identifier: GPL-2.0-only
/*
 * Analog Devices AXI Aurora link status driver
 *
 * Reports the state of an AMD Aurora 64B/66B link and the error count of
 * its PRBS-31 payload checker. The transceivers of the link are handled
 * by the AXI ADXCVR driver in external link owner mode.
 *
 * Copyright 2026 Analog Devices Inc.
 */

#include <linux/adi-axi-common.h>
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/kstrtox.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/sysfs.h>
#include <linux/types.h>

#include <linux/iio/iio.h>
#include <linux/iio/sysfs.h>

#define AXI_AURORA_REG_VERSION			0x00
#define AXI_AURORA_REG_MAGIC			0x0c
#define   AXI_AURORA_MAGIC			0x41555241 /* "AURA" */
#define AXI_AURORA_REG_SYNTH			0x10
#define   AXI_AURORA_SYNTH_NUM_LANES		GENMASK(7, 0)
#define AXI_AURORA_REG_STATUS			0x40
#define   AXI_AURORA_STATUS_CHANNEL_UP		BIT(0)
#define   AXI_AURORA_STATUS_GT_PLL_LOCK		BIT(1)
#define   AXI_AURORA_STATUS_MMCM_LOCKED		BIT(2)
#define   AXI_AURORA_STATUS_PAYLOAD_LOCKED	BIT(7)
#define AXI_AURORA_REG_LANE_UP			0x44
#define   AXI_AURORA_LANE_UP_MASK		GENMASK(15, 0)
#define AXI_AURORA_REG_SOFT_ERRORS		0x48
#define AXI_AURORA_REG_HARD_ERRORS		0x4c
#define AXI_AURORA_REG_LINK_DROPS		0x50
#define AXI_AURORA_REG_PAYLOAD_ERRORS		0x54
#define AXI_AURORA_REG_PAYLOAD_WORDS_LO		0x58
#define AXI_AURORA_REG_PAYLOAD_WORDS_HI		0x5c
#define AXI_AURORA_REG_CONTROL			0x80
#define   AXI_AURORA_CONTROL_PAYLOAD_EN		BIT(4)
#define AXI_AURORA_REG_ACTION			0x84
#define   AXI_AURORA_ACTION_CLEAR_COUNTERS	BIT(0)
#define   AXI_AURORA_ACTION_INJECT_ERROR	BIT(1)

struct axi_aurora_status {
	void __iomem *base;
	/* Serializes the payload word snapshot and CONTROL updates */
	struct mutex lock;
	const char *xcvr_label;
};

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

static struct attribute *axi_aurora_attrs[] = {
	&iio_dev_attr_channel_up.dev_attr.attr,
	&iio_dev_attr_lane_up_mask.dev_attr.attr,
	&iio_dev_attr_gt_pll_lock.dev_attr.attr,
	&iio_dev_attr_mmcm_locked.dev_attr.attr,
	&iio_dev_attr_soft_errors.dev_attr.attr,
	&iio_dev_attr_hard_errors.dev_attr.attr,
	&iio_dev_attr_link_drops.dev_attr.attr,
	&iio_dev_attr_payload_errors.dev_attr.attr,
	&iio_dev_attr_payload_words.dev_attr.attr,
	&iio_dev_attr_payload_locked.dev_attr.attr,
	&iio_dev_attr_num_lanes.dev_attr.attr,
	&iio_dev_attr_payload_enable.dev_attr.attr,
	&iio_dev_attr_clear_counters.dev_attr.attr,
	&iio_dev_attr_inject_payload_error.dev_attr.attr,
	&iio_dev_attr_xcvr_label.dev_attr.attr,
	NULL
};

static umode_t axi_aurora_attr_is_visible(struct kobject *kobj,
					  struct attribute *attr, int n)
{
	struct axi_aurora_status *st = iio_priv(dev_to_iio_dev(kobj_to_dev(kobj)));

	if (attr == &iio_dev_attr_xcvr_label.dev_attr.attr && !st->xcvr_label)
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
