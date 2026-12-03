// SPDX-License-Identifier: GPL-2.0-only
/*
 * Analog Devices MAX17340 GPIO Driver
 *
 * Copyright (C) 2024-2026 Analog Devices, Inc.
 */

#include <linux/bitmap.h>
#include <linux/gpio/driver.h>
#include <linux/mfd/max17340.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/pinctrl/pinconf-generic.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

struct max17340_gpio {
	struct gpio_chip gc;
	struct max17340_dev *mfd;
	unsigned long dedicated_mask;
};

static int max17340_gpio_get_direction(struct gpio_chip *gc, unsigned int offset)
{
	struct max17340_gpio *gpio = gpiochip_get_data(gc);
	unsigned int val;
	int ret;

	ret = regmap_read(gpio->mfd->regmap_func, MAX17340_GPIO_MODE, &val);
	if (ret)
		return ret;

	val = (val >> (offset * 2)) & MAX17340_GPIO_MODE_MASK;

	switch (val) {
	case MAX17340_GPIO_MODE_INPUT:
		return GPIO_LINE_DIRECTION_IN;
	case MAX17340_GPIO_MODE_DEDICATED:
		/* AGPIO1/2/3 (TH1,TH2,PB) = input, AGPIO4 (ALRT) = output */
		return (offset < 3) ? GPIO_LINE_DIRECTION_IN : GPIO_LINE_DIRECTION_OUT;
	default:
		return GPIO_LINE_DIRECTION_OUT;
	}
}

static int max17340_gpio_direction_input(struct gpio_chip *gc,
					 unsigned int offset)
{
	struct max17340_gpio *gpio = gpiochip_get_data(gc);

	/* GPIO4 (ALRT) doesn't support input mode */
	if (offset == 3)
		return -ENOTSUPP;

	return regmap_update_bits(gpio->mfd->regmap_func, MAX17340_GPIO_MODE,
				  MAX17340_GPIO_MODE_MASK << (offset * 2),
				  MAX17340_GPIO_MODE_INPUT << (offset * 2));
}

static int max17340_gpio_direction_output(struct gpio_chip *gc,
					  unsigned int offset, int value)
{
	struct max17340_gpio *gpio = gpiochip_get_data(gc);
	unsigned int cur;
	u8 mode;
	int ret;

	ret = regmap_update_bits(gpio->mfd->regmap_func, MAX17340_GPIO_DATA,
				 BIT(offset), value ? BIT(offset) : 0);
	if (ret)
		return ret;

	ret = regmap_read(gpio->mfd->regmap_func, MAX17340_GPIO_MODE, &cur);
	if (ret)
		return ret;

	/*
	 * GPIO4 (ALRT) only supports open-drain output. For the others keep
	 * open-drain if it was requested through set_config(), otherwise use
	 * push-pull.
	 */
	cur = (cur >> (offset * 2)) & MAX17340_GPIO_MODE_MASK;
	mode = (offset == 3 || cur == MAX17340_GPIO_MODE_OPENDRAIN) ?
	       MAX17340_GPIO_MODE_OPENDRAIN : MAX17340_GPIO_MODE_PUSHPULL;

	return regmap_update_bits(gpio->mfd->regmap_func, MAX17340_GPIO_MODE,
				  MAX17340_GPIO_MODE_MASK << (offset * 2),
				  mode << (offset * 2));
}

static int max17340_gpio_get(struct gpio_chip *gc, unsigned int offset)
{
	struct max17340_gpio *gpio = gpiochip_get_data(gc);
	unsigned int val;
	int ret;

	ret = regmap_read(gpio->mfd->regmap_func, MAX17340_GPIO_STS, &val);
	if (ret)
		return ret;

	return !!(val & BIT(offset));
}

static void max17340_gpio_set(struct gpio_chip *gc, unsigned int offset,
			      int value)
{
	struct max17340_gpio *gpio = gpiochip_get_data(gc);

	regmap_update_bits(gpio->mfd->regmap_func, MAX17340_GPIO_DATA,
			   BIT(offset), value ? BIT(offset) : 0);
}

static int max17340_gpio_set_config(struct gpio_chip *gc, unsigned int offset,
				    unsigned long config)
{
	struct max17340_gpio *gpio = gpiochip_get_data(gc);
	enum pin_config_param param = pinconf_to_config_param(config);
	u8 mode;

	switch (param) {
	case PIN_CONFIG_DRIVE_OPEN_DRAIN:
		mode = MAX17340_GPIO_MODE_OPENDRAIN;
		break;
	case PIN_CONFIG_DRIVE_PUSH_PULL:
		/* GPIO4 (ALRT) doesn't support push-pull */
		if (offset == 3)
			return -ENOTSUPP;
		mode = MAX17340_GPIO_MODE_PUSHPULL;
		break;
	default:
		return -ENOTSUPP;
	}

	return regmap_update_bits(gpio->mfd->regmap_func, MAX17340_GPIO_MODE,
				  MAX17340_GPIO_MODE_MASK << (offset * 2),
				  mode << (offset * 2));
}

static int max17340_gpio_init_valid_mask(struct gpio_chip *gc,
					 unsigned long *valid_mask,
					 unsigned int ngpios)
{
	struct max17340_gpio *gpio = gpiochip_get_data(gc);

	bitmap_andnot(valid_mask, valid_mask, &gpio->dedicated_mask, ngpios);

	return 0;
}

static int max17340_gpio_parse_dedicated(struct max17340_gpio *gpio)
{
	struct device *dev = gpio->gc.parent;
	u32 pins[MAX17340_NUM_GPIOS];
	int i, num, ret;

	num = device_property_count_u32(dev->parent, "adi,dedicated-pins");
	if (num <= 0)
		return 0;

	if (num > MAX17340_NUM_GPIOS)
		return dev_err_probe(dev, -EINVAL,
				     "Too many adi,dedicated-pins entries\n");

	ret = device_property_read_u32_array(dev->parent, "adi,dedicated-pins",
					     pins, num);
	if (ret)
		return ret;

	for (i = 0; i < num; i++) {
		if (pins[i] >= MAX17340_NUM_GPIOS)
			return dev_err_probe(dev, -EINVAL,
					     "Invalid dedicated pin %u\n", pins[i]);

		ret = regmap_update_bits(gpio->mfd->regmap_func, MAX17340_GPIO_MODE,
					 MAX17340_GPIO_MODE_MASK << (pins[i] * 2),
					 MAX17340_GPIO_MODE_DEDICATED << (pins[i] * 2));
		if (ret)
			return ret;

		__set_bit(pins[i], &gpio->dedicated_mask);
	}

	return 0;
}

static int max17340_gpio_probe(struct platform_device *pdev)
{
	struct max17340_dev *mfd = dev_get_drvdata(pdev->dev.parent);
	struct device *dev = &pdev->dev;
	struct max17340_gpio *gpio;
	int ret;

	if (!mfd)
		return -ENODEV;

	gpio = devm_kzalloc(dev, sizeof(*gpio), GFP_KERNEL);
	if (!gpio)
		return -ENOMEM;

	gpio->mfd = mfd;

	gpio->gc.label = "max17340-gpio";
	gpio->gc.parent = dev;
	gpio->gc.fwnode = dev_fwnode(dev->parent);
	gpio->gc.owner = THIS_MODULE;
	gpio->gc.base = -1;
	gpio->gc.ngpio = MAX17340_NUM_GPIOS;
	gpio->gc.can_sleep = true;
	gpio->gc.get_direction = max17340_gpio_get_direction;
	gpio->gc.direction_input = max17340_gpio_direction_input;
	gpio->gc.direction_output = max17340_gpio_direction_output;
	gpio->gc.get = max17340_gpio_get;
	gpio->gc.set = max17340_gpio_set;
	gpio->gc.set_config = max17340_gpio_set_config;
	gpio->gc.init_valid_mask = max17340_gpio_init_valid_mask;

	ret = max17340_gpio_parse_dedicated(gpio);
	if (ret)
		return ret;

	ret = devm_gpiochip_add_data(dev, &gpio->gc, gpio);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to register GPIO chip\n");

	return 0;
}

static const struct platform_device_id max17340_gpio_id[] = {
	{ "max17340-gpio", },
	{ }
};
MODULE_DEVICE_TABLE(platform, max17340_gpio_id);

static struct platform_driver max17340_gpio_driver = {
	.driver = {
		.name = "max17340-gpio",
	},
	.probe = max17340_gpio_probe,
	.id_table = max17340_gpio_id,
};
module_platform_driver(max17340_gpio_driver);

MODULE_DESCRIPTION("Analog Devices MAX17340 GPIO Driver");
MODULE_LICENSE("GPL");
MODULE_AUTHOR("Joan Na <joan.na@analog.com>");
