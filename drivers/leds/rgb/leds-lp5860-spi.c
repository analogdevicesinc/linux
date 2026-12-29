// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2025 Pengutronix
 *
 * Author: Steffen Trumtrar <kernel@pengutronix.de>
 */

#include <linux/init.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/spi/spi.h>

#include "leds-lp5860.h"

#define LP5860_SPI_WRITE_FLAG BIT(13)

/*
 * The lp5860 uses a rather uncommon SPI data format: The R/W flag is on BIT(5) in the two address
 * bytes; BIT(4) to BIT(0) are don't care. Therefore it has 10 bits for the address and 6 bits for
 * padding the address. The address bytes are sent MSB first. Matching the cores registers to regmap
 * results in write_flag_mask being BIT(13).
 */
static const struct regmap_config lp5860_regmap_config = {
	.name = "lp5860",
	.reg_bits = 10,
	.pad_bits = 6,
	.val_bits = 8,
	.write_flag_mask = LP5860_SPI_WRITE_FLAG,
	.reg_format_endian = REGMAP_ENDIAN_BIG,
	.max_register = LP5860_MAX_REG,
};

static int lp5860_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct regmap *regmap;

	regmap = devm_regmap_init_spi(spi, &lp5860_regmap_config);
	if (IS_ERR(regmap))
		return dev_err_probe(dev, PTR_ERR(regmap),
				     "Failed to initialize regmap.\n");

	return lp5860_device_init(dev, regmap);
}

static void lp5860_remove(struct spi_device *spi)
{
	lp5860_device_remove(&spi->dev);
}

static const struct of_device_id lp5860_of_match[] = {
	{ .compatible = "ti,lp5860" },
	{}
};
MODULE_DEVICE_TABLE(of, lp5860_of_match);

static struct spi_driver lp5860_driver = {
	.driver = {
		.name = "lp5860-spi",
		.of_match_table = lp5860_of_match,
	},
	.probe	= lp5860_probe,
	.remove = lp5860_remove,
};
module_spi_driver(lp5860_driver);

MODULE_AUTHOR("Steffen Trumtrar <kernel@pengutronix.de>");
MODULE_DESCRIPTION("TI LP5860 RGB LED SPI driver");
MODULE_LICENSE("GPL");
