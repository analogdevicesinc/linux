// SPDX-License-Identifier: GPL-2.0
/*
 * ADRV9104 RF Transceiver - FW interface
 *
 * Copyright 2026 Analog Devices Inc.
 */
#include <linux/cleanup.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/gpio/consumer.h>
#include <linux/property.h>
#include <linux/types.h>

#include "adrv9104.h"

static struct gpio_desc *devm_fwnode_gpiod_get_optional(struct device *dev,
							struct fwnode_handle *fwnode,
							const char *con_id, enum gpiod_flags flags,
							const char *label)
{
	struct gpio_desc *desc;

	desc = devm_fwnode_gpiod_get(dev, fwnode, con_id, flags, label);
	if (IS_ERR(desc) && PTR_ERR(desc) == -ENOENT)
		return NULL;

	return desc;
}

static int adrv9104_parse_rx_chan(struct adrv9104_rf_phy *phy, struct adrv9104_rx *rx,
				  const char *fw_node)
{
	struct fwnode_handle *child __free(fwnode_handle) = device_get_named_child_node(phy->dev,
											fw_node);
	if (!child)
		return 0;

	rx->channel.ensm = devm_fwnode_gpiod_get_optional(phy->dev, child, "enable",
							  GPIOD_OUT_LOW, "rx-enable");
	if (IS_ERR(rx->channel.ensm))
		return PTR_ERR(rx->channel.ensm);

	if (!fwnode_property_present(child, "adi,carrier-hz"))
		return 0;

	return fwnode_property_read_u64(child, "adi,carrier-hz", &rx->channel.carrier_hz);
}

static int adrv9104_parse_tx_chan(struct adrv9104_rf_phy *phy)
{
	struct adrv9104_tx *tx = &phy->tx_channel;

	struct fwnode_handle *child __free(fwnode_handle) = device_get_named_child_node(phy->dev,
											"adi,tx");
	if (!child)
		return 0;

	tx->channel.ensm = devm_fwnode_gpiod_get_optional(phy->dev, child, "enable",
							  GPIOD_OUT_LOW, "tx-enable");
	if (IS_ERR(tx->channel.ensm))
		return PTR_ERR(tx->channel.ensm);

	tx->dac_boost_en = fwnode_property_read_bool(child, "adi,dac-full-scale-boost");

	if (!fwnode_property_present(child, "adi,carrier-hz"))
		return 0;

	return fwnode_property_read_u64(child, "adi,carrier-hz", &tx->channel.carrier_hz);
}

static const char * const adrv9104_rx_fw_node[] = {
	"adi,rx1",
	"adi,rx2",
};

int adrv9104_fw_parse(struct adrv9104_rf_phy *phy)
{
	int ret;

	phy->rerun_calls = device_property_read_bool(phy->dev, "adi,rerun-calls-on-lo-retune");

	ret = adrv9104_parse_tx_chan(phy);
	if (ret)
		return ret;

	static_assert(ARRAY_SIZE(adrv9104_rx_fw_node) == ARRAY_SIZE(phy->rx_channels));
	for (unsigned int i = 0; i < ARRAY_SIZE(adrv9104_rx_fw_node); i++) {
		ret = adrv9104_parse_rx_chan(phy, &phy->rx_channels[i], adrv9104_rx_fw_node[i]);
		if (ret)
			return ret;
	}

	return 0;
}
