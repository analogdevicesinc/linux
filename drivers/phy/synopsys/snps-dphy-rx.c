// SPDX-License-Identifier: GPL-2.0-only
/*
 * Synopsys D-PHY RX frequency table and configuration
 *
 * Copyright (C) 2026 Alif Semiconductor
 * Author: Yogender Kumar Arya <yogender.kumar@alifsemi.com>
 */

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/types.h>
#include <linux/phy/phy.h>
#include "snps-dphy-priv.h"

static const struct snps_dphy_freq_range frequency_range[] = {
	{80,   0x00, 0x1e9, 21,  17, 15, 10},
	{90,   0x10, 0x1e9, 23,  17, 16, 10},
	{100,  0x20, 0x1e9, 22,  17, 16, 10},
	{110,  0x30, 0x1e9, 25,  18, 17, 11},
	{120,  0x01, 0x1e9, 26,  20, 18, 11},
	{130,  0x11, 0x1e9, 27,  19, 19, 11},
	{140,  0x21, 0x1e9, 27,  19, 19, 11},
	{150,  0x31, 0x1e9, 28,  20, 20, 12},
	{160,  0x02, 0x1e9, 30,  21, 22, 13},
	{170,  0x12, 0x1e9, 30,  21, 23, 13},
	{180,  0x22, 0x1e9, 31,  21, 23, 13},
	{190,  0x32, 0x1e9, 32,  22, 24, 13},
	{205,  0x03, 0x1e9, 35,  22, 25, 13},
	{220,  0x13, 0x1e9, 37,  26, 27, 15},
	{235,  0x23, 0x1e9, 38,  28, 27, 16},
	{250,  0x33, 0x1e9, 41,  29, 30, 17},
	{275,  0x04, 0x1e9, 43,  29, 32, 18},
	{300,  0x14, 0x1e9, 45,  32, 35, 19},
	{325,  0x25, 0x1e9, 48,  33, 36, 18},
	{350,  0x35, 0x1e9, 51,  35, 40, 20},
	{400,  0x05, 0x1e9, 59,  37, 44, 21},
	{450,  0x16, 0x1e9, 65,  40, 49, 23},
	{500,  0x26, 0x1e9, 71,  41, 54, 24},
	{550,  0x37, 0x1e9, 77,  44, 57, 26},
	{600,  0x07, 0x1e9, 82,  46, 64, 27},
	{650,  0x18, 0x1e9, 87,  48, 67, 28},
	{700,  0x28, 0x1e9, 94,  52, 71, 29},
	{750,  0x39, 0x1e9, 99,  52, 75, 31},
	{800,  0x09, 0x1e9, 105, 55, 82, 32},
	{850,  0x19, 0x1e9, 110, 58, 85, 32},
	{900,  0x29, 0x1e9, 115, 58, 88, 35},
	{950,  0x3a, 0x1e9, 120, 62, 93, 36},
	{1000, 0x0a, 0x1e9, 128, 63, 99, 38},
	{1050, 0x1a, 0x1e9, 132, 65, 102, 38},
	{1100, 0x2a, 0x1e9, 138, 67, 106, 39},
	{1150, 0x3b, 0x1e9, 146, 69, 112, 42},
	{1200, 0x0b, 0x1e9, 151, 71, 117, 43},
	{1250, 0x1b, 0x1e9, 153, 74, 120, 45},
	{1300, 0x2b, 0x1e9, 160, 73, 124, 46},
	{1350, 0x3c, 0x1e9, 165, 76, 130, 47},
	{1400, 0x0c, 0x1e9, 172, 78, 134, 49},
	{1450, 0x1c, 0x1e9, 177, 80, 138, 49},
	{1500, 0x2c, 0x1e9, 183, 81, 143, 52},
	{1550, 0x3d, 0x10f, 191, 84, 147, 52},
	{1600, 0x0d, 0x118, 194, 85, 152, 52},
	{1650, 0x1d, 0x121, 201, 86, 155, 53},
	{1700, 0x2e, 0x12a, 208, 88, 161, 53},
	{1750, 0x3e, 0x132, 212, 89, 165, 53},
	{1800, 0x0e, 0x13b, 220, 90, 171, 54},
	{1850, 0x1e, 0x144, 223, 92, 175, 54},
	{1900, 0x2f, 0x14d, 231, 91, 180, 55},
	{1950, 0x3f, 0x155, 236, 95, 185, 56},
	{2000, 0x0f, 0x15e, 243, 97, 190, 56},
	{2050, 0x40, 0x167, 248, 99, 194, 58},
	{2100, 0x41, 0x170, 252, 100, 199, 59},
	{2150, 0x42, 0x178, 259, 102, 204, 61},
	{2200, 0x43, 0x181, 266, 105, 210, 62},
	{2250, 0x44, 0x18a, 269, 109, 213, 63},
	{2300, 0x45, 0x193, 272, 109, 217, 65},
	{2350, 0x46, 0x19b, 281, 112, 225, 66},
	{2400, 0x47, 0x1a4, 283, 115, 226, 66},
	{2450, 0x48, 0x1ad, 282, 115, 226, 67},
	{2500, 0x49, 0x1e9, 281, 118, 227, 67},
};

const struct snps_dphy_freq_range *dphy_configuration(struct phy *phy, u64 mbps)
{
	struct snps_dphy *dphy = phy_get_drvdata(phy);
	int i;

	for (i = 0; i < ARRAY_SIZE(frequency_range) &&
	     (frequency_range[i].bitrate < mbps); i++)
		;

	if (i == ARRAY_SIZE(frequency_range)) {
		dev_err(dphy->dev, "unsupported frequency requested\n");
		return NULL;
	}

	return &frequency_range[i];
}

EXPORT_SYMBOL_GPL(dphy_configuration);

MODULE_DESCRIPTION("Synopsys D-PHY RX frequency table");
MODULE_LICENSE("GPL");
