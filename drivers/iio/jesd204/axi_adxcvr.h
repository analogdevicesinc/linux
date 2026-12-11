/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * ADI AXI-ADXCVR Module
 *
 * Copyright 2016-2026 Analog Devices Inc.
 *
 * https://wiki.analog.com/resources/fpga/docs/axi_adxcvr
 */

#ifndef AXI_ADXCVR_H_
#define AXI_ADXCVR_H_

#include <linux/adi-axi-common.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/mutex.h>
#include <linux/jesd204/jesd204.h>

#include "xilinx_transceiver.h"

#define ADXCVR_REG_RESETN		0x0010
#define ADXCVR_RESETN			(1 << 0)
#define ADXCVR_BUFSTATUS_RST	(1 << 1)

#define ADXCVR_REG_STATUS		0x0014
#define ADXCVR_STATUS			(1 << 0)
#define ADXCVR_STATUS_PLL_LOCK_N	BIT(4)
#define ADXCVR_STATUS_PG_N		BIT(7)

#define ADXCVR_REG_CONTROL		0x0020
#define ADXCVR_LPM_DFE_N		(1 << 12)
#define ADXCVR_RATE(x)			(((x) & 0x7) << 8)
#define ADXCVR_RATE_MASK		GENMASK(10, 8)
#define ADXCVR_SYSCLK_SEL(x)		(((x) & 0x3) << 4)
#define ADXCVR_OUTCLK_SEL(x)		(((x) & 0x7) << 0)

#define ADXCVR_REG_SYNTH		0x24

#define ADXCVR_REG_SYNTH_VERSAL		0x0028
#define ADXCVR_NUM_RATES_MASK		GENMASK(3, 0)
#define ADXCVR_NUM_QUADS_MASK		GENMASK(11, 8)
#define ADXCVR_VERSAL_CAPS_EYESCAN	BIT(16)
#define ADXCVR_VERSAL_CAPS_LPM		BIT(17)
#define ADXCVR_VERSAL_CAPS_PRBS		BIT(18)

#define ADXCVR_REG_DRP_SEL(x)		(0x0040 + (x))

#define ADXCVR_REG_DRP_CTRL(x)		(0x0044 + (x))
#define ADXCVR_DRP_CTRL_WR		(1 << 28)
#define ADXCVR_DRP_CTRL_ADDR(x)		(((x) & 0xFFF) << 16)
#define ADXCVR_DRP_CTRL_WDATA(x)	(((x) & 0xFFFF) << 0)

#define ADXCVR_REG_DRP_STATUS(x)	(0x0048 + (x))
#define ADXCVR_DRP_STATUS_BUSY		(1 << 16)
#define ADXCVR_DRP_STATUS_RDATA(x)	(((x) & 0xFFFF) << 0)

#define ADXCVR_REG_QREG_SEL		0x004C
#define ADXCVR_REG_QREG_CTRL		0x0050
#define ADXCVR_QREG_CTRL_WR		BIT(28)
#define ADXCVR_QREG_CTRL_ADDR		GENMASK(15, 0)
#define ADXCVR_REG_QREG_WDATA		0x0054
#define ADXCVR_REG_QREG_STATUS		0x0058
#define ADXCVR_QREG_STATUS_SLVERR	BIT(17)
#define ADXCVR_QREG_STATUS_BUSY		BIT(16)
#define ADXCVR_REG_QREG_RDATA		0x005C

#define ADXCVR_VERSAL_CH(ch)		((ch) * 0x100)
#define ADXCVR_VERSAL_PRBSERR_LSB	0x085c
#define ADXCVR_VERSAL_PRBSERR_MSB	0x085d
#define ADXCVR_VERSAL_TX_CRC_CFG0	0x0c58
#define ADXCVR_VERSAL_GTY_TXPRBSFORCEERR	BIT(7)
#define ADXCVR_VERSAL_CHL_RSV_CFG1	0x0c62
#define ADXCVR_VERSAL_GTYP_TXPRBSFORCEERR	BIT(5)
#define ADXCVR_VERSAL_TX_PCS_CFG1	0x0c78
#define ADXCVR_VERSAL_TX_PRBS_FORCE_EDGE	BIT(31)

#define ADXCVR_DRP_PORT_ADDR_COMMON	0x00
#define ADXCVR_DRP_PORT_ADDR_CHANNEL	0x20

#define ADXCVR_DRP_PORT_COMMON(x)	(x)
#define ADXCVR_DRP_PORT_CHANNEL(x)	(0x100 + (x))

#define ADXCVR_REG_REG_PRBS_CNTRL	0x0180
#define ADXCVR_PRBSEL(x)		(((x) & 0xF) << 0)
#define ADXCVR_PRBS_CNT_RESET		BIT(8)
#define ADXCVR_PRBS_FORCE_ERR		BIT(16)

#define ADXCVR_REG_REG_PRBS_STATUS	0x0184
#define ADXCVR_PRBS_ERR(x)		((x) & BIT(8))
#define ADXCVR_PRBS_LOCKED(x)		((x) & BIT(0))

#define ADXCVR_VERSAL_MAX_RATES		8
#define ADXCVR_REG_RATE_TABLE(n)	(0x01C0 + (n) * 4)
#define ADXCVR_REG_REF_CLK_KHZ		0x01E0
#define ADXCVR_REG_LANE_SLOTS(n)	(0x01E4 + (n) * 4)

struct adxcvr_state {
	struct device		*dev;
	void __iomem		*regs;
	struct jesd204_dev	*jdev;
	struct clk		*conv_clk;
	struct clk		*conv2_clk;
	struct clk		*lane_rate_div40_clk;
	struct clk_hw		lane_clk_hw;
	struct clk_hw		qpll_clk_hw;
	struct work_struct	work;
	struct delayed_work jesd_fsm_en_work;
	struct mutex		mutex;
	unsigned long		lane_rate;
	bool			tx_enable;
	bool			qpll_enable;
	u32			sys_clk_sel;
	u32			out_clk_sel;
	u32			fsm_enable_delay_ms;
	int			fsm_start_delayed_ret;

	struct clk_hw_onecell_data *clk_lookup;

	struct xilinx_xcvr	xcvr;
	struct adxcvr_eyescan   *eye;

	bool			cpll_enable;
	bool			lpm_enable;
	bool			ref_is_div40;

	unsigned int		num_lanes;
	unsigned int		addr;

	u32			versal_caps;
	unsigned int		num_rates;
	unsigned long		rejected_rate;
	u32			rate_table[ADXCVR_VERSAL_MAX_RATES];
};

void adxcvr_versal_lane_slot(struct adxcvr_state *st, u32 lane, u32 *quad,
			     u32 *ch);
int adxcvr_versal_qreg_read(struct adxcvr_state *st, u32 quad, u32 addr,
			    u32 *val);
int adxcvr_versal_qreg_write(struct adxcvr_state *st, u32 quad, u32 addr,
			     u32 val);

#endif /* AXI_ADXCVR_H_ */
