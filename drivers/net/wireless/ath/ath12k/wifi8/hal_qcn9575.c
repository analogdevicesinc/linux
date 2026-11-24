// SPDX-License-Identifier: BSD-3-Clause-Clear
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */
#include "hal_qcn9575.h"

const struct ath12k_hw_regs qcn9575_regs = {
	/* SW2TCL(x) R0 ring configuration address */
	.tcl1_ring_id = 0x00001604,
	.tcl1_ring_misc = 0x0000160c,
	.tcl1_ring_tp_addr_lsb = 0x00001618,
	.tcl1_ring_tp_addr_msb = 0x0000161c,
	.tcl1_ring_consumer_int_setup_ix0 = 0x0000162c,
	.tcl1_ring_consumer_int_setup_ix1 = 0x00001630,
	.tcl1_ring_msi1_base_lsb = 0x00001644,
	.tcl1_ring_msi1_base_msb = 0x00001648,
	.tcl1_ring_msi1_data = 0x0000164c,
	.tcl1_ring_base_lsb = 0x000015fc,
	.tcl1_ring_base_msb = 0x00001600,

	/* REO DEST ring address */
	.reo1_ring_base_lsb = 0x00000848,
	.reo1_ring_base_msb = 0x0000084c,
	.reo1_ring_id = 0x00000850,
	.reo1_ring_misc = 0x00000858,
	.reo1_ring_hp_addr_lsb = 0x0000085c,
	.reo1_ring_hp_addr_msb = 0x00000860,
	.reo1_ring_producer_int_setup = 0x0000086c,
	.reo1_ring_msi1_base_lsb = 0x00000890,
	.reo1_ring_msi1_base_msb = 0x00000894,
	.reo1_ring_msi1_data = 0x00000898,

	/* CE base address */
	.umac_ce0_src_reg_base = 0x01b80000,
	.umac_ce0_dest_reg_base = 0x01b81000,
	.umac_ce1_src_reg_base = 0x01b82000,
	.umac_ce1_dest_reg_base = 0x01b83000,

	.gcc_gcc_pcie_hot_rst = 0x1e38438,

	.qrtr_node_id = 0x01e03300,
};
