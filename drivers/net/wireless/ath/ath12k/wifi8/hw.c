// SPDX-License-Identifier: BSD-3-Clause-Clear
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/types.h>

#include "../core.h"
#include "../ce.h"
#include "../debug.h"
#include "../hw.h"
#include "../mhi.h"
#include "ce.h"
#include "hal.h"
#include "hw.h"
#include "mhi.h"
#include "wmi.h"

static u8 ath12k_wifi8_hw_qcn9575_mac_from_pdev_id(int pdev_idx)
{
	return pdev_idx;
}

static int
ath12k_wifi8_hw_mac_id_to_pdev_id_qcn9575(const struct ath12k_hw_params *hw,
					  int mac_id)
{
	return mac_id;
}

static int
ath12k_wifi8_hw_mac_id_to_srng_id_qcn9575(const struct ath12k_hw_params *hw,
					  int mac_id)
{
	/*
	 * TODO: QCN9575 supports 2 radios (max_radios = 2). This currently
	 * maps both radios to srng 0; per-radio srng mapping will be wired
	 * in by an upcoming DP patch.
	 */
	return 0;
}

static u8 ath12k_wifi8_hw_get_ring_selector_qcn9575(struct sk_buff *skb)
{
	return smp_processor_id();
}

static const struct ath12k_hw_ops qcn9575_ops = {
	.get_hw_mac_from_pdev_id = ath12k_wifi8_hw_qcn9575_mac_from_pdev_id,
	.mac_id_to_pdev_id = ath12k_wifi8_hw_mac_id_to_pdev_id_qcn9575,
	.mac_id_to_srng_id = ath12k_wifi8_hw_mac_id_to_srng_id_qcn9575,
	.get_ring_selector = ath12k_wifi8_hw_get_ring_selector_qcn9575,
};

static const struct ath12k_hw_params ath12k_wifi8_hw_params[] = {
	{
		.name = "qcn9575 hw2.0",
		.hw_rev = ATH12K_HW_QCN9575_HW20,
		.fw = {
			.dir = "QCN9575/hw2.0",
			.board_size = 256 * 1024,
			.cal_offset = 128 * 1024,
			.m3_loader = ath12k_m3_fw_loader_driver,
			.download_aux_ucode = false,
			.unified_fw_image = true,
		},
		.max_radios = 2,
		.max_htc_eps = 13,
		.single_pdev_only = false,
		.qmi_service_ins_id = ATH12K_QMI_WLFW_SERVICE_INS_ID_V01_QCN9575,
		.qmi_max_chunk_size = SZ_2M,
		.internal_sleep_clock = false,

		.hw_ops = &qcn9575_ops,
		.ring_mask = NULL,

		.host_ce_config = ath12k_wifi8_host_ce_config_qcn9575,
		.ce_count = 16,
		.target_ce_config = ath12k_wifi8_target_ce_config_wlan_qcn9575,
		.target_ce_count = 13,
		.svc_to_ce_map = ath12k_wifi8_target_service_to_ce_map_wlan_qcn9575,
		.svc_to_ce_map_len = 21,

		.rxdma1_enable = false,
		.num_rxdma_per_pdev = 0,
		.num_rxdma_dst_ring = 0,
		.rx_mac_buf_ring = false,
		.vdev_start_delay = false,

		.interface_modes = BIT(NL80211_IFTYPE_STATION) |
					BIT(NL80211_IFTYPE_AP) |
					BIT(NL80211_IFTYPE_MESH_POINT),
		.supports_monitor = false,
		.supports_cong_ctrl_max_msdus = false,

		.idle_ps = false,
		.download_calib = true,
		.supports_suspend = false,
		.tcl_ring_retry = false,
		.reoq_lut_support = false,
		.supports_shadow_regs = false,

		.num_tcl_banks = 0,
		.max_tx_ring = 0,

		.mhi_config = &ath12k_wifi8_mhi_config_qcn9575,

		.wmi_init = ath12k_wifi8_wmi_init_qcn9575,

		.qmi_cnss_feature_bitmap = BIT(CNSS_QDSS_CFG_MISS_V01),

		.rfkill_pin = 0,
		.rfkill_cfg = 0,
		.rfkill_on_level = 0,

		.rddm_size = 0x600000,

		.def_num_link = 0,
		.max_mlo_peer = 256,

		.otp_board_id_register = QCN9575_QFPROM_RAW_RFA_PDET_ROW13_LSB,

		.supports_sta_ps = false,

		.acpi_guid = NULL,
		.supports_dynamic_smps_6ghz = true,

		.iova_mask = 0,

		.supports_aspm = true,

		.ce_ie_addr = NULL,
		.ce_remap = NULL,
		.bdf_addr_offset = 0,

		.current_cc_support = false,

		.dp_primary_link_only = false,
		.client = {
			.max_client_single = 0,
			.max_client_dbs = 0,
			.max_client_dbs_sbs = 0,
		},

		.host_alloc_ml_id = false,
		.advertise_iface_mac_pool = false,
		.hybrid_bus_type = false,

		.support_hw_link_id = true,
	},
};

int ath12k_wifi8_hw_init(struct ath12k_base *ab)
{
	const struct ath12k_hw_params *hw_params = NULL;
	int i;

	for (i = 0; i < ARRAY_SIZE(ath12k_wifi8_hw_params); i++) {
		hw_params = &ath12k_wifi8_hw_params[i];

		if (hw_params->hw_rev == ab->hw_rev)
			break;
	}

	if (i == ARRAY_SIZE(ath12k_wifi8_hw_params)) {
		ath12k_err(ab, "Unsupported Wi-Fi 8 hardware version: 0x%x\n",
			   ab->hw_rev);
		return -EINVAL;
	}

	ab->hw_params = hw_params;

	ath12k_wifi8_hal_init(ab);

	ath12k_info(ab, "Wi-Fi 8 Hardware name: %s\n", ab->hw_params->name);

	return 0;
}
