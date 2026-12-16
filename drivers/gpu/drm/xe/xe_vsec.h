/* SPDX-License-Identifier: GPL-2.0 */
/* Copyright © 2024 Intel Corporation */

#ifndef _XE_VSEC_H_
#define _XE_VSEC_H_

#include <linux/types.h>

struct xe_device;

#define XE_PMT_RECORD_MAX 3

/**
 * enum xe_pmt_sample - PMT telemetry samples read by xe
 * @XE_PMT_ACCUM_PACKAGE_ENERGY: package energy
 * @XE_PMT_ACCUM_PSYS_ENERGY: card energy
 * @XE_PMT_FAN1_PWM: PWM of fan 1
 * @XE_PMT_FAN2_PWM: PWM of fan 2
 * @XE_PMT_FAN3_PWM: PWM of fan 3
 * @XE_PMT_PUNIT_VERSION: PUNIT firmware version, as struct xe_pcode_version
 * @XE_PMT_G2_RESIDENCY: package G2 residency
 * @XE_PMT_G6_RESIDENCY: package G6 residency
 * @XE_PMT_G7_RESIDENCY: package G7 residency
 * @XE_PMT_G8_RESIDENCY: package G8 residency
 * @XE_PMT_G10_RESIDENCY: package G10 residency
 * @XE_PMT_MODS_RESIDENCY: package ModS residency, ModS_RESIDENCY
 * @XE_PMT_PCIE_LINK_L0_RESIDENCY: PCIe link L0 residency
 * @XE_PMT_PCIE_LINK_L1_RESIDENCY: PCIe link L1 residency
 * @XE_PMT_PCIE_LINK_L1_2_RESIDENCY: PCIe link L1.2 residency
 * @XE_PMT_SAMPLE_COUNT: number of samples
 *
 * Each sample is XE_PMT_ and its name in the PMT definition of the PUNIT
 * telemetry, in upper case, like XE_PMT_FAN1_PWM for FAN1_PWM. The samples are
 * read with xe_pmt_read_sample().
 */
enum xe_pmt_sample {
	XE_PMT_ACCUM_PACKAGE_ENERGY,
	XE_PMT_ACCUM_PSYS_ENERGY,
	XE_PMT_FAN1_PWM,
	XE_PMT_FAN2_PWM,
	XE_PMT_FAN3_PWM,
	XE_PMT_PUNIT_VERSION,
	XE_PMT_G2_RESIDENCY,
	XE_PMT_G6_RESIDENCY,
	XE_PMT_G7_RESIDENCY,
	XE_PMT_G8_RESIDENCY,
	XE_PMT_G10_RESIDENCY,
	XE_PMT_MODS_RESIDENCY,
	XE_PMT_PCIE_LINK_L0_RESIDENCY,
	XE_PMT_PCIE_LINK_L1_RESIDENCY,
	XE_PMT_PCIE_LINK_L1_2_RESIDENCY,
	XE_PMT_SAMPLE_COUNT,
};

/**
 * enum xe_pmt_bmg_record - PMT records of BMG
 * @XE_PMT_BMG_PUNIT: PUNIT
 * @XE_PMT_BMG_OOBMSM_0: first OOBMSM
 * @XE_PMT_BMG_OOBMSM_1: second OOBMSM
 *
 * The values match the Record-ID field of the PMT GUID.
 */
enum xe_pmt_bmg_record {
	XE_PMT_BMG_PUNIT,
	XE_PMT_BMG_OOBMSM_0,
	XE_PMT_BMG_OOBMSM_1,
};

/**
 * enum xe_pmt_cri_record - PMT records of CRI
 * @XE_PMT_CRI_PUNIT: PUNIT
 * @XE_PMT_CRI_OOBMSM: OOBMSM
 * @XE_PMT_CRI_GFSP: GFSP
 *
 * The values of XE_PMT_CRI_PUNIT and XE_PMT_CRI_OOBMSM match the Record-ID
 * field of the PMT GUID. The GUID of GFSP has the Record-ID of the OOBMSM,
 * with instance 1.
 */
enum xe_pmt_cri_record {
	XE_PMT_CRI_PUNIT,
	XE_PMT_CRI_OOBMSM,
	XE_PMT_CRI_GFSP,
};

void xe_vsec_init(struct xe_device *xe);
void xe_vsec_remove(struct xe_device *xe);
int xe_pmt_read(struct xe_device *xe, u32 record, u32 offset, u64 *data, u32 count);
int xe_pmt_read_sample(struct xe_device *xe, enum xe_pmt_sample sample, u64 *val);

#endif
