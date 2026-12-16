/* SPDX-License-Identifier: GPL-2.0 */
/* Copyright © 2024 Intel Corporation */

#ifndef _XE_VSEC_H_
#define _XE_VSEC_H_

#include <linux/types.h>

struct device;
struct xe_device;

#define XE_PMT_RECORD_MAX 3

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
int xe_vsec_get_guid(struct xe_device *xe, u32 *guid);
int xe_pmt_telem_read(struct device *dev, u32 guid, u64 *data, loff_t user_offset, u32 count);
int xe_pmt_read(struct xe_device *xe, u32 record, u32 offset, u64 *data, u32 count);

#endif
