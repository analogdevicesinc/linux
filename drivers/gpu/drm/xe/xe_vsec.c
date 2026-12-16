// SPDX-License-Identifier: GPL-2.0
/* Copyright © 2024 Intel Corporation */
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/log2.h>
#include <linux/intel_vsec.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pci.h>
#include <linux/sizes.h>
#include <linux/types.h>

#include <drm/drm_drv.h>

#include "xe_device.h"
#include "xe_device_types.h"
#include "xe_mmio.h"
#include "xe_platform_types.h"
#include "xe_pm.h"
#include "xe_survivability_mode.h"
#include "xe_sysctrl.h"
#include "xe_vsec.h"

#include "regs/xe_pmt.h"

/**
 * DOC: VSEC
 *
 * Some GPUs support the PMT feature.  For those that do, this API provides
 * probe, discovery and usage (control and access) for GPUs that have PMT.
 *
 * PMT is usually accessed through a PCI function.  However, that is not always
 * available, so the PMT intel_vsec_register() function can be used to set up
 * PMT usage.
 */

/* PMT GUID value for BMG and CRI devices.  NOTE: this is NOT a PCI id */
#define BMG_DEVICE_ID 0xE2F8
#define CRI_DEVICE_ID 0xE2FA

/*
 * sizeof(Crashlog Type1 Version2) = 0x18 (24) bytes
 * For BMG and CRI PUNIT and OOBMSMS crashlogs are consecutive.
 */
#define BMG_CRASHLOG_PUNIT_DISC_OFFSET (0x60)
#define BMG_CRASHLOG_OOBMSM_DISC_OFFSET (BMG_CRASHLOG_PUNIT_DISC_OFFSET + 0x18)

#define CRI_CRASHLOG_PUNIT_DISC_OFFSET (0x80)
#define CRI_CRASHLOG_OOBMSM_DISC_OFFSET (CRI_CRASHLOG_PUNIT_DISC_OFFSET + 0x18)

static struct intel_vsec_header bmg_telemetry = {
	.rev = 1,
	.length = SZ_16,
	.id = VSEC_ID_TELEMETRY,
	.num_entries = 2,
	.entry_size = 4,
	.tbir = 0,
	.offset = BMG_DISCOVERY_OFFSET,
};

static struct intel_vsec_header bmg_crashlog = {
	.rev = 1,
	.length = SZ_16,
	.id = VSEC_ID_CRASHLOG,
	.num_entries = 2,
	.entry_size = 6,
	.tbir = 0,
	.offset = BMG_DISCOVERY_OFFSET + BMG_CRASHLOG_PUNIT_DISC_OFFSET,
};

static struct intel_vsec_header *bmg_capabilities[] = {
	&bmg_telemetry,
	&bmg_crashlog,
	NULL
};

static struct intel_vsec_header cri_telemetry = {
	.rev = 1,
	.length = SZ_16,
	.id = VSEC_ID_TELEMETRY,
	.num_entries = 3,
	.entry_size = 4,
	.tbir = 0,
	.offset = CRI_PMT_OFFSET,
};

static struct intel_vsec_header cri_crashlog = {
	.rev = 1,
	.length = SZ_16,
	.id = VSEC_ID_CRASHLOG,
	.num_entries = 2,
	.entry_size = 6,
	.tbir = 0,
	.offset = CRI_PMT_OFFSET + CRI_CRASHLOG_PUNIT_DISC_OFFSET,
};

static struct intel_vsec_header *cri_capabilities[] = {
	&cri_telemetry,
	&cri_crashlog,
	NULL
};

static struct intel_vsec_header cri_survivability_crashlog = {
	.rev = 1,
	.length = SZ_16,
	.id = VSEC_ID_CRASHLOG,
	.num_entries = 1,
	.entry_size = 6,
	.tbir = 0,
	.offset = CRI_PMT_OFFSET + CRI_CRASHLOG_PUNIT_DISC_OFFSET,
};

static struct intel_vsec_header *cri_survivability_capabilities[] = {
	&cri_survivability_crashlog,
	NULL
};

enum xe_vsec {
	XE_VSEC_UNKNOWN = 0,
	XE_VSEC_BMG,
	XE_VSEC_CRI,
	XE_VSEC_CRI_SURVIVABILITY,
};

static struct intel_vsec_platform_info xe_vsec_info[] = {
	[XE_VSEC_BMG] = {
		.caps = VSEC_CAP_TELEMETRY | VSEC_CAP_CRASHLOG,
		.headers = bmg_capabilities,
	},
	[XE_VSEC_CRI] = {
		.caps = VSEC_CAP_TELEMETRY | VSEC_CAP_CRASHLOG,
		.headers = cri_capabilities,
	},
	[XE_VSEC_CRI_SURVIVABILITY] = {
		.caps = VSEC_CAP_CRASHLOG,
		.headers = cri_survivability_capabilities,
	},
	{ }
};

/*
 * The GUID will have the following bits to decode:
 *   [0:3]   - {Telemetry space iteration number (0,1,..)}
 *   [4:7]   - BMG Segment (SEGMENT_INDEPENDENT-0, Client-1, Server-2)
 *   [4:5]   - CRI Segment (SEGMENT_INDEPENDENT-0, Client-1, Server-2)
 *   [6:7]   - CRI Instance
 *   [8:11]  - SOC_SKU
 *   [12:27] – Device ID – changes for each down bin SKU’s
 *   [28:29] - Capability Type (Crashlog-0, Telemetry Aggregator-1, Watcher-2)
 *   [30:31] - Record-ID (0-PUNIT, 1-OOBMSM_0, 2-OOBMSM_1)
 */
#define GUID_TELEM_ITERATION	GENMASK(3, 0)
#define GUID_SOC_SKU		GENMASK(11, 8)
#define GUID_DEVICE_ID		GENMASK(27, 12)
#define GUID_CAP_TYPE		GENMASK(29, 28)
#define GUID_RECORD_ID		GENMASK(31, 30)

#define BMG_GUID_SEGMENT	GENMASK(7, 4)

#define CRI_GUID_SEGMENT	GENMASK(5, 4)
#define CRI_GUID_INSTANCE	GENMASK(7, 6)

/* Dword of a PMT discovery entry that holds the GUID */
#define PMT_DISC_GUID_DW	1

#define BMG_IDX_TELEM_PUNIT		0x00
#define BMG_IDX_TELEM_OOBMSM		0x01
#define BMG_IDX_CRASHLOG_PUNIT		0x02
#define BMG_IDX_CRASHLOG_OOBMSM		0x04

#define BMG_PUNIT_TELEMETRY_OFFSET	0x0200
#define BMG_PUNIT_WATCHER_OFFSET	0x14A0
#define BMG_OOBMSM_0_WATCHER_OFFSET	0x18D8
#define BMG_OOBMSM_1_TELEMETRY_OFFSET	0x1000

#define CRI_IDX_TELEM_DISCOVERY		0x00
#define CRI_IDX_TELEM_PUNIT		0x01
#define CRI_IDX_TELEM_OOBMSM		0x02
#define CRI_IDX_CRASHLOG_PUNIT		0x03
#define CRI_IDX_WATCHER_OOBMSM		0x03  /* PUNIT and OOBMSM share this index */
#define CRI_IDX_CRASHLOG_OOBMSM		0x04

#define CRI_PUNIT_WATCHER_OFFSET		0x08A0
#define CRI_OOBMSM_WATCHER_OFFSET		0x0CF8
#define CRI_OOBMSM_GFSP_TELEMETRY_OFFSET	0x1600
#define CRI_PUNIT_CRASHLOG_OFFSET		0x0E60

enum capability {
	CRASHLOG,
	TELEMETRY,
	WATCHER,
};

/*
 * Late bind will delay 100msec for up to 20 seconds
 */
#define VSEC_LATE_BIND_DELAY_MSEC	100
#define VSEC_LATE_BIND_RETRY		200

static void cri_late_bind_probe(struct xe_device *xe);

static int bmg_guid_decode(u32 guid, int *index, u32 *offset)
{
	u32 record_id = FIELD_GET(GUID_RECORD_ID, guid);
	u32 cap_type  = FIELD_GET(GUID_CAP_TYPE, guid);

	*offset = 0;

	if (cap_type == CRASHLOG) {
		*index = record_id == XE_PMT_BMG_PUNIT ? BMG_IDX_CRASHLOG_PUNIT :
							 BMG_IDX_CRASHLOG_OOBMSM;
		return 0;
	}

	switch (record_id) {
	case XE_PMT_BMG_PUNIT:
		*index = BMG_IDX_TELEM_PUNIT;
		if (cap_type == TELEMETRY)
			*offset = BMG_PUNIT_TELEMETRY_OFFSET;
		else
			*offset = BMG_PUNIT_WATCHER_OFFSET;
		break;

	case XE_PMT_BMG_OOBMSM_0:
		*index = BMG_IDX_TELEM_OOBMSM;
		if (cap_type == WATCHER)
			*offset = BMG_OOBMSM_0_WATCHER_OFFSET;
		break;

	case XE_PMT_BMG_OOBMSM_1:
		*index = BMG_IDX_TELEM_OOBMSM;
		if (cap_type == TELEMETRY)
			*offset = BMG_OOBMSM_1_TELEMETRY_OFFSET;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static int cri_guid_decode(u32 guid, int *index, u32 *offset)
{
	u32 record_id = FIELD_GET(GUID_RECORD_ID, guid);
	u32 cap_type  = FIELD_GET(GUID_CAP_TYPE, guid);
	u32 instance  = FIELD_GET(CRI_GUID_INSTANCE, guid);

	*offset = 0;

	if (cap_type == CRASHLOG) {
		if (record_id == XE_PMT_CRI_PUNIT) {
			*index = CRI_IDX_CRASHLOG_PUNIT;
			*offset = CRI_PUNIT_CRASHLOG_OFFSET;
		} else {
			*index = CRI_IDX_CRASHLOG_OOBMSM;
		}
		return 0;
	}

	switch (record_id) {
	case XE_PMT_CRI_PUNIT:
		*index = CRI_IDX_TELEM_PUNIT;
		if (cap_type == WATCHER)
			*offset = CRI_PUNIT_WATCHER_OFFSET;
		break;

	case XE_PMT_CRI_OOBMSM:
		*index = CRI_IDX_TELEM_OOBMSM;
		switch (instance) {
		case 0:
			if (cap_type == WATCHER) {
				*index = CRI_IDX_WATCHER_OOBMSM;
				*offset = CRI_OOBMSM_WATCHER_OFFSET;
			}
			break;

		case 1:
			if (cap_type == TELEMETRY)
				*offset = CRI_OOBMSM_GFSP_TELEMETRY_OFFSET;
			break;

		default:
			return -EINVAL;
		}
		break;

	default:
		return -EINVAL;
	}

	return 0;
}

static int xe_guid_decode(u32 guid, int *index, u32 *offset)
{
	u32 cap_type  = FIELD_GET(GUID_CAP_TYPE, guid);
	u32 device_id = FIELD_GET(GUID_DEVICE_ID, guid);

	if (cap_type > WATCHER)
		return -EINVAL;

	if (device_id == BMG_DEVICE_ID)
		return bmg_guid_decode(guid, index, offset);

	if (device_id == CRI_DEVICE_ID)
		return cri_guid_decode(guid, index, offset);

	return -ENODEV;
}

static void cri_late_bind_probe_work(struct work_struct *work)
{
	struct xe_device *xe = container_of(work, struct xe_device, pmt.work.work);

	if (xe_sysctrl_is_oobmsm_fw_ready(xe)) {
		cri_late_bind_probe(xe);
		xe_pm_runtime_put(xe);
		return;
	}

	xe->pmt.retry_count++;

	/* wait up to 20 seconds */
	if (xe->pmt.retry_count == VSEC_LATE_BIND_RETRY) {
		drm_warn(&xe->drm, "PMT probe: Late Binding failed to complete\n");
		xe_pm_runtime_put(xe);
		return;
	}

	if (!queue_delayed_work(system_freezable_wq, &xe->pmt.work,
				msecs_to_jiffies(VSEC_LATE_BIND_DELAY_MSEC)))
		xe_pm_runtime_put(xe);
}

static bool wait_for_fw(struct xe_device *xe)
{
	int retries = VSEC_LATE_BIND_RETRY;  /* wait up to 20 secs */

	if (xe->info.platform != XE_CRESCENTISLAND || xe->pmt.survivability_mode)
		return true;

	while (retries--) {
		if (xe_sysctrl_is_oobmsm_fw_ready(xe))
			return true;

		msleep(VSEC_LATE_BIND_DELAY_MSEC);
		if (signal_pending(current)) {
			drm_warn(&xe->drm, "Late Binding interrupted\n");
			return false;
		}
	}

	drm_warn(&xe->drm, "Late Binding failed to complete\n");

	return false;
}

/**
 * xe_pmt_telem_read - Given a device and a PMT GUID, read data into a buffer
 * @dev: valid Xe device
 * @guid: PMT GUID (from the PMT discovery struct)
 * @data: buffer to place data in
 * @user_offset: a user offset relative to the beginning of the data to read
 * @count: bytes to read
 *
 * This is a callback API.  I.e this can be accessed external to the XE driver
 * (PMT driver scope).  Because of this, DRM hotplug needs to be verified
 * (drm_dev_enter()).
 *
 * Return:
 * * -ENODEV device is not available (hotplug)
 * * -EAGAIN base_offset has not been set, so init path has not yet been done.
 * * -ENODATA for incorrect power state
 * * -EINVAL for unsupported PMT feature
 * * count   number of bytes read on success
 */
static int xe_pmt_telem_read(struct device *dev, u32 guid, u64 *data, loff_t user_offset,
			     u32 count)
{
	struct xe_device *xe = kdev_to_xe_device(dev);
	u32 cap_type = FIELD_GET(GUID_CAP_TYPE, guid);
	void __iomem *telem_addr = xe->mmio.regs + xe->pmt.base_offset;
	u32 mem_region;
	u32 offset;
	int ret = 0;
	int idx;

	xe_assert(xe, !IS_SRIOV_VF(xe));

	if (!drm_dev_enter(&xe->drm, &idx))
		return -ENODEV;

	if (!xe->pmt.base_offset) {
		ret = -EAGAIN;
		goto dev_exit;
	}

	ret = xe_guid_decode(guid, &mem_region, &offset);
	if (ret)
		goto dev_exit;

	telem_addr += offset + user_offset;

	/* Always allow crashlog. Telemetry, only when powered */
	switch (cap_type) {
	case CRASHLOG:
		xe_pm_runtime_get(xe);
		break;
	case TELEMETRY:
		if (!xe_pm_runtime_get_if_active(xe)) {
			ret = -ENODATA;
			goto dev_exit;
		}
		break;
	case WATCHER:
		ret = -EINVAL;
		goto dev_exit;
	}

	if (!wait_for_fw(xe)) {
		ret = -ENODATA;
		goto runtime_exit;
	}

	scoped_guard(mutex, &xe->pmt.lock) {
		u32 device_id = FIELD_GET(GUID_DEVICE_ID, guid);

		/* set SoC re-mapper index register based on GUID memory region */
		xe->soc_remapper.set_telem_region(xe, mem_region);

		memcpy_fromio(data, telem_addr, count);

		if (device_id == CRI_DEVICE_ID)
			xe->soc_remapper.set_telem_region(xe, CRI_IDX_TELEM_DISCOVERY);
	}

runtime_exit:
	xe_pm_runtime_put(xe);

dev_exit:
	drm_dev_exit(idx);

	return ret == 0 ? count : ret;
}

/**
 * xe_pmt_discovery_read - Given a device and an index, read discovery data into a buffer
 * @dev: valid Xe device
 * @cap_id: PMT type
 * @element: element to access
 * @disc_data: buffer for discovery data
 *
 * This is a callback API.  I.e this can be accessed external to the XE driver
 * (PMT driver scope).  Because of this, DRM hotplug needs to be verified
 * (drm_dev_enter()).
 *
 * Runtime is required to be active.  Calling this out of that scope is not a
 * correct use case (probe, late-bind probe).
 *
 * Return:
 * * -ENODEV device is not available (hotplug)
 * * -EINVAL for unsupported device or PMT feature
 * * -ENODATA incorrect power state
 * * 0 on success
 */
static int xe_pmt_discovery_read(struct device *dev, unsigned long cap_id, u32 element,
				 u32 *disc_data)
{
	struct xe_device *xe = kdev_to_xe_device(dev);
	void __iomem *disc_addr = xe->mmio.regs;
	struct intel_vsec_header *headers;
	int ret = 0;
	u32 offset;
	int idx;

	if (!drm_dev_enter(&xe->drm, &idx))
		return -ENODEV;

	if (xe->info.platform != XE_CRESCENTISLAND) {
		ret = -EINVAL;
		goto dev_exit;
	}

	if (!xe_pm_runtime_get_if_active(xe)) {
		ret = -ENODATA;
		goto dev_exit;
	}

	switch (cap_id) {
	case ilog2(VSEC_CAP_TELEMETRY):
		headers = &cri_telemetry;
		break;

	case ilog2(VSEC_CAP_CRASHLOG):
		headers = &cri_crashlog;
		break;

	default:
		ret = -EINVAL;
		goto runtime_exit;
	}

	offset = element * (headers->entry_size * sizeof(u32));
	disc_addr += headers->offset + offset;

	scoped_guard(mutex, &xe->pmt.lock) {
		xe->soc_remapper.set_telem_region(xe, CRI_IDX_TELEM_DISCOVERY);
		memcpy_fromio(disc_data, disc_addr, PMT_DISC_DWORDS * sizeof(u32));
	}

runtime_exit:
	xe_pm_runtime_put(xe);
dev_exit:
	drm_dev_exit(idx);

	return ret;
}

/**
 * xe_pmt_read_reg() - read a crashlog register
 * @dev: the xe device that registered the callback
 * @guid: PMT guid of the crashlog instance
 * @reg: data read from the PMT data structure
 * @offset: which data to read from the PMT data structure
 *
 * Read the requested PMT register based on the pcie device and guid.  The
 * supported struct is the Crashlog Type1 Version2.
 *
 * Currently this is for CRI only.
 *
 * Return:
 * * -ENODEV device is not available (hotplug)
 * * -EINVAL invalid guid
 * * 0       success
 */
static int xe_pmt_read_reg(struct device *dev, u32 guid, u32 *reg, u32 offset)
{
	struct xe_device *xe = kdev_to_xe_device(dev);
	void __iomem *disc_addr = xe->mmio.regs + xe->pmt.base_offset;
	int ret = 0;
	u32 inst;
	int idx;

	if (FIELD_GET(GUID_DEVICE_ID, guid) != CRI_DEVICE_ID ||
	    FIELD_GET(GUID_CAP_TYPE, guid) != CRASHLOG)
		return -EINVAL;

	if (!drm_dev_enter(&xe->drm, &idx))
		return -ENODEV;

	inst = FIELD_GET(GUID_RECORD_ID, guid) == XE_PMT_CRI_PUNIT ?
		CRI_CRASHLOG_PUNIT_DISC_OFFSET : CRI_CRASHLOG_OOBMSM_DISC_OFFSET;
	disc_addr += inst + offset;

	xe_pm_runtime_get(xe);
	if (!wait_for_fw(xe)) {
		ret = -ENODATA;
		goto runtime_exit;
	}

	scoped_guard(mutex, &xe->pmt.lock) {
		xe->soc_remapper.set_telem_region(xe, CRI_IDX_TELEM_DISCOVERY);

		*reg = readl(disc_addr);
	}

runtime_exit:
	xe_pm_runtime_put(xe);

	drm_dev_exit(idx);

	return ret;
}

static int xe_pmt_write_reg(struct device *dev, u32 guid, u32 reg, u32 offset)
{
	struct xe_device *xe = kdev_to_xe_device(dev);
	void __iomem *disc_addr = xe->mmio.regs + xe->pmt.base_offset;
	int ret = 0;
	u32 inst;
	int idx;

	if (FIELD_GET(GUID_DEVICE_ID, guid) != CRI_DEVICE_ID ||
	    FIELD_GET(GUID_CAP_TYPE, guid) != CRASHLOG)
		return -EINVAL;

	if (!drm_dev_enter(&xe->drm, &idx))
		return -ENODEV;

	inst = FIELD_GET(GUID_RECORD_ID, guid) == XE_PMT_CRI_PUNIT ?
		CRI_CRASHLOG_PUNIT_DISC_OFFSET : CRI_CRASHLOG_OOBMSM_DISC_OFFSET;
	disc_addr += inst + offset;

	xe_pm_runtime_get(xe);
	if (!wait_for_fw(xe)) {
		ret = -ENODATA;
		goto runtime_exit;
	}

	scoped_guard(mutex, &xe->pmt.lock) {
		xe->soc_remapper.set_telem_region(xe, CRI_IDX_TELEM_DISCOVERY);

		writel(reg, disc_addr);
	}

runtime_exit:
	xe_pm_runtime_put(xe);

	drm_dev_exit(idx);

	return ret;
}

static struct pmt_callbacks xe_bmg_pmt_cb = {
	.read_telem = xe_pmt_telem_read,
};

static struct pmt_callbacks xe_cri_pmt_cb = {
	.read_telem = xe_pmt_telem_read,
	.read_discovery = xe_pmt_discovery_read,
	.read_reg = xe_pmt_read_reg,
	.write_reg = xe_pmt_write_reg,
};

static const int vsec_platforms[] = {
	[XE_BATTLEMAGE] = XE_VSEC_BMG,
	[XE_CRESCENTISLAND] = XE_VSEC_CRI,
};

static enum xe_vsec get_platform_info(struct xe_device *xe)
{
	if (xe->info.platform > XE_CRESCENTISLAND)
		return XE_VSEC_UNKNOWN;

	if (IS_SRIOV_VF(xe) &&
	    (xe->info.platform == XE_BATTLEMAGE ||
	     xe->info.platform == XE_CRESCENTISLAND))
		return XE_VSEC_UNKNOWN;

	if (xe_survivability_mode_is_boot_enabled(xe) &&
	    xe->info.platform == XE_CRESCENTISLAND)
		return XE_VSEC_CRI_SURVIVABILITY;

	return vsec_platforms[xe->info.platform];
}

static void cri_late_bind_probe(struct xe_device *xe)
{
	struct intel_vsec_platform_info *info;
	struct device *dev = xe->drm.dev;
	enum xe_vsec platform;

	platform = get_platform_info(xe);
	if (platform != XE_VSEC_CRI)
		return;

	info = &xe_vsec_info[platform];
	if (!info->headers)
		return;

	info->priv_data = &xe_cri_pmt_cb;

	intel_vsec_register(dev, info);
}

static u32 xe_guid_instance(struct xe_device *xe, u32 guid)
{
	return xe->info.platform == XE_CRESCENTISLAND ? FIELD_GET(CRI_GUID_INSTANCE, guid) : 0;
}

static int xe_pmt_get_telem_guid(struct xe_device *xe, u32 record, u32 *guid)
{
	struct xe_mmio *mmio = xe_root_tile_mmio(xe);
	const struct intel_vsec_header *disc;
	u32 record_id, instance = 0;
	int ret = -ENOENT;
	u32 i;

	xe_assert(xe, !IS_SRIOV_VF(xe));

	switch (xe->info.platform) {
	case XE_BATTLEMAGE:
		/* The BMG records are the Record-ID of the GUID */
		if (record > XE_PMT_BMG_OOBMSM_1)
			return -EINVAL;
		disc = &bmg_telemetry;
		record_id = record;
		break;
	case XE_CRESCENTISLAND:
		switch (record) {
		case XE_PMT_CRI_PUNIT:
		case XE_PMT_CRI_OOBMSM:
			record_id = record;
			break;
		case XE_PMT_CRI_GFSP:
			record_id = XE_PMT_CRI_OOBMSM;
			instance = 1;
			break;
		default:
			return -EINVAL;
		}
		disc = &cri_telemetry;
		break;
	default:
		return -EINVAL;
	}

	static_assert(XE_PMT_BMG_OOBMSM_1 < XE_PMT_RECORD_MAX);
	static_assert(XE_PMT_CRI_GFSP < XE_PMT_RECORD_MAX);

	scoped_guard(mutex, &xe->pmt.lock) {
		if (xe->pmt.telem_guid[record]) {
			*guid = xe->pmt.telem_guid[record];
			return 0;
		}
	}

	if (!xe_pm_runtime_get_if_active(xe))
		return -ENODATA;

	if (!wait_for_fw(xe)) {
		xe_pm_runtime_put(xe);
		return -ENODATA;
	}

	scoped_guard(mutex, &xe->pmt.lock) {
		if (xe->info.platform == XE_CRESCENTISLAND)
			xe->soc_remapper.set_telem_region(xe, CRI_IDX_TELEM_DISCOVERY);

		for (i = 0; i < disc->num_entries; i++) {
			u32 offset = disc->offset +
				     (i * disc->entry_size + PMT_DISC_GUID_DW) * sizeof(u32);
			u32 val = xe_mmio_read32(mmio, XE_REG(offset));

			if (FIELD_GET(GUID_CAP_TYPE, val) == TELEMETRY &&
			    FIELD_GET(GUID_RECORD_ID, val) == record_id &&
			    xe_guid_instance(xe, val) == instance) {
				xe->pmt.telem_guid[record] = val;
				*guid = val;
				ret = 0;
				break;
			}
		}
	}

	xe_pm_runtime_put(xe);

	return ret;
}

/**
 * xe_pmt_read - Read samples from a PMT telemetry region
 * @xe: valid xe device
 * @record: PMT record of the region, an enum xe_pmt_bmg_record or
 *          enum xe_pmt_cri_record value for the platform of @xe
 * @offset: offset of the first sample in the region
 * @data: buffer to place the samples in
 * @count: bytes to read
 *
 * Read from the telemetry region of @record, found from the PMT discovery
 * entries of the device. In the aggregator XML of the PMT definition of the
 * region, each SampleGroup is a 64-bit container at its sampleID * 8, which
 * is the @offset to use. The "Groupname" address in its description, and the
 * sampleID of a sample in the aggregator interface XML, are not the offset.
 *
 * Return:
 * * -ENODATA device is not active, or its firmware is not ready
 * * -EINVAL unsupported platform, or @record is not one of the platform
 * * -ENOENT no such region on this device
 * * count   number of bytes read on success
 * * or any error from xe_pmt_telem_read()
 */
int xe_pmt_read(struct xe_device *xe, u32 record, u32 offset, u64 *data, u32 count)
{
	u32 guid;
	int ret;

	ret = xe_pmt_get_telem_guid(xe, record, &guid);
	if (ret)
		return ret;

	return xe_pmt_telem_read(xe->drm.dev, guid, data, offset, count);
}

/*
 * PMT telemetry samples, as in the aggregator XML of the PMT definition of
 * each GUID: the sampleID of the SampleGroup, and the size, lsb and msb of the
 * sample in it. The sampleID of a sample in the aggregator interface XML is
 * another number, not used here. For instance, FAN1_PWM in the definition of
 * the BMG PUNIT telemetry:
 *
 *	<TELEM:SampleGroup name="Container_11" sampleID="11" ...>
 *		...
 *		<TELC:sample name="FAN1_PWM" ...>
 *			...
 *			<TELC:size>16</TELC:size>
 *			<TELC:lsb>0</TELC:lsb>
 *			<TELC:msb>15</TELC:msb>
 *
 * is XE_PMT_FAN1_PWM in enum xe_pmt_sample, and in the table of each GUID
 * that has it:
 *
 *	[XE_PMT_FAN1_PWM] = XE_PMT_SAMPLE(11, 16, 0, 15),
 *
 * A sample that a GUID does not have is left out, with size 0. A sample that
 * is read where the definition of a GUID has another one notes it.
 */
struct xe_pmt_sample_def {
	u16 sample_id;
	u8 size;
	u8 lsb;
};

#define XE_PMT_SAMPLE(_id, _size, _lsb, _msb) {					\
	.sample_id = (_id),							\
	.size = (_size) + BUILD_BUG_ON_ZERO((_msb) - (_lsb) + 1 != (_size)) +	\
		BUILD_BUG_ON_ZERO((_msb) >= 64),				\
	.lsb = (_lsb),								\
}

/* BMG G21 and G31 PUNIT rev1: BMG/PUNIT/BMG_G{2,3}1/rev1/bmg_punit_aggregator.xml */
static const struct xe_pmt_sample_def bmg_punit_rev1[XE_PMT_SAMPLE_COUNT] = {
	/* Not in this revision, which has the ADM_* samples there */
	[XE_PMT_ACCUM_PACKAGE_ENERGY]		= XE_PMT_SAMPLE(6, 32, 0, 31),
	[XE_PMT_ACCUM_PSYS_ENERGY]		= XE_PMT_SAMPLE(6, 32, 32, 63),
	[XE_PMT_FAN1_PWM]			= XE_PMT_SAMPLE(11, 16, 0, 15),
	[XE_PMT_FAN2_PWM]			= XE_PMT_SAMPLE(11, 16, 16, 31),
	[XE_PMT_FAN3_PWM]			= XE_PMT_SAMPLE(11, 16, 32, 47),
	/* The whole SampleGroup, MINOR_VERSION to ENGINEERING_VERSION */
	[XE_PMT_PUNIT_VERSION]			= XE_PMT_SAMPLE(20, 64, 0, 63),
	[XE_PMT_G2_RESIDENCY]			= XE_PMT_SAMPLE(166, 64, 0, 63),
	[XE_PMT_G6_RESIDENCY]			= XE_PMT_SAMPLE(167, 64, 0, 63),
	/* ADM_C6_RESIDENCY in this revision */
	[XE_PMT_G7_RESIDENCY]			= XE_PMT_SAMPLE(150, 64, 0, 63),
	[XE_PMT_G8_RESIDENCY]			= XE_PMT_SAMPLE(168, 64, 0, 63),
	[XE_PMT_G10_RESIDENCY]			= XE_PMT_SAMPLE(169, 64, 0, 63),
	[XE_PMT_MODS_RESIDENCY]			= XE_PMT_SAMPLE(154, 64, 0, 63),
	[XE_PMT_PCIE_LINK_L0_RESIDENCY]		= XE_PMT_SAMPLE(174, 64, 0, 63),
	[XE_PMT_PCIE_LINK_L1_RESIDENCY]		= XE_PMT_SAMPLE(175, 64, 0, 63),
	[XE_PMT_PCIE_LINK_L1_2_RESIDENCY]	= XE_PMT_SAMPLE(176, 64, 0, 63),
};

/* BMG G21 and G31 PUNIT rev2: BMG/PUNIT/BMG_G{2,3}1/rev2/bmg_punit_aggregator.xml */
static const struct xe_pmt_sample_def bmg_punit_rev2[XE_PMT_SAMPLE_COUNT] = {
	[XE_PMT_ACCUM_PACKAGE_ENERGY]		= XE_PMT_SAMPLE(6, 32, 0, 31),
	[XE_PMT_ACCUM_PSYS_ENERGY]		= XE_PMT_SAMPLE(6, 32, 32, 63),
	[XE_PMT_FAN1_PWM]			= XE_PMT_SAMPLE(11, 16, 0, 15),
	[XE_PMT_FAN2_PWM]			= XE_PMT_SAMPLE(11, 16, 16, 31),
	[XE_PMT_FAN3_PWM]			= XE_PMT_SAMPLE(11, 16, 32, 47),
	/* The whole SampleGroup, MINOR_VERSION to ENGINEERING_VERSION */
	[XE_PMT_PUNIT_VERSION]			= XE_PMT_SAMPLE(20, 64, 0, 63),
	[XE_PMT_G2_RESIDENCY]			= XE_PMT_SAMPLE(166, 64, 0, 63),
	[XE_PMT_G6_RESIDENCY]			= XE_PMT_SAMPLE(167, 64, 0, 63),
	/* ADM_C6_RESIDENCY in this revision */
	[XE_PMT_G7_RESIDENCY]			= XE_PMT_SAMPLE(150, 64, 0, 63),
	[XE_PMT_G8_RESIDENCY]			= XE_PMT_SAMPLE(168, 64, 0, 63),
	[XE_PMT_G10_RESIDENCY]			= XE_PMT_SAMPLE(169, 64, 0, 63),
	[XE_PMT_MODS_RESIDENCY]			= XE_PMT_SAMPLE(154, 64, 0, 63),
	[XE_PMT_PCIE_LINK_L0_RESIDENCY]		= XE_PMT_SAMPLE(174, 64, 0, 63),
	[XE_PMT_PCIE_LINK_L1_RESIDENCY]		= XE_PMT_SAMPLE(175, 64, 0, 63),
	[XE_PMT_PCIE_LINK_L1_2_RESIDENCY]	= XE_PMT_SAMPLE(176, 64, 0, 63),
};

/* BMG G21 and G31 PUNIT rev3: BMG/PUNIT/BMG_G{2,3}1/rev3/bmg_punit_aggregator.xml */
static const struct xe_pmt_sample_def bmg_punit_rev3[XE_PMT_SAMPLE_COUNT] = {
	[XE_PMT_ACCUM_PACKAGE_ENERGY]		= XE_PMT_SAMPLE(6, 32, 0, 31),
	[XE_PMT_ACCUM_PSYS_ENERGY]		= XE_PMT_SAMPLE(6, 32, 32, 63),
	[XE_PMT_FAN1_PWM]			= XE_PMT_SAMPLE(11, 16, 0, 15),
	[XE_PMT_FAN2_PWM]			= XE_PMT_SAMPLE(11, 16, 16, 31),
	[XE_PMT_FAN3_PWM]			= XE_PMT_SAMPLE(11, 16, 32, 47),
	/* The whole SampleGroup, MINOR_VERSION to ENGINEERING_VERSION */
	[XE_PMT_PUNIT_VERSION]			= XE_PMT_SAMPLE(20, 64, 0, 63),
	[XE_PMT_G2_RESIDENCY]			= XE_PMT_SAMPLE(166, 64, 0, 63),
	[XE_PMT_G6_RESIDENCY]			= XE_PMT_SAMPLE(167, 64, 0, 63),
	[XE_PMT_G7_RESIDENCY]			= XE_PMT_SAMPLE(150, 64, 0, 63),
	[XE_PMT_G8_RESIDENCY]			= XE_PMT_SAMPLE(168, 64, 0, 63),
	[XE_PMT_G10_RESIDENCY]			= XE_PMT_SAMPLE(169, 64, 0, 63),
	[XE_PMT_MODS_RESIDENCY]			= XE_PMT_SAMPLE(154, 64, 0, 63),
	[XE_PMT_PCIE_LINK_L0_RESIDENCY]		= XE_PMT_SAMPLE(174, 64, 0, 63),
	[XE_PMT_PCIE_LINK_L1_RESIDENCY]		= XE_PMT_SAMPLE(175, 64, 0, 63),
	[XE_PMT_PCIE_LINK_L1_2_RESIDENCY]	= XE_PMT_SAMPLE(176, 64, 0, 63),
};

/* CRI PUNIT rev0 and rev1: CRI/CRI_X2_PUNIT/rev{0,1}/cri_punit_aggregator.xml */
static const struct xe_pmt_sample_def cri_punit[XE_PMT_SAMPLE_COUNT] = {
	/* The whole SampleGroup, MINOR_VERSION to ENGINEERING_VERSION */
	[XE_PMT_PUNIT_VERSION]			= XE_PMT_SAMPLE(20, 64, 0, 63),
	/* The BMG offsets, not the ones of this revision */
	[XE_PMT_G2_RESIDENCY]			= XE_PMT_SAMPLE(166, 64, 0, 63),
	[XE_PMT_G6_RESIDENCY]			= XE_PMT_SAMPLE(167, 64, 0, 63),
	[XE_PMT_G7_RESIDENCY]			= XE_PMT_SAMPLE(150, 64, 0, 63),
	[XE_PMT_G8_RESIDENCY]			= XE_PMT_SAMPLE(168, 64, 0, 63),
	[XE_PMT_G10_RESIDENCY]			= XE_PMT_SAMPLE(169, 64, 0, 63),
	[XE_PMT_MODS_RESIDENCY]			= XE_PMT_SAMPLE(154, 64, 0, 63),
	[XE_PMT_PCIE_LINK_L0_RESIDENCY]		= XE_PMT_SAMPLE(174, 64, 0, 63),
	[XE_PMT_PCIE_LINK_L1_RESIDENCY]		= XE_PMT_SAMPLE(175, 64, 0, 63),
	[XE_PMT_PCIE_LINK_L1_2_RESIDENCY]	= XE_PMT_SAMPLE(176, 64, 0, 63),
};

static const struct {
	u32 guid;
	const struct xe_pmt_sample_def *samples;
} xe_pmt_guids[] = {
	{ 0x1e2f8200, bmg_punit_rev1 },	/* BMG G21 PUNIT rev1 */
	{ 0x1e2f8201, bmg_punit_rev2 },	/* BMG G21 PUNIT rev2 */
	{ 0x1e2f8202, bmg_punit_rev3 },	/* BMG G21 PUNIT rev3 */
	{ 0x1e2f8300, bmg_punit_rev1 },	/* BMG G31 PUNIT rev1 */
	{ 0x1e2f8301, bmg_punit_rev2 },	/* BMG G31 PUNIT rev2 */
	{ 0x1e2f8302, bmg_punit_rev3 },	/* BMG G31 PUNIT rev3 */
	{ 0x1e2fa030, cri_punit },	/* CRI PUNIT rev0 */
	{ 0x1e2fa031, cri_punit },	/* CRI PUNIT rev1 */
};

static const struct xe_pmt_sample_def *
xe_pmt_sample_def(struct xe_device *xe, u32 guid, enum xe_pmt_sample sample)
{
	const struct xe_pmt_sample_def *samples = NULL;
	int i;

	for (i = 0; i < ARRAY_SIZE(xe_pmt_guids); i++) {
		if (xe_pmt_guids[i].guid == guid) {
			samples = xe_pmt_guids[i].samples;
			break;
		}
	}

	/* A GUID that is not listed uses the latest table of its platform */
	if (!samples) {
		switch (xe->info.platform) {
		case XE_BATTLEMAGE:
			samples = bmg_punit_rev3;
			break;
		case XE_CRESCENTISLAND:
			samples = cri_punit;
			break;
		default:
			return NULL;
		}

		drm_warn_once(&xe->drm,
			      "PMT telemetry GUID 0x%08x is not listed, using the latest definition\n",
			      guid);
	}

	return samples[sample].size ? &samples[sample] : NULL;
}

/**
 * xe_pmt_read_sample - Read a PMT telemetry sample
 * @xe: valid xe device
 * @sample: sample to read
 * @val: returned value of the sample
 *
 * Read @sample from the PUNIT telemetry, as defined for the GUID of the
 * device.
 *
 * Context: Process context. Can sleep, waiting for the firmware, and takes
 * xe->pmt.lock.
 *
 * Return:
 * * -ENODATA device is not active
 * * -EINVAL unsupported platform, or invalid @sample
 * * -ENOENT the device has no PUNIT telemetry, or its telemetry does not
 *   have @sample
 * * 0 success
 * * or any error from xe_pmt_telem_read()
 */
int xe_pmt_read_sample(struct xe_device *xe, enum xe_pmt_sample sample, u64 *val)
{
	const struct xe_pmt_sample_def *def;
	u32 record;
	u64 data;
	u32 guid;
	int ret;

	xe_assert(xe, !IS_SRIOV_VF(xe));

	if (sample >= XE_PMT_SAMPLE_COUNT)
		return -EINVAL;

	if (xe->info.platform == XE_CRESCENTISLAND)
		record = XE_PMT_CRI_PUNIT;
	else
		record = XE_PMT_BMG_PUNIT;

	ret = xe_pmt_get_telem_guid(xe, record, &guid);
	if (ret)
		return ret;

	def = xe_pmt_sample_def(xe, guid, sample);
	if (!def)
		return -ENOENT;

	ret = xe_pmt_telem_read(xe->drm.dev, guid, &data, def->sample_id * sizeof(u64),
				sizeof(data));
	if (ret != sizeof(data))
		return ret < 0 ? ret : -EIO;

	*val = (data >> def->lsb) & GENMASK_ULL(def->size - 1, 0);

	return 0;
}

/**
 * xe_vsec_init - Initialize resources and add intel_vsec auxiliary
 * interface
 * @xe: valid xe instance
 */
void xe_vsec_init(struct xe_device *xe)
{
	struct intel_vsec_platform_info *info;
	struct device *dev = xe->drm.dev;
	enum xe_vsec platform;

	platform = get_platform_info(xe);
	if (platform == XE_VSEC_UNKNOWN)
		return;

	info = &xe_vsec_info[platform];
	if (!info->headers)
		return;

	switch (platform) {
	case XE_VSEC_BMG:
		xe->pmt.base_offset = BMG_TELEMETRY_OFFSET;
		info->priv_data = &xe_bmg_pmt_cb;
		break;

	case XE_VSEC_CRI:
		xe->pmt.base_offset = CRI_PMT_OFFSET;
		info->priv_data = &xe_cri_pmt_cb;

		xe->pmt.retry_count = 0;
		INIT_DELAYED_WORK(&xe->pmt.work, cri_late_bind_probe_work);

		if (!xe_sysctrl_is_oobmsm_fw_ready(xe)) {
			xe_pm_runtime_get_noresume(xe);
			queue_delayed_work(system_freezable_wq, &xe->pmt.work,
					   msecs_to_jiffies(VSEC_LATE_BIND_DELAY_MSEC));
			return;
		}
		break;

	case XE_VSEC_CRI_SURVIVABILITY:
		xe->pmt.base_offset = CRI_PMT_OFFSET;
		xe->pmt.survivability_mode = true;
		info->priv_data = &xe_cri_pmt_cb;
		xe->soc_remapper.set_telem_region(xe, CRI_IDX_TELEM_DISCOVERY);
		break;

	default:
		drm_err(&xe->drm, "Unsupported platform: %u\n", platform);
		return;
	}

	intel_vsec_register(dev, info);
}

/**
 * xe_vsec_remove - cleanup any outstanding resources
 * @xe: valid xe instance
 */
void xe_vsec_remove(struct xe_device *xe)
{
	/* Cleanup on Crescent Isle */
	if (xe->info.platform == XE_CRESCENTISLAND &&
	    xe->pmt.base_offset == CRI_PMT_OFFSET &&
	    disable_delayed_work_sync(&xe->pmt.work))
		xe_pm_runtime_put(xe);
}
MODULE_IMPORT_NS("INTEL_VSEC");
