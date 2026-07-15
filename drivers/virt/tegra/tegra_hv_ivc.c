// SPDX-License-Identifier: GPL-2.0-only
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/init.h>
#include <linux/errno.h>
#include <linux/types.h>
#include <linux/mutex.h>
#include <linux/interrupt.h>
#include <linux/of_irq.h>
#include <linux/slab.h>
#include <linux/io.h>
#include <linux/overflow.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/string.h>
#include <linux/irqdomain.h>
#include <linux/irq.h>
#include <linux/msi.h>
#include <linux/bitmap.h>
#include <linux/of_address.h>
#include <linux/irqchip/arm-gic-v3.h>
#include <asm-generic/msi.h>

#include <soc/tegra/virt/tegra_hv_ivc.h>
#include <soc/tegra/virt/tegra_hv.h>
#include <soc/tegra/ivc.h>

#define DRV_NAME	"tegra_hv_ivc"
#define ERR(...) pr_err(DRV_NAME ": " __VA_ARGS__)
/* Default to quiet; enable with dynamic debug if needed. */
#define INFO(...) pr_debug(DRV_NAME ": " __VA_ARGS__)

/* MSI configuration */
#define IVC_MAX_EVENT_ID	1024  /* Bitmap size - should cover all realistic event IDs */

/* Per-device MSI allocation tracking - optimized for cache line access */
struct ivc_msi_device {
	/* Runtime fields - first 24 bytes */
	u32 device_id;                      /* ITS Device ID - lookup key */
	u32 max_event_id;                   /* Highest event_id used */
	u32 num_vectors;                    /* Number of MSI vectors allocated */
	u32 _reserved_u32;                  /* Padding */
	unsigned int *irq_map;                   /* irq_map[event_id] = IRQ number */
	struct platform_device *msi_pdev;        /* Per-slot platform dev for MSI alloc/free */
	bool msi_pdev_owned;                     /* True if created by this driver */
	bool msi_parent_added;                   /* True if driver added msi-parent */

	/* Boot-time fields - scan-time only (128 bytes) */
	DECLARE_BITMAP(event_id_used, IVC_MAX_EVENT_ID); /* Bitmap of used event_ids */
} __aligned(64);  /* Align to cache line boundary */

struct tegra_hv_data {
	struct tegra_hv_ivc_layout layout;
	const struct ivc_info_page *info;
	int guestid;
	struct tegra_hv_guest_area *guest_ivc_info;
	struct hv_ivc *ivc_devs;
	u32 max_qid;
	struct device_node *dev;             /* Main tegra_hv_ivc DT node */
	struct device_node *its_node;        /* ITS DT node for MSI */
	struct device *platform_dev;         /* Platform device */
	struct irq_domain *its_domain;       /* VM's GIC ITS domain */
	struct ivc_msi_device *msi_devices;  /* Array of MSI devices */
	u32 num_msi_devices;            /* Number of unique MSI devices */
};

struct hv_ivc {
	struct tegra_hv_data	*hvd;

	/*
	 * ivc_devs are stored in an id-indexed array; this field indicates
	 * a valid array entry.
	 */
	int			valid;

	/* channel configuration */
	struct tegra_ivc	ivc;
	const struct tegra_hv_queue_data *qd;
	const struct ivc_shared_area *area;
	const struct tegra_hv_guest_area *givci;
	int			other_guestid;

	const struct tegra_hv_ivc_ops *cookie_ops;
	struct tegra_hv_ivc_cookie cookie;

	/* This lock synchronizes the reserved flag. */
	struct mutex		lock;
	int			reserved;
	int			reserved_by_external;

	char			name[16];
	int			irq;
	u32			queue_index;
};

#define cookie_to_ivc_dev(_cookie) \
	container_of(_cookie, struct hv_ivc, cookie)

static struct tegra_hv_data *tegra_hv_data;

static struct tegra_hv_notify_info ivc_notify;

static struct property interrupts_prop = {
	.name = "interrupts",
};

static struct tegra_hv_data *tegra_hv_get_hvd(void)
{
	if (!tegra_hv_data)
		return ERR_PTR(-EPROBE_DEFER);

	return tegra_hv_data;
}

/* IVC MSI Helper Functions */

static bool is_valid_msi_ipa(uint64_t ipa, const struct tegra_hv_notify_info *notify);

static bool is_msi_mode(const struct tegra_hv_queue_data *qd)
{
	if (!qd)
		return false;

	return qd->msi_device_id != U32_MAX &&
		is_valid_msi_ipa(qd->notify_addr, &ivc_notify);
}

static uint32_t get_notify_value(const struct tegra_hv_queue_data *qd)
{
	return qd->raise_irq;
}

/* MSI Domain Management Functions */

/* Forward declarations */
static void cleanup_msi_devices(struct tegra_hv_data *hvd);

/* Find MSI device entry for a given device_id */
static struct ivc_msi_device *find_msi_device(struct tegra_hv_data *hvd, uint32_t device_id)
{
	u32 i;

	for (i = 0; i < hvd->num_msi_devices; i++) {
		if (hvd->msi_devices[i].device_id == device_id)
			return &hvd->msi_devices[i];
	}
	return NULL;
}

/* Scan all IVC queues to identify MSI devices and event IDs */
static int scan_ivc_queues_for_msi(struct tegra_hv_data *hvd)
{
	struct hv_ivc *ivc;
	struct ivc_msi_device *dev;
	u32 i, num_devices = 0;
	u32 *device_ids;

	/* Validate max_qid to prevent integer overflow */
	if (hvd->max_qid >= U32_MAX - 1) {
		ERR("Invalid max_qid: %u\n", hvd->max_qid);
		return -EINVAL;
	}

	/* First pass: count unique device IDs */
	device_ids = kcalloc(hvd->max_qid + 1, sizeof(uint32_t), GFP_KERNEL);
	if (!device_ids)
		return -ENOMEM;

	for (i = 0; i <= hvd->max_qid; i++) {
		ivc = &hvd->ivc_devs[i];
		if (!ivc->valid || !ivc->qd)
			continue;

		if (is_msi_mode(ivc->qd)) {
			u32 j, found = 0;
			u32 device_id = ivc->qd->msi_device_id;

			/* Check if we've seen this device_id before */
			for (j = 0; j < num_devices; j++) {
				if (device_ids[j] == device_id) {
					found = 1;
					break;
				}
			}

			if (!found) {
				device_ids[num_devices++] = device_id;
			}
		}
	}

	if (num_devices == 0) {
		kfree(device_ids);
		return 0;
	}

	/* Allocate MSI device structures */
	hvd->msi_devices = kcalloc(num_devices, sizeof(struct ivc_msi_device), GFP_KERNEL);
	if (!hvd->msi_devices) {
		kfree(device_ids);
		return -ENOMEM;
	}
	hvd->num_msi_devices = num_devices;

	/* Initialize device structures */
	for (i = 0; i < num_devices; i++) {
		hvd->msi_devices[i].device_id = device_ids[i];
		hvd->msi_devices[i].max_event_id = 0;
		hvd->msi_devices[i].msi_pdev = NULL;
		hvd->msi_devices[i].msi_pdev_owned = false;
		hvd->msi_devices[i].msi_parent_added = false;
		bitmap_zero(hvd->msi_devices[i].event_id_used, IVC_MAX_EVENT_ID);
	}

	kfree(device_ids);

	/* Second pass: track event IDs per device */
	for (i = 0; i <= hvd->max_qid; i++) {
		ivc = &hvd->ivc_devs[i];
		if (!ivc->valid || !ivc->qd)
			continue;

		if (is_msi_mode(ivc->qd)) {
			u32 event_id = ivc->qd->msi_event_id;
			u32 device_id = ivc->qd->msi_device_id;

			dev = find_msi_device(hvd, device_id);
			if (!dev) {
				ERR("Failed to find MSI device for device_id=0x%x\n", device_id);
				return -EINVAL;
			}

			/* Validate event_id is not invalid sentinel value */
			if (event_id == U16_MAX) {
				ERR("ivc%u: event_id is invalid (U16_MAX)\n", ivc->qd->id);
				return -EINVAL;
			}

			/* Check if event_id fits in our bitmap (implementation limit) */
			if (event_id >= IVC_MAX_EVENT_ID) {
				ERR("ivc%u: event_id=%u exceeds bitmap size %d "
				    "(increase IVC_MAX_EVENT_ID)\n",
				    ivc->qd->id, event_id, IVC_MAX_EVENT_ID);
				return -EINVAL;
			}

			set_bit(event_id, dev->event_id_used);
			if (event_id > dev->max_event_id)
				dev->max_event_id = event_id;
		}
	}

	/* Print summary */
	for (i = 0; i < hvd->num_msi_devices; i++) {
		dev = &hvd->msi_devices[i];
		INFO("MSI Device 0x%x: max_event_id=%u, num_used=%u\n",
		     dev->device_id, dev->max_event_id,
		     (unsigned int)bitmap_weight(dev->event_id_used, IVC_MAX_EVENT_ID));
	}

	return 0;
}

/* MSI message write callback for IVC */
static void write_msi_msg_ivc(struct msi_desc *desc, struct msi_msg *msg)
{
	/*
	 * No action needed here. Unlike typical MSI devices that need
	 * address/data programmed into device registers, IVC uses a
	 * pre-mapped notify_va address for notifications. When IVC needs
	 * to signal the peer, it writes the event ID directly to notify_va
	 * (via writeq in ivc_raise_irq), which triggers the MSI interrupt.
	 */
}

/*
 * Lookup optional MSI slot DT node by slot index.
 * Note: DT property nvidia,msi-slot-id is used as a static slot tag
 * (0..N-1), not as the runtime ITS device ID.
 */
static struct device_node *find_ivc_msi_dt_node_by_slot(uint32_t slot_idx)
{
	struct device_node *np;
	u32 dt_slot_id;
	u32 expected_slot_id_0_based = slot_idx;

	for_each_compatible_node(np, NULL, "nvidia,tegra-hv-ivc-msi-device") {
		if (of_property_read_u32(np, "nvidia,msi-slot-id", &dt_slot_id))
			continue;
		/* Strict slot numbering: 0..(N-1) */
		if (dt_slot_id == expected_slot_id_0_based)
			return np; /* caller must of_node_put() */
	}

	return NULL;
}

/* Add msi-parent property to a specific device node */
static int setup_msi_parent_property_node(struct device_node *np,
					  struct tegra_hv_data *hvd,
					  u32 device_id,
					  bool *added)
{
	struct property *prop;
	struct property *old_prop;
	u32 *msi_map;
	const __be32 *old_map;
	int old_len;
	int ret;

	if (!np || !added) {
		ERR("Invalid DT node - cannot add msi-parent\n");
		return -EINVAL;
	}
	*added = false;

	/* Allocate property structure */
	prop = kzalloc(sizeof(*prop), GFP_KERNEL);
	if (!prop)
		return -ENOMEM;

	/* Allocate property value: [phandle, device_id] */
	msi_map = kzalloc(2 * sizeof(u32), GFP_KERNEL);
	if (!msi_map) {
		kfree(prop);
		return -ENOMEM;
	}

	/* Set property name and value */
	prop->name = "msi-parent";
	prop->length = 2 * sizeof(u32);
	prop->value = msi_map;

	/*
	 * Program runtime routing: msi-parent = <&its_phandle runtime_device_id>.
	 * runtime_device_id comes from queue metadata (dynamic), not from DT slot tag.
	 */
	msi_map[0] = cpu_to_be32(hvd->its_node->phandle);
	msi_map[1] = cpu_to_be32(device_id);

	/* Property already exists? Validate or update it */
	old_prop = of_find_property(np, "msi-parent", &old_len);
	if (old_prop) {
		old_map = old_prop->value;
		if (old_len == 2 * sizeof(u32) &&
		    old_map[0] == msi_map[0] &&
		    old_map[1] == msi_map[1]) {
			/* msi-parent already matches */
			kfree(msi_map);
			kfree(prop);
			return 0;
		}

		ERR("Node %pOF: msi-parent already exists with different value; add-only mode disallows update\n",
		    np);
		kfree(msi_map);
		kfree(prop);
		return -EINVAL;
	} else {
		ret = of_add_property(np, prop);
		if (ret) {
			ERR("Node %pOF: failed to add msi-parent property: %d\n", np, ret);
			kfree(msi_map);
			kfree(prop);
			return ret;
		}

		*added = true;
	}

	return 0;
}

/* Remove msi-parent property from a specific node (best-effort cleanup) */
static void cleanup_msi_parent_property_node(struct device_node *np)
{
	struct property *prop;
	int ret;

	if (!np)
		return;

	prop = of_find_property(np, "msi-parent", NULL);
	if (!prop)
		return;

	ret = of_remove_property(np, prop);
	if (ret) {
		ERR("Node %pOF: failed to remove msi-parent: %d\n", np, ret);
	} else {
	}
}

/* Get (or create) per-slot platform device for MSI allocation */
static struct platform_device *get_or_create_msi_pdev(struct device_node *np, bool *created)
{
	struct platform_device *pdev;

	if (!np || !created)
		return NULL;

	pdev = of_find_device_by_node(np);
	if (pdev) {
		*created = false;
		return pdev;
	}

	pdev = of_platform_device_create(np, NULL, NULL);
	if (!pdev)

		return NULL;

	*created = true;
	return pdev;
}

/* Allocate MSI vectors using main platform device (like legacy IRQ approach) */
static int allocate_msi_for_devices(struct tegra_hv_data *hvd)
{
	struct ivc_msi_device *dev;
	struct msi_desc *desc;
	u32 i;
	int ret;

	if (hvd->num_msi_devices == 0)
		return 0;

	/* Calculate vectors for each MSI device ID and pre-allocate maps */
	for (i = 0; i < hvd->num_msi_devices; i++) {
		dev = &hvd->msi_devices[i];
		dev->num_vectors = dev->max_event_id + 1;
		dev->irq_map = kcalloc(dev->num_vectors, sizeof(unsigned int), GFP_KERNEL);
		if (!dev->irq_map) {
			cleanup_msi_devices(hvd);
			return -ENOMEM;
		}
	}

	/* Allocate and map IRQs per MSI device ID */
	for (i = 0; i < hvd->num_msi_devices; i++) {
		unsigned int map_idx = 0;
		struct device_node *msi_np;

		dev = &hvd->msi_devices[i];

		/* Static slot lookup; runtime device_id is programmed into msi-parent data cell */
		msi_np = find_ivc_msi_dt_node_by_slot(i);
		if (!msi_np) {
			ERR("No MSI DT slot node found for slot %u (runtime device 0x%x)\n",
			    i, dev->device_id);
			cleanup_msi_devices(hvd);
			return -ENODEV;
		}

		ret = setup_msi_parent_property_node(msi_np, hvd, dev->device_id,
						     &dev->msi_parent_added);
		if (ret) {
			ERR("Failed to setup msi-parent on MSI DT node for device 0x%x: %d\n",
			    dev->device_id, ret);
			of_node_put(msi_np);
			cleanup_msi_devices(hvd);
			return ret;
		}

		dev->msi_pdev = get_or_create_msi_pdev(msi_np, &dev->msi_pdev_owned);
		of_node_put(msi_np);
		if (!dev->msi_pdev) {
			ERR("Failed to get/create MSI platform device for runtime device 0x%x\n",
			    dev->device_id);
			cleanup_msi_devices(hvd);
			return -ENODEV;
		}

		dev_set_msi_domain(&dev->msi_pdev->dev, hvd->its_domain);

		ret = platform_msi_domain_alloc_irqs(&dev->msi_pdev->dev, dev->num_vectors,
						     write_msi_msg_ivc);
		if (ret < 0) {
			ERR("Failed to allocate %u MSI vectors for device 0x%x: %d\n",
			    dev->num_vectors, dev->device_id, ret);
			cleanup_msi_devices(hvd);
			return ret;
		}

		/* Extract this allocation slice from the descriptor list */
		msi_for_each_desc(desc, &dev->msi_pdev->dev, MSI_DESC_ALL) {
			if (map_idx >= dev->num_vectors)
				break;
			dev->irq_map[map_idx] = desc->irq;
			map_idx++;
		}

		if (map_idx != dev->num_vectors) {
			ERR("Descriptor mapping mismatch for device 0x%x: expected %u, got %u\n",
			    dev->device_id, dev->num_vectors, map_idx);
			cleanup_msi_devices(hvd);
			return -EFAULT;
		}
	}

	return 0;
}

/* Find ITS and Platform MSI domain */
static int find_its_domain(struct tegra_hv_data *hvd)
{
	struct irq_domain *msi_domain;
	struct device_node *its_node;

	/* Find GIC ITS node in device tree */
	its_node = of_find_compatible_node(NULL, NULL, "arm,gic-v3-its");
	if (!its_node) {
		INFO("No GIC ITS node found - MSI mode not supported\n");
		hvd->its_domain = NULL;
		hvd->its_node = NULL;
		return 0;  /* Not fatal - just no MSI support */
	}

	/* Find Platform MSI domain */
	msi_domain = irq_find_matching_host(its_node, DOMAIN_BUS_PLATFORM_MSI);
	if (!msi_domain) {
		ERR("No Platform MSI domain found at %pOF\n", its_node);
		of_node_put(its_node);
		return -ENODEV;
	}

	hvd->its_domain = msi_domain;
	hvd->its_node = its_node;

	return 0;
}

/* Setup IRQ for GIC ITS mode - allocate LPI from GIC domain */
/* Setup IRQ for GIC ITS mode - lookup from pre-allocated pool */
static int setup_msi_irq(struct hv_ivc *ivc, struct device *parent_dev)
{
	struct tegra_hv_data *hvd = ivc->hvd;
	struct ivc_msi_device *dev;
	u32 device_id = ivc->qd->msi_device_id;
	u32 event_id = ivc->qd->msi_event_id;

	/* Validate event_id is not invalid sentinel value */
	if (event_id == U16_MAX) {
		ERR("ivc%u: event_id is invalid (U16_MAX)\n", ivc->qd->id);
		return -EINVAL;
	}

	/* Find the MSI device for this device_id */
	dev = find_msi_device(hvd, device_id);
	if (!dev) {
		ERR("ivc%u: MSI device 0x%x not found (device not scanned?)\n",
		    ivc->qd->id, device_id);
		return -ENODEV;
	}

	/* Validate event_id is within allocated range */
	if (event_id > dev->max_event_id) {
		ERR("ivc%u: event_id=%u exceeds max_event_id=%u for device 0x%x\n",
		    ivc->qd->id, event_id, dev->max_event_id, device_id);
		return -EINVAL;
	}

	/* Validate this event_id was seen during scan */
	if (!test_bit(event_id, dev->event_id_used)) {
		ERR("ivc%u: event_id=%u was not found during scan for device 0x%x\n",
		    ivc->qd->id, event_id, device_id);
		return -EINVAL;
	}

	/* Validate irq_map exists */
	if (!dev->irq_map) {
		ERR("ivc%u: irq_map not allocated for device 0x%x\n",
		    ivc->qd->id, device_id);
		return -EFAULT;
	}

	/* Get IRQ from mapping */
	ivc->irq = dev->irq_map[event_id];

	/* Validate IRQ is valid */
	if (!ivc->irq) {
		ERR("ivc%u: No IRQ mapped for device 0x%x, event_id=%u\n",
		    ivc->qd->id, device_id, event_id);
		return -EINVAL;
	}

	INFO("ivc%u: MSI IRQ - DeviceID=0x%x, EventID=%u, IRQ=%d\n",
	     ivc->qd->id, device_id, event_id, ivc->irq);

	return 0;
}

/* Cleanup IRQ resources per queue */
static void cleanup_msi(struct hv_ivc *ivc, struct device *parent_dev)
{
	/*
	 * For MSI mode: IRQs are allocated at device level, shared across queues.
	 * We don't free the IRQ here (that happens in cleanup_msi_devices during
	 * driver removal). Just clear the queue's reference to the IRQ.
	 *
	 * Note: If cookie_ops is set, tegra_hv_ivc_release_irq() already freed
	 * the IRQ handler before this function is called.
	 */
	if (is_msi_mode(ivc->qd))
		ivc->irq = 0;
}

/* Cleanup all MSI device allocations */
static void cleanup_msi_devices(struct tegra_hv_data *hvd)
{
	struct ivc_msi_device *dev;
	u32 i;

	if (!hvd->msi_devices)
		return;

	/* Remove msi-parent from static MSI slot nodes used during allocation */
	for (i = 0; i < hvd->num_msi_devices; i++) {
		struct device_node *msi_np;

		if (!hvd->msi_devices[i].msi_parent_added)
			continue;

		msi_np = find_ivc_msi_dt_node_by_slot(i);

		if (!msi_np)
			continue;
		cleanup_msi_parent_property_node(msi_np);
		of_node_put(msi_np);
	}

	/*
	 * Per logical MSI-device cleanup: clear vector ownership and free irq_maps.
	 * MSI descriptors are allocated per-slot platform device, so free each one.
	 */
	for (i = 0; i < hvd->num_msi_devices; i++) {
		dev = &hvd->msi_devices[i];
		if (dev->msi_pdev && dev->num_vectors > 0)
			platform_msi_domain_free_irqs(&dev->msi_pdev->dev);

		if (dev->msi_pdev) {
			if (dev->msi_pdev_owned)
				platform_device_unregister(dev->msi_pdev);
			else
				put_device(&dev->msi_pdev->dev);
			dev->msi_pdev = NULL;
			dev->msi_pdev_owned = false;
		}
		dev->msi_parent_added = false;

		dev->num_vectors = 0;
		dev->max_event_id = 0;
		bitmap_zero(dev->event_id_used, IVC_MAX_EVENT_ID);

		kfree(dev->irq_map);
		dev->irq_map = NULL;
	}

	kfree(hvd->msi_devices);
	hvd->msi_devices = NULL;
	hvd->num_msi_devices = 0;

}

/**
 * @brief Validate IPA address is within MSI region bounds
 *
 * Checks if the provided IPA falls within the MSI notification region.
 * Performs overflow detection on region boundary calculation.
 *
 * @param[in] ipa    IPA address to validate
 * @param[in] notify Notification info containing MSI region bounds
 *
 * @return true if IPA is within MSI region, false otherwise
 */
static bool is_valid_msi_ipa(uint64_t ipa, const struct tegra_hv_notify_info *notify)
{
	uint64_t region_end;

	if (notify == NULL)
		return false;

	if (notify->msi_region_size == 0UL)
		return false;

	if (ipa < notify->msi_region_base_ipa)
		return false;

	region_end = notify->msi_region_base_ipa + notify->msi_region_size;
	if (region_end < notify->msi_region_base_ipa)
		return false;

	return ipa < region_end;
}

/**
 * @brief Validate IPA address is within trap region bounds
 *
 * Checks if the provided IPA falls within the trap notification region.
 * Performs overflow detection on region boundary calculation.
 *
 * @param[in] ipa    IPA address to validate
 * @param[in] notify Notification info containing trap region bounds
 *
 * @return true if IPA is within trap region, false otherwise
 */
static bool is_valid_trap_ipa(uint64_t ipa, const struct tegra_hv_notify_info *notify)
{
	uint64_t region_end;

	if (notify == NULL)
		return false;

	if (notify->trap_region_size == 0UL)
		return false;

	if (ipa < notify->trap_region_base_ipa)
		return false;

	region_end = notify->trap_region_base_ipa + notify->trap_region_size;
	if (region_end < notify->trap_region_base_ipa)
		return false;

	return ipa < region_end;
}

static void ivc_raise_irq(struct tegra_ivc *ivc_channel, void *data)
{
	struct hv_ivc *ivc = container_of(ivc_channel, struct hv_ivc, ivc);
	u32 notify_val;

	if (WARN_ON(!ivc->cookie.notify_va))
		return;

	notify_val = get_notify_value(ivc->qd);

	/* MSI mode: 64-bit write, Legacy/Trap: 32-bit write */
	if (is_msi_mode(ivc->qd)) {
		writeq(notify_val, (void __iomem *)ivc->cookie.notify_va);
	} else {
		*ivc->cookie.notify_va = notify_val;
	}
}

static int tegra_hv_add_ivc(struct tegra_hv_data *hvd,
			    const struct tegra_hv_queue_data *qd, u32 index)
{
	struct hv_ivc *ivc;
	int ret;
	int rx_first;
	struct iosys_map rx_map, tx_map;
	u32 i;
	u64 va_offset;

	ivc = &hvd->ivc_devs[qd->id];
	if (ivc->valid) {
		ERR("ivc%u: duplicate queue id encountered\n", qd->id);
		return -EINVAL;
	}
	ivc->valid = 1;
	ivc->hvd = hvd;
	ivc->qd = qd;

	if (qd->peers[0] == hvd->guestid)
		ivc->other_guestid = qd->peers[1];
	else if (qd->peers[1] == hvd->guestid)
		ivc->other_guestid = qd->peers[0];
	else {
		ERR("ivc%u: guest %d is not part of queue peers (%d, %d)\n",
		    qd->id, hvd->guestid, qd->peers[0], qd->peers[1]);
		return -EINVAL;
	}

	/*
	 * Locate the guest_ivc_info representing the remote guest accessed
	 * through this channel.
	 */
	for (i = 0; i < hvd->info->nr_areas; i++) {
		if (hvd->info->areas[i].guest == ivc->other_guestid) {
			ivc->givci = &hvd->guest_ivc_info[i];
			ivc->area = &hvd->info->areas[i];
			break;
		}
	}
	if (i == hvd->info->nr_areas) {
		ERR("ivc%u: failed to resolve peer guest shared area\n", qd->id);
		return -EINVAL;
	}

	if (!ivc->givci->shmem) {
		ERR("ivc%u: peer shared memory not mapped\n", qd->id);
		return -EINVAL;
	}

	mutex_init(&ivc->lock);

	if (qd->peers[0] == qd->peers[1]) {
		/*
		 * The queue ids of loopback queues are always consecutive, so
		 * the even-numbered one receives in the first area.
		 */
		rx_first = (qd->id & 1) == 0;
	} else {
		rx_first = hvd->guestid == qd->peers[0];
	}

	if (qd->offset >= ivc->givci->length) {
		ERR("ivc%u: invalid queue offset %u >= area length %zu\n",
		    qd->id, qd->offset, ivc->givci->length);
		return -EINVAL;
	}
	if ((uint64_t)qd->offset + (uint64_t)qd->size * 2ULL > ivc->givci->length) {
		ERR("ivc%u: queue memory exceeds area (offset=%u size=%u area=%zu)\n",
		    qd->id, qd->offset, qd->size, ivc->givci->length);
		return -EINVAL;
	}

	rx_map.is_iomem = false;
	tx_map.is_iomem = false;
	if (rx_first) {
		rx_map.vaddr = (void *)ivc->givci->shmem + qd->offset;
		tx_map.vaddr = (void *)ivc->givci->shmem + qd->offset + qd->size;
	} else {
		tx_map.vaddr = (void *)ivc->givci->shmem + qd->offset;
		rx_map.vaddr = (void *)ivc->givci->shmem + qd->offset + qd->size;
	}

	ret = snprintf(ivc->name, sizeof(ivc->name), "ivc%u", qd->id);
	if (ret < 0)
		return -EINVAL;

	ivc->queue_index = index;

	if (is_valid_msi_ipa(qd->notify_addr, &ivc_notify)) {
		va_offset = qd->notify_addr - ivc_notify.msi_region_base_ipa;
		ivc->cookie.notify_va =
			(uint32_t *)(ivc_notify.msi_region_base_va +
			va_offset);
	} else if (is_valid_trap_ipa(qd->notify_addr, &ivc_notify)) {
		va_offset = qd->notify_addr - ivc_notify.trap_region_base_ipa;
		ivc->cookie.notify_va =
			(uint32_t *)(ivc_notify.trap_region_base_va +
			va_offset);
	} else {
		if (WARN_ON(!ivc->cookie.notify_va))
			return -EINVAL;
	}

	ret = tegra_ivc_init(&ivc->ivc, NULL, &rx_map, 0, &tx_map, 0, qd->nframes,
			qd->frame_size, ivc_raise_irq, ivc);
	if (ret != 0) {
		ERR("failed to init ivc queue #%u\n", qd->id);
		return  ret;
	}

	/* We may have rebooted, so the channel could be active. */
	ret = tegra_ivc_channel_sync(&ivc->ivc);
	if (ret != 0)
		return  ret;

	INFO("added %s\n", ivc->name);

	return 0;
}

/*
 * Safe validation for tainted data from ioremap_cache
 * Returns validated ivc_info_page pointer or NULL on failure
 * Fixes tainted_data_downcast and parm_assign violations
 */
static struct ivc_info_page *validate_ivc_info_page(void __iomem *mapped_mem,
						    size_t size)
{
	struct ivc_info_page *info;
	uint32_t nr_queues;
	uint32_t nr_areas;
	uint32_t nr_mempools;
	size_t required_size;
	size_t tmp_size;

	if (!mapped_mem || size < sizeof(struct ivc_info_page)) {
		ERR("validate_ivc_info_page: Invalid parameters\n");
		return NULL;
	}

	/* Temporary access to validate header fields - still tainted at this point */
	info = (struct ivc_info_page *)mapped_mem;

	/* Read and validate critical fields that determine memory layout */
	nr_queues = info->nr_queues;
	nr_areas = info->nr_areas;
	nr_mempools = info->nr_mempools;

	/* Validate nr_queues against known safe bounds */
	if (nr_queues == 0U || nr_queues > PCT_MAX_NUM_IVC_QUEUES) {
		ERR("validate_ivc_info_page: Invalid nr_queues: %u\n", nr_queues);
		return NULL;
	}

	if (nr_areas == 0U || nr_areas > MAX_NUM_GUESTS) {
		ERR("validate_ivc_info_page: Invalid nr_areas: %u\n", nr_areas);
		return NULL;
	}

	if (nr_mempools > PCT_MAX_NUM_MEMPOOLS) {
		ERR("validate_ivc_info_page: Invalid nr_mempools: %u\n",
		    nr_mempools);
		return NULL;
	}

	required_size = sizeof(*info);
	if (check_mul_overflow((size_t)nr_areas, sizeof(struct ivc_shared_area),
			       &tmp_size) ||
	    check_add_overflow(required_size, tmp_size, &required_size) ||
	    check_mul_overflow((size_t)nr_queues,
			       sizeof(struct tegra_hv_queue_data), &tmp_size) ||
	    check_add_overflow(required_size, tmp_size, &required_size) ||
	    check_mul_overflow((size_t)nr_mempools, sizeof(struct ivc_mempool),
			       &tmp_size) ||
	    check_add_overflow(required_size, tmp_size, &required_size) ||
	    required_size > size) {
		ERR("validate_ivc_info_page: Invalid layout size (queues=%u areas=%u mempools=%u)\n",
		    nr_queues, nr_areas, nr_mempools);
		return NULL;
	}

	/* Additional validation for other critical fields */
	if (info->trap_region_size > 0 && info->trap_region_base_ipa == 0) {
		ERR("validate_ivc_info_page: Invalid trap region configuration\n");
		return NULL;
	}

	if (info->msi_region_size > 0 && info->msi_region_base_ipa == 0) {
		ERR("validate_ivc_info_page: Invalid MSI region configuration\n");
		return NULL;
	}

	return info;
}

int tegra_hv_ivc_layout_init(struct tegra_hv_ivc_layout *layout,
			     int (*read_ivc_info)(uint64_t *ivc_info_page_pa))
{
	uint64_t info_page;
	void __iomem *mapped_mem;
	uint32_t i;
	int ret;

	if (!layout || !read_ivc_info)
		return -EINVAL;

	memset(layout, 0, sizeof(*layout));

	ret = read_ivc_info(&info_page);
	if (ret != 0)
		return ret;

	mapped_mem = ioremap_cache(info_page, IVC_INFO_PAGE_SIZE);
	if (mapped_mem == NULL) {
		ERR("failed to map IVC info page (%llx)\n", info_page);
		return -ENOMEM;
	}

	/* Validate tainted data before assignment */
	layout->info = validate_ivc_info_page(mapped_mem, IVC_INFO_PAGE_SIZE);
	if (layout->info == NULL) {
		ERR("IVC info page validation failed\n");
		iounmap(mapped_mem);
		return -EINVAL;
	}

	/*
	 *  Map IVC Trap MMIO Notification region
	 */
	layout->notify.trap_region_base_ipa =
		layout->info->trap_region_base_ipa;
	layout->notify.trap_region_size = layout->info->trap_region_size;
	if (layout->notify.trap_region_size != 0UL) {
		if (WARN_ON(layout->notify.trap_region_base_ipa == 0UL)) {
			ret = -EINVAL;
			goto err;
		}
		if (WARN_ON(layout->notify.trap_region_base_va != 0UL)) {
			ret = -EINVAL;
			goto err;
		}
		layout->notify.trap_region_end_ipa =
			layout->notify.trap_region_base_ipa +
			layout->notify.trap_region_size - 1UL;
		layout->notify.trap_region_base_va =
			(uintptr_t)ioremap_cache(
				layout->notify.trap_region_base_ipa,
				layout->notify.trap_region_size);
		if (layout->notify.trap_region_base_va == 0UL) {
			ERR("failed to map trap ipa notification page\n");
			ret = -ENOMEM;
			goto err;
		}
	}

	/*
	 *  Map IVC MSI Notification region
	 */
	layout->notify.msi_region_base_ipa = layout->info->msi_region_base_ipa;
	layout->notify.msi_region_size = layout->info->msi_region_size;
	if (layout->notify.msi_region_size != 0UL) {
		if (WARN_ON(layout->notify.msi_region_base_ipa == 0UL)) {
			ret = -EINVAL;
			goto err;
		}
		if (WARN_ON(layout->notify.msi_region_base_va != 0UL)) {
			ret = -EINVAL;
			goto err;
		}
		layout->notify.msi_region_end_ipa =
			layout->notify.msi_region_base_ipa +
			layout->notify.msi_region_size - 1UL;
		layout->notify.msi_region_base_va =
			(uintptr_t)ioremap_cache(
				layout->notify.msi_region_base_ipa,
				layout->notify.msi_region_size);
		if (layout->notify.msi_region_base_va == 0UL) {
			ERR("failed to map msi ipa notification page\n");
			ret = -ENOMEM;
			goto err;
		}
	}

	layout->guest_ivc_info = kzalloc(layout->info->nr_areas *
			sizeof(*layout->guest_ivc_info), GFP_KERNEL);
	if (layout->guest_ivc_info == NULL) {
		ERR("failed to allocate %u-entry givci\n",
				layout->info->nr_areas);
		ret = -ENOMEM;
		goto err;
	}

	for (i = 0; i < layout->info->nr_areas; i++) {
		layout->guest_ivc_info[i].shmem = (uintptr_t)ioremap_cache(
				layout->info->areas[i].pa,
				layout->info->areas[i].size);
		if (layout->guest_ivc_info[i].shmem == 0) {
			ERR("can't map area for guest %u (%llx)\n",
					layout->info->areas[i].guest,
					layout->info->areas[i].pa);
			ret = -ENOMEM;
			goto err;
		}
		layout->guest_ivc_info[i].length =
			layout->info->areas[i].size;
	}

	return 0;
err:
	tegra_hv_ivc_layout_release(layout);

	return ret;
}
EXPORT_SYMBOL(tegra_hv_ivc_layout_init);

void tegra_hv_ivc_layout_release(struct tegra_hv_ivc_layout *layout)
{
	uint32_t i;

	if (!layout)
		return;

	if (layout->guest_ivc_info && layout->info) {
		for (i = 0; i < layout->info->nr_areas; i++) {
			if (layout->guest_ivc_info[i].shmem)
				iounmap((void __iomem *)layout->guest_ivc_info[i].shmem);
		}
	}

	kfree(layout->guest_ivc_info);
	layout->guest_ivc_info = NULL;

	if (layout->notify.trap_region_base_va) {
		iounmap((void __iomem *)layout->notify.trap_region_base_va);
		layout->notify.trap_region_base_va = 0UL;
		layout->notify.trap_region_base_ipa = 0;
		layout->notify.trap_region_end_ipa = 0;
		layout->notify.trap_region_size = 0;
	}

	if (layout->notify.msi_region_base_va) {
		iounmap((void __iomem *)layout->notify.msi_region_base_va);
		layout->notify.msi_region_base_va = 0UL;
		layout->notify.msi_region_base_ipa = 0;
		layout->notify.msi_region_end_ipa = 0;
		layout->notify.msi_region_size = 0;
	}

	if (layout->info) {
		iounmap((void __iomem *)layout->info);
		layout->info = NULL;
	}
}
EXPORT_SYMBOL(tegra_hv_ivc_layout_release);

uint32_t tegra_hv_get_max_qid(const struct ivc_info_page *info)
{
	uint32_t max_qid = 0;
	uint32_t i;

	for (i = 0; i < info->nr_queues; i++) {
		const struct tegra_hv_queue_data *qd =
				&ivc_info_queue_array(info)[i];

		if (qd->id > max_qid)
			max_qid = qd->id;
	}

	return max_qid;
}
EXPORT_SYMBOL(tegra_hv_get_max_qid);

int tegra_hv_add_ivc_interrupts(struct device_node *dev,
				const struct ivc_info_page *info,
				struct property *prop)
{
	struct device_node *p;
	uint32_t intr_property_size;
	uint32_t *interrupts_arr;
	uint32_t i, result;

	p = of_irq_find_parent(dev);
	if (!p) {
		ERR("Get interrupt parent failed\n");
		return -ENODEV;
	}

	if (of_property_read_u32(p, "#interrupt-cells", &intr_property_size)) {
		ERR("Get interrupt-cells failed\n");
		of_node_put(p);
		return -ENODEV;
	}

	if (check_mul_overflow(info->nr_queues, intr_property_size, &result)) {
		ERR("%s: operation got overflown.\n", __func__);
		of_node_put(p);
		return -EAGAIN;
	}

	/*
	 * Allocate array for interrupts property.
	 * Note: Do not free this, of_add_property does not copy the structure.
	 */
	interrupts_arr = kzalloc(result * sizeof(uint32_t), GFP_KERNEL);
	if (!interrupts_arr) {
		ERR("failed to allocate array for interrupts property\n");
		of_node_put(p);
		return -ENOMEM;
	}

	for (i = 0; i < info->nr_queues; i++) {
		const struct tegra_hv_queue_data *qd =
				&ivc_info_queue_array(info)[i];

		/* Skip MSI mode queues - they don't use legacy interrupts property */
		if (is_msi_mode(qd)) {
			continue;
		}

		/* 0 => SPI */
		interrupts_arr[(i * intr_property_size)] =
			(__force uint32_t)cpu_to_be32(0);
		/* IRQ id in SPI namespace */
		interrupts_arr[(i * intr_property_size) + 1] =
			(__force uint32_t)cpu_to_be32(qd->irq - 32);
		/* 0x1 == low-to-high edge */
		interrupts_arr[(i * intr_property_size) + 2] =
			(__force uint32_t)cpu_to_be32(0x1);
		/* The 4th cell is a phandle to a node describing a set of CPUs this
		 * interrupt is affine to. The interrupt must be a PPI, and the node
		 * pointed must be a subnode of the "ppi-partitions" subnode. For
		 * interrupt types other than PPI or PPIs that are not partitioned,
		 * this cell must be zero. See the "ppi-partitions" node description below.
		 */
		if (intr_property_size > 3)
			interrupts_arr[(i * intr_property_size) + 3] =
				(__force uint32_t)cpu_to_be32(0);
	}

	prop->name = "interrupts";
	prop->length = info->nr_queues * sizeof(uint32_t) * intr_property_size;
	prop->value = interrupts_arr;

	/* Check if property already exists */
	if (of_find_property(dev, "interrupts", NULL)) {
		INFO("interrupts property already exists, updating instead\n");
		kfree(interrupts_arr);
		of_node_put(p);
		/* Property already exists - this is OK, continue */
		return 0;
	}

	if (of_add_property(dev, prop)) {
		ERR("failed to add interrupts property\n");
		kfree(interrupts_arr);
		of_node_put(p);
		return -EACCES;
	}

	of_node_put(p);
	return 0;
}
EXPORT_SYMBOL(tegra_hv_add_ivc_interrupts);

static int tegra_hv_ivc_setup(struct tegra_hv_data *hvd)
{
	uint32_t i;
	uint64_t ivcsize = 0;
	int ret;

	hvd->dev = of_find_compatible_node(NULL, NULL, "nvidia,tegra_hv_ivc");
	if (!hvd->dev) {
		ERR("could not find hv node\n");
		return -ENODEV;
	}

	ret = hyp_read_gid(&hvd->guestid);
	if (ret != 0) {
		ERR("Failed to read guest id\n");
		return -ENODEV;
	}

	if (hvd->guestid >= NGUESTS_MAX) {
		ERR("Failed to read valid guest id\n");
		return -EINVAL;
	}

	ret = tegra_hv_ivc_layout_init(&hvd->layout, hyp_read_ivc_info);
	if (ret != 0) {
		ERR("failed to obtain IVC info page: %d\n", ret);
		return ret;
	}

	hvd->info = hvd->layout.info;
	hvd->guest_ivc_info = hvd->layout.guest_ivc_info;
	ivc_notify = hvd->layout.notify;

	hvd->max_qid = tegra_hv_get_max_qid(hvd->info);

	ret = tegra_hv_add_ivc_interrupts(hvd->dev, hvd->info, &interrupts_prop);
	if (ret != 0) {
		ERR("failed to add interrupts property\n");
		return ret;
	}

	hvd->ivc_devs = kzalloc((hvd->max_qid + 1) * sizeof(*hvd->ivc_devs),
			GFP_KERNEL);
	if (hvd->ivc_devs == NULL) {
		ERR("failed to allocate %u-entry ivc_devs array\n",
				hvd->info->nr_queues);
		return -ENOMEM;
	}

	/* instantiate the IVC */
	ivcsize = 0;
	for (i = 0; i < hvd->info->nr_queues; i++) {
		const struct tegra_hv_queue_data *qd =
				&ivc_info_queue_array(hvd->info)[i];

		/* Validate qd->id before using as offset */
		if (qd->id > hvd->max_qid) {
			ERR("Invalid queue ID %u > max_qid %u\n",
			    qd->id, hvd->max_qid);
			return -EINVAL;
		}
		ret = tegra_hv_add_ivc(hvd, qd, i);
		if (ret != 0) {
			ERR("failed to add queue #%u\n", qd->id);
			return ret;
		}

		ivcsize += qd->size;
		if (ivcsize < qd->size)
			return -EOVERFLOW;
	}

#ifndef CONFIG_KERNEL_BUILD_WITH_PROD_DEFCONFIG
	INFO("Memory usage: ivc:0x%llx\n", ivcsize);
#endif

	return 0;
}

static struct hv_ivc *tegra_hv_ivc_device_by_id(struct tegra_hv_data *hvd, uint32_t id)
{
	if (id > hvd->max_qid) {
		return NULL;
	} else {
		struct hv_ivc *ivc = &hvd->ivc_devs[id];

		if (ivc->valid)
			return ivc;
		else
			return NULL;
	}
}

static void tegra_hv_ivc_cleanup(struct tegra_hv_data *hvd)
{
	if (!hvd)
		return;

	if (hvd->ivc_devs) {
		kfree(hvd->ivc_devs);
		hvd->ivc_devs = NULL;
	}

	tegra_hv_ivc_layout_release(&hvd->layout);
	hvd->guest_ivc_info = NULL;
	hvd->info = NULL;

	if (hvd->its_node) {
		of_node_put(hvd->its_node);
		hvd->its_node = NULL;
	}

	if (hvd->dev) {
		of_node_put(hvd->dev);
		hvd->dev = NULL;
	}

	memset(&ivc_notify, 0, sizeof(ivc_notify));
}

static int ivc_dump(struct hv_ivc *ivc)
{
	INFO("IVC#%d: IRQ=%d(%d) nframes=%d frame_size=%d offset=%d\n",
			ivc->qd->id, ivc->irq, ivc->qd->irq,
			ivc->qd->nframes, ivc->qd->frame_size, ivc->qd->offset);

	return 0;
}

static void tegra_hv_ivc_handle_notification(struct hv_ivc *ivc)
{
	struct tegra_hv_ivc_cookie *ivck = &ivc->cookie;

	/* This function should only be used when callbacks are specified. */
	if (!ivc->cookie_ops)
		return;

	/* there are data in the queue, callback */
	if (ivc->cookie_ops->rx_rdy && tegra_ivc_can_read(&ivc->ivc))
		ivc->cookie_ops->rx_rdy(ivck);

	/* there is space in the queue to write, callback */
	if (ivc->cookie_ops->tx_rdy && tegra_ivc_can_write(&ivc->ivc))
		ivc->cookie_ops->tx_rdy(ivck);
}

static irqreturn_t ivc_dev_cookie_irq_handler(int irq, void *data)
{
	struct hv_ivc *ivcd = data;

	tegra_hv_ivc_handle_notification(ivcd);
	return IRQ_HANDLED;
}

static void tegra_hv_ivc_release_irq(struct hv_ivc *ivc)
{
	if (!ivc)
		return;
	free_irq(ivc->irq, ivc);
}

static int tegra_hv_ivc_request_cookie_irq(struct hv_ivc *ivcd)
{
	return request_irq(ivcd->irq, ivc_dev_cookie_irq_handler, 0,
			ivcd->name, ivcd);
}

struct tegra_hv_ivc_cookie *tegra_hv_ivc_reserve(struct device_node *dn,
		int id, const struct tegra_hv_ivc_ops *ops)
{
	struct tegra_hv_data *hvd = tegra_hv_get_hvd();
	struct hv_ivc *ivc;
	struct tegra_hv_ivc_cookie *ivck;
	int ret;

	if (IS_ERR(hvd))
		return (void *)hvd;

	ivc = tegra_hv_ivc_device_by_id(hvd, id);
	if (ivc == NULL)
		return ERR_PTR(-ENODEV);

	mutex_lock(&ivc->lock);
	if (ivc->reserved) {
		ret = -EBUSY;
	} else {
		ivc->reserved = 1;
		ret = 0;
	}
	mutex_unlock(&ivc->lock);

	if (ret != 0)
		return ERR_PTR(ret);

	/* Get IRQ on first reserve */
	if (ivc->irq == 0) {
		if (is_msi_mode(ivc->qd)) {
			/* GIC ITS MSI mode - use platform MSI APIs */
			ret = setup_msi_irq(ivc, hvd->platform_dev);
			if (ret) {
				mutex_lock(&ivc->lock);
				ivc->reserved = 0;
				mutex_unlock(&ivc->lock);
				return ERR_PTR(ret);
			}
		} else {
			/* Legacy mode - get IRQ from device tree */

			ret = of_irq_get(hvd->dev, ivc->queue_index);

			if (ret <= 0) {
				ERR("Unable to get irq for ivc%u (queue_index=%u): ret=%d\n",
				    ivc->qd->id, ivc->queue_index, ret);
				ERR("  hvd->dev=%pOF\n", hvd->dev);
				ERR("  Has 'interrupts' property: %s\n",
				    of_find_property(hvd->dev, "interrupts", NULL) ? "YES" : "NO");
				ERR("  Has 'msi-parent' property: %s\n",
				    of_find_property(hvd->dev, "msi-parent", NULL) ? "YES" : "NO");
				mutex_lock(&ivc->lock);
				ivc->reserved = 0;
				mutex_unlock(&ivc->lock);
				return ERR_PTR(ret);
			}
			ivc->irq = ret;
		}
	}

	ivc->cookie_ops = ops;

	ivck = &ivc->cookie;
	ivck->irq = ivc->irq;
	ivck->peer_vmid = ivc->other_guestid;
	ivck->nframes = ivc->qd->nframes;
	ivck->frame_size = ivc->qd->frame_size;

	if (ivc->cookie_ops) {
		tegra_hv_ivc_handle_notification(ivc);
		/* request our irq */
		ret = tegra_hv_ivc_request_cookie_irq(ivc);
		if (ret) {
			mutex_lock(&ivc->lock);
			if (!ivc->reserved) {
				mutex_unlock(&ivc->lock);
				return ERR_PTR(-EINVAL);
			}
			ivc->reserved = 0;
			mutex_unlock(&ivc->lock);
			return ERR_PTR(ret);
		}
	}

	/* return pointer to the cookie */
	return ivck;
}
EXPORT_SYMBOL(tegra_hv_ivc_reserve);

void tegra_hv_ivc_notify(struct tegra_hv_ivc_cookie *ivck)
{
	struct hv_ivc *ivc;
	uint32_t notify_val;

	if (ivck == NULL)
		return;

	ivc = cookie_to_ivc_dev(ivck);
	if (!ivc->reserved) {
		pr_err("%s: Error ivc queue is not reserved\n", __func__);
		return;
	}

	if (WARN_ON(!ivc->cookie.notify_va))
		return;

	notify_val = get_notify_value(ivc->qd);

	/* MSI mode: 64-bit write, Legacy/Trap: 32-bit write */
	if (is_msi_mode(ivc->qd)) {
		/* GIC ITS expects 64-bit write with event ID */
		writeq(notify_val, (void __iomem *)ivc->cookie.notify_va);
	} else {
		/* Legacy trap mode: 32-bit write */
		*ivc->cookie.notify_va = notify_val;
	}
}
EXPORT_SYMBOL(tegra_hv_ivc_notify);

int tegra_hv_ivc_get_info(struct tegra_hv_ivc_cookie *ivck, uint64_t *pa,
			  uint64_t *size)
{
	struct hv_ivc *ivc;
	int ret;

	if (ivck == NULL)
		return -EINVAL;

	ivc = cookie_to_ivc_dev(ivck);

	mutex_lock(&ivc->lock);
	if (ivc->reserved) {
		*pa = ivc->area->pa;
		*size = ivc->area->size;
		ret = 0;
	} else {
		ret = -EINVAL;
	}
	mutex_unlock(&ivc->lock);

	return ret;
}
EXPORT_SYMBOL(tegra_hv_ivc_get_info);

int tegra_hv_ivc_unreserve(struct tegra_hv_ivc_cookie *ivck)
{
	struct hv_ivc *ivc;
	int ret;

	if (ivck == NULL)
		return -EINVAL;

	ivc = cookie_to_ivc_dev(ivck);

	mutex_lock(&ivc->lock);
	if (ivc->reserved) {
		if (ivc->cookie_ops)
			tegra_hv_ivc_release_irq(ivc);
		ivc->cookie_ops = NULL;
		ivc->reserved = 0;

		/* Free MSI domain if in GIC ITS mode */
		cleanup_msi(ivc, ivc->hvd->platform_dev);

		tegra_ivc_clean_queue_data(&ivc->ivc);
		ret = 0;
	} else {
		ret = -EINVAL;
	}
	mutex_unlock(&ivc->lock);

	return ret;
}
EXPORT_SYMBOL(tegra_hv_ivc_unreserve);

bool tegra_hv_ivc_reserve_id(uint32_t id)
{
	struct tegra_hv_data *hvd = tegra_hv_get_hvd();
	struct hv_ivc *ivc;
	bool reserved = false;

	if (IS_ERR(hvd))
		return false;

	ivc = tegra_hv_ivc_device_by_id(hvd, id);
	if (ivc == NULL)
		return false;

	mutex_lock(&ivc->lock);
	if (!ivc->reserved) {
		ivc->reserved = 1;
		ivc->reserved_by_external = 1;
		reserved = true;
	}
	mutex_unlock(&ivc->lock);

	return reserved;
}
EXPORT_SYMBOL(tegra_hv_ivc_reserve_id);

void tegra_hv_ivc_unreserve_id(uint32_t id)
{
	struct tegra_hv_data *hvd = tegra_hv_get_hvd();
	struct hv_ivc *ivc;

	if (IS_ERR(hvd))
		return;

	ivc = tegra_hv_ivc_device_by_id(hvd, id);
	if (ivc == NULL)
		return;

	mutex_lock(&ivc->lock);
	if (ivc->reserved_by_external) {
		ivc->reserved = 0;
		ivc->reserved_by_external = 0;
	}
	mutex_unlock(&ivc->lock);
}
EXPORT_SYMBOL(tegra_hv_ivc_unreserve_id);

int tegra_hv_ivc_write(struct tegra_hv_ivc_cookie *ivck, const void *buf,
		int size)
{
	struct hv_ivc *ivc;

	if (ivck == NULL)
		return -EINVAL;

	ivc = cookie_to_ivc_dev(ivck);
	if (!ivc->reserved) {
		pr_err("%s: Error ivc queue is not reserved\n", __func__);
		return -EPERM;
	}

	return tegra_ivc_write(&ivc->ivc, NULL, buf, size);
}
EXPORT_SYMBOL(tegra_hv_ivc_write);

int tegra_hv_ivc_write_user(struct tegra_hv_ivc_cookie *ivck, const void __user *buf,
		int size)
{
	struct hv_ivc *ivc;

	if (ivck == NULL)
		return -EINVAL;

	ivc = cookie_to_ivc_dev(ivck);
	if (!ivc->reserved) {
		pr_err("%s: Error ivc queue is not reserved\n", __func__);
		return -EPERM;
	}

	return tegra_ivc_write(&ivc->ivc, buf, NULL, size);
}
EXPORT_SYMBOL(tegra_hv_ivc_write_user);

int tegra_hv_ivc_read(struct tegra_hv_ivc_cookie *ivck, void *buf, int size)
{
	struct hv_ivc *ivc;

	if (ivck == NULL)
		return -EINVAL;

	ivc = cookie_to_ivc_dev(ivck);
	if (!ivc->reserved) {
		pr_err("%s: Error ivc queue is not reserved\n", __func__);
		return -EPERM;
	}

	return tegra_ivc_read(&ivc->ivc, NULL, buf, size);
}
EXPORT_SYMBOL(tegra_hv_ivc_read);

int tegra_hv_ivc_read_user(struct tegra_hv_ivc_cookie *ivck, void __user *buf, int size)
{
	struct hv_ivc *ivc;

	if (ivck == NULL)
		return -EINVAL;

	ivc = cookie_to_ivc_dev(ivck);
	if (!ivc->reserved) {
		pr_err("%s: Error ivc queue is not reserved\n", __func__);
		return -EPERM;
	}

	return tegra_ivc_read(&ivc->ivc, buf, NULL, size);
}
EXPORT_SYMBOL(tegra_hv_ivc_read_user);

int tegra_hv_ivc_can_read(struct tegra_hv_ivc_cookie *ivck)
{
	struct hv_ivc *ivc;

	if (ivck == NULL)
		return -EINVAL;

	ivc = cookie_to_ivc_dev(ivck);
	if (!ivc->reserved) {
		pr_err("%s: Error ivc queue is not reserved\n", __func__);
		return -EPERM;
	}

	return tegra_ivc_can_read(&ivc->ivc);
}
EXPORT_SYMBOL(tegra_hv_ivc_can_read);

int tegra_hv_ivc_can_write(struct tegra_hv_ivc_cookie *ivck)
{
	struct hv_ivc *ivc;

	if (ivck == NULL)
		return -EINVAL;

	ivc = cookie_to_ivc_dev(ivck);
	if (!ivc->reserved) {
		pr_err("%s: Error ivc queue is not reserved\n", __func__);
		return -EPERM;
	}

	return tegra_ivc_can_write(&ivc->ivc);
}
EXPORT_SYMBOL(tegra_hv_ivc_can_write);

int tegra_hv_ivc_tx_empty(struct tegra_hv_ivc_cookie *ivck)
{
	struct hv_ivc *ivc;

	if (ivck == NULL)
		return -EINVAL;

	ivc = cookie_to_ivc_dev(ivck);
	if (!ivc->reserved) {
		pr_err("%s: Error ivc queue is not reserved\n", __func__);
		return -EPERM;
	}

	return tegra_ivc_empty(&ivc->ivc, &ivc->ivc.tx.map);
}
EXPORT_SYMBOL(tegra_hv_ivc_tx_empty);

#ifndef CONFIG_KERNEL_BUILD_WITH_PROD_DEFCONFIG
uint32_t tegra_hv_ivc_tx_frames_available(struct tegra_hv_ivc_cookie *ivck)
{
	struct hv_ivc *ivc;

	if (ivck == NULL)
		return -EINVAL;

	ivc = cookie_to_ivc_dev(ivck);
	if (!ivc->reserved) {
		pr_err("%s: Error ivc queue is not reserved\n", __func__);
		return 0;
	}

	return tegra_ivc_frames_available(&ivc->ivc, &ivc->ivc.tx.map);
}
EXPORT_SYMBOL(tegra_hv_ivc_tx_frames_available);

int tegra_hv_ivc_dump(struct tegra_hv_ivc_cookie *ivck)
{
	struct hv_ivc *ivc;

	if (ivck == NULL)
		return -EINVAL;

	ivc = cookie_to_ivc_dev(ivck);
	if (!ivc->reserved) {
		pr_err("%s: Error ivc queue is not reserved\n", __func__);
		return -EPERM;
	}

	return ivc_dump(ivc);
}
EXPORT_SYMBOL(tegra_hv_ivc_dump);
#endif

void *tegra_hv_ivc_read_get_next_frame(struct tegra_hv_ivc_cookie *ivck)
{
	struct hv_ivc *ivc;
	struct iosys_map map;
	int err;

	if (ivck == NULL)
		return ERR_PTR(-EINVAL);

	ivc = cookie_to_ivc_dev(ivck);
	if (!ivc->reserved) {
		pr_err("%s: Error ivc queue is not reserved\n", __func__);
		return ERR_PTR(-EPERM);
	}

	err = tegra_ivc_read_get_next_frame(&ivc->ivc, &map);
	if (err)
		return ERR_PTR(err);
	return map.vaddr;
}
EXPORT_SYMBOL(tegra_hv_ivc_read_get_next_frame);

void *tegra_hv_ivc_write_get_next_frame(struct tegra_hv_ivc_cookie *ivck)
{
	struct hv_ivc *ivc;
	struct iosys_map map;
	int err;

	if (ivck == NULL)
		return ERR_PTR(-EINVAL);

	ivc = cookie_to_ivc_dev(ivck);
	if (!ivc->reserved) {
		pr_err("%s: Error ivc queue is not reserved\n", __func__);
		return ERR_PTR(-EPERM);
	}

	err = tegra_ivc_write_get_next_frame(&ivc->ivc, &map);
	if (err)
		return ERR_PTR(err);

	return map.vaddr;
}
EXPORT_SYMBOL(tegra_hv_ivc_write_get_next_frame);

int tegra_hv_ivc_write_advance(struct tegra_hv_ivc_cookie *ivck)
{
	struct hv_ivc *ivc;

	if (ivck == NULL)
		return -EINVAL;

	ivc = cookie_to_ivc_dev(ivck);
	if (!ivc->reserved) {
		pr_err("%s: Error ivc queue is not reserved\n", __func__);
		return -EPERM;
	}

	return tegra_ivc_write_advance(&ivc->ivc);
}
EXPORT_SYMBOL(tegra_hv_ivc_write_advance);

int tegra_hv_ivc_read_advance(struct tegra_hv_ivc_cookie *ivck)
{
	struct hv_ivc *ivc;

	if (ivck == NULL)
		return -EINVAL;

	ivc = cookie_to_ivc_dev(ivck);
	if (!ivc->reserved) {
		pr_err("%s: Error ivc queue is not reserved\n", __func__);
		return -EPERM;
	}

	return tegra_ivc_read_advance(&ivc->ivc);
}
EXPORT_SYMBOL(tegra_hv_ivc_read_advance);

int tegra_hv_ivc_channel_notified(struct tegra_hv_ivc_cookie *ivck)
{
	struct hv_ivc *ivc;

	if (ivck == NULL)
		return -EINVAL;

	ivc = cookie_to_ivc_dev(ivck);
	if (!ivc->reserved) {
		pr_err("%s: Error ivc queue is not reserved\n", __func__);
		return -EPERM;
	}

	return tegra_ivc_notified(&ivc->ivc);
}
EXPORT_SYMBOL(tegra_hv_ivc_channel_notified);

void tegra_hv_ivc_channel_reset(struct tegra_hv_ivc_cookie *ivck)
{
	struct hv_ivc *ivc;

	if (ivck == NULL)
		return;

	ivc = cookie_to_ivc_dev(ivck);
	if (!ivc->reserved) {
		pr_err("%s: Error ivc queue is not reserved\n", __func__);
		return;
	}

	if (ivc->cookie_ops) {
		ERR("reset unsupported with callbacks\n");
		return;
	}

	tegra_ivc_reset(&ivc->ivc);
}
EXPORT_SYMBOL(tegra_hv_ivc_channel_reset);

static int tegra_hv_ivc_probe(struct platform_device *pdev)
{
	struct tegra_hv_data *hvd;
	int ret;

	if (!is_tegra_hypervisor_mode())
		return -ENODEV;

	hvd = kzalloc(sizeof(*hvd), GFP_KERNEL);
	if (!hvd) {
		ERR("failed to allocate hvd\n");
		return -ENOMEM;
	}

	ret = tegra_hv_ivc_setup(hvd);
	if (ret != 0) {
		tegra_hv_ivc_cleanup(hvd);
		kfree(hvd);
		return ret;
	}

	if (tegra_hv_data) {
		ERR("driver already initialized\n");
		tegra_hv_ivc_cleanup(hvd);
		kfree(hvd);
		return -EBUSY;
	}
	tegra_hv_data = hvd;
	hvd->platform_dev = &pdev->dev;

	/* Find VM's GIC ITS domain for IVC MSI management */
	ret = find_its_domain(hvd);
	if (ret) {
		tegra_hv_data = NULL;
		tegra_hv_ivc_cleanup(hvd);
		kfree(hvd);
		return ret;
	}

	/* Scan IVC queues to identify MSI devices and event IDs */
	ret = scan_ivc_queues_for_msi(hvd);
	if (ret) {
		ERR("Failed to scan IVC queues for MSI: %d\n", ret);
		tegra_hv_data = NULL;
		cleanup_msi_devices(hvd);
		tegra_hv_ivc_cleanup(hvd);
		kfree(hvd);
		return ret;
	}

	/* Allocate MSI vectors for all identified devices */
	if (hvd->num_msi_devices > 0) {
		if (!hvd->its_domain || !hvd->its_node) {
			ERR("MSI queues present but ITS domain is unavailable\n");
			tegra_hv_data = NULL;
			cleanup_msi_devices(hvd);
			tegra_hv_ivc_cleanup(hvd);
			kfree(hvd);
			return -ENODEV;
		}

		ret = allocate_msi_for_devices(hvd);
		if (ret) {
			ERR("Failed to allocate MSI vectors: %d\n", ret);
			tegra_hv_data = NULL;
			cleanup_msi_devices(hvd);
			tegra_hv_ivc_cleanup(hvd);
			kfree(hvd);
			return ret;
		}
	}

	INFO("Tegra Hypervisor IVC driver probed\n");
	return 0;
}

static int tegra_hv_ivc_remove(struct platform_device *pdev)
{
	if (!is_tegra_hypervisor_mode())
		return 0;

	cleanup_msi_devices(tegra_hv_data);
	tegra_hv_ivc_cleanup(tegra_hv_data);

	kfree(tegra_hv_data);
	tegra_hv_data = NULL;

	INFO("Tegra Hypervisor IVC driver removed\n");
	return 0;
}

static const struct of_device_id tegra_hv_ivc_match[] = {
	{ .compatible = "nvidia,tegra_hv_ivc", },
	{},
};
MODULE_DEVICE_TABLE(of, tegra_hv_ivc_match);

static struct platform_driver tegra_hv_ivc_driver = {
	.driver = {
		.name = DRV_NAME,
		.owner = THIS_MODULE,
		.of_match_table = of_match_ptr(tegra_hv_ivc_match),
	},
	.probe = tegra_hv_ivc_probe,
	.remove = tegra_hv_ivc_remove,
};

static int __init tegra_hv_ivc_init(void)
{
	int ret;

	ret = platform_driver_register(&tegra_hv_ivc_driver);
	if (ret)
		ERR("platform driver registration failed: %d\n", ret);

	return ret;
}

static void __exit tegra_hv_ivc_exit(void)
{
	platform_driver_unregister(&tegra_hv_ivc_driver);
}

postcore_initcall(tegra_hv_ivc_init);
module_exit(tegra_hv_ivc_exit);

MODULE_AUTHOR("Manish Bhardwaj <mbhardwaj@nvidia.com>");
MODULE_DESCRIPTION("Tegra Hypervisor IVC Driver");
MODULE_LICENSE("GPL v2");

