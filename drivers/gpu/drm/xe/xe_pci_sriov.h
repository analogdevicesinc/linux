/* SPDX-License-Identifier: MIT */
/*
 * Copyright © 2023-2024 Intel Corporation
 */

#ifndef _XE_PCI_SRIOV_H_
#define _XE_PCI_SRIOV_H_

#include <linux/errno.h>

struct pci_dev;

#ifdef CONFIG_PCI_IOV
int xe_pci_sriov_configure(struct pci_dev *pdev, int num_vfs);
int xe_pci_sriov_reconfigure(struct pci_dev *pdev, const char *profile_name);
struct pci_dev *xe_pci_sriov_get_vf_pdev(struct pci_dev *pdev, unsigned int vfid);
#else
static inline int xe_pci_sriov_configure(struct pci_dev *pdev, int num_vfs)
{
	return 0;
}

static inline int xe_pci_sriov_reconfigure(struct pci_dev *pdev, const char *profile_name)
{
	return -ENODEV;
}
#endif

#endif
