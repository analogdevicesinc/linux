/* SPDX-License-Identifier: MIT */
/*
 * Copyright © 2026 Intel Corporation
 */

#ifndef _ABI_XE_DRIVER_KLVS_ABI_H
#define _ABI_XE_DRIVER_KLVS_ABI_H

#include "abi/guc_klvs_abi.h"

/**
 * DOC: Xe Driver KLVs
 *
 * The Xe driver uses the following keys from the GuC Reserved KLVs range,
 * starting from GUC_KLV_RESERVED_RANGE_START:
 *
 * _`MIGRATION_KLV_DEVICE_DEVID_KEY` :
 *      PCI device ID of the migrated VF.
 * _`MIGRATION_KLV_DEVICE_REVID_KEY` :
 *      PCI device revision ID of the migrated VF.
 *
 * _`XE_KLV_VGPU_PROFILE_KEY` :
 *      Device VGPU profile KLV group key.
 * _`XE_KLV_VGPU_NAME_ID_KEY` :
 *      Device VGPU profile identifier string KLV key.
 *      The name identifier shall be sequence of up to 15 digits, underscores,
 *      lowercase and uppercase Latin letters (without the spaces).
 * _`XE_KLV_VGPU_NUM_VFS_KEY` :
 *      Number of VFs supported by the VGPU profile (at least 1), but not more
 *      than the number of VFs supported by the device.
 * _`XE_KLV_VGPU_DESCRIPTION_KEY` :
 *      Device VGPU profile description string KLV key.
 *      The description shall be up to 255 printable ASCII characters.
 * _`XE_KLV_VGPU_PF_CONFIG_KEY` :
 *      Physical Function (PF) VGPU configuration KLV group key.
 * _`XE_KLV_VGPU_VF_CONFIG_KEY` :
 *      Virtual Functions (VF) VGPU configuration KLV group key.
 *      It contains the GuC VF configuration KLVs, where GUC_KLV_VF_CFG_GGTT_SIZE
 *      is the GGTT size on each tile and GUC_KLV_VF_CFG_LMEM_SIZE is the total
 *      VRAM size, split evenly between tiles.
 * _`XE_KLV_VGPU_BLOB_VERSION_KEY` :
 *      Version of the VGPU profiles blob format, with the major version in
 *      bits 31:16 and the minor version in bits 15:0.
 * _`XE_KLV_VGPU_DEVIDS_KEY` :
 *      PCI device IDs of the PF for which the VGPU profile is applicable,
 *      one per dword (1 to 64), with the device ID in bits 15:0 and bits
 *      31:16 reserved (must be zero).
 */

#define MIGRATION_KLV_DEVICE_DEVID_KEY		0xf001u
#define MIGRATION_KLV_DEVICE_DEVID_LEN		1u
#define MIGRATION_KLV_DEVICE_REVID_KEY		0xf002u
#define MIGRATION_KLV_DEVICE_REVID_LEN		1u

#define XE_KLV_VGPU_PROFILE_KEY			0xf0c0u
#define XE_KLV_VGPU_NAME_ID_KEY			0xf0c1u
#define XE_KLV_VGPU_NAME_ID_MAX_LEN		4u /* 4 dwords = max 15 chars + \0 */
#define XE_KLV_VGPU_NUM_VFS_KEY			0xf0c2u
#define XE_KLV_VGPU_NUM_VFS_LEN			1u
#define XE_KLV_VGPU_DESCRIPTION_KEY		0xf0c3u
#define XE_KLV_VGPU_DESCRIPTION_MAX_LEN		64u /* 64 dwords = max 255 chars + \0 */
#define XE_KLV_VGPU_PF_CONFIG_KEY		0xf0c4u
#define XE_KLV_VGPU_VF_CONFIG_KEY		0xf0c5u
#define XE_KLV_VGPU_BLOB_VERSION_KEY		0xf0c6u
#define XE_KLV_VGPU_BLOB_VERSION_LEN		1u
#define   XE_KLV_VGPU_BLOB_VERSION_MAJOR	(0xffffu << 16)
#define   XE_KLV_VGPU_BLOB_VERSION_MINOR	(0xffffu << 0)
#define XE_KLV_VGPU_DEVIDS_KEY			0xf0c7u
#define XE_KLV_VGPU_DEVIDS_MAX_LEN		64u
#define   XE_KLV_VGPU_DEVIDS_DEVID		(0xffffu << 0)
#define   XE_KLV_VGPU_DEVIDS_MBZ		(0xffffu << 16)

#endif
