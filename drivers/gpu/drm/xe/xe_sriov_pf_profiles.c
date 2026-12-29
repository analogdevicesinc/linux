// SPDX-License-Identifier: MIT
/*
 * Copyright © 2026 Intel Corporation
 */

#include <linux/bitfield.h>
#include <linux/bitmap.h>
#include <linux/ctype.h>

#include <drm/drm_managed.h>

#include "abi/guc_klvs_abi.h"
#include "abi/xe_driver_klvs_abi.h"
#include "xe_assert.h"
#include "xe_device.h"
#include "xe_guc_klv_helpers.h"
#include "xe_sriov.h"
#include "xe_sriov_pf_helpers.h"
#include "xe_sriov_pf_profiles.h"
#include "xe_sriov_printk.h"

/**
 * DOC: VGPU Profile
 *
 * The VGPU Profile declares the possible usage of the underlying SR-IOV capable
 * hardware for the specific workloads that would meet expected performance.
 *
 * The definition of each VGPU Profile includes at least:
 *
 *  * name of the profile
 *  * number of supported VFs
 *  * configuration details for the PF
 *  * configuration details for each VF
 *
 * While most of the PF and VFs configuration tuning could be done manually
 * using already exposed sriov_admin sysfs attributes, some of the parameters
 * might be either assigned by the PF in suboptimal way or are not available
 * over the sysfs at all, but require debugfs tweaks instead.
 *
 * The VGPU PF configuration includes, if applicable:
 *
 *  * execution quantum,
 *  * preemption timeout,
 *  * scheduling priority.
 *
 * Similarly, the VGPU VFs configuration includes, if applicable:
 *
 *  * execution quantum,
 *  * preemption timeout,
 *  * scheduling priority,
 *  * GGTT size (on each tile),
 *  * VRAM size (total, split evenly between tiles),
 *  * GuC context and doorbells.
 *
 * Each VGPU Profile definition is associated with one or more PCI device IDs
 * of the PF, so only profiles compatible with the given device can be selected.
 */

static void vgpu_profile_fini(struct xe_vgpu_profile *profile)
{
	kfree(profile->name);
	kfree(profile->desc);
	kfree(profile->devids);
	list_del(&profile->link);
}

static void vgpu_profile_free(struct xe_vgpu_profile *profile)
{
	vgpu_profile_fini(profile);
	kfree(profile);
}

static struct xe_vgpu_profile *find_profile(const struct list_head *head, const char *name)
{
	struct xe_vgpu_profile *profile;

	list_for_each_entry(profile, head, link) {
		if (sysfs_streq(name, profile->name))
			return profile;
	}

	return NULL;
}

static void delete_profiles(struct list_head *head)
{
	struct xe_vgpu_profile *profile, *next;

	list_for_each_entry_safe(profile, next, head, link)
		vgpu_profile_free(profile);
}

static void vgpu_profile_init(struct xe_vgpu_profile *profile)
{
	INIT_LIST_HEAD(&profile->link);
}

static struct xe_vgpu_profile *vgpu_profile_alloc(void)
{
	struct xe_vgpu_profile *profile;

	profile = kzalloc_obj(*profile);
	if (!profile)
		return NULL;

	vgpu_profile_init(profile);
	return profile;
}

static unsigned int pf_num_profiles(struct xe_device *xe)
{
	xe_assert(xe, IS_SRIOV_PF(xe));
	lockdep_assert_held(xe_sriov_pf_master_mutex(xe));

	return list_count_nodes(&xe->sriov.pf.profiles.profiles);
}

/**
 * DOC: VGPU Profile Blob Format
 *
 * The Xe driver can import the VGPU Profile definitions from the binary file.
 * The file starts with the blob format version, followed by the VGPU Profile
 * definitions, each encoded as set of nested KLVs. Those KLVs are structured
 * as follows:
 *
 *   - XE_KLV_VGPU_BLOB_VERSION
 *
 *   - XE_KLV_VGPU_PROFILE
 *
 *     - XE_KLV_VGPU_NAME_ID
 *     - XE_KLV_VGPU_DEVIDS
 *     - XE_KLV_VGPU_NUM_VFS
 *     - XE_KLV_VGPU_DESCRIPTION
 *
 *     - XE_KLV_VGPU_PF_CONFIG
 *
 *       - GUC_KLV_VF_CFG_EXEC_QUANTUM
 *       - GUC_KLV_VF_CFG_PREEMPT_TIMEOUT
 *       - GUC_KLV_VF_CFG_SCHED_PRIORITY
 *       - ...
 *
 *     - XE_KLV_VGPU_VF_CONFIG
 *
 *       - GUC_KLV_VF_CFG_EXEC_QUANTUM
 *       - GUC_KLV_VF_CFG_PREEMPT_TIMEOUT
 *       - GUC_KLV_VF_CFG_SCHED_PRIORITY
 *       - GUC_KLV_VF_CFG_GGTT_SIZE
 *       - GUC_KLV_VF_CFG_LMEM_SIZE
 *       - GUC_KLV_VF_CFG_NUM_DOORBELLS
 *       - GUC_KLV_VF_CFG_NUM_CONTEXTS
 *       - ...
 *
 *   - XE_KLV_VGPU_PROFILE
 *
 *     - ...
 *
 * The blob is a stream of 32-bit dwords in little-endian byte order, with
 * the 64-bit values encoded as the lower dword followed by the upper dword.
 *
 * The XE_KLV_VGPU_DESCRIPTION, the scheduling priorities and the number of
 * doorbells are optional, all other listed KLVs are required, except the
 * GUC_KLV_VF_CFG_LMEM_SIZE which is required only on devices with VRAM.
 * The zero execution quantum or preemption timeout means infinity.
 *
 * The XE_KLV_VGPU_BLOB_VERSION must be the first KLV. A blob with a different
 * major version is rejected. Unknown KLVs are ignored, so a newer minor version
 * of the blob can be still imported.
 *
 * Many blobs can be concatenated and imported at once. Each XE_KLV_VGPU_BLOB_VERSION
 * starts a new section of the blob, and applies only to the VGPU Profile
 * definitions that follow it, up to the next XE_KLV_VGPU_BLOB_VERSION. This allows
 * to import blobs with different minor versions together.
 *
 * Only profiles applicable to the PCI device ID of the PF are imported, other
 * profiles are skipped. This allows to use the same blob for many devices and
 * to define a profile with the same name for different devices. Profiles with
 * more VFs than the PF is allowed to enable, like if limited using max_vfs, are
 * also skipped, but profiles with more VFs than the device supports are invalid.
 *
 * The imported profiles can either be appended to the already available ones,
 * or replace all of them. Profiles can't be replaced while one of them is used
 * to provision the VFs, or while VFs are being reconfigured using a profile.
 * Profiles are also not replaced if the blob has no profile for this device.
 *
 * The import is all or nothing: if any of the profiles or sections is invalid,
 * no profile from the blob is imported and already available profiles are kept.
 * The blob can't be larger than 64 KiB and up to 64 profiles can be available
 * in total on a single device.
 *
 * Each known KLV can be used only once in the VGPU Profile definition and its
 * PF and VF configurations, a profile with a duplicated KLV is invalid.
 *
 * The VF scheduling priority can only be low or normal.
 */

#define VGPU_BLOB_VERSION_MAJOR		1
#define VGPU_BLOB_VERSION_MINOR		0
#define VGPU_PROFILES_MAX		64

static_assert(sizeof(u32) * XE_KLV_VGPU_NAME_ID_MAX_LEN == XE_SRIOV_PF_PROFILE_NAME_SIZE);

enum vgpu_profile_field {
	VGPU_FIELD_NAME,
	VGPU_FIELD_DESC,
	VGPU_FIELD_DEVIDS,
	VGPU_FIELD_NUM_VFS,
	VGPU_FIELD_PF_CONFIG,
	VGPU_FIELD_VF_CONFIG,
	VGPU_FIELD_PF_EQ,
	VGPU_FIELD_PF_PT,
	VGPU_FIELD_PF_PRIORITY,
	VGPU_FIELD_VF_EQ,
	VGPU_FIELD_VF_PT,
	VGPU_FIELD_VF_PRIORITY,
	VGPU_FIELD_VF_GGTT,
	VGPU_FIELD_VF_VRAM,
	VGPU_FIELD_VF_CTXS,
	VGPU_FIELD_VF_DBS,
	VGPU_NUM_FIELDS
};

struct vgpu_profile_decoder_args {
	struct xe_device *xe;
	struct xe_vgpu_profile *profile;
	DECLARE_BITMAP(seen, VGPU_NUM_FIELDS);
};

/* any known KLV can be used only once, don't let a duplicate override it */
static int klv_once(struct vgpu_profile_decoder_args *args, enum vgpu_profile_field field)
{
	return __test_and_set_bit(field, args->seen) ? -EUCLEAN : 0;
}

static int klv_vgpu_pf_config_decoder(void *obj, u16 key, u16 len, const u32 *value)
{
	struct vgpu_profile_decoder_args *args = obj;
	struct xe_vgpu_profile *profile = args->profile;
	int err;

	switch (key) {
	case GUC_KLV_VF_CFG_EXEC_QUANTUM_KEY:
		err = klv_once(args, VGPU_FIELD_PF_EQ) ?:
		      xe_guc_klv_decode_u32(value, len, &profile->pf.eq);
		break;
	case GUC_KLV_VF_CFG_PREEMPT_TIMEOUT_KEY:
		err = klv_once(args, VGPU_FIELD_PF_PT) ?:
		      xe_guc_klv_decode_u32(value, len, &profile->pf.pt);
		break;
	case GUC_KLV_VF_CFG_SCHED_PRIORITY_KEY:
		err = klv_once(args, VGPU_FIELD_PF_PRIORITY) ?:
		      xe_guc_klv_decode_u32(value, len, &profile->pf.priority);
		break;
	default:
		xe_sriov_dbg_verbose(args->xe, "ignoring KLV %#x %s\n",
				     key, xe_guc_klv_key_to_string(key));
		return 0;
	}
	return err ?: 1;
}

static int klv_vgpu_vf_config_decoder(void *obj, u16 key, u16 len, const u32 *value)
{
	struct vgpu_profile_decoder_args *args = obj;
	struct xe_vgpu_profile *profile = args->profile;
	int err;

	switch (key) {
	case GUC_KLV_VF_CFG_EXEC_QUANTUM_KEY:
		err = klv_once(args, VGPU_FIELD_VF_EQ) ?:
		      xe_guc_klv_decode_u32(value, len, &profile->vf.eq);
		break;
	case GUC_KLV_VF_CFG_PREEMPT_TIMEOUT_KEY:
		err = klv_once(args, VGPU_FIELD_VF_PT) ?:
		      xe_guc_klv_decode_u32(value, len, &profile->vf.pt);
		break;
	case GUC_KLV_VF_CFG_SCHED_PRIORITY_KEY:
		err = klv_once(args, VGPU_FIELD_VF_PRIORITY) ?:
		      xe_guc_klv_decode_u32(value, len, &profile->vf.priority);
		break;
	case GUC_KLV_VF_CFG_GGTT_SIZE_KEY:
		err = klv_once(args, VGPU_FIELD_VF_GGTT) ?:
		      xe_guc_klv_decode_u64(value, len, &profile->vf.ggtt_size);
		break;
	case GUC_KLV_VF_CFG_LMEM_SIZE_KEY:
		err = klv_once(args, VGPU_FIELD_VF_VRAM) ?:
		      xe_guc_klv_decode_u64(value, len, &profile->vf.vram_size);
		break;
	case GUC_KLV_VF_CFG_NUM_CONTEXTS_KEY:
		err = klv_once(args, VGPU_FIELD_VF_CTXS) ?:
		      xe_guc_klv_decode_u32(value, len, &profile->vf.num_ctxs);
		break;
	case GUC_KLV_VF_CFG_NUM_DOORBELLS_KEY:
		err = klv_once(args, VGPU_FIELD_VF_DBS) ?:
		      xe_guc_klv_decode_u32(value, len, &profile->vf.num_dbs);
		break;
	default:
		xe_sriov_dbg_verbose(args->xe, "ignoring KLV %#x %s\n",
				     key, xe_guc_klv_key_to_string(key));
		return 0;
	}
	return err ?: 1;
}

static int decode_devids(const u32 *value, u16 len, struct xe_vgpu_profile *profile)
{
	unsigned int n;

	if (!len)
		return -ENODATA;
	if (len > XE_KLV_VGPU_DEVIDS_MAX_LEN)
		return -E2BIG;

	profile->devids = kcalloc(len, sizeof(*profile->devids), GFP_KERNEL);
	if (!profile->devids)
		return -ENOMEM;

	for (n = 0; n < len; n++) {
		if (FIELD_GET(XE_KLV_VGPU_DEVIDS_MBZ, value[n]))
			return -EPROTO;
		profile->devids[n] = FIELD_GET(XE_KLV_VGPU_DEVIDS_DEVID, value[n]);
	}
	profile->num_devids = len;

	return 0;
}

static int klv_vgpu_profile_decoder(void *obj, u16 key, u16 len, const u32 *value)
{
	struct vgpu_profile_decoder_args *args = obj;
	struct xe_vgpu_profile *profile = args->profile;
	int err;

	switch (key) {
	case XE_KLV_VGPU_NAME_ID_KEY:
		if (klv_once(args, VGPU_FIELD_NAME))
			return -EUCLEAN;
		if (len > XE_KLV_VGPU_NAME_ID_MAX_LEN)
			return -ENAMETOOLONG;
		err = xe_guc_klv_decode_string(value, len, &profile->name);
		break;
	case XE_KLV_VGPU_DESCRIPTION_KEY:
		if (klv_once(args, VGPU_FIELD_DESC))
			return -EUCLEAN;
		if (len > XE_KLV_VGPU_DESCRIPTION_MAX_LEN)
			return -E2BIG;
		err = xe_guc_klv_decode_string(value, len, &profile->desc);
		break;
	case XE_KLV_VGPU_DEVIDS_KEY:
		err = klv_once(args, VGPU_FIELD_DEVIDS) ?:
		      decode_devids(value, len, profile);
		break;
	case XE_KLV_VGPU_NUM_VFS_KEY:
		err = klv_once(args, VGPU_FIELD_NUM_VFS) ?:
		      xe_guc_klv_decode_u16(value, len, &profile->num_vfs);
		break;
	case XE_KLV_VGPU_PF_CONFIG_KEY:
		err = klv_once(args, VGPU_FIELD_PF_CONFIG) ?:
		      xe_guc_klv_parser(value, len, obj, klv_vgpu_pf_config_decoder);
		break;
	case XE_KLV_VGPU_VF_CONFIG_KEY:
		err = klv_once(args, VGPU_FIELD_VF_CONFIG) ?:
		      xe_guc_klv_parser(value, len, obj, klv_vgpu_vf_config_decoder);
		break;
	default:
		xe_sriov_dbg_verbose(args->xe, "ignoring KLV %#x %s\n",
				     key, xe_guc_klv_key_to_string(key));
		return 0;
	}
	return err < 0 ? err : 1;
}

static bool is_reserved_name(const char *name)
{
	static const char * const reserved[] = {
		"auto",
		"custom",
		"profile",
	};

	return match_string(reserved, ARRAY_SIZE(reserved), name) >= 0;
}

static bool is_canonical_name(const char *name)
{
	const size_t maxlen = sizeof(u32) * XE_KLV_VGPU_NAME_ID_MAX_LEN;
	size_t len = strnlen(name, maxlen);
	size_t n;

	if (!len || len >= maxlen)
		return false;
	for (n = 0; n < len; n++)
		/* kernel ctype also accepts Latin-1, but we want ASCII only */
		if (!isascii(name[n]) || (!isalnum(name[n]) && name[n] != '_'))
			return false;
	return true;
}

static bool is_valid_description(const char *desc)
{
	const size_t maxlen = sizeof(u32) * XE_KLV_VGPU_DESCRIPTION_MAX_LEN;
	size_t len = strnlen(desc, maxlen);
	size_t n;

	if (len >= maxlen)
		return false;
	for (n = 0; n < len; n++)
		if (!isascii(desc[n]) || !isprint(desc[n]))
			return false;
	return true;
}

static int vgpu_profile_validate(const struct vgpu_profile_decoder_args *args)
{
	static const enum vgpu_profile_field required[] = {
		VGPU_FIELD_NAME,
		VGPU_FIELD_DEVIDS,
		VGPU_FIELD_NUM_VFS,
		VGPU_FIELD_PF_EQ,
		VGPU_FIELD_PF_PT,
		VGPU_FIELD_VF_EQ,
		VGPU_FIELD_VF_PT,
		VGPU_FIELD_VF_GGTT,
		VGPU_FIELD_VF_CTXS,
	};
	const struct xe_vgpu_profile *profile = args->profile;
	unsigned int n;

	for (n = 0; n < ARRAY_SIZE(required); n++)
		if (!test_bit(required[n], args->seen))
			return -ENOKEY;

	/* zero EQ and PT are valid, as they mean infinity */
	if (!profile->num_vfs || !profile->vf.ggtt_size || !profile->vf.num_ctxs)
		return -ERANGE;
	if (profile->pf.priority > GUC_SCHED_PRIORITY_HIGH)
		return -ERANGE;
	/* VFs priority can only be changed using the 'sched_if_idle' policy */
	if (profile->vf.priority > GUC_SCHED_PRIORITY_NORMAL)
		return -ERANGE;
	if (is_reserved_name(profile->name))
		return -EROFS;
	if (!is_canonical_name(profile->name))
		return -ENOTNAM;
	if (profile->desc && !is_valid_description(profile->desc))
		return -EILSEQ;
	return 0;
}

static bool vgpu_profile_is_applicable(struct xe_device *xe,
				       const struct xe_vgpu_profile *profile)
{
	u16 devid = xe->info.devid;
	unsigned int n;

	for (n = 0; n < profile->num_devids; n++)
		if (profile->devids[n] == devid)
			return true;
	return false;
}

struct vgpu_profiles_import_args {
	struct xe_device *xe;
	struct list_head pending;
	unsigned int skipped;
	bool replace;
};

static int pf_validate_vgpu_profile(struct vgpu_profiles_import_args *args,
				    const struct vgpu_profile_decoder_args *decoder_args)
{
	const struct xe_vgpu_profile *profile = decoder_args->profile;
	struct xe_device *xe = args->xe;

	if (profile->num_vfs > xe->sriov.pf.device_total_vfs)
		return -ERANGE;
	if (xe_device_has_lmtt(xe)) {
		if (!test_bit(VGPU_FIELD_VF_VRAM, decoder_args->seen))
			return -ENOKEY;
		if (!profile->vf.vram_size)
			return -ERANGE;
	}
	if ((!args->replace && find_profile(&xe->sriov.pf.profiles.profiles, profile->name)) ||
	    find_profile(&args->pending, profile->name))
		return -EEXIST;
	return 0;
}

static int pf_import_vgpu_profile(struct vgpu_profiles_import_args *args,
				  const u32 *value, u16 len)
{
	struct vgpu_profile_decoder_args decoder_args = {};
	struct xe_device *xe = args->xe;
	struct xe_vgpu_profile *profile;
	int ret;

	profile = vgpu_profile_alloc();
	if (!profile)
		return -ENOMEM;

	decoder_args.xe = xe;
	decoder_args.profile = profile;

	ret = xe_guc_klv_parser(value, len, &decoder_args, klv_vgpu_profile_decoder);
	if (ret < 0)
		goto failed;

	ret = vgpu_profile_validate(&decoder_args);
	if (ret < 0)
		goto failed;

	if (!vgpu_profile_is_applicable(xe, profile)) {
		xe_sriov_dbg(xe, "skipping profile %s: not applicable\n", profile->name);
		goto skipped;
	}

	ret = pf_validate_vgpu_profile(args, &decoder_args);
	if (ret < 0)
		goto failed;

	/* respect the number of VFs limited by the admin, like using max_vfs */
	if (profile->num_vfs > xe_sriov_pf_get_totalvfs(xe)) {
		xe_sriov_dbg(xe, "skipping profile %s: %u VFs over the limit %u\n",
			     profile->name, profile->num_vfs, xe_sriov_pf_get_totalvfs(xe));
		goto skipped;
	}

	list_add_tail(&profile->link, &args->pending);
	xe_sriov_dbg(xe, "new profile: %s\n", profile->name);
	return 1;

skipped:
	args->skipped++;
	vgpu_profile_free(profile);
	return 0;

failed:
	xe_sriov_dbg(xe, "invalid profile %s (%pe)\n",
		     profile->name ?: "<unnamed>", ERR_PTR(ret));
	vgpu_profile_free(profile);
	return ret;
}

static int klv_profiles_decoder(void *arg, u16 key, u16 len, const u32 *value)
{
	struct vgpu_profiles_import_args *args = arg;

	switch (key) {
	case XE_KLV_VGPU_PROFILE_KEY:
		return pf_import_vgpu_profile(args, value, len);
	default:
		xe_sriov_dbg_verbose(args->xe, "ignoring KLV %#x %s\n",
				     key, xe_guc_klv_key_to_string(key));
		return 0;
	}
}

static int pf_check_blob_version(struct xe_device *xe, const u32 *klvs, u32 num_dwords)
{
	u32 major, minor;

	if (num_dwords < GUC_KLV_LEN_MIN + XE_KLV_VGPU_BLOB_VERSION_LEN ||
	    FIELD_GET(GUC_KLV_0_KEY, klvs[0]) != XE_KLV_VGPU_BLOB_VERSION_KEY ||
	    FIELD_GET(GUC_KLV_0_LEN, klvs[0]) != XE_KLV_VGPU_BLOB_VERSION_LEN) {
		xe_sriov_dbg(xe, "VGPU profiles blob without version\n");
		return -EPROTO;
	}

	major = FIELD_GET(XE_KLV_VGPU_BLOB_VERSION_MAJOR, klvs[GUC_KLV_LEN_MIN]);
	minor = FIELD_GET(XE_KLV_VGPU_BLOB_VERSION_MINOR, klvs[GUC_KLV_LEN_MIN]);
	xe_sriov_dbg(xe, "VGPU profiles blob version %u.%u\n", major, minor);

	if (major != VGPU_BLOB_VERSION_MAJOR) {
		xe_sriov_dbg(xe, "VGPU profiles blob version %u.%u not supported (%u.%u)\n",
			     major, minor, VGPU_BLOB_VERSION_MAJOR, VGPU_BLOB_VERSION_MINOR);
		return -EPROTONOSUPPORT;
	}

	return 0;
}

static bool pf_profiles_in_use(struct xe_device *xe)
{
	lockdep_assert_held(xe_sriov_pf_master_mutex(xe));

	/* the profile used by the VFs must stay until the VFs are unprovisioned */
	return xe->sriov.pf.provision.profile || xe->sriov.pf.profiles.holds;
}

/* number of dwords up to the next blob version KLV or the end of the buffer */
static u32 pf_blob_section_len(const u32 *klvs, u32 num_dwords)
{
	u32 n = 0;

	while (n < num_dwords) {
		if (FIELD_GET(GUC_KLV_0_KEY, klvs[n]) == XE_KLV_VGPU_BLOB_VERSION_KEY)
			break;
		n += GUC_KLV_LEN_MIN + FIELD_GET(GUC_KLV_0_LEN, klvs[n]);
	}

	/* let the parser complain about the truncated KLV */
	return min(n, num_dwords);
}

static int pf_parse_blob(struct vgpu_profiles_import_args *args, const u32 *klvs, u32 num_dwords)
{
	struct xe_device *xe = args->xe;
	int total = 0;
	u32 len;
	int ret;

	do {
		ret = pf_check_blob_version(xe, klvs, num_dwords);
		if (ret < 0)
			return ret;

		klvs += GUC_KLV_LEN_MIN + XE_KLV_VGPU_BLOB_VERSION_LEN;
		num_dwords -= GUC_KLV_LEN_MIN + XE_KLV_VGPU_BLOB_VERSION_LEN;

		len = pf_blob_section_len(klvs, num_dwords);
		ret = xe_guc_klv_parser(klvs, len, args, klv_profiles_decoder);
		if (ret < 0)
			return ret;
		total += ret;

		klvs += len;
		num_dwords -= len;
	} while (num_dwords);

	return total;
}

static int pf_import_profiles(struct xe_device *xe, const u32 *klvs, u32 num_dwords,
			      bool replace)
{
	struct vgpu_profiles_import_args args = { .xe = xe, .replace = replace };
	unsigned int available;
	int ret;

	lockdep_assert_held(xe_sriov_pf_master_mutex(xe));

	if (replace && pf_profiles_in_use(xe)) {
		xe_sriov_dbg(xe, "can't replace profiles while they are in use\n");
		return -EBUSY;
	}

	if (IS_ENABLED(CONFIG_DRM_XE_DEBUG_SRIOV)) {
		struct drm_printer p = xe_dbg_printer(xe);

		xe_guc_klv_print(klvs, num_dwords, &p);
	}

	available = replace ? 0 : pf_num_profiles(xe);

	INIT_LIST_HEAD(&args.pending);
	/* empty blob is only allowed to delete all profiles */
	ret = num_dwords || !replace ? pf_parse_blob(&args, klvs, num_dwords) : 0;
	if (ret >= 0 && available + ret > VGPU_PROFILES_MAX)
		ret = -ENOSPC;
	/* don't delete all profiles by mistake, using the blob for other device */
	if (!ret && replace && num_dwords)
		ret = -ENOENT;
	if (ret < 0) {
		delete_profiles(&args.pending);
		return ret;
	}

	if (replace)
		delete_profiles(&xe->sriov.pf.profiles.profiles);
	list_splice_tail(&args.pending, &xe->sriov.pf.profiles.profiles);
	xe_sriov_dbg(xe, "%s %d, skipped %u, available %u profiles\n",
		     replace ? "replaced with" : "imported",
		     ret, args.skipped, pf_num_profiles(xe));
	return ret;
}

static int pf_profiles_import(struct xe_device *xe, const void *buf, size_t len, bool replace)
{
	xe_assert(xe, IS_SRIOV_PF(xe));
	guard(mutex)(xe_sriov_pf_master_mutex(xe));

	if (len > XE_SRIOV_PF_PROFILES_BLOB_MAX_SIZE)
		return -EFBIG;
	if (len % sizeof(u32))
		return -EINVAL;

	return pf_import_profiles(xe, buf, len / sizeof(u32), replace);
}

/**
 * xe_sriov_pf_profiles_import() - Import VGPU profiles from the buffer.
 * @xe: the PF &xe_device
 * @buf: the buffer with VGPU profiles
 * @len: number of bytes available
 *
 * The imported profiles are added to the already available profiles.
 * Only profiles applicable to this device are imported. If any profile is
 * invalid, or has the same name as already available profile, then none of
 * the profiles is imported.
 *
 * Return: number of profiles that has been successfully imported,
 *	   or -errno on failure.
 */
int xe_sriov_pf_profiles_import(struct xe_device *xe, const void *buf, size_t len)
{
	return pf_profiles_import(xe, buf, len, false);
}

/**
 * xe_sriov_pf_profiles_replace() - Replace VGPU profiles with those from the buffer.
 * @xe: the PF &xe_device
 * @buf: the buffer with VGPU profiles
 * @len: number of bytes available, could be 0 to just delete all profiles
 *
 * Like xe_sriov_pf_profiles_import() but all already available profiles are
 * deleted once the new profiles are successfully imported. If any profile is
 * invalid, or there is no profile applicable to this device in the non-empty
 * buffer, then already available profiles are kept.
 *
 * Return: number of profiles that has been successfully imported,
 *	   -EBUSY if any profile is in use, -ENOENT if no profile is applicable,
 *	   or other -errno on failure.
 */
int xe_sriov_pf_profiles_replace(struct xe_device *xe, const void *buf, size_t len)
{
	return pf_profiles_import(xe, buf, len, true);
}

/**
 * xe_sriov_pf_profiles_in_use() - Check if VGPU profiles can't be replaced.
 * @xe: the PF &xe_device
 *
 * The VGPU profiles are in use if VFs are provisioned using one of them, or
 * if they are held by xe_sriov_pf_profiles_hold().
 *
 * Return: true if VGPU profiles are in use and can't be replaced.
 */
bool xe_sriov_pf_profiles_in_use(struct xe_device *xe)
{
	xe_assert(xe, IS_SRIOV_PF(xe));
	guard(mutex)(xe_sriov_pf_master_mutex(xe));

	return pf_profiles_in_use(xe);
}

/**
 * xe_sriov_pf_profiles_hold() - Hold VGPU profiles if the profile is available.
 * @xe: the PF &xe_device
 * @name: name of the VGPU profile that must be available
 *
 * Prevent VGPU profiles from being replaced or deleted, until released by
 * xe_sriov_pf_profiles_release(), so the profile can be used later.
 *
 * Return: 0 on success or -EINVAL if the profile is not available.
 */
int xe_sriov_pf_profiles_hold(struct xe_device *xe, const char *name)
{
	xe_assert(xe, IS_SRIOV_PF(xe));
	guard(mutex)(xe_sriov_pf_master_mutex(xe));

	if (!find_profile(&xe->sriov.pf.profiles.profiles, name))
		return -EINVAL;

	xe->sriov.pf.profiles.holds++;
	return 0;
}

/**
 * xe_sriov_pf_profiles_release() - Release VGPU profiles.
 * @xe: the PF &xe_device
 *
 * Release VGPU profiles held by xe_sriov_pf_profiles_hold().
 */
void xe_sriov_pf_profiles_release(struct xe_device *xe)
{
	xe_assert(xe, IS_SRIOV_PF(xe));
	guard(mutex)(xe_sriov_pf_master_mutex(xe));

	xe_assert(xe, xe->sriov.pf.profiles.holds);
	xe->sriov.pf.profiles.holds--;
}

static void pf_delete_profiles(struct xe_device *xe)
{
	xe_assert(xe, IS_SRIOV_PF(xe));
	lockdep_assert_held(xe_sriov_pf_master_mutex(xe));

	delete_profiles(&xe->sriov.pf.profiles.profiles);

	xe_assert(xe, !pf_num_profiles(xe));
}

static void action_pf_profiles_fini(struct drm_device *drm, void *arg)
{
	struct xe_device *xe = arg;

	guard(mutex)(xe_sriov_pf_master_mutex(xe));
	pf_delete_profiles(xe);
}

/**
 * xe_sriov_pf_profiles_init() - Initialize VGPU Profile Manager.
 * @xe: the PF &xe_device
 *
 * Return: 0 on success or a negative error code on failure.
 */
int xe_sriov_pf_profiles_init(struct xe_device *xe)
{
	xe_assert(xe, IS_SRIOV_PF(xe));

	INIT_LIST_HEAD(&xe->sriov.pf.profiles.profiles);

	return drmm_add_action_or_reset(&xe->drm, action_pf_profiles_fini, xe);
}

/**
 * xe_sriov_pf_profiles_enum_locked() - Enumerate available VGPU profiles.
 * @xe: the PF &xe_device
 * @names: array where to store VGPU profile names
 * @size: size of the @names array
 *
 * Only up to @size names will be stored in the @names array.
 * Note: The caller must hold the master PF mutex.
 *
 * Return: number of the available VGPU profiles.
 */
size_t xe_sriov_pf_profiles_enum_locked(struct xe_device *xe, const char *names[], size_t size)
{
	const struct list_head *head = &xe->sriov.pf.profiles.profiles;
	struct xe_vgpu_profile *profile;
	size_t ret = 0;

	xe_assert(xe, IS_SRIOV_PF(xe));
	lockdep_assert_held(xe_sriov_pf_master_mutex(xe));

	list_for_each_entry(profile, head, link) {
		if (ret < size)
			names[ret] = profile->name;
		ret++;
	}

	return ret;
}

/**
 * xe_sriov_pf_profiles_find_locked() - Find the VGPU profile.
 * @xe: the PF &xe_device
 * @name: name of the VGPU profile to find
 *
 * Note: The caller must hold the master PF mutex.
 *
 * Return: the VGPU Profile definition or NULL if not found.
 */
const struct xe_vgpu_profile *xe_sriov_pf_profiles_find_locked(struct xe_device *xe,
							       const char *name)
{
	xe_assert(xe, IS_SRIOV_PF(xe));
	lockdep_assert_held(xe_sriov_pf_master_mutex(xe));

	return find_profile(&xe->sriov.pf.profiles.profiles, name);
}

static void vgpu_profile_print(const struct xe_vgpu_profile *profile,
			       struct drm_printer *p)
{
	unsigned int n;

	drm_printf(p, "Name: %s\n", profile->name);
	drm_printf(p, "Description: %s\n",
		   profile->desc && *profile->desc ? profile->desc : "(none)");
	drm_puts(p, "Device IDs:");
	for (n = 0; n < profile->num_devids; n++)
		drm_printf(p, " %#06x", profile->devids[n]);
	drm_puts(p, "\n");
	drm_printf(p, "Number of VFs: %u\n", profile->num_vfs);
	drm_printf(p, "PF configuration: EQ %u%s, PT %u%s, PRIORITY %u%s\n",
		   profile->pf.eq, xe_sriov_pf_exec_quantum_unit(profile->pf.eq),
		   profile->pf.pt, xe_sriov_pf_preempt_timeout_unit(profile->pf.pt),
		   profile->pf.priority, xe_sriov_pf_sched_priority_unit(profile->pf.priority));
	drm_printf(p, "VF configuration: EQ %u%s, PT %u%s, PRIORITY %u%s\n",
		   profile->vf.eq, xe_sriov_pf_exec_quantum_unit(profile->vf.eq),
		   profile->vf.pt, xe_sriov_pf_preempt_timeout_unit(profile->vf.pt),
		   profile->vf.priority, xe_sriov_pf_sched_priority_unit(profile->vf.priority));
	drm_printf(p, "VF resources: CTXs %u, DBs %u, GGTT %llu%s, VRAM %llu%s\n",
		   profile->vf.num_ctxs,
		   profile->vf.num_dbs,
		   profile->vf.ggtt_size / SZ_1K,
		   profile->vf.ggtt_size ? "KiB per tile" : "(invalid)",
		   profile->vf.vram_size / SZ_1M,
		   profile->vf.vram_size ? "MiB total" : "(none)");
}

/**
 * xe_sriov_pf_profiles_print() - Print details about available profiles.
 * @xe: the PF &xe_device
 * @p: the &drm_printer
 *
 * This function is for PF use only.
 */
void xe_sriov_pf_profiles_print(struct xe_device *xe, struct drm_printer *p)
{
	const struct list_head *head = &xe->sriov.pf.profiles.profiles;
	struct xe_vgpu_profile *profile;

	xe_assert(xe, IS_SRIOV_PF(xe));
	guard(mutex)(xe_sriov_pf_master_mutex(xe));

	drm_printf(p, "Number of profiles: %u\n", pf_num_profiles(xe));
	list_for_each_entry(profile, head, link) {
		drm_puts(p, "----\n");
		vgpu_profile_print(profile, p);
	}
}

#if IS_BUILTIN(CONFIG_DRM_XE_KUNIT_TEST)
#include "tests/xe_sriov_pf_profiles_kunit.c"
#endif
