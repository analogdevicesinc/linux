// SPDX-License-Identifier: MIT
/*
 * Copyright © 2025 Intel Corporation
 */

#include <linux/debugfs.h>
#include <drm/drm_debugfs.h>

#include "xe_device.h"
#include "xe_device_types.h"
#include "xe_pm.h"
#include "xe_sriov_pf.h"
#include "xe_sriov_pf_control.h"
#include "xe_sriov_pf_debugfs.h"
#include "xe_sriov_pf_helpers.h"
#include "xe_sriov_pf_migration.h"
#include "xe_sriov_pf_profiles.h"
#include "xe_sriov_pf_provision.h"
#include "xe_sriov_pf_service.h"
#include "xe_sriov_printk.h"
#include "xe_tile_sriov_pf_debugfs.h"

static void emit_choice(struct drm_printer *p, int choice,
			const char * const *array, unsigned int count)
{
	unsigned int n;

	for (n = 0; n < count; n++) {
		bool chosen = choice >= 0 && n == (unsigned int)choice;

		drm_printf(p, "%s%s%s%s",
			   n ? " " : "",
			   chosen ? "[" : "",
			   array[n],
			   chosen ? "]" : "");
	}
	drm_puts(p, "\n");
}

/*
 *      /sys/kernel/debug/dri/BDF/
 *      ├── sriov		# d_inode->i_private = (xe_device*)
 *      │   ├── pf		# d_inode->i_private = (xe_device*)
 *      │   ├── vf1		# d_inode->i_private = VFID(1)
 *      :   :
 *      │   ├── vfN		# d_inode->i_private = VFID(N)
 */

static void *extract_priv(struct dentry *d)
{
	return d->d_inode->i_private;
}

static struct xe_device *extract_xe(struct dentry *d)
{
	return extract_priv(d->d_parent);
}

static unsigned int extract_vfid(struct dentry *d)
{
	void *p = extract_priv(d);

	return p == extract_xe(d) ? PFID : (uintptr_t)p;
}

/*
 *      /sys/kernel/debug/dri/BDF/
 *      ├── sriov
 *      │   ├── restore_auto_provisioning
 *      │   :
 *      │   ├── pf/
 *      │   ├── vf1
 *      │   │   ├── ...
 */

static ssize_t from_file_write_to_xe_call(struct file *file, const char __user *userbuf,
					  size_t count, loff_t *ppos,
					  int (*call)(struct xe_device *))
{
	struct dentry *dent = file_dentry(file);
	struct xe_device *xe = extract_xe(dent);
	bool yes;
	int ret;

	if (*ppos)
		return -EINVAL;
	ret = kstrtobool_from_user(userbuf, count, &yes);
	if (ret < 0)
		return ret;
	if (yes) {
		guard(xe_pm_runtime)(xe);
		ret = call(xe);
	}
	if (ret < 0)
		return ret;
	return count;
}

#define DEFINE_SRIOV_ATTRIBUTE(OP)						\
static int OP##_show(struct seq_file *s, void *unused)				\
{										\
	return 0;								\
}										\
static ssize_t OP##_write(struct file *file, const char __user *userbuf,	\
			  size_t count, loff_t *ppos)				\
{										\
	return from_file_write_to_xe_call(file, userbuf, count, ppos,		\
					  xe_sriov_pf_##OP);			\
}										\
DEFINE_SHOW_STORE_ATTRIBUTE(OP)

static inline int xe_sriov_pf_restore_auto_provisioning(struct xe_device *xe)
{
	return xe_sriov_pf_provision_set_mode(xe, XE_SRIOV_PROVISIONING_MODE_AUTO);
}

DEFINE_SRIOV_ATTRIBUTE(restore_auto_provisioning);

static int lockdown_vfs_enabling_open(struct inode *inode, struct file *file)
{
	struct dentry *dent = file_dentry(file);
	struct xe_device *xe = extract_xe(dent);
	ssize_t ret;

	ret = xe_sriov_pf_lockdown(xe);
	if (ret < 0)
		return ret;

	file->private_data = xe;
	return nonseekable_open(inode, file);
}

static int lockdown_vfs_enabling_release(struct inode *inode, struct file *file)
{
	struct xe_device *xe = file->private_data;

	xe_sriov_pf_end_lockdown(xe);
	return 0;
}

static const struct file_operations lockdown_vfs_enabling_fops = {
	.owner		= THIS_MODULE,
	.open		= lockdown_vfs_enabling_open,
	.release	= lockdown_vfs_enabling_release,
};

/*
 *      /sys/kernel/debug/dri/BDF/
 *      ├── sriov
 *      :   ├── profiles_info		[ro] text
 */

static int profiles_info_show(struct seq_file *s, void *unused)
{
	struct drm_printer p = drm_seq_file_printer(s);
	struct xe_device *xe = s->private;

	xe_sriov_pf_profiles_print(xe, &p);
	return 0;
}

DEFINE_SHOW_ATTRIBUTE(profiles_info);

/*
 *      /sys/kernel/debug/dri/BDF/
 *      ├── sriov
 *      :   ├── profiles_import		[write-only] binary { KLV, ... }
 *
 * Profiles are imported when the last file descriptor referring to the open
 * file is closed, and the result is reported by that close(). If the file was
 * opened with O_TRUNC, all already available profiles are replaced, otherwise
 * imported profiles are added to them. Opening with O_TRUNC without writing
 * anything (or writing just a newline) deletes all profiles. Profiles can't be
 * replaced or deleted while they are in use, then open() with O_TRUNC fails.
 * If any write fails, nothing is imported and the error is reported by close().
 * Example:
 *
 *	cat a.bin > profiles_import		# replace with profiles from a.bin
 *	cat b.bin >> profiles_import		# add profiles from b.bin
 *	cat a.bin b.bin > profiles_import	# replace with profiles from both
 *	: > profiles_import			# delete all profiles
 */

struct profiles_import {
	/* protects the blob from concurrent writes and flushes */
	struct mutex lock;
	bool replace;
	bool flushed;
	int error;
	size_t used;
	size_t size;
	u8 *blob;
};

static int profiles_import_open(struct inode *inode, struct file *file)
{
	struct xe_device *xe = extract_xe(file_dentry(file));
	struct profiles_import *pi;

	/* fail early, as errors from close() are often ignored */
	if ((file->f_flags & O_TRUNC) && xe_sriov_pf_profiles_in_use(xe))
		return -EBUSY;

	pi = kzalloc_obj(*pi);
	if (!pi)
		return -ENOMEM;

	pi->blob = kvzalloc(SZ_4K, GFP_KERNEL);
	if (!pi->blob) {
		kfree(pi);
		return -ENOMEM;
	}

	mutex_init(&pi->lock);
	pi->replace = file->f_flags & O_TRUNC;
	pi->size = SZ_4K;
	file->private_data = pi;
	return nonseekable_open(inode, file);
}

static ssize_t pf_profiles_import_write_locked(struct profiles_import *pi, loff_t *pos,
					       const char __user *buf, size_t count)
{
	ssize_t ret;

	lockdep_assert_held(&pi->lock);

	/* only append */
	if (*pos != pi->used)
		return -EINVAL;

	if (*pos + count > XE_SRIOV_PF_PROFILES_BLOB_MAX_SIZE)
		return -EFBIG;

	if (pi->used + count > pi->size) {
		size_t size = min_t(size_t, round_up(pi->used + count, SZ_4K),
				    XE_SRIOV_PF_PROFILES_BLOB_MAX_SIZE);
		u8 *blob;

		blob = kvrealloc(pi->blob, size, GFP_KERNEL | __GFP_ZERO);
		if (!blob)
			return -ENOMEM;

		pi->blob = blob;
		pi->size = size;
	}

	ret = simple_write_to_buffer(pi->blob, pi->size, pos, buf, count);
	if (ret < 0)
		return ret;
	pi->used += ret;

	return ret;
}

static ssize_t profiles_import_write(struct file *file, const char __user *buf,
				     size_t count, loff_t *pos)
{
	struct profiles_import *pi = file->private_data;
	struct dentry *dent = file_dentry(file);
	ssize_t ret;

	guard(mutex)(&pi->lock);

	/* this file is not protected by the debugfs proxy, see pf_populate_root() */
	ret = debugfs_file_get(dent);
	if (ret)
		return ret;

	ret = pf_profiles_import_write_locked(pi, pos, buf, count);
	if (ret < 0)
		/* don't import partial or no data, report the error on close() */
		pi->error = ret;

	debugfs_file_put(dent);
	return ret;
}

static int pf_profiles_import_locked(struct xe_device *xe, struct profiles_import *pi)
{
	lockdep_assert_held(&pi->lock);

	/* allow to use echo to delete all profiles */
	if (pi->used == 1 && pi->blob[0] == '\n')
		pi->used = 0;

	if (!pi->used && !pi->replace)
		return 0;

	if (pi->replace)
		return xe_sriov_pf_profiles_replace(xe, pi->blob, pi->used);

	return xe_sriov_pf_profiles_import(xe, pi->blob, pi->used);
}

static int pf_profiles_import_pending(struct file *file)
{
	struct profiles_import *pi = file->private_data;
	struct dentry *dent = file_dentry(file);
	struct xe_device *xe;
	int ret;

	guard(mutex)(&pi->lock);

	/* this file is not protected by the debugfs proxy, see pf_populate_root() */
	ret = debugfs_file_get(dent);
	if (ret)
		return ret;

	xe = extract_xe(dent);
	ret = pi->error ?: pf_profiles_import_locked(xe, pi);
	pi->used = 0;
	pi->replace = false;
	pi->error = 0;
	if (ret < 0)
		xe_sriov_notice(xe, "Unsuccessful VGPU profiles import from %pD2 (%pe)\n",
				file, ERR_PTR(ret));

	debugfs_file_put(dent);
	return min(ret, 0);
}

static int profiles_import_flush(struct file *file, fl_owner_t id)
{
	struct profiles_import *pi = file->private_data;

	/* there is no flush if open() fails, see profiles_import_release() */
	WRITE_ONCE(pi->flushed, true);

	/*
	 * Shell redirections and fork() create more file descriptors referring
	 * to this open file, so wait until the last one is closed, which is the
	 * only flush that sees the file count of one, as the file reference
	 * is dropped after the flush.
	 */
	if (file_count(file) > 1)
		return 0;

	return pf_profiles_import_pending(file);
}

static int profiles_import_release(struct inode *inode, struct file *file)
{
	struct profiles_import *pi = file->private_data;

	/*
	 * In case the last flush was skipped due to a transient file reference.
	 * But don't import anything if open() has failed after our open handler
	 * already succeeded, like due to O_DIRECT, as then there was no flush.
	 */
	if (READ_ONCE(pi->flushed))
		pf_profiles_import_pending(file);

	mutex_destroy(&pi->lock);
	kvfree(pi->blob);
	kfree(pi);
	return 0;
}

static const struct file_operations profiles_import_fops = {
	.owner		= THIS_MODULE,
	.open		= profiles_import_open,
	.write		= profiles_import_write,
	.flush		= profiles_import_flush,
	.release	= profiles_import_release,
};

/*
 *      /sys/kernel/debug/dri/BDF/
 *      ├── sriov
 *      :   ├── provisioning_mode	[auto] custom VGPU_1 VGPU_2
 */

static int provisioning_mode_show(struct seq_file *s, void *unused)
{
	struct drm_printer p = drm_seq_file_printer(s);
	struct xe_device *xe = s->private;
	const char **modes;
	int count, active;

	count = xe_sriov_pf_provision_query_modes(xe, &modes, &active);
	if (count < 0)
		return count;

	emit_choice(&p, active, modes, count);
	kfree(modes);
	return 0;
}

static ssize_t provisioning_mode_write(struct file *file, const char __user *userbuf,
				       size_t count, loff_t *ppos)
{
	struct dentry *dent = file_dentry(file);
	struct xe_device *xe = extract_xe(dent);
	char buf[XE_SRIOV_PF_PROFILE_NAME_SIZE + 1];
	int ret;

	if (*ppos)
		return -ESPIPE;

	/* don't let a truncated name match another profile */
	if (count >= sizeof(buf))
		return -EINVAL;

	ret = simple_write_to_buffer(buf, sizeof(buf) - 1, ppos, userbuf, count);
	if (ret < 0)
		return ret;
	if (ret != count)
		return -EFAULT;
	buf[ret] = '\0';

	guard(xe_pm_runtime)(xe);

	ret = xe_sriov_pf_wait_ready(xe);
	if (ret)
		return ret;

	if (sysfs_streq("", buf))
		ret = -EINVAL;
	else if (sysfs_streq("auto", buf))
		ret = xe_sriov_pf_provision_set_mode(xe, XE_SRIOV_PROVISIONING_MODE_AUTO);
	else if (sysfs_streq("custom", buf))
		ret = xe_sriov_pf_provision_set_custom_mode(xe);
	else
		ret = xe_sriov_pf_reconfigure(xe, buf);

	return ret ?: count;
}

DEFINE_SHOW_STORE_ATTRIBUTE(provisioning_mode);

static void pf_populate_root(struct xe_device *xe, struct dentry *dent)
{
	debugfs_create_file("restore_auto_provisioning", 0200, dent, xe,
			    &restore_auto_provisioning_fops);
	debugfs_create_file("lockdown_vfs_enabling", 0400, dent, xe,
			    &lockdown_vfs_enabling_fops);
	debugfs_create_file("profiles_info", 0400, dent, xe, &profiles_info_fops);
	/* the full debugfs proxy doesn't support the .flush, which does the import */
	debugfs_create_file_unsafe("profiles_import", 0200, dent, xe, &profiles_import_fops);
	debugfs_create_file("provisioning_mode", 0600, dent, xe, &provisioning_mode_fops);
}

static int simple_show(struct seq_file *m, void *data)
{
	struct drm_printer p = drm_seq_file_printer(m);
	struct drm_info_node *node = m->private;
	struct dentry *parent = node->dent->d_parent;
	struct xe_device *xe = parent->d_inode->i_private;
	void (*print)(struct xe_device *, struct drm_printer *) = node->info_ent->data;

	print(xe, &p);
	return 0;
}

static const struct drm_info_list debugfs_list[] = {
	{ .name = "vfs", .show = simple_show, .data = xe_sriov_pf_print_vfs_summary },
	{ .name = "versions", .show = simple_show, .data = xe_sriov_pf_service_print_versions },
};

static void pf_populate_pf(struct xe_device *xe, struct dentry *pfdent)
{
	struct drm_minor *minor = xe->drm.primary;

	drm_debugfs_create_files(debugfs_list, ARRAY_SIZE(debugfs_list), pfdent, minor);
}

/*
 *      /sys/kernel/debug/dri/BDF/
 *      ├── sriov
 *      │   ├── vf1
 *      │   │   ├── migration_data
 *      │   │   ├── pause
 *      │   │   ├── reset
 *      │   │   ├── resume
 *      │   │   ├── stop
 *      │   │   ├── save
 *      │   │   ├── restore
 *      │   │   :
 *      │   ├── vf2
 *      │   │   ├── ...
 */

static int from_file_read_to_vf_call(struct seq_file *s,
				     int (*call)(struct xe_device *, unsigned int))
{
	struct dentry *dent = file_dentry(s->file)->d_parent;
	struct xe_device *xe = extract_xe(dent);
	unsigned int vfid = extract_vfid(dent);
	int ret;

	xe_pm_runtime_get(xe);
	ret = call(xe, vfid);
	xe_pm_runtime_put(xe);

	if (ret < 0)
		return ret;

	return 0;
}

static ssize_t from_file_write_to_vf_call(struct file *file, const char __user *userbuf,
					  size_t count, loff_t *ppos,
					  int (*call)(struct xe_device *, unsigned int))
{
	struct dentry *dent = file_dentry(file)->d_parent;
	struct xe_device *xe = extract_xe(dent);
	unsigned int vfid = extract_vfid(dent);
	bool yes;
	int ret;

	if (*ppos)
		return -EINVAL;
	ret = kstrtobool_from_user(userbuf, count, &yes);
	if (ret < 0)
		return ret;
	if (yes) {
		guard(xe_pm_runtime)(xe);
		ret = call(xe, vfid);
	}
	if (ret < 0)
		return ret;
	return count;
}

#define DEFINE_VF_CONTROL_ATTRIBUTE(OP)						\
static int OP##_show(struct seq_file *s, void *unused)				\
{										\
	return 0;								\
}										\
static ssize_t OP##_write(struct file *file, const char __user *userbuf,	\
			  size_t count, loff_t *ppos)				\
{										\
	return from_file_write_to_vf_call(file, userbuf, count, ppos,		\
					  xe_sriov_pf_control_##OP);		\
}										\
DEFINE_SHOW_STORE_ATTRIBUTE(OP)

#define DEFINE_VF_CONTROL_ATTRIBUTE_RW(OP)					\
static int OP##_show(struct seq_file *s, void *unused)				\
{										\
	return from_file_read_to_vf_call(s,					\
					 xe_sriov_pf_control_finish_##OP);	\
}										\
static ssize_t OP##_write(struct file *file, const char __user *userbuf,	\
			  size_t count, loff_t *ppos)				\
{										\
	return from_file_write_to_vf_call(file, userbuf, count, ppos,		\
					  xe_sriov_pf_control_trigger_##OP);	\
}										\
DEFINE_SHOW_STORE_ATTRIBUTE(OP)

DEFINE_VF_CONTROL_ATTRIBUTE(pause_vf);
DEFINE_VF_CONTROL_ATTRIBUTE(resume_vf);
DEFINE_VF_CONTROL_ATTRIBUTE(stop_vf);
DEFINE_VF_CONTROL_ATTRIBUTE(reset_vf);
DEFINE_VF_CONTROL_ATTRIBUTE_RW(save_vf);
DEFINE_VF_CONTROL_ATTRIBUTE_RW(restore_vf);

static ssize_t data_write(struct file *file, const char __user *buf, size_t count, loff_t *pos)
{
	struct dentry *dent = file_dentry(file)->d_parent;
	struct xe_device *xe = extract_xe(dent);
	unsigned int vfid = extract_vfid(dent);

	if (*pos)
		return -ESPIPE;

	return xe_sriov_pf_migration_write(xe, vfid, buf, count);
}

static ssize_t data_read(struct file *file, char __user *buf, size_t count, loff_t *ppos)
{
	struct dentry *dent = file_dentry(file)->d_parent;
	struct xe_device *xe = extract_xe(dent);
	unsigned int vfid = extract_vfid(dent);

	if (*ppos)
		return -ESPIPE;

	return xe_sriov_pf_migration_read(xe, vfid, buf, count);
}

static const struct file_operations data_vf_fops = {
	.owner		= THIS_MODULE,
	.open		= simple_open,
	.write		= data_write,
	.read		= data_read,
	.llseek		= default_llseek,
};

static ssize_t size_read(struct file *file, char __user *ubuf, size_t count, loff_t *ppos)
{
	struct dentry *dent = file_dentry(file)->d_parent;
	struct xe_device *xe = extract_xe(dent);
	unsigned int vfid = extract_vfid(dent);
	char buf[21];
	ssize_t ret;
	int len;

	xe_pm_runtime_get(xe);
	ret = xe_sriov_pf_migration_size(xe, vfid);
	xe_pm_runtime_put(xe);
	if (ret < 0)
		return ret;

	len = scnprintf(buf, sizeof(buf), "%zd\n", ret);

	return simple_read_from_buffer(ubuf, count, ppos, buf, len);
}

static const struct file_operations size_vf_fops = {
	.owner		= THIS_MODULE,
	.open		= simple_open,
	.read		= size_read,
	.llseek		= default_llseek,
};

static void pf_populate_vf(struct xe_device *xe, struct dentry *vfdent)
{
	debugfs_create_file("pause", 0200, vfdent, xe, &pause_vf_fops);
	debugfs_create_file("resume", 0200, vfdent, xe, &resume_vf_fops);
	debugfs_create_file("stop", 0200, vfdent, xe, &stop_vf_fops);
	debugfs_create_file("reset", 0200, vfdent, xe, &reset_vf_fops);
	debugfs_create_file("save", 0600, vfdent, xe, &save_vf_fops);
	debugfs_create_file("restore", 0600, vfdent, xe, &restore_vf_fops);
	debugfs_create_file("migration_data", 0600, vfdent, xe, &data_vf_fops);
	debugfs_create_file("migration_size", 0400, vfdent, xe, &size_vf_fops);
}

static void pf_populate_with_tiles(struct xe_device *xe, struct dentry *dent, unsigned int vfid)
{
	struct xe_tile *tile;
	unsigned int id;

	for_each_tile(tile, xe, id)
		xe_tile_sriov_pf_debugfs_populate(tile, dent, vfid);
}

/**
 * xe_sriov_pf_debugfs_register - Register PF debugfs attributes.
 * @xe: the &xe_device
 * @root: the root &dentry
 *
 * Create separate directory that will contain all SR-IOV related files,
 * organized per each SR-IOV function (PF, VF1, VF2, ..., VFn).
 */
void xe_sriov_pf_debugfs_register(struct xe_device *xe, struct dentry *root)
{
	int totalvfs = xe_sriov_pf_get_totalvfs(xe);
	struct dentry *pfdent;
	struct dentry *vfdent;
	struct dentry *dent;
	char vfname[16]; /* should be more than enough for "vf%u\0" and VFID(UINT_MAX) */
	unsigned int n;

	/*
	 *      /sys/kernel/debug/dri/BDF/
	 *      ├── sriov		# d_inode->i_private = (xe_device*)
	 *      │   ├── ...
	 */
	dent = debugfs_create_dir("sriov", root);
	if (IS_ERR(dent))
		return;
	dent->d_inode->i_private = xe;

	pf_populate_root(xe, dent);

	/*
	 *      /sys/kernel/debug/dri/BDF/
	 *      ├── sriov		# d_inode->i_private = (xe_device*)
	 *      │   ├── pf		# d_inode->i_private = (xe_device*)
	 *      │   │   ├── ...
	 */
	pfdent = debugfs_create_dir("pf", dent);
	if (IS_ERR(pfdent))
		return;
	pfdent->d_inode->i_private = xe;

	pf_populate_pf(xe, pfdent);
	pf_populate_with_tiles(xe, pfdent, PFID);

	/*
	 *      /sys/kernel/debug/dri/BDF/
	 *      ├── sriov		# d_inode->i_private = (xe_device*)
	 *      │   ├── vf1		# d_inode->i_private = VFID(1)
	 *      │   ├── vf2		# d_inode->i_private = VFID(2)
	 *      │   ├── ...
	 */
	for (n = 1; n <= totalvfs; n++) {
		snprintf(vfname, sizeof(vfname), "vf%u", VFID(n));
		vfdent = debugfs_create_dir(vfname, dent);
		if (IS_ERR(vfdent))
			return;
		vfdent->d_inode->i_private = (void *)(uintptr_t)VFID(n);

		pf_populate_vf(xe, vfdent);
		pf_populate_with_tiles(xe, vfdent, VFID(n));
	}
}
