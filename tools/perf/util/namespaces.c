// SPDX-License-Identifier: GPL-2.0-only
/*
 *
 * Copyright (C) 2017 Hari Bathini, IBM Corporation
 */

#include "namespaces.h"
#include "event.h"
#include <sys/types.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <limits.h>
#include <sched.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <asm/bug.h>
#include <linux/kernel.h>
#include <linux/zalloc.h>

static const char *perf_ns__names[] = {
	[NET_NS_INDEX]		= "net",
	[UTS_NS_INDEX]		= "uts",
	[IPC_NS_INDEX]		= "ipc",
	[PID_NS_INDEX]		= "pid",
	[USER_NS_INDEX]		= "user",
	[MNT_NS_INDEX]		= "mnt",
	[CGROUP_NS_INDEX]	= "cgroup",
};

const char *perf_ns__name(unsigned int id)
{
	if (id >= ARRAY_SIZE(perf_ns__names))
		return "UNKNOWN";
	return perf_ns__names[id];
}

struct namespaces *namespaces__new(struct perf_record_namespaces *event)
{
	struct namespaces *namespaces;
	u64 link_info_size = ((event ? event->nr_namespaces : NR_NAMESPACES) *
			      sizeof(struct perf_ns_link_info));

	namespaces = zalloc(sizeof(struct namespaces) + link_info_size);
	if (!namespaces)
		return NULL;

	namespaces->end_time = -1;

	if (event)
		memcpy(namespaces->link_info, event->link_info, link_info_size);

	return namespaces;
}

void namespaces__free(struct namespaces *namespaces)
{
	free(namespaces);
}

static int nsinfo__get_nspid(pid_t *tgid, pid_t *nstgid, bool *in_pidns, const char *path)
{
	FILE *f = NULL;
	char *statln = NULL;
	size_t linesz = 0;
	char *nspid;

	f = fopen(path, "r");
	if (f == NULL)
		return -1;

	while (getline(&statln, &linesz, f) != -1) {
		/* Use tgid if CONFIG_PID_NS is not defined. */
		if (strstr(statln, "Tgid:") != NULL) {
			*tgid = (pid_t)strtol(strrchr(statln, '\t'), NULL, 10);
			*nstgid = *tgid;
		}

		if (strstr(statln, "NStgid:") != NULL) {
			nspid = strrchr(statln, '\t');
			*nstgid = (pid_t)strtol(nspid, NULL, 10);
			/*
			 * If innermost tgid is not the first, process is in a different
			 * PID namespace.
			 */
			*in_pidns = (statln + sizeof("NStgid:") - 1) != nspid;
			break;
		}
	}

	fclose(f);
	free(statln);
	return 0;
}

static struct mutex *nsinfo__lock(const struct nsinfo *nsi)
	__returns_ctx_lock(&RC_CHK_ACCESS(nsi)->lock)
{
	return (struct mutex *)&RC_CHK_ACCESS(nsi)->lock;
}

static int nsinfo__init_locked(struct nsinfo *nsi)
	__must_hold(nsinfo__lock(nsi))
{
	char oldns[PATH_MAX];
	char spath[PATH_MAX];
	char *newns = NULL;
	struct stat old_stat;
	struct stat new_stat;
	int rv = -1;

	RC_CHK_ACCESS(nsi)->inited = true;

	if (snprintf(oldns, PATH_MAX, "/proc/self/ns/mnt") >= PATH_MAX)
		return rv;

	if (asprintf(&newns, "/proc/%d/task/%d/ns/mnt",
		     nsinfo__pid(nsi), nsinfo__tid(nsi)) == -1)
		return rv;

	if (stat(oldns, &old_stat) < 0)
		goto out;

	if (stat(newns, &new_stat) < 0)
		goto out;

	/* Check if the mount namespaces differ, if so then indicate that we
	 * want to switch as part of looking up dso/map data.
	 */
	if (old_stat.st_ino != new_stat.st_ino) {
		RC_CHK_ACCESS(nsi)->need_setns = true;
		RC_CHK_ACCESS(nsi)->mntns_path = newns;
		newns = NULL;
	}

	/* If we're dealing with a process that is in a different PID namespace,
	 * attempt to work out the innermost tgid for the process.
	 */
	if (snprintf(spath, PATH_MAX, "/proc/%d/task/%d/status",
		     nsinfo__pid(nsi), nsinfo__tid(nsi)) >= PATH_MAX)
		goto out;

	rv = nsinfo__get_nspid(&RC_CHK_ACCESS(nsi)->tgid, &RC_CHK_ACCESS(nsi)->nstgid,
			       &RC_CHK_ACCESS(nsi)->in_pidns, spath);

out:
	free(newns);
	return rv;
}

int nsinfo__init(struct nsinfo *nsi)
{
	int rv;

	if (!nsi)
		return -1;

	mutex_lock(nsinfo__lock(nsi));
	rv = nsinfo__init_locked(nsi);
	mutex_unlock(nsinfo__lock(nsi));
	return rv;
}

static void nsinfo__ensure_init_locked(struct nsinfo *nsi)
	__must_hold(nsinfo__lock(nsi))
{
	if (!RC_CHK_ACCESS(nsi)->inited)
		nsinfo__init_locked(nsi);
}

static struct nsinfo *nsinfo__alloc(void)
{
	struct nsinfo *res;
	RC_STRUCT(nsinfo) *nsi;

	nsi = calloc(1, sizeof(*nsi));
	if (ADD_RC_CHK(res, nsi)) {
		refcount_set(&nsi->refcnt, 1);
		mutex_init(&nsi->lock);
	}

	return res;
}

struct nsinfo *nsinfo__new_thread(pid_t pid, pid_t tid)
{
	struct nsinfo *nsi;

	if (pid <= 0 || tid <= 0)
		return NULL;

	nsi = nsinfo__alloc();
	if (!nsi)
		return NULL;

	RC_CHK_ACCESS(nsi)->pid = pid;
	RC_CHK_ACCESS(nsi)->tid = tid;
	mutex_lock(nsinfo__lock(nsi));
	RC_CHK_ACCESS(nsi)->tgid = pid;
	RC_CHK_ACCESS(nsi)->nstgid = pid;
	mutex_unlock(nsinfo__lock(nsi));
	return nsi;
}

struct nsinfo *nsinfo__new(pid_t pid)
{
	return nsinfo__new_thread(pid, pid);
}

struct nsinfo *nsinfo__copy(const struct nsinfo *nsi)
{
	struct nsinfo *nnsi;
	pid_t pid, tid, tgid, nstgid;
	bool inited, need_setns, in_pidns;
	char *mntns_path = NULL;

	if (nsi == NULL)
		return NULL;

	nnsi = nsinfo__alloc();
	if (!nnsi)
		return NULL;

	mutex_lock(nsinfo__lock(nsi));
	pid = RC_CHK_ACCESS(nsi)->pid;
	tid = RC_CHK_ACCESS(nsi)->tid;
	tgid = RC_CHK_ACCESS(nsi)->tgid;
	nstgid = RC_CHK_ACCESS(nsi)->nstgid;
	inited = RC_CHK_ACCESS(nsi)->inited;
	need_setns = RC_CHK_ACCESS(nsi)->need_setns;
	in_pidns = RC_CHK_ACCESS(nsi)->in_pidns;
	if (RC_CHK_ACCESS(nsi)->mntns_path) {
		mntns_path = strdup(RC_CHK_ACCESS(nsi)->mntns_path);
		if (!mntns_path) {
			mutex_unlock(nsinfo__lock(nsi));
			nsinfo__put(nnsi);
			return NULL;
		}
	}
	mutex_unlock(nsinfo__lock(nsi));

	RC_CHK_ACCESS(nnsi)->pid = pid;
	RC_CHK_ACCESS(nnsi)->tid = tid;
	mutex_lock(nsinfo__lock(nnsi));
	RC_CHK_ACCESS(nnsi)->tgid = tgid;
	RC_CHK_ACCESS(nnsi)->nstgid = nstgid;
	RC_CHK_ACCESS(nnsi)->inited = inited;
	RC_CHK_ACCESS(nnsi)->need_setns = need_setns;
	RC_CHK_ACCESS(nnsi)->in_pidns = in_pidns;
	RC_CHK_ACCESS(nnsi)->mntns_path = mntns_path;
	mutex_unlock(nsinfo__lock(nnsi));

	return nnsi;
}

static refcount_t *nsinfo__refcnt(struct nsinfo *nsi)
{
	return &RC_CHK_ACCESS(nsi)->refcnt;
}

static void nsinfo__delete(struct nsinfo *nsi)
{
	if (nsi) {
		WARN_ONCE(refcount_read(nsinfo__refcnt(nsi)) != 0, "nsinfo refcnt unbalanced\n");
		mutex_lock(nsinfo__lock(nsi));
		zfree(&RC_CHK_ACCESS(nsi)->mntns_path);
		mutex_unlock(nsinfo__lock(nsi));
		mutex_destroy(&RC_CHK_ACCESS(nsi)->lock);
		RC_CHK_FREE(nsi);
	}
}

struct nsinfo *nsinfo__get(struct nsinfo *nsi)
{
	struct nsinfo *result;

	if (RC_CHK_GET(result, nsi))
		refcount_inc(nsinfo__refcnt(nsi));

	return result;
}

void nsinfo__put(struct nsinfo *nsi)
{
	if (nsi && refcount_dec_and_test(nsinfo__refcnt(nsi)))
		nsinfo__delete(nsi);
	else
		RC_CHK_PUT(nsi);
}

bool nsinfo__need_setns(const struct nsinfo *nsi)
{
	bool ret;

	if (!nsi)
		return false;

	mutex_lock(nsinfo__lock(nsi));
	nsinfo__ensure_init_locked((struct nsinfo *)nsi);
	ret = RC_CHK_ACCESS(nsi)->need_setns;
	mutex_unlock(nsinfo__lock(nsi));
	return ret;
}

void nsinfo__clear_need_setns(struct nsinfo *nsi)
{
	if (!nsi)
		return;

	mutex_lock(nsinfo__lock(nsi));
	RC_CHK_ACCESS(nsi)->inited = true;
	RC_CHK_ACCESS(nsi)->need_setns = false;
	zfree(&RC_CHK_ACCESS(nsi)->mntns_path);
	mutex_unlock(nsinfo__lock(nsi));
}

pid_t nsinfo__tgid(const struct nsinfo *nsi)
{
	pid_t ret;

	mutex_lock(nsinfo__lock(nsi));
	nsinfo__ensure_init_locked((struct nsinfo *)nsi);
	ret = RC_CHK_ACCESS(nsi)->tgid;
	mutex_unlock(nsinfo__lock(nsi));
	return ret;
}

pid_t nsinfo__nstgid(const struct nsinfo *nsi)
{
	pid_t ret;

	mutex_lock(nsinfo__lock(nsi));
	nsinfo__ensure_init_locked((struct nsinfo *)nsi);
	ret = RC_CHK_ACCESS(nsi)->nstgid;
	mutex_unlock(nsinfo__lock(nsi));
	return ret;
}

pid_t nsinfo__pid(const struct nsinfo  *nsi)
{
	return RC_CHK_ACCESS(nsi)->pid;
}

pid_t nsinfo__tid(const struct nsinfo  *nsi)
{
	return RC_CHK_ACCESS(nsi)->tid;
}

bool nsinfo__in_pidns(const struct nsinfo *nsi)
{
	bool ret;

	mutex_lock(nsinfo__lock(nsi));
	nsinfo__ensure_init_locked((struct nsinfo *)nsi);
	ret = RC_CHK_ACCESS(nsi)->in_pidns;
	mutex_unlock(nsinfo__lock(nsi));
	return ret;
}

void nsinfo__set_in_pidns(struct nsinfo *nsi)
{
	mutex_lock(nsinfo__lock(nsi));
	RC_CHK_ACCESS(nsi)->in_pidns = true;
	mutex_unlock(nsinfo__lock(nsi));
}

void nsinfo__mountns_enter(struct nsinfo *nsi,
				  struct nscookie *nc)
{
	char curpath[PATH_MAX];
	char *mntns_path = NULL;
	int oldns = -1;
	int newns = -1;
	char *oldcwd = NULL;

	if (nc == NULL)
		return;

	nc->oldns = -1;
	nc->newns = -1;

	if (!nsi)
		return;

	mutex_lock(nsinfo__lock(nsi));
	nsinfo__ensure_init_locked(nsi);
	if (RC_CHK_ACCESS(nsi)->need_setns && RC_CHK_ACCESS(nsi)->mntns_path)
		mntns_path = strdup(RC_CHK_ACCESS(nsi)->mntns_path);
	mutex_unlock(nsinfo__lock(nsi));

	if (!mntns_path)
		return;

	if (!getcwd(curpath, sizeof(curpath)))
		goto out;

	oldcwd = strdup(curpath);
	if (!oldcwd)
		goto out;

	oldns = open("/proc/self/ns/mnt", O_RDONLY);
	if (oldns < 0)
		goto errout;

	newns = open(mntns_path, O_RDONLY);
	if (newns < 0)
		goto errout;

	if (setns(newns, CLONE_NEWNS) < 0)
		goto errout;

	free(mntns_path);
	nc->oldcwd = oldcwd;
	nc->oldns = oldns;
	nc->newns = newns;
	return;

errout:
	free(oldcwd);
	if (oldns > -1)
		close(oldns);
	if (newns > -1)
		close(newns);
out:
	free(mntns_path);
}

void nsinfo__mountns_exit(struct nscookie *nc)
{
	if (nc == NULL || nc->oldns == -1 || nc->newns == -1 || !nc->oldcwd)
		return;

	setns(nc->oldns, CLONE_NEWNS);

	if (nc->oldcwd) {
		WARN_ON_ONCE(chdir(nc->oldcwd));
		zfree(&nc->oldcwd);
	}

	if (nc->oldns > -1) {
		close(nc->oldns);
		nc->oldns = -1;
	}

	if (nc->newns > -1) {
		close(nc->newns);
		nc->newns = -1;
	}
}

char *nsinfo__realpath(const char *path, struct nsinfo *nsi)
{
	char *rpath;
	struct nscookie nsc;

	nsinfo__mountns_enter(nsi, &nsc);
	rpath = realpath(path, NULL);
	nsinfo__mountns_exit(&nsc);

	return rpath;
}

int nsinfo__stat(const char *filename, struct stat *st, struct nsinfo *nsi)
{
	int ret;
	struct nscookie nsc;

	nsinfo__mountns_enter(nsi, &nsc);
	ret = stat(filename, st);
	nsinfo__mountns_exit(&nsc);

	return ret;
}

bool nsinfo__is_in_root_namespace(void)
{
	pid_t tgid = 0, nstgid = 0;
	bool in_pidns = false;

	nsinfo__get_nspid(&tgid, &nstgid, &in_pidns, "/proc/self/status");
	return !in_pidns;
}
