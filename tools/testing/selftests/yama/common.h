/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Shared helpers for the Yama selftests.
 */
#ifndef YAMA_COMMON_H
#define YAMA_COMMON_H

#include <errno.h>
#include <fcntl.h>
#include <linux/capability.h>
#include <linux/prctl.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/prctl.h>
#include <sys/ptrace.h>
#include <sys/syscall.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#define YAMA_SYSCTL_PATH "/proc/sys/kernel/yama/ptrace_scope"
#define UNPRIV_UID 65534

/* Matches the enum in security/yama/yama_lsm.c. */
enum yama_scope {
	YAMA_SCOPE_DISABLED = 0,
	YAMA_SCOPE_RELATIONAL,
	YAMA_SCOPE_CAPABILITY,
	YAMA_SCOPE_NO_ATTACH,
};

/* ---- ptrace_scope sysctl ---- */

static inline int read_ptrace_scope(int *scope)
{
	char buf[16];
	char *end;
	long val;
	ssize_t n;
	int fd;
	int rc;

	fd = open(YAMA_SYSCTL_PATH, O_RDONLY);
	if (fd < 0)
		return -errno;
	n = read(fd, buf, sizeof(buf) - 1);
	rc = n < 0 ? -errno : 0;
	close(fd);
	if (rc)
		return rc;
	buf[n] = '\0';

	errno = 0;
	val = strtol(buf, &end, 10);
	if (errno || end == buf || (*end != '\n' && *end != '\0'))
		return -EINVAL;
	*scope = (int)val;
	return 0;
}

static inline int write_ptrace_scope_str(const char *str)
{
	size_t len = strlen(str);
	ssize_t n;
	int fd;
	int rc;

	fd = open(YAMA_SYSCTL_PATH, O_WRONLY);
	if (fd < 0)
		return -errno;
	n = write(fd, str, len);
	rc = n < 0 ? -errno : (n == (ssize_t)len ? 0 : -EIO);
	close(fd);
	return rc;
}

static inline int write_ptrace_scope(int scope)
{
	char buf[16];

	snprintf(buf, sizeof(buf), "%d\n", scope);
	return write_ptrace_scope_str(buf);
}

/* ---- capabilities ---- */

/* Check the effective capability mask of the current task. */
static inline bool has_cap(int cap)
{
	struct __user_cap_header_struct hdr = {
		.version = _LINUX_CAPABILITY_VERSION_3,
	};
	struct __user_cap_data_struct data[_LINUX_CAPABILITY_U32S_3] = {};

	if (syscall(__NR_capget, &hdr, data) < 0)
		return false;
	return data[CAP_TO_INDEX(cap)].effective & CAP_TO_MASK(cap);
}

static inline bool has_cap_sys_ptrace(void)
{
	return has_cap(CAP_SYS_PTRACE);
}

/*
 * Test children drop to UNPRIV_UID, which a UID 0 task can only do
 * with CAP_SETUID and CAP_SETGID (containers often run UID 0 with a
 * reduced capability set).
 */
static inline bool can_drop_unpriv(void)
{
	return geteuid() != 0 ||
	       (has_cap(CAP_SETUID) && has_cap(CAP_SETGID));
}

/* The CAP_SYS_PTRACE cases need the capability and droppable children. */
static inline bool can_test_cap_ptrace(void)
{
	return geteuid() == 0 && has_cap_sys_ptrace() && can_drop_unpriv();
}

/* ---- credentials ---- */

static inline int set_caps_mask(uint32_t mask)
{
	struct __user_cap_header_struct hdr = {
		.version = _LINUX_CAPABILITY_VERSION_3,
	};
	struct __user_cap_data_struct data[_LINUX_CAPABILITY_U32S_3] = {};

	data[0].effective = mask;
	data[0].permitted = mask;
	if (syscall(__NR_capset, &hdr, data) < 0)
		return -errno;
	return 0;
}

/*
 * Dropping UIDs clears the dumpable flag, which would make the DAC
 * checks in ptrace_may_access() fail before Yama runs, so restore it
 * afterwards.
 */
static inline int drop_unpriv(void)
{
	if (geteuid() == 0 &&
	    (setresgid(UNPRIV_UID, UNPRIV_UID, UNPRIV_UID) < 0 ||
	     setresuid(UNPRIV_UID, UNPRIV_UID, UNPRIV_UID) < 0))
		return -errno;
	if (set_caps_mask(0) < 0)
		return -errno;
	if (prctl(PR_SET_DUMPABLE, 1, 0, 0, 0) < 0)
		return -errno;
	return 0;
}

/* ---- process helpers ---- */

/* Pipe I/O with EINTR retry; return a negative errno on failure. */
static inline int read_full(int fd, void *buf, size_t len)
{
	uint8_t *p = buf;

	while (len) {
		ssize_t n = read(fd, p, len);

		if (n < 0) {
			if (errno == EINTR)
				continue;
			return -errno;
		}
		if (!n)
			return -EIO;
		p += n;
		len -= n;
	}
	return 0;
}

static inline int write_full(int fd, const void *buf, size_t len)
{
	const uint8_t *p = buf;

	while (len) {
		ssize_t n = write(fd, p, len);

		if (n < 0) {
			if (errno == EINTR)
				continue;
			return -errno;
		}
		if (!n)
			return -EIO;
		p += n;
		len -= n;
	}
	return 0;
}

/* Wait for a child and return its exit status as a negative errno. */
static inline int wait_result(pid_t pid)
{
	int status;

	while (waitpid(pid, &status, 0) < 0) {
		if (errno != EINTR)
			return -errno;
	}
	if (!WIFEXITED(status))
		return -EFAULT;
	return -WEXITSTATUS(status);
}

static inline int try_attach(pid_t target)
{
	int status;

	if (ptrace(PTRACE_ATTACH, target, NULL, NULL) < 0)
		return -errno;
	while (waitpid(target, &status, 0) < 0) {
		if (errno != EINTR) {
			ptrace(PTRACE_DETACH, target, NULL, NULL);
			return -errno;
		}
	}
	if (ptrace(PTRACE_DETACH, target, NULL, NULL) < 0)
		return -errno;
	return 0;
}

#endif /* YAMA_COMMON_H */
