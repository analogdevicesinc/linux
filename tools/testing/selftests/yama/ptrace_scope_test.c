// SPDX-License-Identifier: GPL-2.0
/*
 * ptrace_scope selftests for the Yama LSM.
 *
 * Every forked helper reports readiness once its credentials are in
 * place, and the parent waits for that before any ptrace attempt, so
 * no result depends on child scheduling.
 */
#include "kselftest_harness.h"
#include "common.h"

/* Credential setups for forked children. */
enum {
	CRED_UNPRIV,		/* unprivileged UID, no capabilities */
	CRED_UID0_NOCAP,	/* UID 0, no capabilities */
	CRED_CAP_PTRACE,	/* unprivileged UID, CAP_SYS_PTRACE */
};

/* Keep CAP_SYS_PTRACE across the drop to an unprivileged UID. */
static int drop_unpriv_keep_ptrace(void)
{
	if (geteuid() != 0)
		return -EPERM;
	if (prctl(PR_SET_KEEPCAPS, 1L, 0, 0, 0) < 0 ||
	    setresgid(UNPRIV_UID, UNPRIV_UID, UNPRIV_UID) < 0 ||
	    setresuid(UNPRIV_UID, UNPRIV_UID, UNPRIV_UID) < 0)
		return -errno;
	if (set_caps_mask(1U << CAP_SYS_PTRACE) < 0)
		return -errno;
	if (prctl(PR_SET_DUMPABLE, 1, 0, 0, 0) < 0)
		return -errno;
	return 0;
}

static int setup_cred(int cred)
{
	switch (cred) {
	case CRED_UID0_NOCAP:
		return set_caps_mask(0);
	case CRED_CAP_PTRACE:
		return drop_unpriv_keep_ptrace();
	default:
		return drop_unpriv();
	}
}

static int attach_fn(void *arg)
{
	return try_attach(*(pid_t *)arg);
}

/*
 * Fork a short-lived child that sets up @cred, reports readiness, then
 * waits for a release byte on *go before running fn(arg) (or exiting
 * immediately when fn is NULL).  The child exits with the negative
 * errno result of fn().
 */
static pid_t fork_helper(int cred, int (*fn)(void *), void *arg, int *go)
{
	char b;
	int ready[2], release[2];
	pid_t pid;
	int rc;

	if (pipe(ready) < 0)
		return -errno;
	if (pipe(release) < 0) {
		rc = -errno;
		close(ready[0]);
		close(ready[1]);
		return rc;
	}
	pid = fork();
	if (pid < 0) {
		rc = -errno;
		close(ready[0]);
		close(ready[1]);
		close(release[0]);
		close(release[1]);
		return rc;
	}
	if (pid == 0) {
		close(ready[0]);
		close(release[1]);
		rc = setup_cred(cred);
		if (rc < 0)
			_exit(-rc);
		if (write_full(ready[1], "1", 1) < 0)
			_exit(EIO);
		if (read_full(release[0], &b, 1) < 0)
			_exit(EIO);
		close(release[0]);
		close(ready[1]);
		rc = fn ? fn(arg) : 0;
		_exit(rc < 0 ? -rc : 0);
	}
	close(ready[1]);
	close(release[0]);
	rc = read_full(ready[0], &b, 1);
	close(ready[0]);
	if (rc < 0) {
		/* The child died before reporting readiness. */
		close(release[1]);
		rc = wait_result(pid);
		return rc < 0 ? rc : -ECHILD;
	}
	*go = release[1];
	return pid;
}

/* Release a fork_helper() child and return its result. */
static int release_helper(int go, pid_t pid)
{
	int rc;

	rc = write_full(go, "1", 1);
	close(go);
	if (rc < 0)
		return rc;
	return wait_result(pid);
}

/*
 * Fork a child that sets up @cred, runs fn(arg) immediately and exits
 * with the negative errno result of fn().
 */
static int child_run(int (*fn)(void *), void *arg, int cred)
{
	pid_t pid = fork();
	int rc;

	if (pid < 0)
		return -errno;
	if (pid == 0) {
		rc = setup_cred(cred);
		if (rc < 0)
			_exit(-rc);
		rc = fn(arg);
		_exit(rc < 0 ? -rc : 0);
	}
	return wait_result(pid);
}

/* ---- scenarios ---- */

static int parent_attach_fn(void *arg)
{
	pid_t target;
	int go;
	int rc;

	(void)arg;
	target = fork_helper(CRED_UNPRIV, NULL, NULL, &go);
	if (target < 0)
		return target;
	rc = try_attach(target);
	release_helper(go, target);
	return rc;
}

/* The child attempts to attach its own parent (this process). */
static int child_attach_fn(void *arg)
{
	pid_t self = getpid();
	pid_t tracer;
	int go;

	(void)arg;
	tracer = fork_helper(CRED_UNPRIV, attach_fn, &self, &go);
	if (tracer < 0)
		return tracer;
	return release_helper(go, tracer);
}

/* One child of this process attaches another one: they are siblings. */
static int sibling_fn(void *arg)
{
	pid_t target;
	pid_t tracer;
	int tgo, go;
	int rc;

	(void)arg;
	target = fork_helper(CRED_UNPRIV, NULL, NULL, &tgo);
	if (target < 0)
		return target;
	tracer = fork_helper(CRED_UNPRIV, attach_fn, &target, &go);
	if (tracer < 0) {
		release_helper(tgo, target);
		return tracer;
	}
	rc = release_helper(go, tracer);
	release_helper(tgo, target);
	return rc;
}

/*
 * The child asks its real parent (this process) to trace it; the
 * parent's credentials decide the outcome.  Called through child_run()
 * with CRED_UNPRIV for an unprivileged parent or CRED_CAP_PTRACE for
 * a parent that only holds CAP_SYS_PTRACE.
 */
static int traceme_fn(void *arg)
{
	pid_t child;
	int rc;

	(void)arg;
	child = fork();
	if (child < 0)
		return -errno;
	if (child == 0) {
		rc = drop_unpriv();
		if (rc < 0)
			_exit(-rc);
		if (ptrace(PTRACE_TRACEME, 0, NULL, NULL) < 0)
			_exit(errno);
		_exit(0);
	}
	return wait_result(child);
}

static int write_scope_fn(void *arg)
{
	(void)arg;
	return write_ptrace_scope(YAMA_SCOPE_RELATIONAL);
}

/*
 * A CAP_SYS_PTRACE holder attaches a target that is not its descendant:
 * the target and the holder are both children of the root caller, so
 * they are siblings.
 */
static int cap_sibling_attach(void)
{
	pid_t target;
	pid_t holder;
	int tgo, hgo;
	int rc;

	target = fork_helper(CRED_UNPRIV, NULL, NULL, &tgo);
	if (target < 0)
		return target;
	holder = fork_helper(CRED_CAP_PTRACE, attach_fn, &target, &hgo);
	if (holder < 0) {
		release_helper(tgo, target);
		return holder;
	}
	rc = release_helper(hgo, holder);
	release_helper(tgo, target);
	return rc;
}

/* ---- sysctl ---- */

TEST(sysctl_permissions_and_bounds)
{
	int orig_scope = -1, cur_scope = -1;
	int rc;

	rc = read_ptrace_scope(&orig_scope);
	if (rc == -ENOENT)
		SKIP(return, "Yama is not active");
	ASSERT_EQ(0, rc);
	EXPECT_GE(orig_scope, YAMA_SCOPE_DISABLED);
	EXPECT_LE(orig_scope, YAMA_SCOPE_NO_ATTACH);

	if (geteuid() != 0) {
		/* The sysctl is 0644: unprivileged writers get EACCES. */
		EXPECT_EQ(-EACCES, write_ptrace_scope(orig_scope));
	} else if (!has_cap_sys_ptrace()) {
		/* UID 0 without CAP_SYS_PTRACE: the handler returns EPERM. */
		EXPECT_EQ(-EPERM, write_ptrace_scope_str("1\n"));
	} else if (!can_drop_unpriv()) {
		SKIP(return, "cannot drop privileges for test children");
	} else {
		/* Unprivileged writer: EACCES from the 0644 file mode. */
		EXPECT_EQ(-EACCES,
			  child_run(write_scope_fn, NULL, CRED_UNPRIV));
		/* UID 0 without CAP_SYS_PTRACE: yama_dointvec_minmax(). */
		EXPECT_EQ(-EPERM,
			  child_run(write_scope_fn, NULL, CRED_UID0_NOCAP));

		/* Out-of-range values are rejected and change nothing. */
		EXPECT_EQ(-EINVAL, write_ptrace_scope_str("-1\n"));
		EXPECT_EQ(-EINVAL, write_ptrace_scope_str("4\n"));
		ASSERT_EQ(0, read_ptrace_scope(&cur_scope));
		EXPECT_EQ(orig_scope, cur_scope);
	}
}

/* ---- scope matrix ---- */

FIXTURE(yama_scope) {
	int orig_scope;
	bool restore;
	const char *skip;
};

FIXTURE_VARIANT(yama_scope) {
	int scope;
	int expect_parent_attach;
	int expect_child_attach;
	int expect_sibling_attach;
	int expect_traceme;
	int expect_cap_attach;
	int expect_cap_traceme;
};

FIXTURE_VARIANT_ADD(yama_scope, disabled) {
	.scope = YAMA_SCOPE_DISABLED,
	.expect_parent_attach = 0,
	.expect_child_attach = 0,
	.expect_sibling_attach = 0,
	.expect_traceme = 0,
	.expect_cap_attach = 0,
	.expect_cap_traceme = 0,
};

FIXTURE_VARIANT_ADD(yama_scope, relational) {
	.scope = YAMA_SCOPE_RELATIONAL,
	.expect_parent_attach = 0,
	.expect_child_attach = -EPERM,
	.expect_sibling_attach = -EPERM,
	.expect_traceme = 0,
	.expect_cap_attach = 0,
	.expect_cap_traceme = 0,
};

FIXTURE_VARIANT_ADD(yama_scope, capability) {
	.scope = YAMA_SCOPE_CAPABILITY,
	.expect_parent_attach = -EPERM,
	.expect_child_attach = -EPERM,
	.expect_sibling_attach = -EPERM,
	.expect_traceme = -EPERM,
	.expect_cap_attach = 0,
	.expect_cap_traceme = 0,
};

FIXTURE_SETUP(yama_scope)
{
	int rc;

	self->skip = NULL;
	self->restore = false;

	rc = read_ptrace_scope(&self->orig_scope);
	if (rc == -ENOENT) {
		self->skip = "Yama is not active";
		return;
	}
	ASSERT_EQ(0, rc);

	if (!can_drop_unpriv()) {
		self->skip = "cannot drop privileges for test children";
		return;
	}

	if (self->orig_scope == variant->scope)
		return;
	if (self->orig_scope == YAMA_SCOPE_NO_ATTACH) {
		self->skip = "ptrace_scope is locked at 3";
		return;
	}

	rc = write_ptrace_scope(variant->scope);
	if (rc == -EACCES || rc == -EPERM) {
		self->skip = "need CAP_SYS_PTRACE to change ptrace_scope";
		return;
	}
	ASSERT_EQ(0, rc);
	self->restore = true;
}

FIXTURE_TEARDOWN(yama_scope)
{
	if (self->restore)
		EXPECT_EQ(0, write_ptrace_scope(self->orig_scope));
}

TEST_F(yama_scope, attach_matrix)
{
	if (self->skip)
		SKIP(return, "%s", self->skip);

	/* Unprivileged parent attaching its child. */
	EXPECT_EQ(variant->expect_parent_attach,
		  child_run(parent_attach_fn, NULL, CRED_UNPRIV));
	/* Unprivileged child attaching its parent. */
	EXPECT_EQ(variant->expect_child_attach,
		  child_run(child_attach_fn, NULL, CRED_UNPRIV));
	/* Unprivileged siblings attaching each other. */
	EXPECT_EQ(variant->expect_sibling_attach,
		  child_run(sibling_fn, NULL, CRED_UNPRIV));
	/* Child asking its unprivileged parent to trace it. */
	EXPECT_EQ(variant->expect_traceme,
		  child_run(traceme_fn, NULL, CRED_UNPRIV));

	if (can_test_cap_ptrace()) {
		/* CAP_SYS_PTRACE holder attaching a non-descendant. */
		EXPECT_EQ(variant->expect_cap_attach,
			  cap_sibling_attach());
		/* Child asking a CAP_SYS_PTRACE parent to trace it. */
		EXPECT_EQ(variant->expect_cap_traceme,
			  child_run(traceme_fn, NULL, CRED_CAP_PTRACE));
	}
}

/* ---- scope 3: no attach, irreversible until reboot ---- */

TEST(scope3_no_attach)
{
	int scope = -1;
	int rc;

	rc = read_ptrace_scope(&scope);
	if (rc == -ENOENT)
		SKIP(return, "Yama is not active");
	ASSERT_EQ(0, rc);
	if (!can_drop_unpriv())
		SKIP(return, "cannot drop privileges for test children");

	if (scope != YAMA_SCOPE_NO_ATTACH) {
		const char *opt_in = getenv("YAMA_TEST_NO_ATTACH");

		if (!opt_in || strcmp(opt_in, "1"))
			SKIP(return,
			     "ptrace_scope=3 is irreversible; set YAMA_TEST_NO_ATTACH=1 to test it");
		rc = write_ptrace_scope(YAMA_SCOPE_NO_ATTACH);
		if (rc == -EACCES || rc == -EPERM)
			SKIP(return, "need CAP_SYS_PTRACE to set ptrace_scope=3");
		ASSERT_EQ(0, rc);
	}

	/* Once at 3 the sysctl locks: writes below the maximum fail. */
	if (geteuid() == 0 && has_cap_sys_ptrace())
		EXPECT_EQ(-EINVAL, write_ptrace_scope(YAMA_SCOPE_DISABLED));
	ASSERT_EQ(0, read_ptrace_scope(&scope));
	EXPECT_EQ(YAMA_SCOPE_NO_ATTACH, scope);

	/* Every attach and TRACEME is denied, whoever attempts it. */
	EXPECT_EQ(-EPERM, child_run(parent_attach_fn, NULL, CRED_UNPRIV));
	EXPECT_EQ(-EPERM, child_run(child_attach_fn, NULL, CRED_UNPRIV));
	EXPECT_EQ(-EPERM, child_run(sibling_fn, NULL, CRED_UNPRIV));
	EXPECT_EQ(-EPERM, child_run(traceme_fn, NULL, CRED_UNPRIV));
	if (can_test_cap_ptrace()) {
		EXPECT_EQ(-EPERM, cap_sibling_attach());
		EXPECT_EQ(-EPERM, child_run(traceme_fn, NULL, CRED_CAP_PTRACE));
	}
}

TEST_HARNESS_MAIN
