// SPDX-License-Identifier: GPL-2.0
/*
 * PR_SET_PTRACER selftests for the Yama LSM.
 *
 * The tracee and the tracer workers are unprivileged children of the
 * test process, so every attach attempt has to pass Yama's relation
 * checks instead of the descendant rule.  Tracers stay alive across
 * the assertions, so each grant, replacement and clear is observed on
 * the task it applies to.  Every worker reports readiness before the
 * first command, and commands queue in the pipes, so no result depends
 * on child scheduling.
 */
#include <pthread.h>

#include "kselftest_harness.h"
#include "common.h"

/* Tracee commands: apply PR_SET_PTRACER with @arg, directly or from a
 * non-leader thread.
 */
enum {
	TRACEE_PTRACER = 1,
	TRACEE_PTRACER_THREAD,
};

/* Tracer commands: attach the tracee directly or through a forked
 * child, i.e. as a descendant of the tracer.
 */
enum {
	TRACER_ATTACH = 1,
	TRACER_ATTACH_VIA_CHILD,
};

struct worker {
	pid_t pid;
	int go;		/* parent to worker: one command at a time */
	int res;	/* worker to parent: one int result per command */
};

/* Attach as a descendant of the caller: a child of this process. */
static int attach_via_child(pid_t target)
{
	pid_t child;
	int rc;

	child = fork();
	if (child < 0)
		return -errno;
	if (child == 0) {
		rc = try_attach(target);
		_exit(rc < 0 ? -rc : 0);
	}
	return wait_result(child);
}

/* ---- tracee worker ---- */

struct prctl_thread_arg {
	unsigned long arg2;
	int rc;
};

static void *ptracer_prctl_thread(void *data)
{
	struct prctl_thread_arg *a = data;

	if (prctl(PR_SET_PTRACER, a->arg2, 0, 0, 0) < 0)
		a->rc = -errno;
	else
		a->rc = 0;
	return NULL;
}

/*
 * Run PR_SET_PTRACER on a non-leader thread: the exception must be
 * recorded for the whole thread group.
 */
static int prctl_ptracer_thread(unsigned long arg2)
{
	struct prctl_thread_arg a = {
		.arg2 = arg2,
		.rc = -EIO,
	};
	pthread_t th;
	int rc;

	/* pthread_create() returns the error number, it does not set errno. */
	rc = pthread_create(&th, NULL, ptracer_prctl_thread, &a);
	if (rc)
		return -rc;
	pthread_join(th, NULL);
	return a.rc;
}

/* The tracee: apply PR_SET_PTRACER on request. */
static void tracee_loop(int go, int res, pid_t target)
{
	unsigned long arg;
	uint8_t cmd;
	int rc;

	(void)target;
	for (;;) {
		if (read_full(go, &cmd, sizeof(cmd)) < 0 ||
		    read_full(go, &arg, sizeof(arg)) < 0)
			return;
		if (cmd == TRACEE_PTRACER)
			rc = prctl(PR_SET_PTRACER, arg, 0, 0, 0) < 0 ?
				-errno : 0;
		else if (cmd == TRACEE_PTRACER_THREAD)
			rc = prctl_ptracer_thread(arg);
		else
			return;
		if (write_full(res, &rc, sizeof(rc)) < 0)
			return;
	}
}

/* ---- tracer worker ---- */

/* The tracer: attach the tracee on request. */
static void tracer_loop(int go, int res, pid_t target)
{
	unsigned long arg;
	uint8_t cmd;
	int rc;

	for (;;) {
		if (read_full(go, &cmd, sizeof(cmd)) < 0 ||
		    read_full(go, &arg, sizeof(arg)) < 0)
			return;
		rc = cmd == TRACER_ATTACH_VIA_CHILD ?
			attach_via_child(target) : try_attach(target);
		if (write_full(res, &rc, sizeof(rc)) < 0)
			return;
	}
}

/* ---- worker spawn and control ---- */

#define MAX_WORKERS 4

/* All workers spawned by one test. */
struct worker_set {
	struct worker w[MAX_WORKERS];
	int n;
};

/*
 * Fork a worker that drops to unprivileged credentials and serves
 * commands until its go pipe closes.  The child closes the pipes of
 * previously spawned workers, which would otherwise keep each other's
 * write ends open and never see EOF.  The worker reports readiness
 * once its credentials are in place, so a setup failure is reported
 * here and not as a later command failure.
 */
static pid_t fork_worker(struct worker_set *s, pid_t target,
			 void (*loop)(int, int, pid_t))
{
	struct worker *w = &s->w[s->n];
	int go[2], res[2];
	pid_t pid;
	char b;
	int rc;
	int i;

	if (s->n >= MAX_WORKERS)
		return -E2BIG;
	if (pipe(go) < 0)
		return -errno;
	if (pipe(res) < 0) {
		rc = -errno;
		close(go[0]);
		close(go[1]);
		return rc;
	}
	pid = fork();
	if (pid < 0) {
		rc = -errno;
		close(go[0]);
		close(go[1]);
		close(res[0]);
		close(res[1]);
		return rc;
	}
	if (pid == 0) {
		close(go[1]);
		close(res[0]);
		for (i = 0; i < s->n; i++) {
			close(s->w[i].go);
			close(s->w[i].res);
		}
		rc = drop_unpriv();
		if (rc < 0)
			_exit(-rc);
		if (write_full(res[1], "1", 1) < 0)
			_exit(EIO);
		loop(go[0], res[1], target);
		_exit(0);
	}
	close(go[0]);
	close(res[1]);
	w->pid = pid;
	w->go = go[1];
	w->res = res[0];
	s->n++;

	rc = read_full(w->res, &b, 1);
	if (rc < 0) {
		/* The worker died before reporting readiness. */
		close(w->go);
		close(w->res);
		s->n--;
		rc = wait_result(pid);
		return rc < 0 ? rc : -ECHILD;
	}
	return pid;
}

static pid_t fork_tracee(struct worker_set *s)
{
	return fork_worker(s, 0, tracee_loop);
}

static pid_t fork_tracer(struct worker_set *s, pid_t target)
{
	return fork_worker(s, target, tracer_loop);
}

/* Send one command and return the worker's int result. */
static int worker_cmd(struct worker *w, uint8_t cmd, unsigned long arg)
{
	int rc;
	int res;

	rc = write_full(w->go, &cmd, sizeof(cmd));
	if (!rc)
		rc = write_full(w->go, &arg, sizeof(arg));
	if (rc)
		return rc;
	if (read_full(w->res, &res, sizeof(res)) < 0)
		return -EIO;
	return res;
}

/* PR_SET_PTRACER(@arg2) on the tracee, directly or from a thread. */
static int tracee_prctl(struct worker *w, unsigned long arg2, bool thread)
{
	return worker_cmd(w, thread ? TRACEE_PTRACER_THREAD : TRACEE_PTRACER,
			  arg2);
}

/* Attach the tracee from the tracer, or from a descendant of it. */
static int tracer_attach(struct worker *w, bool via_child)
{
	return worker_cmd(w, via_child ? TRACER_ATTACH_VIA_CHILD :
			TRACER_ATTACH, 0);
}

/* Close every command pipe, then reap all workers. */
static void workers_stop(struct worker_set *s)
{
	int i;

	for (i = 0; i < s->n; i++) {
		close(s->w[i].go);
		close(s->w[i].res);
	}
	for (i = 0; i < s->n; i++)
		wait_result(s->w[i].pid);
}

/* ---- tests ---- */

FIXTURE(yama_relational) {
	int orig_scope;
	bool restore;
	const char *skip;
};

FIXTURE_SETUP(yama_relational)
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

	if (self->orig_scope == YAMA_SCOPE_RELATIONAL)
		return;
	if (self->orig_scope == YAMA_SCOPE_NO_ATTACH) {
		self->skip = "ptrace_scope is locked at 3";
		return;
	}

	rc = write_ptrace_scope(YAMA_SCOPE_RELATIONAL);
	if (rc == -EACCES || rc == -EPERM) {
		self->skip = "need CAP_SYS_PTRACE to set ptrace_scope=1";
		return;
	}
	ASSERT_EQ(0, rc);
	self->restore = true;
}

FIXTURE_TEARDOWN(yama_relational)
{
	if (self->restore)
		EXPECT_EQ(0, write_ptrace_scope(self->orig_scope));
}

TEST_F(yama_relational, pr_set_ptracer_lifecycle)
{
	struct worker_set s = {};
	struct worker *tracee = &s.w[0];
	struct worker *t1 = &s.w[1];
	struct worker *t2 = &s.w[2];
	struct worker *t3 = &s.w[3];
	pid_t dead;

	if (self->skip)
		SKIP(return, "%s", self->skip);

	/* Spawn every worker first, so no later fork can recycle @dead. */
	ASSERT_GE(fork_tracee(&s), 0);
	ASSERT_GE(fork_tracer(&s, tracee->pid), 0);
	ASSERT_GE(fork_tracer(&s, tracee->pid), 0);
	ASSERT_GE(fork_tracer(&s, tracee->pid), 0);

	/* A reaped PID is rejected. */
	dead = fork();
	ASSERT_GE(dead, 0);
	if (dead == 0)
		_exit(0);
	ASSERT_EQ(0, wait_result(dead));
	EXPECT_EQ(-EINVAL, tracee_prctl(tracee, dead, false));

	/* A granted tracer and its descendants may attach, others not. */
	EXPECT_EQ(0, tracee_prctl(tracee, t1->pid, false));
	EXPECT_EQ(0, tracer_attach(t1, false));
	EXPECT_EQ(0, tracer_attach(t1, true));
	EXPECT_EQ(-EPERM, tracer_attach(t3, false));

	/* Granting another tracer revokes the first one, which is alive. */
	EXPECT_EQ(0, tracee_prctl(tracee, t2->pid, false));
	EXPECT_EQ(-EPERM, tracer_attach(t1, false));
	EXPECT_EQ(0, tracer_attach(t2, false));

	/* Clearing removes the exception. */
	EXPECT_EQ(0, tracee_prctl(tracee, 0, false));
	EXPECT_EQ(-EPERM, tracer_attach(t2, false));

	/* PR_SET_PTRACER_ANY admits any process. */
	EXPECT_EQ(0, tracee_prctl(tracee, PR_SET_PTRACER_ANY, false));
	EXPECT_EQ(0, tracer_attach(t1, false));
	EXPECT_EQ(0, tracer_attach(t3, false));

	workers_stop(&s);
}

TEST_F(yama_relational, pr_set_ptracer_non_leader_thread)
{
	struct worker_set s = {};
	struct worker *tracee = &s.w[0];
	struct worker *t1 = &s.w[1];
	struct worker *t3 = &s.w[2];

	if (self->skip)
		SKIP(return, "%s", self->skip);

	ASSERT_GE(fork_tracee(&s), 0);
	ASSERT_GE(fork_tracer(&s, tracee->pid), 0);
	ASSERT_GE(fork_tracer(&s, tracee->pid), 0);

	/* Without a grant the tracer cannot attach. */
	EXPECT_EQ(-EPERM, tracer_attach(t1, false));

	/* A non-leader thread grants the exception process-wide. */
	EXPECT_EQ(0, tracee_prctl(tracee, t1->pid, true));
	EXPECT_EQ(0, tracer_attach(t1, false));

	/* Clearing from a non-leader thread revokes it again. */
	EXPECT_EQ(0, tracee_prctl(tracee, 0, true));
	EXPECT_EQ(-EPERM, tracer_attach(t1, false));

	/* ANY from a non-leader thread admits any process. */
	EXPECT_EQ(0, tracee_prctl(tracee, PR_SET_PTRACER_ANY, true));
	EXPECT_EQ(0, tracer_attach(t3, false));

	workers_stop(&s);
}

TEST_HARNESS_MAIN
