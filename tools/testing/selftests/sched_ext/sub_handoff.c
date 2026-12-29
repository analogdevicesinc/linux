// SPDX-License-Identifier: GPL-2.0
/*
 * Verify that a task handed between a root scheduler and a sub-scheduler
 * arrives with the p->scx.bpf_priv its new scheduler's ops.init_task() set,
 * and without the dsq_vtime the scheduler it left writes from ops.exit_task().
 * Each scheduler's ops.exit_task() must get its own value back, also when the
 * task never switched to it.
 *
 * Copyright (c) 2026 Meta Platforms, Inc. and affiliates.
 * Author: Changwoo Min <changwoo@igalia.com>
 */
#define _GNU_SOURCE
#include <bpf/bpf.h>
#include <errno.h>
#include <limits.h>
#include <sched.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>
#include <scx/common.h>

#include "cgroup_util.h"
#include "scx_test.h"
#include "util.h"
#include "sub_handoff.bpf.skel.h"

#ifndef SCHED_EXT
#define SCHED_EXT	7
#endif

/* As long as the longest sched_ext watchdog timeout */
#define WAIT_TIMEOUT_MS	30000

struct sub_handoff_ctx {
	struct sub_handoff *root_skel;
	struct sub_handoff *sub_skel;
	struct sub_handoff *fail_skel;
	char sub_cg[PATH_MAX];
	u64 sub_cgid;
	bool cg_created;
};

/* Wait until *@ptr reaches @val, return its last value */
static u64 wait_u64(u64 *ptr, u64 val)
{
	u64 deadline = scx_test_now_ns() + WAIT_TIMEOUT_MS * 1000000ULL;
	u64 v;

	while ((v = __atomic_load_n(ptr, __ATOMIC_ACQUIRE)) < val &&
	       scx_test_now_ns() < deadline)
		usleep(1000);
	return v;
}

static void cleanup(void *ctx_ptr)
{
	struct sub_handoff_ctx *ctx = ctx_ptr;

	sub_handoff__destroy(ctx->fail_skel);
	sub_handoff__destroy(ctx->sub_skel);
	sub_handoff__destroy(ctx->root_skel);
	if (ctx->cg_created)
		cg_destroy(ctx->sub_cg);
	free(ctx);
}

static enum scx_test_status setup(void **ctx_ptr)
{
	struct sub_handoff_ctx *ctx;
	char root[PATH_MAX];

	if (!__COMPAT_struct_has_field("sched_ext_ops", "sub_cgroup_id")) {
		printf("SKIP: sub-schedulers not supported\n");
		return SCX_TEST_SKIP;
	}

	if (!__COMPAT_struct_has_field("sched_ext_entity", "bpf_priv")) {
		printf("SKIP: p->scx.bpf_priv not supported\n");
		return SCX_TEST_SKIP;
	}

	if (cg_find_unified_root(root, sizeof(root), NULL)) {
		printf("SKIP: cgroup v2 root not found\n");
		return SCX_TEST_SKIP;
	}

	ctx = calloc(1, sizeof(*ctx));
	SCX_FAIL_IF(!ctx, "Failed to allocate context");

	/*
	 * SCX_ENUM_INIT() exits the process if vmlinux BTF can't be loaded, so
	 * run it before creating the cgroup that would then be left behind.
	 */
	ctx->root_skel = sub_handoff__open();
	ctx->sub_skel = sub_handoff__open();
	ctx->fail_skel = sub_handoff__open();
	if (!ctx->root_skel || !ctx->sub_skel || !ctx->fail_skel) {
		cleanup(ctx);
		SCX_FAIL("Failed to open skels");
	}
	SCX_ENUM_INIT(ctx->root_skel);
	SCX_ENUM_INIT(ctx->sub_skel);
	SCX_ENUM_INIT(ctx->fail_skel);

	if (snprintf(ctx->sub_cg, sizeof(ctx->sub_cg), "%s/scx_sub_handoff_%d",
		     root, getpid()) >= (int)sizeof(ctx->sub_cg)) {
		cleanup(ctx);
		SCX_FAIL("Sub cgroup path too long");
	}
	if (cg_create(ctx->sub_cg)) {
		int err = errno;

		cleanup(ctx);
		SCX_FAIL("Failed to create sub cgroup (%d)", err);
	}
	ctx->cg_created = true;

	ctx->sub_cgid = scx_test_cgroup_id(ctx->sub_cg);
	if (!ctx->sub_cgid) {
		cleanup(ctx);
		SCX_FAIL("Failed to read sub cgroup ID");
	}

	if (sub_handoff__load(ctx->root_skel)) {
		cleanup(ctx);
		SCX_FAIL("Failed to load root skel");
	}

	ctx->sub_skel->struct_ops.sub_handoff_ops->sub_cgroup_id = ctx->sub_cgid;
	if (sub_handoff__load(ctx->sub_skel)) {
		cleanup(ctx);
		SCX_FAIL("Failed to load sub skel");
	}

	ctx->fail_skel->struct_ops.sub_handoff_ops->sub_cgroup_id = ctx->sub_cgid;
	if (sub_handoff__load(ctx->fail_skel)) {
		cleanup(ctx);
		SCX_FAIL("Failed to load failing sub skel");
	}

	*ctx_ptr = ctx;
	return SCX_TEST_PASS;
}

/* @helper is 0 for the schedulers that track only the target */
static int set_target(struct sub_handoff *skel, pid_t pid, pid_t helper)
{
	skel->bss->target_vpid = pid;
	skel->bss->helper_vpid = helper;
	return scx_test_run_prog(skel->progs.set_target);
}

static enum scx_test_status handoffs(struct sub_handoff_ctx *ctx, pid_t pid,
				     pid_t helper, struct bpf_link **root_link,
				     struct bpf_link **sub_link)
{
	struct sub_handoff__bss *root = ctx->root_skel->bss;
	struct sub_handoff__bss *sub = ctx->sub_skel->bss;
	struct sub_handoff__bss *fail = ctx->fail_skel->bss;
	struct sched_param param = {};
	struct bpf_link *fail_link;
	u64 nr_enable;

	SCX_FAIL_IF(set_target(ctx->root_skel, pid, 0),
		    "Failed to set the root's target");
	SCX_FAIL_IF(set_target(ctx->sub_skel, pid, 0),
		    "Failed to set the sub-scheduler's target");
	SCX_FAIL_IF(set_target(ctx->fail_skel, pid, helper),
		    "Failed to set the failing sub-scheduler's targets");

	*root_link = bpf_map__attach_struct_ops(ctx->root_skel->maps.sub_handoff_ops);
	SCX_FAIL_IF(!*root_link, "Failed to attach root scheduler");

	/* Step 1: Move the target to the sub-cgroup */
	SCX_FAIL_IF(cg_enter(ctx->sub_cg, pid), "Failed to move target into sub cgroup");

	/*
	 * %SCX_OPS_SWITCH_PARTIAL takes only SCHED_EXT tasks. Switching the
	 * target makes the root, the only scheduler yet, enable it.
	 */
	SCX_FAIL_IF(sched_setscheduler(pid, SCHED_EXT, &param),
		    "Failed to switch the target to SCHED_EXT (%d)", errno);
	nr_enable = wait_u64(&root->nr_enable, 1);
	SCX_EQ(nr_enable, 1);

	/* Step 2: Attaching the sub-scheduler hands the target over */
	*sub_link = bpf_map__attach_struct_ops(ctx->sub_skel->maps.sub_handoff_ops);
	if (!*sub_link && errno == EOPNOTSUPP) {
		printf("SKIP: sub-schedulers not supported\n");
		return SCX_TEST_SKIP;
	}
	SCX_FAIL_IF(!*sub_link, "Failed to attach sub scheduler (%d)", errno);

	/*
	 * The sub-scheduler's ops.init_task() runs while the target is still on
	 * the root. It sees the root's bpf_priv and sets its own. The root then
	 * exits the target, gets its own value back and writes dsq_vtime. The
	 * handoff must install the sub-scheduler's value and clear dsq_vtime.
	 */
	nr_enable = wait_u64(&sub->nr_enable, 1);
	SCX_EQ(nr_enable, 1);
	/* The sub-scheduler's ops.init_task() found the target on the root */
	SCX_GT(root->sched_id, 0);
	SCX_GT(sub->sched_id, root->sched_id);
	SCX_EQ(sub->init_owner_id, root->sched_id);
	SCX_EQ(sub->nr_init, 1);
	SCX_EQ(sub->nr_init_args_nonzero, 0);
	SCX_EQ(sub->nr_init_priv, 1);
	SCX_EQ(sub->nr_init_own, 0);
	SCX_EQ(root->nr_exit, 1);
	SCX_EQ(root->nr_exit_cancelled, 0);
	SCX_EQ(root->nr_exit_priv_bad, 0);
	SCX_EQ(root->nr_exit_args_bad, 0);
	SCX_EQ(root->nr_exit_vtime_fail, 0);
	SCX_EQ(sub->nr_enable_bad, 0);
	SCX_EQ(sub->nr_stale_vtime, 0);

	/* Step 3: Detaching the sub-scheduler hands the target back */
	SCX_ASSERT_ALIVE(ctx->sub_skel, uei);
	bpf_link__destroy(*sub_link);
	*sub_link = NULL;

	/*
	 * The same checks in the other direction, from the sub-scheduler's
	 * ops.exit_task() to the root's second ops.enable(). The root's counters
	 * also cover its first ops.init_task() and ops.enable(), when it loaded
	 * and in step 1, where the target had no bpf_priv yet and the root's
	 * value was installed when it loaded.
	 */
	nr_enable = wait_u64(&root->nr_enable, 2);
	SCX_EQ(nr_enable, 2);
	SCX_FAIL_IF(!SCX_TIMED_WAIT_UEI(ctx->sub_skel, uei, WAIT_TIMEOUT_MS),
		    "Sub-scheduler didn't exit");
	SCX_EQ(ctx->sub_skel->data->uei.kind, EXIT_KIND(SCX_EXIT_UNREG));
	/* The root's second ops.init_task() found the target on the sub-scheduler */
	SCX_EQ(root->init_owner_id, sub->sched_id);
	SCX_EQ(root->nr_init, 2);
	SCX_EQ(root->nr_init_args_nonzero, 0);
	SCX_EQ(root->nr_init_priv, 1);
	SCX_EQ(root->nr_init_own, 0);
	SCX_EQ(sub->nr_exit, 1);
	SCX_EQ(sub->nr_exit_cancelled, 0);
	SCX_EQ(sub->nr_exit_priv_bad, 0);
	SCX_EQ(sub->nr_exit_args_bad, 0);
	SCX_EQ(sub->nr_exit_vtime_fail, 0);
	SCX_EQ(root->nr_enable_bad, 0);
	SCX_EQ(root->nr_stale_vtime, 0);
	SCX_EQ(root->nr_enable_not_own, 0);
	SCX_EQ(sub->nr_enable_not_own, 0);

	/* Neither handoff may have made the root exit with an error */
	SCX_ASSERT_ALIVE(ctx->root_skel, uei);

	/*
	 * Step 4: Cancel an init. With the helper also in the cgroup, attach a
	 * sub-scheduler whose second ops.init_task() fails. Its enable aborts
	 * and cancels the init of the target, which it initialized first as the
	 * target joined the cgroup first, and which stays on the root. The
	 * target's ops.exit_task() must get back the value its ops.init_task()
	 * set, while p->scx.bpf_priv keeps the root's.
	 */
	SCX_FAIL_IF(cg_enter(ctx->sub_cg, helper),
		    "Failed to move helper into sub cgroup");
	fail->fail_nth_init = 2;
	fail_link = bpf_map__attach_struct_ops(ctx->fail_skel->maps.sub_handoff_ops);
	bpf_link__destroy(fail_link);
	SCX_FAIL_IF(!SCX_TIMED_WAIT_UEI(ctx->fail_skel, uei, WAIT_TIMEOUT_MS),
		    "Failing sub-scheduler didn't exit");
	SCX_EQ(ctx->fail_skel->data->uei.kind, EXIT_KIND(SCX_EXIT_ERROR));
	SCX_EQ(fail->nr_init, 2);
	SCX_EQ(fail->nr_init_args_nonzero, 0);
	SCX_EQ(fail->nr_enable, 0);
	SCX_EQ(fail->nr_exit, 1);
	SCX_EQ(fail->nr_exit_cancelled, 1);
	/* The target was initialized first, as it joined the cgroup first */
	SCX_EQ(fail->cancelled_pid, fail->target_pid);
	SCX_EQ(fail->nr_exit_priv_bad, 0);
	SCX_EQ(fail->nr_exit_args_bad, 0);
	SCX_ASSERT_ALIVE(ctx->root_skel, uei);

	/*
	 * Step 5: Unload the root. Its ops.exit_task() must get back its own
	 * value, which the cancelled init above left in place.
	 */
	bpf_link__destroy(*root_link);
	*root_link = NULL;
	SCX_FAIL_IF(!SCX_TIMED_WAIT_UEI(ctx->root_skel, uei, WAIT_TIMEOUT_MS),
		    "Root scheduler didn't exit");
	SCX_EQ(ctx->root_skel->data->uei.kind, EXIT_KIND(SCX_EXIT_UNREG));
	SCX_EQ(root->nr_exit, 2);
	SCX_EQ(root->nr_exit_cancelled, 0);
	SCX_EQ(root->nr_exit_priv_bad, 0);
	SCX_EQ(root->nr_exit_args_bad, 0);

	return SCX_TEST_PASS;
}

/* A child that stays stopped, off the runqueue, and exits when continued */
static pid_t fork_stopped(void)
{
	int wstatus;
	pid_t pid;

	pid = fork();
	if (pid < 0)
		return pid;
	if (pid == 0) {
		raise(SIGSTOP);
		_exit(0);
	}
	if (waitpid(pid, &wstatus, WUNTRACED) != pid || !WIFSTOPPED(wstatus)) {
		kill(pid, SIGKILL);
		waitpid(pid, NULL, 0);
		return -1;
	}
	return pid;
}

static enum scx_test_status run(void *ctx_ptr)
{
	struct sub_handoff_ctx *ctx = ctx_ptr;
	struct bpf_link *root_link = NULL, *sub_link = NULL;
	enum scx_test_status status;
	pid_t pid, helper;

	/*
	 * The target and the helper stay stopped through the handoffs.
	 * waitpid() works in any PID namespace, unlike /proc, which may belong
	 * to another one.
	 */
	pid = fork_stopped();
	SCX_FAIL_IF(pid < 0, "Failed to fork a stopped target");
	helper = fork_stopped();
	if (helper < 0) {
		SCX_ERR("Failed to fork a stopped helper");
		status = SCX_TEST_FAIL;
	} else {
		status = handoffs(ctx, pid, helper, &root_link, &sub_link);
	}
	if (status != SCX_TEST_PASS && UEI_EXITED(ctx->root_skel, uei))
		SCX_ERR("Root scheduler exited (kind=%llu): %s",
			(unsigned long long)ctx->root_skel->data->uei.kind,
			ctx->root_skel->data->uei.msg);
	if (status != SCX_TEST_PASS && UEI_EXITED(ctx->sub_skel, uei))
		SCX_ERR("Sub-scheduler exited (kind=%llu): %s",
			(unsigned long long)ctx->sub_skel->data->uei.kind,
			ctx->sub_skel->data->uei.msg);

	bpf_link__destroy(sub_link);
	bpf_link__destroy(root_link);
	kill(pid, SIGCONT);
	waitpid(pid, NULL, 0);
	if (helper > 0) {
		kill(helper, SIGCONT);
		waitpid(helper, NULL, 0);
	}
	return status;
}

struct scx_test sub_handoff = {
	.name = "sub_handoff",
	.description = "Verify the task fields across sub-scheduler handoffs",
	.setup = setup,
	.run = run,
	.cleanup = cleanup,
};
REGISTER_SCX_TEST(&sub_handoff)
