// SPDX-License-Identifier: GPL-2.0
/*
 * Test for p->scx.bpf_priv across class changes, fork and unload.
 *
 * Copyright (c) 2026 Meta Platforms, Inc. and affiliates.
 * Author: Changwoo Min <changwoo@igalia.com>
 */
#include <bpf/bpf.h>
#include <sched.h>
#include <scx/common.h>
#include <sys/wait.h>
#include <unistd.h>
#include "task_bpf_priv.bpf.skel.h"
#include "task_bpf_priv.h"
#include "scx_test.h"
#include "util.h"

#define SCHED_EXT	7

/* Read this task's value into probe_priv */
static int probe(struct task_bpf_priv *skel)
{
	return scx_test_run_prog(skel->progs.probe);
}

static enum scx_test_status steps(struct task_bpf_priv *skel,
				  struct bpf_link **link)
{
	int status;
	pid_t pid;

	/*
	 * Step 0: The scheduler owns this task since it loaded, although the
	 * task isn't on SCHED_EXT yet. The value its ops.init_task() set must
	 * be installed.
	 */
	SCX_FAIL_IF(probe(skel), "Failed to run probe()");
	SCX_EQ(skel->bss->probe_priv, INIT_MAGIC);

	/* Step 1: Switch this task to SCHED_EXT, which keeps the value */
	SCX_FAIL_IF(scx_test_set_policy(SCHED_EXT),
		    "Failed to switch to SCHED_EXT");
	SCX_FAIL_IF(probe(skel), "Failed to run probe()");
	SCX_EQ(skel->bss->probe_priv, INIT_MAGIC);

	/*
	 * Step 2: Fork a child on SCHED_EXT. The child gets the value its own
	 * ops.init_task() set, which ops.enable() and ops.exit_task() check,
	 * and this task's value is unchanged.
	 */
	pid = fork();
	SCX_FAIL_IF(pid < 0, "Failed to fork");
	if (pid == 0)
		_exit(0);
	SCX_FAIL_IF(waitpid(pid, &status, 0) != pid,
		    "Failed to wait for the child");
	SCX_FAIL_IF(!WIFEXITED(status) || WEXITSTATUS(status),
		    "The child failed");
	SCX_FAIL_IF(probe(skel), "Failed to run probe()");
	SCX_EQ(skel->bss->probe_priv, INIT_MAGIC);

	/*
	 * Step 3: Switch this task to SCHED_OTHER. %SCX_OPS_SWITCH_PARTIAL
	 * leaves SCHED_OTHER tasks on the fair class, but the task stays on the
	 * scheduler, so the value survives.
	 */
	SCX_FAIL_IF(scx_test_set_policy(SCHED_OTHER),
		    "Failed to switch to SCHED_OTHER");
	SCX_FAIL_IF(probe(skel), "Failed to run probe()");
	SCX_EQ(skel->bss->probe_priv, INIT_MAGIC);

	/* Step 4: Switch this task back to SCHED_EXT */
	SCX_FAIL_IF(scx_test_set_policy(SCHED_EXT),
		    "Failed to switch to SCHED_EXT");
	SCX_FAIL_IF(probe(skel), "Failed to run probe()");
	SCX_EQ(skel->bss->probe_priv, INIT_MAGIC);

	/* Step 5: Unload the scheduler */
	SCX_ASSERT_ALIVE(skel, uei);
	bpf_link__destroy(*link);
	*link = NULL;

	/*
	 * The scheduler must exit by unregistration, not by an error. The task
	 * left the scheduler, so the value is gone.
	 */
	SCX_EQ(skel->data->uei.kind, EXIT_KIND(SCX_EXIT_UNREG));
	SCX_FAIL_IF(probe(skel), "Failed to run probe()");
	SCX_EQ(skel->bss->probe_priv, 0);

	/*
	 * ops.init_task() ran for this task when the scheduler loaded and for
	 * the child on its fork. Both started from 0 and set a value.
	 */
	SCX_EQ(skel->bss->nr_init, 2);
	SCX_EQ(skel->bss->nr_init_args_nonzero, 0);
	SCX_EQ(skel->bss->nr_init_set_fail, 0);

	/*
	 * ops.enable() ran twice for this task and once for the child, and
	 * ops.disable() ran for this task in steps 3 and 5 and once for the
	 * child. Each saw the task's own value.
	 */
	SCX_EQ(skel->bss->nr_enable, 3);
	SCX_EQ(skel->bss->nr_enable_bad, 0);
	SCX_EQ(skel->bss->nr_disable, 3);
	SCX_EQ(skel->bss->nr_disable_bad, 0);

	/*
	 * ops.exit_task() ran for the child and for this task in step 5. Each
	 * found the value cleared and got it back in its args.
	 */
	SCX_EQ(skel->bss->nr_exit, 2);
	SCX_EQ(skel->bss->nr_exit_priv_nonzero, 0);
	SCX_EQ(skel->bss->nr_exit_args_bad, 0);

	return SCX_TEST_PASS;
}

static enum scx_test_status run(void *ctx)
{
	enum scx_test_status status = SCX_TEST_FAIL;
	struct task_bpf_priv *skel;
	struct bpf_link *link = NULL;

	if (!__COMPAT_struct_has_field("sched_ext_entity", "bpf_priv")) {
		printf("SKIP: p->scx.bpf_priv not supported\n");
		return SCX_TEST_SKIP;
	}

	skel = task_bpf_priv__open();
	SCX_FAIL_IF(!skel, "Failed to open skel");
	SCX_ENUM_INIT(skel);
	if (task_bpf_priv__load(skel)) {
		SCX_ERR("Failed to load skel");
		goto out;
	}

	/* Before the attach, so that no op sees target_tgid unset */
	if (scx_test_run_prog(skel->progs.set_target)) {
		SCX_ERR("Failed to set the target");
		goto out;
	}

	/*
	 * Step 0 needs this task outside SCHED_EXT when the scheduler loads,
	 * so that it checks the value installed without ops.enable().
	 */
	if (scx_test_set_policy(SCHED_OTHER)) {
		SCX_ERR("Failed to switch to SCHED_OTHER");
		goto out;
	}

	link = bpf_map__attach_struct_ops(skel->maps.task_bpf_priv_ops);
	if (!link) {
		SCX_ERR("Failed to attach struct_ops");
		goto out;
	}

	status = steps(skel, &link);
	if (status != SCX_TEST_PASS && UEI_EXITED(skel, uei))
		SCX_ERR("Scheduler exited (kind=%llu): %s",
			(unsigned long long)skel->data->uei.kind,
			skel->data->uei.msg);

out:
	/* Restore the policy even if a step failed */
	scx_test_set_policy(SCHED_OTHER);
	bpf_link__destroy(link);
	task_bpf_priv__destroy(skel);

	return status;
}

struct scx_test task_bpf_priv = {
	.name = "task_bpf_priv",
	.description = "Verify p->scx.bpf_priv across class changes",
	.run = run,
};
REGISTER_SCX_TEST(&task_bpf_priv)
