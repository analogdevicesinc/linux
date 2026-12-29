// SPDX-License-Identifier: GPL-2.0
/*
 * Test for scx_bpf_sched_id() and scx_task_sched_id().
 *
 * Copyright (c) 2026 Meta Platforms, Inc. and affiliates.
 * Author: Changwoo Min <changwoo@igalia.com>
 */
#include <bpf/bpf.h>
#include <sched.h>
#include <scx/common.h>
#include <unistd.h>
#include "sched_id.bpf.skel.h"
#include "scx_test.h"
#include "util.h"

#define SCHED_EXT	7

/*
 * Load a scheduler, move this task onto it and return the scheduler's id, after
 * checking that the task reports the same owner and that both read 0 once the
 * scheduler is unloaded.
 */
static enum scx_test_status load_and_check(u64 *id)
{
	enum scx_test_status status = SCX_TEST_FAIL;
	struct sched_id *skel;
	struct bpf_link *link = NULL;

	skel = sched_id__open();
	SCX_FAIL_IF(!skel, "Failed to open skel");
	SCX_ENUM_INIT(skel);
	if (sched_id__load(skel)) {
		SCX_ERR("Failed to load skel");
		goto out;
	}
	if (bpf_program__assoc_struct_ops(skel->progs.probe,
					  skel->maps.sched_id_ops, NULL)) {
		SCX_ERR("Failed to associate probe with sched_id_ops");
		goto out;
	}

	link = bpf_map__attach_struct_ops(skel->maps.sched_id_ops);
	if (!link) {
		SCX_ERR("Failed to attach struct_ops");
		goto out;
	}

	/*
	 * Step 1: Under %SCX_OPS_SWITCH_PARTIAL, a task that isn't SCHED_EXT
	 * is on the scheduler too. The task must report the scheduler's id
	 * before and after switching to SCHED_EXT.
	 */
	if (scx_test_run_prog(skel->progs.probe)) {
		SCX_ERR("Failed to probe");
		goto out;
	}
	*id = skel->bss->probe_sched_id;
	if (!*id || skel->bss->probe_task_sched_id != *id) {
		SCX_ERR("sched_id=%llu task_sched_id=%llu",
			(unsigned long long)*id,
			(unsigned long long)skel->bss->probe_task_sched_id);
		goto out;
	}
	if (scx_test_set_policy(SCHED_EXT) ||
	    scx_test_run_prog(skel->progs.probe)) {
		SCX_ERR("Failed to switch to SCHED_EXT and probe");
		goto out;
	}
	if (skel->bss->probe_task_sched_id != *id) {
		SCX_ERR("On SCHED_EXT: task_sched_id=%llu",
			(unsigned long long)skel->bss->probe_task_sched_id);
		goto out;
	}

	/* Step 2: Both read 0 after the scheduler is unloaded */
	bpf_link__destroy(link);
	link = NULL;
	if (scx_test_run_prog(skel->progs.probe) ||
	    skel->bss->probe_sched_id || skel->bss->probe_task_sched_id) {
		SCX_ERR("After unload: sched_id=%llu task_sched_id=%llu",
			(unsigned long long)skel->bss->probe_sched_id,
			(unsigned long long)skel->bss->probe_task_sched_id);
		goto out;
	}

	status = SCX_TEST_PASS;
out:
	if (status != SCX_TEST_PASS && UEI_EXITED(skel, uei))
		SCX_ERR("Scheduler exited (kind=%llu): %s",
			(unsigned long long)skel->data->uei.kind,
			skel->data->uei.msg);
	scx_test_set_policy(SCHED_OTHER);
	bpf_link__destroy(link);
	sched_id__destroy(skel);
	return status;
}

static enum scx_test_status run(void *ctx)
{
	enum scx_test_status status;
	u64 id1 = 0, id2 = 0;

	status = load_and_check(&id1);
	SCX_EQ(status, SCX_TEST_PASS);

	/* Step 3: A new instance gets a larger id */
	status = load_and_check(&id2);
	SCX_EQ(status, SCX_TEST_PASS);
	SCX_GT(id2, id1);

	return SCX_TEST_PASS;
}

struct scx_test sched_id = {
	.name = "sched_id",
	.description = "Verify scx_bpf_sched_id() and scx_task_sched_id()",
	.run = run,
};
REGISTER_SCX_TEST(&sched_id)
