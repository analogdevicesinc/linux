// SPDX-License-Identifier: GPL-2.0
/*
 * A BPF program for testing scx_bpf_sched_id() and scx_task_sched_id().
 *
 * Copyright (c) 2026 Meta Platforms, Inc. and affiliates.
 * Author: Changwoo Min <changwoo@igalia.com>
 */
#include <scx/common.bpf.h>

char _license[] SEC("license") = "GPL";

UEI_DEFINE(uei); /* Error handling */

/* Results of the last probe() run, overwritten by every run */
u64 probe_sched_id;
u64 probe_task_sched_id;

void BPF_STRUCT_OPS(sched_id_exit, struct scx_exit_info *ei)
{
	UEI_RECORD(uei, ei);
}

/*
 * Read this scheduler's id and the id of the calling task's scheduler. Only
 * BPF_PROG_TEST_RUN from the test runs this program, synchronously in the
 * test task, so the current task is the task under test.
 */
SEC("syscall")
int probe(void *ctx)
{
	struct task_struct *p = bpf_get_current_task_btf();

	probe_sched_id = scx_bpf_sched_id();
	probe_task_sched_id = scx_task_sched_id(p);
	return 0;
}

SEC(".struct_ops.link")
struct sched_ext_ops sched_id_ops = {
	.exit			= (void *)sched_id_exit,
	.flags			= SCX_OPS_SWITCH_PARTIAL,
	.name			= "sched_id",
};
