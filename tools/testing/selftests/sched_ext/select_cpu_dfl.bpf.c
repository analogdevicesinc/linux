/* SPDX-License-Identifier: GPL-2.0 */
/*
 * A scheduler that validates the behavior of direct dispatching with a default
 * select_cpu implementation.
 *
 * Copyright (c) 2023 Meta Platforms, Inc. and affiliates.
 * Copyright (c) 2023 David Vernet <dvernet@meta.com>
 * Copyright (c) 2023 Tejun Heo <tj@kernel.org>
 */

#include <scx/common.bpf.h>

char _license[] SEC("license") = "GPL";

UEI_DEFINE(uei);

s32 runner_pid;		/* set by userspace */
u64 nr_wakeups, nr_enqueued;

/*
 * Count only the children. The runner is woken up by their exits, and such sync
 * wakeups can find an idle CPU without the main search.
 */
static bool is_child_wakeup(const struct task_struct *p, u64 enq_flags)
{
	return (enq_flags & SCX_ENQ_WAKEUP) &&
		p->real_parent->tgid == runner_pid;
}

void BPF_STRUCT_OPS(select_cpu_dfl_runnable, struct task_struct *p,
		    u64 enq_flags)
{
	if (is_child_wakeup(p, enq_flags))
		__sync_fetch_and_add(&nr_wakeups, 1);
}

void BPF_STRUCT_OPS(select_cpu_dfl_enqueue, struct task_struct *p,
		    u64 enq_flags)
{
	if (is_child_wakeup(p, enq_flags))
		__sync_fetch_and_add(&nr_enqueued, 1);

	scx_bpf_dsq_insert(p, SCX_DSQ_GLOBAL, SCX_SLICE_DFL, enq_flags);
}

void BPF_STRUCT_OPS(select_cpu_dfl_exit, struct scx_exit_info *ei)
{
	UEI_RECORD(uei, ei);
}

SEC(".struct_ops.link")
struct sched_ext_ops select_cpu_dfl_ops = {
	.runnable		= (void *) select_cpu_dfl_runnable,
	.enqueue		= (void *) select_cpu_dfl_enqueue,
	.exit			= (void *) select_cpu_dfl_exit,
	/* Only a direct dispatch should skip ops.enqueue() */
	.flags			= SCX_OPS_ENQ_EXITING |
				  SCX_OPS_ENQ_MIGRATION_DISABLED,
	.name			= "select_cpu_dfl",
};
