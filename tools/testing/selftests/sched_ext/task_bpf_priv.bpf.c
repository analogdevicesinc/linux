// SPDX-License-Identifier: GPL-2.0
/*
 * A BPF program for testing p->scx.bpf_priv.
 *
 * Copyright (c) 2026 Meta Platforms, Inc. and affiliates.
 * Author: Changwoo Min <changwoo@igalia.com>
 */
#include <scx/common.bpf.h>
#include "task_bpf_priv.h"

char _license[] SEC("license") = "GPL";

UEI_DEFINE(uei); /* Error handling */

/*
 * Results of ops.init_task(): calls, those whose args didn't start at 0, those
 * that failed to set the value
 */
u64 nr_init, nr_init_args_nonzero, nr_init_set_fail;

/*
 * Results of ops.enable() and ops.disable(): calls, those that saw a wrong
 * value
 */
u64 nr_enable, nr_enable_bad, nr_disable, nr_disable_bad;

/*
 * Results of ops.exit_task(): calls, those that still saw a value in @p, those
 * whose args didn't hand back the value ops.init_task() set
 */
u64 nr_exit, nr_exit_priv_nonzero, nr_exit_args_bad;

/* The test task's tgid, set by set_target() */
s32 target_tgid;

/* The test task's child's tgid, set on its fork and cleared once it exits */
s32 child_tgid;

/* Result of the last probe() run, overwritten by every run */
u64 probe_priv;

/*
 * The value ops.init_task() sets for @p, 0 if @p isn't the test task or its
 * child. p->real_parent may be freed by the time ops.exit_task() runs for a
 * reaped task, so match the tgids instead.
 */
static u64 target_magic(struct task_struct *p)
{
	if (p->tgid == target_tgid)
		return INIT_MAGIC;
	if (child_tgid && p->tgid == child_tgid)
		return CHILD_MAGIC;
	return 0;
}

/*
 * @p isn't on this scheduler yet. The value set here is installed when it
 * switches over: when the scheduler loads for the test task, and on its fork
 * for the child.
 */
s32 BPF_STRUCT_OPS(task_bpf_priv_init_task, struct task_struct *p,
		   struct scx_init_task_args *args)
{
	struct task_struct *cur = bpf_get_current_task_btf();
	u64 magic;

	/* The target's fork, with @p the child */
	if (cur != p && cur->tgid == target_tgid)
		child_tgid = p->tgid;

	magic = target_magic(p);
	if (!magic)
		return 0;

	__sync_fetch_and_add(&nr_init, 1);
	if (args->bpf_priv)
		__sync_fetch_and_add(&nr_init_args_nonzero, 1);
	if (!scx_init_task_args_set_priv(args, magic))
		__sync_fetch_and_add(&nr_init_set_fail, 1);
	return 0;
}

void BPF_STRUCT_OPS(task_bpf_priv_enable, struct task_struct *p)
{
	u64 magic = target_magic(p);

	if (!magic)
		return;

	__sync_fetch_and_add(&nr_enable, 1);
	if (p->scx.bpf_priv != magic)
		__sync_fetch_and_add(&nr_enable_bad, 1);
}

void BPF_STRUCT_OPS(task_bpf_priv_disable, struct task_struct *p)
{
	u64 magic = target_magic(p);

	if (!magic)
		return;

	/* The kernel clears the value only before ops.exit_task() */
	__sync_fetch_and_add(&nr_disable, 1);
	if (p->scx.bpf_priv != magic)
		__sync_fetch_and_add(&nr_disable_bad, 1);
}

void BPF_STRUCT_OPS(task_bpf_priv_exit_task, struct task_struct *p,
		    struct scx_exit_task_args *args)
{
	u64 magic = target_magic(p);

	if (!magic)
		return;

	/* The kernel cleared @p's value and handed it back in @args */
	__sync_fetch_and_add(&nr_exit, 1);
	if (p->scx.bpf_priv)
		__sync_fetch_and_add(&nr_exit_priv_nonzero, 1);
	if (scx_exit_task_args_priv(args) != magic)
		__sync_fetch_and_add(&nr_exit_args_bad, 1);

	/* The child is gone, and its PID may be reused */
	if (p->tgid == child_tgid)
		child_tgid = 0;
}

void BPF_STRUCT_OPS(task_bpf_priv_exit, struct scx_exit_info *ei)
{
	UEI_RECORD(uei, ei);
}

/* Record the calling task, the test task, as the target */
SEC("syscall")
int set_target(void *ctx)
{
	target_tgid = bpf_get_current_task_btf()->tgid;
	return 0;
}

/*
 * Read the calling task's value. Only BPF_PROG_TEST_RUN from the test runs
 * this program, synchronously in the test task, so the current task is the
 * task under test.
 */
SEC("syscall")
int probe(void *ctx)
{
	probe_priv = bpf_get_current_task_btf()->scx.bpf_priv;
	return 0;
}

SEC(".struct_ops.link")
struct sched_ext_ops task_bpf_priv_ops = {
	.init_task		= (void *)task_bpf_priv_init_task,
	.enable			= (void *)task_bpf_priv_enable,
	.disable		= (void *)task_bpf_priv_disable,
	.exit_task		= (void *)task_bpf_priv_exit_task,
	.exit			= (void *)task_bpf_priv_exit,
	.flags			= SCX_OPS_SWITCH_PARTIAL,
	.name			= "task_bpf_priv",
};
