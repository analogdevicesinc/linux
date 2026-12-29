// SPDX-License-Identifier: GPL-2.0
/*
 * A cid-form scheduler for the sub_handoff selftest, loaded three times: as the
 * root and as two sub-schedulers on the same cgroup.
 *
 * Copyright (c) 2026 Meta Platforms, Inc. and affiliates.
 * Author: Changwoo Min <changwoo@igalia.com>
 */
#include <scx/common.bpf.h>

char _license[] SEC("license") = "GPL";

#define INIT_MAGIC	0x5c7d1a1700000000ULL
#define VTIME_MAGIC	0x5c7d7173e0000000ULL

struct {
	__uint(type, BPF_MAP_TYPE_ARENA);
	__uint(map_flags, BPF_F_MMAPABLE);
	__uint(max_entries, 1 << 4);
} arena SEC(".maps");

u64 __arena_global arena_touch;

/*
 * The tasks this scheduler tracks, set by set_target(): the task handed
 * between the schedulers, and a helper that only the failing sub-scheduler
 * tracks
 */
s32 target_pid, helper_pid;

/* The same tasks' pids in user space's PID namespace, set by user space */
s32 target_vpid, helper_vpid;

/* If set, the nth ops.init_task() on a tracked task fails, set by user space */
u64 fail_nth_init;

/* This scheduler's id, and the target's owner id at ops.init_task() */
u64 sched_id, init_owner_id;

/*
 * ops.init_task() calls on tracked tasks, those whose args didn't start at 0,
 * those that saw the target's bpf_priv set, and those that found the target
 * on this scheduler
 */
u64 nr_init, nr_init_args_nonzero, nr_init_priv, nr_init_own;

/*
 * ops.enable() calls on the target, those that didn't find this scheduler's
 * value, those that didn't find the target on this scheduler, and those that
 * saw a dsq_vtime left behind
 */
u64 nr_enable, nr_enable_bad, nr_enable_not_own, nr_stale_vtime;

/*
 * ops.exit_task() calls on tracked tasks and the cancelled ones among them.
 * Those that saw a wrong bpf_priv in @p: a value on a normal exit, anything
 * but the owner's on a cancelled one. Those whose args didn't hand back this
 * scheduler's value, and failed dsq_vtime writes.
 */
u64 nr_exit, nr_exit_cancelled, nr_exit_priv_bad, nr_exit_args_bad;
u64 nr_exit_vtime_fail;

/* The task whose init was cancelled */
s32 cancelled_pid;

UEI_DEFINE(uei);

static bool is_tracked(struct task_struct *p)
{
	return p->pid == target_pid || (helper_pid && p->pid == helper_pid);
}

/* What this scheduler's ops.init_task() sets */
static u64 own_priv(void)
{
	return INIT_MAGIC | scx_bpf_sched_id();
}

s32 BPF_STRUCT_OPS(sub_handoff_select_cid, struct task_struct *p, s32 prev_cid,
		   u64 wake_flags)
{
	return prev_cid;
}

void BPF_STRUCT_OPS(sub_handoff_enqueue, struct task_struct *p, u64 enq_flags)
{
	scx_bpf_dsq_insert(p, SCX_DSQ_LOCAL, SCX_SLICE_DFL, enq_flags);
}

void BPF_STRUCT_OPS(sub_handoff_enable, struct task_struct *p,
		    struct scx_enable_args *args)
{
	if (p->pid != target_pid)
		return;

	__sync_fetch_and_add(&nr_enable, 1);
	if (p->scx.bpf_priv != own_priv())
		__sync_fetch_and_add(&nr_enable_bad, 1);
	if (scx_task_sched_id(p) != scx_bpf_sched_id())
		__sync_fetch_and_add(&nr_enable_not_own, 1);
	if (p->scx.dsq_vtime)
		__sync_fetch_and_add(&nr_stale_vtime, 1);
}

/*
 * @p is not on this scheduler yet. On a handoff, it is still on the other
 * scheduler, whose bpf_priv this sees. The value set here must reach this
 * scheduler's ops.enable(), or its ops.exit_task() if @p never switches.
 */
s32 BPF_STRUCT_OPS(sub_handoff_init_task, struct task_struct *p,
		   struct scx_init_task_args *args)
{
	u64 owner, nth;

	if (!is_tracked(p))
		return 0;

	nth = __sync_add_and_fetch(&nr_init, 1);
	if (fail_nth_init && nth == fail_nth_init)
		return -ENOMEM;

	if (args->bpf_priv)
		__sync_fetch_and_add(&nr_init_args_nonzero, 1);
	if (p->pid == target_pid) {
		if (p->scx.bpf_priv)
			__sync_fetch_and_add(&nr_init_priv, 1);
		owner = scx_task_sched_id(p);
		init_owner_id = owner;
		if (owner == scx_bpf_sched_id())
			__sync_fetch_and_add(&nr_init_own, 1);
	}
	scx_init_task_args_set_priv(args, own_priv());
	return 0;
}

/*
 * The kernel hands back this scheduler's value, whether or not @p switched to
 * it. On a normal exit, @p is still on this scheduler, whose value the kernel
 * has cleared, and the dsq_vtime write must not reach the next scheduler. On a
 * cancelled one, @p is on another scheduler, whose value must stay.
 */
void BPF_STRUCT_OPS(sub_handoff_exit_task, struct task_struct *p,
		    struct scx_exit_task_args *args)
{
	if (!is_tracked(p))
		return;

	__sync_fetch_and_add(&nr_exit, 1);
	if (scx_exit_task_args_priv(args) != own_priv())
		__sync_fetch_and_add(&nr_exit_args_bad, 1);

	if (args->cancelled) {
		__sync_fetch_and_add(&nr_exit_cancelled, 1);
		cancelled_pid = p->pid;
		/* @p stays on its owner, which set the same kind of value */
		if (scx_task_sched_id(p) == scx_bpf_sched_id() ||
		    p->scx.bpf_priv != (INIT_MAGIC | scx_task_sched_id(p)))
			__sync_fetch_and_add(&nr_exit_priv_bad, 1);
		return;
	}

	if (p->scx.bpf_priv)
		__sync_fetch_and_add(&nr_exit_priv_bad, 1);
	if (!scx_bpf_task_set_dsq_vtime(p, VTIME_MAGIC))
		__sync_fetch_and_add(&nr_exit_vtime_fail, 1);
}

s32 BPF_STRUCT_OPS_SLEEPABLE(sub_handoff_sub_attach,
			     struct scx_sub_attach_args *args)
{
	return 0;
}

s32 BPF_STRUCT_OPS_SLEEPABLE(sub_handoff_init)
{
	arena_touch++;
	sched_id = scx_bpf_sched_id();
	return 0;
}

void BPF_STRUCT_OPS(sub_handoff_exit, struct scx_exit_info *ei)
{
	UEI_RECORD(uei, ei);
}

struct task_struct *bpf_task_from_vpid(s32 vpid) __ksym;

static s32 vpid_to_pid(s32 vpid)
{
	struct task_struct *p = bpf_task_from_vpid(vpid);
	s32 pid;

	if (!p)
		return -ESRCH;
	pid = p->pid;
	bpf_task_release(p);
	return pid;
}

/* p->pid is in the initial PID namespace, which user space may not be in */
SEC("syscall")
int set_target(void *ctx)
{
	s32 pid;

	pid = vpid_to_pid(target_vpid);
	if (pid < 0)
		return pid;
	target_pid = pid;

	if (helper_vpid) {
		pid = vpid_to_pid(helper_vpid);
		if (pid < 0)
			return pid;
		helper_pid = pid;
	}
	return 0;
}

SCX_OPS_CID_DEFINE(sub_handoff_ops,
		   .select_cid		= (void *)sub_handoff_select_cid,
		   .enqueue		= (void *)sub_handoff_enqueue,
		   .init_task		= (void *)sub_handoff_init_task,
		   .enable		= (void *)sub_handoff_enable,
		   .exit_task		= (void *)sub_handoff_exit_task,
		   .sub_attach		= (void *)sub_handoff_sub_attach,
		   .init		= (void *)sub_handoff_init,
		   .exit		= (void *)sub_handoff_exit,
		   .flags		= SCX_OPS_SWITCH_PARTIAL,
		   .name		= "sub_handoff");
