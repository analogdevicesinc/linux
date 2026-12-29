/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Values shared by task_bpf_priv.bpf.c and task_bpf_priv.c.
 *
 * Copyright (c) 2026 Meta Platforms, Inc. and affiliates.
 * Author: Changwoo Min <changwoo@igalia.com>
 */
#ifndef __TASK_BPF_PRIV_H__
#define __TASK_BPF_PRIV_H__

/*
 * The values ops.init_task() sets for the test task and its child. They don't
 * carry the pid, which user space sees in its own PID namespace while p->pid
 * is in the initial one.
 */
#define INIT_MAGIC	0x5c7d1a175c7d1a17ULL
#define CHILD_MAGIC	0x5c7dc41d5c7dc41dULL

#endif /* __TASK_BPF_PRIV_H__ */
