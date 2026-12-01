// SPDX-License-Identifier: GPL-2.0-only
/*
 * Landing pads that the verifier generates.
 *
 * The kernel can cancel a BPF program: it ends the program before the program's own code returns. A
 * SITE is an insn at which that can happen:
 *   - a may_goto that the verifier adds, when the time of the program is up (BPF_SITE_GUARD)
 *   - the stack check at the start of a recursive function (BPF_SITE_RECURSION)
 * A LANDING PAD is code that the verifier generates for a site. It releases what the frame holds at
 * the site and leaves the frame. Here the loop gets a may_goto, which jumps to the pad when the
 * time is up, and the program ends without reading '*p'. '+' marks what the verifier adds:
 *
 *	bpf_rcu_read_lock();				   call bpf_rcu_read_lock
 *	do {						1: ...
 *		p = bpf_map_lookup_elem(&map, &key);	   call bpf_map_lookup_elem
 *	} while (!p);				   +	   may_goto pad
 *	v = *p;						   if r0 == 0 goto 1b
 *	bpf_rcu_read_unlock();				   ...
 *	return v;					   exit
 *						   + pad:  call bpf_rcu_read_unlock
 *						   +	   r0 = 0; exit
 *
 * The verifier does not verify a landing pad, and no insn stands for it in the main pass:
 *   1. In the main pass, a state that reaches a site is cancelled there. bpf_pad_visit() adds what
 *      its frame holds to the record of the site (struct bpf_pad_plan). unwind_frame() in
 *      verifier.c does to the state what the pad will do, and the state leaves its frame as at an
 *      exit insn.
 *   2. When a pass ends without an error, bpf_pads_settle() decides for each site whether one
 *      landing pad serves all states that reached it. If none does, that is an error of
 *      the pass, like an insn that the pass could not prove: a later pass that keeps more states
 *      apart may not have it, and if it stays, the program is rejected.
 *   3. After the main pass, bpf_insert_sites() in fixups.c emits the pads after the last insn of
 *      their function, with the insns that bpf_pad_insns() makes from the record.
 * A pad is a fixed list of calls, so it has to be right for every state at its site, also for a
 * state that was pruned or joined on the way and never got there. It is, because a record uses only
 * what the verifier compares before it lets one state stand for another: the numbers of sections,
 * the references, and the registers and stack slots that are live at the site.
 *
 * A pad releases what its own frame holds and nothing of the callers. For RCU and preempt sections
 * the record has a count. A frame that holds anything else is not cancelled.
 */
#include <linux/bpf.h>
#include <linux/bpf_verifier.h>
#include <linux/btf_ids.h>
#include <linux/filter.h>

#define verbose(env, fmt, args...) bpf_verifier_log_write(env, fmt, ##args)

/* The kfuncs that release a resource, indexed by enum bpf_pad_class */
BTF_ID_LIST(pad_kfuncs)
BTF_ID(func, bpf_rcu_read_unlock)
BTF_ID(func, bpf_preempt_enable)

/* The insn of a pad that releases one resource of @class */
static struct bpf_insn release_call(enum bpf_pad_class class)
{
	return BPF_CALL_KFUNC(0, pad_kfuncs[class]);
}

/*
 * A pad is going to call what @insn calls, if the program can call that. The passes that follow the
 * emission look for the descriptor of a kfunc, which the program gets here.
 * Returns the reason of a conflict.
 */
static int get_release(struct bpf_verifier_env *env, const struct bpf_insn *insn)
{
	u32 log_level = env->log.level;
	struct bpf_call_arg_meta meta;
	int err;

	env->log.level = 0;
	err = bpf_add_kfunc_call(env, insn->imm, insn->off);
	err = err ?: bpf_fetch_kfunc_arg_meta(env, insn->imm, insn->off, &meta);
	env->log.level = log_level;
	if (err == -ENOMEM)
		return err;
	return err ? BPF_CONFLICT_NO_RELEASE : 0;
}

struct bpf_pad_plan *bpf_pad_plan(const struct bpf_insn_aux_data *aux, enum bpf_site_kind kind)
{
	struct bpf_pad_plan *plan;

	for (plan = aux->pad_plans; plan; plan = plan->next)
		if (plan->kind == kind)
			return plan;
	return NULL;
}

/* Returns the record of the site, which is allocated empty if there is none, or NULL */
struct bpf_pad_plan *bpf_pad_plan_get(struct bpf_verifier_env *env, int insn_idx,
				      enum bpf_site_kind kind)
{
	struct bpf_insn_aux_data *aux = &env->insn_aux_data[insn_idx];
	struct bpf_pad_plan *plan = bpf_pad_plan(aux, kind);

	if (plan)
		return plan;
	plan = kzalloc_obj(*plan, BPF_VERIFIER_GFP);
	if (!plan)
		return NULL;
	plan->kind = kind;
	plan->next = aux->pad_plans;
	aux->pad_plans = plan;
	return plan;
}

static void free_plans(struct bpf_pad_plan *plan)
{
	struct bpf_pad_plan *next;

	for (; plan; plan = next) {
		next = plan->next;
		kfree(plan);
	}
}

void bpf_pad_plans_free(struct bpf_insn_aux_data *aux)
{
	free_plans(aux->pad_plans);
	aux->pad_plans = NULL;
}

/* A pass or a path-sensitive run begins */
void bpf_pads_new_round(struct bpf_verifier_env *env)
{
	int i;

	for (i = 0; i < env->prog->len; i++)
		bpf_pad_plans_free(&env->insn_aux_data[i]);
}

/*
 * The plans are what a pass found, like the fixups of the insns, and a pass that is kept can
 * become the result when a later one has an error. So the plans move with the snapshot of the
 * pass, see copy_snapshot(): to @plans, which has an entry per insn, if @save, else back from
 * there. What was at the destination is freed, and the source has no plans after that.
 */
void bpf_pads_move(struct bpf_verifier_env *env, struct bpf_pad_plan **plans, bool save)
{
	struct bpf_insn_aux_data *aux = env->insn_aux_data;
	int i;

	for (i = 0; i < env->prog->len; i++, aux++) {
		if (save) {
			free_plans(plans[i]);
			plans[i] = aux->pad_plans;
			aux->pad_plans = NULL;
		} else {
			free_plans(aux->pad_plans);
			aux->pad_plans = plans[i];
			plans[i] = NULL;
		}
	}
}

/* The snapshot that has @plans of @cnt insns is freed */
void bpf_pads_free_moved(struct bpf_pad_plan **plans, u32 cnt)
{
	u32 i;

	for (i = 0; i < cnt; i++)
		free_plans(plans[i]);
}

/* How many sections of @class the current frame of @st has entered and not left */
static u32 frame_sections(const struct bpf_verifier_state *st, enum bpf_pad_class class)
{
	const struct bpf_func_state *frame = st->frame[st->curframe];

	if (class == BPF_PAD_RCU)
		return st->active_rcu_locks - frame->entry_rcu_locks;
	return st->active_preempt_locks - frame->entry_preempt_locks;
}

/*
 * The current frame of @st is about to be cancelled at the site of @kind at @insn_idx. Add what it
 * holds to the record of the site, also if it holds nothing. Returns the record, whose 'conflict'
 * says why the pad cannot be generated, or an ERR_PTR().
 *
 * Sections: the pad leaves as many as the frame has entered. That is a number of calls in the
 * code of the pad, so it has to be the same on all visits.
 *
 * Returns the plan. It tells whether there is a conflict.
 */
struct bpf_pad_plan *bpf_pad_visit(struct bpf_verifier_env *env,
				   const struct bpf_verifier_state *st, int insn_idx,
				   enum bpf_site_kind kind)
{
	struct bpf_pad_plan *plan;
	u32 class, nr;

	plan = bpf_pad_plan_get(env, insn_idx, kind);
	if (!plan)
		return ERR_PTR(-ENOMEM);
	if (plan->conflict)
		return plan;
	for (class = 0; class < BPF_PAD_NR_SECTIONS; class++) {
		nr = frame_sections(st, class);
		if (nr > BPF_PAD_MAX_SECTIONS)
			plan->conflict = BPF_CONFLICT_TOO_MUCH;
		else if (plan->visited && plan->sections[class] != nr)
			plan->conflict = BPF_CONFLICT_SECTIONS_DIFFER;
		plan->sections[class] = nr;
	}
	plan->visited = true;
	return plan;
}

/*
 * The insns of the landing pad of @plan, a site in @subprog, but for the last one, which leaves the
 * frame. Returns their number, less than BPF_PAD_MAX_INSNS.
 */
int bpf_pad_insns(struct bpf_verifier_env *env, const struct bpf_pad_plan *plan, int subprog,
		  struct bpf_insn *buf)
{
	int class, i, n = 0;

	for (class = 0; class < BPF_PAD_NR_SECTIONS; class++)
		for (i = 0; i < plan->sections[class]; i++)
			buf[n++] = release_call(class);
	buf[n++] = BPF_MOV64_IMM(BPF_REG_0, bpf_cancelled_retval(env, subprog));
	if (bpf_ret_reg_pair(env, subprog))
		buf[n++] = BPF_MOV64_IMM(BPF_REG_2, 0);
	return n;
}

/* All states have reached the site of @plan. Returns 0 or why its pad cannot be generated. */
static int settle_plan(struct bpf_verifier_env *env, struct bpf_pad_plan *plan)
{
	struct bpf_insn release;
	int class, err = plan->conflict;

	for (class = 0; !err && class < BPF_PAD_NR_SECTIONS; class++) {
		release = release_call(class);
		if (plan->sections[class])
			err = get_release(env, &release);
	}
	return err;
}

/* Print what the pad of the site at insn @i releases, or why it cannot be generated */
static void print_plan(struct bpf_verifier_env *env, int i, const struct bpf_pad_plan *plan)
{
	static const char * const kind[] = {
		[BPF_SITE_GUARD]		= "may_goto",
		[BPF_SITE_RECURSION]		= "recursion check",
	};
	static const char * const why[] = {
		[BPF_CONFLICT_SECTIONS_DIFFER]	= "the number of sections differs",
		[BPF_CONFLICT_TOO_MUCH]		= "too much is held",
		[BPF_CONFLICT_NO_RELEASE]	= "the program can call nothing that releases a resource",
	};

	verbose(env, "landing pad of %s at %d: ", kind[plan->kind], i);
	if (plan->conflict)
		verbose(env, "conflict: %s\n", why[plan->conflict]);
	else
		verbose(env, "rcu=%d preempt=%d\n", plan->sections[BPF_PAD_RCU],
			plan->sections[BPF_PAD_PREEMPT]);
}

/* Log what the pad of the site of @plan at @insn_idx releases, or why it cannot be generated */
void bpf_pad_log(struct bpf_verifier_env *env, int insn_idx, const struct bpf_pad_plan *plan)
{
	print_plan(env, insn_idx, plan);
}

/*
 * A pass that counts is over: all states have visited the plans. A state whose visit made a
 * conflict was unproven at the site, see unwind_frame(). A conflict that shows only now is an
 * error of the pass as well, and its site is an unproven insn for the next one, see
 * bpf_find_unproven_after_pass().
 */
int bpf_pads_settle(struct bpf_verifier_env *env)
{
	struct bpf_pad_plan *plan;
	int i, err;

	for (i = 0; i < env->prog->len; i++) {
		if (env->insn_aux_data[i].pad_plans && bpf_must_abort())
			return -EINTR;
		for (plan = env->insn_aux_data[i].pad_plans; plan; plan = plan->next) {
			err = settle_plan(env, plan);
			if (err < 0)
				return err;
			plan->conflict = err;
			if (plan->conflict) {
				print_plan(env, i, plan);
				return -EINVAL;
			}
		}
	}
	return 0;
}

/* A site at the insn has no landing pad that serves all states, see bpf_pads_settle() */
bool bpf_pads_conflict(const struct bpf_insn_aux_data *aux)
{
	const struct bpf_pad_plan *plan;

	for (plan = aux->pad_plans; plan; plan = plan->next)
		if (plan->conflict)
			return true;
	return false;
}

/* The plans of the program */
void bpf_pads_log(struct bpf_verifier_env *env)
{
	const struct bpf_pad_plan *plan;
	int i;

	if (!(env->log.level & BPF_LOG_LEVEL2))
		return;
	for (i = 0; i < env->prog->len; i++)
		for (plan = env->insn_aux_data[i].pad_plans; plan; plan = plan->next)
			print_plan(env, i, plan);
}
