// SPDX-License-Identifier: GPL-2.0-only
/*
 * Landing pads that the verifier generates.
 *
 * The kernel can cancel a BPF program: it ends the program before the program's own code returns. A
 * SITE is an insn at which that can happen:
 *   - a may_goto that the verifier adds, when the time of the program is up (BPF_SITE_GUARD)
 *   - the stack check at the start of a recursive function (BPF_SITE_RECURSION)
 *   - a call whose callee was cancelled (BPF_SITE_CALL)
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
 *      verifier.c does to the state what the pad will do, and the state continues in the caller,
 *      whose call is a site in turn.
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
 * the record has a count. Every other resource is one release of the record (struct bpf_pad_ent): a
 * call, and for each argument a LOCATION (struct bpf_pad_place). A location is a register or a
 * stack slot of the program that holds the pointer at the site, plus a constant offset. For a frame
 * that holds a lock at R6 the pad is 'r1 = r6; call bpf_spin_unlock; r0 = 0; exit'. A pointer into
 * a map value is a location for the lock in that value, and R10 is one for an object in the stack
 * of the frame. A location has to be live at the site, because later passes reuse dead registers
 * and remove dead stores, see find_cands().
 *
 * All states at a site have to share a location for each release, and the pad has to know whether
 * the resource is held. Only the program counter tells the pad, so all states have to hold it.
 *
 * The frames of a program are cancelled one at a time. The pad of a function that the program calls
 * ends in unwind_exit. That returns to the unwind_goto after the call, which leads to the pad of
 * the caller. The verifier adds the unwind_goto, which is an exception table entry and no code:
 *
 *       wait:                                   main:
 *         1: ...                                        call bpf_rcu_read_lock
 *    +       may_goto pad ------.                       call wait
 *            if r0 == 0 goto 1b |          .---> +      unwind_goto pad -----------.
 *            ...                |          |            ...                        |
 *            exit               |          |            exit                       |
 *    + pad:  r0 = 0 <-----------'          |     + pad: call bpf_rcu_read_unlock <-'
 *    +       unwind_exit ------------------'     +      r0 = 0; exit
 *
 * The frame that the kernel called leaves with exit, and the program returns the value of the
 * cancellation: bpf_cancelled_retval(), which goes by the program type.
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
BTF_ID(func, bpf_local_irq_restore)
BTF_ID(func, bpf_res_spin_unlock)
BTF_ID(func, bpf_res_spin_unlock_irqrestore)

static struct bpf_insn helper_call(enum bpf_func_id func_id)
{
	return BPF_RAW_INSN(BPF_JMP | BPF_CALL, 0, 0, 0, func_id);
}

/* The insn of a pad that releases one resource of @class */
static struct bpf_insn release_call(enum bpf_pad_class class)
{
	if (class == BPF_PAD_SPIN_LOCK)
		return helper_call(BPF_FUNC_spin_unlock);
	return BPF_CALL_KFUNC(0, pad_kfuncs[class]);
}

/*
 * Check that the program may call what @insn calls, and add the kfunc descriptor that the passes
 * after the emission look up. Returns 0, BPF_CONFLICT_NO_RELEASE or -ENOMEM.
 */
static int get_release(struct bpf_verifier_env *env, const struct bpf_insn *insn)
{
	const struct bpf_func_proto *fn;
	u32 log_level = env->log.level;
	struct bpf_call_arg_meta meta;
	int err;

	if (bpf_helper_call(insn))
		return bpf_get_helper_proto(env, insn->imm, &fn) ? BPF_CONFLICT_NO_RELEASE : 0;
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

/* @callee came back to the call of @plan: it takes its place in the list */
static int plan_add_callee(struct bpf_verifier_env *env, struct bpf_pad_plan *plan, u32 callee)
{
	u32 n = plan->nr_callees, mid, lo = 0, hi = n, *list;

	while (lo < hi) {
		mid = (lo + hi) / 2;
		if (plan->callee[mid] < callee)
			lo = mid + 1;
		else
			hi = mid;
	}
	if (lo < n && plan->callee[lo] == callee)
		return 0;
	/* the list has room for the next power of two */
	if (!(n & (n - 1))) {
		list = krealloc_array(plan->callee, n ? 2 * n : 1, sizeof(*list), BPF_VERIFIER_GFP);
		if (!list)
			return -ENOMEM;
		plan->callee = list;
	}
	/* callx can have many callees, and each new one moves those above it */
	bpf_add_cost(env, (n - lo) * sizeof(*list) / 64, BPF_COST_SCAN);
	memmove(&plan->callee[lo + 1], &plan->callee[lo], (n - lo) * sizeof(*list));
	plan->callee[lo] = callee;
	plan->nr_callees++;
	return 0;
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

/* @callee was left with unwind_exit and comes back to the call at @call_idx, which is a site */
int bpf_pad_note_callee(struct bpf_verifier_env *env, int call_idx, int callee)
{
	struct bpf_pad_plan *plan = bpf_pad_plan_get(env, call_idx, BPF_SITE_CALL);

	if (!plan)
		return -ENOMEM;
	return plan_add_callee(env, plan, callee);
}

static void free_plans(struct bpf_pad_plan *plan)
{
	struct bpf_pad_plan *next;

	for (; plan; plan = next) {
		next = plan->next;
		kfree(plan->ents);
		kfree(plan->callee);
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

	env->pads_late = false;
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

static int ref_class(const struct bpf_reference_state *ref)
{
	switch (ref->type) {
	case REF_TYPE_IRQ:
		return BPF_PAD_IRQ;
	case REF_TYPE_LOCK:
		return BPF_PAD_SPIN_LOCK;
	case REF_TYPE_RES_LOCK:
		return BPF_PAD_RES_LOCK;
	case REF_TYPE_RES_LOCK_IRQ:
		return BPF_PAD_RES_LOCK_IRQ;
	default:
		return -ENOENT;
	}
}

/* Returns the offset of the lock of @class in the type that @rec describes, or -ENOENT */
static int lock_off(const struct btf_record *rec, enum bpf_pad_class class)
{
	if (class == BPF_PAD_SPIN_LOCK)
		return btf_record_has_field(rec, BPF_SPIN_LOCK) ? rec->spin_lock_off : -ENOENT;
	return btf_record_has_field(rec, BPF_RES_SPIN_LOCK) ? rec->res_spin_lock_off : -ENOENT;
}

/*
 * Add (@loc, @at) to @cand if @reg, which is there, points at a constant offset into the map value
 * or the object that the lock @ref is in, as process_spin_lock() asks of an unlock.
 */
static void add_lock_cand(struct bpf_pad_place *cand, int *nr, const struct bpf_reg_state *reg,
			  const struct bpf_reference_state *ref, enum bpf_place_loc loc, int at)
{
	const struct btf_struct_meta *meta;
	const struct btf_record *rec;
	s64 delta;
	int off;

	if (*nr == BPF_PAD_MAX_CANDS || reg->id != ref->id || !tnum_is_const(reg->var_off))
		return;
	if (reg->type == PTR_TO_MAP_VALUE && reg->map_ptr == ref->ptr) {
		rec = reg->map_ptr->record;
	} else if (reg->type == (PTR_TO_BTF_ID | MEM_ALLOC) && reg->btf == ref->ptr) {
		meta = btf_find_struct_meta(reg->btf, reg->btf_id);
		rec = meta ? meta->record : NULL;
	} else {
		return;
	}
	off = lock_off(rec, ref_class(ref));
	delta = (s64)reg->var_off.value - off;
	if (off < 0 || delta < -S32_MAX || delta > S32_MAX)
		return;
	cand[(*nr)++] = (struct bpf_pad_place){ .loc = loc, .at = at, .delta = delta };
}

/* Add (@loc, @at) to @cand if @reg points to the stack of the frame of @obj at a constant offset */
static void add_obj_cand(struct bpf_pad_place *cand, int *nr, const struct bpf_reg_state *reg,
			 const struct bpf_reg_state *obj, enum bpf_place_loc loc, int at)
{
	s64 delta = reg->var_off.value - obj->var_off.value;

	if (*nr == BPF_PAD_MAX_CANDS || reg->type != PTR_TO_STACK || reg->frameno != obj->frameno ||
	    !tnum_is_const(reg->var_off) || delta < -S32_MAX || delta > S32_MAX)
		return;
	cand[(*nr)++] = (struct bpf_pad_place){ .loc = loc, .at = at, .delta = delta };
}

static void add_cand(struct bpf_pad_place *cand, int *nr, const struct bpf_reg_state *reg,
		     const struct bpf_reference_state *ref, const struct bpf_reg_state *obj,
		     enum bpf_place_loc loc, int at)
{
	if (obj)
		add_obj_cand(cand, nr, reg, obj, loc, at);
	else
		add_lock_cand(cand, nr, reg, ref, loc, at);
}

/*
 * The places of the current frame of @st that have the address of the lock @ref at @insn_idx: R6-R9
 * and stack slots. If @ref is an object in the stack of a caller @obj is its address.
 * A register or a stack slot that is not live there is no place: the passes that follow use
 * such a register, remove the store to such a slot, and states that differ in it are the same to
 * the main pass. Nor is a slot of the spills around bpf_fastcall calls: they are removed unless the
 * main pass sees another access to the slot, and it does not see the pad.
 */
static int find_cands(struct bpf_verifier_env *env, const struct bpf_verifier_state *st,
		      int insn_idx, const struct bpf_reference_state *ref,
		      const struct bpf_reg_state *obj, struct bpf_pad_place *cand)
{
	const struct bpf_insn_aux_data *aux = &env->insn_aux_data[insn_idx];
	const struct bpf_func_state *frame = st->frame[st->curframe];
	int fastcall_off = env->subprog_info[frame->subprogno].fastcall_stack_off;
	const struct bpf_stack_state *slot;
	int i, off, nr = 0;

	for (i = BPF_REG_6; i < BPF_REG_FP; i++)
		if (aux->live_regs_before & BIT(i))
			add_cand(cand, &nr, &frame->regs[i], ref, obj, BPF_PLACE_REG, i);
	for (i = 0; i < bpf_stack_nr_slots(frame); i++) {
		slot = bpf_stack_slot(frame, i);
		off = -(i + 1) * BPF_REG_SIZE;
		if (test_bit(i, aux->live_stack_before) && bpf_spill_size(slot) == BPF_REG_SIZE &&
		    off >= fastcall_off)
			add_cand(cand, &nr, &slot->spilled_ptr, ref, obj, BPF_PLACE_SPILL, off);
	}
	return nr;
}

/* The candidates for the address of the lock @ref: a constant address, then find_cands() */
static int find_lock_cands(struct bpf_verifier_env *env, const struct bpf_verifier_state *st,
			   int insn_idx, const struct bpf_reference_state *ref,
			   struct bpf_pad_place *cand)
{
	const struct bpf_map *map;
	int i, off, nr = 0;
	u64 addr;

	/* a lock in a global variable has no id: the only value of an array, a constant address */
	for (i = 0; !ref->id && i < env->used_map_cnt; i++) {
		map = env->used_maps[i];
		off = lock_off(map->record, ref_class(ref));
		if (map != ref->ptr || map->map_type != BPF_MAP_TYPE_ARRAY || off < 0 ||
		    map->ops->map_direct_value_addr(map, &addr, off))
			continue;
		cand[nr++] = (struct bpf_pad_place){ .loc = BPF_PLACE_MAP_VALUE, .at = i,
						     .delta = -off };
	}
	return ref->id ? find_cands(env, st, insn_idx, ref, NULL, cand) : nr;
}

/* Is slot @spi of @frame the irq flags @ref? */
static bool slot_is_obj(const struct bpf_func_state *frame, int spi,
			const struct bpf_reference_state *ref)
{
	const struct bpf_reg_state *reg = &bpf_stack_slot(frame, spi)->spilled_ptr;

	switch (bpf_stack_slot(frame, spi)->slot_type[BPF_REG_SIZE - 1]) {
	case STACK_IRQ_FLAG:
		return reg->id == ref->id;
	}
	return false;
}

/*
 * If @ref is an object in the stack: the places that have its address at @insn_idx. R10 if the
 * current frame of @st has the object. If a caller has it, what find_cands() finds: the function
 * got a pointer and made the object there, like the constructor of a guard.
 * *@obj: the first slot of the object.
 */
static int find_obj_cands(struct bpf_verifier_env *env, const struct bpf_verifier_state *st,
			  int insn_idx, const struct bpf_reference_state *ref,
			  struct bpf_pad_place *cand, const struct bpf_stack_state **obj)
{
	const struct bpf_func_state *frame;
	struct bpf_reg_state addr;
	int f, i, nr = 0;

	for (f = st->curframe; f >= 0 && !nr; f--) {
		frame = st->frame[f];
		for (i = 0; i < bpf_stack_nr_slots(frame) && nr < BPF_PAD_MAX_CANDS; i++) {
			if (!slot_is_obj(frame, i, ref))
				continue;
			*obj = nr ? *obj : bpf_stack_slot(frame, i);
			if (f == st->curframe) {
				cand[nr++] = (struct bpf_pad_place){ .loc = BPF_PLACE_REG,
								     .at = BPF_REG_FP,
								     .delta = (i + 1) * BPF_REG_SIZE };
				continue;
			}
			addr = frame->regs[BPF_REG_FP];
			addr.var_off = tnum_const(-(i + 1) * BPF_REG_SIZE);
			return find_cands(env, st, insn_idx, ref, &addr, cand);
		}
	}
	return nr;
}

/* Copy the candidates for argument @arg that @ent and @new share to @cand. Returns their number. */
static int common_cands(const struct bpf_pad_ent *ent, const struct bpf_pad_ent *new, int arg,
			struct bpf_pad_place *cand)
{
	const struct bpf_pad_place *old = ent->cand[arg], *place = new->cand[arg];
	int i, j, n = 0;

	for (i = 0; i < ent->nr_cands[arg]; i++) {
		for (j = 0; j < new->nr_cands[arg]; j++) {
			if (old[i].loc != place[j].loc || old[i].at != place[j].at ||
			    old[i].delta != place[j].delta)
				continue;
			cand[n++] = old[i];
			break;
		}
	}
	return n;
}

/*
 * Fill @ent with the release of @ref, one of refs[] of @st, for a pad at @insn_idx: the call that
 * releases it, and the candidate locations of its arguments in the current frame. Returns 0, the
 * enum bpf_pad_conflict that says why the pad cannot be generated, or a negative errno.
 */
static int ref_ent(struct bpf_verifier_env *env, struct bpf_pad_ent *ent,
		   const struct bpf_verifier_state *st, int insn_idx,
		   const struct bpf_reference_state *ref)
{
	const struct bpf_stack_state *obj = NULL;
	int class = ref_class(ref);

	if (verifier_bug_if(class < 0, env, "no landing pad releases reference type %d", ref->type))
		return -EFAULT;
	memset(ent, 0, sizeof(*ent));
	ent->origin = ref->origin;
	ent->class = class;
	ent->release = release_call(class);
	if (class == BPF_PAD_IRQ)
		ent->nr_cands[0] = find_obj_cands(env, st, insn_idx, ref, ent->cand[0], &obj);
	else
		ent->nr_cands[0] = find_lock_cands(env, st, insn_idx, ref, ent->cand[0]);
	if (class == BPF_PAD_RES_LOCK_IRQ) {
		/* the same insn saved irq flags, the next of refs[]: the second argument */
		if (verifier_bug_if(ref + 1 == st->refs + st->acquired_refs ||
				    ref[1].type != REF_TYPE_IRQ || ref[1].insn_idx != ref->insn_idx,
				    env, "no irq flags after the lock of insn %d", ref->insn_idx))
			return -EFAULT;
		ent->nr_cands[1] = find_obj_cands(env, st, insn_idx, ref + 1, ent->cand[1], &obj);
		if (!ent->nr_cands[1])
			return BPF_CONFLICT_NO_PLACE;
	}
	return ent->nr_cands[0] ? 0 : BPF_CONFLICT_NO_PLACE;
}

/* Returns the release of @plan that refs[@ref] of the current state was matched with, or NULL */
static struct bpf_pad_ent *held_ent(const struct bpf_pad_plan *plan, int ref)
{
	int i;

	for (i = 0; i < plan->nr_ents; i++)
		if (plan->ents[i].ref == ref)
			return &plan->ents[i];
	return NULL;
}

/*
 * Returns a release of @plan that can stand for @new too, or NULL: no other reference of the
 * current state is matched with it, the same call releases both, and they share a candidate for
 * each argument. With @origin the same insn brought both to the frame.
 */
static struct bpf_pad_ent *match_ent(const struct bpf_pad_plan *plan, const struct bpf_pad_ent *new,
				     bool origin)
{
	struct bpf_pad_place cand[BPF_PAD_MAX_CANDS];
	struct bpf_pad_ent *ent;
	int i, arg;

	for (i = 0; i < plan->nr_ents; i++) {
		ent = &plan->ents[i];
		if (ent->ref >= 0 || (origin && ent->origin != new->origin) ||
		    memcmp(&ent->release, &new->release, sizeof(ent->release)))
			continue;
		for (arg = 0; arg < BPF_PAD_MAX_ARGS; arg++)
			if (new->nr_cands[arg] && !common_cands(ent, new, arg, cand))
				break;
		if (arg == BPF_PAD_MAX_ARGS)
			return ent;
	}
	return NULL;
}

/* @new is one more entry of @plan. Returns it, or NULL if there is no memory. */
static struct bpf_pad_ent *add_ent(struct bpf_pad_plan *plan, const struct bpf_pad_ent *new)
{
	if (!plan->ents)
		plan->ents = kzalloc_objs(*plan->ents, BPF_PAD_MAX_ENTS, BPF_VERIFIER_GFP);
	if (!plan->ents)
		return NULL;
	plan->ents[plan->nr_ents] = *new;
	return &plan->ents[plan->nr_ents++];
}

/*
 * The resources with a handle that the current frame of @st acquired: refs[] from
 * entry_refs on, oldest first. Which entry is one of them? What a pad does with an entry is a call
 * with what it finds at a place, so that is what an entry is, like a variable with a destructor. It
 * does not matter which insn acquired what is there. Where that leaves a choice the origin decides.
 * Every visit has to hold every entry.
 * Locks and irq flags have to be in refs[] in the order of the plan.
 * Returns the reason of a conflict.
 */
static int visit_refs(struct bpf_verifier_env *env, struct bpf_pad_plan *plan,
		      const struct bpf_verifier_state *st, int insn_idx)
{
	const struct bpf_reference_state *ref;
	struct bpf_pad_ent new, *ent;
	int i, arg, pass, pos, err;

	/* the pad of a call runs after it: its locations are what is live at the next insn */
	insn_idx += plan->kind == BPF_SITE_CALL;
	for (i = 0; i < plan->nr_ents; i++)
		plan->ents[i].ref = -1;
	for (pass = 0; pass < 2; pass++) {
		for (i = st->frame[st->curframe]->entry_refs; i < st->acquired_refs; i++) {
			ref = &st->refs[i];
			/* irq flags that a lock saved are an argument of its release */
			if (i && ref[-1].type == REF_TYPE_RES_LOCK_IRQ)
				continue;
			if (held_ent(plan, i))
				continue;
			err = ref_ent(env, &new, st, insn_idx, ref);
			if (err)
				return err;
			ent = match_ent(plan, &new, !pass);
			if (!ent && !pass)
				continue;
			if (!ent && plan->visited)
				return BPF_CONFLICT_NOT_ALWAYS_HELD;
			if (!ent && plan->nr_ents == BPF_PAD_MAX_ENTS)
				return BPF_CONFLICT_TOO_MUCH;
			ent = ent ?: add_ent(plan, &new);
			if (!ent)
				return -ENOMEM;
			ent->ref = i;
			for (arg = 0; arg < BPF_PAD_MAX_ARGS; arg++)
				ent->nr_cands[arg] = common_cands(ent, &new, arg, ent->cand[arg]);
		}
	}
	for (i = st->frame[st->curframe]->entry_refs, pos = 0; i < st->acquired_refs; i++) {
		ent = held_ent(plan, i);
		if (!ent)
			continue;
		if (ent - plan->ents < pos)
			return BPF_CONFLICT_ORDER_DIFFERS;
		pos = ent - plan->ents;
	}
	for (i = 0; i < plan->nr_ents; i++)
		if (plan->ents[i].ref < 0)
			return BPF_CONFLICT_NOT_ALWAYS_HELD;
	return 0;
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
	int err;

	plan = bpf_pad_plan_get(env, insn_idx, kind);
	if (!plan)
		return ERR_PTR(-ENOMEM);
	if (plan->conflict)
		return plan;
	err = visit_refs(env, plan, st, insn_idx);
	if (err < 0)
		return ERR_PTR(err);
	plan->conflict = err;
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
 * R@reg = the handle that is at @place. Returns the number of insns.
 */
static int load_handle(struct bpf_verifier_env *env, struct bpf_insn *buf,
		       struct bpf_insn_aux_data *aux, int reg, const struct bpf_pad_place *place)
{
	const struct bpf_map *map;
	u64 addr = 0;
	int n = 0;

	switch (place->loc) {
	case BPF_PLACE_REG:
		buf[n++] = BPF_MOV64_REG(reg, place->at);
		break;
	case BPF_PLACE_SPILL:
		buf[n++] = BPF_LDX_MEM(BPF_DW, reg, BPF_REG_FP, place->at);
		break;
	case BPF_PLACE_MAP_VALUE:
		/* what check_and_resolve_insns() makes of such an insn */
		map = env->used_maps[place->at];
		map->ops->map_direct_value_addr(map, &addr, -place->delta);
		addr -= place->delta;
		aux[n].map_index = place->at;
		aux[n].map_off = -place->delta;
		buf[n++] = BPF_RAW_INSN(BPF_LD | BPF_DW | BPF_IMM, reg, BPF_PSEUDO_MAP_VALUE, 0,
					(u32)addr);
		buf[n++] = BPF_RAW_INSN(0, 0, 0, 0, addr >> 32);
		return n;
	}
	if (place->delta)
		buf[n++] = BPF_ALU64_IMM(BPF_ADD, reg, -place->delta);
	return n;
}

/* The insns that release the entries of @plan, the youngest first */
static int release_ents(struct bpf_verifier_env *env, const struct bpf_pad_plan *plan,
			struct bpf_insn *buf, struct bpf_insn_aux_data *aux)
{
	const struct bpf_pad_ent *ent;
	int i, arg, n = 0;

	for (i = plan->nr_ents - 1; i >= 0; i--) {
		ent = &plan->ents[i];
		for (arg = 0; arg < BPF_PAD_MAX_ARGS && ent->nr_cands[arg]; arg++)
			n += load_handle(env, &buf[n], &aux[n], BPF_REG_1 + arg, &ent->cand[arg][0]);
		buf[n++] = ent->release;
	}
	return n;
}

/*
 * Emit the insns of the pad of @plan, a site in @subprog, except the last one, which leaves the
 * frame. The main pass does not see these insns, so the aux data that later passes look up for them
 * goes to @aux, one element per insn. Returns the number of insns, at most BPF_PAD_MAX_INSNS.
 */
int bpf_pad_insns(struct bpf_verifier_env *env, const struct bpf_pad_plan *plan, int subprog,
		  struct bpf_insn *buf, struct bpf_insn_aux_data *aux)
{
	int class, i, n;

	n = release_ents(env, plan, buf, aux);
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
	int i, class, err = plan->conflict;

	for (i = 0; !err && i < plan->nr_ents; i++)
		err = get_release(env, &plan->ents[i].release);
	for (class = 0; !err && class < BPF_PAD_NR_SECTIONS; class++) {
		release = release_call(class);
		if (plan->sections[class])
			err = get_release(env, &release);
	}
	return err;
}

/* 'spin_lock@5(r6-8)': what insn 5 brought to the frame, the arguments of its release */
static void print_ent(struct bpf_verifier_env *env, const struct bpf_pad_ent *ent)
{
	static const char * const class[] = {
		[BPF_PAD_IRQ]			= "irq",
		[BPF_PAD_RES_LOCK]		= "res_lock",
		[BPF_PAD_RES_LOCK_IRQ]		= "res_lock_irq",
		[BPF_PAD_SPIN_LOCK]		= "spin_lock",
	};
	const struct bpf_pad_place *place;
	int arg;

	verbose(env, "%s@%d(", class[ent->class], ent->origin);
	for (arg = 0; arg < BPF_PAD_MAX_ARGS && ent->nr_cands[arg]; arg++) {
		place = &ent->cand[arg][0];
		verbose(env, "%s", arg ? ", " : "");
		if (place->loc == BPF_PLACE_SPILL)
			verbose(env, "*fp%d", place->at);
		else if (place->loc == BPF_PLACE_MAP_VALUE)
			verbose(env, "map#%d", place->at);
		else if (place->at == BPF_REG_FP)
			verbose(env, "fp");
		else
			verbose(env, "r%d", place->at);
		if (place->delta)
			verbose(env, "%+d", -place->delta);
	}
	verbose(env, ") ");
}

/* Print what the pad of the site at insn @i releases, or why it cannot be generated */
static void print_plan(struct bpf_verifier_env *env, int i, const struct bpf_pad_plan *plan)
{
	static const char * const kind[] = {
		[BPF_SITE_GUARD]		= "may_goto",
		[BPF_SITE_RECURSION]		= "recursion check",
		[BPF_SITE_CALL]			= "call",
	};
	static const char * const why[] = {
		[BPF_CONFLICT_SECTIONS_DIFFER]	= "the number of sections differs",
		[BPF_CONFLICT_TOO_MUCH]		= "too much is held",
		[BPF_CONFLICT_NO_RELEASE]	= "the program can call nothing that releases a resource",
		[BPF_CONFLICT_NOT_ALWAYS_HELD]	= "a resource is held on some paths only",
		[BPF_CONFLICT_NO_PLACE]		= "no place has the handle on all paths",
		[BPF_CONFLICT_ORDER_DIFFERS]	= "the order of the releases differs",
		[BPF_CONFLICT_CANNOT_UNWIND]	= "the frame cannot unwind",
	};
	int j;

	verbose(env, "landing pad of %s at %d: ", kind[plan->kind], i);
	for (j = plan->nr_ents - 1; !plan->conflict && j >= 0; j--)
		print_ent(env, &plan->ents[j]);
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
