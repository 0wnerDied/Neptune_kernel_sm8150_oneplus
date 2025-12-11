// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2025 Google LLC
 * Author: Vincent Donnefort <vdonnefort@google.com>
 */

#include <linux/cpumask.h>
#include <linux/glob.h>
#include <linux/trace_remote.h>
#include <linux/tracefs.h>
#include <linux/simple_ring_buffer.h>
#include <linux/rcupdate.h>
#include <linux/slab.h>

#include <asm/arch_timer.h>
#include <asm/kvm_host.h>
#include <asm/kvm_hyptrace.h>
#include <asm/kvm_mmu.h>
#include <asm/kvm_pkvm.h>
#include <asm/kvm_pkvm_module.h>
#include <asm/setup.h>
#include <asm/text-patching.h>

#include "hyp_trace.h"

/* Same 10min used by clocksource when width is more than 32-bits */
#define CLOCK_MAX_CONVERSION_S	600
/*
 * Time to give for the clock init. Long enough to get a good mult/shift
 * estimation. Short enough to not delay the tracing start too much.
 */
#define CLOCK_INIT_MS		100
/*
 * Time between clock checks. Must be small enough to catch clock deviation when
 * it is still tiny.
 */
#define CLOCK_UPDATE_MS		500

static struct hyp_trace_clock {
	u64			cycles;
	u64			cyc_overflow64;
	u64			boot;
	u32			mult;
	u32			shift;
	struct delayed_work	work;
	struct completion	ready;
} hyp_clock;

static void __hyp_clock_work(struct work_struct *work)
{
	struct delayed_work *dwork = to_delayed_work(work);
	struct hyp_trace_clock *hyp_clock;
	struct system_time_snapshot snap;
	u64 rate, delta_cycles;
	u64 boot, delta_boot;

	hyp_clock = container_of(dwork, struct hyp_trace_clock, work);

	ktime_get_snapshot_id(CLOCK_BOOTTIME, &snap);
	boot = ktime_to_ns(snap.systime);

	delta_boot = boot - hyp_clock->boot;
	delta_cycles = snap.cycles - hyp_clock->cycles;

	/* Compare hyp clock with the kernel boot clock */
	if (hyp_clock->mult) {
		u64 err, cur = delta_cycles;

		WARN_ON_ONCE(cur >= hyp_clock->cyc_overflow64);
		cur = mul_u64_u32_shr(cur, hyp_clock->mult, hyp_clock->shift);
		cur += hyp_clock->boot;

		err = abs_diff(cur, boot);
		/* No deviation, only update epoch if necessary */
		if (!err) {
			if (delta_cycles >= (hyp_clock->cyc_overflow64 >> 1))
				goto fast_forward;

			goto resched;
		}

		/* Warn if the error is above tracing precision (1us) */
		if (err > NSEC_PER_USEC)
			pr_warn_ratelimited("hyp trace clock off by %lluus\n",
					    err / NSEC_PER_USEC);
	}

	rate = mul_u64_u64_div_u64(delta_cycles, NSEC_PER_SEC, delta_boot);

	clocks_calc_mult_shift(&hyp_clock->mult, &hyp_clock->shift,
			       rate, NSEC_PER_SEC, CLOCK_MAX_CONVERSION_S);

	/* Add a comfortable 50% margin */
	hyp_clock->cyc_overflow64 = (U64_MAX / hyp_clock->mult) >> 1;

fast_forward:
	hyp_clock->cycles = snap.cycles;
	hyp_clock->boot = boot;
	kvm_call_hyp_nvhe(__tracing_update_clock, hyp_clock->mult,
			  hyp_clock->shift, hyp_clock->boot, hyp_clock->cycles);
	complete(&hyp_clock->ready);

resched:
	schedule_delayed_work(&hyp_clock->work,
			      msecs_to_jiffies(CLOCK_UPDATE_MS));
}

static void hyp_trace_clock_enable(struct hyp_trace_clock *hyp_clock, bool enable)
{
	struct system_time_snapshot snap;

	if (!enable) {
		cancel_delayed_work_sync(&hyp_clock->work);
		return;
	}

	ktime_get_snapshot_id(CLOCK_BOOTTIME, &snap);

	hyp_clock->boot = ktime_to_ns(snap.systime);
	hyp_clock->cycles = snap.cycles;
	hyp_clock->mult = 0;

	init_completion(&hyp_clock->ready);
	INIT_DELAYED_WORK(&hyp_clock->work, __hyp_clock_work);
	schedule_delayed_work(&hyp_clock->work, msecs_to_jiffies(CLOCK_INIT_MS));
	wait_for_completion(&hyp_clock->ready);
}

/* Access to this struct within the trace_remote_callbacks are protected by the trace_remote lock */
static struct hyp_trace_buffer {
	struct hyp_trace_desc	*desc;
	size_t			desc_size;
} trace_buffer;

static int __map_hyp(void *start, size_t size)
{
	if (is_protected_kvm_enabled())
		return 0;

	return create_hyp_mappings(start, start + size, PAGE_HYP);
}

static int __share_page(unsigned long va)
{
	return kvm_share_hyp((void *)va, (void *)va + 1);
}

static void __unshare_page(unsigned long va)
{
	kvm_unshare_hyp((void *)va, (void *)va + 1);
}

static int hyp_trace_buffer_alloc_bpages_backing(struct hyp_trace_buffer *trace_buffer, size_t size)
{
	unsigned long nr_bpages;
	size_t backing_size;
	void *start;
	int ret;

	if (is_protected_kvm_enabled()) {
		trace_buffer->desc->bpages_backing_start = 0;
		trace_buffer->desc->bpages_backing_size = 0;
		return 0;
	}

	nr_bpages = __calc_nr_pages_ring_buffer_desc(size);
	backing_size = PAGE_ALIGN(sizeof(struct simple_buffer_page) * nr_bpages *
				  num_possible_cpus());

	start = alloc_pages_exact(backing_size, GFP_KERNEL_ACCOUNT);
	if (!start)
		return -ENOMEM;

	ret = __map_hyp(start, backing_size);
	if (ret) {
		free_pages_exact(start, backing_size);
		return ret;
	}

	trace_buffer->desc->bpages_backing_start = (unsigned long)start;
	trace_buffer->desc->bpages_backing_size = backing_size;

	return ret;
}

static void hyp_trace_buffer_free_bpages_backing(struct hyp_trace_buffer *trace_buffer)
{
	if (!trace_buffer->desc->bpages_backing_start)
		return;

	free_pages_exact((void *)trace_buffer->desc->bpages_backing_start,
			 trace_buffer->desc->bpages_backing_size);
}

static void hyp_trace_buffer_unshare_hyp(struct hyp_trace_buffer *trace_buffer, int last_cpu)
{
	struct ring_buffer_desc *rb_desc;
	int cpu, p;

	for_each_ring_buffer_desc(rb_desc, cpu, &trace_buffer->desc->trace_buffer_desc) {
		if (cpu > last_cpu)
			break;

		__unshare_page(rb_desc->meta_va);
		for (p = 0; p < rb_desc->nr_page_va; p++)
			__unshare_page(rb_desc->page_va[p]);
	}
}

static int hyp_trace_buffer_share_hyp(struct hyp_trace_buffer *trace_buffer)
{
	struct ring_buffer_desc *rb_desc;
	int cpu, p, ret = 0;

	for_each_ring_buffer_desc(rb_desc, cpu, &trace_buffer->desc->trace_buffer_desc) {
		ret = __share_page(rb_desc->meta_va);
		if (ret)
			break;

		for (p = 0; p < rb_desc->nr_page_va; p++) {
			ret = __share_page(rb_desc->page_va[p]);
			if (ret)
				break;
		}

		if (ret) {
			while (--p >= 0)
				__unshare_page(rb_desc->page_va[p]);
			__unshare_page(rb_desc->meta_va);
			break;
		}
	}

	if (ret)
		hyp_trace_buffer_unshare_hyp(trace_buffer, --cpu);

	return ret;
}

static struct trace_buffer_desc *hyp_trace_load(unsigned long size, void *priv)
{
	struct hyp_trace_buffer *trace_buffer = priv;
	size_t desc_size, tb_desc_size;
	struct hyp_trace_desc *desc;
	int ret;

	if (WARN_ON(trace_buffer->desc))
		return ERR_PTR(-EINVAL);

	tb_desc_size = trace_buffer_desc_size(size, num_possible_cpus());
	desc_size = size_add(tb_desc_size, offsetof(struct hyp_trace_desc, trace_buffer_desc));
	if (desc_size == SIZE_MAX)
		return ERR_PTR(-E2BIG);

	desc_size = PAGE_ALIGN(desc_size);
	if (!desc_size)
		return ERR_PTR(-E2BIG);

	desc = (struct hyp_trace_desc *)alloc_pages_exact(desc_size, GFP_KERNEL);
	if (!desc)
		return ERR_PTR(-ENOMEM);

	ret = __map_hyp(desc, desc_size);
	if (ret)
		goto err_free_desc;

	trace_buffer->desc = desc;
	trace_buffer->desc_size = desc_size;

	ret = hyp_trace_buffer_alloc_bpages_backing(trace_buffer, size);
	if (ret)
		goto err_free_desc;

	ret = trace_remote_alloc_buffer(&desc->trace_buffer_desc, tb_desc_size, size,
					cpu_possible_mask);
	if (ret)
		goto err_free_backing;

	ret = hyp_trace_buffer_share_hyp(trace_buffer);
	if (ret)
		goto err_free_buffer;

	ret = pkvm_call_hyp_req(__tracing_load, desc, desc_size);
	if (ret)
		goto err_unload_pages;

	return &desc->trace_buffer_desc;

err_unload_pages:
	hyp_trace_buffer_unshare_hyp(trace_buffer, INT_MAX);

err_free_buffer:
	trace_remote_free_buffer(&desc->trace_buffer_desc);

err_free_backing:
	hyp_trace_buffer_free_bpages_backing(trace_buffer);

err_free_desc:
	free_pages_exact(desc, desc_size);
	trace_buffer->desc = NULL;

	return ERR_PTR(ret);
}

static void hyp_trace_unload(struct trace_buffer_desc *desc, void *priv)
{
	struct hyp_trace_buffer *trace_buffer = priv;

	if (WARN_ON(desc != &trace_buffer->desc->trace_buffer_desc))
		return;

	kvm_call_hyp_nvhe(__tracing_unload);
	hyp_trace_buffer_unshare_hyp(trace_buffer, INT_MAX);
	trace_remote_free_buffer(desc);
	hyp_trace_buffer_free_bpages_backing(trace_buffer);
	free_pages_exact(trace_buffer->desc, trace_buffer->desc_size);
	trace_buffer->desc = NULL;
	trace_buffer->desc_size = 0;
}

static int hyp_trace_enable_tracing(bool enable, void *priv)
{
	int ret;

	hyp_trace_clock_enable(&hyp_clock, enable);

	ret = kvm_call_hyp_nvhe(__tracing_enable, enable);
	if (ret)
		hyp_trace_clock_enable(&hyp_clock, !enable);

	return ret;
}

static int hyp_trace_swap_reader_page(unsigned int cpu, void *priv)
{
	return kvm_call_hyp_nvhe(__tracing_swap_reader, cpu);
}

static int hyp_trace_reset(unsigned int cpu, void *priv)
{
	return kvm_call_hyp_nvhe(__tracing_reset, cpu);
}

static const char *__hyp_enter_exit_str(u8 reason, pid_t vcpu);

struct hyp_table {
	void		*start;
	unsigned long	nr_entries;
};

struct hyp_mod_tables {
	struct hyp_table	*tables;
	unsigned long		nr_tables;
};

#define nr_entries(__start, __stop) \
	(((unsigned long)__stop - (unsigned long)__start) / sizeof(*__start))

static int hyp_table_add(struct hyp_mod_tables *mod_tables, void *start,
			 unsigned long nr_entries)
{
	struct hyp_table *new, *old;
	int i;

	new = kmalloc_array(mod_tables->nr_tables + 1, sizeof(*new), GFP_KERNEL);
	if (!new)
		return -ENOMEM;

	for (i = 0; i < mod_tables->nr_tables; i++) {
		new[i].start = mod_tables->tables[i].start;
		new[i].nr_entries = mod_tables->tables[i].nr_entries;
	}
	new[i].start = start;
	new[i].nr_entries = nr_entries;

	old = rcu_replace_pointer(mod_tables->tables, new, true);
	synchronize_rcu();
	mod_tables->nr_tables++;
	kfree(old);

	return 0;
}

static void *hyp_table_entry(struct hyp_mod_tables *mod_tables,
			     size_t entry_size, unsigned long id)
{
	struct hyp_table *table;
	void *entry = NULL;

	rcu_read_lock();
	table = rcu_dereference(mod_tables->tables);

	for (int i = 0; i < mod_tables->nr_tables; i++) {
		if (table->nr_entries <= id) {
			id -= table->nr_entries;
			table++;
			continue;
		}

		entry = (void *)((char *)table->start + (id * entry_size));
		break;
	}
	rcu_read_unlock();

	return entry;
}

static struct hyp_mod_tables hyp_string_fmts_tables;
static u16 total_printk_fmts;

static const struct hyp_string_fmt *hyp_string_fmt_from_id(u16 fmt_id)
{
	u16 nr_fmts = ((struct hyp_string_fmt *)__hyp_string_fmts_end -
		       (struct hyp_string_fmt *)__hyp_string_fmts_start);

	if (fmt_id < nr_fmts)
		return __hyp_string_fmts_start + fmt_id;

	return hyp_table_entry(&hyp_string_fmts_tables, sizeof(struct hyp_string_fmt),
			       fmt_id - nr_fmts);
}

static const char *__hyp_enter_exit_reason_str(u8 reason);

struct remote_event_format_hyp_printk;
static void __hyp_trace_printk(struct remote_event_format_hyp_printk *entry, struct trace_seq *seq);

#include <asm/kvm_define_hypevents.h>

static const char *__hyp_enter_exit_str(u8 reason, pid_t vcpu)
{
	switch (reason) {
	case 0 ... ESR_ELx_EC_MAX:
	case HYP_REASON_IRQ:
	case HYP_REASON_ERET:
		return vcpu ? "vcpu" : "host";
	case HYP_REASON_SMC:
	case HYP_REASON_PSCI:
		return "firmware";
	default:
		return "unknown";
	}
}

static const char *__hyp_enter_exit_reason_str(u8 reason)
{
	static const struct trace_print_flags class[] = {
		kvm_arm_exception_class
	};

	if (reason <= ESR_ELx_EC_MAX) {
		int i;

		for (i = 0; i < ARRAY_SIZE(class); i++) {
			if (class[i].mask == reason)
				return class[i].name;
		}

		return "UNKNOWN_ESR";
	}

	switch (reason) {
	case HYP_REASON_SMC:
		return "SMC";
	case HYP_REASON_PSCI:
		return "PSCI";
	case HYP_REASON_IRQ:
		return "IRQ";
	case HYP_REASON_ERET:
		return "ERET";
	default:
		return "UNKNOWN_REASON";
	}
}

static void __hyp_trace_printk(struct remote_event_format_hyp_printk *entry, struct trace_seq *seq)
{
	const struct hyp_string_fmt *hyp_str_fmt = hyp_string_fmt_from_id(entry->fmt_id);
	const char *fmt;

	trace_seq_putc(seq, ' ');

	if (!hyp_str_fmt) {
		trace_seq_printf(seq, "Unknown hyp_string_fmt ID %u\n", entry->fmt_id);
		return;
	}

	fmt = hyp_str_fmt->fmt;

	switch (hyp_str_fmt->nr_args) {
	case 0:
		trace_seq_puts(seq, fmt);
		break;
	case 1:
		trace_seq_printf(seq, fmt, entry->args[0]);
		break;
	case 2:
		trace_seq_printf(seq, fmt, entry->args[0], entry->args[1]);
		break;
	case 3:
		trace_seq_printf(seq, fmt, entry->args[0], entry->args[1], entry->args[2]);
		break;
	case 4:
		trace_seq_printf(seq, fmt, entry->args[0], entry->args[1], entry->args[2],
				 entry->args[3]);
		break;
	case 5:
		trace_seq_printf(seq, fmt, entry->args[0], entry->args[1], entry->args[2],
				 entry->args[3], entry->args[4]);
		break;
	case 6:
		trace_seq_printf(seq, fmt, entry->args[0], entry->args[1], entry->args[2],
				 entry->args[3], entry->args[4], entry->args[5]);
		break;
	case 7:
		trace_seq_printf(seq, fmt, entry->args[0], entry->args[1], entry->args[2],
				 entry->args[3], entry->args[4], entry->args[5], entry->args[6]);
		break;
	default:
		trace_seq_printf(seq, fmt, entry->args[0], entry->args[1],
				 entry->args[2], entry->args[3], entry->args[4], entry->args[5],
				 entry->args[6], entry->args[7]);
		break;
	}

	if (trace_seq_used(seq) && seq->buffer[trace_seq_used(seq) - 1] != '\n')
		trace_seq_putc(seq, '\n');
}

#ifdef CONFIG_PKVM_FTRACE
extern unsigned long __hyp_patchable_function_entries_start[];
extern unsigned long __hyp_patchable_function_entries_end[];

static int hyp_ftrace_init_lr_ins(unsigned long addr)
{
	u32 old, new;

	if (aarch64_insn_read((void *)addr, &old))
		return -EFAULT;

	if (old != aarch64_insn_gen_nop())
		return -EINVAL;

	new = aarch64_insn_gen_move_reg(AARCH64_INSN_REG_9,
					AARCH64_INSN_REG_LR,
					AARCH64_INSN_VARIANT_64BIT);
	if (aarch64_insn_patch_text_nosync((void *)addr, new))
		return -EPERM;

	return 0;
}

static unsigned long *hyp_ftrace_funcs_pg;
static char hyp_ftrace_filter_early[128];

static __init int setup_hyp_ftrace_filter_early_early(char *str)
{
	strscpy(hyp_ftrace_filter_early, str, sizeof(hyp_ftrace_filter_early));

	return 1;
}
__setup("hyp_ftrace_filter=", setup_hyp_ftrace_filter_early_early);

static DEFINE_MUTEX(hyp_ftrace_funcs_lock);

/* Instructions are word-aligned, let's repurpose the LSB */
#define func_enable(func)	((func) | 0x1)
#define func_disable(func)	((func) & (~BIT(0)))
#define func_is_enabled(func)	((func) & BIT(0))

/* The last 8-bytes store are a pointer to the next page */
#define funcs_pg_end(pg) ((typeof(pg))((void *)(pg) + PAGE_SIZE - 8))

#define for_each_funcs_pg(pg) \
	for (pg = hyp_ftrace_funcs_pg; pg; pg = (typeof(pg))*((unsigned long *)funcs_pg_end(pg)))

#define for_each_func(pg, func) \
	for (func = pg; (void *)func < funcs_pg_end(pg) && *func; func++)

static int hyp_ftrace_func_add(unsigned long entry, bool enable)
{
	static void *funcs_pg_end;
	static void *entry_addr;

	if (!entry_addr) {
		entry_addr = hyp_ftrace_funcs_pg;
		funcs_pg_end = funcs_pg_end(entry_addr);
	}

	if (entry_addr >= funcs_pg_end) {
		unsigned long new_func_pg;

		new_func_pg = __get_free_page(GFP_KERNEL);
		if (!new_func_pg)
			return -ENOMEM;

		memset((char *)new_func_pg, 0, PAGE_SIZE);

		*(unsigned long *)entry_addr = new_func_pg;
		entry_addr = (unsigned long *)new_func_pg;
		funcs_pg_end = funcs_pg_end(entry_addr);
	}

	*(unsigned long *)entry_addr = enable ? func_enable(entry) : entry;
	entry_addr += sizeof(entry);

	return 0;
}

static bool hyp_ftrace_func_match(unsigned long kern_addr, const char *regex)
{
	char sym[KSYM_SYMBOL_LEN];
	char *modname;

	if (!strlen(regex))
		return true;

	kallsyms_lookup(kern_addr, NULL, NULL, &modname, sym);

	return glob_match(regex, sym);
}

static int hyp_ftrace_funcs_apply_filter(const char *filter, bool enable)
{
	bool match = false;
	void *func_pg;

	for_each_funcs_pg(func_pg) {
		unsigned long *func;

		for_each_func(func_pg, func) {
			if (hyp_ftrace_func_match(func_disable(*func), filter)) {
				*func = enable ? func_enable(*func) : func_disable(*func);
				match = true;
			}
		}
	}

	return match ? 0 : -EINVAL;
}

static int hyp_ftrace_filter_show(struct seq_file *m, void *v)
{
	void *func_pg;

	guard(mutex)(&hyp_ftrace_funcs_lock);

	for_each_funcs_pg(func_pg) {
		char sym[KSYM_SYMBOL_LEN];
		unsigned long *func;
		char *modname;

		for_each_func(func_pg, func) {
			if (!func_is_enabled(*func))
				continue;

			kallsyms_lookup(func_disable(*func), NULL, NULL,
					&modname, sym);
			seq_printf(m, "%s\n", sym);
		}
	}

	return 0;
}

static int hyp_ftrace_sync(bool force_enable, bool force_sync)
{
	static bool enabled;
	void *func_pg;
	bool enable;
	int ret;

	lockdep_assert_held(&hyp_ftrace_funcs_lock);

	enable = remote_event_func.enabled || remote_event_func_ret.enabled || force_enable;
	force_sync = force_sync && enable;

	if (!force_sync && enable == enabled)
		return 0;

	if (!enable) {
		kvm_call_hyp_nvhe(__pkvm_disable_ftrace);
		enabled = false;
		return 0;
	}

	for_each_funcs_pg(func_pg) {
		ret = kvm_call_hyp_nvhe(__pkvm_sync_ftrace, (unsigned long)func_pg);
		if (ret) {
			if (!enabled)
				kvm_call_hyp_nvhe(__pkvm_disable_ftrace);
			return ret;
		}
	}

	enabled = true;

	return 0;
}

static ssize_t
hyp_ftrace_filter_write(struct file *filp, const char __user *ubuf, size_t cnt,
			loff_t *ppos)
{
	struct seq_file *m = filp->private_data;
	bool enable = (bool)m->private;
	char regex[128];
	int ret;

	if (!cnt)
		return 0;

	if (cnt >= sizeof(regex))
		return -E2BIG;

	if (copy_from_user(regex, ubuf, cnt))
		return -EFAULT;

	regex[cnt] = '\0';
	if (regex[cnt - 1] == '\n')
		regex[cnt - 1] = '\0';

	guard(mutex)(&hyp_ftrace_funcs_lock);

	ret = hyp_ftrace_funcs_apply_filter(regex, enable);
	if (ret)
		return ret;

	ret = hyp_ftrace_sync(false, true);
	if (ret)
		return ret;

	return cnt;
}

static int hyp_ftrace_filter_open(struct inode *inode, struct file *file)
{
	return single_open(file, hyp_ftrace_filter_show, inode->i_private);
}

static const struct file_operations hyp_ftrace_filter_fops = {
	.open		= hyp_ftrace_filter_open,
	.read		= seq_read,
	.write		= hyp_ftrace_filter_write,
	.llseek		= seq_lseek,
	.release	= single_release,
};

static const struct file_operations hyp_ftrace_notrace_fops = {
	.open		= hyp_ftrace_filter_open,
	.write		= hyp_ftrace_filter_write,
	.release	= single_release,
};

#define HYP_FTRACE_SKIP_FUNC (-1ULL)

static void hyp_ftrace_funcs_init(unsigned long *funcs, unsigned long *funcs_end,
				  unsigned long hyp_text_start, unsigned long hyp_text_end,
				  unsigned long hyp_kern_offset, bool clear)
{
	unsigned long *func = funcs;
	int ret;

	if (clear) {
		if (funcs < funcs_end)
			*funcs = 0;
		return;
	}

	while (func < funcs_end) {
		unsigned long kern_addr = *func + hyp_kern_offset;
		char sym[KSYM_SYMBOL_LEN];
		bool enable;

		if (!*func)
			break;

		sprint_symbol_no_offset(sym, kern_addr);
		if (!strncmp(sym, "__kvm_nvhe_$", 12))
			goto skip;

		if (WARN(*func < hyp_text_start || *func >= hyp_text_end,
			 "Symbol %s not in the text section", sym))
			goto skip;

		ret = hyp_ftrace_init_lr_ins(kern_addr);
		if (ret) {
			pr_warn("Failed to patch %ps (%d)\n", (void *)kern_addr, ret);
			goto skip;
		}

		enable = hyp_ftrace_func_match(kern_addr, hyp_ftrace_filter_early);
		if (hyp_ftrace_func_add(kern_addr, enable))
			goto skip;

		/*
		 * Tell the hypervisor to enable the function as early as
		 * possible
		 */
		if (enable)
			*func = func_enable(*func);

		goto next;

skip:
		*func = HYP_FTRACE_SKIP_FUNC;
next:
		func++;
	}
}

#define hyp_section_addr(x) kern_hyp_va((unsigned long)lm_alias(x))

void hyp_ftrace_init(void)
{
	if (!is_protected_kvm_enabled())
		return;

	hyp_ftrace_funcs_pg = (unsigned long *)__get_free_page(GFP_KERNEL);
	if (!hyp_ftrace_funcs_pg)
		return;

	memset(hyp_ftrace_funcs_pg, 0, PAGE_SIZE);

	hyp_ftrace_funcs_init(__hyp_patchable_function_entries_start,
			      __hyp_patchable_function_entries_end,
			      hyp_section_addr(__hyp_text_start),
			      hyp_section_addr(__hyp_text_end),
			      (unsigned long)__hyp_text_start -
			      (unsigned long)hyp_section_addr(__hyp_text_start),
			      false);

	/* For the hypervisor to compute its hyp_kern_offset */
	kvm_nvhe_sym(hyp_text_start_kern_va) = (unsigned long)__hyp_text_start;
}

extern void kvm_nvhe_sym(__hyp_ftrace_tramp)(void);

static int hyp_ftrace_init_mod_tramp(struct pkvm_el2_module *mod)
{
	u64 tramp_dst = (u64)kern_hyp_va(lm_alias((unsigned long)kvm_nvhe_sym(__hyp_ftrace_tramp)));
	enum aarch64_insn_register reg = AARCH64_INSN_REG_16;
	void *tramp = mod->text.end - 20; /* see module.lds.h */
	static __le32 insns[5];
	__le32 *insn = insns;
	int shift = 0;

	/*
	 * adrp is not enough for that massive jump between the private and
	 * linear, it's not a trampoline we need, it's a space shuttle!
	 *
	 * XXX: Relocate .hyp.text into the private range
	 */

	if (*insn)
		goto write;

	while (shift < 64) {
		u64 mask = GENMASK(shift + 15, shift);

		*insn = cpu_to_le32(
			aarch64_insn_gen_movewide(
				AARCH64_INSN_REG_16,
				(tramp_dst & mask) >> shift,
				shift,
				AARCH64_INSN_VARIANT_64BIT,
				shift ? AARCH64_INSN_MOVEWIDE_KEEP : AARCH64_INSN_MOVEWIDE_ZERO));
		shift += 16;
		insn++;
	}

	*insn = cpu_to_le32(aarch64_insn_gen_branch_reg(reg, AARCH64_INSN_BRANCH_NOLINK));

write:
	return aarch64_insn_copy((void *)tramp, insns, sizeof(insns))
		? 0 : -EINVAL;
}

static void hyp_ftrace_init_mod(struct pkvm_el2_module *mod)
{
	unsigned long hyp_kern_offset = mod->sections.start - mod->hyp_va;
	int ret = -ERANGE;

	if (!pkvm_el2_mod_in_mod_direct(mod)) {
		pr_warn("Module outside direct range, disabling hyp ftrace\n");
	} else {
		/* Install a trampoline to reach __hyp_ftrace_tramp */
		ret = hyp_ftrace_init_mod_tramp(mod);
		if (ret)
			pr_warn("Failed to install trampoline for hyp ftrace\n");
	}

	mutex_lock(&hyp_ftrace_funcs_lock);

	hyp_ftrace_funcs_init(mod->patchable_function_entries.start,
			      mod->patchable_function_entries.end,
			      (unsigned long)mod->text.start - hyp_kern_offset,
			      (unsigned long)mod->text.end - hyp_kern_offset,
			      hyp_kern_offset,
			      ret);

	mutex_unlock(&hyp_ftrace_funcs_lock);

	if (!ret)
		sync_icache_aliases((unsigned long)mod->text.start,
				    (unsigned long)mod->text.end);
}

static int enable_func_hyp_event(unsigned short id, bool enable)
{
	struct remote_event *event;
	int ret = 1;

	if (id == remote_event_func.id)
		event = &remote_event_func;
	else if (id == remote_event_func_ret.id)
		event = &remote_event_func_ret;
	else
		return 0;

	if (!is_protected_kvm_enabled())
		return -EOPNOTSUPP;

	mutex_lock(&hyp_ftrace_funcs_lock);

	if (enable == event->enabled)
		goto handled;

	if (enable) {
		ret = hyp_ftrace_sync(true, false);
		if (ret)
			goto handled;
	}

	ret = kvm_call_hyp_nvhe(__tracing_enable_event, id, enable);
	if (ret) {
		hyp_ftrace_sync(false, false);
		goto handled;
	}

	WRITE_ONCE(event->enabled, enable);

	if (!enable)
		hyp_ftrace_sync(false, false);

	ret = 1;
handled:
	mutex_unlock(&hyp_ftrace_funcs_lock);

	return ret;
}
#else
static void hyp_ftrace_init_mod(struct pkvm_el2_module *mod) { }
static int enable_func_hyp_event(unsigned short id, bool enable)
{
	return 0;
}
#endif

static int hyp_trace_enable_event(unsigned short id, bool enable, void *priv)
{
	struct hyp_event_id *event_id = lm_alias(&__hyp_event_ids_start[id]);
	struct page *page;
	atomic_t *enabled;
	void *map;
	int ret;

	ret = enable_func_hyp_event(id, enable);
	if (ret)
		return ret > 0 ? 0 : ret;

	if (is_protected_kvm_enabled())
		return kvm_call_hyp_nvhe(__tracing_enable_event, id, enable);

	enabled = &event_id->enabled;
	page = virt_to_page(enabled);
	map = vmap(&page, 1, VM_MAP, PAGE_KERNEL);
	if (!map)
		return -ENOMEM;

	enabled = map + offset_in_page(enabled);
	atomic_set(enabled, enable);

	vunmap(map);

	return 0;
}

static int hyp_trace_clock_show(struct seq_file *m, void *v)
{
	seq_puts(m, "[boot]\n");

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(hyp_trace_clock);

static ssize_t hyp_trace_write_event_write(struct file *f, const char __user *ubuf,
					   size_t cnt, loff_t *pos)
{
	unsigned long val;
	int ret;

	ret = kstrtoul_from_user(ubuf, cnt, 10, &val);
	if (ret)
		return ret;

	kvm_call_hyp_nvhe(__tracing_write_event, val);

	return cnt;
}

static const struct file_operations hyp_trace_write_event_fops = {
	.write	= hyp_trace_write_event_write,
};

static int hyp_trace_init_tracefs(struct dentry *d, void *priv)
{
#ifdef CONFIG_PKVM_FTRACE
	if (is_protected_kvm_enabled()) {
		tracefs_create_file("set_ftrace_filter", 0600, d, (void *)true,
				    &hyp_ftrace_filter_fops);
		tracefs_create_file("set_ftrace_notrace", 0200, d, (void *)false,
				    &hyp_ftrace_notrace_fops);
	}
#endif
	if (!tracefs_create_file("write_event", 0200, d, NULL, &hyp_trace_write_event_fops))
		return -ENOMEM;

	return tracefs_create_file("trace_clock", 0440, d, NULL, &hyp_trace_clock_fops) ?
		0 : -ENOMEM;
}

static struct trace_remote_callbacks trace_remote_callbacks = {
	.init			= hyp_trace_init_tracefs,
	.load_trace_buffer	= hyp_trace_load,
	.unload_trace_buffer	= hyp_trace_unload,
	.enable_tracing		= hyp_trace_enable_tracing,
	.swap_reader_page	= hyp_trace_swap_reader_page,
	.reset			= hyp_trace_reset,
	.enable_event		= hyp_trace_enable_event,
};

static struct trace_remote *hyp_trace_remote;

static int hyp_event_table_init(struct remote_event *event,
				struct hyp_event_id *hyp_event_id, int nr_events)
{
	struct remote_event *end = event + nr_events;
	static unsigned int last_event_id;

	for (; event < end; event++, hyp_event_id++, last_event_id++)
		event->id = hyp_event_id->id = last_event_id;

	return 0;
}

int hyp_trace_init_mod_events(struct pkvm_el2_module *mod)
{
	struct hyp_event_id *hyp_event_id = mod->event_ids.start;
	struct hyp_string_fmt *fmt = mod->hyp_string_fmts;
	struct remote_event *event = (struct remote_event *)mod->hyp_events;
	size_t nr_events = mod->nr_hyp_events;
	size_t nr_fmts = mod->nr_hyp_string_fmts;
	int ret;

	hyp_ftrace_init_mod(mod);

	if ((nr_events || nr_fmts) && WARN_ON(!hyp_event_id))
		return -EINVAL;

	if (nr_fmts) {
		u16 *hyp_printk_fmt_offsets;
		int i;

		if (total_printk_fmts + nr_fmts > U16_MAX) {
			pr_warn("Too many trace_hyp_printk()!\n");
			return -ENOSPC;
		}

		ret = hyp_table_add(&hyp_string_fmts_tables, fmt, nr_fmts);
		if (ret)
			return ret;

		/* format offsets stored after event_ids (see module.lds.S) */
		hyp_printk_fmt_offsets = (u16 *)(hyp_event_id + nr_events);
		for (i = 0; i < nr_fmts; i++, hyp_printk_fmt_offsets++)
			*hyp_printk_fmt_offsets = total_printk_fmts;

		total_printk_fmts += nr_fmts;
	}

	ret = hyp_event_table_init(event, hyp_event_id, nr_events);
	if (ret)
		return ret;

	if (!hyp_trace_remote)
		return -ENODEV;

	return trace_remote_register_events(hyp_trace_remote, event, nr_events);
}

int __init kvm_hyp_trace_init(void)
{
	int cpu, ret;

	if (is_kernel_in_hyp_mode())
		return 0;

	for_each_possible_cpu(cpu) {
		const struct arch_timer_erratum_workaround *wa =
			per_cpu(timer_unstable_counter_workaround, cpu);

		if (IS_ENABLED(CONFIG_ARM_ARCH_TIMER_OOL_WORKAROUND) &&
		    wa && wa->read_cntvct_el0) {
			pr_warn("hyp trace can't handle CNTVCT workaround '%s'\n", wa->desc);
			return -EOPNOTSUPP;
		}
	}

	WARN(__hyp_string_fmts_end - __hyp_string_fmts_start > U16_MAX + 1,
	     "Too many trace_hyp_printk() callsites\n");

	total_printk_fmts = ((struct hyp_string_fmt *)__hyp_string_fmts_end -
			     (struct hyp_string_fmt *)__hyp_string_fmts_start);

	ret = hyp_event_table_init(__hyp_events_start, __hyp_event_ids_start,
				   __hyp_events_end - __hyp_events_start);
	if (ret)
		return ret;

	hyp_trace_remote = trace_remote_register("hypervisor",
						 &trace_remote_callbacks,
						 &trace_buffer, __hyp_events_start,
						 __hyp_events_end - __hyp_events_start);
	return PTR_ERR_OR_ZERO(hyp_trace_remote);
}
