// SPDX-License-Identifier: GPL-2.0-only

#include <linux/hrtimer.h>
#include <linux/init.h>
#include <linux/kernel_stat.h>
#include <linux/moduleparam.h>
#include <linux/oneplus/guacamole.h>
#include <linux/percpu.h>
#include <linux/pstore_ram.h>
#include <linux/sched.h>
#include <linux/smp.h>
#include <linux/timekeeping.h>

#include <asm/irq_regs.h>
#include <asm/ptrace.h>

static bool enable;
module_param(enable, bool, 0444);
MODULE_PARM_DESC(enable, "Record bounded OnePlus 7 boot CPU progress in ramoops");

static DEFINE_PER_CPU(struct hrtimer, boot_timer);

static enum hrtimer_restart qcom_boot_sample(struct hrtimer *timer)
{
	struct pt_regs *regs = get_irq_regs();
	unsigned int cpu = smp_processor_id();
	void *pc = NULL;

	if (ktime_get_boottime_seconds() >= 48)
		return HRTIMER_NORESTART;

	/* Hotplug can move a pinned timer to another CPU. */
	if (timer != this_cpu_ptr(&boot_timer))
		return HRTIMER_NORESTART;

	if (regs && !user_mode(regs))
		pc = (void *)instruction_pointer(regs);
	ramoops_boot_progress("BOOTCPU cpu=%u irq=%lu soft=%u cs=%llu pid=%d pc=%ps\n",
			      cpu, kstat_cpu_irqs_sum(cpu), kstat_cpu_softirqs_sum(cpu),
			      nr_context_switches_cpu(cpu), current->pid, pc);
	hrtimer_forward_now(timer, ms_to_ktime(160));
	return HRTIMER_RESTART;
}

static void qcom_start_boot_sample(void *unused)
{
	struct hrtimer *timer = this_cpu_ptr(&boot_timer);
	ktime_t start = ms_to_ktime(23000 + smp_processor_id() * 17);

	hrtimer_setup(timer, qcom_boot_sample, CLOCK_BOOTTIME, HRTIMER_MODE_ABS_PINNED_HARD);
	hrtimer_start(timer, start, HRTIMER_MODE_ABS_PINNED_HARD);
}

static int __init qcom_boot_sample_init(void)
{
	if (enable && oneplus_sm8150_machine())
		on_each_cpu(qcom_start_boot_sample, NULL, 1);

	return 0;
}
late_initcall(qcom_boot_sample_init);
