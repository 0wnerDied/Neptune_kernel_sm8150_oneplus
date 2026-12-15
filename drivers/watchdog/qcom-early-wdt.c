// SPDX-License-Identifier: GPL-2.0-only

#include <linux/arm-smccc.h>
#include <linux/atomic.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/export.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/limits.h>
#include <linux/minmax.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/oneplus/guacamole.h>
#include <linux/panic.h>
#include <linux/panic_notifier.h>
#include <linux/pid_namespace.h>
#include <linux/pstore_ram.h>
#include <linux/qcom_early_wdt.h>
#include <linux/reboot.h>
#include <linux/sched.h>
#include <linux/sched/debug.h>
#include <linux/timekeeping.h>
#include <linux/utsname.h>
#include <linux/workqueue.h>

#define WDT_RST				0x04
#define WDT_EN				0x08
#define WDT_STS				0x0c
#define WDT_BARK_TIME			0x10
#define WDT_BITE_TIME			0x14
#define WDT_SLEEP_CLK_HZ		32764U

#define EARLY_WDT_BARK_SEC		20U
#define EARLY_WDT_BITE_SEC		28U

#define IMEM_RESTART_REASON_OFF		0x65c
#define IMEM_MAGIC_BOOTLOADER		0x77665500U

#define PMIC_ARB_VERSION		0x0000U
#define PMIC_ARB_VERSION_V5_MIN		0x50000000U
#define PMIC_ARB_VERSION_V7_MIN		0x70000000U
#define PMIC_ARB_FEATURES		0x0004U
#define PMIC_ARB_FEATURES_PERIPH_MASK	GENMASK(10, 0)
#define PMIC_ARB_MAX_PERIPHS		512U
#define PMIC_ARB_REG_CHNL(n)		(0x900U + 4U * (n))
#define PMIC_ARB_PPID_SHIFT		8U
#define PMIC_ARB_PPID_MASK		GENMASK(11, 0)
#define PMIC_ARB_OWNERSHIP(n)		(0x700U + 4U * (n))
#define SPMI_OWNERSHIP_MASK		0x7U

#define PMIC_ARB_CMD			0x00U
#define PMIC_ARB_STATUS			0x08U
#define PMIC_ARB_WDATA0			0x10U
#define PMIC_ARB_RDATA0			0x18U
#define PMIC_ARB_OP_EXT_WRITEL		0U
#define PMIC_ARB_OP_EXT_READL		1U
#define PMIC_ARB_STATUS_DONE		BIT(0)
#define PMIC_ARB_STATUS_DENIED		BIT(2)
#define PMIC_ARB_STATUS_ERR_MASK	GENMASK(3, 1)
#define PMIC_ARB_TIMEOUT_US		1000U

#define PM8150_PON_PPID			0x008U
#define PON_PS_HOLD_RST_CTL		0x5aU
#define PON_PS_HOLD_RST_CTL2		0x5bU
#define PON_SOFT_RB_SPARE		0x8fU
#define PON_RESET_EN			BIT(7)
#define PON_POWER_OFF_MASK		0x0fU
#define PON_POWER_OFF_WARM_RESET	0x01U
#define PON_GEN2_REASON_MASK		GENMASK(7, 1)
#define PON_GEN2_BOOTLOADER		(0x2U << 1)

#define QCOM_SCM_SVC_BOOT		0x01U
#define QCOM_SCM_BOOT_SDI_CONFIG	0x09U
#define QCOM_SCM_BOOT_SET_DLOAD_MODE	0x10U
#define QCOM_SCM_SVC_INFO		0x06U
#define QCOM_SCM_INFO_IS_CALL_AVAIL	0x01U
#define QCOM_SCM_INTERRUPTED		1UL

#define QCOM_SCM_FAST_FID(svc, cmd) \
	ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL, ARM_SMCCC_SMC_64, \
			   ARM_SMCCC_OWNER_SIP, ((svc) << 8) | (cmd))

static unsigned int bootloader_hold_ms;
module_param(bootloader_hold_ms, uint, 0444);
MODULE_PARM_DESC(bootloader_hold_ms,
		 "Keep OnePlus bootloader markers this long after init starts");

static unsigned int boot_rescue_sec;
module_param(boot_rescue_sec, uint, 0644);

static void __iomem *early_wdt_base;
static void __iomem *early_imem_base;
static void __iomem *early_pon_wr_base;
static void __iomem *early_pon_rd_base;
static struct device_node *early_wdt_node;
static int early_wdt_irq;
static atomic_t early_wdt_active = ATOMIC_INIT(0);
static atomic_t boot_pending = ATOMIC_INIT(0);

enum boot_rescue_state {
	BOOT_RESCUE_IDLE,
	BOOT_RESCUE_ARMED,
	BOOT_RESCUE_EXPIRED,
};

static atomic_t boot_rescue = ATOMIC_INIT(BOOT_RESCUE_IDLE);

static int qcom_early_pon_wait_done(void __iomem *chan)
{
	u32 timeout = PMIC_ARB_TIMEOUT_US;

	while (timeout--) {
		u32 status = readl_relaxed(chan + PMIC_ARB_STATUS);

		if (status & PMIC_ARB_STATUS_DONE) {
			if (status & PMIC_ARB_STATUS_DENIED)
				return -EPERM;
			return (status & PMIC_ARB_STATUS_ERR_MASK) ? -EIO : 0;
		}
		udelay(1);
	}

	return -ETIMEDOUT;
}

/* The spare byte and PS_HOLD control registers are safe to replay. */
static int qcom_early_pon_transfer(void __iomem *chan, u32 cmd, const u8 *data)
{
	int ret, attempt;

	if (!chan)
		return -ENODEV;

	for (attempt = 0; attempt < 2; attempt++) {
		if (data)
			writel_relaxed(*data, chan + PMIC_ARB_WDATA0);
		writel_relaxed(cmd, chan + PMIC_ARB_CMD);
		ret = qcom_early_pon_wait_done(chan);
		if (ret != -EIO && ret != -ETIMEDOUT)
			break;
	}

	return ret;
}

static int qcom_early_pon_read_byte(u8 reg, u8 *val)
{
	u32 cmd = (PMIC_ARB_OP_EXT_READL << 27) | ((u32)reg << 4);
	int ret;

	ret = qcom_early_pon_transfer(early_pon_rd_base, cmd, NULL);
	if (ret)
		return ret;

	*val = readl_relaxed(early_pon_rd_base + PMIC_ARB_RDATA0) & 0xffU;
	return 0;
}

static int qcom_early_pon_write_byte(u8 reg, u8 val)
{
	u32 cmd = (PMIC_ARB_OP_EXT_WRITEL << 27) | ((u32)reg << 4);

	return qcom_early_pon_transfer(early_pon_wr_base, cmd, &val);
}

static int qcom_early_pon_update_bits(u8 reg, u8 mask, u8 val)
{
	u8 cur;
	int ret;

	ret = qcom_early_pon_read_byte(reg, &cur);
	if (ret)
		return ret;

	return qcom_early_pon_write_byte(reg, (cur & ~mask) | (val & mask));
}

static int qcom_early_pon_arm_warm_reset(void)
{
	int ret, enable_ret;
	u8 ctl, ctl2;

	ret = qcom_early_pon_read_byte(PON_PS_HOLD_RST_CTL, &ctl);
	if (ret)
		return ret;

	ret = qcom_early_pon_read_byte(PON_PS_HOLD_RST_CTL2, &ctl2);
	if (ret)
		return ret;

	if ((ctl & PON_POWER_OFF_MASK) == PON_POWER_OFF_WARM_RESET &&
	    (ctl2 & PON_RESET_EN))
		return 0;

	ret = qcom_early_pon_write_byte(PON_PS_HOLD_RST_CTL2, ctl2 & ~PON_RESET_EN);
	if (ret)
		return ret;

	/* Wait 10 PMIC sleep clock cycles (~305 us) plus 50% margin. */
	udelay(500);

	ctl = (ctl & ~PON_POWER_OFF_MASK) | PON_POWER_OFF_WARM_RESET;
	ret = qcom_early_pon_write_byte(PON_PS_HOLD_RST_CTL, ctl);
	enable_ret = qcom_early_pon_write_byte(PON_PS_HOLD_RST_CTL2, ctl2 | PON_RESET_EN);

	return ret ?: enable_ret;
}

/* Program PS_HOLD before SMP starts or after panic stops the other CPUs. */
static void qcom_early_pon_arm_fastboot(void)
{
	int ret;

	if (!early_pon_wr_base || !early_pon_rd_base)
		return;

	ret = qcom_early_pon_arm_warm_reset();
	if (ret)
		pr_err("qcom-early-wdt: failed to arm warm reset: %d\n", ret);

	ret = qcom_early_pon_update_bits(PON_SOFT_RB_SPARE, PON_GEN2_REASON_MASK,
					 PON_GEN2_BOOTLOADER);
	if (ret)
		pr_err("qcom-early-wdt: failed to arm bootloader mode: %d\n", ret);
}

static void __init qcom_early_pon_init(void)
{
	struct device_node *pon_np __free(device_node) = NULL;
	struct device_node *spmi_np __free(device_node) = NULL;
	struct resource core_res, chnls_res, obsrvr_res, cnfg_res;
	void __iomem *core_base, *cnfg_base;
	int core_idx, chnls_idx, obsrvr_idx, cnfg_idx;
	u32 ee = 0, ver, apid_count, i, apid = PMIC_ARB_MAX_PERIPHS;
	resource_size_t wr_off, rd_off;

	pon_np = of_find_compatible_node(NULL, NULL, "qcom,pm8998-pon");
	if (!of_device_is_available(pon_np) ||
	    !of_property_read_bool(pon_np, "qcom,system-reset") ||
	    !of_device_is_compatible(pon_np->parent, "qcom,pm8150"))
		return;

	spmi_np = of_get_parent(pon_np->parent);
	if (!of_device_is_available(spmi_np) ||
	    !of_device_is_compatible(spmi_np, "qcom,spmi-pmic-arb"))
		return;

	core_idx = of_property_match_string(spmi_np, "reg-names", "core");
	chnls_idx = of_property_match_string(spmi_np, "reg-names", "chnls");
	obsrvr_idx = of_property_match_string(spmi_np, "reg-names", "obsrvr");
	cnfg_idx = of_property_match_string(spmi_np, "reg-names", "cnfg");
	if (core_idx < 0 || chnls_idx < 0 || obsrvr_idx < 0 || cnfg_idx < 0)
		return;

	if (of_address_to_resource(spmi_np, core_idx, &core_res) ||
	    of_address_to_resource(spmi_np, chnls_idx, &chnls_res) ||
	    of_address_to_resource(spmi_np, obsrvr_idx, &obsrvr_res) ||
	    of_address_to_resource(spmi_np, cnfg_idx, &cnfg_res))
		return;

	of_property_read_u32(spmi_np, "qcom,ee", &ee);

	/*
	 * Map without requesting iomem regions so spmi-pmic-arb can claim
	 * them later via devm_platform_ioremap_resource_byname().
	 */
	core_base = ioremap(core_res.start, resource_size(&core_res));
	cnfg_base = ioremap(cnfg_res.start, resource_size(&cnfg_res));
	if (!core_base || !cnfg_base) {
		if (core_base)
			iounmap(core_base);
		if (cnfg_base)
			iounmap(cnfg_base);
		return;
	}

	ver = readl_relaxed(core_base + PMIC_ARB_VERSION);
	if (ver >= PMIC_ARB_VERSION_V5_MIN && ver < PMIC_ARB_VERSION_V7_MIN) {
		apid_count = readl_relaxed(core_base + PMIC_ARB_FEATURES) &
			     PMIC_ARB_FEATURES_PERIPH_MASK;
		apid_count = min_t(u32, apid_count, PMIC_ARB_MAX_PERIPHS);

		for (i = 0; i < apid_count; i++) {
			u32 chnl_off = PMIC_ARB_REG_CHNL(i);
			u32 own_off = PMIC_ARB_OWNERSHIP(i);
			u32 regval, ppid, owner;

			if (chnl_off + 4U > resource_size(&core_res) ||
			    own_off + 4U > resource_size(&cnfg_res))
				break;

			regval = readl_relaxed(core_base + chnl_off);
			if (!regval)
				continue;

			ppid = (regval >> PMIC_ARB_PPID_SHIFT) &
			       PMIC_ARB_PPID_MASK;
			owner = readl_relaxed(cnfg_base + own_off) &
				SPMI_OWNERSHIP_MASK;
			if (ppid == PM8150_PON_PPID && owner == ee) {
				apid = i;
				break;
			}
		}
	}

	iounmap(cnfg_base);
	iounmap(core_base);

	if (apid >= PMIC_ARB_MAX_PERIPHS)
		return;

	wr_off = (resource_size_t)0x10000UL * apid;
	rd_off = (resource_size_t)0x10000UL * ee + 0x80UL * apid;
	if (wr_off + 0x100UL > resource_size(&chnls_res) ||
	    rd_off + 0x80UL > resource_size(&obsrvr_res))
		return;

	early_pon_wr_base = ioremap(chnls_res.start + wr_off, 0x100);
	early_pon_rd_base = ioremap(obsrvr_res.start + rd_off, 0x80);
	if (!early_pon_wr_base || !early_pon_rd_base) {
		if (early_pon_wr_base) {
			iounmap(early_pon_wr_base);
			early_pon_wr_base = NULL;
		}
		if (early_pon_rd_base) {
			iounmap(early_pon_rd_base);
			early_pon_rd_base = NULL;
		}
		return;
	}

	ramoops_boot_trace("EARLY_PON apid=%u\n", apid);
	qcom_early_pon_arm_fastboot();
}

static void qcom_early_smc(unsigned long fid, unsigned long arginfo,
			   u64 arg0, u64 arg1, struct arm_smccc_res *res)
{
	struct arm_smccc_quirk quirk = { .id = ARM_SMCCC_QUIRK_QCOM_A6 };
	unsigned long a0 = fid;

	quirk.state.a6 = 0;

	do {
		arm_smccc_smc_quirk(a0, arginfo, arg0, arg1, 0, 0,
				    quirk.state.a6, 0, res, &quirk);
		if (res->a0 == QCOM_SCM_INTERRUPTED)
			a0 = res->a0;
	} while (res->a0 == QCOM_SCM_INTERRUPTED);
}

static bool qcom_early_scm_avail(u32 svc, u32 cmd)
{
	struct arm_smccc_res res;
	u64 query = ((u64)svc << 8) | cmd |
		    ((u64)ARM_SMCCC_OWNER_SIP << ARM_SMCCC_OWNER_SHIFT);

	qcom_early_smc(QCOM_SCM_FAST_FID(QCOM_SCM_SVC_INFO,
					 QCOM_SCM_INFO_IS_CALL_AVAIL),
		       1, query, 0, &res);

	return res.a0 == 0 && res.a1 > 0;
}

static void qcom_early_disable_dload_and_sdi(void)
{
	struct arm_smccc_res res;

	if (qcom_early_scm_avail(QCOM_SCM_SVC_BOOT,
				 QCOM_SCM_BOOT_SET_DLOAD_MODE))
		qcom_early_smc(QCOM_SCM_FAST_FID(QCOM_SCM_SVC_BOOT,
						 QCOM_SCM_BOOT_SET_DLOAD_MODE),
			       2, 0, 0, &res);

	if (qcom_early_scm_avail(QCOM_SCM_SVC_BOOT, QCOM_SCM_BOOT_SDI_CONFIG))
		qcom_early_smc(QCOM_SCM_FAST_FID(QCOM_SCM_SVC_BOOT,
						 QCOM_SCM_BOOT_SDI_CONFIG),
			       2, 1, 0, &res);
}

void qcom_early_wdt_set_fastboot_cookie(void)
{
	if (!early_imem_base && !early_pon_wr_base)
		return;

	qcom_early_disable_dload_and_sdi();
	if (early_imem_base)
		writel(IMEM_MAGIC_BOOTLOADER,
		       early_imem_base + IMEM_RESTART_REASON_OFF);
	dsb(sy);
}
EXPORT_SYMBOL_GPL(qcom_early_wdt_set_fastboot_cookie);

void qcom_early_wdt_pet(void)
{
	if (atomic_read(&early_wdt_active) && early_wdt_base)
		writel_relaxed(1, early_wdt_base + WDT_RST);
}

bool qcom_early_wdt_begin_handoff(struct device_node *np)
{
	if (!atomic_read(&early_wdt_active) || np != early_wdt_node)
		return false;

	qcom_early_wdt_pet();
	if (early_wdt_irq > 0) {
		free_irq(early_wdt_irq, &early_wdt_active);
		early_wdt_irq = 0;
	}

	return true;
}

void qcom_early_wdt_finish_handoff(void)
{
	if (!atomic_xchg(&early_wdt_active, 0))
		return;

	of_node_put(early_wdt_node);
	early_wdt_node = NULL;
	if (early_wdt_base) {
		iounmap(early_wdt_base);
		early_wdt_base = NULL;
	}
	ramoops_boot_trace("EARLY_WDT handoff\n");
	qcom_early_wdt_complete_boot();
}

static void qcom_clear_bootloader_mode(void)
{
	if (early_pon_wr_base) {
		int ret;

		/* The PON driver shares this APID with both key IRQs. */
		ret = qcom_pon_clear_bootloader_mode();
		if (ret == -ENODEV)
			ret = qcom_early_pon_update_bits(PON_SOFT_RB_SPARE,
							 PON_GEN2_REASON_MASK, 0);
		if (ret)
			pr_err("qcom-early-wdt: failed to clear bootloader mode: %d\n", ret);
	}
	if (early_imem_base)
		writel(0, early_imem_base + IMEM_RESTART_REASON_OFF);
	dsb(sy);
}

static void qcom_bootloader_hold_end(struct work_struct *work)
{
	if (!panic_in_progress())
		qcom_clear_bootloader_mode();
}

static DECLARE_DELAYED_WORK(bootloader_hold_work, qcom_bootloader_hold_end);

void qcom_early_wdt_complete_boot(void)
{
	if (atomic_dec_if_positive(&boot_pending))
		return;

	if (bootloader_hold_ms) {
		ramoops_boot_progress("holding bootloader mode for %u ms\n",
				      bootloader_hold_ms);
		schedule_delayed_work(&bootloader_hold_work,
				      msecs_to_jiffies(bootloader_hold_ms));
		return;
	}

	qcom_clear_bootloader_mode();
}

void qcom_early_wdt_cancel_boot_rescue(void)
{
	if (atomic_cmpxchg(&boot_rescue, BOOT_RESCUE_ARMED, BOOT_RESCUE_IDLE) ==
	    BOOT_RESCUE_ARMED)
		pr_info("qcom-early-wdt: userspace alive, boot rescue disarmed\n");
}
EXPORT_SYMBOL_GPL(qcom_early_wdt_cancel_boot_rescue);

bool qcom_early_wdt_expire_boot_rescue(void)
{
	unsigned int timeout = READ_ONCE(boot_rescue_sec);

	if (!timeout || atomic_read(&boot_rescue) != BOOT_RESCUE_ARMED ||
	    ktime_get_boottime_seconds() < timeout)
		return false;

	return atomic_cmpxchg(&boot_rescue, BOOT_RESCUE_ARMED, BOOT_RESCUE_EXPIRED) ==
	       BOOT_RESCUE_ARMED;
}

static void qcom_early_wdt_show_init(void)
{
	struct task_struct *task;

	guard(rcu)();
	task = find_task_by_pid_ns(1, &init_pid_ns);
	if (!task || task == current)
		return;

	pr_emerg("qcom-early-wdt: pid 1 (%s) state=%c cpu=%d\n",
		 task->comm, task_state_to_char(task), task_cpu(task));
	/* ARM64 can unwind another task only while it is off the CPU. */
	if (!task_curr(task))
		show_stack(task, NULL, KERN_EMERG);
}

static int qcom_early_wdt_panic_notify(struct notifier_block *nb,
				       unsigned long action, void *data)
{
	ramoops_reset_trace("panic", action);
	qcom_early_wdt_pet();
	reboot_mode = REBOOT_WARM;
	qcom_early_pon_arm_fastboot();
	qcom_early_wdt_set_fastboot_cookie();

	if (atomic_read(&boot_pending) || atomic_read(&boot_rescue) == BOOT_RESCUE_EXPIRED)
		qcom_early_wdt_show_init();
	if (atomic_read(&boot_rescue) == BOOT_RESCUE_EXPIRED)
		show_state_filter(TASK_UNINTERRUPTIBLE);

	ramoops_boot_trace("!!! PANIC: %s\n",
			   data ? (const char *)data : "unknown");
	return NOTIFY_DONE;
}

static struct notifier_block qcom_early_wdt_panic_nb = {
	.notifier_call = qcom_early_wdt_panic_notify,
	.priority = INT_MAX,
};

static int qcom_reboot_trace(struct notifier_block *nb, unsigned long action, void *data)
{
	ramoops_reset_trace("prepare", action);
	/* Drop stale markers before the reboot-mode drivers set a new target. */
	if (bootloader_hold_ms && cancel_delayed_work_sync(&bootloader_hold_work))
		qcom_clear_bootloader_mode();
	return NOTIFY_DONE;
}

static int qcom_restart_trace(struct notifier_block *nb, unsigned long mode, void *data)
{
	ramoops_reset_trace("restart", mode);
	return NOTIFY_DONE;
}

static struct notifier_block qcom_reboot_nb = {
	.notifier_call = qcom_reboot_trace,
	.priority = INT_MAX,
};

static struct notifier_block qcom_restart_nb = {
	.notifier_call = qcom_restart_trace,
	.priority = INT_MAX,
};

static irqreturn_t qcom_early_wdt_bark_isr(int irq, void *dev_id)
{
	if (early_wdt_base) {
		writel(1, early_wdt_base + WDT_RST);
		ramoops_boot_trace("!!! EARLY_WDT_BARK sts=0x%08x\n",
				   readl(early_wdt_base + WDT_STS));
	} else {
		ramoops_boot_trace("!!! EARLY_WDT_BARK\n");
	}

	pr_emerg("qcom-early-wdt: APSS WDT bark after %us stall\n",
		 EARLY_WDT_BARK_SEC);
	panic("qcom-early-wdt: early boot stall");
	return IRQ_HANDLED;
}

static void qcom_early_wdt_arm(void)
{
	int ret;

	early_wdt_irq = irq_of_parse_and_map(early_wdt_node, 0);
	if (early_wdt_irq > 0) {
		ret = request_irq(early_wdt_irq, qcom_early_wdt_bark_isr,
				  IRQF_NO_THREAD, "early_wdt_bark",
				  &early_wdt_active);
		if (ret)
			early_wdt_irq = 0;
	}

	writel_relaxed(0, early_wdt_base + WDT_EN);
	writel_relaxed(1, early_wdt_base + WDT_RST);
	writel_relaxed(EARLY_WDT_BARK_SEC * WDT_SLEEP_CLK_HZ,
		       early_wdt_base + WDT_BARK_TIME);
	writel_relaxed(EARLY_WDT_BITE_SEC * WDT_SLEEP_CLK_HZ,
		       early_wdt_base + WDT_BITE_TIME);
	writel_relaxed(1, early_wdt_base + WDT_EN);
	/* Finish programming both deadlines before publishing ownership. */
	mb();
}

void qcom_early_wdt_abort_handoff(void)
{
	qcom_early_wdt_arm();
	ramoops_boot_trace("EARLY_WDT handoff aborted irq=%d\n", early_wdt_irq);
}

static int __init qcom_early_wdt_init(void)
{
	struct device_node *np __free(device_node) = NULL;
	struct device_node *imem_np __free(device_node) = NULL;

	if (!oneplus_sm8150_machine())
		return 0;

	np = of_find_compatible_node(NULL, NULL, "qcom,apss-wdt-sm8150");
	if (!np || !of_device_is_available(np))
		return 0;

	early_wdt_base = of_iomap(np, 0);
	if (!early_wdt_base)
		return -ENOMEM;

	ramoops_boot_trace("BOOT kernel=%s\n", init_utsname()->release);
	if (!of_property_read_bool(np, "qcom,auto-start")) {
		/* Stop a timer inherited from ABL before the regular probe. */
		writel(0, early_wdt_base + WDT_EN);
		ramoops_boot_trace("EARLY_WDT stopped en=%#x\n",
				   readl(early_wdt_base + WDT_EN));
		iounmap(early_wdt_base);
		early_wdt_base = NULL;
	}

	imem_np = of_find_compatible_node(NULL, NULL, "qcom,sm8150-imem");
	if (imem_np && of_device_is_available(imem_np))
		early_imem_base = of_iomap(imem_np, 0);

	ramoops_boot_trace("EARLY_WDT pre_smc\n");
	qcom_early_disable_dload_and_sdi();
	if (early_imem_base) {
		writel(IMEM_MAGIC_BOOTLOADER,
		       early_imem_base + IMEM_RESTART_REASON_OFF);
		dsb(sy);
	}
	qcom_early_pon_init();
	atomic_notifier_chain_register(&panic_notifier_list,
				       &qcom_early_wdt_panic_nb);
	register_reboot_notifier(&qcom_reboot_nb);
	register_restart_handler(&qcom_restart_nb);

	/* Wait for init exec and, if armed, watchdog handoff. */
	atomic_set(&boot_pending, 1);
	if (!early_wdt_base)
		return 0;

	early_wdt_node = of_node_get(np);
	qcom_early_wdt_arm();
	atomic_inc(&boot_pending);
	atomic_set(&early_wdt_active, 1);
	if (boot_rescue_sec)
		atomic_set(&boot_rescue, BOOT_RESCUE_ARMED);

	ramoops_boot_trace("EARLY_WDT armed bark=%us bite=%us irq=%d rescue=%us\n",
			   EARLY_WDT_BARK_SEC, EARLY_WDT_BITE_SEC,
			   early_wdt_irq, boot_rescue_sec);
	return 0;
}
early_initcall(qcom_early_wdt_init);
