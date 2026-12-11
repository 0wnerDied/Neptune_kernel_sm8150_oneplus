// SPDX-License-Identifier: GPL-2.0-only

#include <linux/arm-smccc.h>
#include <linux/atomic.h>
#include <linux/cleanup.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/panic.h>
#include <linux/pstore_ram.h>
#include <linux/qcom_early_wdt.h>
#include <linux/reboot.h>
#include <linux/sched/debug.h>
#include <linux/timekeeping.h>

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

#define QCOM_SCM_SVC_BOOT		0x01U
#define QCOM_SCM_BOOT_SDI_CONFIG	0x09U
#define QCOM_SCM_BOOT_SET_DLOAD_MODE	0x10U
#define QCOM_SCM_SVC_INFO		0x06U
#define QCOM_SCM_INFO_IS_CALL_AVAIL	0x01U
#define QCOM_SCM_INTERRUPTED		1UL

#define QCOM_SCM_FAST_FID(svc, cmd) \
	ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL, ARM_SMCCC_SMC_64, \
			   ARM_SMCCC_OWNER_SIP, ((svc) << 8) | (cmd))

static unsigned int boot_rescue_sec;
module_param(boot_rescue_sec, uint, 0644);

static void __iomem *early_wdt_base;
static void __iomem *early_imem_base;
static int early_wdt_irq;
static atomic_t early_wdt_active = ATOMIC_INIT(0);
static atomic_t boot_rescue_armed = ATOMIC_INIT(0);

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
	if (!early_imem_base)
		return;

	qcom_early_disable_dload_and_sdi();
	writel(IMEM_MAGIC_BOOTLOADER, early_imem_base + IMEM_RESTART_REASON_OFF);
	dsb(sy);
}

void qcom_early_wdt_pet(void)
{
	if (atomic_read(&early_wdt_active) && early_wdt_base)
		writel_relaxed(1, early_wdt_base + WDT_RST);
}

void qcom_early_wdt_handoff(void)
{
	if (!atomic_xchg(&early_wdt_active, 0))
		return;

	if (early_wdt_irq > 0) {
		free_irq(early_wdt_irq, &early_wdt_active);
		early_wdt_irq = 0;
	}

	if (early_wdt_base) {
		iounmap(early_wdt_base);
		early_wdt_base = NULL;
	}
}

void qcom_early_wdt_cancel_boot_rescue(void)
{
	if (atomic_xchg(&boot_rescue_armed, 0))
		pr_info("qcom-early-wdt: userspace alive, boot rescue disarmed\n");
}

bool qcom_early_wdt_userspace_stalled(void)
{
	if (!atomic_read(&boot_rescue_armed) || !boot_rescue_sec)
		return false;

	return ktime_get_boottime_seconds() >= boot_rescue_sec;
}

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
	qcom_early_wdt_set_fastboot_cookie();
	reboot_mode = REBOOT_WARM;
	panic("qcom-early-wdt: early boot stall");
	return IRQ_HANDLED;
}

static int __init qcom_early_wdt_init(void)
{
	struct device_node *np __free(device_node) = NULL;
	struct device_node *imem_np __free(device_node) = NULL;
	int ret;

	if (!of_machine_is_compatible("qcom,sm8150"))
		return 0;

	np = of_find_compatible_node(NULL, NULL, "qcom,apss-wdt-sm8150");
	if (!np || !of_device_is_available(np))
		return 0;

	early_wdt_base = of_iomap(np, 0);
	if (!early_wdt_base)
		return -ENOMEM;

	imem_np = of_find_compatible_node(NULL, NULL, "qcom,sm8150-imem");
	if (imem_np && of_device_is_available(imem_np))
		early_imem_base = of_iomap(imem_np, 0);

	ramoops_boot_trace("EARLY_WDT pre_smc\n");
	qcom_early_disable_dload_and_sdi();

	early_wdt_irq = irq_of_parse_and_map(np, 0);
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
	mb();

	atomic_set(&early_wdt_active, 1);
	if (boot_rescue_sec)
		atomic_set(&boot_rescue_armed, 1);

	ramoops_boot_trace("EARLY_WDT armed bark=%us bite=%us irq=%d rescue=%us\n",
			   EARLY_WDT_BARK_SEC, EARLY_WDT_BITE_SEC,
			   early_wdt_irq, boot_rescue_sec);
	return 0;
}
early_initcall(qcom_early_wdt_init);
