// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2017-18 Linaro Limited
// Copyright (c) 2012-2020, The Linux Foundation. All rights reserved.
// Copyright (c) 2022 Qualcomm Innovation Center, Inc. All rights reserved.

#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/find.h>
#include <linux/input.h>
#include <linux/kernel.h>
#include <linux/kobject.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/oneplus/sm8150.h>
#include <linux/platform_device.h>
#include <linux/pstore_ram.h>
#include <linux/qcom_early_wdt.h>
#include <linux/reboot.h>
#include <linux/reboot-mode.h>
#include <linux/regmap.h>
#include <linux/spmi.h>
#include <linux/string.h>
#include <linux/sysctl.h>
#include <linux/oneplus/sm8150.h>

#define PON_KPDPWR_S2_CTL2		0x43
#define PON_RESIN_S2_CTL2		0x47
#define PON_KPDPWR_RESIN_S2_CTL2	0x4b
#define PON_PMIC_WD_RESET_S1_TIMER	0x54
#define PON_PS_HOLD_RST_CTL		0x5a
#define PON_PS_HOLD_RST_CTL2		0x5b
#define PON_S3_SRC			0x74
#define PON_SOFT_RB_SPARE		0x8f
#define PON_GEN2_REASON1		0xc0
#define PON_GEN2_S3_RESET_REASON	0xca

#define PON_RESET_EN			BIT(7)
#define PON_POWER_OFF_MASK		0x0f
#define PON_POWER_OFF_WARM_RESET	0x01
#define PON_POWER_OFF_SHUTDOWN		0x04
#define PON_POWER_OFF_HARD_RESET	0x07
#define PON_S3_SRC_MASK			GENMASK(1, 0)

#define GEN1_REASON_SHIFT		2
#define GEN2_REASON_SHIFT		1

#define NO_REASON_SHIFT			0

struct qcom_pon {
	struct device *dev;
	struct regmap *regmap;
	u32 baseaddr;
	struct input_dev *keys;
	struct reboot_mode_driver reboot_mode;
	struct notifier_block reboot_nb;
	long reason_shift;
	u32 bootloader_magic;
	bool system_reset;
	u8 reasons[PON_GEN2_S3_RESET_REASON - PON_GEN2_REASON1 + 1];
	u8 poff_base;
	u16 poff_reason;
	struct ctl_table_header *reason_sysctl;
	struct kobject *reason_kobj;
};

/* Serialize access to the system PON and its PS_HOLD sequence. */
static DEFINE_MUTEX(qcom_pon_lock);
static struct qcom_pon *qcom_pon_dev;

static void qcom_pon_disable_key_s2_reset(struct qcom_pon *pon)
{
	static const u8 regs[] = {
		PON_KPDPWR_S2_CTL2, PON_RESIN_S2_CTL2, PON_KPDPWR_RESIN_S2_CTL2,
	};
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		ret = regmap_clear_bits(pon->regmap, pon->baseaddr + regs[i],
					PON_RESET_EN);
		if (ret)
			dev_err(pon->dev, "failed to disable key reset at %#x: %d\n",
				regs[i], ret);
	}
}

static void qcom_pon_configure_s3_source(struct qcom_pon *pon)
{
	static const char * const sources[] = {
		"kpdpwr", "resin", "kpdpwr-and-resin", "kpdpwr-or-resin",
	};
	struct device_node *node = pon->dev->of_node;
	const char *source;
	int ret;

	if (!of_property_present(node, "qcom,s3-src"))
		return;

	ret = of_property_read_string(node, "qcom,s3-src", &source);
	if (!ret)
		ret = match_string(sources, ARRAY_SIZE(sources), source);
	if (ret < 0) {
		dev_warn(pon->dev, "invalid S3 reset source: %d\n", ret);
		return;
	}

	/* ABL may have already programmed this write-once register. */
	ret = regmap_update_bits(pon->regmap, pon->baseaddr + PON_S3_SRC,
				 PON_S3_SRC_MASK, ret);
	if (ret)
		dev_warn(pon->dev, "failed to set S3 reset source: %d\n", ret);
}

static int qcom_pon_update_reset_bits(struct qcom_pon *pon, u8 reg,
				      unsigned int mask, unsigned int val)
{
	unsigned int addr = pon->baseaddr + reg;
	int ret;

	ret = regmap_update_bits(pon->regmap, addr, mask, val);
	if (pon->system_reset && (ret == -EIO || ret == -ETIMEDOUT))
		ret = regmap_update_bits(pon->regmap, addr, mask, val);

	return ret;
}

static int qcom_pon_set_ps_hold_type(struct qcom_pon *pon, u8 type)
{
	unsigned int ctl;
	int ret, enable_ret;

	/* Leave PS_HOLD armed if the early watchdog already selected this mode. */
	ret = regmap_read(pon->regmap, pon->baseaddr + PON_PS_HOLD_RST_CTL, &ctl);
	if (!ret && (ctl & PON_POWER_OFF_MASK) == type)
		goto enable;

	ret = qcom_pon_update_reset_bits(pon, PON_PS_HOLD_RST_CTL2, PON_RESET_EN, 0);
	if (ret)
		return ret;

	/* Wait 10 PMIC sleep clock cycles (~305 us) plus 50% margin. */
	udelay(500);

	ret = qcom_pon_update_reset_bits(pon, PON_PS_HOLD_RST_CTL,
					 PON_POWER_OFF_MASK, type);
enable:
	enable_ret = qcom_pon_update_reset_bits(pon, PON_PS_HOLD_RST_CTL2,
						PON_RESET_EN, PON_RESET_EN);

	return ret ?: enable_ret;
}

static int qcom_pon_reboot_mode_write(struct reboot_mode_driver *reboot,
				      unsigned int magic)
{
	struct qcom_pon *pon = container_of
			(reboot, struct qcom_pon, reboot_mode);
	int ret;

	ret = qcom_pon_update_reset_bits(pon, PON_SOFT_RB_SPARE,
					 GENMASK(7, pon->reason_shift),
					 magic << pon->reason_shift);
	if (ret < 0)
		dev_err(pon->dev, "update reboot mode bits failed\n");

	return ret;
}

static bool qcom_pon_is_abnormal_restart(const char *cmd)
{
	if (!cmd)
		return false;

	return strstr(cmd, "failed") || strstr(cmd, "fatal") ||
	       strstr(cmd, "panic") || strstr(cmd, "rescue") ||
	       strstr(cmd, "watchdog") || strstr(cmd, "abort");
}

static int qcom_pon_reboot_notify(struct notifier_block *nb,
				  unsigned long action, void *data)
{
	struct qcom_pon *pon = container_of(nb, struct qcom_pon, reboot_nb);
	const char *cmd = data;
	int ret = 0;

	guard(mutex)(&qcom_pon_lock);

	if (action == SYS_HALT || action == SYS_POWER_OFF) {
		ret = qcom_pon_set_ps_hold_type(pon, PON_POWER_OFF_SHUTDOWN);
	} else if (action == SYS_RESTART) {
		bool bootloader = cmd && !strcmp(cmd, "bootloader");

		if (qcom_pon_is_abnormal_restart(cmd)) {
			dev_emerg(pon->dev,
				  "abnormal restart '%s': warm reset to fastboot\n",
				  cmd);
			if (pon->reason_shift != NO_REASON_SHIFT)
				qcom_pon_reboot_mode_write(&pon->reboot_mode,
							   pon->bootloader_magic);
			qcom_early_wdt_set_fastboot_cookie();
			reboot_mode = REBOOT_WARM;
			ret = qcom_pon_set_ps_hold_type(pon,
							PON_POWER_OFF_WARM_RESET);
		} else if (reboot_mode == REBOOT_WARM || oops_in_progress || bootloader) {
			/* Use the SCM PS_HOLD path that preserves the PON mode. */
			if (bootloader && oneplus_sm8150_machine())
				reboot_mode = REBOOT_WARM;
			ret = qcom_pon_set_ps_hold_type(pon,
							PON_POWER_OFF_WARM_RESET);
		} else {
			ret = qcom_pon_set_ps_hold_type(pon,
							PON_POWER_OFF_HARD_RESET);
		}
	}

	if (ret)
		dev_err(pon->dev, "failed to configure PS_HOLD reset: %d\n", ret);
	return NOTIFY_DONE;
}

void qcom_pon_set_bootloader_mode(void)
{
	guard(mutex)(&qcom_pon_lock);
	if (qcom_pon_dev)
		qcom_pon_reboot_mode_write(&qcom_pon_dev->reboot_mode,
					   qcom_pon_dev->bootloader_magic);
}
EXPORT_SYMBOL_GPL(qcom_pon_set_bootloader_mode);

int qcom_pon_clear_bootloader_mode(void)
{
	guard(mutex)(&qcom_pon_lock);
	if (!qcom_pon_dev)
		return -ENODEV;

	return qcom_pon_reboot_mode_write(&qcom_pon_dev->reboot_mode, 0);
}

static void qcom_pon_unregister_system_reset(void *data)
{
	guard(mutex)(&qcom_pon_lock);
	if (qcom_pon_dev == data)
		qcom_pon_dev = NULL;
}

static int qcom_pon_boot_reason;
static int qcom_pon_cold_boot;
static const struct ctl_table qcom_pon_sysctls[] = {
	{
		.procname	= "boot_reason",
		.data		= &qcom_pon_boot_reason,
		.maxlen		= sizeof(int),
		.mode		= 0444,
		.proc_handler	= proc_dointvec,
	},
	{
		.procname	= "cold_boot",
		.data		= &qcom_pon_cold_boot,
		.maxlen		= sizeof(int),
		.mode		= 0444,
		.proc_handler	= proc_dointvec,
	},
};

static struct qcom_pon *qcom_pon_sources[SPMI_MAX_SLAVE_ID];

static const char * const qcom_pon_names[] = {
	[0] = "Triggered from Hard Reset",
	[1] = "Triggered from SMPL (Sudden Momentary Power Loss)",
	[2] = "Triggered from RTC (RTC Alarm Expiry)",
	[3] = "Triggered from DC (DC Charger Insertion)",
	[4] = "Triggered from USB (USB Charger Insertion)",
	[5] = "Triggered from PON1 (Secondary PMIC)",
	[6] = "Triggered from CBL (External Power Supply)",
	[7] = "Triggered from KPD (Power Key Press)",
};

static const char * const qcom_poff_names[] = {
	[0] = "Triggered from SOFT (Software)",
	[1] = "Triggered from PS_HOLD (PS_HOLD/MSM Controlled Shutdown)",
	[2] = "Triggered from PMIC_WD (PMIC Watchdog)",
	[3] = "Triggered from GP1 (Keypad_Reset1)",
	[4] = "Triggered from GP2 (Keypad_Reset2)",
	[5] = "Triggered from KPDPWR_AND_RESIN (Power Key and Reset Line)",
	[6] = "Triggered from RESIN_N (Reset Line/Volume Down Key)",
	[7] = "Triggered from KPDPWR_N (Long Power Key Hold)",
	[11] = "Triggered from CHARGER (Charger ENUM_TIMER, BOOT_DONE)",
	[12] = "Triggered from TFT (Thermal Fault Tolerance)",
	[13] = "Triggered from UVLO (Under Voltage Lock Out)",
	[14] = "Triggered from OTST3 (Over Temperature)",
	[15] = "Triggered from STAGE3 (Stage 3 Reset)",
	[16] = "Triggered from GP_FAULT0",
	[17] = "Triggered from GP_FAULT1",
	[18] = "Triggered from GP_FAULT2",
	[19] = "Triggered from GP_FAULT3",
	[20] = "Triggered from MBG_FAULT",
	[21] = "Triggered from OVLO (Over Voltage Lock Out)",
	[22] = "Triggered from UVLO (Under Voltage Lock Out)",
	[23] = "Triggered from AVDD_RB",
	[27] = "Triggered from FAULT_FAULT_N",
	[28] = "Triggered from FAULT_PBS_WATCHDOG_TO",
	[29] = "Triggered from FAULT_PBS_NACK",
	[30] = "Triggered from FAULT_RESTART_PON",
	[31] = "Triggered from OTST3 (Over Temperature)",
	[36] = "Triggered from S3_RESET_FAULT_N",
	[37] = "Triggered from S3_RESET_PBS_WATCHDOG_TO",
	[38] = "Triggered from S3_RESET_PBS_NACK",
	[39] = "Triggered from S3_RESET_KPDPWR_ANDOR_RESIN",
	[42] = "Triggered from RAW_XVDD_RB_OCCURRED",
	[43] = "Triggered from RAW_DVDD_RB_OCCURRED",
	[44] = "Triggered from IMMEDIATE_XVDD_SHUTDOWN S2 Reset",
};

static int qcom_pon_legend(char *buf, const char *title,
			   const char * const *names, int count)
{
	int len = sysfs_emit(buf, "%s :\n", title);

	for (int i = 0; i < count; i++)
		len += sysfs_emit_at(buf, len, "[%d] : %s\n", i, names[i] ?: "N/A");
	return len;
}

static ssize_t pwron_reason_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	const char *boot = qcom_pon_cold_boot ? "cold" : "warm";
	int len = qcom_pon_legend(buf, "qpnp_pon_reason", qcom_pon_names,
				  ARRAY_SIZE(qcom_pon_names));

	guard(mutex)(&qcom_pon_lock);
	for (int sid = 0; sid < ARRAY_SIZE(qcom_pon_sources); sid++) {
		struct qcom_pon *pon = qcom_pon_sources[sid];
		unsigned long bits;
		int bit;

		if (!pon)
			continue;

		bits = pon->reasons[0];
		len += sysfs_emit_at(buf, len,
				     "PMIC@SID%d PON_REASON1 regs :[0x%lx] and Power-on reason: ",
				     sid, bits);
		if (!bits) {
			len += sysfs_emit_at(buf, len, "Unknown and '%s' boot\n", boot);
			continue;
		}

		len += sysfs_emit_at(buf, len, "'%s' boot and ", boot);
		for_each_set_bit(bit, &bits, ARRAY_SIZE(qcom_pon_names))
			len += sysfs_emit_at(buf, len, "[%d] ", bit);
		len += sysfs_emit_at(buf, len, "\n");
	}
	return len;
}

static struct kobj_attribute pwron_reason_attr = __ATTR_RO(pwron_reason);

static ssize_t pwroff_reason_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	int len = qcom_pon_legend(buf, "qpnp_poff_reason", qcom_poff_names,
				  ARRAY_SIZE(qcom_poff_names));

	guard(mutex)(&qcom_pon_lock);
	for (int sid = 0; sid < ARRAY_SIZE(qcom_pon_sources); sid++) {
		struct qcom_pon *pon = qcom_pon_sources[sid];

		if (!pon)
			continue;

		len += sysfs_emit_at(buf, len,
				     "PMIC@SID%d POFF_REASON regs :[0x%x] and Power-off reason: ",
				     sid, pon->poff_reason);
		if (pon->poff_reason)
			len += sysfs_emit_at(buf, len, "[%d] ",
					     pon->poff_base + ffs(pon->poff_reason) - 1);
		else
			len += sysfs_emit_at(buf, len, "Unknown");
		len += sysfs_emit_at(buf, len, "\n");
	}
	return len;
}

static struct kobj_attribute pwroff_reason_attr = __ATTR_RO(pwroff_reason);

/* Report the boot-time latch snapshot, including simultaneous causes. */
static ssize_t raw_reasons_show(struct kobject *kobj, struct kobj_attribute *attr,
				char *buf)
{
	int len = 0;

	guard(mutex)(&qcom_pon_lock);
	for (int sid = 0; sid < ARRAY_SIZE(qcom_pon_sources); sid++) {
		const struct qcom_pon *pon = qcom_pon_sources[sid];

		if (pon)
			len += sysfs_emit_at(buf, len, "%d %*ph\n", sid,
					     (int)sizeof(pon->reasons), pon->reasons);
	}
	return len;
}

static struct kobj_attribute raw_reasons_attr = __ATTR_RO(raw_reasons);

static const struct attribute * const qcom_pon_reason_attrs[] = {
	&pwron_reason_attr.attr,
	&pwroff_reason_attr.attr,
	&raw_reasons_attr.attr,
	NULL,
};

static void qcom_pon_unregister_reasons(void *data)
{
	struct qcom_pon *pon = data;
	u8 sid = to_spmi_device(pon->dev->parent)->usid;

	kobject_del(pon->reason_kobj);
	kobject_put(pon->reason_kobj);
	unregister_sysctl_table(pon->reason_sysctl);

	guard(mutex)(&qcom_pon_lock);
	qcom_pon_sources[sid] = NULL;
}

static int qcom_pon_register_reasons(struct qcom_pon *pon, const u8 *reason)
{
	u8 sid = to_spmi_device(pon->dev->parent)->usid;
	int ret;

	if (sid >= ARRAY_SIZE(qcom_pon_sources))
		return -EINVAL;

	memcpy(pon->reasons, reason, sizeof(pon->reasons));
	/* OFF_REASON selects the valid Gen2 bank in the vendor index space. */
	if (reason[7] & BIT(7)) {
		pon->poff_reason = reason[5];
	} else if (reason[7] & BIT(6)) {
		pon->poff_reason = reason[8] | reason[9] << 8;
		pon->poff_base = 16;
	} else if (reason[7] & BIT(5)) {
		pon->poff_reason = reason[10];
		pon->poff_base = 32;
	} else if (reason[7] & GENMASK(4, 2)) {
		pon->poff_reason = reason[7];
		pon->poff_base = 40;
	}

	scoped_guard(mutex, &qcom_pon_lock) {
		if (qcom_pon_sources[sid])
			return -EBUSY;
		qcom_pon_sources[sid] = pon;
	}

	ret = devm_add_action_or_reset(pon->dev, qcom_pon_unregister_reasons, pon);
	if (ret || !pon->system_reset || sid)
		return ret;

	/* Android numbers boot sources from one, including RTC at three. */
	qcom_pon_boot_reason = ffs(pon->reasons[0]);
	qcom_pon_cold_boot = !reason[2];
	pon->reason_sysctl = register_sysctl("kernel", qcom_pon_sysctls);
	if (IS_ENABLED(CONFIG_SYSCTL) && !pon->reason_sysctl)
		dev_warn(pon->dev, "failed to register boot reason sysctls\n");

	pon->reason_kobj = kobject_create_and_add("pwr_on_off_reason", NULL);
	if (!pon->reason_kobj)
		return -ENOMEM;

	ret = sysfs_create_files(pon->reason_kobj, qcom_pon_reason_attrs);
	if (ret) {
		kobject_put(pon->reason_kobj);
		pon->reason_kobj = NULL;
	}
	return ret;
}

static void qcom_pon_log_reset_reasons(struct qcom_pon *pon)
{
	u8 reason[PON_GEN2_S3_RESET_REASON - PON_GEN2_REASON1 + 1];
	int ret;

	/* Keep the inherited Gen2 latches intact for the next reader. */
	ret = regmap_bulk_read(pon->regmap, pon->baseaddr + PON_GEN2_REASON1,
			       reason, sizeof(reason));
	if (ret) {
		dev_warn(pon->dev, "cannot read PMIC reset reasons: %d\n", ret);
		return;
	}

	if (IS_BUILTIN(CONFIG_POWER_RESET_QCOM_PON))
		ramoops_boot_trace("PMIC PON c0-ca=%*ph %s\n", (int)sizeof(reason),
				   reason, dev_name(pon->dev->parent));

	dev_info(pon->dev, "PMIC on=%#x warm=%#x off=%#x poff=%#x fault=%#x s3=%#x\n",
		 reason[0], reason[2], reason[7], reason[5],
		 reason[8] | reason[9] << 8, reason[10]);

	ret = qcom_pon_register_reasons(pon, reason);
	if (ret)
		dev_warn(pon->dev, "failed to publish reset reasons: %d\n", ret);
}

/* The PON owns the input device for the lifetime of both key IRQs. */
struct input_dev *oneplus_sm8150_pon_input(struct device *parent)
{
	guard(mutex)(&qcom_pon_lock);
	if (!qcom_pon_dev || qcom_pon_dev->dev != parent)
		return NULL;

	return qcom_pon_dev->keys;
}
EXPORT_SYMBOL_GPL(oneplus_sm8150_pon_input);

static int qcom_pon_register_keys(struct qcom_pon *pon)
{
	struct input_dev *keys;

	keys = devm_input_allocate_device(pon->dev);
	if (!keys)
		return -ENOMEM;

	keys->name = "qpnp_pon";
	keys->phys = "qpnp_pon/input0";
	input_set_capability(keys, EV_KEY, KEY_POWER);
	input_set_capability(keys, EV_KEY, KEY_VOLUMEDOWN);
	pon->keys = keys;

	return input_register_device(keys);
}

static int qcom_pon_probe(struct platform_device *pdev)
{
	struct qcom_pon *pon;
	long reason_shift;
	int error;

	pon = devm_kzalloc(&pdev->dev, sizeof(*pon), GFP_KERNEL);
	if (!pon)
		return -ENOMEM;

	pon->dev = &pdev->dev;
	pon->system_reset = of_device_is_compatible(pdev->dev.of_node, "qcom,pm8998-pon") &&
			    of_property_read_bool(pdev->dev.of_node, "qcom,system-reset");

	pon->regmap = dev_get_regmap(pdev->dev.parent, NULL);
	if (!pon->regmap) {
		dev_err(&pdev->dev, "failed to locate regmap\n");
		return -ENODEV;
	}

	error = of_property_read_u32(pdev->dev.of_node, "reg",
				     &pon->baseaddr);
	if (error)
		return error;

	/* The companion PMICs only supply Gen2 reset reasons. */
	if (oneplus_sm8150_machine() &&
	    (of_device_is_compatible(pdev->dev.parent->of_node, "qcom,pm8150b") ||
	     of_device_is_compatible(pdev->dev.parent->of_node, "qcom,pm8150l"))) {
		qcom_pon_log_reset_reasons(pon);
		return 0;
	}

	reason_shift = (long)of_device_get_match_data(&pdev->dev);
	pon->bootloader_magic = 0x2;
	of_property_read_u32(pdev->dev.of_node, "mode-bootloader",
			     &pon->bootloader_magic);

	if (reason_shift != NO_REASON_SHIFT) {
		pon->reboot_mode.dev = &pdev->dev;
		pon->reason_shift = reason_shift;
		pon->reboot_mode.write = qcom_pon_reboot_mode_write;
		error = devm_reboot_mode_register(&pdev->dev, &pon->reboot_mode);
		if (error) {
			dev_err(&pdev->dev, "can't register reboot mode\n");
			return error;
		}
	}

	if (pon->system_reset) {
		u8 wd[4];

		if (IS_REACHABLE(CONFIG_INPUT) && IS_ENABLED(CONFIG_INPUT_PM8941_PWRKEY) &&
		    oneplus_op7_pro_machine()) {
			error = qcom_pon_register_keys(pon);
			if (error)
				return dev_err_probe(pon->dev, error, "PON key setup failed\n");
		}

		if (oneplus_sm8150_machine())
			qcom_pon_log_reset_reasons(pon);

		/* The PMIC watchdog runs independently of the APSS timer. */
		error = regmap_bulk_read(pon->regmap,
					 pon->baseaddr + PON_PMIC_WD_RESET_S1_TIMER,
					 wd, sizeof(wd));
		if (!error && IS_BUILTIN(CONFIG_POWER_RESET_QCOM_PON) &&
		    oneplus_sm8150_machine())
			ramoops_boot_trace("PMIC WDT 54-57=%*ph\n", (int)sizeof(wd), wd);
		if (error)
			dev_warn(pon->dev, "cannot read PMIC watchdog: %d\n", error);
		else
			dev_info(pon->dev, "PMIC watchdog enabled=%u s1=%u s2=%u type=%#x\n",
				 !!(wd[3] & PON_RESET_EN), wd[0], wd[1],
				 (unsigned int)(wd[2] & PON_POWER_OFF_MASK));

		qcom_pon_configure_s3_source(pon);
		if (of_property_read_bool(pdev->dev.of_node, "qcom,disable-key-s2-reset"))
			qcom_pon_disable_key_s2_reset(pon);

		error = devm_add_action_or_reset(&pdev->dev,
						 qcom_pon_unregister_system_reset, pon);
		if (error)
			return error;

		guard(mutex)(&qcom_pon_lock);

		pon->reboot_nb.notifier_call = qcom_pon_reboot_notify;
		error = devm_register_reboot_notifier(&pdev->dev,
						      &pon->reboot_nb);
		if (error)
			return dev_err_probe(&pdev->dev, error,
					     "failed to register PON reboot notifier\n");

		error = qcom_pon_set_ps_hold_type(pon,
						  PON_POWER_OFF_WARM_RESET);
		if (error)
			dev_warn(&pdev->dev,
				 "failed to arm PS_HOLD warm reset: %d\n",
				 error);

		qcom_pon_dev = pon;
	}

	platform_set_drvdata(pdev, pon);
	return devm_of_platform_populate(&pdev->dev);
}

static const struct of_device_id qcom_pon_id_table[] = {
	{ .compatible = "qcom,pm8916-pon", .data = (void *)GEN1_REASON_SHIFT },
	{ .compatible = "qcom,pm8941-pon", .data = (void *)NO_REASON_SHIFT },
	{ .compatible = "qcom,pms405-pon", .data = (void *)GEN1_REASON_SHIFT },
	{ .compatible = "qcom,pm8998-pon", .data = (void *)GEN2_REASON_SHIFT },
	{ .compatible = "qcom,pmk8350-pon", .data = (void *)GEN2_REASON_SHIFT },
	{ .compatible = "" }
};
MODULE_DEVICE_TABLE(of, qcom_pon_id_table);

static struct platform_driver qcom_pon_driver = {
	.probe = qcom_pon_probe,
	.driver = {
		.name = "qcom-pon",
		.of_match_table = qcom_pon_id_table,
	},
};
module_platform_driver(qcom_pon_driver);

MODULE_DESCRIPTION("Qualcomm Power On driver");
MODULE_LICENSE("GPL v2");
