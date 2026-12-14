// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2017-18 Linaro Limited

#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/oneplus/guacamole.h>
#include <linux/platform_device.h>
#include <linux/pstore_ram.h>
#include <linux/qcom_early_wdt.h>
#include <linux/reboot.h>
#include <linux/reboot-mode.h>
#include <linux/regmap.h>
#include <linux/string.h>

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
	struct reboot_mode_driver reboot_mode;
	struct notifier_block reboot_nb;
	long reason_shift;
	u32 bootloader_magic;
	bool system_reset;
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
		} else if (reboot_mode == REBOOT_WARM || oops_in_progress ||
			   (cmd && !strcmp(cmd, "bootloader"))) {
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
