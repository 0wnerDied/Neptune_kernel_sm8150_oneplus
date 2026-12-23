// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm SM8150 secure processor
 * Copyright (c) 2016-2018, The Linux Foundation. All rights reserved.
 */

#include <linux/clk.h>
#include <linux/firmware/qcom/qcom_pas.h>
#include <linux/interrupt.h>
#include <linux/mfd/syscon.h>
#include <linux/nvmem-consumer.h>
#include <linux/of_reserved_mem.h>
#include <linux/oneplus/guacamole.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/soc/qcom/mdt_loader.h>
#include <linux/soc/qcom/qcom_aoss.h>

#include <dt-bindings/power/qcom,rpmhpd.h>

#include "qcom_common.h"
#include "qcom_subsys_modem.h"

#define SPSS_PAS_ID		14
#define SPSS_PROXY_MS		10000
#define SPSS_IRQ_STATUS		0x000
#define SPSS_IRQ_CLEAR		0x008
#define SPSS_IRQ_MASK		0x00c
#define SPSS_PBL_ERROR		0x020
#define SPSS_SPARE2		0xff8
#define SPSS_READY		BIT(24)
#define SPSS_PBL_DONE		BIT(25)
#define SPSS_IRQS		(SPSS_READY | SPSS_PBL_DONE)
#define SPSS_DUMP		0x44554d50
#define TCSR_EMULATION_TYPE	0x8004

struct qcom_spss {
	struct qcom_pas_context *pas;
	struct qcom_subsys_modem *subsys;
	struct platform_device *utils;
	struct qcom_rproc_glink glink;
	struct qcom_rproc_ssr ssr;
	struct qmp *qmp;
	struct clk *xo;
	struct dev_pm_domain_list *pds;
	struct delayed_work unvote;
	struct completion ready;
	const struct firmware *fw;
	const char *mode;
	void __iomem *base;
	void __iomem *debug;
	int irq;
	int boot_error;
};

static irqreturn_t spss_interrupt(int irq, void *data)
{
	struct rproc *rproc = data;
	struct qcom_spss *sp = rproc->priv;
	u32 status = readl(sp->base + SPSS_IRQ_STATUS) & SPSS_IRQS;
	u32 spare = readl(sp->base + SPSS_SPARE2);

	if (!status)
		return IRQ_NONE;

	writel(status, sp->base + SPSS_IRQ_CLEAR);
	if ((status & SPSS_PBL_DONE) && readl(sp->base + SPSS_PBL_ERROR)) {
		sp->boot_error = -EIO;
		complete(&sp->ready);
	} else if (status & SPSS_READY) {
		if (spare == SPSS_DUMP && READ_ONCE(rproc->state) == RPROC_RUNNING)
			rproc_report_crash(rproc, RPROC_WATCHDOG);
		if (spare)
			sp->boot_error = -EIO;
		complete(&sp->ready);
	}

	return IRQ_HANDLED;
}

static int spss_load_state(struct qcom_spss *sp, bool on)
{
	return qmp_send(sp->qmp, "{class: image, res: load_state, name: spss, val: %s}",
			on ? "on" : "off");
}

static void spss_drop_domains(struct qcom_spss *sp, unsigned int count)
{
	while (count) {
		struct device *pd = sp->pds->pd_devs[--count];

		dev_pm_genpd_set_performance_state(pd, 0);
		pm_runtime_put(pd);
	}
}

static void spss_unvote(struct work_struct *work)
{
	struct qcom_spss *sp = container_of(to_delayed_work(work), struct qcom_spss, unvote);

	clk_disable_unprepare(sp->xo);
	spss_drop_domains(sp, sp->pds->num_pds);
}

static int spss_load(struct rproc *rproc, const struct firmware *fw)
{
	struct qcom_spss *sp = rproc->priv;

	/* The offline subsystem and its utility nodes do not need PAS 14. */
	if (!qcom_pas_supported(SPSS_PAS_ID)) {
		dev_err(&rproc->dev, "PAS %u unavailable\n", SPSS_PAS_ID);
		return -ENODEV;
	}

	/* Keep the PAS transaction within the proxy vote in spss_start(). */
	sp->fw = fw;
	return 0;
}

static int spss_start(struct rproc *rproc)
{
	struct qcom_spss *sp = rproc->priv;
	const struct firmware *fw = sp->fw;
	unsigned int i;
	int ret;

	sp->fw = NULL;
	ret = spss_load_state(sp, true);
	if (ret)
		return ret;

	for (i = 0; i < sp->pds->num_pds; i++) {
		struct device *pd = sp->pds->pd_devs[i];

		ret = pm_runtime_resume_and_get(pd);
		if (ret < 0)
			goto drop_domains;
		ret = dev_pm_genpd_set_performance_state(pd, RPMH_REGULATOR_LEVEL_TURBO);
		if (ret) {
			pm_runtime_put(pd);
			goto drop_domains;
		}
	}

	ret = clk_prepare_enable(sp->xo);
	if (ret)
		goto drop_domains;

	ret = qcom_mdt_pas_load(sp->pas, fw, rproc->firmware, NULL);
	if (ret)
		goto release_metadata;

	reinit_completion(&sp->ready);
	sp->boot_error = 0;
	writel(SPSS_IRQS, sp->base + SPSS_IRQ_CLEAR);
	writel(~(u32)SPSS_IRQS, sp->base + SPSS_IRQ_MASK);
	enable_irq(sp->irq);

	ret = qcom_pas_prepare_and_auth_reset(sp->pas);
	if (ret)
		goto disable_irq;

	if (!wait_for_completion_timeout(&sp->ready, msecs_to_jiffies(SPSS_PROXY_MS)))
		ret = -ETIMEDOUT;
	else
		ret = sp->boot_error;
	if (ret) {
		if (qcom_pas_shutdown(SPSS_PAS_ID))
			dev_err(&rproc->dev, "PAS shutdown failed after boot failure\n");
		goto disable_irq;
	}

	qcom_pas_metadata_release(sp->pas);
	schedule_delayed_work(&sp->unvote, msecs_to_jiffies(SPSS_PROXY_MS));
	return 0;

disable_irq:
	disable_irq(sp->irq);
	writel(U32_MAX, sp->base + SPSS_IRQ_MASK);
release_metadata:
	qcom_pas_metadata_release(sp->pas);
	clk_disable_unprepare(sp->xo);
drop_domains:
	spss_drop_domains(sp, i);
	if (spss_load_state(sp, false))
		dev_warn(&rproc->dev, "failed to clear AOP load state\n");
	return ret;
}

static int spss_stop(struct rproc *rproc)
{
	struct qcom_spss *sp = rproc->priv;
	int ret;

	disable_irq(sp->irq);
	ret = qcom_pas_shutdown(SPSS_PAS_ID);
	if (ret) {
		enable_irq(sp->irq);
		return ret;
	}

	writel(U32_MAX, sp->base + SPSS_IRQ_MASK);
	flush_delayed_work(&sp->unvote);
	if (spss_load_state(sp, false))
		dev_warn(&rproc->dev, "failed to clear AOP load state\n");
	return 0;
}

static const struct rproc_ops spss_ops = {
	.load = spss_load,
	.start = spss_start,
	.stop = spss_stop,
};

static ssize_t firmware_name_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct rproc *rproc = dev_get_drvdata(dev);

	guard(mutex)(&rproc->lock);
	return sysfs_emit(buf, "%.*s\n", (int)strcspn(rproc->firmware, "."), rproc->firmware);
}
static DEVICE_ATTR_RO(firmware_name);

static ssize_t test_fuse_state_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct rproc *rproc = dev_get_drvdata(dev);
	struct qcom_spss *sp = rproc->priv;

	return sysfs_emit(buf, "%s", sp->mode);
}
static DEVICE_ATTR_RO(test_fuse_state);

static ssize_t spss_debug_reg_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct rproc *rproc = dev_get_drvdata(dev);
	struct qcom_spss *sp = rproc->priv;

	return sysfs_emit(buf, "val1 [0x%x] val2 [0x%x]",
			  readl(sp->debug), readl(sp->debug + sizeof(u32)));
}
static DEVICE_ATTR_RO(spss_debug_reg);

static struct attribute *spss_utils_attrs[] = {
	&dev_attr_firmware_name.attr,
	&dev_attr_test_fuse_state.attr,
	&dev_attr_spss_debug_reg.attr,
	NULL
};
ATTRIBUTE_GROUPS(spss_utils);

static int spss_register_utils(struct rproc *rproc)
{
	struct qcom_spss *sp = rproc->priv;
	struct platform_device *utils;
	int ret;

	/* Match the device path labelled by the vendor SP daemon policy. */
	utils = platform_device_alloc("soc:qcom,spss_utils", PLATFORM_DEVID_NONE);
	if (!utils)
		return -ENOMEM;

	utils->dev.parent = rproc->dev.parent->parent;
	utils->dev.groups = spss_utils_groups;
	platform_set_drvdata(utils, rproc);
	ret = platform_device_add(utils);
	if (ret)
		platform_device_put(utils);
	else
		sp->utils = utils;

	return ret;
}

static void spss_clear_pd_syscore(void *data)
{
	struct dev_pm_domain_list *pds = data;
	unsigned int i;

	for (i = 0; i < pds->num_pds; i++)
		dev_pm_syscore_device(pds->pd_devs[i], false);
}

static int spss_probe(struct platform_device *pdev)
{
	static const char * const modes[] = { "prod", "test", "test", "dev" };
	const struct dev_pm_domain_attach_data pd_data = {
		.pd_flags = PD_FLAG_NO_DEV_LINK,
	};
	struct device *dev = &pdev->dev;
	struct qcom_spss *sp;
	struct resource res;
	struct rproc *rproc;
	struct regmap *tcsr;
	char fw[sizeof("spss2p.mdt")];
	unsigned int i;
	int rev, ret;
	u32 emul, mode;

	if (!qcom_pas_is_available())
		return -EPROBE_DEFER;

	tcsr = syscon_regmap_lookup_by_phandle(dev->of_node, "qcom,tcsr");
	if (IS_ERR(tcsr))
		return PTR_ERR(tcsr);
	ret = regmap_read(tcsr, TCSR_EMULATION_TYPE, &emul);
	if (ret)
		return ret;
	if ((emul & GENMASK(1, 0)) && !(emul & BIT(2)))
		return -ENODEV;

	rev = guacamole_sm8150_revision();
	if (rev < 0)
		return dev_err_probe(dev, rev, "unknown SM8150 revision\n");
	ret = nvmem_cell_read_variable_le_u32(dev, "mode", &mode);
	if (ret)
		return dev_err_probe(dev, ret, "cannot read SPSS mode\n");
	if (mode >= ARRAY_SIZE(modes))
		return -EINVAL;
	snprintf(fw, sizeof(fw), "spss%d%c.mdt", rev, modes[mode][0]);

	rproc = devm_rproc_alloc(dev, "spss", &spss_ops, fw, sizeof(*sp));
	if (!rproc)
		return -ENOMEM;
	rproc->auto_boot = false;
	rproc->sysfs_read_only = true;
	rproc->dump_conf = RPROC_COREDUMP_DISABLED;
	platform_set_drvdata(pdev, rproc);
	sp = rproc->priv;
	sp->mode = modes[mode];
	INIT_DELAYED_WORK(&sp->unvote, spss_unvote);
	init_completion(&sp->ready);

	ret = of_reserved_mem_region_to_resource(dev->of_node, 0, &res);
	if (ret)
		return ret;
	sp->pas = devm_qcom_pas_context_alloc(dev, SPSS_PAS_ID, res.start, resource_size(&res));
	if (IS_ERR(sp->pas))
		return PTR_ERR(sp->pas);

	sp->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(sp->base))
		return PTR_ERR(sp->base);
	sp->debug = devm_platform_ioremap_resource(pdev, 2);
	if (IS_ERR(sp->debug))
		return PTR_ERR(sp->debug);
	sp->irq = platform_get_irq(pdev, 0);
	if (sp->irq < 0)
		return sp->irq;
	ret = devm_request_irq(dev, sp->irq, spss_interrupt, IRQF_NO_AUTOEN,
			       dev_name(dev), rproc);
	if (ret)
		return ret;

	sp->xo = devm_clk_get(dev, "xo");
	if (IS_ERR(sp->xo))
		return PTR_ERR(sp->xo);
	ret = devm_pm_domain_attach_list(dev, &pd_data, &sp->pds);
	if (ret != 2)
		return ret < 0 ? ret : -EINVAL;
	for (i = 0; i < sp->pds->num_pds; i++)
		dev_pm_syscore_device(sp->pds->pd_devs[i], true);
	ret = devm_add_action_or_reset(dev, spss_clear_pd_syscore, sp->pds);
	if (ret)
		return ret;
	sp->qmp = qmp_get(dev);
	if (IS_ERR(sp->qmp))
		return PTR_ERR(sp->qmp);

	qcom_add_glink_subdev(rproc, &sp->glink, "spss");
	if (!sp->glink.ssr_name) {
		ret = -ENODEV;
		goto put_qmp;
	}
	qcom_add_ssr_subdev(rproc, &sp->ssr, "spss");
	if (!sp->ssr.info) {
		ret = -ENOMEM;
		goto remove_glink;
	}
	ret = rproc_add(rproc);
	if (ret)
		goto remove_ssr;
	sp->subsys = qcom_subsys_modem_register(rproc, 3);
	if (IS_ERR(sp->subsys)) {
		ret = PTR_ERR(sp->subsys);
		goto del_rproc;
	}

	ret = spss_register_utils(rproc);
	if (!ret)
		return 0;

	qcom_subsys_modem_unregister(sp->subsys);
del_rproc:
	rproc_del(rproc);
remove_ssr:
	qcom_remove_ssr_subdev(rproc, &sp->ssr);
remove_glink:
	qcom_remove_glink_subdev(rproc, &sp->glink);
put_qmp:
	qmp_put(sp->qmp);
	return ret;
}

static void spss_remove(struct platform_device *pdev)
{
	struct rproc *rproc = platform_get_drvdata(pdev);
	struct qcom_spss *sp = rproc->priv;

	platform_device_unregister(sp->utils);
	qcom_subsys_modem_unregister(sp->subsys);
	rproc_del(rproc);
	flush_delayed_work(&sp->unvote);
	qcom_remove_ssr_subdev(rproc, &sp->ssr);
	qcom_remove_glink_subdev(rproc, &sp->glink);
	qmp_put(sp->qmp);
}

static const struct of_device_id spss_match[] = {
	{ .compatible = "qcom,sm8150-spss-pas" },
	{}
};

static struct platform_driver spss_driver = {
	.probe = spss_probe,
	.remove = spss_remove,
	.driver = {
		.name = "qcom-spss-pas",
		.of_match_table = spss_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(spss_driver);
