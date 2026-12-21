/*
 * SPDX-License-Identifier: GPL-2.0
 * Copyright (c) 2018, The Linux Foundation
 */

#include <linux/atomic.h>
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/cpumask.h>
#include <linux/delay.h>
#include <linux/interconnect.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/irqchip.h>
#include <linux/irqdesc.h>
#include <linux/mm.h>
#include <linux/mutex.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/oneplus/guacamole.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/reset.h>
#include <linux/soc/qcom/ubwc.h>

#include <dt-bindings/power/qcom,rpmhpd.h>

#include "msm_kms.h"

#include <generated/mdss.xml.h>

#define MIN_IB_BW	400000000UL /* Min ib vote 400MB */

struct msm_mdss_data {
	u32 reg_bus_bw;
};

struct msm_mdss {
	struct device *dev;

	void __iomem *mmio;
	struct clk_bulk_data *clocks;
	size_t num_clocks;
	bool is_mdp5;
	bool enabled;
	struct {
		unsigned long enabled_mask;
		struct irq_domain *domain;
		int parent_irq;
		bool boot_irq_pending;
	} irq_controller;
	const struct qcom_ubwc_cfg_data *mdss_data;
	u32 reg_bus_bw;
	struct icc_path *mdp_path[2];
	u32 num_mdp_paths;
	struct icc_path *reg_bus_path;
	atomic_t boot_handoff_rpm;
	/* Protects interconnect vote collapsing while DPU is idle. */
	struct mutex bw_lock;
	unsigned int bus_users;
	bool dpu_idle;
	bool mdp_data_idle;
	bool mdp_bw_voted;
	bool reg_bw_voted;
};

static int msm_mdss_parse_data_bus_icc_path(struct device *dev,
					    struct msm_mdss *msm_mdss)
{
	struct icc_path *path0;
	struct icc_path *path1;
	struct icc_path *reg_bus_path;

	path0 = devm_of_icc_get(dev, "mdp0-mem");
	if (IS_ERR_OR_NULL(path0))
		return PTR_ERR_OR_ZERO(path0);

	msm_mdss->mdp_path[0] = path0;
	msm_mdss->num_mdp_paths = 1;

	if (of_property_match_string(dev->of_node, "interconnect-names", "mdp1-mem") >= 0) {
		path1 = devm_of_icc_get(dev, "mdp1-mem");
		if (IS_ERR(path1))
			return PTR_ERR(path1);

		msm_mdss->mdp_path[1] = path1;
		msm_mdss->num_mdp_paths++;
	}

	if (of_property_match_string(dev->of_node, "interconnect-names", "cpu-cfg") >= 0) {
		reg_bus_path = devm_of_icc_get(dev, "cpu-cfg");
		if (IS_ERR(reg_bus_path))
			return PTR_ERR(reg_bus_path);

		msm_mdss->reg_bus_path = reg_bus_path;
	}

	return 0;
}

static irqreturn_t msm_mdss_irq(int irq, void *data)
{
	struct msm_mdss *msm_mdss = data;
	irqreturn_t handled = IRQ_NONE;
	u32 interrupts;

	interrupts = readl_relaxed(msm_mdss->mmio + REG_MDSS_HW_INTR_STATUS);
	interrupts &= READ_ONCE(msm_mdss->irq_controller.enabled_mask);

	while (interrupts) {
		irq_hw_number_t hwirq = fls(interrupts) - 1;
		int rc;

		rc = generic_handle_domain_irq(msm_mdss->irq_controller.domain,
					       hwirq);
		if (rc < 0)
			dev_err_ratelimited(msm_mdss->dev,
					    "handle irq fail: irq=%lu rc=%d\n",
					    hwirq, rc);
		else
			handled = IRQ_HANDLED;

		interrupts &= ~BIT(hwirq);
	}

	return handled;
}

static void msm_mdss_irq_mask(struct irq_data *irqd)
{
	struct msm_mdss *msm_mdss = irq_data_get_irq_chip_data(irqd);

	/* memory barrier */
	smp_mb__before_atomic();
	clear_bit(irqd->hwirq, &msm_mdss->irq_controller.enabled_mask);
	/* memory barrier */
	smp_mb__after_atomic();
}

static void msm_mdss_irq_unmask(struct irq_data *irqd)
{
	struct msm_mdss *msm_mdss = irq_data_get_irq_chip_data(irqd);

	/* memory barrier */
	smp_mb__before_atomic();
	set_bit(irqd->hwirq, &msm_mdss->irq_controller.enabled_mask);
	/* memory barrier */
	smp_mb__after_atomic();
}

static struct irq_chip msm_mdss_irq_chip = {
	.name = "msm_mdss",
	.irq_mask = msm_mdss_irq_mask,
	.irq_unmask = msm_mdss_irq_unmask,
};

static struct lock_class_key msm_mdss_lock_key, msm_mdss_request_key;

static int msm_mdss_irqdomain_map(struct irq_domain *domain,
		unsigned int irq, irq_hw_number_t hwirq)
{
	struct msm_mdss *msm_mdss = domain->host_data;

	irq_set_lockdep_class(irq, &msm_mdss_lock_key, &msm_mdss_request_key);
	irq_set_chip_and_handler(irq, &msm_mdss_irq_chip, handle_level_irq);

	return irq_set_chip_data(irq, msm_mdss);
}

static const struct irq_domain_ops msm_mdss_irqdomain_ops = {
	.map = msm_mdss_irqdomain_map,
	.xlate = irq_domain_xlate_onecell,
};

static int _msm_mdss_irq_domain_add(struct msm_mdss *msm_mdss)
{
	struct device *dev;
	struct irq_domain *domain;

	dev = msm_mdss->dev;

	domain = irq_domain_create_linear(dev_fwnode(dev), 32, &msm_mdss_irqdomain_ops, msm_mdss);
	if (!domain) {
		dev_err(dev, "failed to add irq_domain\n");
		return -EINVAL;
	}

	msm_mdss->irq_controller.enabled_mask = 0;
	msm_mdss->irq_controller.domain = domain;

	return 0;
}

static void msm_mdss_4x_setup_ubwc(struct msm_mdss *msm_mdss)
{
	const struct qcom_ubwc_cfg_data *data = msm_mdss->mdss_data;
	u32 value = MDSS_UBWC_STATIC_UBWC_SWIZZLE(qcom_ubwc_swizzle(data) &
						  UBWC_SWIZZLE_ENABLE_LVL1) |
		    MDSS_UBWC_STATIC_HIGHEST_BANK_BIT(data->highest_bank_bit - 13);

	value |= MDSS_UBWC_STATIC_UBWC_MIN_ACC_LEN(qcom_ubwc_min_acc_length_64b(data));

	writel_relaxed(value, msm_mdss->mmio + REG_MDSS_UBWC_STATIC);
}

static void msm_mdss_5x_setup_ubwc(struct msm_mdss *msm_mdss)
{
	const struct qcom_ubwc_cfg_data *data = msm_mdss->mdss_data;
	u32 value = MDSS_UBWC_STATIC_UBWC_SWIZZLE(qcom_ubwc_swizzle(data) &
						  UBWC_SWIZZLE_ENABLE_LVL1) |
		    MDSS_UBWC_STATIC_HIGHEST_BANK_BIT(data->highest_bank_bit - 13);

	if (qcom_ubwc_macrotile_mode(data))
		value |= MDSS_UBWC_STATIC_MACROTILE_MODE;

	if (qcom_ubwc_enable_amsbc(data))
		value |= MDSS_UBWC_STATIC_UBWC_AMSBC;

	value |= MDSS_UBWC_STATIC_UBWC_MIN_ACC_LEN(qcom_ubwc_min_acc_length_64b(data));

	writel_relaxed(value, msm_mdss->mmio + REG_MDSS_UBWC_STATIC);
}

static void msm_mdss_6x_setup_ubwc(struct msm_mdss *msm_mdss)
{
	const struct qcom_ubwc_cfg_data *data = msm_mdss->mdss_data;
	u32 value = MDSS_UBWC_STATIC_UBWC_SWIZZLE(qcom_ubwc_swizzle(data)) |
		    MDSS_UBWC_STATIC_HIGHEST_BANK_BIT(data->highest_bank_bit - 13);
	u32 prediction_mode;

	if (qcom_ubwc_bank_spread(data))
		value |= MDSS_UBWC_STATIC_UBWC_BANK_SPREAD;

	if (qcom_ubwc_macrotile_mode(data))
		value |= MDSS_UBWC_STATIC_MACROTILE_MODE;

	value |= MDSS_UBWC_STATIC_UBWC_MIN_ACC_LEN(qcom_ubwc_min_acc_length_64b(data));

	writel_relaxed(value, msm_mdss->mmio + REG_MDSS_UBWC_STATIC);

	if (data->ubwc_enc_version < UBWC_4_0)
		prediction_mode = 0;
	else
		prediction_mode = 1;

	writel_relaxed(qcom_ubwc_version_tag(data),
		       msm_mdss->mmio + REG_MDSS_UBWC_CTRL_2);
	writel_relaxed(prediction_mode, msm_mdss->mmio + REG_MDSS_UBWC_PREDICTION_MODE);
}

#define MDSS_HW_VER(major, minor, step)	\
	((((major) & 0xf) << 28) |	\
	 (((minor) & 0xfff) << 16) |	\
	 ((step) & 0xffff))

static int msm_mdss_apply_bw_locked(struct msm_mdss *msm_mdss,
				    bool vote_mdp, bool vote_reg)
{
	bool voted_mdp = false;
	int ret, i;

	if (vote_mdp && !msm_mdss->mdp_bw_voted) {
		/*
		 * Several components have AXI clocks that can only be turned on
		 * if the interconnect is enabled (non-zero bandwidth). Let's
		 * make sure that the interconnects are at least at a minimum
		 * amount.
		 */
		for (i = 0; i < msm_mdss->num_mdp_paths; i++) {
			ret = icc_set_bw(msm_mdss->mdp_path[i], 0,
					 Bps_to_icc(MIN_IB_BW));
			if (ret)
				goto drop_mdp_votes;
		}
		msm_mdss->mdp_bw_voted = true;
		voted_mdp = true;
	}

	if (vote_reg && !msm_mdss->reg_bw_voted) {
		if (msm_mdss->reg_bus_path) {
			ret = icc_set_bw(msm_mdss->reg_bus_path, 0,
					 msm_mdss->reg_bus_bw);
			if (ret) {
				if (voted_mdp) {
					i = msm_mdss->num_mdp_paths;
					msm_mdss->mdp_bw_voted = false;
					goto drop_mdp_votes;
				}
				return ret;
			}
		}
		msm_mdss->reg_bw_voted = true;
	}

	if (!vote_mdp && msm_mdss->mdp_bw_voted) {
		for (i = 0; i < msm_mdss->num_mdp_paths; i++)
			icc_set_bw(msm_mdss->mdp_path[i], 0, 0);
		msm_mdss->mdp_bw_voted = false;
	}

	if (!vote_reg && msm_mdss->reg_bw_voted) {
		if (msm_mdss->reg_bus_path)
			icc_set_bw(msm_mdss->reg_bus_path, 0, 0);
		msm_mdss->reg_bw_voted = false;
	}

	return 0;

drop_mdp_votes:
	while (i--)
		icc_set_bw(msm_mdss->mdp_path[i], 0, 0);
	return ret;
}

static int msm_mdss_reconcile_bw_locked(struct msm_mdss *msm_mdss)
{
	bool vote_mdp;
	bool vote_reg;

	if (!msm_mdss->enabled)
		return 0;

	vote_mdp = (!msm_mdss->dpu_idle && !msm_mdss->mdp_data_idle) ||
		   msm_mdss->bus_users > 0;
	vote_reg = !msm_mdss->dpu_idle || msm_mdss->bus_users > 0;

	return msm_mdss_apply_bw_locked(msm_mdss, vote_mdp, vote_reg);
}

static int msm_mdss_enable(struct msm_mdss *msm_mdss)
{
	int ret;
	u32 hw_rev;

	guard(mutex)(&msm_mdss->bw_lock);

	if (msm_mdss->enabled)
		return 0;

	if (atomic_read(&msm_mdss->boot_handoff_rpm) &&
	    oneplus_sm8150_machine()) {
		/* The MDSS reference outlives the DPU's initial 460 MHz vote. */
		ret = dev_pm_genpd_set_performance_state(msm_mdss->dev,
							 RPMH_REGULATOR_LEVEL_NOM);
		if (ret)
			return ret;
	}

	ret = msm_mdss_apply_bw_locked(msm_mdss, true, true);
	if (ret)
		return ret;

	/*
	 * TODO:
	 * Previous users (e.g. the bootloader) may have left this clock at a high rate, which
	 * would remain set, as prepare_enable() doesn't reprogram it. This theoretically poses a
	 * risk of brownout, but realistically this path is almost exclusively excercised after the
	 * correct OPP has been set in one of the MDPn or DPU drivers, or during initial probe,
	 * before the RPM(H)PD sync_state is done.
	 */
	ret = clk_bulk_prepare_enable(msm_mdss->num_clocks, msm_mdss->clocks);
	if (ret) {
		dev_err(msm_mdss->dev, "clock enable failed, ret:%d\n", ret);
		msm_mdss_apply_bw_locked(msm_mdss, false, false);
		return ret;
	}

	/*
	 * Register access requires MDSS_MDP_CLK, which is not enabled by the
	 * mdss on mdp5 hardware. Skip it for now.
	 */
	if (msm_mdss->is_mdp5 || !msm_mdss->mdss_data)
		goto enable_parent_irq;

	hw_rev = readl_relaxed(msm_mdss->mmio + REG_MDSS_HW_VERSION);

	if (hw_rev >= MDSS_HW_VER(6, 0, 0))
		msm_mdss_6x_setup_ubwc(msm_mdss);
	else if (hw_rev >= MDSS_HW_VER(5, 0, 0))
		msm_mdss_5x_setup_ubwc(msm_mdss);
	else if (hw_rev >= MDSS_HW_VER(4, 0, 0))
		msm_mdss_4x_setup_ubwc(msm_mdss);
	/* else UBWC 1.0 or none, no params to program */

enable_parent_irq:
	msm_mdss->enabled = true;
	if (!msm_mdss->irq_controller.boot_irq_pending)
		enable_irq(msm_mdss->irq_controller.parent_irq);
	return 0;
}

static int msm_mdss_disable(struct msm_mdss *msm_mdss)
{
	guard(mutex)(&msm_mdss->bw_lock);

	if (!msm_mdss->enabled)
		return 0;

	if (!msm_mdss->irq_controller.boot_irq_pending)
		disable_irq(msm_mdss->irq_controller.parent_irq);
	clk_bulk_disable_unprepare(msm_mdss->num_clocks, msm_mdss->clocks);

	msm_mdss_apply_bw_locked(msm_mdss, false, false);

	msm_mdss->enabled = false;
	return 0;
}

static void msm_mdss_destroy(struct msm_mdss *msm_mdss)
{
	if (atomic_xchg(&msm_mdss->boot_handoff_rpm, 0))
		pm_runtime_put_sync(msm_mdss->dev);
	pm_runtime_suspend(msm_mdss->dev);
	pm_runtime_disable(msm_mdss->dev);
	msm_mdss_disable(msm_mdss);
	pm_runtime_set_suspended(msm_mdss->dev);
	devm_free_irq(msm_mdss->dev, msm_mdss->irq_controller.parent_irq,
		      msm_mdss);
	irq_domain_remove(msm_mdss->irq_controller.domain);
	msm_mdss->irq_controller.domain = NULL;
}

static int msm_mdss_reset(struct device *dev)
{
	struct reset_control *reset;

	reset = reset_control_get_optional_exclusive(dev, NULL);
	if (!reset) {
		/* Optional reset not specified */
		return 0;
	} else if (IS_ERR(reset)) {
		return dev_err_probe(dev, PTR_ERR(reset),
				     "failed to acquire mdss reset\n");
	}

	reset_control_assert(reset);
	/*
	 * Tests indicate that reset has to be held for some period of time,
	 * make it one frame in a typical system
	 */
	msleep(20);
	reset_control_deassert(reset);

	reset_control_put(reset);

	return 0;
}

/*
 * MDP5 MDSS uses at most three specified clocks.
 */
#define MDP5_MDSS_NUM_CLOCKS 3
static int mdp5_mdss_parse_clock(struct platform_device *pdev, struct clk_bulk_data **clocks)
{
	struct clk_bulk_data *bulk;
	int num_clocks = 0;
	int ret;

	if (!pdev)
		return -EINVAL;

	bulk = devm_kcalloc(&pdev->dev, MDP5_MDSS_NUM_CLOCKS, sizeof(struct clk_bulk_data), GFP_KERNEL);
	if (!bulk)
		return -ENOMEM;

	bulk[num_clocks++].id = "iface";
	bulk[num_clocks++].id = "bus";
	bulk[num_clocks++].id = "vsync";

	ret = devm_clk_bulk_get_optional(&pdev->dev, num_clocks, bulk);
	if (ret)
		return ret;

	*clocks = bulk;

	return num_clocks;
}

static struct msm_mdss *msm_mdss_init(struct platform_device *pdev, bool is_mdp5)
{
	const struct msm_mdss_data *mdss_data;
	struct msm_mdss *msm_mdss;
	int ret;
	int irq;

	ret = msm_mdss_reset(&pdev->dev);
	if (ret)
		return ERR_PTR(ret);

	msm_mdss = devm_kzalloc(&pdev->dev, sizeof(*msm_mdss), GFP_KERNEL);
	if (!msm_mdss)
		return ERR_PTR(-ENOMEM);

	msm_mdss->mdss_data = qcom_ubwc_config_get_data();
	if (IS_ERR(msm_mdss->mdss_data))
		return ERR_CAST(msm_mdss->mdss_data);

	mdss_data = of_device_get_match_data(&pdev->dev);
	if (!mdss_data)
		return ERR_PTR(-EINVAL);

	msm_mdss->reg_bus_bw = mdss_data->reg_bus_bw;

	msm_mdss->mmio = devm_platform_ioremap_resource_byname(pdev, is_mdp5 ? "mdss_phys" : "mdss");
	if (IS_ERR(msm_mdss->mmio))
		return ERR_CAST(msm_mdss->mmio);

	dev_dbg(&pdev->dev, "mapped mdss address space @%p\n", msm_mdss->mmio);

	ret = msm_mdss_parse_data_bus_icc_path(&pdev->dev, msm_mdss);
	if (ret)
		return ERR_PTR(ret);

	if (is_mdp5)
		ret = mdp5_mdss_parse_clock(pdev, &msm_mdss->clocks);
	else
		ret = devm_clk_bulk_get_all(&pdev->dev, &msm_mdss->clocks);
	if (ret < 0) {
		dev_err(&pdev->dev, "failed to parse clocks, ret=%d\n", ret);
		return ERR_PTR(ret);
	}
	msm_mdss->num_clocks = ret;
	msm_mdss->is_mdp5 = is_mdp5;

	msm_mdss->dev = &pdev->dev;
	mutex_init(&msm_mdss->bw_lock);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return ERR_PTR(irq);

	ret = _msm_mdss_irq_domain_add(msm_mdss);
	if (ret)
		return ERR_PTR(ret);

	msm_mdss->irq_controller.parent_irq = irq;
	/* Firmware can leave the level-triggered line asserted before DPU binds. */
	msm_mdss->irq_controller.boot_irq_pending = oneplus_sm8150_machine();
	if (oneplus_sm8150_machine()) {
		struct cpumask mask;
		unsigned int cpu;

		ret = devm_request_irq(&pdev->dev, irq, msm_mdss_irq,
				       IRQF_NO_AUTOEN | IRQF_NO_THREAD |
				       IRQF_NOBALANCING,
				       dev_name(&pdev->dev), msm_mdss);
		if (ret) {
			irq_domain_remove(msm_mdss->irq_controller.domain);
			return ERR_PTR(ret);
		}

		cpumask_clear(&mask);
		for (cpu = 0; cpu < 4 && cpu < nr_cpu_ids; cpu++)
			cpumask_set_cpu(cpu, &mask);
		cpumask_and(&mask, &mask, cpu_online_mask);
		if (!cpumask_empty(&mask))
			irq_set_affinity(irq, &mask);
	} else {
		ret = devm_request_irq(&pdev->dev, irq, msm_mdss_irq,
				       IRQF_NO_AUTOEN | IRQF_NO_THREAD |
				       IRQF_PERF_AFFINE,
				       dev_name(&pdev->dev), msm_mdss);
		if (ret) {
			irq_domain_remove(msm_mdss->irq_controller.domain);
			return ERR_PTR(ret);
		}
	}

	pm_runtime_enable(&pdev->dev);

	return msm_mdss;
}

static int __maybe_unused mdss_runtime_suspend(struct device *dev)
{
	struct msm_mdss *mdss = dev_get_drvdata(dev);

	DBG("");

	return msm_mdss_disable(mdss);
}

static int __maybe_unused mdss_runtime_resume(struct device *dev)
{
	struct msm_mdss *mdss = dev_get_drvdata(dev);

	DBG("");

	return msm_mdss_enable(mdss);
}

static const struct dev_pm_ops mdss_pm_ops = {
	SET_LATE_SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend,
				     pm_runtime_force_resume)
	SET_RUNTIME_PM_OPS(mdss_runtime_suspend, mdss_runtime_resume, NULL)
};

static int mdss_probe(struct platform_device *pdev)
{
	struct msm_mdss *mdss;
	bool is_mdp5 = of_device_is_compatible(pdev->dev.of_node, "qcom,mdss");
	struct device *dev = &pdev->dev;
	int ret;

	mdss = msm_mdss_init(pdev, is_mdp5);
	if (IS_ERR(mdss))
		return PTR_ERR(mdss);

	platform_set_drvdata(pdev, mdss);

	atomic_set(&mdss->boot_handoff_rpm, 1);
	ret = pm_runtime_resume_and_get(dev);
	if (ret) {
		atomic_set(&mdss->boot_handoff_rpm, 0);
		dev_err_probe(dev, ret, "failed to power up MDSS\n");
		goto err_destroy;
	}

	/*
	 * MDP5/DPU based devices don't have a flat hierarchy. There is a top
	 * level parent: MDSS, and children: MDP5/DPU, DSI, HDMI, eDP etc.
	 * Populate the children devices, find the MDP5/DPU node, and then add
	 * the interfaces to our components list.
	 */
	ret = of_platform_populate(dev->of_node, NULL, NULL, dev);
	if (ret) {
		DRM_DEV_ERROR(dev, "failed to populate children devices\n");
		of_platform_depopulate(dev);
		goto err_destroy;
	}

	return 0;

err_destroy:
	msm_mdss_destroy(mdss);
	return ret;
}

static void mdss_remove(struct platform_device *pdev)
{
	struct msm_mdss *mdss = platform_get_drvdata(pdev);

	of_platform_depopulate(&pdev->dev);

	msm_mdss_destroy(mdss);
}

static const struct msm_mdss_data data_14k = {
	.reg_bus_bw = 14000,
};

static const struct msm_mdss_data data_57k = {
	.reg_bus_bw = 57000,
};

static const struct msm_mdss_data data_74k = {
	.reg_bus_bw = 74000,
};

static const struct msm_mdss_data data_76k8 = {
	.reg_bus_bw = 76800,
};

static const struct msm_mdss_data data_153k6 = {
	.reg_bus_bw = 153600,
};

static const struct of_device_id mdss_dt_match[] = {
	{ .compatible = "qcom,mdss", .data = &data_153k6 },
	{ .compatible = "qcom,eliza-mdss", .data = &data_57k },
	{ .compatible = "qcom,glymur-mdss", .data = &data_57k },
	{ .compatible = "qcom,kaanapali-mdss", .data = &data_57k },
	{ .compatible = "qcom,milos-mdss", .data = &data_14k },
	{ .compatible = "qcom,msm8998-mdss", .data = &data_76k8 },
	{ .compatible = "qcom,qcm2290-mdss", .data = &data_76k8 },
	{ .compatible = "qcom,qcs8300-mdss", .data = &data_74k },
	{ .compatible = "qcom,sa8775p-mdss", .data = &data_74k },
	{ .compatible = "qcom,sar2130p-mdss", .data = &data_74k },
	{ .compatible = "qcom,sdm670-mdss", .data = &data_76k8 },
	{ .compatible = "qcom,sdm845-mdss", .data = &data_76k8 },
	{ .compatible = "qcom,sc7180-mdss", .data = &data_76k8 },
	{ .compatible = "qcom,sc7280-mdss", .data = &data_74k },
	{ .compatible = "qcom,sc8180x-mdss", .data = &data_76k8 },
	{ .compatible = "qcom,sc8280xp-mdss", .data = &data_76k8 },
	{ .compatible = "qcom,sm6115-mdss", .data = &data_76k8 },
	{ .compatible = "qcom,sm6125-mdss", .data = &data_76k8 },
	{ .compatible = "qcom,sm6150-mdss", .data = &data_76k8 },
	{ .compatible = "qcom,sm6350-mdss", .data = &data_76k8 },
	{ .compatible = "qcom,sm6375-mdss", .data = &data_76k8 },
	{ .compatible = "qcom,sm7150-mdss", .data = &data_76k8 },
	{ .compatible = "qcom,sm8150-mdss", .data = &data_76k8 },
	{ .compatible = "qcom,sm8250-mdss", .data = &data_76k8 },
	{ .compatible = "qcom,sm8350-mdss", .data = &data_74k },
	{ .compatible = "qcom,sm8450-mdss", .data = &data_74k },
	{ .compatible = "qcom,sm8550-mdss", .data = &data_57k },
	{ .compatible = "qcom,sm8650-mdss", .data = &data_57k },
	{ .compatible = "qcom,sm8750-mdss", .data = &data_57k },
	/* TODO: x1e8: Add reg_bus_bw with real value */
	{ .compatible = "qcom,x1e80100-mdss", .data = &data_153k6 },
	{ .compatible = "" }
};
MODULE_DEVICE_TABLE(of, mdss_dt_match);

static struct platform_driver mdss_platform_driver = {
	.probe      = mdss_probe,
	.remove     = mdss_remove,
	.driver     = {
		.name   = "msm-mdss",
		.of_match_table = mdss_dt_match,
		.pm     = &mdss_pm_ops,
	},
};

void msm_mdss_enable_boot_irq(struct device *dev)
{
	struct msm_mdss *mdss;

	if (!dev->parent || dev->parent->driver != &mdss_platform_driver.driver)
		return;

	mdss = dev_get_drvdata(dev->parent);
	if (!mdss || !mdss->irq_controller.boot_irq_pending)
		return;

	/* KMS holds a runtime PM reference through interrupt installation. */
	mdss->irq_controller.boot_irq_pending = false;
	enable_irq(mdss->irq_controller.parent_irq);
}

static struct msm_mdss *msm_mdss_from_dev(struct device *dev)
{
	if (!dev)
		return NULL;

	if (dev->driver != &mdss_platform_driver.driver)
		dev = dev->parent;

	if (!dev || dev->driver != &mdss_platform_driver.driver)
		return NULL;

	return dev_get_drvdata(dev);
}

int msm_mdss_set_dpu_idle(struct device *dev, bool idle)
{
	struct msm_mdss *mdss = msm_mdss_from_dev(dev);
	bool prev_idle;
	int ret;

	if (!mdss)
		return 0;

	guard(mutex)(&mdss->bw_lock);
	prev_idle = mdss->dpu_idle;
	mdss->dpu_idle = idle;
	ret = msm_mdss_reconcile_bw_locked(mdss);
	if (ret)
		mdss->dpu_idle = prev_idle;
	return ret;
}

int msm_mdss_set_mdp_data_idle(struct device *dev, bool idle)
{
	struct msm_mdss *mdss = msm_mdss_from_dev(dev);
	bool prev_idle;
	int ret;

	if (!mdss)
		return 0;

	guard(mutex)(&mdss->bw_lock);
	prev_idle = mdss->mdp_data_idle;
	mdss->mdp_data_idle = idle;
	ret = msm_mdss_reconcile_bw_locked(mdss);
	if (ret)
		mdss->mdp_data_idle = prev_idle;
	return ret;
}

int msm_mdss_bus_get(struct device *dev)
{
	struct msm_mdss *mdss = msm_mdss_from_dev(dev);
	int ret;

	if (!mdss)
		return 0;

	guard(mutex)(&mdss->bw_lock);
	mdss->bus_users++;
	ret = msm_mdss_reconcile_bw_locked(mdss);
	if (ret) {
		mdss->bus_users--;
		return ret;
	}
	return 0;
}

void msm_mdss_bus_put(struct device *dev)
{
	struct msm_mdss *mdss = msm_mdss_from_dev(dev);

	if (!mdss)
		return;

	guard(mutex)(&mdss->bw_lock);
	if (WARN_ON_ONCE(!mdss->bus_users))
		return;
	mdss->bus_users--;
	msm_mdss_reconcile_bw_locked(mdss);
}

static void msm_mdss_free_cont_splash(void)
{
	static atomic_t splash_freed = ATOMIC_INIT(0);
	struct device_node *np __free(device_node) = NULL;
	struct resource res;

	np = of_find_node_by_path("/reserved-memory/memory@9c000000");
	if (!np || of_property_read_bool(np, "no-map"))
		return;

	if (of_address_to_resource(np, 0, &res))
		return;

	if (atomic_xchg(&splash_freed, 1))
		return;

	free_reserved_area(phys_to_virt(res.start),
			   phys_to_virt(res.start + resource_size(&res)),
			   -1, "cont_splash");
}

void msm_mdss_release_boot_handoff(struct device *dev)
{
	struct msm_mdss *mdss = msm_mdss_from_dev(dev);

	if (!mdss || !atomic_xchg(&mdss->boot_handoff_rpm, 0))
		return;
	dev = mdss->dev;

	if (oneplus_sm8150_machine()) {
		int ret = dev_pm_genpd_set_performance_state(dev, 0);

		if (ret) {
			atomic_set(&mdss->boot_handoff_rpm, 1);
			dev_warn_ratelimited(dev, "failed to release the boot performance vote: %d\n",
					     ret);
			return;
		}
		msm_mdss_free_cont_splash();
	}
	pm_runtime_put(dev);
}

void __init msm_mdss_register(void)
{
	platform_driver_register(&mdss_platform_driver);
}

void __exit msm_mdss_unregister(void)
{
	platform_driver_unregister(&mdss_platform_driver);
}
