// SPDX-License-Identifier: GPL-2.0-only
/*
 * OnePlus 7 series boot-time device tree fixups.
 */

#include <linux/console.h>
#include <linux/devfreq.h>
#include <linux/init.h>
#include <linux/of.h>
#include <linux/of_fdt.h>
#include <linux/of_platform.h>
#include <linux/oneplus/sm8150.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/slab.h>
#include <linux/soc/qcom/smem.h>
#include <linux/soc/qcom/socinfo.h>

#include <dt-bindings/arm/qcom,ids.h>

int oneplus_sm8150_revision(void)
{
	const struct socinfo *info;
	size_t size;
	u32 major;

	if (!IS_BUILTIN(CONFIG_QCOM_SMEM) || !oneplus_sm8150_machine())
		return -ENODEV;

	info = qcom_smem_get(QCOM_SMEM_HOST_ANY, SMEM_HW_SW_BUILD_ID, &size);
	if (IS_ERR(info))
		return PTR_ERR(info);
	if (size < offsetofend(struct socinfo, ver) || le32_to_cpu(info->id) != QCOM_ID_SM8150)
		return -ENODEV;

	major = SOCINFO_MAJOR(le32_to_cpu(info->ver));
	if (major != 1 && major != 2)
		return -ENODEV;

	return major;
}
EXPORT_SYMBOL_GPL(oneplus_sm8150_revision);

static int oneplus_sm8150_read_bw_table(struct device *dev, struct device *provider, bool idle,
				   struct devfreq_dev_profile *profile)
{
	unsigned long *table;
	unsigned int peak = 0;
	int count, i;

	count = dev_pm_opp_get_opp_count(provider);
	if (count <= 0)
		return count ?: -EINVAL;

	/* The NPU drops its DDR vote when it is powered down. */
	count += idle;
	table = devm_kcalloc(dev, count, sizeof(*table), GFP_KERNEL);
	if (!table)
		return -ENOMEM;

	for (i = idle; i < count; i++, peak++) {
		struct dev_pm_opp *opp = dev_pm_opp_find_bw_ceil(provider, &peak, 0);

		if (IS_ERR(opp))
			return PTR_ERR(opp);
		dev_pm_opp_put(opp);

		table[i] = (u64)peak * 1000 / SZ_1M;
		if (!table[i] || (i && table[i] <= table[i - 1]))
			return -EINVAL;
	}

	profile->freq_table = table;
	profile->max_state = count;
	profile->is_bandwidth = true;
	return 0;
}

/* Latency clients use the full set of bandwidth states selected by BWMON. */
int oneplus_sm8150_bw_table(struct device *dev, bool ddr, struct devfreq_dev_profile *profile)
{
	const char *compat = ddr ? "qcom,sm8150-llcc-bwmon" : "qcom,sm8150-cpu-bwmon";
	struct device_node *np __free(device_node) = NULL;
	struct platform_device *pdev __free(platform_device_put) = NULL;

	if (of_device_is_compatible(dev->of_node, "qcom,sm8150-npu-bwmon"))
		return oneplus_sm8150_read_bw_table(dev, dev, true, profile);
	if (of_device_is_compatible(dev->of_node, compat))
		return oneplus_sm8150_read_bw_table(dev, dev, false, profile);

	np = of_find_compatible_node(NULL, NULL, compat);
	if (!of_device_is_available(np))
		return -ENODEV;
	pdev = of_find_device_by_node(np);
	if (!pdev)
		return -EPROBE_DEFER;

	guard(device)(&pdev->dev);
	if (!device_is_bound(&pdev->dev))
		return -EPROBE_DEFER;

	return oneplus_sm8150_read_bw_table(dev, &pdev->dev, false, profile);
}
EXPORT_SYMBOL_GPL(oneplus_sm8150_bw_table);

/* A single OnePlus SM8150 DTB serves both revisions. Fix SIDs before DMA setup. */
int oneplus_sm8150_select_iommus(struct device_node *parent)
{
	int rev = oneplus_sm8150_revision();

	if (rev != 1)
		return rev;

	for_each_available_child_of_node_scoped(parent, np) {
		const struct property *ids;
		struct property *prop;
		int ret;

		if (!of_property_present(np, "iommus"))
			continue;

		ids = of_find_property(np, "oneplus,sm8150-v1-iommus", NULL);
		if (!ids || !ids->length || ids->length % (3 * sizeof(__be32)))
			return -EINVAL;
		if (of_get_property(np, "iommus", NULL) == ids->value)
			continue;

		prop = kzalloc_obj(*prop);
		if (!prop)
			return -ENOMEM;

		prop->name = "iommus";
		prop->value = ids->value;
		prop->length = ids->length;
		ret = of_update_property(np, prop);
		if (ret) {
			kfree(prop);
			return ret;
		}
	}

	return rev;
}
EXPORT_SYMBOL_GPL(oneplus_sm8150_select_iommus);

#ifdef CONFIG_OF_DYNAMIC
/* V1 swaps MNOC SF and CDSP1 while keeping the register and SID windows. */
static int oneplus_sm8150_swap_tbus(struct device_node *parent)
{
	struct device_node *tbu4 __free(device_node) = NULL;
	struct device_node *tbu8 __free(device_node) = NULL;
	struct property *path4, *path8, *domain;
	struct of_changeset changes;
	u32 cdsp[6], sf[6], pd[2];
	int ret;

	for_each_available_child_of_node_scoped(parent, np) {
		u32 sid;

		if (!of_device_is_compatible(np, "qcom,sm8150-tbu"))
			continue;
		if (of_property_read_u32_index(np, "qcom,stream-id-range", 1, &sid))
			return -EINVAL;
		if (sid == 0x1000 && !tbu4)
			tbu4 = of_node_get(np);
		if (sid == 0x2000 && !tbu8)
			tbu8 = of_node_get(np);
	}

	if (!tbu4 || !tbu8)
		return -EINVAL;
	if (of_property_present(tbu4, "power-domains"))
		return of_property_present(tbu8, "power-domains") ? -EINVAL : 0;

	path4 = of_find_property(tbu4, "interconnects", NULL);
	path8 = of_find_property(tbu8, "interconnects", NULL);
	domain = of_find_property(tbu8, "power-domains", NULL);
	if (of_property_read_u32_array(tbu4, "interconnects", cdsp, ARRAY_SIZE(cdsp)) ||
	    of_property_read_u32_array(tbu8, "interconnects", sf, ARRAY_SIZE(sf)) ||
	    of_property_read_u32_array(tbu8, "power-domains", pd, ARRAY_SIZE(pd)))
		return -EINVAL;

	of_changeset_init(&changes);
	ret = of_changeset_remove_property(&changes, tbu4, path4);
	if (!ret)
		ret = of_changeset_remove_property(&changes, tbu8, path8);
	if (!ret)
		ret = of_changeset_remove_property(&changes, tbu8, domain);
	if (!ret)
		ret = of_changeset_add_prop_u32_array(&changes, tbu4, "interconnects",
						      sf, ARRAY_SIZE(sf));
	if (!ret)
		ret = of_changeset_add_prop_u32_array(&changes, tbu8, "interconnects",
						      cdsp, ARRAY_SIZE(cdsp));
	if (!ret)
		ret = of_changeset_add_prop_u32_array(&changes, tbu4, "power-domains",
						      pd, ARRAY_SIZE(pd));
	if (!ret)
		ret = of_changeset_apply(&changes);
	of_changeset_destroy(&changes);
	return ret;
}
#endif

int oneplus_sm8150_select_tbus(struct device_node *parent)
{
	int rev = oneplus_sm8150_revision();

	if (rev != 1)
		return rev < 0 ? rev : 0;
#ifdef CONFIG_OF_DYNAMIC
	return oneplus_sm8150_swap_tbus(parent);
#else
	return -EOPNOTSUPP;
#endif
}
EXPORT_SYMBOL_GPL(oneplus_sm8150_select_tbus);

static void __init oneplus_sm8150_disable_node(struct device_node *np)
{
	struct property *prop;

	if (!of_device_is_available(np))
		return;

	prop = kzalloc_obj(*prop, GFP_KERNEL | __GFP_NOFAIL);
	prop->name = "status";
	prop->value = "disabled";
	prop->length = sizeof("disabled");
	if (WARN_ON(of_update_property(np, prop)))
		kfree(prop);
}

static int __init oneplus_sm8150_check_part(unsigned long node, const char *name,
				       void *data)
{
	const __be32 *targets;
	const char *status;
	int len;

	status = of_get_flat_dt_prop(node, "status", &len);
	if (!status || len != sizeof("no") || memcmp(status, "no", len))
		return 0;

	targets = of_get_flat_dt_prop(node, "oneplus,partial-goods", &len);
	if (!targets || len % sizeof(*targets))
		return 0;

	pr_info("oneplus: ABL disabled %s\n", name);
	for (int i = 0; i < len / sizeof(*targets); i++) {
		struct device_node *np __free(device_node) =
			of_find_node_by_phandle(be32_to_cpu(targets[i]));

		oneplus_sm8150_disable_node(np);
	}

	return 0;
}

static int __init oneplus_sm8150_fixup_devices(void)
{
	int soc;

	if (!oneplus_sm8150_machine())
		return 0;

	/* An unbound debug UART would block clock and interconnect sync. */
	if (!console_set_on_cmdline) {
		for_each_compatible_node_scoped(np, NULL, "qcom,geni-debug-uart")
			oneplus_sm8150_disable_node(np);
	}

	soc = of_get_flat_dt_subnode_by_name(of_get_flat_dt_root(), "soc");
	if (soc < 0)
		return 0;

	/* The live tree can omit nodes that ABL marked unavailable. */
	return of_scan_flat_dt_subnodes(soc, oneplus_sm8150_check_part, NULL);
}
early_initcall(oneplus_sm8150_fixup_devices);
