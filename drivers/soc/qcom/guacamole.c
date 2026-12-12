// SPDX-License-Identifier: GPL-2.0-only
/*
 * OnePlus 7 Pro bootloader partial goods handoff.
 */

#include <linux/init.h>
#include <linux/of.h>
#include <linux/of_fdt.h>
#include <linux/oneplus/guacamole.h>
#include <linux/slab.h>
#include <linux/soc/qcom/smem.h>
#include <linux/soc/qcom/socinfo.h>

#include <dt-bindings/arm/qcom,ids.h>

int guacamole_sm8150_revision(void)
{
	const struct socinfo *info;
	size_t size;
	u32 major;

	if (!IS_BUILTIN(CONFIG_QCOM_SMEM) || !of_machine_is_compatible("oneplus,guacamole"))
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
EXPORT_SYMBOL_GPL(guacamole_sm8150_revision);

/* A single Guacamole DTB serves both revisions. Fix SIDs before DMA setup. */
int guacamole_select_iommus(struct device_node *parent)
{
	int rev = guacamole_sm8150_revision();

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
EXPORT_SYMBOL_GPL(guacamole_select_iommus);

static int __init guacamole_check_part(unsigned long node, const char *name,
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

	pr_info("guacamole: ABL disabled %s\n", name);
	for (int i = 0; i < len / sizeof(*targets); i++) {
		struct device_node *np __free(device_node) =
			of_find_node_by_phandle(be32_to_cpu(targets[i]));
		struct property *prop;

		if (!of_device_is_available(np))
			continue;

		prop = kzalloc_obj(*prop, GFP_KERNEL | __GFP_NOFAIL);
		prop->name = "status";
		prop->value = "disabled";
		prop->length = sizeof("disabled");
		if (WARN_ON(of_update_property(np, prop)))
			kfree(prop);
	}

	return 0;
}

static int __init guacamole_partial_goods_init(void)
{
	int soc;

	if (!of_machine_is_compatible("oneplus,guacamole"))
		return 0;

	soc = of_get_flat_dt_subnode_by_name(of_get_flat_dt_root(), "soc");
	if (soc < 0)
		return 0;

	/* The live tree can omit nodes that ABL marked unavailable. */
	return of_scan_flat_dt_subnodes(soc, guacamole_check_part, NULL);
}
early_initcall(guacamole_partial_goods_init);
