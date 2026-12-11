// SPDX-License-Identifier: GPL-2.0-only
/*
 * OnePlus 7 Pro bootloader partial goods handoff.
 */

#include <linux/init.h>
#include <linux/of.h>
#include <linux/of_fdt.h>
#include <linux/slab.h>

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
