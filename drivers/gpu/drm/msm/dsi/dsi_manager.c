// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2015, The Linux Foundation. All rights reserved.
 */

#include <linux/of.h>
#include <linux/slab.h>

#include <drm/drm_atomic_uapi.h>
#include <drm/drm_bridge_connector.h>
#include <drm/drm_managed.h>
#include <drm/drm_print.h>
#include <drm/drm_property.h>

#include "msm_kms.h"
#include "dsi.h"

#define DSI_CLOCK_MASTER	DSI_0
#define DSI_CLOCK_SLAVE		DSI_1

#define DSI_LEFT		DSI_0
#define DSI_RIGHT		DSI_1

/* According to the current drm framework sequence, take the encoder of
 * DSI_1 as master encoder
 */
#define DSI_ENCODER_MASTER	DSI_1
#define DSI_ENCODER_SLAVE	DSI_0

struct msm_dsi_manager {
	struct msm_dsi *dsi[DSI_MAX];

	bool is_bonded_dsi;
	bool is_sync_needed;
	int master_dsi_link_id;
};

static struct msm_dsi_manager msm_dsim_glb;

#define IS_BONDED_DSI()		(msm_dsim_glb.is_bonded_dsi)
#define IS_SYNC_NEEDED()	(msm_dsim_glb.is_sync_needed)
#define IS_MASTER_DSI_LINK(id)	(msm_dsim_glb.master_dsi_link_id == id)

static inline struct msm_dsi *dsi_mgr_get_dsi(int id)
{
	return msm_dsim_glb.dsi[id];
}

static inline struct msm_dsi *dsi_mgr_get_other_dsi(int id)
{
	return msm_dsim_glb.dsi[(id + 1) % DSI_MAX];
}

static int dsi_mgr_parse_of(struct device_node *np, int id)
{
	struct msm_dsi_manager *msm_dsim = &msm_dsim_glb;

	/* We assume 2 dsi nodes have the same information of bonded dsi and
	 * sync-mode, and only one node specifies master in case of bonded mode.
	 */
	if (!msm_dsim->is_bonded_dsi)
		msm_dsim->is_bonded_dsi = of_property_read_bool(np, "qcom,dual-dsi-mode");

	if (msm_dsim->is_bonded_dsi) {
		if (of_property_read_bool(np, "qcom,master-dsi"))
			msm_dsim->master_dsi_link_id = id;
		if (!msm_dsim->is_sync_needed)
			msm_dsim->is_sync_needed = of_property_read_bool(
					np, "qcom,sync-dual-dsi");
	}

	return 0;
}

static int dsi_mgr_setup_components(int id)
{
	struct msm_dsi *msm_dsi = dsi_mgr_get_dsi(id);
	struct msm_dsi *other_dsi = dsi_mgr_get_other_dsi(id);
	struct msm_dsi *clk_master_dsi = dsi_mgr_get_dsi(DSI_CLOCK_MASTER);
	struct msm_dsi *clk_slave_dsi = dsi_mgr_get_dsi(DSI_CLOCK_SLAVE);
	int ret;

	if (!IS_BONDED_DSI()) {
		/*
		 * Set the usecase before calling msm_dsi_host_register(), which would
		 * already program the PLL source mux based on a default usecase.
		 */
		msm_dsi_phy_set_usecase(msm_dsi->phy, MSM_DSI_PHY_STANDALONE);
		msm_dsi_host_set_phy_mode(msm_dsi->host, msm_dsi->phy);

		ret = msm_dsi_host_register(msm_dsi->host);
		if (ret)
			return ret;
	} else if (other_dsi) {
		struct msm_dsi *master_link_dsi = IS_MASTER_DSI_LINK(id) ?
							msm_dsi : other_dsi;
		struct msm_dsi *slave_link_dsi = IS_MASTER_DSI_LINK(id) ?
							other_dsi : msm_dsi;

		/*
		 * PLL0 is to drive both DSI link clocks in bonded DSI mode.
		 *
		 * Set the usecase before calling msm_dsi_host_register(), which would
		 * already program the PLL source mux based on a default usecase.
		 */
		msm_dsi_phy_set_usecase(clk_master_dsi->phy,
					MSM_DSI_PHY_MASTER);
		msm_dsi_phy_set_usecase(clk_slave_dsi->phy,
					MSM_DSI_PHY_SLAVE);
		msm_dsi_host_set_phy_mode(msm_dsi->host, msm_dsi->phy);
		msm_dsi_host_set_phy_mode(other_dsi->host, other_dsi->phy);

		/* Register slave host first, so that slave DSI device
		 * has a chance to probe, and do not block the master
		 * DSI device's probe.
		 * Also, do not check defer for the slave host,
		 * because only master DSI device adds the panel to global
		 * panel list. The panel's device is the master DSI device.
		 */
		ret = msm_dsi_host_register(slave_link_dsi->host);
		if (ret)
			return ret;
		ret = msm_dsi_host_register(master_link_dsi->host);
		if (ret)
			return ret;
	}

	return 0;
}

static int enable_phy(struct msm_dsi *msm_dsi,
		      struct msm_dsi_phy_shared_timings *shared_timings)
{
	struct msm_dsi_phy_clk_request clk_req;
	bool is_bonded_dsi = IS_BONDED_DSI();
	int ret;

	ret = msm_dsi_host_get_phy_clk_req(msm_dsi->host, &clk_req, is_bonded_dsi);
	if (ret)
		return ret;

	return msm_dsi_phy_enable(msm_dsi->phy, &clk_req, shared_timings);
}

static int
dsi_mgr_phy_enable(int id,
		   struct msm_dsi_phy_shared_timings shared_timings[DSI_MAX])
{
	struct msm_dsi *msm_dsi = dsi_mgr_get_dsi(id);
	struct msm_dsi *mdsi = dsi_mgr_get_dsi(DSI_CLOCK_MASTER);
	struct msm_dsi *sdsi = dsi_mgr_get_dsi(DSI_CLOCK_SLAVE);
	int ret;

	/* In case of bonded DSI, some registers in PHY1 have been programmed
	 * during PLL0 clock's set_rate. The PHY1 reset called by host1 here
	 * will silently reset those PHY1 registers. Therefore we need to reset
	 * and enable both PHYs before any PLL clock operation.
	 */
	if (IS_BONDED_DSI() && mdsi && sdsi) {
		if (!mdsi->phy_enabled && !sdsi->phy_enabled) {
			ret = msm_dsi_host_reset_phy(mdsi->host);
			if (ret)
				return ret;
			ret = msm_dsi_host_reset_phy(sdsi->host);
			if (ret)
				return ret;

			ret = enable_phy(mdsi,
					 &shared_timings[DSI_CLOCK_MASTER]);
			if (ret)
				return ret;
			ret = enable_phy(sdsi,
					 &shared_timings[DSI_CLOCK_SLAVE]);
			if (ret) {
				msm_dsi_phy_disable(mdsi->phy);
				return ret;
			}
		}
	} else {
		ret = msm_dsi_host_reset_phy(msm_dsi->host);
		if (ret)
			return ret;
		ret = enable_phy(msm_dsi, &shared_timings[id]);
		if (ret)
			return ret;
	}

	msm_dsi->phy_enabled = true;

	return 0;
}

static void dsi_mgr_phy_disable(int id)
{
	struct msm_dsi *msm_dsi = dsi_mgr_get_dsi(id);
	struct msm_dsi *mdsi = dsi_mgr_get_dsi(DSI_CLOCK_MASTER);
	struct msm_dsi *sdsi = dsi_mgr_get_dsi(DSI_CLOCK_SLAVE);

	/* disable DSI phy
	 * In bonded dsi configuration, the phy should be disabled for the
	 * first controller only when the second controller is disabled.
	 */
	msm_dsi->phy_enabled = false;
	if (IS_BONDED_DSI() && mdsi && sdsi) {
		if (!mdsi->phy_enabled && !sdsi->phy_enabled) {
			msm_dsi_phy_disable(sdsi->phy);
			msm_dsi_phy_disable(mdsi->phy);
		}
	} else {
		msm_dsi_phy_disable(msm_dsi->phy);
	}
}

struct dsi_bridge {
	struct drm_bridge base;
	int id;
};

#define to_dsi_bridge(x) container_of(x, struct dsi_bridge, base)

static int dsi_mgr_bridge_get_id(struct drm_bridge *bridge)
{
	struct dsi_bridge *dsi_bridge = to_dsi_bridge(bridge);
	return dsi_bridge->id;
}

static int dsi_mgr_bridge_power_on(struct drm_bridge *bridge)
{
	int id = dsi_mgr_bridge_get_id(bridge);
	struct msm_dsi *msm_dsi = dsi_mgr_get_dsi(id);
	struct mipi_dsi_host *host = msm_dsi->host;
	struct msm_dsi_phy_shared_timings phy_shared_timings[DSI_MAX];
	bool is_bonded_dsi = IS_BONDED_DSI();
	struct msm_dsi *other_dsi = is_bonded_dsi ? dsi_mgr_get_other_dsi(id) : NULL;
	int ret;

	DBG("id=%d", id);

	/* The PHY polls REFGEN_READY during bring-up. */
	ret = msm_dsi_host_enable_supplies(host);
	if (ret)
		return ret;

	if (other_dsi) {
		ret = msm_dsi_host_enable_supplies(other_dsi->host);
		if (ret)
			goto disable_supplies;
	}

	ret = dsi_mgr_phy_enable(id, phy_shared_timings);
	if (ret)
		goto phy_en_fail;

	ret = msm_dsi_host_power_on(host, &phy_shared_timings[id], is_bonded_dsi, msm_dsi->phy);
	if (ret) {
		pr_err("%s: power on host %d failed, %d\n", __func__, id, ret);
		goto host_on_fail;
	}

	if (other_dsi) {
		ret = msm_dsi_host_power_on(other_dsi->host,
					   &phy_shared_timings[other_dsi->id],
					   is_bonded_dsi, other_dsi->phy);
		if (ret) {
			pr_err("%s: power on host %d failed, %d\n",
			       __func__, other_dsi->id, ret);
			goto host1_on_fail;
		}
	}

	return 0;

host1_on_fail:
	msm_dsi_host_power_off(host);
host_on_fail:
	dsi_mgr_phy_disable(id);
phy_en_fail:
	if (other_dsi)
		msm_dsi_host_disable_supplies(other_dsi->host);
disable_supplies:
	msm_dsi_host_disable_supplies(host);
	return ret;
}

static void dsi_mgr_bridge_power_off(struct drm_bridge *bridge)
{
	int id = dsi_mgr_bridge_get_id(bridge);
	struct msm_dsi *msm_dsi = dsi_mgr_get_dsi(id);
	struct msm_dsi *other_dsi = IS_BONDED_DSI() ? dsi_mgr_get_other_dsi(id) : NULL;
	struct mipi_dsi_host *host = msm_dsi->host;

	if (other_dsi)
		msm_dsi_host_power_off(other_dsi->host);
	msm_dsi_host_power_off(host);
	dsi_mgr_phy_disable(id);
	if (other_dsi)
		msm_dsi_host_disable_supplies(other_dsi->host);
	msm_dsi_host_disable_supplies(host);
}

static void dsi_mgr_bridge_pre_enable(struct drm_bridge *bridge,
				      struct drm_atomic_commit *commit)
{
	int id = dsi_mgr_bridge_get_id(bridge);
	struct msm_dsi *msm_dsi = dsi_mgr_get_dsi(id);
	struct mipi_dsi_host *host = msm_dsi->host;
	bool is_bonded_dsi = IS_BONDED_DSI();
	struct msm_dsi *other_dsi = is_bonded_dsi ? dsi_mgr_get_other_dsi(id) : NULL;
	int ret;

	DBG("id=%d", id);

	/* Do nothing with the host if it is slave-DSI in case of bonded DSI */
	if (is_bonded_dsi && !IS_MASTER_DSI_LINK(id))
		return;

	ret = dsi_mgr_bridge_power_on(bridge);
	if (ret) {
		dev_err(&msm_dsi->pdev->dev, "Power on failed: %d\n", ret);
		return;
	}

	ret = msm_dsi_host_enable(host);
	if (ret) {
		pr_err("%s: enable host %d failed, %d\n", __func__, id, ret);
		goto host_en_fail;
	}

	if (other_dsi) {
		ret = msm_dsi_host_enable(other_dsi->host);
		if (ret) {
			pr_err("%s: enable host %d failed, %d\n",
			       __func__, other_dsi->id, ret);
			goto host1_en_fail;
		}
	}

	/*
	 * Enable before preparing the panel, disable after unpreparing, so
	 * that the panel can communicate over the DSI link.
	 */
	msm_dsi_host_enable_irq(host);
	if (other_dsi)
		msm_dsi_host_enable_irq(other_dsi->host);

	return;

host1_en_fail:
	msm_dsi_host_disable(host);
host_en_fail:
	dsi_mgr_bridge_power_off(bridge);
}

void msm_dsi_manager_tpg_enable(void)
{
	struct msm_dsi *m_dsi = dsi_mgr_get_dsi(DSI_0);
	struct msm_dsi *s_dsi = dsi_mgr_get_dsi(DSI_1);

	/* if dual dsi, trigger tpg on master first then slave */
	if (m_dsi) {
		msm_dsi_host_test_pattern_en(m_dsi->host);
		if (IS_BONDED_DSI() && s_dsi)
			msm_dsi_host_test_pattern_en(s_dsi->host);
	}
}

static void dsi_mgr_bridge_post_disable(struct drm_bridge *bridge,
					struct drm_atomic_commit *commit)
{
	int id = dsi_mgr_bridge_get_id(bridge);
	struct msm_dsi *msm_dsi = dsi_mgr_get_dsi(id);
	struct msm_dsi *other_dsi = IS_BONDED_DSI() ? dsi_mgr_get_other_dsi(id) : NULL;
	struct mipi_dsi_host *host = msm_dsi->host;
	int ret;

	DBG("id=%d", id);

	/*
	 * Atomic disable can follow a failed pre-enable. Only the bridge
	 * that still owns the PHY can touch the host, PLL and IRQ.
	 */
	if (!msm_dsi->phy_enabled)
		return;

	msm_dsi_host_disable_irq(host);
	if (other_dsi)
		msm_dsi_host_disable_irq(other_dsi->host);

	ret = msm_dsi_host_disable(host);
	if (ret)
		pr_err("%s: host %d disable failed, %d\n", __func__, id, ret);

	if (other_dsi) {
		ret = msm_dsi_host_disable(other_dsi->host);
		if (ret)
			pr_err("%s: host %d disable failed, %d\n",
			       __func__, other_dsi->id, ret);
	}

	/* Save PHY status if it is a clock source */
	msm_dsi_phy_pll_save_state(msm_dsi->phy);

	ret = msm_dsi_host_power_off(host);
	if (ret)
		pr_err("%s: host %d power off failed,%d\n", __func__, id, ret);

	if (other_dsi) {
		ret = msm_dsi_host_power_off(other_dsi->host);
		if (ret)
			pr_err("%s: host %d power off failed, %d\n",
			       __func__, other_dsi->id, ret);
	}

	dsi_mgr_phy_disable(id);
	if (other_dsi)
		msm_dsi_host_disable_supplies(other_dsi->host);
	msm_dsi_host_disable_supplies(host);
}

static void dsi_mgr_bridge_mode_set(struct drm_bridge *bridge,
		const struct drm_display_mode *mode,
		const struct drm_display_mode *adjusted_mode)
{
	int id = dsi_mgr_bridge_get_id(bridge);
	struct msm_dsi *msm_dsi = dsi_mgr_get_dsi(id);
	struct msm_dsi *other_dsi = dsi_mgr_get_other_dsi(id);
	struct mipi_dsi_host *host = msm_dsi->host;
	bool is_bonded_dsi = IS_BONDED_DSI();

	DBG("set mode: " DRM_MODE_FMT, DRM_MODE_ARG(mode));

	if (is_bonded_dsi && !IS_MASTER_DSI_LINK(id))
		return;

	msm_dsi_host_set_display_mode(host, adjusted_mode);
	if (is_bonded_dsi && other_dsi)
		msm_dsi_host_set_display_mode(other_dsi->host, adjusted_mode);
}

static enum drm_mode_status dsi_mgr_bridge_mode_valid(struct drm_bridge *bridge,
						      const struct drm_display_info *info,
						      const struct drm_display_mode *mode)
{
	int id = dsi_mgr_bridge_get_id(bridge);
	struct msm_dsi *msm_dsi = dsi_mgr_get_dsi(id);
	struct mipi_dsi_host *host = msm_dsi->host;
	struct platform_device *pdev = msm_dsi->pdev;
	struct dev_pm_opp *opp;
	unsigned long byte_clk_rate;

	byte_clk_rate = dsi_byte_clk_get_rate(host, IS_BONDED_DSI(), mode);
	if (!byte_clk_rate)
		return MODE_CLOCK_RANGE;

	opp = dev_pm_opp_find_freq_ceil(&pdev->dev, &byte_clk_rate);
	if (!IS_ERR(opp)) {
		dev_pm_opp_put(opp);
	} else if (PTR_ERR(opp) == -ERANGE) {
		/*
		 * An empty table is created by devm_pm_opp_set_clkname() even
		 * if there is none. Thus find_freq_ceil will still return
		 * -ERANGE in such case.
		 */
		if (dev_pm_opp_get_opp_count(&pdev->dev) != 0)
			return MODE_CLOCK_RANGE;
	} else {
			return MODE_ERROR;
	}

	return msm_dsi_host_check_dsc(host, mode);
}

static int dsi_mgr_bridge_attach(struct drm_bridge *bridge,
				 struct drm_encoder *encoder,
				 enum drm_bridge_attach_flags flags)
{
	int id = dsi_mgr_bridge_get_id(bridge);
	struct msm_dsi *msm_dsi = dsi_mgr_get_dsi(id);

	return drm_bridge_attach(encoder, msm_dsi->next_bridge,
				 bridge, flags);
}

static const struct drm_bridge_funcs dsi_mgr_bridge_funcs = {
	.atomic_create_state = drm_atomic_helper_bridge_create_state,
	.atomic_destroy_state = drm_atomic_helper_bridge_destroy_state,
	.atomic_duplicate_state = drm_atomic_helper_bridge_duplicate_state,
	.attach = dsi_mgr_bridge_attach,
	.atomic_pre_enable = dsi_mgr_bridge_pre_enable,
	.atomic_post_disable = dsi_mgr_bridge_post_disable,
	.mode_set = dsi_mgr_bridge_mode_set,
	.mode_valid = dsi_mgr_bridge_mode_valid,
};

const char *msm_dsi_oneplus_panel_name(const struct device_node *np)
{
	if (of_device_is_compatible(np, "samsung,oneplus-dsc"))
		return "samsung dsc cmd mode oneplus dsi panel";
	if (of_device_is_compatible(np, "samsung,s6e3fc2x01-oneplus-7"))
		return "samsung s6e3fc2x01 cmd mode dsi panel";

	return NULL;
}

static void dsi_mgr_put_connector_capabilities(struct drm_device *dev, void *data)
{
	drm_property_blob_put(data);
}

static int dsi_mgr_attach_panel_capabilities(struct msm_dsi *msm_dsi,
					     struct drm_connector *connector,
					     const char *name)
{
	struct drm_device *dev = connector->dev;
	struct drm_property_blob *blob;
	struct drm_property *property;
	char info[128];
	const char *mode;
	int len, ret;

	/* The Android composer reads the primary display role from this blob. */
	mode = msm_dsi_host_get_mode_flags(msm_dsi->host) & MIPI_DSI_MODE_VIDEO ?
		"video" : "command";
	len = scnprintf(info, sizeof(info), "display type=primary\n"
			"panel name=%s\npanel mode=%s\n", name, mode);

	property = drm_property_create(dev, DRM_MODE_PROP_BLOB | DRM_MODE_PROP_IMMUTABLE,
				       "capabilities", 0);
	if (!property)
		return -ENOMEM;

	blob = drm_property_create_blob(dev, len, info);
	if (IS_ERR(blob))
		return PTR_ERR(blob);

	ret = drmm_add_action_or_reset(dev, dsi_mgr_put_connector_capabilities, blob);
	if (ret)
		return ret;

	drm_object_attach_property(&connector->base, property, blob->base.id);

	return 0;
}

struct dsi_panel_topology {
	struct drm_property *property;
	struct drm_property_blob *blob;
	const char *timing;
	unsigned long bit_clk_rate;
};

static void dsi_mgr_put_panel_topology(struct drm_device *dev, void *data)
{
	struct dsi_panel_topology *topology = data;

	drm_property_blob_put(topology->blob);
}

static void dsi_mgr_update_panel_topology(struct drm_connector *connector,
					  void *data)
{
	static const char format[] = "mode_name=%s\n%s%s";
	struct dsi_panel_topology *topology = data;
	struct drm_device *dev = connector->dev;
	struct list_head *modes = &connector->modes;
	const struct drm_display_mode *mode;
	char link_rate[sizeof("bit_clk_rate=18446744073709551615\n")] = {};
	char stack_info[320];
	size_t size, len = 0;
	char *info = NULL;
	int ret = 0;

	/* The composer expects one topology record per probed mode. */
	if (!list_empty(modes)) {
		if (topology->bit_clk_rate)
			scnprintf(link_rate, sizeof(link_rate), "bit_clk_rate=%lu\n",
				  topology->bit_clk_rate);

		size = array_size(list_count_nodes(modes),
				  sizeof(format) + DRM_DISPLAY_MODE_LEN +
				  strlen(link_rate) + strlen(topology->timing));
		if (size <= sizeof(stack_info)) {
			info = stack_info;
			size = sizeof(stack_info);
		} else {
			info = kmalloc(size, GFP_KERNEL);
		}
		if (info)
			list_for_each_entry(mode, modes, head)
				len += scnprintf(info + len, size - len, format,
						 mode->name, link_rate, topology->timing);
	}

	drm_modeset_lock(&dev->mode_config.connection_mutex, NULL);
	if (!topology->blob || topology->blob->length != len ||
	    memcmp(topology->blob->data, info, len))
		ret = drm_property_replace_global_blob(dev, &topology->blob, len,
						       info, &connector->base,
						       topology->property);
	if (ret) {
		drm_dbg_kms(dev, "could not publish panel topology: %d\n", ret);
		drm_property_replace_global_blob(dev, &topology->blob, 0, NULL,
						 &connector->base, topology->property);
	}
	drm_modeset_unlock(&dev->mode_config.connection_mutex);
	if (info != stack_info)
		kfree(info);
}

static int dsi_mgr_attach_panel_topology(struct msm_dsi *msm_dsi,
					 struct drm_connector *connector)
{
	struct drm_device *dev = connector->dev;
	struct dsi_panel_topology *topology;
	int ret;

	topology = drmm_kzalloc(dev, sizeof(*topology), GFP_KERNEL);
	if (!topology)
		return -ENOMEM;

	/* The uncompressed OnePlus 7 uses a single mixer and the 14 ms default. */
	topology->timing = msm_dsi_get_dsc_config(msm_dsi) ?
		"topology=sde_dualpipe_dscmerge\nmdp_transfer_time_us=8000\n" :
		"topology=sde_singlepipe\nmdp_transfer_time_us=14000\n";
	topology->bit_clk_rate = msm_dsi_host_get_fixed_bit_clk_rate(msm_dsi->host);
	topology->property = drm_property_create(dev,
						 DRM_MODE_PROP_BLOB |
						 DRM_MODE_PROP_IMMUTABLE,
						 "mode_properties", 0);
	if (!topology->property)
		return -ENOMEM;

	ret = drmm_add_action_or_reset(dev, dsi_mgr_put_panel_topology, topology);
	if (ret)
		return ret;

	drm_object_attach_property(&connector->base, topology->property, 0);
	drm_bridge_connector_set_mode_probe(connector, dsi_mgr_update_panel_topology,
					    topology);

	return 0;
}

/* initialize bridge */
int msm_dsi_manager_connector_init(struct msm_dsi *msm_dsi,
				   struct drm_encoder *encoder)
{
	struct drm_device *dev = msm_dsi->dev;
	struct drm_bridge *panel_bridge = msm_dsi->next_bridge;
	struct drm_bridge *bridge;
	struct dsi_bridge *dsi_bridge;
	struct drm_connector *connector;
	const char *name;
	int ret;

	dsi_bridge = devm_drm_bridge_alloc(msm_dsi->dev->dev, struct dsi_bridge, base,
					   &dsi_mgr_bridge_funcs);
	if (IS_ERR(dsi_bridge))
		return PTR_ERR(dsi_bridge);

	dsi_bridge->id = msm_dsi->id;

	bridge = &dsi_bridge->base;

	ret = devm_drm_bridge_add(msm_dsi->dev->dev, bridge);
	if (ret)
		return ret;

	ret = drm_bridge_attach(encoder, bridge, NULL, DRM_BRIDGE_ATTACH_NO_CONNECTOR);
	if (ret)
		return ret;

	connector = drm_bridge_connector_init(dev, encoder);
	if (IS_ERR(connector)) {
		DRM_ERROR("Unable to create bridge connector\n");
		return PTR_ERR(connector);
	}

	if (msm_dsi->id != DSI_0 || !panel_bridge || !drm_bridge_is_panel(panel_bridge))
		return 0;

	name = msm_dsi_oneplus_panel_name(panel_bridge->of_node);
	if (!name)
		return 0;

	ret = dsi_mgr_attach_panel_capabilities(msm_dsi, connector, name);
	if (ret || msm_dsi_is_bonded_dsi(msm_dsi))
		return ret;

	ret = dsi_mgr_attach_panel_topology(msm_dsi, connector);
	if (ret || !msm_dsi_is_cmd_mode(msm_dsi))
		return ret;

	ret = drm_connector_attach_legacy_lp_property(connector);
	if (ret)
		return ret;

	return drm_connector_attach_legacy_retire_fence(connector);
}

int msm_dsi_manager_cmd_xfer(int id, const struct mipi_dsi_msg *msg)
{
	struct msm_dsi *msm_dsi = dsi_mgr_get_dsi(id);
	struct msm_dsi *msm_dsi0 = dsi_mgr_get_dsi(DSI_0);
	struct mipi_dsi_host *host = msm_dsi->host;
	bool is_read = (msg->rx_buf && msg->rx_len);
	bool need_sync = (IS_SYNC_NEEDED() && !is_read);
	int ret;

	if (!msg->tx_buf || !msg->tx_len)
		return 0;

	/* In bonded master case, panel requires the same commands sent to
	 * both DSI links. Host issues the command trigger to both links
	 * when DSI_1 calls the cmd transfer function, no matter it happens
	 * before or after DSI_0 cmd transfer.
	 */
	if (need_sync && (id == DSI_0))
		return is_read ? msg->rx_len : msg->tx_len;

	if (need_sync && msm_dsi0) {
		ret = msm_dsi_host_xfer_prepare(msm_dsi0->host, msg);
		if (ret) {
			pr_err("%s: failed to prepare non-trigger host, %d\n",
				__func__, ret);
			return ret;
		}
	}
	ret = msm_dsi_host_xfer_prepare(host, msg);
	if (ret) {
		pr_err("%s: failed to prepare host, %d\n", __func__, ret);
		goto restore_host0;
	}

	ret = is_read ? msm_dsi_host_cmd_rx(host, msg) :
			msm_dsi_host_cmd_tx(host, msg);

	msm_dsi_host_xfer_restore(host, msg);

restore_host0:
	if (need_sync && msm_dsi0)
		msm_dsi_host_xfer_restore(msm_dsi0->host, msg);

	return ret;
}

bool msm_dsi_manager_cmd_xfer_trigger(int id, u32 dma_base, u32 len)
{
	struct msm_dsi *msm_dsi = dsi_mgr_get_dsi(id);
	struct msm_dsi *msm_dsi0 = dsi_mgr_get_dsi(DSI_0);
	struct mipi_dsi_host *host = msm_dsi->host;

	if (IS_SYNC_NEEDED() && (id == DSI_0))
		return false;

	if (IS_SYNC_NEEDED() && msm_dsi0)
		msm_dsi_host_cmd_xfer_commit(msm_dsi0->host, dma_base, len);

	msm_dsi_host_cmd_xfer_commit(host, dma_base, len);

	return true;
}

int msm_dsi_manager_register(struct msm_dsi *msm_dsi)
{
	struct msm_dsi_manager *msm_dsim = &msm_dsim_glb;
	int id = msm_dsi->id;
	int ret;

	if (id >= DSI_MAX) {
		pr_err("%s: invalid id %d\n", __func__, id);
		return -EINVAL;
	}

	if (msm_dsim->dsi[id]) {
		pr_err("%s: dsi%d already registered\n", __func__, id);
		return -EBUSY;
	}

	msm_dsim->dsi[id] = msm_dsi;

	ret = dsi_mgr_parse_of(msm_dsi->pdev->dev.of_node, id);
	if (ret) {
		pr_err("%s: failed to parse OF DSI info\n", __func__);
		goto fail;
	}

	ret = dsi_mgr_setup_components(id);
	if (ret) {
		pr_err("%s: failed to register mipi dsi host for DSI %d: %d\n",
			__func__, id, ret);
		goto fail;
	}

	return 0;

fail:
	msm_dsim->dsi[id] = NULL;
	return ret;
}

void msm_dsi_manager_unregister(struct msm_dsi *msm_dsi)
{
	struct msm_dsi_manager *msm_dsim = &msm_dsim_glb;

	if (msm_dsi->host)
		msm_dsi_host_unregister(msm_dsi->host);

	if (msm_dsi->id >= 0)
		msm_dsim->dsi[msm_dsi->id] = NULL;
}

bool msm_dsi_is_bonded_dsi(struct msm_dsi *msm_dsi)
{
	return IS_BONDED_DSI();
}

bool msm_dsi_is_master_dsi(struct msm_dsi *msm_dsi)
{
	return IS_MASTER_DSI_LINK(msm_dsi->id);
}

const char *msm_dsi_get_te_source(struct msm_dsi *msm_dsi)
{
	return msm_dsi->te_source;
}
