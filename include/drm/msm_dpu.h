/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __DRM_MSM_DPU_H__
#define __DRM_MSM_DPU_H__

#include <linux/errno.h>
#include <linux/kconfig.h>
#include <linux/types.h>

struct drm_connector;
struct drm_display_mode;
struct mipi_dsi_host;

#if IS_REACHABLE(CONFIG_DRM_MSM) && IS_ENABLED(CONFIG_DRM_MSM_DSI)
bool msm_dsi_has_boot_link(struct mipi_dsi_host *host);
#else
static inline bool msm_dsi_has_boot_link(struct mipi_dsi_host *host)
{
	return false;
}
#endif

enum msm_dpu_panel_power_state {
	MSM_DPU_PANEL_OFF,
	MSM_DPU_PANEL_DOZE_LP1,
	MSM_DPU_PANEL_DOZE_LP2,
	MSM_DPU_PANEL_ON,
};

struct msm_dpu_panel_ops {
	bool (*can_seamless_switch)(void *data,
				    const struct drm_display_mode *old_mode,
				    const struct drm_display_mode *new_mode);
	int (*seamless_switch)(void *data, const struct drm_display_mode *mode);
	void (*lp_mode_changed)(void *data, enum msm_dpu_panel_power_state state);
};

enum msm_dpu_fingerprint_request {
	MSM_DPU_FINGERPRINT_DIM,
	MSM_DPU_FINGERPRINT_PRESS,
	MSM_DPU_FINGERPRINT_DIM_DOZE,
	MSM_DPU_FINGERPRINT_AUTH_DONE,
};

enum msm_dpu_fingerprint_scene {
	MSM_DPU_FINGERPRINT_NORMAL,
	MSM_DPU_FINGERPRINT_DOZE,
};

struct msm_dpu_fingerprint_panel_ops {
	int (*read_dim_alpha)(void *data, enum msm_dpu_fingerprint_scene scene);
	int (*set_hbm)(void *data, enum msm_dpu_fingerprint_scene scene, bool enable);
	void (*report_ready)(void *data, bool ready);
};

#define MSM_DPU_PCC_IDENTITY	0x8000U

struct msm_dpu_dc_dimming {
	bool enable;
	u16 r_pcc;
	u16 g_pcc;
	u16 b_pcc;
};

static inline bool msm_dpu_dc_dimming_equal(struct msm_dpu_dc_dimming a,
					    struct msm_dpu_dc_dimming b)
{
	if (!a.enable && !b.enable)
		return true;

	return a.enable == b.enable &&
	       a.r_pcc == b.r_pcc &&
	       a.g_pcc == b.g_pcc &&
	       a.b_pcc == b.b_pcc;
}

/*
 * prepare() returns one if finish() needs a confirmed transfer, zero if
 * no backlight change is pending, or a negative error from panel I/O.
 */
struct msm_dpu_dc_dimming_ops {
	struct msm_dpu_dc_dimming (*read)(void *data, unsigned int vrefresh,
					  enum msm_dpu_panel_power_state power_state);
	int (*prepare)(void *data, struct msm_dpu_dc_dimming dimming);
	int (*finish)(void *data, struct msm_dpu_dc_dimming dimming);
};

#if IS_REACHABLE(CONFIG_DRM_MSM) && IS_ENABLED(CONFIG_DRM_MSM_DPU)
int msm_dpu_register_fingerprint_panel(struct drm_connector *connector,
				       const struct msm_dpu_fingerprint_panel_ops *ops,
				       void *data);
void msm_dpu_unregister_fingerprint_panel(struct drm_connector *connector);
int msm_dpu_set_fingerprint_request(struct drm_connector *connector,
				    enum msm_dpu_fingerprint_request request, bool enable);
int msm_dpu_register_dc_dimming_panel(struct drm_connector *connector,
				      const struct msm_dpu_dc_dimming_ops *ops,
				      void *data);
void msm_dpu_unregister_dc_dimming_panel(struct drm_connector *connector);
int msm_dpu_update_dc_dimming(struct drm_connector *connector);
bool msm_dpu_dc_dimming_commit_active(struct drm_connector *connector);
int msm_dpu_register_panel_ops(struct drm_connector *connector,
			       const struct msm_dpu_panel_ops *ops,
			       void *data);
void msm_dpu_unregister_panel_ops(struct drm_connector *connector);
bool msm_dpu_report_panel_dead(struct drm_connector *connector);
int msm_dpu_set_dither(struct drm_connector *connector, bool enable);
#else
static inline int
msm_dpu_register_fingerprint_panel(struct drm_connector *connector,
				   const struct msm_dpu_fingerprint_panel_ops *ops,
				   void *data)
{
	return -EOPNOTSUPP;
}

static inline void
msm_dpu_unregister_fingerprint_panel(struct drm_connector *connector) {}

static inline int
msm_dpu_set_fingerprint_request(struct drm_connector *connector,
				enum msm_dpu_fingerprint_request request, bool enable)
{
	return -EOPNOTSUPP;
}

static inline int
msm_dpu_register_dc_dimming_panel(struct drm_connector *connector,
				  const struct msm_dpu_dc_dimming_ops *ops,
				  void *data)
{
	return -EOPNOTSUPP;
}

static inline void
msm_dpu_unregister_dc_dimming_panel(struct drm_connector *connector) {}

static inline int msm_dpu_update_dc_dimming(struct drm_connector *connector)
{
	return -EOPNOTSUPP;
}

static inline bool
msm_dpu_dc_dimming_commit_active(struct drm_connector *connector)
{
	return false;
}

static inline int
msm_dpu_register_panel_ops(struct drm_connector *connector,
			   const struct msm_dpu_panel_ops *ops,
			   void *data)
{
	return -EOPNOTSUPP;
}

static inline void
msm_dpu_unregister_panel_ops(struct drm_connector *connector) {}

static inline bool
msm_dpu_report_panel_dead(struct drm_connector *connector)
{
	return false;
}

static inline int msm_dpu_set_dither(struct drm_connector *connector, bool enable)
{
	return -EOPNOTSUPP;
}
#endif

#endif
