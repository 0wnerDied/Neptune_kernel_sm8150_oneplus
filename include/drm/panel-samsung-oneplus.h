/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _DRM_PANEL_SAMSUNG_ONEPLUS_H
#define _DRM_PANEL_SAMSUNG_ONEPLUS_H

#include <drm/msm_dpu.h>
#include <linux/notifier.h>

#if IS_ENABLED(CONFIG_DRM_PANEL_SAMSUNG_ONEPLUS_DSC)
unsigned int oneplus_panel_get_refresh_rate(void);
enum msm_dpu_panel_power_state samsung_oneplus_panel_get_power_state(void);
int samsung_oneplus_panel_register_notifier(struct notifier_block *nb);
int samsung_oneplus_panel_unregister_notifier(struct notifier_block *nb);
int samsung_oneplus_panel_register_vrefresh_notifier(struct notifier_block *nb);
int samsung_oneplus_panel_unregister_vrefresh_notifier(struct notifier_block *nb);
#else
static inline unsigned int oneplus_panel_get_refresh_rate(void)
{
	return 60;
}

static inline enum msm_dpu_panel_power_state
samsung_oneplus_panel_get_power_state(void)
{
	return MSM_DPU_PANEL_ON;
}

static inline int
samsung_oneplus_panel_register_notifier(struct notifier_block *nb)
{
	return 0;
}

static inline int
samsung_oneplus_panel_unregister_notifier(struct notifier_block *nb)
{
	return 0;
}

static inline int
samsung_oneplus_panel_register_vrefresh_notifier(struct notifier_block *nb)
{
	return 0;
}

static inline int
samsung_oneplus_panel_unregister_vrefresh_notifier(struct notifier_block *nb)
{
	return 0;
}
#endif

#endif /* _DRM_PANEL_SAMSUNG_ONEPLUS_H */
