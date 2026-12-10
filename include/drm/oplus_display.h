/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _DRM_OPLUS_DISPLAY_H
#define _DRM_OPLUS_DISPLAY_H

#if IS_ENABLED(CONFIG_DRM_PANEL_SAMSUNG_ONEPLUS_DSC)
void oplus_display_notify_fp_state(int x, int y, int touch_state);
#else
static inline void oplus_display_notify_fp_state(int x, int y, int touch_state)
{
}
#endif

#endif /* _DRM_OPLUS_DISPLAY_H */
