/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_QCOM_EARLY_WDT_H__
#define __LINUX_QCOM_EARLY_WDT_H__

#include <linux/errno.h>
#include <linux/types.h>

struct device_node;

#if IS_ENABLED(CONFIG_QCOM_EARLY_WDT)
void qcom_early_wdt_pet(void);
bool qcom_early_wdt_begin_handoff(struct device_node *np);
void qcom_early_wdt_abort_handoff(void);
void qcom_early_wdt_finish_handoff(void);
void qcom_early_wdt_complete_boot(void);
void qcom_early_wdt_set_fastboot_cookie(void);
void qcom_early_wdt_cancel_boot_rescue(void);
bool qcom_early_wdt_expire_boot_rescue(void);
#else
static inline void qcom_early_wdt_pet(void) {}
static inline bool qcom_early_wdt_begin_handoff(struct device_node *np) { return false; }
static inline void qcom_early_wdt_abort_handoff(void) {}
static inline void qcom_early_wdt_finish_handoff(void) {}
static inline void qcom_early_wdt_complete_boot(void) {}
static inline void qcom_early_wdt_set_fastboot_cookie(void) {}
static inline void qcom_early_wdt_cancel_boot_rescue(void) {}
static inline bool qcom_early_wdt_expire_boot_rescue(void) { return false; }
#endif

#if IS_REACHABLE(CONFIG_POWER_RESET_QCOM_PON)
void qcom_pon_set_bootloader_mode(void);
int qcom_pon_clear_bootloader_mode(void);
#else
static inline void qcom_pon_set_bootloader_mode(void) {}
static inline int qcom_pon_clear_bootloader_mode(void) { return -ENODEV; }
#endif

#endif /* __LINUX_QCOM_EARLY_WDT_H__ */
