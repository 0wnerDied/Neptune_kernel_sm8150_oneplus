/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2017-2020, The Linux Foundation. All rights reserved.
 */

#ifndef __ICNSS_PRIVATE_H__
#define __ICNSS_PRIVATE_H__

#include <linux/atomic.h>
#include <linux/completion.h>
#include <linux/kobject.h>
#include <linux/kref.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/soc/qcom/qmi.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/workqueue.h>
#include <soc/qcom/icnss.h>

#include "icnss_dump.h"
#include "icnss_msa.h"
#include "icnss_pdr.h"
#include "icnss_smmu.h"
#include "icnss_wake.h"

struct clk;
struct platform_device;
struct regulator;

#define ICNSS_VREG_COUNT		5
#define ICNSS_CLK_COUNT			2

#define ICNSS_EVENT_SYNC		BIT(0)
#define ICNSS_EVENT_UNINTERRUPTIBLE	BIT(1)
#define ICNSS_EVENT_SYNC_UNINTERRUPTIBLE \
	(ICNSS_EVENT_SYNC | ICNSS_EVENT_UNINTERRUPTIBLE)

#define WLFW_MAX_TIMESTAMP_LEN		32
#define WLFW_MAX_NUM_MEMORY_REGIONS	2
#define WLFW_MAX_DATA_SIZE		6144
#define WLFW_MAX_STR_LEN		16
#define WLFW_MAX_NUM_CE			12
#define WLFW_MAX_NUM_SVC		24
#define WLFW_MAX_NUM_SHADOW_REG		24

enum icnss_debug_quirks {
	HW_ALWAYS_ON,
	HW_DEBUG_ENABLE,
	SKIP_QMI,
	HW_ONLY_TOP_LEVEL_RESET,
	RECOVERY_DISABLE,
	SSR_ONLY,
	PDR_ONLY,
	FW_REJUVENATE_ENABLE,
};

extern uint64_t dynamic_feature_mask;
extern unsigned long quirks;

enum icnss_driver_event_type {
	ICNSS_DRIVER_EVENT_SERVER_ARRIVE,
	ICNSS_DRIVER_EVENT_SERVER_EXIT,
	ICNSS_DRIVER_EVENT_FW_READY_IND,
	ICNSS_DRIVER_EVENT_REGISTER_DRIVER,
	ICNSS_DRIVER_EVENT_UNREGISTER_DRIVER,
	ICNSS_DRIVER_EVENT_PD_SERVICE_DOWN,
	ICNSS_DRIVER_EVENT_MODEM_AFTER_SHUTDOWN,
	ICNSS_DRIVER_EVENT_FW_EARLY_CRASH_IND,
	ICNSS_DRIVER_EVENT_IDLE_SHUTDOWN,
	ICNSS_DRIVER_EVENT_IDLE_RESTART,
	ICNSS_DRIVER_EVENT_MAX,
};

struct icnss_event_server_arrive_data {
	unsigned int node;
	unsigned int port;
};

struct icnss_event_pd_service_down_data {
	bool crashed;
	bool fw_rejuvenate;
};

union icnss_event_data {
	struct icnss_event_server_arrive_data server_arrive;
	struct icnss_event_pd_service_down_data pd_down;
	void *ptr;
};

struct icnss_driver_event {
	struct list_head list;
	struct kref refcount;
	struct completion complete;
	enum icnss_driver_event_type type;
	bool sync;
	int ret;
	union icnss_event_data data;
};

enum icnss_driver_state {
	ICNSS_WLFW_CONNECTED,
	ICNSS_POWER_ON,
	ICNSS_FW_READY,
	ICNSS_DRIVER_PROBED,
	ICNSS_PM_SUSPEND,
	ICNSS_PM_SUSPEND_NOIRQ,
	ICNSS_SSR_REGISTERED,
	ICNSS_PDR_REGISTERED,
	ICNSS_PD_RESTART,
	ICNSS_MSA0_ASSIGNED,
	ICNSS_WLFW_EXISTS,
	ICNSS_SHUTDOWN_DONE,
	ICNSS_HOST_TRIGGERED_PDR,
	ICNSS_FW_DOWN,
	ICNSS_DRIVER_UNLOADING,
	ICNSS_REJUVENATE,
	ICNSS_MODE_ON,
	ICNSS_BLOCK_SHUTDOWN,
	ICNSS_PDR,
	ICNSS_MODEM_CRASHED,
	ICNSS_MODEM_SHUTDOWN,
	ICNSS_PDR_ONLINE,
	ICNSS_PDR_STOPPING,
	ICNSS_MODEM_FATAL,
};

struct ce_irq_list {
	int irq;
	irqreturn_t (*handler)(int, void *);
};

struct icnss_vreg_info {
	struct regulator *reg;
	const char *name;
	u32 min_v;
	u32 max_v;
	u32 load_ua;
	unsigned long settle_delay;
	bool required;
	bool voltage_set;
	bool load_set;
	bool mode_set;
	bool enabled;
};

struct icnss_clk_info {
	struct clk *handle;
	const char *name;
	u32 freq;
	bool required;
};

struct wlfw_rf_chip_info {
	u32 chip_id;
	u32 chip_family;
};

struct wlfw_fw_version_info {
	u32 fw_version;
	char fw_build_timestamp[WLFW_MAX_TIMESTAMP_LEN + 1];
};

struct icnss_priv {
	struct platform_device *pdev;
	struct icnss_driver_ops *ops;
	int fw_init_error;
	struct ce_irq_list ce_irq_list[ICNSS_MAX_IRQ_REGISTRATIONS];
	struct icnss_vreg_info vregs[ICNSS_VREG_COUNT];
	struct icnss_clk_info clks[ICNSS_CLK_COUNT];
	u32 ce_irqs[ICNSS_MAX_IRQ_REGISTRATIONS];
	phys_addr_t mem_base_pa;
	void __iomem *mem_base_va;
	struct icnss_smmu *smmu;
	struct qmi_handle qmi;
	struct list_head event_list;
	spinlock_t event_lock;
	struct work_struct event_work;
	struct delayed_work boot_watch;
	const char *boot_reason;
	const char *wcnss_reason;
	u8 wcnss_reason_len;
	char boot_sample[64];
	u8 sample_size;
	unsigned long next_sample;
	struct workqueue_struct *event_wq;
	phys_addr_t msa_pa;
	u32 msa_mem_size;
	void *msa_va;
	unsigned long state;
	struct wlfw_rf_chip_info chip_info;
	u32 board_id;
	u32 soc_id;
	struct wlfw_fw_version_info fw_version_info;
	u64 wmi_fw_version;
	u32 nr_mem_region;
	struct icnss_mem_region_info mem_region[WLFW_MAX_NUM_MEMORY_REGIONS];
	struct mutex on_off_lock;
	struct mutex fw_down_lock; /* serializes FW_DOWN uevent delivery */
	struct icnss_pdr pdr;
	void *modem_notify_handler;
	struct notifier_block modem_ssr_nb;
	struct icnss_wake wake;
	struct icnss_dump *msa0_dump;
	bool early_crash_ind;
	bool is_hyp_disabled;
	bool clk_active;
	bool qdss_suspended;
	u32 fw_error_fatal_irq;
	u32 fw_early_crash_irq;
	struct completion unblock_shutdown;
	struct kobject *icnss_kobject;
	atomic_t is_shutdown;
	bool is_ssr;
};

int icnss_call_driver_uevent(struct icnss_priv *priv,
			     enum icnss_uevent uevent, void *data);
int icnss_driver_event_post(struct icnss_priv *priv,
			    enum icnss_driver_event_type type,
			    u32 flags, const union icnss_event_data *data);

#endif /* __ICNSS_PRIVATE_H__ */
