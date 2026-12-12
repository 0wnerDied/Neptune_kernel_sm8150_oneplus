/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SM8150_NPU_H
#define __SM8150_NPU_H

#include <linux/cdev.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/device.h>
#include <linux/interconnect.h>
#include <linux/interrupt.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/sizes.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#define NPU_PAS_ID			23
#define NPU_MAX_NETWORKS		32
#define NPU_MAX_PATCHES			160
#define NPU_IPC_OFFSET			SZ_64K
#define NPU_CORE_CLOCKS			18
#define NPU_POST_CLOCKS			2
#define NPU_BOOT_TIMEOUT_US		1000000

#define NPU_HW_VERSION			0x0000
#define NPU_FW_STATUS			0x0100
#define NPU_FW_READY			BIT(3)
#define NPU_FW_SHUTDOWN			BIT(12)
#define NPU_HOST_STATUS			0x0104
#define NPU_HOST_IPC_READY		BIT(0)
#define NPU_HOST_GATE_CLOCKS		BIT(2)
#define NPU_HOST_QUEUE			0x0108
#define NPU_FW_EVENT			0x010c
#define NPU_DSP_STATUS			0x0110

enum npu_command {
	NPU_CMD_LOAD = 1,
	NPU_CMD_UNLOAD = 2,
	NPU_CMD_EXECUTE = 3,
	NPU_CMD_SHUTDOWN = 7,
	NPU_CMD_LOAD_V2 = 9,
	NPU_CMD_EXECUTE_V2 = 10,
	NPU_CMD_SET_PROP = 11,
	NPU_CMD_GET_PROP = 12,
};

enum npu_message {
	NPU_MSG_LOAD = 0x10001,
	NPU_MSG_UNLOAD = 0x10002,
	NPU_MSG_EXECUTE = 0x10003,
	NPU_MSG_EXECUTE_V2 = 0x10006,
	NPU_MSG_SET_PROP = 0x10007,
	NPU_MSG_GET_PROP = 0x10008,
	NPU_MSG_NOTIFY = 0x10010,
};

struct npu_cmd {
	u32 size;
	u32 type;
	u32 id;
	u32 flags;
	u32 data[];
};

struct npu_msg {
	u32 size;
	u32 type;
	u32 status;
	u32 id;
	u32 flags;
	u32 data[];
};

struct platform_device;
struct npu_client;
struct npu_buffer;
struct qcom_pas_context;
struct llcc_slice_desc;
struct qmp;
struct regmap;

struct npu_rm;

struct npu_network {
	struct npu_client *owner;
	struct npu_buffer *buf;
	u32 handle;
	u32 initial_mode;
	u32 mode;
};

struct npu_level {
	unsigned long core;
	unsigned long cal;
	u32 cx;
	u32 corner;
};

struct npu {
	struct device *dev;
	struct device *cx;
	struct device *gdsc;
	struct npu_rm *rm;
	struct device node;
	struct cdev cdev;
	struct list_head clients;
	/* Serializes userspace requests, power transitions and teardown. */
	struct mutex lock;
	bool removed;

	void __iomem *tcm;
	void __iomem *core;
	struct regmap *cc;
	struct qcom_pas_context *pas;
	struct qmp *qmp;
	struct llcc_slice_desc *cache;
	const char *firmware;
	struct clk_bulk_data clks[NPU_CORE_CLOCKS];
	struct clk_bulk_data post[NPU_POST_CLOCKS];
	struct icc_bulk_data paths[2];
	struct icc_bwmon *bwmon;
	int irqs[3];
	bool calibrated;
	bool powered;
	bool running;
	bool manual_fw;
	bool manual_power;
	bool shutdown_failed;
	struct work_struct auth_work;
	int auth_result;
	u32 users;
	u32 dcvs_mode;
	u32 unload_delay_ms;
	struct delayed_work unload_work;
	u32 hw_version;

	const struct npu_level *levels;
	u32 num_levels;
	u32 level;
	u32 thermal;
	u32 override;
	u32 activity;
	struct work_struct update_work;
	struct npu_network networks[NPU_MAX_NETWORKS];

	/* The IPC interrupt completes at most one serialized transaction. */
	spinlock_t ipc_lock;
	struct completion done;
	struct work_struct fault_work;
	u32 sequence;
	u32 expected;
	bool failed;
	bool stopping;
	struct npu_cmd *cmd;
	struct npu_msg *reply;
	struct npu_msg *rx;
};

int npu_ipc_request(struct platform_device *pdev, struct npu *npu);
int npu_ipc_init(struct npu *npu);
void npu_ipc_enable(struct npu *npu);
void npu_ipc_disable(struct npu *npu);
void npu_ipc_shutdown(struct npu *npu);
int npu_xfer(struct npu *npu, enum npu_command cmd, u32 flags, size_t len);

int npu_power_init(struct platform_device *pdev, struct npu *npu);
int npu_power_on(struct npu *npu);
void npu_power_off(struct npu *npu);
int npu_fw_get(struct npu *npu);
void npu_fw_put(struct npu *npu);
void npu_abort(struct npu *npu);
int npu_update_level(struct npu *npu);

int npu_rm_register(struct npu *npu);
void npu_rm_unregister(struct npu *npu);
u32 npu_rm_corner(struct npu *npu, u32 corner);
u32 npu_rm_limit(struct npu *npu);
void npu_rm_ack(struct npu *npu, u32 corner);
void npu_rm_activity(struct npu *npu, bool active);

void npu_clients_remove(struct npu *npu);
int npu_set_fw(struct npu *npu, bool enable);
int npu_set_dcvs(struct npu *npu, u32 value);
void npu_fw_release(struct npu *npu);
void npu_power_shutdown(struct npu *npu);
extern const struct file_operations npu_fops;

#endif
