/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef CAMSS_ICP_HFI_H
#define CAMSS_ICP_HFI_H

#include <linux/completion.h>
#include <linux/mutex.h>
#include <linux/sizes.h>
#include <linux/spinlock.h>
#include <linux/types.h>

#define ICP_HFI_SHARED_IOVA	0x07400000
#define ICP_HFI_SHARED_SIZE	0x0c800000
#define ICP_HFI_REGION_IOVA	0x13a00000
#define ICP_HFI_REGION_SIZE	(SZ_2M + SZ_1M)

struct device;
struct icp_hfi_memory;

struct camss_icp_caps {
	u32 firmware;
	u32 api;
	u32 a5;
	u32 ipe[2];
	u32 bps;
	u8 num_ipe;
	u8 num_bps;
};

struct camss_icp_hfi {
	struct device *dev;
	void __iomem *base;
	struct icp_hfi_memory *mem;
	int irq;
	bool irq_enabled;

	/* Keep synchronous transactions in command order. */
	struct mutex tx_lock;
	/* Protect the command reply slot and firmware fault state. */
	spinlock_t rx_lock;
	struct completion reply_done;
	void *reply;
	size_t reply_size;
	u32 reply_type;
	int result;
	int fault;
};

int camss_icp_hfi_probe(struct camss_icp_hfi *hfi, struct device *dev,
			void __iomem *base, int irq);
int camss_icp_hfi_start(struct camss_icp_hfi *hfi, void *mem,
			const u32 ubwc[2], struct camss_icp_caps *caps);
void camss_icp_hfi_stop(struct camss_icp_hfi *hfi);

#endif
