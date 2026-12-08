/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef CAMSS_ICP_HFI_H
#define CAMSS_ICP_HFI_H

#include <linux/completion.h>
#include <linux/mutex.h>
#include <linux/sizes.h>
#include <linux/spinlock.h>
#include <linux/types.h>

#include "camss-icp.h"

#define ICP_HFI_SHARED_IOVA	0x07400000
#define ICP_HFI_SHARED_SIZE	0x0c800000
#define ICP_HFI_REGION_IOVA	0x13a00000
#define ICP_HFI_REGION_SIZE	(SZ_2M + SZ_1M)

struct device;
struct icp_hfi_memory;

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
	u64 sequence;
	int result;
	int fault;
};

int camss_icp_hfi_probe(struct camss_icp_hfi *hfi, struct device *dev,
			void __iomem *base, int irq);
int camss_icp_hfi_start(struct camss_icp_hfi *hfi, void *mem,
			const u32 ubwc[2], struct camss_icp_caps *caps);
void camss_icp_hfi_stop(struct camss_icp_hfi *hfi);

void camss_icp_hfi_invalidate(struct camss_icp_hfi *hfi, int error);
int camss_icp_hfi_create(struct camss_icp_hfi *hfi, enum camss_icp_engine engine,
			 struct camss_icp_session *session);
int camss_icp_hfi_configure(struct camss_icp_hfi *hfi,
			    const struct camss_icp_session *session,
			    const union camss_icp_config *config,
			    struct camss_icp_config_result *result);
int camss_icp_hfi_process(struct camss_icp_hfi *hfi,
			  const struct camss_icp_session *session,
			  const union camss_icp_frame *frame, u64 request_id);
int camss_icp_hfi_map(struct camss_icp_hfi *hfi,
		      const struct camss_icp_session *session,
		      u32 address, u32 length, bool map);
int camss_icp_hfi_abort(struct camss_icp_hfi *hfi,
			const struct camss_icp_session *session);
int camss_icp_hfi_destroy(struct camss_icp_hfi *hfi,
			  const struct camss_icp_session *session);

#endif
