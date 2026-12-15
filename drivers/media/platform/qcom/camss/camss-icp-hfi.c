// SPDX-License-Identifier: GPL-2.0-only
/*
 * SM8150 A5 host firmware interface.
 * Copyright (c) 2017-2019, The Linux Foundation. All rights reserved.
 */

#include <linux/bitfield.h>
#include <linux/device.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/oneplus/guacamole.h>
#include <linux/overflow.h>
#include <linux/pstore_ram.h>
#include <linux/ratelimit.h>
#include <linux/slab.h>

#include "camss-icp-hfi.h"

#define ICP_A5_RESET			0x004
#define ICP_A5_CONTROL			0x008
#define ICP_A5_IRQ_ENABLE		0x010
#define ICP_A5_IRQ_CLEAR		0x018
#define ICP_A5_IRQ_STATUS		0x01c
#define ICP_A5_DOORBELL			0x030
#define ICP_A5_FW_VERSION		0x044
#define ICP_A5_INIT_REQUEST		0x048
#define ICP_A5_INIT_RESPONSE		0x04c
#define ICP_A5_SHARED_PTR		0x050
#define ICP_A5_SHARED_SIZE		0x054
#define ICP_A5_QUEUE_PTR		0x058
#define ICP_A5_HEAP_PTR			0x05c
#define ICP_A5_HEAP_SIZE		0x060
#define ICP_A5_SFR_PTR			0x068
#define ICP_A5_QDSS_PTR			0x06c
#define ICP_A5_QDSS_SIZE		0x070
#define ICP_A5_STATUS			0x200

#define ICP_A5_RESET_RELEASE		BIT(4)
#define ICP_A5_ENABLE			BIT(9)
#define ICP_A5_WAKEUP_ENABLE		BIT(4)
#define ICP_A5_CLOCK_GATE_WFI		BIT(12)
#define ICP_A5_HOST_IRQ			BIT(0)
#define ICP_A5_WATCHDOG_IRQS		GENMASK(2, 1)
#define ICP_A5_WFI			BIT(7)
#define ICP_A5_INIT_OK			1
#define ICP_A5_INIT_SFR			3
#define ICP_A5_INIT_US			100000
#define ICP_A5_WFI_US			1500000
#define ICP_A5_ABORT_WFI_US		300000
#define ICP_HFI_REPLY_MS		5000

#define ICP_HFI_CMD_SYS_INIT		0x00010001
#define ICP_HFI_CMD_SYS_PC_PREP		0x00010002
#define ICP_HFI_CMD_SYS_SET_PROPERTY	0x00010003
#define ICP_HFI_MSG_SYS_INIT_DONE	0x00020001
#define ICP_HFI_MSG_SYS_PC_PREP_DONE	0x00020002
#define ICP_HFI_MSG_EVENT_NOTIFY	0x00020008
#define ICP_HFI_EVENT_SYS_ERROR		1
#define ICP_HFI_PROP_UBWC_CFG		2
#define ICP_HFI_PROP_SUPPORTED		4

#define ICP_HFI_DEBUG_WORDS		(SZ_1K * 100 / sizeof(__le32))
#define ICP_HFI_RING_WORDS		(SZ_4K / sizeof(__le32))
#define ICP_HFI_SFR_SIZE		SZ_4K

enum icp_hfi_queue_id {
	ICP_HFI_COMMAND,
	ICP_HFI_MESSAGE,
	ICP_HFI_DEBUG,
	ICP_HFI_QUEUES,
};

struct icp_hfi_field {
	__le32 padding[15];
	__le32 value;
};

struct icp_hfi_queue {
	struct icp_hfi_field status;
	struct icp_hfi_field start;
	struct icp_hfi_field type;
	struct icp_hfi_field words;
	struct icp_hfi_field packet_size;
	struct icp_hfi_field dropped;
	struct icp_hfi_field rx_watermark;
	struct icp_hfi_field tx_watermark;
	struct icp_hfi_field rx_request;
	struct icp_hfi_field tx_request;
	struct icp_hfi_field rx_irq;
	struct icp_hfi_field tx_irq;
	struct icp_hfi_field read;
	struct icp_hfi_field write;
	__le32 padding[15];
};

struct icp_hfi_table {
	__le32 version;
	__le32 size;
	__le32 queue_offset;
	__le32 queue_size;
	__le32 queues;
	__le32 active_queues;
	struct icp_hfi_queue queue[ICP_HFI_QUEUES + 1];
};

struct icp_hfi_memory {
	struct icp_hfi_table table;
	u8 reserved[SZ_4K - sizeof(struct icp_hfi_table)];
	__le32 cmd[ICP_HFI_RING_WORDS];
	__le32 msg[ICP_HFI_RING_WORDS];
	__le32 sfr_size;
	u8 reserved_sfr[SZ_1M - 3 * SZ_4K - sizeof(__le32)];
	__le32 dbg[ICP_HFI_DEBUG_WORDS];
	u8 reserved_dbg[SZ_1M - ICP_HFI_DEBUG_WORDS * sizeof(__le32)];
};

static_assert(sizeof(struct icp_hfi_queue) == 956);
static_assert(sizeof(struct icp_hfi_table) == 3848);
static_assert(sizeof(struct icp_hfi_memory) == SZ_2M);
static_assert(offsetof(struct icp_hfi_queue, read.value) == 828);
static_assert(offsetof(struct icp_hfi_queue, write.value) == 892);

#define ICP_HFI_IOVA(member) \
	(ICP_HFI_REGION_IOVA + offsetof(struct icp_hfi_memory, member))
#define ICP_HFI_HEAP_IOVA	(ICP_HFI_REGION_IOVA + SZ_2M)
#define ICP_HFI_HEAP_SIZE	SZ_1M
#define ICP_HFI_DMA_IOVA		0x13e00000
#define ICP_HFI_DMA_END_V1	0xba800000
#define ICP_HFI_DMA_END_V2	0xdff00000

struct icp_hfi_packet {
	__le32 size;
	__le32 type;
};

struct icp_hfi_status {
	struct icp_hfi_packet header;
	__le32 error;
};

struct icp_hfi_init_done {
	struct icp_hfi_status status;
	__le32 properties;
	__le32 property;
	__le32 api;
	__le32 cdm;
	__le32 cores;
	__le32 a5;
	__le32 bps;
	__le32 ipe[2];
	__le32 grain_bpp;
	__le32 reserved;
};

struct icp_hfi_ubwc {
	struct icp_hfi_packet header;
	__le32 properties;
	__le32 property;
	__le32 fetch;
	__le32 write;
};

static_assert(sizeof(struct icp_hfi_init_done) == 56);

static void camss_icp_hfi_queue_init(struct icp_hfi_table *table,
				     enum icp_hfi_queue_id id, u32 iova, u32 words)
{
	struct icp_hfi_queue *queue = &table->queue[id];

	queue->status.value = cpu_to_le32(1);
	queue->start.value = cpu_to_le32(iova);
	queue->type.value = cpu_to_le32(id);
	queue->words.value = cpu_to_le32(words);
	queue->rx_watermark.value = cpu_to_le32(1);
	queue->tx_watermark.value = cpu_to_le32(id == ICP_HFI_DEBUG ? 1024 : 1);
	queue->rx_request.value = cpu_to_le32(id != ICP_HFI_DEBUG);
}

static void camss_icp_hfi_memory_init(struct icp_hfi_memory *mem)
{
	struct icp_hfi_table *table = &mem->table;

	table->version = cpu_to_le32(U32_MAX);
	table->size = cpu_to_le32(sizeof(*table));
	table->queue_offset = cpu_to_le32(offsetof(struct icp_hfi_table, queue));
	table->queue_size = cpu_to_le32(sizeof(*table->queue));
	table->queues = cpu_to_le32(ICP_HFI_QUEUES);
	table->active_queues = table->queues;
	camss_icp_hfi_queue_init(table, ICP_HFI_COMMAND, ICP_HFI_IOVA(cmd),
				 ICP_HFI_RING_WORDS);
	camss_icp_hfi_queue_init(table, ICP_HFI_MESSAGE, ICP_HFI_IOVA(msg),
				 ICP_HFI_RING_WORDS);
	camss_icp_hfi_queue_init(table, ICP_HFI_DEBUG, ICP_HFI_IOVA(dbg),
				 ICP_HFI_DEBUG_WORDS);
	mem->sfr_size = cpu_to_le32(ICP_HFI_SFR_SIZE);
}

static void camss_icp_hfi_fault(struct camss_icp_hfi *hfi, int error)
{
	if (!hfi->fault)
		WRITE_ONCE(hfi->fault, error);

	if (hfi->reply) {
		hfi->reply = NULL;
		hfi->result = hfi->fault;
		complete(&hfi->reply_done);
	}
}

static u32 camss_icp_hfi_ring_copy(__le32 *ring, u32 write,
				   const void *src, size_t len)
{
	u32 words = len / sizeof(*ring);
	u32 first = min_t(u32, words, ICP_HFI_RING_WORDS - write);

	memcpy(ring + write, src, first * sizeof(*ring));
	if (words > first)
		memcpy(ring, (const u8 *)src + first * sizeof(*ring),
		       (words - first) * sizeof(*ring));

	return (write + words) & (ICP_HFI_RING_WORDS - 1);
}

static int camss_icp_hfi_send(struct camss_icp_hfi *hfi,
			      const struct icp_hfi_packet *cmd, size_t len,
			      const void *payload, size_t payload_len)
{
	struct icp_hfi_queue *queue = &hfi->mem->table.queue[ICP_HFI_COMMAND];
	__le32 *ring = hfi->mem->cmd;
	u32 words = (len + payload_len) / sizeof(*ring);
	u32 read, write;

	read = le32_to_cpu(READ_ONCE(queue->read.value));
	write = le32_to_cpu(READ_ONCE(queue->write.value));
	if (read >= ICP_HFI_RING_WORDS || write >= ICP_HFI_RING_WORDS)
		return -EPROTO;
	if (words >= ICP_HFI_RING_WORDS -
	    ((write - read) & (ICP_HFI_RING_WORDS - 1)))
		return -ENOSPC;

	dma_mb();
	write = camss_icp_hfi_ring_copy(ring, write, cmd, len);
	if (payload_len)
		write = camss_icp_hfi_ring_copy(ring, write, payload, payload_len);
	dma_wmb();
	WRITE_ONCE(queue->write.value, cpu_to_le32(write));
	writel(1, hfi->base + ICP_A5_DOORBELL);

	return 0;
}

static int camss_icp_hfi_read(struct camss_icp_hfi *hfi)
{
	struct icp_hfi_queue *queue = &hfi->mem->table.queue[ICP_HFI_MESSAGE];
	const __le32 *ring = hfi->mem->msg;
	u32 read, write, pending, size, words, type, first;

	read = le32_to_cpu(READ_ONCE(queue->read.value));
	write = le32_to_cpu(READ_ONCE(queue->write.value));
	if (read >= ICP_HFI_RING_WORDS || write >= ICP_HFI_RING_WORDS)
		return -EPROTO;
	if (read == write)
		return 0;

	dma_rmb();
	size = le32_to_cpu(ring[read]);
	words = size / sizeof(*ring);
	pending = (write - read) & (ICP_HFI_RING_WORDS - 1);
	if (size < sizeof(struct icp_hfi_packet) || size % sizeof(*ring) ||
	    words > pending)
		return -EPROTO;

	type = le32_to_cpu(ring[(read + 1) & (ICP_HFI_RING_WORDS - 1)]);
	if (type == ICP_HFI_MSG_EVENT_NOTIFY) {
		u32 event;

		if (words < 6)
			return -EPROTO;
		event = le32_to_cpu(ring[(read + 3) & (ICP_HFI_RING_WORDS - 1)]);
		if (event == ICP_HFI_EVENT_SYS_ERROR || event >= 200)
			return -EIO;
	}
	if (hfi->reply && type == hfi->reply_type) {
		if (size != hfi->reply_size) {
			ramoops_boot_progress("A5 HFI reply %#x size=%u expected=%zu\n",
					      type, size, hfi->reply_size);
			dev_err_ratelimited(hfi->dev, "A5 reply %#x size %u expected %zu\n",
					    type, size, hfi->reply_size);
			return -EPROTO;
		}
		first = min_t(u32, words, ICP_HFI_RING_WORDS - read);
		memcpy(hfi->reply, ring + read, first * sizeof(*ring));
		memcpy((u8 *)hfi->reply + first * sizeof(*ring), ring,
		       (words - first) * sizeof(*ring));
		hfi->reply = NULL;
		hfi->result = 0;
		complete(&hfi->reply_done);
	}

	dma_mb();
	WRITE_ONCE(queue->read.value,
		   cpu_to_le32((read + words) & (ICP_HFI_RING_WORDS - 1)));

	return words;
}

static int camss_icp_hfi_drain(struct camss_icp_hfi *hfi)
{
	int ret;

	lockdep_assert_held(&hfi->rx_lock);
	do {
		ret = camss_icp_hfi_read(hfi);
	} while (ret > 0);

	return ret;
}

static void camss_icp_hfi_timeout(struct camss_icp_hfi *hfi)
{
	struct icp_hfi_queue *q = hfi->mem->table.queue;
	int ret;

	/* An edge can arrive while the threaded handler is masked. */
	ramoops_boot_progress("A5 timeout type=%#x cmd=%u/%u msg=%u/%u dbg=%u\n",
			      hfi->reply_type,
			      le32_to_cpu(READ_ONCE(q[ICP_HFI_COMMAND].read.value)),
			      le32_to_cpu(READ_ONCE(q[ICP_HFI_COMMAND].write.value)),
			      le32_to_cpu(READ_ONCE(q[ICP_HFI_MESSAGE].read.value)),
			      le32_to_cpu(READ_ONCE(q[ICP_HFI_MESSAGE].write.value)),
			      le32_to_cpu(READ_ONCE(q[ICP_HFI_DEBUG].write.value)));

	ret = camss_icp_hfi_drain(hfi);
	if (ret || hfi->reply)
		camss_icp_hfi_fault(hfi, ret ?: -ETIMEDOUT);
}

static int camss_icp_hfi_xfer_parts(struct camss_icp_hfi *hfi,
				    const struct icp_hfi_packet *cmd, size_t len,
				    const void *payload, size_t payload_len,
				    u32 type, void *reply, size_t reply_size)
{
	unsigned long flags;
	size_t total = len + payload_len;
	int ret;

	if (len < sizeof(*cmd) || len % sizeof(__le32) ||
	    payload_len % sizeof(__le32) || le32_to_cpu(cmd->size) != total)
		return -EINVAL;

	mutex_lock(&hfi->tx_lock);
	spin_lock_irqsave(&hfi->rx_lock, flags);
	if (hfi->fault) {
		ret = hfi->fault;
		goto unlock_rx;
	}

	reinit_completion(&hfi->reply_done);
	hfi->reply = reply;
	hfi->reply_size = reply_size;
	hfi->reply_type = type;
	ret = camss_icp_hfi_send(hfi, cmd, len, payload, payload_len);
	if (ret) {
		camss_icp_hfi_fault(hfi, ret);
		goto unlock_rx;
	}
	spin_unlock_irqrestore(&hfi->rx_lock, flags);

	if (reply) {
		if (!wait_for_completion_timeout(&hfi->reply_done,
						 msecs_to_jiffies(ICP_HFI_REPLY_MS))) {
			spin_lock_irqsave(&hfi->rx_lock, flags);
			if (hfi->reply)
				camss_icp_hfi_timeout(hfi);
			spin_unlock_irqrestore(&hfi->rx_lock, flags);
		}
		ret = hfi->result;
	}

	mutex_unlock(&hfi->tx_lock);
	return ret;

unlock_rx:
	spin_unlock_irqrestore(&hfi->rx_lock, flags);
	mutex_unlock(&hfi->tx_lock);
	return ret;
}

static int camss_icp_hfi_xfer(struct camss_icp_hfi *hfi,
			      const struct icp_hfi_packet *cmd, size_t len,
			      u32 type, void *reply, size_t reply_size)
{
	return camss_icp_hfi_xfer_parts(hfi, cmd, len, NULL, 0,
					type, reply, reply_size);
}

static irqreturn_t camss_icp_hfi_irq(int irq, void *data)
{
	struct camss_icp_hfi *hfi = data;
	struct icp_hfi_queue *debug = &hfi->mem->table.queue[ICP_HFI_DEBUG];
	unsigned long flags;
	u32 status, write;
	int ret = 0;

	status = readl(hfi->base + ICP_A5_IRQ_STATUS);
	if (status)
		writel(status, hfi->base + ICP_A5_IRQ_CLEAR);
	spin_lock_irqsave(&hfi->rx_lock, flags);
	if (status & ICP_A5_WATCHDOG_IRQS)
		ret = -EIO;
	else if (!hfi->fault)
		ret = camss_icp_hfi_drain(hfi);

	if (ret)
		camss_icp_hfi_fault(hfi, ret);
	spin_unlock_irqrestore(&hfi->rx_lock, flags);

	write = le32_to_cpu(READ_ONCE(debug->write.value));
	if (write < ICP_HFI_DEBUG_WORDS)
		WRITE_ONCE(debug->read.value, cpu_to_le32(write));
	if (ret)
		dev_err_ratelimited(hfi->dev, "A5 IRQ %#x failed: %d\n", status, ret);

	return IRQ_HANDLED;
}

int camss_icp_hfi_probe(struct camss_icp_hfi *hfi, struct device *dev,
			void __iomem *base, int irq)
{
	u64 end = ICP_HFI_DMA_END_V2;

	if (IS_ENABLED(CONFIG_ARCH_QCOM) && oneplus_sm8150_machine()) {
		int rev = guacamole_sm8150_revision();

		if (rev < 0)
			return dev_err_probe(dev, rev, "cannot select A5 DMA window\n");
		if (rev == 1)
			end = ICP_HFI_DMA_END_V1;
	}

	/* The common DT leaves the larger v2 aperture available. */
	dev->bus_dma_limit = min_not_zero(dev->bus_dma_limit, end - 1);
	hfi->dev = dev;
	hfi->base = base;
	hfi->irq = irq;
	mutex_init(&hfi->tx_lock);
	spin_lock_init(&hfi->rx_lock);
	init_completion(&hfi->reply_done);

	return devm_request_threaded_irq(dev, irq, NULL, camss_icp_hfi_irq,
					 IRQF_ONESHOT | IRQF_NO_AUTOEN,
					 dev_name(dev), hfi);
}

int camss_icp_hfi_start(struct camss_icp_hfi *hfi, void *mem,
			const u32 ubwc[2], struct camss_icp_caps *caps)
{
	const struct icp_hfi_packet init = {
		.size = cpu_to_le32(sizeof(init)),
		.type = cpu_to_le32(ICP_HFI_CMD_SYS_INIT),
	};
	const struct icp_hfi_ubwc config = {
		.header.size = cpu_to_le32(sizeof(config)),
		.header.type = cpu_to_le32(ICP_HFI_CMD_SYS_SET_PROPERTY),
		.properties = cpu_to_le32(1),
		.property = cpu_to_le32(ICP_HFI_PROP_UBWC_CFG),
		.fetch = cpu_to_le32(ubwc[0]),
		.write = cpu_to_le32(ubwc[1]),
	};
	struct icp_hfi_init_done reply;
	void __iomem *base = hfi->base;
	u32 status, cores;
	int ret;

	hfi->mem = mem;
	hfi->fault = 0;
	camss_icp_hfi_memory_init(mem);

	writel(0, base + ICP_A5_IRQ_ENABLE);
	writel(U32_MAX, base + ICP_A5_IRQ_CLEAR);
	writel(0, base + ICP_A5_INIT_REQUEST);
	writel(0, base + ICP_A5_INIT_RESPONSE);

	/* Publish the HFI layout after the A5 has left reset. */
	writel(ICP_A5_ENABLE, base + ICP_A5_CONTROL);
	writel(ICP_A5_RESET_RELEASE, base + ICP_A5_RESET);
	writel(ICP_A5_ENABLE | ICP_A5_WAKEUP_ENABLE | ICP_A5_CLOCK_GATE_WFI,
	       base + ICP_A5_CONTROL);
	writel(ICP_HFI_IOVA(table), base + ICP_A5_QUEUE_PTR);
	writel(ICP_HFI_IOVA(sfr_size), base + ICP_A5_SFR_PTR);
	writel(ICP_HFI_SHARED_IOVA, base + ICP_A5_SHARED_PTR);
	writel(ICP_HFI_SHARED_SIZE, base + ICP_A5_SHARED_SIZE);
	writel(ICP_HFI_HEAP_IOVA, base + ICP_A5_HEAP_PTR);
	writel(ICP_HFI_HEAP_SIZE, base + ICP_A5_HEAP_SIZE);
	writel(0, base + ICP_A5_QDSS_PTR);
	writel(0, base + ICP_A5_QDSS_SIZE);

	writel(1, base + ICP_A5_INIT_REQUEST);

	ret = readl_poll_timeout(base + ICP_A5_INIT_RESPONSE, status, status, 100,
				 ICP_A5_INIT_US);
	if (ret || status != ICP_A5_INIT_OK) {
		dev_err(hfi->dev, "A5 init response %#x, firmware %#x\n",
			status, readl(base + ICP_A5_FW_VERSION));
		dev_err(hfi->dev, "A5 shared %#x+%#x heap %#x+%#x queues %#x SFR %#x\n",
			readl(base + ICP_A5_SHARED_PTR), readl(base + ICP_A5_SHARED_SIZE),
			readl(base + ICP_A5_HEAP_PTR), readl(base + ICP_A5_HEAP_SIZE),
			readl(base + ICP_A5_QUEUE_PTR), readl(base + ICP_A5_SFR_PTR));
		if (status == ICP_A5_INIT_SFR)
			dev_err(hfi->dev, "A5 exception %.100s\n", hfi->mem->reserved_sfr);
		return ret ?: -EIO;
	}

	ramoops_boot_progress("A5 handshake done\n");
	enable_irq(hfi->irq);
	hfi->irq_enabled = true;
	writel(ICP_A5_HOST_IRQ | ICP_A5_WATCHDOG_IRQS, base + ICP_A5_IRQ_ENABLE);

	ret = camss_icp_hfi_xfer(hfi, &init, sizeof(init),
				 ICP_HFI_MSG_SYS_INIT_DONE, &reply, sizeof(reply));
	if (ret)
		return ret;
	if (le32_to_cpu(reply.status.error) || le32_to_cpu(reply.properties) != 1 ||
	    le32_to_cpu(reply.property) != ICP_HFI_PROP_SUPPORTED ||
	    FIELD_GET(GENMASK(31, 24), le32_to_cpu(reply.api)) != 1)
		return -EPROTO;

	cores = le32_to_cpu(reply.cores);
	ramoops_boot_progress("A5 SYS_INIT done\n");
	caps->num_ipe = FIELD_GET(GENMASK(23, 16), cores);
	caps->num_bps = FIELD_GET(GENMASK(31, 24), cores);
	if (!caps->num_ipe || caps->num_ipe > ARRAY_SIZE(caps->ipe) ||
	    caps->num_bps != 1)
		return -EPROTO;

	caps->firmware = readl(base + ICP_A5_FW_VERSION);
	caps->api = le32_to_cpu(reply.api);
	caps->cdm = le32_to_cpu(reply.cdm);
	caps->a5 = le32_to_cpu(reply.a5);
	caps->ipe[0] = le32_to_cpu(reply.ipe[0]);
	caps->ipe[1] = le32_to_cpu(reply.ipe[1]);
	caps->bps = le32_to_cpu(reply.bps);

	return camss_icp_hfi_xfer(hfi, &config.header, sizeof(config), 0, NULL, 0);
}

bool camss_icp_hfi_stop(struct camss_icp_hfi *hfi)
{
	const struct icp_hfi_packet prep = {
		.size = cpu_to_le32(sizeof(prep)),
		.type = cpu_to_le32(ICP_HFI_CMD_SYS_PC_PREP),
	};
	struct icp_hfi_status reply;
	void __iomem *base = hfi->base;
	int ret = -ESHUTDOWN;
	u32 status, timeout;
	bool idle;

	if (hfi->irq_enabled) {
		ret = camss_icp_hfi_xfer(hfi, &prep, sizeof(prep), ICP_HFI_MSG_SYS_PC_PREP_DONE,
					 &reply, sizeof(reply));
		if (!ret && le32_to_cpu(reply.error))
			ret = -EREMOTEIO;
	}
	ramoops_boot_progress("A5 PC_PREP ret=%d fault=%d\n", ret, READ_ONCE(hfi->fault));

	/* A transport fault prevents PC_PREP but the CPU can still enter WFI. */
	timeout = ret ? ICP_A5_ABORT_WFI_US : ICP_A5_WFI_US;
	idle = !readl_poll_timeout(base + ICP_A5_STATUS, status, status & ICP_A5_WFI,
				   100, timeout);
	if (!idle)
		dev_warn(hfi->dev, "A5 did not enter WFI, status %#x\n", status);

	ramoops_boot_progress("A5 cleanup: WFI status=%#x\n", status);

	if (hfi->irq_enabled) {
		writel(0, base + ICP_A5_IRQ_ENABLE);
		disable_irq(hfi->irq);
		hfi->irq_enabled = false;
	}
	ramoops_boot_progress("A5 cleanup: IRQ disabled\n");
	status = readl(base + ICP_A5_CONTROL);
	status &= ~(ICP_A5_ENABLE | ICP_A5_WAKEUP_ENABLE);
	writel(status, base + ICP_A5_CONTROL);
	ramoops_boot_progress("A5 CPU off\n");
	writel(readl(base + ICP_A5_RESET), base + ICP_A5_RESET);
	ramoops_boot_progress("A5 reset written\n");
	writel(0, base + ICP_A5_INIT_REQUEST);
	/* Verify the CPU cannot wake up before allowing the reset pulse. */
	status = readl(base + ICP_A5_CONTROL);
	ramoops_boot_progress("A5 stopped control=%#x\n", status);
	hfi->mem = NULL;

	return idle && !(status & (ICP_A5_ENABLE | ICP_A5_WAKEUP_ENABLE));
}

#define ICP_HFI_CMD_CREATE		0x01010008
#define ICP_HFI_CMD_ASYNC_DIRECT	0x0101000a
#define ICP_HFI_MSG_CREATE_ACK		0x01020008
#define ICP_HFI_MSG_ASYNC_DIRECT_ACK	0x0102000a

enum icp_hfi_ipe_bps_opcode {
	ICP_HFI_BPS_CONFIG = 1,
	ICP_HFI_BPS_FRAME,
	ICP_HFI_BPS_ABORT,
	ICP_HFI_BPS_DESTROY,
	ICP_HFI_IPE_CONFIG,
	ICP_HFI_IPE_FRAME,
	ICP_HFI_IPE_ABORT,
	ICP_HFI_IPE_DESTROY,
	ICP_HFI_MEM_MAP = 0xe,
	ICP_HFI_MEM_UNMAP,
};

struct icp_hfi_create {
	struct icp_hfi_packet header;
	__le32 engine;
	__le64 cookie;
	__le64 reserved;
} __packed;

struct icp_hfi_create_ack {
	struct icp_hfi_status status;
	__le32 firmware_handle;
	__le64 cookie;
	__le64 reserved;
};

struct icp_hfi_async {
	struct icp_hfi_packet header;
	__le32 opcode;
	__le64 cookie;
	__le64 request_id;
	__le32 num_handles;
	__le32 firmware_handle;
	__le32 payload[];
} __packed;

struct icp_hfi_async_ack {
	struct icp_hfi_packet header;
	__le32 opcode;
	__le64 cookie;
	__le64 request_id;
	__le32 error;
	__le32 payload[10];
} __packed;

struct icp_hfi_mem_region {
	__le64 reserved;
	__le32 count;
	__le32 address;
	__le32 length;
} __packed;

struct icp_hfi_abort {
	__le32 count;
	__le32 request_id;
	__le64 reserved;
};

static_assert(sizeof(struct icp_hfi_create) == 28);
static_assert(sizeof(struct icp_hfi_create_ack) == 32);
static_assert(sizeof(struct icp_hfi_async) == 36);
static_assert(offsetof(struct icp_hfi_async_ack, payload) == 32);
static_assert(sizeof(struct icp_hfi_mem_region) == 20);
static_assert(sizeof(struct icp_hfi_abort) == 16);
static_assert(sizeof(struct camss_icp_image_desc) == 84);
static_assert(sizeof(struct camss_icp_bps_config) == 768);
static_assert(sizeof(struct camss_icp_ipe_config) == 1216);
static_assert(sizeof(struct camss_icp_bps_frame) == 192);
static_assert(sizeof(struct camss_icp_ipe_frame) == 3816);

void camss_icp_hfi_invalidate(struct camss_icp_hfi *hfi, int error)
{
	unsigned long flags;

	spin_lock_irqsave(&hfi->rx_lock, flags);
	camss_icp_hfi_fault(hfi, error);
	spin_unlock_irqrestore(&hfi->rx_lock, flags);
}

int camss_icp_hfi_create(struct camss_icp_hfi *hfi, enum camss_icp_engine engine,
			 struct camss_icp_session *session)
{
	struct icp_hfi_create cmd = {
		.header.size = cpu_to_le32(sizeof(cmd)),
		.header.type = cpu_to_le32(ICP_HFI_CMD_CREATE),
		.engine = cpu_to_le32(engine),
	};
	struct icp_hfi_create_ack reply;
	int ret;

	if (engine < CAMSS_ICP_BPS || engine > CAMSS_ICP_IPE_NON_RT)
		return -EINVAL;

	cmd.cookie = cpu_to_le64(++hfi->sequence);
	ret = camss_icp_hfi_xfer(hfi, &cmd.header, sizeof(cmd),
				 ICP_HFI_MSG_CREATE_ACK, &reply, sizeof(reply));
	if (ret)
		return ret;
	if (reply.cookie != cmd.cookie || reply.reserved) {
		camss_icp_hfi_invalidate(hfi, -EPROTO);
		return -EPROTO;
	}

	if (le32_to_cpu(reply.status.error) || !le32_to_cpu(reply.firmware_handle))
		return -EREMOTEIO;

	session->engine = engine;
	session->firmware_handle = le32_to_cpu(reply.firmware_handle);

	return 0;
}

static int camss_icp_hfi_async(struct camss_icp_hfi *hfi,
			       const struct camss_icp_session *session,
			      enum icp_hfi_ipe_bps_opcode opcode, u64 request_id,
			      const void *payload, size_t len,
			      struct icp_hfi_async_ack *reply, u32 reply_words)
{
	static DEFINE_RATELIMIT_STATE(errors, DEFAULT_RATELIMIT_INTERVAL, DEFAULT_RATELIMIT_BURST);
	struct icp_hfi_async cmd = {
		.header.size = cpu_to_le32(sizeof(cmd) + len),
		.header.type = cpu_to_le32(ICP_HFI_CMD_ASYNC_DIRECT),
		.opcode = cpu_to_le32(opcode),
		.request_id = cpu_to_le64(request_id),
		.num_handles = cpu_to_le32(1),
		.firmware_handle = cpu_to_le32(session->firmware_handle),
	};
	u32 error = 0, result = 0;
	int ret;

	if (!session->firmware_handle)
		return -EINVAL;

	cmd.cookie = cpu_to_le64(++hfi->sequence);
	ret = camss_icp_hfi_xfer_parts(hfi, &cmd.header, sizeof(cmd), payload, len,
				       ICP_HFI_MSG_ASYNC_DIRECT_ACK, reply,
				       offsetof(struct icp_hfi_async_ack, payload[reply_words]));
	if (ret)
		goto report;

	if (reply->opcode != cmd.opcode || reply->cookie != cmd.cookie ||
	    reply->request_id != cmd.request_id) {
		ret = -EPROTO;
		camss_icp_hfi_invalidate(hfi, ret);
	} else {
		error = le32_to_cpu(reply->error);
		result = le32_to_cpu(reply->payload[0]);
		if (error || result)
			ret = -EREMOTEIO;
	}

report:
	if (ret && __ratelimit(&errors)) {
		ramoops_boot_progress("A5 HFI op=%#x req=%llu err=%d fault=%d fw=%#x/%#x\n",
				      opcode, request_id, ret, READ_ONCE(hfi->fault), error,
				      result);
		dev_err(hfi->dev, "A5 HFI op=%#x req=%llu failed: %d fw=%#x/%#x\n",
			opcode, request_id, ret, error, result);
	}

	return ret;
}

int camss_icp_hfi_configure(struct camss_icp_hfi *hfi,
			    const struct camss_icp_session *session,
			   const union camss_icp_config *config,
			   struct camss_icp_config_result *result)
{
	struct icp_hfi_async_ack reply;
	int ret;

	if (session->engine == CAMSS_ICP_BPS) {
		ret = camss_icp_hfi_async(hfi, session, ICP_HFI_BPS_CONFIG, 0,
					  &config->bps, sizeof(config->bps),
					 &reply, 4);
		if (ret)
			return ret;

		result->scratch_size = 0;
		result->cdm_size = le32_to_cpu(reply.payload[1]);
	} else {
		ret = camss_icp_hfi_async(hfi, session, ICP_HFI_IPE_CONFIG, 0,
					  &config->ipe, sizeof(config->ipe),
					 &reply, 6);
		if (ret)
			return ret;

		result->scratch_size = le32_to_cpu(reply.payload[1]);
		result->cdm_size = le32_to_cpu(reply.payload[2]);
	}

	return 0;
}

int camss_icp_hfi_process(struct camss_icp_hfi *hfi,
			  const struct camss_icp_session *session,
			 const union camss_icp_frame *frame, u64 request_id)
{
	struct icp_hfi_async_ack reply;

	if (session->engine == CAMSS_ICP_BPS)
		return camss_icp_hfi_async(hfi, session, ICP_HFI_BPS_FRAME,
					  request_id, &frame->bps, sizeof(frame->bps),
					  &reply, 6);

	return camss_icp_hfi_async(hfi, session, ICP_HFI_IPE_FRAME,
				  request_id, &frame->ipe, sizeof(frame->ipe),
				  &reply, 10);
}

int camss_icp_hfi_map(struct camss_icp_hfi *hfi,
		      const struct camss_icp_session *session,
		     u32 address, u32 length, bool map)
{
	const struct icp_hfi_mem_region region = {
		.count = cpu_to_le32(1),
		.address = cpu_to_le32(address),
		.length = cpu_to_le32(length),
	};
	struct icp_hfi_async_ack reply;
	u32 end;

	if (!IS_ALIGNED(address, SZ_4K) || !IS_ALIGNED(length, SZ_4K) ||
	    !length || check_add_overflow(address, length, &end) ||
	    address < ICP_HFI_SHARED_IOVA || end - 1 > hfi->dev->bus_dma_limit ||
	    (address < ICP_HFI_DMA_IOVA && end > ICP_HFI_REGION_IOVA))
		return -EINVAL;

	return camss_icp_hfi_async(hfi, session, map ? ICP_HFI_MEM_MAP : ICP_HFI_MEM_UNMAP,
				  0, &region, sizeof(region), &reply, 3);
}

int camss_icp_hfi_abort(struct camss_icp_hfi *hfi,
			const struct camss_icp_session *session)
{
	const struct icp_hfi_abort payload = {};
	struct icp_hfi_async_ack reply;
	enum icp_hfi_ipe_bps_opcode opcode;

	opcode = session->engine == CAMSS_ICP_BPS ? ICP_HFI_BPS_ABORT : ICP_HFI_IPE_ABORT;

	return camss_icp_hfi_async(hfi, session, opcode, 0, &payload,
				  sizeof(payload), &reply, 4);
}

int camss_icp_hfi_destroy(struct camss_icp_hfi *hfi,
			  const struct camss_icp_session *session)
{
	const __le64 payload = 0;
	struct icp_hfi_async_ack reply;
	enum icp_hfi_ipe_bps_opcode opcode;

	opcode = session->engine == CAMSS_ICP_BPS ? ICP_HFI_BPS_DESTROY : ICP_HFI_IPE_DESTROY;

	return camss_icp_hfi_async(hfi, session, opcode, 0, &payload,
				  sizeof(payload), &reply, 4);
}
