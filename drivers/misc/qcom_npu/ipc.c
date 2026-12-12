// SPDX-License-Identifier: GPL-2.0-only
/* Qualcomm SM8150 NPU host/firmware interface. */

#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/platform_device.h>

#include "npu.h"

#define NPU_IPC_OUT		0x1004
#define NPU_IPC_IN		0x1008
#define NPU_ERROR_STATUS	0x1010
#define NPU_ERROR_ENABLE	0x1018
#define NPU_ERROR_CLEAR		0x101c
#define NPU_ERROR_MASK		0xe3
#define NPU_WDOG_STATUS		0x1030
#define NPU_WDOG_BITE		BIT(1)
#define NPU_ERROR_OWNER		0x7000
#define NPU_WDOG_OWNER		0x7010
#define NPU_NOTIFY_DCVS		0x2000
#define NPU_TX_TIMEOUT_MS	300000

enum npu_queue_id {
	NPU_HIGH,
	NPU_APPS_TX,
	NPU_DSP_TX,
	NPU_APPS_RX,
	NPU_DSP_RX,
	NPU_LOG,
	NPU_QUEUES,
};

/* Indices, lengths and queue offsets in the shared table are bytes. */
struct npu_queue {
	u32 active;
	u32 offset;
	u32 type;
	u32 size;
	u32 packet_size;
	u32 drops;
	u32 rx_watermark;
	u32 tx_watermark;
	u32 rx_request;
	u32 tx_request;
	u32 rx_irq;
	u32 tx_irq;
	u32 read;
	u32 write;
};

struct npu_table {
	u32 version;
	u32 size;
	u32 offset;
	u32 stride;
	u32 count;
	u32 active;
	struct npu_queue queues[NPU_QUEUES];
};

static const u32 queue_size[] = {
	SZ_1K, SZ_4K, SZ_4K, SZ_4K, SZ_4K, SZ_1K,
};

static u32 npu_queue_offset(enum npu_queue_id id)
{
	u32 offset = sizeof(struct npu_table);
	int i;

	for (i = 0; i < id; i++)
		offset += queue_size[i];
	return offset;
}

static void npu_kick(struct npu *npu)
{
	/* Select the local source and pulse M0 IRQ0. */
	writel(BIT(4) | BIT(0), npu->core + NPU_IPC_IN);
}

static void npu_write_words(void __iomem *dst, const void *src, size_t bytes)
{
	const u32 *words = src;

	for (size_t i = 0; i < bytes; i += sizeof(u32))
		writel_relaxed(*words++, dst + i);
}

static void npu_read_words(void *dst, void __iomem *src, size_t bytes)
{
	u32 *words = dst;

	for (size_t i = 0; i < bytes; i += sizeof(u32))
		*words++ = readl_relaxed(src + i);
}

int npu_ipc_init(struct npu *npu)
{
	struct npu_table table = {
		.version = 0x87654321,
		.size = sizeof(table),
		.offset = offsetof(struct npu_table, queues),
		.stride = sizeof(struct npu_queue),
		.count = NPU_QUEUES,
		.active = NPU_QUEUES,
	};
	u32 status;
	int i;

	for (i = 0; i < NPU_QUEUES; i++) {
		struct npu_queue *q = &table.queues[i];

		q->active = 1;
		q->offset = npu_queue_offset(i);
		q->type = BIT(24) | BIT(16) | i;
		q->size = queue_size[i];
		q->rx_watermark = 1;
		q->tx_watermark = 1;
		q->rx_request = 1;
	}

	npu_write_words(npu->tcm + NPU_IPC_OFFSET, &table, sizeof(table));
	writel(NPU_IPC_OFFSET, npu->core + NPU_HOST_QUEUE);
	writel(NPU_HOST_IPC_READY | NPU_HOST_GATE_CLOCKS, npu->core + NPU_HOST_STATUS);

	return readl_poll_timeout(npu->core + NPU_FW_STATUS, status,
				  status & NPU_FW_READY, 100, NPU_BOOT_TIMEOUT_US);
}

static int npu_enqueue(struct npu *npu, enum npu_queue_id id, struct npu_cmd *cmd)
{
	struct npu_table __iomem *table = npu->tcm + NPU_IPC_OFFSET;
	struct npu_queue __iomem *q = &table->queues[id];
	void __iomem *base = npu->tcm + NPU_IPC_OFFSET + npu_queue_offset(id);
	u32 size = queue_size[id];
	u32 head = readl(&q->read);
	u32 tail = readl(&q->write);
	u32 first;

	if (!IS_ALIGNED(head | tail | cmd->size, sizeof(u32)) ||
	    head >= size || tail >= size || cmd->size < sizeof(*cmd) || cmd->size >= size)
		return -EPROTO;

	/* Leave one word unused to distinguish a full queue from an empty one. */
	if (size - ((tail - head) & (size - 1)) <= cmd->size) {
		writel(1, &q->tx_request);
		return -ENOSPC;
	}

	first = min(cmd->size, size - tail);
	npu_write_words(base + tail, cmd, first);
	npu_write_words(base, (u8 *)cmd + first, cmd->size - first);
	writel(0, &q->tx_request);
	writel((tail + cmd->size) & (size - 1), &q->write);
	if (readl(&q->rx_request))
		npu_kick(npu);
	return 0;
}

static int npu_dequeue(struct npu *npu, enum npu_queue_id id)
{
	struct npu_table __iomem *table = npu->tcm + NPU_IPC_OFFSET;
	struct npu_queue __iomem *q = &table->queues[id];
	void __iomem *base = npu->tcm + NPU_IPC_OFFSET + npu_queue_offset(id);
	u32 size = queue_size[id];
	u32 head = readl(&q->read);
	u32 tail = readl(&q->write);
	u32 bytes, first;

	if (!IS_ALIGNED(head, sizeof(u32)) || head >= size)
		return -EPROTO;
	if (head == tail) {
		writel(1, &q->rx_request);
		tail = readl(&q->write);
		if (head == tail)
			return -EAGAIN;
	}
	if (!IS_ALIGNED(tail, sizeof(u32)) || tail >= size)
		return -EPROTO;

	/* The remote processor never supplies an MMIO offset or a copy limit. */
	bytes = readl(base + head);
	if (!IS_ALIGNED(bytes, sizeof(u32)) || bytes < sizeof(*npu->rx) ||
	    bytes > ((tail - head) & (size - 1)))
		return -EPROTO;

	first = min(bytes, size - head);
	npu_read_words(npu->rx, base + head, first);
	npu_read_words((u8 *)npu->rx + first, base, bytes - first);
	if (npu->rx->size != bytes)
		return -EPROTO;

	head = (head + bytes) & (size - 1);
	writel(head == tail, &q->rx_request);
	writel(head, &q->read);
	if (readl(&q->tx_request))
		npu_kick(npu);
	return 0;
}

static void npu_fault(struct npu *npu)
{
	guard(spinlock_irqsave)(&npu->ipc_lock);
	WRITE_ONCE(npu->failed, true);
	npu->expected = 0;
	complete(&npu->done);
	schedule_work(&npu->fault_work);
}

static void npu_dispatch(struct npu *npu)
{
	struct npu_msg *msg = npu->rx;

	if (msg->type == NPU_MSG_NOTIFY) {
		if (msg->size >= sizeof(*msg) + 4 * sizeof(u32) &&
		    msg->data[0] == NPU_NOTIFY_DCVS && msg->data[1]) {
			WRITE_ONCE(npu->activity, msg->data[3]);
			schedule_work(&npu->update_work);
		}
		return;
	}

	guard(spinlock_irqsave)(&npu->ipc_lock);
	if (!npu->expected || msg->id != npu->sequence)
		return;

	if (npu->expected == msg->type)
		memcpy(npu->reply, msg, msg->size);
	else
		WRITE_ONCE(npu->failed, true);
	npu->expected = 0;
	complete(&npu->done);
}

static int npu_drain(struct npu *npu, enum npu_queue_id id)
{
	unsigned int budget = queue_size[id] / sizeof(u32);
	int ret;

	while (budget--) {
		ret = npu_dequeue(npu, id);
		if (ret)
			return ret == -EAGAIN ? 0 : ret;
		if (id == NPU_APPS_RX)
			npu_dispatch(npu);
	}

	return -EOVERFLOW;
}

static irqreturn_t npu_irq(int irq, void *data)
{
	struct npu *npu = data;
	u32 status;

	if (irq == npu->irqs[0]) {
		status = readl(npu->core + NPU_ERROR_STATUS) & NPU_ERROR_MASK;
		if (!status)
			return IRQ_NONE;
		writel(status, npu->core + NPU_ERROR_CLEAR);
	} else if (irq == npu->irqs[1]) {
		if (!(readl(npu->core + NPU_WDOG_STATUS) & NPU_WDOG_BITE))
			return IRQ_NONE;
	} else {
		writel(0, npu->core + NPU_IPC_OUT);
		if (!npu_drain(npu, NPU_APPS_RX) && !npu_drain(npu, NPU_LOG))
			return IRQ_HANDLED;
	}

	npu_fault(npu);
	return IRQ_HANDLED;
}

int npu_ipc_request(struct platform_device *pdev, struct npu *npu)
{
	static const char * const names[] = { "error", "watchdog", "ipc" };
	int i, ret;

	spin_lock_init(&npu->ipc_lock);
	init_completion(&npu->done);
	for (i = 0; i < ARRAY_SIZE(names); i++) {
		ret = platform_get_irq_byname(pdev, names[i]);
		if (ret < 0)
			return ret;
		npu->irqs[i] = ret;
		ret = devm_request_threaded_irq(npu->dev, npu->irqs[i], NULL, npu_irq,
						IRQF_ONESHOT | IRQF_NO_AUTOEN, names[i], npu);
		if (ret)
			return ret;
	}
	return 0;
}

void npu_ipc_enable(struct npu *npu)
{
	int i;

	writel(0, npu->core + NPU_IPC_OUT);
	writel(NPU_ERROR_MASK, npu->core + NPU_ERROR_CLEAR);
	writel(NPU_ERROR_MASK, npu->core + NPU_ERROR_ENABLE);
	writel(NPU_ERROR_MASK, npu->core + NPU_ERROR_OWNER);
	writel(NPU_WDOG_BITE, npu->core + NPU_WDOG_OWNER);
	for (i = 0; i < ARRAY_SIZE(npu->irqs); i++)
		enable_irq(npu->irqs[i]);
}

void npu_ipc_disable(struct npu *npu)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(npu->irqs); i++)
		disable_irq(npu->irqs[i]);
	writel(0, npu->core + NPU_ERROR_ENABLE);
	writel(0, npu->core + NPU_IPC_OUT);
	writel(NPU_ERROR_MASK, npu->core + NPU_ERROR_CLEAR);
}

void npu_ipc_shutdown(struct npu *npu)
{
	struct npu_cmd cmd = {
		.size = sizeof(cmd),
		.type = NPU_CMD_SHUTDOWN,
		.id = ++npu->sequence,
		.flags = 0xf,
	};
	u32 status;

	if (npu_enqueue(npu, NPU_HIGH, &cmd) ||
	    readl_poll_timeout(npu->core + NPU_FW_STATUS, status,
			       status & NPU_FW_SHUTDOWN, 100, NPU_BOOT_TIMEOUT_US))
		dev_warn(npu->dev, "firmware shutdown timed out\n");
}

int npu_xfer(struct npu *npu, enum npu_command type, u32 flags, size_t len)
{
	static const enum npu_message responses[] = {
		[NPU_CMD_LOAD] = NPU_MSG_LOAD,
		[NPU_CMD_LOAD_V2] = NPU_MSG_LOAD,
		[NPU_CMD_UNLOAD] = NPU_MSG_UNLOAD,
		[NPU_CMD_EXECUTE] = NPU_MSG_EXECUTE,
		[NPU_CMD_EXECUTE_V2] = NPU_MSG_EXECUTE_V2,
		[NPU_CMD_SET_PROP] = NPU_MSG_SET_PROP,
		[NPU_CMD_GET_PROP] = NPU_MSG_GET_PROP,
	};
	struct npu_cmd *cmd = npu->cmd;
	long wait;
	int ret;

	lockdep_assert_held(&npu->lock);
	if (!npu->running || READ_ONCE(npu->failed))
		return -EIO;
	if (type >= ARRAY_SIZE(responses) || !responses[type] || len >= SZ_4K - sizeof(*cmd))
		return -EINVAL;

	cmd->size = sizeof(*cmd) + len;
	cmd->type = type;
	cmd->flags = flags;
	scoped_guard(spinlock_irqsave, &npu->ipc_lock) {
		if (npu->failed || npu->stopping)
			return -EIO;
		cmd->id = ++npu->sequence;
		npu->expected = responses[type];
		reinit_completion(&npu->done);
	}

	for (int i = 0; ; i++) {
		ret = npu_enqueue(npu, NPU_APPS_TX, cmd);
		if (ret != -ENOSPC || i == 5)
			break;
		msleep(20);
	}
	if (ret)
		goto abort;

	wait = wait_for_completion_killable_timeout(&npu->done,
						    msecs_to_jiffies(NPU_TX_TIMEOUT_MS));
	if (wait <= 0 || READ_ONCE(npu->failed)) {
		ret = wait < 0 ? wait : wait ? -EIO : -ETIMEDOUT;
		goto abort;
	}
	return npu->reply->status ? -EREMOTEIO : 0;

abort:
	npu_abort(npu);
	return ret;
}
