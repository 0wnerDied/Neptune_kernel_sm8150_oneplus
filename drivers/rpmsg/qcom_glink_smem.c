// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2016, Linaro Ltd
 */

#include <linux/io.h>
#include <linux/io-64-nonatomic-lo-hi.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/interrupt.h>
#include <linux/platform_device.h>
#include <linux/mailbox_client.h>
#include <linux/mfd/syscon.h>
#include <linux/slab.h>
#include <linux/rpmsg.h>
#include <linux/idr.h>
#include <linux/circ_buf.h>
#include <linux/soc/qcom/smem.h>
#include <linux/sizes.h>
#include <linux/delay.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>
#include <linux/list.h>

#include <linux/rpmsg/qcom_glink.h>

#include "qcom_glink_native.h"

#define FIFO_FULL_RESERVE 8
#define FIFO_ALIGNMENT 8
#define TX_BLOCKED_CMD_RESERVE 8 /* size of struct read_notif_request */

#define SMEM_GLINK_NATIVE_XPRT_DESCRIPTOR	478
#define SMEM_GLINK_NATIVE_XPRT_FIFO_0		479
#define SMEM_GLINK_NATIVE_XPRT_FIFO_1		480

/* SPSS uses one SMEM item for both FIFOs and their descriptors. */
struct glink_spss_descriptor {
	__le32 tx_tail;
	__le32 tx_head;
	__le32 tx_size;
	__le32 rx_tail;
	__le32 rx_head;
	__le32 rx_size;
	u8 tx[SZ_2K];
	u8 rx[SZ_2K];
};

static_assert(sizeof(struct glink_spss_descriptor) == 0x1018);

#define SPSS_DESC_ADDR		0x008
#define SPSS_DESC_SIZE		0x010
#define SPSS_TX_KICK		0x01c
#define SPSS_RX_STATUS		0x1000
#define SPSS_RX_CLEAR		0x1008
#define SPSS_RX_MASK		0x101c
#define SPSS_RX_GLINK		BIT(0)

struct qcom_glink_smem {
	struct device dev;

	int irq;
	struct qcom_glink *glink;

	struct mbox_client mbox_client;
	struct mbox_chan *mbox_chan;

	struct glink_spss_descriptor *spss;
	void __iomem *scsr;
	u32 remote_pid;
};

struct glink_smem_pipe {
	struct qcom_glink_pipe native;

	__le32 *tail;
	__le32 *head;

	void *fifo;

	struct qcom_glink_smem *smem;
};

#define to_smem_pipe(p) container_of(p, struct glink_smem_pipe, native)

static size_t glink_smem_rx_avail(struct qcom_glink_pipe *np)
{
	struct glink_smem_pipe *pipe = to_smem_pipe(np);
	struct qcom_glink_smem *smem = pipe->smem;
	size_t len;
	void *fifo;
	u32 head;
	u32 tail;

	if (!pipe->fifo) {
		fifo = qcom_smem_get(smem->remote_pid,
				     SMEM_GLINK_NATIVE_XPRT_FIFO_1, &len);
		if (IS_ERR(fifo)) {
			pr_err("failed to acquire RX fifo handle: %ld\n",
			       PTR_ERR(fifo));
			return 0;
		}

		pipe->fifo = fifo;
		pipe->native.length = len;
	}

	head = le32_to_cpu(READ_ONCE(*pipe->head));
	tail = le32_to_cpu(READ_ONCE(*pipe->tail));
	if (head >= np->length || tail >= np->length)
		return 0;

	if (head < tail)
		return pipe->native.length - tail + head;
	else
		return head - tail;
}

static void glink_smem_rx_peek(struct qcom_glink_pipe *np,
			       void *data, unsigned int offset, size_t count)
{
	struct glink_smem_pipe *pipe = to_smem_pipe(np);
	void __iomem *fifo = (__force void __iomem *)pipe->fifo;
	size_t len;
	u32 tail;

	tail = le32_to_cpu(*pipe->tail);
	tail += offset;
	if (tail >= pipe->native.length)
		tail -= pipe->native.length;

	/*
	 * Order the availability (head) read in glink_smem_rx_avail()
	 * against the FIFO payload read below, so APPS never consumes
	 * stale data the remote has not yet published.
	 */
	rmb();

	len = min_t(size_t, count, pipe->native.length - tail);
	if (len)
		memcpy_fromio(data, fifo + tail, len);

	if (len != count)
		memcpy_fromio(data + len, fifo, count - len);
}

static void glink_smem_rx_advance(struct qcom_glink_pipe *np,
				  size_t count)
{
	struct glink_smem_pipe *pipe = to_smem_pipe(np);
	u32 tail;

	tail = le32_to_cpu(*pipe->tail);

	tail += count;
	if (tail >= pipe->native.length)
		tail -= pipe->native.length;

	*pipe->tail = cpu_to_le32(tail);
}

static size_t glink_smem_tx_avail(struct qcom_glink_pipe *np)
{
	struct glink_smem_pipe *pipe = to_smem_pipe(np);
	u32 head;
	u32 tail;
	u32 avail;

	head = le32_to_cpu(READ_ONCE(*pipe->head));
	tail = le32_to_cpu(READ_ONCE(*pipe->tail));
	if (head >= np->length || tail >= np->length)
		return 0;

	if (tail <= head)
		avail = pipe->native.length - head + tail;
	else
		avail = tail - head;

	if (avail < (FIFO_FULL_RESERVE + TX_BLOCKED_CMD_RESERVE))
		avail = 0;
	else
		avail -= FIFO_FULL_RESERVE + TX_BLOCKED_CMD_RESERVE;

	return avail;
}

static unsigned int glink_smem_tx_write_one(struct glink_smem_pipe *pipe,
					    unsigned int head,
					    const void *data, size_t count)
{
	size_t len;

	len = min_t(size_t, count, pipe->native.length - head);
	if (len)
		memcpy(pipe->fifo + head, data, len);

	if (len != count)
		memcpy(pipe->fifo, data + len, count - len);

	head += count;
	if (head >= pipe->native.length)
		head -= pipe->native.length;

	return head;
}

static void glink_smem_tx_write(struct qcom_glink_pipe *glink_pipe,
				const void *hdr, size_t hlen,
				const void *data, size_t dlen)
{
	struct glink_smem_pipe *pipe = to_smem_pipe(glink_pipe);
	unsigned int head;

	head = le32_to_cpu(*pipe->head);

	head = glink_smem_tx_write_one(pipe, head, hdr, hlen);
	head = glink_smem_tx_write_one(pipe, head, data, dlen);

	/* Ensure head is always aligned to 8 bytes */
	head = ALIGN(head, 8);
	if (head >= pipe->native.length)
		head -= pipe->native.length;

	/* Ensure ordering of fifo and head update */
	wmb();

	*pipe->head = cpu_to_le32(head);
}

static void glink_smem_tx_kick(struct qcom_glink_pipe *glink_pipe)
{
	struct glink_smem_pipe *pipe = to_smem_pipe(glink_pipe);
	struct qcom_glink_smem *smem = pipe->smem;

	if (smem->scsr) {
		writel(BIT(0), smem->scsr + SPSS_TX_KICK);
		return;
	}

	mbox_send_message(smem->mbox_chan, NULL);
	mbox_client_txdone(smem->mbox_chan, 0);
}

static irqreturn_t qcom_glink_smem_intr(int irq, void *data)
{
	struct qcom_glink_smem *smem = data;

	if (smem->scsr) {
		if (!(readl(smem->scsr + SPSS_RX_STATUS) & SPSS_RX_GLINK))
			return IRQ_NONE;
		writel(SPSS_RX_GLINK, smem->scsr + SPSS_RX_CLEAR);
	}

	qcom_glink_native_rx(smem->glink);

	return IRQ_HANDLED;
}

static int glink_smem_init(struct qcom_glink_smem *smem,
			   struct glink_smem_pipe *tx_pipe,
			   struct glink_smem_pipe *rx_pipe)
{
	struct device *dev = &smem->dev;
	u32 remote_pid = smem->remote_pid;
	__le32 *descs;
	size_t size;
	int ret;

	ret = qcom_smem_alloc(remote_pid,
			      SMEM_GLINK_NATIVE_XPRT_DESCRIPTOR, 32);
	if (ret && ret != -EEXIST) {
		dev_err(dev, "failed to allocate glink descriptors\n");
		return ret;
	}

	descs = qcom_smem_get(remote_pid,
			      SMEM_GLINK_NATIVE_XPRT_DESCRIPTOR, &size);
	if (IS_ERR(descs)) {
		dev_err(dev, "failed to acquire xprt descriptor\n");
		return PTR_ERR(descs);
	}

	if (size != 32) {
		dev_err(dev, "glink descriptor of invalid size\n");
		return -EINVAL;
	}

	tx_pipe->tail = &descs[0];
	tx_pipe->head = &descs[1];
	rx_pipe->tail = &descs[2];
	rx_pipe->head = &descs[3];

	ret = qcom_smem_alloc(remote_pid, SMEM_GLINK_NATIVE_XPRT_FIFO_0,
			      SZ_16K);
	if (ret && ret != -EEXIST) {
		dev_err(dev, "failed to allocate TX fifo\n");
		return ret;
	}

	tx_pipe->fifo = qcom_smem_get(remote_pid, SMEM_GLINK_NATIVE_XPRT_FIFO_0,
				      &tx_pipe->native.length);
	if (IS_ERR(tx_pipe->fifo)) {
		dev_err(dev, "failed to acquire TX fifo\n");
		return PTR_ERR(tx_pipe->fifo);
	}

	smem->mbox_client.dev = &smem->dev;
	smem->mbox_client.knows_txdone = true;
	smem->mbox_chan = mbox_request_channel(&smem->mbox_client, 0);
	if (IS_ERR(smem->mbox_chan))
		return dev_err_probe(dev, PTR_ERR(smem->mbox_chan),
				     "failed to acquire IPC channel\n");

	*rx_pipe->tail = 0;
	*tx_pipe->head = 0;

	return 0;
}

static int glink_spss_init(struct qcom_glink_smem *smem,
			   struct glink_smem_pipe *tx, struct glink_smem_pipe *rx)
{
	struct device *dev = &smem->dev;
	struct glink_spss_descriptor *desc;
	resource_size_t len;
	phys_addr_t addr;
	size_t size;
	int ret;

	if (smem->remote_pid != 8)
		return -EINVAL;
	smem->scsr = devm_of_iomap(dev, dev->of_node->parent, 1, &len);
	if (IS_ERR(smem->scsr))
		return PTR_ERR(smem->scsr);
	if (len < SPSS_RX_MASK + sizeof(u32))
		return -EINVAL;

	ret = qcom_smem_alloc(smem->remote_pid, SMEM_GLINK_NATIVE_XPRT_DESCRIPTOR,
			      sizeof(*desc));
	if (ret && ret != -EEXIST)
		return ret;

	desc = qcom_smem_get(smem->remote_pid, SMEM_GLINK_NATIVE_XPRT_DESCRIPTOR, &size);
	if (IS_ERR(desc))
		return PTR_ERR(desc);
	if (size != sizeof(*desc))
		return -EINVAL;

	addr = qcom_smem_virt_to_phys(desc);
	if (!addr)
		return -EINVAL;

	smem->spss = desc;
	tx->tail = &desc->tx_tail;
	tx->head = &desc->tx_head;
	tx->fifo = desc->tx;
	tx->native.length = sizeof(desc->tx);
	rx->tail = &desc->rx_tail;
	rx->head = &desc->rx_head;
	rx->fifo = desc->rx;
	rx->native.length = sizeof(desc->rx);

	desc->tx_size = cpu_to_le32(sizeof(desc->tx));
	desc->rx_size = cpu_to_le32(sizeof(desc->rx));
	desc->tx_head = 0;
	desc->rx_tail = 0;
	writeq(addr, smem->scsr + SPSS_DESC_ADDR);
	writel(size, smem->scsr + SPSS_DESC_SIZE);

	return 0;
}

static void glink_smem_release_transport(struct qcom_glink_smem *smem)
{
	struct glink_spss_descriptor *desc = smem->spss;

	if (desc) {
		/* The SPSS descriptor survives a subsystem restart. */
		desc->tx_tail = 0;
		desc->tx_head = 0;
		desc->rx_tail = 0;
		desc->rx_head = 0;
	} else {
		mbox_free_channel(smem->mbox_chan);
	}
}

static void qcom_glink_smem_release(struct device *dev)
{
	struct qcom_glink_smem *smem = container_of(dev, struct qcom_glink_smem, dev);

	kfree(smem);
}

struct qcom_glink_smem *qcom_glink_smem_register(struct device *parent,
						 struct device_node *node)
{
	struct glink_smem_pipe *rx_pipe;
	struct glink_smem_pipe *tx_pipe;
	struct qcom_glink_smem *smem;
	struct qcom_glink *glink;
	struct device *dev;
	u32 remote_pid;
	int ret;

	smem = kzalloc_obj(*smem);
	if (!smem)
		return ERR_PTR(-ENOMEM);

	dev = &smem->dev;

	dev->parent = parent;
	dev->of_node = node;
	dev->release = qcom_glink_smem_release;
	dev_set_name(dev, "%s:%pOFn", dev_name(parent->parent), node);
	ret = device_register(dev);
	if (ret) {
		pr_err("failed to register glink edge\n");
		put_device(dev);
		return ERR_PTR(ret);
	}

	ret = of_property_read_u32(dev->of_node, "qcom,remote-pid",
				   &remote_pid);
	if (ret) {
		dev_err(dev, "failed to parse qcom,remote-pid\n");
		goto err_put_dev;
	}

	smem->remote_pid = remote_pid;

	rx_pipe = devm_kzalloc(dev, sizeof(*rx_pipe), GFP_KERNEL);
	tx_pipe = devm_kzalloc(dev, sizeof(*tx_pipe), GFP_KERNEL);
	if (!rx_pipe || !tx_pipe) {
		ret = -ENOMEM;
		goto err_put_dev;
	}

	smem->irq = of_irq_get(smem->dev.of_node, 0);
	if (smem->irq <= 0) {
		ret = smem->irq ?: -EINVAL;
		goto err_put_dev;
	}
	ret = devm_request_irq(&smem->dev, smem->irq, qcom_glink_smem_intr,
			       IRQF_NO_SUSPEND | IRQF_NO_AUTOEN,
			       "glink-smem", smem);
	if (ret) {
		dev_err(&smem->dev, "failed to request IRQ\n");
		goto err_put_dev;
	}

	if (IS_ENABLED(CONFIG_RPMSG_QCOM_GLINK_SPSS) &&
	    of_device_is_compatible(node->parent, "qcom,sm8150-spss-pas"))
		ret = glink_spss_init(smem, tx_pipe, rx_pipe);
	else
		ret = glink_smem_init(smem, tx_pipe, rx_pipe);
	if (ret)
		goto err_put_dev;

	rx_pipe->smem = smem;
	rx_pipe->native.avail = glink_smem_rx_avail;
	rx_pipe->native.peek = glink_smem_rx_peek;
	rx_pipe->native.advance = glink_smem_rx_advance;

	tx_pipe->smem = smem;
	tx_pipe->native.avail = glink_smem_tx_avail;
	tx_pipe->native.write = glink_smem_tx_write;
	tx_pipe->native.kick = glink_smem_tx_kick;

	glink = qcom_glink_native_probe(dev,
					GLINK_FEATURE_INTENT_REUSE,
					&rx_pipe->native, &tx_pipe->native,
					false);
	if (IS_ERR(glink)) {
		ret = PTR_ERR(glink);
		goto err_free_mbox;
	}

	smem->glink = glink;

	/* Only bank 0 bit 0 carries GLINK. Bank 1 belongs to QSEE. */
	if (smem->scsr)
		writel(GENMASK(3, 1), smem->scsr + SPSS_RX_MASK);
	enable_irq(smem->irq);

	return smem;

err_free_mbox:
	glink_smem_release_transport(smem);

err_put_dev:
	device_unregister(dev);

	return ERR_PTR(ret);
}
EXPORT_SYMBOL_GPL(qcom_glink_smem_register);

void qcom_glink_smem_abort(struct qcom_glink_smem *smem)
{
	if (smem)
		qcom_glink_native_abort(smem->glink);
}
EXPORT_SYMBOL_GPL(qcom_glink_smem_abort);

void qcom_glink_smem_unregister(struct qcom_glink_smem *smem)
{
	if (!smem)
		return;

	disable_irq(smem->irq);
	if (smem->scsr)
		writel(GENMASK(3, 0), smem->scsr + SPSS_RX_MASK);

	qcom_glink_native_remove(smem->glink);

	glink_smem_release_transport(smem);
	device_unregister(&smem->dev);
}
EXPORT_SYMBOL_GPL(qcom_glink_smem_unregister);

MODULE_AUTHOR("Bjorn Andersson <bjorn.andersson@linaro.org>");
MODULE_DESCRIPTION("Qualcomm GLINK SMEM driver");
MODULE_LICENSE("GPL v2");
