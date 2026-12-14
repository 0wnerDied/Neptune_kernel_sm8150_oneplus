// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2018, 2020 The Linux Foundation. All rights reserved.
 * SM8150 Venus FastCVPD GLINK protocol.
 */

#include <linux/completion.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/of_reserved_mem.h>
#include <linux/rpmsg.h>
#include <linux/slab.h>
#include <linux/unaligned.h>

#include "fastcvpd.h"

#define FASTCVPD_DMA_ATTRS (DMA_ATTR_FORCE_CONTIGUOUS | DMA_ATTR_WRITE_COMBINE)

enum fastcvpd_cmd {
	FASTCVPD_SEND_QUEUE,
	FASTCVPD_SUSPEND,
	FASTCVPD_RESUME,
	FASTCVPD_SHUTDOWN,
};

struct fastcvpd_msg {
	__le32 cmd;
	__le32 status;
	__le64 phys;
	__le32 size;
	__le32 reserved;
};

static_assert(sizeof(struct fastcvpd_msg) == 24);

struct fastcvpd {
	struct fastcvpd_queue queue;
	struct device *dev;
	struct device *pool_dev;
	dma_addr_t pool_dma;
	phys_addr_t phys;
	u64 owners;
	struct rpmsg_driver driver;
	struct rpmsg_device *rpdev;
	/* Pin the endpoint across sends and the shutdown acknowledgment. */
	struct mutex lock;
	enum fastcvpd_state state;
	bool published;
	bool uncertain;
	struct completion done;
	int reply;
};

static const struct rpmsg_device_id fastcvpd_ids[] = {
	{ .name = "fastcvpd-glink-apps-dsp" },
	{}
};
MODULE_DEVICE_TABLE(rpmsg, fastcvpd_ids);

static int fastcvpd_assign(struct fastcvpd *dsp, bool share)
{
	static const struct qcom_scm_vmperm perms[] = {
		{ QCOM_SCM_VMID_HLOS, QCOM_SCM_PERM_RWX },
		{ QCOM_SCM_VMID_CDSP, QCOM_SCM_PERM_RW },
	};
	int ret;

	if (!!(dsp->owners & BIT_ULL(QCOM_SCM_VMID_CDSP)) == share)
		return 0;

	if (!qcom_scm_is_available())
		return -ENODEV;

	ret = qcom_scm_assign_mem(dsp->phys, dsp->queue.size, &dsp->owners,
				  perms, share ? ARRAY_SIZE(perms) : 1);
	if (ret)
		dev_err(dsp->dev, "FastCVPD queue assignment failed: %d\n", ret);

	return ret;
}

static int fastcvpd_send(struct fastcvpd *dsp, enum fastcvpd_cmd cmd)
{
	struct fastcvpd_msg msg = { .cmd = cpu_to_le32(cmd) };

	lockdep_assert_held(&dsp->lock);
	if (cmd == FASTCVPD_SEND_QUEUE) {
		msg.phys = cpu_to_le64(dsp->phys);
		msg.size = cpu_to_le32(dsp->queue.size);
	}

	return rpmsg_send(dsp->rpdev->ept, &msg, sizeof(msg));
}

static int fastcvpd_publish(struct fastcvpd *dsp)
{
	int ret;

	/* Retry any outstanding reclaim from an earlier endpoint. */
	ret = fastcvpd_assign(dsp, false);
	if (ret)
		return ret;

	ret = fastcvpd_assign(dsp, true);
	if (ret)
		return ret;

	ret = fastcvpd_send(dsp, FASTCVPD_SEND_QUEUE);
	if (ret)
		fastcvpd_assign(dsp, false);
	else
		dsp->published = true;

	return ret;
}

static int fastcvpd_stop(struct fastcvpd *dsp)
{
	int ret;

	if (dsp->published) {
		reinit_completion(&dsp->done);
		WRITE_ONCE(dsp->reply, -EINPROGRESS);
		ret = fastcvpd_send(dsp, FASTCVPD_SHUTDOWN);
		if (!ret) {
			if (wait_for_completion_timeout(&dsp->done, msecs_to_jiffies(1000)))
				ret = READ_ONCE(dsp->reply);
			else
				ret = -ETIMEDOUT;
		}
		if (ret) {
			/* Replies have no ID. Never reuse a queue after a lost ACK. */
			dsp->uncertain = true;
			return ret;
		}
		dsp->published = false;
	}

	return fastcvpd_assign(dsp, false);
}

int fastcvpd_set_state(struct fastcvpd_queue *queue, enum fastcvpd_state state)
{
	struct fastcvpd *dsp;
	int ret = 0;

	if (!queue)
		return 0;

	dsp = container_of(queue, struct fastcvpd, queue);
	guard(mutex)(&dsp->lock);
	if (dsp->uncertain)
		return -EIO;

	if (state == FASTCVPD_OFF) {
		dsp->state = state;
		return fastcvpd_stop(dsp);
	}

	if (state == FASTCVPD_SUSPENDED) {
		if (dsp->published && dsp->state == FASTCVPD_RUNNING)
			ret = fastcvpd_send(dsp, FASTCVPD_SUSPEND);
		if (!ret)
			dsp->state = state;
		return ret;
	}

	if (dsp->published && dsp->state == FASTCVPD_SUSPENDED) {
		ret = fastcvpd_send(dsp, FASTCVPD_RESUME);
		if (ret)
			return ret;
	}

	dsp->state = state;
	if (!dsp->published && dsp->rpdev)
		return fastcvpd_publish(dsp);

	return 0;
}

static int fastcvpd_receive(struct rpmsg_device *rpdev, void *data, int len,
			    void *priv, u32 src)
{
	struct fastcvpd *dsp = dev_get_drvdata(&rpdev->dev);
	int ret;

	if (!dsp || len != sizeof(__le32))
		return -EINVAL;

	ret = get_unaligned_le32(data) ? -EREMOTEIO : 0;
	if (cmpxchg(&dsp->reply, -EINPROGRESS, ret) == -EINPROGRESS)
		complete(&dsp->done);

	return 0;
}

static int fastcvpd_probe(struct rpmsg_device *rpdev)
{
	struct fastcvpd *dsp = container_of(rpdev->dev.driver, struct fastcvpd, driver.drv);
	const char *label;
	int ret;

	if (of_property_read_string(rpdev->dev.parent->of_node, "label", &label) ||
	    strcmp(label, "cdsp"))
		return -ENODEV;

	guard(mutex)(&dsp->lock);
	if (dsp->rpdev)
		return -EBUSY;

	dsp->rpdev = rpdev;
	dev_set_drvdata(&rpdev->dev, dsp);
	if (dsp->state == FASTCVPD_RUNNING) {
		ret = fastcvpd_publish(dsp);
		if (ret)
			dev_warn(dsp->dev, "FastCVPD queue publish failed: %d\n", ret);
	}

	return 0;
}

static void fastcvpd_remove(struct rpmsg_device *rpdev)
{
	struct fastcvpd *dsp = dev_get_drvdata(&rpdev->dev);

	guard(mutex)(&dsp->lock);
	dev_set_drvdata(&rpdev->dev, NULL);
	dsp->rpdev = NULL;
	dsp->published = false;
	if (!dsp->uncertain)
		fastcvpd_assign(dsp, false);
}

static void fastcvpd_pool_dev_release(struct device *dev)
{
	kfree(dev);
}

static void fastcvpd_release(void *data)
{
	struct fastcvpd *dsp = data;
	struct fastcvpd_queue *q = &dsp->queue;

	fastcvpd_set_state(q, FASTCVPD_OFF);
	unregister_rpmsg_driver(&dsp->driver);
	if (dsp->uncertain || fastcvpd_assign(dsp, false)) {
		dev_err(dsp->dev, "retaining unconfirmed FastCVPD queue\n");
	} else {
		dma_unmap_page_attrs(dsp->dev, q->iova, q->size,
				     DMA_BIDIRECTIONAL,
				     DMA_ATTR_SKIP_CPU_SYNC);
		dma_free_attrs(dsp->pool_dev, q->size, q->kva, dsp->pool_dma,
			       FASTCVPD_DMA_ATTRS);
	}
	of_reserved_mem_device_release(dsp->pool_dev);
	put_device(dsp->pool_dev);
}

struct fastcvpd_queue *fastcvpd_create(struct device *dev, u32 size)
{
	struct device_node *np __free(device_node) =
		of_get_available_child_by_name(dev->of_node, "cdsp-queue");
	struct fastcvpd_queue *q;
	struct device *pool_dev;
	struct fastcvpd *dsp;
	struct resource res;
	int ret;

	if (!np)
		return NULL;

	dsp = devm_kzalloc(dev, sizeof(*dsp), GFP_KERNEL);
	if (!dsp)
		return ERR_PTR(-ENOMEM);

	ret = of_reserved_mem_region_to_resource(np, 0, &res);
	if (ret)
		return ERR_PTR(ret);

	pool_dev = kzalloc_obj(*pool_dev);
	if (!pool_dev)
		return ERR_PTR(-ENOMEM);

	device_initialize(pool_dev);
	pool_dev->parent = dev;
	pool_dev->release = fastcvpd_pool_dev_release;
	ret = dev_set_name(pool_dev, "venus-fastcvpd");
	if (ret)
		goto put_pool;

	ret = dma_coerce_mask_and_coherent(pool_dev, DMA_BIT_MASK(32));
	if (ret)
		goto put_pool;

	ret = of_reserved_mem_device_init_by_idx(pool_dev, np, 0);
	if (ret)
		goto put_pool;

	q = &dsp->queue;
	q->size = size;
	q->kva = dma_alloc_attrs(pool_dev, size, &dsp->pool_dma, GFP_KERNEL,
				 FASTCVPD_DMA_ATTRS);
	if (!q->kva) {
		ret = -ENOMEM;
		goto release;
	}

	dsp->phys = dsp->pool_dma;
	if (!IS_ALIGNED(dsp->phys, PAGE_SIZE) ||
	    dsp->phys < res.start || dsp->phys > U32_MAX - (size - 1) ||
	    dsp->phys + size - 1 > res.end) {
		ret = -ERANGE;
		goto free_queue;
	}

	q->iova = dma_map_page_attrs(dev, phys_to_page(dsp->phys), 0, size,
				     DMA_BIDIRECTIONAL,
				     DMA_ATTR_SKIP_CPU_SYNC);
	if (dma_mapping_error(dev, q->iova)) {
		ret = -ENOMEM;
		goto free_queue;
	}

	if (!IS_ALIGNED(q->iova, SZ_1M) || q->iova > U32_MAX - (size - 1)) {
		ret = -ERANGE;
		goto unmap_queue;
	}

	dsp->dev = dev;
	dsp->pool_dev = pool_dev;
	dsp->owners = BIT_ULL(QCOM_SCM_VMID_HLOS);
	mutex_init(&dsp->lock);
	init_completion(&dsp->done);
	dsp->driver.drv.name = "venus-fastcvpd";
	dsp->driver.id_table = fastcvpd_ids;
	dsp->driver.probe = fastcvpd_probe;
	dsp->driver.remove = fastcvpd_remove;
	dsp->driver.callback = fastcvpd_receive;
	ret = register_rpmsg_driver(&dsp->driver);
	if (ret)
		goto unmap_queue;

	ret = devm_add_action_or_reset(dev, fastcvpd_release, dsp);
	return ret ? ERR_PTR(ret) : q;

unmap_queue:
	dma_unmap_page_attrs(dev, q->iova, size, DMA_BIDIRECTIONAL,
			     DMA_ATTR_SKIP_CPU_SYNC);
free_queue:
	dma_free_attrs(pool_dev, size, q->kva, dsp->pool_dma,
		       FASTCVPD_DMA_ATTRS);
release:
	of_reserved_mem_device_release(pool_dev);
put_pool:
	put_device(pool_dev);
	return ERR_PTR(ret);
}
