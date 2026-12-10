// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2016-2018, The Linux Foundation. All rights reserved.
 */

#include <linux/device.h>
#include <linux/fs.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include "qcom_glink_spi_internal.h"

#define WDSP_MAX_PENDING_BYTES	SZ_1M
#define WDSP_MAX_PENDING	64

enum wdsp_packet_type {
	WDSP_REG_PKT = 1,
	WDSP_CMD_PKT,
	WDSP_READY_PKT,
};

/* The signed client prefixes a naturally aligned 32-bit command with a byte. */
struct wdsp_user_cmd {
	u8 type;
	char channel[50];
	u8 padding[2];
	__le32 size;
} __packed;

static_assert(sizeof(struct wdsp_user_cmd) == 57);

struct wdsp_graph_file {
	struct qcom_glink_spi *glink;
	unsigned int flush_seq;
	bool flushed;
};

void qcom_wdsp_graph_tx_done(struct qcom_glink_spi *glink,
			     struct wdsp_graph_tx *tx)
{
	lockdep_assert_held(&glink->lock);
	list_del(&tx->node);
	glink->pending_count--;
	glink->pending_bytes -= tx->len;
	kvfree(tx);
}

void qcom_wdsp_graph_reply(struct qcom_glink_spi *glink, const void *data,
			   unsigned int len)
{
	struct wdsp_graph_reply *reply;
	unsigned int index;

	lockdep_assert_held(&glink->lock);
	if (glink->reply_count == WDSP_REPLY_COUNT) {
		dev_dbg_ratelimited(glink->dev, "WDSP GLINK reply queue full\n");
		return;
	}

	index = (glink->reply_head + glink->reply_count) % WDSP_REPLY_COUNT;
	reply = &glink->reply[index];
	reply->len = len;
	memcpy(reply->data, data, len);
	WRITE_ONCE(glink->reply_count, glink->reply_count + 1);
	wake_up_interruptible_all(&glink->wait);
}

static ssize_t wdsp_graph_read(struct file *file, char __user *buf, size_t count,
			       loff_t *ppos)
{
	struct wdsp_graph_file *graph = file->private_data;
	struct qcom_glink_spi *glink = graph->glink;
	unsigned int flush_seq = READ_ONCE(graph->flush_seq);
	struct wdsp_graph_reply *reply;
	ssize_t ret;
	u8 *data;

	if (!count)
		return 0;

	count = min_t(size_t, count, WDSP_REPLY_MAX);
	data = kmalloc(count, GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	for (;;) {
		ret = mutex_lock_interruptible(&glink->lock);
		if (ret)
			goto free;

		if (glink->dead || graph->flushed || glink->reply_count ||
		    graph->flush_seq != flush_seq)
			break;

		mutex_unlock(&glink->lock);
		if (file->f_flags & O_NONBLOCK) {
			ret = -EAGAIN;
			goto free;
		}

		ret = wait_event_interruptible(glink->wait,
					       READ_ONCE(glink->dead) ||
					       READ_ONCE(graph->flushed) ||
					       READ_ONCE(graph->flush_seq) != flush_seq ||
					       READ_ONCE(glink->reply_count));
		if (ret)
			goto free;
	}

	if (glink->dead) {
		ret = -ENODEV;
	} else if (graph->flushed || graph->flush_seq != flush_seq) {
		WRITE_ONCE(graph->flushed, false);
		ret = -EINVAL;
	} else {
		reply = &glink->reply[glink->reply_head];
		ret = min_t(size_t, count, reply->len);
		memcpy(data, reply->data, ret);
		glink->reply_head = (glink->reply_head + 1) % WDSP_REPLY_COUNT;
		WRITE_ONCE(glink->reply_count, glink->reply_count - 1);
	}
	mutex_unlock(&glink->lock);

	if (ret > 0 && copy_to_user(buf, data, ret))
		ret = -EFAULT;

free:
	kfree(data);
	return ret;
}

static int wdsp_graph_ready(struct qcom_glink_spi *glink)
{
	unsigned int generation = READ_ONCE(glink->generation);
	long ret;

	ret = wait_event_interruptible_timeout(glink->wait,
					       READ_ONCE(glink->dead) ||
					       READ_ONCE(glink->generation) != generation ||
					       READ_ONCE(glink->ready_channels) ==
					       WDSP_CHANNEL_COUNT,
					       msecs_to_jiffies(2000));
	if (ret < 0)
		return ret;

	mutex_lock(&glink->lock);
	if (glink->dead)
		ret = -ENODEV;
	else if (glink->generation != generation)
		ret = -ENETRESET;
	else if (glink->ready_channels == WDSP_CHANNEL_COUNT)
		ret = 0;
	else
		ret = -ETIMEDOUT;
	mutex_unlock(&glink->lock);

	return ret;
}

static int wdsp_graph_command(struct qcom_glink_spi *glink,
			      const char __user *buf, size_t count)
{
	struct wdsp_user_cmd cmd;
	struct wdsp_graph_tx *tx;
	unsigned int len;
	int channel;
	int ret;

	if (count <= sizeof(cmd))
		return -EINVAL;
	if (copy_from_user(&cmd, buf, sizeof(cmd)))
		return -EFAULT;

	len = le32_to_cpu(cmd.size);
	if (cmd.type != WDSP_CMD_PKT || !len || len > count - sizeof(cmd) ||
	    !memchr(cmd.channel, '\0', sizeof(cmd.channel)))
		return -EINVAL;

	channel = glink_spi_channel_index(cmd.channel);
	if (channel < 0)
		return -EINVAL;

	tx = kvzalloc_flex(*tx, data, len);
	if (!tx)
		return -ENOMEM;

	if (copy_from_user(tx->data, buf + sizeof(cmd), len)) {
		ret = -EFAULT;
		goto free;
	}

	tx->len = len;
	tx->channel = channel;

	mutex_lock(&glink->lock);
	if (glink->dead) {
		ret = -ENODEV;
	} else if (glink->channel[channel].state != GLINK_SPI_OPENED) {
		ret = -ENETRESET;
	} else if (glink->pending_count == WDSP_MAX_PENDING ||
		   len > WDSP_MAX_PENDING_BYTES - glink->pending_bytes) {
		ret = -EAGAIN;
	} else {
		list_add_tail(&tx->node, &glink->pending);
		glink->pending_count++;
		glink->pending_bytes += len;
		qcom_glink_spi_notify(glink);
		mutex_unlock(&glink->lock);
		return 0;
	}
	mutex_unlock(&glink->lock);
free:
	kvfree(tx);
	return ret;
}

static ssize_t wdsp_graph_write(struct file *file, const char __user *buf,
				size_t count, loff_t *ppos)
{
	struct wdsp_graph_file *graph = file->private_data;
	struct qcom_glink_spi *glink = graph->glink;
	u8 type;

	if (!count || count > WDSP_WRITE_MAX)
		return -EINVAL;
	if (READ_ONCE(glink->dead))
		return -ENODEV;
	if (get_user(type, buf))
		return -EFAULT;

	switch (type) {
	case WDSP_REG_PKT:
		return 0;
	case WDSP_READY_PKT:
		return wdsp_graph_ready(glink);
	case WDSP_CMD_PKT:
		return wdsp_graph_command(glink, buf, count);
	default:
		return -EINVAL;
	}
}

static int wdsp_graph_open(struct inode *inode, struct file *file)
{
	struct miscdevice *misc = file->private_data;
	struct qcom_glink_spi *glink = container_of(misc, struct qcom_glink_spi,
						    misc);
	struct wdsp_graph_file *graph;

	if (READ_ONCE(glink->dead))
		return -ENODEV;

	graph = kzalloc_obj(*graph);
	if (!graph)
		return -ENOMEM;

	kref_get(&glink->ref);
	graph->glink = glink;
	file->private_data = graph;
	return nonseekable_open(inode, file);
}

static int wdsp_graph_flush(struct file *file, fl_owner_t id)
{
	struct wdsp_graph_file *graph = file->private_data;
	struct qcom_glink_spi *glink = graph->glink;

	mutex_lock(&glink->lock);
	WRITE_ONCE(graph->flush_seq, graph->flush_seq + 1);
	WRITE_ONCE(graph->flushed, true);
	wake_up_interruptible_all(&glink->wait);
	mutex_unlock(&glink->lock);
	return 0;
}

static int wdsp_graph_release(struct inode *inode, struct file *file)
{
	struct wdsp_graph_file *graph = file->private_data;

	glink_spi_put(graph->glink);
	kfree(graph);
	return 0;
}

static const struct file_operations wdsp_graph_fops = {
	.owner = THIS_MODULE,
	.open = wdsp_graph_open,
	.read = wdsp_graph_read,
	.write = wdsp_graph_write,
	.flush = wdsp_graph_flush,
	.release = wdsp_graph_release,
};

int qcom_wdsp_graph_register(struct qcom_glink_spi *glink)
{
	glink->misc.minor = MISC_DYNAMIC_MINOR;
	glink->misc.name = "wcd-dsp-glink";
	glink->misc.fops = &wdsp_graph_fops;
	glink->misc.parent = glink->dev;
	return misc_register(&glink->misc);
}
