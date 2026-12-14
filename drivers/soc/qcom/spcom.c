// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm secure processor communication
 * Copyright (c) 2015-2018, The Linux Foundation. All rights reserved.
 */

#include <linux/ctype.h>
#include <linux/delay.h>
#include <linux/dma-buf.h>
#include <linux/miscdevice.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/poll.h>
#include <linux/remoteproc.h>
#include <linux/rpmsg.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <uapi/linux/spcom.h>

#define SPCOM_MAX_DATA	268
#define SPCOM_TXN_INIT	0x12345678

static_assert(sizeof(struct spcom_send_command) == 12);
static_assert(sizeof(struct spcom_user_send_modified_command) == 44);
static_assert(sizeof(struct spcom_user_create_channel_command) == 36);

struct spcom_msg {
	__le32 reserved;
	__le32 txn;
	u8 data[SPCOM_MAX_DATA];
};

enum spcom_role {
	SPCOM_IDLE,
	SPCOM_CLIENT,
	SPCOM_SERVER,
};

enum spcom_map_state {
	SPCOM_UNMAPPED,
	SPCOM_MAPPED,
	SPCOM_ABANDONED,
	SPCOM_RECLAIM,
};

struct spcom_map {
	struct dma_buf_attachment *attach;
	struct sg_table *sgt;
};

struct spcom {
	struct device *dev;
	struct device_node *edge;
	struct rproc *rproc;
	struct kref ref;
	struct mutex lock;
	struct list_head channels;
	wait_queue_head_t wait;
	atomic_t connected;
	atomic_t changes;
	unsigned int count;
	bool booted;
	bool removed;
};

struct spcom_channel {
	struct spcom *sp;
	struct list_head list;
	struct miscdevice misc;
	struct rpmsg_driver drv;
	struct rpmsg_device_id ids[2];
	char driver_name[SPCOM_CHANNEL_NAME_SIZE + 6];
	struct rpmsg_device *rpdev;
	struct mutex lock;
	struct mutex tx_lock;
	spinlock_t rx_lock;
	struct spcom_msg rx;
	u32 len;
	u32 txn;
	u32 timeout;
	enum spcom_role role;
	atomic_t changes;
	bool busy;
	enum spcom_map_state map_state;
	bool control;
	bool ssr;
	struct dma_buf *locked[SPCOM_MAX_CHANNELS + SPCOM_MAX_ION_BUF];
	struct spcom_map maps[SPCOM_MAX_ION_BUF];
};

struct spcom_file {
	struct spcom_channel *ch;
	int link;
	int channel;
};

static void spcom_unmap(struct spcom_channel *ch)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(ch->maps); i++) {
		struct spcom_map *map = &ch->maps[i];
		struct dma_buf *buf;

		if (!map->attach)
			continue;
		buf = map->attach->dmabuf;
		dma_buf_unmap_attachment_unlocked(map->attach, map->sgt, DMA_BIDIRECTIONAL);
		dma_buf_detach(buf, map->attach);
		dma_buf_put(buf);
		map->attach = NULL;
	}
	guard(spinlock_irqsave)(&ch->rx_lock);
	ch->map_state = SPCOM_UNMAPPED;
}

static int spcom_map(struct spcom_channel *ch, struct spcom_map *map,
		     const struct spcom_ion_info *info, u8 *data, u32 len)
{
	struct dma_buf_attachment *attach;
	struct dma_buf *buf;
	struct sg_table *sgt;
	int ret;

	if (info->fd < 0)
		return 0;
	if (len < sizeof(u64) || info->buf_offset > len - sizeof(u64))
		return -EINVAL;

	buf = dma_buf_get(info->fd);
	if (IS_ERR(buf))
		return PTR_ERR(buf);
	attach = dma_buf_attach(buf, ch->sp->dev);
	if (IS_ERR(attach)) {
		ret = PTR_ERR(attach);
		goto put;
	}
	sgt = dma_buf_map_attachment_unlocked(attach, DMA_BIDIRECTIONAL);
	if (IS_ERR(sgt)) {
		ret = PTR_ERR(sgt);
		goto detach;
	}
	if (sgt->nents != 1 || !sg_page(sgt->sgl) || sg_dma_len(sgt->sgl) < buf->size ||
	    sg_dma_address(sgt->sgl) != sg_phys(sgt->sgl)) {
		dma_buf_unmap_attachment_unlocked(attach, sgt, DMA_BIDIRECTIONAL);
		ret = -EINVAL;
		goto detach;
	}
	put_unaligned_le64(sg_dma_address(sgt->sgl), data + info->buf_offset);
	scoped_guard(spinlock_irqsave, &ch->rx_lock)
		ch->map_state = SPCOM_MAPPED;
	map->attach = attach;
	map->sgt = sgt;
	return 0;

detach:
	dma_buf_detach(buf, attach);
put:
	dma_buf_put(buf);
	return ret;
}

static void spcom_unlock_all(struct spcom_channel *ch)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(ch->locked); i++) {
		if (ch->locked[i])
			dma_buf_put(ch->locked[i]);
		ch->locked[i] = NULL;
	}
}

static int spcom_pin(struct spcom_channel *ch, u32 fd, bool lock)
{
	struct dma_buf *buf;
	int i, slot = -1;

	if (!lock && fd == SPCOM_ION_FD_UNLOCK_ALL) {
		spcom_unlock_all(ch);
		return 0;
	}
	if (fd > INT_MAX)
		return -EINVAL;
	buf = dma_buf_get(fd);
	if (IS_ERR(buf))
		return PTR_ERR(buf);
	for (i = 0; i < ARRAY_SIZE(ch->locked); i++) {
		if (!ch->locked[i])
			slot = i;
		if (ch->locked[i] != buf)
			continue;
		dma_buf_put(buf);
		if (lock)
			return -EINVAL;
		ch->locked[i] = NULL;
		dma_buf_put(buf);
		return 0;
	}
	if (lock && slot >= 0) {
		ch->locked[slot] = buf;
		return 0;
	}
	dma_buf_put(buf);
	return lock ? -ENOSPC : -EINVAL;
}

static int spcom_rx(struct rpmsg_device *rpdev, void *data, int len, void *priv, u32 src)
{
	struct spcom_channel *ch = dev_get_drvdata(&rpdev->dev);
	const struct spcom_msg *msg = data;
	unsigned long flags;

	if (!ch || len <= (int)offsetof(struct spcom_msg, data) || len > (int)sizeof(*msg))
		return -EINVAL;

	spin_lock_irqsave(&ch->rx_lock, flags);
	if (READ_ONCE(ch->rpdev) != rpdev || ch->len ||
	    (ch->role == SPCOM_CLIENT && ch->txn != le32_to_cpu(msg->txn))) {
		spin_unlock_irqrestore(&ch->rx_lock, flags);
		return -EAGAIN;
	}
	if (ch->map_state == SPCOM_ABANDONED) {
		/* A late reply ends remote access to the previous session's buffers. */
		ch->map_state = SPCOM_RECLAIM;
		ch->txn++;
		spin_unlock_irqrestore(&ch->rx_lock, flags);
		return 0;
	}
	if (ch->role == SPCOM_IDLE)
		ch->role = SPCOM_SERVER;
	memcpy(&ch->rx, data, len);
	ch->len = len - offsetof(struct spcom_msg, data);
	spin_unlock_irqrestore(&ch->rx_lock, flags);
	wake_up_interruptible(&ch->sp->wait);
	return 0;
}

static int spcom_connect(struct rpmsg_device *rpdev)
{
	struct spcom_channel *ch = container_of(rpdev->dev.driver, struct spcom_channel, drv.drv);
	struct spcom *sp = ch->sp;

	if (!rpdev->dev.parent || rpdev->dev.parent->parent != &sp->rproc->dev)
		return -ENODEV;

	guard(mutex)(&ch->lock);
	if (ch->rpdev)
		return -EBUSY;
	ch->txn = SPCOM_TXN_INIT;
	dev_set_drvdata(&rpdev->dev, ch);
	WRITE_ONCE(ch->rpdev, rpdev);
	atomic_inc(&ch->changes);
	if (atomic_inc_return(&sp->connected) == 1)
		atomic_inc(&sp->changes);
	wake_up_interruptible(&sp->wait);
	return 0;
}

static void spcom_disconnect(struct rpmsg_device *rpdev)
{
	struct spcom_channel *ch = dev_get_drvdata(&rpdev->dev);
	struct spcom *sp = ch->sp;

	guard(mutex)(&ch->lock);
	scoped_guard(spinlock_irqsave, &ch->rx_lock) {
		WRITE_ONCE(ch->rpdev, NULL);
		ch->role = SPCOM_IDLE;
		WRITE_ONCE(ch->timeout, 0);
		ch->len = 0;
		memzero_explicit(&ch->rx, sizeof(ch->rx));
	}
	dev_set_drvdata(&rpdev->dev, NULL);
	spcom_unmap(ch);
	spcom_unlock_all(ch);
	atomic_inc(&ch->changes);
	if (atomic_dec_and_test(&sp->connected))
		atomic_inc(&sp->changes);
	wake_up_interruptible(&sp->wait);
}

static void spcom_free(struct kref *ref)
{
	struct spcom *sp = container_of(ref, struct spcom, ref);
	struct spcom_channel *ch, *next;

	list_for_each_entry_safe(ch, next, &sp->channels, list) {
		list_del(&ch->list);
		kfree_sensitive(ch);
	}
	of_node_put(sp->edge);
	rproc_put(sp->rproc);
	kfree(sp);
}

static int spcom_open(struct inode *inode, struct file *file)
{
	struct spcom_channel *ch = container_of(file->private_data, struct spcom_channel, misc);
	struct spcom_file *ctx;

	guard(mutex)(&ch->lock);
	if (READ_ONCE(ch->sp->removed))
		return -ENODEV;
	if (ch->busy)
		return -EBUSY;
	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;
	ch->busy = !ch->control && !ch->ssr;
	kref_get(&ch->sp->ref);
	ctx->ch = ch;
	ctx->link = atomic_read(&ch->sp->changes);
	ctx->channel = atomic_read(&ch->changes);
	file->private_data = ctx;
	return stream_open(inode, file);
}

static void spcom_abandon(struct spcom_channel *ch)
{
	if (ch->map_state == SPCOM_MAPPED && !ch->len && ch->role == SPCOM_CLIENT)
		ch->map_state = SPCOM_ABANDONED;
	if (ch->map_state == SPCOM_ABANDONED)
		return;
	if (ch->len)
		ch->map_state = SPCOM_RECLAIM;
	ch->txn++;
}

static int spcom_release(struct inode *inode, struct file *file)
{
	struct spcom_file *ctx = file->private_data;
	struct spcom_channel *ch = ctx->ch;

	scoped_guard(mutex, &ch->lock) {
		if (ch->busy) {
			guard(spinlock_irqsave)(&ch->rx_lock);
			spcom_abandon(ch);
			ch->len = 0;
			memzero_explicit(&ch->rx, sizeof(ch->rx));
			ch->busy = false;
		}
	}
	kref_put(&ch->sp->ref, spcom_free);
	kfree(ctx);
	return 0;
}

static __poll_t spcom_poll(struct file *file, poll_table *pt)
{
	struct spcom_file *ctx = file->private_data;
	struct spcom_channel *ch = ctx->ch;
	unsigned int events = (__force unsigned int)poll_requested_events(pt);
	unsigned int mask = events & (SPCOM_POLL_LINK_STATE | SPCOM_POLL_CH_CONNECT);
	int *seen, current_seq;
	bool ready;

	poll_wait(file, &ch->sp->wait, pt);
	if (READ_ONCE(ch->sp->removed))
		return EPOLLHUP;
	if (mask == SPCOM_POLL_LINK_STATE) {
		seen = &ctx->link;
		current_seq = atomic_read(&ch->sp->changes);
		ready = atomic_read(&ch->sp->connected) > 0;
	} else if (mask == SPCOM_POLL_CH_CONNECT && !ch->control && !ch->ssr) {
		seen = &ctx->channel;
		current_seq = atomic_read(&ch->changes);
		ready = READ_ONCE(ch->rpdev) != NULL;
	} else {
		return EPOLLERR;
	}
	if ((events & SPCOM_POLL_WAIT_FLAG) && READ_ONCE(*seen) == current_seq)
		return 0;
	WRITE_ONCE(*seen, current_seq);
	return (__force __poll_t)(SPCOM_POLL_READY_FLAG | (ready ? mask : 0));
}

static ssize_t spcom_read(struct file *file, char __user *buf, size_t size, loff_t *off)
{
	struct spcom_file *ctx = file->private_data;
	struct spcom_channel *ch = ctx->ch;
	bool peek = size == SPCOM_GET_NEXT_REQUEST_SIZE;
	unsigned long timeout;
	struct spcom_msg msg;
	int seq;
	long ret;
	u32 len;

	if (!size || (!peek && size > SPCOM_MAX_DATA) || ch->control || ch->ssr)
		return -EINVAL;

	seq = atomic_read(&ch->changes);
	if (!READ_ONCE(ch->rpdev))
		return -ENOTCONN;
	timeout = READ_ONCE(ch->timeout);
	ret = wait_event_interruptible_timeout(ch->sp->wait, READ_ONCE(ch->len) ||
			seq != atomic_read(&ch->changes),
			timeout ? msecs_to_jiffies(timeout) : MAX_SCHEDULE_TIMEOUT);
	if (ret < 0)
		return ret;
	guard(mutex)(&ch->lock);
	if (seq != atomic_read(&ch->changes))
		return -ENOTCONN;
	scoped_guard(spinlock_irqsave, &ch->rx_lock) {
		len = ch->len;
		if (!len) {
			if (!ret)
				spcom_abandon(ch);
			return ret ? -EAGAIN : -ETIMEDOUT;
		}
		if (!peek) {
			msg = ch->rx;
			if (ch->role == SPCOM_SERVER)
				ch->txn = le32_to_cpu(msg.txn);
			memzero_explicit(&ch->rx, sizeof(ch->rx));
			ch->len = 0;
		}
	}

	if (peek)
		return put_user(len, (u32 __user *)buf) ? -EFAULT : (ssize_t)sizeof(len);
	spcom_unmap(ch);
	size = min_t(size_t, size, len);
	ret = copy_to_user(buf, msg.data, size) ? -EFAULT : (long)size;
	memzero_explicit(&msg, sizeof(msg));
	return ret;
}

static int spcom_send(struct spcom_channel *ch, const void *cmd, size_t size, bool modified)
{
	const struct spcom_user_send_modified_command *mod = cmd;
	const struct spcom_send_command *plain = cmd;
	const size_t header = modified ? sizeof(*mod) : sizeof(*plain);
	struct spcom_msg msg = {};
	unsigned long deadline;
	u32 len, timeout;
	int i, ret, seq = atomic_read(&ch->changes);

	if (size < header)
		return -EINVAL;
	len = modified ? mod->buf_size : plain->buf_size;
	timeout = modified ? mod->timeout_msec : plain->timeout_msec;
	if (!len || len > sizeof(msg.data) || size != header + len)
		return -EINVAL;

	scoped_guard(spinlock_irqsave, &ch->rx_lock) {
		if (ch->len || ch->map_state == SPCOM_ABANDONED ||
		    ch->map_state == SPCOM_MAPPED)
			return -EBUSY;
	}
	spcom_unmap(ch);
	memcpy(msg.data, cmd + header, len);
	if (modified) {
		for (i = 0; i < ARRAY_SIZE(ch->maps); i++) {
			ret = spcom_map(ch, &ch->maps[i], &mod->ion_info[i], msg.data, len);
			if (ret)
				goto out;
		}
	}
	scoped_guard(spinlock_irqsave, &ch->rx_lock) {
		if (ch->role == SPCOM_IDLE)
			ch->role = SPCOM_CLIENT;
		if (ch->role == SPCOM_CLIENT) {
			ch->txn++;
			WRITE_ONCE(ch->timeout, timeout);
		}
		msg.txn = cpu_to_le32(ch->txn);
	}

	deadline = jiffies + msecs_to_jiffies(timeout);
	do {
		ret = rpmsg_trysend(ch->rpdev->ept, &msg, offsetof(struct spcom_msg, data) + len);
		if ((ret != -EBUSY && ret != -EAGAIN) || time_after_eq(jiffies, deadline))
			break;
		mutex_unlock(&ch->lock);
		ret = wait_event_interruptible_timeout(ch->sp->wait,
						       seq != atomic_read(&ch->changes),
						       msecs_to_jiffies(100));
		mutex_lock(&ch->lock);
		if (ret < 0)
			break;
		if (seq != atomic_read(&ch->changes)) {
			ret = -ENOTCONN;
			break;
		}
		ret = -EBUSY;
	} while (time_before(jiffies, deadline));
out:
	if (ret)
		spcom_unmap(ch);
	memzero_explicit(&msg, sizeof(msg));
	return ret;
}

static int spcom_create(struct spcom *sp, const char *name);

static int spcom_control(struct spcom *sp, const struct spcom_user_command *cmd, size_t size)
{
	const struct spcom_user_create_channel_command *create = (const void *)cmd;
	int ret;

	guard(mutex)(&sp->lock);
	if (sp->removed)
		return -ENODEV;
	if (cmd->cmd_id == SPCOM_CMD_CREATE_CHANNEL && size == sizeof(*create))
		return spcom_create(sp, create->ch_name);
	if (cmd->cmd_id != SPCOM_CMD_RESTART_SP || size != sizeof(*cmd))
		return -EINVAL;

	if (sp->booted)
		return READ_ONCE(sp->rproc->state) == RPROC_RUNNING ? 0 : -EIO;
	ret = rproc_boot(sp->rproc);
	if (!ret)
		sp->booted = true;
	return ret;
}

static ssize_t spcom_write(struct file *file, const char __user *buf, size_t size, loff_t *off)
{
	struct spcom_file *ctx = file->private_data;
	struct spcom_channel *ch = ctx->ch;
	struct spcom_user_command *cmd;
	int ret;

	if (size < sizeof(*cmd) || size > sizeof(struct spcom_user_send_modified_command) +
	    SPCOM_MAX_DATA || ch->ssr)
		return -EINVAL;
	cmd = memdup_user(buf, size);
	if (IS_ERR(cmd))
		return PTR_ERR(cmd);

	if (ch->control) {
		ret = spcom_control(ch->sp, cmd, size);
	} else {
		guard(mutex)(&ch->tx_lock);
		guard(mutex)(&ch->lock);
		if (!ch->rpdev)
			ret = -ENOTCONN;
		else if (cmd->cmd_id == SPCOM_CMD_SEND || cmd->cmd_id == SPCOM_CMD_SEND_MODIFIED)
			ret = spcom_send(ch, cmd, size, cmd->cmd_id == SPCOM_CMD_SEND_MODIFIED);
		else if (size == sizeof(*cmd) && (cmd->cmd_id == SPCOM_CMD_LOCK_ION_BUF ||
						  cmd->cmd_id == SPCOM_CMD_UNLOCK_ION_BUF))
			ret = spcom_pin(ch, cmd->arg, cmd->cmd_id == SPCOM_CMD_LOCK_ION_BUF);
		else
			ret = -EINVAL;
	}
	kfree_sensitive(cmd);
	return ret ? ret : (ssize_t)size;
}

static const struct file_operations spcom_fops = {
	.owner = THIS_MODULE,
	.open = spcom_open,
	.release = spcom_release,
	.poll = spcom_poll,
	.read = spcom_read,
	.write = spcom_write,
};

static int spcom_create(struct spcom *sp, const char *name)
{
	struct spcom_channel *ch;
	size_t len = strnlen(name, SPCOM_CHANNEL_NAME_SIZE);
	int i, ret;

	if (!len || len == SPCOM_CHANNEL_NAME_SIZE || !isalnum(name[0]))
		return -EINVAL;
	for (i = 1; i < len; i++)
		if (!isalnum(name[i]) && name[i] != '_' && name[i] != '-' && name[i] != '.')
			return -EINVAL;
	list_for_each_entry(ch, &sp->channels, list)
		if (!strcmp(name, ch->misc.name))
			return -EBUSY;
	if (sp->count >= SPCOM_MAX_CHANNELS + 1)
		return -ENOSPC;

	ch = kzalloc_obj(*ch);
	if (!ch)
		return -ENOMEM;
	ch->sp = sp;
	ch->control = !strcmp(name, "spcom");
	ch->ssr = !strcmp(name, "sp_ssr");
	mutex_init(&ch->lock);
	mutex_init(&ch->tx_lock);
	spin_lock_init(&ch->rx_lock);
	strscpy(ch->ids[0].name, name);
	ch->misc.name = ch->ids[0].name;
	ch->misc.minor = MISC_DYNAMIC_MINOR;
	ch->misc.parent = sp->dev;
	ch->misc.fops = &spcom_fops;
	if (!ch->control) {
		snprintf(ch->driver_name, sizeof(ch->driver_name), "spcom.%s", name);
		ch->drv.drv.name = ch->driver_name;
		ch->drv.of_parent = sp->edge;
		ch->drv.id_table = ch->ids;
		ch->drv.callback = spcom_rx;
		ch->drv.probe = spcom_connect;
		ch->drv.remove = spcom_disconnect;
		ret = register_rpmsg_driver(&ch->drv);
		if (ret)
			goto free;
	}
	ret = misc_register(&ch->misc);
	if (ret) {
		if (!ch->control)
			unregister_rpmsg_driver(&ch->drv);
		goto free;
	}
	list_add(&ch->list, &sp->channels);
	sp->count++;
	return 0;
free:
	kfree_sensitive(ch);
	return ret;
}

static void spcom_remove(struct platform_device *pdev)
{
	struct spcom *sp = platform_get_drvdata(pdev);
	struct spcom_channel *ch;

	scoped_guard(mutex, &sp->lock)
		WRITE_ONCE(sp->removed, true);
	wake_up_interruptible(&sp->wait);
	list_for_each_entry(ch, &sp->channels, list) {
		misc_deregister(&ch->misc);
		if (!ch->control)
			unregister_rpmsg_driver(&ch->drv);
	}
	if (sp->booted && rproc_shutdown(sp->rproc))
		dev_warn(sp->dev, "failed to release SPSS power reference\n");
	kref_put(&sp->ref, spcom_free);
}

static int spcom_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct spcom *sp;
	const char *name;
	const struct property *prop;
	u32 handle;
	int ret;

	ret = of_property_read_u32(dev->of_node, "qcom,spss", &handle);
	if (ret)
		return ret;
	sp = kzalloc_obj(*sp);
	if (!sp)
		return -ENOMEM;
	sp->rproc = rproc_get_by_phandle(handle);
	if (!sp->rproc) {
		kfree(sp);
		return -EPROBE_DEFER;
	}
	sp->dev = dev;
	kref_init(&sp->ref);
	INIT_LIST_HEAD(&sp->channels);
	mutex_init(&sp->lock);
	init_waitqueue_head(&sp->wait);
	platform_set_drvdata(pdev, sp);
	if (!of_device_is_compatible(sp->rproc->dev.parent->of_node, "qcom,sm8150-spss-pas")) {
		ret = -EINVAL;
		goto fail;
	}
	sp->edge = of_get_child_by_name(sp->rproc->dev.parent->of_node, "glink-edge");
	if (!sp->edge) {
		ret = -ENODEV;
		goto fail;
	}
	of_property_for_each_string(dev->of_node, "qcom,spcom-ch-names", prop, name) {
		ret = spcom_create(sp, name);
		if (ret)
			goto fail;
	}
	ret = spcom_create(sp, "spcom");
	if (!ret)
		return 0;
fail:
	spcom_remove(pdev);
	return ret;
}

static const struct of_device_id spcom_match[] = {
	{ .compatible = "qcom,spcom" },
	{}
};

static struct platform_driver spcom_driver = {
	.probe = spcom_probe,
	.remove = spcom_remove,
	.driver = {
		.name = "spcom",
		.of_match_table = spcom_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(spcom_driver);
