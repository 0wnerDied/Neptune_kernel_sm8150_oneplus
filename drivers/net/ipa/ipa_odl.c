// SPDX-License-Identifier: GPL-2.0-only
/* On-device data packet logging for the OnePlus SM8150 modem. */

#include <linux/cleanup.h>
#include <linux/compat.h>
#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/pm_runtime.h>
#include <linux/poll.h>
#include <linux/skbuff.h>
#include <linux/uaccess.h>
#include <uapi/linux/qcom-ipa-ipacm.h>

#include "ipa.h"
#include "ipa_odl.h"

struct ipa_odl_ep_info {
	u32 cons_pipe_num;
	u32 prod_pipe_num;
	u32 peripheral_iface_id;
	u32 ep_type;
};

#define IPA_ODL_QUERY_EP	_IOWR(IPA_IPACM_IOCTL_MAGIC, 61, struct ipa_odl_ep_info)
#define IPA_ODL_GET_LIMIT	_IOWR(IPA_IPACM_IOCTL_MAGIC, 62, u16)
#define IPA_ODL_MODEM_CONFIG	_IOWR(IPA_IPACM_IOCTL_MAGIC, 63, u8)
#define IPA_ODL_QUEUE_LIMIT	1024

enum ipa_odl_state {
	IPA_ODL_DOWN,
	IPA_ODL_UP,
	IPA_ODL_NOTIFIED,
	IPA_ODL_CONFIGURED,
};

struct ipa_odl_port {
	struct miscdevice misc;
	struct ipa_odl *odl;
	bool open;
};

struct ipa_odl {
	struct kref ref;
	struct mutex lock;	/* Serializes QTI events, modem resets and file operations */
	struct ipa_endpoint *endpoint;
	struct ipa_odl_port control;
	struct ipa_odl_port data;
	wait_queue_head_t wait;
	struct sk_buff_head packets;
	enum ipa_odl_state state;
	bool disconnect;
	bool modem_ready;
};

static void ipa_odl_free(struct kref *ref)
{
	struct ipa_odl *odl = container_of(ref, struct ipa_odl, ref);

	skb_queue_purge(&odl->packets);
	kfree(odl);
}

void ipa_odl_rx(struct ipa *ipa, struct sk_buff *skb)
{
	struct ipa_odl *odl = ipa->odl;
	struct sk_buff_head *queue;
	struct sk_buff *drop = NULL;

	if (!odl || !skb || !skb->len) {
		kfree_skb(skb);
		return;
	}

	queue = &odl->packets;
	scoped_guard(spinlock_bh, &queue->lock) {
		if (READ_ONCE(odl->state) != IPA_ODL_CONFIGURED) {
			kfree_skb(skb);
			return;
		}
		if (queue->qlen >= IPA_ODL_QUEUE_LIMIT)
			drop = __skb_dequeue(queue);
		__skb_queue_tail(queue, skb);
	}
	kfree_skb(drop);
	wake_up_interruptible(&odl->wait);
}

static int ipa_odl_enable(struct ipa_odl *odl)
{
	struct device *dev = odl->endpoint->ipa->dev;
	int ret;

	if (!odl->data.open || !odl->modem_ready)
		return 0;

	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return ret;

	ret = ipa_endpoint_enable_one(odl->endpoint);
	if (ret) {
		pm_runtime_mark_last_busy(dev);
		pm_runtime_put_autosuspend(dev);
		return ret;
	}

	WRITE_ONCE(odl->state, IPA_ODL_UP);
	wake_up_interruptible(&odl->wait);

	return 0;
}

static void ipa_odl_disable(struct ipa_odl *odl)
{
	if (odl->state == IPA_ODL_DOWN)
		return;

	/* Report a disconnect even if the modem returns before QTI reads it. */
	if (odl->state >= IPA_ODL_NOTIFIED)
		WRITE_ONCE(odl->disconnect, true);
	WRITE_ONCE(odl->state, IPA_ODL_DOWN);
	ipa_endpoint_disable_one(odl->endpoint);
	pm_runtime_mark_last_busy(odl->endpoint->ipa->dev);
	pm_runtime_put_autosuspend(odl->endpoint->ipa->dev);
	skb_queue_purge(&odl->packets);
	wake_up_interruptible(&odl->wait);
}

void ipa_odl_modem(struct ipa *ipa, bool ready)
{
	struct ipa_odl *odl = ipa->odl;
	int ret;

	if (!odl)
		return;

	guard(mutex)(&odl->lock);
	if (odl->modem_ready == ready)
		return;

	odl->modem_ready = ready;
	if (!ready) {
		ipa_odl_disable(odl);
		return;
	}

	ret = ipa_odl_enable(odl);
	if (ret)
		dev_warn(ipa->dev, "Unable to restart IPA logging: %pe\n", ERR_PTR(ret));
}

static int ipa_odl_open(struct inode *inode, struct file *file)
{
	struct ipa_odl_port *port = container_of(file->private_data, struct ipa_odl_port, misc);
	struct ipa_odl *odl = port->odl;
	int ret;

	guard(mutex)(&odl->lock);
	if (port->open)
		return -EBUSY;

	port->open = true;
	if (port == &odl->data) {
		ret = ipa_odl_enable(odl);
		if (ret) {
			port->open = false;
			return ret;
		}
	}

	kref_get(&odl->ref);
	file->private_data = port;

	return stream_open(inode, file);
}

static int ipa_odl_release(struct inode *inode, struct file *file)
{
	struct ipa_odl_port *port = file->private_data;
	struct ipa_odl *odl = port->odl;

	scoped_guard(mutex, &odl->lock) {
		port->open = false;
		if (port == &odl->data) {
			ipa_odl_disable(odl);
		} else {
			WRITE_ONCE(odl->disconnect, false);
			if (odl->state >= IPA_ODL_NOTIFIED)
				WRITE_ONCE(odl->state, IPA_ODL_UP);
			skb_queue_purge(&odl->packets);
		}
	}
	kref_put(&odl->ref, ipa_odl_free);

	return 0;
}

static bool ipa_odl_event(struct ipa_odl *odl)
{
	return READ_ONCE(odl->disconnect) || READ_ONCE(odl->state) == IPA_ODL_UP;
}

static __poll_t ipa_odl_poll(struct file *file, poll_table *wait)
{
	struct ipa_odl_port *port = file->private_data;
	struct ipa_odl *odl = port->odl;

	poll_wait(file, &odl->wait, wait);
	if (!READ_ONCE(odl->endpoint))
		return EPOLLHUP | EPOLLERR;
	if (port == &odl->control ? ipa_odl_event(odl) : !skb_queue_empty_lockless(&odl->packets))
		return EPOLLIN | EPOLLRDNORM;

	return 0;
}

static ssize_t ipa_odl_read(struct file *file, char __user *buf, size_t size, loff_t *pos)
{
	struct ipa_odl_port *port = file->private_data;
	struct ipa_odl *odl = port->odl;
	struct sk_buff *skb;
	int ret;

	if (!size)
		return 0;

	if (port == &odl->control && !(file->f_flags & O_NONBLOCK)) {
		ret = wait_event_interruptible(odl->wait, ipa_odl_event(odl) ||
					       !READ_ONCE(odl->endpoint));
		if (ret)
			return ret;
	}

	guard(mutex)(&odl->lock);
	if (!odl->endpoint)
		return -ENODEV;

	if (port == &odl->control) {
		u8 up = !odl->disconnect;

		if (!ipa_odl_event(odl))
			return -EAGAIN;
		if (put_user(up, buf))
			return -EFAULT;
		if (up)
			WRITE_ONCE(odl->state, IPA_ODL_NOTIFIED);
		else
			WRITE_ONCE(odl->disconnect, false);
		return sizeof(up);
	}

	/* The vendor ADPL reader retries an empty queue even for blocking fds. */
	skb = skb_dequeue(&odl->packets);
	if (!skb)
		return -EAGAIN;
	ret = skb->len;
	if (size < skb->len)
		ret = -EMSGSIZE;
	else if (copy_to_user(buf, skb->data, skb->len))
		ret = -EFAULT;
	if (ret < 0) {
		guard(spinlock_bh)(&odl->packets.lock);
		if (odl->packets.qlen < IPA_ODL_QUEUE_LIMIT) {
			__skb_queue_head(&odl->packets, skb);
			return ret;
		}
	}
	consume_skb(skb);

	return ret;
}

static long ipa_odl_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct ipa_odl_port *port = file->private_data;
	struct ipa_odl *odl = port->odl;
	void __user *p = (void __user *)arg;
	u8 status;

	guard(mutex)(&odl->lock);
	if (!odl->endpoint || odl->state < IPA_ODL_NOTIFIED)
		return -ENODEV;

	if (port == &odl->data) {
		u16 limit;

		if (cmd != IPA_ODL_GET_LIMIT)
			return -ENOTTY;
		if (odl->state != IPA_ODL_CONFIGURED)
			return -ENODEV;
		limit = ipa_endpoint_aggr_size_kb(&odl->endpoint->config.rx) * SZ_1K;
		return put_user(limit, (u16 __user *)p);
	}

	switch (cmd) {
	case IPA_ODL_QUERY_EP: {
		const struct ipa_odl_ep_info ep = {
			.cons_pipe_num = U32_MAX,
			.prod_pipe_num = odl->endpoint->endpoint_id,
			.peripheral_iface_id = 3,
			.ep_type = 2,	/* HSUSB in the modem DPM protocol */
		};

		return copy_to_user(p, &ep, sizeof(ep)) ? -EFAULT : 0;
	}
	case IPA_ODL_MODEM_CONFIG:
		if (get_user(status, (u8 __user *)p))
			return -EFAULT;
		WRITE_ONCE(odl->state, status == 1 ? IPA_ODL_CONFIGURED : IPA_ODL_NOTIFIED);
		if (status != 1)
			skb_queue_purge(&odl->packets);
		return 0;
	default:
		return -ENOTTY;
	}
}

static const struct file_operations ipa_odl_fops = {
	.owner = THIS_MODULE,
	.open = ipa_odl_open,
	.release = ipa_odl_release,
	.read = ipa_odl_read,
	.poll = ipa_odl_poll,
	.unlocked_ioctl = ipa_odl_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static int ipa_odl_register(struct ipa_odl *odl, struct ipa_odl_port *port, const char *name)
{
	port->odl = odl;
	port->misc.minor = MISC_DYNAMIC_MINOR;
	port->misc.name = name;
	port->misc.fops = &ipa_odl_fops;
	port->misc.parent = odl->endpoint->ipa->dev;
	port->misc.mode = 0660;

	return misc_register(&port->misc);
}

static void ipa_odl_detach(struct ipa_odl *odl)
{
	scoped_guard(mutex, &odl->lock) {
		ipa_odl_disable(odl);
		WRITE_ONCE(odl->endpoint, NULL);
	}
	wake_up_interruptible(&odl->wait);
	kref_put(&odl->ref, ipa_odl_free);
}

void ipa_odl_init(struct ipa *ipa)
{
	struct ipa_endpoint *endpoint = ipa->name_map[IPA_ENDPOINT_AP_ODL_RX];
	struct ipa_odl *odl;
	int ret;

	if (!endpoint)
		return;

	odl = kzalloc_obj(*odl);
	if (!odl) {
		dev_warn(ipa->dev, "Unable to allocate IPA logging context\n");
		return;
	}

	kref_init(&odl->ref);
	mutex_init(&odl->lock);
	skb_queue_head_init(&odl->packets);
	init_waitqueue_head(&odl->wait);
	odl->endpoint = endpoint;

	ret = ipa_odl_register(odl, &odl->control, "ipa_odl_ctl");
	if (ret)
		goto err;
	ret = ipa_odl_register(odl, &odl->data, "ipa_adpl");
	if (ret) {
		misc_deregister(&odl->control.misc);
		goto err;
	}
	ipa->odl = odl;
	return;

err:
	dev_warn(ipa->dev, "Unable to register IPA logging: %pe\n", ERR_PTR(ret));
	ipa_odl_detach(odl);
}

void ipa_odl_exit(struct ipa *ipa)
{
	struct ipa_odl *odl = ipa->odl;

	if (!odl)
		return;

	misc_deregister(&odl->data.misc);
	misc_deregister(&odl->control.misc);
	ipa_odl_detach(odl);
	ipa->odl = NULL;
}
