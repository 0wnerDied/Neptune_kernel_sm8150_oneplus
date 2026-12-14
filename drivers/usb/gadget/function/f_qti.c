// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2011-2020, The Linux Foundation. All rights reserved. */
/* Android USB RMNET and DPL over AP GSI channels. */

#include <linux/cleanup.h>
#include <linux/compat.h>
#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/oneplus/guacamole.h>
#include <linux/poll.h>
#include <linux/skbuff.h>
#include <linux/soc/qcom/ipa-usb.h>
#include <linux/usb/cdc.h>
#include <linux/usb/composite.h>

#include "u_qti.h"

#if IS_REACHABLE(CONFIG_QCOM_IPA)

struct qti_ep_info {
	u32 type;
	u32 interface;
	u32 consumer;
	u32 producer;
};

struct qti_buffers {
	u32 out_len;
	u32 out_total;
	u32 in_len;
	u32 in_total;
};

#define QTI_GET_LINE_STATE	_IOR('r', 2, int)
#define QTI_EP_LOOKUP		_IOR('r', 3, struct qti_ep_info)
#define QTI_MODEM_OFFLINE	_IO('r', 4)
#define QTI_MODEM_ONLINE	_IO('r', 5)
#define QTI_DATA_BUF_INFO	_IOR('r', 6, struct qti_buffers)

#define QTI_RMNET_IN		50
#define QTI_RMNET_OUT		14
#define QTI_DPL_IN		15
#define QTI_CTRL_DEPTH		64
#define QTI_CLASS_OUT		((USB_TYPE_CLASS | USB_RECIP_INTERFACE) << 8)
#define QTI_CLASS_IN		(QTI_CLASS_OUT | (USB_DIR_IN << 8))

struct qti_request {
	struct f_qti *qti;
	struct usb_request *req;
	struct sk_buff *skb;
	unsigned int epoch;
	bool queued;
};

struct f_qti {
	struct kref ref;
	struct miscdevice misc;
	struct usb_function function;
	struct ipa_usb_port port;
	struct usb_ep *in;
	struct usb_ep *out;
	struct usb_ep *notify;
	struct qti_request tx[QTI_RMNET_IN];
	struct qti_request rx[QTI_RMNET_OUT];
	struct qti_request notice;
	struct delayed_work work;
	wait_queue_head_t wait;

	/* DWC3 can complete a request synchronously from usb_ep_queue(). */
	spinlock_t complete_lock;
	unsigned int pending;

	/* Protect the control queues, link state and USB submissions. */
	spinlock_t lock;
	struct sk_buff_head commands;
	struct sk_buff_head replies;
	struct qti_ep_info ep;
	unsigned int epoch;
	unsigned int command_epoch;
	unsigned int out_next;
	unsigned int notices;
	bool linked;
	bool removed;
	bool opened;
	bool enabled;
	bool suspended;
	bool reconnect;
	bool active;
	bool dtr;
	bool event;
	bool offline;
	bool notify_offline;
	bool negotiated;
};

static struct f_qti *func_to_qti(struct usb_function *f)
{
	return container_of(f, struct f_qti, function);
}

static unsigned int qti_in_count(struct f_qti *qti)
{
	return qti->port.dpl ? QTI_DPL_IN : QTI_RMNET_IN;
}

static unsigned int qti_in_size(struct f_qti *qti)
{
	return qti->port.dpl ? IPA_USB_DPL_SIZE : IPA_USB_RMNET_SIZE;
}

static bool qti_line(struct f_qti *qti)
{
	return qti->enabled && qti->active && (qti->port.dpl || qti->dtr);
}

static void qti_reset(struct f_qti *qti)
{
	lockdep_assert_held(&qti->lock);
	qti->epoch++;
	qti->negotiated = false;
	qti->notices = 0;
	qti->notify_offline = false;
	__skb_queue_purge(&qti->commands);
	__skb_queue_purge(&qti->replies);
	if (qti->enabled)
		mod_delayed_work(system_wq, &qti->work, 0);
}

static void qti_signal(struct f_qti *qti)
{
	lockdep_assert_held(&qti->lock);
	if (qti->opened) {
		qti->event = true;
		wake_up_interruptible(&qti->wait);
	}
}

static void qti_free(struct kref *ref)
{
	struct f_qti *qti = container_of(ref, struct f_qti, ref);

	kfree(qti);
}

static int qti_open(struct inode *inode, struct file *file)
{
	struct f_qti *qti = container_of(file->private_data, struct f_qti, misc);

	guard(spinlock_irqsave)(&qti->lock);
	if (qti->opened)
		return -EBUSY;
	kref_get(&qti->ref);
	qti->opened = true;
	qti->offline = false;
	qti->event = qti_line(qti);
	file->private_data = qti;

	return stream_open(inode, file);
}

static int qti_release(struct inode *inode, struct file *file)
{
	struct f_qti *qti = file->private_data;

	scoped_guard(spinlock_irqsave, &qti->lock) {
		qti->opened = false;
		qti_reset(qti);
	}
	kref_put(&qti->ref, qti_free);

	return 0;
}

static bool qti_readable(struct f_qti *qti)
{
	return qti->removed || qti->event || !skb_queue_empty(&qti->commands);
}

static __poll_t qti_poll(struct file *file, poll_table *wait)
{
	struct f_qti *qti = file->private_data;

	poll_wait(file, &qti->wait, wait);
	guard(spinlock_irqsave)(&qti->lock);
	if (qti->removed)
		return EPOLLHUP | EPOLLERR;

	return qti_readable(qti) ? EPOLLIN | EPOLLRDNORM : 0;
}

static ssize_t qti_read(struct file *file, char __user *buf, size_t count, loff_t *pos)
{
	struct f_qti *qti = file->private_data;
	struct sk_buff *skb;
	int ret;

	if (!count)
		return 0;

	scoped_guard(spinlock_irq, &qti->lock) {
		if ((file->f_flags & O_NONBLOCK) && !qti_readable(qti))
			return -EAGAIN;

		ret = wait_event_interruptible_lock_irq(qti->wait, qti_readable(qti), qti->lock);
		if (ret)
			return ret;
		if (qti->removed)
			return -ENODEV;
		/* A zero-length read tells QTI to fetch the current line state. */
		if (qti->event) {
			qti->event = false;
			return 0;
		}
		if (skb_peek(&qti->commands)->len > count)
			return -EMSGSIZE;

		skb = __skb_dequeue(&qti->commands);
	}
	ret = copy_to_user(buf, skb->data, skb->len) ? -EFAULT : skb->len;
	consume_skb(skb);

	return ret;
}

static ssize_t qti_write(struct file *file, const char __user *buf, size_t count, loff_t *pos)
{
	struct f_qti *qti = file->private_data;
	struct sk_buff *skb;
	unsigned int epoch;
	int ret;

	if (!count || count > USB_COMP_EP0_BUFSIZ || qti->port.dpl)
		return -EINVAL;

	scoped_guard(spinlock_irqsave, &qti->lock) {
		if (qti->removed || !qti_line(qti) || qti->offline)
			return -ENOTCONN;
		epoch = qti->epoch;
	}
	skb = alloc_skb(count, GFP_KERNEL);
	if (!skb)
		return -ENOMEM;
	ret = -EFAULT;
	if (copy_from_user(skb_put(skb, count), buf, count))
		goto drop;

	scoped_guard(spinlock_irqsave, &qti->lock) {
		ret = -ECONNRESET;
		if (qti->epoch != epoch)
			goto drop;
		ret = -EAGAIN;
		if (qti->replies.qlen >= QTI_CTRL_DEPTH)
			goto drop;
		__skb_queue_tail(&qti->replies, skb);
		qti->notices++;
		mod_delayed_work(system_wq, &qti->work, 0);
	}
	return count;
drop:
	kfree_skb(skb);
	return ret;
}

static long qti_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct f_qti *qti = file->private_data;
	struct qti_buffers buffers = {};
	void __user *p = (void __user *)arg;
	struct qti_ep_info ep;
	unsigned int epoch;
	int line;

	scoped_guard(spinlock_irqsave, &qti->lock) {
		if (qti->removed)
			return -ENODEV;
		switch (cmd) {
		case QTI_GET_LINE_STATE:
			line = qti_line(qti);
			break;
		case QTI_EP_LOOKUP:
			if (!qti_line(qti) || qti->offline)
				return -EAGAIN;
			ep = qti->ep;
			epoch = qti->epoch;
			break;
		case QTI_MODEM_OFFLINE:
		case QTI_MODEM_ONLINE: {
			bool offline = cmd == QTI_MODEM_OFFLINE;

			if (qti->port.dpl || qti->offline == offline)
				return 0;
			qti->offline = offline;
			if (offline) {
				qti_reset(qti);
				if (qti->enabled) {
					qti->notify_offline = true;
					mod_delayed_work(system_wq, &qti->work, 0);
				}
			} else if (qti_line(qti)) {
				qti_signal(qti);
			}
			return 0;
		}
		case QTI_DATA_BUF_INFO:
			if (qti->enabled) {
				buffers.in_len = qti_in_size(qti);
				buffers.in_total = buffers.in_len * qti_in_count(qti);
				if (!qti->port.dpl) {
					buffers.out_len = IPA_USB_RMNET_SIZE;
					buffers.out_total = buffers.out_len * QTI_RMNET_OUT;
				}
			}
			break;
		default:
			return -ENOTTY;
		}
	}

	if (cmd == QTI_GET_LINE_STATE)
		return put_user(line, (int __user *)p);
	if (cmd == QTI_DATA_BUF_INFO)
		return copy_to_user(p, &buffers, sizeof(buffers)) ? -EFAULT : 0;

	if (copy_to_user(p, &ep, sizeof(ep)))
		return -EFAULT;

	guard(spinlock_irqsave)(&qti->lock);
	if (qti->epoch != epoch)
		return -EAGAIN;
	qti->negotiated = true;
	mod_delayed_work(system_wq, &qti->work, 0);

	return 0;
}

static const struct file_operations qti_fops = {
	.owner = THIS_MODULE,
	.open = qti_open,
	.release = qti_release,
	.poll = qti_poll,
	.read = qti_read,
	.write = qti_write,
	.unlocked_ioctl = qti_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static void qti_command_complete(struct usb_ep *ep, struct usb_request *req)
{
	struct f_qti *qti = req->context;
	struct sk_buff *skb;

	scoped_guard(spinlock_irqsave, &qti->lock) {
		if (req->status || !req->actual || req->actual != req->length ||
		    !qti->opened || qti->command_epoch != qti->epoch)
			break;
		skb = alloc_skb(req->actual, GFP_ATOMIC);
		if (!skb)
			break;
		skb_put_data(skb, req->buf, req->actual);
		__skb_queue_tail(&qti->commands, skb);
		wake_up_interruptible(&qti->wait);
	}
	kref_put(&qti->ref, qti_free);
}

static int qti_setup(struct usb_function *f, const struct usb_ctrlrequest *ctrl)
{
	struct usb_composite_dev *cdev = f->config->cdev;
	struct usb_request *req = cdev->req;
	struct f_qti *qti = func_to_qti(f);
	u16 length = le16_to_cpu(ctrl->wLength);
	u16 value = le16_to_cpu(ctrl->wValue);
	struct sk_buff *skb;
	bool command = false;
	int ret;

	if (qti->port.dpl || le16_to_cpu(ctrl->wIndex) != qti->ep.interface ||
	    length > USB_COMP_EP0_BUFSIZ)
		return -EOPNOTSUPP;

	scoped_guard(spinlock_irqsave, &qti->lock) {
		if (!qti->enabled)
			return -ENODEV;

		switch (ctrl->bRequestType << 8 | ctrl->bRequest) {
		case QTI_CLASS_OUT | USB_CDC_REQ_SET_CONTROL_LINE_STATE:
			if (length)
				return -EOPNOTSUPP;
			if (qti->dtr != !!(value & USB_CDC_CTRL_DTR)) {
				qti->dtr = !!(value & USB_CDC_CTRL_DTR);
				if (!qti->dtr)
					qti_reset(qti);
				if (qti->active)
					qti_signal(qti);
			}
			break;
		case QTI_CLASS_OUT | USB_CDC_SEND_ENCAPSULATED_COMMAND:
			if (value || !length || !qti->opened || qti->offline ||
			    !qti_line(qti) || qti->commands.qlen >= QTI_CTRL_DEPTH)
				return -EOPNOTSUPP;
			kref_get(&qti->ref);
			command = true;
			qti->command_epoch = qti->epoch;
			req->context = qti;
			req->complete = qti_command_complete;
			break;
		case QTI_CLASS_IN | USB_CDC_GET_ENCAPSULATED_RESPONSE:
			if (value || !length)
				return -EOPNOTSUPP;
			skb = __skb_dequeue(&qti->replies);
			if (!skb)
				return -EOPNOTSUPP;
			length = min_t(unsigned int, length, skb->len);
			memcpy(req->buf, skb->data, length);
			consume_skb(skb);
			break;
		default:
			return -EOPNOTSUPP;
		}
	}

	req->zero = length < le16_to_cpu(ctrl->wLength);
	req->length = length;
	ret = usb_ep_queue(cdev->gadget->ep0, req, GFP_ATOMIC);
	if (ret && command)
		kref_put(&qti->ref, qti_free);

	return ret;
}

static bool qti_busy(struct qti_request *slot)
{
	/* Read completion status and DMA data only after qti_complete(). */
	return smp_load_acquire(&slot->queued);
}

static void qti_complete(struct usb_ep *ep, struct usb_request *req)
{
	struct qti_request *slot = req->context;
	struct f_qti *qti = slot->qti;

	guard(spinlock_irqsave)(&qti->complete_lock);
	/* Publish DWC3 writes before the request can be reused. */
	smp_store_release(&slot->queued, false);
	mod_delayed_work(system_wq, &qti->work, 0);
	if (!--qti->pending)
		wake_up_all(&qti->wait);
}

static int qti_queue(struct qti_request *slot)
{
	struct f_qti *qti = slot->qti;
	int ret;

	lockdep_assert_held(&qti->lock);
	slot->epoch = qti->epoch;
	slot->queued = true;
	scoped_guard(spinlock, &qti->complete_lock)
		qti->pending++;

	ret = usb_ep_queue(slot->req->ep, slot->req, GFP_ATOMIC);
	if (ret) {
		guard(spinlock)(&qti->complete_lock);
		slot->queued = false;
		if (!--qti->pending)
			wake_up_all(&qti->wait);
	}

	return ret;
}

static void qti_notify(struct f_qti *qti)
{
	struct qti_request *slot = &qti->notice;
	struct usb_cdc_notification *event;

	if (!qti->notify || !qti->enabled || qti->suspended ||
	    (!qti->notices && !qti->notify_offline) || qti_busy(slot))
		return;

	event = slot->req->buf;
	event->bmRequestType = USB_DIR_IN | USB_TYPE_CLASS | USB_RECIP_INTERFACE;
	event->bNotificationType = qti->notify_offline ?
		USB_CDC_NOTIFY_NETWORK_CONNECTION : USB_CDC_NOTIFY_RESPONSE_AVAILABLE;
	event->wIndex = cpu_to_le16(qti->ep.interface);
	if (qti_queue(slot))
		queue_delayed_work(system_wq, &qti->work, 1);
	else if (qti->notify_offline)
		qti->notify_offline = false;
	else
		qti->notices--;
}

static void qti_state(struct ipa_usb_port *port, bool up, u32 tx, u32 rx)
{
	struct f_qti *qti = container_of(port, struct f_qti, port);

	guard(spinlock_irqsave)(&qti->lock);
	if (up && (!qti->enabled || qti->reconnect))
		return;

	qti->active = up;
	qti->ep.consumer = tx;
	qti->ep.producer = rx;
	if (!up)
		qti_reset(qti);
	if (qti->enabled) {
		if (!up || qti_line(qti))
			qti_signal(qti);
		if (!up)
			mod_delayed_work(system_wq, &qti->work, 0);
	}
}

static bool qti_ready(struct f_qti *qti)
{
	return qti->negotiated && qti_line(qti) && !qti->offline && !qti->suspended;
}

/* The IPA RX page stays with the USB request until DWC3 returns it. */
static void qti_receive(struct ipa_usb_port *port, struct sk_buff *skb)
{
	struct f_qti *qti = container_of(port, struct f_qti, port);
	unsigned int i;

	guard(spinlock_irqsave)(&qti->lock);
	if (!qti_ready(qti) || !skb->len || skb->len > qti_in_size(qti))
		goto drop;

	for (i = 0; i < qti_in_count(qti); i++) {
		struct qti_request *slot = &qti->tx[i];

		if (qti_busy(slot))
			continue;
		dev_kfree_skb_any(slot->skb);
		slot->skb = skb;
		slot->req->buf = skb->data;
		slot->req->length = skb->len;
		slot->req->zero = 1;
		if (!qti_queue(slot))
			return;
		slot->skb = NULL;
		break;
	}
drop:
	dev_kfree_skb_any(skb);
}

static void qti_cancel_stale(struct qti_request *slot)
{
	if (qti_busy(slot) && slot->epoch != slot->qti->epoch)
		usb_ep_dequeue(slot->req->ep, slot->req);
}

static bool qti_out(struct qti_request *slot)
{
	struct usb_request *req = slot->req;
	struct f_qti *qti = slot->qti;
	unsigned int epoch;
	bool ready;
	int ret;

	if (qti_busy(slot))
		return false;

	scoped_guard(spinlock_irqsave, &qti->lock) {
		ready = qti_ready(qti);
		epoch = qti->epoch;
	}

	if (!ready)
		return false;

	if (slot->skb) {
		if (slot->epoch == epoch && !req->status &&
		    req->actual && req->actual <= req->length) {
			if (!slot->skb->len)
				skb_put(slot->skb, req->actual);
			ret = ipa_usb_transmit(&qti->port, slot->skb);
			if (ret == -EBUSY)
				goto retry;
			if (!ret)
				slot->skb = NULL;
		}
		kfree_skb(slot->skb);
		slot->skb = NULL;
	}

	slot->skb = alloc_skb(IPA_USB_RMNET_SIZE, GFP_KERNEL);
	if (!slot->skb)
		goto retry;

	scoped_guard(spinlock_irqsave, &qti->lock) {
		if (qti_ready(qti) && epoch == qti->epoch) {
			req->length = IPA_USB_RMNET_SIZE;
			req->buf = slot->skb->data;
			if (!qti_queue(slot))
				return true;
		}
	}
	kfree_skb(slot->skb);
	slot->skb = NULL;
retry:
	queue_delayed_work(system_wq, &qti->work, 1);
	return false;
}

static void qti_work(struct work_struct *work)
{
	struct f_qti *qti = container_of(to_delayed_work(work), struct f_qti, work);
	bool disconnect, connect;
	unsigned int i;

	scoped_guard(spinlock_irqsave, &qti->lock) {
		disconnect = qti->reconnect;
		qti->reconnect = false;
		connect = qti->enabled && !qti->active;
	}
	if (disconnect)
		ipa_usb_disconnect(&qti->port);
	if (connect && ipa_usb_connect(&qti->port))
		queue_delayed_work(system_wq, &qti->work, HZ);

	scoped_guard(spinlock_irqsave, &qti->lock) {
		if (qti->enabled && !qti->port.dpl) {
			qti_cancel_stale(&qti->notice);
			for (i = 0; i < QTI_RMNET_OUT; i++)
				qti_cancel_stale(&qti->rx[i]);
		}
		qti_notify(qti);
		for (i = 0; i < qti_in_count(qti); i++) {
			struct qti_request *slot = &qti->tx[i];

			if (qti->enabled)
				qti_cancel_stale(slot);
			if (!qti_busy(slot)) {
				dev_kfree_skb_any(slot->skb);
				slot->skb = NULL;
			}
		}
	}
	/* Keep USB completion order when the ring wraps or GSI is full. */
	if (!qti->port.dpl) {
		for (i = 0; i < QTI_RMNET_OUT; i++) {
			if (!qti_out(&qti->rx[qti->out_next]))
				break;
			qti->out_next = (qti->out_next + 1) % QTI_RMNET_OUT;
		}
	}
}

static void qti_disable(struct usb_function *f)
{
	struct f_qti *qti = func_to_qti(f);

	scoped_guard(spinlock_irqsave, &qti->lock) {
		if (!qti->enabled)
			return;
		qti->enabled = false;
		qti->active = false;
		qti->dtr = false;
		qti->suspended = false;
		qti->reconnect = true;
		qti_reset(qti);
		qti_signal(qti);
	}
	if (qti->notify)
		usb_ep_disable(qti->notify);
	if (qti->out)
		usb_ep_disable(qti->out);
	usb_ep_disable(qti->in);
	mod_delayed_work(system_wq, &qti->work, 0);
}

static int qti_set_alt(struct usb_function *f, unsigned int intf, unsigned int alt)
{
	struct f_qti *qti = func_to_qti(f);
	struct usb_ep *eps[] = { qti->in, qti->out, qti->notify };
	int i, ret;

	if (intf != qti->ep.interface || alt)
		return -EINVAL;

	qti_disable(f);
	for (i = 0; i < ARRAY_SIZE(eps) && eps[i]; i++) {
		ret = config_ep_by_speed(f->config->cdev->gadget, f, eps[i]);
		if (ret)
			goto disable;
		ret = usb_ep_enable(eps[i]);
		if (ret)
			goto disable;
	}
	scoped_guard(spinlock_irqsave, &qti->lock)
		qti->enabled = true;
	mod_delayed_work(system_wq, &qti->work, 0);

	return 0;

disable:
	while (i--)
		usb_ep_disable(eps[i]);
	return ret;
}

static void qti_suspend(struct usb_function *f)
{
	struct f_qti *qti = func_to_qti(f);

	guard(spinlock_irqsave)(&qti->lock);
	qti->suspended = true;
}

static void qti_resume(struct usb_function *f)
{
	struct f_qti *qti = func_to_qti(f);

	guard(spinlock_irqsave)(&qti->lock);
	qti->suspended = false;
	if (qti->enabled)
		mod_delayed_work(system_wq, &qti->work, 0);
}

static int qti_alloc_req(struct f_qti *qti, struct qti_request *slot, struct usb_ep *ep)
{
	struct usb_request *req = usb_ep_alloc_request(ep, GFP_KERNEL);

	if (!req)
		return -ENOMEM;

	slot->qti = qti;
	slot->req = req;
	req->context = slot;
	req->complete = qti_complete;
	if (ep == qti->notify) {
		req->length = sizeof(struct usb_cdc_notification);
		req->buf = kzalloc(req->length, GFP_KERNEL);
		if (!req->buf)
			return -ENOMEM;
	}

	return 0;
}

static void qti_free_req(struct qti_request *slot)
{
	if (!slot->req)
		return;
	if (slot == &slot->qti->notice)
		kfree(slot->req->buf);
	usb_ep_free_request(slot->req->ep, slot->req);
	kfree_skb(slot->skb);
	*slot = (struct qti_request){};
}

static void qti_free_requests(struct f_qti *qti)
{
	unsigned int i;

	qti_free_req(&qti->notice);
	for (i = 0; i < QTI_RMNET_OUT; i++)
		qti_free_req(&qti->rx[i]);
	for (i = 0; i < qti_in_count(qti); i++)
		qti_free_req(&qti->tx[i]);
}

struct qti_descriptors {
	struct usb_endpoint_descriptor in;
	struct usb_endpoint_descriptor out;
	struct usb_endpoint_descriptor notify;
	struct usb_descriptor_header *list[8];
};

static int qti_descriptors(struct f_qti *qti, struct usb_gadget *gadget, u8 string)
{
	struct usb_interface_descriptor intf = {
		.bLength = USB_DT_INTERFACE_SIZE,
		.bDescriptorType = USB_DT_INTERFACE,
		.bInterfaceNumber = qti->ep.interface,
		.bNumEndpoints = qti->port.dpl ? 1 : 3,
		.bInterfaceClass = USB_CLASS_VENDOR_SPEC,
		.bInterfaceSubClass = USB_SUBCLASS_VENDOR_SPEC,
		.bInterfaceProtocol = qti->port.dpl ? 0x80 : 0x50,
		.iInterface = string,
	};
	struct usb_ss_ep_comp_descriptor in_comp = {
		.bLength = USB_DT_SS_EP_COMP_SIZE,
		.bDescriptorType = USB_DT_SS_ENDPOINT_COMP,
		.bMaxBurst = qti->port.dpl ? 1 : 6,
	};
	struct usb_ss_ep_comp_descriptor out_comp = {
		.bLength = USB_DT_SS_EP_COMP_SIZE,
		.bDescriptorType = USB_DT_SS_ENDPOINT_COMP,
		.bMaxBurst = 2,
	};
	struct usb_ss_ep_comp_descriptor notify_comp = {
		.bLength = USB_DT_SS_EP_COMP_SIZE,
		.bDescriptorType = USB_DT_SS_ENDPOINT_COMP,
		.wBytesPerInterval = cpu_to_le16(sizeof(struct usb_cdc_notification)),
	};
	struct qti_descriptors desc[3] = {};
	static const u16 sizes[] = { 64, 512, 1024 };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(desc); i++) {
		struct qti_descriptors *d = &desc[i];
		unsigned int n = 0;

		d->in.bLength = USB_DT_ENDPOINT_SIZE;
		d->in.bDescriptorType = USB_DT_ENDPOINT;
		d->in.bEndpointAddress = USB_DIR_IN;
		d->in.bmAttributes = USB_ENDPOINT_XFER_BULK;
		d->in.wMaxPacketSize = cpu_to_le16(sizes[i]);
		d->out = d->in;
		d->out.bEndpointAddress = USB_DIR_OUT;
		d->notify = d->in;
		d->notify.bmAttributes = USB_ENDPOINT_XFER_INT;
		d->notify.wMaxPacketSize = notify_comp.wBytesPerInterval;
		d->notify.bInterval = i ? 9 : 32;

		if (!i) {
			qti->in = usb_ep_autoconfig(gadget, &d->in);
			if (!qti->in)
				return -ENODEV;
			if (!qti->port.dpl) {
				qti->out = usb_ep_autoconfig(gadget, &d->out);
				qti->notify = usb_ep_autoconfig(gadget, &d->notify);
				if (!qti->out || !qti->notify)
					return -ENODEV;
			}
		} else {
			d->in.bEndpointAddress = desc[0].in.bEndpointAddress;
			d->out.bEndpointAddress = desc[0].out.bEndpointAddress;
			d->notify.bEndpointAddress = desc[0].notify.bEndpointAddress;
		}

		d->list[n++] = (struct usb_descriptor_header *)&intf;
		if (!qti->port.dpl) {
			d->list[n++] = (struct usb_descriptor_header *)&d->notify;
			if (i == 2)
				d->list[n++] = (struct usb_descriptor_header *)&notify_comp;
		}
		d->list[n++] = (struct usb_descriptor_header *)&d->in;
		if (i == 2)
			d->list[n++] = (struct usb_descriptor_header *)&in_comp;
		if (!qti->port.dpl) {
			d->list[n++] = (struct usb_descriptor_header *)&d->out;
			if (i == 2)
				d->list[n++] = (struct usb_descriptor_header *)&out_comp;
		}
	}

	return usb_assign_descriptors(&qti->function, desc[0].list, desc[1].list,
				      desc[2].list, desc[2].list);
}

static int qti_bind(struct usb_configuration *c, struct usb_function *f)
{
	struct f_qti *qti = func_to_qti(f);
	struct usb_string names[] = { { .s = qti->port.dpl ? "DPL Data" : "RmNet" }, {} };
	struct usb_gadget_strings en = { .language = 0x0409, .strings = names };
	struct usb_gadget_strings *table[] = { &en, NULL };
	struct usb_string *strings;
	unsigned int i;
	int ret;

	strings = usb_gstrings_attach(c->cdev, table, 1);
	if (IS_ERR(strings))
		return PTR_ERR(strings);

	ret = usb_interface_id(c, f);
	if (ret < 0)
		return ret;
	qti->ep.interface = ret;
	ret = qti_descriptors(qti, c->cdev->gadget, strings[0].id);
	if (ret)
		goto fail;

	for (i = 0; i < qti_in_count(qti); i++) {
		ret = qti_alloc_req(qti, &qti->tx[i], qti->in);
		if (ret)
			goto fail;
	}
	if (!qti->port.dpl) {
		ret = qti_alloc_req(qti, &qti->notice, qti->notify);
		if (ret)
			goto fail;
		for (i = 0; i < QTI_RMNET_OUT; i++) {
			ret = qti_alloc_req(qti, &qti->rx[i], qti->out);
			if (ret)
				goto fail;
		}
	}

	return 0;

fail:
	qti_free_requests(qti);
	usb_free_all_descriptors(f);
	if (qti->in)
		usb_ep_autoconfig_release(qti->in);
	if (qti->out)
		usb_ep_autoconfig_release(qti->out);
	if (qti->notify)
		usb_ep_autoconfig_release(qti->notify);
	return ret;
}

static void qti_unbind(struct usb_configuration *c, struct usb_function *f)
{
	struct f_qti *qti = func_to_qti(f);

	qti_disable(f);
	spin_lock_irq(&qti->complete_lock);
	wait_event_lock_irq(qti->wait, !qti->pending, qti->complete_lock);
	spin_unlock_irq(&qti->complete_lock);
	cancel_delayed_work_sync(&qti->work);
	ipa_usb_disconnect(&qti->port);
	qti_free_requests(qti);
	usb_free_all_descriptors(f);
}

static void qti_free_func(struct usb_function *f)
{
	func_to_qti(f)->linked = false;
}

struct usb_function *qti_alloc(struct f_qti *qti)
{
	if (qti->linked)
		return ERR_PTR(-EBUSY);

	qti->linked = true;
	qti->function = (struct usb_function) {
		.name = qti->port.dpl ? "dpl" : "rmnet",
		.bind = qti_bind,
		.unbind = qti_unbind,
		.free_func = qti_free_func,
		.set_alt = qti_set_alt,
		.setup = qti_setup,
		.disable = qti_disable,
		.suspend = qti_suspend,
		.resume = qti_resume,
	};

	return &qti->function;
}

int qti_register(struct f_qti **result, const char *name)
{
	struct f_qti *qti;
	bool dpl = !strcmp(name, "dpl");
	int ret;

	if (!oneplus_sm8150_machine() || (!dpl && strcmp(name, "rmnet")))
		return -EINVAL;

	qti = kzalloc_obj(*qti);
	if (!qti)
		return -ENOMEM;

	kref_init(&qti->ref);
	spin_lock_init(&qti->lock);
	spin_lock_init(&qti->complete_lock);
	init_waitqueue_head(&qti->wait);
	INIT_DELAYED_WORK(&qti->work, qti_work);
	__skb_queue_head_init(&qti->commands);
	__skb_queue_head_init(&qti->replies);
	qti->port.dpl = dpl;
	qti->port.state = qti_state;
	qti->port.receive = qti_receive;
	qti->ep.type = 2;	/* DPM HSUSB */
	qti->misc.minor = MISC_DYNAMIC_MINOR;
	qti->misc.name = dpl ? "dpl_ctrl" : "rmnet_ctrl";
	qti->misc.fops = &qti_fops;
	qti->misc.mode = 0660;
	ret = misc_register(&qti->misc);
	if (ret) {
		kfree(qti);
		return ret;
	}
	*result = qti;

	return 0;
}

void qti_unregister(struct f_qti *qti)
{
	if (!qti)
		return;

	misc_deregister(&qti->misc);
	scoped_guard(spinlock_irqsave, &qti->lock) {
		qti->removed = true;
		qti_reset(qti);
	}
	wake_up_all(&qti->wait);
	kref_put(&qti->ref, qti_free);
}
#endif
