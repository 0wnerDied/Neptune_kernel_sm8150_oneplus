// SPDX-License-Identifier: GPL-2.0
/*
 * Android MTP and PTP gadget functions
 *
 * Copyright (C) 2010 Google, Inc.
 * Author: Mike Lockwood <lockwood@android.com>
 * Configfs PTP support: Badhri Jagan Sridharan <badhri@android.com>
 */

#include <linux/compat.h>
#include <linux/completion.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/kref.h>
#include <linux/list.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/usb/composite.h>
#include <linux/wait.h>
#include <uapi/linux/usb/f_mtp.h>

#include "configfs.h"

#define MTP_BUFFER_SIZE SZ_128K
#define MTP_BULK_REQS 2
#define MTP_EVENT_SIZE 28
#define INTERFACE_STRING_INDEX 0
#define MTP_REQ_CANCEL 0x64
#define MTP_REQ_GET_DEVICE_STATUS 0x67
#define MTP_RESPONSE_OK 0x2001
#define MTP_RESPONSE_DEVICE_BUSY 0x2019

struct mtp_request {
	struct usb_ep *ep;
	struct usb_request *req;
	struct mtp_function *mtp;
	struct completion done;
};

struct mtp_instance {
	struct usb_function_instance func_inst;
	struct config_group *os_group;
	struct usb_os_desc os_desc;
	struct mutex os_lock; /* Protects configfs OS descriptor attributes. */
	char compat_id[16];
	bool ptp;
};

struct mtp_function {
	struct usb_function func;
	struct kref ref;
	struct list_head bulk_node;
	/* Serializes bulk I/O and request teardown. */
	struct mutex bulk_lock;
	/* Serializes event writers and interrupt request teardown. */
	struct mutex event_lock;
	wait_queue_head_t wait;
	struct mtp_request in[MTP_BULK_REQS];
	struct mtp_request out[MTP_BULK_REQS];
	struct mtp_request event;
	unsigned int generation;
	unsigned int interface;
	bool online;
	bool bulk_busy;
	bool cancelled;
	bool event_pending;
};

struct mtp_data_header {
	__le32 length;
	__le16 type;
	__le16 command;
	__le32 transaction;
};

struct mtp_transfer {
	struct mtp_function *mtp;
	unsigned int generation;
	unsigned int out_maxpacket;
	bool bulk;
};

static DEFINE_MUTEX(mtp_desc_lock);
static DEFINE_SPINLOCK(mtp_state_lock);
static DECLARE_WAIT_QUEUE_HEAD(mtp_link_wait);
static LIST_HEAD(mtp_bulk_list);
static struct mtp_function *mtp_active;
static atomic_t mtp_opened = ATOMIC_INIT(0);

static struct usb_interface_descriptor mtp_interface_desc = {
	.bLength                = USB_DT_INTERFACE_SIZE,
	.bDescriptorType        = USB_DT_INTERFACE,
	.bInterfaceNumber       = 0,
	.bNumEndpoints          = 3,
	.bInterfaceClass        = USB_CLASS_VENDOR_SPEC,
	.bInterfaceSubClass     = USB_SUBCLASS_VENDOR_SPEC,
	.bInterfaceProtocol     = 0,
};

static struct usb_interface_descriptor ptp_interface_desc = {
	.bLength                = USB_DT_INTERFACE_SIZE,
	.bDescriptorType        = USB_DT_INTERFACE,
	.bInterfaceNumber       = 0,
	.bNumEndpoints          = 3,
	.bInterfaceClass        = USB_CLASS_STILL_IMAGE,
	.bInterfaceSubClass     = 1,
	.bInterfaceProtocol     = 1,
};

static struct usb_endpoint_descriptor mtp_ss_in_desc = {
	.bLength                = USB_DT_ENDPOINT_SIZE,
	.bDescriptorType        = USB_DT_ENDPOINT,
	.bEndpointAddress       = USB_DIR_IN,
	.bmAttributes           = USB_ENDPOINT_XFER_BULK,
	.wMaxPacketSize         = cpu_to_le16(1024),
};

static struct usb_ss_ep_comp_descriptor mtp_ss_in_comp_desc = {
	.bLength                = sizeof(mtp_ss_in_comp_desc),
	.bDescriptorType        = USB_DT_SS_ENDPOINT_COMP,
	/* .bMaxBurst           = DYNAMIC, */
};

static struct usb_endpoint_descriptor mtp_ss_out_desc = {
	.bLength                = USB_DT_ENDPOINT_SIZE,
	.bDescriptorType        = USB_DT_ENDPOINT,
	.bEndpointAddress       = USB_DIR_OUT,
	.bmAttributes           = USB_ENDPOINT_XFER_BULK,
	.wMaxPacketSize         = cpu_to_le16(1024),
};

static struct usb_ss_ep_comp_descriptor mtp_ss_out_comp_desc = {
	.bLength                = sizeof(mtp_ss_out_comp_desc),
	.bDescriptorType        = USB_DT_SS_ENDPOINT_COMP,
	/* .bMaxBurst           = DYNAMIC, */
};

static struct usb_endpoint_descriptor mtp_highspeed_in_desc = {
	.bLength                = USB_DT_ENDPOINT_SIZE,
	.bDescriptorType        = USB_DT_ENDPOINT,
	.bEndpointAddress       = USB_DIR_IN,
	.bmAttributes           = USB_ENDPOINT_XFER_BULK,
	.wMaxPacketSize         = cpu_to_le16(512),
};

static struct usb_endpoint_descriptor mtp_highspeed_out_desc = {
	.bLength                = USB_DT_ENDPOINT_SIZE,
	.bDescriptorType        = USB_DT_ENDPOINT,
	.bEndpointAddress       = USB_DIR_OUT,
	.bmAttributes           = USB_ENDPOINT_XFER_BULK,
	.wMaxPacketSize         = cpu_to_le16(512),
};

static struct usb_endpoint_descriptor mtp_fullspeed_in_desc = {
	.bLength                = USB_DT_ENDPOINT_SIZE,
	.bDescriptorType        = USB_DT_ENDPOINT,
	.bEndpointAddress       = USB_DIR_IN,
	.bmAttributes           = USB_ENDPOINT_XFER_BULK,
};

static struct usb_endpoint_descriptor mtp_fullspeed_out_desc = {
	.bLength                = USB_DT_ENDPOINT_SIZE,
	.bDescriptorType        = USB_DT_ENDPOINT,
	.bEndpointAddress       = USB_DIR_OUT,
	.bmAttributes           = USB_ENDPOINT_XFER_BULK,
};

static struct usb_endpoint_descriptor mtp_intr_desc = {
	.bLength                = USB_DT_ENDPOINT_SIZE,
	.bDescriptorType        = USB_DT_ENDPOINT,
	.bEndpointAddress       = USB_DIR_IN,
	.bmAttributes           = USB_ENDPOINT_XFER_INT,
	.wMaxPacketSize         = cpu_to_le16(MTP_EVENT_SIZE),
	.bInterval              = 6,
};

static struct usb_ss_ep_comp_descriptor mtp_intr_ss_comp_desc = {
	.bLength                = sizeof(mtp_intr_ss_comp_desc),
	.bDescriptorType        = USB_DT_SS_ENDPOINT_COMP,
	.wBytesPerInterval      = cpu_to_le16(MTP_EVENT_SIZE),
};

static struct usb_descriptor_header *fs_mtp_descs[] = {
	(struct usb_descriptor_header *)&mtp_interface_desc,
	(struct usb_descriptor_header *)&mtp_fullspeed_in_desc,
	(struct usb_descriptor_header *)&mtp_fullspeed_out_desc,
	(struct usb_descriptor_header *)&mtp_intr_desc,
	NULL,
};

static struct usb_descriptor_header *hs_mtp_descs[] = {
	(struct usb_descriptor_header *)&mtp_interface_desc,
	(struct usb_descriptor_header *)&mtp_highspeed_in_desc,
	(struct usb_descriptor_header *)&mtp_highspeed_out_desc,
	(struct usb_descriptor_header *)&mtp_intr_desc,
	NULL,
};

static struct usb_descriptor_header *ss_mtp_descs[] = {
	(struct usb_descriptor_header *)&mtp_interface_desc,
	(struct usb_descriptor_header *)&mtp_ss_in_desc,
	(struct usb_descriptor_header *)&mtp_ss_in_comp_desc,
	(struct usb_descriptor_header *)&mtp_ss_out_desc,
	(struct usb_descriptor_header *)&mtp_ss_out_comp_desc,
	(struct usb_descriptor_header *)&mtp_intr_desc,
	(struct usb_descriptor_header *)&mtp_intr_ss_comp_desc,
	NULL,
};

static struct usb_descriptor_header *fs_ptp_descs[] = {
	(struct usb_descriptor_header *)&ptp_interface_desc,
	(struct usb_descriptor_header *)&mtp_fullspeed_in_desc,
	(struct usb_descriptor_header *)&mtp_fullspeed_out_desc,
	(struct usb_descriptor_header *)&mtp_intr_desc,
	NULL,
};

static struct usb_descriptor_header *hs_ptp_descs[] = {
	(struct usb_descriptor_header *)&ptp_interface_desc,
	(struct usb_descriptor_header *)&mtp_highspeed_in_desc,
	(struct usb_descriptor_header *)&mtp_highspeed_out_desc,
	(struct usb_descriptor_header *)&mtp_intr_desc,
	NULL,
};

static struct usb_descriptor_header *ss_ptp_descs[] = {
	(struct usb_descriptor_header *)&ptp_interface_desc,
	(struct usb_descriptor_header *)&mtp_ss_in_desc,
	(struct usb_descriptor_header *)&mtp_ss_in_comp_desc,
	(struct usb_descriptor_header *)&mtp_ss_out_desc,
	(struct usb_descriptor_header *)&mtp_ss_out_comp_desc,
	(struct usb_descriptor_header *)&mtp_intr_desc,
	(struct usb_descriptor_header *)&mtp_intr_ss_comp_desc,
	NULL,
};

static struct usb_string mtp_string_defs[] = {
	/* Naming interface "MTP" so libmtp will recognize us */
	[INTERFACE_STRING_INDEX].s	= "MTP",
	{  },	/* end of list */
};

static struct usb_gadget_strings mtp_string_table = {
	.language		= 0x0409,	/* en-US */
	.strings		= mtp_string_defs,
};

static struct usb_gadget_strings *mtp_strings[] = {
	&mtp_string_table,
	NULL,
};

static inline struct mtp_function *func_to_mtp(struct usb_function *f)
{
	return container_of(f, struct mtp_function, func);
}

static void mtp_destroy(struct kref *ref)
{
	struct mtp_function *mtp = container_of(ref, struct mtp_function, ref);

	kfree(mtp);
}

static void mtp_complete(struct usb_ep *ep, struct usb_request *req)
{
	struct mtp_request *request = req->context;
	struct mtp_function *mtp = request->mtp;

	complete(&request->done);
	wake_up_all(&mtp->wait);
	kref_put(&mtp->ref, mtp_destroy);
}

static int mtp_alloc_request(struct mtp_function *mtp, struct mtp_request *request,
			     size_t size)
{
	struct usb_request *req;

	req = usb_ep_alloc_request(request->ep, GFP_KERNEL);
	if (!req)
		return -ENOMEM;

	if (size) {
		req->buf = kmalloc(size, GFP_KERNEL);
		if (!req->buf) {
			usb_ep_free_request(request->ep, req);
			return -ENOMEM;
		}
	} else {
		req->buf = NULL;
	}

	init_completion(&request->done);
	req->complete = mtp_complete;
	req->context = request;
	request->req = req;
	request->mtp = mtp;

	return 0;
}

static void mtp_free_bulk_buffers(struct mtp_function *mtp)
{
	unsigned long flags;
	bool put_ref = false;
	int i;

	lockdep_assert_held(&mtp->bulk_lock);

	for (i = 0; i < MTP_BULK_REQS; i++) {
		if (mtp->in[i].req) {
			kfree(mtp->in[i].req->buf);
			mtp->in[i].req->buf = NULL;
		}
		if (mtp->out[i].req) {
			kfree(mtp->out[i].req->buf);
			mtp->out[i].req->buf = NULL;
		}
	}

	spin_lock_irqsave(&mtp_state_lock, flags);
	if (!list_empty(&mtp->bulk_node)) {
		list_del_init(&mtp->bulk_node);
		put_ref = true;
	}
	spin_unlock_irqrestore(&mtp_state_lock, flags);

	if (put_ref)
		kref_put(&mtp->ref, mtp_destroy);
}

static int mtp_alloc_bulk_buffers(struct mtp_function *mtp)
{
	unsigned long flags;
	int i;

	lockdep_assert_held(&mtp->bulk_lock);

	if (!mtp->in[0].req)
		return -ENODEV;
	if (mtp->in[0].req->buf)
		return 0;

	for (i = 0; i < MTP_BULK_REQS; i++) {
		mtp->in[i].req->buf = kmalloc(MTP_BUFFER_SIZE, GFP_KERNEL);
		if (!mtp->in[i].req->buf)
			goto err;
		mtp->out[i].req->buf = kmalloc(MTP_BUFFER_SIZE, GFP_KERNEL);
		if (!mtp->out[i].req->buf)
			goto err;
	}

	spin_lock_irqsave(&mtp_state_lock, flags);
	if (list_empty(&mtp->bulk_node)) {
		kref_get(&mtp->ref);
		list_add_tail(&mtp->bulk_node, &mtp_bulk_list);
	}
	spin_unlock_irqrestore(&mtp_state_lock, flags);

	return 0;

err:
	mtp_free_bulk_buffers(mtp);
	return -ENOMEM;
}

static void mtp_free_request(struct mtp_request *request)
{
	if (!request->req)
		return;

	kfree(request->req->buf);
	usb_ep_free_request(request->ep, request->req);
	request->req = NULL;
}

static int mtp_status(struct mtp_transfer *transfer)
{
	struct mtp_function *mtp = transfer->mtp;

	lockdep_assert_held(&mtp_state_lock);

	if (!mtp->online || mtp->generation != transfer->generation)
		return -ENODEV;
	if (transfer->bulk && mtp->cancelled)
		return -ECANCELED;

	return 0;
}

static int mtp_start(struct mtp_transfer *transfer, bool bulk, bool wait)
{
	struct mtp_function *mtp;
	unsigned long flags;
	int ret;

	do {
		if (wait) {
			ret = wait_event_interruptible(mtp_link_wait,
						       READ_ONCE(mtp_active));
			if (ret)
				return ret;
		}

		spin_lock_irqsave(&mtp_state_lock, flags);
		mtp = mtp_active;
		if (mtp) {
			kref_get(&mtp->ref);
			transfer->generation = mtp->generation;
			transfer->out_maxpacket = mtp->out[0].ep->maxpacket;
		}
		spin_unlock_irqrestore(&mtp_state_lock, flags);
	} while (!mtp && wait);
	if (!mtp)
		return -ENODEV;

	transfer->mtp = mtp;
	transfer->bulk = bulk;
	mutex_lock(bulk ? &mtp->bulk_lock : &mtp->event_lock);

	spin_lock_irqsave(&mtp_state_lock, flags);
	ret = mtp_status(transfer);
	if (bulk && ret == -ECANCELED)
		mtp->cancelled = false;
	if (bulk && !ret)
		mtp->bulk_busy = true;
	spin_unlock_irqrestore(&mtp_state_lock, flags);

	if (!ret && bulk && !mtp->in[0].req->buf) {
		ret = mtp_alloc_bulk_buffers(mtp);
		if (ret) {
			spin_lock_irqsave(&mtp_state_lock, flags);
			mtp->bulk_busy = false;
			mtp->cancelled = false;
			spin_unlock_irqrestore(&mtp_state_lock, flags);
		}
	}

	if (ret) {
		mutex_unlock(bulk ? &mtp->bulk_lock : &mtp->event_lock);
		kref_put(&mtp->ref, mtp_destroy);
	}

	return ret;
}

static int mtp_finish(struct mtp_transfer *transfer, int result)
{
	struct mtp_function *mtp = transfer->mtp;
	unsigned long flags;
	int ret;

	spin_lock_irqsave(&mtp_state_lock, flags);
	ret = mtp_status(transfer);
	if (transfer->bulk) {
		mtp->bulk_busy = false;
		if (ret == -ECANCELED)
			mtp->cancelled = false;
	}
	spin_unlock_irqrestore(&mtp_state_lock, flags);

	mutex_unlock(transfer->bulk ? &mtp->bulk_lock : &mtp->event_lock);
	kref_put(&mtp->ref, mtp_destroy);

	return ret ?: result;
}

static int mtp_queue(struct mtp_transfer *transfer, struct mtp_request *request,
		     unsigned int length, bool zlp)
{
	struct usb_request *req = request->req;
	unsigned long flags;
	int ret;

	req->length = length;
	req->zero = zlp;

	spin_lock_irqsave(&mtp_state_lock, flags);
	ret = mtp_status(transfer);
	if (!ret) {
		reinit_completion(&request->done);
		kref_get(&transfer->mtp->ref);
		ret = usb_ep_queue(request->ep, req, GFP_ATOMIC);
		if (ret)
			kref_put(&transfer->mtp->ref, mtp_destroy);
	}
	spin_unlock_irqrestore(&mtp_state_lock, flags);

	return ret;
}

static bool mtp_stopped(struct mtp_transfer *transfer)
{
	unsigned long flags;
	int ret;

	spin_lock_irqsave(&mtp_state_lock, flags);
	ret = mtp_status(transfer);
	spin_unlock_irqrestore(&mtp_state_lock, flags);

	return ret;
}

static void mtp_cancel_req(struct mtp_request *request)
{
	if (!try_wait_for_completion(&request->done)) {
		usb_ep_dequeue(request->ep, request->req);
		wait_for_completion(&request->done);
	}
}

static int mtp_wait(struct mtp_transfer *transfer, struct mtp_request *request)
{
	struct usb_request *req = request->req;
	int ret;

	/*
	 * The completion callback may still run after dequeue returns.
	 * Drain that completion before reusing or freeing the request.
	 */
	ret = wait_event_interruptible(transfer->mtp->wait,
				       completion_done(&request->done) ||
				       mtp_stopped(transfer));
	mtp_cancel_req(request);

	return ret ?: req->status ?: req->actual;
}

static int mtp_xfer(struct mtp_transfer *transfer, struct mtp_request *request,
		    unsigned int length, bool zlp)
{
	int ret;

	ret = mtp_queue(transfer, request, length, zlp);
	if (ret)
		return ret;

	return mtp_wait(transfer, request);
}

static ssize_t mtp_read(struct file *file, char __user *buf, size_t count, loff_t *ppos)
{
	struct mtp_transfer transfer;
	struct mtp_request *out;
	unsigned int length;
	int ret;

	if (!count)
		return 0;

	ret = mtp_start(&transfer, true, true);
	if (ret)
		return ret;

	out = &transfer.mtp->out[0];
	length = min_t(size_t, count, MTP_BUFFER_SIZE);
	do {
		ret = mtp_xfer(&transfer, out, round_up(length, transfer.out_maxpacket),
			       false);
	} while (!ret);

	if (ret > 0) {
		ret = min_t(int, ret, length);
		if (copy_to_user(buf, out->req->buf, ret))
			ret = -EFAULT;
	}

	return mtp_finish(&transfer, ret);
}

static ssize_t mtp_write(struct file *file, const char __user *buf, size_t count,
			 loff_t *ppos)
{
	struct mtp_transfer transfer;
	struct mtp_request *in;
	size_t written = 0;
	int ret;

	ret = mtp_start(&transfer, true, false);
	if (ret)
		return ret;

	in = &transfer.mtp->in[0];
	do {
		unsigned int length = min_t(size_t, count - written, MTP_BUFFER_SIZE);

		if (copy_from_user(in->req->buf, buf + written, length)) {
			ret = -EFAULT;
			break;
		}

		ret = mtp_xfer(&transfer, in, length, written + length == count);
		if (ret != length) {
			if (ret >= 0)
				ret = -EIO;
			break;
		}
		written += ret;
	} while (written < count);

	return mtp_finish(&transfer, ret < 0 ? ret : written);
}

static int mtp_send_file(struct mtp_transfer *transfer, struct file *file,
			 const struct mtp_file_range *range, bool header)
{
	struct mtp_request *in = transfer->mtp->in;
	loff_t offset = range->offset;
	u64 remaining = range->length;
	unsigned int prefix = 0;
	unsigned int pending_len = 0;
	int cur = 0, pending = -1;
	int ret;

	if (header) {
		struct mtp_data_header *data = in[0].req->buf;

		prefix = sizeof(*data);
		data->length = cpu_to_le32(min_t(u64, remaining + prefix, U32_MAX));
		data->type = cpu_to_le16(2);
		data->command = cpu_to_le16(range->command);
		data->transaction = cpu_to_le32(range->transaction_id);
	}

	do {
		unsigned int size = min_t(u64, remaining, MTP_BUFFER_SIZE - prefix);
		unsigned int filled = 0;

		while (filled < size) {
			ret = kernel_read(file, in[cur].req->buf + prefix + filled,
					  size - filled, &offset);
			if (ret <= 0) {
				ret = ret ?: -EIO;
				goto abort;
			}
			filled += ret;
		}

		remaining -= filled;
		ret = mtp_queue(transfer, &in[cur], filled + prefix, !remaining);
		if (ret)
			goto abort;

		if (pending >= 0) {
			ret = mtp_wait(transfer, &in[pending]);
			if (ret != pending_len) {
				mtp_cancel_req(&in[cur]);
				return ret < 0 ? ret : -EIO;
			}
		}

		pending = cur;
		pending_len = filled + prefix;
		cur ^= 1;
		prefix = 0;
	} while (remaining);

	ret = mtp_wait(transfer, &in[pending]);
	if (ret != pending_len)
		return ret < 0 ? ret : -EIO;

	return 0;

abort:
	if (pending >= 0)
		mtp_cancel_req(&in[pending]);
	return ret;
}

static int mtp_receive_file(struct mtp_transfer *transfer, struct file *file,
			    const struct mtp_file_range *range)
{
	struct mtp_request *out = transfer->mtp->out;
	loff_t offset = range->offset;
	u64 remaining = range->length;
	bool unknown = remaining == U32_MAX;
	unsigned int length, next_length = 0;
	int cur = 0, pending = -1;
	int ret;

	if (!remaining)
		return 0;

	length = round_up(min_t(u64, remaining, MTP_BUFFER_SIZE),
			  transfer->out_maxpacket);
	ret = mtp_queue(transfer, &out[cur], length, false);
	if (ret)
		return ret;
	pending = cur;
	next_length = length;

	while (pending >= 0) {
		unsigned int written = 0;
		unsigned int size;
		bool more;

		cur = pending;
		length = next_length;
		pending = -1;

		ret = mtp_wait(transfer, &out[cur]);
		if (ret < 0)
			return ret;
		if (!unknown && ret > remaining)
			return -EOVERFLOW;

		size = ret;
		if (!unknown)
			remaining -= size;

		more = size == length && remaining > 0;
		if (more) {
			int next = cur ^ 1;

			next_length = round_up(min_t(u64, remaining, MTP_BUFFER_SIZE),
					       transfer->out_maxpacket);
			ret = mtp_queue(transfer, &out[next], next_length, false);
			if (ret)
				return ret;
			pending = next;
		}

		while (written < size) {
			ret = kernel_write(file, out[cur].req->buf + written,
					   size - written, &offset);
			if (ret <= 0) {
				if (pending >= 0)
					mtp_cancel_req(&out[pending]);
				return ret ?: -EIO;
			}
			written += ret;
		}

		if (size < length)
			return unknown || !remaining ? 0 : -EIO;
	}

	return 0;
}

static int mtp_file_ioctl(unsigned int command, const struct mtp_file_range *range)
{
	struct mtp_transfer transfer;
	struct file *file;
	loff_t end;
	int ret;

	if (range->offset < 0 || range->length < 0 ||
	    check_add_overflow(range->offset, range->length, &end))
		return -EINVAL;

	file = fget(range->fd);
	if (!file)
		return -EBADF;

	ret = mtp_start(&transfer, true, false);
	if (ret)
		goto out;

	if (command == MTP_RECEIVE_FILE)
		ret = mtp_receive_file(&transfer, file, range);
	else
		ret = mtp_send_file(&transfer, file, range,
				    command == MTP_SEND_FILE_WITH_HEADER);
	ret = mtp_finish(&transfer, ret);
out:
	fput(file);
	return ret;
}

static int mtp_send_event(size_t length, const void __user *data)
{
	struct mtp_transfer transfer;
	struct mtp_request *event;
	int ret;

	if (length > MTP_EVENT_SIZE)
		return -EINVAL;

	ret = mtp_start(&transfer, false, false);
	if (ret)
		return ret;

	event = &transfer.mtp->event;
	if (transfer.mtp->event_pending) {
		long timeout = wait_for_completion_interruptible_timeout(&event->done, HZ);

		if (timeout <= 0)
			return mtp_finish(&transfer, timeout ?: -ETIMEDOUT);
		transfer.mtp->event_pending = false;
	}
	if (copy_from_user(event->req->buf, data, length))
		ret = -EFAULT;
	else
		ret = mtp_queue(&transfer, event, length, false);
	transfer.mtp->event_pending = !ret;

	return mtp_finish(&transfer, ret);
}

static long mtp_ioctl(struct file *file, unsigned int command, unsigned long arg)
{
	void __user *data = (void __user *)arg;

	switch (command) {
	case MTP_SEND_FILE:
	case MTP_SEND_FILE_WITH_HEADER:
	case MTP_RECEIVE_FILE: {
		struct mtp_file_range range;

		if (copy_from_user(&range, data, sizeof(range)))
			return -EFAULT;
		return mtp_file_ioctl(command, &range);
	}
	case MTP_SEND_EVENT: {
		struct mtp_event event;

		if (copy_from_user(&event, data, sizeof(event)))
			return -EFAULT;
		return mtp_send_event(event.length, (void __user *)event.data);
	}
	default:
		return -ENOTTY;
	}
}

#ifdef CONFIG_COMPAT
struct compat_mtp_event {
	compat_size_t length;
	compat_uptr_t data;
};

/* The x86 compat ABI aligns signed 64-bit fields to four bytes. */
struct compat_mtp_range {
	s32 fd;
	s64 offset;
	s64 length;
	u16 command;
	u16 padding;
	u32 transaction_id;
} __packed;

#define COMPAT_MTP_SEND_FILE _IOW('M', 0, struct compat_mtp_range)
#define COMPAT_MTP_RECEIVE_FILE _IOW('M', 1, struct compat_mtp_range)
#define COMPAT_MTP_SEND_EVENT _IOW('M', 3, struct compat_mtp_event)
#define COMPAT_MTP_SEND_FILE_WITH_HEADER _IOW('M', 4, struct compat_mtp_range)

static long mtp_compat_ioctl(struct file *file, unsigned int command,
			     unsigned long arg)
{
	struct compat_mtp_range compat_range;
	struct mtp_file_range range;

	switch (command) {
	case COMPAT_MTP_SEND_FILE:
	case COMPAT_MTP_RECEIVE_FILE:
	case COMPAT_MTP_SEND_FILE_WITH_HEADER:
		if (copy_from_user(&compat_range, compat_ptr(arg), sizeof(compat_range)))
			return -EFAULT;

		range.fd = compat_range.fd;
		range.offset = compat_range.offset;
		range.length = compat_range.length;
		range.command = compat_range.command;
		range.transaction_id = compat_range.transaction_id;
		return mtp_file_ioctl(_IOC(_IOC_WRITE, 'M', _IOC_NR(command),
					   sizeof(range)), &range);
	}

	if (command == COMPAT_MTP_SEND_EVENT) {
		struct compat_mtp_event event;

		if (copy_from_user(&event, compat_ptr(arg), sizeof(event)))
			return -EFAULT;
		return mtp_send_event(event.length, compat_ptr(event.data));
	}

	return mtp_ioctl(file, command, (unsigned long)compat_ptr(arg));
}
#endif

static int mtp_open(struct inode *inode, struct file *file)
{
	if (atomic_cmpxchg(&mtp_opened, 0, 1))
		return -EBUSY;

	return nonseekable_open(inode, file);
}

static int mtp_release(struct inode *inode, struct file *file)
{
	for (;;) {
		struct mtp_function *mtp = NULL;
		unsigned long flags;

		spin_lock_irqsave(&mtp_state_lock, flags);
		if (!list_empty(&mtp_bulk_list)) {
			mtp = list_first_entry(&mtp_bulk_list,
					       struct mtp_function, bulk_node);
			list_del_init(&mtp->bulk_node);
		}
		spin_unlock_irqrestore(&mtp_state_lock, flags);

		if (!mtp)
			break;

		mutex_lock(&mtp->bulk_lock);
		mtp_free_bulk_buffers(mtp);
		mutex_unlock(&mtp->bulk_lock);
		kref_put(&mtp->ref, mtp_destroy);
	}

	atomic_set_release(&mtp_opened, 0);
	return 0;
}

static const struct file_operations mtp_fops = {
	.owner = THIS_MODULE,
	.read = mtp_read,
	.write = mtp_write,
	.unlocked_ioctl = mtp_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = mtp_compat_ioctl,
#endif
	.open = mtp_open,
	.release = mtp_release,
};

static struct miscdevice mtp_device = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "mtp_usb",
	.fops = &mtp_fops,
};

static bool mtp_os_request(struct mtp_function *mtp, const struct usb_ctrlrequest *ctrl)
{
	u16 index = le16_to_cpu(ctrl->wIndex);
	u16 value = le16_to_cpu(ctrl->wValue);

	if (ctrl->bRequestType == (USB_DIR_IN | USB_TYPE_STANDARD | USB_RECIP_DEVICE))
		return ctrl->bRequest == USB_REQ_GET_DESCRIPTOR &&
		       value == ((USB_DT_STRING << 8) | 0xee);
	if (ctrl->bRequestType == (USB_DIR_IN | USB_TYPE_VENDOR | USB_RECIP_DEVICE))
		return ctrl->bRequest == 1 && !value && index == 4;
	if (ctrl->bRequestType == (USB_DIR_IN | USB_TYPE_VENDOR | USB_RECIP_INTERFACE))
		return ctrl->bRequest == 1 && value == mtp->interface && index == 5;

	return false;
}

static bool mtp_req_match(struct usb_function *f, const struct usb_ctrlrequest *ctrl,
			  bool config0)
{
	return mtp_os_request(func_to_mtp(f), ctrl);
}

static int mtp_setup(struct usb_function *f, const struct usb_ctrlrequest *ctrl)
{
	struct usb_composite_dev *cdev = f->config->cdev;
	struct mtp_function *mtp = func_to_mtp(f);
	struct mtp_instance *instance = container_of(f->fi, struct mtp_instance,
						    func_inst);
	u16 index = le16_to_cpu(ctrl->wIndex);
	u16 value = le16_to_cpu(ctrl->wValue);
	u16 length = le16_to_cpu(ctrl->wLength);
	struct usb_request *req = cdev->req;
	unsigned long flags;

	if (mtp_os_request(mtp, ctrl)) {
		if (ctrl->bRequest == USB_REQ_GET_DESCRIPTOR) {
			static const u8 signature[] = {
				18, USB_DT_STRING, 'M', 0, 'S', 0, 'F', 0, 'T', 0,
				'1', 0, '0', 0, '0', 0, 1, 0,
			};

			req->length = min_t(unsigned int, length, sizeof(signature));
			memcpy(req->buf, signature, req->length);
		} else if (index == 4) {
			u8 descriptor[40] = {
				[0] = sizeof(descriptor),
				[5] = 0x01,
				[6] = 0x04,
				[8] = 1,
				[17] = 1,
			};

			descriptor[16] = mtp->interface;
			memcpy(descriptor + 18, instance->compat_id, 16);
			req->length = min_t(unsigned int, length, sizeof(descriptor));
			memcpy(req->buf, descriptor, req->length);
		} else {
			static const u8 properties[] = { 10, 0, 0, 0, 0, 1, 5, 0, 0, 0 };

			req->length = min_t(unsigned int, length, sizeof(properties));
			memcpy(req->buf, properties, req->length);
		}
	} else if (value || index != mtp->interface) {
		return -EOPNOTSUPP;
	} else if (ctrl->bRequestType == (USB_DIR_OUT | USB_TYPE_CLASS | USB_RECIP_INTERFACE) &&
		   ctrl->bRequest == MTP_REQ_CANCEL && length == 6) {
		spin_lock_irqsave(&mtp_state_lock, flags);
		if (mtp->bulk_busy)
			mtp->cancelled = true;
		spin_unlock_irqrestore(&mtp_state_lock, flags);
		wake_up_all(&mtp->wait);
		req->length = length;
	} else if (ctrl->bRequestType == (USB_DIR_IN | USB_TYPE_CLASS | USB_RECIP_INTERFACE) &&
		   ctrl->bRequest == MTP_REQ_GET_DEVICE_STATUS) {
		__le16 status[2] = {
			cpu_to_le16(sizeof(status)),
			cpu_to_le16(READ_ONCE(mtp->cancelled) ?
				    MTP_RESPONSE_DEVICE_BUSY : MTP_RESPONSE_OK),
		};

		req->length = min_t(unsigned int, length, sizeof(status));
		memcpy(req->buf, status, req->length);
	} else {
		return -EOPNOTSUPP;
	}

	req->zero = req->length < length;
	return usb_ep_queue(cdev->gadget->ep0, req, GFP_ATOMIC);
}

static int mtp_bind(struct usb_configuration *c, struct usb_function *f)
{
	struct usb_composite_dev *cdev = c->cdev;
	struct mtp_function *mtp = func_to_mtp(f);
	struct mtp_instance *instance = container_of(f->fi, struct mtp_instance,
						    func_inst);
	struct usb_interface_descriptor *interface;
	struct usb_os_desc_table *os_table __free(kfree) = NULL;
	struct usb_string *strings;
	struct usb_ep *in_ep, *out_ep;
	int i, ret;

	guard(mutex)(&mtp_desc_lock);
	ret = usb_interface_id(c, f);
	if (ret < 0)
		return ret;
	mtp->interface = ret;

	strings = usb_gstrings_attach(cdev, mtp_strings, 1);
	if (IS_ERR(strings))
		return PTR_ERR(strings);

	interface = instance->ptp ? &ptp_interface_desc : &mtp_interface_desc;
	interface->bInterfaceNumber = mtp->interface;
	interface->iInterface = strings[0].id;

	if (cdev->use_os_string) {
		os_table = kzalloc_obj(*os_table);
		if (!os_table)
			return -ENOMEM;
		os_table->if_id = mtp->interface;
		os_table->os_desc = &instance->os_desc;
	}

	in_ep = usb_ep_autoconfig(cdev->gadget, &mtp_fullspeed_in_desc);
	out_ep = usb_ep_autoconfig(cdev->gadget, &mtp_fullspeed_out_desc);
	mtp->event.ep = usb_ep_autoconfig(cdev->gadget, &mtp_intr_desc);
	if (!in_ep || !out_ep || !mtp->event.ep)
		return -ENODEV;

	for (i = 0; i < MTP_BULK_REQS; i++) {
		mtp->in[i].ep = in_ep;
		ret = mtp_alloc_request(mtp, &mtp->in[i], 0);
		if (ret)
			goto free_reqs;
		mtp->out[i].ep = out_ep;
		ret = mtp_alloc_request(mtp, &mtp->out[i], 0);
		if (ret)
			goto free_reqs;
	}
	ret = mtp_alloc_request(mtp, &mtp->event, MTP_EVENT_SIZE);
	if (ret)
		goto free_reqs;

	mtp_highspeed_in_desc.bEndpointAddress = mtp_fullspeed_in_desc.bEndpointAddress;
	mtp_highspeed_out_desc.bEndpointAddress = mtp_fullspeed_out_desc.bEndpointAddress;
	mtp_ss_in_desc.bEndpointAddress = mtp_fullspeed_in_desc.bEndpointAddress;
	mtp_ss_out_desc.bEndpointAddress = mtp_fullspeed_out_desc.bEndpointAddress;
	mtp_ss_in_comp_desc.bMaxBurst = 15;
	mtp_ss_out_comp_desc.bMaxBurst = 15;

	ret = usb_assign_descriptors(f,
				     instance->ptp ? fs_ptp_descs : fs_mtp_descs,
				     instance->ptp ? hs_ptp_descs : hs_mtp_descs,
				     instance->ptp ? ss_ptp_descs : ss_mtp_descs,
				     instance->ptp ? ss_ptp_descs : ss_mtp_descs);
	if (ret)
		goto free_reqs;

	if (os_table) {
		f->os_desc_table = no_free_ptr(os_table);
		f->os_desc_n = 1;
	}

	return 0;

free_reqs:
	mtp_free_request(&mtp->event);
	for (i = 0; i < MTP_BULK_REQS; i++) {
		mtp_free_request(&mtp->out[i]);
		mtp_free_request(&mtp->in[i]);
	}
	return ret;
}

static void mtp_disable(struct usb_function *f)
{
	struct mtp_function *mtp = func_to_mtp(f);
	unsigned long flags;

	spin_lock_irqsave(&mtp_state_lock, flags);
	if (!mtp->online) {
		spin_unlock_irqrestore(&mtp_state_lock, flags);
		return;
	}

	mtp->online = false;
	mtp->generation++;
	mtp_active = NULL;
	spin_unlock_irqrestore(&mtp_state_lock, flags);

	usb_ep_disable(mtp->event.ep);
	usb_ep_disable(mtp->out[0].ep);
	usb_ep_disable(mtp->in[0].ep);
	wake_up_all(&mtp->wait);
}

static int mtp_enable_ep(struct usb_function *f, struct usb_ep *ep)
{
	int ret;

	ret = config_ep_by_speed(f->config->cdev->gadget, f, ep);
	if (ret)
		return ret;

	return usb_ep_enable(ep);
}

static int mtp_set_alt(struct usb_function *f, unsigned int interface, unsigned int alt)
{
	struct mtp_function *mtp = func_to_mtp(f);
	unsigned long flags;
	int ret;

	if (interface != mtp->interface || alt)
		return -EINVAL;

	mtp_disable(f);
	ret = mtp_enable_ep(f, mtp->in[0].ep);
	if (ret)
		return ret;
	ret = mtp_enable_ep(f, mtp->out[0].ep);
	if (ret)
		goto disable_in;
	ret = mtp_enable_ep(f, mtp->event.ep);
	if (ret)
		goto disable_out;

	spin_lock_irqsave(&mtp_state_lock, flags);
	if (mtp_active) {
		spin_unlock_irqrestore(&mtp_state_lock, flags);
		ret = -EBUSY;
		goto disable_event;
	}
	mtp_active = mtp;
	mtp->online = true;
	mtp->cancelled = false;
	spin_unlock_irqrestore(&mtp_state_lock, flags);
	wake_up_all(&mtp_link_wait);

	return 0;

disable_event:
	usb_ep_disable(mtp->event.ep);
disable_out:
	usb_ep_disable(mtp->out[0].ep);
disable_in:
	usb_ep_disable(mtp->in[0].ep);
	return ret;
}

static void mtp_unbind(struct usb_configuration *c, struct usb_function *f)
{
	struct mtp_function *mtp = func_to_mtp(f);
	int i;

	mtp_disable(f);

	guard(mutex)(&mtp->bulk_lock);
	guard(mutex)(&mtp->event_lock);
	if (mtp->event_pending) {
		wait_for_completion(&mtp->event.done);
		mtp->event_pending = false;
	}
	mtp_free_bulk_buffers(mtp);
	mtp_free_request(&mtp->event);
	for (i = 0; i < MTP_BULK_REQS; i++) {
		mtp_free_request(&mtp->out[i]);
		mtp_free_request(&mtp->in[i]);
	}
	kfree(f->os_desc_table);
	f->os_desc_table = NULL;
	f->os_desc_n = 0;
	usb_free_all_descriptors(f);
}

static void mtp_free(struct usb_function *f)
{
	kref_put(&func_to_mtp(f)->ref, mtp_destroy);
}

static struct usb_function *mtp_alloc(struct usb_function_instance *fi)
{
	struct mtp_instance *instance = container_of(fi, struct mtp_instance, func_inst);
	struct mtp_function *mtp;

	mtp = kzalloc_obj(*mtp);
	if (!mtp)
		return ERR_PTR(-ENOMEM);

	INIT_LIST_HEAD(&mtp->bulk_node);
	mutex_init(&mtp->bulk_lock);
	mutex_init(&mtp->event_lock);
	init_waitqueue_head(&mtp->wait);
	kref_init(&mtp->ref);
	mtp->func.name = instance->ptp ? "ptp" : "mtp";
	mtp->func.bind = mtp_bind;
	mtp->func.unbind = mtp_unbind;
	mtp->func.set_alt = mtp_set_alt;
	mtp->func.disable = mtp_disable;
	mtp->func.req_match = mtp_req_match;
	mtp->func.setup = mtp_setup;
	mtp->func.free_func = mtp_free;

	return &mtp->func;
}

static void mtp_item_release(struct config_item *item)
{
	struct usb_function_instance *fi;

	fi = container_of(to_config_group(item), struct usb_function_instance, group);
	usb_put_function_instance(fi);
}

static struct configfs_item_operations mtp_item_ops = {
	.release = mtp_item_release,
};

static const struct config_item_type mtp_func_type = {
	.ct_item_ops = &mtp_item_ops,
	.ct_owner = THIS_MODULE,
};

static void mtp_free_inst(struct usb_function_instance *fi)
{
	struct mtp_instance *instance = container_of(fi, struct mtp_instance, func_inst);

	kfree(instance->os_group);
	kfree(instance);
}

static struct usb_function_instance *mtp_alloc_inst_mode(bool ptp)
{
	struct mtp_instance *instance;
	struct usb_os_desc *desc;
	struct config_group *group;
	char *name = ptp ? "PTP" : "MTP";

	instance = kzalloc_obj(*instance);
	if (!instance)
		return ERR_PTR(-ENOMEM);

	instance->ptp = ptp;
	instance->func_inst.free_func_inst = mtp_free_inst;
	desc = &instance->os_desc;
	desc->ext_compat_id = instance->compat_id;
	strscpy(instance->compat_id, name);
	INIT_LIST_HEAD(&desc->ext_prop);
	mutex_init(&instance->os_lock);
	desc->opts_mutex = &instance->os_lock;
	config_group_init_type_name(&instance->func_inst.group, "", &mtp_func_type);

	group = usb_os_desc_prepare_interf_dir(&instance->func_inst.group, 1,
					       &desc, &name, THIS_MODULE);
	if (IS_ERR(group)) {
		mtp_free_inst(&instance->func_inst);
		return ERR_CAST(group);
	}
	instance->os_group = group;

	return &instance->func_inst;
}

static struct usb_function_instance *mtp_alloc_inst(void)
{
	return mtp_alloc_inst_mode(false);
}

static struct usb_function_instance *ptp_alloc_inst(void)
{
	return mtp_alloc_inst_mode(true);
}

DECLARE_USB_FUNCTION(mtp, mtp_alloc_inst, mtp_alloc);
DECLARE_USB_FUNCTION(ptp, ptp_alloc_inst, mtp_alloc);

static int __init mtp_init(void)
{
	int ret;

	ret = misc_register(&mtp_device);
	if (ret)
		return ret;

	ret = usb_function_register(&mtpusb_func);
	if (ret)
		goto deregister;
	ret = usb_function_register(&ptpusb_func);
	if (ret)
		goto unregister_mtp;

	return 0;

unregister_mtp:
	usb_function_unregister(&mtpusb_func);
deregister:
	misc_deregister(&mtp_device);
	return ret;
}
module_init(mtp_init);

static void __exit mtp_exit(void)
{
	usb_function_unregister(&ptpusb_func);
	usb_function_unregister(&mtpusb_func);
	misc_deregister(&mtp_device);
}
module_exit(mtp_exit);

MODULE_DESCRIPTION("Android MTP and PTP gadget functions");
MODULE_AUTHOR("Mike Lockwood");
MODULE_AUTHOR("Badhri Jagan Sridharan");
MODULE_LICENSE("GPL");
