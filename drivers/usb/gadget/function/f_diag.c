// SPDX-License-Identifier: GPL-2.0-only
/*
 * Application diagnostic logs over USB, adapted from the MSM 4.14
 * diagnostic function and diagchar HDLC transport.
 * Copyright (C) 2007 Google, Inc.
 * Copyright (c) 2008-2018, 2020-2021, The Linux Foundation. All rights reserved.
 * Author: Brian Swetland <swetland@google.com>
 */

#include <linux/crc-ccitt.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <linux/usb/composite.h>
#include <linux/usb/func_utils.h>
#include <linux/usb/usbdiag.h>
#include <linux/workqueue.h>

#define DIAG_TX_REQUESTS	8
#define DIAG_RETRY_MS		20
#define DIAG_RX_BYTES		4096
#define DIAG_FLAG		0x7e
#define DIAG_ESCAPE		0x7d
#define DIAG_ESCAPE_MASK	0x20
#define DIAG_CRC_RESIDUE	0xf0b8
#define DIAG_BAD_CMD		0x13
#define DIAG_ENCODED_MAX(len)	(2 * ((len) + sizeof(u16)) + 1)

static struct usb_interface_descriptor intf_desc = {
	.bLength		= sizeof(intf_desc),
	.bDescriptorType	= USB_DT_INTERFACE,
	.bNumEndpoints		= 2,
	.bInterfaceClass	= USB_CLASS_VENDOR_SPEC,
	.bInterfaceSubClass	= USB_SUBCLASS_VENDOR_SPEC,
	.bInterfaceProtocol	= 0x30,
};

static struct usb_endpoint_descriptor hs_bulk_in_desc = {
	.bLength		= USB_DT_ENDPOINT_SIZE,
	.bDescriptorType	= USB_DT_ENDPOINT,
	.bEndpointAddress	= USB_DIR_IN,
	.bmAttributes		= USB_ENDPOINT_XFER_BULK,
	.wMaxPacketSize		= cpu_to_le16(512),
	.bInterval		= 0,
};

static struct usb_endpoint_descriptor fs_bulk_in_desc = {
	.bLength		= USB_DT_ENDPOINT_SIZE,
	.bDescriptorType	= USB_DT_ENDPOINT,
	.bEndpointAddress	= USB_DIR_IN,
	.bmAttributes		= USB_ENDPOINT_XFER_BULK,
	.wMaxPacketSize		= cpu_to_le16(64),
	.bInterval		= 0,
};

static struct usb_endpoint_descriptor hs_bulk_out_desc = {
	.bLength		= USB_DT_ENDPOINT_SIZE,
	.bDescriptorType	= USB_DT_ENDPOINT,
	.bEndpointAddress	= USB_DIR_OUT,
	.bmAttributes		= USB_ENDPOINT_XFER_BULK,
	.wMaxPacketSize		= cpu_to_le16(512),
	.bInterval		= 0,
};

static struct usb_endpoint_descriptor fs_bulk_out_desc = {
	.bLength		= USB_DT_ENDPOINT_SIZE,
	.bDescriptorType	= USB_DT_ENDPOINT,
	.bEndpointAddress	= USB_DIR_OUT,
	.bmAttributes		= USB_ENDPOINT_XFER_BULK,
	.wMaxPacketSize		= cpu_to_le16(64),
	.bInterval		= 0,
};

static struct usb_endpoint_descriptor ss_bulk_in_desc = {
	.bLength		= USB_DT_ENDPOINT_SIZE,
	.bDescriptorType	= USB_DT_ENDPOINT,
	.bEndpointAddress	= USB_DIR_IN,
	.bmAttributes		= USB_ENDPOINT_XFER_BULK,
	.wMaxPacketSize		= cpu_to_le16(1024),
};

static struct usb_ss_ep_comp_descriptor ss_bulk_in_comp_desc = {
	.bLength		= sizeof(ss_bulk_in_comp_desc),
	.bDescriptorType	= USB_DT_SS_ENDPOINT_COMP,
};

static struct usb_endpoint_descriptor ss_bulk_out_desc = {
	.bLength		= USB_DT_ENDPOINT_SIZE,
	.bDescriptorType	= USB_DT_ENDPOINT,
	.bEndpointAddress	= USB_DIR_OUT,
	.bmAttributes		= USB_ENDPOINT_XFER_BULK,
	.wMaxPacketSize		= cpu_to_le16(1024),
};

static struct usb_ss_ep_comp_descriptor ss_bulk_out_comp_desc = {
	.bLength		= sizeof(ss_bulk_out_comp_desc),
	.bDescriptorType	= USB_DT_SS_ENDPOINT_COMP,
};

static struct usb_descriptor_header *fs_diag_desc[] = {
	(struct usb_descriptor_header *)&intf_desc,
	(struct usb_descriptor_header *)&fs_bulk_in_desc,
	(struct usb_descriptor_header *)&fs_bulk_out_desc,
	NULL,
};

static struct usb_descriptor_header *hs_diag_desc[] = {
	(struct usb_descriptor_header *)&intf_desc,
	(struct usb_descriptor_header *)&hs_bulk_in_desc,
	(struct usb_descriptor_header *)&hs_bulk_out_desc,
	NULL,
};

static struct usb_descriptor_header *ss_diag_desc[] = {
	(struct usb_descriptor_header *)&intf_desc,
	(struct usb_descriptor_header *)&ss_bulk_in_desc,
	(struct usb_descriptor_header *)&ss_bulk_in_comp_desc,
	(struct usb_descriptor_header *)&ss_bulk_out_desc,
	(struct usb_descriptor_header *)&ss_bulk_out_comp_desc,
	NULL,
};

struct diag_frame {
	u8 packet[DIAG_USB_CMD_SIZE + sizeof(u16)];
	unsigned int used;
	bool escaped;
	bool overflow;
};

struct f_diag {
	struct usb_function_instance instance;
	struct usb_function func;
	struct usb_ep *in;
	struct usb_ep *out;
	u8 interface;
	struct usb_request *rx;
	struct usb_request *reply;
	struct delayed_work work;
	struct diag_frame frame;
	unsigned int offset;
	u64 session;
	bool busy;

	/* DWC3 can complete a failed transfer inside usb_ep_queue(). */
	spinlock_t tx_lock;
	struct list_head tx;
	atomic_t pending;
};

static DEFINE_SPINLOCK(usb_lock);
static DECLARE_WAIT_QUEUE_HEAD(diag_drain);
static atomic_t linked = ATOMIC_INIT(0);
static struct f_diag *active;
static u64 generation;

static struct f_diag *func_to_diag(struct usb_function *f)
{
	return container_of(f, struct f_diag, func);
}

u64 usb_diag_session(void)
{
	guard(spinlock_irqsave)(&usb_lock);
	return active ? generation : 0;
}

static size_t diag_encode(const u8 *data, size_t len, u8 *out)
{
	u16 crc = ~crc_ccitt(0xffff, data, len);
	size_t i, used = 0;
	u8 byte;

	for (i = 0; i < len + sizeof(crc); i++) {
		if (i < len) {
			byte = data[i];
		} else {
			byte = crc;
			crc >>= 8;
		}
		if (byte == DIAG_ESCAPE || byte == DIAG_FLAG) {
			out[used++] = DIAG_ESCAPE;
			byte ^= DIAG_ESCAPE_MASK;
		}
		out[used++] = byte;
	}
	out[used++] = DIAG_FLAG;
	return used;
}

/* Frames can span several OUT requests or share one. */
static size_t diag_decode(struct diag_frame *frame, u8 byte)
{
	unsigned int used = frame->used;

	if (byte == DIAG_FLAG) {
		bool valid = !frame->escaped && !frame->overflow && used > sizeof(u16);

		frame->used = 0;
		frame->escaped = false;
		frame->overflow = false;
		if (valid && crc_ccitt(0xffff, frame->packet, used) == DIAG_CRC_RESIDUE)
			return used - sizeof(u16);
		return 0;
	}
	if (used == sizeof(frame->packet)) {
		frame->overflow = true;
		return 0;
	}
	if (frame->escaped) {
		byte ^= DIAG_ESCAPE_MASK;
		frame->escaped = false;
	} else if (byte == DIAG_ESCAPE) {
		frame->escaped = true;
		return 0;
	}
	frame->packet[frame->used++] = byte;
	return 0;
}

static void diag_finish(struct f_diag *diag)
{
	if (atomic_dec_and_test(&diag->pending))
		wake_up_all(&diag_drain);
}

static void diag_put_tx(struct f_diag *diag, struct usb_request *req)
{
	kfree(req->buf);
	req->buf = NULL;
	guard(spinlock_irqsave)(&diag->tx_lock);
	list_add_tail(&req->list, &diag->tx);
}

static void diag_tx_complete(struct usb_ep *ep, struct usb_request *req)
{
	struct f_diag *diag = req->context;

	diag_put_tx(diag, req);
	diag_finish(diag);
}

int usb_diag_write(u64 session, const u8 *data, size_t len)
{
	u8 *frame __free(kfree) = kmalloc(DIAG_ENCODED_MAX(len), GFP_KERNEL);
	struct usb_request *req;
	struct f_diag *diag;
	size_t size;
	int ret;

	if (!frame)
		return -ENOMEM;
	size = diag_encode(data, len, frame);

	guard(spinlock_irqsave)(&usb_lock);
	diag = active;
	if (!diag || session != generation)
		return -EIO;
	scoped_guard(spinlock, &diag->tx_lock) {
		if (list_empty(&diag->tx))
			return -EAGAIN;
		req = list_first_entry(&diag->tx, struct usb_request, list);
		list_del(&req->list);
	}
	req->buf = no_free_ptr(frame);
	req->length = size;
	atomic_inc(&diag->pending);
	ret = usb_ep_queue(diag->in, req, GFP_ATOMIC);
	if (ret) {
		diag_put_tx(diag, req);
		diag_finish(diag);
	}
	return ret;
}

static void diag_control_complete(struct usb_ep *ep, struct usb_request *req)
{
	struct f_diag *diag = req->context;
	unsigned long delay = req->status ? msecs_to_jiffies(DIAG_RETRY_MS) : 0;

	/* Publish request status and payload before the worker reuses it. */
	smp_store_release(&diag->busy, false);
	mod_delayed_work(system_wq, &diag->work, delay);
	diag_finish(diag);
}

static void diag_queue(struct f_diag *diag, struct usb_ep *ep, struct usb_request *req)
{
	int ret;

	guard(spinlock_irqsave)(&usb_lock);
	if (active != diag || diag->session != generation)
		return;
	diag->busy = true;
	atomic_inc(&diag->pending);
	ret = usb_ep_queue(ep, req, GFP_ATOMIC);
	if (ret) {
		diag->busy = false;
		diag_finish(diag);
		if (ret != -ESHUTDOWN)
			mod_delayed_work(system_wq, &diag->work,
					 msecs_to_jiffies(DIAG_RETRY_MS));
	}
}

static void diag_work(struct work_struct *work)
{
	struct f_diag *diag = container_of(to_delayed_work(work), struct f_diag, work);
	struct usb_request *rx = diag->rx;
	struct usb_request *reply = diag->reply;
	u8 *packet = diag->frame.packet;
	const u8 *data = rx->buf;
	u64 session = usb_diag_session();
	size_t len;

	/* Pair with diag_control_complete() before accessing the request. */
	if (smp_load_acquire(&diag->busy))
		return;
	if (diag->session != session) {
		qcom_diag_reset();
		diag->session = session;
		diag->offset = 0;
		rx->actual = 0;
		memset(&diag->frame, 0, sizeof(diag->frame));
	}
	if (!session)
		return;
	if (rx->status) {
		rx->actual = 0;
		memset(&diag->frame, 0, sizeof(diag->frame));
	}

	/* Serialize replies on a dedicated IN request, even under log load. */
	while (diag->offset < rx->actual) {
		len = diag_decode(&diag->frame, data[diag->offset++]);
		if (!len)
			continue;
		len = qcom_diag_command(session, packet, len);
		if (!len) {
			packet[1] = packet[0];
			packet[0] = DIAG_BAD_CMD;
			len = 2;
		}
		reply->length = diag_encode(packet, len, reply->buf);
		diag_queue(diag, diag->in, reply);
		return;
	}
	diag->offset = 0;
	rx->actual = 0;
	diag_queue(diag, diag->out, rx);
}

static void diag_disable(struct usb_function *f)
{
	struct f_diag *diag = func_to_diag(f);

	scoped_guard(spinlock_irqsave, &usb_lock) {
		if (active != diag)
			return;
		active = NULL;
	}
	usb_ep_disable(diag->out);
	usb_ep_disable(diag->in);
	mod_delayed_work(system_wq, &diag->work, 0);
}

static int diag_set_alt(struct usb_function *f, unsigned int intf, unsigned int alt)
{
	struct f_diag *diag = func_to_diag(f);
	struct usb_gadget *gadget = f->config->cdev->gadget;
	int ret;

	if (intf != diag->interface || alt)
		return -EINVAL;
	diag_disable(f);
	ret = config_ep_by_speed(gadget, f, diag->in);
	if (ret)
		return ret;
	ret = config_ep_by_speed(gadget, f, diag->out);
	if (ret)
		return ret;
	ret = usb_ep_enable(diag->in);
	if (ret)
		return ret;
	ret = usb_ep_enable(diag->out);
	if (ret) {
		usb_ep_disable(diag->in);
		return ret;
	}
	scoped_guard(spinlock_irqsave, &usb_lock) {
		generation++;
		active = diag;
	}
	mod_delayed_work(system_wq, &diag->work, 0);
	return 0;
}

static void diag_free_requests(struct f_diag *diag)
{
	struct usb_request *req, *tmp;

	list_for_each_entry_safe(req, tmp, &diag->tx, list) {
		list_del(&req->list);
		usb_ep_free_request(diag->in, req);
	}
	if (diag->rx)
		free_ep_req(diag->out, diag->rx);
	if (diag->reply)
		free_ep_req(diag->in, diag->reply);
	diag->rx = NULL;
	diag->reply = NULL;
}

static struct usb_request *diag_alloc_req(struct f_diag *diag, struct usb_ep *ep,
					  size_t size)
{
	struct usb_request *req = usb_ep_alloc_request(ep, GFP_KERNEL);

	if (!req)
		return NULL;
	if (size) {
		req->buf = kmalloc(size, GFP_KERNEL);
		if (!req->buf) {
			usb_ep_free_request(ep, req);
			return NULL;
		}
		req->length = size;
	}
	req->zero = ep == diag->in;
	req->context = diag;
	req->complete = size ? diag_control_complete : diag_tx_complete;
	return req;
}

static int diag_bind(struct usb_configuration *c, struct usb_function *f)
{
	struct usb_gadget *gadget = c->cdev->gadget;
	struct f_diag *diag = func_to_diag(f);
	struct usb_request *req;
	int i, ret;

	ret = usb_interface_id(c, f);
	if (ret < 0)
		return ret;
	diag->interface = ret;
	intf_desc.bInterfaceNumber = ret;
	diag->in = usb_ep_autoconfig(gadget, &fs_bulk_in_desc);
	if (!diag->in)
		return -ENODEV;
	diag->out = usb_ep_autoconfig(gadget, &fs_bulk_out_desc);
	if (!diag->out) {
		usb_ep_autoconfig_release(diag->in);
		return -ENODEV;
	}
	hs_bulk_in_desc.bEndpointAddress = fs_bulk_in_desc.bEndpointAddress;
	hs_bulk_out_desc.bEndpointAddress = fs_bulk_out_desc.bEndpointAddress;
	ss_bulk_in_desc.bEndpointAddress = fs_bulk_in_desc.bEndpointAddress;
	ss_bulk_out_desc.bEndpointAddress = fs_bulk_out_desc.bEndpointAddress;

	ret = -ENOMEM;
	diag->rx = diag_alloc_req(diag, diag->out, DIAG_RX_BYTES);
	diag->reply = diag_alloc_req(diag, diag->in, DIAG_ENCODED_MAX(DIAG_USB_CMD_SIZE));
	if (!diag->rx || !diag->reply)
		goto fail;
	for (i = 0; i < DIAG_TX_REQUESTS; i++) {
		req = diag_alloc_req(diag, diag->in, 0);
		if (!req)
			goto fail;
		list_add_tail(&req->list, &diag->tx);
	}
	ret = usb_assign_descriptors(f, fs_diag_desc, hs_diag_desc, ss_diag_desc, ss_diag_desc);
	if (!ret)
		return 0;
fail:
	diag_free_requests(diag);
	usb_ep_autoconfig_release(diag->out);
	usb_ep_autoconfig_release(diag->in);
	return ret;
}

static void diag_unbind(struct usb_configuration *c, struct usb_function *f)
{
	struct f_diag *diag = func_to_diag(f);

	diag_disable(f);
	wait_event(diag_drain, !atomic_read(&diag->pending));
	cancel_delayed_work_sync(&diag->work);
	qcom_diag_reset();
	diag_free_requests(diag);
	usb_free_all_descriptors(f);
}

static void diag_release(struct config_item *item)
{
	usb_put_function_instance(container_of(to_config_group(item),
					       struct usb_function_instance, group));
}

static const struct configfs_item_operations diag_item_ops = {
	.release = diag_release,
};

static const struct config_item_type diag_func_type = {
	.ct_item_ops = &diag_item_ops,
	.ct_owner = THIS_MODULE,
};

static int diag_set_name(struct usb_function_instance *fi, const char *name)
{
	return strcmp(name, "diag") ? -ENODEV : 0;
}

static void diag_free_inst(struct usb_function_instance *fi)
{
	kfree(container_of(fi, struct f_diag, instance));
}

static struct usb_function_instance *diag_alloc_inst(void)
{
	struct f_diag *diag;

	if (!qcom_diag_available())
		return ERR_PTR(-ENODEV);
	diag = kzalloc_obj(*diag);
	if (!diag)
		return ERR_PTR(-ENOMEM);
	INIT_DELAYED_WORK(&diag->work, diag_work);
	INIT_LIST_HEAD(&diag->tx);
	spin_lock_init(&diag->tx_lock);
	diag->instance.set_inst_name = diag_set_name;
	diag->instance.free_func_inst = diag_free_inst;
	config_group_init_type_name(&diag->instance.group, "", &diag_func_type);
	return &diag->instance;
}

static void diag_free_func(struct usb_function *f)
{
	atomic_set(&linked, 0);
}

static struct usb_function *diag_alloc(struct usb_function_instance *fi)
{
	struct f_diag *diag = container_of(fi, struct f_diag, instance);
	struct usb_function *f = &diag->func;

	/* One application processor, one active configuration. */
	if (atomic_cmpxchg(&linked, 0, 1))
		return ERR_PTR(-EBUSY);
	f->name = "diag";
	f->bind = diag_bind;
	f->unbind = diag_unbind;
	f->set_alt = diag_set_alt;
	f->disable = diag_disable;
	f->free_func = diag_free_func;
	return f;
}

DECLARE_USB_FUNCTION_INIT(diag, diag_alloc_inst, diag_alloc);
MODULE_DESCRIPTION("Qualcomm application diagnostic logs over USB");
MODULE_LICENSE("GPL");
