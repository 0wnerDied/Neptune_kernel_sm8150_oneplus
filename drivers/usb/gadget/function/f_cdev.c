// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2011, 2013-2021, The Linux Foundation. All rights reserved.
 * Linux Foundation chooses to take subject only to the GPLv2 license terms,
 * and distributes only under these terms.
 *
 * This code also borrows from drivers/usb/gadget/u_serial.c, which is
 * Copyright (C) 2000 - 2003 Al Borchers (alborchers@steinerpoint.com)
 * Copyright (C) 2008 David Brownell
 * Copyright (C) 2008 by Nokia Corporation
 * Copyright (C) 1999 - 2002 Greg Kroah-Hartman (greg@kroah.com)
 * Copyright (C) 2000 Peter Berger (pberger@brimson.com)
 *
 * f_cdev_read() API implementation is using borrowed code from
 * drivers/usb/gadget/legacy/printer.c, which is
 * Copyright (C) 2003-2005 David Brownell
 * Copyright (C) 2006 Craig W. Nadler
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 and
 * only version 2 as published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 */

#include <linux/cdev.h>
#include <linux/cleanup.h>
#include <linux/compat.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/idr.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/tty.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include "u_serial.h"

#define DEVICE_NAME		"at_usb"
#define MODULE_NAME		"msm_usb_bridge"
#define NUM_INSTANCE		4
#define BRIDGE_QUEUE_SIZE	8
#define BRIDGE_BUF_SIZE		2048

#define GS_LOG2_NOTIFY_INTERVAL		5  /* 1 << 5 == 32 msec */
#define GS_NOTIFY_MAXPACKET		10 /* notification + 2 bytes */

enum cser_protocol {
	CSER_DUN = 0x40,
	CSER_NMEA = 0x60,
};

struct f_cdev {
	struct usb_function_instance instance;
	struct usb_function func;
	struct cdev cdev;
	struct device dev;
	enum cser_protocol proto;
	unsigned int port_num;
	bool registered;
	bool linked;

	struct usb_ep *in;
	struct usb_ep *out;
	struct usb_ep *notify;
	struct usb_request *notify_req;
	struct usb_cdc_line_coding line_coding;
	u8 data_id;

	/* Keep the requests alive across user copies and remote wakeup. */
	struct mutex io_lock;
	/* A failed DWC3 STARTTRANSFER can complete inside usb_ep_queue(). */
	spinlock_t error_lock;
	struct list_head errors;
	struct work_struct error_work;
	/* Protect port state and request ownership against USB callbacks. */
	spinlock_t lock;
	wait_queue_head_t wait;
	struct list_head read_pool;
	struct list_head read_queued;
	struct list_head write_pool;
	struct list_head write_pending;
	unsigned int read_offset;
	unsigned int in_flight;
	unsigned int generation;
	bool removed;
	bool connected;
	bool opened;
	bool suspended;
	bool notify_busy;
	bool notify_pending;
	bool send_break;
	bool cbits_updated;
	unsigned int cbits_to_modem;
	unsigned int cbits_to_host;
	unsigned long nbytes_from_host;
	unsigned long nbytes_to_host;
	unsigned long nbytes_to_port_bridge;
	unsigned long nbytes_from_port_bridge;
};

static const struct class cser_class = {
	.name = MODULE_NAME,
};

static dev_t cser_devt;
static DEFINE_IDA(cser_minors);
static DEFINE_MUTEX(cser_desc_lock);

static struct usb_interface_descriptor cser_interface_desc = {
	.bLength =		USB_DT_INTERFACE_SIZE,
	.bDescriptorType =	USB_DT_INTERFACE,
	/* .bInterfaceNumber = DYNAMIC */
	.bNumEndpoints =	3,
	.bInterfaceClass =	USB_CLASS_VENDOR_SPEC,
	.bInterfaceSubClass =	USB_SUBCLASS_VENDOR_SPEC,
	/* .bInterfaceProtocol = DYNAMIC */
	/* .iInterface = DYNAMIC */
};

static struct usb_cdc_header_desc cser_header_desc = {
	.bLength =		sizeof(cser_header_desc),
	.bDescriptorType =	USB_DT_CS_INTERFACE,
	.bDescriptorSubType =	USB_CDC_HEADER_TYPE,
	.bcdCDC =		cpu_to_le16(0x0110),
};

static struct usb_cdc_call_mgmt_descriptor
cser_call_mgmt_descriptor = {
	.bLength =		sizeof(cser_call_mgmt_descriptor),
	.bDescriptorType =	USB_DT_CS_INTERFACE,
	.bDescriptorSubType =	USB_CDC_CALL_MANAGEMENT_TYPE,
	.bmCapabilities =	0,
	/* .bDataInterface = DYNAMIC */
};

static struct usb_cdc_acm_descriptor cser_descriptor = {
	.bLength =		sizeof(cser_descriptor),
	.bDescriptorType =	USB_DT_CS_INTERFACE,
	.bDescriptorSubType =	USB_CDC_ACM_TYPE,
	.bmCapabilities =	USB_CDC_CAP_LINE,
};

static struct usb_cdc_union_desc cser_union_desc = {
	.bLength =		sizeof(cser_union_desc),
	.bDescriptorType =	USB_DT_CS_INTERFACE,
	.bDescriptorSubType =	USB_CDC_UNION_TYPE,
	/* .bMasterInterface0 =	DYNAMIC */
	/* .bSlaveInterface0 =	DYNAMIC */
};

/* full speed support: */
static struct usb_endpoint_descriptor cser_fs_notify_desc = {
	.bLength =		USB_DT_ENDPOINT_SIZE,
	.bDescriptorType =	USB_DT_ENDPOINT,
	.bEndpointAddress =	USB_DIR_IN,
	.bmAttributes =		USB_ENDPOINT_XFER_INT,
	.wMaxPacketSize =	cpu_to_le16(GS_NOTIFY_MAXPACKET),
	.bInterval =		1 << GS_LOG2_NOTIFY_INTERVAL,
};

static struct usb_endpoint_descriptor cser_fs_in_desc = {
	.bLength =		USB_DT_ENDPOINT_SIZE,
	.bDescriptorType =	USB_DT_ENDPOINT,
	.bEndpointAddress =	USB_DIR_IN,
	.bmAttributes =		USB_ENDPOINT_XFER_BULK,
};

static struct usb_endpoint_descriptor cser_fs_out_desc = {
	.bLength =		USB_DT_ENDPOINT_SIZE,
	.bDescriptorType =	USB_DT_ENDPOINT,
	.bEndpointAddress =	USB_DIR_OUT,
	.bmAttributes =		USB_ENDPOINT_XFER_BULK,
};

static struct usb_descriptor_header *cser_fs_function[] = {
	(struct usb_descriptor_header *)&cser_interface_desc,
	(struct usb_descriptor_header *)&cser_header_desc,
	(struct usb_descriptor_header *)&cser_call_mgmt_descriptor,
	(struct usb_descriptor_header *)&cser_descriptor,
	(struct usb_descriptor_header *)&cser_union_desc,
	(struct usb_descriptor_header *)&cser_fs_notify_desc,
	(struct usb_descriptor_header *)&cser_fs_in_desc,
	(struct usb_descriptor_header *)&cser_fs_out_desc,
	NULL,
};

/* high speed support: */
static struct usb_endpoint_descriptor cser_hs_notify_desc = {
	.bLength =		USB_DT_ENDPOINT_SIZE,
	.bDescriptorType =	USB_DT_ENDPOINT,
	.bEndpointAddress =	USB_DIR_IN,
	.bmAttributes =		USB_ENDPOINT_XFER_INT,
	.wMaxPacketSize =	cpu_to_le16(GS_NOTIFY_MAXPACKET),
	.bInterval =		GS_LOG2_NOTIFY_INTERVAL + 4,
};

static struct usb_endpoint_descriptor cser_hs_in_desc = {
	.bLength =		USB_DT_ENDPOINT_SIZE,
	.bDescriptorType =	USB_DT_ENDPOINT,
	.bmAttributes =		USB_ENDPOINT_XFER_BULK,
	.wMaxPacketSize =	cpu_to_le16(512),
};

static struct usb_endpoint_descriptor cser_hs_out_desc = {
	.bLength =		USB_DT_ENDPOINT_SIZE,
	.bDescriptorType =	USB_DT_ENDPOINT,
	.bmAttributes =		USB_ENDPOINT_XFER_BULK,
	.wMaxPacketSize =	cpu_to_le16(512),
};

static struct usb_descriptor_header *cser_hs_function[] = {
	(struct usb_descriptor_header *)&cser_interface_desc,
	(struct usb_descriptor_header *)&cser_header_desc,
	(struct usb_descriptor_header *)&cser_call_mgmt_descriptor,
	(struct usb_descriptor_header *)&cser_descriptor,
	(struct usb_descriptor_header *)&cser_union_desc,
	(struct usb_descriptor_header *)&cser_hs_notify_desc,
	(struct usb_descriptor_header *)&cser_hs_in_desc,
	(struct usb_descriptor_header *)&cser_hs_out_desc,
	NULL,
};

static struct usb_endpoint_descriptor cser_ss_in_desc = {
	.bLength =		USB_DT_ENDPOINT_SIZE,
	.bDescriptorType =	USB_DT_ENDPOINT,
	.bmAttributes =		USB_ENDPOINT_XFER_BULK,
	.wMaxPacketSize =	cpu_to_le16(1024),
};

static struct usb_endpoint_descriptor cser_ss_out_desc = {
	.bLength =		USB_DT_ENDPOINT_SIZE,
	.bDescriptorType =	USB_DT_ENDPOINT,
	.bmAttributes =		USB_ENDPOINT_XFER_BULK,
	.wMaxPacketSize =	cpu_to_le16(1024),
};

static struct usb_ss_ep_comp_descriptor cser_ss_bulk_comp_desc = {
	.bLength =              sizeof(cser_ss_bulk_comp_desc),
	.bDescriptorType =      USB_DT_SS_ENDPOINT_COMP,
};

static struct usb_endpoint_descriptor cser_ss_notify_desc = {
	.bLength =		USB_DT_ENDPOINT_SIZE,
	.bDescriptorType =	USB_DT_ENDPOINT,
	.bEndpointAddress =	USB_DIR_IN,
	.bmAttributes =		USB_ENDPOINT_XFER_INT,
	.wMaxPacketSize =	cpu_to_le16(GS_NOTIFY_MAXPACKET),
	.bInterval =		GS_LOG2_NOTIFY_INTERVAL + 4,
};

static struct usb_ss_ep_comp_descriptor cser_ss_notify_comp_desc = {
	.bLength =		sizeof(cser_ss_notify_comp_desc),
	.bDescriptorType =	USB_DT_SS_ENDPOINT_COMP,

	/* the following 2 values can be tweaked if necessary */
	/* .bMaxBurst =		0, */
	/* .bmAttributes =	0, */
	.wBytesPerInterval =	cpu_to_le16(GS_NOTIFY_MAXPACKET),
};

static struct usb_descriptor_header *cser_ss_function[] = {
	(struct usb_descriptor_header *)&cser_interface_desc,
	(struct usb_descriptor_header *)&cser_header_desc,
	(struct usb_descriptor_header *)&cser_call_mgmt_descriptor,
	(struct usb_descriptor_header *)&cser_descriptor,
	(struct usb_descriptor_header *)&cser_union_desc,
	(struct usb_descriptor_header *)&cser_ss_notify_desc,
	(struct usb_descriptor_header *)&cser_ss_notify_comp_desc,
	(struct usb_descriptor_header *)&cser_ss_in_desc,
	(struct usb_descriptor_header *)&cser_ss_bulk_comp_desc,
	(struct usb_descriptor_header *)&cser_ss_out_desc,
	(struct usb_descriptor_header *)&cser_ss_bulk_comp_desc,
	NULL,
};

/* string descriptors: */
static struct usb_string cser_string_defs[] = {
	[0].s = "CDEV Serial",
	{  } /* end of list */
};

static struct usb_gadget_strings cser_string_table = {
	.language =	0x0409,	/* en-us */
	.strings =	cser_string_defs,
};

static struct usb_gadget_strings *usb_cser_strings[] = {
	&cser_string_table,
	NULL,
};

static struct f_cdev *func_to_port(struct usb_function *f)
{
	return container_of(f, struct f_cdev, func);
}

static struct f_cdev *inst_to_port(struct usb_function_instance *fi)
{
	return container_of(fi, struct f_cdev, instance);
}

static struct f_cdev *item_to_port(struct config_item *item)
{
	return container_of(to_config_group(item), struct f_cdev, instance.group);
}

static int cser_queue(struct f_cdev *port, struct usb_ep *ep, struct usb_request *req)
{
	int ret;

	lockdep_assert_held(&port->lock);
	ret = usb_ep_queue(ep, req, GFP_ATOMIC);
	if (!ret)
		port->in_flight++;
	return ret;
}

static int cser_notify(struct f_cdev *port)
{
	struct usb_request *req = port->notify_req;
	struct usb_cdc_notification *notify;
	unsigned int bits = port->cbits_to_host;
	u16 state = 0;
	int ret;

	lockdep_assert_held(&port->lock);
	if (!port->connected || port->proto != CSER_DUN)
		return 0;
	if (port->suspended || port->notify_busy) {
		port->notify_pending = true;
		return 0;
	}

	if (bits & TIOCM_RI)
		state |= USB_CDC_SERIAL_STATE_RING_SIGNAL;
	if (bits & TIOCM_CD)
		state |= USB_CDC_SERIAL_STATE_DCD;
	if (bits & TIOCM_DSR)
		state |= USB_CDC_SERIAL_STATE_DSR;
	if (port->send_break)
		state |= USB_CDC_SERIAL_STATE_BREAK;

	notify = req->buf;
	notify->bmRequestType = USB_DIR_IN | USB_TYPE_CLASS | USB_RECIP_INTERFACE;
	notify->bNotificationType = USB_CDC_NOTIFY_SERIAL_STATE;
	notify->wValue = 0;
	notify->wIndex = cpu_to_le16(port->data_id);
	notify->wLength = cpu_to_le16(sizeof(state));
	put_unaligned_le16(state, notify + 1);

	port->notify_pending = false;
	ret = cser_queue(port, port->notify, req);
	port->notify_busy = !ret;
	return ret;
}

static void cser_start_rx(struct f_cdev *port)
{
	struct usb_request *req;

	lockdep_assert_held(&port->lock);
	if (!port->connected || !port->opened || port->suspended)
		return;

	while (!list_empty(&port->read_pool)) {
		req = list_first_entry(&port->read_pool, struct usb_request, list);
		list_del_init(&req->list);
		if (cser_queue(port, port->out, req)) {
			list_add(&req->list, &port->read_pool);
			break;
		}
	}
}

static int cser_start_tx(struct f_cdev *port, struct usb_request *req)
{
	unsigned int size = req->length;
	int ret;

	ret = cser_queue(port, port->in, req);
	if (ret)
		list_add_tail(&req->list, &port->write_pool);
	else
		port->nbytes_from_port_bridge += size;
	return ret;
}

static void cser_finish(struct usb_request *req)
{
	struct f_cdev *port = req->context;
	struct usb_ep *ep = req->ep;

	guard(spinlock_irqsave)(&port->lock);
	port->in_flight--;
	if (ep == port->notify) {
		port->notify_busy = false;
		if (port->notify_pending && req->status != -ESHUTDOWN)
			cser_notify(port);
	} else if (ep == port->in) {
		if (port->connected)
			port->nbytes_to_host += req->actual;
		list_add_tail(&req->list, &port->write_pool);
	} else if (port->connected && port->opened && !req->status && req->actual) {
		port->nbytes_from_host += req->actual;
		list_add_tail(&req->list, &port->read_queued);
		wake_up_interruptible(&port->wait);
	} else {
		list_add_tail(&req->list, &port->read_pool);
		if (!req->status)
			cser_start_rx(port);
	}
	if (!port->in_flight && !port->connected)
		wake_up_all(&port->wait);
}

static void cser_error_work(struct work_struct *work)
{
	struct f_cdev *port = container_of(work, struct f_cdev, error_work);
	struct usb_request *req, *tmp;
	LIST_HEAD(errors);

	scoped_guard(spinlock_irq, &port->error_lock)
		list_splice_init(&port->errors, &errors);
	list_for_each_entry_safe(req, tmp, &errors, list) {
		list_del_init(&req->list);
		cser_finish(req);
	}
}

static void cser_complete(struct usb_ep *ep, struct usb_request *req)
{
	struct f_cdev *port = req->context;

	if (req->status == -ECONNRESET) {
		guard(spinlock_irqsave)(&port->error_lock);
		list_add_tail(&req->list, &port->errors);
		schedule_work(&port->error_work);
		return;
	}
	cser_finish(req);
}

static void cser_set_control(struct f_cdev *port, u16 ctrl)
{
	unsigned int bits = 0;

	if (ctrl & USB_CDC_CTRL_DTR)
		bits |= TIOCM_DTR;
	if (ctrl & USB_CDC_CTRL_RTS)
		bits |= TIOCM_RTS;

	guard(spinlock_irqsave)(&port->lock);
	if (bits == port->cbits_to_modem)
		return;
	port->cbits_to_modem = bits;
	port->cbits_updated = true;
	if (bits & TIOCM_DTR) {
		port->send_break = false;
		cser_notify(port);
	}
	wake_up_interruptible(&port->wait);
}

static void cser_line_coding_complete(struct usb_ep *ep, struct usb_request *req)
{
	struct f_cdev *port = req->context;

	if (req->status)
		return;
	if (req->actual != sizeof(port->line_coding)) {
		usb_ep_set_halt(ep);
		return;
	}
	port->line_coding = *(struct usb_cdc_line_coding *)req->buf;
}

static int cser_setup(struct usb_function *f, const struct usb_ctrlrequest *ctrl)
{
	struct f_cdev *port = func_to_port(f);
	struct usb_composite_dev *cdev = f->config->cdev;
	struct usb_request *req = cdev->req;
	u16 length = le16_to_cpu(ctrl->wLength);

	if (le16_to_cpu(ctrl->wIndex) != port->data_id)
		return -EOPNOTSUPP;

	switch ((ctrl->bRequestType << 8) | ctrl->bRequest) {
	case ((USB_DIR_OUT | USB_TYPE_CLASS | USB_RECIP_INTERFACE) << 8)
			| USB_CDC_REQ_SET_LINE_CODING:
		if (length != sizeof(port->line_coding))
			return -EOPNOTSUPP;
		req->context = port;
		req->complete = cser_line_coding_complete;
		break;
	case ((USB_DIR_IN | USB_TYPE_CLASS | USB_RECIP_INTERFACE) << 8)
			| USB_CDC_REQ_GET_LINE_CODING:
		length = min_t(u16, length, sizeof(port->line_coding));
		memcpy(req->buf, &port->line_coding, length);
		break;
	case ((USB_DIR_OUT | USB_TYPE_CLASS | USB_RECIP_INTERFACE) << 8)
			| USB_CDC_REQ_SET_CONTROL_LINE_STATE:
		if (length)
			return -EOPNOTSUPP;
		cser_set_control(port, le16_to_cpu(ctrl->wValue));
		break;
	default:
		return -EOPNOTSUPP;
	}

	req->zero = 0;
	req->length = length;
	return usb_ep_queue(cdev->gadget->ep0, req, GFP_ATOMIC);
}

static void cser_suspend(struct usb_function *f)
{
	struct f_cdev *port = func_to_port(f);

	guard(spinlock_irqsave)(&port->lock);
	port->suspended = true;
}

static void cser_resume(struct usb_function *f)
{
	struct f_cdev *port = func_to_port(f);
	struct usb_request *req, *tmp;

	guard(spinlock_irqsave)(&port->lock);
	port->suspended = false;
	if (!port->connected)
		return;
	if (port->notify_pending)
		cser_notify(port);
	list_for_each_entry_safe(req, tmp, &port->write_pending, list) {
		list_del_init(&req->list);
		cser_start_tx(port, req);
	}
	cser_start_rx(port);
}

static int cser_get_status(struct usb_function *f)
{
	return USB_INTRF_STAT_FUNC_RW_CAP |
	       (f->func_wakeup_armed ? USB_INTRF_STAT_FUNC_RW : 0);
}

static int cser_wakeup(struct f_cdev *port)
{
	struct usb_function *f = &port->func;
	struct usb_gadget *gadget = f->config->cdev->gadget;

	lockdep_assert_held(&port->io_lock);
	if (gadget->speed >= USB_SPEED_SUPER && f->func_suspended)
		return f->func_wakeup_armed ? usb_func_wakeup(f) : -EOPNOTSUPP;
	return gadget->wakeup_armed ? usb_gadget_wakeup(gadget) : -EOPNOTSUPP;
}

static void cser_reset_stats(struct f_cdev *port)
{
	port->nbytes_to_host = 0;
	port->nbytes_from_host = 0;
	port->nbytes_to_port_bridge = 0;
	port->nbytes_from_port_bridge = 0;
}

static void cser_flush_rx(struct f_cdev *port)
{
	port->read_offset = 0;
	list_splice_tail_init(&port->read_queued, &port->read_pool);
}

static void cser_disable(struct usb_function *f)
{
	struct f_cdev *port = func_to_port(f);

	scoped_guard(spinlock_irqsave, &port->lock) {
		if (!port->connected)
			return;
		port->connected = false;
		port->generation++;
		port->suspended = false;
		port->notify_pending = false;
		port->cbits_updated |= !!port->cbits_to_modem;
		port->cbits_to_modem = 0;
		f->func_suspended = false;
		cser_flush_rx(port);
		list_splice_tail_init(&port->write_pending, &port->write_pool);
		cser_reset_stats(port);
	}
	usb_ep_disable(port->out);
	usb_ep_disable(port->in);
	usb_ep_disable(port->notify);
	wake_up_all(&port->wait);
}

static int cser_set_alt(struct usb_function *f, unsigned int intf, unsigned int alt)
{
	struct f_cdev *port = func_to_port(f);
	struct usb_ep *eps[] = { port->notify, port->in, port->out };
	int i, ret;

	if (intf != port->data_id || alt)
		return -EINVAL;

	cser_disable(f);
	for (i = 0; i < ARRAY_SIZE(eps); i++) {
		ret = config_ep_by_speed(f->config->cdev->gadget, f, eps[i]);
		if (ret)
			goto disable;
		ret = usb_ep_enable(eps[i]);
		if (ret)
			goto disable;
	}

	scoped_guard(spinlock_irqsave, &port->lock) {
		port->connected = true;
		cser_start_rx(port);
	}
	wake_up_interruptible(&port->wait);
	return 0;

disable:
	while (i--)
		usb_ep_disable(eps[i]);
	return ret;
}

static struct usb_request *cser_alloc_req(struct f_cdev *port, struct usb_ep *ep,
					  unsigned int size)
{
	struct usb_request *req = gs_alloc_req(ep, size, GFP_KERNEL);

	if (req) {
		req->context = port;
		req->complete = cser_complete;
	}
	return req;
}

static void cser_free_pool(struct usb_ep *ep, struct list_head *pool)
{
	struct usb_request *req, *tmp;

	list_for_each_entry_safe(req, tmp, pool, list) {
		list_del(&req->list);
		gs_free_req(ep, req);
	}
}

static void cser_free_requests(struct f_cdev *port)
{
	cser_free_pool(port->out, &port->read_pool);
	cser_free_pool(port->in, &port->write_pool);
	if (port->notify_req) {
		gs_free_req(port->notify, port->notify_req);
		port->notify_req = NULL;
	}
}

static int cser_bind(struct usb_configuration *c, struct usb_function *f)
{
	struct usb_gadget *gadget = c->cdev->gadget;
	struct f_cdev *port = func_to_port(f);
	struct usb_request *req;
	struct usb_string *strings;
	int i, ret;

	strings = usb_gstrings_attach(c->cdev, usb_cser_strings, 1);
	if (IS_ERR(strings))
		return PTR_ERR(strings);
	ret = usb_interface_id(c, f);
	if (ret < 0)
		return ret;
	port->data_id = ret;

	/* Autoconfiguration modifies the shared descriptor templates. */
	guard(mutex)(&cser_desc_lock);
	cser_interface_desc.bInterfaceNumber = port->data_id;
	cser_interface_desc.bInterfaceProtocol = port->proto;
	cser_interface_desc.iInterface = strings[0].id;
	cser_call_mgmt_descriptor.bDataInterface = port->data_id;
	cser_union_desc.bMasterInterface0 = port->data_id;
	cser_union_desc.bSlaveInterface0 = port->data_id;

	port->in = usb_ep_autoconfig(gadget, &cser_fs_in_desc);
	port->out = usb_ep_autoconfig(gadget, &cser_fs_out_desc);
	port->notify = usb_ep_autoconfig(gadget, &cser_fs_notify_desc);
	ret = -ENODEV;
	if (!port->in || !port->out || !port->notify)
		goto fail;

	cser_hs_in_desc.bEndpointAddress = cser_fs_in_desc.bEndpointAddress;
	cser_hs_out_desc.bEndpointAddress = cser_fs_out_desc.bEndpointAddress;
	cser_hs_notify_desc.bEndpointAddress = cser_fs_notify_desc.bEndpointAddress;
	cser_ss_in_desc.bEndpointAddress = cser_fs_in_desc.bEndpointAddress;
	cser_ss_out_desc.bEndpointAddress = cser_fs_out_desc.bEndpointAddress;
	cser_ss_notify_desc.bEndpointAddress = cser_fs_notify_desc.bEndpointAddress;

	ret = -ENOMEM;
	port->notify_req = cser_alloc_req(port, port->notify, GS_NOTIFY_MAXPACKET);
	if (!port->notify_req)
		goto fail;
	for (i = 0; i < BRIDGE_QUEUE_SIZE; i++) {
		req = cser_alloc_req(port, port->out, BRIDGE_BUF_SIZE);
		if (!req)
			goto fail;
		list_add_tail(&req->list, &port->read_pool);
		req = cser_alloc_req(port, port->in, BRIDGE_BUF_SIZE);
		if (!req)
			goto fail;
		list_add_tail(&req->list, &port->write_pool);
	}

	ret = usb_assign_descriptors(f, cser_fs_function, cser_hs_function,
				     cser_ss_function, cser_ss_function);
	if (!ret)
		return 0;
fail:
	cser_free_requests(port);
	if (port->in)
		usb_ep_autoconfig_release(port->in);
	if (port->out)
		usb_ep_autoconfig_release(port->out);
	if (port->notify)
		usb_ep_autoconfig_release(port->notify);
	return ret;
}

static void cser_unbind(struct usb_configuration *c, struct usb_function *f)
{
	struct f_cdev *port = func_to_port(f);

	cser_disable(f);
	guard(mutex)(&port->io_lock);
	spin_lock_irq(&port->lock);
	wait_event_lock_irq(port->wait, !port->in_flight, port->lock);
	spin_unlock_irq(&port->lock);
	flush_work(&port->error_work);
	cser_free_requests(port);
	usb_free_all_descriptors(f);
}

static int f_cdev_open(struct inode *inode, struct file *file)
{
	struct f_cdev *port = container_of(inode->i_cdev, struct f_cdev, cdev);
	int ret;

	get_device(&port->dev);
	spin_lock_irq(&port->lock);
	ret = wait_event_interruptible_lock_irq(port->wait,
						port->connected || port->removed ||
						port->opened, port->lock);
	if (!ret && port->removed)
		ret = -ENODEV;
	if (!ret && port->opened)
		ret = -EBUSY;
	if (!ret) {
		file->private_data = port;
		port->opened = true;
		cser_start_rx(port);
	}
	spin_unlock_irq(&port->lock);
	if (ret)
		put_device(&port->dev);
	return ret;
}

static int f_cdev_release(struct inode *inode, struct file *file)
{
	struct f_cdev *port = file->private_data;

	scoped_guard(spinlock_irq, &port->lock) {
		port->opened = false;
		port->cbits_updated = false;
		cser_flush_rx(port);
	}
	put_device(&port->dev);
	return 0;
}

static ssize_t f_cdev_read(struct file *file, char __user *buf, size_t count,
			   loff_t *ppos)
{
	struct f_cdev *port = file->private_data;
	struct usb_request *req;
	unsigned int generation;
	size_t copied = 0;
	int ret = 0;

	guard(mutex)(&port->io_lock);
	spin_lock_irq(&port->lock);
	generation = port->generation;
	while (count && !list_empty(&port->read_queued)) {
		size_t size, left;
		unsigned int offset = port->read_offset;

		req = list_first_entry(&port->read_queued, struct usb_request, list);
		list_del_init(&req->list);
		size = min_t(size_t, count, req->actual - offset);
		spin_unlock_irq(&port->lock);
		left = copy_to_user(buf + copied, req->buf + offset, size);
		spin_lock_irq(&port->lock);
		copied += size - left;
		if (generation != port->generation) {
			list_add_tail(&req->list, &port->read_pool);
			ret = -EAGAIN;
			break;
		}
		count -= size - left;
		port->nbytes_to_port_bridge += size - left;
		port->read_offset += size - left;
		if (port->read_offset < req->actual) {
			list_add(&req->list, &port->read_queued);
			if (left)
				ret = -EFAULT;
			break;
		}
		port->read_offset = 0;
		list_add_tail(&req->list, &port->read_pool);
	}
	cser_start_rx(port);
	spin_unlock_irq(&port->lock);
	if (copied)
		return copied;
	return ret;
}

static ssize_t f_cdev_write(struct file *file, const char __user *buf,
			    size_t count, loff_t *ppos)
{
	struct f_cdev *port = file->private_data;
	struct usb_request *req;
	unsigned int generation;
	int ret;

	count = min_t(size_t, count, BRIDGE_BUF_SIZE);
	guard(mutex)(&port->io_lock);
	spin_lock_irq(&port->lock);
	ret = -ENODEV;
	if (!port->connected)
		goto out;
	ret = 0;
	if (list_empty(&port->write_pool))
		goto out;
	req = list_first_entry(&port->write_pool, struct usb_request, list);
	list_del_init(&req->list);
	generation = port->generation;
	spin_unlock_irq(&port->lock);

	ret = copy_from_user(req->buf, buf, count) ? -EFAULT : 0;
	spin_lock_irq(&port->lock);
	if (ret)
		goto recycle;
	if (port->suspended && port->generation == generation) {
		spin_unlock_irq(&port->lock);
		ret = cser_wakeup(port);
		spin_lock_irq(&port->lock);
	}
	if (generation != port->generation) {
		ret = -ENODEV;
		goto recycle;
	}

	req->length = count;
	req->zero = 1;
	if (port->suspended) {
		if (ret)
			goto recycle;
		list_add_tail(&req->list, &port->write_pending);
	} else {
		ret = cser_start_tx(port, req);
		if (ret)
			goto out;
	}
	ret = count;
	goto out;
recycle:
	list_add_tail(&req->list, &port->write_pool);
out:
	spin_unlock_irq(&port->lock);
	return ret;
}

static __poll_t f_cdev_poll(struct file *file, poll_table *wait)
{
	struct f_cdev *port = file->private_data;
	__poll_t mask = 0;

	poll_wait(file, &port->wait, wait);
	guard(spinlock_irq)(&port->lock);
	if (!port->connected)
		return EPOLLERR;
	if (!list_empty(&port->read_queued))
		mask |= EPOLLIN | EPOLLRDNORM;
	if (port->cbits_updated)
		mask |= EPOLLPRI;
	return mask;
}

static long f_cdev_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct f_cdev *port = file->private_data;
	unsigned int __user *user = (unsigned int __user *)arg;
	unsigned int bits;

	switch (cmd) {
	case TIOCMGET:
		scoped_guard(spinlock_irq, &port->lock) {
			bits = port->cbits_to_host;
			if (port->proto == CSER_DUN)
				bits |= port->cbits_to_modem;
			port->cbits_updated = false;
		}
		if (put_user(bits, user)) {
			guard(spinlock_irq)(&port->lock);
			port->cbits_updated = true;
			wake_up_interruptible(&port->wait);
			return -EFAULT;
		}
		return 0;
	case TIOCMBIC:
	case TIOCMBIS:
	case TIOCMSET:
		if (get_user(bits, user))
			return -EFAULT;
		break;
	default:
		return -ENOIOCTLCMD;
	}

	guard(spinlock_irq)(&port->lock);
	if (!port->connected)
		return -ENODEV;
	/* The Qualcomm bridge takes a complete signal mask for all three. */
	if (port->proto == CSER_NMEA) {
		port->cbits_to_host = bits & TIOCM_DSR;
		return 0;
	}
	port->cbits_to_host = bits & (TIOCM_RI | TIOCM_CD | TIOCM_DSR | TIOCM_CTS);
	/* The DUN bridge signals a break when CTS is deasserted. */
	port->send_break = !(bits & TIOCM_CTS);
	return cser_notify(port);
}

static const struct file_operations f_cdev_fops = {
	.owner = THIS_MODULE,
	.open = f_cdev_open,
	.release = f_cdev_release,
	.read = f_cdev_read,
	.write = f_cdev_write,
	.poll = f_cdev_poll,
	.unlocked_ioctl = f_cdev_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static ssize_t cser_status_show(struct config_item *item, char *page)
{
	struct f_cdev *port = item_to_port(item);

	guard(spinlock_irq)(&port->lock);
	return sysfs_emit(page,
			  "###PORT:%s###\n"
			  "port_no:%u\n"
			  "func:%s\n"
			  "nbytes_to_host: %lu\n"
			  "nbytes_from_host: %lu\n"
			  "nbytes_to_port_bridge:  %lu\n"
			  "nbytes_from_port_bridge: %lu\n"
			  "cbits_to_modem:  %u\n"
			  "Port Opened: %s\n",
			  dev_name(&port->dev), port->port_num,
			  port->proto == CSER_DUN ? "dun" : "nmea",
			  port->nbytes_to_host, port->nbytes_from_host,
			  port->nbytes_to_port_bridge, port->nbytes_from_port_bridge,
			  port->cbits_to_modem, port->opened ? "Opened" : "Closed");
}

static ssize_t cser_status_store(struct config_item *item, const char *page, size_t len)
{
	struct f_cdev *port = item_to_port(item);
	u8 value;

	if (kstrtou8(page, 0, &value) || value)
		return -EINVAL;

	guard(spinlock_irq)(&port->lock);
	cser_reset_stats(port);
	return len;
}

CONFIGFS_ATTR(cser_, status);
static struct configfs_attribute *cser_attrs[] = {
	&cser_attr_status,
	NULL,
};

static void cser_attr_release(struct config_item *item)
{
	usb_put_function_instance(&item_to_port(item)->instance);
}

static const struct configfs_item_operations cser_item_ops = {
	.release = cser_attr_release,
};

static const struct config_item_type cser_func_type = {
	.ct_item_ops = &cser_item_ops,
	.ct_attrs = cser_attrs,
	.ct_owner = THIS_MODULE,
};

static int cser_set_inst_name(struct usb_function_instance *fi, const char *name)
{
	struct f_cdev *port = inst_to_port(fi);
	size_t prefix;
	int ret;

	prefix = str_has_prefix(name, "dun.");
	if (prefix) {
		port->proto = CSER_DUN;
	} else {
		prefix = str_has_prefix(name, "nmea.");
		if (!prefix)
			return -EINVAL;
		port->proto = CSER_NMEA;
	}

	ret = kstrtouint(name + prefix, 10, &port->port_num);
	if (ret || port->port_num >= NUM_INSTANCE)
		return -EINVAL;
	ret = dev_set_name(&port->dev, DEVICE_NAME "%u", port->port_num);
	if (ret)
		return ret;
	ret = ida_alloc_range(&cser_minors, port->port_num, port->port_num, GFP_KERNEL);
	if (ret < 0)
		return ret;

	port->dev.devt = cser_devt + port->port_num;
	cdev_init(&port->cdev, &f_cdev_fops);
	port->cdev.owner = THIS_MODULE;
	ret = cdev_device_add(&port->cdev, &port->dev);
	if (ret) {
		ida_free(&cser_minors, port->port_num);
		return ret;
	}
	port->registered = true;
	return 0;
}

static void cser_device_release(struct device *dev)
{
	kfree(container_of(dev, struct f_cdev, dev));
}

static void cser_free_inst(struct usb_function_instance *fi)
{
	struct f_cdev *port = inst_to_port(fi);

	scoped_guard(spinlock_irq, &port->lock)
		port->removed = true;
	wake_up_all(&port->wait);
	if (port->registered) {
		cdev_device_del(&port->cdev, &port->dev);
		ida_free(&cser_minors, port->port_num);
	}
	put_device(&port->dev);
}

static struct usb_function_instance *cser_alloc_inst(void)
{
	struct f_cdev *port;

	port = kzalloc_obj(*port);
	if (!port)
		return ERR_PTR(-ENOMEM);

	mutex_init(&port->io_lock);
	spin_lock_init(&port->error_lock);
	INIT_LIST_HEAD(&port->errors);
	INIT_WORK(&port->error_work, cser_error_work);
	spin_lock_init(&port->lock);
	init_waitqueue_head(&port->wait);
	INIT_LIST_HEAD(&port->read_pool);
	INIT_LIST_HEAD(&port->read_queued);
	INIT_LIST_HEAD(&port->write_pool);
	INIT_LIST_HEAD(&port->write_pending);
	device_initialize(&port->dev);
	port->dev.class = &cser_class;
	port->dev.release = cser_device_release;
	port->instance.free_func_inst = cser_free_inst;
	port->instance.set_inst_name = cser_set_inst_name;
	config_group_init_type_name(&port->instance.group, "", &cser_func_type);
	return &port->instance;
}

static void cser_free_func(struct usb_function *f)
{
	func_to_port(f)->linked = false;
}

static struct usb_function *cser_alloc(struct usb_function_instance *fi)
{
	struct f_cdev *port = inst_to_port(fi);
	struct usb_function *f = &port->func;

	if (!port->registered)
		return ERR_PTR(-ENODEV);
	if (port->linked)
		return ERR_PTR(-EBUSY);
	port->linked = true;
	f->name = "cser";
	f->bind = cser_bind;
	f->unbind = cser_unbind;
	f->set_alt = cser_set_alt;
	f->disable = cser_disable;
	f->setup = cser_setup;
	f->get_status = cser_get_status;
	f->free_func = cser_free_func;
	f->resume = cser_resume;
	f->suspend = cser_suspend;
	return f;
}

DECLARE_USB_FUNCTION(cser, cser_alloc_inst, cser_alloc);

static int __init cser_init(void)
{
	int ret;

	ret = alloc_chrdev_region(&cser_devt, 0, NUM_INSTANCE, MODULE_NAME);
	if (ret)
		return ret;
	ret = class_register(&cser_class);
	if (ret)
		goto free_region;
	ret = usb_function_register(&cserusb_func);
	if (!ret)
		return 0;
	class_unregister(&cser_class);
free_region:
	unregister_chrdev_region(cser_devt, NUM_INSTANCE);
	return ret;
}
module_init(cser_init);

static void __exit cser_exit(void)
{
	usb_function_unregister(&cserusb_func);
	class_unregister(&cser_class);
	unregister_chrdev_region(cser_devt, NUM_INSTANCE);
	ida_destroy(&cser_minors);
}
module_exit(cser_exit);

MODULE_DESCRIPTION("Qualcomm USB serial character device");
MODULE_LICENSE("GPL");
