// SPDX-License-Identifier: GPL-2.0-only
/*
 * SM8150 legacy QSEECOM session ABI for the preloaded Keymaster app.
 *
 * The UAPI follows the Qualcomm Android QSEECOM driver.
 * Copyright (c) 2012-2020, The Linux Foundation. All rights reserved.
 */

#include <linux/dma-buf.h>
#include <linux/dma-heap.h>
#include <linux/dma-mapping.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/fs.h>
#include <linux/kref.h>
#include <linux/list.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/scatterlist.h>
#include <linux/sched/mm.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <uapi/linux/qseecom.h>

#include "qcom_scm.h"

#define QSEOS_ABI_VERSION	0x14
#define KEYMASTER_NAME		"keymaster64"
#define QSEECOM_DEREGISTER_RETRIES	10

static struct device *qseecom_dev;
static bool qseecom_active;
static bool qseecom_whitelist;

/* Serialize complete firmware calls and protect the registered listeners. */
static DEFINE_MUTEX(qseecom_transport_lock);
static LIST_HEAD(qseecom_listeners);
static DECLARE_WAIT_QUEUE_HEAD(qseecom_listener_wait);
static struct dma_buf *qseecom_stalled_buffer;

struct qseecom_buffer {
	struct dma_buf *dmabuf;
	struct dma_buf_attachment *attachment;
	struct sg_table *sgt;
	unsigned long user_base;
	u32 size;
};

enum qseecom_listener_state {
	QSEECOM_LISTENER_IDLE,
	QSEECOM_LISTENER_READY,
	QSEECOM_LISTENER_RECEIVED,
	QSEECOM_LISTENER_REPLIED,
	QSEECOM_LISTENER_CLOSED,
};

struct qseecom_listener {
	struct kref refcount;
	struct list_head node;
	struct qseecom_buffer buffer;
	struct mutex lock; /* Protects the listener request state. */
	struct delayed_work deregister;
	enum qseecom_listener_state state;
	unsigned int retries;
	u32 id;
};

struct qseecom_session {
	struct mutex lock; /* Serializes session ioctls. */
	struct mm_struct *mm;
	struct qseecom_buffer buffer;
	struct qseecom_listener *listener;
	u32 app_id;
	bool closed;
};

static bool qseecom_transport_ready(void)
{
	lockdep_assert_held(&qseecom_transport_lock);

	return READ_ONCE(qseecom_active) && !qseecom_stalled_buffer;
}

static void qseecom_put_buffer(struct qseecom_buffer *buffer)
{
	if (!buffer->dmabuf)
		return;

	dma_buf_unmap_attachment_unlocked(buffer->attachment, buffer->sgt,
					  DMA_BIDIRECTIONAL);
	dma_buf_detach(buffer->dmabuf, buffer->attachment);
	dma_buf_put(buffer->dmabuf);
	buffer->dmabuf = NULL;
}

static void qseecom_close_app(struct qseecom_session *session)
{
	/* Keymaster belongs to the bootloader and remains loaded in QSEE. */
	qseecom_put_buffer(&session->buffer);
	session->closed = true;
}

static int qseecom_query_app(struct qseecom_session *session, void __user *arg)
{
	struct qseecom_load_query query;
	u32 app_id;
	int ret;

	if (session->app_id || session->listener)
		return -EBUSY;
	if (copy_from_user(&query, arg, sizeof(query)))
		return -EFAULT;
	if (strncmp(query.app_name, KEYMASTER_NAME, sizeof(KEYMASTER_NAME)))
		return -EOPNOTSUPP;

	guard(mutex)(&qseecom_transport_lock);
	if (!qseecom_transport_ready())
		return -ESHUTDOWN;

	ret = qcom_scm_qseecom_app_get_id(KEYMASTER_NAME, &app_id);
	if (ret == -ENOENT)
		return 0;
	if (ret)
		return ret;
	if (!app_id)
		return -EPROTO;

	query.app_id = app_id;
	/* The legacy query reports an unknown class for bootloader apps. */
	query.app_arch = 0;
	if (copy_to_user(arg, &query, sizeof(query)))
		return -EFAULT;

	session->app_id = app_id;
	return -EEXIST;
}

static bool qseecom_buffer_mapped(struct mm_struct *mm, struct dma_buf *dmabuf,
				  unsigned long base, u32 size)
{
	struct vm_area_struct *vma;
	bool matches;

	mmap_read_lock(mm);
	vma = vma_lookup(mm, base);
	matches = vma && vma->vm_start == base && vma->vm_file == dmabuf->file &&
		  !vma->vm_pgoff && (vma->vm_flags & VM_SHARED) &&
		  (vma->vm_flags & VM_WRITE) && vma->vm_end - vma->vm_start >= size;
	mmap_read_unlock(mm);
	return matches;
}

static int qseecom_get_buffer(struct mm_struct *mm, int fd,
			      unsigned long base, u32 size, struct qseecom_buffer *buffer)
{
	struct dma_buf_attachment *attachment;
	struct dma_buf *dmabuf;
	struct sg_table *sgt;
	int ret;

	if (!base || !size || !access_ok((void __user *)base, size))
		return -EFAULT;

	dmabuf = dma_buf_get(fd);
	if (IS_ERR(dmabuf))
		return PTR_ERR(dmabuf);
	if (!qcom_ion_buffer_is_qseecom(dmabuf) || size > dmabuf->size ||
	    !qseecom_buffer_mapped(mm, dmabuf, base, size)) {
		ret = -EINVAL;
		goto put_buffer;
	}

	attachment = dma_buf_attach(dmabuf, qseecom_dev);
	if (IS_ERR(attachment)) {
		ret = PTR_ERR(attachment);
		goto put_buffer;
	}
	sgt = dma_buf_map_attachment_unlocked(attachment, DMA_BIDIRECTIONAL);
	if (IS_ERR(sgt)) {
		ret = PTR_ERR(sgt);
		goto detach;
	}

	/* The secure OS consumes host physical addresses without an IOMMU. */
	if (sgt->nents != 1 || sg_dma_len(sgt->sgl) != dmabuf->size ||
	    sg_dma_address(sgt->sgl) != sg_phys(sgt->sgl)) {
		ret = -ERANGE;
		goto unmap;
	}

	buffer->dmabuf = dmabuf;
	buffer->attachment = attachment;
	buffer->sgt = sgt;
	buffer->user_base = base;
	buffer->size = size;
	return 0;

unmap:
	dma_buf_unmap_attachment_unlocked(attachment, sgt, DMA_BIDIRECTIONAL);
detach:
	dma_buf_detach(dmabuf, attachment);
put_buffer:
	dma_buf_put(dmabuf);
	return ret;
}

static int qseecom_bind_buffer(struct qseecom_session *session, void __user *arg)
{
	struct qseecom_set_mem req;

	if (!session->app_id || session->buffer.dmabuf)
		return -EINVAL;
	if (copy_from_user(&req, arg, sizeof(req)))
		return -EFAULT;

	guard(mutex)(&qseecom_transport_lock);
	if (!qseecom_transport_ready())
		return -ESHUTDOWN;

	return qseecom_get_buffer(session->mm, req.ifd_data_fd, req.virt_sb_base,
				  req.sb_len, &session->buffer);
}

static struct qseecom_listener *qseecom_find_listener(u32 id)
{
	struct qseecom_listener *listener;

	lockdep_assert_held(&qseecom_transport_lock);
	list_for_each_entry(listener, &qseecom_listeners, node)
		if (listener->id == id)
			return listener;

	return NULL;
}

static bool qseecom_listener_allowed(u32 id)
{
	/* Listener IDs passed by the OxygenOS 21.P.43 qseecomd. */
	switch (id) {
	case 0x000a:	/* File system */
	case 0x000b:	/* Time */
	case 0x1100:	/* GP cancellation */
	case 0x2000:	/* RPMB */
	case 0x3000:	/* SSD */
	case 0x7000:	/* GP file system */
	case 0x9000:	/* Interrupts */
	case 0xb000:	/* Secure processor */
	case 0xc000:	/* Output protection */
		return true;
	}
	return false;
}

static void qseecom_free_listener(struct kref *refcount)
{
	struct qseecom_listener *listener =
		container_of(refcount, struct qseecom_listener, refcount);

	qseecom_put_buffer(&listener->buffer);
	kfree(listener);
}

static void qseecom_deregister_listener(struct work_struct *work)
{
	struct qseecom_listener *listener =
		container_of(to_delayed_work(work), struct qseecom_listener, deregister);
	int ret;

	guard(mutex)(&qseecom_transport_lock);
	if (!qseecom_transport_ready())
		return;

	ret = qcom_scm_qseecom_legacy_deregister(listener->id);
	if (!ret) {
		list_del(&listener->node);
		kref_put(&listener->refcount, qseecom_free_listener);
		return;
	}

	if ((ret == -EBUSY || ret == -EAGAIN) &&
	    listener->retries < QSEECOM_DEREGISTER_RETRIES) {
		listener->retries++;
		mod_delayed_work(system_wq, &listener->deregister, HZ / 2);
		return;
	}

	/* Firmware may still hold the address. Preserve its allocation. */
	dev_err(qseecom_dev, "cannot release listener %#x: %pe\n",
		listener->id, ERR_PTR(ret));
}

static int qseecom_register_listener(struct qseecom_session *session, void __user *arg)
{
	struct qseecom_register_listener req;
	struct qseecom_listener *listener;
	bool pending;
	int ret;

	if (session->app_id || session->listener)
		return -EINVAL;
	if (copy_from_user(&req, arg, sizeof(req)))
		return -EFAULT;
	if (!qseecom_listener_allowed(req.listener_id))
		return -EINVAL;

	guard(mutex)(&qseecom_transport_lock);
	if (!qseecom_transport_ready())
		return -ESHUTDOWN;
	if (qseecom_find_listener(req.listener_id))
		return -EBUSY;

	listener = kzalloc_obj(*listener);
	if (!listener)
		return -ENOMEM;

	listener->id = req.listener_id;
	kref_init(&listener->refcount);
	mutex_init(&listener->lock);
	INIT_DELAYED_WORK(&listener->deregister, qseecom_deregister_listener);
	ret = qseecom_get_buffer(session->mm, req.ifd_data_fd, req.virt_sb_base,
				 req.sb_size, &listener->buffer);
	if (ret)
		goto put_listener;

	/* The legacy firmware ABI receives the full mapped scatterlist length. */
	ret = qcom_scm_qseecom_legacy_register(listener->id,
					       sg_dma_address(listener->buffer.sgt->sgl),
					       listener->buffer.sgt->sgl->length, &pending);
	if (pending) {
		get_dma_buf(listener->buffer.dmabuf);
		qseecom_stalled_buffer = listener->buffer.dmabuf;
		dev_err(qseecom_dev, "unfinished listener registration %#x\n", listener->id);
	}
	if (ret)
		goto put_listener;

	kref_get(&listener->refcount);
	list_add_tail(&listener->node, &qseecom_listeners);
	session->listener = listener;
	return 0;

put_listener:
	kref_put(&listener->refcount, qseecom_free_listener);
	return ret;
}

static int qseecom_close_listener(struct qseecom_session *session)
{
	struct qseecom_listener *listener = session->listener;

	if (!listener)
		return -EINVAL;

	scoped_guard(mutex, &listener->lock)
		WRITE_ONCE(listener->state, QSEECOM_LISTENER_CLOSED);
	wake_up_all(&qseecom_listener_wait);

	/* The registry holds the buffer until secure deregistration completes. */
	mod_delayed_work(system_wq, &listener->deregister, 0);
	session->listener = NULL;
	session->closed = true;
	kref_put(&listener->refcount, qseecom_free_listener);
	return 0;
}

static int qseecom_dispatch_listener(u32 id)
{
	struct qseecom_listener *listener = qseecom_find_listener(id);
	int ret;

	if (!listener)
		return -ENODATA;

	scoped_guard(mutex, &listener->lock) {
		if (listener->state != QSEECOM_LISTENER_IDLE)
			return -ESHUTDOWN;
		WRITE_ONCE(listener->state, QSEECOM_LISTENER_READY);
	}
	wake_up_all(&qseecom_listener_wait);

	ret = wait_event_killable(qseecom_listener_wait,
				  !READ_ONCE(qseecom_active) ||
				  READ_ONCE(listener->state) == QSEECOM_LISTENER_REPLIED ||
				  READ_ONCE(listener->state) == QSEECOM_LISTENER_CLOSED);
	guard(mutex)(&listener->lock);
	if (READ_ONCE(qseecom_active) && listener->state == QSEECOM_LISTENER_REPLIED) {
		WRITE_ONCE(listener->state, QSEECOM_LISTENER_IDLE);
		return 0;
	}

	WRITE_ONCE(listener->state, QSEECOM_LISTENER_CLOSED);
	wake_up_all(&qseecom_listener_wait);
	return ret ? -EINTR : -ESHUTDOWN;
}

static bool qseecom_listener_ready(struct qseecom_listener *listener)
{
	enum qseecom_listener_state state = READ_ONCE(listener->state);

	return state == QSEECOM_LISTENER_READY || state == QSEECOM_LISTENER_CLOSED;
}

static int qseecom_receive_request(struct qseecom_session *session)
{
	struct qseecom_listener *listener;
	int ret;

	scoped_guard(mutex, &session->lock) {
		listener = session->listener;
		if (!listener)
			return -EINVAL;
		kref_get(&listener->refcount);
	}

	for (;;) {
		ret = wait_event_interruptible(qseecom_listener_wait,
					       !READ_ONCE(qseecom_active) ||
					       qseecom_listener_ready(listener));
		if (ret)
			break;

		guard(mutex)(&listener->lock);
		if (!READ_ONCE(qseecom_active) || listener->state == QSEECOM_LISTENER_CLOSED) {
			ret = -ESHUTDOWN;
			break;
		}
		if (listener->state == QSEECOM_LISTENER_READY) {
			WRITE_ONCE(listener->state, QSEECOM_LISTENER_RECEIVED);
			break;
		}
	}

	kref_put(&listener->refcount, qseecom_free_listener);
	return ret;
}

static int qseecom_reply_listener(struct qseecom_session *session)
{
	struct qseecom_listener *listener = session->listener;

	if (!listener)
		return -EINVAL;

	guard(mutex)(&listener->lock);
	if (listener->state != QSEECOM_LISTENER_RECEIVED)
		return -EINVAL;

	dma_wmb();
	WRITE_ONCE(listener->state, QSEECOM_LISTENER_REPLIED);
	wake_up_all(&qseecom_listener_wait);
	return 0;
}

static int qseecom_command_offsets(const struct qseecom_buffer *buffer,
				   const struct qseecom_send_cmd *req,
				   unsigned long *cmd, unsigned long *rsp)
{
	if (req->cmd_req_buf < buffer->user_base || req->resp_buf < buffer->user_base)
		return -EINVAL;

	*cmd = req->cmd_req_buf - buffer->user_base;
	*rsp = req->resp_buf - buffer->user_base;
	if (!req->cmd_req_len || *cmd >= buffer->size || *rsp >= buffer->size ||
	    req->cmd_req_len > buffer->size - *cmd ||
	    req->resp_len > buffer->size - *rsp ||
	    req->resp_len > buffer->size - req->cmd_req_len)
		return -EINVAL;

	return 0;
}

static int qseecom_send_cmd(struct qseecom_session *session, void __user *arg)
{
	struct qseecom_buffer *buffer = &session->buffer;
	struct qseecom_send_cmd req;
	unsigned long cmd_offset;
	unsigned long rsp_offset;
	phys_addr_t phys;
	bool pending;
	int ret;

	if (!session->app_id || !buffer->dmabuf)
		return -EINVAL;
	if (copy_from_user(&req, arg, sizeof(req)))
		return -EFAULT;
	ret = qseecom_command_offsets(buffer, &req, &cmd_offset, &rsp_offset);
	if (ret)
		return ret;
	if (!qseecom_buffer_mapped(session->mm, buffer->dmabuf,
				   buffer->user_base, buffer->size))
		return -EFAULT;

	guard(mutex)(&qseecom_transport_lock);
	if (!qseecom_transport_ready())
		return -ESHUTDOWN;

	phys = sg_dma_address(buffer->sgt->sgl);
	ret = qcom_scm_qseecom_legacy_send(session->app_id, phys + cmd_offset,
					   req.cmd_req_len, phys + rsp_offset, req.resp_len,
					   qseecom_whitelist, qseecom_dispatch_listener,
					   &pending);
	if (pending) {
		/* An unfinished call may still access this shared allocation. */
		get_dma_buf(buffer->dmabuf);
		qseecom_stalled_buffer = buffer->dmabuf;
		dev_err(qseecom_dev, "unfinished Keymaster command: %pe\n", ERR_PTR(ret));
	}
	return ret;
}

static long qseecom_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct qseecom_session *session = file->private_data;
	void __user *argp = (void __user *)arg;

	if (session->mm != current->mm)
		return -EPERM;
	if (!READ_ONCE(qseecom_active))
		return -ESHUTDOWN;
	if (cmd == QSEECOM_IOCTL_RECEIVE_REQ)
		return qseecom_receive_request(session);

	guard(mutex)(&session->lock);
	if (session->closed)
		return -EINVAL;

	switch (cmd) {
	case QSEECOM_IOCTL_REGISTER_LISTENER_REQ:
		return qseecom_register_listener(session, argp);
	case QSEECOM_IOCTL_UNREGISTER_LISTENER_REQ:
		return qseecom_close_listener(session);
	case QSEECOM_IOCTL_SEND_CMD_REQ:
		return qseecom_send_cmd(session, argp);
	case QSEECOM_IOCTL_SEND_RESP_REQ:
		return qseecom_reply_listener(session);
	case QSEECOM_IOCTL_GET_QSEOS_VERSION_REQ:
		return put_user(QSEOS_ABI_VERSION, (u32 __user *)argp);
	case QSEECOM_IOCTL_APP_LOADED_QUERY_REQ:
		return qseecom_query_app(session, argp);
	case QSEECOM_IOCTL_SET_MEM_PARAM_REQ:
		return qseecom_bind_buffer(session, argp);
	case QSEECOM_IOCTL_UNLOAD_APP_REQ:
		if (session->listener)
			return -EINVAL;
		qseecom_close_app(session);
		return 0;
	default:
		return -ENOTTY;
	}
}

static int qseecom_open(struct inode *inode, struct file *file)
{
	struct qseecom_session *session;

	if (!READ_ONCE(qseecom_active))
		return -ENODEV;

	if (!current->mm || !(file->f_mode & FMODE_READ) ||
	    !(file->f_mode & FMODE_WRITE))
		return -EINVAL;

	session = kzalloc_obj(*session);
	if (!session)
		return -ENOMEM;

	mutex_init(&session->lock);
	session->mm = current->mm;
	mmgrab(session->mm);
	file->private_data = session;
	return nonseekable_open(inode, file);
}

static int qseecom_release(struct inode *inode, struct file *file)
{
	struct qseecom_session *session = file->private_data;

	if (session->listener)
		qseecom_close_listener(session);
	else
		qseecom_close_app(session);
	mmdrop(session->mm);
	kfree(session);
	return 0;
}

static const struct file_operations qseecom_fops = {
	.owner = THIS_MODULE,
	.open = qseecom_open,
	.unlocked_ioctl = qseecom_ioctl,
	.release = qseecom_release,
};

static struct miscdevice qseecom_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "qseecom",
	.fops = &qseecom_fops,
};

static int qseecom_verify_firmware(void)
{
	u32 version, app_id;
	int ret;

	ret = qcom_scm_qseecom_get_version(&version);
	if (ret)
		return ret;
	if (!version)
		return -ENODEV;

	ret = qcom_scm_qseecom_app_get_id(KEYMASTER_NAME, &app_id);
	if (ret)
		return ret;

	return app_id ? 0 : -EPROTO;
}

static int qseecom_legacy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	int ret;

	if (!of_machine_is_compatible("oneplus,guacamole"))
		return -ENODEV;
	if (!qcom_scm_is_available())
		return dev_err_probe(dev, -EPROBE_DEFER, "waiting for Qualcomm SCM\n");
	if (device_iommu_mapped(dev))
		return dev_err_probe(dev, -EINVAL, "QSEE requires direct physical DMA\n");

	guard(mutex)(&qseecom_transport_lock);
	if (qseecom_dev)
		return -EBUSY;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	ret = qseecom_verify_firmware();
	if (ret)
		return dev_err_probe(dev, ret, "preloaded Keymaster is unavailable\n");

	qseecom_whitelist = qcom_scm_qseecom_legacy_whitelist();
	qseecom_dev = get_device(dev);
	qseecom_misc.parent = dev;
	WRITE_ONCE(qseecom_active, true);
	ret = misc_register(&qseecom_misc);
	if (ret) {
		WRITE_ONCE(qseecom_active, false);
		qseecom_misc.parent = NULL;
		qseecom_dev = NULL;
		put_device(dev);
	}

	return ret;
}

static void qseecom_legacy_remove(struct platform_device *pdev)
{
	WRITE_ONCE(qseecom_active, false);
	wake_up_all(&qseecom_listener_wait);
	misc_deregister(&qseecom_misc);

	/*
	 * Drain in-flight SCM calls. The device and unreleased firmware
	 * allocations stay pinned until reboot.
	 */
	scoped_guard(mutex, &qseecom_transport_lock)
		qseecom_misc.parent = NULL;
}

static const struct of_device_id qseecom_legacy_of_match[2] = {
	{ .compatible = "qcom,sm8150-qseecom" },
};

static struct platform_driver qseecom_legacy_driver = {
	.probe = qseecom_legacy_probe,
	.remove = qseecom_legacy_remove,
	.driver = {
		.name = "qcom-sm8150-qseecom",
		.of_match_table = qseecom_legacy_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(qseecom_legacy_driver);

MODULE_IMPORT_NS("DMA_BUF");
