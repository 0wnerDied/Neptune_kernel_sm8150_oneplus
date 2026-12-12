// SPDX-License-Identifier: GPL-2.0-only
/*
 * SM8150 legacy QSEECOM session ABI for Keymaster and Widevine.
 *
 * The UAPI follows the Qualcomm Android QSEECOM driver.
 * Copyright (c) 2012-2020, The Linux Foundation. All rights reserved.
 */

#include <linux/bits.h>
#include <linux/compat.h>
#include <linux/ctype.h>
#include <linux/dma-buf.h>
#include <linux/dma-buf/ion-cdsp.h>
#include <linux/dma-buf/qcom_secure_buffer.h>
#include <linux/dma-heap.h>
#include <linux/dma-mapping.h>
#include <linux/elf.h>
#include <linux/firmware.h>
#include <linux/firmware/qcom/qcom_qseecom.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/fs.h>
#include <linux/iosys-map.h>
#include <linux/kref.h>
#include <linux/list.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/oneplus/guacamole.h>
#include <linux/platform_device.h>
#include <linux/scatterlist.h>
#include <linux/sched/mm.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <uapi/linux/qseecom.h>

#include "qcom_scm.h"

#define QSEOS_ABI_VERSION	0x14
#define KEYMASTER_NAME		"keymaster64"
#define CMNLIB32_NAME		"cmnlib"
#define CMNLIB64_NAME		"cmnlib64"
#define QSEECOM_MAX_FW_PARTS	100
#define QSEECOM_MAX_FW_SIZE	SZ_16M
#define QSEECOM_DEREGISTER_RETRIES	10
#define QSEECOM_SG_MAX_SEGMENTS	4096
#define QSEECOM_MODFD_CACHE_MAX	SZ_64K
#define QSEECOM_SG_OFFSET_MASK	GENMASK(29, 0)
#define QSEECOM_SG_64BIT	BIT(30)
#define QSEECOM_SG_CONTIGUOUS	BIT(31)

static_assert(offsetof(struct qseecom_send_modfd_cmd, ifd_data) == 28);
static_assert(sizeof(struct qseecom_send_modfd_cmd) == 64);
static_assert(sizeof(struct qseecom_send_modfd_listener_resp) == 48);
static_assert(sizeof(struct qseecom_load_img) == 84);

static struct device *qseecom_dev;
static bool qseecom_active;
static bool qseecom_whitelist;
static bool qseecom_rmem_init;

/* Serialize complete firmware calls and protect listeners and apps. */
static DEFINE_MUTEX(qseecom_transport_lock);
static DEFINE_SPINLOCK(qseecom_listeners_lock);
static LIST_HEAD(qseecom_listeners);
static LIST_HEAD(qseecom_apps);
static struct dma_buf *qseecom_stalled_buffer;
static void *qseecom_stalled_image;
static bool qseecom_stalled_teardown;
static bool qseecom_cmnlib32_loaded;
static bool qseecom_cmnlib64_loaded;

struct qseecom_loaded_app {
	struct list_head node;
	char name[QSEECOM_MAX_APP_NAME];
	u32 app_id;
	u32 arch;
	unsigned long users;
	bool owned;
};

struct qseecom_buffer {
	struct dma_buf *dmabuf;
	struct dma_buf_attachment *attachment;
	struct sg_table *sgt;
	struct iosys_map vmap;
	unsigned long user_base;
	u32 size;
	bool vmapped;
};

struct qseecom_modfd_buffer {
	struct qseecom_buffer buffer;
	const struct sg_table *sgt;
	u32 offset;
	u32 size;
};

struct qseecom_modfd_call {
	struct qseecom_modfd_buffer buffers[QSEECOM_MAX_ION_FD];
	struct qcom_qseecom_sg_info sg_info[QSEECOM_MAX_ION_FD];
	void *data;
	dma_addr_t dma;
	size_t size;
};

static struct qseecom_modfd_call *qseecom_modfd_cache;
static struct qseecom_modfd_call *qseecom_stalled_modfd;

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
	struct qseecom_buffer reply_buffers[QSEECOM_MAX_ION_FD];
	struct qcom_qseecom_sg_info reply_sg_info[QSEECOM_MAX_ION_FD];
	struct mutex lock; /* Protects the listener request state. */
	wait_queue_head_t wait;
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
	struct qseecom_loaded_app *app;
	u32 app_id;
	bool closed;
};

static bool qseecom_transport_ready(void)
{
	lockdep_assert_held(&qseecom_transport_lock);

	return READ_ONCE(qseecom_active) && !qseecom_stalled_buffer &&
	       !qseecom_stalled_modfd && !qseecom_stalled_image &&
	       !qseecom_stalled_teardown;
}

static int qseecom_buffer_vmap(struct qseecom_buffer *buffer)
{
	int ret;

	if (buffer->vmapped)
		return 0;

	ret = dma_buf_vmap_unlocked(buffer->dmabuf, &buffer->vmap);
	if (!ret)
		buffer->vmapped = true;
	return ret;
}

static void qseecom_put_buffer(struct qseecom_buffer *buffer)
{
	if (!buffer->dmabuf)
		return;

	if (buffer->vmapped) {
		dma_buf_vunmap_unlocked(buffer->dmabuf, &buffer->vmap);
		buffer->vmapped = false;
	}
	if (buffer->attachment) {
		dma_buf_unmap_attachment_unlocked(buffer->attachment, buffer->sgt,
						  DMA_BIDIRECTIONAL);
		dma_buf_detach(buffer->dmabuf, buffer->attachment);
		buffer->attachment = NULL;
		buffer->sgt = NULL;
	}
	dma_buf_put(buffer->dmabuf);
	buffer->dmabuf = NULL;
}

static bool qseecom_valid_app_name(const char *raw, char *out)
{
	size_t len, i;

	len = strnlen(raw, QSEECOM_MAX_APP_NAME);
	if (!len || len == QSEECOM_MAX_APP_NAME)
		return false;
	if (!strcmp(raw, ".") || !strcmp(raw, ".."))
		return false;

	for (i = 0; i < len; i++) {
		unsigned char c = raw[i];

		if (!isalnum(c) && c != '_' && c != '-' && c != '.')
			return false;
	}

	memcpy(out, raw, len);
	out[len] = '\0';
	return true;
}

static struct qseecom_loaded_app *qseecom_find_app_by_id(u32 app_id)
{
	struct qseecom_loaded_app *app;

	lockdep_assert_held(&qseecom_transport_lock);
	list_for_each_entry(app, &qseecom_apps, node)
		if (app->app_id == app_id)
			return app;

	return NULL;
}

static int qseecom_bind_app_locked(struct qseecom_session *session,
				   const char *name, u32 app_id, u32 arch,
				   bool owned)
{
	struct qseecom_loaded_app *app;

	lockdep_assert_held(&qseecom_transport_lock);
	app = qseecom_find_app_by_id(app_id);
	if (!app) {
		app = kzalloc_obj(*app);
		if (!app)
			return -ENOMEM;
		strscpy(app->name, name);
		app->app_id = app_id;
		app->arch = arch;
		app->owned = owned;
		list_add_tail(&app->node, &qseecom_apps);
	} else {
		if (!app->arch && arch)
			app->arch = arch;
		app->owned |= owned;
	}

	app->users++;
	session->app = app;
	session->app_id = app_id;
	return 0;
}

static int qseecom_query_app(struct qseecom_session *session, void __user *arg)
{
	struct qseecom_load_query query;
	struct qseecom_loaded_app *app;
	char name[QSEECOM_MAX_APP_NAME];
	u32 app_id, arch;
	int ret;

	if (session->app_id || session->listener)
		return -EBUSY;
	if (copy_from_user(&query, arg, sizeof(query)))
		return -EFAULT;
	if (!qseecom_valid_app_name(query.app_name, name))
		return -EINVAL;

	guard(mutex)(&qseecom_transport_lock);
	if (!qseecom_transport_ready())
		return -ESHUTDOWN;

	ret = qcom_scm_qseecom_app_get_id(name, &app_id);
	if (ret == -ENOENT)
		return 0;
	if (ret)
		return ret;
	if (!app_id)
		return -EPROTO;

	app = qseecom_find_app_by_id(app_id);
	if (app && app->arch)
		arch = app->arch;
	else if (!strcmp(name, KEYMASTER_NAME))
		arch = 0;
	else
		arch = ELFCLASS64;

	query.app_id = app_id;
	query.app_arch = arch;
	if (copy_to_user(arg, &query, sizeof(query)))
		return -EFAULT;

	ret = qseecom_bind_app_locked(session, name, app_id, arch, false);
	if (ret)
		return ret;

	return -EEXIST;
}

static bool qseecom_vma_matches(const struct vm_area_struct *vma,
				const struct dma_buf *dmabuf,
				unsigned long base, u32 size)
{
	return vma && vma->vm_start == base && vma->vm_file == dmabuf->file &&
	       !vma->vm_pgoff && (vma->vm_flags & VM_SHARED) &&
	       (vma->vm_flags & VM_WRITE) && vma->vm_end - vma->vm_start >= size;
}

static bool qseecom_buffer_mapped(struct mm_struct *mm, struct dma_buf *dmabuf,
				  unsigned long base, u32 size)
{
	struct vm_area_struct *vma;
	bool matches;

	vma = lock_vma_under_rcu(mm, base);
	if (vma) {
		matches = qseecom_vma_matches(vma, dmabuf, base, size);
		vma_end_read(vma);
		return matches;
	}

	mmap_read_lock(mm);
	vma = vma_lookup(mm, base);
	matches = qseecom_vma_matches(vma, dmabuf, base, size);
	mmap_read_unlock(mm);
	return matches;
}

static int qseecom_attach_sg_buffer(struct dma_buf *dmabuf,
				    struct qseecom_buffer *buffer,
				    bool require_contiguous)
{
	struct dma_buf_attachment *attachment;
	struct sg_table *sgt;
	struct scatterlist *sg;
	unsigned int i;
	size_t total = 0;
	int ret;

	attachment = dma_buf_attach(dmabuf, qseecom_dev);
	if (IS_ERR(attachment))
		return PTR_ERR(attachment);
	sgt = dma_buf_map_attachment_unlocked(attachment, DMA_BIDIRECTIONAL);
	if (IS_ERR(sgt)) {
		ret = PTR_ERR(sgt);
		goto detach;
	}

	/* The secure OS consumes host physical addresses without an IOMMU. */
	if (!sgt->nents || (require_contiguous && sgt->nents != 1)) {
		ret = -ERANGE;
		goto unmap;
	}
	for_each_sgtable_dma_sg(sgt, sg, i) {
		if (!sg_dma_len(sg) || sg_dma_address(sg) != sg_phys(sg)) {
			ret = -ERANGE;
			goto unmap;
		}
		total += sg_dma_len(sg);
	}
	if (require_contiguous && total != dmabuf->size) {
		ret = -ERANGE;
		goto unmap;
	}

	buffer->dmabuf = dmabuf;
	buffer->attachment = attachment;
	buffer->sgt = sgt;
	return 0;

unmap:
	dma_buf_unmap_attachment_unlocked(attachment, sgt, DMA_BIDIRECTIONAL);
detach:
	dma_buf_detach(dmabuf, attachment);
	return ret;
}

static int qseecom_attach_buffer(struct dma_buf *dmabuf, struct qseecom_buffer *buffer)
{
	return qseecom_attach_sg_buffer(dmabuf, buffer, true);
}

static int qseecom_get_buffer(struct mm_struct *mm, int fd,
			      unsigned long base, u32 size, struct qseecom_buffer *buffer)
{
	struct dma_buf *dmabuf;
	int ret = -EINVAL;

	if (!base || !size || !access_ok((void __user *)base, size))
		return -EFAULT;

	dmabuf = dma_buf_get(fd);
	if (IS_ERR(dmabuf))
		return PTR_ERR(dmabuf);
	if (qcom_ion_buffer_is_qseecom(dmabuf) && size <= dmabuf->size &&
	    qseecom_buffer_mapped(mm, dmabuf, base, size))
		ret = qseecom_attach_buffer(dmabuf, buffer);
	if (ret) {
		dma_buf_put(dmabuf);
		return ret;
	}

	buffer->user_base = base;
	buffer->size = size;
	return 0;
}

static int qseecom_bind_buffer_req(struct qseecom_session *session,
				   const struct qseecom_set_mem *req)
{
	struct qseecom_buffer buffer = {};
	int ret;

	if (!session->app_id || session->buffer.dmabuf)
		return -EINVAL;
	if (!READ_ONCE(qseecom_active))
		return -ESHUTDOWN;

	ret = qseecom_get_buffer(session->mm, req->ifd_data_fd, req->virt_sb_base,
				 req->sb_len, &buffer);
	if (ret)
		return ret;

	scoped_guard(mutex, &qseecom_transport_lock) {
		if (qseecom_transport_ready()) {
			session->buffer = buffer;
			return 0;
		}
	}

	qseecom_put_buffer(&buffer);
	return -ESHUTDOWN;
}

static int qseecom_bind_buffer(struct qseecom_session *session, void __user *arg)
{
	struct qseecom_set_mem req;

	if (copy_from_user(&req, arg, sizeof(req)))
		return -EFAULT;

	return qseecom_bind_buffer_req(session, &req);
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
	/* Listener IDs registered by OxygenOS 11 and 12 qseecomd. */
	switch (id) {
	case 0x000a:	/* File system */
	case 0x000b:	/* Time */
	case 0x1100:	/* GP cancellation */
	case 0x2000:	/* RPMB */
	case 0x3000:	/* SSD */
	case 0x4000:	/* Secure UI */
	case 0x7000:	/* GP file system */
	case 0x9000:	/* Interrupts */
	case 0xb000:	/* Secure processor */
	case 0xc000:	/* Output protection */
		return true;
	}
	return false;
}

static void qseecom_put_listener_reply_buffers(struct qseecom_listener *listener)
{
	unsigned int i;

	for (i = 0; i < QSEECOM_MAX_ION_FD; i++)
		qseecom_put_buffer(&listener->reply_buffers[i]);
	memset(listener->reply_sg_info, 0, sizeof(listener->reply_sg_info));
}

static void qseecom_free_listener(struct kref *refcount)
{
	struct qseecom_listener *listener =
		container_of(refcount, struct qseecom_listener, refcount);

	qseecom_put_listener_reply_buffers(listener);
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
		scoped_guard(spinlock, &qseecom_listeners_lock)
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

static int qseecom_register_listener_req(struct qseecom_session *session,
					 const struct qseecom_register_listener *req)
{
	struct qseecom_listener *listener;
	bool pending;
	int ret;

	if (session->app_id || session->listener)
		return -EINVAL;
	if (!qseecom_listener_allowed(req->listener_id))
		return -EINVAL;

	guard(mutex)(&qseecom_transport_lock);
	if (!qseecom_transport_ready())
		return -ESHUTDOWN;
	if (qseecom_find_listener(req->listener_id))
		return -EBUSY;

	listener = kzalloc_obj(*listener);
	if (!listener)
		return -ENOMEM;

	listener->id = req->listener_id;
	kref_init(&listener->refcount);
	mutex_init(&listener->lock);
	init_waitqueue_head(&listener->wait);
	INIT_DELAYED_WORK(&listener->deregister, qseecom_deregister_listener);
	ret = qseecom_get_buffer(session->mm, req->ifd_data_fd, req->virt_sb_base,
				 req->sb_size, &listener->buffer);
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
	scoped_guard(spinlock, &qseecom_listeners_lock)
		list_add_tail(&listener->node, &qseecom_listeners);
	session->listener = listener;
	return 0;

put_listener:
	kref_put(&listener->refcount, qseecom_free_listener);
	return ret;
}

static int qseecom_register_listener(struct qseecom_session *session, void __user *arg)
{
	struct qseecom_register_listener req;

	if (copy_from_user(&req, arg, sizeof(req)))
		return -EFAULT;

	return qseecom_register_listener_req(session, &req);
}

static int qseecom_close_listener(struct qseecom_session *session)
{
	struct qseecom_listener *listener = session->listener;

	if (!listener)
		return -EINVAL;

	scoped_guard(mutex, &listener->lock)
		WRITE_ONCE(listener->state, QSEECOM_LISTENER_CLOSED);
	wake_up_all(&listener->wait);

	/* The registry holds the buffer until secure deregistration completes. */
	mod_delayed_work(system_wq, &listener->deregister, 0);
	session->listener = NULL;
	session->closed = true;
	kref_put(&listener->refcount, qseecom_free_listener);
	return 0;
}

static int qseecom_dispatch_listener(u32 id, struct qcom_qseecom_sg_info *sg_info)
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
	wake_up_all(&listener->wait);

	ret = wait_event_killable(listener->wait,
				  !READ_ONCE(qseecom_active) ||
				  READ_ONCE(listener->state) == QSEECOM_LISTENER_REPLIED ||
				  READ_ONCE(listener->state) == QSEECOM_LISTENER_CLOSED);
	guard(mutex)(&listener->lock);
	if (READ_ONCE(qseecom_active) && listener->state == QSEECOM_LISTENER_REPLIED) {
		if (sg_info)
			memcpy(sg_info, listener->reply_sg_info,
			       sizeof(listener->reply_sg_info));
		return 0;
	}

	qseecom_put_listener_reply_buffers(listener);
	WRITE_ONCE(listener->state, QSEECOM_LISTENER_CLOSED);
	wake_up_all(&listener->wait);
	return ret ? -EINTR : -ESHUTDOWN;
}

static void qseecom_complete_listener(u32 id, bool consumed)
{
	struct qseecom_listener *listener = qseecom_find_listener(id);

	guard(mutex)(&listener->lock);
	if (consumed) {
		qseecom_put_listener_reply_buffers(listener);
		if (listener->state != QSEECOM_LISTENER_CLOSED)
			WRITE_ONCE(listener->state, QSEECOM_LISTENER_IDLE);
	} else {
		/* The transport stays stalled while firmware may hold the buffers. */
		WRITE_ONCE(listener->state, QSEECOM_LISTENER_CLOSED);
		wake_up_all(&listener->wait);
	}
}

static const struct qcom_qseecom_listener_ops qseecom_listener_ops = {
	.dispatch = qseecom_dispatch_listener,
	.complete = qseecom_complete_listener,
};

int qcom_qseecom_process_listener_from_smcinvoke(u32 *result,
						 u64 *response_type,
						 unsigned int *data)
{
	bool pending;
	int ret;

	if (!result || !response_type || !data)
		return -EINVAL;

	guard(mutex)(&qseecom_transport_lock);
	if (!qseecom_transport_ready())
		return -ESHUTDOWN;

	ret = qcom_scm_qseecom_legacy_process_listener(qseecom_whitelist,
						       &qseecom_listener_ops,
						       result, response_type,
						       data, &pending);
	if (pending)
		qseecom_stalled_teardown = true;

	return ret;
}
EXPORT_SYMBOL_GPL(qcom_qseecom_process_listener_from_smcinvoke);

static int qseecom_unload_app_locked(struct qseecom_loaded_app *app)
{
	bool pending;
	int ret;

	lockdep_assert_held(&qseecom_transport_lock);
	ret = qcom_scm_qseecom_legacy_unload(app->app_id, qseecom_whitelist,
					     &qseecom_listener_ops, &pending);
	if (pending)
		qseecom_stalled_teardown = true;
	if (ret)
		dev_err(qseecom_dev, "cannot release TA %s (%u): %pe\n",
			app->name, app->app_id, ERR_PTR(ret));
	else
		app->owned = false;

	return ret;
}

static int qseecom_close_app(struct qseecom_session *session)
{
	int ret = 0;

	if (session->app) {
		guard(mutex)(&qseecom_transport_lock);
		struct qseecom_loaded_app *app = session->app;

		session->app = NULL;
		session->app_id = 0;
		app->users--;
		if (!app->users) {
			if (app->owned && qseecom_transport_ready()) {
				ret = qseecom_unload_app_locked(app);
				if (qseecom_stalled_teardown && session->buffer.dmabuf) {
					get_dma_buf(session->buffer.dmabuf);
					qseecom_stalled_buffer = session->buffer.dmabuf;
				}
			}
			list_del(&app->node);
			kfree(app);
		}
	}
	qseecom_put_buffer(&session->buffer);
	session->closed = true;
	return ret;
}

static int qseecom_validate_firmware_fd(const struct qseecom_load_img *req,
					const void *data)
{
	struct dma_buf *dmabuf;
	struct iosys_map map;
	int ret, end_ret;

	dmabuf = dma_buf_get(req->ifd_data_fd);
	if (IS_ERR(dmabuf))
		return PTR_ERR(dmabuf);
	if (req->img_len > dmabuf->size) {
		ret = -EINVAL;
		goto put_buffer;
	}

	ret = dma_buf_begin_cpu_access(dmabuf, DMA_FROM_DEVICE);
	if (ret)
		goto put_buffer;
	ret = dma_buf_vmap_unlocked(dmabuf, &map);
	if (ret)
		goto end_access;

	if (map.is_iomem || memcmp(map.vaddr, data, req->img_len))
		ret = -EKEYREJECTED;
	dma_buf_vunmap_unlocked(dmabuf, &map);
end_access:
	end_ret = dma_buf_end_cpu_access(dmabuf, DMA_FROM_DEVICE);
	if (!ret)
		ret = end_ret;
put_buffer:
	dma_buf_put(dmabuf);
	return ret;
}

static int qseecom_copy_firmware_fd(const struct qseecom_load_img *req,
				    void *dst, size_t size)
{
	struct dma_buf *dmabuf;
	struct iosys_map map;
	int ret, end_ret;

	dmabuf = dma_buf_get(req->ifd_data_fd);
	if (IS_ERR(dmabuf))
		return PTR_ERR(dmabuf);
	if (size > dmabuf->size) {
		ret = -EINVAL;
		goto put_buffer;
	}

	ret = dma_buf_begin_cpu_access(dmabuf, DMA_FROM_DEVICE);
	if (ret)
		goto put_buffer;
	ret = dma_buf_vmap_unlocked(dmabuf, &map);
	if (ret)
		goto end_access;

	if (map.is_iomem)
		ret = -EINVAL;
	else
		memcpy(dst, map.vaddr, size);
	dma_buf_vunmap_unlocked(dmabuf, &map);
end_access:
	end_ret = dma_buf_end_cpu_access(dmabuf, DMA_FROM_DEVICE);
	if (!ret)
		ret = end_ret;
put_buffer:
	dma_buf_put(dmabuf);
	return ret;
}

static int qseecom_parse_elf_header(const void *buf, size_t size,
				    u32 *arch, u16 *phnum)
{
	const unsigned char *ident = buf;

	if (size < EI_NIDENT || memcmp(ident, ELFMAG, SELFMAG) ||
	    ident[EI_DATA] != ELFDATA2LSB)
		return -ENOEXEC;

	if (ident[EI_CLASS] == ELFCLASS64) {
		const Elf64_Ehdr *hdr = buf;

		if (size < sizeof(*hdr))
			return -ENOEXEC;
		*arch = ELFCLASS64;
		*phnum = hdr->e_phnum;
		return 0;
	}

	if (ident[EI_CLASS] == ELFCLASS32) {
		const Elf32_Ehdr *hdr = buf;

		if (size < sizeof(*hdr))
			return -ENOEXEC;
		*arch = ELFCLASS32;
		*phnum = hdr->e_phnum;
		return 0;
	}

	return -ENOEXEC;
}

static int qseecom_load_firmware_from_fd(const struct qseecom_load_img *req,
					 u32 *app_id, u32 *loaded_arch)
{
	size_t size = req->img_len;
	u32 mdt_len = req->mdt_len;
	dma_addr_t dma;
	bool pending;
	u32 elf_arch;
	u16 phnum;
	void *data;
	int ret;

	lockdep_assert_held(&qseecom_transport_lock);
	if (!size || size > QSEECOM_MAX_FW_SIZE || mdt_len > size)
		return -EINVAL;

	data = dma_alloc_coherent(qseecom_dev, size, &dma, GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	ret = qseecom_copy_firmware_fd(req, data, size);
	if (ret)
		goto free_image;

	ret = qseecom_parse_elf_header(data, mdt_len ?: size, &elf_arch, &phnum);
	if (ret)
		goto free_image;
	if (req->app_arch && req->app_arch != elf_arch) {
		ret = -ENOEXEC;
		goto free_image;
	}
	if (loaded_arch)
		*loaded_arch = elf_arch;

	ret = qcom_scm_qseecom_legacy_load(dma, mdt_len, size, app_id,
					   qseecom_whitelist,
					   &qseecom_listener_ops, &pending);
	if (pending) {
		qseecom_stalled_image = data;
		return ret;
	}

free_image:
	dma_free_coherent(qseecom_dev, size, data, dma);
	return ret;
}

static int qseecom_load_firmware(const char *name, const struct qseecom_load_img *req,
				 u32 *app_id, u32 *loaded_arch)
{
	const struct firmware *parts[QSEECOM_MAX_FW_PARTS] = {};
	bool split = !req || req->mdt_len;
	char filename[QSEECOM_MAX_APP_NAME + 8];
	unsigned int count = 1, i;
	size_t size, offset;
	dma_addr_t dma;
	bool pending;
	u32 elf_arch;
	u16 phnum;
	void *data;
	int ret;

	lockdep_assert_held(&qseecom_transport_lock);

	snprintf(filename, sizeof(filename), "%s.%s", name, split ? "mdt" : "mbn");
	ret = request_firmware_direct(&parts[0], filename, qseecom_dev);
	if (ret) {
		if (req && req->ifd_data_fd >= 0)
			return qseecom_load_firmware_from_fd(req, app_id, loaded_arch);
		return ret;
	}

	size = parts[0]->size;
	if (size > QSEECOM_MAX_FW_SIZE) {
		ret = -EFBIG;
		goto release_parts;
	}
	ret = qseecom_parse_elf_header(parts[0]->data, size, &elf_arch, &phnum);
	if (ret)
		goto release_parts;
	if (req && req->app_arch && req->app_arch != elf_arch) {
		ret = -ENOEXEC;
		goto release_parts;
	}
	if (loaded_arch)
		*loaded_arch = elf_arch;

	if (split) {
		if (!phnum || phnum >= ARRAY_SIZE(parts)) {
			ret = -EINVAL;
			goto release_parts;
		}
		count += phnum;
	}

	/* QSEE authenticates the MDT followed by the packed segment files. */
	for (i = 1; i < count; i++) {
		snprintf(filename, sizeof(filename), "%s.b%02u", name, i - 1);
		ret = request_firmware_direct(&parts[i], filename, qseecom_dev);
		if (ret)
			goto release_parts;
		if (parts[i]->size > QSEECOM_MAX_FW_SIZE - size) {
			ret = -EFBIG;
			goto release_parts;
		}
		size += parts[i]->size;
	}

	if (req && (req->img_len != size ||
		    (split && req->mdt_len != parts[0]->size))) {
		ret = -EINVAL;
		goto release_parts;
	}
	data = dma_alloc_coherent(qseecom_dev, size, &dma, GFP_KERNEL);
	if (!data) {
		ret = -ENOMEM;
		goto release_parts;
	}
	for (i = 0, offset = 0; i < count; i++) {
		memcpy(data + offset, parts[i]->data, parts[i]->size);
		offset += parts[i]->size;
	}

	if (req) {
		ret = qseecom_validate_firmware_fd(req, data);
		if (ret)
			goto free_image;
	}
	ret = qcom_scm_qseecom_legacy_load(dma, split ? parts[0]->size : 0, size,
					   app_id, qseecom_whitelist, &qseecom_listener_ops,
					   &pending);
	if (pending) {
		/* Preserve the image while the secure OS retains its address. */
		qseecom_stalled_image = data;
		goto release_parts;
	}

free_image:
	dma_free_coherent(qseecom_dev, size, data, dma);
release_parts:
	for (i = 0; i < count; i++)
		release_firmware(parts[i]);
	return ret;
}

static void qseecom_ensure_cmnlib_locked(u32 app_arch)
{
	int ret;

	lockdep_assert_held(&qseecom_transport_lock);
	if (app_arch == ELFCLASS32) {
		if (qseecom_cmnlib32_loaded)
			return;
		ret = qseecom_load_firmware(CMNLIB32_NAME, NULL, NULL, NULL);
		if (!ret)
			qseecom_cmnlib32_loaded = true;
		return;
	}

	if (qseecom_cmnlib64_loaded)
		return;
	ret = qseecom_load_firmware(CMNLIB64_NAME, NULL, NULL, NULL);
	if (!ret)
		qseecom_cmnlib64_loaded = true;
}

static int qseecom_load_app(struct qseecom_session *session, void __user *arg)
{
	struct qseecom_load_img req;
	char name[QSEECOM_MAX_APP_NAME];
	u32 app_id, reported_id, arch = 0;
	bool loaded = false;
	int ret;

	if (session->app_id || session->listener)
		return -EBUSY;
	if (copy_from_user(&req, arg, sizeof(req)))
		return -EFAULT;
	if (!qseecom_valid_app_name(req.img_name, name))
		return -EINVAL;
	if ((req.app_arch && req.app_arch != ELFCLASS32 &&
	     req.app_arch != ELFCLASS64) ||
	    !req.img_len || req.mdt_len > req.img_len)
		return -EINVAL;

	guard(mutex)(&qseecom_transport_lock);
	if (!qseecom_transport_ready())
		return -ESHUTDOWN;

	ret = qcom_scm_qseecom_app_get_id(name, &app_id);
	if (ret == -ENOENT) {
		qseecom_ensure_cmnlib_locked(req.app_arch ?: ELFCLASS64);
		if (!qseecom_transport_ready())
			return -ESHUTDOWN;
		ret = qseecom_load_firmware(name, &req, &app_id, &arch);
		if (ret)
			return ret;
		ret = qcom_scm_qseecom_app_get_id(name, &reported_id);
		if (!ret && reported_id != app_id)
			return -EPROTO;
		loaded = true;
	} else if (ret) {
		return ret;
	}
	if (!app_id)
		return -EPROTO;

	req.app_id = app_id;
	if (copy_to_user(arg, &req, sizeof(req))) {
		if (loaded) {
			bool pending;

			qcom_scm_qseecom_legacy_unload(app_id, qseecom_whitelist,
						       &qseecom_listener_ops,
						       &pending);
			if (pending)
				qseecom_stalled_teardown = true;
		}
		return -EFAULT;
	}

	ret = qseecom_bind_app_locked(session, name, app_id,
				      arch ?: req.app_arch ?: ELFCLASS64, loaded);
	if (ret && loaded) {
		bool pending;

		qcom_scm_qseecom_legacy_unload(app_id, qseecom_whitelist,
					       &qseecom_listener_ops,
					       &pending);
		if (pending)
			qseecom_stalled_teardown = true;
	}
	return ret;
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
		ret = wait_event_interruptible(listener->wait,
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
	wake_up_all(&listener->wait);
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

static int qseecom_send_cmd_req(struct qseecom_session *session,
				const struct qseecom_send_cmd *req)
{
	struct qseecom_buffer *buffer = &session->buffer;
	unsigned long cmd_offset;
	unsigned long rsp_offset;
	phys_addr_t phys;
	bool pending;
	int ret;

	if (!session->app_id || !buffer->dmabuf)
		return -EINVAL;
	ret = qseecom_command_offsets(buffer, req, &cmd_offset, &rsp_offset);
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
					   req->cmd_req_len, phys + rsp_offset, req->resp_len,
					   qseecom_whitelist, NULL, &qseecom_listener_ops,
					   &pending);
	if (pending) {
		/* An unfinished call may still access this shared allocation. */
		get_dma_buf(buffer->dmabuf);
		qseecom_stalled_buffer = buffer->dmabuf;
		dev_err(qseecom_dev, "unfinished app %u command: %pe\n",
			session->app_id, ERR_PTR(ret));
	}
	return ret;
}

static int qseecom_send_cmd(struct qseecom_session *session, void __user *arg)
{
	struct qseecom_send_cmd req;

	if (copy_from_user(&req, arg, sizeof(req)))
		return -EFAULT;

	return qseecom_send_cmd_req(session, &req);
}

static const struct sg_table *qseecom_get_modfd_buffer(int fd, struct qseecom_buffer *buffer)
{
	const struct sg_table *sgt;
	struct dma_buf *dmabuf;
	int ret;

	dmabuf = dma_buf_get(fd);
	if (IS_ERR(dmabuf))
		return ERR_CAST(dmabuf);

	sgt = qcom_secure_buffer_sg_table(dmabuf);
	if (sgt) {
		buffer->dmabuf = dmabuf;
		return sgt;
	}

	ret = qseecom_attach_sg_buffer(dmabuf, buffer, false);
	if (!ret)
		return buffer->sgt;

	dma_buf_put(dmabuf);
	return ERR_PTR(ret);
}

static int qseecom_prepare_modfd_entry(const struct qseecom_ion_fd_info *fd,
				       u32 buf_len,
				       struct qseecom_modfd_buffer *modfd,
				       struct qcom_qseecom_sg_info *info,
				       const struct qseecom_modfd_buffer *prev_bufs,
				       unsigned int index, bool is_64bit)
{
	unsigned int i, segments;
	const struct sg_table *sgt;
	struct scatterlist *sg;
	bool mapped;
	u32 offset, size;

	/* The legacy library leaves absent descriptor slots at zero. */
	if (fd->fd <= 0)
		return 0;

	offset = fd->cmd_buf_offset;
	if (offset > QSEECOM_SG_OFFSET_MASK || !IS_ALIGNED(offset, sizeof(u32)) ||
	    offset >= buf_len)
		return -EINVAL;

	sgt = qseecom_get_modfd_buffer(fd->fd, &modfd->buffer);
	if (IS_ERR(sgt))
		return PTR_ERR(sgt);

	mapped = modfd->buffer.attachment != NULL;
	segments = mapped ? sgt->nents : sgt->orig_nents;
	if (!segments || segments > QSEECOM_SG_MAX_SEGMENTS)
		return -EINVAL;

	if (is_64bit)
		size = segments == 1 ? sizeof(u64) :
				       segments * (sizeof(u64) + sizeof(u32));
	else
		size = segments == 1 ? sizeof(u32) : segments * 2 * sizeof(u32);
	if (size > buf_len - offset)
		return -EINVAL;

	for (i = 0; i < index; i++) {
		const struct qseecom_modfd_buffer *prev = &prev_bufs[i];

		if (prev->size && offset < prev->offset + prev->size &&
		    prev->offset < offset + size)
			return -EINVAL;
	}

	for_each_sg(sgt->sgl, sg, segments, i) {
		phys_addr_t phys = mapped ? sg_dma_address(sg) : sg_phys(sg);
		u32 seg_len = mapped ? sg_dma_len(sg) : sg->length;

		if (!seg_len || (!is_64bit && phys > U32_MAX - (seg_len - 1)))
			return -ERANGE;
	}

	modfd->sgt = sgt;
	modfd->offset = offset;
	modfd->size = size;
	if (info) {
		info->index_flags = offset | (is_64bit ? QSEECOM_SG_64BIT : 0);
		info->size_count = segments;
		if (segments == 1) {
			info->index_flags |= QSEECOM_SG_CONTIGUOUS;
			info->size_count = mapped ? sg_dma_len(sgt->sgl) :
						    sgt->sgl->length;
		}
	}

	return 0;
}

static void qseecom_write_modfd_entries(u8 *data,
					const struct qseecom_modfd_buffer *buffers,
					bool is_64bit)
{
	unsigned int addr_size = is_64bit ? sizeof(u64) : sizeof(u32);
	unsigned int i;

	for (i = 0; i < QSEECOM_MAX_ION_FD; i++) {
		const struct qseecom_modfd_buffer *modfd = &buffers[i];
		const struct sg_table *sgt = modfd->sgt;
		unsigned int j, segments;
		struct scatterlist *sg;
		bool mapped;
		u8 *field;

		if (!sgt)
			continue;

		mapped = modfd->buffer.attachment != NULL;
		segments = mapped ? sgt->nents : sgt->orig_nents;
		field = data + modfd->offset;
		for_each_sg(sgt->sgl, sg, segments, j) {
			phys_addr_t phys = mapped ? sg_dma_address(sg) : sg_phys(sg);
			u32 len = mapped ? sg_dma_len(sg) : sg->length;

			if (is_64bit)
				put_unaligned_le64(phys, field);
			else
				put_unaligned_le32(phys, field);
			field += addr_size;
			if (segments > 1) {
				put_unaligned_le32(len, field);
				field += sizeof(len);
			}
		}
	}
}

static struct qseecom_modfd_call *qseecom_acquire_modfd_call(size_t call_size)
{
	struct qseecom_modfd_call *call;

	lockdep_assert_held(&qseecom_transport_lock);

	if (call_size <= QSEECOM_MODFD_CACHE_MAX) {
		size_t alloc_size = PAGE_ALIGN(call_size);

		call = qseecom_modfd_cache;
		if (!call) {
			call = kzalloc_obj(*call);
			if (!call)
				return NULL;
			call->data = dma_alloc_coherent(qseecom_dev, alloc_size,
							&call->dma, GFP_KERNEL);
			if (!call->data) {
				kfree(call);
				return NULL;
			}
			call->size = alloc_size;
			qseecom_modfd_cache = call;
		} else {
			if (call->size < call_size) {
				dma_addr_t dma;
				void *data;

				data = dma_alloc_coherent(qseecom_dev, alloc_size,
							  &dma, GFP_KERNEL);
				if (!data)
					return NULL;
				dma_free_coherent(qseecom_dev, call->size,
						  call->data, call->dma);
				call->data = data;
				call->dma = dma;
				call->size = alloc_size;
			}
			memset(call->buffers, 0, sizeof(call->buffers));
			memset(call->sg_info, 0, sizeof(call->sg_info));
		}
		return call;
	}

	call = kzalloc_obj(*call);
	if (!call)
		return NULL;
	call->data = dma_alloc_coherent(qseecom_dev, call_size, &call->dma, GFP_KERNEL);
	if (!call->data) {
		kfree(call);
		return NULL;
	}
	call->size = call_size;
	return call;
}

static void qseecom_release_modfd_call(struct qseecom_modfd_call *call)
{
	lockdep_assert_held(&qseecom_transport_lock);

	if (call == qseecom_modfd_cache)
		return;
	dma_free_coherent(qseecom_dev, call->size, call->data, call->dma);
	kfree(call);
}

/* The gfp9508 TA uses two 32-bit fixups in a shared 64-byte command. */
static int qseecom_prepare_goodix_cdsp(struct qseecom_modfd_call *call,
				       const struct qseecom_send_modfd_cmd *req)
{
	const struct qseecom_ion_fd_info *fd = req->ifd_data;
	struct qseecom_modfd_buffer *modfd = &call->buffers[1];
	struct dma_buf *dmabuf;
	phys_addr_t addr;
	size_t len;
	int ret;

	if (!qseecom_whitelist || req->cmd_req_len != 64 || req->resp_len != 64 ||
	    req->cmd_req_buf != req->resp_buf || call->buffers[0].offset ||
	    call->buffers[0].size != sizeof(u32) || fd[1].cmd_buf_offset != 32 ||
	    fd[2].fd > 0 || fd[3].fd > 0)
		return -EINVAL;

	dmabuf = dma_buf_get(fd[1].fd);
	if (IS_ERR(dmabuf))
		return PTR_ERR(dmabuf);
	modfd->buffer.dmabuf = dmabuf;
	ret = ion_cdsp_get_phys(dmabuf, &addr, &len);
	if (ret)
		return ret;
	if (len != SZ_4M || addr > U32_MAX - (len - 1) ||
	    get_unaligned_le32(call->data + 36) || get_unaligned_le64(call->data + 40) != len)
		return -EINVAL;

	/* The CDSP owns the range. Only the private command gets its address. */
	modfd->offset = fd[1].cmd_buf_offset;
	modfd->size = sizeof(u32);
	call->sg_info[1].index_flags = modfd->offset | QSEECOM_SG_CONTIGUOUS;
	call->sg_info[1].size_count = len;
	put_unaligned_le32(addr, call->data + modfd->offset);
	return 0;
}

static int qseecom_send_modfd_cmd_req(struct qseecom_session *session,
				      const struct qseecom_send_modfd_cmd *req,
				      bool is_64bit)
{
	struct qseecom_buffer *buffer = &session->buffer;
	unsigned long cmd_offset, rsp_offset;
	struct qseecom_modfd_call *call;
	struct qseecom_send_cmd cmd;
	unsigned int i;
	bool pending;
	int ret;

	if (!session->app_id || !buffer->dmabuf)
		return -EINVAL;

	cmd = (struct qseecom_send_cmd) {
		.cmd_req_buf = req->cmd_req_buf,
		.cmd_req_len = req->cmd_req_len,
		.resp_buf = req->resp_buf,
		.resp_len = req->resp_len,
	};
	ret = qseecom_command_offsets(buffer, &cmd, &cmd_offset, &rsp_offset);
	if (ret)
		return ret;
	if (!qseecom_buffer_mapped(session->mm, buffer->dmabuf,
				   buffer->user_base, buffer->size))
		return -EFAULT;

	guard(mutex)(&qseecom_transport_lock);
	if (!qseecom_transport_ready())
		return -ESHUTDOWN;

	call = qseecom_acquire_modfd_call((size_t)req->cmd_req_len + req->resp_len);
	if (!call)
		return -ENOMEM;

	ret = qseecom_buffer_vmap(buffer);
	if (ret)
		goto release_call;

	/* Stage the command privately so its physical fixups stay immutable. */
	iosys_map_memcpy_from(call->data, &buffer->vmap, cmd_offset, req->cmd_req_len);
	iosys_map_memcpy_from(call->data + req->cmd_req_len, &buffer->vmap,
			      rsp_offset, req->resp_len);
	for (i = 0; i < QSEECOM_MAX_ION_FD; i++) {
		if (i == 1 && req->ifd_data[i].fd > 0 && !is_64bit &&
		    session->app && !strcmp(session->app->name, "gfp9508"))
			ret = qseecom_prepare_goodix_cdsp(call, req);
		else
			ret = qseecom_prepare_modfd_entry(&req->ifd_data[i], req->cmd_req_len,
							  &call->buffers[i], &call->sg_info[i],
							  call->buffers, i, is_64bit);
		if (ret)
			goto put_buffers;
	}
	qseecom_write_modfd_entries(call->data, call->buffers, is_64bit);

	ret = qcom_scm_qseecom_legacy_send(session->app_id, call->dma, req->cmd_req_len,
					   call->dma + req->cmd_req_len, req->resp_len,
					   qseecom_whitelist, call->sg_info,
					   &qseecom_listener_ops, &pending);
	if (pending) {
		/* Firmware still owns the staging memory and its payload references. */
		if (call == qseecom_modfd_cache)
			qseecom_modfd_cache = NULL;
		qseecom_stalled_modfd = call;
		dev_err(qseecom_dev, "unfinished app %u modfd command: %pe\n",
			session->app_id, ERR_PTR(ret));
		return ret;
	}
	if (ret)
		goto put_buffers;

	for (i = 0; i < QSEECOM_MAX_ION_FD; i++) {
		struct qseecom_modfd_buffer *modfd = &call->buffers[i];

		memset(call->data + modfd->offset, 0, modfd->size);
	}
	/* Like msm 4.14, the sanitized command wins for in-place replies. */
	if (cmd_offset != rsp_offset || req->cmd_req_len < req->resp_len)
		iosys_map_memcpy_to(&buffer->vmap, rsp_offset,
				    call->data + req->cmd_req_len, req->resp_len);
	iosys_map_memcpy_to(&buffer->vmap, cmd_offset, call->data, req->cmd_req_len);

put_buffers:
	for (i = 0; i < QSEECOM_MAX_ION_FD; i++)
		qseecom_put_buffer(&call->buffers[i].buffer);
release_call:
	qseecom_release_modfd_call(call);
	return ret;
}

static int qseecom_send_modfd_cmd(struct qseecom_session *session,
				  void __user *arg, bool is_64bit)
{
	struct qseecom_send_modfd_cmd req;

	if (copy_from_user(&req, arg, sizeof(req)))
		return -EFAULT;

	return qseecom_send_modfd_cmd_req(session, &req, is_64bit);
}

static int qseecom_reply_modfd_listener_req(
		struct qseecom_session *session,
		const struct qseecom_send_modfd_listener_resp *req,
		bool is_64bit)
{
	struct qseecom_listener *listener = session->listener;
	struct qseecom_modfd_buffer modfds[QSEECOM_MAX_ION_FD] = {};
	struct qcom_qseecom_sg_info sg_info[QSEECOM_MAX_ION_FD] = {};
	unsigned long resp_offset;
	unsigned int i;
	int ret;

	if (!listener)
		return -EINVAL;
	if (req->resp_buf_ptr < listener->buffer.user_base)
		return -EINVAL;

	resp_offset = req->resp_buf_ptr - listener->buffer.user_base;
	if (!req->resp_len || resp_offset >= listener->buffer.size ||
	    req->resp_len > listener->buffer.size - resp_offset)
		return -EINVAL;
	if (!qseecom_buffer_mapped(session->mm, listener->buffer.dmabuf,
				   listener->buffer.user_base,
				   listener->buffer.size))
		return -EFAULT;

	guard(mutex)(&listener->lock);
	if (listener->state != QSEECOM_LISTENER_RECEIVED)
		return -EINVAL;

	ret = qseecom_buffer_vmap(&listener->buffer);
	if (ret)
		return ret;
	if (listener->buffer.vmap.is_iomem)
		return -EINVAL;

	for (i = 0; i < QSEECOM_MAX_ION_FD; i++) {
		ret = qseecom_prepare_modfd_entry(&req->ifd_data[i], req->resp_len,
						  &modfds[i], &sg_info[i],
						  modfds, i, is_64bit);
		if (ret)
			goto put_buffers;
		if (qseecom_whitelist && modfds[i].sgt) {
			if (resp_offset > QSEECOM_SG_OFFSET_MASK - modfds[i].offset) {
				ret = -EINVAL;
				goto put_buffers;
			}
			sg_info[i].index_flags += resp_offset;
		}
	}

	qseecom_put_listener_reply_buffers(listener);
	qseecom_write_modfd_entries((u8 *)listener->buffer.vmap.vaddr + resp_offset,
				    modfds, is_64bit);
	memcpy(listener->reply_sg_info, sg_info, sizeof(sg_info));
	for (i = 0; i < QSEECOM_MAX_ION_FD; i++)
		listener->reply_buffers[i] = modfds[i].buffer;

	dma_wmb();
	WRITE_ONCE(listener->state, QSEECOM_LISTENER_REPLIED);
	wake_up_all(&listener->wait);
	return 0;

put_buffers:
	for (i = 0; i < QSEECOM_MAX_ION_FD; i++)
		qseecom_put_buffer(&modfds[i].buffer);
	return ret;
}

static int qseecom_reply_modfd_listener(struct qseecom_session *session,
					void __user *arg, bool is_64bit)
{
	struct qseecom_send_modfd_listener_resp req;

	if (copy_from_user(&req, arg, sizeof(req)))
		return -EFAULT;

	return qseecom_reply_modfd_listener_req(session, &req, is_64bit);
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
	case QSEECOM_IOCTL_SEND_MODFD_CMD_REQ:
		return qseecom_send_modfd_cmd(session, argp, false);
	case QSEECOM_IOCTL_SEND_MODFD_CMD_64_REQ:
		return qseecom_send_modfd_cmd(session, argp, true);
	case QSEECOM_IOCTL_SEND_RESP_REQ:
		return qseecom_reply_listener(session);
	case QSEECOM_IOCTL_SEND_MODFD_RESP:
		return qseecom_reply_modfd_listener(session, argp, false);
	case QSEECOM_IOCTL_SEND_MODFD_RESP_64:
		return qseecom_reply_modfd_listener(session, argp, true);
	case QSEECOM_IOCTL_LOAD_APP_REQ:
		return qseecom_load_app(session, argp);
	case QSEECOM_IOCTL_GET_QSEOS_VERSION_REQ:
		return put_user(QSEOS_ABI_VERSION, (u32 __user *)argp);
	case QSEECOM_IOCTL_PERF_ENABLE_REQ:
	case QSEECOM_IOCTL_PERF_DISABLE_REQ:
	case QSEECOM_IOCTL_SET_BUS_SCALING_REQ:
		return 0;
	case QSEECOM_IOCTL_APP_LOADED_QUERY_REQ:
		return qseecom_query_app(session, argp);
	case QSEECOM_IOCTL_SET_MEM_PARAM_REQ:
		return qseecom_bind_buffer(session, argp);
	case QSEECOM_IOCTL_UNLOAD_APP_REQ:
		if (session->listener)
			return -EINVAL;
		return qseecom_close_app(session);
	default:
		return -ENOTTY;
	}
}

#ifdef CONFIG_COMPAT
struct compat_qseecom_set_mem {
	__s32 ifd_data_fd;
	compat_uptr_t virt_sb_base;
	__u32 sb_len;
};

struct compat_qseecom_register_listener {
	__u32 listener_id;
	__s32 ifd_data_fd;
	compat_uptr_t virt_sb_base;
	__u32 sb_size;
};

struct compat_qseecom_send_cmd {
	compat_uptr_t cmd_req_buf;
	__u32 cmd_req_len;
	compat_uptr_t resp_buf;
	__u32 resp_len;
};

struct compat_qseecom_send_modfd_cmd {
	compat_uptr_t cmd_req_buf;
	__u32 cmd_req_len;
	compat_uptr_t resp_buf;
	__u32 resp_len;
	struct qseecom_ion_fd_info ifd_data[QSEECOM_MAX_ION_FD];
};

struct compat_qseecom_send_modfd_listener_resp {
	compat_uptr_t resp_buf_ptr;
	__u32 resp_len;
	struct qseecom_ion_fd_info ifd_data[QSEECOM_MAX_ION_FD];
};

static_assert(sizeof(struct compat_qseecom_set_mem) == 12);
static_assert(sizeof(struct compat_qseecom_register_listener) == 16);
static_assert(sizeof(struct compat_qseecom_send_cmd) == 16);
static_assert(sizeof(struct compat_qseecom_send_modfd_cmd) == 48);
static_assert(sizeof(struct compat_qseecom_send_modfd_listener_resp) == 40);

#define COMPAT_QSEECOM_IOCTL_REGISTER_LISTENER_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 1, struct compat_qseecom_register_listener)
#define COMPAT_QSEECOM_IOCTL_SEND_CMD_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 3, struct compat_qseecom_send_cmd)
#define COMPAT_QSEECOM_IOCTL_SEND_MODFD_CMD_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 4, struct compat_qseecom_send_modfd_cmd)
#define COMPAT_QSEECOM_IOCTL_SET_MEM_PARAM_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 8, struct compat_qseecom_set_mem)
#define COMPAT_QSEECOM_IOCTL_SEND_MODFD_RESP \
	_IOWR(QSEECOM_IOC_MAGIC, 21, struct compat_qseecom_send_modfd_listener_resp)
#define COMPAT_QSEECOM_IOCTL_SEND_MODFD_CMD_64_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 35, struct compat_qseecom_send_modfd_cmd)
#define COMPAT_QSEECOM_IOCTL_SEND_MODFD_RESP_64 \
	_IOWR(QSEECOM_IOC_MAGIC, 36, struct compat_qseecom_send_modfd_listener_resp)

static long qseecom_compat_ioctl(struct file *file, unsigned int cmd,
				 unsigned long arg)
{
	struct qseecom_session *session = file->private_data;
	void __user *argp = compat_ptr(arg);

	if (session->mm != current->mm)
		return -EPERM;
	if (!READ_ONCE(qseecom_active))
		return -ESHUTDOWN;

	switch (cmd) {
	case QSEECOM_IOCTL_RECEIVE_REQ:
	case QSEECOM_IOCTL_UNREGISTER_LISTENER_REQ:
	case QSEECOM_IOCTL_SEND_RESP_REQ:
	case QSEECOM_IOCTL_LOAD_APP_REQ:
	case QSEECOM_IOCTL_GET_QSEOS_VERSION_REQ:
	case QSEECOM_IOCTL_PERF_ENABLE_REQ:
	case QSEECOM_IOCTL_PERF_DISABLE_REQ:
	case QSEECOM_IOCTL_SET_BUS_SCALING_REQ:
	case QSEECOM_IOCTL_APP_LOADED_QUERY_REQ:
	case QSEECOM_IOCTL_UNLOAD_APP_REQ:
		return compat_ptr_ioctl(file, cmd, arg);
	default:
		break;
	}

	guard(mutex)(&session->lock);
	if (session->closed)
		return -EINVAL;

	switch (cmd) {
	case COMPAT_QSEECOM_IOCTL_REGISTER_LISTENER_REQ: {
		struct compat_qseecom_register_listener creq;
		struct qseecom_register_listener req;

		if (copy_from_user(&creq, argp, sizeof(creq)))
			return -EFAULT;
		req = (struct qseecom_register_listener) {
			.listener_id = creq.listener_id,
			.ifd_data_fd = creq.ifd_data_fd,
			.virt_sb_base = (unsigned long)compat_ptr(creq.virt_sb_base),
			.sb_size = creq.sb_size,
		};
		return qseecom_register_listener_req(session, &req);
	}
	case COMPAT_QSEECOM_IOCTL_SET_MEM_PARAM_REQ: {
		struct compat_qseecom_set_mem creq;
		struct qseecom_set_mem req;

		if (copy_from_user(&creq, argp, sizeof(creq)))
			return -EFAULT;
		req = (struct qseecom_set_mem) {
			.ifd_data_fd = creq.ifd_data_fd,
			.virt_sb_base = (unsigned long)compat_ptr(creq.virt_sb_base),
			.sb_len = creq.sb_len,
		};
		return qseecom_bind_buffer_req(session, &req);
	}
	case COMPAT_QSEECOM_IOCTL_SEND_CMD_REQ: {
		struct compat_qseecom_send_cmd creq;
		struct qseecom_send_cmd req;

		if (copy_from_user(&creq, argp, sizeof(creq)))
			return -EFAULT;
		req = (struct qseecom_send_cmd) {
			.cmd_req_buf = (unsigned long)compat_ptr(creq.cmd_req_buf),
			.cmd_req_len = creq.cmd_req_len,
			.resp_buf = (unsigned long)compat_ptr(creq.resp_buf),
			.resp_len = creq.resp_len,
		};
		return qseecom_send_cmd_req(session, &req);
	}
	case COMPAT_QSEECOM_IOCTL_SEND_MODFD_CMD_REQ:
	case COMPAT_QSEECOM_IOCTL_SEND_MODFD_CMD_64_REQ: {
		struct compat_qseecom_send_modfd_cmd creq;
		struct qseecom_send_modfd_cmd req;

		if (copy_from_user(&creq, argp, sizeof(creq)))
			return -EFAULT;
		req = (struct qseecom_send_modfd_cmd) {
			.cmd_req_buf = (unsigned long)compat_ptr(creq.cmd_req_buf),
			.cmd_req_len = creq.cmd_req_len,
			.resp_buf = (unsigned long)compat_ptr(creq.resp_buf),
			.resp_len = creq.resp_len,
		};
		memcpy(req.ifd_data, creq.ifd_data, sizeof(req.ifd_data));
		return qseecom_send_modfd_cmd_req(session, &req,
						  cmd == COMPAT_QSEECOM_IOCTL_SEND_MODFD_CMD_64_REQ);
	}
	case COMPAT_QSEECOM_IOCTL_SEND_MODFD_RESP:
	case COMPAT_QSEECOM_IOCTL_SEND_MODFD_RESP_64: {
		struct compat_qseecom_send_modfd_listener_resp creq;
		struct qseecom_send_modfd_listener_resp req;

		if (copy_from_user(&creq, argp, sizeof(creq)))
			return -EFAULT;
		req = (struct qseecom_send_modfd_listener_resp) {
			.resp_buf_ptr = (unsigned long)compat_ptr(creq.resp_buf_ptr),
			.resp_len = creq.resp_len,
		};
		memcpy(req.ifd_data, creq.ifd_data, sizeof(req.ifd_data));
		return qseecom_reply_modfd_listener_req(session, &req,
							cmd == COMPAT_QSEECOM_IOCTL_SEND_MODFD_RESP_64);
	}
	default:
		return -ENOTTY;
	}
}
#endif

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
#ifdef CONFIG_COMPAT
	.compat_ioctl = qseecom_compat_ioctl,
#endif
	.release = qseecom_release,
};

static struct miscdevice qseecom_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "qseecom",
	.fops = &qseecom_fops,
};

static int qseecom_legacy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	bool rmem_init = false;
	u32 version;
	int ret;

	if (!oneplus_sm8150_machine())
		return -ENODEV;
	if (!qcom_scm_is_available())
		return dev_err_probe(dev, -EPROBE_DEFER, "waiting for Qualcomm SCM\n");
	if (device_iommu_mapped(dev))
		return dev_err_probe(dev, -EINVAL, "QSEE requires direct physical DMA\n");

	guard(mutex)(&qseecom_transport_lock);
	if (qseecom_dev)
		return -EBUSY;

	ret = qcom_scm_qseecom_get_version(&version);
	if (ret)
		return dev_err_probe(dev, ret, "failed to query QSEE version\n");
	if (!version)
		return -ENODEV;

	ret = dma_set_mask(dev, DMA_BIT_MASK(64));
	if (ret)
		return ret;
	ret = dma_set_coherent_mask(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	if (of_find_property(dev->of_node, "memory-region", NULL) && !dev->dma_mem) {
		ret = of_reserved_mem_device_init(dev);
		if (ret)
			return dev_err_probe(dev, ret, "failed to init reserved memory\n");
		rmem_init = true;
	}

	qseecom_rmem_init = rmem_init;
	qseecom_whitelist = qcom_scm_qseecom_legacy_whitelist();
	qseecom_cmnlib32_loaded = of_property_read_bool(dev->of_node,
						      "qcom,appsbl-qseecom-support");
	qseecom_cmnlib64_loaded = of_property_read_bool(dev->of_node,
						      "qcom,commonlib64-loaded-by-uefi");
	qseecom_dev = get_device(dev);
	qseecom_misc.parent = dev;
	WRITE_ONCE(qseecom_active, true);
	ret = misc_register(&qseecom_misc);
	if (ret) {
		WRITE_ONCE(qseecom_active, false);
		qseecom_misc.parent = NULL;
		qseecom_dev = NULL;
		put_device(dev);
		if (qseecom_rmem_init) {
			of_reserved_mem_device_release(dev);
			qseecom_rmem_init = false;
		}
	}

	return ret;
}

static void qseecom_legacy_remove(struct platform_device *pdev)
{
	struct qseecom_listener *listener;

	WRITE_ONCE(qseecom_active, false);
	scoped_guard(spinlock, &qseecom_listeners_lock) {
		list_for_each_entry(listener, &qseecom_listeners, node)
			wake_up_all(&listener->wait);
	}
	misc_deregister(&qseecom_misc);

	/*
	 * Drain in-flight SCM calls. The device and unreleased firmware
	 * allocations stay pinned until reboot.
	 */
	scoped_guard(mutex, &qseecom_transport_lock) {
		if (qseecom_modfd_cache) {
			dma_free_coherent(qseecom_dev, qseecom_modfd_cache->size,
					  qseecom_modfd_cache->data,
					  qseecom_modfd_cache->dma);
			kfree(qseecom_modfd_cache);
			qseecom_modfd_cache = NULL;
		}
		if (qseecom_rmem_init) {
			of_reserved_mem_device_release(&pdev->dev);
			qseecom_rmem_init = false;
		}
		qseecom_misc.parent = NULL;
	}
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
