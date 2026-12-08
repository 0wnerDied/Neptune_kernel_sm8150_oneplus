// SPDX-License-Identifier: GPL-2.0-only
/*
 * SM8150 legacy QSEECOM session ABI for the preloaded Keymaster app.
 *
 * The UAPI follows the Qualcomm Android QSEECOM driver.
 * Copyright (c) 2012-2020, The Linux Foundation. All rights reserved.
 */

#include <linux/dma-buf.h>
#include <linux/dma-heap.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/scatterlist.h>
#include <linux/sched/mm.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <uapi/linux/qseecom.h>

#include "qcom_scm.h"

#define QSEOS_ABI_VERSION	0x14
#define KEYMASTER_NAME		"keymaster64"

static struct device *qseecom_dev __ro_after_init;

struct qseecom_session {
	struct mutex lock; /* Serializes session ioctls. */
	struct mm_struct *mm;
	struct dma_buf *dmabuf;
	struct dma_buf_attachment *attachment;
	struct sg_table *sgt;
	u32 app_id;
	bool closed;
};

static void qseecom_close_app(struct qseecom_session *session)
{
	if (session->dmabuf) {
		dma_buf_unmap_attachment_unlocked(session->attachment,
						  session->sgt, DMA_BIDIRECTIONAL);
		dma_buf_detach(session->dmabuf, session->attachment);
		dma_buf_put(session->dmabuf);
		session->dmabuf = NULL;
	}

	/* Keymaster belongs to the bootloader and remains loaded in QSEE. */
	session->closed = true;
}

static int qseecom_query_app(struct qseecom_session *session, void __user *arg)
{
	struct qseecom_load_query query;
	u32 app_id;
	int ret;

	if (session->app_id)
		return -EBUSY;
	if (copy_from_user(&query, arg, sizeof(query)))
		return -EFAULT;
	if (strncmp(query.app_name, KEYMASTER_NAME, sizeof(KEYMASTER_NAME)))
		return -EOPNOTSUPP;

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

static int qseecom_bind_buffer(struct qseecom_session *session, void __user *arg)
{
	struct qseecom_set_mem req;
	struct dma_buf_attachment *attachment;
	struct vm_area_struct *vma;
	struct dma_buf *dmabuf;
	struct sg_table *sgt;
	bool matches;
	int ret;

	if (!session->app_id || session->dmabuf)
		return -EINVAL;
	if (copy_from_user(&req, arg, sizeof(req)))
		return -EFAULT;
	if (!req.virt_sb_base || !req.sb_len ||
	    !access_ok((void __user *)req.virt_sb_base, req.sb_len))
		return -EFAULT;

	dmabuf = dma_buf_get(req.ifd_data_fd);
	if (IS_ERR(dmabuf))
		return PTR_ERR(dmabuf);
	if (!qcom_ion_buffer_is_qseecom(dmabuf) || req.sb_len > dmabuf->size) {
		ret = -EINVAL;
		goto put_buffer;
	}

	mmap_read_lock(session->mm);
	vma = vma_lookup(session->mm, req.virt_sb_base);
	matches = vma && vma->vm_start == req.virt_sb_base &&
		  vma->vm_file == dmabuf->file && !vma->vm_pgoff &&
		  (vma->vm_flags & VM_SHARED) && (vma->vm_flags & VM_WRITE) &&
		  vma->vm_end - vma->vm_start >= req.sb_len;
	mmap_read_unlock(session->mm);
	if (!matches) {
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

	session->dmabuf = dmabuf;
	session->attachment = attachment;
	session->sgt = sgt;
	return 0;

detach:
	dma_buf_detach(dmabuf, attachment);
put_buffer:
	dma_buf_put(dmabuf);
	return ret;
}

static long qseecom_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct qseecom_session *session = file->private_data;
	void __user *argp = (void __user *)arg;

	if (session->mm != current->mm)
		return -EPERM;

	guard(mutex)(&session->lock);
	if (session->closed)
		return -EINVAL;

	switch (cmd) {
	case QSEECOM_IOCTL_GET_QSEOS_VERSION_REQ:
		return put_user(QSEOS_ABI_VERSION, (u32 __user *)argp);
	case QSEECOM_IOCTL_APP_LOADED_QUERY_REQ:
		return qseecom_query_app(session, argp);
	case QSEECOM_IOCTL_SET_MEM_PARAM_REQ:
		return qseecom_bind_buffer(session, argp);
	case QSEECOM_IOCTL_UNLOAD_APP_REQ:
		qseecom_close_app(session);
		return 0;
	default:
		return -ENOTTY;
	}
}

static int qseecom_open(struct inode *inode, struct file *file)
{
	struct qseecom_session *session;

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

static int __init qseecom_verify_firmware(void)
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

static int __init qseecom_legacy_init(void)
{
	struct device_node *node __free(device_node) = NULL;
	struct platform_device *pdev;
	int ret;

	if (!of_machine_is_compatible("oneplus,guacamole") ||
	    !qcom_scm_is_available())
		return 0;

	node = of_find_compatible_node(NULL, NULL, "qcom,sm8150-qseecom");
	if (!node || !of_device_is_available(node))
		return -ENODEV;

	pdev = of_find_device_by_node(node);
	if (!pdev)
		return -ENODEV;

	ret = qseecom_verify_firmware();
	if (ret) {
		dev_err_probe(&pdev->dev, ret, "preloaded Keymaster is unavailable\n");
		goto put_device;
	}

	qseecom_dev = &pdev->dev;
	qseecom_misc.parent = qseecom_dev;
	ret = misc_register(&qseecom_misc);
	if (!ret)
		return 0;

put_device:
	put_device(&pdev->dev);
	return ret;
}
late_initcall(qseecom_legacy_init);

MODULE_IMPORT_NS("DMA_BUF");
