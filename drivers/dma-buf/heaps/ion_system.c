// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm ION v2 system heap compatibility
 *
 * Based on the ION ABI from the Android kernel.
 */

#include <linux/device.h>
#include <linux/dma-buf.h>
#include <linux/dma-heap.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/uaccess.h>
#include <uapi/linux/ion.h>

#include "ion_cdsp.h"
#include "ion_qseecom.h"
#include "ion_secure_video.h"

#define ION_QSECOM_TA_HEAP_ID	19
#define ION_ADSP_HEAP_ID	22
#define ION_SYSTEM_HEAP_ID	25
#define ION_USER_CONTIG_HEAP_ID	26
#define ION_QSECOM_HEAP_ID	27

#ifndef ION_FLAG_CP_CAMERA
#define ION_FLAG_CP_CAMERA		BIT(21)
#endif
#ifndef ION_FLAG_CP_CAMERA_PREVIEW
#define ION_FLAG_CP_CAMERA_PREVIEW	BIT(27)
#endif

static struct device *ion_qseecom_dev __ro_after_init;
static struct dma_heap *ion_cma_heap __ro_after_init;
static struct dma_heap *ion_qsecom_ta_heap __ro_after_init;
static struct dma_heap *ion_system_heap __ro_after_init;
static struct dma_heap *ion_system_uncached_heap __ro_after_init;
static struct ion_heap_data ion_heaps[8];
static unsigned int ion_nr_heaps;
static bool ion_heaps_secure_added;
static DEFINE_MUTEX(ion_heaps_lock);

static struct file *ion_system_alloc_file(struct dma_heap *heap,
					 unsigned int secure_heap_id,
					 unsigned long len, u32 flags)
{
	struct dma_buf *dmabuf;

	if (secure_heap_id == ION_SECURE_CARVEOUT_HEAP_ID)
		dmabuf = ion_cdsp_alloc(len);
	else if (secure_heap_id)
		dmabuf = ion_secure_video_alloc(len, secure_heap_id, flags);
	else if (heap)
		dmabuf = dma_heap_buffer_alloc(heap, len, O_RDWR, 0);
	else
		dmabuf = ion_qseecom_alloc(ion_qseecom_dev, len);
	if (IS_ERR(dmabuf))
		return ERR_CAST(dmabuf);

	return dmabuf->file;
}

static long ion_system_alloc(struct ion_allocation_data __user *arg)
{
	const u32 secure_mask = BIT(ION_SECURE_HEAP_ID) |
				BIT(ION_SECURE_DISPLAY_HEAP_ID);
	struct ion_allocation_data data;
	struct dma_heap *heap = NULL;
	unsigned int secure_heap_id = 0;
	unsigned long len;

	if (copy_from_user(&data, arg, sizeof(data)))
		return -EFAULT;
	if (data.len > ULONG_MAX - (PAGE_SIZE - 1) || !data.len)
		return -EINVAL;
	if (data.flags & ION_FLAG_CP_CDSP) {
		if (data.heap_id_mask != BIT(ION_SECURE_CARVEOUT_HEAP_ID) ||
		    data.flags != ION_FLAG_CP_CDSP)
			return -EINVAL;
		secure_heap_id = ION_SECURE_CARVEOUT_HEAP_ID;
	} else if ((data.heap_id_mask & secure_mask) &&
		   ((data.flags & ION_FLAG_SECURE) ||
		    !(data.heap_id_mask & ~secure_mask))) {
		if ((data.heap_id_mask & BIT(ION_SECURE_DISPLAY_HEAP_ID)) &&
		    (data.flags & (ION_FLAG_CP_SEC_DISPLAY |
				   ION_FLAG_CP_CAMERA |
				   ION_FLAG_CP_CAMERA_PREVIEW)))
			secure_heap_id = ION_SECURE_DISPLAY_HEAP_ID;
		else if (data.heap_id_mask & BIT(ION_SECURE_HEAP_ID))
			secure_heap_id = ION_SECURE_HEAP_ID;
		else
			secure_heap_id = ION_SECURE_DISPLAY_HEAP_ID;
	} else if (data.heap_id_mask & BIT(ION_SYSTEM_HEAP_ID)) {
		/* The system heap allocates directly from the buddy allocator. */
		if (data.flags & ~(ION_FLAG_CACHED | ION_FLAG_POOL_FORCE_ALLOC |
				   ION_FLAG_ALLOW_NON_CONTIG))
			return -EINVAL;
		heap = data.flags & ION_FLAG_CACHED ? ion_system_heap :
			ion_system_uncached_heap;
	} else if (data.heap_id_mask &
		   (BIT(ION_ADSP_HEAP_ID) | BIT(ION_USER_CONTIG_HEAP_ID))) {
		if (data.flags & ~(ION_FLAG_CACHED | ION_FLAG_POOL_FORCE_ALLOC))
			return -EINVAL;
		heap = ion_cma_heap ? ion_cma_heap : ion_system_heap;
	} else if (data.heap_id_mask & BIT(ION_QSECOM_TA_HEAP_ID)) {
		if (data.flags & ~(ION_FLAG_CACHED | ION_FLAG_POOL_FORCE_ALLOC))
			return -EINVAL;
		heap = ion_qsecom_ta_heap;
		if (!heap)
			return -ENODEV;
	} else if (data.heap_id_mask & BIT(ION_QSECOM_HEAP_ID)) {
		if (data.flags & ~(ION_FLAG_CACHED | ION_FLAG_POOL_FORCE_ALLOC))
			return -EINVAL;
		if (!ion_qseecom_dev)
			return -ENODEV;
	} else {
		return -ENODEV;
	}

	len = PAGE_ALIGN(data.len);
	if (len / PAGE_SIZE > totalram_pages() / 2)
		return -ENOMEM;

	FD_PREPARE(fdf, O_CLOEXEC, ion_system_alloc_file(heap, secure_heap_id,
						      len, data.flags));
	if (fdf.err)
		return fdf.err;
	if (put_user(fd_prepare_fd(fdf), &arg->fd))
		return -EFAULT;

	fd_publish(fdf);
	return 0;
}

static void ion_system_populate_secure_heaps(void)
{
	unsigned int count;

	if (!IS_ENABLED(CONFIG_DMABUF_HEAPS_QCOM_SECURE_VIDEO))
		return;

	if (likely(smp_load_acquire(&ion_heaps_secure_added)))
		return;

	if (!ion_secure_video_available(ION_SECURE_HEAP_ID))
		return;

	mutex_lock(&ion_heaps_lock);
	if (!ion_heaps_secure_added) {
		count = ion_nr_heaps;
		ion_heaps[count++] = (struct ion_heap_data) {
			.name = ION_SECURE_HEAP_NAME,
			.type = ION_HEAP_TYPE_SYSTEM_SECURE,
			.heap_id = ION_SECURE_HEAP_ID,
		};
		if (ion_secure_video_available(ION_SECURE_DISPLAY_HEAP_ID))
			ion_heaps[count++] = (struct ion_heap_data) {
				.name = ION_SECURE_DISPLAY_HEAP_NAME,
				.type = ION_HEAP_TYPE_HYP_CMA,
				.heap_id = ION_SECURE_DISPLAY_HEAP_ID,
			};
		smp_store_release(&ion_nr_heaps, count);
		smp_store_release(&ion_heaps_secure_added, true);
	}
	mutex_unlock(&ion_heaps_lock);
}

static void __init ion_system_init_heaps(void)
{
	unsigned int count = 0;
	int ret;

	ion_heaps[count++] = (struct ion_heap_data) {
		.name = "system",
		.type = ION_HEAP_TYPE_SYSTEM,
		.heap_id = ION_SYSTEM_HEAP_ID,
	};
	ion_heaps[count++] = (struct ion_heap_data) {
		.name = "adsp",
		.type = ION_HEAP_TYPE_DMA,
		.heap_id = ION_ADSP_HEAP_ID,
	};
	ion_heaps[count++] = (struct ion_heap_data) {
		.name = "user_contig",
		.type = ION_HEAP_TYPE_DMA,
		.heap_id = ION_USER_CONTIG_HEAP_ID,
	};
	if (ion_qsecom_ta_heap)
		ion_heaps[count++] = (struct ion_heap_data) {
			.name = "qsecom_ta",
			.type = ION_HEAP_TYPE_DMA,
			.heap_id = ION_QSECOM_TA_HEAP_ID,
		};
	if (ion_qseecom_dev)
		ion_heaps[count++] = (struct ion_heap_data) {
			.name = "qsecom",
			.type = ION_HEAP_TYPE_DMA,
			.heap_id = ION_QSECOM_HEAP_ID,
		};

	ret = ion_cdsp_init();
	if (!ret)
		ion_heaps[count++] = (struct ion_heap_data) {
			.name = ION_SECURE_CARVEOUT_HEAP_NAME,
			.type = ION_HEAP_TYPE_SECURE_CARVEOUT,
			.heap_id = ION_SECURE_CARVEOUT_HEAP_ID,
		};
	else if (ret != -ENODEV)
		pr_warn("ion: CDSP carveout unavailable: %d\n", ret);

	ion_nr_heaps = count;
	ion_system_populate_secure_heaps();
}

static long ion_system_query(struct ion_heap_query __user *arg)
{
	struct ion_heap_query query;
	unsigned int count;

	ion_system_populate_secure_heaps();
	count = smp_load_acquire(&ion_nr_heaps);

	if (copy_from_user(&query, arg, offsetofend(struct ion_heap_query, heaps)))
		return -EFAULT;
	if (!query.heaps)
		return put_user(count, &arg->cnt);
	if (!query.cnt)
		return -EINVAL;

	count = min(count, query.cnt);
	if (copy_to_user(u64_to_user_ptr(query.heaps), ion_heaps,
			 count * sizeof(ion_heaps[0])))
		return -EFAULT;
	return put_user(count, &arg->cnt);
}

static long ion_system_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	void __user *data = (void __user *)arg;

	switch (cmd) {
	case ION_IOC_ALLOC:
		return ion_system_alloc(data);
	case ION_IOC_HEAP_QUERY:
		return ion_system_query(data);
	default:
		return -ENOTTY;
	}
}

static const struct file_operations ion_system_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = ion_system_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static struct miscdevice ion_system_dev = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "ion",
	.fops = &ion_system_fops,
};

static int __init ion_system_init(void)
{
	int ret;

	ion_system_heap = dma_heap_find("system");
	if (!ion_system_heap)
		return -ENODEV;

	ion_system_uncached_heap = dma_heap_find("system-uncached");
	if (!ion_system_uncached_heap) {
		ret = -ENODEV;
		goto put_system_heap;
	}

	ion_cma_heap = dma_heap_find("default_cma_region");
	if (!ion_cma_heap)
		ion_cma_heap = dma_heap_find("reserved");
	ion_qsecom_ta_heap = dma_heap_find("qseecom-ta");
	ion_qseecom_dev = ion_qseecom_pool_init();
	if (IS_ERR(ion_qseecom_dev)) {
		pr_warn("ion: failed to initialize the QSEECOM heap: %pe\n",
			ion_qseecom_dev);
		ion_qseecom_dev = NULL;
	}
	ion_secure_video_init();
	ion_system_init_heaps();

	ret = misc_register(&ion_system_dev);
	if (!ret)
		return 0;

	ion_qseecom_pool_release(ion_qseecom_dev);
	if (ion_qsecom_ta_heap)
		dma_heap_put(ion_qsecom_ta_heap);
	if (ion_cma_heap)
		dma_heap_put(ion_cma_heap);
	dma_heap_put(ion_system_uncached_heap);
put_system_heap:
	dma_heap_put(ion_system_heap);
	return ret;
}
late_initcall(ion_system_init);

MODULE_IMPORT_NS("DMA_BUF");
