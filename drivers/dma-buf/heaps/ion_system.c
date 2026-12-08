// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm ION v2 system heap compatibility
 *
 * Based on the ION ABI from the Android kernel.
 */

#include <linux/dma-buf.h>
#include <linux/dma-heap.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/uaccess.h>
#include <uapi/linux/ion.h>

#define ION_SYSTEM_HEAP_ID	25
#define ION_FLAG_POOL_FORCE_ALLOC	BIT(16)

static struct dma_heap *ion_system_heap __ro_after_init;
static struct dma_heap *ion_system_uncached_heap __ro_after_init;

static struct file *ion_system_alloc_file(unsigned long len, bool uncached)
{
	struct dma_heap *heap = uncached ? ion_system_uncached_heap : ion_system_heap;
	struct dma_buf *dmabuf;

	dmabuf = dma_heap_buffer_alloc(heap, len, O_RDWR, 0);
	if (IS_ERR(dmabuf))
		return ERR_CAST(dmabuf);

	return dmabuf->file;
}

static long ion_system_alloc(struct ion_allocation_data __user *arg)
{
	struct ion_allocation_data data;
	unsigned long len;

	if (copy_from_user(&data, arg, sizeof(data)))
		return -EFAULT;
	if (data.len > ULONG_MAX - (PAGE_SIZE - 1) || !data.len)
		return -EINVAL;
	if (!(data.heap_id_mask & BIT(ION_SYSTEM_HEAP_ID)))
		return -ENODEV;
	/* The system heap already allocates directly from the buddy allocator. */
	if (data.flags & ~(ION_FLAG_CACHED | ION_FLAG_POOL_FORCE_ALLOC))
		return -EINVAL;

	len = PAGE_ALIGN(data.len);
	if (len / PAGE_SIZE > totalram_pages() / 2)
		return -ENOMEM;

	FD_PREPARE(fdf, O_CLOEXEC, ion_system_alloc_file(len, !(data.flags & ION_FLAG_CACHED)));
	if (fdf.err)
		return fdf.err;
	if (put_user(fd_prepare_fd(fdf), &arg->fd))
		return -EFAULT;

	fd_publish(fdf);
	return 0;
}

static long ion_system_query(struct ion_heap_query __user *arg)
{
	static const struct ion_heap_data heap = {
		.name = "system",
		.type = ION_HEAP_TYPE_SYSTEM,
		.heap_id = ION_SYSTEM_HEAP_ID,
	};
	struct ion_heap_query query;

	if (copy_from_user(&query, arg, offsetofend(struct ion_heap_query, heaps)))
		return -EFAULT;
	if (!query.heaps)
		return put_user(1, &arg->cnt);
	if (!query.cnt)
		return -EINVAL;

	return copy_to_user(u64_to_user_ptr(query.heaps), &heap, sizeof(heap)) ?
		-EFAULT : 0;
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

	ret = misc_register(&ion_system_dev);
	if (!ret)
		return 0;

	dma_heap_put(ion_system_uncached_heap);
put_system_heap:
	dma_heap_put(ion_system_heap);
	return ret;
}
late_initcall(ion_system_init);

MODULE_IMPORT_NS("DMA_BUF");
