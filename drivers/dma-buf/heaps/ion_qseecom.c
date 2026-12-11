// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm ION v2 QSEECOM carveout heap
 *
 * The write-combined allocation model follows the Android ION CMA heap.
 * Copyright (C) 2012 Linaro Ltd.
 * Copyright (c) 2016-2020, The Linux Foundation. All rights reserved.
 */

#include <linux/dma-buf.h>
#include <linux/dma-direct.h>
#include <linux/dma-heap.h>
#include <linux/dma-mapping.h>
#include <linux/iosys-map.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>

#include "ion_qseecom.h"

struct ion_qseecom_buffer {
	struct device *dev;
	void *vaddr;
	dma_addr_t dma;
	struct sg_table table;
	struct scatterlist sgl;
};

static int ion_qseecom_attach(struct dma_buf *dmabuf,
			      struct dma_buf_attachment *attachment)
{
	struct ion_qseecom_buffer *buffer = dmabuf->priv;

	/* The carveout DMA addresses belong to the QSEE transport device. */
	return attachment->dev == buffer->dev ? 0 : -EXDEV;
}

static struct sg_table *ion_qseecom_map(struct dma_buf_attachment *attachment,
					enum dma_data_direction direction)
{
	struct ion_qseecom_buffer *buffer = attachment->dmabuf->priv;

	if (!buffer->table.sgl)
		return ERR_PTR(-ENXIO);

	/* Reuse the coherent mapping without creating a cached alias. */
	return &buffer->table;
}

static void ion_qseecom_unmap(struct dma_buf_attachment *attachment,
			      struct sg_table *table,
			      enum dma_data_direction direction)
{
}

static int ion_qseecom_mmap(struct dma_buf *dmabuf, struct vm_area_struct *vma)
{
	struct ion_qseecom_buffer *buffer = dmabuf->priv;

	if (!(vma->vm_flags & VM_SHARED))
		return -EINVAL;

	/* The kernel pool mapping is write-combined even on coherent buses. */
	vma->vm_page_prot = pgprot_writecombine(vma->vm_page_prot);
	return dma_mmap_wc(buffer->dev, vma, buffer->vaddr, buffer->dma,
			   dmabuf->size);
}

static int ion_qseecom_vmap(struct dma_buf *dmabuf, struct iosys_map *map)
{
	struct ion_qseecom_buffer *buffer = dmabuf->priv;

	iosys_map_set_vaddr(map, buffer->vaddr);
	return 0;
}

static void ion_qseecom_release(struct dma_buf *dmabuf)
{
	struct ion_qseecom_buffer *buffer = dmabuf->priv;

	dma_free_wc(buffer->dev, dmabuf->size, buffer->vaddr, buffer->dma);
	kfree(buffer);
}

static const struct dma_buf_ops ion_qseecom_buf_ops = {
	.attach = ion_qseecom_attach,
	.map_dma_buf = ion_qseecom_map,
	.unmap_dma_buf = ion_qseecom_unmap,
	.mmap = ion_qseecom_mmap,
	.vmap = ion_qseecom_vmap,
	.release = ion_qseecom_release,
};

bool qcom_ion_buffer_is_qseecom(const struct dma_buf *dmabuf)
{
	return dmabuf->ops == &ion_qseecom_buf_ops;
}

int qcom_ion_qseecom_get_phys(const struct dma_buf *dmabuf,
			      phys_addr_t *paddr, size_t *size)
{
	const struct ion_qseecom_buffer *buffer;

	if (!dmabuf || !paddr || !size || dmabuf->ops != &ion_qseecom_buf_ops)
		return -EINVAL;

	buffer = dmabuf->priv;
	if (!buffer || !buffer->dev || !buffer->vaddr || !dmabuf->size)
		return -EINVAL;

	*paddr = dma_to_phys(buffer->dev, buffer->dma);
	*size = dmabuf->size;
	return 0;
}
EXPORT_SYMBOL_GPL(qcom_ion_qseecom_get_phys);

struct dma_buf *ion_qseecom_alloc(struct device *dev, size_t len)
{
	DEFINE_DMA_BUF_EXPORT_INFO(exp_info);
	struct ion_qseecom_buffer *buffer;
	struct dma_buf *dmabuf;
	unsigned long pfn;

	buffer = kzalloc_obj(*buffer);
	if (!buffer)
		return ERR_PTR(-ENOMEM);

	buffer->dev = dev;
	buffer->vaddr = dma_alloc_wc(dev, len, &buffer->dma, GFP_KERNEL);
	if (!buffer->vaddr) {
		kfree(buffer);
		return ERR_PTR(-ENOMEM);
	}

	pfn = PHYS_PFN(dma_to_phys(dev, buffer->dma));
	if (pfn_valid(pfn)) {
		sg_init_table(&buffer->sgl, 1);
		sg_set_page(&buffer->sgl, pfn_to_page(pfn), len, 0);
		sg_dma_address(&buffer->sgl) = buffer->dma;
		sg_dma_len(&buffer->sgl) = len;
		buffer->table.sgl = &buffer->sgl;
		buffer->table.nents = 1;
		buffer->table.orig_nents = 1;
	}

	exp_info.exp_name = "qsecom";
	exp_info.ops = &ion_qseecom_buf_ops;
	exp_info.size = len;
	exp_info.flags = O_RDWR;
	exp_info.priv = buffer;
	dmabuf = dma_buf_export(&exp_info);
	if (IS_ERR(dmabuf)) {
		dma_free_wc(dev, len, buffer->vaddr, buffer->dma);
		kfree(buffer);
	}

	return dmabuf;
}

static bool ion_qseecom_pool_owned;

struct device *__init ion_qseecom_pool_init(void)
{
	struct device_node *node __free(device_node) =
		of_find_compatible_node(NULL, NULL, "qcom,sm8150-qseecom");
	struct device_node *pool __free(device_node) = NULL;
	struct platform_device *pdev;
	int ret;

	if (!node)
		return NULL;

	pool = of_parse_phandle(node, "memory-region", 0);
	if (!pool || !of_property_present(pool, "no-map") ||
	    !of_device_is_compatible(pool, "shared-dma-pool") ||
	    of_property_present(pool, "reusable"))
		return ERR_PTR(-EINVAL);

	pdev = of_find_device_by_node(node);
	if (!pdev)
		return ERR_PTR(-ENODEV);

	if (!pdev->dev.dma_mem) {
		ret = of_reserved_mem_device_init(&pdev->dev);
		if (ret) {
			put_device(&pdev->dev);
			return ERR_PTR(ret);
		}
		ion_qseecom_pool_owned = true;
	}

	return &pdev->dev;
}

void __init ion_qseecom_pool_release(struct device *dev)
{
	if (!dev)
		return;

	if (ion_qseecom_pool_owned) {
		of_reserved_mem_device_release(dev);
		ion_qseecom_pool_owned = false;
	}
	put_device(dev);
}
