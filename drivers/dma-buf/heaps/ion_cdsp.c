// SPDX-License-Identifier: GPL-2.0-only
/* SM8150 CP_CDSP secure carveout for the legacy Qualcomm ION ABI. */

#include <linux/dma-buf.h>
#include <linux/dma-buf/ion-cdsp.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/genalloc.h>
#include <linux/io.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/oneplus/guacamole.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <uapi/linux/ion.h>

#include "ion_cdsp.h"

struct ion_cdsp_buffer {
	phys_addr_t addr;
};

static struct gen_pool *ion_cdsp_pool __ro_after_init;

/* Firmware owns the whole region. No CPU or ordinary DMA mapping exists. */
static int ion_cdsp_attach(struct dma_buf *dmabuf,
			   struct dma_buf_attachment *attachment)
{
	return -EPERM;
}

static struct sg_table *ion_cdsp_map(struct dma_buf_attachment *attachment,
				     enum dma_data_direction direction)
{
	return ERR_PTR(-EPERM);
}

static void ion_cdsp_unmap(struct dma_buf_attachment *attachment,
			   struct sg_table *table,
			   enum dma_data_direction direction)
{
}

static int ion_cdsp_deny_cpu(struct dma_buf *dmabuf,
			     enum dma_data_direction direction)
{
	return -EPERM;
}

static int ion_cdsp_deny_cpu_partial(struct dma_buf *dmabuf,
				     enum dma_data_direction direction,
				     unsigned int offset, unsigned int len)
{
	return -EPERM;
}

static int ion_cdsp_get_flags(struct dma_buf *dmabuf, unsigned long *flags)
{
	*flags = ION_FLAG_CP_CDSP;
	return 0;
}

static void ion_cdsp_release(struct dma_buf *dmabuf)
{
	struct ion_cdsp_buffer *buffer = dmabuf->priv;

	gen_pool_free(ion_cdsp_pool, buffer->addr, dmabuf->size);
	kfree(buffer);
}

static const struct dma_buf_ops ion_cdsp_ops = {
	.attach = ion_cdsp_attach,
	.map_dma_buf = ion_cdsp_map,
	.unmap_dma_buf = ion_cdsp_unmap,
	.begin_cpu_access = ion_cdsp_deny_cpu,
	.end_cpu_access = ion_cdsp_deny_cpu,
	.begin_cpu_access_partial = ion_cdsp_deny_cpu_partial,
	.end_cpu_access_partial = ion_cdsp_deny_cpu_partial,
	.get_flags = ion_cdsp_get_flags,
	.release = ion_cdsp_release,
};

int ion_cdsp_get_phys(struct dma_buf *dmabuf, phys_addr_t *addr, size_t *len)
{
	struct ion_cdsp_buffer *buffer;

	if (!addr || !len || IS_ERR_OR_NULL(dmabuf) ||
	    dmabuf->ops != &ion_cdsp_ops)
		return -EINVAL;

	buffer = dmabuf->priv;
	*addr = buffer->addr;
	*len = dmabuf->size;
	return 0;
}
EXPORT_SYMBOL_GPL(ion_cdsp_get_phys);

struct dma_buf *ion_cdsp_alloc(size_t len)
{
	DEFINE_DMA_BUF_EXPORT_INFO(info);
	struct ion_cdsp_buffer *buffer;
	struct dma_buf *dmabuf;

	if (!ion_cdsp_pool)
		return ERR_PTR(-ENODEV);
	if (!len || !PAGE_ALIGNED(len))
		return ERR_PTR(-EINVAL);
	if (len > gen_pool_size(ion_cdsp_pool))
		return ERR_PTR(-ENOMEM);

	buffer = kmalloc_obj(*buffer);
	if (!buffer)
		return ERR_PTR(-ENOMEM);
	buffer->addr = gen_pool_alloc(ion_cdsp_pool, len);
	if (!buffer->addr) {
		kfree(buffer);
		return ERR_PTR(-ENOMEM);
	}

	info.exp_name = ION_SECURE_CARVEOUT_HEAP_NAME;
	info.ops = &ion_cdsp_ops;
	info.size = len;
	info.flags = O_RDWR;
	info.priv = buffer;
	dmabuf = dma_buf_export(&info);
	if (IS_ERR(dmabuf)) {
		gen_pool_free(ion_cdsp_pool, buffer->addr, len);
		kfree(buffer);
	}
	return dmabuf;
}

int __init ion_cdsp_init(void)
{
	const struct qcom_scm_vmperm dest = {
		.vmid = QCOM_SCM_VMID_CP_CDSP,
		.perm = QCOM_SCM_PERM_RWX,
	};
	u64 src = BIT_ULL(QCOM_SCM_VMID_HLOS);
	struct device_node *node __free(device_node) = NULL;
	struct reserved_mem *rmem;
	struct gen_pool *pool;
	void __iomem *base;
	int ret;

	if (!oneplus_sm8150_machine())
		return -ENODEV;

	/* The two OnePlus boards reserve precisely this range for CP_CDSP. */
	node = of_find_node_by_path("/reserved-memory/memory@a4c00000");
	if (!of_device_is_available(node) ||
	    !of_property_present(node, "no-map") ||
	    of_property_present(node, "reusable") ||
	    of_property_present(node, "compatible"))
		return -EINVAL;

	rmem = of_reserved_mem_lookup(node);
	if (!rmem || rmem->ops || rmem->base != 0xa4c00000 ||
	    rmem->size != 60 * SZ_1M)
		return -EINVAL;
	if (!qcom_scm_is_available())
		return -EPROBE_DEFER;

	pool = gen_pool_create(PAGE_SHIFT, NUMA_NO_NODE);
	if (!pool)
		return -ENOMEM;
	ret = gen_pool_add(pool, rmem->base, rmem->size, NUMA_NO_NODE);
	if (ret)
		goto destroy;

	/*
	 * As in msm 4.14, clear once while HLOS owns the region. Assign
	 * it as a unit, then recycle only offsets within this secure pool.
	 * Never touch the contents after the assignment attempt.
	 */
	base = ioremap_wc(rmem->base, rmem->size);
	if (!base) {
		ret = -ENOMEM;
		goto destroy;
	}
	memset_io(base, 0, rmem->size);
	/* Drain write-combined stores before giving up HLOS access. */
	wmb();
	iounmap(base);

	ret = qcom_scm_assign_mem(rmem->base, rmem->size, &src, &dest, 1);
	if (ret)
		goto destroy;

	ion_cdsp_pool = pool;
	return 0;

destroy:
	gen_pool_destroy(pool);
	return ret;
}
