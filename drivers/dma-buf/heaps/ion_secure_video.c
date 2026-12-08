// SPDX-License-Identifier: GPL-2.0-only

#include <linux/cma.h>
#include <linux/dma-buf.h>
#include <linux/dma-buf/qcom_secure_buffer.h>
#include <linux/dma-map-ops.h>
#include <linux/dma-mapping.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/highmem.h>
#include <linux/list_sort.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/scatterlist.h>
#include <linux/sched/signal.h>
#include <linux/slab.h>
#include <uapi/linux/ion.h>

#include "ion_secure_video.h"

#ifndef ION_FLAG_CP_CAMERA
#define ION_FLAG_CP_CAMERA		BIT(21)
#endif
#ifndef ION_FLAG_CP_CAMERA_PREVIEW
#define ION_FLAG_CP_CAMERA_PREVIEW	BIT(27)
#endif

struct qcom_secure_buffer {
	struct sg_table pages;
	struct cma *cma;
	enum qcom_secure_buffer_type type;
	u32 ion_flags;
};

static const struct {
	enum qcom_secure_buffer_type type;
	u32 ion_flag;
} secure_video_domains[] = {
	{ QCOM_SECURE_BUFFER_DISPLAY, ION_FLAG_CP_SEC_DISPLAY },
	{ QCOM_SECURE_BUFFER_DISPLAY, ION_FLAG_CP_CAMERA },
	{ QCOM_SECURE_BUFFER_DISPLAY, ION_FLAG_CP_CAMERA_PREVIEW },
	{ QCOM_SECURE_BUFFER_BITSTREAM, ION_FLAG_CP_BITSTREAM },
	{ QCOM_SECURE_BUFFER_PIXEL, ION_FLAG_CP_PIXEL },
	{ QCOM_SECURE_BUFFER_NONPIXEL, ION_FLAG_CP_NON_PIXEL },
};

static struct cma *secure_video_cma __ro_after_init;
static bool secure_video_dt_available __ro_after_init;
static bool secure_video_return_failed;

void __init ion_secure_video_init(void)
{
	struct device_node *node __free(device_node) = NULL;
	struct reserved_mem *rmem;
	struct cma *cma;
	unsigned int i;

	for_each_compatible_node_scoped(ctx, NULL,
					"qcom,sm8150-venus-secure-context") {
		if (of_device_is_available(ctx)) {
			secure_video_dt_available = true;
			break;
		}
	}

	for_each_compatible_node_scoped(ctx, NULL, "qcom,sm8150-dpu-protected") {
		if (!of_device_is_available(ctx))
			continue;
		node = of_parse_phandle(ctx, "memory-region", 0);
		break;
	}

	/* Older OnePlus SM8150 trees identify the CMA area by compatible. */
	if (!node)
		node = of_find_compatible_node(NULL, NULL, "qcom,sm8150-secure-video-pool");
	if (!node || !of_device_is_available(node) ||
	    !of_device_is_compatible(node, "shared-dma-pool") ||
	    !of_property_read_bool(node, "reusable") ||
	    of_property_read_bool(node, "linux,cma-default"))
		return;

	rmem = of_reserved_mem_lookup(node);
	if (!rmem || !rmem->size || rmem->base > U32_MAX ||
	    rmem->size > (u64)U32_MAX + 1 - rmem->base)
		return;

	for (i = 0; (cma = dma_contiguous_get_area_by_idx(i)); i++) {
		if (cma_get_base(cma) == rmem->base &&
		    cma_get_size(cma) == rmem->size) {
			secure_video_cma = cma;
			return;
		}
	}
}

bool ion_secure_video_available(unsigned int heap_id)
{
	if (!secure_video_dt_available)
		return false;

	if (heap_id == ION_SECURE_DISPLAY_HEAP_ID && !secure_video_cma)
		return false;

	return qcom_scm_is_available();
}

static int qcom_secure_page_cmp(void *priv, const struct list_head *a,
				const struct list_head *b)
{
	const struct page *pa = list_entry(a, struct page, lru);
	const struct page *pb = list_entry(b, struct page, lru);
	unsigned long pfna = page_to_pfn(pa);
	unsigned long pfnb = page_to_pfn(pb);

	if (pfna < pfnb)
		return -1;
	if (pfna > pfnb)
		return 1;
	return 0;
}

static int qcom_secure_alloc_system_pages(struct sg_table *sgt, size_t len)
{
	static const unsigned int orders[] = { 9, 4, 0 };
	const gfp_t base_gfp = GFP_HIGHUSER | __GFP_ZERO | __GFP_ACCOUNT;
	unsigned int order_index = 0, nents = 0;
	struct page *page, *next;
	struct scatterlist *sg;
	LIST_HEAD(pages);
	int ret;

	while (len) {
		if (fatal_signal_pending(current)) {
			ret = -EINTR;
			goto free_pages;
		}

		for (page = NULL; order_index < ARRAY_SIZE(orders);
		     order_index++) {
			unsigned int order = orders[order_index];
			gfp_t gfp = base_gfp;

			if (len < (PAGE_SIZE << order))
				continue;
			if (order)
				gfp = (gfp & ~__GFP_RECLAIM) | __GFP_COMP |
				      __GFP_NOWARN | __GFP_NORETRY;

			page = alloc_pages(gfp, order);
			if (page)
				break;
		}
		if (!page) {
			ret = -ENOMEM;
			goto free_pages;
		}

		list_add_tail(&page->lru, &pages);
		len -= PAGE_SIZE << orders[order_index];
		nents++;
	}

	ret = sg_alloc_table(sgt, nents, GFP_KERNEL);
	if (ret)
		goto free_pages;

	if (nents > 1)
		list_sort(NULL, &pages, qcom_secure_page_cmp);

	sg = sgt->sgl;
	list_for_each_entry_safe(page, next, &pages, lru) {
		list_del(&page->lru);
		sg_set_page(sg, page, PAGE_SIZE << compound_order(page), 0);
		sg = sg_next(sg);
	}
	return 0;

free_pages:
	list_for_each_entry_safe(page, next, &pages, lru) {
		list_del(&page->lru);
		__free_pages(page, compound_order(page));
	}
	return ret;
}

static int qcom_secure_alloc_cma_pages(struct qcom_secure_buffer *buffer,
				      size_t len)
{
	unsigned int align = min(get_order(len), CONFIG_CMA_ALIGNMENT);
	unsigned long count = len >> PAGE_SHIFT;
	struct page *page;
	int ret;

	if (len > UINT_MAX || len > cma_get_size(buffer->cma))
		return -ENOMEM;
	ret = sg_alloc_table(&buffer->pages, 1, GFP_KERNEL);
	if (ret)
		return ret;

	page = cma_alloc(buffer->cma, count, align, true);
	if (!page) {
		sg_free_table(&buffer->pages);
		return -ENOMEM;
	}

	clear_pages(page_address(page), count);
	sg_set_page(buffer->pages.sgl, page, len, 0);
	return 0;
}

static void qcom_secure_scrub_and_free_sg(struct qcom_secure_buffer *buffer,
					  struct scatterlist *sg)
{
	struct page *page = sg_page(sg);
	unsigned int count = sg->length >> PAGE_SHIFT;

	/* Scrub protected contents after restoring HLOS access. */
	arch_sync_dma_for_cpu(sg_phys(sg), sg->length, DMA_FROM_DEVICE);
	mb();
	clear_pages(page_address(page), count);
	arch_dma_prep_coherent(page, sg->length);

	if (buffer->cma)
		cma_release(buffer->cma, page, count);
	else
		__free_pages(page, compound_order(page));
}

static int ion_secure_video_hyp_assign_sg(struct qcom_secure_buffer *buffer,
					  const struct qcom_scm_vmperm *dest,
					  unsigned int *assigned)
{
	struct scatterlist *sg = buffer->pages.sgl;
	unsigned int nents = buffer->pages.orig_nents;
	unsigned int idx = 0;

	*assigned = 0;

	while (idx < nents) {
		phys_addr_t run_phys = sg_phys(sg);
		size_t run_len = sg->length;
		unsigned int run_count = 1;
		u64 src = BIT_ULL(QCOM_SCM_VMID_HLOS);
		int ret;

		arch_dma_prep_coherent(sg_page(sg), sg->length);
		sg = sg_next(sg);

		while (idx + run_count < nents &&
		       sg_phys(sg) == run_phys + run_len &&
		       run_len <= SIZE_MAX - sg->length) {
			arch_dma_prep_coherent(sg_page(sg), sg->length);
			run_len += sg->length;
			run_count++;
			sg = sg_next(sg);
		}

		ret = qcom_scm_assign_mem(run_phys, run_len, &src, dest, 1);
		if (ret) {
			/* Include the range touched by the failed transaction. */
			*assigned = idx + run_count;
			return ret < 0 ? ret : -EIO;
		}

		idx += run_count;
		*assigned = idx;
	}

	return 0;
}

static void qcom_secure_return_pages(struct qcom_secure_buffer *buffer,
				    unsigned int transferred)
{
	const struct qcom_scm_vmperm host = {
		.vmid = QCOM_SCM_VMID_HLOS,
		.perm = QCOM_SCM_PERM_RWX,
	};
	struct scatterlist *sg = buffer->pages.sgl;
	unsigned int nents = buffer->pages.orig_nents;
	unsigned int idx = 0;

	while (idx < nents) {
		if (idx < transferred) {
			struct scatterlist *run_start = sg;
			struct scatterlist *cur;
			phys_addr_t run_phys = sg_phys(sg);
			size_t run_len = sg->length;
			unsigned int run_count = 1;
			unsigned int j;
			u64 src = BIT_ULL(buffer->type);
			int ret;

			sg = sg_next(sg);
			while (idx + run_count < transferred &&
			       idx + run_count < nents &&
			       sg_phys(sg) == run_phys + run_len &&
			       run_len <= SIZE_MAX - sg->length) {
				run_len += sg->length;
				run_count++;
				sg = sg_next(sg);
			}

			ret = qcom_scm_assign_mem(run_phys, run_len,
						  &src, &host, 1);
			if (!ret) {
				cur = run_start;
				for (j = 0; j < run_count; j++) {
					qcom_secure_scrub_and_free_sg(buffer,
								      cur);
					cur = sg_next(cur);
				}
			} else if (run_count > 1) {
				/*
				 * Retry individually in case only part of a
				 * coalesced run had been transferred.
				 */
				cur = run_start;
				for (j = 0; j < run_count; j++) {
					u64 entry_src = BIT_ULL(buffer->type);
					int entry_ret;

					entry_ret = qcom_scm_assign_mem(
						sg_phys(cur), cur->length,
						&entry_src, &host, 1);
					if (entry_ret) {
						WRITE_ONCE(secure_video_return_failed,
							   true);
						pr_err_ratelimited(
							"ion: retaining %u protected video pages: %d\n",
							cur->length >> PAGE_SHIFT,
							entry_ret);
					} else {
						qcom_secure_scrub_and_free_sg(
							buffer, cur);
					}
					cur = sg_next(cur);
				}
			} else {
				/* Keep pages with unconfirmed ownership. */
				WRITE_ONCE(secure_video_return_failed, true);
				pr_err_ratelimited("ion: retaining %u protected video pages: %d\n",
						   run_start->length >> PAGE_SHIFT,
						   ret);
			}

			idx += run_count;
		} else {
			struct page *page = sg_page(sg);
			unsigned int count = sg->length >> PAGE_SHIFT;

			if (buffer->cma)
				cma_release(buffer->cma, page, count);
			else
				__free_pages(page, compound_order(page));

			sg = sg_next(sg);
			idx++;
		}
	}
	sg_free_table(&buffer->pages);
	kfree(buffer);
}

static int qcom_secure_attach(struct dma_buf *dmabuf,
			      struct dma_buf_attachment *attachment)
{
	struct qcom_secure_buffer *buffer = dmabuf->priv;

	if (!qcom_video_secure_context(attachment->dev, buffer->type))
		return -EPERM;
	return 0;
}

static struct sg_table *
qcom_secure_map(struct dma_buf_attachment *attachment,
		enum dma_data_direction direction)
{
	struct qcom_secure_buffer *buffer = attachment->dmabuf->priv;
	struct scatterlist *sg, *dst;
	struct sg_table *mapped;
	unsigned int i;
	int ret;

	if (!qcom_video_secure_context(attachment->dev, buffer->type))
		return ERR_PTR(-EPERM);

	mapped = kmalloc_obj(*mapped);
	if (!mapped)
		return ERR_PTR(-ENOMEM);

	ret = sg_alloc_table(mapped, buffer->pages.orig_nents, GFP_KERNEL);
	if (ret)
		goto free_mapped;

	dst = mapped->sgl;
	for_each_sgtable_sg(&buffer->pages, sg, i) {
		sg_set_page(dst, sg_page(sg), sg->length, 0);
		dst = sg_next(dst);
	}

	ret = qcom_video_secure_map_sgtable(attachment->dev, mapped,
					     direction);
	if (ret)
		goto free_sg;
	return mapped;

free_sg:
	sg_free_table(mapped);
free_mapped:
	kfree(mapped);
	return ERR_PTR(ret);
}

static void qcom_secure_unmap(struct dma_buf_attachment *attachment,
			      struct sg_table *mapped,
			      enum dma_data_direction direction)
{
	dma_unmap_sgtable(attachment->dev, mapped, direction,
			  DMA_ATTR_SKIP_CPU_SYNC);
	sg_free_table(mapped);
	kfree(mapped);
}

static int qcom_secure_deny_cpu(struct dma_buf *dmabuf,
				enum dma_data_direction direction)
{
	return -EPERM;
}

static int qcom_secure_deny_cpu_partial(struct dma_buf *dmabuf,
					enum dma_data_direction direction,
					unsigned int offset, unsigned int len)
{
	return -EPERM;
}

static int qcom_secure_get_flags(struct dma_buf *dmabuf, unsigned long *flags)
{
	struct qcom_secure_buffer *buffer = dmabuf->priv;

	*flags = buffer->ion_flags;
	return 0;
}

static void qcom_secure_release(struct dma_buf *dmabuf)
{
	struct qcom_secure_buffer *buffer = dmabuf->priv;

	qcom_secure_return_pages(buffer, buffer->pages.orig_nents);
}

static const struct dma_buf_ops qcom_secure_buffer_ops = {
	.attach = qcom_secure_attach,
	.map_dma_buf = qcom_secure_map,
	.unmap_dma_buf = qcom_secure_unmap,
	.begin_cpu_access = qcom_secure_deny_cpu,
	.end_cpu_access = qcom_secure_deny_cpu,
	.begin_cpu_access_partial = qcom_secure_deny_cpu_partial,
	.end_cpu_access_partial = qcom_secure_deny_cpu_partial,
	.get_flags = qcom_secure_get_flags,
	.release = qcom_secure_release,
};

bool qcom_secure_buffer_owned(struct dma_buf *dmabuf,
			      enum qcom_secure_buffer_type type)
{
	struct qcom_secure_buffer *buffer;

	if (IS_ERR_OR_NULL(dmabuf) || dmabuf->ops != &qcom_secure_buffer_ops)
		return false;

	buffer = dmabuf->priv;
	return buffer->type == type;
}
EXPORT_SYMBOL_GPL(qcom_secure_buffer_owned);

const struct sg_table *qcom_secure_bitstream_sg_table(struct dma_buf *dmabuf)
{
	struct qcom_secure_buffer *buffer;

	if (!qcom_secure_buffer_owned(dmabuf, QCOM_SECURE_BUFFER_BITSTREAM))
		return NULL;

	buffer = dmabuf->priv;
	return &buffer->pages;
}
EXPORT_SYMBOL_GPL(qcom_secure_bitstream_sg_table);

const struct sg_table *qcom_secure_buffer_sg_table(struct dma_buf *dmabuf)
{
	struct qcom_secure_buffer *buffer;

	if (IS_ERR_OR_NULL(dmabuf) || dmabuf->ops != &qcom_secure_buffer_ops)
		return NULL;

	buffer = dmabuf->priv;
	return &buffer->pages;
}
EXPORT_SYMBOL_GPL(qcom_secure_buffer_sg_table);

static struct dma_buf *
qcom_secure_buffer_create(size_t len, enum qcom_secure_buffer_type type,
			  unsigned int heap_id, u32 flags)
{
	const struct qcom_scm_vmperm dest = {
		.vmid = type,
		.perm = type == QCOM_SECURE_BUFFER_DISPLAY ?
			QCOM_SCM_PERM_READ : QCOM_SCM_PERM_RW,
	};
	DEFINE_DMA_BUF_EXPORT_INFO(exp_info);
	struct qcom_secure_buffer *buffer;
	struct dma_buf *dmabuf;
	unsigned int assigned;
	int ret;

	if (!ion_secure_video_available(heap_id))
		return ERR_PTR(-ENODEV);
	if (READ_ONCE(secure_video_return_failed))
		return ERR_PTR(-EIO);
	if (!len || len > SIZE_MAX - (PAGE_SIZE - 1))
		return ERR_PTR(-EINVAL);
	len = PAGE_ALIGN(len);
	if ((len >> PAGE_SHIFT) > totalram_pages() / 2)
		return ERR_PTR(-ENOMEM);

	buffer = kzalloc_obj(*buffer);
	if (!buffer)
		return ERR_PTR(-ENOMEM);
	buffer->type = type;
	buffer->ion_flags = flags;

	if (heap_id == ION_SECURE_DISPLAY_HEAP_ID) {
		buffer->cma = secure_video_cma;
		ret = qcom_secure_alloc_cma_pages(buffer, len);
		exp_info.exp_name = ION_SECURE_DISPLAY_HEAP_NAME;
	} else {
		ret = qcom_secure_alloc_system_pages(&buffer->pages, len);
		exp_info.exp_name = ION_SECURE_HEAP_NAME;
	}
	if (ret) {
		kfree(buffer);
		return ERR_PTR(ret);
	}

	ret = ion_secure_video_hyp_assign_sg(buffer, &dest, &assigned);
	if (ret) {
		qcom_secure_return_pages(buffer, assigned);
		return ERR_PTR(ret);
	}

	exp_info.ops = &qcom_secure_buffer_ops;
	exp_info.size = len;
	exp_info.flags = O_RDWR;
	exp_info.priv = buffer;
	dmabuf = dma_buf_export(&exp_info);
	if (IS_ERR(dmabuf))
		qcom_secure_return_pages(buffer, buffer->pages.orig_nents);

	return dmabuf;
}

struct dma_buf *qcom_secure_buffer_alloc(size_t len,
					enum qcom_secure_buffer_type type)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(secure_video_domains); i++) {
		if (secure_video_domains[i].type == type)
			return qcom_secure_buffer_create(len, type,
					ION_SECURE_HEAP_ID, ION_FLAG_SECURE |
					secure_video_domains[i].ion_flag);
	}
	return ERR_PTR(-EINVAL);
}
EXPORT_SYMBOL_GPL(qcom_secure_buffer_alloc);

struct dma_buf *ion_secure_video_alloc(size_t len, unsigned int heap_id,
				       u32 flags)
{
	const u32 modifiers = ION_FLAG_CACHED | ION_FLAG_SECURE |
			      ION_FLAG_POOL_FORCE_ALLOC | ION_FLAG_ALLOW_NON_CONTIG;
	const u32 display_roles = ION_FLAG_CP_SEC_DISPLAY | ION_FLAG_CP_CAMERA |
				  ION_FLAG_CP_CAMERA_PREVIEW;
	const u32 pixel_roles = ION_FLAG_CP_PIXEL | ION_FLAG_CP_CAMERA |
				ION_FLAG_CP_CAMERA_PREVIEW;
	const u32 allowed_roles = display_roles | ION_FLAG_CP_BITSTREAM |
				  ION_FLAG_CP_PIXEL | ION_FLAG_CP_NON_PIXEL;
	u32 role = flags & ~modifiers;
	unsigned int i;

	if (!role || (role & ~allowed_roles))
		return ERR_PTR(-EINVAL);

	for (i = 0; i < ARRAY_SIZE(secure_video_domains); i++) {
		if (secure_video_domains[i].ion_flag == role)
			return qcom_secure_buffer_create(len,
					secure_video_domains[i].type, heap_id,
					flags);
	}

	if (!(role & ~display_roles))
		return qcom_secure_buffer_create(len,
				QCOM_SECURE_BUFFER_DISPLAY, heap_id, flags);
	if (!(role & ~pixel_roles))
		return qcom_secure_buffer_create(len,
				QCOM_SECURE_BUFFER_PIXEL, heap_id, flags);

	return ERR_PTR(-EINVAL);
}

MODULE_IMPORT_NS("DMA_BUF");
