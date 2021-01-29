// SPDX-License-Identifier: GPL-2.0
/*
 * DMABUF System heap exporter
 *
 * Copyright (C) 2011 Google, Inc.
 * Copyright (C) 2019, 2020 Linaro Ltd.
 *
 * Portions based off of Andrew Davis' SRAM heap:
 * Copyright (C) 2019 Texas Instruments Incorporated - http://www.ti.com/
 *	Andrew F. Davis <afd@ti.com>
 */

#include <linux/atomic.h>
#include <linux/cc_platform.h>
#include <linux/dma-buf.h>
#include <linux/dma-direct.h>
#include <linux/dma-map-ops.h>
#include <linux/dma-mapping.h>
#include <linux/dma-heap.h>
#include <linux/err.h>
#include <linux/highmem.h>
#include <linux/iommu.h>
#include <linux/iommu-dma.h>
#include <linux/mem_encrypt.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/pgtable.h>
#include <linux/printk.h>
#include <linux/scatterlist.h>
#include <linux/sched/signal.h>
#include <linux/set_memory.h>
#include <linux/shrinker.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/swiotlb.h>
#include <linux/vmalloc.h>
#include <linux/vmstat.h>
#include <linux/workqueue.h>

struct system_heap_priv {
	bool uncached;
	bool cc_shared;
};

struct system_heap_buffer {
	struct dma_heap *heap;
	struct list_head attachments;
	struct list_head free_attachments;
	struct mutex lock;
	struct work_struct free_work;
	unsigned long len;
	struct sg_table sg_table;
	int vmap_cnt;
	void *vaddr;
	bool uncached;
	bool cc_shared;
};

struct dma_heap_attachment {
	struct device *dev;
	struct sg_table table;
	struct list_head list;
	bool mapped;
	bool uncached;
	bool cc_shared;
};

struct sys_page_pool {
	spinlock_t lock;
	struct list_head items;
	int count;
	unsigned int order;
};

#define cc_shared_buffer(b) (IS_ENABLED(CONFIG_DMABUF_HEAPS_SYSTEM_CC_SHARED) && \
				(b)->cc_shared)

#define LOW_ORDER_GFP (GFP_HIGHUSER | __GFP_COMP)
#define HIGH_ORDER_GFP (((GFP_HIGHUSER | __GFP_NOWARN \
				| __GFP_NORETRY) & ~__GFP_RECLAIM) \
				| __GFP_COMP)
static const gfp_t order_flags[] = {HIGH_ORDER_GFP, HIGH_ORDER_GFP, LOW_ORDER_GFP};
/*
 * The selection of the orders used for allocation (2MB, 64K, 4K) is designed
 * to match with the LPAE block sizes found in IOMMUs. Using order 9 and order 4
 * pages instead of order 0 pages significantly reduces TLB pressure and time
 * spent updating page tables.
 */
static const unsigned int orders[] = {9, 4, 0};
#define NUM_ORDERS ARRAY_SIZE(orders)
#define SYS_POOL_MAX_PAGES (SZ_128M >> PAGE_SHIFT)

static struct sys_page_pool cached_pools[NUM_ORDERS];
static struct sys_page_pool uncached_pools[NUM_ORDERS];
static atomic_long_t sys_pool_total_pages = ATOMIC_LONG_INIT(0);
static struct shrinker *sys_heap_shrinker;
static struct workqueue_struct *system_heap_free_wq __ro_after_init;
static struct kmem_cache *sys_buf_cache __ro_after_init;

static int order_to_index(unsigned int order)
{
	int i;

	for (i = 0; i < NUM_ORDERS; i++) {
		if (order == orders[i])
			return i;
	}
	return -1;
}

static void sys_page_pool_init(struct sys_page_pool *pool, unsigned int order)
{
	spin_lock_init(&pool->lock);
	INIT_LIST_HEAD(&pool->items);
	pool->count = 0;
	pool->order = order;
}

static struct page *sys_page_pool_fetch(struct sys_page_pool *pool)
{
	struct page *page = NULL;
	long nr_pages = 1L << pool->order;

	if (!READ_ONCE(pool->count))
		return NULL;

	spin_lock(&pool->lock);
	if (pool->count) {
		page = list_first_entry(&pool->items, struct page, lru);
		list_del(&page->lru);
		WRITE_ONCE(pool->count, pool->count - 1);
		atomic_long_sub(nr_pages, &sys_pool_total_pages);
		mod_node_page_state(page_pgdat(page),
				    NR_KERNEL_MISC_RECLAIMABLE,
				    -nr_pages);
	}
	spin_unlock(&pool->lock);

	return page;
}

static bool sys_page_pool_add(struct sys_page_pool *pool, struct page *page)
{
	long nr_pages = 1L << pool->order;

	if (atomic_long_read(&sys_pool_total_pages) + nr_pages > SYS_POOL_MAX_PAGES)
		return false;

	spin_lock(&pool->lock);
	list_add_tail(&page->lru, &pool->items);
	WRITE_ONCE(pool->count, pool->count + 1);
	atomic_long_add(nr_pages, &sys_pool_total_pages);
	mod_node_page_state(page_pgdat(page), NR_KERNEL_MISC_RECLAIMABLE,
			    nr_pages);
	spin_unlock(&pool->lock);

	return true;
}

static unsigned long sys_page_pool_shrink(struct sys_page_pool *pool,
					  unsigned long nr_to_scan)
{
	unsigned long nr_pages = 1UL << pool->order;
	unsigned long freed = 0;
	struct page *page, *tmp;
	LIST_HEAD(to_free);

	if (!READ_ONCE(pool->count))
		return 0;

	spin_lock(&pool->lock);
	while (freed < nr_to_scan && pool->count) {
		page = list_first_entry(&pool->items, struct page, lru);
		list_move(&page->lru, &to_free);
		WRITE_ONCE(pool->count, pool->count - 1);
		atomic_long_sub(nr_pages, &sys_pool_total_pages);
		mod_node_page_state(page_pgdat(page),
				    NR_KERNEL_MISC_RECLAIMABLE,
				    -(long)nr_pages);
		freed += nr_pages;
	}
	spin_unlock(&pool->lock);

	list_for_each_entry_safe(page, tmp, &to_free, lru) {
		list_del(&page->lru);
		__free_pages(page, pool->order);
	}

	return freed;
}

static unsigned long sys_heap_shrink_count(struct shrinker *shrinker,
					   struct shrink_control *sc)
{
	long total = atomic_long_read(&sys_pool_total_pages);

	return total > 0 ? total : 0;
}

static unsigned long sys_heap_shrink_scan(struct shrinker *shrinker,
					  struct shrink_control *sc)
{
	unsigned long nr_to_scan = sc->nr_to_scan;
	unsigned long freed = 0;
	int i;

	for (i = NUM_ORDERS - 1; i >= 0 && freed < nr_to_scan; i--) {
		freed += sys_page_pool_shrink(&cached_pools[i],
					      nr_to_scan - freed);
		if (freed >= nr_to_scan)
			break;
		freed += sys_page_pool_shrink(&uncached_pools[i],
					      nr_to_scan - freed);
	}

	if (freed > sc->nr_scanned)
		sc->nr_scanned = freed;

	return freed ? freed : SHRINK_STOP;
}

static void system_heap_zero_page(struct page *page, unsigned int order)
{
	unsigned int i, nr_pages = 1U << order;

	if (PageHighMem(page)) {
		for (i = 0; i < nr_pages; i++)
			clear_highpage(page + i);
	} else {
		clear_pages(page_address(page), nr_pages);
	}
}

static bool page_needs_swiotlb_bounce(struct device *dev, dma_addr_t dma_addr)
{
	phys_addr_t paddr;

	if (use_dma_iommu(dev)) {
		struct iommu_domain *domain = iommu_get_domain_for_dev(dev);

		paddr = domain ? iommu_iova_to_phys(domain, dma_addr) :
				 dma_to_phys(dev, dma_addr);
	} else {
		paddr = dma_to_phys(dev, dma_addr);
	}

	return !!swiotlb_find_pool(dev, paddr);
}

static int system_heap_clean_page(struct device *dev, struct page *page,
				  unsigned int order)
{
	size_t size = PAGE_SIZE << order;
	dma_addr_t dma_addr;
	int ret = 0;

	dma_addr = dma_map_page_attrs(dev, page, 0, size, DMA_TO_DEVICE, 0);
	if (dma_mapping_error(dev, dma_addr))
		return -ENOMEM;

	if (page_needs_swiotlb_bounce(dev, dma_addr))
		ret = -EINVAL;

	dma_unmap_page_attrs(dev, dma_addr, size, DMA_TO_DEVICE,
			     DMA_ATTR_SKIP_CPU_SYNC);
	return ret;
}

static int system_heap_set_page_decrypted(struct page *page)
{
	unsigned long addr = (unsigned long)page_address(page);
	unsigned int nr_pages = 1 << compound_order(page);
	int ret;

	ret = set_memory_decrypted(addr, nr_pages);
	if (ret)
		pr_warn_ratelimited("dma-buf system heap: failed to decrypt page at %p\n",
				    page_address(page));

	return ret;
}

static int system_heap_set_page_encrypted(struct page *page)
{
	unsigned long addr = (unsigned long)page_address(page);
	unsigned int nr_pages = 1 << compound_order(page);
	int ret;

	ret = set_memory_encrypted(addr, nr_pages);
	if (ret)
		pr_warn_ratelimited("dma-buf system heap: failed to re-encrypt page at %p, leaking memory\n",
				    page_address(page));

	return ret;
}

static int dup_sg_table(struct sg_table *from, struct sg_table *to)
{
	unsigned int nents = from->orig_nents;
	struct scatterlist *d, *s;
	int ret;

	ret = sg_alloc_table(to, nents, GFP_KERNEL);
	if (ret)
		return ret;

	for (d = to->sgl, s = from->sgl;
	     nents > SG_MAX_SINGLE_ALLOC;
	     nents -= SG_MAX_SINGLE_ALLOC - 1,
	     d = sg_chain_ptr(&d[SG_MAX_SINGLE_ALLOC - 1]),
	     s = sg_chain_ptr(&s[SG_MAX_SINGLE_ALLOC - 1]))
		memcpy(d, s, (SG_MAX_SINGLE_ALLOC - 1) * sizeof(*d));

	if (nents)
		memcpy(d, s, nents * sizeof(*d));

	return 0;
}

static int system_heap_attach(struct dma_buf *dmabuf,
			      struct dma_buf_attachment *attachment)
{
	struct system_heap_buffer *buffer = dmabuf->priv;
	struct dma_heap_attachment *a;
	int ret;

	mutex_lock(&buffer->lock);
	if (!list_empty(&buffer->free_attachments)) {
		a = list_first_entry(&buffer->free_attachments,
				     struct dma_heap_attachment, list);
		list_del(&a->list);
		a->dev = attachment->dev;
		a->mapped = false;
		a->table.nents = a->table.orig_nents;
#ifdef CONFIG_NEED_SG_DMA_FLAGS
		a->table.sgl->dma_flags = 0;
#endif
		list_add(&a->list, &buffer->attachments);
		mutex_unlock(&buffer->lock);
		attachment->priv = a;
		return 0;
	}
	mutex_unlock(&buffer->lock);

	a = kzalloc_obj(*a);
	if (!a)
		return -ENOMEM;

	ret = dup_sg_table(&buffer->sg_table, &a->table);
	if (ret) {
		kfree(a);
		return ret;
	}

	a->dev = attachment->dev;
	INIT_LIST_HEAD(&a->list);
	a->mapped = false;
	a->uncached = buffer->uncached;
	a->cc_shared = buffer->cc_shared;

	attachment->priv = a;

	mutex_lock(&buffer->lock);
	list_add(&a->list, &buffer->attachments);
	mutex_unlock(&buffer->lock);

	return 0;
}

static void system_heap_detach(struct dma_buf *dmabuf,
			       struct dma_buf_attachment *attachment)
{
	struct system_heap_buffer *buffer = dmabuf->priv;
	struct dma_heap_attachment *a = attachment->priv;

	mutex_lock(&buffer->lock);
	list_move(&a->list, &buffer->free_attachments);
	mutex_unlock(&buffer->lock);
}

static bool needs_swiotlb_bounce(struct device *dev, struct sg_table *table)
{
	struct iommu_domain *domain = NULL;
	struct scatterlist *sg;
	int i;

	/*
	 * dma-iommu returns IOVAs, which translate through the IOMMU domain.
	 * Any other device is assumed to use dma-direct, whose DMA addresses
	 * translate via dma_to_phys(). Devices with their own dma_map_ops
	 * are not supported.
	 */
	if (use_dma_iommu(dev)) {
		/*
		 * dma-iommu only bounces on its SWIOTLB path, which marks the
		 * table. If it's unmarked, nothing was bounced.
		 */
		if (!sg_dma_is_swiotlb(table->sgl))
			return false;
		domain = iommu_get_domain_for_dev(dev);
	}

	for_each_sgtable_dma_sg(table, sg, i) {
		phys_addr_t paddr = domain ?
				    iommu_iova_to_phys(domain, sg_dma_address(sg)) :
				    dma_to_phys(dev, sg_dma_address(sg));

		if (swiotlb_find_pool(dev, paddr))
			return true;
	}
	return false;
}

static struct sg_table *system_heap_map_dma_buf(struct dma_buf_attachment *attachment,
						enum dma_data_direction direction)
{
	struct dma_heap_attachment *a = attachment->priv;
	struct sg_table *table = &a->table;
	unsigned long attrs;
	int ret;

	attrs = cc_shared_buffer(a) ? DMA_ATTR_CC_SHARED : 0;
	attrs |= attachment->dma_map_attrs;
	if (a->uncached) {
		if (get_dma_ops(a->dev) && !use_dma_iommu(a->dev))
			return ERR_PTR(-EOPNOTSUPP);
		attrs |= DMA_ATTR_SKIP_CPU_SYNC;
	}

	ret = dma_map_sgtable(attachment->dev, table, direction, attrs);
	if (ret)
		return ERR_PTR(ret);

	if (a->uncached && needs_swiotlb_bounce(attachment->dev, table)) {
		pr_err("Cannot map uncached system heap buffer for %s, as it requires SWIOTLB",
			dev_name(attachment->dev));
		dma_unmap_sgtable(attachment->dev, table, direction, attrs);
		return ERR_PTR(-EINVAL);
	}

	a->mapped = true;
	return table;
}

static void system_heap_unmap_dma_buf(struct dma_buf_attachment *attachment,
				      struct sg_table *table,
				      enum dma_data_direction direction)
{
	struct dma_heap_attachment *a = attachment->priv;
	unsigned long attrs;

	attrs = attachment->dma_map_attrs;
	if (a->uncached)
		attrs |= DMA_ATTR_SKIP_CPU_SYNC;
	a->mapped = false;
	dma_unmap_sgtable(attachment->dev, table, direction, attrs);
}

static int system_heap_dma_buf_begin_cpu_access(struct dma_buf *dmabuf,
						enum dma_data_direction direction)
{
	struct system_heap_buffer *buffer = dmabuf->priv;
	struct dma_heap_attachment *a;

	if (buffer->uncached && !READ_ONCE(buffer->vmap_cnt))
		return 0;

	mutex_lock(&buffer->lock);

	if (buffer->vmap_cnt)
		invalidate_kernel_vmap_range(buffer->vaddr, buffer->len);

	if (!buffer->uncached) {
		list_for_each_entry(a, &buffer->attachments, list) {
			if (!a->mapped)
				continue;
			dma_sync_sgtable_for_cpu(a->dev, &a->table, direction);
		}
	}
	mutex_unlock(&buffer->lock);

	return 0;
}

static int system_heap_dma_buf_end_cpu_access(struct dma_buf *dmabuf,
					      enum dma_data_direction direction)
{
	struct system_heap_buffer *buffer = dmabuf->priv;
	struct dma_heap_attachment *a;

	if (buffer->uncached && !READ_ONCE(buffer->vmap_cnt))
		return 0;

	mutex_lock(&buffer->lock);

	if (buffer->vmap_cnt)
		flush_kernel_vmap_range(buffer->vaddr, buffer->len);

	if (!buffer->uncached) {
		list_for_each_entry(a, &buffer->attachments, list) {
			if (!a->mapped)
				continue;
			dma_sync_sgtable_for_device(a->dev, &a->table, direction);
		}
	}
	mutex_unlock(&buffer->lock);

	return 0;
}

static int system_heap_mmap(struct dma_buf *dmabuf, struct vm_area_struct *vma)
{
	struct system_heap_buffer *buffer = dmabuf->priv;
	struct sg_table *table = &buffer->sg_table;
	unsigned long addr = vma->vm_start;
	unsigned long pgoff = vma->vm_pgoff;
	struct scatterlist *sg;
	pgprot_t prot;
	int i, ret;

	if (buffer->uncached)
		vma->vm_page_prot = pgprot_writecombine(vma->vm_page_prot);

	prot = vma->vm_page_prot;
	if (cc_shared_buffer(buffer))
		prot = pgprot_decrypted(prot);

	for_each_sgtable_sg(table, sg, i) {
		unsigned long n = sg->length >> PAGE_SHIFT;

		if (pgoff < n)
			break;
		pgoff -= n;
	}

	for (; sg && addr < vma->vm_end; sg = sg_next(sg)) {
		unsigned long n = (sg->length >> PAGE_SHIFT) - pgoff;
		struct page *page = sg_page(sg) + pgoff;
		unsigned long size = n << PAGE_SHIFT;

		if (addr + size > vma->vm_end)
			size = vma->vm_end - addr;

		ret = remap_pfn_range(vma, addr, page_to_pfn(page), size, prot);
		if (ret)
			return ret;

		addr += size;
		pgoff = 0;
	}

	return 0;
}

static void *system_heap_do_vmap(struct system_heap_buffer *buffer)
{
	struct sg_table *table = &buffer->sg_table;
	int npages = PAGE_ALIGN(buffer->len) / PAGE_SIZE;
	struct page **pages = kvmalloc_array(npages, sizeof(*pages), GFP_KERNEL);
	struct page **tmp = pages;
	struct sg_page_iter piter;
	pgprot_t prot;
	void *vaddr;

	if (!pages)
		return ERR_PTR(-ENOMEM);

	for_each_sgtable_page(table, &piter, 0) {
		WARN_ON(tmp - pages >= npages);
		*tmp++ = sg_page_iter_page(&piter);
	}

	prot = PAGE_KERNEL;
	if (buffer->uncached)
		prot = pgprot_writecombine(prot);
	if (cc_shared_buffer(buffer))
		prot = pgprot_decrypted(prot);
	vaddr = vmap(pages, npages, VM_MAP, prot);
	kvfree(pages);

	if (!vaddr)
		return ERR_PTR(-ENOMEM);

	return vaddr;
}

static int system_heap_vmap(struct dma_buf *dmabuf, struct iosys_map *map)
{
	struct system_heap_buffer *buffer = dmabuf->priv;
	void *vaddr;
	int ret = 0;

	mutex_lock(&buffer->lock);
	if (buffer->vmap_cnt) {
		WRITE_ONCE(buffer->vmap_cnt, buffer->vmap_cnt + 1);
		iosys_map_set_vaddr(map, buffer->vaddr);
		goto out;
	}

	vaddr = system_heap_do_vmap(buffer);
	if (IS_ERR(vaddr)) {
		ret = PTR_ERR(vaddr);
		goto out;
	}

	buffer->vaddr = vaddr;
	WRITE_ONCE(buffer->vmap_cnt, buffer->vmap_cnt + 1);
	iosys_map_set_vaddr(map, buffer->vaddr);
out:
	mutex_unlock(&buffer->lock);

	return ret;
}

static void system_heap_vunmap(struct dma_buf *dmabuf, struct iosys_map *map)
{
	struct system_heap_buffer *buffer = dmabuf->priv;
	int cnt;

	mutex_lock(&buffer->lock);
	cnt = buffer->vmap_cnt - 1;
	WRITE_ONCE(buffer->vmap_cnt, cnt);
	if (!cnt) {
		vunmap(buffer->vaddr);
		buffer->vaddr = NULL;
	}
	mutex_unlock(&buffer->lock);
	iosys_map_clear(map);
}

static void system_heap_free_work(struct work_struct *work)
{
	struct system_heap_buffer *buffer =
		container_of(work, struct system_heap_buffer, free_work);
	struct device *uncached_dev =
		buffer->uncached ? dma_heap_get_dev(buffer->heap) : NULL;
	struct sys_page_pool *pools = NULL;
	struct dma_heap_attachment *a, *tmp_a;
	struct sg_table *table = &buffer->sg_table;
	struct scatterlist *sg;
	int i;

	list_for_each_entry_safe(a, tmp_a, &buffer->free_attachments, list) {
		list_del(&a->list);
		sg_free_table(&a->table);
		kfree(a);
	}

	if (!cc_shared_buffer(buffer) && !mem_accounting)
		pools = buffer->uncached ? uncached_pools : cached_pools;

	for_each_sgtable_sg(table, sg, i) {
		struct page *page = sg_page(sg);
		unsigned int order = compound_order(page);
		long nr_pages = 1L << order;

		/*
		 * Intentionally leak pages that cannot be re-encrypted
		 * to prevent shared memory from being reused.
		 */
		if (cc_shared_buffer(buffer) &&
		    system_heap_set_page_encrypted(page))
			continue;

		if (pools &&
		    atomic_long_read(&sys_pool_total_pages) + nr_pages <=
		    SYS_POOL_MAX_PAGES) {
			int order_idx = order_to_index(order);

			if (order_idx >= 0) {
				system_heap_zero_page(page, order);
				if (!uncached_dev ||
				    !system_heap_clean_page(uncached_dev, page,
							    order)) {
					if (sys_page_pool_add(&pools[order_idx],
							      page))
						continue;
				}
			}
		}

		__free_pages(page, order);
	}

	sg_free_table(table);
	mutex_destroy(&buffer->lock);
	kmem_cache_free(sys_buf_cache, buffer);
}

static void system_heap_dma_buf_release(struct dma_buf *dmabuf)
{
	struct system_heap_buffer *buffer = dmabuf->priv;

	queue_work(system_heap_free_wq, &buffer->free_work);
}

static const struct dma_buf_ops system_heap_buf_ops = {
	.attach = system_heap_attach,
	.detach = system_heap_detach,
	.map_dma_buf = system_heap_map_dma_buf,
	.unmap_dma_buf = system_heap_unmap_dma_buf,
	.begin_cpu_access = system_heap_dma_buf_begin_cpu_access,
	.end_cpu_access = system_heap_dma_buf_end_cpu_access,
	.mmap = system_heap_mmap,
	.vmap = system_heap_vmap,
	.vunmap = system_heap_vunmap,
	.release = system_heap_dma_buf_release,
};

static struct page *alloc_largest_available(struct sys_page_pool *pools,
					    unsigned long size,
					    unsigned int max_order,
					    bool *from_pool)
{
	struct page *page;
	int i;

	for (i = 0; i < NUM_ORDERS; i++) {
		gfp_t flags;

		if (size < (PAGE_SIZE << orders[i]))
			continue;
		if (max_order < orders[i])
			continue;

		if (pools) {
			page = sys_page_pool_fetch(&pools[i]);
			if (page) {
				*from_pool = true;
				return page;
			}
		}

		flags = order_flags[i] | __GFP_ZERO;
		if (mem_accounting)
			flags |= __GFP_ACCOUNT;
		page = alloc_pages(flags, orders[i]);
		if (!page)
			continue;

		*from_pool = false;
		return page;
	}
	return NULL;
}

static struct dma_buf *system_heap_allocate(struct dma_heap *heap,
					    unsigned long len,
					    u32 fd_flags,
					    u64 heap_flags)
{
	struct system_heap_buffer *buffer;
	DEFINE_DMA_BUF_EXPORT_INFO(exp_info);
	unsigned long size_remaining = len;
	unsigned int max_order = orders[0];
	struct system_heap_priv *priv = dma_heap_get_drvdata(heap);
	bool uncached = priv->uncached;
	bool cc_shared = priv->cc_shared;
	struct sys_page_pool *pools = NULL;
	struct device *uncached_dev = uncached ? dma_heap_get_dev(heap) : NULL;
	struct dma_buf *dmabuf;
	struct sg_table *table;
	struct scatterlist *sg;
	struct list_head pages;
	struct page *page, *tmp_page;
	bool drained = false;
	int i, ret = -ENOMEM;

	buffer = kmem_cache_zalloc(sys_buf_cache, GFP_KERNEL);
	if (!buffer)
		return ERR_PTR(-ENOMEM);

	INIT_LIST_HEAD(&buffer->attachments);
	INIT_LIST_HEAD(&buffer->free_attachments);
	INIT_WORK(&buffer->free_work, system_heap_free_work);
	mutex_init(&buffer->lock);
	buffer->heap = heap;
	buffer->len = len;
	buffer->uncached = uncached;
	buffer->cc_shared = cc_shared;

	if (!cc_shared_buffer(buffer) && !mem_accounting)
		pools = uncached ? uncached_pools : cached_pools;

	INIT_LIST_HEAD(&pages);
	i = 0;
	while (size_remaining > 0) {
		bool from_pool = false;

		/*
		 * Avoid trying to allocate memory if the process
		 * has been killed by SIGKILL
		 */
		if (fatal_signal_pending(current)) {
			ret = -EINTR;
			goto free_buffer;
		}

		page = alloc_largest_available(pools, size_remaining,
					       max_order, &from_pool);
		if (!page) {
			if (!drained) {
				drain_workqueue(system_heap_free_wq);
				drained = true;
				max_order = orders[0];
				continue;
			}
			ret = -ENOMEM;
			goto free_buffer;
		}

		/*
		 * For fresh buddy pages backing uncached buffers, clean the
		 * CPU cache once after __GFP_ZERO so dirty zero lines cannot
		 * later write back over non-cached/DMA writes. Pooled pages
		 * are already zeroed and cleaned in the background worker.
		 */
		if (uncached && !from_pool) {
			ret = system_heap_clean_page(uncached_dev, page,
						     compound_order(page));
			if (ret) {
				__free_pages(page, compound_order(page));
				goto free_buffer;
			}
		}

		list_add_tail(&page->lru, &pages);
		size_remaining -= page_size(page);
		max_order = compound_order(page);
		i++;
	}

	table = &buffer->sg_table;
	ret = sg_alloc_table(table, i, GFP_KERNEL);
	if (ret)
		goto free_buffer;

	sg = table->sgl;
	list_for_each_entry_safe(page, tmp_page, &pages, lru) {
		sg_set_page(sg, page, page_size(page), 0);
		sg = sg_next(sg);
		list_del(&page->lru);
	}

	if (cc_shared_buffer(buffer)) {
		for_each_sgtable_sg(table, sg, i) {
			ret = system_heap_set_page_decrypted(sg_page(sg));
			if (ret)
				goto free_pages;
		}
	}

	/* create the dmabuf */
	exp_info.exp_name = dma_heap_get_name(heap);
	exp_info.ops = &system_heap_buf_ops;
	exp_info.size = buffer->len;
	exp_info.flags = fd_flags;
	exp_info.priv = buffer;
	dmabuf = dma_buf_export(&exp_info);
	if (IS_ERR(dmabuf)) {
		ret = PTR_ERR(dmabuf);
		goto free_pages;
	}

	return dmabuf;

free_pages:
	for_each_sgtable_sg(table, sg, i) {
		struct page *p = sg_page(sg);

		/*
		 * Intentionally leak pages that cannot be re-encrypted
		 * to prevent shared memory from being reused.
		 */
		if (cc_shared_buffer(buffer) &&
		    system_heap_set_page_encrypted(p))
			continue;
		__free_pages(p, compound_order(p));
	}
	sg_free_table(table);
free_buffer:
	list_for_each_entry_safe(page, tmp_page, &pages, lru) {
		list_del(&page->lru);
		__free_pages(page, compound_order(page));
	}
	mutex_destroy(&buffer->lock);
	kmem_cache_free(sys_buf_cache, buffer);

	return ERR_PTR(ret);
}

static const struct dma_heap_ops system_heap_ops = {
	.allocate = system_heap_allocate,
};

/* Dummy function to be used until we can call coerce_mask_and_coherent */
static struct dma_buf *system_uncached_heap_not_initialized(struct dma_heap *heap,
							    unsigned long len,
							    u32 fd_flags,
							    u64 heap_flags)
{
	return ERR_PTR(-EBUSY);
}

static struct dma_heap_ops system_uncached_heap_ops = {
	/* After system_heap_create is complete, we will swap this */
	.allocate = system_uncached_heap_not_initialized,
};

static struct system_heap_priv system_heap_priv = {
	.uncached = false,
	.cc_shared = false,
};

static struct system_heap_priv system_uncached_heap_priv = {
	.uncached = true,
};

static struct system_heap_priv system_heap_cc_shared_priv = {
	.cc_shared = true,
};

static int __init system_heap_create(void)
{
	struct dma_heap_export_info exp_info;
	struct dma_heap *sys_uncached_heap;
	struct dma_heap *sys_heap;
	int i, ret;

	for (i = 0; i < NUM_ORDERS; i++) {
		sys_page_pool_init(&cached_pools[i], orders[i]);
		sys_page_pool_init(&uncached_pools[i], orders[i]);
	}

	sys_buf_cache = KMEM_CACHE(system_heap_buffer, 0);
	if (!sys_buf_cache)
		return -ENOMEM;

	system_heap_free_wq = alloc_workqueue("system_heap_free",
					      WQ_UNBOUND | WQ_MEM_RECLAIM, 1);
	if (!system_heap_free_wq) {
		ret = -ENOMEM;
		goto err_free_cache;
	}

	sys_heap_shrinker = shrinker_alloc(0, "dma-system-heap");
	if (!sys_heap_shrinker) {
		ret = -ENOMEM;
		goto err_destroy_wq;
	}
	sys_heap_shrinker->count_objects = sys_heap_shrink_count;
	sys_heap_shrinker->scan_objects = sys_heap_shrink_scan;
	sys_heap_shrinker->seeks = DEFAULT_SEEKS;
	shrinker_register(sys_heap_shrinker);

	exp_info.name = "system-uncached";
	exp_info.ops = &system_uncached_heap_ops;
	exp_info.priv = &system_uncached_heap_priv;

	sys_uncached_heap = dma_heap_add(&exp_info);
	if (IS_ERR(sys_uncached_heap)) {
		ret = PTR_ERR(sys_uncached_heap);
		goto err_free_shrinker;
	}

	dma_coerce_mask_and_coherent(dma_heap_get_dev(sys_uncached_heap), DMA_BIT_MASK(64));
	mb(); /* make sure we only set allocate after dma_mask is set */
	system_uncached_heap_ops.allocate = system_heap_allocate;

	exp_info.name = "system";
	exp_info.ops = &system_heap_ops;
	exp_info.priv = &system_heap_priv;

	sys_heap = dma_heap_add(&exp_info);
	if (IS_ERR(sys_heap))
		return PTR_ERR(sys_heap);

	if (IS_ENABLED(CONFIG_HIGHMEM) ||
	    !IS_ENABLED(CONFIG_DMABUF_HEAPS_SYSTEM_CC_SHARED) ||
	    !cc_platform_has(CC_ATTR_MEM_ENCRYPT))
		return 0;

	exp_info.name = "system_cc_shared";
	exp_info.priv = &system_heap_cc_shared_priv;
	sys_heap = dma_heap_add(&exp_info);
	if (IS_ERR(sys_heap))
		return PTR_ERR(sys_heap);

	return 0;

err_free_shrinker:
	shrinker_free(sys_heap_shrinker);
err_destroy_wq:
	destroy_workqueue(system_heap_free_wq);
err_free_cache:
	kmem_cache_destroy(sys_buf_cache);
	return ret;
}
module_init(system_heap_create);

MODULE_DESCRIPTION("DMA-BUF System Heap");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("DMA_BUF");
MODULE_IMPORT_NS("DMA_BUF_HEAP");
