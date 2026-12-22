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
#include <linux/cpumask.h>
#include <linux/delay.h>
#include <linux/dma-buf.h>
#include <linux/dma-direct.h>
#include <linux/dma-map-ops.h>
#include <linux/dma-mapping.h>
#include <linux/dma-heap.h>
#include <linux/err.h>
#include <linux/freezer.h>
#include <linux/highmem.h>
#include <linux/iommu.h>
#include <linux/iommu-dma.h>
#include <linux/kthread.h>
#include <linux/mem_encrypt.h>
#include <linux/mm.h>
#include <linux/mmzone.h>
#include <linux/set_memory.h>
#include <linux/module.h>
#include <linux/oneplus/guacamole.h>
#include <linux/pgtable.h>
#include <linux/printk.h>
#include <linux/scatterlist.h>
#include <linux/sched.h>
#include <linux/shrinker.h>
#include <linux/spinlock.h>
#include <linux/swap.h>
#include <linux/swiotlb.h>
#include <linux/vmalloc.h>
#include <linux/vmstat.h>
#include <linux/wait.h>
#include <uapi/linux/sched/types.h>

struct system_heap_priv {
	bool uncached;
	bool cc_shared;
};

struct system_heap_buffer {
	struct dma_heap *heap;
	struct list_head attachments;
	struct mutex lock;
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

#define cc_shared_buffer(b) (IS_ENABLED(CONFIG_DMABUF_HEAPS_SYSTEM_CC_SHARED) && \
				(b)->cc_shared)

#define LOW_ORDER_GFP (GFP_HIGHUSER | __GFP_ZERO)
#define HIGH_ORDER_GFP  (((GFP_HIGHUSER | __GFP_ZERO | __GFP_NOWARN \
				| __GFP_NORETRY) & ~__GFP_RECLAIM) \
				| __GFP_COMP)
static gfp_t order_flags[] = {HIGH_ORDER_GFP, HIGH_ORDER_GFP, LOW_ORDER_GFP};
/*
 * The selection of the orders used for allocation (1MB, 64K, 4K) is designed
 * to match with the sizes often found in IOMMUs. Using order 4 pages instead
 * of order 0 pages can significantly improve the performance of many IOMMUs
 * by reducing TLB pressure and time spent updating page tables.
 */
static const unsigned int orders[] = {8, 4, 0};
#define NUM_ORDERS ARRAY_SIZE(orders)

/* Cap pooled and deferred-free pages at 48 MiB total across all orders. */
#define SYSTEM_HEAP_POOL_MAX_PAGES		(48UL << (20 - PAGE_SHIFT))
#define SYSTEM_HEAP_POOL_LOWMEM_MAX_PAGES	(16UL << (20 - PAGE_SHIFT))

struct system_heap_page_pool {
	spinlock_t lock; /* protects items list */
	struct list_head items;
	unsigned int order;
};

static struct system_heap_page_pool cached_pools[NUM_ORDERS];
static struct system_heap_page_pool uncached_pools[NUM_ORDERS];
static DEFINE_SPINLOCK(deferred_free_lock);
static LIST_HEAD(deferred_free_list);
static DECLARE_WAIT_QUEUE_HEAD(deferred_free_wq);
static atomic_long_t pool_ready_pages = ATOMIC_LONG_INIT(0);
static atomic_long_t pool_deferred_pages = ATOMIC_LONG_INIT(0);
static struct task_struct *deferred_free_task;
static struct device *system_uncached_dev;

static int system_heap_order_to_index(unsigned int order)
{
	int i;

	for (i = 0; i < NUM_ORDERS; i++) {
		if (orders[i] == order)
			return i;
	}
	return -1;
}

static bool system_heap_flush_uncached_page(struct device *dev,
					    struct page *page,
					    unsigned int order)
{
	size_t size = PAGE_SIZE << order;
	dma_addr_t addr;
	bool bounced;

	if (!dev)
		return false;

	addr = dma_map_page(dev, page, 0, size, DMA_BIDIRECTIONAL);
	if (dma_mapping_error(dev, addr))
		return false;

	bounced = !!swiotlb_find_pool(dev, dma_to_phys(dev, addr));
	dma_unmap_page(dev, addr, size, DMA_BIDIRECTIONAL);
	return !bounced;
}

static void system_heap_zero_pages(struct page *page, unsigned int order)
{
	unsigned int i, nr = 1U << order;

	for (i = 0; i < nr; i++) {
		clear_highpage(page + i);
		if ((i & 15) == 15)
			cond_resched();
	}
}

static struct page *system_heap_pool_pop(struct system_heap_page_pool *pool)
{
	struct page *page = NULL;
	unsigned long flags;
	long nr;

	spin_lock_irqsave(&pool->lock, flags);
	if (!list_empty(&pool->items)) {
		page = list_first_entry(&pool->items, struct page, lru);
		list_del_init(&page->lru);
	}
	spin_unlock_irqrestore(&pool->lock, flags);

	if (page) {
		nr = 1L << pool->order;
		atomic_long_sub(nr, &pool_ready_pages);
		mod_node_page_state(page_pgdat(page),
				    NR_KERNEL_MISC_RECLAIMABLE, -nr);
	}

	return page;
}

static void system_heap_pool_push(struct system_heap_page_pool *pool,
				  struct page *page)
{
	unsigned long flags;
	long nr = 1L << pool->order;

	spin_lock_irqsave(&pool->lock, flags);
	list_add(&page->lru, &pool->items);
	spin_unlock_irqrestore(&pool->lock, flags);

	atomic_long_add(nr, &pool_ready_pages);
}

static unsigned long system_heap_usable_free_pages(void)
{
	unsigned long free_pages = global_zone_page_state(NR_FREE_PAGES);
	unsigned long cma_pages = global_zone_page_state(NR_FREE_CMA_PAGES);

	return free_pages > cma_pages ? free_pages - cma_pages : 0;
}

static bool system_heap_bypass_pool(unsigned int order, long pool_pages)
{
	unsigned long usable_free = system_heap_usable_free_pages();

	if (pool_pages > SYSTEM_HEAP_POOL_MAX_PAGES)
		return true;

	if (usable_free <= totalreserve_pages / 2)
		return true;

	if (usable_free <= totalreserve_pages) {
		if (order == 0)
			return true;
		if (pool_pages > SYSTEM_HEAP_POOL_LOWMEM_MAX_PAGES)
			return true;
	}

	return false;
}

static void system_heap_deferred_free(struct page *page, bool uncached)
{
	unsigned int order = compound_order(page);
	long nr = 1L << order;
	long pool_pages;
	unsigned long flags;
	bool wake = false;
	int idx;

	if (unlikely(page_ref_count(page) != 1)) {
		__free_pages(page, order);
		return;
	}

	idx = system_heap_order_to_index(order);
	pool_pages = atomic_long_read(&pool_ready_pages) +
		     atomic_long_read(&pool_deferred_pages) + nr;
	if (idx < 0 || !READ_ONCE(deferred_free_task) ||
	    system_heap_bypass_pool(order, pool_pages)) {
		__free_pages(page, order);
		return;
	}

	set_page_private(page, uncached ? 1 : 0);
	atomic_long_add(nr, &pool_deferred_pages);
	mod_node_page_state(page_pgdat(page), NR_KERNEL_MISC_RECLAIMABLE, nr);

	spin_lock_irqsave(&deferred_free_lock, flags);
	wake = list_empty(&deferred_free_list);
	list_add_tail(&page->lru, &deferred_free_list);
	spin_unlock_irqrestore(&deferred_free_lock, flags);

	if (wake)
		wake_up(&deferred_free_wq);
}

static int system_heap_deferred_free_thread(void *data)
{
	const struct sched_param param = { .sched_priority = 0 };

	set_freezable();
	set_cpus_allowed_ptr(current, cpu_lp_mask);
	sched_setscheduler_nocheck(current, SCHED_IDLE, &param);

	while (!kthread_should_stop()) {
		struct page *page = NULL;
		unsigned long flags;
		unsigned int order;
		bool uncached;
		long nr;
		int idx;

		wait_event_freezable(deferred_free_wq,
				     kthread_should_stop() ||
				     !list_empty_careful(&deferred_free_list));
		if (kthread_should_stop())
			break;

		if (guacamole_interaction_active()) {
			msleep_interruptible(120);
			try_to_freeze();
			continue;
		}

		spin_lock_irqsave(&deferred_free_lock, flags);
		if (!list_empty(&deferred_free_list)) {
			page = list_first_entry(&deferred_free_list,
						struct page, lru);
			list_del_init(&page->lru);
		}
		spin_unlock_irqrestore(&deferred_free_lock, flags);

		if (!page)
			continue;

		uncached = !!page_private(page);
		set_page_private(page, 0);
		order = compound_order(page);
		nr = 1L << order;
		atomic_long_sub(nr, &pool_deferred_pages);

		idx = system_heap_order_to_index(order);
		if (unlikely(page_ref_count(page) != 1) || idx < 0 ||
		    system_heap_bypass_pool(order,
					    atomic_long_read(&pool_ready_pages) + nr)) {
			mod_node_page_state(page_pgdat(page),
					    NR_KERNEL_MISC_RECLAIMABLE, -nr);
			__free_pages(page, order);
			continue;
		}

		system_heap_zero_pages(page, order);
		if (uncached) {
			struct device *dev = READ_ONCE(system_uncached_dev);

			if (!system_heap_flush_uncached_page(dev, page, order)) {
				mod_node_page_state(page_pgdat(page),
						    NR_KERNEL_MISC_RECLAIMABLE,
						    -nr);
				__free_pages(page, order);
				continue;
			}
			system_heap_pool_push(&uncached_pools[idx], page);
		} else {
			system_heap_pool_push(&cached_pools[idx], page);
		}
	}

	return 0;
}

static unsigned long system_heap_pool_shrink_count(struct shrinker *shrinker,
						   struct shrink_control *sc)
{
	long total = atomic_long_read(&pool_deferred_pages) +
		     atomic_long_read(&pool_ready_pages);

	return total > 0 ? total : SHRINK_EMPTY;
}

static unsigned long system_heap_pool_shrink_scan(struct shrinker *shrinker,
						  struct shrink_control *sc)
{
	unsigned long freed = 0;
	unsigned long flags;
	int i;

	while (freed < sc->nr_to_scan) {
		struct page *page = NULL;
		unsigned int order;
		long nr;

		spin_lock_irqsave(&deferred_free_lock, flags);
		if (!list_empty(&deferred_free_list)) {
			page = list_first_entry(&deferred_free_list,
						struct page, lru);
			list_del_init(&page->lru);
		}
		spin_unlock_irqrestore(&deferred_free_lock, flags);

		if (!page)
			break;

		set_page_private(page, 0);
		order = compound_order(page);
		nr = 1L << order;
		atomic_long_sub(nr, &pool_deferred_pages);
		mod_node_page_state(page_pgdat(page),
				    NR_KERNEL_MISC_RECLAIMABLE, -nr);
		__free_pages(page, order);
		freed += nr;
	}

	for (i = NUM_ORDERS - 1; i >= 0 && freed < sc->nr_to_scan; i--) {
		struct page *page;

		while (freed < sc->nr_to_scan) {
			page = system_heap_pool_pop(&cached_pools[i]);
			if (!page)
				page = system_heap_pool_pop(&uncached_pools[i]);
			if (!page)
				break;
			__free_pages(page, orders[i]);
			freed += 1UL << orders[i];
		}
	}

	return freed ?: SHRINK_STOP;
}

static void __init system_heap_pool_init(void)
{
	struct shrinker *shrinker;
	struct task_struct *task;
	int i;

	for (i = 0; i < NUM_ORDERS; i++) {
		spin_lock_init(&cached_pools[i].lock);
		INIT_LIST_HEAD(&cached_pools[i].items);
		cached_pools[i].order = orders[i];

		spin_lock_init(&uncached_pools[i].lock);
		INIT_LIST_HEAD(&uncached_pools[i].items);
		uncached_pools[i].order = orders[i];
	}

	shrinker = shrinker_alloc(0, "dmabuf-system-heap-pool");
	if (shrinker) {
		shrinker->count_objects = system_heap_pool_shrink_count;
		shrinker->scan_objects = system_heap_pool_shrink_scan;
		shrinker->seeks = 1;
		shrinker_register(shrinker);
	}

	task = kthread_run(system_heap_deferred_free_thread, NULL,
			   "dmabuf_sys_pool");
	if (!IS_ERR(task))
		WRITE_ONCE(deferred_free_task, task);
	else
		pr_warn("dma-buf system heap: deferred free worker failed: %ld\n",
			PTR_ERR(task));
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

static int dup_sg_table(struct system_heap_buffer *buffer, struct sg_table *to)
{
	struct sg_table *from = &buffer->sg_table;
	unsigned int nents = from->orig_nents;
	struct scatterlist *src, *dst;
	int ret, i;

	ret = sg_alloc_table(to, nents, GFP_KERNEL);
	if (ret)
		return ret;

	dst = to->sgl;
	/* The initial flush can leave device DMA state in uncached tables. */
	if (buffer->uncached) {
		for_each_sgtable_sg(from, src, i) {
			sg_set_page(dst, sg_page(src), src->length, src->offset);
			dst = sg_next(dst);
		}
		return 0;
	}

	/* Both tables use sg_alloc_table(). Preserve each destination link. */
	src = from->sgl;
	while (nents > SG_MAX_SINGLE_ALLOC) {
		unsigned int chain = SG_MAX_SINGLE_ALLOC - 1;

		memcpy(dst, src, chain * sizeof(*dst));
		dst = sg_chain_ptr(&dst[chain]);
		src = sg_chain_ptr(&src[chain]);
		nents -= chain;
	}
	memcpy(dst, src, nents * sizeof(*dst));
	return 0;
}

static int system_heap_attach(struct dma_buf *dmabuf,
			      struct dma_buf_attachment *attachment)
{
	struct system_heap_buffer *buffer = dmabuf->priv;
	struct dma_heap_attachment *a;
	int ret;

	a = kmalloc_obj(*a);
	if (!a)
		return -ENOMEM;

	ret = dup_sg_table(buffer, &a->table);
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
	list_del(&a->list);
	mutex_unlock(&buffer->lock);

	sg_free_table(&a->table);
	kfree(a);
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

#ifndef ARCH_IMPLEMENTS_FLUSH_KERNEL_VMAP_RANGE
	if (buffer->uncached)
		return 0;
#endif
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

#ifndef ARCH_IMPLEMENTS_FLUSH_KERNEL_VMAP_RANGE
	if (buffer->uncached)
		return 0;
#endif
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
	/* The page array is temporary and does not need its own mapping. */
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
		buffer->vmap_cnt++;
		iosys_map_set_vaddr(map, buffer->vaddr);
		goto out;
	}

	vaddr = system_heap_do_vmap(buffer);
	if (IS_ERR(vaddr)) {
		ret = PTR_ERR(vaddr);
		goto out;
	}

	buffer->vaddr = vaddr;
	buffer->vmap_cnt++;
	iosys_map_set_vaddr(map, buffer->vaddr);
out:
	mutex_unlock(&buffer->lock);

	return ret;
}

static void system_heap_vunmap(struct dma_buf *dmabuf, struct iosys_map *map)
{
	struct system_heap_buffer *buffer = dmabuf->priv;

	mutex_lock(&buffer->lock);
	if (!--buffer->vmap_cnt) {
		vunmap(buffer->vaddr);
		buffer->vaddr = NULL;
	}
	mutex_unlock(&buffer->lock);
	iosys_map_clear(map);
}

static void system_heap_dma_buf_release(struct dma_buf *dmabuf)
{
	struct system_heap_buffer *buffer = dmabuf->priv;
	struct sg_table *table;
	struct scatterlist *sg;
	int i;

	table = &buffer->sg_table;
	for_each_sgtable_sg(table, sg, i) {
		struct page *page = sg_page(sg);

		/*
		 * Intentionally leak pages that cannot be re-encrypted
		 * to prevent shared memory from being reused.
		 */
		if (cc_shared_buffer(buffer)) {
			if (system_heap_set_page_encrypted(page))
				continue;
			__free_pages(page, compound_order(page));
		} else if (mem_accounting) {
			__free_pages(page, compound_order(page));
		} else {
			system_heap_deferred_free(page, buffer->uncached);
		}
	}
	sg_free_table(table);
	kfree(buffer);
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

static struct page *alloc_largest_available(unsigned long size,
					    unsigned int max_order,
					    bool uncached, bool cc_shared,
					    bool *from_pool)
{
	struct page *page;
	int i;
	gfp_t flags;

	*from_pool = false;
	for (i = 0; i < NUM_ORDERS; i++) {
		if (size < (PAGE_SIZE << orders[i]))
			continue;
		if (max_order < orders[i])
			continue;
		if (!mem_accounting && !cc_shared) {
			if (uncached) {
				page = system_heap_pool_pop(&uncached_pools[i]);
			} else {
				page = system_heap_pool_pop(&cached_pools[i]);
				if (!page) {
					struct system_heap_page_pool *up;

					up = &uncached_pools[i];
					page = system_heap_pool_pop(up);
				}
			}
			if (page) {
				*from_pool = true;
				return page;
			}
		}
		flags = order_flags[i];
		if (mem_accounting)
			flags |= __GFP_ACCOUNT;
		page = alloc_pages(flags, orders[i]);
		if (!page)
			continue;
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
	bool need_uncached_flush = false;
	struct dma_buf *dmabuf;
	struct sg_table *table;
	struct scatterlist *sg;
	struct list_head pages;
	struct page *page, *tmp_page;
	int i, ret = -ENOMEM;

	buffer = kzalloc_obj(*buffer);
	if (!buffer)
		return ERR_PTR(-ENOMEM);

	INIT_LIST_HEAD(&buffer->attachments);
	mutex_init(&buffer->lock);
	buffer->heap = heap;
	buffer->len = len;
	buffer->uncached = uncached;
	buffer->cc_shared = cc_shared;

	INIT_LIST_HEAD(&pages);
	i = 0;
	while (size_remaining > 0) {
		/*
		 * Avoid trying to allocate memory if the process
		 * has been killed by SIGKILL
		 */
		if (fatal_signal_pending(current)) {
			ret = -EINTR;
			goto free_buffer;
		}

		bool from_pool = false;

		page = alloc_largest_available(size_remaining, max_order,
					       uncached, cc_shared,
					       &from_pool);
		if (!page)
			goto free_buffer;
		if (uncached && !from_pool &&
		    !system_heap_flush_uncached_page(dma_heap_get_dev(heap),
						     page,
						     compound_order(page)))
			need_uncached_flush = true;

		list_add_tail(&page->lru, &pages);
		size_remaining -= page_size(page);
		max_order = compound_order(page);
		i++;
	}

	table = &buffer->sg_table;
	if (sg_alloc_table(table, i, GFP_KERNEL))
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

	/*
	 * For uncached buffers, we need to initially flush cpu cache, since
	 * the __GFP_ZERO on the allocation means the zeroing was done by the
	 * cpu and thus it is likely cached. Map (and implicitly flush) and
	 * unmap it now so we don't get corruption later on.
	 */
	if (buffer->uncached && need_uncached_flush) {
		struct device *dev = dma_heap_get_dev(heap);

		ret = dma_map_sgtable(dev, table, DMA_BIDIRECTIONAL, 0);
		if (ret)
			goto free_pages;

		if (needs_swiotlb_bounce(dev, table))
			ret = -EINVAL;
		dma_unmap_sgtable(dev, table, DMA_BIDIRECTIONAL, 0);
		if (ret)
			goto free_pages;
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
	list_for_each_entry_safe(page, tmp_page, &pages, lru)
		__free_pages(page, compound_order(page));
	kfree(buffer);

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

	exp_info.name = "system-uncached";
	exp_info.ops = &system_uncached_heap_ops;
	exp_info.priv = &system_uncached_heap_priv;

	sys_uncached_heap = dma_heap_add(&exp_info);
	if (IS_ERR(sys_uncached_heap))
		return PTR_ERR(sys_uncached_heap);

	dma_coerce_mask_and_coherent(dma_heap_get_dev(sys_uncached_heap), DMA_BIT_MASK(64));
	WRITE_ONCE(system_uncached_dev, dma_heap_get_dev(sys_uncached_heap));
	system_heap_pool_init();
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
}
module_init(system_heap_create);

MODULE_DESCRIPTION("DMA-BUF System Heap");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("DMA_BUF");
MODULE_IMPORT_NS("DMA_BUF_HEAP");
