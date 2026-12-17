// SPDX-License-Identifier: GPL-2.0-only
#include <linux/dma-map-ops.h>
#include <linux/dma-mapping.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/iommu/qcom-video.h>
#include <linux/list_sort.h>
#include <linux/log2.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/overflow.h>
#include <linux/scatterlist.h>
#include <linux/sizes.h>
#include <linux/slab.h>

#include "arm-smmu.h"

struct qcom_video_profile {
	const char *compatible;
	const char *parent;
	enum qcom_secure_buffer_type type;
	u16 sid;
	u16 mask;
	u32 iova_start;
	u32 iova_end;
};

static const struct qcom_video_profile sm8150_video_profiles[] = {
	{
		.compatible = "qcom,sm8150-venus-secure-context",
		.parent = "qcom,sm8150-venus",
		.type = QCOM_SECURE_BUFFER_BITSTREAM,
		.sid = 0x2301, .mask = 0x4,
		.iova_start = 0x00500000, .iova_end = 0xdfffffff,
	}, {
		.compatible = "qcom,sm8150-venus-secure-context",
		.parent = "qcom,sm8150-venus",
		.type = QCOM_SECURE_BUFFER_PIXEL,
		.sid = 0x2303, .mask = 0x20,
		.iova_start = 0x00500000, .iova_end = 0xdfffffff,
	}, {
		.compatible = "qcom,sm8150-venus-secure-context",
		.parent = "qcom,sm8150-venus",
		.type = QCOM_SECURE_BUFFER_NONPIXEL,
		.sid = 0x2304, .mask = 0x60,
		.iova_start = 0x01000000, .iova_end = 0x257fffff,
	}, {
		.compatible = "qcom,sm8150-dpu-protected",
		.parent = "qcom,sm8150-mdss",
		.type = QCOM_SECURE_BUFFER_PIXEL,
		.sid = 0x801, .mask = 0x420,
		.iova_start = 0x80000000, .iova_end = U32_MAX,
	},
};

struct qcom_video_pgtable {
	struct device *dev;
	const struct qcom_video_profile *profile;
	struct mutex map_lock; /* Serializes allocation and DMA mapping. */
	spinlock_t pool_lock; /* Protects the reserve during PTE updates. */
	struct list_head reserve;
	unsigned int nr_reserved;
	int share_error;
};

static void qcom_video_pgtable_put(struct qcom_video_pgtable *pool,
				  struct page *page)
{
	unsigned long flags;

	spin_lock_irqsave(&pool->pool_lock, flags);
	list_add(&page->lru, &pool->reserve);
	pool->nr_reserved++;
	spin_unlock_irqrestore(&pool->pool_lock, flags);
}

static int qcom_video_page_cmp(void *priv, const struct list_head *a,
			       const struct list_head *b)
{
	unsigned long pfna = page_to_pfn(list_entry(a, struct page, lru));
	unsigned long pfnb = page_to_pfn(list_entry(b, struct page, lru));

	if (pfna < pfnb)
		return -1;
	if (pfna > pfnb)
		return 1;
	return 0;
}

static void qcom_video_pgtable_reclaim_one(struct qcom_video_pgtable *pool,
					   struct page *page)
{
	struct qcom_scm_vmperm vmperm = { QCOM_SCM_VMID_HLOS, QCOM_SCM_PERM_RWX };
	u64 src = BIT_ULL(QCOM_SCM_VMID_HLOS) | BIT_ULL(pool->profile->type);
	int ret;

	ret = qcom_scm_assign_mem(page_to_phys(page), PAGE_SIZE, &src, &vmperm, 1);
	if (ret)
		dev_err_ratelimited(pool->dev, "cannot reclaim protected page table: %d\n", ret);
	else
		__free_page(page);
}

static void qcom_video_pgtable_reclaim_list(struct qcom_video_pgtable *pool,
					    struct list_head *pages)
{
	struct qcom_scm_vmperm vmperm = { QCOM_SCM_VMID_HLOS, QCOM_SCM_PERM_RWX };

	if (list_empty(pages))
		return;

	list_sort(NULL, pages, qcom_video_page_cmp);

	while (!list_empty(pages)) {
		struct page *first = list_first_entry(pages, struct page, lru);
		struct page *page, *next;
		unsigned long run_pfn = page_to_pfn(first);
		unsigned int run_pages = 0;
		u64 src = BIT_ULL(QCOM_SCM_VMID_HLOS) | BIT_ULL(pool->profile->type);
		LIST_HEAD(run);
		int ret;

		list_for_each_entry_safe(page, next, pages, lru) {
			if (page_to_pfn(page) != run_pfn + run_pages)
				break;
			list_move_tail(&page->lru, &run);
			run_pages++;
		}

		ret = qcom_scm_assign_mem(PFN_PHYS(run_pfn),
					  (size_t)run_pages * PAGE_SIZE,
					  &src, &vmperm, 1);
		if (!ret) {
			list_for_each_entry_safe(page, next, &run, lru) {
				list_del(&page->lru);
				__free_page(page);
			}
		} else if (run_pages > 1) {
			list_for_each_entry_safe(page, next, &run, lru) {
				list_del(&page->lru);
				qcom_video_pgtable_reclaim_one(pool, page);
			}
		} else {
			dev_err_ratelimited(pool->dev,
					    "cannot reclaim protected page table: %d\n", ret);
			list_del(&first->lru);
		}
	}
}

static int qcom_video_pgtable_reserve(struct qcom_video_pgtable *pool,
				     unsigned int count)
{
	struct qcom_scm_vmperm vmperm[] = {
		{ QCOM_SCM_VMID_HLOS, QCOM_SCM_PERM_RW },
		{ pool->profile->type, QCOM_SCM_PERM_READ },
	};
	struct page *page, *next;
	unsigned int reserved, need;
	LIST_HEAD(pending);
	int ret;

	if (pool->share_error)
		return pool->share_error;

	while ((reserved = READ_ONCE(pool->nr_reserved)) < count) {
		need = count - reserved;

		while (need) {
			unsigned int order = min_t(unsigned int, ilog2(need), MAX_PAGE_ORDER);
			unsigned int i, nr;

			page = NULL;
			for (; order > 0; order--) {
				page = alloc_pages(GFP_KERNEL | __GFP_ZERO |
						   __GFP_NOWARN | __GFP_NORETRY,
						   order);
				if (page)
					break;
			}
			if (!page) {
				order = 0;
				page = alloc_page(GFP_KERNEL | __GFP_ZERO);
				if (!page) {
					ret = -ENOMEM;
					goto free_pending;
				}
			}

			if (order)
				split_page(page, order);
			nr = 1U << order;
			for (i = 0; i < nr; i++)
				list_add_tail(&page[i].lru, &pending);
			need -= nr;
		}

		list_sort(NULL, &pending, qcom_video_page_cmp);

		while (!list_empty(&pending)) {
			struct page *first = list_first_entry(&pending, struct page, lru);
			unsigned long run_pfn = page_to_pfn(first);
			unsigned int run_pages = 0;
			unsigned long flags;
			u64 src = BIT_ULL(QCOM_SCM_VMID_HLOS);
			LIST_HEAD(run);

			list_for_each_entry_safe(page, next, &pending, lru) {
				if (page_to_pfn(page) != run_pfn + run_pages)
					break;
				list_move_tail(&page->lru, &run);
				run_pages++;
			}

			arch_dma_prep_coherent(first,
					       (size_t)run_pages * PAGE_SIZE);
			ret = qcom_scm_assign_mem(PFN_PHYS(run_pfn),
						  (size_t)run_pages * PAGE_SIZE,
						  &src, vmperm, ARRAY_SIZE(vmperm));
			if (ret) {
				if (ret == -ENOMEM) {
					list_splice(&run, &pending);
				} else {
					ret = ret < 0 ? ret : -EIO;
					pool->share_error = ret;
					qcom_video_pgtable_reclaim_list(pool, &run);
				}
				goto free_pending;
			}

			spin_lock_irqsave(&pool->pool_lock, flags);
			list_splice(&run, &pool->reserve);
			pool->nr_reserved += run_pages;
			spin_unlock_irqrestore(&pool->pool_lock, flags);
		}
	}

	return 0;

free_pending:
	list_for_each_entry_safe(page, next, &pending, lru) {
		list_del(&page->lru);
		__free_page(page);
	}
	return ret;
}

static void *qcom_video_pgtable_alloc(void *cookie, size_t size, gfp_t gfp)
{
	struct arm_smmu_domain *domain = cookie;
	struct qcom_video_pgtable *pool = domain->video_pgtable;
	unsigned long flags;
	struct page *page;
	void *addr;

	if (size > PAGE_SIZE)
		return NULL;

	spin_lock_irqsave(&pool->pool_lock, flags);
	page = list_first_entry_or_null(&pool->reserve, struct page, lru);
	if (page) {
		list_del(&page->lru);
		pool->nr_reserved--;
	}
	spin_unlock_irqrestore(&pool->pool_lock, flags);
	if (!page)
		return NULL;

	addr = page_address(page);
	clear_page(addr);
	return addr;
}

static void qcom_video_pgtable_free(void *cookie, void *addr, size_t size)
{
	struct arm_smmu_domain *domain = cookie;
	struct qcom_video_pgtable *pool = domain->video_pgtable;

	qcom_video_pgtable_put(pool, virt_to_page(addr));
}

static const struct qcom_video_profile *qcom_video_match(struct device *dev)
{
	const struct iommu_fwspec *fwspec = dev_iommu_fwspec_get(dev);
	const struct qcom_video_profile *profile;
	const struct device_node *np;
	unsigned int i;
	u32 id;

	if (!dev->parent || !fwspec || fwspec->num_ids != 1)
		return NULL;

	np = to_of_node(fwspec->iommu_fwnode);
	if (!of_device_is_compatible(np, "qcom,sm8150-smmu-500") ||
	    of_device_is_compatible(np, "qcom,adreno-smmu"))
		return NULL;

	id = fwspec->ids[0];
	for (i = 0; i < ARRAY_SIZE(sm8150_video_profiles); i++) {
		profile = &sm8150_video_profiles[i];
		if (FIELD_GET(ARM_SMMU_SMR_ID, id) == profile->sid &&
		    FIELD_GET(ARM_SMMU_SMR_MASK, id) == profile->mask &&
		    of_device_is_compatible(dev->of_node, profile->compatible) &&
		    of_device_is_compatible(dev->parent->of_node, profile->parent))
			return profile;
	}

	return NULL;
}

int qcom_video_domain_init(struct arm_smmu_domain *domain,
			   struct io_pgtable_cfg *cfg, struct device *dev)
{
	const struct qcom_video_profile *profile = qcom_video_match(dev);
	struct qcom_video_pgtable *pool;
	int ret;

	if (!profile || domain->domain.type != IOMMU_DOMAIN_DMA ||
	    domain->stage != ARM_SMMU_DOMAIN_S1 ||
	    domain->cfg.fmt != ARM_SMMU_CTX_FMT_AARCH64 ||
	    (cfg->quirks & IO_PGTABLE_QUIRK_ARM_TTBR1) ||
	    cfg->ias < 32 || !(cfg->pgsize_bitmap & SZ_4K) || PAGE_SIZE != SZ_4K)
		return -EINVAL;

	pool = kzalloc_obj(*pool);
	if (!pool)
		return -ENOMEM;

	pool->dev = get_device(dev);
	pool->profile = profile;
	mutex_init(&pool->map_lock);
	spin_lock_init(&pool->pool_lock);
	INIT_LIST_HEAD(&pool->reserve);
	domain->video_pgtable = pool;

	ret = qcom_video_pgtable_reserve(pool, 1);
	if (ret)
		return dev_err_probe(dev, ret, "cannot share protected page tables\n");

	/*
	 * Match the 3-level 4 KiB apps SMMU layout (<= 39-bit IAS) so the PGD
	 * stays a single 4 KiB page and receives a full cache clean.
	 */
	cfg->pgsize_bitmap = SZ_4K;
	cfg->ias = min(cfg->ias, 39U);
	cfg->alloc = qcom_video_pgtable_alloc;
	cfg->free = qcom_video_pgtable_free;
	domain->domain.geometry.aperture_start = profile->iova_start;
	domain->domain.geometry.aperture_end = profile->iova_end;

	return 0;
}

void qcom_video_domain_free(struct arm_smmu_domain *domain)
{
	struct qcom_video_pgtable *pool = domain->video_pgtable;

	if (!pool)
		return;

	qcom_video_pgtable_reclaim_list(pool, &pool->reserve);
	pool->nr_reserved = 0;

	domain->video_pgtable = NULL;
	put_device(pool->dev);
	kfree(pool);
}

bool qcom_video_domain_matches(struct arm_smmu_domain *domain,
			       struct device *dev)
{
	return domain->video_pgtable && domain->video_pgtable->dev == dev;
}

bool qcom_video_secure_context(struct device *dev,
			       enum qcom_secure_buffer_type type)
{
	struct arm_smmu_domain *domain = arm_smmu_get_video_domain(dev);
	const struct qcom_video_profile *profile;

	if (!domain || !qcom_video_domain_matches(domain, dev))
		return false;

	profile = domain->video_pgtable->profile;
	if (profile->type == type)
		return true;

	return type == QCOM_SECURE_BUFFER_DISPLAY && profile->sid == 0x801;
}
EXPORT_SYMBOL_GPL(qcom_video_secure_context);

int qcom_video_secure_map_sgtable(struct device *dev, struct sg_table *sgt,
				 enum dma_data_direction dir)
{
	struct arm_smmu_domain *domain = arm_smmu_get_video_domain(dev);
	struct qcom_video_pgtable *pool;
	unsigned int i, nr_tables;
	struct scatterlist *sg;
	size_t size = 0;
	int ret;

	if (!domain || !qcom_video_domain_matches(domain, dev))
		return -ENODEV;
	if (!valid_dma_direction(dir) || dma_get_seg_boundary(dev) < U32_MAX)
		return -EINVAL;

	pool = domain->video_pgtable;
	for_each_sgtable_sg(sgt, sg, i) {
		if (sg->offset || !IS_ALIGNED(sg->length, PAGE_SIZE) ||
		    check_add_overflow(size, sg->length, &size))
			return -EINVAL;
	}
	if (!size || size > (u64)pool->profile->iova_end - pool->profile->iova_start + 1)
		return -EINVAL;

	/* Reserve the leaf and intermediate tables before the atomic DMA map. */
	nr_tables = DIV_ROUND_UP(size, SZ_2M) + DIV_ROUND_UP(size, SZ_1G) + 2;
	mutex_lock(&pool->map_lock);
	ret = qcom_video_pgtable_reserve(pool, nr_tables);
	if (!ret)
		ret = dma_map_sgtable(dev, sgt, dir, DMA_ATTR_SKIP_CPU_SYNC);
	mutex_unlock(&pool->map_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(qcom_video_secure_map_sgtable);
