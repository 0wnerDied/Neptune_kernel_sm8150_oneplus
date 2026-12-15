// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2025 Google LLC
 * Author: Mostafa Saleh <smostafa@google.com>
 */
#include <asm/kvm_mmu.h>
#include <asm/kvm_pkvm.h>

#include <linux/io-pgtable.h>
#include <linux/of_platform.h>
#include <linux/pm_runtime.h>
#include <linux/platform_device.h>

#include "arm-smmu-v3.h"
#include "pkvm/arm-smmu-v3-hyp.h"
#include "../../io-pgtable-arm.h"

static unsigned int cmdq_max_n_shift = CMDQ_MAX_SZ_SHIFT;
module_param(cmdq_max_n_shift, uint, 0444);
MODULE_PARM_DESC(cmdq_max_n_shift,
	"Cap on the command queue depth, as log2 of the number of entries. Defaults to the hardware maximum; the queue never shrinks below one page.");

struct kvm_arm_smmu_domain {
	struct iommu_domain		domain;
	struct arm_smmu_device		*smmu;
	pkvm_handle_t			id;
};

#define to_kvm_smmu_domain(_domain) \
	container_of(_domain, struct kvm_arm_smmu_domain, domain)

/* Hypervisor address of a symbol of the EL2 driver. */
#ifdef MODULE
int kvm_nvhe_sym(smmu_init_hyp_module)(const struct pkvm_module_ops *ops);

#define ksym_ref_addr_nvhe(x) \
	((typeof(kvm_nvhe_sym(x)) *)pkvm_el2_mod_va(&kvm_nvhe_sym(x)))
#else
#define ksym_ref_addr_nvhe(x) \
	((typeof(kvm_nvhe_sym(x)) *)kern_hyp_va(kvm_ksym_ref(&kvm_nvhe_sym(x))))
#endif

static pkvm_handle_t hyp_drv_id;

static size_t smmu_hyp_pgt_pages(void)
{
	struct device_node *np = of_find_compatible_node(NULL, NULL, "arm,smmu-v3");

	if (!np)
		return 0;
	of_node_put(np);

	/*
	 * For modules, we can't use host_s2_pgtable_pages(), so we return 1 page,
	 * and rely on the vendor passing the right commandline arg.
	 */
	if (IS_MODULE(CONFIG_ARM_SMMU_V3_PKVM_PV))
		return 1;

	return host_s2_pgtable_pages();
}

struct host_arm_smmu_device {
	struct arm_smmu_device		smmu;
	pkvm_handle_t			id;
	u32				boot_gbpa;
	phys_addr_t			ioaddr;
	struct kvm_power_domain		power_domain;
};

#define smmu_to_host(_smmu) \
	container_of(_smmu, struct host_arm_smmu_device, smmu)

static size_t				kvm_arm_smmu_cur;
static size_t				kvm_arm_smmu_count;
static struct hyp_arm_smmu_v3_device_pv	*kvm_arm_smmu_array;
static DEFINE_IDA(kvm_arm_smmu_domain_ida);

static struct platform_driver kvm_arm_smmu_driver;

static struct arm_smmu_device *
kvm_arm_smmu_get_by_fwnode(struct fwnode_handle *fwnode)
{
	struct device *dev;

	dev = driver_find_device_by_fwnode(&kvm_arm_smmu_driver.driver, fwnode);
	put_device(dev);
	return dev ? dev_get_drvdata(dev) : NULL;
}

static struct iommu_device *kvm_arm_smmu_probe_device(struct device *dev)
{
	struct arm_smmu_device *smmu;
	struct iommu_fwspec *fwspec = dev_iommu_fwspec_get(dev);
	struct arm_smmu_master *master;
	int ret;

	if (WARN_ON_ONCE(dev_iommu_priv_get(dev)))
		return ERR_PTR(-EBUSY);

	smmu = kvm_arm_smmu_get_by_fwnode(fwspec->iommu_fwnode);
	if (!smmu)
		return ERR_PTR(-ENODEV);

	master = kzalloc_obj(*master);
	if (!master)
		return ERR_PTR(-ENOMEM);

	master->dev = dev;
	master->smmu = smmu;
	dev_iommu_priv_set(dev, master);
	device_property_read_u32(dev, "pasid-num-bits", &master->ssid_bits);
	master->ssid_bits = min(smmu->ssid_bits, master->ssid_bits);
	/* The hypervisor only supports linear CD tables. */
	master->ssid_bits = min_t(unsigned int, master->ssid_bits,
				  CTXDESC_LINEAR_CDMAX);

	ret = arm_smmu_insert_master(smmu, master, false);
	if (ret)
		goto err_free_master;

	device_link_add(dev, smmu->dev,
			DL_FLAG_PM_RUNTIME |
			DL_FLAG_AUTOREMOVE_SUPPLIER);

	return &smmu->iommu;

err_free_master:
	kfree(master);
	return ERR_PTR(ret);
}

static bool kvm_arm_smmu_capable(struct device *dev, enum iommu_cap cap)
{
	struct arm_smmu_master *master = dev_iommu_priv_get(dev);

	switch (cap) {
	case IOMMU_CAP_CACHE_COHERENCY:
		return master->smmu->features & ARM_SMMU_FEAT_COHERENCY;
	case IOMMU_CAP_NOEXEC:
		return true;
	default:
		return false;
	}
}

/* Detach all the streams of @dev from @domain, or none of them. */
static int kvm_arm_smmu_detach_dev_pasid(struct device *dev,
					 struct iommu_domain *domain,
					 ioasid_t pasid)
{
	int i, ret;
	struct arm_smmu_master *master = dev_iommu_priv_get(dev);
	struct host_arm_smmu_device *host_smmu = smmu_to_host(master->smmu);
	struct kvm_arm_smmu_domain *kvm_smmu_domain = to_kvm_smmu_domain(domain);

	if (domain->type == IOMMU_DOMAIN_IDENTITY) {
		if (WARN_ON(pasid))
			return -EINVAL;
		for (i = 0; i < master->num_streams; i++) {
			u32 sid = master->streams[i].id;

			ret = pkvm_iommu_set_identity(hyp_drv_id, host_smmu->id, sid, false, 0);
			if (ret) {
				dev_err(dev, "Failed to disable identity(sid=0x%x) %d\n",
					sid, ret);
				goto out_err_identity;
			}
		}
		return 0;
	}

	for (i = 0; i < master->num_streams; i++) {
		ret = pkvm_iommu_detach_dev(host_smmu->id, kvm_smmu_domain->id,
					    master->streams[i].id, pasid);
		if (ret) {
			dev_err(dev, "Failed to detach device from SMMUv3: %d\n", ret);
			goto out_err;
		}
	}
	return 0;
out_err:
	while (i--) {
		if (pkvm_iommu_attach_dev(host_smmu->id, kvm_smmu_domain->id,
					  master->streams[i].id, pasid,
					  master->ssid_bits, 0))
			dev_err(dev, "Failed to reattach the previous domain\n");
	}
	return ret;
out_err_identity:
	while (i--) {
		if (pkvm_iommu_set_identity(hyp_drv_id, host_smmu->id,
					    master->streams[i].id, true, 0))
			dev_err(dev, "Failed to reattach the previous domain\n");
	}
	return ret;
}

static void kvm_arm_smmu_release_device(struct device *dev)
{
	struct arm_smmu_master *master = dev_iommu_priv_get(dev);

	arm_smmu_remove_master(master);
	kfree(master);
}

/* The core keeps a device on @old when attaching another domain fails. */
static void kvm_arm_smmu_reattach_dev_pasid(struct device *dev,
					    struct iommu_domain *old,
					    ioasid_t pasid)
{
	int ret;

	if (!old || old->type == IOMMU_DOMAIN_BLOCKED)
		return;

	if (pasid)
		ret = old->ops->set_dev_pasid(old, dev, pasid, NULL);
	else
		ret = old->ops->attach_dev(old, dev, NULL);
	if (ret)
		dev_err(dev, "Failed to reattach the previous domain: %d\n", ret);
}

static int kvm_arm_smmu_attach_dev_pasid(struct iommu_domain *domain,
					 struct device *dev, ioasid_t pasid,
					 struct iommu_domain *old)
{
	int i, ret = 0;
	struct arm_smmu_master *master = dev_iommu_priv_get(dev);
	struct host_arm_smmu_device *host_smmu = smmu_to_host(master->smmu);
	struct kvm_arm_smmu_domain *kvm_smmu_domain = to_kvm_smmu_domain(domain);

	/* IOMMU_DOMAIN_BLOCKED are not backed by kvm_arm_smmu_domain. */
	if (domain->type != IOMMU_DOMAIN_BLOCKED &&
	    master->smmu != kvm_smmu_domain->smmu)
		return -EINVAL;

	/* Blocked devices have invalid STEs as they are detached. */
	if (old && old->type != IOMMU_DOMAIN_BLOCKED) {
		ret = kvm_arm_smmu_detach_dev_pasid(dev, old, pasid);
		if (ret)
			return ret;
	}

	if (domain->type == IOMMU_DOMAIN_BLOCKED)
		return 0;

	for (i = 0; i < master->num_streams; i++) {
		ret = pkvm_iommu_attach_dev(host_smmu->id, kvm_smmu_domain->id,
					    master->streams[i].id, pasid,
					    master->ssid_bits, 0);
		if (ret) {
			dev_err(dev, "Failed to attach device to SMMUv3: %d\n", ret);
			goto out_err;
		}
	}
	return ret;
out_err:
	while (i--)
		pkvm_iommu_detach_dev(host_smmu->id, kvm_smmu_domain->id,
				      master->streams[i].id, pasid);
	kvm_arm_smmu_reattach_dev_pasid(dev, old, pasid);
	return ret;
}

static int kvm_arm_smmu_attach_dev(struct iommu_domain *domain,
				   struct device *dev,
				   struct iommu_domain *old)
{
	return kvm_arm_smmu_attach_dev_pasid(domain, dev, 0, old);
}

/*
 * The main kvm_arm_smmu_attach_dev() handles also the blocked domain.
 *
 * The hypervisor keeps the CD table of a stream with its PASID 0: a PASID can
 * only be attached while the RID has a paging domain, and that domain can only
 * be detached after the other PASIDs. Any other order fails with an error.
 * In-tree callers only use another order for PCI devices (iommufd through
 * vfio-pci, PCI reset), and PCI devices have no PASID with this driver. With
 * PCI PASID support it would be a limitation for PCI reset, which blocks the
 * RID before the PASIDs.
 */
static const struct iommu_domain_ops kvm_arm_smmu_blocked_ops = {
	.attach_dev = kvm_arm_smmu_attach_dev,
	.set_dev_pasid = kvm_arm_smmu_attach_dev_pasid,
};

static int kvm_arm_smmu_domain_finalize(struct kvm_arm_smmu_domain *kvm_smmu_domain,
					struct arm_smmu_master *master)
{
	int ret = 0;
	struct arm_smmu_device *smmu = master->smmu;
	struct host_arm_smmu_device *host_smmu = smmu_to_host(smmu);
	struct io_pgtable_cfg cfg;
	unsigned long ias = (smmu->features &
			     ARM_SMMU_FEAT_VAX) ? 52 : 48;

	cfg.ias = min_t(unsigned long, ias, VA_BITS);
	cfg.oas = smmu->oas;
	cfg.pgsize_bitmap = smmu->pgsize_bitmap;

	arm_lpae_restrict_pgsizes(&cfg);
	kvm_smmu_domain->domain.pgsize_bitmap = cfg.pgsize_bitmap;
	kvm_smmu_domain->domain.geometry.aperture_end = (1UL << cfg.ias) - 1;
	kvm_smmu_domain->domain.geometry.force_aperture = true;

	/* The domain ID is the ASID of its stage-1 translation. */
	ret = ida_alloc_range(&kvm_arm_smmu_domain_ida, 0,
			      min(KVM_IOMMU_MAX_HOST_DOMAINS, 1 << smmu->asid_bits) - 1,
			      GFP_KERNEL);
	if (ret < 0)
		return ret;

	kvm_smmu_domain->id = ret;
	ret = pkvm_iommu_alloc_domain(hyp_drv_id, host_smmu->id, kvm_smmu_domain->id,
				      KVM_ARM_SMMU_DOMAIN_S1);
	if (ret) {
		ida_free(&kvm_arm_smmu_domain_ida, kvm_smmu_domain->id);
		return ret;
	}

	kvm_smmu_domain->smmu = smmu;
	return ret;
}

static int kvm_arm_smmu_map_pages(struct iommu_domain *domain,
				  unsigned long iova, phys_addr_t paddr,
				  size_t pgsize, size_t pgcount, int prot,
				  gfp_t gfp, size_t *total_mapped)
{
	struct kvm_arm_smmu_domain *kvm_smmu_domain = to_kvm_smmu_domain(domain);

	if (!kvm_smmu_domain->smmu)
		return -ENODEV;

	return pkvm_iommu_map_pages(kvm_smmu_domain->id, iova, paddr,
				    pgsize, pgcount, prot, gfp, total_mapped);
}

static size_t kvm_arm_smmu_unmap_pages(struct iommu_domain *domain,
				       unsigned long iova, size_t pgsize,
				       size_t pgcount,
				       struct iommu_iotlb_gather *iotlb_gather)
{
	struct kvm_arm_smmu_domain *kvm_smmu_domain = to_kvm_smmu_domain(domain);

	if (!kvm_smmu_domain->smmu)
		return 0;

	return pkvm_iommu_unmap_pages(kvm_smmu_domain->id, iova, pgsize, pgcount);
}

/* An unmap is invalidated before its hypercall returns: nothing is left to flush. */
static void kvm_arm_smmu_flush_iotlb_all(struct iommu_domain *domain)
{
}

static phys_addr_t kvm_arm_smmu_iova_to_phys(struct iommu_domain *domain,
					     dma_addr_t iova)
{
	struct kvm_arm_smmu_domain *kvm_smmu_domain = to_kvm_smmu_domain(domain);

	if (!kvm_smmu_domain->smmu)
		return 0;

	return pkvm_iommu_iova_to_phys(kvm_smmu_domain->id, iova);
}

static struct kvm_arm_smmu_domain *kvm_arm_smmu_domain_alloc(void)
{
	struct kvm_arm_smmu_domain *smmu_domain;

	smmu_domain = kzalloc_obj(*smmu_domain);
	if (!smmu_domain)
		return ERR_PTR(-ENOMEM);
	return smmu_domain;
}

static struct iommu_domain *kvm_arm_smmu_domain_alloc_paging(struct device *dev)
{
	struct kvm_arm_smmu_domain *smmu_domain = kvm_arm_smmu_domain_alloc();
	struct arm_smmu_master *master = dev_iommu_priv_get(dev);
	int ret;

	if (IS_ERR(smmu_domain))
		return ERR_PTR(PTR_ERR(smmu_domain));

	ret = kvm_arm_smmu_domain_finalize(smmu_domain, master);
	if (ret) {
		kfree(smmu_domain);
		return ERR_PTR(ret);
	}
	return &smmu_domain->domain;
}

static void kvm_arm_smmu_free_domain(struct iommu_domain *domain)
{
	int ret;
	struct kvm_arm_smmu_domain *kvm_smmu_domain = to_kvm_smmu_domain(domain);
	struct arm_smmu_device *smmu = kvm_smmu_domain->smmu;

	if (smmu) {
		ret = pkvm_iommu_free_domain(kvm_smmu_domain->id);
		if (ret)
			dev_err(smmu->dev, "Failed to free domain %d\n", ret);
		else
			ida_free(&kvm_arm_smmu_domain_ida, kvm_smmu_domain->id);
	}
	kfree(kvm_smmu_domain);
}

static struct iommu_domain kvm_arm_smmu_blocked_domain = {
	.type = IOMMU_DOMAIN_BLOCKED,
	.ops = &kvm_arm_smmu_blocked_ops,
};

static int kvm_arm_smmu_def_domain_type(struct device *dev)
{
	if (device_property_read_bool(dev, "iommu-idmapped"))
		return IOMMU_DOMAIN_IDENTITY;
	return 0;
}

static int kvm_arm_smmu_attach_dev_identity(struct iommu_domain *domain,
					    struct device *dev, struct iommu_domain *old)
{
	struct arm_smmu_master *master = dev_iommu_priv_get(dev);
	struct arm_smmu_device *smmu = master->smmu;
	struct host_arm_smmu_device *host_smmu = smmu_to_host(smmu);
	int i, ret = 0;

	if (old && old->type != IOMMU_DOMAIN_BLOCKED) {
		ret = kvm_arm_smmu_detach_dev_pasid(dev, old, 0);
		if (ret)
			return ret;
	}

	for (i = 0; i < master->num_streams; i++) {
		u32 sid = master->streams[i].id;

		ret = pkvm_iommu_set_identity(hyp_drv_id, host_smmu->id, sid, true, 0);
		if (ret) {
			dev_err(dev, "Failed to enable identity(sid=0x%x) %d\n", sid, ret);
			break;
		}
	}
	if (ret) {
		while (i--)
			pkvm_iommu_set_identity(hyp_drv_id, host_smmu->id,
						master->streams[i].id, false, 0);
		kvm_arm_smmu_reattach_dev_pasid(dev, old, 0);
	}
	return ret;
}

static const struct iommu_domain_ops kvm_arm_smmu_identity_ops = {
	.attach_dev = kvm_arm_smmu_attach_dev_identity,
};

static struct iommu_domain kvm_arm_smmu_identity_domain = {
	.type = IOMMU_DOMAIN_IDENTITY,
	.ops = &kvm_arm_smmu_identity_ops,
};

struct kvm_arm_smmu_map_sg {
	struct iommu_map_cookie_sg cookie;
	struct pkvm_iommu_sg *sg;
	unsigned int ptr;
	unsigned long iova;
	int prot;
	gfp_t gfp;
	unsigned int nents;
	size_t total_mapped;
	size_t size; /* Total size of entries not mapped yet. */
};

static struct iommu_map_cookie_sg *kvm_arm_smmu_alloc_cookie_sg(unsigned long iova,
								int prot,
								unsigned int nents,
								gfp_t gfp)
{
	int ret;
	struct kvm_arm_smmu_map_sg *map_sg = kzalloc_obj(*map_sg, gfp);

	if (!map_sg)
		return NULL;

	/* Rounds nents to allocate to page aligned size. */
	map_sg->nents = pkvm_iommu_sg_nents_round(nents);
	map_sg->sg = pkvm_iommu_sg_alloc(map_sg->nents, gfp);
	if (!map_sg->sg) {
		kfree(map_sg);
		return NULL;
	}
	map_sg->iova = iova;
	map_sg->prot = prot;
	map_sg->gfp = gfp;
	ret = pkvm_iommu_share_hyp_sg(map_sg->sg, map_sg->nents);
	if (ret) {
		pkvm_iommu_sg_free(map_sg->sg, map_sg->nents);
		kfree(map_sg);
		return NULL;
	}

	return &map_sg->cookie;
}

static int kvm_arm_smmu_add_deferred_map_sg(struct iommu_map_cookie_sg *cookie,
					    phys_addr_t paddr, size_t pgsize, size_t pgcount)
{
	struct kvm_arm_smmu_map_sg *map_sg = container_of(cookie, struct kvm_arm_smmu_map_sg,
							  cookie);
	struct pkvm_iommu_sg *sg = map_sg->sg;
	struct kvm_arm_smmu_domain *kvm_smmu_domain = to_kvm_smmu_domain(map_sg->cookie.domain);
	size_t mapped;

	if (!kvm_smmu_domain->smmu)
		return -ENODEV;

	/* Out of space, flush the list. */
	if (map_sg->nents == map_sg->ptr) {
		mapped = pkvm_iommu_map_sg(kvm_smmu_domain->id, sg, map_sg->iova,
					   map_sg->ptr, map_sg->prot, map_sg->gfp);
		/*
		 * Something went wrong, undo the mappings from the current sg list,
		 * leaving total mapped as it would be unmapped from core code as
		 * kvm_arm_smmu_consume_deferred_map_sg() would return total_mapped.
		 */
		if (mapped != map_sg->size) {
			iommu_unmap(&kvm_smmu_domain->domain, map_sg->iova, mapped);
			/*
			 * The core code will try to consume the list in the error path
			 * don't attempt to map this list again as it already failed, so
			 * no need to waste time.
			 */
			map_sg->ptr = 0;
			return -EINVAL;
		}
		map_sg->ptr = 0;
		map_sg->iova += mapped;
		map_sg->total_mapped += mapped;
		map_sg->size = 0;
	}

	sg[map_sg->ptr].phys = paddr;
	sg[map_sg->ptr].pgsize = pgsize;
	sg[map_sg->ptr].pgcount = pgcount;
	map_sg->size += pgsize * pgcount;
	map_sg->ptr++;
	return 0;
}

static size_t kvm_arm_smmu_consume_deferred_map_sg(struct iommu_map_cookie_sg *cookie)
{
	struct kvm_arm_smmu_map_sg *map_sg = container_of(cookie, struct kvm_arm_smmu_map_sg,
							  cookie);
	struct pkvm_iommu_sg *sg = map_sg->sg;
	size_t total_mapped = map_sg->total_mapped;
	struct kvm_arm_smmu_domain *kvm_smmu_domain = to_kvm_smmu_domain(map_sg->cookie.domain);

	/* Might be cleared from error path. */
	if (map_sg->ptr)
		total_mapped += pkvm_iommu_map_sg(kvm_smmu_domain->id, sg, map_sg->iova,
						  map_sg->ptr, map_sg->prot, map_sg->gfp);
	pkvm_iommu_unshare_hyp_sg(sg, map_sg->nents);
	pkvm_iommu_sg_free(sg, map_sg->nents);
	kfree(map_sg);
	return total_mapped;
}

static struct iommu_ops kvm_arm_smmu_ops = {
	.identity_domain	= &kvm_arm_smmu_identity_domain,
	.capable		= kvm_arm_smmu_capable,
	.device_group		= arm_smmu_device_group,
	.of_xlate		= arm_smmu_of_xlate,
	.get_resv_regions	= arm_smmu_get_resv_regions,
	.probe_device		= kvm_arm_smmu_probe_device,
	.release_device		= kvm_arm_smmu_release_device,
	.release_domain		= &kvm_arm_smmu_blocked_domain,
	.owner			= THIS_MODULE,
	.domain_alloc_paging	= kvm_arm_smmu_domain_alloc_paging,
	.blocked_domain		= &kvm_arm_smmu_blocked_domain,
	.def_domain_type	= kvm_arm_smmu_def_domain_type,
	.default_domain_ops	= &(const struct iommu_domain_ops) {
		.attach_dev	= kvm_arm_smmu_attach_dev,
		.set_dev_pasid	= kvm_arm_smmu_attach_dev_pasid,
		.iova_to_phys	= kvm_arm_smmu_iova_to_phys,
		.map_pages	= kvm_arm_smmu_map_pages,
		.unmap_pages	= kvm_arm_smmu_unmap_pages,
		.flush_iotlb_all = kvm_arm_smmu_flush_iotlb_all,
		.free		= kvm_arm_smmu_free_domain,
		.alloc_cookie_sg = kvm_arm_smmu_alloc_cookie_sg,
		.add_deferred_map_sg = kvm_arm_smmu_add_deferred_map_sg,
		.consume_deferred_map_sg = kvm_arm_smmu_consume_deferred_map_sg,
	}
};

static bool kvm_arm_smmu_validate_features(struct arm_smmu_device *smmu)
{
	unsigned int required_features =
		ARM_SMMU_FEAT_TT_LE |
		ARM_SMMU_FEAT_TRANS_S1 |
		ARM_SMMU_FEAT_TRANS_S2;
	unsigned int forbidden_features =
		ARM_SMMU_FEAT_STALL_FORCE;
	unsigned int keep_features =
		ARM_SMMU_FEAT_2_LVL_STRTAB	|
		ARM_SMMU_FEAT_2_LVL_CDTAB	|
		ARM_SMMU_FEAT_TT_LE		|
		ARM_SMMU_FEAT_SEV		|
		ARM_SMMU_FEAT_COHERENCY		|
		ARM_SMMU_FEAT_TRANS_S1		|
		ARM_SMMU_FEAT_TRANS_S2		|
		ARM_SMMU_FEAT_VAX		|
		ARM_SMMU_FEAT_RANGE_INV		|
		ARM_SMMU_FEAT_ATTR_TYPES_OVR;

	if (smmu->options & ARM_SMMU_OPT_PAGE0_REGS_ONLY) {
		dev_err(smmu->dev, "unsupported layout\n");
		return false;
	}

	if (static_branch_unlikely(&arm_smmu_erratum_repeat_tlbi_cfgi_key)) {
		dev_err(smmu->dev, "unsupported erratum (repeat tlbi)\n");
		return false;
	}

	if ((smmu->features & required_features) != required_features) {
		dev_err(smmu->dev, "missing features 0x%x\n",
			required_features & ~smmu->features);
		return false;
	}

	if (smmu->features & forbidden_features) {
		dev_err(smmu->dev, "features 0x%x forbidden\n",
			smmu->features & forbidden_features);
		return false;
	}

	smmu->features &= keep_features;

	return true;
}

static irqreturn_t kvm_arm_smmu_evt_handler(int irq, void *dev)
{
	int ret;
	irqreturn_t irq_ret;
	struct arm_smmu_device *smmu = dev;
	struct host_arm_smmu_device *host_smmu = smmu_to_host(smmu);
	bool has_pd = host_smmu->power_domain.type != KVM_POWER_DOMAIN_NONE;

	/* Threaded, so the SMMU can be resumed to drain the queue. */
	if (has_pd) {
		ret = pm_runtime_resume_and_get(smmu->dev);
		if (ret < 0) {
			dev_err(smmu->dev, "Failed to resume device: %d\n", ret);
			return IRQ_NONE;
		}
	}

	irq_ret = arm_smmu_evtq_common(irq, dev, arm_smmu_handle_event, NULL);

	if (has_pd)
		pm_runtime_put(smmu->dev);

	return irq_ret;
}

static void kvm_arm_smmu_cmdq_err(struct arm_smmu_device *smmu)
{
	dev_err(smmu->dev, "Hypervisor command queue corrupted!\n");
	BUG();
}

static irqreturn_t kvm_arm_smmu_gerror_handler(int irq, void *dev)
{
	int ret;
	irqreturn_t irq_ret;
	struct arm_smmu_device *smmu = dev;
	struct host_arm_smmu_device *host_smmu = smmu_to_host(smmu);
	bool has_pd = host_smmu->power_domain.type != KVM_POWER_DOMAIN_NONE;

	/* Hard IRQ context, the SMMU cannot be resumed from here. */
	if (has_pd) {
		ret = pm_runtime_get_if_active(smmu->dev);
		if (ret <= 0) {
			dev_err(smmu->dev, "Unable to handle global error interrupt because device not runtime active\n");
			return IRQ_NONE;
		}
	}

	irq_ret = arm_smmu_gerror_common(irq, dev, kvm_arm_smmu_cmdq_err);

	if (has_pd)
		pm_runtime_put(smmu->dev);

	return irq_ret;
}

static irqreturn_t kvm_arm_smmu_combined_handler(int irq, void *dev)
{
	kvm_arm_smmu_gerror_handler(irq, dev);
	return IRQ_WAKE_THREAD;
}

static irqreturn_t kvm_arm_smmu_pri_handler(int irq, void *dev)
{
	struct arm_smmu_device *smmu = dev;

	dev_err(smmu->dev, "PRI not supported in KVM driver!\n");
	return IRQ_HANDLED;
}

static int kvm_arm_smmu_device_reset(struct host_arm_smmu_device *host_smmu)
{
	int ret;
	u32 reg;
	struct arm_smmu_device *smmu = &host_smmu->smmu;

	reg = readl_relaxed(smmu->base + ARM_SMMU_CR0);
	if (reg & CR0_SMMUEN)
		dev_warn(smmu->dev, "SMMU currently enabled! Resetting...\n");

	/* Disable bypass */
	host_smmu->boot_gbpa = readl_relaxed(smmu->base + ARM_SMMU_GBPA);
	ret = arm_smmu_update_gbpa(smmu, GBPA_ABORT, 0);
	if (ret)
		return ret;

	ret = arm_smmu_device_disable(smmu);
	if (ret)
		return ret;

	/* Stream table */
	arm_smmu_write_strtab(smmu);

	/* Command queue */
	writeq_relaxed(smmu->cmdq.q.q_base, smmu->base + ARM_SMMU_CMDQ_BASE);

	/* Event queue */
	writeq_relaxed(smmu->evtq.q.q_base, smmu->base + ARM_SMMU_EVTQ_BASE);
	writel_relaxed(smmu->evtq.q.llq.prod, smmu->base + SZ_64K + ARM_SMMU_EVTQ_PROD);
	writel_relaxed(smmu->evtq.q.llq.cons, smmu->base + SZ_64K + ARM_SMMU_EVTQ_CONS);

	ret = arm_smmu_setup_irqs(smmu,
				  kvm_arm_smmu_evt_handler,
				  kvm_arm_smmu_combined_handler,
				  kvm_arm_smmu_evt_handler,
				  kvm_arm_smmu_gerror_handler,
				  kvm_arm_smmu_pri_handler);
	if (ret)
		dev_err(smmu->dev, "Failed to setup irq handlers %d\n", ret);

	return 0;
}

static int kvm_arm_probe_power_domain(struct device *dev,
				      struct kvm_power_domain *pd)
{
	int ret;
	struct of_phandle_args args;

	if (!of_get_property(dev->of_node, "power-domains", NULL))
		return 0;

	ret = of_parse_phandle_with_args(dev->of_node, "power-domains",
					 "#power-domain-cells", 0, &args);
	if (ret)
		return ret;

	pd->type = KVM_POWER_DOMAIN_HOST_HVC;
	pd->device_id = kvm_arm_smmu_cur;
	of_node_put(args.np);
	return ret;
}

static int kvm_arm_smmu_probe(struct platform_device *pdev)
{
	int ret;
	size_t size;
	struct resource *res;
	struct arm_smmu_device *smmu;
	struct device *dev = &pdev->dev;
	struct host_arm_smmu_device *host_smmu;
	struct hyp_arm_smmu_v3_device_pv *hyp_smmu;

	if (kvm_arm_smmu_cur >= kvm_arm_smmu_count)
		return -ENOSPC;

	hyp_smmu = &kvm_arm_smmu_array[kvm_arm_smmu_cur];

	host_smmu = devm_kzalloc(dev, sizeof(*host_smmu), GFP_KERNEL);
	if (!host_smmu)
		return -ENOMEM;

	smmu = &host_smmu->smmu;
	smmu->dev = dev;

	ret = arm_smmu_fw_probe(pdev, smmu);
	if (ret)
		return ret;

	ret = kvm_arm_probe_power_domain(dev, &host_smmu->power_domain);
	if (ret)
		return ret;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -EINVAL;
	size = resource_size(res);
	if (size < SZ_128K) {
		dev_err(dev, "unsupported MMIO region size (%pr)\n", res);
		return -EINVAL;
	}
	host_smmu->ioaddr = res->start;
	host_smmu->id = kvm_arm_smmu_cur;

	smmu->base = devm_ioremap_resource(dev, res);
	if (IS_ERR(smmu->base))
		return PTR_ERR(smmu->base);

	arm_smmu_probe_irq(pdev, smmu);

	ret = arm_smmu_device_hw_probe(smmu);
	if (ret)
		return ret;

	if (!kvm_arm_smmu_validate_features(smmu))
		return -ENODEV;

	/* The common code capped the command queue at the hardware maximum */
	smmu->cmdq.q.llq.max_n_shift =
		arm_smmu_queue_max_n_shift(smmu->cmdq.q.llq.max_n_shift,
					   CMDQ_ENT_SZ_SHIFT,
					   min(CMDQ_MAX_SZ_SHIFT, cmdq_max_n_shift));

	ret = arm_smmu_init_one_queue(smmu, &smmu->cmdq.q, smmu->base,
				      ARM_SMMU_CMDQ_PROD, ARM_SMMU_CMDQ_CONS,
				      CMDQ_ENT_DWORDS, "cmdq");
	if (ret)
		return ret;

	ret = arm_smmu_init_one_queue(smmu, &smmu->evtq.q, smmu->base + SZ_64K,
				      ARM_SMMU_EVTQ_PROD, ARM_SMMU_EVTQ_CONS,
				      EVTQ_ENT_DWORDS, "evtq");
	if (ret)
		return ret;

	ret = arm_smmu_init_strtab(smmu);
	if (ret)
		return ret;

	ret = kvm_arm_smmu_device_reset(host_smmu);
	if (ret)
		return ret;

	mutex_init(&smmu->streams_mutex);
	platform_set_drvdata(pdev, smmu);

	if (host_smmu->power_domain.type != KVM_POWER_DOMAIN_NONE) {
		pm_runtime_set_active(dev);
		pm_runtime_enable(dev);
		/*
		 * Take a reference to keep the SMMU powered on while the hypervisor
		 * initializes it.
		 */
		pm_runtime_resume_and_get(dev);
	}

	/* Hypervisor parameters */
	hyp_smmu->common.cmdq = smmu->cmdq.q;
	hyp_smmu->common.strtab_cfg = smmu->strtab_cfg;
	hyp_smmu->common.pgsize_bitmap = smmu->pgsize_bitmap;
	hyp_smmu->common.oas = smmu->oas;
	hyp_smmu->common.mmio_addr = host_smmu->ioaddr;
	hyp_smmu->common.mmio_size = size;
	hyp_smmu->common.features = smmu->features;
	hyp_smmu->common.options = smmu->options;
	hyp_smmu->asid_bits = smmu->asid_bits;
	hyp_smmu->vmid_bits = smmu->vmid_bits;
	hyp_smmu->ssid_bits = smmu->ssid_bits;
	hyp_smmu->evtq = smmu->evtq.q;
	hyp_smmu->power_domain = host_smmu->power_domain;
	kvm_arm_smmu_cur++;

	return 0;
}

static void kvm_arm_smmu_remove(struct platform_device *pdev)
{
	struct arm_smmu_device *smmu = platform_get_drvdata(pdev);
	struct host_arm_smmu_device *host_smmu = smmu_to_host(smmu);

	/*
	 * There was an error during hypervisor setup. The hyp driver may
	 * have already enabled the device, so disable it.
	 */
	arm_smmu_device_disable(smmu);
	arm_smmu_update_gbpa(smmu, host_smmu->boot_gbpa, GBPA_ABORT);
	if (host_smmu->power_domain.type != KVM_POWER_DOMAIN_NONE) {
		pm_runtime_set_suspended(&pdev->dev);
		pm_runtime_disable(&pdev->dev);
	}
	arm_smmu_unregister_iommu(smmu);
}

static int kvm_arm_smmu_suspend(struct device *dev)
{
	struct arm_smmu_device *smmu = dev_get_drvdata(dev);
	struct host_arm_smmu_device *host_smmu = smmu_to_host(smmu);

	if (host_smmu->power_domain.type == KVM_POWER_DOMAIN_HOST_HVC)
		return pkvm_iommu_suspend(host_smmu->id);
	return 0;
}

static int kvm_arm_smmu_resume(struct device *dev)
{
	struct arm_smmu_device *smmu = dev_get_drvdata(dev);
	struct host_arm_smmu_device *host_smmu = smmu_to_host(smmu);

	if (host_smmu->power_domain.type == KVM_POWER_DOMAIN_HOST_HVC)
		return pkvm_iommu_resume(host_smmu->id);
	return 0;
}

static const struct dev_pm_ops kvm_arm_smmu_pm_ops = {
	SET_RUNTIME_PM_OPS(kvm_arm_smmu_suspend, kvm_arm_smmu_resume, NULL)
};

static const struct of_device_id arm_smmu_of_match[] = {
	{ .compatible = "arm,smmu-v3", },
	{ },
};

static struct platform_driver kvm_arm_smmu_driver = {
	.driver = {
		.name = "kvm-arm-smmu-v3",
		.of_match_table = arm_smmu_of_match,
		.suppress_bind_attrs	= true,
		.pm = &kvm_arm_smmu_pm_ops,
	},
	.remove = kvm_arm_smmu_remove,
};

static int kvm_arm_smmu_array_alloc(void)
{
	int smmu_order;
	struct device_node *np;

	kvm_arm_smmu_count = 0;
	for_each_compatible_node(np, NULL, "arm,smmu-v3")
		kvm_arm_smmu_count++;

	if (!kvm_arm_smmu_count)
		return 0;

	/* Allocate the parameter list shared with the hypervisor */
	smmu_order = get_order(kvm_arm_smmu_count * sizeof(*kvm_arm_smmu_array));
	kvm_arm_smmu_array = (void *)__get_free_pages(GFP_KERNEL | __GFP_ZERO,
						      smmu_order);
	if (!kvm_arm_smmu_array)
		return -ENOMEM;

	return 0;
}

static void kvm_arm_smmu_array_free(void)
{
	int order;

	order = get_order(kvm_arm_smmu_count * sizeof(*kvm_arm_smmu_array));
	free_pages((unsigned long)kvm_arm_smmu_array, order);
}

static int smmu_fin_device(struct device *dev, void *data)
{
	struct arm_smmu_device *smmu = dev_get_drvdata(dev);
	struct host_arm_smmu_device *host_smmu = smmu_to_host(smmu);

	if (host_smmu->power_domain.type != KVM_POWER_DOMAIN_NONE)
		pm_runtime_put(dev);

	return arm_smmu_register_iommu(smmu, &kvm_arm_smmu_ops, host_smmu->ioaddr);
}

static int kvm_arm_smmu_v3_post_init(void)
{
	if (!kvm_arm_smmu_count)
		return 0;
	WARN_ON(driver_for_each_device(&kvm_arm_smmu_driver.driver, NULL,
				       NULL, smmu_fin_device));
	return 0;
}

static int kvm_arm_smmu_v3_init_drv(void)
{
	int ret;

	ret = platform_driver_probe(&kvm_arm_smmu_driver, kvm_arm_smmu_probe);
	if (ret)
		goto err_free;

	if (kvm_arm_smmu_cur != kvm_arm_smmu_count) {
		/* A device exists but failed to probe */
		ret = -EUNATCH;
		goto err_free;
	}

#ifdef MODULE
	ret = pkvm_load_el2_module(kvm_nvhe_sym(smmu_init_hyp_module));
	if (ret) {
		pr_err("Failed to load SMMUv3 IOMMU EL2 module: %d\n", ret);
		goto err_free;
	}
#endif
	/*
	 * These variables are stored in the nVHE image, and won't be accessible
	 * after KVM initialization. Ownership of kvm_arm_smmu_array will be
	 * transferred to the hypervisor as well.
	 */
	kvm_hyp_arm_smmu_v3_pv_smmus = kvm_arm_smmu_array;
	kvm_hyp_arm_smmu_v3_pv_count = kvm_arm_smmu_count;

	ret = pkvm_iommu_register_hyp_ops(ksym_ref_addr_nvhe(smmu_pv_ops), &hyp_drv_id);
	if (ret)
		goto err_free;

	return kvm_arm_smmu_v3_post_init();
err_free:
	kvm_arm_smmu_array_free();
	return ret;
}

static int kvm_arm_smmu_v3_id(struct device *dev)
{
	struct arm_smmu_device *smmu = dev_get_drvdata(dev);
	struct host_arm_smmu_device *host_smmu = smmu_to_host(smmu);

	return host_smmu->id;
}

static int kvm_arm_v3_id_by_of(struct device_node *np, pkvm_handle_t *out_id)
{
	struct device *dev;

	dev = driver_find_device_by_of_node(&kvm_arm_smmu_driver.driver, np);
	if (!dev)
		return -ENODEV;

	*out_id = kvm_arm_smmu_v3_id(dev);
	put_device(dev);
	return 0;
}

static int kvm_arm_smmu_v3_num_ids(struct device *dev)
{
	struct iommu_fwspec *fwspec = dev_iommu_fwspec_get(dev);

	if (!fwspec || !kvm_arm_smmu_get_by_fwnode(fwspec->iommu_fwnode))
		return 0;

	return fwspec->num_ids;
}

static int kvm_arm_smmu_v3_device_id(struct device *dev, u32 idx,
				     pkvm_handle_t *out_iommu, u32 *out_sid)
{
	struct iommu_fwspec *fwspec = dev_iommu_fwspec_get(dev);
	struct arm_smmu_master *master;

	/* Behind another IOMMU driver the private data is not a master. */
	if (!fwspec || !kvm_arm_smmu_get_by_fwnode(fwspec->iommu_fwnode))
		return -ENODEV;

	master = dev_iommu_priv_get(dev);
	if (!master)
		return -ENODEV;
	if (idx >= fwspec->num_ids)
		return -ENOENT;

	*out_sid = fwspec->ids[idx];
	*out_iommu = kvm_arm_smmu_v3_id(master->smmu->dev);
	return 0;
}

static struct pkvm_iommu_driver kvm_smmu_v3_ops = {
	.init_driver = kvm_arm_smmu_v3_init_drv,
	.get_iommu_id_by_of = kvm_arm_v3_id_by_of,
	.get_device_iommu_num_ids = kvm_arm_smmu_v3_num_ids,
	.get_device_iommu_id = kvm_arm_smmu_v3_device_id,
};

static int kvm_arm_smmu_v3_register(void)
{
	size_t nr_pages = smmu_hyp_pgt_pages();
	int ret;

	if (!is_protected_kvm_enabled() || !nr_pages)
		return 0;

	ret = kvm_arm_smmu_array_alloc();
	if (ret || !kvm_arm_smmu_count)
		return ret;

	ret = pkvm_iommu_register_driver(&kvm_smmu_v3_ops, nr_pages);
	if (ret)
		kvm_arm_smmu_array_free();
	return ret;
}

/*
 * Register must run before de-privilege, before pkvm_iommu_init_driver().
 * A module must be loaded through the pKVM early loading, which loads it
 * before this point. Built-in drivers use core_initcall.
 */
#ifdef MODULE
module_init(kvm_arm_smmu_v3_register);
#else
core_initcall(kvm_arm_smmu_v3_register);
#endif
MODULE_DESCRIPTION("pKVM SMMUv3 para-virtual IOMMU driver");
MODULE_LICENSE("GPL");
