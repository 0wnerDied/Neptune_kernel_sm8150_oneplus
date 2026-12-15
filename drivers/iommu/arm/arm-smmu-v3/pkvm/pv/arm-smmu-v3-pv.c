// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2025 Google LLC
 * Author: Mostafa Saleh <smostafa@google.com>
 */
#include <asm/kvm_hyp.h>
#include <nvhe/alloc.h>
#include <nvhe/iommu.h>
#include <nvhe/mem_protect.h>
#include <nvhe/trace/trace.h>
#include <nvhe/trap_handler.h>

#include <linux/io-pgtable.h>
#include "../../../../io-pgtable-arm.h"

#include "../arm-smmu-v3-hyp.h"
#include "../arm-smmu-v3-lib-hyp.h"
#include "../../arm-smmu-v3-common-lib.h"
#include "../io-pgtable-arm-hyp.h"
#include "../arm-smmu-v3-module.h"

#define KVM_SMMU_UNMAPPED_MAX		511

struct kvm_smmu_unmapped {
	unsigned short ptr;
	u64 phys[KVM_SMMU_UNMAPPED_MAX];
	size_t size[KVM_SMMU_UNMAPPED_MAX];
};

static struct kvm_smmu_unmapped kvm_smmu_deferred_unuse[NR_CPUS];
#define smmu_this_cpu_ptr(arr)		(&((arr)[hyp_smp_processor_id()]))

#ifdef MODULE
const struct pkvm_module_ops *mod_ops;

void *memset(void *dst, int c, size_t count)
{
	return CALL_FROM_OPS(memset, dst, c, count);
}

void *__memset(void *dst, int c, size_t count)
{
	return memset(dst, c, count);
}

void *memcpy(void *dst, const void *src, size_t count)
{
	return CALL_FROM_OPS(memcpy, dst, src, count);
}

#ifdef CONFIG_NVHE_EL2_TRACING
void trace___hyp_printk(u16 fmt_id, int nr_args, u64 *args)
{
	CALL_FROM_OPS(tracing_mod_hyp_printk, fmt_id, nr_args, args);
}
#endif

/* Called by the pkvm_init_power_domain() inline, so not a macro. */
int pkvm_init_hvc_pd(struct kvm_power_domain *pd, const struct kvm_power_domain_ops *ops)
{
	return CALL_FROM_OPS(init_hvc_pd, pd, ops);
}
#endif /* MODULE */

size_t __ro_after_init kvm_hyp_arm_smmu_v3_pv_count;
struct hyp_arm_smmu_v3_device_pv *kvm_hyp_arm_smmu_v3_pv_smmus;

/* Protected by host_mmu.lock from core code. */
static struct io_pgtable *idmap_pgtable;

#define cmdq_size(cmdq)	((1UL << ((cmdq)->llq.max_n_shift)) * CMDQ_ENT_DWORDS * 8)

#define for_each_smmu(smmu) \
	for ((smmu) = kvm_hyp_arm_smmu_v3_pv_smmus; \
	     (smmu) != &kvm_hyp_arm_smmu_v3_pv_smmus[kvm_hyp_arm_smmu_v3_pv_count]; \
	     (smmu)++)

/*
 * SMMUv3 domain:
 * @domain: Pointer to the IOMMU domain.
 * @smmu: SMMU owner of the domain
 * @type: Type of domain (S1, S2)
 * @pgt_lock: Lock for page table
 * @pgtable: io_pgtable instance for this domain
 */
struct hyp_arm_smmu_v3_domain {
	struct kvm_hyp_iommu_domain		*domain;
	struct hyp_arm_smmu_v3_device_pv	*smmu;
	u32					type;
	hyp_spinlock_t				pgt_lock;
	struct io_pgtable			*pgtable;
};

static struct hyp_arm_smmu_v3_device_pv *smmu_id_to_ptr(pkvm_handle_t smmu_id)
{
	if (smmu_id >= kvm_hyp_arm_smmu_v3_pv_count)
		return NULL;

	smmu_id = array_index_nospec(smmu_id, kvm_hyp_arm_smmu_v3_pv_count);
	return &kvm_hyp_arm_smmu_v3_pv_smmus[smmu_id];
}

static int smmu_write_cr0(struct hyp_arm_smmu_v3_device *smmu, u32 val)
{
	writel_relaxed(val, smmu->base + ARM_SMMU_CR0);
	return smmu_wait(false, readl_relaxed(smmu->base + ARM_SMMU_CR0ACK) == val);
}

static int smmu_send_cmd(struct hyp_arm_smmu_v3_device_pv *smmu,
			 struct arm_smmu_cmd *cmd)
{
	int ret;

	if (smmu->power_is_off)
		return 0;

	ret = smmu_add_cmd(&smmu->common, cmd);
	if (ret)
		return ret;

	return smmu_sync_cmd(&smmu->common);
}

/* Submit @cmds followed by a sync, waiting once for the queue space. */
static int smmu_submit_batch_sync(struct hyp_arm_smmu_v3_device *smmu,
				  struct arm_smmu_cmdq_batch *cmds)
{
	int i;
	int ret;

	ret = smmu_wait(false, smmu_cmdq_has_space(&smmu->cmdq, cmds->num));
	if (ret)
		return ret;

	for (i = 0; i < cmds->num; i++)
		smmu_add_cmd_raw(smmu, cmds->cmds[i].data);
	cmds->num = 0;

	return smmu_sync_cmd(smmu);
}

/* Add @cmd to @cmds, submitting the batch when it is full. */
static int smmu_batch_add_cmd(struct hyp_arm_smmu_v3_device *smmu,
			      struct arm_smmu_cmdq_batch *cmds,
			      struct arm_smmu_cmd *cmd)
{
	if (cmds->num == CMDQ_BATCH_ENTRIES) {
		int ret = smmu_submit_batch_sync(smmu, cmds);

		if (ret)
			return ret;
	}

	cmds->cmds[cmds->num++] = *cmd;
	return 0;
}

static void smmu_inv_domain(struct hyp_arm_smmu_v3_device_pv *smmu,
			    struct hyp_arm_smmu_v3_domain *smmu_domain)
{
	struct kvm_hyp_iommu_domain *domain = smmu_domain->domain;
	struct arm_smmu_cmd cmd = {};

	if (smmu_domain->type == KVM_ARM_SMMU_DOMAIN_S1)
		cmd = arm_smmu_make_cmd_tlbi(CMDQ_OP_TLBI_NH_ASID, domain->domain_id, 0);
	else
		cmd = arm_smmu_make_cmd_tlbi(CMDQ_OP_TLBI_S12_VMALL, 0, domain->domain_id);

	WARN_ON(smmu_send_cmd(smmu, &cmd));
}

static void smmu_tlb_flush_all(void *cookie)
{
	struct kvm_hyp_iommu_domain *domain = cookie;
	struct hyp_arm_smmu_v3_domain *smmu_domain = domain->priv;
	struct hyp_arm_smmu_v3_device_pv *smmu = smmu_domain->smmu;

	kvm_smmu_lock(&smmu->common);
	smmu_inv_domain(smmu, smmu_domain);
	kvm_smmu_unlock(&smmu->common);
}

/*
 * Invalidate [@iova, @iova + @size) with @cmd carrying the opcode and ASID or
 * VMID, in batches ending with a sync. Returns -E2BIG, before issuing any
 * command, for a range too large to invalidate by pages or with range
 * commands, the caller invalidates the whole domain.
 */
static int smmu_tlb_inv_range_cmds(struct hyp_arm_smmu_v3_device *smmu,
				   unsigned long pgsize_bitmap,
				   struct arm_smmu_cmd *cmd, unsigned long iova,
				   size_t size, size_t granule, bool leaf)
{
	struct arm_smmu_cmdq_batch cmds;
	unsigned long end = iova + size;
	unsigned int i;
	int ret;

	cmds.num = 0;

	if (smmu->features & ARM_SMMU_FEAT_RANGE_INV) {
		struct arm_smmu_tlbi tlbi = {
			.iova = iova,
			.size = size,
			.iopte_size = granule,
			.tgsz_lg2 = __ffs(pgsize_bitmap),
			.leaf_only = leaf,
		};

		arm_smmu_tlbi_calc_range(&tlbi, false);
		if (tlbi.range.use_full_inv)
			return -E2BIG;

		for (i = 0; i < tlbi.range.num_cmds; i++) {
			struct arm_smmu_cmd range_cmd = tlbi.range.cmds[i];

			range_cmd.data[0] |= cmd->data[0];
			ret = smmu_batch_add_cmd(smmu, &cmds, &range_cmd);
			if (ret)
				return ret;
		}
		return smmu_submit_batch_sync(smmu, &cmds);
	}

	/* Same threshold as arm_smmu_tlbi_calc_single(). */
	if (size / granule > 512)
		return -E2BIG;

	for (; iova < end; iova += granule) {
		cmd->data[1] = FIELD_PREP(CMDQ_TLBI_1_LEAF, leaf) |
			       (iova & ~GENMASK_U64(11, 0));
		ret = smmu_batch_add_cmd(smmu, &cmds, cmd);
		if (ret)
			return ret;
	}
	return smmu_submit_batch_sync(smmu, &cmds);
}

static void smmu_tlb_inv_range(struct kvm_hyp_iommu_domain *domain,
			       unsigned long iova, size_t size, size_t granule,
			       bool leaf)
{
	struct hyp_arm_smmu_v3_domain *smmu_domain = domain->priv;
	struct hyp_arm_smmu_v3_device_pv *smmu = smmu_domain->smmu;
	unsigned long end = iova + size;
	struct arm_smmu_cmd cmd;
	int ret;

	if (smmu_domain->type == KVM_ARM_SMMU_DOMAIN_S1)
		cmd = arm_smmu_make_cmd_tlbi(CMDQ_OP_TLBI_NH_VA, domain->domain_id, 0);
	else
		cmd = arm_smmu_make_cmd_tlbi(CMDQ_OP_TLBI_S2_IPA, 0, domain->domain_id);
	/*
	 * There are no mappings at high addresses since we don't use TTB1, so
	 * no overflow possible.
	 */
	BUG_ON(end < iova);
	kvm_smmu_lock(&smmu->common);
	if (smmu->power_is_off) {
		kvm_smmu_unlock(&smmu->common);
		return;
	}
	ret = smmu_tlb_inv_range_cmds(&smmu->common,
				      smmu_domain->pgtable->cfg.pgsize_bitmap,
				      &cmd, iova, size, granule, leaf);
	if (ret == -E2BIG)
		smmu_inv_domain(smmu, smmu_domain);
	else
		WARN_ON(ret);
	kvm_smmu_unlock(&smmu->common);
}

static void smmu_tlb_flush_walk(unsigned long iova, size_t size,
				size_t granule, void *cookie)
{
	smmu_tlb_inv_range(cookie, iova, size, granule, false);
}

static void smmu_tlb_add_page(struct iommu_iotlb_gather *gather,
			      unsigned long iova, size_t granule,
			      void *cookie)
{
	if (gather)
		pkvm_iommu_iotlb_gather_add_page(cookie, gather, iova, granule);
	else
		smmu_tlb_inv_range(cookie, iova, granule, granule, true);
}

static const struct iommu_flush_ops smmu_tlb_ops = {
	.tlb_flush_all  = smmu_tlb_flush_all,
	.tlb_flush_walk = smmu_tlb_flush_walk,
	.tlb_add_page	= smmu_tlb_add_page,
};

static void smmu_flush_deferred_unuse(struct kvm_smmu_unmapped *unmapped);
static void smmu_iotlb_sync(struct kvm_hyp_iommu_domain *domain,
			    struct iommu_iotlb_gather *gather)
{
	if (gather->pgsize) {
		size_t size = gather->end - gather->start + 1;

		smmu_tlb_inv_range(domain, gather->start, size, gather->pgsize, true);
	}

	/*
	 * Drain even with an empty gather: the pages of a freed table are
	 * queued after tlb_flush_walk() without a gather entry, and a sync
	 * from smmu_put_pages() resets the gather while pages queued after
	 * it stay on the list. Both are already invalidated.
	 */
	smmu_flush_deferred_unuse(smmu_this_cpu_ptr(kvm_smmu_deferred_unuse));
}

static int smmu_sync_ste(struct hyp_arm_smmu_v3_device_pv *smmu, __le64 *step, u32 sid)
{
	struct arm_smmu_cmd cfgi_cmd = arm_smmu_make_cmd_cfgi_ste(sid, true);

	if (!(smmu->common.features & ARM_SMMU_FEAT_COHERENCY))
		kvm_flush_dcache_to_poc(step, STRTAB_STE_DWORDS << 3);

	return smmu_send_cmd(smmu, &cfgi_cmd);
}

static void smmu_flush_cd(struct hyp_arm_smmu_v3_device_pv *smmu, __le64 *cd)
{
	if (!(smmu->common.features & ARM_SMMU_FEAT_COHERENCY))
		kvm_flush_dcache_to_poc(cd, CTXDESC_CD_DWORDS << 3);
}

static int smmu_sync_cd(struct hyp_arm_smmu_v3_device_pv *smmu, __le64 *cd, u32 sid, u32 ssid)
{
	struct arm_smmu_cmd cmd = arm_smmu_make_cmd_cfgi_cd(sid, ssid, true);

	smmu_flush_cd(smmu, cd);
	return smmu_send_cmd(smmu, &cmd);
}

static int smmu_alloc_l2_strtab(struct hyp_arm_smmu_v3_device *smmu, u32 sid)
{
	struct arm_smmu_strtab_cfg *cfg = &smmu->strtab_cfg;
	struct arm_smmu_strtab_l1 *l1_desc;
	struct arm_smmu_strtab_l2 *l2table;
	u32 l1_idx = arm_smmu_strtab_l1_idx(sid);

	if (l1_idx >= cfg->l2.num_l1_ents)
		return -EINVAL;

	l1_desc = &cfg->l2.l1tab[l1_idx];
	if (l1_desc->l2ptr)
		return 0;

	l2table = pkvm_iommu_alloc_pages(get_order(sizeof(*l2table)));
	if (!l2table)
		return -ENOMEM;

	if (!(smmu->features & ARM_SMMU_FEAT_COHERENCY))
		kvm_flush_dcache_to_poc(l2table, sizeof(*l2table));
	/* Ensure the empty stream table is visible before the descriptor write */
	wmb();
	arm_smmu_write_strtab_l1_desc(l1_desc, hyp_virt_to_phys(l2table));
	return 0;
}

static struct arm_smmu_ste *
smmu_get_ste_ptr(struct hyp_arm_smmu_v3_device *smmu, u32 sid)
{
	struct arm_smmu_strtab_cfg *cfg = &smmu->strtab_cfg;

	if (smmu->features & ARM_SMMU_FEAT_2_LVL_STRTAB) {
		u32 l1_idx = arm_smmu_strtab_l1_idx(sid);
		struct arm_smmu_strtab_l2 *l2ptr;
		u64 l2_phys;

		if (l1_idx >= cfg->l2.num_l1_ents)
			return NULL;
		l2_phys = le64_to_cpu(cfg->l2.l1tab[l1_idx].l2ptr) & STRTAB_L1_DESC_L2PTR_MASK;
		/* The level-2 table hasn't been allocated for this SID. */
		if (!l2_phys)
			return NULL;
		l2ptr = hyp_phys_to_virt(l2_phys);
		/* Two-level walk */
		return &l2ptr->stes[arm_smmu_strtab_l2_idx(sid)];
	}

	if (sid >= cfg->linear.num_ents)
		return NULL;
	/* Simple linear lookup */
	return &cfg->linear.table[sid];
}

static struct arm_smmu_ste *
smmu_get_alloc_ste_ptr(struct hyp_arm_smmu_v3_device *smmu, u32 sid)
{
	if (smmu->features & ARM_SMMU_FEAT_2_LVL_STRTAB) {
		int ret = smmu_alloc_l2_strtab(smmu, sid);

		if (ret)
			return NULL;
	}
	return smmu_get_ste_ptr(smmu, sid);
}

static __le64 *smmu_get_cd_ptr(__le64 *cdtab, u32 ssid)
{
	/* Only linear supported for now. */
	return cdtab + ssid * CTXDESC_CD_DWORDS;
}

static __le64 *smmu_alloc_cd(struct hyp_arm_smmu_v3_device *smmu, u32 pasid_bits)
{
	u64 *cd_table;
	u32 requested_order;

	/* Only linear tables are supported, up to 64K for 1024 PASIDs. */
	if (pasid_bits > CTXDESC_LINEAR_CDMAX)
		return NULL;

	requested_order = get_order((1UL << pasid_bits) * (CTXDESC_CD_DWORDS << 3));
	cd_table = pkvm_iommu_alloc_pages(requested_order);
	if (!cd_table)
		return NULL;

	if (!(smmu->features & ARM_SMMU_FEAT_COHERENCY))
		kvm_flush_dcache_to_poc(cd_table, PAGE_SIZE << requested_order);

	return (__le64 *)hyp_virt_to_phys(cd_table);
}

static void smmu_free_cd(__le64 *cd_table)
{
	pkvm_iommu_free_pages(cd_table);
}

static void smmu_flush_deferred_unuse(struct kvm_smmu_unmapped *unmapped)
{
	while (unmapped->ptr) {
		unmapped->ptr--;
		WARN_ON(pkvm_iommu_unuse_dma(unmapped->phys[unmapped->ptr],
					     unmapped->size[unmapped->ptr]));
	}
}

/*
 * Called once the PTE is cleared and its invalidation queued in @gather, not
 * issued: the page can still be reached through the TLB, so it cannot be
 * unused from here.
 * Issuing the invalidation here defeats the point of iotlb_gather and issues
 * extra commands, hurting performance.
 * Instead, we keep track of those pages, and unuse them once TLBs are invalidated.
 */
static void smmu_put_pages(void *cookie, u64 phys, size_t size, struct iommu_iotlb_gather *gather)
{
	struct kvm_smmu_unmapped *unmapped = smmu_this_cpu_ptr(kvm_smmu_deferred_unuse);
	struct kvm_hyp_iommu_domain *domain = cookie;

	if (unmapped->ptr == KVM_SMMU_UNMAPPED_MAX) {
		/*
		 * Invalidate TLBs then flush requests.
		 * If gather is NULL that means page table is destroyed, and no devices are
		 * attached so we ignore TLB invalidation.
		 */
		if (gather) {
			smmu_iotlb_sync(domain, gather);
			iommu_iotlb_gather_init(gather);
		}
		smmu_flush_deferred_unuse(unmapped);
	}

	if (unmapped->ptr &&
	    (unmapped->phys[unmapped->ptr - 1] + unmapped->size[unmapped->ptr - 1]) == phys) {
		unmapped->size[unmapped->ptr - 1] += size;
	} else {
		unmapped->phys[unmapped->ptr] = phys;
		unmapped->size[unmapped->ptr] = size;
		unmapped->ptr++;
	}
}

static int smmu_domain_finalise(struct hyp_arm_smmu_v3_device_pv *smmu,
				struct kvm_hyp_iommu_domain *domain)
{
	struct io_pgtable_cfg cfg;
	struct hyp_arm_smmu_v3_domain *smmu_domain = domain->priv;
	enum io_pgtable_fmt fmt;
	struct io_pgtable_ops *ops;

	if (smmu_domain->type == KVM_ARM_SMMU_DOMAIN_S1) {
		size_t ias = (smmu->common.features & ARM_SMMU_FEAT_VAX) ? 52 : 48;

		fmt = ARM_64_LPAE_S1;
		cfg = (struct io_pgtable_cfg) {
			.pgsize_bitmap = smmu->common.pgsize_bitmap,
			.ias = min_t(unsigned long, ias, VA_BITS),
			.oas = smmu->common.oas,
			.coherent_walk = smmu->common.features & ARM_SMMU_FEAT_COHERENCY,
			.tlb = &smmu_tlb_ops,
			.put_pages = smmu_put_pages,
		};
	} else {
		fmt = ARM_64_LPAE_S2;
		cfg = (struct io_pgtable_cfg) {
			.pgsize_bitmap = smmu->common.pgsize_bitmap,
			.ias = smmu->common.oas,
			.oas = smmu->common.oas,
			.coherent_walk = smmu->common.features & ARM_SMMU_FEAT_COHERENCY,
			.tlb = &smmu_tlb_ops,
			.put_pages = smmu_put_pages,
		};
	}

	ops = pkvm_alloc_io_pgtable_ops(fmt, &cfg, domain);
	if (!ops)
		return -ENOMEM;
	smmu_domain->pgtable = io_pgtable_ops_to_pgtable(ops);
	return 0;
}

static u64 smmu_ste_instcfg(struct hyp_arm_smmu_v3_device_pv *smmu)
{
	return FIELD_PREP(STRTAB_STE_1_INSTCFG,
			  smmu->common.options & ARM_SMMU_OPT_OVR_INSTCFG_DATA ?
			  STRTAB_STE_1_INSTCFG_DATA : STRTAB_STE_1_INSTCFG_INCOMING);
}

static int smmu_domain_config_s2(struct hyp_arm_smmu_v3_device_pv *smmu,
				 struct io_pgtable_cfg *cfg,
				 struct arm_smmu_ste *ste, u32 vmid)
{
	u64 ts, sl, ic, oc, sh, tg, ps;

	ps = cfg->arm_lpae_s2_cfg.vtcr.ps;
	tg = cfg->arm_lpae_s2_cfg.vtcr.tg;
	sh = cfg->arm_lpae_s2_cfg.vtcr.sh;
	oc = cfg->arm_lpae_s2_cfg.vtcr.orgn;
	ic = cfg->arm_lpae_s2_cfg.vtcr.irgn;
	sl = cfg->arm_lpae_s2_cfg.vtcr.sl;
	ts = cfg->arm_lpae_s2_cfg.vtcr.tsz;

	ste->data[0] = cpu_to_le64(STRTAB_STE_0_V |
		FIELD_PREP(STRTAB_STE_0_CFG, STRTAB_STE_0_CFG_S2_TRANS));
	ste->data[1] = cpu_to_le64(smmu_ste_instcfg(smmu));
	/* SHCFG is RES0 without ATTR_TYPES_OVR. */
	if (smmu->common.features & ARM_SMMU_FEAT_ATTR_TYPES_OVR)
		ste->data[1] |= cpu_to_le64(FIELD_PREP(STRTAB_STE_1_SHCFG,
						       STRTAB_STE_1_SHCFG_INCOMING));
	ste->data[2] = cpu_to_le64(FIELD_PREP(STRTAB_STE_2_VTCR,
			FIELD_PREP(STRTAB_STE_2_VTCR_S2PS, ps) |
			FIELD_PREP(STRTAB_STE_2_VTCR_S2TG, tg) |
			FIELD_PREP(STRTAB_STE_2_VTCR_S2SH0, sh) |
			FIELD_PREP(STRTAB_STE_2_VTCR_S2OR0, oc) |
			FIELD_PREP(STRTAB_STE_2_VTCR_S2IR0, ic) |
			FIELD_PREP(STRTAB_STE_2_VTCR_S2SL0, sl) |
			FIELD_PREP(STRTAB_STE_2_VTCR_S2T0SZ, ts)) |
		 FIELD_PREP(STRTAB_STE_2_S2VMID, vmid) |
		 STRTAB_STE_2_S2AA64 | STRTAB_STE_2_S2R);
	ste->data[3] = cpu_to_le64(cfg->arm_lpae_s2_cfg.vttbr & STRTAB_STE_3_S2TTB_MASK);

	return 0;
}

static __le64 *smmu_domain_config_s1_ste(struct hyp_arm_smmu_v3_device_pv *smmu,
					 u32 pasid_bits, struct arm_smmu_ste *ste)
{
	__le64 *cd_table;

	cd_table = smmu_alloc_cd(&smmu->common, pasid_bits);
	if (!cd_table)
		return NULL;

	ste->data[1] = cpu_to_le64(FIELD_PREP(STRTAB_STE_1_S1DSS, STRTAB_STE_1_S1DSS_SSID0) |
		FIELD_PREP(STRTAB_STE_1_S1CIR, STRTAB_STE_1_S1C_CACHE_WBRA) |
		FIELD_PREP(STRTAB_STE_1_S1COR, STRTAB_STE_1_S1C_CACHE_WBRA) |
		FIELD_PREP(STRTAB_STE_1_S1CSH, ARM_SMMU_SH_ISH) |
		smmu_ste_instcfg(smmu));
	ste->data[0] = cpu_to_le64(((u64)cd_table & STRTAB_STE_0_S1CTXPTR_MASK) |
		FIELD_PREP(STRTAB_STE_0_CFG, STRTAB_STE_0_CFG_S1_TRANS) |
		FIELD_PREP(STRTAB_STE_0_S1CDMAX, pasid_bits) |
		FIELD_PREP(STRTAB_STE_0_S1FMT, STRTAB_STE_0_S1FMT_LINEAR) |
		STRTAB_STE_0_V);

	return cd_table;
}

/*
 * This function handles configuration for pasid and non-pasid domains
 * with the following assumptions:
 * - pasid 0 always attached first, this should be the typical flow
 *   for the kernel where attach_dev is always called before set_dev_pasid.
 *   In that case only pasid 0 is allowed to allocate memory for the CD,
 *   and other pasids would expect to find the table.
 * - pasid 0 is detached last, also guaranteed from the kernel.
 */
static int smmu_domain_config_s1(struct hyp_arm_smmu_v3_device_pv *smmu,
				 struct kvm_hyp_iommu_domain *domain,
				 u32 sid, u32 pasid, u32 pasid_bits,
				 struct arm_smmu_ste *ste)
{
	struct arm_smmu_ste *dst;
	u64 val;
	__le64 *cd_entry, *cd_table;
	struct io_pgtable_cfg *cfg;
	struct hyp_arm_smmu_v3_domain *smmu_domain = domain->priv;

	cfg = &smmu_domain->pgtable->cfg;
	dst = smmu_get_ste_ptr(&smmu->common, sid);
	val = le64_to_cpu(dst->data[0]);

	if (FIELD_GET(STRTAB_STE_0_CFG, val) == STRTAB_STE_0_CFG_S2_TRANS)
		return -EBUSY;

	if (pasid == 0) {
		/* Must be first attach after a detach. */
		if (val)
			return -EBUSY;

		cd_table = smmu_domain_config_s1_ste(smmu, pasid_bits, ste);
		if (!cd_table)
			return -ENOMEM;
	} else {
		u32 nr_entries;

		cd_table = (__le64 *)(FIELD_GET(STRTAB_STE_0_S1CTXPTR_MASK, val) << 6);
		if (!cd_table)
			return -EINVAL;
		nr_entries = 1 << FIELD_GET(STRTAB_STE_0_S1CDMAX, val);
		if (pasid >= nr_entries)
			return -E2BIG;
	}

	/* Write CD. */
	cd_entry = smmu_get_cd_ptr(hyp_phys_to_virt((phys_addr_t)cd_table), pasid);

	/* CD already used by another device. */
	if (cd_entry[0])
		return -EBUSY;

	cd_entry[1] = cpu_to_le64(cfg->arm_lpae_s1_cfg.ttbr & CTXDESC_CD_1_TTB0_MASK);
	cd_entry[2] = 0;
	cd_entry[3] = cpu_to_le64(cfg->arm_lpae_s1_cfg.mair);

	/* STE is live. */
	if (pasid)
		WARN_ON(smmu_sync_cd(smmu, cd_entry, sid, pasid));
	val =  FIELD_PREP(CTXDESC_CD_0_TCR_T0SZ, cfg->arm_lpae_s1_cfg.tcr.tsz) |
	       FIELD_PREP(CTXDESC_CD_0_TCR_TG0, cfg->arm_lpae_s1_cfg.tcr.tg) |
	       FIELD_PREP(CTXDESC_CD_0_TCR_IRGN0, cfg->arm_lpae_s1_cfg.tcr.irgn) |
	       FIELD_PREP(CTXDESC_CD_0_TCR_ORGN0, cfg->arm_lpae_s1_cfg.tcr.orgn) |
	       FIELD_PREP(CTXDESC_CD_0_TCR_SH0, cfg->arm_lpae_s1_cfg.tcr.sh) |
	       FIELD_PREP(CTXDESC_CD_0_TCR_IPS, cfg->arm_lpae_s1_cfg.tcr.ips) |
	       CTXDESC_CD_0_TCR_EPD1 | CTXDESC_CD_0_AA64 |
	       CTXDESC_CD_0_R | CTXDESC_CD_0_A |
	       CTXDESC_CD_0_ASET |
	       FIELD_PREP(CTXDESC_CD_0_ASID, domain->domain_id) |
	       CTXDESC_CD_0_V;
	WRITE_ONCE(cd_entry[0], cpu_to_le64(val));
	/* STE is live, otherwise the CD only has to reach memory before it is. */
	if (pasid)
		WARN_ON(smmu_sync_cd(smmu, cd_entry, sid, pasid));
	else
		smmu_flush_cd(smmu, cd_entry);
	return 0;
}

static int smmu_detach_dev(pkvm_handle_t iommu, struct kvm_hyp_iommu_domain *domain,
			   u32 sid, u32 pasid)
{
	struct arm_smmu_ste *dst;
	int i, ret = 0;
	struct hyp_arm_smmu_v3_device_pv *smmu = smmu_id_to_ptr(iommu);
	struct hyp_arm_smmu_v3_domain *smmu_domain = domain->priv;
	u32 pasid_bits = 0;
	__le64 *cd_table = NULL, *cd;
	u32 domain_id, ste_cfg;

	if (!smmu)
		return -ENODEV;

	kvm_smmu_lock(&smmu->common);
	dst = smmu_get_ste_ptr(&smmu->common, sid);
	if (!dst) {
		ret = -ENODEV;
		goto out_unlock;
	}

	ste_cfg = FIELD_GET(STRTAB_STE_0_CFG, le64_to_cpu(dst->data[0]));
	/*
	 * For stage-1:
	 * - The kernel has to detach pasid = 0 the last.
	 * - This will free the CD.
	 */
	if (smmu_domain->type == KVM_ARM_SMMU_DOMAIN_S1) {
		if (ste_cfg != STRTAB_STE_0_CFG_S1_TRANS) {
			ret = -EACCES;
			goto out_unlock;
		}
		pasid_bits = FIELD_GET(STRTAB_STE_0_S1CDMAX, le64_to_cpu(dst->data[0]));
		if (pasid >= (1 << pasid_bits)) {
			ret = -E2BIG;
			goto out_unlock;
		}
		cd_table = (__le64 *)(le64_to_cpu(dst->data[0]) & STRTAB_STE_0_S1CTXPTR_MASK);
		if (WARN_ON(!cd_table)) {
			ret = -ENODEV;
			goto out_unlock;
		}

		cd_table = hyp_phys_to_virt((phys_addr_t)cd_table);
		if (pasid == 0) {
			int j;

			/* Ensure other pasids are detached. */
			for (j = 1 ; j < (1 << pasid_bits) ; ++j) {
				cd = smmu_get_cd_ptr(cd_table, j);
				if (le64_to_cpu(cd[0]) & CTXDESC_CD_0_V) {
					ret = -EINVAL;
					goto out_unlock;
				}
			}

			cd = smmu_get_cd_ptr(cd_table, 0);
			domain_id = FIELD_GET(CTXDESC_CD_0_ASID, le64_to_cpu(cd[0]));
			if (domain->domain_id != domain_id) {
				ret = -EACCES;
				goto out_unlock;
			}
		} else {
			cd = smmu_get_cd_ptr(cd_table, pasid);
			if (!(le64_to_cpu(cd[0]) & CTXDESC_CD_0_V)) {
				/* The device is not actually attached! */
				ret = -ENOENT;
				goto out_unlock;
			}
			domain_id = FIELD_GET(CTXDESC_CD_0_ASID, le64_to_cpu(cd[0]));
			if (domain->domain_id != domain_id) {
				ret = -EACCES;
				goto out_unlock;
			}
			WRITE_ONCE(cd[0], 0);
			WARN_ON(smmu_sync_cd(smmu, cd, sid, pasid));
			cd[1] = 0;
			cd[2] = 0;
			cd[3] = 0;
			WARN_ON(smmu_sync_cd(smmu, cd, sid, pasid));
			goto out_unlock;
		}
	} else {
		domain_id = FIELD_GET(STRTAB_STE_2_S2VMID, le64_to_cpu(dst->data[2]));
		if (ste_cfg != STRTAB_STE_0_CFG_S2_TRANS ||
		    domain->domain_id != domain_id) {
			ret = -EACCES;
			goto out_unlock;
		}
	}
	/* For stage-2 and pasid = 0 */
	WRITE_ONCE(dst->data[0], 0);
	WARN_ON(smmu_sync_ste(smmu, dst->data, sid));

	for (i = 1; i < STRTAB_STE_DWORDS; i++)
		dst->data[i] = 0;

	WARN_ON(smmu_sync_ste(smmu, dst->data, sid));

	/* Free CD table as it was cleared. */
	if (cd_table)
		smmu_free_cd(cd_table);
out_unlock:
	kvm_smmu_unlock(&smmu->common);
	return ret;
}

static int smmu_attach_dev(pkvm_handle_t iommu, struct kvm_hyp_iommu_domain *domain,
			   u32 sid, u32 pasid, u32 pasid_bits, unsigned long flags)
{
	int i;
	int ret;
	struct arm_smmu_ste *dst;
	struct arm_smmu_ste ste = {};
	struct hyp_arm_smmu_v3_device_pv *smmu = smmu_id_to_ptr(iommu);
	struct hyp_arm_smmu_v3_domain *smmu_domain = domain->priv;

	if (!smmu)
		return -ENODEV;
	if (smmu_domain->smmu != smmu)
		return -EBUSY;

	kvm_smmu_lock(&smmu->common);
	dst = smmu_get_alloc_ste_ptr(&smmu->common, sid);
	if (!dst) {
		ret = -ENOMEM;
		goto out_unlock;
	}

	if (smmu_domain->type == KVM_ARM_SMMU_DOMAIN_S1) {
		/*
		 * Allocate and config CD, and update CD if possible.
		 */
		pasid_bits = min(pasid_bits, smmu->ssid_bits);
		ret = smmu_domain_config_s1(smmu, domain, sid, pasid,
					    pasid_bits, &ste);
	} else {
		/* Device already attached or pasid for s2. */
		if (dst->data[0] || pasid) {
			ret = -EBUSY;
			goto out_unlock;
		}
		ret = smmu_domain_config_s2(smmu, &smmu_domain->pgtable->cfg, &ste,
					    domain->domain_id);
	}
	/* We don't update STEs for pasid domains. */
	if (ret || pasid)
		goto out_unlock;

	/*
	 * The SMMU may cache a disabled STE.
	 * Initialize all fields, sync, then enable it.
	 */
	for (i = 1; i < STRTAB_STE_DWORDS; i++)
		dst->data[i] = ste.data[i];

	ret = smmu_sync_ste(smmu, dst->data, sid);
	if (ret) {
		if (smmu_domain->type == KVM_ARM_SMMU_DOMAIN_S1) {
			phys_addr_t cd_phys = le64_to_cpu(ste.data[0]) &
					      STRTAB_STE_0_S1CTXPTR_MASK;

			smmu_free_cd(hyp_phys_to_virt(cd_phys));
		}
		goto out_unlock;
	}

	WRITE_ONCE(dst->data[0], ste.data[0]);
	ret = smmu_sync_ste(smmu, dst->data, sid);
	WARN_ON(ret);

out_unlock:
	kvm_smmu_unlock(&smmu->common);
	return ret;
}

static int smmu_set_identity(pkvm_handle_t iommu, u32 sid, bool on, unsigned long flags)
{
	struct hyp_arm_smmu_v3_device_pv *smmu = smmu_id_to_ptr(iommu);
	struct arm_smmu_ste *dst;
	struct arm_smmu_ste ste = {};
	struct arm_smmu_cmd cmd = arm_smmu_make_cmd_tlbi(CMDQ_OP_TLBI_S12_VMALL, 0, 0);
	int ret, i;

	if (!smmu)
		return -ENODEV;

	kvm_smmu_lock(&smmu->common);
	dst = smmu_get_alloc_ste_ptr(&smmu->common, sid);
	if (!dst) {
		ret = -ENOMEM;
		goto out_unlock;
	}

	if (on) {
		if (dst->data[0]) {
			ret = -EBUSY;
			goto out_unlock;
		}

		ret = smmu_domain_config_s2(smmu, &idmap_pgtable->cfg, &ste, 0);
		if (ret)
			goto out_unlock;

		for (i = 1; i < STRTAB_STE_DWORDS; i++)
			dst->data[i] = ste.data[i];

		ret = smmu_sync_ste(smmu, dst->data, sid);
		if (ret)
			goto out_unlock;

		WRITE_ONCE(dst->data[0], ste.data[0]);
		/* Max number of SIDs is 32 bits, so no overflow. */
		smmu->idmap_ref++;
	} else {
		if (le64_to_cpu(dst->data[0]) != (STRTAB_STE_0_V |
			FIELD_PREP(STRTAB_STE_0_CFG, STRTAB_STE_0_CFG_S2_TRANS))) {
			ret = -EINVAL;
			goto out_unlock;
		}
		if (FIELD_GET(STRTAB_STE_2_S2VMID, le64_to_cpu(dst->data[2]))) {
			ret = -EINVAL;
			goto out_unlock;
		}

		dst->data[0] = 0;
		ret = smmu_sync_ste(smmu, dst->data, sid);
		if (ret)
			goto out_unlock;
		for (i = 1; i < STRTAB_STE_DWORDS; i++)
			WRITE_ONCE(dst->data[i], 0);
		smmu->idmap_ref--;
	}

	/* The STE changed, report success to keep the host in sync. */
	WARN_ON(smmu_sync_ste(smmu, dst->data, sid));
	/* If last SMMU make sure TLBs are empty. */
	if (!smmu->idmap_ref)
		WARN_ON(smmu_send_cmd(smmu, &cmd));

out_unlock:
	kvm_smmu_unlock(&smmu->common);
	return ret;
}

static int smmu_dev_block_dma(pkvm_handle_t iommu, u32 sid, bool is_host2guest)
{
	struct hyp_arm_smmu_v3_device_pv *smmu = smmu_id_to_ptr(iommu);
	struct arm_smmu_ste *dst;
	int ret = 0;

	if (!smmu)
		return -ENODEV;

	kvm_smmu_lock(&smmu->common);
	dst = smmu_get_ste_ptr(&smmu->common, sid);
	/* If no STE allocated, device is blocked. */
	if (!dst)
		goto out_unlock;

	/*
	 * VFIO will attach the device to a blocking domain, this will make the
	 * kernel driver detach the device which should be have zeroed STE.
	 * So, if this is not the current state of the device, something
	 * went wrong.
	 * For guests, we need to do more as guests might not exit cleanly
	 * and the device might be translating, so we have to actually block
	 * the device and clean the STE/CD.
	 */
	if (dst->data[0]) {
		if (is_host2guest) {
			ret = -EINVAL;
		} else {
			int i = 0;
			__le64 *cd_table = NULL;
			u32 cfg = FIELD_GET(STRTAB_STE_0_CFG, le64_to_cpu(dst->data[0]));

			if (cfg == STRTAB_STE_0_CFG_S1_TRANS)
				cd_table = hyp_phys_to_virt(le64_to_cpu(dst->data[0]) & STRTAB_STE_0_S1CTXPTR_MASK);

			WRITE_ONCE(dst->data[0], 0);
			WARN_ON(smmu_sync_ste(smmu, dst->data, sid));
			for (i = 1; i < STRTAB_STE_DWORDS; i++)
				WRITE_ONCE(dst->data[i], 0);
			WARN_ON(smmu_sync_ste(smmu, dst->data, sid));
			if (cd_table)
				smmu_free_cd(cd_table);
		}
	}

out_unlock:
	kvm_smmu_unlock(&smmu->common);
	return ret;
}

static int smmu_map_pages(struct kvm_hyp_iommu_domain *domain, unsigned long iova,
			  phys_addr_t paddr, size_t pgsize,
			  size_t pgcount, int prot, size_t *total_mapped)
{
	size_t mapped;
	size_t granule;
	int ret = 0;
	struct hyp_arm_smmu_v3_domain *smmu_domain = domain->priv;
	struct io_pgtable *pgtable = smmu_domain->pgtable;

	if (!pgtable)
		return -EINVAL;

	granule = 1UL << __ffs(smmu_domain->pgtable->cfg.pgsize_bitmap);
	if (!IS_ALIGNED(iova | paddr | pgsize, granule))
		return -EINVAL;

	/*
	 * Take the DMA references for one page table of entries at a time.
	 * The host retries the rest of a map that stopped for a page-table
	 * page, and the references of that rest are not taken twice.
	 */
	while (pgcount) {
		size_t count = min(pgcount, granule / sizeof(u64));
		size_t size = count * pgsize, done = 0;

		ret = pkvm_iommu_use_dma(paddr, size);
		if (ret)
			break;

		hyp_spin_lock(&smmu_domain->pgt_lock);
		while (done < size) {
			mapped = 0;
			ret = pgtable->ops.map_pages(&pgtable->ops, iova + done,
						     paddr + done, pgsize,
						     (size - done) / pgsize,
						     prot, 0, &mapped);
			done += mapped;
			if (ret)
				break;
		}
		hyp_spin_unlock(&smmu_domain->pgt_lock);

		if (done != size)
			WARN_ON(pkvm_iommu_unuse_dma(paddr + done, size - done));

		pgcount -= done / pgsize;
		*total_mapped += done;
		iova += done;
		paddr += done;
		if (ret)
			break;
	}

	return ret;
}

static size_t smmu_unmap_pages(struct kvm_hyp_iommu_domain *domain, unsigned long iova,
			       size_t pgsize, size_t pgcount, struct iommu_iotlb_gather *gather)
{
	size_t granule, unmapped, total_unmapped = 0;
	size_t size = pgsize * pgcount;
	struct hyp_arm_smmu_v3_domain *smmu_domain = domain->priv;
	struct io_pgtable *pgtable = smmu_domain->pgtable;

	if (!pgtable)
		return 0;

	granule = 1UL << __ffs(smmu_domain->pgtable->cfg.pgsize_bitmap);
	if (!IS_ALIGNED(iova | pgsize, granule))
		return 0;

	hyp_spin_lock(&smmu_domain->pgt_lock);
	while (total_unmapped < size) {
		unmapped = pgtable->ops.unmap_pages(&pgtable->ops, iova, pgsize,
						    pgcount, gather);
		if (!unmapped)
			break;
		iova += unmapped;
		total_unmapped += unmapped;
		pgcount -= unmapped / pgsize;
	}
	hyp_spin_unlock(&smmu_domain->pgt_lock);
	return total_unmapped;
}

static phys_addr_t smmu_iova_to_phys(struct kvm_hyp_iommu_domain *domain,
				     unsigned long iova)
{
	phys_addr_t paddr;
	struct hyp_arm_smmu_v3_domain *smmu_domain = domain->priv;
	struct io_pgtable *pgtable = smmu_domain->pgtable;

	if (!pgtable)
		return 0;

	hyp_spin_lock(&smmu_domain->pgt_lock);
	paddr = pgtable->ops.iova_to_phys(&pgtable->ops, iova);
	hyp_spin_unlock(&smmu_domain->pgt_lock);

	return paddr;
}

static void smmu_free_domain(struct kvm_hyp_iommu_domain *domain)
{
	struct hyp_arm_smmu_v3_domain *smmu_domain = domain->priv;

	if (smmu_domain->pgtable)
		pkvm_free_io_pgtable_ops(&smmu_domain->pgtable->ops);

	smmu_flush_deferred_unuse(smmu_this_cpu_ptr(kvm_smmu_deferred_unuse));
	hyp_free(smmu_domain);
}

/*
 * alloc_domain will only allocate the page table and add the IOMMU to domain
 * tracking.
 * However, it doesn't interact with the STE, that is left for attach_dev.
 */
static int smmu_alloc_domain(pkvm_handle_t iommu,
			     struct kvm_hyp_iommu_domain *domain,
			     unsigned int type)
{
	struct hyp_arm_smmu_v3_domain *smmu_domain;
	struct hyp_arm_smmu_v3_device_pv *smmu = smmu_id_to_ptr(iommu);
	u32 id_bits;
	int ret;

	/* domain 0 can't be used for s2 as it collides with the identity VMID. */
	if ((domain->domain_id == 0) && (type == KVM_ARM_SMMU_DOMAIN_S2))
		return -EPERM;

	if (!smmu)
		return -ENODEV;

	if (type >= KVM_ARM_SMMU_DOMAIN_MAX)
		return -EINVAL;

	/* The ID is used as ASID for stage-1 and as VMID for stage-2. */
	id_bits = type == KVM_ARM_SMMU_DOMAIN_S1 ? smmu->asid_bits : smmu->vmid_bits;
	if (domain->domain_id >= BIT(id_bits))
		return -EINVAL;

	smmu_domain = hyp_alloc(sizeof(*smmu_domain));
	if (!smmu_domain) {
		pkvm_iommu_request_hyp_alloc();
		return -ENOMEM;
	}

	smmu_domain->domain = domain;
	smmu_domain->type = type;
	smmu_domain->smmu = smmu;
	hyp_spin_lock_init(&smmu_domain->pgt_lock);
	domain->priv = (void *)smmu_domain;

	/* No lock needed, alloc_domain is locked from core code. */
	ret = smmu_domain_finalise(smmu, domain);
	if (ret)
		goto out_free_domain;
	return 0;

out_free_domain:
	hyp_free(smmu_domain);
	return ret;
}

static bool smmu_dabt_device(struct hyp_arm_smmu_v3_device_pv *smmu,
			     struct user_pt_regs *regs,
			     u64 esr, u32 off)
{
	bool is_write = esr & ESR_ELx_WNR;
	unsigned int len = BIT((esr & ESR_ELx_SAS) >> ESR_ELx_SAS_SHIFT);
	int rd = (esr & ESR_ELx_SRT_MASK) >> ESR_ELx_SRT_SHIFT;
	const u32 no_access  = 0;
	const u32 read_write = (u32)(-1);
	const u32 read_only = is_write ? no_access : read_write;
	u32 mask = no_access;
	bool is_xzr = (rd == 31);
	u64 val = is_xzr ? 0 : regs->regs[rd];

	/*
	 * Only handle MMIO access with u32 size and alignment.
	 * We don't need to change 64-bit registers for now.
	 */
	if ((len != sizeof(u32)) || (off & (sizeof(u32) - 1)))
		return false;

	switch (off) {
	case ARM_SMMU_EVTQ_PROD + SZ_64K:
		mask = read_write;
		break;
	case ARM_SMMU_EVTQ_CONS + SZ_64K:
		mask = read_write;
		break;
	case ARM_SMMU_GERROR:
		mask = read_only;
		break;
	case ARM_SMMU_GERRORN:
		mask = read_write;
		break;
	}

	if (!mask)
		return false;

	if (is_write) {
		writel_relaxed(val & mask, smmu->common.base + off);
		return true;
	}

	val = readl_relaxed(smmu->common.base + off);
	if (!is_xzr)
		regs->regs[rd] = val;
	return true;
}

static bool smmu_dabt_handler(struct user_pt_regs *regs, u64 esr, u64 addr)
{
	struct hyp_arm_smmu_v3_device_pv *smmu;

	for_each_smmu(smmu) {
		if (addr < smmu->common.mmio_addr ||
		    addr >= smmu->common.mmio_addr + smmu->common.mmio_size)
			continue;
		return smmu_dabt_device(smmu, regs, esr, addr - smmu->common.mmio_addr);
	}
	return false;
}

/* The host allocates the table, sized from its config. */
static void smmu_strtab_range(struct hyp_arm_smmu_v3_device *smmu,
			      u64 *base, size_t *size)
{
	struct arm_smmu_strtab_cfg *cfg = &smmu->strtab_cfg;

	if (smmu->features & ARM_SMMU_FEAT_2_LVL_STRTAB) {
		*base = cfg->l2.l1_dma;
		*size = PAGE_ALIGN(cfg->l2.num_l1_ents * sizeof(struct arm_smmu_strtab_l1));
	} else {
		*base = cfg->linear.ste_dma;
		*size = PAGE_ALIGN(cfg->linear.num_ents * sizeof(struct arm_smmu_ste));
	}
}

static int smmu_init_strtab(struct hyp_arm_smmu_v3_device *smmu)
{
	struct arm_smmu_strtab_cfg *cfg = &smmu->strtab_cfg;
	enum kvm_pgtable_prot prot = PAGE_HYP;
	size_t strtab_size;
	u64 strtab_base;
	int ret;

	if (!(smmu->features & ARM_SMMU_FEAT_COHERENCY))
		prot |= KVM_PGTABLE_PROT_NORMAL_NC;

	smmu_strtab_range(smmu, &strtab_base, &strtab_size);
	ret = ___pkvm_host_donate_hyp_prot(hyp_phys_to_pfn(strtab_base),
					   strtab_size >> PAGE_SHIFT, false, prot);
	if (ret)
		return ret;

	if (smmu->features & ARM_SMMU_FEAT_2_LVL_STRTAB) {
		cfg->l2.l1tab = hyp_phys_to_virt(strtab_base);
	} else {
		cfg->linear.table = hyp_phys_to_virt(strtab_base);
		/* The host filled it with abort STEs, a free STE is zero here. */
		memset(cfg->linear.table, 0, strtab_size);
	}

	return 0;
}

#define evtq_size(evtq)	((1UL << ((evtq)->llq.max_n_shift)) * EVTQ_ENT_DWORDS * 8)

/*
 * The host owns and reads the event queue, the SMMU writes it: share and pin
 * it so the host cannot hand it to a guest, @base marks it shared.
 */
static int smmu_init_evtq(struct hyp_arm_smmu_v3_device_pv *smmu)
{
	struct arm_smmu_queue *evtq = &smmu->evtq;
	size_t nr_pages = PAGE_ALIGN(evtq_size(evtq)) >> PAGE_SHIFT;
	void *base = hyp_phys_to_virt(evtq->base_dma);
	int ret;

	ret = __pkvm_host_share_hyp(hyp_phys_to_pfn(evtq->base_dma), nr_pages);
	if (ret)
		return ret;

	ret = hyp_pin_shared_mem(base, base + nr_pages * PAGE_SIZE);
	if (ret) {
		WARN_ON(__pkvm_host_unshare_hyp(hyp_phys_to_pfn(evtq->base_dma), nr_pages));
		return ret;
	}

	evtq->base = base;
	return 0;
}

static void smmu_deinit_evtq(struct hyp_arm_smmu_v3_device_pv *smmu)
{
	struct arm_smmu_queue *evtq = &smmu->evtq;
	size_t nr_pages = PAGE_ALIGN(evtq_size(evtq)) >> PAGE_SHIFT;
	void *base = evtq->base;

	if (!base)
		return;

	hyp_unpin_shared_mem(base, base + nr_pages * PAGE_SIZE);
	WARN_ON(__pkvm_host_unshare_hyp(hyp_phys_to_pfn(evtq->base_dma), nr_pages));
	evtq->base = NULL;
}

static int smmu_init_registers(struct hyp_arm_smmu_v3_device *smmu)
{
	u64 val, old;
	int ret;

	if (!(readl_relaxed(smmu->base + ARM_SMMU_GBPA) & GBPA_ABORT))
		return -EINVAL;

	/* Initialize all RW registers that will be read by the SMMU */
	ret = smmu_write_cr0(smmu, 0);
	if (ret)
		return ret;

	val = FIELD_PREP(CR1_TABLE_SH, ARM_SMMU_SH_ISH) |
	      FIELD_PREP(CR1_TABLE_OC, CR1_CACHE_WB) |
	      FIELD_PREP(CR1_TABLE_IC, CR1_CACHE_WB) |
	      FIELD_PREP(CR1_QUEUE_SH, ARM_SMMU_SH_ISH) |
	      FIELD_PREP(CR1_QUEUE_OC, CR1_CACHE_WB) |
	      FIELD_PREP(CR1_QUEUE_IC, CR1_CACHE_WB);
	writel_relaxed(val, smmu->base + ARM_SMMU_CR1);
	writel_relaxed(CR2_PTM | CR2_RECINVSID, smmu->base + ARM_SMMU_CR2);

	val = readl_relaxed(smmu->base + ARM_SMMU_GERROR);
	old = readl_relaxed(smmu->base + ARM_SMMU_GERRORN);
	/* Service Failure Mode is fatal */
	if ((val ^ old) & GERROR_SFM_ERR)
		return -EIO;
	/* Clear pending errors */
	writel_relaxed(val, smmu->base + ARM_SMMU_GERRORN);

	return 0;
}

static int smmu_init_cmdq(struct hyp_arm_smmu_v3_device *smmu)
{
	size_t size = cmdq_size(&smmu->cmdq);
	enum kvm_pgtable_prot prot = PAGE_HYP;
	int ret;

	if (!(smmu->features & ARM_SMMU_FEAT_COHERENCY))
		prot |= KVM_PGTABLE_PROT_NORMAL_NC;

	ret = ___pkvm_host_donate_hyp_prot(smmu->cmdq.base_dma >> PAGE_SHIFT,
					   PAGE_ALIGN(size) >> PAGE_SHIFT, false, prot);
	if (ret)
		return ret;

	smmu->cmdq.base = hyp_phys_to_virt(smmu->cmdq.base_dma);
	smmu->cmdq.prod_reg = smmu->base + ARM_SMMU_CMDQ_PROD;
	smmu->cmdq.cons_reg = smmu->base + ARM_SMMU_CMDQ_CONS;
	writel_relaxed(0, smmu->cmdq.prod_reg);
	writel_relaxed(0, smmu->cmdq.cons_reg);

	return 0;
}

static void smmu_deinit_device(struct hyp_arm_smmu_v3_device_pv *smmu)
{
	struct arm_smmu_queue *cmdq = &smmu->common.cmdq;

	/* Stop the SMMU before its memory goes back to the host. */
	smmu_write_cr0(&smmu->common, 0);
	WARN_ON(__pkvm_hyp_donate_host_mmio(hyp_phys_to_pfn(smmu->common.mmio_addr),
					    smmu->common.mmio_size >> PAGE_SHIFT,
					    (unsigned long)smmu->common.base));
	if (cmdq->base) {
		WARN_ON(__pkvm_hyp_donate_host(cmdq->base_dma >> PAGE_SHIFT,
					       PAGE_ALIGN(cmdq_size(cmdq)) >> PAGE_SHIFT));
		cmdq->base = NULL;
	}
	smmu_deinit_evtq(smmu);
	if (smmu->common.strtab_cfg.linear.table ||
	    smmu->common.strtab_cfg.l2.l1tab) {
		size_t strtab_size;
		u64 strtab_base;

		smmu_strtab_range(&smmu->common, &strtab_base, &strtab_size);
		WARN_ON(__pkvm_hyp_donate_host(hyp_phys_to_pfn(strtab_base),
					       strtab_size >> PAGE_SHIFT));
		smmu->common.strtab_cfg.linear.table = NULL;
		smmu->common.strtab_cfg.l2.l1tab = NULL;
	}
	smmu->common.base = NULL;
}

static int smmu_reset_device(struct hyp_arm_smmu_v3_device_pv *smmu)
{
	int ret;
	struct arm_smmu_cmd cfgi_cmd = arm_smmu_make_cmd_cfgi_all();
	struct arm_smmu_cmd tlbi_cmd = arm_smmu_make_cmd_op(CMDQ_OP_TLBI_NSNH_ALL);

	/* Invalidate all cached configs and TLBs */
	ret = smmu_write_cr0(&smmu->common, CR0_CMDQEN);
	if (ret)
		return ret;

	ret = smmu_add_cmd(&smmu->common, &cfgi_cmd);
	if (ret)
		goto err_disable_cmdq;

	ret = smmu_add_cmd(&smmu->common, &tlbi_cmd);
	if (ret)
		goto err_disable_cmdq;

	ret = smmu_sync_cmd(&smmu->common);
	if (ret)
		goto err_disable_cmdq;

	/* Enable translation */
	return smmu_write_cr0(&smmu->common, CR0_SMMUEN | CR0_CMDQEN | CR0_ATSCHK | CR0_EVTQEN);

err_disable_cmdq:
	smmu_write_cr0(&smmu->common, 0);
	return ret;
}

static int smmu_power_on(struct kvm_power_domain *pd)
{
	int ret;
	struct hyp_arm_smmu_v3_device_pv *smmu = container_of(pd,
							      struct hyp_arm_smmu_v3_device_pv,
							      power_domain);

	kvm_smmu_lock(&smmu->common);
	smmu->power_is_off = false;
	ret = smmu_reset_device(smmu);
	if (ret)
		smmu->power_is_off = true;
	kvm_smmu_unlock(&smmu->common);
	return ret;
}

static int smmu_power_off(struct kvm_power_domain *pd)
{
	int ret;
	struct hyp_arm_smmu_v3_device_pv *smmu = container_of(pd,
							      struct hyp_arm_smmu_v3_device_pv,
							      power_domain);

	kvm_smmu_lock(&smmu->common);
	smmu->power_is_off = true;
	/*
	 * Disable translation, GBPA is validated at probe to be set, so all translation
	 * would be aborted when SMMU is disabled.
	 */
	ret = smmu_write_cr0(&smmu->common, 0);
	if (ret)
		smmu->power_is_off = false;
	kvm_smmu_unlock(&smmu->common);
	return ret;
}

static const struct kvm_power_domain_ops smmu_power_ops = {
	.power_on       = smmu_power_on,
	.power_off      = smmu_power_off,
};

static int smmu_init_device(struct hyp_arm_smmu_v3_device_pv *smmu)
{
	unsigned long haddr;
	int ret;

	if (!PAGE_ALIGNED(smmu->common.mmio_addr | smmu->common.mmio_size))
		return -EINVAL;

	/*
	 * Clear the host addresses: smmu_deinit_device() takes a non-NULL
	 * pointer to mean the hypervisor owns the memory.
	 */
	smmu->common.cmdq.base = NULL;
	smmu->common.strtab_cfg.linear.table = NULL;
	smmu->common.strtab_cfg.l2.l1tab = NULL;
	smmu->evtq.base = NULL;

	kvm_smmu_lock_init(&smmu->common);

	ret = __pkvm_host_donate_hyp_mmio(hyp_phys_to_pfn(smmu->common.mmio_addr),
					  smmu->common.mmio_size >> PAGE_SHIFT, &haddr);
	if (ret)
		return ret;

	smmu->common.base = (void __iomem *)haddr;
	ret = smmu_init_registers(&smmu->common);
	if (ret)
		goto out_deinit;

	ret = smmu_init_cmdq(&smmu->common);
	if (ret)
		goto out_deinit;

	ret = smmu_init_evtq(smmu);
	if (ret)
		goto out_deinit;

	ret = smmu_init_strtab(&smmu->common);
	if (ret)
		goto out_deinit;

	ret = smmu_reset_device(smmu);
	if (ret)
		goto out_deinit;

	/* Last, power domains cannot be unregistered. */
	ret = pkvm_init_power_domain(&smmu->power_domain, &smmu_power_ops);
	if (ret)
		goto out_deinit;

	return 0;

out_deinit:
	smmu_deinit_device(smmu);
	return ret;
}

static size_t smmu_pgsize_idmap(size_t size, u64 paddr, size_t pgsize_bitmap)
{
	size_t pgsizes;

	/* Remove page sizes that are larger than the current size */
	pgsizes = pgsize_bitmap & GENMASK_ULL(__fls(size), 0);

	/* Remove page sizes that the address is not aligned to. */
	if (likely(paddr))
		pgsizes &= GENMASK_ULL(__ffs(paddr), 0);

	WARN_ON(!pgsizes);

	/* Return the larget page size that fits. */
	return BIT(__fls(pgsizes));
}

static void smmu_idmap_iotlb_sync(struct iommu_iotlb_gather *gather);

static int smmu_host_stage2_idmap(phys_addr_t start, phys_addr_t end, int prot)
{
	size_t size;
	size_t pgsize, pgcount;
	size_t mapped, unmapped;
	int ret;
	struct io_pgtable *pgtable = idmap_pgtable;
	struct iommu_iotlb_gather gather;

	end = min(end, BIT(pgtable->cfg.oas));
	if (start >= end)
		return 0;

	size = end - start;

	if (prot) {
		if (!(prot & IOMMU_MMIO))
			prot |= IOMMU_CACHE;

		while (size) {
			mapped = 0;
			pgsize = smmu_pgsize_idmap(size, start, pgtable->cfg.pgsize_bitmap);
			pgcount = size / pgsize;
			ret = pgtable->ops.map_pages(&pgtable->ops, start, start,
						     pgsize, pgcount, prot, 0, &mapped);
			size -= mapped;
			start += mapped;
			/*
			 * A VM dying with pages in a shared state leaves them
			 * mapped, skip those.
			 */
			if (ret == -EEXIST) {
				size -= pgsize;
				start += pgsize;
				continue;
			}
			/*
			 * Failing to map isn't compromising security. Make sure we don't crash for
			 * that.
			 */
			if (ret || !mapped)
				return 0;
		}
	} else {
		iommu_iotlb_gather_init(&gather);
		while (size) {
			pgsize = smmu_pgsize_idmap(size, start, pgtable->cfg.pgsize_bitmap);
			pgcount = size / pgsize;
			unmapped = pgtable->ops.unmap_pages(&pgtable->ops, start,
							    pgsize, pgcount, &gather);
			if (!unmapped)
				break;

			size -= unmapped;
			start += unmapped;
		}
		smmu_idmap_iotlb_sync(&gather);

		/* Some memory were not unmapped. */
		if (WARN_ON(size))
			return -EINVAL;
	}

	return 0;
}

static void smmu_tlb_inv_range_idmap(unsigned long iova, size_t size, size_t granule,
				     bool leaf)
{
	struct hyp_arm_smmu_v3_device_pv *smmu;

	for_each_smmu(smmu) {
		struct arm_smmu_cmd cmd = arm_smmu_make_cmd_op(CMDQ_OP_TLBI_S2_IPA);
		int ret;

		kvm_smmu_lock(&smmu->common);
		if (!smmu->idmap_ref || smmu->power_is_off) {
			kvm_smmu_unlock(&smmu->common);
			continue;
		}
		ret = smmu_tlb_inv_range_cmds(&smmu->common,
					      idmap_pgtable->cfg.pgsize_bitmap,
					      &cmd, iova, size, granule, leaf);
		if (ret == -E2BIG) {
			cmd = arm_smmu_make_cmd_tlbi(CMDQ_OP_TLBI_S12_VMALL, 0, 0);
			ret = smmu_send_cmd(smmu, &cmd);
		}
		WARN_ON(ret);
		kvm_smmu_unlock(&smmu->common);
	}
}

static void smmu_idmap_tlb_flush_walk(unsigned long iova, size_t size,
				      size_t granule, void *cookie)
{
	smmu_tlb_inv_range_idmap(iova, size, granule, false);
}

static void smmu_idmap_iotlb_sync(struct iommu_iotlb_gather *gather)
{
	if (gather->start < gather->end)
		smmu_tlb_inv_range_idmap(gather->start, gather->end - gather->start + 1,
					 gather->pgsize, true);
	iommu_iotlb_gather_init(gather);
}

/* As iommu_iotlb_gather_add_page(): a disjoint page or another size syncs first */
static void smmu_idmap_tlb_add_page(struct iommu_iotlb_gather *gather,
				    unsigned long iova, size_t granule,
				    void *cookie)
{
	if (!gather) {
		smmu_tlb_inv_range_idmap(iova, granule, granule, true);
		return;
	}

	if ((gather->pgsize && gather->pgsize != granule) ||
	    iommu_iotlb_gather_is_disjoint(gather, iova, granule))
		smmu_idmap_iotlb_sync(gather);

	gather->pgsize = granule;
	iommu_iotlb_gather_add_range(gather, iova, granule);
}

static const struct iommu_flush_ops smmu_idmap_tlb_ops = {
	.tlb_flush_walk = smmu_idmap_tlb_flush_walk,
	.tlb_add_page	= smmu_idmap_tlb_add_page,
};

static int smmu_init_idmap(void)
{
	/* Default values overridden based on SMMUs common features. */
	struct io_pgtable_cfg cfg = (struct io_pgtable_cfg) {
		.tlb = &smmu_idmap_tlb_ops,
		.pgsize_bitmap = -1,
		.ias = 48,
		.oas = 48,
		.coherent_walk = true,
		.quirks = IO_PGTABLE_QUIRK_NO_WARN | IO_PGTABLE_QUIRK_IDMAP,
	};
	struct hyp_arm_smmu_v3_device_pv *smmu;
	struct io_pgtable_ops *ops;

	for_each_smmu(smmu) {
		cfg.ias = min(cfg.ias, smmu->common.oas);
		cfg.oas = min(cfg.oas, smmu->common.oas);
		cfg.pgsize_bitmap &= smmu->common.pgsize_bitmap;
		cfg.coherent_walk &= !!(smmu->common.features & ARM_SMMU_FEAT_COHERENCY);
	}

	/* At least PAGE_SIZE must be supported by all SMMUs*/
	if ((cfg.pgsize_bitmap & PAGE_SIZE) == 0)
		return -EINVAL;

	ops = pkvm_alloc_io_pgtable_ops(ARM_64_LPAE_S2, &cfg, NULL);
	if (!ops)
		return -ENOMEM;
	idmap_pgtable = io_pgtable_ops_to_pgtable(ops);
	return 0;
}

static int smmu_init(pkvm_handle_t drv_id)
{
	size_t smmu_arr_size = PAGE_ALIGN(sizeof(*kvm_hyp_arm_smmu_v3_pv_smmus) *
					  kvm_hyp_arm_smmu_v3_pv_count);
	struct hyp_arm_smmu_v3_device_pv *smmu;
	u64 pfn, nr_pages;
	int ret;

	if (!PAGE_ALIGNED(kvm_hyp_arm_smmu_v3_pv_smmus))
		return -EINVAL;

	ret = smmu_init_clock();
	if (ret)
		return ret;

	kvm_hyp_arm_smmu_v3_pv_smmus = kern_hyp_va(kvm_hyp_arm_smmu_v3_pv_smmus);
	pfn = hyp_virt_to_pfn(kvm_hyp_arm_smmu_v3_pv_smmus);
	nr_pages = smmu_arr_size >> PAGE_SHIFT;

	ret = __pkvm_host_donate_hyp(pfn, nr_pages);
	if (ret)
		return ret;

	for_each_smmu(smmu) {
		ret = smmu_init_device(smmu);
		if (ret)
			goto out_reclaim_smmu;
	}

	ret = smmu_init_idmap();
	if (ret)
		goto out_reclaim_smmu;

	pkvm_iommu_register_pviommu_drv(drv_id);
	return 0;

out_reclaim_smmu:
	while (smmu != kvm_hyp_arm_smmu_v3_pv_smmus)
		smmu_deinit_device(--smmu);
	WARN_ON(__pkvm_hyp_donate_host(pfn, nr_pages));
	return ret;
}

static int smmu_id_to_token(pkvm_handle_t smmu_id, u64 *out_token)
{
	struct hyp_arm_smmu_v3_device_pv *smmu = smmu_id_to_ptr(smmu_id);

	if (!smmu)
		return -EINVAL;

	*out_token = smmu->common.mmio_addr;
	return 0;
}

#ifdef MODULE
int smmu_init_hyp_module(const struct pkvm_module_ops *ops)
{
	if (!ops)
		return -EINVAL;

	mod_ops = ops;
	return 0;
}
#endif

/* Shared with the kernel driver in EL1 */
struct pkvm_iommu_ops smmu_pv_ops = {
	.init				= smmu_init,
	.host_stage2_idmap		= smmu_host_stage2_idmap,
	.alloc_domain			= smmu_alloc_domain,
	.free_domain			= smmu_free_domain,
	.iotlb_sync			= smmu_iotlb_sync,
	.attach_dev			= smmu_attach_dev,
	.detach_dev			= smmu_detach_dev,
	.map_pages			= smmu_map_pages,
	.unmap_pages			= smmu_unmap_pages,
	.iova_to_phys			= smmu_iova_to_phys,
	.dabt_handler			= smmu_dabt_handler,
	.set_identity			= smmu_set_identity,
	.dev_block_dma			= smmu_dev_block_dma,
	.get_iommu_token_by_id		= smmu_id_to_token,
};
