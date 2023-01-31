// SPDX-License-Identifier: GPL-2.0
/*
 * Arm SMMUv3 code shared by the normal and the pKVM host drivers.
 */
#include <linux/crash_dump.h>
#include <linux/dma-mapping.h>
#include <linux/iopoll.h>
#include <linux/pci.h>
#include <linux/string_choices.h>

#include "arm-smmu-v3.h"
#include "arm-smmu-v3-common-lib.h"
#include "../../dma-iommu.h"

/**
 * arm_smmu_queue_max_n_shift() - pick the log2 depth of a queue
 * @hw_max_n_shift: log2 depth the hardware advertises in IDR1
 * @ent_sz_shift: log2 of the queue entry size in bytes
 * @limit_n_shift: log2 depth to cap the queue at
 *
 * A kdump capture kernel gets one page worth of entries whatever the limit.
 *
 * @limit_n_shift is floored at one page, because coherent DMA is page
 * granular: a shallower queue occupies the same memory as one that fills the
 * page, and arm_smmu_init_one_queue() stops shrinking at a page too.
 */
u32 arm_smmu_queue_max_n_shift(u32 hw_max_n_shift, u32 ent_sz_shift,
			       u32 limit_n_shift)
{
	u32 floor_n_shift = PAGE_SHIFT - ent_sz_shift;

	if (is_kdump_kernel())
		return min(hw_max_n_shift, floor_n_shift);

	limit_n_shift = max(limit_n_shift, floor_n_shift);
	return min(hw_max_n_shift, limit_n_shift);
}

static inline u32 arm_smmu_evtq_max_n_shift(u32 hw_max_n_shift)
{
	/* Capped to ensure natural alignment */
	return arm_smmu_queue_max_n_shift(hw_max_n_shift, EVTQ_ENT_SZ_SHIFT,
					  EVTQ_MAX_SZ_SHIFT);
}

static inline u32 arm_smmu_priq_max_n_shift(u32 hw_max_n_shift)
{
	/* Capped to ensure natural alignment */
	return arm_smmu_queue_max_n_shift(hw_max_n_shift, PRIQ_ENT_SZ_SHIFT,
					  PRIQ_MAX_SZ_SHIFT);
}

int arm_smmu_write_reg_sync(struct arm_smmu_device *smmu, u32 val,
			    unsigned int reg_off, unsigned int ack_off)
{
	u32 reg;

	writel_relaxed(val, smmu->base + reg_off);
	return readl_relaxed_poll_timeout_atomic(smmu->base + ack_off, reg,
						reg == val, 1,
						ARM_SMMU_POLL_TIMEOUT_US);
}

/* GBPA is "special" */
int arm_smmu_update_gbpa(struct arm_smmu_device *smmu, u32 set, u32 clr)
{
	int ret;
	u32 reg, __iomem *gbpa = smmu->base + ARM_SMMU_GBPA;

	ret = readl_relaxed_poll_timeout(gbpa, reg, !(reg & GBPA_UPDATE),
					 1, ARM_SMMU_POLL_TIMEOUT_US);
	if (ret)
		return ret;

	reg &= ~clr;
	reg |= set;
	writel_relaxed(reg | GBPA_UPDATE, gbpa);
	ret = readl_relaxed_poll_timeout(gbpa, reg, !(reg & GBPA_UPDATE),
					 1, ARM_SMMU_POLL_TIMEOUT_US);

	if (ret)
		dev_err(smmu->dev, "GBPA not responding to update\n");
	return ret;
}

int arm_smmu_device_disable(struct arm_smmu_device *smmu)
{
	int ret;

	ret = arm_smmu_write_reg_sync(smmu, 0, ARM_SMMU_CR0, ARM_SMMU_CR0ACK);
	if (ret)
		dev_err(smmu->dev, "failed to clear cr0\n");

	return ret;
}

static void arm_smmu_get_httu(struct arm_smmu_device *smmu, u32 reg)
{
	u32 fw_features = smmu->features & (ARM_SMMU_FEAT_HA | ARM_SMMU_FEAT_HD |
					    ARM_SMMU_FEAT_HAFT);
	u32 hw_features = 0;

	switch (FIELD_GET(IDR0_HTTU, reg)) {
	case IDR0_HTTU_ACCESS_DIRTY_HAFT:
		hw_features |= ARM_SMMU_FEAT_HAFT;
		fallthrough;
	case IDR0_HTTU_ACCESS_DIRTY:
		hw_features |= ARM_SMMU_FEAT_HD;
		fallthrough;
	case IDR0_HTTU_ACCESS:
		hw_features |= ARM_SMMU_FEAT_HA;
	}

	if (smmu->dev->of_node)
		smmu->features |= hw_features;
	else if (hw_features != fw_features)
		/* ACPI IORT sets the HTTU bits */
		dev_warn(smmu->dev,
			 "IDR0.HTTU features(0x%x) overridden by FW configuration (0x%x)\n",
			  hw_features, fw_features);
}

int arm_smmu_device_hw_probe(struct arm_smmu_device *smmu)
{
	u32 reg;
	bool coherent = smmu->features & ARM_SMMU_FEAT_COHERENCY;
	int ret;

	/* IDR0 */
	ret = arm_smmu_device_idr0_probe(smmu, false, &reg);
	if (ret)
		return ret;

	arm_smmu_get_httu(smmu, reg);

	/*
	 * The coherency feature as set by FW is used in preference to the ID
	 * register, but warn on mismatch.
	 */
	if (!!(reg & IDR0_COHACC) != coherent)
		dev_warn(smmu->dev, "IDR0.COHACC overridden by FW configuration (%s)\n",
			 str_true_false(coherent));

	/* ASID/VMID sizes */
	smmu->asid_bits = reg & IDR0_ASID16 ? 16 : 8;
	smmu->vmid_bits = reg & IDR0_VMID16 ? 16 : 8;

	/* IDR1 */
	ret = arm_smmu_device_idr1_probe(smmu, &reg);
	if (ret)
		return ret;

	if ((smmu->options & ARM_SMMU_OPT_OVR_INSTCFG_DATA) &&
	    !(reg & IDR1_ATTR_PERMS_OVR)) {
		dev_err(smmu->dev, "Inst/Data attribute override not supported\n");
		return -ENXIO;
	}

	/* Capped to ensure natural alignment, the driver applies its own cap */
	smmu->cmdq.q.llq.max_n_shift =
		arm_smmu_queue_max_n_shift(FIELD_GET(IDR1_CMDQS, reg),
					   CMDQ_ENT_SZ_SHIFT, CMDQ_MAX_SZ_SHIFT);
	if (smmu->cmdq.q.llq.max_n_shift <= ilog2(CMDQ_BATCH_ENTRIES)) {
		/*
		 * We don't support splitting up batches, so one batch of
		 * commands plus an extra sync needs to fit inside the command
		 * queue. There's also no way we can handle the weird alignment
		 * restrictions on the base pointer for a unit-length queue.
		 */
		dev_err(smmu->dev, "command queue size <= %d entries not supported\n",
			CMDQ_BATCH_ENTRIES);
		return -ENXIO;
	}

	smmu->evtq.q.llq.max_n_shift =
		arm_smmu_evtq_max_n_shift(FIELD_GET(IDR1_EVTQS, reg));
	smmu->priq.q.llq.max_n_shift =
		arm_smmu_priq_max_n_shift(FIELD_GET(IDR1_PRIQS, reg));

	/* SSID size */
	smmu->ssid_bits = FIELD_GET(IDR1_SSIDSIZE, reg);
	smmu->iommu.max_pasids = 1UL << smmu->ssid_bits;

	/* IDR3 */
	arm_smmu_device_idr3_probe(smmu);

	/* IDR5 */
	reg = arm_smmu_device_idr5_probe(smmu);

	/* Maximum number of outstanding stalls */
	smmu->evtq.max_stalls = FIELD_GET(IDR5_STALL_MAX, reg);

	/* Set the DMA mask for our table walker */
	if (dma_set_mask_and_coherent(smmu->dev, DMA_BIT_MASK(smmu->oas)))
		dev_warn(smmu->dev,
			 "failed to set DMA mask for table walker\n");

	arm_smmu_device_iidr_probe(smmu);

	dev_info(smmu->dev, "oas %lu-bit (features 0x%08x)\n",
		 smmu->oas, smmu->features);
	return 0;
}

struct iommu_group *arm_smmu_device_group(struct device *dev)
{
	struct iommu_group *group;

	/*
	 * We don't support devices sharing stream IDs other than PCI RID
	 * aliases, since the necessary ID-to-device lookup becomes rather
	 * impractical given a potential sparse 32-bit stream ID space.
	 */
	if (dev_is_pci(dev))
		group = pci_device_group(dev);
	else
		group = generic_device_group(dev);

	return group;
}

int arm_smmu_of_xlate(struct device *dev,
		      const struct of_phandle_args *args)
{
	return iommu_fwspec_add_ids(dev, args->args, 1);
}

void arm_smmu_get_resv_regions(struct device *dev,
			       struct list_head *head)
{
	struct iommu_resv_region *region;
	int prot = IOMMU_WRITE | IOMMU_NOEXEC | IOMMU_MMIO;

	region = iommu_alloc_resv_region(MSI_IOVA_BASE, MSI_IOVA_LENGTH,
					 prot, IOMMU_RESV_SW_MSI, GFP_KERNEL);
	if (!region)
		return;

	list_add_tail(&region->list, head);

	iommu_dma_get_resv_regions(dev, head);
}
