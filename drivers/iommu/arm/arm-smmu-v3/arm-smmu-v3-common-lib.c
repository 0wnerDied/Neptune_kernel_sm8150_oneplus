// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2015 ARM Limited
 * Arm SMMUv3 driver functions shared with hypervisor.
 */

#include <asm/cpufeature.h>
#include <kunit/visibility.h>

#include "arm-smmu-v3.h"
#include "arm-smmu-v3-common-lib.h"

void arm_smmu_device_iidr_probe(ARM_SMMU_OBJ *smmu)
{
	u32 reg;
	unsigned int implementer, productid, variant, revision;

	reg = readl_relaxed(smmu->base + ARM_SMMU_IIDR);
	implementer = FIELD_GET(IIDR_IMPLEMENTER, reg);
	productid = FIELD_GET(IIDR_PRODUCTID, reg);
	variant = FIELD_GET(IIDR_VARIANT, reg);
	revision = FIELD_GET(IIDR_REVISION, reg);

	switch (implementer) {
	case IIDR_IMPLEMENTER_ARM:
		switch (productid) {
		case IIDR_PRODUCTID_ARM_MMU_600:
			/* Arm erratum 1076982 */
			if (variant == 0 && revision <= 2)
				smmu->features &= ~ARM_SMMU_FEAT_SEV;
			/* Arm erratum 1209401 */
			if (variant < 2)
				smmu->features &= ~ARM_SMMU_FEAT_NESTING;
			break;
		case IIDR_PRODUCTID_ARM_MMU_700:
			/* Many errata... */
			smmu->features &= ~ARM_SMMU_FEAT_BTM;
			if (variant < 1 || revision < 1) {
				/* Arm erratum 2812531 */
				smmu->options |= ARM_SMMU_OPT_CMDQ_FORCE_SYNC;
				/* Arm errata 2268618, 2812531 */
				smmu->features &= ~ARM_SMMU_FEAT_NESTING;
			}
			/* Arm errata 3777127 */
			smmu->options |= ARM_SMMU_OPT_FULL_CONT_RANGE_INV;
			break;
		case IIDR_PRODUCTID_ARM_MMU_L1:
			/* Arm errata 3878312 */
			smmu->features &= ~ARM_SMMU_FEAT_BTM;
			break;
		case IIDR_PRODUCTID_ARM_MMU_S3:
			/* Arm errata 3995052 */
			smmu->features &= ~ARM_SMMU_FEAT_BTM;
			/* Arm errata 3673557 */
			if (variant < 1 || (variant == 1 && revision < 1))
				smmu->options |=
					ARM_SMMU_OPT_FULL_CONT_RANGE_INV;
			break;
		}
		break;
	}
}

int arm_smmu_device_idr0_probe(ARM_SMMU_OBJ *smmu, bool disable_msipolling,
			       u32 *idr0)
{
	bool coherent = smmu->features & ARM_SMMU_FEAT_COHERENCY;
	u32 reg = readl_relaxed(smmu->base + ARM_SMMU_IDR0);

	/* 2-level structures */
	if (FIELD_GET(IDR0_ST_LVL, reg) == IDR0_ST_LVL_2LVL)
		smmu->features |= ARM_SMMU_FEAT_2_LVL_STRTAB;

	if (reg & IDR0_CD2L)
		smmu->features |= ARM_SMMU_FEAT_2_LVL_CDTAB;

	/*
	 * Translation table endianness.
	 * We currently require the same endianness as the CPU, but this
	 * could be changed later by adding a new IO_PGTABLE_QUIRK.
	 */
	switch (FIELD_GET(IDR0_TTENDIAN, reg)) {
	case IDR0_TTENDIAN_MIXED:
		smmu->features |= ARM_SMMU_FEAT_TT_LE | ARM_SMMU_FEAT_TT_BE;
		break;
#ifdef __BIG_ENDIAN
	case IDR0_TTENDIAN_BE:
		smmu->features |= ARM_SMMU_FEAT_TT_BE;
		break;
#else
	case IDR0_TTENDIAN_LE:
		smmu->features |= ARM_SMMU_FEAT_TT_LE;
		break;
#endif
	default:
		arm_smmu_err(smmu, "unknown/unsupported TT endianness!\n");
		return -ENXIO;
	}

	/* Boolean feature flags */
	if (IS_ENABLED(CONFIG_PCI_PRI) && reg & IDR0_PRI)
		smmu->features |= ARM_SMMU_FEAT_PRI;

	if (IS_ENABLED(CONFIG_PCI_ATS) && reg & IDR0_ATS)
		smmu->features |= ARM_SMMU_FEAT_ATS;

	if (reg & IDR0_SEV)
		smmu->features |= ARM_SMMU_FEAT_SEV;

	if (reg & IDR0_MSI) {
		smmu->features |= ARM_SMMU_FEAT_MSI;
		if (coherent && !disable_msipolling)
			smmu->options |= ARM_SMMU_OPT_MSIPOLL;
	}

	if (reg & IDR0_HYP) {
		smmu->features |= ARM_SMMU_FEAT_HYP;
		if (cpus_have_final_cap(ARM64_HAS_VIRT_HOST_EXTN))
			smmu->features |= ARM_SMMU_FEAT_E2H;
	}

	switch (FIELD_GET(IDR0_STALL_MODEL, reg)) {
	case IDR0_STALL_MODEL_FORCE:
		smmu->features |= ARM_SMMU_FEAT_STALL_FORCE;
		fallthrough;
	case IDR0_STALL_MODEL_STALL:
		smmu->features |= ARM_SMMU_FEAT_STALLS;
	}

	if (reg & IDR0_S1P)
		smmu->features |= ARM_SMMU_FEAT_TRANS_S1;

	if (reg & IDR0_S2P)
		smmu->features |= ARM_SMMU_FEAT_TRANS_S2;

	if (!(reg & (IDR0_S1P | IDR0_S2P))) {
		arm_smmu_err(smmu, "no translation support!\n");
		return -ENXIO;
	}

	/* We only support the AArch64 table format at present */
	if (!(FIELD_GET(IDR0_TTF, reg) & IDR0_TTF_AARCH64)) {
		arm_smmu_err(smmu, "AArch64 table format not supported!\n");
		return -ENXIO;
	}

	if ((smmu->features & ARM_SMMU_FEAT_TRANS_S1) &&
	    (smmu->features & ARM_SMMU_FEAT_TRANS_S2))
		smmu->features |= ARM_SMMU_FEAT_NESTING;

	*idr0 = reg;
	return 0;
}

int arm_smmu_device_idr1_probe(ARM_SMMU_OBJ *smmu, u32 *idr1)
{
	u32 reg = readl_relaxed(smmu->base + ARM_SMMU_IDR1);

	if (reg & (IDR1_TABLES_PRESET | IDR1_QUEUES_PRESET | IDR1_REL)) {
		arm_smmu_err(smmu, "embedded implementation not supported\n");
		return -ENXIO;
	}

	if (reg & IDR1_ATTR_TYPES_OVR)
		smmu->features |= ARM_SMMU_FEAT_ATTR_TYPES_OVR;

	smmu->sid_bits = FIELD_GET(IDR1_SIDSIZE, reg);

	/*
	 * If the SMMU supports fewer bits than would fill a single L2 stream
	 * table, use a linear table instead.
	 */
	if (smmu->sid_bits <= STRTAB_SPLIT)
		smmu->features &= ~ARM_SMMU_FEAT_2_LVL_STRTAB;

	*idr1 = reg;
	return 0;
}

void arm_smmu_device_idr3_probe(ARM_SMMU_OBJ *smmu)
{
	u32 reg = readl_relaxed(smmu->base + ARM_SMMU_IDR3);

	if (FIELD_GET(IDR3_RIL, reg))
		smmu->features |= ARM_SMMU_FEAT_RANGE_INV;
	if (FIELD_GET(IDR3_FWB, reg))
		smmu->features |= ARM_SMMU_FEAT_S2FWB;
	if (FIELD_GET(IDR3_BBM, reg) == 2)
		smmu->features |= ARM_SMMU_FEAT_BBML2;
}

u32 arm_smmu_device_idr5_probe(ARM_SMMU_OBJ *smmu)
{
	u32 reg = readl_relaxed(smmu->base + ARM_SMMU_IDR5);

	if (reg & IDR5_DS)
		smmu->features |= ARM_SMMU_FEAT_DS;

	/* Page sizes */
	if (reg & IDR5_GRAN64K)
		smmu->pgsize_bitmap |= SZ_64K | SZ_512M;
	if (reg & IDR5_GRAN16K)
		smmu->pgsize_bitmap |= SZ_16K | SZ_32M;
	if (reg & IDR5_GRAN4K)
		smmu->pgsize_bitmap |= SZ_4K | SZ_2M | SZ_1G;

	/* Input address size */
	if (FIELD_GET(IDR5_VAX, reg) == IDR5_VAX_52_BIT)
		smmu->features |= ARM_SMMU_FEAT_VAX;

	/* Output address size */
	switch (FIELD_GET(IDR5_OAS, reg)) {
	case IDR5_OAS_32_BIT:
		smmu->oas = 32;
		break;
	case IDR5_OAS_36_BIT:
		smmu->oas = 36;
		break;
	case IDR5_OAS_40_BIT:
		smmu->oas = 40;
		break;
	case IDR5_OAS_42_BIT:
		smmu->oas = 42;
		break;
	case IDR5_OAS_44_BIT:
		smmu->oas = 44;
		break;
	case IDR5_OAS_52_BIT:
		smmu->oas = 52;
		smmu->pgsize_bitmap |= 1ULL << 42; /* 4TB */
		break;
	default:
		arm_smmu_info(smmu,
			      "unknown output address size. Truncating to 48-bit\n");
		fallthrough;
	case IDR5_OAS_48_BIT:
		smmu->oas = 48;
	}

	return reg;
}

/*
 * Based on the value of ent report which bits of the STE the HW will access. It
 * would be nice if this was complete according to the spec, but minimally it
 * has to capture the bits this driver uses.
 */
void arm_smmu_get_ste_used(const __le64 *ent, __le64 *used_bits)
{
	unsigned int cfg = FIELD_GET(STRTAB_STE_0_CFG, le64_to_cpu(ent[0]));

	used_bits[0] = cpu_to_le64(STRTAB_STE_0_V);
	if (!(ent[0] & cpu_to_le64(STRTAB_STE_0_V)))
		return;

	used_bits[0] |= cpu_to_le64(STRTAB_STE_0_CFG);

	/* S1 translates */
	if (cfg & BIT(0)) {
		used_bits[0] |= cpu_to_le64(STRTAB_STE_0_S1FMT |
					    STRTAB_STE_0_S1CTXPTR_MASK |
					    STRTAB_STE_0_S1CDMAX);
		used_bits[1] |=
			cpu_to_le64(STRTAB_STE_1_S1DSS | STRTAB_STE_1_S1CIR |
				    STRTAB_STE_1_S1COR | STRTAB_STE_1_S1CSH |
				    STRTAB_STE_1_S1STALLD | STRTAB_STE_1_STRW |
				    STRTAB_STE_1_EATS | STRTAB_STE_1_MEV |
				    STRTAB_STE_1_INSTCFG);
		used_bits[2] |= cpu_to_le64(STRTAB_STE_2_S2VMID);

		/*
		 * See 13.5 Summary of attribute/permission configuration fields
		 * for the SHCFG behavior.
		 */
		if (FIELD_GET(STRTAB_STE_1_S1DSS, le64_to_cpu(ent[1])) ==
		    STRTAB_STE_1_S1DSS_BYPASS)
			used_bits[1] |= cpu_to_le64(STRTAB_STE_1_SHCFG);
	}

	/* S2 translates */
	if (cfg & BIT(1)) {
		used_bits[1] |=
			cpu_to_le64(STRTAB_STE_1_S2FWB | STRTAB_STE_1_EATS |
				    STRTAB_STE_1_SHCFG | STRTAB_STE_1_MEV |
				    STRTAB_STE_1_INSTCFG);
		used_bits[2] |=
			cpu_to_le64(STRTAB_STE_2_S2VMID | STRTAB_STE_2_VTCR |
				    STRTAB_STE_2_S2AA64 | STRTAB_STE_2_S2ENDI |
				    STRTAB_STE_2_S2PTW | STRTAB_STE_2_S2S |
				    STRTAB_STE_2_S2R);
		used_bits[3] |= cpu_to_le64(STRTAB_STE_3_S2TTB_MASK);
	}

	if (cfg == STRTAB_STE_0_CFG_BYPASS)
		used_bits[1] |= cpu_to_le64(STRTAB_STE_1_SHCFG);
}
EXPORT_SYMBOL_IF_KUNIT(arm_smmu_get_ste_used);

void arm_smmu_get_ste_update_safe(const __le64 *cur, const __le64 *target,
				  __le64 *safe_bits)
{
	const u64 eats_s1chk =
		FIELD_PREP(STRTAB_STE_1_EATS, STRTAB_STE_1_EATS_S1CHK);
	const u64 eats_trans =
		FIELD_PREP(STRTAB_STE_1_EATS, STRTAB_STE_1_EATS_TRANS);

	/*
	 * When an STE changes EATS_TRANS, the sequencing code in the attach
	 * logic already will have the PCI cap for ATS disabled. Thus at this
	 * moment we can expect that the device will not generate ATS queries
	 * and so we don't care about the sequencing of EATS. The purpose of
	 * EATS_TRANS is to protect the system from hostile untrusted devices
	 * that issue ATS when the PCI config space is disabled. However, if
	 * EATS_TRANS is being changed, then we must have already trusted the
	 * device as the EATS_TRANS security block is being disabled.
	 *
	 *  Note: now the EATS_TRANS update is moved to the first entry_set().
	 *  Changing S2S and EATS might transiently result in S2S=1 and EATS=1
	 *  which is a bad STE (see "5.2 Stream Table Entry"). In such a case,
	 *  we can't do a hitless update. Also, it should not be added to the
	 *  safe bits with STRTAB_STE_1_EATS_S1CHK, because EATS=0b11 would be
	 *  effectively an errant 0b00 configuration.
	 */
	if (!((cur[1] | target[1]) & cpu_to_le64(eats_s1chk)) &&
	    !((cur[2] | target[2]) & cpu_to_le64(STRTAB_STE_2_S2S)))
		safe_bits[1] |= cpu_to_le64(eats_trans);

	/*
	 * MEV does not meaningfully impact the operation of the HW, it only
	 * changes how many fault events are generated, thus we can relax it
	 * when computing the ordering. The spec notes the device can act like
	 * MEV=1 anyhow:
	 *
	 *  Note: Software must expect, and be able to deal with, coalesced
	 *  fault records even when MEV == 0.
	 */
	safe_bits[1] |= cpu_to_le64(STRTAB_STE_1_MEV);
}
EXPORT_SYMBOL_IF_KUNIT(arm_smmu_get_ste_update_safe);

/*
 * Figure out if we can do a hitless update of entry to become target. Returns a
 * bit mask where 1 indicates that qword needs to be set disruptively.
 * unused_update is an intermediate value of entry that has unused bits set to
 * their new values.
 */
static u8 arm_smmu_entry_qword_diff(struct arm_smmu_entry_writer *writer,
				    const __le64 *entry, const __le64 *target,
				    __le64 *unused_update)
{
	__le64 target_used[NUM_ENTRY_QWORDS] = {};
	__le64 cur_used[NUM_ENTRY_QWORDS] = {};
	__le64 safe[NUM_ENTRY_QWORDS] = {};
	u8 used_qword_diff = 0;
	unsigned int i;

	writer->ops->get_used(entry, cur_used);
	writer->ops->get_used(target, target_used);
	if (writer->ops->get_update_safe)
		writer->ops->get_update_safe(entry, target, safe);

	for (i = 0; i != NUM_ENTRY_QWORDS; i++) {
		/*
		 * Safe is only used for bits that are used by both entries,
		 * otherwise it is sequenced according to the unused entry.
		 */
		safe[i] &= target_used[i] & cur_used[i];

		/*
		 * Check that masks are up to date, the make functions are not
		 * allowed to set a bit to 1 if the used function doesn't say it
		 * is used.
		 */
		WARN_ON_ONCE(target[i] & ~target_used[i]);

		/* Bits can change because they are not currently being used */
		cur_used[i] &= ~safe[i];
		unused_update[i] = (entry[i] & cur_used[i]) |
				   (target[i] & ~cur_used[i]);
		/*
		 * Each bit indicates that a used bit in a qword needs to be
		 * changed after unused_update is applied.
		 */
		if ((unused_update[i] & target_used[i]) != target[i])
			used_qword_diff |= 1 << i;
	}
	return used_qword_diff;
}

static void entry_set(struct arm_smmu_entry_writer *writer, __le64 *entry,
		      const __le64 *target, unsigned int start,
		      unsigned int len)
{
	bool changed = false;
	unsigned int i;

	for (i = start; len != 0; len--, i++) {
		if (entry[i] != target[i]) {
			WRITE_ONCE(entry[i], target[i]);
			changed = true;
		}
	}

	if (changed)
		writer->ops->sync(writer);
}

/*
 * Update the STE/CD to the target configuration. The transition from the
 * current entry to the target entry takes place over multiple steps that
 * attempts to make the transition hitless if possible. This function takes care
 * not to create a situation where the HW can perceive a corrupted entry. HW is
 * only required to have a 64 bit atomicity with stores from the CPU, while
 * entries are many 64 bit values big.
 *
 * The difference between the current value and the target value is analyzed to
 * determine which of three updates are required - disruptive, hitless or no
 * change.
 *
 * In the most general disruptive case we can make any update in three steps:
 *  - Disrupting the entry (V=0)
 *  - Fill now unused qwords, execpt qword 0 which contains V
 *  - Make qword 0 have the final value and valid (V=1) with a single 64
 *    bit store
 *
 * However this disrupts the HW while it is happening. There are several
 * interesting cases where a STE/CD can be updated without disturbing the HW
 * because only a small number of bits are changing (S1DSS, CONFIG, etc) or
 * because the used bits don't intersect. We can detect this by calculating how
 * many 64 bit values need update after adjusting the unused bits and skip the
 * V=0 process. This relies on the IGNORED behavior described in the
 * specification.
 */
void arm_smmu_write_entry(struct arm_smmu_entry_writer *writer, __le64 *entry,
			  const __le64 *target)
{
	__le64 unused_update[NUM_ENTRY_QWORDS];
	u8 used_qword_diff;

	/*
	 * Many of the entry structures have pointers to other structures that
	 * need to have their updates be visible before any writes of the entry
	 * happen.
	 */
	dma_wmb();

	used_qword_diff =
		arm_smmu_entry_qword_diff(writer, entry, target, unused_update);
	if (hweight8(used_qword_diff) == 1) {
		/*
		 * Only one qword needs its used bits to be changed. This is a
		 * hitless update, update all bits the current STE/CD is
		 * ignoring to their new values, then update a single "critical
		 * qword" to change the STE/CD and finally 0 out any bits that
		 * are now unused in the target configuration.
		 */
		unsigned int critical_qword_index = ffs(used_qword_diff) - 1;

		/*
		 * Skip writing unused bits in the critical qword since we'll be
		 * writing it in the next step anyways. This can save a sync
		 * when the only change is in that qword.
		 */
		unused_update[critical_qword_index] =
			entry[critical_qword_index];
		entry_set(writer, entry, unused_update, 0, NUM_ENTRY_QWORDS);
		entry_set(writer, entry, target, critical_qword_index, 1);
		entry_set(writer, entry, target, 0, NUM_ENTRY_QWORDS);
	} else if (used_qword_diff) {
		/*
		 * At least two qwords need their inuse bits to be changed. This
		 * requires a breaking update, zero the V bit, write all qwords
		 * but 0, then set qword 0
		 */
		unused_update[0] = 0;
		entry_set(writer, entry, unused_update, 0, 1);
		entry_set(writer, entry, target, 1, NUM_ENTRY_QWORDS - 1);
		entry_set(writer, entry, target, 0, 1);
	} else {
		/*
		 * No inuse bit changed, though safe bits may have changed.
		 */
		entry_set(writer, entry, target, 0, NUM_ENTRY_QWORDS);
	}
}
EXPORT_SYMBOL_IF_KUNIT(arm_smmu_write_entry);

/*
 * Check address alignment for TTL hint per SMMUv3 H.a Section 4.4.1. Address
 * bits below the alignment must be zero, otherwise UNPREDICTABLE.
 */
static bool arm_smmu_ttl_addr_aligned(u64 address, unsigned int tg,
				      unsigned int ttl)
{
	unsigned int pgsz_lg2 = arm_smmu_pt_level_to_lg2sz(tg, 3 - ttl);

	return !(address & GENMASK_U64(pgsz_lg2 - 1, 0));
}

struct arm_smmu_range_inv {
	u64 start_tg;
	/* Normal integer, not encoded. 0 means 0.*/
	u64 num;
	unsigned int scale;
};

static unsigned int arm_smmu_range_inv_calc_scale(u64 num_tg)
{
	return fls64((num_tg - 1) / (CMDQ_TLBI_RANGE_NUM_MAX + 1));
}

static u64 arm_smmu_range_inv_calc_num(u64 num_tg, unsigned int scale)
{
	return DIV_ROUND_UP_ULL(num_tg, 1ULL << scale);
}

/*
 * Initialize the smallest range invalidation covering num_tg and ending at
 * last_tg.
 */
static struct arm_smmu_range_inv arm_smmu_range_inv_init_end(u64 last_tg,
							     u64 num_tg)
{
	struct arm_smmu_range_inv range_inv = {};

	if (!num_tg)
		return range_inv;

	range_inv.scale = arm_smmu_range_inv_calc_scale(num_tg);
	range_inv.num = arm_smmu_range_inv_calc_num(num_tg, range_inv.scale);
	range_inv.start_tg = last_tg - ((range_inv.num << range_inv.scale) - 1);
	return range_inv;
}

static void
arm_smmu_tlbi_add_range_cmd(struct arm_smmu_tlbi *tlbi,
			    const struct arm_smmu_range_inv *range_inv, u8 ttl,
			    u8 tg_enc)
{
	struct arm_smmu_cmd *cmd = &tlbi->range.cmds[tlbi->range.num_cmds++];
	unsigned int tgsz_lg2 = tg_enc * 2 + 10;
	u64 iova = range_inv->start_tg << tgsz_lg2;
	unsigned int num = range_inv->num - 1;

	/* 16K granule TTL=1 is reserved (Section 4.4.1) */
	if (WARN_ON(tgsz_lg2 == 14 && ttl == 1))
		ttl = 0;

	/* Verify address alignment for the TTL hint */
	if (ttl && !arm_smmu_ttl_addr_aligned(iova, tgsz_lg2, ttl))
		ttl = 0;

	/*
	 * SMMUv3 H.a Section 4.4.1: TG!=0, NUM==0, SCALE==0, TTL==0 is Reserved
	 * and causes CERROR_ILL. Single tg uses NUM=0, SCALE=0 with a TTL hint
	 * to target only the exact leaf entry.
	 *
	 * For a single tg invalidation a 0 TTL can come from places like the
	 * SVA path that don't have enough information to get a TTL, or as a
	 * side of effect of the splitting.
	 *
	 * A single-TG invalidation cannot reach this point if it is part of a
	 * CONT group, so it is safe to transform it into a single invalidation.
	 * The ARM_SMMU_OPT_FULL_CONT_RANGE_INV errata does not apply.
	 */
	if (!num && !range_inv->scale && !ttl)
		tg_enc = 0;

	cmd->data[0] = FIELD_PREP(CMDQ_TLBI_0_NUM, num) |
		       FIELD_PREP(CMDQ_TLBI_0_SCALE, range_inv->scale);
	cmd->data[1] = FIELD_PREP(CMDQ_TLBI_1_LEAF, tlbi->leaf_only) |
		       FIELD_PREP(CMDQ_TLBI_1_TTL, ttl) |
		       FIELD_PREP(CMDQ_TLBI_1_TG, tg_enc) | iova;
}

/*
 * Generate up to two range TLBI command payloads covering [iova, iova+size).
 * Sets use_full_inv if the range is too large to represent.
 *
 * Normally the first range invalidation is the largest representable span which
 * does not exceed the requested range. If necessary, the second range
 * invalidation is the smallest representable range covering the remainder and
 * is anchored at the end. Any excess coverage from the second range
 * invalidation overlaps the first instead of exceeding the requested range.
 *
 * For SVA on an invs containing an SMMU with ARM_SMMU_OPT_FULL_CONT_RANGE_INV,
 * produce only a single range invalidation and overinvalidate so any potential CONT is
 * covered by one command.
 */
void arm_smmu_tlbi_calc_range(struct arm_smmu_tlbi *tlbi,
			      bool single_range_inv)
{
	u8 tgsz_lg2 = tlbi->tgsz_lg2;
	struct arm_smmu_range_inv first = { .start_tg = tlbi->iova >>
							tgsz_lg2 };
	u64 last_tg = (tlbi->iova + tlbi->size - 1) >> tgsz_lg2;
	u64 num_tg = last_tg - first.start_tg + 1;
	u8 tg_enc = (tgsz_lg2 - 10) / 2;
	struct arm_smmu_range_inv trail;
	u8 ttl = 0;

	/*
	 * Determine what level the granule is at. For non-leaf, both io-pgtable
	 * and SVA pass a nominal last-level granule because they don't know
	 * what level(s) actually apply, so leave TTL=0.
	 */
	if (tlbi->leaf_only)
		ttl = 4 - ((ilog2(tlbi->iopte_size) - 3) / (tgsz_lg2 - 3));

	/*
	 * The spec defines the invalidated range as:
	 *   Range = ((NUM+1) * 2^SCALE) * Translation_Granule_Size
	 * NUM is 5 bits, so (NUM+1) covers 1..32 granules. Find the smallest
	 * SCALE at which a single command could cover num_tg.
	 *
	 * Unlike other IOMMUs the spec has no alignment requirement on the
	 * address beyond alignment to tg (so long as TTL=0).
	 */
	first.scale = arm_smmu_range_inv_calc_scale(num_tg);
	if (first.scale > 31) {
		/* Range too large for a single command do full invalidation */
		tlbi->range.use_full_inv = true;
		return;
	}

	if (single_range_inv) {
		/*
		 * Produce a single invalidation by rounding up and disabling
		 * the trailer.
		 */
		first.num = arm_smmu_range_inv_calc_num(num_tg, first.scale);
		trail.num = 0;
	} else {
		/*
		 * Produce two invalidations by rounding down and adding a
		 * second trailing range invalidation anchored at the end.
		 */
		first.num = num_tg >> first.scale;
		trail = arm_smmu_range_inv_init_end(
			last_tg, num_tg - ((u64)first.num << first.scale));
	}
	arm_smmu_tlbi_add_range_cmd(tlbi, &first, ttl, tg_enc);

	if (trail.num)
		arm_smmu_tlbi_add_range_cmd(tlbi, &trail, ttl, tg_enc);
}
