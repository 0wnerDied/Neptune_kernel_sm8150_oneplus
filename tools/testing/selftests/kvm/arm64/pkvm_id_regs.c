// SPDX-License-Identifier: GPL-2.0
/*
 * pkvm_id_regs - protected-VM ID register view and sysreg trap matrix: which
 * registers UNDEF, which are RAZ/WI, which must work, vCPU 0's MPIDR, and the
 * SVE and PtrAuth feature-grant deltas.
 *
 * Copyright (C) 2025 Google LLC
 * Author: Fuad Tabba <tabba@google.com>
 */

#include <linux/bitfield.h>
#include <linux/bits.h>

#include <gic_v3.h>
#include <kvm_util.h>
#include <processor.h>
#include <test_util.h>

#include "pkvm.h"

/* vCPU 0's MPIDR: Aff0=0, bit31=1, MT=0 (kvm_calculate_mpidr(), sys_regs.h). */
#define MPIDR_VCPU0	0x80000000UL

/*
 * Enable once EL2 exposes self-hosted debug to a protected guest, as "KVM: arm64:
 * Add support for self-hosted debug in protected guests" does. Until then debug is
 * hidden and its registers RAZ/WI.
 */
#define PVM_SELF_HOSTED_DEBUG	true

/* What self-hosted debug exposes: DebugVer and the breakpoint, watchpoint and CTX counts. */
#define PVM_ID_AA64DFR0_DEBUG	(ID_AA64DFR0_EL1_DebugVer_MASK | ID_AA64DFR0_EL1_BRPs_MASK | \
				 ID_AA64DFR0_EL1_WRPs_MASK | ID_AA64DFR0_EL1_CTX_CMPs_MASK)

/* Hidden ID_AA64DFR0_EL1 fields with a non-zero Not-Implemented encoding (nvhe/sys_regs.c). */
#define PVM_ID_AA64DFR0_NI	(					\
	SYS_FIELD_PREP_ENUM(ID_AA64DFR0_EL1, DoubleLock, NI) |		\
	SYS_FIELD_PREP_ENUM(ID_AA64DFR0_EL1, MTPMU, NI))

/* Breakpoint and watchpoint 0 controls with E clear: every byte, EL1, loads and stores. */
#define DBGBCR_VAL	((0xfUL << 5) | (1UL << 1))
#define DBGWCR_VAL	((0xffUL << 5) | (3UL << 3) | (1UL << 1))

/*
 * A reserved field encoding reads back UNKNOWN, so every field holds a defined
 * one, each different from its neighbours. POR's upper half is RES0 here.
 */
#define PIR_VAL		0xeca8765387653210UL
#define POR_VAL		0x76543210UL

extern unsigned char brk_insn;

static volatile bool undef_seen;
static volatile u64 brk_pc;

struct id_reg {
	const char *name;
	u64 val;
	u64 allowed;
};

#define ID_REG(reg, allowed)	{ #reg, read_sysreg_s(SYS_##reg), allowed }

static void undef_handler(struct ex_regs *regs)
{
	undef_seen = true;
	regs->pc += 4;
}

static void brk_handler(struct ex_regs *regs)
{
	brk_pc = regs->pc;
	regs->pc += 4;
}

/* Access @expr must trap the guest with an UNDEF (EC_UNKNOWN). */
#define ASSERT_UNDEF(expr) do {			\
	undef_seen = false;			\
	expr;					\
	GUEST_ASSERT(undef_seen);		\
} while (0)

/*
 * @reg reads back @pattern without trapping the guest. TCR2_EL1 is zero for a
 * protected VM, so PIE and POE are off and PIR/POR values are ignored.
 */
#define ASSERT_RW_WORKS(reg, pattern) do {			\
	u64 __saved = read_sysreg_s(reg);			\
	undef_seen = false;					\
	write_sysreg_s(pattern, reg);				\
	GUEST_ASSERT_EQ(read_sysreg_s(reg), pattern);		\
	write_sysreg_s(__saved, reg);				\
	GUEST_ASSERT(!undef_seen);				\
} while (0)

/* @reg reads and writes without trapping the guest. State is left unchanged. */
#define ASSERT_RW_UNTRAPPED(reg) do {				\
	u64 __v = read_sysreg_s(reg);				\
	undef_seen = false;					\
	write_sysreg_s(__v, reg);				\
	GUEST_ASSERT(!undef_seen);				\
} while (0)

static void assert_aarch32_id_raz(void)
{
	/* AArch32 is unsupported for protected guests: its ID block reads 0. */
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_ID_PFR0_EL1), 0);
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_ID_PFR1_EL1), 0);
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_ID_DFR0_EL1), 0);
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_ID_AFR0_EL1), 0);
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_ID_MMFR0_EL1), 0);
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_ID_MMFR1_EL1), 0);
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_ID_MMFR2_EL1), 0);
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_ID_MMFR3_EL1), 0);
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_ID_ISAR0_EL1), 0);
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_ID_ISAR1_EL1), 0);
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_ID_ISAR2_EL1), 0);
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_ID_ISAR3_EL1), 0);
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_ID_ISAR4_EL1), 0);
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_ID_ISAR5_EL1), 0);
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_ID_MMFR4_EL1), 0);
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_ID_ISAR6_EL1), 0);
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_MVFR0_EL1), 0);
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_MVFR1_EL1), 0);
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_MVFR2_EL1), 0);
	GUEST_ASSERT_EQ(read_sysreg_s(sys_reg(3, 0, 0, 3, 3)), 0);	/* unallocated */
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_ID_PFR2_EL1), 0);
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_ID_DFR1_EL1), 0);
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_ID_MMFR5_EL1), 0);
	GUEST_ASSERT_EQ(read_sysreg_s(sys_reg(3, 0, 0, 3, 7)), 0);	/* unallocated */
}

/* Only the fields pKVM may expose in each restricted ID register (nvhe/sys_regs.c). */
static void assert_id_regs_allowed(void)
{
	const struct id_reg regs[] = {
		ID_REG(ID_AA64PFR0_EL1,
		       ID_AA64PFR0_EL1_EL0_MASK | ID_AA64PFR0_EL1_EL1_MASK |
		       ID_AA64PFR0_EL1_EL2_MASK | ID_AA64PFR0_EL1_EL3_MASK |
		       ID_AA64PFR0_EL1_FP_MASK | ID_AA64PFR0_EL1_AdvSIMD_MASK |
		       ID_AA64PFR0_EL1_GIC_MASK | ID_AA64PFR0_EL1_SVE_MASK |
		       ID_AA64PFR0_EL1_RAS_MASK | ID_AA64PFR0_EL1_DIT_MASK |
		       ID_AA64PFR0_EL1_CSV2_MASK | ID_AA64PFR0_EL1_CSV3_MASK),
		ID_REG(ID_AA64PFR1_EL1,
		       ID_AA64PFR1_EL1_BT_MASK | ID_AA64PFR1_EL1_SSBS_MASK),
		ID_REG(ID_AA64PFR2_EL1, ID_AA64PFR2_EL1_FPMR_MASK),
		ID_REG(ID_AA64MMFR0_EL1,
		       ID_AA64MMFR0_EL1_PARANGE_MASK | ID_AA64MMFR0_EL1_ASIDBITS_MASK |
		       ID_AA64MMFR0_EL1_BIGEND_MASK | ID_AA64MMFR0_EL1_SNSMEM_MASK |
		       ID_AA64MMFR0_EL1_BIGENDEL0_MASK | ID_AA64MMFR0_EL1_TGRAN16_MASK |
		       ID_AA64MMFR0_EL1_EXS_MASK | ID_AA64MMFR0_EL1_ECV_MASK),
		ID_REG(ID_AA64MMFR1_EL1,
		       ID_AA64MMFR1_EL1_HAFDBS_MASK | ID_AA64MMFR1_EL1_VMIDBits_MASK |
		       ID_AA64MMFR1_EL1_HPDS_MASK | ID_AA64MMFR1_EL1_PAN_MASK |
		       ID_AA64MMFR1_EL1_SpecSEI_MASK | ID_AA64MMFR1_EL1_ETS_MASK |
		       ID_AA64MMFR1_EL1_CMOW_MASK | ID_AA64MMFR1_EL1_AFP_MASK |
		       ID_AA64MMFR1_EL1_TIDCP1_MASK | ID_AA64MMFR1_EL1_ECBHB_MASK),
		ID_REG(ID_AA64MMFR2_EL1,
		       ID_AA64MMFR2_EL1_CnP_MASK | ID_AA64MMFR2_EL1_UAO_MASK |
		       ID_AA64MMFR2_EL1_IESB_MASK | ID_AA64MMFR2_EL1_AT_MASK |
		       ID_AA64MMFR2_EL1_IDS_MASK | ID_AA64MMFR2_EL1_TTL_MASK |
		       ID_AA64MMFR2_EL1_BBM_MASK | ID_AA64MMFR2_EL1_E0PD_MASK |
		       ID_AA64MMFR2_EL1_VARange_MASK | ID_AA64MMFR2_EL1_ST_MASK),
		ID_REG(ID_AA64MMFR3_EL1,
		       ID_AA64MMFR3_EL1_TCRX_MASK | ID_AA64MMFR3_EL1_SCTLRX_MASK |
		       ID_AA64MMFR3_EL1_S1PIE_MASK | ID_AA64MMFR3_EL1_S1POE_MASK),
		ID_REG(ID_AA64ISAR1_EL1,
		       ID_AA64ISAR1_EL1_DPB_MASK | ID_AA64ISAR1_EL1_APA_MASK |
		       ID_AA64ISAR1_EL1_API_MASK | ID_AA64ISAR1_EL1_JSCVT_MASK |
		       ID_AA64ISAR1_EL1_FCMA_MASK | ID_AA64ISAR1_EL1_LRCPC_MASK |
		       ID_AA64ISAR1_EL1_GPA_MASK | ID_AA64ISAR1_EL1_GPI_MASK |
		       ID_AA64ISAR1_EL1_FRINTTS_MASK | ID_AA64ISAR1_EL1_SB_MASK |
		       ID_AA64ISAR1_EL1_SPECRES_MASK | ID_AA64ISAR1_EL1_BF16_MASK |
		       ID_AA64ISAR1_EL1_DGH_MASK | ID_AA64ISAR1_EL1_I8MM_MASK),
		ID_REG(ID_AA64ISAR2_EL1,
		       ID_AA64ISAR2_EL1_GPA3_MASK | ID_AA64ISAR2_EL1_APA3_MASK |
		       ID_AA64ISAR2_EL1_MOPS_MASK | ID_AA64ISAR2_EL1_ATS1A_MASK |
		       ID_AA64ISAR2_EL1_RPRES_MASK | ID_AA64ISAR2_EL1_BC_MASK |
		       ID_AA64ISAR2_EL1_CLRBHB_MASK | ID_AA64ISAR2_EL1_RPRFM_MASK |
		       ID_AA64ISAR2_EL1_CSSC_MASK | ID_AA64ISAR2_EL1_LUT_MASK),
	};
	int i;

	for (i = 0; i < ARRAY_SIZE(regs); i++)
		__GUEST_ASSERT(!(regs[i].val & ~regs[i].allowed), "%s exposes 0x%lx",
			       regs[i].name, regs[i].val & ~regs[i].allowed);
}

static void assert_id_regs(void)
{
	u64 pfr0 = read_sysreg_s(SYS_ID_AA64PFR0_EL1);
	u64 dfr0 = read_sysreg_s(SYS_ID_AA64DFR0_EL1);

	if (PVM_SELF_HOSTED_DEBUG) {
		u64 debugver = SYS_FIELD_GET(ID_AA64DFR0_EL1, DebugVer, dfr0);
		u64 brps = SYS_FIELD_GET(ID_AA64DFR0_EL1, BRPs, dfr0);

		/* Debug is exposed, capped at v8.8, with the architectural minimum of 2 bps/wps. */
		GUEST_ASSERT_EQ(dfr0 & ~PVM_ID_AA64DFR0_DEBUG, PVM_ID_AA64DFR0_NI);
		GUEST_ASSERT(debugver >= ID_AA64DFR0_EL1_DebugVer_IMP);
		GUEST_ASSERT(debugver <= ID_AA64DFR0_EL1_DebugVer_V8P8);
		GUEST_ASSERT(brps >= 1);
		GUEST_ASSERT(SYS_FIELD_GET(ID_AA64DFR0_EL1, WRPs, dfr0) >= 1);
		GUEST_ASSERT(SYS_FIELD_GET(ID_AA64DFR0_EL1, CTX_CMPs, dfr0) <= brps);
	} else {
		/* Debug and PMU are hidden: DFR0 has a fixed value, no breakpoints. */
		GUEST_ASSERT_EQ(dfr0, PVM_ID_AA64DFR0_NI);
		GUEST_ASSERT_EQ(SYS_FIELD_GET(ID_AA64DFR0_EL1, BRPs, dfr0), 0);
		GUEST_ASSERT_EQ(SYS_FIELD_GET(ID_AA64DFR0_EL1, WRPs, dfr0), 0);
	}

	assert_id_regs_allowed();

	/* The baseline VM grants no features: SVE, ZFR0 and PtrAuth read 0. */
	GUEST_ASSERT_EQ(SYS_FIELD_GET(ID_AA64PFR0_EL1, SVE, pfr0), 0);
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_ID_AA64ZFR0_EL1), 0);
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_ID_AA64ISAR1_EL1) &
			(ID_AA64ISAR1_EL1_APA_MASK | ID_AA64ISAR1_EL1_API_MASK), 0);
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_ID_AA64ISAR2_EL1) &
			(ID_AA64ISAR2_EL1_APA3_MASK | ID_AA64ISAR2_EL1_GPA3_MASK), 0);

	/* These read 0, MMFR4 too, although EL2 keeps a non-zero value for it. */
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_ID_AA64DFR1_EL1), 0);
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_ID_AA64AFR0_EL1), 0);
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_ID_AA64AFR1_EL1), 0);
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_ID_AA64SMFR0_EL1), 0);
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_ID_AA64MMFR4_EL1), 0);

	assert_aarch32_id_raz();
}

static void assert_debug_raz_wi(void)
{
	/* Breakpoint/watchpoint 0, MDSCR and OS-lock regs are RAZ/WI, no trap. */
	undef_seen = false;
	write_sysreg_s(~0UL, SYS_DBGBVRn_EL1(0));
	write_sysreg_s(~0UL, SYS_DBGBCRn_EL1(0));
	write_sysreg_s(~0UL, SYS_DBGWVRn_EL1(0));
	write_sysreg_s(~0UL, SYS_DBGWCRn_EL1(0));
	write_sysreg_s(~0UL, SYS_MDSCR_EL1);
	write_sysreg_s(~0UL, SYS_OSLAR_EL1);
	write_sysreg_s(~0UL, SYS_OSDLR_EL1);
	isb();

	GUEST_ASSERT_EQ(read_sysreg_s(SYS_DBGBVRn_EL1(0)), 0);
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_DBGBCRn_EL1(0)), 0);
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_DBGWVRn_EL1(0)), 0);
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_DBGWCRn_EL1(0)), 0);
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_MDSCR_EL1), 0);
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_OSLSR_EL1), 0);
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_OSDLR_EL1), 0);
	GUEST_ASSERT(!undef_seen);
}

static void assert_debug_regs(void)
{
	u64 addr = (u64)&brk_insn;

	/* Breakpoint/watchpoint 0 and MDSCR hold what the guest writes, no trap. */
	ASSERT_RW_WORKS(SYS_DBGBVRn_EL1(0), addr);
	ASSERT_RW_WORKS(SYS_DBGBCRn_EL1(0), DBGBCR_VAL);
	ASSERT_RW_WORKS(SYS_DBGWVRn_EL1(0), addr & ~7UL);
	ASSERT_RW_WORKS(SYS_DBGWCRn_EL1(0), DBGWCR_VAL);
	ASSERT_RW_UNTRAPPED(SYS_MDSCR_EL1);

	/* The OS lock is implemented. The OS double lock isn't, so OSDLR is RAZ/WI. */
	undef_seen = false;
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_OSLSR_EL1) & OSLSR_EL1_OSLM_MASK,
			OSLSR_EL1_OSLM_IMPLEMENTED);
	write_sysreg_s(~0UL, SYS_OSDLR_EL1);
	isb();
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_OSDLR_EL1), 0);
	GUEST_ASSERT(!undef_seen);
}

static void assert_undef_regs(void)
{
	/* Without self-hosted debug, breakpoint/watchpoint indices above 0 are not implemented. */
	if (!PVM_SELF_HOSTED_DEBUG) {
		ASSERT_UNDEF((void)read_sysreg_s(SYS_DBGBVRn_EL1(1)));
		ASSERT_UNDEF((void)read_sysreg_s(SYS_DBGWVRn_EL1(1)));
	}

	/* The PMU is hidden and trapped. */
	ASSERT_UNDEF((void)read_sysreg_s(SYS_PMCR_EL0));
	ASSERT_UNDEF((void)read_sysreg_s(SYS_PMCNTENSET_EL0));
	ASSERT_UNDEF((void)read_sysreg_s(SYS_PMUSERENR_EL0));

	/* Limited-ordering regions are trapped (HCR_TLOR). */
	ASSERT_UNDEF((void)read_sysreg_s(SYS_LORID_EL1));

	/* AMU, MTE and PtrAuth keys are not exposed to the baseline VM. */
	ASSERT_UNDEF((void)read_sysreg_s(SYS_AMCNTENSET0_EL0));
	ASSERT_UNDEF((void)read_sysreg_s(SYS_GCR_EL1));
	ASSERT_UNDEF((void)read_sysreg_s(SYS_APIAKEYLO_EL1));
}

static void assert_host_handled(void)
{
	/* Host-handled registers reach the guest without trapping it. */
	undef_seen = false;
	(void)read_sysreg_s(SYS_CTR_EL0);
	(void)read_sysreg_s(SYS_CLIDR_EL1);
	GUEST_ASSERT(!undef_seen);
}

static void assert_must_work_regs(void)
{
	u64 mmfr3 = read_sysreg_s(SYS_ID_AA64MMFR3_EL1);
	u64 pfr2 = read_sysreg_s(SYS_ID_AA64PFR2_EL1);

	/* Gate each on the ID field the guest reads, as the host may lack any of them. */
	if (SYS_FIELD_GET(ID_AA64MMFR3_EL1, S1PIE, mmfr3)) {
		ASSERT_RW_WORKS(SYS_PIR_EL1, PIR_VAL);
		ASSERT_RW_WORKS(SYS_PIRE0_EL1, PIR_VAL);
	}
	if (SYS_FIELD_GET(ID_AA64MMFR3_EL1, S1POE, mmfr3)) {
		ASSERT_RW_WORKS(SYS_POR_EL1, POR_VAL);
		ASSERT_RW_WORKS(SYS_POR_EL0, POR_VAL);
	}
	if (SYS_FIELD_GET(ID_AA64PFR2_EL1, FPMR, pfr2))
		ASSERT_RW_WORKS(SYS_FPMR, 0x42UL << 24);
	if (SYS_FIELD_GET(ID_AA64MMFR3_EL1, TCRX, mmfr3))
		ASSERT_RW_UNTRAPPED(SYS_TCR2_EL1);
	if (SYS_FIELD_GET(ID_AA64MMFR3_EL1, SCTLRX, mmfr3))
		ASSERT_RW_UNTRAPPED(SYS_SCTLR2_EL1);
}

static void guest_baseline(void)
{
	pkvm_guest_init();

	assert_id_regs();
	if (PVM_SELF_HOSTED_DEBUG)
		assert_debug_regs();
	else
		assert_debug_raz_wi();
	assert_undef_regs();
	assert_host_handled();
	assert_must_work_regs();

	/* A software breakpoint is delivered to the guest, at the brk. */
	asm volatile("brk_insn: brk #0");
	GUEST_ASSERT_EQ(brk_pc, (u64)&brk_insn);

	/* EL2 emulates ICC_SRE_EL1 with a fixed value (pvm_gic_read_sre()). */
	GUEST_ASSERT_EQ(read_sysreg_s(SYS_ICC_SRE_EL1),
			ICC_SRE_EL1_DIB | ICC_SRE_EL1_DFB | ICC_SRE_EL1_SRE);

	GUEST_ASSERT_EQ(read_sysreg(mpidr_el1), MPIDR_VCPU0);

	GUEST_DONE();
}

/* ZFR0 is not checked: it is 0 on a host without SVE2. */
static void guest_sve(void)
{
	pkvm_guest_init();
	GUEST_ASSERT(SYS_FIELD_GET(ID_AA64PFR0_EL1, SVE, read_sysreg_s(SYS_ID_AA64PFR0_EL1)));
	GUEST_DONE();
}

/* The host implements one of QARMA5, impl-defined or QARMA3: any may appear. */
static void guest_ptrauth(void)
{
	pkvm_guest_init();
	GUEST_ASSERT((read_sysreg_s(SYS_ID_AA64ISAR1_EL1) &
		      (ID_AA64ISAR1_EL1_APA_MASK | ID_AA64ISAR1_EL1_API_MASK)) |
		     (read_sysreg_s(SYS_ID_AA64ISAR2_EL1) &
		      (ID_AA64ISAR2_EL1_APA3_MASK | ID_AA64ISAR2_EL1_GPA3_MASK)));
	GUEST_DONE();
}

static void run_guest(u32 features, void *guest_code)
{
	struct kvm_vcpu *vcpu;
	struct kvm_vm *vm;

	vm = pkvm_vm_create(1, features, &vcpu);
	if (features & BIT(KVM_ARM_VCPU_SVE)) {
		int feature = KVM_ARM_VCPU_SVE;

		vcpu_ioctl(vcpu, KVM_ARM_VCPU_FINALIZE, &feature);
	}
	vm_install_sync_handler(vm, VECTOR_SYNC_CURRENT, ESR_ELx_EC_UNKNOWN, undef_handler);
	vm_install_sync_handler(vm, VECTOR_SYNC_CURRENT, ESR_ELx_EC_BRK64, brk_handler);

	pkvm_vcpu_setup_boot(vcpu, guest_code);
	pkvm_run_loop(vcpu, NULL);
	kvm_vm_free(vm);
}

/* The host filters capabilities per VM, so ask a protected VM. */
static bool pvm_has_cap(long cap)
{
	struct kvm_vm *vm = vm_create_barebones_type(VM_TYPE_PROTECTED);
	bool ret = vm_check_cap(vm, cap);

	kvm_vm_free(vm);
	return ret;
}

int main(void)
{
	TEST_REQUIRE(kvm_check_cap(KVM_CAP_ARM_PROTECTED_VM));

	ksft_print_header();
	ksft_set_plan(3);

	run_guest(0, guest_baseline);
	ksft_test_result_pass("baseline ID view and trap matrix\n");

	if (pvm_has_cap(KVM_CAP_ARM_SVE)) {
		run_guest(BIT(KVM_ARM_VCPU_SVE), guest_sve);
		ksft_test_result_pass("SVE ID delta\n");
	} else {
		ksft_test_result_skip("SVE ID delta: SVE unavailable\n");
	}

	if (pvm_has_cap(KVM_CAP_ARM_PTRAUTH_ADDRESS) && pvm_has_cap(KVM_CAP_ARM_PTRAUTH_GENERIC)) {
		run_guest(BIT(KVM_ARM_VCPU_PTRAUTH_ADDRESS) |
			  BIT(KVM_ARM_VCPU_PTRAUTH_GENERIC), guest_ptrauth);
		ksft_test_result_pass("PtrAuth ID delta\n");
	} else {
		ksft_test_result_skip("PtrAuth ID delta: PtrAuth unavailable\n");
	}

	ksft_finished();
}
