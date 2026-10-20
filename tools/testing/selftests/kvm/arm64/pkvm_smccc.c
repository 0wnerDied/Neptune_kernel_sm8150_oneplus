// SPDX-License-Identifier: GPL-2.0
/*
 * pkvm_smccc - protected-VM SMCCC surface: version, vendor-hyp identity and
 * feature bitmap, TRNG and FF-A probes, DEV_REQ_MMIO argument handling, an
 * unknown function, and what a protected guest's SMC does to its vCPU.
 *
 * Copyright (C) 2025 Google LLC
 * Author: Fuad Tabba <tabba@google.com>
 */

#include <errno.h>
#include <linux/arm-smccc.h>
#include <linux/bits.h>

#include <kvm_util.h>
#include <processor.h>
#include <test_util.h>

#include "pkvm.h"

/* KVM UID 28b46fb6-2ec5-11e9-a9ca-4b564d003a74, as four SMCCC result regs. */
#define ARM_SMCCC_VENDOR_HYP_UID_KVM_REG_0	0xb66fb428U
#define ARM_SMCCC_VENDOR_HYP_UID_KVM_REG_1	0xe911c52eU
#define ARM_SMCCC_VENDOR_HYP_UID_KVM_REG_2	0x564bcaa9U
#define ARM_SMCCC_VENDOR_HYP_UID_KVM_REG_3	0x743a004dU

/* Bits the vendor-hyp feature bitmap must advertise to protected guests. */
#define KVM_FEATURES_A0 (				\
	BIT(ARM_SMCCC_KVM_FUNC_FEATURES) |		\
	BIT(ARM_SMCCC_KVM_FUNC_HYP_MEMINFO) |		\
	BIT(ARM_SMCCC_KVM_FUNC_MEM_SHARE) |		\
	BIT(ARM_SMCCC_KVM_FUNC_MEM_UNSHARE) |		\
	BIT(ARM_SMCCC_KVM_FUNC_MMIO_GUARD_INFO) |	\
	BIT(ARM_SMCCC_KVM_FUNC_MMIO_GUARD_ENROLL) |	\
	BIT(ARM_SMCCC_KVM_FUNC_MMIO_GUARD_MAP) |	\
	BIT(ARM_SMCCC_KVM_FUNC_MMIO_GUARD_UNMAP) |	\
	BIT(ARM_SMCCC_KVM_FUNC_MMIO_RGUARD_MAP) |	\
	BIT(ARM_SMCCC_KVM_FUNC_MMIO_RGUARD_UNMAP) |	\
	BIT(ARM_SMCCC_KVM_FUNC_MEM_RELINQUISH))
#define KVM_FEATURES_A1 (				\
	BIT(ARM_SMCCC_KVM_FUNC_DEV_REQ_PWR - 32) |	\
	BIT(ARM_SMCCC_KVM_FUNC_DEV_REQ_MMIO - 32) |	\
	BIT(ARM_SMCCC_KVM_FUNC_DEV_REQ_DMA - 32) |	\
	BIT(ARM_SMCCC_KVM_FUNC_PVIOMMU_OP - 32))

#define FFA_VERSION_FUNC_ID						\
	ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL, ARM_SMCCC_SMC_32,	\
			   ARM_SMCCC_OWNER_STANDARD, 0x63)

/* An unallocated vendor-hyp function id. */
#define UNKNOWN_FUNC_ID							\
	ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL, ARM_SMCCC_SMC_64,	\
			   ARM_SMCCC_OWNER_VENDOR_HYP, 30)

/* kvm_handle_pvm_hvc64() returns NOT_SUPPORTED for a TRNG call it can't forward. */
#define TRNG_ABSENT_NOT_SUPPORTED	true

/* EL2 injects an UNDEF for an unhandled protected guest exit (upstream 3cfbad49ededd). */
#define UNHANDLED_PVM_EXIT_UNDEFS	true

extern unsigned char smc_insn;

static bool dev_req_advertised;
static volatile u64 undef_pc;

static void guest_code(void)
{
	struct arm_smccc_res res;
	unsigned long ret;

	pkvm_guest_init();

	/* The vendor-hyp calls require SMCCC 1.1. */
	ret = pkvm_hvc(ARM_SMCCC_VERSION_FUNC_ID, 0, 0, 0, NULL);
	__GUEST_ASSERT((s32)ret >= ARM_SMCCC_VERSION_1_1, "SMCCC_VERSION 0x%lx", ret);

	smccc_hvc(ARM_SMCCC_VENDOR_HYP_CALL_UID_FUNC_ID, 0, 0, 0, 0, 0, 0, 0, &res);
	GUEST_ASSERT_EQ(res.a0, ARM_SMCCC_VENDOR_HYP_UID_KVM_REG_0);
	GUEST_ASSERT_EQ(res.a1, ARM_SMCCC_VENDOR_HYP_UID_KVM_REG_1);
	GUEST_ASSERT_EQ(res.a2, ARM_SMCCC_VENDOR_HYP_UID_KVM_REG_2);
	GUEST_ASSERT_EQ(res.a3, ARM_SMCCC_VENDOR_HYP_UID_KVM_REG_3);

	/* EL2 handles every function listed, and has no PTP for protected guests. */
	ret = pkvm_hvc(ARM_SMCCC_VENDOR_HYP_KVM_FEATURES_FUNC_ID, 0, 0, 0, NULL);
	GUEST_ASSERT_EQ(ret & KVM_FEATURES_A0, KVM_FEATURES_A0);
	GUEST_ASSERT(!(ret & BIT(ARM_SMCCC_KVM_FUNC_PTP)));

	/* FF-A is off unless the VMM enables it, which this test does not. */
	GUEST_ASSERT_EQ(pkvm_hvc(FFA_VERSION_FUNC_ID, 0, 0, 0, NULL), PVM_NOTSUPP);

	/* An unknown function returns NOT_SUPPORTED and the guest continues. */
	GUEST_ASSERT_EQ(pkvm_hvc(UNKNOWN_FUNC_ID, 0, 0, 0, NULL), PVM_NOTSUPP);

	GUEST_DONE();
}

/* TRNG is forwarded when the host has it: NOT_SUPPORTED or v1.x. */
static void guest_trng(void)
{
	unsigned long ret;

	pkvm_guest_init();

	ret = pkvm_hvc(ARM_SMCCC_TRNG_VERSION, 0, 0, 0, NULL);
	__GUEST_ASSERT(ret == PVM_NOTSUPP || (u32)ret >> 16 == 1, "TRNG_VERSION 0x%lx", ret);

	GUEST_DONE();
}

/* The device-assignment calls, which EL2 advertises in word 1 of the bitmap. */
static void guest_dev_req(void)
{
	u32 dev_req_mmio = ARM_SMCCC_VENDOR_HYP_KVM_DEV_REQ_MMIO_FUNC_ID;
	unsigned long a1;
	bool advertised;

	pkvm_guest_init();

	pkvm_hvc(ARM_SMCCC_VENDOR_HYP_KVM_FEATURES_FUNC_ID, 0, 0, 0, &a1);
	advertised = a1 & BIT(ARM_SMCCC_KVM_FUNC_DEV_REQ_MMIO - 32);
	GUEST_SYNC(advertised);

	if (advertised) {
		GUEST_ASSERT_EQ(a1 & KVM_FEATURES_A1, KVM_FEATURES_A1);

		/* Reserved and unaligned arguments are rejected before any device lookup. */
		GUEST_ASSERT_EQ(pkvm_hvc(dev_req_mmio, 0, 1, 0, NULL), PVM_INVAL);
		GUEST_ASSERT_EQ(pkvm_hvc(dev_req_mmio, 0x80, 0, 0, NULL), PVM_INVAL);
	}

	GUEST_DONE();
}

static void undef_handler(struct ex_regs *regs)
{
	undef_pc = regs->pc;
	regs->pc += 4;
}

/*
 * An SMC (rather than HVC) from a protected guest is fatal to the vCPU, or with
 * UNHANDLED_PVM_EXIT_UNDEFS takes an UNDEF, as no module forwards this VM's SMCs.
 */
static void guest_smc(void)
{
	pkvm_guest_init();

	{
		register u64 x0 asm("x0") = ARM_SMCCC_VENDOR_HYP_KVM_FEATURES_FUNC_ID;

		asm volatile("smc_insn: smc #0" : "+r"(x0) : : "memory");
	}
	GUEST_ASSERT_EQ(undef_pc, (u64)&smc_insn);
	GUEST_DONE();
}

static void dev_req_sync(struct kvm_vm *vm, struct ucall *uc)
{
	dev_req_advertised = uc->args[1];
}

static void run_guest(void *guest_code, void (*on_sync)(struct kvm_vm *vm, struct ucall *uc))
{
	struct kvm_vcpu *vcpu;
	struct kvm_vm *vm;

	vm = pkvm_vm_create_with_one_vcpu(&vcpu, guest_code);
	pkvm_run_loop(vcpu, on_sync);
	kvm_vm_free(vm);
}

static void test_smc(void)
{
	struct kvm_vcpu *vcpu;
	struct kvm_vm *vm;
	int ret;

	vm = pkvm_vm_create_with_one_vcpu(&vcpu, guest_smc);

	if (UNHANDLED_PVM_EXIT_UNDEFS) {
		vm_install_sync_handler(vm, VECTOR_SYNC_CURRENT, ESR_ELx_EC_UNKNOWN, undef_handler);
		pkvm_run_loop(vcpu, NULL);
	} else {
		ret = _vcpu_run(vcpu);
		TEST_ASSERT(ret == -1 && errno == EINVAL,
			    "SMC did not fail KVM_RUN with -EINVAL (ret=%d, errno=%d)", ret, errno);
		TEST_ASSERT_EQ(vcpu->run->exit_reason, KVM_EXIT_FAIL_ENTRY);
	}

	kvm_vm_free(vm);
}

int main(void)
{
	TEST_REQUIRE(kvm_check_cap(KVM_CAP_ARM_PROTECTED_VM));

	ksft_print_header();
	ksft_set_plan(4);

	run_guest(guest_code, NULL);
	ksft_test_result_pass("SMCCC surface\n");

	if (TRNG_ABSENT_NOT_SUPPORTED) {
		run_guest(guest_trng, NULL);
		ksft_test_result_pass("TRNG_VERSION\n");
	} else {
		ksft_test_result_skip("TRNG_VERSION: EL2 returns INVALID_PARAMETER with no TRNG\n");
	}

	run_guest(guest_dev_req, dev_req_sync);
	if (dev_req_advertised)
		ksft_test_result_pass("DEV_REQ_MMIO argument checks\n");
	else
		ksft_test_result_skip("DEV_REQ_MMIO argument checks: not advertised\n");

	test_smc();
	if (UNHANDLED_PVM_EXIT_UNDEFS)
		ksft_test_result_pass("SMC takes an UNDEF\n");
	else
		ksft_test_result_pass("SMC kills the vCPU\n");

	ksft_finished();
}
