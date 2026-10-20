// SPDX-License-Identifier: GPL-2.0
/*
 * pkvm_pvmfw - protected-VM firmware (pvmfw) boot path.
 *
 * Tier 1 checks the KVM_ENABLE_CAP interface and runs on any host. Tier 2
 * covers the boot protocol and requires a host whose bootloader loaded
 * arm64/pvmfw_stub.bin into the pvmfw= region. Without one it is skipped.
 *
 * Copyright (C) 2025 Google LLC
 * Author: Fuad Tabba <tabba@google.com>
 */

#include <errno.h>
#include <linux/arm-smccc.h>
#include <linux/bitfield.h>

#include <kvm_util.h>
#include <processor.h>
#include <test_util.h>

#include "pkvm.h"
#include "pkvm_pvmfw.h"

/* Guest IPA of the fw blob, in its own memslot. EL2 copies the blob in at donation. */
#define FW_IPA		((gpa_t)BIT_ULL(30))
#define FW_MEMSLOT	(PKVM_IDMAP_MEMSLOT + 1)
#define CAPTURE_MEMSLOT	(PKVM_IDMAP_MEMSLOT + 2)

/* Distinct VMM-provided values for X1-X14, and a nonzero X15 EL2 must zero. */
#define PVMFW_ARG(i)	(0xf00dbeef00000000UL | (u64)(i))
#define X15_SENTINEL	0xdeaddeaddeaddeadUL

/*
 * Enable once init_pkvm_hyp_vm() rejects an unaligned pvmfw load address, as it
 * does in android17-6.18. Until then EL2 creates the VM and the vCPU runs.
 */
#define PVMFW_CHECKS_ALIGNMENT	false

/*
 * Enable once EL2 stops copying pvmfw into the range after the guest relinquishes
 * a page of it, as it does in android17-6.18. Until then the refault gets the blob.
 */
#define PVMFW_COPIED_ONCE	false

static_assert(offsetof(struct pvmfw_capture, regs) == CAPTURE_OFF_REGS, "CAPTURE_OFF_REGS");
static_assert(offsetof(struct pvmfw_capture, entry_pc) == CAPTURE_OFF_ENTRY_PC,
	      "CAPTURE_OFF_ENTRY_PC");

/* Set in the guest's copy by the host before the first run. */
static gpa_t fw_block_gpa;
static gpa_t fw_ipa;

static void guest_boot_done(void)
{
	pkvm_guest_init();
	GUEST_DONE();
}

/* The stub stored the capture with the MMU off, so a cacheable read can hit a stale line. */
static void invalidate_capture(struct pvmfw_capture *cap)
{
	u64 line = 4UL << SYS_FIELD_GET(CTR_EL0, DminLine, read_sysreg(ctr_el0));
	u64 addr;

	for (addr = (u64)cap & ~(line - 1); addr < (u64)(cap + 1); addr += line)
		asm volatile("dc ivac, %0" : : "r"(addr) : "memory");
	dsb(sy);
}

static void pvmfw_guest_code(struct pvmfw_capture *cap)
{
	u32 relinquish = ARM_SMCCC_VENDOR_HYP_KVM_MEM_RELINQUISH_FUNC_ID;
	volatile u64 *fw = (volatile u64 *)fw_ipa;
	int i;

	/* MMIO_GUARD_MAP without ENROLL works only because EL2 auto-enrolled pvmfw guests. */
	pkvm_guest_share_ucall_pool();
	pkvm_guest_map_ucall_mmio();

	invalidate_capture(cap);
	GUEST_ASSERT_EQ(cap->entry_pc, fw_ipa);

	/* X15 is the boot-protocol version, 0. */
	GUEST_ASSERT_EQ(cap->regs[0], fw_block_gpa);
	for (i = 1; i <= 14; i++)
		GUEST_ASSERT_EQ(cap->regs[i], PVMFW_ARG(i));
	GUEST_ASSERT_EQ(cap->regs[15], 0);

	/* A relinquished fw page refaults as a zeroed page, not with the blob again. */
	if (PVMFW_COPIED_ONCE) {
		GUEST_ASSERT(*fw != 0);
		GUEST_ASSERT_EQ(pkvm_hvc(relinquish, fw_ipa, 0, 0, NULL), PVM_SUCCESS);
		GUEST_ASSERT_EQ(*fw, 0);
	}

	GUEST_DONE();
}

static int __pvmfw_cap(struct kvm_vm *vm, u64 flag, u64 a0, u64 a1, u64 a2, u64 a3)
{
	struct kvm_enable_cap cap = {
		.cap = KVM_CAP_ARM_PROTECTED_VM,
		.flags = flag,
		.args = { a0, a1, a2, a3 },
	};

	return __vm_ioctl(vm, KVM_ENABLE_CAP, &cap);
}

static int __pvmfw_set_fw_ipa(struct kvm_vm *vm, u64 ipa)
{
	return __pvmfw_cap(vm, KVM_CAP_ARM_PROTECTED_VM_FLAGS_SET_FW_IPA, ipa, 0, 0, 0);
}

static u64 pvmfw_firmware_size(struct kvm_vm *vm)
{
	struct kvm_protected_vm_info info = { .firmware_size = ~0UL };
	int ret;

	ret = __pvmfw_cap(vm, KVM_CAP_ARM_PROTECTED_VM_FLAGS_INFO,
			  (u64)(unsigned long)&info, 0, 0, 0);
	TEST_ASSERT(ret == 0, "INFO: rc %d errno %d", ret, errno);
	return info.firmware_size;
}

static bool host_has_firmware(void)
{
	struct kvm_vm *vm = vm_create_barebones_type(VM_TYPE_PROTECTED);
	u64 sz = pvmfw_firmware_size(vm);

	kvm_vm_free(vm);
	return sz > 0;
}

/* Tier 1: KVM_ENABLE_CAP validation, firmware present or not. */
static void tier1_host_abi(void)
{
	struct kvm_vm *vm;
	int ret;

	vm = vm_create_barebones();
	ret = __pvmfw_set_fw_ipa(vm, FW_IPA);
	TEST_ASSERT(ret == -1 && errno == EINVAL,
		    "SET_FW_IPA non-protected VM: rc %d errno %d", ret, errno);
	kvm_vm_free(vm);

	vm = vm_create_barebones_type(VM_TYPE_PROTECTED);

	ret = __pvmfw_cap(vm, KVM_CAP_ARM_PROTECTED_VM_FLAGS_SET_FW_IPA, FW_IPA, 1, 0, 0);
	TEST_ASSERT(ret == -1 && errno == EINVAL,
		    "SET_FW_IPA args[1]!=0: rc %d errno %d", ret, errno);
	ret = __pvmfw_cap(vm, KVM_CAP_ARM_PROTECTED_VM_FLAGS_SET_FW_IPA, FW_IPA, 0, 1, 0);
	TEST_ASSERT(ret == -1 && errno == EINVAL,
		    "SET_FW_IPA args[2]!=0: rc %d errno %d", ret, errno);
	ret = __pvmfw_cap(vm, KVM_CAP_ARM_PROTECTED_VM_FLAGS_SET_FW_IPA, FW_IPA, 0, 0, 1);
	TEST_ASSERT(ret == -1 && errno == EINVAL,
		    "SET_FW_IPA args[3]!=0: rc %d errno %d", ret, errno);

	if (pvmfw_firmware_size(vm) == 0) {
		ret = __pvmfw_set_fw_ipa(vm, FW_IPA);
		TEST_ASSERT(ret == -1 && errno == EINVAL,
			    "SET_FW_IPA no firmware: rc %d errno %d", ret, errno);
	}
	kvm_vm_free(vm);

	ksft_test_result_pass("tier 1: KVM_ENABLE_CAP validation\n");
}

/* SET_FW_IPA after the hyp VM exists: -EBUSY. */
static void tier2_ebusy(void)
{
	struct kvm_vcpu *vcpu;
	struct kvm_vm *vm;
	int ret;

	vm = pkvm_vm_create_with_one_vcpu(&vcpu, guest_boot_done);
	pkvm_run_loop(vcpu, NULL);

	ret = __pvmfw_set_fw_ipa(vm, FW_IPA);
	TEST_ASSERT(ret == -1 && errno == EBUSY,
		    "SET_FW_IPA after hyp VM: rc %d errno %d", ret, errno);
	kvm_vm_free(vm);

	ksft_test_result_pass("tier 2: SET_FW_IPA after hyp VM -> EBUSY\n");
}

/* A misaligned fw IPA is accepted by SET_FW_IPA and rejected at hyp VM init. */
static void tier2_misaligned(void)
{
	struct kvm_vcpu *vcpu;
	struct kvm_run *run;
	struct kvm_vm *vm;
	int ret;

	vm = pkvm_vm_create(1, 0, &vcpu);
	ret = __pvmfw_set_fw_ipa(vm, FW_IPA + 1);
	TEST_ASSERT(ret == 0, "SET_FW_IPA misaligned accepted at ioctl: errno %d", errno);

	pkvm_vcpu_setup_boot(vcpu, guest_boot_done);
	run = vcpu->run;
	ret = _vcpu_run(vcpu);
	TEST_ASSERT(ret == -1 && errno == EINVAL,
		    "misaligned fw IPA at hyp init: rc %d errno %d exit_reason %u",
		    ret, errno, run->exit_reason);
	kvm_vm_free(vm);

	ksft_test_result_pass("tier 2: misaligned fw IPA -> EINVAL at first run\n");
}

/*
 * EL2 copies X0-X14 from the host vCPU, zeroes X15, sets PC = FW_IPA and
 * auto-enrolls the MMIO guard. The stub records what it was handed.
 */
static void tier2_boot_protocol(void)
{
	struct kvm_vcpu_init init;
	struct kvm_vcpu *vcpus[2];
	struct kvm_vm *vm;
	gpa_t capture_gpa;
	int i, ret;

	vm = pkvm_vm_create(2, 0, vcpus);

	vm_userspace_mem_region_add(vm, VM_MEM_SRC_ANONYMOUS, FW_IPA, FW_MEMSLOT, 1, 0);

	capture_gpa = FW_IPA + vm->page_size;
	vm_userspace_mem_region_add(vm, VM_MEM_SRC_ANONYMOUS, capture_gpa, CAPTURE_MEMSLOT, 1, 0);

	virt_map(vm, FW_IPA, FW_IPA, 1);
	virt_map(vm, capture_gpa, capture_gpa, 1);

	ret = __pvmfw_set_fw_ipa(vm, FW_IPA);
	TEST_ASSERT(ret == 0, "SET_FW_IPA: rc %d errno %d", ret, errno);

	/* Seeds the block's X0/X1 slots for the stub. setup_boot then repoints X0. */
	vcpu_args_set(vcpus[0], 2, capture_gpa, pkvm_idmap_gpa());
	pkvm_vcpu_setup_boot(vcpus[0], pvmfw_guest_code);
	for (i = 1; i <= 14; i++)
		vcpu_set_reg(vcpus[0], ARM64_CORE_REG(regs.regs[i]), PVMFW_ARG(i));
	vcpu_set_reg(vcpus[0], ARM64_CORE_REG(regs.regs[15]), X15_SENTINEL);

	write_guest_global(vm, fw_block_gpa, vcpu_get_reg(vcpus[0], ARM64_CORE_REG(regs.regs[0])));
	write_guest_global(vm, fw_ipa, FW_IPA);

	pkvm_run_loop(vcpus[0], NULL);
	ksft_test_result_pass("tier 2: boot protocol (PC/X0-X14/X15/auto-enroll)\n");
	if (PVMFW_COPIED_ONCE)
		ksft_test_result_pass("tier 2: fw relinquish: refault reads zero\n");
	else
		ksft_test_result_skip("tier 2: fw relinquish: refault reads zero: blob recopied\n");

	/* PKVM_PVMFW_ENTERED now holds the primary slot: a second RUNNABLE vCPU is rejected. */
	kvm_get_default_vcpu_target(vm, &init);
	vcpu_ioctl(vcpus[1], KVM_ARM_VCPU_INIT, &init);
	ret = _vcpu_run(vcpus[1]);
	TEST_ASSERT(ret == -1 && errno == EINVAL,
		    "second RUNNABLE after pvmfw entry: rc %d errno %d", ret, errno);
	kvm_vm_free(vm);

	ksft_test_result_pass("tier 2: pvmfw seeded once (second RUNNABLE -> EINVAL)\n");
}

int main(void)
{
	int i;

	TEST_REQUIRE(kvm_check_cap(KVM_CAP_ARM_PROTECTED_VM));

	ksft_print_header();
	ksft_set_plan(6);

	tier1_host_abi();

	if (!host_has_firmware()) {
		for (i = 0; i < 5; i++)
			ksft_test_result_skip("tier 2: host has no pvmfw image\n");
		ksft_finished();
	}

	tier2_ebusy();
	if (PVMFW_CHECKS_ALIGNMENT)
		tier2_misaligned();
	else
		ksft_test_result_skip("tier 2: misaligned fw IPA: EL2 accepts it\n");
	tier2_boot_protocol();

	ksft_finished();
}
