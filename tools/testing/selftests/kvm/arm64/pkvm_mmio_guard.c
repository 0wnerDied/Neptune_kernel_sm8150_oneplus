// SPDX-License-Identifier: GPL-2.0
/*
 * pkvm_mmio_guard - protected-VM MMIO guard hypercalls: ENROLL, MAP and UNMAP
 * and their range forms, and which stage-2 aborts reach the VMM as KVM_EXIT_MMIO.
 *
 * Copyright (C) 2025 Google LLC
 * Author: Fuad Tabba <tabba@google.com>
 */

#include <linux/arm-smccc.h>

#include <kvm_util.h>
#include <processor.h>
#include <test_util.h>

#include "pkvm.h"

#define PAGE_SIZE	MIN_PAGE_SIZE

/* A memslot-backed page. */
#define DATA_MEMSLOT	(PKVM_IDMAP_MEMSLOT + 1)
#define DATA_GPA	BIT_ULL(30)

/* Unbacked IPAs used as MMIO. Only the accessed ones have a stage-1 mapping. */
#define MMIO_BASE	BIT_ULL(31)
#define IPA_GUARDED	(MMIO_BASE + 0 * PAGE_SIZE)	/* accessed */
#define IPA_ATTR	(MMIO_BASE + 1 * PAGE_SIZE)
#define IPA_UNALIGNED	(MMIO_BASE + 2 * PAGE_SIZE)
#define IPA_RGUARD	(MMIO_BASE + 4 * PAGE_SIZE)
#define RGUARD_N	3
#define IPA_SEA		(MMIO_BASE + 8 * PAGE_SIZE)	/* mapped, not guarded */
#define IPA_NISV	(MMIO_BASE + 9 * PAGE_SIZE)	/* mapped, guarded */
#define IPA_STRADDLE	(MMIO_BASE + 10 * PAGE_SIZE)	/* mapped, guarded, next page not */

/*
 * Enable once handle_pvm_exit_dabt() calls __pkvm_check_ioguard_page(), as it
 * does in android17-6.18. Until then EL2 forwards every ISV-valid data abort.
 */
#define MMIO_GUARD_ENFORCED	false

static volatile bool dabt_seen;
static volatile u64 dabt_far;

static unsigned long mmio_enroll(void)
{
	return pkvm_hvc(ARM_SMCCC_VENDOR_HYP_KVM_MMIO_GUARD_ENROLL_FUNC_ID, 0, 0, 0, NULL);
}

static unsigned long mmio_map(u64 ipa, u64 attr, unsigned long *nr_out)
{
	return pkvm_hvc(ARM_SMCCC_VENDOR_HYP_KVM_MMIO_GUARD_MAP_FUNC_ID, ipa, attr, 0, nr_out);
}

static unsigned long mmio_rmap(u64 ipa, u64 nr_pages, u64 arg3, unsigned long *nr_out)
{
	return pkvm_hvc(ARM_SMCCC_VENDOR_HYP_KVM_MMIO_RGUARD_MAP_FUNC_ID, ipa, nr_pages, arg3,
			nr_out);
}

static unsigned long mmio_unmap(u64 ipa, unsigned long *nr_out)
{
	return pkvm_hvc(ARM_SMCCC_VENDOR_HYP_KVM_MMIO_GUARD_UNMAP_FUNC_ID, ipa, 0, 0, nr_out);
}

static unsigned long mmio_runmap(u64 ipa, u64 nr_pages, u64 arg3, unsigned long *nr_out)
{
	return pkvm_hvc(ARM_SMCCC_VENDOR_HYP_KVM_MMIO_RGUARD_UNMAP_FUNC_ID, ipa, nr_pages, arg3,
			nr_out);
}

static void dabt_handler(struct ex_regs *regs)
{
	dabt_seen = true;
	dabt_far = read_sysreg(far_el1);
	regs->pc += 4;
}

static void guest_enrolled(void)
{
	unsigned long map_before_enroll, nr;

	/* MAP before ENROLL is rejected: issue it before pkvm_guest_init() enrols. */
	map_before_enroll = mmio_map(IPA_GUARDED, 0, NULL);

	pkvm_guest_init();

	GUEST_ASSERT_EQ(map_before_enroll, PVM_INVAL);

	/* ENROLL is idempotent: pkvm_guest_init() has already enrolled. */
	GUEST_ASSERT_EQ(mmio_enroll(), PVM_SUCCESS);

	GUEST_ASSERT_EQ(mmio_map(IPA_GUARDED, 0, &nr), PVM_SUCCESS);
	GUEST_ASSERT_EQ(nr, 1);
	GUEST_ASSERT_EQ(mmio_map(IPA_GUARDED, 0, NULL), PVM_SUCCESS);

	/* The legacy attribute argument is ignored. */
	GUEST_ASSERT_EQ(mmio_map(IPA_ATTR, 0xdeadbeef, &nr), PVM_SUCCESS);
	GUEST_ASSERT_EQ(nr, 1);

	/* Unaligned MAP and MAP over memslot-backed memory are rejected. */
	GUEST_ASSERT_EQ(mmio_map(IPA_UNALIGNED + 0x80, 0, NULL), PVM_INVAL);
	*(volatile u64 *)DATA_GPA = 1;
	GUEST_ASSERT_EQ(mmio_map(DATA_GPA, 0, NULL), PVM_INVAL);

	/* Range MAP of contiguous holes returns the full count, and arg3 must be 0. */
	GUEST_ASSERT_EQ(mmio_rmap(IPA_RGUARD, RGUARD_N, 0, &nr), PVM_SUCCESS);
	GUEST_ASSERT_EQ(nr, RGUARD_N);
	GUEST_ASSERT_EQ(mmio_rmap(IPA_RGUARD, RGUARD_N, 1, NULL), PVM_INVAL);

	/* UNMAP is a compat no-op: SUCCESS, but the guard is not removed. */
	GUEST_ASSERT_EQ(mmio_unmap(IPA_GUARDED, &nr), PVM_SUCCESS);
	GUEST_ASSERT_EQ(nr, 1);
	GUEST_ASSERT_EQ(mmio_runmap(IPA_RGUARD, RGUARD_N, 0, &nr), PVM_SUCCESS);
	GUEST_ASSERT_EQ(nr, RGUARD_N);
	GUEST_ASSERT_EQ(mmio_runmap(IPA_GUARDED, 1, 1, NULL), PVM_INVAL);

	GUEST_DONE();
}

/* Enrolled, an access to MMIO that is not guarded aborts in-guest instead of exiting. */
static void guest_unguarded_access(void)
{
	pkvm_guest_init();

	*(volatile u64 *)IPA_SEA = 0;
	GUEST_ASSERT(dabt_seen);
	GUEST_ASSERT_EQ(dabt_far, IPA_SEA);

	GUEST_DONE();
}

/* An LDP to a guarded page aborts in the guest instead of exiting to the VMM. */
static void guest_nisv_guarded(void)
{
	u64 addr = IPA_NISV, lo, hi;

	pkvm_guest_init();

	GUEST_ASSERT_EQ(mmio_map(IPA_NISV, 0, NULL), PVM_SUCCESS);
	asm volatile("ldp %0, %1, [%2], #16" : "=r"(lo), "=r"(hi), "+r"(addr) : : "memory");
	GUEST_ASSERT(dabt_seen);
	GUEST_ASSERT(dabt_far >= IPA_NISV && dabt_far < IPA_NISV + 16);

	GUEST_DONE();
}

/* EL2 checks the page of the access's last byte as well as its first. */
static void guest_straddle(void)
{
	u64 addr = IPA_STRADDLE + PAGE_SIZE - 4;

	pkvm_guest_init();

	GUEST_ASSERT_EQ(mmio_map(IPA_STRADDLE, 0, NULL), PVM_SUCCESS);
	asm volatile("str xzr, [%0]" : : "r"(addr) : "memory");
	GUEST_ASSERT(dabt_seen);
	GUEST_ASSERT(dabt_far >= addr && dabt_far < addr + 8);

	GUEST_DONE();
}

/*
 * The page stays guarded after UNMAP, so the access exits to the VMM. With no
 * ucall yet, a failed hypercall shows in the value written.
 */
static void guest_unmap_nop(void)
{
	u64 val = 0xabc;

	if (mmio_enroll() || mmio_map(IPA_GUARDED, 0, NULL) || mmio_unmap(IPA_GUARDED, NULL))
		val = 0;

	*(volatile u64 *)IPA_GUARDED = val;
}

/* Unenrolled VM: an ISV-valid access to an unbacked IPA forwards to the VMM. */
static void guest_unenrolled(void)
{
	*(volatile u64 *)IPA_GUARDED = 0xdead;
}

static void test_enrolled(void *guest_code, const char *name)
{
	struct kvm_vcpu *vcpu;
	struct kvm_vm *vm;

	if (vm_guest_mode_params[VM_MODE_DEFAULT].page_size != PAGE_SIZE) {
		ksft_test_result_skip("%s: guest page size is not %u\n", name, PAGE_SIZE);
		return;
	}

	vm = pkvm_vm_create_with_one_vcpu(&vcpu, guest_code);
	vm_install_sync_handler(vm, VECTOR_SYNC_CURRENT, ESR_ELx_EC_DABT_CUR, dabt_handler);

	vm_userspace_mem_region_add(vm, VM_MEM_SRC_ANONYMOUS, DATA_GPA, DATA_MEMSLOT, 1, 0);
	virt_map(vm, DATA_GPA, DATA_GPA, 1);
	virt_map(vm, IPA_SEA, IPA_SEA, 1);
	virt_map(vm, IPA_NISV, IPA_NISV, 1);
	virt_map(vm, IPA_STRADDLE, IPA_STRADDLE, 2);

	pkvm_run_loop(vcpu, NULL);
	kvm_vm_free(vm);

	ksft_test_result_pass("%s\n", name);
}

/* Run @guest_code until its single MMIO write of @val forwards to the VMM at @ipa. */
static void test_mmio_forward(void *guest_code, u64 ipa, u64 val, const char *name)
{
	struct kvm_vcpu *vcpu;
	struct kvm_run *run;
	struct kvm_vm *vm;

	vm = pkvm_vm_create_with_one_vcpu(&vcpu, guest_code);
	virt_map(vm, ipa, ipa, 1);

	run = vcpu->run;
	vcpu_run(vcpu);

	TEST_ASSERT_EQ(run->exit_reason, KVM_EXIT_MMIO);
	TEST_ASSERT_EQ(run->mmio.phys_addr, ipa);
	TEST_ASSERT(run->mmio.is_write, "MMIO exit not a write");
	TEST_ASSERT_EQ(*(u64 *)run->mmio.data, val);

	kvm_vm_free(vm);

	ksft_test_result_pass("%s\n", name);
}

/* Accesses an enrolled guest's MMIO guard keeps from the VMM, so they abort in-guest. */
static const struct {
	void *guest_code;
	const char *name;
} guarded_cases[] = {
	{ guest_unguarded_access, "enrolled access to unguarded MMIO aborts in-guest" },
	{ guest_straddle, "access straddling guarded and unguarded MMIO aborts in-guest" },
};

int main(void)
{
	const char *unmap = "UNMAP leaves the page guarded";
	int i;

	TEST_REQUIRE(kvm_check_cap(KVM_CAP_ARM_PROTECTED_VM));

	ksft_print_header();
	ksft_set_plan(4 + ARRAY_SIZE(guarded_cases));

	test_enrolled(guest_enrolled, "enrolled hypercalls");
	test_enrolled(guest_nisv_guarded, "LDP to guarded MMIO aborts in-guest");

	for (i = 0; i < ARRAY_SIZE(guarded_cases); i++) {
		if (MMIO_GUARD_ENFORCED)
			test_enrolled(guarded_cases[i].guest_code, guarded_cases[i].name);
		else
			ksft_test_result_skip("%s: EL2 does not call __pkvm_check_ioguard_page()\n",
					      guarded_cases[i].name);
	}

	if (MMIO_GUARD_ENFORCED)
		test_mmio_forward(guest_unmap_nop, IPA_GUARDED, 0xabc, unmap);
	else
		ksft_test_result_skip("%s: EL2 does not call __pkvm_check_ioguard_page()\n", unmap);

	test_mmio_forward(guest_unenrolled, IPA_GUARDED, 0xdead,
			  "unenrolled access forwards to the VMM");

	ksft_finished();
}
