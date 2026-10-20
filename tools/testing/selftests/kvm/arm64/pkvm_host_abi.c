// SPDX-License-Identifier: GPL-2.0
/*
 * pkvm_host_abi - protected-VM host ABI: the CHECK_EXTENSION allowlist,
 * VCPU_INIT feature checks, the ONE_REG/GET_REG_LIST gates, read-only and
 * dirty-logging memslot rejection, and the locked-memory accounting of a
 * running protected VM.
 *
 * Copyright (C) 2025 Google LLC
 * Author: Fuad Tabba <tabba@google.com>
 */

#include <errno.h>
#include <sys/mman.h>
#include <linux/bits.h>

#include <kvm_util.h>
#include <processor.h>
#include <test_util.h>

#include "pkvm.h"

#define TEST_MEMSLOT	(PKVM_IDMAP_MEMSLOT + 1)
#define TEST_GPA	BIT_ULL(30)
#define TEST_PAGES	16

/*
 * Enable once the host lets regs[0..3] through ONE_REG for a forwarded
 * hypercall, and returns EBUSY for them after any other exit, as it does in
 * android17-6.18. Until then they return EPERM, like every other register.
 */
#define ONE_REG_HVC_ARGS	false

/*
 * Enable once the host rejects deleting or moving only a memslot the protected
 * VM has faulted pages into, as android17-6.18 does. Until then it rejects it
 * for any memslot with EPERM once the VM has run.
 */
#define FAULTED_MEMSLOT_BUSY	false

/*
 * Enable once the host rejects a protected vCPU without PSCI_0_2, as upstream
 * 0b7d843ef3bf0 ("KVM: arm64: Restrict KVM_ARM_VCPU_INIT and PSCI version for
 * protected VMs") does. Until then VCPU_INIT accepts one with no features.
 */
#define PSCI_0_2_REQUIRED	true

/* Every probe asks for PSCI_0_2, so that only the feature under test fails VCPU_INIT. */
#define PVM_INIT_FEATURES	BIT(KVM_ARM_VCPU_PSCI_0_2)

#define CAP(c)	{ KVM_CAP_##c, "KVM_CAP_" #c }

/* Caps kvm_pkvm_ext_allowed() passes for a protected VM whatever the host supports. */
static const struct {
	long cap;
	const char *name;
} allowed_caps[] = {
	CAP(ONE_REG),
	CAP(ARM_PSCI),
	CAP(ARM_PSCI_0_2),
	CAP(NR_VCPUS),
	CAP(MAX_VCPUS),
	CAP(MAX_VCPU_ID),
	CAP(ARM_VM_IPA_SIZE),
	CAP(ARM_PROTECTED_VM),
};

/* Set in the guest's copy by the host before the first run. */
static u64 test_size;

static void guest_finalize(void)
{
	pkvm_guest_init();
	GUEST_DONE();
}

/* One write per MIN_PAGE_SIZE faults in every page of the test memslot. */
static void guest_touch_memory(void)
{
	volatile u64 *end = (u64 *)(TEST_GPA + test_size);
	volatile u64 *p;

	pkvm_guest_init();

	for (p = (u64 *)TEST_GPA; p < end; p += MIN_PAGE_SIZE / sizeof(*p))
		*p = 1;

	GUEST_DONE();
}

/* A protected VM with one uninitialized vCPU (no VCPU_INIT issued yet). */
static struct kvm_vcpu *create_uninitialized_vcpu(struct kvm_vm **vm_out)
{
	struct vm_shape shape = VM_SHAPE_DEFAULT;

	shape.type = VM_TYPE_PROTECTED;
	*vm_out = __vm_create(shape, 1, 0);
	return __vm_vcpu_add(*vm_out, 0);
}

/* Without pKVM, protected VM creation fails. Skipped on a pKVM boot. */
static void test_creation_requires_pkvm(void)
{
	int kvm_fd, vm_fd;

	if (kvm_check_cap(KVM_CAP_ARM_PROTECTED_VM)) {
		ksft_test_result_skip("protected VM creation requires pKVM: pKVM is enabled\n");
		return;
	}

	kvm_fd = open_kvm_dev_path_or_exit();
	vm_fd = __kvm_ioctl(kvm_fd, KVM_CREATE_VM, (void *)KVM_VM_TYPE_ARM_PROTECTED);
	TEST_ASSERT(vm_fd == -1 && errno == EINVAL,
		    "protected VM creation without pKVM: rc %d errno %d", vm_fd, errno);
	close(kvm_fd);
	ksft_test_result_pass("protected VM creation requires pKVM\n");
}

/* The errno of KVM_ARM_VCPU_INIT with @features on a protected vCPU, or 0. */
static int vcpu_init_errno(unsigned long features)
{
	struct kvm_vcpu_init init;
	struct kvm_vcpu *vcpu;
	struct kvm_vm *vm;
	int err;

	vcpu = create_uninitialized_vcpu(&vm);
	kvm_get_default_vcpu_target(vm, &init);
	init.features[0] |= features;

	err = __vcpu_ioctl(vcpu, KVM_ARM_VCPU_INIT, &init) ? errno : 0;

	kvm_vm_free(vm);
	return err;
}

/*
 * EL1_32BIT is never allowed for a protected vCPU. The pVM allowlist and the
 * generic host-support gate both return -EINVAL, so print which one ran.
 */
static void test_vcpu_init_el1_32bit_rejected(void)
{
	int err = vcpu_init_errno(PVM_INIT_FEATURES | BIT(KVM_ARM_VCPU_EL1_32BIT));
	const char *gate;

	TEST_ASSERT(err == EINVAL, "EL1_32BIT on a protected vCPU: errno %d", err);
	gate = kvm_check_cap(KVM_CAP_ARM_EL1_32BIT) ? "pVM-allowlist" : "generic-feature";
	ksft_test_result_pass("EL1_32BIT rejected by the %s gate\n", gate);
}

static void assert_feature_accepted(unsigned long feature, const char *name)
{
	int err = vcpu_init_errno(PVM_INIT_FEATURES | feature);

	TEST_ASSERT(!err, "%s on a protected vCPU: errno %d", name, err);
	ksft_test_result_pass("%s accepted at VCPU_INIT\n", name);
}

/*
 * Each is gated on its host cap. The pVM allowlist passes all but PMU_V3, which
 * a protected VM never gets. PSCI_0_2 requires no host support.
 */
static void test_vcpu_init_conditional_features(void)
{
	int err;

	if (PSCI_0_2_REQUIRED) {
		err = vcpu_init_errno(0);
		TEST_ASSERT(err == EINVAL, "no PSCI_0_2 on a protected vCPU: errno %d", err);
	}
	assert_feature_accepted(BIT(KVM_ARM_VCPU_PSCI_0_2), "PSCI_0_2");

	if (kvm_check_cap(KVM_CAP_ARM_PMU_V3)) {
		err = vcpu_init_errno(PVM_INIT_FEATURES | BIT(KVM_ARM_VCPU_PMU_V3));
		TEST_ASSERT(err == EINVAL, "PMU_V3 on a protected vCPU: errno %d", err);
		ksft_test_result_pass("PMU_V3 rejected at VCPU_INIT\n");
	} else {
		ksft_test_result_skip("PMU_V3 rejected at VCPU_INIT: PMUv3 unavailable\n");
	}

	if (kvm_check_cap(KVM_CAP_ARM_SVE))
		assert_feature_accepted(BIT(KVM_ARM_VCPU_SVE), "SVE");
	else
		ksft_test_result_skip("SVE accepted at VCPU_INIT: SVE unavailable\n");

	if (kvm_check_cap(KVM_CAP_ARM_PTRAUTH_ADDRESS) &&
	    kvm_check_cap(KVM_CAP_ARM_PTRAUTH_GENERIC))
		assert_feature_accepted(BIT(KVM_ARM_VCPU_PTRAUTH_ADDRESS) |
					BIT(KVM_ARM_VCPU_PTRAUTH_GENERIC), "PtrAuth");
	else
		ksft_test_result_skip("PtrAuth accepted at VCPU_INIT: PtrAuth unavailable\n");
}

static void assert_ext(struct kvm_vm *vm, long ext, bool want_nonzero, const char *name)
{
	int r = __vm_ioctl(vm, KVM_CHECK_EXTENSION, (void *)ext);

	if (want_nonzero)
		TEST_ASSERT(r > 0, "%s: expected nonzero, got %d", name, r);
	else
		TEST_ASSERT(r == 0, "%s: expected 0, got %d", name, r);
}

/* Caps outside kvm_pkvm_ext_allowed() read 0 on a protected VM. */
static void test_caps(void)
{
	struct kvm_vm *vm = vm_create_barebones_type(VM_TYPE_PROTECTED);
	int i;

	for (i = 0; i < ARRAY_SIZE(allowed_caps); i++) {
		assert_ext(vm, allowed_caps[i].cap, true, allowed_caps[i].name);
		ksft_test_result_pass("%s allowed\n", allowed_caps[i].name);
	}

	if (kvm_check_cap(KVM_CAP_ARM_SVE)) {
		assert_ext(vm, KVM_CAP_ARM_SVE, true, "KVM_CAP_ARM_SVE");
		ksft_test_result_pass("KVM_CAP_ARM_SVE allowed\n");
	} else {
		ksft_test_result_skip("KVM_CAP_ARM_SVE allowed: SVE unavailable\n");
	}

	if (kvm_check_cap(KVM_CAP_ARM_PTRAUTH_ADDRESS) &&
	    kvm_check_cap(KVM_CAP_ARM_PTRAUTH_GENERIC)) {
		assert_ext(vm, KVM_CAP_ARM_PTRAUTH_ADDRESS, true, "KVM_CAP_ARM_PTRAUTH_ADDRESS");
		assert_ext(vm, KVM_CAP_ARM_PTRAUTH_GENERIC, true, "KVM_CAP_ARM_PTRAUTH_GENERIC");
		ksft_test_result_pass("KVM_CAP_ARM_PTRAUTH_* allowed\n");
	} else {
		ksft_test_result_skip("KVM_CAP_ARM_PTRAUTH_* allowed: PtrAuth unavailable\n");
	}

	if (kvm_check_cap(KVM_CAP_ARM_PMU_V3)) {
		assert_ext(vm, KVM_CAP_ARM_PMU_V3, false, "KVM_CAP_ARM_PMU_V3");
		ksft_test_result_pass("KVM_CAP_ARM_PMU_V3 blocked\n");
	} else {
		ksft_test_result_skip("KVM_CAP_ARM_PMU_V3 blocked: PMUv3 unavailable\n");
	}

	/* Always 1 system-wide, so a VM-level 0 comes from the pKVM gate. */
	TEST_ASSERT_EQ(kvm_check_cap(KVM_CAP_READONLY_MEM), 1);
	assert_ext(vm, KVM_CAP_READONLY_MEM, false, "KVM_CAP_READONLY_MEM");
	ksft_test_result_pass("KVM_CAP_READONLY_MEM blocked\n");

	/* Blocked explicitly, and reads 0 anyway on a host without MTE. */
	assert_ext(vm, KVM_CAP_ARM_MTE, false, "KVM_CAP_ARM_MTE");
	ksft_test_result_pass("KVM_CAP_ARM_MTE blocked\n");

	kvm_vm_free(vm);
}

/*
 * The host allows every ONE_REG until a protected vCPU's first KVM_RUN. The
 * KVM_EXIT_HYPERCALL case for regs[0..3] requires an assigned device and is not
 * covered.
 */
static void test_one_reg_gate(void)
{
	struct kvm_vcpu *vcpu;
	struct kvm_vm *vm;
	u64 val;
	int ret;

	vm = pkvm_vm_create(1, 0, &vcpu);

	/*
	 * pkvm_vcpu_setup_boot() captures regs[0..7] and SCTLR_EL1 for the
	 * trampoline, so write back SCTLR_EL1 unchanged and probe regs[10].
	 */
	ret = __vcpu_get_reg(vcpu, KVM_ARM64_SYS_REG(SYS_SCTLR_EL1), &val);
	TEST_ASSERT_EQ(ret, 0);
	ret = __vcpu_set_reg(vcpu, KVM_ARM64_SYS_REG(SYS_SCTLR_EL1), val);
	TEST_ASSERT_EQ(ret, 0);
	ret = __vcpu_get_reg(vcpu, ARM64_CORE_REG(regs.pc), &val);
	TEST_ASSERT_EQ(ret, 0);
	ret = __vcpu_set_reg(vcpu, ARM64_CORE_REG(regs.regs[10]), 0x1234);
	TEST_ASSERT_EQ(ret, 0);

	/* The first KVM_RUN sets VCPU_PKVM_FINALIZED. */
	pkvm_vcpu_setup_boot(vcpu, guest_finalize);
	pkvm_run_loop(vcpu, NULL);
	TEST_ASSERT_EQ(vcpu->run->exit_reason, KVM_EXIT_MMIO); /* the DONE ucall */

	ret = __vcpu_set_reg(vcpu, KVM_ARM64_SYS_REG(SYS_SCTLR_EL1), 0);
	TEST_ASSERT(ret == -1 && errno == EPERM, "non-CORE post-run: rc %d errno %d", ret, errno);
	ret = __vcpu_get_reg(vcpu, KVM_ARM64_SYS_REG(SYS_SCTLR_EL1), &val);
	TEST_ASSERT(ret == -1 && errno == EPERM,
		    "non-CORE get post-run: rc %d errno %d", ret, errno);

	ret = __vcpu_get_reg(vcpu, ARM64_CORE_REG(regs.pc), &val);
	TEST_ASSERT(ret == -1 && errno == EPERM, "CORE pc post-run: rc %d errno %d", ret, errno);
	ret = __vcpu_set_reg(vcpu, ARM64_CORE_REG(regs.regs[4]), 0);
	TEST_ASSERT(ret == -1 && errno == EPERM,
		    "CORE regs[4] post-run: rc %d errno %d", ret, errno);
	ksft_test_result_pass("ONE_REG gate\n");

	if (ONE_REG_HVC_ARGS) {
		/* The last exit was not a HYPERCALL. */
		ret = __vcpu_set_reg(vcpu, ARM64_CORE_REG(regs.regs[0]), 0);
		TEST_ASSERT(ret == -1 && errno == EBUSY,
			    "regs[0] post-run: rc %d errno %d", ret, errno);
		ret = __vcpu_get_reg(vcpu, ARM64_CORE_REG(regs.regs[3]), &val);
		TEST_ASSERT(ret == -1 && errno == EBUSY,
			    "regs[3] post-run: rc %d errno %d", ret, errno);
		ksft_test_result_pass("ONE_REG regs[0..3] EBUSY\n");
	} else {
		ksft_test_result_skip("ONE_REG regs[0..3] EBUSY: the host returns EPERM\n");
	}

	kvm_vm_free(vm);
}

/*
 * GET_REG_LIST is gated on SVE finalization (kvm_arm_vcpu_is_finalized()),
 * not on the vCPU having run.
 */
static void test_get_reg_list_gate(void)
{
	struct vm_shape shape = VM_SHAPE_DEFAULT;
	struct kvm_reg_list reg_list = { .n = 0 };
	struct kvm_vcpu *vcpu;
	struct kvm_vm *vm;
	int ret;

	shape.type = VM_TYPE_PROTECTED;

	vm = __vm_create(shape, 1, 0);
	vcpu = __vm_vcpu_add(vm, 0);
	ret = __vcpu_ioctl(vcpu, KVM_GET_REG_LIST, &reg_list);
	TEST_ASSERT(ret == -1 && errno == ENOEXEC, "uninitialized: rc %d errno %d", ret, errno);
	kvm_vm_free(vm);

	if (kvm_check_cap(KVM_CAP_ARM_SVE)) {
		vm = pkvm_vm_create(1, BIT(KVM_ARM_VCPU_SVE), &vcpu);

		reg_list.n = 0;
		ret = __vcpu_ioctl(vcpu, KVM_GET_REG_LIST, &reg_list);
		TEST_ASSERT(ret == -1 && errno == EPERM,
			    "SVE not finalized: rc %d errno %d", ret, errno);
		ksft_test_result_pass("GET_REG_LIST on an unfinalized SVE vCPU\n");
		kvm_vm_free(vm);
	} else {
		ksft_test_result_skip("GET_REG_LIST on an unfinalized SVE vCPU: SVE unavailable\n");
	}

	/* A non-SVE vCPU is finalized at VCPU_INIT, so the list is available pre-run. */
	vm = pkvm_vm_create(1, 0, &vcpu);
	free(vcpu_get_reg_list(vcpu));
	kvm_vm_free(vm);
}

/* kvm_arch_prepare_memory_region() rejects both flags on a protected VM. */
static void test_memslot_flags_rejected(void)
{
	struct kvm_vcpu *vcpu;
	struct kvm_vm *vm;
	void *hva;
	int ret;

	vm = pkvm_vm_create(1, 0, &vcpu);

	hva = mmap(NULL, vm->page_size, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
	TEST_ASSERT(hva != MAP_FAILED, "mmap failed: %d", errno);

	ret = __vm_set_user_memory_region2(vm, TEST_MEMSLOT, KVM_MEM_READONLY, TEST_GPA,
					   vm->page_size, hva, -1, 0);
	TEST_ASSERT(ret == -1 && errno == EPERM,
		    "read-only memslot on a protected VM: rc %d errno %d", ret, errno);
	ksft_test_result_pass("read-only memslot rejected at creation\n");

	ret = __vm_set_user_memory_region2(vm, TEST_MEMSLOT, KVM_MEM_LOG_DIRTY_PAGES, TEST_GPA,
					   vm->page_size, hva, -1, 0);
	TEST_ASSERT(ret == -1 && errno == EPERM,
		    "dirty-logging memslot on a protected VM: rc %d errno %d", ret, errno);

	vm_set_user_memory_region2(vm, TEST_MEMSLOT, 0, TEST_GPA, vm->page_size, hva, -1, 0);
	ret = __vm_set_user_memory_region2(vm, TEST_MEMSLOT, KVM_MEM_LOG_DIRTY_PAGES, TEST_GPA,
					   vm->page_size, hva, -1, 0);
	TEST_ASSERT(ret == -1 && errno == EPERM,
		    "dirty logging enabled on a protected VM: rc %d errno %d", ret, errno);
	ksft_test_result_pass("dirty logging rejected at creation and when enabled\n");

	munmap(hva, vm->page_size);
	kvm_vm_free(vm);
}

static void test_faulted_memslot_busy(const char *name)
{
	struct userspace_mem_region *region;
	struct kvm_vcpu *vcpu;
	struct kvm_vm *vm;
	size_t size;
	int ret;

	vm = pkvm_vm_create_with_one_vcpu(&vcpu, guest_touch_memory);
	vm_userspace_mem_region_add(vm, VM_MEM_SRC_ANONYMOUS, TEST_GPA, TEST_MEMSLOT,
				    TEST_PAGES, 0);
	virt_map(vm, TEST_GPA, TEST_GPA, TEST_PAGES);
	size = TEST_PAGES * vm->page_size;
	write_guest_global(vm, test_size, size);

	pkvm_run_loop(vcpu, NULL);

	region = memslot2region(vm, TEST_MEMSLOT);
	ret = __vm_set_user_memory_region2(vm, TEST_MEMSLOT, 0, TEST_GPA, 0,
					   region->host_mem, -1, 0);
	TEST_ASSERT(ret == -1 && errno == EBUSY,
		    "deleting a faulted-in memslot: rc %d errno %d", ret, errno);
	ret = __vm_set_user_memory_region2(vm, TEST_MEMSLOT, 0, TEST_GPA + size, size,
					   region->host_mem, -1, 0);
	TEST_ASSERT(ret == -1 && errno == EBUSY,
		    "moving a faulted-in memslot: rc %d errno %d", ret, errno);

	kvm_vm_free(vm);

	ksft_test_result_pass("%s\n", name);
}

/* The host pins and accounts a protected VM's memory until the VM is freed. */
static void test_memory_locked(enum vm_mem_backing_src_type src_type, const char *name)
{
	struct kvm_vcpu *vcpu;
	struct kvm_vm *vm;
	size_t locked;

	vm = pkvm_vm_create_with_one_vcpu(&vcpu, guest_touch_memory);
	vm_userspace_mem_region_add(vm, src_type, TEST_GPA, TEST_MEMSLOT, TEST_PAGES, 0);
	virt_map(vm, TEST_GPA, TEST_GPA, TEST_PAGES);
	write_guest_global(vm, test_size, TEST_PAGES * vm->page_size);

	pkvm_run_loop(vcpu, NULL);
	locked = pkvm_host_locked_vm();
	TEST_ASSERT(locked > TEST_PAGES * vm->page_size,
		    "guest memory not locked while the VM is alive: %zu bytes", locked);

	kvm_vm_free(vm);
	TEST_ASSERT_EQ(pkvm_host_locked_vm(), 0);

	ksft_test_result_pass("%s\n", name);
}

int main(void)
{
	const char *busy = "faulted-in memslot can't be deleted or moved";

	ksft_print_header();

	/* Without pKVM, the creation check is the only observable case. */
	if (!kvm_check_cap(KVM_CAP_ARM_PROTECTED_VM)) {
		ksft_set_plan(1);
		test_creation_requires_pkvm();
		ksft_finished();
	}

	ksft_set_plan(ARRAY_SIZE(allowed_caps) + 20);
	test_creation_requires_pkvm();
	test_vcpu_init_el1_32bit_rejected();
	test_vcpu_init_conditional_features();
	test_caps();
	test_one_reg_gate();
	test_get_reg_list_gate();
	ksft_test_result_pass("GET_REG_LIST gate\n");
	test_memslot_flags_rejected();
	if (FAULTED_MEMSLOT_BUSY)
		test_faulted_memslot_busy(busy);
	else
		ksft_test_result_skip("%s: the host returns EPERM\n", busy);

	test_memory_locked(VM_MEM_SRC_ANONYMOUS, "memory locked while running, anonymous memory");
	if (thp_configured())
		test_memory_locked(VM_MEM_SRC_ANONYMOUS_THP,
				   "memory locked while running, THP (best-effort)");
	else
		ksft_test_result_skip("memory locked while running, THP: not configured\n");

	ksft_finished();
}
