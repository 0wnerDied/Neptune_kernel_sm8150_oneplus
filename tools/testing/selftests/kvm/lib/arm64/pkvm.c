// SPDX-License-Identifier: GPL-2.0
/*
 * Protected-VM support for the arm64 KVM selftest library.
 *
 * Copyright (C) 2025 Google LLC
 * Author: Fuad Tabba <tabba@google.com>
 * Author: Will Deacon <will@kernel.org>
 */

#include <errno.h>
#include <linux/arm-smccc.h>
#include <linux/kernel.h>

#include <kvm_util.h>
#include <processor.h>
#include <ucall_common.h>

#include "pkvm.h"

#define PAGE_SIZE	MIN_PAGE_SIZE
#define PAGE_MASK	(~(u64)(PAGE_SIZE - 1))

/* Set in the guest's copy only, by pkvm_vm_create(). */
static gpa_t pkvm_ucall_pool_gpa;
static size_t pkvm_ucall_pool_size;
static gpa_t pkvm_ucall_mmio_gpa;

static gpa_t pkvm_idmap_gpa_val;

extern char pvm_entry_start[], pvm_entry_end[];

#define ASSERT_BOOT_ARGS_OFF(field, off)				\
	static_assert(offsetof(struct pvm_boot_args, field) == PVM_BOOT_ARGS_OFF_##off, #off)

ASSERT_BOOT_ARGS_OFF(jump_tgt, JUMP_TGT);
ASSERT_BOOT_ARGS_OFF(regs[0], X0);
ASSERT_BOOT_ARGS_OFF(regs[1], X1);
ASSERT_BOOT_ARGS_OFF(regs[2], X2);
ASSERT_BOOT_ARGS_OFF(regs[3], X3);
ASSERT_BOOT_ARGS_OFF(regs[4], X4);
ASSERT_BOOT_ARGS_OFF(regs[5], X5);
ASSERT_BOOT_ARGS_OFF(regs[6], X6);
ASSERT_BOOT_ARGS_OFF(regs[7], X7);
ASSERT_BOOT_ARGS_OFF(cpacr_el1, CPACR_EL1);
ASSERT_BOOT_ARGS_OFF(sctlr_el1, SCTLR_EL1);
ASSERT_BOOT_ARGS_OFF(tcr_el1, TCR_EL1);
ASSERT_BOOT_ARGS_OFF(mair_el1, MAIR_EL1);
ASSERT_BOOT_ARGS_OFF(ttbr0_el1, TTBR0_EL1);
ASSERT_BOOT_ARGS_OFF(vbar_el1, VBAR_EL1);
ASSERT_BOOT_ARGS_OFF(tpidr_el1, TPIDR_EL1);
ASSERT_BOOT_ARGS_OFF(sp_el1, SP_EL1);

unsigned long pkvm_hvc(u32 func, u64 arg0, u64 arg1, u64 arg2, unsigned long *a1)
{
	struct arm_smccc_res res;

	smccc_hvc(func, arg0, arg1, arg2, 0, 0, 0, 0, &res);
	if (a1)
		*a1 = res.a1;
	return res.a0;
}

void pkvm_guest_share_ucall_pool(void)
{
	gpa_t gpa, end = pkvm_ucall_pool_gpa + pkvm_ucall_pool_size;
	u32 share = ARM_SMCCC_VENDOR_HYP_KVM_MEM_SHARE_FUNC_ID;

	GUEST_ASSERT_EQ(pkvm_hvc(ARM_SMCCC_VENDOR_HYP_KVM_HYP_MEMINFO_FUNC_ID, 0, 0, 0, NULL),
			PAGE_SIZE);
	GUEST_ASSERT(!(pkvm_ucall_pool_gpa & ~PAGE_MASK));

	for (gpa = pkvm_ucall_pool_gpa; gpa < end; gpa += PAGE_SIZE)
		GUEST_ASSERT_EQ(pkvm_hvc(share, gpa, 0, 0, NULL), 0);
}

static void pkvm_guest_enroll_mmio_guard(void)
{
	GUEST_ASSERT_EQ(pkvm_hvc(ARM_SMCCC_VENDOR_HYP_KVM_MMIO_GUARD_INFO_FUNC_ID, 0, 0, 0, NULL),
			PAGE_SIZE);
	GUEST_ASSERT_EQ(pkvm_hvc(ARM_SMCCC_VENDOR_HYP_KVM_MMIO_GUARD_ENROLL_FUNC_ID, 0, 0, 0, NULL),
			0);
}

void pkvm_guest_map_ucall_mmio(void)
{
	u32 map = ARM_SMCCC_VENDOR_HYP_KVM_MMIO_GUARD_MAP_FUNC_ID;

	GUEST_ASSERT_EQ(pkvm_hvc(map, pkvm_ucall_mmio_gpa, 0, 0, NULL), 0);
}

void pkvm_guest_init(void)
{
	pkvm_guest_share_ucall_pool();
	pkvm_guest_enroll_mmio_guard();
	pkvm_guest_map_ucall_mmio();
}

struct kvm_vm *pkvm_vm_create(unsigned int nr_vcpus, u32 features, struct kvm_vcpu *vcpus[])
{
	struct vm_shape shape = VM_SHAPE_DEFAULT;
	struct kvm_vm *vm;
	gpa_t idmap_gpa;
	unsigned int i;

	TEST_ASSERT(pvm_entry_end - pvm_entry_start +
		    nr_vcpus * sizeof(struct pvm_boot_args) <= PAGE_SIZE,
		    "trampoline and %u boot-args blocks overflow the idmap page", nr_vcpus);

	shape.type = VM_TYPE_PROTECTED;
	vm = __vm_create(shape, nr_vcpus, 0);

	for (i = 0; i < nr_vcpus; i++) {
		struct kvm_vcpu_init init;

		kvm_get_default_vcpu_target(vm, &init);
		init.features[0] |= features | BIT(KVM_ARM_VCPU_PSCI_0_2);
		if (i > 0)
			init.features[0] |= BIT(KVM_ARM_VCPU_POWER_OFF);

		vcpus[i] = aarch64_vcpu_add(vm, i, &init, NULL);
	}
	kvm_arch_vm_finalize_vcpus(vm);

	/* The trampoline turns the MMU on, so it runs from an identity-mapped page. */
	idmap_gpa = vm_compute_max_gfn(vm) * vm->page_size;
	pkvm_idmap_gpa_val = idmap_gpa;
	vm_userspace_mem_region_add(vm, VM_MEM_SRC_ANONYMOUS, idmap_gpa, PKVM_IDMAP_MEMSLOT, 1, 0);
	memcpy(addr_gpa2hva(vm, idmap_gpa), pvm_entry_start, pvm_entry_end - pvm_entry_start);
	virt_map(vm, idmap_gpa, idmap_gpa, 1);

	vm_init_descriptor_tables(vm);
	for (i = 0; i < nr_vcpus; i++) {
		vcpu_set_reg(vcpus[i], ARM64_CORE_REG(regs.pc), idmap_gpa);
		vcpu_init_descriptor_tables(vcpus[i]);
	}

	write_guest_global(vm, pkvm_ucall_pool_gpa, get_ucall_pool_gpa(vm));
	write_guest_global(vm, pkvm_ucall_pool_size, get_ucall_pool_size(vm));
	write_guest_global(vm, pkvm_ucall_mmio_gpa, get_ucall_mmio_gpa(vm));

	return vm;
}

/* Every block must be written before the primary's first run donates the page. */
static gpa_t pkvm_boot_args_gpa(struct kvm_vcpu *vcpu)
{
	struct kvm_vm *vm = vcpu->vm;

	return pkvm_idmap_gpa_val + vm->page_size - (vcpu->id + 1) * sizeof(struct pvm_boot_args);
}

static void pkvm_snapshot_boot_args(struct kvm_vcpu *vcpu, void *guest_code)
{
	struct pvm_boot_args *args = addr_gpa2hva(vcpu->vm, pkvm_boot_args_gpa(vcpu));
	int i;

	for (i = 0; i < ARRAY_SIZE(args->regs); i++)
		args->regs[i] = vcpu_get_reg(vcpu, ARM64_CORE_REG(regs.regs[i]));

	args->jump_tgt  = (u64)guest_code;
	args->cpacr_el1 = vcpu_get_reg(vcpu, KVM_ARM64_SYS_REG(SYS_CPACR_EL1));
	args->sctlr_el1 = vcpu_get_reg(vcpu, KVM_ARM64_SYS_REG(SYS_SCTLR_EL1));
	args->tcr_el1   = vcpu_get_reg(vcpu, KVM_ARM64_SYS_REG(SYS_TCR_EL1));
	args->mair_el1  = vcpu_get_reg(vcpu, KVM_ARM64_SYS_REG(SYS_MAIR_EL1));
	args->ttbr0_el1 = vcpu_get_reg(vcpu, KVM_ARM64_SYS_REG(SYS_TTBR0_EL1));
	args->vbar_el1  = vcpu_get_reg(vcpu, KVM_ARM64_SYS_REG(SYS_VBAR_EL1));
	args->tpidr_el1 = vcpu_get_reg(vcpu, KVM_ARM64_SYS_REG(SYS_TPIDR_EL1));
	args->sp_el1    = vcpu_get_reg(vcpu, ARM64_CORE_REG(sp_el1));
}

void pkvm_vcpu_setup_boot(struct kvm_vcpu *vcpu, void *guest_code)
{
	pkvm_snapshot_boot_args(vcpu, guest_code);
	vcpu_set_reg(vcpu, ARM64_CORE_REG(regs.regs[0]), pkvm_boot_args_gpa(vcpu));
}

gpa_t pkvm_vcpu_setup_boot_secondary(struct kvm_vcpu *vcpu, void *guest_code)
{
	int ret;

	pkvm_snapshot_boot_args(vcpu, guest_code);

	/*
	 * Create the hyp vCPU so a guest CPU_ON can resolve its MPIDR. KVM_RUN on a
	 * powered-off vCPU blocks, but with immediate_exit set it returns once the
	 * hyp vCPU exists.
	 */
	vcpu->run->immediate_exit = 1;
	ret = __vcpu_run(vcpu);
	vcpu->run->immediate_exit = 0;
	TEST_ASSERT(ret == -1 && errno == EINTR,
		    "secondary hyp-vCPU registration: rc %d errno %d", ret, errno);

	return pkvm_boot_args_gpa(vcpu);
}

gpa_t pkvm_idmap_gpa(void)
{
	return pkvm_idmap_gpa_val;
}

struct kvm_vm *pkvm_vm_create_with_one_vcpu(struct kvm_vcpu **vcpu, void *guest_code)
{
	struct kvm_vm *vm = pkvm_vm_create(1, 0, vcpu);

	pkvm_vcpu_setup_boot(*vcpu, guest_code);
	return vm;
}

void pkvm_run_loop(struct kvm_vcpu *vcpu, void (*on_sync)(struct kvm_vm *vm, struct ucall *uc))
{
	struct kvm_vm *vm = vcpu->vm;
	bool done = false;
	struct ucall uc;

	while (!done) {
		u64 cmd;

		vcpu_run(vcpu);

		switch (cmd = get_ucall(vcpu, &uc)) {
		case UCALL_SYNC:
			if (on_sync)
				on_sync(vm, &uc);
			break;
		case UCALL_DONE:
			done = true;
			break;
		case UCALL_ABORT:
			REPORT_GUEST_ASSERT(uc);
			break;
		case UCALL_PRINTF:
			REPORT_GUEST_PRINTF(uc);
			break;
		default:
			TEST_FAIL("Unexpected guest exit: ucall %lu, arg %lu", cmd, uc.args[1]);
		}
	}
}

/* Bytes the current process has locked, per RLIMIT_MLOCK accounting. */
size_t pkvm_host_locked_vm(void)
{
	size_t size = 0, locked_kb = 0;
	char *line = NULL;
	FILE *f;

	f = fopen("/proc/self/status", "r");
	TEST_ASSERT(f, "fopen /proc/self/status");

	while (getline(&line, &size, f) > 0) {
		if (sscanf(line, "VmLck:\t%lu kB", &locked_kb) == 1)
			break;
	}
	free(line);
	fclose(f);

	return locked_kb << 10;
}
