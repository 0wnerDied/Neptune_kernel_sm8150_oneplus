// SPDX-License-Identifier: GPL-2.0
/*
 * pkvm_psci - protected-VM PSCI: VERSION, FEATURES, AFFINITY_INFO, CPU_ON and
 * its error returns, SYSTEM_OFF, SYSTEM_RESET and SYSTEM_RESET2, the
 * host-forged RUNNABLE rejections, and CPU_ON racing CPU_OFF and another
 * CPU_ON.
 *
 * Copyright (C) 2025 Google LLC
 * Author: Fuad Tabba <tabba@google.com>
 */

#include <pthread.h>

#include <linux/bitfield.h>
#include <linux/psci.h>
#include <asm/barrier.h>
#include <asm/cputype.h>

#include <arch_timer.h>
#include <kvm_util.h>
#include <processor.h>
#include <test_util.h>

#include "pkvm.h"

#define MAX_VCPUS	3

/* A well-formed MPIDR with no matching vCPU. */
#define BOGUS_MPIDR	0xf

/* Without PSCI_0_2 the host handles CPU_ON as PSCI 0.1 and never wakes the target. */
#define VM_FEATURES	BIT(KVM_ARM_VCPU_PSCI_0_2)

/* The primary's GUEST_SYNC: the host runs the secondary, then resumes the primary. */
#define SYNC_RUN_SECONDARY	1

#define STRESS_BOOTS	50
#define ALT_BOOTS	50
#define HANDSHAKE_CYCLES	50
#define RACE_ROUNDS	10

#define WAIT_MS		30000

/* An identity-mapped page for the boot context the primary writes. */
#define ALT_MEMSLOT	(PKVM_IDMAP_MEMSLOT + 1)
#define ALT_CTX		BIT_ULL(30)

/*
 * Enable once the host answers a protected guest's AFFINITY_INFO, as upstream
 * 9d4ec80be2eb4 ("KVM: arm64: Handle PSCI calls for protected VMs at EL2") does.
 * Until then EL2 answers it, with ON_PENDING for a CPU_ON target not yet run.
 */
#define AFFINITY_INFO_HOST_HANDLED	true

/*
 * Enable once the host refuses to power on a vCPU that EL2 holds off, as upstream
 * 25d726dddc237 ("KVM: arm64: Reject host power-on of a vCPU that EL2 holds
 * powered off") does. Until then a forged RUNNABLE fails at the run gate.
 */
#define FORGED_POWER_ON_REFUSED		true

/* Set in the guest's copy by the host before the first run. */
static u64 boot_entry;
static u64 vcpu_mpidr[MAX_VCPUS];
static u64 vcpu_ctx[MAX_VCPUS];

static u32 boots;
static u64 expected_ctx;
static u64 booted_ctx;
static bool booted_alt_entry;
static u32 go_off;

static u32 race_ready;
static u32 race_go;
static u32 race_done;
static unsigned long race_ret[2];

#define wait_until(cond)							\
do {										\
	u64 __end = timer_get_cntct(VIRTUAL) + msec_to_cycles(WAIT_MS);	\
										\
	while (!(cond))								\
		__GUEST_ASSERT(timer_get_cntct(VIRTUAL) < __end,		\
			       "timed out waiting for %s", #cond);		\
} while (0)

static unsigned long __cpu_on(u64 mpidr, u64 entry, u64 ctx)
{
	return pkvm_hvc(PSCI_0_2_FN64_CPU_ON, mpidr, entry, ctx, NULL);
}

static unsigned long cpu_on(int id)
{
	return __cpu_on(vcpu_mpidr[id], boot_entry, vcpu_ctx[id]);
}

static unsigned long affinity_info(int id)
{
	return pkvm_hvc(PSCI_0_2_FN64_AFFINITY_INFO, vcpu_mpidr[id], 0, 0, NULL);
}

static void cpu_off(void)
{
	pkvm_hvc(PSCI_0_2_FN_CPU_OFF, 0, 0, 0, NULL);
	GUEST_ASSERT(0);
}

static void guest_primary(void)
{
	pkvm_guest_init();

	GUEST_ASSERT_EQ(pkvm_hvc(PSCI_0_2_FN_PSCI_VERSION, 0, 0, 0, NULL), PSCI_VERSION(1, 1));
	GUEST_ASSERT_EQ(pkvm_hvc(PSCI_1_0_FN_PSCI_FEATURES, PSCI_0_2_FN64_CPU_ON, 0, 0, NULL),
			PSCI_RET_SUCCESS);
	GUEST_ASSERT_EQ(pkvm_hvc(PSCI_1_0_FN_PSCI_FEATURES, PSCI_0_2_FN_MIGRATE, 0, 0, NULL),
			PSCI_RET_NOT_SUPPORTED);

	GUEST_ASSERT_EQ(affinity_info(1), PSCI_0_2_AFFINITY_LEVEL_OFF);
	GUEST_ASSERT_EQ(cpu_on(1), PSCI_RET_SUCCESS);

	/* The host hasn't run the secondary yet, so EL2 holds it ON_PENDING. */
	if (AFFINITY_INFO_HOST_HANDLED)
		GUEST_ASSERT_EQ(affinity_info(1), PSCI_0_2_AFFINITY_LEVEL_ON);
	else
		GUEST_ASSERT_EQ(affinity_info(1), PSCI_0_2_AFFINITY_LEVEL_ON_PENDING);
	GUEST_ASSERT_EQ(cpu_on(1), PSCI_RET_ON_PENDING);

	GUEST_SYNC(SYNC_RUN_SECONDARY);

	GUEST_ASSERT_EQ(affinity_info(1), PSCI_0_2_AFFINITY_LEVEL_ON);
	GUEST_ASSERT_EQ(cpu_on(1), PSCI_RET_ALREADY_ON);

	GUEST_ASSERT_EQ(__cpu_on(BOGUS_MPIDR, boot_entry, 0), PSCI_RET_INVALID_PARAMS);

	GUEST_DONE();
}

/* The primary's pkvm_guest_init() set up ucall for the whole VM. */
static void guest_secondary(void)
{
	GUEST_DONE();
}

static void guest_cpu_on_unregistered(void)
{
	pkvm_guest_init();
	GUEST_ASSERT_EQ(cpu_on(1), PSCI_RET_INVALID_PARAMS);
	GUEST_DONE();
}

static void guest_boot_and_done(void)
{
	pkvm_guest_init();
	GUEST_DONE();
}

static void guest_system_off(void)
{
	pkvm_hvc(PSCI_0_2_FN_SYSTEM_OFF, 0, 0, 0, NULL);
	GUEST_ASSERT(0);
}

static void guest_system_reset(void)
{
	pkvm_hvc(PSCI_0_2_FN_SYSTEM_RESET, 0, 0, 0, NULL);
	GUEST_ASSERT(0);
}

static void guest_system_reset2_smc32(void)
{
	pkvm_hvc(PSCI_1_1_FN_SYSTEM_RESET2, PSCI_1_1_RESET_TYPE_SYSTEM_WARM_RESET, 0, 0, NULL);
	GUEST_ASSERT(0);
}

static void guest_system_reset2_smc64(void)
{
	pkvm_hvc(PSCI_1_1_FN64_SYSTEM_RESET2, PSCI_1_1_RESET_TYPE_SYSTEM_WARM_RESET, 0, 0, NULL);
	GUEST_ASSERT(0);
}

static void guest_stress_primary(void)
{
	unsigned long successes = 0, rollbacks = 0;

	pkvm_guest_init();
	while (READ_ONCE(boots) < STRESS_BOOTS) {
		unsigned long ret = cpu_on(1);

		__GUEST_ASSERT(ret == PSCI_RET_SUCCESS || ret == PSCI_RET_ALREADY_ON ||
			       ret == PSCI_RET_ON_PENDING || ret == PSCI_RET_INTERNAL_FAILURE,
			       "CPU_ON 0x%lx", ret);
		successes += ret == PSCI_RET_SUCCESS;
		rollbacks += ret == PSCI_RET_INTERNAL_FAILURE;
	}

	/*
	 * SUCCESS means the secondary ran. The last boot has landed and the
	 * secondary stays on after it, so no CPU_ON and no boot is in flight.
	 */
	GUEST_ASSERT_EQ(successes, STRESS_BOOTS);
	GUEST_SYNC(rollbacks);
	GUEST_DONE();
}

static void guest_stress_secondary(void)
{
	u32 k = READ_ONCE(boots) + 1;

	WRITE_ONCE(boots, k);
	if (k == STRESS_BOOTS)
		GUEST_DONE();
	cpu_off();
}

static void alt_boot(u64 ctx)
{
	bool alt_entry = read_sysreg(tpidrro_el0) == PVM_ENTRY_ALT_TAG;
	u32 k = READ_ONCE(boots) + 1;

	/* A later boot through the first entry must not see the tag. */
	write_sysreg(0, tpidrro_el0);

	GUEST_ASSERT_EQ(ctx, READ_ONCE(expected_ctx));
	WRITE_ONCE(booted_ctx, ctx);
	WRITE_ONCE(booted_alt_entry, alt_entry);
	/* Publishes booted_*, and the primary changes expected_ctx only once it sees this. */
	smp_store_release(&boots, k);
	if (k == ALT_BOOTS)
		GUEST_DONE();
	cpu_off();
}

static void guest_alt_secondary_host_ctx(void)
{
	alt_boot(vcpu_ctx[1]);
}

static void guest_alt_secondary_guest_ctx(void)
{
	alt_boot(ALT_CTX);
}

static void clean_to_poc(void *p, size_t size)
{
	u64 line = 4UL << SYS_FIELD_GET(CTR_EL0, DminLine, read_sysreg(ctr_el0));
	u64 addr;

	for (addr = (u64)p & ~(line - 1); addr < (u64)p + size; addr += line)
		asm volatile("dc cvac, %0" : : "r"(addr) : "memory");
	dsb(sy);
}

static void guest_alt_primary(void)
{
	struct pvm_boot_args *alt = (struct pvm_boot_args *)ALT_CTX;
	unsigned long ret, rollbacks = 0;
	bool alt_entry = true;
	u64 entry, ctx;
	u32 k;

	pkvm_guest_init();

	/* The trampoline reads the context with the MMU off. */
	*alt = *(struct pvm_boot_args *)vcpu_ctx[1];
	alt->jump_tgt = (u64)guest_alt_secondary_guest_ctx;
	clean_to_poc(alt, sizeof(*alt));

	for (k = 1; k <= ALT_BOOTS; k++) {
		/*
		 * Until the secondary is OFF at EL2, CPU_ON returns ALREADY_ON, and
		 * until the host has also powered it off, a rollback's INTERNAL_FAILURE.
		 */
		do {
			alt_entry = !alt_entry;
			entry = alt_entry ? boot_entry + PVM_ENTRY_ALT_OFF : boot_entry;
			ctx = alt_entry ? ALT_CTX : vcpu_ctx[1];
			WRITE_ONCE(expected_ctx, ctx);
			ret = __cpu_on(vcpu_mpidr[1], entry, ctx);
			__GUEST_ASSERT(ret == PSCI_RET_SUCCESS || ret == PSCI_RET_ALREADY_ON ||
				       ret == PSCI_RET_INTERNAL_FAILURE, "CPU_ON 0x%lx", ret);
			rollbacks += ret == PSCI_RET_INTERNAL_FAILURE;
		} while (ret != PSCI_RET_SUCCESS);

		/* Only the primary powers the secondary on, so no other boot is in flight. */
		wait_until(smp_load_acquire(&boots) >= k);
		GUEST_ASSERT_EQ(READ_ONCE(boots), k);
		GUEST_ASSERT_EQ(READ_ONCE(booted_ctx), ctx);
		GUEST_ASSERT_EQ(READ_ONCE(booted_alt_entry), alt_entry);
	}

	GUEST_SYNC(rollbacks);
	GUEST_DONE();
}

static void guest_handshake_secondary(void)
{
	u32 k = READ_ONCE(boots) + 1;

	/* EL2 set this vCPU ON first, so AFFINITY_INFO after the primary's acquire sees ON. */
	smp_store_release(&boots, k);
	if (k > HANDSHAKE_CYCLES)
		GUEST_DONE();
	wait_until(READ_ONCE(go_off) == k);
	cpu_off();
}

/* The secondary is OFF at EL2 here, so only a rollback can fail the call. */
static unsigned long cpu_on_until_success(void)
{
	unsigned long ret, rollbacks = 0;

	while ((ret = cpu_on(1)) != PSCI_RET_SUCCESS) {
		__GUEST_ASSERT(ret == PSCI_RET_INTERNAL_FAILURE, "CPU_ON 0x%lx", ret);
		rollbacks++;
	}
	return rollbacks;
}

/* The secondary is ON until it has called CPU_OFF. */
static bool is_off(int id)
{
	unsigned long ret = affinity_info(id);

	__GUEST_ASSERT(ret == PSCI_0_2_AFFINITY_LEVEL_ON || ret == PSCI_0_2_AFFINITY_LEVEL_OFF,
		       "AFFINITY_INFO 0x%lx", ret);
	return ret == PSCI_0_2_AFFINITY_LEVEL_OFF;
}

static void guest_handshake_primary(void)
{
	unsigned long rollbacks = 0;
	u32 k;

	pkvm_guest_init();

	for (k = 1; k <= HANDSHAKE_CYCLES; k++) {
		rollbacks += cpu_on_until_success();

		/* The secondary has booted and waits for go_off, so it is still ON. */
		wait_until(smp_load_acquire(&boots) >= k);
		GUEST_ASSERT_EQ(affinity_info(1), PSCI_0_2_AFFINITY_LEVEL_ON);

		WRITE_ONCE(go_off, k);

		/* It is OFF and only the primary powers it on, so no boot is in flight. */
		wait_until(is_off(1));
		GUEST_ASSERT_EQ(READ_ONCE(boots), k);
	}

	/* One more boot lets the secondary finish instead of powering off. */
	rollbacks += cpu_on_until_success();
	GUEST_SYNC(rollbacks);
	GUEST_DONE();
}

static void guest_race_caller(void)
{
	WRITE_ONCE(race_ready, 1);
	wait_until(READ_ONCE(race_go));
	race_ret[1] = cpu_on(2);
	/* Publishes race_ret[1] to the primary. */
	smp_store_release(&race_done, 1);
	GUEST_DONE();
}

/* No CPU_OFF: a target that powered off would let the loser win too. */
static void guest_race_target(void)
{
	WRITE_ONCE(boots, READ_ONCE(boots) + 1);
	GUEST_DONE();
}

static void guest_race_primary(void)
{
	unsigned long loser;
	int winner;

	pkvm_guest_init();

	/* vCPU 1 has never been on, and the primary is its only caller. */
	GUEST_ASSERT_EQ(cpu_on(1), PSCI_RET_SUCCESS);
	wait_until(READ_ONCE(race_ready));

	WRITE_ONCE(race_go, 1);
	race_ret[0] = cpu_on(2);

	/* Both callers have returned, and vCPU 2 has booted and stays on. */
	wait_until(smp_load_acquire(&race_done));
	wait_until(READ_ONCE(boots));
	GUEST_ASSERT_EQ(READ_ONCE(boots), 1);

	winner = race_ret[0] == PSCI_RET_SUCCESS ? 0 : 1;
	loser = race_ret[!winner];
	GUEST_ASSERT_EQ(race_ret[winner], PSCI_RET_SUCCESS);
	__GUEST_ASSERT(loser == PSCI_RET_ON_PENDING || loser == PSCI_RET_ALREADY_ON,
		       "losing CPU_ON 0x%lx", loser);

	GUEST_SYNC(loser);
	GUEST_DONE();
}

static struct kvm_vcpu *secondary_vcpu;
static u64 sync_arg;

static void run_secondary_on_sync(struct kvm_vm *vm, struct ucall *uc)
{
	if (uc->args[1] == SYNC_RUN_SECONDARY)
		pkvm_run_loop(secondary_vcpu, NULL);
}

static void wire_target(struct kvm_vm *vm, struct kvm_vcpu *vcpu)
{
	u64 mpidr = vcpu_get_reg(vcpu, KVM_ARM64_SYS_REG(SYS_MPIDR_EL1));

	write_guest_global(vm, vcpu_mpidr[vcpu->id], mpidr & MPIDR_HWID_BITMASK);
	write_guest_global(vm, boot_entry, pkvm_idmap_gpa());
}

static void wire_secondary(struct kvm_vm *vm, struct kvm_vcpu *vcpu, void *guest_code)
{
	gpa_t ctx;

	wire_target(vm, vcpu);
	ctx = pkvm_vcpu_setup_boot_secondary(vcpu, guest_code);
	write_guest_global(vm, vcpu_ctx[vcpu->id], ctx);
}

static void test_protocol(void)
{
	struct kvm_vcpu *vcpus[2];
	struct kvm_vm *vm;

	vm = pkvm_vm_create(2, VM_FEATURES, vcpus);
	secondary_vcpu = vcpus[1];

	pkvm_vcpu_setup_boot(vcpus[0], guest_primary);
	wire_secondary(vm, vcpus[1], guest_secondary);

	pkvm_run_loop(vcpus[0], run_secondary_on_sync);

	kvm_vm_free(vm);
}

/* vCPU 1 exists but never runs, so EL2 never creates its hyp vCPU. */
static void test_cpu_on_unregistered(void)
{
	struct kvm_vcpu *vcpus[2];
	struct kvm_vm *vm;

	vm = pkvm_vm_create(2, VM_FEATURES, vcpus);

	pkvm_vcpu_setup_boot(vcpus[0], guest_cpu_on_unregistered);
	wire_target(vm, vcpus[1]);

	pkvm_run_loop(vcpus[0], NULL);

	kvm_vm_free(vm);
}

static void assert_system_event(void *guest_code, u32 type, u64 flags)
{
	struct kvm_vcpu *vcpu;
	struct kvm_run *run;
	struct kvm_vm *vm;

	vm = pkvm_vm_create(1, VM_FEATURES, &vcpu);
	pkvm_vcpu_setup_boot(vcpu, guest_code);

	run = vcpu->run;
	vcpu_run(vcpu);

	TEST_ASSERT_KVM_EXIT_REASON(vcpu, KVM_EXIT_SYSTEM_EVENT);
	TEST_ASSERT_EQ(run->system_event.type, type);
	TEST_ASSERT_EQ(run->system_event.data[0], flags);

	kvm_vm_free(vm);
}

/* Only one vCPU may be RUNNABLE when EL2 creates its hyp vCPU: the primary. */
static void assert_second_runnable_rejected(struct kvm_vcpu *vcpu)
{
	int ret = _vcpu_run(vcpu);

	TEST_ASSERT(ret == -1 && errno == EINVAL,
		    "second RUNNABLE vCPU: expected -1/EINVAL, got %d/%d", ret, errno);
}

static void test_forged_runnable(void)
{
	struct kvm_mp_state mps = { .mp_state = KVM_MP_STATE_RUNNABLE };
	struct kvm_vcpu *vcpus[2];
	struct kvm_vm *vm;

	vm = pkvm_vm_create(2, VM_FEATURES, vcpus);
	pkvm_vcpu_setup_boot(vcpus[0], guest_boot_and_done);
	pkvm_run_loop(vcpus[0], NULL);

	vcpu_mp_state_set(vcpus[1], &mps);
	assert_second_runnable_rejected(vcpus[1]);

	kvm_vm_free(vm);
}

static void test_second_primary(void)
{
	struct kvm_vcpu *vcpus[2];
	struct kvm_vcpu_init init;
	struct kvm_vm *vm;

	vm = pkvm_vm_create(2, VM_FEATURES, vcpus);
	pkvm_vcpu_setup_boot(vcpus[0], guest_boot_and_done);
	pkvm_run_loop(vcpus[0], NULL);

	/* Re-INIT without POWER_OFF also leaves the vCPU RUNNABLE. */
	kvm_get_default_vcpu_target(vm, &init);
	init.features[0] |= VM_FEATURES;
	vcpu_ioctl(vcpus[1], KVM_ARM_VCPU_INIT, &init);
	assert_second_runnable_rejected(vcpus[1]);

	kvm_vm_free(vm);
}

/*
 * Once EL2 holds a secondary's hyp vCPU OFF, forging its mp_state to RUNNABLE
 * fails at entry, not at creation. With FORGED_POWER_ON_REFUSED the host refuses
 * the forge itself, and a forged SUSPENDED too.
 */
static void test_run_gate_off(void)
{
	struct kvm_mp_state mps = { .mp_state = KVM_MP_STATE_RUNNABLE };
	struct kvm_vcpu *vcpus[2];
	struct kvm_run *run;
	struct kvm_vm *vm;
	int ret;

	vm = pkvm_vm_create(2, VM_FEATURES, vcpus);

	pkvm_vcpu_setup_boot_secondary(vcpus[1], guest_boot_and_done);

	if (FORGED_POWER_ON_REFUSED) {
		ret = __vcpu_ioctl(vcpus[1], KVM_SET_MP_STATE, &mps);
		TEST_ASSERT(ret == -1 && errno == EPERM,
			    "forged RUNNABLE: expected -1/EPERM, got %d/%d", ret, errno);
		mps.mp_state = KVM_MP_STATE_SUSPENDED;
		ret = __vcpu_ioctl(vcpus[1], KVM_SET_MP_STATE, &mps);
		TEST_ASSERT(ret == -1 && errno == EPERM,
			    "forged SUSPENDED: expected -1/EPERM, got %d/%d", ret, errno);
	} else {
		vcpu_mp_state_set(vcpus[1], &mps);

		run = vcpus[1]->run;
		ret = _vcpu_run(vcpus[1]);
		TEST_ASSERT(ret == -1 && errno == EINVAL && run->exit_reason == KVM_EXIT_FAIL_ENTRY,
			    "run-gate: expected -1/EINVAL/FAIL_ENTRY, got %d/%d/%u",
			    ret, errno, run->exit_reason);
	}

	kvm_vm_free(vm);
}

static void *vcpu_thread(void *vcpu)
{
	pkvm_run_loop(vcpu, NULL);
	return NULL;
}

static void record_sync(struct kvm_vm *vm, struct ucall *uc)
{
	sync_arg = uc->args[1];
}

/*
 * The secondary runs on its own thread, so a CPU_ON can land after EL2 has
 * marked it OFF but before the host has, which EL2 rolls back as INTERNAL_FAILURE.
 */
static void run_threaded(struct kvm_vcpu *vcpus[])
{
	pthread_t thread;

	pthread_create(&thread, NULL, vcpu_thread, vcpus[1]);
	pkvm_run_loop(vcpus[0], record_sync);
	pthread_join(thread, NULL);
}

static void test_stress(void)
{
	struct kvm_vcpu *vcpus[2];
	struct kvm_vm *vm;

	vm = pkvm_vm_create(2, VM_FEATURES, vcpus);

	pkvm_vcpu_setup_boot(vcpus[0], guest_stress_primary);
	wire_secondary(vm, vcpus[1], guest_stress_secondary);

	run_threaded(vcpus);

	kvm_vm_free(vm);
}

static void test_alternating_ctx(void)
{
	struct kvm_vcpu *vcpus[2];
	struct kvm_vm *vm;

	vm = pkvm_vm_create(2, VM_FEATURES, vcpus);
	vm_userspace_mem_region_add(vm, VM_MEM_SRC_ANONYMOUS, ALT_CTX, ALT_MEMSLOT, 1, 0);
	virt_map(vm, ALT_CTX, ALT_CTX, 1);

	pkvm_vcpu_setup_boot(vcpus[0], guest_alt_primary);
	wire_secondary(vm, vcpus[1], guest_alt_secondary_host_ctx);

	run_threaded(vcpus);

	kvm_vm_free(vm);
}

static void test_handshake(void)
{
	struct kvm_vcpu *vcpus[2];
	struct kvm_vm *vm;

	vm = pkvm_vm_create(2, VM_FEATURES, vcpus);

	pkvm_vcpu_setup_boot(vcpus[0], guest_handshake_primary);
	wire_secondary(vm, vcpus[1], guest_handshake_secondary);

	run_threaded(vcpus);

	kvm_vm_free(vm);
}

/* Returns the rounds whose loser got ON_PENDING, its CPU_ON overlapping the winner's. */
static int test_concurrent_cpu_on(void)
{
	int i, on_pending = 0;

	for (i = 0; i < RACE_ROUNDS; i++) {
		struct kvm_vcpu *vcpus[3];
		pthread_t target;
		struct kvm_vm *vm;

		vm = pkvm_vm_create(3, VM_FEATURES, vcpus);

		pkvm_vcpu_setup_boot(vcpus[0], guest_race_primary);
		wire_secondary(vm, vcpus[1], guest_race_caller);
		wire_secondary(vm, vcpus[2], guest_race_target);

		pthread_create(&target, NULL, vcpu_thread, vcpus[2]);
		run_threaded(vcpus);
		pthread_join(target, NULL);

		kvm_vm_free(vm);

		on_pending += sync_arg == PSCI_RET_ON_PENDING;
	}

	return on_pending;
}

int main(void)
{
	int on_pending;

	TEST_REQUIRE(kvm_check_cap(KVM_CAP_ARM_PROTECTED_VM));

	ksft_print_header();
	ksft_set_plan(13);

	test_protocol();
	ksft_test_result_pass("PSCI protocol and CPU_ON boot\n");
	test_cpu_on_unregistered();
	ksft_test_result_pass("CPU_ON of a vCPU with no hyp vCPU\n");
	assert_system_event(guest_system_off, KVM_SYSTEM_EVENT_SHUTDOWN, 0);
	ksft_test_result_pass("SYSTEM_OFF\n");
	assert_system_event(guest_system_reset, KVM_SYSTEM_EVENT_RESET, 0);
	ksft_test_result_pass("SYSTEM_RESET\n");
	assert_system_event(guest_system_reset2_smc32, KVM_SYSTEM_EVENT_RESET,
			    KVM_SYSTEM_EVENT_RESET_FLAG_PSCI_RESET2);
	ksft_test_result_pass("SYSTEM_RESET2 (SMC32)\n");
	assert_system_event(guest_system_reset2_smc64, KVM_SYSTEM_EVENT_RESET,
			    KVM_SYSTEM_EVENT_RESET_FLAG_PSCI_RESET2);
	ksft_test_result_pass("SYSTEM_RESET2 (SMC64)\n");
	test_forged_runnable();
	ksft_test_result_pass("forged RUNNABLE rejected at hyp vCPU creation\n");
	test_second_primary();
	ksft_test_result_pass("second RUNNABLE vCPU rejected\n");
	test_run_gate_off();
	if (FORGED_POWER_ON_REFUSED)
		ksft_test_result_pass("forged RUNNABLE and SUSPENDED of an OFF vCPU rejected\n");
	else
		ksft_test_result_pass("forged RUNNABLE rejected at the run gate\n");
	test_stress();
	ksft_test_result_pass("CPU_ON/CPU_OFF race: %lu rollbacks in %d boots\n",
			      sync_arg, STRESS_BOOTS);
	test_alternating_ctx();
	ksft_test_result_pass("CPU_ON alternating entry and context: %lu rollbacks in %d boots\n",
			      sync_arg, ALT_BOOTS);
	test_handshake();
	ksft_test_result_pass("CPU_OFF/CPU_ON handshake: %lu rollbacks in %d cycles\n",
			      sync_arg, HANDSHAKE_CYCLES);
	on_pending = test_concurrent_cpu_on();
	ksft_test_result_pass("concurrent CPU_ON: one winner in %d rounds, %d ON_PENDING losers\n",
			      RACE_ROUNDS, on_pending);

	ksft_finished();
}
