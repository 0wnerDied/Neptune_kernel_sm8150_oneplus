// SPDX-License-Identifier: GPL-2.0
/*
 * pkvm_vcpu_regs - vCPU register state in pKVM: what a guest writes to its
 * registers is what the guest and the host later read back.
 *
 * Copyright (C) 2026 Google LLC
 * Author: Fuad Tabba <tabba@google.com>
 */

#include <errno.h>
#include <sched.h>
#include <linux/arm-smccc.h>

#include <kvm_util.h>
#include <processor.h>
#include <test_util.h>

#include "pkvm.h"

/* Accesses to this unbacked IPA exit to the VMM as MMIO. */
#define MMIO_IPA	BIT_ULL(31)
#define MMIO_READ_VAL	0x0123456789abcdefUL

/* One fresh page per stage-2 fault. */
#define FAULT_MEMSLOT	(PKVM_IDMAP_MEMSLOT + 1)
#define FAULT_GPA	BIT_ULL(30)

#define NR_EXITS	64

enum exit_kind {
	EXIT_MMIO_WRITE,
	EXIT_MMIO_READ,
	EXIT_HVC,
	EXIT_SYSREG_EL2,
	EXIT_SYSREG_HOST,
	EXIT_S2_FAULT,
	NR_EXIT_KINDS,
};

static const char * const exit_kind_names[] = {
	[EXIT_MMIO_WRITE]	= "MMIO writes to the VMM",
	[EXIT_MMIO_READ]	= "MMIO reads from the VMM",
	[EXIT_HVC]		= "hypercalls EL2 handles",
	[EXIT_SYSREG_EL2]	= "sysreg traps EL2 handles",
	[EXIT_SYSREG_HOST]	= "sysreg traps the host handles",
	[EXIT_S2_FAULT]		= "stage-2 faults on fresh memory",
};

/* x19-x28, v0-v31, then what the exit left in x0. */
struct reg_state {
	u64 x[10];
	u64 v[32][2];
	u64 x0;
};

#define REG_WORDS	(offsetof(struct reg_state, x0) / sizeof(u64))

static_assert(offsetof(struct reg_state, v) == 80, "v0 offset");
static_assert(offsetof(struct reg_state, x0) == 592, "x0 offset");

#define X_REGS	"19, 20, 21, 22, 23, 24, 25, 26, 27, 28"
#define V_REGS	"0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, "		\
		"16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31"

/* @op x19-x28 and v0-v31 at their struct reg_state offsets from @buf. */
#define REGS_OP(op, buf)								\
	".irp num, " X_REGS "\n" op "	x\\num, [%[" buf "], #8 * (\\num - 19)]\n.endr\n"	\
	".irp num, " V_REGS "\n" op "	q\\num, [%[" buf "], #80 + 16 * \\num]\n.endr\n"

/* Load the registers, take the exit @insn causes, and store them again. */
#define REGS_ACROSS(insn, addr)								\
({											\
	asm volatile(REGS_OP("ldr", "in") insn "\n" REGS_OP("str", "out")		\
		     "str	x0, [%[out], #592]\n"						\
		     : : [in] "r"(&regs_in), [out] "r"(&regs_out), [arg] "r"(addr)		\
		     : "x0", "x1", "x2", "x3",						\
		       "x19", "x20", "x21", "x22", "x23", "x24", "x25", "x26", "x27", "x28",	\
		       "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7",			\
		       "v8", "v9", "v10", "v11", "v12", "v13", "v14", "v15",		\
		       "v16", "v17", "v18", "v19", "v20", "v21", "v22", "v23",		\
		       "v24", "v25", "v26", "v27", "v28", "v29", "v30", "v31",		\
		       "memory");							\
})

/* Set in the guest's copy by the host before the first run. */
static int exit_kind;
static u64 guest_page_size;

static struct reg_state regs_in, regs_out;

static void fill_regs_in(int iter)
{
	u64 *w = (u64 *)&regs_in;
	int i;

	/* Different in every word and on every exit. */
	for (i = 0; i < REG_WORDS; i++)
		w[i] = 0x0101010101010101UL * (i + 1) ^ (u64)iter << 32;
}

static void check_regs_out(int iter)
{
	const u64 *want = (u64 *)&regs_in, *got = (u64 *)&regs_out;
	int i;

	for (i = 0; i < REG_WORDS; i++)
		__GUEST_ASSERT(got[i] == want[i], "exit %d: %s%d is 0x%lx, not 0x%lx", iter,
			       i < 10 ? "x" : "v", i < 10 ? 19 + i : (i - 10) / 2, got[i], want[i]);
}

static void guest_regs_across_exits(void)
{
	u32 map = ARM_SMCCC_VENDOR_HYP_KVM_MMIO_GUARD_MAP_FUNC_ID;
	int i;

	pkvm_guest_init();
	GUEST_ASSERT_EQ(pkvm_hvc(map, MMIO_IPA, 0, 0, NULL), PVM_SUCCESS);

	for (i = 0; i < NR_EXITS; i++) {
		fill_regs_in(i);

		switch (exit_kind) {
		case EXIT_MMIO_WRITE:
			REGS_ACROSS("str	x0, [%[arg]]", MMIO_IPA);
			break;
		case EXIT_MMIO_READ:
			REGS_ACROSS("ldr	x0, [%[arg]]", MMIO_IPA);
			GUEST_ASSERT_EQ(regs_out.x0, MMIO_READ_VAL);
			break;
		case EXIT_HVC:
			REGS_ACROSS("mov	w0, #0x80000000\n hvc	#0", 0);
			break;
		case EXIT_SYSREG_EL2:
			REGS_ACROSS("mrs	x0, id_aa64pfr0_el1", 0);
			break;
		case EXIT_SYSREG_HOST:
			REGS_ACROSS("mrs	x0, clidr_el1", 0);
			break;
		case EXIT_S2_FAULT:
			REGS_ACROSS("str	x0, [%[arg]]", FAULT_GPA + i * guest_page_size);
			break;
		}

		check_regs_out(i);
	}

	GUEST_DONE();
}

static cpu_set_t host_cpus;

/* Move this thread, and with it the vCPU's next run, to another of its CPUs. */
static void migrate_thread(void)
{
	int cpu = sched_getcpu();
	cpu_set_t set;

	do
		cpu = (cpu + 1) % CPU_SETSIZE;
	while (!CPU_ISSET(cpu, &host_cpus));

	CPU_ZERO(&set);
	CPU_SET(cpu, &set);
	TEST_ASSERT(!sched_setaffinity(0, sizeof(set), &set), "sched_setaffinity: errno %d", errno);
	TEST_ASSERT_EQ(sched_getcpu(), cpu);
}

static void run_regs_across_exits(struct kvm_vcpu *vcpu, bool migrate)
{
	struct kvm_run *run = vcpu->run;
	u64 data = MMIO_READ_VAL;
	struct ucall uc;

	for (;;) {
		vcpu_run(vcpu);

		if (run->exit_reason == KVM_EXIT_MMIO && run->mmio.phys_addr == MMIO_IPA) {
			if (!run->mmio.is_write)
				memcpy(run->mmio.data, &data, sizeof(data));
			if (migrate)
				migrate_thread();
			continue;
		}

		switch (get_ucall(vcpu, &uc)) {
		case UCALL_DONE:
			return;
		case UCALL_ABORT:
			REPORT_GUEST_ASSERT(uc);
			break;
		default:
			TEST_FAIL("Unexpected exit: %s", exit_reason_str(run->exit_reason));
		}
	}
}

/* With @migrate, the vCPU moves to another host CPU at every MMIO exit. */
static void test_regs_across_exits(enum exit_kind kind, bool migrate)
{
	struct kvm_vcpu *vcpu;
	struct kvm_vm *vm;

	vm = pkvm_vm_create_with_one_vcpu(&vcpu, guest_regs_across_exits);
	vm_userspace_mem_region_add(vm, VM_MEM_SRC_ANONYMOUS, FAULT_GPA, FAULT_MEMSLOT,
				    NR_EXITS, 0);
	virt_map(vm, FAULT_GPA, FAULT_GPA, NR_EXITS);
	virt_map(vm, MMIO_IPA, MMIO_IPA, 1);
	write_guest_global(vm, exit_kind, kind);
	write_guest_global(vm, guest_page_size, vm->page_size);

	run_regs_across_exits(vcpu, migrate);

	kvm_vm_free(vm);
}

/*
 * CONTEXTIDR_EL1 is VNCR-mapped, so its enum vcpu_sysreg value falls between
 * CNTVOFF_EL2's and CNTP_CTL_EL0's, among the timer registers EL2's state copy
 * skips.
 */
#define CONTEXTIDR_VAL	0x0a11ca7eUL

static void guest_write_contextidr(void)
{
	write_sysreg(CONTEXTIDR_VAL, contextidr_el1);
	isb();
	GUEST_SYNC(0);
	GUEST_DONE();
}

/*
 * EL2 holds a non-protected vCPU's register state while it runs, and copies it
 * back to the host on exit.
 */
static void test_np_sysreg_sync(void)
{
	struct kvm_vcpu *vcpu;
	struct kvm_vm *vm;
	struct ucall uc;
	u64 val;

	vm = vm_create_with_one_vcpu(&vcpu, guest_write_contextidr);

	vcpu_run(vcpu);
	switch (get_ucall(vcpu, &uc)) {
	case UCALL_SYNC:
		break;
	case UCALL_ABORT:
		REPORT_GUEST_ASSERT(uc);
		break;
	default:
		TEST_FAIL("Unexpected ucall: %lu", uc.cmd);
	}

	val = vcpu_get_reg(vcpu, KVM_ARM64_SYS_REG(SYS_CONTEXTIDR_EL1));
	TEST_ASSERT(val == CONTEXTIDR_VAL, "host read CONTEXTIDR_EL1 as 0x%lx, guest wrote 0x%lx",
		    val, CONTEXTIDR_VAL);

	kvm_vm_free(vm);
}

int main(void)
{
	int kind;

	TEST_REQUIRE(kvm_check_cap(KVM_CAP_ARM_PROTECTED_VM));

	ksft_print_header();
	ksft_set_plan(2 + NR_EXIT_KINDS);

	test_np_sysreg_sync();
	ksft_test_result_pass("non-protected VM: the host reads the guest's CONTEXTIDR_EL1\n");

	for (kind = 0; kind < NR_EXIT_KINDS; kind++) {
		test_regs_across_exits(kind, false);
		ksft_test_result_pass("x19-x28 and v0-v31 across %s\n", exit_kind_names[kind]);
	}

	TEST_ASSERT(!sched_getaffinity(0, sizeof(host_cpus), &host_cpus),
		    "sched_getaffinity: errno %d", errno);
	if (CPU_COUNT(&host_cpus) < 2) {
		ksft_test_result_skip("x19-x28 and v0-v31 across host CPU migrations: one CPU\n");
	} else {
		test_regs_across_exits(EXIT_MMIO_WRITE, true);
		TEST_ASSERT(!sched_setaffinity(0, sizeof(host_cpus), &host_cpus),
			    "sched_setaffinity: errno %d", errno);
		ksft_test_result_pass("x19-x28 and v0-v31 across host CPU migrations\n");
	}

	ksft_finished();
}
