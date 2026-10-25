// SPDX-License-Identifier: GPL-2.0
/*
 * pkvm_exceptions - debug exceptions in a protected VM: a hardware breakpoint, a
 * watchpoint and a single step, each programmed through the debug registers EL2
 * emulates and caught by the guest's own handler.
 *
 * Copyright (C) 2026 Google LLC
 * Author: Fuad Tabba <tabba@google.com>
 */

#include <kvm_util.h>
#include <processor.h>
#include <test_util.h>

#include "pkvm.h"

/* Debug register programming bits, as debug-exceptions.c has them. */
#define MDSCR_KDE	(1 << 13)
#define MDSCR_MDE	(1 << 15)
#define MDSCR_SS	(1 << 0)

#define DBGBCR_LEN8	(0xff << 5)
#define DBGBCR_EXEC	(0x0 << 3)
#define DBGBCR_EL1	(0x1 << 1)
#define DBGBCR_E	(0x1 << 0)

#define DBGWCR_LEN8	(0xff << 5)
#define DBGWCR_RD	(0x1 << 3)
#define DBGWCR_WR	(0x2 << 3)
#define DBGWCR_EL1	(0x1 << 1)
#define DBGWCR_E	(0x1 << 0)

#define SPSR_D		(1 << 9)
#define SPSR_SS		(1 << 21)

#define NR_STEPS	3

extern unsigned char hw_bp, ss_start;

static volatile u64 ex_pc, ex_addr;
static volatile u64 ss_addr[NR_STEPS + 1];
static volatile int ss_idx;
static volatile char write_data;

/* Masks debug on return so the breakpointed instruction runs. */
static void hw_bp_handler(struct ex_regs *regs)
{
	ex_pc = regs->pc;
	regs->pstate |= SPSR_D;
}

/* FAR holds the watched address; masks debug on return so the access completes. */
static void wp_handler(struct ex_regs *regs)
{
	ex_pc = regs->pc;
	ex_addr = read_sysreg(far_el1);
	regs->pstate |= SPSR_D;
}

/* Records the stepped PC and re-arms the step for the next instruction. */
static void ss_handler(struct ex_regs *regs)
{
	__GUEST_ASSERT(ss_idx <= NR_STEPS, "step %d past the stepped range", ss_idx);
	ss_addr[ss_idx++] = regs->pc;
	regs->pstate |= SPSR_SS;
}

static void reset_debug_state(void)
{
	asm volatile("msr daifset, #8");

	/* Clear the OS lock and double lock so debug exceptions are permitted. */
	write_sysreg(0, osdlr_el1);
	write_sysreg(0, oslar_el1);
	isb();

	write_sysreg(0, mdscr_el1);
	write_sysreg(0, dbgbcr0_el1);
	write_sysreg(0, dbgbvr0_el1);
	write_sysreg(0, dbgwcr0_el1);
	write_sysreg(0, dbgwvr0_el1);
	isb();

	ex_pc = 0;
	ex_addr = 0;
}

static void enable_monitor_debug(void)
{
	asm volatile("msr daifclr, #8");
	write_sysreg(read_sysreg(mdscr_el1) | MDSCR_KDE | MDSCR_MDE, mdscr_el1);
	isb();
}

static void guest_hw_breakpoint(void)
{
	pkvm_guest_init();

	reset_debug_state();
	write_sysreg(DBGBCR_LEN8 | DBGBCR_EXEC | DBGBCR_EL1 | DBGBCR_E, dbgbcr0_el1);
	write_sysreg((u64)&hw_bp, dbgbvr0_el1);
	enable_monitor_debug();
	asm volatile("hw_bp: nop");
	GUEST_ASSERT_EQ(ex_pc, (u64)&hw_bp);

	reset_debug_state();
	GUEST_DONE();
}

static void guest_watchpoint(void)
{
	pkvm_guest_init();

	reset_debug_state();
	write_sysreg(DBGWCR_LEN8 | DBGWCR_RD | DBGWCR_WR | DBGWCR_EL1 | DBGWCR_E, dbgwcr0_el1);
	/* BAS = 0xff needs a doubleword-aligned DBGWVR; FAR still reports the byte. */
	write_sysreg((u64)&write_data & ~7UL, dbgwvr0_el1);
	enable_monitor_debug();
	write_data = 'x';
	GUEST_ASSERT_EQ(write_data, 'x');
	GUEST_ASSERT_EQ(ex_addr, (u64)&write_data);

	reset_debug_state();
	GUEST_DONE();
}

static void guest_single_step(void)
{
	pkvm_guest_init();

	reset_debug_state();
	write_sysreg(read_sysreg(mdscr_el1) | MDSCR_KDE | MDSCR_SS, mdscr_el1);
	isb();
	ss_idx = 0;
	/* Unmasking makes the step active-pending, so the first one is taken at ss_start. */
	asm volatile("msr daifclr, #8\n"
		     "ss_start:\n"
		     "mrs x0, esr_el1\n"
		     "add x0, x0, #1\n"
		     "msr daifset, #8\n"
		     : : : "x0");
	GUEST_ASSERT_EQ(ss_addr[0], (u64)&ss_start);
	GUEST_ASSERT_EQ(ss_addr[1], (u64)&ss_start + 4);
	GUEST_ASSERT_EQ(ss_addr[2], (u64)&ss_start + 8);

	reset_debug_state();
	GUEST_DONE();
}

static void run_guest(void *guest_code, int ec, handler_fn handler)
{
	struct kvm_vcpu *vcpu;
	struct kvm_vm *vm;

	vm = pkvm_vm_create_with_one_vcpu(&vcpu, guest_code);
	vm_install_sync_handler(vm, VECTOR_SYNC_CURRENT, ec, handler);
	pkvm_run_loop(vcpu, NULL);
	kvm_vm_free(vm);
}

int main(void)
{
	TEST_REQUIRE(kvm_check_cap(KVM_CAP_ARM_PROTECTED_VM));

	ksft_print_header();
	ksft_set_plan(3);

	run_guest(guest_hw_breakpoint, ESR_ELx_EC_BREAKPT_CUR, hw_bp_handler);
	ksft_test_result_pass("hardware breakpoint\n");

	run_guest(guest_watchpoint, ESR_ELx_EC_WATCHPT_CUR, wp_handler);
	ksft_test_result_pass("watchpoint\n");

	run_guest(guest_single_step, ESR_ELx_EC_SOFTSTP_CUR, ss_handler);
	ksft_test_result_pass("single step\n");

	ksft_finished();
}
