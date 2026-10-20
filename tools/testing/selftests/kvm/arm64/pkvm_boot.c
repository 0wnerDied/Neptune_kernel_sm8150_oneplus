// SPDX-License-Identifier: GPL-2.0
/*
 * pkvm_boot - smoke test for the protected-VM selftest library: boot a
 * protected guest through the trampoline and check that ucall works.
 *
 * Copyright (C) 2025 Google LLC
 * Author: Fuad Tabba <tabba@google.com>
 */

#include <kvm_util.h>
#include <test_util.h>

#include "pkvm.h"

static void guest_code(void)
{
	pkvm_guest_init();

	GUEST_SYNC(0);
	GUEST_DONE();
}

int main(void)
{
	struct kvm_vcpu *vcpu;
	struct kvm_vm *vm;

	TEST_REQUIRE(kvm_check_cap(KVM_CAP_ARM_PROTECTED_VM));

	ksft_print_header();
	ksft_set_plan(1);

	vm = pkvm_vm_create_with_one_vcpu(&vcpu, guest_code);
	pkvm_run_loop(vcpu, NULL);
	kvm_vm_free(vm);
	ksft_test_result_pass("protected guest boots and reaches ucall\n");

	ksft_finished();
}
