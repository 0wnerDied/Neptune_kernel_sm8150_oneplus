/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (C) 2025 Google LLC
 * Author: Fuad Tabba <tabba@google.com>
 */

#ifndef SELFTEST_KVM_ARM64_PKVM_PVMFW_H
#define SELFTEST_KVM_ARM64_PKVM_PVMFW_H

#ifndef __ASSEMBLER__
#include <linux/types.h>

/* The entry state pvmfw_stub.S records in pkvm_pvmfw's capture page. */
struct pvmfw_capture {
	u64	regs[16];
	u64	entry_pc;
};
#endif

#define CAPTURE_OFF_REGS	0
#define CAPTURE_OFF_ENTRY_PC	(16 * 8)

#endif /* SELFTEST_KVM_ARM64_PKVM_PVMFW_H */
