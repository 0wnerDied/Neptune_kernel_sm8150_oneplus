/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Stub pvmfw for pkvm_pvmfw, objcopy'd to arm64/pvmfw_stub.bin for the host
 * to load as its pvmfw image. It records its entry registers and PC in the
 * test's capture page, then tail-calls the library trampoline with X0
 * unchanged.
 *
 * Copyright (C) 2025 Google LLC
 */

#include "pkvm.h"
#include "pkvm_pvmfw.h"

	.text
	.balign 16
	.globl	pvmfw_stub_start
pvmfw_stub_start:
.Lentry:
	/* The test put the capture page in the block's X0 slot, the trampoline in X1. */
	ldr	x16, [x0, #PVM_BOOT_ARGS_OFF_X0]

	stp	x0, x1,   [x16, #(CAPTURE_OFF_REGS + 0 * 8)]
	stp	x2, x3,   [x16, #(CAPTURE_OFF_REGS + 2 * 8)]
	stp	x4, x5,   [x16, #(CAPTURE_OFF_REGS + 4 * 8)]
	stp	x6, x7,   [x16, #(CAPTURE_OFF_REGS + 6 * 8)]
	stp	x8, x9,   [x16, #(CAPTURE_OFF_REGS + 8 * 8)]
	stp	x10, x11, [x16, #(CAPTURE_OFF_REGS + 10 * 8)]
	stp	x12, x13, [x16, #(CAPTURE_OFF_REGS + 12 * 8)]
	stp	x14, x15, [x16, #(CAPTURE_OFF_REGS + 14 * 8)]

	/* A local label keeps this free of relocations in the raw blob. */
	adr	x17, .Lentry
	str	x17, [x16, #CAPTURE_OFF_ENTRY_PC]

	ldr	x17, [x0, #PVM_BOOT_ARGS_OFF_X1]
	br	x17
	.globl	pvmfw_stub_end
pvmfw_stub_end:
