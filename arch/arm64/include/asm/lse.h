/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __ASM_LSE_H
#define __ASM_LSE_H

#include <asm/atomic_ll_sc.h>

#define __LSE_PREAMBLE	".arch_extension lse\n"

#include <linux/compiler_types.h>
#include <linux/export.h>
#include <linux/stringify.h>
#include <asm/alternative.h>
#include <asm/alternative-macros.h>
#include <asm/atomic_lse.h>
#include <asm/cpucaps.h>

#define __lse_ll_sc_body(op, ...)		__lse_##op(__VA_ARGS__)

/* Pure ARMv8.2 LSE atomics */
#define ARM64_LSE_ATOMIC_INSN(llsc, lse)	__LSE_PREAMBLE lse

#endif	/* __ASM_LSE_H */
