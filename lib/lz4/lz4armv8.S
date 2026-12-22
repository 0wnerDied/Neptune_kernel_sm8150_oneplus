/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * lz4armv8.S
 * LZ4 decompression optimization based on arm64 NEON instruction
 *
 * Copyright (c) Huawei Technologies Co., Ltd.
 */

#include <linux/linkage.h>
#include <asm/assembler.h>

/*
 * _lz4_decompress_asm - Fast ARM64 NEON LZ4 block decompression core
 *
 * Parameters:
 * x0 = current destination address ptr (uint8_t **)
 * x1 = destination start position (uint8_t *)
 * x2 = destination end position (uint8_t *, with margin)
 * x3 = current source address ptr (const uint8_t **)
 * x4 = source end position (const uint8_t *, with margin)
 * x5 = flag for in-place decompression (bool, tested via w5)
 *
 * Returns:
 * 0 on success, -1 on failure (malformed offset)
 *
 * Register usage:
 * x6:  tmp_match_length (avoiding Shadow Call Stack register)
 * x7:  match_length
 * x8:  literal_length
 * x9:  copy_from_ptr
 * x10: copy_to_ptr
 * x11: tmp
 * x12: offset
 * x13: permtable_addr
 * x14: cplen_table_addr
 * x15: save_dst
 * x16: save_src
 * x17: offset_src_ptr
 */

#define w_tmp_match_length	w6
#define tmp_match_length	x6
#define match_length		x7
#define literal_length		x8
#define copy_from_ptr		x9
#define copy_to_ptr		x10
#define w_tmp			w11
#define tmp			x11
#define w_offset		w12
#define offset			x12
#define permtable_addr		x13
#define cplen_table_addr	x14
#define save_dst		x15
#define save_src		x16
#define offset_src_ptr		x17

/* x3 >= x4 src overflow */
.macro check_src_overflow
	cmp	x3, x4
	b.hs	.LDone
.endm

.macro check_src_overflow1
	cmp	x3, x4
	b.hs	.LDone1
.endm

/* x0 >= x2 dst overflow */
.macro check_dst_overflow
	cmp	x0, x2
	b.hs	.LDone
.endm

.macro check_dst_overflow1
	cmp	x0, x2
	b.hs	.LDone1
.endm

.text
.p2align 4

SYM_FUNC_START(_lz4_decompress_asm)
	stp	x29, x30, [sp, #-16]!
	mov	x29, sp
	stp	x3, x0, [sp, #-16]!		/* push src and dst ptrs */
	ldr	x3, [x3]			/* x3 = *src_ptr */
	ldr	x0, [x0]			/* x0 = *dst_ptr */
	adr_l	permtable_addr, Permtable
	adr_l	cplen_table_addr, Copylength_table

1:
	/*
	 * Save current dst and src so that upon returning to C tail decoder,
	 * both pointers remain at a valid sequence boundary.
	 */
	mov	save_dst, x0
	mov	save_src, x3

	check_dst_overflow
	check_src_overflow

	add	tmp, x0, #512
	cmp	x2, tmp
	b.ls	2f
	prfm	pstl2strm, [x0, #512]

2:
	/* Decode token byte */
	ldrb	w_tmp, [x3], #1
	lsr	literal_length, tmp, #4
	and	tmp_match_length, tmp, #0xf
	add	match_length, tmp_match_length, #4

	/*
	 * literal_length <= 14: no extended literal length bytes follow.
	 */
	cmp	literal_length, #14
	b.ls	6f

	/*
	 * literal_length == 15: decode extended literal length bytes.
	 */
3:
	check_src_overflow
	ldrb	w_tmp, [x3], #1
	add	literal_length, literal_length, tmp
	cmp	tmp, #255
	b.eq	3b

	/* Copy long literal (>= 15 bytes) */
4:
	mov	copy_from_ptr, x3
	mov	copy_to_ptr, x0
	adds	x3, x3, literal_length
	b.cs	.LDone
	adds	x0, x0, literal_length
	b.cs	.LDone
	check_dst_overflow
	check_src_overflow

5:
	ldr	q0, [copy_from_ptr], #16
	str	q0, [copy_to_ptr], #16
	cmp	x0, copy_to_ptr
	b.ls	7f
	b	5b

	/* Copy short literal (<= 14 bytes) */
6:
	ldr	q0, [x3]
	str	q0, [x0]
	add	x3, x3, literal_length
	add	x0, x0, literal_length

	/* Decode 2-byte match offset and match length */
7:
	mov	offset_src_ptr, x3
	ldrh	w_offset, [x3], #2
	cbz	offset, .LFailed
	sub	copy_from_ptr, x0, offset
	cmp	copy_from_ptr, x1
	b.lo	.LFailed
	mov	copy_to_ptr, x0

	/* Advance x0 to end of match copy */
	add	x0, x0, match_length
	cmp	match_length, #19
	b.lo	9f

	/* Decode extended match length bytes */
8:
	check_src_overflow1
	ldrb	w_tmp, [x3], #1
	adds	x0, x0, tmp
	b.cs	.LDone1
	add	match_length, match_length, tmp
	cmp	tmp, #255
	b.eq	8b

	/* Match copy dispatch */
9:
	check_dst_overflow1
	cmp	offset, match_length
	b.hs	14f

10:
	cmp	offset, #32
	b.hs	14f

	/* Overlapping short match: offset < 32 and offset < match_length */
11:
	cmp	offset, #16
	b.lo	16f
	ldp	q0, q1, [copy_from_ptr]
	b	12f

16:
	ldr	q1, [copy_from_ptr]
	add	tmp, permtable_addr, offset, lsl #5
	ldp	q2, q3, [tmp]
	tbl	v0.16b, {v1.16b}, v2.16b
	tbl	v1.16b, {v1.16b}, v3.16b

12:
	ldrb	w_tmp, [cplen_table_addr, offset]
	stp	q0, q1, [copy_to_ptr]
	add	copy_to_ptr, copy_to_ptr, tmp
	cmp	x0, copy_to_ptr
	b.ls	1b

13:
	stp	q0, q1, [copy_to_ptr]
	add	copy_to_ptr, copy_to_ptr, tmp
	stp	q0, q1, [copy_to_ptr]
	add	copy_to_ptr, copy_to_ptr, tmp
	cmp	x0, copy_to_ptr
	b.hi	13b
	b	1b

	/* Non-overlapping or >= 32-byte offset match copy */
14:
	ldr	q0, [copy_from_ptr], #16
	str	q0, [copy_to_ptr], #16
	cmp	x0, copy_to_ptr
	b.ls	1b

15:
	ldp	q0, q1, [copy_from_ptr], #32
	stp	q0, q1, [copy_to_ptr], #32
	cmp	x0, copy_to_ptr
	b.hi	15b
	b	1b

.LFailed:
	mov	tmp, #-1
	b	.LExit

.LDone1:
	cbz	w5, .LDone
	sub	save_src, offset_src_ptr, #1
	strb	w_tmp_match_length, [save_src]
	add	save_dst, save_dst, literal_length

.LDone:
	mov	tmp, #0

.LExit:
	ldp	x3, x0, [sp], #16
	str	save_src, [x3]
	str	save_dst, [x0]
	mov	x0, tmp
	ldp	x29, x30, [sp], #16
	ret
SYM_FUNC_END(_lz4_decompress_asm)

/*
 * Repeating-pattern permutation and copy-length tables for short overlapping
 * matches (offset <= 31 < match_length):
 * - 1 <= offset <= 15: Permtable expands the pattern into q0:q1 via TBL;
 *   repeating pattern size (RPS) = 32 - (32 % offset).
 * - 16 <= offset <= 31: pattern is loaded directly into q0:q1; RPS = offset.
 */
.pushsection	".rodata", "a"
.p2align 8
SYM_DATA_START_LOCAL(Permtable)
	/* offset = 0 */
	.byte	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
	.byte	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
	/* offset = 1 */
	.byte	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
	.byte	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
	/* offset = 2 */
	.byte	0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1
	.byte	0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1
	/* offset = 3 */
	.byte	0, 1, 2, 0, 1, 2, 0, 1, 2, 0, 1, 2, 0, 1, 2, 0
	.byte	1, 2, 0, 1, 2, 0, 1, 2, 0, 1, 2, 0, 1, 2, 0, 1
	/* offset = 4 */
	.byte	0, 1, 2, 3, 0, 1, 2, 3, 0, 1, 2, 3, 0, 1, 2, 3
	.byte	0, 1, 2, 3, 0, 1, 2, 3, 0, 1, 2, 3, 0, 1, 2, 3
	/* offset = 5 */
	.byte	0, 1, 2, 3, 4, 0, 1, 2, 3, 4, 0, 1, 2, 3, 4, 0
	.byte	1, 2, 3, 4, 0, 1, 2, 3, 4, 0, 1, 2, 3, 4, 0, 1
	/* offset = 6 */
	.byte	0, 1, 2, 3, 4, 5, 0, 1, 2, 3, 4, 5, 0, 1, 2, 3
	.byte	4, 5, 0, 1, 2, 3, 4, 5, 0, 1, 2, 3, 4, 5, 0, 1
	/* offset = 7 */
	.byte	0, 1, 2, 3, 4, 5, 6, 0, 1, 2, 3, 4, 5, 6, 0, 1
	.byte	2, 3, 4, 5, 6, 0, 1, 2, 3, 4, 5, 6, 0, 1, 2, 3
	/* offset = 8 */
	.byte	0, 1, 2, 3, 4, 5, 6, 7, 0, 1, 2, 3, 4, 5, 6, 7
	.byte	0, 1, 2, 3, 4, 5, 6, 7, 0, 1, 2, 3, 4, 5, 6, 7
	/* offset = 9 */
	.byte	0, 1, 2, 3, 4, 5, 6, 7, 8, 0, 1, 2, 3, 4, 5, 6
	.byte	7, 8, 0, 1, 2, 3, 4, 5, 6, 7, 8, 0, 1, 2, 3, 4
	/* offset = 10 */
	.byte	0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 0, 1, 2, 3, 4, 5
	.byte	6, 7, 8, 9, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 0, 1
	/* offset = 11 */
	.byte	0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 0, 1, 2, 3, 4
	.byte	5, 6, 7, 8, 9, 10, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9
	/* offset = 12 */
	.byte	0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 0, 1, 2, 3
	.byte	4, 5, 6, 7, 8, 9, 10, 11, 0, 1, 2, 3, 4, 5, 6, 7
	/* offset = 13 */
	.byte	0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 0, 1, 2
	.byte	3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 0, 1, 2, 3, 4, 5
	/* offset = 14 */
	.byte	0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 0, 1
	.byte	2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 0, 1, 2, 3
	/* offset = 15 */
	.byte	0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 0
	.byte	1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 0, 1
SYM_DATA_END(Permtable)

.p2align 8
SYM_DATA_START_LOCAL(Copylength_table)
	/* offsets 0 .. 15 */
	.byte	32, 32, 32, 30, 32, 30, 30, 28, 32, 27, 30, 22, 24, 26, 28, 30
	/* offsets 16 .. 31 */
	.byte	16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31
SYM_DATA_END(Copylength_table)
.popsection
