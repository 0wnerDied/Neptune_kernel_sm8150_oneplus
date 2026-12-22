// SPDX-License-Identifier: BSD-2-Clause
/*
 * LZ4 - Fast LZ compression algorithm
 * Copyright (c) Yann Collet. All rights reserved.
 */

#ifndef LZ4_HEAPMODE
#define LZ4_HEAPMODE 0
#endif

/*
 * LZ4_FORCE_MEMORY_ACCESS:
 * Method 0: memcpy() (safe and portable)
 * Method 1: __packed structs (safe on GCC/Clang, fast)
 * Method 2: direct unaligned casts
 */
#ifndef LZ4_FORCE_MEMORY_ACCESS
#if defined(__GNUC__) &&                                                                       \
	(defined(__ARM_ARCH_6__) || defined(__ARM_ARCH_6J__) || defined(__ARM_ARCH_6K__) ||    \
	 defined(__ARM_ARCH_6Z__) || defined(__ARM_ARCH_6ZK__) || defined(__ARM_ARCH_6T2__) || \
	 (defined(__riscv) && defined(__riscv_zicclsm)))
#define LZ4_FORCE_MEMORY_ACCESS 2
#elif defined(__GNUC__) || defined(__clang__)
#define LZ4_FORCE_MEMORY_ACCESS 1
#endif
#endif

#ifndef LZ4_SRC_INCLUDED
#define LZ4_SRC_INCLUDED 1
#endif

#ifndef LZ4_STATIC_LINKING_ONLY
#define LZ4_STATIC_LINKING_ONLY
#endif
#include "lz4.h"

#ifndef LZ4_ALIGN_TEST
#define LZ4_ALIGN_TEST 1
#endif

#define MEM_INIT(p, v, s) LZ4_memset((p), (v), (s))

/* Common Constants */
#define MINMATCH 4
#define WILDCOPYLENGTH 8
#define LASTLITERALS 5
#define MFLIMIT 12
#define MATCH_SAFEGUARD_DISTANCE ((2 * WILDCOPYLENGTH) - MINMATCH)
#define FASTLOOP_SAFE_DISTANCE 64

static const int lz4_min_length = MFLIMIT + 1;

#define LZ4_64K (64 * 1024)
#define LZ4_32K (32 * 1024)
#define LZ4_4K (4 * 1024)
#define LZ4_1G BIT(30)
#define LZ4_2G (2U << 30)

#define LZ4_DISTANCE_ABSOLUTE_MAX 65535
#if (LZ4_DISTANCE_MAX > LZ4_DISTANCE_ABSOLUTE_MAX)
#error "LZ4_DISTANCE_MAX is too big: must be <= 65535"
#endif

#define ML_BITS 4
#define ML_MASK ((1U << ML_BITS) - 1)
#define RUN_BITS (8 - ML_BITS)
#define RUN_MASK ((1U << RUN_BITS) - 1)

static __always_inline size_t lz4_min_sz(size_t a, size_t b)
{
	return a < b ? a : b;
}

static __always_inline int lz4_min_int(int a, int b)
{
	return a < b ? a : b;
}

static int lz4_is_aligned(const void *ptr, size_t alignment)
{
	return ((size_t)ptr & (alignment - 1)) == 0;
}

enum lz4_limited_output_directive {
	NOT_LIMITED = 0,
	LIMITED_OUTPUT = 1,
	FILL_OUTPUT = 2,
};

static unsigned int lz4_is_little_endian(void)
{
	const union {
		u32 u;
		u8 c[4];
	} one = { 1 };

	return one.c[0];
}

#if defined(LZ4_FORCE_MEMORY_ACCESS) && (LZ4_FORCE_MEMORY_ACCESS == 2)

static u16 lz4_read16(const void *mem_ptr)
{
	return *(const u16 *)mem_ptr;
}

static u32 lz4_read32(const void *mem_ptr)
{
	return *(const u32 *)mem_ptr;
}

static size_t lz4_read_arch(const void *mem_ptr)
{
	return *(const size_t *)mem_ptr;
}

static void lz4_write16(void *mem_ptr, u16 value)
{
	*(u16 *)mem_ptr = value;
}

static void lz4_write32(void *mem_ptr, u32 value)
{
	*(u32 *)mem_ptr = value;
}

#elif defined(LZ4_FORCE_MEMORY_ACCESS) && (LZ4_FORCE_MEMORY_ACCESS == 1)

struct lz4_unalign16 {
	u16 v;
} __packed;

struct lz4_unalign32 {
	u32 v;
} __packed;

struct lz4_unalign_st {
	size_t v;
} __packed;

static u16 lz4_read16(const void *ptr)
{
	return ((const struct lz4_unalign16 *)ptr)->v;
}

static u32 lz4_read32(const void *ptr)
{
	return ((const struct lz4_unalign32 *)ptr)->v;
}

static size_t lz4_read_arch(const void *ptr)
{
	return ((const struct lz4_unalign_st *)ptr)->v;
}

static void lz4_write16(void *mem_ptr, u16 value)
{
	((struct lz4_unalign16 *)mem_ptr)->v = value;
}

static void lz4_write32(void *mem_ptr, u32 value)
{
	((struct lz4_unalign32 *)mem_ptr)->v = value;
}

#else

static u16 lz4_read16(const void *mem_ptr)
{
	u16 val;

	LZ4_memcpy(&val, mem_ptr, sizeof(val));
	return val;
}

static u32 lz4_read32(const void *mem_ptr)
{
	u32 val;

	LZ4_memcpy(&val, mem_ptr, sizeof(val));
	return val;
}

static size_t lz4_read_arch(const void *mem_ptr)
{
	size_t val;

	LZ4_memcpy(&val, mem_ptr, sizeof(val));
	return val;
}

static void lz4_write16(void *mem_ptr, u16 value)
{
	LZ4_memcpy(mem_ptr, &value, sizeof(value));
}

static void lz4_write32(void *mem_ptr, u32 value)
{
	LZ4_memcpy(mem_ptr, &value, sizeof(value));
}

#endif /* LZ4_FORCE_MEMORY_ACCESS */

#ifndef LZ4_COMMONDEFS_ONLY
static u16 lz4_read_le16(const void *mem_ptr)
{
	const u8 *p = (const u8 *)mem_ptr;

	if (lz4_is_little_endian())
		return lz4_read16(mem_ptr);
	return (u16)((u16)p[0] | (p[1] << 8));
}
#endif

static void lz4_write_le16(void *mem_ptr, u16 value)
{
	if (lz4_is_little_endian()) {
		lz4_write16(mem_ptr, value);
	} else {
		u8 *p = (u8 *)mem_ptr;

		p[0] = (u8)value;
		p[1] = (u8)(value >> 8);
	}
}

/* Customized variant of memcpy that may overwrite up to 8 bytes beyond dst_end */
static __always_inline void lz4_wild_copy8(void *dst_ptr, const void *src_ptr, void *dst_end)
{
	u8 *d = (u8 *)dst_ptr;
	const u8 *s = (const u8 *)src_ptr;
	u8 *const e = (u8 *)dst_end;

	do {
		LZ4_memcpy(d, s, 8);
		d += 8;
		s += 8;
	} while (d < e);
}

static const unsigned int inc32table[8] = { 0, 1, 2, 1, 0, 4, 4, 4 };
static const int dec64table[8] = { 0, 0, 0, -1, -4, 1, 2, 3 };

#ifndef LZ4_FAST_DEC_LOOP
#if defined(__x86_64__) || defined(__aarch64__) || defined(__PPC64__)
#define LZ4_FAST_DEC_LOOP 1
#elif defined(__riscv) && (__riscv_xlen == 64) && defined(__riscv_misaligned_fast)
#define LZ4_FAST_DEC_LOOP 1
#else
#define LZ4_FAST_DEC_LOOP 0
#endif
#endif

/*
 * Copy a match of length >= MINMATCH (src_ptr + offset == dst_ptr, overlap
 * allowed). Can overwrite up to 12 bytes beyond dst_end.
 */
static __always_inline void lz4_memcpy_using_offset_base(u8 *dst_ptr, const u8 *src_ptr,
							 u8 *dst_end, const size_t offset)
{
	if (unlikely(offset < 8)) {
		lz4_write32(dst_ptr, 0);
		dst_ptr[0] = src_ptr[0];
		dst_ptr[1] = src_ptr[1];
		dst_ptr[2] = src_ptr[2];
		dst_ptr[3] = src_ptr[3];
		src_ptr += inc32table[offset];
		LZ4_memcpy(dst_ptr + 4, src_ptr, 4);
		src_ptr -= dec64table[offset];
	} else {
		LZ4_memcpy(dst_ptr, src_ptr, 8);
		src_ptr += 8;
	}
	dst_ptr += 8;

	/* src_ptr is now at least 8 bytes behind dst_ptr */
	LZ4_memcpy(dst_ptr, src_ptr, 8);
	if (dst_end > dst_ptr + 8)
		lz4_wild_copy8(dst_ptr + 8, src_ptr + 8, dst_end);
}

#if LZ4_FAST_DEC_LOOP

#ifndef LZ4_WILDCOPY64
#if defined(__aarch64__) || defined(__x86_64__) || defined(__PPC64__)
#define LZ4_WILDCOPY64 1
#else
#define LZ4_WILDCOPY64 0
#endif
#endif

#if LZ4_WILDCOPY64
static __always_inline void lz4_wild_copy64(void *dst_ptr, const void *src_ptr, void *dst_end)
{
	u8 *d = (u8 *)dst_ptr;
	const u8 *s = (const u8 *)src_ptr;
	u8 *const e = (u8 *)dst_end;

	do {
		LZ4_memcpy(d, s, 64);
		d += 64;
		s += 64;
	} while (d < e);
}
#endif

/*
 * Copies two 16-byte chunks instead of one 32-byte chunk so it remains safe
 * for offsets >= 16.
 */
static __always_inline void lz4_wild_copy32(void *dst_ptr, const void *src_ptr, void *dst_end)
{
	u8 *d = (u8 *)dst_ptr;
	const u8 *s = (const u8 *)src_ptr;
	u8 *const e = (u8 *)dst_end;

	do {
		LZ4_memcpy(d, s, 16);
		LZ4_memcpy(d + 16, s + 16, 16);
		d += 32;
		s += 32;
	} while (d < e);
}

static __always_inline void lz4_wild_copy16(void *dst_ptr, const void *src_ptr, void *dst_end)
{
	u8 *d = (u8 *)dst_ptr;
	const u8 *s = (const u8 *)src_ptr;
	u8 *const e = (u8 *)dst_end;

	do {
		LZ4_memcpy(d, s, 16);
		d += 16;
		s += 16;
	} while (d < e);
}

static __always_inline void lz4_memcpy_using_offset(u8 *dst_ptr, const u8 *src_ptr, u8 *dst_end,
						    const size_t offset)
{
	u8 v[8];

	switch (offset) {
	case 1:
		MEM_INIT(v, *src_ptr, 8);
		break;
	case 2:
		LZ4_memcpy(v, src_ptr, 2);
		LZ4_memcpy(&v[2], src_ptr, 2);
		LZ4_memcpy(&v[4], v, 4);
		break;
	case 4:
		LZ4_memcpy(v, src_ptr, 4);
		LZ4_memcpy(&v[4], src_ptr, 4);
		break;
	default:
		lz4_memcpy_using_offset_base(dst_ptr, src_ptr, dst_end, offset);
		return;
	}

	LZ4_memcpy(dst_ptr, v, 8);
	dst_ptr += 8;
	while (dst_ptr < dst_end) {
		LZ4_memcpy(dst_ptr, v, 8);
		dst_ptr += 8;
	}
}
#endif

static unsigned int lz4_nb_common_bytes(size_t val)
{
	if (lz4_is_little_endian()) {
		if (sizeof(val) == 8)
			return (unsigned int)__builtin_ctzll((u64)val) >> 3;
		return (unsigned int)__builtin_ctz((u32)val) >> 3;
	}

	if (sizeof(val) == 8)
		return (unsigned int)__builtin_clzll((u64)val) >> 3;
	return (unsigned int)__builtin_clz((u32)val) >> 3;
}

#define STEPSIZE sizeof(size_t)

static __always_inline unsigned int lz4_count(const u8 *p_in, const u8 *p_match,
					      const u8 *p_in_limit)
{
	const u8 *const p_start = p_in;

	if (likely(p_in < p_in_limit - (STEPSIZE - 1))) {
		const size_t diff = lz4_read_arch(p_match) ^ lz4_read_arch(p_in);

		if (!diff) {
			p_in += STEPSIZE;
			p_match += STEPSIZE;
		} else {
			return lz4_nb_common_bytes(diff);
		}
	}

	while (likely(p_in < p_in_limit - (STEPSIZE - 1))) {
		const size_t diff = lz4_read_arch(p_match) ^ lz4_read_arch(p_in);

		if (!diff) {
			p_in += STEPSIZE;
			p_match += STEPSIZE;
			continue;
		}
		p_in += lz4_nb_common_bytes(diff);
		return (unsigned int)(p_in - p_start);
	}

	if (STEPSIZE == 8 && p_in < p_in_limit - 3 && lz4_read32(p_match) == lz4_read32(p_in)) {
		p_in += 4;
		p_match += 4;
	}
	if (p_in < p_in_limit - 1 && lz4_read16(p_match) == lz4_read16(p_in)) {
		p_in += 2;
		p_match += 2;
	}
	if (p_in < p_in_limit && *p_match == *p_in)
		p_in++;
	return (unsigned int)(p_in - p_start);
}

#ifndef LZ4_COMMONDEFS_ONLY
#include "lz4accel.h"

int LZ4_compressBound(int isize)
{
	return (unsigned int)isize > (unsigned int)LZ4_MAX_INPUT_SIZE ?
		       0 :
		       isize + (isize / 255) + 16;
}

/* Local Constants */
static const int lz4_64k_limit = ((LZ4_64K) + (MFLIMIT - 1));
static const u32 lz4_skip_trigger =
	6; /* Increase this value ==> compression run slower on incompressible data */

/* Local Structures and types */
enum lz4_table_type { CLEARED_TABLE = 0, BY_PTR, BY_U32, BY_U16 };

/*
 * This enum distinguishes several different modes of accessing previous
 * content in the stream.
 *
 * - noDict        : There is no preceding content.
 * - withPrefix64k : Table entries up to ctx->dictSize before the current
 * blob being compressed are valid and refer to the preceding
 * content (of length ctx->dictSize), which is available
 * contiguously preceding in memory the content currently
 * being compressed.
 * - usingExtDict  : Like withPrefix64k, but the preceding content is somewhere
 * else in memory, starting at ctx->dictionary with length
 * ctx->dictSize.
 * - usingDictCtx  : Everything concerning the preceding content is
 * in a separate context, pointed to by ctx->dictCtx.
 * ctx->dictionary, ctx->dictSize, and table entries
 * in the current context that refer to positions
 * preceding the beginning of the current compression are
 * ignored. Instead, ctx->dictCtx->dictionary and ctx->dictCtx
 * ->dictSize describe the location and size of the preceding
 * content, and matches are found by looking in the ctx
 * ->dictCtx->hashTable.
 */
enum lz4_dict_directive { NO_DICT = 0, WITH_PREFIX_64K, USING_EXT_DICT, USING_DICT_CTX };
enum lz4_dict_issue_directive { NO_DICT_ISSUE = 0, DICT_SMALL };

/* Compression functions */
static __always_inline u32 lz4_hash4(u32 sequence, enum lz4_table_type const table_type)
{
	const u32 hash_log = (table_type == BY_U16) ? LZ4_HASHLOG + 1 : LZ4_HASHLOG;

	return ((sequence * 2654435761U) >> ((MINMATCH * 8) - hash_log));
}

static __always_inline u32 lz4_hash5(u64 sequence, enum lz4_table_type const table_type)
{
	const u32 hash_log = (table_type == BY_U16) ? LZ4_HASHLOG + 1 : LZ4_HASHLOG;

	{
		const u64 prime8bytes = 11400714785074694791ULL;

		if (lz4_is_little_endian()) {
			const u64 prime5bytes = 889523592379ULL;

			return (u32)(((sequence << 24) * prime5bytes) >> (64 - hash_log));
		}
		return (u32)(((sequence >> 24) * prime8bytes) >> (64 - hash_log));
	}
}

static __always_inline u32 lz4_hash_position(const void *const p,
					     enum lz4_table_type const table_type)
{
	if ((sizeof(size_t) == 8) && table_type != BY_U16)
		return lz4_hash5(lz4_read_arch(p), table_type);

#ifdef LZ4_STATIC_LINKING_ONLY_ENDIANNESS_INDEPENDENT_OUTPUT
	return lz4_hash4(lz4_read_le32(p), table_type);
#else
	return lz4_hash4(lz4_read32(p), table_type);
#endif
}

static __always_inline void lz4_clear_hash(u32 h, void *table_base,
					   enum lz4_table_type const table_type)
{
	switch (table_type) {
	default:
		fallthrough;
	case CLEARED_TABLE: { /* illegal! */
		return;
	}
	case BY_PTR: {
		const u8 **hash_table = (const u8 **)table_base;

		hash_table[h] = NULL;
		return;
	}
	case BY_U32: {
		u32 *hash_table = (u32 *)table_base;

		hash_table[h] = 0;
		return;
	}
	case BY_U16: {
		u16 *hash_table = (u16 *)table_base;

		hash_table[h] = 0;
		return;
	}
	}
}

static __always_inline void lz4_clear_hash_range(const u8 *ip, const u8 *filled_ip,
						 void *table_base,
						 enum lz4_table_type table_type)
{
	const u8 *ptr;

	for (ptr = ip; ptr <= filled_ip; ++ptr) {
		u32 const h = lz4_hash_position(ptr, table_type);

		lz4_clear_hash(h, table_base, table_type);
	}
}

static __always_inline void lz4_put_index_on_hash(u32 idx, u32 h, void *table_base,
						  enum lz4_table_type const table_type)
{
	switch (table_type) {
	default:
		fallthrough;
	case CLEARED_TABLE:
		fallthrough;
	case BY_PTR: { /* illegal! */
		return;
	}
	case BY_U32: {
		u32 *hash_table = (u32 *)table_base;

		hash_table[h] = idx;
		return;
	}
	case BY_U16: {
		u16 *hash_table = (u16 *)table_base;

		hash_table[h] = (u16)idx;
		return;
	}
	}
}

/* LZ4_putPositionOnHash() : only used in byPtr mode */
static __always_inline void lz4_put_position_on_hash(const u8 *p, u32 h, void *table_base,
						     enum lz4_table_type const table_type)
{
	const u8 **const hash_table = (const u8 **)table_base;

	hash_table[h] = p;
}

/*
 * LZ4_putPosition() :
 * register position p : by pointer (byPtr), or by index relative to base (byU32, byU16)
 */
static __always_inline void lz4_put_position(const u8 *p, void *table_base,
					     enum lz4_table_type table_type, const u8 *base)
{
	u32 const h = lz4_hash_position(p, table_type);

	if (table_type == BY_PTR)
		lz4_put_position_on_hash(p, h, table_base, BY_PTR);
	else
		lz4_put_index_on_hash((u32)(p - base), h, table_base, table_type);
}

/*
 * LZ4_getIndexOnHash() :
 * Index of match position registered in hash table.
 * hash position must be calculated by using base+index, or dictBase+index.
 * Assumption 1 : only valid if tableType == byU32 or byU16.
 * Assumption 2 : h is presumed valid (within limits of hash table)
 */
static __always_inline u32 lz4_get_index_on_hash(u32 h, const void *table_base,
						 enum lz4_table_type table_type)
{
	BUILD_BUG_ON(!(LZ4_MEMORY_USAGE > 2));
	if (table_type == BY_U32) {
		const u32 *const hash_table = (const u32 *)table_base;

		return hash_table[h];
	}
	if (table_type == BY_U16) {
		const u16 *const hash_table = (const u16 *)table_base;

		return hash_table[h];
	}
	return 0; /* forbidden case */
}

static const u8 *lz4_get_position_on_hash(u32 h, const void *table_base,
					  enum lz4_table_type table_type)
{
	{
		const u8 *const *hash_table = (const u8 *const *)table_base;
		return hash_table[h];
	}
}

/*
 * beyond this input size (1 KB by default),
 * clearing the table is faster than rejecting its stale entries
 */
#define LZ4_CLEAR_TABLE_THRESHOLD ((int)(LZ4_HASHTABLESIZE / 16))

static __always_inline void lz4_prepare_table(struct lz4_stream_internal *const cctx,
					      const int input_size,
					      const enum lz4_table_type table_type)
{
	/*
	 * If the table hasn't been used, it's guaranteed to be zeroed out, and is
	 * therefore safe to use no matter what mode we're in. Otherwise, we figure
	 * out if it's safe to leave as is or whether it needs to be reset.
	 */
	if ((enum lz4_table_type)cctx->table_type != CLEARED_TABLE) {
		if ((enum lz4_table_type)cctx->table_type != table_type ||
		    (table_type == BY_U16 &&
		     cctx->current_offset + (unsigned int)input_size >= 0xFFFFU) ||
		    (table_type == BY_U32 && cctx->current_offset > LZ4_1G) ||
		    table_type == BY_PTR || input_size >= LZ4_CLEAR_TABLE_THRESHOLD) {
			MEM_INIT(cctx->hash_table, 0, LZ4_HASHTABLESIZE);
			cctx->current_offset = 0;
			cctx->table_type = (u32)CLEARED_TABLE;
		} else {
		}
	}

	/*
	 * Adding a gap, so all previous entries are > LZ4_DISTANCE_MAX back,
	 * is faster than compressing without a gap.
	 * However, compressing with currentOffset == 0 is faster still,
	 * so we preserve that case.
	 */
	if (cctx->current_offset != 0 && table_type == BY_U32)
		cctx->current_offset += LZ4_64K;

	/* Finally, clear history */
	cctx->dict_ctx = NULL;
	cctx->dictionary = NULL;
	cctx->dict_size = 0;
}

/* LZ4_match8() : the 8 bytes at p and q are equal */
static __always_inline int lz4_match8(const void *p, const void *q)
{
	if (sizeof(size_t) == 8)
		return lz4_read_arch(p) == lz4_read_arch(q);
	return (lz4_read32(p) == lz4_read32(q)) &&
	       (lz4_read32((const u8 *)p + 4) == lz4_read32((const u8 *)q + 4));
}

/* state of an extDict compression which resumes in prefix mode (see LZ4_compress_generic()) */
struct lz4_resume {
	const u8 *ip;
	u8 *op;
	u32 start_index;
};

/*
 * LZ4_compress_generic_validated() :
 * inlined, to ensure branches are decided at compilation time.
 * The following conditions are presumed already validated:
 * - source
 * - inputSize > 0
 */
static __always_inline int
lz4_compress_generic_validated(struct lz4_stream_internal *const cctx,
			       const char *const source, char *const dest,
			       const int input_size, int *input_consumed,
			       const int max_output_size,
			       const enum lz4_limited_output_directive output_directive,
			       const enum lz4_table_type table_type,
			       const enum lz4_dict_directive dict_directive,
			       const enum lz4_dict_issue_directive dict_issue,
			       const int acceleration,
			       struct lz4_resume *const suspend,
			       const struct lz4_resume *const resume)
{
	int result;
	const u8 *ip = resume ? resume->ip : (const u8 *)source;

	u32 const start_index = resume ? resume->start_index : cctx->current_offset;
	const u8 *base = (const u8 *)source - start_index;
	const u8 *low_limit;

	const struct lz4_stream_internal *dict_ctx =
		(const struct lz4_stream_internal *)cctx->dict_ctx;
	const u8 *const dictionary = dict_directive == USING_DICT_CTX ? dict_ctx->dictionary :
									cctx->dictionary;
	const u32 dict_size = dict_directive == USING_DICT_CTX ? dict_ctx->dict_size :
								 cctx->dict_size;
	const u32 dict_delta = (dict_directive == USING_DICT_CTX) ?
				       start_index - dict_ctx->current_offset :
				/*
				 * make indexes in dictCtx comparable with indexes in current
				 * context
				 */
				       0;

	int const maybe_ext_mem = (dict_directive == USING_EXT_DICT) ||
				  (dict_directive == USING_DICT_CTX);
	u32 const prefix_idx_limit =
		start_index - dict_size; /* used when dictDirective == dictSmall */
	const u8 *const dict_end = dictionary ? dictionary + dict_size : dictionary;
	const u8 *anchor = resume ? resume->ip : (const u8 *)source;
	const u8 *const iend = (const u8 *)source + input_size;
	/* set after the size check : would precede a small input */
	const u8 *mflimit_plus_one;
	const u8 *matchlimit;
	/* suspend : mflimitPlusOne, or earlier, where the dictionary gets out of reach */
	const u8 *seq_limit;

	/*
	 * the dictCtx currentOffset is indexed on the start of the dictionary,
	 * while a dictionary in the current context precedes the currentOffset
	 */
	const u8 *dict_base = (!dictionary) ? NULL :
			      (dict_directive == USING_DICT_CTX) ?
					      dictionary + dict_size - dict_ctx->current_offset :
					      dictionary + dict_size - start_index;

	u8 *op = resume ? resume->op : (u8 *)dest;
	u8 *const olimit = (u8 *)dest + max_output_size;

	u32 offset = 0;
	u32 forward_h;
	const u8 *filled_ip =
		NULL; /* fillOutput only ; set by catch up (resume : never with fillOutput) */

	/* Size too large (not within 64K limit) */
	/* only supported use case with byPtr */
	/*
	 * If init conditions are not met, we don't have to mark stream
	 * as having dirty context, since no action was taken yet
	 */
	/* Impossible to store anything */
	if (output_directive == FILL_OUTPUT && max_output_size < 1)
		return 0;

	/* resume : candidates are within source (see LZ4_compress_generic()) */
	low_limit = (const u8 *)source -
		    ((dict_directive == WITH_PREFIX_64K) && !resume ? dict_size : 0);

	if (!resume) { /* resume : context state already updated */
		/* Update context state */
		if (dict_directive == USING_DICT_CTX) {
			/* Subsequent linked blocks can't use the dictionary. */
			/* Instead, they use the block we just compressed. */
			cctx->dict_ctx = NULL;
			cctx->dict_size = (u32)input_size;
		} else {
			cctx->dict_size += (u32)input_size;
		}
		cctx->current_offset += (u32)input_size;
		cctx->table_type = (u32)table_type;

		if (input_size < lz4_min_length)
			/* Input too small, no compression (all literals) */
			goto _last_literals;
	}
	mflimit_plus_one = iend - MFLIMIT + 1;
	matchlimit = iend - LASTLITERALS;
	seq_limit = mflimit_plus_one;
	if ((suspend) &&
	    (input_size >
	     LZ4_DISTANCE_MAX + MFLIMIT - 1)) /* source + LZ4_DISTANCE_MAX < mflimitPlusOne */
		seq_limit = (const u8 *)source + LZ4_DISTANCE_MAX;

	if (resume)
		goto _resume;

	/* First Byte */
	lz4_put_position(ip, cctx->hash_table, table_type, base);
	ip++;
	forward_h = lz4_hash_position(ip, table_type);

	/* Main Loop */
	for (;;) {
		const u8 *match;
		u8 *token;

		/* Find a match */
		if (table_type == BY_PTR) {
			const u8 *forward_ip = ip;
			int step = 1;
			int search_match_nb = acceleration << lz4_skip_trigger;

			do {
				u32 const h = forward_h;

				ip = forward_ip;
				forward_ip += step;
				step = (search_match_nb++ >> lz4_skip_trigger);

				if (unlikely(forward_ip > mflimit_plus_one))
					goto _last_literals;

				match = lz4_get_position_on_hash(h, cctx->hash_table, table_type);
				forward_h = lz4_hash_position(forward_ip, table_type);
				lz4_put_position_on_hash(ip, h, cctx->hash_table, table_type);

			} while ((match + LZ4_DISTANCE_MAX < ip) ||
				 (lz4_read32(match) != lz4_read32(ip)));

		} else { /* byU32, byU16 */

			const u8 *forward_ip = ip;
			int step = 1;
			int search_match_nb = acceleration << lz4_skip_trigger;

			do {
				u32 const h = forward_h;
				u32 const cur_index = (u32)(forward_ip - base);
				u32 match_index =
					lz4_get_index_on_hash(h, cctx->hash_table, table_type);

				ip = forward_ip;
				forward_ip += step;
				step = (search_match_nb++ >> lz4_skip_trigger);

				if (unlikely(forward_ip > mflimit_plus_one))
					goto _last_literals;

				if (dict_directive == USING_DICT_CTX) {
					if (match_index < start_index) {
						/* there was no match, try the dictionary */

						match_index =
							lz4_get_index_on_hash(h,
									      dict_ctx->hash_table,
									      BY_U32);
						match = dict_base + match_index;
						match_index +=
							/*
							 * make dictCtx index comparable with
							 * current context
							 */
							dict_delta;
						low_limit = dictionary;
					} else {
						match = base + match_index;
						low_limit = (const u8 *)source;
					}
				} else if (dict_directive == USING_EXT_DICT) {
					/*
					 * select without branch : dictionary and prefix
					 * candidates alternate unpredictably.
					 * relative to dictEnd or source, within their buffers
					 * (base can be NULL)
					 */
					ptrdiff_t const rel_idx = (ptrdiff_t)match_index -
								  (ptrdiff_t)
								/* < 0 : within dictionary */
								  start_index;
					match = ((rel_idx < 0) ? dict_end : (const u8 *)source) +
						rel_idx;
				} else { /* single continuous memory segment */
					match = base + match_index;
				}
				forward_h = lz4_hash_position(forward_ip, table_type);
				lz4_put_index_on_hash(cur_index, h, cctx->hash_table, table_type);

				if (dict_issue == DICT_SMALL &&
				    match_index < prefix_idx_limit)
					continue;

				/*
				 * noDict : the candidate is within input, so it is compared
				 * before checking its distance :
				 * this order is faster (better branch prediction)
				 */

				if (dict_directive != NO_DICT &&
				    (table_type != BY_U16 ||
				     LZ4_DISTANCE_MAX < LZ4_DISTANCE_ABSOLUTE_MAX) &&
				    (match_index + LZ4_DISTANCE_MAX < cur_index))
					continue;

				if (lz4_read32(match) == lz4_read32(ip)) {
					if (dict_directive == NO_DICT &&
					    (table_type != BY_U16 ||
					     LZ4_DISTANCE_MAX < LZ4_DISTANCE_ABSOLUTE_MAX) &&
					    (match_index + LZ4_DISTANCE_MAX < cur_index))
						continue;
					/* match now expected within distance */
					if (maybe_ext_mem)
						offset = cur_index - match_index;
					if (dict_directive ==
					/* lowLimit : only needed once a match is found */
					    USING_EXT_DICT)
						low_limit = (match_index < start_index) ?
								    dictionary :
								    (const u8 *)source;
					break; /* match found */
				}

			} while (1);
		}

		/* Catch up */
		filled_ip = ip;
		/* this is always true as ip has been advanced before entering the main loop */
		if (match > low_limit && unlikely(ip[-1] == match[-1])) {
			do {
				ip--;
				match--;
			} while (((ip > anchor) & (match > low_limit)) &&
				 (unlikely(ip[-1] == match[-1])));
		}

		/* Encode Literals */
		{
			unsigned int const lit_length = (unsigned int)(ip - anchor);

			token = op++;
			if (output_directive == LIMITED_OUTPUT &&
			    unlikely(op + lit_length + (2 + 1 + LASTLITERALS) +
				     (lit_length / 255) > olimit)) {
				/*
				 * cannot compress within `dst` budget. Stored indexes in hash
				 * table are nonetheless fine
				 */
				return 0;
			}
			if (output_directive == FILL_OUTPUT &&
			    (unlikely(op + (lit_length + 240) / 255 /* litlen */ +
					      lit_length /* literals */ + 2 /* offset */ +
					      1 /* token */ + MFLIMIT -
					/*
					 * min last literals so last match is <= end - MFLIMIT
					 */
					      MINMATCH >
				      olimit))) {
				op--;
				goto _last_literals;
			}
			if (lit_length >= RUN_MASK) {
				unsigned int len = lit_length - RUN_MASK;
				*token = (RUN_MASK << ML_BITS);
				for (; len >= 255; len -= 255)
					*op++ = 255;
				*op++ = (u8)len;
			} else {
				*token = (u8)(lit_length << ML_BITS);
			}

			/* Copy Literals */
			lz4_wild_copy8(op, anchor, op + lit_length);
			op += lit_length;
		}

_next_match:
		/*
		 * at this stage, the following variables must be correctly set :
		 * - ip : at start of LZ operation
		 * - match : at start of previous pattern occurrence; can be within current
		 * prefix, or within extDict
		 * - offset : if maybe_ext_memSegment==1 (constant)
		 * - lowLimit : must be == dictionary to mean "match is within extDict"; must
		 * be == source otherwise
		 * - token and *token : position to write 4-bits for match length; higher
		 * 4-bits for literal length supposed already written
		 */

		if (output_directive == FILL_OUTPUT &&
		    (op + 2 /* offset */ + 1 /* token */ + MFLIMIT -
			     MINMATCH /* min last literals so last match is <= end - MFLIMIT */
		     > olimit)) {
			/*
			 * the match was too close to the end, rewind and go to last literals
			 */
			op = token;
			goto _last_literals;
		}

		/* Encode Offset */
		if (maybe_ext_mem) { /* static test */

			lz4_write_le16(op, (u16)offset);
			op += 2;
		} else {
			lz4_write_le16(op, (u16)(ip - match));
			op += 2;
		}

		/* Encode MatchLength */
		{
			unsigned int match_code;

			if ((dict_directive == USING_EXT_DICT ||
			     dict_directive == USING_DICT_CTX) &&
			    low_limit == dictionary /* match within extDict */) {
				const u8 *limit = ip + (dict_end - match);

				if (limit > matchlimit)
					limit = matchlimit;
				match_code = lz4_count(ip + MINMATCH, match + MINMATCH, limit);
				ip += (size_t)match_code + MINMATCH;
				if (ip == limit) {
					unsigned int const more =
						lz4_count(limit, (const u8 *)source, matchlimit);
					match_code += more;
					ip += more;
				}

			} else {
				match_code =
					lz4_count(ip + MINMATCH, match + MINMATCH, matchlimit);
				ip += (size_t)match_code + MINMATCH;
			}

			if ((output_directive) && /* Check output buffer overflow */
			    (unlikely(op + (1 + LASTLITERALS) + (match_code + 240) / 255 >
				      olimit))) {
				if (output_directive == FILL_OUTPUT) {
					/* Match description too long : reduce it */
					u32 new_match_code =
						15 /* in token */ -
						1 /* to avoid needing a zero byte */ +
						((u32)(olimit - op) - 1 - LASTLITERALS) * 255;
					ip -= match_code - new_match_code;

					match_code = new_match_code;
					if (unlikely(ip <= filled_ip))
						lz4_clear_hash_range(ip, filled_ip,
								     cctx->hash_table,
								     table_type);
				} else {
					/*
					 * cannot compress within `dst` budget. Stored indexes
					 * in hash table are nonetheless fine
					 */
					return 0;
				}
			}
			if (match_code >= ML_MASK) {
				*token += ML_MASK;
				match_code -= ML_MASK;
				lz4_write32(op, 0xFFFFFFFF);
				while (match_code >= 4 * 255) {
					op += 4;
					lz4_write32(op, 0xFFFFFFFF);
					match_code -= 4 * 255;
				}
				op += match_code / 255;
				*op++ = (u8)(match_code % 255);
			} else {
				*token += (u8)match_code;
			}
		}
		/* Ensure we have enough space for the last literals. */

		anchor = ip;

		/* Test end of chunk */
		if (ip >= seq_limit) {
			if (!suspend || ip >= mflimit_plus_one)
				break;
			/*
			 * extDict : from ip, all candidates (and catch up) are beyond reach of
			 * the dictionary :
			 * stop, to resume in prefix mode, which is faster
			 */
			suspend->ip = ip;
			suspend->op = op;
			suspend->start_index = start_index;
			return 0;
		}

_resume:
		/*
		 * Fill table, and test next position.
		 * First, the position after the previous occurrence of ip-1, if it matches 8+
		 * bytes :
		 * it breaks chains of short matches, which the table alone can produce on
		 * periodic data.
		 */
		if (table_type == BY_PTR) {
			u32 const h_prev = lz4_hash_position(ip - 1, table_type);
			const u8 *const prev =
				lz4_get_position_on_hash(h_prev, cctx->hash_table, table_type);
			u32 const h = lz4_hash_position(ip, table_type);

			lz4_put_position_on_hash(ip - 1, h_prev, cctx->hash_table, table_type);
			match = lz4_get_position_on_hash(h, cctx->hash_table, table_type);
			if ((prev + 1 + LZ4_DISTANCE_MAX >= ip) && lz4_match8(prev + 1, ip))
				match = prev + 1;
			lz4_put_position_on_hash(ip, h, cctx->hash_table, table_type);
			if ((match + LZ4_DISTANCE_MAX >= ip) &&
			    (lz4_read32(match) == lz4_read32(ip))) {
				token = op++;
				*token = 0;
				goto _next_match;
			}

		} else { /* byU32, byU16 */

			u32 const h = lz4_hash_position(ip, table_type);
			u32 const cur_index = (u32)(ip - base);
			u32 const h_prev = lz4_hash_position(ip - 1, table_type);
			u32 prev_index =
				lz4_get_index_on_hash(h_prev, cctx->hash_table, table_type);
			u32 match_index;

			lz4_put_index_on_hash(cur_index - 1, h_prev, cctx->hash_table,
					      table_type);
			if (dict_directive == USING_DICT_CTX && prev_index < start_index) {
				/* no occurrence in the current context : try the dictionary */
				prev_index = lz4_get_index_on_hash(h_prev, dict_ctx->hash_table,
								   BY_U32) +
					     dict_delta;
			}
			/*
			 * used table (small block, see LZ4_prepareTable()) : a stale entry
			 * yields the candidate of an empty slot of a cleared table (0), the
			 * position after the first one : the output doesn't depend on the
			 * table's history
			 */
			{
				int const used_table = (dict_directive == NO_DICT) &&
						       (dict_issue == DICT_SMALL);
				u32 const ctx_index =
					((used_table && (prev_index < start_index)) ?
						 start_index :
						 prev_index) +
					1;
				int const in_dict = (dict_directive == USING_EXT_DICT ||
						     dict_directive == USING_DICT_CTX) &&
						    (ctx_index < start_index);
				if ((dict_issue == DICT_SMALL ?
					     ctx_index >= prefix_idx_limit :
					     1) &&
				    ((table_type == BY_U16 &&
				      LZ4_DISTANCE_MAX == LZ4_DISTANCE_ABSOLUTE_MAX) ?
					     1 :
					     (ctx_index + LZ4_DISTANCE_MAX >= cur_index)) &&
				    (!in_dict || (ctx_index + 8 <= start_index)) &&

				    lz4_match8(in_dict ? dict_base + (ctx_index - dict_delta) :
							 base + ctx_index,
					       ip)) {
					match_index = ctx_index;
				} else {
					match_index = lz4_get_index_on_hash(h, cctx->hash_table,
									    table_type);
					if (dict_directive == USING_DICT_CTX &&
					    match_index < start_index)
						match_index =
							lz4_get_index_on_hash(h,
									      dict_ctx->hash_table,
									      BY_U32) +
							dict_delta;
				}
			}

			if (dict_directive == USING_EXT_DICT) { /* select without branch */
				ptrdiff_t const rel_idx =
					(ptrdiff_t)match_index -
					(ptrdiff_t)start_index; /* < 0 : within dictionary */
				match = ((rel_idx < 0) ? dict_end : (const u8 *)source) + rel_idx;
			} else if ((dict_directive == USING_DICT_CTX) &&
				   (match_index < start_index)) {
				match = dict_base + (match_index - dict_delta);
				low_limit = dictionary; /* required for match length counter */
			} else {
				match = base + match_index;
				if (dict_directive == USING_DICT_CTX)
					low_limit = (const u8 *)
						source; /* required for match length counter */
			}
			lz4_put_index_on_hash(cur_index, h, cctx->hash_table, table_type);

			if ((dict_issue == DICT_SMALL ? match_index >= prefix_idx_limit :
							  1) &&
			    ((table_type == BY_U16 &&
			      LZ4_DISTANCE_MAX == LZ4_DISTANCE_ABSOLUTE_MAX) ?
				     1 :
				     (match_index + LZ4_DISTANCE_MAX >= cur_index)) &&
			    (lz4_read32(match) == lz4_read32(ip))) {
				token = op++;
				*token = 0;
				if (maybe_ext_mem)
					offset = cur_index - match_index;
				if (dict_directive == USING_EXT_DICT)
					low_limit = (match_index < start_index) ? dictionary :
										  (const u8 *)
							/*
							 * required for match length
							 * counter
							 */
							    source;

				goto _next_match;
			}
		}

		/* Prepare next loop */
		forward_h = lz4_hash_position(++ip, table_type);
	}

_last_literals:
	/* Encode Last Literals */
	{
		size_t last_run = (size_t)(iend - anchor);

		if ((output_directive) && /* Check output buffer overflow */
		    (op + last_run + 1 + ((last_run + 255 - RUN_MASK) / 255) > olimit)) {
			if (output_directive == FILL_OUTPUT) {
				/* adapt lastRun to fill 'dst' */

				last_run = (size_t)(olimit - op) - 1 /* token */;
				last_run -= (last_run + 256 - RUN_MASK) /
					    256; /* additional length tokens */
			} else {
				/*
				 * cannot compress within `dst` budget. Stored indexes in hash
				 * table are nonetheless fine
				 */
				return 0;
			}
		}

		if (last_run >= RUN_MASK) {
			size_t accumulator = last_run - RUN_MASK;
			*op++ = RUN_MASK << ML_BITS;
			for (; accumulator >= 255; accumulator -= 255)
				*op++ = 255;
			*op++ = (u8)accumulator;
		} else {
			*op++ = (u8)(last_run << ML_BITS);
		}
		LZ4_memcpy(op, anchor, last_run);
		ip = anchor + last_run;
		op += last_run;
	}

	if (output_directive == FILL_OUTPUT)
		*input_consumed = (int)(((const char *)ip) - source);
	result = (int)(((char *)op) - dest);

	return result;
}

/*
 * second part of an extDict compression, in prefix mode (see LZ4_compress_generic()).
 * not inlined : a single instance serves all invocations
 */
static noinline int lz4_compress_resume_with_prefix(struct lz4_stream_internal *cctx,
						    const char *src, char *dst, int src_size,
						    int dst_capacity, int acceleration,
						    const struct lz4_resume *state)
{
	return lz4_compress_generic_validated(cctx, src, dst, src_size, NULL, dst_capacity,
					      LIMITED_OUTPUT, BY_U32, WITH_PREFIX_64K,
					      NO_DICT_ISSUE, acceleration, NULL, state);
}

/*
 * LZ4_compress_generic() :
 * inlined, to ensure branches are decided at compilation time;
 * takes care of src == (NULL, 0)
 * and forward the rest to LZ4_compress_generic_validated
 */
static __always_inline int
lz4_compress_generic(struct lz4_stream_internal *const cctx,
		     const char *const src, char *const dst,
		     const int src_size, int *input_consumed,
		     const int dst_capacity,
		     const enum lz4_limited_output_directive output_directive,
		     const enum lz4_table_type table_type,
		     const enum lz4_dict_directive dict_directive,
		     const enum lz4_dict_issue_directive dict_issue,
		     const int acceleration)
{
	/* Unsupported srcSize, too large (or negative) */
	if ((u32)src_size > (u32)LZ4_MAX_INPUT_SIZE)
		return 0;
	if (src_size == 0) { /* !src supported if srcSize == 0 */
		if (output_directive != NOT_LIMITED && dst_capacity <= 0)
			return 0; /* no output, can't write anything */

		dst[0] = 0;
		if (output_directive == FILL_OUTPUT)
			*input_consumed = 0;
		return 1;
	}

	if (dict_directive == USING_EXT_DICT && dict_issue == NO_DICT_ISSUE) {
		/*
		 * beyond LZ4_DISTANCE_MAX, the dictionary is out of reach : the rest of the
		 * input is compressed in prefix mode
		 */
		struct lz4_resume state;
		int result;

		state.ip = NULL;
		result = lz4_compress_generic_validated(cctx, src, dst, src_size, input_consumed,
							dst_capacity, output_directive,
							table_type, USING_EXT_DICT, NO_DICT_ISSUE,
							acceleration, &state, NULL);
		if (!state.ip)
			return result; /* completed (or failed) in extDict mode */
		/* notLimited : dst is presumed large enough for LZ4_compressBound() */
		return lz4_compress_resume_with_prefix(cctx, src, dst, src_size,
						       (output_directive == NOT_LIMITED) ?
							       LZ4_COMPRESSBOUND(src_size) :
							       dst_capacity,
						       acceleration, &state);
	}

	return lz4_compress_generic_validated(cctx, src, dst, src_size,
					      input_consumed, dst_capacity,
					      output_directive, table_type,
					      dict_directive, dict_issue,
					      acceleration, NULL, NULL);
}

/* values < 1 select the default, values > LZ4_ACCELERATION_MAX are capped */
static int lz4_clamp_acceleration(int acceleration)
{
	if (acceleration < 1)
		return LZ4_ACCELERATION_DEFAULT;
	if (acceleration > LZ4_ACCELERATION_MAX)
		return LZ4_ACCELERATION_MAX;
	return acceleration;
}

/*
 * table type for inputs too large for byU16.
 * byPtr (32-bit only) requires src > LZ4_DISTANCE_MAX,
 * so that empty (NULL) entries are always beyond the maximum distance
 */
static enum lz4_table_type lz4_large_input_table_type(const char *src)
{
	(void)src; /* unused on 64-bit systems */
	return ((sizeof(void *) == 4) && ((uintptr_t)src > LZ4_DISTANCE_MAX)) ? BY_PTR : BY_U32;
}

/* outputDirective must be a compile-time constant */
static __always_inline int
lz4_compress_fast_reset_generic(struct lz4_stream_internal *const ctx, const char *const src,
				char *const dst, const int src_size, const int dst_capacity,
				const enum lz4_limited_output_directive output_directive,
				const int acceleration)
{
	if (src_size < lz4_64k_limit) {
		lz4_prepare_table(ctx, src_size, BY_U16);
		if (ctx->current_offset) { /* table re-used : stale entries must be rejected */
			return lz4_compress_generic(ctx, src, dst, src_size, NULL, dst_capacity,
						    output_directive, BY_U16, NO_DICT, DICT_SMALL,
						    acceleration);
		} else {
			return lz4_compress_generic(ctx, src, dst, src_size, NULL, dst_capacity,
						    output_directive, BY_U16, NO_DICT,
						    NO_DICT_ISSUE, acceleration);
		}
	} else {
		const enum lz4_table_type table_type = lz4_large_input_table_type(src);

		lz4_prepare_table(ctx, src_size, table_type);
		return lz4_compress_generic(ctx, src, dst, src_size, NULL, dst_capacity,
					    output_directive, table_type, NO_DICT, NO_DICT_ISSUE,
					    acceleration);
	}
}

static LZ4_stream_t *lz4_init_stream(void *buffer, size_t size);

static int lz4_compress_fast_ext_state(void *state, const char *source, char *dest,
				       int input_size, int max_output_size, int acceleration)
{
	/* a freshly initialized state is valid for _fastReset() */
	LZ4_stream_t *const s = lz4_init_stream(state, sizeof(LZ4_stream_t));

	return LZ4_compress_fast_extState_fastReset(s, source, dest, input_size, max_output_size,
						    acceleration);
}

/*
 * LZ4_compress_fast_extState_fastReset() :
 * A variant of LZ4_compress_fast_extState().
 *
 * Using this variant avoids an expensive initialization step. It is only safe
 * to call if the state buffer is known to be correctly initialized already
 * (see comment in lz4.h on LZ4_resetStream_fast() for a definition of
 * "correctly initialized").
 */
int LZ4_compress_fast_extState_fastReset(void *state, const char *src, char *dst, int src_size,
					 int dst_capacity, int acceleration)
{
	struct lz4_stream_internal *const ctx = &((LZ4_stream_t *)state)->internal_donotuse;

	acceleration = lz4_clamp_acceleration(acceleration);

	if (dst_capacity >= LZ4_compressBound(src_size)) {
		return lz4_compress_fast_reset_generic(ctx, src, dst, src_size, 0, NOT_LIMITED,
						       acceleration);
	} else {
		return lz4_compress_fast_reset_generic(ctx, src, dst, src_size, dst_capacity,
						       LIMITED_OUTPUT, acceleration);
	}
}

int LZ4_compress_fast(const char *src, char *dest, int src_size, int dst_capacity,
		      int acceleration, void *wrkmem)
{
	return lz4_compress_fast_ext_state(wrkmem, src, dest, src_size, dst_capacity,
					   acceleration);
}
EXPORT_SYMBOL(LZ4_compress_fast);

int LZ4_compress_default(const char *src, char *dst, int src_size, int dst_capacity, void *wrkmem)
{
	return lz4_compress_fast_ext_state(wrkmem, src, dst, src_size, dst_capacity, 1);
}
EXPORT_SYMBOL(LZ4_compress_default);

/*
 * Note!: This function leaves the stream in an unclean/broken state
 * It is not safe to subsequently use the same state with a _fastReset() or
 * _continue() call without resetting it.
 */
static int lz4_compress_dest_size_ext_state_internal(LZ4_stream_t *state, const char *src,
						     char *dst, int *src_size_ptr,
						     int target_dst_size, int acceleration)
{
	lz4_init_stream(state, sizeof(*state));

	acceleration = lz4_clamp_acceleration(acceleration);

	if (target_dst_size >=
	    LZ4_compressBound(*src_size_ptr)) { /* compression success is guaranteed */
		return LZ4_compress_fast_extState_fastReset(state, src, dst, *src_size_ptr,
							    target_dst_size, acceleration);
	} else {
		if (*src_size_ptr < lz4_64k_limit) {
			return lz4_compress_generic(&state->internal_donotuse, src, dst,
						    *src_size_ptr, src_size_ptr, target_dst_size,
						    FILL_OUTPUT, BY_U16, NO_DICT, NO_DICT_ISSUE,
						    acceleration);
		} else {
			return lz4_compress_generic(&state->internal_donotuse, src, dst,
						    *src_size_ptr, src_size_ptr, target_dst_size,
						    FILL_OUTPUT, lz4_large_input_table_type(src),
						    NO_DICT, NO_DICT_ISSUE, acceleration);
		}
	}
}

int LZ4_compress_destSize_extState(void *state, const char *src, char *dst, int *src_size_ptr,
				   int target_dst_size, int acceleration)
{
	int const r =
		lz4_compress_dest_size_ext_state_internal((LZ4_stream_t *)state, src, dst,
							  src_size_ptr, target_dst_size,
							  acceleration);
	/* clean the state on exit */
	lz4_init_stream(state, sizeof(LZ4_stream_t));
	return r;
}
EXPORT_SYMBOL(LZ4_compress_destSize_extState);

/* Streaming functions */

static size_t lz4_stream_t_alignment(void)
{
#if LZ4_ALIGN_TEST
	return __alignof__(LZ4_stream_t);
#else
	return 1;
#endif
}

static LZ4_stream_t *lz4_init_stream(void *buffer, size_t size)
{
	if (!buffer)
		return NULL;
	if (size < sizeof(LZ4_stream_t))
		return NULL;
	if (!lz4_is_aligned(buffer, lz4_stream_t_alignment()))
		return NULL;
	MEM_INIT(buffer, 0, sizeof(struct lz4_stream_internal));
	return (LZ4_stream_t *)buffer;
}

/*
 * resetStream is now deprecated,
 * prefer initStream() which is more general
 */
static void lz4_reset_stream(LZ4_stream_t *lz4_stream)
{
	MEM_INIT(lz4_stream, 0, sizeof(struct lz4_stream_internal));
}

enum lz4_load_dict_mode { LD_FAST, LD_SLOW };
#define HASH_UNIT sizeof(size_t)
static int lz4_load_dict_internal(LZ4_stream_t *lz4_dict, const char *dictionary, int dict_size,
				  enum lz4_load_dict_mode _ld)
{
	struct lz4_stream_internal *const dict = &lz4_dict->internal_donotuse;
	const enum lz4_table_type table_type = BY_U32;
	const u8 *p = (const u8 *)dictionary;
	const u8 *const dict_end = p + dict_size;
	u32 idx32;

	/*
	 * It's necessary to reset the context,
	 * and not just continue it with prepareTable()
	 * to avoid any risk of generating overflowing matchIndex
	 * when compressing using this dictionary
	 */
	lz4_reset_stream(lz4_dict);

	/*
	 * We always increment the offset by LZ4_64K, since, if the dict is longer,
	 * we truncate it to the last 64k, and if it's shorter, we still want to
	 * advance by a whole window length so we can provide the guarantee that
	 * there are only valid offsets in the window, which allows an optimization
	 * in LZ4_compress_fast_continue() where it uses noDictIssue even when the
	 * dictionary isn't a full 64k.
	 */
	dict->current_offset += LZ4_64K;
	/*
	 * no longer a cleared table : LZ4_prepareTable() must check it,
	 * even when the dictionary is too small to be used
	 */
	dict->table_type = (u32)table_type;

	if (dict_size < (int)HASH_UNIT)
		return 0;

	if ((dict_end - p) > LZ4_64K)
		p = dict_end - LZ4_64K;
	dict->dictionary = p;
	dict->dict_size = (u32)(dict_end - p);
	idx32 = dict->current_offset - dict->dict_size;

	while (p <= dict_end - HASH_UNIT) {
		u32 const h = lz4_hash_position(p, table_type);
		/* Note: overwriting => favors positions end of dictionary */
		lz4_put_index_on_hash(idx32, h, dict->hash_table, table_type);
		p += 3;
		idx32 += 3;
	}

	if (_ld == LD_SLOW) {
		/*
		 * Fill hash table with additional references, to improve compression
		 * capability
		 */
		p = dict->dictionary;
		idx32 = dict->current_offset - dict->dict_size;
		while (p <= dict_end - HASH_UNIT) {
			u32 const h = lz4_hash_position(p, table_type);
			u32 const limit = dict->current_offset - LZ4_64K;

			if (lz4_get_index_on_hash(h, dict->hash_table, table_type) <= limit) {
				/*
				 * Note: not overwriting => favors positions beginning of
				 * dictionary
				 */
				lz4_put_index_on_hash(idx32, h, dict->hash_table, table_type);
			}
			p++;
			idx32++;
		}
	}

	return (int)dict->dict_size;
}

int LZ4_loadDict(LZ4_stream_t *lz4_dict, const char *dictionary, int dict_size)
{
	return lz4_load_dict_internal(lz4_dict, dictionary, dict_size, LD_FAST);
}
EXPORT_SYMBOL(LZ4_loadDict);

void LZ4_attach_dictionary(LZ4_stream_t *working_stream, const LZ4_stream_t *dictionary_stream)
{
	const struct lz4_stream_internal *dict_ctx =
		(!dictionary_stream) ? NULL : &dictionary_stream->internal_donotuse;

	if (dict_ctx) {
		/*
		 * If the current offset is zero, we will never look in the
		 * external dictionary context, since there is no value a table
		 * entry can take that indicate a miss. In that case, we need
		 * to bump the offset to something non-zero.
		 */
		if (working_stream->internal_donotuse.current_offset == 0) {
			working_stream->internal_donotuse.current_offset = LZ4_64K;
			/* no longer a cleared table : LZ4_prepareTable() must check it */
			working_stream->internal_donotuse.table_type = (u32)BY_U32;
		}

		/* Don't actually attach an empty dictionary. */
		if (dict_ctx->dict_size == 0)
			dict_ctx = NULL;
	}
	working_stream->internal_donotuse.dict_ctx = dict_ctx;
}

static void lz4_renorm_dict_t(struct lz4_stream_internal *lz4_dict, int next_size)
{
	if (lz4_dict->current_offset + (unsigned int)next_size >
	    0x80000000) { /* potential ptrdiff_t overflow (32-bits mode) */
		/* rescale hash table */
		u32 const delta = lz4_dict->current_offset - LZ4_64K;
		const u8 *dict_end = lz4_dict->dictionary + lz4_dict->dict_size;
		int i;

		for (i = 0; i < (int)LZ4_HASH_SIZE_U32; i++) {
			if (lz4_dict->hash_table[i] < delta)
				lz4_dict->hash_table[i] = 0;
			else
				lz4_dict->hash_table[i] -= delta;
		}
		lz4_dict->current_offset = LZ4_64K;
		if (lz4_dict->dict_size > LZ4_64K)
			lz4_dict->dict_size = LZ4_64K;
		lz4_dict->dictionary = dict_end - lz4_dict->dict_size;
	}
}

/*
 * The history covers neither the full window (LZ4_64K) nor all positions since the start of
 * indexes :
 * the table may contain stale entries, from before the history, which must be rejected
 * (dictSmall).
 */
static int lz4_is_dict_small(const struct lz4_stream_internal *stream_ptr)
{
	return (stream_ptr->dict_size < LZ4_64K) &&
	       (stream_ptr->dict_size < stream_ptr->current_offset);
}

/*
 * from this input size (2 KB by default, at most LZ4_4K),
 * copying the tables of an attached dictionary is faster than looking into both tables.
 * The copy cost follows the table size.
 */
#define LZ4_DICTCTX_COPY_THRESHOLD \
	((int)((LZ4_HASHTABLESIZE / 8 < LZ4_4K) ? (LZ4_HASHTABLESIZE / 8) : LZ4_4K))

int LZ4_compress_fast_continue(LZ4_stream_t *lz4_stream, const char *source, char *dest,
			       int input_size, int max_output_size, int acceleration)
{
	const enum lz4_table_type table_type = BY_U32;
	struct lz4_stream_internal *const stream_ptr = &lz4_stream->internal_donotuse;
	const char *dict_end = stream_ptr->dict_size ? (const char *)stream_ptr->dictionary +
							       stream_ptr->dict_size :
						       NULL;

	/* new stream (no history) : clear the table beyond LZ4_CLEAR_TABLE_THRESHOLD */
	if (stream_ptr->dict_size == 0 && !stream_ptr->dict_ctx &&
	    input_size >= LZ4_CLEAR_TABLE_THRESHOLD)
		lz4_prepare_table(stream_ptr, input_size, BY_U32);

	lz4_renorm_dict_t(stream_ptr, input_size); /* fix index overflow */
	acceleration = lz4_clamp_acceleration(acceleration);

	/* invalidate tiny dictionaries */
	if (stream_ptr->dict_size < 4 && dict_end != source &&
	    input_size > 0 && !stream_ptr->dict_ctx) {
		/* remove dictionary existence from history, to employ faster prefix mode */
		stream_ptr->dict_size = 0;
		stream_ptr->dictionary = (const u8 *)source;
		dict_end = source;
	}

	/* Check overlapping input/dictionary space */
	{
		const char *const source_end = source + input_size;

		if ((source_end > (const char *)stream_ptr->dictionary) && source < dict_end) {
			/* only the part of the dictionary beyond input remains */
			stream_ptr->dict_size =
				(source_end < dict_end) ? (u32)(dict_end - source_end) : 0;
			if (stream_ptr->dict_size > LZ4_64K)
				stream_ptr->dict_size = LZ4_64K;
			if (stream_ptr->dict_size < 4)
				stream_ptr->dict_size = 0;
			stream_ptr->dictionary = (const u8 *)dict_end - stream_ptr->dict_size;
		}
	}

	/* prefix mode : source data follows dictionary */
	if (dict_end == source) {
		if (lz4_is_dict_small(stream_ptr))
			return lz4_compress_generic(stream_ptr, source, dest, input_size, NULL,
						    max_output_size, LIMITED_OUTPUT, table_type,
						    WITH_PREFIX_64K, DICT_SMALL, acceleration);
		else
			return lz4_compress_generic(stream_ptr, source, dest, input_size, NULL,
						    max_output_size, LIMITED_OUTPUT, table_type,
						    WITH_PREFIX_64K, NO_DICT_ISSUE, acceleration);
	}

	/* external dictionary mode */
	{
		int result;

		if (stream_ptr->dict_ctx) {
			/*
			 * We depend here on the fact that dictCtx'es (produced by
			 * LZ4_loadDict) guarantee that their tables contain no references
			 * to offsets between dictCtx->currentOffset - LZ4_64K and
			 * dictCtx->currentOffset - dictCtx->dictSize. This makes it safe
			 * to use noDictIssue even when the dict isn't a full LZ4_64K.
			 */
			if (input_size >= LZ4_DICTCTX_COPY_THRESHOLD) {
				/*
				 * For compressing large blobs, it is faster to pay the setup
				 * cost to copy the dictionary's tables into the active
				 * context,
				 * so that the compression loop is only looking into one table.
				 */
				LZ4_memcpy(stream_ptr, stream_ptr->dict_ctx, sizeof(*stream_ptr));
				result = lz4_compress_generic(stream_ptr, source, dest,
							      input_size, NULL, max_output_size,
							      LIMITED_OUTPUT, table_type,
							      USING_EXT_DICT, NO_DICT_ISSUE,
							      acceleration);
			} else {
				result = lz4_compress_generic(stream_ptr, source, dest,
							      input_size, NULL, max_output_size,
							      LIMITED_OUTPUT, table_type,
							      USING_DICT_CTX, NO_DICT_ISSUE,
							      acceleration);
			}
		} else { /* external dictionary in the current context */
			if (lz4_is_dict_small(stream_ptr)) {
				result = lz4_compress_generic(stream_ptr, source, dest,
							      input_size, NULL, max_output_size,
							      LIMITED_OUTPUT, table_type,
							      USING_EXT_DICT, DICT_SMALL,
							      acceleration);
			} else {
				result = lz4_compress_generic(stream_ptr, source, dest,
							      input_size, NULL, max_output_size,
							      LIMITED_OUTPUT, table_type,
							      USING_EXT_DICT, NO_DICT_ISSUE,
							      acceleration);
			}
		}
		stream_ptr->dictionary = (const u8 *)source;
		stream_ptr->dict_size = (u32)input_size;
		return result;
	}
}
EXPORT_SYMBOL(LZ4_compress_fast_continue);

/*
 * LZ4_saveDict() :
 * If previously compressed data block is not guaranteed to remain available at its memory
 * location,
 * save it into a safer place (char* safeBuffer).
 * Note : no need to call LZ4_loadDict() afterwards, dictionary is immediately usable,
 * one can therefore call LZ4_compress_fast_continue() right after.
 * @return : saved dictionary size in bytes (necessarily <= dictSize), or 0 if error.
 */
int LZ4_saveDict(LZ4_stream_t *lz4_dict, char *safe_buffer, int dict_size)
{
	struct lz4_stream_internal *const dict = &lz4_dict->internal_donotuse;

	if (dict_size < 0)
		dict_size = 0; /* invalid : save nothing, like LZ4_saveDictHC() */
	/* useless to define a dictionary > LZ4_64K */
	if ((u32)dict_size > LZ4_64K)
		dict_size = LZ4_64K;
	if ((u32)dict_size > dict->dict_size)
		dict_size = (int)dict->dict_size;

	if (dict_size > 0) {
		const u8 *const previous_dict_end = dict->dictionary + dict->dict_size;

		LZ4_memmove(safe_buffer, previous_dict_end - dict_size, (size_t)dict_size);
	}

	dict->dictionary = (const u8 *)safe_buffer;
	dict->dict_size = (u32)dict_size;

	return dict_size;
}
EXPORT_SYMBOL(LZ4_saveDict);

/* Decompression functions */

enum lz4_early_end_directive { DECODE_FULL_BLOCK = 0, PARTIAL_DECODE = 1 };

#undef MIN

/*
 * variant for decompress_unsafe()
 * does not know end of input
 * presumes input is well formed
 * note : will consume at least one byte
 */
static size_t read_long_length_no_check(const u8 **pp)
{
	size_t b, l = 0;

	do {
		b = **pp;
		(*pp)++;
		l += b;
	} while (b == 255);

	return l;
}

/*
 * core decoder variant for LZ4_decompress_fast*()
 * for legacy support only : these entry points are deprecated.
 * - Presumes input is correctly formed (no defense vs malformed inputs)
 * - Does not know input size (presume input buffer is "large enough")
 * - Decompress a full block (only)
 * @return : nb of bytes read from input.
 * Note : this variant is not optimized for speed, just for maintenance.
 * the goal is to remove support of decompress_fast*() variants by v2.0
 */
static __always_inline int
lz4_decompress_unsafe_generic(const u8 *const istart, u8 *const ostart,
			      int decompressed_size, size_t prefix_size,
			      const u8 *const dict_start, const size_t dict_size)
{
	const u8 *ip = istart;
	u8 *op = (u8 *)ostart;
	u8 *oend;
	const u8 *const prefix_start = ostart - prefix_size;

	if (decompressed_size < 0)
		return -1;
	oend = ostart + decompressed_size;

	while (1) {
		/* start new sequence */
		unsigned int token = *ip++;

		/* literals */
		{
			size_t ll = token >> ML_BITS;

			if (ll == 15) {
				/* long literal length */
				ll += read_long_length_no_check(&ip);
			}
			if ((size_t)(oend - op) < ll)
				return -1; /* output buffer overflow */
			LZ4_memmove(op, ip, ll); /* support in-place decompression */
			op += ll;
			ip += ll;
			if ((size_t)(oend - op) < MFLIMIT) {
				if (op == oend)
					break; /* end of block */

				/*
				 * incorrect end of block :
				 * last match must start at least MFLIMIT==12 bytes before end
				 * of output block
				 */
				return -1;
			}
		}

		/* match */
		{
			size_t ml = token & 15;
			size_t const offset = lz4_read_le16(ip);

			ip += 2;

			if (ml == 15) {
				/* long literal length */
				ml += read_long_length_no_check(&ip);
			}
			ml += MINMATCH;

			if ((size_t)(oend - op) < ml)
				return -1; /* output buffer overflow */

			{
				const u8 *match = op - offset;

				/* out of range */
				if (offset > (size_t)(op - prefix_start) + dict_size)
					return -1;

				/* check special case : extDict */
				if (offset > (size_t)(op - prefix_start)) {
					/* extDict scenario */
					const u8 *const dict_end = dict_start + dict_size;
					const u8 *ext_match =
						dict_end - (offset - (size_t)(op - prefix_start));
					size_t const extml = (size_t)(dict_end - ext_match);

					if (extml > ml) {
						/* match entirely within extDict */
						LZ4_memmove(op, ext_match, ml);
						op += ml;
						ml = 0;
					} else {
						/* match split between extDict & prefix */
						LZ4_memmove(op, ext_match, extml);
						op += extml;
						ml -= extml;
					}
					match = prefix_start;
				}

				/* match copy - slow variant, supporting overlap copy */
				{
					size_t u;

					for (u = 0; u < ml; u++)
						op[u] = match[u];
				}
			}
			op += ml;
			if ((size_t)(oend - op) < LASTLITERALS) {
				/*
				 * incorrect end of block :
				 * last match must stop at least LASTLITERALS==5 bytes before
				 * end of output block
				 */
				return -1;
			}
		} /* match */
	} /* main loop */
	return (int)(ip - istart);
}

/*
 * Read the variable-length literal or match length.
 *
 * @ipPtr : pointer to input pointer, will be advanced
 * @ilimit : read is forbidden beyond this position (must be within input buffer)
 */
static const size_t rvl_error = (size_t)(-1);
static __always_inline size_t read_variable_length(const u8 **ip_ptr, const u8 *ilimit)
{
	size_t s, length = 0;

	if (unlikely((*ip_ptr) >= ilimit)) { /* read limit reached */
		return rvl_error;
	}
	s = **ip_ptr;
	(*ip_ptr)++;
	length += s;
	if (likely(s != 255))
		return length;
	do {
		if (unlikely((*ip_ptr) >= ilimit)) { /* read limit reached */
			return rvl_error;
		}
		s = **ip_ptr;
		(*ip_ptr)++;
		length += s;
		/* accumulator overflow detection (32-bit mode only) */
		if ((sizeof(length) < 8) && unlikely(length > ((size_t)(-1) / 2)))
			return rvl_error;
	} while (s == 255);

	return length;
}

/*
 * LZ4_copyMatchExact() :
 * copy a match of length bytes from match to op (match < op, overlap allowed),
 * writing nothing beyond op+length. Invalid offset 0 (match == op) produces 0 bytes.
 * Not inlined : rarely used, its memcpy() calls would burden the decoder's hot loops.
 * @return : output position after the match
 */
static noinline u8 *lz4_copy_match_exact(u8 *op, const u8 *match, size_t length)
{
	if (unlikely(match ==
		/* invalid offset 0 : clear the match segment, see doc/lz4_Block_format.md */
		     op)) {
		MEM_INIT(op, 0, length);
		return op + length;
	}
	/*
	 * bytes from match to op repeat with period (op-match) :
	 * copy all of them, so the distance doubles at each round.
	 * Beyond 2 KB, keep the distance : larger copies of just written data are slower
	 */
	while (length > (size_t)(op - match)) {
		size_t const available = (size_t)(op - match);

		LZ4_memcpy(op, match, available);
		op += available;
		length -= available;
		if (available >= 2048)
			match += available;
	}
	LZ4_memcpy(op, match, length);
	return op + length;
}

/*
 * LZ4_copyExtDictMatch() :
 * copy a match starting within the external dictionary (match < lowPrefix),
 * possibly stretching into the current block.
 * @return : output position after the match
 */
static __always_inline u8 *lz4_copy_ext_dict_match(u8 *op, const u8 *match, size_t length,
						   const u8 *low_prefix, const u8 *dict_end)
{
	if (length <= (size_t)(low_prefix - match)) {
		/* match fits entirely within external dictionary : just copy */
		LZ4_memmove(op, dict_end - (low_prefix - match), length);
		return op + length;
	}
	/* match stretches into both external dictionary and current block */
	size_t const copy_size = (size_t)(low_prefix - match);

	LZ4_memcpy(op, dict_end - copy_size, copy_size);
	return lz4_copy_match_exact(op + copy_size, low_prefix, length - copy_size);
}

/*
 * LZ4_decompress_generic() :
 * This generic decompression function covers all use cases.
 * It shall be instantiated several times, using different sets of directives.
 * Note that it is important for performance that this function really get inlined,
 * in order to remove useless branches during compilation optimization.
 */
static __always_inline int
__lz4_decompress_generic(const char *const src, char *const dst, const u8 *ip,
			 u8 *op, int src_size, int output_size,
			 enum lz4_early_end_directive partial_decoding,
			 enum lz4_dict_directive dict,
			 const u8 *const low_prefix,
			 const u8 *const dict_start, const size_t dict_size)
{
	if (!src || output_size < 0)
		return -1;

	{
		const u8 *const iend = (const u8 *)src + src_size;
		u8 *const oend = (u8 *)dst + output_size;

		const u8 *const dict_end = (!dict_start) ? NULL : dict_start + dict_size;

		/* withPrefix64k : offset <= 65535 can't reach beyond the LZ4_64K prefix */
		const int check_offset = (dict != WITH_PREFIX_64K) &&
					 (dict_size < (int)(LZ4_64K));

		/* Set up the "end" pointers for the shortcut. */
		const u8 *const shortiend = iend - 14 /* maxLL */ - 2 /* offset */;
		const u8 *const shortoend = oend - 14 /* maxLL */ - 18 /* maxML */;

		/*
		 * shared by both loops : the fast loop can hand over a decoded match
		 * (safe_match_copy)
		 */
		const u8 *match;
		size_t offset;
		size_t ml; /* match length */

		/* Special cases */

		if (unlikely(output_size == 0)) {
			/* Empty output buffer */
			if (partial_decoding)
				return 0;
			if (src_size == 1 && (*ip == 0))
				return 0; /* empty block */
			return (src_size > 1) ? -2 : -1; /* -2 : output buffer too small */
		}
		if (unlikely(src_size <= 0))
			return -1;

		/*
		 * LZ4_FAST_DEC_LOOP:
		 * designed for modern OoO performance cpus,
		 * where copying reliably 32-bytes is preferable to an unpredictable branch.
		 * note : fast loop may show a regression for some client arm chips.
		 */
#if LZ4_FAST_DEC_LOOP
		if ((oend - op) < FASTLOOP_SAFE_DISTANCE)
			goto safe_decode;
		/*
		 * Ring buffer restarting at its beginning : the oldest referenced history (max
		 * distance behind op)
		 * lies in the external dictionary, ahead of op, always at the same distance.
		 * Rings sized with the former LZ4_DECODER_RING_BUFFER_SIZE() (margin 14, up to
		 * v1.10.0)
		 * still work, but leave as little as 16 bytes :
		 * the fast loop's wide copies could overwrite it, the safe loop's can't.
		 */
		if (dict == USING_EXT_DICT &&
		    ((uintptr_t)dict_end - (uintptr_t)low_prefix - LZ4_DISTANCE_ABSOLUTE_MAX <
		     FASTLOOP_SAFE_DISTANCE))
			goto safe_decode;

		/*
		 * Fast loop : decode sequences as long as output <
		 * oend-FASTLOOP_SAFE_DISTANCE,
		 * and input is not too close to iend.
		 * It hands over to the safe loop either at a sequence start (break),
		 * or once a match is fully decoded (goto safe_match_copy).
		 */

		while (1) {
			unsigned int token;
			size_t ll; /* literal length */
			u8 *cpy;
			/*
			 * Main fastloop assertion: We can always wildcopy
			 * FASTLOOP_SAFE_DISTANCE
			 */

			token = *ip++;
			ll = token >> ML_BITS;

			/* too close to input end : the safe loop restarts this sequence */
			if (ip > iend - (16 + 1 /* max lit + offset + nextToken */)) {
				ip--;
				break;
			}

			/* decode literal length */
			if (ll == RUN_MASK) {
				/*
				 * literal length >= RUN_MASK means >= RUN_MASK literal bytes
				 * follow the extension bytes,
				 * so extension bytes cannot reach the last RUN_MASK bytes of
				 * input
				 */
				const u8 *const token_pos = ip - 1;
				size_t const addl = read_variable_length(&ip, iend - RUN_MASK);

				if (addl == rvl_error)
					goto _output_error;
				ll += addl;
				/* overflow detection */
				if (unlikely((uintptr_t)(op) + ll < (uintptr_t)(op)))
					goto _output_error;
				/* overflow detection */
				if (unlikely((uintptr_t)(ip) + ll < (uintptr_t)(ip)))
					goto _output_error;

				/*
				 * copy literals, unless too close to the end for a wild copy :
				 * nothing is written yet, so the safe loop can restart this
				 * sequence
				 */
				cpy = op + ll;
				BUILD_BUG_ON(!(MFLIMIT >= WILDCOPYLENGTH));
#if LZ4_WILDCOPY64
				if ((cpy > oend - 64) || (ip + ll > iend - 64)) {
					ip = token_pos;
					break;
				}
				lz4_wild_copy64(op, ip, cpy);
#else
				if ((cpy > oend - 32) || (ip + ll > iend - 32)) {
					ip = token_pos;
					break;
				}
				lz4_wild_copy32(op, ip, cpy);
#endif
				ip += ll;
				op = cpy;
			} else {
				/*
				 * Literals can only be <= 14, but hope compilers optimize
				 * better when copy by a register size
				 */
				LZ4_memcpy(op, ip, 16);
				ip += ll;
				op += ll;
			}

			/* get offset */
			offset = lz4_read_le16(ip);
			ip += 2;

			match = op - offset;
			/* overflow check */

			/* get matchlength */
			ml = token & ML_MASK;

			if (ml == ML_MASK) {
				/*
				 * after match length extension bytes, at least 1 token +
				 * LASTLITERALS literals must remain
				 */
				size_t const addl =
					read_variable_length(&ip, iend - (1 + LASTLITERALS));
				if (addl == rvl_error)
					goto _output_error;
				ml += addl;

				/* overflow detection */
				if (unlikely((uintptr_t)(op) + ml < (uintptr_t)op))
					goto _output_error;
			}
			ml += MINMATCH;

			if (op + ml >= oend - FASTLOOP_SAFE_DISTANCE)
				goto safe_match_copy;

			/*
			 * match length from token only (<= 18), no overlap, within prefix :
			 * copy 18 bytes
			 */
			if (((token & ML_MASK) != ML_MASK) && offset >= 8 &&
			    (dict == WITH_PREFIX_64K || match >= low_prefix)) {
				LZ4_memcpy(op, match, 8);
				LZ4_memcpy(op + 8, match + 8, 8);
				LZ4_memcpy(op + 16, match + 16, 2);
				op += ml;
				continue;
			}

			/* match ends far from oend : no end-of-block condition to check */

			if (check_offset && (unlikely(match + dict_size < low_prefix)))
				goto _offset_error;
			/* match starting within external dictionary */
			if (dict == USING_EXT_DICT && match < low_prefix) {
				size_t const in_dict = (size_t)(low_prefix - match);

				if (ml + 16 <= in_dict) {
					/*
					 * match within dictionary, followed by 16 more bytes
					 * of dictionary : wild copy
					 */
					lz4_wild_copy16(op, dict_end - in_dict, op + ml);
					op += ml;
					continue;
				}
				op = lz4_copy_ext_dict_match(op, match, ml, low_prefix, dict_end);
				continue;
			}

			/* copy match within block */
			cpy = op + ml;

			if (unlikely(offset < 16)) {
				lz4_memcpy_using_offset(op, match, cpy, offset);
#if LZ4_WILDCOPY64
			} else if (offset >= 64) {
				lz4_wild_copy64(op, match, cpy);
#endif
			} else {
				lz4_wild_copy32(op, match, cpy);
			}

			op = cpy; /* wildcopy correction */
		}
safe_decode:
#endif

		/*
		 * Safe loop : decode remaining sequences, without writing beyond oend nor
		 * reading beyond iend.
		 * With LZ4_FAST_DEC_LOOP, that's the end of the block (or a block too small
		 * for the fast loop),
		 * entered at a sequence start, or at safe_match_copy with a decoded match.
		 * Without it, that's the whole block.
		 */

		while (1) {
			unsigned int token;
			size_t ll; /* literal length */
			u8 *cpy;

			token = *ip++;
			ll = token >> ML_BITS;

			/*
			 * A two-stage shortcut for the most common case:
			 * 1) If the literal length is 0..14, and there is enough space,
			 * enter the shortcut and copy 16 bytes on behalf of the literals.
			 * 2) Further if the match length is 4..18, copy 18 bytes in a similar
			 * manner; but we ensure that there's enough space in the output for
			 * those 18 bytes earlier, upon entering the shortcut (in other words,
			 * there is a combined check for both stages).
			 */
			if (ll != RUN_MASK && likely(ip < shortiend & op <= shortoend)) {
				/* Copy the literals */
				LZ4_memcpy(op, ip, 16);
				op += ll;
				ip += ll;

				/*
				 * The second stage: prepare for match copying, decode full
				 * info.
				 * If it doesn't work out, the info won't be wasted.
				 */
				offset = lz4_read_le16(ip);
				ip += 2;
				match = op - offset;
				/* check overflow */
				ml = token & ML_MASK;

				/* Do not deal with overlapping matches. */
				if (ml != ML_MASK && offset >= 8 &&
				    (dict == WITH_PREFIX_64K || match >= low_prefix)) {
					/* Copy the match. */
					LZ4_memcpy(op + 0, match + 0, 8);
					LZ4_memcpy(op + 8, match + 8, 8);
					LZ4_memcpy(op + 16, match + 16, 2);
					op += ml + MINMATCH;
					/* Both stages worked, load the next token. */
					continue;
				}
				/*
				 * The second stage didn't work out, but the info is ready for
				 * the match copy below.
				 */
			} else {
				/* decode literal length */
				if (ll == RUN_MASK) {
					/*
					 * literal length >= RUN_MASK means >= RUN_MASK literal
					 * bytes follow the extension bytes,
					 * so extension bytes cannot reach the last RUN_MASK
					 * bytes of input
					 */
					size_t const addl =
						read_variable_length(&ip, iend - RUN_MASK);
					if (addl == rvl_error)
						goto _output_error;
					ll += addl;
					/* overflow detection */
					if (unlikely((uintptr_t)(op) + ll < (uintptr_t)(op)))
						goto _output_error;
					/* overflow detection */
					if (unlikely((uintptr_t)(ip) + ll < (uintptr_t)(ip)))
						goto _output_error;
				}

				/* copy literals */
				cpy = op + ll;
				BUILD_BUG_ON(!(MFLIMIT >= WILDCOPYLENGTH));
				if ((cpy > oend - MFLIMIT) ||
				    (ip + ll > iend - (2 + 1 + LASTLITERALS))) {
					/*
					 * close to input or output end : these must be the
					 * last literals of the block,
					 * except with partialDecoding, which can also stop
					 * within them
					 */
					if (partial_decoding) {
						/* stop at input end, or when output is full */
						ll = lz4_min_sz(ll, (size_t)(iend - ip));
						ll = lz4_min_sz(ll, (size_t)(oend - op));
					} else if (ip + ll <= iend && cpy > oend - MFLIMIT &&
						   (ip + ll != iend || cpy > oend)) {
						goto _dst_too_small;
					} else if (ip + ll != iend || cpy > oend) {
						goto _output_error;
					}
					/*
					 * supports overlapping memory regions, for
					 * in-place decompression scenarios
					 */
					LZ4_memmove(op, ip, ll);
					ip += ll;
					op += ll;
					/*
					 * end of block, unless partialDecoding can go on :
					 * output not full, input left for a match
					 */
					if (!partial_decoding || op == oend ||
					    (ip >= (iend - 2)))
						break;
				} else {
					/* can overwrite up to 8 bytes beyond cpy */
					lz4_wild_copy8(op, ip, cpy);
					ip += ll;
					op = cpy;
				}

				/* get offset */
				offset = lz4_read_le16(ip);
				ip += 2;
				match = op - offset;

				/* get matchlength */
				ml = token & ML_MASK;
			}

			/* literals copied, offset decoded, ml == match length token */
			if (ml == ML_MASK) {
				/*
				 * after match length extension bytes, at least 1 token +
				 * LASTLITERALS literals must remain
				 */
				size_t const addl =
					read_variable_length(&ip, iend - (1 + LASTLITERALS));
				if (addl == rvl_error)
					goto _output_error;
				ml += addl;
				if (unlikely((uintptr_t)(op) + ml < (uintptr_t)op))
					goto _output_error; /* overflow detection */
			}
			ml += MINMATCH;

#if LZ4_FAST_DEC_LOOP
safe_match_copy:
#endif
			/*
			 * literals copied, match fully decoded (ml includes MINMATCH), offset
			 * not validated yet
			 */
			if ((check_offset) && (unlikely(match + dict_size < low_prefix)))
				goto _offset_error; /* Error : offset outside buffers */

			/* end of block : the last LASTLITERALS bytes must be literals */

			if (unlikely(op + ml > oend - LASTLITERALS)) {
				if (partial_decoding)
					ml = lz4_min_sz(ml, (size_t)(oend -
								/*
								 * partialDecoding : may end
								 * anywhere
								 */
								     op));
				else
					goto _dst_too_small;
			}

			/* match starting within external dictionary */
			if (dict == USING_EXT_DICT && match < low_prefix) {
				op = lz4_copy_ext_dict_match(op, match, ml, low_prefix, dict_end);
				continue;
			}

			/* close to block end : no wild copy */
			if (unlikely(op + ml > oend - MATCH_SAFEGUARD_DISTANCE)) {
				op = lz4_copy_match_exact(op, match, ml);
				/* partialDecoding : output buffer full */
				if (op == oend)
					break;
				continue;
			}

			/* copy match within block */
			cpy = op + ml;
			lz4_memcpy_using_offset_base(op, match, cpy, offset);
			op = cpy; /* wildcopy correction */
		}

		/* end of decoding */

		return (int)(((char *)op) - dst); /* Nb of output bytes decoded */

		/* errors : see LZ4_decompress_safe() in lz4.h */
_output_error:
		return -1;
_dst_too_small:
		return -2;
_offset_error:
		return -3;
	}
}

static __always_inline int
lz4_decompress_generic(const char *const src, char *const dst, int src_size, int output_size,
		       int partial_decoding, enum lz4_dict_directive dict,
		       const u8 *const low_prefix, const u8 *const dict_start,
		       const size_t dict_size)
{
	return __lz4_decompress_generic(src, dst, (const u8 *)src, (u8 *)dst, src_size,
					output_size, partial_decoding, dict, low_prefix,
					dict_start, dict_size);
}

/* Instantiate the API decoding functions. */

#if !defined(PREBOOT) && IS_ENABLED(CONFIG_ARM64) && IS_ENABLED(CONFIG_KERNEL_MODE_NEON)
static __always_inline int lz4_arm64_decompress_common(const char *src, char *dst, int src_size,
						       int dst_capacity, bool partial, bool dip)
{
	const u8 *ip = (const u8 *)src;
	u8 *op = (u8 *)dst;

	if (likely(src && dst && src_size > LZ4_FAST_SRC_MARGIN &&
		   dst_capacity > LZ4_FAST_DST_MARGIN)) {
		int ret;

		ret = lz4_decompress_asm(&op, (u8 *)dst,
					 (u8 *)dst + dst_capacity - LZ4_FAST_DST_MARGIN, &ip,
					 (const u8 *)src + src_size - LZ4_FAST_SRC_MARGIN, dip);
		if (ret < 0)
			return ret;
	}

	return __lz4_decompress_generic(src, dst, ip, op, src_size, dst_capacity,
					partial ? PARTIAL_DECODE : DECODE_FULL_BLOCK,
					(enum lz4_dict_directive)0, (u8 *)dst, NULL, 0);
}

int LZ4_arm64_decompress_safe(const char *src, char *dst, int src_size, int dst_capacity,
			      bool dip)
{
	return lz4_arm64_decompress_common(src, dst, src_size, dst_capacity, false, dip);
}
EXPORT_SYMBOL(LZ4_arm64_decompress_safe);

int LZ4_arm64_decompress_safe_partial(const char *src, char *dst, int src_size, int target_size,
				      int dst_capacity)
{
	dst_capacity = lz4_min_int(target_size, dst_capacity);
	return lz4_arm64_decompress_common(src, dst, src_size, dst_capacity, true, false);
}
EXPORT_SYMBOL(LZ4_arm64_decompress_safe_partial);
#endif

int LZ4_decompress_safe(const char *src, char *dst, int src_size, int dst_capacity)
{
#if !defined(PREBOOT) && IS_ENABLED(CONFIG_ARM64) && IS_ENABLED(CONFIG_KERNEL_MODE_NEON)
	return LZ4_arm64_decompress_safe(src, dst, src_size, dst_capacity, false);
#else
	return lz4_decompress_generic(src, dst, src_size, dst_capacity, DECODE_FULL_BLOCK,
				      (enum lz4_dict_directive)0, (u8 *)dst, NULL, 0);
#endif
}
EXPORT_SYMBOL(LZ4_decompress_safe);

int LZ4_decompress_safe_partial(const char *src, char *dst, int src_size, int target_size,
				int dst_capacity)
{
#if !defined(PREBOOT) && IS_ENABLED(CONFIG_ARM64) && IS_ENABLED(CONFIG_KERNEL_MODE_NEON)
	return LZ4_arm64_decompress_safe_partial(src, dst, src_size, target_size, dst_capacity);
#else
	dst_capacity = lz4_min_int(target_size, dst_capacity);
	return lz4_decompress_generic(src, dst, src_size, dst_capacity, PARTIAL_DECODE,
				      (enum lz4_dict_directive)0, (u8 *)dst, NULL, 0);
#endif
}
EXPORT_SYMBOL(LZ4_decompress_safe_partial);

int LZ4_decompress_fast(const char *source, char *dest, int original_size)
{
	return lz4_decompress_unsafe_generic((const u8 *)source, (u8 *)dest, original_size, 0,
					     NULL, 0);
}

/* Instantiate a few more decoding cases, used more than once. */

/* Exported, an obsolete API function. */
static int lz4_decompress_safe_with_prefix64k(const char *source, char *dest, int compressed_size,
					      int max_output_size)
{
	return lz4_decompress_generic(source, dest, compressed_size, max_output_size,
				      DECODE_FULL_BLOCK, WITH_PREFIX_64K, (u8 *)dest - LZ4_64K,
				      NULL, 0);
}

static int lz4_decompress_safe_with_small_prefix(const char *source, char *dest,
						 int compressed_size, int max_output_size,
						 size_t prefix_size)
{
	return lz4_decompress_generic(source, dest, compressed_size, max_output_size,
				      DECODE_FULL_BLOCK, NO_DICT, (u8 *)dest - prefix_size, NULL,
				      0);
}

static int lz4_decompress_safe_force_ext_dict(const char *source, char *dest, int compressed_size,
					      int max_output_size, const void *dict_start,
					      size_t dict_size)
{
	return lz4_decompress_generic(source, dest, compressed_size, max_output_size,
				      DECODE_FULL_BLOCK, USING_EXT_DICT, (u8 *)dest,
				      (const u8 *)dict_start, dict_size);
}

static int lz4_decompress_fast_ext_dict(const char *source, char *dest, int original_size,
					const void *dict_start, size_t dict_size)
{
	return lz4_decompress_unsafe_generic((const u8 *)source, (u8 *)dest, original_size, 0,
					     (const u8 *)dict_start, dict_size);
}

/*
 * The "double dictionary" mode, for use with e.g. ring buffers: the first part
 * of the dictionary is passed as prefix, and the second via dictStart + dictSize.
 * These routines are used only once, in LZ4_decompress_*_continue().
 */
static __always_inline int
lz4_decompress_safe_double_dict(const char *source, char *dest, int compressed_size,
				int max_output_size, size_t prefix_size, const void *dict_start,
				size_t dict_size)
{
	return lz4_decompress_generic(source, dest, compressed_size, max_output_size,
				      DECODE_FULL_BLOCK, USING_EXT_DICT, (u8 *)dest - prefix_size,
				      (const u8 *)dict_start, dict_size);
}

/* streaming decompression functions */

/*
 * LZ4_setStreamDecode() :
 * Use this function to instruct where to find the dictionary.
 * This function is not necessary if previous data is still available where it was decoded.
 * Loading a size of 0 is allowed (same effect as no dictionary).
 * @return : 1 if OK, 0 if error
 */
int LZ4_setStreamDecode(LZ4_streamDecode_t *lz4_stream_decode, const char *dictionary,
			int dict_size)
{
	struct lz4_stream_decode_internal *lz4sd = &lz4_stream_decode->internal_donotuse;

	if (dict_size < 0)
		return 0;
	lz4sd->prefix_size = (size_t)dict_size;
	if (dict_size)
		lz4sd->prefix_end = (const u8 *)dictionary + dict_size;
	else
		lz4sd->prefix_end = (const u8 *)dictionary;
	lz4sd->external_dict = NULL;
	lz4sd->ext_dict_size = 0;
	return 1;
}
EXPORT_SYMBOL(LZ4_setStreamDecode);

/*
 * _continue() :
 * These decoding functions allow decompression of multiple blocks in "streaming" mode.
 * Previously decoded blocks must still be available at the memory position where they were
 * decoded.
 * If it's not possible, save the relevant part of decoded data into a safe buffer,
 * and indicate where it stands using LZ4_setStreamDecode()
 */

int LZ4_decompress_safe_continue(LZ4_streamDecode_t *lz4_stream_decode, const char *source,
				 char *dest, int compressed_size, int max_output_size)
{
	struct lz4_stream_decode_internal *lz4sd = &lz4_stream_decode->internal_donotuse;
	int result;

	if (lz4sd->prefix_size == 0) {
		/* The first call, no dictionary yet. */

		result = LZ4_decompress_safe(source, dest, compressed_size, max_output_size);
		if (result <= 0)
			return result;
		lz4sd->prefix_size = (size_t)result;
		lz4sd->prefix_end = (u8 *)dest + result;
	} else if (lz4sd->prefix_end == (u8 *)dest) {
		/* They're rolling the current segment. */
		if (lz4sd->prefix_size >= LZ4_64K - 1)
			result = lz4_decompress_safe_with_prefix64k(source, dest, compressed_size,
								    max_output_size);
		else if (lz4sd->ext_dict_size == 0)
			result = lz4_decompress_safe_with_small_prefix(source, dest,
								       compressed_size,
								       max_output_size,
								       lz4sd->prefix_size);
		else
			result = lz4_decompress_safe_double_dict(source, dest, compressed_size,
								 max_output_size,
								 lz4sd->prefix_size,
								 lz4sd->external_dict,
								 lz4sd->ext_dict_size);
		if (result <= 0)
			return result;
		lz4sd->prefix_size += (size_t)result;
		lz4sd->prefix_end += result;
	} else {
		/* The buffer wraps around, or they're switching to another buffer. */
		lz4sd->ext_dict_size = lz4sd->prefix_size;
		lz4sd->external_dict = lz4sd->prefix_end - lz4sd->ext_dict_size;
		result = lz4_decompress_safe_force_ext_dict(source, dest, compressed_size,
							    max_output_size, lz4sd->external_dict,
							    lz4sd->ext_dict_size);
		if (result <= 0)
			return result;
		lz4sd->prefix_size = (size_t)result;
		lz4sd->prefix_end = (u8 *)dest + result;
	}

	return result;
}
EXPORT_SYMBOL(LZ4_decompress_safe_continue);

int LZ4_decompress_fast_continue(LZ4_streamDecode_t *lz4_stream_decode, const char *source,
				 char *dest, int original_size)
{
	struct lz4_stream_decode_internal *const lz4sd = &lz4_stream_decode->internal_donotuse;
	int result;

	if (lz4sd->prefix_size == 0) {
		result = LZ4_decompress_fast(source, dest, original_size);
		if (result <= 0)
			return result;
		lz4sd->prefix_size = (size_t)original_size;
		lz4sd->prefix_end = (u8 *)dest + original_size;
	} else if (lz4sd->prefix_end == (u8 *)dest) {
		result = lz4_decompress_unsafe_generic((const u8 *)source, (u8 *)dest,
						       original_size, lz4sd->prefix_size,
						       lz4sd->external_dict,
						       lz4sd->ext_dict_size);
		if (result <= 0)
			return result;
		lz4sd->prefix_size += (size_t)original_size;
		lz4sd->prefix_end += original_size;
	} else {
		lz4sd->ext_dict_size = lz4sd->prefix_size;
		lz4sd->external_dict = lz4sd->prefix_end - lz4sd->ext_dict_size;
		result = lz4_decompress_fast_ext_dict(source, dest, original_size,
						      lz4sd->external_dict, lz4sd->ext_dict_size);
		if (result <= 0)
			return result;
		lz4sd->prefix_size = (size_t)original_size;
		lz4sd->prefix_end = (u8 *)dest + original_size;
	}

	return result;
}
EXPORT_SYMBOL(LZ4_decompress_fast_continue);

/*
 * Advanced decoding functions :
 * _usingDict() :
 * These decoding functions work the same as "_continue" ones,
 * the dictionary must be explicitly provided within parameters
 */

int LZ4_decompress_safe_usingDict(const char *source, char *dest, int compressed_size,
				  int max_output_size, const char *dict_start, int dict_size)
{
	if (dict_size < 0)
		return -1;
	if (dict_size == 0)
		return LZ4_decompress_safe(source, dest, compressed_size, max_output_size);
	if (dict_start + dict_size == dest) {
		if (dict_size >= LZ4_64K - 1) {
			return lz4_decompress_safe_with_prefix64k(source, dest, compressed_size,
								  max_output_size);
		}

		return lz4_decompress_safe_with_small_prefix(source, dest, compressed_size,
							     max_output_size, (size_t)dict_size);
	}

	return lz4_decompress_safe_force_ext_dict(source, dest, compressed_size, max_output_size,
						  dict_start, (size_t)dict_size);
}
EXPORT_SYMBOL(LZ4_decompress_safe_usingDict);

#endif /* LZ4_COMMONDEFS_ONLY */
