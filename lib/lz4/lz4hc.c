// SPDX-License-Identifier: BSD-2-Clause
/*
 * LZ4 HC - High Compression Mode of LZ4
 * Copyright (c) Yann Collet. All rights reserved.
 */

/* Dependency */
#define LZ4_STATIC_LINKING_ONLY
#define LZ4_HC_STATIC_LINKING_ONLY
#include "lz4hc.h"

/*
 * HEAPMODE :
 * Select how stateless HC compression functions like `LZ4_compress_HC()`
 * allocate memory for their workspace:
 * in stack (0:fastest), or in heap (1:default, requires malloc()).
 * Since workspace is rather large, heap mode is recommended.
 * Stack mode is the default when memory allocation is disabled
 * (LZ4_STATIC_LINKING_ONLY_DISABLE_MEMORY_ALLOCATION, see lz4.c).
 */
#ifndef LZ4HC_HEAPMODE
#if defined(LZ4_STATIC_LINKING_ONLY_DISABLE_MEMORY_ALLOCATION)
#define LZ4HC_HEAPMODE 0
#else
#define LZ4HC_HEAPMODE 1
#endif
#endif

/* Shared lz4.c code */
#ifndef LZ4_SRC_INCLUDED
#define LZ4_COMMONDEFS_ONLY
#include "lz4.c"
#endif

static __always_inline u32 lz4_max_u32(u32 a, u32 b)
{
	return a > b ? a : b;
}

static __always_inline ptrdiff_t lz4_max_ptrdiff(ptrdiff_t a, ptrdiff_t b)
{
	return a > b ? a : b;
}

static __always_inline const u8 *lz4_min_ptr(const u8 *a, const u8 *b)
{
	return a < b ? a : b;
}

/* Enums */
enum lz4hc_dict_ctx_directive { NO_DICT_CTX, USING_DICT_CTX_HC };

/* Constants */
#define OPTIMAL_ML ((int)((ML_MASK - 1) + MINMATCH))

/* Macros */

/* Levels definition */
enum lz4hc_strat { LZ4MID, LZ4HC };
struct lz4hc_cparams {
	enum lz4hc_strat strat;
	int nb_searches;
	u32 target_length;
	int nb_searches_seq;
	int dict_copy_min;
};

static const struct lz4hc_cparams k_cl_table[LZ4HC_CLEVEL_MAX + 1] = {
	{ LZ4MID, 2, 16, 0, LZ4_4K }, /* 0, unused */
	{ LZ4MID, 2, 16, 0, LZ4_4K }, /* 1, unused */
	{ LZ4MID, 2, 16, 0, LZ4_4K }, /* 2 */
	{ LZ4HC, 4, 16, 0, LZ4_4K }, /* 3 */
	{ LZ4HC, 8, 16, 0, LZ4_4K }, /* 4 */
	{ LZ4HC, 16, 16, 0, LZ4_4K }, /* 5 */
	{ LZ4HC, 32, 16, 0, LZ4_4K }, /* 6 */
	{ LZ4HC, 64, 16, 0, LZ4_4K }, /* 7 */
	{ LZ4HC, 128, 16, 0, LZ4_4K }, /* 8 */
	{ LZ4HC, 256, 16, 0, LZ4_4K }, /* 9 */
};

static struct lz4hc_cparams lz4hc_get_clevel_params(int c_level)
{
	/*
	 * note : clevel convention is a bit different from lz4frame,
	 * possibly something worth revisiting for consistency
	 */
	if (c_level < 1)
		c_level = LZ4HC_CLEVEL_DEFAULT;
	c_level = lz4_min_int(LZ4HC_CLEVEL_MAX, c_level);
	return k_cl_table[c_level];
}

/* Hashing */
#define LZ4HC_HASHSIZE 4
#define HASH_FUNCTION(i) (((i) * 2654435761U) >> ((MINMATCH * 8) - LZ4HC_HASH_LOG))
static u32 lz4hc_hash_ptr(const void *ptr)
{
	return HASH_FUNCTION(lz4_read32(ptr));
}

#if defined(LZ4_FORCE_MEMORY_ACCESS) && (LZ4_FORCE_MEMORY_ACCESS == 2)
/* lie to the compiler about data alignment; use with caution */
static u64 lz4_read64(const void *mem_ptr)
{
	return *(const u64 *)mem_ptr;
}

#elif defined(LZ4_FORCE_MEMORY_ACCESS) && (LZ4_FORCE_MEMORY_ACCESS == 1)
/* __pack instructions are safer, but compiler specific */
struct lz4_unalign64 {
	u64 v;
} __packed;

static u64 lz4_read64(const void *ptr)
{
	return ((const struct lz4_unalign64 *)ptr)->v;
}

#else /* safe and portable access using memcpy() */
static u64 lz4_read64(const void *mem_ptr)
{
	u64 val;

	LZ4_memcpy(&val, mem_ptr, sizeof(val));
	return val;
}

#endif /* LZ4_FORCE_MEMORY_ACCESS */

#define LZ4MID_HASHSIZE 8
#define LZ4MID_HASHLOG (LZ4HC_HASH_LOG - 1)
#define LZ4MID_HASHTABLESIZE BIT(LZ4MID_HASHLOG)

static u32 lz4mid_hash4(u32 v)
{
	return (v * 2654435761U) >> (32 - LZ4MID_HASHLOG);
}

static u32 lz4mid_hash4_ptr(const void *ptr)
{
	return lz4mid_hash4(lz4_read32(ptr));
}

/*
 * note: hash7 hashes the lower 56-bits.
 * It presumes input was read using little endian.
 */
static u32 lz4mid_hash7(u64 v)
{
	return (u32)(((v << (64 - 56)) * 58295818150454627ULL) >> (64 - LZ4MID_HASHLOG));
}

static u64 lz4_read_le64(const void *mem_ptr);
static u32 lz4mid_hash8_ptr(const void *ptr)
{
	return lz4mid_hash7(lz4_read_le64(ptr));
}

static u64 lz4_read_le64(const void *mem_ptr)
{
	const u8 *p = (const u8 *)mem_ptr;

	if (lz4_is_little_endian())
		return lz4_read64(mem_ptr);
	/* note: relies on the compiler to simplify this expression */
	return (u64)p[0] | ((u64)p[1] << 8) | ((u64)p[2] << 16) |
	       ((u64)p[3] << 24) | ((u64)p[4] << 32) | ((u64)p[5] << 40) |
	       ((u64)p[6] << 48) | ((u64)p[7] << 56);
}

/* Count match length */
static __always_inline unsigned int lz4hc_nb_common_bytes32(u32 val)
{
	if (lz4_is_little_endian())
		return (unsigned int)__builtin_clz(val) >> 3;
	return (unsigned int)__builtin_ctz(val) >> 3;
}

/*
 * LZ4HC_countBack() :
 * @return : negative value, nb of common bytes before ip/match
 */
static __always_inline int lz4hc_count_back(const u8 *const ip, const u8 *const match,
					    const u8 *const i_min, const u8 *const m_min)
{
	int back = 0;
	int const min = (int)lz4_max_ptrdiff(i_min - ip, m_min - match);

	while ((back - min) > 3) {
		u32 const v = lz4_read32(ip + back - 4) ^ lz4_read32(match + back - 4);

		if (v)
			return back - (int)lz4hc_nb_common_bytes32(v);
		back -= 4; /* 4-byte step */
	}
	/* check remainder if any */
	while ((back > min) && (ip[back - 1] == match[back - 1]))
		back--;
	return back;
}

/* Chain table updates */
#define DELTANEXTU16(table, pos) ((table)[(u16)(pos)])
/* Make fields passed to, and updated by LZ4HC_encodeSequence explicit */

/* Init */
static void lz4hc_clear_tables(struct lz4hc_cctx_internal *hc4)
{
	MEM_INIT(hc4->hash_table, 0, sizeof(hc4->hash_table));
	MEM_INIT(hc4->chain_table, 0xFF, sizeof(hc4->chain_table));
}

static void lz4hc_init_internal(struct lz4hc_cctx_internal *hc4, const u8 *start)
{
	size_t const buffer_size = (size_t)(hc4->end - hc4->prefix_start);
	size_t new_starting_offset = buffer_size + hc4->dict_limit;

	/* check overflow */
	if (new_starting_offset > LZ4_1G) {
		lz4hc_clear_tables(hc4);
		new_starting_offset = 0;
	}
	new_starting_offset += LZ4_64K;
	hc4->next_to_update = (u32)new_starting_offset;
	hc4->prefix_start = start;
	hc4->end = start;
	hc4->dict_start = start;
	hc4->dict_limit = (u32)new_starting_offset;
	hc4->low_limit = (u32)new_starting_offset;
}

/* Encode */

/*
 * LZ4HC_encodeSequence() :
 * @return : 0 if ok,
 * 1 if buffer issue detected : @ip, @op and @anchor are then unchanged
 */
static __always_inline int lz4hc_encode_sequence(const u8 **_ip, u8 **_op, const u8 **_anchor,
						 int match_length, int offset,
						 enum lz4_limited_output_directive limit,
						 u8 *oend)
{
#define ip (*_ip)
#define op (*_op)
#define anchor (*_anchor)

	u8 *const token = op++;

	/* Encode Literal length */
	{
		size_t lit_len = (size_t)(ip - anchor);

		BUILD_BUG_ON(!(NOT_LIMITED == 0));
		/* Check output limit */
		if (limit && ((op + (lit_len / 255) + lit_len + (2 + 1 + LASTLITERALS)) > oend)) {
			op = token;
			return 1;
		}
		if (lit_len >= RUN_MASK) {
			size_t len = lit_len - RUN_MASK;
			*token = (RUN_MASK << ML_BITS);
			for (; len >= 255; len -= 255)
				*op++ = 255;
			*op++ = (u8)len;
		} else {
			*token = (u8)(lit_len << ML_BITS);
		}

		/* Copy Literals */
		lz4_wild_copy8(op, anchor, op + lit_len);
		op += lit_len;
	}

	/* Encode Offset */

	lz4_write_le16(op, (u16)(offset));
	op += 2;

	/* Encode MatchLength */

	{
		size_t ml_code = (size_t)match_length - MINMATCH;

		if (limit && (op + (ml_code / 255) + (1 + LASTLITERALS) > oend)) {
			op = token;
			return 1;
		}
		if (ml_code >= ML_MASK) {
			*token += ML_MASK;
			ml_code -= ML_MASK;
			for (; ml_code >= 510; ml_code -= 510) {
				*op++ = 255;
				*op++ = 255;
			}
			if (ml_code >= 255) {
				ml_code -= 255;
				*op++ = 255;
			}
			*op++ = (u8)ml_code;
		} else {
			*token += (u8)(ml_code);
		}
	}

	/* Prepare next loop */
	ip += match_length;
	anchor = ip;

	return 0;

#undef ip
#undef op
#undef anchor
}

/*
 * LZ4HC_encodeLastLiterals() :
 * Encode the final run of literals, from @anchor to @iend.
 * In fillOutput mode, the run may be truncated, to fit into dst.
 * @oend : same as LZ4HC_encodeSequence() : end of dst, minus LASTLITERALS in fillOutput mode
 * @return : 0 if ok,
 * 1 if dst is too small (limitedOutput)
 */
static int lz4hc_encode_last_literals(const u8 **_ip, u8 **_op, const u8 **_anchor,
				      const u8 *iend, enum lz4_limited_output_directive limit,
				      u8 *oend)
{
#define ip (*_ip)
#define op (*_op)
#define anchor (*_anchor)

	u8 *const dst_end = (limit == FILL_OUTPUT) ? oend + LASTLITERALS : oend;
	size_t last_run_size = (size_t)(iend - anchor); /* literals */
	size_t ll_add = (last_run_size + 255 - RUN_MASK) / 255;
	size_t const total_size = 1 + ll_add + last_run_size;

	if (limit && (op + total_size > dst_end)) {
		if (limit == LIMITED_OUTPUT)
			return 1; /* not enough space in dst */
		/* adapt lastRunSize to fill dst */
		last_run_size = (size_t)(dst_end - op) - 1 /* token */;
		ll_add = (last_run_size + 256 - RUN_MASK) / 256;
		last_run_size -= ll_add;
	}

	ip = anchor + last_run_size; /* can be != iend if limit==fillOutput */

	if (last_run_size >= RUN_MASK) {
		size_t accumulator = last_run_size - RUN_MASK;
		*op++ = (RUN_MASK << ML_BITS);
		for (; accumulator >= 255; accumulator -= 255)
			*op++ = 255;
		*op++ = (u8)accumulator;
	} else {
		*op++ = (u8)(last_run_size << ML_BITS);
	}

	LZ4_memcpy(op, anchor, last_run_size);
	op += last_run_size;
	return 0;

#undef ip
#undef op
#undef anchor
}

/*
 * LZ4HC_encodeLastSequence_fillOutput() :
 * fillOutput mode only : current sequence doesn't fit into dst.
 * Encode it anyway if all its literals fit, shortening its match if need be,
 * but only if it leaves enough room for the final run of literals (MFLIMIT).
 * @op : start of this sequence (before the failed LZ4HC_encodeSequence())
 * @oend : same as LZ4HC_encodeSequence() : end of dst minus LASTLITERALS
 */
static void lz4hc_encode_last_sequence_fill_output(const u8 **_ip, u8 **_op, const u8 **_anchor,
						   int match_length, int offset, u8 *oend)
{
#define ip (*_ip)
#define op (*_op)
#define anchor (*_anchor)

	u8 *const dst_end = oend + LASTLITERALS;
	size_t const ll = (size_t)(ip - anchor);
	size_t const ll_addbytes = (ll + 240) / 255;
	size_t const ll_total_cost = 1 + ll_addbytes + ll;
	u8 *const max_lit_pos = oend - 3; /* 2 for offset, 1 for token */

	if (op + ll_total_cost <= max_lit_pos) {
		/* ll validated; now adjust match length */
		size_t const bytes_left_for_ml = (size_t)(max_lit_pos - (op + ll_total_cost));
		size_t const max_ml_size = MINMATCH + (ML_MASK - 1) + (bytes_left_for_ml * 255);

		if ((size_t)match_length > max_ml_size)
			match_length = (int)max_ml_size;
		if (dst_end - (op + ll_total_cost + 2) - 1 + match_length >= MFLIMIT) {
			lz4hc_encode_sequence(&ip, &op, &anchor, match_length, offset,
					      NOT_LIMITED, oend);
		}
	}

#undef ip
#undef op
#undef anchor
}

struct lz4hc_match {
	int off;
	int len;
	int back;
};

static struct lz4hc_match
lz4hc_search_ext_dict(const u8 *ip, u32 ip_index, const u8 *const i_low_limit,
		      const u8 *const i_high_limit, const struct lz4hc_cctx_internal *dict_ctx,
		      u32 g_dict_end_index, int current_best_ml, int nb_attempts)
{
	size_t const l_dict_end_index =
		(size_t)(dict_ctx->end - dict_ctx->prefix_start) + dict_ctx->dict_limit;
	u32 l_dict_match_index = dict_ctx->hash_table[lz4hc_hash_ptr(ip)];
	u32 match_index = l_dict_match_index + g_dict_end_index - (u32)l_dict_end_index;
	int offset = 0, s_back = 0;

	if (l_dict_match_index > 0)

		while (ip_index - match_index <= LZ4_DISTANCE_MAX && nb_attempts--) {
			const u8 *const match_ptr = dict_ctx->prefix_start -
						    dict_ctx->dict_limit + l_dict_match_index;

			if (lz4_read32(match_ptr) == lz4_read32(ip)) {
				int mlt;
				int back = 0;
				const u8 *v_limit = ip + (l_dict_end_index - l_dict_match_index);

				if (v_limit > i_high_limit)
					v_limit = i_high_limit;
				mlt = (int)lz4_count(ip + MINMATCH, match_ptr + MINMATCH,
						     v_limit) +
				      MINMATCH;
				back = (ip > i_low_limit) ?
					       lz4hc_count_back(ip, match_ptr, i_low_limit,
								dict_ctx->prefix_start) :
					       0;
				mlt -= back;
				if (mlt > current_best_ml) {
					current_best_ml = mlt;
					offset = (int)(ip_index - match_index);
					s_back = back;
				}
			}

			{
				u32 const next_offset =
					DELTANEXTU16(dict_ctx->chain_table, l_dict_match_index);
				l_dict_match_index -= next_offset;
				match_index -= next_offset;
			}
		}

	{
		struct lz4hc_match md;

		md.len = current_best_ml;
		md.off = offset;
		md.back = s_back;
		return md;
	}
}

typedef struct lz4hc_match (*lz4mid_search_into_dict_fn)(const u8 *ip,
							 u32 ip_index,
							 const u8 *const i_high_limit,
							 const struct lz4hc_cctx_internal *dict_ctx,
							 u32 g_dict_end_index);

static struct lz4hc_match lz4mid_search_hc_dict(const u8 *ip, u32 ip_index,
						const u8 *const i_high_limit,
						const struct lz4hc_cctx_internal *dict_ctx,
						u32 g_dict_end_index)
{
	return lz4hc_search_ext_dict(ip, ip_index, ip, i_high_limit, dict_ctx, g_dict_end_index,
				     MINMATCH - 1, 2);
}

static struct lz4hc_match lz4mid_search_ext_dict(const u8 *ip, u32 ip_index,
						 const u8 *const i_high_limit,
						 const struct lz4hc_cctx_internal *dict_ctx,
						 u32 g_dict_end_index)
{
	size_t const l_dict_end_index =
		(size_t)(dict_ctx->end - dict_ctx->prefix_start) + dict_ctx->dict_limit;
	const u32 *const hash4_table = dict_ctx->hash_table;
	const u32 *const hash8_table = hash4_table + LZ4MID_HASHTABLESIZE;

	/* search long match first */
	{
		u32 l8_dict_match_index = hash8_table[lz4mid_hash8_ptr(ip)];
		u32 m8_index = l8_dict_match_index + g_dict_end_index - (u32)l_dict_end_index;

		if (ip_index - m8_index <= LZ4_DISTANCE_MAX) {
			const u8 *const match_ptr = dict_ctx->prefix_start -
						    dict_ctx->dict_limit + l8_dict_match_index;
			const size_t safe_len = lz4_min_sz(l_dict_end_index - l8_dict_match_index,
							   (size_t)(i_high_limit - ip));
			int mlt = (int)lz4_count(ip, match_ptr, ip + safe_len);

			if (mlt >= MINMATCH) {
				struct lz4hc_match md;

				md.len = mlt;
				md.off = (int)(ip_index - m8_index);
				md.back = 0;
				return md;
			}
		}
	}

	/* search for short match second */
	{
		u32 l4_dict_match_index = hash4_table[lz4mid_hash4_ptr(ip)];
		u32 m4_index = l4_dict_match_index + g_dict_end_index - (u32)l_dict_end_index;

		if (ip_index - m4_index <= LZ4_DISTANCE_MAX) {
			const u8 *const match_ptr = dict_ctx->prefix_start -
						    dict_ctx->dict_limit + l4_dict_match_index;
			const size_t safe_len = lz4_min_sz(l_dict_end_index - l4_dict_match_index,
							   (size_t)(i_high_limit - ip));
			int mlt = (int)lz4_count(ip, match_ptr, ip + safe_len);

			if (mlt >= MINMATCH) {
				struct lz4hc_match md;

				md.len = mlt;
				md.off = (int)(ip_index - m4_index);
				md.back = 0;
				return md;
			}
		}
	}

	/* nothing found */
	{
		struct lz4hc_match const md = { 0, 0, 0 };
		return md;
	}
}

/*
 * LZ4HC_dropPositions() :
 * In fillOutput mode, compression can stop at @start, before positions the parser has already
 * referenced.
 * The next block compresses them : it must not find them as matches.
 * Remove their references from the hash table, up to @end (excluded).
 * Costs one pass on these positions, or on the hash table, whichever is shorter.
 */
static void lz4hc_drop_positions(struct lz4hc_cctx_internal *ctx, const u8 *start, const u8 *end,
				 enum lz4hc_strat strat)
{
	u32 *const hash_table = ctx->hash_table;
	u32 const start_idx = ctx->dict_limit + (u32)(start - ctx->prefix_start);

	if (end - start > (ptrdiff_t)LZ4HC_HASHTABLESIZE) {
		int i;

		for (i = 0; i < (int)LZ4HC_HASHTABLESIZE; i++) {
			/* branchless, so that it can be vectorized */
			hash_table[i] = (hash_table[i] >= start_idx) ? 0 : hash_table[i];
		}
	} else {
		u32 idx = start_idx;
		const u8 *p;

		for (p = start; p < end; p++, idx++) {
			if (strat == LZ4MID) {
				u32 const h4 = lz4mid_hash4_ptr(p);
				u32 const h8 = LZ4MID_HASHTABLESIZE + lz4mid_hash8_ptr(p);

				if (hash_table[h4] == idx)
					hash_table[h4] = 0;
				if (hash_table[h8] == idx)
					hash_table[h8] = 0;
			} else {
				u32 const h = lz4hc_hash_ptr(p);

				if (hash_table[h] == idx)
					hash_table[h] = 0;
			}
		}
	}
}

/* Mid Compression (level 2) */

static __always_inline void lz4mid_add_position(u32 *h_table, u32 h_value, u32 index)
{
	h_table[h_value] = index;
}

#define ADDPOS8(_p, _idx) lz4mid_add_position(hash8_table, lz4mid_hash8_ptr(_p), (_idx))
#define ADDPOS4(_p, _idx) lz4mid_add_position(hash4_table, lz4mid_hash4_ptr(_p), (_idx))

/*
 * Fill hash tables with references into dictionary.
 * The resulting table is only exploitable by LZ4MID (level 2)
 */
static void lz4mid_fill_htable(struct lz4hc_cctx_internal *cctx, const void *dict, size_t size)
{
	u32 *const hash4_table = cctx->hash_table;
	u32 *const hash8_table = hash4_table + LZ4MID_HASHTABLESIZE;
	const u8 *const prefix_ptr = (const u8 *)dict;
	u32 const prefix_idx = cctx->dict_limit;
	u32 const target = prefix_idx + (u32)size - LZ4MID_HASHSIZE;
	u32 idx = cctx->next_to_update;

	if (size <= LZ4MID_HASHSIZE)
		return;

	for (; idx < target; idx += 3) {
		ADDPOS4(prefix_ptr + idx - prefix_idx, idx);
		ADDPOS8(prefix_ptr + idx + 1 - prefix_idx, idx + 1);
	}

	idx = (size > LZ4_32K + LZ4MID_HASHSIZE) ? target - LZ4_32K : cctx->next_to_update;
	for (; idx < target; idx += 1)
		ADDPOS8(prefix_ptr + idx - prefix_idx, idx);

	cctx->next_to_update = target;
}

static lz4mid_search_into_dict_fn
select_search_dict_function(const struct lz4hc_cctx_internal *dict_ctx)
{
	if (!dict_ctx)
		return NULL;
	if (lz4hc_get_clevel_params(dict_ctx->compression_level).strat == LZ4MID)
		return lz4mid_search_ext_dict;
	return lz4mid_search_hc_dict;
}

/*
 * Length of the match between @ip and the candidate at index @pos (in prefix or extDict),
 * or 0 if the candidate is out of reach
 */
static __always_inline unsigned int lz4mid_count_match(const u8 *ip, u32 ip_index, u32 pos,
						       const u8 *matchlimit, const u8 *prefix_ptr,
						       u32 prefix_idx, const u8 *dict_start,
						       u32 dict_idx)
{
	if (ip_index - pos > LZ4_DISTANCE_MAX)
		return 0;
	if (pos >= prefix_idx) {
		const u8 *const match_ptr = prefix_ptr + (pos - prefix_idx);

		return lz4_count(ip, match_ptr, matchlimit);
	}
	if (pos >= dict_idx) {
		/* extDict : the match stops at the end of the dictionary */
		const u8 *const match_ptr = dict_start + (pos - dict_idx);
		size_t const safe_len = lz4_min_sz(prefix_idx - pos, (size_t)(matchlimit - ip));

		return lz4_count(ip, match_ptr, ip + safe_len);
	}
	return 0;
}

/*
 * preconditions:
 * - *srcSizePtr within [1, LZ4_MAX_INPUT_SIZE]
 * - src is valid
 * - maxOutputSize >= 1
 * - dst is valid
 */
static int lz4mid_compress(struct lz4hc_cctx_internal *const ctx, const char *const src,
			   char *const dst, int *src_size_ptr, int const max_output_size,
			   const enum lz4_limited_output_directive limit,
			   const enum lz4hc_dict_ctx_directive dict)
{
	u32 *const hash4_table = ctx->hash_table;
	u32 *const hash8_table = hash4_table + LZ4MID_HASHTABLESIZE;
	const u8 *ip = (const u8 *)src;
	const u8 *anchor = ip;
	const u8 *const iend = ip + *src_size_ptr;
	const u8 *mflimit; /* set after the size check : would precede a small input */
	const u8 *matchlimit;
	const u8 *ilimit;
	u8 *op = (u8 *)dst;
	/* fillOutput : keep room for the final run of literals (LZ4 format restriction) */
	u8 *const oend = op + max_output_size - ((limit == FILL_OUTPUT) ? LASTLITERALS : 0);

	const u8 *const prefix_ptr = ctx->prefix_start;
	const u32 prefix_idx = ctx->dict_limit;
	u32 ilimit_idx;
	const u8 *const dict_start = ctx->dict_start;
	const u32 dict_idx = ctx->low_limit;
	const u32 g_dict_end_index = ctx->low_limit;
	const lz4mid_search_into_dict_fn search_into_dict =
		(dict == USING_DICT_CTX_HC) ? select_search_dict_function(ctx->dict_ctx) : NULL;
	const u8 *ref_end =
		/* fillOutput : the hash tables reference positions before MAX(refEnd, ip) */
		ip;

	/* preconditions verifications */

	if (*src_size_ptr < lz4_min_length)
		/* Input too small, no compression (all literals) */
		goto _lz4mid_last_literals;
	mflimit = iend - MFLIMIT;
	matchlimit = (iend - LASTLITERALS);
	ilimit = (iend - LZ4MID_HASHSIZE);
	ilimit_idx = (u32)(ilimit - prefix_ptr) + prefix_idx;

	/* main loop */
	while (ip <= mflimit) {
		const u32 ip_index = (u32)(ip - prefix_ptr) + prefix_idx;
		unsigned int match_length;
		unsigned int match_distance;
		/* search long match */
		{
			u32 const h8 = lz4mid_hash8_ptr(ip);
			u32 const pos8 = hash8_table[h8];

			lz4mid_add_position(hash8_table, h8, ip_index);
			match_length = lz4mid_count_match(ip, ip_index, pos8, matchlimit,
							  prefix_ptr, prefix_idx, dict_start,
							  dict_idx);
			match_distance = ip_index - pos8;
		}
		/* search short match */
		if (match_length < MINMATCH) {
			u32 const h4 = lz4mid_hash4_ptr(ip);
			u32 const pos4 = hash4_table[h4];

			lz4mid_add_position(hash4_table, h4, ip_index);
			match_length = lz4mid_count_match(ip, ip_index, pos4, matchlimit,
							  prefix_ptr, prefix_idx, dict_start,
							  dict_idx);
			match_distance = ip_index - pos4;
		}
		if (match_length >= MINMATCH) {
			if (match_length < 8 && likely(ip < mflimit)) {
				/* short match : check ip+1 for longer, except ip itself */
				u32 const h8 = lz4mid_hash8_ptr(ip + 1);
				u32 const pos8 = hash8_table[h8];
				unsigned int const ml2 =
					lz4mid_count_match(ip + 1, ip_index + 1,
							   pos8, matchlimit,
							   prefix_ptr,
							   prefix_idx,
							   dict_start,
							   dict_idx);
				if (ml2 > match_length && pos8 != ip_index) {
					lz4mid_add_position(hash8_table, h8, ip_index + 1);
					ip++;
					match_length = ml2;
					match_distance = ip_index + 1 - pos8;
				}
			}
			goto _lz4mid_encode_sequence;
		}
		/*
		 * no match found in prefix nor extDict : search into the attached dictionary
		 */
		if (dict == USING_DICT_CTX_HC &&
		    (ip_index - g_dict_end_index < LZ4_DISTANCE_MAX - 8)) {
			struct lz4hc_match const d_match =
				search_into_dict(ip, ip_index, matchlimit, ctx->dict_ctx,
						 g_dict_end_index);

			match_length = (unsigned int)d_match.len;
			match_distance = (unsigned int)d_match.off;
			if (match_length >= MINMATCH)
				goto _lz4mid_encode_sequence;
		}
		/* no match found */
		ip += 1 + ((ip - anchor) >> 9); /* skip faster over incompressible data */
		continue;

_lz4mid_encode_sequence:
		/* match found at ip : matchLength, matchDistance */

		/* catch back */
		while (((ip > anchor) & ((u32)(ip - prefix_ptr) > match_distance)) &&
		       (unlikely(ip[-1] == ip[-(int)match_distance - 1]))) {
			ip--;
			match_length++;
		};

		/*
		 * fill table with beginning of match
		 * note : ip may have moved since ipIndex (longer match at ip+1, catch back)
		 */
		{
			u32 const start_match_idx = (u32)(ip - prefix_ptr) + prefix_idx;

			ADDPOS8(ip + 1, start_match_idx + 1);
			ADDPOS8(ip + 2, start_match_idx + 2);
			ADDPOS4(ip + 1, start_match_idx + 1);
		}

		/* encode */
		if (lz4hc_encode_sequence(&ip, &op, &anchor, (int)match_length,
					  (int)match_distance, limit, oend)) {
			if (limit != FILL_OUTPUT)
				return 0; /* compression failed */
			ref_end = ip + match_length;
			lz4hc_encode_last_sequence_fill_output(&ip, &op, &anchor,
							       (int)match_length,
							       (int)match_distance, oend);
			break;
		}

		/* fill table with end of match */
		{
			u32 end_match_idx = (u32)(ip - prefix_ptr) + prefix_idx;
			u32 pos_m2 = end_match_idx - 2;

			if (pos_m2 < ilimit_idx) {
				if (likely(ip - prefix_ptr > 5))
					ADDPOS8(ip - 5, end_match_idx - 5);
				ADDPOS8(ip - 3, end_match_idx - 3);
				ADDPOS8(ip - 2, end_match_idx - 2);
				ADDPOS4(ip - 2, end_match_idx - 2);
				ADDPOS4(ip - 1, end_match_idx - 1);
			}
		}
	}

_lz4mid_last_literals:
	if (ref_end < ip)
		ref_end = ip;
	if (lz4hc_encode_last_literals(&ip, &op, &anchor, iend, limit, oend))
		return 0; /* not enough space in @dst */
	if (ip <
	/* fillOutput : the rest of input is left to the next block (input >= LZ4_minLength) */
	    ref_end)
		lz4hc_drop_positions(ctx, ip, lz4_min_ptr(ref_end, iend - LZ4MID_HASHSIZE),
				     LZ4MID);

	/* End */

	*src_size_ptr = (int)(ip - (const u8 *)src);

	return (int)((char *)op - dst);
}

/* HC Compression - Search */

/* Update chains up to ip (excluded) */
static __always_inline void lz4hc_insert(struct lz4hc_cctx_internal *hc4, const u8 *ip)
{
	u16 *const chain_table = hc4->chain_table;
	u32 *const hash_table = hc4->hash_table;
	const u8 *const prefix_ptr = hc4->prefix_start;
	u32 const prefix_idx = hc4->dict_limit;
	u32 const target = (u32)(ip - prefix_ptr) + prefix_idx;
	u32 idx = hc4->next_to_update;

	while (idx < target) {
		u32 const h = lz4hc_hash_ptr(prefix_ptr + idx - prefix_idx);
		size_t delta = idx - hash_table[h];

		if (delta > LZ4_DISTANCE_MAX)
			delta = LZ4_DISTANCE_MAX;
		DELTANEXTU16(chain_table, idx) = (u16)delta;
		hash_table[h] = idx;
		idx++;
	}

	hc4->next_to_update = target;
}

static __always_inline u32 lz4hc_rotl32(u32 x, unsigned int r)
{
	return (x << r) | (x >> (32 - r));
}

static u32 lz4hc_rotate_pattern(size_t const rotate, u32 const pattern)
{
	size_t const bits_to_rotate = (rotate & (sizeof(pattern) - 1)) << 3;

	if (bits_to_rotate == 0)
		return pattern;
	return lz4hc_rotl32(pattern, (int)bits_to_rotate);
}

/*
 * LZ4HC_countPattern() :
 * pattern32 must be a sample of repetitive pattern of length 1, 2 or 4 (but not 3!)
 */
static unsigned int lz4hc_count_pattern(const u8 *ip, const u8 *const i_end, u32 const pattern32)
{
	const u8 *const i_start = ip;
	size_t const pattern =
		(sizeof(pattern) == 8) ?
			(size_t)pattern32 + (((size_t)pattern32) << (sizeof(pattern) * 4)) :
			pattern32;

	while (likely(ip < i_end - (sizeof(pattern) - 1))) {
		size_t const diff = lz4_read_arch(ip) ^ pattern;

		if (!diff) {
			ip += sizeof(pattern);
			continue;
		}
		ip += lz4_nb_common_bytes(diff);
		return (unsigned int)(ip - i_start);
	}

	if (lz4_is_little_endian()) {
		size_t pattern_byte = pattern;

		while ((ip < i_end) && (*ip == (u8)pattern_byte)) {
			ip++;
			pattern_byte >>= 8;
		}
	} else { /* big endian */
		u32 bit_offset = (sizeof(pattern) * 8) - 8;

		while (ip < i_end) {
			u8 const byte = (u8)(pattern >> bit_offset);

			if (*ip != byte)
				break;
			ip++;
			bit_offset -= 8;
		}
	}

	return (unsigned int)(ip - i_start);
}

/*
 * LZ4HC_reverseCountPattern() :
 * pattern must be a sample of repetitive pattern of length 1, 2 or 4 (but not 3!)
 * read using natural platform endianness
 */
static unsigned int lz4hc_reverse_count_pattern(const u8 *ip, const u8 *const i_low, u32 pattern)
{
	const u8 *const i_start = ip;

	while (likely(ip >= i_low + 4)) {
		if (lz4_read32(ip - 4) != pattern)
			break;
		ip -= 4;
	}
	{
		const u8 *byte_ptr = (const u8 *)(&pattern) + 3; /* works for any endianness */

		while (likely(ip > i_low)) {
			if (ip[-1] != *byte_ptr)
				break;
			ip--;
			byte_ptr--;
		}
	}
	return (unsigned int)(i_start - ip);
}

/*
 * LZ4HC_protectDictEnd() :
 * Checks if the match is in the last 3 bytes of the dictionary, so reading the
 * 4 byte MINMATCH would overflow.
 * @returns true if the match index is okay.
 */
static int lz4hc_protect_dict_end(u32 const dict_limit, u32 const match_index)
{
	return ((u32)((dict_limit - 1) - match_index) >= 3);
}

enum lz4hc_repeat_state { REP_UNTESTED, REP_NOT, REP_CONFIRMED };

/*
 * LZ4HC_sparsestChain() :
 * A longer match must also match at every position of the current one (at @matchIndex,
 * @longest bytes).
 * Finds, among these positions, the chain jumping farthest back (sampled, with acceleration).
 * @return : distance to the next candidate of that chain (1 if none is better),
 * *matchChainPosPtr is set to its position within the match, if better
 */
static __always_inline u32 lz4hc_sparsest_chain(const u16 *chain_table, u32 match_index,
						int longest, u32 *match_chain_pos_ptr)
{
	int const k_trigger = 4;
	u32 distance_to_next_match = 1;
	int const end = longest - MINMATCH + 1;
	int step = 1;
	int accel = 1 << k_trigger;
	int pos;

	for (pos = 0; pos < end; pos += step) {
		u32 const candidate_dist = DELTANEXTU16(chain_table, match_index + (u32)pos);

		step = (accel++ >> k_trigger);
		if (candidate_dist > distance_to_next_match) {
			distance_to_next_match = candidate_dist;
			*match_chain_pos_ptr = (u32)pos;
			accel = 1 << k_trigger;
		}
	}
	return distance_to_next_match;
}

/*
 * LZ4HC_patternSegment() :
 * Measures the run of @pattern (a repeated byte, or 2 alternating bytes) around @candidateIdx,
 * across the external dictionary / prefix boundary, without going below @lowestMatchIndex.
 * @return : 0 if @pattern isn't present at @candidateIdx,
 * 1 otherwise, with *forwardPtr bytes from @candidateIdx (included) and *backPtr bytes before
 * it
 */
static __always_inline int lz4hc_pattern_segment(const struct lz4hc_cctx_internal *hc4,
						 u32 candidate_idx, u32 pattern,
						 const u8 *i_high_limit, u32 lowest_match_index,
						 size_t *forward_ptr, size_t *back_ptr)
{
	const u8 *const prefix_ptr = hc4->prefix_start;
	u32 const prefix_idx = hc4->dict_limit;
	const u8 *const dict_start = hc4->dict_start;
	u32 const dict_idx = hc4->low_limit;
	const u8 *const dict_end = dict_start + prefix_idx - dict_idx;
	int const ext_dict = candidate_idx < prefix_idx;
	const u8 *const match_ptr = ext_dict ? dict_start + (candidate_idx - dict_idx) :
					       prefix_ptr + (candidate_idx - prefix_idx);
	size_t forward, back;

	if (lz4_read32(match_ptr) != pattern)
		return 0;

	{
		const u8 *const i_limit = ext_dict ? dict_end : i_high_limit;

		forward = lz4hc_count_pattern(match_ptr + sizeof(pattern), i_limit, pattern) +
			  sizeof(pattern);
		/* continues into the prefix */
		if (ext_dict && match_ptr + forward == i_limit) {
			u32 const rotated_pattern = lz4hc_rotate_pattern(forward, pattern);

			forward += lz4hc_count_pattern(prefix_ptr, i_high_limit, rotated_pattern);
		}
	}

	back = lz4hc_reverse_count_pattern(match_ptr, ext_dict ? dict_start : prefix_ptr,
					   pattern);
	if (!ext_dict && match_ptr - back == prefix_ptr &&
	    dict_idx < prefix_idx) { /* continues into the external dictionary */
		u32 const rotated_pattern = lz4hc_rotate_pattern((u32)(-(int)back), pattern);

		back += lz4hc_reverse_count_pattern(dict_end, dict_start, rotated_pattern);
	}
	/* don't go below lowestMatchIndex */
	back = candidate_idx - lz4_max_u32(candidate_idx - (u32)back, lowest_match_index);

	*forward_ptr = forward;
	*back_ptr = back;
	return 1;
}

enum lz4hc_favor { FAVOR_COMPRESSION_RATIO = 0, FAVOR_DECOMPRESSION_SPEED };

static __always_inline struct lz4hc_match
lz4hc_insert_and_get_wider_match(struct lz4hc_cctx_internal *const hc4,
				 const u8 *const ip, const u8 *const i_low_limit,
	const u8 *const i_high_limit, int longest, const int max_nb_attempts,
	const int pattern_analysis, const int chain_swap,
	const enum lz4hc_dict_ctx_directive dict, const enum lz4hc_favor favor_dec_speed)
{
	u16 *const chain_table = hc4->chain_table;
	u32 *const hash_table = hc4->hash_table;
	const struct lz4hc_cctx_internal *const dict_ctx = hc4->dict_ctx;
	const u8 *const prefix_ptr = hc4->prefix_start;
	const u32 prefix_idx = hc4->dict_limit;
	const u32 ip_index = (u32)(ip - prefix_ptr) + prefix_idx;
	const int within_start_distance = (hc4->low_limit + (LZ4_DISTANCE_MAX + 1) > ip_index);
	const u32 lowest_match_index = (within_start_distance) ? hc4->low_limit :
								 ip_index - LZ4_DISTANCE_MAX;
	const u8 *const dict_start = hc4->dict_start;
	const u32 dict_idx = hc4->low_limit;
	int const look_back_length = (int)(ip - i_low_limit);
	int const max_length = (int)(i_high_limit - i_low_limit); /* no match can be longer */
	int nb_attempts = max_nb_attempts;
	u32 match_chain_pos = 0;
	u32 const pattern = lz4_read32(ip);
	u32 match_index;
	enum lz4hc_repeat_state repeat = REP_UNTESTED;
	size_t src_pattern_length = 0;
	int offset = 0, s_back = 0;

	/* First Match */
	lz4hc_insert(hc4, ip); /* insert all prior positions up to ip (excluded) */
	match_index = hash_table[lz4hc_hash_ptr(ip)];

	/*
	 * Candidates only replace the current match if strictly longer,
	 * so stopping once @longest reaches @maxLength doesn't change the result.
	 */
	while ((match_index >= lowest_match_index) && (nb_attempts > 0) &&
	       (longest < max_length)) {
		int match_length = 0;

		nb_attempts--;

		if (favor_dec_speed && (ip_index - match_index < 8)) {
			/*
			 * do nothing:
			 * favorDecSpeed intentionally skips matches with offset < 8
			 */
		} else if (match_index >= prefix_idx) { /* within current Prefix */
			const u8 *const match_ptr = prefix_ptr + (match_index - prefix_idx);

			if (lz4_read16(i_low_limit + longest - 1) ==
			    lz4_read16(match_ptr - look_back_length + longest - 1)) {
				if (lz4_read32(match_ptr) == pattern) {
					int const back = look_back_length ?
								 lz4hc_count_back(ip, match_ptr,
										  i_low_limit,
										  prefix_ptr) :
								 0;
					match_length =
						MINMATCH + (int)lz4_count(ip + MINMATCH,
									  match_ptr + MINMATCH,
									  i_high_limit);
					match_length -= back;
					if (match_length > longest) {
						longest = match_length;
						offset = (int)(ip_index - match_index);
						s_back = back;
					}
				}
			}
		} else { /* lowestMatchIndex <= matchIndex < dictLimit : within Ext Dict */
			const u8 *const match_ptr = dict_start + (match_index - dict_idx);

			if (likely(match_index <= prefix_idx - 4) &&
			    (lz4_read32(match_ptr) == pattern)) {
				int back = 0;
				const u8 *v_limit = ip + (prefix_idx - match_index);

				if (v_limit > i_high_limit)
					v_limit = i_high_limit;
				match_length = (int)lz4_count(ip + MINMATCH, match_ptr + MINMATCH,
							      v_limit) +
					       MINMATCH;
				if ((ip + match_length == v_limit) && v_limit < i_high_limit)
					match_length += lz4_count(ip + match_length, prefix_ptr,
								  i_high_limit);
				back = look_back_length ?
					       lz4hc_count_back(ip, match_ptr, i_low_limit,
								dict_start) :
					       0;
				match_length -= back;
				if (match_length > longest) {
					longest = match_length;
					offset = (int)(ip_index - match_index);
					s_back = back;
				}
			}
		}

		if (chain_swap && match_length == longest &&
		    match_index + (u32)longest <=
			    ip_index) { /* better match => select a better chain */
			u32 const distance_to_next_match =
				lz4hc_sparsest_chain(chain_table, match_index, longest,
						     &match_chain_pos);
			/* search forward only */
			if (distance_to_next_match > 1) {
				if (distance_to_next_match > match_index)
					break; /* avoid overflow */
				match_index -= distance_to_next_match;
				continue;
			}
		}

		{
			u32 const dist_next_match = DELTANEXTU16(chain_table, match_index);

			if (pattern_analysis && dist_next_match == 1 && match_chain_pos == 0) {
				u32 const match_candidate_idx = match_index - 1;
				size_t forward_pattern_length, back_length;
				/* may be a repeated pattern */
				if (repeat == REP_UNTESTED) {
					if (((pattern & 0xFFFF) == (pattern >> 16)) &
					    ((pattern & 0xFF) == (pattern >> 24))) {
						repeat = REP_CONFIRMED;
						src_pattern_length =
							lz4hc_count_pattern(ip + sizeof(pattern),
									    i_high_limit,
									    pattern) +
							sizeof(pattern);
					} else {
						repeat = REP_NOT;
					}
				}
				if (repeat == REP_CONFIRMED &&
				    match_candidate_idx >= lowest_match_index &&
				    lz4hc_protect_dict_end(prefix_idx, match_candidate_idx) &&
				    lz4hc_pattern_segment(hc4, match_candidate_idx, pattern,
							  i_high_limit, lowest_match_index,
							  &forward_pattern_length,
							  &back_length)) {
					size_t const current_segment_length =
						back_length + forward_pattern_length;
					/*
					 * if the full source pattern fits (and hasn't been
					 * reached yet), jump to its best position :
					 * at the end of the segment, it might be followed by
					 * more match.
					 * Otherwise, jump to the farthest position in the
					 * segment : the longest match, plus maybe some back
					 */
					int const full_pattern_fits =
						(current_segment_length >= src_pattern_length) &&
						(forward_pattern_length <= src_pattern_length);
					u32 const new_match_index =
						full_pattern_fits ?
							match_candidate_idx +
								(u32)forward_pattern_length -
								(u32)src_pattern_length :
							match_candidate_idx - (u32)back_length;
					if (!lz4hc_protect_dict_end(prefix_idx,
								    new_match_index)) {
						/* Can only happen if started in the prefix */

						match_index = prefix_idx;
						continue;
					}
					match_index = new_match_index;
					if (full_pattern_fits || look_back_length != 0)
						continue;
					if ((size_t)longest <
					    lz4_min_sz(current_segment_length,
						       src_pattern_length) &&
					    (size_t)(ip - prefix_ptr) +
					    prefix_idx - match_index >
					    LZ4_DISTANCE_MAX)
						break;
					if ((size_t)longest <
					    lz4_min_sz(current_segment_length,
						       src_pattern_length)) {
						longest = (int)lz4_min_sz(current_segment_length,
									  src_pattern_length);
						offset = (int)(ip_index - match_index);
					}
					if (DELTANEXTU16(chain_table, match_index) > match_index)
						break;
					match_index -= DELTANEXTU16(chain_table, match_index);
					continue;
				}
			}
		} /* PA optimization */

		/* follow current chain */
		match_index -= DELTANEXTU16(chain_table, match_index + match_chain_pos);

	} /* while ((matchIndex>=lowestMatchIndex) && (nbAttempts)) */

	if (dict == USING_DICT_CTX_HC && nb_attempts > 0 && longest < max_length &&
	    within_start_distance) {
		size_t const dict_end_offset =
			(size_t)(dict_ctx->end - dict_ctx->prefix_start) + dict_ctx->dict_limit;
		u32 dict_match_index = dict_ctx->hash_table[lz4hc_hash_ptr(ip)];

		match_index = dict_match_index + lowest_match_index - (u32)dict_end_offset;

		while (ip_index - match_index <= LZ4_DISTANCE_MAX && longest < max_length &&
		       nb_attempts--) {
			const u8 *const match_ptr =
				dict_ctx->prefix_start - dict_ctx->dict_limit + dict_match_index;

			if (lz4_read32(match_ptr) == pattern) {
				int mlt;
				int back = 0;
				const u8 *v_limit = ip + (dict_end_offset - dict_match_index);

				if (v_limit > i_high_limit)
					v_limit = i_high_limit;
				mlt = (int)lz4_count(ip + MINMATCH, match_ptr + MINMATCH,
						     v_limit) +
				      MINMATCH;
				back = look_back_length ?
					       lz4hc_count_back(ip, match_ptr, i_low_limit,
								dict_ctx->prefix_start) :
					       0;
				mlt -= back;
				if (mlt > longest) {
					longest = mlt;
					offset = (int)(ip_index - match_index);
					s_back = back;
				}
			}

			{
				u32 const next_offset =
					DELTANEXTU16(dict_ctx->chain_table, dict_match_index);
				dict_match_index -= next_offset;
				match_index -= next_offset;
			}
		}
	}

	{
		struct lz4hc_match md;

		md.len = longest;
		md.off = offset;
		md.back = s_back;
		return md;
	}
}

static __always_inline struct lz4hc_match
lz4hc_insert_and_find_best_match(struct lz4hc_cctx_internal *const hc4,
				 const u8 *const ip, const u8 *const i_limit,
				 const int max_nb_attempts,
				 const int pattern_analysis,
				 const enum lz4hc_dict_ctx_directive dict)
{
	/*
	 * note : LZ4HC_InsertAndGetWiderMatch() is able to modify the starting position of a
	 * match (*startpos),
	 * but this won't be the case here, as we define iLowLimit==ip,
	 * so LZ4HC_InsertAndGetWiderMatch() won't be allowed to search past ip
	 */
	return lz4hc_insert_and_get_wider_match(hc4, ip, ip, i_limit, MINMATCH - 1,
						max_nb_attempts, pattern_analysis,
						0 /* chainSwap */, dict, FAVOR_COMPRESSION_RATIO);
}

static __always_inline void lz4hc_adjust_match2(const u8 **start2, struct lz4hc_match *m2,
						const u8 *limit_ptr, const u8 *start3,
						struct lz4hc_match m3)
{
	if (*start2 < limit_ptr) {
		int correction = (int)(limit_ptr - *start2);

		*start2 += correction;
		m2->len -= correction;
		if (m2->len < MINMATCH) {
			*start2 = start3;
			*m2 = m3;
		}
	}
}

/*
 * preconditions:
 * - *srcSizePtr within [1, LZ4_MAX_INPUT_SIZE]
 * - src is valid
 * - maxOutputSize >= 1
 * - dst is valid
 */
static __always_inline int
lz4hc_compress_hash_chain(struct lz4hc_cctx_internal *const ctx, const char *const src,
			  char *const dst, int *src_size_ptr, int const max_output_size,
			  int max_nb_attempts, const enum lz4_limited_output_directive limit,
			  const enum lz4hc_dict_ctx_directive dict)
{
	const int input_size = *src_size_ptr;
	const int pattern_analysis = (max_nb_attempts > 128); /* levels 9+ */

	const u8 *ip = (const u8 *)src;
	const u8 *anchor = ip;
	const u8 *const iend = ip + input_size;
	const u8 *mflimit; /* set after the size check : would precede a small input */
	const u8 *matchlimit;

	u8 *op = (u8 *)dst;
	/* fillOutput : keep room for the final run of literals (LZ4 format restriction) */
	u8 *const oend = op + max_output_size - ((limit == FILL_OUTPUT) ? LASTLITERALS : 0);

	const u8 *start0;
	const u8 *start2 = NULL;
	const u8 *start3 = NULL;
	struct lz4hc_match m0, m1, m2, m3;
	const struct lz4hc_match nomatch = { 0, 0, 0 };

	/* init */

	/* preconditions verifications */

	*src_size_ptr = 0;
	if (input_size < lz4_min_length)
		goto _last_literals; /* Input too small, no compression (all literals) */
	mflimit = iend - MFLIMIT;
	matchlimit = (iend - LASTLITERALS);

	/* Main Loop */
	while (ip <= mflimit) {
		m1 = lz4hc_insert_and_find_best_match(ctx, ip, matchlimit, max_nb_attempts,
						      pattern_analysis, dict);
		if (m1.len < MINMATCH) {
			ip++;
			continue;
		}

		/* saved, in case we would skip too much */
		start0 = ip;
		m0 = m1;

search2:
		/*
		 * m1 (at ip) is the next match to encode, m0 (at start0 <= ip) its fallback.
		 * Search a longer match m2, starting before the end of m1.
		 */

		if (ip + m1.len <= mflimit) {
			start2 = ip + m1.len - 2;
			m2 = lz4hc_insert_and_get_wider_match(ctx, start2, ip + 0, matchlimit,
							      m1.len, max_nb_attempts,
							      pattern_analysis, 0, dict,
							      FAVOR_COMPRESSION_RATIO);
			start2 += m2.back;
		} else {
			m2 = nomatch; /* do not search further */
		}

		if (m2.len <= m1.len) { /* No better match => encode m1 immediately */
			if (lz4hc_encode_sequence(&ip, &op, &anchor, m1.len, m1.off, limit, oend))
				goto _dest_overflow;
			continue;
		}

		if (start0 < ip && (start2 < ip + m0.len)) {
			/*
			 * m1 was skipped at least once, and m2 starts early enough : restore
			 * m0
			 */
			ip = start0;
			m1 = m0;
		}

		if ((start2 - ip) < 3) { /* m1 too short before m2 : removed */
			ip = start2;
			m1 = m2;
			goto search2;
		}

		/*
		 * m2 (at start2) is the candidate after m1.
		 * Search a longer match m3, starting before the end of m2.
		 */
		while (1) {
			/*
			 * m1 will be cut where m2 starts, but keeps up to OPTIMAL_ML bytes (no
			 * extra length byte) :
			 * m2 is shifted after them, as long as it keeps at least MINMATCH
			 * bytes.
			 */
			if ((start2 - ip) < OPTIMAL_ML) {
				int const gap = (int)(start2 - ip);
				int new_ml = lz4_min_int(m1.len, OPTIMAL_ML);

				if (new_ml > gap + m2.len - MINMATCH)
					new_ml = gap + m2.len - MINMATCH;
				if (new_ml > gap) { /* shift m2 */
					start2 += new_ml - gap;
					m2.len -= new_ml - gap;
				}
			}

			if (start2 + m2.len <= mflimit) {
				start3 = start2 + m2.len - 3;
				m3 = lz4hc_insert_and_get_wider_match(ctx, start3, start2,
								      matchlimit, m2.len,
								      max_nb_attempts,
								      pattern_analysis, 0, dict,
								      FAVOR_COMPRESSION_RATIO);
				start3 += m3.back;
			} else {
				m3 = nomatch; /* do not search further */
			}

			if (m3.len > m2.len &&
			    (start3 <
			     ip + m1.len + 3)) { /* not enough room for m2 between m1 and m3 */
				if (start3 >= (ip + m1.len)) {
					/*
					 * m3 starts after m1 : encode m1, then m3 becomes m1,
					 * and m2, moved after m1 if needed (replaced by m3 if
					 * too short), becomes the fallback m0
					 */
					lz4hc_adjust_match2(&start2, &m2, ip + m1.len, start3,
							    m3);

					if (lz4hc_encode_sequence(&ip, &op, &anchor, m1.len,
								  m1.off, limit, oend))
						goto _dest_overflow;
					ip = start3;
					m1 = m3;

					start0 = start2;
					m0 = m2;
					goto search2;
				}

				/* m3 starts within m1 : m3 replaces m2 */
				start2 = start3;
				m2 = m3;
				continue;
			}

			/* encode m1, cut where m2 starts */
			if (start2 < ip + m1.len)
				m1.len = (int)(start2 - ip);
			if (lz4hc_encode_sequence(&ip, &op, &anchor, m1.len, m1.off, limit, oend))
				goto _dest_overflow;

			/* m2 becomes m1 */
			ip = start2;
			m1 = m2;

			if (m3.len <= m1.len) { /* No better match => encode m1 (former m2) */
				if (lz4hc_encode_sequence(&ip, &op, &anchor, m1.len, m1.off,
							  limit, oend))
					goto _dest_overflow;
				break;
			}

			/* m3 becomes m2 */
			start2 = start3;
			m2 = m3;
		}
	}

_last_literals:
	if (lz4hc_encode_last_literals(&ip, &op, &anchor, iend, limit, oend))
		return 0; /* not enough space in @dst */

	/* End */
	*src_size_ptr = (int)(((const char *)ip) - src);
	return (int)(((char *)op) - dst);

_dest_overflow:
	if (limit != FILL_OUTPUT)
		return 0; /* compression failed */
	lz4hc_encode_last_sequence_fill_output(&ip, &op, &anchor, m1.len, m1.off, oend);
	goto _last_literals;
}

static int lz4hc_compress_generic_internal(struct lz4hc_cctx_internal *const ctx,
					   const char *const src, char *const dst,
					   int *const src_size_ptr, int const dst_capacity,
					   int c_level,
					   const enum lz4_limited_output_directive limit,
					   const enum lz4hc_dict_ctx_directive dict)
{
	/* input sanitization */
	if ((u32)*src_size_ptr > (u32)LZ4_MAX_INPUT_SIZE)
		return 0; /* Unsupported input size (too large or negative) */
	if (dst_capacity < 1)
		return 0; /* Invalid: impossible to store anything */
	/* since dstCapacity >= 1, dst must be valid */
	if (*src_size_ptr == 0) {
		*dst = 0;
		return 1;
	}
	/* since *srcSizePtr >= 1, src must be valid */

	ctx->end += *src_size_ptr;
	{
		struct lz4hc_cparams const c_param = lz4hc_get_clevel_params(c_level);
		int const src_size = *src_size_ptr;
		int result;

		if (c_param.strat == LZ4MID) {
			result = lz4mid_compress(ctx, src, dst, src_size_ptr, dst_capacity, limit,
						 dict);
#ifndef __KERNEL__
		} else if (c_param.strat == LZ4HC) {
#else
		} else {
#endif
			result = lz4hc_compress_hash_chain(ctx, src, dst, src_size_ptr,
							   dst_capacity, c_param.nb_searches,
							   limit, dict);
		}
		if (limit == FILL_OUTPUT && result > 0 && (*src_size_ptr < src_size)) {
			/*
			 * fillOutput : compression stopped before the end of input.
			 * The rest of input is left to the next block : it isn't history yet,
			 * and the positions already inserted into it are dropped (LZ4MID drops
			 * its own).
			 * Note : a failed compression is different : lz4frame stores its block
			 * uncompressed,
			 * and the next block still references it.
			 */
			const u8 *const consumed_end = (const u8 *)src + *src_size_ptr;
			u32 const consumed_idx =
				ctx->dict_limit + (u32)(consumed_end - ctx->prefix_start);
			if (c_param.strat != LZ4MID && ctx->next_to_update > consumed_idx) {
				lz4hc_drop_positions(ctx, consumed_end,
						     consumed_end +
							     (ctx->next_to_update - consumed_idx),
						     c_param.strat);
				ctx->next_to_update = consumed_idx;
			}
			ctx->end = consumed_end;
		}
		return result;
	}
}

static void lz4hc_set_external_dict(struct lz4hc_cctx_internal *ctx_ptr, const u8 *new_block);

static int lz4hc_compress_generic_no_dict_ctx(struct lz4hc_cctx_internal *const ctx,
					      const char *const src, char *const dst,
					      int *const src_size_ptr, int const dst_capacity,
					      int c_level,
					      enum lz4_limited_output_directive limit)
{
	return lz4hc_compress_generic_internal(ctx, src, dst, src_size_ptr, dst_capacity, c_level,
					       limit, NO_DICT_CTX);
}

static int is_state_compatible(const struct lz4hc_cctx_internal *ctx1,
			       const struct lz4hc_cctx_internal *ctx2)
{
	int const is_mid1 = lz4hc_get_clevel_params(ctx1->compression_level).strat == LZ4MID;
	int const is_mid2 = lz4hc_get_clevel_params(ctx2->compression_level).strat == LZ4MID;

	return !(is_mid1 ^ is_mid2);
}

static int lz4hc_compress_generic_dict_ctx(struct lz4hc_cctx_internal *const ctx,
					   const char *const src, char *const dst,
					   int *const src_size_ptr, int const dst_capacity,
					   int c_level, enum lz4_limited_output_directive limit)
{
	const size_t position =
		(size_t)(ctx->end - ctx->prefix_start) + (ctx->dict_limit - ctx->low_limit);

	if (position >= LZ4_64K) {
		ctx->dict_ctx = NULL;
		return lz4hc_compress_generic_no_dict_ctx(ctx, src, dst, src_size_ptr,
							  dst_capacity, c_level, limit);
	} else if (position == 0 &&
		   *src_size_ptr >= lz4hc_get_clevel_params(c_level).dict_copy_min &&
		   is_state_compatible(ctx, ctx->dict_ctx)) {
		/*
		 * parameters and extension belong to the working context, not to the
		 * dictionary
		 */
		s8 const favor_dec_speed = ctx->favor_dec_speed;
		s8 const has_workspace = ctx->has_workspace;

		LZ4_memcpy(ctx, ctx->dict_ctx, sizeof(struct lz4hc_cctx_internal));
		lz4hc_set_external_dict(ctx, (const u8 *)src);
		ctx->compression_level = (short)c_level;
		ctx->favor_dec_speed = favor_dec_speed;
		ctx->has_workspace = has_workspace;
		return lz4hc_compress_generic_no_dict_ctx(ctx, src, dst, src_size_ptr,
							  dst_capacity, c_level, limit);
	} else {
		return lz4hc_compress_generic_internal(ctx, src, dst, src_size_ptr, dst_capacity,
						       c_level, limit, USING_DICT_CTX_HC);
	}
}

static int lz4hc_compress_generic(struct lz4hc_cctx_internal *const ctx, const char *const src,
				  char *const dst, int *const src_size_ptr,
				  int const dst_capacity, int c_level,
				  enum lz4_limited_output_directive limit)
{
	if (!ctx->dict_ctx) {
		return lz4hc_compress_generic_no_dict_ctx(ctx, src, dst, src_size_ptr,
							  dst_capacity, c_level, limit);
	} else {
		return lz4hc_compress_generic_dict_ctx(ctx, src, dst, src_size_ptr, dst_capacity,
						       c_level, limit);
	}
}

static size_t lz4_stream_hc_t_alignment(void)
{
#if LZ4_ALIGN_TEST
	return __alignof__(LZ4_streamHC_t);
#else
	return 1;
#endif
}

/*
 * state is presumed correctly initialized,
 * in which case its size and alignment have already been validate
 */
static int lz4_compress_hc_ext_state_fast_reset(void *state, const char *src, char *dst,
						int src_size, int dst_capacity,
						int compression_level)
{
	struct lz4hc_cctx_internal *const ctx = &((LZ4_streamHC_t *)state)->internal_donotuse;

	if (!lz4_is_aligned(state, lz4_stream_hc_t_alignment()))
		return 0;
	LZ4_resetStreamHC_fast((LZ4_streamHC_t *)state, compression_level);
	lz4hc_init_internal(ctx, (const u8 *)src);
	if (dst_capacity < LZ4_compressBound(src_size))
		return lz4hc_compress_generic(ctx, src, dst, &src_size, dst_capacity,
					      compression_level, LIMITED_OUTPUT);
	else
		return lz4hc_compress_generic(ctx, src, dst, &src_size, dst_capacity,
					      compression_level, NOT_LIMITED);
}

static int lz4_compress_hc_ext_state(void *state, const char *src, char *dst, int src_size,
				     int dst_capacity, int compression_level)
{
	LZ4_streamHC_t *const ctx = LZ4_initStreamHC(state, sizeof(*ctx));

	if (!ctx)
		return 0; /* init failure */
	return lz4_compress_hc_ext_state_fast_reset(state, src, dst, src_size, dst_capacity,
						    compression_level);
}

int LZ4_compress_HC(const char *src, char *dst, int src_size, int dst_capacity,
		    int compression_level, void *wrkmem)
{
	return lz4_compress_hc_ext_state(wrkmem, src, dst, src_size, dst_capacity,
					 compression_level);
}
EXPORT_SYMBOL(LZ4_compress_HC);

static void lz4hc_set_compression_level(LZ4_streamHC_t *lz4_stream_hc_ptr, int compression_level);

static LZ4_streamHC_t *lz4_init_stream_hc(void *buffer, size_t size)
{
	LZ4_streamHC_t *const lz4_stream_hc_ptr = (LZ4_streamHC_t *)buffer;

	/* check conditions */
	if (!buffer)
		return NULL;
	if (size < sizeof(LZ4_streamHC_t))
		return NULL;
	if (!lz4_is_aligned(buffer, lz4_stream_hc_t_alignment()))
		return NULL;
	/* init */
	{
		struct lz4hc_cctx_internal *const hcstate =
			&lz4_stream_hc_ptr->internal_donotuse;
		MEM_INIT(hcstate, 0, sizeof(*hcstate));
		hcstate->has_workspace = (size >= LZ4_STREAMHC_EXTSIZE);
	}
	lz4hc_set_compression_level(lz4_stream_hc_ptr, LZ4HC_CLEVEL_DEFAULT);
	return lz4_stream_hc_ptr;
}

union lz4_stream_hc_u *__must_check LZ4_initStreamHC(void *buffer, size_t size)
{
	return lz4_init_stream_hc(buffer, size);
}
EXPORT_SYMBOL(LZ4_initStreamHC);

/*
 * size of an initialized state, to initialize it again : extended states are followed by their
 * buffer
 */
static size_t lz4hc_sizeof_state(const LZ4_streamHC_t *s)
{
	return s->internal_donotuse.has_workspace ? LZ4_STREAMHC_EXTSIZE : sizeof(*s);
}

void LZ4_resetStreamHC_fast(LZ4_streamHC_t *lz4_stream_hc_ptr, int compression_level)
{
	struct lz4hc_cctx_internal *const s = &lz4_stream_hc_ptr->internal_donotuse;

	/*
	 * also after a failed compression : its positions are below @end, hence out of reach
	 * of the next stream
	 */

	s->dict_limit += (u32)(s->end - s->prefix_start);
	s->prefix_start = NULL;
	s->end = NULL;
	s->dict_ctx = NULL;
	lz4hc_set_compression_level(lz4_stream_hc_ptr, compression_level);
}
EXPORT_SYMBOL(LZ4_resetStreamHC_fast);

static void lz4hc_set_compression_level(LZ4_streamHC_t *lz4_stream_hc_ptr, int compression_level)
{
	if (compression_level < 1)
		compression_level = LZ4HC_CLEVEL_DEFAULT;
	if (compression_level > LZ4HC_CLEVEL_MAX)
		compression_level = LZ4HC_CLEVEL_MAX;
	lz4_stream_hc_ptr->internal_donotuse.compression_level = (short)compression_level;
}

/*
 * LZ4_loadDictHC() :
 * LZ4_streamHCPtr is presumed properly initialized
 */
int LZ4_loadDictHC(LZ4_streamHC_t *lz4_stream_hc_ptr, const char *dictionary, int dict_size)
{
	struct lz4hc_cctx_internal *const ctx_ptr = &lz4_stream_hc_ptr->internal_donotuse;
	struct lz4hc_cparams cp;

	if (dict_size < 0)
		dict_size = 0; /* invalid size : no dictionary */
	if (dict_size > LZ4_64K) {
		dictionary += (size_t)dict_size - LZ4_64K;
		dict_size = LZ4_64K;
	}
	/*
	 * need a full initialization, there are bad side-effects when using resetFast(),
	 * but preserve parameters
	 */
	{
		int const c_level = ctx_ptr->compression_level;
		s8 const favor_dec_speed = ctx_ptr->favor_dec_speed;

		lz4_init_stream_hc(lz4_stream_hc_ptr, lz4hc_sizeof_state(lz4_stream_hc_ptr));
		lz4hc_set_compression_level(lz4_stream_hc_ptr, c_level);
		ctx_ptr->favor_dec_speed = favor_dec_speed;
		cp = lz4hc_get_clevel_params(c_level);
	}
	lz4hc_init_internal(ctx_ptr, (const u8 *)dictionary);
	ctx_ptr->end = (const u8 *)dictionary + dict_size;
	if (cp.strat == LZ4MID) {
		lz4mid_fill_htable(ctx_ptr, dictionary, (size_t)dict_size);
	} else {
		if (dict_size >= LZ4HC_HASHSIZE)
			lz4hc_insert(ctx_ptr, ctx_ptr->end - 3);
	}
	return dict_size;
}
EXPORT_SYMBOL(LZ4_loadDictHC);

void LZ4_attach_HC_dictionary(LZ4_streamHC_t *working_stream,
			      const LZ4_streamHC_t *dictionary_stream)
{
	working_stream->internal_donotuse.dict_ctx =
		dictionary_stream ? &dictionary_stream->internal_donotuse : NULL;
}

/* compression */

static void lz4hc_set_external_dict(struct lz4hc_cctx_internal *ctx_ptr, const u8 *new_block)
{
	if (lz4hc_get_clevel_params(ctx_ptr->compression_level).strat != LZ4MID) {
		u32 const end_idx =
			ctx_ptr->dict_limit + (u32)(ctx_ptr->end - ctx_ptr->prefix_start);
		u32 idx;

		if (ctx_ptr->end >= ctx_ptr->prefix_start + 4)
			lz4hc_insert(ctx_ptr,
				     ctx_ptr->end -
					     3); /* Referencing remaining dictionary content */
		/*
		 * last positions can't be inserted : don't leave stale chains from previous
		 * history
		 */
		for (idx = ctx_ptr->next_to_update; idx < end_idx; idx++)
			DELTANEXTU16(ctx_ptr->chain_table, idx) = 0;
	}

	/*
	 * Only one memory segment for extDict, so any previous extDict is lost at this stage
	 */
	ctx_ptr->low_limit = ctx_ptr->dict_limit;
	ctx_ptr->dict_start = ctx_ptr->prefix_start;
	ctx_ptr->dict_limit += (u32)(ctx_ptr->end - ctx_ptr->prefix_start);
	ctx_ptr->prefix_start = new_block;
	ctx_ptr->end = new_block;
	ctx_ptr->next_to_update =
		ctx_ptr->dict_limit; /* match referencing will resume from there */

	/* cannot reference an extDict and a dictCtx at the same time */
	ctx_ptr->dict_ctx = NULL;
}

static int lz4_compress_hc_continue_generic(LZ4_streamHC_t *lz4_stream_hc_ptr, const char *src,
					    char *dst, int *src_size_ptr, int dst_capacity,
					    enum lz4_limited_output_directive limit)
{
	struct lz4hc_cctx_internal *const ctx_ptr = &lz4_stream_hc_ptr->internal_donotuse;

	/* auto-init if forgotten */
	if (!ctx_ptr->prefix_start)
		lz4hc_init_internal(ctx_ptr, (const u8 *)src);

	/* Check overflow */
	if ((size_t)(ctx_ptr->end - ctx_ptr->prefix_start) + ctx_ptr->dict_limit > LZ4_2G) {
		size_t dict_size = (size_t)(ctx_ptr->end - ctx_ptr->prefix_start);

		if (dict_size > LZ4_64K)
			dict_size = LZ4_64K;
		LZ4_loadDictHC(lz4_stream_hc_ptr, (const char *)(ctx_ptr->end) - dict_size,
			       (int)dict_size);
	}

	/* Check if blocks follow each other */
	if ((const u8 *)src != ctx_ptr->end)
		lz4hc_set_external_dict(ctx_ptr, (const u8 *)src);

	/* Check overlapping input/dictionary space */
	{
		const u8 *source_end = (const u8 *)src + *src_size_ptr;
		const u8 *const dict_begin = ctx_ptr->dict_start;
		const u8 *const dict_end =
			ctx_ptr->dict_start + (ctx_ptr->dict_limit - ctx_ptr->low_limit);
		if (source_end > dict_begin && ((const u8 *)src < dict_end)) {
			if (source_end > dict_end)
				source_end = dict_end;
			ctx_ptr->low_limit += (u32)(source_end - ctx_ptr->dict_start);
			ctx_ptr->dict_start += (u32)(source_end - ctx_ptr->dict_start);
			/* invalidate dictionary is it's too small */
			if (ctx_ptr->dict_limit - ctx_ptr->low_limit < LZ4HC_HASHSIZE) {
				ctx_ptr->low_limit = ctx_ptr->dict_limit;
				ctx_ptr->dict_start = ctx_ptr->prefix_start;
			}
		}
	}

	return lz4hc_compress_generic(ctx_ptr, src, dst, src_size_ptr, dst_capacity,
				      ctx_ptr->compression_level, limit);
}

int LZ4_compress_HC_continue(LZ4_streamHC_t *lz4_stream_hc_ptr, const char *src, char *dst,
			     int src_size, int dst_capacity)
{
	if (dst_capacity < LZ4_compressBound(src_size))
		return lz4_compress_hc_continue_generic(lz4_stream_hc_ptr, src, dst, &src_size,
							dst_capacity, LIMITED_OUTPUT);
	else
		return lz4_compress_hc_continue_generic(lz4_stream_hc_ptr, src, dst, &src_size,
							dst_capacity, NOT_LIMITED);
}
EXPORT_SYMBOL(LZ4_compress_HC_continue);
