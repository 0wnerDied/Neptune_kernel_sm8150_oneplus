/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * LZ4 - Fast LZ compression algorithm
 * Header File
 * Copyright (c) Yann Collet. All rights reserved.
 */

#ifndef LZ4_H_2983827168210
#define LZ4_H_2983827168210

#include <linux/bits.h>
#include <linux/compiler.h>
#include <linux/export.h>
#include <linux/limits.h>
#include <linux/string.h>
#include <linux/types.h>

/*
 * LZ4 relies on memcpy with a constant size being inlined. In freestanding
 * environments, use __builtin_memcpy() so the compiler applies its specialized
 * memcpy() inlining logic.
 */
#define LZ4_memcpy(dst, src, size)	__builtin_memcpy(dst, src, size)
#define LZ4_memset(dst, src, size)	__builtin_memset(dst, src, size)
#define LZ4_memmove(dst, src, size)	__builtin_memmove(dst, src, size)

#if defined(LZ4_FREESTANDING) && (LZ4_FREESTANDING == 1)
#define LZ4_HEAPMODE 0
#define LZ4HC_HEAPMODE 0
#define LZ4_STATIC_LINKING_ONLY_DISABLE_MEMORY_ALLOCATION 1
#elif !defined(LZ4_FREESTANDING)
#define LZ4_FREESTANDING 0
#endif

/* Version */
#define LZ4_VERSION_MAJOR	1
#define LZ4_VERSION_MINOR	11
#define LZ4_VERSION_RELEASE	1

#define LZ4_VERSION_NUMBER \
	(LZ4_VERSION_MAJOR * 100 * 100 + LZ4_VERSION_MINOR * 100 + \
	 LZ4_VERSION_RELEASE)
#define LZ4_VERSION_STRING	"1.11.1"

/* Tuning memory usage */
#define LZ4_MEMORY_USAGE_MIN		10
#define LZ4_MEMORY_USAGE_DEFAULT	14
#define LZ4_MEMORY_USAGE_MAX		20

#ifndef LZ4_MEMORY_USAGE
#define LZ4_MEMORY_USAGE LZ4_MEMORY_USAGE_DEFAULT
#endif

#if (LZ4_MEMORY_USAGE < LZ4_MEMORY_USAGE_MIN)
#error "LZ4_MEMORY_USAGE is too small!"
#endif

#if (LZ4_MEMORY_USAGE > LZ4_MEMORY_USAGE_MAX)
#error "LZ4_MEMORY_USAGE is too large!"
#endif

/*
 * LZ4_ACCELERATION_DEFAULT:
 * Select "acceleration" for LZ4_compress_fast() when parameter value <= 0.
 * Any value higher than LZ4_ACCELERATION_MAX is clamped to it.
 */
#define LZ4_ACCELERATION_DEFAULT	1
#define LZ4_ACCELERATION_MAX		65537

#define LZ4_MAX_INPUT_SIZE		0x7E000000
#define LZ4_COMPRESSBOUND(isize)	LZ4_compressBound(isize)

/*
 * Private Definitions:
 * Exposed only to allow static allocation of LZ4_stream_t and
 * LZ4_streamDecode_t.
 */
#define LZ4_HASHLOG			(LZ4_MEMORY_USAGE - 2)
#define LZ4_HASHTABLESIZE		BIT(LZ4_MEMORY_USAGE)
#define LZ4_HASH_SIZE_U32		BIT(LZ4_HASHLOG)
#define LZ4_STREAM_MINSIZE		(BIT(LZ4_MEMORY_USAGE) + 32)
#define LZ4_STREAMDECODE_MINSIZE	32

struct lz4_stream_internal {
	u32 hash_table[LZ4_HASH_SIZE_U32];
	const u8 *dictionary;
	const struct lz4_stream_internal *dict_ctx;
	u32 current_offset;
	u32 table_type;
	u32 dict_size;
};

union lz4_stream_u {
	char min_state_size[LZ4_STREAM_MINSIZE];
	struct lz4_stream_internal internal_donotuse;
};

#define LZ4_stream_t union lz4_stream_u

struct lz4_stream_decode_internal {
	const u8 *external_dict;
	const u8 *prefix_end;
	size_t ext_dict_size;
	size_t prefix_size;
};

union lz4_stream_decode_u {
	char min_state_size[LZ4_STREAMDECODE_MINSIZE];
	struct lz4_stream_decode_internal internal_donotuse;
};

#define LZ4_streamDecode_t union lz4_stream_decode_u

/* Simple & Advanced Functions */
int LZ4_compress_default(const char *src, char *dst, int src_size,
			 int dst_capacity, void *wrkmem);
int LZ4_decompress_safe(const char *src, char *dst, int compressed_size,
			int dst_capacity);
int LZ4_compressBound(int input_size);
int LZ4_compress_fast(const char *src, char *dst, int src_size,
		      int dst_capacity, int acceleration, void *wrkmem);

#define LZ4_compress_destSize(src, dst, src_size_ptr, target_dst_size, wrkmem) \
	LZ4_compress_destSize_extState(wrkmem, src, dst, src_size_ptr, \
				       target_dst_size, 1)

int LZ4_compress_destSize_extState(void *state, const char *src, char *dst,
				   int *src_size_ptr, int target_dst_size,
				   int acceleration);
int LZ4_decompress_safe_partial(const char *src, char *dst, int src_size,
				int target_output_size, int dst_capacity);

/* Streaming Compression Functions */
int LZ4_loadDict(LZ4_stream_t *stream_ptr, const char *dictionary,
		 int dict_size);
void LZ4_attach_dictionary(LZ4_stream_t *working_stream,
			   const LZ4_stream_t *dictionary_stream);
int LZ4_compress_fast_continue(LZ4_stream_t *stream_ptr, const char *src,
			       char *dst, int src_size, int dst_capacity,
			       int acceleration);
int LZ4_saveDict(LZ4_stream_t *stream_ptr, char *safe_buffer,
		 int max_dict_size);

/* Streaming Decompression Functions */
int LZ4_setStreamDecode(LZ4_streamDecode_t *lz4_stream_decode,
			const char *dictionary, int dict_size);

#define LZ4_DECODER_RING_BUFFER_SIZE(max_block_size) \
	(65536 + 64 + (max_block_size))

int LZ4_decompress_safe_continue(LZ4_streamDecode_t *lz4_stream_decode,
				 const char *src, char *dst, int src_size,
				 int dst_capacity);
int LZ4_decompress_safe_usingDict(const char *src, char *dst, int src_size,
				  int dst_capacity, const char *dict_start,
				  int dict_size);

/* Legacy fast decompression (used by preboot unlz4 and exported ABI) */
int LZ4_decompress_fast(const char *src, char *dst, int original_size);
int LZ4_decompress_fast_continue(LZ4_streamDecode_t *lz4_stream_decode,
				 const char *src, char *dst, int original_size);

#ifdef LZ4_STATIC_LINKING_ONLY

int LZ4_compress_fast_extState_fastReset(void *state, const char *src,
					 char *dst, int src_size,
					 int dst_capacity, int acceleration);

/*
 * The distance between input and output shrinks by the expansion of
 * incompressible data, up to (compressed_size >> 8) + 2 bytes, and must stay
 * larger than the 63 bytes the decoder can write beyond a copy:
 * margin = (compressed_size >> 8) + 2 + 63.
 */
#define LZ4_DECOMPRESS_INPLACE_MARGIN(compressed_size) \
	(((compressed_size) >> 8) + 65)
#define LZ4_DECOMPRESS_INPLACE_BUFFER_SIZE(decompressed_size) \
	({ \
		typeof(decompressed_size) _dsize = (decompressed_size); \
		_dsize + LZ4_DECOMPRESS_INPLACE_MARGIN(_dsize); \
	})

#ifndef LZ4_DISTANCE_MAX
#define LZ4_DISTANCE_MAX 65535
#endif

#define LZ4_COMPRESS_INPLACE_MARGIN (LZ4_DISTANCE_MAX + 32)
#define LZ4_COMPRESS_INPLACE_BUFFER_SIZE(max_compressed_size) \
	((max_compressed_size) + LZ4_COMPRESS_INPLACE_MARGIN)

#endif /* LZ4_STATIC_LINKING_ONLY */

#endif /* LZ4_H_2983827168210 */
