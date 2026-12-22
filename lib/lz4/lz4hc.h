/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * LZ4 HC - High Compression Mode of LZ4
 * Header File
 * Copyright (c) Yann Collet. All rights reserved.
 */

#ifndef LZ4_HC_H_19834876238432
#define LZ4_HC_H_19834876238432

#include "lz4.h"

/* Compression levels */
#define LZ4HC_CLEVEL_MIN	2
#define LZ4HC_CLEVEL_DEFAULT	9
#define LZ4HC_CLEVEL_MAX	9

/*
 * Private Definitions:
 * Exposed only to allow static allocation of LZ4_streamHC_t.
 */
#define LZ4HC_DICTIONARY_LOGSIZE	16
#define LZ4HC_MAXD			BIT(LZ4HC_DICTIONARY_LOGSIZE)
#define LZ4HC_MAXD_MASK			(LZ4HC_MAXD - 1)

#define LZ4HC_HASH_LOG			15
#define LZ4HC_HASHTABLESIZE		BIT(LZ4HC_HASH_LOG)
#define LZ4HC_HASH_MASK			(LZ4HC_HASHTABLESIZE - 1)

struct lz4hc_cctx_internal {
	u32 hash_table[LZ4HC_HASHTABLESIZE];
	u16 chain_table[LZ4HC_MAXD];
	const u8 *end;
	const u8 *prefix_start;
	const u8 *dict_start;
	u32 dict_limit;
	u32 low_limit;
	u32 next_to_update;
	short compression_level;
	s8 favor_dec_speed;
	s8 has_workspace;
	const struct lz4hc_cctx_internal *dict_ctx;
};

#define LZ4_STREAMHC_MINSIZE	262200

union lz4_stream_hc_u {
	char min_state_size[LZ4_STREAMHC_MINSIZE];
	struct lz4hc_cctx_internal internal_donotuse;
};

#define LZ4_streamHC_t		union lz4_stream_hc_u
#define LZ4_STREAMHC_EXTSIZE	(sizeof(LZ4_streamHC_t) + 65584)

/* Block Compression */
int LZ4_compress_HC(const char *src, char *dst, int src_size, int dst_capacity,
		    int compression_level, void *wrkmem);

/* Streaming Compression */
union lz4_stream_hc_u * __must_check LZ4_initStreamHC(void *buffer,
						      size_t size);
void LZ4_resetStreamHC_fast(LZ4_streamHC_t *stream_hc_ptr,
			    int compression_level);
int LZ4_loadDictHC(LZ4_streamHC_t *stream_hc_ptr, const char *dictionary,
		   int dict_size);
int LZ4_compress_HC_continue(LZ4_streamHC_t *stream_hc_ptr, const char *src,
			     char *dst, int src_size, int max_dst_size);
void LZ4_attach_HC_dictionary(LZ4_streamHC_t *working_stream,
			      const LZ4_streamHC_t *dictionary_stream);

#endif /* LZ4_HC_H_19834876238432 */
