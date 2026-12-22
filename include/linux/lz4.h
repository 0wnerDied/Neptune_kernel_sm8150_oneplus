/* SPDX-License-Identifier: BSD-2-Clause */
/* LZ4 compatibility wrapper for Linux kernel */

#ifndef __LINUX_LZ4_H__
#define __LINUX_LZ4_H__

#include <linux/kconfig.h>
#include <linux/types.h>

#define LZ4_STATIC_LINKING_ONLY

#include "../../lib/lz4/lz4.h"
#include "../../lib/lz4/lz4hc.h"

#define LZ4_stream_t		union lz4_stream_u
#define LZ4_streamDecode_t	union lz4_stream_decode_u
#define LZ4_streamHC_t		union lz4_stream_hc_u

#define LZ4_MEM_COMPRESS	LZ4_STREAM_MINSIZE
#define LZ4HC_MEM_COMPRESS	LZ4_STREAMHC_MINSIZE

#define LZ4HC_MIN_CLEVEL	LZ4HC_CLEVEL_MIN
#define LZ4HC_DEFAULT_CLEVEL	LZ4HC_CLEVEL_DEFAULT
#define LZ4HC_MAX_CLEVEL	LZ4HC_CLEVEL_MAX

#define LZ4_compress_destSize(src, dst, src_size_ptr, target_dst_size, wrkmem) \
	LZ4_compress_destSize_extState(wrkmem, src, dst, src_size_ptr, \
				       target_dst_size, 1)

int LZ4_compressBound(int input_size);
int LZ4_compress_destSize_extState(void *state, const char *src, char *dst,
				   int *src_size_ptr, int target_dst_size,
				   int acceleration);
int LZ4_compress_fast_extState_fastReset(void *state, const char *src,
					 char *dst, int src_size,
					 int dst_capacity, int acceleration);
int LZ4_loadDict(LZ4_stream_t *stream_ptr, const char *dictionary,
		 int dict_size);
int LZ4_saveDict(LZ4_stream_t *stream_ptr, char *safe_buffer,
		 int max_dict_size);
int LZ4_setStreamDecode(LZ4_streamDecode_t *lz4_stream_decode,
			const char *dictionary, int dict_size);
int LZ4_decompress_safe_usingDict(const char *src, char *dst, int src_size,
				  int dst_capacity, const char *dict_start,
				  int dict_size);

union lz4_stream_hc_u * __must_check LZ4_initStreamHC(void *buffer,
						      size_t size);
void LZ4_resetStreamHC_fast(LZ4_streamHC_t *stream_hc_ptr,
			    int compression_level);
int LZ4_loadDictHC(LZ4_streamHC_t *stream_hc_ptr, const char *dictionary,
		   int dict_size);

#endif
