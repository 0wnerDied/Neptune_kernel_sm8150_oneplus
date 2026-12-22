/* SPDX-License-Identifier: BSD-2-Clause */
/* LZ4 compatibility wrapper for Linux kernel */

#ifndef __LINUX_LZ4_H__
#define __LINUX_LZ4_H__

#include <linux/kconfig.h>
#include <linux/types.h>

#define LZ4_STATIC_LINKING_ONLY

#include "../../lib/lz4/lz4.h"
#include "../../lib/lz4/lz4hc.h"

#define LZ4_MEM_COMPRESS	LZ4_STREAM_MINSIZE
#define LZ4HC_MEM_COMPRESS	LZ4_STREAMHC_MINSIZE

#define LZ4HC_MIN_CLEVEL	LZ4HC_CLEVEL_MIN
#define LZ4HC_DEFAULT_CLEVEL	LZ4HC_CLEVEL_DEFAULT
#define LZ4HC_MAX_CLEVEL	LZ4HC_CLEVEL_MAX

#if IS_ENABLED(CONFIG_ARM64) && IS_ENABLED(CONFIG_KERNEL_MODE_NEON)
int LZ4_arm64_decompress_safe(const char *src, char *dst, int src_size,
			      int dst_capacity, bool dip);
int LZ4_arm64_decompress_safe_partial(const char *src, char *dst,
				      int src_size, int target_size,
				      int dst_capacity);
#else
static inline int LZ4_arm64_decompress_safe(const char *src, char *dst,
					    int src_size, int dst_capacity,
					    bool dip)
{
	return LZ4_decompress_safe(src, dst, src_size, dst_capacity);
}

static inline int LZ4_arm64_decompress_safe_partial(const char *src, char *dst,
						    int src_size,
						    int target_size,
						    int dst_capacity)
{
	return LZ4_decompress_safe_partial(src, dst, src_size, target_size,
					   dst_capacity);
}
#endif

#endif
