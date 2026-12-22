/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LZ4ACCEL_H__
#define __LZ4ACCEL_H__

#include <linux/kconfig.h>
#include <linux/types.h>

#define LZ4_FAST_SRC_MARGIN	32
#define LZ4_FAST_DST_MARGIN	128

#if !defined(PREBOOT) && IS_ENABLED(CONFIG_ARM64) && \
	IS_ENABLED(CONFIG_KERNEL_MODE_NEON)

#include <linux/linkage.h>
#include <asm/neon.h>
#include <asm/simd.h>

asmlinkage int _lz4_decompress_asm(u8 **dst_ptr, u8 *dst_begin,
				   u8 *dst_end, const u8 **src_ptr,
				   const u8 *src_end, bool dip);

int LZ4_arm64_decompress_safe(const char *src, char *dst, int src_size,
			      int dst_capacity, bool dip);
int LZ4_arm64_decompress_safe_partial(const char *src, char *dst,
				      int src_size, int target_size,
				      int dst_capacity);

static inline int lz4_decompress_asm(u8 **dst_ptr, u8 *dst_begin,
				     u8 *dst_end, const u8 **src_ptr,
				     const u8 *src_end, bool dip)
{
	int ret;

	if (!system_capabilities_finalized() || !may_use_simd())
		return 0;

	scoped_ksimd() {
		ret = _lz4_decompress_asm(dst_ptr, dst_begin, dst_end,
					  src_ptr, src_end, dip);
	}

	return ret;
}

#endif

#endif /* __LZ4ACCEL_H__ */
