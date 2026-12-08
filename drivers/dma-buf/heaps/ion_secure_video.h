/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _ION_SECURE_VIDEO_H
#define _ION_SECURE_VIDEO_H

#include <linux/err.h>
#include <linux/kconfig.h>
#include <linux/types.h>

struct dma_buf;

#define ION_SECURE_HEAP_NAME		"secure_heap"
#define ION_SECURE_DISPLAY_HEAP_NAME	"secure_display"

#if IS_ENABLED(CONFIG_DMABUF_HEAPS_QCOM_SECURE_VIDEO)
void ion_secure_video_init(void);
bool ion_secure_video_available(unsigned int heap_id);
struct dma_buf *ion_secure_video_alloc(size_t len, unsigned int heap_id,
				       u32 flags);
#else
static inline void ion_secure_video_init(void)
{
}

static inline bool ion_secure_video_available(unsigned int heap_id)
{
	return false;
}

static inline struct dma_buf *
ion_secure_video_alloc(size_t len, unsigned int heap_id, u32 flags)
{
	return ERR_PTR(-ENODEV);
}
#endif

#endif
