/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _ION_CDSP_H
#define _ION_CDSP_H

#include <linux/err.h>
#include <linux/kconfig.h>
#include <linux/types.h>

struct dma_buf;

#define ION_SECURE_CARVEOUT_HEAP_NAME	"secure_carveout"

#if IS_ENABLED(CONFIG_DMABUF_HEAPS_QCOM_CDSP)
int ion_cdsp_init(void);
struct dma_buf *ion_cdsp_alloc(size_t len);
#else
static inline int ion_cdsp_init(void)
{
	return -ENODEV;
}

static inline struct dma_buf *ion_cdsp_alloc(size_t len)
{
	return ERR_PTR(-ENODEV);
}
#endif

#endif
