/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_DMA_BUF_QCOM_SECURE_BUFFER_H
#define _LINUX_DMA_BUF_QCOM_SECURE_BUFFER_H

#include <linux/err.h>
#include <linux/iommu/qcom-video.h>
#include <linux/kconfig.h>

struct dma_buf;
struct sg_table;

#if IS_REACHABLE(CONFIG_DMABUF_HEAPS_QCOM_SECURE_VIDEO)
bool qcom_secure_buffer_owned(struct dma_buf *dmabuf,
			      enum qcom_secure_buffer_type type);
struct dma_buf *qcom_secure_buffer_alloc(size_t len,
					enum qcom_secure_buffer_type type);
/* The caller holds the DMA-BUF reference while borrowing this table. */
const struct sg_table *qcom_secure_bitstream_sg_table(struct dma_buf *dmabuf);
const struct sg_table *qcom_secure_buffer_sg_table(struct dma_buf *dmabuf);
#else
static inline bool
qcom_secure_buffer_owned(struct dma_buf *dmabuf,
			 enum qcom_secure_buffer_type type)
{
	return false;
}

static inline struct dma_buf *
qcom_secure_buffer_alloc(size_t len, enum qcom_secure_buffer_type type)
{
	return ERR_PTR(-EOPNOTSUPP);
}

static inline const struct sg_table *
qcom_secure_bitstream_sg_table(struct dma_buf *dmabuf)
{
	return NULL;
}

static inline const struct sg_table *
qcom_secure_buffer_sg_table(struct dma_buf *dmabuf)
{
	return NULL;
}
#endif

#endif
