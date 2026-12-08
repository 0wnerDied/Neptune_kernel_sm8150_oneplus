/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _ION_QSEECOM_H
#define _ION_QSEECOM_H
#include <linux/types.h>

struct device;
struct dma_buf;

struct device *ion_qseecom_pool_init(void);
void ion_qseecom_pool_release(struct device *dev);
struct dma_buf *ion_qseecom_alloc(struct device *dev, size_t len);

#endif
