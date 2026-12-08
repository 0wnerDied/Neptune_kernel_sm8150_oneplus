/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef __Q6DSP_DMA_H__
#define __Q6DSP_DMA_H__

#include <linux/types.h>

struct device;

struct device *q6dsp_dma_get_device(struct device *consumer);
int q6dsp_dma_encode_address(dma_addr_t iova, size_t size, phys_addr_t *addr);

#endif /* __Q6DSP_DMA_H__ */
