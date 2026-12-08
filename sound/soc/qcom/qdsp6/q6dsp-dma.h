/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef __Q6DSP_DMA_H__
#define __Q6DSP_DMA_H__

#include <linux/types.h>

struct device;
struct dma_buf;
struct apr_device;
struct apr_pkt;
struct snd_dma_buffer;
struct q6dsp_dma_lease;

struct device *q6dsp_dma_get_device(struct device *consumer);
int q6dsp_dma_encode_address(dma_addr_t iova, size_t size, phys_addr_t *addr);

struct q6dsp_dma_lease *q6dsp_dma_begin_lease(struct device *dev);
void q6dsp_dma_release_lease(struct q6dsp_dma_lease *lease,
			     struct snd_dma_buffer *buffer);

struct q6dsp_dma_lease *q6dsp_dma_import_buffer(struct device *dev,
					     struct dma_buf *dmabuf,
					     phys_addr_t *addr);
int q6dsp_dma_send_packet(struct q6dsp_dma_lease *lease, struct apr_device *adev,
			 struct apr_pkt *pkt);
int q6dsp_dma_send_shared_packet(struct q6dsp_dma_lease *ring,
				 struct q6dsp_dma_lease *position,
				 struct apr_device *adev, struct apr_pkt *pkt);
void q6dsp_dma_release_buffer(struct q6dsp_dma_lease *lease, bool retire);

#endif /* __Q6DSP_DMA_H__ */
