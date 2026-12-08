/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __Q6AFE_PROXY_H__
#define __Q6AFE_PROXY_H__

#include <linux/types.h>

struct device;
struct q6afe_port;
struct q6dsp_dma_lease;
struct snd_soc_pcm_runtime;
struct snd_pcm_hw_params;

struct q6afe_proxy_buffer {
	struct q6dsp_dma_lease *lease;
	phys_addr_t address;
	size_t bytes;
	u32 handle;
};

struct q6afe_proxy_events {
	void (*notify)(struct q6afe_proxy_events *events, u32 token, int status);
};

int q6afe_proxy_map(struct q6afe_port *port, struct q6afe_proxy_buffer *buffer,
		    dma_addr_t iova, size_t bytes);
int q6afe_proxy_unmap(struct q6afe_port *port, struct q6afe_proxy_buffer *buffer);
int q6afe_proxy_subscribe(struct q6afe_port *port, struct q6afe_proxy_events *events);
int q6afe_proxy_unsubscribe(struct q6afe_port *port);
int q6afe_proxy_start(struct q6afe_port *port, unsigned int rate,
		      unsigned int channels, unsigned int period_bytes);
u32 q6afe_proxy_next_token(void);
int q6afe_proxy_transfer(struct q6afe_port *port, const struct q6afe_proxy_buffer *buffer,
			 size_t offset, size_t bytes, u32 token);
int q6afe_proxy_be_fixup(struct snd_soc_pcm_runtime *rtd, struct snd_pcm_hw_params *params);

#endif
