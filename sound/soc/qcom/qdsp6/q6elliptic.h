/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _QCOM_Q6ELLIPTIC_H
#define _QCOM_Q6ELLIPTIC_H

#include <linux/types.h>

struct apr_resp_pkt;
struct device;
struct snd_soc_component;
struct snd_soc_pcm_runtime;

#define Q6ELLIPTIC_EVENT		0x0ff10204
#define Q6ELLIPTIC_MODULE_TX		0x0f010201
#define Q6ELLIPTIC_SET_PARAMS		2
#define Q6ELLIPTIC_MAX_COMMAND		456

#define Q6ELLIPTIC_RX_LINK		"Quaternary MI2S_RX Hostless Playback"

void q6elliptic_attach(struct device *dev);
void q6elliptic_detach(struct device *dev);
void q6elliptic_ssr_down(struct device *dev);
void q6elliptic_ssr_up(struct device *dev);
void q6elliptic_receive(struct device *dev, const struct apr_resp_pkt *pkt);
void q6elliptic_set_instance_id_support(bool supported);
int q6elliptic_add_controls(struct snd_soc_component *component);
bool q6elliptic_rx_only(struct snd_soc_pcm_runtime *be);

int q6afe_elliptic_set_param(struct device *dev, bool instance_id_supported,
			    const void *data, size_t size);
int q6afe_elliptic_set_pseudo_port(struct device *dev, bool playback, bool enable);

#endif
