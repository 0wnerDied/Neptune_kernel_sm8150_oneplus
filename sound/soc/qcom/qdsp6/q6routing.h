/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _Q6_PCM_ROUTING_H
#define _Q6_PCM_ROUTING_H

#include <linux/types.h>

#define Q6ROUTING_LEGACY_BACKENDS 16
#define Q6ROUTING_COMPONENT_NAME "q6routing-component"
#define Q6ROUTING_BT_ABR_LINK "SLIMBUS_7 Hostless"
#define Q6ROUTING_SLIM0_HL_LINK "SLIMBUS_0 Hostless"

struct q6routing_app_config {
	u32 app_type;
	u32 acdb_id;
	u32 sample_rate;
	u32 legacy_be;
};

struct mutex;
struct snd_soc_pcm_runtime;

int q6routing_legacy_backend_index(int legacy_be, int stream_type);
int q6routing_legacy_port_index(int port_id);
int q6routing_stream_open(struct snd_soc_pcm_runtime *fe, int fedai_id, int perf_mode,
			  int stream_id, int stream_type,
			  const struct q6routing_app_config *app_configs,
			  struct mutex *app_lock);
void q6routing_stream_close(int fedai_id, int stream_id, int stream_type);

#endif /*_Q6_PCM_ROUTING_H */
