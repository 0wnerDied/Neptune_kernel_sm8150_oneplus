/* SPDX-License-Identifier: GPL-2.0 */

#ifndef __Q6CORE_H__
#define __Q6CORE_H__

#include <linux/types.h>

struct dma_buf;
struct device;

enum q6core_topology_op {
	Q6CORE_TOPOLOGY_ALLOC,
	Q6CORE_TOPOLOGY_SET,
	Q6CORE_TOPOLOGY_DEALLOC,
};

struct q6core_svc_api_info {
	uint32_t service_id;
	uint32_t api_version;
	uint32_t api_branch_version;
};

bool q6core_is_adsp_ready(void);
int q6core_get_svc_api_info(int svc_id, struct q6core_svc_api_info *ainfo);
int q6core_ensure_legacy_topology(void);
int q6core_load_topology_modules(u32 topology);
int q6core_legacy_topology(struct device *dev, enum q6core_topology_op op,
			   const void *record, size_t size, struct dma_buf *buffer);

#endif /* __Q6CORE_H__ */
