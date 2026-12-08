/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef CAMSS_CAMX_FD_H
#define CAMSS_CAMX_FD_H

#include "../cam-req-mgr-mem.h"
#include "camss-fd.h"

struct cam_config_dev_cmd;
struct dma_fence;

enum camx_fd_port {
	CAMX_FD_INPUT,
	CAMX_FD_RESULTS,
	CAMX_FD_RAW,
	CAMX_FD_WORK,
	CAMX_FD_PORTS,
};

struct camx_fd_vote {
	u64 clock;
	u64 bandwidth;
	u64 reserved[4];
};

struct camx_fd_buffer {
	struct cam_crm_buffer *mem;
	struct cam_crm_dma_view dma;
	struct dma_fence *fence;
	u32 offset;
	size_t length;
};

struct camx_fd_request {
	struct camss_fd_frame frame;
	struct camx_fd_buffer buffers[CAMX_FD_PORTS];
	u64 id;
	bool raw;
};

int camx_fd_parse_request(struct cam_crm_memory *mem,
			   const struct cam_config_dev_cmd *cmd,
			   const struct camx_fd_vote *vote,
			   struct camx_fd_request *req);

#endif
