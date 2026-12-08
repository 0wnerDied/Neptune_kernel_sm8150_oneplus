/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef QCOM_CAMSS_CAMX_JPEG_H
#define QCOM_CAMSS_CAMX_JPEG_H

#include <linux/list.h>

#include "../cam-req-mgr-mem.h"
#include "camss-jpeg.h"

struct cam_config_dev_cmd;
struct dma_fence;

struct camx_jpeg_plane {
	struct cam_crm_buffer *buffer;
	struct cam_crm_dma_view dma;
	u32 offset;
	u32 length;
};

struct camx_jpeg_job {
	struct list_head entry;
	struct camss_jpeg_frame frame;
	struct camx_jpeg_plane input[CAMSS_JPEG_MAX_PLANES];
	struct camx_jpeg_plane output[CAMSS_JPEG_MAX_PLANES];
	struct cam_crm_buffer *params;
	struct dma_fence *input_fence;
	struct dma_fence *output_fence;
	size_t result_offset;
	u64 request_id;
	bool cancelled;
};

int camx_jpeg_parse(struct cam_crm_memory *mem, const struct cam_config_dev_cmd *cmd,
		    enum camss_jpeg_engine kind, struct camx_jpeg_job *job);

#endif
