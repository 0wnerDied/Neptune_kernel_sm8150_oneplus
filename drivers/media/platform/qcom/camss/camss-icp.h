/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef CAMSS_ICP_H
#define CAMSS_ICP_H

#include <linux/types.h>

struct camss_icp;
struct device;

#define CAMSS_ICP_IPE_PORTS	14
#define CAMSS_ICP_BPS_PORTS	9
#define CAMSS_ICP_FRAME_PLANES	2
#define CAMSS_ICP_MAX_BATCH	16

enum camss_icp_engine {
	CAMSS_ICP_BPS = 1,
	CAMSS_ICP_IPE_RT,
	CAMSS_ICP_IPE_NON_RT,
};

struct camss_icp_caps {
	u32 firmware;
	u32 api;
	u32 cdm;
	u32 a5;
	u32 ipe[2];
	u32 bps;
	u8 num_ipe;
	u8 num_bps;
};

struct camss_icp_session {
	enum camss_icp_engine engine;
	u32 firmware_handle;
};

struct camss_icp_buffer_layout {
	__le32 stride;
	__le32 height;
};

struct camss_icp_image_desc {
	__le32 format;
	__le32 width;
	__le32 height;
	__le32 bayer_order;
	__le32 packing_alignment;
	__le32 yuv422_order;
	__le32 byte_swap;
	__le32 ubwc_version;
	__le32 ubwc_lossy_mode;
	__le32 ubwc_bw_limit;
	__le32 ubwc_lossy_threshold[2];
	__le32 alpha;
	struct camss_icp_buffer_layout buffers[CAMSS_ICP_FRAME_PLANES];
	struct camss_icp_buffer_layout metadata[CAMSS_ICP_FRAME_PLANES];
};

struct camss_icp_bps_config {
	struct camss_icp_image_desc images[CAMSS_ICP_BPS_PORTS];
	__le32 secure_mode;
	__aligned_le64 user_arg;
};

struct camss_icp_ipe_config {
	struct camss_icp_image_desc images[CAMSS_ICP_IPE_PORTS];
	__le32 margin_width;
	__le32 margin_height;
	__le32 secure_mode;
	__le32 ica_max_upscaling;
	__le32 max_batch_size;
	__le32 mux_mode;
	__le32 topology;
	__le32 reserved;
	__aligned_le64 user_arg;
};

union camss_icp_config {
	struct camss_icp_bps_config bps;
	struct camss_icp_ipe_config ipe;
};

struct camss_icp_config_result {
	u32 scratch_size;
	u32 cdm_size;
};

struct camss_icp_vote {
	u64 budget_ns;
	u64 average_bps;
	u64 peak_bps;
	u32 frame_cycles;
};

struct camss_icp_frame_buffer {
	__le32 planes[CAMSS_ICP_FRAME_PLANES];
	__le32 metadata[CAMSS_ICP_FRAME_PLANES];
};

struct camss_icp_bps_frame {
	struct camss_icp_frame_buffer buffers[CAMSS_ICP_BPS_PORTS];
	__le32 max_cores;
	__le32 target_time;
	__le32 ubwc_stats;
	__le32 ubwc_stats_size;
	__le32 cdm_buffer;
	__le32 cdm_buffer_size;
	__le32 iq_settings;
	__le32 striping;
	__le32 cdm_program;
	__le32 request_id;
	__aligned_le64 user_arg;
};

struct camss_icp_frame_set {
	struct camss_icp_frame_buffer buffers[CAMSS_ICP_IPE_PORTS];
	__le32 cdm_ica1;
	__le32 cdm_ica2;
};

struct camss_icp_ipe_frame {
	__le32 striping;
	__le32 iq_settings;
	__le32 scratch_buffer;
	__le32 scratch_buffer_size;
	__le32 ubwc_stats;
	__le32 ubwc_stats_size;
	__le32 cdm_buffer;
	__le32 cdm_buffer_size;
	__le32 max_cores;
	__le32 target_time;
	__le32 cdm_program_base;
	__le32 cdm_pre_ltm;
	__le32 cdm_post_ltm;
	__le32 cdm_anr[4];
	__le32 cdm_tf[4];
	__le32 request_id;
	__le32 frames;
	struct camss_icp_frame_set frame[CAMSS_ICP_MAX_BATCH];
	__le32 reserved;
	__aligned_le64 user_arg;
};

union camss_icp_frame {
	struct camss_icp_bps_frame bps;
	struct camss_icp_ipe_frame ipe;
};

struct camss_icp *camss_icp_get(struct device *consumer);
struct device *camss_icp_dma_device(struct camss_icp *icp);
struct gen_pool *camss_icp_shared_pool(struct camss_icp *icp);
int camss_icp_query_caps(struct camss_icp *icp, struct camss_icp_caps *caps);
int camss_icp_open(struct camss_icp *icp, struct camss_icp_caps *caps);
void camss_icp_close(struct camss_icp *icp);
int camss_icp_session_create(struct camss_icp *icp, enum camss_icp_engine engine,
			     struct camss_icp_session *session);
int camss_icp_session_configure(struct camss_icp *icp,
				const struct camss_icp_session *session,
			       const union camss_icp_config *config,
			       struct camss_icp_config_result *result);
int camss_icp_session_process(struct camss_icp *icp,
			      const struct camss_icp_session *session,
			      const union camss_icp_frame *frame, u64 request_id,
			      const struct camss_icp_vote *vote);
int camss_icp_session_map(struct camss_icp *icp,
			  const struct camss_icp_session *session,
			 u32 address, u32 length, bool map);
int camss_icp_session_abort(struct camss_icp *icp,
			    const struct camss_icp_session *session);
int camss_icp_session_destroy(struct camss_icp *icp,
			      struct camss_icp_session *session);

#endif
