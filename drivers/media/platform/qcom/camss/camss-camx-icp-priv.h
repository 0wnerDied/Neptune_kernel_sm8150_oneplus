/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef CAMSS_CAMX_ICP_PRIV_H
#define CAMSS_CAMX_ICP_PRIV_H

#include <linux/list.h>
#include <linux/sizes.h>
#include <linux/workqueue.h>

#include "camss-camx-icp-abi.h"
#include "camss-camx-priv.h"
#include "camss-icp.h"

#define ICP_MAX_DIMENSION	8192
#define ICP_MAX_STRIDE		SZ_128K
#define CAMX_ICP_MAX_REQUESTS	32
#define CAMX_ICP_MAX_PATCHES	1024
#define CAMX_ICP_SHADOW_SLOTS	4

struct camx_icp_shadow_slot {
	void *cpu;
	dma_addr_t dma;
	bool in_use;
	bool mapped;
};

enum camx_icp_state {
	CAMX_ICP_ACQUIRED,
	CAMX_ICP_STARTED,
};

struct cam_crm_memory;

struct camx_icp_device {
	struct list_head entry;
	struct file *lease;
	struct camss_icp *hw;
	s32 session_handle;
	s32 device_handle;
	enum camx_icp_state state;
	struct camss_icp_session session;
	struct camss_icp_config_result requirements;
	union camss_icp_config config;
	union camss_icp_config active_config;
	u64 config_generation;
	u64 active_generation;
	struct list_head mappings;

	/* Protect frame queue insertion, removal and the dispatch order. */
	spinlock_t jobs_lock;
	struct list_head jobs;
	struct list_head free_jobs;
	unsigned int free_jobs_count;
	struct camx_icp_shadow_slot shadow_slots[CAMX_ICP_SHADOW_SLOTS];
	struct work_struct work;
	atomic_t pending;
	u64 active_request;
	bool stopping;
};

struct camx_icp_map_entry {
	s32 handle;
	u32 offset;
	u32 size;
	u32 flags;
};

struct camx_icp_map_set {
	u32 version;
	u32 count;
	struct camx_icp_map_entry entries[];
};

struct camx_icp_plane {
	u32 width;
	u32 height;
	u32 stride;
	u32 slice_height;
	u32 meta_stride;
	u32 meta_size;
	u32 meta_offset;
	u32 packer_config;
	u32 mode_config;
	u32 tile_config;
	u32 h_init;
	u32 v_init;
};

struct camx_icp_plane_config {
	u32 handles[3];
	u32 offsets[3];
	struct camx_icp_plane planes[3];
	u32 format;
	u32 color_space;
	u32 color_pattern;
	u32 bpp;
	u32 rotation;
	u32 port;
	s32 fence;
	s32 early_fence;
	struct camx_cmd_buf aux;
	u32 direction;
	u32 batch_size;
	u32 subsample_pattern;
	u32 subsample_period;
	u32 framedrop_pattern;
	u32 framedrop_period;
	u32 flags;
	u32 reserved;
};

struct camx_icp_patch {
	u32 dst_handle;
	u32 dst_offset;
	u32 src_handle;
	u32 src_offset;
};

struct camx_icp_packet {
	struct camx_packet header;
	const struct camx_cmd_buf *firmware;
	const struct camx_cmd_buf *generic;
	const struct camx_icp_plane_config *io;
	const struct camx_icp_patch *patches;
};

int camx_icp_read_config(struct cam_crm_memory *mem, enum camss_icp_engine engine,
			u32 handle, size_t offset, size_t len, union camss_icp_config *config);
int camx_icp_configure(struct camx_icp_device *dev, struct cam_crm_memory *mem,
		       const struct cam_config_dev_cmd *config);
void camx_icp_release_mappings(struct camx_icp_device *dev);
void camx_icp_jobs_init(struct camx_icp_device *dev);
void camx_icp_jobs_stop(struct camx_icp_device *dev);
void camx_icp_jobs_release(struct camx_icp_device *dev);
int camx_icp_job_cancel(struct camx_icp_device *dev, u64 request_id);
int camx_icp_queue_frame(struct camx_icp_device *dev, struct cam_crm_memory *mem,
			 const struct camx_icp_packet *packet);

#endif
