/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef QCOM_CAM_REQ_MGR_MEM_H
#define QCOM_CAM_REQ_MGR_MEM_H

#include <linux/dma-direction.h>
#include <linux/types.h>

struct cam_control;
struct cam_crm_buffer;
struct cam_crm_memory;
struct device;
struct dma_buf;
struct gen_pool;
struct iosys_map;
struct sg_table;

struct cam_crm_context {
	struct device *dev;
	struct gen_pool *shared;
	int token;
};

struct cam_crm_dma_view {
	dma_addr_t iova;
	struct dma_buf *dmabuf;
	struct device *dev;
	struct sg_table *sgt;
	enum dma_data_direction direction;
};

struct cam_crm_memory *
cam_crm_mem_open(const struct cam_crm_context *contexts, unsigned int count);
void cam_crm_mem_close(struct cam_crm_memory *mem);
int cam_crm_mem_ioctl(struct cam_crm_memory *mem, const struct cam_control *ctl);
struct cam_crm_buffer *cam_crm_mem_get(struct cam_crm_memory *mem, u32 handle);
void cam_crm_mem_put(struct cam_crm_buffer *buffer);
bool cam_crm_mem_in_range(const struct cam_crm_buffer *buffer, size_t offset, size_t len);
int cam_crm_mem_dma_view(const struct cam_crm_buffer *buffer, int token,
			 enum dma_data_direction direction, size_t offset,
			 size_t len, struct cam_crm_dma_view *view);
int cam_crm_mem_get_view(struct cam_crm_memory *mem, u32 handle, int token,
			 enum dma_data_direction direction, size_t offset, size_t len,
			 struct cam_crm_buffer **owner, struct cam_crm_dma_view *view);
int cam_crm_mem_get_output(struct cam_crm_memory *mem, u32 handle, int token,
			   size_t offset, size_t len, struct cam_crm_buffer **owner,
			   struct cam_crm_dma_view *view);
int cam_crm_mem_read_cdm(const struct cam_crm_buffer *buffer, int token,
			 size_t offset, size_t len, void *dst);
int cam_crm_mem_cpu_begin(const struct cam_crm_buffer *buffer,
			  enum dma_data_direction direction, size_t offset,
			  size_t len, struct iosys_map *view);
int cam_crm_mem_cpu_end(const struct cam_crm_buffer *buffer,
			enum dma_data_direction direction);

#endif
