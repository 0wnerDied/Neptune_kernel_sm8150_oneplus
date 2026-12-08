/* SPDX-License-Identifier: GPL-2.0 */
/*
 * camss-vfe.h
 *
 * Qualcomm MSM Camera Subsystem - VFE (Video Front End) Module
 *
 * Copyright (c) 2013-2015, The Linux Foundation. All rights reserved.
 * Copyright (C) 2015-2018 Linaro Ltd.
 */
#ifndef QC_MSM_CAMSS_VFE_H
#define QC_MSM_CAMSS_VFE_H

#include <linux/clk.h>
#include <linux/spinlock_types.h>
#include <media/media-entity.h>
#include <media/v4l2-device.h>
#include <media/v4l2-subdev.h>

#include "camss-video.h"
#include "camss-vfe-gen1.h"

#define MSM_VFE_PAD_SINK 0
#define MSM_VFE_PAD_SRC 1
#define MSM_VFE_PADS_NUM 2

#define MSM_VFE_IMAGE_MASTERS_NUM 7
#define MSM_VFE_COMPOSITE_IRQ_NUM 4
#define VFE_175_FULL_LUMA_WM 3
#define VFE_175_FULL_CHROMA_WM 4
#define VFE_175_CAMIF_RAW_WM 9
#define VFE_175_DISPLAY_LUMA_WM 20
#define VFE_175_DISPLAY_CHROMA_WM 21
#define VFE_175_BUS_WM_COUNT 24
#define VFE_175_COMP_COUNT 6
#define VFE_175_STATS_WM_BASE 11
#define VFE_175_STATS_COUNT 9
#define VFE_175_FD_LUMA_WM 7
#define VFE_175_FD_CHROMA_WM 8
#define VFE_175_AUX_COUNT (4 + VFE_175_STATS_COUNT)
#define VFE_175_CAMIF_MAX_PLANES (2 + VFE_175_AUX_COUNT)

/* VFE halt timeout */
#define VFE_HALT_TIMEOUT_MS 100
/* Frame drop value. VAL + UPDATES - 1 should not exceed 31 */
#define VFE_FRAME_DROP_VAL 30

#define vfe_line_array(ptr_line)	\
	((const struct vfe_line (*)[]) &(ptr_line)[-(ptr_line)->id])

#define to_vfe(ptr_line)	\
	container_of(vfe_line_array(ptr_line), struct vfe_device, line)

enum vfe_output_state {
	VFE_OUTPUT_OFF,
	VFE_OUTPUT_RESERVED,
	VFE_OUTPUT_SINGLE,
	VFE_OUTPUT_CONTINUOUS,
	VFE_OUTPUT_IDLE,
	VFE_OUTPUT_STOPPING,
	VFE_OUTPUT_ON,
};

enum vfe_line_id {
	VFE_LINE_NONE = -1,
	VFE_LINE_RDI0 = 0,
	VFE_LINE_RDI1 = 1,
	VFE_LINE_RDI2 = 2,
	VFE_LINE_PIX = 3,
	VFE_LINE_NUM_MAX = 4
};

enum vfe_175_camif_output {
	VFE_175_CAMIF_RAW,
	VFE_175_CAMIF_FULL,
	VFE_175_CAMIF_DISPLAY,
};

struct vfe_175_plane_layout {
	u32 stride;
	u32 size;
};

enum vfe_175_aux_type {
	VFE_175_AUX_DOWNSCALE,
	VFE_175_AUX_STATS16,
	VFE_175_AUX_STATS64,
	VFE_175_AUX_FD_YUV,
	VFE_175_AUX_FD_VU,
};

struct vfe_175_aux_output {
	struct vfe_175_plane_layout plane;
	u16 width;
	u16 height;
	u8 wm;
	enum vfe_175_aux_type type;
};

enum vfe_175_ubwc_format {
	VFE_175_UBWC_DISABLED,
	VFE_175_UBWC_NV12,
	VFE_175_UBWC_NV12_4R,
	VFE_175_UBWC_TP10,
};

struct vfe_175_ubwc_plane {
	u32 metadata_stride;
	u32 metadata_size;
	u32 mode;
	u32 loss_config;
	u32 tile;
};

struct vfe_175_ubwc_config {
	enum vfe_175_ubwc_format format;
	struct vfe_175_ubwc_plane plane[2];
};

struct vfe_175_stripe {
	u32 width;
	/* Linear byte offset or UBWC horizontal start pixel. */
	u32 offset;
	u32 tile;
};

struct vfe_output {
	u8 wm_num;
	u8 wm_idx[VFE_175_CAMIF_MAX_PLANES];

	struct camss_buffer *buf[2];
	struct camss_buffer *last_buffer;
	struct list_head pending_bufs;

	unsigned int drop_update_idx;

	union {
		struct {
			int active_buf;
			int wait_sof;
		} gen1;
		struct {
			int active_num;
		} gen2;
	};
	enum vfe_output_state state;
	unsigned int sequence;
	u8 comp_pending;
	u32 wm_pending;

	int wait_reg_update;
	struct completion sof;
	struct completion reg_update;
};

struct camss_camx_ife;

struct vfe_line {
	enum vfe_line_id id;
	struct v4l2_subdev subdev;
	struct media_pad pads[MSM_VFE_PADS_NUM];
	struct v4l2_mbus_framefmt fmt[MSM_VFE_PADS_NUM];
	struct v4l2_rect compose;
	struct v4l2_rect crop;
	struct camss_video video_out;
	struct camss_camx_ife *camx_ife;
	u32 camx_rdi_payload;
	bool camx_rdi_unpack;
	enum vfe_175_camif_output camif_output;
	struct vfe_175_plane_layout camif_planes[2];
	struct vfe_175_ubwc_config camif_ubwc;
	struct vfe_175_stripe camx_stripes[VFE_175_CAMIF_MAX_PLANES];
	unsigned long camx_sync_mask;
	u8 camx_comp_group[VFE_175_CAMIF_MAX_PLANES];
	u32 rdi_frame_inc;
	u32 rdi_batch_addresses;
	struct vfe_175_aux_output aux[VFE_175_AUX_COUNT];
	u8 num_aux;
	struct vfe_output output;
	const struct camss_format_info *formats;
	unsigned int nformats;
};

struct vfe_device;

struct vfe_hw_ops {
	void (*enable_irq)(struct vfe_device *vfe);
	void (*global_reset)(struct vfe_device *vfe);
	u32 (*hw_version)(struct vfe_device *vfe);
	irqreturn_t (*isr)(int irq, void *dev);
	void (*isr_read)(struct vfe_device *vfe, u32 *value0, u32 *value1);
	void (*pm_domain_off)(struct vfe_device *vfe);
	int (*pm_domain_on)(struct vfe_device *vfe);
	void (*reg_update)(struct vfe_device *vfe, enum vfe_line_id line_id);
	void (*reg_update_clear)(struct vfe_device *vfe,
				 enum vfe_line_id line_id);
	void (*subdev_init)(struct device *dev, struct vfe_device *vfe);
	int (*vfe_disable)(struct vfe_line *line);
	int (*vfe_enable)(struct vfe_line *line);
	int (*vfe_halt)(struct vfe_device *vfe);
	void (*violation_read)(struct vfe_device *vfe);
	void (*vfe_wm_start)(struct vfe_device *vfe, u8 wm,
			     struct vfe_line *line);
	void (*vfe_wm_stop)(struct vfe_device *vfe, u8 wm);
	void (*vfe_select_wms)(struct vfe_device *vfe, struct vfe_line *line,
			      unsigned long mask, const struct camss_buffer *buf);
	void (*vfe_buf_done)(struct vfe_device *vfe, int port_id);
	void (*vfe_wm_update)(struct vfe_device *vfe, u8 wm, u32 addr,
			      struct vfe_line *line);
};

struct vfe_isr_ops {
	void (*reset_ack)(struct vfe_device *vfe);
	void (*halt_ack)(struct vfe_device *vfe);
	void (*reg_update)(struct vfe_device *vfe, enum vfe_line_id line_id);
	void (*sof)(struct vfe_device *vfe, enum vfe_line_id line_id);
	void (*comp_done)(struct vfe_device *vfe, u8 comp);
	void (*wm_done)(struct vfe_device *vfe, u8 wm);
};

struct vfe_subdev_resources {
	bool is_lite;
	u8 line_num;
	u8 camif_wm;
	bool has_pd;
	char *pd_name;
	bool has_vbif;
	char *vbif_name;
	const struct vfe_hw_ops *hw_ops;
	const struct camss_formats *formats_rdi;
	const struct camss_formats *formats_pix;
};

struct vfe_device {
	struct camss *camss;
	u8 id;
	void __iomem *base;
	void __iomem *vbif_base;
	u32 irq;
	char irq_name[30];
	struct camss_clock *clock;
	int nclocks;
	struct completion reset_complete;
	struct completion halt_complete;
	struct mutex power_lock;
	int power_count;
	struct mutex stream_lock;
	int stream_count;
	spinlock_t output_lock;
	struct camss_camx_ife *camx_rdi;
	struct {
		u32 top[2];
		u32 bus[3];
		u8 sofs;
	} camx_irq;
	enum vfe_line_id wm_output_map[VFE_175_BUS_WM_COUNT];
	struct vfe_line line[VFE_LINE_NUM_MAX];
	u32 reg_update;
	u8 was_streaming;
	const struct vfe_subdev_resources *res;
	const struct vfe_hw_ops_gen1 *ops_gen1;
	struct vfe_isr_ops isr_ops;
	struct camss_video_ops video_ops;
	struct device *genpd;
	struct device_link *genpd_link;
};

static inline bool vfe_line_is_camif_raw(struct vfe_line *line)
{
	return line->id == VFE_LINE_PIX && to_vfe(line)->res->camif_wm;
}

static inline bool vfe_175_camif_has_chroma(const struct vfe_line *line)
{
	return line->camif_output != VFE_175_CAMIF_RAW;
}

struct camss_subdev_resources;

int camss_vfe_set_format(struct v4l2_subdev *sd, struct v4l2_subdev_state *sd_state,
			 struct v4l2_subdev_format *fmt);
int msm_vfe_subdev_init(struct camss *camss, struct vfe_device *vfe,
			const struct camss_subdev_resources *res, u8 id);

void msm_vfe_genpd_cleanup(struct vfe_device *vfe);

int msm_vfe_register_entities(struct vfe_device *vfe,
			      struct v4l2_device *v4l2_dev);

void msm_vfe_unregister_entities(struct vfe_device *vfe);

/*
 * vfe_buf_add_pending - Add output buffer to list of pending
 * @output: VFE output
 * @buffer: Video buffer
 */
void vfe_buf_add_pending(struct vfe_output *output, struct camss_buffer *buffer);

struct camss_buffer *vfe_buf_get_pending(struct vfe_output *output);

int vfe_flush_buffers(struct camss_video *vid, enum vb2_buffer_state state);

/*
 * vfe_isr_comp_done - Process composite image done interrupt
 * @vfe: VFE Device
 * @comp: Composite image id
 */
void vfe_isr_comp_done(struct vfe_device *vfe, u8 comp);

void vfe_isr_reset_ack(struct vfe_device *vfe);
int vfe_put_output(struct vfe_line *line);
int vfe_release_wm(struct vfe_device *vfe, u8 wm);
int vfe_reserve_wm(struct vfe_device *vfe, enum vfe_line_id line_id);

/*
 * vfe_reset - Trigger reset on VFE module and wait to complete
 * @vfe: VFE device
 *
 * Return 0 on success or a negative error code otherwise
 */
int vfe_reset(struct vfe_device *vfe);

/*
 * vfe_disable - Disable streaming on VFE line
 * @line: VFE line
 *
 * Return 0 on success or a negative error code otherwise
 */
int vfe_disable(struct vfe_line *line);
void vfe_disable_output_v2(struct vfe_line *line);

/*
 * vfe_pm_domain_off - Disable power domains specific to this VFE.
 * @vfe: VFE Device
 */
void vfe_pm_domain_off(struct vfe_device *vfe);

/*
 * vfe_pm_domain_on - Enable power domains specific to this VFE.
 * @vfe: VFE Device
 */
int vfe_pm_domain_on(struct vfe_device *vfe);

extern const struct camss_formats vfe_formats_rdi_8x16;
extern const struct camss_formats vfe_formats_pix_8x16;
extern const struct camss_formats vfe_formats_rdi_8x96;
extern const struct camss_formats vfe_formats_pix_8x96;
extern const struct camss_formats vfe_formats_rdi_845;
extern const struct camss_formats vfe_formats_pix_845;
extern const struct camss_formats vfe_formats_camif_8150;

extern const struct vfe_hw_ops vfe_ops_4_1;
extern const struct vfe_hw_ops vfe_ops_4_7;
extern const struct vfe_hw_ops vfe_ops_4_8;
extern const struct vfe_hw_ops vfe_ops_170;
extern const struct vfe_hw_ops vfe_ops_340;
extern const struct vfe_hw_ops vfe_ops_480;
extern const struct vfe_hw_ops vfe_ops_680;
extern const struct vfe_hw_ops vfe_ops_gen3;

int vfe_get(struct vfe_device *vfe);
void vfe_put(struct vfe_device *vfe);

/*
 * vfe_is_lite - Return if VFE is VFE lite.
 * @vfe: VFE Device
 *
 * Some VFE lites have a different register layout.
 *
 * Return whether VFE is VFE lite
 */
bool vfe_is_lite(struct vfe_device *vfe);

/*
 * vfe_hw_version - Process write master done interrupt
 * @vfe: VFE Device
 *
 * Return vfe hw version
 */
u32 vfe_hw_version(struct vfe_device *vfe);
/*
 * vfe_enable - Enable streaming on VFE line
 * @line: VFE line
 *
 * Return 0 on success or a negative error code otherwise
 */
int vfe_enable_v2(struct vfe_line *line);

/*
 * vfe_buf_done - Process write master done interrupt
 * @vfe: VFE Device
 * @wm: Write master id
 */
void vfe_buf_done(struct vfe_device *vfe, int wm);
void vfe_buf_comp_done(struct vfe_device *vfe, int wm, u8 groups, u32 clients);

/*
 * vfe_get_output_v2 - Get vfe output line
 * line: VFE line
 *
 * Return 0 on success or a negative error code otherwise
 */
int vfe_get_output_v2(struct vfe_line *line);

/*
 * vfe_enable_output_v2 - Enable vfe output line
 * line: VFE line
 *
 * Return 0 on success or a negative error code otherwise
 */
int vfe_enable_output_v2(struct vfe_line *line, bool defer_update);

/*
 * vfe_queue_buffer_v2 - Add empty buffer
 * @vid: Video device structure
 * @buf: Buffer to be enqueued
 *
 * Add an empty buffer - depending on the current number of buffers it will be
 * put in pending buffer queue or directly given to the hardware to be filled.
 *
 * Return 0 on success or a negative error code otherwise
 */
int vfe_queue_buffer_v2(struct camss_video *vid,
			struct camss_buffer *buf);
void vfe_queue_camx_frame(struct vfe_device *vfe,
			 struct camss_buffer * const buffers[VFE_LINE_NUM_MAX], unsigned long paths,
			 unsigned long update);

#endif /* QC_MSM_CAMSS_VFE_H */
