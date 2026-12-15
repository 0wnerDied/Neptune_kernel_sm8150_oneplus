/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef QCOM_CAMSS_CAMX_PRIV_H
#define QCOM_CAMSS_CAMX_PRIV_H

#include <linux/atomic.h>
#include <linux/kfifo.h>
#include <linux/list.h>
#include <linux/workqueue.h>
#include <linux/xarray.h>
#include <media/i2c/camx-sensor.h>
#include <media/media-device.h>
#include <media/v4l2-async.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fh.h>
#include <uapi/linux/qcom-cam-isp.h>

#include "camss-camx.h"
#include "camss.h"

struct cam_config_dev_cmd;
struct cam_crm_memory;
struct camss_camx_actuator;
struct camss_camx_eeprom;
struct camss_camx_flash;
struct clk;
struct camx_ife_frame;
struct camx_ife_iq;
struct camx_ife_stripes;
struct camss_camx_ois;
struct camss_camx_sensor;
struct camss_jpeg;
struct csiphy_device;
struct pid;

#define CAMX_CMD_BUF_I2C	7
#define CAMX_IFE_MAX_AUX_PORTS	(3 + VFE_175_STATS_COUNT)
#define CAMX_IFE_CAMIF_OUTPUTS	(1 + CAMX_IFE_MAX_AUX_PORTS)
#define CAMX_IFE_RDI_OUTPUT(n)	(CAMX_IFE_CAMIF_OUTPUTS + (n))
#define CAMX_IFE_MAX_OUTPUTS	CAMX_IFE_RDI_OUTPUT(VFE_LINE_PIX)
#define CAMX_IFE_MAX_PATCHES	96
#define CAMX_IO_MAX_PLANES	3
#define CAMX_IO_OUTPUT		2

enum camx_sensor_slot {
	CAMX_MAIN_SLOT,
	CAMX_TELEPHOTO_SLOT,
	CAMX_DEPTH_SLOT = CAMX_TELEPHOTO_SLOT,
	CAMX_FRONT_SLOT,
	CAMX_ULTRAWIDE_SLOT,
	CAMX_SENSOR_SLOTS,
};

enum camss_camx_handle_type {
	CAMX_DEVICE_HANDLE = 1,
	CAMX_SESSION_HANDLE = 2,
	CAMX_LINK_HANDLE,
};

struct camss_camx_file {
	struct v4l2_fh fh;
	struct camss_camx *camx;
	struct cam_crm_memory *mem;
	struct xarray handles;
	struct pid *tgid;
	u64 generation;
	u32 next_slot;
};

struct camss_camx_timing_ops {
	int (*apply)(struct camss_camx *camx, s32 device, u64 request_id);
	void (*cancel)(struct camss_camx *camx, s32 device, u64 request_id);
};

enum camss_camx_frame_timing {
	CAMX_FRAME_TIMING_NORMAL,
	CAMX_FRAME_TIMING_FLASH_FIRE,
	CAMX_FRAME_TIMING_FLASH_OFF,
	CAMX_FRAME_TIMING_SENSOR_NOP,
};

enum camx_ife_state {
	CAMX_IFE_RESERVED,
	CAMX_IFE_CONFIGURED,
	CAMX_IFE_STREAMING,
};

struct camx_ife_votes {
	u64 vfe_hz;
	u64 peer_vfe_hz;
	u64 csid_hz;
	u64 camnoc_bps;
	u64 memory_bps;
	u64 peer_camnoc_bps;
	u64 peer_memory_bps;
	u32 fps;
};

enum camx_ife_sof_event {
	CAMX_SOF_FRAME,
	CAMX_SOF_TICK,
	CAMX_SOF_TIMESTAMP,
};

struct camx_ife_sof {
	u64 request_id;
	u64 qtimer_ns;
	u64 boot_ns;
	u32 sequence;
	enum camx_ife_sof_event event;
};

struct camx_ife_hfr_config {
	u32 batch_outputs;
	u8 period;
};

#define CAMX_FULL_IFES	2

struct camx_ife_bw {
	u64 camnoc;
	u64 memory;
};

struct camx_ife_traffic {
	struct camx_ife_bw port[CAMX_FULL_IFES];
};

struct camx_ife_bus {
	struct icc_path *mnoc;
	struct icc_path *camnoc;
	u32 avg_floor;
};

struct camx_ife_rdi {
	struct cam_isp_out_port_info out;
	struct csid_rdi_filter filter;
};

struct camx_ife_line_format {
	struct v4l2_mbus_framefmt pad[MSM_VFE_PADS_NUM];
	struct v4l2_format video;
};

struct camx_ife_split_input {
	u16 left_end;
	u16 right_start;
	u16 right_end;
};

struct camss_camx_ife {
	struct camss_camx *camx;
	struct camss *camss;
	struct camss_video *video;
	struct camss_camx_ife *peer;
	bool split_reserved;
	struct camx_ife_split_input split;
	struct csiphy_device *phy;
	struct v4l2_subdev *sensor;
	struct cam_isp_out_port_info out;
	struct cam_isp_out_port_info aux[CAMX_IFE_MAX_AUX_PORTS];
	struct camx_ife_rdi rdi[VFE_LINE_PIX];
	unsigned long paths;
	u8 num_aux;
	u8 downscale_mask;
	u16 stats_mask;
	bool face_detection;
	struct vfe_175_ubwc_config ubwc;
	struct camx_ife_hfr_config hfr;
	struct media_link *added_links[1 + VFE_LINE_NUM_MAX];
	struct v4l2_mbus_framefmt old_phy_fmt[MSM_CSIPHY_PADS_NUM];
	struct v4l2_mbus_framefmt old_csid_fmt[MSM_CSID_PADS_NUM];
	struct camx_ife_line_format old_line_fmt[VFE_LINE_NUM_MAX];
	struct file *lease;
	struct camx_ife_frame *init_frame;
	struct camx_ife_iq *init_iq;
	struct camx_ife_iq *peer_init_iq;
	struct camx_ife_iq *iq_pool[2];
	unsigned long iq_pool_in_use;
	struct workqueue_struct *complete_wq;
	struct work_struct rearm;
	struct work_struct report_sof;
	DECLARE_KFIFO(sof, struct camx_ife_sof, 32);
	atomic_t queued_frames;
	struct camx_ife_frame *rdi_frame;
	bool rdi_recovering;
	u32 sof_sequence;
	u32 hfr_boundary;
	u64 peer_sof_request;
	struct camx_ife_votes votes;
	struct camx_ife_traffic history[3];
	struct clk *vfe_vote;
	struct clk *csid_vote;
	enum camx_ife_state state;
	bool flush_halt;
	bool is_lite;
	u8 hw_index;
	s32 session;
	s32 device;
};

struct camss_camx_csiphy {
	struct camss_camx *camx;
	struct csiphy_device *phy;
	struct video_device *node;
	struct file *lease;
	struct camss_video *video;
	s32 session;
	s32 device;
	int settle_count;
};

struct camss_camx_icp {
	struct camss_icp *hw;
	struct video_device *node;
	struct list_head devices;
};

struct camss_camx_jpeg {
	struct camss_jpeg *hw;
	struct video_device *node;
	struct list_head devices;
};

struct camss_camx_fd {
	struct camss_fd *hw;
	struct video_device *node;
	struct list_head devices;
};

struct camss_camx_lrme {
	struct camss_lrme *hw;
	struct video_device *node;
	struct list_head devices;
};

struct camss_camx {
	struct media_device media;
	struct v4l2_device v4l2;
	struct video_device *video;
	struct video_device *ife_node;
	struct camss_camx_cpas cpas;
	struct cam_isp_query_cap_cmd ife_caps;
	struct camx_ife_bus hf[CAMX_FULL_IFES];
	struct camx_ife_traffic applied_bw;
	struct clk *camnoc_vote;
	struct camss_camx_ife ifes[CAM_ISP_HW_MAX];
	unsigned int num_ifes;
	unsigned int num_full_ifes;
	struct camss_camx_icp icp;
	struct camss_camx_jpeg jpeg;
	struct camss_camx_fd fd;
	struct camss_camx_lrme lrme;
	/* Serialize ownership of file handles and detachment of hardware. */
	struct mutex lock;
	struct camss_camx_file *owner;
	struct camss_camx_sensor *sensors[CAMX_SENSOR_SLOTS];
	struct camss_camx_eeprom *eeproms[CAMX_SENSOR_SLOTS];
#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX_ACTUATOR)
	struct camss_camx_actuator *actuators[CAMX_SENSOR_SLOTS];
#endif
	struct camss_camx_flash *flash;
#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX_OIS)
	struct camss_camx_ois *ois[CAMX_SENSOR_SLOTS];
#endif
	u64 generation;
	bool online;
	unsigned int num_csiphys;
	struct camss_camx_csiphy csiphys[] __counted_by(num_csiphys);
};

s32 camss_camx_handle_alloc(struct camss_camx_file *ctx,
			    enum camss_camx_handle_type type, s32 session);
bool camss_camx_handle_is_live(struct camss_camx_file *ctx, s32 handle,
			       enum camss_camx_handle_type type);
void camss_camx_handle_drop(struct camss_camx_file *ctx, s32 handle);
void camss_camx_handle_timing(struct camss_camx_file *ctx, s32 handle, u8 delay,
			      const struct camss_camx_timing_ops *ops);
int camss_camx_stage_device_request(struct camss_camx *camx, s32 device, u64 request_id,
				    enum camss_camx_frame_timing timing);
int camss_camx_stage_ife_init(struct camss_camx_ife *ife, u64 request_id);
int camss_camx_stage_ife_request(struct camss_camx *camx, s32 device,
				 u64 request_id, struct camx_ife_frame *frame);
void camss_camx_arm_pending(struct camss_camx_ife *ife);
void camss_camx_cancel_pending(struct camss_camx *camx, s32 device);
void camss_camx_request_sof(struct camss_camx_ife *ife, const struct camx_ife_sof *sof);
struct camss_camx_ife *camss_camx_ife_find(struct camss_camx *camx, s32 device);
bool camss_camx_ife_can_arm_request(const struct camss_camx_ife *ife);
int camss_camx_ife_check_frame(const struct camss_camx_ife *ife,
			       const struct camx_ife_frame *frame);
void camss_camx_ife_arm_request(struct camss_camx_ife *ife,
				struct camx_ife_frame *frame, s32 link, bool bubble);
void camss_camx_ife_cancel_rdi(struct camss_camx_ife *ife, s32 link);
void camss_camx_rdi_rebase(struct camss_camx_ife *ife);
void camss_camx_notify_ife_error(struct camss_camx_ife *ife, s32 link, u64 request_id);
void camss_camx_ife_discard_request(struct camx_ife_frame *frame);
__poll_t camss_camx_poll(struct file *file, struct poll_table_struct *wait);
long camss_camx_event_ioctl(struct file *file, unsigned int cmd, unsigned long arg);
int camss_camx_register_devnode(struct camss_camx *camx, struct video_device *video,
				u32 function);
int camss_camx_csiphy_register(struct camss *camss, struct camss_camx *camx);
void camss_camx_csiphy_unregister(struct camss_camx *camx);
void camss_camx_csiphy_release_route(struct camss_camx *camx, struct camss_video *video);
void camss_camx_csiphy_release_all(struct camss_camx *camx);
struct camss_video *camss_camx_ife_phy_ready(struct camss_camx *camx, s32 session,
					    const struct csiphy_device *phy);
void camss_camx_ife_disconnect_sensor(struct camss_camx *camx, struct v4l2_subdev *sd);
void camss_camx_ife_release(struct camss_camx *camx);
void camss_camx_ife_flush_work(struct camss_camx *camx);
int camss_camx_icp_register(struct camss *camss, struct camss_camx *camx);
void camss_camx_icp_unregister(struct camss_camx *camx);
void camss_camx_icp_release(struct camss_camx *camx);
struct device *camss_camx_icp_dma_dev(struct camss_camx *camx);
int camss_camx_jpeg_register(struct camss *camss, struct camss_camx *camx);
void camss_camx_jpeg_unregister(struct camss_camx *camx);
void camss_camx_jpeg_release(struct camss_camx *camx);
struct device *camss_camx_jpeg_dma_dev(struct camss_camx *camx);
int camss_camx_fd_register(struct camss *camss, struct camss_camx *camx);
void camss_camx_fd_unregister(struct camss_camx *camx);
void camss_camx_fd_release(struct camss_camx *camx);
struct device *camss_camx_fd_dma_dev(struct camss_camx *camx);
int camss_camx_lrme_register(struct camss *camss, struct camss_camx *camx);
void camss_camx_lrme_unregister(struct camss_camx *camx);
void camss_camx_lrme_release(struct camss_camx *camx);
struct device *camss_camx_lrme_dma_dev(struct camss_camx *camx);

#if IS_BUILTIN(CONFIG_LEDS_QCOM_FLASH)
int camss_camx_flash_register(struct camss *camss, struct camss_camx *camx);
void camss_camx_flash_unregister(struct camss_camx *camx);
void camss_camx_flash_release(struct camss_camx *camx);
#else
static inline int camss_camx_flash_register(struct camss *camss, struct camss_camx *camx)
{
	return 0;
}

static inline void camss_camx_flash_unregister(struct camss_camx *camx) { }
static inline void camss_camx_flash_release(struct camss_camx *camx) { }
#endif

struct camx_packet {
	u32 op_code;
	u32 size;
	u64 request_id;
	u32 flags;
	u32 padding;
	u32 cmd_buf_offset;
	u32 num_cmd_buf;
	u32 io_configs_offset;
	u32 num_io_configs;
	u32 patch_offset;
	u32 num_patches;
	u32 kmd_cmd_buf_index;
	u32 kmd_cmd_buf_offset;
};

struct camx_cmd_buf {
	u32 handle;
	u32 offset;
	u32 size;
	u32 length;
	u32 type;
	u32 metadata;
};

struct camx_packet_patch {
	u32 dst_handle;
	u32 dst_offset;
	u32 src_handle;
	u32 src_offset;
};

struct camx_io_plane {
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

struct camx_io_config {
	u32 handles[CAMX_IO_MAX_PLANES];
	u32 offsets[CAMX_IO_MAX_PLANES];
	struct camx_io_plane planes[CAMX_IO_MAX_PLANES];
	u32 format;
	u32 color_space;
	u32 color_pattern;
	u32 bpp;
	u32 rotation;
	u32 resource_type;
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
	u32 padding;
};

bool camss_camx_normalize_power(void *power, size_t len);
int camss_camx_read(struct cam_crm_memory *mem, u32 handle, size_t offset,
		    size_t span, size_t bytes, void *dest);
int camss_camx_read_packet_section(struct cam_crm_memory *mem,
				   const struct cam_config_dev_cmd *cmd,
				   const struct camx_packet *pkt, u32 section,
				   size_t bytes, void *dest);

struct camx_ife_buffer_plane {
	u32 handle;
	u32 offset;
	u32 stride;
	u32 length;
};

struct camx_ife_stats_port {
	u32 bytes;
	u16 enable;
	u8 format;
};

const struct camx_ife_stats_port *camss_camx_ife_stats_port(u32 resource);

struct camx_ife_output {
	struct camx_ife_buffer_plane planes[2];
	unsigned int num_planes;
	s32 fence;
	u8 frames;
};

enum camx_ife_packet_type {
	CAMX_IFE_INIT,
	CAMX_IFE_UPDATE,
};

struct camx_ife_config {
	struct camx_ife_votes votes;
	struct camx_ife_hfr_config hfr;
	struct camx_ife_output outputs[CAMX_IFE_MAX_OUTPUTS];
	unsigned int num_outputs;
	u16 stats_mask;
	struct vfe_175_ubwc_config ubwc;
	struct camx_ife_iq *iq;
	struct camx_ife_iq *peer_iq;
	struct camx_ife_stripes *stripes;
	u64 request_id;
	enum camx_ife_packet_type type;
	bool flush_halt;
};

struct camx_ife_stripes {
	struct vfe_175_stripe path[CAMX_FULL_IFES][VFE_175_CAMIF_MAX_PLANES];
	u16 stats_mask[CAMX_FULL_IFES];
};

int camss_camx_parse_ife_stripes(struct cam_crm_memory *mem, const struct camx_cmd_buf *desc,
				const struct camss_camx_ife *ife, struct camx_ife_config *config);

static inline enum vfe_175_ubwc_format camss_camx_ubwc_format(u32 format)
{
	switch (format) {
	case CAM_FORMAT_UBWC_NV12:
		return VFE_175_UBWC_NV12;
	case CAM_FORMAT_UBWC_NV12_4R:
		return VFE_175_UBWC_NV12_4R;
	case CAM_FORMAT_UBWC_TP10:
		return VFE_175_UBWC_TP10;
	default:
		return VFE_175_UBWC_DISABLED;
	}
}

static inline int camss_camx_ife_rdi(u32 resource)
{
	if (resource < CAM_ISP_IFE_OUT_RES_RDI_0 || resource > CAM_ISP_IFE_OUT_RES_RDI_2)
		return -1;
	return resource - CAM_ISP_IFE_OUT_RES_RDI_0;
}

int camss_camx_parse_ife_packet(struct cam_crm_memory *mem,
				const struct cam_config_dev_cmd *cmd,
				struct camss_camx_ife *ife,
				struct camx_ife_config *config);
int camss_camx_parse_ife_iq(struct cam_crm_memory *mem, const struct camx_cmd_buf *common,
			   const struct camx_cmd_buf *left, const struct camx_cmd_buf *right,
			   struct camss_camx_ife *ife,
			   const struct camx_packet_patch *patches, unsigned int num_patches,
			   struct camx_ife_config *config);
void camss_camx_free_ife_iq(struct camx_ife_iq *iq);
void camss_camx_release_ife_iq_pool(struct camss_camx_ife *ife);
void camss_camx_apply_ife_iq(struct vfe_line *line, const struct camx_ife_iq *iq);

#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX_OIS)
int camss_camx_ois_register(struct camss_camx *camx, struct v4l2_subdev *sd);
void camss_camx_ois_unregister(struct camss_camx *camx, struct v4l2_subdev *sd);
void camss_camx_ois_release(struct camss_camx *camx);
void camss_camx_ois_release_slot(struct camss_camx *camx, enum camx_sensor_slot slot);
u32 camss_camx_ois_slot(struct camss_camx *camx, enum camx_sensor_slot slot);
#else
static inline int camss_camx_ois_register(struct camss_camx *camx,
					  struct v4l2_subdev *sd)
{
	return 0;
}

static inline void camss_camx_ois_unregister(struct camss_camx *camx,
					     struct v4l2_subdev *sd) { }
static inline void camss_camx_ois_release(struct camss_camx *camx) { }
static inline void camss_camx_ois_release_slot(struct camss_camx *camx,
					       enum camx_sensor_slot slot) { }
static inline u32 camss_camx_ois_slot(struct camss_camx *camx, enum camx_sensor_slot slot)
{
	return U32_MAX;
}
#endif

#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX_ACTUATOR)
int camss_camx_actuator_register(struct camss_camx *camx, struct v4l2_subdev *sd);
void camss_camx_actuator_unregister(struct camss_camx *camx, struct v4l2_subdev *sd);
u32 camss_camx_actuator_slot(struct camss_camx *camx, enum camx_sensor_slot slot);
void camss_camx_actuator_release_slot(struct camss_camx *camx, enum camx_sensor_slot slot);
void camss_camx_actuators_release(struct camss_camx *camx);
#else
static inline int camss_camx_actuator_register(struct camss_camx *camx,
					       struct v4l2_subdev *sd)
{
	return 0;
}

static inline void camss_camx_actuator_unregister(struct camss_camx *camx,
						  struct v4l2_subdev *sd) { }
static inline void camss_camx_actuators_release(struct camss_camx *camx) { }

static inline u32 camss_camx_actuator_slot(struct camss_camx *camx, enum camx_sensor_slot slot)
{
	return U32_MAX;
}

static inline void camss_camx_actuator_release_slot(struct camss_camx *camx,
						    enum camx_sensor_slot slot) { }
#endif

#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX_SENSORS)
int camss_camx_eeprom_register(struct camss_camx *camx, struct v4l2_subdev *sd,
			      enum camx_sensor_slot slot, u8 addr);
void camss_camx_eeprom_unregister(struct camss_camx *camx, enum camx_sensor_slot slot);
void camss_camx_eeproms_release(struct camss_camx *camx);
u32 camss_camx_eeprom_slot(struct camss_camx *camx, enum camx_sensor_slot slot);
int camss_camx_eeprom_read_nvmem(struct device *dev, unsigned int offset,
				void *data, size_t length, unsigned int settle_us);
void camss_camx_sensors_release(struct camss_camx *camx);
struct v4l2_subdev *camss_camx_sensor_for_route(struct camss_camx *camx, s32 session, u8 phy);
bool camss_camx_sensor_mode_ready(struct camss_camx *camx, s32 session, u8 phy);
struct camx_sensor_pdaf camss_camx_sensor_pdaf(struct camss_camx *camx, s32 session, u8 phy);
int camss_camx_sensor_is_ofilm(struct camss_camx *camx, enum camx_sensor_slot slot, bool *ofilm);
#else
static inline void camss_camx_eeproms_release(struct camss_camx *camx) { }
static inline void camss_camx_sensors_release(struct camss_camx *camx) { }

static inline struct v4l2_subdev *camss_camx_sensor_for_route(struct camss_camx *camx,
							      s32 session, u8 phy)
{
	return NULL;
}

static inline bool camss_camx_sensor_mode_ready(struct camss_camx *camx, s32 session, u8 phy)
{
	return false;
}

static inline struct camx_sensor_pdaf camss_camx_sensor_pdaf(struct camss_camx *camx,
							     s32 session, u8 phy)
{
	return (struct camx_sensor_pdaf) {};
}
#endif

/* The two-lane modules retain the unused upper nibbles of the board map. */
static inline bool camx_lane_assignment_matches(const struct csiphy_lanes_cfg *lanes, u32 value)
{
	u32 expected = 0;

	for (unsigned int i = 0; i < lanes->num_data; i++)
		expected |= (u32)lanes->data[i].pos << (4 * i);

	return value == expected || (lanes->bus_type == V4L2_MBUS_CSI2_DPHY &&
				     lanes->num_data == 2 && expected == 0x10 && value == 0x3210);
}

struct camx_probe_info {
	u32 chip_reg;
	u32 chip_id;
	u32 vendor_reg;
	u32 vendor_id;
	u16 vendor_addr;
	u8 pipeline_delay;
};

int camss_camx_parse_probe(struct cam_crm_memory *mem, u32 handle,
			   u16 addr, enum camx_sensor_slot slot, bool byte_addr, u8 data_type,
			   struct camx_probe_info *out);

struct camx_sensor_settings {
	struct camx_sensor_sequence *sequence;
	bool byte_addr;
	u64 request_id;
	enum camx_sensor_config operation;
	union {
		u8 digest[SHA256_DIGEST_SIZE];
		struct camx_sensor_update update;
	};
};

int camss_camx_parse_sensor_config(struct cam_crm_memory *mem,
				   const struct cam_config_dev_cmd *config, u16 addr,
				   struct camx_sensor_settings *out);

#endif
