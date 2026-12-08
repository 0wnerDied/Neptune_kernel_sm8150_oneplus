/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef QCOM_CAMSS_CAMX_PRIV_H
#define QCOM_CAMSS_CAMX_PRIV_H

#include <linux/xarray.h>
#include <media/i2c/camx-sensor.h>
#include <media/media-device.h>
#include <media/v4l2-async.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fh.h>

#include "camss-camx.h"
#include "camss.h"

struct cam_config_dev_cmd;
struct cam_crm_memory;
struct camss_camx_flash;
struct clk;
struct camx_ife_frame;
struct camss_camx_ois;
struct camss_camx_sensor;
struct csiphy_device;
struct pid;

#define CAMX_CMD_BUF_I2C	7

enum camx_sensor_slot {
	CAMX_MAIN_SLOT,
	CAMX_TELEPHOTO_SLOT,
	CAMX_FRONT_SLOT,
	CAMX_ULTRAWIDE_SLOT,
	CAMX_SENSOR_SLOTS,
};

enum camss_camx_handle_type {
	CAMX_DEVICE_HANDLE = 1,
	CAMX_SESSION_HANDLE = 2,
};

struct camss_camx_file {
	struct v4l2_fh fh;
	struct cam_crm_memory *mem;
	struct xarray handles;
	struct pid *tgid;
	u64 generation;
	u32 next_slot;
};

enum camx_ife_state {
	CAMX_IFE_RESERVED,
	CAMX_IFE_CONFIGURED,
	CAMX_IFE_STREAMING,
};

struct camx_ife_votes {
	u64 vfe_hz;
	u64 csid_hz;
	u64 camnoc_bps;
	u64 memory_bps;
	u32 fps;
};

struct camss_camx_ife {
	struct cam_isp_query_cap_cmd caps;
	struct video_device *node;
	struct camss *camss;
	struct camss_video *video;
	struct v4l2_subdev *sensor;
	struct media_link *added_links[2];
	struct v4l2_mbus_framefmt old_phy_fmt[MSM_CSIPHY_PADS_NUM];
	struct v4l2_mbus_framefmt old_csid_fmt[MSM_CSID_PADS_NUM];
	struct v4l2_mbus_framefmt old_vfe_fmt[MSM_VFE_PADS_NUM];
	struct v4l2_format old_video_fmt;
	struct file *lease;
	struct camx_ife_frame *frame;
	struct camx_ife_votes votes;
	struct clk *vfe_vote;
	struct clk *csid_vote;
	enum camx_ife_state state;
	bool flush_halt;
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

struct camss_camx {
	struct media_device media;
	struct v4l2_device v4l2;
	struct video_device *video;
	struct camss_camx_cpas cpas;
	struct camss_camx_ife ife;
	/* Serialize ownership of file handles and detachment of hardware. */
	struct mutex lock;
	struct camss_camx_file *owner;
	struct camss_camx_sensor *sensors[CAMX_SENSOR_SLOTS];
	struct camss_camx_flash *flash;
#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX_OIS)
	struct camss_camx_ois *ois;
	struct v4l2_async_notifier ois_notifier;
#endif
	u64 generation;
	bool online;
	unsigned int num_csiphys;
	struct camss_camx_csiphy csiphys[] __counted_by(num_csiphys);
};

s32 camss_camx_handle_alloc(struct camss_camx_file *ctx,
			    enum camss_camx_handle_type type);
bool camss_camx_handle_is_live(struct camss_camx_file *ctx, s32 handle,
			       enum camss_camx_handle_type type);
void camss_camx_handle_drop(struct camss_camx_file *ctx, s32 handle);
int camss_camx_register_devnode(struct camss_camx *camx, struct video_device *video,
				u32 function);
int camss_camx_csiphy_register(struct camss *camss, struct camss_camx *camx);
void camss_camx_csiphy_unregister(struct camss_camx *camx);
void camss_camx_csiphy_release_route(struct camss_camx *camx);
void camss_camx_csiphy_release_all(struct camss_camx *camx);
bool camss_camx_csiphy_session_busy(struct camss_camx *camx, s32 session);
struct camss_video *camss_camx_ife_phy_ready(struct camss_camx *camx, s32 session,
					    const struct csiphy_device *phy);
void camss_camx_ife_release_route(struct camss_camx *camx);
void camss_camx_ife_release(struct camss_camx *camx);

#if IS_BUILTIN(CONFIG_LEDS_QCOM_FLASH)
int camss_camx_flash_register(struct camss *camss, struct camss_camx *camx);
void camss_camx_flash_unregister(struct camss_camx *camx);
void camss_camx_flash_release(struct camss_camx *camx);
bool camss_camx_flash_session_busy(struct camss_camx *camx, s32 handle);
#else
static inline int camss_camx_flash_register(struct camss *camss, struct camss_camx *camx)
{
	return 0;
}

static inline void camss_camx_flash_unregister(struct camss_camx *camx) { }
static inline void camss_camx_flash_release(struct camss_camx *camx) { }
static inline bool camss_camx_flash_session_busy(struct camss_camx *camx, s32 handle)
{
	return false;
}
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

int camss_camx_read(struct cam_crm_memory *mem, u32 handle, size_t offset,
		    size_t span, size_t bytes, void *dest);

struct camx_ife_output {
	u32 handle;
	u32 offset;
	u32 length;
	s32 fence;
};

struct camx_ife_init {
	struct camx_ife_votes votes;
	struct camx_ife_output output;
	bool flush_halt;
};

int camss_camx_parse_ife_init(struct cam_crm_memory *mem,
			      const struct cam_config_dev_cmd *cmd,
			      const struct v4l2_pix_format_mplane *pix,
			      struct camx_ife_init *init);

#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX_OIS)
void camss_camx_ois_register(struct camss *camss);
void camss_camx_ois_unregister(struct camss_camx *camx);
void camss_camx_ois_release(struct camss_camx *camx);
bool camss_camx_ois_session_busy(struct camss_camx *camx, s32 session);
u32 camss_camx_ois_slot(struct camss_camx *camx);
#else
static inline void camss_camx_ois_register(struct camss *camss) { }
static inline void camss_camx_ois_unregister(struct camss_camx *camx) { }
static inline void camss_camx_ois_release(struct camss_camx *camx) { }
static inline bool camss_camx_ois_session_busy(struct camss_camx *camx, s32 session)
{
	return false;
}

static inline u32 camss_camx_ois_slot(struct camss_camx *camx)
{
	return U32_MAX;
}
#endif

#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX_SENSORS)
void camss_camx_sensors_release(struct camss_camx *camx);
bool camss_camx_sensor_session_busy(struct camss_camx *camx, s32 session_handle);
struct v4l2_subdev *camss_camx_sensor_for_session(struct camss_camx *camx,
						  s32 session_handle, u8 phy);
#else
static inline void camss_camx_sensors_release(struct camss_camx *camx) { }
static inline bool camss_camx_sensor_session_busy(struct camss_camx *camx, s32 handle)
{
	return false;
}

static inline struct v4l2_subdev *camss_camx_sensor_for_session(struct camss_camx *camx,
								s32 handle, u8 phy)
{
	return NULL;
}
#endif

struct camx_probe_info {
	u32 chip_reg;
	u32 chip_id;
	u32 vendor_reg;
	u32 vendor_id;
	u16 vendor_addr;
};

int camss_camx_parse_probe(struct cam_crm_memory *mem, u32 handle,
			   u16 addr, enum camx_sensor_slot slot, u8 data_type,
			   struct camx_probe_info *out);

struct camx_sensor_settings {
	enum camx_sensor_config operation;
	u8 digest[SHA256_DIGEST_SIZE];
};

int camss_camx_parse_sensor_config(struct cam_crm_memory *mem,
				   const struct cam_config_dev_cmd *config, u16 addr,
				   struct camx_sensor_settings *out);

#endif
