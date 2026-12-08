/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef QCOM_CAMSS_CAMX_PRIV_H
#define QCOM_CAMSS_CAMX_PRIV_H

#include <linux/xarray.h>
#include <media/media-device.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fh.h>

#include "camss-camx.h"

struct cam_crm_memory;
struct camss_camx_sensor;
struct pid;

#define CAMX_TELEPHOTO_EEPROM_ADDR	0x51
#define CAMX_TELEPHOTO_VENDOR_REG	0x1000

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

struct camss_camx {
	struct media_device media;
	struct v4l2_device v4l2;
	struct video_device *video;
	struct camss_camx_cpas cpas;
	struct camss_camx_ife ife;
	/* Serialize ownership of file handles and detachment of hardware. */
	struct mutex lock;
	struct camss_camx_file *owner;
	struct camss_camx_sensor *sensor;
	u64 generation;
	bool online;
};

s32 camss_camx_handle_alloc(struct camss_camx_file *ctx,
			    enum camss_camx_handle_type type);
bool camss_camx_handle_is_live(struct camss_camx_file *ctx, s32 handle,
			       enum camss_camx_handle_type type);
void camss_camx_handle_drop(struct camss_camx_file *ctx, s32 handle);

#if IS_BUILTIN(CONFIG_VIDEO_S5K3M5)
void camss_camx_sensor_release(struct camss_camx *camx);
bool camss_camx_sensor_session_busy(struct camss_camx *camx, s32 session_handle);
#else
static inline void camss_camx_sensor_release(struct camss_camx *camx) { }
static inline bool camss_camx_sensor_session_busy(struct camss_camx *camx, s32 handle)
{
	return false;
}
#endif

struct camx_probe_info {
	u32 chip_reg;
	u32 chip_id;
	u32 vendor_id;
};

int camss_camx_parse_probe(struct cam_crm_memory *mem, u32 handle,
			   unsigned int addr, u16 slot, struct camx_probe_info *out);

#endif
