/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef QC_MSM_CAMSS_CAMX_H
#define QC_MSM_CAMSS_CAMX_H

#include <media/v4l2-subdev.h>
#include <uapi/linux/qcom-cam-req-mgr.h>

struct camss;
struct camss_video;
struct camss_camx;

#define CAM_CRM_DMA_TOKEN	1

struct camss_camx_cpas {
	struct v4l2_subdev subdev;
	struct cam_cpas_query_cap caps;
};

struct camss_camx_ife {
	struct cam_isp_query_cap_cmd caps;
	struct video_device *node;
	struct camss *camss;
	struct camss_video *video;
	struct v4l2_subdev *sensor;
	struct media_link *added_links[2];
	struct file *lease;
	s32 session;
	s32 device;
};

#ifdef CONFIG_COMPAT
long camss_camx_subdev_compat_ioctl(struct v4l2_subdev *sd, unsigned int cmd,
				    unsigned long arg);
#endif

int camss_camx_cpas_register(struct device *dev, struct v4l2_device *v4l2,
			     struct camss_camx_cpas *cpas);
int camss_camx_ife_register(struct camss *camss, struct camss_camx *camx);

#endif
