/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef QC_MSM_CAMSS_CAMX_H
#define QC_MSM_CAMSS_CAMX_H

#include <media/v4l2-subdev.h>
#include <uapi/linux/qcom-cam-req-mgr.h>

#define CAMX_SUBDEV_MAX_EVENTS	100

struct camss;
struct camss_camx;
struct vfe_device;
struct vfe_line;

#define CAM_CRM_DMA_TOKEN	1
#define CAM_CRM_ICP_DMA_TOKEN	2
#define CAM_CRM_JPEG_DMA_TOKEN	3
#define CAM_CRM_FD_DMA_TOKEN	4
#define CAM_CRM_LRME_DMA_TOKEN	5

struct camss_camx_cpas {
	struct v4l2_subdev subdev;
	struct cam_cpas_query_cap caps;
};

#ifdef CONFIG_COMPAT
long camss_camx_subdev_compat_ioctl(struct v4l2_subdev *sd, unsigned int cmd,
				    unsigned long arg);
#endif

int camss_camx_cpas_register(struct device *dev, struct v4l2_device *v4l2,
			     struct camss_camx_cpas *cpas);
int camss_camx_ife_register(struct camss *camss, struct camss_camx *camx);

#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX)
void camss_camx_ife_capture_sof(struct vfe_line *line);
u32 camss_camx_ife_rdi_irq(struct vfe_device *vfe, u32 sof, u32 updated, u32 done);
#else
static inline void camss_camx_ife_capture_sof(struct vfe_line *line) { }
static inline u32 camss_camx_ife_rdi_irq(struct vfe_device *vfe, u32 sof,
					 u32 updated, u32 done)
{
	return done;
}
#endif

#endif
