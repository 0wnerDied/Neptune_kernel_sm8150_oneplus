/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef QC_MSM_CAMSS_CAMX_H
#define QC_MSM_CAMSS_CAMX_H

#include <media/v4l2-subdev.h>
#include <uapi/linux/qcom-cam-req-mgr.h>

struct camss_camx_cpas {
	struct v4l2_subdev subdev;
	struct cam_cpas_query_cap caps;
};

int camss_camx_cpas_register(struct device *dev, struct v4l2_device *v4l2,
			     struct camss_camx_cpas *cpas);

#endif
