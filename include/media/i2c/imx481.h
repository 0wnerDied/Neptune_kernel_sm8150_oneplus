/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MEDIA_I2C_IMX481_H
#define MEDIA_I2C_IMX481_H

#include <linux/types.h>

struct v4l2_subdev;

int imx481_camx_acquire(struct v4l2_subdev *sd);
void imx481_camx_release(struct v4l2_subdev *sd);
int imx481_camx_identify(struct v4l2_subdev *sd, u32 reg, u32 expected);

#endif
