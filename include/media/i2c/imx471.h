/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MEDIA_I2C_IMX471_H
#define MEDIA_I2C_IMX471_H

#include <linux/types.h>

struct v4l2_subdev;

int imx471_camx_acquire(struct v4l2_subdev *sd);
void imx471_camx_release(struct v4l2_subdev *sd);
int imx471_camx_identify(struct v4l2_subdev *sd, u32 reg, u32 expected);

#endif
