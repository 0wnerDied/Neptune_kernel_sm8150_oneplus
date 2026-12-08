/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MEDIA_I2C_IMX586_H
#define MEDIA_I2C_IMX586_H

#include <linux/types.h>

struct v4l2_subdev;

int imx586_camx_acquire(struct v4l2_subdev *sd);
void imx586_camx_release(struct v4l2_subdev *sd);
int imx586_camx_identify(struct v4l2_subdev *sd, u32 reg, u32 expected);
int imx586_camx_read_otp(struct v4l2_subdev *sd, unsigned int offset,
			 void *data, size_t len);

#endif
