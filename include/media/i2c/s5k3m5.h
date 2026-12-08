/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MEDIA_I2C_S5K3M5_H
#define MEDIA_I2C_S5K3M5_H

#include <linux/types.h>

struct v4l2_subdev;

int s5k3m5_camx_acquire(struct v4l2_subdev *sd);
void s5k3m5_camx_release(struct v4l2_subdev *sd);
int s5k3m5_camx_identify(struct v4l2_subdev *sd, u32 reg, u32 expected);

#endif
