/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MEDIA_I2C_IMX471_H
#define MEDIA_I2C_IMX471_H

#include <media/i2c/camx-sensor.h>

struct v4l2_subdev;

int imx471_camx_acquire(struct v4l2_subdev *sd);
void imx471_camx_release(struct v4l2_subdev *sd);
int imx471_camx_identify(struct v4l2_subdev *sd, u32 reg, u32 expected);
bool imx471_camx_mode_ready(struct v4l2_subdev *sd);
int imx471_camx_configure(struct v4l2_subdev *sd, enum camx_sensor_config config,
			  const u8 digest[SHA256_DIGEST_SIZE]);
int imx471_camx_set_stream(struct v4l2_subdev *sd, bool enable);
int imx471_camx_apply(struct v4l2_subdev *sd, const struct camx_sensor_update *update);

#endif
