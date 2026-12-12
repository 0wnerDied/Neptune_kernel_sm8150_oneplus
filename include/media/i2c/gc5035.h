/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MEDIA_I2C_GC5035_H
#define MEDIA_I2C_GC5035_H

#include <media/i2c/camx-sensor.h>

#define GC5035_MAX_WRITES	172

int gc5035_camx_acquire(struct v4l2_subdev *sd);
void gc5035_camx_release(struct v4l2_subdev *sd);
int gc5035_camx_identify(struct v4l2_subdev *sd, u32 reg, u32 expected);
int gc5035_camx_configure(struct v4l2_subdev *sd, enum camx_sensor_config config,
			  const struct camx_sensor_sequence *seq);
bool gc5035_camx_mode_ready(struct v4l2_subdev *sd);
int gc5035_camx_apply(struct v4l2_subdev *sd, const struct camx_sensor_update *update);
int gc5035_camx_set_stream(struct v4l2_subdev *sd, bool enable);

#endif
