/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MEDIA_I2C_S5K3M5_H
#define MEDIA_I2C_S5K3M5_H

#include <media/i2c/camx-sensor.h>

struct v4l2_subdev;

int s5k3m5_camx_acquire(struct v4l2_subdev *sd);
void s5k3m5_camx_release(struct v4l2_subdev *sd);
int s5k3m5_camx_identify(struct v4l2_subdev *sd, u32 reg, u32 expected);
bool s5k3m5_camx_mode_ready(struct v4l2_subdev *sd);
struct camx_sensor_pdaf s5k3m5_camx_pdaf(struct v4l2_subdev *sd);
int s5k3m5_camx_configure(struct v4l2_subdev *sd, enum camx_sensor_config config,
			  const u8 digest[SHA256_DIGEST_SIZE]);
int s5k3m5_camx_set_stream(struct v4l2_subdev *sd, bool enable);
int s5k3m5_camx_apply(struct v4l2_subdev *sd, const struct camx_sensor_update *update);

#endif
