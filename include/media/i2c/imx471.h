/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MEDIA_I2C_IMX471_H
#define MEDIA_I2C_IMX471_H

#include <media/i2c/camx-sensor.h>

struct v4l2_subdev;

#define IMX471_GUACAMOLEB_EEPROM_ADDR	0x51
#define IMX520_GUACAMOLEB_EEPROM_ADDR	0x54
#define IMX520_MAX_WRITES		87

bool imx471_camx_is_imx520(struct v4l2_subdev *sd);
int imx471_camx_read_otp(struct v4l2_subdev *sd, void *data, size_t len);
int imx520_camx_configure(struct v4l2_subdev *sd, enum camx_sensor_config config,
			  const struct camx_sensor_sequence *seq);

int imx471_camx_acquire(struct v4l2_subdev *sd);
void imx471_camx_release(struct v4l2_subdev *sd);
int imx471_camx_identify(struct v4l2_subdev *sd, u32 reg, u32 expected);
bool imx471_camx_mode_ready(struct v4l2_subdev *sd);
int imx471_camx_configure(struct v4l2_subdev *sd, enum camx_sensor_config config,
			  const u8 digest[SHA256_DIGEST_SIZE]);
int imx471_camx_set_stream(struct v4l2_subdev *sd, bool enable);
int imx471_camx_apply(struct v4l2_subdev *sd, const struct camx_sensor_update *update);

#endif
