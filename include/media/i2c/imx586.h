/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MEDIA_I2C_IMX586_H
#define MEDIA_I2C_IMX586_H

#include <media/i2c/camx-sensor.h>

struct v4l2_subdev;

#define IMX586_GUACAMOLEB_COMPATIBLE	"oneplus,guacamoleb-imx586"
#define IMX586_PRO_EEPROM_ADDR		0x51
#define IMX586_GUACAMOLEB_EEPROM_ADDR	0x54
#define IMX586_OTP_LENS_ID		0x0008
#define IMX586_OTP_SEMCO_SECOND_LENS	0x00e2

int imx586_camx_acquire(struct v4l2_subdev *sd);
void imx586_camx_release(struct v4l2_subdev *sd);
int imx586_camx_identify(struct v4l2_subdev *sd, u32 reg, u32 expected);
bool imx586_camx_mode_ready(struct v4l2_subdev *sd);
struct camx_sensor_pdaf imx586_camx_pdaf(struct v4l2_subdev *sd);
int imx586_camx_configure(struct v4l2_subdev *sd, enum camx_sensor_config config,
			  const u8 digest[SHA256_DIGEST_SIZE]);
int imx586_camx_set_stream(struct v4l2_subdev *sd, bool enable);
int imx586_camx_apply(struct v4l2_subdev *sd, const struct camx_sensor_update *update);
int imx586_camx_read_otp(struct v4l2_subdev *sd, unsigned int offset,
			 void *data, size_t len);
int imx586_camx_read_telephoto_otp(struct v4l2_subdev *sd, void *data, size_t len);

#endif
