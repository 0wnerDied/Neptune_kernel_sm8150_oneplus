/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MEDIA_I2C_GUACAMOLE_VCM_H__
#define __MEDIA_I2C_GUACAMOLE_VCM_H__

#include <linux/ioctl.h>
#include <linux/types.h>

#define GUACAMOLE_VCM_REGISTERED	_IO('C', 0)
#define GUACAMOLE_VCM_UNREGISTERED	_IO('C', 1)

#define GUACAMOLE_VCM_MAX_POSITION	1023
#define GUACAMOLE_AK7374_CONTROL	0x02
#define GUACAMOLE_AK7374_ACTIVE		0x00

struct v4l2_subdev;

enum guacamole_vcm_slot {
	GUACAMOLE_VCM_NONE,
	GUACAMOLE_VCM_MAIN = 7,
	GUACAMOLE_VCM_TELEPHOTO,
	GUACAMOLE_VCM_ULTRAWIDE,
};

struct guacamole_vcm_profile {
	u8 address;
	u8 position_reg;
	u8 position_shift;
	u8 ready_reg;
	u8 ready_timeout_ms;
};

enum guacamole_vcm_slot guacamole_vcm_slot(struct v4l2_subdev *sd);
const struct guacamole_vcm_profile *guacamole_vcm_profile(struct v4l2_subdev *sd,
							 bool ofilm);
int guacamole_vcm_enable(struct v4l2_subdev *sd, const struct guacamole_vcm_profile *profile);
int guacamole_vcm_disable(struct v4l2_subdev *sd);

#endif
