/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MEDIA_I2C_ONEPLUS_VCM_H__
#define __MEDIA_I2C_ONEPLUS_VCM_H__

#include <linux/ioctl.h>
#include <linux/types.h>

#define ONEPLUS_VCM_REGISTERED	_IO('C', 0)
#define ONEPLUS_VCM_UNREGISTERED	_IO('C', 1)

#define ONEPLUS_VCM_MAX_POSITION	1023
#define ONEPLUS_AK7374_CONTROL	0x02
#define ONEPLUS_AK7374_ACTIVE		0x00

struct v4l2_subdev;

enum oneplus_vcm_slot {
	ONEPLUS_VCM_NONE,
	ONEPLUS_VCM_MAIN = 7,
	ONEPLUS_VCM_TELEPHOTO,
	ONEPLUS_VCM_ULTRAWIDE,
};

struct oneplus_vcm_profile {
	u8 address;
	u8 position_reg;
	u8 position_shift;
	u8 ready_reg;
	u8 ready_timeout_ms;
};

enum oneplus_vcm_slot oneplus_vcm_slot(struct v4l2_subdev *sd);
const struct oneplus_vcm_profile *oneplus_vcm_profile(struct v4l2_subdev *sd,
							 bool ofilm);
int oneplus_vcm_enable(struct v4l2_subdev *sd, const struct oneplus_vcm_profile *profile);
int oneplus_vcm_disable(struct v4l2_subdev *sd);

#endif
