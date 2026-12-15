/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MEDIA_I2C_LC898124EP3_H
#define MEDIA_I2C_LC898124EP3_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define LC898124EP3_REGISTERED	_IO('C', 2)
#define LC898124EP3_UNREGISTERED	_IO('C', 3)

struct v4l2_subdev;

enum lc898124ep3_register {
	LC898124EP3_INIT	= 0xf000,
	LC898124EP3_CENTER	= 0xf010,
	LC898124EP3_ENABLE	= 0xf012,
	LC898124EP3_MODE		= 0xf013,
	LC898124EP3_STATUS	= 0xf100,
	LC898124EP3_SHIFT_X	= 0x01c4,
	LC898124EP3_SHIFT_Y	= 0x0218,
};

#define LC898124EP3_CENTER_ON		3
#define LC898124EP3_CENTER_DELAY_MS	5
#define LC898124EP3_COMPATIBLE		"oneplus,guacamole-lc898124ep3"
#define LC898124EP3_STANDALONE_COMPATIBLE	"oneplus,guacamoleb-lc898124ep3"
#define LC898124EP3_TELEPHOTO_COMPATIBLE	"oneplus,guacamole-lc898124ep3-telephoto"

const char *lc898124ep3_module_name(struct v4l2_subdev *sd, bool ofilm);
int lc898124ep3_resume(struct v4l2_subdev *sd, bool ofilm);
int lc898124ep3_suspend(struct v4l2_subdev *sd);
int lc898124ep3_set_mode(struct v4l2_subdev *sd,
			 enum lc898124ep3_register reg, u32 value);
int lc898124ep3_set_shift(struct v4l2_subdev *sd, s32 x, s32 y);

#endif
