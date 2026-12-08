/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MEDIA_I2C_S5K3M5_H
#define MEDIA_I2C_S5K3M5_H

#include <crypto/sha2.h>
#include <linux/types.h>

struct v4l2_subdev;

/* One register write and its settling delay in the Guacamole firmware. */
struct s5k3m5_init_write {
	__be16 addr;
	__be16 value;
	__be16 delay_us;
	u8 value_size;
} __packed;

enum s5k3m5_camx_config {
	S5K3M5_CAMX_CONFIG_INIT,
	S5K3M5_CAMX_CONFIG_MODE,
	S5K3M5_CAMX_CONFIG_STREAM_ON,
	S5K3M5_CAMX_CONFIG_STREAM_OFF,
};

int s5k3m5_camx_acquire(struct v4l2_subdev *sd);
void s5k3m5_camx_release(struct v4l2_subdev *sd);
int s5k3m5_camx_identify(struct v4l2_subdev *sd, u32 reg, u32 expected);
int s5k3m5_camx_configure(struct v4l2_subdev *sd, enum s5k3m5_camx_config config,
			  const u8 digest[SHA256_DIGEST_SIZE]);
int s5k3m5_camx_set_stream(struct v4l2_subdev *sd, bool enable);

#endif
