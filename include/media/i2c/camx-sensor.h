/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MEDIA_I2C_CAMX_SENSOR_H
#define MEDIA_I2C_CAMX_SENSOR_H

#include <crypto/sha2.h>
#include <linux/bits.h>
#include <linux/errno.h>
#include <linux/firmware.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include <media/v4l2-cci.h>

enum camx_sensor_config {
	CAMX_SENSOR_CONFIG_INIT,
	CAMX_SENSOR_CONFIG_MODE,
	CAMX_SENSOR_CONFIG_STREAM_ON,
	CAMX_SENSOR_CONFIG_STREAM_OFF,
};

enum camx_sensor_state {
	CAMX_SENSOR_IDLE,
	CAMX_SENSOR_LEASED,
	CAMX_SENSOR_INITIALIZED,
	CAMX_SENSOR_CONFIGURED,
	CAMX_SENSOR_STREAMING,
};

/* The ordered address, value, delay and width checked against native settings. */
struct camx_sensor_write {
	__be16 addr;
	__be16 value;
	__be16 delay_us;
	u8 value_size;
} __packed;

#define CAMX_SENSOR_FW_BYTE_WRITE_SIZE 3

static inline int camx_sensor_write_byte_settings(struct regmap *regmap, const u8 *data,
						  size_t size)
{
	int ret = 0;

	if (size % CAMX_SENSOR_FW_BYTE_WRITE_SIZE)
		return -EINVAL;

	for (size_t i = 0; i < size && !ret; i += CAMX_SENSOR_FW_BYTE_WRITE_SIZE)
		cci_write(regmap, CCI_REG8(get_unaligned_be16(data + i)), data[i + 2], &ret);

	return ret;
}

static inline int camx_sensor_configure_bytes(struct regmap *regmap, const struct firmware *fw,
					      size_t init_bytes, enum camx_sensor_config config,
					      const u8 digest[SHA256_DIGEST_SIZE],
					      enum camx_sensor_state *state)
{
	u8 expected[SHA256_DIGEST_SIZE];
	struct sha256_ctx hash;
	const u8 *data;
	size_t size;
	bool init;
	int ret;

	init = config == CAMX_SENSOR_CONFIG_INIT;
	if (!init && (config != CAMX_SENSOR_CONFIG_MODE || *state < CAMX_SENSOR_INITIALIZED))
		return -EINVAL;
	if (init_bytes > fw->size || init_bytes % CAMX_SENSOR_FW_BYTE_WRITE_SIZE ||
	    fw->size % CAMX_SENSOR_FW_BYTE_WRITE_SIZE)
		return -EINVAL;

	data = fw->data + (init ? 0 : init_bytes);
	size = init ? init_bytes : fw->size - init_bytes;
	sha256_init(&hash);
	for (size_t i = 0; i < size; i += CAMX_SENSOR_FW_BYTE_WRITE_SIZE) {
		const struct camx_sensor_write write = {
			.addr = cpu_to_be16(get_unaligned_be16(data + i)),
			.value = cpu_to_be16(data[i + 2]),
			.value_size = 1,
		};

		sha256_update(&hash, (const u8 *)&write, sizeof(write));
	}
	sha256_final(&hash, expected);
	if (memcmp(digest, expected, sizeof(expected)))
		return -EOPNOTSUPP;

	*state = init ? CAMX_SENSOR_LEASED : CAMX_SENSOR_INITIALIZED;
	ret = camx_sensor_write_byte_settings(regmap, data, size);
	if (!ret)
		*state = init ? CAMX_SENSOR_INITIALIZED : CAMX_SENSOR_CONFIGURED;

	return ret;
}

static inline bool camx_sensor_stream_matches(enum camx_sensor_config config,
					      const u8 digest[SHA256_DIGEST_SIZE])
{
	const struct camx_sensor_write write = {
		.addr = cpu_to_be16(0x0100),
		.value = cpu_to_be16(config == CAMX_SENSOR_CONFIG_STREAM_ON),
		.value_size = 1,
	};
	u8 expected[SHA256_DIGEST_SIZE];

	sha256((const u8 *)&write, sizeof(write), expected);
	return !memcmp(digest, expected, sizeof(expected));
}

static inline int camx_sensor_write_stream(struct regmap *regmap, u32 reg, bool enable,
					   enum camx_sensor_state *state, u8 commands)
{
	const u8 ready = BIT(CAMX_SENSOR_CONFIG_STREAM_ON) | BIT(CAMX_SENSOR_CONFIG_STREAM_OFF);
	int ret;

	if (enable) {
		if (*state != CAMX_SENSOR_CONFIGURED || commands != ready)
			return -EINVAL;
	} else if (*state != CAMX_SENSOR_STREAMING) {
		return -EINVAL;
	}

	ret = cci_write(regmap, reg, enable, NULL);
	if (!ret)
		*state = enable ? CAMX_SENSOR_STREAMING : CAMX_SENSOR_CONFIGURED;
	else if (enable && cci_write(regmap, reg, 0, NULL))
		*state = CAMX_SENSOR_STREAMING;

	return ret;
}

#endif
