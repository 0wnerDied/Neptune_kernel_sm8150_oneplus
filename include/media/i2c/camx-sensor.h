/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MEDIA_I2C_CAMX_SENSOR_H
#define MEDIA_I2C_CAMX_SENSOR_H

#include <crypto/sha2.h>
#include <linux/bits.h>
#include <linux/errno.h>
#include <linux/firmware.h>
#include <linux/math.h>
#include <linux/math64.h>
#include <linux/regmap.h>
#include <linux/string.h>
#include <linux/time64.h>
#include <linux/unaligned.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-subdev.h>

/* PM8150L S8 supplies the external digital gates on project 18857. */
#define ONEPLUS_OP7_VDIG_INPUT_UV 1352000

enum camx_sensor_config {
	CAMX_SENSOR_CONFIG_INIT,
	CAMX_SENSOR_CONFIG_MODE,
	CAMX_SENSOR_CONFIG_STREAM_ON,
	CAMX_SENSOR_CONFIG_STREAM_OFF,
	CAMX_SENSOR_CONFIG_UPDATE,
	CAMX_SENSOR_CONFIG_NOP,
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

/* A bounded copy of byte writes for sensors configured by the camera HAL. */
struct camx_sensor_sequence {
	u16 count;
	u16 capacity;
	struct camx_sensor_write writes[] __counted_by(capacity);
};

static inline bool
camx_sensor_sequence_matches(const struct camx_sensor_sequence *seq,
			     const u8 digest[SHA256_DIGEST_SIZE])
{
	u8 actual[SHA256_DIGEST_SIZE];

	if (!seq->count || seq->count > seq->capacity)
		return false;
	sha256((const u8 *)seq->writes, seq->count * sizeof(seq->writes[0]), actual);
	return !memcmp(actual, digest, sizeof(actual));
}

static inline int
camx_sensor_write_sequence(struct regmap *regmap, const struct camx_sensor_sequence *seq,
			   const u8 digest[SHA256_DIGEST_SIZE])
{
	int ret = 0;

	if (!camx_sensor_sequence_matches(seq, digest))
		return -EOPNOTSUPP;

	for (unsigned int i = 0; i < seq->count; i++) {
		const struct camx_sensor_write *w = &seq->writes[i];

		cci_write(regmap, CCI_REG8(be16_to_cpu(w->addr)), be16_to_cpu(w->value), &ret);
	}

	return ret;
}

#define CAMX_SENSOR_FW_BYTE_WRITE_SIZE 3
#define CAMX_SENSOR_MAX_UPDATE 50
#define CAMX_SENSOR_MAX_TRANSITIONS 2

struct camx_sensor_update {
	struct camx_sensor_write writes[CAMX_SENSOR_MAX_UPDATE];
	unsigned int count;
	u8 transition_digest[CAMX_SENSOR_MAX_TRANSITIONS][SHA256_DIGEST_SIZE];
	u8 num_transitions;
};

enum camx_sensor_exposure_layout {
	CAMX_EXPOSURE_SONY,
	CAMX_EXPOSURE_IMX481,
	CAMX_EXPOSURE_IMX586,
	CAMX_EXPOSURE_S5K3M5,
};

static inline bool
camx_sensor_update_word(const struct camx_sensor_write *write, u16 addr, u16 *value)
{
	if (be16_to_cpu(write[0].addr) != addr || be16_to_cpu(write[1].addr) != addr + 1)
		return false;

	*value = (be16_to_cpu(write[0].value) << 8) | be16_to_cpu(write[1].value);
	return true;
}

static const u16 camx_sensor_hdr_regs[] = {
	0x0202, 0x0204, 0x020e, 0x0224, 0x0216, 0x0218, 0x3fe0, 0x3fe2, 0x3fe4,
};

#define CAMX_IMX481_WB_BASE	0x38b4
#define CAMX_IMX481_WB_BYTES	8
#define CAMX_IMX586_WB_BASE	0x0b8e
#define CAMX_IMX586_WB_BYTES	8

struct camx_sensor_exposure {
	u16 frame;
	u16 lines;
	u16 analogue;
	u16 digital;
	u16 hdr[ARRAY_SIZE(camx_sensor_hdr_regs)];
	u8 num_hdr;
	u8 shift;
	bool has_wb;
	u8 wb[CAMX_IMX586_WB_BYTES];
};

static inline u16 camx_sensor_wb_base(enum camx_sensor_exposure_layout layout)
{
	if (layout == CAMX_EXPOSURE_IMX586)
		return CAMX_IMX586_WB_BASE;
	if (layout == CAMX_EXPOSURE_IMX481)
		return CAMX_IMX481_WB_BASE;
	return 0;
}

static inline bool camx_sensor_parse_wb(const struct camx_sensor_write *write,
					u16 base, u8 *wb)
{
	for (unsigned int i = 0; i < CAMX_IMX586_WB_BYTES; i++) {
		if (be16_to_cpu(write[i].addr) != base + i ||
		    write[i].value_size != 1 || be16_to_cpu(write[i].value) > U8_MAX)
			return false;
		wb[i] = be16_to_cpu(write[i].value);
	}

	return true;
}

static inline bool camx_imx586_parse_wb(const struct camx_sensor_write *write, u8 *wb)
{
	return camx_sensor_parse_wb(write, CAMX_IMX586_WB_BASE, wb);
}

static inline int
camx_sensor_parse_exposure(enum camx_sensor_exposure_layout layout,
			    const struct camx_sensor_update *update,
			    struct camx_sensor_exposure *exposure)
{
	const struct camx_sensor_write *write = update->writes;
	const struct camx_sensor_write *last;
	unsigned int prefix = layout == CAMX_EXPOSURE_S5K3M5 ? 1 : 2;
	unsigned int num_hdr;
	u16 wb_base = camx_sensor_wb_base(layout);
	u16 digital_reg = 0x020e;

	if (update->count < prefix + 9 || update->count > CAMX_SENSOR_MAX_UPDATE)
		return -EINVAL;

	last = write + update->count - 1;
	exposure->has_wb = false;
	/* IMX481 and IMX586 append four white balance gains after releasing group hold. */
	if (wb_base && update->count >= prefix + 9 + CAMX_IMX586_WB_BYTES &&
	    be16_to_cpu(last->addr) != 0x0104) {
		last -= CAMX_IMX586_WB_BYTES;
		if (!camx_sensor_parse_wb(last + 1, wb_base, exposure->wb))
			return -EINVAL;
		exposure->has_wb = true;
	}
	if (be16_to_cpu(write->addr) != 0x0104 || be16_to_cpu(write->value) != 1 ||
	    be16_to_cpu(last->addr) != 0x0104 || be16_to_cpu(last->value))
		return -EINVAL;
	exposure->shift = 0;
	if (layout != CAMX_EXPOSURE_S5K3M5) {
		if (be16_to_cpu(write[1].addr) != 0x3100 || be16_to_cpu(write[1].value) > 7)
			return -ERANGE;
		exposure->shift = be16_to_cpu(write[1].value);
	}
	write += prefix;
	if (layout == CAMX_EXPOSURE_S5K3M5 && !be16_to_cpu(write[6].addr))
		digital_reg = 0;
	if (!camx_sensor_update_word(write, 0x0340, &exposure->frame) ||
	    !camx_sensor_update_word(write + 2, 0x0202, &exposure->lines) ||
	    !camx_sensor_update_word(write + 4, 0x0204, &exposure->analogue) ||
	    !camx_sensor_update_word(write + 6, digital_reg, &exposure->digital))
		return -EINVAL;
	if (!exposure->frame || !exposure->lines ||
	    exposure->analogue > (layout == CAMX_EXPOSURE_S5K3M5 ? 512 : 1023) ||
	    exposure->digital > 4095)
		return -ERANGE;
	write += 8;

	num_hdr = (last - write) / 2;
	if (write + 2 * num_hdr != last)
		return -EINVAL;
	if (num_hdr) {
		const u16 *regs = camx_sensor_hdr_regs;

		if (num_hdr == 2 &&
		    (layout == CAMX_EXPOSURE_IMX586 || layout == CAMX_EXPOSURE_IMX481))
			regs += 3;
		else if (num_hdr != ARRAY_SIZE(camx_sensor_hdr_regs) || layout != CAMX_EXPOSURE_IMX586)
			return -EOPNOTSUPP;
		for (unsigned int i = 0; i < num_hdr; i++)
			if (!camx_sensor_update_word(write + i * 2, regs[i], &exposure->hdr[i]))
				return -EINVAL;
	}
	exposure->num_hdr = num_hdr;
	return 0;
}

static inline int camx_sensor_write_exposure(struct regmap *regmap,
					     enum camx_sensor_exposure_layout layout,
					     const struct camx_sensor_exposure *exposure)
{
	const u16 *hdr_regs = camx_sensor_hdr_regs + (exposure->num_hdr == 2 ? 3 : 0);
	int ret = 0, release;

	cci_write(regmap, CCI_REG8(0x0104), 1, &ret);
	if (layout != CAMX_EXPOSURE_S5K3M5)
		cci_write(regmap, CCI_REG8(0x3100), exposure->shift, &ret);
	cci_write(regmap, CCI_REG16(0x0340), exposure->frame, &ret);
	if (!ret) {
		u8 exp_gain[4];

		put_unaligned_be16(exposure->lines, exp_gain);
		put_unaligned_be16(exposure->analogue, exp_gain + 2);
		ret = regmap_bulk_write(regmap, 0x0202, exp_gain, sizeof(exp_gain));
	}
	if (!ret) {
		if (layout == CAMX_EXPOSURE_S5K3M5) {
			/* The Samsung part uses a separate digital gain for each color. */
			u8 dgain[8];

			for (unsigned int i = 0; i < sizeof(dgain); i += 2)
				put_unaligned_be16(exposure->digital, dgain + i);
			ret = regmap_bulk_write(regmap, 0x020e, dgain, sizeof(dgain));
		} else {
			cci_write(regmap, CCI_REG16(0x020e), exposure->digital, &ret);
		}
	}
	for (unsigned int i = 0; i < exposure->num_hdr && !ret; ) {
		u8 hdr_buf[6];
		u16 start = hdr_regs[i];
		unsigned int len = 0;

		do {
			put_unaligned_be16(exposure->hdr[i], hdr_buf + len);
			len += 2;
			i++;
		} while (i < exposure->num_hdr && len < sizeof(hdr_buf) &&
			 hdr_regs[i] == start + len);

		ret = regmap_bulk_write(regmap, start, hdr_buf, len);
	}
	release = cci_write(regmap, CCI_REG8(0x0104), 0, NULL);
	if (ret || release)
		return ret ?: release;
	if (exposure->has_wb) {
		u16 wb_base = camx_sensor_wb_base(layout);

		if (!wb_base)
			return -EOPNOTSUPP;
		return regmap_bulk_write(regmap, wb_base, exposure->wb,
					 sizeof(exposure->wb));
	}

	return 0;
}

static inline int
camx_sensor_write_update(struct regmap *regmap, enum camx_sensor_state state,
			 enum camx_sensor_exposure_layout layout,
			 const struct camx_sensor_update *update)
{
	struct camx_sensor_exposure exposure;
	int ret;

	if (state < CAMX_SENSOR_CONFIGURED)
		return -EPIPE;
	if (update->num_transitions)
		return -EOPNOTSUPP;

	ret = camx_sensor_parse_exposure(layout, update, &exposure);
	if (ret)
		return ret;

	return camx_sensor_write_exposure(regmap, layout, &exposure);
}

struct camx_sensor_mode {
	u32 width;
	u32 height;
	u32 hts;
	u32 vts;
	u32 vts_min;
	u32 pixel_rate;
	struct v4l2_rect crop;
	u16 offset;
	u16 size;
	u8 link_freq_index;
	u8 digest[SHA256_DIGEST_SIZE];
};

struct camx_sensor_pdaf {
	u16 width;
	u16 height;
	u8 vc;
	u8 dt;
};

static inline struct v4l2_fract camx_sensor_mode_interval(const struct camx_sensor_mode *mode,
							   u32 vts)
{
	return (struct v4l2_fract) {
		.numerator = mode->hts * vts,
		.denominator = mode->pixel_rate,
	};
}

static inline const struct camx_sensor_mode *
camx_sensor_interval_mode(const struct camx_sensor_mode *modes, unsigned int count,
			  const struct v4l2_mbus_framefmt *format,
			  const struct v4l2_fract *interval)
{
	const struct camx_sensor_mode *closest = NULL;
	u64 wanted, best = U64_MAX;
	unsigned int i;

	if (!interval->numerator || !interval->denominator)
		return NULL;

	wanted = div_u64((u64)interval->numerator * NSEC_PER_SEC, interval->denominator);
	for (i = 0; i < count; i++) {
		const struct camx_sensor_mode *mode = &modes[i];
		u64 actual, difference;

		if (mode->width != format->width || mode->height != format->height)
			continue;

		actual = div_u64((u64)mode->hts * mode->vts * NSEC_PER_SEC, mode->pixel_rate);
		difference = abs_diff(actual, wanted);
		if (difference < best) {
			closest = mode;
			best = difference;
		}
	}
	return closest;
}

static inline int camx_sensor_enum_intervals(const struct camx_sensor_mode *modes,
					      unsigned int count,
					      struct v4l2_subdev_frame_interval_enum *fie)
{
	unsigned int i, index = 0;

	for (i = 0; i < count; i++) {
		const struct camx_sensor_mode *mode = &modes[i];

		if (mode->width == fie->width && mode->height == fie->height &&
		    index++ == fie->index) {
			fie->interval = camx_sensor_mode_interval(mode, mode->vts);
			return 0;
		}
	}
	return -EINVAL;
}

static inline void camx_sensor_set_pad_mode(struct v4l2_subdev_state *state,
					     const struct camx_sensor_mode *mode, u32 code)
{
	*v4l2_subdev_state_get_format(state, 0) = (struct v4l2_mbus_framefmt) {
		.width = mode->width,
		.height = mode->height,
		.code = code,
		.field = V4L2_FIELD_NONE,
		.colorspace = V4L2_COLORSPACE_RAW,
	};
	*v4l2_subdev_state_get_crop(state, 0) = mode->crop;
	*v4l2_subdev_state_get_interval(state, 0) = camx_sensor_mode_interval(mode, mode->vts);
}

static inline int camx_sensor_write_byte_settings(struct regmap *regmap, const u8 *data,
						  size_t size)
{
	u8 buf[128];
	size_t i = 0;

	if (size % CAMX_SENSOR_FW_BYTE_WRITE_SIZE)
		return -EINVAL;

	while (i < size) {
		u16 start = get_unaligned_be16(data + i);
		size_t len = 1;
		int ret;

		buf[0] = data[i + 2];
		i += CAMX_SENSOR_FW_BYTE_WRITE_SIZE;

		while (i < size && len < sizeof(buf)) {
			u16 next = get_unaligned_be16(data + i);

			if ((u32)next != (u32)start + len)
				break;
			buf[len++] = data[i + 2];
			i += CAMX_SENSOR_FW_BYTE_WRITE_SIZE;
		}

		ret = regmap_bulk_write(regmap, start, buf, len);
		if (ret)
			return ret;
	}

	return 0;
}

static inline bool camx_sensor_byte_settings_match(const u8 *data, size_t size,
						    const u8 digest[SHA256_DIGEST_SIZE])
{
	u8 expected[SHA256_DIGEST_SIZE];
	struct sha256_ctx hash;

	if (size % CAMX_SENSOR_FW_BYTE_WRITE_SIZE)
		return false;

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
	return !memcmp(digest, expected, sizeof(expected));
}

static inline int camx_sensor_request_mode(struct device *dev, const char *name,
					   const struct camx_sensor_mode *mode,
					   const struct firmware **fw)
{
	int ret;

	ret = request_firmware_direct(fw, name, dev);
	if (ret)
		return ret;

	if ((*fw)->size < mode->offset + mode->size ||
	    !camx_sensor_byte_settings_match((*fw)->data + mode->offset, mode->size, mode->digest))
		return -EBADMSG;

	return 0;
}

static inline const struct camx_sensor_mode *
camx_sensor_match_mode(const struct camx_sensor_mode *modes, unsigned int count,
		       const u8 digest[SHA256_DIGEST_SIZE])
{
	unsigned int i;

	for (i = 0; i < count; i++)
		if (!memcmp(digest, modes[i].digest, SHA256_DIGEST_SIZE))
			return &modes[i];

	return NULL;
}

static inline int camx_sensor_configure_bytes(struct regmap *regmap, const struct firmware *fw,
					      size_t init_bytes, enum camx_sensor_config config,
					      const u8 digest[SHA256_DIGEST_SIZE],
					      enum camx_sensor_state *state)
{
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
	if (!camx_sensor_byte_settings_match(data, size, digest))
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
