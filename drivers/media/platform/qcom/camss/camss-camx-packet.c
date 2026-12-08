// SPDX-License-Identifier: GPL-2.0-only
/* Qualcomm SM8150 CamX command packets. */

#include <crypto/sha2.h>
#include <linux/bits.h>
#include <linux/iosys-map.h>
#include <linux/overflow.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <linux/units.h>

#include <uapi/linux/qcom-cam-req-mgr.h>

#include "../cam-req-mgr-mem.h"
#include "camss-camx-priv.h"

#define CAMX_SENSOR_PROBE	0x01000003
#define CAMX_CMD_BUF_LEGACY	10
#define CAMX_I2C_INFO		4
#define CAMX_I2C_BYTE		1
#define CAMX_I2C_WORD		2
#define CAMX_I2C_MAX_MODE	3
#define CAMX_PROBE_CMD		1
#define CAMX_PROBE_OP		3
#define CAMX_POWER_UP		2
#define CAMX_POWER_DOWN		3
#define CAMX_POWER_WAIT		9
#define CAMX_WAIT_SW		3
#define CAMX_POWER_COUNT	12
#define CAMX_POWER_TYPES	12
#define CAMX_POWER_MAX_BYTES	(2 * CAMX_POWER_COUNT * (4 + 12 + 4))

#define CAMX_SENSOR_STREAM_ON	0
#define CAMX_SENSOR_UPDATE	1
#define CAMX_SENSOR_INIT	2
#define CAMX_SENSOR_MODE	4
#define CAMX_SENSOR_STREAM_OFF	5
#define CAMX_SENSOR_NOP		127
#define CAMX_I2C_RANDOM_WRITE	5
#define CAMX_I2C_WRITE_OP	1
#define CAMX_WAIT_HW		2

struct camx_sensor_probe_cmd {
	u8 data_type;
	u8 addr_type;
	u8 op_code;
	u8 cmd_type;
	u32 reg_addr;
	u32 expected_data;
	u32 data_mask;
	u16 slot;
	u16 reserved;
};

struct camx_sensor_probe_data {
	u16 slave_addr;
	u8 i2c_freq_mode;
	u8 cmd_type;
	struct camx_sensor_probe_cmd chip;
	struct camx_sensor_probe_cmd vendor;
};

static_assert(sizeof(struct camx_packet) == 56);
static_assert(sizeof(struct camx_cmd_buf) == 24);
static_assert(sizeof(struct camx_io_config) == 256);
static_assert(sizeof(struct camx_sensor_probe_data) == 44);

int camss_camx_read(struct cam_crm_memory *mem, u32 handle, size_t offset,
		    size_t span, size_t bytes, void *dest)
{
	struct cam_crm_buffer *buf;
	struct iosys_map map;
	int ret;

	if (bytes > span)
		return -EINVAL;

	buf = cam_crm_mem_get(mem, handle);
	if (!buf)
		return -ENOENT;

	ret = cam_crm_mem_cpu_begin(buf, DMA_FROM_DEVICE, offset, span, &map);
	if (!ret) {
		iosys_map_memcpy_from(dest, &map, 0, bytes);
		ret = cam_crm_mem_cpu_end(buf, DMA_FROM_DEVICE);
	}
	cam_crm_mem_put(buf);

	return ret;
}

int camss_camx_read_packet_section(struct cam_crm_memory *mem,
				   const struct cam_config_dev_cmd *cmd,
				   const struct camx_packet *pkt, u32 section,
				   size_t bytes, void *dest)
{
	size_t start, offset;

	if (!IS_ALIGNED(section, sizeof(u32)) ||
	    check_add_overflow(sizeof(*pkt), section, &start) ||
	    start > pkt->size || bytes > pkt->size - start ||
	    check_add_overflow((size_t)cmd->offset, start, &offset))
		return -EINVAL;

	return camss_camx_read(mem, cmd->packet_handle, offset, pkt->size - start,
			     bytes, dest);
}

/* Only the private copy used for matching power templates is changed. */
bool camss_camx_normalize_power(void *power, size_t len)
{
	u8 *cmd = power;

	while (len >= 4) {
		size_t bytes = 4;

		if (cmd[3] != CAMX_POWER_WAIT) {
			if (cmd[3] != CAMX_POWER_UP && cmd[3] != CAMX_POWER_DOWN)
				return false;
			bytes += get_unaligned_le16(cmd) * 12;
			if (bytes > len)
				return false;
			cmd[2] = 0;
		}
		cmd += bytes;
		len -= bytes;
	}
	return !len;
}

static int camx_validate_power(const u8 *cur, size_t len)
{
	unsigned int up = 0, down = 0;

	while (len >= 4) {
		u8 type = cur[3];
		u16 count = get_unaligned_le16(cur);
		unsigned int bytes = 4, i;

		if (type == CAMX_POWER_WAIT) {
			if (!up || cur[2] != CAMX_WAIT_SW || (s16)count < 0)
				return -EINVAL;
		} else {
			/* Byte two is reserved except in a wait command. */
			if (!count || count > CAMX_POWER_COUNT)
				return -EINVAL;
			if (type == CAMX_POWER_UP && !down && up + count <= CAMX_POWER_COUNT)
				up += count;
			else if (type == CAMX_POWER_DOWN && up && down + count <= CAMX_POWER_COUNT)
				down += count;
			else
				return -EINVAL;

			bytes += count * 12;
			if (bytes > len)
				return -EINVAL;
			for (i = 4; i < bytes; i += 12) {
				if (get_unaligned_le32(cur + i) >= CAMX_POWER_TYPES ||
				    get_unaligned_le32(cur + i + 8))
					return -EINVAL;
			}
		}
		cur += bytes;
		len -= bytes;
	}

	return !len && up && down ? 0 : -EINVAL;
}

int camss_camx_parse_probe(struct cam_crm_memory *mem, u32 handle,
			   u16 addr, enum camx_sensor_slot slot, bool byte_addr, u8 data_type,
			   struct camx_probe_info *out)
{
	struct camx_packet pkt;
	struct camx_cmd_buf cmd[2];
	struct camx_sensor_probe_data data;
	u8 power[CAMX_POWER_MAX_BYTES];
	size_t cmd_offset;
	int ret;

	ret = camss_camx_read(mem, handle, 0, sizeof(pkt), sizeof(pkt), &pkt);
	if (ret)
		return ret;
	if (pkt.op_code != CAMX_SENSOR_PROBE || pkt.request_id ||
	    pkt.num_cmd_buf != ARRAY_SIZE(cmd) || pkt.num_io_configs || pkt.num_patches ||
	    !IS_ALIGNED(pkt.cmd_buf_offset, sizeof(u32)) ||
	    check_add_overflow(sizeof(pkt), pkt.cmd_buf_offset, &cmd_offset) ||
	    cmd_offset > pkt.size || sizeof(cmd) > pkt.size - cmd_offset)
		return -EINVAL;

	ret = camss_camx_read(mem, handle, cmd_offset, pkt.size - cmd_offset, sizeof(cmd), cmd);
	if (ret)
		return ret;
	if (cmd[0].type != CAMX_CMD_BUF_LEGACY || cmd[1].type != CAMX_CMD_BUF_I2C ||
	    cmd[0].length != sizeof(data) || cmd[1].length > sizeof(power) ||
	    cmd[0].length > cmd[0].size || cmd[1].length > cmd[1].size ||
	    !IS_ALIGNED(cmd[0].offset | cmd[1].offset, sizeof(u32)))
		return -EINVAL;

	ret = camss_camx_read(mem, cmd[0].handle, cmd[0].offset, cmd[0].size, sizeof(data), &data);
	if (ret)
		return ret;
	if (data.slave_addr != addr << 1 || data.cmd_type != CAMX_I2C_INFO ||
	    data.i2c_freq_mode > CAMX_I2C_MAX_MODE || data.chip.slot != slot ||
	    data.chip.addr_type != (byte_addr ? CAMX_I2C_BYTE : CAMX_I2C_WORD) ||
	    data.chip.data_type != data_type ||
	    data.chip.op_code != CAMX_PROBE_OP || data.chip.cmd_type != CAMX_PROBE_CMD ||
	    (data.chip.data_mask && data.chip.data_mask != U16_MAX) ||
	    data.vendor.addr_type != CAMX_I2C_WORD || data.vendor.data_type != CAMX_I2C_BYTE ||
	    data.vendor.op_code != CAMX_PROBE_OP || data.vendor.cmd_type != CAMX_PROBE_CMD ||
	    data.vendor.data_mask)
		return -EINVAL;

	ret = camss_camx_read(mem, cmd[1].handle, cmd[1].offset, cmd[1].size,
			      cmd[1].length, power);
	if (ret)
		return ret;
	ret = camx_validate_power(power, cmd[1].length);
	if (ret)
		return ret;

	*out = (struct camx_probe_info) {
		.chip_reg = data.chip.reg_addr,
		.chip_id = data.chip.expected_data,
		.vendor_reg = data.vendor.reg_addr,
		.vendor_id = data.vendor.expected_data,
		.vendor_addr = data.vendor.reserved,
		.pipeline_delay = data.chip.reserved && data.chip.reserved <= 3 ?
				  data.chip.reserved : 2,
	};

	return 0;
}

#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX_SENSORS)
/* Normalize grouped random writes before matching the native settings. */
static int camx_sensor_decode_settings(const u8 *cur, size_t remaining, u16 addr,
				       struct camx_sensor_settings *settings)
{
	bool frame = settings->operation == CAMX_SENSOR_CONFIG_UPDATE;
	struct camx_sensor_sequence *sequence = settings->sequence;
	u8 address_type = settings->byte_addr ? CAMX_I2C_BYTE : CAMX_I2C_WORD;
	struct sha256_ctx hash;

	if (remaining >= 4 && cur[3] == CAMX_I2C_INFO) {
		if (get_unaligned_le16(cur) != addr << 1 || cur[2] > CAMX_I2C_MAX_MODE)
			return -EINVAL;
		cur += 4;
		remaining -= 4;
	}
	if (!remaining)
		return -EINVAL;

	/* A mode packet can start with exposure and carry more I2C commands. */
	if (settings->operation == CAMX_SENSOR_CONFIG_MODE && !settings->byte_addr &&
	    remaining >= 16 && get_unaligned_le16(cur) &&
	    remaining >= 8 + 8 * get_unaligned_le16(cur) &&
	    get_unaligned_le32(cur + 8) == 0x0104 && get_unaligned_le32(cur + 12) == 1) {
		settings->operation = CAMX_SENSOR_CONFIG_UPDATE;
		settings->update = (struct camx_sensor_update) {};
		frame = true;
	}

	if (!frame && !sequence)
		sha256_init(&hash);
	while (remaining) {
		size_t len;
		u32 delay = 0;
		u16 count;
		u8 width;
		bool transition = false;

		if (remaining < 8 || cur[2] != CAMX_I2C_WRITE_OP ||
		    cur[3] != CAMX_I2C_RANDOM_WRITE || cur[5] != address_type)
			return -EINVAL;

		count = get_unaligned_le16(cur);
		width = cur[4];
		len = 8 + (size_t)count * 8;
		if (!count || len > remaining || (width != CAMX_I2C_BYTE && width != CAMX_I2C_WORD))
			return -EINVAL;
		if (frame) {
			struct camx_sensor_update *update = &settings->update;

			if (width != CAMX_I2C_BYTE)
				return -EINVAL;

			/* CamX appends each switch before the exposure group hold. */
			transition = !settings->byte_addr && !update->count &&
				     get_unaligned_le32(cur + 8) != 0x0104 &&
				     !(len == remaining &&
				       ((count == CAMX_IMX586_WB_BYTES &&
					 get_unaligned_le32(cur + 8) == CAMX_IMX586_WB_BASE) ||
					(count == CAMX_IMX481_WB_BYTES &&
					 get_unaligned_le32(cur + 8) == CAMX_IMX481_WB_BASE)));
			if (transition) {
				if (update->num_transitions == CAMX_SENSOR_MAX_TRANSITIONS)
					return -EINVAL;
				sha256_init(&hash);
			} else if (count > CAMX_SENSOR_MAX_UPDATE - update->count) {
				return -EINVAL;
			}
		}

		if (remaining - len >= 4 && cur[len + 3] == CAMX_POWER_WAIT) {
			if (frame)
				return -EINVAL;
			delay = get_unaligned_le16(cur + len);
			if (cur[len + 2] == CAMX_WAIT_SW)
				delay *= USEC_PER_MSEC;
			else if (cur[len + 2] != CAMX_WAIT_HW)
				return -EINVAL;
			if (!delay || delay > U16_MAX)
				return -EINVAL;
			len += 4;
		}

		for (unsigned int i = 0; i < count; i++) {
			const u8 *reg = cur + 8 + i * 8;
			u32 reg_addr = get_unaligned_le32(reg);
			u32 value = get_unaligned_le32(reg + 4);
			struct camx_sensor_write write = {
				.addr = cpu_to_be16(reg_addr),
				.value = cpu_to_be16(value),
				.delay_us = cpu_to_be16(i + 1 == count ? delay : 0),
				.value_size = width,
			};

			if (reg_addr > (settings->byte_addr ? U8_MAX : U16_MAX) ||
			    value > (width == CAMX_I2C_BYTE ? U8_MAX : U16_MAX))
				return -EINVAL;
			if (frame && !transition) {
				settings->update.writes[settings->update.count++] = write;
			} else if (!frame && sequence) {
				if (width != CAMX_I2C_BYTE || delay ||
				    sequence->count >= sequence->capacity)
					return -EINVAL;
				sequence->writes[sequence->count++] = write;
			} else {
				sha256_update(&hash, (const u8 *)&write, sizeof(write));
			}
		}
		if (transition) {
			struct camx_sensor_update *update = &settings->update;

			sha256_final(&hash, update->transition_digest[update->num_transitions++]);
		}
		cur += len;
		remaining -= len;
	}
	if (!frame && !sequence)
		sha256_final(&hash, settings->digest);

	return frame && !settings->update.count ? -EINVAL : 0;
}

int camss_camx_parse_sensor_config(struct cam_crm_memory *mem,
				   const struct cam_config_dev_cmd *config, u16 addr,
				   struct camx_sensor_settings *out)
{
	struct camx_packet pkt;
	struct camx_cmd_buf cmd;
	u32 handle = config->packet_handle;
	size_t offset = config->offset;
	u8 *settings __free(kfree) = NULL;
	int ret;

	if (config->offset != offset || !IS_ALIGNED(offset, sizeof(u32)) ||
	    (config->packet_handle != handle && config->packet_handle != (u64)(s64)(s32)handle))
		return -EINVAL;

	ret = camss_camx_read(mem, handle, offset, sizeof(pkt), sizeof(pkt), &pkt);
	if (ret)
		return ret;
	if (pkt.size < sizeof(pkt) || pkt.num_io_configs || pkt.num_patches ||
	    pkt.request_id > S64_MAX) {
		pr_warn_ratelimited("camss: bad sensor packet %#x size %u outputs %u patches %u\n",
				    pkt.op_code, pkt.size, pkt.num_io_configs, pkt.num_patches);
		return -EINVAL;
	}

	out->request_id = pkt.request_id;
	/* The high byte tags the device, not the sensor operation. */
	switch (pkt.op_code & GENMASK(23, 0)) {
	case CAMX_SENSOR_UPDATE:
		if (pkt.request_id && !pkt.num_cmd_buf) {
			out->operation = CAMX_SENSOR_CONFIG_NOP;
			return 0;
		}
		out->operation = CAMX_SENSOR_CONFIG_UPDATE;
		out->update = (struct camx_sensor_update) {};
		break;
	case CAMX_SENSOR_NOP:
		/* Downstream reports readiness without consuming any command. */
		out->operation = CAMX_SENSOR_CONFIG_NOP;
		return pkt.request_id ? 0 : -EINVAL;
	case CAMX_SENSOR_INIT:
		out->operation = CAMX_SENSOR_CONFIG_INIT;
		break;
	case CAMX_SENSOR_MODE:
		out->operation = CAMX_SENSOR_CONFIG_MODE;
		break;
	case CAMX_SENSOR_STREAM_ON:
		out->operation = CAMX_SENSOR_CONFIG_STREAM_ON;
		break;
	case CAMX_SENSOR_STREAM_OFF:
		out->operation = CAMX_SENSOR_CONFIG_STREAM_OFF;
		break;
	default:
		return -EOPNOTSUPP;
	}

	/* Setup and stream commands are independent of the frame queue. */
	if (out->operation < CAMX_SENSOR_CONFIG_UPDATE)
		out->request_id = 0;
	if (pkt.num_cmd_buf != 1) {
		pr_warn_ratelimited("camss: sensor packet %#x has %u commands\n",
				    pkt.op_code, pkt.num_cmd_buf);
		return -EINVAL;
	}
	ret = camss_camx_read_packet_section(mem, config, &pkt, pkt.cmd_buf_offset,
					     sizeof(cmd), &cmd);
	if (ret)
		return ret;
	if (pkt.request_id && out->operation == CAMX_SENSOR_CONFIG_UPDATE && !cmd.length) {
		out->operation = CAMX_SENSOR_CONFIG_NOP;
		return 0;
	}
	/* A mode packet can include a full sensor correction table. */
	if (cmd.type != CAMX_CMD_BUF_I2C || !cmd.length || cmd.length > cmd.size ||
	    cmd.length > (out->operation == CAMX_SENSOR_CONFIG_MODE ? SZ_32K : SZ_16K) ||
	    !IS_ALIGNED(cmd.offset, sizeof(u32)))
		return -EINVAL;

	settings = kmalloc(cmd.length, GFP_KERNEL_ACCOUNT);
	if (!settings)
		return -ENOMEM;
	ret = camss_camx_read(mem, cmd.handle, cmd.offset, cmd.size, cmd.length, settings);
	if (ret)
		return ret;
	return camx_sensor_decode_settings(settings, cmd.length, addr, out);
}
#endif
