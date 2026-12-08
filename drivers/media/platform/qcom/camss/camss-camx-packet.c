// SPDX-License-Identifier: GPL-2.0-only
/* Qualcomm SM8150 CamX sensor probe packets. */

#include <linux/iosys-map.h>
#include <linux/overflow.h>
#include <linux/unaligned.h>

#include "../cam-req-mgr-mem.h"
#include "camss-camx-priv.h"

#define CAMX_SENSOR_PROBE	0x01000003
#define CAMX_CMD_BUF_I2C	7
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

struct camx_sensor_packet {
	u32 op_code;
	u32 size;
	u64 request_id;
	u32 flags;
	u32 padding;
	u32 cmd_buf_offset;
	u32 num_cmd_buf;
	u32 io_configs_offset;
	u32 num_io_configs;
	u32 patch_offset;
	u32 num_patches;
	u32 kmd_cmd_buf_index;
	u32 kmd_cmd_buf_offset;
};

struct camx_sensor_cmd_buf {
	u32 handle;
	u32 offset;
	u32 size;
	u32 length;
	u32 type;
	u32 metadata;
};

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

static_assert(sizeof(struct camx_sensor_packet) == 56);
static_assert(sizeof(struct camx_sensor_cmd_buf) == 24);
static_assert(sizeof(struct camx_sensor_probe_data) == 44);

static int camx_read(struct cam_crm_memory *mem, u32 handle, size_t offset,
		     size_t span, size_t bytes, void *dest)
{
	struct cam_crm_buffer *buf = cam_crm_mem_get(mem, handle);
	struct iosys_map map;
	int ret;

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
			if (!count || count > CAMX_POWER_COUNT || cur[2])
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
			   unsigned int addr, u16 slot, struct camx_probe_info *out)
{
	struct camx_sensor_packet pkt;
	struct camx_sensor_cmd_buf cmd[2];
	struct camx_sensor_probe_data data;
	u8 power[CAMX_POWER_MAX_BYTES];
	size_t cmd_offset;
	int ret;

	ret = camx_read(mem, handle, 0, sizeof(pkt), sizeof(pkt), &pkt);
	if (ret)
		return ret;
	if (pkt.op_code != CAMX_SENSOR_PROBE || pkt.request_id ||
	    pkt.num_cmd_buf != ARRAY_SIZE(cmd) || pkt.num_io_configs || pkt.num_patches ||
	    !IS_ALIGNED(pkt.cmd_buf_offset, sizeof(u32)) ||
	    check_add_overflow(sizeof(pkt), pkt.cmd_buf_offset, &cmd_offset) ||
	    cmd_offset > pkt.size || sizeof(cmd) > pkt.size - cmd_offset)
		return -EINVAL;

	ret = camx_read(mem, handle, cmd_offset, pkt.size - cmd_offset, sizeof(cmd), cmd);
	if (ret)
		return ret;
	if (cmd[0].type != CAMX_CMD_BUF_LEGACY || cmd[1].type != CAMX_CMD_BUF_I2C ||
	    cmd[0].length != sizeof(data) || cmd[1].length > sizeof(power) ||
	    cmd[0].length > cmd[0].size || cmd[1].length > cmd[1].size ||
	    !IS_ALIGNED(cmd[0].offset | cmd[1].offset, sizeof(u32)))
		return -EINVAL;

	ret = camx_read(mem, cmd[0].handle, cmd[0].offset, cmd[0].size, sizeof(data), &data);
	if (ret)
		return ret;
	if (data.slave_addr != addr << 1 || data.cmd_type != CAMX_I2C_INFO ||
	    data.i2c_freq_mode > CAMX_I2C_MAX_MODE || data.chip.slot != slot ||
	    data.chip.addr_type != CAMX_I2C_WORD || data.chip.data_type != CAMX_I2C_WORD ||
	    data.chip.op_code != CAMX_PROBE_OP || data.chip.cmd_type != CAMX_PROBE_CMD ||
	    (data.chip.data_mask && data.chip.data_mask != U16_MAX) ||
	    data.vendor.addr_type != CAMX_I2C_WORD || data.vendor.data_type != CAMX_I2C_BYTE ||
	    data.vendor.op_code != CAMX_PROBE_OP || data.vendor.cmd_type != CAMX_PROBE_CMD ||
	    data.vendor.data_mask)
		return -EINVAL;

	/* Guacamole's module selector uses two bytes of the shared EEPROM. */
	if (data.vendor.reserved != CAMX_TELEPHOTO_EEPROM_ADDR << 1 ||
	    data.vendor.reg_addr != ((CAMX_TELEPHOTO_VENDOR_REG + 1) << 16 |
				     CAMX_TELEPHOTO_VENDOR_REG) ||
	    (data.vendor.expected_data != 3 && data.vendor.expected_data != 6))
		return -EOPNOTSUPP;

	ret = camx_read(mem, cmd[1].handle, cmd[1].offset, cmd[1].size,
			cmd[1].length, power);
	if (ret)
		return ret;
	ret = camx_validate_power(power, cmd[1].length);
	if (ret)
		return ret;

	*out = (struct camx_probe_info) {
		.chip_reg = data.chip.reg_addr,
		.chip_id = data.chip.expected_data,
		.vendor_id = data.vendor.expected_data,
	};

	return 0;
}
