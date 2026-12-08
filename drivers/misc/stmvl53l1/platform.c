// SPDX-License-Identifier: GPL-2.0-only
#include <linux/container_of.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include "stmvl53l1.h"

VL53L1_Error VL53L1_ReadMulti(VL53L1_DEV dev, u16 reg, u8 *buf, u32 count)
{
	struct stmvl53l1 *data = container_of(dev, struct stmvl53l1, sensor);
	const struct i2c_adapter_quirks *quirks = data->client->adapter->quirks;
	u32 max_read = sizeof(data->i2c_buf) - 2;

	if (!count || (u32)reg + count > U16_MAX + 1U)
		return VL53L1_ERROR_INVALID_PARAMS;

	if (quirks) {
		if (quirks->max_read_len)
			max_read = min_t(u32, max_read, quirks->max_read_len);
		if (quirks->max_comb_2nd_msg_len)
			max_read = min_t(u32, max_read,
					 quirks->max_comb_2nd_msg_len);
	}

	while (count) {
		u32 chunk = min(count, max_read);
		struct i2c_msg msgs[2];
		int ret;

		put_unaligned_be16(reg, data->i2c_buf);
		msgs[0] = (struct i2c_msg){
			.addr = data->client->addr,
			.flags = I2C_M_DMA_SAFE,
			.len = 2,
			.buf = data->i2c_buf,
		};
		msgs[1] = (struct i2c_msg){
			.addr = data->client->addr,
			.flags = I2C_M_RD | I2C_M_DMA_SAFE,
			.len = chunk,
			.buf = data->i2c_buf + 2,
		};

		ret = i2c_transfer(data->client->adapter, msgs,
				   ARRAY_SIZE(msgs));
		if (ret != ARRAY_SIZE(msgs))
			return VL53L1_ERROR_CONTROL_INTERFACE;

		memcpy(buf, data->i2c_buf + 2, chunk);
		reg += chunk;
		buf += chunk;
		count -= chunk;
	}

	return VL53L1_ERROR_NONE;
}

VL53L1_Error VL53L1_WriteMulti(VL53L1_DEV dev, u16 reg, u8 *buf, u32 count)
{
	struct stmvl53l1 *data = container_of(dev, struct stmvl53l1, sensor);
	const struct i2c_adapter_quirks *quirks = data->client->adapter->quirks;
	u32 max_payload = sizeof(data->i2c_buf) - 2;

	if (!count || (u32)reg + count > U16_MAX + 1U)
		return VL53L1_ERROR_INVALID_PARAMS;

	if (quirks && quirks->max_write_len > 2)
		max_payload = min_t(u32, max_payload,
				    quirks->max_write_len - 2);

	while (count) {
		u32 chunk = min(count, max_payload);
		struct i2c_msg msg;
		int ret;

		put_unaligned_be16(reg, data->i2c_buf);
		memcpy(data->i2c_buf + 2, buf, chunk);

		msg = (struct i2c_msg){
			.addr = data->client->addr,
			.flags = I2C_M_DMA_SAFE,
			.len = chunk + 2,
			.buf = data->i2c_buf,
		};

		ret = i2c_transfer(data->client->adapter, &msg, 1);
		if (ret != 1)
			return VL53L1_ERROR_CONTROL_INTERFACE;

		reg += chunk;
		buf += chunk;
		count -= chunk;
	}

	return VL53L1_ERROR_NONE;
}

VL53L1_Error VL53L1_RdByte(VL53L1_DEV dev, u16 reg, u8 *value)
{
	return VL53L1_ReadMulti(dev, reg, value, sizeof(*value));
}

VL53L1_Error VL53L1_RdWord(VL53L1_DEV dev, u16 reg, u16 *value)
{
	__be16 buf;
	VL53L1_Error status;

	status = VL53L1_ReadMulti(dev, reg, (u8 *)&buf, sizeof(buf));
	if (!status)
		*value = be16_to_cpu(buf);

	return status;
}

VL53L1_Error VL53L1_RdDWord(VL53L1_DEV dev, u16 reg, u32 *value)
{
	__be32 buf;
	VL53L1_Error status;

	status = VL53L1_ReadMulti(dev, reg, (u8 *)&buf, sizeof(buf));
	if (!status)
		*value = be32_to_cpu(buf);

	return status;
}

VL53L1_Error VL53L1_WrByte(VL53L1_DEV dev, u16 reg, u8 value)
{
	return VL53L1_WriteMulti(dev, reg, &value, sizeof(value));
}

VL53L1_Error VL53L1_WrWord(VL53L1_DEV dev, u16 reg, u16 value)
{
	__be16 buf = cpu_to_be16(value);

	return VL53L1_WriteMulti(dev, reg, (u8 *)&buf, sizeof(buf));
}

VL53L1_Error VL53L1_WrDWord(VL53L1_DEV dev, u16 reg, u32 value)
{
	__be32 buf = cpu_to_be32(value);

	return VL53L1_WriteMulti(dev, reg, (u8 *)&buf, sizeof(buf));
}

VL53L1_Error VL53L1_GetTickCount(u32 *time_ms)
{
	*time_ms = ktime_to_ms(ktime_get());
	return VL53L1_ERROR_NONE;
}

VL53L1_Error VL53L1_WaitUs(VL53L1_DEV dev, s32 delay_us)
{
	if (delay_us < 0)
		return VL53L1_ERROR_INVALID_PARAMS;

	fsleep(delay_us);
	return VL53L1_ERROR_NONE;
}

VL53L1_Error VL53L1_WaitMs(VL53L1_DEV dev, s32 delay_ms)
{
	if (delay_ms < 0)
		return VL53L1_ERROR_INVALID_PARAMS;

	msleep(delay_ms);
	return VL53L1_ERROR_NONE;
}

VL53L1_Error VL53L1_WaitValueMaskEx(VL53L1_DEV dev, u32 timeout_ms, u16 reg,
				   u8 value, u8 mask, u32 delay_ms)
{
	VL53L1_Error status;
	u8 result;
	int ret;

	ret = read_poll_timeout(VL53L1_RdByte, status,
				status || (result & mask) == value,
				delay_ms * USEC_PER_MSEC,
				timeout_ms * USEC_PER_MSEC, false,
				dev, reg, &result);
	if (ret == -ETIMEDOUT)
		return VL53L1_ERROR_TIME_OUT;

	return status;
}
