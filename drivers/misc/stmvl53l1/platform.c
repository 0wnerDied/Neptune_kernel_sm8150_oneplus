// SPDX-License-Identifier: GPL-2.0-only
#include <linux/container_of.h>
#include <linux/delay.h>
#include <linux/ktime.h>
#include <linux/regmap.h>

#include "stmvl53l1.h"

VL53L1_Error VL53L1_ReadMulti(VL53L1_DEV dev, u16 reg, u8 *buf, u32 count)
{
	struct stmvl53l1 *data = container_of(dev, struct stmvl53l1, sensor);

	if (regmap_raw_read(data->regmap, reg, buf, count))
		return VL53L1_ERROR_CONTROL_INTERFACE;

	return VL53L1_ERROR_NONE;
}

VL53L1_Error VL53L1_WriteMulti(VL53L1_DEV dev, u16 reg, u8 *buf, u32 count)
{
	struct stmvl53l1 *data = container_of(dev, struct stmvl53l1, sensor);

	if (regmap_raw_write(data->regmap, reg, buf, count))
		return VL53L1_ERROR_CONTROL_INTERFACE;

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
	struct stmvl53l1 *data = container_of(dev, struct stmvl53l1, sensor);
	unsigned int result;
	int ret;

	ret = regmap_read_poll_timeout(data->regmap, reg, result,
				       (result & mask) == value,
				       delay_ms * USEC_PER_MSEC,
				       timeout_ms * USEC_PER_MSEC);
	if (ret == -ETIMEDOUT)
		return VL53L1_ERROR_TIME_OUT;
	if (ret)
		return VL53L1_ERROR_CONTROL_INTERFACE;

	return VL53L1_ERROR_NONE;
}
