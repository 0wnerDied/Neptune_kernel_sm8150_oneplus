// SPDX-License-Identifier: GPL-2.0-only
#include <linux/compat.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/init.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/ioctl.h>
#include <linux/limits.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/timekeeping.h>
#include <linux/uaccess.h>
#include <linux/oneplus/sm8150.h>

#include "stmvl53l1.h"
#include "vl53l1_api.h"
#include "vl53l1_register_map.h"

#define STMVL53L1_MODEL_ID		0xea
#define STMVL53L1_TIMING_BUDGET_US	30000
#define STMVL53L1_DEFAULT_POLL_DELAY_MS	30
#define STMVL53L1_SAMPLE_TIMEOUT_MS	1000
#define STMVL53L1_INPUT_NAME		"STM VL53L1 proximity sensor"

enum stmvl53l1_param_name {
	STMVL53L1_XTALKENABLE_PAR = 2,
	STMVL53L1_DEVICEMODE_PAR = 6,
	STMVL53L1_POLLDELAY_PAR = 10,
	STMVL53L1_TIMINGBUDGET_PAR = 11,
	STMVL53L1_DISTANCEMODE_PAR = 12,
	STMVL53L1_OUTPUTMODE_PAR = 13,
	STMVL53L1_FORCEDEVICEONEN_PAR = 14,
	STMVL53L1_LASTERROR_PAR = 15,
	STMVL53L1_OFFSETCORRECTIONMODE_PAR = 16,
	STMVL53L1_OPTICALCENTER_PAR = 17,
	STMVL53L1_DMAXREFLECTANCE_PAR = 18,
	STMVL53L1_DMAXMODE_PAR = 19,
	STMVL53L1_SMUDGECORRECTIONMODE_PAR = 21,
	STMVL53L1_ISXTALKVALUECHANGED_PAR = 22,
};

struct stmvl53l1_param {
	u32 is_read;
	u32 name;
	s32 value;
	s32 value2;
	s32 status;
};

struct stmvl53l1_roi_t {
	s32 is_read;
	struct {
		u8 NumberOfRoi;
		VL53L1_UserRoi_t UserRois[1];
	} roi_cfg;
};

struct stmvl53l1_roi_full {
	s32 is_read;
	VL53L1_RoiConfig_t roi_cfg;
};

struct stmvl53l1_calibration {
	s32 is_read;
	VL53L1_CalibrationData_t data;
};

/* Both Android ABIs use these fixed-width ST layouts. */
#define STMVL53L1_START		_IO('p', 0x01)
#define STMVL53L1_STOP		_IO('p', 0x05)
#define STMVL53L1_PARAM		_IOWR('p', 0x0d, struct stmvl53l1_param)
#define STMVL53L1_ROI		_IOWR('p', 0x0e, struct stmvl53l1_roi_t)
#define STMVL53L1_SINGLE		_IOWR('p', 0x10, VL53L1_RangingMeasurementData_t)
#define STMVL53L1_MULTI		_IOR('p', 0x11, VL53L1_MultiRangingData_t)
#define STMVL53L1_CALIBRATION	_IOWR('p', 0x12, struct stmvl53l1_calibration)

static_assert(sizeof(struct stmvl53l1_param) == 20);
static_assert(sizeof(struct stmvl53l1_roi_t) == 12);
static_assert(offsetof(struct stmvl53l1_roi_full, roi_cfg.UserRois[0]) == 5);
static_assert(sizeof(VL53L1_RangingMeasurementData_t) == 28);
static_assert(sizeof(VL53L1_MultiRangingData_t) == 112);
static_assert(sizeof(struct stmvl53l1_calibration) == 376);

static const VL53L1_RoiConfig_t stmvl53l1_default_roi = {
	.NumberOfRoi = 4,
	.UserRois = {
		{ .TopLeftX = 0, .TopLeftY = 15, .BotRightX = 7, .BotRightY = 8 },
		{ .TopLeftX = 8, .TopLeftY = 15, .BotRightX = 15, .BotRightY = 8 },
		{ .TopLeftX = 0, .TopLeftY = 7, .BotRightX = 7, .BotRightY = 0 },
		{ .TopLeftX = 8, .TopLeftY = 7, .BotRightX = 15, .BotRightY = 0 },
	},
};

struct stmvl53l1_file {
	struct stmvl53l1 *data;
	u32 sequence;
};

static int stmvl53l1_check_status(struct stmvl53l1 *data, VL53L1_Error status)
{
	if (!status)
		return 0;

	data->last_error = status;
	return -EIO;
}

static bool stmvl53l1_histogram_mode(VL53L1_PresetModes mode)
{
	return mode == VL53L1_PRESETMODE_RANGING ||
	       mode == VL53L1_PRESETMODE_MULTIZONES_SCANNING;
}

static int stmvl53l1_power_off(struct stmvl53l1 *data)
{
	int ret, enable_ret, vdd_ret = 0;

	ret = gpiod_set_value_cansleep(data->reset, 1);
	enable_ret = gpiod_set_value_cansleep(data->enable, 0);
	if (data->vdd_enabled) {
		vdd_ret = regulator_disable(data->vdd);
		if (!vdd_ret)
			data->vdd_enabled = false;
	}
	data->powered_on = false;

	return ret ?: enable_ret ?: vdd_ret;
}

static void stmvl53l1_power_off_action(void *priv)
{
	stmvl53l1_power_off(priv);
}

static int stmvl53l1_power_on(struct stmvl53l1 *data)
{
	VL53L1_Error status;
	u8 model;
	int ret;

	if (data->powered_on)
		return 0;

	ret = gpiod_set_value_cansleep(data->reset, 1);
	if (ret)
		goto power_off;

	if (!data->vdd_enabled) {
		ret = regulator_enable(data->vdd);
		if (ret)
			return ret;
		data->vdd_enabled = true;
	}

	ret = gpiod_set_value_cansleep(data->enable, 1);
	if (ret)
		goto power_off;

	fsleep(1000);
	ret = gpiod_set_value_cansleep(data->reset, 0);
	if (ret)
		goto power_off;

	status = VL53L1_WaitDeviceBooted(&data->sensor);
	if (status) {
		ret = stmvl53l1_check_status(data, status);
		goto power_off;
	}

	status = VL53L1_RdByte(&data->sensor, VL53L1_IDENTIFICATION__MODEL_ID, &model);
	if (status) {
		ret = stmvl53l1_check_status(data, status);
		goto power_off;
	}
	if (model != STMVL53L1_MODEL_ID) {
		ret = -ENODEV;
		goto power_off;
	}

	status = VL53L1_DataInit(&data->sensor);
	if (status) {
		ret = stmvl53l1_check_status(data, status);
		goto power_off;
	}

	data->powered_on = true;
	return 0;

power_off:
	stmvl53l1_power_off(data);
	return ret;
}

static int stmvl53l1_configure(struct stmvl53l1 *data)
{
	VL53L1_DEV sensor = &data->sensor;
	VL53L1_Error status;

	status = VL53L1_StaticInit(sensor);
	if (status)
		return stmvl53l1_check_status(data, status);

	if (data->calibration.struct_version) {
		status = VL53L1_SetCalibrationData(sensor, &data->calibration);
		if (status)
			return stmvl53l1_check_status(data, status);
	}

	status = VL53L1_SetPresetMode(sensor, data->mode);
	if (!status)
		status = VL53L1_SetXTalkCompensationEnable(sensor, data->xtalk_enable);
	if (!status)
		status = VL53L1_SetDistanceMode(sensor, data->distance_mode);
	if (!status)
		status = VL53L1_SetOutputMode(sensor, data->output_mode);
	if (!status)
		status = VL53L1_SetMeasurementTimingBudgetMicroSeconds(sensor,
								       data->timing_budget_us);
	if (!status)
		status = VL53L1_SetOffsetCorrectionMode(sensor, data->offset_correction_mode);
	if (!status)
		status = VL53L1_SetDmaxReflectance(sensor, data->dmax_reflectance);
	if (!status)
		status = VL53L1_SetDmaxMode(sensor, data->dmax_mode);
	if (!status)
		status = VL53L1_SmudgeCorrectionEnable(sensor, data->smudge_correction_mode);
	if (!status && (data->custom_roi ||
			data->mode == VL53L1_PRESETMODE_MULTIZONES_SCANNING))
		status = VL53L1_SetROI(sensor, &data->roi);

	return stmvl53l1_check_status(data, status);
}

static int stmvl53l1_start(struct stmvl53l1 *data, struct file *file)
{
	int ret;

	if (data->state == STMVL53L1_RANGING) {
		if (file && !data->owner && data->input_enabled) {
			data->owner = file;
			return 0;
		}
		return -EBUSY;
	}
	if (data->state != STMVL53L1_IDLE)
		return -ENODEV;

	ret = stmvl53l1_power_on(data);
	if (ret)
		return ret;

	ret = stmvl53l1_configure(data);
	if (ret)
		goto power_off;

	enable_irq(data->irq);
	ret = stmvl53l1_check_status(data, VL53L1_StartMeasurement(&data->sensor));
	if (ret) {
		disable_irq_nosync(data->irq);
		goto power_off;
	}

	data->owner = file;
	data->started = ktime_get();
	data->first_sample = true;
	data->sample_ready = false;
	data->xtalk_changed = false;
	data->state = STMVL53L1_RANGING;
	return 0;

power_off:
	stmvl53l1_power_off(data);
	return ret;
}

static int stmvl53l1_stop_hw(struct stmvl53l1 *data)
{
	int ret, power_ret = 0;

	if (data->state != STMVL53L1_RANGING)
		return data->state == STMVL53L1_IDLE ? -EBUSY : -ENODEV;

	disable_irq_nosync(data->irq);
	ret = stmvl53l1_check_status(data, VL53L1_StopMeasurement(&data->sensor));
	if (!data->force_device_on || ret)
		power_ret = stmvl53l1_power_off(data);
	data->owner = NULL;
	data->input_enabled = false;
	data->state = STMVL53L1_IDLE;
	data->generation++;
	wake_up_interruptible_all(&data->wait);

	return ret ?: power_ret;
}

static int stmvl53l1_ioctl_stop(struct stmvl53l1 *data)
{
	if (data->state != STMVL53L1_RANGING)
		return data->state == STMVL53L1_IDLE ? -EBUSY : -ENODEV;

	data->owner = NULL;
	if (data->input_enabled)
		return 0;

	return stmvl53l1_stop_hw(data);
}

static void stmvl53l1_input_flush_locked(struct stmvl53l1 *data)
{
	while (data->flush_todo) {
		data->flush_count++;
		input_report_abs(data->input, ABS_GAS, (int)data->flush_count);
		input_sync(data->input);
		data->flush_todo--;
	}
}

static void stmvl53l1_input_unclog(struct input_dev *input)
{
	static const unsigned int axes[] = {
		ABS_HAT0X, ABS_HAT0Y, ABS_HAT1X, ABS_HAT1Y,
		ABS_HAT2X, ABS_HAT2Y, ABS_HAT3X, ABS_HAT3Y,
		ABS_WHEEL, ABS_BRAKE, ABS_GAS, ABS_TILT_X,
		ABS_TILT_Y, ABS_TOOL_WIDTH, ABS_DISTANCE,
		ABS_THROTTLE, ABS_RUDDER, ABS_MISC, ABS_VOLUME,
	};
	size_t i;

	for (i = 0; i < ARRAY_SIZE(axes); i++)
		input_report_abs(input, axes[i], -1);
	input_sync(input);
}

static void stmvl53l1_input_report_single(struct stmvl53l1 *data,
					  const VL53L1_RangingMeasurementData_t *meas)
{
	struct input_dev *input = data->input;
	FixPoint1616_t limit_current;
	int dist_cm;

	dist_cm = clamp_t(int, (meas->RangeMilliMeter + 5) / 10, 0, 0xff);
	input_report_abs(input, ABS_DISTANCE, dist_cm);
	input_report_abs(input, ABS_HAT0X, (int)(meas->TimeStamp / 1000));
	input_report_abs(input, ABS_HAT0Y, (int)((meas->TimeStamp % 1000) * 1000));
	input_report_abs(input, ABS_HAT1X, meas->RangeMilliMeter);
	input_report_abs(input, ABS_HAT1Y, meas->RangeStatus);
	input_report_abs(input, ABS_HAT2X, (int)meas->SignalRateRtnMegaCps);
	input_report_abs(input, ABS_HAT2Y, (int)meas->AmbientRateRtnMegaCps);
	input_report_abs(input, ABS_HAT3X, (int)meas->SigmaMilliMeter);
	if (!VL53L1_GetLimitCheckCurrent(&data->sensor,
					 VL53L1_CHECKENABLE_SIGMA_FINAL_RANGE,
					 &limit_current))
		input_report_abs(input, ABS_WHEEL, (int)limit_current);
	input_report_abs(input, ABS_TILT_Y, meas->EffectiveSpadRtnCount);
	input_report_abs(input, ABS_TOOL_WIDTH, meas->RangeQualityLevel);
	input_sync(input);
}

static void stmvl53l1_input_report_multi(struct stmvl53l1 *data,
					 const VL53L1_MultiRangingData_t *mmeas)
{
	const VL53L1_TargetRangeData_t *obj0 = &mmeas->RangeData[0];
	const VL53L1_TargetRangeData_t *obj1 = &mmeas->RangeData[1];
	const VL53L1_CalibrationData_t *cal;
	struct input_dev *input = data->input;
	struct timespec64 ts;
	u32 tilt_x;
	u32 xtalk;

	ktime_get_real_ts64(&ts);
	cal = data->calibration.struct_version ? &data->calibration :
						 &data->factory_calibration;
	xtalk = cal->customer.algo__crosstalk_compensation_plane_offset_kcps;
	tilt_x = ((u32)mmeas->HasXtalkValueChanged << 16) |
		 ((u32)mmeas->StreamCount << 8) |
		 (((u32)mmeas->NumberOfObjectsFound & 0x3) << 6) |
		 (((u32)mmeas->RoiNumber & 0xf) << 2) |
		 ((u32)mmeas->RoiStatus & 0x3);

	input_report_abs(input, ABS_HAT0X, (int)ts.tv_sec);
	input_report_abs(input, ABS_HAT0Y, (int)(ts.tv_nsec / NSEC_PER_USEC));

	if (!mmeas->NumberOfObjectsFound) {
		input_report_abs(input, ABS_TILT_X, (int)tilt_x);
		input_report_abs(input, ABS_TILT_Y, mmeas->DmaxMilliMeter);
		input_report_abs(input, ABS_TOOL_WIDTH, (int)xtalk);
		input_sync(input);
		return;
	}

	input_report_abs(input, ABS_HAT1X,
			 (int)(((u32)(u16)obj0->RangeMilliMeter << 16) |
			       ((u32)obj0->SigmaMilliMeter >> 16)));
	input_report_abs(input, ABS_HAT1Y,
			 (int)(((u32)(u16)obj0->RangeMinMilliMeter << 16) |
			       (u16)obj0->RangeMaxMilliMeter));

	if (mmeas->NumberOfObjectsFound > 1) {
		input_report_abs(input, ABS_HAT2X,
				 (int)(((u32)(u16)obj1->RangeMilliMeter << 16) |
				       ((u32)obj1->SigmaMilliMeter >> 16)));
		input_report_abs(input, ABS_HAT2Y,
				 (int)(((u32)(u16)obj1->RangeMinMilliMeter << 16) |
				       (u16)obj1->RangeMaxMilliMeter));
	}

	input_report_abs(input, ABS_HAT3X, (int)obj0->SignalRateRtnMegaCps);
	if (mmeas->NumberOfObjectsFound > 1)
		input_report_abs(input, ABS_HAT3Y, (int)obj1->SignalRateRtnMegaCps);

	input_report_abs(input, ABS_WHEEL, (int)obj0->AmbientRateRtnMegaCps);
	input_report_abs(input, ABS_BRAKE,
			 (int)(((u32)mmeas->EffectiveSpadRtnCount << 16) |
			       ((u32)obj1->RangeStatus << 8) |
			       obj0->RangeStatus));
	input_report_abs(input, ABS_TILT_X, (int)tilt_x);
	input_report_abs(input, ABS_TILT_Y, mmeas->DmaxMilliMeter);
	input_report_abs(input, ABS_TOOL_WIDTH, (int)xtalk);
	input_sync(input);
}

static void stmvl53l1_input_report_sample(struct stmvl53l1 *data,
					  const union stmvl53l1_sample *sample)
{
	if (!data->input)
		return;

	if (stmvl53l1_histogram_mode(data->mode))
		stmvl53l1_input_report_multi(data, &sample->multi);
	else
		stmvl53l1_input_report_single(data, &sample->single);

	stmvl53l1_input_flush_locked(data);
}

static ssize_t enable_ps_sensor_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct stmvl53l1 *data = dev_get_drvdata(dev);

	guard(mutex)(&data->lock);
	return sysfs_emit(buf, "%u\n", data->input_enabled ? 1U : 0U);
}

static ssize_t enable_ps_sensor_store(struct device *dev,
				      struct device_attribute *attr,
				      const char *buf, size_t count)
{
	struct stmvl53l1 *data = dev_get_drvdata(dev);
	unsigned long val;
	int ret;

	ret = kstrtoul(buf, 10, &val);
	if (ret)
		return ret;

	guard(mutex)(&data->lock);
	if (data->state == STMVL53L1_REMOVED)
		return -ENODEV;

	if (val == 1) {
		if (data->input_enabled)
			return count;
		if (data->state == STMVL53L1_IDLE) {
			ret = stmvl53l1_start(data, NULL);
			if (ret)
				return ret;
		} else if (data->state != STMVL53L1_RANGING) {
			return -EBUSY;
		}
		data->input_enabled = true;
		stmvl53l1_input_flush_locked(data);
	} else if (val == 0) {
		if (!data->input_enabled)
			return count;
		data->input_enabled = false;
		if (data->state == STMVL53L1_RANGING && !data->owner) {
			ret = stmvl53l1_stop_hw(data);
			if (ret)
				return ret;
		}
	} else {
		stmvl53l1_input_unclog(data->input);
	}

	return count;
}
static DEVICE_ATTR(enable_ps_sensor, 0664,
		   enable_ps_sensor_show, enable_ps_sensor_store);

static ssize_t stmvl53l1_poll_delay_show(struct device *dev,
					 struct device_attribute *attr, char *buf)
{
	struct stmvl53l1 *data = dev_get_drvdata(dev);

	guard(mutex)(&data->lock);
	return sysfs_emit(buf, "%u\n", data->poll_delay_ms);
}

static ssize_t stmvl53l1_poll_delay_store(struct device *dev,
					  struct device_attribute *attr,
					  const char *buf, size_t count)
{
	struct stmvl53l1 *data = dev_get_drvdata(dev);
	int delay;
	int ret;

	ret = kstrtoint(buf, 10, &delay);
	if (ret)
		return ret;
	if (delay <= 0)
		return -EINVAL;

	guard(mutex)(&data->lock);
	if (data->state == STMVL53L1_REMOVED)
		return -ENODEV;

	data->poll_delay_ms = delay;
	return count;
}

static DEVICE_ATTR(set_delay_ms, 0664,
		   stmvl53l1_poll_delay_show, stmvl53l1_poll_delay_store);
static DEVICE_ATTR(pollrate_ms, 0664,
		   stmvl53l1_poll_delay_show, stmvl53l1_poll_delay_store);

static ssize_t do_flush_show(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	struct stmvl53l1 *data = dev_get_drvdata(dev);

	guard(mutex)(&data->lock);
	return sysfs_emit(buf, "%u\n", data->flush_count);
}

static ssize_t do_flush_store(struct device *dev,
			      struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct stmvl53l1 *data = dev_get_drvdata(dev);

	guard(mutex)(&data->lock);
	if (data->state == STMVL53L1_REMOVED)
		return -ENODEV;

	data->flush_todo++;
	if (!data->input_enabled)
		stmvl53l1_input_flush_locked(data);

	return count;
}
static DEVICE_ATTR(do_flush, 0664, do_flush_show, do_flush_store);

static struct attribute *stmvl53l1_input_attrs[] = {
	&dev_attr_enable_ps_sensor.attr,
	&dev_attr_set_delay_ms.attr,
	&dev_attr_pollrate_ms.attr,
	&dev_attr_do_flush.attr,
	NULL,
};
ATTRIBUTE_GROUPS(stmvl53l1_input);

static int stmvl53l1_input_register(struct device *dev, struct stmvl53l1 *data)
{
	static const unsigned int abs_axes[] = {
		ABS_HAT0X, ABS_HAT0Y, ABS_HAT1X, ABS_HAT1Y,
		ABS_HAT2X, ABS_HAT2Y, ABS_HAT3X, ABS_HAT3Y,
		ABS_WHEEL, ABS_BRAKE, ABS_GAS, ABS_TILT_X,
		ABS_TILT_Y, ABS_TOOL_WIDTH, ABS_THROTTLE,
		ABS_RUDDER, ABS_MISC, ABS_VOLUME,
	};
	bool oneplus = oneplus_op7_pro_machine();
	struct input_dev *input;
	size_t i;

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;

	input->name = STMVL53L1_INPUT_NAME;
	if (!oneplus)
		input->id.bustype = BUS_I2C;
	input->dev.groups = stmvl53l1_input_groups;
	input_set_drvdata(input, data);

	input_set_abs_params(input, ABS_DISTANCE, 0, 0xff, 0, 0);
	/* The stock sensor packs unsigned 32-bit samples in auxiliary axes. */
	for (i = 0; i < ARRAY_SIZE(abs_axes); i++)
		input_set_abs_params(input, abs_axes[i], oneplus ? 0 : S32_MIN,
				     oneplus ? -1 : S32_MAX, 0, 0);

	data->input = input;
	return input_register_device(input);
}

static irqreturn_t stmvl53l1_interrupt(int irq, void *priv)
{
	struct stmvl53l1 *data = priv;
	VL53L1_DEV sensor = &data->sensor;
	VL53L1_Error status;
	u32 timestamp;
	u8 ready;

	guard(mutex)(&data->lock);
	if (data->state != STMVL53L1_RANGING)
		return IRQ_HANDLED;

	status = VL53L1_GetMeasurementDataReady(sensor, &ready);
	if (status)
		goto stop;
	if (!ready)
		return IRQ_HANDLED;

	if (data->first_sample) {
		data->first_sample = false;
		if (VL53L1_ClearInterruptAndStartMeasurement(sensor))
			goto stop;
		return IRQ_HANDLED;
	}

	timestamp = ktime_ms_delta(ktime_get(), data->started);
	memset(&data->sample, 0, sizeof(data->sample));
	if (stmvl53l1_histogram_mode(data->mode)) {
		status = VL53L1_GetMultiRangingData(sensor, &data->sample.multi);
		data->sample.multi.TimeStamp = timestamp;
		if (!status && data->sample.multi.HasXtalkValueChanged)
			data->xtalk_changed = true;
		if (data->sample.multi.RoiStatus == VL53L1_ROISTATUS_NOT_VALID ||
		    !data->sample.multi.NumberOfObjectsFound)
			data->sample.multi.RangeData[0].RangeStatus = VL53L1_RANGESTATUS_NONE;
	} else {
		status = VL53L1_GetRangingMeasurementData(sensor, &data->sample.single);
		data->sample.single.TimeStamp = timestamp;
	}

	if (VL53L1_ClearInterruptAndStartMeasurement(sensor))
		goto stop;

	data->sample_error = stmvl53l1_check_status(data, status);
	data->sample_ready = true;
	data->sequence++;
	if (!status && data->input_enabled)
		stmvl53l1_input_report_sample(data, &data->sample);
	wake_up_interruptible_all(&data->wait);
	return IRQ_HANDLED;

stop:
	dev_err_ratelimited(data->misc.parent, "ranging transfer failed\n");
	stmvl53l1_stop_hw(data);
	return IRQ_HANDLED;
}

static int stmvl53l1_get_sample(struct stmvl53l1_file *reader, bool multi,
				void __user *user)
{
	struct stmvl53l1 *data = reader->data;
	long remaining = msecs_to_jiffies(STMVL53L1_SAMPLE_TIMEOUT_MS);
	u32 generation = READ_ONCE(data->generation);

	for (;;) {
		mutex_lock(&data->lock);
		if (data->state != STMVL53L1_RANGING || generation != data->generation) {
			mutex_unlock(&data->lock);
			return -ENODEV;
		}
		if (multi != stmvl53l1_histogram_mode(data->mode)) {
			mutex_unlock(&data->lock);
			return -EINVAL;
		}
		if (data->sample_ready && reader->sequence != data->sequence) {
			int ret = data->sample_error;

			reader->sequence = data->sequence;
			if (!ret && copy_to_user(user, &data->sample,
						 multi ? sizeof(data->sample.multi) :
							 sizeof(data->sample.single)))
				ret = -EFAULT;
			mutex_unlock(&data->lock);
			return ret;
		}
		mutex_unlock(&data->lock);

		remaining = wait_event_interruptible_timeout(data->wait,
			READ_ONCE(data->state) != STMVL53L1_RANGING ||
			READ_ONCE(data->generation) != generation ||
			(READ_ONCE(data->sample_ready) &&
			 READ_ONCE(data->sequence) != READ_ONCE(reader->sequence)),
			remaining);
		if (remaining <= 0)
			return remaining ?: -ETIMEDOUT;
	}
}

static int stmvl53l1_parameter_get(struct stmvl53l1 *data,
				   struct stmvl53l1_param *param)
{
	param->value2 = 0;
	param->status = 0;

	switch (param->name) {
	case STMVL53L1_XTALKENABLE_PAR:
		param->value = data->xtalk_enable;
		return 0;
	case STMVL53L1_DEVICEMODE_PAR:
		param->value = data->mode;
		return 0;
	case STMVL53L1_POLLDELAY_PAR:
		param->value = data->poll_delay_ms;
		return 0;
	case STMVL53L1_TIMINGBUDGET_PAR:
		param->value = data->timing_budget_us;
		return 0;
	case STMVL53L1_DISTANCEMODE_PAR:
		param->value = data->distance_mode;
		return 0;
	case STMVL53L1_OUTPUTMODE_PAR:
		param->value = data->output_mode;
		return 0;
	case STMVL53L1_FORCEDEVICEONEN_PAR:
		param->value = data->force_device_on;
		return 0;
	case STMVL53L1_LASTERROR_PAR:
		param->value = data->last_error;
		return 0;
	case STMVL53L1_OFFSETCORRECTIONMODE_PAR:
		param->value = data->offset_correction_mode;
		return 0;
	case STMVL53L1_OPTICALCENTER_PAR:
		param->value = data->optical_center_x;
		param->value2 = data->optical_center_y;
		return 0;
	case STMVL53L1_DMAXREFLECTANCE_PAR:
		param->value = data->dmax_reflectance;
		return 0;
	case STMVL53L1_DMAXMODE_PAR:
		param->value = data->dmax_mode;
		return 0;
	case STMVL53L1_SMUDGECORRECTIONMODE_PAR:
		param->value = data->smudge_correction_mode;
		return 0;
	case STMVL53L1_ISXTALKVALUECHANGED_PAR:
		param->value = data->xtalk_changed;
		return 0;
	default:
		return -EINVAL;
	}
}

static int stmvl53l1_parameter_set(struct stmvl53l1 *data,
				   const struct stmvl53l1_param *param)
{
	bool ranging = data->state == STMVL53L1_RANGING;
	int ret;

	switch (param->name) {
	case STMVL53L1_XTALKENABLE_PAR:
		if (ranging)
			return -EBUSY;
		if (param->value != 0 && param->value != 1)
			return -EINVAL;
		data->xtalk_enable = param->value;
		return 0;
	case STMVL53L1_DEVICEMODE_PAR:
		if (ranging)
			return -EBUSY;
		switch (param->value) {
		case VL53L1_PRESETMODE_RANGING:
		case VL53L1_PRESETMODE_MULTIZONES_SCANNING:
		case VL53L1_PRESETMODE_AUTONOMOUS:
		case VL53L1_PRESETMODE_LITE_RANGING:
		case VL53L1_PRESETMODE_LOWPOWER_AUTONOMOUS:
			data->mode = param->value;
			return 0;
		default:
			return -EINVAL;
		}
	case STMVL53L1_POLLDELAY_PAR:
		if (param->value <= 0)
			return -EINVAL;
		data->poll_delay_ms = param->value;
		return 0;
	case STMVL53L1_TIMINGBUDGET_PAR:
		if (param->value <= 0)
			return -EINVAL;
		if (ranging) {
			ret = stmvl53l1_check_status(data,
				VL53L1_SetMeasurementTimingBudgetMicroSeconds(&data->sensor,
									      param->value));
			if (ret)
				return ret;
		}
		data->timing_budget_us = param->value;
		return 0;
	case STMVL53L1_DISTANCEMODE_PAR:
		if (ranging)
			return -EBUSY;
		switch (param->value) {
		case VL53L1_DISTANCEMODE_SHORT:
		case VL53L1_DISTANCEMODE_MEDIUM:
		case VL53L1_DISTANCEMODE_LONG:
			data->distance_mode = param->value;
			return 0;
		default:
			return -EINVAL;
		}
	case STMVL53L1_OUTPUTMODE_PAR:
		if (ranging)
			return -EBUSY;
		switch (param->value) {
		case VL53L1_OUTPUTMODE_NEAREST:
		case VL53L1_OUTPUTMODE_STRONGEST:
			data->output_mode = param->value;
			return 0;
		default:
			return -EINVAL;
		}
	case STMVL53L1_FORCEDEVICEONEN_PAR:
		if (param->value != 0 && param->value != 1)
			return -EINVAL;
		if (data->state == STMVL53L1_IDLE) {
			ret = param->value ? stmvl53l1_power_on(data) :
					     stmvl53l1_power_off(data);
			if (ret)
				return ret;
		}
		data->force_device_on = param->value;
		return 0;
	case STMVL53L1_OFFSETCORRECTIONMODE_PAR:
		if (ranging)
			return -EBUSY;
		switch (param->value) {
		case VL53L1_OFFSETCORRECTIONMODE_STANDARD:
		case VL53L1_OFFSETCORRECTIONMODE_PERZONE:
			data->offset_correction_mode = param->value;
			return 0;
		default:
			return -EINVAL;
		}
	case STMVL53L1_DMAXREFLECTANCE_PAR:
		if (ranging)
			return -EBUSY;
		if ((u32)param->value > 100U * 65536U)
			return -EINVAL;
		data->dmax_reflectance = param->value;
		return 0;
	case STMVL53L1_DMAXMODE_PAR:
		if (ranging)
			return -EBUSY;
		switch (param->value) {
		case VL53L1_DMAXMODE_FMT_CAL_DATA:
		case VL53L1_DMAXMODE_CUSTCAL_DATA:
		case VL53L1_DMAXMODE_PER_ZONE_CAL_DATA:
			data->dmax_mode = param->value;
			return 0;
		default:
			return -EINVAL;
		}
	case STMVL53L1_SMUDGECORRECTIONMODE_PAR:
		if (ranging)
			return -EBUSY;
		switch (param->value) {
		case VL53L1_SMUDGE_CORRECTION_NONE:
		case VL53L1_SMUDGE_CORRECTION_CONTINUOUS:
		case VL53L1_SMUDGE_CORRECTION_SINGLE:
		case VL53L1_SMUDGE_CORRECTION_DEBUG:
			data->smudge_correction_mode = param->value;
			return 0;
		default:
			return -EINVAL;
		}
	case STMVL53L1_LASTERROR_PAR:
	case STMVL53L1_OPTICALCENTER_PAR:
	case STMVL53L1_ISXTALKVALUECHANGED_PAR:
	default:
		return -EINVAL;
	}
}

static int stmvl53l1_parameter(struct stmvl53l1 *data, void __user *user)
{
	struct stmvl53l1_param param;
	int ret;

	if (copy_from_user(&param, user, sizeof(param)))
		return -EFAULT;
	if (param.is_read > 1)
		return -EINVAL;

	scoped_guard(mutex, &data->lock) {
		if (data->state == STMVL53L1_REMOVED)
			return -ENODEV;
		ret = param.is_read ? stmvl53l1_parameter_get(data, &param) :
				      stmvl53l1_parameter_set(data, &param);
		if (ret)
			return ret;
	}

	if (param.is_read && copy_to_user(user, &param, sizeof(param)))
		return -EFAULT;

	return 0;
}

static int stmvl53l1_roi(struct stmvl53l1 *data, void __user *user)
{
	struct stmvl53l1_roi_full __user *uarg = user;
	struct stmvl53l1_roi_full req = {};
	VL53L1_RoiConfig_t roi;
	u8 count;

	if (copy_from_user(&req, uarg,
			   offsetof(struct stmvl53l1_roi_full, roi_cfg.UserRois[0])))
		return -EFAULT;

	if (req.is_read != 0 && req.is_read != 1)
		return -EINVAL;

	count = req.roi_cfg.NumberOfRoi;
	if (!req.is_read) {
		if (count > VL53L1_MAX_USER_ZONES)
			return -EINVAL;
		if (count &&
		    copy_from_user(req.roi_cfg.UserRois, uarg->roi_cfg.UserRois,
				   count * sizeof(req.roi_cfg.UserRois[0])))
			return -EFAULT;
	}

	scoped_guard(mutex, &data->lock) {
		if (data->state == STMVL53L1_REMOVED)
			return -ENODEV;
		if (req.is_read) {
			roi = data->roi;
		} else {
			if (data->state == STMVL53L1_RANGING)
				return -EBUSY;
			if (!count) {
				data->roi = stmvl53l1_default_roi;
				data->custom_roi = false;
			} else {
				data->roi = req.roi_cfg;
				data->custom_roi = true;
			}
			return 0;
		}
	}

	count = min_t(u8, roi.NumberOfRoi, VL53L1_MAX_USER_ZONES);
	if (copy_to_user(&uarg->roi_cfg, &roi,
			 offsetof(VL53L1_RoiConfig_t, UserRois[count])))
		return -EFAULT;

	return 0;
}

static int stmvl53l1_calibrate(struct stmvl53l1 *data, void __user *user)
{
	struct stmvl53l1_calibration __user *arg = user;
	VL53L1_CalibrationData_t *cal __free(kfree) = NULL;
	s32 is_read;

	if (get_user(is_read, &arg->is_read))
		return -EFAULT;
	if (is_read != 0 && is_read != 1)
		return -EINVAL;
	if (!is_read) {
		cal = memdup_user(&arg->data, sizeof(*cal));
		if (IS_ERR(cal))
			return PTR_ERR(cal);
	}

	guard(mutex)(&data->lock);
	if (data->state == STMVL53L1_REMOVED)
		return -ENODEV;
	if (is_read) {
		const VL53L1_CalibrationData_t *src =
			data->calibration.struct_version ?
			&data->calibration : &data->factory_calibration;

		return copy_to_user(&arg->data, src, sizeof(*src)) ? -EFAULT : 0;
	}

	if (data->state == STMVL53L1_RANGING)
		return -EBUSY;
	/* The HAL sends an empty blob when the persist file is absent. */
	if (cal->struct_version != VL53L1_CALIBRATION_DATA_STRUCT_VERSION &&
	    memchr_inv(cal, 0, sizeof(*cal)))
		return -EINVAL;
	data->calibration = *cal;
	return 0;
}

static long stmvl53l1_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct stmvl53l1_file *reader = file->private_data;
	struct stmvl53l1 *data = reader->data;
	void __user *user = (void __user *)arg;

	switch (cmd) {
	case STMVL53L1_START:
	case STMVL53L1_STOP: {
		guard(mutex)(&data->lock);
		return cmd == STMVL53L1_START ? stmvl53l1_start(data, file) :
					      stmvl53l1_ioctl_stop(data);
	}
	case STMVL53L1_PARAM:
		return stmvl53l1_parameter(data, user);
	case STMVL53L1_ROI:
		return stmvl53l1_roi(data, user);
	case STMVL53L1_SINGLE:
		return stmvl53l1_get_sample(reader, false, user);
	case STMVL53L1_MULTI:
		return stmvl53l1_get_sample(reader, true, user);
	case STMVL53L1_CALIBRATION:
		return stmvl53l1_calibrate(data, user);
	default:
		return -ENOTTY;
	}
}

static void stmvl53l1_free(struct kref *ref)
{
	struct stmvl53l1 *data = container_of(ref, struct stmvl53l1, ref);

	kfree(data);
}

static int stmvl53l1_open(struct inode *inode, struct file *file)
{
	struct miscdevice *misc = file->private_data;
	struct stmvl53l1 *data = container_of(misc, struct stmvl53l1, misc);
	struct stmvl53l1_file *reader;

	reader = kzalloc_obj(*reader);
	if (!reader)
		return -ENOMEM;

	kref_get(&data->ref);
	reader->data = data;
	file->private_data = reader;
	return nonseekable_open(inode, file);
}

static int stmvl53l1_release(struct inode *inode, struct file *file)
{
	struct stmvl53l1_file *reader = file->private_data;
	struct stmvl53l1 *data = reader->data;

	scoped_guard(mutex, &data->lock) {
		if (data->owner == file) {
			data->owner = NULL;
			if (!data->input_enabled && data->state == STMVL53L1_RANGING)
				stmvl53l1_stop_hw(data);
		}
	}

	kref_put(&data->ref, stmvl53l1_free);
	kfree(reader);
	return 0;
}

static const struct file_operations stmvl53l1_fops = {
	.owner = THIS_MODULE,
	.open = stmvl53l1_open,
	.release = stmvl53l1_release,
	.unlocked_ioctl = stmvl53l1_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static void stmvl53l1_put(void *priv)
{
	struct stmvl53l1 *data = priv;

	kref_put(&data->ref, stmvl53l1_free);
}

static int stmvl53l1_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct stmvl53l1 *data;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -EOPNOTSUPP;
	if (client->irq <= 0)
		return dev_err_probe(dev, -EINVAL, "missing data-ready interrupt\n");

	data = kzalloc_obj(*data);
	if (!data)
		return -ENOMEM;

	kref_init(&data->ref);
	ret = devm_add_action_or_reset(dev, stmvl53l1_put, data);
	if (ret)
		return ret;

	mutex_init(&data->lock);
	init_waitqueue_head(&data->wait);
	data->client = client;
	data->irq = client->irq;
	data->mode = VL53L1_PRESETMODE_RANGING;
	data->distance_mode = VL53L1_DISTANCEMODE_LONG;
	data->output_mode = VL53L1_OUTPUTMODE_NEAREST;
	data->offset_correction_mode = VL53L1_OFFSETCORRECTIONMODE_STANDARD;
	data->dmax_mode = VL53L1_DMAXMODE_CUSTCAL_DATA;
	data->smudge_correction_mode = VL53L1_SMUDGE_CORRECTION_NONE;
	data->timing_budget_us = STMVL53L1_TIMING_BUDGET_US;
	data->poll_delay_ms = STMVL53L1_DEFAULT_POLL_DELAY_MS;
	data->roi = stmvl53l1_default_roi;
	data->misc.parent = dev;

	data->vdd = devm_regulator_get_optional(dev, "vdd");
	if (IS_ERR(data->vdd))
		return dev_err_probe(dev, PTR_ERR(data->vdd), "cannot get VDD\n");

	data->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(data->reset))
		return dev_err_probe(dev, PTR_ERR(data->reset), "cannot get XSHUT\n");

	data->enable = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(data->enable))
		return dev_err_probe(dev, PTR_ERR(data->enable), "cannot get power enable\n");

	ret = devm_add_action_or_reset(dev, stmvl53l1_power_off_action, data);
	if (ret)
		return ret;

	ret = stmvl53l1_power_on(data);
	if (ret)
		return dev_err_probe(dev, ret, "sensor initialization failed\n");

	if (VL53L1_GetCalibrationData(&data->sensor, &data->factory_calibration))
		return dev_err_probe(dev, -EIO, "cannot read factory calibration\n");

	if (VL53L1_GetDmaxReflectance(&data->sensor, &data->dmax_reflectance))
		return dev_err_probe(dev, -EIO, "cannot read DMAX reflectance\n");

	if (VL53L1_GetOpticalCenter(&data->sensor, &data->optical_center_x,
				    &data->optical_center_y))
		return dev_err_probe(dev, -EIO, "cannot read optical center\n");

	ret = stmvl53l1_power_off(data);
	if (ret)
		return dev_err_probe(dev, ret, "sensor power-off failed\n");

	ret = devm_request_threaded_irq(dev, data->irq, NULL,
					stmvl53l1_interrupt,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					dev_name(dev), data);
	if (ret)
		return dev_err_probe(dev, ret, "cannot request data-ready interrupt\n");

	i2c_set_clientdata(client, data);
	ret = stmvl53l1_input_register(dev, data);
	if (ret)
		return dev_err_probe(dev, ret, "cannot register input device\n");

	data->misc.minor = MISC_DYNAMIC_MINOR;
	data->misc.name = "stmvl53l1_ranging";
	data->misc.fops = &stmvl53l1_fops;

	return misc_register(&data->misc);
}

static void stmvl53l1_remove(struct i2c_client *client)
{
	struct stmvl53l1 *data = i2c_get_clientdata(client);

	misc_deregister(&data->misc);
	guard(mutex)(&data->lock);
	if (data->state == STMVL53L1_RANGING)
		stmvl53l1_stop_hw(data);
	if (data->powered_on)
		stmvl53l1_power_off(data);
	data->state = STMVL53L1_REMOVED;
}

static int stmvl53l1_suspend(struct device *dev)
{
	struct stmvl53l1 *data = dev_get_drvdata(dev);

	guard(mutex)(&data->lock);
	if (data->state == STMVL53L1_RANGING)
		stmvl53l1_stop_hw(data);
	if (data->powered_on)
		stmvl53l1_power_off(data);
	data->state = STMVL53L1_SUSPENDED;
	return 0;
}

static int stmvl53l1_resume(struct device *dev)
{
	struct stmvl53l1 *data = dev_get_drvdata(dev);

	guard(mutex)(&data->lock);
	data->state = STMVL53L1_IDLE;
	return 0;
}

static void stmvl53l1_shutdown(struct i2c_client *client)
{
	stmvl53l1_suspend(&client->dev);
}

static DEFINE_SIMPLE_DEV_PM_OPS(stmvl53l1_pm_ops, stmvl53l1_suspend,
				stmvl53l1_resume);

static const struct of_device_id stmvl53l1_of_match[] = {
	{ .compatible = "st,stmvl53l1" },
	{ .compatible = "" }
};
MODULE_DEVICE_TABLE(of, stmvl53l1_of_match);

static struct i2c_driver stmvl53l1_driver = {
	.driver = {
		.name = "stmvl53l1",
		.of_match_table = stmvl53l1_of_match,
		.pm = pm_sleep_ptr(&stmvl53l1_pm_ops),
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = stmvl53l1_probe,
	.remove = stmvl53l1_remove,
	.shutdown = stmvl53l1_shutdown,
};

static int __init stmvl53l1_init(void)
{
	int ret;

	ret = stmvl53l1_ipp_init();
	if (ret)
		return ret;

	ret = i2c_add_driver(&stmvl53l1_driver);
	if (ret)
		stmvl53l1_ipp_exit();

	return ret;
}
module_init(stmvl53l1_init);

static void __exit stmvl53l1_exit(void)
{
	i2c_del_driver(&stmvl53l1_driver);
	stmvl53l1_ipp_exit();
}
module_exit(stmvl53l1_exit);

MODULE_DESCRIPTION("STMicroelectronics VL53L1 camera ranging sensor");
MODULE_LICENSE("GPL");
