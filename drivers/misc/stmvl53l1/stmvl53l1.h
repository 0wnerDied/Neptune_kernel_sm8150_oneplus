/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef STMVL53L1_H
#define STMVL53L1_H

#include <linux/input.h>
#include <linux/kref.h>
#include <linux/ktime.h>
#include <linux/miscdevice.h>
#include <linux/mutex.h>
#include <linux/wait.h>

#include "vl53l1_platform.h"

enum stmvl53l1_state {
	STMVL53L1_IDLE,
	STMVL53L1_RANGING,
	STMVL53L1_SUSPENDED,
	STMVL53L1_REMOVED,
};

union stmvl53l1_sample {
	VL53L1_RangingMeasurementData_t single;
	VL53L1_MultiRangingData_t multi;
};

struct stmvl53l1 {
	VL53L1_DevData_t sensor;
	struct regmap *regmap;
	struct regulator *vdd;
	struct gpio_desc *reset;
	struct gpio_desc *enable;
	struct input_dev *input;
	struct miscdevice misc;
	struct mutex lock;
	struct kref ref;
	wait_queue_head_t wait;
	struct file *owner;
	int irq;
	enum stmvl53l1_state state;
	VL53L1_PresetModes mode;
	bool first_sample;
	bool sample_ready;
	bool vdd_enabled;
	bool input_enabled;
	u32 poll_delay_ms;
	u32 flush_todo;
	u32 flush_count;
	u32 generation;
	u32 sequence;
	ktime_t started;
	union stmvl53l1_sample sample;
	int sample_error;
	VL53L1_CalibrationData_t calibration;
	VL53L1_CalibrationData_t factory_calibration;
};

int stmvl53l1_ipp_init(void);
void stmvl53l1_ipp_exit(void);

#endif
