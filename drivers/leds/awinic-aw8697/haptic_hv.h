/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _HAPTIC_HV_H_
#define _HAPTIC_HV_H_

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/hrtimer.h>
#include <linux/i2c.h>
#include <linux/jiffies.h>
#include <linux/leds.h>
#include <linux/mutex.h>
#include <linux/workqueue.h>

#define AW_REG_CHIPID				(0x00) /* AW869X/XX */
#define AW8697_CHIPID				(0x97)
#define AW_I2C_NAME				"haptic_hv"
#define AW_READ_CHIPID_RETRIES			(5)
#define AW_SEQUENCER_SIZE			(8)
#define AW_SEQUENCER_LOOP_SIZE			(AW_SEQUENCER_SIZE / 2)
#define AW_I2C_BUF_INIT_SIZE			(513)
#define AW_I2C_BYTE_ONE				(1)
#define AW_I2C_BYTE_TWO				(2)
#define AW_I2C_BYTE_THREE			(3)
#define AW_I2C_BYTE_FOUR			(4)
#define AW_VBAT_REFER				(4200)
#define AW_VBAT_MIN				(3000)
#define AW_VBAT_MAX				(4500)
#define AW_OSC_CALI_ACCURACY			(24)
#define AW_BIT_RESET				(0xAA)
#define AW869X_F0_FORMULA(f0_reg, coeff)	(1000000000 / ((f0_reg) * (coeff)))
#define AW869X_VBAT_FORMULA(vbat_code)		(6100 * (vbat_code) / 256)
#define AW869X_RAM_ADDR_H(base_addr)		((base_addr) >> 8)
#define AW869X_RAM_ADDR_L(base_addr)		((base_addr) & 0x00FF)
#define AW869X_FIFO_AE_ADDR_H(base_addr)	(((base_addr) >> 1) >> 8)
#define AW869X_FIFO_AE_ADDR_L(base_addr)	(((base_addr) >> 1) & 0x00ff)
#define AW869X_FIFO_AF_ADDR_H(base_addr)	(((base_addr) - ((base_addr) >> 2)) >> 8)
#define AW869X_FIFO_AF_ADDR_L(base_addr)	(((base_addr) - ((base_addr) >> 2)) & 0x00ff)
#define aw_err(format, ...) \
	pr_err("[%s][%04d]%s: " format "\n", AW_I2C_NAME, __LINE__, __func__, ##__VA_ARGS__)
#define aw_info(format, ...) \
	pr_debug("[%s][%04d]%s: " format "\n", AW_I2C_NAME, __LINE__, __func__, ##__VA_ARGS__)
#define aw_dbg(format, ...) \
	pr_debug("[%s][%04d]%s: " format "\n", AW_I2C_NAME, __LINE__, __func__, ##__VA_ARGS__)

enum aw_haptic_work_mode {
	AW_STANDBY_MODE,
	AW_RAM_MODE,
	AW_RTP_MODE,
	AW_TRIG_MODE,
	AW_CONT_MODE,
	AW_RAM_LOOP_MODE,
};

enum aw_haptic_bst_mode {
	AW_BST_BYPASS_MODE,
	AW_BST_BOOST_MODE,
};

enum aw_haptic_bst_pc {
	AW_BST_PC_L1,
	AW_BST_PC_L2,
};

enum aw_haptic_cont_vbat_comp_mode {
	AW_CONT_VBAT_SW_COMP_MODE,
	AW_CONT_VBAT_HW_COMP_MODE,
};

enum aw_haptic_pwm_mode {
	AW_PWM_48K,
	AW_PWM_24K,
	AW_PWM_12K,
};

enum aw_haptic_cali_lra {
	AW_WRITE_ZERO,
	AW_F0_CALI_LRA,
	AW_OSC_CALI_LRA,
};

enum aw_haptic_activate_mode {
	AW_HAPTIC_ACTIVATE_RAM_MODE = 0,
	AW_HAPTIC_ACTIVATE_CONT_MODE = 1,
};

struct aw_haptic_dts_info {
	u32 f0_pre;
	u32 f0_coeff;
	u8 f0_cali_percent;
	u8 tset;
	u8 r_spare;
	u8 cont_drv_lvl;
	u8 bstdbg[3];
	u8 bemf_config[4];
	u8 f0_trace_parameter[4];
};

struct aw_haptic {
	struct device *dev;
	struct i2c_client *i2c;
	struct gpio_desc *reset_gpio;
	struct led_classdev vib_dev;
	struct aw_haptic_dts_info info;
	const struct aw_haptic_func *func;

	/* Serializes chip access and mutable playback and firmware state. */
	struct mutex lock;
	/* Serializes reusable I2C TX buffer for multi-byte transfers. */
	struct mutex i2c_lock;
	u8 *i2c_buf;
	size_t i2c_buf_size;

	struct hrtimer timer;
	struct delayed_work ram_work;
	struct work_struct rtp_work;
	struct work_struct stop_work;

	const struct firmware *rtp_firmware;
	unsigned int rtp_generation;
	unsigned int rtp_file_num;
	unsigned int pending_rtp;
	u32 rtp_cnt;
	bool ignore_sync;
	bool stopping;
	bool suspended;
	bool chip_active;
	bool rtp_aei_enabled;
	bool vmax_dirty;
	bool state_armed;
	bool skip_next_deactivate;

	struct {
		unsigned int base_addr;
		u8 ram_num;
	} ram;
	unsigned int ram_attempts;
	bool ram_init;

	ktime_t deadline;
	ktime_t kpre_enter_time;
	unsigned int duration;
	int state;
	u8 gain;
	u8 level;
	u8 index;
	u8 activate_mode;
	u8 vmax_raw;
	u32 vmax_mv;
	u8 bst_pc;
	u8 play_mode;
	u8 auto_boost;
	bool feedback_disabled;
	u8 seq[AW_SEQUENCER_SIZE];
	u8 loop[AW_SEQUENCER_SIZE];
	u8 wavseq_cache[AW_SEQUENCER_SIZE];
	u8 wavloop_cache[AW_SEQUENCER_LOOP_SIZE];
	bool wav_cache_valid;

	u32 vbat;
	unsigned long last_vbat_jiffies;
	u32 f0;
	u32 pre_f0;
	u32 f0_cali_data;
	u32 osc_cali_data;
	unsigned long osc_microsecond;
};

struct aw_haptic_func {
	int (*get_f0)(struct aw_haptic *aw_haptic);
	int (*offset_cali)(struct aw_haptic *aw_haptic);
	int (*judge_rtp_going)(struct aw_haptic *aw_haptic);
	int (*container_update)(struct aw_haptic *aw_haptic, const u8 *data,
				size_t len, u16 base);
	void (*play_stop)(struct aw_haptic *aw_haptic);
	void (*get_vbat)(struct aw_haptic *aw_haptic);
	void (*play_go)(struct aw_haptic *aw_haptic, bool flag);
	void (*set_bst_peak_cur)(struct aw_haptic *aw_haptic);
	void (*set_pwm)(struct aw_haptic *aw_haptic, u8 mode);
	void (*set_gain)(struct aw_haptic *aw_haptic, u8 gain);
	void (*play_mode)(struct aw_haptic *aw_haptic, u8 play_mode);
	void (*auto_bst_enable)(struct aw_haptic *aw_haptic, u8 flag);
	void (*vbat_mode_config)(struct aw_haptic *aw_haptic, u8 flag);
	void (*set_wav_seq_loop)(struct aw_haptic *aw_haptic, const u8 *seq,
				 const u8 *loop);
	void (*irq_clear)(struct aw_haptic *aw_haptic);
	void (*misc_para_init)(struct aw_haptic *aw_haptic);
	void (*interrupt_setup)(struct aw_haptic *aw_haptic);
	void (*set_rtp_aei)(struct aw_haptic *aw_haptic, bool flag);
	void (*upload_lra)(struct aw_haptic *aw_haptic, u32 flag);
};

extern const struct aw_haptic_func aw869x_func_list;

int haptic_hv_i2c_reads(struct aw_haptic *haptic, u8 reg, u8 *buf, u32 len);
int haptic_hv_i2c_writes(struct aw_haptic *haptic, u8 reg, const u8 *buf,
			 u32 len);
int haptic_hv_i2c_write_bits(struct aw_haptic *haptic, u8 reg, u32 mask, u8 val);

#endif
