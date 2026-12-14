// SPDX-License-Identifier: GPL-2.0-only
/*
 * Awinic AW8697 high-voltage LRA haptic driver for OnePlus 7 Pro (guacamole)
 *
 * Copyright (c) 2021-2023 awinic. All Rights Reserved.
 */

#include <linux/bitops.h>
#include <linux/bits.h>
#include <linux/cache.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/hrtimer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/leds-aw8697.h>
#include <linux/leds.h>
#include <linux/lockdep.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/sched.h>
#include <linux/sizes.h>
#include <linux/spinlock.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

/* AW8697 register map */
#define AW8697_REG_ID				0x00
#define AW8697_REG_SYSST			0x01
#define AW8697_REG_SYSINT			0x02
#define AW8697_REG_SYSINTM			0x03
#define AW8697_REG_SYSCTRL			0x04
#define AW8697_REG_GO				0x05
#define AW8697_REG_RTP_DATA			0x06
#define AW8697_REG_WAVSEQ1			0x07
#define AW8697_REG_DBGCTRL			0x20
#define AW8697_REG_BASE_ADDRH			0x21
#define AW8697_REG_FIFO_AEH			0x23
#define AW8697_REG_DATCTRL			0x2b
#define AW8697_REG_PWMPRC			0x2d
#define AW8697_REG_PWMDBG			0x2e
#define AW8697_REG_DBGSTAT			0x30
#define AW8697_REG_BSTDBG1			0x31
#define AW8697_REG_BSTCFG			0x34
#define AW8697_REG_ANADBG			0x35
#define AW8697_REG_ANACTRL			0x36
#define AW8697_REG_DATDBG			0x39
#define AW8697_REG_BSTDBG4			0x3a
#define AW8697_REG_PRLVL			0x3e
#define AW8697_REG_PRTIME			0x3f
#define AW8697_REG_RAMADDRH			0x40
#define AW8697_REG_RAMDATA			0x42
#define AW8697_REG_GLB_STATE			0x46
#define AW8697_REG_BST_AUTO			0x47
#define AW8697_REG_CONT_CTRL			0x48
#define AW8697_REG_F_PRE_H			0x49
#define AW8697_REG_TSET				0x4d
#define AW8697_REG_TRIM_LRA			0x5b
#define AW8697_REG_R_SPARE			0x5d
#define AW8697_REG_DETCTRL			0x5f
#define AW8697_REG_VBATDET			0x62
#define AW8697_REG_ADCTEST			0x66
#define AW8697_REG_F_LRA_F0_H			0x68
#define AW8697_REG_BEMF_VTHH_H			0x74
#define AW8697_REG_DRV_LVL			0x7b
#define AW8697_REG_NUM_F0_1			0x7d
#define AW8697_REG_MAX				0x80
#define AW8697_REG_RD				BIT(0)
#define AW8697_REG_WR				BIT(1)
#define AW8697_REG_RW				(AW8697_REG_RD | AW8697_REG_WR)

/* Register bitfields */
#define AW8697_CHIPID				0x97
#define AW8697_SOFT_RESET			0xaa
#define AW8697_BIT_SYSST_FF_AFS			BIT(3)
#define AW8697_BIT_SYSINT_UVLI			BIT(5)
#define AW8697_BIT_SYSINT_FF_AEI		BIT(4)
#define AW8697_BIT_SYSINT_OCDI			BIT(2)
#define AW8697_BIT_SYSINT_OTI			BIT(1)
#define AW8697_BIT_SYSINT_DONEI			BIT(0)
#define AW8697_BIT_SYSINTM_BSTERR		BIT(7)
#define AW8697_BIT_SYSINTM_OV			BIT(6)
#define AW8697_BIT_SYSINTM_UVLO			BIT(5)
#define AW8697_BIT_SYSINTM_FF_AE		BIT(4)
#define AW8697_BIT_SYSINTM_OCD			BIT(2)
#define AW8697_BIT_SYSINTM_OT			BIT(1)
#define AW8697_BIT_SYSINTM_DONE			BIT(0)
#define AW8697_BIT_SYSCTRL_RAMINIT		BIT(5)
#define AW8697_BIT_SYSCTRL_PLAY_MODE		GENMASK(3, 2)
#define AW8697_BIT_SYSCTRL_PLAY_MODE_CONT	(2 << 2)
#define AW8697_BIT_SYSCTRL_PLAY_MODE_RTP	(1 << 2)
#define AW8697_BIT_SYSCTRL_PLAY_MODE_RAM	(0 << 2)
#define AW8697_BIT_SYSCTRL_BST_MODE		BIT(1)
#define AW8697_BIT_SYSCTRL_WORK_MODE		BIT(0)
#define AW8697_BIT_GO				BIT(0)
#define AW8697_BIT_DBGCTRL_INT_EDGE		BIT(2)
#define AW8697_BIT_DATCTRL_FC			BIT(6)
#define AW8697_BIT_DATCTRL_LPF_EN		BIT(5)
#define AW8697_BIT_PWMPRC_PRC			BIT(7)
#define AW8697_BIT_PWMDBG_PWM_MODE		GENMASK(6, 5)
#define AW8697_BIT_PWMDBG_PWM_24K		(2 << 5)
#define AW8697_BIT_DBGSTAT_FF_EMPTY		BIT(0)
#define AW8697_BIT_BSTCFG_PEAKCUR		GENMASK(2, 0)
#define AW8697_BIT_BSTCFG_PEAKCUR_3P5A		5
#define AW8697_BIT_ANADBG_IOC			GENMASK(3, 2)
#define AW8697_BIT_ANADBG_IOC_4P65A		(3 << 2)
#define AW8697_BIT_ANACTRL_LRA_SRC		BIT(5)
#define AW8697_BIT_BSTDBG4_BSTVOL		GENMASK(5, 1)
#define AW8697_BIT_PRLVL_PR_EN			BIT(7)
#define AW8697_PRLVL_DEFAULT			0x3f
#define AW8697_PRTIME_DEFAULT			0x12
#define AW8697_GLB_STATE_MASK			0x0f
#define AW8697_GLB_STATE_STANDBY		0
#define AW8697_BIT_BST_AUTO_SW			BIT(2)
#define AW8697_BIT_CONT_CTRL_EN_CLOSE		BIT(3)
#define AW8697_BIT_CONT_CTRL_F0_DETECT		BIT(2)
#define AW8697_BIT_DETCTRL_VBAT_GO		BIT(1)
#define AW8697_BIT_DETCTRL_DIAG_GO		BIT(0)
#define AW8697_BIT_ADCTEST_VBAT_MODE		BIT(6)

/* Driver limits and Guacamole hardware parameters */
#define AW8697_READ_CHIPID_RETRIES		5
#define AW8697_SEQ_SIZE				8
#define AW8697_LOOP_REG_SIZE			(AW8697_SEQ_SIZE / 2)
#define AW8697_I2C_MAX_XFER			256U
#define AW8697_I2C_BUF_SIZE			(AW8697_I2C_MAX_XFER + 1)
#define AW8697_VBAT_REFER			4200U
#define AW8697_VBAT_MIN				3000U
#define AW8697_VBAT_MAX				4500U
#define AW8697_OSC_CALI_ACCURACY		24
#define AW8697_OSC_TIMEOUT_US			5000000U
#define AW8697_RTP_AUDIO_READY			1024
#define AW8697_RTP_FACTORY_HOT			75
#define AW8697_RTP_FACTORY_NORMAL		76
#define AW8697_LONG_WAVE			10
#define AW8697_LONG_LOOP			15
#define AW8697_RAM_HEADER_SIZE			4
#define AW8697_RAM_RETRIES			30
#define AW8697_RAM_MAX_ADDR			0x1fff
#define AW8697_RAM_WAVE_MAX			127
#define AW8697_LEVEL_DEFAULT			3
#define AW8697_LEVEL_MAX			10
#define AW8697_VMAX_RAW_DEFAULT			0x11
#define AW8697_VMAX_RAW_MAX			0x1f
#define AW8697_VMAX_MIN_MV			6000U
#define AW8697_VMAX_STEP_MV			142U
#define AW8697_VMAX_MAX_MV			10500U
#define AW8697_QTI_VMAX_MAX_MV			3596U

#define AW8697_F0_PRE				1700U
#define AW8697_F0_COEFF				260U
#define AW8697_F0_CALI_PERCENT			7U
#define AW8697_CONT_DRV_LVL			97
#define AW8697_TSET				0x12
#define AW8697_R_SPARE				0x68

#define AW8697_HAPTIC_CMD_ENABLE		0x01
#define AW8697_HAPTIC_CMD_HAPTIC		0x0f
#define AW8697_HAPTIC_CMD_STOP			0xff
#define AW8697_HAPTIC_PLAY_NULL			0
#define AW8697_HAPTIC_PLAY_ENABLE		1
#define AW8697_HAPTIC_PLAY_STOP			2
#define AW8697_HAPTIC_PLAY_GAIN			8
#define AW8697_AUDIO_QUEUE_SIZE			32
#define AW8697_AUDIO_DELAY_US			1U
#define AW8697_AUDIO_TIMER_US			21318U
#define AW8697_AUDIO_IDLE_TICKS			100U

/* Pending config dirty flags (protected by cmd_lock) */
#define AW8697_CFG_GAIN				BIT(0)
#define AW8697_CFG_VMAX				BIT(1)
#define AW8697_CFG_WAV				BIT(2)
#define AW8697_CFG_F0_CALI			BIT(3)

/* Shadow register cache validity bits (protected by lock) */
#define AW8697_CACHE_TRIM_LRA			BIT(0)
#define AW8697_CACHE_GAIN			BIT(1)
#define AW8697_CACHE_WAV			BIT(2)
#define AW8697_CACHE_BSTDBG			BIT(3)
#define AW8697_CACHE_BSTCFG			BIT(4)
#define AW8697_CACHE_BSTDBG4			BIT(5)
#define AW8697_CACHE_ADCTEST			BIT(6)
#define AW8697_CACHE_SYSINTM			BIT(7)

enum aw8697_work_mode {
	AW8697_MODE_STANDBY,
	AW8697_MODE_RAM,
	AW8697_MODE_RTP,
	AW8697_MODE_CONT,
	AW8697_MODE_RAM_LOOP,
};

enum aw8697_lra_src {
	AW8697_LRA_ZERO,
	AW8697_LRA_F0,
	AW8697_LRA_OSC,
};

enum aw8697_activate_mode {
	AW8697_ACTIVATE_RAM_MODE = 0,
	AW8697_ACTIVATE_CONT_MODE = 1,
};

enum aw8697_cmd {
	AW8697_CMD_NONE,
	AW8697_CMD_PLAY_RAM,
	AW8697_CMD_PLAY_RAM_LOOP,
	AW8697_CMD_PLAY_CONT,
	AW8697_CMD_STOP,
};

struct aw8697_audio_ctr {
	u8 cnt;
	u8 cmd;
	u8 play;
	u8 wavseq;
	u8 loop;
	u8 gain;
};

struct aw8697_reg_cache {
	u8 trim_lra;
	u8 gain;
	u8 bstcfg;
	u8 bstdbg4;
	u8 adctest;
	u8 sysintm;
	u8 bstdbg[3];
	u8 wavseq[AW8697_SEQ_SIZE];
	u8 wavloop[AW8697_LOOP_REG_SIZE];
};

struct aw8697 {
	struct device *dev;
	struct i2c_client *i2c;
	struct gpio_desc *reset_gpio;
	struct led_classdev vib_dev;
	struct workqueue_struct *wq;

	/* Outer lock: serializes hardware I2C, reg cache, and firmware. */
	struct mutex lock;
	/* Inner leaf lock: desired playback/config state and work handoff. */
	spinlock_t cmd_lock;

	struct hrtimer timer;
	struct hrtimer audio_timer;
	struct delayed_work ram_work;
	struct work_struct play_work;
	struct work_struct stop_work;
	struct work_struct rtp_work;
	struct work_struct audio_work;

	/* Desired playback/config state (protected by cmd_lock). */
	struct aw8697_audio_ctr audio_queue[AW8697_AUDIO_QUEUE_SIZE];
	u8 audio_qhead;
	u8 audio_qtail;
	u8 audio_qcount;
	u8 audio_cnt;
	unsigned int audio_idle_ticks;
	bool audio_active;
	unsigned int gun_type;
	unsigned int gun_mode;
	unsigned int bullet_nr;
	enum aw8697_cmd pending_cmd;
	u64 cmd_seq;
	u32 cfg_dirty;
	unsigned int rtp_generation;
	unsigned int rtp_file_num;
	unsigned int pending_rtp;
	ktime_t deadline;
	unsigned int duration;
	int state;
	u8 gain;
	u8 level;
	u8 index;
	u8 activate_mode;
	u8 vmax_raw;
	u32 vmax_mv;
	u8 seq[AW8697_SEQ_SIZE];
	u8 loop[AW8697_SEQ_SIZE];
	u8 ram_num;
	bool ram_init;
	bool ignore_sync;
	bool feedback_disabled;
	bool cancel_rtp;
	bool timer_expired;
	bool stopping;
	bool suspended;

	/* Active hardware & calibration state (protected by lock). */
	const struct firmware *rtp_firmware;
	u64 hw_cmd_seq;
	unsigned int hw_rtp_gen;
	unsigned int ram_base_addr;
	unsigned int ram_attempts;
	u32 rtp_cnt;
	u32 rtp_cnt_vis;
	ktime_t kpre_enter_time;
	bool chip_active;
	bool awake;

	u32 vbat;
	unsigned long last_vbat_jiffies;
	u32 f0;
	u32 ram_hz;
	u32 f0_cali_data;
	u32 osc_cali_data;
	unsigned long osc_microsecond;

	/* Shadow register cache (protected by lock). */
	struct aw8697_reg_cache cache;
	u16 cache_mask;
	bool reg_cache_valid;

	/*
	 * DMA-safe I2C buffers serialized by lock. Separated by
	 * ARCH_DMA_MINALIGN so combined reg-write + read transfers never
	 * alias in cache maintenance.
	 */
	u8 i2c_reg __aligned(ARCH_DMA_MINALIGN);
	u8 i2c_buf[AW8697_I2C_BUF_SIZE] ____cacheline_aligned
					__aligned(ARCH_DMA_MINALIGN);
};

static const u8 aw8697_bstdbg[3] = { 0x30, 0xeb, 0xd4 };
static const u8 aw8697_bemf_cfg[4] = { 0x10, 0x08, 0x03, 0xf8 };
static const u8 aw8697_f0_trace[4] = { 0x05, 0x03, 0x02, 0x0f };

/* Effect numbers also form part of the OnePlus RTP sysfs ABI. */
static const char *const aw8697_rtp_name[] = {
	"aw8697_rtp.bin",
	"ring_alacrity.bin",
	"ring_amenity.bin",
	"ring_blues.bin",
	"ring_brisk.bin",
	"ring_cloud.bin",
	"ring_cyclotron.bin",
	"ring_distinct.bin",
	"ring_dynamic.bin",
	"ring_echo.bin",
	"ring_expect.bin",
	"ring_fanatical.bin",
	"ring_funky.bin",
	"ring_game.bin",
	"ring_guitar.bin",
	"ring_harping.bin",
	"ring_highlight.bin",
	"ring_idyl.bin",
	"ring_innocence.bin",
	"ring_journey.bin",
	"ring_joyous.bin",
	"ring_marimba.bin",
	"ring_old_telephone.bin",
	"ring_oneplus_tune.bin",
	"ring_oneplus_tune_rhythm.bin",
	"ring_optimistic.bin",
	"ring_piano.bin",
	"ring_pyxis.bin",
	"ring_T-Jingle.bin",
	"ring_McLarn.bin",
	"notif_allusion.bin",
	"notif_amiable.bin",
	"notif_blare.bin",
	"notif_blissful.bin",
	"notif_cheerful.bin",
	"notif_comely.bin",
	"notif_cozy.bin",
	"notif_ding.bin",
	"notif_effervesce.bin",
	"notif_elegant.bin",
	"notif_free.bin",
	"notif_hallucination.bin",
	"notif_inbound.bin",
	"notif_incidence.bin",
	"notif_light.bin",
	"notif_meet.bin",
	"notif_naivety.bin",
	"notif_quickly.bin",
	"notif_rhythm.bin",
	"notif_silent.bin",
	"notif_spirit.bin",
	"notif_surprise.bin",
	"notif_twinkle.bin",
	"notif_Ardour.bin",
	"notif_Chic.bin",
	"alarm_clock1.bin",
	"alarm_clock2.bin",
	"alarm_clock3.bin",
	"alarm_clock4.bin",
	"alarm_clock5.bin",
	"alarm_breeze.bin",
	"alarm_dream.bin",
	"alarm_fluttering.bin",
	"alarm_flyer.bin",
	"alarm_interesting.bin",
	"alarm_leisurely.bin",
	"alarm_memory.bin",
	"alarm_relieved.bin",
	"alarm_ripple.bin",
	"alarm_spring.bin",
	"alarm_stars.bin",
	"alarm_surging.bin",
	"alarm_tactfully.bin",
	"alarm_the_wind.bin",
	"alarm_walking_in_the_rain.bin",
	"shuntai24k_rtp.bin",
	"wentai24k_rtp.bin",
};

static inline void aw8697_invalidate_reg_cache(struct aw8697 *aw)
{
	lockdep_assert_held(&aw->lock);
	aw->reg_cache_valid = false;
	aw->cache_mask = 0;
}

static inline bool aw8697_rtp_aborted(const struct aw8697 *aw,
				      unsigned int generation)
{
	return READ_ONCE(aw->cancel_rtp) ||
	       READ_ONCE(aw->rtp_generation) != generation ||
	       READ_ONCE(aw->suspended) ||
	       READ_ONCE(aw->stopping);
}

static void aw8697_cancel_locked(struct aw8697 *aw)
{
	lockdep_assert_held(&aw->cmd_lock);
	aw->cancel_rtp = true;
	aw->rtp_generation++;
	aw->rtp_file_num = 0;
	aw->cmd_seq++;
	aw->timer_expired = false;
	WRITE_ONCE(aw->state, 0);
	aw->deadline = 0;
}

static void aw8697_preempt_async(struct aw8697 *aw)
{
	guard(spinlock_irqsave)(&aw->cmd_lock);
	aw8697_cancel_locked(aw);
	aw->pending_cmd = AW8697_CMD_NONE;
}

static int aw8697_i2c_reads_raw(struct aw8697 *aw, u8 reg, size_t len)
{
	struct i2c_msg msgs[2];
	int ret;

	lockdep_assert_held(&aw->lock);
	if (!len || len > AW8697_I2C_MAX_XFER)
		return -EINVAL;

	aw->i2c_reg = reg;
	msgs[0] = (struct i2c_msg){
		.addr = aw->i2c->addr,
		.flags = I2C_M_DMA_SAFE,
		.len = 1,
		.buf = &aw->i2c_reg,
	};
	msgs[1] = (struct i2c_msg){
		.addr = aw->i2c->addr,
		.flags = I2C_M_RD | I2C_M_DMA_SAFE,
		.len = len,
		.buf = aw->i2c_buf,
	};

	ret = i2c_transfer(aw->i2c->adapter, msgs, ARRAY_SIZE(msgs));
	if (ret != ARRAY_SIZE(msgs)) {
		dev_err_ratelimited(aw->dev, "i2c read 0x%02x failed: %d\n",
				    reg, ret);
		return ret < 0 ? ret : -EIO;
	}
	return 0;
}

static int aw8697_i2c_reads(struct aw8697 *aw, u8 reg, u8 *buf, size_t len)
{
	int ret = aw8697_i2c_reads_raw(aw, reg, len);

	if (!ret)
		memcpy(buf, aw->i2c_buf, len);
	return ret;
}

static int aw8697_i2c_read(struct aw8697 *aw, u8 reg, u8 *val)
{
	int ret = aw8697_i2c_reads_raw(aw, reg, 1);

	if (!ret)
		*val = aw->i2c_buf[0];
	return ret;
}

static int aw8697_i2c_writes(struct aw8697 *aw, u8 reg, const u8 *buf,
			     size_t len)
{
	struct i2c_msg msg;
	int ret;

	lockdep_assert_held(&aw->lock);
	if (!len || len > AW8697_I2C_MAX_XFER)
		return -EINVAL;

	aw->i2c_buf[0] = reg;
	memcpy(&aw->i2c_buf[1], buf, len);
	msg = (struct i2c_msg){
		.addr = aw->i2c->addr,
		.flags = I2C_M_DMA_SAFE,
		.len = len + 1,
		.buf = aw->i2c_buf,
	};

	ret = i2c_transfer(aw->i2c->adapter, &msg, 1);
	if (ret != 1) {
		dev_err_ratelimited(aw->dev, "i2c write 0x%02x failed: %d\n",
				    reg, ret);
		return ret < 0 ? ret : -EIO;
	}
	return 0;
}

static int aw8697_i2c_write(struct aw8697 *aw, u8 reg, u8 val)
{
	return aw8697_i2c_writes(aw, reg, &val, 1);
}

static int aw8697_i2c_write_bits(struct aw8697 *aw, u8 reg, u8 mask, u8 val)
{
	u8 cur;
	int ret;

	ret = aw8697_i2c_read(aw, reg, &cur);
	if (ret)
		return ret;
	return aw8697_i2c_write(aw, reg, (cur & ~mask) | (val & mask));
}

static int aw8697_i2c_write_cached(struct aw8697 *aw, u8 reg, u8 val,
				   u8 *slot, u16 cache_bit)
{
	int ret;

	lockdep_assert_held(&aw->lock);
	if (aw->reg_cache_valid && (aw->cache_mask & cache_bit) && *slot == val)
		return 0;

	ret = aw8697_i2c_write(aw, reg, val);
	if (!ret) {
		*slot = val;
		aw->cache_mask |= cache_bit;
		aw->reg_cache_valid = true;
	}
	return ret;
}

static int aw8697_i2c_update_cached(struct aw8697 *aw, u8 reg, u8 mask, u8 val,
				    u8 *slot, u16 cache_bit)
{
	u8 cur, next;
	int ret;

	lockdep_assert_held(&aw->lock);
	if (aw->reg_cache_valid && (aw->cache_mask & cache_bit)) {
		next = (*slot & ~mask) | (val & mask);
		if (next == *slot)
			return 0;
		ret = aw8697_i2c_write(aw, reg, next);
		if (!ret)
			*slot = next;
		return ret;
	}

	ret = aw8697_i2c_read(aw, reg, &cur);
	if (ret)
		return ret;

	next = (cur & ~mask) | (val & mask);
	if (next != cur) {
		ret = aw8697_i2c_write(aw, reg, next);
		if (ret)
			return ret;
	}
	*slot = next;
	aw->cache_mask |= cache_bit;
	aw->reg_cache_valid = true;
	return 0;
}

static int aw8697_update_sysintm(struct aw8697 *aw, u8 mask, u8 val)
{
	return aw8697_i2c_update_cached(aw, AW8697_REG_SYSINTM, mask, val,
					&aw->cache.sysintm,
					AW8697_CACHE_SYSINTM);
}

static int aw8697_ram_init(struct aw8697 *aw, bool enable)
{
	int ret = aw8697_i2c_write_bits(aw, AW8697_REG_SYSCTRL,
					AW8697_BIT_SYSCTRL_RAMINIT,
					enable ? AW8697_BIT_SYSCTRL_RAMINIT : 0);

	if (!ret && enable)
		usleep_range(1000, 1050);
	return ret;
}

static void aw8697_irq_clear(struct aw8697 *aw)
{
	u8 status;

	aw8697_i2c_read(aw, AW8697_REG_SYSINT, &status);
}

static void aw8697_vbat_mode_config(struct aw8697 *aw, bool hw_comp)
{
	aw8697_i2c_update_cached(aw, AW8697_REG_ADCTEST,
				 AW8697_BIT_ADCTEST_VBAT_MODE,
				 hw_comp ? AW8697_BIT_ADCTEST_VBAT_MODE : 0,
				 &aw->cache.adctest, AW8697_CACHE_ADCTEST);
}

static void aw8697_play_mode(struct aw8697 *aw, enum aw8697_work_mode mode)
{
	u8 play_bits;
	bool boost = false;

	if (mode == AW8697_MODE_STANDBY) {
		aw->chip_active = false;
		aw8697_update_sysintm(aw, AW8697_BIT_SYSINTM_UVLO,
				      AW8697_BIT_SYSINTM_UVLO);
		aw8697_i2c_write_bits(aw, AW8697_REG_SYSCTRL,
				      AW8697_BIT_SYSCTRL_WORK_MODE,
				      AW8697_BIT_SYSCTRL_WORK_MODE);
		return;
	}

	switch (mode) {
	case AW8697_MODE_RAM:
		play_bits = AW8697_BIT_SYSCTRL_PLAY_MODE_RAM;
		boost = true;
		break;
	case AW8697_MODE_RTP:
		play_bits = AW8697_BIT_SYSCTRL_PLAY_MODE_RTP;
		boost = true;
		break;
	case AW8697_MODE_CONT:
		play_bits = AW8697_BIT_SYSCTRL_PLAY_MODE_CONT;
		break;
	case AW8697_MODE_RAM_LOOP:
	default:
		play_bits = AW8697_BIT_SYSCTRL_PLAY_MODE_RAM;
		break;
	}

	aw8697_i2c_write_bits(aw, AW8697_REG_SYSCTRL,
			      AW8697_BIT_SYSCTRL_PLAY_MODE |
			      AW8697_BIT_SYSCTRL_BST_MODE, play_bits);
	aw->chip_active = true;
	aw8697_i2c_write_bits(aw, AW8697_REG_SYSCTRL,
			      AW8697_BIT_SYSCTRL_WORK_MODE, 0);
	aw8697_irq_clear(aw);
	aw8697_update_sysintm(aw, AW8697_BIT_SYSINTM_UVLO, 0);

	if (boost) {
		aw8697_i2c_write_bits(aw, AW8697_REG_SYSCTRL,
				      AW8697_BIT_SYSCTRL_BST_MODE,
				      AW8697_BIT_SYSCTRL_BST_MODE);
		usleep_range(2000, 2500);
	}
	aw8697_vbat_mode_config(aw, mode == AW8697_MODE_CONT);
}

static void aw8697_play_go(struct aw8697 *aw, bool enable)
{
	if (enable) {
		aw->chip_active = true;
		aw8697_i2c_write_bits(aw, AW8697_REG_GO, AW8697_BIT_GO,
				      AW8697_BIT_GO);
		aw->kpre_enter_time = ktime_get();
	} else {
		if (ktime_us_delta(ktime_get(), aw->kpre_enter_time) < 2000)
			usleep_range(2000, 2500);
		aw8697_i2c_write_bits(aw, AW8697_REG_GO, AW8697_BIT_GO, 0);
	}
}

static void aw8697_wait_enter_standby(struct aw8697 *aw)
{
	unsigned int count = 100;
	u8 state;

	while (count--) {
		if (!aw8697_i2c_read(aw, AW8697_REG_GLB_STATE, &state) &&
		    (state & AW8697_GLB_STATE_MASK) == AW8697_GLB_STATE_STANDBY)
			return;
		usleep_range(2000, 2500);
	}
	dev_err_ratelimited(aw->dev, "did not enter standby automatically\n");
}

static void aw8697_play_stop(struct aw8697 *aw)
{
	if (!aw->chip_active)
		return;
	aw8697_play_go(aw, false);
	aw8697_wait_enter_standby(aw);
	aw8697_play_mode(aw, AW8697_MODE_STANDBY);
}

static bool aw8697_judge_rtp_going(struct aw8697 *aw)
{
	u8 reg_val = 0;

	if (aw8697_i2c_read(aw, AW8697_REG_SYSCTRL, &reg_val))
		return false;
	return (reg_val & AW8697_BIT_SYSCTRL_PLAY_MODE_RTP) &&
	       !(reg_val & AW8697_BIT_SYSCTRL_WORK_MODE);
}

static int aw8697_set_wav_seq_loop(struct aw8697 *aw, const u8 *seq,
				   const u8 *loop)
{
	u8 regs[AW8697_SEQ_SIZE + AW8697_LOOP_REG_SIZE];
	u8 packed_loop[AW8697_LOOP_REG_SIZE];
	unsigned int i;
	int ret;

	lockdep_assert_held(&aw->lock);
	for (i = 0; i < AW8697_LOOP_REG_SIZE; i++)
		packed_loop[i] = ((loop[2 * i] & 0x0f) << 4) |
				 (loop[2 * i + 1] & 0x0f);

	if (aw->reg_cache_valid && (aw->cache_mask & AW8697_CACHE_WAV) &&
	    !memcmp(aw->cache.wavseq, seq, AW8697_SEQ_SIZE) &&
	    !memcmp(aw->cache.wavloop, packed_loop, AW8697_LOOP_REG_SIZE))
		return 0;

	memcpy(regs, seq, AW8697_SEQ_SIZE);
	memcpy(regs + AW8697_SEQ_SIZE, packed_loop, AW8697_LOOP_REG_SIZE);
	ret = aw8697_i2c_writes(aw, AW8697_REG_WAVSEQ1, regs, sizeof(regs));
	if (!ret) {
		memcpy(aw->cache.wavseq, seq, AW8697_SEQ_SIZE);
		memcpy(aw->cache.wavloop, packed_loop, AW8697_LOOP_REG_SIZE);
		aw->cache_mask |= AW8697_CACHE_WAV;
		aw->reg_cache_valid = true;
	}
	return ret;
}

static int aw8697_set_bstdbg(struct aw8697 *aw, const u8 vals[3])
{
	int ret;

	lockdep_assert_held(&aw->lock);
	if (aw->reg_cache_valid && (aw->cache_mask & AW8697_CACHE_BSTDBG) &&
	    !memcmp(aw->cache.bstdbg, vals, 3))
		return 0;

	ret = aw8697_i2c_writes(aw, AW8697_REG_BSTDBG1, vals, 3);
	if (!ret) {
		memcpy(aw->cache.bstdbg, vals, 3);
		aw->cache_mask |= AW8697_CACHE_BSTDBG;
		aw->reg_cache_valid = true;
	}
	return ret;
}

static int aw8697_set_gain(struct aw8697 *aw, u8 gain)
{
	return aw8697_i2c_write_cached(aw, AW8697_REG_DATDBG, gain,
				       &aw->cache.gain, AW8697_CACHE_GAIN);
}

static int aw8697_set_vmax(struct aw8697 *aw, u8 raw)
{
	return aw8697_i2c_update_cached(aw, AW8697_REG_BSTDBG4,
					AW8697_BIT_BSTDBG4_BSTVOL, raw << 1,
					&aw->cache.bstdbg4,
					AW8697_CACHE_BSTDBG4);
}

static int aw8697_upload_lra(struct aw8697 *aw, enum aw8697_lra_src src)
{
	u8 val;

	if (src == AW8697_LRA_ZERO)
		val = 0;
	else if (src == AW8697_LRA_F0)
		val = (u8)READ_ONCE(aw->f0_cali_data);
	else
		val = (u8)READ_ONCE(aw->osc_cali_data);

	return aw8697_i2c_write_cached(aw, AW8697_REG_TRIM_LRA, val,
				       &aw->cache.trim_lra,
				       AW8697_CACHE_TRIM_LRA);
}

static void aw8697_set_rtp_aei(struct aw8697 *aw, bool enable)
{
	aw8697_update_sysintm(aw, AW8697_BIT_SYSINTM_FF_AE,
			      enable ? 0 : AW8697_BIT_SYSINTM_FF_AE);
}

static void aw8697_offset_cali(struct aw8697 *aw)
{
	unsigned int cnt = 200;
	u8 val = 0;

	aw8697_ram_init(aw, true);
	aw8697_i2c_write_bits(aw, AW8697_REG_DETCTRL,
			      AW8697_BIT_DETCTRL_DIAG_GO,
			      AW8697_BIT_DETCTRL_DIAG_GO);
	while (cnt--) {
		if (!aw8697_i2c_read(aw, AW8697_REG_DETCTRL, &val) &&
		    !(val & AW8697_BIT_DETCTRL_DIAG_GO)) {
			aw8697_ram_init(aw, false);
			return;
		}
		usleep_range(200, 400);
	}
	dev_err(aw->dev, "offset calibration timed out\n");
	aw8697_ram_init(aw, false);
}

static void aw8697_get_vbat(struct aw8697 *aw)
{
	unsigned int cnt = 200;
	u8 val = 0;

	if (aw->vbat && time_before(jiffies, aw->last_vbat_jiffies + 30 * HZ))
		return;

	aw8697_play_stop(aw);
	aw8697_ram_init(aw, true);
	aw8697_i2c_write_bits(aw, AW8697_REG_DETCTRL,
			      AW8697_BIT_DETCTRL_VBAT_GO,
			      AW8697_BIT_DETCTRL_VBAT_GO);
	while (cnt--) {
		if (!aw8697_i2c_read(aw, AW8697_REG_DETCTRL, &val) &&
		    !(val & AW8697_BIT_DETCTRL_VBAT_GO))
			break;
		usleep_range(200, 400);
	}

	if (!aw8697_i2c_read(aw, AW8697_REG_VBATDET, &val)) {
		aw->vbat = clamp(6100U * val / 256U, AW8697_VBAT_MIN,
				 AW8697_VBAT_MAX);
		aw->last_vbat_jiffies = jiffies;
	} else if (!aw->vbat) {
		aw->vbat = AW8697_VBAT_REFER;
	}
	aw8697_ram_init(aw, false);
}

static int aw8697_get_f0(struct aw8697 *aw)
{
	u8 f0_param[3], reg_val[2];
	u32 t_f0_ms, t_f0_trace_ms;
	u16 f0_reg;
	int ret;

	aw->f0 = AW8697_F0_PRE;
	aw8697_play_stop(aw);
	aw8697_play_mode(aw, AW8697_MODE_CONT);
	aw8697_i2c_write_bits(aw, AW8697_REG_CONT_CTRL,
			      AW8697_BIT_CONT_CTRL_EN_CLOSE |
			      AW8697_BIT_CONT_CTRL_F0_DETECT,
			      AW8697_BIT_CONT_CTRL_F0_DETECT);
	aw8697_i2c_write_bits(aw, AW8697_REG_DATCTRL,
			      AW8697_BIT_DATCTRL_FC | AW8697_BIT_DATCTRL_LPF_EN,
			      AW8697_BIT_DATCTRL_FC | AW8697_BIT_DATCTRL_LPF_EN);
	aw8697_i2c_write(aw, AW8697_REG_DRV_LVL, AW8697_CONT_DRV_LVL);

	f0_param[0] = (aw8697_f0_trace[0] << 4) | aw8697_f0_trace[1];
	f0_param[1] = aw8697_f0_trace[2];
	f0_param[2] = aw8697_f0_trace[3];
	aw8697_i2c_writes(aw, AW8697_REG_NUM_F0_1, f0_param, sizeof(f0_param));
	aw8697_irq_clear(aw);
	aw8697_play_go(aw, true);

	t_f0_ms = 1000 * 10 / AW8697_F0_PRE;
	t_f0_trace_ms = t_f0_ms * (aw8697_f0_trace[0] + aw8697_f0_trace[1] +
			(aw8697_f0_trace[3] + aw8697_f0_trace[1]) *
			(aw8697_f0_trace[2] - 1));
	usleep_range(t_f0_trace_ms * 1000, t_f0_trace_ms * 1000 + 500);
	aw8697_wait_enter_standby(aw);

	ret = aw8697_i2c_reads(aw, AW8697_REG_F_LRA_F0_H, reg_val,
			       sizeof(reg_val));
	if (!ret) {
		f0_reg = get_unaligned_be16(reg_val);
		if (!f0_reg)
			ret = -ERANGE;
		else
			aw->f0 = 1000000000U / (f0_reg * AW8697_F0_COEFF);
	}

	aw8697_i2c_write_bits(aw, AW8697_REG_CONT_CTRL,
			      AW8697_BIT_CONT_CTRL_EN_CLOSE |
			      AW8697_BIT_CONT_CTRL_F0_DETECT,
			      AW8697_BIT_CONT_CTRL_EN_CLOSE);
	return ret;
}

static int aw8697_container_update(struct aw8697 *aw, const u8 *data,
				   size_t len, u16 base)
{
	u8 addr[2], fifo[4];
	size_t offset, bytes;
	int ret, disable;

	lockdep_assert_held(&aw->lock);
	put_unaligned_be16(base, addr);
	put_unaligned_be16(base >> 1, fifo);
	put_unaligned_be16(base - (base >> 2), fifo + 2);

	ret = aw8697_ram_init(aw, true);
	if (ret)
		return ret;
	ret = aw8697_i2c_writes(aw, AW8697_REG_BASE_ADDRH, addr, sizeof(addr));
	if (ret)
		goto out;
	ret = aw8697_i2c_writes(aw, AW8697_REG_FIFO_AEH, fifo, sizeof(fifo));
	if (ret)
		goto out;
	ret = aw8697_i2c_writes(aw, AW8697_REG_RAMADDRH, addr, sizeof(addr));
	if (ret)
		goto out;

	for (offset = 0; offset < len; offset += bytes) {
		bytes = min_t(size_t, len - offset, AW8697_I2C_MAX_XFER);
		ret = aw8697_i2c_writes(aw, AW8697_REG_RAMDATA,
					data + offset, bytes);
		if (ret)
			goto out;
	}

	ret = aw8697_i2c_writes(aw, AW8697_REG_RAMADDRH, addr, sizeof(addr));
	if (ret)
		goto out;
	for (offset = 0; offset < len; offset += bytes) {
		bytes = min_t(size_t, len - offset, AW8697_I2C_MAX_XFER);
		ret = aw8697_i2c_reads_raw(aw, AW8697_REG_RAMDATA, bytes);
		if (ret)
			goto out;
		if (memcmp(aw->i2c_buf, data + offset, bytes)) {
			ret = -EBADMSG;
			goto out;
		}
	}

	aw->ram_base_addr = base;
out:
	disable = aw8697_ram_init(aw, false);
	return ret ?: disable;
}

static int aw8697_identify(struct aw8697 *aw)
{
	int ret = -ENODEV, i;
	u8 id;

	lockdep_assert_held(&aw->lock);
	for (i = 0; i < AW8697_READ_CHIPID_RETRIES; i++) {
		gpiod_set_value_cansleep(aw->reset_gpio, 1);
		usleep_range(1000, 2000);
		gpiod_set_value_cansleep(aw->reset_gpio, 0);
		usleep_range(8000, 8500);
		aw8697_invalidate_reg_cache(aw);

		ret = aw8697_i2c_read(aw, AW8697_REG_ID, &id);
		if (!ret && id == AW8697_CHIPID)
			return 0;
	}
	return ret ?: -ENODEV;
}

static void aw8697_calibrate(struct aw8697 *aw)
{
	const unsigned int nominal = AW8697_F0_PRE;
	const unsigned int percent = AW8697_F0_CALI_PERCENT;
	int trim;

	lockdep_assert_held(&aw->lock);
	aw8697_upload_lra(aw, AW8697_LRA_ZERO);
	if (aw8697_get_f0(aw) ||
	    aw->f0 < nominal * (100 - percent) / 100 ||
	    aw->f0 > nominal * (100 + percent) / 100) {
		aw->f0 = nominal;
		goto stop;
	}

	trim = DIV_ROUND_CLOSEST(10000 * ((int)aw->f0 - (int)nominal),
				 (int)nominal * AW8697_OSC_CALI_ACCURACY);
	scoped_guard(spinlock_irqsave, &aw->cmd_lock) {
		WRITE_ONCE(aw->f0_cali_data, (u32)(trim & 0x3f));
		aw->cfg_dirty &= ~AW8697_CFG_F0_CALI;
	}
	aw8697_upload_lra(aw, AW8697_LRA_F0);
stop:
	aw8697_play_stop(aw);
}

static void aw8697_stop_hw(struct aw8697 *aw)
{
	unsigned int stopped_rtp_gen;
	u64 stopped_cmd_seq;

	lockdep_assert_held(&aw->lock);
	hrtimer_cancel(&aw->timer);

	stopped_rtp_gen = aw->hw_rtp_gen;
	stopped_cmd_seq = aw->hw_cmd_seq;
	aw->hw_rtp_gen = 0;

	if (aw->chip_active || aw->rtp_firmware || stopped_rtp_gen) {
		aw8697_set_rtp_aei(aw, false);
		aw8697_play_stop(aw);
	}
	release_firmware(aw->rtp_firmware);
	aw->rtp_firmware = NULL;
	aw->rtp_cnt = 0;
	WRITE_ONCE(aw->rtp_cnt_vis, 0);
	if (aw->awake) {
		pm_relax(aw->dev);
		aw->awake = false;
	}

	guard(spinlock_irqsave)(&aw->cmd_lock);
	if (stopped_rtp_gen && aw->rtp_generation == stopped_rtp_gen)
		aw->rtp_file_num = 0;
	if (aw->cmd_seq == stopped_cmd_seq) {
		WRITE_ONCE(aw->state, 0);
		aw->deadline = 0;
		aw->timer_expired = false;
	}
}

static u8 aw8697_scale_gain(u8 level, unsigned int gain)
{
	return min((unsigned int)level * gain / AW8697_LEVEL_DEFAULT, 0xffU);
}

static u32 aw8697_vmax_raw_to_mv(u8 raw)
{
	return AW8697_VMAX_MIN_MV + (u32)raw * AW8697_VMAX_STEP_MV;
}

static u8 aw8697_vmax_mv_to_raw(u32 mv)
{
	if (mv >= AW8697_VMAX_MIN_MV)
		return clamp_t(u32,
			       DIV_ROUND_CLOSEST(mv - AW8697_VMAX_MIN_MV,
						 AW8697_VMAX_STEP_MV),
			       0, AW8697_VMAX_RAW_MAX);

	return clamp_t(u32,
		       DIV_ROUND_CLOSEST(mv * AW8697_VMAX_RAW_DEFAULT,
					 AW8697_QTI_VMAX_MAX_MV),
		       0, AW8697_VMAX_RAW_DEFAULT);
}

static const char *aw8697_ram_name(u32 hz)
{
	static const char * const names[] = {
		"aw8697_haptic_166.bin",
		"aw8697_haptic_168.bin",
		"aw8697_haptic_170.bin",
		"aw8697_haptic_172.bin",
		"aw8697_haptic_174.bin",
	};

	/* The factory bins split at 167, 169, 171 and 173 Hz. */
	return names[DIV_ROUND_CLOSEST(clamp(hz, 166U, 174U) - 166U, 2U)];
}

static int aw8697_ram_load(struct aw8697 *aw, const struct firmware *fw)
{
	unsigned int base, first_wave, wave_count, start, end;
	const u8 *entry;
	u16 checksum = 0;
	size_t i;
	int ret;

	lockdep_assert_held(&aw->lock);
	if (fw->size < AW8697_RAM_HEADER_SIZE + 3 ||
	    fw->size > AW8697_RAM_MAX_ADDR + AW8697_RAM_HEADER_SIZE)
		return -EINVAL;

	for (i = 2; i < fw->size; i++)
		checksum += fw->data[i];
	if (checksum != get_unaligned_be16(fw->data))
		return -EBADMSG;

	base = get_unaligned_be16(fw->data + 2);
	first_wave = get_unaligned_be16(fw->data + AW8697_RAM_HEADER_SIZE + 1);
	if (base < 4 || base > AW8697_RAM_MAX_ADDR ||
	    fw->size - AW8697_RAM_HEADER_SIZE > AW8697_RAM_MAX_ADDR + 1 - base ||
	    first_wave <= base ||
	    first_wave >= base + fw->size - AW8697_RAM_HEADER_SIZE ||
	    (first_wave - base - 1) % 4)
		return -EINVAL;

	wave_count = (first_wave - base - 1) / 4;
	if (wave_count < AW8697_LONG_WAVE || wave_count > AW8697_RAM_WAVE_MAX)
		return -EINVAL;

	for (i = 0; i < wave_count; i++) {
		entry = fw->data + AW8697_RAM_HEADER_SIZE + 1 + 4 * i;
		start = get_unaligned_be16(entry);
		end = get_unaligned_be16(entry + 2);
		if (start < first_wave || end < start ||
		    end >= base + fw->size - AW8697_RAM_HEADER_SIZE)
			return -EINVAL;
	}

	/* Block playback once a validated image starts replacing RAM. */
	scoped_guard(spinlock_irqsave, &aw->cmd_lock) {
		WRITE_ONCE(aw->ram_init, false);
		aw8697_cancel_locked(aw);
		aw->pending_cmd = AW8697_CMD_NONE;
		aw->pending_rtp = 0;
	}
	aw8697_stop_hw(aw);
	ret = aw8697_container_update(aw, fw->data + AW8697_RAM_HEADER_SIZE,
				      fw->size - AW8697_RAM_HEADER_SIZE, base);
	if (ret)
		return ret;

	guard(spinlock_irqsave)(&aw->cmd_lock);
	aw->ram_num = wave_count;
	WRITE_ONCE(aw->ram_init, true);
	return 0;
}

static void aw8697_ram_work(struct work_struct *work)
{
	struct aw8697 *aw = container_of(to_delayed_work(work),
					 struct aw8697, ram_work);
	const struct firmware *fw __free(firmware) = NULL;
	const char *name = aw8697_ram_name(READ_ONCE(aw->ram_hz));
	int ret;

	ret = firmware_request_nowarn(&fw, name, aw->dev);

	guard(mutex)(&aw->lock);
	if (READ_ONCE(aw->stopping) || READ_ONCE(aw->suspended) ||
	    READ_ONCE(aw->ram_init))
		return;

	if (!ret) {
		ret = aw8697_ram_load(aw, fw);
		if (!ret)
			return;
	} else if (ret == -ENOENT && ++aw->ram_attempts < AW8697_RAM_RETRIES) {
		guard(spinlock_irqsave)(&aw->cmd_lock);
		if (!aw->stopping && !aw->suspended)
			queue_delayed_work(aw->wq, &aw->ram_work, HZ);
		return;
	}

	dev_err(aw->dev, "failed to load %s: %d\n", name, ret);
}

static void aw8697_play_work(struct work_struct *work)
{
	struct aw8697 *aw = container_of(work, struct aw8697, play_work);
	u8 seq[AW8697_SEQ_SIZE], loop_arr[AW8697_SEQ_SIZE];
	u8 play_seq[AW8697_SEQ_SIZE] = {};
	u8 play_loop[AW8697_SEQ_SIZE] = {};
	u8 gain, level, index, vmax_raw, ram_num;
	bool feedback_disabled, ram_init, loop, arm;
	unsigned int duration, play_gain, i;
	enum aw8697_cmd cmd;
	u32 cfg_dirty, failed = 0;
	ktime_t deadline;
	u64 cmd_seq;

	guard(mutex)(&aw->lock);
	scoped_guard(spinlock_irqsave, &aw->cmd_lock) {
		if (aw->stopping || aw->suspended)
			return;

		cmd = aw->pending_cmd;
		if (cmd != AW8697_CMD_STOP)
			aw->pending_cmd = AW8697_CMD_NONE;
		else
			cmd = AW8697_CMD_NONE;

		cmd_seq = aw->cmd_seq;
		cfg_dirty = aw->cfg_dirty;
		aw->cfg_dirty = 0;
		duration = aw->duration;
		index = aw->index;
		gain = aw->gain;
		level = aw->level;
		vmax_raw = aw->vmax_raw;
		feedback_disabled = aw->feedback_disabled;
		ram_init = aw->ram_init;
		ram_num = aw->ram_num;
		memcpy(seq, aw->seq, sizeof(seq));
		memcpy(loop_arr, aw->loop, sizeof(loop_arr));
	}

	if ((cfg_dirty & AW8697_CFG_VMAX) && aw8697_set_vmax(aw, vmax_raw))
		failed |= AW8697_CFG_VMAX;

	if (cmd == AW8697_CMD_NONE) {
		if ((cfg_dirty & AW8697_CFG_GAIN) &&
		    aw8697_set_gain(aw, aw8697_scale_gain(level, gain)))
			failed |= AW8697_CFG_GAIN;
		if ((cfg_dirty & AW8697_CFG_F0_CALI) &&
		    aw8697_upload_lra(aw, AW8697_LRA_F0))
			failed |= AW8697_CFG_F0_CALI;
		if ((cfg_dirty & AW8697_CFG_WAV) &&
		    aw8697_set_wav_seq_loop(aw, seq, loop_arr))
			failed |= AW8697_CFG_WAV;
		if (failed) {
			guard(spinlock_irqsave)(&aw->cmd_lock);
			aw->cfg_dirty |= failed;
		}
		return;
	}

	if (failed) {
		scoped_guard(spinlock_irqsave, &aw->cmd_lock)
			aw->cfg_dirty |= failed;
	}

	if (feedback_disabled)
		goto clear_state;

	if (cmd == AW8697_CMD_PLAY_CONT) {
		if (!duration)
			goto clear_state;
	} else {
		if (!ram_init)
			goto clear_state;
		if (cmd == AW8697_CMD_PLAY_RAM_LOOP) {
			if (!duration || index > ram_num)
				goto clear_state;
		} else {
			for (i = 0; i < AW8697_SEQ_SIZE; i++) {
				if (seq[i] > ram_num)
					goto clear_state;
			}
		}
	}

	aw8697_stop_hw(aw);
	aw->hw_cmd_seq = cmd_seq;
	aw8697_upload_lra(aw, AW8697_LRA_F0);

	if (cmd == AW8697_CMD_PLAY_CONT) {
		aw8697_set_gain(aw, aw8697_scale_gain(level, gain));
		aw8697_play_mode(aw, AW8697_MODE_CONT);
	} else {
		loop = cmd == AW8697_CMD_PLAY_RAM_LOOP;
		if (loop) {
			play_seq[0] = index ?: AW8697_LONG_WAVE;
			play_loop[0] = AW8697_LONG_LOOP;
		} else {
			memcpy(play_seq, seq, sizeof(play_seq));
			memcpy(play_loop, loop_arr, sizeof(play_loop));
		}

		aw8697_set_wav_seq_loop(aw, play_seq, play_loop);
		play_gain = gain;
		if (loop) {
			aw8697_get_vbat(aw);
			play_gain = play_gain * AW8697_VBAT_REFER / aw->vbat;
			play_gain = min(play_gain,
					128U * AW8697_VBAT_REFER /
					AW8697_VBAT_MIN);
		}
		aw8697_set_gain(aw, aw8697_scale_gain(level, play_gain));
		aw8697_play_mode(aw, loop ? AW8697_MODE_RAM_LOOP :
					    AW8697_MODE_RAM);
	}

	if (READ_ONCE(aw->cmd_seq) != cmd_seq ||
	    READ_ONCE(aw->stopping) || READ_ONCE(aw->suspended)) {
		aw8697_play_mode(aw, AW8697_MODE_STANDBY);
		return;
	}

	aw8697_play_go(aw, true);

	if (cmd == AW8697_CMD_PLAY_RAM_LOOP || cmd == AW8697_CMD_PLAY_CONT) {
		deadline = ktime_add_ms(ktime_get(), duration);
		if (!aw->awake) {
			pm_stay_awake(aw->dev);
			aw->awake = true;
		}
		scoped_guard(spinlock_irqsave, &aw->cmd_lock) {
			arm = aw->cmd_seq == cmd_seq &&
			      !aw->stopping && !aw->suspended;
			if (arm) {
				WRITE_ONCE(aw->state, 1);
				aw->deadline = deadline;
				aw->timer_expired = false;
			}
		}
		if (arm)
			hrtimer_start(&aw->timer, deadline, HRTIMER_MODE_ABS);
		else
			aw8697_stop_hw(aw);
	}
	return;

clear_state:
	scoped_guard(spinlock_irqsave, &aw->cmd_lock) {
		if (aw->cmd_seq == cmd_seq) {
			WRITE_ONCE(aw->state, 0);
			aw->deadline = 0;
			aw->timer_expired = false;
		}
	}
}

static void aw8697_stop_work(struct work_struct *work)
{
	struct aw8697 *aw = container_of(work, struct aw8697, stop_work);
	bool should_stop;

	guard(mutex)(&aw->lock);
	scoped_guard(spinlock_irqsave, &aw->cmd_lock) {
		if (aw->stopping || aw->suspended)
			return;
		should_stop = aw->pending_cmd == AW8697_CMD_STOP ||
			      (aw->timer_expired && aw->deadline &&
			       !ktime_before(ktime_get(), aw->deadline));
		if (aw->pending_cmd == AW8697_CMD_STOP)
			aw->pending_cmd = AW8697_CMD_NONE;
		aw->timer_expired = false;
		if (should_stop) {
			WRITE_ONCE(aw->state, 0);
			aw->deadline = 0;
			aw->rtp_file_num = 0;
		}
	}
	if (should_stop)
		aw8697_stop_hw(aw);
}

static enum hrtimer_restart aw8697_timer(struct hrtimer *timer)
{
	struct aw8697 *aw = container_of(timer, struct aw8697, timer);

	guard(spinlock_irqsave)(&aw->cmd_lock);
	if (!aw->stopping && !aw->suspended && aw->deadline) {
		aw->timer_expired = true;
		queue_work(aw->wq, &aw->stop_work);
	}
	return HRTIMER_NORESTART;
}

static void aw8697_audio_reset_locked(struct aw8697 *aw, bool clear_gun)
{
	lockdep_assert_held(&aw->cmd_lock);
	aw->audio_active = false;
	aw->audio_qhead = 0;
	aw->audio_qtail = 0;
	aw->audio_qcount = 0;
	aw->audio_idle_ticks = 0;
	WRITE_ONCE(aw->audio_cnt, 0);
	if (clear_gun) {
		WRITE_ONCE(aw->gun_type, 0xff);
		WRITE_ONCE(aw->gun_mode, 0);
		WRITE_ONCE(aw->bullet_nr, 0);
	}
}

static enum hrtimer_restart aw8697_audio_timer(struct hrtimer *timer)
{
	struct aw8697 *aw = container_of(timer, struct aw8697, audio_timer);

	guard(spinlock_irqsave)(&aw->cmd_lock);
	if (!aw->audio_active || aw->stopping || aw->suspended)
		return HRTIMER_NORESTART;

	if (aw->audio_qcount) {
		aw->audio_idle_ticks = 0;
		queue_work(aw->wq, &aw->audio_work);
	} else if (++aw->audio_idle_ticks >= AW8697_AUDIO_IDLE_TICKS) {
		aw->audio_active = false;
		return HRTIMER_NORESTART;
	}

	hrtimer_forward_now(timer,
			    ns_to_ktime((u64)AW8697_AUDIO_TIMER_US * NSEC_PER_USEC));
	return HRTIMER_RESTART;
}

static void aw8697_audio_work(struct work_struct *work)
{
	struct aw8697 *aw = container_of(work, struct aw8697, audio_work);
	struct aw8697_audio_ctr ctr = {};
	u8 play_seq[AW8697_SEQ_SIZE] = {};
	u8 play_loop[AW8697_SEQ_SIZE] = {};
	u8 ram_num = 0;
	bool has_ctr = false, feedback_disabled = false, ram_init = false;

	guard(mutex)(&aw->lock);
	scoped_guard(spinlock_irqsave, &aw->cmd_lock) {
		if (aw->stopping || aw->suspended || !aw->audio_active)
			return;

		while (aw->audio_qcount > 2) {
			const struct aw8697_audio_ctr *head =
				&aw->audio_queue[aw->audio_qhead];

			if (head->play != AW8697_HAPTIC_PLAY_NULL ||
			    (head->cmd & AW8697_HAPTIC_CMD_HAPTIC) !=
			    AW8697_HAPTIC_CMD_ENABLE)
				break;
			aw->audio_qhead = (aw->audio_qhead + 1) %
					  AW8697_AUDIO_QUEUE_SIZE;
			aw->audio_qcount--;
		}

		if (aw->audio_qcount) {
			ctr = aw->audio_queue[aw->audio_qhead];
			aw->audio_qhead = (aw->audio_qhead + 1) %
					  AW8697_AUDIO_QUEUE_SIZE;
			aw->audio_qcount--;
			WRITE_ONCE(aw->audio_cnt, ctr.cnt);
			has_ctr = true;
		}
		feedback_disabled = aw->feedback_disabled;
		ram_init = aw->ram_init;
		ram_num = aw->ram_num;
	}

	if (!has_ctr || feedback_disabled || !ram_init)
		return;
	if (aw->rtp_firmware || aw->hw_rtp_gen)
		return;
	if ((ctr.cmd & AW8697_HAPTIC_CMD_HAPTIC) != AW8697_HAPTIC_CMD_ENABLE)
		return;

	switch (ctr.play) {
	case AW8697_HAPTIC_PLAY_ENABLE:
		if (!ctr.wavseq || ctr.wavseq > ram_num)
			return;
		aw8697_stop_hw(aw);
		aw8697_upload_lra(aw, AW8697_LRA_F0);
		play_seq[0] = ctr.wavseq;
		play_loop[0] = ctr.loop & 0x0f;
		aw8697_set_wav_seq_loop(aw, play_seq, play_loop);
		aw8697_set_gain(aw, ctr.gain);
		aw8697_play_mode(aw, AW8697_MODE_RAM);
		aw8697_play_go(aw, true);
		break;
	case AW8697_HAPTIC_PLAY_STOP:
		aw8697_stop_hw(aw);
		break;
	case AW8697_HAPTIC_PLAY_GAIN:
		aw8697_set_gain(aw, ctr.gain);
		break;
	default:
		break;
	}
}

static unsigned int aw8697_calc_osc_trim(u64 theory_us, u64 real_us)
{
	u64 diff;
	unsigned int code, raw;

	if (!theory_us || !real_us || theory_us == real_us)
		return 0;

	diff = real_us > theory_us ? real_us - theory_us : theory_us - real_us;
	if (diff > div_u64(theory_us, 50) || diff < div_u64(theory_us, 1000))
		return 0;

	code = div64_u64(diff * 4000, theory_us);
	code = min(code / 10 + (code % 10 >= 5 ? 1 : 0), 31U);
	raw = real_us > theory_us ? 32 + code : 32 - code;
	return raw > 31 ? raw - 32 : raw + 32;
}

static int aw8697_osc_calibrate(struct aw8697 *aw, bool trim)
{
	const struct firmware *fw __free(firmware) = NULL;
	ktime_t start = 0, now;
	u64 elapsed_us = 0, theory_us;
	size_t offset = 0;
	unsigned int chunk_limit;
	u8 status, dbg, pwm_reg, gain, level;
	int ret;

	ret = firmware_request_nowarn(&fw, aw8697_rtp_name[0], aw->dev);
	if (ret)
		return ret;
	if (!fw->size || fw->size > SZ_4M)
		return -EINVAL;

	aw8697_preempt_async(aw);
	disable_irq(aw->i2c->irq);
	mutex_lock(&aw->lock);

	if (READ_ONCE(aw->suspended) || READ_ONCE(aw->stopping)) {
		ret = -EBUSY;
		goto out_unlock;
	}
	if (!READ_ONCE(aw->ram_init) || !aw->ram_base_addr) {
		ret = -EAGAIN;
		goto out_unlock;
	}

	scoped_guard(spinlock_irqsave, &aw->cmd_lock) {
		gain = aw->gain;
		level = aw->level;
	}

	aw8697_stop_hw(aw);
	ret = aw8697_upload_lra(aw, trim ? AW8697_LRA_ZERO : AW8697_LRA_OSC);
	if (ret)
		goto out_unlock;
	aw8697_set_gain(aw, aw8697_scale_gain(level, gain));
	aw8697_play_mode(aw, AW8697_MODE_RTP);
	aw8697_irq_clear(aw);
	aw8697_play_go(aw, true);

	chunk_limit = min_t(unsigned int, max_t(unsigned int,
						aw->ram_base_addr >> 2, 1U),
			    AW8697_I2C_MAX_XFER);
	for (;;) {
		if (READ_ONCE(aw->stopping)) {
			ret = -EBUSY;
			break;
		}
		ret = aw8697_i2c_read(aw, AW8697_REG_SYSST, &status);
		if (ret)
			break;
		if (!(status & AW8697_BIT_SYSST_FF_AFS) && offset < fw->size) {
			size_t bytes = min_t(size_t, fw->size - offset,
					     chunk_limit);

			if (!start)
				start = ktime_get();
			ret = aw8697_i2c_writes(aw, AW8697_REG_RTP_DATA,
						fw->data + offset, bytes);
			if (ret)
				break;
			offset += bytes;
		}

		ret = aw8697_i2c_read(aw, AW8697_REG_DBGSTAT, &dbg);
		if (ret)
			break;
		now = ktime_get();
		if (start)
			elapsed_us = ktime_us_delta(now, start);
		if (dbg & AW8697_BIT_DBGSTAT_FF_EMPTY)
			break;
		if (elapsed_us > AW8697_OSC_TIMEOUT_US) {
			ret = -ETIMEDOUT;
			break;
		}
		if ((status & AW8697_BIT_SYSST_FF_AFS) || offset >= fw->size)
			usleep_range(200, 400);
		else
			cond_resched();
	}

	aw8697_play_stop(aw);
	aw8697_irq_clear(aw);
	WRITE_ONCE(aw->osc_microsecond, (unsigned long)elapsed_us);

	if (!ret && trim && elapsed_us) {
		ret = aw8697_i2c_read(aw, AW8697_REG_PWMDBG, &pwm_reg);
		if (!ret) {
			unsigned int mode = (pwm_reg >> 5) & 0x3;
			unsigned int rate = mode == 3 ? 12000 :
					    mode == 2 ? 24000 : 48000;
			unsigned int trim_code;

			theory_us = div_u64((u64)fw->size * USEC_PER_SEC, rate);
			trim_code = aw8697_calc_osc_trim(theory_us, elapsed_us);
			if (trim_code) {
				WRITE_ONCE(aw->osc_cali_data, trim_code & 0x3f);
				aw8697_upload_lra(aw, AW8697_LRA_OSC);
			}
		}
	}

out_unlock:
	mutex_unlock(&aw->lock);
	enable_irq(aw->i2c->irq);
	return ret;
}

static int aw8697_feed_rtp(struct aw8697 *aw, unsigned int generation)
{
	size_t max_chunk, bytes;
	u8 status;
	int ret;

	lockdep_assert_held(&aw->lock);
	max_chunk = min_t(size_t,
			  max_t(unsigned int, aw->ram_base_addr >> 2, 1U),
			  AW8697_I2C_MAX_XFER);

	while (aw->rtp_firmware && aw->rtp_cnt < aw->rtp_firmware->size) {
		if (aw8697_rtp_aborted(aw, generation) ||
		    aw->hw_rtp_gen != generation)
			return -ECANCELED;

		ret = aw8697_i2c_read(aw, AW8697_REG_SYSST, &status);
		if (ret)
			return ret;
		if (status & AW8697_BIT_SYSST_FF_AFS)
			break;

		bytes = min_t(size_t, aw->rtp_firmware->size - aw->rtp_cnt,
			      max_chunk);
		ret = aw8697_i2c_writes(aw, AW8697_REG_RTP_DATA,
					aw->rtp_firmware->data + aw->rtp_cnt,
					bytes);
		if (ret)
			return ret;

		aw->rtp_cnt += bytes;
		WRITE_ONCE(aw->rtp_cnt_vis, aw->rtp_cnt);

		if (aw->rtp_cnt < aw->rtp_firmware->size) {
			mutex_unlock(&aw->lock);
			cond_resched();
			mutex_lock(&aw->lock);
			if (aw8697_rtp_aborted(aw, generation) ||
			    aw->hw_rtp_gen != generation ||
			    !aw->rtp_firmware)
				return -ECANCELED;
		}
	}

	if (aw8697_rtp_aborted(aw, generation) ||
	    aw->hw_rtp_gen != generation || !aw->rtp_firmware)
		return -ECANCELED;

	aw8697_set_rtp_aei(aw, aw->rtp_cnt < aw->rtp_firmware->size);
	return 0;
}

static void aw8697_rtp_work(struct work_struct *work)
{
	struct aw8697 *aw = container_of(work, struct aw8697, rtp_work);
	const struct firmware *fw = NULL;
	unsigned int generation = 0, effect = 0, i;
	u8 gain, level, vmax_raw;
	ktime_t deadline;
	size_t fw_size;
	u32 cfg_dirty;
	u64 cmd_seq = 0;
	bool arm;
	int ret;

	scoped_guard(spinlock_irqsave, &aw->cmd_lock) {
		if (aw->stopping || aw->suspended || aw->cancel_rtp)
			return;
		effect = aw->rtp_file_num;
		generation = aw->rtp_generation;
		cmd_seq = aw->cmd_seq;
	}

	if (!effect || effect >= ARRAY_SIZE(aw8697_rtp_name))
		return;

	ret = firmware_request_nowarn(&fw, aw8697_rtp_name[effect], aw->dev);

	mutex_lock(&aw->lock);
	if (aw8697_rtp_aborted(aw, generation))
		goto out;
	if (ret)
		goto stop_err;
	if (!fw->size || fw->size > SZ_4M) {
		ret = -EINVAL;
		goto stop_err;
	}

	scoped_guard(spinlock_irqsave, &aw->cmd_lock) {
		gain = aw->gain;
		level = aw->level;
		vmax_raw = aw->vmax_raw;
		cfg_dirty = aw->cfg_dirty & AW8697_CFG_VMAX;
		aw->cfg_dirty &= ~AW8697_CFG_VMAX;
	}

	aw8697_stop_hw(aw);
	if (cfg_dirty) {
		ret = aw8697_set_vmax(aw, vmax_raw);
		if (ret) {
			scoped_guard(spinlock_irqsave, &aw->cmd_lock)
				aw->cfg_dirty |= AW8697_CFG_VMAX;
			goto stop_err;
		}
	}

	aw8697_irq_clear(aw);
	ret = aw8697_upload_lra(aw, AW8697_LRA_OSC);
	if (ret)
		goto stop_err;
	aw8697_set_gain(aw, aw8697_scale_gain(level, gain));
	aw8697_play_mode(aw, AW8697_MODE_RTP);
	if (aw8697_rtp_aborted(aw, generation)) {
		aw8697_play_mode(aw, AW8697_MODE_STANDBY);
		goto out;
	}

	aw->hw_cmd_seq = cmd_seq;
	aw->hw_rtp_gen = generation;
	aw8697_play_go(aw, true);

	for (i = 0; i < 200; i++) {
		if (aw8697_rtp_aborted(aw, generation) ||
		    aw->hw_rtp_gen != generation)
			goto aborted;
		mutex_unlock(&aw->lock);
		usleep_range(2000, 2500);
		mutex_lock(&aw->lock);
		if (aw8697_rtp_aborted(aw, generation) ||
		    aw->hw_rtp_gen != generation)
			goto aborted;
		if (aw8697_judge_rtp_going(aw))
			break;
	}
	if (i == 200) {
		ret = -ETIMEDOUT;
		goto stop_err;
	}

	fw_size = fw->size;
	aw->rtp_firmware = fw;
	fw = NULL;
	aw->rtp_cnt = 0;
	WRITE_ONCE(aw->rtp_cnt_vis, 0);

	ret = aw8697_feed_rtp(aw, generation);
	if (ret == -ECANCELED)
		goto aborted;
	if (ret)
		goto stop_err;

	deadline = ktime_add_ms(ktime_get(), fw_size / 24 + 100);
	if (!aw->awake) {
		pm_stay_awake(aw->dev);
		aw->awake = true;
	}
	scoped_guard(spinlock_irqsave, &aw->cmd_lock) {
		arm = !aw->stopping && !aw->suspended && !aw->cancel_rtp &&
		      aw->rtp_generation == generation;
		if (arm) {
			aw->deadline = deadline;
			aw->timer_expired = false;
		}
	}
	if (arm)
		hrtimer_start(&aw->timer, deadline, HRTIMER_MODE_ABS);
	else
		goto aborted;
	goto out;

aborted:
	if (aw->hw_rtp_gen == generation)
		aw8697_stop_hw(aw);
	goto out;

stop_err:
	dev_err_ratelimited(aw->dev, "RTP effect %u failed: %d\n", effect, ret);
	aw8697_stop_hw(aw);
	scoped_guard(spinlock_irqsave, &aw->cmd_lock) {
		if (aw->rtp_generation == generation)
			aw->rtp_file_num = 0;
	}
out:
	mutex_unlock(&aw->lock);
	release_firmware(fw);
}

static irqreturn_t aw8697_irq(int irq, void *data)
{
	struct aw8697 *aw = data;
	unsigned int generation;
	u8 status;
	int ret;

	guard(mutex)(&aw->lock);
	if (READ_ONCE(aw->stopping) || READ_ONCE(aw->suspended))
		return IRQ_HANDLED;

	ret = aw8697_i2c_read(aw, AW8697_REG_SYSINT, &status);
	if (ret || !aw->rtp_firmware)
		return IRQ_HANDLED;

	generation = aw->hw_rtp_gen;
	if (aw8697_rtp_aborted(aw, generation)) {
		aw8697_stop_hw(aw);
		return IRQ_HANDLED;
	}

	if (status & (AW8697_BIT_SYSINT_DONEI | AW8697_BIT_SYSINT_UVLI |
		      AW8697_BIT_SYSINT_OCDI | AW8697_BIT_SYSINT_OTI)) {
		aw8697_stop_hw(aw);
	} else if (status & AW8697_BIT_SYSINT_FF_AEI) {
		ret = aw8697_feed_rtp(aw, generation);
		if (ret && aw->hw_rtp_gen == generation)
			aw8697_stop_hw(aw);
	}
	return IRQ_HANDLED;
}

static struct aw8697 *aw8697_from_led(struct device *dev)
{
	struct led_classdev *led = dev_get_drvdata(dev);

	return container_of(led, struct aw8697, vib_dev);
}

static void aw8697_queue_cfg_locked(struct aw8697 *aw, u32 cfg_bit)
{
	lockdep_assert_held(&aw->cmd_lock);
	aw->cfg_dirty |= cfg_bit;
	if (!aw->suspended && !aw->stopping)
		queue_work(aw->wq, &aw->play_work);
}

static void aw8697_brightness_set(struct led_classdev *led,
				  enum led_brightness value)
{
	struct aw8697 *aw = container_of(led, struct aw8697, vib_dev);

	guard(spinlock_irqsave)(&aw->cmd_lock);
	if (aw->stopping || aw->suspended)
		return;

	if (value) {
		if (aw->feedback_disabled || !aw->ram_init)
			return;
		aw8697_cancel_locked(aw);
		aw->pending_cmd = AW8697_CMD_PLAY_RAM;
		queue_work(aw->wq, &aw->play_work);
	} else {
		aw8697_cancel_locked(aw);
		aw->pending_cmd = AW8697_CMD_STOP;
		queue_work(aw->wq, &aw->stop_work);
	}
}

static ssize_t duration_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct aw8697 *aw = aw8697_from_led(dev);
	ktime_t deadline = 0;
	s64 remaining = 0;
	int active;

	scoped_guard(spinlock_irqsave, &aw->cmd_lock) {
		active = aw->state;
		if (active)
			deadline = aw->deadline;
	}
	if (active && deadline)
		remaining = ktime_to_ms(ktime_sub(deadline, ktime_get()));
	return sysfs_emit(buf, "%lld\n", max_t(s64, remaining, 0));
}

static ssize_t duration_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct aw8697 *aw = aw8697_from_led(dev);
	unsigned int ms;
	int ret;

	ret = kstrtouint(buf, 0, &ms);
	if (ret)
		return ret;
	if (ms) {
		guard(spinlock_irqsave)(&aw->cmd_lock);
		aw->duration = ms;
	}
	return count;
}
static DEVICE_ATTR_RW(duration);

static ssize_t activate_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct aw8697 *aw = aw8697_from_led(dev);

	return sysfs_emit(buf, "%d\n", READ_ONCE(aw->state));
}

static ssize_t activate_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct aw8697 *aw = aw8697_from_led(dev);
	bool activate;
	int ret;

	ret = kstrtobool(buf, &activate);
	if (ret)
		return ret;

	guard(spinlock_irqsave)(&aw->cmd_lock);
	if (activate) {
		enum aw8697_cmd cmd;

		if (aw->suspended || aw->stopping)
			return -EBUSY;
		if (aw->feedback_disabled)
			return count;
		if (!aw->duration)
			return -EINVAL;
		if (aw->activate_mode != AW8697_ACTIVATE_CONT_MODE) {
			if (!aw->ram_init)
				return -EAGAIN;
			if (aw->index > aw->ram_num)
				return -ERANGE;
			cmd = AW8697_CMD_PLAY_RAM_LOOP;
		} else {
			cmd = AW8697_CMD_PLAY_CONT;
		}
		aw8697_cancel_locked(aw);
		aw->pending_cmd = cmd;
		WRITE_ONCE(aw->state, 1);
		aw->deadline = ktime_add_ms(ktime_get(), aw->duration);
		queue_work(aw->wq, &aw->play_work);
	} else if (!aw->suspended && !aw->stopping) {
		aw8697_cancel_locked(aw);
		aw->pending_cmd = AW8697_CMD_STOP;
		queue_work(aw->wq, &aw->stop_work);
	}
	return count;
}
static DEVICE_ATTR_RW(activate);

static ssize_t state_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct aw8697 *aw = aw8697_from_led(dev);

	return sysfs_emit(buf, "%d\n", READ_ONCE(aw->state));
}

static ssize_t state_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	return count;
}
static DEVICE_ATTR_RW(state);

static ssize_t activate_mode_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct aw8697 *aw = aw8697_from_led(dev);

	return sysfs_emit(buf, "activate_mode=%u\n",
			  READ_ONCE(aw->activate_mode));
}

static ssize_t activate_mode_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct aw8697 *aw = aw8697_from_led(dev);
	unsigned int mode;
	int ret;

	ret = kstrtouint(buf, 0, &mode);
	if (ret)
		return ret;
	if (mode > AW8697_ACTIVATE_CONT_MODE)
		return -EINVAL;

	guard(spinlock_irqsave)(&aw->cmd_lock);
	WRITE_ONCE(aw->activate_mode, (u8)mode);
	return count;
}
static DEVICE_ATTR_RW(activate_mode);

static ssize_t index_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct aw8697 *aw = aw8697_from_led(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(aw->index));
}

static ssize_t index_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct aw8697 *aw = aw8697_from_led(dev);
	unsigned int index;
	int ret;

	ret = kstrtouint(buf, 0, &index);
	if (ret)
		return ret;
	if (index > AW8697_RAM_WAVE_MAX)
		return -ERANGE;

	guard(spinlock_irqsave)(&aw->cmd_lock);
	if (aw->ram_init && index > aw->ram_num)
		return -ERANGE;

	WRITE_ONCE(aw->index, (u8)index);
	aw->seq[0] = index;
	aw->loop[0] = AW8697_LONG_LOOP;
	aw8697_queue_cfg_locked(aw, AW8697_CFG_WAV);
	return count;
}
static DEVICE_ATTR_RW(index);

static ssize_t level_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct aw8697 *aw = aw8697_from_led(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(aw->level));
}

static ssize_t level_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct aw8697 *aw = aw8697_from_led(dev);
	unsigned int level;
	int ret;

	ret = kstrtouint(buf, 0, &level);
	if (ret)
		return ret;
	if (level > AW8697_LEVEL_MAX)
		level = AW8697_LEVEL_DEFAULT;

	guard(spinlock_irqsave)(&aw->cmd_lock);
	WRITE_ONCE(aw->level, (u8)level);
	aw8697_queue_cfg_locked(aw, AW8697_CFG_GAIN);
	return count;
}
static DEVICE_ATTR_RW(level);

static ssize_t haptic_feedback_disable_show(struct device *dev,
					    struct device_attribute *attr,
					    char *buf)
{
	struct aw8697 *aw = aw8697_from_led(dev);

	return sysfs_emit(buf, "%u\n",
			  READ_ONCE(aw->feedback_disabled) ? 1U : 0U);
}

static ssize_t haptic_feedback_disable_store(struct device *dev,
					     struct device_attribute *attr,
					     const char *buf, size_t count)
{
	struct aw8697 *aw = aw8697_from_led(dev);
	bool disable;
	int ret;

	ret = kstrtobool(buf, &disable);
	if (ret)
		return ret;

	guard(spinlock_irqsave)(&aw->cmd_lock);
	WRITE_ONCE(aw->feedback_disabled, disable);
	if (disable && !aw->suspended && !aw->stopping) {
		aw8697_cancel_locked(aw);
		aw->pending_cmd = AW8697_CMD_STOP;
		queue_work(aw->wq, &aw->stop_work);
	}
	return count;
}
static DEVICE_ATTR_RW(haptic_feedback_disable);

static int aw8697_measure_f0(struct aw8697 *aw, u32 *f0)
{
	int ret = -EBUSY;

	if (!READ_ONCE(aw->suspended) && !READ_ONCE(aw->stopping))
		aw8697_preempt_async(aw);

	guard(mutex)(&aw->lock);
	if (!READ_ONCE(aw->suspended) && !READ_ONCE(aw->stopping)) {
		aw8697_stop_hw(aw);
		ret = aw8697_upload_lra(aw, AW8697_LRA_F0);
		if (!ret)
			ret = aw8697_get_f0(aw);
		aw8697_play_stop(aw);
	}
	*f0 = aw->f0;
	return ret;
}

static ssize_t rf_hz_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct aw8697 *aw = aw8697_from_led(dev);
	u32 f0;
	int ret;

	ret = aw8697_measure_f0(aw, &f0);
	if (ret)
		return ret;

	WRITE_ONCE(aw->ram_hz, f0 / 10);
	return sysfs_emit(buf, "%u\n", f0 / 10);
}

static ssize_t rf_hz_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct aw8697 *aw = aw8697_from_led(dev);
	u32 hz;
	int ret;

	ret = kstrtou32(buf, 0, &hz);
	if (ret)
		return ret;

	WRITE_ONCE(aw->ram_hz, hz);
	return count;
}
static DEVICE_ATTR_RW(rf_hz);

static ssize_t ram_update_show(struct device *dev, struct device_attribute *attr,
			       char *buf)
{
	return sysfs_emit(buf, "sram update mode\n");
}

static ssize_t ram_update_store(struct device *dev, struct device_attribute *attr,
				const char *buf, size_t count)
{
	const struct firmware *fw __free(firmware) = NULL;
	struct aw8697 *aw = aw8697_from_led(dev);
	const char *name;
	u32 val;
	int ret;

	ret = kstrtou32(buf, 0, &val);
	if (ret)
		return ret;
	if (!val)
		return count;

	name = aw8697_ram_name(READ_ONCE(aw->ram_hz));
	ret = firmware_request_nowarn(&fw, name, aw->dev);
	if (ret)
		return ret;

	guard(mutex)(&aw->lock);
	if (READ_ONCE(aw->suspended) || READ_ONCE(aw->stopping))
		return -EBUSY;

	ret = aw8697_ram_load(aw, fw);
	if (ret)
		return ret;

	return count;
}
static DEVICE_ATTR_RW(ram_update);

static ssize_t cali_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	u32 f0;

	aw8697_measure_f0(aw8697_from_led(dev), &f0);
	return sysfs_emit(buf, "aw8697 cali f0 = %u\n", f0);
}

static ssize_t cali_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct aw8697 *aw = aw8697_from_led(dev);
	unsigned int val;
	int ret;

	ret = kstrtouint(buf, 0, &val);
	if (ret)
		return ret;
	if (!val)
		return count;

	aw8697_preempt_async(aw);
	guard(mutex)(&aw->lock);
	if (READ_ONCE(aw->suspended) || READ_ONCE(aw->stopping))
		return -EBUSY;
	aw8697_stop_hw(aw);
	aw8697_calibrate(aw);
	return count;
}
static DEVICE_ATTR_RW(cali);

static ssize_t f0_cali_data_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct aw8697 *aw = aw8697_from_led(dev);

	return sysfs_emit(buf, "0x%02x\n", READ_ONCE(aw->f0_cali_data));
}

static ssize_t f0_cali_data_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct aw8697 *aw = aw8697_from_led(dev);
	u8 cali;
	int ret;

	ret = kstrtou8(buf, 0, &cali);
	if (ret)
		return ret;
	if (cali > 0x3f)
		return -ERANGE;

	guard(spinlock_irqsave)(&aw->cmd_lock);
	WRITE_ONCE(aw->f0_cali_data, cali);
	aw8697_queue_cfg_locked(aw, AW8697_CFG_F0_CALI);
	return count;
}
static DEVICE_ATTR_RW(f0_cali_data);

static ssize_t haptic_osc_data_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct aw8697 *aw = aw8697_from_led(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(aw->osc_cali_data));
}

static ssize_t haptic_osc_data_store(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
	struct aw8697 *aw = aw8697_from_led(dev);
	u8 trim;
	int ret;

	ret = kstrtou8(buf, 0, &trim);
	if (ret)
		return ret;
	if (trim > 0x3f)
		return -ERANGE;

	/* RAM playback shares the trim register, so apply this at RTP start. */
	guard(mutex)(&aw->lock);
	WRITE_ONCE(aw->osc_cali_data, trim);
	return count;
}
static DEVICE_ATTR_RW(haptic_osc_data);

static ssize_t osc_cali_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct aw8697 *aw = aw8697_from_led(dev);

	return sysfs_emit(buf, "%lu\n", READ_ONCE(aw->osc_microsecond));
}

static ssize_t osc_cali_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct aw8697 *aw = aw8697_from_led(dev);
	unsigned int mode;
	int ret;

	ret = kstrtouint(buf, 0, &mode);
	if (ret)
		return ret;

	if (mode == 1)
		ret = aw8697_osc_calibrate(aw, false);
	else if (mode == 2 || mode == 3)
		ret = aw8697_osc_calibrate(aw, true);
	else
		return -EINVAL;

	return ret ?: count;
}
static DEVICE_ATTR_RW(osc_cali);

static ssize_t gain_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	struct aw8697 *aw = aw8697_from_led(dev);

	return sysfs_emit(buf, "0x%02x\n", READ_ONCE(aw->gain));
}

static ssize_t gain_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct aw8697 *aw = aw8697_from_led(dev);
	u8 gain;
	int ret;

	ret = kstrtou8(buf, 0, &gain);
	if (ret)
		return ret;

	guard(spinlock_irqsave)(&aw->cmd_lock);
	WRITE_ONCE(aw->gain, gain);
	aw8697_queue_cfg_locked(aw, AW8697_CFG_GAIN);
	return count;
}
static DEVICE_ATTR_RW(gain);

static ssize_t vmax_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	struct aw8697 *aw = aw8697_from_led(dev);

	return sysfs_emit(buf, "0x%02x\n", READ_ONCE(aw->vmax_raw));
}

static ssize_t vmax_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct aw8697 *aw = aw8697_from_led(dev);
	u8 raw;
	int ret;

	ret = kstrtou8(buf, 0, &raw);
	if (ret)
		return ret;
	if (raw > AW8697_VMAX_RAW_MAX)
		return -ERANGE;

	guard(spinlock_irqsave)(&aw->cmd_lock);
	WRITE_ONCE(aw->vmax_raw, raw);
	WRITE_ONCE(aw->vmax_mv, aw8697_vmax_raw_to_mv(raw));
	aw8697_queue_cfg_locked(aw, AW8697_CFG_VMAX);
	return count;
}
static DEVICE_ATTR_RW(vmax);

static ssize_t vmax_mv_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct aw8697 *aw = aw8697_from_led(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(aw->vmax_mv));
}

static ssize_t vmax_mv_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct aw8697 *aw = aw8697_from_led(dev);
	unsigned int mv;
	u8 raw;
	int ret;

	ret = kstrtouint(buf, 0, &mv);
	if (ret)
		return ret;
	if (!mv || mv > AW8697_VMAX_MAX_MV)
		return -ERANGE;

	raw = aw8697_vmax_mv_to_raw(mv);
	guard(spinlock_irqsave)(&aw->cmd_lock);
	WRITE_ONCE(aw->vmax_raw, raw);
	WRITE_ONCE(aw->vmax_mv, mv);
	aw8697_queue_cfg_locked(aw, AW8697_CFG_VMAX);
	return count;
}
static DEVICE_ATTR_RW(vmax_mv);

static ssize_t seq_show(struct device *dev, struct device_attribute *attr,
			char *buf)
{
	struct aw8697 *aw = aw8697_from_led(dev);
	u8 seq[AW8697_SEQ_SIZE];
	ssize_t len = 0;
	unsigned int i;

	scoped_guard(spinlock_irqsave, &aw->cmd_lock)
		memcpy(seq, aw->seq, sizeof(seq));
	for (i = 0; i < AW8697_SEQ_SIZE; i++)
		len += sysfs_emit_at(buf, len, "seq%u = %u\n", i + 1, seq[i]);
	return len;
}

static ssize_t seq_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct aw8697 *aw = aw8697_from_led(dev);
	unsigned int slot, wave;

	if (sscanf(buf, "%x %x", &slot, &wave) != 2)
		return -EINVAL;
	if (slot >= AW8697_SEQ_SIZE || wave > AW8697_RAM_WAVE_MAX)
		return -ERANGE;

	guard(spinlock_irqsave)(&aw->cmd_lock);
	if (aw->ram_init && wave > aw->ram_num)
		return -ERANGE;
	aw->seq[slot] = wave;
	return count;
}
static DEVICE_ATTR_RW(seq);

static ssize_t loop_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	struct aw8697 *aw = aw8697_from_led(dev);
	u8 loop_arr[AW8697_SEQ_SIZE];
	ssize_t len = 0;
	unsigned int i;

	scoped_guard(spinlock_irqsave, &aw->cmd_lock)
		memcpy(loop_arr, aw->loop, sizeof(loop_arr));
	for (i = 0; i < AW8697_SEQ_SIZE; i++)
		len += sysfs_emit_at(buf, len, "seq%u loop: 0x%02x\n",
				     i + 1, loop_arr[i]);
	return len;
}

static ssize_t loop_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct aw8697 *aw = aw8697_from_led(dev);
	unsigned int slot, repeat;

	if (sscanf(buf, "%x %x", &slot, &repeat) != 2)
		return -EINVAL;
	if (slot >= AW8697_SEQ_SIZE || repeat > AW8697_LONG_LOOP)
		return -ERANGE;

	guard(spinlock_irqsave)(&aw->cmd_lock);
	aw->loop[slot] = repeat;
	return count;
}
static DEVICE_ATTR_RW(loop);

static ssize_t ignore_store_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct aw8697 *aw = aw8697_from_led(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(aw->ignore_sync) ? 1U : 0U);
}

static ssize_t ignore_store_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct aw8697 *aw = aw8697_from_led(dev);
	bool ignore;
	int ret;

	ret = kstrtobool(buf, &ignore);
	if (ret)
		return ret;

	guard(spinlock_irqsave)(&aw->cmd_lock);
	WRITE_ONCE(aw->ignore_sync, ignore);
	return count;
}
static DEVICE_ATTR_RW(ignore_store);
static DEVICE_ATTR(ignore_sync, 0644, ignore_store_show, ignore_store_store);
static DEVICE_ATTR(waveform_index, 0644, index_show, index_store);

static ssize_t rtp_show(struct device *dev, struct device_attribute *attr,
			char *buf)
{
	struct aw8697 *aw = aw8697_from_led(dev);

	return sysfs_emit(buf, "rtp play: %u\n", READ_ONCE(aw->rtp_cnt_vis));
}

static ssize_t rtp_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct aw8697 *aw = aw8697_from_led(dev);
	unsigned int effect;
	int ret;

	ret = kstrtouint(buf, 0, &effect);
	if (ret)
		return ret;
	if (effect >= ARRAY_SIZE(aw8697_rtp_name) &&
	    effect != AW8697_RTP_AUDIO_READY)
		return -ERANGE;

	guard(spinlock_irqsave)(&aw->cmd_lock);
	if (aw->feedback_disabled)
		return count;
	if (aw->suspended || aw->stopping || !aw->ram_init)
		return -EAGAIN;

	if (effect == AW8697_RTP_AUDIO_READY) {
		if (aw->rtp_file_num || !aw->pending_rtp)
			return count;
		effect = aw->pending_rtp;
	} else if (effect && !aw->ignore_sync &&
		   effect != AW8697_RTP_FACTORY_NORMAL &&
		   effect != AW8697_RTP_FACTORY_HOT) {
		aw->pending_rtp = effect;
		return count;
	}

	aw->pending_rtp = 0;
	aw8697_cancel_locked(aw);

	if (effect) {
		aw->pending_cmd = AW8697_CMD_NONE;
		aw->cancel_rtp = false;
		aw->rtp_file_num = effect;
		queue_work(aw->wq, &aw->rtp_work);
	} else {
		aw->pending_cmd = AW8697_CMD_STOP;
		queue_work(aw->wq, &aw->stop_work);
	}
	return count;
}
static DEVICE_ATTR_RW(rtp);

static u8 aw8697_reg_access(unsigned int reg)
{
	if (reg <= 0x02 || reg == 0x30)
		return AW8697_REG_RD;
	if ((reg >= 0x03 && reg <= 0x1c) ||
	    (reg >= 0x20 && reg <= 0x2f) ||
	    (reg >= 0x31 && reg <= 0x42) ||
	    (reg >= 0x46 && reg <= 0x4d) ||
	    reg == 0x5b ||
	    (reg >= 0x5d && reg <= 0x6b) ||
	    reg == 0x6d ||
	    (reg >= 0x6f && reg <= 0x7f))
		return AW8697_REG_RW;
	return 0;
}

static ssize_t register_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct aw8697 *aw = aw8697_from_led(dev);
	ssize_t len = 0;
	unsigned int i;
	u8 val;
	int ret;

	guard(mutex)(&aw->lock);
	if (READ_ONCE(aw->suspended) || READ_ONCE(aw->stopping))
		return -EBUSY;

	for (i = 0; i < AW8697_REG_MAX; i++) {
		if (!(aw8697_reg_access(i) & AW8697_REG_RD))
			continue;
		ret = aw8697_i2c_read(aw, (u8)i, &val);
		if (ret)
			return ret;
		len += sysfs_emit_at(buf, len, "reg:0x%02x=0x%02x\n", i, val);
	}
	return len;
}

static ssize_t register_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct aw8697 *aw = aw8697_from_led(dev);
	unsigned int reg, val;
	int ret;

	if (sscanf(buf, "%x %x", &reg, &val) != 2)
		return -EINVAL;
	if (reg >= AW8697_REG_MAX || val > 0xff)
		return -ERANGE;
	if (!(aw8697_reg_access(reg) & AW8697_REG_WR))
		return -EACCES;

	guard(mutex)(&aw->lock);
	if (READ_ONCE(aw->suspended) || READ_ONCE(aw->stopping))
		return -EBUSY;

	ret = aw8697_i2c_write(aw, (u8)reg, (u8)val);
	if (ret)
		return ret;
	aw8697_invalidate_reg_cache(aw);
	return count;
}
static DEVICE_ATTR_RW(register);

static ssize_t haptic_audio_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct aw8697 *aw = aw8697_from_led(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(aw->audio_cnt));
}

static ssize_t haptic_audio_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct aw8697 *aw = aw8697_from_led(dev);
	unsigned int databuf[6];
	struct aw8697_audio_ctr ctr;
	bool stop = false;
	unsigned int i;

	if (sscanf(buf, "%u %u %u %u %u %u", &databuf[0], &databuf[1],
		   &databuf[2], &databuf[3], &databuf[4], &databuf[5]) != 6)
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(databuf); i++) {
		if (databuf[i] > 0xff)
			return -ERANGE;
	}

	ctr.cnt = databuf[0];
	ctr.cmd = databuf[1];
	ctr.play = databuf[2];
	ctr.wavseq = databuf[3];
	ctr.loop = databuf[4];
	ctr.gain = databuf[5];

	scoped_guard(spinlock_irqsave, &aw->cmd_lock) {
		if (ctr.cmd == AW8697_HAPTIC_CMD_STOP) {
			stop = true;
			aw8697_audio_reset_locked(aw, true);
			if (!aw->suspended && !aw->stopping && !aw->rtp_file_num) {
				aw->pending_cmd = AW8697_CMD_STOP;
				queue_work(aw->wq, &aw->stop_work);
			}
		} else {
			if (aw->suspended || aw->stopping)
				return -EBUSY;
			if (aw->feedback_disabled || !aw->ram_init ||
			    aw->rtp_file_num)
				return count;

			if (aw->audio_qcount == AW8697_AUDIO_QUEUE_SIZE) {
				aw->audio_qhead = (aw->audio_qhead + 1) %
						  AW8697_AUDIO_QUEUE_SIZE;
				aw->audio_qcount--;
			}
			aw->audio_queue[aw->audio_qtail] = ctr;
			aw->audio_qtail = (aw->audio_qtail + 1) %
					  AW8697_AUDIO_QUEUE_SIZE;
			aw->audio_qcount++;
			aw->audio_idle_ticks = 0;
			if (!aw->audio_active) {
				aw->audio_active = true;
				hrtimer_start(&aw->audio_timer,
					      ns_to_ktime((u64)AW8697_AUDIO_DELAY_US *
							  NSEC_PER_USEC),
					      HRTIMER_MODE_REL);
			}
		}
	}

	if (stop) {
		hrtimer_cancel(&aw->audio_timer);
		guard(spinlock_irqsave)(&aw->cmd_lock);
		if (aw->audio_active && !aw->stopping && !aw->suspended &&
		    !hrtimer_active(&aw->audio_timer))
			hrtimer_start(&aw->audio_timer,
				      ns_to_ktime((u64)AW8697_AUDIO_DELAY_US *
						  NSEC_PER_USEC),
				      HRTIMER_MODE_REL);
	}

	return count;
}
static DEVICE_ATTR_RW(haptic_audio);

static ssize_t gun_type_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct aw8697 *aw = aw8697_from_led(dev);

	return sysfs_emit(buf, "0x%02x\n", READ_ONCE(aw->gun_type));
}

static ssize_t gun_type_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct aw8697 *aw = aw8697_from_led(dev);
	unsigned int val;
	int ret;

	ret = kstrtouint(buf, 0, &val);
	if (ret)
		return ret;

	guard(spinlock_irqsave)(&aw->cmd_lock);
	WRITE_ONCE(aw->gun_type, val);
	return count;
}
static DEVICE_ATTR_RW(gun_type);

static ssize_t bullet_nr_show(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	struct aw8697 *aw = aw8697_from_led(dev);

	return sysfs_emit(buf, "0x%02x\n", READ_ONCE(aw->bullet_nr));
}

static ssize_t bullet_nr_store(struct device *dev,
			       struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct aw8697 *aw = aw8697_from_led(dev);
	unsigned int val;
	int ret;

	ret = kstrtouint(buf, 0, &val);
	if (ret)
		return ret;

	guard(spinlock_irqsave)(&aw->cmd_lock);
	WRITE_ONCE(aw->bullet_nr, val);
	return count;
}
static DEVICE_ATTR_RW(bullet_nr);

static ssize_t gun_mode_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct aw8697 *aw = aw8697_from_led(dev);

	return sysfs_emit(buf, "0x%02x\n", READ_ONCE(aw->gun_mode));
}

static ssize_t gun_mode_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct aw8697 *aw = aw8697_from_led(dev);
	unsigned int val;
	int ret;

	ret = kstrtouint(buf, 0, &val);
	if (ret)
		return ret;

	guard(spinlock_irqsave)(&aw->cmd_lock);
	WRITE_ONCE(aw->gun_mode, val);
	return count;
}
static DEVICE_ATTR_RW(gun_mode);

static struct attribute *aw8697_attrs[] = {
	&dev_attr_activate.attr,
	&dev_attr_activate_mode.attr,
	&dev_attr_bullet_nr.attr,
	&dev_attr_cali.attr,
	&dev_attr_duration.attr,
	&dev_attr_f0_cali_data.attr,
	&dev_attr_gain.attr,
	&dev_attr_gun_mode.attr,
	&dev_attr_gun_type.attr,
	&dev_attr_haptic_audio.attr,
	&dev_attr_haptic_feedback_disable.attr,
	&dev_attr_haptic_osc_data.attr,
	&dev_attr_ignore_store.attr,
	&dev_attr_ignore_sync.attr,
	&dev_attr_index.attr,
	&dev_attr_level.attr,
	&dev_attr_loop.attr,
	&dev_attr_osc_cali.attr,
	&dev_attr_ram_update.attr,
	&dev_attr_register.attr,
	&dev_attr_rf_hz.attr,
	&dev_attr_rtp.attr,
	&dev_attr_seq.attr,
	&dev_attr_state.attr,
	&dev_attr_vmax.attr,
	&dev_attr_vmax_mv.attr,
	&dev_attr_waveform_index.attr,
	NULL
};
ATTRIBUTE_GROUPS(aw8697);

static void aw8697_destroy_wq(void *data)
{
	struct aw8697 *aw = data;

	destroy_workqueue(aw->wq);
	aw->wq = NULL;
}

static void aw8697_release(void *data)
{
	struct aw8697 *aw = data;

	scoped_guard(spinlock_irqsave, &aw->cmd_lock) {
		if (aw->stopping)
			return;
		WRITE_ONCE(aw->stopping, true);
		aw->pending_rtp = 0;
		aw8697_audio_reset_locked(aw, true);
		aw8697_cancel_locked(aw);
		aw->pending_cmd = AW8697_CMD_NONE;
	}

	hrtimer_cancel(&aw->timer);
	hrtimer_cancel(&aw->audio_timer);
	cancel_delayed_work_sync(&aw->ram_work);
	cancel_work_sync(&aw->rtp_work);
	cancel_work_sync(&aw->play_work);
	cancel_work_sync(&aw->stop_work);
	cancel_work_sync(&aw->audio_work);

	guard(mutex)(&aw->lock);
	aw8697_stop_hw(aw);
	aw8697_invalidate_reg_cache(aw);
	gpiod_set_value_cansleep(aw->reset_gpio, 1);
}

static int aw8697_hw_init(struct aw8697 *aw)
{
	u8 f_pre[2];
	int ret;

	guard(mutex)(&aw->lock);
	aw8697_offset_cali(aw);
	aw8697_play_mode(aw, AW8697_MODE_STANDBY);
	aw8697_i2c_write_bits(aw, AW8697_REG_PWMDBG,
			      AW8697_BIT_PWMDBG_PWM_MODE,
			      AW8697_BIT_PWMDBG_PWM_24K);

	aw8697_set_bstdbg(aw, aw8697_bstdbg);
	aw8697_i2c_write(aw, AW8697_REG_TSET, AW8697_TSET);
	aw8697_i2c_write(aw, AW8697_REG_R_SPARE, AW8697_R_SPARE);
	aw8697_i2c_write_bits(aw, AW8697_REG_ANADBG, AW8697_BIT_ANADBG_IOC,
			      AW8697_BIT_ANADBG_IOC_4P65A);
	aw8697_i2c_write_bits(aw, AW8697_REG_ANACTRL,
			      AW8697_BIT_ANACTRL_LRA_SRC,
			      AW8697_BIT_ANACTRL_LRA_SRC);
	aw8697_i2c_writes(aw, AW8697_REG_BEMF_VTHH_H, aw8697_bemf_cfg,
			  sizeof(aw8697_bemf_cfg));
	put_unaligned_be16(1000000000U / (AW8697_F0_PRE * AW8697_F0_COEFF),
			   f_pre);
	aw8697_i2c_writes(aw, AW8697_REG_F_PRE_H, f_pre, sizeof(f_pre));
	aw8697_i2c_write_bits(aw, AW8697_REG_PWMPRC, AW8697_BIT_PWMPRC_PRC, 0);
	aw8697_i2c_write(aw, AW8697_REG_PRLVL,
			 AW8697_BIT_PRLVL_PR_EN | AW8697_PRLVL_DEFAULT);
	aw8697_i2c_write(aw, AW8697_REG_PRTIME, AW8697_PRTIME_DEFAULT);

	aw8697_i2c_update_cached(aw, AW8697_REG_BSTCFG,
				 AW8697_BIT_BSTCFG_PEAKCUR,
				 AW8697_BIT_BSTCFG_PEAKCUR_3P5A,
				 &aw->cache.bstcfg, AW8697_CACHE_BSTCFG);
	aw8697_i2c_write_bits(aw, AW8697_REG_BST_AUTO,
			      AW8697_BIT_BST_AUTO_SW, 0);
	aw8697_vbat_mode_config(aw, true);
	aw8697_set_gain(aw, aw8697_scale_gain(aw->level, aw->gain));
	ret = aw8697_set_vmax(aw, aw->vmax_raw);
	if (ret)
		return ret;

	aw8697_calibrate(aw);
	aw8697_set_rtp_aei(aw, false);
	aw8697_irq_clear(aw);
	aw8697_i2c_write_bits(aw, AW8697_REG_DBGCTRL,
			      AW8697_BIT_DBGCTRL_INT_EDGE,
			      AW8697_BIT_DBGCTRL_INT_EDGE);
	return aw8697_update_sysintm(aw,
				     AW8697_BIT_SYSINTM_BSTERR |
				     AW8697_BIT_SYSINTM_OV |
				     AW8697_BIT_SYSINTM_UVLO |
				     AW8697_BIT_SYSINTM_OCD |
				     AW8697_BIT_SYSINTM_OT |
				     AW8697_BIT_SYSINTM_DONE,
				     AW8697_BIT_SYSINTM_BSTERR |
				     AW8697_BIT_SYSINTM_OV);
}

static int aw8697_probe(struct i2c_client *i2c)
{
	struct device *dev = &i2c->dev;
	struct aw8697 *aw;
	int ret;

	if (!i2c_check_functionality(i2c->adapter, I2C_FUNC_I2C) || i2c->irq <= 0)
		return -ENODEV;

	aw = devm_kzalloc(dev, sizeof(*aw), GFP_KERNEL);
	if (!aw)
		return -ENOMEM;

	aw->dev = dev;
	aw->i2c = i2c;
	aw->ram_hz = AW8697_F0_PRE / 10;
	aw->duration = 100;
	aw->seq[0] = 1;
	aw->index = AW8697_LONG_WAVE;
	aw->activate_mode = AW8697_ACTIVATE_RAM_MODE;
	aw->level = AW8697_LEVEL_DEFAULT;
	aw->gain = 0x80;
	aw->vmax_raw = AW8697_VMAX_RAW_DEFAULT;
	aw->vmax_mv = aw8697_vmax_raw_to_mv(aw->vmax_raw);
	aw->gun_type = 0xff;
	aw->bullet_nr = 0;

	spin_lock_init(&aw->cmd_lock);
	ret = devm_mutex_init(dev, &aw->lock);
	if (ret)
		return ret;

	hrtimer_setup(&aw->timer, aw8697_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_ABS);
	hrtimer_setup(&aw->audio_timer, aw8697_audio_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);
	INIT_WORK(&aw->play_work, aw8697_play_work);
	INIT_WORK(&aw->stop_work, aw8697_stop_work);
	INIT_WORK(&aw->rtp_work, aw8697_rtp_work);
	INIT_WORK(&aw->audio_work, aw8697_audio_work);
	INIT_DELAYED_WORK(&aw->ram_work, aw8697_ram_work);
	i2c_set_clientdata(i2c, aw);

	aw->wq = alloc_ordered_workqueue("aw8697", WQ_HIGHPRI | WQ_FREEZABLE);
	if (!aw->wq)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev, aw8697_destroy_wq, aw);
	if (ret)
		return ret;

	aw->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(aw->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(aw->reset_gpio),
				     "failed to get reset GPIO\n");

	scoped_guard(mutex, &aw->lock) {
		ret = aw8697_identify(aw);
		if (ret)
			return dev_err_probe(dev, ret,
					     "AW8697 identification failed\n");

		ret = aw8697_i2c_write(aw, AW8697_REG_ID, AW8697_SOFT_RESET);
		if (ret)
			return ret;
		aw8697_invalidate_reg_cache(aw);
		usleep_range(3000, 3500);
	}

	ret = devm_device_init_wakeup(dev);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, aw8697_release, aw);
	if (ret)
		return ret;

	ret = aw8697_hw_init(aw);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, i2c->irq, NULL, aw8697_irq,
					IRQF_ONESHOT, dev_name(dev), aw);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request IRQ\n");

	aw->vib_dev.name = "vibrator";
	aw->vib_dev.max_brightness = 1;
	aw->vib_dev.groups = aw8697_groups;
	aw->vib_dev.brightness_set = aw8697_brightness_set;
	ret = devm_led_classdev_register(dev, &aw->vib_dev);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to register vibrator LED\n");

	queue_delayed_work(aw->wq, &aw->ram_work, 0);
	return 0;
}

static int aw8697_suspend(struct device *dev)
{
	struct aw8697 *aw = dev_get_drvdata(dev);

	scoped_guard(spinlock_irqsave, &aw->cmd_lock) {
		WRITE_ONCE(aw->suspended, true);
		aw->pending_rtp = 0;
		aw8697_audio_reset_locked(aw, false);
		aw8697_cancel_locked(aw);
		aw->pending_cmd = AW8697_CMD_NONE;
	}

	hrtimer_cancel(&aw->timer);
	hrtimer_cancel(&aw->audio_timer);

	guard(mutex)(&aw->lock);
	aw8697_stop_hw(aw);
	aw8697_invalidate_reg_cache(aw);
	return 0;
}

static int aw8697_resume(struct device *dev)
{
	struct aw8697 *aw = dev_get_drvdata(dev);
	u8 seq[AW8697_SEQ_SIZE], loop_arr[AW8697_SEQ_SIZE];
	u8 vmax_raw, gain, level;
	bool need_ram;
	u32 cfg_dirty;
	int ret;

	guard(mutex)(&aw->lock);
	aw8697_invalidate_reg_cache(aw);

	scoped_guard(spinlock_irqsave, &aw->cmd_lock) {
		cfg_dirty = aw->cfg_dirty;
		aw->cfg_dirty = 0;
		vmax_raw = aw->vmax_raw;
		gain = aw->gain;
		level = aw->level;
		memcpy(seq, aw->seq, sizeof(seq));
		memcpy(loop_arr, aw->loop, sizeof(loop_arr));
	}

	if (cfg_dirty & AW8697_CFG_VMAX) {
		ret = aw8697_set_vmax(aw, vmax_raw);
		if (ret) {
			guard(spinlock_irqsave)(&aw->cmd_lock);
			aw->cfg_dirty |= cfg_dirty;
			return ret;
		}
	}
	if (cfg_dirty & AW8697_CFG_GAIN)
		aw8697_set_gain(aw, aw8697_scale_gain(level, gain));
	if (cfg_dirty & AW8697_CFG_F0_CALI)
		aw8697_upload_lra(aw, AW8697_LRA_F0);
	if (cfg_dirty & AW8697_CFG_WAV)
		aw8697_set_wav_seq_loop(aw, seq, loop_arr);

	scoped_guard(spinlock_irqsave, &aw->cmd_lock) {
		WRITE_ONCE(aw->suspended, false);
		need_ram = !aw->ram_init && !aw->stopping;
	}
	if (need_ram) {
		aw->ram_attempts = 0;
		mod_delayed_work(aw->wq, &aw->ram_work, 0);
	}
	return 0;
}
static DEFINE_SIMPLE_DEV_PM_OPS(aw8697_pm_ops, aw8697_suspend, aw8697_resume);

static void aw8697_shutdown(struct i2c_client *i2c)
{
	aw8697_release(i2c_get_clientdata(i2c));
}

static const struct of_device_id aw8697_of_match[] = {
	{ .compatible = "oneplus,guacamole-aw8697" },
	{ .compatible = "" }
};
MODULE_DEVICE_TABLE(of, aw8697_of_match);

static struct i2c_driver aw8697_driver = {
	.driver = {
		.name = "awinic-aw8697",
		.of_match_table = aw8697_of_match,
		.pm = pm_sleep_ptr(&aw8697_pm_ops),
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = aw8697_probe,
	.shutdown = aw8697_shutdown,
};

void aw8697_stop_vibration(struct device_node *np)
{
	struct i2c_client *i2c;
	struct device *dev;

	if (!np)
		return;

	i2c = of_find_i2c_device_by_node(np);
	if (!i2c)
		return;

	dev = &i2c->dev;
	scoped_guard(device, dev) {
		if (dev->driver == &aw8697_driver.driver && device_is_bound(dev)) {
			struct aw8697 *aw = i2c_get_clientdata(i2c);

			led_set_brightness(&aw->vib_dev, LED_OFF);
		}
	}
	put_device(dev);
}
EXPORT_SYMBOL_GPL(aw8697_stop_vibration);

module_i2c_driver(aw8697_driver);

MODULE_DESCRIPTION("Awinic AW8697 haptics for the OnePlus 7 Pro");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE("aw8697_haptic_166.bin");
MODULE_FIRMWARE("aw8697_haptic_168.bin");
MODULE_FIRMWARE("aw8697_haptic_170.bin");
MODULE_FIRMWARE("aw8697_haptic_172.bin");
MODULE_FIRMWARE("aw8697_haptic_174.bin");
