// SPDX-License-Identifier: GPL-2.0
/*
 * Awinic high voltage LRA haptic driver
 *
 * Copyright (c) 2021-2023 awinic. All Rights Reserved.
 *
 * Author: Ethan <renzhiqiang@awinic.com>
 */

#include <linux/cleanup.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/limits.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/sched.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include "haptic_hv.h"
#include "haptic_hv_reg.h"

#define AW8697_RTP_AUDIO_READY	1024
#define AW8697_RTP_FACTORY_HOT	75
#define AW8697_RTP_FACTORY_NORMAL	76
#define AW8697_LONG_WAVE	10
#define AW8697_RAM_HEADER_SIZE	4
#define AW8697_LONG_LOOP	15
#define AW8697_RAM_RETRIES	30
#define AW8697_RAM_MAX_ADDR	0x1fff
#define AW8697_RAM_WAVE_MAX	127
#define AW8697_LEVEL_DEFAULT	3
#define AW8697_LEVEL_MAX	10
#define AW8697_VMAX_RAW_DEFAULT	0x11
#define AW8697_VMAX_RAW_MAX	0x1f
#define AW8697_VMAX_MIN_MV	6000U
#define AW8697_VMAX_STEP_MV	142U
#define AW8697_VMAX_MAX_MV	10500U
#define AW8697_QTI_VMAX_MAX_MV	3596U
#define AW8697_OSC_TIMEOUT_US	5000000U

static const char aw8697_ram_name[] = "aw8697_haptic_170.bin";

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

int haptic_hv_i2c_reads(struct aw_haptic *aw_haptic, u8 reg_addr, u8 *buf, u32 len)
{
	int ret;
	struct i2c_msg msg[] = {
		[0] = {
			.addr = aw_haptic->i2c->addr,
			.flags = 0,
			.len = sizeof(u8),
			.buf = &reg_addr,
			},
		[1] = {
			.addr = aw_haptic->i2c->addr,
			.flags = I2C_M_RD,
			.len = len,
			.buf = buf,
			},
	};

	ret = i2c_transfer(aw_haptic->i2c->adapter, msg, ARRAY_SIZE(msg));
	if (ret < 0) {
		aw_err("transfer failed.");
		return ret;
	} else if (ret != ARRAY_SIZE(msg)) {
		aw_err("transfer failed(size error).");
		return -ENXIO;
	}

	return 0;
}

int haptic_hv_i2c_writes(struct aw_haptic *aw_haptic, u8 reg_addr, const u8 *buf,
			 u32 len)
{
	size_t total;
	int ret;

	if (len > INT_MAX - 1)
		return -EINVAL;

	total = (size_t)len + 1;
	guard(mutex)(&aw_haptic->i2c_lock);
	if (total > aw_haptic->i2c_buf_size) {
		u8 *new_buf = krealloc(aw_haptic->i2c_buf, total, GFP_KERNEL);

		if (!new_buf)
			return -ENOMEM;
		aw_haptic->i2c_buf = new_buf;
		aw_haptic->i2c_buf_size = total;
	}

	aw_haptic->i2c_buf[0] = reg_addr;
	memcpy(&aw_haptic->i2c_buf[1], buf, len);
	ret = i2c_master_send(aw_haptic->i2c, aw_haptic->i2c_buf, total);
	if (ret < 0) {
		aw_err("i2c master send 0x%02x err", reg_addr);
		return ret;
	}
	return (size_t)ret == total ? 0 : -EIO;
}

int haptic_hv_i2c_write_bits(struct aw_haptic *aw_haptic, u8 reg_addr,
			     u32 mask, u8 reg_data)
{
	u8 reg_val = 0;
	int ret = -1;

	ret = haptic_hv_i2c_reads(aw_haptic, reg_addr, &reg_val, AW_I2C_BYTE_ONE);
	if (ret < 0) {
		aw_err("i2c read error, ret=%d", ret);
		return ret;
	}
	reg_val &= mask;
	reg_val |= (reg_data & (~mask));
	ret = haptic_hv_i2c_writes(aw_haptic, reg_addr, &reg_val, AW_I2C_BYTE_ONE);
	if (ret < 0) {
		aw_err("i2c write error, ret=%d", ret);
		return ret;
	}

	return 0;
}

static const struct aw_haptic_dts_info guacamole_haptics = {
	.f0_pre = 1700,
	.f0_coeff = 260,
	.f0_cali_percent = 7,
	.cont_drv_lvl = 97,
	.f0_trace_parameter = { 0x05, 0x03, 0x02, 0x0f },
	.bemf_config = { 0x10, 0x08, 0x03, 0xf8 },
	.bstdbg = { 0x30, 0xeb, 0xd4 },
	.tset = 0x12,
	.r_spare = 0x68,
};

static int aw8697_identify(struct aw_haptic *haptic)
{
	int ret = -ENODEV;
	u8 id;
	int i;

	for (i = 0; i < AW_READ_CHIPID_RETRIES; i++) {
		gpiod_set_value_cansleep(haptic->reset_gpio, 1);
		usleep_range(1000, 2000);
		gpiod_set_value_cansleep(haptic->reset_gpio, 0);
		usleep_range(8000, 8500);

		ret = haptic_hv_i2c_reads(haptic, AW_REG_CHIPID, &id, 1);
		if (!ret && id == AW8697_CHIPID)
			return 0;
	}

	return ret ?: -ENODEV;
}

static void aw8697_calibrate(struct aw_haptic *haptic)
{
	const unsigned int nominal = haptic->info.f0_pre;
	const unsigned int percent = haptic->info.f0_cali_percent;
	int trim;

	haptic->func->upload_lra(haptic, AW_WRITE_ZERO);
	if (haptic->func->get_f0(haptic) ||
	    haptic->f0 < nominal * (100 - percent) / 100 ||
	    haptic->f0 > nominal * (100 + percent) / 100) {
		haptic->f0 = nominal;
		goto stop;
	}

	trim = DIV_ROUND_CLOSEST(10000 * ((int)haptic->f0 - (int)nominal),
				 (int)nominal * AW_OSC_CALI_ACCURACY);
	haptic->f0_cali_data = trim & 0x3f;
	haptic->func->upload_lra(haptic, AW_F0_CALI_LRA);
stop:
	haptic->func->play_stop(haptic);
}

static int aw8697_ram_load(struct aw_haptic *haptic,
			  const struct firmware *fw)
{
	unsigned int base, first_wave, wave_count;
	unsigned int start, end;
	const u8 *entry;
	u16 checksum = 0;
	size_t i;
	int ret;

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
	    first_wave <= base || first_wave >= base + fw->size - AW8697_RAM_HEADER_SIZE ||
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

	ret = haptic->func->container_update(haptic,
					     fw->data + AW8697_RAM_HEADER_SIZE,
					     fw->size - AW8697_RAM_HEADER_SIZE, base);
	if (ret)
		return ret;

	haptic->ram.ram_num = wave_count;
	haptic->ram_init = true;
	return 0;
}

static void aw8697_ram_work(struct work_struct *work)
{
	struct aw_haptic *haptic = container_of(to_delayed_work(work),
					       struct aw_haptic, ram_work);
	const char *name = aw8697_ram_name;
	const struct firmware *fw = NULL;
	int ret;

	ret = firmware_request_nowarn(&fw, name, haptic->dev);
	mutex_lock(&haptic->lock);
	if (haptic->stopping || haptic->suspended)
		goto out;

	if (!ret) {
		ret = aw8697_ram_load(haptic, fw);
		if (!ret)
			goto out;
	} else if (ret == -ENOENT && ++haptic->ram_attempts < AW8697_RAM_RETRIES) {
		schedule_delayed_work(&haptic->ram_work, HZ);
		goto out;
	}

	dev_err(haptic->dev, "failed to load %s: %d\n", name, ret);
out:
	mutex_unlock(&haptic->lock);
	release_firmware(fw);
}

static void aw8697_stop(struct aw_haptic *haptic)
{
	hrtimer_cancel(&haptic->timer);
	haptic->deadline = 0;
	haptic->rtp_generation++;
	haptic->rtp_file_num = 0;
	haptic->func->set_rtp_aei(haptic, false);
	haptic->func->play_stop(haptic);
	release_firmware(haptic->rtp_firmware);
	haptic->rtp_firmware = NULL;
	haptic->rtp_cnt = 0;
	haptic->state = 0;
	pm_relax(haptic->dev);
}

static void aw8697_stop_work(struct work_struct *work)
{
	struct aw_haptic *haptic = container_of(work, struct aw_haptic,
					      stop_work);

	mutex_lock(&haptic->lock);
	if (haptic->deadline && !ktime_before(ktime_get(), haptic->deadline))
		aw8697_stop(haptic);
	mutex_unlock(&haptic->lock);
}

static enum hrtimer_restart aw8697_timer(struct hrtimer *timer)
{
	struct aw_haptic *haptic = container_of(timer, struct aw_haptic, timer);

	schedule_work(&haptic->stop_work);
	return HRTIMER_NORESTART;
}

static u8 aw8697_scale_gain(const struct aw_haptic *haptic, unsigned int gain)
{
	unsigned int scaled = (unsigned int)haptic->level * gain / AW8697_LEVEL_DEFAULT;

	return min(scaled, 0xffU);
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

static int aw8697_play_ram(struct aw_haptic *haptic, bool loop)
{
	u8 seq[AW_SEQUENCER_SIZE] = {};
	u8 repeat[AW_SEQUENCER_SIZE] = {};
	unsigned int gain = haptic->gain;
	unsigned int i;

	if (haptic->suspended || haptic->stopping)
		return -EBUSY;
	if (haptic->feedback_disabled)
		return 0;
	if (!haptic->ram_init)
		return -EAGAIN;
	if (haptic->rtp_file_num)
		return 0;
	if (loop && !haptic->duration)
		return -EINVAL;

	aw8697_stop(haptic);
	haptic->func->upload_lra(haptic, AW_F0_CALI_LRA);
	for (i = 0; !loop && i < AW_SEQUENCER_SIZE; i++)
		if (haptic->seq[i] > haptic->ram.ram_num)
			return -ERANGE;
	if (loop && haptic->index > haptic->ram.ram_num)
		return -ERANGE;
	if (loop) {
		seq[0] = haptic->index ?: AW8697_LONG_WAVE;
		repeat[0] = AW8697_LONG_LOOP;
	} else {
		memcpy(seq, haptic->seq, sizeof(seq));
		memcpy(repeat, haptic->loop, sizeof(repeat));
	}
	haptic->func->set_wav_seq_loop(haptic, seq, repeat);
	if (loop) {
		haptic->func->get_vbat(haptic);
		gain = gain * AW_VBAT_REFER / haptic->vbat;
		gain = min(gain, 128U * AW_VBAT_REFER / AW_VBAT_MIN);
	}
	haptic->func->set_gain(haptic, aw8697_scale_gain(haptic, gain));
	haptic->func->play_mode(haptic, loop ? AW_RAM_LOOP_MODE : AW_RAM_MODE);
	haptic->func->play_go(haptic, true);
	if (loop) {
		pm_stay_awake(haptic->dev);
		haptic->state = 1;
		haptic->deadline = ktime_add_ms(ktime_get(), haptic->duration);
		hrtimer_start(&haptic->timer, haptic->deadline, HRTIMER_MODE_ABS);
	}
	return 0;
}

static int aw8697_play_cont(struct aw_haptic *haptic)
{
	if (haptic->suspended || haptic->stopping)
		return -EBUSY;
	if (haptic->feedback_disabled)
		return 0;
	if (haptic->rtp_file_num)
		return 0;
	if (!haptic->duration)
		return -EINVAL;

	aw8697_stop(haptic);
	haptic->func->upload_lra(haptic, AW_F0_CALI_LRA);
	haptic->func->set_gain(haptic, aw8697_scale_gain(haptic, haptic->gain));
	haptic->func->play_mode(haptic, AW_CONT_MODE);
	haptic->func->play_go(haptic, true);
	pm_stay_awake(haptic->dev);
	haptic->state = 1;
	haptic->deadline = ktime_add_ms(ktime_get(), haptic->duration);
	hrtimer_start(&haptic->timer, haptic->deadline, HRTIMER_MODE_ABS);
	return 0;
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
	code = code / 10 + (code % 10 >= 5 ? 1 : 0);
	if (code > 31)
		code = 31;

	raw = real_us > theory_us ? 32 + code : 32 - code;
	return raw > 31 ? raw - 32 : raw + 32;
}

static int aw8697_osc_calibrate(struct aw_haptic *haptic, bool trim)
{
	const struct firmware *fw __free(firmware) = NULL;
	ktime_t start = 0, now;
	u64 elapsed_us = 0, theory_us;
	size_t offset = 0;
	unsigned int chunk_limit;
	u8 status, dbg, pwm_reg;
	int ret;

	ret = firmware_request_nowarn(&fw, aw8697_rtp_name[0], haptic->dev);
	if (ret)
		return ret;
	if (!fw->size || fw->size > SZ_4M)
		return -EINVAL;

	guard(mutex)(&haptic->lock);
	if (haptic->suspended || haptic->stopping)
		return -EBUSY;
	if (!haptic->ram_init || !haptic->ram.base_addr)
		return -EAGAIN;

	aw8697_stop(haptic);
	if (trim)
		haptic->func->upload_lra(haptic, AW_WRITE_ZERO);
	haptic->func->set_gain(haptic, aw8697_scale_gain(haptic, haptic->gain));
	haptic->func->play_mode(haptic, AW_RTP_MODE);
	haptic->func->irq_clear(haptic);
	disable_irq(haptic->i2c->irq);
	haptic->func->play_go(haptic, true);

	chunk_limit = max_t(unsigned int, haptic->ram.base_addr >> 2, 1);
	for (;;) {
		ret = haptic_hv_i2c_reads(haptic, AW869X_REG_SYSST, &status, 1);
		if (ret)
			break;
		if (!(status & AW869X_BIT_SYSST_FF_AFS) && offset < fw->size) {
			size_t bytes = min_t(size_t, fw->size - offset, chunk_limit);

			if (!start)
				start = ktime_get();
			ret = haptic_hv_i2c_writes(haptic, AW869X_REG_RTP_DATA,
						   fw->data + offset, bytes);
			if (ret)
				break;
			offset += bytes;
		}

		ret = haptic_hv_i2c_reads(haptic, AW869X_REG_DBGSTAT, &dbg, 1);
		if (ret)
			break;
		now = ktime_get();
		if (start)
			elapsed_us = ktime_us_delta(now, start);
		if (dbg & AW869X_BIT_SYSINT_DONEI)
			break;
		if (elapsed_us > AW8697_OSC_TIMEOUT_US) {
			ret = -ETIMEDOUT;
			break;
		}
		if ((status & AW869X_BIT_SYSST_FF_AFS) || offset >= fw->size)
			usleep_range(200, 400);
		else
			cond_resched();
	}

	enable_irq(haptic->i2c->irq);
	haptic->func->play_stop(haptic);
	haptic->osc_microsecond = (unsigned long)elapsed_us;

	if (!ret && trim && elapsed_us) {
		ret = haptic_hv_i2c_reads(haptic, AW869X_REG_PWMDBG, &pwm_reg, 1);
		if (!ret) {
			unsigned int mode = (pwm_reg >> 5) & 0x3;
			unsigned int rate = mode == 3 ? 12000 :
					    mode == 2 ? 24000 : 48000;
			unsigned int trim_code;

			theory_us = div_u64((u64)fw->size * USEC_PER_SEC, rate);
			trim_code = aw8697_calc_osc_trim(theory_us, elapsed_us);
			if (trim_code) {
				haptic->osc_cali_data = trim_code & 0x3f;
				haptic->func->upload_lra(haptic, AW_OSC_CALI_LRA);
			}
		}
	}

	return ret;
}

static int aw8697_feed_rtp(struct aw_haptic *haptic)
{
	const struct firmware *fw = haptic->rtp_firmware;
	unsigned int base = haptic->ram.base_addr;
	size_t bytes;
	u8 status;
	int ret;

	while (haptic->rtp_cnt < fw->size) {
		ret = haptic_hv_i2c_reads(haptic, AW869X_REG_SYSST, &status, 1);
		if (ret)
			return ret;
		if (status & AW869X_BIT_SYSST_FF_AFS)
			break;

		bytes = haptic->rtp_cnt < base ? base : base / 4;
		bytes = min(bytes, fw->size - haptic->rtp_cnt);
		ret = haptic_hv_i2c_writes(haptic, AW869X_REG_RTP_DATA,
					   fw->data + haptic->rtp_cnt, bytes);
		if (ret)
			return ret;
		haptic->rtp_cnt += bytes;
	}

	haptic->func->set_rtp_aei(haptic, haptic->rtp_cnt < fw->size);
	return 0;
}

static void aw8697_rtp_work(struct work_struct *work)
{
	struct aw_haptic *haptic = container_of(work, struct aw_haptic, rtp_work);
	const struct firmware *fw = NULL;
	unsigned int generation;
	unsigned int effect;
	unsigned int i;
	int ret;

	mutex_lock(&haptic->lock);
	effect = haptic->rtp_file_num;
	generation = haptic->rtp_generation;
	mutex_unlock(&haptic->lock);
	if (!effect)
		return;

	ret = firmware_request_nowarn(&fw, aw8697_rtp_name[effect], haptic->dev);
	mutex_lock(&haptic->lock);
	if (generation != haptic->rtp_generation || haptic->stopping ||
	    haptic->suspended)
		goto out;
	if (ret)
		goto stop;
	if (!fw->size || fw->size > SZ_4M) {
		ret = -EINVAL;
		goto stop;
	}

	haptic->func->irq_clear(haptic);
	haptic->func->upload_lra(haptic, AW_OSC_CALI_LRA);
	haptic->func->set_gain(haptic, aw8697_scale_gain(haptic, haptic->gain));
	haptic->func->play_mode(haptic, AW_RTP_MODE);
	haptic->func->play_go(haptic, true);
	for (i = 0; i < 200; i++) {
		usleep_range(2000, 2500);
		if (haptic->func->judge_rtp_going(haptic))
			break;
	}
	if (i == 200) {
		ret = -ETIMEDOUT;
		goto stop;
	}

	haptic->rtp_firmware = fw;
	fw = NULL;
	ret = aw8697_feed_rtp(haptic);
	if (!ret) {
		pm_stay_awake(haptic->dev);
		haptic->deadline = ktime_add_ms(ktime_get(),
						 haptic->rtp_firmware->size / 24 + 100);
		hrtimer_start(&haptic->timer, haptic->deadline, HRTIMER_MODE_ABS);
		goto out;
	}
stop:
	dev_err(haptic->dev, "RTP effect %u failed: %d\n", effect, ret);
	aw8697_stop(haptic);
out:
	mutex_unlock(&haptic->lock);
	release_firmware(fw);
}

static irqreturn_t aw8697_irq(int irq, void *data)
{
	struct aw_haptic *haptic = data;
	u8 status;
	int ret;

	mutex_lock(&haptic->lock);
	if (haptic->stopping || haptic->suspended)
		goto out;
	ret = haptic_hv_i2c_reads(haptic, AW869X_REG_SYSINT, &status, 1);
	if (ret || !haptic->rtp_firmware)
		goto out;

	if (status & (AW869X_BIT_SYSINT_DONEI | AW869X_BIT_SYSINT_UVLI |
		      AW869X_BIT_SYSINT_OCDI | AW869X_BIT_SYSINT_OTI)) {
		aw8697_stop(haptic);
	} else if (status & AW869X_BIT_SYSINT_FF_AEI) {
		ret = aw8697_feed_rtp(haptic);
		if (ret)
			aw8697_stop(haptic);
	}
out:
	mutex_unlock(&haptic->lock);
	return IRQ_HANDLED;
}

static struct aw_haptic *aw8697_from_led(struct device *dev)
{
	struct led_classdev *led = dev_get_drvdata(dev);

	return container_of(led, struct aw_haptic, vib_dev);
}

static int aw8697_brightness_set(struct led_classdev *led,
				 enum led_brightness value)
{
	struct aw_haptic *haptic = container_of(led, struct aw_haptic, vib_dev);
	int ret = 0;

	mutex_lock(&haptic->lock);
	if (value)
		ret = aw8697_play_ram(haptic, false);
	else if (!haptic->rtp_file_num && !haptic->stopping && !haptic->suspended)
		aw8697_stop(haptic);
	mutex_unlock(&haptic->lock);
	return ret;
}

static ssize_t duration_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct aw_haptic *haptic = aw8697_from_led(dev);
	s64 remaining = 0;

	mutex_lock(&haptic->lock);
	if (haptic->state)
		remaining = ktime_to_ms(hrtimer_get_remaining(&haptic->timer));
	mutex_unlock(&haptic->lock);
	return sysfs_emit(buf, "%lld\n", max_t(s64, remaining, 0));
}

static ssize_t duration_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct aw_haptic *haptic = aw8697_from_led(dev);
	unsigned int ms;
	int ret;

	ret = kstrtouint(buf, 0, &ms);
	if (ret)
		return ret;

	if (ms) {
		mutex_lock(&haptic->lock);
		haptic->duration = ms;
		mutex_unlock(&haptic->lock);
	}
	return count;
}
static DEVICE_ATTR_RW(duration);

static ssize_t activate_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct aw_haptic *haptic = aw8697_from_led(dev);

	return sysfs_emit(buf, "%d\n", READ_ONCE(haptic->state));
}

static ssize_t activate_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct aw_haptic *haptic = aw8697_from_led(dev);
	bool activate;
	int ret;

	ret = kstrtobool(buf, &activate);
	if (ret)
		return ret;

	mutex_lock(&haptic->lock);
	if (activate) {
		if (haptic->activate_mode == AW_HAPTIC_ACTIVATE_CONT_MODE)
			ret = aw8697_play_cont(haptic);
		else
			ret = aw8697_play_ram(haptic, true);
	} else if (!haptic->rtp_file_num && !haptic->suspended) {
		aw8697_stop(haptic);
	}
	mutex_unlock(&haptic->lock);
	return ret ?: count;
}
static DEVICE_ATTR_RW(activate);

static ssize_t state_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct aw_haptic *haptic = aw8697_from_led(dev);

	return sysfs_emit(buf, "%d\n", READ_ONCE(haptic->state));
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
	struct aw_haptic *haptic = aw8697_from_led(dev);

	return sysfs_emit(buf, "activate_mode=%u\n", READ_ONCE(haptic->activate_mode));
}

static ssize_t activate_mode_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct aw_haptic *haptic = aw8697_from_led(dev);
	unsigned int mode;
	int ret;

	ret = kstrtouint(buf, 0, &mode);
	if (ret)
		return ret;
	if (mode > AW_HAPTIC_ACTIVATE_CONT_MODE)
		return -EINVAL;

	mutex_lock(&haptic->lock);
	haptic->activate_mode = mode;
	mutex_unlock(&haptic->lock);
	return count;
}
static DEVICE_ATTR_RW(activate_mode);

static ssize_t index_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct aw_haptic *haptic = aw8697_from_led(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(haptic->index));
}

static ssize_t index_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct aw_haptic *haptic = aw8697_from_led(dev);
	unsigned int index;
	int ret = 0;

	ret = kstrtouint(buf, 0, &index);
	if (ret)
		return ret;
	if (index > AW8697_RAM_WAVE_MAX)
		return -ERANGE;

	mutex_lock(&haptic->lock);
	if (haptic->ram_init && index > haptic->ram.ram_num) {
		ret = -ERANGE;
	} else {
		haptic->index = index;
		haptic->seq[0] = index;
		haptic->loop[0] = AW8697_LONG_LOOP;
		if (!haptic->suspended)
			haptic->func->set_wav_seq_loop(haptic, haptic->seq,
						       haptic->loop);
	}
	mutex_unlock(&haptic->lock);
	return ret ?: count;
}
static DEVICE_ATTR_RW(index);

static ssize_t level_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct aw_haptic *haptic = aw8697_from_led(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(haptic->level));
}

static ssize_t level_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct aw_haptic *haptic = aw8697_from_led(dev);
	unsigned int level;
	int ret;

	ret = kstrtouint(buf, 0, &level);
	if (ret)
		return ret;
	if (level > AW8697_LEVEL_MAX)
		level = AW8697_LEVEL_DEFAULT;

	mutex_lock(&haptic->lock);
	haptic->level = level;
	if (!haptic->suspended)
		haptic->func->set_gain(haptic,
				       aw8697_scale_gain(haptic, haptic->gain));
	mutex_unlock(&haptic->lock);
	return count;
}
static DEVICE_ATTR_RW(level);

static ssize_t haptic_feedback_disable_show(struct device *dev,
					    struct device_attribute *attr,
					    char *buf)
{
	struct aw_haptic *haptic = aw8697_from_led(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(haptic->feedback_disabled) ? 1U : 0U);
}

static ssize_t haptic_feedback_disable_store(struct device *dev,
					     struct device_attribute *attr,
					     const char *buf, size_t count)
{
	struct aw_haptic *haptic = aw8697_from_led(dev);
	bool disable;
	int ret;

	ret = kstrtobool(buf, &disable);
	if (ret)
		return ret;

	mutex_lock(&haptic->lock);
	haptic->feedback_disabled = disable;
	if (disable && !haptic->suspended)
		aw8697_stop(haptic);
	mutex_unlock(&haptic->lock);
	return count;
}
static DEVICE_ATTR_RW(haptic_feedback_disable);

static ssize_t cali_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	struct aw_haptic *haptic = aw8697_from_led(dev);
	u32 f0;

	mutex_lock(&haptic->lock);
	if (!haptic->suspended && !haptic->stopping) {
		aw8697_stop(haptic);
		haptic->func->upload_lra(haptic, AW_F0_CALI_LRA);
		haptic->func->get_f0(haptic);
		haptic->func->play_stop(haptic);
	}
	f0 = haptic->f0;
	mutex_unlock(&haptic->lock);

	return sysfs_emit(buf, "aw8697 cali f0 = %u\n", f0);
}

static ssize_t cali_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct aw_haptic *haptic = aw8697_from_led(dev);
	unsigned int val;
	int ret;

	ret = kstrtouint(buf, 0, &val);
	if (ret)
		return ret;
	if (!val)
		return count;

	mutex_lock(&haptic->lock);
	if (haptic->suspended || haptic->stopping) {
		mutex_unlock(&haptic->lock);
		return -EBUSY;
	}
	aw8697_stop(haptic);
	aw8697_calibrate(haptic);
	mutex_unlock(&haptic->lock);
	return count;
}
static DEVICE_ATTR_RW(cali);

static ssize_t f0_cali_data_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct aw_haptic *haptic = aw8697_from_led(dev);

	return sysfs_emit(buf, "0x%02x\n", READ_ONCE(haptic->f0_cali_data));
}

static ssize_t f0_cali_data_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct aw_haptic *haptic = aw8697_from_led(dev);
	u8 cali;
	int ret;

	ret = kstrtou8(buf, 0, &cali);
	if (ret)
		return ret;
	if (cali > 0x3f)
		return -ERANGE;

	mutex_lock(&haptic->lock);
	haptic->f0_cali_data = cali;
	if (!haptic->suspended)
		haptic->func->upload_lra(haptic, AW_F0_CALI_LRA);
	mutex_unlock(&haptic->lock);
	return count;
}
static DEVICE_ATTR_RW(f0_cali_data);

static ssize_t osc_cali_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct aw_haptic *haptic = aw8697_from_led(dev);

	return sysfs_emit(buf, "%lu\n", READ_ONCE(haptic->osc_microsecond));
}

static ssize_t osc_cali_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct aw_haptic *haptic = aw8697_from_led(dev);
	unsigned int mode;
	int ret;

	ret = kstrtouint(buf, 0, &mode);
	if (ret)
		return ret;

	if (mode == 1)
		ret = aw8697_osc_calibrate(haptic, false);
	else if (mode == 2 || mode == 3)
		ret = aw8697_osc_calibrate(haptic, true);
	else
		return -EINVAL;

	return ret ?: count;
}
static DEVICE_ATTR_RW(osc_cali);

static ssize_t gain_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	struct aw_haptic *haptic = aw8697_from_led(dev);

	return sysfs_emit(buf, "0x%02x\n", READ_ONCE(haptic->gain));
}

static ssize_t gain_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct aw_haptic *haptic = aw8697_from_led(dev);
	u8 gain;
	int ret;

	ret = kstrtou8(buf, 0, &gain);
	if (ret)
		return ret;

	mutex_lock(&haptic->lock);
	haptic->gain = gain;
	if (!haptic->suspended)
		haptic->func->set_gain(haptic, aw8697_scale_gain(haptic, gain));
	mutex_unlock(&haptic->lock);
	return count;
}
static DEVICE_ATTR_RW(gain);

static int aw8697_set_vmax(struct aw_haptic *haptic, u8 raw)
{
	return haptic_hv_i2c_write_bits(haptic, AW869X_REG_BSTDBG4,
					AW869X_BIT_BSTDBG4_BSTVOL_MASK,
					raw << 1);
}

static ssize_t vmax_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	struct aw_haptic *haptic = aw8697_from_led(dev);

	return sysfs_emit(buf, "0x%02x\n", READ_ONCE(haptic->vmax_raw));
}

static ssize_t vmax_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct aw_haptic *haptic = aw8697_from_led(dev);
	u8 raw;
	int ret = 0;

	ret = kstrtou8(buf, 0, &raw);
	if (ret)
		return ret;
	if (raw > AW8697_VMAX_RAW_MAX)
		return -ERANGE;

	mutex_lock(&haptic->lock);
	if (!haptic->suspended) {
		ret = aw8697_set_vmax(haptic, raw);
		if (!ret)
			haptic->vmax_dirty = false;
	} else {
		haptic->vmax_dirty = true;
	}
	if (!ret) {
		haptic->vmax_raw = raw;
		haptic->vmax_mv = aw8697_vmax_raw_to_mv(raw);
	}
	mutex_unlock(&haptic->lock);
	return ret ?: count;
}
static DEVICE_ATTR_RW(vmax);

static ssize_t vmax_mv_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct aw_haptic *haptic = aw8697_from_led(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(haptic->vmax_mv));
}

static ssize_t vmax_mv_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct aw_haptic *haptic = aw8697_from_led(dev);
	unsigned int mv;
	u8 raw;
	int ret = 0;

	ret = kstrtouint(buf, 0, &mv);
	if (ret)
		return ret;
	if (!mv || mv > AW8697_VMAX_MAX_MV)
		return -ERANGE;

	raw = aw8697_vmax_mv_to_raw(mv);
	mutex_lock(&haptic->lock);
	if (!haptic->suspended) {
		ret = aw8697_set_vmax(haptic, raw);
		if (!ret)
			haptic->vmax_dirty = false;
	} else {
		haptic->vmax_dirty = true;
	}
	if (!ret) {
		haptic->vmax_raw = raw;
		haptic->vmax_mv = mv;
	}
	mutex_unlock(&haptic->lock);
	return ret ?: count;
}
static DEVICE_ATTR_RW(vmax_mv);

static ssize_t seq_show(struct device *dev, struct device_attribute *attr,
			char *buf)
{
	struct aw_haptic *haptic = aw8697_from_led(dev);
	ssize_t len = 0;
	unsigned int i;

	mutex_lock(&haptic->lock);
	for (i = 0; i < AW_SEQUENCER_SIZE; i++)
		len += sysfs_emit_at(buf, len, "seq%u = %u\n",
				     i + 1, haptic->seq[i]);
	mutex_unlock(&haptic->lock);
	return len;
}

static ssize_t seq_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct aw_haptic *haptic = aw8697_from_led(dev);
	unsigned int slot, wave;
	int ret = 0;

	if (sscanf(buf, "%x %x", &slot, &wave) != 2)
		return -EINVAL;
	if (slot >= AW_SEQUENCER_SIZE || wave > AW8697_RAM_WAVE_MAX)
		return -ERANGE;

	mutex_lock(&haptic->lock);
	if (haptic->ram_init && wave > haptic->ram.ram_num)
		ret = -ERANGE;
	else
		haptic->seq[slot] = wave;
	mutex_unlock(&haptic->lock);
	return ret ?: count;
}
static DEVICE_ATTR_RW(seq);

static ssize_t loop_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	struct aw_haptic *haptic = aw8697_from_led(dev);
	ssize_t len = 0;
	unsigned int i;

	mutex_lock(&haptic->lock);
	for (i = 0; i < AW_SEQUENCER_SIZE; i++)
		len += sysfs_emit_at(buf, len, "seq%u loop: 0x%02x\n",
				     i + 1, haptic->loop[i]);
	mutex_unlock(&haptic->lock);
	return len;
}

static ssize_t loop_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct aw_haptic *haptic = aw8697_from_led(dev);
	unsigned int slot, repeat;

	if (sscanf(buf, "%x %x", &slot, &repeat) != 2)
		return -EINVAL;
	if (slot >= AW_SEQUENCER_SIZE || repeat > AW8697_LONG_LOOP)
		return -ERANGE;

	mutex_lock(&haptic->lock);
	haptic->loop[slot] = repeat;
	mutex_unlock(&haptic->lock);
	return count;
}
static DEVICE_ATTR_RW(loop);

static ssize_t ignore_store_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct aw_haptic *haptic = aw8697_from_led(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(haptic->ignore_sync));
}

static ssize_t ignore_store_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct aw_haptic *haptic = aw8697_from_led(dev);
	bool ignore;
	int ret;

	ret = kstrtobool(buf, &ignore);
	if (ret)
		return ret;

	mutex_lock(&haptic->lock);
	haptic->ignore_sync = ignore;
	mutex_unlock(&haptic->lock);
	return count;
}
static DEVICE_ATTR_RW(ignore_store);

static ssize_t rtp_show(struct device *dev, struct device_attribute *attr,
			char *buf)
{
	struct aw_haptic *haptic = aw8697_from_led(dev);

	return sysfs_emit(buf, "rtp play: %u\n", READ_ONCE(haptic->rtp_cnt));
}

static ssize_t rtp_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct aw_haptic *haptic = aw8697_from_led(dev);
	unsigned int effect;
	int ret;

	ret = kstrtouint(buf, 0, &effect);
	if (ret)
		return ret;
	if (effect >= ARRAY_SIZE(aw8697_rtp_name) &&
	    effect != AW8697_RTP_AUDIO_READY)
		return -ERANGE;

	mutex_lock(&haptic->lock);
	if (haptic->feedback_disabled)
		goto out;
	if (haptic->suspended || !haptic->ram_init) {
		ret = -EAGAIN;
		goto out;
	}

	if (effect == AW8697_RTP_AUDIO_READY) {
		if (haptic->rtp_file_num || !haptic->pending_rtp)
			goto out;
		effect = haptic->pending_rtp;
	} else if (effect && !haptic->ignore_sync &&
		   effect != AW8697_RTP_FACTORY_NORMAL &&
		   effect != AW8697_RTP_FACTORY_HOT) {
		haptic->pending_rtp = effect;
		goto out;
	}

	haptic->pending_rtp = 0;
	aw8697_stop(haptic);
	if (effect) {
		haptic->rtp_file_num = effect;
		schedule_work(&haptic->rtp_work);
	}
out:
	mutex_unlock(&haptic->lock);
	return ret ?: count;
}
static DEVICE_ATTR_RW(rtp);

static struct attribute *aw8697_attrs[] = {
	&dev_attr_activate.attr,
	&dev_attr_activate_mode.attr,
	&dev_attr_cali.attr,
	&dev_attr_duration.attr,
	&dev_attr_f0_cali_data.attr,
	&dev_attr_gain.attr,
	&dev_attr_haptic_feedback_disable.attr,
	&dev_attr_ignore_store.attr,
	&dev_attr_index.attr,
	&dev_attr_level.attr,
	&dev_attr_loop.attr,
	&dev_attr_osc_cali.attr,
	&dev_attr_rtp.attr,
	&dev_attr_seq.attr,
	&dev_attr_state.attr,
	&dev_attr_vmax.attr,
	&dev_attr_vmax_mv.attr,
	NULL
};
ATTRIBUTE_GROUPS(aw8697);

static void aw8697_free_i2c_buf(void *data)
{
	struct aw_haptic *haptic = data;

	kfree(haptic->i2c_buf);
	haptic->i2c_buf = NULL;
	haptic->i2c_buf_size = 0;
}

static void aw8697_release(void *data)
{
	struct aw_haptic *haptic = data;

	mutex_lock(&haptic->lock);
	if (haptic->stopping) {
		mutex_unlock(&haptic->lock);
		return;
	}
	haptic->stopping = true;
	aw8697_stop(haptic);
	mutex_unlock(&haptic->lock);
	cancel_delayed_work_sync(&haptic->ram_work);
	cancel_work_sync(&haptic->rtp_work);
	cancel_work_sync(&haptic->stop_work);
	gpiod_set_value_cansleep(haptic->reset_gpio, 1);
}

static int aw8697_probe(struct i2c_client *i2c)
{
	struct device *dev = &i2c->dev;
	struct aw_haptic *haptic;
	u8 reset = AW_BIT_RESET;
	int ret;

	if (!i2c_check_functionality(i2c->adapter, I2C_FUNC_I2C) || i2c->irq <= 0)
		return -ENODEV;

	haptic = devm_kzalloc(dev, sizeof(*haptic), GFP_KERNEL);
	if (!haptic)
		return -ENOMEM;

	haptic->dev = dev;
	haptic->i2c = i2c;
	haptic->func = &aw869x_func_list;
	haptic->info = guacamole_haptics;
	haptic->bst_pc = AW_BST_PC_L2;
	haptic->duration = 100;
	ret = devm_mutex_init(dev, &haptic->i2c_lock);
	if (ret)
		return ret;
	haptic->i2c_buf = kmalloc(AW_I2C_BUF_INIT_SIZE, GFP_KERNEL);
	if (!haptic->i2c_buf)
		return -ENOMEM;
	haptic->i2c_buf_size = AW_I2C_BUF_INIT_SIZE;
	ret = devm_add_action_or_reset(dev, aw8697_free_i2c_buf, haptic);
	if (ret)
		return ret;

	haptic->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(haptic->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(haptic->reset_gpio),
				     "failed to get reset GPIO\n");

	ret = aw8697_identify(haptic);
	if (ret)
		return dev_err_probe(dev, ret, "AW8697 identification failed\n");

	ret = haptic_hv_i2c_writes(haptic, AW_REG_CHIPID, &reset, 1);
	if (ret)
		return ret;
	usleep_range(3000, 3500);

	mutex_init(&haptic->lock);
	hrtimer_setup(&haptic->timer, aw8697_timer, CLOCK_MONOTONIC, HRTIMER_MODE_ABS);
	INIT_WORK(&haptic->stop_work, aw8697_stop_work);
	INIT_WORK(&haptic->rtp_work, aw8697_rtp_work);
	INIT_DELAYED_WORK(&haptic->ram_work, aw8697_ram_work);
	i2c_set_clientdata(i2c, haptic);

	ret = devm_device_init_wakeup(dev);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, aw8697_release, haptic);
	if (ret)
		return ret;

	haptic->func->offset_cali(haptic);
	haptic->func->play_mode(haptic, AW_STANDBY_MODE);
	haptic->func->set_pwm(haptic, AW_PWM_24K);
	haptic->func->misc_para_init(haptic);
	haptic->seq[0] = 1;
	haptic->index = AW8697_LONG_WAVE;
	haptic->activate_mode = AW_HAPTIC_ACTIVATE_RAM_MODE;
	haptic->level = AW8697_LEVEL_DEFAULT;
	haptic->func->set_bst_peak_cur(haptic);
	haptic->func->auto_bst_enable(haptic, false);
	haptic->func->vbat_mode_config(haptic, AW_CONT_VBAT_HW_COMP_MODE);
	haptic->gain = 0x80;
	haptic->vmax_raw = AW8697_VMAX_RAW_DEFAULT;
	haptic->vmax_mv = aw8697_vmax_raw_to_mv(haptic->vmax_raw);
	haptic->func->set_gain(haptic, aw8697_scale_gain(haptic, haptic->gain));
	ret = aw8697_set_vmax(haptic, haptic->vmax_raw);
	if (ret)
		return ret;

	aw8697_calibrate(haptic);
	haptic->rtp_aei_enabled = true;
	haptic->func->set_rtp_aei(haptic, false);
	haptic->func->interrupt_setup(haptic);
	ret = haptic_hv_i2c_write_bits(haptic, AW869X_REG_SYSINTM,
					AW869X_BIT_SYSINTM_DONE_MASK,
					AW869X_BIT_SYSINTM_DONE_EN);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, i2c->irq, NULL, aw8697_irq,
					IRQF_ONESHOT, dev_name(dev), haptic);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request IRQ\n");

	haptic->vib_dev.name = "vibrator";
	haptic->vib_dev.max_brightness = 1;
	haptic->vib_dev.groups = aw8697_groups;
	haptic->vib_dev.brightness_set_blocking = aw8697_brightness_set;
	ret = devm_led_classdev_register(dev, &haptic->vib_dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register vibrator LED\n");

	schedule_delayed_work(&haptic->ram_work, 0);
	return 0;
}

static int aw8697_suspend(struct device *dev)
{
	struct aw_haptic *haptic = dev_get_drvdata(dev);

	mutex_lock(&haptic->lock);
	haptic->suspended = true;
	haptic->pending_rtp = 0;
	aw8697_stop(haptic);
	mutex_unlock(&haptic->lock);
	return 0;
}

static int aw8697_resume(struct device *dev)
{
	struct aw_haptic *haptic = dev_get_drvdata(dev);
	int ret = 0;

	mutex_lock(&haptic->lock);
	if (haptic->vmax_dirty) {
		ret = aw8697_set_vmax(haptic, haptic->vmax_raw);
		if (!ret)
			haptic->vmax_dirty = false;
	}
	if (!ret) {
		haptic->suspended = false;
		if (!haptic->ram_init) {
			haptic->ram_attempts = 0;
			mod_delayed_work(system_wq, &haptic->ram_work, 0);
		}
	}
	mutex_unlock(&haptic->lock);
	return ret;
}
static DEFINE_SIMPLE_DEV_PM_OPS(aw8697_pm_ops, aw8697_suspend, aw8697_resume);

static void aw8697_shutdown(struct i2c_client *i2c)
{
	aw8697_release(i2c_get_clientdata(i2c));
}

static const struct of_device_id aw8697_of_match[] = {
	{ .compatible = "oneplus,guacamole-aw8697" },
	{ .compatible = "" },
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
module_i2c_driver(aw8697_driver);

MODULE_DESCRIPTION("Awinic AW8697 haptics for the OnePlus 7 Pro");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE("aw8697_haptic_170.bin");
