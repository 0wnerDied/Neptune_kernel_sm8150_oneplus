// SPDX-License-Identifier: GPL-2.0
/*
 * Awinic high voltage LRA haptic driver
 *
 * Copyright (c) 2021-2023 awinic. All Rights Reserved.
 *
 * Author: Ethan <renzhiqiang@awinic.com>
 */

#include "haptic_hv_reg.h"
#include "haptic_hv.h"

static void aw869x_vbat_mode_config(struct aw_haptic *, u8);

static int aw869x_ram_init(struct aw_haptic *aw_haptic, bool enable)
{
	int ret;

	ret = haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_SYSCTRL,
				       AW869X_BIT_SYSCTRL_RAMINIT_MASK,
				       enable ? AW869X_BIT_SYSCTRL_RAMINIT_EN :
				       AW869X_BIT_SYSCTRL_RAMINIT_OFF);
	if (!ret && enable)
		usleep_range(1000, 1050);
	return ret;
}

static void aw869x_play_go(struct aw_haptic *aw_haptic, bool flag)
{
	aw_info("enter, flag = %d", flag);
	if (flag) {
		aw_haptic->chip_active = true;
		haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_GO, AW869X_BIT_GO_MASK,
					 AW869X_BIT_GO_ENABLE);
		aw_haptic->kpre_enter_time = ktime_get();
	} else {
		if (ktime_us_delta(ktime_get(), aw_haptic->kpre_enter_time) < 2000)
			usleep_range(2000, 2500);
		haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_GO, AW869X_BIT_GO_MASK,
					 AW869X_BIT_GO_DISABLE);
	}
}

static u8 aw869x_get_glb_state(struct aw_haptic *aw_haptic)
{
	u8 state = 0;

	haptic_hv_i2c_reads(aw_haptic, AW869X_REG_GLB_STATE, &state, AW_I2C_BYTE_ONE);
	aw_dbg("glb state value is 0x%02X", state);

	return state;
}

static int aw869x_container_update(struct aw_haptic *aw_haptic,
				   const u8 *data, size_t len, u16 base)
{
	u8 addr[] = { AW869X_RAM_ADDR_H(base), AW869X_RAM_ADDR_L(base) };
	u8 fifo[] = {
		AW869X_FIFO_AE_ADDR_H(base), AW869X_FIFO_AE_ADDR_L(base),
		AW869X_FIFO_AF_ADDR_H(base), AW869X_FIFO_AF_ADDR_L(base),
	};
	u8 verify[256];
	size_t offset, bytes;
	int ret, disable;

	lockdep_assert_held(&aw_haptic->lock);

	ret = aw869x_ram_init(aw_haptic, true);
	if (ret)
		return ret;
	ret = haptic_hv_i2c_writes(aw_haptic, AW869X_REG_BASE_ADDRH,
				   addr, sizeof(addr));
	if (ret)
		goto out;
	ret = haptic_hv_i2c_writes(aw_haptic, AW869X_REG_FIFO_AEH,
				   fifo, sizeof(fifo));
	if (ret)
		goto out;
	ret = haptic_hv_i2c_writes(aw_haptic, AW869X_REG_RAMADDRH,
				   addr, sizeof(addr));
	if (ret)
		goto out;

	for (offset = 0; offset < len; offset += bytes) {
		bytes = min(len - offset, sizeof(verify));
		ret = haptic_hv_i2c_writes(aw_haptic, AW869X_REG_RAMDATA,
					   data + offset, bytes);
		if (ret)
			goto out;
	}

	ret = haptic_hv_i2c_writes(aw_haptic, AW869X_REG_RAMADDRH,
				   addr, sizeof(addr));
	if (ret)
		goto out;
	for (offset = 0; offset < len; offset += bytes) {
		bytes = min(len - offset, sizeof(verify));
		ret = haptic_hv_i2c_reads(aw_haptic, AW869X_REG_RAMDATA,
					  verify, bytes);
		if (ret)
			goto out;
		if (memcmp(verify, data + offset, bytes)) {
			ret = -EBADMSG;
			goto out;
		}
	}

	aw_haptic->ram.base_addr = base;
out:
	disable = aw869x_ram_init(aw_haptic, false);
	return ret ?: disable;
}

/*****************************************************
 *
 * haptic control
 *
 *****************************************************/

static void aw869x_irq_clear(struct aw_haptic *aw_haptic)
{
	u8 reg_val = 0;

	haptic_hv_i2c_reads(aw_haptic, AW869X_REG_SYSINT, &reg_val, AW_I2C_BYTE_ONE);
	aw_dbg("reg SYSINT=0x%x", reg_val);
}

static void aw869x_active(struct aw_haptic *aw_haptic)
{
	aw_haptic->chip_active = true;
	haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_SYSCTRL, AW869X_BIT_SYSCTRL_WORK_MODE_MASK,
				 AW869X_BIT_SYSCTRL_ACTIVE);
	aw869x_irq_clear(aw_haptic);
	haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_SYSINTM, AW869X_BIT_SYSINTM_UVLO_MASK,
				 AW869X_BIT_SYSINTM_UVLO_EN);
}

static void aw869x_play_mode(struct aw_haptic *aw_haptic, u8 play_mode)
{
	switch (play_mode) {
	case AW_STANDBY_MODE:
		aw_info("enter standby mode");
		aw_haptic->play_mode = AW_STANDBY_MODE;
		aw_haptic->chip_active = false;
		haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_SYSINTM,
					 AW869X_BIT_SYSINTM_UVLO_MASK,
					 AW869X_BIT_SYSINTM_UVLO_OFF);
		haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_SYSCTRL,
					 AW869X_BIT_SYSCTRL_WORK_MODE_MASK,
					 AW869X_BIT_SYSCTRL_STANDBY);
		break;
	case AW_RAM_MODE:
		aw_info("enter ram mode");
		aw_haptic->play_mode = AW_RAM_MODE;
		haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_SYSCTRL,
					 (AW869X_BIT_SYSCTRL_PLAY_MODE_MASK &
					  AW869X_BIT_SYSCTRL_BST_MODE_MASK),
					 (AW869X_BIT_SYSCTRL_PLAY_MODE_RAM |
					  AW869X_BIT_SYSCTRL_BST_MODE_BYPASS));
		if (aw_haptic->auto_boost) {
			haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_BST_AUTO,
						 AW869X_BIT_BST_AUTO_BST_RAM_MASK,
						 AW869X_BIT_BST_AUTO_BST_RAM_DISABLE);
		}
		aw869x_active(aw_haptic);
		if (aw_haptic->auto_boost) {
			haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_BST_AUTO,
						 AW869X_BIT_BST_AUTO_BST_RAM_MASK,
						 AW869X_BIT_BST_AUTO_BST_RAM_ENABLE);
			haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_SYSCTRL,
						 (AW869X_BIT_SYSCTRL_BST_MODE_MASK &
						  AW869X_BIT_SYSCTRL_WORK_MODE_MASK),
						 (AW869X_BIT_SYSCTRL_BST_MODE_BOOST |
						  AW869X_BIT_SYSCTRL_STANDBY));
			aw869x_active(aw_haptic);
		} else {
			haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_SYSCTRL,
						 AW869X_BIT_SYSCTRL_BST_MODE_MASK,
						 AW869X_BIT_SYSCTRL_BST_MODE_BOOST);
		}
		usleep_range(2000, 2500);
		aw869x_vbat_mode_config(aw_haptic, AW_CONT_VBAT_SW_COMP_MODE);
		break;
	case AW_RAM_LOOP_MODE:
		aw_info("enter ram loop mode");
		aw_haptic->play_mode = AW_RAM_LOOP_MODE;
		haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_SYSCTRL,
					 (AW869X_BIT_SYSCTRL_PLAY_MODE_MASK &
					  AW869X_BIT_SYSCTRL_BST_MODE_MASK),
					 (AW869X_BIT_SYSCTRL_PLAY_MODE_RAM |
					  AW869X_BIT_SYSCTRL_BST_MODE_BYPASS));

		if (aw_haptic->auto_boost) {
			haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_BST_AUTO,
						 AW869X_BIT_BST_AUTO_BST_RAM_MASK,
						 AW869X_BIT_BST_AUTO_BST_RAM_DISABLE);
		}
		aw869x_active(aw_haptic);
		aw869x_vbat_mode_config(aw_haptic, AW_CONT_VBAT_SW_COMP_MODE);
		break;
	case AW_RTP_MODE:
		aw_info("enter rtp mode");
		aw_haptic->play_mode = AW_RTP_MODE;
		haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_SYSCTRL,
					 (AW869X_BIT_SYSCTRL_PLAY_MODE_MASK &
					  AW869X_BIT_SYSCTRL_BST_MODE_MASK),
					 (AW869X_BIT_SYSCTRL_PLAY_MODE_RTP |
					  AW869X_BIT_SYSCTRL_BST_MODE_BYPASS));

		if (aw_haptic->auto_boost) {
			haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_BST_AUTO,
						 AW869X_BIT_BST_AUTO_BST_RTP_MASK,
						 AW869X_BIT_BST_AUTO_BST_RTP_DISABLE);
		}
		aw869x_active(aw_haptic);
		if (aw_haptic->auto_boost) {
			haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_BST_AUTO,
						 AW869X_BIT_BST_AUTO_BST_RTP_MASK,
						 AW869X_BIT_BST_AUTO_BST_RTP_ENABLE);
			haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_SYSCTRL,
						 (AW869X_BIT_SYSCTRL_BST_MODE_MASK &
						  AW869X_BIT_SYSCTRL_WORK_MODE_MASK),
						 (AW869X_BIT_SYSCTRL_BST_MODE_BOOST |
						  AW869X_BIT_SYSCTRL_STANDBY));
			aw869x_active(aw_haptic);
		} else {
			haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_SYSCTRL,
						 AW869X_BIT_SYSCTRL_BST_MODE_MASK,
						 AW869X_BIT_SYSCTRL_BST_MODE_BOOST);
		}
		usleep_range(2000, 2500);
		aw869x_vbat_mode_config(aw_haptic, AW_CONT_VBAT_SW_COMP_MODE);
		break;
	case AW_TRIG_MODE:
		aw_info("enter trig mode");
		aw_haptic->play_mode = AW_TRIG_MODE;
		haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_SYSCTRL,
					 (AW869X_BIT_SYSCTRL_PLAY_MODE_MASK &
					  AW869X_BIT_SYSCTRL_BST_MODE_MASK),
					 (AW869X_BIT_SYSCTRL_PLAY_MODE_RAM |
					  AW869X_BIT_SYSCTRL_BST_MODE_BYPASS));

		if (aw_haptic->auto_boost) {
			haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_BST_AUTO,
						 AW869X_BIT_BST_AUTO_BST_RAM_MASK,
						 AW869X_BIT_BST_AUTO_BST_RAM_DISABLE);
		}
		aw869x_active(aw_haptic);
		if (aw_haptic->auto_boost) {
			haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_BST_AUTO,
						 AW869X_BIT_BST_AUTO_BST_RAM_MASK,
						 AW869X_BIT_BST_AUTO_BST_RAM_ENABLE);
			haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_SYSCTRL,
						 (AW869X_BIT_SYSCTRL_BST_MODE_MASK &
						  AW869X_BIT_SYSCTRL_WORK_MODE_MASK),
						 (AW869X_BIT_SYSCTRL_BST_MODE_BOOST |
						  AW869X_BIT_SYSCTRL_STANDBY));
			aw869x_active(aw_haptic);
		} else {
			haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_SYSCTRL,
						 AW869X_BIT_SYSCTRL_BST_MODE_MASK,
						 AW869X_BIT_SYSCTRL_BST_MODE_BOOST);
		}
		usleep_range(2000, 2500);
		aw869x_vbat_mode_config(aw_haptic, AW_CONT_VBAT_SW_COMP_MODE);
		break;
	case AW_CONT_MODE:
		aw_info("enter cont mode");
		aw_haptic->play_mode = AW_CONT_MODE;
		haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_SYSCTRL,
					 (AW869X_BIT_SYSCTRL_PLAY_MODE_MASK &
					  AW869X_BIT_SYSCTRL_BST_MODE_MASK),
					 (AW869X_BIT_SYSCTRL_PLAY_MODE_CONT |
					  AW869X_BIT_SYSCTRL_BST_MODE_BYPASS));
		if (aw_haptic->auto_boost) {
			haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_BST_AUTO,
						 AW869X_BIT_BST_AUTO_BST_RAM_MASK,
						 AW869X_BIT_BST_AUTO_BST_RAM_DISABLE);
		}
		aw869x_active(aw_haptic);
		aw869x_vbat_mode_config(aw_haptic, AW_CONT_VBAT_HW_COMP_MODE);
		break;
	default:
		aw_err("play mode %d err", play_mode);
		break;
	}
}

static int aw869x_wait_enter_standby(struct aw_haptic *aw_haptic)
{
	u8 reg_val = 0;
	int count = 100;

	while (count--) {
		reg_val = aw869x_get_glb_state(aw_haptic);
		if ((reg_val & 0x0f) == AW869X_BIT_GLB_STATE_STANDBY) {
			aw_info("entered standby!");
			return 0;
		}
		aw_dbg("wait for standby");
		usleep_range(2000, 2500);
	}
	aw_err("do not enter standby automatically");

	return -ERANGE;
}

static void aw869x_stop(struct aw_haptic *aw_haptic)
{
	aw_haptic->play_mode = AW_STANDBY_MODE;
	if (!aw_haptic->chip_active)
		return;
	aw869x_play_go(aw_haptic, false);
	aw869x_wait_enter_standby(aw_haptic);
	aw869x_play_mode(aw_haptic, AW_STANDBY_MODE);
}

static int aw869x_judge_rtp_going(struct aw_haptic *aw_haptic)
{
	u8 reg_val = 0;
	u8 rtp_state = 0;

	haptic_hv_i2c_reads(aw_haptic, AW869X_REG_SYSCTRL, &reg_val, AW_I2C_BYTE_ONE);
	if ((reg_val & AW869X_BIT_SYSCTRL_PLAY_MODE_RTP) &&
	    (!(reg_val & AW869X_BIT_SYSCTRL_STANDBY))) {
		rtp_state = 1;	/*is going on */
		aw_info("rtp_routine_on");
	}

	return rtp_state;
}

static void aw869x_set_wav_seq_loop(struct aw_haptic *aw_haptic,
				    const u8 *seq, const u8 *loop)
{
	u8 regs[AW_SEQUENCER_SIZE + AW_SEQUENCER_LOOP_SIZE];
	u8 packed_loop[AW_SEQUENCER_LOOP_SIZE];
	unsigned int i;

	for (i = 0; i < AW_SEQUENCER_LOOP_SIZE; i++)
		packed_loop[i] = ((loop[2 * i] & 0x0f) << 4) |
				 (loop[2 * i + 1] & 0x0f);

	if (aw_haptic->wav_cache_valid &&
	    !memcmp(aw_haptic->wavseq_cache, seq, AW_SEQUENCER_SIZE) &&
	    !memcmp(aw_haptic->wavloop_cache, packed_loop, AW_SEQUENCER_LOOP_SIZE))
		return;

	memcpy(regs, seq, AW_SEQUENCER_SIZE);
	memcpy(regs + AW_SEQUENCER_SIZE, packed_loop, AW_SEQUENCER_LOOP_SIZE);
	if (!haptic_hv_i2c_writes(aw_haptic, AW869X_REG_WAVSEQ1, regs,
				  sizeof(regs))) {
		memcpy(aw_haptic->wavseq_cache, seq, AW_SEQUENCER_SIZE);
		memcpy(aw_haptic->wavloop_cache, packed_loop,
		       AW_SEQUENCER_LOOP_SIZE);
		aw_haptic->wav_cache_valid = true;
	}
}

static void aw869x_set_bst_peak_cur(struct aw_haptic *aw_haptic)
{
	switch (aw_haptic->bst_pc) {
	case AW_BST_PC_L1:
		aw_info("bst pc = L1");
		haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_BSTCFG,
					 AW869X_BIT_BSTCFG_PEAKCUR_MASK,
					 AW869X_BIT_BSTCFG_PEAKCUR_2A);
		break;
	case AW_BST_PC_L2:
		aw_info("bst pc = L2");
		haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_BSTCFG,
					 AW869X_BIT_BSTCFG_PEAKCUR_MASK,
					 AW869X_BIT_BSTCFG_PEAKCUR_3P5A);
		break;
	default:
		aw_info("bst pc = L1");
		haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_BSTCFG,
					 AW869X_BIT_BSTCFG_PEAKCUR_MASK,
					 AW869X_BIT_BSTCFG_PEAKCUR_2A);
		break;
	}
}

static void aw869x_set_gain(struct aw_haptic *aw_haptic, u8 gain)
{
	haptic_hv_i2c_writes(aw_haptic, AW869X_REG_DATDBG, &gain, AW_I2C_BYTE_ONE);
}

static void aw869x_set_pwm(struct aw_haptic *aw_haptic, u8 mode)
{
	switch (mode) {
	case AW_PWM_48K:
		haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_PWMDBG,
					 AW869X_BIT_PWMDBG_PWM_MODE_MASK,
					 AW869X_BIT_PWMDBG_PWM_48K);
		break;
	case AW_PWM_24K:
		haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_PWMDBG,
					 AW869X_BIT_PWMDBG_PWM_MODE_MASK,
					 AW869X_BIT_PWMDBG_PWM_24K);
		break;
	case AW_PWM_12K:
		haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_PWMDBG,
					 AW869X_BIT_PWMDBG_PWM_MODE_MASK,
					 AW869X_BIT_PWMDBG_PWM_12K);
		break;
	default:
		break;
	}
}

/*****************************************************
 *
 * motor protect
 *
 *****************************************************/
static void aw869x_protect_config(struct aw_haptic *aw_haptic, u8 prtime, u8 prlvl)
{
	u8 reg_val = 0;

	haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_PWMPRC, AW869X_BIT_PWMPRC_PRC_MASK,
				 AW869X_BIT_PWMPRC_PRC_DISABLE);
	if (prlvl != 0) {
		/* Enable protection mode */
		aw_info("enable protection mode");
		reg_val = AW869X_BIT_PRLVL_PR_ENABLE | (prlvl & (~AW869X_BIT_PRLVL_PRLVL_MASK));
		haptic_hv_i2c_writes(aw_haptic, AW869X_REG_PRLVL, &reg_val, AW_I2C_BYTE_ONE);
		haptic_hv_i2c_writes(aw_haptic, AW869X_REG_PRTIME, &prtime, AW_I2C_BYTE_ONE);
	} else {
		/* Disable */
		aw_info("disable protection mode");
		haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_PRLVL, AW869X_BIT_PRLVL_PR_MASK,
					 AW869X_BIT_PRLVL_PR_DISABLE);
	}
}

/*****************************************************
 *
 * offset calibration
 *
 *****************************************************/
static int aw869x_offset_cali(struct aw_haptic *aw_haptic)
{
	u8 reg_val = 0;
	u32 cnt = 200;

	aw869x_ram_init(aw_haptic, true);
	haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_DETCTRL, AW869X_BIT_DETCTRL_DIAG_GO_MASK,
				 AW869X_BIT_DETCTRL_DIAG_GO_ENABLE);
	while (cnt--) {
		haptic_hv_i2c_reads(aw_haptic, AW869X_REG_DETCTRL, &reg_val, AW_I2C_BYTE_ONE);
		if ((reg_val & 0x01) == 0) {
			aw869x_ram_init(aw_haptic, false);
			return 0;
		}
		usleep_range(200, 400);
	}
	aw_err("calibration offset failed!");
	aw869x_ram_init(aw_haptic, false);

	return -ERANGE;
}

/*****************************************************
 *
 * trig config
 *
 *****************************************************/

static void aw869x_auto_bst_enable(struct aw_haptic *aw_haptic, u8 flag)
{
	aw_haptic->auto_boost = flag;
	if (flag) {
		haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_BST_AUTO,
					 AW869X_BIT_BST_AUTO_BST_AUTOSW_MASK,
					 AW869X_BIT_BST_AUTO_BST_AUTOMATIC_BOOST);
	} else {
		haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_BST_AUTO,
					 AW869X_BIT_BST_AUTO_BST_AUTOSW_MASK,
					 AW869X_BIT_BST_AUTO_BST_MANUAL_BOOST);
	}
}

/*****************************************************
 *
 * vbat mode
 *
 *****************************************************/
static void aw869x_vbat_mode_config(struct aw_haptic *aw_haptic, u8 flag)
{
	if (flag == AW_CONT_VBAT_HW_COMP_MODE) {
		haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_ADCTEST,
					 AW869X_BIT_ADCTEST_VBAT_MODE_MASK,
					 AW869X_BIT_ADCTEST_VBAT_HW_COMP);
	} else {
		haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_ADCTEST,
					 AW869X_BIT_ADCTEST_VBAT_MODE_MASK,
					 AW869X_BIT_ADCTEST_VBAT_SW_COMP);
	}
}

static void aw869x_get_vbat(struct aw_haptic *aw_haptic)
{
	u8 reg_val = 0;
	u32 cont = 200;

	if (aw_haptic->vbat &&
	    time_before(jiffies, aw_haptic->last_vbat_jiffies + 30 * HZ))
		return;

	aw869x_stop(aw_haptic);
	aw869x_ram_init(aw_haptic, true);
	haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_DETCTRL, AW869X_BIT_DETCTRL_VBAT_GO_MASK,
				 AW869X_BIT_DETCTRL_VABT_GO_ENABLE);

	while (cont--) {
		haptic_hv_i2c_reads(aw_haptic, AW869X_REG_DETCTRL, &reg_val, AW_I2C_BYTE_ONE);
		if ((reg_val & 0x02) == 0)
			break;
		usleep_range(200, 400);
	}

	haptic_hv_i2c_reads(aw_haptic, AW869X_REG_VBATDET, &reg_val, AW_I2C_BYTE_ONE);
	aw_haptic->vbat = AW869X_VBAT_FORMULA(reg_val);
	if (aw_haptic->vbat > AW_VBAT_MAX) {
		aw_haptic->vbat = AW_VBAT_MAX;
		aw_dbg("vbat max limit = %d", aw_haptic->vbat);
	}
	if (aw_haptic->vbat < AW_VBAT_MIN) {
		aw_haptic->vbat = AW_VBAT_MIN;
		aw_dbg("vbat min limit = %d", aw_haptic->vbat);
	}
	aw_haptic->last_vbat_jiffies = jiffies;
	aw_info("aw_haptic->vbat=%dmV", aw_haptic->vbat);
	aw869x_ram_init(aw_haptic, false);
}

/*****************************************************
 *
 * f0
 *
 *****************************************************/
static int aw869x_read_f0(struct aw_haptic *aw_haptic)
{
	u8 reg_val[2];
	u16 f0_reg;
	int ret;

	ret = haptic_hv_i2c_reads(aw_haptic, AW869X_REG_F_LRA_F0_H,
				  reg_val, sizeof(reg_val));
	if (ret)
		return ret;

	f0_reg = (reg_val[0] << 8) | reg_val[1];
	if (!f0_reg)
		return -ERANGE;

	aw_haptic->f0 = AW869X_F0_FORMULA(f0_reg, aw_haptic->info.f0_coeff);
	return 0;
}

static void aw869x_set_rtp_aei(struct aw_haptic *aw_haptic, bool flag)
{
	if (aw_haptic->rtp_aei_enabled == flag)
		return;

	if (flag) {
		haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_SYSINTM,
					 AW869X_BIT_SYSINTM_FF_AE_MASK,
					 AW869X_BIT_SYSINTM_FF_AE_EN);
	} else {
		haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_SYSINTM,
					 AW869X_BIT_SYSINTM_FF_AE_MASK,
					 AW869X_BIT_SYSINTM_FF_AE_OFF);
	}
	aw_haptic->rtp_aei_enabled = flag;
}

static void aw869x_upload_lra(struct aw_haptic *aw_haptic, u32 flag)
{
	u8 zero = 0x00;
	u8 f0 = 0;
	u8 osc = 0;

	switch (flag) {
	case AW_WRITE_ZERO:
		aw_info("write zero to trim_lra!");
		haptic_hv_i2c_writes(aw_haptic, AW869X_REG_TRIM_LRA, &zero, AW_I2C_BYTE_ONE);
		break;
	case AW_F0_CALI_LRA:
		aw_info("f0_cali_lra=%d", aw_haptic->f0_cali_data);
		f0 = (u8)aw_haptic->f0_cali_data;
		haptic_hv_i2c_writes(aw_haptic, AW869X_REG_TRIM_LRA, &f0, AW_I2C_BYTE_ONE);
		break;
	case AW_OSC_CALI_LRA:
		aw_info("rtp_cali_lra=%d", aw_haptic->osc_cali_data);
		osc = (u8)aw_haptic->osc_cali_data;
		haptic_hv_i2c_writes(aw_haptic, AW869X_REG_TRIM_LRA, &osc, AW_I2C_BYTE_ONE);
		break;
	default:
		break;
	}
}

/*****************************************************
 *
 * haptic cont
 *
 *****************************************************/

/*****************************************************
 *
 * haptic f0 cali
 *
 *****************************************************/
static int aw869x_get_f0(struct aw_haptic *aw_haptic)
{
	u8 reg_val = 0;
	u8 f0_param[5] = {0};
	u32 t_f0_ms = 0;
	u32 t_f0_trace_ms = 0;
	int ret = 0;

	aw_haptic->f0 = aw_haptic->info.f0_pre;
	/* f0 calibrate work mode */
	aw869x_stop(aw_haptic);
	aw869x_play_mode(aw_haptic, AW_CONT_MODE);
	haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_CONT_CTRL,
				 (AW869X_BIT_CONT_CTRL_EN_CLOSE_MASK &
				  AW869X_BIT_CONT_CTRL_F0_DETECT_MASK),
				 (AW869X_BIT_CONT_CTRL_OPEN_PLAYBACK |
				  AW869X_BIT_CONT_CTRL_F0_DETECT_ENABLE));
	/* LPF */
	haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_DATCTRL,
				 (AW869X_BIT_DATCTRL_FC_MASK & AW869X_BIT_DATCTRL_LPF_ENABLE_MASK),
				 (AW869X_BIT_DATCTRL_FC_1000HZ | AW869X_BIT_DATCTRL_LPF_ENABLE));
	/* f0 driver level */
	haptic_hv_i2c_writes(aw_haptic, AW869X_REG_DRV_LVL,
			     &aw_haptic->info.cont_drv_lvl, AW_I2C_BYTE_ONE);
	/* f0 trace parameter */
	f0_param[1] = aw_haptic->info.f0_trace_parameter[2]; /* f0_repeat_num */
	f0_param[2] = aw_haptic->info.f0_trace_parameter[3]; /* f0_trace_num */
	f0_param[3] = aw_haptic->info.f0_trace_parameter[0]; /* f0_pre_num */
	f0_param[4] = aw_haptic->info.f0_trace_parameter[1]; /* f0_wait_num */
	f0_param[0] = (f0_param[3] << 4) | (f0_param[4] << 0); /* f0_1 */
	haptic_hv_i2c_writes(aw_haptic, AW869X_REG_NUM_F0_1, f0_param, AW_I2C_BYTE_THREE);
	/* clear aw_haptic interrupt */
	haptic_hv_i2c_reads(aw_haptic, AW869X_REG_SYSINT, &reg_val, AW_I2C_BYTE_ONE);
	/* play go */
	aw869x_play_go(aw_haptic, true);
	/* f0 trace time */
	if (!aw_haptic->pre_f0) {
		aw_err("aw_haptic->pre_f0=0!!");
		return -ERANGE;
	}
	t_f0_ms = 1000 * 10 / aw_haptic->pre_f0;
	t_f0_trace_ms = t_f0_ms * (f0_param[3] + f0_param[4] +
			(f0_param[2] + f0_param[4]) * (f0_param[1] - 1));
	usleep_range(t_f0_trace_ms * 1000, t_f0_trace_ms * 1000 + 500);
	aw869x_wait_enter_standby(aw_haptic);
	ret = aw869x_read_f0(aw_haptic);
	/* restore default config */
	haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_CONT_CTRL,
				 (AW869X_BIT_CONT_CTRL_EN_CLOSE_MASK &
				  AW869X_BIT_CONT_CTRL_F0_DETECT_MASK),
				 (AW869X_BIT_CONT_CTRL_CLOSE_PLAYBACK |
				  AW869X_BIT_CONT_CTRL_F0_DETECT_DISABLE));

	return ret;
}

static int aw869x_set_pref0(struct aw_haptic *aw_haptic, u32 f0_pre)
{
	u8 reg_val[2] = {0};
	u32 f0_reg = 0;

	if (!(f0_pre && aw_haptic->info.f0_coeff)) {
		aw_err("Divisor is 0! f0_pre=%d, f0_coeff=%d", f0_pre, aw_haptic->info.f0_coeff);
		return -EPERM;
	}
	f0_reg = 1000000000 / (f0_pre * aw_haptic->info.f0_coeff);
	reg_val[0] = (u8)((f0_reg >> 8) & 0xff);
	reg_val[1] = (u8)((f0_reg >> 0) & 0xff);
	haptic_hv_i2c_writes(aw_haptic, AW869X_REG_F_PRE_H, reg_val, AW_I2C_BYTE_TWO);

	return 0;
}

static void aw869x_misc_para_init(struct aw_haptic *aw_haptic)
{
	haptic_hv_i2c_writes(aw_haptic, AW869X_REG_BSTDBG1,
			     aw_haptic->info.bstdbg, AW_I2C_BYTE_THREE);
	haptic_hv_i2c_writes(aw_haptic, AW869X_REG_TSET, &aw_haptic->info.tset, AW_I2C_BYTE_ONE);
	haptic_hv_i2c_writes(aw_haptic, AW869X_REG_R_SPARE,
			     &aw_haptic->info.r_spare, AW_I2C_BYTE_ONE);
	haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_ANADBG, AW869X_BIT_ANADBG_IOC_MASK,
				 AW869X_BIT_ANADBG_IOC_4P65A);
	haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_ANACTRL, AW869X_BIT_ANACTRL_LRA_SRC_MASK,
				 AW869X_BIT_ANACTRL_LRA_SRC_REG);
	/* beme config */
	haptic_hv_i2c_writes(aw_haptic, AW869X_REG_BEMF_VTHH_H,
			     aw_haptic->info.bemf_config, AW_I2C_BYTE_FOUR);
	aw_haptic->pre_f0 = aw_haptic->info.f0_pre;
	aw869x_set_pref0(aw_haptic, aw_haptic->info.f0_pre);
	aw869x_protect_config(aw_haptic, AW869X_BIT_PRTIME_DEFAULT_VALUE,
			      AW869X_BIT_PRLVL_PRLVL_DEFAULT_VALUE);
}

static void aw869x_interrupt_setup(struct aw_haptic *aw_haptic)
{
	u8 reg_val = 0;

	haptic_hv_i2c_reads(aw_haptic, AW869X_REG_SYSINT, &reg_val, AW_I2C_BYTE_ONE);
	aw_info("reg SYSINT=0x%x", reg_val);
	/* edge int mode */
	haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_DBGCTRL, AW869X_BIT_DBGCTRL_INT_MODE_MASK,
				 AW869X_BIT_DBGCTRL_INT_MODE_EDGE);
	/* int enable */
	haptic_hv_i2c_write_bits(aw_haptic, AW869X_REG_SYSINTM,
				 (AW869X_BIT_SYSINTM_BSTERR_MASK & AW869X_BIT_SYSINTM_OV_MASK &
				  AW869X_BIT_SYSINTM_UVLO_MASK & AW869X_BIT_SYSINTM_OCD_MASK &
				  AW869X_BIT_SYSINTM_OT_MASK),
				 (AW869X_BIT_SYSINTM_BSTERR_OFF | AW869X_BIT_SYSINTM_OV_OFF |
				  AW869X_BIT_SYSINTM_UVLO_EN | AW869X_BIT_SYSINTM_OCD_EN |
				  AW869X_BIT_SYSINTM_OT_EN));
}

/*****************************************************
 *
 * device tree
 *
 *****************************************************/
const struct aw_haptic_func aw869x_func_list = {
	.play_stop = aw869x_stop,
	.get_vbat = aw869x_get_vbat,

	.offset_cali = aw869x_offset_cali,
	.judge_rtp_going = aw869x_judge_rtp_going,
	.set_bst_peak_cur = aw869x_set_bst_peak_cur,
	.set_pwm = aw869x_set_pwm,
	.play_mode = aw869x_play_mode,
	.interrupt_setup = aw869x_interrupt_setup,
	.auto_bst_enable = aw869x_auto_bst_enable,
	.vbat_mode_config = aw869x_vbat_mode_config,
	.set_wav_seq_loop = aw869x_set_wav_seq_loop,
	.container_update = aw869x_container_update,

	.irq_clear = aw869x_irq_clear,
	.play_go = aw869x_play_go,
	.misc_para_init = aw869x_misc_para_init,
	.set_rtp_aei = aw869x_set_rtp_aei,
	.set_gain = aw869x_set_gain,
	.upload_lra = aw869x_upload_lra,
	.get_f0 = aw869x_get_f0,
};
