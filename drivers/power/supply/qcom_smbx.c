// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2016-2019 The Linux Foundation. All rights reserved.
 * Copyright (c) 2023, Linaro Ltd.
 * Author: Casey Connolly <casey.connolly@linaro.org>
 *
 * This driver is for the switch-mode battery charger and boost
 * hardware found in pmi8998 and related PMICs.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/devm-helpers.h>
#include <linux/gpio/consumer.h>
#include <linux/iio/consumer.h>
#include <linux/interrupt.h>
#include <linux/kdev_t.h>
#include <linux/kernel.h>
#include <linux/kobject.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/overflow.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeirq.h>
#include <linux/of.h>
#include <linux/oneplus/boot_mode.h>
#include <linux/power/bq27xxx_battery.h>
#include <linux/power/oneplus_dash.h>
#include <linux/power/qcom_smb5.h>
#include <linux/power_supply.h>
#include <linux/proc_fs.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/thermal.h>
#include <linux/types.h>
#include <linux/uaccess.h>
#include <linux/usb/gadget.h>
#include <linux/usb/pd.h>
#include <linux/usb/role.h>
#include <linux/usb/tcpm.h>
#include <linux/workqueue.h>
#include <soc/qcom/qcom-spmi-pmic.h>

/* clang-format off */
#define BATTERY_CHARGER_STATUS_1			0x06
#define BVR_INITIAL_RAMP_BIT				BIT(7)
#define CC_SOFT_TERMINATE_BIT				BIT(6)
#define STEP_CHARGING_STATUS_SHIFT			3
#define STEP_CHARGING_STATUS_MASK			GENMASK(5, 3)
#define BATTERY_CHARGER_STATUS_MASK			GENMASK(2, 0)

#define BATTERY_CHARGER_STATUS_2			0x07
#define INPUT_CURRENT_LIMITED_BIT			BIT(7)
#define CHARGER_ERROR_STATUS_SFT_EXPIRE_BIT		BIT(6)
#define CHARGER_ERROR_STATUS_BAT_OV_BIT			BIT(5)
#define CHARGER_ERROR_STATUS_BAT_TERM_MISSING_BIT	BIT(4)
#define BAT_TEMP_STATUS_MASK				GENMASK(3, 0)
#define BAT_TEMP_STATUS_SOFT_LIMIT_MASK			GENMASK(3, 2)
#define BAT_TEMP_STATUS_HOT_SOFT_LIMIT_BIT		BIT(3)
#define BAT_TEMP_STATUS_COLD_SOFT_LIMIT_BIT		BIT(2)
#define BAT_TEMP_STATUS_TOO_HOT_BIT			BIT(1)
#define BAT_TEMP_STATUS_TOO_COLD_BIT			BIT(0)
#define SMB5_BAT_OV_BIT					BIT(1)

#define BATTERY_CHARGER_STATUS_4			0x0A
#define CHARGE_CURRENT_POST_JEITA_MASK			GENMASK(7, 0)

#define BATTERY_CHARGER_STATUS_7			0x0D
#define ENABLE_TRICKLE_BIT				BIT(7)
#define ENABLE_PRE_CHARGING_BIT				BIT(6)
#define ENABLE_FAST_CHARGING_BIT			BIT(5)
#define ENABLE_FULLON_MODE_BIT				BIT(4)
#define TOO_COLD_ADC_BIT				BIT(3)
#define TOO_HOT_ADC_BIT					BIT(2)
#define HOT_SL_ADC_BIT					BIT(1)
#define COLD_SL_ADC_BIT					BIT(0)
#define SMB5_BAT_TEMP_HOT_SOFT_BIT			BIT(5)
#define SMB5_BAT_TEMP_COLD_SOFT_BIT			BIT(4)
#define SMB5_BAT_TEMP_TOO_HOT_BIT			BIT(3)
#define SMB5_BAT_TEMP_TOO_COLD_BIT			BIT(2)

#define CHARGING_ENABLE_CMD				0x42
#define CHARGING_ENABLE_CMD_BIT				BIT(0)

#define CHGR_CFG2					0x51
#define CHG_EN_SRC_BIT					BIT(7)
#define CHG_EN_POLARITY_BIT				BIT(6)
#define PRETOFAST_TRANSITION_CFG_BIT			BIT(5)
#define BAT_OV_ECC_BIT					BIT(4)
#define I_TERM_BIT					BIT(3)
#define AUTO_RECHG_BIT					BIT(2)
#define EN_ANALOG_DROP_IN_VBATT_BIT			BIT(1)
#define CHARGER_INHIBIT_BIT				BIT(0)

#define PRE_CHARGE_CURRENT_CFG				0x60
#define PRE_CHARGE_CURRENT_SETTING_MASK			GENMASK(5, 0)

#define FAST_CHARGE_CURRENT_CFG				0x61
#define FAST_CHARGE_CURRENT_SETTING_MASK		GENMASK(7, 0)

#define FLOAT_VOLTAGE_CFG				0x70
#define FLOAT_VOLTAGE_SETTING_MASK			GENMASK(7, 0)

#define FG_UPDATE_CFG_2_SEL				0x7D
#define SOC_LT_OTG_THRESH_SEL_BIT			BIT(3)
#define SOC_LT_CHG_RECHARGE_THRESH_SEL_BIT		BIT(2)
#define VBT_LT_CHG_RECHARGE_THRESH_SEL_BIT		BIT(1)
#define IBT_LT_CHG_TERM_THRESH_SEL_BIT			BIT(0)

#define JEITA_EN_CFG					0x90
#define JEITA_EN_HARDLIMIT_BIT				BIT(4)
#define JEITA_EN_HOT_SL_FCV_BIT				BIT(3)
#define JEITA_EN_COLD_SL_FCV_BIT			BIT(2)
#define JEITA_EN_HOT_SL_CCC_BIT				BIT(1)
#define JEITA_EN_COLD_SL_CCC_BIT			BIT(0)

#define INT_RT_STS					0x310
#define TYPE_C_CHANGE_RT_STS_BIT			BIT(7)
#define USBIN_ICL_CHANGE_RT_STS_BIT			BIT(6)
#define USBIN_SOURCE_CHANGE_RT_STS_BIT			BIT(5)
#define USBIN_PLUGIN_RT_STS_BIT				BIT(4)
#define USBIN_OV_RT_STS_BIT				BIT(3)
#define USBIN_UV_RT_STS_BIT				BIT(2)
#define USBIN_LT_3P6V_RT_STS_BIT			BIT(1)
#define USBIN_COLLAPSE_RT_STS_BIT			BIT(0)

#define OTG_CFG						0x153
#define OTG_RESERVED_MASK				GENMASK(7, 6)
#define DIS_OTG_ON_TLIM_BIT				BIT(5)
#define QUICKSTART_OTG_FASTROLESWAP_BIT			BIT(4)
#define INCREASE_DFP_TIME_BIT				BIT(3)
#define ENABLE_OTG_IN_DEBUG_MODE_BIT			BIT(2)
#define OTG_EN_SRC_CFG_BIT				BIT(1)
#define CONCURRENT_MODE_CFG_BIT				BIT(0)

#define OTG_ENG_OTG_CFG					0x1C0
#define ENG_BUCKBOOST_HALT1_8_MODE_BIT			BIT(0)

#define APSD_STATUS					0x307
#define APSD_STATUS_7_BIT				BIT(7)
#define HVDCP_CHECK_TIMEOUT_BIT				BIT(6)
#define SLOW_PLUGIN_TIMEOUT_BIT				BIT(5)
#define ENUMERATION_DONE_BIT				BIT(4)
#define VADP_CHANGE_DONE_AFTER_AUTH_BIT			BIT(3)
#define QC_AUTH_DONE_STATUS_BIT				BIT(2)
#define QC_CHARGER_BIT					BIT(1)
#define APSD_DTC_STATUS_DONE_BIT			BIT(0)

#define APSD_RESULT_STATUS				0x308
#define ICL_OVERRIDE_LATCH_BIT				BIT(7)
#define APSD_RESULT_STATUS_MASK				GENMASK(6, 0)
#define QC_3P0_BIT					BIT(6)
#define QC_2P0_BIT					BIT(5)
#define FLOAT_CHARGER_BIT				BIT(4)
#define DCP_CHARGER_BIT					BIT(3)
#define CDP_CHARGER_BIT					BIT(2)
#define OCP_CHARGER_BIT					BIT(1)
#define SDP_CHARGER_BIT					BIT(0)

#define USBIN_CMD_IL					0x340
#define USBIN_SUSPEND_BIT				BIT(0)

#define TYPE_C_STATUS_1					0x30B
#define UFP_TYPEC_MASK					GENMASK(7, 5)
#define UFP_TYPEC_RDSTD_BIT				BIT(7)
#define UFP_TYPEC_RD1P5_BIT				BIT(6)
#define UFP_TYPEC_RD3P0_BIT				BIT(5)
#define UFP_TYPEC_FMB_255K_BIT				BIT(4)
#define UFP_TYPEC_FMB_301K_BIT				BIT(3)
#define UFP_TYPEC_FMB_523K_BIT				BIT(2)
#define UFP_TYPEC_FMB_619K_BIT				BIT(1)
#define UFP_TYPEC_OPEN_OPEN_BIT				BIT(0)

#define TYPE_C_STATUS_2					0x30C
#define DFP_RA_OPEN_BIT					BIT(7)
#define TIMER_STAGE_BIT					BIT(6)
#define EXIT_UFP_MODE_BIT				BIT(5)
#define EXIT_DFP_MODE_BIT				BIT(4)
#define DFP_TYPEC_MASK					GENMASK(3, 0)
#define DFP_RD_OPEN_BIT					BIT(3)
#define DFP_RD_RA_VCONN_BIT				BIT(2)
#define DFP_RD_RD_BIT					BIT(1)
#define DFP_RA_RA_BIT					BIT(0)

#define TYPE_C_STATUS_3					0x30D
#define ENABLE_BANDGAP_BIT				BIT(7)
#define U_USB_GND_NOVBUS_BIT				BIT(6)
#define U_USB_FLOAT_NOVBUS_BIT				BIT(5)
#define U_USB_GND_BIT					BIT(4)
#define U_USB_FMB1_BIT					BIT(3)
#define U_USB_FLOAT1_BIT				BIT(2)
#define U_USB_FMB2_BIT					BIT(1)
#define U_USB_FLOAT2_BIT				BIT(0)

#define TYPE_C_STATUS_4					0x30E
#define UFP_DFP_MODE_STATUS_BIT				BIT(7)
#define TYPEC_VBUS_STATUS_BIT				BIT(6)
#define TYPEC_VBUS_ERROR_STATUS_BIT			BIT(5)
#define TYPEC_DEBOUNCE_DONE_STATUS_BIT			BIT(4)
#define TYPEC_UFP_AUDIO_ADAPT_STATUS_BIT		BIT(3)
#define TYPEC_VCONN_OVERCURR_STATUS_BIT			BIT(2)
#define CC_ORIENTATION_BIT				BIT(1)
#define CC_ATTACHED_BIT					BIT(0)

#define TYPE_C_STATUS_5					0x30F
#define TRY_SOURCE_FAILED_BIT				BIT(6)
#define TRY_SINK_FAILED_BIT				BIT(5)
#define TIMER_STAGE_2_BIT				BIT(4)
#define TYPEC_LEGACY_CABLE_STATUS_BIT			BIT(3)
#define TYPEC_NONCOMP_LEGACY_CABLE_STATUS_BIT		BIT(2)
#define TYPEC_TRYSOURCE_DETECT_STATUS_BIT		BIT(1)
#define TYPEC_TRYSINK_DETECT_STATUS_BIT			BIT(0)

#define CMD_APSD					0x341
#define ICL_OVERRIDE_BIT				BIT(1)
#define APSD_RERUN_BIT					BIT(0)

#define TYPE_C_CFG					0x358
#define APSD_START_ON_CC_BIT				BIT(7)
#define WAIT_FOR_APSD_BIT				BIT(6)
#define FACTORY_MODE_DETECTION_EN_BIT			BIT(5)
#define FACTORY_MODE_ICL_3A_4A_BIT			BIT(4)
#define FACTORY_MODE_DIS_CHGING_CFG_BIT			BIT(3)
#define SUSPEND_NON_COMPLIANT_CFG_BIT			BIT(2)
#define VCONN_OC_CFG_BIT				BIT(1)
#define TYPE_C_OR_U_USB_BIT				BIT(0)

#define TYPE_C_CFG_2					0x359
#define TYPE_C_DFP_CURRSRC_MODE_BIT			BIT(7)
#define DFP_CC_1P4V_OR_1P6V_BIT				BIT(6)
#define VCONN_SOFTSTART_CFG_MASK			GENMASK(5, 4)
#define EN_TRY_SOURCE_MODE_BIT				BIT(3)
#define USB_FACTORY_MODE_ENABLE_BIT			BIT(2)
#define TYPE_C_UFP_MODE_BIT				BIT(1)
#define EN_80UA_180UA_CUR_SOURCE_BIT			BIT(0)

#define TYPE_C_CFG_3					0x35A
#define TVBUS_DEBOUNCE_BIT				BIT(7)
#define TYPEC_LEGACY_CABLE_INT_EN_BIT			BIT(6)
#define TYPEC_NONCOMPLIANT_LEGACY_CABLE_INT_EN_B	BIT(5)
#define TYPEC_TRYSOURCE_DETECT_INT_EN_BIT		BIT(4)
#define TYPEC_TRYSINK_DETECT_INT_EN_BIT			BIT(3)
#define EN_TRYSINK_MODE_BIT				BIT(2)
#define EN_LEGACY_CABLE_DETECTION_BIT			BIT(1)
#define ALLOW_PD_DRING_UFP_TCCDB_BIT			BIT(0)

#define USBIN_OPTIONS_1_CFG				0x362
#define CABLE_R_SEL_BIT					BIT(7)
#define HVDCP_AUTH_ALG_EN_CFG_BIT			BIT(6)
#define HVDCP_AUTONOMOUS_MODE_EN_CFG_BIT		BIT(5)
#define INPUT_PRIORITY_BIT				BIT(4)
#define AUTO_SRC_DETECT_BIT				BIT(3)
#define HVDCP_EN_BIT					BIT(2)
#define VADP_INCREMENT_VOLTAGE_LIMIT_BIT		BIT(1)
#define VADP_TAPER_TIMER_EN_BIT				BIT(0)

#define USBIN_OPTIONS_2_CFG				0x363
#define WIPWR_RST_EUD_CFG_BIT				BIT(7)
#define SWITCHER_START_CFG_BIT				BIT(6)
#define DCD_TIMEOUT_SEL_BIT				BIT(5)
#define OCD_CURRENT_SEL_BIT				BIT(4)
#define SLOW_PLUGIN_TIMER_EN_CFG_BIT			BIT(3)
#define FLOAT_OPTIONS_MASK				GENMASK(2, 0)
#define FLOAT_DIS_CHGING_CFG_BIT			BIT(2)
#define SUSPEND_FLOAT_CFG_BIT				BIT(1)
#define FORCE_FLOAT_SDP_CFG_BIT				BIT(0)

#define TAPER_TIMER_SEL_CFG				0x364
#define TYPEC_SPARE_CFG_BIT				BIT(7)
#define TYPEC_DRP_DFP_TIME_CFG_BIT			BIT(5)
#define TAPER_TIMER_SEL_MASK				GENMASK(1, 0)

#define USBIN_LOAD_CFG					0x365
#define USBIN_OV_CH_LOAD_OPTION_BIT			BIT(7)
#define ICL_OVERRIDE_AFTER_APSD_BIT			BIT(4)
#define SMB5_USBIN_COLLAPSE_GF_MASK			GENMASK(1, 0)

#define USBIN_ICL_OPTIONS				0x366
#define CFG_USB3P0_SEL_BIT				BIT(2)
#define USB51_MODE_BIT					BIT(1)
#define USBIN_MODE_CHG_BIT				BIT(0)

#define TYPE_C_INTRPT_ENB_SOFTWARE_CTRL			0x368
#define EXIT_SNK_BASED_ON_CC_BIT			BIT(7)
#define VCONN_EN_ORIENTATION_BIT			BIT(6)
#define TYPEC_VCONN_OVERCURR_INT_EN_BIT			BIT(5)
#define VCONN_EN_SRC_BIT				BIT(4)
#define VCONN_EN_VALUE_BIT				BIT(3)
#define TYPEC_POWER_ROLE_CMD_MASK			GENMASK(2, 0)
#define UFP_EN_CMD_BIT					BIT(2)
#define DFP_EN_CMD_BIT					BIT(1)
#define TYPEC_DISABLE_CMD_BIT				BIT(0)

#define USBIN_CURRENT_LIMIT_CFG				0x370
#define USBIN_CURRENT_LIMIT_MASK			GENMASK(7, 0)
#define SMB5_CMD_ICL_OVERRIDE				0x342
#define SMB5_CMD_ICL_OVERRIDE_BIT			BIT(0)
#define SMB5_USBIN_ADAPTER_ALLOW_OVERRIDE		0x344
#define SMB5_ADAPTER_ALLOW_MASK				GENMASK(3, 0)
#define SMB5_ADAPTER_ALLOW_DEFAULT			0x00
#define SMB5_ADAPTER_ALLOW_5V				BIT(0)
#define SMB5_ADAPTER_ALLOW_9V				BIT(1)
#define SMB5_ADAPTER_ALLOW_CONTINUOUS			BIT(3)
#define SMB5_DCDC_CMD_OTG				0x140
#define SMB5_OTG_EN_BIT					BIT(0)
#define SMB5_DCDC_FSW_SEL				0x150
#define SMB5_DCDC_FSW_SEL_MASK				GENMASK(4, 0)
#define SMB5_FSW_600KHZ_RAW				0x0f
#define SMB5_FSW_800KHZ_RAW				0x0b
#define SMB5_FSW_1050KHZ_RAW				0x08
#define SMB5_TYPEC_SNK_STATUS				0x506
#define SMB5_SNK_RP_STD_BIT				BIT(3)
#define SMB5_SNK_RP_1P5_BIT				BIT(2)
#define SMB5_SNK_RP_3P0_BIT				BIT(1)

#define USBIN_AICL_OPTIONS_CFG				0x380
#define SUSPEND_ON_COLLAPSE_USBIN_BIT			BIT(7)
#define USBIN_AICL_HDC_EN_BIT				BIT(6)
#define USBIN_AICL_START_AT_MAX_BIT			BIT(5)
#define USBIN_AICL_RERUN_EN_BIT				BIT(4)
#define USBIN_AICL_ADC_EN_BIT				BIT(3)
#define USBIN_AICL_EN_BIT				BIT(2)
#define USBIN_HV_COLLAPSE_RESPONSE_BIT			BIT(1)
#define USBIN_LV_COLLAPSE_RESPONSE_BIT			BIT(0)

#define USBIN_5V_AICL_THRESHOLD_CFG			0x381
#define USBIN_5V_AICL_THRESHOLD_CFG_MASK		GENMASK(2, 0)

#define USBIN_CONT_AICL_THRESHOLD_CFG			0x384
#define USBIN_CONT_AICL_THRESHOLD_CFG_MASK		GENMASK(5, 0)

#define DC_ENG_SSUPPLY_CFG2				0x4C1
#define ENG_SSUPPLY_IVREF_OTG_SS_MASK			GENMASK(2, 0)
#define OTG_SS_SLOW					0x3

#define DCIN_AICL_REF_SEL_CFG				0x481
#define DCIN_CONT_AICL_THRESHOLD_CFG_MASK		GENMASK(5, 0)

#define WI_PWR_OPTIONS					0x495
#define CHG_OK_BIT					BIT(7)
#define WIPWR_UVLO_IRQ_OPT_BIT				BIT(6)
#define BUCK_HOLDOFF_ENABLE_BIT				BIT(5)
#define CHG_OK_HW_SW_SELECT_BIT				BIT(4)
#define WIPWR_RST_ENABLE_BIT				BIT(3)
#define DCIN_WIPWR_IRQ_SELECT_BIT			BIT(2)
#define AICL_SWITCH_ENABLE_BIT				BIT(1)
#define ZIN_ICL_ENABLE_BIT				BIT(0)

#define ICL_STATUS					0x607
#define SMB5_AICL_ICL_STATUS				0x108
#define SMB5_POWER_PATH_STATUS				0x10B
#define SMB5_BATTERY_CHARGER_STATUS_5			0x0B
#define SMB5_CHARGE_ENABLED_MASK			GENMASK(2, 0)
#define SMB5_CHARGING_PAUSE_CMD				0x43
#define SMB5_CHARGING_PAUSE_BIT				BIT(0)
#define INPUT_CURRENT_LIMIT_MASK			GENMASK(7, 0)

#define POWER_PATH_STATUS				0x60B
#define P_PATH_INPUT_SS_DONE_BIT			BIT(7)
#define P_PATH_USBIN_SUSPEND_STS_BIT			BIT(6)
#define P_PATH_DCIN_SUSPEND_STS_BIT			BIT(5)
#define P_PATH_USE_USBIN_BIT				BIT(4)
#define P_PATH_USE_DCIN_BIT				BIT(3)
#define P_PATH_POWER_PATH_MASK				GENMASK(2, 1)
#define P_PATH_VALID_INPUT_POWER_SOURCE_STS_BIT		BIT(0)

#define BARK_BITE_WDOG_PET				0x643
#define BARK_BITE_WDOG_PET_BIT				BIT(0)

#define WD_CFG						0x651
#define WATCHDOG_TRIGGER_AFP_EN_BIT			BIT(7)
#define BARK_WDOG_INT_EN_BIT				BIT(6)
#define BITE_WDOG_INT_EN_BIT				BIT(5)
#define SFT_AFTER_WDOG_IRQ_MASK				GENMASK(4, 3)
#define WDOG_IRQ_SFT_BIT				BIT(2)
#define WDOG_TIMER_EN_ON_PLUGIN_BIT			BIT(1)
#define WDOG_TIMER_EN_BIT				BIT(0)

#define SNARL_BARK_BITE_WD_CFG				0x653
#define BITE_WDOG_DISABLE_CHARGING_CFG_BIT		BIT(7)
#define SNARL_WDOG_TIMEOUT_MASK				GENMASK(6, 4)
#define BARK_WDOG_TIMEOUT_MASK				GENMASK(3, 2)
#define BITE_WDOG_TIMEOUT_MASK				GENMASK(1, 0)

#define AICL_RERUN_TIME_CFG				0x661
#define AICL_RERUN_TIME_MASK				GENMASK(1, 0)

#define STAT_CFG					0x690
#define STAT_SW_OVERRIDE_VALUE_BIT			BIT(7)
#define STAT_SW_OVERRIDE_CFG_BIT			BIT(6)
#define STAT_PARALLEL_OFF_DG_CFG_MASK			GENMASK(5, 4)
#define STAT_POLARITY_CFG_BIT				BIT(3)
#define STAT_PARALLEL_CFG_BIT				BIT(2)
#define STAT_FUNCTION_CFG_BIT				BIT(1)
#define STAT_IRQ_PULSING_EN_BIT				BIT(0)

#define SDP_CURRENT_UA					500000
#define CDP_CURRENT_UA					1500000
#define DCP_CURRENT_UA					1500000
#define CURRENT_MAX_UA					DCP_CURRENT_UA

/* pmi8998 registers represent current in increments of 1/40th of an amp */
#define CURRENT_SCALE_FACTOR				25000
#define SMB5_ICL_STEP_UA				50000
#define SMB5_ICL_MAX_UA					5000000
#define SMB5_FCC_STEP_UA				50000
#define SMB5_FCC_DEFAULT_MAX_UA				3000000
#define SMB5_FCC_FIXED_HV_MAX_UA			4200000
#define SMB5_FCC_HW_MAX_UA				5000000
#define SMB5_FCC_BOOT_SAFE_UA				2400000
#define SMB5_FLOAT_VOLTAGE_MIN_UV			3600000
#define SMB5_FLOAT_VOLTAGE_MAX_UV			4790000
#define SMB5_FLOAT_VOLTAGE_SAFE_MAX_UV			4450000
#define SMB5_FLOAT_VOLTAGE_STEP_UV			10000
#define SMB5_FLOAT_VOLTAGE_DEFAULT_UV			4390000
#define SMB5_DCP_ICL_UA					2000000
#define SMB5_CDP_ICL_UA					1500000
#define SMB5_RP1P5_ICL_UA				1500000
#define SMB5_RP3P0_ICL_UA				3000000
#define SMB5_DASH_ICL_UA				1800000
#define SMB5_USBIN_MIN_UV				4300000
#define SMB5_USBIN_MAX_UV				5800000
#define SMB5_PD_MAX_VOLTAGE_UV				9000000
#define SMB5_PD_USBIN_MAX_UV				10500000
#define SMB5_DASH_RESTORE_DELAY_MS			100
#define SMB5_DASH_RESTORE_RETRIES			4
#define SMB5_USB_DEFAULT_VOLTAGE_UV			5000000
#define SMB5_PD_FIXED_MAX_MA				3000
#define SMB5_PD_RESTORE_DELAY_MS				100
#define SMB5_CHARGE_GUARD_INTERVAL_MS			6000
#define SMB5_PD_RESTORE_RETRIES				4
#define SMB5_TCPM_PSY_FIXED_ONLINE			1
#define SMB5_TCPM_PSY_PPS_ONLINE			2
#define SMB5_PPS_START_DELAY_MS				1500
#define SMB5_PPS_ACTIVATE_NEXT_MS			300
#define SMB5_PPS_RAMP_INTERVAL_MS			1200
#define SMB5_PPS_KEEPALIVE_MS				5000
#define SMB5_PPS_RETRY_MS				500
#define SMB5_PPS_OP_SNK_MW				10000
#define SMB5_PPS_MIN_TARGET_MV				5400
#define SMB5_PPS_MAX_TARGET_MV				8400
#define SMB5_USB_CONN_DERATE_START_MC			52000
#define SMB5_USB_CONN_DERATE_END_MC			59000
#define SMB5_USB_CONN_DERATE_HYST_MC			2000
#define SMB5_USB_CONN_DERATE_MIN_UA			1500000
#define SMB5_USB_CONN_HOT_MC				60000
#define SMB5_USB_CONN_RECOVER_MC			45000
#define SMB5_USB_CONN_TEMP_MIN_C			35
#define SMB5_USB_CONN_TEMP_MAX_C			60
#define SMB5_USB_INTERVAL_MIN_C				8
#define SMB5_USB_INTERVAL_MAX_C				20
#define SMB5_USB_CONN_INTERVAL_BASE_MC			40000
#define SMB5_CALL_ON_FCC_UA				1500000
#define SMB5_USB_THERM_POLL_MS				2000
#define SMB5_USB_THERM_HOT_POLL_MS			1000
#define SMB5_SKIN_FASTCHG_THD_DEFAULT			41000
#define SMB5_SKIN_FASTCHG_LCDOFF_THD_DEFAULT		45000
#define SMB5_SKIN_NORCHG_THD_DEFAULT			41000
#define SMB5_SKIN_NORCHG_LCDOFF_THD_DEFAULT		45000
/* The voltage on the SMB5 USBIN current-sense channel is 0.2 V/A. */
#define SMB5_USBIN_UV_TO_UA				5
#define SMB5_MID_VALID_MIN_UV				1000000
#define SMB2_FLOAT_VOLTAGE_MIN_UV			3487500
#define SMB2_FLOAT_VOLTAGE_MAX_UV			4920000
#define SMB2_FLOAT_VOLTAGE_STEP_UV			7500
/* clang-format on */

enum charger_status {
	TRICKLE_CHARGE = 0,
	PRE_CHARGE,
	FAST_CHARGE,
	FULLON_CHARGE,
	TAPER_CHARGE,
	TERMINATE_CHARGE,
	INHIBIT_CHARGE,
	DISABLE_CHARGE,
};

struct smb_init_register {
	u16 addr;
	u8 mask;
	u8 val;
};

/* Disable ordinary charging before applying the vendor Dash collapse profile. */
static const struct smb_init_register smb5_dash_charge_config[] = {
	{ CHARGING_ENABLE_CMD, CHARGING_ENABLE_CMD_BIT, 0 },
	{ USBIN_5V_AICL_THRESHOLD_CFG, GENMASK(1, 0), GENMASK(1, 0) },
	{ USBIN_CONT_AICL_THRESHOLD_CFG, GENMASK(1, 0), GENMASK(1, 0) },
	{ USBIN_AICL_OPTIONS_CFG, SUSPEND_ON_COLLAPSE_USBIN_BIT |
	  USBIN_HV_COLLAPSE_RESPONSE_BIT | USBIN_LV_COLLAPSE_RESPONSE_BIT |
	  USBIN_AICL_RERUN_EN_BIT, SUSPEND_ON_COLLAPSE_USBIN_BIT |
	  USBIN_HV_COLLAPSE_RESPONSE_BIT | USBIN_LV_COLLAPSE_RESPONSE_BIT },
	{ USBIN_LOAD_CFG, SMB5_USBIN_COLLAPSE_GF_MASK, SMB5_USBIN_COLLAPSE_GF_MASK },
};

enum smb5_charge_state {
	SMB5_INHIBIT_CHARGE = 0,
	SMB5_TRICKLE_CHARGE,
	SMB5_PRE_CHARGE,
	SMB5_FULLON_CHARGE,
	SMB5_TAPER_CHARGE,
	SMB5_TERMINATE_CHARGE,
	SMB5_PAUSE_CHARGE,
	SMB5_DISABLE_CHARGE,
};

struct smb_match_data {
	const char *name;
	unsigned int power_path_status;
	unsigned int icl_status;
	unsigned int icl_step_ua;
	bool monitor_input;
};

struct smb5_dash_icl {
	/* Serializes ownership and writes to the input limit register. */
	struct mutex lock;
	struct device *owner;
	struct delayed_work restore_work;
	unsigned int previous;
	unsigned int applied;
	unsigned int retries;
	u8 charge_saved[ARRAY_SIZE(smb5_dash_charge_config)];
	unsigned int charge_steps;
	bool charge_sampled;
	bool restore_pending;
	bool source_changed;
};

static const struct smb_init_register smb5_pd_icl_mode[] = {
	{ USBIN_ICL_OPTIONS, USBIN_MODE_CHG_BIT, USBIN_MODE_CHG_BIT },
	{ SMB5_CMD_ICL_OVERRIDE, SMB5_CMD_ICL_OVERRIDE_BIT, 0 },
	{ USBIN_LOAD_CFG, ICL_OVERRIDE_AFTER_APSD_BIT, ICL_OVERRIDE_AFTER_APSD_BIT },
};

enum smb5_pd_icl_state {
	SMB5_PD_ICL_IDLE,
	SMB5_PD_ICL_PREPARE,
	SMB5_PD_ICL_RESTORE,
	SMB5_PD_ICL_ACTIVE,
};

struct smb5_pd_icl {
	struct delayed_work restore_work;
	struct delayed_work pps_work;
	enum smb5_pd_icl_state state;
	enum tcpm_sink_contract_mode mode;
	unsigned int previous;
	unsigned int retries;
	unsigned int voltage_uv;
	unsigned int prepared_voltage_uv;
	unsigned int current_ua;
	u8 mode_regs[ARRAY_SIZE(smb5_pd_icl_mode)];
	u8 saved_allow;
	u8 saved_fsw;
	u8 saved_aicl;
	bool input_suspended;
	bool forced_suspend;
	bool pps_active;
	bool pps_disabled;
};

enum smb5_therm_band {
	SMB5_THERM_COLD_CUTOFF = 0,
	SMB5_THERM_DEEP_COLD,
	SMB5_THERM_COLD,
	SMB5_THERM_COOL_RAMP,
	SMB5_THERM_OPTIMAL,
	SMB5_THERM_WARM_PROPORTIONAL,
	SMB5_THERM_HIGH_GUARD,
	SMB5_THERM_HOT_CUTOFF,
};

enum smb5_vbat_stage {
	SMB5_VBAT_STAGE_PEAK = 0,
	SMB5_VBAT_STAGE_HIGH,
	SMB5_VBAT_STAGE_MID,
	SMB5_VBAT_STAGE_TAPER,
};

struct smb5_therm_state {
	enum smb5_therm_band band;
	enum smb5_vbat_stage vbat_stage;
	unsigned int fcc_ua;
	unsigned int fv_uv;
	int temp_decic;
	int vbat_uv;
	bool sampled;
	bool inhibit;
};

enum smb5_charge_guard_state {
	SMB5_CHARGE_GUARD_IDLE,
	SMB5_CHARGE_GUARD_BLOCKED,
	SMB5_CHARGE_GUARD_RESTORE,
};

/**
 * struct smb_chip - smb chip structure
 * @dev:		Device reference for power_supply
 * @name:		The platform device name
 * @base:		Base address for smb registers
 * @regmap:		Register map
 * @match:		PMIC-specific register layout and capabilities
 * @batt_info:		Battery data from DT
 * @initial_charge_enable: Charging enable state before hardware setup
 * @status_change_work: Worker to handle plug/unplug events
 * @cable_irq:		USB plugin IRQ
 * @wakeup_enabled:	If the cable IRQ will cause a wakeup
 * @usb_in_i_chan:	USB_IN current measurement channel
 * @usb_in_v_chan:	USB_IN voltage measurement channel
 * @mid_v_chan:		SMB5 intermediate charge voltage measurement channel
 * @chg_psy:		Charger power supply instance
 * @batt_psy:		SMB5 battery power supply
 * @bms_psy:		Legacy BMS alias power supply
 * @fuel_gauge:		External battery fuel gauge
 * @battery_nb:		Notifier forwarding gauge and USB changes
 * @data_controller:	USB controller attached to the same physical port
 * @pd_supply:		USB Type-C supply for the same port
 * @dash_icl:		Temporary SMB5 input limit owned by Dash
 * @pd_icl:		USB PD input limit serialized by the Dash ICL lock
 * @therm:		Software proportional thermal and step-charging state
 * @max_fcc_ua:		Maximum battery fast-charge current in microamps
 * @max_fv_uv:		Maximum battery float voltage in microvolts
 * @usb_conn_fcc_ua:	Pre-emptive USB connector thermal current cap
 * @charge_guard_work:	Validate battery and input during ordinary charging
 * @charge_guard_state: Charger enable ownership serialized by the Dash ICL lock
 * @usb_conn_tz:	USB connector thermal zone for active protection
 * @usb_therm_work:	Periodic USB connector overtemp monitor
 * @usb_conn_lock:	Serializes the OTG setting and thermal source restriction
 * @usb_vbus_cutoff:	Optional external VBUS cutoff GPIO
 * @usb_vbus_disconnected: External VBUS cutoff is asserted
 * @skin_temp_dir:	Procfs directory for skin temperature thresholds
 * @fastchg_thd:	Fast-charge skin temperature threshold
 * @fastchg_lcdoff_thd:	LCD-off fast-charge skin temperature threshold
 * @norchg_thd:		Normal-charge skin temperature threshold
 * @norchg_lcdoff_thd:	LCD-off normal-charge skin temperature threshold
 * @cool_down:		Thermal cool-down throttling level
 * @charging_enabled:	Userspace charging enable flag
 * @mmi_charging_enable: MMI factory charging enable flag
 * @op_disable_charge:	OnePlus charging disable flag
 * @user_input_suspend:	Userspace USB input suspend flag
 * @otg_switch:		Userspace USB OTG switch flag
 * @usb_conn_sampled:	Connector thermal policy has a valid sample
 * @usb_therm_hot:	Active USB connector overtemp cutoff state
 * @usb_therm_fault:	Connector temperature unavailable
 * @usb_therm_input_fault: Connector current limits could not be enforced
 * @usb_source_pending: USB source restriction needs to be retried
 * @is_guacamole:	Cached machine compatibility for OnePlus Guacamole
 * @last_fcc_raw:	Cached raw FCC register value (-1 if uncached)
 * @last_fv_raw:	Cached raw float-voltage register value (-1 if uncached)
 * @last_icl_raw:	Cached raw USBIN ICL register value (-1 if uncached)
 */
struct smb_chip {
	struct device *dev;
	const char *name;
	unsigned int base;
	struct regmap *regmap;
	const struct smb_match_data *match;
	struct power_supply_battery_info *batt_info;
	u8 initial_charge_enable;

	struct delayed_work status_change_work;
	int cable_irq;
	bool wakeup_enabled;

	struct iio_channel *usb_in_i_chan;
	struct iio_channel *usb_in_v_chan;
	struct iio_channel *mid_v_chan;

	struct power_supply *chg_psy;
	struct power_supply *batt_psy;
	struct power_supply *bms_psy;
	struct power_supply *fuel_gauge;
	struct notifier_block battery_nb;
	struct fwnode_handle *data_controller;
	struct power_supply *pd_supply;
	struct smb5_dash_icl dash_icl;
	struct smb5_pd_icl pd_icl;
	struct smb5_therm_state therm;
	unsigned int max_fcc_ua;
	unsigned int max_fv_uv;
	unsigned int usb_conn_fcc_ua;
	struct delayed_work charge_guard_work;
	enum smb5_charge_guard_state charge_guard_state;
	struct thermal_zone_device *usb_conn_tz;
	struct delayed_work usb_therm_work;
	struct mutex usb_conn_lock; /* Serializes the connector policy. */
	struct gpio_desc *usb_vbus_cutoff;
	bool usb_vbus_disconnected;
	struct proc_dir_entry *skin_temp_dir;
	int fastchg_thd;
	int fastchg_lcdoff_thd;
	int norchg_thd;
	int norchg_lcdoff_thd;
	int cool_down;
	int last_fcc_raw;
	int last_fv_raw;
	int last_icl_raw;
	bool charging_enabled;
	bool mmi_charging_enable;
	bool op_disable_charge;
	bool user_input_suspend;
	bool otg_switch;
	bool usb_conn_sampled;
	bool usb_therm_hot;
	bool usb_therm_fault;
	bool usb_therm_input_fault;
	bool usb_source_pending;
	bool is_guacamole;
};

static void smb5_kick_usb_therm_work(struct smb_chip *chip)
{
	if (chip->is_guacamole)
		mod_delayed_work(system_power_efficient_wq,
				 &chip->usb_therm_work, 0);
}

static void smb5_dash_input_changed(struct smb_chip *chip, bool cable_edge);
static int smb5_get_battery_health(struct smb_chip *chip, int *val);
static void smb5_pd_input_changed(struct smb_chip *chip);
static int smb5_update_charge_limits_locked(struct smb_chip *chip);
static bool smb5_input_suspended_locked(struct smb_chip *chip);
static int smb5_sync_input_suspend_locked(struct smb_chip *chip);
static int smb5_sync_charge_enable_locked(struct smb_chip *chip);
static int smb5_write_charge_reg(struct smb_chip *chip, unsigned int addr,
				 u8 mask, u8 val);

static DEFINE_MUTEX(smb5_boot_lock);
static struct smb_chip *smb5_boot_chip;
static int smb5_boot_complete;
static int smb5_usb_connector_temp;
static int smb5_disable_connector_protect;
static int smb5_usb_interval_temp;
static int smb5_call_on;
static int smb5_video_call_on;

static int smb5_set_boot_complete(const char *value, const struct kernel_param *param)
{
	int complete, ret;

	if (!of_machine_is_compatible("oneplus,guacamole"))
		return -EOPNOTSUPP;

	ret = kstrtoint(value, 10, &complete);
	if (ret)
		return ret;
	if (complete != 0 && complete != 1)
		return -EINVAL;

	guard(mutex)(&smb5_boot_lock);
	*(int *)param->arg = complete;
	if (complete && smb5_boot_chip)
		power_supply_changed(smb5_boot_chip->chg_psy);
	return 0;
}

static int smb5_set_usb_therm_param(const char *value,
				    const struct kernel_param *param,
				    int min_val, int max_val)
{
	int val, ret;

	if (!of_machine_is_compatible("oneplus,guacamole"))
		return -EOPNOTSUPP;

	ret = kstrtoint(value, 10, &val);
	if (ret)
		return ret;
	if (val < min_val || val > max_val)
		return -EINVAL;

	guard(mutex)(&smb5_boot_lock);
	WRITE_ONCE(*(int *)param->arg, val);
	if (smb5_boot_chip)
		smb5_kick_usb_therm_work(smb5_boot_chip);
	return 0;
}

static int smb5_set_usb_conn_temp(const char *value,
				  const struct kernel_param *param)
{
	return smb5_set_usb_therm_param(value, param, 0, 125);
}

static int smb5_set_disable_protect(const char *value,
				    const struct kernel_param *param)
{
	return smb5_set_usb_therm_param(value, param, 0, 1);
}

static int smb5_set_usb_interval_temp(const char *value,
				      const struct kernel_param *param)
{
	return smb5_set_usb_therm_param(value, param, 0, 50);
}

static int smb5_set_call_param(const char *value,
			       const struct kernel_param *param)
{
	int val, ret;

	if (!of_machine_is_compatible("oneplus,guacamole"))
		return -EOPNOTSUPP;

	ret = kstrtoint(value, 10, &val);
	if (ret)
		return ret;
	if (val != 0 && val != 1)
		return -EINVAL;

	guard(mutex)(&smb5_boot_lock);
	WRITE_ONCE(*(int *)param->arg, val);
	if (smb5_boot_chip) {
		scoped_guard(mutex, &smb5_boot_chip->dash_icl.lock)
			smb5_update_charge_limits_locked(smb5_boot_chip);
	}
	return 0;
}

static const struct kernel_param_ops smb5_boot_ops = {
	.set = smb5_set_boot_complete,
	.get = param_get_int,
};

static const struct kernel_param_ops smb5_usb_conn_temp_ops = {
	.set = smb5_set_usb_conn_temp,
	.get = param_get_int,
};

static const struct kernel_param_ops smb5_disable_protect_ops = {
	.set = smb5_set_disable_protect,
	.get = param_get_int,
};

static const struct kernel_param_ops smb5_usb_interval_temp_ops = {
	.set = smb5_set_usb_interval_temp,
	.get = param_get_int,
};

static const struct kernel_param_ops smb5_call_ops = {
	.set = smb5_set_call_param,
	.get = param_get_int,
};

#ifdef MODULE
module_param_cb(sys_boot_complete, &smb5_boot_ops, &smb5_boot_complete, 0644);
module_param_cb(usb_connector_temp, &smb5_usb_conn_temp_ops,
		&smb5_usb_connector_temp, 0644);
module_param_cb(disable_connector_protect, &smb5_disable_protect_ops,
		&smb5_disable_connector_protect, 0644);
module_param_cb(usb_interval_temp, &smb5_usb_interval_temp_ops,
		&smb5_usb_interval_temp, 0644);
module_param_cb(call_on, &smb5_call_ops, &smb5_call_on, 0644);
module_param_cb(video_call_on, &smb5_call_ops, &smb5_video_call_on, 0644);
#else
/* Ice init writes the parameters under the original built-in module names. */
__module_param_call("smb5_lib.", sys_boot_complete, &smb5_boot_ops,
		    &smb5_boot_complete, 0644, -1, 0);
__module_param_call("qpnp_smb5.", usb_connector_temp, &smb5_usb_conn_temp_ops,
		    &smb5_usb_connector_temp, 0644, -1, 0);
__module_param_call("qpnp_smb5.", disable_connector_protect,
		    &smb5_disable_protect_ops,
		    &smb5_disable_connector_protect, 0644, -1, 0);
__module_param_call("qpnp_smb5.", usb_interval_temp,
		    &smb5_usb_interval_temp_ops,
		    &smb5_usb_interval_temp, 0644, -1, 0);
__module_param_call("qpnp_smb5.", call_on, &smb5_call_ops,
		    &smb5_call_on, 0644, -1, 0);
__module_param_call("qpnp_smb5.", video_call_on, &smb5_call_ops,
		    &smb5_video_call_on, 0644, -1, 0);
#endif

static enum power_supply_property smb_properties[] = {
	POWER_SUPPLY_PROP_MANUFACTURER,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_USB_TYPE,
};

static int smb_get_prop_usb_online(struct smb_chip *chip, int *val)
{
	unsigned int stat;
	int rc;

	rc = regmap_read(chip->regmap, chip->base + chip->match->power_path_status,
			 &stat);
	if (rc < 0) {
		dev_err(chip->dev, "Couldn't read power path status: %d\n", rc);
		return rc;
	}

	*val = (stat & P_PATH_USE_USBIN_BIT) &&
	       (stat & P_PATH_VALID_INPUT_POWER_SOURCE_STS_BIT);
	return 0;
}

/*
 * Qualcomm "automatic power source detection" aka APSD
 * tells us what type of charger we're connected to.
 */
static int smb_read_apsd_result(struct smb_chip *chip, unsigned int *result)
{
	unsigned int apsd_stat;
	int rc;

	rc = regmap_read(chip->regmap, chip->base + APSD_STATUS, &apsd_stat);
	if (rc < 0) {
		dev_err(chip->dev, "Failed to read apsd status, rc = %d", rc);
		return rc;
	}
	if (!(apsd_stat & APSD_DTC_STATUS_DONE_BIT)) {
		dev_dbg(chip->dev, "Apsd not ready");
		return -EAGAIN;
	}

	rc = regmap_read(chip->regmap, chip->base + APSD_RESULT_STATUS, result);
	if (rc < 0) {
		dev_err(chip->dev, "Failed to read apsd result, rc = %d", rc);
		return rc;
	}

	*result &= APSD_RESULT_STATUS_MASK;
	return 0;
}

static int smb_apsd_get_charger_type(struct smb_chip *chip, int *val)
{
	unsigned int stat;
	int usb_online = 0;
	int rc;

	rc = smb_get_prop_usb_online(chip, &usb_online);
	if (!usb_online) {
		*val = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		return rc;
	}

	rc = smb_read_apsd_result(chip, &stat);
	if (rc)
		return rc;

	if (stat & CDP_CHARGER_BIT)
		*val = POWER_SUPPLY_USB_TYPE_CDP;
	else if (stat & (DCP_CHARGER_BIT | OCP_CHARGER_BIT | FLOAT_CHARGER_BIT))
		*val = POWER_SUPPLY_USB_TYPE_DCP;
	else /* SDP_CHARGER_BIT (or others) */
		*val = POWER_SUPPLY_USB_TYPE_SDP;

	return 0;
}

static int smb_get_prop_status(struct smb_chip *chip, int *val)
{
	unsigned char stat[2];
	int usb_online = 0;
	int rc;

	rc = smb_get_prop_usb_online(chip, &usb_online);
	if (!usb_online) {
		*val = POWER_SUPPLY_STATUS_DISCHARGING;
		return rc;
	}

	rc = regmap_bulk_read(chip->regmap,
			      chip->base + BATTERY_CHARGER_STATUS_1, &stat, 2);
	if (rc < 0) {
		dev_err(chip->dev, "Failed to read charging status ret=%d\n",
			rc);
		return rc;
	}

	if (stat[1] & CHARGER_ERROR_STATUS_BAT_OV_BIT) {
		*val = POWER_SUPPLY_STATUS_NOT_CHARGING;
		return 0;
	}

	stat[0] = stat[0] & BATTERY_CHARGER_STATUS_MASK;

	switch (stat[0]) {
	case TRICKLE_CHARGE:
	case PRE_CHARGE:
	case FAST_CHARGE:
	case FULLON_CHARGE:
	case TAPER_CHARGE:
		*val = POWER_SUPPLY_STATUS_CHARGING;
		return rc;
	case DISABLE_CHARGE:
		*val = POWER_SUPPLY_STATUS_NOT_CHARGING;
		return rc;
	case TERMINATE_CHARGE:
	case INHIBIT_CHARGE:
		*val = POWER_SUPPLY_STATUS_FULL;
		return rc;
	default:
		*val = POWER_SUPPLY_STATUS_UNKNOWN;
		return rc;
	}
}

static inline int smb_get_current_limit(struct smb_chip *chip,
					 unsigned int *val)
{
	int rc;

	rc = regmap_read(chip->regmap, chip->base + chip->match->icl_status, val);
	if (rc >= 0)
		*val *= chip->match->icl_step_ua;
	return rc;
}

static int smb_set_current_limit(struct smb_chip *chip, unsigned int val)
{
	unsigned char val_raw;

	if (val > 4800000) {
		dev_err(chip->dev,
			"Can't set current limit higher than 4800000uA");
		return -EINVAL;
	}
	val_raw = val / CURRENT_SCALE_FACTOR;
	WRITE_ONCE(chip->last_icl_raw, -1);

	return regmap_write(chip->regmap, chip->base + USBIN_CURRENT_LIMIT_CFG,
			    val_raw);
}

static void smb_status_change_work(struct work_struct *work)
{
	unsigned int charger_type, current_ua;
	int usb_online = 0;
	int count, rc;
	struct smb_chip *chip;

	chip = container_of(work, struct smb_chip, status_change_work.work);

	smb_get_prop_usb_online(chip, &usb_online);
	if (!usb_online)
		return;

	for (count = 0; count < 3; count++) {
		dev_dbg(chip->dev, "get charger type retry %d\n", count);
		rc = smb_apsd_get_charger_type(chip, &charger_type);
		if (rc != -EAGAIN)
			break;
		msleep(100);
	}

	if (rc < 0 && rc != -EAGAIN) {
		dev_err(chip->dev, "get charger type failed: %d\n", rc);
		return;
	}

	if (rc < 0) {
		rc = regmap_update_bits(chip->regmap, chip->base + CMD_APSD,
					APSD_RERUN_BIT, APSD_RERUN_BIT);
		schedule_delayed_work(&chip->status_change_work,
				      msecs_to_jiffies(1000));
		dev_dbg(chip->dev, "get charger type failed, rerun apsd\n");
		return;
	}

	switch (charger_type) {
	case POWER_SUPPLY_USB_TYPE_CDP:
		current_ua = CDP_CURRENT_UA;
		break;
	case POWER_SUPPLY_USB_TYPE_DCP:
		current_ua = DCP_CURRENT_UA;
		break;
	case POWER_SUPPLY_USB_TYPE_SDP:
	default:
		current_ua = SDP_CURRENT_UA;
		break;
	}

	smb_set_current_limit(chip, current_ua);
	power_supply_changed(chip->chg_psy);
}

static int smb_get_iio_chan(struct smb_chip *chip, struct iio_channel *chan,
			     int *val)
{
	int rc;
	union power_supply_propval status;

	rc = power_supply_get_property(chip->chg_psy, POWER_SUPPLY_PROP_STATUS,
				       &status);
	if (rc < 0 || status.intval != POWER_SUPPLY_STATUS_CHARGING) {
		*val = 0;
		return 0;
	}

	if (IS_ERR(chan)) {
		dev_err(chip->dev, "Failed to chan, err = %li", PTR_ERR(chan));
		return PTR_ERR(chan);
	}

	return iio_read_channel_processed(chan, val);
}

static int smb_get_prop_health(struct smb_chip *chip, int *val)
{
	int rc;
	unsigned int stat;

	rc = regmap_read(chip->regmap, chip->base + BATTERY_CHARGER_STATUS_2,
			 &stat);
	if (rc < 0) {
		dev_err(chip->dev, "Couldn't read charger status rc=%d\n", rc);
		return rc;
	}

	if (stat & CHARGER_ERROR_STATUS_BAT_OV_BIT)
		*val = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
	else if (stat & BAT_TEMP_STATUS_TOO_COLD_BIT)
		*val = POWER_SUPPLY_HEALTH_COLD;
	else if (stat & BAT_TEMP_STATUS_TOO_HOT_BIT)
		*val = POWER_SUPPLY_HEALTH_OVERHEAT;
	else if (stat & BAT_TEMP_STATUS_COLD_SOFT_LIMIT_BIT)
		*val = POWER_SUPPLY_HEALTH_COOL;
	else if (stat & BAT_TEMP_STATUS_HOT_SOFT_LIMIT_BIT)
		*val = POWER_SUPPLY_HEALTH_WARM;
	else
		*val = POWER_SUPPLY_HEALTH_GOOD;

	return 0;
}

static int smb_get_property(struct power_supply *psy,
			     enum power_supply_property psp,
			     union power_supply_propval *val)
{
	struct smb_chip *chip = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = "Qualcomm";
		return 0;
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = chip->name;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		return smb_get_current_limit(chip, &val->intval);
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		return smb_get_iio_chan(chip, chip->usb_in_i_chan,
					 &val->intval);
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		return smb_get_iio_chan(chip, chip->usb_in_v_chan,
					 &val->intval);
	case POWER_SUPPLY_PROP_ONLINE:
		return smb_get_prop_usb_online(chip, &val->intval);
	case POWER_SUPPLY_PROP_STATUS:
		return smb_get_prop_status(chip, &val->intval);
	case POWER_SUPPLY_PROP_HEALTH:
		return smb_get_prop_health(chip, &val->intval);
	case POWER_SUPPLY_PROP_USB_TYPE:
		return smb_apsd_get_charger_type(chip, &val->intval);
	default:
		dev_err(chip->dev, "invalid property: %d\n", psp);
		return -EINVAL;
	}
}

static int smb_set_property(struct power_supply *psy,
			     enum power_supply_property psp,
			     const union power_supply_propval *val)
{
	struct smb_chip *chip = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		return regmap_update_bits(chip->regmap, chip->base + USBIN_CMD_IL,
					  USBIN_SUSPEND_BIT, !val->intval);
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		return smb_set_current_limit(chip, val->intval);
	default:
		dev_err(chip->dev, "No setter for property: %d\n", psp);
		return -EINVAL;
	}
}

static int smb_property_is_writable(struct power_supply *psy,
				     enum power_supply_property psp)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		return 1;
	default:
		return 0;
	}
}

static irqreturn_t smb_handle_batt_overvoltage(int irq, void *data)
{
	struct smb_chip *chip = data;
	unsigned int status;
	int rc;

	rc = regmap_read(chip->regmap,
			 chip->base + BATTERY_CHARGER_STATUS_2, &status);
	if (rc < 0) {
		dev_err(chip->dev, "Couldn't read charger status: %d\n", rc);
		return IRQ_HANDLED;
	}

	if (status & CHARGER_ERROR_STATUS_BAT_OV_BIT) {
		/* The hardware stops charging automatically */
		dev_err(chip->dev, "battery overvoltage detected\n");
	}

	power_supply_changed(chip->chg_psy);

	return IRQ_HANDLED;
}

static irqreturn_t smb_handle_usb_plugin(int irq, void *data)
{
	struct smb_chip *chip = data;

	power_supply_changed(chip->chg_psy);

	schedule_delayed_work(&chip->status_change_work,
			      msecs_to_jiffies(1500));

	return IRQ_HANDLED;
}

static irqreturn_t smb_handle_supply_change(int irq, void *data)
{
	struct smb_chip *chip = data;

	if (chip->match->monitor_input) {
		bool cable_edge = irq == chip->cable_irq;

		smb5_pd_input_changed(chip);
		smb5_dash_input_changed(chip, cable_edge);
		scoped_guard(mutex, &chip->dash_icl.lock) {
			if (cable_edge) {
				chip->last_fcc_raw = -1;
				chip->last_fv_raw = -1;
				chip->last_icl_raw = -1;
			}
			smb5_update_charge_limits_locked(chip);
		}
		smb5_kick_usb_therm_work(chip);
	}
	power_supply_changed(chip->chg_psy);

	return IRQ_HANDLED;
}

static irqreturn_t smb_handle_wdog_bark(int irq, void *data)
{
	struct smb_chip *chip = data;
	int rc;

	power_supply_changed(chip->chg_psy);

	rc = regmap_write(chip->regmap, chip->base + BARK_BITE_WDOG_PET,
			  BARK_BITE_WDOG_PET_BIT);
	if (rc < 0)
		dev_err(chip->dev, "Couldn't pet the dog rc=%d\n", rc);

	return IRQ_HANDLED;
}

static const struct power_supply_desc smb_psy_desc = {
	.name = "pmi8998_charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_SDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP) |
		     BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN),
	.properties = smb_properties,
	.num_properties = ARRAY_SIZE(smb_properties),
	.get_property = smb_get_property,
	.set_property = smb_set_property,
	.property_is_writeable = smb_property_is_writable,
};

/* Init sequence derived from vendor downstream driver */
static const struct smb_init_register smb_init_seq[] = {
	{ .addr = AICL_RERUN_TIME_CFG, .mask = AICL_RERUN_TIME_MASK, .val = 0 },
	/*
	 * By default configure us as an upstream facing port
	 * FIXME: This will be handled by the type-c driver
	 */
	{ .addr = TYPE_C_INTRPT_ENB_SOFTWARE_CTRL,
	  .mask = TYPEC_POWER_ROLE_CMD_MASK | VCONN_EN_SRC_BIT |
		  VCONN_EN_VALUE_BIT,
	  .val = VCONN_EN_SRC_BIT },
	/*
	 * Disable Type-C factory mode and stay in Attached.SRC state when VCONN
	 * over-current happens
	 */
	{ .addr = TYPE_C_CFG,
	  .mask = FACTORY_MODE_DETECTION_EN_BIT | VCONN_OC_CFG_BIT,
	  .val = 0 },
	/* Configure VBUS for software control */
	{ .addr = OTG_CFG, .mask = OTG_EN_SRC_CFG_BIT, .val = 0 },
	/*
	 * Use VBAT to determine the recharge threshold when battery is full
	 * rather than the state of charge.
	 */
	{ .addr = FG_UPDATE_CFG_2_SEL,
	  .mask = SOC_LT_CHG_RECHARGE_THRESH_SEL_BIT |
		  VBT_LT_CHG_RECHARGE_THRESH_SEL_BIT,
	  .val = VBT_LT_CHG_RECHARGE_THRESH_SEL_BIT },
	{ .addr = USBIN_OPTIONS_1_CFG, .mask = HVDCP_EN_BIT, .val = 0 },
	/*
	 * Match downstream defaults
	 * CHG_EN_SRC_BIT - charger enable is controlled by software
	 * CHG_EN_POLARITY_BIT - polarity of charge enable pin when in HW control
	 *                       pulled low on OnePlus 6 and SHIFT6mq
	 * PRETOFAST_TRANSITION_CFG_BIT -
	 * BAT_OV_ECC_BIT -
	 * I_TERM_BIT - Current termination ?? 0 = enabled
	 * AUTO_RECHG_BIT - Enable automatic recharge when battery is full
	 *                  0 = enabled
	 * EN_ANALOG_DROP_IN_VBATT_BIT
	 * CHARGER_INHIBIT_BIT - Inhibit charging based on battery voltage
	 *                       instead of ??
	 */
	{ .addr = CHGR_CFG2,
	  .mask = CHG_EN_SRC_BIT | CHG_EN_POLARITY_BIT |
		  PRETOFAST_TRANSITION_CFG_BIT | BAT_OV_ECC_BIT | I_TERM_BIT |
		  AUTO_RECHG_BIT | EN_ANALOG_DROP_IN_VBATT_BIT |
		  CHARGER_INHIBIT_BIT,
	  .val = CHARGER_INHIBIT_BIT },
	/*
	 * Set the enable command only once CHGR_CFG2 has selected software
	 * control, or a charger its watchdog has disabled stays disabled.
	 */
	{ .addr = CHARGING_ENABLE_CMD,
	  .mask = CHARGING_ENABLE_CMD_BIT,
	  .val = CHARGING_ENABLE_CMD_BIT },
	/* STAT pin software override, match downstream. Parallel charging? */
	{ .addr = STAT_CFG,
	  .mask = STAT_SW_OVERRIDE_CFG_BIT,
	  .val = STAT_SW_OVERRIDE_CFG_BIT },
	/* Set the default SDP charger type to a 500ma USB 2.0 port */
	{ .addr = USBIN_ICL_OPTIONS,
	  .mask = USB51_MODE_BIT | USBIN_MODE_CHG_BIT,
	  .val = USB51_MODE_BIT },
	/* Disable watchdog */
	{ .addr = SNARL_BARK_BITE_WD_CFG, .mask = 0xff, .val = 0 },
	{ .addr = WD_CFG,
	  .mask = WATCHDOG_TRIGGER_AFP_EN_BIT | WDOG_TIMER_EN_ON_PLUGIN_BIT |
		  BARK_WDOG_INT_EN_BIT,
	  .val = 0 },
	/* These bits aren't documented anywhere */
	{ .addr = USBIN_5V_AICL_THRESHOLD_CFG,
	  .mask = USBIN_5V_AICL_THRESHOLD_CFG_MASK,
	  .val = 0x3 },
	{ .addr = USBIN_CONT_AICL_THRESHOLD_CFG,
	  .mask = USBIN_CONT_AICL_THRESHOLD_CFG_MASK,
	  .val = 0x3 },
	/*
	 * Enable Automatic Input Current Limit, this will slowly ramp up the current
	 * When connected to a wall charger, and automatically stop when it detects
	 * the charger current limit (voltage drop?) or it reaches the programmed limit.
	 */
	{ .addr = USBIN_AICL_OPTIONS_CFG,
	  .mask = USBIN_AICL_START_AT_MAX_BIT | USBIN_AICL_ADC_EN_BIT |
		  USBIN_AICL_EN_BIT | SUSPEND_ON_COLLAPSE_USBIN_BIT |
		  USBIN_HV_COLLAPSE_RESPONSE_BIT |
		  USBIN_LV_COLLAPSE_RESPONSE_BIT,
	  .val = USBIN_HV_COLLAPSE_RESPONSE_BIT |
		 USBIN_LV_COLLAPSE_RESPONSE_BIT | USBIN_AICL_EN_BIT },
	/*
	 * Set pre charge current to default, the OnePlus 6 bootloader
	 * sets this very conservatively.
	 */
	{ .addr = PRE_CHARGE_CURRENT_CFG,
	  .mask = PRE_CHARGE_CURRENT_SETTING_MASK,
	  .val = 500000 / CURRENT_SCALE_FACTOR },
	/*
	 * This overrides all of the current limit options exposed to userspace
	 * and prevents the device from pulling more than ~1A. This is done
	 * to minimise potential fire hazard risks.
	 */
	{ .addr = FAST_CHARGE_CURRENT_CFG,
	  .mask = FAST_CHARGE_CURRENT_SETTING_MASK,
	  .val = 1000000 / CURRENT_SCALE_FACTOR },
};

static int smb_init_hw(struct smb_chip *chip)
{
	int rc, i;

	for (i = 0; i < ARRAY_SIZE(smb_init_seq); i++) {
		dev_dbg(chip->dev, "%d: Writing 0x%02x to 0x%02x\n", i,
			smb_init_seq[i].val, smb_init_seq[i].addr);
		rc = regmap_update_bits(chip->regmap,
					chip->base + smb_init_seq[i].addr,
					smb_init_seq[i].mask,
					smb_init_seq[i].val);
		if (rc < 0)
			return dev_err_probe(chip->dev, rc,
					     "%s: init command %d failed\n",
					     __func__, i);
	}

	return 0;
}

static void smb_restore_charge_enable(void *data)
{
	struct smb_chip *chip = data;
	int rc;

	rc = regmap_update_bits(chip->regmap,
				chip->base + CHARGING_ENABLE_CMD,
				CHARGING_ENABLE_CMD_BIT,
				chip->initial_charge_enable);
	if (rc < 0)
		dev_err(chip->dev, "Couldn't restore charging state: %d\n", rc);
}

static int smb_init_irq(struct smb_chip *chip, int *irq, const char *name,
			 irqreturn_t (*handler)(int irq, void *data))
{
	int irqnum;

	irqnum = platform_get_irq_byname(to_platform_device(chip->dev), name);
	if (irqnum < 0)
		return irqnum;

	if (irq)
		*irq = irqnum;

	return devm_request_threaded_irq(chip->dev, irqnum, NULL, handler,
					 IRQF_ONESHOT, name, chip);
}

static int smb5_get_usb_present(struct smb_chip *chip, int *present)
{
	unsigned int status;
	int ret;

	ret = regmap_read(chip->regmap, chip->base + INT_RT_STS, &status);
	if (ret)
		return ret;

	*present = !!(status & USBIN_PLUGIN_RT_STS_BIT);
	return 0;
}

static int smb5_get_usb_current(struct smb_chip *chip, int *ua)
{
	int online, sense_uv, ret;

	ret = smb_get_prop_usb_online(chip, &online);
	if (ret)
		return ret;
	if (!online) {
		*ua = 0;
		return 0;
	}

	ret = iio_read_channel_processed(chip->usb_in_i_chan, &sense_uv);
	if (ret < 0)
		return ret;
	if (check_mul_overflow(sense_uv, SMB5_USBIN_UV_TO_UA, ua))
		return -ERANGE;
	return 0;
}

static int smb5_get_usb_voltage(struct smb_chip *chip, int *uv)
{
	int present, ret;

	ret = smb5_get_usb_present(chip, &present);
	if (ret)
		return ret;
	if (!present || !chip->mid_v_chan)
		return iio_read_channel_processed(chip->usb_in_v_chan, uv);

	/* Use the MID channel while attached to avoid spurious USBIN readings. */
	ret = iio_read_channel_processed(chip->mid_v_chan, uv);
	if (ret < 0)
		return ret;
	if (*uv < SMB5_MID_VALID_MIN_UV)
		return -ENODATA;

	return 0;
}

static enum power_supply_property smb5_usb_properties[] = {
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_USB_TYPE,
};

static int smb5_read_icl_config(struct smb_chip *chip, unsigned int *raw)
{
	int ret;

	ret = regmap_read(chip->regmap, chip->base + USBIN_CURRENT_LIMIT_CFG, raw);
	if (ret)
		return ret;
	if (*raw > SMB5_ICL_MAX_UA / SMB5_ICL_STEP_UA)
		return -ERANGE;
	return 0;
}

static int smb5_get_input_current_limit(struct smb_chip *chip, int *ua)
{
	unsigned int raw;
	int ret;

	ret = smb5_read_icl_config(chip, &raw);
	if (ret)
		return ret;
	*ua = raw * SMB5_ICL_STEP_UA;
	return 0;
}

static bool smb5_usb_host_enumerating(struct smb_chip *chip)
{
	enum usb_device_state state;

	return chip->data_controller &&
	       !usb_gadget_get_state_by_fwnode(chip->data_controller, &state) &&
	       state >= USB_STATE_DEFAULT;
}

static int smb5_get_usb_type(struct smb_chip *chip, int *val)
{
	unsigned int stat;
	int present, ret;

	*val = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	ret = smb5_get_usb_present(chip, &present);
	if (ret || !present)
		return ret;

	if (READ_ONCE(chip->pd_icl.state) == SMB5_PD_ICL_ACTIVE) {
		*val = READ_ONCE(chip->pd_icl.pps_active) ?
		       POWER_SUPPLY_USB_TYPE_PD_PPS : POWER_SUPPLY_USB_TYPE_PD;
		return 0;
	}

	ret = smb_read_apsd_result(chip, &stat);
	if (ret)
		return ret == -EAGAIN ? 0 : ret;

	switch (stat) {
	case SDP_CHARGER_BIT:
		*val = POWER_SUPPLY_USB_TYPE_SDP;
		break;
	case CDP_CHARGER_BIT:
		*val = POWER_SUPPLY_USB_TYPE_CDP;
		break;
	case DCP_CHARGER_BIT:
	case OCP_CHARGER_BIT:
	case FLOAT_CHARGER_BIT:
	case DCP_CHARGER_BIT | QC_2P0_BIT:
	case DCP_CHARGER_BIT | QC_3P0_BIT:
		/* A host has already started enumeration on this physical port. */
		if (smb5_usb_host_enumerating(chip))
			break;
		*val = POWER_SUPPLY_USB_TYPE_DCP;
		break;
	}
	return 0;
}

static int smb5_get_legacy_usb_online(struct smb_chip *chip, bool pc_port,
				      int *online)
{
	int present, ret, type;

	guard(mutex)(&chip->dash_icl.lock);
	*online = 0;
	if (smb5_input_suspended_locked(chip))
		return 0;

	ret = smb5_get_usb_present(chip, &present);
	if (ret || !present)
		return ret;

	if (oneplus_dash_is_active()) {
		*online = !pc_port;
		return 0;
	}

	ret = smb_get_prop_usb_online(chip, online);
	if (ret || !*online)
		return ret;

	ret = smb5_get_usb_type(chip, &type);
	if (ret)
		return ret;

	switch (type) {
	case POWER_SUPPLY_USB_TYPE_SDP:
	case POWER_SUPPLY_USB_TYPE_CDP:
		*online = pc_port;
		break;
	case POWER_SUPPLY_USB_TYPE_UNKNOWN:
		*online = pc_port && smb5_usb_host_enumerating(chip);
		break;
	default:
		*online = !pc_port;
		break;
	}

	return 0;
}

static int smb5_get_usb_property(struct power_supply *psy,
				 enum power_supply_property prop,
				 union power_supply_propval *val)
{
	struct smb_chip *chip = power_supply_get_drvdata(psy);

	switch (prop) {
	case POWER_SUPPLY_PROP_PRESENT:
		return smb5_get_usb_present(chip, &val->intval);
	case POWER_SUPPLY_PROP_ONLINE:
		if (chip->is_guacamole)
			return smb5_get_legacy_usb_online(chip, false, &val->intval);
		return smb_get_prop_usb_online(chip, &val->intval);
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		return smb_get_current_limit(chip, &val->intval);
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		return smb5_get_input_current_limit(chip, &val->intval);
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		return smb5_get_usb_current(chip, &val->intval);
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		return smb5_get_usb_voltage(chip, &val->intval);
	case POWER_SUPPLY_PROP_USB_TYPE:
		return smb5_get_usb_type(chip, &val->intval);
	default:
		return -EINVAL;
	}
}

static const struct power_supply_desc smb5_usb_desc = {
	.name = "usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_SDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP) |
		     BIT(POWER_SUPPLY_USB_TYPE_PD) |
		     BIT(POWER_SUPPLY_USB_TYPE_PD_PPS) |
		     BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN),
	.properties = smb5_usb_properties,
	.num_properties = ARRAY_SIZE(smb5_usb_properties),
	.get_property = smb5_get_usb_property,
	.external_power_changed = power_supply_changed,
};

static bool smb5_is_usb_supply(struct power_supply *psy)
{
	return psy && psy->desc->get_property == smb5_get_usb_property;
}

static enum power_supply_property smb5_pc_port_properties[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CURRENT_MAX,
};

static int smb5_get_pc_port_property(struct power_supply *psy,
				     enum power_supply_property prop,
				     union power_supply_propval *val)
{
	struct smb_chip *chip = power_supply_get_drvdata(psy);

	switch (prop) {
	case POWER_SUPPLY_PROP_ONLINE:
		return smb5_get_legacy_usb_online(chip, true, &val->intval);
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		val->intval = SMB5_USB_DEFAULT_VOLTAGE_UV;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		return smb_get_current_limit(chip, &val->intval);
	default:
		return -EINVAL;
	}
}

static const struct power_supply_desc smb5_pc_port_desc = {
	.name = "pc_port",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = smb5_pc_port_properties,
	.num_properties = ARRAY_SIZE(smb5_pc_port_properties),
	.get_property = smb5_get_pc_port_property,
	.external_power_changed = power_supply_changed,
};

static char *smb5_guacamole_usb_consumers[] = { "pc_port" };

static int smb5_pd_write_icl(struct smb_chip *chip, unsigned int value)
{
	unsigned int actual;
	int ret;

	lockdep_assert_held(&chip->dash_icl.lock);
	if (chip->usb_therm_fault)
		value = min(value, SDP_CURRENT_UA / (unsigned int)SMB5_ICL_STEP_UA);
	if (READ_ONCE(chip->last_icl_raw) == (int)value) {
		ret = smb5_read_icl_config(chip, &actual);
		if (!ret && actual == value)
			return 0;
		WRITE_ONCE(chip->last_icl_raw, -1);
	}

	ret = regmap_update_bits(chip->regmap, chip->base + USBIN_CURRENT_LIMIT_CFG,
				 USBIN_CURRENT_LIMIT_MASK, value);
	if (ret) {
		chip->last_icl_raw = -1;
		return ret;
	}

	ret = smb5_read_icl_config(chip, &actual);
	if (ret || actual != value) {
		chip->last_icl_raw = -1;
		return ret ?: -EIO;
	}
	chip->last_icl_raw = value;
	return 0;
}

static u8 smb5_cont_aicl_raw(unsigned int mv)
{
	mv = clamp(mv, 4000U, 8000U);
	if (mv < 5600U)
		return (min(mv, 5500U) - 4000U) / 100U;
	return 16U + (mv - 5600U) / 200U;
}

static unsigned int smb5_target_aicl_mv(enum tcpm_sink_contract_mode mode,
					u32 mv)
{
	if (mode == TCPM_SINK_CONTRACT_PPS)
		return clamp(mv > 1000U ? mv - 1000U : 4300U, 4300U, 7600U);
	return mv > 5500U ? 7600U : 4300U;
}

static u8 smb5_target_fsw_raw(u32 mv)
{
	if (mv <= 5500U)
		return SMB5_FSW_600KHZ_RAW;
	if (mv <= 8400U)
		return SMB5_FSW_800KHZ_RAW;
	return SMB5_FSW_1050KHZ_RAW;
}

static unsigned int smb5_max_usbin_uv_locked(const struct smb_chip *chip)
{
	unsigned int max_mv;

	lockdep_assert_held(&chip->dash_icl.lock);
	if (chip->pd_icl.state != SMB5_PD_ICL_ACTIVE &&
	    chip->pd_icl.state != SMB5_PD_ICL_PREPARE)
		return SMB5_USBIN_MAX_UV;

	max_mv = max(chip->pd_icl.voltage_uv, chip->pd_icl.prepared_voltage_uv) / 1000U;
	if (!max_mv)
		return SMB5_USBIN_MAX_UV;

	return min((unsigned int)SMB5_PD_USBIN_MAX_UV,
		   max((unsigned int)SMB5_USBIN_MAX_UV, max_mv * 1200U));
}

static unsigned int smb5_apply_cool_down_fcc(const struct smb_chip *chip,
					     unsigned int fcc_ua)
{
	int level = READ_ONCE(chip->cool_down);

	if (level >= 5)
		return min(fcc_ua, 1500000U);
	if (level == 4)
		return min(fcc_ua, 2000000U);
	if (level == 3)
		return min(fcc_ua, 2600000U);
	if (level == 2)
		return min(fcc_ua, 3200000U);
	if (level == 1)
		return min(fcc_ua, 3800000U);
	return fcc_ua;
}

static unsigned int smb5_effective_fcc_ua_locked(const struct smb_chip *chip,
						 unsigned int adapter_fcc_ua)
{
	unsigned int fcc_ua = min(adapter_fcc_ua, chip->max_fcc_ua);

	lockdep_assert_held(&chip->dash_icl.lock);
	fcc_ua = min(fcc_ua, chip->therm.fcc_ua);
	fcc_ua = min(fcc_ua, chip->usb_conn_fcc_ua);
	if (chip->usb_therm_fault)
		fcc_ua = min(fcc_ua, (unsigned int)SDP_CURRENT_UA);
	if (chip->is_guacamole &&
	    (READ_ONCE(smb5_call_on) || READ_ONCE(smb5_video_call_on)))
		fcc_ua = min(fcc_ua, (unsigned int)SMB5_CALL_ON_FCC_UA);
	return smb5_apply_cool_down_fcc(chip, fcc_ua);
}

static unsigned int smb5_pd_adapter_fcc_ua_locked(const struct smb_chip *chip)
{
	lockdep_assert_held(&chip->dash_icl.lock);
	if (chip->pd_icl.pps_active)
		return chip->max_fcc_ua;
	if (chip->pd_icl.voltage_uv > SMB5_USB_DEFAULT_VOLTAGE_UV)
		return min(chip->max_fcc_ua, (unsigned int)SMB5_FCC_FIXED_HV_MAX_UA);
	return clamp_t(unsigned int, chip->pd_icl.current_ua,
		       SDP_CURRENT_UA, SMB5_RP3P0_ICL_UA);
}

static int smb5_write_fcc_locked(struct smb_chip *chip, unsigned int ua)
{
	unsigned int clamped = min(ua, chip->max_fcc_ua);
	unsigned int raw = clamped / SMB5_FCC_STEP_UA;
	int ret;

	lockdep_assert_held(&chip->dash_icl.lock);
	if (chip->last_fcc_raw == (int)raw)
		return 0;

	ret = regmap_update_bits(chip->regmap, chip->base + FAST_CHARGE_CURRENT_CFG,
				 FAST_CHARGE_CURRENT_SETTING_MASK, raw);
	if (!ret)
		chip->last_fcc_raw = raw;
	return ret;
}

static int smb5_write_fv_locked(struct smb_chip *chip, unsigned int uv)
{
	unsigned int clamped = clamp(uv, (unsigned int)SMB5_FLOAT_VOLTAGE_MIN_UV,
				     chip->max_fv_uv);
	unsigned int raw = (clamped - SMB5_FLOAT_VOLTAGE_MIN_UV) /
			   SMB5_FLOAT_VOLTAGE_STEP_UV;
	int ret;

	lockdep_assert_held(&chip->dash_icl.lock);
	if (chip->last_fv_raw == (int)raw)
		return 0;

	ret = regmap_update_bits(chip->regmap, chip->base + FLOAT_VOLTAGE_CFG,
				 FLOAT_VOLTAGE_SETTING_MASK, raw);
	if (!ret)
		chip->last_fv_raw = raw;
	return ret;
}

static enum smb5_therm_band smb5_select_therm_band(enum smb5_therm_band prev,
						   bool sampled, int temp)
{
	if (temp < 0)
		return SMB5_THERM_COLD_CUTOFF;
	if (sampled && prev == SMB5_THERM_COLD_CUTOFF && temp < 15)
		return SMB5_THERM_COLD_CUTOFF;
	if (temp < 50)
		return SMB5_THERM_DEEP_COLD;
	if (sampled && prev <= SMB5_THERM_DEEP_COLD && temp < 60)
		return SMB5_THERM_DEEP_COLD;
	if (temp < 100)
		return SMB5_THERM_COLD;
	if (sampled && prev <= SMB5_THERM_COLD && temp < 110)
		return SMB5_THERM_COLD;
	if (temp < 150)
		return SMB5_THERM_COOL_RAMP;
	if (sampled && prev <= SMB5_THERM_COOL_RAMP && temp < 160)
		return SMB5_THERM_COOL_RAMP;

	if (temp >= 510)
		return SMB5_THERM_HOT_CUTOFF;
	if (sampled && prev == SMB5_THERM_HOT_CUTOFF && temp > 495)
		return SMB5_THERM_HOT_CUTOFF;
	if (temp >= 480)
		return SMB5_THERM_HIGH_GUARD;
	if (sampled && prev >= SMB5_THERM_HIGH_GUARD && temp > 470)
		return SMB5_THERM_HIGH_GUARD;
	if (temp >= 435)
		return SMB5_THERM_WARM_PROPORTIONAL;
	if (sampled && prev >= SMB5_THERM_WARM_PROPORTIONAL && temp > 425)
		return SMB5_THERM_WARM_PROPORTIONAL;

	return SMB5_THERM_OPTIMAL;
}

static enum smb5_vbat_stage smb5_select_vbat_stage(enum smb5_vbat_stage prev,
						   int vbat_uv)
{
	if (vbat_uv > 4330000)
		return SMB5_VBAT_STAGE_TAPER;
	if (prev == SMB5_VBAT_STAGE_TAPER && vbat_uv > 4290000)
		return SMB5_VBAT_STAGE_TAPER;
	if (vbat_uv > 4220000)
		return SMB5_VBAT_STAGE_MID;
	if (prev >= SMB5_VBAT_STAGE_MID && vbat_uv > 4180000)
		return SMB5_VBAT_STAGE_MID;
	if (vbat_uv > 4000000)
		return SMB5_VBAT_STAGE_HIGH;
	if (prev >= SMB5_VBAT_STAGE_HIGH && vbat_uv > 3960000)
		return SMB5_VBAT_STAGE_HIGH;
	return SMB5_VBAT_STAGE_PEAK;
}

static unsigned int smb5_vbat_stage_fcc_ua(const struct smb_chip *chip,
					   enum smb5_vbat_stage stage)
{
	switch (stage) {
	case SMB5_VBAT_STAGE_PEAK:
		return chip->max_fcc_ua;
	case SMB5_VBAT_STAGE_HIGH:
		return min(chip->max_fcc_ua, 4000000U);
	case SMB5_VBAT_STAGE_MID:
		return min(chip->max_fcc_ua, 3200000U);
	case SMB5_VBAT_STAGE_TAPER:
	default:
		return min(chip->max_fcc_ua, 2400000U);
	}
}

#if IS_REACHABLE(CONFIG_BATTERY_BQ27XXX)
static void smb5_update_therm_state_locked(struct smb_chip *chip,
					   const struct bq27541_charge_sample *sample)
{
	struct smb5_therm_state *st = &chip->therm;
	enum smb5_therm_band band;
	enum smb5_vbat_stage stage;
	unsigned int therm_fcc_ua, step_fcc_ua, fv_uv;
	bool inhibit = false;
	int temp = sample->temperature_decic;
	int vbat = sample->voltage_uv;

	lockdep_assert_held(&chip->dash_icl.lock);
	band = smb5_select_therm_band(st->band, st->sampled, temp);
	stage = smb5_select_vbat_stage(st->vbat_stage, vbat);
	step_fcc_ua = smb5_vbat_stage_fcc_ua(chip, stage);

	switch (band) {
	case SMB5_THERM_COLD_CUTOFF:
		inhibit = true;
		therm_fcc_ua = 0;
		fv_uv = 4200000U;
		break;
	case SMB5_THERM_DEEP_COLD:
		therm_fcc_ua = temp < 20 ? 500000U : 1000000U;
		fv_uv = 4200000U;
		break;
	case SMB5_THERM_COLD:
		therm_fcc_ua = vbat >= 4200000 ? 1500000U : 2000000U;
		fv_uv = chip->max_fv_uv;
		break;
	case SMB5_THERM_COOL_RAMP: {
		int t = clamp(temp, 100, 150);
		unsigned int ma = 2400U + ((unsigned int)(t - 100) * 1400U) / 50U;

		if (vbat >= 4220000)
			ma = min(ma, 2600U);
		therm_fcc_ua = ma * 1000U;
		fv_uv = chip->max_fv_uv;
		break;
	}
	case SMB5_THERM_OPTIMAL:
		therm_fcc_ua = chip->max_fcc_ua;
		fv_uv = chip->max_fv_uv;
		break;
	case SMB5_THERM_WARM_PROPORTIONAL: {
		int t = clamp(temp, 435, 480);
		unsigned int ma = 4200U - ((unsigned int)(t - 435) * 2200U) / 45U;

		therm_fcc_ua = rounddown(ma * 1000U, (unsigned int)SMB5_FCC_STEP_UA);
		fv_uv = temp < 465 ? 4350000U : 4250000U;
		break;
	}
	case SMB5_THERM_HIGH_GUARD:
		therm_fcc_ua = 1400000U;
		fv_uv = 4150000U;
		break;
	case SMB5_THERM_HOT_CUTOFF:
	default:
		inhibit = true;
		therm_fcc_ua = 0;
		fv_uv = 4150000U;
		break;
	}

	st->band = band;
	st->vbat_stage = stage;
	st->fcc_ua = inhibit ? 0 : min(therm_fcc_ua, step_fcc_ua);
	st->fv_uv = min(fv_uv, chip->max_fv_uv);
	st->temp_decic = temp;
	st->vbat_uv = vbat;
	st->inhibit = inhibit;
	st->sampled = true;
}
#endif

static bool smb5_charge_allowed_locked(struct smb_chip *chip)
{
	return chip->charging_enabled && chip->mmi_charging_enable &&
	       !chip->op_disable_charge && !chip->usb_therm_hot &&
	       chip->charge_guard_state == SMB5_CHARGE_GUARD_IDLE;
}

static bool smb5_factory_input_suspended(struct smb_chip *chip)
{
	if (!IS_ENABLED(CONFIG_ONEPLUS_BOOT_MODE) || !chip->is_guacamole)
		return false;

	switch (get_boot_mode()) {
	case MSM_BOOT_MODE__FACTORY:
	case MSM_BOOT_MODE__RF:
	case MSM_BOOT_MODE__WLAN:
		return true;
	default:
		return false;
	}
}

static bool smb5_input_suspended_locked(struct smb_chip *chip)
{
	return chip->user_input_suspend || chip->usb_therm_hot ||
	       chip->usb_therm_input_fault || smb5_factory_input_suspended(chip);
}

static int smb5_pd_suspend_input(struct smb_chip *chip, bool suspend)
{
	const unsigned int addr = chip->base + USBIN_CMD_IL;
	unsigned int value;
	int ret, present;

	ret = regmap_update_bits(chip->regmap, addr, USBIN_SUSPEND_BIT,
				 suspend ? USBIN_SUSPEND_BIT : 0);
	if (ret)
		return ret;

	ret = regmap_read(chip->regmap, addr, &value);
	if (ret || !!(value & USBIN_SUSPEND_BIT) != suspend)
		return ret ?: -EIO;
	if (!suspend)
		return 0;

	ret = smb5_get_usb_present(chip, &present);
	if (ret || !present)
		return ret;

	return regmap_read_poll_timeout(chip->regmap, chip->base + SMB5_POWER_PATH_STATUS,
				       value, value & P_PATH_USBIN_SUSPEND_STS_BIT, 100, 10000);
}

static int smb5_sync_input_suspend_locked(struct smb_chip *chip)
{
	bool suspend = smb5_input_suspended_locked(chip) ||
		       chip->pd_icl.forced_suspend;

	lockdep_assert_held(&chip->dash_icl.lock);
	return smb5_pd_suspend_input(chip, suspend);
}

static int smb5_sync_charge_enable_locked(struct smb_chip *chip)
{
	bool enable;

	lockdep_assert_held(&chip->dash_icl.lock);
	if (chip->dash_icl.charge_steps && !chip->usb_therm_hot)
		return 0;

	enable = smb5_charge_allowed_locked(chip);
	return smb5_write_charge_reg(chip, CHARGING_ENABLE_CMD,
				     CHARGING_ENABLE_CMD_BIT,
				     enable ? CHARGING_ENABLE_CMD_BIT : 0);
}

static int smb5_update_charge_limits_locked(struct smb_chip *chip)
{
	const struct smb_init_register *reg;
	union power_supply_propval pd_curr;
	unsigned int snk_stat = 0;
	unsigned int icl_ua, fcc_ua;
	int present, usb_type, i, ret;

	lockdep_assert_held(&chip->dash_icl.lock);
	if (!chip->match->monitor_input)
		return 0;
	if (chip->dash_icl.owner || chip->dash_icl.charge_steps ||
	    chip->dash_icl.restore_pending)
		return 0;

	if (chip->pd_icl.state == SMB5_PD_ICL_ACTIVE) {
		fcc_ua = smb5_effective_fcc_ua_locked(chip,
						      smb5_pd_adapter_fcc_ua_locked(chip));
		ret = smb5_write_fv_locked(chip, chip->therm.fv_uv);
		if (ret)
			return ret;
		return smb5_write_fcc_locked(chip, fcc_ua);
	}
	if (chip->pd_icl.state == SMB5_PD_ICL_PREPARE ||
	    chip->pd_icl.state == SMB5_PD_ICL_RESTORE)
		return 0;

	ret = smb5_get_usb_present(chip, &present);
	if (ret || !present)
		return ret;

	ret = smb5_get_usb_type(chip, &usb_type);
	if (ret)
		return ret;

	regmap_read(chip->regmap, chip->base + SMB5_TYPEC_SNK_STATUS, &snk_stat);

	if ((snk_stat & SMB5_SNK_RP_3P0_BIT) ||
	    (chip->pd_supply &&
	     !power_supply_get_property_direct(chip->pd_supply,
					       POWER_SUPPLY_PROP_CURRENT_MAX,
					       &pd_curr) &&
	     pd_curr.intval >= SMB5_RP3P0_ICL_UA)) {
		icl_ua = SMB5_RP3P0_ICL_UA;
		fcc_ua = SMB5_RP3P0_ICL_UA;
	} else if (usb_type == POWER_SUPPLY_USB_TYPE_DCP) {
		icl_ua = SMB5_DCP_ICL_UA;
		fcc_ua = SMB5_DCP_ICL_UA;
	} else if (usb_type == POWER_SUPPLY_USB_TYPE_CDP) {
		icl_ua = SMB5_CDP_ICL_UA;
		fcc_ua = SMB5_CDP_ICL_UA;
	} else if (snk_stat & SMB5_SNK_RP_1P5_BIT) {
		icl_ua = SMB5_RP1P5_ICL_UA;
		fcc_ua = SMB5_RP1P5_ICL_UA;
	} else {
		icl_ua = SDP_CURRENT_UA;
		fcc_ua = SDP_CURRENT_UA;
	}

	if (icl_ua > SDP_CURRENT_UA) {
		for (i = 0; i < ARRAY_SIZE(smb5_pd_icl_mode); i++) {
			reg = &smb5_pd_icl_mode[i];
			ret = regmap_update_bits(chip->regmap,
						 chip->base + reg->addr,
						 reg->mask, reg->val);
			if (ret)
				return ret;
		}
	}

	ret = smb5_pd_write_icl(chip, icl_ua / SMB5_ICL_STEP_UA);
	if (ret)
		return ret;

	ret = smb5_write_fv_locked(chip, chip->therm.fv_uv);
	if (ret)
		return ret;

	fcc_ua = smb5_effective_fcc_ua_locked(chip, fcc_ua);
	return smb5_write_fcc_locked(chip, fcc_ua);
}

static int smb5_pd_restore_icl(struct smb_chip *chip)
{
	struct smb5_pd_icl *pd = &chip->pd_icl;
	const struct smb_init_register *reg;
	union power_supply_propval active;
	unsigned int fallback = SDP_CURRENT_UA;
	bool inactive;
	int ret, err, present, type, i;

	if (pd->state == SMB5_PD_ICL_IDLE)
		return 0;

	WRITE_ONCE(pd->state, SMB5_PD_ICL_RESTORE);
	WRITE_ONCE(pd->pps_active, false);
	pd->voltage_uv = 0;
	pd->prepared_voltage_uv = 0;
	pd->current_ua = 0;
	pd->pps_disabled = false;
	inactive = !power_supply_get_property_direct(chip->pd_supply,
						      POWER_SUPPLY_PROP_PD_ACTIVE, &active) &&
		   active.intval == POWER_SUPPLY_PD_INACTIVE;
	if (inactive && !smb5_get_usb_present(chip, &present) && present &&
	    !smb5_get_usb_type(chip, &type)) {
		unsigned int snk_stat = 0;

		regmap_read(chip->regmap, chip->base + SMB5_TYPEC_SNK_STATUS,
			    &snk_stat);
		if (snk_stat & SMB5_SNK_RP_3P0_BIT)
			fallback = SMB5_RP3P0_ICL_UA;
		else if (type == POWER_SUPPLY_USB_TYPE_DCP)
			fallback = SMB5_DCP_ICL_UA;
		else if (type == POWER_SUPPLY_USB_TYPE_CDP)
			fallback = SMB5_CDP_ICL_UA;
		else if (snk_stat & SMB5_SNK_RP_1P5_BIT)
			fallback = SMB5_RP1P5_ICL_UA;
	}

	ret = smb5_pd_write_icl(chip, min(pd->previous, fallback / SMB5_ICL_STEP_UA));
	if (ret)
		goto suspend;

	err = regmap_update_bits(chip->regmap,
				 chip->base + USBIN_CONT_AICL_THRESHOLD_CFG,
				 USBIN_CONT_AICL_THRESHOLD_CFG_MASK,
				 pd->saved_aicl);
	ret = ret ?: err;
	err = regmap_update_bits(chip->regmap,
				 chip->base + SMB5_DCDC_FSW_SEL,
				 SMB5_DCDC_FSW_SEL_MASK,
				 pd->saved_fsw);
	ret = ret ?: err;
	err = regmap_update_bits(chip->regmap,
				 chip->base + SMB5_USBIN_ADAPTER_ALLOW_OVERRIDE,
				 SMB5_ADAPTER_ALLOW_MASK,
				 pd->saved_allow);
	ret = ret ?: err;

	for (i = ARRAY_SIZE(smb5_pd_icl_mode) - 1; i >= 0; i--) {
		reg = &smb5_pd_icl_mode[i];
		err = regmap_update_bits(chip->regmap, chip->base + reg->addr,
					 reg->mask, pd->mode_regs[i]);
		ret = ret ?: err;
	}
	if (ret)
		goto suspend;
	if (pd->forced_suspend) {
		ret = smb5_pd_suspend_input(chip, pd->input_suspended ||
					    smb5_input_suspended_locked(chip));
		if (ret)
			goto suspend;
		pd->forced_suspend = false;
	}

	pd->retries = 0;
	if (inactive) {
		pd->voltage_uv = 0;
		pd->prepared_voltage_uv = 0;
		pd->current_ua = 0;
		WRITE_ONCE(pd->state, SMB5_PD_ICL_IDLE);
	}

	return 0;

suspend:
	pd->forced_suspend = true;
	err = smb5_pd_suspend_input(chip, true);
	if (err)
		dev_err_ratelimited(chip->dev, "Failed to suspend USB input: %d\n", err);
	if (pd->retries < SMB5_PD_RESTORE_RETRIES) {
		pd->retries++;
		mod_delayed_work(system_percpu_wq, &pd->restore_work,
				 msecs_to_jiffies(SMB5_PD_RESTORE_DELAY_MS));
	}
	return ret;
}

static void smb5_pd_restore_work(struct work_struct *work)
{
	struct smb5_pd_icl *pd = container_of(to_delayed_work(work),
					     struct smb5_pd_icl, restore_work);
	struct smb_chip *chip = container_of(pd, struct smb_chip, pd_icl);

	guard(mutex)(&chip->dash_icl.lock);
	if (pd->state == SMB5_PD_ICL_RESTORE)
		smb5_pd_restore_icl(chip);
}

static void smb5_pd_input_changed(struct smb_chip *chip)
{
	int present;

	guard(mutex)(&chip->dash_icl.lock);
	if (smb5_get_usb_present(chip, &present))
		return;
	if (!present)
		chip->therm.vbat_stage = SMB5_VBAT_STAGE_PEAK;

	if (chip->pd_icl.state == SMB5_PD_ICL_RESTORE ||
	    ((chip->pd_icl.state == SMB5_PD_ICL_ACTIVE ||
	      chip->pd_icl.state == SMB5_PD_ICL_PREPARE) && !present))
		smb5_pd_restore_icl(chip);
}

static int smb5_pd_snapshot_regs_locked(struct smb_chip *chip)
{
	struct smb5_pd_icl *pd = &chip->pd_icl;
	const struct smb_init_register *reg;
	unsigned int i, value;
	int ret;

	lockdep_assert_held(&chip->dash_icl.lock);
	for (i = 0; i < ARRAY_SIZE(smb5_pd_icl_mode); i++) {
		reg = &smb5_pd_icl_mode[i];
		ret = regmap_read(chip->regmap, chip->base + reg->addr, &value);
		if (ret)
			return ret;
		pd->mode_regs[i] = value & reg->mask;
	}
	ret = smb5_read_icl_config(chip, &pd->previous);
	if (ret)
		return ret;
	ret = regmap_read(chip->regmap, chip->base + USBIN_CMD_IL, &value);
	if (ret)
		return ret;
	pd->input_suspended = !!(value & USBIN_SUSPEND_BIT);

	ret = regmap_read(chip->regmap,
			  chip->base + SMB5_USBIN_ADAPTER_ALLOW_OVERRIDE, &value);
	if (ret)
		return ret;
	pd->saved_allow = value & SMB5_ADAPTER_ALLOW_MASK;

	ret = regmap_read(chip->regmap, chip->base + SMB5_DCDC_FSW_SEL, &value);
	if (ret)
		return ret;
	pd->saved_fsw = value & SMB5_DCDC_FSW_SEL_MASK;

	ret = regmap_read(chip->regmap,
			  chip->base + USBIN_CONT_AICL_THRESHOLD_CFG, &value);
	if (ret)
		return ret;
	pd->saved_aicl = value & USBIN_CONT_AICL_THRESHOLD_CFG_MASK;

	/* TCPM owns subsequent input changes after Dash releases the mux. */
	chip->dash_icl.restore_pending = false;
	WRITE_ONCE(pd->state, SMB5_PD_ICL_RESTORE);
	WRITE_ONCE(pd->pps_active, false);
	pd->voltage_uv = 0;
	pd->prepared_voltage_uv = 0;
	pd->current_ua = 0;
	pd->pps_disabled = false;
	return 0;
}

static int smb5_pd_apply_hc_mode_locked(struct smb_chip *chip)
{
	const struct smb_init_register *reg;
	unsigned int i;
	int ret;

	lockdep_assert_held(&chip->dash_icl.lock);
	for (i = 0; i < ARRAY_SIZE(smb5_pd_icl_mode); i++) {
		reg = &smb5_pd_icl_mode[i];
		ret = regmap_update_bits(chip->regmap, chip->base + reg->addr,
					 reg->mask, reg->val);
		if (ret)
			return ret;
	}
	return 0;
}

static int smb5_prepare_pd_contract(void *data,
				    const struct tcpm_sink_contract *contract)
{
	struct smb_chip *chip = data;
	struct smb5_pd_icl *pd = &chip->pd_icl;
	unsigned int cur_mv, fsw_mv, aicl_mv, raw_stdby;
	int ret, present;

	guard(mutex)(&chip->dash_icl.lock);
	if (contract->mv < SMB5_USB_DEFAULT_VOLTAGE_UV / 1000U ||
	    contract->mv > SMB5_PD_MAX_VOLTAGE_UV / 1000U ||
	    contract->ma < SMB5_ICL_STEP_UA / 1000U ||
	    contract->ma > SMB5_PD_FIXED_MAX_MA ||
	    contract->standby_ma < SMB5_ICL_STEP_UA / 1000U ||
	    contract->standby_ma > SMB5_PD_FIXED_MAX_MA)
		return -ERANGE;
	if (chip->dash_icl.owner || chip->dash_icl.charge_steps)
		return -EBUSY;

	ret = smb5_get_usb_present(chip, &present);
	if (ret || !present)
		return ret ?: -ENOLINK;

	if (pd->state == SMB5_PD_ICL_RESTORE) {
		ret = smb5_pd_restore_icl(chip);
		if (ret)
			return ret;
	}
	if (pd->state == SMB5_PD_ICL_IDLE) {
		ret = smb5_pd_snapshot_regs_locked(chip);
		if (ret)
			return ret;
	}

	cur_mv = pd->voltage_uv ? pd->voltage_uv / 1000U :
				  SMB5_USB_DEFAULT_VOLTAGE_UV / 1000U;
	fsw_mv = max(cur_mv, contract->mv);
	aicl_mv = min(smb5_target_aicl_mv(pd->mode, cur_mv),
		      smb5_target_aicl_mv(contract->mode, contract->mv));
	pd->prepared_voltage_uv = contract->mv * 1000U;

	ret = regmap_update_bits(chip->regmap,
				 chip->base + SMB5_USBIN_ADAPTER_ALLOW_OVERRIDE,
				 SMB5_ADAPTER_ALLOW_MASK,
				 SMB5_ADAPTER_ALLOW_CONTINUOUS);
	if (ret)
		goto restore;

	ret = regmap_update_bits(chip->regmap, chip->base + SMB5_DCDC_FSW_SEL,
				 SMB5_DCDC_FSW_SEL_MASK,
				 smb5_target_fsw_raw(fsw_mv));
	if (ret)
		goto restore;

	ret = regmap_update_bits(chip->regmap,
				 chip->base + USBIN_CONT_AICL_THRESHOLD_CFG,
				 USBIN_CONT_AICL_THRESHOLD_CFG_MASK,
				 smb5_cont_aicl_raw(aicl_mv));
	if (ret)
		goto restore;

	raw_stdby = max(1U, contract->standby_ma / (SMB5_ICL_STEP_UA / 1000U));
	ret = smb5_pd_write_icl(chip, raw_stdby);
	if (ret)
		goto restore;

	ret = smb5_pd_apply_hc_mode_locked(chip);
	if (ret)
		goto restore;

	WRITE_ONCE(pd->state, SMB5_PD_ICL_PREPARE);
	return 0;

restore:
	smb5_pd_restore_icl(chip);
	return ret;
}

static int smb5_apply_pd_contract(void *data,
				  const struct tcpm_sink_contract *contract)
{
	struct smb_chip *chip = data;
	struct smb5_pd_icl *pd = &chip->pd_icl;
	union power_supply_propval pd_active;
	unsigned int raw, aicl_mv, max_uv;
	u8 allow_val;
	int ret, present, uv;
	bool was_pps;

	guard(mutex)(&chip->dash_icl.lock);
	if (contract->mv < SMB5_USB_DEFAULT_VOLTAGE_UV / 1000U ||
	    contract->mv > SMB5_PD_MAX_VOLTAGE_UV / 1000U ||
	    contract->ma < SMB5_ICL_STEP_UA / 1000U ||
	    contract->ma > SMB5_PD_FIXED_MAX_MA)
		return -ERANGE;
	if (chip->dash_icl.owner || chip->dash_icl.charge_steps)
		return -EBUSY;

	ret = smb5_get_usb_present(chip, &present);
	if (ret || !present)
		return ret ?: -ENOLINK;

	if (pd->state == SMB5_PD_ICL_RESTORE) {
		ret = smb5_pd_restore_icl(chip);
		if (ret)
			return ret;
	}
	if (pd->state == SMB5_PD_ICL_IDLE) {
		ret = smb5_pd_snapshot_regs_locked(chip);
		if (ret)
			return ret;
	}

	pd->prepared_voltage_uv = contract->mv * 1000U;
	max_uv = min((unsigned int)SMB5_PD_USBIN_MAX_UV,
		     max((unsigned int)SMB5_USBIN_MAX_UV, contract->mv * 1200U));
	ret = smb5_get_usb_voltage(chip, &uv);
	if (ret || uv <= SMB5_USBIN_MIN_UV || uv > (int)max_uv)
		return ret ?: -ERANGE;

	ret = regmap_update_bits(chip->regmap, chip->base + SMB5_DCDC_FSW_SEL,
				 SMB5_DCDC_FSW_SEL_MASK,
				 smb5_target_fsw_raw(contract->mv));
	if (ret)
		goto restore;

	aicl_mv = smb5_target_aicl_mv(contract->mode, contract->mv);
	ret = regmap_update_bits(chip->regmap,
				 chip->base + USBIN_CONT_AICL_THRESHOLD_CFG,
				 USBIN_CONT_AICL_THRESHOLD_CFG_MASK,
				 smb5_cont_aicl_raw(aicl_mv));
	if (ret)
		goto restore;

	if (contract->mode == TCPM_SINK_CONTRACT_PPS)
		allow_val = SMB5_ADAPTER_ALLOW_CONTINUOUS;
	else if (contract->mv > 5500U)
		allow_val = SMB5_ADAPTER_ALLOW_9V;
	else
		allow_val = SMB5_ADAPTER_ALLOW_5V;

	ret = regmap_update_bits(chip->regmap,
				 chip->base + SMB5_USBIN_ADAPTER_ALLOW_OVERRIDE,
				 SMB5_ADAPTER_ALLOW_MASK, allow_val);
	if (ret)
		goto restore;

	ret = smb5_pd_apply_hc_mode_locked(chip);
	if (ret)
		goto restore;

	ret = smb5_sync_input_suspend_locked(chip);
	if (ret)
		goto restore;

	raw = contract->ma / (SMB5_ICL_STEP_UA / 1000U);
	ret = smb5_pd_write_icl(chip, raw);
	if (ret)
		goto restore;

	was_pps = pd->pps_active;
	pd->mode = contract->mode;
	pd->voltage_uv = contract->mv * 1000U;
	pd->prepared_voltage_uv = pd->voltage_uv;
	pd->current_ua = contract->ma * 1000U;
	WRITE_ONCE(pd->pps_active, contract->mode == TCPM_SINK_CONTRACT_PPS);
	WRITE_ONCE(pd->state, SMB5_PD_ICL_ACTIVE);

	ret = smb5_update_charge_limits_locked(chip);
	if (ret)
		goto restore;

	if (!pd->pps_disabled && chip->pd_supply &&
	    !power_supply_get_property_direct(chip->pd_supply,
					      POWER_SUPPLY_PROP_PD_ACTIVE,
					      &pd_active) &&
	    pd_active.intval == POWER_SUPPLY_PD_PPS_ACTIVE) {
		if (!pd->pps_active && !was_pps)
			mod_delayed_work(system_power_efficient_wq, &pd->pps_work,
					 msecs_to_jiffies(SMB5_PPS_START_DELAY_MS));
		else if (pd->pps_active && !was_pps)
			mod_delayed_work(system_power_efficient_wq, &pd->pps_work,
					 msecs_to_jiffies(SMB5_PPS_ACTIVATE_NEXT_MS));
	}

	power_supply_changed(chip->chg_psy);
	if (chip->batt_psy)
		power_supply_changed(chip->batt_psy);
	return 0;

restore:
	smb5_pd_restore_icl(chip);
	return ret;
}

static void smb5_release_pd_contract(void *data)
{
	struct smb_chip *chip = data;
	int ret;

	guard(mutex)(&chip->dash_icl.lock);
	WRITE_ONCE(chip->pd_icl.pps_active, false);
	chip->pd_icl.prepared_voltage_uv = 0;
	ret = smb5_pd_restore_icl(chip);
	if (!ret)
		smb5_update_charge_limits_locked(chip);
	power_supply_changed(chip->chg_psy);
	if (chip->batt_psy)
		power_supply_changed(chip->batt_psy);
}

static const struct tcpm_sink_contract_ops smb5_pd_contract_ops = {
	.prepare = smb5_prepare_pd_contract,
	.apply = smb5_apply_pd_contract,
	.release = smb5_release_pd_contract,
};

static void smb5_pps_work(struct work_struct *work)
{
	struct smb5_pd_icl *pd = container_of(to_delayed_work(work),
					     struct smb5_pd_icl, pps_work);
	struct smb_chip *chip = container_of(pd, struct smb_chip, pd_icl);
	union power_supply_propval prop;
	unsigned int cur_mv, target_fcc_ma, eff_fcc_ma, vbat_mv;
	unsigned int min_mv, max_mv, max_ma, now_mv, now_ma, want_ma;
	unsigned int headroom_mv, usable_in_ma, p_in_mw, power_mv;
	unsigned int lo_mv, hi_mv, min_op_mv, target_mv, step_mv;
	bool pps_active, charge_ok, deactivate_pps = false;
	int ret;

	if (!chip->pd_supply || oneplus_dash_is_starting() ||
	    oneplus_dash_is_active())
		return;

	scoped_guard(mutex, &chip->dash_icl.lock) {
		if (pd->state != SMB5_PD_ICL_ACTIVE || chip->dash_icl.owner ||
		    chip->dash_icl.charge_steps ||
		    chip->dash_icl.restore_pending)
			return;
		pps_active = pd->pps_active;
		charge_ok = smb5_charge_allowed_locked(chip) &&
			    !smb5_input_suspended_locked(chip) &&
			    !chip->therm.inhibit;
		if (!charge_ok) {
			deactivate_pps = pps_active;
		} else if (!pps_active && pd->pps_disabled) {
			return;
		}
		cur_mv = pd->voltage_uv / 1000U;
		target_fcc_ma =
			smb5_effective_fcc_ua_locked(chip, chip->max_fcc_ua) / 1000U;
		vbat_mv = chip->therm.sampled && chip->therm.vbat_uv > 0 ?
			  (unsigned int)chip->therm.vbat_uv / 1000U : 0;
	}

	if (deactivate_pps) {
		prop.intval = SMB5_TCPM_PSY_FIXED_ONLINE;
		ret = power_supply_set_property(chip->pd_supply,
						POWER_SUPPLY_PROP_ONLINE, &prop);
		if (ret == -EAGAIN || ret == -EBUSY)
			mod_delayed_work(system_power_efficient_wq, &pd->pps_work,
					 msecs_to_jiffies(SMB5_PPS_RETRY_MS));
		return;
	}

	if (!charge_ok)
		return;

	ret = power_supply_get_property(chip->pd_supply,
					POWER_SUPPLY_PROP_PD_ACTIVE, &prop);
	if (ret || prop.intval != POWER_SUPPLY_PD_PPS_ACTIVE)
		return;

	if (!pps_active) {
		prop.intval = SMB5_TCPM_PSY_PPS_ONLINE;
		ret = power_supply_set_property(chip->pd_supply,
						POWER_SUPPLY_PROP_ONLINE, &prop);
		if (ret == -EAGAIN || ret == -EBUSY) {
			mod_delayed_work(system_power_efficient_wq, &pd->pps_work,
					 msecs_to_jiffies(SMB5_PPS_RETRY_MS));
			return;
		}
		if (ret < 0) {
			scoped_guard(mutex, &chip->dash_icl.lock)
				pd->pps_disabled = true;
			return;
		}
		mod_delayed_work(system_power_efficient_wq, &pd->pps_work,
				 msecs_to_jiffies(SMB5_PPS_ACTIVATE_NEXT_MS));
		return;
	}

	if (power_supply_get_property(chip->pd_supply,
				      POWER_SUPPLY_PROP_VOLTAGE_MIN, &prop))
		goto keepalive;
	min_mv = max(prop.intval, 0) / 1000U;
	if (power_supply_get_property(chip->pd_supply,
				      POWER_SUPPLY_PROP_VOLTAGE_MAX, &prop))
		goto keepalive;
	max_mv = max(prop.intval, 0) / 1000U;
	if (power_supply_get_property(chip->pd_supply,
				      POWER_SUPPLY_PROP_CURRENT_MAX, &prop))
		goto keepalive;
	max_ma = max(prop.intval, 0) / 1000U;
	if (power_supply_get_property(chip->pd_supply,
				      POWER_SUPPLY_PROP_VOLTAGE_NOW, &prop))
		goto keepalive;
	now_mv = max(prop.intval, 0) / 1000U;
	if (power_supply_get_property(chip->pd_supply,
				      POWER_SUPPLY_PROP_CURRENT_NOW, &prop))
		goto keepalive;
	now_ma = max(prop.intval, 0) / 1000U;

	if (!min_mv || max_mv < min_mv || max_ma < RDO_PROG_CURR_MA_STEP)
		return;

	want_ma = rounddown(min(max_ma, (unsigned int)SMB5_PD_FIXED_MAX_MA),
			    RDO_PROG_CURR_MA_STEP);
	if (!want_ma)
		return;

	if (now_ma != want_ma) {
		prop.intval = want_ma * 1000U;
		ret = power_supply_set_property(chip->pd_supply,
						POWER_SUPPLY_PROP_CURRENT_NOW,
						&prop);
		if (ret == -EAGAIN || ret == -EBUSY) {
			mod_delayed_work(system_power_efficient_wq, &pd->pps_work,
					 msecs_to_jiffies(SMB5_PPS_RETRY_MS));
			return;
		}
		if (ret < 0 && now_ma)
			want_ma = now_ma;
	}

	if (!vbat_mv && chip->fuel_gauge &&
	    !power_supply_get_property(chip->fuel_gauge,
				       POWER_SUPPLY_PROP_VOLTAGE_NOW, &prop) &&
	    prop.intval > 0)
		vbat_mv = (unsigned int)prop.intval / 1000U;
	vbat_mv = clamp(vbat_mv ?: 3900U, 3000U, 4500U);

	eff_fcc_ma = clamp(target_fcc_ma, 500U, chip->max_fcc_ua / 1000U);
#if IS_REACHABLE(CONFIG_BATTERY_BQ27XXX)
	if (vbat_mv >= 4350U && chip->fuel_gauge &&
	    !bq27541_read_live_current(chip->fuel_gauge, &prop) &&
	    prop.intval > 300000) {
		unsigned int live_ma = (unsigned int)prop.intval / 1000U;

		if (live_ma + 400U < eff_fcc_ma)
			eff_fcc_ma = max(live_ma + 300U, 1200U);
	}
#endif

	headroom_mv = vbat_mv + 1400U + (eff_fcc_ma * 200U) / 1000U;
	usable_in_ma = max((want_ma * 90U) / 100U, 1000U);
	p_in_mw = div_u64((u64)vbat_mv * eff_fcc_ma * 112ULL, 100000ULL);
	power_mv = div_u64((u64)p_in_mw * 1000ULL, usable_in_ma);

	lo_mv = max(min_mv, min((unsigned int)SMB5_PPS_MIN_TARGET_MV, max_mv));
	hi_mv = min(max_mv, max((unsigned int)SMB5_PPS_MAX_TARGET_MV, min_mv));
	min_op_mv = DIV_ROUND_UP(SMB5_PPS_OP_SNK_MW * 1000U, max(want_ma, 500U));
	lo_mv = min(max(lo_mv, min_op_mv), hi_mv);

	target_mv = clamp(max(headroom_mv, power_mv), lo_mv, hi_mv);
	target_mv = rounddown(target_mv, RDO_PROG_VOLT_MV_STEP);
	if (target_mv < lo_mv) {
		unsigned int up_mv = roundup(lo_mv, RDO_PROG_VOLT_MV_STEP);
		unsigned int cap_mv = rounddown(hi_mv, RDO_PROG_VOLT_MV_STEP);

		target_mv = min(up_mv, cap_mv);
	}

	if (!now_mv)
		now_mv = cur_mv;
	if (now_mv && target_mv > now_mv + 400U)
		step_mv = now_mv + 400U;
	else if (now_mv && target_mv + 1000U < now_mv)
		step_mv = now_mv - 1000U;
	else
		step_mv = target_mv;

	step_mv = rounddown(step_mv, RDO_PROG_VOLT_MV_STEP);
	if (step_mv < lo_mv)
		step_mv = target_mv;

	prop.intval = step_mv * 1000U;
	ret = power_supply_set_property(chip->pd_supply,
					POWER_SUPPLY_PROP_VOLTAGE_NOW, &prop);
	if (ret == -EAGAIN || ret == -EBUSY) {
		mod_delayed_work(system_power_efficient_wq, &pd->pps_work,
				 msecs_to_jiffies(SMB5_PPS_RETRY_MS));
		return;
	}
	if (ret == -EOPNOTSUPP || ret == -ENOTCONN)
		return;

	if (!ret && step_mv != target_mv) {
		mod_delayed_work(system_power_efficient_wq, &pd->pps_work,
				 msecs_to_jiffies(SMB5_PPS_RAMP_INTERVAL_MS));
		return;
	}

keepalive:
	if (READ_ONCE(pd->state) == SMB5_PD_ICL_ACTIVE &&
	    READ_ONCE(pd->pps_active))
		mod_delayed_work(system_power_efficient_wq, &pd->pps_work,
				 msecs_to_jiffies(SMB5_PPS_KEEPALIVE_MS));
}

static int smb5_dash_hc_mode(struct smb_chip *chip)
{
	unsigned int options, command, load;
	int ret;

	ret = regmap_read(chip->regmap, chip->base + USBIN_ICL_OPTIONS, &options);
	if (ret)
		return ret;
	ret = regmap_read(chip->regmap, chip->base + SMB5_CMD_ICL_OVERRIDE, &command);
	if (ret)
		return ret;
	ret = regmap_read(chip->regmap, chip->base + USBIN_LOAD_CFG, &load);
	if (ret)
		return ret;

	if (!(options & USBIN_MODE_CHG_BIT) || (command & SMB5_CMD_ICL_OVERRIDE_BIT) ||
	    !(load & ICL_OVERRIDE_AFTER_APSD_BIT))
		return -EOPNOTSUPP;
	return 0;
}

static int smb5_dash_port_unowned(struct smb_chip *chip)
{
	union power_supply_propval pd;
	struct usb_role_switch *role_switch;
	enum usb_device_state data_state;
	int ret;

	if (!chip->pd_supply || !chip->data_controller)
		return -EOPNOTSUPP;

	ret = power_supply_get_property_direct(chip->pd_supply,
					       POWER_SUPPLY_PROP_PD_ACTIVE, &pd);
	if (ret)
		return ret;
	if (pd.intval != POWER_SUPPLY_PD_INACTIVE)
		return -EBUSY;

	if (fwnode_property_present(chip->data_controller, "usb-role-switch")) {
		if (!IS_REACHABLE(CONFIG_USB_ROLE_SWITCH))
			return -EOPNOTSUPP;
		role_switch = usb_role_switch_find_by_fwnode(chip->data_controller);
		if (!role_switch)
			return -ENODEV;
		ret = usb_role_switch_role_claimed(role_switch, USB_ROLE_HOST);
		usb_role_switch_put(role_switch);
		if (ret)
			return ret < 0 ? ret : -EBUSY;
	}

	ret = usb_gadget_get_state_by_fwnode(chip->data_controller, &data_state);
	if (ret)
		return ret;
	return data_state == USB_STATE_NOTATTACHED ? 0 : -EBUSY;
}

static int smb5_dash_input_ready(struct smb_chip *chip)
{
	unsigned int apsd;
	int online, present, voltage, ret;

	if (chip->usb_therm_fault)
		return -EAGAIN;

	ret = smb5_get_usb_present(chip, &present);
	if (ret)
		return ret;
	ret = smb_get_prop_usb_online(chip, &online);
	if (ret)
		return ret;
	if (!present || !online)
		return -ENOLINK;

	ret = smb5_get_usb_voltage(chip, &voltage);
	if (ret)
		return ret;
	if (voltage <= SMB5_USBIN_MIN_UV || voltage > SMB5_USBIN_MAX_UV)
		return -ERANGE;

	ret = smb_read_apsd_result(chip, &apsd);
	if (ret)
		return ret;
	if (apsd != DCP_CHARGER_BIT)
		return -EOPNOTSUPP;
	ret = smb5_dash_hc_mode(chip);
	if (ret)
		return ret;
	return smb5_dash_port_unowned(chip);
}

static int smb5_dash_check_charge(struct smb_chip *chip)
{
	const struct smb_init_register *cfg;
	int health, ret;
	unsigned int i, state;

	ret = smb5_get_battery_health(chip, &health);
	if (ret)
		return ret;
	if (health != POWER_SUPPLY_HEALTH_GOOD)
		return -ERANGE;
	for (i = 0; i < ARRAY_SIZE(smb5_dash_charge_config); i++) {
		cfg = &smb5_dash_charge_config[i];
		ret = regmap_read(chip->regmap, chip->base + cfg->addr, &state);
		if (ret)
			return ret;
		if ((state & cfg->mask) != cfg->val)
			return -ESTALE;
	}
	ret = regmap_read(chip->regmap, chip->base + BATTERY_CHARGER_STATUS_1, &state);
	if (ret)
		return ret;
	return (state & BATTERY_CHARGER_STATUS_MASK) == SMB5_DISABLE_CHARGE ? 0 : -EBUSY;
}

static int smb5_write_charge_reg(struct smb_chip *chip, unsigned int addr,
				 u8 mask, u8 val)
{
	unsigned int raw;
	int ret;

	lockdep_assert_held(&chip->dash_icl.lock);
	ret = regmap_update_bits(chip->regmap, chip->base + addr, mask, val);
	if (ret)
		return ret;
	ret = regmap_read(chip->regmap, chip->base + addr, &raw);
	if (ret)
		return ret;
	return (raw & mask) == val ? 0 : -EIO;
}

static void smb5_schedule_charge_guard(struct smb_chip *chip)
{
	if (chip->batt_info)
		mod_delayed_work(system_power_efficient_wq,
				 &chip->charge_guard_work, 0);
}

static int smb5_restore_dash_charge(struct smb_chip *chip)
{
	struct smb5_dash_icl *limit = &chip->dash_icl;
	const struct smb_init_register *cfg;
	unsigned int i, raw;
	int ret;

	while (limit->charge_steps) {
		i = limit->charge_steps - 1;
		cfg = &smb5_dash_charge_config[i];
		ret = regmap_read(chip->regmap, chip->base + cfg->addr, &raw);
		if (ret)
			return ret;
		if ((raw & cfg->mask) == cfg->val && cfg->val != limit->charge_saved[i]) {
			if (cfg->addr == CHARGING_ENABLE_CMD && chip->batt_info) {
				/* Wait for a fresh AP gauge sample before re-enabling charging. */
				chip->charge_guard_state = SMB5_CHARGE_GUARD_RESTORE;
			} else {
				ret = smb5_write_charge_reg(chip, cfg->addr, cfg->mask,
							    limit->charge_saved[i]);
				if (ret)
					return ret;
			}
		}
		limit->charge_steps--;
	}
	return 0;
}

static void smb5_try_restore_dash_icl(struct smb_chip *chip)
{
	struct smb5_dash_icl *limit = &chip->dash_icl;
	unsigned int raw;
	int present, ret;

	if (limit->owner || !limit->restore_pending)
		return;
	ret = smb5_read_icl_config(chip, &raw);
	if (ret) {
		limit->source_changed = true;
		return;
	}
	if (raw != limit->applied) {
		limit->restore_pending = false;
		return;
	}

	ret = smb5_get_usb_present(chip, &present);
	if (ret) {
		limit->source_changed = true;
		return;
	}
	/* An ownership change requires a physical detach before restoration. */
	if (present && (limit->source_changed || smb5_dash_input_ready(chip))) {
		limit->source_changed = true;
		return;
	}

	ret = smb5_dash_hc_mode(chip);
	if (ret == -EOPNOTSUPP) {
		limit->restore_pending = false;
		return;
	}
	if (ret)
		return;

	/* Recheck ownership immediately before restoring a higher limit. */
	if (smb5_dash_port_unowned(chip)) {
		limit->source_changed = true;
		return;
	}
	chip->last_icl_raw = -1;
	ret = regmap_write(chip->regmap, chip->base + USBIN_CURRENT_LIMIT_CFG,
			   limit->previous);
	if (!ret)
		ret = smb5_read_icl_config(chip, &raw);
	if (ret || raw != limit->previous) {
		dev_err_ratelimited(chip->dev, "Dash input rollback incomplete: %d\n",
				    ret ?: -EIO);
		return;
	}
	limit->restore_pending = false;
}

static void smb5_dash_input_changed(struct smb_chip *chip, bool cable_edge)
{
	struct smb5_dash_icl *limit = &chip->dash_icl;

	guard(mutex)(&chip->dash_icl.lock);
	if (limit->owner) {
		if (cable_edge || smb5_dash_input_ready(chip))
			limit->source_changed = true;
		return;
	}
	if (cable_edge && limit->restore_pending)
		limit->source_changed = true;
	smb5_try_restore_dash_icl(chip);

	if (cable_edge && limit->restore_pending) {
		/* PMIC removal may precede Type-C and UDC disconnect. */
		limit->retries = SMB5_DASH_RESTORE_RETRIES;
		mod_delayed_work(system_percpu_wq, &limit->restore_work,
				 msecs_to_jiffies(SMB5_DASH_RESTORE_DELAY_MS));
	}
}

static void smb5_dash_restore_work(struct work_struct *work)
{
	struct smb5_dash_icl *limit = container_of(to_delayed_work(work),
						   struct smb5_dash_icl, restore_work);
	struct smb_chip *chip = container_of(limit, struct smb_chip, dash_icl);

	guard(mutex)(&chip->dash_icl.lock);
	if (!limit->restore_pending || !limit->source_changed || !limit->retries)
		return;
	limit->retries--;
	smb5_try_restore_dash_icl(chip);
	if (limit->restore_pending && limit->retries)
		mod_delayed_work(system_percpu_wq, &limit->restore_work,
				 msecs_to_jiffies(SMB5_DASH_RESTORE_DELAY_MS));
}

int qcom_smb5_hold_dash_input(struct power_supply *psy, struct device *owner)
{
	struct smb5_dash_icl *limit;
	unsigned int raw, effective_ua;
	struct smb_chip *chip;
	int ret;

	if (!owner || !smb5_is_usb_supply(psy))
		return -EINVAL;
	chip = power_supply_get_drvdata(psy);
	limit = &chip->dash_icl;

	guard(mutex)(&chip->dash_icl.lock);
	if (limit->owner || limit->charge_steps ||
	    chip->pd_icl.state != SMB5_PD_ICL_IDLE ||
	    !smb5_charge_allowed_locked(chip) ||
	    smb5_input_suspended_locked(chip))
		return -EBUSY;
	smb5_try_restore_dash_icl(chip);
	if (limit->restore_pending)
		return -EBUSY;

	ret = smb5_dash_input_ready(chip);
	if (ret)
		return ret;
	ret = smb5_read_icl_config(chip, &limit->previous);
	if (ret)
		return ret;
	ret = smb_get_current_limit(chip, &effective_ua);
	if (ret)
		return ret;
	if (!effective_ua || effective_ua > SMB5_ICL_MAX_UA || !limit->previous)
		return -ENODATA;

	limit->source_changed = false;
	limit->retries = 0;
	limit->applied = min3(limit->previous, effective_ua / SMB5_ICL_STEP_UA,
			      (unsigned int)(SMB5_DASH_ICL_UA / SMB5_ICL_STEP_UA));
	if (limit->applied < limit->previous) {
		ret = smb5_dash_port_unowned(chip);
		if (ret)
			return ret;
		limit->restore_pending = true;
		chip->last_icl_raw = -1;
		ret = regmap_write(chip->regmap, chip->base + USBIN_CURRENT_LIMIT_CFG,
				   limit->applied);
		if (!ret)
			ret = smb5_read_icl_config(chip, &raw);
		if (ret || raw != limit->applied) {
			smb5_try_restore_dash_icl(chip);
			return ret ?: -EIO;
		}
	}

	ret = smb5_dash_input_ready(chip);
	if (ret) {
		limit->source_changed = true;
		smb5_try_restore_dash_icl(chip);
		return ret;
	}
	limit->owner = owner;
	return 0;
}
EXPORT_SYMBOL_GPL(qcom_smb5_hold_dash_input);

static int smb5_dash_check_input(struct smb_chip *chip, struct device *owner)
{
	struct smb5_dash_icl *limit = &chip->dash_icl;
	unsigned int raw;
	int ret;

	if (limit->owner != owner || limit->source_changed)
		return -ESTALE;
	if (!smb5_charge_allowed_locked(chip) || smb5_input_suspended_locked(chip)) {
		limit->source_changed = true;
		return -ECANCELED;
	}
	ret = smb5_dash_input_ready(chip);
	if (!ret)
		ret = smb5_read_icl_config(chip, &raw);
	if (!ret && raw != limit->applied)
		ret = -ESTALE;
	if (!ret && limit->charge_steps)
		ret = smb5_dash_check_charge(chip);
	if (ret)
		limit->source_changed = true;
	return ret;
}

int qcom_smb5_check_dash_input(struct power_supply *psy, struct device *owner)
{
	struct smb_chip *chip;

	if (!owner || !smb5_is_usb_supply(psy))
		return -EINVAL;
	chip = power_supply_get_drvdata(psy);
	guard(mutex)(&chip->dash_icl.lock);
	return smb5_dash_check_input(chip, owner);
}
EXPORT_SYMBOL_GPL(qcom_smb5_check_dash_input);

int qcom_smb5_start_dash_charge(struct power_supply *psy, struct device *owner)
{
	const struct smb_init_register *cfg;
	struct smb5_dash_icl *limit;
	struct smb_chip *chip;
	unsigned int i, raw, state;
	int health, ret;

	if (!owner || !smb5_is_usb_supply(psy))
		return -EINVAL;
	chip = power_supply_get_drvdata(psy);
	if (!chip->batt_psy)
		return -EOPNOTSUPP;
	limit = &chip->dash_icl;
	guard(mutex)(&limit->lock);
	if (limit->charge_steps)
		return -EBUSY;
	ret = smb5_dash_check_input(chip, owner);
	if (ret)
		return ret;
	ret = smb5_get_battery_health(chip, &health);
	if (ret)
		return ret;
	if (health != POWER_SUPPLY_HEALTH_GOOD)
		return -ERANGE;

	for (i = 0; i < ARRAY_SIZE(smb5_dash_charge_config); i++) {
		cfg = &smb5_dash_charge_config[i];
		ret = regmap_read(chip->regmap, chip->base + cfg->addr, &raw);
		if (ret)
			return ret;
		if (!i && !(raw & CHARGING_ENABLE_CMD_BIT))
			return -EBUSY;
		limit->charge_saved[i] = raw & cfg->mask;
		limit->charge_steps++;
		ret = smb5_write_charge_reg(chip, cfg->addr, cfg->mask, cfg->val);
		if (ret)
			return ret;
	}
	ret = regmap_read_poll_timeout(chip->regmap, chip->base + BATTERY_CHARGER_STATUS_1,
				       state, (state & BATTERY_CHARGER_STATUS_MASK) ==
				       SMB5_DISABLE_CHARGE, 1000, 25000);
	return ret ?: smb5_dash_check_input(chip, owner);
}
EXPORT_SYMBOL_GPL(qcom_smb5_start_dash_charge);

void qcom_smb5_dash_charge_sampled(struct power_supply *psy, struct device *owner)
{
	struct smb_chip *chip;

	if (!owner || !smb5_is_usb_supply(psy))
		return;
	chip = power_supply_get_drvdata(psy);
	guard(mutex)(&chip->dash_icl.lock);
	if (chip->dash_icl.owner == owner && chip->dash_icl.charge_steps) {
		chip->dash_icl.charge_sampled = true;
		power_supply_changed(chip->batt_psy);
	}
}
EXPORT_SYMBOL_GPL(qcom_smb5_dash_charge_sampled);

int qcom_smb5_release_dash_input(struct power_supply *psy, struct device *owner,
			       enum qcom_smb5_dash_input_release release)
{
	struct smb5_dash_icl *limit;
	struct smb_chip *chip;
	int ret;

	if (!owner || !smb5_is_usb_supply(psy))
		return -EINVAL;
	chip = power_supply_get_drvdata(psy);
	limit = &chip->dash_icl;

	guard(mutex)(&limit->lock);
	if (limit->owner != owner)
		return -ENOENT;
	if (limit->charge_sampled) {
		limit->charge_sampled = false;
		power_supply_changed(chip->batt_psy);
	}
	if (release == QCOM_SMB5_DASH_KEEP_LIMIT) {
		limit->owner = NULL;
		limit->restore_pending = false;
		return 0;
	}
	ret = smb5_restore_dash_charge(chip);
	if (ret)
		return ret;
	limit->owner = NULL;
	smb5_try_restore_dash_icl(chip);
	smb5_schedule_charge_guard(chip);
	if (limit->source_changed && limit->restore_pending) {
		limit->retries = SMB5_DASH_RESTORE_RETRIES;
		mod_delayed_work(system_percpu_wq, &limit->restore_work,
				 msecs_to_jiffies(SMB5_DASH_RESTORE_DELAY_MS));
	}
	return 0;
}
EXPORT_SYMBOL_GPL(qcom_smb5_release_dash_input);

static const enum power_supply_property smb5_pd_properties[] = {
	POWER_SUPPLY_PROP_PD_ACTIVE,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
};

static int smb5_get_pd_property(struct power_supply *psy,
				const struct power_supply_ext *ext, void *data,
				enum power_supply_property prop,
				union power_supply_propval *val)
{
	struct smb_chip *chip = power_supply_get_drvdata(psy);
	union power_supply_propval pd;
	unsigned int options;
	int ret;

	if (prop != POWER_SUPPLY_PROP_VOLTAGE_MAX)
		return power_supply_get_property_direct(data, prop, val);

	ret = power_supply_get_property_direct(data, POWER_SUPPLY_PROP_PD_ACTIVE, &pd);
	if (ret)
		return ret;

	if (pd.intval != POWER_SUPPLY_PD_INACTIVE) {
		ret = power_supply_get_property_direct(data, prop, val);
		if (ret)
			return ret;
		return val->intval > 0 ? 0 : -ENODATA;
	}

	ret = regmap_read(chip->regmap, chip->base + USBIN_OPTIONS_1_CFG, &options);
	if (ret)
		return ret;
	if (options & HVDCP_EN_BIT)
		return -ENODATA;

	val->intval = SMB5_USB_DEFAULT_VOLTAGE_UV;
	return 0;
}

static const struct power_supply_ext smb5_pd_extension = {
	.name = "smb5-usb-pd",
	.properties = smb5_pd_properties,
	.num_properties = ARRAY_SIZE(smb5_pd_properties),
	.get_property = smb5_get_pd_property,
};

static void smb5_unregister_pd_extension(void *data)
{
	power_supply_unregister_extension(data, &smb5_pd_extension);
}

static void smb5_unregister_boot_provider(void *data)
{
	struct smb_chip *chip = data;

	guard(mutex)(&smb5_boot_lock);
	if (smb5_boot_chip == chip)
		smb5_boot_chip = NULL;
}

static void smb5_put_data_controller(void *data)
{
	fwnode_handle_put(data);
}

static int smb5_find_data_controller(struct smb_chip *chip)
{
	struct fwnode_handle *controller;

	if (!device_property_present(chip->dev, "qcom,usb-data-controller"))
		return 0;
	controller = fwnode_find_reference(dev_fwnode(chip->dev),
					   "qcom,usb-data-controller", 0);
	if (IS_ERR(controller))
		return PTR_ERR(controller);
	chip->data_controller = controller;
	return devm_add_action_or_reset(chip->dev, smb5_put_data_controller, controller);
}

static int smb5_register_boot_provider(struct smb_chip *chip)
{
	int ret;

	if (!chip->data_controller || !chip->is_guacamole)
		return 0;

	ret = devm_add_action_or_reset(chip->dev, smb5_unregister_boot_provider, chip);
	if (ret)
		return ret;

	guard(mutex)(&smb5_boot_lock);
	if (smb5_boot_chip)
		return -EBUSY;
	smb5_boot_chip = chip;
	if (smb5_boot_complete)
		power_supply_changed(chip->chg_psy);
	return 0;
}

static const enum power_supply_property smb5_battery_properties[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_CAPACITY_LEVEL,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_AVG,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
};

static int smb5_get_battery_status(struct smb_chip *chip, int *val)
{
	union power_supply_propval status;
	unsigned int state, reg;
	int online, ret;

	ret = smb_get_prop_usb_online(chip, &online);
	if (ret)
		return ret;

	ret = regmap_read(chip->regmap, chip->base + BATTERY_CHARGER_STATUS_1,
			  &state);
	if (ret)
		return ret;
	state &= BATTERY_CHARGER_STATUS_MASK;
	if (online && state == SMB5_DISABLE_CHARGE) {
		scoped_guard(mutex, &chip->dash_icl.lock) {
			if (chip->dash_icl.charge_sampled) {
				ret = power_supply_get_property(chip->fuel_gauge,
								POWER_SUPPLY_PROP_STATUS, &status);
				if (ret)
					return ret;
				*val = status.intval;
				return 0;
			}
		}
	}

	if (online) {
		ret = regmap_read(chip->regmap, chip->base + SMB5_CHARGING_PAUSE_CMD,
				  &reg);
		if (ret)
			return ret;
		if (reg & SMB5_CHARGING_PAUSE_BIT) {
			*val = POWER_SUPPLY_STATUS_CHARGING;
			return 0;
		}
	}

	if (state == SMB5_TERMINATE_CHARGE || state == SMB5_INHIBIT_CHARGE) {
		*val = POWER_SUPPLY_STATUS_FULL;
		return 0;
	}

	if (!online) {
		*val = POWER_SUPPLY_STATUS_DISCHARGING;
		return 0;
	}

	if (state == SMB5_PAUSE_CHARGE || state == SMB5_DISABLE_CHARGE) {
		*val = POWER_SUPPLY_STATUS_NOT_CHARGING;
		return 0;
	}

	ret = regmap_read(chip->regmap, chip->base + SMB5_BATTERY_CHARGER_STATUS_5,
			  &reg);
	if (ret)
		return ret;

	*val = reg & SMB5_CHARGE_ENABLED_MASK ? POWER_SUPPLY_STATUS_CHARGING :
						       POWER_SUPPLY_STATUS_NOT_CHARGING;
	return 0;
}

static int smb5_get_battery_health(struct smb_chip *chip, int *val)
{
	unsigned int status;
	int ret;

	ret = regmap_read(chip->regmap, chip->base + BATTERY_CHARGER_STATUS_2,
			  &status);
	if (ret)
		return ret;
	if (status & SMB5_BAT_OV_BIT) {
		*val = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
		return 0;
	}

	ret = regmap_read(chip->regmap, chip->base + BATTERY_CHARGER_STATUS_7,
			  &status);
	if (ret)
		return ret;

	if (status & SMB5_BAT_TEMP_TOO_COLD_BIT)
		*val = POWER_SUPPLY_HEALTH_COLD;
	else if (status & SMB5_BAT_TEMP_TOO_HOT_BIT)
		*val = POWER_SUPPLY_HEALTH_OVERHEAT;
	else if (status & SMB5_BAT_TEMP_COLD_SOFT_BIT)
		*val = POWER_SUPPLY_HEALTH_COOL;
	else if (status & SMB5_BAT_TEMP_HOT_SOFT_BIT)
		*val = POWER_SUPPLY_HEALTH_WARM;
	else
		*val = POWER_SUPPLY_HEALTH_GOOD;

	return 0;
}

static int smb5_get_battery_property(struct power_supply *psy,
				     enum power_supply_property prop,
				     union power_supply_propval *val)
{
	struct smb_chip *chip = power_supply_get_drvdata(psy);

	switch (prop) {
	case POWER_SUPPLY_PROP_STATUS:
		return smb5_get_battery_status(chip, &val->intval);
	case POWER_SUPPLY_PROP_HEALTH:
		return smb5_get_battery_health(chip, &val->intval);
	default:
		return power_supply_get_property(chip->fuel_gauge, prop, val);
	}
}

static const struct power_supply_desc smb5_battery_desc = {
	.name = "battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = smb5_battery_properties,
	.num_properties = ARRAY_SIZE(smb5_battery_properties),
	.get_property = smb5_get_battery_property,
};

int qcom_smb5_read_live_battery_current(struct power_supply *psy,
					union power_supply_propval *val)
{
	struct smb_chip *chip;

	if (!IS_REACHABLE(CONFIG_BATTERY_BQ27XXX))
		return -EOPNOTSUPP;
	if (!psy || psy->desc != &smb5_battery_desc)
		return -EINVAL;

	chip = power_supply_get_drvdata(psy);
	return bq27541_read_live_current(chip->fuel_gauge, val);
}
EXPORT_SYMBOL_GPL(qcom_smb5_read_live_battery_current);

#define PM8150B_FG_SOC_RT_STS		0x4010
#define PM8150B_FG_SOC_READY		BIT(1)
#define PM8150B_FG_SOC_EN_CTL		0x4046
#define PM8150B_FG_ALG_ENABLE		BIT(7)
#define PM8150B_FG_PEEK_MUX		0x41ee
#define PM8150B_FG_PEEK_ALG		0xac
#define PM8150B_FG_PEEK_STATUS		0x41ef
#define PM8150B_FG_ALG_ACTIVE		BIT(3)
#define PM8150B_FG_ADC_RT_STS		0x4210
#define PM8150B_FG_BATT_MISSING		BIT(0)
#define PM8150B_FG_MEM_RT_STS		0x4310
#define PM8150B_FG_DMA_GRANTED		BIT(3)
#define PM8150B_FG_MEM_ARB		0x4340
#define PM8150B_FG_MEM_ARB_REQ		BIT(0)
#define PM8150B_FG_MEM_CFG		0x4350
#define PM8150B_FG_MEM_CFG_REQ		BIT(7)
#define PM8150B_FG_MEM_CFG_IACS		BIT(5)
#define PM8150B_FG_DMA_STATUS		0x4370
#define PM8150B_FG_DMA_ERROR		GENMASK(2, 1)
#define PM8150B_FG_DMA_CTL		0x4371
#define PM8150B_FG_DMA_PARTITION	BIT(1)

/* Gen4 DMA addresses for SRAM words 65, 299, 331, 368/371 and 417/425. */
#define PM8150B_FG_PROFILE		0x4522
#define PM8150B_FG_PROFILE_STATE		0x4750
#define PM8150B_FG_ESR			0x485e
#define PM8150B_FG_RSLOW_V1		0x48a8
#define PM8150B_FG_RSLOW_V2		0x48ae
#define PM8150B_FG_OCV_V1		0x4936
#define PM8150B_FG_OCV_V2		0x4946
#define PM8150B_FG_OCV_MASK		GENMASK(14, 0)
#define PM8150B_FG_PROFILE_PREFIX_LEN	24

struct pm8150b_fg {
	struct regmap *regmap;
	/* Serialize DMA requests and the checks around each SRAM read. */
	struct mutex lock;
	bool rev1;
	u8 profile_prefix[PM8150B_FG_PROFILE_PREFIX_LEN];
};

struct pm8150b_fg_sample {
	__le16 esr;
	__le16 rslow;
	__le16 ocv;
};

static int pm8150b_fg_ready(struct regmap *map)
{
	unsigned int status;
	int ret;

	ret = regmap_read(map, PM8150B_FG_ADC_RT_STS, &status);
	if (ret || (status & PM8150B_FG_BATT_MISSING))
		return ret ?: -ENODATA;

	ret = regmap_read(map, PM8150B_FG_SOC_EN_CTL, &status);
	if (ret || !(status & PM8150B_FG_ALG_ENABLE))
		return ret ?: -ENODATA;

	ret = regmap_read(map, PM8150B_FG_SOC_RT_STS, &status);
	if (ret || !(status & PM8150B_FG_SOC_READY))
		return ret ?: -ENODATA;

	return 0;
}

static int pm8150b_fg_read_sram(struct pm8150b_fg *fg,
				struct pm8150b_fg_sample *sample)
{
	/* Values from the stock profile integrity check after a completed load. */
	static const u8 valid_states[] = { 0x03, 0x07, 0x09, 0x0d, 0x13, 0x17, 0x1d };
	u8 profile[PM8150B_FG_PROFILE_PREFIX_LEN];
	struct regmap *map = fg->regmap;
	unsigned int status;
	int ret;

	ret = regmap_read(map, PM8150B_FG_PROFILE_STATE, &status);
	if (ret || !memchr(valid_states, status, sizeof(valid_states)))
		return ret ?: -ENODATA;

	ret = regmap_bulk_read(map, PM8150B_FG_PROFILE, profile, sizeof(profile));
	if (ret || memcmp(profile, fg->profile_prefix, sizeof(profile)))
		return ret ?: -ENODATA;

	ret = regmap_bulk_read(map, PM8150B_FG_ESR, &sample->esr, sizeof(sample->esr));
	if (ret)
		return ret;
	ret = regmap_bulk_read(map, fg->rev1 ? PM8150B_FG_RSLOW_V1 : PM8150B_FG_RSLOW_V2,
			       &sample->rslow, sizeof(sample->rslow));
	if (ret)
		return ret;
	ret = regmap_bulk_read(map, fg->rev1 ? PM8150B_FG_OCV_V1 : PM8150B_FG_OCV_V2,
			       &sample->ocv, sizeof(sample->ocv));
	if (ret)
		return ret;

	ret = regmap_read(map, PM8150B_FG_DMA_STATUS, &status);
	if (ret || (status & PM8150B_FG_DMA_ERROR))
		return ret ?: -EIO;
	ret = regmap_read(map, PM8150B_FG_MEM_RT_STS, &status);
	if (ret || !(status & PM8150B_FG_DMA_GRANTED))
		return ret ?: -EIO;

	return 0;
}

static int pm8150b_fg_read_sample(struct pm8150b_fg *fg,
				  struct pm8150b_fg_sample *sample)
{
	const unsigned int cfg_mask = PM8150B_FG_MEM_CFG_REQ | PM8150B_FG_MEM_CFG_IACS;
	struct regmap *map = fg->regmap;
	int ret, release_cfg, release_arb;
	unsigned int cfg, status;

	guard(mutex)(&fg->lock);
	ret = pm8150b_fg_ready(map);
	if (ret)
		return ret;

	ret = regmap_read(map, PM8150B_FG_DMA_CTL, &status);
	if (ret || !(status & PM8150B_FG_DMA_PARTITION))
		return ret ?: -ENODATA;

	if (fg->rev1) {
		/* Rev 1 needs the fuel gauge algorithm to be idle for DMA. */
		ret = regmap_read(map, PM8150B_FG_PEEK_MUX, &status);
		if (ret || status != PM8150B_FG_PEEK_ALG)
			return ret ?: -ENODATA;
		ret = regmap_read_poll_timeout(map, PM8150B_FG_PEEK_STATUS, status,
					       !(status & PM8150B_FG_ALG_ACTIVE), 10000, 350000);
		if (ret)
			return ret;
		usleep_range(1000, 1001);
	}

	ret = regmap_read(map, PM8150B_FG_MEM_ARB, &status);
	if (ret || (status & PM8150B_FG_MEM_ARB_REQ))
		return ret ?: -EBUSY;
	ret = regmap_read(map, PM8150B_FG_MEM_CFG, &cfg);
	if (ret || (cfg & PM8150B_FG_MEM_CFG_REQ))
		return ret ?: -EBUSY;

	ret = regmap_set_bits(map, PM8150B_FG_MEM_ARB, PM8150B_FG_MEM_ARB_REQ);
	if (ret)
		goto release;
	ret = regmap_update_bits(map, PM8150B_FG_MEM_CFG, cfg_mask, PM8150B_FG_MEM_CFG_REQ);
	if (ret)
		goto release;
	usleep_range(40, 41);
	ret = regmap_read_poll_timeout(map, PM8150B_FG_MEM_RT_STS, status,
				       status & PM8150B_FG_DMA_GRANTED, 30, 10000);
	if (ret)
		goto release;
	if (fg->rev1)
		usleep_range(1000, 1001);

	ret = pm8150b_fg_read_sram(fg, sample);
release:
	release_cfg = regmap_update_bits(map, PM8150B_FG_MEM_CFG, cfg_mask, cfg & cfg_mask);
	release_arb = regmap_clear_bits(map, PM8150B_FG_MEM_ARB, PM8150B_FG_MEM_ARB_REQ);
	if (ret || release_cfg || release_arb)
		return ret ?: release_cfg ?: release_arb;

	return pm8150b_fg_ready(map);
}

static int pm8150b_fg_get_property(struct power_supply *psy,
				   const struct power_supply_ext *ext, void *data,
				   enum power_supply_property prop,
				   union power_supply_propval *val)
{
	struct pm8150b_fg_sample sample;
	u16 esr, rslow, ocv;
	int ret;

	ret = pm8150b_fg_read_sample(data, &sample);
	if (ret) {
		dev_dbg_ratelimited(&psy->dev, "Fuel gauge telemetry unavailable: %d\n", ret);
		return -ENODATA;
	}

	esr = le16_to_cpu(sample.esr);
	rslow = le16_to_cpu(sample.rslow);
	ocv = le16_to_cpu(sample.ocv) & PM8150B_FG_OCV_MASK;
	if (!esr || esr == U16_MAX || rslow == U16_MAX || !ocv || ocv == PM8150B_FG_OCV_MASK)
		return -ENODATA;

	switch (prop) {
	case POWER_SUPPLY_PROP_VOLTAGE_OCV:
		val->intval = div_u64(244141ULL * ocv, 1000);
		return 0;
	case POWER_SUPPLY_PROP_INTERNAL_RESISTANCE:
		val->intval = div_u64(244141ULL * esr, 1000) + div_u64(244141ULL * rslow, 1000);
		return 0;
	default:
		return -EINVAL;
	}
}

static const enum power_supply_property pm8150b_fg_properties[] = {
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_INTERNAL_RESISTANCE,
};

static const struct power_supply_ext pm8150b_fg_extension = {
	.name = "pm8150b-fg",
	.properties = pm8150b_fg_properties,
	.num_properties = ARRAY_SIZE(pm8150b_fg_properties),
	.get_property = pm8150b_fg_get_property,
};

static void smb5_unregister_fg_telemetry(void *data)
{
	power_supply_unregister_extension(data, &pm8150b_fg_extension);
}

static int smb5_register_fg_telemetry(struct smb_chip *chip)
{
	const struct qcom_spmi_pmic *pmic;
	struct device *dev = chip->dev;
	struct pm8150b_fg *fg;
	int ret;

	if (!device_property_present(dev, "qcom,fg-profile-prefix"))
		return 0;

	pmic = qcom_pmic_get(dev);
	if (IS_ERR(pmic) || pmic->subtype != PM8150B_SUBTYPE ||
	    (pmic->major != 1 && pmic->major != 2))
		return 0;
	ret = device_property_count_u8(dev, "qcom,fg-profile-prefix");
	if (ret < 0)
		return ret;
	if (ret != PM8150B_FG_PROFILE_PREFIX_LEN)
		return -EINVAL;

	fg = devm_kzalloc(dev, sizeof(*fg), GFP_KERNEL);
	if (!fg)
		return -ENOMEM;

	ret = device_property_read_u8_array(dev, "qcom,fg-profile-prefix", fg->profile_prefix,
					    sizeof(fg->profile_prefix));
	if (ret)
		return ret;

	fg->regmap = chip->regmap;
	fg->rev1 = pmic->major == 1;
	mutex_init(&fg->lock);
	ret = power_supply_register_extension(chip->batt_psy, &pm8150b_fg_extension, dev, fg);
	if (ret)
		return ret;

	return devm_add_action_or_reset(dev, smb5_unregister_fg_telemetry, chip->batt_psy);
}

#if IS_REACHABLE(CONFIG_BATTERY_BQ27XXX)
static int smb5_check_charge_sample(struct smb_chip *chip,
				    const struct bq27541_charge_sample *sample)
{
	const struct power_supply_battery_info *info = chip->batt_info;
	int health, uv, ret;

	if (sample->voltage_uv <= 0 || sample->voltage_uv > info->overvoltage_limit_uv ||
	    sample->temperature_decic < info->temp_alert_min * 10 ||
	    sample->temperature_decic > info->temp_alert_max * 10)
		return -ERANGE;

	ret = smb5_get_battery_health(chip, &health);
	if (ret)
		return ret;
	if (health == POWER_SUPPLY_HEALTH_COLD || health == POWER_SUPPLY_HEALTH_OVERHEAT ||
	    health == POWER_SUPPLY_HEALTH_OVERVOLTAGE)
		return -ERANGE;

	ret = smb5_get_usb_voltage(chip, &uv);
	/* The MID measurement can disappear while charge is inhibited. */
	if (ret == -ENODATA)
		ret = iio_read_channel_processed(chip->usb_in_v_chan, &uv);
	if (ret)
		return ret;
	return uv <= SMB5_USBIN_MIN_UV ||
	       uv > (int)smb5_max_usbin_uv_locked(chip) ? -ERANGE : 0;
}

static int smb5_update_charge_guard(struct smb_chip *chip, bool allow)
{
	unsigned int raw;
	int ret;

	if (allow) {
		if (chip->charge_guard_state == SMB5_CHARGE_GUARD_RESTORE &&
		    chip->charging_enabled && chip->mmi_charging_enable &&
		    !chip->op_disable_charge) {
			int online;

			if (!chip->usb_conn_sampled || chip->usb_therm_fault ||
			    chip->pd_icl.forced_suspend ||
			    smb5_input_suspended_locked(chip))
				return 0;

			ret = smb5_sync_input_suspend_locked(chip);
			if (ret)
				return ret;

			ret = smb_get_prop_usb_online(chip, &online);
			if (ret || !online)
				return ret;

			ret = smb5_write_charge_reg(chip, CHARGING_ENABLE_CMD,
						    CHARGING_ENABLE_CMD_BIT,
						    CHARGING_ENABLE_CMD_BIT);
			if (ret)
				return ret;
		}
		chip->charge_guard_state = SMB5_CHARGE_GUARD_IDLE;
		return 0;
	}

	if (chip->charge_guard_state == SMB5_CHARGE_GUARD_IDLE) {
		ret = regmap_read(chip->regmap, chip->base + CHARGING_ENABLE_CMD, &raw);
		if (ret)
			return ret;
		chip->charge_guard_state = raw & CHARGING_ENABLE_CMD_BIT ?
			SMB5_CHARGE_GUARD_RESTORE : SMB5_CHARGE_GUARD_BLOCKED;
	}
	ret = smb5_write_charge_reg(chip, CHARGING_ENABLE_CMD,
				    CHARGING_ENABLE_CMD_BIT, 0);
	if (ret)
		return ret;

	return regmap_read_poll_timeout(chip->regmap, chip->base + BATTERY_CHARGER_STATUS_1,
				       raw, (raw & BATTERY_CHARGER_STATUS_MASK) ==
				       SMB5_DISABLE_CHARGE, 1000, 25000);
}

static void smb5_charge_guard_work(struct work_struct *work)
{
	struct smb_chip *chip = container_of(to_delayed_work(work), struct smb_chip,
					     charge_guard_work);
	enum smb5_charge_guard_state old_state;
	struct bq27541_charge_sample sample;
	int present, ret;
	bool allow, sampled = false;

	guard(mutex)(&chip->dash_icl.lock);
	ret = smb5_get_usb_present(chip, &present);
	if (!ret && !present) {
		chip->therm.vbat_stage = SMB5_VBAT_STAGE_PEAK;
		return;
	}
	if (chip->dash_icl.owner || chip->dash_icl.charge_steps)
		goto recheck;
	if (!ret) {
		ret = bq27541_read_charge_sample(chip->fuel_gauge, &sample);
		if (ret == -EBUSY)
			goto recheck;
		if (!ret) {
			sampled = true;
			smb5_update_therm_state_locked(chip, &sample);
			ret = smb5_check_charge_sample(chip, &sample);
		}
	}

	allow = !ret && (!sampled || !chip->therm.inhibit);
	old_state = chip->charge_guard_state;
	if (allow) {
		if (old_state != SMB5_CHARGE_GUARD_IDLE &&
		    (chip->pd_icl.state == SMB5_PD_ICL_PREPARE ||
		     chip->pd_icl.state == SMB5_PD_ICL_RESTORE))
			goto recheck;

		ret = smb5_update_charge_limits_locked(chip);
		if (ret) {
			dev_err_ratelimited(chip->dev, "Failed to apply charge limits: %pe\n",
					    ERR_PTR(ret));
			allow = false;
		}
	}

	ret = smb5_update_charge_guard(chip, allow);
	if (ret) {
		dev_err_ratelimited(chip->dev, "Failed to apply charge protection: %pe\n",
				    ERR_PTR(ret));
	} else {
		if (allow && old_state != SMB5_CHARGE_GUARD_IDLE &&
		    chip->charge_guard_state == SMB5_CHARGE_GUARD_IDLE &&
		    chip->pd_icl.state == SMB5_PD_ICL_ACTIVE &&
		    !chip->pd_icl.pps_active && !chip->pd_icl.pps_disabled)
			mod_delayed_work(system_power_efficient_wq,
					 &chip->pd_icl.pps_work,
					 msecs_to_jiffies(SMB5_PPS_START_DELAY_MS));
		if (old_state != chip->charge_guard_state)
			power_supply_changed(chip->batt_psy);
	}

recheck:
	queue_delayed_work(system_power_efficient_wq, &chip->charge_guard_work,
			   msecs_to_jiffies(SMB5_CHARGE_GUARD_INTERVAL_MS));
}

static void smb5_put_guard_info(void *data)
{
	struct smb_chip *chip = data;

	power_supply_put_battery_info(chip->chg_psy, chip->batt_info);
}

static int smb5_register_charge_guard(struct smb_chip *chip)
{
	const struct power_supply_battery_info *info;
	int ret;

	if (!device_property_present(chip->dev, "monitored-battery"))
		return 0;
	ret = power_supply_get_battery_info(chip->chg_psy, &chip->batt_info);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(chip->dev, smb5_put_guard_info, chip);
	if (ret)
		return ret;
	info = chip->batt_info;
	if (info->temp_alert_min < INT_MIN / 10 || info->temp_alert_max > INT_MAX / 10 ||
	    info->temp_alert_min >= info->temp_alert_max || info->overvoltage_limit_uv <= 0)
		return -EINVAL;

	ret = devm_delayed_work_autocancel(chip->dev, &chip->charge_guard_work,
					   smb5_charge_guard_work);
	if (ret)
		return ret;

	guard(mutex)(&chip->dash_icl.lock);
	if (power_supply_battery_info_has_prop(chip->batt_info,
					       POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX) &&
	    info->constant_charge_current_max_ua >= SDP_CURRENT_UA)
		chip->max_fcc_ua = clamp_t(unsigned int,
					   info->constant_charge_current_max_ua,
					   SDP_CURRENT_UA, SMB5_FCC_HW_MAX_UA);
	if (power_supply_battery_info_has_prop(chip->batt_info,
					       POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX) &&
	    info->constant_charge_voltage_max_uv >= SMB5_FLOAT_VOLTAGE_MIN_UV) {
		chip->max_fv_uv = clamp_t(unsigned int,
					  info->constant_charge_voltage_max_uv,
					  SMB5_FLOAT_VOLTAGE_MIN_UV,
					  SMB5_FLOAT_VOLTAGE_SAFE_MAX_UV);
		chip->therm.fv_uv = chip->max_fv_uv;
	}

	chip->charge_guard_state = SMB5_CHARGE_GUARD_RESTORE;
	return 0;
}

/*
 * Ice Health reads its remaining capacity in µAh from this attribute.
 * Keep the board's Android mapping local to the aggregate battery device.
 */
static ssize_t charge_counter_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct smb_chip *chip = power_supply_get_drvdata(to_power_supply(dev));
	union power_supply_propval val;
	int ret;

	ret = bq27541_read_remaining_charge(chip->fuel_gauge, &val);
	if (ret)
		return ret;

	return sysfs_emit(buf, "%d\n", val.intval);
}
static DEVICE_ATTR_RO(charge_counter);
#endif

static int smb5_read_usb_conn_temp_mc(struct smb_chip *chip, int *temp_mc)
{
	struct thermal_zone_device *tz = READ_ONCE(chip->usb_conn_tz);

	if (!tz) {
		tz = thermal_zone_get_zone_by_name("usb-conn-thermal");
		if (IS_ERR(tz))
			return PTR_ERR(tz);
		WRITE_ONCE(chip->usb_conn_tz, tz);
	}

	return thermal_zone_get_temp(tz, temp_mc);
}

static int smb5_sync_usb_source(struct smb_chip *chip)
{
	bool blocked = !chip->otg_switch || chip->usb_therm_hot ||
		       chip->usb_therm_fault || chip->usb_therm_input_fault;
	int ret;

	lockdep_assert_held(&chip->usb_conn_lock);
	ret = tcpm_set_vbus_source_blocked(chip->pd_supply, blocked);
	chip->usb_source_pending = ret && ret != -EINVAL && ret != -EOPNOTSUPP;
	return ret;
}

static void smb5_usb_therm_sync_limits_locked(struct smb_chip *chip)
{
	unsigned int raw;
	int ret = 0, err;

	lockdep_assert_held(&chip->dash_icl.lock);
	if (chip->pd_icl.state == SMB5_PD_ICL_ACTIVE) {
		raw = chip->pd_icl.current_ua / SMB5_ICL_STEP_UA;
		ret = smb5_pd_write_icl(chip, raw);
	} else if (chip->usb_therm_fault) {
		if (chip->dash_icl.owner || chip->dash_icl.charge_steps) {
			ret = -EBUSY;
		} else {
			ret = smb5_read_icl_config(chip, &raw);
			if (!ret)
				ret = smb5_pd_write_icl(chip, raw);
		}
	}
	if (!ret)
		ret = smb5_update_charge_limits_locked(chip);
	if (!ret && !chip->usb_therm_input_fault)
		return;

	chip->usb_therm_input_fault = !!ret;
	err = smb5_sync_input_suspend_locked(chip);
	if (err)
		chip->usb_therm_input_fault = true;
	if (ret || err)
		dev_warn_ratelimited(chip->dev, "connector charge limit: %d, suspend: %d\n",
				     ret, err);
}

static int smb5_set_usb_vbus_cutoff_locked(struct smb_chip *chip, bool disconnect)
{
	char *envp[] = {
		disconnect ? "USB_CONTAMINANT=DETECTED" : "USB_CONTAMINANT=RECOVERED",
		NULL,
	};
	unsigned int otg;
	int ret;

	lockdep_assert_held(&chip->usb_conn_lock);
	lockdep_assert_held(&chip->dash_icl.lock);
	if (!chip->usb_vbus_cutoff)
		return 0;

	if (disconnect) {
		ret = regmap_read(chip->regmap, chip->base + SMB5_DCDC_CMD_OTG, &otg);
		if (ret || (otg & SMB5_OTG_EN_BIT))
			return ret ?: -EBUSY;

		ret = smb5_sync_input_suspend_locked(chip);
		if (ret)
			return ret;

		/* Let the PMIC input settle before opening the external path. */
		msleep(20);
	}

	ret = gpiod_set_value_cansleep(chip->usb_vbus_cutoff, disconnect);
	if (ret)
		return ret;
	if (chip->usb_vbus_disconnected != disconnect) {
		chip->usb_vbus_disconnected = disconnect;
		kobject_uevent_env(&chip->dev->kobj, KOBJ_CHANGE, envp);
	}

	return 0;
}

static void smb5_usb_therm_work(struct work_struct *work)
{
	struct smb_chip *chip = container_of(to_delayed_work(work),
					     struct smb_chip, usb_therm_work);
	unsigned int otg_reg = 0;
	int present = 0, temp_mc = 0, ret;
	unsigned long delay = msecs_to_jiffies(SMB5_USB_THERM_HOT_POLL_MS);
	bool otg_active, keep_polling = false;
	bool changed = false, first_sample = false, cutoff_pending, input_fault;
	bool protect_disabled = READ_ONCE(smb5_disable_connector_protect) != 0;

	guard(mutex)(&chip->usb_conn_lock);
	if (smb5_get_usb_present(chip, &present))
		present = 1;
	otg_active = !regmap_read(chip->regmap, chip->base + SMB5_DCDC_CMD_OTG,
				  &otg_reg) &&
		     !!(otg_reg & SMB5_OTG_EN_BIT);

	if (!present && !otg_active && !chip->usb_therm_hot &&
	    !chip->usb_therm_fault && !chip->usb_therm_input_fault &&
	    !chip->usb_source_pending && chip->usb_conn_fcc_ua == UINT_MAX)
		return;

	input_fault = chip->usb_therm_input_fault;
	if (protect_disabled) {
		scoped_guard(mutex, &chip->dash_icl.lock) {
			first_sample = !chip->usb_conn_sampled;
			chip->usb_conn_sampled = true;
			if (chip->usb_therm_hot || chip->usb_vbus_disconnected) {
				ret = smb5_set_usb_vbus_cutoff_locked(chip, false);
				if (ret) {
					dev_warn_ratelimited(chip->dev,
							     "USB VBUS restore failed: %d\n", ret);
				} else {
					chip->usb_therm_hot = false;
					changed = true;
					smb5_sync_charge_enable_locked(chip);
				}
			}
			if (chip->usb_therm_fault) {
				chip->usb_therm_fault = false;
				changed = true;
			}
			if (chip->usb_conn_fcc_ua != UINT_MAX) {
				chip->usb_conn_fcc_ua = UINT_MAX;
				changed = true;
			}
			if ((changed || chip->usb_therm_input_fault) &&
			    !chip->usb_therm_hot) {
				smb5_usb_therm_sync_limits_locked(chip);
				smb5_sync_input_suspend_locked(chip);
			}
			keep_polling = chip->usb_therm_hot;
		}
	} else {
		ret = smb5_read_usb_conn_temp_mc(chip, &temp_mc);
		if (!ret) {
			int conn_temp_c = READ_ONCE(smb5_usb_connector_temp);
			int interval_temp_c = READ_ONCE(smb5_usb_interval_temp);
			int derate_start_mc = SMB5_USB_CONN_DERATE_START_MC;

			if (conn_temp_c >= SMB5_USB_CONN_TEMP_MIN_C &&
			    conn_temp_c <= SMB5_USB_CONN_TEMP_MAX_C)
				derate_start_mc = min(conn_temp_c * 1000,
						      SMB5_USB_CONN_DERATE_END_MC - 1000);

			scoped_guard(mutex, &chip->dash_icl.lock) {
				unsigned int conn_fcc_ua = chip->usb_conn_fcc_ua;
				bool interval_hot = false;

				if (interval_temp_c >= SMB5_USB_INTERVAL_MIN_C &&
				    interval_temp_c <= SMB5_USB_INTERVAL_MAX_C &&
				    chip->therm.sampled &&
				    temp_mc >= SMB5_USB_CONN_INTERVAL_BASE_MC &&
				    temp_mc - chip->therm.temp_decic * 100 >=
				    interval_temp_c * 1000)
					interval_hot = true;

				first_sample = !chip->usb_conn_sampled;
				chip->usb_conn_sampled = true;
				changed = chip->usb_therm_fault;
				chip->usb_therm_fault = false;
				if (temp_mc >= SMB5_USB_CONN_HOT_MC) {
					if (!chip->usb_therm_hot) {
						dev_warn(chip->dev,
							 "USB connector overtemp (%d mC), cutting off charging and OTG\n",
							 temp_mc);
						chip->usb_therm_hot = true;
						changed = true;
					}
					conn_fcc_ua = 0;
					smb5_sync_input_suspend_locked(chip);
					smb5_sync_charge_enable_locked(chip);
				} else if (chip->usb_therm_hot &&
					   temp_mc < SMB5_USB_CONN_RECOVER_MC) {
					ret = smb5_set_usb_vbus_cutoff_locked(chip, false);
					if (ret) {
						dev_warn_ratelimited(chip->dev,
								     "USB VBUS restore failed: %d\n",
								     ret);
					} else {
						dev_info(chip->dev,
							 "USB connector cooled (%d mC), restoring charging path\n",
							 temp_mc);
						chip->usb_therm_hot = false;
						conn_fcc_ua = UINT_MAX;
						changed = true;
						smb5_sync_charge_enable_locked(chip);
					}
				} else if (!chip->usb_therm_hot) {
					if (temp_mc >= derate_start_mc) {
						unsigned int range = SMB5_USB_CONN_DERATE_END_MC -
								     derate_start_mc;
						unsigned int span = temp_mc - derate_start_mc;
						unsigned int min_ua = SMB5_USB_CONN_DERATE_MIN_UA;
						unsigned int max_ua = chip->max_fcc_ua;
						unsigned int drop_ua = max(max_ua, min_ua) - min_ua;

						drop_ua = div_u64((u64)drop_ua *
								  min(span, range), range);
						conn_fcc_ua = rounddown(max_ua - drop_ua,
									(unsigned int)
									SMB5_FCC_STEP_UA);
					} else if (interval_hot) {
						conn_fcc_ua = SMB5_USB_CONN_DERATE_MIN_UA;
					} else if (temp_mc < derate_start_mc -
							     SMB5_USB_CONN_DERATE_HYST_MC) {
						conn_fcc_ua = UINT_MAX;
					}
				}

				if (conn_fcc_ua != chip->usb_conn_fcc_ua ||
				    changed || chip->usb_therm_input_fault) {
					chip->usb_conn_fcc_ua = conn_fcc_ua;
					if (!chip->usb_therm_hot) {
						smb5_usb_therm_sync_limits_locked(chip);
						smb5_sync_input_suspend_locked(chip);
					}
				}
				keep_polling = present || otg_active ||
					       chip->usb_therm_hot ||
					       chip->usb_conn_fcc_ua != UINT_MAX;
				if (chip->usb_therm_hot ||
				    temp_mc >= derate_start_mc || interval_hot)
					delay = msecs_to_jiffies(SMB5_USB_THERM_HOT_POLL_MS);
				else if (chip->usb_conn_fcc_ua != UINT_MAX)
					delay = msecs_to_jiffies(SMB5_USB_THERM_POLL_MS);
				else
					delay = round_jiffies_relative(10 * HZ);
			}
		} else {
			scoped_guard(mutex, &chip->dash_icl.lock) {
				changed = !chip->usb_therm_fault;
				chip->usb_therm_fault = true;
				if (chip->usb_therm_hot)
					smb5_sync_input_suspend_locked(chip);
				else
					smb5_usb_therm_sync_limits_locked(chip);
			}
			keep_polling = true;
			delay = msecs_to_jiffies(SMB5_USB_THERM_HOT_POLL_MS);
		}
	}

	changed |= input_fault != chip->usb_therm_input_fault;
	cutoff_pending = chip->usb_therm_hot && chip->usb_vbus_cutoff &&
			 !chip->usb_vbus_disconnected;
	if (changed || chip->usb_source_pending || cutoff_pending ||
	    (otg_active && (!chip->otg_switch || chip->usb_therm_hot ||
			    chip->usb_therm_fault || chip->usb_therm_input_fault))) {
		ret = smb5_sync_usb_source(chip);
		if (ret) {
			dev_warn_ratelimited(chip->dev, "USB source policy failed: %d\n",
					     ret);
		} else if (cutoff_pending) {
			guard(mutex)(&chip->dash_icl.lock);
			ret = smb5_set_usb_vbus_cutoff_locked(chip, true);
			if (ret)
				dev_warn_ratelimited(chip->dev, "USB VBUS cutoff failed: %d\n", ret);
		}
	}

	if (changed || first_sample) {
		power_supply_changed(chip->chg_psy);
		if (chip->batt_psy)
			power_supply_changed(chip->batt_psy);
	}

	if (keep_polling || chip->usb_source_pending || chip->usb_therm_input_fault)
		queue_delayed_work(system_power_efficient_wq,
				   &chip->usb_therm_work, delay);
}

static void smb5_disable_delayed_work(void *data)
{
	struct delayed_work *work = data;

	disable_delayed_work_sync(work);
}

static ssize_t fastchg_status_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%d\n", oneplus_dash_is_active() ? 1 : 0);
}
static DEVICE_ATTR_RO(fastchg_status);

static ssize_t fastchg_starting_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%d\n", oneplus_dash_is_starting() ? 1 : 0);
}
static DEVICE_ATTR_RO(fastchg_starting);

static ssize_t charge_now_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct smb_chip *chip = power_supply_get_drvdata(to_power_supply(dev));
	int present, uv, ret;

	ret = smb5_get_usb_present(chip, &present);
	if (ret)
		return ret;
	if (!present)
		return sysfs_emit(buf, "0\n");

	ret = smb5_get_usb_voltage(chip, &uv);
	if (ret == -ENODATA)
		ret = iio_read_channel_processed(chip->usb_in_v_chan, &uv);
	if (ret)
		return ret;

	return sysfs_emit(buf, "%d\n", uv / 1000);
}
static DEVICE_ATTR_RO(charge_now);

static int smb5_set_cool_down(struct smb_chip *chip, int level)
{
	int ret;

	if (level < 0)
		return -EINVAL;

	ret = oneplus_dash_set_cool_down(level);
	if (ret && ret != -EOPNOTSUPP)
		return ret;

	WRITE_ONCE(chip->cool_down, level);
	scoped_guard(mutex, &chip->dash_icl.lock)
		smb5_update_charge_limits_locked(chip);

	return 0;
}

static ssize_t cool_down_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct smb_chip *chip = power_supply_get_drvdata(to_power_supply(dev));

	return sysfs_emit(buf, "%d\n", READ_ONCE(chip->cool_down));
}

static ssize_t cool_down_store(struct device *dev,
			       struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct smb_chip *chip = power_supply_get_drvdata(to_power_supply(dev));
	int level, ret;

	ret = kstrtoint(buf, 10, &level);
	if (ret)
		return ret;

	ret = smb5_set_cool_down(chip, level);
	if (ret)
		return ret;

	return count;
}
static DEVICE_ATTR_RW(cool_down);

static ssize_t op_disable_charge_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	struct smb_chip *chip = power_supply_get_drvdata(to_power_supply(dev));

	guard(mutex)(&chip->dash_icl.lock);
	return sysfs_emit(buf, "%d\n", chip->op_disable_charge ? 1 : 0);
}

static ssize_t op_disable_charge_store(struct device *dev,
				       struct device_attribute *attr,
				       const char *buf, size_t count)
{
	struct smb_chip *chip = power_supply_get_drvdata(to_power_supply(dev));
	bool disable;
	int ret;

	ret = kstrtobool(buf, &disable);
	if (ret)
		return ret;

	scoped_guard(mutex, &chip->dash_icl.lock) {
		chip->op_disable_charge = disable;
		ret = smb5_sync_charge_enable_locked(chip);
	}
	if (ret)
		return ret;

	power_supply_changed(chip->batt_psy);
	return count;
}
static DEVICE_ATTR_RW(op_disable_charge);

static int smb5_set_mmi_charging_enable(struct smb_chip *chip, bool enable)
{
	int ret;

	scoped_guard(mutex, &chip->dash_icl.lock) {
		chip->mmi_charging_enable = enable;
		ret = smb5_sync_charge_enable_locked(chip);
	}
	if (ret)
		return ret;

	if (chip->batt_psy)
		power_supply_changed(chip->batt_psy);
	return 0;
}

static ssize_t mmi_charging_enable_show(struct device *dev,
					struct device_attribute *attr,
					char *buf)
{
	struct smb_chip *chip = power_supply_get_drvdata(to_power_supply(dev));

	guard(mutex)(&chip->dash_icl.lock);
	return sysfs_emit(buf, "%d\n", chip->mmi_charging_enable ? 1 : 0);
}

static ssize_t mmi_charging_enable_store(struct device *dev,
					 struct device_attribute *attr,
					 const char *buf, size_t count)
{
	struct smb_chip *chip = power_supply_get_drvdata(to_power_supply(dev));
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	ret = smb5_set_mmi_charging_enable(chip, enable);
	if (ret)
		return ret;

	return count;
}
static DEVICE_ATTR_RW(mmi_charging_enable);

static ssize_t charging_enabled_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct smb_chip *chip = power_supply_get_drvdata(to_power_supply(dev));

	guard(mutex)(&chip->dash_icl.lock);
	return sysfs_emit(buf, "%d\n", chip->charging_enabled ? 1 : 0);
}

static ssize_t charging_enabled_store(struct device *dev,
				      struct device_attribute *attr,
				      const char *buf, size_t count)
{
	struct smb_chip *chip = power_supply_get_drvdata(to_power_supply(dev));
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	scoped_guard(mutex, &chip->dash_icl.lock) {
		chip->charging_enabled = enable;
		ret = smb5_sync_charge_enable_locked(chip);
	}
	if (ret)
		return ret;

	power_supply_changed(chip->batt_psy);
	return count;
}
static DEVICE_ATTR_RW(charging_enabled);

static ssize_t input_suspend_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct smb_chip *chip = power_supply_get_drvdata(to_power_supply(dev));
	unsigned int val;
	int ret;

	ret = regmap_read(chip->regmap, chip->base + USBIN_CMD_IL, &val);
	if (ret)
		return ret;

	return sysfs_emit(buf, "%d\n", (val & USBIN_SUSPEND_BIT) ? 1 : 0);
}

static ssize_t input_suspend_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct smb_chip *chip = power_supply_get_drvdata(to_power_supply(dev));
	bool suspend;
	int ret;

	ret = kstrtobool(buf, &suspend);
	if (ret)
		return ret;

	scoped_guard(mutex, &chip->dash_icl.lock) {
		chip->user_input_suspend = suspend;
		ret = smb5_sync_input_suspend_locked(chip);
	}
	if (ret)
		return ret;

	power_supply_changed(chip->chg_psy);
	power_supply_changed(chip->batt_psy);
	return count;
}
static DEVICE_ATTR_RW(input_suspend);

static struct attribute *smb5_guacamole_battery_attrs[] = {
#if IS_REACHABLE(CONFIG_BATTERY_BQ27XXX)
	&dev_attr_charge_counter.attr,
#endif
	&dev_attr_fastchg_status.attr,
	&dev_attr_fastchg_starting.attr,
	&dev_attr_charge_now.attr,
	&dev_attr_cool_down.attr,
	&dev_attr_op_disable_charge.attr,
	&dev_attr_mmi_charging_enable.attr,
	&dev_attr_charging_enabled.attr,
	&dev_attr_input_suspend.attr,
	NULL,
};
ATTRIBUTE_GROUPS(smb5_guacamole_battery);

static int smb5_set_otg_switch(struct smb_chip *chip, bool enable)
{
	int ret;

	guard(mutex)(&chip->usb_conn_lock);
	scoped_guard(mutex, &chip->dash_icl.lock)
		chip->otg_switch = enable;
	ret = smb5_sync_usb_source(chip);
	smb5_kick_usb_therm_work(chip);
	return ret;
}

static ssize_t otg_switch_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct smb_chip *chip = power_supply_get_drvdata(to_power_supply(dev));

	guard(mutex)(&chip->dash_icl.lock);
	return sysfs_emit(buf, "%d\n",
			  chip->otg_switch && !chip->usb_therm_hot &&
			  !chip->usb_therm_fault && !chip->usb_therm_input_fault);
}

static ssize_t otg_switch_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct smb_chip *chip = power_supply_get_drvdata(to_power_supply(dev));
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	ret = smb5_set_otg_switch(chip, enable);
	return ret ?: count;
}
static DEVICE_ATTR_RW(otg_switch);

static ssize_t usb_Temp_show(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	struct smb_chip *chip = power_supply_get_drvdata(to_power_supply(dev));
	int temp_mc, ret;

	ret = smb5_read_usb_conn_temp_mc(chip, &temp_mc);
	if (ret)
		return ret;

	return sysfs_emit(buf, "%d\n", temp_mc / 1000);
}
static DEVICE_ATTR_RO(usb_Temp);

static struct attribute *smb5_guacamole_usb_attrs[] = {
	&dev_attr_otg_switch.attr,
	&dev_attr_usb_Temp.attr,
	NULL,
};
ATTRIBUTE_GROUPS(smb5_guacamole_usb);

static const enum power_supply_property smb5_bms_properties[] = {
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_CAPACITY_LEVEL,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_AVG,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
};

static int smb5_get_bms_property(struct power_supply *psy,
				 enum power_supply_property prop,
				 union power_supply_propval *val)
{
	struct smb_chip *chip = power_supply_get_drvdata(psy);

	return power_supply_get_property(chip->fuel_gauge, prop, val);
}

static ssize_t battery_type_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "BLP699\n");
}
static DEVICE_ATTR_RO(battery_type);

static struct attribute *smb5_guacamole_bms_attrs[] = {
	&dev_attr_battery_type.attr,
	NULL,
};
ATTRIBUTE_GROUPS(smb5_guacamole_bms);

static const struct power_supply_desc smb5_bms_desc = {
	.name = "bms",
	.type = POWER_SUPPLY_TYPE_UNKNOWN,
	.properties = smb5_bms_properties,
	.num_properties = ARRAY_SIZE(smb5_bms_properties),
	.get_property = smb5_get_bms_property,
};

static ssize_t smb5_skin_thd_read(struct file *file, char __user *buf,
				  size_t count, loff_t *ppos)
{
	int *thd = pde_data(file_inode(file));
	char tmp[16];
	int len;

	len = scnprintf(tmp, sizeof(tmp), "%d\n", READ_ONCE(*thd));
	return simple_read_from_buffer(buf, count, ppos, tmp, len);
}

static ssize_t smb5_skin_thd_write(struct file *file, const char __user *buf,
				   size_t count, loff_t *ppos)
{
	int *thd = pde_data(file_inode(file));
	int val, ret;

	ret = kstrtoint_from_user(buf, count, 10, &val);
	if (ret)
		return ret;
	if (val < 0 || val > 100000)
		return -EINVAL;

	WRITE_ONCE(*thd, val);
	return count;
}

static const struct proc_ops smb5_skin_thd_proc_ops = {
	.proc_read = smb5_skin_thd_read,
	.proc_write = smb5_skin_thd_write,
	.proc_lseek = noop_llseek,
};

static void smb5_remove_skin_temp_proc(void *data)
{
	proc_remove(data);
}

static int smb5_register_skin_temp_proc(struct smb_chip *chip)
{
	struct proc_dir_entry *dir;

	if (!IS_ENABLED(CONFIG_PROC_FS) || !chip->is_guacamole)
		return 0;

	dir = proc_mkdir("skin_temp_thrd", NULL);
	if (!dir)
		return -ENOMEM;

	chip->skin_temp_dir = dir;
	if (!proc_create_data("fastchg_thd", 0644, dir,
			      &smb5_skin_thd_proc_ops, &chip->fastchg_thd) ||
	    !proc_create_data("fastchg_lcdoff_thd", 0644, dir,
			      &smb5_skin_thd_proc_ops, &chip->fastchg_lcdoff_thd) ||
	    !proc_create_data("norchg_thd", 0644, dir,
			      &smb5_skin_thd_proc_ops, &chip->norchg_thd) ||
	    !proc_create_data("norchg_lcdoff_thd", 0644, dir,
			      &smb5_skin_thd_proc_ops, &chip->norchg_lcdoff_thd)) {
		proc_remove(dir);
		chip->skin_temp_dir = NULL;
		return -ENOMEM;
	}

	return devm_add_action_or_reset(chip->dev, smb5_remove_skin_temp_proc, dir);
}

static DEFINE_MUTEX(oplus_chg_lock);
static struct smb_chip *oplus_chg_chip;
static int oplus_mmi_charging_enable = 1;
static bool oplus_mmi_charging_enable_set;
static int oplus_cool_down;
static bool oplus_cool_down_set;
static bool oplus_otg_switch;
static bool oplus_otg_switch_set;
static int oplus_ui_soc_decimal;
static struct proc_dir_entry *oplus_ui_soc_decimal_entry;

static const struct class oplus_chg_class = {
	.name = "oplus_chg",
};

static struct device *oplus_chg_batt_dev;
static struct device *oplus_chg_usb_dev;

static int oplus_chg_get_batt_prop(enum power_supply_property prop, int *out)
{
	union power_supply_propval val;
	struct power_supply *psy;
	int ret = -ENODEV;

	scoped_guard(mutex, &oplus_chg_lock) {
		if (oplus_chg_chip) {
			if (oplus_chg_chip->fuel_gauge)
				ret = power_supply_get_property(oplus_chg_chip->fuel_gauge,
								prop, &val);
			if (ret && oplus_chg_chip->batt_psy)
				ret = power_supply_get_property(oplus_chg_chip->batt_psy,
								prop, &val);
			if (ret && oplus_chg_chip->bms_psy)
				ret = power_supply_get_property(oplus_chg_chip->bms_psy,
								prop, &val);
		}
	}
	if (!ret) {
		*out = val.intval;
		return 0;
	}

	psy = power_supply_get_by_name("battery");
	if (!psy)
		psy = power_supply_get_by_name("bms");
	if (!psy)
		return -ENODEV;

	ret = power_supply_get_property(psy, prop, &val);
	power_supply_put(psy);
	if (!ret)
		*out = val.intval;
	return ret;
}

static ssize_t oplus_dash_active_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%d\n", oneplus_dash_is_active() ? 1 : 0);
}

static ssize_t oplus_mmi_charging_enable_show(struct device *dev,
					      struct device_attribute *attr,
					      char *buf)
{
	guard(mutex)(&oplus_chg_lock);
	if (oplus_chg_chip) {
		guard(mutex)(&oplus_chg_chip->dash_icl.lock);
		return sysfs_emit(buf, "%d\n",
				  oplus_chg_chip->mmi_charging_enable ? 1 : 0);
	}

	return sysfs_emit(buf, "%d\n", oplus_mmi_charging_enable ? 1 : 0);
}

static ssize_t oplus_mmi_charging_enable_store(struct device *dev,
					       struct device_attribute *attr,
					       const char *buf, size_t count)
{
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	guard(mutex)(&oplus_chg_lock);
	if (oplus_chg_chip) {
		ret = smb5_set_mmi_charging_enable(oplus_chg_chip, enable);
		if (ret)
			return ret;
	}
	oplus_mmi_charging_enable = enable ? 1 : 0;
	oplus_mmi_charging_enable_set = true;

	return count;
}

static ssize_t oplus_cool_down_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	guard(mutex)(&oplus_chg_lock);
	if (oplus_chg_chip)
		return sysfs_emit(buf, "%d\n",
				  READ_ONCE(oplus_chg_chip->cool_down));

	return sysfs_emit(buf, "%d\n", oplus_cool_down);
}

static ssize_t oplus_cool_down_store(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
	int level, ret;

	ret = kstrtoint(buf, 10, &level);
	if (ret)
		return ret;
	if (level < 0)
		return -EINVAL;

	guard(mutex)(&oplus_chg_lock);
	if (oplus_chg_chip) {
		ret = smb5_set_cool_down(oplus_chg_chip, level);
		if (ret)
			return ret;
	} else {
		ret = oneplus_dash_set_cool_down(level);
		if (ret && ret != -EOPNOTSUPP)
			return ret;
	}
	oplus_cool_down = level;
	oplus_cool_down_set = true;

	return count;
}

static ssize_t oplus_chip_soc_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	int soc;

	if (!oplus_chg_get_batt_prop(POWER_SUPPLY_PROP_CAPACITY, &soc))
		return sysfs_emit(buf, "%d\n", clamp(soc, 0, 100));

	return sysfs_emit(buf, "50\n");
}

static ssize_t oplus_battery_fcc_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	int fcc_uah;

	if (!oplus_chg_get_batt_prop(POWER_SUPPLY_PROP_CHARGE_FULL, &fcc_uah) &&
	    fcc_uah > 0)
		return sysfs_emit(buf, "%d\n", fcc_uah / 1000);

	return sysfs_emit(buf, "4000\n");
}

static ssize_t oplus_battery_rm_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	int rm_uah;

#if IS_REACHABLE(CONFIG_BATTERY_BQ27XXX)
	scoped_guard(mutex, &oplus_chg_lock) {
		if (oplus_chg_chip && oplus_chg_chip->fuel_gauge) {
			union power_supply_propval val;

			if (!bq27541_read_remaining_charge(oplus_chg_chip->fuel_gauge,
							   &val) &&
			    val.intval >= 0)
				return sysfs_emit(buf, "%d\n",
						  val.intval / 1000);
		}
	}
#endif

	if (!oplus_chg_get_batt_prop(POWER_SUPPLY_PROP_CHARGE_NOW, &rm_uah) &&
	    rm_uah >= 0)
		return sysfs_emit(buf, "%d\n", rm_uah / 1000);

	return sysfs_emit(buf, "2000\n");
}

static ssize_t oplus_battery_soh_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	int fcc_uah, dcap_uah;

	if (!oplus_chg_get_batt_prop(POWER_SUPPLY_PROP_CHARGE_FULL, &fcc_uah) &&
	    !oplus_chg_get_batt_prop(POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
				     &dcap_uah) &&
	    fcc_uah > 0 && dcap_uah > 0) {
		int soh = clamp_t(int,
				  (int)div_u64((u64)fcc_uah * 100ULL,
					       (u64)dcap_uah),
				  0, 100);

		return sysfs_emit(buf, "%d\n", soh);
	}

	return sysfs_emit(buf, "100\n");
}

static ssize_t oplus_battery_cc_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	int cc;

	if (!oplus_chg_get_batt_prop(POWER_SUPPLY_PROP_CYCLE_COUNT, &cc) &&
	    cc >= 0)
		return sysfs_emit(buf, "%d\n", cc);

	return sysfs_emit(buf, "0\n");
}

static struct device_attribute oplus_batt_attr_mmi_charging_enable =
	__DEVICE_ATTR(mmi_charging_enable, 0664,
		      oplus_mmi_charging_enable_show,
		      oplus_mmi_charging_enable_store);
static struct device_attribute oplus_batt_attr_cool_down =
	__DEVICE_ATTR(cool_down, 0664, oplus_cool_down_show,
		      oplus_cool_down_store);
static struct device_attribute oplus_batt_attr_voocchg_ing =
	__DEVICE_ATTR(voocchg_ing, 0444, oplus_dash_active_show, NULL);
static struct device_attribute oplus_batt_attr_fast_charge =
	__DEVICE_ATTR(fast_charge, 0444, oplus_dash_active_show, NULL);
static struct device_attribute oplus_batt_attr_charge_technology =
	__DEVICE_ATTR(charge_technology, 0444, oplus_dash_active_show, NULL);
static struct device_attribute oplus_batt_attr_chip_soc =
	__DEVICE_ATTR(chip_soc, 0444, oplus_chip_soc_show, NULL);
static struct device_attribute oplus_batt_attr_battery_fcc =
	__DEVICE_ATTR(battery_fcc, 0444, oplus_battery_fcc_show, NULL);
static struct device_attribute oplus_batt_attr_battery_rm =
	__DEVICE_ATTR(battery_rm, 0444, oplus_battery_rm_show, NULL);
static struct device_attribute oplus_batt_attr_battery_soh =
	__DEVICE_ATTR(battery_soh, 0444, oplus_battery_soh_show, NULL);
static struct device_attribute oplus_batt_attr_battery_cc =
	__DEVICE_ATTR(battery_cc, 0444, oplus_battery_cc_show, NULL);

static struct attribute *oplus_chg_battery_attrs[] = {
	&oplus_batt_attr_mmi_charging_enable.attr,
	&oplus_batt_attr_cool_down.attr,
	&oplus_batt_attr_voocchg_ing.attr,
	&oplus_batt_attr_fast_charge.attr,
	&oplus_batt_attr_charge_technology.attr,
	&oplus_batt_attr_chip_soc.attr,
	&oplus_batt_attr_battery_fcc.attr,
	&oplus_batt_attr_battery_rm.attr,
	&oplus_batt_attr_battery_soh.attr,
	&oplus_batt_attr_battery_cc.attr,
	NULL,
};
ATTRIBUTE_GROUPS(oplus_chg_battery);

static ssize_t oplus_otg_switch_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	guard(mutex)(&oplus_chg_lock);
	if (oplus_chg_chip) {
		guard(mutex)(&oplus_chg_chip->dash_icl.lock);
		return sysfs_emit(buf, "%d\n",
				  oplus_chg_chip->otg_switch &&
				  !oplus_chg_chip->usb_therm_hot &&
				  !oplus_chg_chip->usb_therm_fault &&
				  !oplus_chg_chip->usb_therm_input_fault ? 1 : 0);
	}

	return sysfs_emit(buf, "%d\n", oplus_otg_switch ? 1 : 0);
}

static ssize_t oplus_otg_switch_store(struct device *dev,
				      struct device_attribute *attr,
				      const char *buf, size_t count)
{
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	guard(mutex)(&oplus_chg_lock);
	if (oplus_chg_chip) {
		ret = smb5_set_otg_switch(oplus_chg_chip, enable);
		if (ret)
			return ret;
	}
	oplus_otg_switch = enable;
	oplus_otg_switch_set = true;

	return count;
}

static ssize_t oplus_otg_online_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	unsigned int otg_reg = 0;
	bool online = false;

	scoped_guard(mutex, &oplus_chg_lock) {
		if (oplus_chg_chip) {
			guard(mutex)(&oplus_chg_chip->dash_icl.lock);
			if (oplus_chg_chip->otg_switch &&
			    !oplus_chg_chip->usb_therm_hot &&
			    !oplus_chg_chip->usb_therm_fault &&
			    !oplus_chg_chip->usb_therm_input_fault &&
			    !regmap_read(oplus_chg_chip->regmap,
					 oplus_chg_chip->base + SMB5_DCDC_CMD_OTG,
					 &otg_reg) &&
			    (otg_reg & SMB5_OTG_EN_BIT))
				online = true;
		}
	}

	return sysfs_emit(buf, "%d\n", online ? 1 : 0);
}

static ssize_t oplus_usb_status_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	int status = 0;

	scoped_guard(mutex, &oplus_chg_lock) {
		if (oplus_chg_chip) {
			guard(mutex)(&oplus_chg_chip->dash_icl.lock);
			if (oplus_chg_chip->usb_therm_hot)
				status = 1;
		}
	}

	return sysfs_emit(buf, "%d\n", status);
}

static struct device_attribute oplus_usb_attr_otg_switch =
	__DEVICE_ATTR(otg_switch, 0664, oplus_otg_switch_show,
		      oplus_otg_switch_store);
static struct device_attribute oplus_usb_attr_otg_online =
	__DEVICE_ATTR(otg_online, 0444, oplus_otg_online_show, NULL);
static struct device_attribute oplus_usb_attr_usb_status =
	__DEVICE_ATTR(usb_status, 0444, oplus_usb_status_show, NULL);
static struct device_attribute oplus_usb_attr_fast_chg_type =
	__DEVICE_ATTR(fast_chg_type, 0444, oplus_dash_active_show, NULL);
static struct device_attribute oplus_usb_attr_fastchg_status =
	__DEVICE_ATTR(fastchg_status, 0444, oplus_dash_active_show, NULL);

static struct attribute *oplus_chg_usb_attrs[] = {
	&oplus_usb_attr_otg_switch.attr,
	&oplus_usb_attr_otg_online.attr,
	&oplus_usb_attr_usb_status.attr,
	&oplus_usb_attr_fast_chg_type.attr,
	&oplus_usb_attr_fastchg_status.attr,
	NULL,
};
ATTRIBUTE_GROUPS(oplus_chg_usb);

static ssize_t oplus_ui_soc_decimal_read(struct file *file, char __user *buf,
					 size_t count, loff_t *ppos)
{
	char tmp[16];
	int len;

	len = scnprintf(tmp, sizeof(tmp), "%d\n",
			READ_ONCE(oplus_ui_soc_decimal));
	return simple_read_from_buffer(buf, count, ppos, tmp, len);
}

static ssize_t oplus_ui_soc_decimal_write(struct file *file,
					  const char __user *buf,
					  size_t count, loff_t *ppos)
{
	int val, ret;

	ret = kstrtoint_from_user(buf, count, 10, &val);
	if (ret)
		return ret;

	WRITE_ONCE(oplus_ui_soc_decimal, val);
	return count;
}

static const struct proc_ops oplus_ui_soc_decimal_proc_ops = {
	.proc_read = oplus_ui_soc_decimal_read,
	.proc_write = oplus_ui_soc_decimal_write,
	.proc_lseek = noop_llseek,
};

static void oplus_chg_unbind_chip(void *data)
{
	struct smb_chip *chip = data;

	guard(mutex)(&oplus_chg_lock);
	if (oplus_chg_chip == chip)
		oplus_chg_chip = NULL;
}

static int oplus_chg_bind_chip(struct smb_chip *chip)
{
	int ret;

	ret = devm_add_action_or_reset(chip->dev, oplus_chg_unbind_chip, chip);
	if (ret)
		return ret;

	guard(mutex)(&oplus_chg_lock);
	oplus_chg_chip = chip;
	if (oplus_mmi_charging_enable_set)
		smb5_set_mmi_charging_enable(chip, !!oplus_mmi_charging_enable);
	if (oplus_otg_switch_set)
		smb5_set_otg_switch(chip, oplus_otg_switch);
	if (oplus_cool_down_set)
		smb5_set_cool_down(chip, oplus_cool_down);
	return 0;
}

static int smb5_battery_changed(struct notifier_block *notifier,
				unsigned long event, void *data)
{
	struct smb_chip *chip = container_of(notifier, struct smb_chip, battery_nb);
	int present = 0;

	if (event != PSY_EVENT_PROP_CHANGED)
		return NOTIFY_DONE;
	if (data == chip->pd_supply) {
		smb5_pd_input_changed(chip);
		smb5_dash_input_changed(chip, false);
		scoped_guard(mutex, &chip->dash_icl.lock)
			smb5_update_charge_limits_locked(chip);
		smb5_kick_usb_therm_work(chip);
		return NOTIFY_OK;
	}
	if (data != chip->fuel_gauge && data != chip->chg_psy)
		return NOTIFY_DONE;

	if (data == chip->chg_psy ||
	    (!smb5_get_usb_present(chip, &present) && present))
		smb5_schedule_charge_guard(chip);
	power_supply_changed(chip->batt_psy);
	if (chip->bms_psy && data == chip->fuel_gauge)
		power_supply_changed(chip->bms_psy);
	return NOTIFY_OK;
}

static void smb5_unregister_battery_notifier(void *data)
{
	power_supply_unreg_notifier(data);
}

static int smb5_register_battery_supply(struct smb_chip *chip)
{
	struct power_supply_config config = { .drv_data = chip };
	int ret;

	if (!device_property_present(chip->dev, "qcom,fuel-gauge"))
		return 0;

	chip->fuel_gauge = devm_power_supply_get_by_reference(chip->dev,
							     "qcom,fuel-gauge");
	if (IS_ERR(chip->fuel_gauge))
		return PTR_ERR(chip->fuel_gauge);
	if (!chip->fuel_gauge)
		return -EPROBE_DEFER;
	if (chip->fuel_gauge->desc->type != POWER_SUPPLY_TYPE_BATTERY)
		return -EINVAL;

	if (!device_link_add(chip->dev, chip->fuel_gauge->dev.parent,
			     DL_FLAG_AUTOREMOVE_CONSUMER))
		return -EINVAL;

	if (chip->is_guacamole &&
	    of_device_is_compatible(dev_of_node(chip->fuel_gauge->dev.parent),
				    "ti,bq27541"))
		config.attr_grp = smb5_guacamole_battery_groups;

	chip->batt_psy = devm_power_supply_register(chip->dev, &smb5_battery_desc,
						     &config);
	if (IS_ERR(chip->batt_psy))
		return PTR_ERR(chip->batt_psy);

	if (chip->is_guacamole) {
		struct power_supply_config bms_config = {
			.drv_data = chip,
			.attr_grp = smb5_guacamole_bms_groups,
		};

		chip->bms_psy = devm_power_supply_register(chip->dev,
							   &smb5_bms_desc,
							   &bms_config);
		if (IS_ERR(chip->bms_psy))
			return PTR_ERR(chip->bms_psy);
	}

	ret = smb5_register_skin_temp_proc(chip);
	if (ret)
		return ret;

	ret = smb5_register_fg_telemetry(chip);
	if (ret)
		return ret;

#if IS_REACHABLE(CONFIG_BATTERY_BQ27XXX)
	if (config.attr_grp == smb5_guacamole_battery_groups) {
		ret = smb5_register_charge_guard(chip);
		if (ret)
			return dev_err_probe(chip->dev, ret, "battery charge protection\n");
	}
#endif

	chip->battery_nb.notifier_call = smb5_battery_changed;
	ret = power_supply_reg_notifier(&chip->battery_nb);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(chip->dev, smb5_unregister_battery_notifier,
				       &chip->battery_nb);
	if (ret)
		return ret;
	smb5_schedule_charge_guard(chip);
	return 0;
}

static int smb5_register_usb_supply(struct smb_chip *chip)
{
	const struct power_supply_desc *desc = &smb5_usb_desc;
	struct power_supply_config config = {
		.drv_data = chip,
		.fwnode = dev_fwnode(chip->dev),
	};
	struct power_supply *pd_supply = NULL;
	int ret;

	ret = smb5_find_data_controller(chip);
	if (ret)
		return ret;

	if (device_property_present(chip->dev, "power-supplies")) {
		pd_supply = devm_power_supply_get_by_reference(chip->dev,
							       "power-supplies");
		if (IS_ERR(pd_supply))
			return PTR_ERR(pd_supply);
		if (!pd_supply)
			return -EPROBE_DEFER;
		if (!device_link_add(chip->dev, pd_supply->dev.parent,
				     DL_FLAG_AUTOREMOVE_CONSUMER))
			return -EINVAL;
		chip->pd_supply = pd_supply;
	}

	if (device_property_match_string(chip->dev, "io-channel-names", "mid_voltage") >= 0) {
		chip->mid_v_chan = devm_iio_channel_get(chip->dev, "mid_voltage");
		if (IS_ERR(chip->mid_v_chan))
			return dev_err_probe(chip->dev, PTR_ERR(chip->mid_v_chan),
					     "Failed to get mid_voltage channel\n");
	}

	if (chip->is_guacamole) {
		struct power_supply_desc *legacy_desc;

		legacy_desc = devm_kmemdup(chip->dev, desc, sizeof(*desc), GFP_KERNEL);
		if (!legacy_desc)
			return -ENOMEM;
		legacy_desc->type = POWER_SUPPLY_TYPE_USB_PD;
		desc = legacy_desc;

		config.attr_grp = smb5_guacamole_usb_groups;
		config.supplied_to = smb5_guacamole_usb_consumers;
		config.num_supplicants = ARRAY_SIZE(smb5_guacamole_usb_consumers);
	}

	chip->chg_psy = devm_power_supply_register(chip->dev, desc, &config);
	if (IS_ERR(chip->chg_psy))
		return dev_err_probe(chip->dev, PTR_ERR(chip->chg_psy),
				     "Failed to register USB power supply\n");

	if (chip->is_guacamole) {
		struct power_supply_config pc_config = { .drv_data = chip };
		struct power_supply *pc_port;

		/* Phandle consumers expect the real charger first. */
		pc_port = devm_power_supply_register(chip->dev, &smb5_pc_port_desc,
						     &pc_config);
		if (IS_ERR(pc_port))
			return dev_err_probe(chip->dev, PTR_ERR(pc_port),
					     "Failed to register PC USB power supply\n");
	}

	if (pd_supply) {
		ret = power_supply_register_extension(chip->chg_psy,
						      &smb5_pd_extension,
						      pd_supply->dev.parent,
						      pd_supply);
		if (ret)
			return ret;
		ret = devm_add_action_or_reset(chip->dev, smb5_unregister_pd_extension,
					       chip->chg_psy);
		if (ret)
			return ret;
	}

	ret = devm_delayed_work_autocancel(chip->dev, &chip->dash_icl.restore_work,
					   smb5_dash_restore_work);
	if (ret)
		return ret;

	ret = devm_delayed_work_autocancel(chip->dev, &chip->pd_icl.restore_work,
					   smb5_pd_restore_work);
	if (ret)
		return ret;

	ret = smb_init_irq(chip, &chip->cable_irq, "usb-plugin", smb_handle_supply_change);
	if (ret)
		return ret;
	ret = smb_init_irq(chip, NULL, "usbin-icl-change", smb_handle_supply_change);
	if (ret)
		return ret;

	if (device_property_match_string(chip->dev, "interrupt-names",
					 "chg-state-change") >= 0) {
		ret = smb_init_irq(chip, NULL, "chg-state-change",
				   smb_handle_supply_change);
		if (ret)
			return ret;
	}
	if (device_property_match_string(chip->dev, "interrupt-names",
					 "usbin-src-change") >= 0) {
		ret = smb_init_irq(chip, NULL, "usbin-src-change",
				   smb_handle_supply_change);
		if (ret)
			return ret;
	}

	ret = devm_device_init_wakeup(chip->dev);
	if (ret)
		return ret;

	ret = devm_pm_set_wake_irq(chip->dev, chip->cable_irq);
	if (ret)
		return ret;

	return smb5_register_boot_provider(chip);
}

static int smb_probe(struct platform_device *pdev)
{
	struct power_supply_config supply_config = {};
	struct power_supply_desc *desc;
	struct smb_chip *chip;
	unsigned int charge_enable;
	unsigned int float_voltage_sel;
	int float_voltage_uv;
	int rc, irq;

	chip = devm_kzalloc(&pdev->dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->dev = &pdev->dev;
	chip->name = pdev->name;
	chip->match = device_get_match_data(chip->dev);
	if (!chip->match)
		return -ENODEV;
	mutex_init(&chip->dash_icl.lock);
	mutex_init(&chip->usb_conn_lock);
	chip->charging_enabled = true;
	chip->mmi_charging_enable = true;
	chip->otg_switch = true;
	chip->is_guacamole = of_machine_is_compatible("oneplus,guacamole");
	chip->last_fcc_raw = -1;
	chip->last_fv_raw = -1;
	chip->last_icl_raw = -1;
	chip->max_fcc_ua = SMB5_FCC_DEFAULT_MAX_UA;
	chip->max_fv_uv = SMB5_FLOAT_VOLTAGE_DEFAULT_UV;
	chip->usb_conn_fcc_ua = UINT_MAX;
	chip->therm.band = SMB5_THERM_OPTIMAL;
	chip->therm.vbat_stage = SMB5_VBAT_STAGE_PEAK;
	chip->therm.fcc_ua = SMB5_FCC_BOOT_SAFE_UA;
	chip->therm.fv_uv = SMB5_FLOAT_VOLTAGE_DEFAULT_UV;
	chip->therm.vbat_uv = 3900000;
	chip->fastchg_thd = SMB5_SKIN_FASTCHG_THD_DEFAULT;
	chip->fastchg_lcdoff_thd = SMB5_SKIN_FASTCHG_LCDOFF_THD_DEFAULT;
	chip->norchg_thd = SMB5_SKIN_NORCHG_THD_DEFAULT;
	chip->norchg_lcdoff_thd = SMB5_SKIN_NORCHG_LCDOFF_THD_DEFAULT;

	chip->regmap = dev_get_regmap(pdev->dev.parent, NULL);
	if (!chip->regmap)
		return dev_err_probe(chip->dev, -ENODEV,
				     "failed to locate the regmap\n");

	rc = device_property_read_u32(chip->dev, "reg", &chip->base);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc,
				     "Couldn't read base address\n");

	chip->usb_in_v_chan = devm_iio_channel_get(chip->dev, "usbin_v");
	if (IS_ERR(chip->usb_in_v_chan))
		return dev_err_probe(chip->dev, PTR_ERR(chip->usb_in_v_chan),
				     "Couldn't get usbin_v IIO channel\n");

	chip->usb_in_i_chan = devm_iio_channel_get(chip->dev, "usbin_i");
	if (IS_ERR(chip->usb_in_i_chan)) {
		return dev_err_probe(chip->dev, PTR_ERR(chip->usb_in_i_chan),
				     "Couldn't get usbin_i IIO channel\n");
	}

	if (chip->match->monitor_input) {
		if (chip->is_guacamole) {
			chip->usb_vbus_cutoff = devm_gpiod_get_optional(chip->dev, "usb-vbus-cutoff",
								      GPIOD_OUT_LOW);
			if (IS_ERR(chip->usb_vbus_cutoff))
				return dev_err_probe(chip->dev, PTR_ERR(chip->usb_vbus_cutoff),
						     "Failed to get VBUS cutoff GPIO\n");

			rc = regmap_update_bits(chip->regmap,
						chip->base + USBIN_OPTIONS_1_CFG,
						HVDCP_EN_BIT | HVDCP_AUTH_ALG_EN_CFG_BIT |
						HVDCP_AUTONOMOUS_MODE_EN_CFG_BIT |
						AUTO_SRC_DETECT_BIT,
						AUTO_SRC_DETECT_BIT);
			if (rc)
				return dev_err_probe(chip->dev, rc,
						     "Failed to configure USB source detection\n");

			/* IRQs and sysfs can queue work while probing. */
			INIT_DELAYED_WORK(&chip->usb_therm_work, smb5_usb_therm_work);
			disable_delayed_work(&chip->usb_therm_work);
		}
		if (smb5_factory_input_suspended(chip)) {
			rc = smb5_pd_suspend_input(chip, true);
			if (rc)
				return dev_err_probe(chip->dev, rc,
						     "Failed to suspend factory USB input\n");
		}
		rc = smb5_register_usb_supply(chip);
		if (rc)
			return rc;
		rc = smb5_register_battery_supply(chip);
		if (rc)
			return rc;
		if (chip->pd_supply && chip->is_guacamole) {
			INIT_DELAYED_WORK(&chip->pd_icl.pps_work, smb5_pps_work);
			rc = devm_tcpm_register_sink_contract_ops(chip->dev,
								  chip->pd_supply,
								  &smb5_pd_contract_ops,
								  chip);
			if (rc)
				return dev_err_probe(chip->dev, rc,
						     "Failed to attach the USB PD input controller\n");
			rc = devm_add_action_or_reset(chip->dev,
						      smb5_disable_delayed_work,
						      &chip->pd_icl.pps_work);
			if (rc)
				return rc;
		}
		scoped_guard(mutex, &chip->dash_icl.lock)
			smb5_update_charge_limits_locked(chip);
		if (chip->is_guacamole) {
			rc = devm_add_action(chip->dev, smb5_disable_delayed_work,
					     &chip->usb_therm_work);
			if (rc)
				return rc;
			enable_delayed_work(&chip->usb_therm_work);
			rc = oplus_chg_bind_chip(chip);
			if (rc)
				return rc;
			smb5_kick_usb_therm_work(chip);
		} else {
			rc = oplus_chg_bind_chip(chip);
			if (rc)
				return rc;
		}
		return 0;
	}

	rc = regmap_read(chip->regmap, chip->base + CHARGING_ENABLE_CMD,
			 &charge_enable);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc,
				     "Couldn't read charging state\n");

	chip->initial_charge_enable = charge_enable & CHARGING_ENABLE_CMD_BIT;
	rc = devm_add_action_or_reset(chip->dev, smb_restore_charge_enable, chip);
	if (rc)
		return dev_err_probe(chip->dev, rc,
				     "Couldn't register charging state rollback\n");

	rc = smb_init_hw(chip);
	if (rc < 0)
		return rc;

	supply_config.drv_data = chip;
	supply_config.fwnode = dev_fwnode(&pdev->dev);

	desc = devm_kzalloc(chip->dev, sizeof(smb_psy_desc), GFP_KERNEL);
	if (!desc)
		return -ENOMEM;
	memcpy(desc, &smb_psy_desc, sizeof(smb_psy_desc));
	desc->name =
		devm_kasprintf(chip->dev, GFP_KERNEL, "%s-charger",
			       chip->match->name);
	if (!desc->name)
		return -ENOMEM;

	chip->chg_psy =
		devm_power_supply_register(chip->dev, desc, &supply_config);
	if (IS_ERR(chip->chg_psy))
		return dev_err_probe(chip->dev, PTR_ERR(chip->chg_psy),
				     "failed to register power supply\n");

	rc = power_supply_get_battery_info(chip->chg_psy, &chip->batt_info);
	if (rc)
		return dev_err_probe(chip->dev, rc,
				     "Failed to get battery info\n");

	rc = devm_delayed_work_autocancel(chip->dev, &chip->status_change_work,
					  smb_status_change_work);
	if (rc)
		return dev_err_probe(chip->dev, rc,
				     "Failed to init status change work\n");

	if (power_supply_battery_info_has_prop(chip->batt_info,
					       POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX)) {
		float_voltage_uv =
			chip->batt_info->constant_charge_voltage_max_uv;
	} else if (power_supply_battery_info_has_prop(chip->batt_info,
					      POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN)) {
		float_voltage_uv = chip->batt_info->voltage_max_design_uv;
	} else {
		dev_warn(chip->dev, "No battery float voltage; preserving hardware setting\n");
		goto skip_float_voltage;
	}

	if (float_voltage_uv < SMB2_FLOAT_VOLTAGE_MIN_UV ||
	    float_voltage_uv > SMB2_FLOAT_VOLTAGE_MAX_UV)
		return dev_err_probe(chip->dev, -EINVAL,
				     "float voltage %d uV outside %d-%d uV\n",
				     float_voltage_uv,
				     SMB2_FLOAT_VOLTAGE_MIN_UV,
				     SMB2_FLOAT_VOLTAGE_MAX_UV);

	float_voltage_sel =
		(float_voltage_uv - SMB2_FLOAT_VOLTAGE_MIN_UV) /
		SMB2_FLOAT_VOLTAGE_STEP_UV;
	rc = regmap_update_bits(chip->regmap, chip->base + FLOAT_VOLTAGE_CFG,
				FLOAT_VOLTAGE_SETTING_MASK, float_voltage_sel);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc, "Couldn't set vbat max\n");

skip_float_voltage:
	rc = smb_init_irq(chip, &irq, "bat-ov", smb_handle_batt_overvoltage);
	if (rc < 0)
		return rc;

	rc = smb_init_irq(chip, &chip->cable_irq, "usb-plugin",
			   smb_handle_usb_plugin);
	if (rc < 0)
		return rc;

	rc = smb_init_irq(chip, &irq, "usbin-icl-change",
			   smb_handle_supply_change);
	if (rc < 0)
		return rc;
	rc = smb_init_irq(chip, &irq, "wdog-bark", smb_handle_wdog_bark);
	if (rc < 0)
		return rc;

	devm_device_init_wakeup(chip->dev);

	rc = devm_pm_set_wake_irq(chip->dev, chip->cable_irq);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc, "Couldn't set wake irq\n");

	devm_remove_action(chip->dev, smb_restore_charge_enable, chip);

	platform_set_drvdata(pdev, chip);

	/* Initialise charger state */
	schedule_delayed_work(&chip->status_change_work, 0);

	return 0;
}

static const struct smb_match_data pmi8998_match_data = {
	.name = "pmi8998",
	.power_path_status = POWER_PATH_STATUS,
	.icl_status = ICL_STATUS,
	.icl_step_ua = CURRENT_SCALE_FACTOR,
};

static const struct smb_match_data pm660_match_data = {
	.name = "pm660",
	.power_path_status = POWER_PATH_STATUS,
	.icl_status = ICL_STATUS,
	.icl_step_ua = CURRENT_SCALE_FACTOR,
};

static const struct smb_match_data pm8150b_match_data = {
	.power_path_status = SMB5_POWER_PATH_STATUS,
	.icl_status = SMB5_AICL_ICL_STATUS,
	.icl_step_ua = SMB5_ICL_STEP_UA,
	.monitor_input = true,
};

static const struct of_device_id smb_match_id_table[] = {
	{ .compatible = "qcom,pmi8998-charger", .data = &pmi8998_match_data },
	{ .compatible = "qcom,pm660-charger", .data = &pm660_match_data },
	{ .compatible = "qcom,pm8150b-charger", .data = &pm8150b_match_data },
	{ .compatible = "" },
};
MODULE_DEVICE_TABLE(of, smb_match_id_table);

static struct platform_driver qcom_spmi_smb = {
	.probe = smb_probe,
	.driver = {
		.name = "qcom-smbx-charger",
		.of_match_table = smb_match_id_table,
		},
};

static int __init smb_module_init(void)
{
	int ret;

	ret = class_register(&oplus_chg_class);
	if (ret)
		return ret;

	oplus_chg_batt_dev = device_create_with_groups(&oplus_chg_class, NULL,
						       MKDEV(0, 0), NULL,
						       oplus_chg_battery_groups,
						       "battery");
	if (IS_ERR(oplus_chg_batt_dev)) {
		ret = PTR_ERR(oplus_chg_batt_dev);
		oplus_chg_batt_dev = NULL;
		goto err_class;
	}

	oplus_chg_usb_dev = device_create_with_groups(&oplus_chg_class, NULL,
						      MKDEV(0, 0), NULL,
						      oplus_chg_usb_groups,
						      "usb");
	if (IS_ERR(oplus_chg_usb_dev)) {
		ret = PTR_ERR(oplus_chg_usb_dev);
		oplus_chg_usb_dev = NULL;
		goto err_batt_dev;
	}

	if (IS_ENABLED(CONFIG_PROC_FS)) {
		oplus_ui_soc_decimal_entry =
			proc_create("ui_soc_decimal", 0664, NULL,
				    &oplus_ui_soc_decimal_proc_ops);
		if (!oplus_ui_soc_decimal_entry) {
			ret = -ENOMEM;
			goto err_usb_dev;
		}
	}

	ret = platform_driver_register(&qcom_spmi_smb);
	if (ret)
		goto err_proc;

	return 0;

err_proc:
	proc_remove(oplus_ui_soc_decimal_entry);
	oplus_ui_soc_decimal_entry = NULL;
err_usb_dev:
	device_unregister(oplus_chg_usb_dev);
	oplus_chg_usb_dev = NULL;
err_batt_dev:
	device_unregister(oplus_chg_batt_dev);
	oplus_chg_batt_dev = NULL;
err_class:
	class_unregister(&oplus_chg_class);
	return ret;
}

static void __exit smb_module_exit(void)
{
	platform_driver_unregister(&qcom_spmi_smb);
	proc_remove(oplus_ui_soc_decimal_entry);
	oplus_ui_soc_decimal_entry = NULL;
	device_unregister(oplus_chg_usb_dev);
	oplus_chg_usb_dev = NULL;
	device_unregister(oplus_chg_batt_dev);
	oplus_chg_batt_dev = NULL;
	class_unregister(&oplus_chg_class);
}

module_init(smb_module_init);
module_exit(smb_module_exit);

MODULE_AUTHOR("Casey Connolly <casey.connolly@linaro.org>");
MODULE_DESCRIPTION("Qualcomm SMB2 and SMB5 Charger Driver");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("IIO_CONSUMER");
