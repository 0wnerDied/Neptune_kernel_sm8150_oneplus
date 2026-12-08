/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _QCOM_SMB5_CHARGE_H
#define _QCOM_SMB5_CHARGE_H

#include <linux/array_size.h>
#include <linux/fixp-arith.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/types.h>
#include <linux/usb/pd.h>
#include <linux/win_minmax.h>

#define SMB5_ICL_STEP_UA			50000
#define SMB5_FCC_STEP_UA			50000
#define SMB5_FCC_DEFAULT_MAX_UA			3000000
#define SMB5_FLOAT_VOLTAGE_MIN_UV		3600000
#define SMB5_FLOAT_VOLTAGE_STEP_UV		10000
#define SMB5_FLOAT_VOLTAGE_DEFAULT_UV		4390000
#define SMB5_CELL_HYST_UV			40000

struct smb5_temp_point {
	u32 temp_mc;
	u32 fcc_ua;
	u32 taper_ua;
	u32 fv_uv;
	u32 panel_ua;
};

struct smb5_cell_step {
	u32 voltage_uv;
	u32 fcc_ua;
};

struct smb5_charge_curve {
	struct smb5_temp_point points[16];
	struct smb5_cell_step steps[3];
	unsigned int count;
};

static inline bool smb5_valid_curve(const struct smb5_charge_curve *curve)
{
	unsigned int i;

	if (curve->count < 2 || curve->count > ARRAY_SIZE(curve->points))
		return false;

	for (i = 0; i < curve->count; i++) {
		const struct smb5_temp_point *p = &curve->points[i];

		if (p->temp_mc > 50000 || p->temp_mc % 100 ||
		    (i && p->temp_mc <= p[-1].temp_mc) ||
		    !p->taper_ua || p->taper_ua > p->fcc_ua ||
		    p->fcc_ua > SMB5_FCC_DEFAULT_MAX_UA ||
		    p->fcc_ua % SMB5_FCC_STEP_UA || p->taper_ua % SMB5_FCC_STEP_UA ||
		    p->fv_uv < SMB5_FLOAT_VOLTAGE_MIN_UV ||
		    p->fv_uv > SMB5_FLOAT_VOLTAGE_DEFAULT_UV ||
		    p->fv_uv % SMB5_FLOAT_VOLTAGE_STEP_UV ||
		    p->panel_ua < 500000 || p->panel_ua > 3000000 ||
		    p->panel_ua % SMB5_ICL_STEP_UA)
			return false;
	}

	for (i = 0; i < ARRAY_SIZE(curve->steps); i++) {
		const struct smb5_cell_step *s = &curve->steps[i];

		if (s->voltage_uv < SMB5_FLOAT_VOLTAGE_MIN_UV ||
		    s->voltage_uv > SMB5_FLOAT_VOLTAGE_DEFAULT_UV ||
		    !s->fcc_ua || s->fcc_ua > SMB5_FCC_DEFAULT_MAX_UA ||
		    s->fcc_ua % SMB5_FCC_STEP_UA ||
		    (i && (s->voltage_uv <= s[-1].voltage_uv || s->fcc_ua > s[-1].fcc_ua)))
			return false;
	}

	return true;
}

/* Cross a rising cell voltage threshold immediately. Allow for load sag on return. */
static inline unsigned int smb5_charge_stage(const struct smb5_charge_curve *curve,
					     unsigned int stage, unsigned int uv)
{
	while (stage < ARRAY_SIZE(curve->steps) && uv >= curve->steps[stage].voltage_uv)
		stage++;
	while (stage && uv < curve->steps[stage - 1].voltage_uv - SMB5_CELL_HYST_UV)
		stage--;
	return stage;
}

struct smb5_setpoint {
	u32 fcc_ua;
	u32 fv_uv;
	u32 panel_ua;
};

/* A validated 0..500 deci-Celsius span keeps the signed products in range. */
static inline struct smb5_setpoint
smb5_interpolate_charge(const struct smb5_charge_curve *curve, int decic, unsigned int stage)
{
	const struct smb5_temp_point *lo, *hi;
	struct smb5_setpoint result = {};
	unsigned int i;
	int t0, t1;

	if (decic < (int)curve->points[0].temp_mc / 100 ||
	    decic >= curve->points[curve->count - 1].temp_mc / 100)
		return result;

	for (i = 1; i < curve->count - 1 && decic >= curve->points[i].temp_mc / 100; i++)
		;

	lo = &curve->points[i - 1];
	hi = &curve->points[i];
	t0 = lo->temp_mc / 100;
	t1 = hi->temp_mc / 100;
	result.fcc_ua = fixp_linear_interpolate(t0, stage ? lo->taper_ua : lo->fcc_ua,
						t1, stage ? hi->taper_ua : hi->fcc_ua, decic);
	if (stage)
		result.fcc_ua = min(result.fcc_ua, curve->steps[stage - 1].fcc_ua);

	result.fv_uv = fixp_linear_interpolate(t0, lo->fv_uv, t1, hi->fv_uv, decic);
	result.panel_ua = fixp_linear_interpolate(t0, lo->panel_ua, t1, hi->panel_ua, decic);
	result.fcc_ua = rounddown(result.fcc_ua, SMB5_FCC_STEP_UA);
	result.fv_uv = rounddown(result.fv_uv, SMB5_FLOAT_VOLTAGE_STEP_UV);
	result.panel_ua = rounddown(result.panel_ua, SMB5_ICL_STEP_UA);
	return result;
}

#define SMB5_PPS_MIN_MV			4800
#define SMB5_PD_MAX_MV			5000
#define SMB5_PD_MAX_MA			3000

/* Leave 12% for conversion losses and add the observed cable drop. */
static inline unsigned int smb5_pps_target_mv(unsigned int vbat_uv, unsigned int fcc_ua,
					      unsigned int input_ua, unsigned int requested_mv,
					      unsigned int vbus_uv)
{
	unsigned int vbat_mv = vbat_uv / 1000, ma = input_ua / 1000;
	unsigned int drop = requested_mv - min(requested_mv, vbus_uv / 1000);
	unsigned int mv;

	if (ma < 2000 || ma > SMB5_PD_MAX_MA || vbat_mv > SMB5_PD_MAX_MV ||
	    fcc_ua > SMB5_FCC_DEFAULT_MAX_UA || requested_mv < SMB5_PPS_MIN_MV ||
	    requested_mv > SMB5_PD_MAX_MV)
		return SMB5_PD_MAX_MV;

	mv = DIV_ROUND_UP(vbat_mv * (fcc_ua / 1000) * 112, ma * 100);
	mv = max3(mv, vbat_mv + 600, 4500U) + drop;
	mv = clamp(roundup(mv, RDO_PROG_VOLT_MV_STEP), SMB5_PPS_MIN_MV, SMB5_PD_MAX_MV);
	if (mv >= requested_mv)
		return mv;
	if (requested_mv - mv < 2 * RDO_PROG_VOLT_MV_STEP)
		return requested_mv;
	return max(mv, requested_mv - 100);
}

#define SMB5_USB_CONN_DERATE_START_MC	45000
#define SMB5_USB_CONN_DERATE_END_MC	56000
#define SMB5_USB_CONN_DERATE_HYST_MC	2000
#define SMB5_USB_CONN_RECOVER_MC	45000
#define SMB5_USB_CONN_HOT_MC		57000
#define SMB5_USB_CONN_EMERGENCY_MC	60000
#define SMB5_USB_RISE_MC		3000
#define SMB5_USB_RISE_WINDOW_MS		1500

struct smb5_connector_history {
	struct minmax low;
	int base_mc;
	bool valid;
};

static inline bool smb5_connector_rising(struct smb5_connector_history *hist, int mc, s64 ms)
{
	/* Offset the calibrated range for the unsigned window tracker. */
	u32 sample = mc + 40000;

	if (!hist->valid) {
		minmax_reset(&hist->low, ms, sample);
		hist->valid = true;
	}
	hist->base_mc = (int)minmax_running_min(&hist->low, SMB5_USB_RISE_WINDOW_MS,
						ms, sample) - 40000;
	return mc - hist->base_mc >= SMB5_USB_RISE_MC;
}

static inline unsigned int smb5_connector_limit(int mc, int start_mc,
						unsigned int max_ua, unsigned int last_ua)
{
	unsigned int ma;

	if (mc < start_mc - SMB5_USB_CONN_DERATE_HYST_MC)
		return UINT_MAX;
	if (mc < start_mc)
		return last_ua;

	ma = fixp_linear_interpolate(start_mc, max_ua / 1000, SMB5_USB_CONN_DERATE_END_MC,
				     500, min(mc, SMB5_USB_CONN_DERATE_END_MC));
	return rounddown(ma * 1000, SMB5_ICL_STEP_UA);
}

#endif
