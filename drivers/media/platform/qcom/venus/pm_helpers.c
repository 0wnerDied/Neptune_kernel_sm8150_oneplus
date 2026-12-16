// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2019 Linaro Ltd.
 *
 * Author: Stanimir Varbanov <stanimir.varbanov@linaro.org>
 */
#include <linux/clk.h>
#include <linux/interconnect.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/pm_domain.h>
#include <linux/pm_opp.h>
#include <linux/pm_runtime.h>
#include <linux/reset.h>
#include <linux/soc/qcom/llcc-qcom.h>
#include <linux/types.h>
#include <media/v4l2-mem2mem.h>

#include "core.h"
#include "hfi_parser.h"
#include "hfi_venus_io.h"
#include "pm_helpers.h"
#include "hfi_platform.h"

static int core_clks_get(struct venus_core *core)
{
	const struct venus_resources *res = core->res;
	struct device *dev = core->dev;
	unsigned int i;

	for (i = 0; i < res->clks_num; i++) {
		core->clks[i] = devm_clk_get(dev, res->clks[i]);
		if (IS_ERR(core->clks[i]))
			return PTR_ERR(core->clks[i]);
	}

	return 0;
}

static int core_clks_enable(struct venus_core *core)
{
	const struct freq_tbl *freq_tbl = core->res->freq_tbl;
	unsigned int freq_tbl_size = core->res->freq_tbl_size;
	const struct venus_resources *res = core->res;
	struct device *dev = core->dev;
	unsigned long freq = 0;
	struct dev_pm_opp *opp;
	unsigned int i;
	int ret;

	opp = dev_pm_opp_find_freq_ceil(dev, &freq);
	if (IS_ERR(opp)) {
		if (!freq_tbl)
			return -ENODEV;
		freq = freq_tbl[freq_tbl_size - 1].freq;
	} else {
		dev_pm_opp_put(opp);
	}

	for (i = 0; i < res->clks_num; i++) {
		if (IS_V6(core) || (IS_V4(core) && is_lite(core))) {
			ret = clk_set_rate(core->clks[i], freq);
			if (ret)
				goto err;
		}

		ret = clk_prepare_enable(core->clks[i]);
		if (ret)
			goto err;
	}

	return 0;
err:
	while (i--)
		clk_disable_unprepare(core->clks[i]);

	return ret;
}

static void core_clks_disable(struct venus_core *core)
{
	const struct venus_resources *res = core->res;
	unsigned int i = res->clks_num;

	while (i--)
		clk_disable_unprepare(core->clks[i]);
}

static int core_clks_set_rate(struct venus_core *core, unsigned long freq)
{
	const struct venus_resources *res = core->res;
	int ret, i;

	ret = dev_pm_opp_set_rate(core->dev, freq);
	if (ret || IS_IRIS1(core))
		return ret;

	if (!res->vcodec_clks_num)
		goto set_rates;

	for (i = 0; i < res->vcodec_clks_num; i++) {
		ret = clk_set_rate(core->vcodec_clks[i], freq);
		if (ret)
			return ret;
	}

set_rates:
	ret = clk_set_rate(core->vcodec0_clks[0], freq);
	if (ret)
		return ret;

	ret = clk_set_rate(core->vcodec1_clks[0], freq);
	if (ret)
		return ret;

	return 0;
}

static int vcodec_clks_get(struct venus_core *core, struct device *dev,
			   struct clk **clks, const char * const *id)
{
	const struct venus_resources *res = core->res;
	unsigned int i;

	for (i = 0; i < res->vcodec_clks_num; i++) {
		if (!id[i])
			continue;
		clks[i] = devm_clk_get(dev, id[i]);
		if (IS_ERR(clks[i]))
			return PTR_ERR(clks[i]);
	}

	return 0;
}

static int vcodec_clks_enable(struct venus_core *core, struct clk **clks)
{
	const struct venus_resources *res = core->res;
	unsigned int i;
	int ret;

	for (i = 0; i < res->vcodec_clks_num; i++) {
		ret = clk_prepare_enable(clks[i]);
		if (ret)
			goto err;
	}

	return 0;
err:
	while (i--)
		clk_disable_unprepare(clks[i]);

	return ret;
}

static void vcodec_clks_disable(struct venus_core *core, struct clk **clks)
{
	const struct venus_resources *res = core->res;
	unsigned int i = res->vcodec_clks_num;

	while (i--)
		clk_disable_unprepare(clks[i]);
}

static u32 load_per_instance(struct venus_inst *inst)
{
	u32 mbs, fps;

	if (!inst || !(inst->state >= INST_INIT && inst->state < INST_STOP))
		return 0;

	mbs = (ALIGN(inst->width, 16) / 16) * (ALIGN(inst->height, 16) / 16);
	fps = inst->fps;
	if (inst->msm_operating_rate && inst->msm_operating_rate != INT_MAX)
		fps = max(fps, min_t(u32, inst->msm_operating_rate >> 16, VENUS_MAX_FPS));

	return mbs * fps;
}

static u32 load_per_type(struct venus_core *core, u32 session_type)
{
	struct venus_inst *inst = NULL;
	u32 mbs_per_sec = 0;

	list_for_each_entry(inst, &core->instances, list) {
		if (inst->session_type != session_type)
			continue;

		mbs_per_sec += load_per_instance(inst);
	}

	return mbs_per_sec;
}

static void mbs_to_bw(struct venus_inst *inst, u32 mbs, u32 *avg, u32 *peak)
{
	const struct venus_resources *res = inst->core->res;
	const struct bw_tbl *bw_tbl;
	unsigned int num_rows, i;

	*avg = 0;
	*peak = 0;

	if (mbs == 0)
		return;

	if (inst->session_type == VIDC_SESSION_TYPE_ENC) {
		num_rows = res->bw_tbl_enc_size;
		bw_tbl = res->bw_tbl_enc;
	} else if (inst->session_type == VIDC_SESSION_TYPE_DEC) {
		num_rows = res->bw_tbl_dec_size;
		bw_tbl = res->bw_tbl_dec;
	} else {
		return;
	}

	if (!bw_tbl || num_rows == 0)
		return;

	for (i = 0; i < num_rows; i++) {
		if (i != 0 && mbs > bw_tbl[i].mbs_per_sec)
			break;

		if (inst->dpb_fmt & HFI_COLOR_FORMAT_10_BIT_BASE) {
			*avg = bw_tbl[i].avg_10bit;
			*peak = bw_tbl[i].peak_10bit;
		} else {
			*avg = bw_tbl[i].avg;
			*peak = bw_tbl[i].peak;
		}
	}
}

static int load_scale_bw(struct venus_core *core)
{
	struct venus_inst *inst = NULL;
	u32 mbs_per_sec, avg, peak, total_avg = 0, total_peak = 0;

	list_for_each_entry(inst, &core->instances, list) {
		mbs_per_sec = load_per_instance(inst);
		mbs_to_bw(inst, mbs_per_sec, &avg, &peak);
		total_avg += avg;
		total_peak += peak;
	}

	/*
	 * keep minimum bandwidth vote for "video-mem" path,
	 * so that clks can be disabled during vdec_session_release().
	 * Actual bandwidth drop will be done during device supend
	 * so that device can power down without any warnings.
	 */

	if (!total_avg && !total_peak)
		total_avg = kbps_to_icc(1000);

	dev_dbg(core->dev, VDBGL "total: avg_bw: %u, peak_bw: %u\n",
		total_avg, total_peak);

	return icc_set_bw(core->video_path, total_avg, total_peak);
}

static int load_scale_v1(struct venus_inst *inst)
{
	struct venus_core *core = inst->core;
	const struct freq_tbl *table = core->res->freq_tbl;
	unsigned int num_rows = core->res->freq_tbl_size;
	unsigned long freq = table[0].freq;
	struct device *dev = core->dev;
	u32 mbs_per_sec;
	unsigned int i;
	int ret = 0;

	mutex_lock(&core->lock);
	mbs_per_sec = load_per_type(core, VIDC_SESSION_TYPE_ENC) +
		      load_per_type(core, VIDC_SESSION_TYPE_DEC);

	if (mbs_per_sec > core->res->max_load)
		dev_warn(dev, "HW is overloaded, needed: %d max: %d\n",
			 mbs_per_sec, core->res->max_load);

	if (!mbs_per_sec && num_rows > 1) {
		freq = table[num_rows - 1].freq;
		goto set_freq;
	}

	for (i = 0; i < num_rows; i++) {
		if (mbs_per_sec > table[i].load)
			break;
		freq = table[i].freq;
	}

set_freq:

	ret = core_clks_set_rate(core, freq);
	if (ret) {
		dev_err(dev, "failed to set clock rate %lu (%d)\n",
			freq, ret);
		goto exit;
	}

	ret = load_scale_bw(core);
	if (ret) {
		dev_err(dev, "failed to set bandwidth (%d)\n",
			ret);
		goto exit;
	}

exit:
	mutex_unlock(&core->lock);
	return ret;
}

static int vcodec_domains_get_v1(struct venus_core *core)
{
	struct device *dev = core->dev;
	const struct venus_resources *res = core->res;
	const struct dev_pm_domain_attach_data vcodec_data = {
		.pd_names = res->vcodec_pmdomains,
		.num_pd_names = res->vcodec_pmdomains_num,
		.pd_flags = PD_FLAG_NO_DEV_LINK,
	};

	if (!res->vcodec_pmdomains)
		return 0;

	return devm_pm_domain_attach_list(dev, &vcodec_data,
					  &core->pmdomains);
}

static int core_get_v1(struct venus_core *core)
{
	const struct venus_resources *res = core->res;
	struct device *dev = core->dev;
	int ret;

	ret = vcodec_domains_get_v1(core);
	if (ret < 0)
		return ret;

	ret = core_clks_get(core);
	if (ret)
		return ret;

	ret = devm_pm_opp_set_clkname(core->dev, "core");
	if (ret)
		return ret;

	if (!res->vcodec_pmdomains)
		return 0;

	ret = vcodec_clks_get(core, dev, core->vcodec_clks,
			      res->vcodec_clks);
	if (ret)
		return ret;

	return 0;
}

static int vcodec_domains_enable(struct venus_core *core)
{
	const struct venus_resources *res = core->res;
	struct device *pd_dev;
	int i = 0, ret;

	if (!res->vcodec_pmdomains)
		return 0;

	for (; i < res->vcodec_pmdomains_num; i++) {
		pd_dev = core->pmdomains->pd_devs[i];
		ret = pm_runtime_resume_and_get(pd_dev);
		if (ret)
			goto err;
	}

	return 0;
err:
	while (i--) {
		pd_dev = core->pmdomains->pd_devs[i];
		pm_runtime_put_sync(pd_dev);
	}
	return ret;
}

static void vcodec_domains_disable(struct venus_core *core)
{
	const struct venus_resources *res = core->res;
	struct device *pd_dev;
	int i = res->vcodec_pmdomains_num;

	if (!res->vcodec_pmdomains)
		return;

	while (i--) {
		pd_dev = core->pmdomains->pd_devs[i];
		pm_runtime_put_sync(pd_dev);
	}
}

static int vcodec_domains_set_hw(struct venus_core *core, bool is_hw)
{
	const struct venus_resources *res = core->res;
	struct device *pd_dev;
	int i = 0, ret;

	for (; i < res->vcodec_pmdomains_num; i++) {
		pd_dev = core->pmdomains->pd_devs[i];
		ret = dev_pm_genpd_set_hwmode(pd_dev, is_hw);
		if (ret && ret != -EOPNOTSUPP)
			goto err;
	}

	return 0;
err:
	while (i--) {
		pd_dev = core->pmdomains->pd_devs[i];
		dev_pm_genpd_set_hwmode(pd_dev, !is_hw);
	}
	return ret;
}

static void core_put_v1(struct venus_core *core)
{
}

static int core_power_v1(struct venus_core *core, int on)
{
	int ret = 0;

	if (on == POWER_ON) {
		ret = vcodec_domains_enable(core);
		if (ret)
			return ret;

		ret = core_clks_enable(core);
		if (ret)
			goto fail_pmdomains;

		if (!core->res->vcodec_pmdomains)
			return 0;

		ret = vcodec_clks_enable(core, core->vcodec_clks);
		if (ret)
			goto fail_core_clks;

		ret = vcodec_domains_set_hw(core, true);
		if (ret)
			goto fail_vcodec_clks;

	} else {
		if (core->res->vcodec_pmdomains) {
			vcodec_domains_set_hw(core, false);
			vcodec_clks_disable(core, core->vcodec_clks);
		}
		core_clks_disable(core);
		vcodec_domains_disable(core);
	}

	return 0;

fail_vcodec_clks:
	vcodec_clks_disable(core, core->vcodec_clks);
fail_core_clks:
	core_clks_disable(core);
fail_pmdomains:
	vcodec_domains_disable(core);
	return ret;
}

static const struct venus_pm_ops pm_ops_v1 = {
	.core_get = core_get_v1,
	.core_put = core_put_v1,
	.core_power = core_power_v1,
	.load_scale = load_scale_v1,
};

static void
vcodec_control_v3(struct venus_core *core, u32 session_type, bool enable)
{
	void __iomem *ctrl;

	if (session_type == VIDC_SESSION_TYPE_DEC)
		ctrl = core->wrapper_base + WRAPPER_VDEC_VCODEC_POWER_CONTROL;
	else
		ctrl = core->wrapper_base + WRAPPER_VENC_VCODEC_POWER_CONTROL;

	if (enable)
		writel(0, ctrl);
	else
		writel(1, ctrl);
}

static int vdec_get_v3(struct device *dev)
{
	struct venus_core *core = dev_get_drvdata(dev);

	return vcodec_clks_get(core, dev, core->vcodec0_clks,
			       core->res->vcodec0_clks);
}

static int vdec_power_v3(struct device *dev, int on)
{
	struct venus_core *core = dev_get_drvdata(dev);
	int ret = 0;

	vcodec_control_v3(core, VIDC_SESSION_TYPE_DEC, true);

	if (on == POWER_ON)
		ret = vcodec_clks_enable(core, core->vcodec0_clks);
	else
		vcodec_clks_disable(core, core->vcodec0_clks);

	vcodec_control_v3(core, VIDC_SESSION_TYPE_DEC, false);

	return ret;
}

static int venc_get_v3(struct device *dev)
{
	struct venus_core *core = dev_get_drvdata(dev);

	return vcodec_clks_get(core, dev, core->vcodec1_clks,
			       core->res->vcodec1_clks);
}

static int venc_power_v3(struct device *dev, int on)
{
	struct venus_core *core = dev_get_drvdata(dev);
	int ret = 0;

	vcodec_control_v3(core, VIDC_SESSION_TYPE_ENC, true);

	if (on == POWER_ON)
		ret = vcodec_clks_enable(core, core->vcodec1_clks);
	else
		vcodec_clks_disable(core, core->vcodec1_clks);

	vcodec_control_v3(core, VIDC_SESSION_TYPE_ENC, false);

	return ret;
}

static const struct venus_pm_ops pm_ops_v3 = {
	.core_get = core_get_v1,
	.core_put = core_put_v1,
	.core_power = core_power_v1,
	.vdec_get = vdec_get_v3,
	.vdec_power = vdec_power_v3,
	.venc_get = venc_get_v3,
	.venc_power = venc_power_v3,
	.load_scale = load_scale_v1,
};

static int vcodec_control_v4(struct venus_core *core, u32 coreid, bool enable)
{
	void __iomem *ctrl, *stat;
	u32 val;
	int ret;

	ret = dev_pm_genpd_set_hwmode(core->pmdomains->pd_devs[coreid], !enable);
	if (ret == -EOPNOTSUPP) {
		core->hwmode_dev = false;
		goto legacy;
	}

	core->hwmode_dev = true;
	return ret;

legacy:
	if (coreid == VIDC_CORE_ID_1) {
		ctrl = core->wrapper_base + WRAPPER_VCODEC0_MMCC_POWER_CONTROL;
		stat = core->wrapper_base + WRAPPER_VCODEC0_MMCC_POWER_STATUS;
	} else {
		ctrl = core->wrapper_base + WRAPPER_VCODEC1_MMCC_POWER_CONTROL;
		stat = core->wrapper_base + WRAPPER_VCODEC1_MMCC_POWER_STATUS;
	}

	if (enable) {
		writel(0, ctrl);

		ret = readl_poll_timeout(stat, val, val & BIT(1), 1, 100);
		if (ret)
			return ret;
	} else {
		writel(1, ctrl);

		ret = readl_poll_timeout(stat, val, !(val & BIT(1)), 1, 100);
		if (ret)
			return ret;
	}

	return 0;
}

static int poweroff_coreid(struct venus_core *core, unsigned int coreid_mask)
{
	int ret;

	if (coreid_mask & VIDC_CORE_ID_1) {
		ret = vcodec_control_v4(core, VIDC_CORE_ID_1, true);
		if (ret)
			return ret;

		vcodec_clks_disable(core, core->vcodec0_clks);

		if (!core->hwmode_dev) {
			ret = vcodec_control_v4(core, VIDC_CORE_ID_1, false);
			if (ret)
				return ret;
		}

		ret = pm_runtime_put_sync(core->pmdomains->pd_devs[1]);
		if (ret < 0)
			return ret;
	}

	if (coreid_mask & VIDC_CORE_ID_2) {
		ret = vcodec_control_v4(core, VIDC_CORE_ID_2, true);
		if (ret)
			return ret;

		vcodec_clks_disable(core, core->vcodec1_clks);

		if (!core->hwmode_dev) {
			ret = vcodec_control_v4(core, VIDC_CORE_ID_2, false);
			if (ret)
				return ret;
		}

		ret = pm_runtime_put_sync(core->pmdomains->pd_devs[2]);
		if (ret < 0)
			return ret;
	}

	return 0;
}

static int poweron_coreid(struct venus_core *core, unsigned int coreid_mask)
{
	int ret;

	if (coreid_mask & VIDC_CORE_ID_1) {
		ret = pm_runtime_get_sync(core->pmdomains->pd_devs[1]);
		if (ret < 0)
			return ret;

		ret = vcodec_control_v4(core, VIDC_CORE_ID_1, true);
		if (ret)
			return ret;

		ret = vcodec_clks_enable(core, core->vcodec0_clks);
		if (ret)
			return ret;

		ret = vcodec_control_v4(core, VIDC_CORE_ID_1, false);
		if (ret < 0)
			return ret;
	}

	if (coreid_mask & VIDC_CORE_ID_2) {
		ret = pm_runtime_get_sync(core->pmdomains->pd_devs[2]);
		if (ret < 0)
			return ret;

		ret = vcodec_control_v4(core, VIDC_CORE_ID_2, true);
		if (ret)
			return ret;

		ret = vcodec_clks_enable(core, core->vcodec1_clks);
		if (ret)
			return ret;

		ret = vcodec_control_v4(core, VIDC_CORE_ID_2, false);
		if (ret < 0)
			return ret;
	}

	return 0;
}

static inline int power_save_mode_enable(struct venus_inst *inst,
					 bool enable)
{
	struct venc_controls *enc_ctr = &inst->controls.enc;
	const u32 ptype = HFI_PROPERTY_CONFIG_VENC_PERF_MODE;
	u32 venc_mode;
	int ret = 0;

	if (inst->session_type != VIDC_SESSION_TYPE_ENC)
		return 0;

	if (enc_ctr->bitrate_mode == V4L2_MPEG_VIDEO_BITRATE_MODE_CQ)
		enable = false;

	venc_mode = enable ? HFI_VENC_PERFMODE_POWER_SAVE :
		HFI_VENC_PERFMODE_MAX_QUALITY;

	ret = hfi_session_set_property(inst, ptype, &venc_mode);
	if (ret)
		return ret;

	inst->flags = enable ? inst->flags | VENUS_LOW_POWER :
		inst->flags & ~VENUS_LOW_POWER;

	return ret;
}

static int move_core_to_power_save_mode(struct venus_core *core,
					u32 core_id)
{
	struct venus_inst *inst = NULL;

	mutex_lock(&core->lock);
	list_for_each_entry(inst, &core->instances, list) {
		if (inst->clk_data.core_id == core_id &&
		    inst->session_type == VIDC_SESSION_TYPE_ENC)
			power_save_mode_enable(inst, true);
	}
	mutex_unlock(&core->lock);
	return 0;
}

static void
min_loaded_core(struct venus_inst *inst, u32 *min_coreid, u32 *min_load, bool low_power)
{
	u32 mbs_per_sec, load, core1_load = 0, core2_load = 0;
	u32 cores_max = core_num_max(inst);
	struct venus_core *core = inst->core;
	struct venus_inst *inst_pos;
	unsigned long vpp_freq;
	u32 coreid;

	mutex_lock(&core->lock);

	list_for_each_entry(inst_pos, &core->instances, list) {
		if (inst_pos == inst)
			continue;

		if (inst_pos->state != INST_START)
			continue;

		if (inst->session_type == VIDC_SESSION_TYPE_DEC)
			vpp_freq = inst_pos->clk_data.vpp_freq;
		else if (inst->session_type == VIDC_SESSION_TYPE_ENC)
			vpp_freq = low_power ? inst_pos->clk_data.low_power_freq :
				inst_pos->clk_data.vpp_freq;
		else
			continue;

		coreid = inst_pos->clk_data.core_id;

		mbs_per_sec = load_per_instance(inst_pos);
		load = mbs_per_sec * vpp_freq;

		if ((coreid & VIDC_CORE_ID_3) == VIDC_CORE_ID_3) {
			core1_load += load / 2;
			core2_load += load / 2;
		} else if (coreid & VIDC_CORE_ID_1) {
			core1_load += load;
		} else if (coreid & VIDC_CORE_ID_2) {
			core2_load += load;
		}
	}

	*min_coreid = core1_load <= core2_load ?
			VIDC_CORE_ID_1 : VIDC_CORE_ID_2;
	*min_load = min(core1_load, core2_load);

	if (cores_max < VIDC_CORE_ID_2 || core->res->vcodec_num < 2) {
		*min_coreid = VIDC_CORE_ID_1;
		*min_load = core1_load;
	}

	mutex_unlock(&core->lock);
}

static int decide_core(struct venus_inst *inst)
{
	const u32 ptype = HFI_PROPERTY_CONFIG_VIDEOCORES_USAGE;
	struct venus_core *core = inst->core;
	u32 min_coreid, min_load, cur_inst_load;
	u32 min_lp_coreid, min_lp_load, cur_inst_lp_load;
	struct hfi_videocores_usage_type cu;
	unsigned long max_freq = ULONG_MAX;
	struct device *dev = core->dev;
	struct dev_pm_opp *opp;

	if (!core->res->vcodec_pmdomains_num) {
		if (inst->session_type == VIDC_SESSION_TYPE_DEC)
			cu.video_core_enable_mask = VIDC_CORE_ID_1;
		else
			cu.video_core_enable_mask = VIDC_CORE_ID_2;

		goto done;
	}

	if (inst->clk_data.core_id != VIDC_CORE_ID_DEFAULT)
		return 0;

	cur_inst_load = load_per_instance(inst);
	cur_inst_load *= inst->clk_data.vpp_freq;
	if (inst->clk_data.work_route)
		cur_inst_load = DIV_ROUND_UP(cur_inst_load, inst->clk_data.work_route);

	cur_inst_lp_load = load_per_instance(inst);
	cur_inst_lp_load *= inst->clk_data.low_power_freq;
	if (inst->clk_data.work_route)
		cur_inst_lp_load = DIV_ROUND_UP(cur_inst_lp_load, inst->clk_data.work_route);

	opp = dev_pm_opp_find_freq_floor(dev, &max_freq);
	if (!IS_ERR(opp))
		dev_pm_opp_put(opp);

	min_loaded_core(inst, &min_coreid, &min_load, false);
	min_loaded_core(inst, &min_lp_coreid, &min_lp_load, true);

	if (cur_inst_load + min_load <= max_freq) {
		inst->clk_data.core_id = min_coreid;
		cu.video_core_enable_mask = min_coreid;
	} else if (cur_inst_lp_load + min_load <= max_freq) {
		/* Move current instance to LP and return */
		inst->clk_data.core_id = min_coreid;
		cu.video_core_enable_mask = min_coreid;
		power_save_mode_enable(inst, true);
	} else if (cur_inst_lp_load + min_lp_load <= max_freq) {
		/* Move all instances to LP mode and return */
		inst->clk_data.core_id = min_lp_coreid;
		cu.video_core_enable_mask = min_lp_coreid;
		move_core_to_power_save_mode(core, min_lp_coreid);
	} else {
		dev_warn(core->dev, "HW can't support this load");
		return -EINVAL;
	}

done:
	return hfi_session_set_property(inst, ptype, &cu);
}

static int acquire_core(struct venus_inst *inst)
{
	struct venus_core *core = inst->core;
	unsigned int coreid_mask = 0;

	if (inst->core_acquired)
		return 0;

	inst->core_acquired = true;

	if (inst->clk_data.core_id & VIDC_CORE_ID_1) {
		if (core->core0_usage_count++)
			return 0;

		coreid_mask = VIDC_CORE_ID_1;
	}

	if (inst->clk_data.core_id & VIDC_CORE_ID_2) {
		if (core->core1_usage_count++)
			return 0;

		coreid_mask |= VIDC_CORE_ID_2;
	}

	return poweron_coreid(core, coreid_mask);
}

static int release_core(struct venus_inst *inst)
{
	struct venus_core *core = inst->core;
	unsigned int coreid_mask = 0;
	int ret;

	if (!inst->core_acquired)
		return 0;

	if (inst->clk_data.core_id & VIDC_CORE_ID_1) {
		if (--core->core0_usage_count)
			goto done;

		coreid_mask = VIDC_CORE_ID_1;
	}

	if (inst->clk_data.core_id & VIDC_CORE_ID_2) {
		if (--core->core1_usage_count)
			goto done;

		coreid_mask |= VIDC_CORE_ID_2;
	}

	ret = poweroff_coreid(core, coreid_mask);
	if (ret)
		return ret;

done:
	inst->clk_data.core_id = VIDC_CORE_ID_DEFAULT;
	inst->core_acquired = false;
	return 0;
}

static int coreid_power_v4(struct venus_inst *inst, int on)
{
	struct venus_core *core = inst->core;
	int ret;

	if (!core->res->vcodec_pmdomains_num)
		return 0;

	if (on == POWER_ON) {
		ret = decide_core(inst);
		if (ret)
			return ret;

		mutex_lock(&core->lock);
		ret = acquire_core(inst);
		mutex_unlock(&core->lock);
	} else {
		mutex_lock(&core->lock);
		ret = release_core(inst);
		mutex_unlock(&core->lock);
	}

	return ret;
}

static int vdec_get_v4(struct device *dev)
{
	struct venus_core *core = dev_get_drvdata(dev);

	if (core->res->vcodec_pmdomains_num)
		return 0;

	return vcodec_clks_get(core, dev, core->vcodec0_clks,
			       core->res->vcodec0_clks);
}

static void vdec_put_v4(struct device *dev)
{
	struct venus_core *core = dev_get_drvdata(dev);
	unsigned int i;

	if (core->res->vcodec_pmdomains_num)
		return;

	for (i = 0; i < core->res->vcodec_clks_num; i++)
		core->vcodec0_clks[i] = NULL;
}

static int vdec_power_v4(struct device *dev, int on)
{
	struct venus_core *core = dev_get_drvdata(dev);
	int ret;

	if (core->res->vcodec_pmdomains_num)
		return 0;

	ret = vcodec_control_v4(core, VIDC_CORE_ID_1, true);
	if (ret)
		return ret;

	if (on == POWER_ON)
		ret = vcodec_clks_enable(core, core->vcodec0_clks);
	else
		vcodec_clks_disable(core, core->vcodec0_clks);

	ret = vcodec_control_v4(core, VIDC_CORE_ID_1, false);

	return ret;
}

static int venc_get_v4(struct device *dev)
{
	struct venus_core *core = dev_get_drvdata(dev);

	if (core->res->vcodec_pmdomains_num)
		return 0;

	return vcodec_clks_get(core, dev, core->vcodec1_clks,
			       core->res->vcodec1_clks);
}

static void venc_put_v4(struct device *dev)
{
	struct venus_core *core = dev_get_drvdata(dev);
	unsigned int i;

	if (core->res->vcodec_pmdomains_num)
		return;

	for (i = 0; i < core->res->vcodec_clks_num; i++)
		core->vcodec1_clks[i] = NULL;
}

static int venc_power_v4(struct device *dev, int on)
{
	struct venus_core *core = dev_get_drvdata(dev);
	int ret;

	if (core->res->vcodec_pmdomains_num)
		return 0;

	ret = vcodec_control_v4(core, VIDC_CORE_ID_2, true);
	if (ret)
		return ret;

	if (on == POWER_ON)
		ret = vcodec_clks_enable(core, core->vcodec1_clks);
	else
		vcodec_clks_disable(core, core->vcodec1_clks);

	ret = vcodec_control_v4(core, VIDC_CORE_ID_2, false);

	return ret;
}

static int vcodec_domains_get_v4(struct venus_core *core)
{
	int ret;
	struct device *dev = core->dev;
	const struct venus_resources *res = core->res;
	struct dev_pm_domain_attach_data vcodec_data = {
		.pd_names = res->vcodec_pmdomains,
		.num_pd_names = res->vcodec_pmdomains_num,
		.pd_flags = PD_FLAG_NO_DEV_LINK,
	};
	struct dev_pm_domain_attach_data opp_pd_data = {
		.pd_names = res->opp_pmdomain,
		.num_pd_names = res->opp_pmdomain_num,
		.pd_flags = PD_FLAG_DEV_LINK_ON | PD_FLAG_REQUIRED_OPP,
	};

	if (!res->vcodec_pmdomains_num)
		goto skip_pmdomains;

	ret = devm_pm_domain_attach_list(dev, &vcodec_data, &core->pmdomains);
	if (ret < 0)
		return ret;

skip_pmdomains:
	if (!res->opp_pmdomain)
		return 0;

	/* Attach the power domain for setting performance state */
	ret = devm_pm_domain_attach_list(dev, &opp_pd_data, &core->opp_pmdomain);
	/* backwards compatibility for incomplete ABI SM8250 */
	if (ret == -ENODEV &&
	    of_device_is_compatible(dev->of_node, "qcom,sm8250-venus")) {
		opp_pd_data.num_pd_names--;
		ret = devm_pm_domain_attach_list(dev, &opp_pd_data, &core->opp_pmdomain);
	}
	if (ret < 0)
		return ret;

	return 0;
}

static int core_resets_reset(struct venus_core *core)
{
	const struct venus_resources *res = core->res;
	unsigned int i;
	int ret;

	if (!res->resets_num)
		return 0;

	if (IS_IRIS1(core)) {
		for (i = 0; i < res->resets_num; i++) {
			ret = reset_control_assert(core->resets[i]);
			if (ret) {
				while (i--)
					reset_control_deassert(core->resets[i]);
				return ret;
			}
		}

		usleep_range(150, 250);

		for (i = 0; i < res->resets_num; i++) {
			ret = reset_control_deassert(core->resets[i]);
			if (ret)
				return ret;
		}

		return 0;
	}

	for (i = 0; i < res->resets_num; i++) {
		ret = reset_control_assert(core->resets[i]);
		if (ret)
			goto err;

		usleep_range(150, 250);
		ret = reset_control_deassert(core->resets[i]);
		if (ret)
			goto err;
	}

err:
	return ret;
}

static int core_resets_get(struct venus_core *core)
{
	struct device *dev = core->dev;
	const struct venus_resources *res = core->res;
	unsigned int i;
	int ret;

	if (!res->resets_num)
		return 0;

	for (i = 0; i < res->resets_num; i++) {
		core->resets[i] =
			devm_reset_control_get_exclusive(dev, res->resets[i]);
		if (IS_ERR(core->resets[i])) {
			ret = PTR_ERR(core->resets[i]);
			return ret;
		}
	}

	return 0;
}

static int core_get_v4(struct venus_core *core)
{
	struct device *dev = core->dev;
	const struct freq_tbl *freq_tbl = core->res->freq_tbl;
	unsigned int num_rows = core->res->freq_tbl_size;
	const struct venus_resources *res = core->res;
	unsigned int i;
	int ret;

	ret = core_clks_get(core);
	if (ret)
		return ret;

	dev_info(dev, "%s legacy binding\n", res->vcodec_pmdomains_num ? "non" : "");

	ret = vcodec_clks_get(core, dev, core->vcodec0_clks, res->vcodec0_clks);
	if (ret)
		return ret;

	ret = vcodec_clks_get(core, dev, core->vcodec1_clks, res->vcodec1_clks);
	if (ret)
		return ret;

	ret = core_resets_get(core);
	if (ret)
		return ret;

	if (!res->vcodec_pmdomains_num)
		return 0;

	ret = devm_pm_opp_set_clkname(dev, "core");
	if (ret)
		return ret;

	ret = vcodec_domains_get_v4(core);
	if (ret)
		return ret;

	if (core->res->opp_pmdomain) {
		ret = devm_pm_opp_of_add_table(dev);
		if (ret) {
			if (ret == -ENODEV && num_rows) {
				for (i = 0; i < num_rows; i++) {
					ret = dev_pm_opp_add(dev, freq_tbl[i].freq, 0);
					if (ret)
						return ret;
				}
			} else {
				dev_err(dev, "invalid OPP table in device tree\n");
				return ret;
			}
		}
	}

	return 0;
}

static void core_put_v4(struct venus_core *core)
{
}

static int core_power_v4(struct venus_core *core, int on)
{
	struct device *dev = core->dev;
	struct device *pmctrl = core->pmdomains ?
			core->pmdomains->pd_devs[0] : NULL;
	int ret = 0;

	if (on == POWER_ON) {
		if (pmctrl) {
			ret = pm_runtime_resume_and_get(pmctrl);
			if (ret < 0) {
				return ret;
			}
		}

		ret = core_resets_reset(core);
		if (ret) {
			if (pmctrl)
				pm_runtime_put_sync(pmctrl);
			return ret;
		}

		ret = core_clks_enable(core);
		if (ret < 0 && pmctrl)
			pm_runtime_put_sync(pmctrl);
	} else {
		/* Drop the performance state vote */
		if (core->opp_pmdomain)
			dev_pm_opp_set_rate(dev, 0);

		core_clks_disable(core);

		ret = core_resets_reset(core);

		if (pmctrl)
			pm_runtime_put_sync(pmctrl);
	}

	return ret;
}

static void iris1_llcc_disable(struct venus_core *core)
{
	int i, ret;

	for (i = ARRAY_SIZE(core->iris1_llcc) - 1; i >= 0; i--) {
		if (!(core->iris1_llcc_active & BIT(i)))
			continue;
		ret = llcc_slice_deactivate(core->iris1_llcc[i]);
		if (ret)
			dev_warn(core->dev, "failed to deactivate video cache slice %d: %d\n", i, ret);
		else
			core->iris1_llcc_active &= ~BIT(i);
	}
}

static int core_get_iris1(struct venus_core *core)
{
	static const u32 usecases[] = { LLCC_VIDSC0, LLCC_VIDSC1 };
	unsigned int i;
	int ret;

	ret = core_get_v4(core);
	if (ret || !IS_ENABLED(CONFIG_QCOM_LLCC))
		return ret;

	for (i = 0; i < ARRAY_SIZE(usecases); i++) {
		core->iris1_llcc[i] = llcc_slice_getd(usecases[i]);
		if (IS_ERR(core->iris1_llcc[i])) {
			ret = PTR_ERR(core->iris1_llcc[i]);
			while (i--)
				llcc_slice_putd(core->iris1_llcc[i]);
			return dev_err_probe(core->dev, ret, "failed to get video cache slices\n");
		}
	}

	return 0;
}

static int iris1_power_off(struct venus_core *core)
{
	struct device *dev = core->dev;
	bool sys_err = test_bit(0, &core->sys_error);
	int i, ret, error = 0;

	/*
	 * On normal power-off, regain software GDSC control before stopping
	 * clocks. After a SYS_ERROR/NoC fault, stop clocks and pulse the
	 * AHB2AXI resets first so hung bus transactions cannot stall GDSC
	 * teardown or trigger a SoC reset.
	 */
	if (!sys_err) {
		for (i = 2; i > 0; i--) {
			if (!(core->iris1_hwmode & BIT(i)))
				continue;
			ret = dev_pm_genpd_set_hwmode(core->pmdomains->pd_devs[i], false);
			if (ret)
				return ret;
			core->iris1_hwmode &= ~BIT(i);
		}
	}

	if (core->iris1_clocks & BIT(2))
		vcodec_clks_disable(core, core->vcodec1_clks);
	if (core->iris1_clocks & BIT(1))
		vcodec_clks_disable(core, core->vcodec0_clks);
	if (core->iris1_clocks & BIT(0))
		core_clks_disable(core);
	core->iris1_clocks = 0;

	if (sys_err) {
		ret = core_resets_reset(core);
		if (ret && !error)
			error = ret;
		for (i = 2; i > 0; i--) {
			if (!(core->iris1_hwmode & BIT(i)))
				continue;
			ret = dev_pm_genpd_set_hwmode(core->pmdomains->pd_devs[i], false);
			core->iris1_hwmode &= ~BIT(i);
			if (ret && !error)
				error = ret;
		}
	}

	for (i = 2; i >= 0; i--) {
		if (!(core->iris1_domains & BIT(i)))
			continue;
		ret = pm_runtime_put_sync(core->pmdomains->pd_devs[i]);
		core->iris1_domains &= ~BIT(i);
		if (ret < 0 && !error)
			error = ret;
	}

	ret = dev_pm_opp_set_rate(dev, 0);
	iris1_llcc_disable(core);
	return error ?: ret;
}

static int core_power_iris1(struct venus_core *core, int on)
{
	struct device *dev = core->dev;
	unsigned long freq = ULONG_MAX;
	struct dev_pm_opp *opp;
	unsigned int i;
	int ret;

	if (on == POWER_OFF)
		return iris1_power_off(core);

	if (core->iris1_domains || core->iris1_clocks) {
		ret = iris1_power_off(core);
		if (ret)
			return ret;
	}

	for (i = 0; i < 3; i++) {
		ret = pm_runtime_resume_and_get(core->pmdomains->pd_devs[i]);
		if (ret < 0)
			goto err;
		core->iris1_domains |= BIT(i);
	}

	ret = core_resets_reset(core);
	if (ret)
		goto err;

	opp = dev_pm_opp_find_freq_floor(dev, &freq);
	if (IS_ERR(opp)) {
		ret = PTR_ERR(opp);
		goto err;
	}
	dev_pm_opp_put(opp);
	ret = core_clks_set_rate(core, freq);
	if (ret)
		goto err;

	ret = core_clks_enable(core);
	if (ret)
		goto err;
	core->iris1_clocks |= BIT(0);
	ret = vcodec_clks_enable(core, core->vcodec0_clks);
	if (ret)
		goto err;
	core->iris1_clocks |= BIT(1);
	ret = vcodec_clks_enable(core, core->vcodec1_clks);
	if (ret)
		goto err;
	core->iris1_clocks |= BIT(2);

	for (i = 1; i < 3; i++) {
		ret = dev_pm_genpd_set_hwmode(core->pmdomains->pd_devs[i], true);
		if (ret)
			goto err;
		core->iris1_hwmode |= BIT(i);
	}

	for (i = 0; i < ARRAY_SIZE(core->iris1_llcc); i++) {
		if (!core->iris1_llcc[i] || core->iris1_llcc_active & BIT(i))
			continue;
		ret = llcc_slice_activate(core->iris1_llcc[i]);
		if (ret)
			goto err;
		core->iris1_llcc_active |= BIT(i);
	}

	return 0;

err:
	if (iris1_power_off(core))
		dev_err(dev, "failed to release Iris 1 power resources\n");
	return ret;
}

static void core_put_iris1(struct venus_core *core)
{
	unsigned int i;

	if (core->iris1_domains && iris1_power_off(core))
		dev_err(core->dev, "failed to power down Iris 1\n");
	iris1_llcc_disable(core);
	for (i = 0; i < ARRAY_SIZE(core->iris1_llcc); i++)
		llcc_slice_putd(core->iris1_llcc[i]);
}

static int coreid_power_iris1(struct venus_inst *inst, int on)
{
	struct venus_core *core = inst->core;
	int ret = 0;

	if (on == POWER_ON && !inst->core_acquired)
		ret = decide_core(inst);

	mutex_lock(&core->lock);
	inst->core_acquired = on == POWER_ON && !ret;
	if (!inst->core_acquired)
		inst->clk_data.core_id = VIDC_CORE_ID_DEFAULT;
	mutex_unlock(&core->lock);

	return ret;
}

static unsigned long calculate_inst_freq(struct venus_inst *inst,
					 unsigned long filled_len)
{
	unsigned long vpp_freq_per_mb = 0, vpp_freq = 0, vsp_freq = 0;
	u32 fps = (u32)inst->fps;
	u32 mbs_per_sec;

	mbs_per_sec = load_per_instance(inst);

	if (inst->state != INST_START)
		return 0;

	if (inst->session_type == VIDC_SESSION_TYPE_ENC) {
		vpp_freq_per_mb = inst->flags & VENUS_LOW_POWER ?
			inst->clk_data.low_power_freq :
			inst->clk_data.vpp_freq;

		vpp_freq = mbs_per_sec * vpp_freq_per_mb;
	} else {
		vpp_freq = mbs_per_sec * inst->clk_data.vpp_freq;
	}

	/* 21 / 20 is overhead factor */
	if (inst->clk_data.work_route)
		vpp_freq = DIV_ROUND_UP(vpp_freq, inst->clk_data.work_route);
	vpp_freq += vpp_freq / 20;
	vsp_freq = mbs_per_sec * inst->clk_data.vsp_freq;

	/* 10 / 7 is overhead factor */
	if (inst->session_type == VIDC_SESSION_TYPE_ENC)
		vsp_freq += (inst->controls.enc.bitrate * 10) / 7;
	else
		vsp_freq += ((fps * filled_len * 8) * 10) / 7;

	return max(vpp_freq, vsp_freq);
}

static int load_scale_v4(struct venus_inst *inst)
{
	struct venus_core *core = inst->core;
	struct device *dev = core->dev;
	unsigned long freq = 0, freq_core1 = 0, freq_core2 = 0;
	unsigned long max_freq = ULONG_MAX;
	unsigned long filled_len = 0;
	struct dev_pm_opp *opp;
	int i, ret = 0;

	for (i = 0; i < inst->num_input_bufs; i++)
		filled_len = max(filled_len, inst->payloads[i]);

	if (!filled_len && (inst->session_type == VIDC_SESSION_TYPE_DEC || IS_IRIS1(core)))
		return ret;

	opp = dev_pm_opp_find_freq_floor(dev, &max_freq);
	if (!IS_ERR(opp))
		dev_pm_opp_put(opp);
	else if (IS_IRIS1(core))
		return PTR_ERR(opp);

	freq = calculate_inst_freq(inst, filled_len);
	if (IS_IRIS1(core) && (inst->sequence_out < 16 || inst->msm_operating_rate == INT_MAX))
		freq = max_freq;
	inst->clk_data.freq = freq;

	mutex_lock(&core->lock);
	list_for_each_entry(inst, &core->instances, list) {
		if (inst->clk_data.core_id == VIDC_CORE_ID_1) {
			freq_core1 += inst->clk_data.freq;
		} else if (inst->clk_data.core_id == VIDC_CORE_ID_2) {
			freq_core2 += inst->clk_data.freq;
		} else if (inst->clk_data.core_id == VIDC_CORE_ID_3) {
			freq_core1 += inst->clk_data.freq;
			freq_core2 += inst->clk_data.freq;
		}
	}

	freq = max(freq_core1, freq_core2);

	if (freq > max_freq) {
		dev_dbg(dev, VDBGL "requested clock rate: %lu scaling clock rate : %lu\n",
			freq, max_freq);
		freq = max_freq;
		goto set_freq;
	}

	opp = dev_pm_opp_find_freq_ceil(dev, &freq);
	if (!IS_ERR(opp))
		dev_pm_opp_put(opp);

set_freq:

	ret = core_clks_set_rate(core, freq);
	if (ret) {
		dev_err(dev, "failed to set clock rate %lu (%d)\n",
			freq, ret);
		goto exit;
	}

	ret = load_scale_bw(core);
	if (ret) {
		dev_err(dev, "failed to set bandwidth (%d)\n",
			ret);
		goto exit;
	}

exit:
	mutex_unlock(&core->lock);
	return ret;
}

static const struct venus_pm_ops pm_ops_v4 = {
	.core_get = core_get_v4,
	.core_put = core_put_v4,
	.core_power = core_power_v4,
	.vdec_get = vdec_get_v4,
	.vdec_put = vdec_put_v4,
	.vdec_power = vdec_power_v4,
	.venc_get = venc_get_v4,
	.venc_put = venc_put_v4,
	.venc_power = venc_power_v4,
	.coreid_power = coreid_power_v4,
	.load_scale = load_scale_v4,
};

static const struct venus_pm_ops pm_ops_iris1 = {
	.core_get = core_get_iris1,
	.core_put = core_put_iris1,
	.core_power = core_power_iris1,
	.coreid_power = coreid_power_iris1,
	.load_scale = load_scale_v4,
};

const struct venus_pm_ops *venus_pm_get(struct venus_core *core)
{
	if (IS_IRIS1(core))
		return &pm_ops_iris1;

	switch (core->res->hfi_version) {
	case HFI_VERSION_1XX:
	default:
		return &pm_ops_v1;
	case HFI_VERSION_3XX:
		return &pm_ops_v3;
	case HFI_VERSION_4XX:
	case HFI_VERSION_6XX:
		return &pm_ops_v4;
	}

	return NULL;
}
