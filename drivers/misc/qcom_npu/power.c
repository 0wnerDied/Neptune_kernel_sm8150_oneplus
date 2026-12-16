// SPDX-License-Identifier: GPL-2.0-only
/* Power and authenticated firmware sequencing for Qualcomm SM8150. */

#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/firmware/qcom/qcom_pas.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/of_reserved_mem.h>
#include <linux/oneplus/guacamole.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/soc/qcom/llcc-qcom.h>
#include <linux/soc/qcom/mdt_loader.h>
#include <linux/soc/qcom/qcom_aoss.h>
#include <linux/thermal.h>

#include <soc/qcom/bwmon.h>

#include <dt-bindings/power/qcom,rpmhpd.h>

#include "npu.h"

#define NPU_CACHE_ATTR(n)	(0x800 + (n) * 4)
#define NPU_CACHE_DEFAULT	0x00011100
#define NPU_DSP_IRQ		0x2004
#define NPU_CRC_MND		0x1010
#define NPU_CRC_SID		0x100c
#define NPU_CLK_CAL		4
#define NPU_CLK_CORE		8
#define NPU_CLK_XO		17

/* Core and CAL rates in MHz, RPMh CX level and CDSP resource manager corner. */
#define NPU_LEVEL(_core, _cal, _level, _corner)	\
	{ (_core) * 1000000UL, (_cal) * 1000000UL, RPMH_REGULATOR_LEVEL_##_level, _corner }

static const struct npu_level levels_v1[] = {
	NPU_LEVEL(100, 300, LOW_SVS, 2),
	NPU_LEVEL(150, 350, SVS, 3),
	NPU_LEVEL(200, 400, SVS_L1, 4),
	NPU_LEVEL(300, 600, NOM, 5),
	NPU_LEVEL(350, 715, TURBO, 7),
};

static const struct npu_level levels_v2[] = {
	NPU_LEVEL(100, 300, LOW_SVS, 2),
	NPU_LEVEL(150, 400, SVS, 3),
	NPU_LEVEL(200, 487, SVS_L1, 4),
	NPU_LEVEL(300, 652, NOM, 5),
	NPU_LEVEL(400, 811, TURBO, 7),
	NPU_LEVEL(400, 908, TURBO_L1, 8),
};

static int npu_set_rates(struct npu *npu, const struct npu_level *level)
{
	int ret;

	ret = clk_set_rate(npu->clks[NPU_CLK_CORE].clk, level->core);
	if (ret)
		return ret;

	return clk_set_rate(npu->clks[NPU_CLK_CAL].clk, level->cal);
}

static int npu_calibrate(struct npu *npu)
{
	struct clk *cal = npu->clks[NPU_CLK_CAL].clk;
	long rate;
	int ret;

	if (npu->calibrated)
		return 0;

	/* Select XO on v1 or the 125 MHz CRC divider on v2. */
	rate = clk_round_rate(cal, 1);
	if (rate <= 0)
		return rate ?: -EINVAL;

	ret = clk_set_rate(cal, rate);
	if (ret)
		return ret;
	ret = clk_prepare_enable(cal);
	if (ret)
		return ret;

	ret = regmap_write(npu->cc, NPU_CRC_MND, 0x15010);
	if (!ret)
		ret = regmap_write(npu->cc, NPU_CRC_SID, 0x800000);

	/* Wait at least 16 cycles at the slowest reference rate. */
	udelay(1);
	clk_disable_unprepare(cal);
	npu->calibrated = !ret;
	return ret;
}

static int npu_vote_bw(struct npu *npu, bool enable)
{
	/* The first active DDR OPP is 200 MHz on a four-byte bus. */
	npu->paths[0].peak_bw = enable ? MBps_to_icc(800) : 0;
	npu->paths[1].peak_bw = enable ? kBps_to_icc(1) : 0;

	return icc_bulk_set_bw(ARRAY_SIZE(npu->paths), npu->paths);
}

int npu_power_on(struct npu *npu)
{
	int ret;

	lockdep_assert_held(&npu->lock);
	if (npu->shutdown_failed)
		return -EIO;
	if (npu->powered)
		return 0;
	if (!qcom_pas_is_available() || !qcom_pas_supported(NPU_PAS_ID))
		return -ENODEV;

	ret = qmp_send(npu->qmp, "{class: bcm, res: npu_on, val: 1}");
	if (ret)
		return ret;

	ret = npu_vote_bw(npu, true);
	if (ret)
		goto unvote;

	ret = pm_runtime_resume_and_get(npu->cx);
	if (ret)
		goto unvote;
	ret = dev_pm_genpd_set_performance_state(npu->cx, npu->levels[0].cx);
	if (ret)
		goto put_cx;

	ret = clk_prepare_enable(npu->clks[NPU_CLK_XO].clk);
	if (ret)
		goto drop_cx;

	ret = pm_runtime_resume_and_get(npu->gdsc);
	if (ret)
		goto disable_xo;

	if (npu_rm_corner(npu, npu->levels[0].corner) < npu->levels[0].corner) {
		ret = -EBUSY;
		goto put_gdsc;
	}
	ret = npu_calibrate(npu);
	if (ret)
		goto put_gdsc;
	ret = npu_set_rates(npu, npu->levels);
	if (ret)
		goto put_gdsc;
	ret = clk_bulk_prepare_enable(ARRAY_SIZE(npu->clks), npu->clks);
	if (ret)
		goto put_gdsc;

	npu->hw_version = readl(npu->core + NPU_HW_VERSION);
	qcom_npu_bwmon_set_power(npu->bwmon, true);
	npu->powered = true;
	npu->level = 0;
	return 0;

put_gdsc:
	npu_rm_corner(npu, 0);
	pm_runtime_put_sync(npu->gdsc);
disable_xo:
	clk_disable_unprepare(npu->clks[NPU_CLK_XO].clk);
drop_cx:
	dev_pm_genpd_set_performance_state(npu->cx, 0);
put_cx:
	pm_runtime_put_sync(npu->cx);
unvote:
	npu_vote_bw(npu, false);
	qmp_send(npu->qmp, "{class: bcm, res: npu_on, val: 0}");
	return ret;
}

void npu_power_off(struct npu *npu)
{
	lockdep_assert_held(&npu->lock);
	if (!npu->powered || npu->running || npu->manual_power)
		return;

	qcom_npu_bwmon_set_power(npu->bwmon, false);
	clk_bulk_disable_unprepare(ARRAY_SIZE(npu->clks), npu->clks);
	npu_rm_corner(npu, 0);
	pm_runtime_put_sync(npu->gdsc);
	clk_disable_unprepare(npu->clks[NPU_CLK_XO].clk);
	dev_pm_genpd_set_performance_state(npu->cx, 0);
	pm_runtime_put_sync(npu->cx);
	npu_vote_bw(npu, false);
	qmp_send(npu->qmp, "{class: bcm, res: npu_on, val: 0}");
	npu->powered = false;
}

static int npu_set_level(struct npu *npu, u32 index)
{
	const struct npu_level *old = &npu->levels[npu->level];
	const struct npu_level *new = &npu->levels[index];
	int ret;

	if (index == npu->level)
		return 0;

	if (index > npu->level) {
		ret = dev_pm_genpd_set_performance_state(npu->cx, new->cx);
		if (ret)
			return ret;
	}

	ret = npu_set_rates(npu, new);
	if (ret) {
		if (npu_set_rates(npu, old))
			npu_abort(npu);
		else if (index > npu->level)
			dev_pm_genpd_set_performance_state(npu->cx, old->cx);
		return ret;
	}

	npu->level = index;
	if (new->cx < old->cx) {
		ret = dev_pm_genpd_set_performance_state(npu->cx, new->cx);
		npu_rm_corner(npu, new->corner);
	}
	return ret;
}

int npu_update_level(struct npu *npu)
{
	u32 corner, mode = 1;
	int i;

	lockdep_assert_held(&npu->lock);
	if (!npu->powered)
		return 0;

	for (i = 0; i < ARRAY_SIZE(npu->networks); i++)
		mode = max(mode, npu->networks[i].mode);
	if (npu->override)
		mode = npu->override;

	mode = min(mode, READ_ONCE(npu->activity));
	mode = min(mode, npu->num_levels - npu->thermal);

	/* The least capable fuse bin supports SVS_L1 on both revisions. */
	mode = clamp(mode, 1U, 3U) - 1;
	corner = npu_rm_limit(npu);
	if (mode > npu->level)
		corner = min(corner, npu_rm_corner(npu, npu->levels[mode].corner));

	if (corner < npu->levels[0].corner)
		return -EBUSY;
	while (mode && npu->levels[mode].corner > corner)
		mode--;

	return npu_set_level(npu, mode);
}

static void npu_update_work(struct work_struct *work)
{
	struct npu *npu = container_of(work, struct npu, update_work);

	guard(mutex)(&npu->lock);
	if (npu->removed)
		return;
	if (npu_update_level(npu))
		npu_abort(npu);
	npu_rm_ack(npu, npu->powered ? npu->levels[npu->level].corner : 0);
}

static int npu_get_max_state(struct thermal_cooling_device *cdev, unsigned long *state)
{
	struct npu *npu = cdev->devdata;

	*state = npu->num_levels - 1;
	return 0;
}

static int npu_get_state(struct thermal_cooling_device *cdev, unsigned long *state)
{
	struct npu *npu = cdev->devdata;

	*state = READ_ONCE(npu->thermal);
	return 0;
}

static int npu_set_state(struct thermal_cooling_device *cdev, unsigned long state)
{
	struct npu *npu = cdev->devdata;

	if (state >= npu->num_levels)
		return -EINVAL;
	guard(mutex)(&npu->lock);
	if (npu->removed)
		return -ENODEV;

	WRITE_ONCE(npu->thermal, state);
	return npu_update_level(npu);
}

static const struct thermal_cooling_device_ops npu_cooling_ops = {
	.get_max_state = npu_get_max_state,
	.get_cur_state = npu_get_state,
	.set_cur_state = npu_set_state,
};

static void npu_notify_dsp(struct npu *npu, bool on)
{
	u32 val, ack = on ? BIT(4) : BIT(5);

	writel(on ? BIT(0) : BIT(1), npu->core + NPU_DSP_STATUS);
	readl(npu->core + NPU_DSP_STATUS);
	writel(BIT(3), npu->core + NPU_DSP_IRQ);
	if (readl_poll_timeout(npu->core + NPU_DSP_STATUS, val, val & ack,
			       100, NPU_BOOT_TIMEOUT_US))
		dev_warn_ratelimited(npu->dev, "CDSP did not acknowledge power change\n");
}

static void npu_cache_enable(struct npu *npu)
{
	struct llcc_slice_desc *slice = llcc_slice_getd(LLCC_NPU);
	int i, scid;

	if (IS_ERR(slice))
		return;

	scid = llcc_get_slice_id(slice);
	if (scid < 0 || llcc_slice_activate(slice)) {
		llcc_slice_putd(slice);
		return;
	}

	npu->cache = slice;
	for (i = 0; i < 5; i++)
		writel(NPU_CACHE_DEFAULT | scid, npu->core + NPU_CACHE_ATTR(i));
}

static void npu_cache_disable(struct npu *npu)
{
	if (!npu->cache)
		return;
	llcc_slice_deactivate(npu->cache);
	llcc_slice_putd(npu->cache);
	npu->cache = NULL;
}

/* Load the split MDT segments with kernel worker credentials. */
static void npu_auth_work(struct work_struct *work)
{
	struct npu *npu = container_of(work, struct npu, auth_work);
	const struct firmware *fw __free(firmware) = NULL;
	ssize_t size;
	int ret;

	ret = request_firmware_direct(&fw, npu->firmware, npu->dev);
	if (ret)
		goto out;

	size = qcom_mdt_get_size(fw);
	if (size <= 0 || size > npu->pas->mem_size) {
		ret = size < 0 ? size : -EINVAL;
		goto out;
	}

	ret = qcom_mdt_pas_load(npu->pas, fw, npu->firmware, NULL);
	if (!ret)
		ret = qcom_pas_prepare_and_auth_reset(npu->pas);
	qcom_pas_metadata_release(npu->pas);
out:
	npu->auth_result = ret;
}

static void npu_pas_shutdown(struct npu *npu)
{
	int ret = qcom_pas_shutdown(NPU_PAS_ID);

	if (ret) {
		npu->shutdown_failed = true;
		npu->manual_power = false;
		dev_err(npu->dev, "PAS shutdown failed: %d\n", ret);
	}
}

static int npu_start(struct npu *npu, bool *retry)
{
	int ret;

	*retry = false;
	ret = npu_power_on(npu);
	if (ret)
		return ret;

	npu_cache_enable(npu);
	schedule_work(&npu->auth_work);
	flush_work(&npu->auth_work);
	ret = npu->auth_result;
	if (ret)
		goto drop_cache;

	writel(0, npu->core + NPU_FW_STATUS);
	writel(0, npu->core + NPU_HOST_QUEUE);
	writel(0, npu->core + NPU_FW_EVENT);
	writel(0, npu->core + NPU_HOST_STATUS);
	readl(npu->core + NPU_HOST_STATUS);

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(npu->post), npu->post);
	if (ret)
		goto shutdown;
	writel(NPU_HOST_GATE_CLOCKS, npu->core + NPU_HOST_STATUS);

	ret = npu_ipc_init(npu);
	if (ret) {
		*retry = ret == -ETIMEDOUT;
		clk_bulk_disable_unprepare(ARRAY_SIZE(npu->post), npu->post);
		goto shutdown;
	}

	npu->running = true;
	WRITE_ONCE(npu->failed, false);
	WRITE_ONCE(npu->activity, npu->num_levels);
	npu_ipc_enable(npu);
	npu_notify_dsp(npu, true);
	return 0;

shutdown:
	npu_pas_shutdown(npu);
drop_cache:
	npu_cache_disable(npu);
	npu_power_off(npu);
	return ret;
}

static void npu_stop(struct npu *npu, bool graceful)
{
	if (!npu->running)
		return;

	npu_ipc_disable(npu);
	if (graceful && !READ_ONCE(npu->failed))
		npu_ipc_shutdown(npu);

	clk_bulk_disable_unprepare(ARRAY_SIZE(npu->post), npu->post);
	npu_cache_disable(npu);
	npu_pas_shutdown(npu);
	npu->running = false;
	if (graceful)
		npu_notify_dsp(npu, false);
	npu_power_off(npu);
}

void npu_abort(struct npu *npu)
{
	lockdep_assert_held(&npu->lock);
	WRITE_ONCE(npu->failed, true);
	npu->manual_power = false;
	npu_stop(npu, false);
	npu_power_off(npu);
}

static void npu_fault_work(struct work_struct *work)
{
	struct npu *npu = container_of(work, struct npu, fault_work);

	guard(mutex)(&npu->lock);
	if (!npu->removed && READ_ONCE(npu->failed))
		npu_abort(npu);
}

int npu_fw_get(struct npu *npu)
{
	bool retry;
	int ret;

	lockdep_assert_held(&npu->lock);
	cancel_delayed_work(&npu->unload_work);
	if (npu->users || npu->running) {
		if (!npu->running || READ_ONCE(npu->failed))
			return -EIO;
	} else {
		/* Retry only a firmware ready timeout, as on 4.14. */
		for (int i = 0; i < 4; i++) {
			ret = npu_start(npu, &retry);
			if (!retry || npu->shutdown_failed)
				break;
		}
		if (ret)
			return ret;
	}
	npu->users++;
	return 0;
}

void npu_fw_put(struct npu *npu)
{
	lockdep_assert_held(&npu->lock);
	if (!--npu->users)
		npu_stop(npu, true);
}

static void npu_unload_work(struct work_struct *work)
{
	struct npu *npu = container_of(to_delayed_work(work), struct npu, unload_work);

	guard(mutex)(&npu->lock);
	if (!npu->removed && !npu->users)
		npu_stop(npu, true);
}

void npu_fw_release(struct npu *npu)
{
	lockdep_assert_held(&npu->lock);
	if (npu->users == 1 && npu->unload_delay_ms && npu->running &&
	    !npu->removed && !READ_ONCE(npu->failed)) {
		npu->users--;
		mod_delayed_work(system_freezable_wq, &npu->unload_work,
				 msecs_to_jiffies(npu->unload_delay_ms));
	} else {
		npu_fw_put(npu);
	}
}

void npu_power_shutdown(struct npu *npu)
{
	lockdep_assert_held(&npu->lock);
	npu->manual_power = false;
	if (npu->manual_fw) {
		npu->manual_fw = false;
		npu_fw_put(npu);
	}
	npu_stop(npu, true);
	npu_power_off(npu);
}

static void npu_qmp_put(void *data)
{
	qmp_put(data);
}

int npu_power_init(struct platform_device *pdev, struct npu *npu)
{
	static const char * const clocks[] = {
		"qdss_clk", "at_clk", "trig_clk", "armwic_core_clk",
		"cal_dp_clk", "cal_dp_cdc_clk", "conf_noc_ahb_clk",
		"comp_noc_axi_clk", "npu_core_clk", "npu_core_cti_clk",
		"npu_core_apb_clk", "npu_core_atb_clk", "qtimer_core_clk",
		"sleep_clk", "bwmon_clk", "perf_cnt_clk", "bto_core_clk",
		"xo_clk",
	};
	static const char * const domains[] = { "cx", "core" };
	const struct dev_pm_domain_attach_data pd = {
		.pd_names = domains,
		.num_pd_names = ARRAY_SIZE(domains),
		.pd_flags = PD_FLAG_NO_DEV_LINK,
	};
	struct thermal_cooling_device *cdev;
	struct dev_pm_domain_list *list;
	struct device *dev = &pdev->dev;
	struct resource mem;
	int i, ret;

	INIT_DELAYED_WORK(&npu->unload_work, npu_unload_work);
	INIT_WORK(&npu->auth_work, npu_auth_work);
	INIT_WORK(&npu->fault_work, npu_fault_work);
	INIT_WORK(&npu->update_work, npu_update_work);

	ret = guacamole_sm8150_revision();
	if (ret < 0)
		return ret;
	npu->levels = ret == 1 ? levels_v1 : levels_v2;
	npu->num_levels = ret == 1 ? ARRAY_SIZE(levels_v1) : ARRAY_SIZE(levels_v2);
	npu->activity = npu->num_levels;

	npu->cc = dev_get_regmap(dev->parent, NULL);
	if (!npu->cc)
		return -ENODEV;

	ret = devm_pm_domain_attach_list(dev, &pd, &list);
	if (ret != ARRAY_SIZE(domains))
		return ret < 0 ? ret : -ENODEV;
	npu->cx = list->pd_devs[0];
	npu->gdsc = list->pd_devs[1];

	BUILD_BUG_ON(ARRAY_SIZE(clocks) != ARRAY_SIZE(npu->clks));
	for (i = 0; i < ARRAY_SIZE(clocks); i++)
		npu->clks[i].id = clocks[i];
	npu->post[0].id = "npu_cpc_clk";
	npu->post[1].id = "npu_cpc_timer_clk";
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(npu->clks), npu->clks);
	if (ret)
		return ret;
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(npu->post), npu->post);
	if (ret)
		return ret;

	npu->paths[0].name = "memory";
	npu->paths[1].name = "config";
	ret = devm_of_icc_bulk_get(dev, ARRAY_SIZE(npu->paths), npu->paths);
	if (ret)
		return ret;

	npu->bwmon = qcom_npu_bwmon_get(dev);
	if (IS_ERR(npu->bwmon))
		return PTR_ERR(npu->bwmon);

	npu->qmp = qmp_get(dev);
	if (IS_ERR(npu->qmp))
		return PTR_ERR(npu->qmp);
	ret = devm_add_action_or_reset(dev, npu_qmp_put, npu->qmp);
	if (ret)
		return ret;

	ret = of_reserved_mem_region_to_resource(dev->of_node, 0, &mem);
	if (ret)
		return ret;
	npu->pas = devm_qcom_pas_context_alloc(dev, NPU_PAS_ID, mem.start, resource_size(&mem));
	if (IS_ERR(npu->pas))
		return PTR_ERR(npu->pas);

	ret = device_property_read_string(dev, "firmware-name", &npu->firmware);
	if (ret)
		return ret;

	cdev = devm_thermal_of_cooling_device_register(dev, 0, "npu", npu, &npu_cooling_ops);
	return PTR_ERR_OR_ZERO(cdev);
}
