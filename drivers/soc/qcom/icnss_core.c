// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2015-2020, The Linux Foundation. All rights reserved.
 */

#define pr_fmt(fmt) "icnss: " fmt

#include <linux/atomic.h>
#include <linux/bitops.h>
#include <linux/btqca_wcn3990_power.h>
#include <linux/build_bug.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/devm-helpers.h>
#include <linux/err.h>
#include <linux/export.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/kobject.h>
#include <linux/kref.h>
#include <linux/list.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/once_lite.h>
#include <linux/of_irq.h>
#include <linux/oneplus/sm8150.h>
#include <linux/oneplus/boot_mode.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_wakeup.h>
#include <linux/preempt.h>
#include <linux/pstore_ram.h>
#include <linux/regulator/consumer.h>
#include <linux/remoteproc/qcom_rproc.h>
#include <linux/slab.h>
#include <linux/soc/qcom/pdr.h>
#include <linux/soc/qcom/smem.h>
#include <linux/soc/qcom/socinfo.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>
#include <soc/qcom/icnss.h>

#include "icnss_private.h"
#include "icnss_qmi.h"

#define MAX_PROP_SIZE			32
#define ICNSS_DEFAULT_FEATURE_MASK	0x01
#define ICNSS_QUIRKS_DEFAULT		BIT(FW_REJUVENATE_ENABLE)
#define ICNSS_MAX_PROBE_CNT		2
#define ICNSS_MPSS_CRASH_REASON		421
#define ICNSS_WCNSS_CRASH_REASON	422
#define ICNSS_MODEM_SSR_NAME		"mpss"
#define PROBE_TIMEOUT_MS		15000

static struct icnss_priv *penv;

static bool watch_boot;
module_param(watch_boot, bool, 0444);
MODULE_PARM_DESC(watch_boot, "Sample modem crash status during the first WLAN boot minute");

unsigned long quirks = ICNSS_QUIRKS_DEFAULT;
module_param(quirks, ulong, 0600);

uint64_t dynamic_feature_mask = ICNSS_DEFAULT_FEATURE_MASK;
module_param(dynamic_feature_mask, ullong, 0600);

static const struct icnss_vreg_info icnss_vreg_descs[ICNSS_VREG_COUNT] = {
	{ .name = "vdd-cx-mx",   .min_v = 752000,  .max_v = 752000  },
	{ .name = "vdd-1.8-xo",  .min_v = 1800000, .max_v = 1800000 },
	{ .name = "vdd-1.3-rfa", .min_v = 1304000, .max_v = 1304000 },
	{ .name = "vdd-3.3-ch1", .min_v = 3312000, .max_v = 3312000 },
	{ .name = "vdd-3.3-ch0", .min_v = 3312000, .max_v = 3312000 },
};

static const struct icnss_clk_info icnss_clk_descs[ICNSS_CLK_COUNT] = {
	{ .name = "cxo_ref_clk_pin" },
	{ .name = "qdss" },
};

enum icnss_pdr_cause_index {
	ICNSS_FW_CRASH,
	ICNSS_ROOT_PD_CRASH,
	ICNSS_ROOT_PD_SHUTDOWN,
	ICNSS_HOST_ERROR,
};

static const char * const icnss_pdr_cause[] = {
	[ICNSS_FW_CRASH] = "FW crash",
	[ICNSS_ROOT_PD_CRASH] = "Root PD crashed",
	[ICNSS_ROOT_PD_SHUTDOWN] = "Root PD shutdown",
	[ICNSS_HOST_ERROR] = "Host error",
};

static struct icnss_priv *icnss_get_priv(struct device *dev)
{
	return dev ? dev_get_drvdata(dev) : NULL;
}

static bool icnss_recovery_in_progress(struct icnss_priv *priv)
{
	return test_bit(ICNSS_MODEM_CRASHED, &priv->state) ||
	       test_bit(ICNSS_PDR, &priv->state) ||
	       test_bit(ICNSS_REJUVENATE, &priv->state);
}

static void __icnss_block_shutdown(struct icnss_priv *priv, bool status)
{
	if (status) {
		reinit_completion(&priv->unblock_shutdown);
		set_bit(ICNSS_BLOCK_SHUTDOWN, &priv->state);
	} else {
		clear_bit(ICNSS_BLOCK_SHUTDOWN, &priv->state);
		complete_all(&priv->unblock_shutdown);
	}
}

static ssize_t icnss_sysfs_store(struct kobject *kobj,
				 struct kobj_attribute *attr,
				 const char *buf, size_t count)
{
	struct icnss_priv *priv = READ_ONCE(penv);

	if (!priv)
		return -ENODEV;

	atomic_set(&priv->is_shutdown, 1);
	pr_debug("received shutdown indication\n");
	return count;
}

static struct kobj_attribute icnss_sysfs_attribute =
	__ATTR(shutdown, 0660, NULL, icnss_sysfs_store);

void icnss_set_fw_version(struct device *dev, u32 version, u32 ext)
{
	struct icnss_priv *priv = icnss_get_priv(dev);

	if (priv)
		WRITE_ONCE(priv->wmi_fw_version, (u64)ext << 32 | version);
}

static ssize_t cnss_version_information_show(struct device *dev,
					     struct device_attribute *attr, char *buf)
{
	struct icnss_priv *priv = icnss_get_priv(dev);
	u64 fw = READ_ONCE(priv->wmi_fw_version);
	u32 version = lower_32_bits(fw);

	return sysfs_emit(buf, "%u.%u.%u.%u.%u\n", version >> 28,
			  (version >> 24) & 0xf, (version >> 20) & 0xf,
			  version & 0x7fff, upper_32_bits(fw) >> 28);
}
static DEVICE_ATTR_RO(cnss_version_information);

static int icnss_assign_msa_perm_all(struct icnss_priv *priv,
				     enum icnss_msa_perm new_perm)
{
	enum icnss_msa_perm old_perm[ARRAY_SIZE(priv->mem_region)];
	int ret, i;

	if (priv->nr_mem_region > ARRAY_SIZE(priv->mem_region)) {
		pr_err("invalid memory region count %u\n", priv->nr_mem_region);
		return -EINVAL;
	}

	if (priv->is_hyp_disabled)
		return 0;

	for (i = 0; i < (int)priv->nr_mem_region; i++) {
		old_perm[i] = priv->mem_region[i].perm;
		ret = icnss_msa_assign_region(&priv->mem_region[i], new_perm);
		ramoops_boot_progress("WLFW MSA region=%d size=%#x secure=%u perm=%u rc=%d\n",
				      i, priv->mem_region[i].size,
				      priv->mem_region[i].secure_flag, new_perm, ret);
		if (ret)
			goto err_rollback;
	}

	return 0;

err_rollback:
	pr_err("failed to assign MSA region %d: %d\n", i, ret);
	while (i--) {
		int err = icnss_msa_assign_region(&priv->mem_region[i],
						  old_perm[i]);

		if (err)
			pr_err("failed to restore MSA region %d: %d\n", i, err);
	}

	return ret;
}

static void icnss_driver_event_release(struct kref *ref)
{
	struct icnss_driver_event *event =
		container_of(ref, struct icnss_driver_event, refcount);

	kfree(event);
}

int icnss_driver_event_post(struct icnss_priv *priv,
			    enum icnss_driver_event_type type,
			    u32 flags, const union icnss_event_data *data)
{
	struct icnss_driver_event *event;
	unsigned long irq_flags;
	bool sync = !!(flags & ICNSS_EVENT_SYNC);
	gfp_t gfp = (in_interrupt() || irqs_disabled()) ? GFP_ATOMIC : GFP_KERNEL;
	int ret = 0;

	if (!priv)
		return -ENODEV;

	if ((unsigned int)type >= ICNSS_DRIVER_EVENT_MAX) {
		pr_err("invalid event type %d\n", type);
		return -EINVAL;
	}

	event = kzalloc(sizeof(*event), gfp);
	if (!event)
		return -ENOMEM;

	kref_init(&event->refcount);
	event->type = type;
	event->sync = sync;
	if (data)
		event->data = *data;
	if (sync) {
		init_completion(&event->complete);
		kref_get(&event->refcount);
	}

	icnss_wake_get(&priv->wake, &priv->pdev->dev);

	spin_lock_irqsave(&priv->event_lock, irq_flags);
	list_add_tail(&event->list, &priv->event_list);
	spin_unlock_irqrestore(&priv->event_lock, irq_flags);

	queue_work(priv->event_wq, &priv->event_work);

	if (!sync)
		return 0;

	if (flags & ICNSS_EVENT_UNINTERRUPTIBLE)
		wait_for_completion(&event->complete);
	else
		ret = wait_for_completion_interruptible(&event->complete);

	if (ret == -ERESTARTSYS)
		ret = -EINTR;
	else
		ret = event->ret;

	kref_put(&event->refcount, icnss_driver_event_release);

	return ret;
}

static int icnss_vreg_off(struct icnss_priv *priv);

static int icnss_vreg_on(struct icnss_priv *priv)
{
	struct device *dev = &priv->pdev->dev;
	struct icnss_vreg_info *vreg;
	int ret, i;

	for (i = 0; i < ICNSS_VREG_COUNT; i++) {
		vreg = &priv->vregs[i];
		if (!vreg->reg || vreg->enabled)
			continue;

		ret = regulator_set_voltage(vreg->reg, vreg->min_v,
					    vreg->max_v);
		if (ret) {
			dev_err(dev, "regulator %s set voltage [%u, %u] failed: %d\n",
				vreg->name, vreg->min_v, vreg->max_v, ret);
			goto err_unwind;
		}
		vreg->voltage_set = true;

		if (vreg->load_ua) {
			ret = regulator_set_load(vreg->reg, vreg->load_ua);
			if (ret < 0) {
				dev_err(dev, "regulator %s set load %u failed: %d\n",
					vreg->name, vreg->load_ua, ret);
				goto err_unwind;
			}
			vreg->load_set = true;
		}

		ret = qca_wcn3990_rail_hpm_get(vreg->reg);
		if (ret) {
			dev_err(dev, "regulator %s set HPM failed: %d\n",
				vreg->name, ret);
			goto err_unwind;
		}
		vreg->mode_set = true;

		ret = regulator_enable(vreg->reg);
		if (ret) {
			dev_err(dev, "regulator %s enable failed: %d\n",
				vreg->name, ret);
			goto err_unwind;
		}
		vreg->enabled = true;

		if (vreg->settle_delay)
			udelay(vreg->settle_delay);
	}

	return 0;

err_unwind:
	icnss_vreg_off(priv);
	return ret;
}

static int icnss_vreg_off(struct icnss_priv *priv)
{
	struct device *dev = &priv->pdev->dev;
	struct icnss_vreg_info *vreg;
	int ret = 0, err, i;

	for (i = ICNSS_VREG_COUNT - 1; i >= 0; i--) {
		vreg = &priv->vregs[i];
		if (!vreg->reg)
			continue;

		if (vreg->mode_set) {
			err = qca_wcn3990_rail_hpm_put(vreg->reg);
			if (err) {
				dev_err(dev, "regulator %s clear HPM failed: %d\n",
					vreg->name, err);
				if (!ret)
					ret = err;
			} else {
				vreg->mode_set = false;
			}
		}

		if (vreg->enabled) {
			err = regulator_disable(vreg->reg);
			if (err) {
				dev_err(dev, "regulator %s disable failed: %d\n",
					vreg->name, err);
				if (!ret)
					ret = err;
				/* The upstream supply can fail after the LDO stopped. */
				if (regulator_is_enabled(vreg->reg) != 0)
					continue;
			}
			vreg->enabled = false;
		}

		if (vreg->load_set) {
			err = regulator_set_load(vreg->reg, 0);
			if (err < 0) {
				dev_err(dev, "regulator %s reset load failed: %d\n",
					vreg->name, err);
				if (!ret)
					ret = err;
			} else {
				vreg->load_set = false;
			}
		}

		if (!vreg->voltage_set)
			continue;

		err = regulator_set_voltage(vreg->reg, 0, vreg->max_v);
		if (err) {
			dev_err(dev, "regulator %s reset voltage failed: %d\n",
				vreg->name, err);
			if (!ret)
				ret = err;
		} else {
			vreg->voltage_set = false;
		}
	}

	return ret;
}

static struct icnss_clk_info *icnss_find_clk(struct icnss_priv *priv,
					     const char *name)
{
	int i;

	for (i = 0; i < ICNSS_CLK_COUNT; i++) {
		if (priv->clks[i].name && !strcmp(priv->clks[i].name, name))
			return &priv->clks[i];
	}

	return NULL;
}

static int icnss_clk_init(struct icnss_priv *priv)
{
	struct device *dev = &priv->pdev->dev;
	struct icnss_clk_info *clk;
	int ret, i;

	lockdep_assert_held(&priv->on_off_lock);

	for (i = 0; i < ICNSS_CLK_COUNT; i++) {
		clk = &priv->clks[i];
		if (!clk->handle)
			continue;

		if (clk->freq) {
			ret = clk_set_rate(clk->handle, clk->freq);
			if (ret) {
				dev_err(dev, "clock %s set rate %u failed: %d\n",
					clk->name, clk->freq, ret);
				goto err_unwind;
			}
		}

		ret = clk_prepare_enable(clk->handle);
		if (ret) {
			dev_err(dev, "clock %s enable failed: %d\n",
				clk->name, ret);
			goto err_unwind;
		}
	}

	priv->clk_active = true;
	priv->qdss_suspended = false;
	return 0;

err_unwind:
	while (--i >= 0) {
		clk = &priv->clks[i];
		if (clk->handle)
			clk_disable_unprepare(clk->handle);
	}

	return ret;
}

static void icnss_clk_deinit(struct icnss_priv *priv)
{
	struct icnss_clk_info *clk;
	int i;

	lockdep_assert_held(&priv->on_off_lock);

	for (i = ICNSS_CLK_COUNT - 1; i >= 0; i--) {
		clk = &priv->clks[i];
		if (!clk->handle)
			continue;
		if (priv->qdss_suspended && clk->name &&
		    !strcmp(clk->name, "qdss"))
			continue;
		clk_disable_unprepare(clk->handle);
	}

	priv->clk_active = false;
	priv->qdss_suspended = false;
}

static void icnss_qdss_clk_suspend(struct icnss_priv *priv)
{
	struct icnss_clk_info *clk;

	guard(mutex)(&priv->on_off_lock);
	if (!priv->clk_active || priv->qdss_suspended)
		return;

	clk = icnss_find_clk(priv, "qdss");
	if (!clk || !clk->handle)
		return;

	clk_disable_unprepare(clk->handle);
	priv->qdss_suspended = true;
}

static int __icnss_qdss_clk_resume(struct icnss_priv *priv)
{
	struct icnss_clk_info *clk;
	int ret;

	lockdep_assert_held(&priv->on_off_lock);
	if (!priv->qdss_suspended)
		return 0;

	if (!priv->clk_active) {
		priv->qdss_suspended = false;
		return 0;
	}

	clk = icnss_find_clk(priv, "qdss");
	if (!clk || !clk->handle) {
		priv->qdss_suspended = false;
		return 0;
	}

	ret = clk_prepare_enable(clk->handle);
	if (ret) {
		dev_err(&priv->pdev->dev, "clock %s resume failed: %d\n",
			clk->name, ret);
		return ret;
	}

	priv->qdss_suspended = false;
	return 0;
}

static int icnss_qdss_clk_resume(struct icnss_priv *priv)
{
	guard(mutex)(&priv->on_off_lock);
	return __icnss_qdss_clk_resume(priv);
}

/* Sample the first set of consumer votes before WLFW starts calibration. */
static void icnss_trace_power(struct icnss_priv *priv)
{
	unsigned int i;

	lockdep_assert_held(&priv->on_off_lock);
	for (i = 0; i < ARRAY_SIZE(priv->vregs); i++) {
		const struct icnss_vreg_info *vreg = &priv->vregs[i];

		if (!vreg->reg) {
			ramoops_boot_progress("ICNSS rail %s absent\n", vreg->name);
			continue;
		}

		ramoops_boot_progress("ICNSS rail %s vote=%u uV=%d mode=%#x\n",
				      vreg->name, vreg->enabled,
				      regulator_get_voltage(vreg->reg),
				      regulator_get_mode(vreg->reg));
	}
}

static int icnss_hw_power_on(struct icnss_priv *priv)
{
	int ret;

	guard(mutex)(&priv->on_off_lock);
	if (test_bit(ICNSS_POWER_ON, &priv->state))
		return __icnss_qdss_clk_resume(priv);

	ret = icnss_vreg_on(priv);
	if (ret)
		return ret;

	ret = icnss_clk_init(priv);
	if (ret) {
		icnss_vreg_off(priv);
		return ret;
	}

	set_bit(ICNSS_POWER_ON, &priv->state);
	if (oneplus_sm8150_machine())
		DO_ONCE_LITE(icnss_trace_power, priv);
	return 0;
}

static int icnss_hw_power_off(struct icnss_priv *priv)
{
	if (test_bit(HW_ALWAYS_ON, &quirks) ||
	    test_bit(ICNSS_FW_DOWN, &priv->state))
		return 0;

	guard(mutex)(&priv->on_off_lock);
	if (test_and_clear_bit(ICNSS_POWER_ON, &priv->state))
		icnss_clk_deinit(priv);

	/* Retry votes left by a failed power-off or power-on unwind. */
	return icnss_vreg_off(priv);
}

static irqreturn_t fw_error_fatal_handler(int irq, void *ctx)
{
	if (watch_boot)
		ramoops_boot_progress("ICNSS fatal IRQ\n");
	pr_err("received force error fatal request from FW\n");
	return IRQ_HANDLED;
}

/* SM8150 shares its modem subsystem with the WLAN protection domain. */
static void icnss_trace_mpss_reason(const char *phase)
{
	const char *reason;
	size_t len;

	if (!oneplus_sm8150_machine())
		return;

	reason = qcom_smem_get(QCOM_SMEM_HOST_ANY, ICNSS_MPSS_CRASH_REASON, &len);
	if (IS_ERR(reason) || !len || !reason[0]) {
		ramoops_boot_progress("ICNSS %s: no modem reason\n", phase);
		return;
	}

	/* Leave the record intact for the modem watchdog handler. */
	ramoops_boot_progress("ICNSS %s: modem reason %.*s\n", phase,
			      (int)min_t(size_t, len, 100), reason);
}

/* A platform reset can precede the normal modem watchdog interrupt. */
static void icnss_watch_boot(struct work_struct *work)
{
	struct icnss_priv *priv = container_of(to_delayed_work(work), struct icnss_priv,
					       boot_watch);
	unsigned long state = READ_ONCE(priv->state);
	bool sample = time_after_eq(jiffies, priv->next_sample);
	size_t len;

	if (ktime_get_boottime_seconds() >= 60 || test_bit(ICNSS_FW_READY, &state) ||
	    test_bit(ICNSS_PDR_STOPPING, &state))
		return;

	if (!priv->boot_reason) {
		const char *reason;

		reason = qcom_smem_get(QCOM_SMEM_HOST_ANY, ICNSS_MPSS_CRASH_REASON, &len);
		if (!IS_ERR(reason) && len) {
			priv->sample_size = min(len, sizeof(priv->boot_sample));
			/* Publish the modem sample length before the IRQ sees its slot. */
			smp_store_release(&priv->boot_reason, reason);
		}
	}

	/* Firmware may create the WLAN reason slot after WLFW connects. */
	if (sample && !priv->wcnss_reason) {
		const char *reason;

		reason = qcom_smem_get(QCOM_SMEM_HOST_ANY, ICNSS_WCNSS_CRASH_REASON, &len);
		if (!IS_ERR(reason) && len) {
			priv->wcnss_reason_len = min_t(size_t, len, 100);
			/* Publish the WLAN size before the IRQ sees its slot. */
			smp_store_release(&priv->wcnss_reason, reason);
		}
	}

	/* The modem initializes the slot with a default watchdog message. */
	if (priv->boot_reason) {
		bool changed = false;
		unsigned int i;

		for (i = 0; i < priv->sample_size; i++) {
			char ch = READ_ONCE(priv->boot_reason[i]);

			if (ch != priv->boot_sample[i]) {
				priv->boot_sample[i] = ch;
				changed = true;
			}
			if (!ch)
				break;
		}
		if (changed)
			icnss_trace_mpss_reason("watch");
	}

	if (sample) {
		ramoops_boot_progress("WLFW watch state=%#lx reason_slot=%u wlan_slot=%u\n",
				      state, !!priv->boot_reason, !!priv->wcnss_reason);
		priv->next_sample = jiffies + msecs_to_jiffies(200);
	}
	schedule_delayed_work(&priv->boot_watch, priv->boot_reason ? 1 : msecs_to_jiffies(100));
}

static void icnss_notify_fw_down(struct icnss_priv *priv, bool crashed)
{
	struct icnss_uevent_fw_down_data fw_down = { .crashed = crashed };

	guard(mutex)(&priv->fw_down_lock);
	if (test_and_set_bit(ICNSS_FW_DOWN, &priv->state))
		return;
	if ((test_bit(ICNSS_FW_READY, &priv->state) ||
	     (test_bit(ICNSS_DRIVER_PROBED, &priv->state) &&
	      !test_bit(ICNSS_SHUTDOWN_DONE, &priv->state))) &&
	    !test_bit(ICNSS_DRIVER_UNLOADING, &priv->state))
		icnss_call_driver_uevent(priv, ICNSS_UEVENT_FW_DOWN, &fw_down);
}

static irqreturn_t fw_crash_indication_handler(int irq, void *ctx)
{
	struct icnss_priv *priv = ctx;

	ramoops_boot_progress("ICNSS early crash IRQ\n");

	/* Avoid a new SMEM lookup while the remote processor is failing. */
	if (priv && watch_boot) {
		/* Acquire the modem length published by the watch worker. */
		const char *modem = smp_load_acquire(&priv->boot_reason);
		/* The optional WLAN slot is published independently. */
		const char *wlan = smp_load_acquire(&priv->wcnss_reason);

		if (wlan && READ_ONCE(*wlan))
			ramoops_boot_progress("WLFW IRQ reason %.*s\n",
					      priv->wcnss_reason_len, wlan);
		if (modem && READ_ONCE(*modem))
			ramoops_boot_progress("WLFW IRQ modem %.*s\n", priv->sample_size, modem);
	}
	pr_err("received early crash indication from FW\n");

	if (!priv)
		return IRQ_HANDLED;

	icnss_notify_fw_down(priv, true);

	icnss_driver_event_post(priv, ICNSS_DRIVER_EVENT_FW_EARLY_CRASH_IND,
				0, NULL);
	return IRQ_HANDLED;
}

static void icnss_register_fw_irq(struct icnss_priv *priv, u32 *registered,
				  const char *name, const char *legacy_name,
				  irq_handler_t handler)
{
	struct device *dev = &priv->pdev->dev;
	int irq, ret;

	if (*registered)
		return;

	irq = platform_get_irq_byname_optional(priv->pdev, name);
	if (irq == -ENXIO) {
		struct device_node *child __free(device_node) =
			of_get_child_by_name(dev->of_node,
					     "qcom,smp2p_map_wlan_1_in");

		if (child)
			irq = of_irq_get_byname(child, legacy_name);
	}
	if (irq <= 0) {
		dev_err(dev, "failed to get firmware IRQ %s: %d\n", name, irq);
		return;
	}

	ret = devm_request_threaded_irq(dev, irq, NULL, handler,
					IRQF_TRIGGER_RISING | IRQF_ONESHOT,
					name, priv);
	if (ret) {
		dev_err(dev, "failed to request firmware IRQ %s: %d\n",
			name, ret);
		return;
	}

	*registered = irq;
}

int icnss_call_driver_uevent(struct icnss_priv *priv,
			     enum icnss_uevent uevent, void *data)
{
	struct icnss_uevent_data uevent_data = {
		.uevent = uevent,
		.data = data,
	};

	if (!priv->ops || !priv->ops->uevent)
		return 0;

	return priv->ops->uevent(&priv->pdev->dev, &uevent_data);
}

static int icnss_driver_event_fw_ready_ind(struct icnss_priv *priv);

static int icnss_driver_event_server_arrive(struct icnss_priv *priv,
			const struct icnss_event_server_arrive_data *data)
{
	bool fw_ready = false;
	int ret;

	if (test_bit(ICNSS_MODEM_SHUTDOWN, &priv->state)) {
		pr_debug("WLFW server arrive ignored: modem is down\n");
		return -EINVAL;
	}

	set_bit(ICNSS_WLFW_EXISTS, &priv->state);
	clear_bit(ICNSS_FW_DOWN, &priv->state);

	if (test_bit(ICNSS_WLFW_CONNECTED, &priv->state))
		pr_warn("QMI server already connected\n");

	icnss_trace_mpss_reason("server up");
	ramoops_boot_progress("WLFW server arrived\n");
	ret = icnss_connect_to_fw_server(priv, data);
	if (ret)
		return ret;

	set_bit(ICNSS_WLFW_CONNECTED, &priv->state);

	ret = icnss_hw_power_on(priv);
	if (ret)
		goto err_clear_server;

	ret = wlfw_ind_register_send_sync_msg(priv, &fw_ready);
	if (ret == -EALREADY) {
		/* Only a previous local handshake can have assigned MSA. */
		if (test_bit(ICNSS_MSA0_ASSIGNED, &priv->state))
			goto check_ready;
	} else if (ret < 0) {
		goto err_power_off;
	}

	if (!priv->msa_va) {
		pr_err("invalid MSA address\n");
		ret = -EINVAL;
		goto err_power_off;
	}

	ramoops_boot_progress("WLFW MSA size=%#x hyp=%u assigned=%u\n",
			      priv->msa_mem_size, !priv->is_hyp_disabled,
			      test_bit(ICNSS_MSA0_ASSIGNED, &priv->state));
	ret = wlfw_msa_mem_info_send_sync_msg(priv);
	if (ret < 0)
		goto err_power_off;

	if (!test_bit(ICNSS_MSA0_ASSIGNED, &priv->state)) {
		ret = icnss_assign_msa_perm_all(priv,
						ICNSS_MSA_PERM_WLAN_HW_RW);
		if (ret < 0)
			goto err_power_off;
		set_bit(ICNSS_MSA0_ASSIGNED, &priv->state);
	}

	ret = wlfw_msa_ready_send_sync_msg(priv);
	if (ret < 0)
		goto err_setup_msa;

	if (watch_boot && oneplus_sm8150_machine())
		schedule_delayed_work(&priv->boot_watch, 0);

	ramoops_boot_progress("WLFW accepted MSA_READY\n");
	pr_notice_once("WLFW accepted MSA_READY\n");
	ret = wlfw_cap_send_sync_msg(priv);
	if (ret < 0)
		goto err_setup_msa;

	ret = wlfw_dynamic_feature_mask_send_sync_msg(priv, dynamic_feature_mask);
	ramoops_boot_progress("WLFW feature mask result=%d\n", ret);

	icnss_register_fw_irq(priv, &priv->fw_error_fatal_irq, "fw-error-fatal",
			      "qcom,smp2p-force-fatal-error",
			      fw_error_fatal_handler);
	icnss_register_fw_irq(priv, &priv->fw_early_crash_irq, "fw-early-crash",
			      "qcom,smp2p-early-crash-ind",
			      fw_crash_indication_handler);
	ramoops_boot_progress("WLFW IRQ fatal=%u early=%u\n",
			      priv->fw_error_fatal_irq, priv->fw_early_crash_irq);

check_ready:
	/* A running WLFW service can report readiness only at registration. */
	if (fw_ready)
		return icnss_driver_event_fw_ready_ind(priv);

	return 0;

err_setup_msa:
	icnss_assign_msa_perm_all(priv, ICNSS_MSA_PERM_HLOS_ALL);
	clear_bit(ICNSS_MSA0_ASSIGNED, &priv->state);
err_power_off:
	icnss_hw_power_off(priv);
err_clear_server:
	clear_bit(ICNSS_FW_READY, &priv->state);
	icnss_clear_server(priv);
	return ret;
}

static int icnss_driver_event_server_exit(struct icnss_priv *priv)
{
	pr_info("WLAN FW service disconnected, state 0x%lx\n", priv->state);
	icnss_clear_server(priv);
	return 0;
}

static int icnss_call_driver_probe(struct icnss_priv *priv)
{
	int probe_cnt = 0;
	int ret;

	if (!priv->ops || !priv->ops->probe)
		return 0;

	if (test_bit(ICNSS_DRIVER_PROBED, &priv->state))
		return -EINVAL;

	ret = icnss_hw_power_on(priv);
	if (ret)
		return ret;

	__icnss_block_shutdown(priv, true);
	while (probe_cnt < ICNSS_MAX_PROBE_CNT) {
		ret = priv->ops->probe(&priv->pdev->dev);
		probe_cnt++;
		if (ret != -EPROBE_DEFER)
			break;
	}
	__icnss_block_shutdown(priv, false);
	if (ret < 0) {
		pr_err("driver probe failed: %d, state 0x%lx, attempts %d\n",
		       ret, priv->state, probe_cnt);
		icnss_hw_power_off(priv);
		return ret;
	}

	set_bit(ICNSS_DRIVER_PROBED, &priv->state);
	ramoops_boot_progress("WLAN host driver probed\n");
	pr_notice_once("WLAN host driver probed\n");
	return 0;
}

static void icnss_call_driver_shutdown(struct icnss_priv *priv)
{
	if (!test_bit(ICNSS_DRIVER_PROBED, &priv->state) ||
	    !priv->ops || !priv->ops->shutdown ||
	    test_bit(ICNSS_SHUTDOWN_DONE, &priv->state))
		return;

	priv->ops->shutdown(&priv->pdev->dev);
	set_bit(ICNSS_SHUTDOWN_DONE, &priv->state);
}

static int icnss_pd_restart_complete(struct icnss_priv *priv)
{
	int ret;

	icnss_wake_put(&priv->wake, &priv->pdev->dev);
	icnss_call_driver_shutdown(priv);

	clear_bit(ICNSS_PDR, &priv->state);
	clear_bit(ICNSS_MODEM_CRASHED, &priv->state);
	clear_bit(ICNSS_REJUVENATE, &priv->state);
	clear_bit(ICNSS_PD_RESTART, &priv->state);
	priv->early_crash_ind = false;
	/* Publish the cleared modem state to the PDR notifier. */
	smp_store_release(&priv->is_ssr, false);

	if (!priv->ops || !priv->ops->reinit)
		return 0;

	if (test_bit(ICNSS_FW_DOWN, &priv->state)) {
		pr_err("FW is down during reinit, state 0x%lx\n", priv->state);
		return 0;
	}

	if (!test_bit(ICNSS_DRIVER_PROBED, &priv->state))
		return icnss_call_driver_probe(priv);

	ret = icnss_hw_power_on(priv);
	if (ret)
		return ret;

	__icnss_block_shutdown(priv, true);
	ret = priv->ops->reinit(&priv->pdev->dev);
	__icnss_block_shutdown(priv, false);
	if (ret < 0) {
		pr_err("driver reinit failed: %d, state 0x%lx\n",
		       ret, priv->state);
		icnss_hw_power_off(priv);
		return ret;
	}

	clear_bit(ICNSS_SHUTDOWN_DONE, &priv->state);
	return 0;
}

static int icnss_driver_event_fw_ready_ind(struct icnss_priv *priv)
{
	/* A queued indication can outlive a failed CAP or a server exit. */
	if (!test_bit(ICNSS_WLFW_CONNECTED, &priv->state) ||
	    !test_bit(ICNSS_MSA0_ASSIGNED, &priv->state) ||
	    test_bit(ICNSS_FW_DOWN, &priv->state))
		return 0;

	/* A late indication must not power down an already probed device. */
	if (test_bit(ICNSS_FW_READY, &priv->state) &&
	    test_bit(ICNSS_DRIVER_PROBED, &priv->state))
		return 0;

	priv->fw_init_error = 0;
	set_bit(ICNSS_FW_READY, &priv->state);
	clear_bit(ICNSS_MODE_ON, &priv->state);

	ramoops_boot_progress("WLFW handling FW_READY state=%#lx\n", READ_ONCE(priv->state));
	pr_notice("WLAN FW is ready, state 0x%lx\n", priv->state);

	icnss_hw_power_off(priv);

	if (!priv->pdev)
		return -ENODEV;

	if (test_bit(ICNSS_PD_RESTART, &priv->state))
		return icnss_pd_restart_complete(priv);

	return icnss_call_driver_probe(priv);
}

static int icnss_driver_event_register_driver(struct icnss_priv *priv,
					      struct icnss_driver_ops *ops)
{
	if (priv->ops)
		return -EEXIST;

	priv->ops = ops;

	if (test_bit(SKIP_QMI, &quirks))
		set_bit(ICNSS_FW_READY, &priv->state);

	if (test_bit(ICNSS_FW_DOWN, &priv->state)) {
		pr_err("FW is down, state 0x%lx\n", priv->state);
		return -ENODEV;
	}

	if (!test_bit(ICNSS_FW_READY, &priv->state)) {
		pr_debug("FW not ready yet, state 0x%lx\n", priv->state);
		return priv->fw_init_error;
	}

	return icnss_call_driver_probe(priv);
}

static int icnss_driver_event_unregister_driver(struct icnss_priv *priv)
{
	if (!test_bit(ICNSS_DRIVER_PROBED, &priv->state)) {
		priv->ops = NULL;
		return 0;
	}

	set_bit(ICNSS_DRIVER_UNLOADING, &priv->state);
	__icnss_block_shutdown(priv, true);

	if (priv->ops && priv->ops->remove)
		priv->ops->remove(&priv->pdev->dev);

	__icnss_block_shutdown(priv, false);
	clear_bit(ICNSS_DRIVER_UNLOADING, &priv->state);
	clear_bit(ICNSS_DRIVER_PROBED, &priv->state);
	clear_bit(ICNSS_SHUTDOWN_DONE, &priv->state);
	if (test_and_clear_bit(ICNSS_PD_RESTART, &priv->state))
		icnss_wake_put(&priv->wake, &priv->pdev->dev);
	priv->ops = NULL;

	icnss_hw_power_off(priv);
	return 0;
}

static void icnss_call_driver_remove(struct icnss_priv *priv)
{
	clear_bit(ICNSS_FW_READY, &priv->state);

	if (test_bit(ICNSS_DRIVER_UNLOADING, &priv->state) ||
	    !test_bit(ICNSS_DRIVER_PROBED, &priv->state) ||
	    !priv->ops || !priv->ops->remove)
		return;

	set_bit(ICNSS_DRIVER_UNLOADING, &priv->state);
	priv->ops->remove(&priv->pdev->dev);
	clear_bit(ICNSS_DRIVER_UNLOADING, &priv->state);
	clear_bit(ICNSS_DRIVER_PROBED, &priv->state);
	clear_bit(ICNSS_SHUTDOWN_DONE, &priv->state);
	if (test_and_clear_bit(ICNSS_PD_RESTART, &priv->state))
		icnss_wake_put(&priv->wake, &priv->pdev->dev);

	icnss_hw_power_off(priv);
}

static void icnss_fw_crashed(struct icnss_priv *priv,
			     const struct icnss_event_pd_service_down_data *data)
{
	if (!test_and_set_bit(ICNSS_PD_RESTART, &priv->state))
		icnss_wake_get(&priv->wake, &priv->pdev->dev);
	clear_bit(ICNSS_FW_READY, &priv->state);

	if (test_bit(ICNSS_DRIVER_PROBED, &priv->state))
		icnss_call_driver_uevent(priv, ICNSS_UEVENT_FW_CRASHED, NULL);

	if (data && data->fw_rejuvenate)
		wlfw_rejuvenate_ack_send_sync_msg(priv);
}

static int icnss_driver_event_pd_service_down(struct icnss_priv *priv,
			const struct icnss_event_pd_service_down_data *data)
{
	if (!test_bit(ICNSS_WLFW_EXISTS, &priv->state))
		return 0;

	if (priv->early_crash_ind) {
		pr_debug("PD down ignored after early crash, crashed=%d state=0x%lx\n",
			 data->crashed, priv->state);
		return 0;
	}

	if (test_bit(ICNSS_PD_RESTART, &priv->state) && data->crashed) {
		pr_err("PD down during recovery, state 0x%lx\n", priv->state);
		return 0;
	}

	if (!test_bit(ICNSS_PD_RESTART, &priv->state)) {
		if (data->crashed || data->fw_rejuvenate) {
			icnss_fw_crashed(priv, data);
		} else {
			if (!test_and_set_bit(ICNSS_PD_RESTART, &priv->state))
				icnss_wake_get(&priv->wake, &priv->pdev->dev);
			clear_bit(ICNSS_FW_READY, &priv->state);
		}
	}

	return 0;
}

static int icnss_driver_event_modem_after_shutdown(struct icnss_priv *priv)
{
	if (!test_bit(ICNSS_WLFW_EXISTS, &priv->state))
		return 0;

	icnss_call_driver_shutdown(priv);
	return 0;
}

static int icnss_driver_event_early_crash_ind(struct icnss_priv *priv)
{
	if (!test_bit(ICNSS_WLFW_EXISTS, &priv->state))
		return 0;

	icnss_trace_mpss_reason("early crash");
	priv->early_crash_ind = true;
	icnss_fw_crashed(priv, NULL);
	return 0;
}

static int icnss_driver_event_idle_shutdown(struct icnss_priv *priv)
{
	int ret;

	if (!priv->ops || !priv->ops->idle_shutdown)
		return 0;

	if (icnss_recovery_in_progress(priv)) {
		pr_err("SSR/PDR in progress during idle shutdown\n");
		return -EBUSY;
	}

	__icnss_block_shutdown(priv, true);
	ret = priv->ops->idle_shutdown(&priv->pdev->dev);
	__icnss_block_shutdown(priv, false);
	return ret;
}

static int icnss_driver_event_idle_restart(struct icnss_priv *priv)
{
	int ret;

	if (!priv->ops || !priv->ops->idle_restart)
		return 0;

	if (icnss_recovery_in_progress(priv)) {
		pr_err("SSR/PDR in progress during idle restart\n");
		return -EBUSY;
	}

	__icnss_block_shutdown(priv, true);
	ret = priv->ops->idle_restart(&priv->pdev->dev);
	__icnss_block_shutdown(priv, false);
	return ret;
}

static void icnss_probe_result(struct icnss_priv *priv, enum icnss_driver_event_type type,
			       int ret)
{
	/* WLFW discovery can finish before userspace requests WLAN. */
	switch (type) {
	case ICNSS_DRIVER_EVENT_SERVER_ARRIVE:
		priv->fw_init_error = ret;
		break;
	case ICNSS_DRIVER_EVENT_FW_READY_IND:
		break;
	case ICNSS_DRIVER_EVENT_REGISTER_DRIVER:
		if (ret == -EEXIST)
			return;
		break;
	default:
		return;
	}

	if (ret >= 0 || !priv->ops || !priv->ops->probe_failed ||
	    test_bit(ICNSS_DRIVER_PROBED, &priv->state))
		return;

	/* icnss_call_driver_probe() has already exhausted its retries. */
	priv->ops->probe_failed(ret == -EPROBE_DEFER ? -EAGAIN : ret);
}

static void icnss_driver_event_work(struct work_struct *work)
{
	struct icnss_priv *priv = container_of(work, struct icnss_priv, event_work);
	struct icnss_driver_event *event;
	unsigned long flags;
	int ret;

	spin_lock_irqsave(&priv->event_lock, flags);
	while (!list_empty(&priv->event_list)) {
		event = list_first_entry(&priv->event_list,
					 struct icnss_driver_event, list);
		list_del(&event->list);
		spin_unlock_irqrestore(&priv->event_lock, flags);

		switch (event->type) {
		case ICNSS_DRIVER_EVENT_SERVER_ARRIVE:
			ret = icnss_driver_event_server_arrive(priv,
						&event->data.server_arrive);
			break;
		case ICNSS_DRIVER_EVENT_SERVER_EXIT:
			ret = icnss_driver_event_server_exit(priv);
			break;
		case ICNSS_DRIVER_EVENT_FW_READY_IND:
			ret = icnss_driver_event_fw_ready_ind(priv);
			break;
		case ICNSS_DRIVER_EVENT_REGISTER_DRIVER:
			ret = icnss_driver_event_register_driver(priv,
							event->data.ptr);
			break;
		case ICNSS_DRIVER_EVENT_UNREGISTER_DRIVER:
			ret = icnss_driver_event_unregister_driver(priv);
			break;
		case ICNSS_DRIVER_EVENT_PD_SERVICE_DOWN:
			ret = icnss_driver_event_pd_service_down(priv,
							&event->data.pd_down);
			break;
		case ICNSS_DRIVER_EVENT_MODEM_AFTER_SHUTDOWN:
			ret = icnss_driver_event_modem_after_shutdown(priv);
			break;
		case ICNSS_DRIVER_EVENT_FW_EARLY_CRASH_IND:
			ret = icnss_driver_event_early_crash_ind(priv);
			break;
		case ICNSS_DRIVER_EVENT_IDLE_SHUTDOWN:
			ret = icnss_driver_event_idle_shutdown(priv);
			break;
		case ICNSS_DRIVER_EVENT_IDLE_RESTART:
			ret = icnss_driver_event_idle_restart(priv);
			break;
		default:
			pr_err("invalid event type %d\n", event->type);
			ret = -EINVAL;
			break;
		}

		if (ret || event->type == ICNSS_DRIVER_EVENT_FW_READY_IND ||
		    event->type == ICNSS_DRIVER_EVENT_FW_EARLY_CRASH_IND)
			ramoops_boot_progress("ICNSS event=%u state=%#lx result=%d\n",
					      event->type, READ_ONCE(priv->state), ret);

		icnss_probe_result(priv, event->type, ret);
		icnss_wake_put(&priv->wake, &priv->pdev->dev);

		if (event->sync) {
			event->ret = ret;
			complete(&event->complete);
		}
		kref_put(&event->refcount, icnss_driver_event_release);

		spin_lock_irqsave(&priv->event_lock, flags);
	}
	spin_unlock_irqrestore(&priv->event_lock, flags);
}

static int icnss_msa0_ramdump(struct icnss_priv *priv)
{
	void *snapshot;
	int ret;

	if (!priv->msa0_dump || !icnss_dump_requested(priv->msa0_dump) ||
	    !test_bit(ICNSS_MSA0_ASSIGNED, &priv->state))
		return 0;

	snapshot = kvmalloc(priv->msa_mem_size, GFP_KERNEL);
	if (!snapshot)
		return -ENOMEM;

	ret = icnss_assign_msa_perm_all(priv, ICNSS_MSA_PERM_HLOS_ALL);
	if (ret)
		goto err_free;

	memcpy(snapshot, priv->msa_va, priv->msa_mem_size);
	ret = icnss_assign_msa_perm_all(priv, ICNSS_MSA_PERM_WLAN_HW_RW);
	if (ret) {
		clear_bit(ICNSS_MSA0_ASSIGNED, &priv->state);
		goto err_free;
	}

	ret = icnss_dump_submit(priv->msa0_dump, snapshot, priv->msa_mem_size);
	if (ret)
		goto err_free;

	return 0;

err_free:
	kvfree(snapshot);
	return ret;
}

static int icnss_modem_notifier_nb(struct notifier_block *nb,
				   unsigned long code, void *data)
{
	struct icnss_priv *priv = container_of(nb, struct icnss_priv,
					       modem_ssr_nb);
	const struct qcom_ssr_notify_data *notif = data;
	union icnss_event_data event = {};
	int ret;

	if (code == QCOM_SSR_AFTER_SHUTDOWN) {
		if (test_bit(ICNSS_MODEM_SHUTDOWN, &priv->state))
			icnss_driver_event_post(priv,
						ICNSS_DRIVER_EVENT_MODEM_AFTER_SHUTDOWN,
						ICNSS_EVENT_SYNC_UNINTERRUPTIBLE,
						NULL);
		if (test_and_clear_bit(ICNSS_MODEM_FATAL, &priv->state)) {
			ret = icnss_msa0_ramdump(priv);
			if (ret)
				pr_err("failed to collect MSA0 dump: %d\n", ret);
		}
		clear_bit(ICNSS_MODEM_SHUTDOWN, &priv->state);
		return NOTIFY_OK;
	}

	if (code != QCOM_SSR_BEFORE_SHUTDOWN)
		return NOTIFY_OK;

	pr_notice_ratelimited("modem shutdown, crashed %d, state %#lx\n",
			      notif->crashed, priv->state);
	set_bit(ICNSS_MODEM_SHUTDOWN, &priv->state);
	assign_bit(ICNSS_MODEM_CRASHED, &priv->state, notif->crashed);
	assign_bit(ICNSS_MODEM_FATAL, &priv->state,
		   notif->crashed && notif->crash_type == RPROC_FATAL_ERROR);
	/* Make the modem crash flag visible before PDR classifies the event. */
	smp_store_release(&priv->is_ssr, true);

	if (!notif->crashed && atomic_xchg(&priv->is_shutdown, 0)) {
		if (!test_bit(ICNSS_PD_RESTART, &priv->state) &&
		    !test_bit(ICNSS_SHUTDOWN_DONE, &priv->state))
			icnss_call_driver_remove(priv);
	}

	if (!notif->crashed && test_bit(ICNSS_BLOCK_SHUTDOWN, &priv->state)) {
		if (!wait_for_completion_timeout(&priv->unblock_shutdown,
						 msecs_to_jiffies(PROBE_TIMEOUT_MS)))
			pr_err("modem block shutdown timeout\n");
	}

	if (!notif->crashed) {
		ret = wlfw_send_modem_shutdown_msg(priv);
		if (ret < 0)
			pr_err("failed to send modem shutdown msg: %d\n", ret);
	}

	if (priv->fw_early_crash_irq)
		synchronize_irq(priv->fw_early_crash_irq);

	icnss_notify_fw_down(priv, !!notif->crashed);

	pr_info("modem went down, state 0x%lx, crashed %d\n",
		priv->state, notif->crashed);

	event.pd_down.crashed = notif->crashed;
	icnss_driver_event_post(priv, ICNSS_DRIVER_EVENT_PD_SERVICE_DOWN,
				ICNSS_EVENT_SYNC_UNINTERRUPTIBLE, &event);
	return NOTIFY_OK;
}

static int icnss_modem_ssr_register_notifier(struct icnss_priv *priv)
{
	void *handle;

	priv->modem_ssr_nb.notifier_call = icnss_modem_notifier_nb;
	handle = qcom_register_ssr_notifier(ICNSS_MODEM_SSR_NAME,
					    &priv->modem_ssr_nb);
	if (IS_ERR_OR_NULL(handle))
		return handle ? PTR_ERR(handle) : -ENODEV;

	priv->modem_notify_handler = handle;
	set_bit(ICNSS_SSR_REGISTERED, &priv->state);
	return 0;
}

static void icnss_modem_ssr_unregister_notifier(struct icnss_priv *priv)
{
	if (!test_and_clear_bit(ICNSS_SSR_REGISTERED, &priv->state))
		return;

	qcom_unregister_ssr_notifier(priv->modem_notify_handler,
				     &priv->modem_ssr_nb);
	priv->modem_notify_handler = NULL;
}

static void icnss_pdr_notify_status(int state, char *path, void *data)
{
	struct icnss_priv *priv = data;
	union icnss_event_data event = {};
	enum icnss_pdr_cause_index cause;
	bool root;

	if (test_bit(ICNSS_PDR_STOPPING, &priv->state))
		return;

	pr_notice_ratelimited("PDR %s state %#x\n", path, state);
	switch (state) {
	case SERVREG_SERVICE_STATE_UP:
		set_bit(ICNSS_PDR_REGISTERED, &priv->state);
		set_bit(ICNSS_PDR_ONLINE, &priv->state);
		clear_bit(ICNSS_FW_DOWN, &priv->state);
		return;
	case SERVREG_SERVICE_STATE_DOWN:
		if (!test_and_clear_bit(ICNSS_PDR_ONLINE, &priv->state))
			return;
		break;
	default:
		return;
	}

	/* Read modem shutdown state published by the SSR notifier. */
	root = smp_load_acquire(&priv->is_ssr);
	event.pd_down.crashed = !root || test_bit(ICNSS_MODEM_CRASHED, &priv->state);
	if (root) {
		cause = event.pd_down.crashed ? ICNSS_ROOT_PD_CRASH :
						ICNSS_ROOT_PD_SHUTDOWN;
	} else {
		set_bit(ICNSS_PDR, &priv->state);
		cause = test_bit(ICNSS_HOST_TRIGGERED_PDR, &priv->state) ?
			ICNSS_HOST_ERROR : ICNSS_FW_CRASH;
	}
	clear_bit(ICNSS_HOST_TRIGGERED_PDR, &priv->state);

	pr_info("WLAN PD down: %s, state 0x%lx\n",
		icnss_pdr_cause[cause], priv->state);

	icnss_notify_fw_down(priv, event.pd_down.crashed);

	/* The native PDR service sends its ACK after this callback returns. */
	icnss_driver_event_post(priv, ICNSS_DRIVER_EVENT_PD_SERVICE_DOWN,
				ICNSS_EVENT_SYNC_UNINTERRUPTIBLE, &event);
}

static int icnss_enable_recovery(struct icnss_priv *priv)
{
	int ret;

	if (test_bit(RECOVERY_DISABLE, &quirks))
		return 0;

	if (!test_bit(PDR_ONLY, &quirks)) {
		priv->msa0_dump = icnss_dump_register(&priv->pdev->dev);
		if (IS_ERR(priv->msa0_dump)) {
			pr_warn("could not register MSA0 dump device: %ld\n",
				PTR_ERR(priv->msa0_dump));
			priv->msa0_dump = NULL;
		}

		ret = icnss_modem_ssr_register_notifier(priv);
		if (ret)
			pr_err("could not register modem SSR notifier: %d\n",
			       ret);
		if (test_bit(SSR_ONLY, &quirks))
			return ret;
	}

	return icnss_pdr_start(&priv->pdr, icnss_pdr_notify_status, priv);
}

int __icnss_register_driver(struct icnss_driver_ops *ops,
			    struct module *owner, const char *mod_name)
{
	struct icnss_priv *priv = READ_ONCE(penv);
	const union icnss_event_data event = { .ptr = ops };
	int ret;

	if (!priv || !priv->pdev)
		return -ENODEV;

	if (priv->ops) {
		pr_err("driver already registered\n");
		return -EEXIST;
	}

	if (!ops || !ops->probe || !ops->remove)
		return -EINVAL;

	ret = icnss_driver_event_post(priv, ICNSS_DRIVER_EVENT_REGISTER_DRIVER,
				      0, &event);
	return ret == -EINTR ? 0 : ret;
}
EXPORT_SYMBOL(__icnss_register_driver);

int icnss_unregister_driver(struct icnss_driver_ops *ops)
{
	struct icnss_priv *priv = READ_ONCE(penv);

	if (!priv || !priv->pdev)
		return -ENODEV;

	if (!priv->ops) {
		pr_err("driver not registered\n");
		return -ENOENT;
	}

	return icnss_driver_event_post(priv, ICNSS_DRIVER_EVENT_UNREGISTER_DRIVER,
				       ICNSS_EVENT_SYNC_UNINTERRUPTIBLE, NULL);
}
EXPORT_SYMBOL(icnss_unregister_driver);

int icnss_power_on(struct device *dev)
{
	struct icnss_priv *priv = icnss_get_priv(dev);

	if (!priv)
		return -EINVAL;

	return icnss_hw_power_on(priv);
}
EXPORT_SYMBOL(icnss_power_on);

int icnss_power_off(struct device *dev)
{
	struct icnss_priv *priv = icnss_get_priv(dev);

	if (!priv)
		return -EINVAL;

	return icnss_hw_power_off(priv);
}
EXPORT_SYMBOL(icnss_power_off);

bool icnss_is_fw_ready(void)
{
	struct icnss_priv *priv = READ_ONCE(penv);

	return priv && test_bit(ICNSS_FW_READY, &priv->state);
}
EXPORT_SYMBOL(icnss_is_fw_ready);

void icnss_block_shutdown(bool status)
{
	struct icnss_priv *priv = READ_ONCE(penv);

	if (priv)
		__icnss_block_shutdown(priv, status);
}
EXPORT_SYMBOL(icnss_block_shutdown);

bool icnss_is_fw_down(void)
{
	struct icnss_priv *priv = READ_ONCE(penv);

	if (!priv)
		return false;

	return test_bit(ICNSS_FW_DOWN, &priv->state) ||
	       test_bit(ICNSS_PD_RESTART, &priv->state) ||
	       test_bit(ICNSS_REJUVENATE, &priv->state);
}
EXPORT_SYMBOL(icnss_is_fw_down);

bool icnss_is_rejuvenate(void)
{
	struct icnss_priv *priv = READ_ONCE(penv);

	return priv && test_bit(ICNSS_REJUVENATE, &priv->state);
}
EXPORT_SYMBOL(icnss_is_rejuvenate);

bool icnss_is_pdr(void)
{
	struct icnss_priv *priv = READ_ONCE(penv);

	return priv && test_bit(ICNSS_PDR, &priv->state);
}
EXPORT_SYMBOL(icnss_is_pdr);

int icnss_ce_request_irq(struct device *dev, unsigned int ce_id,
			 irqreturn_t (*handler)(int, void *),
			 unsigned long flags, const char *name, void *ctx)
{
	struct icnss_priv *priv = icnss_get_priv(dev);
	struct ce_irq_list *irq_entry;
	unsigned int irq;
	int ret;

	if (!priv || !priv->pdev)
		return -ENODEV;

	if (ce_id >= ICNSS_MAX_IRQ_REGISTRATIONS)
		return -EINVAL;

	irq = priv->ce_irqs[ce_id];
	irq_entry = &priv->ce_irq_list[ce_id];
	if (irq_entry->handler || irq_entry->irq) {
		pr_err("IRQ %u already requested for CE %u\n", irq, ce_id);
		return -EEXIST;
	}

	ret = request_irq(irq, handler, flags, name, ctx);
	if (ret) {
		pr_err("failed to request IRQ %u for CE %u: %d\n",
		       irq, ce_id, ret);
		return ret;
	}

	irq_entry->irq = irq;
	irq_entry->handler = handler;
	return 0;
}
EXPORT_SYMBOL(icnss_ce_request_irq);

int icnss_ce_free_irq(struct device *dev, unsigned int ce_id, void *ctx)
{
	struct icnss_priv *priv = icnss_get_priv(dev);
	struct ce_irq_list *irq_entry;
	unsigned int irq;

	if (!priv || !priv->pdev)
		return -ENODEV;

	if (ce_id >= ICNSS_MAX_IRQ_REGISTRATIONS)
		return -EINVAL;

	irq = priv->ce_irqs[ce_id];
	irq_entry = &priv->ce_irq_list[ce_id];
	if (!irq_entry->handler || !irq_entry->irq) {
		pr_err("IRQ %u not requested for CE %u\n", irq, ce_id);
		return -EEXIST;
	}

	free_irq(irq, ctx);
	irq_entry->irq = 0;
	irq_entry->handler = NULL;
	return 0;
}
EXPORT_SYMBOL(icnss_ce_free_irq);

void icnss_enable_irq(struct device *dev, unsigned int ce_id)
{
	struct icnss_priv *priv = icnss_get_priv(dev);

	if (!priv || !priv->pdev || ce_id >= ICNSS_MAX_IRQ_REGISTRATIONS)
		return;

	enable_irq(priv->ce_irqs[ce_id]);
}
EXPORT_SYMBOL(icnss_enable_irq);

void icnss_disable_irq(struct device *dev, unsigned int ce_id)
{
	struct icnss_priv *priv = icnss_get_priv(dev);

	if (!priv || !priv->pdev || ce_id >= ICNSS_MAX_IRQ_REGISTRATIONS)
		return;

	disable_irq(priv->ce_irqs[ce_id]);
}
EXPORT_SYMBOL(icnss_disable_irq);

int icnss_get_soc_info(struct device *dev, struct icnss_soc_info *info)
{
	struct icnss_priv *priv = icnss_get_priv(dev);

	if (!priv || !info)
		return -EINVAL;

	info->v_addr = priv->mem_base_va;
	info->p_addr = priv->mem_base_pa;
	info->chip_id = priv->chip_info.chip_id;
	info->chip_family = priv->chip_info.chip_family;
	info->board_id = priv->board_id;
	info->soc_id = priv->soc_id;
	info->fw_version = priv->fw_version_info.fw_version;
	strscpy(info->fw_build_timestamp,
		priv->fw_version_info.fw_build_timestamp,
		sizeof(info->fw_build_timestamp));

	return 0;
}
EXPORT_SYMBOL(icnss_get_soc_info);

int icnss_set_fw_log_mode(struct device *dev, uint8_t fw_log_mode)
{
	struct icnss_priv *priv = icnss_get_priv(dev);
	int ret;

	if (!priv)
		return -ENODEV;

	if (test_bit(ICNSS_FW_DOWN, &priv->state) ||
	    !test_bit(ICNSS_FW_READY, &priv->state)) {
		pr_err("FW down, ignoring fw_log_mode, state 0x%lx\n",
		       priv->state);
		return -EINVAL;
	}

	ret = wlfw_ini_send_sync_msg(priv, fw_log_mode);
	if (ret)
		pr_err("failed to send INI (mode=%u): %d\n", fw_log_mode, ret);
	return ret;
}
EXPORT_SYMBOL(icnss_set_fw_log_mode);

int icnss_athdiag_read(struct device *dev, uint32_t offset,
		       uint32_t mem_type, uint32_t data_len,
		       uint8_t *output)
{
	struct icnss_priv *priv = icnss_get_priv(dev);

	if (!priv)
		return -EINVAL;

	if (!output || !data_len || data_len > WLFW_MAX_DATA_SIZE)
		return -EINVAL;

	if (!test_bit(ICNSS_FW_READY, &priv->state) ||
	    !test_bit(ICNSS_POWER_ON, &priv->state))
		return -EINVAL;

	return wlfw_athdiag_read_send_sync_msg(priv, offset, mem_type,
					       data_len, output);
}
EXPORT_SYMBOL(icnss_athdiag_read);

int icnss_athdiag_write(struct device *dev, uint32_t offset,
			uint32_t mem_type, uint32_t data_len,
			uint8_t *input)
{
	struct icnss_priv *priv = icnss_get_priv(dev);

	if (!priv)
		return -EINVAL;

	if (!input || !data_len || data_len > WLFW_MAX_DATA_SIZE)
		return -EINVAL;

	if (!test_bit(ICNSS_FW_READY, &priv->state) ||
	    !test_bit(ICNSS_POWER_ON, &priv->state))
		return -EINVAL;

	return wlfw_athdiag_write_send_sync_msg(priv, offset, mem_type,
						data_len, input);
}
EXPORT_SYMBOL(icnss_athdiag_write);

int icnss_wlan_enable(struct device *dev, struct icnss_wlan_enable_cfg *config,
		      enum icnss_driver_mode mode, const char *host_version)
{
	struct icnss_priv *priv = icnss_get_priv(dev);

	if (!priv)
		return -ENODEV;

	if (test_bit(ICNSS_FW_DOWN, &priv->state) ||
	    !test_bit(ICNSS_FW_READY, &priv->state)) {
		pr_err("FW down, ignoring wlan_enable, state 0x%lx\n",
		       priv->state);
		return -EINVAL;
	}

	if (test_bit(ICNSS_MODE_ON, &priv->state)) {
		pr_err("already mode on, ignoring wlan_enable, state 0x%lx\n",
		       priv->state);
		return -EINVAL;
	}

	return icnss_send_wlan_enable_to_fw(priv, config, mode, host_version);
}
EXPORT_SYMBOL(icnss_wlan_enable);

int icnss_wlan_disable(struct device *dev, enum icnss_driver_mode mode)
{
	struct icnss_priv *priv = icnss_get_priv(dev);

	if (!priv)
		return -ENODEV;

	if (test_bit(ICNSS_FW_DOWN, &priv->state))
		return 0;

	return icnss_send_wlan_disable_to_fw(priv);
}
EXPORT_SYMBOL(icnss_wlan_disable);

bool icnss_is_qmi_disable(struct device *dev)
{
	return test_bit(SKIP_QMI, &quirks);
}
EXPORT_SYMBOL(icnss_is_qmi_disable);

int icnss_get_ce_id(struct device *dev, int irq)
{
	struct icnss_priv *priv = icnss_get_priv(dev);
	int i;

	if (!priv || !priv->pdev)
		return -ENODEV;

	if (irq < 0)
		return -EINVAL;

	for (i = 0; i < ICNSS_MAX_IRQ_REGISTRATIONS; i++) {
		if (priv->ce_irqs[i] == (u32)irq)
			return i;
	}

	pr_err("no matching CE ID for IRQ %d\n", irq);
	return -EINVAL;
}
EXPORT_SYMBOL(icnss_get_ce_id);

int icnss_get_irq(struct device *dev, int ce_id)
{
	struct icnss_priv *priv = icnss_get_priv(dev);

	if (!priv || !priv->pdev)
		return -ENODEV;

	if (ce_id < 0 || ce_id >= ICNSS_MAX_IRQ_REGISTRATIONS)
		return -EINVAL;

	return priv->ce_irqs[ce_id];
}
EXPORT_SYMBOL(icnss_get_irq);

struct iommu_domain *icnss_smmu_get_domain(struct device *dev)
{
	struct icnss_priv *priv = icnss_get_priv(dev);

	if (!priv || !priv->smmu)
		return NULL;

	return icnss_smmu_domain(priv->smmu);
}
EXPORT_SYMBOL(icnss_smmu_get_domain);

int icnss_smmu_map(struct device *dev, phys_addr_t paddr, uint32_t *iova_addr,
		   size_t size)
{
	struct icnss_priv *priv = icnss_get_priv(dev);

	if (!priv || !priv->smmu)
		return -ENODEV;

	return icnss_smmu_map_doorbell(priv->smmu, paddr, iova_addr, size);
}
EXPORT_SYMBOL(icnss_smmu_map);

unsigned int icnss_socinfo_get_serial_number(struct device *dev)
{
	const struct socinfo *info;
	size_t size;

	info = qcom_smem_get(QCOM_SMEM_HOST_ANY, SMEM_HW_SW_BUILD_ID, &size);
	if (IS_ERR(info) || size < offsetofend(struct socinfo, serial_num))
		return 0;
	if (le32_to_cpu(info->fmt) < SOCINFO_VERSION(0, 10))
		return 0;

	return le32_to_cpu(info->serial_num);
}
EXPORT_SYMBOL(icnss_socinfo_get_serial_number);

int icnss_trigger_recovery(struct device *dev)
{
	struct icnss_priv *priv = icnss_get_priv(dev);
	int ret;

	if (!priv)
		return -EINVAL;
	if (test_bit(ICNSS_PD_RESTART, &priv->state))
		return 0;
	if (!test_bit(ICNSS_PDR_ONLINE, &priv->state) ||
	    test_bit(ICNSS_PDR_STOPPING, &priv->state))
		return -EOPNOTSUPP;
	if (test_and_set_bit(ICNSS_HOST_TRIGGERED_PDR, &priv->state))
		return -EBUSY;

	pr_warn("initiating PD restart at WLAN FW, state 0x%lx\n", priv->state);
	ret = icnss_pdr_restart(&priv->pdr);
	if (ret)
		clear_bit(ICNSS_HOST_TRIGGERED_PDR, &priv->state);

	return ret;
}
EXPORT_SYMBOL(icnss_trigger_recovery);

int icnss_idle_shutdown(struct device *dev)
{
	struct icnss_priv *priv = icnss_get_priv(dev);

	if (!priv)
		return -EINVAL;

	if (icnss_recovery_in_progress(priv)) {
		pr_err("SSR/PDR in progress during idle shutdown\n");
		return -EBUSY;
	}

	return icnss_driver_event_post(priv, ICNSS_DRIVER_EVENT_IDLE_SHUTDOWN,
				       ICNSS_EVENT_SYNC_UNINTERRUPTIBLE, NULL);
}
EXPORT_SYMBOL(icnss_idle_shutdown);

int icnss_idle_restart(struct device *dev)
{
	struct icnss_priv *priv = icnss_get_priv(dev);

	if (!priv)
		return -EINVAL;

	if (icnss_recovery_in_progress(priv)) {
		pr_err("SSR/PDR in progress during idle restart\n");
		return -EBUSY;
	}

	return icnss_driver_event_post(priv, ICNSS_DRIVER_EVENT_IDLE_RESTART,
				       ICNSS_EVENT_SYNC_UNINTERRUPTIBLE, NULL);
}
EXPORT_SYMBOL(icnss_idle_restart);

static int icnss_get_vreg_info(struct device *dev, struct icnss_vreg_info *vreg)
{
	char prop_name[MAX_PROP_SIZE];
	struct regulator *reg;
	u32 cfg[4];
	int ret;

	reg = devm_regulator_get_optional(dev, vreg->name);
	if (IS_ERR(reg)) {
		ret = PTR_ERR(reg);
		if (ret == -EPROBE_DEFER || vreg->required)
			return dev_err_probe(dev, ret,
					     "failed to get regulator %s\n",
					     vreg->name);
		return 0;
	}

	vreg->reg = reg;

	snprintf(prop_name, sizeof(prop_name), "qcom,%s-config", vreg->name);
	ret = of_property_read_variable_u32_array(dev->of_node, prop_name,
						  cfg, 2, ARRAY_SIZE(cfg));
	if (ret >= 2) {
		vreg->min_v = cfg[0];
		vreg->max_v = cfg[1];
		if (ret >= 3)
			vreg->load_ua = cfg[2];
		if (ret >= 4)
			vreg->settle_delay = cfg[3];
	}

	return 0;
}

static int icnss_get_clk_info(struct device *dev, struct icnss_clk_info *clk)
{
	struct clk *handle;

	handle = clk->required ? devm_clk_get(dev, clk->name) :
				 devm_clk_get_optional(dev, clk->name);
	if (IS_ERR(handle))
		return dev_err_probe(dev, PTR_ERR(handle),
				     "failed to get clock %s\n", clk->name);

	clk->handle = handle;
	return 0;
}

static void icnss_sysfs_create(struct icnss_priv *priv)
{
	int ret;

	if (oneplus_sm8150_machine()) {
		ret = device_create_file(&priv->pdev->dev, &dev_attr_cnss_version_information);
		if (ret)
			pr_err("unable to create firmware version file: %d\n", ret);
	}

	atomic_set(&priv->is_shutdown, 0);

	priv->icnss_kobject = kobject_create_and_add("shutdown_wlan",
						     kernel_kobj);
	if (!priv->icnss_kobject) {
		pr_err("unable to create shutdown_wlan kobject\n");
		return;
	}

	ret = sysfs_create_file(priv->icnss_kobject,
				&icnss_sysfs_attribute.attr);
	if (ret) {
		pr_err("unable to create shutdown sysfs file: %d\n", ret);
		kobject_put(priv->icnss_kobject);
		priv->icnss_kobject = NULL;
	}
}

static void icnss_sysfs_destroy(struct icnss_priv *priv)
{
	if (oneplus_sm8150_machine())
		device_remove_file(&priv->pdev->dev, &dev_attr_cnss_version_information);

	if (priv->icnss_kobject) {
		kobject_put(priv->icnss_kobject);
		priv->icnss_kobject = NULL;
	}
}

static int icnss_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct icnss_priv *priv;
	struct resource *res;
	int ret, i;

	static_assert(sizeof(priv->vregs) == sizeof(icnss_vreg_descs));
	static_assert(sizeof(priv->clks) == sizeof(icnss_clk_descs));

	if (IS_ENABLED(CONFIG_ONEPLUS_BOOT_MODE) &&
	    oneplus_sm8150_machine() &&
	    get_second_board_absent() == 1)
		return dev_err_probe(dev, -ENODEV, "RF daughterboard absent\n");

	if (READ_ONCE(penv)) {
		dev_err(dev, "driver already initialized\n");
		return -EEXIST;
	}

	if (of_property_read_bool(dev->of_node, "qcom,clk-monitor-enable"))
		return dev_err_probe(dev, -EOPNOTSUPP,
				     "external modem clock monitoring is unavailable\n");

	if (of_property_read_bool(dev->of_node, "qcom,icnss-adc_tm"))
		return dev_err_probe(dev, -EOPNOTSUPP,
				     "vendor battery monitoring is unavailable\n");

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->pdev = pdev;
	if (watch_boot && oneplus_sm8150_machine()) {
		ret = devm_delayed_work_autocancel(dev, &priv->boot_watch, icnss_watch_boot);
		if (ret)
			return ret;
		priv->next_sample = jiffies;
	}
	dev_set_drvdata(dev, priv);

	memcpy(priv->vregs, icnss_vreg_descs, sizeof(priv->vregs));
	for (i = 0; i < ICNSS_VREG_COUNT; i++) {
		ret = icnss_get_vreg_info(dev, &priv->vregs[i]);
		if (ret)
			goto err_clear_drvdata;
	}

	memcpy(priv->clks, icnss_clk_descs, sizeof(priv->clks));
	for (i = 0; i < ICNSS_CLK_COUNT; i++) {
		ret = icnss_get_clk_info(dev, &priv->clks[i]);
		if (ret)
			goto err_clear_drvdata;
	}

	priv->is_hyp_disabled = of_property_read_bool(dev->of_node,
						      "qcom,hyp_disabled");

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "membase");
	if (!res) {
		dev_err(dev, "membase resource not found in DT\n");
		ret = -EINVAL;
		goto err_clear_drvdata;
	}

	priv->mem_base_pa = res->start;
	priv->mem_base_va = devm_ioremap(dev, priv->mem_base_pa,
					 resource_size(res));
	if (!priv->mem_base_va) {
		dev_err(dev, "failed to ioremap membase %pa\n",
			&priv->mem_base_pa);
		ret = -ENOMEM;
		goto err_clear_drvdata;
	}

	for (i = 0; i < ICNSS_MAX_IRQ_REGISTRATIONS; i++) {
		ret = platform_get_irq(pdev, i);
		if (ret < 0)
			goto err_clear_drvdata;
		priv->ce_irqs[i] = ret;
	}

	priv->smmu = icnss_smmu_init(pdev);
	if (IS_ERR(priv->smmu)) {
		ret = dev_err_probe(dev, PTR_ERR(priv->smmu),
				    "failed to initialize WLAN DMA isolation\n");
		goto err_clear_drvdata;
	}

	priv->msa_va = icnss_msa_map_reserved(dev, &priv->msa_pa,
					      &priv->msa_mem_size);
	if (IS_ERR(priv->msa_va)) {
		ret = dev_err_probe(dev, PTR_ERR(priv->msa_va),
				    "failed to map reserved WLAN MSA memory\n");
		goto err_clear_drvdata;
	}

	spin_lock_init(&priv->event_lock);
	spin_lock_init(&priv->wake.lock);
	mutex_init(&priv->on_off_lock);
	mutex_init(&priv->fw_down_lock);
	mutex_init(&priv->pdr.lock);

	priv->event_wq = alloc_workqueue("icnss_driver_event", WQ_UNBOUND, 1);
	if (!priv->event_wq) {
		dev_err(dev, "failed to create event workqueue\n");
		ret = -ENOMEM;
		goto err_clear_drvdata;
	}

	INIT_WORK(&priv->event_work, icnss_driver_event_work);
	INIT_LIST_HEAD(&priv->event_list);
	init_completion(&priv->unblock_shutdown);

	ret = device_init_wakeup(dev, true);
	if (ret) {
		dev_err(dev, "failed to initialize wakeup source: %d\n", ret);
		goto err_destroy_wq;
	}

	/* Publish priv before QRTR lookup or sysfs callbacks can observe it. */
	WRITE_ONCE(penv, priv);

	ret = icnss_register_fw_service(priv);
	if (ret < 0) {
		dev_err(dev, "failed to register FW service: %d\n", ret);
		goto err_clear_penv;
	}

	icnss_sysfs_create(priv);

	ret = icnss_enable_recovery(priv);
	if (ret)
		dev_warn(dev, "could not enable WLAN recovery: %d\n", ret);

	dev_info(dev, "platform driver probed\n");
	return 0;

err_clear_penv:
	WRITE_ONCE(penv, NULL);
	destroy_workqueue(priv->event_wq);
	device_init_wakeup(dev, false);
	goto err_clear_drvdata;
err_destroy_wq:
	destroy_workqueue(priv->event_wq);
err_clear_drvdata:
	dev_set_drvdata(dev, NULL);
	return ret;
}

static void icnss_shutdown(struct platform_device *pdev)
{
	struct icnss_priv *priv = platform_get_drvdata(pdev);

	if (!priv || !priv->event_wq)
		return;

	dev_info(&pdev->dev, "shutting down WLAN client: state 0x%lx\n",
		 priv->state);
	icnss_driver_event_post(priv, ICNSS_DRIVER_EVENT_UNREGISTER_DRIVER,
				ICNSS_EVENT_SYNC_UNINTERRUPTIBLE, NULL);
}

static void icnss_remove(struct platform_device *pdev)
{
	struct icnss_priv *priv = platform_get_drvdata(pdev);

	if (!priv)
		return;

	dev_info(&pdev->dev, "removing driver: state 0x%lx\n", priv->state);

	if (priv->event_wq)
		icnss_driver_event_post(priv, ICNSS_DRIVER_EVENT_UNREGISTER_DRIVER,
					ICNSS_EVENT_SYNC_UNINTERRUPTIBLE, NULL);

	WRITE_ONCE(penv, NULL);
	icnss_sysfs_destroy(priv);
	complete_all(&priv->unblock_shutdown);
	icnss_modem_ssr_unregister_notifier(priv);

	if (priv->msa0_dump)
		icnss_dump_unregister(priv->msa0_dump);

	set_bit(ICNSS_PDR_STOPPING, &priv->state);
	clear_bit(ICNSS_PDR_ONLINE, &priv->state);
	clear_bit(ICNSS_PDR_REGISTERED, &priv->state);
	icnss_pdr_stop(&priv->pdr);

	icnss_unregister_fw_service(priv);
	if (priv->event_wq)
		flush_workqueue(priv->event_wq);
	if (priv->fw_early_crash_irq)
		devm_free_irq(&pdev->dev, priv->fw_early_crash_irq, priv);
	if (priv->fw_error_fatal_irq)
		devm_free_irq(&pdev->dev, priv->fw_error_fatal_irq, priv);
	if (priv->event_wq)
		destroy_workqueue(priv->event_wq);

	if (test_and_clear_bit(ICNSS_PD_RESTART, &priv->state))
		icnss_wake_put(&priv->wake, &pdev->dev);
	device_init_wakeup(&pdev->dev, false);

	icnss_hw_power_off(priv);
	icnss_assign_msa_perm_all(priv, ICNSS_MSA_PERM_HLOS_ALL);
	clear_bit(ICNSS_MSA0_ASSIGNED, &priv->state);

	dev_set_drvdata(&pdev->dev, NULL);
}

static int icnss_pm_suspend(struct device *dev)
{
	struct icnss_priv *priv = icnss_get_priv(dev);
	int ret = 0;

	if (!priv)
		return -EINVAL;

	if (priv->ops && priv->ops->pm_suspend &&
	    test_bit(ICNSS_DRIVER_PROBED, &priv->state))
		ret = priv->ops->pm_suspend(dev);

	if (!ret) {
		icnss_qdss_clk_suspend(priv);
		set_bit(ICNSS_PM_SUSPEND, &priv->state);
	}

	return ret;
}

static int icnss_pm_resume(struct device *dev)
{
	struct icnss_priv *priv = icnss_get_priv(dev);
	int ret;

	if (!priv)
		return -EINVAL;

	ret = icnss_qdss_clk_resume(priv);
	if (ret)
		return ret;

	if (priv->ops && priv->ops->pm_resume &&
	    test_bit(ICNSS_DRIVER_PROBED, &priv->state))
		ret = priv->ops->pm_resume(dev);

	if (!ret)
		clear_bit(ICNSS_PM_SUSPEND, &priv->state);

	return ret;
}

static int icnss_pm_suspend_noirq(struct device *dev)
{
	struct icnss_priv *priv = icnss_get_priv(dev);
	int ret = 0;

	if (!priv)
		return -EINVAL;

	if (priv->ops && priv->ops->suspend_noirq &&
	    test_bit(ICNSS_DRIVER_PROBED, &priv->state))
		ret = priv->ops->suspend_noirq(dev);

	if (!ret)
		set_bit(ICNSS_PM_SUSPEND_NOIRQ, &priv->state);
	else if (ret == -EAGAIN)
		pm_wakeup_dev_event(dev, 50, false);

	return ret;
}

static int icnss_pm_resume_noirq(struct device *dev)
{
	struct icnss_priv *priv = icnss_get_priv(dev);
	int ret = 0;

	if (!priv)
		return -EINVAL;

	if (priv->ops && priv->ops->resume_noirq &&
	    test_bit(ICNSS_DRIVER_PROBED, &priv->state))
		ret = priv->ops->resume_noirq(dev);

	if (!ret)
		clear_bit(ICNSS_PM_SUSPEND_NOIRQ, &priv->state);

	return ret;
}

static const struct dev_pm_ops icnss_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(icnss_pm_suspend, icnss_pm_resume)
	NOIRQ_SYSTEM_SLEEP_PM_OPS(icnss_pm_suspend_noirq, icnss_pm_resume_noirq)
};

static const struct of_device_id icnss_dt_match[] = {
	{ .compatible = "qcom,sm8150-icnss" },
	{ .compatible = "qcom,icnss" },
	{ .compatible = "" }
};
MODULE_DEVICE_TABLE(of, icnss_dt_match);

static struct platform_driver icnss_driver = {
	.probe = icnss_probe,
	.remove = icnss_remove,
	.shutdown = icnss_shutdown,
	.driver = {
		.name = "icnss",
		.pm = pm_sleep_ptr(&icnss_pm_ops),
		.of_match_table = icnss_dt_match,
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
};
module_platform_driver(icnss_driver);

MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("Qualcomm SM8150 integrated WLAN platform driver");
