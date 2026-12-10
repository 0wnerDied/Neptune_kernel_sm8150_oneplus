// SPDX-License-Identifier: GPL-2.0-only

#include <linux/device.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/jiffies.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#include "tsens.h"

#define TSENS_FIRST_ROUND_COMPLETE	BIT(3)
#define TSENS_CRITICAL_INT_EN		BIT(2)
#define TSENS_RECOVERY_US		2500
#define SM8150_TSENS_CONTROLLERS		2

struct tsens_recovery {
	struct list_head node;
	struct tsens_priv *priv;
	unsigned int irq_enable;
	unsigned int nregs;
	bool restore_pending;
	struct reg_sequence regs[] __counted_by(nregs);
};

static LIST_HEAD(tsens_controllers);
static DEFINE_MUTEX(tsens_recovery_mutex);
static unsigned long tsens_next_recovery;

static void tsens_recovery_worker(struct work_struct *work);
static DECLARE_DELAYED_WORK(tsens_recovery_work, tsens_recovery_worker);

void tsens_recovery_lock(struct tsens_priv *priv)
{
	if (priv->recovery)
		mutex_lock(&tsens_recovery_mutex);
}

void tsens_recovery_unlock(struct tsens_priv *priv)
{
	if (priv->recovery)
		mutex_unlock(&tsens_recovery_mutex);
}

bool tsens_recovery_blocked(struct tsens_priv *priv)
{
	return priv->recovery && priv->recovery->restore_pending;
}

static int tsens_first_round_complete(struct tsens_priv *priv)
{
	unsigned int val;
	int ret;

	ret = regmap_read(priv->tm_map, priv->fields[TRDY].reg, &val);
	return ret ? ret : !!(val & TSENS_FIRST_ROUND_COMPLETE);
}

static void tsens_schedule_recovery(void)
{
	unsigned long now = jiffies;
	unsigned long delay = usecs_to_jiffies(TSENS_RECOVERY_US);

	if (list_count_nodes(&tsens_controllers) != SM8150_TSENS_CONTROLLERS)
		return;
	if (time_before(now, tsens_next_recovery))
		delay = max(delay, tsens_next_recovery - now);

	queue_delayed_work(system_freezable_wq, &tsens_recovery_work, delay);
}

int tsens_recovery_check(struct tsens_priv *priv)
{
	int ready;

	if (!priv->recovery)
		return 0;
	if (tsens_recovery_blocked(priv))
		return -EAGAIN;

	ready = tsens_first_round_complete(priv);
	if (ready < 0)
		return ready;
	if (!ready) {
		tsens_schedule_recovery();
		return -EAGAIN;
	}

	return 0;
}

static int tsens_save_tm(struct tsens_recovery *recovery)
{
	struct tsens_priv *priv = recovery->priv;
	int ret;

	for (unsigned int i = 0; i < recovery->nregs; i++) {
		ret = regmap_read(priv->tm_map, recovery->regs[i].reg,
				  &recovery->regs[i].def);
		if (ret)
			return ret;
	}

	return regmap_field_read(priv->rf[INT_EN], &recovery->irq_enable);
}

static void tsens_restore_tm(void)
{
	struct tsens_recovery *recovery;

	list_for_each_entry(recovery, &tsens_controllers, node) {
		struct tsens_priv *priv = recovery->priv;
		int ret;

		if (!recovery->restore_pending)
			continue;

		ret = regmap_field_write(priv->rf[INT_EN], 0);
		if (!ret)
			ret = regmap_multi_reg_write(priv->tm_map, recovery->regs,
						     recovery->nregs);
		if (!ret)
			ret = regmap_field_write(priv->rf[INT_EN], recovery->irq_enable);
		if (ret) {
			dev_err_ratelimited(priv->dev, "failed to restore TSENS: %d\n", ret);
			tsens_schedule_recovery();
			continue;
		}

		recovery->restore_pending = false;
	}
}

static void tsens_recovery_worker(struct work_struct *work)
{
	struct tsens_recovery *recovery;
	struct tsens_priv *unready = NULL;
	unsigned int val;
	int ret;

	guard(mutex)(&tsens_recovery_mutex);
	if (list_count_nodes(&tsens_controllers) != SM8150_TSENS_CONTROLLERS)
		return;

	tsens_next_recovery = jiffies + HZ;
	list_for_each_entry(recovery, &tsens_controllers, node) {
		if (recovery->restore_pending) {
			tsens_restore_tm();
			return;
		}
	}

	list_for_each_entry(recovery, &tsens_controllers, node) {
		ret = tsens_first_round_complete(recovery->priv);
		if (ret < 0)
			return;
		if (!ret && !unready)
			unready = recovery->priv;
	}
	if (!unready)
		return;

	list_for_each_entry(recovery, &tsens_controllers, node) {
		ret = tsens_save_tm(recovery);
		if (ret)
			return;
	}

	list_for_each_entry(recovery, &tsens_controllers, node)
		recovery->restore_pending = true;

	/* The unresponsive TM bank must accept an interrupt register write. */
	ret = regmap_field_force_write(unready->rf[INT_EN], TSENS_CRITICAL_INT_EN);
	if (!ret)
		ret = regmap_field_read_poll_timeout(unready->rf[INT_EN], val,
						    val == TSENS_CRITICAL_INT_EN,
						    100, TSENS_RECOVERY_US);
	if (!ret && IS_REACHABLE(CONFIG_QCOM_SCM))
		ret = qcom_scm_tsens_reinit();
	if (ret)
		dev_err_ratelimited(unready->dev, "failed to reset TSENS: %d\n", ret);

	/* Secure firmware restores SROT. Linux owns both TM banks. */
	tsens_restore_tm();
}

int tsens_recovery_prepare(struct tsens_priv *priv)
{
	struct tsens_recovery *recovery;
	struct device *dev = priv->dev;
	unsigned int nregs;

	if (!IS_REACHABLE(CONFIG_QCOM_SCM) ||
	    !of_device_is_compatible(dev->of_node, "qcom,sm8150-tsens") ||
	    !of_property_read_bool(dev->of_node, "qcom,tsens-reinit-wa"))
		return 0;
	if (priv->num_sensors > priv->feat->max_sensors)
		return -EINVAL;

	nregs = 2 * priv->num_sensors + 2;
	recovery = devm_kzalloc(dev, struct_size(recovery, regs, nregs), GFP_KERNEL);
	if (!recovery)
		return -ENOMEM;

	recovery->priv = priv;
	recovery->nregs = nregs;
	for (unsigned int i = 0; i < priv->num_sensors; i++) {
		u32 id = priv->sensor[i].hw_id;

		recovery->regs[2 * i].reg = priv->fields[LOW_THRESH_0 + id].reg;
		recovery->regs[2 * i + 1].reg = priv->fields[CRIT_THRESH_0 + id].reg;
	}
	recovery->regs[nregs - 2].reg = priv->fields[LOW_INT_MASK_0].reg;
	recovery->regs[nregs - 1].reg = priv->fields[CRIT_INT_MASK_0].reg;
	priv->recovery = recovery;

	return 0;
}

static void tsens_recovery_unregister(void *data)
{
	struct tsens_recovery *recovery = data;
	bool last;

	scoped_guard(mutex, &tsens_recovery_mutex) {
		list_del(&recovery->node);
		last = list_empty(&tsens_controllers);
	}
	if (last) {
		cancel_delayed_work_sync(&tsens_recovery_work);
		guard(mutex)(&tsens_recovery_mutex);
		tsens_schedule_recovery();
	}
}

int tsens_recovery_register(struct tsens_priv *priv)
{
	struct tsens_recovery *recovery = priv->recovery;

	if (!recovery)
		return 0;

	scoped_guard(mutex, &tsens_recovery_mutex) {
		if (list_empty(&tsens_controllers))
			tsens_next_recovery = jiffies;
		list_add_tail(&recovery->node, &tsens_controllers);
		tsens_schedule_recovery();
	}

	return devm_add_action_or_reset(priv->dev, tsens_recovery_unregister, recovery);
}

void tsens_recovery_remove(struct tsens_priv *priv)
{
	if (priv->recovery)
		devm_release_action(priv->dev, tsens_recovery_unregister, priv->recovery);
}
