// SPDX-License-Identifier: GPL-2.0-only
/* CDSP resource manager messages for SM8150 CX, CPU L3 and cooling. */

#include <linux/module.h>
#include <linux/overflow.h>
#include <linux/property.h>
#include <linux/rpmsg.h>
#include <linux/slab.h>
#include <linux/thermal.h>
#include <linux/unaligned.h>

#include "npu.h"

enum npu_rm_feature {
	RM_L3 = 1,
	RM_LIMIT_ACK = 4,
	RM_LIMIT = 5,
	RM_ACTIVITY = 6,
	RM_ACTIVITY_ACK = 7,
	RM_CORNER = 8,
	RM_CORNER_ACK = 9,
	RM_THERMAL = 10,
	RM_VERSION = 12,
};

enum npu_rm_cooler {
	RM_HVX,
	RM_CDSP,
	RM_NUM_COOLERS,
};

#define RM_MAX_COOLING_STATE	10

struct npu_rm {
	struct rpmsg_driver driver;
	struct npu *npu;
	struct rpmsg_device *rpdev;
	struct icc_path *l3;
	struct work_struct l3_work;
	/* Pin the endpoint during a request, including the bounded wait. */
	struct mutex tx;
	/* The GLINK receive callback runs in atomic context. */
	spinlock_t lock;
	struct completion done;
	enum npu_rm_feature expected;
	u32 l3_peak;
	u32 corner;
	u32 allowed;
	u32 limit;
	u16 cooling[RM_NUM_COOLERS];
	u32 applied;
	bool pending;
	bool ready;
};

static const struct rpmsg_device_id npu_rm_ids[] = {
	{ .name = "cdsprmglink-apps-dsp" },
	{ .name = "" },
};
MODULE_DEVICE_TABLE(rpmsg, npu_rm_ids);

static int npu_rm_send(struct npu_rm *rm, enum npu_rm_feature type, u32 value,
		       enum npu_rm_feature expected)
{
	__le32 msg[] = { cpu_to_le32(type), cpu_to_le32(value), cpu_to_le32(12) };
	int ret;

	lockdep_assert_held(&rm->tx);
	if (!rm->rpdev)
		return -ENODEV;

	scoped_guard(spinlock_irqsave, &rm->lock) {
		if (!rm->ready)
			return -ENOTCONN;
		rm->expected = expected;
		reinit_completion(&rm->done);
	}

	ret = rpmsg_trysend(rm->rpdev->ept, msg, sizeof(msg));
	if (!ret && expected && !wait_for_completion_timeout(&rm->done, msecs_to_jiffies(1000)))
		ret = -ETIMEDOUT;

	if (ret && type != RM_THERMAL) {
		/* Replies have no transaction ID. Quarantine late acknowledgements. */
		guard(spinlock_irqsave)(&rm->lock);
		rm->expected = 0;
		rm->ready = false;
	}
	return ret;
}

u32 npu_rm_limit(struct npu *npu)
{
	struct npu_rm *rm = npu->rm;

	guard(spinlock_irqsave)(&rm->lock);
	return rm->ready ? rm->limit : npu->levels[0].corner;
}

u32 npu_rm_corner(struct npu *npu, u32 corner)
{
	struct npu_rm *rm = npu->rm;
	u32 fallback = npu->levels[0].corner;
	int ret;

	guard(mutex)(&rm->tx);
	if (corner && corner == rm->corner)
		return min(corner, npu_rm_limit(npu));

	if (!corner || corner > rm->corner) {
		ret = npu_rm_send(rm, RM_CORNER, corner, RM_CORNER_ACK);
		if (!ret)
			corner = min(corner, READ_ONCE(rm->allowed));
	} else {
		ret = npu_rm_send(rm, RM_CORNER, corner, 0);
	}
	rm->corner = ret ? 0 : corner;
	return ret ? fallback : min(corner, npu_rm_limit(npu));
}

void npu_rm_activity(struct npu *npu, bool active)
{
	struct npu_rm *rm = npu->rm;

	guard(mutex)(&rm->tx);
	if (npu_rm_send(rm, RM_ACTIVITY, active, active ? RM_ACTIVITY_ACK : 0))
		schedule_work(&npu->update_work);
}

static int npu_rm_apply_cooling(struct npu_rm *rm)
{
	/* One packet carries the HVX and CDSP limits as little-endian halfwords. */
	u32 value = rm->cooling[RM_HVX] | (u32)rm->cooling[RM_CDSP] << 16;
	int ret;

	lockdep_assert_held(&rm->tx);
	if (value == rm->applied)
		return 0;

	ret = npu_rm_send(rm, RM_THERMAL, value, 0);
	if (!ret)
		WRITE_ONCE(rm->applied, value);
	return ret;
}

static int npu_rm_get_max_state(struct thermal_cooling_device *cdev, unsigned long *state)
{
	*state = RM_MAX_COOLING_STATE;
	return 0;
}

static int npu_rm_get_cur_state(struct thermal_cooling_device *cdev, unsigned long *state)
{
	struct npu_rm *rm = cdev->devdata;

	*state = (u16)(READ_ONCE(rm->applied) >> (cdev->cdev_id * 16));
	return 0;
}

static int npu_rm_set_cur_state(struct thermal_cooling_device *cdev, unsigned long state)
{
	struct npu_rm *rm = cdev->devdata;

	if (state > RM_MAX_COOLING_STATE)
		return -EINVAL;

	guard(mutex)(&rm->tx);
	if (!rm->rpdev)
		return -ENODEV;
	rm->cooling[cdev->cdev_id] = state;
	return npu_rm_apply_cooling(rm);
}

static const struct thermal_cooling_device_ops npu_rm_cooling_ops = {
	.get_max_state = npu_rm_get_max_state,
	.get_cur_state = npu_rm_get_cur_state,
	.set_cur_state = npu_rm_set_cur_state,
};

void npu_rm_ack(struct npu *npu, u32 corner)
{
	struct npu_rm *rm = npu->rm;
	u32 limit;

	guard(mutex)(&rm->tx);
	/* RM_VERSION schedules this work after early thermal trips. */
	npu_rm_apply_cooling(rm);
	scoped_guard(spinlock_irqsave, &rm->lock) {
		if (!rm->pending)
			return;
		rm->pending = false;
		limit = rm->limit;
	}
	npu_rm_send(rm, RM_LIMIT_ACK, corner <= limit ? limit : 0, 0);
}

static void npu_rm_update_l3(struct work_struct *work)
{
	struct npu_rm *rm = container_of(work, struct npu_rm, l3_work);
	u32 peak;
	int ret;

	scoped_guard(spinlock_irqsave, &rm->lock)
		peak = rm->l3_peak;

	ret = icc_set_bw(rm->l3, 0, peak);
	if (ret)
		dev_warn_ratelimited(rm->npu->dev, "CDSP L3 vote failed: %d\n", ret);
}

static int npu_rm_receive(struct rpmsg_device *rpdev, void *data, int len, void *priv, u32 src)
{
	struct npu_rm *rm = dev_get_drvdata(&rpdev->dev);
	u32 type, value, peak;

	/* CDSP sends a union holding up to three words followed by its size. */
	if (!rm || len < (int)(5 * sizeof(u32)))
		return -EINVAL;

	type = get_unaligned_le32(data);
	value = get_unaligned_le32(data + sizeof(u32));
	guard(spinlock_irqsave)(&rm->lock);
	if (rm->rpdev != rpdev)
		return -ENODEV;

	switch (type) {
	case RM_L3:
		if (!rm->l3)
			break;
		/* CDSP requests kHz on the 16-byte OSM L3 port. */
		if (check_mul_overflow(value, 16U, &peak))
			return -ERANGE;
		rm->l3_peak = peak;
		schedule_work(&rm->l3_work);
		break;
	case RM_VERSION:
		rm->ready = value != 0;
		schedule_work(&rm->npu->update_work);
		break;
	case RM_LIMIT:
		if (value > 8)
			return -EINVAL;
		rm->limit = value;
		rm->pending = true;
		schedule_work(&rm->npu->update_work);
		break;
	case RM_CORNER_ACK:
	case RM_ACTIVITY_ACK:
		if (type == rm->expected) {
			WRITE_ONCE(rm->allowed, value <= 8 ? value : 0);
			rm->expected = 0;
			complete(&rm->done);
		}
		break;
	default:
		break;
	}
	return 0;
}

static int npu_rm_probe(struct rpmsg_device *rpdev)
{
	static const char * const names[RM_NUM_COOLERS] = {
		[RM_HVX] = "hvx",
		[RM_CDSP] = "cdsp",
	};
	struct npu_rm *rm = container_of(rpdev->dev.driver, struct npu_rm, driver.drv);
	struct device *dev = &rpdev->dev;
	u32 cells;
	int i;

	scoped_guard(mutex, &rm->tx) {
		if (rm->rpdev)
			return -EBUSY;

		rm->l3 = dev->of_node ? devm_of_icc_get(dev, NULL) : NULL;
		if (IS_ERR(rm->l3)) {
			dev_warn(dev, "CDSP L3 path unavailable: %pe\n", rm->l3);
			rm->l3 = NULL;
		}
		scoped_guard(spinlock_irqsave, &rm->lock) {
			rm->rpdev = rpdev;
			rm->limit = 8;
		}
		dev_set_drvdata(dev, rm);
	}

	/* Cooling registration can invoke set_cur_state synchronously. */
	if (device_property_read_u32(dev, "#cooling-cells", &cells) || cells != 3)
		return 0;

	for (i = 0; i < ARRAY_SIZE(names); i++) {
		struct thermal_cooling_device *cdev;

		cdev = devm_thermal_of_cooling_device_register(dev, i, names[i], rm,
							       &npu_rm_cooling_ops);
		if (IS_ERR(cdev))
			dev_warn(dev, "cannot register %s cooler: %pe\n", names[i], cdev);
	}
	return 0;
}

static void npu_rm_remove(struct rpmsg_device *rpdev)
{
	struct npu_rm *rm = dev_get_drvdata(&rpdev->dev);

	guard(mutex)(&rm->tx);
	rm->corner = 0;
	memset(rm->cooling, 0, sizeof(rm->cooling));
	WRITE_ONCE(rm->applied, 0);
	scoped_guard(spinlock_irqsave, &rm->lock) {
		rm->rpdev = NULL;
		rm->ready = false;
		rm->pending = false;
		rm->expected = 0;
	}
	dev_set_drvdata(&rpdev->dev, NULL);
	cancel_work_sync(&rm->l3_work);
	schedule_work(&rm->npu->update_work);
}

int npu_rm_register(struct npu *npu)
{
	struct npu_rm *rm;

	rm = devm_kzalloc(npu->dev, sizeof(*rm), GFP_KERNEL);
	if (!rm)
		return -ENOMEM;

	npu->rm = rm;
	rm->npu = npu;
	mutex_init(&rm->tx);
	spin_lock_init(&rm->lock);
	init_completion(&rm->done);
	INIT_WORK(&rm->l3_work, npu_rm_update_l3);
	rm->driver.drv.name = "sm8150-npu-cdsprm";
	rm->driver.id_table = npu_rm_ids;
	rm->driver.probe = npu_rm_probe;
	rm->driver.remove = npu_rm_remove;
	rm->driver.callback = npu_rm_receive;
	return register_rpmsg_driver(&rm->driver);
}

void npu_rm_unregister(struct npu *npu)
{
	unregister_rpmsg_driver(&npu->rm->driver);
	cancel_work_sync(&npu->update_work);
	cancel_work_sync(&npu->fault_work);
}
