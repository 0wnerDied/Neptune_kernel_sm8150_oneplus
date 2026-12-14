// SPDX-License-Identifier: GPL-2.0-only
/* CDSP resource manager messages for SM8150 CX and CPU L3. */

#include <linux/module.h>
#include <linux/overflow.h>
#include <linux/rpmsg.h>
#include <linux/slab.h>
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
	RM_VERSION = 12,
};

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

	if (ret) {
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

void npu_rm_ack(struct npu *npu, u32 corner)
{
	struct npu_rm *rm = npu->rm;
	u32 limit;

	guard(mutex)(&rm->tx);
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
	struct npu_rm *rm = container_of(rpdev->dev.driver, struct npu_rm, driver.drv);

	guard(mutex)(&rm->tx);
	if (rm->rpdev)
		return -EBUSY;

	rm->l3 = rpdev->dev.of_node ? devm_of_icc_get(&rpdev->dev, NULL) : NULL;
	if (IS_ERR(rm->l3)) {
		dev_warn(&rpdev->dev, "CDSP L3 path unavailable: %pe\n", rm->l3);
		rm->l3 = NULL;
	}
	scoped_guard(spinlock_irqsave, &rm->lock) {
		rm->rpdev = rpdev;
		rm->limit = 8;
	}
	dev_set_drvdata(&rpdev->dev, rm);
	return 0;
}

static void npu_rm_remove(struct rpmsg_device *rpdev)
{
	struct npu_rm *rm = dev_get_drvdata(&rpdev->dev);

	guard(mutex)(&rm->tx);
	rm->corner = 0;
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
