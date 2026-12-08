/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _ICNSS_WAKE_H_
#define _ICNSS_WAKE_H_

#include <linux/device.h>
#include <linux/pm_wakeup.h>
#include <linux/spinlock.h>

struct icnss_wake {
	spinlock_t lock;
	unsigned int users;
};

static inline bool icnss_wake_get(struct icnss_wake *wake, struct device *dev)
{
	guard(spinlock_irqsave)(&wake->lock);
	if (wake->users++)
		return false;

	pm_stay_awake(dev);
	return true;
}

static inline bool icnss_wake_put(struct icnss_wake *wake, struct device *dev)
{
	guard(spinlock_irqsave)(&wake->lock);
	if (WARN_ON_ONCE(!wake->users) || --wake->users)
		return false;

	pm_relax(dev);
	return true;
}

#endif /* _ICNSS_WAKE_H_ */
