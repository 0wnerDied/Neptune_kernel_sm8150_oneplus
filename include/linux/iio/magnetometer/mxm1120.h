/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_IIO_MAGNETOMETER_MXM1120_H
#define _LINUX_IIO_MAGNETOMETER_MXM1120_H

#include <linux/errno.h>
#include <linux/kconfig.h>

struct device;
struct iio_channel;

#if IS_REACHABLE(CONFIG_MXM1120)
int devm_mxm1120_get_window_irq(struct device *dev, struct iio_channel *chan);
int mxm1120_set_window(struct iio_channel *chan, int low, int high);
#else
static inline int devm_mxm1120_get_window_irq(struct device *dev,
					      struct iio_channel *chan)
{
	return -EOPNOTSUPP;
}

static inline int mxm1120_set_window(struct iio_channel *chan, int low, int high)
{
	return -EOPNOTSUPP;
}
#endif

#endif
