/* SPDX-License-Identifier: GPL-2.0 */

#ifndef __WCD934X_H__
#define __WCD934X_H__
#include <linux/clk.h>
#include <linux/gpio/consumer.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/regmap.h>
#include <linux/slimbus.h>

enum wcd934x_ssr_event {
	WCD934X_SSR_DOWN,
	WCD934X_SSR_PRE_SYNC,
	WCD934X_SSR_UP,
};

/**
 * struct wcd934x_ddata - wcd934x driver data
 *
 * @irq_data:	wcd934x irq_chip data
 * @regmap:	wcd934x regmap pointer
 * @extclk:	External clock
 * @reset_gpio:	Optional codec hardware reset GPIO
 * @dev:	device instance of wcd934x slim device
 * @ssr_lock:	Serializes SLIMbus status transitions across DSP restarts
 * @ssr_notifier:	Notifies child drivers of SLIMbus down/up events
 * @irq:	irq for wcd934x
 * @initialized:	Whether regmap, IRQ chip and child devices were created
 * @slim_up:	Whether the codec is currently reachable on SLIMbus
 */
struct wcd934x_ddata {
	struct regmap_irq_chip_data *irq_data;
	struct regmap *regmap;
	struct clk *extclk;
	struct gpio_desc *reset_gpio;
	struct device *dev;
	struct mutex ssr_lock;
	struct blocking_notifier_head ssr_notifier;
	int irq;
	bool initialized;
	bool slim_up;
};

#endif /* __WCD934X_H__ */
