// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2016-2018, The Linux Foundation. All rights reserved. */
/* Derived from Qualcomm's WCD SPI v2 transport. */

#include <linux/unaligned.h>
#include <linux/cleanup.h>
#include <linux/component.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/sizes.h>
#include <linux/spi/spi.h>
#include <linux/workqueue.h>

#include "wcd934x-wdsp.h"

#define WCD_SPI_NOP		0x00
#define WCD_SPI_MIO_WRITE	0x02
#define WCD_SPI_READ_STATUS	0x05
#define WCD_SPI_WRITE_ENABLE	0x06
#define WCD_SPI_FAST_READ	0x0b
#define WCD_SPI_REG_READ	0x81U
#define WCD_SPI_REG_WRITE	0x82
#define WCD_SPI_MIO_READ	0x83U
#define WCD_SPI_CLOCK_REQUEST	0xda

#define WCD_SPI_SLAVE_CONFIG	0x0c
#define WCD_SPI_SLAVE_TRNS_LEN	0x50
#define WCD_SPI_IPC_CTL_HOST	0x012014

#define WCD_SPI_ADDR_LIMIT	SZ_16M
#define WCD_SPI_WORD_SIZE	4
#define WCD_SPI_BURST_ALIGN	16
#define WCD_SPI_MAX_BURST	(SZ_64K - 32)
#define WCD_SPI_READ_HEADER	19
#define WCD_SPI_IDLE_MS		500

struct wcd934x_wdsp_spi {
	struct spi_device *spi;
	struct regmap *regmap;
	struct mutex lock; /* SPI buffers and codec clock requests. */
	struct delayed_work idle;
	unsigned long idle_deadline;
	size_t max_burst;
	u8 *tx;
	u8 *rx;
	bool clock_on;
	bool prepared;
};

static int wcd_spi_read_reply(struct wcd934x_wdsp_spi *bus, size_t tx_len,
			      size_t rx_len)
{
	struct spi_transfer xfer[] = {
		{ .tx_buf = bus->tx, .len = tx_len },
		{ .rx_buf = bus->rx, .len = rx_len },
	};

	return spi_sync_transfer(bus->spi, xfer, ARRAY_SIZE(xfer));
}

static int wcd_spi_reg_read(void *context, unsigned int reg,
			    unsigned int *val)
{
	struct wcd934x_wdsp_spi *bus = context;
	int ret;

	lockdep_assert_held(&bus->lock);
	put_unaligned_be32((WCD_SPI_REG_READ << 24) | (reg << 16), bus->tx);
	ret = wcd_spi_read_reply(bus, 4, 4);
	if (ret)
		return ret;

	*val = get_unaligned_be32(bus->rx);
	return 0;
}

static int wcd_spi_reg_write(void *context, unsigned int reg,
			     unsigned int val)
{
	struct wcd934x_wdsp_spi *bus = context;

	lockdep_assert_held(&bus->lock);
	bus->tx[0] = WCD_SPI_REG_WRITE;
	bus->tx[1] = reg;
	put_unaligned_be32(val, bus->tx + 2);
	return spi_write(bus->spi, bus->tx, 6);
}

static const struct regmap_config wcd_spi_regmap = {
	.reg_bits = 8,
	.val_bits = 32,
	.reg_stride = 4,
	.max_register = WCD_SPI_SLAVE_TRNS_LEN,
	.reg_read = wcd_spi_reg_read,
	.reg_write = wcd_spi_reg_write,
	.disable_locking = true,
};

static int wcd_spi_write_mem(struct wcd934x_wdsp_spi *bus, u32 addr,
			     const void *buf, size_t len)
{
	put_unaligned_be32((WCD_SPI_MIO_WRITE << 24) | addr, bus->tx);
	memcpy(bus->tx + sizeof(u32), buf, len);
	return spi_write(bus->spi, bus->tx, sizeof(u32) + len);
}

static int wcd_spi_read_mem(struct wcd934x_wdsp_spi *bus, u32 addr,
			    void *buf, size_t len)
{
	struct spi_transfer burst = {
		.tx_buf = bus->tx,
		.rx_buf = bus->rx,
		.len = WCD_SPI_READ_HEADER + len,
	};
	int ret;

	if (len == WCD_SPI_WORD_SIZE) {
		memset(bus->tx, 0, WCD_SPI_READ_HEADER);
		put_unaligned_be32((WCD_SPI_MIO_READ << 24) | addr, bus->tx);
		ret = wcd_spi_read_reply(bus, WCD_SPI_READ_HEADER, len);
		if (!ret)
			memcpy(buf, bus->rx, len);
	} else {
		memset(bus->tx, 0, burst.len);
		put_unaligned_be32((WCD_SPI_FAST_READ << 24) | addr, bus->tx);
		ret = spi_sync_transfer(bus->spi, &burst, 1);
		if (!ret)
			memcpy(buf, bus->rx + WCD_SPI_READ_HEADER, len);
	}

	return ret;
}

static int wcd_spi_opcode(struct wcd934x_wdsp_spi *bus, u8 op)
{
	bus->tx[0] = op;
	return spi_write(bus->spi, bus->tx, 1);
}

static int wcd_spi_clock_request(struct wcd934x_wdsp_spi *bus)
{
	static const u8 command[] = { WCD_SPI_CLOCK_REQUEST, 0xba, 0x80, 0 };
	struct spi_transfer transfer = {
		.tx_buf = bus->tx,
		.len = sizeof(command),
		.delay = { .value = 500, .unit = SPI_DELAY_UNIT_USECS },
	};
	int ret;

	if (bus->clock_on)
		return 0;

	ret = wcd_spi_opcode(bus, WCD_SPI_NOP);
	if (ret)
		return ret;

	memcpy(bus->tx, command, sizeof(command));
	ret = spi_sync_transfer(bus->spi, &transfer, 1);
	if (ret)
		return ret;

	ret = wcd_spi_opcode(bus, WCD_SPI_NOP);
	if (ret)
		return ret;

	bus->tx[0] = WCD_SPI_READ_STATUS;
	ret = wcd_spi_read_reply(bus, 1, 4);
	if (ret)
		return ret;
	if (!get_unaligned_be32(bus->rx))
		return -EIO;

	bus->clock_on = true;
	return 0;
}

static void wcd_spi_clock_release(struct wcd934x_wdsp_spi *bus)
{
	const __le32 release = cpu_to_le32(1);
	int ret;

	if (!bus->clock_on)
		return;

	ret = wcd_spi_write_mem(bus, WCD_SPI_IPC_CTL_HOST, &release, sizeof(release));
	bus->clock_on = false;
	if (ret)
		dev_warn_ratelimited(&bus->spi->dev,
				     "SPI clock release failed: %d\n", ret);
}

static void wcd_spi_idle(struct work_struct *work)
{
	struct wcd934x_wdsp_spi *bus =
		container_of(to_delayed_work(work), struct wcd934x_wdsp_spi, idle);
	unsigned long now;

	guard(mutex)(&bus->lock);
	now = jiffies;
	if (time_before(now, bus->idle_deadline))
		mod_delayed_work(system_freezable_wq, &bus->idle,
				 bus->idle_deadline - now);
	else
		wcd_spi_clock_release(bus);
}

int wcd934x_wdsp_spi_prepare(struct wcd934x_wdsp_spi *bus)
{
	int ret;

	guard(mutex)(&bus->lock);
	ret = wcd_spi_clock_request(bus);
	if (ret)
		return ret;

	ret = wcd_spi_opcode(bus, WCD_SPI_WRITE_ENABLE);
	if (!ret)
		ret = regmap_write(bus->regmap, WCD_SPI_SLAVE_CONFIG, 0x0f3d0800);
	if (!ret)
		ret = regmap_update_bits(bus->regmap, WCD_SPI_SLAVE_TRNS_LEN,
					 GENMASK(31, 16), GENMASK(31, 16));
	bus->prepared = !ret;
	if (ret)
		wcd_spi_clock_release(bus);

	return ret;
}

void wcd934x_wdsp_spi_unprepare(struct wcd934x_wdsp_spi *bus)
{
	cancel_delayed_work_sync(&bus->idle);
	guard(mutex)(&bus->lock);
	bus->prepared = false;
	wcd_spi_clock_release(bus);
}

static int wcd_spi_xfer(struct wcd934x_wdsp_spi *bus, u32 addr, void *rx,
			const void *tx, size_t len)
{
	size_t chunk;
	int ret;

	if (!len || !IS_ALIGNED(addr | len, WCD_SPI_WORD_SIZE) ||
	    addr >= WCD_SPI_ADDR_LIMIT || len > WCD_SPI_ADDR_LIMIT - addr)
		return -EINVAL;

	guard(mutex)(&bus->lock);
	if (!bus->prepared)
		return -ESHUTDOWN;

	ret = wcd_spi_clock_request(bus);
	if (ret)
		return ret;

	while (len) {
		chunk = WCD_SPI_WORD_SIZE;
		if (IS_ALIGNED(addr, WCD_SPI_BURST_ALIGN) &&
		    len >= WCD_SPI_BURST_ALIGN)
			chunk = round_down(min(len, bus->max_burst),
					   WCD_SPI_BURST_ALIGN);

		if (tx) {
			ret = wcd_spi_write_mem(bus, addr, tx, chunk);
			tx += chunk;
		} else {
			ret = wcd_spi_read_mem(bus, addr, rx, chunk);
			rx += chunk;
		}
		if (ret)
			break;

		addr += chunk;
		len -= chunk;
	}

	bus->idle_deadline = jiffies + msecs_to_jiffies(WCD_SPI_IDLE_MS);
	mod_delayed_work(system_freezable_wq, &bus->idle,
			 msecs_to_jiffies(WCD_SPI_IDLE_MS));
	return ret;
}

int wcd934x_wdsp_spi_read(void *ctx, u32 addr, void *buf, size_t len)
{
	return wcd_spi_xfer(ctx, addr, buf, NULL, len);
}

int wcd934x_wdsp_spi_write(void *ctx, u32 addr, const void *buf, size_t len)
{
	return wcd_spi_xfer(ctx, addr, NULL, buf, len);
}

static int wcd_spi_component_bind(struct device *dev, struct device *master,
				  void *data)
{
	struct wcd934x_wdsp_spi **bus = data;

	*bus = dev_get_drvdata(dev);
	return 0;
}

static void wcd_spi_component_unbind(struct device *dev, struct device *master,
				     void *data)
{
	struct wcd934x_wdsp_spi **bus = data;

	*bus = NULL;
}

static const struct component_ops wcd_spi_component_ops = {
	.bind = wcd_spi_component_bind,
	.unbind = wcd_spi_component_unbind,
};

static int wcd_spi_probe(struct spi_device *spi)
{
	struct wcd934x_wdsp_spi *bus;
	size_t limit;
	int ret;

	if (spi->mode & (SPI_CPOL | SPI_CPHA | SPI_3WIRE | SPI_LSB_FIRST))
		return -EINVAL;

	spi->bits_per_word = 8;
	ret = spi_setup(spi);
	if (ret)
		return ret;

	limit = min3(spi_max_transfer_size(spi), spi_max_message_size(spi),
		     (size_t)WCD_SPI_MAX_BURST + WCD_SPI_READ_HEADER);
	if (limit < WCD_SPI_READ_HEADER + WCD_SPI_BURST_ALIGN)
		return -EINVAL;

	bus = devm_kzalloc(&spi->dev, sizeof(*bus), GFP_KERNEL);
	if (!bus)
		return -ENOMEM;

	bus->tx = devm_kmalloc(&spi->dev, limit, GFP_KERNEL);
	bus->rx = devm_kmalloc(&spi->dev, limit, GFP_KERNEL);
	if (!bus->tx || !bus->rx)
		return -ENOMEM;

	bus->regmap = devm_regmap_init(&spi->dev, NULL, bus, &wcd_spi_regmap);
	if (IS_ERR(bus->regmap))
		return PTR_ERR(bus->regmap);

	bus->spi = spi;
	bus->max_burst = round_down(limit - WCD_SPI_READ_HEADER,
				    WCD_SPI_BURST_ALIGN);
	mutex_init(&bus->lock);
	INIT_DELAYED_WORK(&bus->idle, wcd_spi_idle);
	spi_set_drvdata(spi, bus);

	return component_add(&spi->dev, &wcd_spi_component_ops);
}

static void wcd_spi_remove(struct spi_device *spi)
{
	component_del(&spi->dev, &wcd_spi_component_ops);
}

static int wcd_spi_suspend(struct device *dev)
{
	struct wcd934x_wdsp_spi *bus = dev_get_drvdata(dev);

	cancel_delayed_work_sync(&bus->idle);
	guard(mutex)(&bus->lock);
	wcd_spi_clock_release(bus);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(wcd_spi_pm, wcd_spi_suspend, NULL);

static const struct of_device_id wcd_spi_of_match[] = {
	{ .compatible = "qcom,wcd9340-dsp-spi" },
	{ .compatible = "" },
};
MODULE_DEVICE_TABLE(of, wcd_spi_of_match);

static const struct spi_device_id wcd_spi_ids[] = {
	{ .name = "wcd9340-dsp-spi" },
	{ .name = "wcd934x-dsp-spi" },
	{ .name = "" },
};
MODULE_DEVICE_TABLE(spi, wcd_spi_ids);

struct spi_driver wcd934x_wdsp_spi_driver = {
	.driver = {
		.name = "wcd934x-dsp-spi",
		.of_match_table = wcd_spi_of_match,
		.pm = pm_sleep_ptr(&wcd_spi_pm),
	},
	.id_table = wcd_spi_ids,
	.probe = wcd_spi_probe,
	.remove = wcd_spi_remove,
};
