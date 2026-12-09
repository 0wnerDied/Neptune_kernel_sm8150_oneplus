/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __WCD934X_WDSP_H
#define __WCD934X_WDSP_H

#include <linux/types.h>

struct device;
struct spi_driver;
struct wcd934x_wdsp;
struct wcd934x_wdsp_spi;

extern struct spi_driver wcd934x_wdsp_spi_driver;

int wcd934x_wdsp_spi_prepare(struct wcd934x_wdsp_spi *bus);
void wcd934x_wdsp_spi_unprepare(struct wcd934x_wdsp_spi *bus);
int wcd934x_wdsp_spi_read(void *ctx, u32 addr, void *buf, size_t len);
int wcd934x_wdsp_spi_write(void *ctx, u32 addr, const void *buf, size_t len);

int wcd934x_wdsp_bind(struct device *dev, struct wcd934x_wdsp **out);
void wcd934x_wdsp_unbind(struct wcd934x_wdsp *dsp);
int wcd934x_wdsp_rco_get(struct device *dev);
void wcd934x_wdsp_rco_put(struct device *dev);

#endif
