/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_RPMSG_QCOM_GLINK_SPI_H
#define _LINUX_RPMSG_QCOM_GLINK_SPI_H

#include <linux/types.h>

struct device;
struct qcom_glink_spi;

/* Read and write aligned 32-bit WDSP memory in sleepable context. */
struct qcom_glink_spi_ops {
	int (*read)(void *ctx, u32 addr, void *buf, size_t len);
	int (*write)(void *ctx, u32 addr, const void *buf, size_t len);
};

struct qcom_glink_spi *
qcom_glink_spi_register(struct device *dev,
			const struct qcom_glink_spi_ops *ops, void *ctx);
/* Serialize start, stop and unregister with DSP boot and shutdown. */
int qcom_glink_spi_start(struct qcom_glink_spi *glink);
/* May be called in IRQ context. */
void qcom_glink_spi_notify(struct qcom_glink_spi *glink);
void qcom_glink_spi_stop(struct qcom_glink_spi *glink);
/* Quiesce the IRQ before unregistering. */
void qcom_glink_spi_unregister(struct qcom_glink_spi *glink);

#endif /* _LINUX_RPMSG_QCOM_GLINK_SPI_H */
