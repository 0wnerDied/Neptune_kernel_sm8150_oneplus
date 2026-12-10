/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _QCOM_GLINK_SPI_INTERNAL_H
#define _QCOM_GLINK_SPI_INTERNAL_H

#include <linux/kref.h>
#include <linux/list.h>
#include <linux/miscdevice.h>
#include <linux/mutex.h>
#include <linux/sizes.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <linux/xarray.h>

#include <linux/rpmsg/qcom_glink_spi.h>

#define WDSP_CHANNEL_COUNT	4
#define WDSP_REPLY_COUNT	3
#define WDSP_REPLY_MAX		SZ_4K
#define WDSP_WRITE_MAX		SZ_256K

struct glink_spi_fifo {
	u32 base;
	u32 pos;
	u32 local_reg;
	u32 peer_reg;
};

enum glink_spi_channel_state {
	GLINK_SPI_CLOSED,
	GLINK_SPI_OPENING,
	GLINK_SPI_OPENED,
	GLINK_SPI_CLOSING,
};

struct glink_spi_channel {
	struct xarray rx_intents;
	struct xarray tx_intents;
	unsigned int rx_count;
	unsigned int tx_count;
	u32 next_intent;
	u16 lcid;
	u16 rcid;
	bool intent_pending;
	enum glink_spi_channel_state state;
};

struct wdsp_graph_tx {
	struct list_head node;
	unsigned long deadline;
	unsigned int channel;
	unsigned int len;
	bool requested;
	bool denied;
	u8 data[];
};

struct wdsp_graph_reply {
	unsigned int len;
	u8 data[WDSP_REPLY_MAX];
};

struct qcom_glink_spi {
	struct device *dev;
	const struct qcom_glink_spi_ops *ops;
	void *ctx;
	struct miscdevice misc;
	struct kref ref;

	/* Serializes wire I/O, protocol state and graph queues. */
	struct mutex lock;
	struct delayed_work work;
	wait_queue_head_t wait;
	atomic_t notified;
	unsigned long poll_until;

	bool running;
	bool dead;
	unsigned int generation;
	unsigned int ready_channels;
	u32 features;
	u32 fifo_size;
	u16 next_lcid;
	struct glink_spi_fifo rx;
	struct glink_spi_fifo tx;
	struct glink_spi_channel channel[WDSP_CHANNEL_COUNT];

	struct list_head pending;
	unsigned int pending_count;
	unsigned int pending_bytes;
	struct wdsp_graph_reply reply[WDSP_REPLY_COUNT];
	unsigned int reply_head;
	unsigned int reply_count;
};

int glink_spi_channel_index(const char *name);
void glink_spi_put(struct qcom_glink_spi *glink);
void qcom_wdsp_graph_reply(struct qcom_glink_spi *glink, const void *data,
			   unsigned int len);
void qcom_wdsp_graph_tx_done(struct qcom_glink_spi *glink,
			     struct wdsp_graph_tx *tx);
int qcom_wdsp_graph_register(struct qcom_glink_spi *glink);

#endif /* _QCOM_GLINK_SPI_INTERNAL_H */
