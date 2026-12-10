// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2018-2019, The Linux Foundation. All rights reserved.
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/slab.h>

#include "qcom_glink_spi_internal.h"

#define GLINK_SPI_ALIGNMENT	16
#define GLINK_SPI_FIFO_SIZE	SZ_1K
#define GLINK_SPI_FIFO_RESERVE	24
#define GLINK_SPI_FIFO_WAIT	1
#define GLINK_SPI_ADDR_MASK	GENMASK(23, 0)
#define GLINK_SPI_NAME_SIZE	32
#define GLINK_SPI_POLL_MS	25
#define GLINK_SPI_MAX_INTENTS	128
#define GLINK_SPI_VERSION_1	1
#define GLINK_SPI_INTENT_REUSE	BIT(0)

enum glink_spi_command {
	GLINK_SPI_VERSION		= 0,
	GLINK_SPI_VERSION_ACK		= 1,
	GLINK_SPI_OPEN			= 2,
	GLINK_SPI_CLOSE			= 3,
	GLINK_SPI_OPEN_ACK		= 4,
	GLINK_SPI_CLOSE_ACK		= 5,
	GLINK_SPI_INTENT		= 6,
	GLINK_SPI_RX_DONE		= 7,
	GLINK_SPI_RX_DONE_REUSE		= 8,
	GLINK_SPI_RX_INTENT_REQ		= 9,
	GLINK_SPI_RX_INTENT_REQ_ACK	= 10,
	GLINK_SPI_TX_DATA		= 11,
	GLINK_SPI_TX_DATA_CONT		= 12,
	GLINK_SPI_READ_NOTIF		= 13,
	GLINK_SPI_SIGNALS		= 14,
	GLINK_SPI_TX_SHORT_DATA		= 17,
};

struct glink_spi_msg {
	__le16 cmd;
	__le16 param1;
	__le32 param2;
	__le32 param3;
	__le32 param4;
};

struct glink_spi_intent_desc {
	__le32 size;
	__le32 id;
	__le64 addr;
};

struct glink_spi_data_desc {
	__le32 chunk;
	__le32 left;
	__le64 addr;
};

static_assert(sizeof(struct glink_spi_msg) == GLINK_SPI_ALIGNMENT);
static_assert(sizeof(struct glink_spi_intent_desc) == GLINK_SPI_ALIGNMENT);
static_assert(sizeof(struct glink_spi_data_desc) == GLINK_SPI_ALIGNMENT);

struct glink_spi_rx_intent {
	u32 size;
	u32 offset;
	u32 left;
	bool reusable;
	u8 data[];
};

struct glink_spi_tx_intent {
	u32 size;
	u32 addr;
	bool busy;
};

static const struct {
	const char *name;
	unsigned int size;
	unsigned int count;
} wdsp_channels[] = {
	{ "g_glink_ctrl", SZ_1K, 1 },
	{ "g_glink_persistent_data_nild", SZ_1K, 5 },
	{ "g_glink_persistent_data_ild", SZ_1K, 5 },
	{ "g_glink_audio_data", SZ_4K, 2 },
};

static_assert(ARRAY_SIZE(wdsp_channels) == WDSP_CHANNEL_COUNT);

int glink_spi_channel_index(const char *name)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(wdsp_channels); i++) {
		if (!strcmp(name, wdsp_channels[i].name))
			return i;
	}

	return -ENOENT;
}

static bool glink_spi_valid_addr(u32 addr, u32 len)
{
	return IS_ALIGNED(addr | len, sizeof(u32)) &&
	       addr <= GLINK_SPI_ADDR_MASK &&
	       len <= GLINK_SPI_ADDR_MASK + 1 - addr;
}

static int glink_spi_read_pointer(struct qcom_glink_spi *glink, u32 reg,
				  u32 *addr)
{
	__le32 val;
	int ret;

	ret = glink->ops->read(glink->ctx, reg, &val, sizeof(val));
	if (ret)
		return ret;

	*addr = le32_to_cpu(val) & GLINK_SPI_ADDR_MASK;
	return 0;
}

static int glink_spi_set_pointer(struct qcom_glink_spi *glink,
				 struct glink_spi_fifo *fifo, u32 addr)
{
	__le32 val = cpu_to_le32(addr);
	int ret;

	ret = glink->ops->write(glink->ctx, fifo->local_reg, &val, sizeof(val));
	if (ret)
		return ret;

	fifo->pos = addr;
	return 0;
}

static u32 glink_spi_fifo_distance(u32 size, u32 from, u32 to)
{
	return to >= from ? to - from : size - (from - to);
}

/* Return the bytes from the local pointer to the remote pointer. */
static int glink_spi_fifo_avail(struct qcom_glink_spi *glink,
				struct glink_spi_fifo *fifo, u32 *avail)
{
	u32 size = glink->fifo_size;
	u32 peer;
	u32 base;
	int ret;

	if (!fifo->base) {
		ret = glink_spi_read_pointer(glink, fifo->local_reg, &base);
		if (ret)
			return ret;
		if (!base)
			return GLINK_SPI_FIFO_WAIT;
		if (!IS_ALIGNED(base, GLINK_SPI_ALIGNMENT) ||
		    !glink_spi_valid_addr(base, size))
			return -EPROTO;

		fifo->base = base;
		fifo->pos = base;
	}

	ret = glink_spi_read_pointer(glink, fifo->peer_reg, &peer);
	if (ret)
		return ret;
	if (!peer)
		return GLINK_SPI_FIFO_WAIT;
	if (peer < fifo->base || peer - fifo->base >= size ||
	    !IS_ALIGNED(peer, GLINK_SPI_ALIGNMENT))
		return -EPROTO;

	*avail = glink_spi_fifo_distance(size, fifo->pos, peer);
	return 0;
}

static int glink_spi_transmit(struct qcom_glink_spi *glink, const void *frame,
			      u32 len, u32 addr, const void *data, u32 chunk)
{
	struct glink_spi_fifo *fifo = &glink->tx;
	u32 end;
	u32 first;
	u32 avail;
	int ret;

	ret = glink_spi_fifo_avail(glink, fifo, &avail);
	if (ret)
		return ret;

	if (!avail)
		avail = glink->fifo_size;
	if (avail < len + GLINK_SPI_FIFO_RESERVE)
		return GLINK_SPI_FIFO_WAIT;

	if (chunk) {
		ret = glink->ops->write(glink->ctx, addr, data, chunk);
		if (ret)
			return ret;
	}

	end = fifo->base + glink->fifo_size;
	first = min(len, end - fifo->pos);
	ret = glink->ops->write(glink->ctx, fifo->pos, frame, first);
	if (ret)
		return ret;

	if (first < len) {
		ret = glink->ops->write(glink->ctx, fifo->base,
					frame + first, len - first);
		if (ret)
			return ret;
	}

	return glink_spi_set_pointer(glink, fifo,
				     len < end - fifo->pos ?
				     fifo->pos + len : fifo->base + len - first);
}

static int glink_spi_control(struct qcom_glink_spi *glink, const void *frame,
			     u32 len)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(200);
	int ret;

	do {
		ret = glink_spi_transmit(glink, frame, len, 0, NULL, 0);
		if (ret != GLINK_SPI_FIFO_WAIT)
			return ret;

		usleep_range(500, 550);
	} while (time_before(jiffies, deadline));

	return -ETIMEDOUT;
}

static int glink_spi_send(struct qcom_glink_spi *glink, u16 cmd, u16 id, u32 p)
{
	const struct glink_spi_msg msg = {
		.cmd = cpu_to_le16(cmd),
		.param1 = cpu_to_le16(id),
		.param2 = cpu_to_le32(p),
	};

	return glink_spi_control(glink, &msg, sizeof(msg));
}

static void glink_spi_reset_channel(struct glink_spi_channel *ch)
{
	unsigned long id;
	void *intent;

	xa_for_each(&ch->rx_intents, id, intent)
		kfree(intent);
	xa_destroy(&ch->rx_intents);

	xa_for_each(&ch->tx_intents, id, intent)
		kfree(intent);
	xa_destroy(&ch->tx_intents);

	ch->lcid = 0;
	ch->rcid = 0;
	ch->rx_count = 0;
	ch->tx_count = 0;
	ch->next_intent = 1;
	ch->intent_pending = false;
	ch->state = GLINK_SPI_CLOSED;
}

static struct glink_spi_channel *
glink_spi_find_channel(struct qcom_glink_spi *glink, u16 cid, bool remote)
{
	unsigned int i;

	if (!cid)
		return NULL;

	for (i = 0; i < ARRAY_SIZE(glink->channel); i++) {
		struct glink_spi_channel *ch = &glink->channel[i];

		if (cid == (remote ? ch->rcid : ch->lcid))
			return ch;
	}

	return NULL;
}

static int glink_spi_open(struct qcom_glink_spi *glink, u16 rcid,
			  const char *name)
{
	struct {
		struct glink_spi_msg msg;
		char name[GLINK_SPI_NAME_SIZE];
	} frame = {};
	struct glink_spi_channel *ch;
	size_t len;
	int index;
	int ret;

	index = glink_spi_channel_index(name);
	if (index < 0)
		return 0;

	ch = &glink->channel[index];
	if (!rcid)
		return -EPROTO;
	if (ch->rcid == rcid)
		return glink_spi_send(glink, GLINK_SPI_OPEN_ACK, rcid, 0);
	if (ch->rcid || glink_spi_find_channel(glink, rcid, true))
		return -EPROTO;

	ret = glink_spi_send(glink, GLINK_SPI_OPEN_ACK, rcid, 0);
	if (ret)
		return ret;

	do {
		if (!++glink->next_lcid)
			glink->next_lcid++;
	} while (glink_spi_find_channel(glink, glink->next_lcid, false));

	ch->lcid = glink->next_lcid;
	ch->rcid = rcid;
	ch->state = GLINK_SPI_OPENING;

	len = strlen(name) + 1;
	frame.msg.cmd = cpu_to_le16(GLINK_SPI_OPEN);
	frame.msg.param1 = cpu_to_le16(ch->lcid);
	frame.msg.param2 = cpu_to_le32(len);
	memcpy(frame.name, name, len);

	return glink_spi_control(glink, &frame,
				  ALIGN(sizeof(frame.msg) + len, GLINK_SPI_ALIGNMENT));
}

static int glink_spi_advertise(struct qcom_glink_spi *glink,
			       struct glink_spi_channel *ch, u32 size,
			       bool reusable)
{
	struct {
		struct glink_spi_msg msg;
		struct glink_spi_intent_desc desc;
	} frame = {
		.msg.cmd = cpu_to_le16(GLINK_SPI_INTENT),
		.msg.param1 = cpu_to_le16(ch->lcid),
		.msg.param2 = cpu_to_le32(1),
		.desc.size = cpu_to_le32(size),
	};
	struct glink_spi_rx_intent *intent;
	u32 capacity;
	u32 id;
	int ret;

	if (!size || size > WDSP_WRITE_MAX)
		return -EINVAL;
	if (ch->rx_count == GLINK_SPI_MAX_INTENTS)
		return -ENOSPC;

	capacity = min(size, WDSP_REPLY_MAX + sizeof(u32) - 1);
	intent = kzalloc_flex(*intent, data, capacity);
	if (!intent)
		return -ENOMEM;

	intent->size = size;
	intent->reusable = reusable;
	ret = xa_alloc_cyclic(&ch->rx_intents, &id, intent, XA_LIMIT(1, U32_MAX),
			      &ch->next_intent, GFP_KERNEL);
	if (ret < 0)
		goto free;

	frame.desc.id = cpu_to_le32(id);
	ret = glink_spi_control(glink, &frame, sizeof(frame));
	if (ret) {
		xa_erase(&ch->rx_intents, id);
		goto free;
	}

	ch->rx_count++;
	return 0;

free:
	kfree(intent);
	return ret;
}

static int glink_spi_open_ack(struct qcom_glink_spi *glink, u16 lcid)
{
	struct glink_spi_channel *ch;
	unsigned int i;
	unsigned int index;
	int ret;

	ch = glink_spi_find_channel(glink, lcid, false);
	if (!ch || ch->state != GLINK_SPI_OPENING)
		return 0;

	index = ch - glink->channel;
	for (i = 0; i < wdsp_channels[index].count; i++) {
		ret = glink_spi_advertise(glink, ch, wdsp_channels[index].size,
					  glink->features & GLINK_SPI_INTENT_REUSE);
		if (ret)
			return ret;
	}

	ch->state = GLINK_SPI_OPENED;
	WRITE_ONCE(glink->ready_channels, glink->ready_channels + 1);
	wake_up_all(&glink->wait);

	return 0;
}

static int glink_spi_close(struct qcom_glink_spi *glink, u16 rcid)
{
	struct glink_spi_channel *ch;
	struct wdsp_graph_tx *tx, *next;
	u16 lcid;
	int ret;

	ch = glink_spi_find_channel(glink, rcid, true);
	if (!ch)
		return 0;

	if (ch->state == GLINK_SPI_OPENED) {
		WRITE_ONCE(glink->ready_channels, glink->ready_channels - 1);
		list_for_each_entry_safe(tx, next, &glink->pending, node) {
			if (ch == &glink->channel[tx->channel])
				qcom_wdsp_graph_tx_done(glink, tx);
		}
	}

	lcid = ch->lcid;
	glink_spi_reset_channel(ch);
	ch->lcid = lcid;
	ch->state = GLINK_SPI_CLOSING;

	ret = glink_spi_send(glink, GLINK_SPI_CLOSE, lcid, 0);
	if (ret)
		return ret;

	return glink_spi_send(glink, GLINK_SPI_CLOSE_ACK, rcid, 0);
}

static int glink_spi_intent_req(struct qcom_glink_spi *glink,
				struct glink_spi_channel *ch, u32 size)
{
	int ret;

	if (!ch)
		return 0;

	ret = glink_spi_advertise(glink, ch, size, false);
	if (ret && ret != -ENOMEM && ret != -ENOSPC && ret != -EINVAL)
		return ret;

	return glink_spi_send(glink, GLINK_SPI_RX_INTENT_REQ_ACK, ch->lcid,
			      !ret);
}

static int glink_spi_save_intents(struct glink_spi_channel *ch,
				  const struct glink_spi_intent_desc *desc,
				  u32 count)
{
	struct glink_spi_tx_intent *intent;
	u32 addr;
	u32 size;
	u32 id;
	int ret;

	if (!ch)
		return 0;

	while (count-- && ch->tx_count < GLINK_SPI_MAX_INTENTS) {
		size = le32_to_cpu(desc->size);
		id = le32_to_cpu(desc->id);
		addr = le64_to_cpu(desc->addr) & GLINK_SPI_ADDR_MASK;
		desc++;
		if (!size)
			continue;
		if (size > GLINK_SPI_ALIGNMENT &&
		    !glink_spi_valid_addr(addr, round_down(size, sizeof(u32))))
			continue;

		intent = kzalloc_obj(*intent);
		if (!intent)
			return -ENOMEM;

		intent->size = size;
		intent->addr = addr;
		ret = xa_insert(&ch->tx_intents, id, intent, GFP_KERNEL);
		if (ret) {
			kfree(intent);
			if (ret != -EBUSY)
				return ret;
		} else {
			ch->tx_count++;
		}
	}

	return 0;
}

static void glink_spi_tx_done(struct glink_spi_channel *ch, u32 id, bool reuse)
{
	struct glink_spi_tx_intent *intent;

	if (!ch)
		return;

	intent = xa_load(&ch->tx_intents, id);
	if (!intent || !intent->busy)
		return;

	if (reuse) {
		intent->busy = false;
	} else {
		kfree(xa_erase(&ch->tx_intents, id));
		ch->tx_count--;
	}
}

static int glink_spi_receive_data(struct qcom_glink_spi *glink,
				  struct glink_spi_channel *ch,
				  const struct glink_spi_msg *msg,
				  const void *data)
{
	const struct glink_spi_data_desc *desc = data;
	u16 cmd = le16_to_cpu(msg->cmd);
	u32 id = le32_to_cpu(msg->param2);
	struct glink_spi_rx_intent *intent;
	bool short_data = cmd == GLINK_SPI_TX_SHORT_DATA;
	bool continuation = cmd == GLINK_SPI_TX_DATA_CONT;
	u32 chunk;
	u32 left;
	u32 space;
	u32 copy;
	u32 addr;
	int ret;

	if (!ch)
		return 0;

	intent = xa_load(&ch->rx_intents, id);
	if (!intent)
		return 0;

	if (short_data) {
		chunk = le32_to_cpu(msg->param3);
		left = le32_to_cpu(msg->param4);
		if (chunk > GLINK_SPI_ALIGNMENT)
			return -EPROTO;
	} else {
		chunk = le32_to_cpu(desc->chunk);
		left = le32_to_cpu(desc->left);
		addr = le64_to_cpu(desc->addr) & GLINK_SPI_ADDR_MASK;
		if (!glink_spi_valid_addr(addr, chunk))
			return -EPROTO;
		if (!!intent->offset != continuation)
			return -EPROTO;
	}

	space = intent->size - intent->offset;
	if (!chunk || chunk > space || left > space - chunk ||
	    (intent->left && chunk + left != intent->left))
		return -EPROTO;

	copy = min(intent->offset + chunk, WDSP_REPLY_MAX) -
	       min(intent->offset, WDSP_REPLY_MAX);
	if (copy) {
		if (short_data) {
			memcpy(intent->data + intent->offset, data, copy);
		} else {
			/* A short fragment can leave the copy limit unaligned. */
			ret = glink->ops->read(glink->ctx, addr,
					       intent->data + intent->offset,
					       ALIGN(copy, sizeof(u32)));
			if (ret)
				return ret;
		}
	}

	intent->offset += chunk;
	intent->left = left;
	if (left)
		return 0;

	ret = glink_spi_send(glink, intent->reusable ?
			      GLINK_SPI_RX_DONE_REUSE : GLINK_SPI_RX_DONE,
			      ch->lcid, id);
	if (ret)
		return ret;

	qcom_wdsp_graph_reply(glink, intent->data,
			      min(intent->offset, WDSP_REPLY_MAX));
	if (intent->reusable) {
		intent->offset = 0;
	} else {
		kfree(xa_erase(&ch->rx_intents, id));
		ch->rx_count--;
	}

	return 0;
}

static int glink_spi_version(struct qcom_glink_spi *glink,
			     const struct glink_spi_msg *msg)
{
	u16 cmd = le16_to_cpu(msg->cmd);
	u16 ver = le16_to_cpu(msg->param1);
	u32 features = le32_to_cpu(msg->param2);
	u32 size = le32_to_cpu(msg->param3);

	if (!ver)
		return -EPROTONOSUPPORT;

	if (cmd == GLINK_SPI_VERSION && size && size != glink->fifo_size) {
		if (size < 128 || size > SZ_64K || glink->ready_channels ||
		    !IS_ALIGNED(size, GLINK_SPI_ALIGNMENT) ||
		    !glink_spi_valid_addr(glink->rx.base, size) ||
		    !glink_spi_valid_addr(glink->tx.base, size) ||
		    glink->rx.pos - glink->rx.base >= size ||
		    glink->tx.pos - glink->tx.base >= size)
			return -EPROTO;

		glink->fifo_size = size;
	}

	if (cmd == GLINK_SPI_VERSION_ACK && ver == GLINK_SPI_VERSION_1 &&
	    features == glink->features)
		return 0;

	if (ver == GLINK_SPI_VERSION_1)
		glink->features &= features;

	return glink_spi_send(glink, cmd == GLINK_SPI_VERSION ?
			      GLINK_SPI_VERSION_ACK : GLINK_SPI_VERSION,
			      GLINK_SPI_VERSION_1, glink->features);
}

static int glink_spi_payload_size(const struct glink_spi_msg *msg, u32 avail)
{
	u32 size = le32_to_cpu(msg->param2);

	switch (le16_to_cpu(msg->cmd)) {
	case GLINK_SPI_OPEN:
		size &= U16_MAX;
		if (!size || size > GLINK_SPI_NAME_SIZE)
			return -EPROTO;
		return ALIGN(size, GLINK_SPI_ALIGNMENT);
	case GLINK_SPI_INTENT:
		if (size > avail / sizeof(struct glink_spi_intent_desc))
			return -EPROTO;
		return size * sizeof(struct glink_spi_intent_desc);
	case GLINK_SPI_TX_DATA:
	case GLINK_SPI_TX_DATA_CONT:
	case GLINK_SPI_TX_SHORT_DATA:
		return GLINK_SPI_ALIGNMENT;
	default:
		return 0;
	}
}

static int glink_spi_dispatch(struct qcom_glink_spi *glink,
			      const struct glink_spi_msg *msg, const void *data)
{
	u16 cmd = le16_to_cpu(msg->cmd);
	u16 cid = le16_to_cpu(msg->param1);
	u32 param = le32_to_cpu(msg->param2);
	struct glink_spi_channel *ch = glink_spi_find_channel(glink, cid, true);
	struct wdsp_graph_tx *tx;

	switch (cmd) {
	case GLINK_SPI_VERSION:
	case GLINK_SPI_VERSION_ACK:
		return glink_spi_version(glink, msg);
	case GLINK_SPI_OPEN:
		if (!memchr(data, '\0', param & U16_MAX))
			return -EPROTO;
		return glink_spi_open(glink, cid, data);
	case GLINK_SPI_OPEN_ACK:
		return glink_spi_open_ack(glink, cid);
	case GLINK_SPI_CLOSE:
		return glink_spi_close(glink, cid);
	case GLINK_SPI_CLOSE_ACK:
		ch = glink_spi_find_channel(glink, cid, false);
		if (ch && ch->state == GLINK_SPI_CLOSING)
			glink_spi_reset_channel(ch);
		return 0;
	case GLINK_SPI_INTENT:
		return glink_spi_save_intents(ch, data, param);
	case GLINK_SPI_RX_INTENT_REQ:
		return glink_spi_intent_req(glink, ch, param);
	case GLINK_SPI_RX_INTENT_REQ_ACK:
		if (!ch || !ch->intent_pending)
			return 0;

		ch->intent_pending = false;
		tx = list_first_entry_or_null(&glink->pending, struct wdsp_graph_tx,
					      node);
		if (tx && ch == &glink->channel[tx->channel] && tx->requested)
			tx->denied = !param;
		return 0;
	case GLINK_SPI_RX_DONE:
	case GLINK_SPI_RX_DONE_REUSE:
		glink_spi_tx_done(ch, param, cmd == GLINK_SPI_RX_DONE_REUSE);
		return 0;
	case GLINK_SPI_TX_DATA:
	case GLINK_SPI_TX_DATA_CONT:
	case GLINK_SPI_TX_SHORT_DATA:
		return glink_spi_receive_data(glink, ch, msg, data);
	case GLINK_SPI_READ_NOTIF:
	case GLINK_SPI_SIGNALS:
		return 0;
	default:
		dev_dbg(glink->dev, "unhandled WDSP GLINK command %u\n", cmd);
		return 0;
	}
}

static int glink_spi_process(struct qcom_glink_spi *glink, const void *data,
			     u32 avail)
{
	const struct glink_spi_msg *msg;
	int size;
	int ret;

	while (avail >= sizeof(*msg)) {
		msg = data;
		data += sizeof(*msg);
		avail -= sizeof(*msg);

		size = glink_spi_payload_size(msg, avail);
		if (size < 0 || (u32)size > avail)
			return -EPROTO;

		ret = glink_spi_dispatch(glink, msg, data);
		if (ret)
			return ret;

		data += size;
		avail -= size;
	}

	return avail ? -EPROTO : 0;
}

static int glink_spi_receive(struct qcom_glink_spi *glink)
{
	struct glink_spi_fifo *fifo = &glink->rx;
	u32 avail;
	u32 end;
	u32 first;
	u32 next;
	u8 *buf;
	int ret;

	ret = glink_spi_fifo_avail(glink, fifo, &avail);
	if (ret)
		return ret == GLINK_SPI_FIFO_WAIT ? 0 : ret;
	if (!avail)
		return 0;

	buf = kvmalloc(avail, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	end = fifo->base + glink->fifo_size;
	first = min(avail, end - fifo->pos);
	ret = glink->ops->read(glink->ctx, fifo->pos, buf, first);
	if (ret)
		goto free;

	if (first < avail) {
		ret = glink->ops->read(glink->ctx, fifo->base,
				       buf + first, avail - first);
		if (ret)
			goto free;
	}

	next = avail < end - fifo->pos ? fifo->pos + avail :
	       fifo->base + avail - first;
	ret = glink_spi_set_pointer(glink, fifo, next);
	if (!ret)
		ret = glink_spi_process(glink, buf, avail);

free:
	kvfree(buf);
	return ret ?: 1;
}

static int glink_spi_tx_data(struct qcom_glink_spi *glink,
			     const struct wdsp_graph_tx *tx,
			     struct glink_spi_channel *ch,
			     unsigned long id, u32 addr)
{
	struct {
		struct glink_spi_msg msg;
		union {
			struct glink_spi_data_desc desc;
			u8 inline_data[GLINK_SPI_ALIGNMENT];
		};
	} frame[2] = {};
	unsigned int len = tx->len;
	unsigned int count = 0;
	unsigned int chunk = 0;

	if (len > GLINK_SPI_ALIGNMENT) {
		chunk = len;
		if (!IS_ALIGNED(len, sizeof(u32)))
			chunk = ALIGN(len - GLINK_SPI_ALIGNMENT, sizeof(u32));

		frame[count].msg.cmd = cpu_to_le16(GLINK_SPI_TX_DATA);
		frame[count].msg.param1 = cpu_to_le16(ch->lcid);
		frame[count].msg.param2 = cpu_to_le32(id);
		frame[count].desc.chunk = cpu_to_le32(chunk);
		frame[count].desc.left = cpu_to_le32(len - chunk);
		count++;
	}

	if (chunk < len) {
		frame[count].msg.cmd = cpu_to_le16(GLINK_SPI_TX_SHORT_DATA);
		frame[count].msg.param1 = cpu_to_le16(ch->lcid);
		frame[count].msg.param2 = cpu_to_le32(id);
		frame[count].msg.param3 = cpu_to_le32(len - chunk);
		memcpy(frame[count].inline_data, tx->data + chunk, len - chunk);
		count++;
	}

	return glink_spi_transmit(glink, frame, count * sizeof(*frame),
				  addr, tx->data, chunk);
}

static int glink_spi_tx_pending(struct qcom_glink_spi *glink)
{
	struct glink_spi_tx_intent *intent;
	struct glink_spi_tx_intent *best = NULL;
	struct glink_spi_channel *ch;
	struct wdsp_graph_tx *tx;
	unsigned long id;
	unsigned long best_id = 0;
	int ret;

	tx = list_first_entry_or_null(&glink->pending, struct wdsp_graph_tx, node);
	if (!tx)
		return 0;

	if (!tx->deadline)
		tx->deadline = jiffies + msecs_to_jiffies(10000);

	if (tx->denied || time_after_eq(jiffies, tx->deadline)) {
		dev_err_ratelimited(glink->dev,
				    "WDSP GLINK transmit intent unavailable\n");
		qcom_wdsp_graph_tx_done(glink, tx);
		return 1;
	}

	ch = &glink->channel[tx->channel];
	if (ch->intent_pending && tx->requested)
		return 0;

	xa_for_each(&ch->tx_intents, id, intent) {
		if (intent->busy || intent->size < tx->len)
			continue;
		if (!best || best->size > intent->size) {
			best = intent;
			best_id = id;
		}
	}

	if (best) {
		ret = glink_spi_tx_data(glink, tx, ch, best_id, best->addr);
		if (ret)
			return ret == GLINK_SPI_FIFO_WAIT ? 0 : ret;

		best->busy = true;
	} else {
		if (!tx->requested && !ch->intent_pending) {
			ret = glink_spi_send(glink, GLINK_SPI_RX_INTENT_REQ,
					     ch->lcid, tx->len);
			if (ret)
				return ret;

			tx->requested = true;
			ch->intent_pending = true;
		}

		return 0;
	}

	qcom_wdsp_graph_tx_done(glink, tx);
	return 1;
}

static void glink_spi_reset(struct qcom_glink_spi *glink)
{
	struct wdsp_graph_tx *tx, *next;
	unsigned int i;

	WRITE_ONCE(glink->running, false);
	WRITE_ONCE(glink->ready_channels, 0);
	WRITE_ONCE(glink->reply_count, 0);
	WRITE_ONCE(glink->generation, glink->generation + 1);

	for (i = 0; i < ARRAY_SIZE(glink->channel); i++)
		glink_spi_reset_channel(&glink->channel[i]);
	list_for_each_entry_safe(tx, next, &glink->pending, node)
		qcom_wdsp_graph_tx_done(glink, tx);

	glink->tx.base = 0;
	glink->rx.base = 0;
	glink->tx.pos = 0;
	glink->rx.pos = 0;
	glink->fifo_size = GLINK_SPI_FIFO_SIZE;
	glink->features = GLINK_SPI_INTENT_REUSE;
	glink->reply_head = 0;
	atomic_set(&glink->notified, 0);
	wake_up_all(&glink->wait);
}

static void glink_spi_work(struct work_struct *work)
{
	struct qcom_glink_spi *glink = container_of(to_delayed_work(work),
						    struct qcom_glink_spi, work);
	unsigned int budget = 8;
	int rx;
	int tx;

	mutex_lock(&glink->lock);
	if (!glink->running)
		goto out;

	if (atomic_xchg(&glink->notified, 0))
		glink->poll_until = jiffies + msecs_to_jiffies(GLINK_SPI_POLL_MS);

	do {
		rx = glink_spi_receive(glink);
		if (rx < 0) {
			dev_err(glink->dev, "WDSP GLINK receive failed: %d\n", rx);
			goto reset;
		}

		tx = glink_spi_tx_pending(glink);
		if (tx < 0) {
			dev_err(glink->dev, "WDSP GLINK transmit failed: %d\n", tx);
			goto reset;
		}

		if (rx)
			glink->poll_until = jiffies +
					    msecs_to_jiffies(GLINK_SPI_POLL_MS);
	} while ((rx || tx) && --budget);

	if (!budget || !list_empty(&glink->pending) ||
	    time_before(jiffies, glink->poll_until))
		queue_delayed_work(system_freezable_wq, &glink->work,
				   !budget ? 0 : msecs_to_jiffies(1));
	goto out;

reset:
	glink_spi_reset(glink);
out:
	mutex_unlock(&glink->lock);
}

int qcom_glink_spi_start(struct qcom_glink_spi *glink)
{
	int ret = 0;

	mutex_lock(&glink->lock);
	if (glink->dead) {
		ret = -ENODEV;
		goto out;
	}

	if (glink->running)
		goto out;

	ret = glink_spi_send(glink, GLINK_SPI_VERSION, GLINK_SPI_VERSION_1,
			     glink->features);
	if (ret) {
		glink_spi_reset(glink);
		goto out;
	}

	WRITE_ONCE(glink->running, true);
	qcom_glink_spi_notify(glink);
out:
	mutex_unlock(&glink->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(qcom_glink_spi_start);

void qcom_glink_spi_notify(struct qcom_glink_spi *glink)
{
	if (READ_ONCE(glink->running)) {
		atomic_set(&glink->notified, 1);
		mod_delayed_work(system_freezable_wq, &glink->work, 0);
	}
}
EXPORT_SYMBOL_GPL(qcom_glink_spi_notify);

void qcom_glink_spi_stop(struct qcom_glink_spi *glink)
{
	mutex_lock(&glink->lock);
	glink_spi_reset(glink);
	mutex_unlock(&glink->lock);
	cancel_delayed_work_sync(&glink->work);
}
EXPORT_SYMBOL_GPL(qcom_glink_spi_stop);

static void glink_spi_free(struct kref *ref)
{
	struct qcom_glink_spi *glink = container_of(ref, struct qcom_glink_spi,
						   ref);

	kvfree(glink);
}

void glink_spi_put(struct qcom_glink_spi *glink)
{
	kref_put(&glink->ref, glink_spi_free);
}

struct qcom_glink_spi *
qcom_glink_spi_register(struct device *dev,
			const struct qcom_glink_spi_ops *ops, void *ctx)
{
	struct qcom_glink_spi *glink;
	unsigned int i;
	int ret;

	if (!ops || !ops->read || !ops->write)
		return ERR_PTR(-EINVAL);

	glink = kvzalloc_obj(*glink);
	if (!glink)
		return ERR_PTR(-ENOMEM);

	glink->dev = dev;
	glink->ops = ops;
	glink->ctx = ctx;
	glink->tx.peer_reg = 0x12000;
	glink->tx.local_reg = 0x12004;
	glink->rx.local_reg = 0x1200c;
	glink->rx.peer_reg = 0x12010;

	kref_init(&glink->ref);
	mutex_init(&glink->lock);
	INIT_DELAYED_WORK(&glink->work, glink_spi_work);
	INIT_LIST_HEAD(&glink->pending);
	init_waitqueue_head(&glink->wait);
	for (i = 0; i < ARRAY_SIZE(glink->channel); i++) {
		xa_init_flags(&glink->channel[i].rx_intents, XA_FLAGS_ALLOC1);
		xa_init(&glink->channel[i].tx_intents);
	}
	glink_spi_reset(glink);

	ret = qcom_wdsp_graph_register(glink);
	if (ret) {
		glink_spi_put(glink);
		return ERR_PTR(ret);
	}

	return glink;
}
EXPORT_SYMBOL_GPL(qcom_glink_spi_register);

void qcom_glink_spi_unregister(struct qcom_glink_spi *glink)
{
	mutex_lock(&glink->lock);
	WRITE_ONCE(glink->dead, true);
	glink_spi_reset(glink);
	mutex_unlock(&glink->lock);

	misc_deregister(&glink->misc);
	cancel_delayed_work_sync(&glink->work);
	glink_spi_put(glink);
}
EXPORT_SYMBOL_GPL(qcom_glink_spi_unregister);

MODULE_DESCRIPTION("Qualcomm codec DSP SPI GLINK transport");
MODULE_LICENSE("GPL");
