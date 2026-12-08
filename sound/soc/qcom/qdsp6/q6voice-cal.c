// SPDX-License-Identifier: GPL-2.0-only
/*
 * The MVM calibration memory and registration ABI follows the SM8150
 * audio techpack.
 *
 * Copyright (c) 2012-2019, The Linux Foundation. All rights reserved.
 */

#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/iosys-map.h>
#include <linux/module.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <sound/memalloc.h>

#include "q6dsp-dma.h"
#include "q6voice.h"

#define VSS_IMEMORY_CMD_MAP_PHYSICAL				0x00011334
#define VSS_IMEMORY_RSP_MAP					0x00011336
#define VSS_IMEMORY_CMD_UNMAP					0x00011337
#define VSS_ISTREAM_CMD_REGISTER_CALIBRATION_DATA_V2		0x00011369
#define VSS_ISTREAM_CMD_DEREGISTER_CALIBRATION_DATA		0x0001127a
#define VSS_ISTREAM_CMD_REGISTER_STATIC_CALIBRATION_DATA		0x0001307d
#define VSS_ISTREAM_CMD_DEREGISTER_STATIC_CALIBRATION_DATA	0x0001307e
#define VSS_IVOCPROC_CMD_REGISTER_DEVICE_CONFIG			0x00011371
#define VSS_IVOCPROC_CMD_DEREGISTER_DEVICE_CONFIG		0x00011372
#define VSS_IVOCPROC_CMD_REGISTER_CALIBRATION_DATA_V2		0x00011373
#define VSS_IVOCPROC_CMD_DEREGISTER_CALIBRATION_DATA		0x00011276
#define VSS_IVOCPROC_CMD_REGISTER_VOL_CALIBRATION_DATA		0x00011374
#define VSS_IVOCPROC_CMD_DEREGISTER_VOL_CALIBRATION_DATA		0x00011375
#define VSS_IVOCPROC_CMD_REGISTER_STATIC_CALIBRATION_DATA		0x00013079
#define VSS_IVOCPROC_CMD_DEREGISTER_STATIC_CALIBRATION_DATA	0x0001307a
#define VSS_IVOCPROC_CMD_REGISTER_DYNAMIC_CALIBRATION_DATA	0x0001307b
#define VSS_IVOCPROC_CMD_DEREGISTER_DYNAMIC_CALIBRATION_DATA	0x0001307c

#define Q6VOICE_DSP_PAGE_SIZE	SZ_4K

struct q6voice_cal_protocol {
	enum q6voice_service_id service;
	u32 register_legacy;
	u32 register_vocoder;
	u32 deregister_legacy;
	u32 deregister_vocoder;
};

static const struct q6voice_cal_protocol q6voice_cal_protocols[Q6VOICE_CAL_TYPES] = {
	[Q6VOICE_CAL_STREAM] = {
		Q6VOICE_CVS,
		VSS_ISTREAM_CMD_REGISTER_CALIBRATION_DATA_V2,
		VSS_ISTREAM_CMD_REGISTER_STATIC_CALIBRATION_DATA,
		VSS_ISTREAM_CMD_DEREGISTER_CALIBRATION_DATA,
		VSS_ISTREAM_CMD_DEREGISTER_STATIC_CALIBRATION_DATA,
	},
	[Q6VOICE_CAL_DEVICE] = {
		Q6VOICE_CVP,
		VSS_IVOCPROC_CMD_REGISTER_DEVICE_CONFIG,
		VSS_IVOCPROC_CMD_REGISTER_DEVICE_CONFIG,
		VSS_IVOCPROC_CMD_DEREGISTER_DEVICE_CONFIG,
		VSS_IVOCPROC_CMD_DEREGISTER_DEVICE_CONFIG,
	},
	[Q6VOICE_CAL_STATIC] = {
		Q6VOICE_CVP,
		VSS_IVOCPROC_CMD_REGISTER_CALIBRATION_DATA_V2,
		VSS_IVOCPROC_CMD_REGISTER_STATIC_CALIBRATION_DATA,
		VSS_IVOCPROC_CMD_DEREGISTER_CALIBRATION_DATA,
		VSS_IVOCPROC_CMD_DEREGISTER_STATIC_CALIBRATION_DATA,
	},
	[Q6VOICE_CAL_DYNAMIC] = {
		Q6VOICE_CVP,
		VSS_IVOCPROC_CMD_REGISTER_VOL_CALIBRATION_DATA,
		VSS_IVOCPROC_CMD_REGISTER_DYNAMIC_CALIBRATION_DATA,
		VSS_IVOCPROC_CMD_DEREGISTER_VOL_CALIBRATION_DATA,
		VSS_IVOCPROC_CMD_DEREGISTER_DYNAMIC_CALIBRATION_DATA,
	},
};

struct q6voice_cal_source {
	struct dma_buf *buffer;
	struct q6voice_cal_key key;
	u32 size;
	bool per_vocoder;
};

struct q6voice_cal_columns {
	struct q6voice_cal_key key;
	u8 data[Q6VOICE_CAL_COLUMNS_MAX];
	u32 size;
};

struct q6voice_cal_record {
	__le32 handle;
	__le64 address;
	__le32 size;
	u8 columns[Q6VOICE_CAL_COLUMNS_MAX];
} __packed;

struct q6voice_calibration {
	struct snd_dma_buffer dma;
	struct q6dsp_dma_lease *lease;
	struct q6voice_cal_record records[Q6VOICE_CAL_TYPES];
	unsigned long per_vocoder;
	unsigned long registered;
	u32 handle;
};

struct q6voice_mem_region {
	__le64 address;
	__le32 size;
} __packed;

struct q6voice_mem_table {
	struct q6voice_mem_region next;
	struct q6voice_mem_region block;
} __packed;

struct q6voice_mem_map {
	struct q6voice_mem_region table;
	u8 cached;
	__le16 cache_line;
	__le32 access_mask;
	__le32 page_align;
	u8 min_data_width;
	u8 max_data_width;
} __packed;

static_assert(sizeof(struct q6voice_mem_table) == 24);
static_assert(sizeof(struct q6voice_mem_map) == 25);
static_assert(sizeof(struct q6voice_cal_record) == Q6VOICE_MAX_PAYLOAD);

static DEFINE_MUTEX(q6voice_cal_lock); /* Protects the loader's tables and column records. */
static struct q6voice_cal_source q6voice_cal_sources[Q6VOICE_CAL_TYPES];
static struct q6voice_cal_columns q6voice_cal_columns[Q6VOICE_CAL_TYPES];

int q6voice_cal_set_table(enum q6voice_cal_type type, const struct q6voice_cal_key *key,
			 struct dma_buf *buffer, u32 size, bool per_vocoder)
{
	struct q6voice_cal_source *source = &q6voice_cal_sources[type];

	if (size && (!buffer || size > buffer->size || !IS_ALIGNED(size, sizeof(u32))))
		return -EINVAL;

	guard(mutex)(&q6voice_cal_lock);
	if (source->buffer)
		dma_buf_put(source->buffer);
	*source = (struct q6voice_cal_source) {};
	if (size) {
		get_dma_buf(buffer);
		*source = (struct q6voice_cal_source) {
			.buffer = buffer,
			.key = *key,
			.size = size,
			.per_vocoder = per_vocoder,
		};
	}
	return 0;
}

int q6voice_cal_set_columns(enum q6voice_cal_type type, const struct q6voice_cal_key *key,
			   const void *columns, size_t size)
{
	struct q6voice_cal_columns *entry = &q6voice_cal_columns[type];

	if (size > sizeof(entry->data))
		return -EINVAL;

	guard(mutex)(&q6voice_cal_lock);
	*entry = (struct q6voice_cal_columns) { .key = *key, .size = size };
	if (size)
		memcpy(entry->data, columns, size);
	return 0;
}

static bool q6voice_cal_matches(const struct q6voice_cal_key *requested,
				const struct q6voice_cal_key *source)
{
	return (!source->rx_acdb || source->rx_acdb == requested->rx_acdb) &&
	       (!source->tx_acdb || source->tx_acdb == requested->tx_acdb);
}

static int q6voice_cal_copy(const struct q6voice_cal_source *source, void *dest)
{
	struct iosys_map map = {};
	int ret, end;

	ret = dma_buf_begin_cpu_access(source->buffer, DMA_BIDIRECTIONAL);
	if (ret)
		return ret;

	ret = dma_buf_vmap_unlocked(source->buffer, &map);
	if (!ret) {
		iosys_map_memcpy_from(dest, &map, 0, source->size);
		dma_buf_vunmap_unlocked(source->buffer, &map);
	}

	end = dma_buf_end_cpu_access(source->buffer, DMA_BIDIRECTIONAL);
	return ret ?: end;
}

static int q6voice_cal_snapshot(struct q6voice_calibration *cal, struct device *dev,
				const struct q6voice_cal_key *key, phys_addr_t *address)
{
	u32 offset = Q6VOICE_DSP_PAGE_SIZE;
	u32 size = offset;
	unsigned long selected = 0;
	int i, ret;

	guard(mutex)(&q6voice_cal_lock);
	for (i = 0; i < Q6VOICE_CAL_TYPES; i++) {
		const struct q6voice_cal_source *source = &q6voice_cal_sources[i];
		const struct q6voice_cal_columns *columns = &q6voice_cal_columns[i];

		if (!source->size || !q6voice_cal_matches(key, &source->key))
			continue;
		if (i != Q6VOICE_CAL_DEVICE && source->per_vocoder &&
		    (!columns->size || !q6voice_cal_matches(key, &columns->key)))
			return -ENODATA;
		if (check_add_overflow(size, source->size, &size))
			return -EOVERFLOW;
		selected |= BIT(i);
	}
	if (!selected)
		return 0;
	if (!dev)
		return -ENODEV;
	if (size > ALIGN_DOWN(INT_MAX, Q6VOICE_DSP_PAGE_SIZE))
		return -EOVERFLOW;
	size = ALIGN(size, Q6VOICE_DSP_PAGE_SIZE);

	cal->lease = q6dsp_dma_begin_lease(dev);
	if (IS_ERR(cal->lease))
		return PTR_ERR(cal->lease);

	ret = snd_dma_alloc_pages(SNDRV_DMA_TYPE_DEV, dev, size, &cal->dma);
	if (ret)
		goto free_lease;

	ret = q6dsp_dma_encode_address(cal->dma.addr, size, address);
	if (ret)
		goto free_dma;

	memset(cal->dma.area, 0, size);
	for_each_set_bit(i, &selected, Q6VOICE_CAL_TYPES) {
		const struct q6voice_cal_source *source = &q6voice_cal_sources[i];
		const struct q6voice_cal_columns *columns = &q6voice_cal_columns[i];
		struct q6voice_cal_record *record = &cal->records[i];

		ret = q6voice_cal_copy(source, cal->dma.area + offset);
		if (ret)
			goto free_dma;

		record->address = cpu_to_le64(*address + offset);
		record->size = cpu_to_le32(source->size);
		if (i != Q6VOICE_CAL_DEVICE && q6voice_cal_matches(key, &columns->key))
			memcpy(record->columns, columns->data, sizeof(record->columns));
		if (source->per_vocoder)
			cal->per_vocoder |= BIT(i);
		offset += source->size;
	}

	return size;

free_dma:
	snd_dma_free_pages(&cal->dma);
free_lease:
	q6dsp_dma_release_lease(cal->lease, NULL);
	return ret;
}

struct q6voice_calibration *q6voice_cal_map(enum q6voice_mode mode, struct device *dev,
					   const struct q6voice_cal_key *key)
{
	struct q6voice_calibration *cal __free(kfree) = kzalloc_obj(*cal);
	struct q6voice_mem_table *table;
	struct q6voice_mem_map packet = {
		.table.size = cpu_to_le32(sizeof(*table)),
		.cached = 1,
		.cache_line = cpu_to_le16(128),
		.access_mask = cpu_to_le32(3),
		.page_align = cpu_to_le32(Q6VOICE_DSP_PAGE_SIZE),
		.min_data_width = 8,
		.max_data_width = 64,
	};
	phys_addr_t address;
	int ret, size;

	if (!cal)
		return ERR_PTR(-ENOMEM);

	size = q6voice_cal_snapshot(cal, dev, key, &address);
	if (size < 0)
		return ERR_PTR(size);
	if (!size)
		return NULL;

	table = (void *)cal->dma.area;
	table->block.address = cpu_to_le64(address + Q6VOICE_DSP_PAGE_SIZE);
	table->block.size = cpu_to_le32(size - Q6VOICE_DSP_PAGE_SIZE);
	packet.table.address = cpu_to_le64(address);
	dma_wmb();

	ret = q6voice_shared_command(mode, Q6VOICE_MVM, VSS_IMEMORY_CMD_MAP_PHYSICAL,
				     &packet, sizeof(packet), VSS_IMEMORY_RSP_MAP,
				     &cal->handle, cal->lease);
	if (ret) {
		q6dsp_dma_release_lease(cal->lease, &cal->dma);
		return ERR_PTR(ret);
	}

	return no_free_ptr(cal);
}

int q6voice_cal_register(enum q6voice_mode mode, struct q6voice_calibration *cal)
{
	int i, ret;

	if (!cal)
		return 0;
	for (i = 0; i < Q6VOICE_CAL_TYPES; i++) {
		const struct q6voice_cal_protocol *protocol = &q6voice_cal_protocols[i];
		struct q6voice_cal_record *record = &cal->records[i];
		size_t size = i == Q6VOICE_CAL_DEVICE ?
			      offsetof(struct q6voice_cal_record, columns) : sizeof(*record);
		u32 opcode = (cal->per_vocoder & BIT(i)) ?
			     protocol->register_vocoder : protocol->register_legacy;

		if (!record->size)
			continue;
		record->handle = cpu_to_le32(cal->handle);
		ret = q6voice_shared_command(mode, protocol->service, opcode, record, size,
					     0, NULL, cal->lease);
		if (!ret || ret == -ETIMEDOUT)
			cal->registered |= BIT(i);
		if (ret)
			return ret;
	}
	return 0;
}

int q6voice_cal_deregister(enum q6voice_mode mode, struct q6voice_calibration *cal)
{
	int i, ret;

	if (!cal)
		return 0;
	for (i = Q6VOICE_CAL_TYPES - 1; i >= 0; i--) {
		const struct q6voice_cal_protocol *protocol = &q6voice_cal_protocols[i];
		u32 opcode = (cal->per_vocoder & BIT(i)) ?
			     protocol->deregister_vocoder : protocol->deregister_legacy;

		if (!(cal->registered & BIT(i)))
			continue;
		ret = q6voice_shared_command(mode, protocol->service, opcode, NULL, 0,
					     0, NULL, cal->lease);
		if (ret && ret != -ENOENT)
			return ret;
		cal->registered &= ~BIT(i);
	}
	return 0;
}

int q6voice_cal_release(enum q6voice_mode mode, struct q6voice_calibration *cal,
		       bool disconnected)
{
	int ret = -ENODEV;

	if (!cal)
		return 0;

	if (!disconnected) {
		__le32 map = cpu_to_le32(cal->handle);

		ret = q6voice_shared_command(mode, Q6VOICE_MVM, VSS_IMEMORY_CMD_UNMAP,
					     &map, sizeof(map), 0, NULL, cal->lease);
	}

	if (!ret || ret == -ESHUTDOWN) {
		snd_dma_free_pages(&cal->dma);
		q6dsp_dma_release_lease(cal->lease, NULL);
	} else {
		q6dsp_dma_release_lease(cal->lease, &cal->dma);
	}
	kfree(cal);
	return ret;
}

MODULE_IMPORT_NS("DMA_BUF");
