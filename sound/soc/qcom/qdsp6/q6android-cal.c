// SPDX-License-Identifier: GPL-2.0-only

#include <linux/compat.h>
#include <linux/dma-buf.h>
#include <linux/fs.h>
#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/msm_audio_calibration.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/soc/qcom/apr.h>
#include <linux/uaccess.h>

#include "q6adm.h"
#include "q6afe.h"
#include "q6core.h"
#include "q6dsp-dma.h"
#include "q6lsm.h"
#include "q6voice.h"

DEFINE_FREE(q6cal_dma_buf_put, struct dma_buf *,
	if (!IS_ERR_OR_NULL(_T))
		dma_buf_put(_T))

enum q6cal_ioctl_number {
	Q6CAL_ALLOC_NR = _IOC_NR(AUDIO_ALLOCATE_CALIBRATION),
	Q6CAL_DEALLOC_NR = _IOC_NR(AUDIO_DEALLOCATE_CALIBRATION),
	Q6CAL_SET_NR = _IOC_NR(AUDIO_SET_CALIBRATION),
	Q6CAL_POST_NR = _IOC_NR(AUDIO_POST_CALIBRATION),
};

enum q6cal_target {
	Q6CAL_UNSUPPORTED,
	Q6CAL_DMA_ONLY,
	Q6CAL_VOICE,
	Q6CAL_CORE,
	Q6CAL_ADM_CUSTOM,
	Q6CAL_ADM,
	Q6CAL_AFE,
};

struct q6cal_route {
	enum q6cal_target target;
	u8 type;
};

#define Q6CAL_VOICE_ROUTE(type) \
	{ IS_ENABLED(CONFIG_SND_SOC_QDSP6_VOICE) ? Q6CAL_VOICE : Q6CAL_DMA_ONLY, type }

/* The stock loader imports these buffers before its first CORE SET. */
static const struct q6cal_route q6cal_routes[MAX_CAL_TYPES] = {
	[CVP_VOCPROC_STATIC_CAL_TYPE] = Q6CAL_VOICE_ROUTE(Q6VOICE_CAL_STATIC),
	[CVP_VOCPROC_DYNAMIC_CAL_TYPE] = Q6CAL_VOICE_ROUTE(Q6VOICE_CAL_DYNAMIC),
	[CVS_VOCSTRM_STATIC_CAL_TYPE] = Q6CAL_VOICE_ROUTE(Q6VOICE_CAL_STREAM),
	[CVP_VOCDEV_CFG_CAL_TYPE] = Q6CAL_VOICE_ROUTE(Q6VOICE_CAL_DEVICE),
	[ADM_CUST_TOPOLOGY_CAL_TYPE] = { Q6CAL_ADM_CUSTOM },
	[ADM_AUDPROC_CAL_TYPE] = { Q6CAL_ADM, Q6ADM_CAL_AUDPROC },
	[ADM_AUDVOL_CAL_TYPE] = { Q6CAL_ADM, Q6ADM_CAL_AUDVOL },
	[ASM_CUST_TOPOLOGY_CAL_TYPE] = { Q6CAL_DMA_ONLY },
	[ASM_AUDSTRM_CAL_TYPE] = { Q6CAL_DMA_ONLY },
	[AFE_COMMON_RX_CAL_TYPE] = { Q6CAL_AFE, Q6AFE_CAL_COMMON_RX },
	[AFE_COMMON_TX_CAL_TYPE] = { Q6CAL_AFE, Q6AFE_CAL_COMMON_TX },
	[AFE_AANC_CAL_TYPE] = { Q6CAL_AFE, Q6AFE_CAL_AANC },
	[AFE_CUST_TOPOLOGY_CAL_TYPE] = { Q6CAL_AFE, Q6AFE_CAL_TOPOLOGY },
	[LSM_CUST_TOPOLOGY_CAL_TYPE] = { Q6CAL_DMA_ONLY },
	[LSM_CAL_TYPE] = { Q6CAL_DMA_ONLY },
	[ULP_AFE_CAL_TYPE] = { Q6CAL_DMA_ONLY },
	[ULP_LSM_CAL_TYPE] = { Q6CAL_DMA_ONLY },
	[AUDIO_CORE_METAINFO_CAL_TYPE] = { Q6CAL_DMA_ONLY },
	[CORE_CUSTOM_TOPOLOGIES_CAL_TYPE] = { Q6CAL_CORE },
	[ADM_RTAC_AUDVOL_CAL_TYPE] = { Q6CAL_ADM, Q6ADM_CAL_RTAC_AUDVOL },
	[AFE_LSM_TX_CAL_TYPE] = { Q6CAL_AFE, Q6AFE_CAL_LSM_TX },
	[ADM_LSM_AUDPROC_CAL_TYPE] = { Q6CAL_ADM, Q6ADM_CAL_LSM_AUDPROC },
	[ADM_LSM_AUDPROC_PERSISTENT_CAL_TYPE] = { Q6CAL_ADM, Q6ADM_CAL_LSM_PERSISTENT },
};

struct q6cal_slot {
	struct list_head node;
	struct device *service;
	struct dma_buf *buffer;
	struct q6dsp_dma_lease *lease;
	struct audio_cal_basic allocation;
};

struct q6cal {
	struct miscdevice misc;
	struct device *supplier;
	struct device *q6core;
	struct device *q6adm;
	struct device *q6afe;
	int adm_instance_id;
	struct list_head slots;
	struct mutex lock; /* Serializes loader requests, last close and removal. */
	struct kref refs;
	unsigned int open_count;
	bool removed;
};

struct q6cal_service_match {
	struct device_node *supplier;
	const char *compatible;
};

static int q6cal_match_service(struct device *dev, const void *data)
{
	const struct q6cal_service_match *match = data;
	struct device_node *supplier __free(device_node) = NULL;

	if (!of_device_is_compatible(dev->of_node, match->compatible))
		return 0;
	supplier = of_parse_phandle(dev->of_node, "qcom,dma-device", 0);
	return supplier == match->supplier;
}

static struct device *q6cal_find_service(struct q6cal *cal, const char *compatible)
{
	const struct q6cal_service_match match = {
		.supplier = cal->supplier->of_node,
		.compatible = compatible,
	};

	return bus_find_device(&aprbus, NULL, &match, q6cal_match_service);
}

static struct device *q6cal_get_service(struct q6cal *cal, struct device **cache,
					const char *compatible)
{
	struct device *dev = *cache;

	lockdep_assert_held(&cal->lock);
	if (dev && device_is_bound(dev))
		return dev;

	if (dev) {
		put_device(dev);
		*cache = NULL;
		if (cache == &cal->q6adm)
			cal->adm_instance_id = -1;
	}

	dev = q6cal_find_service(cal, compatible);
	if (dev)
		*cache = dev;
	return dev;
}

static int q6cal_adm_instance_id(struct q6cal *cal, struct device *adm)
{
	int ret;

	lockdep_assert_held(&cal->lock);
	if (cal->adm_instance_id >= 0 && adm == cal->q6adm && device_is_bound(adm))
		return cal->adm_instance_id;

	ret = q6adm_get_instance_id_support(adm);
	if (ret >= 0 && adm == cal->q6adm)
		cal->adm_instance_id = ret;
	return ret;
}

static int q6cal_drop_slot(struct q6cal_slot *slot)
{
	const struct audio_cal_basic *alloc = &slot->allocation;
	const struct q6cal_route *route = &q6cal_routes[alloc->hdr.cal_type];
	u32 number = alloc->cal_type.cal_hdr.buffer_number;
	int ret = 0;

	switch (route->target) {
	case Q6CAL_DMA_ONLY:
		if (alloc->hdr.cal_type == LSM_CUST_TOPOLOGY_CAL_TYPE ||
		    alloc->hdr.cal_type == LSM_CAL_TYPE)
			q6lsm_set_calibration(alloc->hdr.cal_type, number, 0, 0, 0, NULL, 0);
		q6dsp_dma_release_buffer(slot->lease, false);
		break;
	case Q6CAL_VOICE:
		ret = q6voice_cal_set_table(route->type, NULL, NULL, 0, false);
		break;
	case Q6CAL_CORE:
		ret = q6core_legacy_topology(slot->service, Q6CORE_TOPOLOGY_DEALLOC,
					     alloc, sizeof(*alloc), slot->buffer);
		break;
	case Q6CAL_ADM_CUSTOM:
		ret = q6adm_unmap_custom_topology(slot->service);
		break;
	case Q6CAL_ADM:
		ret = q6adm_unmap_cal_slot(slot->service, route->type, number);
		break;
	case Q6CAL_AFE:
		ret = q6afe_unmap_calibration(slot->service, route->type, number);
		break;
	default:
		break;
	}
	list_del(&slot->node);
	put_device(slot->service);
	dma_buf_put(slot->buffer);
	kfree(slot);
	return ret;
}

static int q6cal_alloc(struct q6cal *cal, const struct audio_cal_basic *request,
		       struct dma_buf *buffer)
{
	const struct q6cal_route *route = &q6cal_routes[request->hdr.cal_type];
	u32 number = request->cal_type.cal_hdr.buffer_number;
	struct q6cal_slot *slot __free(kfree) = NULL;
	struct device *service = NULL;
	struct device **cache = NULL;
	const char *compatible;
	phys_addr_t address;
	int ret;

	switch (route->target) {
	case Q6CAL_VOICE:
		if (number)
			return -EINVAL;
		fallthrough;
	case Q6CAL_DMA_ONLY:
		compatible = NULL;
		break;
	case Q6CAL_CORE:
		compatible = "qcom,q6core";
		cache = &cal->q6core;
		break;
	case Q6CAL_ADM_CUSTOM:
		if (number)
			return -EINVAL;
		fallthrough;
	case Q6CAL_ADM:
		compatible = "qcom,q6adm";
		cache = &cal->q6adm;
		break;
	case Q6CAL_AFE:
		compatible = "qcom,q6afe";
		cache = &cal->q6afe;
		break;
	default:
		return -EOPNOTSUPP;
	}
	if (compatible) {
		service = q6cal_get_service(cal, cache, compatible);
		if (!service)
			return -ENODEV;
	}

	slot = kzalloc_obj(*slot);
	if (!slot)
		return -ENOMEM;
	switch (route->target) {
	case Q6CAL_VOICE:
		ret = 0;
		break;
	case Q6CAL_DMA_ONLY:
		/* These 4.14 clients defer their first DSP command until SET or use. */
		slot->lease = q6dsp_dma_import_buffer(cal->supplier, buffer, &address);
		ret = PTR_ERR_OR_ZERO(slot->lease);
		break;
	case Q6CAL_CORE:
		ret = q6core_legacy_topology(service, Q6CORE_TOPOLOGY_ALLOC,
					     request, sizeof(*request), buffer);
		break;
	case Q6CAL_ADM_CUSTOM:
		ret = q6adm_map_custom_topology(service, buffer);
		break;
	case Q6CAL_ADM:
		ret = q6adm_map_cal_slot(service, route->type, number, buffer);
		break;
	case Q6CAL_AFE:
		ret = q6afe_map_calibration(service, route->type, number, buffer);
		break;
	default:
		return -EOPNOTSUPP;
	}
	if (ret)
		return ret;
	get_dma_buf(buffer);
	slot->buffer = buffer;
	slot->allocation = *request;
	slot->service = service ? get_device(service) : NULL;
	list_add_tail(&slot->node, &cal->slots);
	retain_and_null_ptr(slot);
	return 0;
}

static int q6cal_set_voice_table(struct q6cal_slot *slot, const struct audio_cal_basic *request)
{
	const struct q6cal_route *route = &q6cal_routes[request->hdr.cal_type];
	struct q6voice_cal_key key = {};
	u32 bytes = request->cal_type.cal_data.cal_size;
	bool per_vocoder = request->cal_type.cal_hdr.version & PER_VOCODER_CAL_BIT_MASK;

	switch (route->type) {
	case Q6VOICE_CAL_STATIC: {
		const struct audio_cal_vocproc *cal = (const void *)request;
		const struct audio_cal_info_vocproc *info = &cal->cal_type.cal_info;

		key.rx_acdb = info->rx_acdb_id;
		key.tx_acdb = info->tx_acdb_id;
		break;
	}
	case Q6VOICE_CAL_DEVICE: {
		const struct audio_cal_vocdev_cfg *cal = (const void *)request;
		const struct audio_cal_info_vocdev_cfg *info = &cal->cal_type.cal_info;

		key.rx_acdb = info->rx_acdb_id;
		key.tx_acdb = info->tx_acdb_id;
		break;
	}
	case Q6VOICE_CAL_DYNAMIC: {
		const struct audio_cal_vocvol *cal = (const void *)request;
		const struct audio_cal_info_vocvol *info = &cal->cal_type.cal_info;

		key.rx_acdb = info->rx_acdb_id;
		key.tx_acdb = info->tx_acdb_id;
		break;
	}
	}
	if (bytes && route->type != Q6VOICE_CAL_STREAM &&
	    (!key.rx_acdb || key.rx_acdb > INT_MAX || !key.tx_acdb || key.tx_acdb > INT_MAX))
		return -EINVAL;
	return q6voice_cal_set_table(route->type, &key, slot->buffer, bytes, per_vocoder);
}

static bool q6cal_is_lsm_audproc(int type)
{
	return type == ADM_LSM_AUDPROC_CAL_TYPE || type == ADM_LSM_AUDPROC_PERSISTENT_CAL_TYPE;
}

static int q6cal_set(struct q6cal *cal, struct q6cal_slot *slot,
		     const struct audio_cal_basic *request, size_t size)
{
	const struct q6cal_route *route = &q6cal_routes[request->hdr.cal_type];
	int type = request->hdr.cal_type;
	bool listen = q6cal_is_lsm_audproc(type);
	struct device *dev = slot->service;
	u32 bytes = request->cal_type.cal_data.cal_size;
	int ret;

	if (bytes > slot->buffer->size || !IS_ALIGNED(bytes, sizeof(u32)))
		return -EINVAL;
	if (q6cal_routes[request->hdr.cal_type].target == Q6CAL_VOICE)
		return q6cal_set_voice_table(slot, request);
	if (request->hdr.cal_type == CORE_CUSTOM_TOPOLOGIES_CAL_TYPE)
		return q6core_legacy_topology(dev, Q6CORE_TOPOLOGY_SET, request, size,
					     slot->buffer);
	if (type == LSM_CAL_TYPE || type == LSM_CUST_TOPOLOGY_CAL_TYPE) {
		const struct audio_cal_lsm *cal = (const void *)request;
		u32 app = 0;
		u32 acdb_id = 0;

		if (type == LSM_CAL_TYPE) {
			if (bytes && cal->cal_type.cal_info.app_type <= 0)
				return -EINVAL;
			app = cal->cal_type.cal_info.app_type;
			acdb_id = cal->cal_type.cal_info.acdb_id;
		}
		ret = dma_buf_begin_cpu_access(slot->buffer, DMA_TO_DEVICE);
		if (ret)
			return ret;
		ret = dma_buf_end_cpu_access(slot->buffer, DMA_TO_DEVICE);
		if (ret)
			return ret;
		return q6lsm_set_calibration(type, request->cal_type.cal_hdr.buffer_number,
					    app, acdb_id, 0, slot->buffer, bytes);
	}
	if (request->hdr.cal_type != ADM_CUST_TOPOLOGY_CAL_TYPE &&
	    request->hdr.cal_type != ADM_AUDPROC_CAL_TYPE &&
	    request->hdr.cal_type != AFE_COMMON_RX_CAL_TYPE &&
	    request->hdr.cal_type != AFE_COMMON_TX_CAL_TYPE &&
	    request->hdr.cal_type != AFE_LSM_TX_CAL_TYPE && !listen)
		return -EOPNOTSUPP;

	if (bytes) {
		ret = dma_buf_begin_cpu_access(slot->buffer, DMA_TO_DEVICE);
		if (ret)
			return ret;
		ret = dma_buf_end_cpu_access(slot->buffer, DMA_TO_DEVICE);
		if (ret)
			return ret;
	}
	if (request->hdr.cal_type == ADM_CUST_TOPOLOGY_CAL_TYPE)
		return q6adm_set_custom_topology(dev, bytes);
	if (request->hdr.cal_type == AFE_COMMON_RX_CAL_TYPE ||
	    request->hdr.cal_type == AFE_COMMON_TX_CAL_TYPE ||
	    request->hdr.cal_type == AFE_LSM_TX_CAL_TYPE) {
		const struct audio_cal_afe *afe = (const void *)request;
		const struct audio_cal_info_afe *info = &afe->cal_type.cal_info;
		struct device *adm = q6cal_get_service(cal, &cal->q6adm, "qcom,q6adm");
		int path = route->type == Q6AFE_CAL_COMMON_RX ? RX_DEVICE : TX_DEVICE;

		if (!adm)
			return -ENODEV;
		if (bytes && (info->path != path || info->acdb_id <= 0 || info->sample_rate <= 0))
			return -EINVAL;
		ret = q6cal_adm_instance_id(cal, adm);
		if (ret < 0)
			return ret;
		return q6afe_set_common_calibration(dev, route->type,
						    request->cal_type.cal_hdr.buffer_number,
						    info->acdb_id, info->sample_rate, ret, bytes);
	}

	const struct audio_cal_audproc *audproc = (const void *)request;
	const struct audio_cal_info_audproc *info = &audproc->cal_type.cal_info;
	struct q6adm_audproc_key key = {
		.acdb_id = info->acdb_id,
		.path = info->path,
		.app_type = info->app_type,
		.sample_rate = info->sample_rate,
	};

	if (bytes && (info->acdb_id <= 0 || info->app_type <= 0 || info->sample_rate <= 0))
		return -EINVAL;
	if (listen) {
		if (bytes && key.path != Q6ADM_CAL_TX)
			return -EINVAL;
		key.path = Q6ADM_CAL_LSM_TX;
	}
	ret = q6cal_adm_instance_id(cal, dev);
	if (ret < 0)
		return ret;
	return q6adm_set_audproc(dev, route->type, request->cal_type.cal_hdr.buffer_number, &key,
			       ret ? Q6ADM_CAL_PARAM_V3 : Q6ADM_CAL_PARAM_V2, bytes);
}

static struct q6cal_slot *q6cal_find_slot(struct q6cal *cal, const struct audio_cal_basic *request)
{
	struct q6cal_slot *slot;

	list_for_each_entry(slot, &cal->slots, node) {
		if (slot->allocation.hdr.cal_type == request->hdr.cal_type &&
		    slot->allocation.cal_type.cal_hdr.buffer_number ==
		    request->cal_type.cal_hdr.buffer_number)
			return slot;
	}
	return NULL;
}

static bool q6cal_is_voice_topology(int type)
{
	return IS_ENABLED(CONFIG_SND_SOC_QDSP6_VOICE) &&
	       (type == CVP_VOC_RX_TOPOLOGY_CAL_TYPE || type == CVP_VOC_TX_TOPOLOGY_CAL_TYPE);
}

static int q6cal_voice_topology(enum q6cal_ioctl_number nr,
				const struct audio_cal_basic *request)
{
	const struct audio_cal_voc_top *record = (const void *)request;
	const struct audio_cal_type_basic *body = &request->cal_type;
	const struct audio_cal_info_voc_top *info = &record->cal_type.cal_info;
	bool capture = request->hdr.cal_type == CVP_VOC_TX_TOPOLOGY_CAL_TYPE;
	struct q6voice_topology topology = {};

	if (body->cal_data.cal_size || body->cal_data.mem_handle > 0 ||
	    body->cal_hdr.buffer_number)
		return -EINVAL;

	if (nr == Q6CAL_ALLOC_NR)
		return 0;
	if (nr == Q6CAL_SET_NR) {
		if (info->acdb_id <= 0 || info->topology < 0 ||
		    info->num_channels > Q6VOICE_MAX_CHANNELS)
			return -EINVAL;
		topology.topology = info->topology;
		topology.acdb_id = info->acdb_id;
		topology.channels = info->num_channels;
		memcpy(topology.map, info->channel_mapping, sizeof(topology.map));
	}

	q6voice_set_topology(capture, &topology);
	return 0;
}

static enum q6voice_cal_type q6cal_voice_column_type(int type)
{
	if (!IS_ENABLED(CONFIG_SND_SOC_QDSP6_VOICE))
		return Q6VOICE_CAL_TYPES;

	switch (type) {
	case CVS_VOCSTRM_STATIC_COL_CAL_TYPE:
		return Q6VOICE_CAL_STREAM;
	case CVP_VOCPROC_STATIC_COL_CAL_TYPE:
		return Q6VOICE_CAL_STATIC;
	case CVP_VOCPROC_DYNAMIC_COL_CAL_TYPE:
		return Q6VOICE_CAL_DYNAMIC;
	default:
		return Q6VOICE_CAL_TYPES;
	}
}

static int q6cal_voice_columns(enum q6cal_ioctl_number nr, enum q6voice_cal_type type,
			       const struct audio_cal_basic *request)
{
	const struct audio_cal_voc_col *record = (const void *)request;
	const struct audio_cal_type_basic *body = &request->cal_type;
	const struct audio_cal_info_voc_col *info = &record->cal_type.cal_info;
	struct q6voice_cal_key key = {};
	u32 bytes = body->cal_data.cal_size;

	if (body->cal_data.mem_handle > 0 || body->cal_hdr.buffer_number ||
	    (nr != Q6CAL_SET_NR && bytes))
		return -EINVAL;
	if (nr == Q6CAL_ALLOC_NR)
		return 0;
	if (nr == Q6CAL_SET_NR) {
		if (info->rx_acdb_id < 0 || info->tx_acdb_id < 0 ||
		    (bytes && (bytes < sizeof(u32) || info->data.num_columns > MAX_VOICE_COLUMNS)))
			return -EINVAL;
		key.rx_acdb = info->rx_acdb_id;
		key.tx_acdb = info->tx_acdb_id;
	}
	return q6voice_cal_set_columns(type, &key, bytes ? &info->data : NULL, bytes);
}

static int q6cal_execute(struct q6cal *cal, enum q6cal_ioctl_number nr,
			 const struct audio_cal_basic *request,
			 size_t size)
{
	const struct audio_cal_type_basic *body = &request->cal_type;
	enum q6voice_cal_type column_type = q6cal_voice_column_type(request->hdr.cal_type);
	struct dma_buf *buffer __free(q6cal_dma_buf_put) = NULL;
	struct device *adm;
	struct q6cal_slot *slot;
	int ret;

	guard(mutex)(&cal->lock);
	if (cal->removed)
		return -ENODEV;
	if (q6cal_is_voice_topology(request->hdr.cal_type))
		return q6cal_voice_topology(nr, request);
	if (column_type != Q6VOICE_CAL_TYPES)
		return q6cal_voice_columns(nr, column_type, request);
	if (nr == Q6CAL_SET_NR && request->hdr.cal_type == LSM_TOPOLOGY_CAL_TYPE) {
		const struct audio_cal_lsm_top *top = (const void *)request;
		const struct audio_cal_info_lsm_top *info = &top->cal_type.cal_info;

		if (body->cal_data.cal_size || body->cal_data.mem_handle > 0 || info->app_type <= 0)
			return -EINVAL;
		return q6lsm_set_calibration(LSM_TOPOLOGY_CAL_TYPE, body->cal_hdr.buffer_number,
					    info->app_type, info->acdb_id, info->topology, NULL, 0);
	}
	if (nr == Q6CAL_SET_NR && (request->hdr.cal_type == ADM_TOPOLOGY_CAL_TYPE ||
				  request->hdr.cal_type == ADM_LSM_TOPOLOGY_CAL_TYPE)) {
		adm = q6cal_get_service(cal, &cal->q6adm, "qcom,q6adm");
		return adm ? q6adm_set_legacy_topology(adm, request, size) : -ENODEV;
	}
	if (request->hdr.cal_type == AFE_HW_DELAY_CAL_TYPE) {
		struct device *afe = q6cal_get_service(cal, &cal->q6afe, "qcom,q6afe");
		u32 bytes = body->cal_data.cal_size;

		if (body->cal_data.mem_handle > 0 || (nr != Q6CAL_SET_NR && bytes))
			return -EINVAL;
		if (!afe)
			return -ENODEV;
		if (nr == Q6CAL_ALLOC_NR)
			return 0;
		if (nr == Q6CAL_DEALLOC_NR || !bytes)
			return q6afe_set_device_hw_delay(afe, body->cal_hdr.buffer_number,
							 false, 0, NULL, 0);

		const struct audio_cal_hw_delay *delay = (const void *)request;
		const struct audio_cal_info_hw_delay *info = &delay->cal_type.cal_info;
		struct q6afe_hw_delay_entry entries[MAX_HW_DELAY_ENTRIES];
		u32 count, i;

		if (bytes < sizeof(info->data.num_entries) || info->acdb_id <= 0 ||
		    (info->path != RX_DEVICE && info->path != TX_DEVICE))
			return -EINVAL;
		count = info->data.num_entries;
		if (count > MAX_HW_DELAY_ENTRIES ||
		    sizeof(info->data.num_entries) + count * sizeof(info->data.entry[0]) > bytes)
			return -EINVAL;
		for (i = 0; i < count; i++) {
			entries[i].sample_rate = info->data.entry[i].sample_rate;
			entries[i].delay_usec = info->data.entry[i].delay_usec;
		}
		return q6afe_set_device_hw_delay(afe, body->cal_hdr.buffer_number,
						 info->path == TX_DEVICE, info->acdb_id,
						 entries, count);
	}
	if (nr == Q6CAL_SET_NR && (request->hdr.cal_type == AFE_TOPOLOGY_CAL_TYPE ||
				  request->hdr.cal_type == AFE_LSM_TOPOLOGY_CAL_TYPE)) {
		const struct audio_cal_afe_top *afe_top = (const void *)request;
		const struct audio_cal_info_afe_top *info = &afe_top->cal_type.cal_info;
		struct device *afe = q6cal_get_service(cal, &cal->q6afe, "qcom,q6afe");
		bool listen = request->hdr.cal_type == AFE_LSM_TOPOLOGY_CAL_TYPE;

		if (body->cal_data.cal_size || body->cal_data.mem_handle > 0 ||
		    info->acdb_id <= 0 ||
		    (info->path != RX_DEVICE && info->path != TX_DEVICE))
			return -EINVAL;
		if (!afe)
			return -ENODEV;
		return q6afe_set_device_topology(afe, body->cal_hdr.buffer_number,
						 info->path == TX_DEVICE, info->acdb_id,
						 info->topology, listen);
	}
	if (q6cal_routes[request->hdr.cal_type].target == Q6CAL_UNSUPPORTED)
		return -EOPNOTSUPP;
	if (nr != Q6CAL_SET_NR && body->cal_data.cal_size)
		return -EINVAL;
	buffer = dma_buf_get(body->cal_data.mem_handle);
	if (IS_ERR(buffer))
		return PTR_ERR(buffer);
	slot = q6cal_find_slot(cal, request);
	if (nr == Q6CAL_ALLOC_NR) {
		if (slot) {
			ret = q6cal_drop_slot(slot);
			if (ret && ret != -ENODEV && ret != -ENOENT && ret != -ESHUTDOWN)
				return ret;
		}
		return q6cal_alloc(cal, request, buffer);
	}
	if (!slot || slot->buffer != buffer)
		return -ENOENT;
	if (nr == Q6CAL_DEALLOC_NR)
		return q6cal_drop_slot(slot);
	return q6cal_set(cal, slot, request, size);
}

static long q6cal_ioctl_common(struct file *file, unsigned int cmd, void __user *arg,
			       size_t pointer_size)
{
	struct audio_cal_basic *request __free(kfree) = NULL;
	enum q6cal_ioctl_number nr = _IOC_NR(cmd);
	enum q6voice_cal_type column_type;
	size_t expected = sizeof(*request);
	s32 size;

	if (_IOC_TYPE(cmd) != CAL_IOCTL_MAGIC || _IOC_DIR(cmd) != (_IOC_READ | _IOC_WRITE) ||
	    _IOC_SIZE(cmd) != pointer_size || nr < Q6CAL_ALLOC_NR || nr > Q6CAL_POST_NR)
		return -EFAULT;
	if (nr != Q6CAL_ALLOC_NR && nr != Q6CAL_DEALLOC_NR && nr != Q6CAL_SET_NR)
		return -EOPNOTSUPP;
	if (get_user(size, (s32 __user *)arg))
		return -EFAULT;
	if (size < (s32)sizeof(*request) || size > MAX_IOCTL_CMD_SIZE)
		return -EINVAL;
	request = memdup_user(arg, size);
	if (IS_ERR(request)) {
		long err = PTR_ERR(request);

		request = NULL;
		return err;
	}
	if (request->hdr.data_size != size || request->hdr.version != VERSION_0_0 ||
	    request->hdr.cal_type < 0 || request->hdr.cal_type >= MAX_CAL_TYPES ||
	    request->hdr.cal_type_size != size - sizeof(request->hdr) ||
	    request->cal_type.cal_hdr.buffer_number < 0 ||
	    request->cal_type.cal_data.cal_size < 0 ||
	    request->cal_type.cal_hdr.version & ~PER_VOCODER_CAL_BIT_MASK)
		return -EINVAL;
	column_type = q6cal_voice_column_type(request->hdr.cal_type);
	if (nr == Q6CAL_SET_NR && column_type != Q6VOICE_CAL_TYPES) {
		u32 bytes = request->cal_type.cal_data.cal_size;

		if (bytes > Q6VOICE_CAL_COLUMNS_MAX)
			return -EINVAL;
		expected = bytes ? offsetof(struct audio_cal_voc_col, cal_type.cal_info.data) + bytes :
				   sizeof(struct audio_cal_voc_col);
	} else if (nr == Q6CAL_SET_NR && (request->hdr.cal_type == ADM_TOPOLOGY_CAL_TYPE ||
					 request->hdr.cal_type == ADM_LSM_TOPOLOGY_CAL_TYPE))
		expected = sizeof(struct audio_cal_adm_top);
	else if (nr == Q6CAL_SET_NR && q6cal_is_voice_topology(request->hdr.cal_type))
		expected = sizeof(struct audio_cal_voc_top);
	else if (nr == Q6CAL_SET_NR && (request->hdr.cal_type == ADM_AUDPROC_CAL_TYPE ||
				       q6cal_is_lsm_audproc(request->hdr.cal_type)))
		expected = sizeof(struct audio_cal_audproc);
	else if (nr == Q6CAL_SET_NR && (request->hdr.cal_type == AFE_TOPOLOGY_CAL_TYPE ||
				       request->hdr.cal_type == AFE_LSM_TOPOLOGY_CAL_TYPE))
		expected = sizeof(struct audio_cal_afe_top);
	else if (nr == Q6CAL_SET_NR && request->hdr.cal_type == AFE_HW_DELAY_CAL_TYPE) {
		u32 bytes = request->cal_type.cal_data.cal_size;

		if (bytes > sizeof(struct audio_cal_hw_delay_data))
			return -EINVAL;
		expected = bytes ? offsetof(struct audio_cal_hw_delay, cal_type.cal_info.data) + bytes :
				   sizeof(struct audio_cal_hw_delay);
	}
	else if (nr == Q6CAL_SET_NR && request->hdr.cal_type == LSM_TOPOLOGY_CAL_TYPE)
		expected = sizeof(struct audio_cal_lsm_top);
	else if (nr == Q6CAL_SET_NR && request->hdr.cal_type == LSM_CAL_TYPE)
		expected = sizeof(struct audio_cal_lsm);
	else if (nr == Q6CAL_SET_NR && (request->hdr.cal_type == AFE_COMMON_RX_CAL_TYPE ||
				       request->hdr.cal_type == AFE_COMMON_TX_CAL_TYPE ||
				       request->hdr.cal_type == AFE_LSM_TX_CAL_TYPE))
		expected = sizeof(struct audio_cal_afe);
	else if (nr == Q6CAL_SET_NR && q6cal_routes[request->hdr.cal_type].target == Q6CAL_VOICE) {
		switch (q6cal_routes[request->hdr.cal_type].type) {
		case Q6VOICE_CAL_STATIC:
			expected = sizeof(struct audio_cal_vocproc);
			break;
		case Q6VOICE_CAL_DYNAMIC:
			expected = sizeof(struct audio_cal_vocvol);
			break;
		case Q6VOICE_CAL_DEVICE:
			expected = sizeof(struct audio_cal_vocdev_cfg);
			break;
		}
	} else if (nr == Q6CAL_SET_NR && request->hdr.cal_type != CORE_CUSTOM_TOPOLOGIES_CAL_TYPE &&
		 request->hdr.cal_type != ADM_CUST_TOPOLOGY_CAL_TYPE &&
		 request->hdr.cal_type != LSM_CUST_TOPOLOGY_CAL_TYPE)
		return -EOPNOTSUPP;
	if (size != expected)
		return -EINVAL;
	return q6cal_execute(file->private_data, nr, request, size);
}

static long q6cal_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	return q6cal_ioctl_common(file, cmd, (void __user *)arg, sizeof(void *));
}

#ifdef CONFIG_COMPAT
static long q6cal_compat_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	return q6cal_ioctl_common(file, cmd, compat_ptr(arg), sizeof(compat_uptr_t));
}
#endif

static void q6cal_free(struct kref *ref)
{
	struct q6cal *cal = container_of(ref, struct q6cal, refs);

	kfree(cal);
}

static int q6cal_open(struct inode *inode, struct file *file)
{
	struct q6cal *cal = container_of(file->private_data, struct q6cal, misc);

	guard(mutex)(&cal->lock);
	if (cal->removed)
		return -ENODEV;
	kref_get(&cal->refs);
	cal->open_count++;
	file->private_data = cal;
	return 0;
}

static int q6cal_release(struct inode *inode, struct file *file)
{
	struct q6cal *cal = file->private_data;
	struct q6cal_slot *slot, *next;

	scoped_guard(mutex, &cal->lock) {
		if (!--cal->open_count) {
			list_for_each_entry_safe(slot, next, &cal->slots, node)
				q6cal_drop_slot(slot);
			cal->adm_instance_id = -1;
			q6lsm_clear_calibration();
		}
	}
	kref_put(&cal->refs, q6cal_free);
	return 0;
}

static const struct file_operations q6cal_fops = {
	.owner = THIS_MODULE,
	.open = q6cal_open,
	.release = q6cal_release,
	.unlocked_ioctl = q6cal_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = q6cal_compat_ioctl,
#endif
};

static int q6cal_probe(struct platform_device *pdev)
{
	struct q6cal *cal;
	int ret;

	if (!pdev->dev.parent ||
	    !of_device_is_compatible(pdev->dev.parent->of_node, "qcom,sm8150-adsp-dma"))
		return -ENODEV;
	cal = kzalloc_obj(*cal);
	if (!cal)
		return -ENOMEM;
	cal->supplier = pdev->dev.parent;
	cal->adm_instance_id = -1;
	cal->misc = (struct miscdevice) {
		.name = "msm_audio_cal",
		.minor = MISC_DYNAMIC_MINOR,
		.fops = &q6cal_fops,
		.parent = &pdev->dev,
	};
	mutex_init(&cal->lock);
	INIT_LIST_HEAD(&cal->slots);
	kref_init(&cal->refs);
	ret = misc_register(&cal->misc);
	if (ret) {
		kfree(cal);
		return ret;
	}
	platform_set_drvdata(pdev, cal);
	return 0;
}

static void q6cal_remove(struct platform_device *pdev)
{
	struct q6cal *cal = platform_get_drvdata(pdev);
	struct q6cal_slot *slot, *next;

	misc_deregister(&cal->misc);
	scoped_guard(mutex, &cal->lock) {
		cal->removed = true;
		list_for_each_entry_safe(slot, next, &cal->slots, node)
			q6cal_drop_slot(slot);
		put_device(cal->q6core);
		cal->q6core = NULL;
		put_device(cal->q6adm);
		cal->q6adm = NULL;
		put_device(cal->q6afe);
		cal->q6afe = NULL;
		cal->adm_instance_id = -1;
		q6lsm_clear_calibration();
	}
	kref_put(&cal->refs, q6cal_free);
}

static struct platform_driver q6cal_driver = {
	.probe = q6cal_probe,
	.remove = q6cal_remove,
	.driver.name = "q6android-cal",
};
module_platform_driver(q6cal_driver);

MODULE_DESCRIPTION("Qualcomm Android audio calibration loader");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("DMA_BUF");
