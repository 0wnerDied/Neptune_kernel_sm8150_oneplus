// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2013-2019, The Linux Foundation. All rights reserved.

#include <linux/completion.h>
#include <linux/dma-buf.h>
#include <linux/module.h>
#include <linux/msm_audio_calibration.h>
#include <linux/of.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/soc/qcom/apr.h>
#include <linux/unaligned.h>
#include <uapi/sound/lsm_params.h>

#include "q6core.h"
#include "q6dsp-dma.h"
#include "q6dsp-errno.h"
#include "q6lsm.h"

#define Q6LSM_MAP		0x00012a7f
#define Q6LSM_MAP_RSP		0x00012a80
#define Q6LSM_UNMAP		0x00012a81
#define Q6LSM_OPEN_TX		0x00012a82
#define Q6LSM_SET_PARAMS	0x00012a83
#define Q6LSM_READ		0x00012a8a
#define Q6LSM_OPEN_TX_V2	0x00012a8b
#define Q6LSM_ADD_TOPOLOGIES	0x00012a8c
#define Q6LSM_SET_PARAMS_V2	0x00012a8f
#define Q6LSM_SET_PARAMS_V3	0x00012a92
#define Q6LSM_OPEN_TX_V3	0x00012a95

#define Q6LSM_API_MULTI_STAGE	3
#define Q6LSM_MAP_POOL		3
#define Q6LSM_TIMEOUT_MS	1000

struct q6lsm {
	struct apr_device *apr;
	struct device *dma;
	struct q6lsm_pcm_data *pcm;
	struct mutex lock; /* Protects APR dispatch, outstanding replies and session ownership. */
	struct q6lsm_session *sessions[Q6LSM_MAX_SESSIONS];
	u32 custom_generation;
	u32 sequence;
	unsigned long retired;
	bool removed;
};

struct q6lsm_session {
	struct q6lsm *lsm;
	void (*event)(void *priv, const struct apr_resp_pkt *pkt);
	void *priv;
	struct mutex xact_lock; /* Serializes the command and its response. */
	struct completion done;
	u32 token;
	u32 opcode;
	u32 handle;
	u32 acdb_id;
	int status;
	u16 id;
	bool topology;
	bool instance_id;
	bool dead;
};

struct q6lsm_cal {
	struct list_head node;
	struct dma_buf *buffer;
	u32 size;
	u32 slot;
	u32 app_type;
	u32 acdb_id;
	u32 topology;
	int type;
};

struct q6lsm_wire_memory {
	__le32 addr_lo;
	__le32 addr_hi;
	__le32 handle;
};

struct q6lsm_params_v3 {
	struct apr_hdr hdr;
	struct q6lsm_wire_memory mem;
	__le32 bytes;
	u8 data[];
};

struct q6lsm_params_v2 {
	struct apr_hdr hdr;
	__le32 bytes;
	struct q6lsm_wire_memory mem;
	u8 data[];
};

struct q6lsm_param_v3 {
	__le32 module;
	__le16 instance;
	__le16 reserved;
	__le32 param;
	__le32 bytes;
};

struct q6lsm_param_v2 {
	__le32 module;
	__le32 param;
	__le32 bytes;
};

static_assert(sizeof(struct q6lsm_wire_memory) == 12);
static_assert(offsetof(struct q6lsm_params_v3, data) == APR_HDR_SIZE + 16);
static_assert(offsetof(struct q6lsm_params_v2, data) == APR_HDR_SIZE + 16);
static_assert(sizeof(struct q6lsm_param_v3) == 16);
static_assert(sizeof(struct q6lsm_param_v2) == 12);

static DEFINE_MUTEX(q6lsm_cal_lock);
static LIST_HEAD(q6lsm_calibrations);
static u32 q6lsm_custom_generation;

void q6lsm_set_pcm_data(struct device *dev, struct q6lsm_pcm_data *data)
{
	struct q6lsm *lsm = dev_get_drvdata(dev);

	lsm->pcm = data;
}

struct q6lsm_pcm_data *q6lsm_pcm_data(struct device *dev)
{
	struct q6lsm *lsm = dev_get_drvdata(dev);

	return lsm->pcm;
}

int q6lsm_set_calibration(int type, u32 slot, u32 app_type, u32 acdb_id, u32 topology,
			  struct dma_buf *buffer, u32 size)
{
	struct q6lsm_cal *cal;

	guard(mutex)(&q6lsm_cal_lock);
	list_for_each_entry(cal, &q6lsm_calibrations, node)
		if (cal->type == type && cal->slot == slot)
			goto found;
	if (!size && !topology)
		return 0;

	cal = kzalloc_obj(*cal);
	if (!cal)
		return -ENOMEM;
	cal->type = type;
	cal->slot = slot;
	list_add_tail(&cal->node, &q6lsm_calibrations);
found:
	if (cal->buffer)
		dma_buf_put(cal->buffer);
	if (!size && !topology) {
		list_del(&cal->node);
		kfree(cal);
		return 0;
	}
	if (buffer)
		get_dma_buf(buffer);
	cal->buffer = buffer;
	cal->size = size;
	cal->app_type = app_type;
	cal->acdb_id = acdb_id;
	cal->topology = topology;
	if (type == LSM_CUST_TOPOLOGY_CAL_TYPE)
		q6lsm_custom_generation++;
	return 0;
}

void q6lsm_clear_calibration(void)
{
	struct q6lsm_cal *cal, *tmp;

	guard(mutex)(&q6lsm_cal_lock);
	list_for_each_entry_safe(cal, tmp, &q6lsm_calibrations, node) {
		list_del(&cal->node);
		if (cal->buffer)
			dma_buf_put(cal->buffer);
		kfree(cal);
	}
}

static u32 q6lsm_topology(u32 app_type, u32 *acdb_id)
{
	const struct q6lsm_cal *cal;

	guard(mutex)(&q6lsm_cal_lock);
	list_for_each_entry(cal, &q6lsm_calibrations, node) {
		if (cal->type != LSM_TOPOLOGY_CAL_TYPE || (app_type && app_type != cal->app_type))
			continue;
		*acdb_id = cal->acdb_id;
		return cal->topology;
	}
	return 0;
}

struct q6lsm_session *q6lsm_alloc_session(struct device *dev, unsigned int id,
					void (*event)(void *, const struct apr_resp_pkt *),
					void *priv)
{
	struct q6lsm *lsm = dev_get_drvdata(dev);
	struct q6lsm_session *session __free(kfree) = NULL;

	if (!id || id > ARRAY_SIZE(lsm->sessions))
		return ERR_PTR(-EINVAL);

	session = kzalloc_obj(*session);
	if (!session)
		return ERR_PTR(-ENOMEM);

	session->lsm = lsm;
	session->event = event;
	session->priv = priv;
	session->id = id;
	init_completion(&session->done);
	mutex_init(&session->xact_lock);

	guard(mutex)(&lsm->lock);
	if (lsm->removed)
		return ERR_PTR(-ENODEV);
	if (lsm->sessions[id - 1] || test_bit(id - 1, &lsm->retired))
		return ERR_PTR(-EBUSY);
	lsm->sessions[id - 1] = session;
	return no_free_ptr(session);
}

void q6lsm_free_session(struct q6lsm_session *session)
{
	scoped_guard(mutex, &session->lsm->lock)
		session->lsm->sessions[session->id - 1] = NULL;
	kfree(session);
}

void q6lsm_retire_session(struct q6lsm_session *session)
{
	guard(mutex)(&session->lsm->lock);
	set_bit(session->id - 1, &session->lsm->retired);
}

bool q6lsm_session_dead(const struct q6lsm_session *session)
{
	return READ_ONCE(session->dead);
}

bool q6lsm_uses_topology(const struct q6lsm_session *session)
{
	return session->topology;
}

u32 q6lsm_acdb_id(const struct q6lsm_session *session)
{
	return session->acdb_id;
}

static int q6lsm_status(u32 status)
{
	switch (status) {
	case ADSP_EOK:
		return 0;
	case ADSP_EBADPARAM:
		return -EINVAL;
	case ADSP_EUNSUPPORTED:
		return -EOPNOTSUPP;
	case ADSP_EHANDLE:
		return -ENOENT;
	case ADSP_EALREADY:
		return -EALREADY;
	case ADSP_ENOTREADY:
		return -EAGAIN;
	case ADSP_EBUSY:
		return -EBUSY;
	default:
		return -EREMOTEIO;
	}
}

static int q6lsm_callback(struct apr_device *adev, const struct apr_resp_pkt *pkt)
{
	struct q6lsm *lsm = dev_get_drvdata(&adev->dev);
	const struct apr_hdr *hdr = &pkt->hdr;
	const u8 *data = pkt->payload;
	struct q6lsm_session *session;
	u32 id = hdr->dest_port & 0xff;

	if (!id)
		id = (hdr->token >> 8) & 0xff;
	if (!id || id > ARRAY_SIZE(lsm->sessions))
		return 0;

	guard(mutex)(&lsm->lock);
	session = lsm->sessions[id - 1];
	if (!session || session->dead)
		return 0;

	switch (hdr->opcode) {
	case APR_BASIC_RSP_RESULT:
		if (pkt->payload_size < 2 * sizeof(u32))
			break;
		if (get_unaligned_le32(data) == Q6LSM_READ) {
			if (get_unaligned_le32(data + sizeof(u32)))
				session->event(session->priv, pkt);
			break;
		}
		if (hdr->token != session->token || get_unaligned_le32(data) != session->opcode ||
		    completion_done(&session->done))
			break;
		if (get_unaligned_le32(data + sizeof(u32)) == ADSP_EPENDING)
			break;
		session->status = q6lsm_status(get_unaligned_le32(data + sizeof(u32)));
		if (session->opcode != Q6LSM_MAP || session->status)
			complete_all(&session->done);
		break;
	case Q6LSM_MAP_RSP:
		if (pkt->payload_size < sizeof(u32) || hdr->token != session->token ||
		    session->opcode != Q6LSM_MAP || completion_done(&session->done))
			break;
		session->handle = get_unaligned_le32(data);
		session->status = session->handle ? 0 : -EPROTO;
		complete_all(&session->done);
		break;
	default:
		session->event(session->priv, pkt);
		break;
	}
	return 0;
}

static int q6lsm_send(struct q6lsm_session *session, struct apr_hdr *hdr, u16 size,
		      u32 opcode, struct q6dsp_dma_lease *lease, u32 *handle)
{
	struct q6lsm *lsm = session->lsm;
	u16 port = session->id | (session->id << 8);
	int ret;

	guard(mutex)(&session->xact_lock);
	scoped_guard(mutex, &lsm->lock) {
		if (session->dead)
			return -ESHUTDOWN;

		reinit_completion(&session->done);
		session->opcode = opcode;
		session->token = (++lsm->sequence << 16) | port;
		session->status = 0;
		session->handle = 0;

		*hdr = (struct apr_hdr) {
			.hdr_field = APR_SEQ_CMD_HDR_FIELD,
			.pkt_size = size,
			.src_port = port,
			.dest_port = port,
			.token = session->token,
			.opcode = opcode,
		};
		if (opcode == Q6LSM_MAP || opcode == Q6LSM_UNMAP) {
			hdr->src_port = 0;
			hdr->dest_port = session->id;
		} else if (opcode == Q6LSM_ADD_TOPOLOGIES) {
			hdr->dest_port = 0;
		}
		ret = lease ? q6dsp_dma_send_packet(lease, lsm->apr, (struct apr_pkt *)hdr) :
			      apr_send_pkt(lsm->apr, (struct apr_pkt *)hdr);
	}
	if (ret < 0)
		return ret;
	if (!wait_for_completion_timeout(&session->done, msecs_to_jiffies(Q6LSM_TIMEOUT_MS)))
		return -ETIMEDOUT;

	guard(mutex)(&lsm->lock);
	if (handle)
		*handle = session->handle;
	return session->status;
}

int q6lsm_command(struct q6lsm_session *session, u32 opcode)
{
	struct apr_hdr hdr;

	return q6lsm_send(session, &hdr, sizeof(hdr), opcode, NULL, NULL);
}

static struct q6lsm_wire_memory q6lsm_wire_addr(phys_addr_t addr, u32 handle)
{
	return (struct q6lsm_wire_memory) {
		.addr_lo = cpu_to_le32(lower_32_bits(addr)),
		.addr_hi = cpu_to_le32(upper_32_bits(addr)),
		.handle = cpu_to_le32(handle),
	};
}

static int q6lsm_map(struct q6lsm_session *session, struct q6dsp_dma_lease *lease,
		     phys_addr_t addr, size_t size, u32 *handle)
{
	struct {
		struct apr_hdr hdr;
		__le16 pool;
		__le16 num_regions;
		__le32 property;
		__le32 addr_lo;
		__le32 addr_hi;
		__le32 size;
	} __packed pkt = {
		.pool = cpu_to_le16(Q6LSM_MAP_POOL),
		.num_regions = cpu_to_le16(1),
		.addr_lo = cpu_to_le32(lower_32_bits(addr)),
		.addr_hi = cpu_to_le32(upper_32_bits(addr)),
		.size = cpu_to_le32(size),
	};

	if (!IS_ALIGNED(addr, SZ_4K) || !IS_ALIGNED(size, SZ_4K) || !size || size > U32_MAX)
		return -EINVAL;
	return q6lsm_send(session, &pkt.hdr, sizeof(pkt), Q6LSM_MAP, lease, handle);
}

static int q6lsm_unmap(struct q6lsm_session *session, struct q6dsp_dma_lease *lease, u32 handle)
{
	struct {
		struct apr_hdr hdr;
		__le32 handle;
	} __packed pkt = {
		.handle = cpu_to_le32(handle),
	};

	return q6lsm_send(session, &pkt.hdr, sizeof(pkt), Q6LSM_UNMAP, lease, NULL);
}

int q6lsm_alloc_buffer(struct q6lsm_session *session, struct q6lsm_buffer *buffer, size_t size)
{
	int ret;

	ret = snd_dma_alloc_pages(SNDRV_DMA_TYPE_DEV, session->lsm->dma, PAGE_ALIGN(size),
				  &buffer->dma);
	if (ret)
		return ret;
	ret = q6dsp_dma_encode_address(buffer->dma.addr, buffer->dma.bytes, &buffer->addr);
	if (ret) {
		snd_dma_free_pages(&buffer->dma);
		buffer->dma.area = NULL;
	}
	return ret;
}

int q6lsm_map_buffer(struct q6lsm_session *session, struct q6lsm_buffer *buffer)
{
	int ret;

	if (buffer->handle)
		return 0;
	if (!buffer->dma.area)
		return -EINVAL;
	buffer->lease = q6dsp_dma_begin_lease(session->lsm->dma);
	if (IS_ERR(buffer->lease)) {
		ret = PTR_ERR(buffer->lease);
		buffer->lease = NULL;
		return ret;
	}
	ret = q6lsm_map(session, buffer->lease, buffer->addr, buffer->dma.bytes, &buffer->handle);
	if (ret) {
		q6dsp_dma_release_lease(buffer->lease, ret == -ETIMEDOUT ? &buffer->dma : NULL);
		if (ret == -ETIMEDOUT)
			buffer->dma.area = NULL;
		buffer->lease = NULL;
	}
	return ret;
}

void q6lsm_release_buffer(struct q6lsm_session *session, struct q6lsm_buffer *buffer)
{
	int ret = 0;

	if (buffer->handle)
		ret = q6lsm_unmap(session, buffer->lease, buffer->handle);
	if (buffer->lease)
		q6dsp_dma_release_lease(buffer->lease, ret ? &buffer->dma : NULL);
	if (buffer->dma.area && !ret)
		snd_dma_free_pages(&buffer->dma);
	*buffer = (struct q6lsm_buffer) {};
}

static int q6lsm_send_params(struct q6lsm_session *session, const struct q6lsm_wire_memory *mem,
			     struct q6dsp_dma_lease *lease, const void *data, u32 bytes,
			     bool legacy)
{
	void *packet __free(kfree) = NULL;
	u32 payload = data ? bytes : 0;
	u32 size, opcode;

	if (payload > U16_MAX - sizeof(struct q6lsm_params_v3))
		return -EMSGSIZE;

	size = sizeof(struct q6lsm_params_v3) + payload;
	packet = kzalloc(size, GFP_KERNEL);
	if (!packet)
		return -ENOMEM;

	if (session->instance_id) {
		struct q6lsm_params_v3 *pkt = packet;

		pkt->bytes = cpu_to_le32(bytes);
		if (mem)
			pkt->mem = *mem;
		if (data)
			memcpy(pkt->data, data, bytes);
		opcode = Q6LSM_SET_PARAMS_V3;
	} else {
		struct q6lsm_params_v2 *pkt = packet;

		pkt->bytes = cpu_to_le32(bytes);
		if (mem)
			pkt->mem = *mem;
		if (data)
			memcpy(pkt->data, data, bytes);
		opcode = legacy ? Q6LSM_SET_PARAMS : Q6LSM_SET_PARAMS_V2;
	}
	return q6lsm_send(session, packet, size, opcode, lease, NULL);
}

static size_t q6lsm_pack_param(struct q6lsm_session *session, void *dest,
			       const struct q6lsm_param *param, const void *data, u32 size)
{
	size_t header;

	if (session->instance_id) {
		struct q6lsm_param_v3 *wire = dest;

		*wire = (struct q6lsm_param_v3) {
			.module = cpu_to_le32(param->module),
			.instance = cpu_to_le16(param->instance),
			.param = cpu_to_le32(param->param),
			.bytes = cpu_to_le32(size),
		};
		header = sizeof(*wire);
	} else {
		struct q6lsm_param_v2 *wire = dest;

		*wire = (struct q6lsm_param_v2) {
			.module = cpu_to_le32(param->module),
			.param = cpu_to_le32(param->param),
			.bytes = cpu_to_le32(size),
		};
		header = sizeof(*wire);
	}

	if (size)
		memcpy(dest + header, data, size);
	return header + size;
}

int q6lsm_set_param(struct q6lsm_session *session, const struct q6lsm_param *param,
		    const void *data, u32 size, bool legacy)
{
	u8 *payload __free(kfree) = NULL;
	size_t bytes;

	if (size > U16_MAX - sizeof(struct q6lsm_param_v3) - sizeof(struct q6lsm_params_v3))
		return -EMSGSIZE;
	payload = kzalloc(sizeof(struct q6lsm_param_v3) + size, GFP_KERNEL);
	if (!payload)
		return -ENOMEM;
	bytes = q6lsm_pack_param(session, payload, param, data, size);
	return q6lsm_send_params(session, NULL, NULL, payload, bytes, legacy);
}

int q6lsm_set_custom_params(struct q6lsm_session *session, const void *data, u32 size)
{
	size_t header = session->instance_id ? sizeof(struct q6lsm_param_v3) :
					      sizeof(struct q6lsm_param_v2);

	if (size < header)
		return -EINVAL;
	return q6lsm_send_params(session, NULL, NULL, data, size, false);
}

static int q6lsm_send_cal(struct q6lsm_session *session, int type, u32 app_type)
{
	struct q6lsm *lsm = session->lsm;
	struct q6lsm_wire_memory mem;
	struct q6dsp_dma_lease *lease;
	struct q6lsm_cal *cal;
	phys_addr_t addr;
	u32 handle;
	int ret, unmap;

	guard(mutex)(&q6lsm_cal_lock);
	if (type == LSM_CUST_TOPOLOGY_CAL_TYPE && lsm->custom_generation == q6lsm_custom_generation)
		return 0;

	list_for_each_entry(cal, &q6lsm_calibrations, node)
		if (cal->type == type && cal->buffer && (!app_type || app_type == cal->app_type))
			goto found;
	return 0;
found:
	lease = q6dsp_dma_import_buffer(lsm->dma, cal->buffer, &addr);
	if (IS_ERR(lease))
		return PTR_ERR(lease);
	ret = q6lsm_map(session, lease, addr, cal->buffer->size, &handle);
	if (ret) {
		q6dsp_dma_release_buffer(lease, ret == -ETIMEDOUT);
		return ret;
	}

	mem = q6lsm_wire_addr(addr, handle);
	if (type == LSM_CUST_TOPOLOGY_CAL_TYPE) {
		struct {
			struct apr_hdr hdr;
			struct q6lsm_wire_memory mem;
			__le32 size;
		} __packed pkt = {
			.mem = mem,
			.size = cpu_to_le32(cal->size),
		};

		ret = q6lsm_send(session, &pkt.hdr, sizeof(pkt), Q6LSM_ADD_TOPOLOGIES, lease, NULL);
		if (!ret)
			lsm->custom_generation = q6lsm_custom_generation;
	} else {
		ret = q6lsm_send_params(session, &mem, lease, NULL, cal->size, true);
	}

	unmap = q6lsm_unmap(session, lease, handle);
	q6dsp_dma_release_buffer(lease, unmap);
	return ret ?: unmap;
}

int q6lsm_set_model(struct q6lsm_session *session, struct q6lsm_buffer *buffer,
		    const struct q6lsm_param *param, const void *data, u32 size, u32 app_type)
{
	struct q6lsm_wire_memory mem;
	size_t bytes;
	int ret;

	if (buffer->dma.area)
		return -EBUSY;
	ret = q6lsm_alloc_buffer(session, buffer, sizeof(struct q6lsm_param_v3) + size);
	if (ret)
		return ret;

	bytes = q6lsm_pack_param(session, buffer->dma.area, param, data, size);
	ret = q6lsm_map_buffer(session, buffer);
	if (ret)
		goto release;
	mem = q6lsm_wire_addr(buffer->addr, buffer->handle);
	ret = q6lsm_send_params(session, &mem, buffer->lease, NULL, bytes, false);
	if (!ret)
		return q6lsm_send_cal(session, LSM_CAL_TYPE, app_type);
release:
	q6lsm_release_buffer(session, buffer);
	return ret;
}

int q6lsm_open_session(struct q6lsm_session *session, const struct snd_lsm_session_data_v2 *config,
		      bool instance_id)
{
	struct q6core_svc_api_info api = {};
	struct {
		struct apr_hdr hdr;
		__le32 stages;
		struct {
			__le32 topology;
			__le32 lpi;
		} stage[LSM_MAX_STAGES_PER_SESSION];
	} __packed pkt = {
		.stages = cpu_to_le32(config->num_stages),
	};
	struct {
		struct apr_hdr hdr;
		__le16 app;
		__le16 reserved;
		__le32 rate;
	} __packed legacy = {
		.app = cpu_to_le16(config->app_id),
		.rate = cpu_to_le32(LSM_INPUT_SAMPLE_RATE_16K),
	};
	u32 topology;
	int ret;

	session->instance_id = instance_id;
	ret = q6lsm_send_cal(session, LSM_CUST_TOPOLOGY_CAL_TYPE, 0);
	if (ret)
		return ret;
	ret = q6core_get_svc_api_info(APR_SVC_LSM, &api);
	if (ret < 0 && config->num_stages > 1)
		return ret;

	if (config->stage_info[0].app_type && api.api_version >= Q6LSM_API_MULTI_STAGE) {
		for (u32 i = 0; i < config->num_stages; i++) {
			u32 acdb_id;

			topology = q6lsm_topology(config->stage_info[i].app_type, &acdb_id);
			if (!topology)
				return -ENODATA;
			if (!i)
				session->acdb_id = acdb_id;
			pkt.stage[i].topology = cpu_to_le32(topology);
			pkt.stage[i].lpi = cpu_to_le32(config->stage_info[i].lpi_enable);
		}
		ret = q6lsm_send(session, &pkt.hdr, offsetof(typeof(pkt), stage) +
				 config->num_stages * sizeof(pkt.stage[0]),
				 Q6LSM_OPEN_TX_V3, NULL, NULL);
	} else {
		if (config->num_stages != 1)
			return -EOPNOTSUPP;
		topology = q6lsm_topology(config->stage_info[0].app_type, &session->acdb_id);
		if (topology) {
			pkt.stages = cpu_to_le32(topology);
			ret = q6lsm_send(session, &pkt.hdr, offsetof(typeof(pkt), stage),
					 Q6LSM_OPEN_TX_V2, NULL, NULL);
		} else {
			if (config->stage_info[0].app_type)
				return -ENODATA;
			ret = q6lsm_send(session, &legacy.hdr, sizeof(legacy),
					 Q6LSM_OPEN_TX, NULL, NULL);
		}
	}
	if (!ret)
		session->topology = !!topology;
	return ret;
}

int q6lsm_read_buffer(struct q6lsm_session *session, struct q6lsm_buffer *buffer,
		      u32 offset, u32 bytes, u32 token)
{
	u16 port = session->id | (session->id << 8);
	struct {
		struct apr_hdr hdr;
		struct q6lsm_wire_memory mem;
		__le32 size;
	} __packed pkt = {
		.hdr = {
			.hdr_field = APR_SEQ_CMD_HDR_FIELD,
			.pkt_size = sizeof(pkt),
			.src_port = port,
			.dest_port = port,
			.opcode = Q6LSM_READ,
			.token = (token << 16) | port,
		},
		.mem = q6lsm_wire_addr(buffer->addr + offset, buffer->handle),
		.size = cpu_to_le32(bytes),
	};
	int ret;

	guard(mutex)(&session->lsm->lock);
	if (session->dead)
		return -ESHUTDOWN;
	ret = q6dsp_dma_send_packet(buffer->lease, session->lsm->apr, (struct apr_pkt *)&pkt);
	return ret < 0 ? ret : 0;
}

static int q6lsm_probe(struct apr_device *adev)
{
	struct device *dev = &adev->dev;
	struct q6lsm *lsm;

	lsm = devm_kzalloc(dev, sizeof(*lsm), GFP_KERNEL);
	if (!lsm)
		return -ENOMEM;
	lsm->dma = q6dsp_dma_get_device(dev);
	if (IS_ERR(lsm->dma))
		return dev_err_probe(dev, PTR_ERR(lsm->dma), "failed to obtain audio DMA device\n");
	lsm->apr = adev;
	mutex_init(&lsm->lock);
	dev_set_drvdata(dev, lsm);
	return q6lsm_register_pcm(dev);
}

static void q6lsm_ssr_down(struct apr_device *adev)
{
	struct q6lsm *lsm = dev_get_drvdata(&adev->dev);

	guard(mutex)(&lsm->lock);
	lsm->removed = true;
	for (unsigned int i = 0; i < ARRAY_SIZE(lsm->sessions); i++) {
		struct q6lsm_session *session = lsm->sessions[i];

		if (!session)
			continue;
		WRITE_ONCE(session->dead, true);
		session->status = -ESHUTDOWN;
		complete_all(&session->done);
		session->event(session->priv, NULL);
	}
}

static void q6lsm_ssr_up(struct apr_device *adev)
{
	struct q6lsm *lsm = dev_get_drvdata(&adev->dev);

	guard(mutex)(&lsm->lock);
	lsm->removed = false;
}

static void q6lsm_remove(struct apr_device *adev)
{
	q6lsm_ssr_down(adev);
}

static const struct of_device_id q6lsm_of_match[2] = {
	{ .compatible = "qcom,q6lsm" },
};
MODULE_DEVICE_TABLE(of, q6lsm_of_match);

static struct apr_driver q6lsm_driver = {
	.probe = q6lsm_probe,
	.remove = q6lsm_remove,
	.ssr_down = q6lsm_ssr_down,
	.ssr_up = q6lsm_ssr_up,
	.callback = q6lsm_callback,
	.driver = {
		.name = "qcom-q6lsm",
		.of_match_table = q6lsm_of_match,
	},
};
module_apr_driver(q6lsm_driver);

MODULE_DESCRIPTION("Qualcomm QDSP6 Listen service");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("DMA_BUF");
