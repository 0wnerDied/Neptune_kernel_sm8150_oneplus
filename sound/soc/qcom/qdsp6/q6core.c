// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2011-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2018, Linaro Limited

#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-buf.h>
#include <linux/slab.h>
#include <linux/wait.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/sched.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/jiffies.h>
#include <linux/sizes.h>
#include <linux/soc/qcom/apr.h>
#include <linux/unaligned.h>
#include "q6core.h"
#include "q6dsp-dma.h"
#include "q6dsp-errno.h"

#define ADSP_STATE_READY_TIMEOUT_MS    3000
#define Q6_READY_TIMEOUT_MS 100
#define AVCS_CMD_ADSP_EVENT_GET_STATE		0x0001290C
#define AVCS_CMDRSP_ADSP_EVENT_GET_STATE	0x0001290D
#define AVCS_GET_VERSIONS       0x00012905
#define AVCS_GET_VERSIONS_RSP   0x00012906
#define AVCS_CMD_GET_FWK_VERSION	0x001292c
#define AVCS_CMDRSP_GET_FWK_VERSION	0x001292d
#define AVCS_CMD_REGISTER_TOPOLOGIES		0x00012923
#define AVCS_CMD_SHARED_MEM_MAP_REGIONS		0x00012924
#define AVCS_CMDRSP_SHARED_MEM_MAP_REGIONS	0x00012925
#define AVCS_CMD_SHARED_MEM_UNMAP_REGIONS	0x00012926
#define AVCS_CMD_DEREGISTER_TOPOLOGIES		0x0001292a
#define AVCS_CMD_LOAD_TOPOLOGY_MODULES		0x0001296c
#define AVCS_MEMORY_MAP_SHMEM8_4K_POOL		3
#define AVCS_DEREGISTER_ALL_CUSTOM_TOPOLOGIES	2
#define AVCS_TOPOLOGY_TOKEN			BIT(31)
#define AVCS_TOPOLOGY_TIMEOUT_MS		1000
#define CORE_CUSTOM_TOPOLOGIES_CAL_TYPE		39

struct avcs_topology_map {
	struct apr_hdr hdr;
	__le16 pool;
	__le16 regions;
	__le32 property;
	__le32 addr_lo;
	__le32 addr_hi;
	__le32 size;
} __packed;

struct avcs_topology_payload {
	__le32 addr_lo;
	__le32 addr_hi;
	__le32 handle;
	__le32 size;
} __packed;

struct avcs_topology_register {
	struct apr_hdr hdr;
	struct avcs_topology_payload payload;
} __packed;

struct avcs_topology_deregister {
	struct apr_hdr hdr;
	struct avcs_topology_payload payload;
	__le32 mode;
} __packed;

struct avcs_topology_unmap {
	struct apr_hdr hdr;
	__le32 handle;
} __packed;

struct avcs_topology_load {
	struct apr_hdr hdr;
	__le32 topology;
} __packed;

struct q6core_topology_reply {
	struct completion done;
	u32 token;
	u32 opcode;
	u32 value;
	int status;
};

struct q6core_legacy_record {
	__le32 size;
	__le32 version;
	__le32 type;
	__le32 type_size;
	__le32 buffer_version;
	__le32 slot;
	__le32 data_size;
	__le32 fd;
};

struct avcs_svc_info {
	uint32_t service_id;
	uint32_t version;
} __packed;

struct avcs_cmdrsp_get_version {
	uint32_t build_id;
	uint32_t num_services;
	struct avcs_svc_info svc_api_info[];
} __packed;

/* for ADSP2.8 and above */
struct avcs_svc_api_info {
	uint32_t service_id;
	uint32_t api_version;
	uint32_t api_branch_version;
} __packed;

struct avcs_cmdrsp_get_fwk_version {
	uint32_t build_major_version;
	uint32_t build_minor_version;
	uint32_t build_branch_version;
	uint32_t build_subbranch_version;
	uint32_t num_services;
	struct avcs_svc_api_info svc_api_info[];
} __packed;

struct q6core {
	struct apr_device *adev;
	wait_queue_head_t wait;
	uint32_t avcs_state;
	struct device *dma_dev;
	struct q6dsp_dma_lease *topology_lease;
	struct dma_buf *topology_buffer;
	phys_addr_t topology_addr;
	u32 topology_payload_size;
	bool topology_registered;
	struct q6core_topology_reply topology_reply;
	spinlock_t topology_lock; /* Protects the asynchronous topology reply. */
	bool offline;
	bool resp_received;
	uint32_t num_services;
	struct avcs_cmdrsp_get_fwk_version *fwk_version;
	struct avcs_cmdrsp_get_version *svc_version;
	bool fwk_version_supported;
	bool get_state_supported;
	bool get_version_supported;
	bool is_version_requested;
};

static DEFINE_MUTEX(q6core_lock); /* Serializes requests and service removal. */
static struct q6core *g_core;
static u32 q6core_topology_sequence;

static void q6core_topology_response(struct q6core *core, const struct apr_resp_pkt *data)
{
	struct q6core_topology_reply *reply = &core->topology_reply;
	const u8 *payload;
	u32 status;

	guard(spinlock_irqsave)(&core->topology_lock);
	if (data->hdr.token != reply->token || completion_done(&reply->done))
		return;

	switch (data->hdr.opcode) {
	case AVCS_CMDRSP_SHARED_MEM_MAP_REGIONS:
		if (reply->opcode != AVCS_CMD_SHARED_MEM_MAP_REGIONS)
			return;
		if (data->payload_size >= (int)sizeof(u32))
			reply->value = get_unaligned_le32(data->payload);
		if (reply->value)
			reply->status = 0;
		break;
	case AVCS_CMDRSP_ADSP_EVENT_GET_STATE:
		if (reply->opcode != AVCS_CMD_ADSP_EVENT_GET_STATE)
			return;
		if (data->payload_size >= (int)sizeof(u32)) {
			reply->value = get_unaligned_le32(data->payload);
			reply->status = 0;
		}
		break;
	case APR_BASIC_RSP_RESULT:
		if (data->payload_size < 2 * (int)sizeof(u32))
			break;
		payload = data->payload;
		if (get_unaligned_le32(payload) != reply->opcode)
			return;
		status = get_unaligned_le32(payload + sizeof(u32));
		if (status == ADSP_EPENDING || (!status &&
		    (reply->opcode == AVCS_CMD_SHARED_MEM_MAP_REGIONS ||
		     reply->opcode == AVCS_CMD_ADSP_EVENT_GET_STATE)))
			return;
		switch (status) {
		case ADSP_EOK:
			reply->status = 0;
			break;
		case ADSP_EBADPARAM:
		case ADSP_EUNSUPPORTED:
		case ADSP_EVERSION:
		case ADSP_ENORESOURCE:
		case ADSP_ENOMEMORY:
			reply->status = -EINVAL;
			break;
		default:
			reply->status = -EREMOTEIO;
			break;
		}
		break;
	default:
		return;
	}

	complete_all(&reply->done);
}

static int q6core_callback(struct apr_device *adev, const struct apr_resp_pkt *data)
{
	struct q6core *core = dev_get_drvdata(&adev->dev);
	const struct aprv2_ibasic_rsp_result_t *result;
	const struct apr_hdr *hdr = &data->hdr;

	if (hdr->token & AVCS_TOPOLOGY_TOKEN) {
		q6core_topology_response(core, data);
		return 0;
	}
	if (data->payload_size <= 0)
		return -EPROTO;

	result = data->payload;
	switch (hdr->opcode) {
	case APR_BASIC_RSP_RESULT:{
		if (data->payload_size < (int)sizeof(*result))
			return -EPROTO;
		switch (result->opcode) {
		case AVCS_GET_VERSIONS:
			if (result->status == ADSP_EUNSUPPORTED)
				core->get_version_supported = false;
			core->resp_received = true;
			break;
		case AVCS_CMD_GET_FWK_VERSION:
			if (result->status == ADSP_EUNSUPPORTED)
				core->fwk_version_supported = false;
			core->resp_received = true;
			break;
		case AVCS_CMD_ADSP_EVENT_GET_STATE:
			if (result->status == ADSP_EUNSUPPORTED)
				core->get_state_supported = false;
			core->resp_received = true;
			break;
		case AVCS_CMD_LOAD_TOPOLOGY_MODULES:
			if (result->status && result->status != ADSP_EALREADY)
				dev_dbg(&adev->dev, "topology module preload failed: %#x\n",
					result->status);
			return 0;
		}
		break;
	}
	case AVCS_CMDRSP_GET_FWK_VERSION: {
		struct avcs_cmdrsp_get_fwk_version *fwk;
		size_t size;

		if (data->payload_size < (int)sizeof(*fwk))
			return -EPROTO;
		if (core->fwk_version)
			return 0;
		fwk = data->payload;
		size = struct_size(fwk, svc_api_info, fwk->num_services);
		if (size > data->payload_size)
			return -EPROTO;
		core->fwk_version = kmemdup(data->payload, size, GFP_ATOMIC);
		if (!core->fwk_version)
			return -ENOMEM;

		core->fwk_version_supported = true;
		core->resp_received = true;

		break;
	}
	case AVCS_GET_VERSIONS_RSP: {
		struct avcs_cmdrsp_get_version *v;
		size_t size;

		if (data->payload_size < (int)sizeof(*v))
			return -EPROTO;
		if (core->svc_version)
			return 0;
		v = data->payload;
		size = struct_size(v, svc_api_info, v->num_services);
		if (size > data->payload_size)
			return -EPROTO;
		core->svc_version = kmemdup(data->payload, size, GFP_ATOMIC);
		if (!core->svc_version)
			return -ENOMEM;

		core->get_version_supported = true;
		core->resp_received = true;

		break;
	}
	case AVCS_CMDRSP_ADSP_EVENT_GET_STATE:
		if (data->payload_size < (int)sizeof(u32))
			return -EPROTO;
		core->get_state_supported = true;
		core->avcs_state = result->opcode;

		core->resp_received = true;
		break;
	default:
		dev_err(&adev->dev, "Message id from adsp core svc: 0x%x\n",
			hdr->opcode);
		break;
	}

	if (core->resp_received)
		wake_up(&core->wait);

	return 0;
}

static int q6core_send_topology(struct q6core *core, struct q6dsp_dma_lease *lease,
				struct apr_hdr *hdr, size_t size,
				u32 opcode, u32 *value, bool *uncertain)
{
	struct q6core_topology_reply *reply = &core->topology_reply;
	int ret;

	lockdep_assert_held(&q6core_lock);
	if (READ_ONCE(core->offline))
		return -ENETRESET;
	hdr->hdr_field = APR_SEQ_CMD_HDR_FIELD;
	hdr->pkt_size = size;
	hdr->opcode = opcode;
	hdr->token = AVCS_TOPOLOGY_TOKEN | (++q6core_topology_sequence & ~AVCS_TOPOLOGY_TOKEN);
	scoped_guard(spinlock_irqsave, &core->topology_lock) {
		reinit_completion(&reply->done);
		reply->token = hdr->token;
		reply->opcode = opcode;
		reply->status = -EPROTO;
		reply->value = 0;
	}

	ret = lease ? q6dsp_dma_send_packet(lease, core->adev, (struct apr_pkt *)hdr) :
		      apr_send_pkt(core->adev, (struct apr_pkt *)hdr);
	if (ret >= 0)
		wait_for_completion_timeout(&reply->done,
					    msecs_to_jiffies(AVCS_TOPOLOGY_TIMEOUT_MS));

	guard(spinlock_irqsave)(&core->topology_lock);
	if (ret >= 0) {
		ret = completion_done(&reply->done) ? reply->status : -ETIMEDOUT;
		if (value)
			*value = reply->value;
		if (uncertain)
			*uncertain = ret && ret != -EINVAL;
	}
	reply->token = 0;
	return ret;
}

static void q6core_release_topology(struct q6core *core, bool retire, bool drop_buffer)
{
	lockdep_assert_held(&q6core_lock);
	if (core->topology_lease)
		q6dsp_dma_release_buffer(core->topology_lease, retire);
	core->topology_lease = NULL;
	core->topology_registered = false;
	if (drop_buffer) {
		if (core->topology_buffer)
			dma_buf_put(core->topology_buffer);
		core->topology_buffer = NULL;
		core->topology_payload_size = 0;
	}
}

static int q6core_ensure_topology_mapped(struct q6core *core)
{
	struct q6dsp_dma_lease *lease;

	lockdep_assert_held(&q6core_lock);
	if (core->topology_lease)
		return 0;
	if (!core->topology_buffer)
		return -ENOENT;
	lease = q6dsp_dma_import_buffer(core->dma_dev, core->topology_buffer,
					&core->topology_addr);
	if (IS_ERR(lease))
		return PTR_ERR(lease);
	if (!IS_ALIGNED(core->topology_addr, SZ_4K)) {
		q6dsp_dma_release_buffer(lease, false);
		return -ERANGE;
	}
	core->topology_lease = lease;
	return 0;
}

static int q6core_register_legacy_topology(struct q6core *core, u32 size)
{
	struct apr_hdr state = {};
	struct avcs_topology_deregister deregister = {
		.mode = cpu_to_le32(AVCS_DEREGISTER_ALL_CUSTOM_TOPOLOGIES),
	};
	struct avcs_topology_map map = {
		.pool = cpu_to_le16(AVCS_MEMORY_MAP_SHMEM8_4K_POOL),
		.regions = cpu_to_le16(1),
		.addr_lo = cpu_to_le32(lower_32_bits(core->topology_addr)),
		.addr_hi = cpu_to_le32(upper_32_bits(core->topology_addr)),
		.size = cpu_to_le32(core->topology_buffer->size),
	};
	struct avcs_topology_register registration = {
		.payload.addr_lo = map.addr_lo,
		.payload.addr_hi = map.addr_hi,
		.payload.size = cpu_to_le32(size),
	};
	struct avcs_topology_unmap unmap = {};
	bool uncertain = false;
	u32 value;
	int ret, unmap_ret;

	ret = dma_buf_begin_cpu_access(core->topology_buffer, DMA_TO_DEVICE);
	if (ret)
		return ret;
	ret = dma_buf_end_cpu_access(core->topology_buffer, DMA_TO_DEVICE);
	if (ret)
		return ret;
	ret = q6core_send_topology(core, core->topology_lease, &state, sizeof(state),
				   AVCS_CMD_ADSP_EVENT_GET_STATE, &value, NULL);
	if (ret || !value)
		return ret ?: -EAGAIN;

	ret = q6core_send_topology(core, core->topology_lease, &deregister.hdr, sizeof(deregister),
				   AVCS_CMD_DEREGISTER_TOPOLOGIES, NULL, NULL);
	if (ret)
		return ret;
	ret = q6core_send_topology(core, core->topology_lease, &map.hdr, sizeof(map),
				   AVCS_CMD_SHARED_MEM_MAP_REGIONS, &value, &uncertain);
	if (ret) {
		if (uncertain)
			q6core_release_topology(core, true, false);
		return ret;
	}

	registration.payload.handle = cpu_to_le32(value);
	ret = q6core_send_topology(core, core->topology_lease, &registration.hdr,
				   sizeof(registration), AVCS_CMD_REGISTER_TOPOLOGIES,
				   NULL, NULL);
	unmap.handle = cpu_to_le32(value);
	unmap_ret = q6core_send_topology(core, core->topology_lease, &unmap.hdr, sizeof(unmap),
					 AVCS_CMD_SHARED_MEM_UNMAP_REGIONS, NULL, NULL);
	if (unmap_ret)
		q6core_release_topology(core, true, false);
	return ret ?: unmap_ret;
}

/**
 * q6core_legacy_topology() - Process the Android type 39 calibration record
 * @dev: native CORE service device held by the caller
 * @op: operation selected by the calibration dispatcher
 * @record: borrowed 32-byte type 39 record copied from the loader
 * @size: byte size of @record
 * @buffer: borrowed DMA-BUF resolved from the record's file descriptor
 *
 * ALLOC pins the buffer through the persistent DMA supplier. SET registers
 * the populated bytes from the same buffer. DEALLOC releases the slot.
 * The caller finishes writing the buffer before SET and serializes writes
 * with the DSP transaction.
 * Return: zero on success or a negative errno.
 */
int q6core_legacy_topology(struct device *dev, enum q6core_topology_op op,
			   const void *record, size_t size, struct dma_buf *buffer)
{
	const struct q6core_legacy_record *wire = record;
	struct q6dsp_dma_lease *lease;
	struct q6core *core;
	u32 payload_size;

	if (!record || !buffer || size != sizeof(*wire) ||
	    get_unaligned_le32(&wire->size) != size ||
	    get_unaligned_le32(&wire->version) || get_unaligned_le32(&wire->buffer_version) ||
	    get_unaligned_le32(&wire->type) != CORE_CUSTOM_TOPOLOGIES_CAL_TYPE ||
	    get_unaligned_le32(&wire->type_size) !=
		size - offsetof(typeof(*wire), buffer_version) ||
	    get_unaligned_le32(&wire->slot) || (s32)get_unaligned_le32(&wire->fd) < 0)
		return -EINVAL;
	payload_size = get_unaligned_le32(&wire->data_size);

	guard(mutex)(&q6core_lock);
	core = g_core;
	if (!core || &core->adev->dev != dev)
		return -ENODEV;
	if (!core->dma_dev)
		return -EOPNOTSUPP;

	switch (op) {
	case Q6CORE_TOPOLOGY_ALLOC:
		if (payload_size || !buffer->size || buffer->size > U32_MAX ||
		    !IS_ALIGNED(buffer->size, SZ_4K))
			return -EINVAL;
		if (core->topology_buffer)
			return -EBUSY;
		lease = q6dsp_dma_import_buffer(core->dma_dev, buffer, &core->topology_addr);
		if (IS_ERR(lease))
			return PTR_ERR(lease);
		if (!IS_ALIGNED(core->topology_addr, SZ_4K)) {
			q6dsp_dma_release_buffer(lease, false);
			return -ERANGE;
		}
		get_dma_buf(buffer);
		core->topology_lease = lease;
		core->topology_buffer = buffer;
		return 0;
	case Q6CORE_TOPOLOGY_SET: {
		int ret;

		if (core->topology_buffer != buffer)
			return -ENOENT;
		if (!payload_size || payload_size > buffer->size ||
		    !IS_ALIGNED(payload_size, sizeof(u32)))
			return -EINVAL;
		if (READ_ONCE(core->offline))
			return -ENETRESET;
		core->topology_registered = false;
		ret = q6core_ensure_topology_mapped(core);
		if (ret)
			return ret;
		ret = q6core_register_legacy_topology(core, payload_size);
		if (!ret) {
			core->topology_payload_size = payload_size;
			core->topology_registered = true;
		}
		return ret;
	}
	case Q6CORE_TOPOLOGY_DEALLOC:
		if (payload_size)
			return -EINVAL;
		if (core->topology_buffer != buffer)
			return -ENOENT;
		q6core_release_topology(core, false, true);
		return 0;
	}
	return -EINVAL;
}
EXPORT_SYMBOL_GPL(q6core_legacy_topology);

static int q6core_ensure_legacy_topology_locked(struct q6core *core)
{
	unsigned int attempt;
	int ret;

	lockdep_assert_held(&q6core_lock);
	if (core->topology_registered || !core->topology_buffer ||
	    !core->topology_payload_size)
		return 0;
	if (READ_ONCE(core->offline))
		return -ENETRESET;

	ret = q6core_ensure_topology_mapped(core);
	if (ret)
		return ret;

	for (attempt = 0; attempt < 25; attempt++) {
		ret = q6core_register_legacy_topology(core,
						      core->topology_payload_size);
		if (ret != -EAGAIN || READ_ONCE(core->offline))
			break;
		msleep(20);
	}
	if (!ret)
		core->topology_registered = true;
	return ret;
}

/**
 * q6core_ensure_legacy_topology() - Re-register AVCS custom topologies if needed
 *
 * Return: zero when topologies are active (or none were loaded), or a negative errno.
 */
int q6core_ensure_legacy_topology(void)
{
	guard(mutex)(&q6core_lock);
	if (!g_core)
		return -ENODEV;
	return q6core_ensure_legacy_topology_locked(g_core);
}
EXPORT_SYMBOL_GPL(q6core_ensure_legacy_topology);

/**
 * q6core_load_topology_modules() - Preload AVCS modules for one topology
 * @topology: DSP topology identifier
 *
 * Return: zero after DSP acknowledgment, or a negative errno.
 */
int q6core_load_topology_modules(u32 topology)
{
	struct avcs_topology_load load = {
		.topology = cpu_to_le32(topology),
	};
	int ret;

	if (!topology)
		return -EINVAL;
	guard(mutex)(&q6core_lock);
	if (!g_core)
		return -ENODEV;
	if (READ_ONCE(g_core->offline))
		return -ENETRESET;
	ret = q6core_ensure_legacy_topology_locked(g_core);
	if (ret)
		return ret;
	return q6core_send_topology(g_core, NULL, &load.hdr, sizeof(load),
				    AVCS_CMD_LOAD_TOPOLOGY_MODULES, NULL, NULL);
}
EXPORT_SYMBOL_GPL(q6core_load_topology_modules);

static int q6core_get_fwk_versions(struct q6core *core)
{
	struct apr_device *adev = core->adev;
	struct apr_pkt pkt = {};
	int rc;

	pkt.hdr.hdr_field = APR_HDR_FIELD(APR_MSG_TYPE_SEQ_CMD,
				      APR_HDR_LEN(APR_HDR_SIZE), APR_PKT_VER);
	pkt.hdr.pkt_size = APR_HDR_SIZE;
	pkt.hdr.opcode = AVCS_CMD_GET_FWK_VERSION;

	rc = apr_send_pkt(adev, &pkt);
	if (rc < 0)
		return rc;

	rc = wait_event_timeout(core->wait,
				core->resp_received || READ_ONCE(core->offline),
				msecs_to_jiffies(Q6_READY_TIMEOUT_MS));
	if (READ_ONCE(core->offline))
		return -ENETRESET;
	if (rc > 0 && core->resp_received) {
		core->resp_received = false;

		if (!core->fwk_version_supported)
			return -ENOTSUPP;
		else
			return 0;
	}


	return rc;
}

static int q6core_get_svc_versions(struct q6core *core)
{
	struct apr_device *adev = core->adev;
	struct apr_pkt pkt = {};
	int rc;

	pkt.hdr.hdr_field = APR_HDR_FIELD(APR_MSG_TYPE_SEQ_CMD,
				      APR_HDR_LEN(APR_HDR_SIZE), APR_PKT_VER);
	pkt.hdr.pkt_size = APR_HDR_SIZE;
	pkt.hdr.opcode = AVCS_GET_VERSIONS;

	rc = apr_send_pkt(adev, &pkt);
	if (rc < 0)
		return rc;

	rc = wait_event_timeout(core->wait,
				core->resp_received || READ_ONCE(core->offline),
				msecs_to_jiffies(Q6_READY_TIMEOUT_MS));
	if (READ_ONCE(core->offline))
		return -ENETRESET;
	if (rc > 0 && core->resp_received) {
		core->resp_received = false;
		return 0;
	}

	return rc;
}

static bool __q6core_is_adsp_ready(struct q6core *core)
{
	struct apr_device *adev = core->adev;
	struct apr_pkt pkt = {};
	int rc;

	if (READ_ONCE(core->offline))
		return false;

	core->get_state_supported = false;
	core->resp_received = false;

	pkt.hdr.hdr_field = APR_HDR_FIELD(APR_MSG_TYPE_SEQ_CMD,
				      APR_HDR_LEN(APR_HDR_SIZE), APR_PKT_VER);
	pkt.hdr.pkt_size = APR_HDR_SIZE;
	pkt.hdr.opcode = AVCS_CMD_ADSP_EVENT_GET_STATE;

	rc = apr_send_pkt(adev, &pkt);
	if (rc < 0)
		return false;

	rc = wait_event_timeout(core->wait,
				core->resp_received || READ_ONCE(core->offline),
				msecs_to_jiffies(Q6_READY_TIMEOUT_MS));
	if (READ_ONCE(core->offline))
		return false;
	if (rc > 0 && core->resp_received) {
		core->resp_received = false;

		if (core->avcs_state || !core->get_state_supported)
			return true;
	}

	return false;
}

/**
 * q6core_get_svc_api_info() - Get version number of a service.
 *
 * @svc_id: service id of the service.
 * @ainfo: Valid struct pointer to fill svc api information.
 *
 * Return: zero on success and error code on failure or unsupported
 */
int q6core_get_svc_api_info(int svc_id, struct q6core_svc_api_info *ainfo)
{
	int i;
	int ret = -ENOTSUPP;

	guard(mutex)(&q6core_lock);
	if (!g_core || !ainfo)
		return 0;

	if (!g_core->is_version_requested) {
		if (q6core_get_fwk_versions(g_core) == -ENOTSUPP)
			q6core_get_svc_versions(g_core);
		g_core->is_version_requested = true;
	}

	if (g_core->fwk_version_supported) {
		for (i = 0; i < g_core->fwk_version->num_services; i++) {
			struct avcs_svc_api_info *info;

			info = &g_core->fwk_version->svc_api_info[i];
			if (svc_id != info->service_id)
				continue;

			ainfo->api_version = info->api_version;
			ainfo->api_branch_version = info->api_branch_version;
			ret = 0;
			break;
		}
	} else if (g_core->get_version_supported) {
		for (i = 0; i < g_core->svc_version->num_services; i++) {
			struct avcs_svc_info *info;

			info = &g_core->svc_version->svc_api_info[i];
			if (svc_id != info->service_id)
				continue;

			ainfo->api_version = info->version;
			ainfo->api_branch_version = 0;
			ret = 0;
			break;
		}
	}

	return ret;
}
EXPORT_SYMBOL_GPL(q6core_get_svc_api_info);

/**
 * q6core_is_adsp_ready() - Get status of adsp
 *
 * Return: Will be an true if adsp is ready and false if not.
 */
bool q6core_is_adsp_ready(void)
{
	unsigned long  timeout;
	bool ret = false;

	guard(mutex)(&q6core_lock);
	if (!g_core)
		return false;

	timeout = jiffies + msecs_to_jiffies(ADSP_STATE_READY_TIMEOUT_MS);
	for (;;) {
		if (__q6core_is_adsp_ready(g_core)) {
			ret = true;
			break;
		}

		if (!time_after(timeout, jiffies)) {
			ret = false;
			break;
		}
	}

	return ret;
}
EXPORT_SYMBOL_GPL(q6core_is_adsp_ready);

static int q6core_probe(struct apr_device *adev)
{
	struct device *dev = &adev->dev;
	struct q6core *core;

	core = devm_kzalloc(dev, sizeof(*core), GFP_KERNEL);
	if (!core)
		return -ENOMEM;
	if (of_property_present(dev->of_node, "qcom,dma-device")) {
		core->dma_dev = q6dsp_dma_get_device(dev);
		if (IS_ERR(core->dma_dev))
			return dev_err_probe(dev, PTR_ERR(core->dma_dev),
					     "failed to get audio DMA device\n");
	}
	core->adev = adev;
	init_waitqueue_head(&core->wait);
	init_completion(&core->topology_reply.done);
	spin_lock_init(&core->topology_lock);

	guard(mutex)(&q6core_lock);
	if (g_core)
		return -EBUSY;
	dev_set_drvdata(dev, core);
	g_core = core;
	return 0;
}

static void q6core_ssr_down(struct apr_device *adev)
{
	struct q6core *core = dev_get_drvdata(&adev->dev);

	WRITE_ONCE(core->offline, true);
	wake_up_all(&core->wait);
	scoped_guard(spinlock_irqsave, &core->topology_lock) {
		if (core->topology_reply.token) {
			core->topology_reply.status = -ENETRESET;
			complete_all(&core->topology_reply.done);
		}
	}

	guard(mutex)(&q6core_lock);
	q6core_release_topology(core, true, false);
	core->avcs_state = 0;
	core->resp_received = false;
	kfree(core->fwk_version);
	core->fwk_version = NULL;
	kfree(core->svc_version);
	core->svc_version = NULL;
	core->fwk_version_supported = false;
	core->get_version_supported = false;
	core->is_version_requested = false;
}

static void q6core_ssr_up(struct apr_device *adev)
{
	struct q6core *core = dev_get_drvdata(&adev->dev);

	guard(mutex)(&q6core_lock);
	core->resp_received = false;
	WRITE_ONCE(core->offline, false);
}

static void q6core_exit(struct apr_device *adev)
{
	struct q6core *core = dev_get_drvdata(&adev->dev);

	q6core_ssr_down(adev);
	guard(mutex)(&q6core_lock);
	g_core = NULL;
	q6core_release_topology(core, false, true);
}

#ifdef CONFIG_OF
static const struct of_device_id q6core_device_id[2] = {
	{ .compatible = "qcom,q6core" },
};
MODULE_DEVICE_TABLE(of, q6core_device_id);
#endif

static struct apr_driver qcom_q6core_driver = {
	.probe = q6core_probe,
	.remove = q6core_exit,
	.ssr_down = q6core_ssr_down,
	.ssr_up = q6core_ssr_up,
	.callback = q6core_callback,
	.driver = {
		.name = "qcom-q6core",
		.of_match_table = of_match_ptr(q6core_device_id),
	},
};

module_apr_driver(qcom_q6core_driver);
MODULE_IMPORT_NS("DMA_BUF");
MODULE_DESCRIPTION("q6 core");
MODULE_LICENSE("GPL v2");
