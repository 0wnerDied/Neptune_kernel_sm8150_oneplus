// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2011-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2018, Linaro Limited

#include <linux/completion.h>
#include <linux/device.h>
#include <linux/dma-buf.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/kref.h>
#include <linux/module.h>
#include <linux/msm_audio_calibration.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/sched.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/soc/qcom/apr.h>
#include <linux/unaligned.h>
#include <linux/wait.h>
#include <sound/asound.h>
#include "q6adm.h"
#include "q6afe.h"
#include "q6asm.h"
#include "q6core.h"
#include "q6dsp-common.h"
#include "q6dsp-dma.h"
#include "q6dsp-errno.h"

#define ADM_CMD_DEVICE_OPEN_V5		0x00010326
#define ADM_CMDRSP_DEVICE_OPEN_V5	0x00010329
#define ADM_CMD_DEVICE_CLOSE_V5		0x00010327
#define ADM_CMD_MATRIX_MAP_ROUTINGS_V5	0x00010325
#define ADM_CMD_STREAM_DEVICE_MAP_ROUTINGS_V5	0x0001033d
#define ADM_CMD_SHARED_MEM_MAP_REGIONS	0x00010322
#define ADM_CMDRSP_SHARED_MEM_MAP_REGIONS	0x00010323
#define ADM_CMD_SHARED_MEM_UNMAP_REGIONS	0x00010324
#define ADM_CMD_SET_PP_PARAMS_V5	0x00010328
#define ADM_CMD_ADD_TOPOLOGIES		0x00010335
#define ADM_CMD_SET_PP_PARAMS_V6	0x0001035d
#define ADM_CMD_SET_PSPD_MTMX_STRTR_PARAMS_V5	0x00010344
#define MTMX_MODULE_ID_DEFAULT_CHMIXER	0x00010341
#define DEFAULT_CHMIXER_PARAM_ID_COEFF	0x00010342
#define ADM_CAL_TOKEN			BIT(31)
#define ADM_MEMORY_MAP_SHMEM8_4K_POOL	3

#define TIMEOUT_MS 1000
#define RESET_COPP_ID 99
#define INVALID_COPP_ID 0xFF
#define ADM_IGNORE_ENDPOINT_ID 0xFFFF
#define VPM_TX_SM_ECNS_V2_COPP_TOPOLOGY		0x00010f89
#define VPM_TX_VOICE_SMECNS_V2_COPP_TOPOLOGY	0x10000003
#define VPM_TX_DM_FLUENCE_COPP_TOPOLOGY		0x00010f72
#define VPM_TX_DM_RFECNS_COPP_TOPOLOGY		0x00010f86
#define VPM_TX_DM_FLUENCE_EF_COPP_TOPOLOGY	0x10000005
/* Definition for a legacy device session. */
#define ADM_LEGACY_DEVICE_SESSION	0
#define ADM_LOW_LATENCY_DEVICE_SESSION	0x2000
#define ADM_ULTRA_LOW_LATENCY_DEVICE_SESSION	0x4000
#define ADM_MATRIX_ID_AUDIO_RX		0
#define ADM_MATRIX_ID_AUDIO_TX		1
#define ADM_MATRIX_ID_LISTEN_TX		4

struct q6copp {
	int afe_port;
	int copp_idx;
	int id;
	int path;
	int topology;
	int mode;
	int rate;
	int bit_width;
	int channels;
	int ec_ref_port;
	u8 channel_map[PCM_MAX_NUM_CHANNEL];
	struct q6adm_audproc_key cal_key;
	u64 audproc_generation;
	u64 persistent_generation;

	struct aprv2_ibasic_rsp_result_t result;
	struct kref refcount;
	wait_queue_head_t wait;
	struct list_head node;
	struct q6adm *adm;
	bool offline;
};

struct q6adm_calibration_reply {
	struct completion done;
	u32 token;
	u32 opcode;
	u32 handle;
	u32 dsp_status;
	int status;
};

struct q6adm_mapped_buffer {
	struct dma_buf *dmabuf;
	struct q6dsp_dma_lease *lease;
	phys_addr_t addr;
	u32 handle;
	u32 size;
};

struct q6adm_calibration_slot {
	struct list_head node;
	struct q6adm_mapped_buffer buffer;
	struct q6adm_audproc_key key;
	enum q6adm_cal_param_format format;
	enum q6adm_calibration_type type;
	u32 slot;
	u32 size;
	u64 generation;
};

struct q6adm_legacy_topology {
	__le32 size;
	__le32 version;
	__le32 type;
	__le32 type_size;
	__le32 buffer_version;
	__le32 slot;
	__le32 payload_size;
	__le32 fd;
	__le32 topology;
	__le32 acdb_id;
	__le32 path;
	__le32 app_type;
	__le32 sample_rate;
};

struct q6adm_device_topology {
	struct list_head node;
	u32 topology;
	u32 slot;
	u32 acdb_id;
	enum q6adm_cal_path path;
	u32 app_type;
	u64 loaded_gen;
};

struct q6adm {
	struct apr_device *apr;
	struct device *dev;
	struct q6core_svc_api_info ainfo;
	unsigned long copp_bitmap[AFE_MAX_PORTS];
	struct list_head copps_list;
	spinlock_t copps_list_lock;
	struct aprv2_ibasic_rsp_result_t result;
	struct mutex lock;
	wait_queue_head_t matrix_map_wait;
	struct device *dma_dev;
	struct q6adm_mapped_buffer topology;
	u32 topology_size;
	u32 pending_topology_size;
	struct list_head device_topologies;
	struct list_head cal_slots;
	bool instance_id_supported;
	bool offline;
	u64 topology_gen;
	u64 audproc_generation;
	struct q6adm_calibration_reply cal_reply;
	spinlock_t cal_lock; /* Protects only the APR calibration reply. */
};

static struct apr_driver qcom_q6adm_driver;
static atomic_t q6adm_cal_sequence = ATOMIC_INIT(0);

struct q6adm_calibration_map_packet {
	struct apr_hdr hdr;
	__le16 pool;
	__le16 num_regions;
	__le32 property;
	__le32 address_lo;
	__le32 address_hi;
	__le32 size;
} __packed;

struct q6adm_calibration_unmap_packet {
	struct apr_hdr hdr;
	__le32 handle;
} __packed;

struct q6adm_calibration_params_packet {
	struct apr_hdr hdr;
	__le32 address_lo;
	__le32 address_hi;
	__le32 handle;
	__le32 size;
} __packed;

struct q6adm_cmd_device_open_v5 {
	u16 flags;
	u16 mode_of_operation;
	u16 endpoint_id_1;
	u16 endpoint_id_2;
	u32 topology_id;
	u16 dev_num_channel;
	u16 bit_width;
	u32 sample_rate;
	u8 dev_channel_mapping[8];
} __packed;

struct q6adm_cmd_matrix_map_routings_v5 {
	u32 matrix_id;
	u32 num_sessions;
} __packed;

struct q6adm_session_map_node_v5 {
	u16 session_id;
	u16 num_copps;
} __packed;

static struct q6copp *q6adm_find_copp(struct q6adm *adm, int port_idx,
				  int copp_idx)
{
	struct q6copp *c;
	struct q6copp *ret = NULL;
	unsigned long flags;

	spin_lock_irqsave(&adm->copps_list_lock, flags);
	list_for_each_entry(c, &adm->copps_list, node) {
		if (port_idx == c->afe_port && copp_idx == c->copp_idx &&
		    kref_get_unless_zero(&c->refcount)) {
			ret = c;
			break;
		}
	}

	spin_unlock_irqrestore(&adm->copps_list_lock, flags);

	return ret;

}

static int q6adm_apr_send_copp_pkt(struct q6adm *adm, struct q6copp *copp,
				   struct apr_pkt *pkt, uint32_t rsp_opcode)
{
	struct device *dev = adm->dev;
	uint32_t opcode = pkt->hdr.opcode;
	int ret;

	mutex_lock(&adm->lock);
	if (READ_ONCE(adm->offline) || READ_ONCE(copp->offline)) {
		ret = -ENETRESET;
		goto err;
	}
	copp->result.opcode = 0;
	copp->result.status = 0;
	ret = apr_send_pkt(adm->apr, pkt);
	if (ret < 0) {
		dev_err(dev, "Failed to send APR packet\n");
		ret = -EINVAL;
		goto err;
	}

	/* Wait for the callback with copp id */
	if (rsp_opcode)
		ret = wait_event_timeout(copp->wait,
					 (copp->result.opcode == opcode) ||
					 (copp->result.opcode == rsp_opcode) ||
					 READ_ONCE(adm->offline) ||
					 READ_ONCE(copp->offline),
					 msecs_to_jiffies(TIMEOUT_MS));
	else
		ret = wait_event_timeout(copp->wait,
					 (copp->result.opcode == opcode) ||
					 READ_ONCE(adm->offline) ||
					 READ_ONCE(copp->offline),
					 msecs_to_jiffies(TIMEOUT_MS));

	if (READ_ONCE(adm->offline) || READ_ONCE(copp->offline)) {
		ret = -ENETRESET;
	} else if (!ret) {
		dev_err(dev, "ADM copp cmd timedout\n");
		ret = -ETIMEDOUT;
	} else if (copp->result.status > 0) {
		dev_err(dev, "DSP returned error[%d]\n",
			copp->result.status);
		ret = -EINVAL;
	}

err:
	mutex_unlock(&adm->lock);
	return ret;
}

static int q6adm_device_close(struct q6adm *adm, struct q6copp *copp,
			      int port_id, int copp_idx)
{
	struct apr_pkt close;

	close.hdr.hdr_field = APR_HDR_FIELD(APR_MSG_TYPE_SEQ_CMD,
					APR_HDR_LEN(APR_HDR_SIZE),
					APR_PKT_VER);
	close.hdr.pkt_size = sizeof(close);
	close.hdr.src_port = port_id;
	close.hdr.dest_port = copp->id;
	close.hdr.token = port_id << 16 | copp_idx;
	close.hdr.opcode = ADM_CMD_DEVICE_CLOSE_V5;

	return q6adm_apr_send_copp_pkt(adm, copp, &close, 0);
}

static void q6adm_free_copp(struct kref *ref)
{
	struct q6copp *c = container_of(ref, struct q6copp, refcount);
	struct q6adm *adm = c->adm;
	unsigned long flags;
	int ret;

	if (!READ_ONCE(c->offline) && !READ_ONCE(adm->offline)) {
		ret = q6adm_device_close(adm, c, c->afe_port, c->copp_idx);
		if (ret < 0 && ret != -ENETRESET)
			dev_err(adm->dev, "Failed to close copp %d\n", ret);
	}

	spin_lock_irqsave(&adm->copps_list_lock, flags);
	clear_bit(c->copp_idx, &adm->copp_bitmap[c->afe_port]);
	list_del(&c->node);
	spin_unlock_irqrestore(&adm->copps_list_lock, flags);
	kfree(c);
}

static void q6adm_calibration_response(struct q6adm *adm,
				      const struct apr_resp_pkt *data)
{
	struct q6adm_calibration_reply *reply = &adm->cal_reply;
	const u8 *payload = data->payload;
	u32 status;

	guard(spinlock_irqsave)(&adm->cal_lock);
	if (reply->token != data->hdr.token || completion_done(&reply->done))
		return;

	switch (data->hdr.opcode) {
	case ADM_CMDRSP_SHARED_MEM_MAP_REGIONS:
		if (reply->opcode != ADM_CMD_SHARED_MEM_MAP_REGIONS)
			return;
		if (data->payload_size >= (int)sizeof(u32))
			reply->handle = get_unaligned_le32(payload);
		if (reply->handle)
			reply->status = 0;
		break;
	case APR_BASIC_RSP_RESULT:
		if (data->payload_size < 2 * (int)sizeof(u32))
			break;
		if (get_unaligned_le32(payload) != reply->opcode)
			return;
		status = get_unaligned_le32(payload + sizeof(u32));
		if (status == ADSP_EPENDING ||
		    (!status && reply->opcode == ADM_CMD_SHARED_MEM_MAP_REGIONS))
			return;
		reply->dsp_status = status;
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

static int q6adm_send_calibration(struct q6adm *adm, struct q6dsp_dma_lease *lease,
				 struct apr_pkt *pkt, u32 *handle, bool *uncertain)
{
	struct q6adm_calibration_reply *reply = &adm->cal_reply;
	int ret;

	lockdep_assert_held(&adm->lock);
	if (READ_ONCE(adm->offline))
		return -ENETRESET;
	pkt->hdr.token = ADM_CAL_TOKEN | atomic_inc_return(&q6adm_cal_sequence);
	u32 dsp_status = 0;

	scoped_guard(spinlock_irqsave, &adm->cal_lock) {
		reinit_completion(&reply->done);
		reply->token = pkt->hdr.token;
		reply->opcode = pkt->hdr.opcode;
		reply->handle = 0;
		reply->dsp_status = 0;
		reply->status = -EPROTO;
	}

	ret = q6dsp_dma_send_packet(lease, adm->apr, pkt);
	if (ret >= 0)
		wait_for_completion_timeout(&reply->done, msecs_to_jiffies(TIMEOUT_MS));

	scoped_guard(spinlock_irqsave, &adm->cal_lock) {
		if (ret >= 0) {
			ret = completion_done(&reply->done) ? reply->status : -ETIMEDOUT;
			dsp_status = reply->dsp_status;
			if (handle) {
				*handle = reply->handle;
				*uncertain = ret && ret != -EINVAL;
			}
		}
		reply->token = 0;
	}
	if (dsp_status)
		dev_warn_ratelimited(adm->dev,
				     "ADM cal cmd %#x returned DSP error %#x\n",
				     pkt->hdr.opcode, dsp_status);
	return ret;
}

static int q6adm_map_buffer_locked(struct q6adm *adm, struct dma_buf *dmabuf,
				   struct q6adm_mapped_buffer *buffer)
{
	struct q6adm_calibration_map_packet pkt = {
		.hdr = {
			.hdr_field = APR_SEQ_CMD_HDR_FIELD,
			.pkt_size = sizeof(pkt),
			.opcode = ADM_CMD_SHARED_MEM_MAP_REGIONS,
		},
		.pool = cpu_to_le16(ADM_MEMORY_MAP_SHMEM8_4K_POOL),
		.num_regions = cpu_to_le16(1),
	};
	struct q6dsp_dma_lease *lease;
	bool uncertain = false;
	phys_addr_t addr;
	u32 handle;
	int ret;

	lockdep_assert_held(&adm->lock);
	if (buffer->lease)
		return 0;
	if (!dmabuf || !dmabuf->size || dmabuf->size > U32_MAX ||
	    !IS_ALIGNED(dmabuf->size, SZ_4K))
		return -EINVAL;
	if (!adm->dma_dev)
		return -EOPNOTSUPP;

	ret = dma_buf_begin_cpu_access(dmabuf, DMA_TO_DEVICE);
	if (ret)
		return ret;
	ret = dma_buf_end_cpu_access(dmabuf, DMA_TO_DEVICE);
	if (ret)
		return ret;

	lease = q6dsp_dma_import_buffer(adm->dma_dev, dmabuf, &addr);
	if (IS_ERR(lease))
		return PTR_ERR(lease);

	if (!IS_ALIGNED(addr, SZ_4K)) {
		ret = -ERANGE;
		goto release_buffer;
	}
	pkt.address_lo = cpu_to_le32(lower_32_bits(addr));
	pkt.address_hi = cpu_to_le32(upper_32_bits(addr));
	pkt.size = cpu_to_le32(dmabuf->size);
	ret = q6adm_send_calibration(adm, lease, (struct apr_pkt *)&pkt, &handle, &uncertain);
	if (ret)
		goto release_buffer;

	buffer->lease = lease;
	buffer->addr = addr;
	buffer->handle = handle;
	buffer->size = dmabuf->size;
	return 0;

release_buffer:
	q6dsp_dma_release_buffer(lease, uncertain);
	return ret;
}

static int q6adm_map_calibration_buffer(struct q6adm *adm, struct dma_buf *dmabuf,
				       struct q6adm_mapped_buffer *buffer)
{
	int ret;

	if (buffer->dmabuf || buffer->lease)
		return -EBUSY;

	ret = q6adm_map_buffer_locked(adm, dmabuf, buffer);
	if (ret)
		return ret;

	get_dma_buf(dmabuf);
	buffer->dmabuf = dmabuf;
	return 0;
}

static int q6adm_unmap_calibration_buffer(struct q6adm *adm, struct q6adm_mapped_buffer *buffer)
{
	struct q6adm_calibration_unmap_packet pkt = {
		.hdr = {
			.hdr_field = APR_SEQ_CMD_HDR_FIELD,
			.pkt_size = sizeof(pkt),
			.opcode = ADM_CMD_SHARED_MEM_UNMAP_REGIONS,
		},
	};
	int ret = 0;

	if (!buffer->lease && !buffer->dmabuf)
		return -ENOENT;
	if (buffer->lease) {
		pkt.handle = cpu_to_le32(buffer->handle);
		ret = q6adm_send_calibration(adm, buffer->lease, (struct apr_pkt *)&pkt,
					     NULL, NULL);
		q6dsp_dma_release_buffer(buffer->lease, ret != 0);
		buffer->lease = NULL;
		buffer->handle = 0;
	}
	if (buffer->dmabuf) {
		dma_buf_put(buffer->dmabuf);
		buffer->dmabuf = NULL;
	}
	buffer->size = 0;
	return ret;
}

/**
 * q6adm_map_custom_topology() - Map the startup audio COPP topology buffer
 * @dev: native Q6ADM APR service device, held by the caller
 * @dmabuf: borrowed 4 KiB calibration allocation
 *
 * Map the original allocation before the loader fills it. The mapping and
 * buffer reference belong to Q6ADM until calibration free or service removal.
 * Return: zero on success or a negative errno.
 */
int q6adm_map_custom_topology(struct device *dev, struct dma_buf *dmabuf)
{
	struct q6adm *adm;

	guard(device)(dev);
	if (dev->driver != &qcom_q6adm_driver.driver || !device_is_bound(dev))
		return -ENODEV;
	adm = dev_get_drvdata(dev);
	guard(mutex)(&adm->lock);
	return q6adm_map_calibration_buffer(adm, dmabuf, &adm->topology);
}
EXPORT_SYMBOL_GPL(q6adm_map_custom_topology);

/**
 * q6adm_set_custom_topology() - Publish a populated legacy topology buffer
 * @dev: native Q6ADM APR service device held by the caller
 * @size: number of synchronized bytes available in the mapped buffer
 *
 * The next COPP open submits the topology before creating the device path.
 * Return: zero on success or a negative errno.
 */
int q6adm_set_custom_topology(struct device *dev, u32 size)
{
	struct q6adm *adm;

	if (!IS_ALIGNED(size, sizeof(u32)))
		return -EINVAL;
	guard(device)(dev);
	if (dev->driver != &qcom_q6adm_driver.driver || !device_is_bound(dev))
		return -ENODEV;
	adm = dev_get_drvdata(dev);
	guard(mutex)(&adm->lock);
	if (!adm->topology.dmabuf)
		return -ENOENT;
	if (size > adm->topology.size)
		return -EMSGSIZE;
	adm->topology_size = size;
	adm->pending_topology_size = size;
	return 0;
}
EXPORT_SYMBOL_GPL(q6adm_set_custom_topology);

/**
 * q6adm_unmap_custom_topology() - Release the startup topology mapping
 * @dev: native Q6ADM APR service device, held by the caller
 *
 * An unconfirmed DSP unmap transfers the buffer to the LPASS shutdown lease.
 * Return: zero on confirmed release or a negative errno.
 */
int q6adm_unmap_custom_topology(struct device *dev)
{
	struct q6adm *adm;

	guard(device)(dev);
	if (dev->driver != &qcom_q6adm_driver.driver || !device_is_bound(dev))
		return -ENODEV;
	adm = dev_get_drvdata(dev);
	guard(mutex)(&adm->lock);
	adm->topology_size = 0;
	adm->pending_topology_size = 0;
	return q6adm_unmap_calibration_buffer(adm, &adm->topology);
}
EXPORT_SYMBOL_GPL(q6adm_unmap_custom_topology);

static struct q6adm_calibration_slot *q6adm_cal_slot(struct q6adm *adm,
					      enum q6adm_calibration_type type, u32 slot)
{
	struct q6adm_calibration_slot *cal;

	lockdep_assert_held(&adm->lock);
	list_for_each_entry(cal, &adm->cal_slots, node)
		if (cal->type == type && cal->slot == slot)
			return cal;
	return NULL;
}

/**
 * q6adm_map_cal_slot() - Map an ADM calibration allocation
 * @dev: native Q6ADM APR service device, held by the caller
 * @type: ADM calibration type
 * @slot: calibration buffer number from the loader
 * @dmabuf: borrowed calibration buffer, before it is populated
 *
 * Return: zero on success or a negative errno.
 */
int q6adm_map_cal_slot(struct device *dev, enum q6adm_calibration_type type, u32 slot,
		     struct dma_buf *dmabuf)
{
	struct q6adm_calibration_slot *cal __free(kfree) = NULL;
	struct q6adm *adm;
	int ret;

	if (type > Q6ADM_CAL_LSM_PERSISTENT)
		return -EINVAL;
	guard(device)(dev);
	if (dev->driver != &qcom_q6adm_driver.driver || !device_is_bound(dev))
		return -ENODEV;
	adm = dev_get_drvdata(dev);
	guard(mutex)(&adm->lock);
	if (q6adm_cal_slot(adm, type, slot))
		return -EBUSY;
	cal = kzalloc_obj(*cal);
	if (!cal)
		return -ENOMEM;
	ret = q6adm_map_calibration_buffer(adm, dmabuf, &cal->buffer);
	if (ret)
		return ret;
	cal->type = type;
	cal->slot = slot;
	list_add_tail(&cal->node, &adm->cal_slots);
	retain_and_null_ptr(cal);
	return 0;
}
EXPORT_SYMBOL_GPL(q6adm_map_cal_slot);

/**
 * q6adm_set_audproc() - Associate payload metadata with a mapped slot
 * @dev: native Q6ADM APR service device, held by the caller
 * @type: ADM calibration type
 * @slot: calibration buffer number from the loader
 * @key: borrowed routing metadata for a nonempty payload
 * @format: parameter header format negotiated by the loader
 * @size: populated bytes, or zero to clear the record
 *
 * The caller synchronizes writes to the DMA-BUF before publishing metadata.
 * Return: zero on success or a negative errno.
 */
int q6adm_set_audproc(struct device *dev, enum q6adm_calibration_type type, u32 slot,
		    const struct q6adm_audproc_key *key,
		    enum q6adm_cal_param_format format, u32 size)
{
	struct q6adm_calibration_slot *cal;
	struct q6adm *adm;

	if (size && (!key || !key->acdb_id || !key->app_type || !key->sample_rate ||
	    (key->path != Q6ADM_CAL_RX && key->path != Q6ADM_CAL_TX &&
	     key->path != Q6ADM_CAL_LSM_TX) ||
	    (format != Q6ADM_CAL_PARAM_V2 && format != Q6ADM_CAL_PARAM_V3) ||
	    !IS_ALIGNED(size, sizeof(u32))))
		return -EINVAL;

	guard(device)(dev);
	if (dev->driver != &qcom_q6adm_driver.driver || !device_is_bound(dev))
		return -ENODEV;
	adm = dev_get_drvdata(dev);
	guard(mutex)(&adm->lock);
	cal = q6adm_cal_slot(adm, type, slot);
	if (!cal)
		return -ENOENT;
	if (size > cal->buffer.size)
		return -EMSGSIZE;
	cal->size = size;
	if (size) {
		cal->key = *key;
		cal->format = format;
		cal->generation = ++adm->audproc_generation;
	}
	return 0;
}
EXPORT_SYMBOL_GPL(q6adm_set_audproc);

/**
 * q6adm_unmap_cal_slot() - Release an ADM calibration allocation
 * @dev: native Q6ADM APR service device, held by the caller
 * @type: ADM calibration type
 * @slot: calibration buffer number from the loader
 *
 * Return: zero on confirmed release or a negative errno. An unconfirmed
 * unmap leaves the buffer with the LPASS shutdown lease.
 */
int q6adm_unmap_cal_slot(struct device *dev, enum q6adm_calibration_type type, u32 slot)
{
	struct q6adm_calibration_slot *cal;
	struct q6adm *adm;
	int ret;

	guard(device)(dev);
	if (dev->driver != &qcom_q6adm_driver.driver || !device_is_bound(dev))
		return -ENODEV;
	adm = dev_get_drvdata(dev);
	guard(mutex)(&adm->lock);
	cal = q6adm_cal_slot(adm, type, slot);
	if (!cal)
		return -ENOENT;
	ret = q6adm_unmap_calibration_buffer(adm, &cal->buffer);
	list_del(&cal->node);
	kfree(cal);
	return ret;
}
EXPORT_SYMBOL_GPL(q6adm_unmap_cal_slot);

/**
 * q6adm_set_legacy_topology() - Set one Android ADM topology record
 * @dev: native Q6ADM APR service device, held by the caller
 * @record: borrowed ADM or Listen status-free topology SET record
 * @size: length of the copied record
 *
 * The record has no shared-memory payload. The topology is selected by the
 * device, application and direction when a matching COPP is opened.
 * Return: zero on success or a negative errno.
 */
int q6adm_set_legacy_topology(struct device *dev, const void *record, size_t size)
{
	const struct q6adm_legacy_topology *wire = record;
	struct q6adm_device_topology *entry, *selected = NULL;
	enum q6adm_cal_path path;
	struct q6adm *adm;
	u32 type, slot, topology;
	s32 fd, acdb_id, app_type;
	u64 gen;

	if (!record || size != sizeof(*wire) || get_unaligned_le32(&wire->size) != size ||
	    get_unaligned_le32(&wire->version) || get_unaligned_le32(&wire->buffer_version) ||
	    get_unaligned_le32(&wire->type_size) !=
		size - offsetof(typeof(*wire), buffer_version) ||
	    get_unaligned_le32(&wire->payload_size))
		return -EINVAL;
	type = get_unaligned_le32(&wire->type);
	if (type != ADM_TOPOLOGY_CAL_TYPE && type != ADM_LSM_TOPOLOGY_CAL_TYPE)
		return -EINVAL;
	fd = get_unaligned_le32(&wire->fd);
	topology = get_unaligned_le32(&wire->topology);
	acdb_id = get_unaligned_le32(&wire->acdb_id);
	path = get_unaligned_le32(&wire->path);
	app_type = get_unaligned_le32(&wire->app_type);
	if ((fd != -1 && fd) || !topology || acdb_id <= 0 || app_type <= 0 ||
	    (path != Q6ADM_CAL_RX && path != Q6ADM_CAL_TX))
		return -EINVAL;
	if (type == ADM_LSM_TOPOLOGY_CAL_TYPE) {
		if (path != Q6ADM_CAL_TX)
			return -EINVAL;
		path = Q6ADM_CAL_LSM_TX;
	}

	slot = get_unaligned_le32(&wire->slot);
	guard(device)(dev);
	if (dev->driver != &qcom_q6adm_driver.driver || !device_is_bound(dev))
		return -ENODEV;
	adm = dev_get_drvdata(dev);
	scoped_guard(mutex, &adm->lock) {
		list_for_each_entry(entry, &adm->device_topologies, node) {
			if (entry->slot == slot &&
			    (entry->path == Q6ADM_CAL_LSM_TX) == (path == Q6ADM_CAL_LSM_TX)) {
				selected = entry;
				break;
			}
		}
		if (!selected) {
			selected = kzalloc_obj(*selected);
			if (!selected)
				return -ENOMEM;
			selected->slot = slot;
			list_add_tail(&selected->node, &adm->device_topologies);
		}
		selected->acdb_id = acdb_id;
		selected->path = path;
		selected->app_type = app_type;
		selected->topology = topology;
		selected->loaded_gen = 0;
		gen = adm->topology_gen;
	}
	if (topology != NULL_COPP_TOPOLOGY) {
		int ret = q6core_load_topology_modules(topology);

		if (ret < 0)
			dev_dbg(dev, "could not preload modules for topology %#x: %d\n",
				topology, ret);
		if (ret != -ENETRESET && ret != -ETIMEDOUT) {
			guard(mutex)(&adm->lock);
			if (adm->topology_gen == gen) {
				list_for_each_entry(entry, &adm->device_topologies, node) {
					if (entry->topology == topology)
						entry->loaded_gen = gen;
				}
			}
		}
	}
	return 0;
}
EXPORT_SYMBOL_GPL(q6adm_set_legacy_topology);

int q6adm_get_instance_id_support(struct device *dev)
{
	struct q6adm *adm;
	int ret = -ENODEV;

	/* An ALSA control can run while removal is disconnecting the card. */
	if (!device_trylock(dev))
		return -EBUSY;
	if (dev->driver == &qcom_q6adm_driver.driver && device_is_bound(dev)) {
		adm = dev_get_drvdata(dev);
		ret = READ_ONCE(adm->instance_id_supported);
	}
	device_unlock(dev);
	return ret;
}
EXPORT_SYMBOL_GPL(q6adm_get_instance_id_support);

int q6adm_set_instance_id_support(struct device *dev, bool supported)
{
	struct q6adm *adm;
	int ret = -ENODEV;

	if (!device_trylock(dev))
		return -EBUSY;
	if (dev->driver == &qcom_q6adm_driver.driver && device_is_bound(dev)) {
		adm = dev_get_drvdata(dev);
		ret = adm->instance_id_supported != supported;
		WRITE_ONCE(adm->instance_id_supported, supported);
	}
	device_unlock(dev);
	return ret;
}
EXPORT_SYMBOL_GPL(q6adm_set_instance_id_support);

static int q6adm_get_topology(struct q6adm *adm, const struct q6adm_audproc_key *key,
			     int *topology, bool *needs_preload)
{
	const struct q6adm_device_topology *entry;

	guard(mutex)(&adm->lock);
	list_for_each_entry(entry, &adm->device_topologies, node) {
		if (entry->path == key->path && entry->acdb_id == key->acdb_id &&
		    entry->app_type == key->app_type) {
			*topology = entry->topology;
			*needs_preload = entry->loaded_gen != adm->topology_gen;
			return 0;
		}
	}
	return -ENODATA;
}

static void q6adm_mark_topology_loaded(struct q6adm *adm, u32 topology, u64 gen)
{
	struct q6adm_device_topology *entry;

	guard(mutex)(&adm->lock);
	if (adm->topology_gen != gen)
		return;
	list_for_each_entry(entry, &adm->device_topologies, node) {
		if (entry->topology == topology)
			entry->loaded_gen = gen;
	}
}

static int q6adm_register_custom_topology(struct q6adm *adm)
{
	struct q6adm_calibration_params_packet pkt = {
		.hdr = {
			.hdr_field = APR_SEQ_CMD_HDR_FIELD,
			.pkt_size = sizeof(pkt),
			.opcode = ADM_CMD_ADD_TOPOLOGIES,
		},
	};
	int ret;

	guard(mutex)(&adm->lock);
	if (!adm->pending_topology_size)
		return 0;
	ret = q6adm_map_buffer_locked(adm, adm->topology.dmabuf, &adm->topology);
	if (ret)
		return ret;
	pkt.address_lo = cpu_to_le32(lower_32_bits(adm->topology.addr));
	pkt.address_hi = cpu_to_le32(upper_32_bits(adm->topology.addr));
	pkt.handle = cpu_to_le32(adm->topology.handle);
	pkt.size = cpu_to_le32(adm->pending_topology_size);
	ret = q6adm_send_calibration(adm, adm->topology.lease, (struct apr_pkt *)&pkt,
				    NULL, NULL);
	if (!ret)
		adm->pending_topology_size = 0;
	return ret;
}

static int q6adm_callback(struct apr_device *adev, const struct apr_resp_pkt *data)
{
	const struct aprv2_ibasic_rsp_result_t *result = data->payload;
	int port_idx, copp_idx;
	const struct apr_hdr *hdr = &data->hdr;
	struct q6copp *copp;
	struct q6adm *adm = dev_get_drvdata(&adev->dev);

	if (hdr->token & ADM_CAL_TOKEN) {
		q6adm_calibration_response(adm, data);
		return 0;
	}
	if (!data->payload_size)
		return 0;

	copp_idx = (hdr->token) & 0XFF;
	port_idx = ((hdr->token) >> 16) & 0xFF;
	if (port_idx < 0 || port_idx >= AFE_MAX_PORTS) {
		dev_err(&adev->dev, "Invalid port idx %d token %d\n",
		       port_idx, hdr->token);
		return 0;
	}
	if (copp_idx < 0 || copp_idx >= MAX_COPPS_PER_PORT) {
		dev_err(&adev->dev, "Invalid copp idx %d token %d\n",
			copp_idx, hdr->token);
		return 0;
	}

	switch (hdr->opcode) {
	case APR_BASIC_RSP_RESULT: {
		if (result->status != 0) {
			dev_err(&adev->dev, "cmd = 0x%x return error = 0x%x\n",
				result->opcode, result->status);
		}
		switch (result->opcode) {
		case ADM_CMD_DEVICE_OPEN_V5:
		case ADM_CMD_DEVICE_CLOSE_V5:
		case ADM_CMD_SET_PSPD_MTMX_STRTR_PARAMS_V5:
			list_for_each_entry(copp, &adm->copps_list, node) {
				if ((port_idx == copp->afe_port) && (copp_idx == copp->copp_idx)) {
					copp->result = *result;
					wake_up(&copp->wait);
					break;
				}
			}
			break;
		case ADM_CMD_MATRIX_MAP_ROUTINGS_V5:
		case ADM_CMD_STREAM_DEVICE_MAP_ROUTINGS_V5:
			adm->result = *result;
			wake_up(&adm->matrix_map_wait);
			break;

		default:
			dev_err(&adev->dev, "Unknown Cmd: 0x%x\n",
				result->opcode);
			break;
		}
		return 0;
	}
	case ADM_CMDRSP_DEVICE_OPEN_V5: {
		struct adm_cmd_rsp_device_open_v5 {
			u32 status;
			u16 copp_id;
			u16 reserved;
		} __packed *open = data->payload;

		copp = q6adm_find_copp(adm, port_idx, copp_idx);
		if (!copp)
			return 0;

		if (open->copp_id == INVALID_COPP_ID) {
			dev_err(&adev->dev, "Invalid coppid rxed %d\n",
				open->copp_id);
			copp->result.status = ADSP_EBADPARAM;
			wake_up(&copp->wait);
			kref_put(&copp->refcount, q6adm_free_copp);
			break;
		}
		copp->result.opcode = hdr->opcode;
		copp->id = open->copp_id;
		wake_up(&copp->wait);
		kref_put(&copp->refcount, q6adm_free_copp);
	}
	break;
	default:
		dev_err(&adev->dev, "Unknown cmd:0x%x\n",
		       hdr->opcode);
		break;
	}

	return 0;
}

static struct q6copp *q6adm_alloc_copp(struct q6adm *adm, int port_idx)
{
	struct q6copp *c;
	int idx;

	idx = find_first_zero_bit(&adm->copp_bitmap[port_idx],
				  MAX_COPPS_PER_PORT);

	if (idx >= MAX_COPPS_PER_PORT)
		return ERR_PTR(-EBUSY);

	c = kzalloc_obj(*c, GFP_ATOMIC);
	if (!c)
		return ERR_PTR(-ENOMEM);

	set_bit(idx, &adm->copp_bitmap[port_idx]);
	c->copp_idx = idx;
	c->afe_port = port_idx;
	c->adm = adm;

	init_waitqueue_head(&c->wait);

	return c;
}

static struct q6copp *q6adm_find_matching_copp(struct q6adm *adm,
					       int port_id, int path,
					       int topology, int mode, int rate,
					       int channel_mode, int bit_width,
					       const u8 *channel_map,
					       const struct q6adm_audproc_key *key,
					       int ec_ref_port)
{
	struct q6copp *c;
	struct q6copp *ret = NULL;
	unsigned long flags;

	spin_lock_irqsave(&adm->copps_list_lock, flags);

	list_for_each_entry(c, &adm->copps_list, node) {
		if (!READ_ONCE(c->offline) &&
		    (port_id == c->afe_port) && (path == c->path) &&
		    (topology == c->topology) &&
		    (mode == c->mode) && (rate == c->rate) &&
		    (bit_width == c->bit_width) && (channel_mode == c->channels) &&
		    (ec_ref_port == c->ec_ref_port) &&
		    !memcmp(channel_map, c->channel_map, sizeof(c->channel_map)) &&
		    (key->app_type == c->cal_key.app_type) &&
		    (key->acdb_id == c->cal_key.acdb_id) &&
		    (key->sample_rate == c->cal_key.sample_rate) &&
		    (key->path == c->cal_key.path) &&
		    kref_get_unless_zero(&c->refcount)) {
			ret = c;
			break;
		}
	}
	spin_unlock_irqrestore(&adm->copps_list_lock, flags);

	return ret;
}

static int q6adm_device_open(struct q6adm *adm, struct q6copp *copp,
			     int port_id, int path, int topology,
			     int channel_mode, int bit_width, int rate)
{
	struct q6adm_cmd_device_open_v5 *open;
	int afe_port = q6afe_get_port_id(port_id);
	struct apr_pkt *pkt;
	int pkt_size = APR_HDR_SIZE + sizeof(*open);

	void *p __free(kfree) = kzalloc(pkt_size, GFP_KERNEL);
	if (!p)
		return -ENOMEM;

	pkt = p;
	open = p + APR_HDR_SIZE;
	pkt->hdr.hdr_field = APR_HDR_FIELD(APR_MSG_TYPE_SEQ_CMD,
					   APR_HDR_LEN(APR_HDR_SIZE),
					   APR_PKT_VER);
	pkt->hdr.pkt_size = pkt_size;
	pkt->hdr.src_port = afe_port;
	pkt->hdr.dest_port = afe_port;
	pkt->hdr.token = port_id << 16 | copp->copp_idx;
	pkt->hdr.opcode = ADM_CMD_DEVICE_OPEN_V5;
	switch (copp->mode) {
	case ULTRA_LOW_LATENCY_PCM_MODE:
		open->flags = ADM_ULTRA_LOW_LATENCY_DEVICE_SESSION;
		break;
	case LOW_LATENCY_PCM_MODE:
		open->flags = ADM_LOW_LATENCY_DEVICE_SESSION;
		break;
	default:
		open->flags = ADM_LEGACY_DEVICE_SESSION;
		break;
	}
	open->mode_of_operation = path;
	open->endpoint_id_1 = afe_port;
	open->endpoint_id_2 = ADM_IGNORE_ENDPOINT_ID;
	if (path != ADM_PATH_PLAYBACK && copp->ec_ref_port >= 0) {
		int ec_port = q6afe_get_port_id(copp->ec_ref_port);

		if (ec_port < 0)
			return ec_port;
		open->endpoint_id_2 = ec_port;
	}
	open->topology_id = topology;
	open->dev_num_channel = channel_mode & 0x00FF;
	open->bit_width = bit_width;
	open->sample_rate = rate;

	memcpy(open->dev_channel_mapping, copp->channel_map, sizeof(copp->channel_map));

	return q6adm_apr_send_copp_pkt(adm, copp, pkt, ADM_CMDRSP_DEVICE_OPEN_V5);
}

/**
 * q6adm_open() - open adm and grab a free copp
 *
 * @dev: Pointer to adm child device.
 * @port_id: port id
 * @path: playback or capture path.
 * @rate: rate at which copp is required.
 * @channel_mode: channel mode
 * @topology: adm topology id
 * @perf_mode: performace mode.
 * @bit_width: audio sample bit width
 * @device_map: optional DSP channel mapping for the device
 * @key: exact Android calibration key or NULL for the caller's topology
 * @ec_ref_port: optional EC reference AFE port index or negative if unused
 *
 * Return: Will be an negative on error or a valid copp pointer on success.
 */
struct q6copp *q6adm_open(struct device *dev, int port_id, int path, int rate,
	       int channel_mode, int topology, int perf_mode,
	       uint16_t bit_width, const u8 *device_map,
	       const struct q6adm_audproc_key *key, int ec_ref_port)
{
	const struct q6adm_audproc_key default_key = {};
	struct q6adm *adm = dev_get_drvdata(dev->parent);
	u8 channel_map[PCM_MAX_NUM_CHANNEL] = {};
	bool needs_preload = false;
	struct q6copp *copp;
	unsigned long flags;
	int ret = 0;

	if (port_id < 0 || port_id >= AFE_MAX_PORTS) {
		dev_err(dev, "Invalid port_id %d\n", port_id);
		return ERR_PTR(-EINVAL);
	}
	if (path == ADM_PATH_PLAYBACK || ec_ref_port < 0 ||
	    ec_ref_port >= AFE_MAX_PORTS)
		ec_ref_port = -1;
	if (perf_mode == ULTRA_LOW_LATENCY_PCM_MODE) {
		rate = 48000;
		bit_width = 16;
		topology = NULL_COPP_TOPOLOGY;
		key = NULL;
	}
	if (key) {
		if (!key->sample_rate ||
		    (path == ADM_PATH_PLAYBACK ? key->path != Q6ADM_CAL_RX :
		     path != ADM_PATH_LIVE_REC ||
		     (key->path != Q6ADM_CAL_TX && key->path != Q6ADM_CAL_LSM_TX)))
			return ERR_PTR(-EINVAL);
		ret = q6adm_get_topology(adm, key, &topology, &needs_preload);
		if (ret)
			return ERR_PTR(ret);
	} else {
		key = &default_key;
	}
	if (perf_mode != ULTRA_LOW_LATENCY_PCM_MODE) {
		u64 gen = READ_ONCE(adm->topology_gen);

		ret = q6core_ensure_legacy_topology();
		if (ret)
			return ERR_PTR(ret);
		if (needs_preload && topology != NULL_COPP_TOPOLOGY) {
			ret = q6core_load_topology_modules(topology);
			if (ret == -ENETRESET)
				return ERR_PTR(ret);
			if (ret < 0)
				dev_dbg(dev, "could not preload topology %#x: %d\n",
					topology, ret);
			if (ret != -ETIMEDOUT)
				q6adm_mark_topology_loaded(adm, topology, gen);
		}
		ret = q6adm_register_custom_topology(adm);
		if (ret)
			return ERR_PTR(ret);
	}

	switch (topology) {
	case VPM_TX_SM_ECNS_V2_COPP_TOPOLOGY:
	case VPM_TX_DM_FLUENCE_EF_COPP_TOPOLOGY:
		if (rate != 8000 && rate != 16000 && rate != 32000 && rate != 48000)
			rate = 16000;
		break;
	case VPM_TX_DM_FLUENCE_COPP_TOPOLOGY:
	case VPM_TX_DM_RFECNS_COPP_TOPOLOGY:
		if (rate != 8000 && rate != 16000 && rate != 32000)
			rate = 16000;
		break;
	case VPM_TX_VOICE_SMECNS_V2_COPP_TOPOLOGY:
		channel_mode = 1;
		device_map = NULL;
		break;
	default:
		break;
	}

	if (channel_mode < 1 || channel_mode > ARRAY_SIZE(channel_map))
		return ERR_PTR(-EINVAL);
	if (device_map && !memchr(device_map, 0, channel_mode)) {
		memcpy(channel_map, device_map, channel_mode);
	} else {
		ret = q6dsp_map_channels(channel_map, channel_mode);
		if (ret)
			return ERR_PTR(ret);
	}

	copp = q6adm_find_matching_copp(adm, port_id, path, topology, perf_mode,
				      rate, channel_mode, bit_width, channel_map,
				      key, ec_ref_port);
	if (copp) {
		dev_err(dev, "Found Matching Copp 0x%x\n", copp->copp_idx);
		return copp;
	}

	spin_lock_irqsave(&adm->copps_list_lock, flags);
	copp = q6adm_alloc_copp(adm, port_id);
	if (IS_ERR(copp)) {
		spin_unlock_irqrestore(&adm->copps_list_lock, flags);
		return ERR_CAST(copp);
	}

	kref_init(&copp->refcount);
	copp->path = path;
	copp->topology = topology;
	copp->mode = perf_mode;
	copp->rate = rate;
	copp->channels = channel_mode;
	copp->ec_ref_port = ec_ref_port;
	memcpy(copp->channel_map, channel_map, sizeof(copp->channel_map));
	copp->bit_width = bit_width;
	copp->cal_key = *key;
	list_add_tail(&copp->node, &adm->copps_list);
	spin_unlock_irqrestore(&adm->copps_list_lock, flags);

	ret = q6adm_device_open(adm, copp, port_id, path, topology,
				channel_mode, bit_width, rate);
	if (ret < 0) {
		kref_put(&copp->refcount, q6adm_free_copp);
		return ERR_PTR(ret);
	}

	return copp;
}
EXPORT_SYMBOL_GPL(q6adm_open);

/**
 * q6adm_get_copp_id() - get copp index
 *
 * @copp: Pointer to valid copp
 *
 * Return: Will be an negative on error or a valid copp index on success.
 **/
int q6adm_get_copp_id(struct q6copp *copp)
{
	if (!copp)
		return -EINVAL;

	return copp->copp_idx;
}
EXPORT_SYMBOL_GPL(q6adm_get_copp_id);

static int q6adm_apply_audproc(struct q6adm *adm, struct q6copp *copp,
			      enum q6adm_cal_path path, enum q6adm_calibration_type type)
{
	const struct q6adm_audproc_key *key = &copp->cal_key;
	u64 *generation = type == Q6ADM_CAL_LSM_PERSISTENT ?
		&copp->persistent_generation : &copp->audproc_generation;
	struct q6adm_calibration_slot *cal;
	struct q6adm_calibration_params_packet pkt = {
		.hdr = {
			.hdr_field = APR_SEQ_CMD_HDR_FIELD,
			.pkt_size = sizeof(pkt),
			.src_port = q6afe_get_port_id(copp->afe_port),
			.dest_port = copp->id,
		},
	};
	int ret;

	lockdep_assert_held(&adm->lock);
	if (!key->acdb_id || !key->app_type || copp->topology == NULL_COPP_TOPOLOGY)
		return 0;

	list_for_each_entry(cal, &adm->cal_slots, node) {
		if (cal->type != type || !cal->size || cal->key.path != path ||
		    cal->key.acdb_id != key->acdb_id ||
		    cal->key.app_type != key->app_type || cal->key.sample_rate != key->sample_rate)
			continue;
		if (cal->generation == *generation)
			return 0;

		ret = q6adm_map_buffer_locked(adm, cal->buffer.dmabuf, &cal->buffer);
		if (ret)
			return ret;
		pkt.hdr.opcode = cal->format == Q6ADM_CAL_PARAM_V3 ?
			ADM_CMD_SET_PP_PARAMS_V6 : ADM_CMD_SET_PP_PARAMS_V5;
		pkt.address_lo = cpu_to_le32(lower_32_bits(cal->buffer.addr));
		pkt.address_hi = cpu_to_le32(upper_32_bits(cal->buffer.addr));
		pkt.handle = cpu_to_le32(cal->buffer.handle);
		pkt.size = cpu_to_le32(cal->size);
		ret = q6adm_send_calibration(adm, cal->buffer.lease, (struct apr_pkt *)&pkt,
					    NULL, NULL);
		if (!ret)
			*generation = cal->generation;
		return ret;
	}

	return 0;
}

/**
 * q6adm_matrix_map() - Map asm streams and afe ports using payload
 *
 * @dev: Pointer to adm child device.
 * @path: playback or capture path.
 * @payload_map: map between session id and afe ports.
 * @listen: Route a Listen session through the ADM Listen matrix.
 *
 * Return: Will be an negative on error or a zero on success.
 */
int q6adm_matrix_map(struct device *dev, int path,
		     struct route_payload payload_map, bool listen)
{
	struct q6adm *adm = dev_get_drvdata(dev->parent);
	struct q6adm_cmd_matrix_map_routings_v5 *route;
	struct q6adm_session_map_node_v5 *node;
	struct apr_pkt *pkt;
	uint16_t *copps_list;
	void *matrix_map __free(kfree) = NULL;
	struct q6copp *copps[ADM_MAX_ROUTE_COPPS];
	enum q6adm_cal_path cal_path;
	int ret, i, pkt_size;
	int num_held = 0;

	if (payload_map.num_copps <= 0 || payload_map.num_copps > ARRAY_SIZE(copps))
		return -EINVAL;
	if (listen && path != ADM_PATH_LIVE_REC)
		return -EINVAL;
	pkt_size = APR_HDR_SIZE + sizeof(*route) + sizeof(*node) +
		   ALIGN(sizeof(*copps_list) * payload_map.num_copps, sizeof(u32));
	matrix_map = kzalloc(pkt_size, GFP_KERNEL);
	if (!matrix_map)
		return -ENOMEM;

	pkt = matrix_map;
	route = matrix_map + APR_HDR_SIZE;
	node = matrix_map + APR_HDR_SIZE + sizeof(*route);
	copps_list = matrix_map + APR_HDR_SIZE + sizeof(*route) + sizeof(*node);

	pkt->hdr.hdr_field = APR_HDR_FIELD(APR_MSG_TYPE_SEQ_CMD,
					   APR_HDR_LEN(APR_HDR_SIZE),
					   APR_PKT_VER);
	pkt->hdr.pkt_size = pkt_size;
	pkt->hdr.token = 0;
	pkt->hdr.opcode = listen ? ADM_CMD_STREAM_DEVICE_MAP_ROUTINGS_V5 :
		ADM_CMD_MATRIX_MAP_ROUTINGS_V5;
	route->num_sessions = 1;

	switch (path) {
	case ADM_PATH_PLAYBACK:
		route->matrix_id = ADM_MATRIX_ID_AUDIO_RX;
		cal_path = Q6ADM_CAL_RX;
		break;
	case ADM_PATH_LIVE_REC:
		route->matrix_id = listen ? ADM_MATRIX_ID_LISTEN_TX : ADM_MATRIX_ID_AUDIO_TX;
		cal_path = listen ? Q6ADM_CAL_LSM_TX : Q6ADM_CAL_TX;
		break;
	default:
		dev_err(dev, "Wrong path set[%d]\n", path);
		return -EINVAL;
	}

	node->session_id = payload_map.session_id;
	node->num_copps = payload_map.num_copps;

	for (i = 0; i < payload_map.num_copps; i++) {
		int port_idx = payload_map.port_id[i];
		int copp_idx = payload_map.copp_idx[i];

		ret = -EINVAL;
		if (port_idx < 0 || port_idx >= AFE_MAX_PORTS)
			goto put_copps;
		copps[i] = q6adm_find_copp(adm, port_idx, copp_idx);
		if (!copps[i])
			goto put_copps;

		copps_list[i] = copps[i]->id;
		num_held++;
	}

	mutex_lock(&adm->lock);
	if (READ_ONCE(adm->offline)) {
		ret = -ENETRESET;
		goto fail_cmd;
	}
	adm->result.status = 0;
	adm->result.opcode = 0;

	ret = apr_send_pkt(adm->apr, pkt);
	if (ret < 0) {
		dev_err(dev, "routing for stream %d failed ret %d\n",
		       payload_map.session_id, ret);
		goto fail_cmd;
	}
	ret = wait_event_timeout(adm->matrix_map_wait,
				 adm->result.opcode == pkt->hdr.opcode ||
				 READ_ONCE(adm->offline),
				 msecs_to_jiffies(TIMEOUT_MS));
	if (READ_ONCE(adm->offline)) {
		ret = -ENETRESET;
		goto fail_cmd;
	} else if (!ret) {
		dev_err(dev, "routing for stream %d failed\n",
		       payload_map.session_id);
		ret = -ETIMEDOUT;
		goto fail_cmd;
	} else if (adm->result.status > 0) {
		dev_err(dev, "DSP returned error[%d]\n",
			adm->result.status);
		ret = -EINVAL;
		goto fail_cmd;
	}

	for (i = 0; i < num_held; i++) {
		int cal_ret = q6adm_apply_audproc(adm, copps[i], cal_path,
			listen ? Q6ADM_CAL_LSM_AUDPROC : Q6ADM_CAL_AUDPROC);

		if (!cal_ret && listen)
			cal_ret = q6adm_apply_audproc(adm, copps[i], cal_path,
						      Q6ADM_CAL_LSM_PERSISTENT);
		if (cal_ret == -EINVAL || cal_ret == -EREMOTEIO) {
			dev_warn_ratelimited(dev,
					     "ADM cal rejected port=%#x topo=%#x: %d\n",
					     q6afe_get_port_id(copps[i]->afe_port),
					     copps[i]->topology, cal_ret);
		} else if (cal_ret) {
			ret = cal_ret;
			break;
		}
	}

fail_cmd:
	mutex_unlock(&adm->lock);
put_copps:
	while (num_held--)
		kref_put(&copps[num_held]->refcount, q6adm_free_copp);
	return ret;
}
EXPORT_SYMBOL_GPL(q6adm_matrix_map);

struct q6adm_cmd_set_pspd_mtmx_v5 {
	struct apr_hdr hdr;
	u32 payload_addr_lsw;
	u32 payload_addr_msw;
	u32 mem_map_handle;
	u32 payload_size;
	u16 direction;
	u16 session_id;
	u16 device_id;
	u16 reserved;
} __packed;

struct q6adm_param_hdr_v1 {
	u32 module_id;
	u32 param_id;
	u16 param_size;
	u16 reserved;
} __packed;

struct q6adm_chmixer_coeff_hdr {
	u32 index;
	u16 num_output_channels;
	u16 num_input_channels;
} __packed;

static void q6adm_fill_chmixer_map(u16 *dst, unsigned int channels)
{
	u8 map[Q6ADM_CHMIXER_MAX_CHANNELS] = {};
	unsigned int i;

	if (q6dsp_map_channels(map, channels))
		return;
	for (i = 0; i < channels; i++)
		dst[i] = map[i];
}

int q6adm_set_channel_mixer(struct device *dev, struct q6copp *copp,
			    int session_id, int path,
			    const struct q6adm_channel_mixer *mixer,
			    unsigned int input_idx)
{
	struct q6adm *adm = dev_get_drvdata(dev->parent);
	struct q6adm_cmd_set_pspd_mtmx_v5 *cmd;
	struct q6adm_param_hdr_v1 hdr;
	unsigned int out_ch, in_ch, start_idx = 0;
	unsigned int i, j, idx, param_size, pkt_size;
	u16 *params;
	void *buf;
	int ret;

	if (!copp || !mixer || input_idx >= Q6ADM_CHMIXER_MAX_CHANNELS)
		return -EINVAL;

	out_ch = mixer->output_channels;
	in_ch = mixer->input_channels[input_idx];
	if (!out_ch || out_ch > Q6ADM_CHMIXER_MAX_CHANNELS ||
	    !in_ch || in_ch > Q6ADM_CHMIXER_MAX_CHANNELS)
		return -EINVAL;

	for (i = 0; i < input_idx; i++)
		start_idx += mixer->input_channels[i];
	if (start_idx + in_ch > Q6ADM_CHMIXER_MAX_CHANNELS)
		return -EINVAL;

	param_size = roundup(sizeof(u16) * (4 + out_ch + in_ch + out_ch * in_ch), 4);
	pkt_size = sizeof(*cmd) + sizeof(struct q6adm_chmixer_coeff_hdr) +
		   sizeof(hdr) + param_size;
	buf = kzalloc(pkt_size, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	cmd = buf;
	cmd->hdr.hdr_field = APR_HDR_FIELD(APR_MSG_TYPE_SEQ_CMD,
					   APR_HDR_LEN(APR_HDR_SIZE),
					   APR_PKT_VER);
	cmd->hdr.pkt_size = pkt_size;
	cmd->hdr.src_port = copp->afe_port;
	cmd->hdr.dest_port = copp->id;
	cmd->hdr.token = (copp->afe_port << 16) | copp->copp_idx;
	cmd->hdr.opcode = ADM_CMD_SET_PSPD_MTMX_STRTR_PARAMS_V5;
	cmd->payload_size = sizeof(struct q6adm_chmixer_coeff_hdr) +
			    sizeof(hdr) + param_size;
	cmd->direction = path == ADM_PATH_PLAYBACK ?
			 ADM_MATRIX_ID_AUDIO_RX : ADM_MATRIX_ID_AUDIO_TX;
	cmd->session_id = session_id;
	cmd->device_id = copp->id;

	hdr.module_id = MTMX_MODULE_ID_DEFAULT_CHMIXER;
	hdr.param_id = DEFAULT_CHMIXER_PARAM_ID_COEFF;
	hdr.param_size = param_size;
	hdr.reserved = 0;
	memcpy(buf + sizeof(*cmd), &hdr, sizeof(hdr));

	params = buf + sizeof(*cmd) + sizeof(hdr);
	params[0] = mixer->rule & 0xffff;
	params[1] = (mixer->rule >> 16) & 0xffff;
	params[2] = out_ch;
	params[3] = in_ch;
	idx = 4;
	q6adm_fill_chmixer_map(&params[idx], out_ch);
	idx += out_ch;
	q6adm_fill_chmixer_map(&params[idx], in_ch);
	idx += in_ch;
	for (i = 0; i < out_ch; i++)
		for (j = start_idx; j < start_idx + in_ch; j++)
			params[idx++] = mixer->weights[i][j];

	ret = q6adm_apr_send_copp_pkt(adm, copp, (struct apr_pkt *)cmd, 0);
	kfree(buf);
	return ret;
}
EXPORT_SYMBOL_GPL(q6adm_set_channel_mixer);

/**
 * q6adm_close() - Close adm copp
 *
 * @dev: Pointer to adm child device.
 * @copp: pointer to previously opened copp
 *
 * Return: Will be an negative on error or a zero on success.
 */
int q6adm_close(struct device *dev, struct q6copp *copp)
{
	kref_put(&copp->refcount, q6adm_free_copp);

	return 0;
}
EXPORT_SYMBOL_GPL(q6adm_close);

static int q6adm_probe(struct apr_device *adev)
{
	struct device *dev = &adev->dev;
	struct q6adm *adm;

	adm = devm_kzalloc(dev, sizeof(*adm), GFP_KERNEL);
	if (!adm)
		return -ENOMEM;

	adm->apr = adev;
	dev_set_drvdata(dev, adm);
	adm->dev = dev;
	if (of_property_present(dev->of_node, "qcom,dma-device")) {
		adm->dma_dev = q6dsp_dma_get_device(dev);
		if (IS_ERR(adm->dma_dev))
			return dev_err_probe(dev, PTR_ERR(adm->dma_dev), "no audio DMA owner\n");
	}
	q6core_get_svc_api_info(adev->svc_id, &adm->ainfo);
	mutex_init(&adm->lock);
	init_waitqueue_head(&adm->matrix_map_wait);
	spin_lock_init(&adm->cal_lock);
	init_completion(&adm->cal_reply.done);

	adm->topology_gen = 1;
	INIT_LIST_HEAD(&adm->copps_list);
	INIT_LIST_HEAD(&adm->device_topologies);
	INIT_LIST_HEAD(&adm->cal_slots);
	spin_lock_init(&adm->copps_list_lock);

	return devm_of_platform_populate(dev);
}

static void q6adm_ssr_down(struct apr_device *adev)
{
	struct q6adm *adm = dev_get_drvdata(&adev->dev);
	struct q6adm_calibration_slot *cal;
	struct q6copp *copp;

	WRITE_ONCE(adm->offline, true);
	wake_up_all(&adm->matrix_map_wait);
	scoped_guard(spinlock_irqsave, &adm->copps_list_lock) {
		list_for_each_entry(copp, &adm->copps_list, node) {
			WRITE_ONCE(copp->offline, true);
			wake_up_all(&copp->wait);
		}
	}
	scoped_guard(spinlock_irqsave, &adm->cal_lock) {
		if (adm->cal_reply.token) {
			adm->cal_reply.status = -ENETRESET;
			complete_all(&adm->cal_reply.done);
		}
	}

	guard(mutex)(&adm->lock);
	WRITE_ONCE(adm->topology_gen, adm->topology_gen + 1);
	if (adm->topology.lease) {
		q6dsp_dma_release_buffer(adm->topology.lease, true);
		adm->topology.lease = NULL;
		adm->topology.handle = 0;
	}
	adm->pending_topology_size = adm->topology_size;
	list_for_each_entry(cal, &adm->cal_slots, node) {
		if (cal->buffer.lease) {
			q6dsp_dma_release_buffer(cal->buffer.lease, true);
			cal->buffer.lease = NULL;
			cal->buffer.handle = 0;
		}
	}
}

static void q6adm_ssr_up(struct apr_device *adev)
{
	struct q6adm *adm = dev_get_drvdata(&adev->dev);

	guard(mutex)(&adm->lock);
	WRITE_ONCE(adm->offline, false);
	q6core_get_svc_api_info(adev->svc_id, &adm->ainfo);
}

static void q6adm_remove(struct apr_device *adev)
{
	struct q6adm *adm = dev_get_drvdata(&adev->dev);
	struct q6adm_calibration_slot *cal, *tmp;
	struct q6adm_device_topology *topology, *next;

	guard(mutex)(&adm->lock);
	if (adm->topology.lease)
		q6dsp_dma_release_buffer(adm->topology.lease, true);
	if (adm->topology.dmabuf)
		dma_buf_put(adm->topology.dmabuf);
	list_for_each_entry_safe(cal, tmp, &adm->cal_slots, node) {
		if (cal->buffer.lease)
			q6dsp_dma_release_buffer(cal->buffer.lease, true);
		if (cal->buffer.dmabuf)
			dma_buf_put(cal->buffer.dmabuf);
		list_del(&cal->node);
		kfree(cal);
	}
	list_for_each_entry_safe(topology, next, &adm->device_topologies, node) {
		list_del(&topology->node);
		kfree(topology);
	}
}

#ifdef CONFIG_OF
static const struct of_device_id q6adm_device_id[2] = {
	{ .compatible = "qcom,q6adm" },
};
MODULE_DEVICE_TABLE(of, q6adm_device_id);
#endif

static struct apr_driver qcom_q6adm_driver = {
	.probe = q6adm_probe,
	.remove = q6adm_remove,
	.ssr_down = q6adm_ssr_down,
	.ssr_up = q6adm_ssr_up,
	.callback = q6adm_callback,
	.driver = {
		.name = "qcom-q6adm",
		.of_match_table = of_match_ptr(q6adm_device_id),
	},
};

module_apr_driver(qcom_q6adm_driver);
MODULE_DESCRIPTION("Q6 Audio Device Manager");
MODULE_LICENSE("GPL v2");
