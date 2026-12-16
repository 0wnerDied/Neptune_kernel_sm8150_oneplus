// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm modem voice sessions. The wire definitions follow the
 * OnePlus SM8150 audio techpack q6voice interface.
 *
 * Copyright (c) 2012-2019, The Linux Foundation. All rights reserved.
 */

#include <dt-bindings/sound/qcom,q6afe.h>
#include <linux/completion.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/soc/qcom/apr.h>
#include <linux/unaligned.h>

#include "q6afe.h"
#include "q6core.h"
#include "q6dsp-common.h"
#include "q6dsp-dma.h"
#include "q6dsp-errno.h"
#include "q6voice.h"

#define VSS_IVERSION_CMD_GET			0x00011378
#define VSS_IVERSION_RSP_GET			0x00011379
#define VSS_IMVM_CMD_CREATE_PASSIVE_CONTROL_SESSION	0x000110ff
#define VSS_ISTREAM_CMD_CREATE_PASSIVE_CONTROL_SESSION	0x00011140
#define VSS_IMVM_CMD_SET_POLICY_DUAL_CONTROL	0x00011327
#define VSS_IMVM_CMD_ATTACH_VOCPROC		0x0001123e
#define VSS_IMVM_CMD_DETACH_VOCPROC		0x0001123f
#define VSS_IMVM_CMD_START_VOICE		0x00011190
#define VSS_IMVM_CMD_STANDBY_VOICE		0x00011191
#define VSS_IMVM_CMD_STOP_VOICE			0x00011192
#define VSS_IMVM_CMD_PAUSE_VOICE		0x0001137d
#define VSS_ISTREAM_CMD_SET_TTY_MODE		0x00011196
#define VSS_IRECORD_CMD_START			0x000112be
#define VSS_IRECORD_CMD_STOP			0x00011237
#define VSS_IPLAYBACK_CMD_START			0x000112bd
#define VSS_IPLAYBACK_CMD_STOP			0x00011239
#define VSS_IRECORD_PORT_ID_DEFAULT		0xffff
#define VSS_IRECORD_TAP_POINT_NONE		0x00010f78
#define VSS_IRECORD_TAP_POINT_STREAM_END		0x00010f79
#define VSS_IRECORD_MODE_TX_RX_STEREO		0x00010f7a
#define VSS_IRECORD_MODE_TX_RX_MIXING		0x00010f7b
#define APR_CMD_DESTROY_SESSION			0x0001003c
#define VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V2	0x000112bf
#define VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V3	0x00013169
#define VSS_IVOCPROC_CMD_SET_DEVICE_V2		0x000112c6
#define VSS_IVOCPROC_CMD_SET_DEVICE_V3		0x0001316a
#define VSS_IVOCPROC_CMD_TOPOLOGY_SET_DEV_CHANNELS	0x00013199
#define VSS_IVOCPROC_CMD_TOPOLOGY_COMMIT		0x00013198
#define VSS_IVOCPROC_CMD_ENABLE			0x000100c6
#define VSS_IVOLUME_CMD_SET_STEP		0x000112c2
#define VSS_IVOLUME_CMD_MUTE_V2			0x0001138b
#define VSS_ICOMMON_CMD_SET_PARAM_V2		0x0001133d
#define VSS_PARAM_VOCPROC_TX_CHANNEL_INFO	0x0001328e
#define VSS_PARAM_VOCPROC_RX_CHANNEL_INFO	0x0001328f
#define VSS_PARAM_VOCPROC_EC_REF_CHANNEL_INFO	0x00013290
#define VSS_PARAM_TX_PORT_ENDPOINT_MEDIA_INFO	0x00013253
#define VSS_PARAM_RX_PORT_ENDPOINT_MEDIA_INFO	0x00013254
#define VSS_PARAM_EC_REF_PORT_ENDPOINT_MEDIA_INFO	0x00013255
#define VSS_MODULE_CVD_GENERIC			0x0001316e
#define AUDPROC_MODULE_ID_MFC			0x00010912
#define AUDPROC_PARAM_ID_MFC_OUTPUT_MEDIA_FORMAT	0x00010913
#define AUDPROC_CHMIXER_PARAM_ID_COEFF		0x00010342
#define VSS_IVOCPROC_TOPOLOGY_ID_NONE		0x00010f70
#define VSS_IVOCPROC_TOPOLOGY_ID_RX_DEFAULT	0x00010f77
#define VSS_ICOMMON_CAL_NETWORK_ID_NONE		0x0001135e
#define VSS_IVOCPROC_MODE_EC_INT_MIXING		0x00010f7c
#define VSS_IVOCPROC_MODE_EC_EXT_MIXING		0x00010f7d
#define VSS_IVOCPROC_PORT_ID_NONE		0xffff
#define VSS_IVOCPROC_DIRECTION_RX_TX		2
#define VSS_IVOLUME_DIRECTION_TX		0
#define VSS_IVOLUME_DIRECTION_RX		1
#define VSS_SESSION_NAME_LEN			20
#define Q6VOICE_TIMEOUT_MS			1000

enum q6voice_state {
	Q6VOICE_IDLE,
	Q6VOICE_RUNNING,
	Q6VOICE_STANDBY,
	Q6VOICE_ROUTING,
	Q6VOICE_CLEANUP,
};

struct q6voice_mode_info {
	u32 vsid;
	u16 port;
};

static const struct q6voice_mode_info q6voice_modes[Q6VOICE_MODES] = {
	[Q6VOICE_MMODE1] = { 0x11c05000, 6 },
	[Q6VOICE_MMODE2] = { 0x11dc5000, 7 },
};

struct q6voice_cvp_port {
	__le16 port;
	__le32 topology;
} __packed;

struct q6voice_cvp_create {
	__le16 direction;
	struct q6voice_cvp_port tx;
	struct q6voice_cvp_port rx;
	__le32 profile;
	__le32 mode;
	__le16 ec_port;
	char name[VSS_SESSION_NAME_LEN];
} __packed;

struct q6voice_cvp_device {
	struct q6voice_cvp_port tx;
	struct q6voice_cvp_port rx;
	__le32 mode;
	__le16 ec_port;
} __packed;

static_assert(sizeof(struct q6voice_cvp_create) == 44);
static_assert(sizeof(struct q6voice_cvp_device) == 18);

struct q6voice_channel_info {
	__le32 channels;
	__le32 bits;
	u8 map[Q6VOICE_MAX_CHANNELS];
} __packed;

struct q6voice_media_info {
	__le32 port;
	__le16 channels;
	__le16 bits;
	__le32 rate;
	u8 map[Q6VOICE_MAX_CHANNELS];
} __packed;

struct q6voice_mfc_format {
	__le32 rate;
	__le16 bits;
	__le16 channels;
	__le16 map[Q6VOICE_MAX_CHANNELS];
} __packed;

struct q6voice_channel_mix {
	__le32 index;
	__le16 out_channels;
	__le16 in_channels;
	__le16 out_map[2];
	__le16 in_map;
	__le16 coefficient[2];
	__le16 reserved;
} __packed;

static_assert(sizeof(struct q6voice_channel_mix) == 20);

struct q6voice_param {
	__le32 mem_handle;
	__le64 mem_addr;
	__le32 mem_size;
	__le32 module;
	__le32 id;
	__le16 size;
	__le16 reserved;
	u8 data[sizeof(struct q6voice_mfc_format)];
} __packed;

struct q6voice_reply {
	u16 port;
	u8 size;
	u8 data[Q6VOICE_VERSION_SIZE];
};

struct q6voice_transaction {
	u32 token;
	u32 opcode;
	u32 response;
	u16 source;
	u16 destination;
	struct q6voice_reply reply;
	int result;
	bool pending;
};

struct q6voice_service {
	struct apr_device *adev;
	struct device *dma_dev;
	spinlock_t lock; /* Serializes replies with command timeout and removal. */
	struct completion done;
	struct q6voice_transaction txn;
	bool offline;
};

struct q6voice_recording {
	u32 vsid;
	u8 channels;
	u8 taps;
};

struct q6voice_record_packet {
	__le32 rx;
	__le32 tx;
	__le16 port;
	__le32 mode;
} __packed;

struct q6voice_session {
	u16 handle[Q6VOICE_SERVICES];
	struct q6voice_calibration *cal;
	unsigned int cvd;
	enum q6voice_state state;
	u8 record_taps;
	u8 record_channels;
	bool record_uncertain;
	bool playback_active;
	bool playback_uncertain;
	bool attached;
	bool started;
};

struct q6voice_setting {
	u32 value;
	u16 ramp;
};

static struct q6voice_session q6voice_sessions[Q6VOICE_MODES];
static struct q6voice_service *q6voice_services[Q6VOICE_SERVICES];
static DEFINE_MUTEX(q6voice_lock); /* Serializes this board's services and sessions. */
static struct q6voice_topology q6voice_topology[2];
static u32 q6voice_token;
static char q6voice_version[Q6VOICE_VERSION_SIZE];
static unsigned int q6voice_tty;
static struct q6voice_recording q6voice_recording;
static bool q6voice_playback_enabled[Q6VOICE_MODES];
static u32 q6voice_record_vsid = Q6VOICE_ALL_SESSIONS;
static unsigned int q6voice_record_channels = 1;

static struct q6voice_setting q6voice_settings[Q6VOICE_MODES][Q6VOICE_NUM_CONTROLS] = {
	[0 ... Q6VOICE_MODES - 1] = {
		[Q6VOICE_TX_MUTE] = { .ramp = 500 },
		[Q6VOICE_RX_DEVICE_MUTE] = { .ramp = 20 },
		[Q6VOICE_TX_DEVICE_MUTE] = { .ramp = 500 },
		[Q6VOICE_RX_GAIN] = { .ramp = 20 },
	},
};

static int q6voice_status(u32 status)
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

static bool q6voice_receive(struct q6voice_transaction *txn,
			    const struct apr_resp_pkt *pkt)
{
	const struct apr_hdr *hdr = &pkt->hdr;
	const u8 *payload = pkt->payload;
	int ret;

	if (!txn->pending || hdr->token != txn->token ||
	    hdr->dest_port != txn->source ||
	    (txn->destination && hdr->src_port != txn->destination))
		return false;

	if (hdr->opcode == APR_BASIC_RSP_RESULT) {
		if (pkt->payload_size < 2 * sizeof(__le32) ||
		    get_unaligned_le32(payload) != txn->opcode)
			return false;

		ret = q6voice_status(get_unaligned_le32(payload + sizeof(__le32)));
		if (!ret && txn->response != APR_BASIC_RSP_RESULT)
			return false;
		txn->result = ret;
	} else if (hdr->opcode == txn->response) {
		if (!pkt->payload_size)
			return false;
		txn->reply.size = min_t(size_t, pkt->payload_size, sizeof(txn->reply.data));
		memcpy(txn->reply.data, payload, txn->reply.size);
		txn->result = 0;
	} else {
		return false;
	}

	txn->reply.port = hdr->src_port;
	txn->pending = false;
	return true;
}

static int q6voice_apr_callback(struct apr_device *adev, const struct apr_resp_pkt *pkt)
{
	struct q6voice_service *service = dev_get_drvdata(&adev->dev);

	if (pkt->hdr.src_domain != APR_DOMAIN_ADSP ||
	    pkt->hdr.dest_domain != APR_DOMAIN_APPS ||
	    pkt->hdr.src_svc != adev->svc_id)
		return 0;

	guard(spinlock_irq)(&service->lock);
	if (q6voice_receive(&service->txn, pkt))
		complete(&service->done);

	return 0;
}

static int q6voice_send(enum q6voice_mode mode, enum q6voice_service_id id,
			u16 destination, u32 opcode, const void *payload, size_t size,
			u32 response, struct q6voice_reply *reply, struct q6dsp_dma_lease *lease)
{
	struct q6voice_service *service = q6voice_services[id];
	struct q6voice_transaction *txn;
	struct {
		struct apr_hdr hdr;
		u8 payload[Q6VOICE_MAX_PAYLOAD];
	} packet = {
		.hdr = {
			.hdr_field = APR_SEQ_CMD_HDR_FIELD,
			.pkt_size = APR_HDR_SIZE + size,
			.src_port = q6voice_modes[mode].port,
			.dest_port = destination,
			.opcode = opcode,
		},
	};
	int ret;

	lockdep_assert_held(&q6voice_lock);

	if (!service)
		return -ENODEV;
	if (WARN_ON_ONCE(size > sizeof(packet.payload)))
		return -EINVAL;

	if (size)
		memcpy(packet.payload, payload, size);

	txn = &service->txn;
	scoped_guard(spinlock_irq, &service->lock) {
		if (service->offline)
			return -ENODEV;
		if (!++q6voice_token)
			q6voice_token++;
		packet.hdr.token = q6voice_token;
		reinit_completion(&service->done);
		*txn = (struct q6voice_transaction) {
			.token = packet.hdr.token,
			.opcode = opcode,
			.response = response,
			.source = packet.hdr.src_port,
			.destination = destination,
			.pending = true,
		};
	}
	ret = lease ? q6dsp_dma_send_packet(lease, service->adev, (struct apr_pkt *)&packet) :
		      apr_send_pkt(service->adev, (struct apr_pkt *)&packet);
	if (ret >= 0)
		wait_for_completion_timeout(&service->done, msecs_to_jiffies(Q6VOICE_TIMEOUT_MS));

	scoped_guard(spinlock_irq, &service->lock) {
		if (ret >= 0)
			ret = txn->pending ? -ETIMEDOUT : txn->result;
		txn->pending = false;
		if (!ret && reply)
			*reply = txn->reply;
	}

	if (ret)
		dev_dbg(&service->adev->dev, "voice command %#x to %u failed: %pe\n",
			opcode, destination, ERR_PTR(ret));
	return ret;
}

int q6voice_command(enum q6voice_mode mode, enum q6voice_service_id id,
		    u32 opcode, const void *payload, size_t size)
{
	u16 handle = q6voice_sessions[mode].handle[id];

	if (!handle)
		return -ENOTCONN;

	return q6voice_send(mode, id, handle, opcode, payload, size,
			    APR_BASIC_RSP_RESULT, NULL, NULL);
}

int q6voice_shared_command(enum q6voice_mode mode, enum q6voice_service_id id,
			   u32 opcode, const void *payload, size_t size, u32 response,
			   u32 *value, struct q6dsp_dma_lease *lease)
{
	u16 handle = q6voice_sessions[mode].handle[id];
	struct q6voice_reply reply;
	int ret;

	if (!handle)
		return -ENOTCONN;
	ret = q6voice_send(mode, id, handle, opcode, payload, size,
			    response ?: APR_BASIC_RSP_RESULT, &reply, lease);
	if (ret || !value)
		return ret;
	if (reply.size != sizeof(__le32))
		return -EPROTO;
	*value = get_unaligned_le32(reply.data);
	return *value ? 0 : -EPROTO;
}

static int q6voice_create(enum q6voice_mode mode, enum q6voice_service_id id,
			  u32 opcode, const void *payload, size_t size)
{
	struct q6voice_reply reply;
	int ret;

	ret = q6voice_send(mode, id, 0, opcode, payload, size,
			    APR_BASIC_RSP_RESULT, &reply, NULL);
	if (ret)
		return ret;
	if (!reply.port)
		return -EPROTO;
	q6voice_sessions[mode].handle[id] = reply.port;
	return 0;
}

static int q6voice_query_version(enum q6voice_mode mode)
{
	struct q6voice_reply reply;
	int ret;

	if (q6voice_version[0])
		return 0;
	ret = q6voice_send(mode, Q6VOICE_MVM, 0, VSS_IVERSION_CMD_GET, NULL, 0,
			    VSS_IVERSION_RSP_GET, &reply, NULL);
	if (ret == -EOPNOTSUPP) {
		strscpy(q6voice_version, "0.0");
		return 0;
	}
	if (ret)
		return ret;

	memcpy(q6voice_version, reply.data, sizeof(q6voice_version) - 1);
	return q6voice_version[0] ? 0 : -EPROTO;
}

int q6voice_get_version(char version[Q6VOICE_VERSION_SIZE])
{
	int ret;

	guard(mutex)(&q6voice_lock);
	ret = q6voice_query_version(Q6VOICE_MMODE1);
	if (!ret)
		memcpy(version, q6voice_version, sizeof(q6voice_version));
	return ret;
}

void q6voice_set_topology(bool capture, const struct q6voice_topology *topology)
{
	guard(mutex)(&q6voice_lock);
	q6voice_topology[capture] = *topology;
	if (topology->topology)
		q6core_load_topology_modules(topology->topology);
}

int q6voice_get_acdb_id(bool capture)
{
	u32 acdb;

	guard(mutex)(&q6voice_lock);
	acdb = q6voice_topology[capture].acdb_id;
	return acdb ? (int)acdb : -ENODATA;
}
EXPORT_SYMBOL_GPL(q6voice_get_acdb_id);

static int q6voice_set_param(enum q6voice_mode mode, u32 module, u32 id,
			    const void *data, u16 size)
{
	struct q6voice_param param = {
		.mem_size = cpu_to_le32(sizeof(param.module) + sizeof(param.id) +
				       sizeof(param.size) + sizeof(param.reserved) + size),
		.module = cpu_to_le32(module),
		.id = cpu_to_le32(id),
		.size = cpu_to_le16(size),
	};

	if (WARN_ON_ONCE(size > sizeof(param.data)))
		return -EINVAL;
	memcpy(param.data, data, size);
	return q6voice_command(mode, Q6VOICE_CVP, VSS_ICOMMON_CMD_SET_PARAM_V2,
			       &param, offsetof(struct q6voice_param, data) + size);
}

static void q6voice_channel_map(u8 map[Q6VOICE_MAX_CHANNELS], u16 count,
				 const struct q6voice_topology *topology)
{
	if (topology->channels)
		memcpy(map, topology->map, Q6VOICE_MAX_CHANNELS);
	else
		q6dsp_map_channels(map, count);
}

static int q6voice_configure_endpoint(enum q6voice_mode mode,
				      const struct q6voice_endpoint *ep,
				      const struct q6voice_topology *topology,
				      u32 channel_id, u32 media_id)
{
	u16 count = topology->channels ?: ep->channels;
	struct q6voice_channel_info channels = {
		.channels = cpu_to_le32(count),
		.bits = cpu_to_le32(ep->bits),
	};
	struct q6voice_media_info media = {
		.port = cpu_to_le32(ep->port),
		.channels = cpu_to_le16(count),
		.bits = cpu_to_le16(ep->bits),
		.rate = cpu_to_le32(ep->rate),
	};
	int ret;

	q6voice_channel_map(channels.map, count, topology);
	memcpy(media.map, channels.map, sizeof(media.map));

	if (channel_id) {
		ret = q6voice_set_param(mode, VSS_MODULE_CVD_GENERIC, channel_id,
					 &channels, sizeof(channels));
		if (ret)
			return ret;
	}

	if (media_id)
		return q6voice_set_param(mode, VSS_MODULE_CVD_GENERIC, media_id,
					  &media, sizeof(media));
	return 0;
}

static int q6voice_configure_stereo(enum q6voice_mode mode, const struct q6voice_endpoint *rx)
{
	const struct q6voice_topology *topology = &q6voice_topology[false];
	u16 channels = topology->channels ?: rx->channels;
	const struct q6voice_channel_mix mix = {
		.out_channels = cpu_to_le16(2),
		.in_channels = cpu_to_le16(1),
		.out_map = { cpu_to_le16(PCM_CHANNEL_FL), cpu_to_le16(PCM_CHANNEL_FR) },
		.in_map = cpu_to_le16(PCM_CHANNEL_FL),
		.coefficient = { cpu_to_le16(BIT(14)), cpu_to_le16(BIT(14)) },
	};
	struct q6voice_mfc_format format = {
		.rate = cpu_to_le32(rx->rate),
		.bits = cpu_to_le16(16),
		.channels = cpu_to_le16(channels),
	};
	u8 map[Q6VOICE_MAX_CHANNELS] = {};
	int i, ret;

	if (channels != 2)
		return 0;
	ret = q6voice_set_param(mode, AUDPROC_MODULE_ID_MFC, AUDPROC_CHMIXER_PARAM_ID_COEFF,
			       &mix, sizeof(mix));
	if (ret)
		return ret;
	q6voice_channel_map(map, channels, topology);
	for (i = 0; i < ARRAY_SIZE(map); i++)
		format.map[i] = cpu_to_le16(map[i]);

	return q6voice_set_param(mode, AUDPROC_MODULE_ID_MFC,
				 AUDPROC_PARAM_ID_MFC_OUTPUT_MEDIA_FORMAT,
				 &format, sizeof(format));
}

static int q6voice_configure_cvp(enum q6voice_mode mode, const struct q6voice_route *route,
				unsigned int cvd_version)
{
	static const u32 channel_ids[] = {
		VSS_PARAM_VOCPROC_RX_CHANNEL_INFO,
		VSS_PARAM_VOCPROC_TX_CHANNEL_INFO,
		VSS_PARAM_VOCPROC_EC_REF_CHANNEL_INFO,
	};
	static const u32 media_ids[] = {
		VSS_PARAM_RX_PORT_ENDPOINT_MEDIA_INFO,
		VSS_PARAM_TX_PORT_ENDPOINT_MEDIA_INFO,
		VSS_PARAM_EC_REF_PORT_ENDPOINT_MEDIA_INFO,
	};
	const struct q6voice_endpoint *endpoints[] = { &route->rx, &route->tx, &route->rx };
	const struct q6voice_topology physical_format = {};
	struct q6core_svc_api_info info = {};
	bool channels, media = cvd_version >= 23;
	int i, ret;

	if (cvd_version < 22)
		return 0;

	ret = q6core_get_svc_api_info(APR_SVC_ADSP_CVP, &info);
	channels = !ret && info.api_version >= 2;
	if (!channels) {
		u16 tx_channels = q6voice_topology[true].channels ?: route->tx.channels;
		const __le16 counts[] = { cpu_to_le16(tx_channels), cpu_to_le16(1) };

		ret = q6voice_command(mode, Q6VOICE_CVP, VSS_IVOCPROC_CMD_TOPOLOGY_SET_DEV_CHANNELS,
				      counts, sizeof(counts));
		if (ret)
			return ret;
	} else {
		for (i = 0; i < ARRAY_SIZE(endpoints); i++) {
			ret = q6voice_configure_endpoint(mode, endpoints[i],
							 &q6voice_topology[i == 1],
							 channel_ids[i], 0);
			if (ret)
				return ret;
		}
	}

	if (media) {
		int count = route->external_ec ? ARRAY_SIZE(endpoints) : ARRAY_SIZE(endpoints) - 1;

		for (i = 0; i < count; i++) {
			const struct q6voice_topology *format =
				i == 2 ? &physical_format : &q6voice_topology[i == 1];

			ret = q6voice_configure_endpoint(mode, endpoints[i],
							 format, 0, media_ids[i]);
			if (ret)
				return ret;
		}
	}
	ret = q6voice_command(mode, Q6VOICE_CVP, VSS_IVOCPROC_CMD_TOPOLOGY_COMMIT, NULL, 0);
	if (ret || !channels)
		return ret;
	return q6voice_configure_stereo(mode, &route->rx);
}

static int q6voice_apply_control(enum q6voice_mode mode, enum q6voice_control control,
				 const struct q6voice_setting *setting)
{
	if (control == Q6VOICE_RX_GAIN) {
		const struct {
			__le16 direction;
			__le32 value;
			__le16 ramp;
		} __packed gain = {
			cpu_to_le16(VSS_IVOLUME_DIRECTION_RX),
			cpu_to_le32(setting->value), cpu_to_le16(setting->ramp),
		};

		return q6voice_command(mode, Q6VOICE_CVP, VSS_IVOLUME_CMD_SET_STEP,
				       &gain, sizeof(gain));
	}

	const __le16 mute[] = {
		cpu_to_le16(control == Q6VOICE_RX_DEVICE_MUTE ?
			    VSS_IVOLUME_DIRECTION_RX : VSS_IVOLUME_DIRECTION_TX),
		cpu_to_le16(setting->value), cpu_to_le16(setting->ramp),
	};

	return q6voice_command(mode, control == Q6VOICE_TX_MUTE ? Q6VOICE_CVS : Q6VOICE_CVP,
			       VSS_IVOLUME_CMD_MUTE_V2, mute, sizeof(mute));
}

int q6voice_get_control(enum q6voice_control control, long value[3])
{
	guard(mutex)(&q6voice_lock);
	value[0] = q6voice_settings[Q6VOICE_MMODE1][control].value;
	value[1] = -1;
	value[2] = q6voice_settings[Q6VOICE_MMODE1][control].ramp;
	return 0;
}

int q6voice_set_control(enum q6voice_control control, u32 vsid, u32 value, u16 ramp)
{
	const struct q6voice_setting setting = { .value = value, .ramp = ramp };
	int i, ret, changed = 0;
	bool found = false;

	guard(mutex)(&q6voice_lock);
	for (i = 0; i < Q6VOICE_MODES; i++) {
		struct q6voice_session *session = &q6voice_sessions[i];
		struct q6voice_setting *old = &q6voice_settings[i][control];

		if (vsid != Q6VOICE_ALL_SESSIONS && vsid != q6voice_modes[i].vsid)
			continue;
		found = true;
		if (old->value == value && old->ramp == ramp)
			continue;
		if (session->state == Q6VOICE_RUNNING || session->state == Q6VOICE_STANDBY) {
			ret = q6voice_apply_control(i, control, &setting);
			if (ret)
				return ret;
		}
		*old = setting;
		changed = 1;
	}

	return found ? changed : -EINVAL;
}

int q6voice_set_tty(unsigned int mode)
{
	__le32 tty = cpu_to_le32(mode);
	int i, ret;

	guard(mutex)(&q6voice_lock);
	if (q6voice_tty == mode)
		return 0;
	for (i = 0; i < Q6VOICE_MODES; i++) {
		enum q6voice_state state = q6voice_sessions[i].state;

		if (state != Q6VOICE_RUNNING && state != Q6VOICE_STANDBY)
			continue;
		ret = q6voice_command(i, Q6VOICE_MVM, VSS_ISTREAM_CMD_SET_TTY_MODE,
				      &tty, sizeof(tty));
		if (ret)
			return ret;
	}
	q6voice_tty = mode;
	return 1;
}

unsigned int q6voice_get_tty(void)
{
	guard(mutex)(&q6voice_lock);
	return q6voice_tty;
}

static int q6voice_record_sync(enum q6voice_mode mode,
			       const struct q6voice_recording *record)
{
	struct q6voice_session *session = &q6voice_sessions[mode];
	struct q6voice_record_packet packet;
	u8 taps = 0;
	bool stereo;
	int ret;

	lockdep_assert_held(&q6voice_lock);
	if ((session->state == Q6VOICE_RUNNING || session->state == Q6VOICE_STANDBY ||
	     session->state == Q6VOICE_ROUTING) &&
	    (record->vsid == Q6VOICE_ALL_SESSIONS || record->vsid == q6voice_modes[mode].vsid))
		taps = record->taps;

	if (!session->record_uncertain && session->record_taps == taps &&
	    (!taps || session->record_channels == record->channels))
		return 0;

	if (session->record_taps || session->record_uncertain) {
		ret = q6voice_command(mode, Q6VOICE_CVS, VSS_IRECORD_CMD_STOP, NULL, 0);
		if (ret && ret != -ENOENT && ret != -EALREADY) {
			session->record_uncertain = true;
			return ret;
		}
		session->record_taps = 0;
		session->record_uncertain = false;
	}
	if (!taps)
		return 0;

	stereo = taps == (Q6VOICE_RECORD_UPLINK | Q6VOICE_RECORD_DOWNLINK) &&
		 record->channels == 2;
	packet.rx = cpu_to_le32(taps & Q6VOICE_RECORD_DOWNLINK ?
				  VSS_IRECORD_TAP_POINT_STREAM_END :
				  VSS_IRECORD_TAP_POINT_NONE);
	packet.tx = cpu_to_le32(taps & Q6VOICE_RECORD_UPLINK ?
				  VSS_IRECORD_TAP_POINT_STREAM_END :
				  VSS_IRECORD_TAP_POINT_NONE);

	/* The Android combined route enables uplink before downlink. */
	packet.port = cpu_to_le16(stereo ? q6afe_get_port_id(VOICE_RECORD_RX) :
					   VSS_IRECORD_PORT_ID_DEFAULT);
	packet.mode = cpu_to_le32(stereo ? VSS_IRECORD_MODE_TX_RX_STEREO :
					   VSS_IRECORD_MODE_TX_RX_MIXING);

	ret = q6voice_command(mode, Q6VOICE_CVS, VSS_IRECORD_CMD_START,
			      &packet, sizeof(packet));
	if (ret) {
		session->record_uncertain = ret == -ETIMEDOUT || ret == -EALREADY;
		return ret;
	}

	session->record_taps = taps;
	session->record_channels = record->channels;
	return 0;
}

long q6voice_record_get_control(enum q6voice_record_control control)
{
	guard(mutex)(&q6voice_lock);
	return control == Q6VOICE_RECORD_CHANNELS ? q6voice_record_channels :
						   q6voice_record_vsid;
}

int q6voice_record_set_control(enum q6voice_record_control control, long value)
{
	bool changed;

	guard(mutex)(&q6voice_lock);
	if (control == Q6VOICE_RECORD_CHANNELS) {
		if (value < 1 || value > 2)
			return -EINVAL;
		changed = q6voice_record_channels != value;
		q6voice_record_channels = value;
	} else {
		if (value != Q6VOICE_ALL_SESSIONS && value != -1 &&
		    value != q6voice_modes[Q6VOICE_MMODE1].vsid &&
		    value != q6voice_modes[Q6VOICE_MMODE2].vsid)
			return -EINVAL;
		changed = q6voice_record_vsid != (u32)value;
		q6voice_record_vsid = value;
	}
	return changed;
}

int q6voice_record_route(u8 taps)
{
	struct q6voice_recording next;
	int i, ret;

	guard(mutex)(&q6voice_lock);
	next = (struct q6voice_recording) {
		.vsid = q6voice_record_vsid,
		.channels = q6voice_record_channels,
		.taps = taps,
	};
	for (i = 0; i < Q6VOICE_MODES; i++) {
		ret = q6voice_record_sync(i, &next);
		if (ret) {
			for (; i >= 0; i--)
				q6voice_record_sync(i, &q6voice_recording);
			return ret;
		}
	}
	q6voice_recording = next;
	return 0;
}

void q6voice_record_close(void)
{
	int i, ret;

	guard(mutex)(&q6voice_lock);
	q6voice_recording.taps = 0;
	for (i = 0; i < Q6VOICE_MODES; i++) {
		ret = q6voice_record_sync(i, &q6voice_recording);
		if (ret)
			pr_warn_ratelimited("voice %#x: record close failed: %pe\n",
					    q6voice_modes[i].vsid, ERR_PTR(ret));
	}
}

static int q6voice_playback_sync(enum q6voice_mode mode, bool enable)
{
	struct q6voice_session *session = &q6voice_sessions[mode];
	int dai_id = mode == Q6VOICE_MMODE1 ? VOICE_PLAYBACK_TX : VOICE2_PLAYBACK_TX;
	int port_id;
	__le16 port;
	int ret;

	lockdep_assert_held(&q6voice_lock);
	if (session->state != Q6VOICE_RUNNING && session->state != Q6VOICE_STANDBY)
		return 0;
	if (!session->playback_uncertain && session->playback_active == enable)
		return 0;

	if (session->playback_active || session->playback_uncertain) {
		ret = q6voice_command(mode, Q6VOICE_CVS, VSS_IPLAYBACK_CMD_STOP, NULL, 0);
		if (ret && ret != -ENOENT && ret != -EALREADY) {
			session->playback_uncertain = true;
			return ret;
		}
		session->playback_active = false;
		session->playback_uncertain = false;
	}
	if (!enable)
		return 0;

	port_id = q6afe_get_port_id(dai_id);
	if (port_id < 0)
		return port_id;
	port = cpu_to_le16(port_id);
	ret = q6voice_command(mode, Q6VOICE_CVS, VSS_IPLAYBACK_CMD_START,
			      &port, sizeof(port));
	if (ret) {
		session->playback_uncertain = ret == -ETIMEDOUT || ret == -EALREADY;
		return ret;
	}

	session->playback_active = true;
	return 0;
}

int q6voice_playback_route(enum q6voice_mode mode, bool enable)
{
	int ret;

	if (mode >= Q6VOICE_MODES)
		return -EINVAL;

	guard(mutex)(&q6voice_lock);
	ret = q6voice_playback_sync(mode, enable);
	if (ret)
		return ret;
	q6voice_playback_enabled[mode] = enable;
	return 0;
}
EXPORT_SYMBOL_GPL(q6voice_playback_route);

static int q6voice_teardown(enum q6voice_mode mode)
{
	struct q6voice_session *session = &q6voice_sessions[mode];
	__le16 cvp = cpu_to_le16(session->handle[Q6VOICE_CVP]);
	const struct q6voice_recording stop = {};
	int i, err, ret = 0;

	err = q6voice_record_sync(mode, &stop);
	if (err)
		pr_warn_ratelimited("voice %#x: record stop failed: %pe\n",
				    q6voice_modes[mode].vsid, ERR_PTR(err));

	err = q6voice_playback_sync(mode, false);
	if (err)
		pr_warn_ratelimited("voice %#x: playback stop failed: %pe\n",
				    q6voice_modes[mode].vsid, ERR_PTR(err));

	if (session->started) {
		err = q6voice_command(mode, Q6VOICE_MVM, VSS_IMVM_CMD_STOP_VOICE, NULL, 0);
		if (err && err != -ENOENT)
			ret = err;
		else
			session->started = false;
	}

	if (session->attached) {
		err = q6voice_command(mode, Q6VOICE_MVM, VSS_IMVM_CMD_DETACH_VOCPROC,
				       &cvp, sizeof(cvp));
		if (err && err != -ENOENT)
			ret = ret ?: err;
		else
			session->attached = false;
	}

	for (i = Q6VOICE_SERVICES - 1; i >= 0; i--) {
		if (i == Q6VOICE_MVM && session->cal) {
			err = q6voice_cal_release(mode, session->cal,
						   session->handle[Q6VOICE_CVS] ||
						   session->handle[Q6VOICE_CVP]);
			session->cal = NULL;
			if (err && err != -ESHUTDOWN)
				ret = ret ?: err;
		}
		if (!session->handle[i])
			continue;
		err = q6voice_command(mode, i, APR_CMD_DESTROY_SESSION, NULL, 0);
		if (err && err != -ENOENT)
			ret = ret ?: err;
		else
			session->handle[i] = 0;
	}

	if (!session->handle[Q6VOICE_MVM]) {
		session->started = false;
		session->attached = false;
	}
	if (!session->handle[Q6VOICE_CVS]) {
		session->record_taps = 0;
		session->record_uncertain = false;
	}
	session->state = session->handle[Q6VOICE_MVM] || session->handle[Q6VOICE_CVS] ||
			 session->handle[Q6VOICE_CVP] ? Q6VOICE_CLEANUP : Q6VOICE_IDLE;
	return ret;
}

static struct q6voice_cvp_device q6voice_device_config(const struct q6voice_route *route)
{
	return (struct q6voice_cvp_device) {
		.tx = {
			.port = cpu_to_le16(route->tx.port),
			.topology = cpu_to_le32(q6voice_topology[true].topology ?:
					       VSS_IVOCPROC_TOPOLOGY_ID_NONE),
		},
		.rx = {
			.port = cpu_to_le16(route->rx.port),
			.topology = cpu_to_le32(q6voice_topology[false].topology ?:
					       VSS_IVOCPROC_TOPOLOGY_ID_RX_DEFAULT),
		},
		.mode = cpu_to_le32(route->external_ec ? VSS_IVOCPROC_MODE_EC_EXT_MIXING :
				    VSS_IVOCPROC_MODE_EC_INT_MIXING),
		.ec_port = cpu_to_le16(route->external_ec ? route->rx.port :
				      VSS_IVOCPROC_PORT_ID_NONE),
	};
}

static int q6voice_setup_calibration(enum q6voice_mode mode)
{
	const struct q6voice_cal_key key = {
		.rx_acdb = q6voice_topology[false].acdb_id,
		.tx_acdb = q6voice_topology[true].acdb_id,
	};
	struct q6voice_session *session = &q6voice_sessions[mode];
	struct q6voice_calibration *cal;

	cal = q6voice_cal_map(mode, q6voice_services[Q6VOICE_MVM]->dma_dev, &key);
	if (IS_ERR(cal))
		return PTR_ERR(cal);
	session->cal = cal;
	return q6voice_cal_register(mode, cal);
}

static int q6voice_apply_settings(enum q6voice_mode mode)
{
	__le32 tty = cpu_to_le32(q6voice_tty);
	int i, ret;

	ret = q6voice_command(mode, Q6VOICE_MVM, VSS_ISTREAM_CMD_SET_TTY_MODE, &tty, sizeof(tty));
	if (ret && q6voice_tty)
		return ret;

	for (i = 0; i < Q6VOICE_NUM_CONTROLS; i++) {
		ret = q6voice_apply_control(mode, i, &q6voice_settings[mode][i]);
		if (ret && (i == Q6VOICE_TX_MUTE || q6voice_settings[mode][i].value))
			return ret;
	}
	return 0;
}

int q6voice_start(enum q6voice_mode mode, const struct q6voice_route *route)
{
	struct q6voice_session *session = &q6voice_sessions[mode];
	struct q6voice_cvp_device device;
	struct q6voice_cvp_create cvp;
	unsigned int major = 0, minor = 0;
	struct q6voice_service *mvm;
	const u8 dual_control = 1;
	char name[VSS_SESSION_NAME_LEN] = {};
	__le16 handle;
	int ret, cleanup;

	guard(mutex)(&q6voice_lock);
	mvm = q6voice_services[Q6VOICE_MVM];

	if (!mvm || !q6voice_services[Q6VOICE_CVS] || !q6voice_services[Q6VOICE_CVP])
		return -ENODEV;
	if (session->state == Q6VOICE_RUNNING || session->state == Q6VOICE_STANDBY ||
	    session->state == Q6VOICE_ROUTING)
		return 0;
	if (session->state == Q6VOICE_CLEANUP) {
		ret = q6voice_teardown(mode);
		if (ret)
			return ret;
	}

	ret = q6core_ensure_legacy_topology();
	if (ret)
		return ret;
	if (q6voice_topology[true].topology)
		q6core_load_topology_modules(q6voice_topology[true].topology);
	if (q6voice_topology[false].topology)
		q6core_load_topology_modules(q6voice_topology[false].topology);

	ret = q6voice_query_version(mode);
	if (ret)
		return ret;
	if (sscanf(q6voice_version, "%u.%u", &major, &minor) != 2 || major > 9 || minor > 9)
		return -EPROTO;
	session->cvd = major * 10 + minor;

	snprintf(name, sizeof(name), "%08X", q6voice_modes[mode].vsid);
	ret = q6voice_create(mode, Q6VOICE_MVM, VSS_IMVM_CMD_CREATE_PASSIVE_CONTROL_SESSION,
			     name, sizeof(name));
	if (ret)
		goto fail;
	ret = q6voice_create(mode, Q6VOICE_CVS, VSS_ISTREAM_CMD_CREATE_PASSIVE_CONTROL_SESSION,
			     name, sizeof(name));
	if (ret)
		goto fail;

	ret = q6voice_command(mode, Q6VOICE_MVM, VSS_IMVM_CMD_SET_POLICY_DUAL_CONTROL,
			       &dual_control, sizeof(dual_control));
	if (ret)
		goto fail;

	device = q6voice_device_config(route);
	cvp = (struct q6voice_cvp_create) {
		.direction = cpu_to_le16(VSS_IVOCPROC_DIRECTION_RX_TX),
		.tx = device.tx,
		.rx = device.rx,
		.profile = cpu_to_le32(VSS_ICOMMON_CAL_NETWORK_ID_NONE),
		.mode = device.mode,
		.ec_port = device.ec_port,
	};
	ret = q6voice_create(mode, Q6VOICE_CVP,
			     session->cvd >= 22 ? VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V3 :
						  VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V2,
			     &cvp, sizeof(cvp));
	if (ret)
		goto fail;
	ret = q6voice_configure_cvp(mode, route, session->cvd);
	if (ret)
		goto fail;

	ret = q6voice_setup_calibration(mode);
	if (ret)
		goto fail;

	ret = q6voice_command(mode, Q6VOICE_CVP, VSS_IVOCPROC_CMD_ENABLE, NULL, 0);
	if (ret)
		goto fail;

	handle = cpu_to_le16(session->handle[Q6VOICE_CVP]);
	ret = q6voice_command(mode, Q6VOICE_MVM, VSS_IMVM_CMD_ATTACH_VOCPROC,
			       &handle, sizeof(handle));
	session->attached = !ret || ret == -ETIMEDOUT;
	if (ret)
		goto fail;

	ret = q6voice_apply_settings(mode);
	if (ret)
		goto fail;

	ret = q6voice_command(mode, Q6VOICE_MVM, VSS_IMVM_CMD_START_VOICE, NULL, 0);
	session->started = !ret || ret == -ETIMEDOUT;
	if (ret)
		goto fail;
	session->state = Q6VOICE_RUNNING;
	ret = q6voice_record_sync(mode, &q6voice_recording);
	if (ret)
		dev_warn(&mvm->adev->dev, "voice %#x: record start failed: %pe\n",
			 q6voice_modes[mode].vsid, ERR_PTR(ret));
	ret = q6voice_playback_sync(mode, q6voice_playback_enabled[mode]);
	if (ret)
		dev_warn(&mvm->adev->dev, "voice %#x: playback start failed: %pe\n",
			 q6voice_modes[mode].vsid, ERR_PTR(ret));

	dev_dbg(&mvm->adev->dev, "voice %#x started on RX %#x TX %#x\n",
		q6voice_modes[mode].vsid, route->rx.port, route->tx.port);
	return 0;

fail:
	cleanup = q6voice_teardown(mode);
	if (cleanup)
		dev_warn(&mvm->adev->dev, "voice %#x rollback failed: %pe\n",
			 q6voice_modes[mode].vsid, ERR_PTR(cleanup));
	return ret;
}

int q6voice_route_pause(enum q6voice_mode mode)
{
	struct q6voice_session *session = &q6voice_sessions[mode];
	int ret;

	guard(mutex)(&q6voice_lock);
	if (session->state == Q6VOICE_RUNNING) {
		ret = q6voice_command(mode, Q6VOICE_MVM, VSS_IMVM_CMD_PAUSE_VOICE, NULL, 0);
		if (ret && ret != -EALREADY)
			return ret;
	} else if (session->state != Q6VOICE_STANDBY) {
		return 0;
	}
	session->state = Q6VOICE_ROUTING;
	return 0;
}

int q6voice_route_resume(enum q6voice_mode mode, const struct q6voice_route *route, bool standby)
{
	struct q6voice_session *session = &q6voice_sessions[mode];
	struct q6voice_cvp_device device;
	u32 opcode;
	int ret;

	guard(mutex)(&q6voice_lock);
	if (session->state != Q6VOICE_ROUTING)
		return 0;

	ret = q6voice_cal_deregister(mode, session->cal);
	if (ret)
		return ret;
	ret = q6voice_cal_release(mode, session->cal, false);
	session->cal = NULL;
	if (ret)
		return ret;

	device = q6voice_device_config(route);
	opcode = session->cvd >= 22 ? VSS_IVOCPROC_CMD_SET_DEVICE_V3 :
				      VSS_IVOCPROC_CMD_SET_DEVICE_V2;
	ret = q6voice_command(mode, Q6VOICE_CVP, opcode, &device, sizeof(device));
	if (ret)
		return ret;
	ret = q6voice_configure_cvp(mode, route, session->cvd);
	if (ret)
		return ret;
	ret = q6voice_setup_calibration(mode);
	if (ret)
		return ret;
	ret = q6voice_apply_settings(mode);
	if (ret)
		return ret;

	if (!standby) {
		ret = q6voice_command(mode, Q6VOICE_MVM, VSS_IMVM_CMD_START_VOICE, NULL, 0);
		if (ret)
			return ret;
	}
	session->state = standby ? Q6VOICE_STANDBY : Q6VOICE_RUNNING;
	return 0;
}

int q6voice_standby(enum q6voice_mode mode, bool standby)
{
	struct q6voice_session *session = &q6voice_sessions[mode];
	int ret;

	guard(mutex)(&q6voice_lock);
	if (session->state != (standby ? Q6VOICE_RUNNING : Q6VOICE_STANDBY))
		return 0;

	ret = q6voice_command(mode, Q6VOICE_MVM, standby ? VSS_IMVM_CMD_STANDBY_VOICE :
							   VSS_IMVM_CMD_START_VOICE, NULL, 0);
	if (!ret)
		session->state = standby ? Q6VOICE_STANDBY : Q6VOICE_RUNNING;
	return ret;
}

int q6voice_stop(enum q6voice_mode mode)
{
	guard(mutex)(&q6voice_lock);
	return q6voice_teardown(mode);
}

static int q6voice_apr_probe(struct apr_device *adev)
{
	struct q6voice_service *service;
	enum q6voice_service_id id;
	int ret;

	switch (adev->svc_id) {
	case APR_SVC_ADSP_MVM:
		id = Q6VOICE_MVM;
		break;
	case APR_SVC_ADSP_CVS:
		id = Q6VOICE_CVS;
		break;
	case APR_SVC_ADSP_CVP:
		id = Q6VOICE_CVP;
		break;
	default:
		return -EINVAL;
	}

	if (adev->domain_id != APR_DOMAIN_ADSP)
		return -EINVAL;

	service = devm_kzalloc(&adev->dev, sizeof(*service), GFP_KERNEL);
	if (!service)
		return -ENOMEM;

	service->adev = adev;
	if (id == Q6VOICE_MVM && of_property_present(adev->dev.of_node, "qcom,dma-device")) {
		service->dma_dev = q6dsp_dma_get_device(&adev->dev);
		if (IS_ERR(service->dma_dev))
			return PTR_ERR(service->dma_dev);
	}
	spin_lock_init(&service->lock);
	init_completion(&service->done);
	dev_set_drvdata(&adev->dev, service);

	scoped_guard(mutex, &q6voice_lock) {
		if (q6voice_services[id])
			return -EBUSY;
		q6voice_services[id] = service;
	}

	if (id != Q6VOICE_MVM)
		return 0;

	ret = q6voice_pcm_register(&adev->dev);
	if (ret) {
		guard(mutex)(&q6voice_lock);
		q6voice_services[id] = NULL;
	}
	return ret;
}

static void q6voice_ssr_down(struct apr_device *adev)
{
	struct q6voice_service *service = dev_get_drvdata(&adev->dev);
	int i;

	scoped_guard(spinlock_irq, &service->lock) {
		service->offline = true;
		service->txn.pending = false;
		service->txn.result = -ENODEV;
		complete(&service->done);
	}

	guard(mutex)(&q6voice_lock);
	for (i = 0; i < Q6VOICE_MODES; i++)
		q6voice_cal_release(i, q6voice_sessions[i].cal, true);
	memset(q6voice_sessions, 0, sizeof(q6voice_sessions));
	memset(q6voice_version, 0, sizeof(q6voice_version));
}

static void q6voice_ssr_up(struct apr_device *adev)
{
	struct q6voice_service *service = dev_get_drvdata(&adev->dev);

	guard(spinlock_irq)(&service->lock);
	service->offline = false;
}

static void q6voice_apr_remove(struct apr_device *adev)
{
	struct q6voice_service *service = dev_get_drvdata(&adev->dev);
	int i;

	q6voice_ssr_down(adev);
	guard(mutex)(&q6voice_lock);
	for (i = 0; i < Q6VOICE_SERVICES; i++)
		if (q6voice_services[i] == service)
			q6voice_services[i] = NULL;
}

static const struct of_device_id q6voice_of_match[] = {
	{ .compatible = "qcom,q6voice-mvm" },
	{ .compatible = "qcom,q6voice-cvs" },
	{ .compatible = "qcom,q6voice-cvp" },
	{ .compatible = "" }
};
MODULE_DEVICE_TABLE(of, q6voice_of_match);

static struct apr_driver q6voice_driver = {
	.probe = q6voice_apr_probe,
	.remove = q6voice_apr_remove,
	.ssr_down = q6voice_ssr_down,
	.ssr_up = q6voice_ssr_up,
	.callback = q6voice_apr_callback,
	.driver = {
		.name = "qcom-q6voice",
		.of_match_table = q6voice_of_match,
	},
};
module_apr_driver(q6voice_driver);

MODULE_DESCRIPTION("Qualcomm QDSP6 modem voice");
MODULE_LICENSE("GPL");
