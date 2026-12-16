// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2011-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2018, Linaro Limited

#include <dt-bindings/sound/qcom,q6asm.h>
#include <linux/mutex.h>
#include <linux/wait.h>
#include <linux/module.h>
#include <linux/atomic.h>
#include <linux/bitfield.h>
#include <linux/completion.h>
#include <linux/unaligned.h>
#include <linux/soc/qcom/apr.h>
#include <linux/device.h>
#include <linux/of_platform.h>
#include <linux/spinlock.h>
#include <linux/kref.h>
#include <linux/of.h>
#include <linux/oneplus/guacamole.h>
#include <uapi/sound/asound.h>
#include <uapi/sound/compress_params.h>
#include <linux/delay.h>
#include <linux/slab.h>
#include <linux/mm.h>
#include "q6asm.h"
#include "q6core.h"
#include "q6dsp-dma.h"
#include "q6dsp-errno.h"
#include "q6dsp-common.h"

#define ASM_STREAM_CMD_CLOSE			0x00010BCD
#define ASM_STREAM_CMD_FLUSH			0x00010BCE
#define ASM_SESSION_CMD_PAUSE			0x00010BD3
#define ASM_SESSION_CMD_GET_MTMX_PARAMS		0x00010DCF
#define ASM_SESSION_CMDRSP_GET_MTMX_PARAMS	0x00010DD0
#define ASM_MTMX_MODULE_AVSYNC			0x00010DC6
#define ASM_MTMX_PARAM_SESSION_TIME		0x00012F0B
#define ASM_DATA_CMD_EOS			0x00010BDB
#define ASM_DATA_EVENT_RENDERED_EOS		0x00010C1C
#define ASM_NULL_POPP_TOPOLOGY			0x00010C68
#define ASM_DEFAULT_POPP_TOPOLOGY		0x00010BE4
#define ASM_STREAM_CMD_SET_PP_PARAMS		0x00010DA1
#define ASM_MODULE_VOLUME			0x00010BFE
#define ASM_PARAM_MASTER_GAIN			0x00010BFF
#define ASM_PARAM_CHANNEL_GAIN			0x00010713
#define ASM_STREAM_CMD_FLUSH_READBUFS		0x00010C09
#define ASM_STREAM_CMD_SET_ENCDEC_PARAM		0x00010C10
#define ASM_STREAM_POSTPROC_TOPO_ID_NONE	0x00010C68
#define ASM_CMD_SHARED_MEM_MAP_REGIONS		0x00010D92
#define ASM_CMDRSP_SHARED_MEM_MAP_REGIONS	0x00010D93
#define ASM_CMD_SHARED_MEM_UNMAP_REGIONS	0x00010D94
#define ASM_MEMORY_TOKEN_SESSION		GENMASK(11, 8)
#define ASM_MEMORY_TOKEN_DIRECTION		GENMASK(3, 0)
#define ASM_MEMORY_TOKEN_SEQUENCE_SHIFT		12
#define ASM_DATA_CMD_MEDIA_FMT_UPDATE_V2	0x00010D98
#define ASM_DATA_EVENT_WRITE_DONE_V2		0x00010D99
#define ASM_PARAM_ID_ENCDEC_ENC_CFG_BLK_V2	0x00010DA3
#define ASM_SESSION_CMD_RUN_V2			0x00010DAA
#define ASM_MEDIA_FMT_MULTI_CHANNEL_PCM_V2	0x00010DA5
#define ASM_MEDIA_FMT_AAC			0x00010DA6
#define ASM_MEDIA_FMT_MULTI_CHANNEL_PCM_V4	0x0001320C
#define ASM_MEDIA_FMT_MP3			0x00010BE9
#define ASM_MEDIA_FMT_VORBIS			0x00010C15
#define ASM_MEDIA_FMT_FLAC			0x00010C16
#define ASM_MEDIA_FMT_WMA_V9			0x00010DA8
#define ASM_MEDIA_FMT_WMA_V10			0x00010DA7
#define ASM_DATA_CMD_WRITE_V2			0x00010DAB
#define ASM_DATA_CMD_READ_V2			0x00010DAC
#define ASM_SESSION_CMD_SUSPEND			0x00010DEC
#define ASM_STREAM_CMD_OPEN_WRITE_V3		0x00010DB3
#define ASM_STREAM_CMD_OPEN_READ_V3                 0x00010DB4
#define ASM_STREAM_CMD_OPEN_PULL_MODE_WRITE	0x00010DD9
#define ASM_STREAM_CMD_OPEN_PUSH_MODE_READ	0x00010DDA
#define ASM_MEDIA_FMT_MULTI_CHANNEL_PCM_V3	0x00010DDC
#define ASM_ULTRA_LOW_LATENCY_PULL_MODE	BIT(30)
#define ASM_DATA_EVENT_READ_DONE_V2 0x00010D9A
#define ASM_STREAM_CMD_OPEN_READWRITE_V2        0x00010D8D
#define ASM_MEDIA_FMT_ALAC			0x00012f31
#define ASM_MEDIA_FMT_APE			0x00012f32
#define ASM_DATA_CMD_REMOVE_INITIAL_SILENCE	0x00010D67
#define ASM_DATA_CMD_REMOVE_TRAILING_SILENCE	0x00010D68


#define ASM_LOW_LATENCY_RX_SESSION	BIT(28)
#define ASM_ULTRA_LOW_LATENCY_RX_SESSION	BIT(29)
#define ASM_LOW_LATENCY_TX_SESSION	BIT(29)
#define ASM_END_POINT_DEVICE_MATRIX	0
#define ASM_DEFAULT_APP_TYPE		0
#define ASM_SYNC_IO_MODE		0x0001
#define ASM_ASYNC_IO_MODE		0x0002
#define ASM_TUN_READ_IO_MODE		0x0004	/* tunnel read write mode */
#define ASM_TUN_WRITE_IO_MODE		0x0008	/* tunnel read write mode */
#define ASM_SHIFT_GAPLESS_MODE_FLAG	31
#define ADSP_MEMORY_MAP_SHMEM8_4K_POOL	3
#define ASM_AAC_ADTS	0
#define ASM_AAC_RAW	3
#define ASM_AAC_LATM	4
#define ASM_AAC_AOT_HE_V2	29

struct avs_cmd_shared_mem_map_regions {
	u16 mem_pool_id;
	u16 num_regions;
	u32 property_flag;
} __packed;

struct avs_shared_map_region_payload {
	u32 shm_addr_lsw;
	u32 shm_addr_msw;
	u32 mem_size_bytes;
} __packed;

struct avs_cmd_shared_mem_unmap_regions {
	u32 mem_map_handle;
} __packed;

struct asm_data_cmd_media_fmt_update_v2 {
	u32 fmt_blk_size;
} __packed;

struct asm_aac_format {
	u16 format;
	u16 audio_object_type;
	u16 channels;
	u16 pce_bits;
	u32 rate;
} __packed;

struct asm_session_time {
	u32 time_lsw;
	u32 time_msw;
	u32 absolute_time_lsw;
	u32 absolute_time_msw;
	u32 timestamp_lsw;
	u32 timestamp_msw;
	u32 flags;
} __packed;

struct asm_param_header {
	u32 module;
	u32 param;
	u16 size;
	u16 reserved;
} __packed;

struct asm_pcm_format {
	u16 num_channels;
	u16 bits_per_sample;
	u32 sample_rate;
	u16 is_signed;
	u16 sample_word_size;	/* Reserved in V2 */
	u8 channel_mapping[PCM_MAX_NUM_CHANNEL];
	u16 endianness;		/* V4 only, zero for little endian */
	u16 mode;		/* V4 only, zero for the default Q factor */
} __packed;

struct asm_stream_cmd_open_shared_io {
	struct apr_hdr hdr;
	u32 mode_flags;
	u16 endpoint_type;
	u16 sample_bits;
	u32 topology;
	u32 format;
	u32 position_addr_lo;
	u32 position_addr_hi;
	u16 position_pool;
	u16 position_regions;
	u32 position_property;
	u32 ring_addr_lo;
	u32 ring_addr_hi;
	u32 ring_bytes;
	u16 ring_pool;
	u16 ring_regions;
	u32 ring_property;
	u32 watermark_levels;
	u16 channels;
	u16 pcm_bits;
	u32 rate;
	u16 is_signed;
	u16 word_bits;
	u8 channel_mapping[PCM_MAX_NUM_CHANNEL];
	struct avs_shared_map_region_payload position;
	struct avs_shared_map_region_payload ring;
} __packed;

struct asm_multi_channel_pcm_fmt_blk {
	struct asm_data_cmd_media_fmt_update_v2 fmt_blk;
	struct asm_pcm_format pcm;
} __packed;

struct asm_flac_fmt_blk_v2 {
	struct asm_data_cmd_media_fmt_update_v2 fmt_blk;
	u16 is_stream_info_present;
	u16 num_channels;
	u16 min_blk_size;
	u16 max_blk_size;
	u16 md5_sum[8];
	u32 sample_rate;
	u32 min_frame_size;
	u32 max_frame_size;
	u16 sample_size;
	u16 reserved;
} __packed;

struct asm_wmastdv9_fmt_blk_v2 {
	struct asm_data_cmd_media_fmt_update_v2 fmt_blk;
	u16          fmtag;
	u16          num_channels;
	u32          sample_rate;
	u32          bytes_per_sec;
	u16          blk_align;
	u16          bits_per_sample;
	u32          channel_mask;
	u16          enc_options;
	u16          reserved;
} __packed;

struct asm_wmaprov10_fmt_blk_v2 {
	struct asm_data_cmd_media_fmt_update_v2 fmt_blk;
	u16          fmtag;
	u16          num_channels;
	u32          sample_rate;
	u32          bytes_per_sec;
	u16          blk_align;
	u16          bits_per_sample;
	u32          channel_mask;
	u16          enc_options;
	u16          advanced_enc_options1;
	u32          advanced_enc_options2;
} __packed;

struct asm_alac_fmt_blk_v2 {
	struct asm_data_cmd_media_fmt_update_v2 fmt_blk;
	u32 frame_length;
	u8 compatible_version;
	u8 bit_depth;
	u8 pb;
	u8 mb;
	u8 kb;
	u8 num_channels;
	u16 max_run;
	u32 max_frame_bytes;
	u32 avg_bit_rate;
	u32 sample_rate;
	u32 channel_layout_tag;
} __packed;

struct asm_ape_fmt_blk_v2 {
	struct asm_data_cmd_media_fmt_update_v2 fmt_blk;
	u16 compatible_version;
	u16 compression_level;
	u32 format_flags;
	u32 blocks_per_frame;
	u32 final_frame_blocks;
	u32 total_frames;
	u16 bits_per_sample;
	u16 num_channels;
	u32 sample_rate;
	u32 seek_table_present;
} __packed;

struct asm_stream_cmd_set_encdec_param {
	u32                  param_id;
	u32                  param_size;
} __packed;

struct asm_enc_cfg_blk_param_v2 {
	u32                  frames_per_buf;
	u32                  enc_cfg_blk_size;
} __packed;

struct asm_multi_channel_pcm_enc_cfg {
	struct asm_stream_cmd_set_encdec_param encdec;
	struct asm_enc_cfg_blk_param_v2 encblk;
	struct asm_pcm_format pcm;
} __packed;

struct asm_data_cmd_read_v2 {
	u32                  buf_addr_lsw;
	u32                  buf_addr_msw;
	u32                  mem_map_handle;
	u32                  buf_size;
	u32                  seq_id;
} __packed;

struct asm_stream_cmd_open_read_v3 {
	u32                    mode_flags;
	u32                    src_endpointype;
	u32                    preprocopo_id;
	u32                    enc_cfg_id;
	u16                    bits_per_sample;
	u16                    reserved;
} __packed;

struct asm_data_cmd_write_v2 {
	u32 buf_addr_lsw;
	u32 buf_addr_msw;
	u32 mem_map_handle;
	u32 buf_size;
	u32 seq_id;
	u32 timestamp_lsw;
	u32 timestamp_msw;
	u32 flags;
} __packed;

struct asm_stream_cmd_open_write_v3 {
	uint32_t mode_flags;
	uint16_t sink_endpointype;
	uint16_t bits_per_sample;
	uint32_t postprocopo_id;
	uint32_t dec_fmt_id;
} __packed;

struct asm_session_cmd_run_v2 {
	u32 flags;
	u32 time_lsw;
	u32 time_msw;
} __packed;

struct audio_buffer {
	phys_addr_t phys;
	uint32_t size;		/* size of buffer */
};

struct audio_port_data {
	struct audio_buffer *buf;
	uint32_t num_periods;
	uint32_t dsp_buf;
	uint32_t mem_map_handle;
	atomic_t hw_ptr;
};

struct q6asm_memory_reply {
	struct completion done;
	u32 token;
	u32 opcode;
	int status;
};

struct q6asm {
	struct apr_device *adev;
	struct device *dev;
	struct q6core_svc_api_info ainfo;
	spinlock_t slock;
	struct audio_client *session[MAX_SESSIONS + 1];
	bool offline;
};

struct audio_client {
	int session;
	q6asm_cb cb;
	void *priv;
	uint32_t io_mode;
	struct apr_device *adev;
	struct mutex cmd_lock;
	struct mutex callback_lock; /* Serializes callbacks with client teardown. */
	spinlock_t lock;
	struct kref refcount;
	/* idx:1 out port, 0: in port */
	struct audio_port_data port[2];
	wait_queue_head_t cmd_wait;
	struct q6asm_memory_reply memory_reply;
	struct aprv2_ibasic_rsp_result_t result;
	u64 session_time;
	int perf_mode;
	struct q6asm *q6asm;
	bool offline;
	struct device *dev;
};

static inline void q6asm_add_hdr(struct audio_client *ac, struct apr_hdr *hdr,
				 uint32_t pkt_size, bool cmd_flg,
				 uint32_t stream_id)
{
	hdr->hdr_field = APR_SEQ_CMD_HDR_FIELD;
	hdr->src_port = ((ac->session << 8) & 0xFF00) | (stream_id);
	hdr->dest_port = ((ac->session << 8) & 0xFF00) | (stream_id);
	hdr->pkt_size = pkt_size;
	if (cmd_flg)
		hdr->token = ac->session;
}

static atomic_t q6asm_memory_sequence = ATOMIC_INIT(0);

static int q6asm_send_memory_command(struct audio_client *ac, struct apr_pkt *pkt,
				     unsigned int dir, enum q6asm_memory_map_state *state,
				     const struct q6asm_shared_io *shared)
{
	struct q6asm_memory_reply *reply = &ac->memory_reply;
	struct apr_hdr *hdr = &pkt->hdr;
	unsigned long flags;
	u32 sequence;
	int ret;

	guard(mutex)(&ac->cmd_lock);
	if (READ_ONCE(ac->offline) || READ_ONCE(ac->q6asm->offline))
		return -ENETRESET;
	sequence = atomic_inc_return(&q6asm_memory_sequence);
	hdr->token = (sequence << ASM_MEMORY_TOKEN_SEQUENCE_SHIFT) |
		     FIELD_PREP(ASM_MEMORY_TOKEN_SESSION, ac->session) |
		     FIELD_PREP(ASM_MEMORY_TOKEN_DIRECTION, dir);

	spin_lock_irqsave(&ac->lock, flags);
	reinit_completion(&reply->done);
	reply->token = hdr->token;
	reply->opcode = hdr->opcode;
	reply->status = -EPROTO;
	spin_unlock_irqrestore(&ac->lock, flags);

	if (IS_ENABLED(CONFIG_SND_SOC_QDSP6_NOIRQ_PCM) && shared)
		ret = q6dsp_dma_send_shared_packet(shared->ring.lease, shared->position.lease,
						   ac->adev, pkt);
	else
		ret = apr_send_pkt(ac->adev, pkt);
	if (ret >= 0)
		wait_for_completion_timeout(&reply->done, 5 * HZ);

	spin_lock_irqsave(&ac->lock, flags);
	if (ret >= 0) {
		ret = completion_done(&reply->done) ? reply->status : -ETIMEDOUT;
		if (state && ret != -EINVAL)
			*state = ret ? Q6ASM_MEMORY_UNCONFIRMED : Q6ASM_MEMORY_MAPPED;
	}
	reply->token = 0;
	spin_unlock_irqrestore(&ac->lock, flags);

	if (ret)
		dev_err(ac->dev, "memory command %#x failed: %d\n", hdr->opcode, ret);

	return ret;
}

static int __q6asm_memory_unmap(struct audio_client *ac, unsigned int dir)
{
	struct {
		struct apr_hdr hdr;
		struct avs_cmd_shared_mem_unmap_regions mem_unmap;
	} __packed pkt = {};

	if (ac->port[dir].mem_map_handle == 0) {
		dev_err(ac->dev, "invalid mem handle\n");
		return -EINVAL;
	}

	pkt.hdr.hdr_field = APR_SEQ_CMD_HDR_FIELD;
	pkt.hdr.src_port = 0;
	pkt.hdr.dest_port = 0;
	pkt.hdr.pkt_size = sizeof(pkt);

	pkt.hdr.opcode = ASM_CMD_SHARED_MEM_UNMAP_REGIONS;
	pkt.mem_unmap.mem_map_handle = ac->port[dir].mem_map_handle;

	return q6asm_send_memory_command(ac, (struct apr_pkt *)&pkt, dir, NULL, NULL);
}


static void q6asm_audio_client_free_buf(struct audio_client *ac,
					struct audio_port_data *port)
{
	unsigned long flags;

	struct audio_buffer *buf;

	spin_lock_irqsave(&ac->lock, flags);
	buf = port->buf;
	port->buf = NULL;
	port->num_periods = 0;
	spin_unlock_irqrestore(&ac->lock, flags);
	kfree(buf);
}

/**
 * q6asm_unmap_memory_regions() - unmap memory regions in the dsp.
 *
 * @dir: direction of audio stream
 * @ac: audio client instanace
 *
 * Return: Will be an negative value on failure or zero on success
 */
int q6asm_unmap_memory_regions(unsigned int dir, struct audio_client *ac)
{
	struct audio_port_data *port;
	int cnt = 0;
	int rc = 0;

	if (dir >= ARRAY_SIZE(ac->port))
		return -EINVAL;
	port = &ac->port[dir];
	if (!port->buf) {
		rc = -EINVAL;
		goto err;
	}

	cnt = port->num_periods - 1;
	if (cnt >= 0) {
		rc = __q6asm_memory_unmap(ac, dir);
		if (rc < 0) {
			dev_err(ac->dev, "%s: Memory_unmap_regions failed %d\n",
				__func__, rc);
			goto err;
		}
	}

	q6asm_audio_client_free_buf(ac, port);

err:
	return rc;
}
EXPORT_SYMBOL_GPL(q6asm_unmap_memory_regions);

static int __q6asm_memory_map_regions(struct audio_client *ac, unsigned int dir,
				      size_t period_sz, unsigned int periods,
				      enum q6asm_memory_map_state *state)
{
	struct {
		struct apr_hdr hdr;
		struct avs_cmd_shared_mem_map_regions cmd;
		struct avs_shared_map_region_payload region;
	} __packed pkt = {};
	unsigned long flags;
	phys_addr_t addr;

	pkt.hdr.hdr_field = APR_SEQ_CMD_HDR_FIELD;
	pkt.hdr.pkt_size = sizeof(pkt);
	pkt.hdr.opcode = ASM_CMD_SHARED_MEM_MAP_REGIONS;

	pkt.cmd.mem_pool_id = ADSP_MEMORY_MAP_SHMEM8_4K_POOL;
	pkt.cmd.num_regions = 1;

	spin_lock_irqsave(&ac->lock, flags);
	addr = ac->port[dir].buf[0].phys;
	spin_unlock_irqrestore(&ac->lock, flags);

	pkt.region.shm_addr_lsw = lower_32_bits(addr);
	pkt.region.shm_addr_msw = upper_32_bits(addr);
	/* DSP expects size should be aligned to 4K */
	pkt.region.mem_size_bytes = ALIGN(period_sz * periods, 4096);

	return q6asm_send_memory_command(ac, (struct apr_pkt *)&pkt, dir, state, NULL);
}

/**
 * q6asm_map_memory_regions_state() - map memory regions in the dsp.
 *
 * @dir: direction of audio stream
 * @ac: audio client instanace
 * @phys: physical address that needs mapping.
 * @period_sz: audio period size
 * @periods: number of periods
 * @state: optional output describing DSP ownership of the requested range
 *
 * Return: Will be an negative value on failure or zero on success
 */
int q6asm_map_memory_regions_state(unsigned int dir, struct audio_client *ac,
				   phys_addr_t phys, size_t period_sz,
				   unsigned int periods, enum q6asm_memory_map_state *state)
{
	struct audio_buffer *buf;
	unsigned long flags;
	int cnt;
	int rc;

	if (state)
		*state = Q6ASM_MEMORY_UNMAPPED;
	if (dir >= ARRAY_SIZE(ac->port) || !periods || !period_sz)
		return -EINVAL;

	spin_lock_irqsave(&ac->lock, flags);
	if (ac->port[dir].buf) {
		rc = ac->port[dir].mem_map_handle ? 0 : -EBUSY;
		if (state)
			*state = rc ? Q6ASM_MEMORY_UNCONFIRMED : Q6ASM_MEMORY_MAPPED;
		spin_unlock_irqrestore(&ac->lock, flags);
		return rc;
	}

	buf = kzalloc_objs(*buf, periods, GFP_ATOMIC);
	if (!buf) {
		spin_unlock_irqrestore(&ac->lock, flags);
		return -ENOMEM;
	}


	ac->port[dir].buf = buf;
	ac->port[dir].dsp_buf = 0;
	atomic_set(&ac->port[dir].hw_ptr, 0);

	buf[0].phys = phys;
	buf[0].size = period_sz;

	for (cnt = 1; cnt < periods; cnt++) {
		if (period_sz > 0) {
			buf[cnt].phys = buf[0].phys + (cnt * period_sz);
			buf[cnt].size = period_sz;
		}
	}
	ac->port[dir].num_periods = periods;

	spin_unlock_irqrestore(&ac->lock, flags);

	rc = __q6asm_memory_map_regions(ac, dir, period_sz, periods, state);
	if (rc < 0) {
		dev_err(ac->dev, "Memory_map_regions failed\n");
		q6asm_audio_client_free_buf(ac, &ac->port[dir]);
	}

	return rc;
}
EXPORT_SYMBOL_GPL(q6asm_map_memory_regions_state);

int q6asm_map_memory_regions(unsigned int dir, struct audio_client *ac,
			     phys_addr_t phys, size_t period_sz, unsigned int periods)
{
	return q6asm_map_memory_regions_state(dir, ac, phys, period_sz, periods, NULL);
}
EXPORT_SYMBOL_GPL(q6asm_map_memory_regions);

static void q6asm_audio_client_release(struct kref *ref)
{
	struct audio_client *ac;
	struct q6asm *a;
	unsigned long flags;
	int i;

	ac = container_of(ref, struct audio_client, refcount);
	a = ac->q6asm;

	spin_lock_irqsave(&a->slock, flags);
	a->session[ac->session] = NULL;
	spin_unlock_irqrestore(&a->slock, flags);

	for (i = 0; i < ARRAY_SIZE(ac->port); i++)
		kfree(ac->port[i].buf);
	kfree(ac);
}

/**
 * q6asm_audio_client_free() - Freee allocated audio client
 *
 * @ac: audio client to free
 */
void q6asm_audio_client_free(struct audio_client *ac)
{
	scoped_guard(mutex, &ac->callback_lock)
		ac->cb = NULL;
	kref_put(&ac->refcount, q6asm_audio_client_release);
}
EXPORT_SYMBOL_GPL(q6asm_audio_client_free);

/**
 * q6asm_audio_client_sync() - Wait for a running event callback
 * @ac: audio client
 */
void q6asm_audio_client_sync(struct audio_client *ac)
{
	guard(mutex)(&ac->callback_lock);
}
EXPORT_SYMBOL_GPL(q6asm_audio_client_sync);

static void q6asm_report_event(struct audio_client *ac, u32 event, u32 token, void *payload)
{
	guard(mutex)(&ac->callback_lock);
	if (ac->cb)
		ac->cb(event, token, payload, ac->priv);
}

static struct audio_client *q6asm_get_audio_client(struct q6asm *a,
						   int session_id)
{
	struct audio_client *ac = NULL;

	guard(spinlock_irqsave)(&a->slock);
	if ((session_id <= 0) || (session_id > MAX_SESSIONS)) {
		dev_err(a->dev, "invalid session: %d\n", session_id);
		goto err;
	}

	/* check for valid session */
	if (!a->session[session_id])
		goto err;
	else if (a->session[session_id]->session != session_id)
		goto err;

	if (kref_get_unless_zero(&a->session[session_id]->refcount))
		ac = a->session[session_id];
err:
	return ac;
}

int q6asm_get_hw_pointer(struct audio_client *ac, unsigned int dir)
{
	struct audio_port_data *data = &ac->port[dir];

	return (int)atomic_read(&data->hw_ptr);
}
EXPORT_SYMBOL_GPL(q6asm_get_hw_pointer);

static bool q6asm_memory_response(struct audio_client *ac,
				  const struct apr_resp_pkt *data, unsigned int dir);

static int32_t q6asm_stream_callback(struct apr_device *adev,
				     const struct apr_resp_pkt *data,
				     int session_id)
{
	struct q6asm *q6asm = dev_get_drvdata(&adev->dev);
	const struct aprv2_ibasic_rsp_result_t *result;
	const struct apr_hdr *hdr = &data->hdr;
	struct audio_port_data *port;
	struct audio_client *ac;
	uint32_t client_event = 0;
	int ret = 0;

	ac = q6asm_get_audio_client(q6asm, session_id);
	if (!ac)/* Audio client might already be freed by now */
		return 0;

	result = data->payload;

	switch (hdr->opcode) {
	case APR_BASIC_RSP_RESULT:
		if (data->payload_size < (int)sizeof(*result))
			goto done;

		if (IS_ENABLED(CONFIG_SND_SOC_QDSP6_NOIRQ_PCM) &&
		    hdr->token >> ASM_MEMORY_TOKEN_SEQUENCE_SHIFT) {
			unsigned int dir = FIELD_GET(ASM_MEMORY_TOKEN_DIRECTION, hdr->token);

			switch (result->opcode) {
			case ASM_STREAM_CMD_OPEN_PULL_MODE_WRITE:
			case ASM_STREAM_CMD_OPEN_PUSH_MODE_READ:
			case ASM_SESSION_CMD_RUN_V2:
			case ASM_SESSION_CMD_PAUSE:
			case ASM_STREAM_CMD_FLUSH:
			case ASM_STREAM_CMD_CLOSE:
				if (dir < ARRAY_SIZE(ac->port))
					q6asm_memory_response(ac, data, dir);
				goto done;
			}
		}

		switch (result->opcode) {
		case ASM_SESSION_CMD_PAUSE:
			client_event = ASM_CLIENT_EVENT_CMD_PAUSE_DONE;
			break;
		case ASM_SESSION_CMD_SUSPEND:
			client_event = ASM_CLIENT_EVENT_CMD_SUSPEND_DONE;
			break;
		case ASM_STREAM_CMD_FLUSH:
			client_event = ASM_CLIENT_EVENT_CMD_FLUSH_DONE;
			break;
		case ASM_SESSION_CMD_RUN_V2:
			client_event = ASM_CLIENT_EVENT_CMD_RUN_DONE;
			break;
		case ASM_STREAM_CMD_CLOSE:
			client_event = ASM_CLIENT_EVENT_CMD_CLOSE_DONE;
			break;
		case ASM_STREAM_CMD_FLUSH_READBUFS:
			client_event = ASM_CLIENT_EVENT_CMD_OUT_FLUSH_DONE;
			break;
		case ASM_SESSION_CMD_GET_MTMX_PARAMS:
			if (!result->status)
				goto done;
			fallthrough;
		case ASM_STREAM_CMD_OPEN_WRITE_V3:
		case ASM_STREAM_CMD_OPEN_READ_V3:
		case ASM_STREAM_CMD_OPEN_READWRITE_V2:
		case ASM_STREAM_CMD_SET_ENCDEC_PARAM:
		case ASM_STREAM_CMD_SET_PP_PARAMS:
		case ASM_DATA_CMD_MEDIA_FMT_UPDATE_V2:
		case ASM_DATA_CMD_REMOVE_INITIAL_SILENCE:
		case ASM_DATA_CMD_REMOVE_TRAILING_SILENCE:
			if (result->status != 0) {
				dev_err(ac->dev,
					"cmd = 0x%x returned error = 0x%x\n",
					result->opcode, result->status);
				ac->result = *result;
				wake_up(&ac->cmd_wait);
				ret = 0;
				goto done;
			}
			break;
		case ASM_DATA_CMD_EOS:
		case ASM_DATA_CMD_READ_V2:
		case ASM_DATA_CMD_WRITE_V2:
			/* response as result of close stream */
			goto done;
		default:
			dev_err(ac->dev, "command[0x%x] not expecting rsp\n",
				result->opcode);
			break;
		}

		ac->result = *result;
		wake_up(&ac->cmd_wait);

		q6asm_report_event(ac, client_event, hdr->token, data->payload);

		ret = 0;
		goto done;

	case ASM_SESSION_CMDRSP_GET_MTMX_PARAMS: {
		const struct {
			u32 status;
			struct asm_param_header param;
			struct asm_session_time time;
		} __packed *reply = data->payload;
		u64 time;

		if (data->payload_size < (int)sizeof(*reply) ||
		    reply->param.module != ASM_MTMX_MODULE_AVSYNC ||
		    reply->param.param != ASM_MTMX_PARAM_SESSION_TIME)
			goto done;

		time = (u64)reply->time.time_msw << 32 | reply->time.time_lsw;
		WRITE_ONCE(ac->session_time, max_t(s64, 0, time));
		ac->result.status = reply->status;
		ac->result.opcode = ASM_SESSION_CMD_GET_MTMX_PARAMS;
		wake_up(&ac->cmd_wait);
		goto done;
	}

	case ASM_DATA_EVENT_WRITE_DONE_V2:
		client_event = ASM_CLIENT_EVENT_DATA_WRITE_DONE;
		if (ac->io_mode & ASM_SYNC_IO_MODE) {
			phys_addr_t phys;
			int token = hdr->token & ASM_WRITE_TOKEN_MASK;

			guard(spinlock_irqsave)(&ac->lock);

			port =  &ac->port[SNDRV_PCM_STREAM_PLAYBACK];

			if (!port->buf) {
				ret = 0;
				goto done;
			}

			phys = port->buf[token].phys;

			if (lower_32_bits(phys) != result->opcode ||
			    upper_32_bits(phys) != result->status) {
				dev_err(ac->dev, "Expected addr %pa\n",
					&port->buf[token].phys);
				ret = -EINVAL;
				goto done;
			}
			atomic_set(&port->hw_ptr, token + 1);
		}
		break;
	case ASM_DATA_EVENT_READ_DONE_V2:
		client_event = ASM_CLIENT_EVENT_DATA_READ_DONE;
		if (ac->io_mode & ASM_SYNC_IO_MODE) {
			const struct q6asm_read_done *done = data->payload;
			phys_addr_t phys;

			guard(spinlock_irqsave)(&ac->lock);
			port =  &ac->port[SNDRV_PCM_STREAM_CAPTURE];
			if (!port->buf) {
				ret = 0;
				goto done;
			}
			if (data->payload_size < (int)sizeof(*done) || hdr->token >= port->num_periods) {
				ret = -EPROTO;
				goto done;
			}

			phys = port->buf[hdr->token].phys;
			atomic_set(&port->hw_ptr, hdr->token + 1);

			if (upper_32_bits(phys) != done->buf_addr_msw ||
			    lower_32_bits(phys) != done->buf_addr_lsw) {
				dev_err(ac->dev, "Expected addr %pa %08x-%08x\n",
					&port->buf[hdr->token].phys,
					done->buf_addr_lsw,
					done->buf_addr_msw);
				ret = -EINVAL;
				goto done;
			}
		}

		break;
	case ASM_DATA_EVENT_RENDERED_EOS:
		client_event = ASM_CLIENT_EVENT_CMD_EOS_DONE;
		break;
	}

	q6asm_report_event(ac, client_event, hdr->token, data->payload);

done:
	kref_put(&ac->refcount, q6asm_audio_client_release);
	return ret;
}

static bool q6asm_memory_response(struct audio_client *ac,
				  const struct apr_resp_pkt *data, unsigned int dir)
{
	struct q6asm_memory_reply *reply = &ac->memory_reply;
	struct audio_port_data *port = &ac->port[dir];
	const u8 *payload;
	u32 status, handle;
	bool notify = false;

	guard(spinlock_irqsave)(&ac->lock);
	if (!reply->token || data->hdr.token != reply->token ||
	    completion_done(&reply->done))
		return false;

	switch (data->hdr.opcode) {
	case APR_BASIC_RSP_RESULT:
		if (data->payload_size < 2 * (int)sizeof(u32))
			break;
		payload = data->payload;
		if (get_unaligned_le32(payload) != reply->opcode)
			return false;

		status = get_unaligned_le32(payload + sizeof(u32));
		if (status == ADSP_EPENDING ||
		    (!status && reply->opcode == ASM_CMD_SHARED_MEM_MAP_REGIONS))
			return false;
		if (status == ADSP_EALREADY && reply->opcode == ASM_CMD_SHARED_MEM_MAP_REGIONS)
			reply->status = -EALREADY;
		else
			reply->status = status ? -EINVAL : 0;
		if (!status && reply->opcode == ASM_CMD_SHARED_MEM_UNMAP_REGIONS)
			port->mem_map_handle = 0;
		break;
	case ASM_CMDRSP_SHARED_MEM_MAP_REGIONS:
		if (reply->opcode != ASM_CMD_SHARED_MEM_MAP_REGIONS)
			return false;
		if (data->payload_size < (int)sizeof(handle))
			break;

		handle = get_unaligned_le32(data->payload);
		if (handle) {
			port->mem_map_handle = handle;
			reply->status = 0;
			notify = true;
		}
		break;
	case ASM_CMD_SHARED_MEM_UNMAP_REGIONS:
		if (reply->opcode != ASM_CMD_SHARED_MEM_UNMAP_REGIONS)
			return false;
		port->mem_map_handle = 0;
		reply->status = 0;
		notify = true;
		break;
	default:
		return false;
	}

	complete_all(&reply->done);
	return notify;
}

static int q6asm_srvc_callback(struct apr_device *adev,
			       const struct apr_resp_pkt *data)
{
	struct q6asm *q6asm = dev_get_drvdata(&adev->dev);
	const struct apr_hdr *hdr = &data->hdr;
	struct audio_client *ac;
	unsigned int dir;
	int session_id;

	session_id = (hdr->dest_port >> 8) & 0xFF;
	if (session_id)
		return q6asm_stream_callback(adev, data, session_id);
	if (data->payload_size < 0)
		return -EPROTO;

	session_id = FIELD_GET(ASM_MEMORY_TOKEN_SESSION, hdr->token);
	ac = q6asm_get_audio_client(q6asm, session_id);
	if (!ac)
		return 0;

	dir = FIELD_GET(ASM_MEMORY_TOKEN_DIRECTION, hdr->token);
	if (dir < ARRAY_SIZE(ac->port) && q6asm_memory_response(ac, data, dir))
		q6asm_report_event(ac, hdr->opcode, hdr->token,
				   data->payload_size ? data->payload : NULL);

	kref_put(&ac->refcount, q6asm_audio_client_release);

	return 0;
}

/**
 * q6asm_get_session_id() - get session id for audio client
 *
 * @c: audio client pointer
 *
 * Return: Will be an session id of the audio client.
 */
int q6asm_get_session_id(struct audio_client *c)
{
	return c->session;
}
EXPORT_SYMBOL_GPL(q6asm_get_session_id);

/**
 * q6asm_audio_client_alloc() - Allocate a new audio client
 *
 * @dev: Pointer to asm child device.
 * @cb: event callback.
 * @priv: private data associated with this client.
 * @preferred_id: zero-based preferred session id
 * @perf_mode: performace mode for this client
 *
 * Return: Will be an error pointer on error or a valid audio client
 * on success.
 */
struct audio_client *q6asm_audio_client_alloc(struct device *dev, q6asm_cb cb,
					      void *priv, int preferred_id,
					      int perf_mode)
{
	struct q6asm *a = dev_get_drvdata(dev->parent);
	struct audio_client *ac;
	unsigned long flags;
	int id;

	if (preferred_id < 0 || preferred_id >= Q6ASM_NUM_FRONTENDS)
		return ERR_PTR(-EINVAL);
	if (READ_ONCE(a->offline))
		return ERR_PTR(-ENETRESET);

	ac = kzalloc_obj(*ac);
	if (!ac)
		return ERR_PTR(-ENOMEM);

	ac->cb = cb;
	ac->dev = dev;
	ac->q6asm = a;
	ac->priv = priv;
	ac->io_mode = ASM_SYNC_IO_MODE;
	ac->perf_mode = perf_mode;
	ac->adev = a->adev;
	kref_init(&ac->refcount);

	init_waitqueue_head(&ac->cmd_wait);
	init_completion(&ac->memory_reply.done);
	mutex_init(&ac->cmd_lock);
	mutex_init(&ac->callback_lock);
	spin_lock_init(&ac->lock);

	spin_lock_irqsave(&a->slock, flags);
	id = preferred_id + 1;
	if (id > MAX_SESSIONS || a->session[id]) {
		for (id = 1; id <= MAX_SESSIONS; id++)
			if (!a->session[id])
				break;
	}
	if (id <= MAX_SESSIONS) {
		ac->session = id;
		a->session[id] = ac;
	}
	spin_unlock_irqrestore(&a->slock, flags);

	if (id > MAX_SESSIONS) {
		kfree(ac);
		return ERR_PTR(-EBUSY);
	}

	return ac;
}
EXPORT_SYMBOL_GPL(q6asm_audio_client_alloc);

static int q6asm_ac_send_cmd_locked(struct audio_client *ac, struct apr_pkt *pkt)
{
	struct apr_hdr *hdr = &pkt->hdr;
	int rc;

	lockdep_assert_held(&ac->cmd_lock);
	if (READ_ONCE(ac->offline) || READ_ONCE(ac->q6asm->offline))
		return -ENETRESET;
	ac->result.opcode = 0;
	ac->result.status = 0;

	rc = apr_send_pkt(ac->adev, pkt);
	if (rc < 0)
		return rc;

	rc = wait_event_timeout(ac->cmd_wait,
				(ac->result.opcode == hdr->opcode) ||
				READ_ONCE(ac->offline) ||
				READ_ONCE(ac->q6asm->offline), 5 * HZ);
	if (READ_ONCE(ac->offline) || READ_ONCE(ac->q6asm->offline))
		return -ENETRESET;
	if (!rc) {
		dev_err(ac->dev, "CMD %x timeout\n", hdr->opcode);
		return -ETIMEDOUT;
	}

	if (ac->result.status > 0) {
		dev_err(ac->dev, "DSP returned error[%x]\n",
			ac->result.status);
		return -EINVAL;
	}

	return 0;
}

static int q6asm_ac_send_cmd_sync(struct audio_client *ac, struct apr_pkt *pkt)
{
	guard(mutex)(&ac->cmd_lock);
	return q6asm_ac_send_cmd_locked(ac, pkt);
}

int q6asm_get_session_time(struct audio_client *ac, u32 stream_id, u64 *time)
{
	struct {
		struct apr_hdr hdr;
		u32 addr_lsw;
		u32 addr_msw;
		u32 map_handle;
		u32 direction;
		u32 module;
		u32 param;
		u32 max_size;
	} __packed pkt = {
		.module = ASM_MTMX_MODULE_AVSYNC,
		.param = ASM_MTMX_PARAM_SESSION_TIME,
		.max_size = sizeof(struct asm_param_header) + sizeof(struct asm_session_time),
	};
	int ret;

	q6asm_add_hdr(ac, &pkt.hdr, sizeof(pkt), true, stream_id);
	pkt.hdr.opcode = ASM_SESSION_CMD_GET_MTMX_PARAMS;

	guard(mutex)(&ac->cmd_lock);
	ret = q6asm_ac_send_cmd_locked(ac, (struct apr_pkt *)&pkt);
	if (!ret)
		*time = READ_ONCE(ac->session_time);
	return ret;
}
EXPORT_SYMBOL_GPL(q6asm_get_session_time);

int q6asm_set_playback_gain(struct audio_client *ac, u32 stream_id, u32 channels,
			  u16 left, u16 right)
{
	struct {
		struct apr_hdr hdr;
		u32 addr_lsw;
		u32 addr_msw;
		u32 map_handle;
		u32 payload_size;
		struct asm_param_header param;
		union {
			struct {
				u16 gain;
				u16 reserved;
			} master;
			struct {
				u32 num_channels;
				struct {
					u8 channel;
					u8 reserved[3];
					u32 gain;
				} data[PCM_MAX_NUM_CHANNEL];
			} gain;
		};
	} __packed pkt = {
		.param.module = ASM_MODULE_VOLUME,
	};
	size_t size;

	if (channels > 2) {
		pkt.param.param = ASM_PARAM_MASTER_GAIN;
		pkt.param.size = sizeof(pkt.master);
		pkt.master.gain = (left + right) / 2;
	} else {
		pkt.param.param = ASM_PARAM_CHANNEL_GAIN;
		pkt.param.size = sizeof(pkt.gain);
		pkt.gain.num_channels = 3;
		pkt.gain.data[0].channel = PCM_CHANNEL_FL;
		pkt.gain.data[0].gain = (u32)left << 15;
		pkt.gain.data[1].channel = PCM_CHANNEL_FR;
		pkt.gain.data[1].gain = (u32)right << 15;
		pkt.gain.data[2].channel = PCM_CHANNEL_FC;
		pkt.gain.data[2].gain = (u32)left << 15;
	}

	pkt.payload_size = sizeof(pkt.param) + pkt.param.size;
	size = offsetof(typeof(pkt), param) + pkt.payload_size;
	q6asm_add_hdr(ac, &pkt.hdr, size, true, stream_id);
	pkt.hdr.opcode = ASM_STREAM_CMD_SET_PP_PARAMS;
	return q6asm_ac_send_cmd_sync(ac, (struct apr_pkt *)&pkt);
}
EXPORT_SYMBOL_GPL(q6asm_set_playback_gain);

static u32 q6asm_pcm_format_id(bool pcm_v4)
{
	return pcm_v4 ? ASM_MEDIA_FMT_MULTI_CHANNEL_PCM_V4 :
			    ASM_MEDIA_FMT_MULTI_CHANNEL_PCM_V2;
}

static size_t q6asm_pcm_format_size(bool pcm_v4)
{
	return pcm_v4 ? sizeof(struct asm_pcm_format) :
			    offsetof(struct asm_pcm_format, endianness);
}

#ifdef CONFIG_SND_SOC_QDSP6_NOIRQ_PCM
int q6asm_open_shared(struct audio_client *ac, u32 stream_id, unsigned int dir,
		      const struct q6asm_shared_io *cfg,
		      enum q6asm_memory_map_state *state)
{
	struct asm_stream_cmd_open_shared_io open = {
		.endpoint_type = ASM_END_POINT_DEVICE_MATRIX,
		.sample_bits = cfg->sample_bits,
		.topology = ASM_NULL_POPP_TOPOLOGY,
		.format = ASM_MEDIA_FMT_MULTI_CHANNEL_PCM_V3,
		.position_addr_lo = lower_32_bits(cfg->position.addr),
		.position_addr_hi = upper_32_bits(cfg->position.addr),
		.position_pool = ADSP_MEMORY_MAP_SHMEM8_4K_POOL,
		.position_regions = 1,
		.ring_addr_lo = lower_32_bits(cfg->ring.addr),
		.ring_addr_hi = upper_32_bits(cfg->ring.addr),
		.ring_bytes = cfg->ring_bytes,
		.ring_pool = ADSP_MEMORY_MAP_SHMEM8_4K_POOL,
		.ring_regions = 1,
		.channels = cfg->channels,
		.pcm_bits = cfg->sample_bits,
		.rate = cfg->rate,
		.is_signed = 1,
		.word_bits = cfg->word_bits,
		.position = {
			.shm_addr_lsw = lower_32_bits(cfg->position.addr),
			.shm_addr_msw = upper_32_bits(cfg->position.addr),
			.mem_size_bytes = cfg->position.size,
		},
		.ring = {
			.shm_addr_lsw = lower_32_bits(cfg->ring.addr),
			.shm_addr_msw = upper_32_bits(cfg->ring.addr),
			.mem_size_bytes = cfg->ring.size,
		},
	};
	int ret;

	if (dir >= ARRAY_SIZE(ac->port) || !cfg->ring_bytes ||
	    cfg->ring_bytes > cfg->ring.size || !cfg->ring.lease || !cfg->position.lease)
		return -EINVAL;

	ret = q6dsp_map_channels(open.channel_mapping, cfg->channels);
	if (ret)
		return ret;

	q6asm_add_hdr(ac, &open.hdr, sizeof(open), true, stream_id);
	if (dir == SNDRV_PCM_STREAM_PLAYBACK) {
		open.hdr.opcode = ASM_STREAM_CMD_OPEN_PULL_MODE_WRITE;
		open.mode_flags = ASM_ULTRA_LOW_LATENCY_PULL_MODE;
	} else {
		open.hdr.opcode = ASM_STREAM_CMD_OPEN_PUSH_MODE_READ;
		open.mode_flags = ASM_LOW_LATENCY_TX_SESSION;
	}

	return q6asm_send_memory_command(ac, (struct apr_pkt *)&open, dir, state, cfg);
}

int q6asm_shared_cmd(struct audio_client *ac, u32 stream_id, unsigned int dir,
		     enum q6asm_shared_command cmd, const struct q6asm_shared_io *cfg)
{
	struct {
		struct apr_hdr hdr;
		struct asm_session_cmd_run_v2 run;
	} __packed packet = {};
	size_t size = sizeof(packet.hdr);

	switch (cmd) {
	case Q6ASM_SHARED_RUN:
		packet.hdr.opcode = ASM_SESSION_CMD_RUN_V2;
		size = sizeof(packet);
		break;
	case Q6ASM_SHARED_PAUSE:
		packet.hdr.opcode = ASM_SESSION_CMD_PAUSE;
		break;
	case Q6ASM_SHARED_FLUSH:
		packet.hdr.opcode = ASM_STREAM_CMD_FLUSH;
		break;
	case Q6ASM_SHARED_CLOSE:
		packet.hdr.opcode = ASM_STREAM_CMD_CLOSE;
		break;
	default:
		return -EINVAL;
	}

	q6asm_add_hdr(ac, &packet.hdr, size, true, stream_id);

	return q6asm_send_memory_command(ac, (struct apr_pkt *)&packet, dir, NULL, cfg);
}
#endif

/**
 * q6asm_open_write() - Open audio client for writing
 * @ac: audio client pointer
 * @stream_id: stream id of q6asm session
 * @format: audio sample format
 * @codec_profile: compressed format profile
 * @bits_per_sample: bits per sample
 * @is_gapless: flag to indicate if this is a gapless stream
 * @pcm_v4: use the V4 format for packed 24-bit or 32-bit PCM
 *
 * Return: Will be an negative value on error or zero on success
 */
int q6asm_open_write(struct audio_client *ac, u32 stream_id,
		     u32 format, u32 codec_profile,
		     u16 bits_per_sample, bool is_gapless, bool pcm_v4)
{
	struct {
		struct apr_hdr hdr;
		struct asm_stream_cmd_open_write_v3 open;
	} __packed pkt = {};
	int rc;

	q6asm_add_hdr(ac, &pkt.hdr, sizeof(pkt), true, stream_id);

	pkt.hdr.opcode = ASM_STREAM_CMD_OPEN_WRITE_V3;
	pkt.open.mode_flags = 0x00;
	if (ac->perf_mode == LOW_LATENCY_PCM_MODE)
		pkt.open.mode_flags |= ASM_LOW_LATENCY_RX_SESSION;
	else if (ac->perf_mode == ULTRA_LOW_LATENCY_PCM_MODE)
		pkt.open.mode_flags |= ASM_ULTRA_LOW_LATENCY_RX_SESSION;
	if (is_gapless)
		pkt.open.mode_flags |= BIT(ASM_SHIFT_GAPLESS_MODE_FLAG);

	/* source endpoint : matrix */
	pkt.open.sink_endpointype = ASM_END_POINT_DEVICE_MATRIX;
	pkt.open.bits_per_sample = bits_per_sample;
	pkt.open.postprocopo_id = ASM_NULL_POPP_TOPOLOGY;
	if (format != FORMAT_LINEAR_PCM && oneplus_sm8150_machine())
		pkt.open.postprocopo_id = ASM_DEFAULT_POPP_TOPOLOGY;

	switch (format) {
	case SND_AUDIOCODEC_MP3:
		pkt.open.dec_fmt_id = ASM_MEDIA_FMT_MP3;
		break;
	case SND_AUDIOCODEC_AAC:
		pkt.open.dec_fmt_id = ASM_MEDIA_FMT_AAC;
		break;
	case SND_AUDIOCODEC_VORBIS:
		pkt.open.dec_fmt_id = ASM_MEDIA_FMT_VORBIS;
		break;
	case SND_AUDIOCODEC_PCM:
	case FORMAT_LINEAR_PCM:
		pkt.open.dec_fmt_id = q6asm_pcm_format_id(pcm_v4);
		break;
	case SND_AUDIOCODEC_FLAC:
		pkt.open.dec_fmt_id = ASM_MEDIA_FMT_FLAC;
		break;
	case SND_AUDIOCODEC_WMA:
		switch (codec_profile) {
		case SND_AUDIOPROFILE_WMA9:
			pkt.open.dec_fmt_id = ASM_MEDIA_FMT_WMA_V9;
			break;
		case SND_AUDIOPROFILE_WMA10:
		case SND_AUDIOPROFILE_WMA9_PRO:
		case SND_AUDIOPROFILE_WMA9_LOSSLESS:
		case SND_AUDIOPROFILE_WMA10_LOSSLESS:
			pkt.open.dec_fmt_id = ASM_MEDIA_FMT_WMA_V10;
			break;
		default:
			dev_err(ac->dev, "Invalid codec profile 0x%x\n",
				codec_profile);
			return -EINVAL;
		}
		break;
	case SND_AUDIOCODEC_ALAC:
		pkt.open.dec_fmt_id = ASM_MEDIA_FMT_ALAC;
		break;
	case SND_AUDIOCODEC_APE:
		pkt.open.dec_fmt_id = ASM_MEDIA_FMT_APE;
		break;
	default:
		dev_err(ac->dev, "Invalid format 0x%x\n", format);
		return -EINVAL;
	}

	rc = q6asm_ac_send_cmd_sync(ac, (struct apr_pkt *)&pkt);
	if (rc < 0)
		return rc;

	ac->io_mode |= ASM_TUN_WRITE_IO_MODE;

	return rc;
}
EXPORT_SYMBOL_GPL(q6asm_open_write);

static int __q6asm_run(struct audio_client *ac, uint32_t stream_id,
		       uint32_t flags, uint32_t msw_ts, uint32_t lsw_ts,
		       bool wait)
{
	struct {
		struct apr_hdr hdr;
		struct asm_session_cmd_run_v2 run;
	} __packed pkt = {};
	int rc;

	q6asm_add_hdr(ac, &pkt.hdr, sizeof(pkt), true, stream_id);

	pkt.hdr.opcode = ASM_SESSION_CMD_RUN_V2;
	pkt.run.flags = flags;
	pkt.run.time_lsw = lsw_ts;
	pkt.run.time_msw = msw_ts;
	if (wait) {
		rc = q6asm_ac_send_cmd_sync(ac, (struct apr_pkt *)&pkt);
	} else {
		rc = apr_send_pkt(ac->adev, (struct apr_pkt *)&pkt);
		if (rc == sizeof(pkt))
			rc = 0;
	}

	return rc;
}

/**
 * q6asm_run() - start the audio client
 *
 * @ac: audio client pointer
 * @stream_id: stream id of q6asm session
 * @flags: flags associated with write
 * @msw_ts: timestamp msw
 * @lsw_ts: timestamp lsw
 *
 * Return: Will be an negative value on error or zero on success
 */
int q6asm_run(struct audio_client *ac, uint32_t stream_id, uint32_t flags,
	      uint32_t msw_ts, uint32_t lsw_ts)
{
	return __q6asm_run(ac, stream_id, flags, msw_ts, lsw_ts, true);
}
EXPORT_SYMBOL_GPL(q6asm_run);

/**
 * q6asm_run_nowait() - start the audio client withou blocking
 *
 * @ac: audio client pointer
 * @stream_id: stream id
 * @flags: flags associated with write
 * @msw_ts: timestamp msw
 * @lsw_ts: timestamp lsw
 *
 * Return: Will be an negative value on error or zero on success
 */
int q6asm_run_nowait(struct audio_client *ac, uint32_t stream_id,
		     uint32_t flags, uint32_t msw_ts, uint32_t lsw_ts)
{
	return __q6asm_run(ac, stream_id, flags, msw_ts, lsw_ts, false);
}
EXPORT_SYMBOL_GPL(q6asm_run_nowait);

/**
 * q6asm_media_format_block_multi_ch_pcm() - setup pcm configuration
 *
 * @ac: audio client pointer
 * @stream_id: stream id
 * @rate: audio sample rate
 * @channels: number of audio channels.
 * @channel_map: channel map pointer
 * @bits_per_sample: bits per sample
 * @pcm_v4: use the V4 format for packed 24-bit or 32-bit PCM
 *
 * Return: Will be an negative value on error or zero on success
 */
int q6asm_media_format_block_multi_ch_pcm(struct audio_client *ac,
					  u32 stream_id,
					  u32 rate, u32 channels,
					  const u8 channel_map[PCM_MAX_NUM_CHANNEL],
					  u16 bits_per_sample, bool pcm_v4)
{
	struct {
		struct apr_hdr hdr;
		struct asm_multi_channel_pcm_fmt_blk fmt;
	} __packed pkt = {};
	size_t pcm_size = q6asm_pcm_format_size(pcm_v4);
	int pkt_size = APR_HDR_SIZE + sizeof(pkt.fmt.fmt_blk) + pcm_size;
	u8 *channel_mapping = pkt.fmt.pcm.channel_mapping;

	q6asm_add_hdr(ac, &pkt.hdr, pkt_size, true, stream_id);

	pkt.hdr.opcode = ASM_DATA_CMD_MEDIA_FMT_UPDATE_V2;
	pkt.fmt.fmt_blk.fmt_blk_size = pcm_size;
	pkt.fmt.pcm.num_channels = channels;
	pkt.fmt.pcm.bits_per_sample = bits_per_sample;
	pkt.fmt.pcm.sample_rate = rate;
	pkt.fmt.pcm.is_signed = 1;
	if (pcm_v4)
		pkt.fmt.pcm.sample_word_size = bits_per_sample;

	if (channel_map) {
		memcpy(channel_mapping, channel_map, PCM_MAX_NUM_CHANNEL);
	} else {
		if (q6dsp_map_channels(channel_mapping, channels)) {
			dev_err(ac->dev, " map channels failed %d\n", channels);
			return -EINVAL;
		}
	}

	return q6asm_ac_send_cmd_sync(ac, (struct apr_pkt *)&pkt);
}
EXPORT_SYMBOL_GPL(q6asm_media_format_block_multi_ch_pcm);

int q6asm_media_format_block_compr(struct audio_client *ac, u32 stream_id,
				   const struct snd_codec *codec)
{
	struct {
		struct apr_hdr hdr;
		struct asm_data_cmd_media_fmt_update_v2 fmt;
		union {
			struct asm_aac_format aac;
			u32 vorbis;
		};
	} __packed pkt = {};
	int size;

	switch (codec->id) {
	case SND_AUDIOCODEC_AAC:
		switch (codec->format) {
		case SND_AUDIOSTREAMFORMAT_MP2ADTS:
		case SND_AUDIOSTREAMFORMAT_MP4ADTS:
			pkt.aac.format = ASM_AAC_ADTS;
			break;
		case SND_AUDIOSTREAMFORMAT_MP4LATM:
			pkt.aac.format = ASM_AAC_LATM;
			break;
		default:
			pkt.aac.format = ASM_AAC_RAW;
			break;
		}
		pkt.aac.audio_object_type = ASM_AAC_AOT_HE_V2;
		pkt.aac.channels = codec->ch_in;
		pkt.aac.rate = codec->sample_rate;
		pkt.fmt.fmt_blk_size = sizeof(pkt.aac);
		break;
	case SND_AUDIOCODEC_VORBIS:
		if (codec->format > 1)
			return -EINVAL;
		pkt.vorbis = codec->format;
		pkt.fmt.fmt_blk_size = sizeof(pkt.vorbis);
		break;
	default:
		return -EINVAL;
	}

	size = APR_HDR_SIZE + sizeof(pkt.fmt) + pkt.fmt.fmt_blk_size;
	q6asm_add_hdr(ac, &pkt.hdr, size, true, stream_id);
	pkt.hdr.opcode = ASM_DATA_CMD_MEDIA_FMT_UPDATE_V2;
	return q6asm_ac_send_cmd_sync(ac, (struct apr_pkt *)&pkt);
}
EXPORT_SYMBOL_GPL(q6asm_media_format_block_compr);

int q6asm_stream_media_format_block_flac(struct audio_client *ac,
					 uint32_t stream_id,
					 struct q6asm_flac_cfg *cfg)
{
	struct {
		struct apr_hdr hdr;
		struct asm_flac_fmt_blk_v2 fmt;
	} __packed pkt = {};

	q6asm_add_hdr(ac, &pkt.hdr, sizeof(pkt), true, stream_id);

	pkt.hdr.opcode = ASM_DATA_CMD_MEDIA_FMT_UPDATE_V2;
	pkt.fmt.fmt_blk.fmt_blk_size = sizeof(pkt.fmt) - sizeof(pkt.fmt.fmt_blk);
	pkt.fmt.is_stream_info_present = cfg->stream_info_present;
	pkt.fmt.num_channels = cfg->ch_cfg;
	pkt.fmt.min_blk_size = cfg->min_blk_size;
	pkt.fmt.max_blk_size = cfg->max_blk_size;
	pkt.fmt.sample_rate = cfg->sample_rate;
	pkt.fmt.min_frame_size = cfg->min_frame_size;
	pkt.fmt.max_frame_size = cfg->max_frame_size;
	pkt.fmt.sample_size = cfg->sample_size;

	return q6asm_ac_send_cmd_sync(ac, (struct apr_pkt *)&pkt);
}
EXPORT_SYMBOL_GPL(q6asm_stream_media_format_block_flac);

int q6asm_stream_media_format_block_wma_v9(struct audio_client *ac,
					   uint32_t stream_id,
					   struct q6asm_wma_cfg *cfg)
{
	struct {
		struct apr_hdr hdr;
		struct asm_wmastdv9_fmt_blk_v2 fmt;
	} __packed pkt = {};

	q6asm_add_hdr(ac, &pkt.hdr, sizeof(pkt), true, stream_id);

	pkt.hdr.opcode = ASM_DATA_CMD_MEDIA_FMT_UPDATE_V2;
	pkt.fmt.fmt_blk.fmt_blk_size = sizeof(pkt.fmt) - sizeof(pkt.fmt.fmt_blk);
	pkt.fmt.fmtag = cfg->fmtag;
	pkt.fmt.num_channels = cfg->num_channels;
	pkt.fmt.sample_rate = cfg->sample_rate;
	pkt.fmt.bytes_per_sec = cfg->bytes_per_sec;
	pkt.fmt.blk_align = cfg->block_align;
	pkt.fmt.bits_per_sample = cfg->bits_per_sample;
	pkt.fmt.channel_mask = cfg->channel_mask;
	pkt.fmt.enc_options = cfg->enc_options;
	pkt.fmt.reserved = 0;

	return q6asm_ac_send_cmd_sync(ac, (struct apr_pkt *)&pkt);
}
EXPORT_SYMBOL_GPL(q6asm_stream_media_format_block_wma_v9);

int q6asm_stream_media_format_block_wma_v10(struct audio_client *ac,
					    uint32_t stream_id,
					    struct q6asm_wma_cfg *cfg)
{
	struct {
		struct apr_hdr hdr;
		struct asm_wmaprov10_fmt_blk_v2 fmt;
	} __packed pkt = {};

	q6asm_add_hdr(ac, &pkt.hdr, sizeof(pkt), true, stream_id);

	pkt.hdr.opcode = ASM_DATA_CMD_MEDIA_FMT_UPDATE_V2;
	pkt.fmt.fmt_blk.fmt_blk_size = sizeof(pkt.fmt) - sizeof(pkt.fmt.fmt_blk);
	pkt.fmt.fmtag = cfg->fmtag;
	pkt.fmt.num_channels = cfg->num_channels;
	pkt.fmt.sample_rate = cfg->sample_rate;
	pkt.fmt.bytes_per_sec = cfg->bytes_per_sec;
	pkt.fmt.blk_align = cfg->block_align;
	pkt.fmt.bits_per_sample = cfg->bits_per_sample;
	pkt.fmt.channel_mask = cfg->channel_mask;
	pkt.fmt.enc_options = cfg->enc_options;
	pkt.fmt.advanced_enc_options1 = cfg->adv_enc_options;
	pkt.fmt.advanced_enc_options2 = cfg->adv_enc_options2;

	return q6asm_ac_send_cmd_sync(ac, (struct apr_pkt *)&pkt);
}
EXPORT_SYMBOL_GPL(q6asm_stream_media_format_block_wma_v10);

int q6asm_stream_media_format_block_alac(struct audio_client *ac,
					 uint32_t stream_id,
					 struct q6asm_alac_cfg *cfg)
{
	struct {
		struct apr_hdr hdr;
		struct asm_alac_fmt_blk_v2 fmt;
	} __packed pkt = {};

	q6asm_add_hdr(ac, &pkt.hdr, sizeof(pkt), true, stream_id);

	pkt.hdr.opcode = ASM_DATA_CMD_MEDIA_FMT_UPDATE_V2;
	pkt.fmt.fmt_blk.fmt_blk_size = sizeof(pkt.fmt) - sizeof(pkt.fmt.fmt_blk);

	pkt.fmt.frame_length = cfg->frame_length;
	pkt.fmt.compatible_version = cfg->compatible_version;
	pkt.fmt.bit_depth = cfg->bit_depth;
	pkt.fmt.num_channels = cfg->num_channels;
	pkt.fmt.max_run = cfg->max_run;
	pkt.fmt.max_frame_bytes = cfg->max_frame_bytes;
	pkt.fmt.avg_bit_rate = cfg->avg_bit_rate;
	pkt.fmt.sample_rate = cfg->sample_rate;
	pkt.fmt.channel_layout_tag = cfg->channel_layout_tag;
	pkt.fmt.pb = cfg->pb;
	pkt.fmt.mb = cfg->mb;
	pkt.fmt.kb = cfg->kb;

	return q6asm_ac_send_cmd_sync(ac, (struct apr_pkt *)&pkt);
}
EXPORT_SYMBOL_GPL(q6asm_stream_media_format_block_alac);

int q6asm_stream_media_format_block_ape(struct audio_client *ac,
					uint32_t stream_id,
					struct q6asm_ape_cfg *cfg)
{
	struct {
		struct apr_hdr hdr;
		struct asm_ape_fmt_blk_v2 fmt;
	} __packed pkt = {};

	q6asm_add_hdr(ac, &pkt.hdr, sizeof(pkt), true, stream_id);

	pkt.hdr.opcode = ASM_DATA_CMD_MEDIA_FMT_UPDATE_V2;
	pkt.fmt.fmt_blk.fmt_blk_size = sizeof(pkt.fmt) - sizeof(pkt.fmt.fmt_blk);

	pkt.fmt.compatible_version = cfg->compatible_version;
	pkt.fmt.compression_level = cfg->compression_level;
	pkt.fmt.format_flags = cfg->format_flags;
	pkt.fmt.blocks_per_frame = cfg->blocks_per_frame;
	pkt.fmt.final_frame_blocks = cfg->final_frame_blocks;
	pkt.fmt.total_frames = cfg->total_frames;
	pkt.fmt.bits_per_sample = cfg->bits_per_sample;
	pkt.fmt.num_channels = cfg->num_channels;
	pkt.fmt.sample_rate = cfg->sample_rate;
	pkt.fmt.seek_table_present = cfg->seek_table_present;

	return q6asm_ac_send_cmd_sync(ac, (struct apr_pkt *)&pkt);
}
EXPORT_SYMBOL_GPL(q6asm_stream_media_format_block_ape);

static int q6asm_stream_remove_silence(struct audio_client *ac, uint32_t stream_id,
				       uint32_t cmd,
				       uint32_t num_samples)
{
	struct {
		struct apr_hdr hdr;
		uint32_t samples;
	} __packed pkt = {};
	int rc;

	q6asm_add_hdr(ac, &pkt.hdr, sizeof(pkt), true, stream_id);

	pkt.hdr.opcode = cmd;
	pkt.samples = num_samples;
	rc = apr_send_pkt(ac->adev, (struct apr_pkt *)&pkt);
	if (rc == sizeof(pkt))
		rc = 0;

	return rc;
}

int q6asm_stream_remove_initial_silence(struct audio_client *ac,
					uint32_t stream_id,
					uint32_t initial_samples)
{
	return q6asm_stream_remove_silence(ac, stream_id,
					   ASM_DATA_CMD_REMOVE_INITIAL_SILENCE,
					   initial_samples);
}
EXPORT_SYMBOL_GPL(q6asm_stream_remove_initial_silence);

int q6asm_stream_remove_trailing_silence(struct audio_client *ac, uint32_t stream_id,
					 uint32_t trailing_samples)
{
	return q6asm_stream_remove_silence(ac, stream_id,
				   ASM_DATA_CMD_REMOVE_TRAILING_SILENCE,
				   trailing_samples);
}
EXPORT_SYMBOL_GPL(q6asm_stream_remove_trailing_silence);

/**
 * q6asm_enc_cfg_blk_pcm_format_support() - setup pcm configuration for capture
 *
 * @ac: audio client pointer
 * @stream_id: stream id
 * @rate: audio sample rate
 * @channels: number of audio channels.
 * @bits_per_sample: bits per sample
 * @word_size: PCM v4 container width in bits, or zero for v2
 *
 * Return: Will be an negative value on error or zero on success
 */
int q6asm_enc_cfg_blk_pcm_format_support(struct audio_client *ac,
					 u32 stream_id, u32 rate,
					 u32 channels,
					 u16 bits_per_sample, u16 word_size)
{
	struct {
		struct apr_hdr hdr;
		struct asm_multi_channel_pcm_enc_cfg enc_cfg;
	} __packed pkt = {};
	u32 frames_per_buf = 0;
	size_t pcm_size = q6asm_pcm_format_size(word_size != 0);
	int pkt_size = APR_HDR_SIZE + sizeof(pkt.enc_cfg.encdec) +
		       sizeof(pkt.enc_cfg.encblk) + pcm_size;

	q6asm_add_hdr(ac, &pkt.hdr, pkt_size, true, stream_id);

	pkt.hdr.opcode = ASM_STREAM_CMD_SET_ENCDEC_PARAM;
	pkt.enc_cfg.encdec.param_id = ASM_PARAM_ID_ENCDEC_ENC_CFG_BLK_V2;
	pkt.enc_cfg.encdec.param_size = sizeof(pkt.enc_cfg.encblk) + pcm_size;
	pkt.enc_cfg.encblk.frames_per_buf = frames_per_buf;
	pkt.enc_cfg.encblk.enc_cfg_blk_size = pkt.enc_cfg.encdec.param_size -
					sizeof(struct asm_enc_cfg_blk_param_v2);

	pkt.enc_cfg.pcm.num_channels = channels;
	pkt.enc_cfg.pcm.bits_per_sample = bits_per_sample;
	pkt.enc_cfg.pcm.sample_rate = rate;
	pkt.enc_cfg.pcm.is_signed = 1;
	pkt.enc_cfg.pcm.sample_word_size = word_size;

	if (q6dsp_map_channels(pkt.enc_cfg.pcm.channel_mapping, channels))
		return -EINVAL;

	return q6asm_ac_send_cmd_sync(ac, (struct apr_pkt *)&pkt);
}
EXPORT_SYMBOL_GPL(q6asm_enc_cfg_blk_pcm_format_support);


/**
 * q6asm_read() - read data of period size from audio client
 *
 * @ac: audio client pointer
 * @stream_id: stream id
 *
 * Return: Will be an negative value on error or zero on success
 */
int q6asm_read(struct audio_client *ac, uint32_t stream_id)
{
	struct {
		struct apr_hdr hdr;
		struct asm_data_cmd_read_v2 read;
	} __packed pkt = {};
	struct audio_port_data *port;
	struct audio_buffer *ab;
	unsigned long flags;
	int rc;

	spin_lock_irqsave(&ac->lock, flags);
	port = &ac->port[SNDRV_PCM_STREAM_CAPTURE];
	if (!port->buf || !port->mem_map_handle) {
		spin_unlock_irqrestore(&ac->lock, flags);
		return -ESHUTDOWN;
	}
	q6asm_add_hdr(ac, &pkt.hdr, sizeof(pkt), false, stream_id);
	ab = &port->buf[port->dsp_buf];
	pkt.hdr.opcode = ASM_DATA_CMD_READ_V2;
	pkt.read.buf_addr_lsw = lower_32_bits(ab->phys);
	pkt.read.buf_addr_msw = upper_32_bits(ab->phys);
	pkt.read.mem_map_handle = port->mem_map_handle;

	pkt.read.buf_size = ab->size;
	pkt.read.seq_id = port->dsp_buf;
	pkt.hdr.token = port->dsp_buf;

	port->dsp_buf++;

	if (port->dsp_buf >= port->num_periods)
		port->dsp_buf = 0;

	spin_unlock_irqrestore(&ac->lock, flags);
	rc = apr_send_pkt(ac->adev, (struct apr_pkt *)&pkt);
	if (rc == sizeof(pkt))
		rc = 0;
	else
		pr_err("read op[0x%x]rc[%d]\n", pkt.hdr.opcode, rc);

	return rc;
}
EXPORT_SYMBOL_GPL(q6asm_read);

static int __q6asm_open_read(struct audio_client *ac, u32 stream_id,
			     u32 format, u16 bits_per_sample,
			     bool pcm_v4)
{
	struct {
		struct apr_hdr hdr;
		struct asm_stream_cmd_open_read_v3 open;
	} __packed pkt = {};

	q6asm_add_hdr(ac, &pkt.hdr, sizeof(pkt), true, stream_id);
	pkt.hdr.opcode = ASM_STREAM_CMD_OPEN_READ_V3;
	/* Stream prio : High, provide meta info with encoded frames */
	pkt.open.src_endpointype = ASM_END_POINT_DEVICE_MATRIX;

	pkt.open.preprocopo_id = ASM_STREAM_POSTPROC_TOPO_ID_NONE;
	pkt.open.bits_per_sample = bits_per_sample;
	if (ac->perf_mode == LOW_LATENCY_PCM_MODE)
		pkt.open.mode_flags = ASM_LOW_LATENCY_TX_SESSION;

	switch (format) {
	case FORMAT_LINEAR_PCM:
		pkt.open.mode_flags |= 0x00;
		pkt.open.enc_cfg_id = q6asm_pcm_format_id(pcm_v4);
		break;
	default:
		pr_err("Invalid format[%d]\n", format);
	}

	return q6asm_ac_send_cmd_sync(ac, (struct apr_pkt *)&pkt);
}

/**
 * q6asm_open_read() - Open audio client for reading
 *
 * @ac: audio client pointer
 * @stream_id: stream id
 * @format: audio sample format
 * @bits_per_sample: bits per sample
 * @pcm_v4: use the V4 format for packed 24-bit or 32-bit PCM
 *
 * Return: Will be an negative value on error or zero on success
 */
int q6asm_open_read(struct audio_client *ac, u32 stream_id,
		    u32 format, u16 bits_per_sample, bool pcm_v4)
{
	return __q6asm_open_read(ac, stream_id, format, bits_per_sample, pcm_v4);
}
EXPORT_SYMBOL_GPL(q6asm_open_read);

/**
 * q6asm_write_async() - non blocking write
 *
 * @ac: audio client pointer
 * @stream_id: stream id
 * @len: length in bytes
 * @msw_ts: timestamp msw
 * @lsw_ts: timestamp lsw
 * @wflags: flags associated with write
 *
 * Return: Will be an negative value on error or zero on success
 */
int q6asm_write_async(struct audio_client *ac, uint32_t stream_id, uint32_t len,
		      uint32_t msw_ts, uint32_t lsw_ts, uint32_t wflags)
{
	struct {
		struct apr_hdr hdr;
		struct asm_data_cmd_write_v2 write;
	} __packed pkt = {};
	struct audio_port_data *port;
	struct audio_buffer *ab;
	unsigned long flags;
	int rc;

	if (READ_ONCE(ac->offline) || READ_ONCE(ac->q6asm->offline))
		return -ESHUTDOWN;
	spin_lock_irqsave(&ac->lock, flags);
	port = &ac->port[SNDRV_PCM_STREAM_PLAYBACK];
	if (!port->buf || !port->mem_map_handle) {
		spin_unlock_irqrestore(&ac->lock, flags);
		return -ESHUTDOWN;
	}
	q6asm_add_hdr(ac, &pkt.hdr, sizeof(pkt), false, stream_id);

	ab = &port->buf[port->dsp_buf];
	pkt.hdr.token = port->dsp_buf | (len << ASM_WRITE_TOKEN_LEN_SHIFT);
	pkt.hdr.opcode = ASM_DATA_CMD_WRITE_V2;
	pkt.write.buf_addr_lsw = lower_32_bits(ab->phys);
	pkt.write.buf_addr_msw = upper_32_bits(ab->phys);
	pkt.write.buf_size = len;
	pkt.write.seq_id = port->dsp_buf;
	pkt.write.timestamp_lsw = lsw_ts;
	pkt.write.timestamp_msw = msw_ts;
	pkt.write.mem_map_handle =
	    ac->port[SNDRV_PCM_STREAM_PLAYBACK].mem_map_handle;

	pkt.write.flags = wflags;

	port->dsp_buf++;

	if (port->dsp_buf >= port->num_periods)
		port->dsp_buf = 0;

	spin_unlock_irqrestore(&ac->lock, flags);
	rc = apr_send_pkt(ac->adev, (struct apr_pkt *)&pkt);
	if (rc == sizeof(pkt))
		rc = 0;

	return rc;
}
EXPORT_SYMBOL_GPL(q6asm_write_async);

static void q6asm_reset_buf_state(struct audio_client *ac)
{
	struct audio_port_data *port;

	guard(spinlock_irqsave)(&ac->lock);
	port = &ac->port[SNDRV_PCM_STREAM_PLAYBACK];
	port->dsp_buf = 0;
	port = &ac->port[SNDRV_PCM_STREAM_CAPTURE];
	port->dsp_buf = 0;
}

static int __q6asm_cmd(struct audio_client *ac, uint32_t stream_id, int cmd,
		       bool wait)
{
	struct apr_pkt pkt;
	int rc;

	q6asm_add_hdr(ac, &pkt.hdr, APR_HDR_SIZE, true, stream_id);

	switch (cmd) {
	case CMD_PAUSE:
		pkt.hdr.opcode = ASM_SESSION_CMD_PAUSE;
		break;
	case CMD_SUSPEND:
		pkt.hdr.opcode = ASM_SESSION_CMD_SUSPEND;
		break;
	case CMD_FLUSH:
		pkt.hdr.opcode = ASM_STREAM_CMD_FLUSH;
		break;
	case CMD_OUT_FLUSH:
		pkt.hdr.opcode = ASM_STREAM_CMD_FLUSH_READBUFS;
		break;
	case CMD_EOS:
		pkt.hdr.opcode = ASM_DATA_CMD_EOS;
		break;
	case CMD_CLOSE:
		pkt.hdr.opcode = ASM_STREAM_CMD_CLOSE;
		break;
	default:
		return -EINVAL;
	}

	if (wait)
		rc = q6asm_ac_send_cmd_sync(ac, &pkt);
	else
		return apr_send_pkt(ac->adev, &pkt);

	if (rc < 0)
		return rc;

	if (cmd == CMD_FLUSH)
		q6asm_reset_buf_state(ac);

	return 0;
}

/**
 * q6asm_cmd() - run cmd on audio client
 *
 * @ac: audio client pointer
 * @stream_id: stream id
 * @cmd: command to run on audio client.
 *
 * Return: Will be an negative value on error or zero on success
 */
int q6asm_cmd(struct audio_client *ac, uint32_t stream_id, int cmd)
{
	return __q6asm_cmd(ac, stream_id, cmd, true);
}
EXPORT_SYMBOL_GPL(q6asm_cmd);

/**
 * q6asm_cmd_nowait() - non blocking, run cmd on audio client
 *
 * @ac: audio client pointer
 * @stream_id: stream id
 * @cmd: command to run on audio client.
 *
 * Return: Will be an negative value on error or zero on success
 */
int q6asm_cmd_nowait(struct audio_client *ac, uint32_t stream_id, int cmd)
{
	return __q6asm_cmd(ac, stream_id, cmd, false);
}
EXPORT_SYMBOL_GPL(q6asm_cmd_nowait);

static int q6asm_probe(struct apr_device *adev)
{
	struct device *dev = &adev->dev;
	struct q6asm *q6asm;

	q6asm = devm_kzalloc(dev, sizeof(*q6asm), GFP_KERNEL);
	if (!q6asm)
		return -ENOMEM;

	q6core_get_svc_api_info(adev->svc_id, &q6asm->ainfo);

	q6asm->dev = dev;
	q6asm->adev = adev;
	spin_lock_init(&q6asm->slock);
	dev_set_drvdata(dev, q6asm);

	return devm_of_platform_populate(dev);
}

#ifdef CONFIG_OF
static const struct of_device_id q6asm_device_id[]  = {
	{ .compatible = "qcom,q6asm" },
	{ .compatible = "" },
};
MODULE_DEVICE_TABLE(of, q6asm_device_id);
#endif

static void q6asm_ssr_down(struct apr_device *adev)
{
	struct q6asm *a = dev_get_drvdata(&adev->dev);
	unsigned long flags, cflags;
	int i;

	WRITE_ONCE(a->offline, true);
	spin_lock_irqsave(&a->slock, flags);
	for (i = 1; i <= MAX_SESSIONS; i++) {
		struct audio_client *ac = a->session[i];

		if (!ac)
			continue;
		WRITE_ONCE(ac->offline, true);
		wake_up_all(&ac->cmd_wait);
		spin_lock_irqsave(&ac->lock, cflags);
		if (ac->memory_reply.token) {
			ac->memory_reply.status = -ENETRESET;
			complete_all(&ac->memory_reply.done);
		}
		spin_unlock_irqrestore(&ac->lock, cflags);
	}
	spin_unlock_irqrestore(&a->slock, flags);
}

static void q6asm_ssr_up(struct apr_device *adev)
{
	struct q6asm *a = dev_get_drvdata(&adev->dev);

	WRITE_ONCE(a->offline, false);
	q6core_get_svc_api_info(adev->svc_id, &a->ainfo);
}

static struct apr_driver qcom_q6asm_driver = {
	.probe = q6asm_probe,
	.ssr_down = q6asm_ssr_down,
	.ssr_up = q6asm_ssr_up,
	.callback = q6asm_srvc_callback,
	.driver = {
		.name = "qcom-q6asm",
		.of_match_table = of_match_ptr(q6asm_device_id),
	},
};

module_apr_driver(qcom_q6asm_driver);
MODULE_DESCRIPTION("Q6 Audio Stream Manager driver");
MODULE_LICENSE("GPL v2");
