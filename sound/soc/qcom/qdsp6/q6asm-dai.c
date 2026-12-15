// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2011-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2018, Linaro Limited

#include <dt-bindings/sound/qcom,q6asm.h>
#include <linux/init.h>
#include <linux/err.h>
#include <linux/dma-buf.h>
#include <linux/dma-heap.h>
#include <linux/file.h>
#include <linux/math64.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/oneplus/guacamole.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/time64.h>
#include <sound/control.h>
#include <sound/hwdep.h>
#include <sound/soc.h>
#include <sound/soc-dpcm.h>
#include <sound/soc-dapm.h>
#include <sound/pcm.h>
#include <linux/spinlock.h>
#include <sound/compress_driver.h>
#include <asm/div64.h>
#include <asm/dma.h>
#include <linux/dma-mapping.h>
#include <sound/pcm_params.h>
#include "q6asm.h"
#include "q6routing.h"
#include "q6dsp-dma.h"
#include "q6dsp-errno.h"
#include "q6dsp-lpass-ports.h"

#define DRV_NAME	"q6asm-fe-dai"

#define PLAYBACK_MIN_NUM_PERIODS    2
#define PLAYBACK_MAX_NUM_PERIODS   8
#define PLAYBACK_MAX_PERIOD_SIZE    65536
#define PLAYBACK_MIN_PERIOD_SIZE    128
#define CAPTURE_MIN_NUM_PERIODS     2
#define CAPTURE_MAX_NUM_PERIODS     8
#define CAPTURE_MAX_PERIOD_SIZE     4096
#define CAPTURE_MIN_PERIOD_SIZE     320
#define SID_MASK_DEFAULT	0xF

#define LEGACY_APP_CTL_VALUES	128
#define LEGACY_APP_CAL_RATE	48000

struct q6asm_app_stream {
	struct q6routing_app_config backends[Q6ROUTING_LEGACY_BACKENDS];
	unsigned int latest;
};

struct q6asm_legacy_app {
	struct mutex lock; /* Protects the mixer values and the PCM route snapshot. */
	struct q6asm_app_stream streams[SNDRV_PCM_STREAM_LAST + 1][Q6ASM_NUM_FRONTENDS];
};

/* Default values used if user space does not set */
#define COMPR_PLAYBACK_MIN_FRAGMENT_SIZE (8 * 1024)
#define COMPR_PLAYBACK_MAX_FRAGMENT_SIZE (128 * 1024)
#define COMPR_PLAYBACK_MIN_NUM_FRAGMENTS (4)
#define COMPR_PLAYBACK_MAX_NUM_FRAGMENTS (16 * 4)
#define Q6ASM_COMPR_UNITY_GAIN	0x2000

#define ALAC_CH_LAYOUT_MONO   ((101 << 16) | 1)
#define ALAC_CH_LAYOUT_STEREO ((101 << 16) | 2)

enum stream_state {
	Q6ASM_STREAM_IDLE = 0,
	Q6ASM_STREAM_STOPPED,
	Q6ASM_STREAM_RUNNING,
};

struct q6asm_noirq_buffer {
	struct dma_buf *dmabuf;
	struct iosys_map map;
};

struct q6asm_noirq_position {
	__le32 sequence;
	__le32 index;
	__le32 timestamp_lo;
	__le32 timestamp_hi;
};

struct q6asm_noirq {
	struct q6asm_noirq_buffer ring;
	struct q6asm_noirq_buffer position;
	struct q6asm_shared_io cfg;
	struct snd_dma_buffer pcm;
	enum q6asm_memory_map_state state;
	struct mutex lock; /* Serializes mmap and FD export with DMA teardown. */
	snd_pcm_uframes_t last_position;
	bool mmap_done;
	bool routed;
};

struct q6asm_compr_fragment {
	u32 size;
	u32 offset;
};

struct q6asm_compr_capture {
	u32 head;
	u32 tail;
	u16 frame_bytes;
	bool queued;
	struct q6asm_compr_fragment fragments[];
};

struct q6asm_dai_rtd {
	struct snd_pcm_substream *substream;
	struct snd_compr_stream *cstream;
	struct snd_codec codec;
	struct snd_codec next_codec;
	struct snd_dma_buffer dma_buffer;
	struct q6dsp_dma_lease *dma_lease;
	enum q6asm_memory_map_state dma_state;
	struct device *pcm_dma_dev;
	struct q6asm_noirq *noirq;
	struct q6asm_compr_capture *capture;
	bool pcm_stopping;
	bool pcm_needs_reopen;
	spinlock_t lock;
	phys_addr_t phys;
	unsigned int pcm_size;
	unsigned int pcm_count;
	unsigned int periods;
	uint64_t bytes_sent;
	uint64_t bytes_received;
	uint64_t copied_total;
	u64 skipped_bytes;
	u64 rendered_frames;
	uint16_t bits_per_sample;
	snd_pcm_uframes_t queue_ptr;
	uint16_t source; /* Encoding source bit mask */
	struct audio_client *audio_client;
	uint32_t next_track_stream_id;
	bool next_track;
	bool next_codec_valid;
	bool gapless;
	bool compr_started;
	bool eos_queued;
	bool initial_silence_pending;
	uint32_t stream_id;
	uint16_t session_id;
	int fe_id;
	int perf_mode;
	enum stream_state state;
	uint32_t initial_samples_drop;
	uint32_t trailing_samples_drop;
	bool notify_on_drain;
};

struct q6asm_dai_data {
	struct device *dma_dev;
	struct q6asm_legacy_app *legacy_app;
	struct q6asm_legacy_offload {
		struct mutex lock; /* Protects volume and the active decoder. */
		struct q6asm_dai_rtd *stream;
		u16 gain[2];
	} offload[Q6ASM_NUM_FRONTENDS];
	bool offload_gapless;
	struct snd_soc_dai_driver *dais;
	int num_dais;
	long long int sid;
};

#define Q6ASM_PCM_FORMATS (SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE | \
			   SNDRV_PCM_FMTBIT_S24_3LE)
#define Q6ASM_HIFI_RATES (SNDRV_PCM_RATE_8000_192000 & ~SNDRV_PCM_RATE_64000)

static const struct snd_pcm_hardware q6asm_dai_hardware_capture = {
	.info =                 (SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_BATCH |
				SNDRV_PCM_INFO_BLOCK_TRANSFER |
				SNDRV_PCM_INFO_NO_REWINDS | SNDRV_PCM_INFO_SYNC_APPLPTR |
				SNDRV_PCM_INFO_MMAP_VALID |
				SNDRV_PCM_INFO_INTERLEAVED |
				SNDRV_PCM_INFO_PAUSE | SNDRV_PCM_INFO_RESUME),
	.formats =              Q6ASM_PCM_FORMATS,
	.rates =                SNDRV_PCM_RATE_8000_48000,
	.rate_min =             8000,
	.rate_max =             48000,
	.channels_min =         1,
	.channels_max =         4,
	.buffer_bytes_max =     CAPTURE_MAX_NUM_PERIODS *
				CAPTURE_MAX_PERIOD_SIZE,
	.period_bytes_min =	CAPTURE_MIN_PERIOD_SIZE,
	.period_bytes_max =     CAPTURE_MAX_PERIOD_SIZE,
	.periods_min =          CAPTURE_MIN_NUM_PERIODS,
	.periods_max =          CAPTURE_MAX_NUM_PERIODS,
	.fifo_size =            0,
};

static const struct snd_pcm_hardware q6asm_dai_hardware_playback = {
	.info =                 (SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_BATCH |
				SNDRV_PCM_INFO_BLOCK_TRANSFER |
				SNDRV_PCM_INFO_MMAP_VALID |
				SNDRV_PCM_INFO_NO_REWINDS | SNDRV_PCM_INFO_SYNC_APPLPTR |
				SNDRV_PCM_INFO_INTERLEAVED |
				SNDRV_PCM_INFO_PAUSE | SNDRV_PCM_INFO_RESUME),
	.formats =              Q6ASM_PCM_FORMATS,
	.rates =                SNDRV_PCM_RATE_8000_192000,
	.rate_min =             8000,
	.rate_max =             192000,
	.channels_min =         1,
	.channels_max =         8,
	.buffer_bytes_max =     (PLAYBACK_MAX_NUM_PERIODS *
				PLAYBACK_MAX_PERIOD_SIZE),
	.period_bytes_min =	PLAYBACK_MIN_PERIOD_SIZE,
	.period_bytes_max =     PLAYBACK_MAX_PERIOD_SIZE,
	.periods_min =          PLAYBACK_MIN_NUM_PERIODS,
	.periods_max =          PLAYBACK_MAX_NUM_PERIODS,
	.fifo_size =            0,
};

#define Q6ASM_FEDAI_DRIVER(num) [MSM_FRONTEND_DAI_MULTIMEDIA##num] = { \
		.playback = {						\
			.stream_name = "MultiMedia"#num" Playback",	\
			.rates = (SNDRV_PCM_RATE_8000_48000 |		\
				  SNDRV_PCM_RATE_12000 |		\
				  SNDRV_PCM_RATE_24000 |		\
				  SNDRV_PCM_RATE_88200 |		\
				  SNDRV_PCM_RATE_96000 |		\
				  SNDRV_PCM_RATE_176400 |		\
				  SNDRV_PCM_RATE_192000),		\
			.formats = Q6ASM_PCM_FORMATS,	\
			.channels_min = 1,				\
			.channels_max = 8,				\
			.rate_min =     8000,				\
			.rate_max =	192000,				\
		},							\
		.capture = {						\
			.stream_name = "MultiMedia"#num" Capture",	\
			.rates = (SNDRV_PCM_RATE_8000_48000 |		\
				  SNDRV_PCM_RATE_12000 |		\
				  SNDRV_PCM_RATE_24000),		\
			.formats = Q6ASM_PCM_FORMATS,		\
			.channels_min = 1,				\
			.channels_max = 4,				\
			.rate_min =     8000,				\
			.rate_max =	48000,				\
		},							\
		.name = "MultiMedia"#num,				\
		.id = MSM_FRONTEND_DAI_MULTIMEDIA##num,			\
	}

static const struct snd_compr_codec_caps q6asm_compr_caps = {
	.codec = SND_AUDIOCODEC_MP3,
	.num_descriptors = 1,
	.descriptor[0].max_ch = 2,
	.descriptor[0].sample_rates = {	8000, 11025, 12000, 16000, 22050,
					24000, 32000, 44100, 48000, 88200,
					96000, 176400, 192000 },
	.descriptor[0].num_sample_rates = 13,
	.descriptor[0].bit_rate[0] = 320,
	.descriptor[0].bit_rate[1] = 128,
	.descriptor[0].num_bitrates = 2,
	.descriptor[0].profiles = 0,
	.descriptor[0].modes = SND_AUDIOCHANMODE_MP3_STEREO,
	.descriptor[0].formats = 0,
};

static const u32 q6asm_compr_codecs[] = {
	SND_AUDIOCODEC_MP3, SND_AUDIOCODEC_AAC, SND_AUDIOCODEC_FLAC,
	SND_AUDIOCODEC_WMA, SND_AUDIOCODEC_ALAC, SND_AUDIOCODEC_APE,
	SND_AUDIOCODEC_VORBIS, SND_AUDIOCODEC_PCM,
};

static void event_handler(uint32_t opcode, uint32_t token,
			  void *payload, void *priv)
{
	struct q6asm_dai_rtd *prtd = priv;
	struct snd_pcm_substream *substream = prtd->substream;

	if (READ_ONCE(prtd->pcm_stopping))
		return;

	switch (opcode) {
	case ASM_CLIENT_EVENT_CMD_RUN_DONE:
		break;
	case ASM_CLIENT_EVENT_CMD_EOS_DONE:
		break;
	case ASM_CLIENT_EVENT_DATA_WRITE_DONE:
		snd_pcm_period_elapsed(substream);
		break;
	case ASM_CLIENT_EVENT_DATA_READ_DONE:
		snd_pcm_period_elapsed(substream);
		if (prtd->state == Q6ASM_STREAM_RUNNING)
			q6asm_read(prtd->audio_client, prtd->stream_id);

		break;
	default:
		break;
	}
}

static int q6asm_dai_pcm_unmap(struct q6asm_dai_rtd *prtd, unsigned int dir)
{
	int ret;

	if (prtd->dma_state != Q6ASM_MEMORY_MAPPED)
		return 0;

	ret = q6asm_unmap_memory_regions(dir, prtd->audio_client);
	if (ret)
		return ret;

	q6dsp_dma_release_lease(prtd->dma_lease, NULL);
	prtd->dma_lease = NULL;
	prtd->dma_state = Q6ASM_MEMORY_UNMAPPED;

	return 0;
}

static int q6asm_dai_pcm_stop(struct q6asm_dai_rtd *prtd, unsigned int dir)
{
	int ret = 0, err;

	WRITE_ONCE(prtd->pcm_stopping, true);
	q6asm_audio_client_sync(prtd->audio_client);
	if (prtd->state == Q6ASM_STREAM_RUNNING) {
		prtd->state = Q6ASM_STREAM_STOPPED;
		ret = q6asm_cmd(prtd->audio_client, prtd->stream_id, CMD_CLOSE);
		q6routing_stream_close(prtd->fe_id, prtd->session_id, dir);
	}

	err = q6asm_dai_pcm_unmap(prtd, dir);
	return ret ?: err;
}

static void q6asm_noirq_free_region(struct q6asm_noirq_buffer *buffer,
				    struct q6asm_shared_region *region, bool retire)
{
	if (!buffer->dmabuf)
		return;

	dma_buf_vunmap_unlocked(buffer->dmabuf, &buffer->map);
	q6dsp_dma_release_buffer(region->lease, retire);
	dma_buf_put(buffer->dmabuf);
	buffer->dmabuf = NULL;
	region->lease = NULL;
}

static int q6asm_noirq_free(struct q6asm_dai_rtd *prtd)
{
	struct q6asm_noirq *noirq = prtd->noirq;
	unsigned int dir = prtd->substream->stream;
	int ret = 0;

	guard(mutex)(&noirq->lock);
	if (noirq->state != Q6ASM_MEMORY_UNMAPPED)
		ret = q6asm_shared_cmd(prtd->audio_client, prtd->stream_id, dir,
				       Q6ASM_SHARED_CLOSE, &noirq->cfg);
	if (noirq->routed) {
		q6routing_stream_close(prtd->fe_id, prtd->session_id, dir);
		noirq->routed = false;
	}
	q6asm_noirq_free_region(&noirq->ring, &noirq->cfg.ring, ret);
	q6asm_noirq_free_region(&noirq->position, &noirq->cfg.position, ret);
	noirq->mmap_done = false;
	noirq->state = Q6ASM_MEMORY_UNMAPPED;
	prtd->pcm_needs_reopen |= !!ret;
	snd_pcm_set_runtime_buffer(prtd->substream, NULL);

	return ret;
}

static int q6asm_dai_pcm_hw_free(struct snd_soc_component *component,
				 struct snd_pcm_substream *substream)
{
	struct q6asm_dai_rtd *prtd = substream->runtime->private_data;
	struct snd_dma_buffer backing;
	int ret, err;

	if (IS_ENABLED(CONFIG_SND_SOC_QDSP6_NOIRQ_PCM) && prtd && prtd->noirq)
		return q6asm_noirq_free(prtd);

	if (!prtd || !prtd->pcm_dma_dev)
		return 0;

	ret = q6asm_dai_pcm_stop(prtd, substream->stream);
	if (!prtd->dma_lease) {
		snd_pcm_lib_free_pages(substream);
		return ret;
	}

	err = snd_pcm_lib_detach_pages(substream, &backing);
	if (err)
		return err;
	q6dsp_dma_release_lease(prtd->dma_lease, &backing);
	prtd->dma_lease = NULL;
	prtd->dma_state = Q6ASM_MEMORY_UNMAPPED;
	/*
	 * The unresolved map still belongs to this ASM client. A fresh
	 * client must be opened before the substream can use another buffer.
	 */
	prtd->pcm_needs_reopen = true;

	return ret;
}

static int q6asm_route_stream(struct q6asm_legacy_app *legacy,
			      const struct q6asm_dai_rtd *prtd, int dir)
{
	struct snd_soc_pcm_runtime *fe;
	const struct q6routing_app_config *configs = NULL;
	struct mutex *lock = NULL;
	int fe_id = prtd->fe_id;

	if (legacy) {
		if (dir < 0 || dir > SNDRV_PCM_STREAM_LAST ||
		    fe_id < 0 || fe_id >= Q6ASM_NUM_FRONTENDS)
			return -EINVAL;
		configs = legacy->streams[dir][fe_id].backends;
		lock = &legacy->lock;
	}

	if (prtd->substream)
		fe = snd_soc_substream_to_rtd(prtd->substream);
	else
		fe = prtd->cstream->private_data;

	return q6routing_stream_open(fe, fe_id, prtd->perf_mode,
				     prtd->session_id, dir, configs, lock);
}

static int q6asm_noirq_alloc_region(struct dma_heap *heap, struct device *dev, size_t bytes,
				    struct q6asm_noirq_buffer *buffer,
				    struct q6asm_shared_region *region)
{
	struct dma_buf *dmabuf;
	int ret;

	dmabuf = dma_heap_buffer_alloc(heap, PAGE_ALIGN(bytes), O_RDWR, 0);
	if (IS_ERR(dmabuf))
		return PTR_ERR(dmabuf);

	ret = dma_buf_vmap_unlocked(dmabuf, &buffer->map);
	if (ret)
		goto put_buffer;

	region->lease = q6dsp_dma_import_buffer(dev, dmabuf, &region->addr);
	if (IS_ERR(region->lease)) {
		ret = PTR_ERR(region->lease);
		goto unmap_buffer;
	}

	buffer->dmabuf = dmabuf;
	region->size = dmabuf->size;
	memset(buffer->map.vaddr, 0, dmabuf->size);

	return 0;

unmap_buffer:
	dma_buf_vunmap_unlocked(dmabuf, &buffer->map);
put_buffer:
	dma_buf_put(dmabuf);
	return ret;
}

static int q6asm_noirq_hw_params(struct q6asm_dai_rtd *prtd,
				 struct q6asm_dai_data *pdata,
				 struct snd_pcm_hw_params *params)
{
	struct q6asm_noirq *noirq = prtd->noirq;
	struct q6asm_shared_io *cfg = &noirq->cfg;
	unsigned int dir = prtd->substream->stream;
	struct dma_heap *heap;
	int ret;

	if (prtd->pcm_needs_reopen)
		return -EPIPE;
	if (noirq->ring.dmabuf) {
		ret = q6asm_noirq_free(prtd);
		if (ret)
			return ret;
	}

	heap = dma_heap_find("system-uncached");
	if (!heap)
		return -ENODEV;

	cfg->ring_bytes = params_buffer_bytes(params);
	cfg->rate = params_rate(params);
	cfg->channels = params_channels(params);
	cfg->sample_bits = snd_pcm_format_width(params_format(params));
	cfg->word_bits = snd_pcm_format_physical_width(params_format(params));

	ret = q6asm_noirq_alloc_region(heap, pdata->dma_dev, cfg->ring_bytes,
				       &noirq->ring, &cfg->ring);
	if (!ret)
		ret = q6asm_noirq_alloc_region(heap, pdata->dma_dev,
					       sizeof(struct q6asm_noirq_position),
					       &noirq->position, &cfg->position);
	dma_heap_put(heap);
	if (ret)
		goto free_buffers;

	dma_wmb();
	ret = q6asm_open_shared(prtd->audio_client, prtd->stream_id, dir, cfg, &noirq->state);
	if (ret)
		goto free_buffers;

	ret = q6asm_route_stream(pdata->legacy_app, prtd, dir);
	if (ret)
		goto free_buffers;
	noirq->routed = true;

	noirq->pcm.area = noirq->ring.map.vaddr;
	noirq->pcm.bytes = cfg->ring_bytes;
	noirq->last_position = 0;
	snd_pcm_set_runtime_buffer(prtd->substream, &noirq->pcm);

	return 0;

free_buffers:
	q6asm_noirq_free(prtd);
	return ret;
}

static snd_pcm_uframes_t q6asm_noirq_pointer(struct q6asm_noirq *noirq,
					     struct snd_pcm_runtime *runtime)
{
	const struct q6asm_noirq_position *position = noirq->position.map.vaddr;
	u32 sequence, index;
	int i;

	for (i = 0; position && i < 4; i++) {
		sequence = le32_to_cpu(READ_ONCE(position->sequence));
		if (!sequence)
			continue;
		dma_rmb();
		index = le32_to_cpu(READ_ONCE(position->index));
		dma_rmb();
		if (sequence == le32_to_cpu(READ_ONCE(position->sequence)) &&
		    index < noirq->cfg.ring_bytes) {
			noirq->last_position = rounddown(bytes_to_frames(runtime, index),
							 runtime->period_size);
			break;
		}
	}

	return noirq->last_position;
}

static int q6asm_noirq_trigger(struct q6asm_dai_rtd *prtd, int cmd)
{
	struct q6asm_noirq *noirq = prtd->noirq;
	struct audio_client *ac = prtd->audio_client;
	unsigned int dir = prtd->substream->stream;
	int ret;

	if (noirq->state != Q6ASM_MEMORY_MAPPED)
		return -EPIPE;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		dma_wmb();
		return q6asm_shared_cmd(ac, prtd->stream_id, dir, Q6ASM_SHARED_RUN, &noirq->cfg);
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		return q6asm_shared_cmd(ac, prtd->stream_id, dir, Q6ASM_SHARED_PAUSE, &noirq->cfg);
	case SNDRV_PCM_TRIGGER_STOP:
		ret = q6asm_shared_cmd(ac, prtd->stream_id, dir, Q6ASM_SHARED_PAUSE, &noirq->cfg);
		if (ret)
			return ret;
		ret = q6asm_shared_cmd(ac, prtd->stream_id, dir, Q6ASM_SHARED_FLUSH, &noirq->cfg);
		if (ret)
			return ret;
		memset(noirq->ring.map.vaddr, 0, noirq->cfg.ring_bytes);
		noirq->last_position = 0;
		return 0;
	default:
		return -EINVAL;
	}
}

static int q6asm_dai_prepare(struct snd_soc_component *component,
			     struct snd_pcm_substream *substream)
{
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct q6asm_dai_rtd *prtd = runtime->private_data;
	struct q6asm_dai_data *pdata;
	struct device *dev = component->dev;
	bool pcm_v4 = runtime->format == SNDRV_PCM_FORMAT_S24_3LE ||
		      runtime->format == SNDRV_PCM_FORMAT_S32_LE;
	int ret, i;

	pdata = snd_soc_component_get_drvdata(component);
	if (!pdata)
		return -EINVAL;

	if (!prtd || !prtd->audio_client) {
		dev_err(dev, "%s: private data null or audio client freed\n",
			__func__);
		return -EINVAL;
	}

	if (IS_ENABLED(CONFIG_SND_SOC_QDSP6_NOIRQ_PCM) && prtd->noirq)
		return prtd->noirq->state == Q6ASM_MEMORY_MAPPED ? 0 : -EPIPE;

	prtd->pcm_count = snd_pcm_lib_period_bytes(substream);
	/* rate and channels are sent to audio driver */
	if (prtd->pcm_dma_dev) {
		if (prtd->pcm_needs_reopen || !runtime->dma_area)
			return -EPIPE;
		if (prtd->dma_state == Q6ASM_MEMORY_UNCONFIRMED)
			return -EBUSY;

		ret = q6asm_dai_pcm_stop(prtd, substream->stream);
		if (ret)
			return ret;
	} else if (prtd->state == Q6ASM_STREAM_RUNNING) {
		/* clear the previous setup if any  */
		ret = q6asm_cmd(prtd->audio_client, prtd->stream_id, CMD_CLOSE);
		if (ret < 0) {
			dev_err(dev, "Failed to close q6asm stream %d\n", prtd->stream_id);
			return ret;
		}

		ret = q6asm_unmap_memory_regions(substream->stream, prtd->audio_client);
		if (ret < 0) {
			dev_err(dev, "Failed to unmap memory regions for q6asm stream %d\n",
				prtd->stream_id);
			return ret;
		}

		q6routing_stream_close(prtd->fe_id, prtd->session_id,
				       substream->stream);
		prtd->state = Q6ASM_STREAM_STOPPED;
	}

	/* ALSA resets appl_ptr for every prepare, including xrun recovery. */
	prtd->queue_ptr = 0;

	if (prtd->pcm_dma_dev) {
		struct q6dsp_dma_lease *lease = q6dsp_dma_begin_lease(prtd->pcm_dma_dev);

		if (IS_ERR(lease))
			return PTR_ERR(lease);
		prtd->dma_lease = lease;
		ret = q6asm_map_memory_regions_state(substream->stream, prtd->audio_client,
						     prtd->phys, prtd->pcm_count, prtd->periods,
						     &prtd->dma_state);
		if (prtd->dma_state == Q6ASM_MEMORY_UNMAPPED) {
			q6dsp_dma_release_lease(lease, NULL);
			prtd->dma_lease = NULL;
		}
	} else {
		ret = q6asm_map_memory_regions(substream->stream, prtd->audio_client,
					       prtd->phys, prtd->pcm_count, prtd->periods);
	}

	if (ret < 0) {
		dev_err(dev, "Audio Start: Buffer Mapping failed rc = %d\n", ret);
		return ret;
	}

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		ret = q6asm_open_write(prtd->audio_client, prtd->stream_id,
				       FORMAT_LINEAR_PCM,
				       0, prtd->bits_per_sample, false, pcm_v4);
	} else if (substream->stream == SNDRV_PCM_STREAM_CAPTURE) {
		ret = q6asm_open_read(prtd->audio_client, prtd->stream_id,
				      FORMAT_LINEAR_PCM,
				      prtd->bits_per_sample, pcm_v4);
	}

	if (ret < 0) {
		dev_err(dev, "%s: q6asm_open_write failed\n", __func__);
		goto open_err;
	}

	ret = q6asm_route_stream(pdata->legacy_app, prtd, substream->stream);
	if (ret) {
		dev_err(dev, "%s: stream reg failed ret:%d\n", __func__, ret);
		goto routing_err;
	}

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		ret = q6asm_media_format_block_multi_ch_pcm(
				prtd->audio_client, prtd->stream_id,
				runtime->rate, runtime->channels, NULL,
				prtd->bits_per_sample, pcm_v4);
	} else if (substream->stream == SNDRV_PCM_STREAM_CAPTURE) {
		ret = q6asm_enc_cfg_blk_pcm_format_support(prtd->audio_client,
							   prtd->stream_id,
							   runtime->rate,
							   runtime->channels,
							   prtd->bits_per_sample,
							   pcm_v4 ? prtd->bits_per_sample : 0);
	}
	if (ret < 0) {
		dev_info(dev, "%s: CMD Format block failed\n", __func__);
		goto format_err;
	}

	WRITE_ONCE(prtd->pcm_stopping, false);
	if (substream->stream == SNDRV_PCM_STREAM_CAPTURE) {
		for (i = 0; i < runtime->periods; i++) {
			ret = q6asm_read(prtd->audio_client, prtd->stream_id);
			if (ret < 0)
				goto format_err;
		}
	}
	prtd->state = Q6ASM_STREAM_RUNNING;
	return 0;

format_err:
	q6routing_stream_close(prtd->fe_id, prtd->session_id, substream->stream);
routing_err:
	q6asm_cmd(prtd->audio_client, prtd->stream_id,  CMD_CLOSE);
open_err:
	if (prtd->pcm_dma_dev) {
		WRITE_ONCE(prtd->pcm_stopping, true);
		q6asm_audio_client_sync(prtd->audio_client);
		q6asm_dai_pcm_unmap(prtd, substream->stream);
	} else {
		q6asm_unmap_memory_regions(substream->stream, prtd->audio_client);
	}

	return ret;
}

static int q6asm_dai_ack(struct snd_soc_component *component, struct snd_pcm_substream *substream)
{
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct q6asm_dai_rtd *prtd = runtime->private_data;
	int i, ret = 0, avail_periods;

	if (IS_ENABLED(CONFIG_SND_SOC_QDSP6_NOIRQ_PCM) && prtd->noirq)
		return 0;

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK && prtd->state == Q6ASM_STREAM_RUNNING) {
		avail_periods = (runtime->control->appl_ptr - prtd->queue_ptr)/runtime->period_size;
		for (i = 0; i < avail_periods; i++) {
			ret = q6asm_write_async(prtd->audio_client, prtd->stream_id,
					   prtd->pcm_count, 0, 0, 0);

			if (ret < 0) {
				dev_err(component->dev, "Error queuing playback buffer %d\n", ret);
				return ret;
			}
			prtd->queue_ptr += runtime->period_size;
		}
	}

	return ret;
}

static int q6asm_dai_trigger(struct snd_soc_component *component,
			     struct snd_pcm_substream *substream, int cmd)
{
	int ret = 0;
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct q6asm_dai_rtd *prtd = runtime->private_data;

	if (IS_ENABLED(CONFIG_SND_SOC_QDSP6_NOIRQ_PCM) && prtd->noirq)
		return q6asm_noirq_trigger(prtd, cmd);

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		ret = q6asm_run_nowait(prtd->audio_client, prtd->stream_id,
				       0, 0, 0);
		break;
	case SNDRV_PCM_TRIGGER_STOP:
		ret = q6asm_cmd_nowait(prtd->audio_client, prtd->stream_id,
				       CMD_EOS);
		break;
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		ret = q6asm_cmd_nowait(prtd->audio_client, prtd->stream_id,
				       CMD_PAUSE);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	return ret;
}

static int q6asm_dai_dma_address(const struct snd_soc_component *component,
				 const struct q6asm_dai_data *pdata,
				 const struct snd_dma_buffer *buffer,
				 phys_addr_t *addr)
{
	if (pdata->dma_dev != component->dev)
		return q6dsp_dma_encode_address(buffer->addr, buffer->bytes, addr);

	*addr = buffer->addr;
	if (pdata->sid >= 0)
		*addr |= pdata->sid << 32;

	return 0;
}

static bool q6asm_dai_is_noirq(const struct q6asm_dai_data *pdata, int fe_id)
{
	return pdata->legacy_app && (fe_id == MSM_FRONTEND_DAI_MULTIMEDIA8 ||
				     fe_id == MSM_FRONTEND_DAI_MULTIMEDIA16);
}

static int q6asm_dai_open(struct snd_soc_component *component,
			  struct snd_pcm_substream *substream)
{
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct snd_soc_pcm_runtime *soc_prtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(soc_prtd, 0);
	struct q6asm_dai_rtd *prtd;
	struct q6asm_dai_data *pdata;
	struct device *dev = component->dev;
	unsigned int period_param = SNDRV_PCM_HW_PARAM_PERIOD_SIZE;
	unsigned int buffer_param = SNDRV_PCM_HW_PARAM_BUFFER_SIZE;
	unsigned long alignment = 480;
	int ret = 0;
	int stream_id;
	bool noirq;

	stream_id = cpu_dai->driver->id;

	pdata = snd_soc_component_get_drvdata(component);
	if (!pdata) {
		dev_err(dev, "Drv data not found ..\n");
		return -EINVAL;
	}

	noirq = q6asm_dai_is_noirq(pdata, stream_id);
	if (noirq && (!IS_ENABLED(CONFIG_SND_SOC_QDSP6_NOIRQ_PCM) || pdata->dma_dev == dev))
		return -ENODEV;

	prtd = kzalloc_obj(*prtd);
	if (prtd == NULL)
		return -ENOMEM;

	if (pdata->dma_dev != dev) {
		prtd->pcm_dma_dev = pdata->dma_dev;
	} else {
		ret = q6asm_dai_dma_address(component, pdata, &substream->dma_buffer,
					    &prtd->phys);
		if (ret) {
			kfree(prtd);
			return ret;
		}
	}

	prtd->substream = substream;
	prtd->fe_id = stream_id;
	prtd->perf_mode = LEGACY_PCM_MODE;
	if (pdata->legacy_app) {
		period_param = SNDRV_PCM_HW_PARAM_PERIOD_BYTES;
		buffer_param = SNDRV_PCM_HW_PARAM_BUFFER_BYTES;
		alignment = 32;
	}
	if (noirq || (pdata->legacy_app &&
		      (stream_id == MSM_FRONTEND_DAI_MULTIMEDIA5 ||
		       stream_id == MSM_FRONTEND_DAI_MULTIMEDIA10)))
		prtd->perf_mode = LOW_LATENCY_PCM_MODE;
	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK &&
	    (noirq || (pdata->legacy_app && stream_id == MSM_FRONTEND_DAI_MULTIMEDIA3)))
		prtd->perf_mode = ULTRA_LOW_LATENCY_PCM_MODE;

	prtd->audio_client = q6asm_audio_client_alloc(dev,
				noirq ? NULL : (q6asm_cb)event_handler, prtd, stream_id,
				prtd->perf_mode);
	if (IS_ERR(prtd->audio_client)) {
		dev_info(dev, "%s: Could not allocate memory\n", __func__);
		ret = PTR_ERR(prtd->audio_client);
		kfree(prtd);
		return ret;
	}

	prtd->session_id = q6asm_get_session_id(prtd->audio_client);
	/* DSP expects stream id from 1 */
	prtd->stream_id = 1;

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
		runtime->hw = q6asm_dai_hardware_playback;
	else if (substream->stream == SNDRV_PCM_STREAM_CAPTURE)
		runtime->hw = q6asm_dai_hardware_capture;

	/* Ensure that buffer size is a multiple of period size */
	ret = snd_pcm_hw_constraint_integer(runtime,
					    SNDRV_PCM_HW_PARAM_PERIODS);
	if (ret < 0) {
		if (noirq)
			goto free_client;
		dev_info(dev, "snd_pcm_hw_constraint_integer failed\n");
	}

	if (!noirq && substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		ret = snd_pcm_hw_constraint_minmax(runtime,
			SNDRV_PCM_HW_PARAM_BUFFER_BYTES,
			PLAYBACK_MIN_NUM_PERIODS * PLAYBACK_MIN_PERIOD_SIZE,
			PLAYBACK_MAX_NUM_PERIODS * PLAYBACK_MAX_PERIOD_SIZE);
		if (ret < 0) {
			dev_err(dev, "constraint for buffer bytes min max ret = %d\n",
				ret);
		}
	}

	ret = snd_pcm_hw_constraint_step(runtime, 0, period_param, alignment);
	if (ret < 0) {
		if (noirq)
			goto free_client;
		dev_err(dev, "constraint for period bytes step ret = %d\n",
								ret);
	}
	ret = snd_pcm_hw_constraint_step(runtime, 0, buffer_param, alignment);
	if (ret < 0) {
		if (noirq)
			goto free_client;
		dev_err(dev, "constraint for buffer bytes step ret = %d\n",
								ret);
	}

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		snd_soc_set_runtime_hwparams(substream, &q6asm_dai_hardware_playback);
		runtime->dma_bytes = q6asm_dai_hardware_playback.buffer_bytes_max;
	} else {
		snd_soc_set_runtime_hwparams(substream, &q6asm_dai_hardware_capture);
		runtime->dma_bytes = q6asm_dai_hardware_capture.buffer_bytes_max;
	}

	if (pdata->legacy_app && stream_id == MSM_FRONTEND_DAI_MULTIMEDIA2) {
		runtime->hw.formats |= SNDRV_PCM_FMTBIT_S32_LE;
		runtime->hw.rates = Q6ASM_HIFI_RATES;
		runtime->hw.rate_max = 192000;
	}

	if (noirq) {
		ret = snd_pcm_hw_constraint_mask64(runtime, SNDRV_PCM_HW_PARAM_ACCESS,
						   BIT_ULL(SNDRV_PCM_ACCESS_MMAP_INTERLEAVED));
		if (ret)
			goto free_client;

		prtd->noirq = kzalloc_obj(*prtd->noirq);
		if (!prtd->noirq) {
			ret = -ENOMEM;
			goto free_client;
		}

		mutex_init(&prtd->noirq->lock);
		runtime->hw.info &= ~(SNDRV_PCM_INFO_BATCH | SNDRV_PCM_INFO_SYNC_APPLPTR);
		runtime->hw.info |= SNDRV_PCM_INFO_NO_PERIOD_WAKEUP;
		runtime->hw.period_bytes_min = 48;
		runtime->hw.periods_max = 512;
		runtime->hw.buffer_bytes_max = 512 * runtime->hw.period_bytes_max;
		runtime->dma_bytes = 0;
	}

	runtime->private_data = prtd;
	return 0;

free_client:
	q6asm_audio_client_free(prtd->audio_client);
	kfree(prtd);
	return ret;
}

static int q6asm_dai_close(struct snd_soc_component *component,
			   struct snd_pcm_substream *substream)
{
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct q6asm_dai_rtd *prtd = runtime->private_data;

	if (prtd->audio_client) {
		if (prtd->pcm_dma_dev) {
			q6asm_dai_pcm_hw_free(component, substream);
		} else if (prtd->state == Q6ASM_STREAM_RUNNING) {
			q6asm_cmd(prtd->audio_client, prtd->stream_id,
				  CMD_CLOSE);
			q6asm_unmap_memory_regions(substream->stream,
					   prtd->audio_client);
		}
		if (!prtd->pcm_dma_dev)
			q6routing_stream_close(prtd->fe_id, prtd->session_id,
					       substream->stream);
		q6asm_audio_client_free(prtd->audio_client);
		prtd->audio_client = NULL;
	}
	kfree(prtd->noirq);
	kfree(prtd);
	return 0;
}

static snd_pcm_uframes_t q6asm_dai_pointer(struct snd_soc_component *component,
					   struct snd_pcm_substream *substream)
{

	struct snd_pcm_runtime *runtime = substream->runtime;
	struct q6asm_dai_rtd *prtd = runtime->private_data;
	snd_pcm_uframes_t ptr;

	if (IS_ENABLED(CONFIG_SND_SOC_QDSP6_NOIRQ_PCM) && prtd->noirq)
		return q6asm_noirq_pointer(prtd->noirq, runtime);

	/* a full lap of period buffers is the start of the ring again */
	ptr = q6asm_get_hw_pointer(prtd->audio_client, substream->stream) % runtime->periods;

	return ptr * runtime->period_size;
}

static int q6asm_dai_hw_params(struct snd_soc_component *component,
			       struct snd_pcm_substream *substream,
			       struct snd_pcm_hw_params *params)
{
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct q6asm_dai_rtd *prtd = runtime->private_data;
	struct q6asm_dai_data *pdata = snd_soc_component_get_drvdata(component);
	int ret;

	if (IS_ENABLED(CONFIG_SND_SOC_QDSP6_NOIRQ_PCM) && prtd->noirq)
		return q6asm_noirq_hw_params(prtd, pdata, params);

	if (prtd->pcm_dma_dev) {
		if (prtd->dma_lease) {
			ret = q6asm_dai_pcm_hw_free(component, substream);
			if (ret)
				return ret;
		}
		if (prtd->pcm_needs_reopen)
			return -EPIPE;

		ret = snd_pcm_lib_malloc_pages(substream,
					       q6asm_dai_hardware_playback.buffer_bytes_max);
		if (ret < 0)
			return ret;

		runtime->buffer_changed = ret > 0;
		runtime->dma_bytes = params_buffer_bytes(params);
		ret = q6asm_dai_dma_address(component, pdata, snd_pcm_get_dma_buf(substream),
					    &prtd->phys);
		if (ret) {
			snd_pcm_lib_free_pages(substream);
			return ret;
		}
	}

	prtd->pcm_size = params_buffer_bytes(params);
	prtd->periods = params_periods(params);

	prtd->bits_per_sample = snd_pcm_format_width(params_format(params));

	return 0;
}

static int q6asm_compr_queue(struct q6asm_dai_rtd *prtd)
{
	u64 pending = prtd->bytes_received - prtd->bytes_sent;
	u32 bytes, flags = 0;
	int ret;

	lockdep_assert_held(&prtd->lock);
	if (!prtd->compr_started || prtd->bytes_sent != prtd->copied_total ||
	    prtd->eos_queued)
		return 0;
	if (pending < prtd->pcm_count && !prtd->notify_on_drain)
		return 0;

	if (!pending) {
		ret = q6asm_cmd_nowait(prtd->audio_client, prtd->stream_id, CMD_EOS);
		if (ret < 0)
			return ret;
		prtd->eos_queued = true;
		return 0;
	}

	if (prtd->initial_silence_pending) {
		ret = q6asm_stream_remove_initial_silence(prtd->audio_client, prtd->stream_id,
							  prtd->initial_samples_drop);
		if (ret < 0)
			return ret;
		prtd->initial_silence_pending = false;
	}

	if (pending <= prtd->pcm_count && prtd->cstream->partial_drain) {
		flags = ASM_LAST_BUFFER_FLAG;
		ret = q6asm_stream_remove_trailing_silence(prtd->audio_client, prtd->stream_id,
							   prtd->trailing_samples_drop);
		if (ret < 0)
			return ret;
	}

	bytes = min_t(u64, pending, prtd->pcm_count);
	ret = q6asm_write_async(prtd->audio_client, prtd->stream_id, bytes, 0, 0, flags);
	if (!ret)
		prtd->bytes_sent += bytes;
	return ret;
}

static void compress_event_handler(uint32_t opcode, uint32_t token,
				   void *payload, void *priv)
{
	struct q6asm_dai_rtd *prtd = priv;
	struct snd_compr_stream *stream = prtd->cstream;
	int ret = 0;

	guard(spinlock_irqsave)(&prtd->lock);

	switch (opcode) {
	case ASM_CLIENT_EVENT_CMD_RUN_DONE:
		prtd->compr_started = true;
		ret = q6asm_compr_queue(prtd);
		break;

	case ASM_CLIENT_EVENT_CMD_EOS_DONE:
		if (!prtd->notify_on_drain)
			break;
		prtd->notify_on_drain = false;
		prtd->eos_queued = false;
		prtd->compr_started = false;
		if (stream->partial_drain) {
			q6asm_cmd_nowait(prtd->audio_client, prtd->stream_id, CMD_CLOSE);
			prtd->stream_id = prtd->next_track_stream_id;
			prtd->next_track = true;
		}
		snd_compr_drain_notify(stream);
		break;

	case ASM_CLIENT_EVENT_DATA_WRITE_DONE:
		prtd->copied_total = prtd->bytes_sent;
		snd_compr_fragment_elapsed(stream);
		ret = q6asm_compr_queue(prtd);
		break;

	default:
		break;
	}

	if (ret < 0)
		snd_compr_stop_error(stream, SNDRV_PCM_STATE_XRUN);
}

static int q6asm_compr_capture_queue(struct q6asm_dai_rtd *prtd)
{
	struct q6asm_compr_capture *capture = prtd->capture;
	int ret;

	lockdep_assert_held(&prtd->lock);
	if (!prtd->compr_started || capture->queued || capture->fragments[capture->tail].size)
		return 0;

	ret = q6asm_read(prtd->audio_client, prtd->stream_id);
	if (!ret)
		capture->queued = true;
	return ret;
}

static void compress_capture_event(uint32_t opcode, uint32_t token, void *payload, void *priv)
{
	struct q6asm_dai_rtd *prtd = priv;
	const struct q6asm_read_done *done = payload;
	struct q6asm_compr_capture *capture;
	struct q6asm_compr_fragment *fragment;

	if (opcode != ASM_CLIENT_EVENT_DATA_READ_DONE)
		return;

	guard(spinlock_irqsave)(&prtd->lock);
	capture = prtd->capture;
	if (!capture || !capture->queued)
		return;

	capture->queued = false;
	if (!prtd->compr_started && (done->status || !done->size))
		return;
	if (token != capture->tail || done->status || done->offset >= prtd->pcm_count ||
	    !done->size || done->size > prtd->pcm_count - done->offset)
		goto xrun;

	fragment = &capture->fragments[token];
	fragment->size = done->size;
	fragment->offset = done->offset;
	if (++capture->tail == prtd->periods)
		capture->tail = 0;
	prtd->copied_total += done->size;
	snd_compr_fragment_elapsed(prtd->cstream);
	if (q6asm_compr_capture_queue(prtd) >= 0)
		return;

xrun:
	prtd->compr_started = false;
	snd_compr_stop_error(prtd->cstream, SNDRV_PCM_STATE_XRUN);
}

static int q6asm_dai_compr_open(struct snd_soc_component *component,
				struct snd_compr_stream *stream)
{
	struct snd_soc_pcm_runtime *rtd = stream->private_data;
	struct snd_compr_runtime *runtime = stream->runtime;
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct q6asm_dai_data *pdata;
	struct device *dev = component->dev;
	struct q6asm_dai_rtd *prtd;
	bool capture = stream->direction == SND_COMPRESS_CAPTURE;
	int stream_id, size, ret;

	stream_id = cpu_dai->driver->id;
	pdata = snd_soc_component_get_drvdata(component);
	if (!pdata) {
		dev_err(dev, "Drv data not found ..\n");
		return -EINVAL;
	}
	if (capture && !stream->device->qcom_legacy_abi)
		return -EOPNOTSUPP;

	prtd = kzalloc_obj(*prtd);
	if (!prtd)
		return -ENOMEM;

	/* DSP expects stream id from 1 */
	prtd->stream_id = 1;

	prtd->cstream = stream;
	prtd->fe_id = stream_id;
	prtd->gapless = !capture &&
		(!stream->device->qcom_legacy_abi || READ_ONCE(pdata->offload_gapless));
	prtd->audio_client = q6asm_audio_client_alloc(dev,
					capture ? compress_capture_event : compress_event_handler,
					prtd, stream_id, LEGACY_PCM_MODE);
	if (IS_ERR(prtd->audio_client)) {
		dev_err(dev, "Could not allocate memory\n");
		ret = PTR_ERR(prtd->audio_client);
		goto free_prtd;
	}
	prtd->session_id = q6asm_get_session_id(prtd->audio_client);

	size = COMPR_PLAYBACK_MAX_FRAGMENT_SIZE *
			COMPR_PLAYBACK_MAX_NUM_FRAGMENTS;
	ret = snd_dma_alloc_pages(SNDRV_DMA_TYPE_DEV, pdata->dma_dev, size,
				  &prtd->dma_buffer);
	if (ret) {
		dev_err(dev, "Cannot allocate buffer(s)\n");
		goto free_client;
	}

	ret = q6asm_dai_dma_address(component, pdata, &prtd->dma_buffer,
				    &prtd->phys);
	if (ret)
		goto free_dma;

	snd_compr_set_runtime_buffer(stream, &prtd->dma_buffer);
	spin_lock_init(&prtd->lock);
	runtime->private_data = prtd;
	if (!capture && stream->device->qcom_legacy_abi) {
		struct q6asm_legacy_offload *offload = &pdata->offload[stream_id];

		guard(mutex)(&offload->lock);
		offload->stream = prtd;
	}

	return 0;

free_dma:
	snd_dma_free_pages(&prtd->dma_buffer);
free_client:
	q6asm_audio_client_free(prtd->audio_client);
free_prtd:
	kfree(prtd);

	return ret;
}

static int q6asm_dai_compr_free(struct snd_soc_component *component,
				struct snd_compr_stream *stream)
{
	struct q6asm_dai_data *pdata = snd_soc_component_get_drvdata(component);
	struct snd_compr_runtime *runtime = stream->runtime;
	struct q6asm_dai_rtd *prtd = runtime->private_data;
	int ret;

	if (stream->direction == SND_COMPRESS_PLAYBACK && stream->device->qcom_legacy_abi) {
		struct q6asm_legacy_offload *offload = &pdata->offload[prtd->fe_id];

		guard(mutex)(&offload->lock);
		offload->stream = NULL;
	}

	scoped_guard(spinlock_irqsave, &prtd->lock) {
		prtd->notify_on_drain = false;
		prtd->compr_started = false;
	}

	if (prtd->audio_client) {
		if (prtd->state == Q6ASM_STREAM_RUNNING &&
		    (!prtd->next_track || !prtd->next_track_stream_id))
			q6asm_cmd(prtd->audio_client, prtd->stream_id, CMD_CLOSE);
		if (prtd->dma_state == Q6ASM_MEMORY_MAPPED) {
			ret = q6asm_unmap_memory_regions(stream->direction,
							 prtd->audio_client);
			if (!ret)
				prtd->dma_state = Q6ASM_MEMORY_UNMAPPED;
		}
		q6routing_stream_close(prtd->fe_id, prtd->session_id,
				       stream->direction);
		if (prtd->dma_lease && prtd->dma_state != Q6ASM_MEMORY_UNMAPPED) {
			q6dsp_dma_release_lease(prtd->dma_lease, &prtd->dma_buffer);
		} else {
			if (prtd->dma_lease)
				q6dsp_dma_release_lease(prtd->dma_lease, NULL);
			snd_dma_free_pages(&prtd->dma_buffer);
		}
		q6asm_audio_client_free(prtd->audio_client);
		prtd->audio_client = NULL;
	}
	kfree(prtd->capture);
	kfree(prtd);

	return 0;
}

static int __q6asm_dai_compr_set_codec_params(struct snd_soc_component *component,
					      struct snd_compr_stream *stream,
					      const struct snd_codec *codec,
					      int stream_id, u16 bits)
{
	static const u8 legacy_surround[][PCM_MAX_NUM_CHANNEL] = {
		{ PCM_CHANNEL_FL, PCM_CHANNEL_FR, PCM_CHANNEL_FC, PCM_CHANNEL_LFE,
		  PCM_CHANNEL_LS, PCM_CHANNEL_RS },
		{ PCM_CHANNEL_FL, PCM_CHANNEL_FR, PCM_CHANNEL_FC, PCM_CHANNEL_LFE,
		  PCM_CHANNEL_LS, PCM_CHANNEL_RS, PCM_CHANNEL_CS },
		{ PCM_CHANNEL_FL, PCM_CHANNEL_FR, PCM_CHANNEL_FC, PCM_CHANNEL_LFE,
		  PCM_CHANNEL_LB, PCM_CHANNEL_RB, PCM_CHANNEL_LS, PCM_CHANNEL_RS },
	};
	struct snd_compr_runtime *runtime = stream->runtime;
	struct q6asm_dai_rtd *prtd = runtime->private_data;
	struct q6asm_flac_cfg flac_cfg;
	struct q6asm_wma_cfg wma_cfg;
	struct q6asm_alac_cfg alac_cfg;
	struct q6asm_ape_cfg ape_cfg;
	unsigned int wma_v9 = 0;
	struct device *dev = component->dev;
	int ret;
	const union snd_codec_options *codec_options = &codec->options;
	const struct snd_dec_flac *flac;
	const struct snd_dec_wma *wma;
	const struct snd_dec_alac *alac;
	const struct snd_dec_ape *ape;
	const u8 *channel_map = NULL;

	switch (codec->id) {
	case SND_AUDIOCODEC_PCM:
		if (stream->device->qcom_legacy_abi && codec->ch_in >= 6)
			channel_map = legacy_surround[codec->ch_in - 6];
		return q6asm_media_format_block_multi_ch_pcm(prtd->audio_client, stream_id,
					codec->sample_rate, codec->ch_in, channel_map, bits,
					codec->pcm_format == SNDRV_PCM_FORMAT_S24_3LE ||
					codec->pcm_format == SNDRV_PCM_FORMAT_S32_LE);
	case SND_AUDIOCODEC_AAC:
	case SND_AUDIOCODEC_VORBIS:
		return q6asm_media_format_block_compr(prtd->audio_client, stream_id, codec);
	case SND_AUDIOCODEC_FLAC:

		memset(&flac_cfg, 0x0, sizeof(struct q6asm_flac_cfg));
		flac = &codec_options->flac_d;

		flac_cfg.ch_cfg = codec->ch_in;
		flac_cfg.sample_rate = codec->sample_rate;
		flac_cfg.stream_info_present = 1;
		flac_cfg.sample_size = flac->sample_size;
		flac_cfg.min_blk_size = flac->min_blk_size;
		flac_cfg.max_blk_size = flac->max_blk_size;
		flac_cfg.max_frame_size = flac->max_frame_size;
		flac_cfg.min_frame_size = flac->min_frame_size;

		ret = q6asm_stream_media_format_block_flac(prtd->audio_client,
							   stream_id,
							   &flac_cfg);
		if (ret < 0) {
			dev_err(dev, "FLAC CMD Format block failed:%d\n", ret);
			return -EIO;
		}
		break;

	case SND_AUDIOCODEC_WMA:
		wma = &codec_options->wma_d;
		if (codec->align > U16_MAX || wma->encoder_option > U16_MAX ||
		    wma->adv_encoder_option > U16_MAX)
			return -EINVAL;

		memset(&wma_cfg, 0x0, sizeof(struct q6asm_wma_cfg));

		wma_cfg.sample_rate =  codec->sample_rate;
		wma_cfg.num_channels = codec->ch_in;
		wma_cfg.bytes_per_sec = codec->bit_rate / 8;
		wma_cfg.block_align = codec->align;
		wma_cfg.bits_per_sample = bits;
		wma_cfg.enc_options = wma->encoder_option;
		wma_cfg.adv_enc_options = wma->adv_encoder_option;
		wma_cfg.adv_enc_options2 = wma->adv_encoder_option2;

		if (stream->device->qcom_legacy_abi && codec->ch_mode)
			wma_cfg.channel_mask = codec->ch_mode;
		else if (wma_cfg.num_channels == 1)
			wma_cfg.channel_mask = 4; /* Mono Center */
		else if (wma_cfg.num_channels == 2)
			wma_cfg.channel_mask = 3; /* Stereo FL/FR */
		else
			return -EINVAL;

		/* check the codec profile */
		switch (codec->profile) {
		case SND_AUDIOPROFILE_WMA9:
			wma_cfg.fmtag = 0x161;
			wma_v9 = 1;
			break;

		case SND_AUDIOPROFILE_WMA10:
			wma_cfg.fmtag = 0x166;
			break;

		case SND_AUDIOPROFILE_WMA9_PRO:
			wma_cfg.fmtag = 0x162;
			break;

		case SND_AUDIOPROFILE_WMA9_LOSSLESS:
			wma_cfg.fmtag = 0x163;
			break;

		case SND_AUDIOPROFILE_WMA10_LOSSLESS:
			wma_cfg.fmtag = 0x167;
			break;

		default:
			dev_err(dev, "Unknown WMA profile:%x\n",
				codec->profile);
			return -EIO;
		}

		if (wma_v9)
			ret = q6asm_stream_media_format_block_wma_v9(
					prtd->audio_client, stream_id,
					&wma_cfg);
		else
			ret = q6asm_stream_media_format_block_wma_v10(
					prtd->audio_client, stream_id,
					&wma_cfg);
		if (ret < 0) {
			dev_err(dev, "WMA9 CMD failed:%d\n", ret);
			return -EIO;
		}
		break;

	case SND_AUDIOCODEC_ALAC:
		memset(&alac_cfg, 0x0, sizeof(alac_cfg));
		alac = &codec_options->alac_d;
		if (alac->max_run > U16_MAX)
			return -EINVAL;

		alac_cfg.sample_rate = codec->sample_rate;
		alac_cfg.avg_bit_rate = codec->bit_rate;
		alac_cfg.bit_depth = bits;
		alac_cfg.num_channels = codec->ch_in;

		alac_cfg.frame_length = alac->frame_length;
		alac_cfg.pb = alac->pb;
		alac_cfg.mb = alac->mb;
		alac_cfg.kb = alac->kb;
		alac_cfg.max_run = alac->max_run;
		alac_cfg.compatible_version = alac->compatible_version;
		alac_cfg.max_frame_bytes = alac->max_frame_bytes;

		if (stream->device->qcom_legacy_abi && codec->format)
			alac_cfg.channel_layout_tag = codec->format;
		else if (codec->ch_in == 1)
			alac_cfg.channel_layout_tag = ALAC_CH_LAYOUT_MONO;
		else if (codec->ch_in == 2)
			alac_cfg.channel_layout_tag = ALAC_CH_LAYOUT_STEREO;
		ret = q6asm_stream_media_format_block_alac(prtd->audio_client,
							   stream_id,
							   &alac_cfg);
		if (ret < 0) {
			dev_err(dev, "ALAC CMD Format block failed:%d\n", ret);
			return -EIO;
		}
		break;

	case SND_AUDIOCODEC_APE:
		memset(&ape_cfg, 0x0, sizeof(ape_cfg));
		ape = &codec_options->ape_d;

		ape_cfg.sample_rate = codec->sample_rate;
		ape_cfg.num_channels = codec->ch_in;
		ape_cfg.bits_per_sample = bits;

		ape_cfg.compatible_version = ape->compatible_version;
		ape_cfg.compression_level = ape->compression_level;
		ape_cfg.format_flags = ape->format_flags;
		ape_cfg.blocks_per_frame = ape->blocks_per_frame;
		ape_cfg.final_frame_blocks = ape->final_frame_blocks;
		ape_cfg.total_frames = ape->total_frames;
		ape_cfg.seek_table_present = ape->seek_table_present;

		ret = q6asm_stream_media_format_block_ape(prtd->audio_client,
							  stream_id,
							  &ape_cfg);
		if (ret < 0) {
			dev_err(dev, "APE CMD Format block failed:%d\n", ret);
			return -EIO;
		}
		break;

	default:
		break;
	}

	return 0;
}

static int q6asm_compr_sample_bits(const struct snd_codec *codec)
{
	switch (codec->pcm_format) {
	case SNDRV_PCM_FORMAT_S16_LE:
	case SNDRV_PCM_FORMAT_S24_LE:
	case SNDRV_PCM_FORMAT_S24_3LE:
	case SNDRV_PCM_FORMAT_S32_LE:
		return snd_pcm_format_width(codec->pcm_format);
	case SNDRV_PCM_FORMAT_S8:
	case SNDRV_PCM_FORMAT_S20_LE:
		if (codec->id != SND_AUDIOCODEC_PCM)
			return snd_pcm_format_width(codec->pcm_format);
		break;
	}
	return -EINVAL;
}

static int q6asm_compr_open_decoder(struct snd_soc_component *component,
				   struct snd_compr_stream *stream,
				   const struct snd_codec *codec)
{
	struct q6asm_dai_rtd *prtd = stream->runtime->private_data;
	struct q6asm_dai_data *pdata = snd_soc_component_get_drvdata(component);
	struct q6asm_legacy_offload *offload = &pdata->offload[prtd->fe_id];
	bool pcm_v4 = codec->id == SND_AUDIOCODEC_PCM &&
		      (codec->pcm_format == SNDRV_PCM_FORMAT_S24_3LE ||
		       codec->pcm_format == SNDRV_PCM_FORMAT_S32_LE);
	int bits = q6asm_compr_sample_bits(codec);
	u32 stream_id = prtd->stream_id;
	int ret;

	if (bits < 0 || !codec->sample_rate || codec->sample_rate > 384000 ||
	    !codec->ch_in || codec->ch_in > PCM_MAX_NUM_CHANNEL)
		return -EINVAL;

	ret = q6asm_open_write(prtd->audio_client, stream_id, codec->id, codec->profile,
			       max(bits, 16), prtd->gapless, pcm_v4);
	if (ret)
		return ret;

	ret = __q6asm_dai_compr_set_codec_params(component, stream, codec, stream_id, bits);
	if (!ret && stream->device->qcom_legacy_abi) {
		guard(mutex)(&offload->lock);
		if (offload->gain[0] != Q6ASM_COMPR_UNITY_GAIN ||
		    offload->gain[1] != Q6ASM_COMPR_UNITY_GAIN)
			ret = q6asm_set_playback_gain(prtd->audio_client, stream_id, codec->ch_in,
						    offload->gain[0], offload->gain[1]);
		if (!ret)
			prtd->codec = *codec;
	} else if (!ret) {
		prtd->codec = *codec;
	}
	if (ret) {
		q6asm_cmd(prtd->audio_client, stream_id, CMD_CLOSE);
		return ret;
	}

	return 0;
}

static int q6asm_dai_compr_set_next_track_params(struct snd_soc_component *component,
					       struct snd_compr_stream *stream,
					       const struct snd_codec *codec)
{
	struct q6asm_dai_rtd *prtd = stream->runtime->private_data;

	if (!prtd->next_track_stream_id || codec->id != prtd->codec.id ||
	    q6asm_compr_sample_bits(codec) < 0)
		return -EINVAL;

	prtd->next_codec = *codec;
	prtd->next_codec_valid = true;
	return 0;
}

static int q6asm_compr_open_capture(struct q6asm_dai_rtd *prtd, const struct snd_codec *codec,
				   struct q6asm_compr_capture *capture)
{
	int word_size, bits, ret;

	if (codec->id != SND_AUDIOCODEC_PCM || !codec->sample_rate ||
	    codec->sample_rate > 192000 || !codec->ch_in || codec->ch_in > PCM_MAX_NUM_CHANNEL)
		return -EINVAL;

	bits = q6asm_compr_sample_bits(codec);
	if (bits < 0)
		return bits;

	word_size = snd_pcm_format_physical_width(codec->pcm_format);
	capture->frame_bytes = codec->ch_in * word_size / 8;
	if (prtd->pcm_count % capture->frame_bytes)
		return -EINVAL;

	ret = q6asm_open_read(prtd->audio_client, prtd->stream_id, FORMAT_LINEAR_PCM, bits, true);
	if (ret)
		return ret;

	ret = q6asm_enc_cfg_blk_pcm_format_support(prtd->audio_client, prtd->stream_id,
						  codec->sample_rate, codec->ch_in, bits, word_size);
	if (ret) {
		q6asm_cmd(prtd->audio_client, prtd->stream_id, CMD_CLOSE);
		return ret;
	}

	prtd->codec = *codec;
	return 0;
}

static int q6asm_dai_compr_set_params(struct snd_soc_component *component,
				      struct snd_compr_stream *stream,
				      struct snd_compr_params *params)
{
	struct snd_soc_pcm_runtime *fe = stream->private_data;
	struct snd_compr_runtime *runtime = stream->runtime;
	struct q6asm_dai_rtd *prtd = runtime->private_data;
	struct snd_codec *codec = &params->codec;
	struct q6asm_compr_capture *capture __free(kfree) = NULL;
	int dir = stream->direction;
	struct q6asm_dai_data *pdata;
	struct device *dev = component->dev;
	struct q6dsp_dma_lease *lease;
	int ret;

	pdata = snd_soc_component_get_drvdata(component);
	if (!pdata)
		return -EINVAL;

	if (!prtd || !prtd->audio_client) {
		dev_err(dev, "private data null or audio client freed\n");
		return -EINVAL;
	}

	if (codec->id == SND_AUDIOCODEC_PCM && !codec->pcm_format)
		codec->pcm_format = codec->format;
	else if (!codec->pcm_format && !stream->device->qcom_legacy_abi)
		codec->pcm_format = SNDRV_PCM_FORMAT_S16_LE;
	if (stream->next_track)
		return q6asm_dai_compr_set_next_track_params(component, stream, codec);

	if (runtime->buffer_size > prtd->dma_buffer.bytes ||
	    !IS_ALIGNED(runtime->fragment_size, 32))
		return -EINVAL;
	if (prtd->dma_lease && prtd->dma_state == Q6ASM_MEMORY_UNCONFIRMED)
		return -EBUSY;

	prtd->periods = runtime->fragments;
	prtd->pcm_count = runtime->fragment_size;
	prtd->pcm_size = runtime->fragments * runtime->fragment_size;
	if (dir == SND_COMPRESS_CAPTURE) {
		if (prtd->periods > COMPR_PLAYBACK_MAX_NUM_FRAGMENTS)
			return -EINVAL;
		capture = kzalloc(struct_size(capture, fragments, prtd->periods), GFP_KERNEL);
		if (!capture)
			return -ENOMEM;
		ret = q6asm_compr_open_capture(prtd, codec, capture);
	} else {
		ret = q6asm_compr_open_decoder(component, stream, codec);
	}
	if (ret)
		return ret;

	if (fe->dai_link->dynamic)
		snd_soc_dpcm_mutex_lock(fe);
	ret = q6asm_route_stream(pdata->legacy_app, prtd, dir);
	if (fe->dai_link->dynamic)
		snd_soc_dpcm_mutex_unlock(fe);
	if (ret) {
		dev_err(dev, "Stream reg failed ret:%d\n", ret);
		goto routing_err;
	}

	if (pdata->dma_dev != dev && !prtd->dma_lease) {
		lease = q6dsp_dma_begin_lease(pdata->dma_dev);
		if (IS_ERR(lease)) {
			ret = PTR_ERR(lease);
			goto q6_err;
		}
		prtd->dma_lease = lease;
	}

	ret = q6asm_map_memory_regions_state(dir, prtd->audio_client, prtd->phys,
					     prtd->pcm_count, prtd->periods, &prtd->dma_state);
	if (ret < 0) {
		dev_err(dev, "Buffer Mapping failed ret:%d\n", ret);
		if (prtd->dma_lease && prtd->dma_state == Q6ASM_MEMORY_UNMAPPED) {
			q6dsp_dma_release_lease(prtd->dma_lease, NULL);
			prtd->dma_lease = NULL;
		}
		goto q6_err;
	}

	prtd->state = Q6ASM_STREAM_RUNNING;
	prtd->initial_silence_pending = prtd->gapless;
	prtd->capture = no_free_ptr(capture);

	return 0;

q6_err:
	q6routing_stream_close(prtd->fe_id, prtd->session_id, dir);
routing_err:
	q6asm_cmd(prtd->audio_client, prtd->stream_id, CMD_CLOSE);
	return ret;
}

static int q6asm_dai_compr_set_metadata(struct snd_soc_component *component,
					struct snd_compr_stream *stream,
					struct snd_compr_metadata *metadata)
{
	struct q6asm_dai_rtd *prtd = stream->runtime->private_data;

	guard(spinlock_irqsave)(&prtd->lock);
	switch (metadata->key) {
	case SNDRV_COMPRESS_ENCODER_PADDING:
		prtd->trailing_samples_drop = metadata->value[0];
		return 0;
	case SNDRV_COMPRESS_ENCODER_DELAY:
		prtd->initial_samples_drop = metadata->value[0];
		return 0;
	default:
		return -EINVAL;
	}
}

static int q6asm_dai_compr_stop(struct q6asm_dai_rtd *prtd)
{
	int ret;

	scoped_guard(spinlock_irqsave, &prtd->lock) {
		prtd->compr_started = false;
		prtd->notify_on_drain = false;
		prtd->eos_queued = false;
	}

	if (!prtd->next_track || !prtd->next_track_stream_id) {
		ret = q6asm_cmd(prtd->audio_client, prtd->stream_id, CMD_PAUSE);
		if (ret)
			return ret;
		ret = q6asm_cmd(prtd->audio_client, prtd->stream_id, CMD_FLUSH);
		if (ret)
			return ret;
	}

	guard(spinlock_irqsave)(&prtd->lock);
	prtd->bytes_sent = 0;
	prtd->copied_total = 0;
	prtd->skipped_bytes = 0;
	prtd->bytes_received = 0;
	prtd->rendered_frames = 0;
	prtd->next_codec_valid = false;
	prtd->initial_silence_pending = prtd->gapless;
	if (!prtd->next_track)
		prtd->next_track_stream_id = 0;
	if (prtd->capture) {
		struct q6asm_compr_capture *capture = prtd->capture;

		capture->queued = false;
		capture->head = 0;
		capture->tail = 0;
		memset(capture->fragments, 0, flex_array_size(capture, fragments, prtd->periods));
	}
	return 0;
}

static int q6asm_compr_capture_start(struct q6asm_dai_rtd *prtd)
{
	int ret;

	guard(spinlock_irqsave)(&prtd->lock);
	prtd->compr_started = true;
	ret = q6asm_compr_capture_queue(prtd);
	if (!ret)
		ret = q6asm_run_nowait(prtd->audio_client, prtd->stream_id, 0, 0, 0);
	if (ret < 0)
		prtd->compr_started = false;
	return ret;
}

static int q6asm_dai_compr_trigger(struct snd_soc_component *component,
				  struct snd_compr_stream *stream, int cmd)
{
	struct q6asm_dai_rtd *prtd = stream->runtime->private_data;
	int ret;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		if (prtd->capture)
			return q6asm_compr_capture_start(prtd);
		return q6asm_run_nowait(prtd->audio_client, prtd->stream_id, 0, 0, 0);
	case SNDRV_PCM_TRIGGER_STOP:
		return q6asm_dai_compr_stop(prtd);
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		scoped_guard(spinlock_irqsave, &prtd->lock)
			prtd->compr_started = false;
		ret = q6asm_cmd_nowait(prtd->audio_client, prtd->stream_id, CMD_PAUSE);
		return ret < 0 ? ret : 0;
	case SND_COMPR_TRIGGER_NEXT_TRACK: {
		guard(spinlock_irqsave)(&prtd->lock);
		if (!prtd->gapless)
			return -EOPNOTSUPP;
		if (prtd->next_track_stream_id)
			return -EBUSY;
		prtd->next_track_stream_id = prtd->stream_id == 1 ? 2 : 1;
		return 0;
	}
	case SND_COMPR_TRIGGER_DRAIN:
	case SND_COMPR_TRIGGER_PARTIAL_DRAIN: {
		guard(spinlock_irqsave)(&prtd->lock);

		if (prtd->capture)
			return -EINVAL;
		prtd->notify_on_drain = true;
		ret = q6asm_compr_queue(prtd);
		if (ret < 0)
			prtd->notify_on_drain = false;
		return ret;
	}
	default:
		return -EINVAL;
	}
}

static int q6asm_dai_compr_pointer(struct snd_soc_component *component,
				   struct snd_compr_stream *stream,
				   struct snd_compr_tstamp64 *tstamp)
{
	struct snd_compr_runtime *runtime = stream->runtime;
	struct q6asm_dai_rtd *prtd = runtime->private_data;
	u64 copied, skipped, time;
	u32 stream_id;

	scoped_guard(spinlock_irqsave, &prtd->lock) {
		copied = prtd->copied_total;
		if (prtd->capture) {
			tstamp->copied_total = copied;
			tstamp->byte_offset = prtd->capture->tail * prtd->pcm_count;
			tstamp->sampling_rate = prtd->codec.sample_rate;
			tstamp->pcm_io_frames = div_u64(copied, prtd->capture->frame_bytes);
			return 0;
		}
		skipped = prtd->skipped_bytes;
		stream_id = prtd->stream_id;
	}

	tstamp->copied_total = copied - skipped;
	tstamp->byte_offset = do_div(copied, prtd->pcm_size);
	tstamp->sampling_rate = prtd->codec.sample_rate;
	if (tstamp->copied_total && !READ_ONCE(prtd->next_track) &&
	    !q6asm_get_session_time(prtd->audio_client, stream_id, &time))
		prtd->rendered_frames = mul_u64_u32_div(time, tstamp->sampling_rate, USEC_PER_SEC);
	tstamp->pcm_io_frames = prtd->rendered_frames;

	return 0;
}

static int q6asm_compr_read(struct q6asm_dai_rtd *prtd, char __user *buf, size_t count)
{
	struct q6asm_compr_capture *capture = prtd->capture;
	size_t total = 0;

	while (total < count) {
		struct q6asm_compr_fragment *fragment = &capture->fragments[capture->head];
		size_t length, offset;

		scoped_guard(spinlock_irqsave, &prtd->lock) {
			length = min_t(size_t, fragment->size, count - total);
			offset = capture->head * prtd->pcm_count + fragment->offset;
		}
		if (!length)
			break;
		dma_rmb();
		if (copy_to_user(buf + total, prtd->dma_buffer.area + offset, length))
			return total ? (int)total : -EFAULT;

		total += length;
		scoped_guard(spinlock_irqsave, &prtd->lock) {
			fragment->size -= length;
			fragment->offset += length;
			if (!fragment->size) {
				if (++capture->head == prtd->periods)
					capture->head = 0;
				if (q6asm_compr_capture_queue(prtd) < 0) {
					prtd->compr_started = false;
					snd_compr_stop_error(prtd->cstream, SNDRV_PCM_STATE_XRUN);
				}
			}
		}
	}
	return total;
}

static int q6asm_compr_copy(struct snd_soc_component *component,
			    struct snd_compr_stream *stream, char __user *buf,
			    size_t count)
{
	struct q6asm_dai_rtd *prtd = stream->runtime->private_data;
	const struct snd_codec *codec;
	u64 position, skipped = 0;
	size_t copy;
	u32 offset;
	int ret;

	if (prtd->capture)
		return q6asm_compr_read(prtd, buf, count);

	scoped_guard(spinlock_irqsave, &prtd->lock) {
		position = prtd->bytes_received;
		if (prtd->next_track)
			skipped = roundup(position, prtd->pcm_count) - position;
	}
	if (prtd->next_track && prtd->next_track_stream_id) {
		codec = prtd->next_codec_valid ? &prtd->next_codec : &prtd->codec;
		ret = q6asm_compr_open_decoder(component, stream, codec);
		if (ret)
			return ret;
		prtd->next_codec_valid = false;
		prtd->next_track_stream_id = 0;
	}

	position += skipped;
	offset = do_div(position, prtd->pcm_size);
	copy = min_t(size_t, count, prtd->pcm_size - offset);
	if (copy_from_user(prtd->dma_buffer.area + offset, buf, copy) ||
	    (copy != count &&
	     copy_from_user(prtd->dma_buffer.area, buf + copy, count - copy)))
		return -EFAULT;

	guard(spinlock_irqsave)(&prtd->lock);
	if (prtd->next_track) {
		ret = q6asm_run_nowait(prtd->audio_client, prtd->stream_id, 0, 0, 0);
		if (ret < 0)
			return ret;
		prtd->next_track = false;
		prtd->initial_silence_pending = true;
		prtd->skipped_bytes += skipped;
		prtd->bytes_sent += skipped;
		prtd->copied_total += skipped;
	}

	prtd->bytes_received += count + skipped;
	ret = q6asm_compr_queue(prtd);
	if (ret < 0)
		snd_compr_stop_error(stream, SNDRV_PCM_STATE_XRUN);
	return count;
}

static int q6asm_dai_compr_mmap(struct snd_soc_component *component,
				struct snd_compr_stream *stream,
				struct vm_area_struct *vma)
{
	struct snd_compr_runtime *runtime = stream->runtime;
	struct q6asm_dai_rtd *prtd = runtime->private_data;
	struct device *dev = prtd->dma_buffer.dev.dev;

	return dma_mmap_coherent(dev, vma,
			prtd->dma_buffer.area, prtd->dma_buffer.addr,
			prtd->dma_buffer.bytes);
}

static int q6asm_dai_compr_get_caps(struct snd_soc_component *component,
				    struct snd_compr_stream *stream,
				    struct snd_compr_caps *caps)
{
	caps->direction = stream->direction;
	caps->max_fragment_size = COMPR_PLAYBACK_MAX_FRAGMENT_SIZE;
	caps->min_fragments = COMPR_PLAYBACK_MIN_NUM_FRAGMENTS;
	caps->max_fragments = COMPR_PLAYBACK_MAX_NUM_FRAGMENTS;
	if (stream->direction == SND_COMPRESS_CAPTURE) {
		caps->min_fragment_size = 32;
		caps->num_codecs = 1;
		caps->codecs[0] = SND_AUDIOCODEC_PCM;
		return 0;
	}

	caps->min_fragment_size = COMPR_PLAYBACK_MIN_FRAGMENT_SIZE;
	caps->num_codecs = ARRAY_SIZE(q6asm_compr_codecs);
	memcpy(caps->codecs, q6asm_compr_codecs, sizeof(q6asm_compr_codecs));

	return 0;
}

static int q6asm_dai_compr_get_codec_caps(struct snd_soc_component *component,
					  struct snd_compr_stream *stream,
					  struct snd_compr_codec_caps *codec)
{
	if (stream->direction == SND_COMPRESS_CAPTURE)
		return codec->codec == SND_AUDIOCODEC_PCM ? 0 : -EINVAL;

	switch (codec->codec) {
	case SND_AUDIOCODEC_MP3:
		*codec = q6asm_compr_caps;
		break;
	case SND_AUDIOCODEC_AAC:
		*codec = q6asm_compr_caps;
		codec->codec = SND_AUDIOCODEC_AAC;
		codec->descriptor[0].profiles = SND_AUDIOPROFILE_AAC;
		codec->descriptor[0].modes = SND_AUDIOMODE_AAC_LC | SND_AUDIOMODE_AAC_HE |
					     SND_AUDIOMODE_AAC_HE_PS;
		codec->descriptor[0].formats = SND_AUDIOSTREAMFORMAT_MP4ADTS |
					       SND_AUDIOSTREAMFORMAT_MP4LATM |
					       SND_AUDIOSTREAMFORMAT_RAW;
		break;
	default:
		break;
	}

	return 0;
}

static int q6asm_dai_compr_get_params(struct snd_soc_component *component,
				     struct snd_compr_stream *stream, struct snd_codec *codec)
{
	struct q6asm_dai_rtd *prtd = stream->runtime->private_data;

	if (!prtd->codec.id)
		return -EBADFD;
	*codec = prtd->codec;
	return 0;
}

static const struct snd_compress_ops q6asm_dai_compress_ops = {
	.open		= q6asm_dai_compr_open,
	.free		= q6asm_dai_compr_free,
	.set_params	= q6asm_dai_compr_set_params,
	.get_params	= q6asm_dai_compr_get_params,
	.set_next_track_params = q6asm_dai_compr_set_next_track_params,
	.set_metadata	= q6asm_dai_compr_set_metadata,
	.pointer	= q6asm_dai_compr_pointer,
	.trigger	= q6asm_dai_compr_trigger,
	.get_caps	= q6asm_dai_compr_get_caps,
	.get_codec_caps	= q6asm_dai_compr_get_codec_caps,
	.mmap		= q6asm_dai_compr_mmap,
	.copy		= q6asm_compr_copy,
};

static int q6asm_app_ctl_info(struct snd_kcontrol *ctl, struct snd_ctl_elem_info *info)
{
	info->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	info->count = LEGACY_APP_CTL_VALUES;
	info->value.integer.min = 0;
	info->value.integer.max = INT_MAX;
	return 0;
}

static int q6asm_app_ctl_get(struct snd_kcontrol *ctl, struct snd_ctl_elem_value *value)
{
	struct q6asm_legacy_app *legacy = snd_kcontrol_chip(ctl);
	unsigned int direction = ctl->private_value % (SNDRV_PCM_STREAM_LAST + 1);
	unsigned int fe_id = ctl->private_value / (SNDRV_PCM_STREAM_LAST + 1);
	const struct q6asm_app_stream *stream = &legacy->streams[direction][fe_id];
	const struct q6routing_app_config *app;

	guard(mutex)(&legacy->lock);
	app = &stream->backends[stream->latest];
	memset(value->value.integer.value, 0, sizeof(value->value.integer.value));
	value->value.integer.value[0] = app->app_type;
	value->value.integer.value[1] = app->acdb_id;
	value->value.integer.value[2] = app->sample_rate;
	value->value.integer.value[3] = app->legacy_be;
	return 0;
}

static int q6asm_app_ctl_put(struct snd_kcontrol *ctl, struct snd_ctl_elem_value *value)
{
	struct q6asm_legacy_app *legacy = snd_kcontrol_chip(ctl);
	unsigned int direction = ctl->private_value % (SNDRV_PCM_STREAM_LAST + 1);
	unsigned int fe_id = ctl->private_value / (SNDRV_PCM_STREAM_LAST + 1);
	struct q6asm_app_stream *stream = &legacy->streams[direction][fe_id];
	const long *values = value->value.integer.value;
	struct q6routing_app_config app;
	int index, i;

	for (i = 0; i < 4; i++)
		if (values[i] < 0 || values[i] > INT_MAX)
			return -EINVAL;
	index = q6routing_legacy_backend_index(values[3], direction);
	if (index < 0)
		return index;

	app.app_type = values[0];
	app.acdb_id = values[1];
	app.sample_rate = values[2] ?: LEGACY_APP_CAL_RATE;
	app.legacy_be = values[3];
	guard(mutex)(&legacy->lock);
	if (stream->latest == index && !memcmp(&stream->backends[index], &app, sizeof(app)))
		return 0;
	stream->latest = index;
	stream->backends[index] = app;
	return 1;
}

static int q6asm_add_legacy_app_controls(struct snd_pcm *pcm, struct q6asm_legacy_app *legacy,
					int fe_id)
{
	unsigned int stream;

	if (fe_id < 0 || fe_id >= Q6ASM_NUM_FRONTENDS)
		return -EINVAL;
	for (stream = 0; stream <= SNDRV_PCM_STREAM_LAST; stream++) {
		const struct snd_pcm_str *pcm_stream = &pcm->streams[stream];
		struct snd_kcontrol_new control = {
			.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
			.access = SNDRV_CTL_ELEM_ACCESS_READWRITE,
			.device = pcm->device,
			.count = pcm_stream->substream_count,
			.private_value = fe_id * (SNDRV_PCM_STREAM_LAST + 1) + stream,
			.info = q6asm_app_ctl_info,
			.get = q6asm_app_ctl_get,
			.put = q6asm_app_ctl_put,
		};
		char name[SNDRV_CTL_ELEM_ID_NAME_MAXLEN];
		struct snd_kcontrol *kctl;
		int ret;

		if (!pcm_stream->substream)
			continue;
		snprintf(name, sizeof(name), "Audio Stream%s %d App Type Cfg",
			 stream == SNDRV_PCM_STREAM_CAPTURE ? " Capture" : "", pcm->device);
		control.name = name;
		kctl = snd_ctl_new1(&control, legacy);
		if (!kctl)
			return -ENOMEM;
		ret = snd_ctl_add(pcm->card, kctl);
		if (ret)
			return ret;
	}
	return 0;
}

struct q6asm_noirq_mmap_fd {
	__s32 dir;
	__s32 fd;
	__s32 size;
	__s32 actual_size;
};

#define Q6ASM_NOIRQ_MMAP_DATA_FD _IOWR('U', 0xd2, struct q6asm_noirq_mmap_fd)
#define Q6ASM_NOIRQ_HWDEP_BASE 3000
#define Q6ASM_NOIRQ_HWDEP_IFACE 27

static int q6asm_noirq_ioctl(struct snd_hwdep *hw, struct file *file,
			     unsigned int cmd, unsigned long arg)
{
	struct q6asm_noirq_mmap_fd __user *user = (void __user *)arg;
	struct q6asm_noirq_mmap_fd data = {};
	struct snd_pcm *pcm = hw->private_data;
	struct snd_pcm_substream *substream;
	struct q6asm_dai_rtd *prtd;
	struct dma_buf *dmabuf;
	int fd;

	if (cmd != Q6ASM_NOIRQ_MMAP_DATA_FD)
		return -ENOIOCTLCMD;
	if (get_user(data.dir, &user->dir))
		return -EFAULT;
	if (data.dir < 0 || data.dir > SNDRV_PCM_STREAM_LAST)
		return -EINVAL;

	guard(mutex)(&pcm->open_mutex);
	substream = pcm->streams[data.dir].substream;
	if (!substream || !substream->runtime)
		return -ENODEV;

	prtd = substream->runtime->private_data;
	if (!prtd || !prtd->noirq)
		return -ENODEV;

	guard(mutex)(&prtd->noirq->lock);
	if (!prtd->noirq->mmap_done || !prtd->noirq->ring.dmabuf)
		return -EFAULT;

	dmabuf = prtd->noirq->ring.dmabuf;
	fd = get_unused_fd_flags(O_CLOEXEC);
	if (fd < 0)
		return fd;

	data.fd = fd;
	data.size = dmabuf->size;
	data.actual_size = data.size;
	if (copy_to_user(user, &data, sizeof(data))) {
		put_unused_fd(fd);
		return -EFAULT;
	}

	get_dma_buf(dmabuf);
	dma_buf_fd_install(dmabuf, fd);
	return 0;
}

static int q6asm_dai_mmap(struct snd_soc_component *component,
			  struct snd_pcm_substream *substream,
			  struct vm_area_struct *area)
{
	struct q6asm_dai_rtd *prtd = substream->runtime->private_data;
	struct q6asm_noirq *noirq = prtd->noirq;
	struct file *pcm_file;
	int ret;

	if (!noirq)
		return snd_pcm_lib_default_mmap(substream, area);

	guard(mutex)(&noirq->lock);
	if (!noirq->ring.dmabuf)
		return -ENXIO;

	/* Hold the PCM for ALSA's VMA callbacks; its runtime owns the ring. */
	pcm_file = get_file(area->vm_file);
	ret = dma_buf_mmap(noirq->ring.dmabuf, area, area->vm_pgoff);
	vma_set_file(area, pcm_file);
	fput(pcm_file);
	if (!ret)
		noirq->mmap_done = true;

	return ret;
}

static int q6asm_dai_pcm_new(struct snd_soc_component *component,
			     struct snd_soc_pcm_runtime *rtd)
{
	struct q6asm_dai_data *pdata = snd_soc_component_get_drvdata(component);
	struct snd_pcm *pcm = rtd->pcm;
	size_t size = q6asm_dai_hardware_playback.buffer_bytes_max;
	int stream_id = snd_soc_rtd_to_cpu(rtd, 0)->driver->id;
	int ret;

	if (pdata->legacy_app) {
		ret = q6asm_add_legacy_app_controls(pcm, pdata->legacy_app, stream_id);
		if (ret)
			return ret;
	}

	if (IS_ENABLED(CONFIG_SND_SOC_QDSP6_NOIRQ_PCM) &&
	    q6asm_dai_is_noirq(pdata, stream_id)) {
		struct snd_hwdep *hw;
		char name[16];

		snprintf(name, sizeof(name), "NOIRQ_%d", pcm->device);
		ret = snd_hwdep_new(pcm->card, name, Q6ASM_NOIRQ_HWDEP_BASE + pcm->device, &hw);
		if (ret)
			return ret;

		hw->iface = Q6ASM_NOIRQ_HWDEP_IFACE;
		hw->private_data = pcm;
		hw->ops.ioctl = q6asm_noirq_ioctl;
		hw->ops.ioctl_compat = q6asm_noirq_ioctl;
		return 0;
	}

	if (pdata->dma_dev != component->dev) {
		snd_pcm_lib_preallocate_pages_for_all(pcm, SNDRV_DMA_TYPE_DEV, pdata->dma_dev,
						      0, 0);
		return 0;
	}

	return snd_pcm_set_fixed_buffer_all(pcm, SNDRV_DMA_TYPE_DEV,
					    pdata->dma_dev, size);
}

static const struct snd_soc_dapm_widget q6asm_dapm_widgets[] = {
	SND_SOC_DAPM_AIF_IN("MM_DL1", "MultiMedia1 Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("MM_DL2", "MultiMedia2 Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("MM_DL3", "MultiMedia3 Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("MM_DL4", "MultiMedia4 Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("MM_DL5", "MultiMedia5 Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("MM_DL6", "MultiMedia6 Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("MM_DL7", "MultiMedia7 Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("MM_DL8", "MultiMedia8 Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("MM_DL9", "MultiMedia9 Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("MM_DL10", "MultiMedia10 Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("MM_DL11", "MultiMedia11 Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("MM_DL12", "MultiMedia12 Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("MM_DL13", "MultiMedia13 Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("MM_DL14", "MultiMedia14 Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("MM_DL15", "MultiMedia15 Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("MM_DL16", "MultiMedia16 Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("MM_UL1", "MultiMedia1 Capture", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("MM_UL2", "MultiMedia2 Capture", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("MM_UL3", "MultiMedia3 Capture", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("MM_UL4", "MultiMedia4 Capture", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("MM_UL5", "MultiMedia5 Capture", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("MM_UL6", "MultiMedia6 Capture", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("MM_UL7", "MultiMedia7 Capture", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("MM_UL8", "MultiMedia8 Capture", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("MM_UL9", "MultiMedia9 Capture", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("MM_UL10", "MultiMedia10 Capture", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("MM_UL16", "MultiMedia16 Capture", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("MM_UL17", "MultiMedia17 Capture", 0, SND_SOC_NOPM, 0, 0),
};

static const struct snd_soc_component_driver q6asm_fe_dai_component = {
	.name			= DRV_NAME,
	.open			= q6asm_dai_open,
	.hw_params		= q6asm_dai_hw_params,
	.hw_free		= q6asm_dai_pcm_hw_free,
	.close			= q6asm_dai_close,
	.prepare		= q6asm_dai_prepare,
	.trigger		= q6asm_dai_trigger,
	.ack			= q6asm_dai_ack,
	.pointer		= q6asm_dai_pointer,
	.mmap			= IS_ENABLED(CONFIG_SND_SOC_QDSP6_NOIRQ_PCM) ?
				  q6asm_dai_mmap : NULL,
	.pcm_new		= q6asm_dai_pcm_new,
	.compress_ops		= &q6asm_dai_compress_ops,
	.dapm_widgets		= q6asm_dapm_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(q6asm_dapm_widgets),
	.of_xlate_dai_name	= q6dsp_audio_ports_of_xlate_dai_name,
	.legacy_dai_naming	= 1,
};

/**
 * q6asm_legacy_acdb_id() - Get the HAL's ACDB device for a backend
 * @be: ASoC backend runtime being prepared
 * @port_id: native AFE port identifier
 * @stream: ALSA playback or capture direction
 *
 * The caller holds the ASoC PCM mutex while traversing the DPCM links.
 * Return: the selected ACDB identifier or a negative errno.
 */
int q6asm_legacy_acdb_id(struct snd_soc_pcm_runtime *be, int port_id, int stream)
{
	struct snd_soc_dpcm *dpcm;
	u32 acdb_id = 0;
	int index;

	if (stream < 0 || stream > SNDRV_PCM_STREAM_LAST)
		return -EINVAL;
	index = q6routing_legacy_port_index(port_id);
	if (index < 0)
		return index;

	for_each_dpcm_fe(be, stream, dpcm) {
		struct snd_soc_dai *dai = snd_soc_rtd_to_cpu(dpcm->fe, 0);
		struct q6asm_dai_data *data;
		u32 selected;
		int fe_id = dai->driver->id;

		if (dai->component->driver != &q6asm_fe_dai_component ||
		    fe_id < 0 || fe_id >= Q6ASM_NUM_FRONTENDS)
			continue;
		data = snd_soc_component_get_drvdata(dai->component);
		if (!data->legacy_app)
			continue;
		scoped_guard(mutex, &data->legacy_app->lock)
			selected = data->legacy_app->streams[stream][fe_id].backends[index].acdb_id;
		if (!selected)
			continue;
		if (acdb_id && acdb_id != selected)
			return -EINVAL;
		acdb_id = selected;
	}

	return acdb_id ? (int)acdb_id : -ENODATA;
}
EXPORT_SYMBOL_GPL(q6asm_legacy_acdb_id);

static const struct snd_soc_dai_driver q6asm_fe_dais_template[] = {
	Q6ASM_FEDAI_DRIVER(1),
	Q6ASM_FEDAI_DRIVER(2),
	Q6ASM_FEDAI_DRIVER(3),
	Q6ASM_FEDAI_DRIVER(4),
	Q6ASM_FEDAI_DRIVER(5),
	Q6ASM_FEDAI_DRIVER(6),
	Q6ASM_FEDAI_DRIVER(7),
	Q6ASM_FEDAI_DRIVER(8),
	Q6ASM_FEDAI_DRIVER(9),
	Q6ASM_FEDAI_DRIVER(10),
	Q6ASM_FEDAI_DRIVER(11),
	Q6ASM_FEDAI_DRIVER(12),
	Q6ASM_FEDAI_DRIVER(13),
	Q6ASM_FEDAI_DRIVER(14),
	Q6ASM_FEDAI_DRIVER(15),
	Q6ASM_FEDAI_DRIVER(16),
	Q6ASM_FEDAI_DRIVER(17),
};

static int q6asm_compr_volume_info(struct snd_kcontrol *ctl, struct snd_ctl_elem_info *info)
{
	info->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	info->count = 2;
	info->value.integer.min = 0;
	info->value.integer.max = Q6ASM_COMPR_UNITY_GAIN;
	return 0;
}

static int q6asm_compr_volume_get(struct snd_kcontrol *ctl, struct snd_ctl_elem_value *value)
{
	struct q6asm_legacy_offload *offload = snd_kcontrol_chip(ctl);

	guard(mutex)(&offload->lock);
	value->value.integer.value[0] = offload->gain[0];
	value->value.integer.value[1] = offload->gain[1];
	return 0;
}

static int q6asm_compr_volume_put(struct snd_kcontrol *ctl, struct snd_ctl_elem_value *value)
{
	struct q6asm_legacy_offload *offload = snd_kcontrol_chip(ctl);
	const long *gain = value->value.integer.value;
	struct q6asm_dai_rtd *prtd;
	int ret;

	if (gain[0] < 0 || gain[0] > Q6ASM_COMPR_UNITY_GAIN ||
	    gain[1] < 0 || gain[1] > Q6ASM_COMPR_UNITY_GAIN)
		return -EINVAL;

	guard(mutex)(&offload->lock);
	if (offload->gain[0] == gain[0] && offload->gain[1] == gain[1])
		return 0;

	prtd = offload->stream;
	if (prtd && READ_ONCE(prtd->state) == Q6ASM_STREAM_RUNNING && !READ_ONCE(prtd->next_track)) {
		ret = q6asm_set_playback_gain(prtd->audio_client, READ_ONCE(prtd->stream_id),
					    prtd->codec.ch_in, gain[0], gain[1]);
		if (ret)
			return ret;
	}

	offload->gain[0] = gain[0];
	offload->gain[1] = gain[1];
	return 1;
}

static int q6asm_compr_gapless_get(struct snd_kcontrol *ctl, struct snd_ctl_elem_value *value)
{
	struct q6asm_dai_data *pdata = snd_kcontrol_chip(ctl);

	value->value.integer.value[0] = READ_ONCE(pdata->offload_gapless);
	return 0;
}

static int q6asm_compr_gapless_put(struct snd_kcontrol *ctl, struct snd_ctl_elem_value *value)
{
	struct q6asm_dai_data *pdata = snd_kcontrol_chip(ctl);
	long enabled = value->value.integer.value[0];

	if (enabled < 0 || enabled > 1)
		return -EINVAL;

	return xchg(&pdata->offload_gapless, (bool)enabled) != enabled;
}

static const struct snd_kcontrol_new q6asm_compr_gapless_control = {
	.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
	.name = "Compress Gapless Playback",
	.info = snd_ctl_boolean_mono_info,
	.get = q6asm_compr_gapless_get,
	.put = q6asm_compr_gapless_put,
};

static int q6asm_compr_new(struct snd_soc_pcm_runtime *rtd)
{
	struct snd_soc_dai *cpu = snd_soc_rtd_to_cpu(rtd, 0);
	struct q6asm_dai_data *pdata = snd_soc_component_get_drvdata(cpu->component);
	int fe_id = cpu->driver->id;
	bool capture = snd_soc_dai_stream_valid(cpu, SNDRV_PCM_STREAM_CAPTURE);
	struct snd_kcontrol_new volume = {
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.info = q6asm_compr_volume_info,
		.get = q6asm_compr_volume_get,
		.put = q6asm_compr_volume_put,
	};
	char name[SNDRV_CTL_ELEM_ID_NAME_MAXLEN];
	struct q6asm_legacy_offload *offload;
	struct snd_kcontrol *ctl;
	int ret;

	if (pdata->legacy_app) {
		rtd->dai_link->playback_only = !capture;
		rtd->dai_link->capture_only = capture;
	}
	ret = snd_soc_new_compress(rtd);
	if (ret || !pdata->legacy_app)
		return ret;

	rtd->compr->qcom_legacy_abi = true;
	if (capture)
		return q6asm_add_legacy_app_controls(rtd->pcm, pdata->legacy_app, fe_id);

	offload = &pdata->offload[fe_id];
	mutex_init(&offload->lock);
	offload->gain[0] = Q6ASM_COMPR_UNITY_GAIN;
	offload->gain[1] = Q6ASM_COMPR_UNITY_GAIN;
	snprintf(name, sizeof(name), "Compress Playback %d Volume", rtd->id);
	volume.name = name;
	ctl = snd_ctl_new1(&volume, offload);
	if (!ctl)
		return -ENOMEM;
	ret = snd_ctl_add(rtd->card->snd_card, ctl);
	if (ret)
		return ret;

	if (fe_id == MSM_FRONTEND_DAI_MULTIMEDIA4) {
		ctl = snd_ctl_new1(&q6asm_compr_gapless_control, pdata);
		if (!ctl)
			return -ENOMEM;
		ret = snd_ctl_add(rtd->card->snd_card, ctl);
		if (ret)
			return ret;
	}

	return q6asm_add_legacy_app_controls(rtd->pcm, pdata->legacy_app, fe_id);
}

static const struct snd_soc_dai_ops q6asm_dai_ops = {
	.compress_new = q6asm_compr_new,
};

static int of_q6asm_parse_dai_data(struct device *dev,
				    struct q6asm_dai_data *pdata)
{
	struct snd_soc_dai_driver *dai_drv;
	const struct snd_soc_pcm_stream empty_stream = {};
	u32 id, dir;
	int ret, idx = 0;

	pdata->num_dais = of_get_available_child_count(dev->of_node);
	if (!pdata->num_dais) {
		dev_err(dev, "No dais found in DT\n");
		return -EINVAL;
	}

	pdata->dais = devm_kcalloc(dev, pdata->num_dais, sizeof(*dai_drv),
				   GFP_KERNEL);
	if (!pdata->dais)
		return -ENOMEM;

	for_each_available_child_of_node_scoped(dev->of_node, node) {
		ret = of_property_read_u32(node, "reg", &id);
		if (ret || id >= ARRAY_SIZE(q6asm_fe_dais_template) ||
		    !q6asm_fe_dais_template[id].name)
			return dev_err_probe(dev, -EINVAL, "invalid DAI %pOF\n", node);

		dai_drv = &pdata->dais[idx++];
		*dai_drv = q6asm_fe_dais_template[id];

		if (pdata->legacy_app && id == MSM_FRONTEND_DAI_MULTIMEDIA2) {
			dai_drv->playback.formats |= SNDRV_PCM_FMTBIT_S32_LE;
			dai_drv->capture.formats |= SNDRV_PCM_FMTBIT_S32_LE;
			dai_drv->playback.rates = Q6ASM_HIFI_RATES;
			dai_drv->capture.rates = Q6ASM_HIFI_RATES;
			dai_drv->capture.rate_max = 192000;
		}

		ret = of_property_read_u32(node, "direction", &dir);
		if (ret)
			continue;

		if (dir == Q6ASM_DAI_RX)
			dai_drv->capture = empty_stream;
		else if (dir == Q6ASM_DAI_TX)
			dai_drv->playback = empty_stream;

		if (of_property_read_bool(node, "is-compress-dai"))
			dai_drv->ops = &q6asm_dai_ops;
	}

	return 0;
}

static int q6asm_dai_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *node = dev->of_node;
	struct of_phandle_args args;
	struct q6asm_dai_data *pdata;
	int rc;

	pdata = devm_kzalloc(dev, sizeof(*pdata), GFP_KERNEL);
	if (!pdata)
		return -ENOMEM;

	pdata->dma_dev = dev;
	pdata->sid = -1;
	if (oneplus_sm8150_machine()) {
		pdata->legacy_app = devm_kzalloc(dev, sizeof(*pdata->legacy_app), GFP_KERNEL);
		if (!pdata->legacy_app)
			return -ENOMEM;
		mutex_init(&pdata->legacy_app->lock);
	}
	if (of_property_present(node, "qcom,dma-device")) {
		if (of_property_present(node, "iommus"))
			return dev_err_probe(dev, -EINVAL, "conflicting audio DMA owners\n");

		pdata->dma_dev = q6dsp_dma_get_device(dev);
		if (IS_ERR(pdata->dma_dev))
			return dev_err_probe(dev, PTR_ERR(pdata->dma_dev),
					     "failed to get audio DMA device\n");
	} else if (!of_parse_phandle_with_fixed_args(node, "iommus", 1, 0, &args)) {
		pdata->sid = args.args[0] & SID_MASK_DEFAULT;
		of_node_put(args.np);
	}

	dev_set_drvdata(dev, pdata);

	rc = of_q6asm_parse_dai_data(dev, pdata);
	if (rc)
		return rc;

	return devm_snd_soc_register_component(dev, &q6asm_fe_dai_component,
					       pdata->dais, pdata->num_dais);
}

#ifdef CONFIG_OF
static const struct of_device_id q6asm_dai_device_id[] = {
	{ .compatible = "qcom,q6asm-dais" },
	{ .compatible = "" },
};
MODULE_DEVICE_TABLE(of, q6asm_dai_device_id);
#endif

static struct platform_driver q6asm_dai_platform_driver = {
	.driver = {
		.name = "q6asm-dai",
		.of_match_table = of_match_ptr(q6asm_dai_device_id),
	},
	.probe = q6asm_dai_probe,
};
module_platform_driver(q6asm_dai_platform_driver);

MODULE_DESCRIPTION("Q6ASM dai driver");
MODULE_LICENSE("GPL v2");
MODULE_IMPORT_NS("DMA_BUF");
