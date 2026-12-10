// SPDX-License-Identifier: GPL-2.0-only

#include <dt-bindings/sound/qcom,q6afe.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/hrtimer.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>

#include "q6afe.h"
#include "q6afe-proxy.h"
#include "q6dsp-dma.h"

#define Q6AFE_PROXY_TIMEOUT_MS		1000
#define Q6AFE_PROXY_MAX_PERIOD_BYTES	12288
#define Q6AFE_PROXY_MAX_PERIODS		384

#define Q6AFE_PROXY_RATES (SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000 | SNDRV_PCM_RATE_48000)

struct q6afe_proxy_device {
	struct device *dma_dev;
	unsigned int rx_channels;
};

struct q6afe_proxy_pcm {
	struct snd_pcm_substream *substream;
	struct q6afe_port *port;
	struct q6afe_proxy_events events;
	struct q6afe_proxy_buffer mapping;
	struct work_struct transfer_work;
	struct hrtimer timer;
	struct completion transfer_done;
	spinlock_t event_lock;
	ktime_t interval;
	snd_pcm_uframes_t position;
	u32 token;
	int transfer_status;
	bool running;
	bool port_started;
	bool subscribed;
	bool dsp_stopped;
};

static const struct snd_pcm_hardware q6afe_proxy_hardware = {
	.info = SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_MMAP_VALID |
		SNDRV_PCM_INFO_INTERLEAVED | SNDRV_PCM_INFO_BLOCK_TRANSFER |
		SNDRV_PCM_INFO_NO_REWINDS,
	.formats = SNDRV_PCM_FMTBIT_S16_LE,
	.rates = Q6AFE_PROXY_RATES,
	.rate_min = 8000,
	.rate_max = 48000,
	.channels_min = 1,
	.channels_max = 8,
	.buffer_bytes_max = Q6AFE_PROXY_MAX_PERIOD_BYTES * Q6AFE_PROXY_MAX_PERIODS,
	.period_bytes_min = 256,
	.period_bytes_max = Q6AFE_PROXY_MAX_PERIOD_BYTES,
	.periods_min = 4,
	.periods_max = Q6AFE_PROXY_MAX_PERIODS,
};

static struct q6afe_proxy_pcm *q6afe_proxy_runtime(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);

	return rtd->dai_link->no_pcm ? NULL : substream->runtime->private_data;
}

static void q6afe_proxy_event(struct q6afe_proxy_events *events, u32 token, int status)
{
	struct q6afe_proxy_pcm *pcm = container_of(events, struct q6afe_proxy_pcm, events);

	guard(spinlock_irqsave)(&pcm->event_lock);
	if (!token)
		WRITE_ONCE(pcm->dsp_stopped, true);
	else if (token != pcm->token)
		return;
	pcm->transfer_status = status;
	complete(&pcm->transfer_done);
}

static void q6afe_proxy_period(struct work_struct *work)
{
	struct q6afe_proxy_pcm *pcm = container_of(work, struct q6afe_proxy_pcm, transfer_work);
	struct snd_pcm_substream *substream = pcm->substream;
	struct snd_pcm_runtime *runtime = substream->runtime;
	bool playback = substream->stream == SNDRV_PCM_STREAM_PLAYBACK;
	snd_pcm_sframes_t avail;
	u32 token = q6afe_proxy_next_token();
	size_t offset;
	int ret;

	scoped_guard(pcm_stream_lock_irqsave, substream) {
		if (!pcm->running)
			return;
		if (READ_ONCE(pcm->dsp_stopped))
			goto xrun;
		avail = playback ? snd_pcm_playback_hw_avail(runtime) :
				   snd_pcm_capture_hw_avail(runtime);
		if (avail < (snd_pcm_sframes_t)runtime->period_size)
			return;
		offset = frames_to_bytes(runtime, pcm->position);
	}
	scoped_guard(spinlock_irqsave, &pcm->event_lock) {
		if (pcm->dsp_stopped)
			goto xrun;
		reinit_completion(&pcm->transfer_done);
		pcm->token = token;
	}

	dma_wmb();
	ret = q6afe_proxy_transfer(pcm->port, &pcm->mapping, offset,
				   snd_pcm_lib_period_bytes(substream), token);
	if (ret || !wait_for_completion_timeout(&pcm->transfer_done,
						msecs_to_jiffies(Q6AFE_PROXY_TIMEOUT_MS)))
		goto xrun;
	if (READ_ONCE(pcm->transfer_status))
		goto xrun;

	dma_rmb();
	scoped_guard(pcm_stream_lock_irqsave, substream) {
		if (pcm->running) {
			pcm->position += runtime->period_size;
			if (pcm->position == runtime->buffer_size)
				pcm->position = 0;
			snd_pcm_period_elapsed_under_stream_lock(substream);
		}
	}
	return;

xrun:
	snd_pcm_stop_xrun(substream);
}

static enum hrtimer_restart q6afe_proxy_tick(struct hrtimer *timer)
{
	struct q6afe_proxy_pcm *pcm = container_of(timer, struct q6afe_proxy_pcm, timer);

	if (!READ_ONCE(pcm->running))
		return HRTIMER_NORESTART;
	queue_work(system_highpri_wq, &pcm->transfer_work);
	hrtimer_forward_now(timer, pcm->interval);
	return HRTIMER_RESTART;
}

static int q6afe_proxy_open(struct snd_soc_component *component,
			    struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct q6afe_proxy_pcm *pcm __free(kfree) = NULL;
	int id = substream->stream == SNDRV_PCM_STREAM_PLAYBACK ? AFE_PCM_TX : AFE_PCM_RX;
	int ret;

	if (rtd->dai_link->no_pcm)
		return 0;
	pcm = kzalloc_obj(*pcm);
	if (!pcm)
		return -ENOMEM;
	ret = snd_soc_set_runtime_hwparams(substream, &q6afe_proxy_hardware);
	if (ret)
		return ret;
	ret = snd_pcm_hw_constraint_integer(substream->runtime, SNDRV_PCM_HW_PARAM_PERIODS);
	if (ret)
		return ret;
	hrtimer_setup(&pcm->timer, q6afe_proxy_tick, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	INIT_WORK(&pcm->transfer_work, q6afe_proxy_period);
	init_completion(&pcm->transfer_done);
	spin_lock_init(&pcm->event_lock);
	pcm->events.notify = q6afe_proxy_event;
	pcm->substream = substream;
	pcm->port = q6afe_port_get_from_id(component->dev, id);
	if (IS_ERR(pcm->port))
		return PTR_ERR(pcm->port);
	substream->runtime->private_data = no_free_ptr(pcm);
	return 0;
}

static int q6afe_proxy_sync_stop(struct snd_soc_component *component,
				 struct snd_pcm_substream *substream)
{
	struct q6afe_proxy_pcm *pcm = q6afe_proxy_runtime(substream);

	if (pcm) {
		WRITE_ONCE(pcm->running, false);
		hrtimer_cancel(&pcm->timer);
		cancel_work_sync(&pcm->transfer_work);
	}

	return 0;
}

static int q6afe_proxy_stop_port(struct q6afe_proxy_pcm *pcm)
{
	int ret = 0, err;

	if (pcm->port_started) {
		ret = q6afe_port_stop(pcm->port);
		if (!ret)
			pcm->port_started = false;
	}
	if (pcm->subscribed) {
		err = q6afe_proxy_unsubscribe(pcm->port);
		pcm->subscribed = false;
		ret = ret ?: err;
	}

	return ret;
}

static int q6afe_proxy_hw_free(struct snd_soc_component *component,
			       struct snd_pcm_substream *substream)
{
	struct q6afe_proxy_pcm *pcm = q6afe_proxy_runtime(substream);
	struct snd_dma_buffer buffer;
	int ret, err;

	if (!pcm)
		return 0;
	q6afe_proxy_sync_stop(component, substream);
	ret = q6afe_proxy_stop_port(pcm);
	err = q6afe_proxy_unmap(pcm->port, &pcm->mapping);
	if (!err)
		return ret;

	if (snd_pcm_lib_detach_pages(substream, &buffer))
		return err;
	q6dsp_dma_release_lease(pcm->mapping.lease, &buffer);
	pcm->mapping = (struct q6afe_proxy_buffer) {};
	return ret ?: err;
}

static int q6afe_proxy_close(struct snd_soc_component *component,
			     struct snd_pcm_substream *substream)
{
	struct q6afe_proxy_pcm *pcm = q6afe_proxy_runtime(substream);
	int ret;

	if (!pcm)
		return 0;
	ret = q6afe_proxy_hw_free(component, substream);
	q6afe_port_put(pcm->port);
	substream->runtime->private_data = NULL;
	kfree(pcm);

	return ret;
}

static int q6afe_proxy_prepare(struct snd_soc_component *component,
			       struct snd_pcm_substream *substream)
{
	struct q6afe_proxy_pcm *pcm = q6afe_proxy_runtime(substream);
	struct snd_pcm_runtime *runtime = substream->runtime;
	size_t period_bytes = snd_pcm_lib_period_bytes(substream);
	size_t buffer_bytes = snd_pcm_lib_buffer_bytes(substream);
	int ret;

	if (!pcm)
		return 0;
	if (!period_bytes || period_bytes > U16_MAX || buffer_bytes % period_bytes)
		return -EINVAL;
	q6afe_proxy_sync_stop(component, substream);
	ret = q6afe_proxy_stop_port(pcm);
	if (ret)
		return ret;
	if (!pcm->mapping.lease) {
		ret = q6afe_proxy_map(pcm->port, &pcm->mapping, runtime->dma_addr,
				      PAGE_ALIGN(buffer_bytes));
		if (ret)
			return ret;
	}
	if (!pcm->mapping.handle)
		return -EIO;
	pcm->interval = ns_to_ktime(div_u64((u64)runtime->period_size * NSEC_PER_SEC,
					   runtime->rate));
	pcm->position = 0;
	pcm->dsp_stopped = false;
	ret = q6afe_proxy_subscribe(pcm->port, &pcm->events);
	if (ret)
		return ret;
	pcm->subscribed = true;
	pcm->port_started = true;
	ret = q6afe_proxy_start(pcm->port, runtime->rate, runtime->channels, period_bytes);
	if (ret)
		q6afe_proxy_stop_port(pcm);

	return ret;
}

static int q6afe_proxy_trigger(struct snd_soc_component *component,
			       struct snd_pcm_substream *substream, int cmd)
{
	struct q6afe_proxy_pcm *pcm = q6afe_proxy_runtime(substream);

	if (!pcm)
		return 0;
	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
		WRITE_ONCE(pcm->running, true);
		hrtimer_start(&pcm->timer, 0, HRTIMER_MODE_REL);
		return 0;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
		WRITE_ONCE(pcm->running, false);
		return 0;
	default:
		return -EINVAL;
	}
}

static snd_pcm_uframes_t q6afe_proxy_pointer(struct snd_soc_component *component,
					     struct snd_pcm_substream *substream)
{
	struct q6afe_proxy_pcm *pcm = q6afe_proxy_runtime(substream);

	return pcm ? pcm->position : 0;
}

static int q6afe_proxy_pcm_new(struct snd_soc_component *component,
			       struct snd_soc_pcm_runtime *rtd)
{
	struct q6afe_proxy_device *data = snd_soc_component_get_drvdata(component);

	if (rtd->dai_link->no_pcm)
		return 0;

	return snd_pcm_set_managed_buffer_all(rtd->pcm, SNDRV_DMA_TYPE_DEV,
					      data->dma_dev, 0,
					      q6afe_proxy_hardware.buffer_bytes_max);
}

int q6afe_proxy_be_fixup(struct snd_soc_pcm_runtime *rtd, struct snd_pcm_hw_params *params)
{
	struct snd_soc_dai *cpu = snd_soc_rtd_to_cpu(rtd, 0);
	struct q6afe_proxy_device *data = snd_soc_component_get_drvdata(cpu->component);
	struct snd_interval *channels = hw_param_interval(params, SNDRV_PCM_HW_PARAM_CHANNELS);
	struct snd_interval *rate = hw_param_interval(params, SNDRV_PCM_HW_PARAM_RATE);

	rate->min = rate->max = 48000;
	channels->min = channels->max = cpu->id == AFE_PCM_RX ? READ_ONCE(data->rx_channels) : 2;
	snd_mask_none(hw_param_mask(params, SNDRV_PCM_HW_PARAM_FORMAT));
	snd_mask_set_format(hw_param_mask(params, SNDRV_PCM_HW_PARAM_FORMAT), SNDRV_PCM_FORMAT_S16_LE);

	return 0;
}
EXPORT_SYMBOL_GPL(q6afe_proxy_be_fixup);

static int q6afe_proxy_channels_get(struct snd_kcontrol *ctl, struct snd_ctl_elem_value *value)
{
	struct q6afe_proxy_device *data = snd_soc_component_get_drvdata(snd_kcontrol_chip(ctl));

	value->value.enumerated.item[0] = READ_ONCE(data->rx_channels) - 2;
	return 0;
}

static int q6afe_proxy_channels_put(struct snd_kcontrol *ctl, struct snd_ctl_elem_value *value)
{
	struct q6afe_proxy_device *data = snd_soc_component_get_drvdata(snd_kcontrol_chip(ctl));
	const struct soc_enum *e = (void *)ctl->private_value;
	unsigned int index = value->value.enumerated.item[0];

	if (index >= e->items)
		return -EINVAL;
	return xchg(&data->rx_channels, index + 2) != index + 2;
}

static const char * const q6afe_proxy_channel_names[] = {
	"Two", "Three", "Four", "Five", "Six", "Seven", "Eight",
};

static SOC_ENUM_SINGLE_EXT_DECL(q6afe_proxy_channels, q6afe_proxy_channel_names);

static const struct snd_kcontrol_new q6afe_proxy_controls[] = {
	SOC_ENUM_EXT("PROXY_RX Channels", q6afe_proxy_channels,
		     q6afe_proxy_channels_get, q6afe_proxy_channels_put),
};

static const struct snd_soc_dapm_route q6afe_proxy_routes[] = {
	{ "AFE PCM RX Playback", NULL, "AFE_PCM_RX" },
	{ "AFE_PCM_TX", NULL, "AFE PCM TX Capture" },
};

#define Q6AFE_PROXY_STREAM(label) {				\
	.stream_name = label,					\
	.channels_min = 1,					\
	.channels_max = 8,					\
	.rates = Q6AFE_PROXY_RATES,				\
	.formats = SNDRV_PCM_FMTBIT_S16_LE,			\
}

static struct snd_soc_dai_driver q6afe_proxy_dais[] = {
	{
		.id = AFE_PCM_RX,
		.name = "afe-pcm-rx",
		.playback = Q6AFE_PROXY_STREAM("AFE PCM RX Playback"),
	}, {
		.id = AFE_PCM_TX,
		.name = "afe-pcm-tx",
		.capture = Q6AFE_PROXY_STREAM("AFE PCM TX Capture"),
	}, {
		.id = AFE_PROXY_PLAYBACK,
		.name = "afe-proxy-playback",
		.playback = Q6AFE_PROXY_STREAM("AFE Proxy Playback"),
	}, {
		.id = AFE_PROXY_CAPTURE,
		.name = "afe-proxy-capture",
		.capture = Q6AFE_PROXY_STREAM("AFE Proxy Capture"),
	},
};

static int q6afe_proxy_xlate(struct snd_soc_component *component,
			     const struct of_phandle_args *args, const char **name)
{
	unsigned int i;

	if (args->args_count != 1)
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(q6afe_proxy_dais); i++) {
		if (q6afe_proxy_dais[i].id == args->args[0]) {
			*name = q6afe_proxy_dais[i].name;
			return 0;
		}
	}

	return -EINVAL;
}

static const struct snd_soc_component_driver q6afe_proxy_component = {
	.name = "q6afe-proxy",
	.probe_order = SND_SOC_COMP_ORDER_LAST,
	.controls = q6afe_proxy_controls,
	.num_controls = ARRAY_SIZE(q6afe_proxy_controls),
	.dapm_routes = q6afe_proxy_routes,
	.num_dapm_routes = ARRAY_SIZE(q6afe_proxy_routes),
	.of_xlate_dai_name = q6afe_proxy_xlate,
	.pcm_new = q6afe_proxy_pcm_new,
	.open = q6afe_proxy_open,
	.close = q6afe_proxy_close,
	.prepare = q6afe_proxy_prepare,
	.hw_free = q6afe_proxy_hw_free,
	.trigger = q6afe_proxy_trigger,
	.sync_stop = q6afe_proxy_sync_stop,
	.pointer = q6afe_proxy_pointer,
};

static int q6afe_proxy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct q6afe_proxy_device *data;

	data = devm_kzalloc(dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;
	data->dma_dev = q6dsp_dma_get_device(dev);
	if (IS_ERR(data->dma_dev))
		return dev_err_probe(dev, PTR_ERR(data->dma_dev), "failed to get audio DMA device\n");
	data->rx_channels = 2;
	platform_set_drvdata(pdev, data);

	return devm_snd_soc_register_component(dev, &q6afe_proxy_component,
					      q6afe_proxy_dais, ARRAY_SIZE(q6afe_proxy_dais));
}

static const struct of_device_id q6afe_proxy_of_match[] = {
	{ .compatible = "qcom,q6afe-proxy" },
	{ .compatible = "" }
};
MODULE_DEVICE_TABLE(of, q6afe_proxy_of_match);

static struct platform_driver q6afe_proxy_driver = {
	.probe = q6afe_proxy_probe,
	.driver = {
		.name = "q6afe-proxy",
		.of_match_table = q6afe_proxy_of_match,
	},
};
module_platform_driver(q6afe_proxy_driver);

MODULE_DESCRIPTION("Qualcomm QDSP6 AFE real-time proxy PCM");
MODULE_LICENSE("GPL");
