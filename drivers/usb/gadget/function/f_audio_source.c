// SPDX-License-Identifier: GPL-2.0
/*
 * Gadget Function Driver for USB audio source device
 *
 * Copyright (C) 2012 Google, Inc.
 */

#include <linux/configfs.h>
#include <linux/device.h>
#include <linux/kref.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm_qos.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/usb/android_configfs_uevent.h>
#include <linux/usb/audio.h>
#include <linux/usb/ch9.h>
#include <linux/usb/composite.h>
#include <sound/core.h>
#include <sound/initval.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>

#define SAMPLE_RATE		44100
#define FRAMES_PER_MSEC		(SAMPLE_RATE / 1000)

#define IN_EP_MAX_PACKET_SIZE	256

/* Number of requests to allocate */
#define IN_EP_REQ_COUNT		4

#define AUDIO_AC_INTERFACE	0
#define AUDIO_AS_INTERFACE	1
#define AUDIO_NUM_INTERFACES	2
#define MAX_INST_NAME_LEN	40

static DEFINE_MUTEX(audio_desc_lock);

/* B.3.1  Standard AC Interface Descriptor */
static struct usb_interface_descriptor ac_interface_desc = {
	.bLength =		USB_DT_INTERFACE_SIZE,
	.bDescriptorType =	USB_DT_INTERFACE,
	.bNumEndpoints =	0,
	.bInterfaceClass =	USB_CLASS_AUDIO,
	.bInterfaceSubClass =	USB_SUBCLASS_AUDIOCONTROL,
};

DECLARE_UAC_AC_HEADER_DESCRIPTOR(2);

#define UAC_DT_AC_HEADER_LENGTH	UAC_DT_AC_HEADER_SIZE(AUDIO_NUM_INTERFACES)
/* 1 input terminal, 1 output terminal and 1 feature unit */
#define UAC_DT_TOTAL_LENGTH (UAC_DT_AC_HEADER_LENGTH \
	+ UAC_DT_INPUT_TERMINAL_SIZE + UAC_DT_OUTPUT_TERMINAL_SIZE \
	+ UAC_DT_FEATURE_UNIT_SIZE(0))

/* B.3.2  Class-Specific AC Interface Descriptor */
static struct uac1_ac_header_descriptor_2 ac_header_desc = {
	.bLength =		UAC_DT_AC_HEADER_LENGTH,
	.bDescriptorType =	USB_DT_CS_INTERFACE,
	.bDescriptorSubtype =	UAC_HEADER,
	.bcdADC =		cpu_to_le16(0x0100),
	.wTotalLength =		cpu_to_le16(UAC_DT_TOTAL_LENGTH),
	.bInCollection =	AUDIO_NUM_INTERFACES,
	.baInterfaceNr = {
		[0] =		AUDIO_AC_INTERFACE,
		[1] =		AUDIO_AS_INTERFACE,
	},
};

#define INPUT_TERMINAL_ID	1
static struct uac_input_terminal_descriptor input_terminal_desc = {
	.bLength =		UAC_DT_INPUT_TERMINAL_SIZE,
	.bDescriptorType =	USB_DT_CS_INTERFACE,
	.bDescriptorSubtype =	UAC_INPUT_TERMINAL,
	.bTerminalID =		INPUT_TERMINAL_ID,
	.wTerminalType =	cpu_to_le16(UAC_INPUT_TERMINAL_MICROPHONE),
	.bAssocTerminal =	0,
	.bNrChannels =		2,
	.wChannelConfig =	cpu_to_le16(0x3),
};

DECLARE_UAC_FEATURE_UNIT_DESCRIPTOR(0);

#define FEATURE_UNIT_ID		2
static struct uac_feature_unit_descriptor_0 feature_unit_desc = {
	.bLength =		UAC_DT_FEATURE_UNIT_SIZE(0),
	.bDescriptorType =	USB_DT_CS_INTERFACE,
	.bDescriptorSubtype =	UAC_FEATURE_UNIT,
	.bUnitID =		FEATURE_UNIT_ID,
	.bSourceID =		INPUT_TERMINAL_ID,
	.bControlSize =		2,
};

#define OUTPUT_TERMINAL_ID	3
static struct uac1_output_terminal_descriptor output_terminal_desc = {
	.bLength =		UAC_DT_OUTPUT_TERMINAL_SIZE,
	.bDescriptorType =	USB_DT_CS_INTERFACE,
	.bDescriptorSubtype =	UAC_OUTPUT_TERMINAL,
	.bTerminalID =		OUTPUT_TERMINAL_ID,
	.wTerminalType =	cpu_to_le16(UAC_TERMINAL_STREAMING),
	.bAssocTerminal =	FEATURE_UNIT_ID,
	.bSourceID =		FEATURE_UNIT_ID,
};

/* B.4.1  Standard AS Interface Descriptor */
static struct usb_interface_descriptor as_interface_alt_0_desc = {
	.bLength =		USB_DT_INTERFACE_SIZE,
	.bDescriptorType =	USB_DT_INTERFACE,
	.bAlternateSetting =	0,
	.bNumEndpoints =	0,
	.bInterfaceClass =	USB_CLASS_AUDIO,
	.bInterfaceSubClass =	USB_SUBCLASS_AUDIOSTREAMING,
};

static struct usb_interface_descriptor as_interface_alt_1_desc = {
	.bLength =		USB_DT_INTERFACE_SIZE,
	.bDescriptorType =	USB_DT_INTERFACE,
	.bAlternateSetting =	1,
	.bNumEndpoints =	1,
	.bInterfaceClass =	USB_CLASS_AUDIO,
	.bInterfaceSubClass =	USB_SUBCLASS_AUDIOSTREAMING,
};

/* B.4.2  Class-Specific AS Interface Descriptor */
static struct uac1_as_header_descriptor as_header_desc = {
	.bLength =		UAC_DT_AS_HEADER_SIZE,
	.bDescriptorType =	USB_DT_CS_INTERFACE,
	.bDescriptorSubtype =	UAC_AS_GENERAL,
	.bTerminalLink =	INPUT_TERMINAL_ID,
	.bDelay =		1,
	.wFormatTag =		cpu_to_le16(UAC_FORMAT_TYPE_I_PCM),
};

DECLARE_UAC_FORMAT_TYPE_I_DISCRETE_DESC(1);

static struct uac_format_type_i_discrete_descriptor_1 as_type_i_desc = {
	.bLength =		UAC_FORMAT_TYPE_I_DISCRETE_DESC_SIZE(1),
	.bDescriptorType =	USB_DT_CS_INTERFACE,
	.bDescriptorSubtype =	UAC_FORMAT_TYPE,
	.bFormatType =		UAC_FORMAT_TYPE_I,
	.bNrChannels =		2,
	.bSubframeSize =	2,
	.bBitResolution =	16,
	.bSamFreqType =		1,
	.tSamFreq = {
		{
			SAMPLE_RATE & 0xff,
			(SAMPLE_RATE >> 8) & 0xff,
			(SAMPLE_RATE >> 16) & 0xff,
		},
	},
};

/* Standard ISO IN Endpoint Descriptor for full-speed */
static struct usb_endpoint_descriptor fs_as_in_ep_desc = {
	.bLength =		USB_DT_ENDPOINT_AUDIO_SIZE,
	.bDescriptorType =	USB_DT_ENDPOINT,
	.bEndpointAddress =	USB_DIR_IN,
	.bmAttributes =		USB_ENDPOINT_SYNC_SYNC | USB_ENDPOINT_XFER_ISOC,
	.wMaxPacketSize =	cpu_to_le16(IN_EP_MAX_PACKET_SIZE),
	.bInterval =		1, /* poll once per millisecond */
};

/* Standard ISO IN Endpoint Descriptor for high-speed */
static struct usb_endpoint_descriptor hs_as_in_ep_desc = {
	.bLength =		USB_DT_ENDPOINT_AUDIO_SIZE,
	.bDescriptorType =	USB_DT_ENDPOINT,
	.bEndpointAddress =	USB_DIR_IN,
	.bmAttributes =		USB_ENDPOINT_SYNC_SYNC | USB_ENDPOINT_XFER_ISOC,
	.wMaxPacketSize =	cpu_to_le16(IN_EP_MAX_PACKET_SIZE),
	.bInterval =		4, /* poll once per millisecond */
};

/* Standard ISO IN Endpoint Descriptor for SuperSpeed */
static struct usb_endpoint_descriptor ss_as_in_ep_desc = {
	.bLength =		USB_DT_ENDPOINT_AUDIO_SIZE,
	.bDescriptorType =	USB_DT_ENDPOINT,
	.bEndpointAddress =	USB_DIR_IN,
	.bmAttributes =		USB_ENDPOINT_SYNC_SYNC | USB_ENDPOINT_XFER_ISOC,
	.wMaxPacketSize =	cpu_to_le16(IN_EP_MAX_PACKET_SIZE),
	.bInterval =		4, /* poll once per millisecond */
};

static struct usb_ss_ep_comp_descriptor ss_as_in_ep_comp_desc = {
	.bLength =		USB_DT_SS_EP_COMP_SIZE,
	.bDescriptorType =	USB_DT_SS_ENDPOINT_COMP,
	.bMaxBurst =		0,
	.bmAttributes =		0,
	.wBytesPerInterval =	cpu_to_le16(IN_EP_MAX_PACKET_SIZE),
};

/* Class-specific AS ISO IN Endpoint Descriptor */
static struct uac_iso_endpoint_descriptor as_iso_in_desc = {
	.bLength =		UAC_ISO_ENDPOINT_DESC_SIZE,
	.bDescriptorType =	USB_DT_CS_ENDPOINT,
	.bDescriptorSubtype =	UAC_EP_GENERAL,
	.bmAttributes =		1,
	.bLockDelayUnits =	1,
	.wLockDelay =		cpu_to_le16(1),
};

static struct usb_descriptor_header *fs_audio_desc[] = {
	(struct usb_descriptor_header *)&ac_interface_desc,
	(struct usb_descriptor_header *)&ac_header_desc,

	(struct usb_descriptor_header *)&input_terminal_desc,
	(struct usb_descriptor_header *)&output_terminal_desc,
	(struct usb_descriptor_header *)&feature_unit_desc,

	(struct usb_descriptor_header *)&as_interface_alt_0_desc,
	(struct usb_descriptor_header *)&as_interface_alt_1_desc,
	(struct usb_descriptor_header *)&as_header_desc,

	(struct usb_descriptor_header *)&as_type_i_desc,

	(struct usb_descriptor_header *)&fs_as_in_ep_desc,
	(struct usb_descriptor_header *)&as_iso_in_desc,
	NULL,
};

static struct usb_descriptor_header *hs_audio_desc[] = {
	(struct usb_descriptor_header *)&ac_interface_desc,
	(struct usb_descriptor_header *)&ac_header_desc,

	(struct usb_descriptor_header *)&input_terminal_desc,
	(struct usb_descriptor_header *)&output_terminal_desc,
	(struct usb_descriptor_header *)&feature_unit_desc,

	(struct usb_descriptor_header *)&as_interface_alt_0_desc,
	(struct usb_descriptor_header *)&as_interface_alt_1_desc,
	(struct usb_descriptor_header *)&as_header_desc,

	(struct usb_descriptor_header *)&as_type_i_desc,

	(struct usb_descriptor_header *)&hs_as_in_ep_desc,
	(struct usb_descriptor_header *)&as_iso_in_desc,
	NULL,
};

static struct usb_descriptor_header *ss_audio_desc[] = {
	(struct usb_descriptor_header *)&ac_interface_desc,
	(struct usb_descriptor_header *)&ac_header_desc,

	(struct usb_descriptor_header *)&input_terminal_desc,
	(struct usb_descriptor_header *)&output_terminal_desc,
	(struct usb_descriptor_header *)&feature_unit_desc,

	(struct usb_descriptor_header *)&as_interface_alt_0_desc,
	(struct usb_descriptor_header *)&as_interface_alt_1_desc,
	(struct usb_descriptor_header *)&as_header_desc,

	(struct usb_descriptor_header *)&as_type_i_desc,

	(struct usb_descriptor_header *)&ss_as_in_ep_desc,
	(struct usb_descriptor_header *)&ss_as_in_ep_comp_desc,
	(struct usb_descriptor_header *)&as_iso_in_desc,
	NULL,
};

static const struct snd_pcm_hardware audio_hw_info = {
	.info =			SNDRV_PCM_INFO_MMAP |
				SNDRV_PCM_INFO_MMAP_VALID |
				SNDRV_PCM_INFO_BATCH |
				SNDRV_PCM_INFO_INTERLEAVED |
				SNDRV_PCM_INFO_BLOCK_TRANSFER,

	.formats =		SNDRV_PCM_FMTBIT_S16_LE,
	.channels_min =		2,
	.channels_max =		2,
	.rate_min =		SAMPLE_RATE,
	.rate_max =		SAMPLE_RATE,

	.buffer_bytes_max =	1024 * 1024,
	.period_bytes_min =	64,
	.period_bytes_max =	512 * 1024,
	.periods_min =		2,
	.periods_max =		1024,
};

struct audio_source_instance {
	struct usb_function_instance func_inst;
	struct mutex lock;
	char *name;
	int card;
	int device;
	struct device *audio_device;
};

struct audio_dev {
	struct usb_function func;
	struct kref ref;
	struct snd_card *card;
	struct snd_pcm *pcm;
	struct snd_pcm_substream *substream;

	struct list_head idle_reqs;
	struct usb_ep *in_ep;
	u8 ac_intf;
	u8 as_intf;
	bool ep_enabled;

	spinlock_t lock;

	/* Beginning, end and current position in PCM buffer */
	u8 *buffer_start;
	u8 *buffer_end;
	u8 *buffer_pos;

	/* Byte size of a period and bytes sent since last elapsed event */
	unsigned int period;
	unsigned int period_offset;

	/* Stream start timestamp and total frames sent since start */
	ktime_t start_time;
	s64 frames_sent;

	struct pm_qos_request pm_qos;
};

static inline struct audio_dev *func_to_audio(struct usb_function *f)
{
	return container_of(f, struct audio_dev, func);
}

static inline struct audio_source_instance *
to_audio_source_instance(struct config_item *item)
{
	return container_of(to_config_group(item),
			    struct audio_source_instance, func_inst.group);
}

static inline struct audio_source_instance *
to_fi_audio_source(const struct usb_function_instance *fi)
{
	return container_of(fi, struct audio_source_instance, func_inst);
}

static void audio_dev_release(struct kref *ref)
{
	struct audio_dev *audio = container_of(ref, struct audio_dev, ref);

	kfree(audio);
}

static void audio_card_free(struct snd_card *card)
{
	struct audio_dev *audio = card->private_data;

	if (audio)
		kref_put(&audio->ref, audio_dev_release);
}

static struct usb_request *audio_request_new(struct usb_ep *ep, int buffer_size)
{
	struct usb_request *req = usb_ep_alloc_request(ep, GFP_KERNEL);

	if (!req)
		return NULL;

	req->buf = kmalloc(buffer_size, GFP_KERNEL);
	if (!req->buf) {
		usb_ep_free_request(ep, req);
		return NULL;
	}
	req->length = buffer_size;
	return req;
}

static void audio_request_free(struct usb_request *req, struct usb_ep *ep)
{
	if (!req)
		return;

	kfree(req->buf);
	usb_ep_free_request(ep, req);
}

static void audio_req_put(struct audio_dev *audio, struct usb_request *req)
{
	unsigned long flags;

	spin_lock_irqsave(&audio->lock, flags);
	list_add_tail(&req->list, &audio->idle_reqs);
	spin_unlock_irqrestore(&audio->lock, flags);
}

static struct usb_request *audio_req_get(struct audio_dev *audio)
{
	struct usb_request *req = NULL;
	unsigned long flags;

	spin_lock_irqsave(&audio->lock, flags);
	if (!list_empty(&audio->idle_reqs)) {
		req = list_first_entry(&audio->idle_reqs, struct usb_request,
				       list);
		list_del(&req->list);
	}
	spin_unlock_irqrestore(&audio->lock, flags);
	return req;
}

/* Send the appropriate number of packets to match the stream bitrate */
static void audio_send(struct audio_dev *audio)
{
	for (;;) {
		struct snd_pcm_runtime *runtime;
		struct usb_request *req;
		struct usb_ep *ep;
		unsigned long flags;
		unsigned int length, length1, length2;
		s64 msecs, frames, sent_frames;
		bool more;
		int ret;

		spin_lock_irqsave(&audio->lock, flags);
		if (!audio->substream || !audio->buffer_pos ||
		    !audio->in_ep || !audio->ep_enabled) {
			spin_unlock_irqrestore(&audio->lock, flags);
			return;
		}

		runtime = audio->substream->runtime;
		msecs = div_s64(ktime_to_ns(ktime_sub(ktime_get(),
						      audio->start_time)),
				NSEC_PER_MSEC);
		frames = div_s64(msecs * SAMPLE_RATE, MSEC_PER_SEC);

		/*
		 * Drop stale frames if playback falls far behind rather than
		 * bursting packets faster than the nominal stream rate.
		 */
		if (frames - audio->frames_sent > 10 * FRAMES_PER_MSEC)
			audio->frames_sent = frames - FRAMES_PER_MSEC;

		frames -= audio->frames_sent;
		if (frames <= 0)
			frames = FRAMES_PER_MSEC;

		if (list_empty(&audio->idle_reqs)) {
			spin_unlock_irqrestore(&audio->lock, flags);
			return;
		}

		req = list_first_entry(&audio->idle_reqs, struct usb_request,
				       list);
		list_del(&req->list);

		length = frames_to_bytes(runtime, frames);
		if (length > IN_EP_MAX_PACKET_SIZE)
			length = IN_EP_MAX_PACKET_SIZE;

		if (audio->buffer_pos + length > audio->buffer_end)
			length1 = audio->buffer_end - audio->buffer_pos;
		else
			length1 = length;

		memcpy(req->buf, audio->buffer_pos, length1);
		if (length1 < length) {
			length2 = length - length1;
			memcpy((u8 *)req->buf + length1, audio->buffer_start,
			       length2);
			audio->buffer_pos = audio->buffer_start + length2;
		} else {
			audio->buffer_pos += length1;
			if (audio->buffer_pos >= audio->buffer_end)
				audio->buffer_pos = audio->buffer_start;
		}

		req->length = length;
		sent_frames = bytes_to_frames(runtime, length);
		audio->frames_sent += sent_frames;
		more = frames > sent_frames;
		ep = audio->in_ep;
		spin_unlock_irqrestore(&audio->lock, flags);

		ret = usb_ep_queue(ep, req, GFP_ATOMIC);
		if (ret < 0) {
			pr_err("audio_source: usb_ep_queue failed: %d\n", ret);
			spin_lock_irqsave(&audio->lock, flags);
			audio->frames_sent -= sent_frames;
			list_add_tail(&req->list, &audio->idle_reqs);
			spin_unlock_irqrestore(&audio->lock, flags);
			return;
		}

		if (!more)
			return;
	}
}

static void audio_control_complete(struct usb_ep *ep, struct usb_request *req)
{
}

static void audio_data_complete(struct usb_ep *ep, struct usb_request *req)
{
	struct audio_dev *audio = req->context;
	struct snd_pcm_substream *substream = NULL;
	unsigned long flags;
	bool active;

	pr_debug("audio_source: complete status %d actual %u\n",
		 req->status, req->actual);

	spin_lock_irqsave(&audio->lock, flags);
	list_add_tail(&req->list, &audio->idle_reqs);
	active = audio->buffer_start && audio->substream && !req->status;
	if (active) {
		audio->period_offset += req->actual;
		if (audio->period_offset >= audio->period) {
			substream = audio->substream;
			audio->period_offset = 0;
		}
	}
	spin_unlock_irqrestore(&audio->lock, flags);

	if (substream)
		snd_pcm_period_elapsed(substream);
	if (active)
		audio_send(audio);
}

static int audio_set_endpoint_req(struct usb_function *f,
				  const struct usb_ctrlrequest *ctrl)
{
	u16 ep = le16_to_cpu(ctrl->wIndex);
	u16 len = le16_to_cpu(ctrl->wLength);
	u16 w_value = le16_to_cpu(ctrl->wValue);

	pr_debug("audio_source: set ep req 0x%x val 0x%04x len %u ep %u\n",
		 ctrl->bRequest, w_value, len, ep);

	if (len > USB_COMP_EP0_BUFSIZ)
		return -EINVAL;

	switch (ctrl->bRequest) {
	case UAC_SET_CUR:
	case UAC_SET_MIN:
	case UAC_SET_MAX:
	case UAC_SET_RES:
		return len;
	default:
		return -EOPNOTSUPP;
	}
}

static int audio_get_endpoint_req(struct usb_function *f,
				  const struct usb_ctrlrequest *ctrl)
{
	struct usb_composite_dev *cdev = f->config->cdev;
	u8 ep = (le16_to_cpu(ctrl->wIndex) >> 8) & 0xff;
	u16 len = le16_to_cpu(ctrl->wLength);
	u16 w_value = le16_to_cpu(ctrl->wValue);
	u8 *buf = cdev->req->buf;

	pr_debug("audio_source: get ep req 0x%x val 0x%04x len %u ep %u\n",
		 ctrl->bRequest, w_value, len, ep);

	if (w_value != (UAC_EP_CS_ATTR_SAMPLE_RATE << 8))
		return -EOPNOTSUPP;

	switch (ctrl->bRequest) {
	case UAC_GET_CUR:
	case UAC_GET_MIN:
	case UAC_GET_MAX:
	case UAC_GET_RES:
		buf[0] = SAMPLE_RATE & 0xff;
		buf[1] = (SAMPLE_RATE >> 8) & 0xff;
		buf[2] = (SAMPLE_RATE >> 16) & 0xff;
		return min_t(int, len, 3);
	default:
		return -EOPNOTSUPP;
	}
}

static int audio_setup(struct usb_function *f,
		       const struct usb_ctrlrequest *ctrl)
{
	struct usb_composite_dev *cdev;
	struct usb_request *req;
	int value = -EOPNOTSUPP;

	if (!f->config || !f->config->cdev)
		return -ENODEV;

	cdev = f->config->cdev;
	req = cdev->req;

	switch (ctrl->bRequestType) {
	case USB_DIR_OUT | USB_TYPE_CLASS | USB_RECIP_ENDPOINT:
		value = audio_set_endpoint_req(f, ctrl);
		break;
	case USB_DIR_IN | USB_TYPE_CLASS | USB_RECIP_ENDPOINT:
		value = audio_get_endpoint_req(f, ctrl);
		break;
	default:
		break;
	}

	if (value >= 0) {
		pr_debug("audio_source: req %02x.%02x v%04x i%04x l%u\n",
			 ctrl->bRequestType, ctrl->bRequest,
			 le16_to_cpu(ctrl->wValue),
			 le16_to_cpu(ctrl->wIndex),
			 le16_to_cpu(ctrl->wLength));
		req->zero = 0;
		req->length = value;
		req->complete = audio_control_complete;
		value = usb_ep_queue(cdev->gadget->ep0, req, GFP_ATOMIC);
		if (value < 0)
			pr_err("audio_source: ep0 response error: %d\n", value);
	}

	return value;
}

static int audio_set_alt(struct usb_function *f, unsigned int intf,
			 unsigned int alt)
{
	struct audio_dev *audio = func_to_audio(f);
	struct usb_composite_dev *cdev = f->config->cdev;
	unsigned long flags;
	bool start_stream = false;
	int ret;

	pr_debug("audio_source: set_alt intf %u alt %u\n", intf, alt);

	if (intf == audio->ac_intf)
		return alt ? -EINVAL : 0;

	if (intf != audio->as_intf)
		return -EINVAL;

	if (!alt) {
		spin_lock_irqsave(&audio->lock, flags);
		audio->ep_enabled = false;
		spin_unlock_irqrestore(&audio->lock, flags);
		if (audio->in_ep && audio->in_ep->enabled)
			usb_ep_disable(audio->in_ep);
		return 0;
	}

	if (alt != 1)
		return -EINVAL;

	if (audio->in_ep->enabled) {
		spin_lock_irqsave(&audio->lock, flags);
		audio->ep_enabled = false;
		spin_unlock_irqrestore(&audio->lock, flags);
		usb_ep_disable(audio->in_ep);
	}

	ret = config_ep_by_speed(cdev->gadget, f, audio->in_ep);
	if (ret) {
		audio->in_ep->desc = NULL;
		pr_err("audio_source: config_ep_by_speed failed: %d\n", ret);
		return ret;
	}

	ret = usb_ep_enable(audio->in_ep);
	if (ret) {
		audio->in_ep->desc = NULL;
		pr_err("audio_source: usb_ep_enable failed: %d\n", ret);
		return ret;
	}

	spin_lock_irqsave(&audio->lock, flags);
	audio->ep_enabled = true;
	start_stream = audio->substream && audio->buffer_pos;
	if (start_stream) {
		audio->start_time = ktime_get();
		audio->frames_sent = 0;
	}
	spin_unlock_irqrestore(&audio->lock, flags);

	if (start_stream)
		audio_send(audio);

	return 0;
}

static int audio_get_alt(struct usb_function *f, unsigned int intf)
{
	struct audio_dev *audio = func_to_audio(f);

	if (intf == audio->ac_intf)
		return 0;

	if (intf == audio->as_intf)
		return (audio->in_ep && audio->in_ep->enabled) ? 1 : 0;

	return -EINVAL;
}

static void audio_disable(struct usb_function *f)
{
	struct audio_dev *audio = func_to_audio(f);
	unsigned long flags;

	pr_debug("audio_source: disable\n");

	spin_lock_irqsave(&audio->lock, flags);
	audio->ep_enabled = false;
	spin_unlock_irqrestore(&audio->lock, flags);

	if (audio->in_ep && audio->in_ep->enabled)
		usb_ep_disable(audio->in_ep);
}

static int audio_pcm_open(struct snd_pcm_substream *substream)
{
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct audio_dev *audio = substream->private_data;
	unsigned long flags;

	runtime->private_data = audio;
	runtime->hw = audio_hw_info;
	snd_pcm_limit_hw_rates(runtime);

	spin_lock_irqsave(&audio->lock, flags);
	audio->substream = substream;
	spin_unlock_irqrestore(&audio->lock, flags);

	if (!cpu_latency_qos_request_active(&audio->pm_qos))
		cpu_latency_qos_add_request(&audio->pm_qos, 0);

	return 0;
}

static int audio_pcm_close(struct snd_pcm_substream *substream)
{
	struct audio_dev *audio = substream->private_data;
	unsigned long flags;

	spin_lock_irqsave(&audio->lock, flags);
	audio->substream = NULL;
	audio->buffer_start = NULL;
	audio->buffer_end = NULL;
	audio->buffer_pos = NULL;
	spin_unlock_irqrestore(&audio->lock, flags);

	if (cpu_latency_qos_request_active(&audio->pm_qos))
		cpu_latency_qos_remove_request(&audio->pm_qos);

	return 0;
}

static int audio_pcm_hw_params(struct snd_pcm_substream *substream,
			       struct snd_pcm_hw_params *params)
{
	if (params_rate(params) != SAMPLE_RATE)
		return -EINVAL;
	if (params_channels(params) != 2)
		return -EINVAL;

	return 0;
}

static int audio_pcm_prepare(struct snd_pcm_substream *substream)
{
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct audio_dev *audio = runtime->private_data;
	unsigned long flags;

	spin_lock_irqsave(&audio->lock, flags);
	audio->period = snd_pcm_lib_period_bytes(substream);
	audio->period_offset = 0;
	audio->buffer_start = runtime->dma_area;
	audio->buffer_end = audio->buffer_start +
			    snd_pcm_lib_buffer_bytes(substream);
	audio->buffer_pos = audio->buffer_start;
	spin_unlock_irqrestore(&audio->lock, flags);

	return 0;
}

static snd_pcm_uframes_t audio_pcm_pointer(struct snd_pcm_substream *substream)
{
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct audio_dev *audio = runtime->private_data;
	unsigned long flags;
	ssize_t bytes = 0;

	spin_lock_irqsave(&audio->lock, flags);
	if (audio->buffer_start && audio->buffer_pos)
		bytes = audio->buffer_pos - audio->buffer_start;
	spin_unlock_irqrestore(&audio->lock, flags);

	return bytes_to_frames(runtime, bytes);
}

static void audio_pcm_playback_start(struct audio_dev *audio)
{
	unsigned long flags;

	spin_lock_irqsave(&audio->lock, flags);
	audio->start_time = ktime_get();
	audio->frames_sent = 0;
	spin_unlock_irqrestore(&audio->lock, flags);

	audio_send(audio);
}

static void audio_pcm_playback_stop(struct audio_dev *audio)
{
	unsigned long flags;

	spin_lock_irqsave(&audio->lock, flags);
	audio->buffer_start = NULL;
	audio->buffer_end = NULL;
	audio->buffer_pos = NULL;
	spin_unlock_irqrestore(&audio->lock, flags);
}

static int audio_pcm_playback_trigger(struct snd_pcm_substream *substream,
				      int cmd)
{
	struct audio_dev *audio = substream->runtime->private_data;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
		audio_pcm_playback_start(audio);
		return 0;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
		audio_pcm_playback_stop(audio);
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct snd_pcm_ops audio_playback_ops = {
	.open =		audio_pcm_open,
	.close =	audio_pcm_close,
	.hw_params =	audio_pcm_hw_params,
	.prepare =	audio_pcm_prepare,
	.trigger =	audio_pcm_playback_trigger,
	.pointer =	audio_pcm_pointer,
};

static int snd_card_setup(struct usb_configuration *c, struct audio_dev *audio,
			  struct audio_source_instance *fi_audio)
{
	struct snd_card *card;
	struct snd_pcm *pcm;
	int err;

	err = snd_card_new(&c->cdev->gadget->dev, SNDRV_DEFAULT_IDX1,
			   SNDRV_DEFAULT_STR1, THIS_MODULE, 0, &card);
	if (err)
		return err;

	kref_get(&audio->ref);
	card->private_data = audio;
	card->private_free = audio_card_free;

	err = snd_pcm_new(card, "USB audio source", 0, 1, 0, &pcm);
	if (err)
		goto err_card;

	pcm->private_data = audio;
	pcm->info_flags = 0;
	audio->pcm = pcm;

	strscpy(pcm->name, "USB gadget audio");
	snd_pcm_set_ops(pcm, SNDRV_PCM_STREAM_PLAYBACK, &audio_playback_ops);
	err = snd_pcm_set_managed_buffer_all(pcm, SNDRV_DMA_TYPE_VMALLOC,
					     NULL, 0, 0);
	if (err)
		goto err_card;

	strscpy(card->driver, "audio_source");
	strscpy(card->shortname, card->driver);
	strscpy(card->longname, "USB accessory audio source");

	err = snd_card_register(card);
	if (err)
		goto err_card;

	audio->card = card;
	mutex_lock(&fi_audio->lock);
	fi_audio->card = card->number;
	fi_audio->device = pcm->device;
	mutex_unlock(&fi_audio->lock);

	return 0;

err_card:
	audio->pcm = NULL;
	snd_card_free(card);
	return err;
}

static int audio_bind(struct usb_configuration *c, struct usb_function *f)
{
	struct usb_composite_dev *cdev = c->cdev;
	struct audio_dev *audio = func_to_audio(f);
	struct audio_source_instance *fi_audio = to_fi_audio_source(f->fi);
	struct usb_ep *ep;
	struct usb_request *req;
	int ac_intf, as_intf;
	int status, i;

	status = snd_card_setup(c, audio, fi_audio);
	if (status)
		return status;

	ac_intf = usb_interface_id(c, f);
	if (ac_intf < 0) {
		status = ac_intf;
		goto err_card;
	}

	as_intf = usb_interface_id(c, f);
	if (as_intf < 0) {
		status = as_intf;
		goto err_card;
	}

	audio->ac_intf = ac_intf;
	audio->as_intf = as_intf;

	mutex_lock(&audio_desc_lock);
	ac_interface_desc.bInterfaceNumber = ac_intf;
	ac_header_desc.baInterfaceNr[0] = ac_intf;
	as_interface_alt_0_desc.bInterfaceNumber = as_intf;
	as_interface_alt_1_desc.bInterfaceNumber = as_intf;
	ac_header_desc.baInterfaceNr[1] = as_intf;

	fs_as_in_ep_desc.bEndpointAddress = USB_DIR_IN;
	ep = usb_ep_autoconfig(cdev->gadget, &fs_as_in_ep_desc);
	if (!ep) {
		mutex_unlock(&audio_desc_lock);
		status = -ENODEV;
		goto err_card;
	}

	hs_as_in_ep_desc.bEndpointAddress = fs_as_in_ep_desc.bEndpointAddress;
	ss_as_in_ep_desc.bEndpointAddress = fs_as_in_ep_desc.bEndpointAddress;

	status = usb_assign_descriptors(f, fs_audio_desc, hs_audio_desc,
					ss_audio_desc, ss_audio_desc);
	mutex_unlock(&audio_desc_lock);
	if (status)
		goto err_ep;

	audio->in_ep = ep;
	ep->driver_data = audio;

	for (i = 0; i < IN_EP_REQ_COUNT; i++) {
		req = audio_request_new(ep, IN_EP_MAX_PACKET_SIZE);
		if (!req) {
			status = -ENOMEM;
			goto err_reqs;
		}
		req->context = audio;
		req->complete = audio_data_complete;
		audio_req_put(audio, req);
	}

	return 0;

err_reqs:
	while ((req = audio_req_get(audio)))
		audio_request_free(req, ep);
	usb_free_all_descriptors(f);
	audio->in_ep = NULL;
err_ep:
	usb_ep_autoconfig_release(ep);
err_card:
	mutex_lock(&fi_audio->lock);
	fi_audio->card = -1;
	fi_audio->device = -1;
	mutex_unlock(&fi_audio->lock);
	snd_card_free(audio->card);
	audio->card = NULL;
	audio->pcm = NULL;
	return status;
}

static void audio_unbind(struct usb_configuration *c, struct usb_function *f)
{
	struct audio_dev *audio = func_to_audio(f);
	struct audio_source_instance *fi_audio = to_fi_audio_source(f->fi);
	struct usb_request *req;
	struct snd_card *card;
	struct usb_ep *ep;
	unsigned long flags;

	spin_lock_irqsave(&audio->lock, flags);
	audio->ep_enabled = false;
	audio->buffer_start = NULL;
	audio->buffer_end = NULL;
	audio->buffer_pos = NULL;
	ep = audio->in_ep;
	spin_unlock_irqrestore(&audio->lock, flags);

	if (ep && ep->enabled)
		usb_ep_disable(ep);

	spin_lock_irqsave(&audio->lock, flags);
	audio->in_ep = NULL;
	spin_unlock_irqrestore(&audio->lock, flags);

	if (ep) {
		while ((req = audio_req_get(audio)))
			audio_request_free(req, ep);
	}

	usb_free_all_descriptors(f);

	card = audio->card;
	audio->card = NULL;
	audio->pcm = NULL;
	snd_card_free_when_closed(card);

	mutex_lock(&fi_audio->lock);
	fi_audio->card = -1;
	fi_audio->device = -1;
	mutex_unlock(&fi_audio->lock);
}

static void audio_free_func(struct usb_function *f)
{
	struct audio_dev *audio = func_to_audio(f);

	kref_put(&audio->ref, audio_dev_release);
}

static ssize_t pcm_show(struct device *dev, struct device_attribute *attr,
			char *buf)
{
	struct audio_source_instance *fi_audio = dev_get_drvdata(dev);
	int card, device;

	mutex_lock(&fi_audio->lock);
	card = fi_audio->card;
	device = fi_audio->device;
	mutex_unlock(&fi_audio->lock);

	return sysfs_emit(buf, "%d %d\n", card, device);
}
static DEVICE_ATTR_RO(pcm);

static struct attribute *audio_source_attrs[] = {
	&dev_attr_pcm.attr,
	NULL,
};
ATTRIBUTE_GROUPS(audio_source);

static ssize_t f_audio_source_opts_pcm_show(struct config_item *item,
					    char *page)
{
	struct audio_source_instance *fi_audio = to_audio_source_instance(item);
	int card, device;

	mutex_lock(&fi_audio->lock);
	card = fi_audio->card;
	device = fi_audio->device;
	mutex_unlock(&fi_audio->lock);

	return sysfs_emit(page, "%d %d\n", card, device);
}
CONFIGFS_ATTR_RO(f_audio_source_opts_, pcm);

static struct configfs_attribute *audio_source_configfs_attrs[] = {
	&f_audio_source_opts_attr_pcm,
	NULL,
};

static void audio_source_attr_release(struct config_item *item)
{
	struct audio_source_instance *fi_audio = to_audio_source_instance(item);

	usb_put_function_instance(&fi_audio->func_inst);
}

static struct configfs_item_operations audio_source_item_ops = {
	.release = audio_source_attr_release,
};

static const struct config_item_type audio_source_func_type = {
	.ct_item_ops = &audio_source_item_ops,
	.ct_attrs = audio_source_configfs_attrs,
	.ct_owner = THIS_MODULE,
};

static int audio_source_set_inst_name(struct usb_function_instance *fi,
				      const char *name)
{
	struct audio_source_instance *fi_audio = to_fi_audio_source(fi);
	char *ptr;

	if (strlen(name) >= MAX_INST_NAME_LEN)
		return -ENAMETOOLONG;

	ptr = kstrdup(name, GFP_KERNEL);
	if (!ptr)
		return -ENOMEM;

	kfree(fi_audio->name);
	fi_audio->name = ptr;

	return 0;
}

static void audio_source_free_inst(struct usb_function_instance *fi)
{
	struct audio_source_instance *fi_audio = to_fi_audio_source(fi);

	if (fi_audio->audio_device)
		android_remove_function_device(fi_audio->audio_device);
	kfree(fi_audio->name);
	kfree(fi_audio);
}

static struct usb_function_instance *audio_source_alloc_inst(void)
{
	struct audio_source_instance *fi_audio;
	struct device *dev;

	fi_audio = kzalloc(sizeof(*fi_audio), GFP_KERNEL);
	if (!fi_audio)
		return ERR_PTR(-ENOMEM);

	mutex_init(&fi_audio->lock);
	fi_audio->card = -1;
	fi_audio->device = -1;
	fi_audio->func_inst.set_inst_name = audio_source_set_inst_name;
	fi_audio->func_inst.free_func_inst = audio_source_free_inst;

	config_group_init_type_name(&fi_audio->func_inst.group, "",
				    &audio_source_func_type);

	dev = android_create_function_device("f_audio_source", fi_audio,
					     audio_source_groups);
	if (IS_ERR(dev)) {
		if (PTR_ERR(dev) != -ENODEV) {
			kfree(fi_audio);
			return ERR_CAST(dev);
		}
		fi_audio->audio_device = NULL;
	} else {
		fi_audio->audio_device = dev;
	}

	return &fi_audio->func_inst;
}

static struct usb_function *audio_source_alloc(struct usb_function_instance *fi)
{
	struct audio_dev *audio;

	audio = kzalloc(sizeof(*audio), GFP_KERNEL);
	if (!audio)
		return ERR_PTR(-ENOMEM);

	kref_init(&audio->ref);
	spin_lock_init(&audio->lock);
	INIT_LIST_HEAD(&audio->idle_reqs);

	audio->func.name = "audio_source";
	audio->func.bind = audio_bind;
	audio->func.unbind = audio_unbind;
	audio->func.set_alt = audio_set_alt;
	audio->func.get_alt = audio_get_alt;
	audio->func.setup = audio_setup;
	audio->func.disable = audio_disable;
	audio->func.free_func = audio_free_func;

	return &audio->func;
}

DECLARE_USB_FUNCTION_INIT(audio_source, audio_source_alloc_inst,
			  audio_source_alloc);
MODULE_DESCRIPTION("USB gadget Android audio source function");
MODULE_AUTHOR("Google, Inc.");
MODULE_LICENSE("GPL");
