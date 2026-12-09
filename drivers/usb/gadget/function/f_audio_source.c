// SPDX-License-Identifier: GPL-2.0
/*
 * Gadget Function Driver for USB audio source device
 *
 * Copyright (C) 2012 Google, Inc.
 */

#include <linux/bitops.h>
#include <linux/cache.h>
#include <linux/cleanup.h>
#include <linux/configfs.h>
#include <linux/device.h>
#include <linux/kref.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/ratelimit.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/usb/android_configfs_uevent.h>
#include <linux/usb/audio.h>
#include <linux/usb/ch9.h>
#include <linux/usb/composite.h>
#include <linux/wait.h>
#include <sound/core.h>
#include <sound/initval.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>

#define SAMPLE_RATE		44100
#define FRAMES_PER_MSEC		(SAMPLE_RATE / 1000)

#define IN_EP_MAX_PACKET_SIZE	256
#define IN_EP_REQ_COUNT		4

#define AUDIO_AC_INTERFACE	0
#define AUDIO_AS_INTERFACE	1
#define AUDIO_NUM_INTERFACES	2
#define MAX_INST_NAME_LEN	40

static_assert(IN_EP_MAX_PACKET_SIZE % ARCH_DMA_MINALIGN == 0);
static_assert(IN_EP_REQ_COUNT <= BITS_PER_LONG);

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

	struct usb_ep *in_ep;
	struct usb_request *reqs[IN_EP_REQ_COUNT];
	unsigned long free_mask;
	unsigned int in_flight;
	unsigned int active_senders;
	wait_queue_head_t drain_wait;

	u8 ac_intf;
	u8 as_intf;
	bool ep_enabled;
	bool streaming;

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

	/* DMA-safe request payload buffers (must remain last for alignment) */
	u8 req_bufs[IN_EP_REQ_COUNT][IN_EP_MAX_PACKET_SIZE]
		____cacheline_aligned __aligned(ARCH_DMA_MINALIGN);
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

static inline unsigned int audio_req_slot(const struct audio_dev *audio,
					  const struct usb_request *req)
{
	return ((uintptr_t)req->buf - (uintptr_t)audio->req_bufs) /
	       IN_EP_MAX_PACKET_SIZE;
}

static inline void audio_maybe_wake_drain(struct audio_dev *audio)
{
	lockdep_assert_held(&audio->lock);

	if (!audio->active_senders &&
	    (!audio->substream || (!audio->ep_enabled && !audio->in_flight)))
		wake_up_all(&audio->drain_wait);
}

static bool audio_is_drained(struct audio_dev *audio)
{
	guard(spinlock_irqsave)(&audio->lock);

	return !audio->active_senders && !audio->in_flight;
}

static bool audio_has_active_senders(struct audio_dev *audio)
{
	guard(spinlock_irqsave)(&audio->lock);

	return audio->active_senders != 0;
}

/* Send the appropriate number of packets to match the stream bitrate */
static void audio_send(struct audio_dev *audio)
{
	for (;;) {
		struct snd_pcm_runtime *runtime;
		struct usb_request *req;
		struct usb_ep *ep;
		unsigned long flags;
		unsigned int buf_size, length, length1, length2, slot;
		s64 elapsed_ns, target_frames, frames, sent_frames;
		bool more;
		int ret;

		spin_lock_irqsave(&audio->lock, flags);
		if (!audio->ep_enabled || !audio->streaming ||
		    !audio->substream || !audio->buffer_pos ||
		    audio->buffer_end <= audio->buffer_start || !audio->in_ep) {
			spin_unlock_irqrestore(&audio->lock, flags);
			return;
		}

		runtime = audio->substream->runtime;
		elapsed_ns = ktime_to_ns(ktime_sub(ktime_get(),
						   audio->start_time));
		target_frames = elapsed_ns > 0 ?
				mul_u64_u32_div((u64)elapsed_ns, SAMPLE_RATE,
						NSEC_PER_SEC) : 0;

		/*
		 * Drop stale frames if playback falls far behind rather than
		 * bursting packets faster than the nominal stream rate.
		 */
		if (target_frames - audio->frames_sent > 10 * FRAMES_PER_MSEC)
			audio->frames_sent = target_frames - FRAMES_PER_MSEC;

		frames = target_frames - audio->frames_sent;
		if (frames <= 0) {
			if (audio->in_flight > 0) {
				spin_unlock_irqrestore(&audio->lock, flags);
				return;
			}
			frames = FRAMES_PER_MSEC;
		}

		if (!audio->free_mask) {
			spin_unlock_irqrestore(&audio->lock, flags);
			return;
		}

		slot = __ffs(audio->free_mask);
		__clear_bit(slot, &audio->free_mask);
		req = audio->reqs[slot];
		audio->in_flight++;
		audio->active_senders++;

		buf_size = audio->buffer_end - audio->buffer_start;
		length = frames_to_bytes(runtime, frames);
		length = min_t(unsigned int, length, IN_EP_MAX_PACKET_SIZE);
		length = min(length, buf_size);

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

		if (READ_ONCE(audio->ep_enabled))
			ret = usb_ep_queue(ep, req, GFP_ATOMIC);
		else
			ret = -ESHUTDOWN;

		spin_lock_irqsave(&audio->lock, flags);
		if (ret < 0) {
			if (audio->frames_sent >= sent_frames)
				audio->frames_sent -= sent_frames;
			__set_bit(slot, &audio->free_mask);
			audio->in_flight--;
		}
		audio->active_senders--;
		audio_maybe_wake_drain(audio);
		spin_unlock_irqrestore(&audio->lock, flags);

		if (ret < 0) {
			if (ret == -ESHUTDOWN)
				pr_debug("audio_source: ep disabled during queue\n");
			else
				pr_err_ratelimited("audio_source: usb_ep_queue failed: %d\n",
						   ret);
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
	unsigned int slot = audio_req_slot(audio, req);
	bool active, requeue;

	pr_debug("audio_source: complete status %d actual %u\n",
		 req->status, req->actual);

	spin_lock_irqsave(&audio->lock, flags);
	if (!WARN_ON_ONCE(slot >= IN_EP_REQ_COUNT)) {
		__set_bit(slot, &audio->free_mask);
		audio->in_flight--;
	}

	active = audio->streaming && audio->buffer_start &&
		 audio->substream && !req->status;
	if (active && audio->period) {
		bool elapsed = false;

		audio->period_offset += req->actual;
		while (audio->period_offset >= audio->period) {
			audio->period_offset -= audio->period;
			elapsed = true;
		}
		if (elapsed)
			substream = audio->substream;
	}

	requeue = active && audio->ep_enabled;
	if (substream || requeue)
		audio->active_senders++;
	else
		audio_maybe_wake_drain(audio);
	spin_unlock_irqrestore(&audio->lock, flags);

	if (substream)
		snd_pcm_period_elapsed(substream);
	if (requeue)
		audio_send(audio);

	if (substream || requeue) {
		guard(spinlock_irqsave)(&audio->lock);

		audio->active_senders--;
		audio_maybe_wake_drain(audio);
	}
}

static int audio_set_endpoint_req(const struct usb_ctrlrequest *ctrl)
{
	u8 ep = le16_to_cpu(ctrl->wIndex) & 0xff;
	u16 len = le16_to_cpu(ctrl->wLength);
	u16 w_value = le16_to_cpu(ctrl->wValue);

	pr_debug("audio_source: set ep req 0x%x val 0x%04x len %u ep 0x%02x\n",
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

static int audio_get_endpoint_req(struct usb_composite_dev *cdev,
				  const struct usb_ctrlrequest *ctrl)
{
	u8 ep = le16_to_cpu(ctrl->wIndex) & 0xff;
	u16 len = le16_to_cpu(ctrl->wLength);
	u16 w_value = le16_to_cpu(ctrl->wValue);
	u8 *buf = cdev->req->buf;

	pr_debug("audio_source: get ep req 0x%x val 0x%04x len %u ep 0x%02x\n",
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
	struct audio_dev *audio = func_to_audio(f);
	struct usb_composite_dev *cdev;
	struct usb_request *req;
	struct usb_ep *ep;
	u16 w_index = le16_to_cpu(ctrl->wIndex);
	int value = -EOPNOTSUPP;

	if (!f->config || !f->config->cdev)
		return -ENODEV;

	cdev = f->config->cdev;
	req = cdev->req;

	switch (ctrl->bRequestType) {
	case USB_DIR_OUT | USB_TYPE_CLASS | USB_RECIP_ENDPOINT:
		ep = READ_ONCE(audio->in_ep);
		if (!ep || (w_index & 0xff) != ep->address)
			return -EOPNOTSUPP;
		value = audio_set_endpoint_req(ctrl);
		break;
	case USB_DIR_IN | USB_TYPE_CLASS | USB_RECIP_ENDPOINT:
		ep = READ_ONCE(audio->in_ep);
		if (!ep || (w_index & 0xff) != ep->address)
			return -EOPNOTSUPP;
		value = audio_get_endpoint_req(cdev, ctrl);
		break;
	default:
		break;
	}

	if (value >= 0) {
		pr_debug("audio_source: req %02x.%02x v%04x i%04x l%u\n",
			 ctrl->bRequestType, ctrl->bRequest,
			 le16_to_cpu(ctrl->wValue), w_index,
			 le16_to_cpu(ctrl->wLength));
		req->zero = 0;
		req->length = value;
		req->complete = audio_control_complete;
		value = usb_ep_queue(cdev->gadget->ep0, req, GFP_ATOMIC);
		if (value < 0)
			pr_err_ratelimited("audio_source: ep0 response error: %d\n",
					   value);
	}

	return value;
}

static void audio_ep_disable(struct audio_dev *audio)
{
	struct usb_ep *ep;
	bool was_enabled;

	scoped_guard(spinlock_irqsave, &audio->lock) {
		was_enabled = audio->ep_enabled;
		WRITE_ONCE(audio->ep_enabled, false);
		ep = audio->in_ep;
	}

	if (was_enabled && ep)
		usb_ep_disable(ep);
}

static int audio_set_alt(struct usb_function *f, unsigned int intf,
			 unsigned int alt)
{
	struct audio_dev *audio = func_to_audio(f);
	struct usb_composite_dev *cdev = f->config->cdev;
	bool start_stream;
	int ret;

	pr_debug("audio_source: set_alt intf %u alt %u\n", intf, alt);

	if (intf == audio->ac_intf)
		return alt ? -EINVAL : 0;

	if (intf != audio->as_intf)
		return -EINVAL;

	if (!alt) {
		audio_ep_disable(audio);
		return 0;
	}

	if (alt != 1)
		return -EINVAL;

	if (!audio->in_ep)
		return -ENODEV;

	audio_ep_disable(audio);

	ret = config_ep_by_speed(cdev->gadget, f, audio->in_ep);
	if (ret) {
		audio->in_ep->desc = NULL;
		pr_err_ratelimited("audio_source: config_ep_by_speed failed: %d\n",
				   ret);
		return ret;
	}

	ret = usb_ep_enable(audio->in_ep);
	if (ret) {
		audio->in_ep->desc = NULL;
		pr_err_ratelimited("audio_source: usb_ep_enable failed: %d\n",
				   ret);
		return ret;
	}

	scoped_guard(spinlock_irqsave, &audio->lock) {
		WRITE_ONCE(audio->ep_enabled, true);
		start_stream = audio->streaming && audio->substream &&
			       audio->buffer_pos;
		if (start_stream) {
			audio->start_time = ktime_get();
			audio->frames_sent = 0;
		}
	}

	if (start_stream)
		audio_send(audio);

	return 0;
}

static int audio_get_alt(struct usb_function *f, unsigned int intf)
{
	struct audio_dev *audio = func_to_audio(f);

	if (intf == audio->ac_intf)
		return 0;

	if (intf != audio->as_intf)
		return -EINVAL;

	guard(spinlock_irqsave)(&audio->lock);

	return audio->ep_enabled ? 1 : 0;
}

static void audio_disable(struct usb_function *f)
{
	pr_debug("audio_source: disable\n");
	audio_ep_disable(func_to_audio(f));
}

static int audio_pcm_open(struct snd_pcm_substream *substream)
{
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct audio_dev *audio = substream->private_data;

	runtime->private_data = audio;
	runtime->hw = audio_hw_info;
	snd_pcm_limit_hw_rates(runtime);

	guard(spinlock_irqsave)(&audio->lock);
	audio->substream = substream;

	return 0;
}

static int audio_pcm_close(struct snd_pcm_substream *substream)
{
	struct audio_dev *audio = substream->private_data;

	scoped_guard(spinlock_irqsave, &audio->lock) {
		audio->streaming = false;
		audio->substream = NULL;
		audio->buffer_start = NULL;
		audio->buffer_end = NULL;
		audio->buffer_pos = NULL;
	}

	wait_event(audio->drain_wait, !audio_has_active_senders(audio));

	return 0;
}

static int audio_pcm_hw_params(struct snd_pcm_substream *substream,
			       struct snd_pcm_hw_params *params)
{
	if (params_rate(params) != SAMPLE_RATE || params_channels(params) != 2)
		return -EINVAL;

	return 0;
}

static int audio_pcm_prepare(struct snd_pcm_substream *substream)
{
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct audio_dev *audio = runtime->private_data;

	guard(spinlock_irqsave)(&audio->lock);
	audio->period = snd_pcm_lib_period_bytes(substream);
	audio->period_offset = 0;
	audio->buffer_start = runtime->dma_area;
	audio->buffer_end = audio->buffer_start +
			    snd_pcm_lib_buffer_bytes(substream);
	audio->buffer_pos = audio->buffer_start;

	return 0;
}

static snd_pcm_uframes_t audio_pcm_pointer(struct snd_pcm_substream *substream)
{
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct audio_dev *audio = runtime->private_data;
	ssize_t bytes = 0;

	scoped_guard(spinlock_irqsave, &audio->lock) {
		if (audio->buffer_start && audio->buffer_pos)
			bytes = audio->buffer_pos - audio->buffer_start;
	}

	return bytes_to_frames(runtime, bytes);
}

static int audio_pcm_playback_trigger(struct snd_pcm_substream *substream,
				      int cmd)
{
	struct audio_dev *audio = substream->runtime->private_data;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
		scoped_guard(spinlock_irqsave, &audio->lock) {
			audio->streaming = true;
			audio->start_time = ktime_get();
			audio->frames_sent = 0;
		}
		audio_send(audio);
		return 0;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
		scoped_guard(spinlock_irqsave, &audio->lock)
			audio->streaming = false;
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
	scoped_guard(mutex, &fi_audio->lock) {
		fi_audio->card = card->number;
		fi_audio->device = pcm->device;
	}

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

	ac_intf = usb_interface_id(c, f);
	if (ac_intf < 0)
		return ac_intf;

	as_intf = usb_interface_id(c, f);
	if (as_intf < 0)
		return as_intf;

	audio->ac_intf = ac_intf;
	audio->as_intf = as_intf;

	scoped_guard(mutex, &audio_desc_lock) {
		ac_interface_desc.bInterfaceNumber = ac_intf;
		ac_header_desc.baInterfaceNr[0] = ac_intf;
		as_interface_alt_0_desc.bInterfaceNumber = as_intf;
		as_interface_alt_1_desc.bInterfaceNumber = as_intf;
		ac_header_desc.baInterfaceNr[1] = as_intf;

		fs_as_in_ep_desc.bEndpointAddress = USB_DIR_IN;
		ep = usb_ep_autoconfig(cdev->gadget, &fs_as_in_ep_desc);
		if (!ep)
			return -ENODEV;

		hs_as_in_ep_desc.bEndpointAddress =
			fs_as_in_ep_desc.bEndpointAddress;
		ss_as_in_ep_desc.bEndpointAddress =
			fs_as_in_ep_desc.bEndpointAddress;

		status = usb_assign_descriptors(f, fs_audio_desc, hs_audio_desc,
						ss_audio_desc, ss_audio_desc);
	}
	if (status)
		goto err_ep;

	WRITE_ONCE(audio->in_ep, ep);
	ep->driver_data = audio;
	audio->free_mask = 0;

	for (i = 0; i < IN_EP_REQ_COUNT; i++) {
		req = usb_ep_alloc_request(ep, GFP_KERNEL);
		if (!req) {
			status = -ENOMEM;
			goto err_reqs;
		}
		req->buf = audio->req_bufs[i];
		req->length = IN_EP_MAX_PACKET_SIZE;
		req->context = audio;
		req->complete = audio_data_complete;
		audio->reqs[i] = req;
		__set_bit(i, &audio->free_mask);
	}

	status = snd_card_setup(c, audio, fi_audio);
	if (status)
		goto err_reqs;

	return 0;

err_reqs:
	for (i = 0; i < IN_EP_REQ_COUNT; i++) {
		if (audio->reqs[i]) {
			usb_ep_free_request(ep, audio->reqs[i]);
			audio->reqs[i] = NULL;
		}
	}
	audio->free_mask = 0;
	usb_free_all_descriptors(f);
	WRITE_ONCE(audio->in_ep, NULL);
err_ep:
	usb_ep_autoconfig_release(ep);
	return status;
}

static void audio_unbind(struct usb_configuration *c, struct usb_function *f)
{
	struct audio_dev *audio = func_to_audio(f);
	struct audio_source_instance *fi_audio = to_fi_audio_source(f->fi);
	struct snd_card *card;
	struct usb_ep *ep;
	bool was_enabled;
	int i;

	scoped_guard(spinlock_irqsave, &audio->lock) {
		was_enabled = audio->ep_enabled;
		WRITE_ONCE(audio->ep_enabled, false);
		audio->streaming = false;
		audio->buffer_start = NULL;
		audio->buffer_end = NULL;
		audio->buffer_pos = NULL;
		ep = audio->in_ep;
		WRITE_ONCE(audio->in_ep, NULL);
	}

	if (was_enabled && ep)
		usb_ep_disable(ep);

	wait_event(audio->drain_wait, audio_is_drained(audio));

	if (ep) {
		for (i = 0; i < IN_EP_REQ_COUNT; i++) {
			if (audio->reqs[i]) {
				usb_ep_free_request(ep, audio->reqs[i]);
				audio->reqs[i] = NULL;
			}
		}
	}
	audio->free_mask = 0;

	usb_free_all_descriptors(f);

	card = audio->card;
	audio->card = NULL;
	audio->pcm = NULL;
	if (card)
		snd_card_free_when_closed(card);

	scoped_guard(mutex, &fi_audio->lock) {
		fi_audio->card = -1;
		fi_audio->device = -1;
	}
}

static void audio_free_func(struct usb_function *f)
{
	kref_put(&func_to_audio(f)->ref, audio_dev_release);
}

static ssize_t audio_source_pcm_emit(struct audio_source_instance *fi_audio,
				     char *buf)
{
	int card, device;

	scoped_guard(mutex, &fi_audio->lock) {
		card = fi_audio->card;
		device = fi_audio->device;
	}

	return sysfs_emit(buf, "%d %d\n", card, device);
}

static ssize_t pcm_show(struct device *dev, struct device_attribute *attr,
			char *buf)
{
	return audio_source_pcm_emit(dev_get_drvdata(dev), buf);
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
	return audio_source_pcm_emit(to_audio_source_instance(item), page);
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
	if (strlen(name) >= MAX_INST_NAME_LEN)
		return -ENAMETOOLONG;

	return 0;
}

static void audio_source_free_inst(struct usb_function_instance *fi)
{
	struct audio_source_instance *fi_audio = to_fi_audio_source(fi);

	if (fi_audio->audio_device)
		android_remove_function_device(fi_audio->audio_device);
	kfree(fi_audio);
}

static struct usb_function_instance *audio_source_alloc_inst(void)
{
	struct audio_source_instance *fi_audio;
	struct device *dev;

	fi_audio = kzalloc_obj(*fi_audio);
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

	audio = kzalloc_obj(*audio);
	if (!audio)
		return ERR_PTR(-ENOMEM);

	kref_init(&audio->ref);
	spin_lock_init(&audio->lock);
	init_waitqueue_head(&audio->drain_wait);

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
