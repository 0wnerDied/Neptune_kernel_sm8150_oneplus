// SPDX-License-Identifier: GPL-2.0-only
// Copyright Elliptic Labs 2015-2016

#include <linux/cleanup.h>
#include <linux/compat.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/input.h>
#include <linux/kfifo.h>
#include <linux/kobject.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/oneplus/guacamole.h>
#include <linux/pm_wakeup.h>
#include <linux/poll.h>
#include <linux/proc_fs.h>
#include <linux/slab.h>
#include <linux/soc/qcom/apr.h>
#include <linux/sysfs.h>
#include <linux/uaccess.h>
#include <sound/soc.h>

#include "q6elliptic.h"

#define ELLIPTIC_FRAME_SIZE	512
#define ELLIPTIC_QUEUE_DEPTH	8
#define ELLIPTIC_WAKE_MS	250
#define ELLIPTIC_CANCEL		_IO(197, 2)
#define ELLIPTIC_MIRROR		_IOW(197, 117, unsigned char *)
#define ELLIPTIC_MIRROR_TAG	0x3d0a4842

enum elliptic_response_id {
	ELLIPTIC_ENGINE_DATA = 3,
	ELLIPTIC_CALIBRATION = 11,
	ELLIPTIC_VERSION = 12,
	ELLIPTIC_CALIBRATION_V2 = 15,
	ELLIPTIC_PROXIMITY = 16,
	ELLIPTIC_ML_DATA = 19,
};

enum elliptic_setting {
	ELLIPTIC_MICROPHONE_INDEX = 4,
	ELLIPTIC_MODE = 5,
	ELLIPTIC_CALIBRATION_STATE = 8,
	ELLIPTIC_REQUEST_VERSION = 9,
	ELLIPTIC_GAIN = 11,
	ELLIPTIC_LOG_LEVEL = 12,
	ELLIPTIC_SUSPEND = 32,
	ELLIPTIC_EVENT = 35,
	ELLIPTIC_DEBUG_MODE = 38,
	ELLIPTIC_CAPTURE = 41,
	ELLIPTIC_ENABLE,
	ELLIPTIC_RAMP_DOWN,
	ELLIPTIC_RX_PORT,
	ELLIPTIC_TX_PORT,
	ELLIPTIC_SETTING_COUNT,
};

enum elliptic_blob_index {
	ELLIPTIC_BLOB_CALIBRATION,
	ELLIPTIC_BLOB_CALIBRATION_V2,
	ELLIPTIC_BLOB_ML_DATA,
	ELLIPTIC_BLOB_VERSION,
};

struct elliptic_endpoint {
	struct miscdevice device;
	struct kfifo frames;
	u8 *read_buf;
	wait_queue_head_t wait;
	/* Serialize reads from dup()ed descriptors. */
	struct mutex read_lock;
	bool opened;
	bool cancelled;
};

struct elliptic_response {
	__le32 module;
	__le32 id;
	__le16 size;
	__le16 reserved;
	u8 data[];
} __packed;

struct elliptic_blob {
	u8 *data;
	size_t size;
	bool ready;
	bool pre_iid;
};

static u8 elliptic_cal_data[64];
static u8 elliptic_cal_v2_data[448];
static u8 elliptic_ml_data[432];
static __le32 elliptic_version[4];

static struct elliptic_blob elliptic_blobs[] = {
	[ELLIPTIC_BLOB_CALIBRATION] = {
		.data = elliptic_cal_data,
		.size = sizeof(elliptic_cal_data),
	},
	[ELLIPTIC_BLOB_CALIBRATION_V2] = {
		.data = elliptic_cal_v2_data,
		.size = sizeof(elliptic_cal_v2_data),
	},
	[ELLIPTIC_BLOB_VERSION] = {
		.data = (u8 *)elliptic_version,
		.size = sizeof(elliptic_version),
	},
	[ELLIPTIC_BLOB_ML_DATA] = {
		.data = elliptic_ml_data,
		.size = sizeof(elliptic_ml_data),
	},
};

static struct elliptic_blob *elliptic_find_blob(u32 id)
{
	switch (id) {
	case ELLIPTIC_VERSION:
		return &elliptic_blobs[ELLIPTIC_BLOB_VERSION];
	case ELLIPTIC_CALIBRATION:
		return &elliptic_blobs[ELLIPTIC_BLOB_CALIBRATION];
	case ELLIPTIC_CALIBRATION_V2:
		return &elliptic_blobs[ELLIPTIC_BLOB_CALIBRATION_V2];
	case ELLIPTIC_ML_DATA:
		return &elliptic_blobs[ELLIPTIC_BLOB_ML_DATA];
	default:
		return NULL;
	}
}

/* Commands hold the AFE binding for the duration of the APR transaction. */
static DEFINE_MUTEX(elliptic_command_lock);
/* The receive path cannot take the command lock while a command awaits APR. */
static DEFINE_SPINLOCK(elliptic_data_lock);
static struct device *elliptic_afe;
static struct input_dev *elliptic_input;
static struct wakeup_source *elliptic_wake;
static bool elliptic_ready;
static bool elliptic_offline;
static bool elliptic_needs_replay;
static bool elliptic_instance_id;
static u64 elliptic_pre_iid_settings;
static s32 elliptic_settings[ELLIPTIC_SETTING_COUNT];

static const enum elliptic_setting elliptic_config_settings[] = {
	ELLIPTIC_MICROPHONE_INDEX,
	ELLIPTIC_MODE,
	ELLIPTIC_CALIBRATION_STATE,
	ELLIPTIC_GAIN,
	ELLIPTIC_LOG_LEVEL,
	ELLIPTIC_SUSPEND,
	ELLIPTIC_EVENT,
	ELLIPTIC_DEBUG_MODE,
	ELLIPTIC_CAPTURE,
};

static const enum elliptic_blob_index elliptic_writable_blobs[] = {
	ELLIPTIC_BLOB_CALIBRATION,
	ELLIPTIC_BLOB_CALIBRATION_V2,
	ELLIPTIC_BLOB_ML_DATA,
};

void q6elliptic_attach(struct device *dev)
{
	guard(mutex)(&elliptic_command_lock);
	guard(spinlock_irqsave)(&elliptic_data_lock);
	elliptic_afe = dev;
	WRITE_ONCE(elliptic_offline, false);
}

void q6elliptic_detach(struct device *dev)
{
	int i;

	guard(mutex)(&elliptic_command_lock);
	guard(spinlock_irqsave)(&elliptic_data_lock);
	if (elliptic_afe == dev) {
		elliptic_afe = NULL;
		WRITE_ONCE(elliptic_offline, false);
		elliptic_needs_replay = false;
		elliptic_pre_iid_settings = 0;
		for (i = 0; i < ARRAY_SIZE(elliptic_blobs); i++)
			elliptic_blobs[i].pre_iid = false;
		elliptic_blobs[ELLIPTIC_BLOB_VERSION].ready = false;
		memset(elliptic_settings, 0, sizeof(elliptic_settings));
	}
}

static int elliptic_send_locked(const void *data, size_t size)
{
	lockdep_assert_held(&elliptic_command_lock);
	if (!smp_load_acquire(&elliptic_ready) || !elliptic_afe)
		return -ENODEV;
	if (READ_ONCE(elliptic_offline))
		return -ENODEV;

	return q6afe_elliptic_set_param(elliptic_afe, READ_ONCE(elliptic_instance_id),
				       data, size);
}

static int elliptic_send_user(const void __user *data, size_t size)
{
	u8 command[Q6ELLIPTIC_MAX_COMMAND];

	if (!size || size > sizeof(command))
		return -EMSGSIZE;
	if (copy_from_user(command, data, size))
		return -EFAULT;

	guard(mutex)(&elliptic_command_lock);
	return elliptic_send_locked(command, size);
}

static int elliptic_open(struct inode *inode, struct file *file)
{
	struct elliptic_endpoint *endpoint =
		container_of(file->private_data, struct elliptic_endpoint, device);
	struct kfifo fifo;
	u8 *read_buf;
	int ret;

	if (!smp_load_acquire(&elliptic_ready))
		return -ENODEV;

	ret = kfifo_alloc(&fifo, ELLIPTIC_QUEUE_DEPTH * ELLIPTIC_FRAME_SIZE, GFP_KERNEL);
	if (ret)
		return ret;
	read_buf = kmalloc(ELLIPTIC_FRAME_SIZE, GFP_KERNEL);
	if (!read_buf) {
		kfifo_free(&fifo);
		return -ENOMEM;
	}

	scoped_guard(spinlock_irqsave, &elliptic_data_lock) {
		if (!smp_load_acquire(&elliptic_ready)) {
			ret = -ENODEV;
		} else if (endpoint->opened) {
			ret = -EBUSY;
		} else {
			endpoint->frames = fifo;
			endpoint->read_buf = read_buf;
			endpoint->opened = true;
			endpoint->cancelled = false;
			ret = 0;
		}
	}
	if (ret) {
		kfree(read_buf);
		kfifo_free(&fifo);
		return ret;
	}

	return stream_open(inode, file);
}

static int elliptic_release(struct inode *inode, struct file *file)
{
	struct elliptic_endpoint *endpoint =
		container_of(file->private_data, struct elliptic_endpoint, device);
	struct kfifo fifo;
	u8 *read_buf;

	scoped_guard(spinlock_irqsave, &elliptic_data_lock) {
		endpoint->opened = false;
		fifo = endpoint->frames;
		memset(&endpoint->frames, 0, sizeof(endpoint->frames));
		read_buf = endpoint->read_buf;
		endpoint->read_buf = NULL;
	}
	kfifo_free(&fifo);
	kfree(read_buf);
	return 0;
}

static bool elliptic_has_frame(struct elliptic_endpoint *endpoint)
{
	guard(spinlock_irqsave)(&elliptic_data_lock);
	return kfifo_len(&endpoint->frames) >= ELLIPTIC_FRAME_SIZE || endpoint->cancelled;
}

static ssize_t elliptic_read(struct file *file, char __user *data, size_t size, loff_t *pos)
{
	struct elliptic_endpoint *endpoint =
		container_of(file->private_data, struct elliptic_endpoint, device);
	int ret;

	if (size < ELLIPTIC_FRAME_SIZE)
		return 0;
	if (file->f_flags & O_NONBLOCK) {
		if (!mutex_trylock(&endpoint->read_lock))
			return -EAGAIN;
	} else {
		ret = mutex_lock_interruptible(&endpoint->read_lock);
		if (ret)
			return ret;
		ret = wait_event_interruptible(endpoint->wait, elliptic_has_frame(endpoint));
		if (ret)
			goto unlock;
	}

	scoped_guard(spinlock_irqsave, &elliptic_data_lock) {
		if (endpoint->cancelled) {
			endpoint->cancelled = false;
			ret = 0;
			goto unlock;
		}
		if (kfifo_out(&endpoint->frames, endpoint->read_buf,
			      ELLIPTIC_FRAME_SIZE) != ELLIPTIC_FRAME_SIZE) {
			ret = -EAGAIN;
			goto unlock;
		}
	}
	ret = copy_to_user(data, endpoint->read_buf, ELLIPTIC_FRAME_SIZE) ?
	      -EFAULT : ELLIPTIC_FRAME_SIZE;
unlock:
	mutex_unlock(&endpoint->read_lock);
	return ret;
}

static ssize_t elliptic_write(struct file *file, const char __user *data, size_t size, loff_t *pos)
{
	int ret;

	if (!size)
		return 0;
	ret = elliptic_send_user(data, size);
	return ret ? ret : (ssize_t)size;
}

static __poll_t elliptic_poll(struct file *file, poll_table *wait)
{
	struct elliptic_endpoint *endpoint =
		container_of(file->private_data, struct elliptic_endpoint, device);

	poll_wait(file, &endpoint->wait, wait);
	return elliptic_has_frame(endpoint) ? EPOLLIN | EPOLLRDNORM : 0;
}

static long elliptic_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct elliptic_endpoint *endpoint =
		container_of(file->private_data, struct elliptic_endpoint, device);
	struct {
		u32 tag;
		u32 size;
	} request;
	const void __user *ptr = (const void __user *)arg;

	switch (cmd) {
	case ELLIPTIC_CANCEL:
		scoped_guard(spinlock_irqsave, &elliptic_data_lock)
			endpoint->cancelled = true;
		wake_up_interruptible_poll(&endpoint->wait, EPOLLIN | EPOLLRDNORM);
		return 0;
	case ELLIPTIC_MIRROR:
		if (copy_from_user(&request, ptr, sizeof(request)))
			return -EFAULT;
		if (request.tag != ELLIPTIC_MIRROR_TAG)
			return -EINVAL;
		return elliptic_send_user(ptr + sizeof(request), request.size);
	default:
		return -ENOTTY;
	}
}

#ifdef CONFIG_COMPAT
static long elliptic_compat_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	if (cmd == _IOW(197, 117, compat_uptr_t))
		cmd = ELLIPTIC_MIRROR;
	return elliptic_ioctl(file, cmd, (unsigned long)compat_ptr(arg));
}
#endif

static const struct file_operations elliptic_fops = {
	.open = elliptic_open,
	.release = elliptic_release,
	.read = elliptic_read,
	.write = elliptic_write,
	.poll = elliptic_poll,
	.unlocked_ioctl = elliptic_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = elliptic_compat_ioctl,
#endif
};

static struct elliptic_endpoint elliptic_endpoints[] = {
	{ .device = { .name = "elliptic0", .minor = MISC_DYNAMIC_MINOR, .fops = &elliptic_fops } },
	{ .device = { .name = "elliptic1", .minor = MISC_DYNAMIC_MINOR, .fops = &elliptic_fops } },
};

static void elliptic_record(const void *data, size_t size)
{
	static const u8 zero[64];
	struct elliptic_endpoint *endpoint;
	bool delivered = false;
	int i;

	lockdep_assert_held(&elliptic_data_lock);
	if (size > ELLIPTIC_FRAME_SIZE)
		return;
	for (i = 0; i < ARRAY_SIZE(elliptic_endpoints); i++) {
		size_t pad = ELLIPTIC_FRAME_SIZE - size;

		endpoint = &elliptic_endpoints[i];
		if (!endpoint->opened)
			continue;
		if (kfifo_avail(&endpoint->frames) < ELLIPTIC_FRAME_SIZE)
			kfifo_skip_count(&endpoint->frames, ELLIPTIC_FRAME_SIZE);
		kfifo_in(&endpoint->frames, data, size);
		while (pad) {
			size_t chunk = min(pad, sizeof(zero));

			kfifo_in(&endpoint->frames, zero, chunk);
			pad -= chunk;
		}
		wake_up_interruptible_poll(&endpoint->wait, EPOLLIN | EPOLLRDNORM);
		delivered = true;
	}
	if (delivered)
		__pm_wakeup_event(elliptic_wake, ELLIPTIC_WAKE_MS);
}

void q6elliptic_receive(struct device *dev, const struct apr_resp_pkt *pkt)
{
	const struct elliptic_response *response = pkt->payload;
	struct elliptic_blob *blob;
	u32 id;
	size_t size;

	if (!smp_load_acquire(&elliptic_ready) || pkt->payload_size < (int)sizeof(*response) ||
	    response->module != cpu_to_le32(Q6ELLIPTIC_MODULE_TX))
		return;
	size = le16_to_cpu(response->size);
	if (!size || size > pkt->payload_size - sizeof(*response))
		return;
	id = le32_to_cpu(response->id);

	guard(spinlock_irqsave)(&elliptic_data_lock);
	if (elliptic_afe != dev)
		return;
	switch (id) {
	case ELLIPTIC_ENGINE_DATA:
		elliptic_record(response->data, size);
		break;
	case ELLIPTIC_PROXIMITY:
		__pm_wakeup_event(elliptic_wake, ELLIPTIC_WAKE_MS);
		input_event(elliptic_input, EV_MSC, MSC_RAW, response->data[0] == 0);
		input_sync(elliptic_input);
		break;
	case ELLIPTIC_VERSION:
	case ELLIPTIC_CALIBRATION:
	case ELLIPTIC_CALIBRATION_V2:
	case ELLIPTIC_ML_DATA:
		blob = elliptic_find_blob(id);
		if (!blob || size < blob->size)
			return;
		memcpy(blob->data, response->data, blob->size);
		blob->ready = true;
		blob->pre_iid = false;
		break;
	}
}

static int elliptic_get_setting(struct snd_kcontrol *control, struct snd_ctl_elem_value *value)
{
	const struct soc_mixer_control *mc = (void *)control->private_value;

	guard(mutex)(&elliptic_command_lock);
	value->value.integer.value[0] = elliptic_settings[mc->reg];
	return 0;
}

static void elliptic_request_version(void)
{
	const __le32 query[] = { cpu_to_le32(ELLIPTIC_REQUEST_VERSION), 0, 0 };

	lockdep_assert_held(&elliptic_command_lock);
	scoped_guard(spinlock_irqsave, &elliptic_data_lock) {
		if (elliptic_blobs[ELLIPTIC_BLOB_VERSION].ready)
			return;
	}

	/* Version discovery is optional and must not block engine startup. */
	elliptic_send_locked(query, sizeof(query));
}

static int elliptic_send_setting_locked(enum elliptic_setting setting, s32 value)
{
	const __le32 params[] = { cpu_to_le32(setting), cpu_to_le32(value), 0 };

	lockdep_assert_held(&elliptic_command_lock);
	return elliptic_send_locked(params, sizeof(params));
}

static int elliptic_send_enable_locked(s32 value)
{
	const __le32 params[] = { cpu_to_le32(value), 0, 0, 0 };

	lockdep_assert_held(&elliptic_command_lock);
	return elliptic_send_locked(params, sizeof(params));
}

static int elliptic_replay_locked(bool all)
{
	u8 snapshot[sizeof(elliptic_cal_v2_data)];
	int i, err = 0;

	lockdep_assert_held(&elliptic_command_lock);
	for (i = 0; i < ARRAY_SIZE(elliptic_writable_blobs); i++) {
		struct elliptic_blob *blob = &elliptic_blobs[elliptic_writable_blobs[i]];
		bool replay;

		scoped_guard(spinlock_irqsave, &elliptic_data_lock) {
			replay = all ? blob->ready : blob->pre_iid;
			if (replay) {
				memcpy(snapshot, blob->data, blob->size);
				blob->pre_iid = false;
			}
		}
		if (replay) {
			int ret = elliptic_send_locked(snapshot, blob->size);

			if (ret && !err)
				err = ret;
		}
	}

	for (i = 0; i < ARRAY_SIZE(elliptic_config_settings); i++) {
		enum elliptic_setting setting = elliptic_config_settings[i];

		if (all) {
			if (!elliptic_settings[setting])
				continue;
		} else if (!(elliptic_pre_iid_settings & BIT_ULL(setting))) {
			continue;
		}
		elliptic_pre_iid_settings &= ~BIT_ULL(setting);
		if (elliptic_send_setting_locked(setting, elliptic_settings[setting]) && !err)
			err = -EIO;
	}

	if (!all && (elliptic_pre_iid_settings & BIT_ULL(ELLIPTIC_ENABLE))) {
		elliptic_pre_iid_settings &= ~BIT_ULL(ELLIPTIC_ENABLE);
		if (elliptic_settings[ELLIPTIC_ENABLE])
			elliptic_request_version();
		elliptic_send_enable_locked(elliptic_settings[ELLIPTIC_ENABLE]);
	}

	return err;
}

void q6elliptic_ssr_down(struct device *dev)
{
	guard(mutex)(&elliptic_command_lock);
	guard(spinlock_irqsave)(&elliptic_data_lock);
	if (elliptic_afe != dev)
		return;
	WRITE_ONCE(elliptic_offline, true);
	elliptic_needs_replay = true;
	elliptic_blobs[ELLIPTIC_BLOB_VERSION].ready = false;
	elliptic_settings[ELLIPTIC_ENABLE] = 0;
	elliptic_settings[ELLIPTIC_RX_PORT] = 0;
	elliptic_settings[ELLIPTIC_TX_PORT] = 0;
}

void q6elliptic_ssr_up(struct device *dev)
{
	guard(mutex)(&elliptic_command_lock);
	if (elliptic_afe != dev)
		return;
	WRITE_ONCE(elliptic_offline, false);
	if (elliptic_needs_replay && READ_ONCE(elliptic_instance_id)) {
		if (!elliptic_replay_locked(true))
			elliptic_needs_replay = false;
	}
}

void q6elliptic_set_instance_id_support(bool supported)
{
	bool prev;

	guard(mutex)(&elliptic_command_lock);
	prev = READ_ONCE(elliptic_instance_id);
	WRITE_ONCE(elliptic_instance_id, supported);
	if (!supported || prev || !elliptic_afe || READ_ONCE(elliptic_offline))
		return;

	if (elliptic_needs_replay) {
		if (!elliptic_replay_locked(true))
			elliptic_needs_replay = false;
	} else {
		elliptic_replay_locked(false);
	}
}

static int elliptic_set_setting(enum elliptic_setting setting, s32 value)
{
	bool iid_supported;
	int ret;

	if (!smp_load_acquire(&elliptic_ready))
		return -ENODEV;

	guard(mutex)(&elliptic_command_lock);
	if (!elliptic_afe)
		return -ENODEV;
	iid_supported = READ_ONCE(elliptic_instance_id);
	if (setting == ELLIPTIC_RX_PORT || setting == ELLIPTIC_TX_PORT) {
		if (elliptic_settings[setting] == value)
			return 0;
		ret = q6afe_elliptic_set_pseudo_port(elliptic_afe,
						     setting == ELLIPTIC_RX_PORT, value);
	} else if (setting == ELLIPTIC_RAMP_DOWN) {
		if (!value)
			return 0;
		ret = elliptic_send_enable_locked(-1);
		return ret ?: 1;
	} else if (setting == ELLIPTIC_ENABLE) {
		if (value && elliptic_needs_replay && iid_supported &&
		    !elliptic_replay_locked(true))
			elliptic_needs_replay = false;
		if (value)
			elliptic_request_version();
		ret = elliptic_send_enable_locked(value);
		if (ret == -EINVAL && !iid_supported)
			ret = 0;
	} else {
		ret = elliptic_send_setting_locked(setting, value);
		if (ret == -EINVAL && !iid_supported)
			ret = 0;
	}
	if (ret)
		return ret;
	if (setting != ELLIPTIC_RX_PORT && setting != ELLIPTIC_TX_PORT && !iid_supported)
		elliptic_pre_iid_settings |= BIT_ULL(setting);
	ret = elliptic_settings[setting] != value;
	elliptic_settings[setting] = value;
	return ret;
}

static int elliptic_put_setting(struct snd_kcontrol *control, struct snd_ctl_elem_value *value)
{
	const struct soc_mixer_control *mc = (void *)control->private_value;
	long setting = value->value.integer.value[0];

	if (setting < 0 || setting > mc->max)
		return -EINVAL;
	return elliptic_set_setting(mc->reg, setting);
}

static int elliptic_get_switch(struct snd_kcontrol *control, struct snd_ctl_elem_value *value)
{
	const struct soc_enum *e = (void *)control->private_value;

	guard(mutex)(&elliptic_command_lock);
	value->value.enumerated.item[0] = elliptic_settings[e->shift_l];
	return 0;
}

static int elliptic_put_switch(struct snd_kcontrol *control, struct snd_ctl_elem_value *value)
{
	const struct soc_enum *e = (void *)control->private_value;
	unsigned int item = value->value.enumerated.item[0];

	if (item >= e->items)
		return -EINVAL;
	return elliptic_set_setting(e->shift_l, item);
}

static int elliptic_blob_info(struct snd_kcontrol *control, struct snd_ctl_elem_info *info)
{
	info->type = SNDRV_CTL_ELEM_TYPE_BYTES;
	info->count = elliptic_blobs[control->private_value].size;
	return 0;
}

static int elliptic_blob_get(struct snd_kcontrol *control, struct snd_ctl_elem_value *value)
{
	const struct elliptic_blob *blob = &elliptic_blobs[control->private_value];

	guard(spinlock_irqsave)(&elliptic_data_lock);
	if (!blob->ready) {
		memset(value->value.bytes.data, 0, blob->size);
		return 0;
	}
	memcpy(value->value.bytes.data, blob->data, blob->size);
	return 0;
}

static int elliptic_store_blob(enum elliptic_blob_index index, const void *data, size_t size)
{
	struct elliptic_blob *blob = &elliptic_blobs[index];
	u8 snapshot[sizeof(elliptic_cal_v2_data)];
	bool iid_supported;
	int ret;

	/* Pairs with smp_store_release() in q6elliptic_init(). */
	if (!smp_load_acquire(&elliptic_ready))
		return -ENODEV;
	if (!size || size > blob->size)
		return -EINVAL;

	memcpy(snapshot, data, size);
	if (size < blob->size)
		memset(snapshot + size, 0, blob->size - size);

	guard(mutex)(&elliptic_command_lock);
	if (!elliptic_afe)
		return -ENODEV;
	iid_supported = READ_ONCE(elliptic_instance_id);
	ret = elliptic_send_locked(snapshot, blob->size);
	if (ret && (ret != -EINVAL || iid_supported))
		return ret;

	scoped_guard(spinlock_irqsave, &elliptic_data_lock) {
		memcpy(blob->data, snapshot, blob->size);
		blob->ready = true;
		blob->pre_iid = !iid_supported;
	}
	return 0;
}

static int elliptic_blob_put(struct snd_kcontrol *control, struct snd_ctl_elem_value *value)
{
	const struct elliptic_blob *blob = &elliptic_blobs[control->private_value];
	int ret;

	ret = elliptic_store_blob(control->private_value, value->value.bytes.data, blob->size);
	return ret ?: 1;
}

static const char * const elliptic_on_off[] = { "Off", "On" };
static SOC_ENUM_SINGLE_DECL(elliptic_enable, SND_SOC_NOPM, ELLIPTIC_ENABLE, elliptic_on_off);
static SOC_ENUM_SINGLE_DECL(elliptic_ramp_down, SND_SOC_NOPM, ELLIPTIC_RAMP_DOWN, elliptic_on_off);
static SOC_ENUM_SINGLE_DECL(elliptic_rx_port, SND_SOC_NOPM, ELLIPTIC_RX_PORT, elliptic_on_off);
static SOC_ENUM_SINGLE_DECL(elliptic_tx_port, SND_SOC_NOPM, ELLIPTIC_TX_PORT, elliptic_on_off);

/* The hostless link fixes the dedicated microphone at one channel and 48 kHz. */
static const char * const elliptic_tx_channels[] = { "One" };
static const char * const elliptic_tx_rate[] = { "KHZ_48" };
static SOC_ENUM_SINGLE_EXT_DECL(elliptic_slim_channels, elliptic_tx_channels);
static SOC_ENUM_SINGLE_EXT_DECL(elliptic_slim_rate, elliptic_tx_rate);

static int elliptic_slim_get(struct snd_kcontrol *control, struct snd_ctl_elem_value *value)
{
	value->value.enumerated.item[0] = 0;
	return 0;
}

static int elliptic_slim_put(struct snd_kcontrol *control, struct snd_ctl_elem_value *value)
{
	return value->value.enumerated.item[0] ? -EINVAL : 0;
}

#define ELLIPTIC_SW(_name, _enum) \
	SOC_ENUM_EXT("Ultrasound " _name, _enum, elliptic_get_switch, elliptic_put_switch)
#define ELLIPTIC_CTL(_name, _id, _max) \
	SOC_SINGLE_EXT("Ultrasound " _name, _id, 0, _max, 0, elliptic_get_setting, elliptic_put_setting)
#define ELLIPTIC_BLOB(_name, _id) { \
	.iface = SNDRV_CTL_ELEM_IFACE_MIXER, .name = "Ultrasound " _name, \
	.info = elliptic_blob_info, .get = elliptic_blob_get, .put = elliptic_blob_put, \
	.private_value = _id, \
}

static const struct snd_kcontrol_new elliptic_controls[] = {
	SOC_ENUM_EXT("SLIM_2_TX Channels", elliptic_slim_channels, elliptic_slim_get, elliptic_slim_put),
	SOC_ENUM_EXT("SLIM_2_TX SampleRate", elliptic_slim_rate, elliptic_slim_get, elliptic_slim_put),
	ELLIPTIC_SW("Enable", elliptic_enable),
	ELLIPTIC_SW("RampDown", elliptic_ramp_down),
	ELLIPTIC_SW("Rx Port", elliptic_rx_port),
	ELLIPTIC_SW("Tx Port", elliptic_tx_port),
	ELLIPTIC_CTL("Calibration State", ELLIPTIC_CALIBRATION_STATE, 256),
	ELLIPTIC_CTL("Capture", ELLIPTIC_CAPTURE, 256),
	ELLIPTIC_CTL("Debug Mode", ELLIPTIC_DEBUG_MODE, 256),
	ELLIPTIC_CTL("Event", ELLIPTIC_EVENT, 256),
	ELLIPTIC_CTL("Gain", ELLIPTIC_GAIN, 256),
	ELLIPTIC_CTL("Log Level", ELLIPTIC_LOG_LEVEL, 7),
	ELLIPTIC_CTL("Microphone Index", ELLIPTIC_MICROPHONE_INDEX, 20),
	ELLIPTIC_CTL("Mode", ELLIPTIC_MODE, 1023),
	ELLIPTIC_CTL("Suspend", ELLIPTIC_SUSPEND, 1),
	ELLIPTIC_BLOB("Calibration Data", ELLIPTIC_BLOB_CALIBRATION),
	ELLIPTIC_BLOB("Calibration Ext Data", ELLIPTIC_BLOB_CALIBRATION_V2),
	ELLIPTIC_BLOB("ML", ELLIPTIC_BLOB_ML_DATA),
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Ultrasound Version",
		.access = SNDRV_CTL_ELEM_ACCESS_READ,
		.info = elliptic_blob_info,
		.get = elliptic_blob_get,
		.private_value = ELLIPTIC_BLOB_VERSION,
	},
};

int q6elliptic_add_controls(struct snd_soc_component *component)
{
	return snd_soc_add_component_controls(component, elliptic_controls,
					      ARRAY_SIZE(elliptic_controls));
}

bool q6elliptic_rx_only(struct snd_soc_pcm_runtime *be)
{
	struct snd_soc_dpcm *dpcm;
	bool ultrasound = false;

	snd_soc_dpcm_mutex_assert_held(be);
	for_each_dpcm_fe(be, SNDRV_PCM_STREAM_PLAYBACK, dpcm) {
		if (strcmp(dpcm->fe->dai_link->name, Q6ELLIPTIC_RX_LINK))
			return false;
		ultrasound = true;
	}
	return ultrasound;
}
EXPORT_SYMBOL_GPL(q6elliptic_rx_only);

static ssize_t elliptic_show_hex_blob(enum elliptic_blob_index index, char *buf)
{
	const struct elliptic_blob *blob = &elliptic_blobs[index];
	u8 snapshot[sizeof(elliptic_cal_v2_data)];
	size_t i, size = blob->size;
	int len = 0;

	scoped_guard(spinlock_irqsave, &elliptic_data_lock) {
		if (!blob->ready)
			return -ENODATA;
		memcpy(snapshot, blob->data, size);
	}
	for (i = 0; i < size; i++)
		len += sysfs_emit_at(buf, len, "0x%02x ", snapshot[i]);
	return len + sysfs_emit_at(buf, len, "\n\n");
}

static ssize_t calibration_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	return elliptic_show_hex_blob(ELLIPTIC_BLOB_CALIBRATION, buf);
}

static ssize_t calibration_store(struct kobject *kobj, struct kobj_attribute *attr,
				 const char *buf, size_t count)
{
	int ret = elliptic_store_blob(ELLIPTIC_BLOB_CALIBRATION, buf, count);

	return ret < 0 ? ret : count;
}

static ssize_t calibration_v2_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	return elliptic_show_hex_blob(ELLIPTIC_BLOB_CALIBRATION_V2, buf);
}

static ssize_t calibration_v2_store(struct kobject *kobj, struct kobj_attribute *attr,
				    const char *buf, size_t count)
{
	int ret = elliptic_store_blob(ELLIPTIC_BLOB_CALIBRATION_V2, buf, count);

	return ret < 0 ? ret : count;
}

static ssize_t ml_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	const struct elliptic_blob *blob = &elliptic_blobs[ELLIPTIC_BLOB_ML_DATA];
	__le32 words[16];
	int len = 0, i;

	scoped_guard(spinlock_irqsave, &elliptic_data_lock) {
		if (!blob->ready)
			return -ENODATA;
		memcpy(words, blob->data, sizeof(words));
	}
	for (i = 0; i < ARRAY_SIZE(words); i++)
		len += sysfs_emit_at(buf, len, "0x%08x ", le32_to_cpu(words[i]));
	return len + sysfs_emit_at(buf, len, "\n");
}

static ssize_t ml_store(struct kobject *kobj, struct kobj_attribute *attr,
			const char *buf, size_t count)
{
	int ret = elliptic_store_blob(ELLIPTIC_BLOB_ML_DATA, buf, count);

	return ret < 0 ? ret : count;
}

static ssize_t opmode_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	guard(mutex)(&elliptic_command_lock);
	return sysfs_emit(buf, "%d\n", elliptic_settings[ELLIPTIC_MODE]);
}

static ssize_t version_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	guard(spinlock_irqsave)(&elliptic_data_lock);
	if (!elliptic_blobs[ELLIPTIC_BLOB_VERSION].ready)
		return -ENODATA;

	return sysfs_emit(buf, "%u.%u.%u.%u\n", le32_to_cpu(elliptic_version[0]),
			  le32_to_cpu(elliptic_version[1]), le32_to_cpu(elliptic_version[2]),
			  le32_to_cpu(elliptic_version[3]));
}

static struct kobj_attribute calibration_attr = __ATTR_RW(calibration);
static struct kobj_attribute calibration_v2_attr = __ATTR_RW(calibration_v2);
static struct kobj_attribute ml_attr = __ATTR_RW(ml);
static struct kobj_attribute opmode_attr = __ATTR_RO(opmode);
static struct kobj_attribute version_attr = __ATTR_RO(version);
static struct attribute *elliptic_attrs[] = {
	&calibration_attr.attr,
	&calibration_v2_attr.attr,
	&ml_attr.attr,
	&opmode_attr.attr,
	&version_attr.attr,
	NULL,
};

static const struct attribute_group elliptic_sysfs_group = {
	.name = "engine",
	.attrs = elliptic_attrs,
};

static ssize_t elliptic_event_num(struct file *file, char __user *buf, size_t size, loff_t *pos)
{
	struct input_handle *handle;
	char name[16] = {};

	scoped_guard(mutex, &elliptic_input->mutex) {
		list_for_each_entry(handle, &elliptic_input->h_list, d_node) {
			if (strstarts(handle->name, "event")) {
				strscpy(name, handle->name);
				break;
			}
		}
	}
	return simple_read_from_buffer(buf, size, pos, name, strlen(name));
}

static const struct proc_ops elliptic_event_num_ops = {
	.proc_read = elliptic_event_num,
};

static int __init q6elliptic_init(void)
{
	static const u8 sentinel[4] = { 0xde, 0xad, 0xbe, 0xef };
	struct proc_dir_entry *proc;
	struct kobject *sysfs;
	int i, ret;

	if (!oneplus_sm8150_machine())
		return 0;

	for (i = 0; i < sizeof(elliptic_cal_data); i++)
		elliptic_cal_data[i] = sentinel[i & 3];
	for (i = 0; i < sizeof(elliptic_cal_v2_data); i++)
		elliptic_cal_v2_data[i] = sentinel[i & 3];
	elliptic_blobs[ELLIPTIC_BLOB_CALIBRATION].ready = true;
	elliptic_blobs[ELLIPTIC_BLOB_CALIBRATION_V2].ready = true;
	elliptic_blobs[ELLIPTIC_BLOB_ML_DATA].ready = true;

	for (i = 0; i < ARRAY_SIZE(elliptic_endpoints); i++) {
		struct elliptic_endpoint *endpoint = &elliptic_endpoints[i];

		init_waitqueue_head(&endpoint->wait);
		mutex_init(&endpoint->read_lock);
		ret = misc_register(&endpoint->device);
		if (ret)
			goto unregister_devices;
	}

	elliptic_wake = wakeup_source_register(NULL, "elliptic");
	if (!elliptic_wake) {
		ret = -ENOMEM;
		goto unregister_devices;
	}
	elliptic_input = input_allocate_device();
	if (!elliptic_input) {
		ret = -ENOMEM;
		goto unregister_wake;
	}
	elliptic_input->name = "elliptic_ultrasound_proximity";
	input_set_capability(elliptic_input, EV_MSC, MSC_RAW);
	ret = input_register_device(elliptic_input);
	if (ret) {
		input_free_device(elliptic_input);
		goto unregister_wake;
	}

	ret = -ENOMEM;
	proc = proc_mkdir("ultrasound", NULL);
	if (!proc)
		goto unregister_input;
	if (!proc_create("event_num", 0444, proc, &elliptic_event_num_ops))
		goto remove_proc;
	sysfs = kobject_create_and_add("elliptic", NULL);
	if (!sysfs)
		goto remove_proc;
	ret = sysfs_create_group(sysfs, &elliptic_sysfs_group);
	if (ret) {
		kobject_put(sysfs);
		goto remove_proc;
	}
	smp_store_release(&elliptic_ready, true);
	return 0;

remove_proc:
	proc_remove(proc);
unregister_input:
	input_unregister_device(elliptic_input);
unregister_wake:
	wakeup_source_unregister(elliptic_wake);
unregister_devices:
	while (i--)
		misc_deregister(&elliptic_endpoints[i].device);
	return ret;
}
device_initcall(q6elliptic_init);
