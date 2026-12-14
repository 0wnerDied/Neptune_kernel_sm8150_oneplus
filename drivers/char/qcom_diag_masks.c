// SPDX-License-Identifier: GPL-2.0-only
/*
 * OnePlus 7 vendor log subscriptions. The initial record layout follows
 * the Qualcomm 4.14 diagnostic driver.
 * Copyright (c) 2008-2021, The Linux Foundation. All rights reserved.
 */

#include <linux/compat.h>
#include <linux/fs.h>
#include <linux/list.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pid.h>
#include <linux/poll.h>
#include <linux/sched/signal.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/usb/usbdiag.h>

#define DIAG_MAX_CLIENTS	50
#define DIAG_SSID_SLOTS		200
#define DIAG_EVENT_BYTES	513

/* libdiag uses fixed ioctl numbers and 32-bit records on both ABIs. */
#define DIAG_LSM_DEINIT		9
#define DIAG_QUERY_CON_ALL	40

enum diag_state {
	DIAG_IDLE,
	DIAG_MSG_MASK = 1,
	DIAG_LOG_MASK = 2,
	DIAG_EVENT_MASK = 4,
	DIAG_ALL_MASKS = DIAG_MSG_MASK | DIAG_EVENT_MASK | DIAG_LOG_MASK,
	DIAG_DEINIT = 16,
	DIAG_CLOSED,
};

struct diag_client {
	struct list_head node;
	struct pid *tgid;
	wait_queue_head_t wait;
	struct mutex read_lock;	/* Serialize readers sharing one file. */
	atomic_t state;
	u64 session;
};

static DEFINE_MUTEX(diag_lock);
static LIST_HEAD(diag_clients);

struct diag_msg_header {
	u32 first;
	u32 last;
	u32 slots;
};

struct diag_log_header {
	u8 id;
	u32 items;
} __packed;

static const struct {
	u16 first;
	u16 last;
} diag_ssids[] = {
	{ 0, 134 }, { 500, 506 }, { 1000, 1007 }, { 2000, 2008 },
	{ 3000, 3014 }, { 4000, 4010 }, { 4500, 4584 }, { 4600, 4616 },
	{ 5000, 5036 }, { 5500, 5517 }, { 6000, 6081 }, { 6500, 6521 },
	{ 7000, 7003 }, { 7100, 7111 }, { 7200, 7201 }, { 8000, 8000 },
	{ 8500, 8532 }, { 9000, 9008 }, { 9500, 9521 }, { 10200, 10210 },
	{ 10251, 10255 }, { 10300, 10300 }, { 10350, 10377 }, { 10400, 10416 },
	{ 10500, 10505 }, { 10600, 10620 }, { 0xc000, 0xc063 },
};

static const u16 diag_log_items[16] = {
	[1] = 0xd92, [4] = 0x910, [5] = 0x420, [7] = 0x4ff,
	[10] = 0x38a, [11] = 0x9ff, [13] = 0x1ff,
};

struct diag_masks {
	u64 session;
	unsigned int enabled;
	u32 msg[ARRAY_SIZE(diag_ssids)][DIAG_SSID_SLOTS];
	u8 log[ARRAY_SIZE(diag_log_items)][512];
	u8 event[DIAG_EVENT_BYTES];
};

static struct diag_masks *masks;

#ifdef CONFIG_DIAG_OVER_USB

#define DIAG_APPS_EVENTS	(0xd02 + 1)
#define DIAG_CON_APSS		BIT(0)

enum diag_record {
	DIAG_DATA_EVENT,
	DIAG_DATA_F3,
	DIAG_DATA_LOG,
};

enum diag_command {
	DIAG_EVENT_TOGGLE = 0x60,
	DIAG_LOG_CONFIG = 0x73,
	DIAG_MSG_CONFIG = 0x7d,
	DIAG_EVENT_GET = 0x81,
	DIAG_EVENT_SET = 0x82,
};

enum diag_message_op {
	DIAG_MSG_RANGES = 1,
	DIAG_MSG_GET = 3,
	DIAG_MSG_SET = 4,
	DIAG_MSG_SET_ALL = 5,
};

enum diag_log_op {
	DIAG_LOG_DISABLE = 0,
	DIAG_LOG_RANGES = 1,
	DIAG_LOG_SET = 3,
	DIAG_LOG_GET = 4,
};

static void diag_notify(unsigned int types)
{
	struct diag_client *client;

	lockdep_assert_held(&diag_lock);
	list_for_each_entry(client, &diag_clients, node) {
		if (atomic_read(&client->state) >= DIAG_DEINIT)
			continue;
		atomic_or(types, &client->state);
		wake_up_interruptible(&client->wait);
	}
}

static void diag_publish(enum diag_record record, const void *data, size_t len)
{
	static const enum diag_state types[] = {
		[DIAG_DATA_EVENT] = DIAG_EVENT_MASK,
		[DIAG_DATA_F3] = DIAG_MSG_MASK,
		[DIAG_DATA_LOG] = DIAG_LOG_MASK,
	};

	if (memchr_inv(data, 0, len))
		masks->enabled |= BIT(record);
	else
		masks->enabled &= ~BIT(record);
	diag_notify(types[record]);
}

void qcom_diag_reset(void)
{
	guard(mutex)(&diag_lock);
	if (masks) {
		kvfree(masks);
		masks = NULL;
		diag_notify(DIAG_ALL_MASKS);
	}
}

static size_t diag_msg_command(u8 *p, size_t len)
{
	unsigned int i, first, last, bytes;
	u32 *mask;

	if (len < 2)
		return 0;
	switch (p[1]) {
	case DIAG_MSG_RANGES:
		p[2] = 1;
		p[3] = 0;
		put_unaligned_le32(ARRAY_SIZE(diag_ssids), p + 4);
		for (i = 0; i < ARRAY_SIZE(diag_ssids); i++) {
			put_unaligned_le16(diag_ssids[i].first, p + 8 + 4 * i);
			put_unaligned_le16(diag_ssids[i].last, p + 10 + 4 * i);
		}
		return 8 + 4 * ARRAY_SIZE(diag_ssids);
	case DIAG_MSG_SET_ALL:
		if (len != 8)
			return 0;
		for (i = 0; i < ARRAY_SIZE(diag_ssids); i++)
			memset32(masks->msg[i], get_unaligned_le32(p + 4), DIAG_SSID_SLOTS);
		diag_publish(DIAG_DATA_F3, masks->msg, sizeof(masks->msg));
		p[2] = 1;
		p[3] = 0;
		return 8;
	case DIAG_MSG_GET:
	case DIAG_MSG_SET:
		if (len < 6)
			return 0;
		first = get_unaligned_le16(p + 2);
		last = get_unaligned_le16(p + 4);
		if (last < first)
			return 0;
		for (i = 0; i < ARRAY_SIZE(diag_ssids); i++)
			if (first >= diag_ssids[i].first && last <= diag_ssids[i].last)
				break;
		if (i == ARRAY_SIZE(diag_ssids))
			return 0;
		mask = masks->msg[i] + (first - diag_ssids[i].first);
		bytes = (last - first + 1) * sizeof(*mask);
		if (p[1] == DIAG_MSG_SET) {
			if (len != 8 + bytes)
				return 0;
			memcpy(mask, p + 8, bytes);
			diag_publish(DIAG_DATA_F3, masks->msg, sizeof(masks->msg));
		} else {
			memcpy(p + 8, mask, bytes);
		}
		p[6] = 1;
		p[7] = 0;
		return 8 + bytes;
	default:
		return 0;
	}
}

static size_t diag_log_command(u8 *p, size_t len)
{
	unsigned int i, id, bits, bytes;
	u32 op;

	if (len < 8)
		return 0;
	op = get_unaligned_le32(p + 4);
	memset(p + 1, 0, 3);
	switch (op) {
	case DIAG_LOG_DISABLE:
		memset(masks->log, 0, sizeof(masks->log));
		diag_publish(DIAG_DATA_LOG, masks->log, sizeof(masks->log));
		put_unaligned_le32(0, p + 8);
		return 12;
	case DIAG_LOG_RANGES:
		put_unaligned_le32(0, p + 8);
		for (i = 0; i < ARRAY_SIZE(diag_log_items); i++)
			put_unaligned_le32(diag_log_items[i], p + 12 + 4 * i);
		return 12 + 4 * ARRAY_SIZE(diag_log_items);
	case DIAG_LOG_GET:
	case DIAG_LOG_SET:
		if (len < 12)
			return 0;
		id = get_unaligned_le32(p + 8);
		if (id >= ARRAY_SIZE(diag_log_items) || !diag_log_items[id])
			return 0;
		bits = diag_log_items[id];
		if (op == DIAG_LOG_SET) {
			if (len < 16)
				return 0;
			bits = get_unaligned_le32(p + 12);
			if (!bits || bits > diag_log_items[id])
				return 0;
			bytes = DIV_ROUND_UP(bits, 8);
			if (len != 16 + bytes)
				return 0;
			memset(masks->log[id], 0, sizeof(masks->log[id]));
			memcpy(masks->log[id], p + 16, bytes);
			masks->log[id][bytes - 1] &= GENMASK((bits - 1) % 8, 0);
			diag_publish(DIAG_DATA_LOG, masks->log, sizeof(masks->log));
		}
		put_unaligned_le32(0, p + 8);
		put_unaligned_le32(id, p + 12);
		put_unaligned_le32(bits, p + 16);
		bytes = DIV_ROUND_UP(bits, 8);
		memcpy(p + 20, masks->log[id], bytes);
		return 20 + bytes;
	default:
		return 0;
	}
}

static size_t diag_event_command(u8 *p, size_t len)
{
	unsigned int bits, bytes;

	if (p[0] == DIAG_EVENT_TOGGLE) {
		if (len != 2 || p[1] > 1)
			return 0;
		bytes = DIV_ROUND_UP(DIAG_APPS_EVENTS, 8);
		memset(masks->event, p[1] ? 0xff : 0, bytes);
		masks->event[bytes - 1] &= GENMASK((DIAG_APPS_EVENTS - 1) % 8, 0);
		diag_publish(DIAG_DATA_EVENT, masks->event, sizeof(masks->event));
		p[1] = 0;
		p[2] = 0;
		return 3;
	}
	if (p[0] == DIAG_EVENT_SET) {
		if (len < 6)
			return 0;
		bits = get_unaligned_le16(p + 4);
		if (!bits || bits > DIAG_APPS_EVENTS)
			return 0;
		bytes = DIV_ROUND_UP(bits, 8);
		if (len != 6 + bytes)
			return 0;
		memset(masks->event, 0, sizeof(masks->event));
		memcpy(masks->event, p + 6, bytes);
		masks->event[bytes - 1] &= GENMASK((bits - 1) % 8, 0);
		diag_publish(DIAG_DATA_EVENT, masks->event, sizeof(masks->event));
	}
	memset(p + 1, 0, 3);
	put_unaligned_le16(DIAG_APPS_EVENTS, p + 4);
	bytes = DIV_ROUND_UP(DIAG_APPS_EVENTS, 8);
	memcpy(p + 6, masks->event, bytes);
	return 6 + bytes;
}

/* The caller supplies a DIAG_USB_CMD_SIZE buffer for the in-place reply. */
size_t qcom_diag_command(u64 session, u8 *packet, size_t len)
{
	static_assert(8 + DIAG_SSID_SLOTS * sizeof(u32) <= DIAG_USB_CMD_SIZE);
	static_assert(20 + sizeof(masks->log[0]) <= DIAG_USB_CMD_SIZE);
	static_assert(6 + DIAG_EVENT_BYTES <= DIAG_USB_CMD_SIZE);

	guard(mutex)(&diag_lock);
	if (!session || !len || len > DIAG_USB_CMD_SIZE || usb_diag_session() != session)
		return 0;
	if (!masks) {
		masks = kvzalloc_obj(*masks);
		if (!masks)
			return 0;
		masks->session = session;
	}
	switch (packet[0]) {
	case DIAG_MSG_CONFIG:
		return diag_msg_command(packet, len);
	case DIAG_LOG_CONFIG:
		return diag_log_command(packet, len);
	case DIAG_EVENT_GET:
	case DIAG_EVENT_SET:
	case DIAG_EVENT_TOGGLE:
		return diag_event_command(packet, len);
	default:
		return 0;
	}
}
#endif

static int diag_open(struct inode *inode, struct file *file)
{
	struct diag_client *client, *other;
	unsigned int count = 0;

	guard(mutex)(&diag_lock);
	list_for_each_entry(other, &diag_clients, node) {
		if (other->tgid == task_tgid(current))
			return -EEXIST;
		count++;
	}
	if (count == DIAG_MAX_CLIENTS)
		return -EBUSY;

	client = kzalloc_obj(*client);
	if (!client)
		return -ENOMEM;

	client->tgid = get_pid(task_tgid(current));
	init_waitqueue_head(&client->wait);
	mutex_init(&client->read_lock);
	atomic_set(&client->state, DIAG_ALL_MASKS);
	list_add(&client->node, &diag_clients);
	file->private_data = client;
	return stream_open(inode, file);
}

static int diag_release(struct inode *inode, struct file *file)
{
	struct diag_client *client = file->private_data;

	scoped_guard(mutex, &diag_lock)
		list_del(&client->node);
	put_pid(client->tgid);
	kfree(client);
	return 0;
}

static long diag_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct diag_client *client = file->private_data;
	u32 capabilities[3] = { };

	if (client->tgid != task_tgid(current))
		return -EPERM;

	switch (cmd) {
	case DIAG_QUERY_CON_ALL:
#ifdef CONFIG_DIAG_OVER_USB
		if (usb_diag_session())
			capabilities[0] = DIAG_CON_APSS;
#endif
		if (copy_to_user((void __user *)arg, capabilities, sizeof(capabilities)))
			return -EFAULT;
		return 0;
	case DIAG_LSM_DEINIT:
		scoped_guard(mutex, &diag_lock)
			atomic_set(&client->state, DIAG_DEINIT);
		wake_up_interruptible(&client->wait);
		return 1;
	default:
		return -ENOTTY;
	}
}

/*
 * With no collector attached, every message, event and log bit is clear.
 * Write just the headers over zeroed userspace storage to avoid allocating
 * a 22 KiB message mask for each subscriber.
 */
static ssize_t diag_snapshot(u32 type, char __user *buf, size_t room,
			     const struct diag_masks *snapshot)
{
	const size_t stride = sizeof(struct diag_msg_header) + DIAG_SSID_SLOTS * sizeof(u32);
	size_t size = sizeof(type);
	unsigned int i;

	switch (type) {
	case DIAG_MSG_MASK:
		size += ARRAY_SIZE(diag_ssids) * stride;
		break;
	case DIAG_EVENT_MASK:
		size += DIAG_EVENT_BYTES;
		break;
	case DIAG_LOG_MASK:
		for (i = 0; i < ARRAY_SIZE(diag_log_items); i++)
			size += sizeof(struct diag_log_header) + DIV_ROUND_UP(diag_log_items[i], 8);
		break;
	case DIAG_DEINIT:
		break;
	default:
		return -EINVAL;
	}
	if (room < size)
		return -EMSGSIZE;
	if (copy_to_user(buf, &type, sizeof(type)))
		return -EFAULT;
	buf += sizeof(type);
	if (!snapshot && clear_user(buf, size - sizeof(type)))
		return -EFAULT;

	if (type == DIAG_MSG_MASK) {
		for (i = 0; i < ARRAY_SIZE(diag_ssids); i++) {
			struct diag_msg_header header = {
				.first = diag_ssids[i].first,
				.last = diag_ssids[i].last,
				.slots = DIAG_SSID_SLOTS,
			};

			if (copy_to_user(buf, &header, sizeof(header)))
				return -EFAULT;
			if (snapshot && copy_to_user(buf + sizeof(header), snapshot->msg[i],
						     sizeof(snapshot->msg[i])))
				return -EFAULT;
			buf += stride;
		}
	} else if (type == DIAG_EVENT_MASK) {
		if (snapshot && copy_to_user(buf, snapshot->event, DIAG_EVENT_BYTES))
			return -EFAULT;
	} else if (type == DIAG_LOG_MASK) {
		for (i = 0; i < ARRAY_SIZE(diag_log_items); i++) {
			struct diag_log_header header = {
				.id = i,
				.items = diag_log_items[i],
			};

			if (copy_to_user(buf, &header, sizeof(header)))
				return -EFAULT;
			if (snapshot && copy_to_user(buf + sizeof(header), snapshot->log[i],
						     DIV_ROUND_UP(header.items, 8)))
				return -EFAULT;
			buf += sizeof(header) + DIV_ROUND_UP(header.items, 8);
		}
	}
	return size;
}

static ssize_t diag_read(struct file *file, char __user *buf, size_t len,
			 loff_t *offset)
{
	struct diag_client *client = file->private_data;
	struct diag_masks *snapshot __free(kvfree) = NULL;
	unsigned int state, type;
	ssize_t ret;

	if (client->tgid != task_tgid(current))
		return -EPERM;
	if (!len)
		return 0;
	ret = mutex_lock_interruptible(&client->read_lock);
	if (ret)
		return ret;
	if (!(file->f_flags & O_NONBLOCK)) {
		ret = wait_event_interruptible(client->wait,
					       atomic_read(&client->state) != DIAG_IDLE);
		if (ret)
			goto out;
	}

	scoped_guard(mutex, &diag_lock) {
		state = atomic_read(&client->state);
		if (state == DIAG_CLOSED || state == DIAG_IDLE) {
			ret = state == DIAG_CLOSED ? 0 : -EAGAIN;
			goto out;
		}
		if (state & DIAG_MSG_MASK)
			type = DIAG_MSG_MASK;
		else if (state & DIAG_EVENT_MASK)
			type = DIAG_EVENT_MASK;
		else if (state & DIAG_LOG_MASK)
			type = DIAG_LOG_MASK;
		else
			type = DIAG_DEINIT;

		if (type != DIAG_DEINIT) {
			if (masks) {
				snapshot = kvmemdup(masks, sizeof(*masks), GFP_KERNEL);
				if (!snapshot) {
					ret = -ENOMEM;
					goto out;
				}
			}
			/* Keep updates arriving during a user copy pending. */
			atomic_andnot(type, &client->state);
		}
	}

	ret = diag_snapshot(type, buf, len, snapshot);
	if (ret < 0) {
		guard(mutex)(&diag_lock);
		if (atomic_read(&client->state) < DIAG_DEINIT) {
			atomic_or(type, &client->state);
			wake_up_interruptible(&client->wait);
		}
	} else if (type == DIAG_DEINIT) {
		atomic_cmpxchg(&client->state, DIAG_DEINIT, DIAG_CLOSED);
	} else {
		WRITE_ONCE(client->session, snapshot ? snapshot->session : 0);
	}
out:
	mutex_unlock(&client->read_lock);
	return ret;
}

static __poll_t diag_poll(struct file *file, poll_table *wait)
{
	struct diag_client *client = file->private_data;

	if (client->tgid != task_tgid(current))
		return EPOLLERR;
	poll_wait(file, &client->wait, wait);
	switch (atomic_read(&client->state)) {
	case DIAG_IDLE:
		return 0;
	case DIAG_CLOSED:
		return EPOLLHUP;
	default:
		return EPOLLIN | EPOLLRDNORM;
	}
}

/* libdiag reports success as zero bytes written. */
static ssize_t diag_write(struct file *file, const char __user *buf, size_t count,
			  loff_t *offset)
{
#ifdef CONFIG_DIAG_OVER_USB
	u8 *data __free(kfree) = NULL;
	struct diag_client *client = file->private_data;
	u64 session = usb_diag_session();
	u32 type;

	if (client->tgid != task_tgid(current))
		return -EPERM;
	if (count < sizeof(type))
		return -EBADMSG;
	if (!session || READ_ONCE(client->session) != session ||
	    atomic_read(&client->state) >= DIAG_DEINIT)
		return -EIO;
	count -= sizeof(type);
	if (!count || count > SZ_16K)
		return -EBADMSG;
	if (get_user(type, (const u32 __user *)buf))
		return -EFAULT;
	if (type > DIAG_DATA_LOG)
		return -EINVAL;
	data = memdup_user(buf + sizeof(type), count);
	if (IS_ERR(data))
		return PTR_ERR(data);
	scoped_guard(mutex, &diag_lock) {
		if (!masks || masks->session != session || !(masks->enabled & BIT(type)) ||
		    atomic_read(&client->state) >= DIAG_DEINIT)
			return -EIO;
	}
	return usb_diag_write(session, data, count);
#else
	return count < sizeof(u32) ? -EBADMSG : -EIO;
#endif
}

static const struct file_operations diag_fops = {
	.owner = THIS_MODULE,
	.open = diag_open,
	.release = diag_release,
	.read = diag_read,
	.write = diag_write,
	.poll = diag_poll,
	.unlocked_ioctl = diag_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static struct miscdevice diag_miscdev = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "diag",
	.fops = &diag_fops,
};

#ifdef CONFIG_DIAG_OVER_USB
bool qcom_diag_available(void)
{
	return !IS_ERR_OR_NULL(diag_miscdev.this_device);
}
#endif

static int __init diag_init(void)
{
	if (!of_machine_is_compatible("oneplus,guacamole") &&
	    !of_machine_is_compatible("oneplus,guacamoleb"))
		return -ENODEV;

	return misc_register(&diag_miscdev);
}
module_init(diag_init);

static void __exit diag_exit(void)
{
	misc_deregister(&diag_miscdev);
}
module_exit(diag_exit);

MODULE_DESCRIPTION("OnePlus SM8150 diagnostic mask subscriptions");
MODULE_LICENSE("GPL");
