// SPDX-License-Identifier: GPL-2.0-only

#include <linux/compat.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/kstrtox.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/poll.h>
#include <linux/uaccess.h>

#define ULTRASOUND_SEND_ACK		_IOW('S', 0, int)
#define ULTRASOUND_RECEIVE_ACK		_IOR('S', 1, int *)

struct ultrasound_channel {
	struct miscdevice miscdev;
	/* Serializes the notification and acknowledgment slots. */
	struct mutex lock;
	wait_queue_head_t wait;
	bool ready;
	int state;
	int ack;
	int empty_read;
};

static struct ultrasound_channel *ultrasound_channel(struct file *file)
{
	return container_of(file->private_data, struct ultrasound_channel, miscdev);
}

static ssize_t ultrasound_write(struct file *file, const char __user *buf,
				size_t count, loff_t *pos)
{
	struct ultrasound_channel *channel = ultrasound_channel(file);
	int state, ret;

	if (!count)
		return 0;
	ret = kstrtoint_from_user(buf, count, 10, &state);
	if (ret)
		return ret;

	scoped_guard(mutex, &channel->lock) {
		channel->state = state;
		WRITE_ONCE(channel->ready, true);
	}
	wake_up_interruptible_poll(&channel->wait, EPOLLIN | EPOLLRDNORM);
	return count;
}

static ssize_t ultrasound_read(struct file *file, char __user *buf,
			       size_t count, loff_t *pos)
{
	struct ultrasound_channel *channel = ultrasound_channel(file);

	if (!count)
		return 0;

	guard(mutex)(&channel->lock);
	if (!channel->ready)
		return channel->empty_read;
	count = min(count, sizeof(channel->state));
	if (copy_to_user(buf, &channel->state, count))
		return -EFAULT;
	WRITE_ONCE(channel->ready, false);
	return count;
}

static __poll_t ultrasound_poll(struct file *file, poll_table *wait)
{
	struct ultrasound_channel *channel = ultrasound_channel(file);

	poll_wait(file, &channel->wait, wait);
	return READ_ONCE(channel->ready) ? EPOLLIN | EPOLLRDNORM : 0;
}

static long ultrasound_ioctl(struct file *file, unsigned int cmd,
			     unsigned long arg)
{
	struct ultrasound_channel *channel = ultrasound_channel(file);

	guard(mutex)(&channel->lock);
	switch (cmd) {
	case ULTRASOUND_SEND_ACK:
		channel->ack = arg == 1;
		return 0;
	case ULTRASOUND_RECEIVE_ACK:
		if (put_user(channel->ack, (int __user *)arg))
			return -EFAULT;
		channel->ack = -1;
		return 0;
	default:
		return -ENOTTY;
	}
}

#ifdef CONFIG_COMPAT
static long ultrasound_compat_ioctl(struct file *file, unsigned int cmd,
				    unsigned long arg)
{
	if (cmd == _IOR('S', 1, compat_uptr_t))
		return ultrasound_ioctl(file, ULTRASOUND_RECEIVE_ACK,
					(unsigned long)compat_ptr(arg));
	if (cmd == ULTRASOUND_SEND_ACK)
		return ultrasound_ioctl(file, cmd, arg);
	return -ENOTTY;
}
#endif

static const struct file_operations ultrasound_fops = {
	.owner = THIS_MODULE,
	.open = nonseekable_open,
	.read = ultrasound_read,
	.write = ultrasound_write,
	.poll = ultrasound_poll,
	.unlocked_ioctl = ultrasound_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = ultrasound_compat_ioctl,
#endif
};

static struct ultrasound_channel audio_ultrasound = {
	.miscdev = {
		.name = "audio_ultrasound",
		.minor = MISC_DYNAMIC_MINOR,
		.fops = &ultrasound_fops,
	},
	.lock = __MUTEX_INITIALIZER(audio_ultrasound.lock),
	.wait = __WAIT_QUEUE_HEAD_INITIALIZER(audio_ultrasound.wait),
	.ack = -1,
};

static struct ultrasound_channel sensor_ultrasound = {
	.miscdev = {
		.name = "sensor_ultrasound",
		.minor = MISC_DYNAMIC_MINOR,
		.fops = &ultrasound_fops,
	},
	.lock = __MUTEX_INITIALIZER(sensor_ultrasound.lock),
	.wait = __WAIT_QUEUE_HEAD_INITIALIZER(sensor_ultrasound.wait),
	.ack = -1,
	.empty_read = -EAGAIN,
};

static int __init oneplus_audio_sensor_init(void)
{
	int ret;

	ret = misc_register(&audio_ultrasound.miscdev);
	if (ret)
		return ret;

	ret = misc_register(&sensor_ultrasound.miscdev);
	if (ret)
		misc_deregister(&audio_ultrasound.miscdev);

	return ret;
}
module_init(oneplus_audio_sensor_init);

static void __exit oneplus_audio_sensor_exit(void)
{
	misc_deregister(&sensor_ultrasound.miscdev);
	misc_deregister(&audio_ultrasound.miscdev);
}
module_exit(oneplus_audio_sensor_exit);

MODULE_DESCRIPTION("OnePlus ultrasound HAL notifications");
MODULE_LICENSE("GPL");
