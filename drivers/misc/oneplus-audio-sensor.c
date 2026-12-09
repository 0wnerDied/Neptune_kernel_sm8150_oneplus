// SPDX-License-Identifier: GPL-2.0-only

#include <linux/compat.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/kstrtox.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/poll.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>

#define ULTRASOUND_SEND_ACK		_IOW('S', 0, int)
#define ULTRASOUND_RECEIVE_ACK		_IOR('S', 1, int *)

struct ultrasound_channel {
	struct miscdevice miscdev;
	/* wait.lock serializes ready, state, and ack slots. */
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

	spin_lock_irq(&channel->wait.lock);
	channel->state = state;
	WRITE_ONCE(channel->ready, true);
	wake_up_locked_poll(&channel->wait, EPOLLIN | EPOLLRDNORM);
	spin_unlock_irq(&channel->wait.lock);
	return count;
}

static ssize_t ultrasound_read(struct file *file, char __user *buf,
			       size_t count, loff_t *pos)
{
	struct ultrasound_channel *channel = ultrasound_channel(file);
	int state;
	bool ready;

	if (!count)
		return 0;

	spin_lock_irq(&channel->wait.lock);
	ready = channel->ready;
	if (ready) {
		state = channel->state;
		WRITE_ONCE(channel->ready, false);
	}
	spin_unlock_irq(&channel->wait.lock);

	if (!ready)
		return channel->empty_read;

	count = min(count, sizeof(state));
	if (copy_to_user(buf, &state, count))
		return -EFAULT;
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
	int ack;

	switch (cmd) {
	case ULTRASOUND_SEND_ACK:
		spin_lock_irq(&channel->wait.lock);
		channel->ack = arg == 1;
		spin_unlock_irq(&channel->wait.lock);
		return 0;
	case ULTRASOUND_RECEIVE_ACK:
		spin_lock_irq(&channel->wait.lock);
		ack = channel->ack;
		channel->ack = -1;
		spin_unlock_irq(&channel->wait.lock);
		if (put_user(ack, (int __user *)arg))
			return -EFAULT;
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
	.wait = __WAIT_QUEUE_HEAD_INITIALIZER(audio_ultrasound.wait),
	.ack = -1,
};

static struct ultrasound_channel sensor_ultrasound = {
	.miscdev = {
		.name = "sensor_ultrasound",
		.minor = MISC_DYNAMIC_MINOR,
		.fops = &ultrasound_fops,
	},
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
