// SPDX-License-Identifier: GPL-2.0-only
#include <linux/err.h>
#include <linux/fs.h>
#include <linux/kref.h>
#include <linux/list.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/poll.h>
#include <linux/slab.h>

#include "icnss_dump.h"

static int enable_ramdumps;
module_param(enable_ramdumps, int, 0644);
MODULE_PARM_DESC(enable_ramdumps, "Enable ICNSS firmware memory dumps");

struct icnss_dump {
	struct miscdevice misc;
	struct kref refs;
	struct mutex lock;
	struct list_head readers;
	wait_queue_head_t wait;
	void *snapshot;
	size_t size;
	unsigned int pending;
	bool removed;
};

struct icnss_dump_reader {
	struct list_head node;
	struct icnss_dump *dump;
	bool ready;
};

static void icnss_dump_free(struct kref *refs)
{
	struct icnss_dump *dump = container_of(refs, struct icnss_dump, refs);

	kfree(dump);
}

static int icnss_dump_open(struct inode *inode, struct file *file)
{
	struct miscdevice *misc = file->private_data;
	struct icnss_dump *dump = container_of(misc, struct icnss_dump, misc);
	struct icnss_dump_reader *reader;

	reader = kzalloc_obj(*reader);
	if (!reader)
		return -ENOMEM;

	kref_get(&dump->refs);
	reader->dump = dump;
	file->private_data = reader;
	mutex_lock(&dump->lock);
	list_add_tail(&reader->node, &dump->readers);
	mutex_unlock(&dump->lock);
	return nonseekable_open(inode, file);
}

static void icnss_dump_consume(struct icnss_dump_reader *reader)
{
	struct icnss_dump *dump = reader->dump;

	lockdep_assert_held(&dump->lock);
	if (!reader->ready)
		return;
	WRITE_ONCE(reader->ready, false);
	if (--dump->pending == 0) {
		kvfree(dump->snapshot);
		dump->snapshot = NULL;
		dump->size = 0;
	}
}

static int icnss_dump_close(struct inode *inode, struct file *file)
{
	struct icnss_dump_reader *reader = file->private_data;
	struct icnss_dump *dump = reader->dump;

	mutex_lock(&dump->lock);
	list_del(&reader->node);
	icnss_dump_consume(reader);
	mutex_unlock(&dump->lock);
	kfree(reader);
	kref_put(&dump->refs, icnss_dump_free);
	return 0;
}

static ssize_t icnss_dump_read(struct file *file, char __user *buf,
			       size_t count, loff_t *pos)
{
	struct icnss_dump_reader *reader = file->private_data;
	struct icnss_dump *dump = reader->dump;
	ssize_t ret;

	if (!count)
		return 0;

	for (;;) {
		mutex_lock(&dump->lock);
		if (dump->removed) {
			mutex_unlock(&dump->lock);
			return -ENODEV;
		}
		if (reader->ready)
			break;
		mutex_unlock(&dump->lock);

		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;
		ret = wait_event_interruptible(dump->wait, READ_ONCE(reader->ready) ||
							   READ_ONCE(dump->removed));
		if (ret)
			return ret;
	}

	ret = simple_read_from_buffer(buf, count, pos, dump->snapshot, dump->size);
	if (ret <= 0) {
		*pos = 0;
		icnss_dump_consume(reader);
	}
	mutex_unlock(&dump->lock);
	return ret;
}

static __poll_t icnss_dump_poll(struct file *file, poll_table *wait)
{
	struct icnss_dump_reader *reader = file->private_data;
	struct icnss_dump *dump = reader->dump;

	poll_wait(file, &dump->wait, wait);
	if (READ_ONCE(dump->removed))
		return EPOLLHUP | EPOLLERR;
	if (READ_ONCE(reader->ready))
		return EPOLLIN | EPOLLRDNORM;
	return 0;
}

static const struct file_operations icnss_dump_fops = {
	.owner = THIS_MODULE,
	.open = icnss_dump_open,
	.release = icnss_dump_close,
	.read = icnss_dump_read,
	.poll = icnss_dump_poll,
};

struct icnss_dump *icnss_dump_register(struct device *parent)
{
	struct icnss_dump *dump;
	int ret;

	dump = kzalloc_obj(*dump);
	if (!dump)
		return ERR_PTR(-ENOMEM);

	kref_init(&dump->refs);
	mutex_init(&dump->lock);
	INIT_LIST_HEAD(&dump->readers);
	init_waitqueue_head(&dump->wait);
	dump->misc.minor = MISC_DYNAMIC_MINOR;
	dump->misc.name = "ramdump_wcss_msa0";
	dump->misc.fops = &icnss_dump_fops;
	dump->misc.parent = parent;
	dump->misc.mode = 0640;
	ret = misc_register(&dump->misc);
	if (ret) {
		kfree(dump);
		return ERR_PTR(ret);
	}
	return dump;
}
EXPORT_SYMBOL_GPL(icnss_dump_register);

void icnss_dump_unregister(struct icnss_dump *dump)
{
	struct icnss_dump_reader *reader;

	misc_deregister(&dump->misc);
	mutex_lock(&dump->lock);
	WRITE_ONCE(dump->removed, true);
	list_for_each_entry(reader, &dump->readers, node)
		icnss_dump_consume(reader);
	mutex_unlock(&dump->lock);
	wake_up_interruptible(&dump->wait);
	kref_put(&dump->refs, icnss_dump_free);
}
EXPORT_SYMBOL_GPL(icnss_dump_unregister);

bool icnss_dump_requested(struct icnss_dump *dump)
{
	guard(mutex)(&dump->lock);
	return READ_ONCE(enable_ramdumps) && !dump->removed &&
	       !dump->pending && !list_empty(&dump->readers);
}
EXPORT_SYMBOL_GPL(icnss_dump_requested);

/* On success, the device owns the snapshot and releases it with kvfree(). */
int icnss_dump_submit(struct icnss_dump *dump, void *snapshot, size_t len)
{
	struct icnss_dump_reader *reader;

	if (!snapshot || !len)
		return -EINVAL;

	guard(mutex)(&dump->lock);
	if (!READ_ONCE(enable_ramdumps) || dump->removed || list_empty(&dump->readers))
		return -EPIPE;
	if (dump->pending)
		return -EBUSY;

	dump->snapshot = snapshot;
	dump->size = len;
	list_for_each_entry(reader, &dump->readers, node) {
		WRITE_ONCE(reader->ready, true);
		dump->pending++;
	}
	wake_up_interruptible(&dump->wait);
	return 0;
}
EXPORT_SYMBOL_GPL(icnss_dump_submit);

MODULE_DESCRIPTION("Qualcomm ICNSS ramdump device");
MODULE_LICENSE("GPL");
