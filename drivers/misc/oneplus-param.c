// SPDX-License-Identifier: GPL-2.0-only
/*
 * OnePlus 7 Pro (guacamole) /dev/param compatibility driver.
 */
#define pr_fmt(fmt) "oneplus-param: " fmt

#include <linux/cleanup.h>
#include <linux/err.h>
#include <linux/export.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/minmax.h>
#include <linux/miscdevice.h>
#include <linux/mutex.h>
#include <linux/oneplus/param_rw.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>

#define PARAM_PARTITION_PATH	"/dev/block/bootdevice/by-name/param"
#define PARAM_ZONE_SIZE		SZ_1M
#define PARAM_CHUNK_MAX		ONEPLUS_PARAM_SID_LENGTH

static DEFINE_MUTEX(param_lock);
static u8 *param_cache;

static u8 *param_ensure_cache_locked(void)
{
	lockdep_assert_held(&param_lock);

	if (!param_cache)
		param_cache = vzalloc(PARAM_ZONE_SIZE);
	return param_cache;
}

static ssize_t param_partition_read(void *buf, size_t count, loff_t offset)
{
	struct file *filp;
	loff_t pos = offset;
	ssize_t ret;

	filp = filp_open(PARAM_PARTITION_PATH, O_RDONLY, 0);
	if (IS_ERR(filp))
		return PTR_ERR(filp);

	ret = kernel_read(filp, buf, count, &pos);
	filp_close(filp, NULL);
	return ret;
}

static ssize_t param_partition_write(const void *buf, size_t count,
				     loff_t offset)
{
	struct file *filp;
	loff_t pos = offset;
	ssize_t ret;

	filp = filp_open(PARAM_PARTITION_PATH, O_RDWR | O_SYNC, 0);
	if (IS_ERR(filp))
		return PTR_ERR(filp);

	ret = kernel_write(filp, buf, count, &pos);
	filp_close(filp, NULL);
	return ret;
}

static int param_validate_range(u32 sid_index, u32 offset, int length,
				loff_t *file_offset)
{
	u64 base;

	if (length < 0 || offset > ONEPLUS_PARAM_SID_LENGTH ||
	    (u32)length > ONEPLUS_PARAM_SID_LENGTH - offset)
		return -EINVAL;

	base = (u64)sid_index * ONEPLUS_PARAM_SID_LENGTH + offset;
	if (base > PARAM_ZONE_SIZE || (u64)length > PARAM_ZONE_SIZE - base)
		return -EINVAL;

	*file_offset = (loff_t)base;
	return 0;
}

int get_param_by_index_and_offset(u32 sid_index, u32 offset, void *buf,
				  int length)
{
	loff_t file_offset;
	ssize_t nread;
	u8 *cache;
	int ret;

	if (!buf)
		return -EINVAL;

	ret = param_validate_range(sid_index, offset, length, &file_offset);
	if (ret)
		return ret;
	if (!length)
		return 0;

	guard(mutex)(&param_lock);
	nread = param_partition_read(buf, length, file_offset);
	if (nread == length) {
		cache = param_ensure_cache_locked();
		if (cache)
			memcpy(cache + file_offset, buf, length);
		return length;
	}

	cache = param_ensure_cache_locked();
	if (!cache)
		return -ENOMEM;

	memcpy(buf, cache + file_offset, length);
	return length;
}
EXPORT_SYMBOL_GPL(get_param_by_index_and_offset);

int set_param_by_index_and_offset(u32 sid_index, u32 offset, const void *buf,
				  int length)
{
	loff_t file_offset;
	ssize_t written;
	u8 *cache;
	int ret;

	if (!buf)
		return -EINVAL;

	ret = param_validate_range(sid_index, offset, length, &file_offset);
	if (ret)
		return ret;
	if (!length)
		return 0;

	guard(mutex)(&param_lock);
	cache = param_ensure_cache_locked();
	if (cache)
		memcpy(cache + file_offset, buf, length);

	written = param_partition_write(buf, length, file_offset);
	if (written < 0 && written != -ENOENT && written != -ENXIO &&
	    written != -EACCES)
		return (int)written;

	return length;
}
EXPORT_SYMBOL_GPL(set_param_by_index_and_offset);

static ssize_t param_dev_read(struct file *file, char __user *buff,
			      size_t count, loff_t *pos)
{
	ssize_t done = 0;
	u8 *chunk;

	if (*pos < 0 || *pos >= PARAM_ZONE_SIZE)
		return 0;

	count = min_t(size_t, count, (size_t)(PARAM_ZONE_SIZE - *pos));
	if (!count)
		return 0;

	chunk = kmalloc(PARAM_CHUNK_MAX, GFP_KERNEL);
	if (!chunk)
		return -ENOMEM;

	while (count) {
		u32 sid = (u32)(*pos / ONEPLUS_PARAM_SID_LENGTH);
		u32 off = (u32)(*pos % ONEPLUS_PARAM_SID_LENGTH);
		size_t step = min_t(size_t, count,
				    ONEPLUS_PARAM_SID_LENGTH - off);
		int ret;

		ret = get_param_by_index_and_offset(sid, off, chunk, (int)step);
		if (ret < 0) {
			done = done ?: ret;
			break;
		}
		if (copy_to_user(buff + done, chunk, step)) {
			done = -EFAULT;
			break;
		}
		*pos += step;
		done += step;
		count -= step;
	}

	kfree(chunk);
	return done;
}

static ssize_t param_dev_write(struct file *file, const char __user *buff,
			       size_t count, loff_t *pos)
{
	ssize_t done = 0;
	u8 *chunk;

	if (*pos < 0 || *pos >= PARAM_ZONE_SIZE)
		return -ENOSPC;

	count = min_t(size_t, count, (size_t)(PARAM_ZONE_SIZE - *pos));
	if (!count)
		return 0;

	chunk = kmalloc(PARAM_CHUNK_MAX, GFP_KERNEL);
	if (!chunk)
		return -ENOMEM;

	while (count) {
		u32 sid = (u32)(*pos / ONEPLUS_PARAM_SID_LENGTH);
		u32 off = (u32)(*pos % ONEPLUS_PARAM_SID_LENGTH);
		size_t step = min_t(size_t, count,
				    ONEPLUS_PARAM_SID_LENGTH - off);
		int ret;

		if (copy_from_user(chunk, buff + done, step)) {
			done = -EFAULT;
			break;
		}
		ret = set_param_by_index_and_offset(sid, off, chunk, (int)step);
		if (ret < 0) {
			done = done ?: ret;
			break;
		}
		*pos += step;
		done += step;
		count -= step;
	}

	kfree(chunk);
	return done;
}

static const struct file_operations param_dev_fops = {
	.owner = THIS_MODULE,
	.read = param_dev_read,
	.write = param_dev_write,
	.llseek = default_llseek,
};

static struct miscdevice param_miscdev = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "param",
	.fops = &param_dev_fops,
};

static int __init oneplus_param_init(void)
{
	int ret;

	ret = misc_register(&param_miscdev);
	if (ret)
		pr_err("failed to register /dev/param: %d\n", ret);

	return ret;
}
device_initcall(oneplus_param_init);
