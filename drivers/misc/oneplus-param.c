// SPDX-License-Identifier: GPL-2.0-only
/*
 * OnePlus 7 Pro (guacamole) /dev/param compatibility driver.
 */
#define pr_fmt(fmt) "oneplus-param: " fmt

#include <linux/bitmap.h>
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
#include <linux/xarray.h>

#define PARAM_PARTITION_PATH	"/dev/block/bootdevice/by-name/param"
#define PARAM_ZONE_SIZE		SZ_1M
#define PARAM_BOUNCE_SIZE	SZ_4K

struct param_staged_sid {
	DECLARE_BITMAP(dirty, ONEPLUS_PARAM_SID_LENGTH);
	u8 data[ONEPLUS_PARAM_SID_LENGTH];
};

static DEFINE_MUTEX(param_lock);
static DEFINE_XARRAY(param_staging_xa);

static bool param_partition_deferred_err(long err)
{
	return err == -ENOENT || err == -ENXIO || err == -EACCES;
}

static int param_stage_sid_locked(u32 sid_index, u32 offset, const void *buf,
				  size_t length)
{
	struct param_staged_sid *entry;
	void *res;

	lockdep_assert_held(&param_lock);

	entry = xa_load(&param_staging_xa, sid_index);
	if (!entry) {
		entry = kzalloc(sizeof(*entry), GFP_KERNEL);
		if (!entry)
			return -ENOMEM;
		res = xa_store(&param_staging_xa, sid_index, entry, GFP_KERNEL);
		if (xa_is_err(res)) {
			kfree(entry);
			return xa_err(res);
		}
	}

	memcpy(entry->data + offset, buf, length);
	bitmap_set(entry->dirty, offset, length);
	return 0;
}

static int param_stage_range_locked(loff_t offset, const u8 *buf, size_t count)
{
	size_t done = 0;

	lockdep_assert_held(&param_lock);

	while (done < count) {
		loff_t cur = offset + done;
		u32 sid = (u32)(cur / ONEPLUS_PARAM_SID_LENGTH);
		u32 off = (u32)(cur % ONEPLUS_PARAM_SID_LENGTH);
		size_t step = min_t(size_t, count - done,
				    ONEPLUS_PARAM_SID_LENGTH - off);
		int ret;

		ret = param_stage_sid_locked(sid, off, buf + done, step);
		if (ret)
			return ret;
		done += step;
	}

	return 0;
}

static void param_overlay_staging_locked(loff_t offset, u8 *buf, size_t count)
{
	size_t done = 0;

	lockdep_assert_held(&param_lock);

	if (xa_empty(&param_staging_xa))
		return;

	while (done < count) {
		loff_t cur = offset + done;
		u32 sid = (u32)(cur / ONEPLUS_PARAM_SID_LENGTH);
		u32 off = (u32)(cur % ONEPLUS_PARAM_SID_LENGTH);
		size_t step = min_t(size_t, count - done,
				    ONEPLUS_PARAM_SID_LENGTH - off);
		struct param_staged_sid *entry;

		entry = xa_load(&param_staging_xa, sid);
		if (entry) {
			unsigned long start = off;
			unsigned long end = off + step;

			while (start < end) {
				unsigned long run_start, run_end;

				run_start = find_next_bit(entry->dirty, end, start);
				if (run_start >= end)
					break;
				run_end = find_next_zero_bit(entry->dirty, end, run_start);
				memcpy(buf + done + (run_start - off),
				       entry->data + run_start,
				       run_end - run_start);
				start = run_end;
			}
		}
		done += step;
	}
}

static int param_flush_staging_with_file_locked(struct file *filp)
{
	struct param_staged_sid *entry;
	unsigned long idx;

	lockdep_assert_held(&param_lock);

	xa_for_each(&param_staging_xa, idx, entry) {
		unsigned long start = 0;

		while (start < ONEPLUS_PARAM_SID_LENGTH) {
			unsigned long run_start, run_end;
			size_t len;
			loff_t pos;
			ssize_t written;

			run_start = find_next_bit(entry->dirty,
						  ONEPLUS_PARAM_SID_LENGTH, start);
			if (run_start >= ONEPLUS_PARAM_SID_LENGTH)
				break;
			run_end = find_next_zero_bit(entry->dirty,
						     ONEPLUS_PARAM_SID_LENGTH,
						     run_start);
			len = run_end - run_start;
			pos = (loff_t)idx * ONEPLUS_PARAM_SID_LENGTH + run_start;
			written = kernel_write(filp, entry->data + run_start, len, &pos);
			if (written != (ssize_t)len)
				return written < 0 ? (int)written : -EIO;
			bitmap_clear(entry->dirty, run_start, len);
			start = run_end;
		}

		xa_erase(&param_staging_xa, idx);
		kfree(entry);
	}

	return 0;
}

static struct file *param_open_for_read_locked(void)
{
	struct file *filp;

	lockdep_assert_held(&param_lock);

	if (!xa_empty(&param_staging_xa)) {
		filp = filp_open(PARAM_PARTITION_PATH, O_RDWR | O_SYNC, 0);
		if (!IS_ERR(filp)) {
			param_flush_staging_with_file_locked(filp);
			return filp;
		}
	}

	return filp_open(PARAM_PARTITION_PATH, O_RDONLY, 0);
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
	struct file *filp;
	loff_t file_offset;
	ssize_t nread;
	int ret;

	if (!buf)
		return -EINVAL;

	ret = param_validate_range(sid_index, offset, length, &file_offset);
	if (ret)
		return ret;
	if (!length)
		return 0;

	guard(mutex)(&param_lock);
	filp = param_open_for_read_locked();
	if (!IS_ERR(filp)) {
		loff_t pos = file_offset;

		nread = kernel_read(filp, buf, length, &pos);
		filp_close(filp, NULL);
	} else {
		nread = PTR_ERR(filp);
	}

	if (nread == length) {
		param_overlay_staging_locked(file_offset, buf, length);
		return length;
	}

	memset(buf, 0, length);
	param_overlay_staging_locked(file_offset, buf, length);
	return length;
}
EXPORT_SYMBOL_GPL(get_param_by_index_and_offset);

int set_param_by_index_and_offset(u32 sid_index, u32 offset, const void *buf,
				  int length)
{
	struct file *filp;
	loff_t file_offset;
	ssize_t written;
	int ret;

	if (!buf)
		return -EINVAL;

	ret = param_validate_range(sid_index, offset, length, &file_offset);
	if (ret)
		return ret;
	if (!length)
		return 0;

	guard(mutex)(&param_lock);
	filp = filp_open(PARAM_PARTITION_PATH, O_RDWR | O_SYNC, 0);
	if (!IS_ERR(filp)) {
		loff_t pos = file_offset;

		param_flush_staging_with_file_locked(filp);
		written = kernel_write(filp, buf, length, &pos);
		filp_close(filp, NULL);
		if (written == length)
			return length;
		if (written < 0 && !param_partition_deferred_err(written))
			return (int)written;
		if (written >= 0)
			return -EIO;
	} else if (!param_partition_deferred_err(PTR_ERR(filp))) {
		return PTR_ERR(filp);
	}

	ret = param_stage_sid_locked(sid_index, offset, buf, length);
	if (ret)
		return ret;

	return length;
}
EXPORT_SYMBOL_GPL(set_param_by_index_and_offset);

static ssize_t param_dev_read(struct file *file, char __user *buff,
			      size_t count, loff_t *pos)
{
	struct file *filp;
	size_t bounce_len;
	ssize_t done = 0;
	u8 *bounce;

	if (*pos < 0 || *pos >= PARAM_ZONE_SIZE)
		return 0;

	count = min_t(size_t, count, (size_t)(PARAM_ZONE_SIZE - *pos));
	if (!count)
		return 0;

	bounce_len = min_t(size_t, count, PARAM_BOUNCE_SIZE);
	bounce = kmalloc(bounce_len, GFP_KERNEL);
	if (!bounce)
		return -ENOMEM;

	guard(mutex)(&param_lock);
	filp = param_open_for_read_locked();

	while (count) {
		size_t step = min_t(size_t, count, bounce_len);
		loff_t file_pos = *pos;

		if (!IS_ERR(filp)) {
			ssize_t nread = kernel_read(filp, bounce, step, &file_pos);

			if (nread == (ssize_t)step) {
				param_overlay_staging_locked(*pos, bounce, step);
			} else {
				memset(bounce, 0, step);
				param_overlay_staging_locked(*pos, bounce, step);
			}
		} else {
			memset(bounce, 0, step);
			param_overlay_staging_locked(*pos, bounce, step);
		}

		if (copy_to_user(buff + done, bounce, step)) {
			done = -EFAULT;
			break;
		}
		*pos += step;
		done += step;
		count -= step;
	}

	if (!IS_ERR(filp))
		filp_close(filp, NULL);
	kfree(bounce);
	return done;
}

static ssize_t param_dev_write(struct file *file, const char __user *buff,
			       size_t count, loff_t *pos)
{
	struct file *filp;
	size_t bounce_len;
	ssize_t done = 0;
	u8 *bounce;

	if (*pos < 0 || *pos >= PARAM_ZONE_SIZE)
		return -ENOSPC;

	count = min_t(size_t, count, (size_t)(PARAM_ZONE_SIZE - *pos));
	if (!count)
		return 0;

	bounce_len = min_t(size_t, count, PARAM_BOUNCE_SIZE);
	bounce = kmalloc(bounce_len, GFP_KERNEL);
	if (!bounce)
		return -ENOMEM;

	guard(mutex)(&param_lock);
	filp = filp_open(PARAM_PARTITION_PATH, O_RDWR | O_SYNC, 0);
	if (!IS_ERR(filp)) {
		param_flush_staging_with_file_locked(filp);
	} else if (!param_partition_deferred_err(PTR_ERR(filp))) {
		kfree(bounce);
		return PTR_ERR(filp);
	}

	while (count) {
		size_t step = min_t(size_t, count, bounce_len);
		loff_t file_pos = *pos;

		if (copy_from_user(bounce, buff + done, step)) {
			done = -EFAULT;
			break;
		}

		if (!IS_ERR(filp)) {
			ssize_t written = kernel_write(filp, bounce, step, &file_pos);

			if (written < 0) {
				if (param_partition_deferred_err(written)) {
					int ret = param_stage_range_locked(*pos, bounce, step);

					if (ret) {
						done = done ?: ret;
						break;
					}
				} else {
					done = done ?: written;
					break;
				}
			} else if (written != (ssize_t)step) {
				done = done ?: -EIO;
				break;
			}
		} else {
			int ret = param_stage_range_locked(*pos, bounce, step);

			if (ret) {
				done = done ?: ret;
				break;
			}
		}

		*pos += step;
		done += step;
		count -= step;
	}

	if (!IS_ERR(filp))
		filp_close(filp, NULL);
	kfree(bounce);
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
