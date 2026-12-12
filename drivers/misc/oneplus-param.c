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
#include <linux/io.h>
#include <linux/minmax.h>
#include <linux/miscdevice.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/oneplus/guacamole.h>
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

static void __iomem *param_snapshot;
static DEFINE_MUTEX(param_lock);
static DEFINE_XARRAY(param_staging_xa);
static u8 param_bounce_buf[PARAM_BOUNCE_SIZE];

static bool param_partition_deferred_err(long err)
{
	return err == -ENOENT || err == -ENXIO;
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
			/* Dirty bytes still overlay a partial flush. */
			param_flush_staging_with_file_locked(filp);
			return filp;
		}
	}

	if (param_snapshot)
		return NULL;
	return filp_open(PARAM_PARTITION_PATH, O_RDONLY, 0);
}

static void param_read_locked(struct file *filp, loff_t pos, void *buf,
			      size_t len)
{
	loff_t offset = pos;

	if (param_snapshot) {
		memcpy_fromio(buf, param_snapshot + pos, len);
		return;
	}

	if (IS_ERR(filp) || kernel_read(filp, buf, len, &offset) != len)
		memset(buf, 0, len);
	param_overlay_staging_locked(pos, buf, len);
}

static int param_write_locked(struct file *filp, loff_t pos, const void *buf,
			      size_t len)
{
	loff_t offset = pos;
	ssize_t written;
	int ret;

	if (IS_ERR(filp)) {
		ret = PTR_ERR(filp);
		if (!param_partition_deferred_err(ret))
			return ret;
		ret = param_stage_sid_locked(pos / ONEPLUS_PARAM_SID_LENGTH,
					     pos % ONEPLUS_PARAM_SID_LENGTH,
					     buf, len);
		if (ret)
			return ret;
	} else {
		ret = param_flush_staging_with_file_locked(filp);
		if (ret)
			return ret;
		written = kernel_write(filp, buf, len, &offset);
		if (written <= 0)
			return written ?: -EIO;
		len = written;
	}

	if (param_snapshot) {
		memcpy_toio(param_snapshot + pos, buf, len);
		/* Publish write-combined firmware data before dropping the lock. */
		wmb();
	}
	return len;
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
	param_read_locked(filp, file_offset, buf, length);
	if (!IS_ERR_OR_NULL(filp))
		filp_close(filp, NULL);
	return length;
}
EXPORT_SYMBOL_GPL(get_param_by_index_and_offset);

int set_param_by_index_and_offset(u32 sid_index, u32 offset, const void *buf,
				  int length)
{
	struct file *filp;
	loff_t file_offset;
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
	ret = param_write_locked(filp, file_offset, buf, length);
	if (!IS_ERR(filp))
		filp_close(filp, NULL);
	return ret > 0 && ret < length ? -EIO : ret;
}
EXPORT_SYMBOL_GPL(set_param_by_index_and_offset);

static ssize_t param_dev_read(struct file *file, char __user *buff,
			      size_t count, loff_t *pos)
{
	struct file *filp;
	ssize_t done = 0;

	if (*pos < 0 || *pos >= PARAM_ZONE_SIZE)
		return 0;

	count = min_t(size_t, count, (size_t)(PARAM_ZONE_SIZE - *pos));
	if (!count)
		return 0;

	guard(mutex)(&param_lock);
	filp = param_open_for_read_locked();

	while (count) {
		size_t step = min_t(size_t, count, sizeof(param_bounce_buf));

		param_read_locked(filp, *pos, param_bounce_buf, step);
		if (copy_to_user(buff + done, param_bounce_buf, step)) {
			done = done ?: -EFAULT;
			break;
		}
		*pos += step;
		done += step;
		count -= step;
	}

	if (!IS_ERR_OR_NULL(filp))
		filp_close(filp, NULL);
	return done;
}

static ssize_t param_dev_write(struct file *file, const char __user *buff,
			       size_t count, loff_t *pos)
{
	struct file *filp;
	ssize_t done = 0;

	if (*pos < 0 || *pos >= PARAM_ZONE_SIZE)
		return -ENOSPC;

	count = min_t(size_t, count, (size_t)(PARAM_ZONE_SIZE - *pos));
	if (!count)
		return 0;

	guard(mutex)(&param_lock);
	filp = filp_open(PARAM_PARTITION_PATH, O_RDWR | O_SYNC, 0);

	while (count) {
		size_t step = min_t(size_t, count, ONEPLUS_PARAM_SID_LENGTH -
				    *pos % ONEPLUS_PARAM_SID_LENGTH);
		int ret;

		if (copy_from_user(param_bounce_buf, buff + done, step)) {
			done = done ?: -EFAULT;
			break;
		}
		ret = param_write_locked(filp, *pos, param_bounce_buf, step);
		if (ret < 0) {
			done = done ?: ret;
			break;
		}

		*pos += ret;
		done += ret;
		count -= ret;
		if (ret != step)
			break;
	}

	if (!IS_ERR(filp))
		filp_close(filp, NULL);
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
	struct device_node *reserved, *node;
	struct reserved_mem *rmem;
	int ret;

	if (oneplus_sm8150_machine()) {
		reserved = of_find_node_by_path("/reserved-memory");
		node = of_get_child_by_name(reserved, "param_mem");
		of_node_put(reserved);
		if (node) {
			rmem = of_property_read_bool(node, "no-map") ?
				of_reserved_mem_lookup(node) : NULL;
			of_node_put(node);
			if (!rmem || rmem->size != PARAM_ZONE_SIZE)
				return -EINVAL;
			param_snapshot = ioremap_wc(rmem->base, rmem->size);
			if (!param_snapshot)
				return -ENOMEM;
		}
	}

	ret = misc_register(&param_miscdev);
	if (ret) {
		if (param_snapshot) {
			iounmap(param_snapshot);
			param_snapshot = NULL;
		}
		pr_err("failed to register /dev/param: %d\n", ret);
	}

	return ret;
}
device_initcall(oneplus_param_init);
