// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2013-2019 NXP Semiconductors
 * Copyright (C) 2017 Google Inc.
 */

#include <linux/compat.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/rwsem.h>
#include <linux/oneplus/boot_mode.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/uaccess.h>

#include "pn8xt.h"

#define P73_MAX_TRANSFER 258

struct pn8xt_ese {
	struct kref ref;
	struct spi_device *spi;
	struct pn8xt_nfc *nfc;
	struct miscdevice miscdev;
	struct rw_semaphore access;
	struct mutex read_lock; /* Serialize use of rx_buf. */
	struct mutex write_lock; /* Serialize use of tx_buf. */
	u8 *rx_buf;
	u8 *tx_buf;
};

static void p73_free(struct kref *ref)
{
	struct pn8xt_ese *ese = container_of(ref, struct pn8xt_ese, ref);

	pn8xt_nfc_put(ese->nfc);
	kfree(ese);
}

static int p73_open(struct inode *inode, struct file *file)
{
	struct pn8xt_ese *ese = container_of(file->private_data, struct pn8xt_ese, miscdev);

	kref_get(&ese->ref);
	file->private_data = ese;
	return stream_open(inode, file);
}

static int p73_release(struct inode *inode, struct file *file)
{
	struct pn8xt_ese *ese = file->private_data;

	kref_put(&ese->ref, p73_free);
	return 0;
}

static ssize_t p73_read(struct file *file, char __user *buf, size_t count, loff_t *pos)
{
	struct pn8xt_ese *ese = file->private_data;
	int ret;

	if (!count)
		return 0;

	guard(rwsem_read)(&ese->access);
	if (!ese->spi)
		return -ENODEV;

	count = min_t(size_t, count, P73_MAX_TRANSFER);
	guard(mutex)(&ese->read_lock);
	ret = spi_read(ese->spi, ese->rx_buf, count);
	if (ret)
		return -EIO;
	if (copy_to_user(buf, ese->rx_buf, count))
		return -EFAULT;

	/* The original P73 SPI ABI returns zero after copying the response. */
	return 0;
}

static ssize_t p73_write(struct file *file, const char __user *buf, size_t count, loff_t *pos)
{
	struct pn8xt_ese *ese = file->private_data;
	int ret;

	if (!count)
		return 0;

	guard(rwsem_read)(&ese->access);
	if (!ese->spi)
		return -ENODEV;

	count = min_t(size_t, count, P73_MAX_TRANSFER);
	guard(mutex)(&ese->write_lock);
	if (copy_from_user(ese->tx_buf, buf, count))
		return -EFAULT;

	ret = spi_write(ese->spi, ese->tx_buf, count);
	if (ret)
		return -EIO;
	return count;
}

static long p73_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct pn8xt_ese *ese = file->private_data;
	unsigned int nfc_cmd;

	switch (cmd) {
	case P73_SET_SPI_PWR:
		nfc_cmd = PN8XT_SET_SPI_PWR;
		break;
	case P73_GET_SPI_STATUS:
		nfc_cmd = PN8XT_GET_PWR_STATUS;
		break;
	case P73_GET_ACCESS:
		nfc_cmd = PN8XT_GET_ESE_ACCESS;
		break;
	case P73_SET_PWR_SCM:
		nfc_cmd = PN8XT_SET_POWER_SCM;
		break;
	case P73_SET_DN_STATUS:
		nfc_cmd = PN8XT_SET_DN_STATUS;
		break;
	case P73_INHIBIT_PWR_CNTRL:
		nfc_cmd = PN8XT_SECURE_TIMER_SESSION;
		break;
	default:
		return -ENOTTY;
	}

	if (!READ_ONCE(ese->spi))
		return -ENODEV;
	return pn8xt_nfc_ioctl(ese->nfc, nfc_cmd, arg);
}

#ifdef CONFIG_COMPAT
static long p73_compat_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	if (cmd == P73_GET_SPI_STATUS)
		arg = (unsigned long)compat_ptr(arg);
	return p73_ioctl(file, cmd, arg);
}
#endif

static const struct file_operations p73_fops = {
	.owner = THIS_MODULE,
	.open = p73_open,
	.release = p73_release,
	.read = p73_read,
	.write = p73_write,
	.unlocked_ioctl = p73_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = p73_compat_ioctl,
#endif
};

static int p73_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct gpio_desc *reset;
	struct pn8xt_ese *ese;
	int ret;

	if (get_second_board_absent() == 1)
		return -ENODEV;

	reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(reset))
		return dev_err_probe(dev, PTR_ERR(reset), "failed to get eSE reset GPIO\n");

	spi->bits_per_word = 8;
	if ((spi->mode & SPI_MODE_X_MASK) != SPI_MODE_0)
		return dev_err_probe(dev, -EINVAL, "P73 requires SPI mode 0\n");
	ret = spi_setup(spi);
	if (ret)
		return ret;

	ese = kzalloc_obj(*ese);
	if (!ese)
		return -ENOMEM;

	ese->nfc = pn8xt_nfc_get_peer(dev);
	if (IS_ERR(ese->nfc)) {
		ret = dev_err_probe(dev, PTR_ERR(ese->nfc), "failed to find PN553 controller\n");
		kfree(ese);
		return ret;
	}

	kref_init(&ese->ref);
	init_rwsem(&ese->access);
	mutex_init(&ese->read_lock);
	mutex_init(&ese->write_lock);
	ese->spi = spi;
	ese->rx_buf = devm_kmalloc(dev, P73_MAX_TRANSFER, GFP_KERNEL);
	if (!ese->rx_buf) {
		ret = -ENOMEM;
		goto put;
	}
	ese->tx_buf = devm_kmalloc(dev, P73_MAX_TRANSFER, GFP_KERNEL);
	if (!ese->tx_buf) {
		ret = -ENOMEM;
		goto put;
	}

	ese->miscdev = (struct miscdevice){
		.minor = MISC_DYNAMIC_MINOR,
		.name = "p73",
		.fops = &p73_fops,
		.parent = dev,
	};
	ret = misc_register(&ese->miscdev);
	if (ret)
		goto put;

	spi_set_drvdata(spi, ese);
	return 0;

put:
	kref_put(&ese->ref, p73_free);
	return ret;
}

static void p73_remove(struct spi_device *spi)
{
	struct pn8xt_ese *ese = spi_get_drvdata(spi);

	misc_deregister(&ese->miscdev);
	scoped_guard(rwsem_write, &ese->access)
		WRITE_ONCE(ese->spi, NULL);
	kref_put(&ese->ref, p73_free);
}

static const struct of_device_id p73_of_match[] = {
	{ .compatible = "nxp,p73" },
	{ .compatible = "" }
};
MODULE_DEVICE_TABLE(of, p73_of_match);

static const struct spi_device_id p73_ids[] = { { "p73" }, {} };
MODULE_DEVICE_TABLE(spi, p73_ids);

struct spi_driver pn8xt_ese_driver = {
	.driver = {
		.name = "p73-legacy",
		.of_match_table = p73_of_match,
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.id_table = p73_ids,
	.probe = p73_probe,
	.remove = p73_remove,
};
