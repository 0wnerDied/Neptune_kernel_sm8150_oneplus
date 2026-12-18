// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2010 Trusted Logic S.A.
 * Copyright (C) 2013-2019 NXP Semiconductors
 * Copyright (C) 2015-2017 The Linux Foundation
 */

#include <linux/clk.h>
#include <linux/compat.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/oneplus/boot_mode.h>
#include <linux/pinctrl/consumer.h>
#include <linux/pm_wakeirq.h>
#include <linux/poll.h>
#include <linux/regulator/consumer.h>
#include <linux/rwsem.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/uaccess.h>

#include "pn8xt.h"

#define PN553_MAX_TRANSFER 512
#define PN553_WAKEUP_MS 500
#define PN553_WAKE_HANDOFF_MS 200
#define PN553_ROM_REPLY_LEN 14
#define PN553_ROM_READY_US 2000000

struct pn8xt_nfc {
	struct kref ref;
	struct i2c_client *client;
	struct pn8xt_power *power;
	struct miscdevice miscdev;
	struct miscdevice nq_miscdev;
	struct gpio_desc *irq_gpio;
	struct rw_semaphore access;
	struct mutex read_lock; /* Serialize use of rx_buf. */
	struct mutex write_lock; /* Serialize use of tx_buf. */
	wait_queue_head_t read_wait;
	spinlock_t irq_lock; /* Keep the IRQ enable depth balanced. */
	bool irq_enabled;
	bool irq_wake;
	bool wake_handoff;
	bool removed;
	u8 *rx_buf;
	u8 *tx_buf;
};

static struct i2c_driver pn8xt_nfc_driver;

static void pn553_set_irq(struct pn8xt_nfc *nfc, bool enable)
{
	scoped_guard(spinlock_irqsave, &nfc->irq_lock) {
		if (nfc->irq_enabled == enable)
			return;
		WRITE_ONCE(nfc->irq_enabled, enable);
		if (!enable)
			disable_irq_nosync(nfc->client->irq);
	}
	if (enable)
		enable_irq(nfc->client->irq);
}

static irqreturn_t pn553_irq(int irq, void *data)
{
	struct pn8xt_nfc *nfc = data;
	struct device *dev = &nfc->client->dev;

	if (device_may_wakeup(dev))
		pm_wakeup_event(dev, PN553_WAKEUP_MS);
	pn553_set_irq(nfc, false);
	wake_up_interruptible(&nfc->read_wait);
	return IRQ_HANDLED;
}

static void pn553_free(struct kref *ref)
{
	struct pn8xt_nfc *nfc = container_of(ref, struct pn8xt_nfc, ref);

	kfree(nfc);
}

void pn8xt_nfc_put(struct pn8xt_nfc *nfc)
{
	kref_put(&nfc->ref, pn553_free);
}

struct pn8xt_nfc *pn8xt_nfc_get_peer(struct device *dev)
{
	struct device_node *node __free(device_node) = NULL;
	struct i2c_client *client;
	struct pn8xt_nfc *nfc = ERR_PTR(-EPROBE_DEFER);

	node = of_parse_phandle(dev->of_node, "nxp,nfcc", 0);
	if (!node)
		return ERR_PTR(-EINVAL);

	client = of_find_i2c_device_by_node(node);
	if (!client)
		return nfc;

	device_lock(&client->dev);
	if (client->dev.driver == &pn8xt_nfc_driver.driver) {
		if (!device_link_add(dev, &client->dev, DL_FLAG_AUTOREMOVE_CONSUMER)) {
			nfc = ERR_PTR(-EINVAL);
		} else {
			nfc = i2c_get_clientdata(client);
			kref_get(&nfc->ref);
		}
	}
	device_unlock(&client->dev);
	put_device(&client->dev);
	return nfc;
}

static int pn553_open(struct inode *inode, struct file *file)
{
	struct miscdevice *misc = file->private_data;
	struct pn8xt_nfc *nfc = dev_get_drvdata(misc->parent);

	kref_get(&nfc->ref);
	file->private_data = nfc;
	return stream_open(inode, file);
}

static int pn553_release(struct inode *inode, struct file *file)
{
	pn8xt_nfc_put(file->private_data);
	return 0;
}

static int pn553_wait_for_data(struct pn8xt_nfc *nfc, bool nonblock)
{
	int ret;

	for (;;) {
		if (READ_ONCE(nfc->removed))
			return -ENODEV;

		ret = gpiod_get_value_cansleep(nfc->irq_gpio);
		if (ret)
			return min(ret, 0);
		if (nonblock)
			return -EAGAIN;

		pn553_set_irq(nfc, true);
		ret = gpiod_get_value_cansleep(nfc->irq_gpio);
		if (!ret)
			ret = wait_event_interruptible(nfc->read_wait,
						       READ_ONCE(nfc->removed) ||
							       !READ_ONCE(nfc->irq_enabled));
		pn553_set_irq(nfc, false);
		if (ret < 0)
			return ret;
	}
}

static ssize_t pn553_read(struct file *file, char __user *buf, size_t count, loff_t *pos)
{
	struct pn8xt_nfc *nfc = file->private_data;
	int ret;

	if (!count)
		return 0;

	guard(rwsem_read)(&nfc->access);
	guard(mutex)(&nfc->read_lock);
	ret = pn553_wait_for_data(nfc, file->f_flags & O_NONBLOCK);
	if (ret)
		return ret;

	count = min_t(size_t, count, PN553_MAX_TRANSFER);
	ret = i2c_master_recv(nfc->client, nfc->rx_buf, count);
	usleep_range(1000, 1100);
	if (ret > 0) {
		if (copy_to_user(buf, nfc->rx_buf, ret))
			return -EFAULT;
		if (device_may_wakeup(&nfc->client->dev) &&
		    !gpiod_get_value_cansleep(nfc->irq_gpio)) {
			pm_relax(&nfc->client->dev);
			if (xchg(&nfc->wake_handoff, false))
				pm_wakeup_event(&nfc->client->dev,
						PN553_WAKE_HANDOFF_MS);
		}
	}
	return ret;
}

static ssize_t pn553_write(struct file *file, const char __user *buf, size_t count, loff_t *pos)
{
	struct pn8xt_nfc *nfc = file->private_data;
	int ret;

	if (!count)
		return 0;

	guard(rwsem_read)(&nfc->access);
	if (READ_ONCE(nfc->removed))
		return -ENODEV;

	count = min_t(size_t, count, PN553_MAX_TRANSFER);
	guard(mutex)(&nfc->write_lock);
	if (copy_from_user(nfc->tx_buf, buf, count))
		return -EFAULT;

	ret = i2c_master_send(nfc->client, nfc->tx_buf, count);
	usleep_range(1000, 1100);
	if (ret != count)
		return -EIO;
	return ret;
}

static __poll_t pn553_poll(struct file *file, poll_table *wait)
{
	struct pn8xt_nfc *nfc = file->private_data;
	int level;

	poll_wait(file, &nfc->read_wait, wait);
	guard(rwsem_read)(&nfc->access);
	if (READ_ONCE(nfc->removed))
		return EPOLLERR | EPOLLHUP;

	/*
	 * The legacy PN553 transport waits for data in read(). Its HAL
	 * treats repeated select timeouts as controller failures even
	 * when no command is pending. Keep readiness polling for nq-nci
	 * and nonblocking readers.
	 */
	if (!(file->f_flags & O_NONBLOCK) && iminor(file_inode(file)) == nfc->miscdev.minor)
		return DEFAULT_POLLMASK;

	level = gpiod_get_value_cansleep(nfc->irq_gpio);
	if (!level) {
		pn553_set_irq(nfc, true);
		level = gpiod_get_value_cansleep(nfc->irq_gpio);
	}
	if (level < 0)
		return EPOLLERR;
	return (level ? EPOLLIN | EPOLLRDNORM : 0) | EPOLLOUT | EPOLLWRNORM;
}

long pn8xt_nfc_ioctl(struct pn8xt_nfc *nfc, unsigned int cmd, unsigned long arg)
{
	guard(rwsem_read)(&nfc->access);
	if (READ_ONCE(nfc->removed))
		return -ENODEV;
	return pn8xt_power_ioctl(nfc->power, cmd, arg);
}

static long pn553_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	return pn8xt_nfc_ioctl(file->private_data, cmd, arg);
}

#ifdef CONFIG_COMPAT
static long pn553_compat_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	if (cmd == PN8XT_GET_PWR_STATUS)
		arg = (unsigned long)compat_ptr(arg);
	return pn553_ioctl(file, cmd, arg);
}
#endif

static const struct file_operations pn553_fops = {
	.owner = THIS_MODULE,
	.open = pn553_open,
	.release = pn553_release,
	.read = pn553_read,
	.write = pn553_write,
	.poll = pn553_poll,
	.unlocked_ioctl = pn553_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = pn553_compat_ioctl,
#endif
};

#if defined(DEBUG) || defined(CONFIG_DYNAMIC_DEBUG)
static bool pn553_rom_debug_enabled(void)
{
#ifdef DEBUG
	return true;
#else
	DEFINE_DYNAMIC_DEBUG_METADATA(descriptor, "boot ROM hardware version probe");
	return DYNAMIC_DEBUG_BRANCH(descriptor);
#endif
}

static int pn553_read_rom_version(struct pn8xt_nfc *nfc)
{
	/* Boot ROM Get Version frame, including its CRC. */
	static const u8 get_version[] = { 0x00, 0x04, 0xf1, 0x00, 0x00, 0x00, 0x6e, 0xef };
	int level, ret;

	if (!pn553_rom_debug_enabled())
		return 0;

	ret = pn8xt_power_ioctl(nfc->power, PN8XT_SET_PWR, PN553_DOWNLOAD_RESET);
	if (ret)
		return ret;

	memcpy(nfc->rx_buf, get_version, sizeof(get_version));
	ret = i2c_master_send(nfc->client, nfc->rx_buf, sizeof(get_version));
	if (ret != sizeof(get_version)) {
		ret = ret < 0 ? ret : -EIO;
		goto power_off;
	}

	ret = read_poll_timeout(gpiod_get_value_cansleep, level, level,
				1000, PN553_ROM_READY_US, false, nfc->irq_gpio);
	if (ret)
		goto power_off;
	if (level < 0) {
		ret = level;
		goto power_off;
	}

	ret = i2c_master_recv(nfc->client, nfc->rx_buf, PN553_ROM_REPLY_LEN);
	if (ret == PN553_ROM_REPLY_LEN && !nfc->rx_buf[2]) {
		dev_dbg(&nfc->client->dev, "boot ROM hardware version %#x\n", nfc->rx_buf[3]);
		ret = 0;
	} else if (ret >= 0) {
		ret = -EIO;
	}

power_off:
	pn8xt_power_ioctl(nfc->power, PN8XT_SET_PWR, PN553_POWER_OFF);
	return ret;
}
#else
static inline int pn553_read_rom_version(struct pn8xt_nfc *nfc)
{
	return 0;
}
#endif

static int pn553_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gpio_desc *enable, *download, *ese_enable, *clock_request;
	struct pn8xt_nfc *nfc;
	struct clk *ref_clk;
	int ret;

	if (get_second_board_absent() == 1)
		return -ENODEV;
	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -EOPNOTSUPP;
	if (client->irq <= 0)
		return dev_err_probe(dev, -EINVAL, "missing NFC interrupt\n");

	ret = devm_regulator_get_enable_optional(dev, "vdd");
	if (ret && ret != -ENODEV)
		return dev_err_probe(dev, ret, "failed to enable I/O supply\n");

	ref_clk = devm_clk_get_optional_enabled(dev, NULL);
	if (IS_ERR(ref_clk))
		return dev_err_probe(dev, PTR_ERR(ref_clk), "failed to enable reference clock\n");

	clock_request = devm_gpiod_get_optional(dev, "clock-request", GPIOD_IN);
	if (IS_ERR(clock_request))
		return dev_err_probe(dev, PTR_ERR(clock_request),
				     "failed to get clock request GPIO\n");

	enable = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(enable))
		return dev_err_probe(dev, PTR_ERR(enable), "failed to get VEN GPIO\n");
	download = devm_gpiod_get(dev, "firmware", GPIOD_OUT_LOW);
	if (IS_ERR(download))
		return dev_err_probe(dev, PTR_ERR(download), "failed to get DWL_REQ GPIO\n");
	ese_enable = devm_gpiod_get(dev, "ese-enable", GPIOD_OUT_LOW);
	if (IS_ERR(ese_enable))
		return dev_err_probe(dev, PTR_ERR(ese_enable), "failed to get eSE GPIO\n");

	nfc = kzalloc_obj(*nfc);
	if (!nfc)
		return -ENOMEM;
	kref_init(&nfc->ref);
	nfc->client = client;
	nfc->irq_gpio = devm_gpiod_get(dev, "irq", GPIOD_IN);
	if (IS_ERR(nfc->irq_gpio)) {
		ret = dev_err_probe(dev, PTR_ERR(nfc->irq_gpio), "failed to get IRQ GPIO\n");
		goto put;
	}
	ret = gpiod_to_irq(nfc->irq_gpio);
	if (ret < 0)
		goto put;
	if (ret != client->irq) {
		ret = dev_err_probe(dev, -EINVAL, "NFC IRQ must use the data-ready GPIO\n");
		goto put;
	}

	nfc->rx_buf = devm_kmalloc(dev, PN553_MAX_TRANSFER, GFP_KERNEL);
	if (!nfc->rx_buf) {
		ret = -ENOMEM;
		goto put;
	}
	nfc->tx_buf = devm_kmalloc(dev, PN553_MAX_TRANSFER, GFP_KERNEL);
	if (!nfc->tx_buf) {
		ret = -ENOMEM;
		goto put;
	}

	init_rwsem(&nfc->access);
	mutex_init(&nfc->read_lock);
	mutex_init(&nfc->write_lock);
	init_waitqueue_head(&nfc->read_wait);
	spin_lock_init(&nfc->irq_lock);
	nfc->power = pn8xt_power_create(enable, download, ese_enable);
	if (IS_ERR(nfc->power)) {
		ret = PTR_ERR(nfc->power);
		goto put;
	}

	ret = pn553_read_rom_version(nfc);
	if (ret)
		dev_warn(dev, "failed to read boot ROM hardware version: %d\n", ret);

	ret = request_irq(client->irq, pn553_irq, IRQF_NO_AUTOEN, "pn553", nfc);
	if (ret)
		goto destroy_power;

	/*
	 * Keep the I2C core wakeup capability, but arm IRQ wake only when the
	 * NFC controller is actually powered during system suspend.
	 */
	dev_pm_clear_wake_irq(dev);

	i2c_set_clientdata(client, nfc);
	nfc->miscdev = (struct miscdevice){
		.minor = MISC_DYNAMIC_MINOR,
		.name = "pn553",
		.fops = &pn553_fops,
		.parent = dev,
	};
	ret = misc_register(&nfc->miscdev);
	if (ret)
		goto free_irq;

	nfc->nq_miscdev = (struct miscdevice){
		.minor = MISC_DYNAMIC_MINOR,
		.name = "nq-nci",
		.fops = &pn553_fops,
		.parent = dev,
	};
	ret = misc_register(&nfc->nq_miscdev);
	if (ret)
		goto deregister_misc;
	return 0;

deregister_misc:
	misc_deregister(&nfc->miscdev);
free_irq:
	free_irq(client->irq, nfc);
destroy_power:
	pn8xt_power_destroy(nfc->power);
put:
	pn8xt_nfc_put(nfc);
	return ret;
}

static void pn553_remove(struct i2c_client *client)
{
	struct pn8xt_nfc *nfc = i2c_get_clientdata(client);

	misc_deregister(&nfc->nq_miscdev);
	misc_deregister(&nfc->miscdev);
	WRITE_ONCE(nfc->removed, true);
	pn8xt_power_stop(nfc->power);
	wake_up_interruptible_all(&nfc->read_wait);
	down_write(&nfc->access);
	free_irq(client->irq, nfc);
	pn8xt_power_destroy(nfc->power);
	up_write(&nfc->access);
	pn8xt_nfc_put(nfc);
}

static int pn553_suspend(struct device *dev)
{
	struct pn8xt_nfc *nfc = dev_get_drvdata(dev);
	bool powered = pn8xt_nfc_powered(nfc->power);
	int ret;

	if (powered) {
		ret = gpiod_get_value_cansleep(nfc->irq_gpio);
		if (ret < 0)
			return ret;
		if (ret) {
			WRITE_ONCE(nfc->wake_handoff, true);
			pm_wakeup_event(dev, PN553_WAKEUP_MS);
			return -EBUSY;
		}
	}

	ret = pinctrl_pm_select_sleep_state(dev);
	if (ret)
		return ret;
	if (powered && device_may_wakeup(dev)) {
		pn553_set_irq(nfc, true);
		if (!enable_irq_wake(nfc->client->irq)) {
			nfc->irq_wake = true;
			WRITE_ONCE(nfc->wake_handoff, true);
		}
	}
	return 0;
}

static int pn553_resume(struct device *dev)
{
	struct pn8xt_nfc *nfc = dev_get_drvdata(dev);
	bool was_wake = nfc->irq_wake;
	int ret;

	if (was_wake) {
		disable_irq_wake(nfc->client->irq);
		nfc->irq_wake = false;
	}
	ret = pinctrl_pm_select_default_state(dev);
	if (was_wake && READ_ONCE(nfc->irq_enabled) &&
	    !gpiod_get_value_cansleep(nfc->irq_gpio))
		WRITE_ONCE(nfc->wake_handoff, false);
	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(pn553_pm_ops, pn553_suspend, pn553_resume);

static const struct of_device_id pn553_of_match[] = {
	{ .compatible = "nxp,pn80t" },
	{ .compatible = "" }
};
MODULE_DEVICE_TABLE(of, pn553_of_match);

static struct i2c_driver pn8xt_nfc_driver = {
	.driver = {
		.name = "pn553-legacy",
		.of_match_table = pn553_of_match,
		.pm = pm_sleep_ptr(&pn553_pm_ops),
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = pn553_probe,
	.remove = pn553_remove,
};

static int __init pn8xt_init(void)
{
	int ret;

	ret = i2c_add_driver(&pn8xt_nfc_driver);
	if (ret)
		return ret;

	ret = spi_register_driver(&pn8xt_ese_driver);
	if (ret)
		i2c_del_driver(&pn8xt_nfc_driver);
	return ret;
}
module_init(pn8xt_init);

static void __exit pn8xt_exit(void)
{
	spi_unregister_driver(&pn8xt_ese_driver);
	i2c_del_driver(&pn8xt_nfc_driver);
}
module_exit(pn8xt_exit);

MODULE_DESCRIPTION("NXP PN553 NFC and P73 eSE Android driver");
MODULE_LICENSE("GPL");
