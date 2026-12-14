// SPDX-License-Identifier: GPL-2.0-only
#include <linux/cdev.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/oneplus/guacamole.h>
#include <linux/pstore_ram.h>
#include <linux/remoteproc.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/workqueue.h>

#include "qcom_subsys_modem.h"

struct qcom_subsys_modem {
	struct device dev;
	struct cdev cdev;
	struct rproc *rproc;
	struct work_struct boot_work;
	struct work_struct stop_work;
	struct mutex lock;
	unsigned int users;
	int boot_result;
	bool accepting_opens;
	bool power_held;
};

static const struct bus_type qcom_subsys_modem_bus = {
	.name = "msm_subsys",
};

static const struct class qcom_subsys_class = {
	.name = "subsys",
};

static void qcom_subsys_modem_device_release(struct device *dev)
{
	struct qcom_subsys_modem *modem = container_of(dev, struct qcom_subsys_modem, dev);

	kfree(modem);
}

static ssize_t name_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	struct qcom_subsys_modem *modem = container_of(dev, struct qcom_subsys_modem, dev);

	return sysfs_emit(buf, "%s\n", modem->rproc->name);
}
static DEVICE_ATTR_RO(name);

static ssize_t state_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct qcom_subsys_modem *modem = container_of(dev, struct qcom_subsys_modem, dev);
	unsigned int state = READ_ONCE(modem->rproc->state);

	switch (state) {
	case RPROC_RUNNING:
	case RPROC_ATTACHED:
	case RPROC_SUSPENDED:
		return sysfs_emit(buf, "ONLINE\n");
	default:
		return sysfs_emit(buf, "OFFLINE\n");
	}
}
static DEVICE_ATTR_RO(state);

static ssize_t crash_count_show(struct device *dev, struct device_attribute *attr,
				char *buf)
{
	struct qcom_subsys_modem *modem = container_of(dev, struct qcom_subsys_modem, dev);

	guard(mutex)(&modem->rproc->lock);
	return sysfs_emit(buf, "%u\n", modem->rproc->crash_cnt);
}
static DEVICE_ATTR_RO(crash_count);

static ssize_t firmware_name_show(struct device *dev, struct device_attribute *attr,
				  char *buf)
{
	struct qcom_subsys_modem *modem = container_of(dev, struct qcom_subsys_modem, dev);
	const char *name;
	int len;

	guard(mutex)(&modem->rproc->lock);
	name = kbasename(modem->rproc->firmware);
	len = strlen(name);
	/* PIL takes a base name and appends the segment extension itself. */
	if (strends(name, ".mdt") || strends(name, ".mbn"))
		len -= 4;

	return sysfs_emit(buf, "%.*s\n", len, name);
}
static DEVICE_ATTR_RO(firmware_name);

static struct attribute *qcom_subsys_modem_attrs[] = {
	&dev_attr_name.attr,
	&dev_attr_state.attr,
	&dev_attr_crash_count.attr,
	&dev_attr_firmware_name.attr,
	NULL
};
ATTRIBUTE_GROUPS(qcom_subsys_modem);

static void qcom_subsys_modem_boot(struct work_struct *work)
{
	struct qcom_subsys_modem *modem =
		container_of(work, struct qcom_subsys_modem, boot_work);

	modem->boot_result = rproc_boot(modem->rproc);
	ramoops_boot_progress("subsys %s boot returned %d\n",
			      modem->rproc->name, modem->boot_result);
	if (modem->boot_result)
		dev_err_ratelimited(&modem->dev, "%s boot failed: %d\n",
				    modem->rproc->name, modem->boot_result);
}

static void qcom_subsys_modem_stop(struct work_struct *work)
{
	struct qcom_subsys_modem *modem =
		container_of(work, struct qcom_subsys_modem, stop_work);
	int ret;

	mutex_lock(&modem->lock);
	if (modem->power_held && (!modem->users || !modem->accepting_opens)) {
		ret = rproc_shutdown(modem->rproc);
		if (ret)
			dev_warn(&modem->dev, "failed to release power: %d\n", ret);
		else
			modem->power_held = false;
	}
	mutex_unlock(&modem->lock);
}

static int qcom_subsys_modem_open(struct inode *inode, struct file *file)
{
	struct qcom_subsys_modem *modem =
		container_of(inode->i_cdev, struct qcom_subsys_modem, cdev);
	int ret;

	ret = mutex_lock_interruptible(&modem->lock);
	if (ret)
		return ret;

	if (!modem->accepting_opens) {
		ret = -ENODEV;
		goto out;
	}

	if (!modem->power_held) {
		/* Request firmware with the kernel worker's credentials. */
		schedule_work(&modem->boot_work);
		flush_work(&modem->boot_work);
		ret = modem->boot_result;
		if (ret)
			goto out;
		modem->power_held = true;
	}

	modem->users++;
	get_device(&modem->dev);
	file->private_data = modem;
out:
	mutex_unlock(&modem->lock);
	return ret;
}

static int qcom_subsys_modem_release(struct inode *inode, struct file *file)
{
	struct qcom_subsys_modem *modem = file->private_data;
	bool stop;

	mutex_lock(&modem->lock);
	stop = !--modem->users && modem->accepting_opens;
	if (stop)
		schedule_work(&modem->stop_work);
	mutex_unlock(&modem->lock);

	/* rproc_shutdown() cannot take its lock when the closer has a signal. */
	if (stop)
		flush_work(&modem->stop_work);

	put_device(&modem->dev);
	return 0;
}

static const struct file_operations qcom_subsys_modem_fops = {
	.owner = THIS_MODULE,
	.open = qcom_subsys_modem_open,
	.release = qcom_subsys_modem_release,
};

struct qcom_subsys_modem *
qcom_subsys_modem_register(struct rproc *rproc, unsigned int id)
{
	struct device *parent = rproc->dev.parent;
	struct device *control;
	struct qcom_subsys_modem *modem;
	dev_t devt;
	int ret;

	modem = kzalloc_obj(*modem);
	if (!modem)
		return ERR_PTR(-ENOMEM);

	device_initialize(&modem->dev);
	modem->rproc = rproc;
	modem->dev.parent = parent;
	modem->dev.bus = &qcom_subsys_modem_bus;
	modem->dev.release = qcom_subsys_modem_device_release;
	modem->dev.groups = qcom_subsys_modem_groups;
	mutex_init(&modem->lock);
	INIT_WORK(&modem->boot_work, qcom_subsys_modem_boot);
	INIT_WORK(&modem->stop_work, qcom_subsys_modem_stop);

	ret = dev_set_name(&modem->dev, "subsys%u", id);
	if (ret)
		goto put_modem;

	ret = device_add(&modem->dev);
	if (ret)
		goto put_modem;

	ret = alloc_chrdev_region(&devt, 0, 1, "subsys");
	if (ret)
		goto del_device;

	cdev_init(&modem->cdev, &qcom_subsys_modem_fops);
	modem->cdev.owner = THIS_MODULE;
	cdev_set_parent(&modem->cdev, &modem->dev.kobj);
	ret = cdev_add(&modem->cdev, devt, 1);
	if (ret)
		goto unregister_region;

	/* Android ueventd names the control node after the last DEVPATH component. */
	mutex_lock(&modem->lock);
	control = device_create(&qcom_subsys_class, parent, devt, NULL,
				"subsys_%s", rproc->name);
	modem->accepting_opens = !IS_ERR(control);
	mutex_unlock(&modem->lock);
	if (!IS_ERR(control))
		return modem;

	ret = PTR_ERR(control);
	cdev_del(&modem->cdev);
unregister_region:
	unregister_chrdev_region(devt, 1);
del_device:
	device_del(&modem->dev);
put_modem:
	put_device(&modem->dev);
	return ERR_PTR(ret);
}

void qcom_subsys_modem_unregister(struct qcom_subsys_modem *modem)
{
	if (!modem)
		return;

	mutex_lock(&modem->lock);
	modem->accepting_opens = false;
	schedule_work(&modem->stop_work);
	mutex_unlock(&modem->lock);

	device_destroy(&qcom_subsys_class, modem->cdev.dev);
	cdev_del(&modem->cdev);
	unregister_chrdev_region(modem->cdev.dev, 1);
	device_del(&modem->dev);
	flush_work(&modem->stop_work);
	put_device(&modem->dev);
}

static int __init qcom_subsys_modem_init(void)
{
	int ret;

	if (!oneplus_sm8150_machine())
		return 0;

	ret = bus_register(&qcom_subsys_modem_bus);
	if (ret)
		return ret;

	ret = class_register(&qcom_subsys_class);
	if (ret)
		bus_unregister(&qcom_subsys_modem_bus);

	return ret;
}
subsys_initcall(qcom_subsys_modem_init);
