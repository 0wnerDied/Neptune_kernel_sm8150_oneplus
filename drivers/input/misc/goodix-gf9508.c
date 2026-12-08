// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Goodix GF9508 control interface for a secure-world fingerprint HAL.
 *
 * Copyright (C) 2016, 2017 Goodix
 */

#include <drm/drm_panel.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/input/goodix-gf9508.h>
#include <linux/interrupt.h>
#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/oneplus/boot_mode.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeirq.h>
#include <linux/pm_wakeup.h>
#include <linux/property.h>
#include <linux/rcupdate.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <net/netlink.h>
#include <net/sock.h>

#define GF_IOC_INIT		_IOR('g', 0, __u8)
#define GF_IOC_EXIT		_IO('g', 1)
#define GF_IOC_RESET		_IO('g', 2)
#define GF_IOC_ENABLE_IRQ	_IO('g', 3)
#define GF_IOC_DISABLE_IRQ	_IO('g', 4)
#define GF_IOC_ENABLE_POWER	_IO('g', 7)
#define GF_IOC_DISABLE_POWER	_IO('g', 8)
#define GF_IOC_POWER_RESET	_IO('g', 17)

#define GF_NETLINK_PROTOCOL	25
#define GF_NETLINK_IRQ		1
#define GF_NETLINK_FB_BLACK	2
#define GF_NETLINK_FB_UNBLACK	3
#define GF_NETLINK_TOUCH_DOWN	4
#define GF_NETLINK_TOUCH_UP	5
#define GF_NETLINK_UI_READY	6
#define GF_NETLINK_UI_DISAPPEAR	7
#define GF_NETLINK_PAYLOAD_LEN	32
#define GF_WAKEUP_MS		500

struct gf9508 {
	struct kref ref;
	struct device *dev;
	struct miscdevice miscdev;
	struct gpio_desc *enable;
	struct gpio_desc *reset;
	struct mutex lock; /* Serialize power, panel, reset and IRQ state. */
	int irq;
	bool powered;
	bool irq_enabled;
	bool removed;
	bool screen_on;
	bool touch_down;
	bool reported_down;
	u32 optical_ready_port;
	struct drm_panel_follower panel_follower;

	struct sock *sock;
	spinlock_t listener_lock; /* HAL file, credentials and netlink port. */
	struct file *listener;
	kuid_t listener_uid;
	u32 listener_port;
};

static void gf9508_free(struct kref *ref)
{
	kfree(container_of(ref, struct gf9508, ref));
}

static void gf9508_put(void *data)
{
	struct gf9508 *sensor = data;

	kref_put(&sensor->ref, gf9508_free);
}

static void gf9508_forget_listener(struct gf9508 *sensor, struct file *file)
{
	lockdep_assert_held(&sensor->lock);
	guard(spinlock)(&sensor->listener_lock);
	if (sensor->listener == file) {
		sensor->listener = NULL;
		sensor->listener_port = 0;
		sensor->optical_ready_port = 0;
	}
}

static int gf9508_open(struct inode *inode, struct file *file)
{
	struct gf9508 *sensor = container_of(file->private_data, struct gf9508, miscdev);

	kref_get(&sensor->ref);
	file->private_data = sensor;
	return nonseekable_open(inode, file);
}

static int gf9508_release(struct inode *inode, struct file *file)
{
	struct gf9508 *sensor = file->private_data;

	scoped_guard(mutex, &sensor->lock)
		gf9508_forget_listener(sensor, file);
	gf9508_put(sensor);
	return 0;
}

static void gf9508_netlink_recv(struct sk_buff *skb)
{
	struct gf9508 *sensor;
	struct nlmsghdr *header = nlmsg_hdr(skb);
	const struct netlink_skb_parms *sender = &NETLINK_CB(skb);

	if (!sender->portid || !nlmsg_ok(header, skb->len))
		return;

	guard(rcu)();
	sensor = rcu_dereference_sk_user_data(skb->sk);
	if (!sensor)
		return;

	guard(spinlock)(&sensor->listener_lock);
	if (sensor->listener && uid_eq(sensor->listener_uid, sender->creds.uid))
		sensor->listener_port = sender->portid;
}

static void gf9508_netlink_close(void *data)
{
	struct gf9508 *sensor = data;

	rcu_assign_sk_user_data(sensor->sock, NULL);
	netlink_kernel_release(sensor->sock);
	synchronize_rcu();
}

static int gf9508_notify_port(struct gf9508 *sensor, u32 port, u8 event)
{
	struct nlmsghdr *header;
	struct sk_buff *skb;
	u8 *payload;

	if (!port)
		return -ENOTCONN;

	skb = nlmsg_new(GF_NETLINK_PAYLOAD_LEN, GFP_KERNEL);
	if (!skb)
		return -ENOMEM;

	header = nlmsg_put(skb, 0, 0, 0, GF_NETLINK_PAYLOAD_LEN, 0);
	if (!header) {
		nlmsg_free(skb);
		return -EMSGSIZE;
	}
	payload = nlmsg_data(header);
	memset(payload, 0, GF_NETLINK_PAYLOAD_LEN);
	payload[0] = event;
	return nlmsg_unicast(sensor->sock, skb, port);
}

static void gf9508_notify(struct gf9508 *sensor, u8 event)
{
	u32 port;

	scoped_guard(spinlock, &sensor->listener_lock)
		port = sensor->listener_port;
	gf9508_notify_port(sensor, port, event);
}

static void gf9508_publish_optical_state(struct gf9508 *sensor, bool ready)
{
	u32 port;

	lockdep_assert_held(&sensor->lock);
	scoped_guard(spinlock, &sensor->listener_lock)
		port = sensor->listener_port;

	if (!ready) {
		if (port && port == sensor->optical_ready_port)
			gf9508_notify_port(sensor, port, GF_NETLINK_UI_DISAPPEAR);
		sensor->optical_ready_port = 0;
		return;
	}
	if (!sensor->powered || !sensor->screen_on ||
	    !port || port == sensor->optical_ready_port)
		return;

	if (gf9508_notify_port(sensor, port, GF_NETLINK_UI_READY) >= 0)
		sensor->optical_ready_port = port;
}

static irqreturn_t gf9508_irq(int irq, void *data)
{
	struct gf9508 *sensor = data;

	pm_wakeup_event(sensor->dev, GF_WAKEUP_MS);
	gf9508_notify(sensor, GF_NETLINK_IRQ);
	return IRQ_HANDLED;
}

static ssize_t fp_state_show(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	struct gf9508 *sensor = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(sensor->reported_down));
}
static DEVICE_ATTR_ADMIN_RO(fp_state);

static struct attribute *gf9508_attrs[] = {
	&dev_attr_fp_state.attr,
	NULL,
};
ATTRIBUTE_GROUPS(gf9508);

static void gf9508_publish_touch(struct gf9508 *sensor)
{
	bool down = sensor->touch_down;

	gf9508_notify(sensor, down ? GF_NETLINK_TOUCH_DOWN : GF_NETLINK_TOUCH_UP);
	WRITE_ONCE(sensor->reported_down, down);
	sysfs_notify(&sensor->dev->kobj, NULL, "fp_state");
}

void gf9508_report_touch(struct gf9508 *sensor, bool down)
{
	guard(mutex)(&sensor->lock);
	if (sensor->removed || sensor->touch_down == down)
		return;

	sensor->touch_down = down;
	if (sensor->screen_on)
		gf9508_publish_touch(sensor);
}
EXPORT_SYMBOL_GPL(gf9508_report_touch);

static void gf9508_irq_enable(struct gf9508 *sensor, bool enable)
{
	if (sensor->irq_enabled == enable)
		return;

	if (enable)
		enable_irq(sensor->irq);
	else
		disable_irq(sensor->irq);
	sensor->irq_enabled = enable;
}

static int gf9508_panel_screen(struct drm_panel_follower *follower, bool on)
{
	struct gf9508 *sensor = container_of(follower, struct gf9508,
					    panel_follower);

	guard(mutex)(&sensor->lock);
	if (sensor->removed || sensor->screen_on == on)
		return 0;

	sensor->screen_on = on;
	if (!on) {
		gf9508_publish_optical_state(sensor, false);
		gf9508_irq_enable(sensor, false);
	}
	if (sensor->powered)
		gf9508_notify(sensor, on ? GF_NETLINK_FB_UNBLACK :
					  GF_NETLINK_FB_BLACK);
	if (on && (sensor->touch_down || sensor->reported_down))
		gf9508_publish_touch(sensor);
	return 0;
}

static int gf9508_panel_enabled(struct drm_panel_follower *follower)
{
	return gf9508_panel_screen(follower, true);
}

static int gf9508_panel_disabling(struct drm_panel_follower *follower)
{
	return gf9508_panel_screen(follower, false);
}

static const struct drm_panel_follower_funcs gf9508_panel_funcs = {
	.panel_enabled = gf9508_panel_enabled,
	.panel_disabling = gf9508_panel_disabling,
};

static struct gf9508 *gf9508_panel_sensor(struct drm_panel *panel)
{
	struct drm_panel_follower *follower;

	lockdep_assert_held(&panel->follower_lock);
	list_for_each_entry(follower, &panel->followers, list) {
		if (follower->funcs == &gf9508_panel_funcs)
			return container_of(follower, struct gf9508, panel_follower);
	}
	return NULL;
}

bool gf9508_panel_sensor_available_locked(struct drm_panel *panel)
{
	struct gf9508 *sensor = gf9508_panel_sensor(panel);

	if (!sensor)
		return false;

	guard(mutex)(&sensor->lock);
	return !sensor->removed && sensor->screen_on && sensor->powered;
}
EXPORT_SYMBOL_GPL(gf9508_panel_sensor_available_locked);

/*
 * The panel owns the follower list and serializes follower removal.
 * Calling from the panel avoids adding a reverse device link to the sensor.
 */
void gf9508_report_display_ready_locked(struct drm_panel *panel, bool ready)
{
	struct gf9508 *sensor = gf9508_panel_sensor(panel);

	if (!sensor)
		return;

	guard(mutex)(&sensor->lock);
	if (!sensor->removed)
		gf9508_publish_optical_state(sensor, ready);
}
EXPORT_SYMBOL_GPL(gf9508_report_display_ready_locked);

static void gf9508_set_power(struct gf9508 *sensor, bool enable)
{
	if (sensor->powered == enable)
		return;

	if (!enable) {
		gf9508_publish_optical_state(sensor, false);
		gf9508_irq_enable(sensor, false);
		gpiod_set_value_cansleep(sensor->reset, 1);
	}
	gpiod_set_value_cansleep(sensor->enable, enable);
	fsleep(30000);
	sensor->powered = enable;
}

static int gf9508_reset(struct gf9508 *sensor)
{
	if (!sensor->powered)
		return -EHOSTDOWN;

	gpiod_set_value_cansleep(sensor->reset, 0);
	gpiod_set_value_cansleep(sensor->reset, 1);
	fsleep(5000);
	gpiod_set_value_cansleep(sensor->reset, 0);
	fsleep(10000);
	return 0;
}

static void gf9508_power_reset(struct gf9508 *sensor)
{
	bool irq_enabled = sensor->irq_enabled;

	gf9508_set_power(sensor, false);
	fsleep(50000);
	gf9508_set_power(sensor, true);
	gpiod_set_value_cansleep(sensor->reset, 0);
	fsleep(3000);
	gf9508_irq_enable(sensor, irq_enabled);
}

static long gf9508_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct gf9508 *sensor = file->private_data;

	guard(mutex)(&sensor->lock);
	if (sensor->removed)
		return -ENODEV;

	switch (cmd) {
	case GF_IOC_INIT:
		if (put_user(GF_NETLINK_PROTOCOL, (__u8 __user *)arg))
			return -EFAULT;

		scoped_guard(spinlock, &sensor->listener_lock) {
			sensor->listener = file;
			sensor->listener_uid = current_uid();
			sensor->listener_port = 0;
			sensor->optical_ready_port = 0;
		}
		return 0;
	case GF_IOC_EXIT:
		gf9508_forget_listener(sensor, file);
		return 0;
	case GF_IOC_RESET:
		return gf9508_reset(sensor);
	case GF_IOC_ENABLE_IRQ:
		if (!sensor->powered)
			return -EHOSTDOWN;
		if (sensor->screen_on)
			gf9508_irq_enable(sensor, true);
		return 0;
	case GF_IOC_DISABLE_IRQ:
		gf9508_irq_enable(sensor, false);
		return 0;
	case GF_IOC_ENABLE_POWER:
		gf9508_set_power(sensor, true);
		return 0;
	case GF_IOC_DISABLE_POWER:
		gf9508_set_power(sensor, false);
		return 0;
	case GF_IOC_POWER_RESET:
		gf9508_power_reset(sensor);
		return 0;
	default:
		return -ENOTTY;
	}
}

static const struct file_operations gf9508_fops = {
	.owner = THIS_MODULE,
	.open = gf9508_open,
	.release = gf9508_release,
	.unlocked_ioctl = gf9508_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static void gf9508_wakeup_disable(void *data)
{
	device_init_wakeup(data, false);
}

static int gf9508_probe(struct platform_device *pdev)
{
	struct netlink_kernel_cfg cfg = { .input = gf9508_netlink_recv };
	struct device *dev = &pdev->dev;
	struct gf9508 *sensor;
	int ret;

	sensor = kzalloc_obj(*sensor);
	if (!sensor)
		return -ENOMEM;

	sensor->dev = dev;
	kref_init(&sensor->ref);
	mutex_init(&sensor->lock);
	spin_lock_init(&sensor->listener_lock);
	ret = devm_add_action_or_reset(dev, gf9508_put, sensor);
	if (ret)
		return ret;

	sensor->enable = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(sensor->enable))
		return dev_err_probe(dev, PTR_ERR(sensor->enable), "missing power GPIO\n");

	sensor->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset))
		return dev_err_probe(dev, PTR_ERR(sensor->reset), "missing reset GPIO\n");

	sensor->irq = platform_get_irq(pdev, 0);
	if (sensor->irq < 0)
		return sensor->irq;

	sensor->sock = netlink_kernel_create(&init_net, GF_NETLINK_PROTOCOL, &cfg);
	if (!sensor->sock)
		return dev_err_probe(dev, -EADDRINUSE, "failed to create HAL event socket\n");

	rcu_assign_sk_user_data(sensor->sock, sensor);
	ret = devm_add_action_or_reset(dev, gf9508_netlink_close, sensor);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, sensor->irq, NULL, gf9508_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					dev_name(dev), sensor);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request sensor interrupt\n");

	if (device_property_read_bool(dev, "wakeup-source")) {
		ret = device_init_wakeup(dev, true);
		if (ret)
			return ret;
		ret = devm_add_action_or_reset(dev, gf9508_wakeup_disable, dev);
		if (ret)
			return ret;
		ret = devm_pm_set_wake_irq(dev, sensor->irq);
		if (ret)
			return ret;
	}

	if (device_property_present(dev, "panel")) {
		sensor->panel_follower.funcs = &gf9508_panel_funcs;
		ret = devm_drm_panel_add_follower(dev, &sensor->panel_follower);
		if (ret)
			return dev_err_probe(dev, ret, "failed to follow panel\n");
	} else {
		sensor->screen_on = true;
	}

	sensor->miscdev = (struct miscdevice){
		.minor = MISC_DYNAMIC_MINOR,
		.name = "goodix_fp",
		.fops = &gf9508_fops,
		.parent = dev,
	};
	if (get_boot_mode() != MSM_BOOT_MODE__FACTORY) {
		guard(mutex)(&sensor->lock);
		gf9508_set_power(sensor, true);
	}

	ret = misc_register(&sensor->miscdev);
	if (ret) {
		guard(mutex)(&sensor->lock);
		gf9508_set_power(sensor, false);
		return ret;
	}

	platform_set_drvdata(pdev, sensor);
	return 0;
}

static void gf9508_remove(struct platform_device *pdev)
{
	struct gf9508 *sensor = platform_get_drvdata(pdev);

	misc_deregister(&sensor->miscdev);
	guard(mutex)(&sensor->lock);
	sensor->removed = true;
	gf9508_set_power(sensor, false);
}

static const struct of_device_id gf9508_of_match[] = {
	{ .compatible = "goodix,gf9508" },
	{ .compatible = "" }
};

static struct platform_driver gf9508_driver = {
	.driver = {
		.name = "goodix-gf9508",
		.of_match_table = gf9508_of_match,
		.dev_groups = gf9508_groups,
	},
	.probe = gf9508_probe,
	.remove = gf9508_remove,
};

struct gf9508 *devm_gf9508_get(struct device *dev)
{
	struct fwnode_handle *fwnode;
	struct gf9508 *sensor;

	fwnode = fwnode_find_reference(dev_fwnode(dev), "oneplus,fingerprint", 0);
	if (IS_ERR(fwnode))
		return ERR_CAST(fwnode);

	struct device *supplier __free(put_device) =
		bus_find_device_by_fwnode(&platform_bus_type, fwnode);
	fwnode_handle_put(fwnode);
	if (!supplier)
		return ERR_PTR(-EPROBE_DEFER);

	struct fwnode_handle *touch_panel __free(fwnode_handle) =
		fwnode_find_reference(dev_fwnode(dev), "panel", 0);
	struct fwnode_handle *sensor_panel __free(fwnode_handle) =
		fwnode_find_reference(dev_fwnode(supplier), "panel", 0);

	if (IS_ERR(touch_panel) || touch_panel != sensor_panel)
		return ERR_PTR(-EINVAL);

	scoped_guard(device, supplier) {
		if (!device_is_bound(supplier))
			return ERR_PTR(-EPROBE_DEFER);
		if (supplier->driver != &gf9508_driver.driver)
			return ERR_PTR(-ENODEV);
		sensor = dev_get_drvdata(supplier);
		kref_get(&sensor->ref);
	}

	int ret = devm_add_action_or_reset(dev, gf9508_put, sensor);

	if (ret)
		return ERR_PTR(ret);
	if (!device_link_add(dev, supplier, DL_FLAG_AUTOREMOVE_CONSUMER))
		return ERR_PTR(-EPROBE_DEFER);

	return sensor;
}
EXPORT_SYMBOL_GPL(devm_gf9508_get);

builtin_platform_driver(gf9508_driver);

MODULE_AUTHOR("Jiangtao Yi <yijiangtao@goodix.com>");
MODULE_AUTHOR("Jandy Gou <gouqingsong@goodix.com>");
MODULE_DESCRIPTION("Goodix GF9508 fingerprint sensor control driver");
MODULE_LICENSE("GPL");
