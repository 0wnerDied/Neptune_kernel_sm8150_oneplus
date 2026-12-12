// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Goodix GF9508 control interface for a secure-world fingerprint HAL.
 *
 * Copyright (C) 2016, 2017 Goodix
 */

#include <drm/drm_panel.h>
#include <drm/panel-samsung-oneplus.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/input/goodix-gf9508.h>
#include <linux/interrupt.h>
#include <linux/kernfs.h>
#include <linux/kobject.h>
#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/oneplus/boot_mode.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/proc_fs.h>
#include <linux/property.h>
#include <linux/rcupdate.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/uaccess.h>
#include <net/netlink.h>
#include <net/sock.h>

enum gf9508_key_event {
	GF_KEY_NONE = 0,
	GF_KEY_HOME,
	GF_KEY_POWER,
	GF_KEY_MENU,
	GF_KEY_BACK,
	GF_KEY_CAMERA,
	GF_KEY_LONGPRESS,
};

struct gf9508_key {
	enum gf9508_key_event key;
	__u32 value;
};

enum gf9508_nav_event {
	GF_NAV_NONE = 0,
	GF_NAV_FINGER_UP,
	GF_NAV_FINGER_DOWN,
	GF_NAV_UP,
	GF_NAV_DOWN,
	GF_NAV_LEFT,
	GF_NAV_RIGHT,
	GF_NAV_CLICK,
	GF_NAV_HEAVY,
	GF_NAV_LONG_PRESS,
	GF_NAV_DOUBLE_CLICK,
	GF_NAV_F2,
};

struct gf9508_ioc_chip_info {
	__u8 vendor_id;
	__u8 mode;
	__u8 operation;
	__u8 reserved[5];
};

#define GF_IOC_INIT		_IOR('g', 0, __u8)
#define GF_IOC_EXIT		_IO('g', 1)
#define GF_IOC_RESET		_IO('g', 2)
#define GF_IOC_ENABLE_IRQ	_IO('g', 3)
#define GF_IOC_DISABLE_IRQ	_IO('g', 4)
#define GF_IOC_ENABLE_SPI_CLK	_IOW('g', 5, __u32)
#define GF_IOC_DISABLE_SPI_CLK	_IO('g', 6)
#define GF_IOC_ENABLE_POWER	_IO('g', 7)
#define GF_IOC_DISABLE_POWER	_IO('g', 8)
#define GF_IOC_INPUT_KEY_EVENT	_IOW('g', 9, struct gf9508_key)
#define GF_IOC_ENTER_SLEEP_MODE	_IO('g', 10)
#define GF_IOC_GET_FW_INFO	_IOR('g', 11, __u8)
#define GF_IOC_REMOVE		_IO('g', 12)
#define GF_IOC_CHIP_INFO	_IOW('g', 13, struct gf9508_ioc_chip_info)
#define GF_IOC_NAV_EVENT	_IOW('g', 14, enum gf9508_nav_event)
#define GF_IOC_POWER_RESET	_IO('g', 17)
#define GF_IOC_WAKELOCK_TIMEOUT_ENABLE	_IO('g', 18)
#define GF_IOC_WAKELOCK_TIMEOUT_DISABLE	_IO('g', 19)
#define GF_IOC_CLEAN_TOUCH_FLAG		_IO('g', 20)
#define GF_IOC_AUTO_SEND_TOUCHDOWN	_IO('g', 21)
#define GF_IOC_AUTO_SEND_TOUCHUP	_IO('g', 22)
#define GF_IOC_STOP_WAIT_INTERRUPT_EVENT _IO('g', 23)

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
	struct input_dev *input;
	struct miscdevice miscdev;
	struct gpio_desc *enable;
	struct gpio_desc *reset;
	struct mutex lock; /* Serialize power, GPIO reset and IRQ enable/disable. */
	int irq;
	bool hal_irq_enabled;
	bool irq_enabled;
	bool wake_enabled;
	bool panel_nb_registered;
	struct fwnode_handle *panel_fwnode;
	struct drm_panel_follower panel_follower;
	struct notifier_block panel_notifier;

	struct sock *sock;
	spinlock_t state_lock; /* Serialize touch, panel, optical and HAL port state. */
	bool powered;
	bool removed;
	bool screen_on;
	enum msm_dpu_panel_power_state panel_state;
	u64 contact_seq;
	bool touch_down;
	bool reported_down;
	u32 optical_ready_port;
	struct file *listener;
	kuid_t listener_uid;
	u32 listener_port;
	struct platform_device *soc_pdev;
	struct kobject *soc_fp_kobj;
	struct kobject *detect_kobj;
	struct kobj_attribute soc_fp_state_attr;
	struct kobj_attribute soc_screen_state_attr;
	const struct attribute *soc_fp_attrs[3];
	struct kernfs_node *fp_state_kn;
	struct kernfs_node *screen_state_kn;
};

static DEFINE_SPINLOCK(gf9508_global_lock);
static struct gf9508 *gf9508_global_sensor;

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
	guard(spinlock)(&sensor->state_lock);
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

	guard(spinlock)(&sensor->state_lock);
	if (!sensor->listener || uid_eq(sensor->listener_uid, sender->creds.uid))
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

	scoped_guard(spinlock, &sensor->state_lock)
		port = sensor->listener_port;
	gf9508_notify_port(sensor, port, event);
}

static void gf9508_publish_optical_state(struct gf9508 *sensor, bool ready)
{
	u32 port = 0;
	u8 event = 0;

	scoped_guard(spinlock, &sensor->state_lock) {
		if (sensor->removed)
			return;

		port = sensor->listener_port;
		if (!ready) {
			if (port && port == sensor->optical_ready_port)
				event = GF_NETLINK_UI_DISAPPEAR;
			sensor->optical_ready_port = 0;
		} else if (sensor->powered && port &&
			   port != sensor->optical_ready_port) {
			event = GF_NETLINK_UI_READY;
			sensor->optical_ready_port = port;
		}
	}

	if (event && gf9508_notify_port(sensor, port, event) < 0 &&
	    event == GF_NETLINK_UI_READY) {
		scoped_guard(spinlock, &sensor->state_lock) {
			if (sensor->optical_ready_port == port)
				sensor->optical_ready_port = 0;
		}
	}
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
static DEVICE_ATTR_RO(fp_state);

static ssize_t screen_state_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct gf9508 *sensor = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(sensor->screen_on));
}
static DEVICE_ATTR_RO(screen_state);

static struct attribute *gf9508_attrs[] = {
	&dev_attr_fp_state.attr,
	&dev_attr_screen_state.attr,
	NULL,
};
static const struct attribute_group gf9508_group = {
	.attrs = gf9508_attrs,
};

static ssize_t soc_fp_state_show(struct kobject *kobj,
				 struct kobj_attribute *attr, char *buf)
{
	struct gf9508 *sensor = container_of(attr, struct gf9508,
					     soc_fp_state_attr);

	return sysfs_emit(buf, "%u\n", READ_ONCE(sensor->reported_down));
}

static ssize_t soc_screen_state_show(struct kobject *kobj,
				     struct kobj_attribute *attr, char *buf)
{
	struct gf9508 *sensor = container_of(attr, struct gf9508,
					     soc_screen_state_attr);

	return sysfs_emit(buf, "%u\n", READ_ONCE(sensor->screen_on));
}

static ssize_t sensor_version_show(struct kobject *kobj,
				   struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "4\n");
}
static struct kobj_attribute gf9508_sensor_version_attr = __ATTR_RO(sensor_version);

static void gf9508_put_dirents(struct gf9508 *sensor)
{
	struct kernfs_node *fp_kn, *screen_kn;

	scoped_guard(spinlock, &sensor->state_lock) {
		fp_kn = sensor->fp_state_kn;
		sensor->fp_state_kn = NULL;
		screen_kn = sensor->screen_state_kn;
		sensor->screen_state_kn = NULL;
	}
	kernfs_put(fp_kn);
	kernfs_put(screen_kn);
}

static void gf9508_cleanup_soc_compat(void *data)
{
	struct gf9508 *sensor = data;

	gf9508_put_dirents(sensor);
	if (sensor->detect_kobj) {
		sysfs_remove_file(sensor->detect_kobj,
				  &gf9508_sensor_version_attr.attr);
		kobject_put(sensor->detect_kobj);
		sensor->detect_kobj = NULL;
	}
	if (sensor->soc_fp_kobj) {
		sysfs_remove_files(sensor->soc_fp_kobj, sensor->soc_fp_attrs);
		kobject_put(sensor->soc_fp_kobj);
		sensor->soc_fp_kobj = NULL;
	}
	if (sensor->soc_pdev) {
		put_device(&sensor->soc_pdev->dev);
		sensor->soc_pdev = NULL;
	}
}

static int gf9508_setup_soc_compat(struct gf9508 *sensor)
{
	struct device *dev = sensor->dev;
	struct device_node *soc_np;
	struct platform_device *soc_pdev = NULL;
	struct kobject *soc_parent_kobj = NULL;
	struct kobject *notify_kobj = &dev->kobj;
	struct kernfs_node *fp_kn = NULL, *screen_kn = NULL;
	bool on_soc;
	int ret;

	soc_np = of_find_node_by_path("/soc");
	if (!soc_np)
		soc_np = of_find_node_by_path("/soc@0");
	if (soc_np) {
		soc_pdev = of_find_device_by_node(soc_np);
		of_node_put(soc_np);
	}

	if (soc_pdev) {
		sensor->soc_pdev = soc_pdev;
		soc_parent_kobj = &soc_pdev->dev.kobj;
		on_soc = dev->parent == &soc_pdev->dev &&
			 !strcmp(dev_name(dev), "soc:goodix_fp");
	} else {
		soc_parent_kobj = dev->parent ? &dev->parent->kobj : NULL;
		on_soc = !dev->parent || !strcmp(dev_name(dev), "soc:goodix_fp");
	}

	if (soc_parent_kobj && !on_soc) {
		struct kobject *fp_kobj;

		sensor->soc_fp_state_attr = (struct kobj_attribute){
			.attr = { .name = "fp_state", .mode = 0444 },
			.show = soc_fp_state_show,
		};
		sysfs_attr_init(&sensor->soc_fp_state_attr.attr);

		sensor->soc_screen_state_attr = (struct kobj_attribute){
			.attr = { .name = "screen_state", .mode = 0444 },
			.show = soc_screen_state_show,
		};
		sysfs_attr_init(&sensor->soc_screen_state_attr.attr);

		sensor->soc_fp_attrs[0] = &sensor->soc_fp_state_attr.attr;
		sensor->soc_fp_attrs[1] = &sensor->soc_screen_state_attr.attr;
		sensor->soc_fp_attrs[2] = NULL;

		fp_kobj = kobject_create_and_add("soc:goodix_fp",
						 soc_parent_kobj);
		if (!fp_kobj) {
			ret = -ENOMEM;
			goto err_cleanup;
		}
		ret = sysfs_create_files(fp_kobj, sensor->soc_fp_attrs);
		if (ret) {
			kobject_put(fp_kobj);
			goto err_cleanup;
		}
		sensor->soc_fp_kobj = fp_kobj;
		notify_kobj = fp_kobj;
	}

	if (soc_parent_kobj) {
		struct kobject *detect_kobj;

		detect_kobj = kobject_create_and_add("soc:fingerprint_detect",
						     soc_parent_kobj);
		if (!detect_kobj) {
			ret = -ENOMEM;
			goto err_cleanup;
		}
		ret = sysfs_create_file(detect_kobj,
					&gf9508_sensor_version_attr.attr);
		if (ret) {
			kobject_put(detect_kobj);
			goto err_cleanup;
		}
		sensor->detect_kobj = detect_kobj;
	}

	if (notify_kobj->sd) {
		fp_kn = sysfs_get_dirent(notify_kobj->sd, "fp_state");
		screen_kn = sysfs_get_dirent(notify_kobj->sd, "screen_state");
	}
	scoped_guard(spinlock, &sensor->state_lock) {
		sensor->fp_state_kn = fp_kn;
		sensor->screen_state_kn = screen_kn;
	}

	return devm_add_action_or_reset(dev, gf9508_cleanup_soc_compat, sensor);

err_cleanup:
	gf9508_cleanup_soc_compat(sensor);
	return ret;
}

void gf9508_report_touch(struct gf9508 *sensor, bool down)
{
	struct kernfs_node *fp_kn = NULL;
	u32 port = 0;
	u8 event = 0;
	bool wakeup = false;

	scoped_guard(spinlock, &sensor->state_lock) {
		if (sensor->removed || sensor->touch_down == down)
			return;

		sensor->touch_down = down;
		if (down)
			sensor->contact_seq++;
		if (sensor->powered) {
			wakeup = down;
			port = sensor->listener_port;
			event = down ? GF_NETLINK_TOUCH_DOWN : GF_NETLINK_TOUCH_UP;
			WRITE_ONCE(sensor->reported_down, down);
			fp_kn = sensor->fp_state_kn;
		} else if (!down && sensor->reported_down) {
			WRITE_ONCE(sensor->reported_down, false);
			fp_kn = sensor->fp_state_kn;
		}
		if (fp_kn)
			kernfs_get(fp_kn);
	}

	if (wakeup)
		pm_wakeup_event(sensor->dev, GF_WAKEUP_MS);
	if (event && port)
		gf9508_notify_port(sensor, port, event);
	if (fp_kn) {
		sysfs_notify_dirent(fp_kn);
		kernfs_put(fp_kn);
	}
}
EXPORT_SYMBOL_GPL(gf9508_report_touch);

static void gf9508_irq_enable(struct gf9508 *sensor, bool enable)
{
	lockdep_assert_held(&sensor->lock);
	if (sensor->irq_enabled == enable)
		return;

	if (enable) {
		enable_irq(sensor->irq);
		if (device_may_wakeup(sensor->dev) && !sensor->wake_enabled &&
		    !enable_irq_wake(sensor->irq))
			sensor->wake_enabled = true;
	} else {
		if (sensor->wake_enabled) {
			disable_irq_wake(sensor->irq);
			sensor->wake_enabled = false;
		}
		disable_irq(sensor->irq);
	}
	sensor->irq_enabled = enable;
}

static void gf9508_sync_irq(struct gf9508 *sensor)
{
	bool want;

	lockdep_assert_held(&sensor->lock);
	want = sensor->hal_irq_enabled && READ_ONCE(sensor->powered);
	gf9508_irq_enable(sensor, want);
}

static void gf9508_update_panel_state(struct gf9508 *sensor,
				      enum msm_dpu_panel_power_state state)
{
	struct kernfs_node *screen_kn = NULL;
	struct kernfs_node *fp_kn = NULL;
	u32 port = 0, optical_port = 0;
	u8 fb_event = 0, touch_event = 0;
	bool on = state == MSM_DPU_PANEL_ON;

	scoped_guard(mutex, &sensor->lock) {
		scoped_guard(spinlock, &sensor->state_lock) {
			bool prev_on = sensor->screen_on;

			if (sensor->removed)
				return;
			if (sensor->panel_state == state && prev_on == on)
				return;

			WRITE_ONCE(sensor->panel_state, state);
			WRITE_ONCE(sensor->screen_on, on);
			port = sensor->listener_port;
			if (state == MSM_DPU_PANEL_OFF) {
				if (port && port == sensor->optical_ready_port)
					optical_port = port;
				sensor->optical_ready_port = 0;
			}
			if (prev_on != on) {
				if (sensor->powered && port)
					fb_event = on ? GF_NETLINK_FB_UNBLACK :
							GF_NETLINK_FB_BLACK;
				screen_kn = sensor->screen_state_kn;
				if (screen_kn)
					kernfs_get(screen_kn);
				if (on && sensor->powered) {
					bool down = sensor->touch_down;

					touch_event = down ? GF_NETLINK_TOUCH_DOWN :
							     GF_NETLINK_TOUCH_UP;
					WRITE_ONCE(sensor->reported_down, down);
					fp_kn = sensor->fp_state_kn;
					if (fp_kn)
						kernfs_get(fp_kn);
				}
			}
		}

		gf9508_sync_irq(sensor);
	}

	if (optical_port)
		gf9508_notify_port(sensor, optical_port, GF_NETLINK_UI_DISAPPEAR);
	if (fb_event && port)
		gf9508_notify_port(sensor, port, fb_event);
	if (touch_event && port)
		gf9508_notify_port(sensor, port, touch_event);
	if (fp_kn) {
		sysfs_notify_dirent(fp_kn);
		kernfs_put(fp_kn);
	}
	if (screen_kn) {
		sysfs_notify_dirent(screen_kn);
		kernfs_put(screen_kn);
	}
}

static int gf9508_panel_enabled(struct drm_panel_follower *follower)
{
	struct gf9508 *sensor = container_of(follower, struct gf9508,
					    panel_follower);

	gf9508_update_panel_state(sensor, MSM_DPU_PANEL_ON);
	return 0;
}

static int gf9508_panel_disabling(struct drm_panel_follower *follower)
{
	struct gf9508 *sensor = container_of(follower, struct gf9508,
					    panel_follower);

	gf9508_update_panel_state(sensor, MSM_DPU_PANEL_OFF);
	return 0;
}

static const struct drm_panel_follower_funcs gf9508_panel_funcs = {
	.panel_enabled = gf9508_panel_enabled,
	.panel_disabling = gf9508_panel_disabling,
};

static int gf9508_panel_notify(struct notifier_block *nb, unsigned long action,
			       void *data)
{
	struct gf9508 *sensor = container_of(nb, struct gf9508, panel_notifier);

	gf9508_update_panel_state(sensor, action);
	return NOTIFY_OK;
}

static void gf9508_panel_notifier_unregister(void *data)
{
	struct gf9508 *sensor = data;

	samsung_oneplus_panel_unregister_notifier(&sensor->panel_notifier);
}

static void gf9508_put_panel_fwnode(void *data)
{
	fwnode_handle_put(data);
}

static void gf9508_unregister_global(void *data)
{
	struct gf9508 *sensor = data;

	guard(spinlock)(&gf9508_global_lock);
	if (gf9508_global_sensor == sensor)
		gf9508_global_sensor = NULL;
}

static struct gf9508 *gf9508_get_panel_sensor(struct drm_panel *panel)
{
	struct drm_panel_follower *follower;
	struct gf9508 *sensor;

	lockdep_assert_held(&panel->follower_lock);
	list_for_each_entry(follower, &panel->followers, list) {
		if (follower->funcs == &gf9508_panel_funcs) {
			sensor = container_of(follower, struct gf9508,
					      panel_follower);
			kref_get(&sensor->ref);
			return sensor;
		}
	}

	guard(spinlock)(&gf9508_global_lock);
	sensor = gf9508_global_sensor;
	if (sensor &&
	    (!sensor->panel_fwnode ||
	     sensor->panel_fwnode == dev_fwnode(panel->dev)) &&
	    kref_get_unless_zero(&sensor->ref))
		return sensor;

	return NULL;
}

/* The panel uses zero for no contact and a new sequence for each press. */
u64 gf9508_panel_contact_locked(struct drm_panel *panel)
{
	struct gf9508 *sensor = gf9508_get_panel_sensor(panel);
	u64 contact = 0;

	if (!sensor)
		return 0;

	scoped_guard(spinlock, &sensor->state_lock)
		if (!sensor->removed && sensor->powered && sensor->touch_down)
			contact = sensor->contact_seq;
	kref_put(&sensor->ref, gf9508_free);
	return contact;
}
EXPORT_SYMBOL_GPL(gf9508_panel_contact_locked);

bool gf9508_panel_sensor_available_locked(struct drm_panel *panel)
{
	struct gf9508 *sensor = gf9508_get_panel_sensor(panel);
	bool available;

	if (!sensor)
		return false;

	scoped_guard(spinlock, &sensor->state_lock)
		available = !sensor->removed && sensor->powered;
	kref_put(&sensor->ref, gf9508_free);
	return available;
}
EXPORT_SYMBOL_GPL(gf9508_panel_sensor_available_locked);

/*
 * The panel owns the follower list and serializes follower removal.
 * Calling from the panel avoids adding a reverse device link to the sensor.
 */
void gf9508_report_display_ready_locked(struct drm_panel *panel, bool ready)
{
	struct gf9508 *sensor = gf9508_get_panel_sensor(panel);

	if (!sensor)
		return;

	gf9508_publish_optical_state(sensor, ready);
	kref_put(&sensor->ref, gf9508_free);
}
EXPORT_SYMBOL_GPL(gf9508_report_display_ready_locked);

static void gf9508_set_power(struct gf9508 *sensor, bool enable)
{
	lockdep_assert_held(&sensor->lock);
	if (READ_ONCE(sensor->powered) == enable)
		return;

	if (!enable) {
		scoped_guard(spinlock, &sensor->state_lock)
			WRITE_ONCE(sensor->powered, false);
		gf9508_publish_optical_state(sensor, false);
		gf9508_irq_enable(sensor, false);
		gpiod_set_value_cansleep(sensor->reset, 1);
	}
	gpiod_set_value_cansleep(sensor->enable, enable);
	if (enable) {
		fsleep(30000);
		scoped_guard(spinlock, &sensor->state_lock)
			WRITE_ONCE(sensor->powered, true);
	}
}

static int gf9508_reset(struct gf9508 *sensor)
{
	if (!READ_ONCE(sensor->powered))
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
	gf9508_set_power(sensor, false);
	fsleep(50000);
	gf9508_set_power(sensor, true);
	gpiod_set_value_cansleep(sensor->reset, 0);
	fsleep(3000);
	gf9508_sync_irq(sensor);
}

static void gf9508_input_key(struct gf9508 *sensor, const struct gf9508_key *key)
{
	unsigned int code;

	if (!sensor->input)
		return;

	switch (key->key) {
	case GF_KEY_HOME:
		input_report_key(sensor->input, KEY_HOME, !!key->value);
		input_sync(sensor->input);
		return;
	case GF_KEY_POWER:
		code = KEY_POWER;
		break;
	case GF_KEY_LONGPRESS:
		code = BTN_B;
		break;
	case GF_KEY_MENU:
		code = KEY_MENU;
		break;
	case GF_KEY_BACK:
		code = KEY_BACK;
		break;
	case GF_KEY_CAMERA:
		code = KEY_CAMERA;
		break;
	default:
		return;
	}

	if (key->key == GF_KEY_POWER || key->key == GF_KEY_LONGPRESS) {
		if (!key->value)
			return;
		input_report_key(sensor->input, code, 1);
		input_sync(sensor->input);
		input_report_key(sensor->input, code, 0);
		input_sync(sensor->input);
		return;
	}

	input_report_key(sensor->input, code, !!key->value);
	input_sync(sensor->input);
}

static void gf9508_nav_event(struct gf9508 *sensor, enum gf9508_nav_event event)
{
	unsigned int code;

	if (!sensor->input)
		return;

	switch (event) {
	case GF_NAV_UP:
		code = KEY_UP;
		break;
	case GF_NAV_DOWN:
		code = KEY_DOWN;
		break;
	case GF_NAV_LEFT:
		code = KEY_LEFT;
		break;
	case GF_NAV_RIGHT:
		code = KEY_RIGHT;
		break;
	case GF_NAV_CLICK:
		code = KEY_VOLUMEDOWN;
		break;
	case GF_NAV_HEAVY:
		code = KEY_CHAT;
		break;
	case GF_NAV_LONG_PRESS:
		code = BTN_B;
		break;
	case GF_NAV_DOUBLE_CLICK:
		code = KEY_VOLUMEUP;
		break;
	case GF_NAV_F2:
		code = KEY_F2;
		break;
	case GF_NAV_NONE:
	case GF_NAV_FINGER_UP:
	case GF_NAV_FINGER_DOWN:
	default:
		return;
	}

	input_report_key(sensor->input, code, 1);
	input_sync(sensor->input);
	input_report_key(sensor->input, code, 0);
	input_sync(sensor->input);
}

static long gf9508_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct gf9508 *sensor = file->private_data;
	struct gf9508_ioc_chip_info chip_info;
	enum gf9508_nav_event nav_event;
	struct gf9508_key key;

	guard(mutex)(&sensor->lock);
	if (READ_ONCE(sensor->removed))
		return -ENODEV;

	switch (cmd) {
	case GF_IOC_INIT:
		if (put_user(GF_NETLINK_PROTOCOL, (__u8 __user *)arg))
			return -EFAULT;

		scoped_guard(spinlock, &sensor->state_lock) {
			sensor->listener = file;
			sensor->listener_uid = current_uid();
			sensor->optical_ready_port = 0;
		}
		return 0;
	case GF_IOC_EXIT:
		gf9508_forget_listener(sensor, file);
		return 0;
	case GF_IOC_RESET:
		return gf9508_reset(sensor);
	case GF_IOC_ENABLE_IRQ:
		if (!READ_ONCE(sensor->powered))
			return -EHOSTDOWN;
		sensor->hal_irq_enabled = true;
		gf9508_sync_irq(sensor);
		return 0;
	case GF_IOC_DISABLE_IRQ:
		sensor->hal_irq_enabled = false;
		gf9508_sync_irq(sensor);
		return 0;
	case GF_IOC_ENABLE_SPI_CLK:
	case GF_IOC_DISABLE_SPI_CLK:
	case GF_IOC_ENTER_SLEEP_MODE:
	case GF_IOC_REMOVE:
		return 0;
	case GF_IOC_ENABLE_POWER:
		gf9508_set_power(sensor, true);
		return 0;
	case GF_IOC_DISABLE_POWER:
		sensor->hal_irq_enabled = false;
		gf9508_set_power(sensor, false);
		return 0;
	case GF_IOC_INPUT_KEY_EVENT:
		if (copy_from_user(&key, (const void __user *)arg, sizeof(key)))
			return -EFAULT;
		gf9508_input_key(sensor, &key);
		return 0;
	case GF_IOC_GET_FW_INFO:
		if (arg && put_user(0, (__u8 __user *)arg))
			return -EFAULT;
		return 0;
	case GF_IOC_CHIP_INFO:
		if (copy_from_user(&chip_info, (const void __user *)arg,
				   sizeof(chip_info)))
			return -EFAULT;
		return 0;
	case GF_IOC_NAV_EVENT:
		if (copy_from_user(&nav_event, (const void __user *)arg,
				   sizeof(nav_event)))
			return -EFAULT;
		gf9508_nav_event(sensor, nav_event);
		return 0;
	case GF_IOC_POWER_RESET:
		gf9508_power_reset(sensor);
		return 0;
	case GF_IOC_WAKELOCK_TIMEOUT_ENABLE:
	case GF_IOC_WAKELOCK_TIMEOUT_DISABLE:
	case GF_IOC_STOP_WAIT_INTERRUPT_EVENT:
		return 0;
	case GF_IOC_CLEAN_TOUCH_FLAG:
		scoped_guard(spinlock, &sensor->state_lock) {
			sensor->touch_down = false;
			WRITE_ONCE(sensor->reported_down, false);
		}
		return 0;
	case GF_IOC_AUTO_SEND_TOUCHDOWN:
		gf9508_report_touch(sensor, true);
		return 0;
	case GF_IOC_AUTO_SEND_TOUCHUP:
		gf9508_report_touch(sensor, false);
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
	spin_lock_init(&sensor->state_lock);
	platform_set_drvdata(pdev, sensor);
	ret = devm_add_action_or_reset(dev, gf9508_put, sensor);
	if (ret)
		return ret;

	ret = devm_device_add_group(dev, &gf9508_group);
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
	}

	sensor->input = devm_input_allocate_device(dev);
	if (!sensor->input)
		return -ENOMEM;

	sensor->input->name = "gf_input";
	input_set_capability(sensor->input, EV_KEY, KEY_HOME);
	input_set_capability(sensor->input, EV_KEY, KEY_MENU);
	input_set_capability(sensor->input, EV_KEY, KEY_BACK);
	input_set_capability(sensor->input, EV_KEY, KEY_POWER);
	input_set_capability(sensor->input, EV_KEY, KEY_UP);
	input_set_capability(sensor->input, EV_KEY, KEY_DOWN);
	input_set_capability(sensor->input, EV_KEY, KEY_LEFT);
	input_set_capability(sensor->input, EV_KEY, KEY_RIGHT);
	input_set_capability(sensor->input, EV_KEY, BTN_B);
	input_set_capability(sensor->input, EV_KEY, KEY_F2);
	if (!of_machine_is_compatible("oneplus,guacamole")) {
		input_set_capability(sensor->input, EV_KEY, KEY_CAMERA);
		input_set_capability(sensor->input, EV_KEY, KEY_VOLUMEDOWN);
		input_set_capability(sensor->input, EV_KEY, KEY_VOLUMEUP);
		input_set_capability(sensor->input, EV_KEY, KEY_CHAT);
	}

	ret = input_register_device(sensor->input);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register input device\n");

	ret = gf9508_setup_soc_compat(sensor);
	if (ret)
		return ret;

	sensor->panel_state = samsung_oneplus_panel_get_power_state();
	sensor->screen_on = sensor->panel_state == MSM_DPU_PANEL_ON;

	{
		struct fwnode_handle *panel_fwnode =
			fwnode_find_reference(dev_fwnode(dev), "panel", 0);

		if (!IS_ERR(panel_fwnode)) {
			sensor->panel_fwnode = panel_fwnode;
			ret = devm_add_action_or_reset(dev,
						       gf9508_put_panel_fwnode,
						       panel_fwnode);
			if (ret)
				return ret;
		}
	}

	if (IS_ENABLED(CONFIG_DRM_PANEL_SAMSUNG_ONEPLUS_DSC)) {
		sensor->panel_notifier.notifier_call = gf9508_panel_notify;
		ret = samsung_oneplus_panel_register_notifier(&sensor->panel_notifier);
		if (ret)
			return ret;
		ret = devm_add_action_or_reset(dev,
					       gf9508_panel_notifier_unregister,
					       sensor);
		if (ret)
			return ret;
		sensor->panel_nb_registered = true;
	}

	if (!sensor->panel_nb_registered) {
		if (device_property_present(dev, "panel")) {
			sensor->panel_follower.funcs = &gf9508_panel_funcs;
			ret = devm_drm_panel_add_follower(dev, &sensor->panel_follower);
			if (ret)
				return dev_err_probe(dev, ret, "failed to follow panel\n");
		} else {
			sensor->panel_state = MSM_DPU_PANEL_ON;
			sensor->screen_on = true;
		}
	}

	scoped_guard(spinlock, &gf9508_global_lock)
		gf9508_global_sensor = sensor;
	ret = devm_add_action_or_reset(dev, gf9508_unregister_global, sensor);
	if (ret)
		return ret;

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

	return 0;
}

static void gf9508_remove(struct platform_device *pdev)
{
	struct gf9508 *sensor = platform_get_drvdata(pdev);

	gf9508_unregister_global(sensor);
	misc_deregister(&sensor->miscdev);
	scoped_guard(mutex, &sensor->lock) {
		scoped_guard(spinlock, &sensor->state_lock)
			WRITE_ONCE(sensor->removed, true);
		sensor->hal_irq_enabled = false;
		gf9508_set_power(sensor, false);
		gf9508_irq_enable(sensor, false);
	}
	gf9508_cleanup_soc_compat(sensor);
}

static const struct of_device_id gf9508_of_match[] = {
	{ .compatible = "goodix,gf9508" },
	{ .compatible = "" }
};

static struct platform_driver gf9508_driver = {
	.driver = {
		.name = "goodix-gf9508",
		.of_match_table = gf9508_of_match,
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

static ssize_t gf9508_proc_fp_id_read(struct file *file, char __user *buf,
				      size_t count, loff_t *ppos)
{
	const char *fp_id = of_machine_is_compatible("oneplus,guacamoleb") ?
			    "G_OPTICAL_18857_G2_4" : "G_OPTICAL_18821_G2_4";

	return simple_read_from_buffer(buf, count, ppos, fp_id, strlen(fp_id));
}

static const struct proc_ops gf9508_proc_fp_id_ops = {
	.proc_read = gf9508_proc_fp_id_read,
};

static ssize_t gf9508_proc_fp_kernel_event_read(struct file *file,
						char __user *buf,
						size_t count, loff_t *ppos)
{
	int event_type = 1; /* FP_DIRVER_NETLINK */

	return simple_read_from_buffer(buf, count, ppos, &event_type,
				       sizeof(event_type));
}

static const struct proc_ops gf9508_proc_fp_kernel_event_ops = {
	.proc_read = gf9508_proc_fp_kernel_event_read,
};

static int __init gf9508_module_init(void)
{
	if (IS_ENABLED(CONFIG_PROC_FS)) {
		proc_create("fp_id", 0666, NULL, &gf9508_proc_fp_id_ops);
		proc_create("fp_kernel_event", 0666, NULL,
			    &gf9508_proc_fp_kernel_event_ops);
	}
	return platform_driver_register(&gf9508_driver);
}
device_initcall(gf9508_module_init);

MODULE_AUTHOR("Jiangtao Yi <yijiangtao@goodix.com>");
MODULE_AUTHOR("Jandy Gou <gouqingsong@goodix.com>");
MODULE_DESCRIPTION("Goodix GF9508 fingerprint sensor control driver");
MODULE_LICENSE("GPL");
