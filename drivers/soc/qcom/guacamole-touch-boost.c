// SPDX-License-Identifier: GPL-2.0-only
/*
 * Touch, key, and transition interaction QoS booster for OnePlus SM8150.
 *
 * Applies transient CPU idle-latency, DDR bandwidth, and L3 latency QoS
 * floors during active touch input, wake/power key presses, panel state
 * transitions, and post-touch display flings, releasing all requests once
 * interaction stops.
 */

#include <drm/msm_dpu.h>
#include <drm/panel-samsung-oneplus.h>
#include <asm/barrier.h>
#include <linux/devfreq.h>
#include <linux/init.h>
#include <linux/input.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/oneplus/guacamole.h>
#include <linux/platform_device.h>
#include <linux/pm_qos.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#define TOUCH_BOOST_DURATION_MS		80U
#define TOUCH_BOOST_DURATION_NS		(TOUCH_BOOST_DURATION_MS * NSEC_PER_MSEC)
#define TOUCH_REARM_GAP_NS		(120ULL * NSEC_PER_MSEC)
#define WAKE_KEY_BOOST_DURATION_MS	450U
#define PANEL_TRANSITION_BOOST_MS	400U

/* Unblocks Silver 1264 us rail-pc while keeping Gold/Prime 1702 us warm. */
#define TOUCH_CPU_DMA_LATENCY_US	1350
/* DDR bw_hwmon devfreq (is_bandwidth=true, scale=1): 3879 MiB/s (~1017 MHz). */
#define TOUCH_DDR_BW_MIN_MBPS		3879
/* L3 memlat devfreq (is_bandwidth=false, scale=1000): 998400 kHz (998.4 MHz). */
#define TOUCH_L3_LAT_MIN_KHZ		998400

bool guacamole_boost_active __read_mostly;
EXPORT_SYMBOL_GPL(guacamole_boost_active);

static bool boost_ready __read_mostly;
static bool boost_screen_off __read_mostly;
static bool touch_finger_down __read_mostly;
static u64 last_touch_ns __read_mostly;
static u64 boost_expires_ns __read_mostly;
static u64 transition_expires_ns __read_mostly;

static DEFINE_MUTEX(boost_lock);
static bool qos_applied;
static struct pm_qos_request latency_qos_req;
static struct dev_pm_qos_request ddr_qos_req;
static struct dev_pm_qos_request l3_qos_req;
static struct dev_pm_qos_request l3_prime_qos_req;
static bool ddr_qos_ready;
static bool l3_qos_ready;
static bool l3_prime_qos_ready;

static u64 guacamole_boost_deadline_ns(void)
{
	u64 trans = READ_ONCE(transition_expires_ns);

	if (READ_ONCE(boost_screen_off))
		return trans;

	return max(READ_ONCE(boost_expires_ns), trans);
}

static bool guacamole_bind_named_qos(const char *name,
				     struct dev_pm_qos_request *req)
{
	struct platform_device *pdev;
	struct device_node *np;

	np = of_find_node_by_name(NULL, name);
	if (!np)
		return false;

	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return false;

	if (device_is_bound(&pdev->dev) &&
	    dev_pm_qos_add_request(&pdev->dev, req,
				   DEV_PM_QOS_MIN_FREQUENCY, 0) >= 0)
		return true;

	put_device(&pdev->dev);
	return false;
}

static void guacamole_bind_devfreq_qos(void)
{
	struct platform_device *pdev;
	struct device_node *np;

	if (!ddr_qos_ready) {
		np = of_find_compatible_node(NULL, NULL,
					     "qcom,sm8150-llcc-bwmon");
		if (np) {
			pdev = of_find_device_by_node(np);
			of_node_put(np);
			if (pdev) {
				if (device_is_bound(&pdev->dev) &&
				    dev_pm_qos_add_request(&pdev->dev,
							   &ddr_qos_req,
							   DEV_PM_QOS_MIN_FREQUENCY,
							   0) >= 0)
					ddr_qos_ready = true;
				else
					put_device(&pdev->dev);
			}
		}
	}

	if (!l3_qos_ready)
		l3_qos_ready = guacamole_bind_named_qos("qcom,cpu4-cpu-l3-lat",
							&l3_qos_req);

	if (!l3_prime_qos_ready)
		l3_prime_qos_ready = guacamole_bind_named_qos("qcom,cpu7-cpu-l3-lat",
							      &l3_prime_qos_req);
}

static void guacamole_apply_qos(bool enable)
{
	if (enable)
		guacamole_bind_devfreq_qos();

	if (qos_applied == enable)
		return;

	cpu_latency_qos_update_request(&latency_qos_req,
				       enable ? TOUCH_CPU_DMA_LATENCY_US :
						PM_QOS_DEFAULT_VALUE);
	if (ddr_qos_ready)
		dev_pm_qos_update_request(&ddr_qos_req,
					  enable ? TOUCH_DDR_BW_MIN_MBPS : 0);
	if (l3_qos_ready)
		dev_pm_qos_update_request(&l3_qos_req,
					  enable ? TOUCH_L3_LAT_MIN_KHZ : 0);
	if (l3_prime_qos_ready)
		dev_pm_qos_update_request(&l3_prime_qos_req,
					  enable ? TOUCH_L3_LAT_MIN_KHZ : 0);
	qos_applied = enable;
}

static void guacamole_boost_work_fn(struct work_struct *work)
{
	u64 now;

	guard(mutex)(&boost_lock);
	now = ktime_get_ns();
	if (now >= guacamole_boost_deadline_ns()) {
		WRITE_ONCE(guacamole_boost_active, false);
		guacamole_apply_qos(false);
		return;
	}

	WRITE_ONCE(guacamole_boost_active, true);
	guacamole_apply_qos(true);
}

static DECLARE_WORK(guacamole_boost_work, guacamole_boost_work_fn);
static void guacamole_unboost_work_fn(struct work_struct *work);
static DECLARE_DELAYED_WORK(guacamole_unboost_work, guacamole_unboost_work_fn);

static void guacamole_unboost_work_fn(struct work_struct *work)
{
	u64 now, expires;

	guard(mutex)(&boost_lock);
	now = ktime_get_ns();
	expires = guacamole_boost_deadline_ns();
	if (now < expires) {
		mod_delayed_work(system_unbound_wq, &guacamole_unboost_work,
				 nsecs_to_jiffies(expires - now) + 1);
		return;
	}

	WRITE_ONCE(guacamole_boost_active, false);
	/* Pair with touch/frame/transition expiry updates before disabling QoS. */
	smp_mb();
	now = ktime_get_ns();
	expires = guacamole_boost_deadline_ns();
	if (now < expires) {
		WRITE_ONCE(guacamole_boost_active, true);
		mod_delayed_work(system_unbound_wq, &guacamole_unboost_work,
				 nsecs_to_jiffies(expires - now) + 1);
		return;
	}

	guacamole_apply_qos(false);
}

void guacamole_wake_transition_boost(unsigned int duration_ms)
{
	u64 now, next_exp;

	if (!duration_ms || !READ_ONCE(boost_ready))
		return;

	now = ktime_get_ns();
	next_exp = now + (u64)duration_ms * NSEC_PER_MSEC;
	if (next_exp > READ_ONCE(transition_expires_ns))
		WRITE_ONCE(transition_expires_ns, next_exp);
	/* Publish expiry before reading active state (pairs with unboost). */
	smp_mb();

	if (!READ_ONCE(guacamole_boost_active)) {
		WRITE_ONCE(guacamole_boost_active, true);
		queue_work(system_highpri_wq, &guacamole_boost_work);
		mod_delayed_work(system_unbound_wq, &guacamole_unboost_work,
				 msecs_to_jiffies(duration_ms));
	}
}
EXPORT_SYMBOL_GPL(guacamole_wake_transition_boost);

void guacamole_touch_frame_kick(void)
{
	/*
	 * Do not extend CPU DMA latency or DDR/L3 QoS floors across coasting
	 * flings; hardware bwmon/memlat and Frame-RTG govern steady-state
	 * rendering after the initial touch-down impulse.
	 */
}
EXPORT_SYMBOL_GPL(guacamole_touch_frame_kick);

static bool guacamole_is_wake_key(unsigned int type, unsigned int code,
				  int value)
{
	return type == EV_KEY && value == 1 &&
	       (code == KEY_POWER || code == KEY_WAKEUP || code == KEY_F4);
}

static void guacamole_touch_input_event(struct input_handle *handle,
					unsigned int type, unsigned int code,
					int value)
{
	u64 now;

	if (guacamole_is_wake_key(type, code, value)) {
		WRITE_ONCE(boost_screen_off, false);
		guacamole_wake_transition_boost(WAKE_KEY_BOOST_DURATION_MS);
		return;
	}

	if (READ_ONCE(boost_screen_off))
		return;

	if (type == EV_KEY && code == BTN_TOUCH) {
		if (!value) {
			WRITE_ONCE(touch_finger_down, false);
			return;
		}
		now = ktime_get_ns();
		WRITE_ONCE(touch_finger_down, true);
		WRITE_ONCE(last_touch_ns, now);
	} else if (type == EV_ABS) {
		u64 prev_touch = READ_ONCE(last_touch_ns);

		now = ktime_get_ns();
		WRITE_ONCE(last_touch_ns, now);
		if (READ_ONCE(touch_finger_down))
			return;
		if (now > prev_touch && now - prev_touch < TOUCH_REARM_GAP_NS)
			return;
		WRITE_ONCE(touch_finger_down, true);
	} else if (type == EV_KEY && value) {
		now = ktime_get_ns();
	} else {
		return;
	}

	WRITE_ONCE(boost_expires_ns, now + TOUCH_BOOST_DURATION_NS);
	/* Publish expiry before reading active state (pairs with unboost). */
	smp_mb();

	if (!READ_ONCE(guacamole_boost_active)) {
		WRITE_ONCE(guacamole_boost_active, true);
		queue_work(system_highpri_wq, &guacamole_boost_work);
		mod_delayed_work(system_unbound_wq, &guacamole_unboost_work,
				 msecs_to_jiffies(TOUCH_BOOST_DURATION_MS));
	}
}

static int guacamole_touch_input_connect(struct input_handler *handler,
					 struct input_dev *dev,
					 const struct input_device_id *id)
{
	struct input_handle *handle;
	int ret;

	handle = kzalloc_obj(*handle);
	if (!handle)
		return -ENOMEM;

	handle->dev = dev;
	handle->handler = handler;
	handle->name = "guacamole_touch_boost";

	ret = input_register_handle(handle);
	if (ret)
		goto err_free;

	ret = input_open_device(handle);
	if (ret)
		goto err_unreg;

	return 0;

err_unreg:
	input_unregister_handle(handle);
err_free:
	kfree(handle);
	return ret;
}

static void guacamole_touch_input_disconnect(struct input_handle *handle)
{
	input_close_device(handle);
	input_unregister_handle(handle);
	kfree(handle);
}

static const struct input_device_id guacamole_touch_ids[] = {
	{
		.flags = INPUT_DEVICE_ID_MATCH_EVBIT |
			 INPUT_DEVICE_ID_MATCH_ABSBIT,
		.evbit = { BIT_MASK(EV_ABS) },
		.absbit = { [BIT_WORD(ABS_MT_POSITION_X)] =
			    BIT_MASK(ABS_MT_POSITION_X) |
			    BIT_MASK(ABS_MT_POSITION_Y) },
	},
	{
		.flags = INPUT_DEVICE_ID_MATCH_KEYBIT |
			 INPUT_DEVICE_ID_MATCH_ABSBIT,
		.keybit = { [BIT_WORD(BTN_TOUCH)] = BIT_MASK(BTN_TOUCH) },
		.absbit = { [BIT_WORD(ABS_X)] =
			    BIT_MASK(ABS_X) | BIT_MASK(ABS_Y) },
	},
	{
		.flags = INPUT_DEVICE_ID_MATCH_EVBIT |
			 INPUT_DEVICE_ID_MATCH_KEYBIT,
		.evbit = { [BIT_WORD(EV_KEY)] = BIT_MASK(EV_KEY) },
		.keybit = { [BIT_WORD(KEY_POWER)] = BIT_MASK(KEY_POWER) },
	},
	{
		.flags = INPUT_DEVICE_ID_MATCH_EVBIT |
			 INPUT_DEVICE_ID_MATCH_KEYBIT,
		.evbit = { [BIT_WORD(EV_KEY)] = BIT_MASK(EV_KEY) },
		.keybit = { [BIT_WORD(KEY_WAKEUP)] = BIT_MASK(KEY_WAKEUP) },
	},
	{
		.flags = INPUT_DEVICE_ID_MATCH_EVBIT |
			 INPUT_DEVICE_ID_MATCH_KEYBIT,
		.evbit = { [BIT_WORD(EV_KEY)] = BIT_MASK(EV_KEY) },
		.keybit = { [BIT_WORD(KEY_F4)] = BIT_MASK(KEY_F4) },
	},
	{ },
};

static struct input_handler guacamole_touch_handler = {
	.event		= guacamole_touch_input_event,
	.connect	= guacamole_touch_input_connect,
	.disconnect	= guacamole_touch_input_disconnect,
	.name		= "guacamole_touch_boost",
	.id_table	= guacamole_touch_ids,
};

#if IS_ENABLED(CONFIG_DRM_PANEL_SAMSUNG_ONEPLUS_DSC)
static int guacamole_touch_panel_cb(struct notifier_block *nb,
				    unsigned long event, void *data)
{
	if (event == MSM_DPU_PANEL_OFF) {
		WRITE_ONCE(boost_screen_off, true);
		WRITE_ONCE(touch_finger_down, false);
		WRITE_ONCE(boost_expires_ns, 0);
		WRITE_ONCE(transition_expires_ns, 0);
		/* Publish cleared expiry before reading active state. */
		smp_mb();
		if (READ_ONCE(guacamole_boost_active))
			mod_delayed_work(system_unbound_wq,
					 &guacamole_unboost_work, 0);
		return NOTIFY_OK;
	}

	WRITE_ONCE(boost_screen_off, false);
	if (event == MSM_DPU_PANEL_ON)
		guacamole_wake_transition_boost(PANEL_TRANSITION_BOOST_MS);

	return NOTIFY_OK;
}

static struct notifier_block guacamole_touch_panel_nb = {
	.notifier_call = guacamole_touch_panel_cb,
};
#endif

static int __init guacamole_touch_boost_init(void)
{
	int ret;

	if (!oneplus_sm8150_machine())
		return 0;

	cpu_latency_qos_add_request(&latency_qos_req, PM_QOS_DEFAULT_VALUE);
	WRITE_ONCE(boost_ready, true);

#if IS_ENABLED(CONFIG_DRM_PANEL_SAMSUNG_ONEPLUS_DSC)
	if (samsung_oneplus_panel_get_power_state() == MSM_DPU_PANEL_OFF)
		WRITE_ONCE(boost_screen_off, true);

	samsung_oneplus_panel_register_notifier(&guacamole_touch_panel_nb);
#endif

	ret = input_register_handler(&guacamole_touch_handler);
	if (ret) {
#if IS_ENABLED(CONFIG_DRM_PANEL_SAMSUNG_ONEPLUS_DSC)
		samsung_oneplus_panel_unregister_notifier(&guacamole_touch_panel_nb);
#endif
		WRITE_ONCE(boost_ready, false);
		cpu_latency_qos_remove_request(&latency_qos_req);
		return ret;
	}

	return 0;
}
late_initcall(guacamole_touch_boost_init);
