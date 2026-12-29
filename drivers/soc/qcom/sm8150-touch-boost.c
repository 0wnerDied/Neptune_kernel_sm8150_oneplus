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
#include <linux/bits.h>
#include <linux/devfreq.h>
#include <linux/init.h>
#include <linux/input.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/list.h>
#include <linux/math.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/oneplus/sm8150.h>
#include <linux/platform_device.h>
#include <linux/pm_qos.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#define TOUCH_BOOST_DURATION_MS		80U
#define TOUCH_BOOST_DURATION_NS		(TOUCH_BOOST_DURATION_MS * NSEC_PER_MSEC)
#define TOUCH_REARM_GAP_NS		(120ULL * NSEC_PER_MSEC)
#define TOUCH_INTERACT_HOLD_MS		100U
#define TOUCH_INTERACT_HOLD_NS		(TOUCH_INTERACT_HOLD_MS * NSEC_PER_MSEC)
#define TOUCH_DRAG_REFRESH_NS		(32ULL * NSEC_PER_MSEC)
#define FLING_FRAME_EXTEND_NS		(24ULL * NSEC_PER_MSEC)
#define TAP_MAX_AFTER_TOUCH_NS		(240ULL * NSEC_PER_MSEC)
#define FLING_MAX_AFTER_TOUCH_NS	(900ULL * NSEC_PER_MSEC)
#define TOUCH_DRAG_THRESHOLD		24
#define WAKE_KEY_BOOST_DURATION_MS	450U
#define PANEL_TRANSITION_BOOST_MS	400U

/* Suppresses 1264/1702 us PSCI rail-pc while allowing 1 us WFI. */
#define TOUCH_CPU_DMA_LATENCY_US	1100
/* DDR bw_hwmon devfreq (is_bandwidth=true, scale=1): 3879 MiB/s (~1017 MHz). */
#define TOUCH_DDR_BW_MIN_MBPS		3879
/* L3 memlat devfreq (is_bandwidth=false, scale=1000): 998400 kHz (998.4 MHz). */
#define TOUCH_L3_LAT_MIN_KHZ		998400

bool sm8150_boost_active __read_mostly;
EXPORT_SYMBOL_GPL(sm8150_boost_active);

static bool boost_ready __read_mostly;
static bool boost_screen_off __read_mostly;
static bool touch_finger_down __read_mostly;
static bool touch_is_drag __read_mostly;
static bool qos_active __read_mostly;
static u64 last_touch_ns __read_mostly;
static u64 last_drag_refresh_ns __read_mostly;
static u64 last_frame_ns __read_mostly;
static u64 qos_expires_ns __read_mostly;
static u64 interaction_expires_ns __read_mostly;
static u64 transition_expires_ns __read_mostly;

struct sm8150_touch_handle {
	struct input_handle handle;
	struct list_head node;
	unsigned int slot;
	unsigned int drag_slot;
	unsigned long active_slots;
	int down_x;
	int down_y;
	int cur_x;
	int cur_y;
	bool has_down_x;
	bool has_down_y;
	bool has_mt_tracking;
};

static DEFINE_SPINLOCK(touch_handles_lock);
static LIST_HEAD(touch_handles);
static unsigned int active_mt_handles;

static DEFINE_MUTEX(boost_lock);
static bool qos_applied;
static struct pm_qos_request latency_qos_req;
static struct dev_pm_qos_request ddr_qos_req;
static struct dev_pm_qos_request l3_qos_req;
static struct dev_pm_qos_request l3_prime_qos_req;
static bool ddr_qos_ready;
static bool l3_qos_ready;
static bool l3_prime_qos_ready;

static u64 sm8150_qos_deadline_ns(void)
{
	u64 trans = READ_ONCE(transition_expires_ns);

	if (READ_ONCE(boost_screen_off))
		return trans;

	return max(READ_ONCE(qos_expires_ns), trans);
}

static u64 sm8150_interaction_deadline_ns(void)
{
	u64 trans = READ_ONCE(transition_expires_ns);

	if (READ_ONCE(boost_screen_off))
		return trans;

	return max3(READ_ONCE(interaction_expires_ns),
		    READ_ONCE(qos_expires_ns), trans);
}

static bool sm8150_bind_named_qos(const char *name,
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

static void sm8150_bind_devfreq_qos(void)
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
		l3_qos_ready = sm8150_bind_named_qos("qcom,cpu4-cpu-l3-lat",
						     &l3_qos_req);

	if (!l3_prime_qos_ready)
		l3_prime_qos_ready = sm8150_bind_named_qos("qcom,cpu7-cpu-l3-lat",
							   &l3_prime_qos_req);
}

static void sm8150_apply_qos(bool enable)
{
	if (enable)
		sm8150_bind_devfreq_qos();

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

static void sm8150_boost_work_fn(struct work_struct *work)
{
	u64 now;

	guard(mutex)(&boost_lock);
	now = ktime_get_ns();
	if (now >= sm8150_qos_deadline_ns()) {
		WRITE_ONCE(qos_active, false);
		sm8150_apply_qos(false);
		if (now >= sm8150_interaction_deadline_ns())
			WRITE_ONCE(sm8150_boost_active, false);
		return;
	}

	WRITE_ONCE(sm8150_boost_active, true);
	WRITE_ONCE(qos_active, true);
	sm8150_apply_qos(true);
}

static DECLARE_WORK(sm8150_boost_work, sm8150_boost_work_fn);
static void sm8150_unboost_work_fn(struct work_struct *work);
static DECLARE_DELAYED_WORK(sm8150_unboost_work, sm8150_unboost_work_fn);

static void sm8150_unboost_work_fn(struct work_struct *work)
{
	u64 now, qos_exp, int_exp, next_exp;

	guard(mutex)(&boost_lock);
	now = ktime_get_ns();
	qos_exp = sm8150_qos_deadline_ns();
	if (now >= qos_exp && (qos_applied || READ_ONCE(qos_active))) {
		WRITE_ONCE(qos_active, false);
		/* Pair with touch/transition QoS expiry updates before release. */
		smp_mb();
		now = ktime_get_ns();
		qos_exp = sm8150_qos_deadline_ns();
		if (now < qos_exp)
			WRITE_ONCE(qos_active, true);
		else
			sm8150_apply_qos(false);
	}

	int_exp = sm8150_interaction_deadline_ns();
	if (now < qos_exp)
		next_exp = qos_exp;
	else if (now < int_exp)
		next_exp = int_exp;
	else
		next_exp = 0;

	if (next_exp) {
		mod_delayed_work(system_unbound_wq, &sm8150_unboost_work,
				 nsecs_to_jiffies(next_exp - now) + 1);
		return;
	}

	WRITE_ONCE(sm8150_boost_active, false);
	/* Pair with touch/frame/transition expiry updates before disabling QoS. */
	smp_mb();
	now = ktime_get_ns();
	qos_exp = sm8150_qos_deadline_ns();
	int_exp = sm8150_interaction_deadline_ns();
	if (now < qos_exp || now < int_exp) {
		WRITE_ONCE(sm8150_boost_active, true);
		next_exp = now < qos_exp ? qos_exp : int_exp;
		mod_delayed_work(system_unbound_wq, &sm8150_unboost_work,
				 nsecs_to_jiffies(next_exp - now) + 1);
		return;
	}

	WRITE_ONCE(qos_active, false);
	sm8150_apply_qos(false);
}

void sm8150_wake_transition_boost(unsigned int duration_ms)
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

	if (!READ_ONCE(sm8150_boost_active) || !READ_ONCE(qos_active)) {
		WRITE_ONCE(sm8150_boost_active, true);
		WRITE_ONCE(qos_active, true);
		queue_work(system_highpri_wq, &sm8150_boost_work);
		mod_delayed_work(system_unbound_wq, &sm8150_unboost_work,
				 msecs_to_jiffies(duration_ms));
	}
}
EXPORT_SYMBOL_GPL(sm8150_wake_transition_boost);

void sm8150_touch_frame_kick(void)
{
	u64 now, touch, prev_frame, next_exp, max_after;

	if (!READ_ONCE(sm8150_boost_active) || READ_ONCE(boost_screen_off))
		return;

	now = ktime_get_ns();
	prev_frame = READ_ONCE(last_frame_ns);
	WRITE_ONCE(last_frame_ns, now);

	touch = READ_ONCE(last_touch_ns);
	max_after = READ_ONCE(touch_is_drag) ? FLING_MAX_AFTER_TOUCH_NS :
					       TAP_MAX_AFTER_TOUCH_NS;
	if ((now > touch && now - touch > max_after) ||
	    (now > prev_frame && now - prev_frame > FLING_FRAME_EXTEND_NS))
		return;

	next_exp = now + FLING_FRAME_EXTEND_NS;
	if (next_exp > READ_ONCE(interaction_expires_ns))
		WRITE_ONCE(interaction_expires_ns, next_exp);
}
EXPORT_SYMBOL_GPL(sm8150_touch_frame_kick);

static bool sm8150_is_wake_key(unsigned int type, unsigned int code,
			       int value)
{
	return type == EV_KEY && value == 1 &&
	       (code == KEY_POWER || code == KEY_WAKEUP || code == KEY_F4);
}

static bool sm8150_is_abs_release(unsigned int code, int value)
{
	return value <= 0 &&
	       (code == ABS_PRESSURE || code == ABS_MT_PRESSURE ||
		code == ABS_MT_TOUCH_MAJOR || code == ABS_MT_WIDTH_MAJOR);
}

static void sm8150_touch_release_handle(struct sm8150_touch_handle *th,
					unsigned long clear_mask, u64 now)
{
	bool any_active;

	scoped_guard(spinlock_irqsave, &touch_handles_lock) {
		unsigned long old = th->active_slots;
		unsigned long slots = old & ~clear_mask;

		WRITE_ONCE(th->active_slots, slots);
		if (old && !slots && active_mt_handles > 0)
			WRITE_ONCE(active_mt_handles, active_mt_handles - 1);
		any_active = active_mt_handles > 0;
	}

	if (!any_active) {
		WRITE_ONCE(touch_finger_down, false);
		WRITE_ONCE(last_touch_ns, now);
		WRITE_ONCE(last_frame_ns, now);
	}
}

static void sm8150_touch_refresh_drag(u64 now)
{
	u64 prev_refresh = READ_ONCE(last_drag_refresh_ns);
	u64 next_exp;

	if (prev_refresh && now >= prev_refresh &&
	    now - prev_refresh < TOUCH_DRAG_REFRESH_NS)
		return;

	WRITE_ONCE(last_touch_ns, now);
	WRITE_ONCE(last_drag_refresh_ns, now);
	next_exp = now + TOUCH_INTERACT_HOLD_NS;
	if (next_exp > READ_ONCE(interaction_expires_ns))
		WRITE_ONCE(interaction_expires_ns, next_exp);
	/* Publish expiry before reading active state. */
	smp_mb();
	if (!READ_ONCE(sm8150_boost_active)) {
		WRITE_ONCE(sm8150_boost_active, true);
		mod_delayed_work(system_unbound_wq, &sm8150_unboost_work,
				 msecs_to_jiffies(TOUCH_INTERACT_HOLD_MS));
	}
}

static void sm8150_touch_reset_drag(struct sm8150_touch_handle *th)
{
	th->drag_slot = th->slot;
	th->has_down_x = false;
	th->has_down_y = false;
	WRITE_ONCE(touch_is_drag, false);
}

static void sm8150_touch_track_drag(struct sm8150_touch_handle *th,
				    unsigned int code, int value)
{
	int dx, dy;

	if (code == ABS_MT_POSITION_X || code == ABS_MT_POSITION_Y) {
		if (th->slot != th->drag_slot)
			return;
	} else if (code != ABS_X && code != ABS_Y) {
		return;
	}

	if (code == ABS_MT_POSITION_X || code == ABS_X) {
		if (!th->has_down_x) {
			th->down_x = value;
			th->has_down_x = true;
		}
		th->cur_x = value;
	} else {
		if (!th->has_down_y) {
			th->down_y = value;
			th->has_down_y = true;
		}
		th->cur_y = value;
	}

	if (READ_ONCE(touch_is_drag))
		return;

	dx = th->has_down_x ? abs(th->cur_x - th->down_x) : 0;
	dy = th->has_down_y ? abs(th->cur_y - th->down_y) : 0;
	if (dx + dy > TOUCH_DRAG_THRESHOLD)
		WRITE_ONCE(touch_is_drag, true);
}

static bool sm8150_touch_input_filter(struct input_handle *handle,
				      unsigned int type, unsigned int code,
				      int value)
{
	struct sm8150_touch_handle *th =
		container_of(handle, struct sm8150_touch_handle, handle);
	u64 now;

	if (sm8150_is_wake_key(type, code, value)) {
		WRITE_ONCE(boost_screen_off, false);
		sm8150_wake_transition_boost(WAKE_KEY_BOOST_DURATION_MS);
		return false;
	}

	if (READ_ONCE(boost_screen_off))
		return false;

	if (type == EV_KEY && code == BTN_TOUCH) {
		now = ktime_get_ns();
		if (!value) {
			sm8150_touch_release_handle(th, ~0UL, now);
			return false;
		}
		sm8150_touch_reset_drag(th);
		WRITE_ONCE(touch_finger_down, true);
		WRITE_ONCE(last_touch_ns, now);
		WRITE_ONCE(last_drag_refresh_ns, now);
		WRITE_ONCE(last_frame_ns, now);
	} else if (type == EV_ABS) {
		u64 prev_touch = READ_ONCE(last_touch_ns);
		bool mt_down = false;

		if (code == ABS_MT_SLOT) {
			th->slot = (value >= 0 && value < BITS_PER_LONG) ?
				   value : 0;
			return false;
		}

		now = ktime_get_ns();
		if (code == ABS_MT_TRACKING_ID) {
			bool screen_off;
			bool first_down = false;

			th->has_mt_tracking = true;
			if (value < 0) {
				sm8150_touch_release_handle(th,
							    BIT(th->slot),
							    now);
				return false;
			}

			scoped_guard(spinlock_irqsave, &touch_handles_lock) {
				screen_off = READ_ONCE(boost_screen_off);
				if (!screen_off) {
					unsigned long old = th->active_slots;

					WRITE_ONCE(th->active_slots,
						   old | BIT(th->slot));
					if (!old) {
						first_down = true;
						WRITE_ONCE(active_mt_handles,
							   active_mt_handles + 1);
					}
				}
			}
			if (screen_off)
				return false;
			if (first_down)
				sm8150_touch_reset_drag(th);
			mt_down = true;
		} else if (sm8150_is_abs_release(code, value)) {
			return false;
		} else if (th->has_mt_tracking &&
			   !READ_ONCE(th->active_slots)) {
			return false;
		} else {
			sm8150_touch_track_drag(th, code, value);
		}

		if (READ_ONCE(touch_finger_down)) {
			if (!READ_ONCE(active_mt_handles) && prev_touch &&
			    now >= prev_touch &&
			    now - prev_touch > FLING_MAX_AFTER_TOUCH_NS) {
				WRITE_ONCE(touch_finger_down, false);
			} else {
				sm8150_touch_refresh_drag(now);
				return false;
			}
		}

		if (!mt_down && prev_touch && now >= prev_touch &&
		    now - prev_touch < TOUCH_REARM_GAP_NS) {
			WRITE_ONCE(last_touch_ns, now);
			return false;
		}
		WRITE_ONCE(touch_finger_down, true);
		WRITE_ONCE(last_touch_ns, now);
		WRITE_ONCE(last_drag_refresh_ns, now);
		WRITE_ONCE(last_frame_ns, now);
	} else if (type == EV_KEY && value) {
		now = ktime_get_ns();
	} else {
		return false;
	}

	WRITE_ONCE(qos_expires_ns, now + TOUCH_BOOST_DURATION_NS);
	if (now + TOUCH_INTERACT_HOLD_NS > READ_ONCE(interaction_expires_ns))
		WRITE_ONCE(interaction_expires_ns,
			   now + TOUCH_INTERACT_HOLD_NS);
	/* Publish expiry before reading active state (pairs with unboost). */
	smp_mb();

	if (!READ_ONCE(sm8150_boost_active) || !READ_ONCE(qos_active)) {
		WRITE_ONCE(sm8150_boost_active, true);
		WRITE_ONCE(qos_active, true);
		queue_work(system_highpri_wq, &sm8150_boost_work);
		mod_delayed_work(system_unbound_wq, &sm8150_unboost_work,
				 msecs_to_jiffies(TOUCH_BOOST_DURATION_MS));
	}

	return false;
}

static int sm8150_touch_input_connect(struct input_handler *handler,
				      struct input_dev *dev,
					 const struct input_device_id *id)
{
	struct sm8150_touch_handle *th;
	int ret;

	th = kzalloc_obj(*th);
	if (!th)
		return -ENOMEM;

	INIT_LIST_HEAD(&th->node);
	th->handle.dev = dev;
	th->handle.handler = handler;
	th->handle.name = "sm8150_touch_boost";

	scoped_guard(spinlock_irqsave, &touch_handles_lock)
		list_add_tail(&th->node, &touch_handles);

	ret = input_register_handle(&th->handle);
	if (ret)
		goto err_del;

	ret = input_open_device(&th->handle);
	if (ret)
		goto err_unreg;

	return 0;

err_unreg:
	input_unregister_handle(&th->handle);
err_del:
	scoped_guard(spinlock_irqsave, &touch_handles_lock)
		list_del(&th->node);
	kfree(th);
	return ret;
}

static void sm8150_touch_input_disconnect(struct input_handle *handle)
{
	struct sm8150_touch_handle *th =
		container_of(handle, struct sm8150_touch_handle, handle);

	input_close_device(handle);
	input_unregister_handle(handle);

	scoped_guard(spinlock_irqsave, &touch_handles_lock) {
		list_del(&th->node);
		if (th->active_slots) {
			WRITE_ONCE(th->active_slots, 0);
			if (active_mt_handles > 0)
				WRITE_ONCE(active_mt_handles,
					   active_mt_handles - 1);
			if (!active_mt_handles)
				WRITE_ONCE(touch_finger_down, false);
		}
	}

	kfree(th);
}

static const struct input_device_id sm8150_touch_ids[] = {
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

static struct input_handler sm8150_touch_handler = {
	.filter		= sm8150_touch_input_filter,
	.connect	= sm8150_touch_input_connect,
	.disconnect	= sm8150_touch_input_disconnect,
	.name		= "sm8150_touch_boost",
	.id_table	= sm8150_touch_ids,
};

#if IS_ENABLED(CONFIG_DRM_PANEL_SAMSUNG_ONEPLUS_DSC)
static int sm8150_touch_panel_cb(struct notifier_block *nb,
				 unsigned long event, void *data)
{
	struct sm8150_touch_handle *th;

	if (event != MSM_DPU_PANEL_ON) {
		WRITE_ONCE(boost_screen_off, true);
		scoped_guard(spinlock_irqsave, &touch_handles_lock) {
			list_for_each_entry(th, &touch_handles, node)
				WRITE_ONCE(th->active_slots, 0);
			WRITE_ONCE(active_mt_handles, 0);
			WRITE_ONCE(touch_finger_down, false);
			WRITE_ONCE(touch_is_drag, false);
		}
		WRITE_ONCE(qos_expires_ns, 0);
		WRITE_ONCE(interaction_expires_ns, 0);
		WRITE_ONCE(transition_expires_ns, 0);
		/* Publish cleared expiry before reading active state. */
		smp_mb();
		if (READ_ONCE(sm8150_boost_active) || READ_ONCE(qos_active))
			mod_delayed_work(system_unbound_wq,
					 &sm8150_unboost_work, 0);
		return NOTIFY_OK;
	}

	WRITE_ONCE(boost_screen_off, false);
	sm8150_wake_transition_boost(PANEL_TRANSITION_BOOST_MS);

	return NOTIFY_OK;
}

static struct notifier_block sm8150_touch_panel_nb = {
	.notifier_call = sm8150_touch_panel_cb,
};
#endif

static int __init sm8150_touch_boost_init(void)
{
	int ret;

	if (!oneplus_sm8150_machine())
		return 0;

	cpu_latency_qos_add_request(&latency_qos_req, PM_QOS_DEFAULT_VALUE);
	WRITE_ONCE(boost_ready, true);

#if IS_ENABLED(CONFIG_DRM_PANEL_SAMSUNG_ONEPLUS_DSC)
	if (samsung_oneplus_panel_get_power_state() != MSM_DPU_PANEL_ON)
		WRITE_ONCE(boost_screen_off, true);

	samsung_oneplus_panel_register_notifier(&sm8150_touch_panel_nb);
#endif

	ret = input_register_handler(&sm8150_touch_handler);
	if (ret) {
#if IS_ENABLED(CONFIG_DRM_PANEL_SAMSUNG_ONEPLUS_DSC)
		samsung_oneplus_panel_unregister_notifier(&sm8150_touch_panel_nb);
#endif
		WRITE_ONCE(boost_ready, false);
		cpu_latency_qos_remove_request(&latency_qos_req);
		return ret;
	}

	return 0;
}
late_initcall(sm8150_touch_boost_init);
