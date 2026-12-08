// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2010 Trusted Logic S.A.
 * Copyright (C) 2013-2020 NXP Semiconductors
 */

#include <linux/atomic.h>
#include <linux/bits.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/jiffies.h>
#include <linux/mutex.h>
#include <linux/pid.h>
#include <linux/sched/signal.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include "pn8xt.h"

#define PN8XT_SIGNAL 44
#define PN8XT_ACK_TIMEOUT_MS 4500
#define PN8XT_DWP_TIMEOUT_MS 500
#define PN8XT_ESE_TIMEOUT_MS 200

/* The arm64 Qualcomm HAL encodes these scalar ioctls with unsigned long. */
#define PN8XT_NQ64_IOCTL(cmd) _IOW(_IOC_TYPE(cmd), _IOC_NR(cmd), __u64)

/* Access and event values shared with the PN8xT HAL. */
enum pn8xt_state {
	ST_SPI_SVDD_SY_START = 0x0001,
	ST_SPI_SVDD_SY_END = 0x0002,
	ST_SPI_FAILED = 0x0010,
	ST_IDLE = 0x0100,
	ST_WIRED = 0x0200,
	ST_SPI = 0x0400,
	ST_DN = 0x0800,
	ST_SPI_PRIO = 0x1000,
	ST_SPI_PRIO_END = 0x2000,
	ST_SPI_END = 0x4000,
	ST_JCP_DN = 0x8000,
	ST_SECURE_MODE = 0x100000,
};

enum pn8xt_download_state {
	JCP_DN_INIT = 0x8010,
	JCP_DN_START = 0x8020,
	JCP_SPI_DN_COMP = 0x8040,
	JCP_DWP_DN_COMP = 0x8080,
};

enum pn8xt_power_scheme {
	PN80T_LEGACY_PWR_SCM = 2,
	PN80T_EXT_PMU_SCM = 3,
};

enum pn8xt_ack {
	PN8XT_ACK_NONE,
	PN8XT_ACK_SVDD,
	PN8XT_ACK_DWP,
};

struct pn8xt_power {
	struct mutex lock; /* Power scheme and shared eSE/NFC state. */
	struct gpio_desc *enable;
	struct gpio_desc *download;
	struct gpio_desc *ese_enable;
	unsigned int state;
	bool stopping;
	enum pn8xt_power_scheme scheme;
	bool nfc_enabled;
	bool spi_enabled;
	struct pid *service_pid;
	atomic_t ese_busy;
	wait_queue_head_t ese_wait;
	spinlock_t ack_lock; /* In-flight handshake and registered recipient. */
	enum pn8xt_ack ack_type;
	unsigned long ack_status;
	struct completion ack;
	unsigned long dwp_seq;
	unsigned long dwp_done;
	wait_queue_head_t dwp_wait;
	bool secure_timer_active;
	unsigned long secure_deadline;
	struct delayed_work secure_work;
};

static void pn8xt_update_state(struct pn8xt_power *power, enum pn8xt_state state, bool set)
{
	if (set) {
		power->state &= ~ST_IDLE;
		power->state |= state;
	} else {
		power->state &= ~state;
		if (!power->state)
			power->state = ST_IDLE;
	}
}

static int pn8xt_acquire_ese(struct pn8xt_power *power, unsigned int timeout)
{
	long ret;

	ret = wait_event_interruptible_timeout(power->ese_wait,
					       READ_ONCE(power->stopping) ||
						       !atomic_cmpxchg(&power->ese_busy, 0, 1),
					       msecs_to_jiffies(timeout));
	if (READ_ONCE(power->stopping))
		return -ENODEV;
	if (ret < 0)
		return ret;
	return ret ? 0 : -EBUSY;
}

static void pn8xt_release_ese(struct pn8xt_power *power)
{
	atomic_set(&power->ese_busy, 0);
	wake_up(&power->ese_wait);
}

static int pn8xt_signal(struct pn8xt_power *power, unsigned int event)
{
	struct kernel_siginfo info;
	struct task_struct *task;
	int ret;

	if (!power->service_pid)
		return 0;

	task = get_pid_task(power->service_pid, PIDTYPE_TGID);
	if (!task)
		return -ESRCH;

	clear_siginfo(&info);
	info.si_signo = PN8XT_SIGNAL;
	info.si_code = SI_QUEUE;
	info.si_int = event;
	ret = send_sig_info(PN8XT_SIGNAL, &info, task);
	put_task_struct(task);
	return ret;
}

static int trigger_onoff(struct pn8xt_power *power, unsigned int event)
{
	enum pn8xt_ack type = PN8XT_ACK_DWP;
	int ret;

	if (!power->service_pid)
		return 0;
	if (event & (ST_SPI_SVDD_SY_START | ST_SPI_SVDD_SY_END))
		type = PN8XT_ACK_SVDD;

	scoped_guard(spinlock, &power->ack_lock) {
		if (power->stopping)
			return -ENODEV;
		reinit_completion(&power->ack);
		power->ack_type = type;
		power->ack_status = 0;
		if (type == PN8XT_ACK_DWP)
			power->dwp_seq++;
	}

	ret = pn8xt_signal(power, event);
	if (!ret &&
	    !wait_for_completion_timeout(&power->ack, msecs_to_jiffies(PN8XT_ACK_TIMEOUT_MS)))
		ret = -ETIMEDOUT;

	scoped_guard(spinlock, &power->ack_lock) {
		power->ack_type = PN8XT_ACK_NONE;
		if (power->stopping)
			ret = -ENODEV;
		else if (!ret && power->ack_status)
			ret = -EIO;
	}
	if (!ret)
		usleep_range(10000, 12000);
	return ret;
}

static int pn8xt_acknowledge(struct pn8xt_power *power, enum pn8xt_ack type, unsigned long status)
{
	unsigned long seq;

	scoped_guard(spinlock, &power->ack_lock) {
		if (power->service_pid != task_tgid(current))
			return -EPERM;
		if (power->ack_type != type)
			return -EINVAL;

		power->ack_type = PN8XT_ACK_NONE;
		power->ack_status = status;
		seq = power->dwp_seq;
		complete(&power->ack);
	}
	if (type == PN8XT_ACK_DWP)
		wait_event_timeout(power->dwp_wait,
				   READ_ONCE(power->stopping) ||
					   time_after_eq(READ_ONCE(power->dwp_done), seq),
				   msecs_to_jiffies(PN8XT_DWP_TIMEOUT_MS));
	return 0;
}

enum p73_power_request {
	P73_POWER_OFF,
	P73_POWER_ON,
	P73_POWER_RESET,
	P73_PRIORITY_ON,
	P73_PRIORITY_OFF,
	P73_RELEASE_ACCESS,
};

static void pn8xt_set_ven(struct pn8xt_power *power, int value)
{
	gpiod_set_value_cansleep(power->enable, value);
	usleep_range(10000, 12000);
}

static int pn8xt_nfc_pwr(struct pn8xt_power *power, unsigned long arg)
{
	bool external_pmu = power->scheme == PN80T_EXT_PMU_SCM;

	switch (arg) {
	case PN553_POWER_OFF:
		pn8xt_update_state(power, ST_DN, false);
		if (!(power->state & (ST_WIRED | ST_SPI | ST_SPI_PRIO)))
			pn8xt_update_state(power, ST_IDLE, true);
		gpiod_set_value_cansleep(power->download, 0);
		WRITE_ONCE(power->nfc_enabled, false);
		if ((!power->spi_enabled && !power->secure_timer_active) || external_pmu)
			gpiod_set_value_cansleep(power->enable, 0);
		break;
	case PN553_POWER_ON:
		if (!(power->state & (ST_WIRED | ST_SPI | ST_SPI_PRIO)))
			pn8xt_update_state(power, ST_IDLE, true);
		pn8xt_update_state(power, ST_DN, false);
		gpiod_set_value_cansleep(power->download, 0);
		WRITE_ONCE(power->nfc_enabled, true);
		if (!power->spi_enabled || external_pmu)
			gpiod_set_value_cansleep(power->enable, 1);
		break;
	case PN553_DOWNLOAD_RESET:
		if ((power->state & (ST_SPI | ST_SPI_PRIO)) && !external_pmu)
			return -EBUSY;
		WRITE_ONCE(power->nfc_enabled, true);
		if ((!power->spi_enabled && !power->secure_timer_active) || external_pmu) {
			pn8xt_set_ven(power, 1);
			pn8xt_update_state(power, ST_DN, true);
			gpiod_set_value_cansleep(power->download, 1);
			usleep_range(10000, 12000);
			pn8xt_set_ven(power, 0);
			pn8xt_set_ven(power, 1);
		}
		break;
	case PN553_ISO_RESET:
		if (power->state & (ST_SPI | ST_SPI_PRIO))
			return -EPERM;
		pn8xt_update_state(power, ST_WIRED, false);
		break;
	case PN553_DOWNLOAD_ENABLE:
		pn8xt_update_state(power, ST_DN, true);
		gpiod_set_value_cansleep(power->download, 1);
		usleep_range(10000, 12000);
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static void pn8xt_ese_boot(struct pn8xt_power *power)
{
	if (!power->nfc_enabled)
		pn8xt_set_ven(power, 1);
	gpiod_set_value_cansleep(power->ese_enable, 1);
	/* Allow JCOP to boot and SVDD to settle. */
	usleep_range(10000, 12000);
}

static void pn8xt_ese_end_priority(struct pn8xt_power *power)
{
	bool jcop = power->state & ST_JCP_DN;
	bool wired = power->state & ST_WIRED;

	pn8xt_update_state(power, ST_SPI_PRIO, false);
	if (!wired)
		trigger_onoff(power, ST_SPI_SVDD_SY_START | (jcop ? 0 : ST_SPI_PRIO_END));
	else if (!jcop)
		pn8xt_signal(power, ST_SPI_PRIO_END);
	power->spi_enabled = false;

	if (power->scheme == PN80T_EXT_PMU_SCM)
		return;

	if (power->secure_timer_active) {
		usleep_range(25000, 30000);
	} else if (!wired) {
		gpiod_set_value_cansleep(power->ese_enable, 0);
		usleep_range(2500, 3000);
		trigger_onoff(power, ST_SPI_SVDD_SY_END);
	}
	if (!power->nfc_enabled && !power->secure_timer_active)
		pn8xt_set_ven(power, 0);
}

static int pn8xt_ese_power_off(struct pn8xt_power *power, bool notify)
{
	bool legacy = power->scheme == PN80T_LEGACY_PWR_SCM;
	bool jcop = power->state & ST_JCP_DN;
	bool spi_only = legacy && !jcop && !(power->state & ST_WIRED);
	int ret;

	if (power->state & ST_SPI_PRIO) {
		pn8xt_ese_end_priority(power);
		return 0;
	}
	if (!(power->state & (ST_SPI | ST_SPI_FAILED)))
		return -EPERM;

	if (notify && !jcop) {
		if (legacy) {
			ret = trigger_onoff(power, ST_SPI_SVDD_SY_START | ST_SPI_END);
			if (ret) {
				pn8xt_update_state(power, ST_SPI_FAILED, true);
				return ret;
			}
		} else {
			pn8xt_signal(power, ST_SPI_END);
		}
	} else if (notify && legacy) {
		trigger_onoff(power, ST_SPI_SVDD_SY_START);
	}

	/* Let the eSE enter deep power-down after the final APDU. */
	if (spi_only && power->secure_timer_active)
		usleep_range(25000, 30000);
	if (legacy && (!spi_only || !power->secure_timer_active)) {
		gpiod_set_value_cansleep(power->ese_enable, 0);
		if (spi_only)
			usleep_range(2500, 3000);
		pn8xt_update_state(power, ST_SPI_FAILED | ST_SPI, false);
		if (notify)
			trigger_onoff(power, ST_SPI_SVDD_SY_END);
	}
	power->spi_enabled = false;
	if (legacy && !power->nfc_enabled && !power->secure_timer_active)
		pn8xt_set_ven(power, 0);
	return 0;
}

static int pn8xt_ese_power_on(struct pn8xt_power *power, bool notify)
{
	int ret;

	if ((power->state & (ST_SPI | ST_SPI_PRIO)) && !(power->state & ST_SPI_FAILED)) {
		if (gpiod_get_value_cansleep(power->ese_enable) > 0 &&
		    gpiod_get_value_cansleep(power->enable) > 0)
			return 0;
		return -EBUSY;
	}

	if (notify && !(power->state & ST_JCP_DN)) {
		ret = trigger_onoff(power, ST_SPI);
		if (ret) {
			pn8xt_update_state(power, ST_SPI_FAILED, true);
			return ret;
		}
	}
	power->spi_enabled = true;

	if (power->scheme == PN80T_LEGACY_PWR_SCM) {
		pn8xt_ese_boot(power);
		pn8xt_update_state(power, ST_SPI_FAILED, false);
		pn8xt_update_state(power, ST_SPI, true);
	}
	return 0;
}

static int pn8xt_ese_pwr(struct pn8xt_power *power, unsigned long arg)
{
	bool notify = !(arg & BIT(4));
	bool legacy = power->scheme == PN80T_LEGACY_PWR_SCM;

	switch (arg & GENMASK(3, 0)) {
	case P73_POWER_OFF:
		return pn8xt_ese_power_off(power, notify);
	case P73_POWER_ON:
		return pn8xt_ese_power_on(power, notify);
	case P73_POWER_RESET:
		if (!(power->state & (ST_IDLE | ST_SPI | ST_SPI_PRIO)))
			return -EBUSY;
		if (!power->spi_enabled) {
			power->spi_enabled = true;
			if (legacy && !power->nfc_enabled)
				pn8xt_set_ven(power, 1);
		}
		if (legacy && !power->secure_timer_active) {
			trigger_onoff(power, ST_SPI_SVDD_SY_START);
			gpiod_set_value_cansleep(power->ese_enable, 0);
			trigger_onoff(power, ST_SPI_SVDD_SY_END);
			usleep_range(10000, 12000);
			if (!gpiod_get_value_cansleep(power->ese_enable))
				gpiod_set_value_cansleep(power->ese_enable, 1);
			usleep_range(10000, 12000);
		}
		break;
	case P73_PRIORITY_ON:
		if (power->state & (ST_SPI | ST_SPI_PRIO))
			return -EBUSY;
		pn8xt_update_state(power, ST_SPI_PRIO, true);
		if (power->state & ST_WIRED)
			trigger_onoff(power, ST_SPI_PRIO);
		power->spi_enabled = true;
		if (legacy)
			pn8xt_ese_boot(power);
		break;
	case P73_PRIORITY_OFF:
		if (!(power->state & ST_SPI_PRIO))
			return -EBADRQC;
		pn8xt_update_state(power, ST_SPI_PRIO, false);
		pn8xt_update_state(power, ST_SPI, true);
		if (power->state & ST_WIRED)
			pn8xt_signal(power, ST_SPI_PRIO_END);
		break;
	case P73_RELEASE_ACCESS:
		pn8xt_release_ese(power);
		break;
	default:
		return -EBADRQC;
	}
	return 0;
}

static int set_jcop_download_state(struct pn8xt_power *power, unsigned long arg)
{
	switch (arg) {
	case JCP_DN_INIT:
		if (power->service_pid) {
			pn8xt_signal(power, JCP_DN_INIT);
			return 0;
		}
		fallthrough;
	case JCP_DN_START:
		if (power->state & ST_JCP_DN)
			return -EINVAL;
		pn8xt_update_state(power, ST_JCP_DN, true);
		break;
	case JCP_SPI_DN_COMP:
		pn8xt_signal(power, JCP_DWP_DN_COMP);
		fallthrough;
	case JCP_DWP_DN_COMP:
		pn8xt_update_state(power, ST_JCP_DN, false);
		break;
	default:
		return -EBADRQC;
	}
	return 0;
}

static int set_wired_access(struct pn8xt_power *power, unsigned long arg)
{
	switch (arg) {
	case 0:
		if (!(power->state & ST_WIRED))
			return -EPERM;
		pn8xt_update_state(power, ST_WIRED, false);
		break;
	case 1:
		pn8xt_update_state(power, ST_WIRED, true);
		if (power->state & ST_SPI_PRIO)
			pn8xt_signal(power, ST_SPI_PRIO);
		break;
	case 2:
	case 3:
		/* The legacy PN67T access requests are ignored by PN8xT. */
		break;
	case 4:
		pn8xt_release_ese(power);
		break;
	case 5:
		gpiod_set_value_cansleep(power->ese_enable, 1);
		break;
	case 6:
		gpiod_set_value_cansleep(power->ese_enable, 0);
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static void pn8xt_secure_work(struct work_struct *work)
{
	struct pn8xt_power *power =
		container_of(to_delayed_work(work), struct pn8xt_power, secure_work);

	if (pn8xt_acquire_ese(power, PN8XT_ESE_TIMEOUT_MS)) {
		guard(mutex)(&power->lock);
		if (!READ_ONCE(power->stopping) && power->secure_timer_active &&
		    time_after_eq(jiffies, power->secure_deadline))
			mod_delayed_work(system_wq, &power->secure_work,
					 msecs_to_jiffies(PN8XT_ESE_TIMEOUT_MS));
		return;
	}

	scoped_guard(mutex, &power->lock) {
		if (!READ_ONCE(power->stopping) && power->secure_timer_active &&
		    time_after_eq(jiffies, power->secure_deadline)) {
			pn8xt_update_state(power, ST_SECURE_MODE, false);
			if (!(power->state & (ST_SPI | ST_SPI_PRIO))) {
				gpiod_set_value_cansleep(power->ese_enable, 0);
				usleep_range(2500, 3000);
				if (!power->service_pid)
					gpiod_set_value_cansleep(power->enable, 0);
			}
			power->secure_timer_active = false;
		}
	}
	pn8xt_release_ese(power);
}

static int pn8xt_secure_timer(struct pn8xt_power *power, unsigned int timeout)
{
	unsigned long delay = msecs_to_jiffies(timeout);

	if (power->scheme != PN80T_LEGACY_PWR_SCM)
		return -EINVAL;

	power->secure_timer_active = timeout != 0;
	pn8xt_update_state(power, ST_SECURE_MODE, power->secure_timer_active);
	if (timeout) {
		power->secure_deadline = jiffies + delay;
		mod_delayed_work(system_wq, &power->secure_work, delay);
	} else {
		cancel_delayed_work(&power->secure_work);
		return -EINVAL;
	}
	return 0;
}

static int pn8xt_set_service(struct pn8xt_power *power, unsigned long arg)
{
	struct pid *pid = NULL, *old;

	if (arg) {
		if (arg != task_tgid_vnr(current))
			return -EPERM;
		pid = get_pid(task_tgid(current));
	}

	scoped_guard(spinlock, &power->ack_lock) {
		old = power->service_pid;
		power->service_pid = pid;
	}
	put_pid(old);
	return 0;
}

long pn8xt_power_ioctl(struct pn8xt_power *power, unsigned int cmd, unsigned long arg)
{
	int ret;

	if (READ_ONCE(power->stopping))
		return -ENODEV;

	switch (cmd) {
	case PN8XT_GET_ESE_ACCESS:
	case PN8XT_NQ64_IOCTL(PN8XT_GET_ESE_ACCESS):
		if (arg > UINT_MAX)
			return -EINVAL;
		return pn8xt_acquire_ese(power, arg);
	case PN8XT_REL_SVDD_WAIT:
	case PN8XT_NQ64_IOCTL(PN8XT_REL_SVDD_WAIT):
		return pn8xt_acknowledge(power, PN8XT_ACK_SVDD, arg);
	case PN8XT_REL_DWP_WAIT:
	case PN8XT_NQ64_IOCTL(PN8XT_REL_DWP_WAIT):
		return pn8xt_acknowledge(power, PN8XT_ACK_DWP, arg);
	}

	guard(mutex)(&power->lock);
	switch (cmd) {
	case PN8XT_SET_PWR:
		return pn8xt_nfc_pwr(power, arg);
	case PN8XT_SET_SPI_PWR:
		ret = pn8xt_ese_pwr(power, arg);
		WRITE_ONCE(power->dwp_done, power->dwp_seq);
		wake_up(&power->dwp_wait);
		return ret;
	case PN8XT_GET_PWR_STATUS:
		return put_user(power->state, (__u32 __user *)arg);
	case PN8XT_SET_WIRED_ACCESS:
		ret = set_wired_access(power, arg);
		WRITE_ONCE(power->dwp_done, power->dwp_seq);
		wake_up(&power->dwp_wait);
		return ret;
	case PN8XT_SET_NFC_SERVICE_PID:
	case PN8XT_NQ64_IOCTL(PN8XT_SET_NFC_SERVICE_PID):
		return pn8xt_set_service(power, arg);
	case PN8XT_SET_POWER_SCM:
	case PN8XT_NQ64_IOCTL(PN8XT_SET_POWER_SCM):
		if (arg != PN80T_LEGACY_PWR_SCM && arg != PN80T_EXT_PMU_SCM)
			return -EINVAL;
		power->scheme = arg;
		return 0;
	case PN8XT_SET_DN_STATUS:
	case PN8XT_NQ64_IOCTL(PN8XT_SET_DN_STATUS):
		return set_jcop_download_state(power, arg);
	case PN8XT_SECURE_TIMER_SESSION:
		if (arg > UINT_MAX)
			return -EINVAL;
		return pn8xt_secure_timer(power, arg);
	default:
		return -ENOTTY;
	}
}

bool pn8xt_nfc_powered(const struct pn8xt_power *power)
{
	return READ_ONCE(power->nfc_enabled);
}

struct pn8xt_power *pn8xt_power_create(struct gpio_desc *enable, struct gpio_desc *download,
				       struct gpio_desc *ese_enable)
{
	struct pn8xt_power *power;

	power = kzalloc_obj(*power);
	if (!power)
		return ERR_PTR(-ENOMEM);

	power->enable = enable;
	power->download = download;
	power->ese_enable = ese_enable;
	power->state = ST_IDLE;
	power->scheme = PN80T_LEGACY_PWR_SCM;
	mutex_init(&power->lock);
	init_waitqueue_head(&power->ese_wait);
	init_waitqueue_head(&power->dwp_wait);
	spin_lock_init(&power->ack_lock);
	init_completion(&power->ack);
	INIT_DELAYED_WORK(&power->secure_work, pn8xt_secure_work);
	return power;
}

void pn8xt_power_stop(struct pn8xt_power *power)
{
	scoped_guard(spinlock, &power->ack_lock) {
		WRITE_ONCE(power->stopping, true);
		complete_all(&power->ack);
	}
	wake_up_all(&power->ese_wait);
	wake_up_all(&power->dwp_wait);
}

void pn8xt_power_destroy(struct pn8xt_power *power)
{
	scoped_guard(mutex, &power->lock)
		power->secure_timer_active = false;
	cancel_delayed_work_sync(&power->secure_work);
	put_pid(power->service_pid);
	gpiod_set_value_cansleep(power->ese_enable, 0);
	gpiod_set_value_cansleep(power->download, 0);
	gpiod_set_value_cansleep(power->enable, 0);
	kfree(power);
}
