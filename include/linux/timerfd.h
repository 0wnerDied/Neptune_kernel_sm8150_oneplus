/* SPDX-License-Identifier: GPL-2.0 */
/*
 *  include/linux/timerfd.h
 *
 *  Copyright (C) 2007  Davide Libenzi <davidel@xmailserver.org>
 *
 */

#ifndef _LINUX_TIMERFD_H
#define _LINUX_TIMERFD_H

#include <uapi/linux/timerfd.h>

#define TFD_SHARED_FCNTL_FLAGS (TFD_CLOEXEC | TFD_NONBLOCK)
/* Flags for timerfd_create.  */
#define TFD_CREATE_FLAGS TFD_SHARED_FCNTL_FLAGS
/* Flags for timerfd_settime.  */
#define TFD_SETTIME_FLAGS (TFD_TIMER_ABSTIME | TFD_TIMER_CANCEL_ON_SET)

struct alarm;
struct file;

#ifdef CONFIG_TIMERFD
bool timerfd_alarm_owner_frozen(const struct alarm *alarm);
bool timerfd_is_nonwakeup_freezing(struct file *file);
#else
static inline bool timerfd_alarm_owner_frozen(const struct alarm *alarm)
{
	return false;
}

static inline bool timerfd_is_nonwakeup_freezing(struct file *file)
{
	return false;
}
#endif

#endif /* _LINUX_TIMERFD_H */
