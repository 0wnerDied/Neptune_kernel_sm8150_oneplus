/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_ONEPLUS_PARAM_RW_H
#define _LINUX_ONEPLUS_PARAM_RW_H

#include <linux/types.h>

#define ONEPLUS_PARAM_SID_LENGTH	1024

enum oneplus_param_sid {
	PARAM_SID_PRODUCT = 0,
	PARAM_SID_CONFIG,
	PARAM_SID_LCD,
	PARAM_SID_TP,
	PARAM_SID_TP_KPD,
	PARAM_SID_CAMERA,
	PARAM_SID_SENSORS,
	PARAM_SID_BATTERY,
	PARAM_SID_RTC,
	PARAM_SID_CRASH_RECORD,
	PARAM_SID_SALEINFO,
	PARAM_SID_MISC,
	PARAM_SID_DOWNLOAD,
	PARAM_SID_PHONE_HISTORY,
	NUM_PARAM_PLAINTEXT_SEGMENT,
};

#if IS_ENABLED(CONFIG_ONEPLUS_PARAM)
int get_param_by_index_and_offset(u32 sid_index, u32 offset, void *buf,
				  int length);
int set_param_by_index_and_offset(u32 sid_index, u32 offset, const void *buf,
				  int length);
#else
static inline int get_param_by_index_and_offset(u32 sid_index, u32 offset,
						void *buf, int length)
{
	return -EOPNOTSUPP;
}

static inline int set_param_by_index_and_offset(u32 sid_index, u32 offset,
						const void *buf, int length)
{
	return -EOPNOTSUPP;
}
#endif

#endif /* _LINUX_ONEPLUS_PARAM_RW_H */
