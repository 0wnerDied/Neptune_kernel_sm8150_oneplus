/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_QSEECOM_H
#define _UAPI_LINUX_QSEECOM_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define QSEECOM_IOC_MAGIC	0x97
#define QSEECOM_MAX_APP_NAME	64

struct qseecom_load_query {
	char app_name[QSEECOM_MAX_APP_NAME];
	__u32 app_id;
	__u32 app_arch;
};

struct qseecom_set_mem {
	__s32 ifd_data_fd;
	__kernel_ulong_t virt_sb_base;
	__u32 sb_len;
};

#define QSEECOM_IOCTL_SET_MEM_PARAM_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 8, struct qseecom_set_mem)
#define QSEECOM_IOCTL_UNLOAD_APP_REQ \
	_IO(QSEECOM_IOC_MAGIC, 9)
#define QSEECOM_IOCTL_GET_QSEOS_VERSION_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 10, __u32)
#define QSEECOM_IOCTL_APP_LOADED_QUERY_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 15, struct qseecom_load_query)

#endif /* _UAPI_LINUX_QSEECOM_H */
