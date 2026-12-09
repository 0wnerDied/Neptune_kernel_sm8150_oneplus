/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_QSEECOM_H
#define _UAPI_LINUX_QSEECOM_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define QSEECOM_IOC_MAGIC	0x97
#define QSEECOM_MAX_APP_NAME	64
#define QSEECOM_MAX_ION_FD	4

struct qseecom_load_query {
	char app_name[QSEECOM_MAX_APP_NAME];
	__u32 app_id;
	__u32 app_arch;
};

struct qseecom_load_img {
	__u32 mdt_len;
	__u32 img_len;
	__s32 ifd_data_fd;
	char img_name[QSEECOM_MAX_APP_NAME];
	__u32 app_arch;
	__u32 app_id;
};

struct qseecom_set_mem {
	__s32 ifd_data_fd;
	__kernel_ulong_t virt_sb_base;
	__u32 sb_len;
};

struct qseecom_register_listener {
	__u32 listener_id;
	__s32 ifd_data_fd;
	__kernel_ulong_t virt_sb_base;
	__u32 sb_size;
};

struct qseecom_send_cmd {
	__kernel_ulong_t cmd_req_buf;
	__u32 cmd_req_len;
	__kernel_ulong_t resp_buf;
	__u32 resp_len;
};

struct qseecom_ion_fd_info {
	__s32 fd;
	__u32 cmd_buf_offset;
};

struct qseecom_send_modfd_cmd {
	__kernel_ulong_t cmd_req_buf;
	__u32 cmd_req_len;
	__kernel_ulong_t resp_buf;
	__u32 resp_len;
	struct qseecom_ion_fd_info ifd_data[QSEECOM_MAX_ION_FD];
};

struct qseecom_send_modfd_listener_resp {
	__kernel_ulong_t resp_buf_ptr;
	__u32 resp_len;
	struct qseecom_ion_fd_info ifd_data[QSEECOM_MAX_ION_FD];
};

#define QSEECOM_IOCTL_REGISTER_LISTENER_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 1, struct qseecom_register_listener)
#define QSEECOM_IOCTL_UNREGISTER_LISTENER_REQ \
	_IO(QSEECOM_IOC_MAGIC, 2)
#define QSEECOM_IOCTL_SEND_CMD_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 3, struct qseecom_send_cmd)
#define QSEECOM_IOCTL_SEND_MODFD_CMD_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 4, struct qseecom_send_modfd_cmd)
#define QSEECOM_IOCTL_RECEIVE_REQ \
	_IO(QSEECOM_IOC_MAGIC, 5)
#define QSEECOM_IOCTL_SEND_RESP_REQ \
	_IO(QSEECOM_IOC_MAGIC, 6)
#define QSEECOM_IOCTL_LOAD_APP_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 7, struct qseecom_load_img)
#define QSEECOM_IOCTL_SET_MEM_PARAM_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 8, struct qseecom_set_mem)
#define QSEECOM_IOCTL_UNLOAD_APP_REQ \
	_IO(QSEECOM_IOC_MAGIC, 9)
#define QSEECOM_IOCTL_GET_QSEOS_VERSION_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 10, __u32)
#define QSEECOM_IOCTL_PERF_ENABLE_REQ \
	_IO(QSEECOM_IOC_MAGIC, 11)
#define QSEECOM_IOCTL_PERF_DISABLE_REQ \
	_IO(QSEECOM_IOC_MAGIC, 12)
#define QSEECOM_IOCTL_APP_LOADED_QUERY_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 15, struct qseecom_load_query)
#define QSEECOM_IOCTL_SEND_MODFD_RESP \
	_IOWR(QSEECOM_IOC_MAGIC, 21, struct qseecom_send_modfd_listener_resp)
#define QSEECOM_IOCTL_SET_BUS_SCALING_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 23, int)
#define QSEECOM_IOCTL_SEND_MODFD_CMD_64_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 35, struct qseecom_send_modfd_cmd)
#define QSEECOM_IOCTL_SEND_MODFD_RESP_64 \
	_IOWR(QSEECOM_IOC_MAGIC, 36, struct qseecom_send_modfd_listener_resp)

#endif /* _UAPI_LINUX_QSEECOM_H */
