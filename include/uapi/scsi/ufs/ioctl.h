/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef _UAPI_SCSI_UFS_IOCTL_H
#define _UAPI_SCSI_UFS_IOCTL_H

#include <linux/types.h>

#define UFS_IOCTL_QUERY		0x5388

/**
 * struct ufs_ioctl_query_data - Qualcomm UFS query
 * @opcode: query operation
 * @idn: descriptor or attribute identifier
 * @reserved: padding byte
 * @buf_size: buffer capacity, updated to the returned descriptor length
 * @buffer: descriptor bytes or native-endian attribute value
 */
struct ufs_ioctl_query_data {
	__u32 opcode;
	__u8 idn;
	__u8 reserved;
	__u16 buf_size;
	__u8 buffer[];
};

#endif /* _UAPI_SCSI_UFS_IOCTL_H */
