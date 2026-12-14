/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * Copyright (C) 2011 Google, Inc.
 */

#ifndef _UAPI_LINUX_ION_H
#define _UAPI_LINUX_ION_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define ION_HEAP_TYPE_SYSTEM	0
#define ION_HEAP_TYPE_DMA	4
#define ION_HEAP_TYPE_SYSTEM_SECURE	7
#define ION_HEAP_TYPE_HYP_CMA	8
#define ION_HEAP_TYPE_SECURE_CARVEOUT	9

#define ION_SECURE_HEAP_ID		9
#define ION_SECURE_DISPLAY_HEAP_ID	10
#define ION_SECURE_CARVEOUT_HEAP_ID	14

#define ION_FLAG_CACHED		1
#define ION_FLAG_POOL_FORCE_ALLOC	(1U << 16)
#define ION_FLAG_CP_BITSTREAM		(1U << 18)
#define ION_FLAG_CP_PIXEL		(1U << 19)
#define ION_FLAG_CP_NON_PIXEL		(1U << 20)
#define ION_FLAG_CP_SEC_DISPLAY		(1U << 25)
#define ION_FLAG_ALLOW_NON_CONTIG	(1U << 28)
#define ION_FLAG_CP_CDSP		(1U << 29)
#define ION_FLAG_SECURE			(1U << 31)

#define MAX_HEAP_NAME		32

struct ion_allocation_data {
	__u64 len;
	__u32 heap_id_mask;
	__u32 flags;
	__u32 fd;
	__u32 unused;
};

struct ion_heap_data {
	char name[MAX_HEAP_NAME];
	__u32 type;
	__u32 heap_id;
	__u32 reserved0;
	__u32 reserved1;
	__u32 reserved2;
};

struct ion_heap_query {
	__u32 cnt;
	__u32 reserved0;
	__u64 heaps;
	__u32 reserved1;
	__u32 reserved2;
};

#define ION_IOC_MAGIC		'I'
#define ION_IOC_ALLOC		_IOWR(ION_IOC_MAGIC, 0, struct ion_allocation_data)
#define ION_IOC_HEAP_QUERY	_IOWR(ION_IOC_MAGIC, 8, struct ion_heap_query)

#endif
