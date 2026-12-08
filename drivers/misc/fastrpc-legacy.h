/* SPDX-License-Identifier: GPL-2.0 */

#ifndef _FASTRPC_LEGACY_H
#define _FASTRPC_LEGACY_H

#include <linux/bits.h>
#include <linux/ioctl.h>
#include <linux/types.h>

#define FASTRPC_LEGACY_IOCTL_SETMODE	_IOWR('R', 5, u32)
#define FASTRPC_LEGACY_IOCTL_INIT	_IOWR('R', 6, struct fastrpc_legacy_init)
#define FASTRPC_LEGACY_IOCTL_GETINFO	_IOWR('R', 8, u32)
#define FASTRPC_LEGACY_IOCTL_INIT_ATTRS	_IOWR('R', 10, struct fastrpc_legacy_init_attrs)
#define FASTRPC_LEGACY_IOCTL_CONTROL	_IOWR('R', 12, struct fastrpc_legacy_control)
#define FASTRPC_LEGACY_COMPAT_IOCTL_INIT	_IOWR('R', 6, struct fastrpc_compat_init)
#define FASTRPC_LEGACY_COMPAT_IOCTL_INIT_ATTRS _IOWR('R', 10, struct fastrpc_compat_init_attrs)

#define FASTRPC_LEGACY_INVOKE		1
#define FASTRPC_LEGACY_INVOKE_FD		4
#define FASTRPC_LEGACY_INVOKE_ATTRS	7
#define FASTRPC_LEGACY_INVOKE_CRC	11

#define FASTRPC_LEGACY_ATTR_NOVA	BIT(0)
#define FASTRPC_LEGACY_ATTR_NON_COHERENT	BIT(1)
#define FASTRPC_LEGACY_ATTR_COHERENT	BIT(2)

#define FASTRPC_LEGACY_MODE_PARALLEL	0
#define FASTRPC_LEGACY_MODE_SERIAL	1
#define FASTRPC_LEGACY_MODE_SESSION	4
#define FASTRPC_LEGACY_SESSION_BIT	BIT(30)
#define FASTRPC_LEGACY_CONTROL_KALLOC	3

enum fastrpc_legacy_init_flags {
	FASTRPC_LEGACY_INIT_ATTACH,
	FASTRPC_LEGACY_INIT_CREATE,
	FASTRPC_LEGACY_INIT_CREATE_STATIC,
	FASTRPC_LEGACY_INIT_ATTACH_SENSORS,
};

struct fastrpc_legacy_init {
	u32 flags;
	unsigned long file;
	u32 filelen;
	s32 filefd;
	unsigned long mem;
	u32 memlen;
	s32 memfd;
};

struct fastrpc_legacy_init_attrs {
	struct fastrpc_legacy_init init;
	u32 attrs;
	u32 siglen;
};

struct fastrpc_compat_init {
	u32 flags;
	u32 file;
	u32 filelen;
	s32 filefd;
	u32 mem;
	u32 memlen;
	s32 memfd;
};

struct fastrpc_compat_init_attrs {
	struct fastrpc_compat_init init;
	u32 attrs;
	u32 siglen;
};

struct fastrpc_legacy_control {
	u32 request;
	u32 value[2];
};

struct fastrpc_legacy_invoke {
	u32 handle;
	u32 sc;
	unsigned long args;
	unsigned long fds;
	unsigned long attrs;
	unsigned long crc;
};

struct fastrpc_compat_invoke {
	u32 handle;
	u32 sc;
	u32 args;
	u32 fds;
	u32 attrs;
	u32 crc;
};

struct fastrpc_legacy_arg {
	unsigned long ptr;
	unsigned long length;
};

struct fastrpc_compat_arg {
	u32 ptr;
	u32 length;
};

#endif /* _FASTRPC_LEGACY_H */
