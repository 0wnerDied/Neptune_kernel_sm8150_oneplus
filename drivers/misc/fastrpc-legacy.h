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
#define FASTRPC_LEGACY_COMPAT_IOCTL_INIT	_IOWR('R', 6, struct fastrpc_compat_init)
#define FASTRPC_LEGACY_COMPAT_IOCTL_INIT_ATTRS _IOWR('R', 10, struct fastrpc_compat_init_attrs)

#define FASTRPC_LEGACY_MODE_SESSION	4
#define FASTRPC_LEGACY_SESSION_BIT	BIT(30)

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

#endif /* _FASTRPC_LEGACY_H */
