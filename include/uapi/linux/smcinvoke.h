/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef _UAPI_SMCINVOKE_H_
#define _UAPI_SMCINVOKE_H_

#include <linux/ioctl.h>
#include <linux/types.h>

#define SMCINVOKE_USERSPACE_OBJ_NULL	(-1)

struct smcinvoke_buf {
	__u64 addr;
	__u64 size;
};

struct smcinvoke_obj {
	__s64 fd;
	__s32 cb_server_fd;
	__s32 reserved;
};

union smcinvoke_arg {
	struct smcinvoke_buf b;
	struct smcinvoke_obj o;
};

/*
 * struct smcinvoke_cmd_req - request sent to TrustZone
 * @op: operation to be performed
 * @counts: packed count of input/output buffers and objects
 * @result: result of invoke operation
 * @argsize: size of each argument entry
 * @args: userspace pointer to array of union smcinvoke_arg
 */
struct smcinvoke_cmd_req {
	__u32 op;
	__u32 counts;
	__s32 result;
	__u32 argsize;
	__u64 args;
};

/*
 * struct smcinvoke_accept - callback request/response exchange with TrustZone
 * @has_resp: IN: whether this ioctl carries a response to a previous txn
 * @txn_id: IN/OUT: transaction identifier
 * @result: IN: outcome of callback operation
 * @cbobj_id: OUT: callback object targeted by operation
 * @op: OUT: operation to be performed on callback object
 * @counts: OUT: packed count of arguments in buf_addr
 * @reserved: IN/OUT: reserved, should be 0
 * @argsize: IN/OUT: size of each argument entry
 * @buf_len: IN: length of userspace buffer at buf_addr
 * @buf_addr: IN: userspace buffer holding marshaled arguments
 */
struct smcinvoke_accept {
	__u32 has_resp;
	__u32 txn_id;
	__s32 result;
	__s32 cbobj_id;
	__u32 op;
	__u32 counts;
	__s32 reserved;
	__u32 argsize;
	__u64 buf_len;
	__u64 buf_addr;
};

/*
 * struct smcinvoke_server - callback server registration parameters
 * @cb_buf_size: IN: max buffer size for callback objects served by this server
 */
struct smcinvoke_server {
	__u32 cb_buf_size;
};

#define SMCINVOKE_IOC_MAGIC		0x98

#define SMCINVOKE_IOCTL_INVOKE_REQ \
	_IOWR(SMCINVOKE_IOC_MAGIC, 1, struct smcinvoke_cmd_req)

#define SMCINVOKE_IOCTL_ACCEPT_REQ \
	_IOWR(SMCINVOKE_IOC_MAGIC, 2, struct smcinvoke_accept)

#define SMCINVOKE_IOCTL_SERVER_REQ \
	_IOWR(SMCINVOKE_IOC_MAGIC, 3, struct smcinvoke_server)

#define SMCINVOKE_IOCTL_ACK_LOCAL_OBJ \
	_IOWR(SMCINVOKE_IOC_MAGIC, 4, __s32)

#endif /* _UAPI_SMCINVOKE_H_ */
