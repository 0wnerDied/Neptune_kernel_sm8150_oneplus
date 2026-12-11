// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm Mink SMC Invoke driver
 *
 * Copyright (c) 2016-2020, The Linux Foundation. All rights reserved.
 * Copyright (c) 2022 Qualcomm Innovation Center, Inc. All rights reserved.
 */

#define pr_fmt(fmt) "smcinvoke: %s: " fmt, __func__

#include <linux/anon_inodes.h>
#include <linux/cdev.h>
#include <linux/device.h>
#include <linux/dma-buf.h>
#include <linux/dma-buf/qcom_secure_buffer.h>
#include <linux/dma-heap.h>
#include <linux/dma-mapping.h>
#include <linux/file.h>
#include <linux/firmware/qcom/qcom_qseecom.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/fs.h>
#include <linux/hashtable.h>
#include <linux/kernel.h>
#include <linux/kref.h>
#include <linux/list.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/scatterlist.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/types.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <uapi/linux/smcinvoke.h>

#include "smcinvoke_object.h"

#define SMCINVOKE_DEV				"smcinvoke"
#define SMCINVOKE_TZ_ROOT_OBJ			1
#define SMCINVOKE_TZ_OBJ_NULL			0
#define SMCINVOKE_TZ_MIN_BUF_SIZE		4096
#define SMCINVOKE_TZ_MAX_BUF_SIZE		SZ_16M
#define SMCINVOKE_ARGS_ALIGN_SIZE		(sizeof(u64))
#define SMCINVOKE_NEXT_AVAILABLE_TXN		0
#define SMCINVOKE_REQ_PLACED			1
#define SMCINVOKE_REQ_PROCESSING		2
#define SMCINVOKE_REQ_PROCESSED			3
#define SMCINVOKE_OBJ_TYPE_TZ_OBJ		0
#define SMCINVOKE_OBJ_TYPE_SERVER		1
#define SMCINVOKE_MEM_MAP_OBJ			0
#define SMCINVOKE_MEM_RGN_OBJ			1
#define SMCINVOKE_MEM_PERM_RW			6

/* TZ defined status values returned in SMC result[0] */
#define SMCINVOKE_RESULT_SUCCESS		0
#define SMCINVOKE_RESULT_INCOMPLETE		1
#define SMCINVOKE_RESULT_BLOCKED_ON_LISTENER	2
#define SMCINVOKE_RESULT_INBOUND_REQ_NEEDED	3

/*
 * State when server FD has been closed but TZ still holds references to
 * callback objects served by this server.
 */
#define SMCINVOKE_SERVER_STATE_DEFUNCT		1

/* Verify binary UAPI compatibility with libminkdescriptor.so */
static_assert(sizeof(union smcinvoke_arg) == 16);
static_assert(SMCINVOKE_IOCTL_INVOKE_REQ == 0xc0189801U);
static_assert(SMCINVOKE_IOCTL_ACCEPT_REQ == 0xc0309802U);
static_assert(SMCINVOKE_IOCTL_SERVER_REQ == 0xc0049803U);
static_assert(SMCINVOKE_IOCTL_ACK_LOCAL_OBJ == 0xc0049804U);

#define FOR_ARGS(ndxvar, counts, section) \
	for (ndxvar = OBJECT_COUNTS_INDEX_##section(counts); \
	     ndxvar < (OBJECT_COUNTS_INDEX_##section(counts) + \
		       OBJECT_COUNTS_NUM_##section(counts)); \
	     ++ndxvar)

#define TZCB_BUF_OFFSET(tzcb_req) \
	(sizeof((tzcb_req)->result) + \
	 sizeof(struct smcinvoke_msg_hdr) + \
	 sizeof(union smcinvoke_tz_args) * \
		OBJECT_COUNTS_TOTAL((tzcb_req)->hdr.counts))

/*
 * >= 0 uhandle : either remote obj or mem obj, decided by f_op
 * <  0 uhandle : either Obj NULL or CBObj
 *   -1 : OBJ NULL
 *  < -1 : CBObj
 */
#define UHANDLE_IS_FD(h)			((h) >= 0)
#define UHANDLE_IS_NULL(h)			((h) == SMCINVOKE_USERSPACE_OBJ_NULL)
#define UHANDLE_IS_CB_OBJ(h)			((h) < SMCINVOKE_USERSPACE_OBJ_NULL)
#define UHANDLE_NULL				(SMCINVOKE_USERSPACE_OBJ_NULL)
#define UHANDLE_GET_CB_OBJ(h)			(-2 - (h))
#define UHANDLE_MAKE_CB_OBJ(o)			(-2 - (o))
#define UHANDLE_GET_FD(h)			(h)

/*
 * +ve tzhandle : remote object owned by TZ
 * -ve tzhandle : local object owned by Linux
 * ----------------------------------------------------
 * | 1 (1 bit) | Obj Id (15 bits) | srvr id (16 bits) |
 * ----------------------------------------------------
 * server id 0     : Kernel Obj
 * server id 1     : Memory region Obj
 * server id 2     : Memory map Obj
 * server id 3-15  : Reserved
 * server id 16+   : Callback Objs
 */
#define KRNL_SRVR_ID				0
#define MEM_RGN_SRVR_ID				1
#define MEM_MAP_SRVR_ID				2
#define CBOBJ_SERVER_ID_START			0x10
#define CBOBJ_SERVER_ID_END			((1U << 16) - 1)
#define MAX_LOCAL_OBJ_ID			((1U << 15) - 1)

#define TZHANDLE_GET_SERVER(h)			((u16)((u32)(h) & 0xFFFFU))
#define TZHANDLE_GET_OBJID(h)			((u16)(((u32)(h) >> 16) & 0x7FFFU))
#define TZHANDLE_MAKE_LOCAL(s, o) \
	((s32)(((0x8000U | ((u32)(o) & 0x7FFFU)) << 16) | ((u32)(s) & 0xFFFFU)))

#define TZHANDLE_IS_NULL(h)			((h) == SMCINVOKE_TZ_OBJ_NULL)
#define TZHANDLE_IS_LOCAL(h)			(((u32)(h)) & 0x80000000U)
#define TZHANDLE_IS_REMOTE(h)			(!TZHANDLE_IS_NULL(h) && !TZHANDLE_IS_LOCAL(h))

#define TZHANDLE_IS_KERNEL_OBJ(h) \
	(TZHANDLE_IS_LOCAL(h) && TZHANDLE_GET_SERVER(h) == KRNL_SRVR_ID)
#define TZHANDLE_IS_MEM_RGN_OBJ(h) \
	(TZHANDLE_IS_LOCAL(h) && TZHANDLE_GET_SERVER(h) == MEM_RGN_SRVR_ID)
#define TZHANDLE_IS_MEM_MAP_OBJ(h) \
	(TZHANDLE_IS_LOCAL(h) && TZHANDLE_GET_SERVER(h) == MEM_MAP_SRVR_ID)
#define TZHANDLE_IS_MEM_OBJ(h) \
	(TZHANDLE_IS_MEM_RGN_OBJ(h) || TZHANDLE_IS_MEM_MAP_OBJ(h))
#define TZHANDLE_IS_CB_OBJ(h) \
	(TZHANDLE_IS_LOCAL(h) && TZHANDLE_GET_SERVER(h) >= CBOBJ_SERVER_ID_START)

#define FILE_IS_REMOTE_OBJ(f)			((f)->f_op && (f)->f_op == &g_smcinvoke_fops)

static DEFINE_MUTEX(g_smcinvoke_lock);
#define NO_LOCK					false
#define TAKE_LOCK				true
#define MUTEX_LOCK(x)				do { if (x) mutex_lock(&g_smcinvoke_lock); } while (0)
#define MUTEX_UNLOCK(x)				do { if (x) mutex_unlock(&g_smcinvoke_lock); } while (0)

static DEFINE_HASHTABLE(g_cb_servers, 8);
static LIST_HEAD(g_mem_objs);
static u16 g_last_cb_server_id = CBOBJ_SERVER_ID_START;
static u16 g_last_mem_rgn_id;
static u16 g_last_mem_map_obj_id;
static size_t g_max_cb_buf_size = SMCINVOKE_TZ_MIN_BUF_SIZE;
static unsigned int cb_reqs_inflight;

static long smcinvoke_ioctl(struct file *filp, unsigned int cmd,
			    unsigned long arg);
static int smcinvoke_open(struct inode *nodp, struct file *filp);
static int smcinvoke_release(struct inode *nodp, struct file *filp);
static int release_cb_server(u16 server_id);

static const struct file_operations g_smcinvoke_fops = {
	.owner		= THIS_MODULE,
	.unlocked_ioctl	= smcinvoke_ioctl,
	.compat_ioctl	= compat_ptr_ioctl,
	.open		= smcinvoke_open,
	.release	= smcinvoke_release,
};

static dev_t smcinvoke_device_no;
static struct cdev smcinvoke_cdev;
static struct class *driver_class;
static struct device *class_dev;
static struct platform_device *smcinvoke_pdev;

struct smcinvoke_buf_hdr {
	u32 offset;
	u32 size;
};

union smcinvoke_tz_args {
	struct smcinvoke_buf_hdr b;
	s32 handle;
};

struct smcinvoke_msg_hdr {
	u32 tzhandle;
	u32 op;
	u32 counts;
};

/* Inbound requests from TZ */
struct smcinvoke_tzcb_req {
	s32 result;
	struct smcinvoke_msg_hdr hdr;
	union smcinvoke_tz_args args[];
};

struct smcinvoke_file_data {
	u32 context_type;
	union {
		u32 tzhandle;
		u16 server_id;
	};
};

struct smcinvoke_piggyback_msg {
	u32 version;
	u32 op;
	u32 counts;
	s32 objs[];
};

/* Data structure holding a callback transaction coming from TZ */
struct smcinvoke_cb_txn {
	u32 txn_id;
	s32 state;
	struct smcinvoke_tzcb_req *cb_req;
	size_t cb_req_bytes;
	struct file **filp_to_release;
	struct hlist_node hash;
	struct kref ref_cnt;
};

struct smcinvoke_server_info {
	u16 server_id;
	u16 state;
	u32 txn_id;
	struct kref ref_cnt;
	wait_queue_head_t req_wait_q;
	wait_queue_head_t rsp_wait_q;
	size_t cb_buf_size;
	DECLARE_HASHTABLE(reqs_table, 4);
	DECLARE_HASHTABLE(responses_table, 4);
	struct hlist_node hash;
	struct list_head pending_cbobjs;
};

struct smcinvoke_cbobj {
	u16 cbobj_id;
	struct kref ref_cnt;
	struct smcinvoke_server_info *server;
	struct list_head list;
};

/*
 * Two objects are tracked per DMA-BUF: one for the memory region object and
 * one for the mapped memory object once mapped. TZ can release either
 * independently of the other.
 */
struct smcinvoke_mem_obj {
	u16 mem_region_id;
	u16 mem_map_obj_id;
	struct dma_buf *dma_buf;
	struct dma_buf_attachment *buf_attach;
	struct sg_table *sgt;
	struct kref mem_regn_ref_cnt;
	struct kref mem_map_obj_ref_cnt;
	u64 p_addr;
	size_t p_addr_len;
	struct list_head list;
};

static void destroy_cb_server(struct kref *kref)
{
	struct smcinvoke_server_info *server = container_of(kref,
					struct smcinvoke_server_info, ref_cnt);

	if (hash_hashed(&server->hash))
		hash_del(&server->hash);
	kfree(server);
}

static struct smcinvoke_server_info *find_cb_server_locked(u16 server_id)
{
	struct smcinvoke_server_info *data = NULL;

	hash_for_each_possible(g_cb_servers, data, hash, server_id) {
		if (data->server_id == server_id)
			return data;
	}
	return NULL;
}

static struct smcinvoke_server_info *get_cb_server_locked(u16 server_id)
{
	struct smcinvoke_server_info *server = find_cb_server_locked(server_id);

	if (server)
		kref_get(&server->ref_cnt);

	return server;
}

static u16 next_cb_server_id_locked(void)
{
	do {
		if (g_last_cb_server_id >= CBOBJ_SERVER_ID_END)
			g_last_cb_server_id = CBOBJ_SERVER_ID_START;
		else
			g_last_cb_server_id++;
	} while (find_cb_server_locked(g_last_cb_server_id));

	return g_last_cb_server_id;
}

static inline void release_filp(struct file **filp_to_release, size_t arr_len)
{
	size_t i;

	for (i = 0; i < arr_len; i++) {
		if (filp_to_release[i]) {
			fput(filp_to_release[i]);
			filp_to_release[i] = NULL;
		}
	}
}

static struct smcinvoke_mem_obj *find_mem_obj_locked(u16 mem_obj_id,
						     bool is_mem_rgn_obj)
{
	struct smcinvoke_mem_obj *mem_obj;

	if (list_empty(&g_mem_objs))
		return NULL;

	list_for_each_entry(mem_obj, &g_mem_objs, list) {
		if ((is_mem_rgn_obj && mem_obj->mem_region_id == mem_obj_id) ||
		    (!is_mem_rgn_obj && mem_obj->mem_map_obj_id == mem_obj_id))
			return mem_obj;
	}
	return NULL;
}

static u16 next_mem_region_obj_id_locked(void)
{
	do {
		if (g_last_mem_rgn_id >= MAX_LOCAL_OBJ_ID)
			g_last_mem_rgn_id = 1;
		else
			g_last_mem_rgn_id++;
	} while (find_mem_obj_locked(g_last_mem_rgn_id, SMCINVOKE_MEM_RGN_OBJ));

	return g_last_mem_rgn_id;
}

static u16 next_mem_map_obj_id_locked(void)
{
	do {
		if (g_last_mem_map_obj_id >= MAX_LOCAL_OBJ_ID)
			g_last_mem_map_obj_id = 1;
		else
			g_last_mem_map_obj_id++;
	} while (find_mem_obj_locked(g_last_mem_map_obj_id,
				     SMCINVOKE_MEM_MAP_OBJ));

	return g_last_mem_map_obj_id;
}

static inline void free_mem_obj_locked(struct smcinvoke_mem_obj *mem_obj)
{
	list_del(&mem_obj->list);
	dma_buf_put(mem_obj->dma_buf);
	kfree(mem_obj);
}

static void del_mem_regn_obj_locked(struct kref *kref)
{
	struct smcinvoke_mem_obj *mem_obj = container_of(kref,
			struct smcinvoke_mem_obj, mem_regn_ref_cnt);

	if (kref_read(&mem_obj->mem_map_obj_ref_cnt) == 0)
		free_mem_obj_locked(mem_obj);
}

static void del_mem_map_obj_locked(struct kref *kref)
{
	struct smcinvoke_mem_obj *mem_obj = container_of(kref,
			struct smcinvoke_mem_obj, mem_map_obj_ref_cnt);

	mem_obj->p_addr_len = 0;
	mem_obj->p_addr = 0;
	if (mem_obj->sgt) {
		dma_buf_unmap_attachment_unlocked(mem_obj->buf_attach,
						  mem_obj->sgt,
						  DMA_BIDIRECTIONAL);
		mem_obj->sgt = NULL;
	}
	if (mem_obj->buf_attach) {
		dma_buf_detach(mem_obj->dma_buf, mem_obj->buf_attach);
		mem_obj->buf_attach = NULL;
	}

	if (kref_read(&mem_obj->mem_regn_ref_cnt) == 0)
		free_mem_obj_locked(mem_obj);
}

static int release_mem_obj_locked(s32 tzhandle)
{
	bool is_mem_regn_obj = TZHANDLE_IS_MEM_RGN_OBJ(tzhandle);
	struct smcinvoke_mem_obj *mem_obj = find_mem_obj_locked(
			TZHANDLE_GET_OBJID(tzhandle), is_mem_regn_obj);

	if (!mem_obj) {
		pr_err("memory object not found\n");
		return OBJECT_ERROR_BADOBJ;
	}

	if (is_mem_regn_obj)
		kref_put(&mem_obj->mem_regn_ref_cnt, del_mem_regn_obj_locked);
	else
		kref_put(&mem_obj->mem_map_obj_ref_cnt, del_mem_map_obj_locked);

	return OBJECT_OK;
}

static void free_pending_cbobj_locked(struct kref *kref)
{
	struct smcinvoke_server_info *server;
	struct smcinvoke_cbobj *obj = container_of(kref,
					struct smcinvoke_cbobj, ref_cnt);

	list_del(&obj->list);
	server = obj->server;
	kfree(obj);
	if (server)
		kref_put(&server->ref_cnt, destroy_cb_server);
}

static int get_pending_cbobj_locked(u16 srvr_id, u16 obj_id)
{
	int ret = 0;
	bool release_server = true;
	struct list_head *head;
	struct smcinvoke_cbobj *cbobj;
	struct smcinvoke_cbobj *obj;
	struct smcinvoke_server_info *server = get_cb_server_locked(srvr_id);

	if (!server) {
		pr_err("server id %u not found\n", srvr_id);
		return OBJECT_ERROR_BADOBJ;
	}

	head = &server->pending_cbobjs;
	list_for_each_entry(cbobj, head, list) {
		if (cbobj->cbobj_id == obj_id) {
			kref_get(&cbobj->ref_cnt);
			goto out;
		}
	}

	obj = kzalloc(sizeof(*obj), GFP_KERNEL);
	if (!obj) {
		ret = OBJECT_ERROR_KMEM;
		goto out;
	}

	obj->cbobj_id = obj_id;
	kref_init(&obj->ref_cnt);
	obj->server = server;
	/* Server reference is transferred to cbobj until cbobj destruction. */
	release_server = false;
	list_add_tail(&obj->list, head);
out:
	if (release_server)
		kref_put(&server->ref_cnt, destroy_cb_server);
	return ret;
}

static int put_pending_cbobj_locked(u16 srvr_id, u16 obj_id)
{
	int ret = -EINVAL;
	struct smcinvoke_server_info *srvr_info = get_cb_server_locked(srvr_id);
	struct list_head *head;
	struct smcinvoke_cbobj *cbobj;

	if (!srvr_info) {
		pr_err("server id %u not found\n", srvr_id);
		return ret;
	}

	head = &srvr_info->pending_cbobjs;
	list_for_each_entry(cbobj, head, list) {
		if (cbobj->cbobj_id == obj_id) {
			kref_put(&cbobj->ref_cnt, free_pending_cbobj_locked);
			ret = 0;
			break;
		}
	}
	kref_put(&srvr_info->ref_cnt, destroy_cb_server);
	return ret;
}

static int release_tzhandle_locked(s32 tzhandle)
{
	if (TZHANDLE_IS_MEM_OBJ(tzhandle))
		return release_mem_obj_locked(tzhandle);
	if (TZHANDLE_IS_CB_OBJ(tzhandle))
		return put_pending_cbobj_locked(TZHANDLE_GET_SERVER(tzhandle),
						TZHANDLE_GET_OBJID(tzhandle));
	return OBJECT_ERROR;
}

static void release_tzhandles(const s32 *tzhandles, size_t len)
{
	size_t i;

	mutex_lock(&g_smcinvoke_lock);
	for (i = 0; i < len; i++) {
		if (!TZHANDLE_IS_NULL(tzhandles[i]))
			release_tzhandle_locked(tzhandles[i]);
	}
	mutex_unlock(&g_smcinvoke_lock);
}

static void delete_cb_txn_locked(struct kref *kref)
{
	struct smcinvoke_cb_txn *cb_txn = container_of(kref,
					struct smcinvoke_cb_txn, ref_cnt);

	if (OBJECT_OP_METHODID(cb_txn->cb_req->hdr.op) == OBJECT_OP_RELEASE)
		release_tzhandle_locked((s32)cb_txn->cb_req->hdr.tzhandle);

	kfree(cb_txn->cb_req);
	if (hash_hashed(&cb_txn->hash))
		hash_del(&cb_txn->hash);
	kfree(cb_txn);
}

static struct smcinvoke_cb_txn *find_cbtxn_locked(
				struct smcinvoke_server_info *server,
				u32 txn_id, s32 state)
{
	int i = 0;
	struct smcinvoke_cb_txn *cb_txn = NULL;

	if (state == SMCINVOKE_REQ_PLACED) {
		hash_for_each(server->reqs_table, i, cb_txn, hash) {
			kref_get(&cb_txn->ref_cnt);
			hash_del(&cb_txn->hash);
			return cb_txn;
		}
	} else if (state == SMCINVOKE_REQ_PROCESSING) {
		hash_for_each_possible(server->responses_table, cb_txn,
				       hash, txn_id) {
			if (cb_txn->txn_id == txn_id) {
				kref_get(&cb_txn->ref_cnt);
				hash_del(&cb_txn->hash);
				return cb_txn;
			}
		}
	}
	return NULL;
}

static inline size_t pad_size(size_t a, size_t b)
{
	return (~a + 1) % b;
}

static inline size_t size_align(size_t a, size_t b)
{
	return size_add(a, pad_size(a, b));
}

static u16 get_server_id(int cb_server_fd)
{
	u16 server_id = 0;
	struct smcinvoke_file_data *svr_cxt;
	struct file *tmp_filp = fget(cb_server_fd);

	if (!tmp_filp)
		return server_id;

	if (FILE_IS_REMOTE_OBJ(tmp_filp)) {
		svr_cxt = tmp_filp->private_data;
		if (svr_cxt && svr_cxt->context_type == SMCINVOKE_OBJ_TYPE_SERVER)
			server_id = svr_cxt->server_id;
	}
	fput(tmp_filp);

	return server_id;
}

static bool is_dma_fd(s32 uhandle, struct dma_buf **dma_buf)
{
	*dma_buf = dma_buf_get(uhandle);
	return !IS_ERR_OR_NULL(*dma_buf);
}

static bool is_remote_obj(s32 uhandle, struct smcinvoke_file_data **tzobj,
			  struct file **filp)
{
	bool ret = false;
	struct file *tmp_filp = fget(uhandle);

	if (!tmp_filp)
		return ret;

	if (FILE_IS_REMOTE_OBJ(tmp_filp)) {
		*tzobj = tmp_filp->private_data;
		if (*tzobj && (*tzobj)->context_type == SMCINVOKE_OBJ_TYPE_TZ_OBJ) {
			*filp = tmp_filp;
			tmp_filp = NULL;
			ret = true;
		}
	}

	if (tmp_filp)
		fput(tmp_filp);
	return ret;
}

static int create_mem_obj(struct dma_buf *dma_buf, s32 *mem_obj)
{
	struct smcinvoke_mem_obj *t_mem_obj =
			kzalloc(sizeof(*t_mem_obj), GFP_KERNEL);

	if (!t_mem_obj) {
		dma_buf_put(dma_buf);
		return -ENOMEM;
	}

	kref_init(&t_mem_obj->mem_regn_ref_cnt);
	t_mem_obj->dma_buf = dma_buf;
	mutex_lock(&g_smcinvoke_lock);
	t_mem_obj->mem_region_id = next_mem_region_obj_id_locked();
	list_add_tail(&t_mem_obj->list, &g_mem_objs);
	mutex_unlock(&g_smcinvoke_lock);
	*mem_obj = TZHANDLE_MAKE_LOCAL(MEM_RGN_SRVR_ID,
				       t_mem_obj->mem_region_id);
	return 0;
}

/*
 * Retrieves the file reference for uhandle and pins it in *filp until the
 * ioctl call concludes so other threads cannot close the remote object FD
 * while the SMC call is in flight.
 */
static int get_tzhandle_from_uhandle(s32 uhandle, s32 server_fd,
				     struct file **filp, s32 *tzhandle)
{
	int ret = -EBADF;
	u16 server_id;

	if (UHANDLE_IS_NULL(uhandle)) {
		*tzhandle = SMCINVOKE_TZ_OBJ_NULL;
		ret = 0;
	} else if (UHANDLE_IS_CB_OBJ(uhandle)) {
		u32 obj_id = (u32)UHANDLE_GET_CB_OBJ(uhandle);

		if (obj_id > MAX_LOCAL_OBJ_ID)
			goto out;
		server_id = get_server_id(server_fd);
		if (server_id < CBOBJ_SERVER_ID_START)
			goto out;

		mutex_lock(&g_smcinvoke_lock);
		ret = get_pending_cbobj_locked(server_id, (u16)obj_id);
		mutex_unlock(&g_smcinvoke_lock);
		if (ret)
			goto out;
		*tzhandle = TZHANDLE_MAKE_LOCAL(server_id, obj_id);
		ret = 0;
	} else if (UHANDLE_IS_FD(uhandle)) {
		struct dma_buf *dma_buf = NULL;
		struct smcinvoke_file_data *tzobj = NULL;

		if (is_dma_fd(UHANDLE_GET_FD(uhandle), &dma_buf)) {
			ret = create_mem_obj(dma_buf, tzhandle);
		} else if (is_remote_obj(UHANDLE_GET_FD(uhandle),
					 &tzobj, filp)) {
			*tzhandle = (s32)tzobj->tzhandle;
			ret = 0;
		}
	}
out:
	return ret;
}

static int get_fd_for_obj(u32 obj_type, u32 obj, s64 *fd)
{
	int unused_fd = -1;
	int ret = -EINVAL;
	struct file *f;
	struct smcinvoke_file_data *cxt;

	if (!fd)
		return -EINVAL;

	cxt = kzalloc(sizeof(*cxt), GFP_KERNEL);
	if (!cxt)
		return -ENOMEM;

	if (obj_type == SMCINVOKE_OBJ_TYPE_TZ_OBJ) {
		cxt->context_type = SMCINVOKE_OBJ_TYPE_TZ_OBJ;
		cxt->tzhandle = obj;
	} else if (obj_type == SMCINVOKE_OBJ_TYPE_SERVER) {
		cxt->context_type = SMCINVOKE_OBJ_TYPE_SERVER;
		cxt->server_id = (u16)obj;
	} else {
		goto out;
	}

	unused_fd = get_unused_fd_flags(O_RDWR);
	if (unused_fd < 0) {
		ret = unused_fd;
		goto out;
	}

	f = anon_inode_getfile(SMCINVOKE_DEV, &g_smcinvoke_fops, cxt, O_RDWR);
	if (IS_ERR(f)) {
		ret = PTR_ERR(f);
		goto out;
	}

	*fd = unused_fd;
	fd_install(unused_fd, f);
	return 0;
out:
	if (unused_fd >= 0)
		put_unused_fd(unused_fd);
	kfree(cxt);
	return ret;
}

static int get_uhandle_from_tzhandle(s32 tzhandle, u16 srvr_id,
				     s64 *uhandle, bool lock)
{
	int ret = -EINVAL;

	if (TZHANDLE_IS_NULL(tzhandle)) {
		*uhandle = UHANDLE_NULL;
		ret = 0;
	} else if (TZHANDLE_IS_CB_OBJ(tzhandle)) {
		if (srvr_id != TZHANDLE_GET_SERVER(tzhandle))
			goto out;
		*uhandle = UHANDLE_MAKE_CB_OBJ((s64)TZHANDLE_GET_OBJID(tzhandle));
		MUTEX_LOCK(lock);
		ret = get_pending_cbobj_locked(TZHANDLE_GET_SERVER(tzhandle),
					       TZHANDLE_GET_OBJID(tzhandle));
		MUTEX_UNLOCK(lock);
	} else if (TZHANDLE_IS_MEM_RGN_OBJ(tzhandle)) {
		struct smcinvoke_mem_obj *mem_obj;

		MUTEX_LOCK(lock);
		mem_obj = find_mem_obj_locked(TZHANDLE_GET_OBJID(tzhandle),
					      SMCINVOKE_MEM_RGN_OBJ);
		if (mem_obj && mem_obj->dma_buf && mem_obj->dma_buf->file) {
			int fd;

			get_dma_buf(mem_obj->dma_buf);
			fd = dma_buf_fd(mem_obj->dma_buf,
					mem_obj->dma_buf->file->f_flags);
			if (fd < 0) {
				dma_buf_put(mem_obj->dma_buf);
				ret = fd;
				goto exit_lock;
			}
			*uhandle = fd;
			ret = 0;
		}
exit_lock:
		MUTEX_UNLOCK(lock);
	} else if (TZHANDLE_IS_REMOTE(tzhandle)) {
		ret = get_fd_for_obj(SMCINVOKE_OBJ_TYPE_TZ_OBJ,
				     (u32)tzhandle, uhandle);
	}
out:
	return ret;
}

static s32 smcinvoke_release_mem_obj_locked(void *buf, size_t buf_len)
{
	struct smcinvoke_tzcb_req *msg = buf;

	if (buf_len < sizeof(*msg) ||
	    msg->hdr.counts != OBJECT_COUNTS_PACK(0, 0, 0, 0)) {
		pr_err("Invalid object count\n");
		return OBJECT_ERROR_INVALID;
	}

	return release_tzhandle_locked((s32)msg->hdr.tzhandle);
}

static s32 smcinvoke_map_mem_region(void *buf, size_t buf_len)
{
	s32 ret = OBJECT_OK;
	struct smcinvoke_tzcb_req *msg = buf;
	struct {
		u64 p_addr;
		u64 len;
		u32 perms;
	} *ob;
	s32 *oo;
	struct smcinvoke_mem_obj *mem_obj;
	struct dma_buf_attachment *buf_attach;
	struct sg_table *sgt;

	if (buf_len < sizeof(*msg) + 3 * sizeof(union smcinvoke_tz_args) ||
	    msg->hdr.counts != OBJECT_COUNTS_PACK(0, 1, 1, 1) ||
	    msg->args[0].b.offset > buf_len ||
	    buf_len - msg->args[0].b.offset < msg->args[0].b.size ||
	    msg->args[0].b.size < sizeof(*ob)) {
		pr_err("Invalid counts or buffer received for mapping mem obj\n");
		return OBJECT_ERROR_INVALID;
	}
	/* args[0] = BO, args[1] = OI, args[2] = OO */
	ob = (void *)((u8 *)buf + msg->args[0].b.offset);
	oo = &msg->args[2].handle;

	mutex_lock(&g_smcinvoke_lock);
	mem_obj = find_mem_obj_locked(TZHANDLE_GET_OBJID(msg->args[1].handle),
				      SMCINVOKE_MEM_RGN_OBJ);
	if (!mem_obj) {
		mutex_unlock(&g_smcinvoke_lock);
		pr_err("Memory object not found\n");
		return OBJECT_ERROR_BADOBJ;
	}

	if (!mem_obj->p_addr) {
		const struct sg_table *sec_sgt;
		phys_addr_t paddr = 0;
		size_t size = 0;

		kref_init(&mem_obj->mem_map_obj_ref_cnt);

		if (qcom_ion_qseecom_get_phys(mem_obj->dma_buf,
					      &paddr, &size) == 0) {
			mem_obj->p_addr = paddr;
			mem_obj->p_addr_len = size;
		} else {
			sec_sgt = qcom_secure_buffer_sg_table(mem_obj->dma_buf);
			if (sec_sgt) {
				if (sec_sgt->nents != 1 ||
				    sec_sgt->orig_nents != 1) {
					ret = OBJECT_ERROR_INVALID;
					pr_err("secure sg entries are not contiguous (%u)\n",
					       sec_sgt->nents);
					goto out;
				}
				mem_obj->p_addr = sg_phys(sec_sgt->sgl);
				mem_obj->p_addr_len = sg_dma_len(sec_sgt->sgl) ?:
						      sec_sgt->sgl->length;
			} else {
				buf_attach = dma_buf_attach(mem_obj->dma_buf,
							    &smcinvoke_pdev->dev);
				if (IS_ERR(buf_attach)) {
					ret = OBJECT_ERROR_KMEM;
					pr_err("dma buf attach failed, err: %ld\n",
					       PTR_ERR(buf_attach));
					goto out;
				}
				mem_obj->buf_attach = buf_attach;

				sgt = dma_buf_map_attachment_unlocked(
						buf_attach, DMA_BIDIRECTIONAL);
				if (IS_ERR(sgt)) {
					ret = OBJECT_ERROR_KMEM;
					pr_err("mapping dma buffer failed, err: %ld\n",
					       PTR_ERR(sgt));
					goto out;
				}
				mem_obj->sgt = sgt;

				/* Contiguous regions only (nents == 1). */
				if (sgt->nents != 1) {
					ret = OBJECT_ERROR_INVALID;
					pr_err("sg entries are not contiguous (%u)\n",
					       sgt->nents);
					goto out;
				}
				if (sg_page(sgt->sgl) &&
				    sg_dma_address(sgt->sgl) != sg_phys(sgt->sgl)) {
					ret = OBJECT_ERROR_INVALID;
					pr_err("non-direct dma mapping for mem obj\n");
					goto out;
				}
				mem_obj->p_addr = sg_dma_address(sgt->sgl);
				mem_obj->p_addr_len = sg_dma_len(sgt->sgl) ?:
						      sgt->sgl->length;
			}
		}

		if (!mem_obj->p_addr || !mem_obj->p_addr_len) {
			ret = OBJECT_ERROR_INVALID;
			pr_err("invalid physical address or length\n");
			goto out;
		}
		mem_obj->mem_map_obj_id = next_mem_map_obj_id_locked();
	} else {
		kref_get(&mem_obj->mem_map_obj_ref_cnt);
	}

	ob->p_addr = mem_obj->p_addr;
	ob->len = mem_obj->p_addr_len;
	ob->perms = SMCINVOKE_MEM_PERM_RW;
	*oo = TZHANDLE_MAKE_LOCAL(MEM_MAP_SRVR_ID, mem_obj->mem_map_obj_id);
out:
	if (ret != OBJECT_OK)
		kref_put(&mem_obj->mem_map_obj_ref_cnt, del_mem_map_obj_locked);
	mutex_unlock(&g_smcinvoke_lock);
	return ret;
}

static void process_kernel_obj(void *buf, size_t buf_len)
{
	struct smcinvoke_tzcb_req *cb_req = buf;

	switch (cb_req->hdr.op) {
	case OBJECT_OP_MAP_REGION:
		cb_req->result = smcinvoke_map_mem_region(buf, buf_len);
		break;
	case OBJECT_OP_YIELD:
		cb_req->result = OBJECT_OK;
		break;
	default:
		pr_err("invalid operation %u for tz kernel object\n",
		       cb_req->hdr.op);
		cb_req->result = OBJECT_ERROR_INVALID;
		break;
	}
}

static void process_mem_obj(void *buf, size_t buf_len)
{
	struct smcinvoke_tzcb_req *cb_req = buf;

	mutex_lock(&g_smcinvoke_lock);
	cb_req->result = (cb_req->hdr.op == OBJECT_OP_RELEASE) ?
			smcinvoke_release_mem_obj_locked(buf, buf_len) :
			OBJECT_ERROR_INVALID;
	mutex_unlock(&g_smcinvoke_lock);
}

/* Buf must be aligned to struct smcinvoke_tzcb_req. */
static void process_tzcb_req(void *buf, size_t buf_len, struct file **arr_filp)
{
	int ret = OBJECT_ERROR_DEFUNCT;
	struct smcinvoke_cb_txn *cb_txn;
	struct smcinvoke_tzcb_req *cb_req;
	struct smcinvoke_tzcb_req *tmp_cb_req;
	struct smcinvoke_server_info *srvr_info;

	if (buf_len < sizeof(struct smcinvoke_tzcb_req)) {
		pr_err("smaller buffer length: %zu\n", buf_len);
		return;
	}

	cb_req = buf;

	if (TZHANDLE_IS_KERNEL_OBJ(cb_req->hdr.tzhandle)) {
		process_kernel_obj(buf, buf_len);
		return;
	}
	if (TZHANDLE_IS_MEM_OBJ(cb_req->hdr.tzhandle)) {
		process_mem_obj(buf, buf_len);
		return;
	}
	if (!TZHANDLE_IS_CB_OBJ(cb_req->hdr.tzhandle)) {
		pr_err("Request object is not a callback object\n");
		cb_req->result = OBJECT_ERROR_INVALID;
		return;
	}

	/*
	 * Duplicate the request for the callback server so that if the invoke
	 * caller exits prematurely, the server still accesses valid memory.
	 */
	tmp_cb_req = kmemdup(buf, buf_len, GFP_KERNEL);
	if (!tmp_cb_req) {
		cb_req->result = OBJECT_ERROR_KMEM;
		pr_err("failed to copy callback request\n");
		return;
	}

	cb_txn = kzalloc(sizeof(*cb_txn), GFP_KERNEL);
	if (!cb_txn) {
		cb_req->result = OBJECT_ERROR_KMEM;
		pr_err("failed to allocate callback transaction\n");
		kfree(tmp_cb_req);
		return;
	}
	cb_req = tmp_cb_req;

	cb_txn->state = SMCINVOKE_REQ_PLACED;
	cb_txn->cb_req = cb_req;
	cb_txn->cb_req_bytes = buf_len;
	cb_txn->filp_to_release = arr_filp;
	kref_init(&cb_txn->ref_cnt);

	mutex_lock(&g_smcinvoke_lock);
	++cb_reqs_inflight;
	srvr_info = get_cb_server_locked(
				TZHANDLE_GET_SERVER(cb_req->hdr.tzhandle));
	if (!srvr_info || srvr_info->state == SMCINVOKE_SERVER_STATE_DEFUNCT) {
		pr_err("server is either invalid or defunct\n");
		mutex_unlock(&g_smcinvoke_lock);
		goto out;
	}

	cb_txn->txn_id = ++srvr_info->txn_id;
	hash_add(srvr_info->reqs_table, &cb_txn->hash, cb_txn->txn_id);
	mutex_unlock(&g_smcinvoke_lock);

	wake_up_interruptible_all(&srvr_info->req_wait_q);
	/* A freezer wakeup must not abort an outstanding callback. */
	ret = wait_event_freezable(srvr_info->rsp_wait_q,
				   (READ_ONCE(cb_txn->state) == SMCINVOKE_REQ_PROCESSED) ||
				   (READ_ONCE(srvr_info->state) == SMCINVOKE_SERVER_STATE_DEFUNCT));

out:
	mutex_lock(&g_smcinvoke_lock);
	if (hash_hashed(&cb_txn->hash))
		hash_del(&cb_txn->hash);
	if (cb_txn->state == SMCINVOKE_REQ_PROCESSED) {
		/* Completed by callback server */
	} else if (!srvr_info ||
		   srvr_info->state == SMCINVOKE_SERVER_STATE_DEFUNCT) {
		cb_req->result = OBJECT_ERROR_DEFUNCT;
		pr_err("server invalid, res: %d\n", cb_req->result);
	} else {
		pr_debug("wait_event interrupted ret = %d\n", ret);
		cb_req->result = OBJECT_ERROR_ABORT;
	}
	--cb_reqs_inflight;
	memcpy(buf, cb_req, buf_len);
	kref_put(&cb_txn->ref_cnt, delete_cb_txn_locked);
	if (srvr_info)
		kref_put(&srvr_info->ref_cnt, destroy_cb_server);
	mutex_unlock(&g_smcinvoke_lock);
}

static int marshal_out_invoke_req(const u8 *buf, size_t buf_size,
				  struct smcinvoke_cmd_req *req,
				  union smcinvoke_arg *args_buf)
{
	int ret = -EINVAL;
	size_t i;
	const union smcinvoke_tz_args *tz_args;
	size_t offset = sizeof(struct smcinvoke_msg_hdr) +
			OBJECT_COUNTS_TOTAL(req->counts) *
				sizeof(union smcinvoke_tz_args);

	if (offset > buf_size)
		goto out;

	tz_args = (const union smcinvoke_tz_args *)
			(buf + sizeof(struct smcinvoke_msg_hdr));
	tz_args += OBJECT_COUNTS_NUM_BI(req->counts);

	if (!args_buf)
		return 0;

	FOR_ARGS(i, req->counts, BO) {
		args_buf[i].b.size = tz_args->b.size;
		if (tz_args->b.offset > buf_size ||
		    buf_size - tz_args->b.offset < tz_args->b.size) {
			pr_err("buffer overflow detected\n");
			goto out;
		}
		if (copy_to_user(u64_to_user_ptr(args_buf[i].b.addr),
				 buf + tz_args->b.offset,
				 tz_args->b.size)) {
			ret = -EFAULT;
			pr_err("Error copying output buffer to user\n");
			goto out;
		}
		tz_args++;
	}
	tz_args += OBJECT_COUNTS_NUM_OI(req->counts);

	FOR_ARGS(i, req->counts, OO) {
		ret = get_uhandle_from_tzhandle(
				tz_args->handle,
				TZHANDLE_GET_SERVER(tz_args->handle),
				&args_buf[i].o.fd, NO_LOCK);
		if (ret)
			goto out;
		tz_args++;
	}
	ret = 0;
out:
	return ret;
}

static bool is_inbound_req(u64 val)
{
	return val == SMCINVOKE_RESULT_INBOUND_REQ_NEEDED ||
	       val == SMCINVOKE_RESULT_INCOMPLETE ||
	       val == SMCINVOKE_RESULT_BLOCKED_ON_LISTENER;
}

static int prepare_send_scm_msg(const u8 *in_buf, dma_addr_t in_dma,
				size_t in_buf_len, u8 *out_buf,
				dma_addr_t out_dma, size_t out_buf_len,
				struct smcinvoke_cmd_req *req,
				union smcinvoke_arg *args_buf,
				bool *tz_acked)
{
	int ret = 0;
	bool is_cb_rsp = false;
	u64 scm_result = 0;
	u64 scm_resp_type = 0;
	u64 scm_data = 0;
	struct file *arr_filp[OBJECT_COUNTS_MAX_OO] = { NULL };

	*tz_acked = false;
	if ((in_buf_len % PAGE_SIZE) != 0 || (out_buf_len % PAGE_SIZE) != 0)
		return -EINVAL;

	/*
	 * Hold g_smcinvoke_lock across the SCM call and output marshaling so
	 * a callback object being returned as OO cannot be freed by a
	 * piggyback release message on a concurrent invoke.
	 */
	while (1) {
		mutex_lock(&g_smcinvoke_lock);
		if (!is_cb_rsp)
			ret = qcom_scm_qtee_invoke_smc_legacy(
					in_dma, in_buf_len,
					out_dma, out_buf_len,
					&scm_result, &scm_resp_type, &scm_data);
		else
			ret = qcom_scm_qtee_callback_response_legacy(
					out_dma, out_buf_len,
					&scm_result, &scm_resp_type, &scm_data);

		req->result = (s32)scm_resp_type;
		if (!ret && !is_inbound_req(scm_result)) {
			if (!req->result && args_buf)
				ret = marshal_out_invoke_req(in_buf, in_buf_len,
							     req, args_buf);
			*tz_acked = true;
		}
		mutex_unlock(&g_smcinvoke_lock);

		if (is_cb_rsp)
			release_filp(arr_filp, OBJECT_COUNTS_MAX_OO);

		if (ret || !is_inbound_req(scm_result))
			break;

		/* Process QSEECOM listener request */
		if (scm_result == SMCINVOKE_RESULT_INCOMPLETE ||
		    scm_result == SMCINVOKE_RESULT_BLOCKED_ON_LISTENER) {
			u32 lsnr_result = (u32)scm_result;
			unsigned int lsnr_data = (unsigned int)scm_data;

			ret = qcom_qseecom_process_listener_from_smcinvoke(
					&lsnr_result, &scm_resp_type,
					&lsnr_data);
			scm_result = lsnr_result;
			scm_data = lsnr_data;
			req->result = (s32)scm_resp_type;
			if (ret)
				break;

			if (scm_result != SMCINVOKE_RESULT_INBOUND_REQ_NEEDED) {
				if (scm_result == SMCINVOKE_RESULT_SUCCESS) {
					if (!req->result && args_buf) {
						mutex_lock(&g_smcinvoke_lock);
						ret = marshal_out_invoke_req(
							in_buf, in_buf_len,
							req, args_buf);
						mutex_unlock(&g_smcinvoke_lock);
					}
					*tz_acked = true;
				}
				break;
			}
		}

		if (scm_result != SMCINVOKE_RESULT_INBOUND_REQ_NEEDED)
			break;

		/*
		 * Guard against an inbound request response carrying an error
		 * in scm_resp_type to prevent infinite loops.
		 */
		if (req->result) {
			ret = req->result;
			break;
		}

		process_tzcb_req(out_buf, out_buf_len, arr_filp);
		is_cb_rsp = true;
	}
	return ret;
}

/*
 * SMC message buffer layout:
 * ---------------------------------------------------------------------------
 * | cxt | op | counts | off|size | off|size...| ORef|ORef|...| payload...   |
 * ---------------------------------------------------------------------------
 */
static size_t compute_in_msg_size(const struct smcinvoke_cmd_req *req,
				  const union smcinvoke_arg *args_buf)
{
	size_t i = 0;
	size_t total_size = sizeof(struct smcinvoke_msg_hdr) +
			    OBJECT_COUNTS_TOTAL(req->counts) *
				sizeof(union smcinvoke_tz_args);

	total_size = ALIGN(total_size, SMCINVOKE_ARGS_ALIGN_SIZE);

	while (i < OBJECT_COUNTS_NUM_buffers(req->counts))
		total_size = size_add(total_size,
				      size_align(args_buf[i++].b.size,
						 SMCINVOKE_ARGS_ALIGN_SIZE));

	if (total_size > SMCINVOKE_TZ_MAX_BUF_SIZE)
		return 0;

	return PAGE_ALIGN(total_size);
}

static int marshal_in_invoke_req(const struct smcinvoke_cmd_req *req,
				 const union smcinvoke_arg *args_buf,
				 u32 tzhandle, u8 *buf, size_t buf_size,
				 struct file **arr_filp,
				 s32 *tzhandles_to_release)
{
	int ret = -EINVAL;
	size_t i;
	size_t j = 0;
	size_t k = 0;
	const struct smcinvoke_msg_hdr msg_hdr = {
		.tzhandle = tzhandle,
		.op = req->op,
		.counts = req->counts,
	};
	size_t offset = sizeof(struct smcinvoke_msg_hdr) +
			sizeof(union smcinvoke_tz_args) *
				OBJECT_COUNTS_TOTAL(req->counts);
	union smcinvoke_tz_args *tz_args;

	if (buf_size < offset || buf_size > U32_MAX)
		goto out;

	*(struct smcinvoke_msg_hdr *)buf = msg_hdr;
	tz_args = (union smcinvoke_tz_args *)
			(buf + sizeof(struct smcinvoke_msg_hdr));

	if (!args_buf)
		return 0;

	FOR_ARGS(i, req->counts, BI) {
		offset = size_align(offset, SMCINVOKE_ARGS_ALIGN_SIZE);
		if (offset > buf_size || args_buf[i].b.size > buf_size - offset)
			goto out;

		tz_args[i].b.offset = (u32)offset;
		tz_args[i].b.size = (u32)args_buf[i].b.size;

		if (copy_from_user(buf + offset,
				   u64_to_user_ptr(args_buf[i].b.addr),
				   args_buf[i].b.size)) {
			ret = -EFAULT;
			goto out;
		}

		offset += args_buf[i].b.size;
	}
	FOR_ARGS(i, req->counts, BO) {
		offset = size_align(offset, SMCINVOKE_ARGS_ALIGN_SIZE);
		if (offset > buf_size || args_buf[i].b.size > buf_size - offset)
			goto out;

		tz_args[i].b.offset = (u32)offset;
		tz_args[i].b.size = (u32)args_buf[i].b.size;
		offset += args_buf[i].b.size;
	}
	FOR_ARGS(i, req->counts, OI) {
		ret = get_tzhandle_from_uhandle((s32)args_buf[i].o.fd,
						args_buf[i].o.cb_server_fd,
						&arr_filp[j++],
						&tz_args[i].handle);
		if (ret)
			goto out;
		tzhandles_to_release[k++] = tz_args[i].handle;
	}
	ret = 0;
out:
	return ret;
}

static int marshal_in_tzcb_req(const struct smcinvoke_cb_txn *cb_txn,
			       struct smcinvoke_accept *user_req, u16 srvr_id)
{
	int ret = 0;
	size_t i;
	s64 uhandle = 0;
	union smcinvoke_arg tmp_arg;
	struct smcinvoke_tzcb_req *tzcb_req = cb_txn->cb_req;
	union smcinvoke_tz_args *tz_args = tzcb_req->args;
	size_t tzcb_req_len = cb_txn->cb_req_bytes;
	size_t tz_buf_offset = TZCB_BUF_OFFSET(tzcb_req);
	size_t user_req_buf_offset = sizeof(union smcinvoke_arg) *
				OBJECT_COUNTS_TOTAL(tzcb_req->hdr.counts);

	if (tz_buf_offset > tzcb_req_len ||
	    user_req_buf_offset > user_req->buf_len) {
		ret = -EINVAL;
		goto out;
	}

	user_req->txn_id = cb_txn->txn_id;
	if (get_uhandle_from_tzhandle((s32)tzcb_req->hdr.tzhandle, srvr_id,
				      &uhandle, TAKE_LOCK)) {
		ret = -EINVAL;
		goto out;
	}
	user_req->cbobj_id = (s32)uhandle;
	user_req->op = tzcb_req->hdr.op;
	user_req->counts = tzcb_req->hdr.counts;
	user_req->argsize = sizeof(union smcinvoke_arg);

	FOR_ARGS(i, tzcb_req->hdr.counts, BI) {
		memset(&tmp_arg, 0, sizeof(tmp_arg));
		user_req_buf_offset = size_align(user_req_buf_offset,
						 SMCINVOKE_ARGS_ALIGN_SIZE);
		tmp_arg.b.size = tz_args[i].b.size;
		if (tz_args[i].b.offset > tzcb_req_len ||
		    tz_args[i].b.size > tzcb_req_len - tz_args[i].b.offset ||
		    user_req_buf_offset > user_req->buf_len ||
		    tmp_arg.b.size > user_req->buf_len - user_req_buf_offset) {
			ret = -EINVAL;
			pr_err("buffer overflow detected\n");
			goto out;
		}
		tmp_arg.b.addr = user_req->buf_addr + user_req_buf_offset;

		if (copy_to_user(u64_to_user_ptr(user_req->buf_addr +
						 i * sizeof(tmp_arg)),
				 &tmp_arg, sizeof(tmp_arg)) ||
		    copy_to_user(u64_to_user_ptr(tmp_arg.b.addr),
				 (u8 *)tzcb_req + tz_args[i].b.offset,
				 tz_args[i].b.size)) {
			ret = -EFAULT;
			goto out;
		}
		user_req_buf_offset += tmp_arg.b.size;
	}
	FOR_ARGS(i, tzcb_req->hdr.counts, BO) {
		memset(&tmp_arg, 0, sizeof(tmp_arg));
		user_req_buf_offset = size_align(user_req_buf_offset,
						 SMCINVOKE_ARGS_ALIGN_SIZE);
		tmp_arg.b.size = tz_args[i].b.size;
		if (user_req_buf_offset > user_req->buf_len ||
		    tmp_arg.b.size > user_req->buf_len - user_req_buf_offset) {
			ret = -EINVAL;
			pr_err("buffer overflow detected\n");
			goto out;
		}
		tmp_arg.b.addr = user_req->buf_addr + user_req_buf_offset;

		if (copy_to_user(u64_to_user_ptr(user_req->buf_addr +
						 i * sizeof(tmp_arg)),
				 &tmp_arg, sizeof(tmp_arg))) {
			ret = -EFAULT;
			goto out;
		}
		user_req_buf_offset += tmp_arg.b.size;
	}
	FOR_ARGS(i, tzcb_req->hdr.counts, OI) {
		memset(&tmp_arg, 0, sizeof(tmp_arg));
		ret = get_uhandle_from_tzhandle(tz_args[i].handle, srvr_id,
						&tmp_arg.o.fd, TAKE_LOCK);
		if (ret) {
			ret = -EINVAL;
			goto out;
		}
		if (copy_to_user(u64_to_user_ptr(user_req->buf_addr +
						 i * sizeof(tmp_arg)),
				 &tmp_arg, sizeof(tmp_arg))) {
			ret = -EFAULT;
			goto out;
		}
	}
out:
	return ret;
}

static int marshal_out_tzcb_req(const struct smcinvoke_accept *user_req,
				struct smcinvoke_cb_txn *cb_txn,
				struct file **arr_filp)
{
	int ret = -EINVAL;
	size_t i;
	size_t j = 0;
	s32 tzhandles_to_release[OBJECT_COUNTS_MAX_OO] = { 0 };
	struct smcinvoke_tzcb_req *tzcb_req = cb_txn->cb_req;
	union smcinvoke_tz_args *tz_args = tzcb_req->args;
	size_t tzcb_req_len = cb_txn->cb_req_bytes;
	s32 hdr_tzhandle = (s32)tzcb_req->hdr.tzhandle;

	release_tzhandles(&hdr_tzhandle, 1);
	tzcb_req->result = user_req->result;

	if (TZCB_BUF_OFFSET(tzcb_req) > tzcb_req_len ||
	    OBJECT_COUNTS_TOTAL(tzcb_req->hdr.counts) *
		sizeof(union smcinvoke_arg) > user_req->buf_len)
		goto out;

	FOR_ARGS(i, tzcb_req->hdr.counts, BO) {
		union smcinvoke_arg tmp_arg;

		if (copy_from_user(&tmp_arg,
				   u64_to_user_ptr(user_req->buf_addr +
						   i * sizeof(tmp_arg)),
				   sizeof(tmp_arg))) {
			ret = -EFAULT;
			goto out;
		}
		if (tmp_arg.b.size > tz_args[i].b.size ||
		    tz_args[i].b.offset > tzcb_req_len ||
		    tmp_arg.b.size > tzcb_req_len - tz_args[i].b.offset)
			goto out;
		if (copy_from_user((u8 *)tzcb_req + tz_args[i].b.offset,
				   u64_to_user_ptr(tmp_arg.b.addr),
				   tmp_arg.b.size)) {
			ret = -EFAULT;
			goto out;
		}
	}

	FOR_ARGS(i, tzcb_req->hdr.counts, OO) {
		union smcinvoke_arg tmp_arg;

		if (!arr_filp || j >= OBJECT_COUNTS_MAX_OO)
			goto out;
		if (copy_from_user(&tmp_arg,
				   u64_to_user_ptr(user_req->buf_addr +
						   i * sizeof(tmp_arg)),
				   sizeof(tmp_arg))) {
			ret = -EFAULT;
			goto out;
		}
		ret = get_tzhandle_from_uhandle((s32)tmp_arg.o.fd,
						tmp_arg.o.cb_server_fd,
						&arr_filp[j],
						&tz_args[i].handle);
		if (ret)
			goto out;
		tzhandles_to_release[j++] = tz_args[i].handle;
	}
	FOR_ARGS(i, tzcb_req->hdr.counts, OI) {
		if (TZHANDLE_IS_CB_OBJ(tz_args[i].handle))
			release_tzhandles(&tz_args[i].handle, 1);
	}
	ret = 0;
out:
	if (ret)
		release_tzhandles(tzhandles_to_release, OBJECT_COUNTS_MAX_OO);
	return ret;
}

static void process_piggyback_data(void *buf, size_t buf_size)
{
	u32 i;
	size_t max_objs;
	struct smcinvoke_tzcb_req req = { 0 };
	struct smcinvoke_piggyback_msg *msg = buf;

	dma_rmb();
	if (buf_size < sizeof(*msg))
		return;

	max_objs = (buf_size - sizeof(*msg)) / sizeof(s32);
	if (msg->counts > max_objs) {
		pr_err("invalid piggyback count %u (max %zu)\n",
		       msg->counts, max_objs);
		return;
	}

	for (i = 0; i < msg->counts; i++) {
		req.hdr.op = msg->op;
		req.hdr.counts = 0;
		req.hdr.tzhandle = (u32)msg->objs[i];
		process_tzcb_req(&req, sizeof(req), NULL);
	}
}

static long process_ack_local_obj(struct file *filp, unsigned int cmd,
				  unsigned long arg)
{
	int ret = -EINVAL;
	s32 local_obj = SMCINVOKE_USERSPACE_OBJ_NULL;
	struct smcinvoke_file_data *filp_data = filp->private_data;

	if (_IOC_SIZE(cmd) != sizeof(s32))
		return -EINVAL;

	if (filp_data->context_type != SMCINVOKE_OBJ_TYPE_SERVER)
		return -EPERM;

	if (copy_from_user(&local_obj, (void __user *)arg, sizeof(s32)))
		return -EFAULT;

	mutex_lock(&g_smcinvoke_lock);
	if (UHANDLE_IS_CB_OBJ(local_obj)) {
		u32 obj_id = (u32)UHANDLE_GET_CB_OBJ(local_obj);

		if (obj_id <= MAX_LOCAL_OBJ_ID)
			ret = put_pending_cbobj_locked(filp_data->server_id,
						       (u16)obj_id);
	}
	mutex_unlock(&g_smcinvoke_lock);

	return ret;
}

static long process_server_req(struct file *filp, unsigned int cmd,
			       unsigned long arg)
{
	int ret;
	s64 server_fd = -1;
	struct smcinvoke_server server_req = { 0 };
	struct smcinvoke_server_info *server_info;

	if (_IOC_SIZE(cmd) != sizeof(server_req)) {
		pr_err("invalid command size received for server request\n");
		return -EINVAL;
	}
	if (copy_from_user(&server_req, (void __user *)arg, sizeof(server_req))) {
		pr_err("copying server request from user failed\n");
		return -EFAULT;
	}
	if (server_req.cb_buf_size > SMCINVOKE_TZ_MAX_BUF_SIZE) {
		pr_err("callback buffer size %u exceeds maximum\n",
		       server_req.cb_buf_size);
		return -EINVAL;
	}

	server_info = kzalloc(sizeof(*server_info), GFP_KERNEL);
	if (!server_info)
		return -ENOMEM;

	kref_init(&server_info->ref_cnt);
	init_waitqueue_head(&server_info->req_wait_q);
	init_waitqueue_head(&server_info->rsp_wait_q);
	server_info->cb_buf_size = server_req.cb_buf_size;
	hash_init(server_info->reqs_table);
	hash_init(server_info->responses_table);
	INIT_LIST_HEAD(&server_info->pending_cbobjs);

	mutex_lock(&g_smcinvoke_lock);
	server_info->server_id = next_cb_server_id_locked();
	hash_add(g_cb_servers, &server_info->hash, server_info->server_id);
	if (g_max_cb_buf_size < server_req.cb_buf_size)
		g_max_cb_buf_size = server_req.cb_buf_size;
	mutex_unlock(&g_smcinvoke_lock);

	ret = get_fd_for_obj(SMCINVOKE_OBJ_TYPE_SERVER,
			     server_info->server_id, &server_fd);
	if (ret) {
		release_cb_server(server_info->server_id);
		return ret;
	}

	return (long)server_fd;
}

static long process_accept_req(struct file *filp, unsigned int cmd,
			       unsigned long arg)
{
	int ret = -EINVAL;
	struct smcinvoke_file_data *server_obj = filp->private_data;
	struct smcinvoke_accept user_args = { 0 };
	struct smcinvoke_cb_txn *cb_txn;
	struct smcinvoke_server_info *server_info;

	if (_IOC_SIZE(cmd) != sizeof(struct smcinvoke_accept)) {
		pr_err("command size invalid for accept request\n");
		return -EINVAL;
	}

	if (copy_from_user(&user_args, (void __user *)arg,
			   sizeof(struct smcinvoke_accept))) {
		pr_err("copying accept request from user failed\n");
		return -EFAULT;
	}

	if (user_args.argsize != sizeof(union smcinvoke_arg)) {
		pr_err("arguments size is invalid for accept thread\n");
		return -EINVAL;
	}

	if (server_obj->context_type != SMCINVOKE_OBJ_TYPE_SERVER) {
		pr_err("invalid object type received for accept req\n");
		return -EPERM;
	}

	mutex_lock(&g_smcinvoke_lock);
	server_info = get_cb_server_locked(server_obj->server_id);
	if (!server_info) {
		pr_err("No matching server with server id %u found\n",
		       server_obj->server_id);
		mutex_unlock(&g_smcinvoke_lock);
		return -EINVAL;
	}

	if (server_info->state == SMCINVOKE_SERVER_STATE_DEFUNCT)
		WRITE_ONCE(server_info->state, 0);
	mutex_unlock(&g_smcinvoke_lock);

	if (user_args.has_resp) {
		mutex_lock(&g_smcinvoke_lock);
		cb_txn = find_cbtxn_locked(server_info, user_args.txn_id,
					   SMCINVOKE_REQ_PROCESSING);
		mutex_unlock(&g_smcinvoke_lock);
		if (!cb_txn) {
			pr_err("txn %u either invalid or removed from Q\n",
			       user_args.txn_id);
			ret = -EAGAIN;
			goto out;
		}
		ret = marshal_out_tzcb_req(&user_args, cb_txn,
					   cb_txn->filp_to_release);
		if (ret && cb_txn->cb_req->result == 0)
			cb_txn->cb_req->result = OBJECT_ERROR_UNAVAIL;

		mutex_lock(&g_smcinvoke_lock);
		WRITE_ONCE(cb_txn->state, SMCINVOKE_REQ_PROCESSED);
		kref_put(&cb_txn->ref_cnt, delete_cb_txn_locked);
		mutex_unlock(&g_smcinvoke_lock);
		wake_up(&server_info->rsp_wait_q);

		if (ret && OBJECT_COUNTS_NUM_OO(user_args.counts))
			goto out;
	}

	do {
		/* Preserve the callback server across system suspend. */
		ret = wait_event_freezable(server_info->req_wait_q,
					   !hash_empty(server_info->reqs_table));
		if (ret) {
			pr_debug("wait_event interrupted: ret = %d\n", ret);
			mutex_lock(&g_smcinvoke_lock);
			WRITE_ONCE(server_info->state,
				   SMCINVOKE_SERVER_STATE_DEFUNCT);
			mutex_unlock(&g_smcinvoke_lock);
			wake_up_interruptible(&server_info->rsp_wait_q);
			goto out;
		}
		mutex_lock(&g_smcinvoke_lock);
		cb_txn = find_cbtxn_locked(server_info,
					   SMCINVOKE_NEXT_AVAILABLE_TXN,
					   SMCINVOKE_REQ_PLACED);
		mutex_unlock(&g_smcinvoke_lock);
		if (cb_txn) {
			WRITE_ONCE(cb_txn->state, SMCINVOKE_REQ_PROCESSING);
			ret = marshal_in_tzcb_req(cb_txn, &user_args,
						  server_obj->server_id);
			if (ret) {
				pr_err("failed to marshal in callback request\n");
				cb_txn->cb_req->result = OBJECT_ERROR_UNAVAIL;
				mutex_lock(&g_smcinvoke_lock);
				WRITE_ONCE(cb_txn->state,
					   SMCINVOKE_REQ_PROCESSED);
				kref_put(&cb_txn->ref_cnt,
					 delete_cb_txn_locked);
				mutex_unlock(&g_smcinvoke_lock);
				wake_up_interruptible(&server_info->rsp_wait_q);
				cb_txn = NULL;
				continue;
			}
			mutex_lock(&g_smcinvoke_lock);
			hash_add(server_info->responses_table, &cb_txn->hash,
				 cb_txn->txn_id);
			kref_put(&cb_txn->ref_cnt, delete_cb_txn_locked);
			mutex_unlock(&g_smcinvoke_lock);
			if (copy_to_user((void __user *)arg, &user_args,
					 sizeof(struct smcinvoke_accept)))
				ret = -EFAULT;
		}
	} while (!cb_txn);
out:
	if (server_info) {
		mutex_lock(&g_smcinvoke_lock);
		kref_put(&server_info->ref_cnt, destroy_cb_server);
		mutex_unlock(&g_smcinvoke_lock);
	}

	if (ret && ret != -ERESTARTSYS)
		pr_err("accept thread returning with ret: %d\n", ret);

	return ret;
}

static long process_invoke_req(struct file *filp, unsigned int cmd,
			       unsigned long arg)
{
	int ret = -EINVAL;
	size_t nr_args;
	struct smcinvoke_cmd_req req = { 0 };
	void *in_msg = NULL;
	void *out_msg = NULL;
	dma_addr_t in_dma = 0;
	dma_addr_t out_dma = 0;
	size_t inmsg_size = 0;
	size_t outmsg_size = SMCINVOKE_TZ_MIN_BUF_SIZE;
	union smcinvoke_arg *args_buf = NULL;
	struct smcinvoke_file_data *tzobj = filp->private_data;
	struct file *filp_to_release[OBJECT_COUNTS_MAX_OI] = { NULL };
	s32 tzhandles_to_release[OBJECT_COUNTS_MAX_OI] = { 0 };
	bool tz_acked = false;

	if (!smcinvoke_pdev)
		return -ENODEV;

	if (_IOC_SIZE(cmd) != sizeof(req)) {
		pr_err("command size for invoke req is invalid\n");
		return -EINVAL;
	}

	if (tzobj->context_type != SMCINVOKE_OBJ_TYPE_TZ_OBJ) {
		pr_err("object type for invoke req is invalid\n");
		return -EPERM;
	}

	if (copy_from_user(&req, (void __user *)arg, sizeof(req))) {
		pr_err("copying invoke req failed\n");
		return -EFAULT;
	}

	if (req.argsize != sizeof(union smcinvoke_arg)) {
		pr_err("arguments size for invoke req is invalid\n");
		return -EINVAL;
	}

	nr_args = OBJECT_COUNTS_NUM_buffers(req.counts) +
		  OBJECT_COUNTS_NUM_objects(req.counts);

	if (nr_args) {
		args_buf = kcalloc(nr_args, req.argsize, GFP_KERNEL);
		if (!args_buf)
			return -ENOMEM;

		if (copy_from_user(args_buf, u64_to_user_ptr(req.args),
				   nr_args * req.argsize)) {
			ret = -EFAULT;
			goto out;
		}
	}

	inmsg_size = compute_in_msg_size(&req, args_buf);
	if (!inmsg_size) {
		ret = -EINVAL;
		goto out;
	}

	in_msg = dma_alloc_coherent(&smcinvoke_pdev->dev, inmsg_size,
				    &in_dma, GFP_KERNEL);
	if (!in_msg) {
		ret = -ENOMEM;
		pr_err("memory alloc failed for in msg in invoke req\n");
		goto out;
	}

	mutex_lock(&g_smcinvoke_lock);
	outmsg_size = PAGE_ALIGN(g_max_cb_buf_size);
	mutex_unlock(&g_smcinvoke_lock);
	out_msg = dma_alloc_coherent(&smcinvoke_pdev->dev, outmsg_size,
				     &out_dma, GFP_KERNEL);
	if (!out_msg) {
		ret = -ENOMEM;
		pr_err("memory alloc failed for out msg in invoke req\n");
		goto out;
	}

	ret = marshal_in_invoke_req(&req, args_buf, tzobj->tzhandle, in_msg,
				    inmsg_size, filp_to_release,
				    tzhandles_to_release);
	if (ret) {
		pr_err("failed to marshal in invoke req, ret: %d\n", ret);
		goto out;
	}

	ret = prepare_send_scm_msg(in_msg, in_dma, inmsg_size,
				   out_msg, out_dma, outmsg_size,
				   &req, args_buf, &tz_acked);

	/*
	 * Once TZ acknowledges the call, TZ owns releasing references for
	 * local objects passed as OI.
	 */
	if (!tz_acked)
		goto out;
	memset(tzhandles_to_release, 0, sizeof(tzhandles_to_release));

	if (!req.result && nr_args) {
		if (copy_to_user(u64_to_user_ptr(req.args), args_buf,
				 nr_args * req.argsize))
			ret = ret ?: -EFAULT;
	}
	if (copy_to_user((void __user *)arg, &req, sizeof(req)))
		ret = ret ?: -EFAULT;
	if (ret)
		goto out;

	/* Outbuf may carry piggyback local object release notifications. */
	process_piggyback_data(out_msg, outmsg_size);
out:
	release_filp(filp_to_release, OBJECT_COUNTS_MAX_OI);
	if (ret)
		release_tzhandles(tzhandles_to_release, OBJECT_COUNTS_MAX_OI);
	if (out_msg)
		dma_free_coherent(&smcinvoke_pdev->dev, outmsg_size,
				  out_msg, out_dma);
	if (in_msg)
		dma_free_coherent(&smcinvoke_pdev->dev, inmsg_size,
				  in_msg, in_dma);
	kfree(args_buf);

	if (ret)
		pr_err("invoke thread returning with ret = %d\n", ret);

	return ret;
}

static long smcinvoke_ioctl(struct file *filp, unsigned int cmd,
			    unsigned long arg)
{
	switch (cmd) {
	case SMCINVOKE_IOCTL_INVOKE_REQ:
		return process_invoke_req(filp, cmd, arg);
	case SMCINVOKE_IOCTL_ACCEPT_REQ:
		return process_accept_req(filp, cmd, arg);
	case SMCINVOKE_IOCTL_SERVER_REQ:
		return process_server_req(filp, cmd, arg);
	case SMCINVOKE_IOCTL_ACK_LOCAL_OBJ:
		return process_ack_local_obj(filp, cmd, arg);
	default:
		return -ENOIOCTLCMD;
	}
}

static int smcinvoke_open(struct inode *nodp, struct file *filp)
{
	struct smcinvoke_file_data *tzcxt;

	if (!smcinvoke_pdev)
		return -ENODEV;

	tzcxt = kzalloc(sizeof(*tzcxt), GFP_KERNEL);
	if (!tzcxt)
		return -ENOMEM;

	tzcxt->tzhandle = SMCINVOKE_TZ_ROOT_OBJ;
	tzcxt->context_type = SMCINVOKE_OBJ_TYPE_TZ_OBJ;
	filp->private_data = tzcxt;

	return 0;
}

static int release_cb_server(u16 server_id)
{
	struct smcinvoke_server_info *server;

	mutex_lock(&g_smcinvoke_lock);
	server = find_cb_server_locked(server_id);
	if (server)
		kref_put(&server->ref_cnt, destroy_cb_server);
	mutex_unlock(&g_smcinvoke_lock);
	return 0;
}

static int smcinvoke_release(struct inode *nodp, struct file *filp)
{
	int ret = 0;
	bool release_handles = false;
	u8 *in_buf = NULL;
	u8 *out_buf = NULL;
	dma_addr_t in_dma = 0;
	dma_addr_t out_dma = 0;
	struct smcinvoke_msg_hdr hdr = { 0 };
	struct smcinvoke_file_data *file_data = filp->private_data;
	struct smcinvoke_cmd_req req = { 0 };
	u32 tzhandle;

	if (!file_data)
		return 0;

	if (file_data->context_type == SMCINVOKE_OBJ_TYPE_SERVER) {
		ret = release_cb_server(file_data->server_id);
		goto out;
	}

	tzhandle = file_data->tzhandle;
	/* Root object is indestructible. */
	if (!tzhandle || tzhandle == SMCINVOKE_TZ_ROOT_OBJ || !smcinvoke_pdev)
		goto out;

	in_buf = dma_alloc_coherent(&smcinvoke_pdev->dev,
				    SMCINVOKE_TZ_MIN_BUF_SIZE,
				    &in_dma, GFP_KERNEL);
	out_buf = dma_alloc_coherent(&smcinvoke_pdev->dev,
				     SMCINVOKE_TZ_MIN_BUF_SIZE,
				     &out_dma, GFP_KERNEL);
	if (!in_buf || !out_buf) {
		ret = -ENOMEM;
		pr_err("Failed to allocate release message buffers\n");
		goto out;
	}

	hdr.tzhandle = tzhandle;
	hdr.op = OBJECT_OP_RELEASE;
	hdr.counts = 0;
	*(struct smcinvoke_msg_hdr *)in_buf = hdr;

	ret = prepare_send_scm_msg(in_buf, in_dma, SMCINVOKE_TZ_MIN_BUF_SIZE,
				   out_buf, out_dma, SMCINVOKE_TZ_MIN_BUF_SIZE,
				   &req, NULL, &release_handles);

	if (release_handles)
		process_piggyback_data(out_buf, SMCINVOKE_TZ_MIN_BUF_SIZE);
out:
	kfree(file_data);
	if (out_buf)
		dma_free_coherent(&smcinvoke_pdev->dev,
				  SMCINVOKE_TZ_MIN_BUF_SIZE, out_buf, out_dma);
	if (in_buf)
		dma_free_coherent(&smcinvoke_pdev->dev,
				  SMCINVOKE_TZ_MIN_BUF_SIZE, in_buf, in_dma);

	return ret;
}

static int smcinvoke_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	unsigned int baseminor = 0;
	unsigned int count = 1;
	int rc;

	if (!qcom_scm_is_available())
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "waiting for Qualcomm SCM\n");
	if (device_iommu_mapped(dev))
		return dev_err_probe(dev, -EINVAL,
				     "smcinvoke requires direct physical DMA\n");
	if (smcinvoke_pdev)
		return -EBUSY;

	rc = dma_set_mask(dev, DMA_BIT_MASK(64));
	if (rc)
		return rc;
	rc = dma_set_coherent_mask(dev, DMA_BIT_MASK(32));
	if (rc)
		return rc;

	rc = alloc_chrdev_region(&smcinvoke_device_no, baseminor, count,
				 SMCINVOKE_DEV);
	if (rc < 0) {
		dev_err(dev, "chrdev_region failed %d for %s\n",
			rc, SMCINVOKE_DEV);
		return rc;
	}

	driver_class = class_create(SMCINVOKE_DEV);
	if (IS_ERR(driver_class)) {
		rc = PTR_ERR(driver_class);
		dev_err(dev, "class_create failed %d\n", rc);
		goto exit_unreg_chrdev_region;
	}

	smcinvoke_pdev = pdev;

	cdev_init(&smcinvoke_cdev, &g_smcinvoke_fops);
	smcinvoke_cdev.owner = THIS_MODULE;

	rc = cdev_add(&smcinvoke_cdev, smcinvoke_device_no, count);
	if (rc < 0) {
		dev_err(dev, "cdev_add failed %d for %s\n", rc, SMCINVOKE_DEV);
		goto exit_destroy_class;
	}

	class_dev = device_create(driver_class, dev, smcinvoke_device_no,
				  NULL, SMCINVOKE_DEV);
	if (IS_ERR(class_dev)) {
		rc = PTR_ERR(class_dev);
		dev_err(dev, "device_create failed %d\n", rc);
		goto exit_del_cdev;
	}

	return 0;

exit_del_cdev:
	cdev_del(&smcinvoke_cdev);
exit_destroy_class:
	smcinvoke_pdev = NULL;
	class_destroy(driver_class);
exit_unreg_chrdev_region:
	unregister_chrdev_region(smcinvoke_device_no, count);
	return rc;
}

static void smcinvoke_remove(struct platform_device *pdev)
{
	unsigned int count = 1;

	device_destroy(driver_class, smcinvoke_device_no);
	cdev_del(&smcinvoke_cdev);
	class_destroy(driver_class);
	unregister_chrdev_region(smcinvoke_device_no, count);
	smcinvoke_pdev = NULL;
}

static int smcinvoke_suspend(struct device *dev)
{
	int ret = 0;

	mutex_lock(&g_smcinvoke_lock);
	if (cb_reqs_inflight) {
		dev_err(dev, "Failed to suspend smcinvoke driver\n");
		ret = -EIO;
	}
	mutex_unlock(&g_smcinvoke_lock);
	return ret;
}

static int smcinvoke_resume(struct device *dev)
{
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(smcinvoke_pm_ops,
				smcinvoke_suspend, smcinvoke_resume);

static const struct of_device_id smcinvoke_match[] = {
	{ .compatible = "qcom,smcinvoke" },
	{ }
};
MODULE_DEVICE_TABLE(of, smcinvoke_match);

static struct platform_driver smcinvoke_plat_driver = {
	.probe = smcinvoke_probe,
	.remove = smcinvoke_remove,
	.driver = {
		.name = "smcinvoke",
		.of_match_table = smcinvoke_match,
		.pm = pm_sleep_ptr(&smcinvoke_pm_ops),
	},
};
module_platform_driver(smcinvoke_plat_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Qualcomm SMC Invoke driver");
MODULE_IMPORT_NS("DMA_BUF");
